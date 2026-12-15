#include "test_material_common.h"

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 的拉伸、压缩、环向约束和厚壁圆筒塑性。
 * 覆盖单轴应力解析解、环向 N_i/r 项的 2*pi*sigma_theta 径向反力贡献、
 * 内压厚壁圆筒 CAX4R 与 CAX4、CAX8R 与 CAX8 的径向位移一致性、CAX8R 四
 * 积分点双线性外推、DAT/FRD 输出及四点积分点结果。
 */
void test_2d_reduced_axisym_and_cylinder(void)
{
    static const char *const types[2] = {"CAX4R", "CAX8R"};
    static const int expected_ip[2] = {1, 4};
    static const char *const boundary_tension =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n";
    static const char *const boundary_compression =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,-0.01\n";
    static const char *const boundary_constrained =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cloads[2] = {
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n",
        "*CLOAD\n3,2,1111.1111111111\n4,2,555.5555555556\n"
        "7,2,3333.3333333333\n"
    };
    static const char *const meshes[2] = {axisym_cax4r_mesh_2d,
                                          axisym_cax8r_mesh_2d};
    const double pi = 3.14159265358979323846;
    const double expected_peeq = 1800.0 / 201000.0;
    const double expected_stress = 200.0 + 1000.0 * expected_peeq;
    const double axial_strains[2] = {0.01, -0.01};
    const char *boundaries[2] = {boundary_tension, boundary_compression};
    char text[8192];
    char name[128];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel full_model;
    CcxAnalysisSpec full_spec;
    CcxStaticResult full_result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialPointResult point;
    double strain[6];
    double nodal_peeq[64];
    double radial_strain;
    double reaction_sum;
    double reaction_top;
    double reaction_bottom;
    double inner_full;
    double inner_red;
    double max_peeq;
    double accum_stress[64 * 6];
    double accum_peeq[64];
    double weights[64];
    int status;
    int i;
    int j;
    int k;
    int ip;
    int node;
    int e;

    for (i = 0; i < 2; ++i) {
        for (k = 0; k < 2; ++k) {
            MAT_REQUIRE(build_2d_case(
                            text, sizeof(text), meshes[i],
                            material_2d_j2_isotropic,
                            axisym_quad_section_2d, boundaries[k], "", "",
                            "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                            print_block_2d_default, ""),
                        "构造轴对称减缩单轴塑性算例失败");
            snprintf(name, sizeof(name), "mat_red_axisym_%s_%d.inp",
                     types[i], k);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "轴对称减缩单轴塑性应满足残差");
            MAT_CHECK(result.element_ip_count[0] == expected_ip[i],
                      "轴对称减缩积分点数量错误");
            ccx_error_init(&error);
            MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0],
                                                         0.0, &resolved,
                                                         &error) == CCX_OK,
                        error.message);
            MAT_REQUIRE(solve_axisym_radial_strain(
                            &resolved, axial_strains[k], &radial_strain,
                            &point, &error),
                        error.message);
            for (ip = 0; ip < expected_ip[i]; ++ip) {
                size_t base_index = (size_t)ip * 6;
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[base_index + (size_t)j];
                    MAT_CHECK(fabs(result.element_stress[base_index +
                                                         (size_t)j] -
                                   point.stress[j]) <=
                                  1.0e-5 *
                                      fmax(1.0, fabs(point.stress[j])),
                              "轴对称减缩积分点应力应与材料点一致");
                }
                MAT_CHECK(fabs(strain[0] - radial_strain) < 1.0e-6 &&
                              fabs(strain[1] - axial_strains[k]) < 1.0e-10 &&
                              fabs(strain[2] - radial_strain) < 1.0e-6,
                          "轴对称减缩单轴应力应变应满足径向等于环向应变");
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)ip] -
                               point.history.equivalent_plastic_strain) <
                              1.0e-6,
                          "轴对称减缩 PEEQ 应与材料点一致");
            }
            for (node = 0; node < model.node_count; ++node) {
                MAT_CHECK(fabs(result.displacements[node * 3] -
                               radial_strain *
                                   model.nodes[node].xyz[0]) < 1.0e-6,
                          "轴对称减缩径向位移应与半径成比例");
            }
            reaction_sum = 0.0;
            reaction_top = 0.0;
            for (node = 0; node < model.node_count; ++node) {
                reaction_sum += result.reactions[node * 3];
                if (fabs(model.nodes[node].xyz[1] - 1.0) < 1.0e-12) {
                    reaction_top += result.reactions[node * 3 + 1];
                }
            }
            MAT_CHECK(fabs(reaction_sum) < 1.0e-5,
                      "轴对称减缩自由径向反力总和应为零");
            MAT_CHECK(fabs(reaction_top - point.stress[1] * 3.0 * pi) <=
                          1.0e-5 *
                              fmax(1.0, fabs(point.stress[1] * 3.0 * pi)),
                      "轴对称减缩顶面反力应等于轴向应力乘面积");
            if (k == 0) {
                MAT_CHECK(fabs(point.stress[1] - expected_stress) < 1.0e-5 &&
                              fabs(point.history.equivalent_plastic_strain -
                                   expected_peeq) < 1.0e-8,
                          "轴对称减缩单轴应力应满足解析应力和 PEEQ");
            } else {
                MAT_CHECK(point.stress[1] < -200.0 && radial_strain > 0.0,
                          "轴对称减缩压缩应产生压力与径向膨胀");
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        MAT_REQUIRE(build_2d_case(
                        text, sizeof(text), meshes[i],
                        material_2d_j2_isotropic, axisym_quad_section_2d,
                        boundary_constrained, "", "", "*STATIC,DIRECT",
                        "0.1,1.,0.1,0.1", cloads[i], "",
                        print_block_2d_default, ""),
                    "构造轴对称减缩环向约束输入失败");
        snprintf(name, sizeof(name), "mat_red_axisym_hoop_%s.inp", types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.max_free_residual < 1.0e-6 &&
                      result.element_ip_count[0] == expected_ip[i],
                  "轴对称减缩环向约束应满足残差和积分点数量");
        for (ip = 0; ip < expected_ip[i]; ++ip) {
            size_t base_index = (size_t)ip * 6;
            MAT_CHECK(fabs(result.element_stress[base_index] -
                           result.element_stress[base_index + 2]) <
                          1.0e-5 *
                              fmax(1.0,
                                   fabs(result.element_stress[base_index])) &&
                          result.element_stress[base_index + 1] >
                              result.element_stress[base_index] &&
                          result.element_equivalent_plastic_strain[
                              (size_t)ip] > 0.0,
                      "轴对称减缩环向约束径向与环向应力应相等且发生塑性");
            MAT_CHECK(fabs(result.element_strain[base_index]) < 1.0e-10 &&
                          fabs(result.element_strain[base_index + 2]) <
                              1.0e-10 &&
                          result.element_strain[base_index + 1] > 0.0,
                      "轴对称减缩环向约束应满足径向和环向应变为零");
        }
        reaction_sum = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            reaction_sum += result.reactions[node * 3];
        }
        MAT_CHECK(fabs(reaction_sum -
                       2.0 * pi * result.element_stress[2]) <=
                      1.0e-5 * fmax(1.0, fabs(2.0 * pi *
                                             result.element_stress[2])),
                  "轴对称减缩环向应力对径向反力的贡献应满足 2*pi*sigma_theta");
        reaction_bottom = 0.0;
        reaction_top = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            if (fabs(model.nodes[node].xyz[1]) < 1.0e-12) {
                reaction_bottom += result.reactions[node * 3 + 1];
            } else if (fabs(model.nodes[node].xyz[1] - 1.0) < 1.0e-12) {
                reaction_top += result.reactions[node * 3 + 1];
            }
        }
        MAT_CHECK(fabs(reaction_bottom + 5000.0) < 1.0e-4 &&
                      fabs(reaction_top) < 1.0e-4,
                  "轴对称减缩环向约束底面反力应平衡 5000 轴向载荷");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX4"),
                    "构造 CAX4 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX4.inp", text, &full_model,
                              &full_spec, &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(full_result.is_material_nonlinear == 1 &&
                      full_result.max_free_residual < 1.0e-6,
                  "CAX4 厚壁圆筒塑性应满足残差");
        inner_full = full_result.displacements[0];
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX4R"),
                    "构造 CAX4R 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX4R.inp", text, &model,
                              &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "CAX4R 厚壁圆筒塑性应满足残差");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            MAT_CHECK(result.element_ip_count[e] == 1,
                      "CAX4R 厚壁圆筒单元应记录一个积分点");
            max_peeq = fmax(max_peeq, result.element_equivalent_plastic_strain[
                                          (size_t)result.element_ip_offset[e]]);
        }
        MAT_CHECK(max_peeq > 0.0,
                  "CAX4R 厚壁圆筒应产生塑性应变");
        inner_red = result.displacements[0];
        MAT_CHECK(fabs(inner_red - inner_full) <=
                      1.0e-2 * fabs(inner_full),
                  "CAX4R 厚壁圆筒内壁径向位移应与 CAX4 一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX8"),
                    "构造 CAX8 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX8.inp", text, &full_model,
                              &full_spec, &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        inner_full = full_result.displacements[0];
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX8R"),
                    "构造 CAX8R 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX8R.inp", text, &model,
                              &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "CAX8R 厚壁圆筒塑性应满足残差");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            MAT_CHECK(result.element_ip_count[e] == 4,
                      "CAX8R 厚壁圆筒单元应记录四个积分点");
            for (ip = 0; ip < 4; ++ip) {
                max_peeq = fmax(
                    max_peeq,
                    result.element_equivalent_plastic_strain[
                        (size_t)result.element_ip_offset[e] + (size_t)ip]);
            }
        }
        MAT_CHECK(max_peeq > 0.0,
                  "CAX8R 厚壁圆筒应产生塑性应变");
        inner_red = result.displacements[0];
        MAT_CHECK(fabs(inner_red - inner_full) <=
                      1.0e-2 * fabs(inner_full),
                  "CAX8R 厚壁圆筒内壁径向位移应与 CAX8 一致");

        for (node = 0; node < model.node_count; ++node) {
            for (j = 0; j < 6; ++j) {
                accum_stress[node * 6 + (size_t)j] = 0.0;
            }
            accum_peeq[node] = 0.0;
            weights[node] = 0.0;
        }
        for (e = 0; e < model.element_count; ++e) {
            const CcxElement *element = &model.elements[e];
            CcxSolidGeometry geometry;
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            double local_stress[CCX_MAX_ELEMENT_NODES * 6];
            double local_peeq[CCX_MAX_ELEMENT_NODES];
            double point_stress[27 * 6];
            double point_peeq[27];
            int ip_count = result.element_ip_count[e];
            int offset = (int)result.element_ip_offset[e];
            for (node = 0; node < element->node_count; ++node) {
                for (j = 0; j < 3; ++j) {
                    coordinates[node][j] =
                        model.nodes[element->node_index[node]].xyz[j];
                }
            }
            status = ccx_solid_geometry_init(
                element->type, (const double (*)[3])coordinates,
                element->node_count, 1.0, &geometry, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (ip = 0; ip < ip_count; ++ip) {
                for (j = 0; j < 6; ++j) {
                    point_stress[ip * 6 + j] =
                        result.element_stress[
                            ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                point_peeq[ip] =
                    result.element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)ip];
            }
            status = ccx_solid_extrapolate_to_nodes(
                &geometry, point_stress, ip_count, local_stress, 6, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_extrapolate_to_nodes(
                &geometry, point_peeq, ip_count, local_peeq, 1, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < element->node_count; ++node) {
                int global_node = (int)element->node_index[node];
                for (j = 0; j < 6; ++j) {
                    accum_stress[global_node * 6 + (size_t)j] +=
                        local_stress[node * 6 + (size_t)j];
                }
                accum_peeq[global_node] += local_peeq[node];
                weights[global_node] += 1.0;
            }
        }
        for (node = 0; node < model.node_count; ++node) {
            MAT_CHECK(weights[node] > 0.0,
                      "CAX8R 节点应被至少一个单元覆盖");
            for (j = 0; j < 6; ++j) {
                double expected =
                    accum_stress[node * 6 + (size_t)j] / weights[node];
                MAT_CHECK(fabs(result.nodal_stress[node * 6 + (size_t)j] -
                               expected) <=
                              1.0e-5 * fmax(1.0, fabs(expected)),
                          "CAX8R 节点应力应按双线性外推并平均");
            }
            MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[node] -
                           accum_peeq[node] / weights[node]) < 1.0e-7,
                      "CAX8R 节点 PEEQ 应按双线性外推并平均");
        }
        snprintf(base, sizeof(base), "%s/mat_cax8r_cylinder",
                 g_mat_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        snprintf(path, sizeof(path), "%s.dat", base);
        MAT_CHECK(file_contains(path, "displacements") &&
                      file_contains(path, "equivalent plastic strain") &&
                      file_contains(path, "         1   4"),
                  "CAX8R 厚壁圆筒 DAT 应包含位移、PEEQ 和第 4 个积分点行");
        snprintf(path, sizeof(path), "%s.frd", base);
        MAT_CHECK(file_contains(path, " -4  DISP") &&
                      file_contains(path, " -4  STRESS") &&
                      file_contains(path, " -4  TOSTRAIN") &&
                      file_contains(path, " -4  PE"),
                  "CAX8R 厚壁圆筒 FRD 应包含位移、应力、应变和 PEEQ 块");
        MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model,
                                               nodal_peeq),
                    "应能读取 CAX8R 厚壁圆筒 FRD 的 PE 标量块");
        for (node = 0; node < model.node_count; ++node) {
            MAT_CHECK(fabs(nodal_peeq[node] -
                           result.nodal_equivalent_plastic_strain[node]) <=
                          1.0e-3 *
                              fmax(1.0e-8,
                                   fabs(result.nodal_equivalent_plastic_strain[
                                       node])) +
                              1.0e-9,
                      "CAX8R FRD 节点 PEEQ 应与外推平均值一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩单元的温度相关塑性和热应变行为。
 * CPE4R 平面应变条带覆盖初始温度 100 和 0 到 100 度温度 ramp（增量历史
 * 重放、NT/ROT/PEEQ 的 DAT/FRD 输出与节点外推）；CPS4R 平面应力条带覆盖
 * 初始温度和温度 ramp 的面外应变与材料点重放；CAX4R/CAX8R 轴对称覆盖初始
 * 温度 100 下与温度相关材料点的一致性和四个积分点数量。
 */
void test_2d_reduced_temperature(void)
{
    static const char *const initial_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n200000.,0.3,0.\n100000.,0.3,100.\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const boundary_initial =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_ramp =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step =
        "*TEMPERATURE\nNALL,100.\n";
    static const char *const print_block =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const file_block =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    static const char *const axisym_types[2] = {"CAX4R", "CAX8R"};
    static const int axisym_ip[2] = {1, 4};
    char text[8192];
    char base[1024];
    char path[1100];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult replay;
    double strain[6];
    double nodal_peeq[64];
    double replay_zz;
    int status;
    int i;
    int ip;
    int j;

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    initial_temperature_material, plane_strip_section_2d,
                    boundary_initial, "", "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", "", "",
                    print_block_2d_default, ""),
                "构造 CPE4R 初始温度塑性输入失败");
    status = run_mat_case("mat_cpe4r_temp_initial.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 初始温度塑性应满足残差");
    for (i = 0; i < model.element_count; ++i) {
        MAT_CHECK(result.element_ip_count[i] == 1,
                  "CPE4R 单元应记录一个积分点");
    }
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 100.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "CPE4R 初始温度应力应与 100 度材料点一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       point.history.plastic_strain[j]) <= 1.0e-5,
                  "CPE4R 初始温度塑性应变应与 100 度材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7,
              "CPE4R 初始温度 PEEQ 应与 100 度材料点一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    ramp_material, plane_strip_section_2d, boundary_ramp, "",
                    "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05", "",
                    temperature_step, print_block, file_block),
                "构造 CPE4R 温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cpe4r_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 温度 ramp 塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10 &&
                  fabs(strain[2]) < 1.0e-10,
              "CPE4R 温度 ramp 总应变应符合指定位移");
    MAT_REQUIRE(replay_2d_axial_strain(&model, &result, 0.01, 0, 0.0, 100.0,
                                       &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPE4R 温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPE4R 温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "CPE4R 温度 ramp PEEQ 应与增量历史重放一致");
    snprintf(base, sizeof(base), "%s/mat_cpe4r_temp_ramp",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time") &&
                  file_contains(path, "         1  1.000000E+02") &&
                  file_contains(path, "rotations (rotx,roty,rotz)") &&
                  file_contains(path, "equivalent plastic strain"),
              "CPE4R 温度 ramp DAT 应包含温度、转角、PEEQ 块和 100 度温度");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE") &&
                  file_contains(path, " -1         1 1.00000E+02"),
              "CPE4R 温度 ramp FRD 应包含位移、转角、温度、应力和应变块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取 CPE4R 温度 ramp FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "CPE4R 温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "CPE4R 温度算例节点应力外推应一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    initial_temperature_material, plane_strip_section_2d,
                    boundary_initial, "", "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", "", "",
                    print_block_2d_default, ""),
                "构造 CPS4R 初始温度塑性输入失败");
    status = run_mat_case("mat_cps4r_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 初始温度塑性应满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.005, 100.0, 0.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPS4R 初始温度应力应与 100 度增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPS4R 初始温度塑性应变应与材料点重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "CPS4R 初始温度 PEEQ 和面外应变应与材料点重放一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    ramp_material, plane_strip_section_2d, boundary_ramp, "",
                    "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05", "",
                    temperature_step, print_block_2d_default, ""),
                "构造 CPS4R 温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cps4r_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 温度 ramp 塑性应完成多增量并满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.01, 0.0, 100.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPS4R 温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPS4R 温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7 &&
                  fabs(result.element_stress[2]) < 1.0e-6,
              "CPS4R 温度 ramp PEEQ、面外应变和 σzz=0 应符合重放结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 2; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text),
                                       axisym_types[i],
                                       initial_temperature_material, ""),
                    "构造轴对称减缩初始温度塑性输入失败");
        snprintf(name, sizeof(name), "mat_red_axisym_temp_%s.inp",
                 axisym_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6 &&
                      result.element_ip_count[0] == axisym_ip[i],
                  "轴对称减缩初始温度塑性应满足残差和积分点数量");
        for (ip = 0; ip < axisym_ip[i]; ++ip) {
            for (j = 0; j < 6; ++j) {
                strain[j] = result.element_strain[
                    (size_t)ip * 6 + (size_t)j];
            }
            status = evaluate_material_point(&model, 100.0, strain, &point,
                                             &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < 6; ++j) {
                MAT_CHECK(fabs(result.element_stress[
                                   (size_t)ip * 6 + (size_t)j] -
                               point.stress[j]) <=
                              1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                          "轴对称减缩初始温度应力应与 100 度材料点一致");
            }
            MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                               (size_t)ip] -
                           point.history.equivalent_plastic_strain) < 1.0e-6,
                      "轴对称减缩初始温度 PEEQ 应与 100 度材料点一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

