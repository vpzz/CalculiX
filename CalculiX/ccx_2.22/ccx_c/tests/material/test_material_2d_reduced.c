#include "test_material_common.h"

/*
 * 测试二维减缩积分实体 CPS4R/CPE4R/CAX4R/CAX8R 的 J2 塑性正例。
 * 覆盖各向同性、随动、混合硬化；检查积分点数量（1/1/1/4）、应力、应变、
 * 塑性应变、PEEQ、平面应力面外应力和应变、平面应变 εzz、轴对称单轴解析、
 * 材料点一致性以及与完全积分单元在均匀应变场下的结果一致性。
 */
void test_2d_reduced_plastic_element_types(void)
{
    static const char *const types[4] = {"CPS4R", "CPE4R", "CAX4R",
                                         "CAX8R"};
    static const int expected_ip[4] = {1, 1, 1, 4};
    static const char *const materials[3] = {
        material_2d_j2_isotropic, material_2d_j2_kinematic,
        material_2d_j2_combined
    };
    static const char *const pairs[4][2] = {
        {"CPS4R", "CPS4"}, {"CPE4R", "CPE4"},
        {"CAX4R", "CAX4"}, {"CAX8R", "CAX8"}
    };
    const double young = 200000.0;
    const double poisson = 0.3;
    const double yield0 = 200.0;
    const double slope = 1000.0;
    const double axial = 0.01;
    const double ep_iso = (young * axial - yield0) / (young + slope);
    const double sigma_iso = yield0 + slope * ep_iso;
    const double lat_iso = -poisson * sigma_iso / young - 0.5 * ep_iso;
    const double ep_comb = (young * axial - yield0) /
                           (young + 3.0 * slope);
    const double sigma_comb = yield0 + 3.0 * slope * ep_comb;
    const double lat_comb = -poisson * sigma_comb / young -
                            0.5 * ep_comb;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel full_model;
    CcxAnalysisSpec full_spec;
    CcxStaticResult full_result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double stress[6];
    double plastic[6];
    double ep;
    double sigma;
    double lateral;
    int axial_component;
    int lateral_component[2];
    size_t base;
    int status;
    int i;
    int m;
    int ip;
    int j;

    for (m = 0; m < 3; ++m) {
        for (i = 0; i < 4; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           materials[m], ""),
                        "构造二维减缩单元塑性类型算例失败");
            snprintf(name, sizeof(name), "mat_red_type_%s_%d.inp", types[i],
                     m);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "二维减缩单元塑性算例应标记材料非线性并满足残差");
            MAT_CHECK(model.element_count == 1,
                      "二维减缩单元类型算例应只有一个单元");
            MAT_CHECK(result.element_ip_count[0] == expected_ip[i] &&
                          result.element_ip_offset[1] ==
                              (ccx_int)expected_ip[i],
                      "二维减缩单元积分点数量或不变量偏移错误");
            ep = (m == 2) ? ep_comb : ep_iso;
            sigma = (m == 2) ? sigma_comb : sigma_iso;
            lateral = (m == 2) ? lat_comb : lat_iso;
            for (ip = 0; ip < expected_ip[i]; ++ip) {
                base = (size_t)ip * 6;
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[base + (size_t)j];
                    stress[j] = result.element_stress[base + (size_t)j];
                    plastic[j] = result.element_plastic_strain[base +
                                                              (size_t)j];
                }
                if (m == 0) {
                    status = evaluate_material_point(&model, 0.0, strain,
                                                     &point, &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    for (j = 0; j < 6; ++j) {
                        MAT_CHECK(fabs(stress[j] - point.stress[j]) <=
                                      1.0e-5 *
                                          fmax(1.0, fabs(point.stress[j])),
                                  "二维减缩积分点应力应与材料点更新一致");
                        MAT_CHECK(fabs(plastic[j] -
                                       point.history.plastic_strain[j]) <=
                                      1.0e-5,
                                  "二维减缩塑性应变应与材料点更新一致");
                    }
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)ip] -
                                   point.history.equivalent_plastic_strain) <=
                                  1.0e-6,
                              "二维减缩 PEEQ 应与材料点更新一致");
                }
                if (strcmp(types[i], "CPE4R") != 0) {
                    if (strcmp(types[i], "CPS4R") == 0) {
                        axial_component = 0;
                        lateral_component[0] = 1;
                        lateral_component[1] = 2;
                    } else {
                        axial_component = 1;
                        lateral_component[0] = 0;
                        lateral_component[1] = 2;
                    }
                    MAT_CHECK(fabs(stress[axial_component] - sigma) <=
                                  1.0e-5 * fmax(1.0, fabs(sigma)) &&
                                  fabs(stress[lateral_component[0]]) < 1.0e-5 &&
                                  fabs(stress[lateral_component[1]]) < 1.0e-5,
                              "二维减缩单轴应力应满足 σxx=σ(εp)、σyy=σzz=0");
                    MAT_CHECK(fabs(strain[axial_component] - axial) <
                                  1.0e-10 &&
                                  fabs(strain[lateral_component[0]] -
                                       lateral) < 1.0e-6 &&
                                  fabs(strain[lateral_component[1]] -
                                       lateral) < 1.0e-6,
                              "二维减缩单轴横向和面外应变应等于解析值");
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)ip] - ep) < 1.0e-6 &&
                                  fabs(plastic[axial_component] - ep) <
                                      1.0e-5 &&
                                  fabs(plastic[lateral_component[0]] +
                                       0.5 * ep) < 1.0e-5 &&
                                  fabs(plastic[lateral_component[1]] +
                                       0.5 * ep) < 1.0e-5,
                              "二维减缩 PEEQ 和塑性应变应满足单轴解析");
                } else {
                    MAT_CHECK(fabs(strain[2]) < 1.0e-10 &&
                                  fabs(stress[1]) < 1.0e-5 &&
                                  stress[0] > 0.0 &&
                                  result.element_equivalent_plastic_strain[
                                      (size_t)ip] > 0.0,
                              "CPE4R 应满足 εzz=0、σyy=0 并发生塑性流动");
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), pairs[i][0],
                                       material_2d_j2_isotropic, ""),
                    "构造二维减缩单元对比算例失败");
        snprintf(name, sizeof(name), "mat_red_pair_%s.inp", pairs[i][0]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), pairs[i][1],
                                       material_2d_j2_isotropic, ""),
                    "构造二维完全积分对比算例失败");
        snprintf(name, sizeof(name), "mat_red_pair_%s.inp", pairs[i][1]);
        status = run_mat_case(name, text, &full_model, &full_spec,
                              &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(model.node_count == full_model.node_count,
                  "减缩与完全积分单元节点数应相同");
        for (j = 0; j < model.node_count * 3; ++j) {
            MAT_CHECK(fabs(result.displacements[j] -
                           full_result.displacements[j]) <=
                          1.0e-8 * fmax(1.0,
                                        fabs(full_result.displacements[j])),
                      "均匀应变场下减缩与完全积分位移应一致");
        }
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(result.element_stress[j] -
                           full_result.element_stress[j]) <=
                          1.0e-5 * fmax(1.0,
                                        fabs(full_result.element_stress[j])),
                      "均匀应变场下减缩与完全积分应力应一致");
            MAT_CHECK(fabs(result.element_strain[j] -
                           full_result.element_strain[j]) <= 1.0e-7,
                      "均匀应变场下减缩与完全积分应变应一致");
        }
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                       full_result.element_equivalent_plastic_strain[0]) <
                      1.0e-7,
                  "均匀应变场下减缩与完全积分 PEEQ 应一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
    }
}

/*
 * 测试二维单点减缩单元的沙漏稳定性和非线性路径一致性。
 * 覆盖 CPS4R/CPE4R/CAX4R：沙漏刚度对称、非零、对刚体平移和常应变线性场零
 * 作用、对沙漏模态正稳定能量，CAX4R 径向沙漏能量包含环向 u_r/r 贡献；
 * 线性静力与高屈服非线性路径在叠加常应变和沙漏激发载荷时位移和反力一致；
 * 塑性材料在组合载荷下收敛且产生塑性应变；畸变网格非均匀载荷塑性算例收敛并
 * 满足整体平衡。
 */
void test_2d_reduced_hourglass(void)
{
    static const char *const types[3] = {"CPS4R", "CPE4R", "CAX4R"};
    static const CcxElementType element_types[3] = {
        CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R, CCX_ELEMENT_CAX4R
    };
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const high_yield_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e12,0.\n2.e12,0.1\n";
    static const char *const distorted_case =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n0.1,1.,0.1,0.1\n"
        "*CLOAD\n3,2,50.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n";
    static const char *const step_case =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,0.5,0.,0.500001,1.,1.,1.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n0.05,1.,0.05,0.05\n"
        "*CLOAD\n3,2,50.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n";
    CcxMaterial material;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxStaticResult linear_result;
    CcxError error;
    double coordinates[4][3];
    double hourglass[64];
    double displacement[8];
    double linear_saved[12];
    double linear_reaction[12];
    double max_entry;
    double max_asymmetry;
    double energy_radial;
    double energy_axial;
    double max_peeq;
    double reaction_sum_x;
    double reaction_sum_y;
    int status;
    int i;
    int j;
    int node;
    int dof_count;
    int type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    ccx_error_init(&error);
    for (type_index = 0; type_index < 3; ++type_index) {
        CcxSolidGeometry geometry;
        int axisymmetric =
            (element_types[type_index] == CCX_ELEMENT_CAX4R);
        for (node = 0; node < 4; ++node) {
            if (axisymmetric) {
                coordinates[node][0] = (node == 1 || node == 2) ? 2.0 : 1.0;
                coordinates[node][1] = (node == 2 || node == 3) ? 1.0 : 0.0;
            } else {
                coordinates[node][0] = (node == 1 || node == 2) ? 1.0 : 0.0;
                coordinates[node][1] = (node == 2 || node == 3) ? 1.0 : 0.0;
            }
            coordinates[node][2] = 0.0;
        }
        status = ccx_solid_geometry_init(
            element_types[type_index],
            (const double (*)[3])coordinates, 4, 1.0, &geometry, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        MAT_REQUIRE(dof_count == 8, "二维减缩单元自由度数应为 8");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               hourglass, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        max_entry = 0.0;
        max_asymmetry = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value =
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j];
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (fabs(value - hourglass[(size_t)j * (size_t)dof_count +
                                           (size_t)i]) > max_asymmetry) {
                    max_asymmetry = fabs(value -
                        hourglass[(size_t)j * (size_t)dof_count +
                                  (size_t)i]);
                }
            }
        }
        MAT_CHECK(max_entry > 1.0e-8, "二维减缩单元沙漏刚度应为非零");
        MAT_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                  "二维减缩单元沙漏刚度应保持对称");
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] =
                0.002 * geometry.node_coordinates[node][0] +
                0.0004 * geometry.node_coordinates[node][1];
            displacement[node * 2 + 1] =
                -0.0005 * geometry.node_coordinates[node][0] +
                0.001 * geometry.node_coordinates[node][1];
        }
        MAT_CHECK(max_matrix_vector_residual(hourglass, displacement,
                                             dof_count) <=
                      1.0e-10 * max_entry,
                  "沙漏刚度不应对常应变线性场产生节点力");
        for (i = 0; i < dof_count; ++i) {
            displacement[i] = 1.0;
        }
        MAT_CHECK(max_matrix_vector_residual(hourglass, displacement,
                                             dof_count) <=
                      1.0e-10 * max_entry,
                  "沙漏刚度不应对刚体平移产生节点力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_radial = matrix_quadratic_form(hourglass, displacement,
                                              dof_count);
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < 4; ++node) {
            displacement[node * 2 + 1] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_axial = matrix_quadratic_form(hourglass, displacement,
                                             dof_count);
        MAT_CHECK(energy_radial > 0.0 && energy_axial > 0.0,
                  "沙漏模态应具有正稳定能量");
        if (axisymmetric) {
            MAT_CHECK(energy_radial > energy_axial,
                      "CAX4R 径向沙漏能量应包含环向 u_r/r 项贡献");
        }
    }

    for (type_index = 0; type_index < 3; ++type_index) {
        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        elastic_material, 1),
                    "构造二维减缩线弹性沙漏算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_lin_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &linear_model, &linear_spec,
                              &linear_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(linear_result.is_nonlinear == 0,
                  "线弹性减缩沙漏算例应按线性静力求解");
        for (i = 0; i < 12; ++i) {
            linear_saved[i] = linear_result.displacements[i];
            linear_reaction[i] = linear_result.reactions[i];
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        high_yield_material, 0),
                    "构造二维减缩高屈服沙漏算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_hy_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "高屈服非线性减缩沙漏算例应满足残差");
        for (i = 0; i < 12; ++i) {
            MAT_CHECK(fabs(result.displacements[i] - linear_saved[i]) <=
                          1.0e-8 * fmax(1.0, fabs(linear_saved[i])),
                      "非线性路径位移应与含沙漏线性刚度解一致");
            MAT_CHECK(fabs(result.reactions[i] - linear_reaction[i]) <=
                          1.0e-6 * fmax(1.0, fabs(linear_reaction[i])),
                      "非线性路径反力应与含沙漏线性刚度解一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        material_2d_j2_isotropic, 0),
                    "构造二维减缩组合载荷塑性算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_pl_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-5,
                  "二维减缩组合载荷塑性应满足残差");
        max_peeq = 0.0;
        for (i = 0; i < model.element_count; ++i) {
            int offset = (int)result.element_ip_offset[i];
            for (j = 0; j < result.element_ip_count[i]; ++j) {
                double value = result.element_equivalent_plastic_strain[
                    (size_t)offset + (size_t)j];
                if (value > max_peeq) {
                    max_peeq = value;
                }
            }
        }
        MAT_CHECK(max_peeq > 1.0e-4,
                  "二维减缩组合载荷应产生塑性应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_mat_case("mat_red_hg_distorted.inp", distorted_case,
                          &model, &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "畸变减缩网格非均匀载荷塑性应满足残差");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "畸变减缩单元应使用单点积分并产生塑性应变");
    reaction_sum_x = 0.0;
    reaction_sum_y = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        reaction_sum_x += result.reactions[node * 3];
        reaction_sum_y += result.reactions[node * 3 + 1];
    }
    MAT_CHECK(fabs(reaction_sum_x) < 1.0e-4 &&
                  fabs(reaction_sum_y + 50.0) < 1.0e-4,
              "畸变减缩网格反力应与外载平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_mat_case("mat_red_hg_step.inp", step_case, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "阶跃位移畸变减缩网格塑性应满足残差");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "阶跃位移畸变减缩单元应使用单点积分并产生塑性应变");
    reaction_sum_x = 0.0;
    reaction_sum_y = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        reaction_sum_x += result.reactions[node * 3];
        reaction_sum_y += result.reactions[node * 3 + 1];
    }
    MAT_CHECK(fabs(reaction_sum_x) < 1.0e-4 &&
                  fabs(reaction_sum_y + 50.0) < 1.0e-4,
              "阶跃位移畸变减缩网格反力应与外载平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维减缩单元 CPS4R 与 CPE4R 的循环加载-卸载-再加载、残余、反力、
 * 一致切线和结果输出。
 * CPS4R 两单元条带在平面应力单轴循环下检查 σxx、σyy=σzz=0、横向和面外
 * 应变、PEEQ、塑性应变、加载保持一致性、卸载残余以及 DAT/FRD、节点 PEEQ
 * 和应力外推；CPE4R 两单元条带在平面应变循环下检查 σyy=0、σzz 约束应力、
 * εzz=0、加载保持一致性、卸载残余和反力平衡。
 */
void test_2d_reduced_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const cload =
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n";
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    const double stress_peak = 260.0;
    const double peeq_peak = 0.06;
    const double strain_axial = 260.0 / 200000.0 + peeq_peak;
    const double strain_lateral = -0.3 * 260.0 / 200000.0 -
                                  0.5 * peeq_peak;
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double cycle_stress[6];
    double cycle_strain[6];
    double cycle_plastic[6];
    double cycle_peeq;
    double cycle_u;
    double residual_stress[6];
    double residual_strain[6];
    double residual_peeq;
    double nodal_peeq[64];
    double reaction_left;
    double reaction_right;
    size_t base_index;
    int status;
    int i;
    int j;
    int e;

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_cycle, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, file_block),
                "构造 CPS4R 循环塑性输入失败");
    status = run_mat_case("mat_cps4r_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 循环塑性应标记材料非线性并满足残差");
    MAT_CHECK(result.history_count > 0,
              "CPS4R 循环应记录增量历史");
    for (e = 0; e < model.element_count; ++e) {
        MAT_CHECK(result.element_ip_count[e] == 1,
                  "CPS4R 单元应记录一个积分点结果");
    }
    for (j = 0; j < 6; ++j) {
        cycle_stress[j] = result.element_stress[j];
        cycle_strain[j] = result.element_strain[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u = result.displacements[2 * 3];
    MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                  fabs(cycle_stress[1]) < 1.0e-5 &&
                  fabs(cycle_stress[2]) < 1.0e-6,
              "CPS4R 循环峰值应得到 σxx=260、σyy≈0 和 σzz≈0");
    MAT_CHECK(fabs(cycle_strain[0] - strain_axial) < 1.0e-7 &&
                  fabs(cycle_strain[1] - strain_lateral) < 1.0e-7 &&
                  fabs(cycle_strain[2] - strain_lateral) < 1.0e-7,
              "CPS4R 循环应变应满足单轴解析横向和面外收缩");
    MAT_CHECK(fabs(cycle_peeq - peeq_peak) < 1.0e-7,
              "CPS4R 循环 PEEQ 应等于单轴解析值");
    MAT_CHECK(fabs(cycle_plastic[0] - peeq_peak) < 1.0e-6 &&
                  fabs(cycle_plastic[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                  fabs(cycle_plastic[2] + 0.5 * peeq_peak) < 1.0e-6,
              "CPS4R 循环塑性应变应满足不可压缩单轴解析值");
    MAT_CHECK(fabs(cycle_u - strain_axial * 2.0) < 1.0e-6,
              "CPS4R 循环右端位移应符合轴向应变");
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        base_index = (size_t)offset * 6;
        MAT_CHECK(fabs(result.element_stress[base_index] - stress_peak) <
                      1.0e-4 &&
                      fabs(result.element_stress[base_index + 1]) < 1.0e-5 &&
                      fabs(result.element_stress[base_index + 2]) < 1.0e-6,
                  "CPS4R 各单元积分点应力应一致且面外为零");
        MAT_CHECK(fabs(result.element_strain[base_index + 2] -
                       strain_lateral) < 1.0e-7,
                  "CPS4R 各单元积分点面外总应变应一致");
    }
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
              "CPS4R 循环固定端反力应平衡 260 轴向载荷");
    snprintf(base, sizeof(base), "%s/mat_cps4r_strip_cycle",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements") &&
                  file_contains(path, "stresses") &&
                  file_contains(path, "strains") &&
                  file_contains(path, "equivalent plastic strain"),
              "CPS4R 塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "CPS4R 塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取 CPS4R 塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                  "CPS4R FRD 节点 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-6,
                  "CPS4R 节点平均 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] - stress_peak) <
                      1.0e-4 * stress_peak,
                  "CPS4R 节点平均应力应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5 &&
                      fabs(result.nodal_strain[i * 6 + 2] -
                           strain_lateral) < 1.0e-6,
                  "CPS4R 节点外推面外应力和应变应一致");
    }
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(point.tangent[i * 6 + j] -
                           point.tangent[j * 6 + i]) <=
                          1.0e-6 * fmax(1.0,
                                        fabs(point.tangent[i * 6 + j])),
                      "CPS4R 材料切线应对称");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_hold, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPS4R 加载保持输入失败");
    status = run_mat_case("mat_cps4r_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "CPS4R 弹性卸载再加载后的 PEEQ 应与保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                      fabs(result.element_plastic_strain[j] -
                           cycle_plastic[j]) <= 1.0e-6 &&
                      fabs(result.element_strain[j] - cycle_strain[j]) <=
                          1.0e-6,
                  "CPS4R 弹性卸载再加载后的应力和应变应与参考一致");
    }
    MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
              "CPS4R 弹性卸载再加载后的位移应与参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_unload, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPS4R 卸载塑性输入失败");
    status = run_mat_case("mat_cps4r_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "CPS4R 卸载塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        residual_stress[j] = result.element_stress[j];
        residual_strain[j] = result.element_strain[j];
    }
    residual_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                  fabs(residual_stress[1]) < 1.0e-5 &&
                  fabs(residual_stress[2]) < 1.0e-6,
              "CPS4R 卸载到零外载后应力应回到零");
    MAT_CHECK(fabs(residual_peeq - peeq_peak) < 1.0e-7 &&
                  fabs(residual_strain[0] - peeq_peak) < 1.0e-6 &&
                  fabs(residual_strain[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                  fabs(residual_strain[2] + 0.5 * peeq_peak) < 1.0e-6,
              "CPS4R 卸载后应保留塑性应变且无弹性应变");
    MAT_CHECK(fabs(result.displacements[2 * 3] -
                   peeq_peak * 2.0) < 1.0e-6,
              "CPS4R 卸载后应保留轴向残余位移");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-4 &&
                  fabs(reaction_right) < 1.0e-4,
              "CPS4R 卸载到零外载后两端反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_cycle, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 循环塑性输入失败");
    status = run_mat_case("mat_cpe4r_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 循环塑性应标记材料非线性并满足残差");
    for (e = 0; e < model.element_count; ++e) {
        MAT_CHECK(result.element_ip_count[e] == 1,
                  "CPE4R 单元应记录一个积分点结果");
    }
    for (j = 0; j < 6; ++j) {
        cycle_stress[j] = result.element_stress[j];
        cycle_strain[j] = result.element_strain[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u = result.displacements[2 * 3];
    MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                  fabs(cycle_stress[1]) < 1.0e-5 &&
                  cycle_stress[2] > 0.0,
              "CPE4R 循环应得到 σxx=260、σyy≈0 和正的 σzz 约束应力");
    MAT_CHECK(fabs(cycle_strain[2]) < 1.0e-10 &&
                  cycle_strain[0] > 0.0,
              "CPE4R 循环应满足 εzz=0 和正轴向应变");
    MAT_CHECK(cycle_peeq > 0.02,
              "CPE4R 循环应产生显著等效塑性应变");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
              "CPE4R 循环固定端反力应平衡 260 轴向载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_hold, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 加载保持输入失败");
    status = run_mat_case("mat_cpe4r_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "CPE4R 弹性卸载再加载后的 PEEQ 应与保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                      fabs(result.element_plastic_strain[j] -
                           cycle_plastic[j]) <= 1.0e-6 &&
                      fabs(result.element_strain[j] - cycle_strain[j]) <=
                          1.0e-6,
                  "CPE4R 弹性卸载再加载后的应力和应变应与参考一致");
    }
    MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
              "CPE4R 弹性卸载再加载后的位移应与参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_unload, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 卸载塑性输入失败");
    status = run_mat_case("mat_cpe4r_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "CPE4R 卸载塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        residual_stress[j] = result.element_stress[j];
    }
    residual_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                  fabs(residual_stress[1]) < 1.0e-5 &&
                  residual_stress[2] > 0.0 &&
                  residual_stress[2] < 200.0,
              "CPE4R 卸载到零外载后 σxx 和 σyy 为零且保留 σzz 残余应力");
    MAT_CHECK(fabs(residual_peeq - cycle_peeq) < 1.0e-7,
              "CPE4R 弹性卸载后 PEEQ 应保持峰值");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       cycle_plastic[j]) <= 1.0e-6,
                  "CPE4R 弹性卸载后塑性应变应保持峰值");
    }
    MAT_CHECK(result.displacements[2 * 3] > 0.04,
              "CPE4R 卸载后应保留轴向残余变形");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "CPE4R 卸载到零外载后两端 x 向反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

