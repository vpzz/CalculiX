#include "test_material_common.h"

/*
 * 测试二维平面应变和轴对称完全积分实体的 J2 塑性正例。
 * 覆盖 CPE3/CPE4/CPE6/CPE8 和 CAX3/CAX4/CAX6/CAX8 的应力、塑性应变、
 * 等效塑性应变、积分点数量和与材料点一致性；平面应变检查横向应力为零，
 * 轴对称单轴应力检查解析等效塑性应变和轴向应力。
 */
void test_2d_plastic_element_types(void)
{
    static const char *const plane_types[4] = {"CPE3", "CPE4", "CPE6",
                                               "CPE8"};
    static const char *const axisym_types[4] = {"CAX3", "CAX4", "CAX6",
                                                "CAX8"};
    const double expected_peeq = 1800.0 / 201000.0;
    const double expected_stress = 200.0 + 1000.0 * expected_peeq;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double peeq_ref;
    double sxx;
    double syy;
    double szz;
    int status;
    int i;
    int e;
    int ip;
    int j;

    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), plane_types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造平面应变塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_2d_type_%s.inp", plane_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应变塑性算例应标记材料非线性且残差满足要求");
        peeq_ref = result.element_equivalent_plastic_strain[
            result.element_ip_offset[0]];
        MAT_CHECK(peeq_ref > 0.0, "平面应变塑性应产生正等效塑性应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "平面应变单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                status = evaluate_material_point(&model, 0.0, strain,
                                                 &point, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_stress[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.stress[j]) <=
                                  1.0e-5 * fmax(1.0, fabs(fe)),
                              "平面应变积分点应力应与材料点更新一致");
                }
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] -
                               point.history.equivalent_plastic_strain) <=
                              1.0e-6,
                          "平面应变等效塑性应变应与材料点更新一致");
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_plastic_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.history.plastic_strain[j]) <=
                                  1.0e-5,
                              "平面应变塑性应变分量应与材料点更新一致");
                }
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] - peeq_ref) <
                              1.0e-10,
                          "平面应变各积分点等效塑性应变应一致");
            }
        }
        sxx = result.element_stress[0];
        syy = result.element_stress[1];
        szz = result.element_stress[2];
        MAT_CHECK(fabs(syy) < 1.0e-6 && sxx > 200.0 && szz > 0.0,
                  "平面应变单轴应力应为 σyy≈0 且 σxx 超过屈服");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), axisym_types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造轴对称塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_2d_type_%s.inp", axisym_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "轴对称塑性算例应标记材料非线性且残差满足要求");
        peeq_ref = result.element_equivalent_plastic_strain[
            result.element_ip_offset[0]];
        MAT_CHECK(peeq_ref > 0.0, "轴对称塑性应产生正等效塑性应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "轴对称单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                double fe_peeq = result.element_equivalent_plastic_strain[
                    (size_t)offset + (size_t)ip];
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                status = evaluate_material_point(&model, 0.0, strain,
                                                 &point, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_stress[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.stress[j]) <=
                                  1.0e-5 * fmax(1.0, fabs(fe)),
                              "轴对称积分点应力应与材料点更新一致");
                }
                MAT_CHECK(fabs(fe_peeq -
                               point.history.equivalent_plastic_strain) <=
                              1.0e-6,
                          "轴对称等效塑性应变应与材料点更新一致");
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_plastic_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.history.plastic_strain[j]) <=
                                  1.0e-5,
                              "轴对称塑性应变分量应与材料点更新一致");
                }
                MAT_CHECK(fabs(fe_peeq - peeq_ref) < 1.0e-10,
                          "轴对称各积分点等效塑性应变应一致");
            }
        }
        sxx = result.element_stress[0];
        syy = result.element_stress[1];
        szz = result.element_stress[2];
        MAT_CHECK(fabs(sxx) < 1.0e-5 && fabs(szz) < 1.0e-5,
                  "轴对称单轴应力径向和环向应力应为零");
        MAT_CHECK(fabs(syy - expected_stress) < 1.0e-5 &&
                      fabs(peeq_ref - expected_peeq) < 1.0e-8,
                  "轴对称单轴应力应满足解析应力和等效塑性应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试两单元平面应变带自由横向收缩条带的加载-卸载-再加载、卸载残余、
 * 一致切线以及 DAT/FRD 输出与节点外推。
 * 左端固定 x、节点 1 固定 y，右端节点受总轴向力 260；通过振幅实现加载-卸载-
 * 再加载，并与同载荷的加载后保持算例比较，确认卸载阶段为弹性且再加载恢复原状态。
 */
void test_plane_strain_plastic_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const cload_cycle =
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n";
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult perturbed;
    double perturbed_strain[6];
    double strain[6];
    double nodal_peeq[64];
    double cycle_stress[6];
    double cycle_plastic[6];
    double ref_stress[6];
    double ref_plastic[6];
    double cycle_peeq;
    double ref_peeq;
    double cycle_u_right;
    double cycle_u_mid;
    double cycle_v_top;
    double reaction_left;
    double reaction_right;
    double delta;
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_cycle, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, file_block),
                "构造平面应变循环塑性输入失败");
    status = run_mat_case("mat_2d_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应变循环塑性应标记材料非线性并满足残差");
    MAT_CHECK(result.history_count > 0, "平面应变循环应记录增量历史");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
        cycle_stress[j] = result.element_stress[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u_right = result.displacements[2 * 3];
    cycle_u_mid = result.displacements[1 * 3];
    cycle_v_top = result.displacements[3 * 3 + 1];
    MAT_CHECK(fabs(cycle_stress[0] - 260.0) < 1.0e-5 &&
                  fabs(cycle_stress[1]) < 1.0e-6 && cycle_stress[2] > 0.0,
              "平面应变自由横向条带应得到 σxx=260、σyy≈0 和平面应变 σzz");
    MAT_CHECK(cycle_peeq > 0.02,
              "平面应变自由横向循环应产生显著等效塑性应变");
    for (i = 0; i < 8; ++i) {
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-10,
                  "平面应变条带各积分点塑性历史应一致");
    }
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left + 260.0) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "平面应变循环固定端反力应平衡 260 轴向载荷");
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(point.tangent[i * 6 + j] -
                           point.tangent[j * 6 + i]) <=
                          1.0e-6 * fmax(1.0, fabs(point.tangent[i * 6 + j])),
                      "平面应变塑性材料切线应对称");
        }
    }
    memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
    perturbed_strain[0] += 1.0e-7;
    status = evaluate_material_point(&model, 0.0, perturbed_strain,
                                     &perturbed, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        delta = (perturbed.stress[i] - point.stress[i]) / 1.0e-7;
        MAT_CHECK(fabs(delta - point.tangent[i * 6]) <=
                      1.0e-3 * fmax(1.0, fabs(point.tangent[i * 6])),
                  "平面应变塑性切线应与应力差分一致");
    }
    snprintf(base, sizeof(base), "%s/mat_2d_strip_cycle", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements") &&
                  file_contains(path, "stresses") &&
                  file_contains(path, "strains") &&
                  file_contains(path, "equivalent plastic strain"),
              "二维塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "二维塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                  "二维塑性 FRD 节点 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-6,
                  "二维塑性节点平均 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] - cycle_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[0])),
                  "二维塑性节点平均应力应与积分点一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_hold, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, ""),
                "构造平面应变加载保持参考输入失败");
    status = run_mat_case("mat_2d_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        ref_stress[j] = result.element_stress[j];
        ref_plastic[j] = result.element_plastic_strain[j];
    }
    ref_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(cycle_peeq - ref_peeq) < 1.0e-7,
              "弹性卸载再加载后的 PEEQ 应与加载保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(cycle_stress[j] - ref_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(ref_stress[j])),
                  "弹性卸载再加载后的应力应与加载保持参考一致");
        MAT_CHECK(fabs(cycle_plastic[j] - ref_plastic[j]) <= 1.0e-6,
                  "弹性卸载再加载后的塑性应变应与加载保持参考一致");
    }
    MAT_CHECK(fabs(cycle_u_right - result.displacements[2 * 3]) < 1.0e-8 &&
                  fabs(cycle_u_mid - result.displacements[1 * 3]) < 1.0e-8 &&
                  fabs(cycle_v_top - result.displacements[3 * 3 + 1]) <
                      1.0e-8,
              "弹性卸载再加载后的位移应与加载保持参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_unload, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, ""),
                "构造平面应变卸载塑性输入失败");
    status = run_mat_case("mat_2d_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "卸载塑性应满足残差");
    MAT_CHECK(fabs(result.element_stress[0]) < 1.0e-5 &&
                  fabs(result.element_stress[1]) < 1.0e-5,
              "卸载到零轴向外载后 σxx 和 σyy 应回到零");
    MAT_CHECK(result.element_stress[2] > 0.0 &&
                  result.element_stress[2] < 200.0,
              "卸载后平面应变约束应保留低于屈服的 σzz 残余应力");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "弹性卸载后等效塑性应变应保持峰值");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       cycle_plastic[j]) <= 1.0e-6,
                  "弹性卸载后塑性应变分量应保持峰值");
    }
    MAT_CHECK(result.displacements[2 * 3] > 0.04 &&
                  result.displacements[3 * 3 + 1] < -0.02,
              "卸载后应保留轴向和横向残余变形");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "卸载到零外载后两端 x 向反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应变与三维实体在相同单轴应变循环路径下的一致性和随动/混合硬化历史。
 * 两单元平面应变条带和同构两单元 C3D8 条带均在 y 和 z 约束下沿 x 施加反转
 * 循环指定位移，比较最终应力、塑性应变、等效塑性应变、位移和材料点重放。
 */
void test_plane_strain_vs_3d_cyclic(void)
{
    const char *material_blocks[2];
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.6,0.,0.8,-1.,1.,-1.\n";
    static const char *const boundary_2d =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_3d =
        "*BOUNDARY\nNALL,2,3\nLEFT,1,1\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.01\n";
    const double peak_strain = 0.005;
    char text[8192];
    char name[128];
    CcxModel model2;
    CcxAnalysisSpec spec2;
    CcxStaticResult result2;
    CcxError error;
    CcxMaterialPointResult replay;
    double stress2[6];
    double plastic2[6];
    double peeq2;
    double u_right2;
    double u_mid2;
    double stress3[6];
    double plastic3[6];
    double peeq3;
    double u_right3;
    int status;
    int material_index;
    int i;
    int j;

    material_blocks[0] = material_2d_j2_kinematic;
    material_blocks[1] = material_2d_j2_combined;
    for (material_index = 0; material_index < 2; ++material_index) {
        MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                                  material_blocks[material_index],
                                  plane_strip_section_2d, boundary_2d,
                                  amplitude, "", "*STATIC",
                                  "0.05,1.,1e-6,0.05", "", "",
                                  print_block_2d_default, ""),
                    "构造平面应变循环对比输入失败");
        snprintf(name, sizeof(name), "mat_2d_vs_3d_cycle_%d_2d.inp",
                 material_index);
        status = run_mat_case(name, text, &model2, &spec2, &result2, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result2.max_free_residual < 1.0e-6,
                  "平面应变循环对比应满足残差");
        stress2[0] = result2.element_stress[0];
        for (j = 0; j < 6; ++j) {
            stress2[j] = result2.element_stress[j];
            plastic2[j] = result2.element_plastic_strain[j];
        }
        peeq2 = result2.element_equivalent_plastic_strain[0];
        u_right2 = result2.displacements[2 * 3];
        u_mid2 = result2.displacements[1 * 3];
        MAT_CHECK(fabs(u_right2 + 0.01) < 1.0e-8 &&
                      fabs(u_mid2 + 0.005) < 1.0e-8,
                  "平面应变循环终态位移应与反转振幅一致");
        for (i = 0; i < 8; ++i) {
            MAT_CHECK(fabs(result2.element_equivalent_plastic_strain[i] -
                           peeq2) < 1.0e-9,
                      "平面应变循环各积分点历史应一致");
        }
        MAT_REQUIRE(replay_2d_axial_strain(&model2, &result2, peak_strain, 1,
                                           0.0, 0.0, &replay,
                                           &error) == CCX_OK,
                    error.message);
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(stress2[j] - replay.stress[j]) <=
                          1.0e-5 * fmax(1.0, fabs(replay.stress[j])) &&
                          fabs(plastic2[j] - replay.history.plastic_strain[j]) <=
                              1.0e-5,
                      "随动/混合硬化循环应力应与材料点重放一致");
        }
        MAT_CHECK(fabs(peeq2 - replay.history.equivalent_plastic_strain) <
                      1.0e-7,
                  "随动/混合硬化循环 PEEQ 应与材料点重放一致");
        ccx_static_result_free(&result2);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), solid_strip_mesh_2d,
                                  material_blocks[material_index],
                                  solid_strip_section_2d, boundary_3d,
                                  amplitude, "", "*STATIC",
                                  "0.05,1.,1e-6,0.05", "", "",
                                  print_block_2d_default, ""),
                    "构造三维循环对比输入失败");
        snprintf(name, sizeof(name), "mat_2d_vs_3d_cycle_%d_3d.inp",
                 material_index);
        status = run_mat_case(name, text, &model2, &spec2, &result2, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result2.max_free_residual < 1.0e-6,
                  "三维循环对比应满足残差");
        for (j = 0; j < 6; ++j) {
            stress3[j] = result2.element_stress[j];
            plastic3[j] = result2.element_plastic_strain[j];
        }
        peeq3 = result2.element_equivalent_plastic_strain[0];
        u_right3 = result2.displacements[8 * 3];
        MAT_CHECK(fabs(u_right3 + 0.01) < 1.0e-8,
                  "三维循环终态位移应与平面应变一致");
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(stress3[j] - stress2[j]) <=
                          1.0e-5 * fmax(1.0, fabs(stress2[j])),
                      "三维与平面应变循环应力应一致");
            MAT_CHECK(fabs(plastic3[j] - plastic2[j]) <= 1.0e-5,
                      "三维与平面应变循环塑性应变应一致");
        }
        MAT_CHECK(fabs(peeq3 - peeq2) < 1.0e-7,
                  "三维与平面应变循环 PEEQ 应一致");
        ccx_static_result_free(&result2);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);
    }
}

/*
 * 测试轴对称圆柱单轴拉伸、压缩和径向约束 J2 塑性。
 * 自由径向单轴应力与解析材料点逐点比较并检查径向位移线性、端面反力；
 * 径向约束状态检查环向应力对径向节点反力的 2*pi*r 积分贡献。
 */
void test_axisymmetric_plastic_uniaxial_and_hoop(void)
{
    static const char *const boundary_tension =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n";
    static const char *const boundary_compression =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,-0.01\n";
    static const char *const boundary_constrained =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cload_constrained =
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n";
    const double pi = 3.14159265358979323846;
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialPointResult point;
    double strain[6];
    double radial_strain;
    double reaction_top;
    double reaction_bottom;
    double reaction_radial;
    double area;
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_tension, "",
                              "", "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                              print_block_2d_default, ""),
                "构造轴对称拉伸塑性输入失败");
    status = run_mat_case("mat_2d_cax4_tension.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "轴对称拉伸应来自材料非线性并满足残差");
    ccx_error_init(&error);
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_axisym_radial_strain(&resolved, 0.01, &radial_strain,
                                            &point, &error),
                error.message);
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - radial_strain) < 1.0e-8 &&
                  fabs(strain[1] - 0.01) < 1.0e-10 &&
                  fabs(strain[2] - radial_strain) < 1.0e-8 &&
                  fabs(strain[3]) < 1.0e-10 &&
                  fabs(strain[4]) < 1.0e-10 &&
                  fabs(strain[5]) < 1.0e-10,
              "轴对称单轴应力应变应满足径向等于环向应变");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称自由径向应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7 &&
                  point.stress[0] < 1.0e-5 && point.stress[2] < 1.0e-5,
              "轴对称自由径向应力和 PEEQ 应与材料点一致");
    MAT_CHECK(fabs(result.displacements[0] - radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[1 * 3] -
                       2.0 * radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[2 * 3] -
                       2.0 * radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[3 * 3] - radial_strain) <
                      1.0e-8,
              "轴对称径向位移应与半径成线性比例");
    area = 3.0 * pi;
    reaction_top = result.reactions[2 * 3 + 1] + result.reactions[3 * 3 + 1];
    MAT_CHECK(fabs(reaction_top - point.stress[1] * area) <=
                  1.0e-5 * fmax(1.0, fabs(point.stress[1] * area)),
              "轴对称拉伸顶面反力应等于轴向应力乘面积");
    reaction_radial = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_radial += result.reactions[i * 3];
    }
    MAT_CHECK(fabs(reaction_radial) < 1.0e-6,
              "轴对称自由径向节点反力总和应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_compression, "",
                              "", "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                              print_block_2d_default, ""),
                "构造轴对称压缩塑性输入失败");
    status = run_mat_case("mat_2d_cax4_compression.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_axisym_radial_strain(&resolved, -0.01, &radial_strain,
                                            &point, &error),
                error.message);
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[1] + 0.01) < 1.0e-10 &&
                  fabs(strain[0] - radial_strain) < 1.0e-8 &&
                  strain[0] > 0.0,
              "轴对称压缩应产生径向膨胀");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称压缩应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7 &&
                  point.stress[1] < -200.0,
              "轴对称压缩 PEEQ 和轴向压应力应符合解析状态");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_constrained, "",
                              "", "*STATIC,DIRECT", "0.1,1.,0.1,0.1",
                              cload_constrained, "", print_block_2d_default,
                              ""),
                "构造轴对称径向约束塑性输入失败");
    status = run_mat_case("mat_2d_cax4_hoop.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "轴对称径向约束塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称径向约束应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_stress[0] - result.element_stress[2]) <
                      1.0e-6 &&
                  result.element_stress[1] > result.element_stress[0] &&
                  result.element_equivalent_plastic_strain[0] > 0.0,
              "轴对称径向约束径向与环向应力应相等且轴向应力更大");
    reaction_radial = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_radial += result.reactions[i * 3];
    }
    MAT_CHECK(fabs(reaction_radial -
                   2.0 * pi * result.element_stress[2]) <=
                  1.0e-5 * fmax(1.0, fabs(2.0 * pi *
                                         result.element_stress[2])),
              "轴对称环向应力对径向反力的贡献应满足 2*pi*sigma_theta");
    reaction_bottom = result.reactions[0 * 3 + 1] + result.reactions[1 * 3 + 1];
    reaction_top = result.reactions[2 * 3 + 1] + result.reactions[3 * 3 + 1];
    MAT_CHECK(fabs(reaction_bottom + 5000.0) < 1.0e-4 &&
                  fabs(reaction_top) < 1.0e-4,
              "轴对称径向约束底面反力应平衡 5000 轴向载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维平面应变塑性在初始温度和温度 ramp 下的行为及结果输出。
 * 初始温度 100 算例与 100 度温度相关塑性材料点比较；0 到 100 度温度 ramp
 * 算例按增量历史重放材料点，并检查 NT/ROT/PEEQ 的 DAT/FRD 输出和节点外推。
 */
void test_2d_plastic_temperature(void)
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
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult replay;
    double strain[6];
    double nodal_peeq[64];
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              initial_temperature_material,
                              plane_strip_section_2d, boundary_initial,
                              "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", "",
                              print_block_2d_default, ""),
                "构造初始温度二维塑性输入失败");
    status = run_mat_case("mat_2d_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "初始温度二维塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 100.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "初始温度二维塑性应力应与 100 度材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7,
              "初始温度二维塑性 PEEQ 应与材料点一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              boundary_ramp, "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", temperature_step,
                              print_block, file_block),
                "构造温度 ramp 二维塑性输入失败");
    status = run_mat_case("mat_2d_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "温度 ramp 二维塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10 &&
                  fabs(strain[2]) < 1.0e-10,
              "温度 ramp 二维塑性总应变应符合指定位移");
    MAT_REQUIRE(replay_2d_axial_strain(&model, &result, 0.01, 0, 0.0, 100.0,
                                       &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "温度 ramp 二维塑性应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "温度 ramp 二维塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "温度 ramp 二维塑性 PEEQ 应与增量历史重放一致");
    snprintf(base, sizeof(base), "%s/mat_2d_temp_ramp", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time"),
              "二维塑性 DAT 应包含节点温度块");
    MAT_CHECK(file_contains(path, "         1  1.000000E+02"),
              "二维塑性 DAT 节点总温度应为 100");
    MAT_CHECK(file_contains(path, "rotations (rotx,roty,rotz)"),
              "二维塑性 DAT 应包含节点转角块");
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "二维塑性 DAT 应包含 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "二维塑性 FRD 应包含位移、转角、温度、应力和应变块");
    MAT_CHECK(file_contains(path, " -1         1 1.00000E+02"),
              "二维塑性 FRD 节点温度应为 100");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "二维塑性温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "二维塑性温度算例节点应力外推应一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维实体材料非线性的错误边界：超弹性、几何非线性以及接触/绑定组合
 * 均应明确报错；二维 Norton 蠕变正例由阶段32测试覆盖。
 */
void test_2d_plastic_rejections(void)
{
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    static const char *const name_prefix = "mat_2d_reject_";
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    {
        static const char *const types[10] = {
            "CPE4", "CAX4", "CPS3", "CPS4", "CPS6",
            "CPS8", "CPE4R", "CPS4R", "CAX4R", "CAX8R"
        };
        for (i = 0; i < 10; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           hyper_material, ""),
                        "构造二维超弹性拒绝算例失败");
            snprintf(name, sizeof(name), "%shyper_%s.inp", name_prefix,
                     types[i]);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_CHECK(status != CCX_OK &&
                          strstr(error.message, "HYPERELASTIC") != NULL,
                      "二维实体超弹性应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           material_2d_j2_isotropic,
                                           ",NLGEOM"),
                        "构造二维 NLGEOM 拒绝算例失败");
            snprintf(name, sizeof(name), "%snlgeom_%s.inp", name_prefix,
                     types[i]);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_CHECK(status != CCX_OK &&
                          strstr(error.message, "二维实体") != NULL,
                      "二维实体几何非线性应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const types[4] = {"CPE4", "CPS4", "CPE4R",
                                             "CPS4R"};
        int j;
        for (i = 0; i < 4; ++i) {
            for (j = 0; j < 2; ++j) {
                MAT_REQUIRE(build_2d_contact_case_text(text, sizeof(text), j,
                                                       types[i]),
                            "构造二维接触/绑定拒绝算例失败");
                snprintf(name, sizeof(name), "%scontact_%s_%d.inp",
                         name_prefix, types[i], j);
                status = run_mat_case(name, text, &model, &spec, &result,
                                      &error);
                MAT_CHECK(status != CCX_OK &&
                              strstr(error.message, "接触或绑定") != NULL,
                          "二维实体与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试二维线弹性与含未屈服塑性材料的小应变非线性路径结果一致。
 * 覆盖平面应变条带和轴对称径向约束载荷两种路径，确认既有线性二维结果不变。
 */
void test_2d_plastic_linear_regression(void)
{
    static const char *const high_yield_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e12,0.\n2.e12,0.1\n";
    static const char *const boundary_plane =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_axisym =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cload_axisym =
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n";
    char text[8192];
    CcxModel model_linear;
    CcxAnalysisSpec spec_linear;
    CcxStaticResult result_linear;
    CcxModel model_nonlinear;
    CcxAnalysisSpec spec_nonlinear;
    CcxStaticResult result_nonlinear;
    CcxError error;
    int status;
    int i;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_elastic, plane_strip_section_2d,
                              boundary_plane, "", "", "*STATIC", "1.,1.",
                              "", "", print_block_2d_default, ""),
                "构造平面应变线性回归输入失败");
    status = run_mat_case("mat_2d_linear_plane.inp", text, &model_linear,
                          &spec_linear, &result_linear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              high_yield_material, plane_strip_section_2d,
                              boundary_plane, "", "", "*STATIC,DIRECT",
                              "1.,1.,1.,1.", "", "", print_block_2d_default,
                              ""),
                "构造平面应变高屈服非线性回归输入失败");
    status = run_mat_case("mat_2d_nonlinear_plane.inp", text,
                          &model_nonlinear, &spec_nonlinear,
                          &result_nonlinear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6 * 3; ++i) {
        MAT_CHECK(fabs(result_linear.displacements[i] -
                       result_nonlinear.displacements[i]) < 1.0e-8,
                  "平面应变线性和未屈服非线性位移应一致");
    }
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(result_linear.element_stress[i] -
                       result_nonlinear.element_stress[i]) <
                      1.0e-5 * fmax(1.0,
                                    fabs(result_linear.element_stress[i])),
                  "平面应变线性和未屈服非线性应力应一致");
    }
    MAT_CHECK(result_nonlinear.element_equivalent_plastic_strain[0] < 1.0e-12,
              "未屈服非线性路径不应产生塑性应变");
    ccx_static_result_free(&result_linear);
    ccx_analysis_spec_free(&spec_linear);
    ccx_model_free(&model_linear);
    ccx_static_result_free(&result_nonlinear);
    ccx_analysis_spec_free(&spec_nonlinear);
    ccx_model_free(&model_nonlinear);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_elastic, axisym_quad_section_2d,
                              boundary_axisym, "", "", "*STATIC", "1.,1.",
                              cload_axisym, "", print_block_2d_default, ""),
                "构造轴对称线性回归输入失败");
    status = run_mat_case("mat_2d_linear_cax.inp", text, &model_linear,
                          &spec_linear, &result_linear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              high_yield_material, axisym_quad_section_2d,
                              boundary_axisym, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", cload_axisym, "",
                              print_block_2d_default, ""),
                "构造轴对称高屈服非线性回归输入失败");
    status = run_mat_case("mat_2d_nonlinear_cax.inp", text,
                          &model_nonlinear, &spec_nonlinear,
                          &result_nonlinear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 4 * 3; ++i) {
        MAT_CHECK(fabs(result_linear.displacements[i] -
                       result_nonlinear.displacements[i]) < 1.0e-8,
                  "轴对称线性和未屈服非线性位移应一致");
    }
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(result_linear.element_stress[i] -
                       result_nonlinear.element_stress[i]) <
                      1.0e-5 * fmax(1.0,
                                    fabs(result_linear.element_stress[i])),
                  "轴对称线性和未屈服非线性应力应一致");
    }
    ccx_static_result_free(&result_linear);
    ccx_analysis_spec_free(&spec_linear);
    ccx_model_free(&model_linear);
    ccx_static_result_free(&result_nonlinear);
    ccx_analysis_spec_free(&spec_nonlinear);
    ccx_model_free(&model_nonlinear);
}

