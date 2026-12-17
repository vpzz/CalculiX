#include "test_material_common.h"

/*
 * 测试组合 *PLASTIC+*CREEP 材料点更新、切线、历史提交/回滚和时间硬化。
 * 使用纯剪应变状态推导 n=1 的闭式等效黏塑性应变，检查各向同性/随动硬化、
 * 屈服阈值以下弹性、两步增量历史、卸载历史保持、温度相关蠕变解析以及
 * 有效切线分量。
 */
void test_stage114_viscoplastic_material(void)
{
    static const char *const iso_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n"
        "*PLASTIC\n5.,0.\n5.5,0.1\n*CREEP\n1e-3,1.,1.\n";
    static const char *const kin_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n"
        "*PLASTIC,HARDENING=KINEMATIC\n5.,0.\n6.,0.1\n"
        "*CREEP\n1e-3,1.,1.\n";
    static const char *const temp_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n*PLASTIC\n0.,0.\n"
        "*CREEP\n1e-4,1.,0.,0.\n3e-4,1.,0.,100.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial resolved;
    CcxMaterialHistory history, second_history, unload_history;
    CcxMaterialPointResult point, second, unload;
    CcxError error;
    double strain[6] = {0.0, 0.0, 0.0, 0.03, 0.0, 0.0};
    double elastic[6] = {0.0, 0.0, 0.0, 0.005, 0.0, 0.0};
    double unload_strain[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double shear = 400.0;
    double q_trial = sqrt(3.0) * shear * 0.03;
    double coeff = 1.0e-3 * 2.0 * 0.1;
    double delta = coeff * (q_trial - 5.0) /
                   (1.0 + coeff * (3.0 * shear + 5.0));
    double tan_delta = coeff * (q_trial - 5.0) /
                       (1.0 + coeff * (3.0 * shear + 10.0));
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), iso_material, "", "",
                                "1.,1.", "", 0.0),
                "构造各向同性组合材料解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_s114_iso.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_material_history_init(&history);
    status = ccx_material_viscoplastic_update(
        &model.materials[0], strain, &history, 0.1, 2.0, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(point.plastic == 1 &&
                  fabs(point.history.equivalent_plastic_strain - delta) <
                      1.0e-10 &&
                  fabs(point.history.equivalent_creep_strain - delta) <
                      1.0e-10 &&
                  fabs(point.history.plastic_strain[3] - delta * sqrt(3.0)) <
                      1.0e-9 &&
                  fabs(point.stress[3] -
                       (shear * 0.03 - shear * delta * sqrt(3.0))) < 1.0e-7 &&
                  fabs(point.tangent[3 * 6 + 3]) > 1.0e-6,
              "各向同性组合材料纯剪应力、PEEQ 与蠕变历史应符合闭式解");
    status = ccx_material_viscoplastic_update(
        &model.materials[0], elastic, &history, 0.1, 1.0, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(point.plastic == 0 &&
                  fabs(point.stress[3] - shear * 0.005) < 1.0e-10 &&
                  fabs(point.history.equivalent_plastic_strain) < 1.0e-15,
              "低于屈服面的试探应力应保持弹性且无黏塑性流动");
    status = ccx_material_viscoplastic_update(
        &model.materials[0], strain, &history, 0.1, 0.1, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    second_history = point.history;
    status = ccx_material_viscoplastic_update(
        &model.materials[0], strain, &second_history, 0.1, 0.2, &second,
        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(second.history.equivalent_plastic_strain >
                  point.history.equivalent_plastic_strain &&
                  second.stress[3] < point.stress[3],
              "第二步时间硬化蠕变应增加 PEEQ 并降低同应变下应力");
    unload_history = second.history;
    status = ccx_material_viscoplastic_update(
        &model.materials[0], unload_strain, &unload_history, 0.1, 0.3,
        &unload, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(unload.history.equivalent_plastic_strain -
                   second.history.equivalent_plastic_strain) < 1.0e-12 &&
                  unload_history.equivalent_plastic_strain ==
                      second.history.equivalent_plastic_strain,
              "卸载不应修改已提交历史且残余等效塑性应变保持");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), kin_material, "", "",
                                "1.,1.", "", 0.0),
                "构造随动硬化组合材料解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_s114_kin.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_material_history_init(&history);
    status = ccx_material_viscoplastic_update(
        &model.materials[0], strain, &history, 0.1, 2.0, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(point.history.equivalent_plastic_strain - tan_delta) <
                  1.0e-10 &&
                  fabs(point.history.back_stress[3] -
                       (10.0 * tan_delta / q_trial) * (shear * 0.03)) <
                      1.0e-7,
              "随动硬化组合材料的等效黏塑性应变与背应力应满足闭式解");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), temp_material, "", "",
                                "1.,1.", "", 0.0),
                "构造温度相关组合材料输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_s114_temp.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_resolve_temperature(&model.materials[0], 100.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_material_history_init(&history);
    status = ccx_material_viscoplastic_update(
        &resolved, strain, &history, 0.1, 1.0, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    {
        double expected = (3.0e-4 * 0.1 * q_trial) /
                          (1.0 + 3.0e-4 * 0.1 * 3.0 * shear);
        MAT_CHECK(fabs(point.history.equivalent_plastic_strain - expected) <
                      1.0e-10,
                  "温度相关 *CREEP 应按 100 度端值驱动组合黏塑性流动");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 测试二维 CPE/CPS/CAX 组合材料（零屈服 *PLASTIC + Norton 蠕变）恒轴力算例。
 * 复用既有二维恒轴力输入与解析参考，检查 CPE4、CPS4（含平面应力面外应变
 * 求解）和 CAX4 的应力/应变、位移、增量数与 PEEQ，并检查 DAT/FRD 输出块。
 */
void test_stage114_2d_combined(void)
{
    static const char *const material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n0.,0.\n*CREEP\n1e-3,1.,0.\n";
    static const char *const types[6] = {
        "CPE4", "CPS4", "CAX4", "CPE4R", "CPS4R", "CAX4R"
    };
    static const int families[6] = {0, 1, 2, 0, 1, 2};
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    const double pi = 3.14159265358979323846;
    char text[8192];
    char name[128];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error, strain_error, disp_error;
    int i;
    int status;

    for (i = 0; i < 6; ++i) {
        double force = (families[i] == 2) ? 30.0 * pi : 10.0;

        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), types[i], material, force, 4, "",
                        print_block_2d_default, file_block),
                    "构造二维组合材料恒轴力输入失败");
        snprintf(name, sizeof(name), "mat_s114_2d_%s.inp", types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 4 &&
                      result.max_free_residual < 1.0e-5,
                  "二维组合材料应完成固定增量并收敛");
        creep_reference_state(families[i], 10.0, 1000.0, 0.3, 1.0e-3, 1.0,
                              0.0, 4, 0.25, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        disp_error = creep_displacement_error(&model, &result, strain);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      (i >= 3 || disp_error < 1.0e-5),
                  "二维组合材料应力、应变和位移应符合 Norton 解析解");
        MAT_CHECK(result.element_equivalent_plastic_strain[0] > 1.0e-4 &&
                      fabs(result.element_plastic_strain[0]) +
                              fabs(result.element_plastic_strain[1]) >
                          1.0e-4,
                  "二维组合材料 PEEQ 与黏塑性应变应由蠕变流动产生");
        if (i == 1) {
            snprintf(base, sizeof(base), "%s/mat_s114_2d_%s",
                     g_mat_workdir, types[i]);
            status = ccx_output_write_results(&model, &spec, &result, base,
                                              &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            snprintf(path, sizeof(path), "%s.dat", base);
            MAT_CHECK(file_contains(path, "equivalent plastic strain") &&
                          file_contains(path, "stresses (elem"),
                      "二维组合材料 DAT 应写出应力与 PEEQ 块");
            snprintf(path, sizeof(path), "%s.frd", base);
            MAT_CHECK(file_contains(path, " -4  PE") &&
                          file_contains(path, " -4  STRESS"),
                      "二维组合材料 FRD 应写出应力与 PE 块");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
