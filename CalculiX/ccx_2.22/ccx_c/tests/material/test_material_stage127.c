#include "test_material_common.h"

/*
 * 解析一个包含给定材料块的三维立方体材料输入。
 * name：测试输入名；material：材料块文本；model、spec：输出模型与请求；
 * error：错误对象。返回值：成功返回 CCX_OK，输入构造或解析失败返回错误码。
 */
static int s127_parse_material(const char *name, const char *material,
                               CcxModel *model, CcxAnalysisSpec *spec,
                               CcxError *error)
{
    char text[8192];

    if (!build_cube_case(text, sizeof(text), material, "", "", "1.,1.", "",
                         0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "构造材料输入失败");
        return error->code;
    }
    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    return parse_mat_case(name, text, model, spec, error);
}

/*
 * 测试各向异性弹性 + Norton 蠕变材料点：纯剪解析、时间硬化历史、温度
 * 相关参数、各向同性塑性+蠕变以及非各向同性硬化组合拒绝。
 */
void test_stage127_anisotropic_creep_material_points(void)
{
    static const char *const creep_m0 =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*CREEP\n1.e-3,1.,0.\n";
    static const char *const creep_m1 =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*CREEP\n1.e-4,1.,1.\n";
    static const char *const temp_creep =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*CREEP\n1.e-3,1.,0.,0.\n3.e-3,1.,1.,100.\n";
    static const char *const plastic_creep =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*PLASTIC\n100.,0.\n*CREEP\n1.e-3,1.,0.\n";
    static const char *const kinematic_creep =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1000.,0.,1200.,0.,0.,900.,500.,400.,450.\n"
        "*PLASTIC,HARDENING=KINEMATIC\n100.,0.\n*CREEP\n1.e-3,1.,0.\n";
    const double shear_xy = 500.0;
    const double gamma = 0.03;
    const double q_trial = sqrt(3.0) * shear_xy * gamma;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult second;
    CcxMaterialPointResult unload;
    CcxError error;
    double strain[6] = {0.0, 0.0, 0.0, gamma, 0.0, 0.0};
    double zero_strain[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double coefficient;
    double delta;
    double expect_tangent;
    int status;

    MAT_REQUIRE(s127_parse_material("mat_s127_m0.inp", creep_m0, &model,
                                    &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    coefficient = 1.0e-3 * 0.1;
    delta = coefficient * q_trial / (1.0 + 3.0 * shear_xy * coefficient);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.1, 0.1, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    expect_tangent = shear_xy / (1.0 + 3.0 * shear_xy * coefficient);
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[3] -
                       shear_xy * (gamma - sqrt(3.0) * delta)) < 1.0e-8 &&
                  fabs(result.history.equivalent_creep_strain - delta) <
                      1.0e-10 &&
                  fabs(result.history.equivalent_plastic_strain - delta) <
                      1.0e-10 &&
                  fabs(result.history.creep_strain[3] -
                       sqrt(3.0) * delta) < 1.0e-9 &&
                  fabs(result.history.plastic_strain_rate - delta / 0.1) <
                      1.0e-8,
              "正交各向异性纯剪 Norton 蠕变应使用 G12 并满足解析回映与历史");
    MAT_CHECK(fabs(result.tangent[3 * 6 + 3] - expect_tangent) <
                  1.0e-5 * shear_xy &&
                  fabs(result.tangent[3 * 6 + 0]) < 1.0e-6,
              "正交各向异性蠕变切线应满足 n=1 解析一致切线");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(s127_parse_material("mat_s127_m1.inp", creep_m1, &model,
                                    &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    coefficient = 1.0e-4 * 0.1 * 0.1;
    delta = coefficient * q_trial / (1.0 + 3.0 * shear_xy * coefficient);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.1, 0.1, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    {
        double q_trial2 = q_trial - 3.0 * shear_xy * delta;
        double coefficient2 = 1.0e-4 * 0.2 * 0.1;
        double delta2 =
            coefficient2 * q_trial2 / (1.0 + 3.0 * shear_xy * coefficient2);

        status = ccx_material_solid_update_step(
            &model.materials[0], strain, &result.history, 0.1, 0.2, &second,
            &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(second.history.equivalent_creep_strain -
                       (delta + delta2)) < 1.0e-10 &&
                      fabs(second.stress[3] -
                           shear_xy * (gamma - sqrt(3.0) * (delta + delta2))) <
                          1.0e-8,
                  "时间硬化 m=1 的两步历史递推应符合解析解");
        status = ccx_material_solid_update_step(
            &model.materials[0], zero_strain, &second.history, 0.0, 0.2,
            &unload, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(unload.plastic == 0 &&
                      fabs(unload.stress[3] +
                           shear_xy * second.history.creep_strain[3]) <
                          1.0e-8 &&
                      fabs(unload.history.equivalent_creep_strain -
                           second.history.equivalent_creep_strain) < 1.0e-12 &&
                      fabs(unload.history.creep_strain[3] -
                           second.history.creep_strain[3]) < 1.0e-12,
                  "零时间增量卸载重构应保持蠕变历史并返回弹性回线应力");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(s127_parse_material("mat_s127_temp.inp", temp_creep, &model,
                                    &spec, &error) == CCX_OK,
                error.message);
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_material_history_init(&history);
    coefficient = 2.0e-3 * sqrt(0.25) * 0.2;
    {
        double gamma2 = 0.02;
        double q2 = sqrt(3.0) * shear_xy * gamma2;
        double delta_t = coefficient * q2 / (1.0 + 3.0 * shear_xy * coefficient);
        double strain2[6] = {0.0, 0.0, 0.0, gamma2, 0.0, 0.0};

        status = ccx_material_anisotropic_creep_update(
            &resolved, strain2, &history, 0.2, 0.25, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.history.equivalent_creep_strain - delta_t) <
                      1.0e-10 &&
                      fabs(result.stress[3] -
                           shear_xy * (gamma2 - sqrt(3.0) * delta_t)) <
                          1.0e-8,
                  "温度插值 A/n/m 与时间硬化 t^m 应共同驱动蠕变回映");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(s127_parse_material("mat_s127_plastic.inp", plastic_creep,
                                    &model, &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    {
        double gamma_p = 0.2;
        double strain_p[6] = {0.0, 0.0, 0.0, gamma_p, 0.0, 0.0};
        double q_p = sqrt(3.0) * shear_xy * gamma_p;
        coefficient = 1.0e-3 * 0.1;
        double delta_p = coefficient * (q_p - 100.0) /
                         (1.0 + 3.0 * shear_xy * coefficient);
        double q_new;

        status = ccx_material_anisotropic_creep_update(
            &model.materials[0], strain_p, &history, 0.1, 0.1, &result,
            &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        q_new = sqrt(3.0) * result.stress[3];
        MAT_CHECK(fabs(result.history.equivalent_plastic_strain - delta_p) <
                      1.0e-10 &&
                      fabs(q_new - (100.0 + delta_p / coefficient)) < 1.0e-7 &&
                      fabs(result.history.back_stress[3]) < 1.0e-12,
                  "各向异性各向同性塑性+蠕变应满足过应力一致性方程");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    {
        char text[8192];

        MAT_REQUIRE(build_cube_case(text, sizeof(text), kinematic_creep, "",
                                    "", "1.,1.", "", 0.0),
                    "构造随动硬化+蠕变拒绝输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_mat_case("mat_s127_kin_reject.inp", text, &model, &spec,
                                &error);
        MAT_CHECK(status != CCX_OK && strstr(error.message, "CREEP") != NULL,
                  "各向异性随动硬化塑性+蠕变应明确拒绝");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
