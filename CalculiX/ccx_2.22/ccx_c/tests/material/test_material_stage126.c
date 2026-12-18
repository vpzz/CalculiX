#include "test_material_common.h"

#define S126_ORTHO_ISO_NORMAL \
    "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n" \
    "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n" \
    "*PLASTIC\n100.,0.\n200.,0.1\n"

/*
 * 解析带三维立方体的材料输入文本。
 * name：测试输入名；material：材料块文本；model、spec、error：输出对象。
 * 返回值：成功返回 CCX_OK，输入构造或解析失败返回相应错误码。
 */
static int s126_parse_material(const char *name, const char *material,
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
 * 由应力与背应力计算 J2 等效应力 q=sqrt(3/2)|dev(sigma)-X|。
 * stress：六分量应力；back：六分量背应力。返回值：等效应力。
 */
static double s126_q(const double stress[6], const double back[6])
{
    double mean = (stress[0] + stress[1] + stress[2]) / 3.0;
    double sum = 0.0;
    int i;

    for (i = 0; i < 3; ++i) {
        double value = stress[i] - mean - back[i];
        sum += value * value;
    }
    for (i = 3; i < 6; ++i) {
        double value = stress[i] - back[i];
        sum += 2.0 * value * value;
    }
    return sqrt(1.5 * sum);
}

/*
 * 检查各向异性塑性切线与其应力中心差分的一致性。
 * material：材料；history：旧历史；strain：总应变；result：更新结果；
 * error：错误对象。返回值：一致返回 1，否则返回 0。
 */
static int s126_tangent_consistent(const CcxMaterial *material,
                                   const CcxMaterialHistory *history,
                                   const double strain[6],
                                   const CcxMaterialPointResult *result,
                                   CcxError *error)
{
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double plus_strain[6];
    double minus_strain[6];
    double scale = 1.0;
    double step;
    double max_tangent = 1.0;
    double max_diff = 0.0;
    int i;
    int j;

    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(strain[i]));
    }
    step = 1.0e-7 * scale;
    for (j = 0; j < 6; ++j) {
        memcpy(plus_strain, strain, sizeof(plus_strain));
        memcpy(minus_strain, strain, sizeof(minus_strain));
        plus_strain[j] += step;
        minus_strain[j] -= step;
        if (ccx_material_solid_update(material, plus_strain, history, &plus,
                                      error) != CCX_OK ||
            ccx_material_solid_update(material, minus_strain, history,
                                      &minus, error) != CCX_OK) {
            return 0;
        }
        for (i = 0; i < 6; ++i) {
            double finite =
                (plus.stress[i] - minus.stress[i]) / (2.0 * step);
            max_tangent = fmax(max_tangent, fabs(result->tangent[i * 6 + j]));
            max_diff = fmax(max_diff,
                            fabs(result->tangent[i * 6 + j] - finite));
        }
    }
    return max_diff <= 1.0e-5 * max_tangent;
}

/*
 * 测试各向异性弹性 + J2 塑性材料点：各向同性、随动、混合、软化、
 * 温度相关曲线、卸载与反向、切线一致性。
 */
void test_stage126_anisotropic_plastic_material_points(void)
{
    static const char *const kinematic_material =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n"
        "*PLASTIC,HARDENING=KINEMATIC\n100.,0.\n300.,0.1\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n"
        "*PLASTIC,HARDENING=COMBINED\n100.,0.\n200.,0.1\n"
        "*CYCLIC HARDENING\n80.,0.\n180.,0.1\n";
    static const char *const softening_material =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n"
        "*PLASTIC\n300.,0.\n290.,0.02\n";
    static const char *const temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200.,400.,1200.,400.,400.,1200.,500.,600.,700.\n"
        "*PLASTIC\n100.,0.,20.\n200.,0.1,20.\n"
        "300.,0.,100.\n400.,0.1,100.\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult unload;
    CcxMaterialPointResult reverse;
    CcxMaterial resolved;
    CcxError error;
    double strain[6] = {0.0, 0.0, 0.0, 0.2, 0.0, 0.0};
    double unload_strain[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double reverse_strain[6] = {0.0, 0.0, 0.0, -0.2, 0.0, 0.0};
    double uniaxial[6];
    double ep;
    double expect;
    const double shear_xy = 500.0;
    const double q_trial = sqrt(3.0) * shear_xy * 0.2;
    int status;

    MAT_REQUIRE(s126_parse_material("mat_s126_iso.inp",
                                    S126_ORTHO_ISO_NORMAL, &model, &spec,
                                    &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&model.materials[0], strain, &history,
                                       &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ep = (q_trial - 100.0) / (3.0 * shear_xy + 1000.0);
    expect = 100.0 + 1000.0 * ep;
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[3] - expect / sqrt(3.0)) < 1.0e-8 &&
                  fabs(result.stress[0]) < 1.0e-9 &&
                  fabs(result.history.plastic_strain[3] -
                       sqrt(3.0) * ep) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-10,
              "正交各向异性纯剪塑性应使用 G12 并满足解析返回映射");
    MAT_CHECK(s126_tangent_consistent(&model.materials[0], &history, strain,
                                      &result, &error),
              "正交各向异性塑性切线应与应力中心差分一致");

    /* 各向同性法向刚度下的三维单轴应力解析与塑性不可压缩。 */
    ep = (0.1 - 100.0 / 1000.0) / (1.0 + 1000.0 / 1000.0);
    uniaxial[0] = uniaxial[1] = -0.5 * ep - 0.25 * (100.0 + 1000.0 * ep) /
                                      1000.0;
    uniaxial[2] = 0.1;
    uniaxial[3] = uniaxial[4] = uniaxial[5] = 0.0;
    status = ccx_material_solid_update(&model.materials[0], uniaxial,
                                       &history, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[2] - (100.0 + 1000.0 * ep)) < 1.0e-8 &&
                  fabs(result.stress[0]) + fabs(result.stress[1]) < 1.0e-8 &&
                  fabs(result.history.plastic_strain[0] + 0.5 * ep) < 1.0e-9 &&
                  fabs(result.history.plastic_strain[2] - ep) < 1.0e-9,
              "三维单轴应力塑性应变应与解析解一致且保持体积不可压缩");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    /* 随动硬化、卸载与反向加载的背应力与 Bauschinger 效应。 */
    MAT_REQUIRE(s126_parse_material("mat_s126_kin.inp", kinematic_material,
                                    &model, &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&model.materials[0], strain, &history,
                                       &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ep = (q_trial - 100.0) / (3.0 * shear_xy + 2000.0);
    expect = 2000.0 * ep / sqrt(3.0);
    MAT_CHECK(fabs(result.history.back_stress[3] - expect) < 1.0e-8 &&
                  fabs(s126_q(result.stress, result.history.back_stress) -
                       100.0) < 1.0e-7,
              "随动硬化背应力与相对屈服条件应满足解析式");
    status = ccx_material_solid_update(&model.materials[0], unload_strain,
                                       &result.history, &unload, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(unload.plastic == 0 &&
                  fabs(unload.stress[3] -
                       shear_xy * (0.0 - result.history.plastic_strain[3])) <
                      1.0e-8 &&
                  fabs(unload.history.back_stress[3] - expect) < 1.0e-8,
              "随动硬化卸载应保持背应力与塑性应变并符合弹性回线");
    status = ccx_material_solid_update(&model.materials[0], reverse_strain,
                                       &unload.history, &reverse, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(reverse.plastic == 1 &&
                  fabs(s126_q(reverse.stress, reverse.history.back_stress) -
                       100.0) < 1.0e-7 &&
                  reverse.history.equivalent_plastic_strain >
                      unload.history.equivalent_plastic_strain &&
                  fabs(reverse.stress[3]) < fabs(result.stress[3]) + 1.0e-9,
              "反向加载应体现随动硬化背应力偏移与反向屈服");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    /* 混合硬化（*CYCLIC HARDENING）纯剪解析。 */
    MAT_REQUIRE(s126_parse_material("mat_s126_comb.inp", combined_material,
                                    &model, &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    status = ccx_material_solid_update(&model.materials[0], strain, &history,
                                       &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ep = (q_trial - 80.0) / (3.0 * shear_xy + 2000.0);
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) < 1.0e-10 &&
                  fabs(result.history.back_stress[3] -
                       1000.0 * ep / sqrt(3.0)) < 1.0e-8 &&
                  fabs(s126_q(result.stress, result.history.back_stress) -
                       (80.0 + 1000.0 * ep)) < 1.0e-7,
              "混合硬化循环曲线与随动曲线应组合满足解析式");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    /* 软化曲线纯剪解析（|H|<3G 时存在有效返回映射根）。 */
    MAT_REQUIRE(s126_parse_material("mat_s126_soft.inp", softening_material,
                                    &model, &spec, &error) == CCX_OK,
                error.message);
    ccx_material_history_init(&history);
    {
        double soft_strain[6] = {0.0, 0.0, 0.0, 0.5, 0.0, 0.0};
        double q_soft = sqrt(3.0) * shear_xy * 0.5;

        status = ccx_material_solid_update(&model.materials[0], soft_strain,
                                           &history, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        ep = (q_soft - 300.0) / (3.0 * shear_xy - 500.0);
        MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-9 &&
                      fabs(s126_q(result.stress, result.history.back_stress) -
                           (300.0 - 500.0 * ep)) < 1.0e-7,
                  "正交各向异性软化塑性应求出有效负斜率返回映射根");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    /* 温度相关 *PLASTIC 曲线按解析温度取值。 */
    MAT_REQUIRE(s126_parse_material("mat_s126_temp.inp", temperature_material,
                                    &model, &spec, &error) == CCX_OK,
                error.message);
    status = ccx_material_resolve_temperature(&model.materials[0], 100.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_material_history_init(&history);
    {
        double temp_strain[6] = {0.0, 0.0, 0.0, 0.4, 0.0, 0.0};
        double q_temp = sqrt(3.0) * shear_xy * 0.4;

        status = ccx_material_solid_update(&resolved, temp_strain, &history,
                                           &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        ep = (q_temp - 300.0) / (3.0 * shear_xy + 1000.0);
        MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-10 &&
                      fabs(result.stress[3] - (300.0 + 1000.0 * ep) /
                                               sqrt(3.0)) < 1.0e-8,
                  "温度相关 *PLASTIC 曲线应按解析温度端值驱动塑性返回");
    }
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}
