#include "test_material_common.h"

#define JC_PREFIX \
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" \
    "*PLASTIC,HARDENING=JOHNSON COOK\n"
#define JC_PLASTIC "*PLASTIC,HARDENING=JOHNSON COOK\n"
#define JC_TAIL "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,1.\n"

/*
 * 求单增量单轴拉伸的 Johnson-Cook 解析解。
 * strain：轴向总应变；young、poisson、a、b、n、m、c、epsdot0：材料参数；
 * dt：时间增量；factor：温度软化因子；ep：输出等效塑性应变；stress：输出
 * 轴向应力。返回值：收敛返回 1，未屈服或求解失败返回 0。
 * 由 σ=E(ε-ep) 与 σ=factor*(A+B*ep^n)*xrate(ep/(dt*epsdot0)) 逐次二分求解；
 * ep<=1e-4 时按 B*delta^(n-1) 线性化，与材料实现保持一致。
 */
static int jc_uniaxial_analytic(double strain, double young, double a,
                                double b, double n, double m, double c,
                                double epsdot0, double dt, double factor,
                                double *ep, double *stress)
{
    const double delta = 1.0e-4;
    double lo = 0.0;
    double hi = strain;
    double mid;
    double xstrain;
    double xrate;
    double yield;
    double residual;
    int i;

    (void)young;
    (void)m;
    if (!(strain > 0.0) || !(dt > 0.0) || !(epsdot0 > 0.0) || b < 0.0 ||
        !(n > 0.0) || !(a > 0.0) || c < 0.0 || factor < 0.0) {
        return 0;
    }
    for (i = 0; i < 120; ++i) {
        double epsdot;
        double rate_argument;
        mid = 0.5 * (lo + hi);
        if (mid <= delta) {
            xstrain = a + mid * b * pow(delta, n - 1.0);
        } else {
            xstrain = a + b * pow(mid, n);
        }
        epsdot = mid / (dt * epsdot0);
        rate_argument = epsdot;
        if (rate_argument >= 1.0) {
            xrate = 1.0 + c * log(rate_argument);
        } else {
            xrate = 1.0 + c * (rate_argument - 1.0);
        }
        yield = xstrain * xrate * factor;
        residual = young * (strain - mid) - yield;
        if (residual > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    *ep = 0.5 * (lo + hi);
    if (*ep <= 1.0e-9) {
        *stress = young * strain;
        return 0;
    }
    if (*ep <= delta) {
        xstrain = a + *ep * b * pow(delta, n - 1.0);
    } else {
        xstrain = a + b * pow(*ep, n);
    }
    {
        double epsdot = *ep / (dt * epsdot0);
        xrate = (epsdot >= 1.0) ? 1.0 + c * log(epsdot)
                                : 1.0 + c * (epsdot - 1.0);
    }
    *stress = xstrain * xrate * factor;
    return 1;
}

/*
 * 构造仅含 Johnson-Cook 材料的立方体输入文本。
 * buffer、size：输出缓冲区及大小；material：材料块文本；step_options：
 * *STEP 附加选项；static_line：*STATIC 数据行。返回值：成功返回 1。
 */
static int build_jc_cube(char *buffer, size_t size, const char *material,
                         const char *step_options, const char *static_line)
{
    return build_cube_case(buffer, size, material, "", step_options,
                           static_line, "", 600.0);
}

/*
 * 检查 Johnson-Cook 关键字解析正例与代表性负例。
 */
void test_johnson_cook_parser(void)
{
    static const char *const jc4 = JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL;
    static const char *const jc5 =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC, hardening = johnson cook\n200.,300.,0.5,2.,1000.\n"
        "*RATE DEPENDENT,type=johnson cook\n0.0,2.5\n";
    static const char *const jc6 =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSONCOOK\n200.,300.,0.5,2.,1000.,300.\n"
        "*RATE DEPENDENT,TYPE=JOHNSONCOOK\n0.02,1.\n";
    static const char *const missing_rate = JC_PREFIX "200.,300.,0.5,1.\n";
    static const char *const rate_without_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" JC_TAIL;
    static const char *const rate_before_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" JC_TAIL
        JC_PLASTIC "200.,300.,0.5,1.\n";
    static const char *const bad_options =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n"
        "*RATE DEPENDENT,TYPE=OTHER\n0.05,1.\n";
    static const char *const missing_type =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n"
        "*RATE DEPENDENT\n0.05,1.\n";
    static const char *const short_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5\n" JC_TAIL;
    static const char *const long_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.,1000.,300.,2.\n"
        JC_TAIL;
    static const char *const bad_n = JC_PREFIX "200.,300.,0.,1.\n" JC_TAIL;
    static const char *const bad_m = JC_PREFIX "200.,300.,0.5,0.\n" JC_TAIL;
    static const char *const bad_a = JC_PREFIX "0.,300.,0.5,1.\n" JC_TAIL;
    static const char *const bad_b = JC_PREFIX "200.,-1.,0.5,1.\n" JC_TAIL;
    static const char *const bad_nonfinite =
        JC_PREFIX "200.,300.,0.5,1.,nan\n" JC_TAIL;
    static const char *const bad_epsdot =
        JC_PREFIX "200.,300.,0.5,1.\n"
        "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,0.\n";
    static const char *const bad_c =
        JC_PREFIX "200.,300.,0.5,1.\n"
        "*RATE DEPENDENT,TYPE=JOHNSON COOK\n-0.1,1.\n";
    static const char *const duplicate_rate =
        JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL JC_TAIL;
    static const char *const cyclic_combo =
        JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL
        "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
    static const char *const creep_combo =
        JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL "*CREEP\n1.,1.\n";
    static const char *const rate_on_j2 =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n" JC_TAIL;
    static const char *const anisotropic_combo =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ORTHO\n"
        "1200,400,1200,400,400,1200,400,400\n400\n" JC_PLASTIC
        "200.,300.,0.5,1.\n" JC_TAIL;
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc4, "",
                              "0.1,1.,1e-6,0.1"),
                "构造 Johnson-Cook 4 字段输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_jc4.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].plastic_defined == 1 &&
                  model.materials[0].plastic_hardening ==
                      CCX_PLASTIC_HARDENING_JOHNSON_COOK &&
                  model.materials[0].johnson_cook_defined == 1 &&
                  model.materials[0].johnson_cook_thermal_defined == 0 &&
                  fabs(model.materials[0].johnson_cook_a - 200.0) < 1e-12 &&
                  fabs(model.materials[0].johnson_cook_b - 300.0) < 1e-12 &&
                  fabs(model.materials[0].johnson_cook_n - 0.5) < 1e-12 &&
                  fabs(model.materials[0].johnson_cook_m - 1.0) < 1e-12 &&
                  model.materials[0].johnson_cook_rate_defined == 1 &&
                  fabs(model.materials[0].johnson_cook_c - 0.05) < 1e-12 &&
                  fabs(model.materials[0].johnson_cook_epsdot0 - 1.0) < 1e-12,
              "Johnson-Cook 4 字段与率参数应正确保存");
    MAT_CHECK(strcmp(model.materials[0].name, "M") == 0,
              "材料名不应被强制改为 JOHNSONCOOK");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc5, "",
                              "0.1,1.,1e-6,0.1"),
                "构造 Johnson-Cook 5 字段输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_jc5.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].johnson_cook_thermal_defined == 1 &&
                  fabs(model.materials[0].johnson_cook_tmelt - 1000.0) <
                      1e-12 &&
                  model.materials[0].johnson_cook_ttransition == 0.0 &&
                  model.materials[0].johnson_cook_c == 0.0,
              "5 字段应给出 Tmelt 且 Ttransition 缺省为 0");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc6, "",
                              "0.1,1.,1e-6,0.1"),
                "构造 Johnson-Cook 6 字段输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_jc6.inp", text, &model, &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].johnson_cook_thermal_defined == 1 &&
                  fabs(model.materials[0].johnson_cook_ttransition - 300.0) <
                      1e-12 &&
                  fabs(model.materials[0].johnson_cook_m - 2.0) < 1e-12,
              "6 字段应同时保存 Tmelt 和 Ttransition");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    {
        static const char *const bad_cases[][2] = {
            {"jc_missing_rate.inp", missing_rate},
            {"jc_rate_no_plastic.inp", rate_without_plastic},
            {"jc_rate_order.inp", rate_before_plastic},
            {"jc_bad_type.inp", bad_options},
            {"jc_missing_type.inp", missing_type},
            {"jc_short.inp", short_plastic},
            {"jc_long.inp", long_plastic},
            {"jc_bad_n.inp", bad_n},
            {"jc_bad_m.inp", bad_m},
            {"jc_bad_a.inp", bad_a},
            {"jc_bad_b.inp", bad_b},
            {"jc_nonfinite.inp", bad_nonfinite},
            {"jc_epsdot0.inp", bad_epsdot},
            {"jc_bad_c.inp", bad_c},
            {"jc_dup_rate.inp", duplicate_rate},
            {"jc_cyclic.inp", cyclic_combo},
            {"jc_creep.inp", creep_combo},
            {"jc_rate_j2.inp", rate_on_j2},
            {"jc_aniso.inp", anisotropic_combo}
        };
        size_t ci;

        for (ci = 0; ci < sizeof(bad_cases) / sizeof(bad_cases[0]); ++ci) {
            MAT_REQUIRE(build_jc_cube(text, sizeof(text), bad_cases[ci][1],
                                      "", "0.1,1.,1e-6,0.1"),
                        "构造 Johnson-Cook 负例输入失败");
            expect_parse_error(bad_cases[ci][0], text, "", "Johnson-Cook 负例应失败");
        }
    }
}

/*
 * 检查单材料点 Johnson-Cook 率相关解析解、温度软化、卸载和 dt 非法。
 */
void test_johnson_cook_material_point(void)
{
    static const char *const jc_material = JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL;
    static const char *const jc_thermal =
        JC_PREFIX "200.,300.,0.5,1.,1000.,300.\n" JC_TAIL;
    static const char *const jc_c0 =
        JC_PREFIX "200.,300.,0.5,1.\n"
        "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.,1.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxMaterialHistory zero_history;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxMaterial resolved;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double strain[6];
    double perturbed[6];
    double ep1;
    double sig1;
    double ep2;
    double sig2;
    double ep3;
    double sig3;
    double max_tangent_error = 0.0;
    double max_asymmetry = 0.0;
    int i;
    int j;
    int status;

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_material, "",
                              "0.1,1.,1e-6,0.1"),
                "构造 Johnson-Cook 单轴输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    MAT_REQUIRE(parse_mat_case("mat_jc_point_base.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "Johnson-Cook 材料应能解析");
    ccx_material_history_init(&zero_history);
    MAT_REQUIRE(jc_uniaxial_analytic(0.04, 200000.0, 200.0, 300.0, 0.5, 1.0,
                                     0.05, 1.0, 1.0, 1.0, &ep1, &sig1),
                "慢速率解析解应存在");
    fill_uniaxial_strain(0.04, ep1, sig1, 200000.0, 0.3, strain);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &zero_history, 1.0, 1.0, &result,
        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[0] - sig1) < 1.0e-7 &&
                  fabs(result.stress[1]) < 1.0e-7 &&
                  fabs(result.stress[2]) < 1.0e-7 &&
                  fabs(result.history.equivalent_plastic_strain - ep1) <
                      1.0e-9,
              "慢速率单轴应力与等效塑性应变应符合解析 Johnson-Cook 公式");
    MAT_CHECK(fabs(result.history.plastic_strain[0] - ep1) < 1e-9 &&
                  fabs(result.history.plastic_strain[1] + 0.5 * ep1) < 1e-9 &&
                  fabs(result.history.plastic_strain[2] + 0.5 * ep1) < 1e-9 &&
                  fabs(result.history.plastic_strain[0] +
                       result.history.plastic_strain[1] +
                       result.history.plastic_strain[2]) < 1e-9 &&
                  fabs(result.history.plastic_strain_rate - ep1 / 1.0) < 1e-9,
              "塑性应变应不可压且塑性应变率应为 dep/dt");
    history = result.history;

    MAT_REQUIRE(jc_uniaxial_analytic(0.04, 200000.0, 200.0, 300.0, 0.5, 1.0,
                                     0.05, 1.0, 0.1, 1.0, &ep2, &sig2),
                "快速率解析解应存在");
    fill_uniaxial_strain(0.04, ep2, sig2, 200000.0, 0.3, strain);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &zero_history, 0.1, 1.0, &result,
        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[0] - sig2) < 1.0e-7 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) <
                      1.0e-9 &&
                  sig2 > sig1,
              "较快速率应满足率相关屈服且应力高于慢速率");
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &zero_history, 0.0, 1.0, &result,
        &error);
    MAT_CHECK(status != CCX_OK, "dt=0 的 Johnson-Cook 更新应明确报错");
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &zero_history, -1.0, 1.0, &result,
        &error);
    MAT_CHECK(status != CCX_OK, "dt<0 的 Johnson-Cook 更新应明确报错");
    status = ccx_material_solid_update(&model.materials[0], strain,
                                       &zero_history, &result, &error);
    MAT_CHECK(status != CCX_OK, "无时间增量入口应拒绝 Johnson-Cook 塑性");

    {
        double shear_strain[6] = {0.02, -0.004, -0.004, 0.015, 0.003, -0.002};

        status = ccx_material_solid_update_step(
            &model.materials[0], shear_strain, &zero_history, 1.0, 1.0,
            &result, &error);
        MAT_REQUIRE(status == CCX_OK && result.plastic == 1, error.message);
        for (j = 0; j < 6; ++j) {
            memcpy(perturbed, shear_strain, sizeof(perturbed));
            perturbed[j] += 1.0e-7;
            status = ccx_material_solid_update_step(
                &model.materials[0], perturbed, &zero_history, 1.0, 1.0,
                &plus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed, shear_strain, sizeof(perturbed));
            perturbed[j] -= 1.0e-7;
            status = ccx_material_solid_update_step(
                &model.materials[0], perturbed, &zero_history, 1.0, 1.0,
                &minus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < 6; ++i) {
                double numeric =
                    (plus.stress[i] - minus.stress[i]) / 2.0e-7;
                double analytic = result.tangent[i * 6 + j];
                double error_value =
                    fabs(numeric - analytic) / fmax(1.0, fabs(analytic));
                max_tangent_error = fmax(max_tangent_error, error_value);
            }
        }
        MAT_CHECK(max_tangent_error < 1.0e-4,
                  "Johnson-Cook 一致切线应与应力中心差分一致");
        for (i = 0; i < 6; ++i) {
            for (j = i + 1; j < 6; ++j) {
                max_asymmetry =
                    fmax(max_asymmetry,
                         fabs(result.tangent[i * 6 + j] -
                              result.tangent[j * 6 + i]));
            }
        }
        MAT_CHECK(max_asymmetry < 1.0e-6,
                  "Johnson-Cook 一致切线应对称");
    }

    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_thermal, "",
                              "0.1,1.,1e-6,0.1") &&
                    parse_mat_case("mat_jc_thermal.inp", text, &model, &spec,
                                   &error) == CCX_OK,
                "Johnson-Cook 热软化材料应能解析");
    MAT_REQUIRE(jc_uniaxial_analytic(0.04, 200000.0, 200.0, 300.0, 0.5, 1.0,
                                     0.05, 1.0, 1.0, 0.5, &ep3, &sig3),
                "热软化解析解应存在");
    ccx_material_resolve_temperature(&model.materials[0], 650.0, &resolved,
                                     &error);
    fill_uniaxial_strain(0.04, ep3, sig3, 200000.0, 0.3, strain);
    status = ccx_material_solid_update_step(
        &resolved, strain, &zero_history, 1.0, 1.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - sig3) < 1.0e-7,
              "温度 650 时热软化因子 0.5 应满足解析屈服");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_c0, "",
                              "0.1,1.,1e-6,0.1") &&
                    parse_mat_case("mat_jc_c0.inp", text, &model, &spec,
                                   &error) == CCX_OK,
                "Johnson-Cook 理想硬化材料应能解析");
    MAT_REQUIRE(jc_uniaxial_analytic(0.04, 200000.0, 200.0, 300.0, 0.5, 1.0,
                                     0.0, 1.0, 1.0, 1.0, &ep1, &sig1),
                "理想率无关解析解应存在");
    fill_uniaxial_strain(0.04, ep1, sig1, 200000.0, 0.3, strain);
    MAT_REQUIRE(ccx_material_solid_update_step(
                    &model.materials[0], strain, &zero_history, 1.0, 1.0,
                    &result, &error) == CCX_OK,
                "C=0 加载应成功");
    history = result.history;
    fill_uniaxial_strain(ep1 + 0.0005, ep1, 100.0, 200000.0, 0.3, strain);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 1.0, 2.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - 100.0) < 1.0e-7 &&
                  fabs(result.history.equivalent_plastic_strain - ep1) <
                      1.0e-12 &&
                  memcmp(result.history.plastic_strain,
                         history.plastic_strain,
                         sizeof(history.plastic_strain)) == 0,
              "塑性后弹性卸载应保持塑性历史并恢复线弹性应力");
    fill_uniaxial_strain(ep1, ep1, 0.0, 200000.0, 0.3, strain);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 1.0, 2.0, &result, &error);
    MAT_CHECK(status == CCX_OK && result.plastic == 0 &&
                  fabs(result.stress[0]) < 1.0e-8,
              "卸载到零应力应满足解析关系");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
    (void)history;
    (void)zero_history;
}

/*
 * 检查 Johnson-Cook 端到端三维实体输入、C3D8R/C3D20R 代表和路径拒绝。
 */
void test_johnson_cook_cube_and_tangent(void)
{
    static const char *const jc_material = JC_PREFIX "200.,300.,0.5,1.\n" JC_TAIL;
    static const char *const old_block =
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const new_block =
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n";
    static const char *const c3d20r_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"
        "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"
        "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
        "*NSET,NSET=LEFT\n1,4,5,8,12,16,17,20\n"
        "*NSET,NSET=RIGHT\n2,3,6,7,10,14,18,19\n"
        "*NSET,NSET=BOT\n1,2,5,6,9,13,18\n"
        "*NSET,NSET=FRT\n1,2,3,4,9,10,11,12\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n"
        "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nFRT,3,3\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.,1.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char *position;
    int status;

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_material, "",
                              "0.25,1.,0.25,0.25") &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造 C3D8 Johnson-Cook 输入失败");
    position = strstr(text, old_block);
    MAT_REQUIRE(position != NULL, "应找到 C3D8 原输出块");
    memmove(position + strlen(new_block),
            position + strlen(old_block),
            strlen(position + strlen(old_block)) + 1);
    memcpy(position, new_block, strlen(new_block));
    status = run_mat_case("mat_jc_cube.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(spec.el_print_peeq == 1 &&
                  result.element_equivalent_plastic_strain != NULL &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4 &&
                  isfinite(result.displacements[3]),
              "C3D8 端到端算例应产生非零 PEEQ 与有限位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_material, "",
                              "0.25,1.,0.25,0.25") &&
                    switch_cube_to_c3d8r(text, sizeof(text)) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造 C3D8R Johnson-Cook 输入失败");
    status = run_mat_case("mat_jc_c3d8r.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.element_equivalent_plastic_strain != NULL &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "C3D8R 减缩积分路径应产生非零 PEEQ");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_mat_case("mat_jc_c3d20r.inp", c3d20r_input, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.element_equivalent_plastic_strain != NULL &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "C3D20R 高阶减缩路径应产生非零 PEEQ");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_jc_cube(text, sizeof(text), jc_material, ",NLGEOM",
                              "0.1,1.,1e-6,0.1"),
                "构造 Johnson-Cook NLGEOM 输入失败");
    status = run_mat_case("mat_jc_nlgeom.inp", text, &model, &spec, &result,
                          &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "Johnson-Cook") != NULL,
              "Johnson-Cook 与 NLGEOM 组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_type_creep_disp_case(
                    text, sizeof(text), "CPE4", jc_material, 0.02, 1, 0, "",
                    "*NODE PRINT,NSET=NALL\nU\n"
                    "*EL PRINT,ELSET=EALL\nS,PEEQ\n", ""),
                "构造 CPE4 Johnson-Cook 拒绝输入失败");
    status = run_mat_case("mat_jc_cpe4.inp", text, &model, &spec, &result,
                          &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "Johnson-Cook") != NULL,
              "Johnson-Cook 与二维实体组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
