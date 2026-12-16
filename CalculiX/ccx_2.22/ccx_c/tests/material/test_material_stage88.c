#include "test_material_common.h"

#define S88_JC_MATERIAL \
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" \
    "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n" \
    "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,1.\n"
#define S88_PRINTS \
    "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"

/* 求单增量 JC 屈服应力；ep/dep 为总/增量等效塑性应变，dt 时间增量，
 * a,b,n,c,epsdot0 材料参数，factor 温度因子，yield 输出应力。 */
static void s88_jc_yield(double ep, double dep, double dt, double a, double b,
                         double n, double c, double epsdot0, double factor,
                         double *yield)
{
    const double delta = 1.0e-4;
    double xstrain = (ep <= delta) ? a + ep * b * pow(delta, n - 1.0)
                                   : a + b * pow(ep, n);
    double epsdot = dep / (dt * epsdot0);
    *yield = xstrain * ((epsdot >= 1.0) ? 1.0 + c * log(epsdot)
                                        : 1.0 + c * (epsdot - 1.0)) *
             factor;
}

/* 求解平面应力/轴对称 JC 单增量等效塑性应变与应力；strain 轴向应变，
 * young 模量，dt 时间增量，factor 温度因子，ep/stress 输出；成功返回 1。 */
static int s88_jc_uniaxial(double strain, double young, double dt,
                           double factor, double *ep, double *stress)
{
    double lo = 0.0, hi = strain, mid, yield;
    int i;

    if (!(strain > 0.0) || !(dt > 0.0)) return 0;
    for (i = 0; i < 120; ++i) {
        mid = 0.5 * (lo + hi);
        s88_jc_yield(mid, mid, dt, 200.0, 300.0, 0.5, 0.05, 1.0, factor, &yield);
        if (young * (strain - mid) - yield > 0.0) lo = mid;
        else hi = mid;
    }
    *ep = 0.5 * (lo + hi);
    s88_jc_yield(*ep, *ep, dt, 200.0, 300.0, 0.5, 0.05, 1.0, factor, stress);
    return 1;
}

/* 求解平面应变固定横向 JC 等效塑性应变与等效应力；strain 轴向应变，
 * young/poisson 弹性常数，dt 时间增量，factor 温度因子，ep/q 输出；成功返回 1。 */
static int s88_jc_plane_strain(double strain, double young, double poisson,
                               double dt, double factor, double *ep, double *q)
{
    double shear = young / (2.0 * (1.0 + poisson)), q_trial = 2.0 * shear * strain;
    double lo = 0.0, hi = q_trial / (3.0 * shear), mid, yield;
    int i;

    if (!(strain > 0.0) || !(dt > 0.0) || !(hi > 0.0)) return 0;
    for (i = 0; i < 120; ++i) {
        mid = 0.5 * (lo + hi);
        s88_jc_yield(mid, mid, dt, 200.0, 300.0, 0.5, 0.05, 1.0, factor, &yield);
        if (q_trial - 3.0 * shear * mid - yield > 0.0) lo = mid;
        else hi = mid;
    }
    *ep = 0.5 * (lo + hi);
    s88_jc_yield(*ep, *ep, dt, 200.0, 300.0, 0.5, 0.05, 1.0, factor, q);
    return 1;
}

/* 检查切线相对同历史总应变中心差分的最大归一化误差；material 材料，
 * history 旧历史，strain 总应变，tangent 切线，error 错误对象；返回误差或 -1。 */
static double s88_tangent_error(const CcxMaterial *material,
                                const CcxMaterialHistory *history,
                                const double strain[6], const double tangent[36],
                                CcxError *error)
{
    CcxMaterialPointResult plus, minus;
    double plus_strain[6], minus_strain[6], scale = 1.0, step;
    double max_tangent = 1.0, max_diff = 0.0;
    int i, j;

    for (i = 0; i < 6; ++i) scale = fmax(scale, fabs(strain[i]));
    step = 1.0e-7 * scale;
    for (j = 0; j < 6; ++j) {
        memcpy(plus_strain, strain, sizeof(plus_strain));
        memcpy(minus_strain, strain, sizeof(minus_strain));
        plus_strain[j] += step;
        minus_strain[j] -= step;
        if (ccx_material_solid_update(material, plus_strain, history, &plus, error) != CCX_OK ||
            ccx_material_solid_update(material, minus_strain, history, &minus, error) != CCX_OK) {
            return -1.0;
        }
        for (i = 0; i < 6; ++i) {
            double finite = (plus.stress[i] - minus.stress[i]) / (2.0 * step);
            max_tangent = fmax(max_tangent, fabs(tangent[i * 6 + j]));
            max_diff = fmax(max_diff, fabs(tangent[i * 6 + j] - finite));
        }
    }
    return max_diff / max_tangent;
}

/* 构造软化 J2 模型；model 输出，kind 0 各向同性/1 随动/2 混合循环软化，
 * error 错误对象；成功返回 1。 */
static int s88_build_softening_model(CcxModel *model, int kind, CcxError *error)
{
    int status;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) status = ccx_model_set_elastic(model, 0, 200000.0, 0.3, error);
    if (status == CCX_OK) {
        status = ccx_model_set_plastic_hardening(
            model, 0, kind == 0 ? CCX_PLASTIC_HARDENING_ISOTROPIC
                    : kind == 1 ? CCX_PLASTIC_HARDENING_KINEMATIC
                                : CCX_PLASTIC_HARDENING_COMBINED, error);
    }
    if (status == CCX_OK) status = ccx_model_add_plastic_point(model, 0, 300.0, 0.0, error);
    if (status == CCX_OK) {
        status = ccx_model_add_plastic_point(model, 0, kind == 2 ? 300.0 : 200.0, 0.02, error);
    }
    if (status == CCX_OK && kind == 2) status = ccx_model_add_cyclic_point(model, 0, 250.0, 0.0, error);
    if (status == CCX_OK && kind == 2) status = ccx_model_add_cyclic_point(model, 0, 150.0, 0.02, error);
    return status == CCX_OK;
}

/* 检查二维实体 JC 解析结果；type 单元类型，axial 轴向应变，result 结果，
 * young/poisson 弹性常数；吻合返回 1。 */
static int s88_check_2d_jc(const char *type, double axial,
                           const CcxStaticResult *result, double young,
                           double poisson)
{
    int plane_stress = type[2] == 'S', axisym = type[2] == 'X';
    int axial_index = axisym ? 1 : 0;
    double bulk = young / (3.0 * (1.0 - 2.0 * poisson));
    double ep, sigma, q, lateral, check;

    if (!result->element_equivalent_plastic_strain || !result->element_stress ||
        !result->element_strain ||
        fabs(result->element_strain[axial_index] - axial) >= 1.0e-10) return 0;
    if (plane_stress || axisym) {
        if (!s88_jc_uniaxial(axial, young, 1.0, 1.0, &ep, &sigma)) return 0;
        lateral = -poisson * sigma / young - 0.5 * ep;
        if (plane_stress) {
            check = fmax(fabs(result->element_stress[0] - sigma),
                         fmax(fabs(result->element_stress[1]), fabs(result->element_stress[2])));
            check = fmax(check, fmax(fabs(result->element_strain[1] - lateral),
                                     fabs(result->element_strain[2] - lateral)));
        } else {
            check = fmax(fabs(result->element_stress[1] - sigma),
                         fmax(fabs(result->element_stress[0]), fabs(result->element_stress[2])));
            check = fmax(check, fmax(fabs(result->element_strain[0] - lateral),
                                     fabs(result->element_strain[2] - lateral)));
        }
        check = fmax(check, 10.0 * fabs(result->element_equivalent_plastic_strain[0] - ep));
        return check < 1.0e-3 * fmax(1.0, sigma);
    }
    if (!s88_jc_plane_strain(axial, young, poisson, 1.0, 1.0, &ep, &q)) return 0;
    check = fmax(fabs(result->element_strain[1]), fabs(result->element_strain[2]));
    check = fmax(check, fabs(result->element_stress[0] - (bulk * axial + 2.0 * q / 3.0)));
    check = fmax(check, fabs(result->element_stress[1] - (bulk * axial - q / 3.0)));
    check = fmax(check, fabs(result->element_stress[2] - (bulk * axial - q / 3.0)));
    check = fmax(check, 10.0 * fabs(result->element_equivalent_plastic_strain[0] - ep));
    return check < 1.0e-3 * fmax(1.0, q);
}

/* 检查二维全部实体类型的小应变 Johnson-Cook 塑性、解析响应、温度软化与减缩沙漏。 */
void test_stage88_2d_johnson_cook(void)
{
    static const char *const types[16] = {
        "CPE3", "CPE4", "CPE4R", "CPE6", "CPE8", "CPS3", "CPS4", "CPS4R",
        "CPS6", "CPS8", "CAX3", "CAX4", "CAX4R", "CAX6", "CAX8", "CAX8R"};
    static const char *const temp_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.,1000.,0.\n"
        "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,500.\n";
    const double axial = 0.01;
    char text[8192], name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double ep, sigma;
    int status, i;

    for (i = 0; i < 16; ++i) {
        MAT_REQUIRE(build_2d_type_creep_disp_case(
                        text, sizeof(text), types[i], S88_JC_MATERIAL, axial, 1,
                        types[i][2] == 'E', "", S88_PRINTS, ""),
                    "构造二维 JC 单元输入失败");
        snprintf(name, sizeof(name), "mat_s88_jc_%s.inp", types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 && result.max_free_residual < 1.0e-6 &&
                      s88_check_2d_jc(types[i], axial, &result, 200000.0, 0.3),
                  "二维 JC 求解应满足解析应力、应变和 PEEQ");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_REQUIRE(build_2d_type_creep_disp_case(text, sizeof(text), "CPS4",
                                               temp_material, axial, 1, 0, "",
                                               S88_PRINTS, ""),
                "构造二维 JC 温度软化输入失败");
    status = run_mat_case("mat_s88_jc_temp.inp", text, &model, &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(s88_jc_uniaxial(axial, 200000.0, 1.0, 0.5, &ep, &sigma),
                "温度软化 JC 解析求解失败");
    MAT_CHECK(fabs(result.element_stress[0] - sigma) < 1.0e-4 * sigma &&
                  fabs(result.element_equivalent_plastic_strain[0] - ep) < 1.0e-5,
              "温度软化 JC 应力与 PEEQ 应满足因子 0.5 解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    MAT_REQUIRE(build_2d_reduced_hourglass_case(text, sizeof(text), "CPS4R",
                                                 S88_JC_MATERIAL, 0),
                "构造二维 JC 减缩沙漏输入失败");
    status = run_mat_case("mat_s88_jc_hourglass.inp", text, &model, &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.element_equivalent_plastic_strain != NULL &&
                  result.element_equivalent_plastic_strain[0] > 0.0,
              "二维减缩 JC 沙漏路径应求解并产生正 PEEQ");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_quad_mesh_2d, S88_JC_MATERIAL,
                    "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
                    "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n1.\n",
                    "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n", "", "",
                    "*STATIC,DIRECT", "1.,1.,1.,1.", "", "", S88_PRINTS, ""),
                "构造二维 JC 材料方向拒绝输入失败");
    status = run_mat_case("mat_s88_jc_orientation.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "方向") != NULL,
              "二维 JC 与材料方向组合应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查软化塑性与循环硬化曲线解析、卸载、切线一致性和错误边界。 */
void test_stage88_softening(void)
{
    static const char *const plastic_soft =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*PLASTIC\n300.,0.\n200.,0.02\n";
    static const char *const cyclic_soft =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n300.,0.\n300.,0.02\n"
        "*CYCLIC HARDENING\n250.,0.\n150.,0.02\n";
    static const char *const zero_yield =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*PLASTIC\n0.,0.\n";
    const double young = 200000.0, poisson = 0.3, axial = 0.01;
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterialPointResult point, unload;
    CcxMaterialHistory zero;
    CcxError error;
    double strain[6], unload_strain[6], ep, sigma, yield, slope, err;
    int status, kind;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_soft, "", "", "", "", 260.0),
                "构造软化塑性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_s88_plastic_soft.inp", text, &model, &spec, &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].plastic_point_count == 2 &&
                  fabs(model.materials[0].plastic_points[1].yield_stress - 200.0) < 1.0e-12,
              "软化 *PLASTIC 曲线应解析成功并保存下降屈服应力");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
    MAT_REQUIRE(build_cube_case(text, sizeof(text), cyclic_soft, "", "", "", "", 260.0),
                "构造软化循环曲线解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_s88_cyclic_soft.inp", text, &model, &spec, &error);
    MAT_CHECK(status == CCX_OK && model.materials[0].cyclic_point_count == 2 &&
                  fabs(model.materials[0].cyclic_points[1].yield_stress - 150.0) < 1.0e-12,
              "软化 *CYCLIC HARDENING 应解析成功并保存下降屈服应力");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
    MAT_REQUIRE(build_cube_case(text, sizeof(text), zero_yield, "", "", "", "", 260.0),
                "构造非正屈服应力输入失败");
    expect_parse_error("mat_s88_zero_yield.inp", text, "有限正值",
                       "非正屈服应力应继续拒绝");
    MAT_REQUIRE(s88_build_softening_model(&model, 0, &error),
                "构造各向同性软化材料失败");
    status = ccx_material_yield_stress(&model.materials[0], 0.01, &yield, &slope, &error);
    MAT_CHECK(status == CCX_OK && fabs(yield - 250.0) < 1.0e-10 &&
                  fabs(slope + 5000.0) < 1.0e-8,
              "软化曲线中点屈服应力与负斜率应正确插值");
    status = ccx_material_yield_stress(&model.materials[0], 0.061, &yield, &slope, &error);
    MAT_CHECK(status != CCX_OK, "软化曲线外推得到非正屈服应力应明确报错");
    ccx_material_history_init(&zero);
    ep = (young * axial - 300.0) / (young - 5000.0);
    sigma = 300.0 - 5000.0 * ep;
    fill_uniaxial_strain(axial, ep, sigma, young, poisson, strain);
    status = ccx_material_solid_update(&model.materials[0], strain, &zero, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(point.stress[0] - sigma) < 1.0e-6 * sigma &&
                  fabs(point.stress[1]) < 1.0e-5 && fabs(point.stress[2]) < 1.0e-5 &&
                  fabs(point.history.equivalent_plastic_strain - ep) < 1.0e-8 &&
                  fabs(point.history.plastic_strain[0] - ep) < 1.0e-7 &&
                  fabs(point.history.plastic_strain[1] + 0.5 * ep) < 1.0e-7,
              "各向同性软化单轴应力、塑性应变与 PEEQ 应满足解析");
    err = s88_tangent_error(&model.materials[0], &zero, strain, point.tangent, &error);
    MAT_CHECK(err >= 0.0 && err < 1.0e-4, "各向同性软化一致切线应与应力中心差分一致");
    fill_uniaxial_strain(0.009, ep, sigma - young * 0.001, young, poisson, unload_strain);
    status = ccx_material_solid_update(&model.materials[0], unload_strain,
                                       &point.history, &unload, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(unload.stress[0] - (sigma - young * 0.001)) < 1.0e-5 * sigma &&
                  fabs(unload.history.equivalent_plastic_strain - ep) < 1.0e-10 &&
                  fabs(unload.tangent[0] - young * (1.0 - poisson) /
                                             ((1.0 + poisson) * (1.0 - 2.0 * poisson))) <
                      1.0e-6 * young,
              "软化后卸载应为弹性且切线保持弹性矩阵");
    ccx_model_free(&model);
    for (kind = 1; kind <= 2; ++kind) {
        MAT_REQUIRE(s88_build_softening_model(&model, kind, &error),
                    "构造随动/混合软化材料失败");
        ccx_material_history_init(&zero);
        ep = (axial - (kind == 1 ? 300.0 : 250.0) / young) / (1.0 - 5000.0 / young);
        sigma = (kind == 1 ? 300.0 : 250.0) - 5000.0 * ep;
        fill_uniaxial_strain(axial, ep, sigma, young, poisson, strain);
        status = ccx_material_solid_update(&model.materials[0], strain, &zero, &point, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(point.stress[0] - sigma) < 1.0e-4 * sigma &&
                      fabs(point.stress[1]) < 1.0e-4 &&
                      fabs(point.history.equivalent_plastic_strain - ep) < 1.0e-5,
                  "随动/循环软化单轴应力与 PEEQ 应满足解析");
        if (kind == 1) {
            MAT_CHECK(fabs(point.history.back_stress[0] + (10000.0 / 3.0) * ep) < 1.0e-5 &&
                          fabs(point.history.back_stress[1] - (5000.0 / 3.0) * ep) < 1.0e-5,
                      "随动软化背应力应满足 ΔX=(2/3)Δh2 解析");
        } else {
            MAT_CHECK(fabs(point.history.back_stress[0]) < 1.0e-8,
                      "混合软化常值 *PLASTIC 时背应力应保持零");
        }
        err = s88_tangent_error(&model.materials[0], &zero, strain, point.tangent, &error);
        MAT_CHECK(err >= 0.0 && err < 1.0e-3,
                  "随动/循环软化一致切线应与应力中心差分一致");
        ccx_model_free(&model);
    }
}
