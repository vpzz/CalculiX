#include "test_contact_common.h"

#define S106_PI 3.14159265358979323846

/* 二维接触与材料非线性组合测试输入片段（单元、接触、材料、边界）。 */
static const char *const S106_NODES_PLANE = "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n";
static const char *const S106_NODES_AXIS = "*NODE\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n5,1,1\n6,2,1\n7,2,2\n8,1,2\n";
static const char *const S106_CONTACT = "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
    "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n";
static const char *const S106_CONTACT_CREEP = "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
    "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n";
static const char *const S106_TIE = "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
static const char *const S106_J2 = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*PLASTIC\n200.,0.\n300.,0.1\n";
static const char *const S106_CREEP = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1.e-3,1.,0.\n";
static const char *const S106_JC = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
    "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n"
    "*RATE DEPENDENT,TYPE=JOHNSON COOK\n0.05,1.\n";
static const char *const S106_SOFT = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*PLASTIC\n300.,0.\n200.,0.02\n";
static const char *const S106_HYPER = "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
static const char *const S106_BOUNDARY_CPE = "*BOUNDARY\n1,1,1\n2,1,1\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
    "1,2,2\n2,2,2\n7,2,2,-0.006\n8,2,2,-0.006\n";
static const char *const S106_BOUNDARY_CPS = "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,2\n2,2,2\n7,2,2,-0.006\n8,2,2,-0.006\n";
static const char *const S106_BOUNDARY_CPS_020 = "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,2\n2,2,2\n7,2,2,-0.02\n8,2,2,-0.02\n";
static const char *const S106_BOUNDARY_CPS_FIXED = "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,2\n2,2,2\n";
static const char *const S106_BOUNDARY_CAX = "*BOUNDARY\n1,2,2\n2,2,2\n7,2,2,-0.006\n8,2,2,-0.006\n";

/* 构造两叠放二维块输入；element/material/contact/boundary/step_options/
 * static_line/step_extra 为各输入块；成功返回 1，缓冲区不足返回 0。 */
static int s106_build_case(char *buffer, size_t size, const char *element, const char *material, const char *contact, const char *boundary, const char *step_options, const char *static_line, const char *step_extra)
{
    int axisymmetric = strncmp(element, "CAX", 3) == 0;
    int length = snprintf( buffer, size, "%s*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n*NSET,NSET=NSLAV\n5,6\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n%s%s%s%s"
        "*STEP%s\n*STATIC\n%s\n%s*END STEP\n", axisymmetric ? S106_NODES_AXIS : S106_NODES_PLANE, element, material, axisymmetric ? "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                     : "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n", contact, boundary, step_options, static_line, step_extra);
    return length >= 0 && (size_t)length < size;
}

/* 取全部积分点最大等效塑性应变；model、result 为结果对象；返回最大值。 */
static double s106_max_peeq(const CcxModel *model, const CcxStaticResult *result)
{
    double maximum = 0.0;
    ccx_int e;
    int ip;
    for (e = 0; e < model->element_count; ++e) {
        ccx_int offset = result->element_ip_offset[e];
        int count = result->element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            maximum = fmax(maximum, result->element_equivalent_plastic_strain[
                                        (size_t)offset + (size_t)ip]);
        }
    }
    return maximum;
}

/* 计算单增量 Johnson-Cook 屈服应力；ep 为等效塑性应变；返回屈服应力。 */
static double s106_jc_yield(double ep)
{
    const double delta = 1.0e-4;
    double xstrain = (ep <= delta) ? 200.0 + ep * 300.0 * pow(delta, -0.5)
                                   : 200.0 + 300.0 * sqrt(ep);
    double xrate = (ep >= 1.0) ? 1.0 + 0.05 * log(ep) : 1.0 + 0.05 * (ep - 1.0);
    return xstrain * xrate;
}

/* 测试二维 CPE4/CPS4/CAX4 小应变接触与 J2、Norton 蠕变、Johnson-Cook
     * 解析/入口正例及二维 NLGEOM、Johnson-Cook+绑定、温度、超弹性负例。 */
void test_contact_2d_material_validation(void)
{
    static const char *const elements[3] = {"CPE4", "CPS4", "CAX4"};
    static const char *const materials[3] = {S106_J2, S106_CREEP, S106_JC};
    static const char *const boundaries[3] = {S106_BOUNDARY_CPE, S106_BOUNDARY_CPS, S106_BOUNDARY_CAX};
    char text[16384], name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status, i, j, k;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double pressure_min = 1.0e300;
            double reaction;
            CT_REQUIRE(s106_build_case(text, sizeof(text), elements[i], materials[j], j == 1 ? S106_CONTACT_CREEP : S106_CONTACT, boundaries[i], "", "0.2,1.,0.2,0.2", ""), "构造二维接触材料非线性正例失败");
            snprintf(name, sizeof(name), "ct2d_mat_%s_%d.inp", elements[i], j);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&error);
            status = run_contact_case(name, text, &model, &spec, &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(result.is_material_nonlinear == 1 && result.is_contact_nonlinear == 1 && result.contact_status_count == 2 && result.increment_count == 5 && result.max_free_residual < 1.0e-4, "二维接触材料非线性正例应完成固定增量并收敛");
            for (k = 0; k < result.contact_status_count; ++k) {
                const CcxContactStatus *state = &result.contact_statuses[k];
                CT_CHECK(state->active == 1 && state->pressure > 0.0, "二维接触材料非线性接触应激活且压力为正");
                pressure_min = fmin(pressure_min, state->pressure);
            }
            reaction = result.reactions[1] + result.reactions[4];
            CT_CHECK(pressure_min > 0.0 && reaction > 0.0 && fabs(result.displacements[19] + 0.006) < 1.0e-9 && fabs(result.displacements[22] + 0.006) < 1.0e-9, "二维接触材料非线性顶面位移与底面反力应正确");
            if (j == 1) {
                CT_CHECK(s106_max_peeq(&model, &result) < 1.0e-12, "接触蠕变组合的等效塑性应变应保持零");
            } else {
                CT_CHECK(s106_max_peeq(&model, &result) > 1.0e-5, "接触塑性/Johnson-Cook 组合应产生非零塑性应变");
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const reduced[3] = {"CPE4R", "CPS4R", "CAX4R"};
        for (i = 0; i < 3; ++i) {
            CT_REQUIRE(s106_build_case(text, sizeof(text), reduced[i], S106_J2, S106_CONTACT_CREEP, boundaries[i], "", "0.2,1.,0.2,0.2", ""), "构造二维减缩接触塑性输入失败");
            snprintf(name, sizeof(name), "ct2d_mat_%s.inp", reduced[i]);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&error);
            status = run_contact_case(name, text, &model, &spec, &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(result.is_material_nonlinear == 1 && result.is_contact_nonlinear == 1 && result.contact_status_count == 2 && result.contact_statuses[0].active == 1 && result.contact_statuses[1].active == 1 && s106_max_peeq(&model, &result) > 1.0e-5, "二维减缩/轴对称减缩接触塑性应求解并产生非零 PEEQ");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_J2, S106_CONTACT, S106_BOUNDARY_CPE, ",NLGEOM", "0.2,1.,0.2,0.2", ""), "构造二维 NLGEOM 接触塑性拒绝输入失败");
    expect_analysis_error("ct2d_mat_reject_nlgeom_plastic.inp", text, "塑性或蠕变", "二维 NLGEOM 接触与塑性组合应明确拒绝");
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_JC, S106_CONTACT, S106_BOUNDARY_CPE, ",NLGEOM", "0.2,1.,0.2,0.2", ""), "构造二维 NLGEOM 接触 Johnson-Cook 拒绝输入失败");
    expect_analysis_error("ct2d_mat_reject_nlgeom_jc.inp", text, "Johnson-Cook", "二维 NLGEOM 接触与 Johnson-Cook 组合应明确拒绝");
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_JC, S106_TIE, S106_BOUNDARY_CPE, "", "0.2,1.,0.2,0.2", ""), "构造二维 Johnson-Cook 绑定拒绝输入失败");
    expect_analysis_error("ct2d_mat_reject_jc_tie.inp", text, "Johnson-Cook", "二维 Johnson-Cook 绑定组合应明确拒绝");
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_J2, S106_CONTACT, S106_BOUNDARY_CPE, "", "0.2,1.,0.2,0.2", "*TEMPERATURE\nNALL,10.\n"), "构造二维接触材料非线性温度拒绝输入失败");
    expect_analysis_error("ct2d_mat_reject_temp.inp", text, "温度", "二维接触材料非线性温度载荷应明确拒绝");
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_HYPER, S106_CONTACT, S106_BOUNDARY_CPE, "", "0.2,1.,0.2,0.2", ""), "构造二维小应变接触超弹性拒绝输入失败");
    expect_analysis_error("ct2d_mat_reject_hyper.inp", text, "HYPERELASTIC", "二维小应变接触超弹性应明确拒绝");
}

/* 测试 CPS4 接触+J2 加载卸载残余状态、多增量自适应历史、接触/PEEQ/应力输出。 */
void test_contact_2d_material_plastic_cycle_output(void)
{
    const double young = 200000.0, yield0 = 200.0, slope = 1000.0;
    char text[16384], boundary[2048], path[1200], dat_path[1300], frd_path[1300];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double ep = (young * 0.003 - yield0) / (young + slope);
    double sigma = yield0 + slope * ep;
    double values[3], row[6];
    int status, k;

    snprintf(boundary, sizeof(boundary), "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,0.\n"
             "*BOUNDARY,AMPLITUDE=A1\n7,2,2,-0.006\n8,2,2,-0.006\n%s", S106_BOUNDARY_CPS_FIXED);
    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPS4", S106_J2, S106_CONTACT, boundary, "", "0.05,1.,1e-6,0.1", ""), "构造二维接触塑性加卸载输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_j2_unload.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 && result.is_contact_nonlinear == 1 && result.increment_count >= 10 && result.history_count >= 10 && result.iteration_count > 0 && result.max_free_residual < 1.0e-5, "接触塑性加卸载应完成多增量自适应求解");
    CT_CHECK(s106_max_peeq(&model, &result) > 1.0e-4 && fabs(s106_max_peeq(&model, &result) - ep) < 1.0e-5, "加卸载后塑性历史应保持峰值等效塑性应变");
    CT_CHECK(fabs(result.element_stress[1]) < 1.0e-4 && fabs(result.element_stress[0]) < 1.0e-4, "卸载到零位移后残余应力应回到零");
    for (k = 0; k < result.contact_status_count; ++k) {
        const CcxContactStatus *state = &result.contact_statuses[k];
        CT_CHECK(state->active == 0 && state->pressure == 0.0 && fabs(state->gap - 2.0 * ep) < 1.0e-5, "卸载后接触应失活且保留残余间隙");
    }
    CT_CHECK(fabs(result.displacements[7] + ep) < 1.0e-5 && fabs(result.displacements[13] - ep) < 1.0e-5 && fabs(result.displacements[3] - 0.5 * ep) < 1.0e-5, "卸载后两方块应保留塑性残余位移和横向塑性应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    CT_REQUIRE(s106_build_case( text, sizeof(text), "CPS4", S106_J2, S106_CONTACT, S106_BOUNDARY_CPS, "", "1.,1.,1.,1.", "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
                   "*CONTACT PRINT\nCDIS,CSTR,CELS\n"
                   "*CONTACT FILE,FREQUENCY=1\nCDISP,CSTRESS\n"
                   "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n"), "构造二维接触塑性输出输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_j2_output.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 2 && fabs(result.contact_statuses[0].pressure - sigma) < 1.0e-3 * sigma && fabs(result.contact_statuses[1].pressure - sigma) < 1.0e-3 * sigma && fabs(s106_max_peeq(&model, &result) - ep) < 1.0e-3 * ep && fabs(result.element_stress[1] + sigma) < 1.0e-3 * sigma, "接触峰值为解析 J2 平面应力单轴应力与 PEEQ");
    snprintf(path, sizeof(path), "%s/%s", g_ct_workdir, "ct2d_mat_j2_output_out");
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    CT_CHECK(dat_contact_lookup(dat_path, "contact stress", 5, values, 1) && fabs(values[0] - sigma) < 1.0e-3 * sigma && fabs(values[1]) < 1.0e-9 && frd_contact_row(frd_path, 5, row) && fabs(row[3] - sigma) < 1.0e-3 * sigma && fabs(row[4]) < 1.0e-9 && fabs(row[5]) < 1.0e-9, "接触 DAT/FRD 压力输出应与解析应力一致且面外分量为零");
    CT_CHECK(file_contains(dat_path, "equivalent plastic strain") && file_contains(dat_path, "stresses") && file_contains(frd_path, " -4  PE") && file_contains(frd_path, " -4  STRESS") && file_contains(frd_path, " -4  CONTACT"), "接触组合应写出 PEEQ、应力与接触输出块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 测试 CPS4 接触+Norton 蠕变时间积分、接触+Johnson-Cook 率相关塑性和
 * 接触+软化塑性代表工况的解析响应。 */
void test_contact_2d_material_creep_jc_softening(void)
{
    const double creep_young = 1000.0, poisson = 0.3, creep_sigma = 10.0;
    const double creep_strain = 0.0055;
    const double axial = -(creep_sigma / creep_young + creep_strain);
    const double top_displacement = 2.0 * axial - creep_sigma / 1.0e6;
    const double lateral = poisson * creep_sigma / creep_young + 0.5 * creep_strain;
    const double softening_ep = (200000.0 * 0.01 - 300.0) / 195000.0;
    const double softening_sigma = 300.0 - 5000.0 * softening_ep;
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double lo = 0.0, hi = 0.003, reaction;
    int status, i;

    CT_REQUIRE(s106_build_case( text, sizeof(text), "CPS4", S106_CREEP, S106_CONTACT_CREEP, S106_BOUNDARY_CPS_FIXED, "", "0.1,1.,0.1,0.1", "*CLOAD\n7,2,-5.\n8,2,-5.\n"), "构造二维接触蠕变输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_creep.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    reaction = result.reactions[1] + result.reactions[4];
    CT_CHECK(result.is_material_nonlinear == 1 && result.is_contact_nonlinear == 1 && result.increment_count == 10 && result.max_free_residual < 1.0e-5, "接触蠕变应完成 10 个固定时间增量");
    CT_CHECK(fabs(result.displacements[19] - top_displacement) < 1.0e-4 && fabs(result.displacements[3] - lateral) < 1.0e-4 && fabs(result.element_strain[1] - axial) < 1.0e-4 && fabs(reaction - creep_sigma) < 1.0e-4, "接触蠕变位移、侧向应变和反力应符合 Norton 时间积分解析");
    for (i = 0; i < result.contact_status_count; ++i) {
        CT_CHECK(result.contact_statuses[i].active == 1 && fabs(result.contact_statuses[i].pressure - creep_sigma) < 1.0e-5, "接触蠕变压力应保持恒定轴力");
    }
    CT_CHECK(s106_max_peeq(&model, &result) < 1.0e-12, "接触蠕变等效塑性应变应保持零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 80; ++i) {
        double mid = 0.5 * (lo + hi);
        if (200000.0 * (0.003 - mid) - s106_jc_yield(mid) > 0.0) lo = mid;
        else hi = mid;
    }
    {
        double ep = 0.5 * (lo + hi), sigma = s106_jc_yield(ep);
        CT_REQUIRE(s106_build_case(text, sizeof(text), "CPS4", S106_JC, S106_CONTACT, S106_BOUNDARY_CPS, "", "1.,1.,1.,1.", ""), "构造二维接触 Johnson-Cook 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct2d_mat_jc.inp", text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        reaction = result.reactions[1] + result.reactions[4];
        CT_CHECK(fabs(result.contact_statuses[0].pressure - sigma) < 1.0e-3 * sigma && fabs(s106_max_peeq(&model, &result) - ep) < 1.0e-3 * ep && fabs(result.element_stress[1] + sigma) < 1.0e-3 * sigma && fabs(result.element_stress[0]) < 1.0e-4 && fabs(result.element_stress[2]) < 1.0e-4 && fabs(reaction - sigma) < 1.0e-3 * sigma, "接触 Johnson-Cook 压力、PEEQ 和反力应符合率相关解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPS4", S106_SOFT, S106_CONTACT, S106_BOUNDARY_CPS_020, "", "0.2,1.,0.2,0.2", ""), "构造二维接触软化塑性输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_soft.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    reaction = result.reactions[1] + result.reactions[4];
    CT_CHECK(result.increment_count == 5 && fabs(result.contact_statuses[0].pressure - softening_sigma) <
                     1.0e-3 * softening_sigma && fabs(s106_max_peeq(&model, &result) - softening_ep) <
                     2.0e-3 * softening_ep && fabs(result.element_stress[1] + softening_sigma) <
                     1.0e-3 * softening_sigma && fabs(reaction - softening_sigma) < 1.0e-3 * softening_sigma, "接触软化塑性压力、PEEQ 和反力应符合多增量解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 测试 CPE4 平面应变固定横向与 CAX4 轴对称自由径向的接触+J2 解析响应。 */
void test_contact_2d_material_plane_strain_axisym(void)
{
    const double young = 200000.0, poisson = 0.3, yield0 = 200.0, slope = 1000.0;
    const double e_strain = 0.003, shear = young / (2.0 * (1.0 + poisson));
    const double q_trial = 2.0 * shear * e_strain;
    const double ep_pe = (q_trial - yield0) / (3.0 * shear + slope);
    const double q_new = yield0 + slope * ep_pe;
    const double mean = young / (3.0 * (1.0 - 2.0 * poisson)) * e_strain;
    const double axial_pe = mean + 2.0 * q_new / 3.0;
    const double lateral_pe = mean - q_new / 3.0;
    const double ep_ps = (young * e_strain - yield0) / (young + slope);
    const double sigma_ps = yield0 + slope * ep_ps;
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction, weighted = 0.0, peeq_average = 0.0, avg_yy;
    int status, i, k;

    CT_REQUIRE(s106_build_case(text, sizeof(text), "CPE4", S106_J2, S106_CONTACT, S106_BOUNDARY_CPE, "", "1.,1.,1.,1.", ""), "构造 CPE4 接触塑性解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_cpe4_analytic.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    reaction = result.reactions[1] + result.reactions[4];
    CT_CHECK(fabs(result.contact_statuses[0].pressure - axial_pe) < 1.0e-3 * axial_pe && fabs(result.contact_statuses[1].pressure - axial_pe) < 1.0e-3 * axial_pe && fabs(result.element_stress[1] + axial_pe) < 1.0e-3 * axial_pe && fabs(result.element_stress[0] + lateral_pe) < 1.0e-3 * lateral_pe && fabs(result.element_stress[2] + lateral_pe) < 1.0e-3 * lateral_pe && fabs(s106_max_peeq(&model, &result) - ep_pe) < 1.0e-3 * ep_pe && fabs(reaction - axial_pe) < 1.0e-3 * axial_pe, "CPE4 接触+J2 平面应变应力分量、PEEQ 与反力应满足解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    CT_REQUIRE(s106_build_case(text, sizeof(text), "CAX4", S106_J2, S106_CONTACT, S106_BOUNDARY_CAX, "", "1.,1.,1.,1.", ""), "构造 CAX4 接触塑性解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_mat_cax4_analytic.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    reaction = result.reactions[1] + result.reactions[4];
    for (i = 0; i < result.contact_status_count; ++i) {
        weighted += result.contact_statuses[i].pressure *
                    result.contact_statuses[i].slave_area;
    }
    avg_yy = 0.0;
    peeq_average = 0.0;
    {
        int count = 0;
        for (k = 0; k < model.element_count; ++k) {
            ccx_int offset = result.element_ip_offset[k];
            for (i = 0; i < result.element_ip_count[k]; ++i) {
                avg_yy += result.element_stress[((size_t)offset + (size_t)i) * 6 + 1];
                peeq_average += result.element_equivalent_plastic_strain[(size_t)offset + (size_t)i];
                ++count;
            }
        }
        avg_yy /= (double)count;
        peeq_average /= (double)count;
    }
    CT_CHECK(fabs(weighted / (3.0 * S106_PI) - sigma_ps) < 1.0e-3 * sigma_ps && fabs(reaction - sigma_ps * 3.0 * S106_PI) < 1.0e-3 * sigma_ps * 3.0 * S106_PI && fabs(avg_yy + sigma_ps) < 2.0e-3 * sigma_ps && fabs(peeq_average - ep_ps) < 2.0e-3 * ep_ps, "CAX4 接触+J2 轴对称加权压力、反力与 PEEQ 应满足解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
