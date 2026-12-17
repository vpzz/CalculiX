#include "test_contact_common.h"

#define T2D_PI 3.14159265358979323846
#define T2D_PN "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
#define T2D_AN "*NODE\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n5,1,1\n6,2,1\n7,2,2\n8,1,2\n"
#define T2D_MAT "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
#define T2D_SEC "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
#define T2D_SEC_AX "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
#define T2D_XFIX "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
#define T2D_LOAD "*CLOAD\n7,2,-5.\n8,2,-5.\n"
#define T2D_LOAD_AX "*CLOAD\n7,2,-5.235987755982989\n8,2,-4.188790204786390\n"
#define T2D_TIE "*TIE,NAME=T1,ADJUST=NO"
/*
 * 构造两个叠放二维/轴对称块通过 *TIE 绑定的输入：b、n 为输出缓冲区和容量；
 * 其余参数为节点、单元、材料、截面、边界、*TIE 选项行、*STEP 选项、*STATIC
 * 数据行与步内附加块。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int t2d_tie_case(char *b, size_t n, const char *nodes, const char *element,
                        const char *material, const char *section, const char *boundary,
                        const char *tie, const char *step_options, const char *static_line,
                        const char *step_extra)
{
    int k = snprintf(b, n, "%s*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n%s%s"
        "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n%s\nSSLAV,SMAST\n%s"
        "*STEP%s\n*STATIC\n%s\n%s*END STEP\n", nodes, element, material, section,
        tie, boundary, step_options, static_line, step_extra);
    return k >= 0 && (size_t)k < n;
}
/*
 * 测试二维/轴对称绑定解析与投影缓存、3 节点线边权重、ADJUST=YES 及
 * 未知面/重复名称/节点主面/温度组合/位置容差错误边界。
 */
void test_contact_2d_tie_parser_and_cache(void)
{
    static const char *const elements[4] = {"CPE4", "CPS4", "CAX4", "CPS4R"};
    char text[16384], name[128];
    CcxModel model; CcxAnalysisSpec spec; CcxContactWorkspace workspace;
    CcxStaticResult result; CcxError error; int status, i;
    for (i = 0; i < 4; ++i) {
        int axisymmetric = (i == 2);
        CT_REQUIRE(t2d_tie_case(text, sizeof(text), axisymmetric ? T2D_AN : T2D_PN,
            elements[i], T2D_MAT, axisymmetric ? T2D_SEC_AX : T2D_SEC, T2D_XFIX,
            "*TIE,NAME=T1,POSITION TOLERANCE=1e-6,ADJUST=NO", "", "0.1,1.,1e-6,0.1", ""),
            "构造二维绑定缓存输入失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        memset(&workspace, 0, sizeof(workspace));
        snprintf(name, sizeof(name), "ct2dt_cache_%d.inp", i);
        status = ct_build_contact_workspace(name, text, &model, &spec, &workspace, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.tie_count == 1 && workspace.ties[0].dimension2 == 1 &&
            workspace.ties[0].axisymmetric == axisymmetric && workspace.ties[0].anchor_count == 2 &&
            workspace.ties[0].anchors[0].master_node_count == 2 &&
            fabs(workspace.ties[0].anchors[0].weights[0] + workspace.ties[0].anchors[0].weights[1] - 1.0) < 1.0e-12,
            "二维/轴对称绑定缓存应记录维数和 2 节点线边权重");
        ccx_contact_workspace_free(&workspace); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        const char *input = "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.25,1\n"
            "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" T2D_MAT T2D_SEC
            "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\n9\n"
            "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        memset(&workspace, 0, sizeof(workspace));
        status = ct_build_contact_workspace("ct2dt_3node.inp", input, &model, &spec, &workspace, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.ties[0].anchors[0].master_node_count == 3 &&
            fabs(workspace.ties[0].anchors[0].weights[0] + 0.125) < 1.0e-12 &&
            fabs(workspace.ties[0].anchors[0].weights[1] - 0.375) < 1.0e-12 &&
            fabs(workspace.ties[0].anchors[0].weights[2] - 0.75) < 1.0e-12,
            "CPS8R 三节点线边应使用二次线边形函数权重投影");
        ccx_contact_workspace_free(&workspace); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        const char *shifted = "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1.02\n6,1,1.02\n7,1,2.02\n8,0,2.02\n";
        CT_REQUIRE(t2d_tie_case(text, sizeof(text), shifted, "CPE4", T2D_MAT, T2D_SEC,
            "*BOUNDARY\n1,1,2\n2,1,2\n", "*TIE,NAME=T1,POSITION TOLERANCE=0.05,ADJUST=YES", "",
            "0.1,1.,1e-6,0.1", ""), "构造二维 ADJUST 绑定输入失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct2dt_adjust.inp", text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 0 && fabs(result.displacements[4 * 3 + 1] + 0.02) < 1.0e-6 &&
            fabs(result.displacements[7 * 3 + 1] + 0.02) < 1.0e-6 && fabs(result.displacements[4 * 3 + 0]) < 1.0e-6,
            "二维 ADJUST=YES 应把从面移到主面投影且不产生普通接触状态");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
        CT_REQUIRE(t2d_tie_case(text, sizeof(text), shifted, "CPE4", T2D_MAT, T2D_SEC,
            "*BOUNDARY\n1,1,2\n2,1,2\n", "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO", "",
            "0.1,1.,1e-6,0.1", ""), "构造二维超容差绑定输入失败");
        expect_analysis_error("ct2dt_err_tolerance.inp", text, "位置容差", "二维绑定从节点超出位置容差应明确报错");
    }
    {
        const char *base = T2D_PN "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n" T2D_MAT T2D_SEC
            "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n";
        snprintf(text, sizeof(text), "%s*TIE,NAME=T1,ADJUST=NO\nNOSUCH,SMAST\n*STEP\n*STATIC\n*END STEP\n", base);
        expect_parse_error("ct2dt_err_unknown.inp", text, "不存在的面", "二维绑定未知从面应报错");
        snprintf(text, sizeof(text), "%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
            "*STEP\n*STATIC\n*END STEP\n", base);
        expect_parse_error("ct2dt_err_dup.inp", text, "重复", "二维绑定重复名称应报错");
        snprintf(text, sizeof(text), "%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n*BOUNDARY\n1,1,2\n2,1,2\n"
            "*STEP\n*STATIC\n*TEMPERATURE\n1,10.\n*END STEP\n", base);
        expect_analysis_error("ct2dt_err_temp.inp", text, "温度载荷", "二维小应变绑定与温度载荷组合应明确拒绝");
        snprintf(text, sizeof(text), "%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n*BOUNDARY\n1,1,2\n2,1,2\n"
            "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n1,10.\n*END STEP\n", base);
        expect_analysis_error("ct2dt_err_nlgeom_temp.inp", text, "温度载荷", "二维几何非线性绑定与温度组合应明确拒绝");
        snprintf(text, sizeof(text), "%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n*BOUNDARY\n1,1,2\n2,1,2\n"
            "*STEP\n*STATIC\n*END STEP\n", T2D_PN "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
            T2D_MAT T2D_SEC "*SURFACE,NAME=SMAST,TYPE=NODE\n3\n4\n*SURFACE,NAME=SSLAV,TYPE=NODE\n5\n6\n");
        expect_parse_error("ct2dt_err_master_node.inp", text, "主面", "二维绑定节点主面应明确拒绝");
    }
}
/*
 * 测试二维/轴对称绑定解析解：CPE/CPS/CAX 与节点厚度压缩、简单剪切、
 * 小应变 J2 塑性组合和 NLGEOM 线弹性组合的位移、应力、反力与连续性。
 */
void test_contact_2d_tie_analytical(void)
{
    static const char *const elements[4] = {"CPE4", "CPS4", "CAX4", "CPS4"};
    static const char *const nodes[4] = {T2D_PN, T2D_PN, T2D_AN, T2D_PN};
    static const char *const sections[4] = {T2D_SEC, T2D_SEC, T2D_SEC_AX,
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n*NODAL THICKNESS\n"
        "1,0.5\n2,0.5\n3,0.5\n4,0.5\n5,0.5\n6,0.5\n7,0.5\n8,0.5\n"};
    static const char *const loads[4] = {T2D_LOAD, T2D_LOAD, T2D_LOAD_AX, T2D_LOAD};
    static const double top_expected[4] = {-0.014857142857142858, -0.0182, -0.0014857142857142858, -0.0364};
    static const double reaction_expected[4] = {10.0, 10.0, 3.0 * T2D_PI, 10.0};
    static const double stress_expected[4] = {-10.0, -10.0, -1.0, -20.0};
    static const char *const shear_boundary = "*BOUNDARY\n1,1,2\n2,1,2\n3,2,2\n4,2,2\n5,2,2\n6,2,2\n7,2,2\n8,2,2\n"
        "7,1,1,0.01\n8,1,1,0.01\n";
    static const char *const plastic = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const plastic_boundary = "*BOUNDARY\n1,1,1\n2,1,1\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
        "1,2,2\n2,2,2\n7,2,2,-0.006\n8,2,2,-0.006\n";
    char text[16384], name[128];
    CcxModel model; CcxAnalysisSpec spec; CcxStaticResult result; CcxError error; int status, i;
    for (i = 0; i < 4; ++i) {
        double reaction, stress_yy;
        CT_REQUIRE(t2d_tie_case(text, sizeof(text), nodes[i], elements[i], T2D_MAT, sections[i],
            T2D_XFIX, T2D_TIE, "", "0.1,1.,1e-6,0.1", loads[i]), "构造二维绑定压缩输入失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result);
        ccx_error_init(&error);
        snprintf(name, sizeof(name), "ct2dt_compress_%d.inp", i);
        status = run_contact_case(name, text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        reaction = result.reactions[1] + result.reactions[4];
        stress_yy = result.element_stress[(size_t)result.element_ip_offset[0] * 6 + 1];
        CT_CHECK(result.contact_status_count == 0 && result.is_contact_nonlinear == 1 &&
            fabs(result.displacements[6 * 3 + 1] - top_expected[i]) < 1.0e-5 &&
            fabs(result.displacements[7 * 3 + 1] - top_expected[i]) < 1.0e-5 &&
            fabs(result.displacements[4 * 3 + 1] - result.displacements[3 * 3 + 1]) < 1.0e-5 &&
            fabs(result.displacements[5 * 3 + 1] - result.displacements[2 * 3 + 1]) < 1.0e-5,
            "二维/轴对称绑定压缩位移与界面连续性应符合解析");
        CT_CHECK(fabs(reaction - reaction_expected[i]) < 1.0e-4 &&
            fabs(stress_yy - stress_expected[i]) < 1.0e-4 && result.max_free_residual < 1.0e-5,
            "二维/轴对称绑定压缩反力与轴向应力应符合解析");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    CT_REQUIRE(t2d_tie_case(text, sizeof(text), T2D_PN, "CPE4", T2D_MAT, T2D_SEC, shear_boundary,
        T2D_TIE, "", "0.1,1.,1e-6,0.1", ""), "构造二维绑定剪切输入失败");
    ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result); ccx_error_init(&error);
    status = run_contact_case("ct2dt_shear.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 0 && fabs(result.displacements[4 * 3 + 0] - 0.005) < 1.0e-5 &&
        fabs(result.displacements[5 * 3 + 0] - 0.005) < 1.0e-5 && fabs(result.displacements[6 * 3 + 0] - 0.01) < 1.0e-9 &&
        fabs(result.reactions[0] + result.reactions[3] + 1.923076923076923) < 1.0e-4 &&
        fabs(result.element_stress[(size_t)result.element_ip_offset[0] * 6 + 3] - 1.923076923076923) < 1.0e-4 &&
        result.max_free_residual < 1.0e-6, "二维绑定简单剪切位移、反力和切应力应符合解析");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    CT_REQUIRE(t2d_tie_case(text, sizeof(text), T2D_PN, "CPE4", plastic, T2D_SEC, plastic_boundary,
        T2D_TIE, "", "0.2,1.,0.2,0.2", ""), "构造二维绑定塑性输入失败");
    ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result); ccx_error_init(&error);
    status = run_contact_case("ct2dt_plastic.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        double maximum_peeq = 0.0; ccx_int e; int ip;
        for (e = 0; e < model.element_count; ++e) {
            ccx_int offset = result.element_ip_offset[e]; int count = result.element_ip_count[e];
            for (ip = 0; ip < count; ++ip) {
                maximum_peeq = fmax(maximum_peeq, result.element_equivalent_plastic_strain[(size_t)offset + (size_t)ip]);
            }
        }
        CT_CHECK(result.is_material_nonlinear == 1 && result.contact_status_count == 0 && maximum_peeq > 1.0e-5 &&
            fabs(result.displacements[4 * 3 + 1] - result.displacements[3 * 3 + 1]) < 1.0e-5 &&
            result.max_free_residual < 1.0e-4, "二维小应变绑定与 J2 塑性组合应产生塑性应变并保持界面连续");
    }
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    for (i = 0; i < 2; ++i) {
        CT_REQUIRE(t2d_tie_case(text, sizeof(text), T2D_PN, elements[i], T2D_MAT, T2D_SEC, T2D_XFIX,
            T2D_TIE, ",NLGEOM", "0.1,1.,1e-6,0.1", T2D_LOAD), "构造二维 NLGEOM 绑定输入失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result); ccx_error_init(&error);
        snprintf(name, sizeof(name), "ct2dt_nlgeom_%d.inp", i);
        status = run_contact_case(name, text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 && result.contact_status_count == 0 &&
            fabs(result.displacements[6 * 3 + 1] - top_expected[i]) < 1.0e-3 &&
            fabs(result.reactions[1] + result.reactions[4] - 10.0) < 1.0e-4 &&
            fabs(result.displacements[4 * 3 + 1] - result.displacements[3 * 3 + 1]) < 1.0e-5 &&
            result.max_free_residual < 1.0e-4, "二维 NLGEOM 线弹性绑定位移、反力与连续性应符合解析趋势");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
}
/*
 * 测试二维绑定与节点面/面面接触组合、二维 TIED 接触对组合以及输出中
 * 不产生绑定引起的普通接触状态。
 */
void test_contact_2d_tie_contact_combinations(void)
{
    static const char *const contact_blocks[2] = {
        "*SURFACE,NAME=SSLAV2,TYPE=NODE\nNSLAV3\n*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV2,SMAST2\n",
        "*SURFACE,NAME=SSLAV2\n3,S1\n*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSLAV2,SMAST2\n"};
    const char *mesh = "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n9,0,2\n10,1,2\n"
        "11,1,3\n12,0,3\n*NSET,NSET=NSLAV3\n9,10\n*ELEMENT,TYPE=CPE4,ELSET=EALL\n"
        "1,1,2,3,4\n2,5,6,7,8\n3,9,10,11,12\n" T2D_MAT T2D_SEC
        "*SURFACE,NAME=SMAST1\n1,S3\n*SURFACE,NAME=SSLAV1\n2,S1\n*TIE,NAME=T1,ADJUST=NO\nSSLAV1,SMAST1\n"
        "*SURFACE,NAME=SMAST2\n2,S3\n";
    const char *rest = "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n"
        "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n9,1,1\n10,1,1\n11,1,1\n12,1,1\n"
        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n*CLOAD\n11,2,-5.\n12,2,-5.\n*END STEP\n";
    char text[16384], name[128];
    CcxModel model; CcxAnalysisSpec spec; CcxStaticResult result; CcxError error; int status, i;
    for (i = 0; i < 2; ++i) {
        ccx_int k; int pressure_ok = 1;
        snprintf(text, sizeof(text), "%s%s%s", mesh, contact_blocks[i], rest);
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result); ccx_error_init(&error);
        snprintf(name, sizeof(name), "ct2dt_combo_%d.inp", i);
        status = run_contact_case(name, text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_REQUIRE(result.contact_status_count > 0, "二维绑定与接触组合应产生接触状态");
        for (k = 0; k < result.contact_status_count; ++k) {
            const CcxContactStatus *state = &result.contact_statuses[k];
            if (!(state->active == 1 && state->pressure > 9.9 && state->pressure < 10.1)) { pressure_ok = 0; }
        }
        CT_CHECK(pressure_ok == 1 && fabs(result.reactions[1] + result.reactions[4] - 10.0) < 1.0e-3 &&
            fabs(result.displacements[4 * 3 + 1] - result.displacements[3 * 3 + 1]) < 1.0e-5 &&
            fabs(result.displacements[5 * 3 + 1] - result.displacements[2 * 3 + 1]) < 1.0e-5 &&
            result.max_free_residual < 1.0e-4, "二维绑定与节点面/面面接触组合应压力/反力平衡且界面连续");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        const char *tied_input = T2D_PN "*NSET,NSET=NSLAV\n5,6\n*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
            T2D_MAT T2D_SEC "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n" T2D_XFIX
            "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n*CLOAD\n7,2,-5.\n8,2,-5.\n*END STEP\n";
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_static_result_init(&result); ccx_error_init(&error);
        status = run_contact_case("ct2dt_tied_pair.inp", tied_input, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.is_contact_nonlinear == 1 && result.contact_status_count == 0 &&
            fabs(result.displacements[6 * 3 + 1] + 0.014857142857142858) < 1.0e-5 &&
            fabs(result.displacements[4 * 3 + 1] - result.displacements[3 * 3 + 1]) < 1.0e-5 &&
            fabs(result.reactions[1] + result.reactions[4] - 10.0) < 1.0e-4 && result.max_free_residual < 1.0e-5,
            "二维 TIED 接触对应约束位移且不产生普通接触状态");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
}
