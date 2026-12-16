#include "test_contact_common.h"

#define CTNL_PI 3.14159265358979323846

/* 共享二维叠块输入片段。 */
static const char *const NL_MATERIAL = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
static const char *const NL_SECTION = "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";
static const char *const NL_BOUNDARY =
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n";
static const char *const NL_CONTACT =
    "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
    "*SURFACE INTERACTION,NAME=SI1\n"
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";

/* 构造叠块二维输入；buffer、size：缓冲区，element：单元，material/section/
 * contact/boundary/step_options/step_extra：各输入块；成功返回 1。 */
static int build_2d_nlgeom_case(char *buffer, size_t size,
                                const char *element, const char *material,
                                const char *section, const char *contact,
                                const char *boundary,
                                const char *step_options,
                                const char *step_extra)
{
    int length = snprintf(
        buffer, size,
        "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
        "*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NTOP\n7,8\n"
        "*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "%s%s%s%s*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n%s*END STEP\n",
        element, material, section, contact, boundary, step_options,
        step_extra);
    return length >= 0 && (size_t)length < size;
}

/* 测试二维 NLGEOM 接触正例（CPE4/CPS4）与绑定、塑性、温度、非实体拒绝。 */
void test_contact_2d_nlgeom_validation(void)
{
    static const char *const elements[2] = {"CPE4", "CPS4"};
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;
    int k;

    for (i = 0; i < 2; ++i) {
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), elements[i], NL_MATERIAL,
                       NL_SECTION, NL_CONTACT, NL_BOUNDARY, ",NLGEOM",
                       "*CLOAD\nNTOP,2,-0.5\n"),
                   "构造二维 NLGEOM 接触正例失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case(i == 0 ? "ctnl_cpe4.inp"
                                         : "ctnl_cps4.inp",
                                  text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.is_nonlinear == 1 &&
                     result.is_contact_nonlinear == 1 &&
                     result.contact_status_count == 2,
                 "二维 NLGEOM 接触正例应产生两条接触状态");
        for (k = 0; k < 2; ++k) {
            CT_CHECK(result.contact_statuses[k].active == 1 &&
                         fabs(result.contact_statuses[k].pressure - 1.0) <
                             1.0e-4,
                     "二维 NLGEOM 接触压力应满足线性罚关系");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *tie =
            "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
        const char *plastic = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                              "*PLASTIC\n200.,0.\n300.,0.1\n";
        const char *thermal =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n";
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", NL_MATERIAL, NL_SECTION,
                       tie, NL_BOUNDARY, ",NLGEOM", ""),
                   "构造二维 NLGEOM 绑定拒绝输入失败");
        expect_analysis_error("ctnl_reject_tie.inp", text, "绑定",
                              "二维 NLGEOM 绑定应明确拒绝");
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", plastic, NL_SECTION,
                       NL_CONTACT, NL_BOUNDARY, ",NLGEOM", ""),
                   "构造二维 NLGEOM 塑性拒绝输入失败");
        expect_analysis_error("ctnl_reject_plastic.inp", text, "塑性",
                              "二维 NLGEOM 接触与塑性组合应明确拒绝");
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", thermal, NL_SECTION,
                       NL_CONTACT, NL_BOUNDARY, ",NLGEOM",
                       "*TEMPERATURE\nNALL,10.\n"),
                   "构造二维 NLGEOM 温度拒绝输入失败");
        expect_analysis_error("ctnl_reject_temp.inp", text, "温度",
                              "二维 NLGEOM 接触与温度组合应明确拒绝");
    }
}

/* 测试倾斜大转动主面下当前法向、从面面积、间隙压力与收敛。 */
void test_contact_2d_nlgeom_tilted_compression(void)
{
    const char *input =
        "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
        "*NSET,NSET=NSLAV\n5,6\n*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*BOUNDARY\n1,1,2\n2,1,2\n4,1,2\n3,1,1,0.1\n3,2,2,0.15\n"
        "7,1,1\n8,1,1\n7,2,2,-0.2\n8,2,2,-0.2\n"
        "*STEP,NLGEOM\n*STATIC\n0.05,1.,1e-6,0.1\n*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n";
    double edge_length = sqrt(1.1 * 1.1 + 0.15 * 0.15);
    double expected_normal[2] = {-0.15 / edge_length, 1.1 / edge_length};
    double u5x;
    double u5y;
    double u6x;
    double u6y;
    double slave_length;
    double expected_area;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ctnl_tilt.inp", input, &model, &spec, &result,
                              &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.increment_count >= 5 && result.iteration_count > 0 &&
                 result.contact_status_count == 2,
             "倾斜大转动二维接触应完成多增量 Newton 收敛");
    u5x = result.displacements[4 * 3 + 0];
    u5y = result.displacements[4 * 3 + 1];
    u6x = result.displacements[5 * 3 + 0];
    u6y = result.displacements[5 * 3 + 1];
    slave_length = sqrt((1.0 + u6x - u5x) * (1.0 + u6x - u5x) +
                        (u6y - u5y) * (u6y - u5y));
    expected_area = 0.5 * slave_length;
    for (i = 0; i < 2; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];

        CT_CHECK(state->active == 1, "倾斜压缩接触从节点应保持激活");
        CT_CHECK(fabs(state->normal[0] - expected_normal[0]) < 1.0e-6 &&
                     fabs(state->normal[1] - expected_normal[1]) < 1.0e-6 &&
                     fabs(state->normal[2]) < 1.0e-12,
                 "接触法向应随变形后的主面转动");
        CT_CHECK(fabs(state->slave_area - expected_area) < 1.0e-6 &&
                     fabs(state->pressure + 1.0e6 * state->gap) <
                         1.0e-3 * fmax(1.0, state->pressure),
                 "从节点面积应按当前从面边长更新并满足线性压力-过盈");
    }
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "倾斜大转动接触求解残差应满足要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 测试轴对称当前 2*pi*r 面积与小载荷下 NLGEOM/小应变接触一致性。 */
void test_contact_2d_nlgeom_axisym_and_small_load(void)
{
    const char *axisym =
        "*NODE\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n5,1,1\n6,2,1\n7,2,2\n8,1,2\n"
        "*NSET,NSET=NBASE\n1,2\n*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NTOP\n7,8\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*BOUNDARY\nNBASE,1,2\nNTOP,2,2,-0.15\n"
        "*STEP,NLGEOM\n*STATIC\n0.05,1.,1e-6,0.1\n*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double u5x;
    double u5y;
    double u6x;
    double u6y;
    double length;
    double area5;
    double area6;
    double nl_y;
    double nl_pressure;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ctnl_axisym.inp", axisym, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.contact_status_count == 2,
             "轴对称二维 NLGEOM 接触应产生两条状态");
    u5x = result.displacements[4 * 3 + 0];
    u5y = result.displacements[4 * 3 + 1];
    u6x = result.displacements[5 * 3 + 0];
    u6y = result.displacements[5 * 3 + 1];
    length = sqrt((1.0 + u6x - u5x) * (1.0 + u6x - u5x) +
                  (u6y - u5y) * (u6y - u5y));
    area5 = length / 2.0 * 2.0 * CTNL_PI * (1.0 + u5x);
    area6 = length / 2.0 * 2.0 * CTNL_PI * (2.0 + u6x);
    CT_CHECK(result.contact_statuses[0].active == 1 &&
                 result.contact_statuses[1].active == 1,
             "轴对称大变形接触从节点应保持激活");
    CT_CHECK(fabs(result.contact_statuses[0].slave_area - area5) <
                 1.0e-6 * area5 &&
                 fabs(result.contact_statuses[1].slave_area - area6) <
                     1.0e-6 * area6,
             "轴对称从节点面积应按当前边长和当前 2*pi*r 计算");
    CT_CHECK(fabs(area5 - CTNL_PI) > 1.0e-3,
             "轴对称大变形应体现当前半径对接触面积的更新");
    CT_CHECK(fabs(result.contact_statuses[0].pressure +
                  1.0e6 * result.contact_statuses[0].gap) <
                 1.0e-3 * fmax(1.0, result.contact_statuses[0].pressure),
             "轴对称接触应满足线性压力-过盈");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "轴对称大变形接触求解残差应满足要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    {
        CcxStaticResult linear_result;

        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", NL_MATERIAL, NL_SECTION,
                       NL_CONTACT, NL_BOUNDARY, ",NLGEOM",
                       "*CLOAD\nNTOP,2,-0.001\n"),
                   "构造小载荷二维 NLGEOM 接触输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ctnl_small_nl.inp", text, &model, &spec,
                                  &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        nl_y = result.displacements[4 * 3 + 1];
        nl_pressure = result.contact_statuses[0].pressure;
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", NL_MATERIAL, NL_SECTION,
                       NL_CONTACT, NL_BOUNDARY, "",
                       "*CLOAD\nNTOP,2,-0.001\n"),
                   "构造小载荷二维小应变接触输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&linear_result);
        ccx_error_init(&error);
        status = run_contact_case("ctnl_small_linear.inp", text, &model,
                                  &spec, &linear_result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(nl_y - linear_result.displacements[4 * 3 + 1]) <
                     1.0e-10 &&
                     fabs(nl_pressure -
                          linear_result.contact_statuses[0].pressure) <
                         1.0e-8,
                 "小载荷下二维 NLGEOM 接触应与小应变接触一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/* 测试二维 NLGEOM 摩擦粘着、滑动和当前构型接触 DAT 输出块。 */
void test_contact_2d_nlgeom_friction_and_output(void)
{
    const char *boundary =
        "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
        "NTOP,1,1,0.1\nNTOP,2,2,-0.05\n";
    const double mus[2] = {5.0, 0.05};
    char text[16384];
    char contact[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int case_index;

    for (case_index = 0; case_index < 2; ++case_index) {
        int i;

        snprintf(contact, sizeof(contact),
                 "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
                 "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
                 "*SURFACE INTERACTION,NAME=SI1\n"
                 "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
                 "*FRICTION\n%.3g,100000.\n", mus[case_index]);
        CT_REQUIRE(build_2d_nlgeom_case(
                       text, sizeof(text), "CPE4", NL_MATERIAL, NL_SECTION,
                       contact, boundary, ",NLGEOM",
                       "*CONTACT PRINT\nCDIS,CSTR,CELS,CF\n"),
                   "构造二维 NLGEOM 摩擦输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case(case_index == 0 ? "ctnl_stick.inp"
                                                  : "ctnl_slip.inp",
                                  text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 2 &&
                     result.is_contact_nonlinear == 1,
                 "二维 NLGEOM 摩擦接触应产生两条状态");
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            double traction = vector_length(state->traction);

            CT_CHECK(state->active == 1, "摩擦接触从节点应保持激活");
            if (case_index == 0) {
                CT_CHECK(state->stick == 1 && fabs(state->slip) < 1.0e-9 &&
                             traction < mus[case_index] * state->pressure,
                         "高摩擦系数下二维 NLGEOM 接触应粘着");
            } else {
                CT_CHECK(state->stick == 0 && state->slip > 1.0e-3 &&
                             fabs(traction -
                                  mus[case_index] * state->pressure) <
                                 1.0e-3 * state->pressure,
                         "低摩擦系数下二维 NLGEOM 接触应滑动到库仑容量");
            }
        }
        if (case_index == 1) {
            double values[3];

            snprintf(path, sizeof(path), "%s/ctnl_slip_out",
                     g_ct_workdir != NULL ? g_ct_workdir : ".");
            status = ccx_output_write_results(&model, &spec, &result, path,
                                              &error);
            CT_CHECK(status == CCX_OK,
                     "二维 NLGEOM 接触结果文件应能写出");
            snprintf(path, sizeof(path), "%s/ctnl_slip_out.dat",
                     g_ct_workdir != NULL ? g_ct_workdir : ".");
            CT_CHECK(file_contains(path, "contact spring energy") &&
                         file_contains(path, "statistics for slave") &&
                         dat_contact_lookup(path, "contact stress", 5,
                                            values, 1) == 1,
                     "二维 NLGEOM 接触 DAT 应写出接触能、统计与应力块");
            CT_CHECK(fabs(values[0] - result.contact_statuses[0].pressure) <
                         1.0e-4 &&
                         fabs(fabs(values[1]) -
                              mus[case_index] *
                                  result.contact_statuses[0].pressure) <
                             1.0e-3 * result.contact_statuses[0].pressure,
                     "二维 NLGEOM 接触应力输出应反映当前压力与摩擦力");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
