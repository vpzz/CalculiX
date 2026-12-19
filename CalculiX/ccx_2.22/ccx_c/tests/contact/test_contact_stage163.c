#include "test_contact_common.h"

/* 两个等截面 C3D8 立方体：z=0..1 与 z=1..2，接触面 S2/S1 对齐。 */
static const char *S163_MESH =
    "*NODE\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
    "*NSET,NSET=NBOT\n1,2,3,4\n"
    "*NSET,NSET=NSIDE\n5,6,7,8,9,10,11,12,13,14,15,16\n"
    "*NSET,NSET=NTOP\n13,14,15,16\n"
    "*NSET,NSET=NALL\n1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "2,9,10,11,12,13,14,15,16\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";

/* 构造对齐 MORTAR 接触输入文本。
 * buffer、size：输出缓冲区与容量；interaction：相互作用块；
 * boundary：边界块；step_options：*STEP 选项；increment：*STATIC 数据；
 * loads：载荷数据；outputs：步内输出块；pair_extra：接触对附加选项。 */
static void build_s163(char *buffer, size_t size, const char *interaction,
                       const char *boundary, const char *step_options,
                       const char *increment, const char *loads,
                       const char *outputs, const char *pair_extra)
{
    snprintf(buffer, size,
             "%s*SURFACE,NAME=SMAST\n1,S2\n"
             "*SURFACE,NAME=SSLAV\n2,S1\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=MORTAR%s\nSSLAV,SMAST\n"
             "%s%s*STEP%s\n*STATIC\n%s*CLOAD\n%s%s*END STEP\n",
             S163_MESH, pair_extra == NULL ? "" : pair_extra, interaction,
             boundary, step_options == NULL ? "" : step_options,
             increment == NULL ? "" : increment,
             loads == NULL ? "" : loads, outputs == NULL ? "" : outputs);
}

/* 运行 MORTAR 静态算例并返回求解状态。 */
static int run_s163(const char *name, const char *text, CcxModel *model,
                    CcxAnalysisSpec *spec, CcxStaticResult *result,
                    CcxError *error)
{
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    ccx_error_init(error);
    return run_contact_case(name, text, model, spec, result, error);
}

/*
 * 测试三维 C3D8 对齐 MORTAR LINEAR 压缩：法向压力-过盈、双基输出间隙、
 * 位移解析平衡和全部从节点激活。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_linear(void)
{
    static const char *const interaction =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n";
    static const char *const boundary =
        "*BOUNDARY\nNBOT,1,3\nNSIDE,1,2\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double compression = 10.0 / CT_STACK_EFF_MODULUS;
    double overclosure = 10.0 / 1.0e6;
    double reaction_z = 0.0;
    ccx_int i;
    int status;

    build_s163(text, sizeof(text), interaction, boundary, "",
               "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n", NULL, NULL);
    status = run_s163("s163_linear.inp", text, &model, &spec, &result,
                      &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_nonlinear == 1 &&
                 result.is_contact_nonlinear == 1,
             "MORTAR 接触应产生四条从节点状态并标记接触非线性");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double area = state->slave_area;

        CT_CHECK(state->active == 1 && state->stick == 1 &&
                     !state->surface_to_surface && state->mortar == 1,
                 "MORTAR 从节点应激活粘着且标记为 MORTAR 状态");
        CT_CHECK(fabs(area - 0.25) < 1e-9 &&
                     fabs(state->pressure - 10.0) < 1e-5 &&
                     fabs(state->gap + 0.25 * overclosure) < 1e-9,
                 "MORTAR 对偶权重 0.25 下压力 10 与双基输出间隙应正确");
        CT_CHECK(fabs(state->local_traction[0]) < 1e-8 &&
                     fabs(state->local_traction[1]) < 1e-8 &&
                     vector_length(state->traction) < 1e-8,
                 "无摩擦 MORTAR 接触切向输出应为零");
        reaction_z += state->pressure * area;
    }
    CT_CHECK(fabs(reaction_z - 10.0) < 1e-5,
             "四个从节点压力面积合力应平衡竖向载荷 10");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + compression +
                  overclosure) < 2e-6 &&
                 fabs(result.displacements[12 * 3 + 2] + 2.0 * compression +
                      overclosure) < 2e-6,
             "界面与顶部节点竖向位移应匹配罚过盈串联压缩解析");
    CT_CHECK(result.max_free_residual < 1e-6,
             "MORTAR 压缩算例自由方程残差应满足收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 MORTAR 无显式 *SURFACE BEHAVIOR 默认 HARD 与显式 HARD 约束、
 * 几何非线性选项以及默认步增量。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_hard(void)
{
    static const char *const boundary =
        "*BOUNDARY\nNBOT,1,3\nNSIDE,1,2\n";
    static const char *const interaction_default =
        "*SURFACE INTERACTION,NAME=SI1\n";
    static const char *const interaction_hard =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double compression = 10.0 / CT_STACK_EFF_MODULUS;
    int status;
    int variant;

    for (variant = 0; variant < 2; ++variant) {
        const char *interaction =
            variant == 0 ? interaction_default : interaction_hard;

        build_s163(text, sizeof(text), interaction, boundary, "", NULL,
                   "NTOP,3,-2.5\n", NULL, NULL);
        status = run_s163(variant == 0 ? "s163_hard_default.inp"
                                       : "s163_hard_explicit.inp",
                          text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 4 &&
                     result.is_contact_nonlinear == 1,
                 "默认/显式 HARD MORTAR 均应产生四条接触状态");
        {
            ccx_int i;
            int all_active = 1;
            double pressure_max_diff = 0.0;

            for (i = 0; i < result.contact_status_count; ++i) {
                const CcxContactStatus *state =
                    &result.contact_statuses[i];
                double diff = fabs(state->pressure - 10.0);

                if (!state->active || !state->mortar) {
                    all_active = 0;
                }
                if (diff > pressure_max_diff) {
                    pressure_max_diff = diff;
                }
            }
            CT_CHECK(all_active && pressure_max_diff < 1e-3,
                     "HARD MORTAR 接触压力应以高罚刚度逼近 10");
        }
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] + compression) <
                     2e-6 &&
                     fabs(result.displacements[12 * 3 + 2] +
                          2.0 * compression) < 2e-6,
                 "HARD MORTAR 位移应逼近无过盈绑定压缩解");
        CT_CHECK(result.max_free_residual < 1e-6,
                 "HARD MORTAR 自由方程残差应满足收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 MORTAR 库仑粘着摩擦：切向输出满足罚刚度滑移关系、保持粘着标志、
 * 固定底反力平衡水平载荷，并验证接触文件输出与 DAT 不自动输出状态表。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_friction_output(void)
{
    static const char *const interaction =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
        "*FRICTION\n0.5,1.E5\n";
    static const char *const boundary = "*BOUNDARY\nNBOT,1,3\n";
    static const char *const outputs =
        "*NODE PRINT,NSET=NALL\nU\n"
        "*CONTACT FILE\nCDISP\n";
    char text[16384];
    char path[1200];
    char frd_path[1300];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_x = 0.0;
    double reaction_z = 0.0;
    ccx_int i;
    int status;

    build_s163(text, sizeof(text), interaction, boundary, ",NLGEOM",
               "0.5,1.\n", "NTOP,3,-2.5\nNTOP,1,0.25\n", outputs, NULL);
    status = run_s163("s163_friction.inp", text, &model, &spec, &result,
                      &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "MORTAR 摩擦应产生四条从节点状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double area = state->slave_area;
        double expected_x = 1.0e5 / area * state->local_relative[0];
        double expected_y = 1.0e5 / area * state->local_relative[1];

        CT_CHECK(state->active == 1 && state->stick == 1 &&
                     fabs(state->slip) < 1e-12,
                 "水平载荷小于摩擦容量时应保持粘着");
        CT_CHECK(fabs(state->local_traction[0] - expected_x) < 1e-4 &&
                     fabs(state->local_traction[1] - expected_y) < 1e-4,
                 "粘着切向应力应等于切向罚刚度乘双基滑移并位于切平面");
    }
    for (i = 0; i < 8; ++i) {
        reaction_x += result.reactions[i * 3 + 0];
        reaction_z += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_x + 1.0) < 1e-4 &&
                 fabs(reaction_z - 10.0) < 1e-4,
             "固定底面反力应平衡水平 1 与竖向 10 载荷");
    snprintf(path, sizeof(path), "%s/s163_friction_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
    {
        char dat_path[1300];
        snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
        CT_CHECK(count_frd_contact_rows(frd_path) == 4 &&
                     file_contains(dat_path,
                                   "displacements (vx,vy,vz)"),
                 "MORTAR CONTACT FILE 应输出四个从节点行且 NODE PRINT 输出位移");
        CT_CHECK(!file_contains(dat_path, "contact status (slave node"),
                 "MORTAR 接触不应在未请求时自动写出 DAT 接触状态表");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 MORTAR 位移控制库仑滑动：切向应力达到摩擦锥上限、滑动标志置零、
 * 压力与切向输出位于主面切平面并收敛。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_sliding(void)
{
    static const char *const interaction =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
        "*FRICTION\n0.05,1.E5\n";
    static const char *const boundary =
        "*BOUNDARY\n"
        "1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "5,1,3\n6,1,3\n7,1,3\n8,1,3\n"
        "13,1,1,0.01\n14,1,1,0.01\n15,1,1,0.01\n16,1,1,0.01\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int i;
    int status;

    build_s163(text, sizeof(text), interaction, boundary, ",NLGEOM",
               "0.5,1.\n", "NTOP,3,-2.5\n", NULL, NULL);
    status = run_s163("s163_sliding.inp", text, &model, &spec, &result,
                      &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.max_free_residual < 1e-6,
             "MORTAR 库仑滑动算例应产生四条状态并收敛");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double magnitude = sqrt(state->local_traction[0] *
                                    state->local_traction[0] +
                                state->local_traction[1] *
                                    state->local_traction[1]);
        double capacity = 0.05 * state->pressure;

        CT_CHECK(state->active == 1 && state->stick == 0 &&
                     state->pressure > 0.0,
                 "位移控制滑动接触应保持激活且标记滑动");
        CT_CHECK(fabs(magnitude - capacity) < 1e-3,
                 "滑动切向应力幅值应等于摩擦系数乘接触压力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 MORTAR 几何非线性大变形压缩：收敛残差、竖向反力平衡与接触状态。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_nlgeom(void)
{
    static const char *const interaction =
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n";
    static const char *const boundary =
        "*BOUNDARY\nNBOT,1,3\nNSIDE,1,2\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_z = 0.0;
    double pressure_sum = 0.0;
    ccx_int i;
    int status;

    build_s163(text, sizeof(text), interaction, boundary, ",NLGEOM",
               "0.1,1.,1e-6,0.1\n", "NTOP,3,-10.\n", NULL, NULL);
    status = run_s163("s163_nlgeom.inp", text, &model, &spec, &result,
                      &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 &&
                 result.contact_status_count == 4 &&
                 result.increment_count >= 1,
             "MORTAR NLGEOM 大变形算例应产生非线性结果与四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];

        CT_CHECK(state->active == 1 && state->pressure > 0.0 &&
                     isfinite(state->gap) && isfinite(state->pressure),
                 "大变形下接触状态应保持激活且接触量有限");
        pressure_sum += state->pressure * state->slave_area;
    }
    for (i = 0; i < 8; ++i) {
        reaction_z += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_z - 40.0) < 1e-3 &&
                 fabs(pressure_sum - 40.0) < 1e-3 &&
                 result.max_free_residual < 1e-6,
             "大变形 MORTAR 接触反力与压力合力应平衡竖向载荷 40");
    CT_CHECK(result.displacements[12 * 3 + 2] < -4.0 * 10.0 /
                  CT_STACK_EFF_MODULUS * 0.9,
             "大变形顶部压缩位移应与载荷量级一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 MORTAR 不支持组合的明确报错：TIED/指数/表格行为以及二维/节点
 * 从面已由解析或工作区校验拒绝。
 * 无入参；通过断言记录检查结果。
 */
void test_contact_stage163_mortar_errors(void)
{
    static const char *const boundary =
        "*BOUNDARY\nNBOT,1,3\nNSIDE,1,2\n";
    static const char *const behaviors[3] = {
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n1.e-4,0.01\n",
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n10.,1.e-5\n"
    };
    char text[16384];
    int i;

    for (i = 0; i < 3; ++i) {
        build_s163(text, sizeof(text), behaviors[i], boundary, NULL,
                   "0.5,1.\n", "NTOP,3,-2.5\n", NULL, NULL);
        expect_analysis_error(i == 0 ? "s163_tied.inp" :
                              (i == 1 ? "s163_exp.inp" : "s163_tab.inp"),
                              text, "MORTAR",
                              "MORTAR 仅支持 LINEAR/HARD 或默认行为");
    }
    build_s163(text, sizeof(text),
               "*SURFACE INTERACTION,NAME=SI1\n"
               "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n",
               boundary, "", "0.5,1.\n", "NTOP,3,-2.5\n", NULL,
               ",SMALL SLIDING");
    expect_parse_error("s163_small_sliding.inp", text, "SMALL SLIDING",
                       "MORTAR 接触对不接受 SMALL SLIDING");
}
