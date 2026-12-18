#include "test_contact_common.h"

/*
 * 阶段131 频率分析中 *MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD 测试。
 */
#define S131_MESH \
    "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n" \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n" \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n" \
    "*NSET,NSET=NSLAVN\n5,6\n"
#define S131_SURFACES \
    "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n" \
    "*SURFACE,NAME=SSLAVN,TYPE=NODE\nNSLAVN\n"
#define S131_BOUNDARY \
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n7,1,2\n8,1,2\n"
#define S131_S2S_LINEAR \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSLAV,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6,3.\n"
#define S131_N2S_LINEAR \
    "*CONTACT PAIR,INTERACTION=SI1\nSSLAVN,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6,3.\n"
#define S131_S2S_TIED \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSLAV,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n"
#define S131_STEP12 \
    "*STEP\n*FREQUENCY\n2\n*END STEP\n" \
    "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n7,2,2,-0.01\n8,2,2,-0.01\n" \
    "*END STEP\n"
#define S131_MAX_MODES 4

/* 判断两个特征值是否在相对容差内一致。 */
static int stage131_close(double left, double right, double tolerance)
{
    double scale = fmax(fabs(left), fabs(right));

    if (scale == 0.0) {
        return 1;
    }
    return fabs(left - right) <= tolerance * scale;
}

/* 解析输入并运行特征值分析，返回结果中最多前四阶特征值。 */
static int stage131_spectrum(const char *name, const char *text,
                             double values[S131_MAX_MODES],
                             ccx_int *mode_count, CcxError *error)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    int status;
    ccx_int i;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_contact_case(name, text, &model, &spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(&model, &spec, &result, error);
    }
    if (status == CCX_OK) {
        *mode_count = result.mode_count;
        for (i = 0; i < result.mode_count && i < S131_MAX_MODES; ++i) {
            values[i] = result.eigenvalues[i];
        }
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/* 解析并运行完整特征值分析，保留模型、请求和结果供调用方比较。 */
static int stage131_eigen_setup(const char *name, const char *text,
                                CcxModel *model, CcxAnalysisSpec *spec,
                                CcxEigenResult *result, CcxError *error)
{
    int status;

    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_contact_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_eigen(model, spec, result, error);
}

/* 接触装配计数回调上下文。 */
typedef struct S131Counter {
    int entries;                        /* 非零切线条目数量。 */
    int forces;                         /* 非零内力条目数量。 */
} S131Counter;

/* 统计接触切线条目数量。 */
static void stage131_count_entry(void *context, ccx_int row, ccx_int col,
                                 double value)
{
    S131Counter *counter = (S131Counter *)context;

    (void)row;
    (void)col;
    if (value != 0.0) {
        ++counter->entries;
    }
}

/* 统计接触内力条目数量。 */
static void stage131_count_force(void *context, ccx_int dof, double value)
{
    S131Counter *counter = (S131Counter *)context;

    (void)dof;
    if (value != 0.0) {
        ++counter->forces;
    }
}

/* 在零位移下装配工作区并统计接触切线条目。 */
static int stage131_count_assembly(CcxContactWorkspace *workspace,
                                   S131Counter *counter, CcxError *error)
{
    double *u_global;
    int status;

    u_global = (double *)calloc(
        (size_t)workspace->model->node_count * 6, sizeof(*u_global));
    if (u_global == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触模型变更测试位移失败");
        return error->code;
    }
    memset(counter, 0, sizeof(*counter));
    status = ccx_contact_assemble(workspace, u_global, 1,
                                  stage131_count_force,
                                  stage131_count_entry, counter, error);
    free(u_global);
    return status;
}

/* 校验禁用接触对跳过装配且重新启用恢复贡献，含 TIED 绑定缓存路径。 */
static void stage131_check_disabled_workspace(const char *name,
                                              const char *contact)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    S131Counter counter;
    int status;

    snprintf(text, sizeof(text),
             "%s%s%s%s*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S131_MESH, S131_SURFACES, S131_BOUNDARY, contact);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case(name, text, &model, &spec, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    memset(&workspace, 0, sizeof(workspace));
    status = ccx_contact_workspace_build(&workspace, &model, 0, 1.0,
                                         &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_count_assembly(&workspace, &counter, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(counter.entries > 0, "启用接触对应贡献非零切线");
    status = ccx_contact_workspace_set_pair_disabled(&workspace, 0, 1,
                                                     &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_count_assembly(&workspace, &counter, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(counter.entries == 0 && counter.forces == 0,
             "禁用接触对不应贡献任何接触或绑定切线/力");
    status = ccx_contact_workspace_set_pair_disabled(&workspace, 0, 0,
                                                     &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_count_assembly(&workspace, &counter, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(counter.entries > 0, "重新启用接触对应恢复切线贡献");
    status = ccx_contact_workspace_set_pair_disabled(&workspace, 5, 0,
                                                     &error);
    CT_CHECK(status != CCX_OK, "无效接触对索引应明确报错");
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 计算两个预载结果位移数组的最大绝对差。 */
static double stage131_preload_diff(const CcxStaticResult *left,
                                    const CcxStaticResult *right,
                                    ccx_int dof_count)
{
    double maximum = 0.0;
    ccx_int i;

    if (left->displacements == NULL || right->displacements == NULL) {
        return INFINITY;
    }
    for (i = 0; i < dof_count; ++i) {
        double difference =
            fabs(left->displacements[i] - right->displacements[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 参考状态扰动频率：REMOVE 等于无接触模型，REMOVE 后 ADD 恢复，
 * 普通频率忽略接触但允许模型变更；覆盖 S2S、节点-面与 TIED 路径。
 */
void test_contact_stage131_reference_state(void)
{
    CcxError error;
    double no_contact[S131_MAX_MODES];
    double contact[S131_MAX_MODES];
    double removed[S131_MAX_MODES];
    double restored[S131_MAX_MODES];
    double n2s_removed[S131_MAX_MODES];
    double tied_removed[S131_MAX_MODES];
    double plain_removed[S131_MAX_MODES];
    ccx_int no_count = 0;
    ccx_int contact_count = 0;
    ccx_int removed_count = 0;
    ccx_int restored_count = 0;
    ccx_int n2s_count = 0;
    ccx_int tied_count = 0;
    ccx_int plain_count = 0;
    int status;

    ccx_error_init(&error);
    status = stage131_spectrum(
        "s131_no_contact.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY
        "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
        no_contact, &no_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_spectrum(
        "s131_contact.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
        contact, &contact_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(no_count >= 2 && contact_count >= 2,
               "参考状态模型应输出至少两阶模态");
    CT_CHECK(!stage131_close(contact[0], no_contact[0], 1.0e-4),
             "接触刚度应改变扰动频率特征值");
    status = stage131_spectrum(
        "s131_remove.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP,PERTURBATION\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*FREQUENCY\n2\n*END STEP\n",
        removed, &removed_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(removed_count >= 2, "REMOVE 模型应输出至少两阶模态");
    CT_CHECK(stage131_close(removed[0], no_contact[0], 1.0e-9) &&
                 stage131_close(removed[1], no_contact[1], 1.0e-9),
             "REMOVE 后特征值应与无接触模型一致");
    status = stage131_spectrum(
        "s131_remove_add.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP,PERTURBATION\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD\nSSLAV,SMAST\n"
        "*FREQUENCY\n2\n*END STEP\n",
        restored, &restored_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(restored_count >= 2, "REMOVE+ADD 模型应输出两阶模态");
    CT_CHECK(stage131_close(restored[0], contact[0], 1.0e-9) &&
                 stage131_close(restored[1], contact[1], 1.0e-9),
             "REMOVE 后 ADD 应恢复原始接触频率结果");

    status = stage131_spectrum(
        "s131_n2s_remove.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_N2S_LINEAR
        "*STEP,PERTURBATION\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAVN,SMAST\n"
        "*FREQUENCY\n2\n*END STEP\n",
        n2s_removed, &n2s_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(n2s_count >= 1 &&
                 stage131_close(n2s_removed[0], no_contact[0], 1.0e-9),
             "节点-面接触 REMOVE 后应等于无接触模型");
    status = stage131_spectrum(
        "s131_tied_remove.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_TIED
        "*STEP,PERTURBATION\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*FREQUENCY\n2\n*END STEP\n",
        tied_removed, &tied_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(tied_count >= 1 &&
                 stage131_close(tied_removed[0], no_contact[0], 1.0e-9),
             "TIED 接触对 REMOVE 后应跳过绑定切线");

    status = stage131_spectrum(
        "s131_plain_remove.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP\n*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*FREQUENCY\n2\n*END STEP\n",
        plain_removed, &plain_count, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(plain_count >= 1 &&
                 stage131_close(plain_removed[0], no_contact[0], 1.0e-9),
             "普通频率步应忽略接触刚度且允许模型变更运行");

    stage131_check_disabled_workspace("s131_ws_linear.inp",
                                      S131_S2S_LINEAR);
    stage131_check_disabled_workspace("s131_ws_tied.inp", S131_S2S_TIED);
}

/*
 * 三步预载扰动频率：最终步 REMOVE 只影响第三步切线，预载位移不变，
 * 特征值下降；重复接触对首对禁用验证预载接触状态偏移仍正确消费。
 */
void test_contact_stage131_preload(void)
{
    char on_text[16384];
    char off_text[16384];
    CcxModel model_on;
    CcxModel model_off;
    CcxAnalysisSpec spec_on;
    CcxAnalysisSpec spec_off;
    CcxEigenResult result_on;
    CcxEigenResult result_off;
    CcxError error;
    double max_diff;
    int status;
    ccx_int i;
    const char *duplicate_contact =
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6,3.\n";

    snprintf(on_text, sizeof(on_text),
             "%s%s%s%s%s"
             "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
             S131_MESH, S131_SURFACES, S131_BOUNDARY, S131_S2S_LINEAR,
             S131_STEP12);
    snprintf(off_text, sizeof(off_text),
             "%s%s%s%s%s"
             "*STEP,PERTURBATION\n"
             "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
             "*FREQUENCY\n2\n*END STEP\n",
             S131_MESH, S131_SURFACES, S131_BOUNDARY, S131_S2S_LINEAR,
             S131_STEP12);
    ccx_error_init(&error);
    status = stage131_eigen_setup("s131_three_on.inp", on_text, &model_on,
                                  &spec_on, &result_on, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_eigen_setup("s131_three_off.inp", off_text,
                                  &model_off, &spec_off, &result_off,
                                  &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result_on.has_preload_result == 1 &&
                   result_off.has_preload_result == 1,
               "三步序列应保存预载结果");
    max_diff = stage131_preload_diff(
        &result_on.preload_result, &result_off.preload_result,
        (ccx_int)model_on.node_count * 3);
    CT_CHECK(max_diff < 1.0e-14,
             "第三步模型变更不应改变预载静力位移结果");
    CT_REQUIRE(result_on.mode_count >= 2 && result_off.mode_count >= 2,
               "三步扰动频率应输出至少两阶模态");
    for (i = 0; i < 2; ++i) {
        CT_CHECK(result_off.eigenvalues[i] <
                     result_on.eigenvalues[i] * (1.0 - 1.0e-4),
                 "最终步 REMOVE 后预载扰动特征值应下降");
    }
    ccx_eigen_result_free(&result_on);
    ccx_eigen_result_free(&result_off);
    ccx_analysis_spec_free(&spec_on);
    ccx_analysis_spec_free(&spec_off);
    ccx_model_free(&model_on);
    ccx_model_free(&model_off);

    snprintf(on_text, sizeof(on_text),
             "%s%s%s%s%s"
             "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
             S131_MESH, S131_SURFACES, S131_BOUNDARY, duplicate_contact,
             S131_STEP12);
    snprintf(off_text, sizeof(off_text),
             "%s%s%s%s%s"
             "*STEP,PERTURBATION\n"
             "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
             "*FREQUENCY\n2\n*END STEP\n",
             S131_MESH, S131_SURFACES, S131_BOUNDARY, duplicate_contact,
             S131_STEP12);
    ccx_error_init(&error);
    status = stage131_eigen_setup("s131_dup_on.inp", on_text, &model_on,
                                  &spec_on, &result_on, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    status = stage131_eigen_setup("s131_dup_off.inp", off_text,
                                  &model_off, &spec_off, &result_off,
                                  &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    max_diff = stage131_preload_diff(
        &result_on.preload_result, &result_off.preload_result,
        (ccx_int)model_on.node_count * 3);
    CT_CHECK(max_diff < 1.0e-14,
             "禁用首个接触对后预载状态偏移消费应保持正确");
    CT_REQUIRE(result_on.mode_count >= 1 && result_off.mode_count >= 1,
               "重复接触对模型应输出模态");
    CT_CHECK(result_off.eigenvalues[0] < result_on.eigenvalues[0],
             "重复接触对仅禁用首对后应保留次对切线贡献");
    ccx_eigen_result_free(&result_on);
    ccx_eigen_result_free(&result_off);
    ccx_analysis_spec_free(&spec_on);
    ccx_analysis_spec_free(&spec_off);
    ccx_model_free(&model_on);
    ccx_model_free(&model_off);
}

/* 检查三步序列中静力预载步和跨步定义模型变更的明确拒绝。 */
void test_contact_stage131_errors(void)
{
    expect_parse_error(
        "s131_static_change.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP\n*FREQUENCY\n2\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*END STEP\n", "仅支持频率", "静力预载步模型变更应明确拒绝");
    expect_parse_error(
        "s131_cross_step.inp",
        S131_MESH S131_SURFACES S131_BOUNDARY S131_S2S_LINEAR
        "*STEP\n*FREQUENCY\n2\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        "*END STEP\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
        "下一个分析步", "含模型变更的分析步后继续下一步应明确拒绝");
}
