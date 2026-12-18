#include "test_contact_common.h"

/* 阶段128二维叠块网格与材料：两个 CPS4 单元，界面坐标重合。 */
#define S128_MESH \
    "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n" \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n" \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
#define S128_SURFACES \
    "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
#define S128_ONEDOF_BOUNDARY \
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n" \
    "5,1,2\n7,1,2\n8,1,2\n6,1,1\n"
#define S128_FOURDOF_BOUNDARY \
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n7,1,2\n8,1,2\n"

/*
 * 计算单位正方形 CPS4 单元平面应力刚度矩阵（局部自由度按节点 x,y）。
 * E、nu：弹性常数；thickness：厚度；K：输出 8x8 行主序刚度矩阵。
 */
static void stage128_cps4_stiffness(double E, double nu, double thickness,
                                    double K[8][8])
{
    double factor = E / (1.0 - nu * nu);
    double D[3][3] = {
        {factor, factor * nu, 0.0},
        {factor * nu, factor, 0.0},
        {0.0, 0.0, factor * (1.0 - nu) / 2.0}
    };
    double gauss = 1.0 / sqrt(3.0);
    double points[2] = {-gauss, gauss};
    int gi;
    int gj;
    int i;
    int r;
    int c;

    memset(K, 0, 64 * sizeof(**K));
    for (gi = 0; gi < 2; ++gi) {
        for (gj = 0; gj < 2; ++gj) {
            double xi = points[gi];
            double eta = points[gj];
            double dNdx[4] = {-(1.0 - eta) / 4.0, (1.0 - eta) / 4.0,
                              (1.0 + eta) / 4.0, -(1.0 + eta) / 4.0};
            double dNdy[4] = {-(1.0 - xi) / 4.0, -(1.0 + xi) / 4.0,
                              (1.0 + xi) / 4.0, (1.0 - xi) / 4.0};
            double B[3][8] = {{0.0}};

            for (i = 0; i < 4; ++i) {
                B[0][2 * i] = dNdx[i];
                B[1][2 * i + 1] = dNdy[i];
                B[2][2 * i] = dNdy[i];
                B[2][2 * i + 1] = dNdx[i];
            }
            for (r = 0; r < 8; ++r) {
                for (c = 0; c < 8; ++c) {
                    double value = 0.0;
                    int a;
                    int b;

                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            value += B[a][r] * D[a][b] * B[b][c];
                        }
                    }
                    K[r][c] += thickness * value;
                }
            }
        }
    }
}

/* 接触切线条目收集器：累加指定整体的单个条目。 */
typedef struct S128EntrySum {
    ccx_int row;
    ccx_int col;
    double value;
} S128EntrySum;

/* 收集接触切线条目中指定行列的累加值。 */
static void stage128_entry_sink(void *context, ccx_int row, ccx_int col,
                                double value)
{
    S128EntrySum *sum = (S128EntrySum *)context;

    if (row == sum->row && col == sum->col) {
        sum->value += value;
    }
}

/* 接触装配测试忽略残差内力。 */
static void stage128_force_sink(void *context, ccx_int dof, double value)
{
    (void)context;
    (void)dof;
    (void)value;
}

/* 解析输入并运行特征值分析，返回分析状态。 */
static int stage128_eigen_case(const char *name, const char *text,
                               CcxModel *model, CcxAnalysisSpec *spec,
                               CcxEigenResult *result, CcxError *error)
{
    int status = parse_contact_case(name, text, model, spec, error);

    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_eigen(model, spec, result, error);
}

/* 运行特征值算例并返回首阶频率和特征值，内部释放模型和分析对象。 */
static int stage128_first_frequency(const char *name, const char *text,
                                    double *frequency, double *eigenvalue,
                                    CcxError *error)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = stage128_eigen_case(name, text, &model, &spec, &result, error);
    if (status == CCX_OK && result.mode_count >= 1) {
        *frequency = result.frequencies[0];
        *eigenvalue = result.eigenvalues[0];
    } else if (status == CCX_OK) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "特征值算例无模态输出");
        status = error->code;
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/* 解析面面接触输入并建立参考状态接触工作区。 */
static int stage128_contact_workspace(const char *name, const char *text,
                                      CcxModel *model, CcxAnalysisSpec *spec,
                                      CcxContactWorkspace *workspace,
                                      CcxError *error)
{
    int status = parse_contact_case(name, text, model, spec, error);

    if (status != CCX_OK) {
        return status;
    }
    memset(workspace, 0, sizeof(*workspace));
    return ccx_contact_workspace_build(workspace, model, 0, 1.0, error);
}

/* 在标准双立方体上建立面面接触工作区并收集指定从节点切线条目。 */
static int stage128_workspace_tangent(const char *name, const char *contact,
                                      double slave_z, int stick_state,
                                      ccx_int row, ccx_int col,
                                      double *entry, CcxError *error)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    S128EntrySum sum;
    double *u_global;
    int status;
    int i;

    if (!build_stack_case(text, sizeof(text), CT_ELEMENTS,
                          CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                          "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n")) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "构造接触工作区测试输入失败");
        return error->code;
    }
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = stage128_contact_workspace(name, text, &model, &spec,
                                        &workspace, error);
    if (status != CCX_OK) {
        return status;
    }
    if (stick_state >= 0) {
        for (ccx_int p = 0; p < workspace.pairs[0].patch_count; ++p) {
            CcxContactPatch *patch = &workspace.pairs[0].patches[p];

            patch->committed.active = 1;
            patch->committed.stick = stick_state;
            patch->committed.traction[0] = 2000.0;
            patch->committed.pressure = 1.0e4;
            patch->trial = patch->committed;
        }
    }
    workspace.symmetric_tangent = 1;
    workspace.use_committed_stick_state = (stick_state >= 0) ? 1 : 0;
    u_global = (double *)calloc((size_t)model.node_count * 6, sizeof(double));
    if (u_global == NULL) {
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触工作区位移失败");
        return error->code;
    }
    for (i = 8; i < 12; ++i) {
        u_global[(size_t)i * 6 + 2] = slave_z;
    }
    sum.row = row;
    sum.col = col;
    sum.value = 0.0;
    status = ccx_contact_assemble(&workspace, u_global, 1,
                                  stage128_force_sink, stage128_entry_sink,
                                  &sum, error);
    *entry = sum.value;
    free(u_global);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/*
 * 测试阶段128解析组合：TIED+摩擦频率、NLGEOM 预载频率、三步序列、
 * LINE SEARCH 控制、边界覆盖和错误边界。
 */
void test_contact_stage128_parser(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;
    const char *tied_frequency =
        S128_MESH S128_SURFACES
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.e6\n"
        "*FRICTION\n0.2,1.e5\n"
        "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n";

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    ccx_error_init(&error);
    status = stage128_eigen_case("s128_tied_freq.inp", tied_frequency,
                                 &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(spec.perturbation == 1 && spec.frequency_perturbation == 1 &&
                 spec.step_count == 1 && model.interaction_count == 1 &&
                 model.interactions[0].behavior_tied == 1 &&
                 fabs(model.interactions[0].normal_stiffness - 1.0e6) <
                     1.0e-6 &&
                 model.interactions[0].friction_defined == 1,
             "TIED+摩擦首步扰动频率应解析并保存法向/摩擦参数");
    CT_CHECK(result.mode_count == 1 && isfinite(result.eigenvalues[0]) &&
                 result.eigenvalues[0] > 0.0,
             "TIED 面面接触扰动频率应得到正有限特征值");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n7,1,2\n8,1,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*CONTROLS,PARAMETERS=LINE SEARCH\n,1.,1.,\n"
             "*BOUNDARY\n7,2,2,-0.01\n"
             "8,2,2,-0.01\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
             S128_MESH, S128_SURFACES);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("s128_preload_freq.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        double prescribed = 0.0;
        CT_CHECK(spec.step_count == 2 && spec.has_preload == 1 &&
                     spec.preload_nlgeom == 1 &&
                     spec.frequency_perturbation == 1 &&
                     spec.controls_line_search_defined == 1 &&
                     fabs(spec.controls_line_search[0] - 1.5) < 1.0e-12 &&
                     fabs(spec.controls_line_search[1] - 1.0) < 1.0e-12 &&
                     fabs(spec.controls_line_search[2] - 1.0) < 1.0e-12 &&
                     ccx_model_constraint_value(&model, 6, 2, &prescribed,
                                                NULL) &&
                     fabs(prescribed + 0.01) < 1.0e-12,
                 "NLGEOM 预载频率序列应解析 LINE SEARCH 并覆盖指定位移");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n7,1,2\n8,1,2\n"
             "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*STEP\n*FREQUENCY\n2\n*END STEP\n"
             "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n7,2,2,-0.01\n"
             "8,2,2,-0.01\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
             S128_MESH, S128_SURFACES);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("s128_three_step.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(spec.step_count == 3 && spec.has_initial_frequency == 1 &&
                 spec.initial_frequency_eigen_count == 2 &&
                 spec.has_preload == 1 && spec.preload_nlgeom == 1 &&
                 spec.initial_frequency_constraints != NULL,
             "三步序列应保存第一步频率配置与约束快照");
    {
        int snapshot_ok = 0;
        ccx_int k;
        for (k = 0; k < spec.initial_frequency_constraint_count; ++k) {
            const CcxConstraint *constraint =
                &spec.initial_frequency_constraints[k];
            if (constraint->node_index == 6 &&
                (constraint->dof_mask & 2U) != 0) {
                snapshot_ok = (constraint->prescribed[1] == 0.0);
            }
        }
        CT_CHECK(snapshot_ok, "第一步约束快照应保持覆盖前的零位移");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
             "*STEP\n*FREQUENCY\n1\n*NODE PRINT\nU\n*END STEP\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES);
    expect_parse_error("s128_step1_output.inp", text, "第一步输出请求",
                       "三步序列第一步输出请求应明确拒绝");
    snprintf(text, sizeof(text),
             "%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES);
    expect_parse_error("s128_step2_no_nlgeom.inp", text, "必须启用 NLGEOM",
                       "频率步后的静力预载步必须启用 NLGEOM");
    snprintf(text, sizeof(text),
             "%s*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", S128_MESH);
    expect_parse_error("s128_freq_static_no_contact.inp", text,
                       "只有静力分析步",
                       "无接触/绑定的频率后静力多步序列保持拒绝");
    snprintf(text, sizeof(text),
             "%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
             "*STEP\n*BUCKLE\n1\n*END STEP\n", S128_MESH, S128_SURFACES);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    ccx_error_init(&error);
    status = stage128_eigen_case("s128_buckle_contact.inp", text, &model,
                                 &spec, &result, &error);
    CT_CHECK(status != CCX_OK && strstr(error.message, "接触") != NULL,
             "屈曲分析应明确拒绝接触或绑定模型");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试阶段128数值：单自由度绑定频率解析、接触/TIE 频率增大、预载频率。
 */
void test_contact_stage128_analytic(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double K[8][8];
    double scale = 0.0;
    double expected;
    double f_no_tie;
    double f_tie;
    double f_tied_contact;
    double f_linear_contact;
    double f_preload;
    double first_eigen = 0.0;
    int status;
    int i;

    snprintf(text, sizeof(text),
             "%s%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_ONEDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_onedof_tie.inp", text, &f_tie,
                                      &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    stage128_cps4_stiffness(1000.0, 0.3, 1.0, K);
    for (i = 0; i < 8; ++i) {
        if (K[i][i] > scale) {
            scale = K[i][i];
        }
    }
    expected = (K[3][3] + 1.0e4 * scale) / (1.0 / 9.0);
    CT_CHECK(fabs(first_eigen - expected) / expected < 1.0e-8,
             "单自由度绑定特征值应等于单元+绑定罚刚度除以一致质量");

    snprintf(text, sizeof(text),
             "%s%s%s*STEP,PERTURBATION\n*FREQUENCY\n2\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_FOURDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_no_tie.inp", text, &f_no_tie,
                                      &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);

    snprintf(text, sizeof(text),
             "%s%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_FOURDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_tie.inp", text, &f_tie,
                                      &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(f_tie > f_no_tie * 1.01, "TIE 绑定应提高界面自由叠块基频");

    snprintf(text, sizeof(text),
             "%s%s%s"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
             "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
             "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.e6\n"
             "*FRICTION\n0.2,1.e5\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_FOURDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_tied_contact.inp", text,
                                      &f_tied_contact, &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(f_tied_contact > f_no_tie * 1.001,
             "TIED 面面接触有限罚刚度应提高叠块基频");

    snprintf(text, sizeof(text),
             "%s%s%s"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
             "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
             "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6,3.\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_FOURDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_linear_contact.inp", text,
                                      &f_linear_contact, &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(f_linear_contact > f_no_tie * 1.001,
             "参考状态闭合 LINEAR 面面接触应提高叠块基频");

    snprintf(text, sizeof(text),
             "%s%s%s*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
             "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n7,2,2,-0.01\n"
             "8,2,2,-0.01\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
             S128_MESH, S128_SURFACES, S128_FOURDOF_BOUNDARY);
    ccx_error_init(&error);
    status = stage128_first_frequency("s128_preload_tie.inp", text,
                                      &f_preload, &first_eigen, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(isfinite(f_preload) && f_preload > 0.0 &&
                 fabs(f_preload - f_tie) / f_tie > 1.0e-8,
             "NLGEOM 预载后 TIE 扰动频率应为正有限并反映预载切线变化");
    (void)model;
    (void)spec;
    (void)result;
}

/*
 * 测试阶段128接触工作区切线：TIED 双侧刚度、LINEAR 分离无刚度以及
 * 面面摩擦粘着/滑动切线分支差异。
 */
void test_contact_stage128_workspace(void)
{
    CcxError error;
    double entry = 0.0;
    double stick_value = 0.0;
    double slip_value = 0.0;
    int status;
    int i;
    const char *tied_contact =
        "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SSLAV\n2,S1\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.e6\n"
        "*FRICTION\n0.2,1.e5\n";
    const char *linear_contact =
        "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SSLAV\n2,S1\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6,3.\n"
        "*FRICTION\n0.2,1.e5\n";

    ccx_error_init(&error);
    status = stage128_workspace_tangent(
        "s128_ws_tied.inp", tied_contact, 0.01, -1, (ccx_int)8 * 6 + 2,
        (ccx_int)8 * 6 + 2, &entry, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(entry > 0.0,
             "TIED 面面接触在正间隙下仍应提供双侧法向/切向刚度");
    ccx_error_init(&error);
    status = stage128_workspace_tangent(
        "s128_ws_linear.inp", linear_contact, 0.01, -1, (ccx_int)8 * 6 + 2,
        (ccx_int)8 * 6 + 2, &entry, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(entry == 0.0,
             "分离的 LINEAR 面面接触应不提供切线刚度");

    for (i = 0; i < 2; ++i) {
        ccx_error_init(&error);
        status = stage128_workspace_tangent(
            "s128_ws_friction.inp", linear_contact, -0.01, (i == 0) ? 1 : 0,
            (ccx_int)8 * 6, (ccx_int)8 * 6, &entry, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        if (i == 0) {
            stick_value = entry;
        } else {
            slip_value = entry;
        }
    }
    CT_CHECK(stick_value > 0.0 &&
                 fabs(slip_value - stick_value) > 1.0e-6 * stick_value,
             "粘着与滑动接触切向切线应不同");
}
