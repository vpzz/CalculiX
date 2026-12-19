#include "test_nlgeom_common.h"

/*
 * 阶段145：两步几何非线性静力延续与 *MPC,DIST 单边距离约束求解测试。
 */
#define S145_CUBE_MESH                                                        \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=N1\n2\n"                            \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S145_DIST_MESH                                                        \
    S145_CUBE_MESH "*NODE\n9,1.05,0,0\n"
#define S145_BC "*BOUNDARY\nLEFT,1,3\n"

/*
 * 解析并求解一个两步几何非线性静力输入文本。
 */
static int s145_run_two_step(const char *name, const char *text,
                             CcxModel *model, CcxAnalysisSpec *spec,
                             CcxStaticResult *first, CcxStaticResult *second,
                             CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(first);
    ccx_static_result_init(second);
    status = parse_nl_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_geometric_static_two_step(model, spec, first, second,
                                                 error);
}

/*
 * 取节点位移分量。
 */
static double s145_u(const CcxStaticResult *result, ccx_int node, int dir)
{
    return result->displacements[(size_t)node * 3 + (size_t)dir];
}

/*
 * 计算两节点当前距离。
 */
static double s145_distance(const CcxModel *model,
                            const CcxStaticResult *result,
                            ccx_int id_a, ccx_int id_b)
{
    ccx_int a = ccx_model_find_node(model, id_a);
    ccx_int b = ccx_model_find_node(model, id_b);
    double sum = 0.0;
    int d;

    for (d = 0; d < 3; ++d) {
        double dx = model->nodes[a].xyz[d] + s145_u(result, a, d) -
                    model->nodes[b].xyz[d] - s145_u(result, b, d);
        sum += dx * dx;
    }
    return sqrt(sum);
}

/*
 * 计算两个结果位移数组的最大绝对差。
 */
static double s145_max_diff(const CcxModel *model,
                            const CcxStaticResult *left,
                            const CcxStaticResult *right)
{
    size_t i;
    double maximum = 0.0;

    for (i = 0; i < (size_t)model->node_count * 3; ++i) {
        double diff = fabs(left->displacements[i] - right->displacements[i]);
        if (diff > maximum) {
            maximum = diff;
        }
    }
    return maximum;
}

/*
 * 检查两步 NLGEOM 延续：第二分析步从第一步位移继续，卸载返回初始状态，
 * 步内时间/快照/输出标题与独立单步结果一致。
 */
void test_stage145_two_step_solid_continuation(void)
{
    static const char *const two_step =
        S145_CUBE_MESH S145_BC
        "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,10.\n*NODE PRINT,NSET=N1\nU\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,0.\n*NODE PRINT,NSET=N1\nU\n*END STEP\n";
    static const char *const single =
        S145_CUBE_MESH S145_BC
        "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,10.\n*NODE PRINT,NSET=N1\nU\n*END STEP\n";
    CcxModel model;
    CcxModel ref_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec ref_spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult ref;
    CcxError error;
    CcxError ref_error;
    char base[1024];
    char dat_path[1100];
    int status;
    ccx_int node2;
    double step1_x;
    double step2_first_x;
    double step2_final_x;

    status = s145_run_two_step("stage145_cont.inp", two_step, &model, &spec,
                               &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_two_step_nlgeom == 1 &&
                 spec.preload_nlgeom == 1 && spec.nlgeom == 1,
             "两步 NLGEOM 应保存非线性标记并完成两步求解");
    NL_CHECK(first.nl_snapshot_count == 2 &&
                 second.nl_snapshot_count == 2 &&
                 fabs(first.nl_snapshot_times[0] - 0.5) < 1e-12 &&
                 fabs(first.nl_snapshot_times[1] - 1.0) < 1e-12 &&
                 fabs(second.nl_snapshot_times[0] - 0.5) < 1e-12 &&
                 fabs(second.nl_snapshot_times[1] - 1.0) < 1e-12,
             "两步各应有 2 个固定增量快照及正确步内时间");
    node2 = ccx_model_find_node(&model, 2);
    step1_x = s145_u(&first, node2, 0);
    step2_first_x = s145_u(&second.nl_snapshots[0], node2, 0);
    step2_final_x = s145_u(&second, node2, 0);
    NL_CHECK(step1_x > 1.0e-2 &&
                 second.nl_snapshots[0].displacements != NULL &&
                 step2_first_x > 0.0 && step2_first_x < step1_x &&
                 fabs(step2_final_x) < 1.0e-7 &&
                 fabs(second.max_free_residual) < 1.0e-6,
             "第二分析步应从第一步位移连续卸载并收敛回初始状态");
    NL_CHECK(first.nl_snapshots[0].displacements != NULL &&
                 fabs(s145_u(&first.nl_snapshots[0], node2, 0)) <
                     fabs(step1_x),
             "第一分析步快照位移应随载荷 ramp 单调增长");

    status = run_nl_case("stage145_ref.inp", single, &ref_model, &ref_spec,
                         &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    NL_CHECK(s145_max_diff(&model, &first, &ref) < 1.0e-6,
             "两步第一分析步末位移应与独立单步 NLGEOM 结果一致");

    snprintf(base, sizeof(base), "%s/stage145_cont", g_nl_workdir);
    status = ccx_output_write_geometric_two_step_results(
        &model, &spec, &first, &second, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    NL_CHECK(file_contains(dat_path, "S T E P       1") &&
                 file_contains(dat_path, "S T E P       2") &&
                 file_contains(dat_path, "time  1.5000000E+00") &&
                 file_contains(dat_path, "time  2.0000000E+00"),
             "两步输出应含各自 STEP 标题、累计时间与每增量块");
    ccx_static_result_free(&ref);
    ccx_analysis_spec_free(&ref_spec);
    ccx_model_free(&ref_model);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查第二分析步载荷改变时从第一步位移状态继续，并与独立单步最终平衡比较。
 */
void test_stage145_two_step_load_change(void)
{
    static const char *const two_step =
        S145_CUBE_MESH S145_BC
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,10.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,20.\n*END STEP\n";
    static const char *const single =
        S145_CUBE_MESH S145_BC
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,20.\n*END STEP\n";
    CcxModel model;
    CcxModel ref_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec ref_spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxStaticResult ref;
    CcxError error;
    CcxError ref_error;
    int status;

    status = s145_run_two_step("stage145_load.inp", two_step, &model, &spec,
                               &first, &second, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = run_nl_case("stage145_load_ref.inp", single, &ref_model,
                         &ref_spec, &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    NL_CHECK(s145_max_diff(&model, &second, &ref) < 1.0e-6,
             "第二分析步目标载荷 20 的最终平衡应与单步 NLGEOM 一致");
    NL_CHECK(fabs(s145_u(&second, ccx_model_find_node(&model, 2), 0)) >
                 fabs(s145_u(&first, ccx_model_find_node(&model, 2), 0)),
             "第二分析步载荷增加应使位移从第一步末值继续增大");
    NL_CHECK(second.increment_count == 1 && second.nl_snapshot_count == 1 &&
                 second.history_count == 1,
             "固定增量 DIRECT 单增量第二分析步应记录一条快照与历史");
    ccx_static_result_free(&ref);
    ccx_analysis_spec_free(&ref_spec);
    ccx_model_free(&ref_model);
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 DIST 单边距离约束：L<d 自由无约束、L>d 激活保持 L=d、两步卸载
 * 释放恢复，以及不可达距离约束报错。
 */
void test_stage145_dist_unilateral_constraint(void)
{
    static const char *const active_text =
        S145_DIST_MESH S145_BC
        "*MPC\nDIST,2,2,2,1,1,1,9\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,20.\n*NODE PRINT,NSET=N1\nU\n*END STEP\n";
    static const char *const free_text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2.0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=N1\n2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        S145_BC "*MPC\nDIST,2,2,2,1,1,1,9\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,10.\n*END STEP\n";
    static const char *const no_mpc_text =
        S145_CUBE_MESH "*NODE\n9,2.0,0,0\n" S145_BC
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,10.\n*END STEP\n";
    static const char *const release_text =
        S145_DIST_MESH S145_BC
        "*MPC\nDIST,2,2,2,1,1,1,9\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,20.\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n.1,1.\n"
        "*CLOAD\n2,1,0.\n*END STEP\n";
    static const char *const unreachable_text =
        S145_CUBE_MESH "*NODE\n9,0.5,0,0\n" S145_BC
        "*MPC\nDIST,3,3,3,1,1,1,9\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxModel ref_model;
    CcxAnalysisSpec ref_spec;
    CcxStaticResult ref;
    CcxError ref_error;
    CcxModel rel_model;
    CcxAnalysisSpec rel_spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError rel_error;
    int status;

    status = run_nl_case("stage145_dist_active.inp", active_text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(s145_distance(&model, &result, 2, 1) - 1.05) < 1.0e-8,
             "DIST 激活后两节点距离应保持上限 d=1.05");
    NL_CHECK(fabs(s145_u(&result, ccx_model_find_node(&model, 2), 0) -
                  0.0496) < 0.01 &&
                 fabs(result.max_free_residual) < 1.0e-6,
             "DIST 激活求解应收敛且位移被距离上限限制");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("stage145_dist_free.inp", free_text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = run_nl_case("stage145_dist_ref.inp", no_mpc_text, &ref_model,
                         &ref_spec, &ref, &ref_error);
    NL_REQUIRE(status == CCX_OK, ref_error.message);
    NL_CHECK(s145_distance(&model, &result, 2, 1) < 2.0 &&
                 s145_max_diff(&model, &result, &ref) < 1.0e-9,
             "L<d 时 DIST 应不施加约束且位移与无 MPC 模型一致");
    ccx_static_result_free(&ref);
    ccx_analysis_spec_free(&ref_spec);
    ccx_model_free(&ref_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s145_run_two_step("stage145_dist_release.inp", release_text,
                               &rel_model, &rel_spec, &first, &second,
                               &rel_error);
    NL_REQUIRE(status == CCX_OK, rel_error.message);
    NL_CHECK(fabs(s145_distance(&rel_model, &first, 2, 1) - 1.05) < 1.0e-8 &&
                 first.nl_snapshot_count == 2,
             "两步 DIST 第一分析步应激活并保持距离上限");
    NL_CHECK(second.nl_snapshot_count == 10 &&
                 fabs(s145_distance(&rel_model, &second, 2, 1) - 1.0) <
                     1.0e-6 &&
                 fabs(s145_u(&second, ccx_model_find_node(&rel_model, 2),
                             0)) < 1.0e-7,
             "第二分析步卸载后 DIST 应释放并回到无约束初始位移");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&rel_spec);
    ccx_model_free(&rel_model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_nl_case("stage145_dist_unreach.inp", unreachable_text,
                           &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "不可满足") != NULL,
             "横向距离超过上限时 DIST 约束应明确报告不可满足");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
