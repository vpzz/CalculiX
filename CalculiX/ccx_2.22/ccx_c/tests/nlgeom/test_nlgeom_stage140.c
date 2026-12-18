#include "test_nlgeom_common.h"

/*
 * 阶段140：三维实体 BEAM/STRAIGHT/PLANE 几何 MPC 非线性求解测试。
 */
#define S140_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"                                \
    "13,0,0,3\n14,1,0,3\n15,1,1,3\n16,0,1,3\n"                               \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,5,6,7,8,9,10,11,12\n"                              \
    "3,9,10,11,12,13,14,15,16\n"                                              \
    "*NSET,NSET=BOT\n1,2,3,4\n*NSET,NSET=TOP\n13,14,15,16\n"                 \
    "*NSET,NSET=LINE\n1,13,5,9\n"                                             \
    "*NSET,NSET=NPLANE\n1,5,2,6,9,10,13,14\n"                                \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"

/*
 * 构造含指定 MPC 与可选集中载荷的悬臂实体输入文本。
 */
static int s140_build(char *buffer, size_t size, const char *mpc,
                      const char *step, const char *load)
{
    int n;

    if (load != NULL && load[0] != '\0') {
        n = snprintf(buffer, size,
                     "%s%s%s*BOUNDARY\nBOT,1,3\n*STATIC\n"
                     "*CLOAD\n%s*END STEP\n",
                     S140_MESH, mpc, step, load);
    } else {
        n = snprintf(buffer, size,
                     "%s%s%s*BOUNDARY\nBOT,1,3\n*STATIC\n*END STEP\n",
                     S140_MESH, mpc, step);
    }
    return n > 0 && (size_t)n < size;
}

/*
 * 取节点当前位置 X+u。
 */
static void s140_position(const CcxModel *model, const CcxStaticResult *result,
                          ccx_int id, double xyz[3])
{
    ccx_int node = ccx_model_find_node(model, id);
    int d;

    for (d = 0; d < 3; ++d) {
        xyz[d] = model->nodes[node].xyz[d] + result->displacements[node * 3 + d];
    }
}

/*
 * 计算两节点当前距离。
 */
static double s140_distance(const CcxModel *model,
                            const CcxStaticResult *result,
                            ccx_int id_a, ccx_int id_b)
{
    double a[3];
    double b[3];

    s140_position(model, result, id_a, a);
    s140_position(model, result, id_b, b);
    return sqrt((a[0] - b[0]) * (a[0] - b[0]) +
                (a[1] - b[1]) * (a[1] - b[1]) +
                (a[2] - b[2]) * (a[2] - b[2]));
}

/*
 * 计算两个向量叉乘积的长度。
 */
static double s140_cross_norm(const double a[3], const double b[3])
{
    double c[3];

    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
    return sqrt(c[0] * c[0] + c[1] * c[1] + c[2] * c[2]);
}

/*
 * 求解一个文本算例并检查基本几何非线性完成标志。
 */
static void s140_solve(const char *name, const char *text, CcxModel *model,
                       CcxAnalysisSpec *spec, CcxStaticResult *result)
{
    CcxError error;
    int status;

    status = run_nl_case(name, text, model, spec, result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec->nlgeom == 1 && result->is_nonlinear == 1 &&
                 result->increment_count >= 1 &&
                 result->final_load_factor == 1.0,
             "MPC 算例应走几何非线性静力路径并完成全步加载");
}

/*
 * 检查 BEAM 自动 NLGEOM、显式 NLGEOM 一致、距离保持、零载与反向载荷。
 */
void test_stage140_nlgeom_beam_auto(void)
{
    static const char *const mpc = "*MPC\nBEAM,7,11\n";
    static const char *const load = "TOP,1,2.\n";
    char text[4096];
    char text2[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel model2;
    CcxAnalysisSpec spec2;
    CcxStaticResult result2;
    CcxError error2;
    double x7a[3];
    double x7b[3];
    double maxdiff = 0.0;
    ccx_int n;
    int i;
    int status;

    NL_REQUIRE(s140_build(text, sizeof(text), mpc, "*STEP\n", load),
               "构造 BEAM 自动 NLGEOM 输入失败");
    s140_solve("stage140_beam_auto.inp", text, &model, &spec, &result);
    NL_CHECK(fabs(s140_distance(&model, &result, 7, 11) - 1.0) < 1.0e-8,
             "BEAM 约束应保持节点 7 与 11 初始距离 1");
    s140_position(&model, &result, 7, x7a);
    NL_CHECK(fabs(x7a[0] - 1.0) > 0.03 && model.mpc_definition_count == 1,
             "无显式 NLGEOM 的 BEAM 输入应按大变形求解");

    NL_REQUIRE(s140_build(text2, sizeof(text2), mpc, "*STEP,NLGEOM\n", load),
               "构造 BEAM 显式 NLGEOM 输入失败");
    status = run_nl_case("stage140_beam_explicit.inp", text2, &model2,
                         &spec2, &result2, &error2);
    NL_REQUIRE(status == CCX_OK, error2.message);
    n = model.node_count < model2.node_count ? model.node_count
                                             : model2.node_count;
    for (i = 0; i < (int)(n * 3); ++i) {
        double d = fabs(result.displacements[i] - result2.displacements[i]);
        if (d > maxdiff) {
            maxdiff = d;
        }
    }
    NL_CHECK(maxdiff < 1.0e-10,
             "自动 NLGEOM 与显式 *STEP,NLGEOM 的 BEAM 结果应一致");
    ccx_static_result_free(&result2);
    ccx_analysis_spec_free(&spec2);
    ccx_model_free(&model2);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s140_build(text, sizeof(text), mpc, "*STEP\n", ""),
               "构造 BEAM 零载输入失败");
    s140_solve("stage140_beam_zero.inp", text, &model, &spec, &result);
    {
        double max_zero = 0.0;
        for (i = 0; i < (int)(model.node_count * 3); ++i) {
            if (fabs(result.displacements[i]) > max_zero) {
                max_zero = fabs(result.displacements[i]);
            }
        }
        NL_CHECK(max_zero < 1.0e-12,
                 "零载 BEAM 约束模型位移应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s140_build(text, sizeof(text), mpc, "*STEP\n",
                          "TOP,1,-2.\n"),
               "构造反向载荷 BEAM 输入失败");
    s140_solve("stage140_beam_reverse.inp", text, &model, &spec, &result);
    s140_position(&model, &result, 7, x7b);
    NL_CHECK(fabs(s140_distance(&model, &result, 7, 11) - 1.0) < 1.0e-8 &&
                 x7b[0] - 1.0 < -0.02,
             "反向载荷下 BEAM 距离保持且横向位移反向");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 STRAIGHT 多约束节点 NSET 与 PLANE 多约束节点 NSET 的非线性求解。
 */
void test_stage140_nlgeom_straight_plane(void)
{
    static const char *const straight_mpc = "*MPC\nSTRAIGHT,LINE\n";
    static const char *const plane_mpc = "*MPC\nPLANE,NPLANE\n";
    static const int targets[] = {6, 9, 10, 13, 14};
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    double a[3];
    double b[3];
    double p[3];
    double ap[3];
    double ab[3];
    double v[3];
    double w[3];
    double n[3];
    double rp[3];
    double maxdist = 0.0;
    int i;
    int k;

    NL_REQUIRE(s140_build(text, sizeof(text), straight_mpc, "*STEP\n",
                          "TOP,1,2.\n"),
               "构造 STRAIGHT NSET 输入失败");
    s140_solve("stage140_straight_nset.inp", text, &model, &spec, &result);
    NL_CHECK(model.mpc_definition_count == 1 &&
                 model.mpc_definitions[0].kind == CCX_MPC_CONSTRAINT_STRAIGHT &&
                 model.mpc_definitions[0].node_count == 4 &&
                 model.equation_count == 4,
             "STRAIGHT NSET 应展开为 4 节点与 2 个约束节点的 4 个方程");
    s140_position(&model, &result, 1, a);
    s140_position(&model, &result, 13, b);
    for (i = 0; i < 3; ++i) {
        ab[i] = b[i] - a[i];
    }
    for (k = 5; k <= 9; k += 4) {
        s140_position(&model, &result, (ccx_int)k, p);
        for (i = 0; i < 3; ++i) {
            ap[i] = p[i] - a[i];
        }
        NL_CHECK(s140_cross_norm(ab, ap) < 1.0e-7,
                 "STRAIGHT 约束节点应保持在端点张成的直线上");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(s140_build(text, sizeof(text), plane_mpc, "*STEP,NLGEOM\n",
                          "TOP,1,2.\n"),
               "构造 PLANE NSET 输入失败");
    s140_solve("stage140_plane_nset.inp", text, &model, &spec, &result);
    NL_CHECK(model.mpc_definition_count == 1 &&
                 model.mpc_definitions[0].kind == CCX_MPC_CONSTRAINT_PLANE &&
                 model.mpc_definitions[0].node_count == 8 &&
                 model.equation_count == 5,
             "PLANE NSET 应展开为 8 节点与 5 个约束节点的 5 个方程");
    s140_position(&model, &result, 1, a);
    s140_position(&model, &result, 5, b);
    s140_position(&model, &result, 2, p);
    for (i = 0; i < 3; ++i) {
        v[i] = a[i] - p[i];
        w[i] = b[i] - p[i];
    }
    n[0] = v[1] * w[2] - v[2] * w[1];
    n[1] = v[2] * w[0] - v[0] * w[2];
    n[2] = v[0] * w[1] - v[1] * w[0];
    {
        double norm = sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
        for (i = 0; i < 3; ++i) {
            n[i] /= norm;
        }
    }
    for (k = 0; k < 5; ++k) {
        double dist;
        s140_position(&model, &result, (ccx_int)targets[k], p);
        s140_position(&model, &result, 1, a);
        for (i = 0; i < 3; ++i) {
            rp[i] = p[i] - a[i];
        }
        dist = fabs(rp[0] * n[0] + rp[1] * n[1] + rp[2] * n[2]);
        if (dist > maxdist) {
            maxdist = dist;
        }
    }
    NL_CHECK(maxdist < 1.0e-7,
             "PLANE 约束节点应保持在前三个节点张成的平面上");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
