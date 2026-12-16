#include "test_core_common.h"

/*
 * 单个 C3D8 长方体网格与顶面 S1 的基础输入，供分布耦合测试拼接。
 */
static const char *const distributing_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,2,0,0\n3,2,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,2,0,1\n7,2,1,1\n8,0,1,1\n"
    "9,1,0.5,1\n10,1,0.5,0.5\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
    "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
    "*SURFACE,NAME=S1\n1,S2\n";

/*
 * 检查 *DISTRIBUTING 解析、权重与主惯量轴、等效载荷分配和静力求解。
 */
void test_distributing_coupling_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[4096];
    const CcxDistributingCoupling *coupling;
    ccx_int coupling_index;
    ccx_int ref_index;
    ccx_int i;
    int k;
    int d;
    int status;
    double sums[4][3] = {{0.0}};
    double reaction_sum[3] = {0.0, 0.0, 0.0};

    snprintf(text, sizeof(text),
             "%s"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n4,4\n"
             "*STEP\n*STATIC\n"
             "*CLOAD\n9,2,8.\n9,4,10.\n"
             "*END STEP\n",
             distributing_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distributing_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.distributing_coupling_count == 1,
            "应解析出 1 个分布耦合");
    ref_index = ccx_model_find_node(&model, 9);
    coupling_index = ccx_model_find_distributing_coupling_by_ref(
        &model, ref_index);
    REQUIRE(coupling_index == 0, "应按参考节点找到分布耦合");
    coupling = &model.distributing_couplings[coupling_index];
    CHECK(coupling->node_count == 4, "顶面应包含 4 个节点");
    CHECK(coupling->rotational_mask == 1, "应选择转动自由度 4");
    for (k = 0; k < 3; ++k) {
        CHECK(fabs(coupling->center[k] -
                   (k == 0 ? 1.0 : (k == 1 ? 0.5 : 1.0))) < 1.0e-12,
              "加权重心应为 (1,0.5,1)");
    }
    for (i = 0; i < coupling->node_count; ++i) {
        CHECK(fabs(coupling->weights[i] - 0.25) < 1.0e-12,
              "矩形面节点权重应均为 0.25");
    }
    CHECK(fabs(fabs(coupling->axes[0][0]) - 1.0) < 1.0e-12 &&
              fabs(fabs(coupling->axes[1][1]) - 1.0) < 1.0e-12 &&
              fabs(fabs(coupling->axes[2][2]) - 1.0) < 1.0e-12,
          "主惯量轴应与整体坐标轴对齐");
    CHECK(fabs(coupling->axes[0][0] * (coupling->axes[1][1] *
                                       coupling->axes[2][2] -
                                       coupling->axes[1][2] *
                                       coupling->axes[2][1]) +
               coupling->axes[0][1] * (coupling->axes[1][2] *
                                       coupling->axes[2][0] -
                                       coupling->axes[1][0] *
                                       coupling->axes[2][2]) +
               coupling->axes[0][2] * (coupling->axes[1][0] *
                                       coupling->axes[2][1] -
                                       coupling->axes[1][1] *
                                       coupling->axes[2][0]) - 1.0) <
              1.0e-12,
          "局部轴应构成右手正交基");
    CHECK(model.load_count == 24,
          "两个参考节点集中力应各自分配为 4 节点×3 方向载荷");
    for (i = 0; i < model.load_count; ++i) {
        const CcxLoad *load = &model.loads[i];
        ccx_int node_id = model.nodes[load->node_index].id;

        CHECK(load->node_index != ref_index,
              "参考节点不应保留集中载荷");
        if (node_id >= 5 && node_id <= 8) {
            sums[node_id - 5][load->dof - 1] += load->value;
        }
    }
    for (k = 0; k < 4; ++k) {
        double ry = model.nodes[ccx_model_find_node(&model, 5 + k)].xyz[1] -
                    0.5;
        CHECK(fabs(sums[k][0]) < 1.0e-10 &&
                  fabs(sums[k][1] - 2.0) < 1.0e-10 &&
                  fabs(sums[k][2] - 10.0 * ry) < 1.0e-10,
              "平移载荷均分且转动载荷产生 10*y 的 z 向节点力");
    }
    ccx_static_result_init(&result);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(result.free_dof_count == 12,
          "分布耦合参考节点不应进入自由方程");
    for (d = 0; d < 3; ++d) {
        CHECK(result.displacements[ref_index * 3 + (ccx_int)d] == 0.0,
              "参考节点位移应保持为零");
        reaction_sum[d] = 0.0;
    }
    for (i = 0; i < 4; ++i) {
        ccx_int node = ccx_model_find_node(&model, i + 1);
        for (d = 0; d < 3; ++d) {
            reaction_sum[d] += result.reactions[node * 3 + (ccx_int)d];
        }
    }
    CHECK(fabs(reaction_sum[0]) < 1.0e-8 &&
              fabs(fabs(reaction_sum[1]) - 8.0) < 1.0e-8 &&
              fabs(reaction_sum[2]) < 1.0e-8,
          "固定端支反力合力应与等效节点力总力平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 空 *DISTRIBUTING 数据行表示仅平移耦合。 */
    snprintf(text, sizeof(text),
             "%s"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n"
             "*STEP\n*STATIC\n*CLOAD\n9,2,4.\n*END STEP\n",
             distributing_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distributing_translation_only.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.distributing_coupling_count == 1 &&
              model.distributing_couplings[0].rotational_mask == 0 &&
              model.load_count == 12,
          "空 *DISTRIBUTING 应仅保留平移耦合和 4 节点×3 方向载荷");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DISTRIBUTING 输入错误、表面/单元/冲突校验和载荷自由度拒绝。
 */
void test_distributing_coupling_errors(void)
{
    static const char *const node_surface_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,1,1,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "*SURFACE,TYPE=NODE,NAME=S1\n5\n"
        "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
        "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const shell_surface_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0.5,0.5,1\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=MAT\n0.1\n"
        "*SURFACE,NAME=S1\n1,S1\n"
        "*COUPLING,REF NODE=5,SURFACE=S1,CONSTRAINT NAME=C1\n"
        "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n";
    char text[4096];

    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n3,3\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_dof_low.inp", text, "4 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n4,7\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_dof_high.inp", text, "4 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n6,4\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_dof_reverse.inp", text, "逆序");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\nA\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_dof_text.inp", text, "起始自由度");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n4,4\n4,4\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_dof_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING,CYCLIC SYMMETRY\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_cyclic.inp", text, "CYCLIC SYMMETRY");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTING COUPLING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_standalone_keyword.inp", text, "ELSET");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_without_coupling.inp", text, "紧跟");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("coupling_missing_follower.inp", text, "DISTRIBUTING");
    expect_parse_failure("dist_node_surface.inp", node_surface_case, "ELEMENT");
    expect_parse_failure("dist_shell_surface.inp", shell_surface_case,
                         "三维实体");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=5,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_in_surface.inp", text, "表面");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=1,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_connected.inp", text, "不能连接单元");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*BOUNDARY\n9,1\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_boundary.inp", text, "*BOUNDARY");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*TEMPERATURE\n9,1.\n"
             "*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_temperature.inp", text, "*TEMPERATURE");
    snprintf(text, sizeof(text),
             "%s*INITIAL CONDITIONS,TYPE=TEMPERATURE\n9,50.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_initial_temperature.inp", text, "初始温度");
    snprintf(text, sizeof(text),
             "%s*EQUATION\n2\n9,1,1.\n1,1,-1.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_ref_equation.inp", text, "多点约束");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C2\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_duplicate_ref.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n"
             "*COUPLING,REF NODE=10,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_duplicate_name.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1\n"
             "*DISTRIBUTING\n*STEP\n*STATIC\n*CLOAD\n9,4,1.\n*END STEP\n",
             distributing_base);
    expect_parse_failure("dist_unselected_rotation.inp", text, "未被");
}
