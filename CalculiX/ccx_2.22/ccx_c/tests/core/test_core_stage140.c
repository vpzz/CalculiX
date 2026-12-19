#include "test_core_common.h"

/*
 * 阶段140：*MPC 几何约束 BEAM/STRAIGHT/PLANE 解析与错误边界测试。
 */
#define S140_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,0.5\n10,0,0,0.25\n11,0.5,0,0.5\n12,0.25,0,0.75\n13,0,0,0\n"       \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S140_STEP "*STEP\n*STATIC\n*END STEP\n"
#define S140_NSET "*NSET,NSET=S\n1,5,9,10\n*NSET,NSET=P\n1,5,2,11,12\n"
#define S140_MPC_ERR(block) S140_MESH block S140_STEP
#define S140_CPS_MESH                                                         \
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                           \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"                             \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
#define S140_PLASTIC_MESH                                                     \
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                           \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"           \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"

/*
 * 构造带 *MPC 的解析错误输入并验证错误信息包含指定片段。
 */
static void s140_expect_error(const char *name, const char *text,
                              const char *needle)
{
    expect_parse_failure(name, text, needle);
}

/*
 * 检查 BEAM/STRAIGHT/PLANE 解析正例、NSET 展开、多行延续、大小写与自动
 * NLGEOM 标志，并确认无 MPC 的普通静力输入仍保持线性路径。
 */
void test_stage140_mpc_parser_positive(void)
{
    static const char *const beam_text =
        S140_MESH "*MPC\nbeam,1,5\n" S140_STEP;
    static const char *const multi_text =
        S140_MESH S140_NSET
        "*MPC\nSTRAIGHT,1,5\n9,10\n*MPC\nPlAnE,P\n"
        "*STEP,NLGEOM,INC=20\n*STATIC,DIRECT\n0.5,1.0\n*END STEP\n";
    static const char *const linear_text =
        S140_MESH "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_int dep;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage140_beam.inp", beam_text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    dep = ccx_model_find_node(&model, 1);
    CHECK(model.mpc_definition_count == 1 && model.equation_count == 1 &&
              model.mpc_definitions[0].kind == CCX_MPC_CONSTRAINT_BEAM &&
              model.mpc_definitions[0].node_count == 2 &&
              model.mpc_definitions[0].jmax == 2 &&
              fabs(model.mpc_definitions[0].reference_length - 1.0) < 1e-12,
          "BEAM 定义应保存双节点、z 主导方向和初始长度 1");
    CHECK(model.equations[0].mpc_kind == CCX_MPC_CONSTRAINT_BEAM &&
              model.equations[0].terms[0].node_index == dep &&
              model.equations[0].terms[0].dof == 3 &&
              model.equations[0].mpc_target_node == dep &&
              fabs(fabs(model.equations[0].terms[0].coefficient) - 2.0) < 1e-12,
          "BEAM 方程应以节点 a 的 z 自由度为首项依赖项");
    CHECK(spec.has_static == 1 && spec.nlgeom == 1 && spec.step_count == 1,
          "未写 NLGEOM 的 BEAM MPC 应自动启用几何非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage140_multi.inp", multi_text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.mpc_definition_count == 2 && model.equation_count == 6 &&
              model.mpc_definitions[0].kind == CCX_MPC_CONSTRAINT_STRAIGHT &&
              model.mpc_definitions[0].node_count == 4 &&
              model.mpc_definitions[1].kind == CCX_MPC_CONSTRAINT_PLANE &&
              model.mpc_definitions[1].node_count == 5 &&
              model.mpc_definitions[1].jmax == 1,
          "STRAIGHT 多行节点与 PLANE NSET 应展开为 4/5 节点并生成 4+2 方程");
    CHECK(model.equations[0].terms[0].node_index ==
                  ccx_model_find_node(&model, 9) &&
              model.equations[0].terms[0].dof == 1 &&
              model.equations[4].mpc_target_node ==
                  ccx_model_find_node(&model, 11) &&
              model.equations[4].terms[0].dof == 2,
          "NSET 应保持定义顺序且 PLANE 依赖 y 法向自由度");
    CHECK(spec.nlgeom == 1 && spec.static_direct == 1 &&
              spec.step_max_increments == 20 &&
              fabs(spec.static_initial_increment - 0.5) < 1e-12,
          "显式 NLGEOM 与 *STATIC,DIRECT 应兼容保留");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage140_linear.inp", linear_text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 0 && model.mpc_definition_count == 0,
          "无 MPC 的普通静力输入不应启用自动 NLGEOM");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *MPC 位置、标签、选项、节点/集合、几何退化及与既有约束/分析类型
 * 冲突等错误边界。
 */
void test_stage140_mpc_parser_errors(void)
{
    static const struct S140ErrorCase {
        const char *name;
        const char *text;
        const char *needle;
    } cases[] = {
        {"s140_in_step.inp",
         S140_MESH "*STEP\n*STATIC\n*MPC\nBEAM,1,5\n*END STEP\n", "之前"},
        {"s140_after_step.inp",
         S140_MESH S140_STEP "*MPC\nBEAM,1,5\n", "分析步结束"},
        {"s140_empty.inp", S140_MESH "*MPC\n" S140_STEP, "数据行"},
        {"s140_no_label.inp", S140_MESH "*MPC\n1,5\n" S140_STEP, "标签"},
        {"s140_unknown_label.inp", S140_MPC_ERR("*MPC\nFOO,1,5\n"), "未知"},
        {"s140_meanrot.inp", S140_MPC_ERR("*MPC\nMEANROT,1,5\n"),
         "节点数量"},
        {"s140_dist.inp", S140_MPC_ERR("*MPC\nDIST,1,5\n"), "7 个节点"},
        {"s140_user.inp", S140_MPC_ERR("*MPC\nUSER,1,5\n"), "尚未支持"},
        {"s140_cyclic.inp", S140_MPC_ERR("*MPC\nCYCLIC,1,5\n"), "尚未支持"},
        {"s140_option.inp", S140_MPC_ERR("*MPC,FOO\nBEAM,1,5\n"), "选项"},
        {"s140_unknown_node.inp", S140_MPC_ERR("*MPC\nBEAM,1,99\n"),
         "不存在的节点"},
        {"s140_unknown_set.inp", S140_MPC_ERR("*MPC\nSTRAIGHT,1,5,NOPE\n"),
         "不存在的节点集合"},
        {"s140_dup_node.inp", S140_MPC_ERR("*MPC\nBEAM,1,1\n"), "重复"},
        {"s140_beam_few.inp", S140_MPC_ERR("*MPC\nBEAM,1\n"), "2 个节点"},
        {"s140_beam_many.inp", S140_MPC_ERR("*MPC\nBEAM,1,5,9\n"),
         "2 个节点"},
        {"s140_beam_zero.inp", S140_MPC_ERR("*MPC\nBEAM,1,13\n"),
         "距离为零"},
        {"s140_straight_few.inp", S140_MPC_ERR("*MPC\nSTRAIGHT,1,5\n"),
         "至少需要 3 个节点"},
        {"s140_straight_same.inp",
         S140_MPC_ERR("*MPC\nSTRAIGHT,1,13,5\n"), "重合"},
        {"s140_straight_pdeg.inp",
         S140_MPC_ERR("*MPC\nSTRAIGHT,1,5,13\n"), "退化"},
        {"s140_plane_few.inp", S140_MPC_ERR("*MPC\nPLANE,1,5,2\n"),
         "至少需要 4 个节点"},
        {"s140_plane_col.inp", S140_MPC_ERR("*MPC\nPLANE,1,9,10,11\n"),
         "共线"},
        {"s140_dep_conflict.inp",
         S140_MPC_ERR("*MPC\nBEAM,1,5\n*MPC\nBEAM,1,9\n"), "冲突"},
        {"s140_boundary_conflict.inp",
         S140_MESH "*BOUNDARY\n1,3,3\n*MPC\nBEAM,1,5\n" S140_STEP,
         "*BOUNDARY"},
        {"s140_equation_conflict.inp",
         S140_MESH "*EQUATION\n2\n1,1,1.,2,1,-1.\n*MPC\nBEAM,1,5\n" S140_STEP,
         "*EQUATION"},
        {"s140_rigid_conflict.inp",
         S140_MESH "*NSET,NSET=RB\n1,2,3,4\n"
         "*RIGID BODY,NSET=RB,REF NODE=9,ROT NODE=10\n"
         "*MPC\nBEAM,5,6\n" S140_STEP, "*RIGID BODY"},
        {"s140_plane_solid.inp",
         S140_CPS_MESH "*MPC\nPLANE,1,2,3,4\n" S140_STEP, "三维实体"},
        {"s140_plastic.inp",
         S140_PLASTIC_MESH "*MPC\nBEAM,1,5\n" S140_STEP, "常值各向同性线弹性"},
        {"s140_dynamic.inp",
         S140_MESH "*MPC\nBEAM,5,6\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "仅支持单分析步静态"},
        {"s140_multistep.inp",
         S140_MESH "*MPC\nBEAM,1,5\n"
         "*STEP\n*STATIC\n*END STEP\n*STEP\n*STATIC\n*END STEP\n",
         "第二分析步"},
        {"s140_amplitude.inp",
         S140_MESH "*AMPLITUDE,NAME=A\n0.,0.,1.,1.\n"
         "*MPC\nBEAM,1,5\n" S140_STEP, "AMPLITUDE"},
        {"s140_perturb.inp",
         S140_MESH "*MPC\nBEAM,1,5\n*STEP,PERTURBATION\n"
         "*FREQUENCY\n1\n*END STEP\n", "PERTURBATION"},
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        s140_expect_error(cases[i].name, cases[i].text, cases[i].needle);
    }
}
