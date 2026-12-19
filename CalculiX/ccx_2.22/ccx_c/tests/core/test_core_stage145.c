#include "test_core_common.h"

/*
 * 阶段145：两步几何非线性静力延续与 *MPC,DIST 单边距离约束解析测试。
 */
#define S145_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,1.1,0,0\n"                        \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=LEFT\n1,4,5,8\n"                                              \
    "*NSET,NSET=N1\n2\n"                                                      \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S145_DIST_MPC "*MPC\nDIST,2,2,2,1,1,1,9\n"
#define S145_STEP1_NL " *STEP,NLGEOM\n"
#define S145_STEP1                                                            \
    S145_MESH "*BOUNDARY\nLEFT,1,3\n"                                         \
    "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"                                   \
    "*CLOAD\n2,1,5.\n*END STEP\n"

/*
 * 检查两步 NLGEOM 解析正例：第二 *STEP 继承 NLGEOM、步快照独立、载荷
 * 覆盖与输出请求分离。
 */
void test_stage145_two_step_nlgeom_parser_positive(void)
{
    static const char *const text =
        S145_MESH "*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n.5,1.\n"
        "*CLOAD\n2,1,10.\n2,1,5.\n"
        "*NODE PRINT,NSET=N1\nU\n*NODE FILE\nU\n*END STEP\n"
        "*STEP\n*STATIC,DIRECT\n.25,1.\n"
        "*CLOAD\n2,1,0.\n*NODE PRINT,NSET=N1\nRF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage145_two_step_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.static_two_step_nlgeom == 1 &&
              spec.static_two_step == 0 && spec.preload_from_static == 1 &&
              spec.has_preload == 1 && spec.nlgeom == 1 &&
              spec.preload_nlgeom == 1,
          "两步 NLGEOM 应设置两步几何非线性与预载快照标记");
    CHECK(fabs(spec.preload_static_initial_increment - 0.5) < 1e-12 &&
              spec.preload_static_direct == 1 &&
              fabs(spec.static_initial_increment - 0.25) < 1e-12 &&
              spec.static_direct == 1,
          "两步 *STATIC 的初始增量与 DIRECT 应分别保存");
    CHECK(spec.preload_load_count == 1 &&
              fabs(spec.preload_loads[0].value - 5.0) < 1e-12 &&
              model.load_count == 1 &&
              fabs(model.loads[0].value) < 1e-12,
          "同节点/自由度重复 *CLOAD 应后定义覆盖前值且第二分析步定义覆盖"
          "前一步载荷");
    CHECK(spec.preload_constraint_count == 4 &&
              model.constraint_count == 4,
          "第一分析步约束快照应保留且第二分析步持续约束一致");
    CHECK(spec.preload_print.node_print_u == 1 &&
              spec.preload_print.node_file_u == 1 &&
              spec.node_print_u == 0 && spec.node_print_rf == 1 &&
              spec.node_file_u == 0,
          "两步输出请求应各自独立保存到快照与当前分析请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *MPC,DIST 正例解析及自动开启几何非线性。
 */
void test_stage145_dist_parser_positive(void)
{
    static const char *const text =
        S145_MESH S145_DIST_MPC "*STEP\n*STATIC\n*END STEP\n";
    static const char *const two_step =
        S145_MESH S145_DIST_MPC "*STEP,NLGEOM\n*STATIC\n*END STEP\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,0.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage145_dist_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.mpc_definition_count == 1 &&
              model.mpc_definitions[0].kind == CCX_MPC_CONSTRAINT_DIST &&
              model.mpc_definitions[0].node_count == 3 &&
              model.mpc_definitions[0].node_indices[0] == 1 &&
              model.mpc_definitions[0].node_indices[1] == 0 &&
              model.mpc_definitions[0].node_indices[2] == 8 &&
              model.mpc_definitions[0].axis_node_index == 8 &&
              fabs(model.mpc_definitions[0].reference_length - 1.1) < 1e-12 &&
              model.mpc_definitions[0].jmax == 0,
          "DIST 定义应保存 A/B/虚拟节点 C、距离上限与主导依赖方向");
    CHECK(model.equation_count == 1 &&
              model.equations[0].mpc_kind == CCX_MPC_CONSTRAINT_DIST &&
              model.equations[0].terms[0].node_index == 1 &&
              model.equations[0].terms[0].dof == 1 &&
              model.equations[0].term_count == 6,
          "DIST 应生成以节点 A 主导方向为依赖项的线性化方程");
    CHECK(spec.nlgeom == 1 && spec.step_count == 1,
          "DIST 未显式 *STEP,NLGEOM 时应自动开启几何非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage145_dist_two_step.inp", two_step, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_two_step_nlgeom == 1 && spec.nlgeom == 1 &&
              spec.preload_nlgeom == 1 && spec.preload_load_count == 0 &&
              model.load_count == 1,
          "含 DIST 的两步 NLGEOM 应保留继承非线性状态与独立载荷");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 DIST 解析错误：节点模式、虚拟节点、零距离上限、未知节点、重复
 * 定义及与其他 *MPC 混合。
 */
void test_stage145_dist_parser_errors(void)
{
    expect_parse_failure("stage145_dist_pattern.inp",
                         S145_MESH "*MPC\nDIST,2,2,2,1,1,3,9\n"
                         "*STEP\n*STATIC\n*END STEP\n",
                         "节点重复模式非法");
    expect_parse_failure("stage145_dist_count.inp",
                         S145_MESH "*MPC\nDIST,2,2,2,1,1,1\n"
                         "*STEP\n*STATIC\n*END STEP\n", "需要 7 个节点");
    expect_parse_failure("stage145_dist_zero_d.inp",
                         "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
                         "3,1,1,0\n4,0,1,0\n5,0,0,1\n6,1,0,1\n7,1,1,1\n"
                         "8,0,1,1\n9,0,0,0\n"
                         "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
                         "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                         "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                         "*MPC\nDIST,2,2,2,1,1,1,9\n"
                         "*STEP\n*STATIC\n*END STEP\n", "非零距离上限");
    expect_parse_failure("stage145_dist_unknown_node.inp",
                         S145_MESH "*MPC\nDIST,2,2,2,1,1,1,99\n"
                         "*STEP\n*STATIC\n*END STEP\n", "不存在的节点");
    expect_parse_failure("stage145_dist_duplicate.inp",
                         S145_MESH S145_DIST_MPC S145_DIST_MPC
                         "*STEP\n*STATIC\n*END STEP\n",
                         "仅支持单一定义");
    expect_parse_failure("stage145_dist_mix_beam.inp",
                         S145_MESH S145_DIST_MPC "*MPC\nBEAM,2,1\n"
                         "*STEP\n*STATIC\n*END STEP\n",
                         "不支持与其他");
    expect_parse_failure("stage145_dist_mix_meanrot.inp",
                         S145_MESH "*MPC\nMEANROT,2,2,2,1,1,1,3,3,3,9\n"
                         S145_DIST_MPC "*STEP\n*STATIC\n*END STEP\n",
                         "仅支持单一定义");
    expect_parse_failure(
        "stage145_dist_2d_reject.inp",
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,1.1,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*MPC\nDIST,2,2,2,1,1,1,5\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "三维实体");
}

/*
 * 检查两步 NLGEOM 解析错误：第三步、第二 NLGEOM 接在线性步后、材料非线性、
 * 振幅、温度、分布载荷、非三维实体与混合 MPC。
 */
void test_stage145_two_step_nlgeom_parser_errors(void)
{
    expect_parse_failure("stage145_three_step.inp",
                         S145_STEP1 "*STEP\n*STATIC\n*END STEP\n"
                         "*STEP\n*STATIC\n*END STEP\n"
                         "*STEP\n*STATIC\n*END STEP\n"
                         "*STEP\n*STATIC\n*END STEP\n"
                         "*STEP\n*STATIC\n*END STEP\n",
                         "最多支持五个分析步");
    expect_parse_failure("stage145_linear_then_nl.inp",
                         S145_MESH "*BOUNDARY\nLEFT,1,3\n"
                         "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n"
                         "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                         "第二分析步暂不支持几何非线性");
    expect_parse_failure(
        "stage145_two_step_temp.inp",
        S145_STEP1 "*STEP\n*STATIC\n*TEMPERATURE\n2,20.\n*END STEP\n",
        "两步几何非线性静力不支持温度载荷");
    expect_parse_failure(
        "stage145_two_step_dload.inp",
        S145_STEP1 "*STEP\n*STATIC\n*DLOAD\n1,GRAV,1.,0,0,-1.\n*END STEP\n",
        "仅支持三维实体面压力");
    expect_parse_failure(
        "stage145_two_step_amp.inp",
        S145_MESH "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "*AMPLITUDE");
    expect_parse_failure(
        "stage145_two_step_plastic.inp",
        S145_MESH "*MATERIAL,NAME=PL\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n10.,0.\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "材料非线性");
    expect_parse_failure(
        "stage145_two_step_shell.inp",
        S145_MESH "*ELEMENT,TYPE=S4,ELSET=ESH\n2,1,2,3,4\n"
        "*SHELL SECTION,ELSET=ESH,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "只支持三维线弹性实体单元");
    expect_parse_failure(
        "stage145_two_step_beam_mpc.inp",
        S145_MESH "*MPC\nBEAM,2,1\n*BOUNDARY\nLEFT,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "不支持 BEAM/STRAIGHT/PLANE/MEANROT");
}
