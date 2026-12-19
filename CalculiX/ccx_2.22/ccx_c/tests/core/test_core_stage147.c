#include "test_core_common.h"

/*
 * 阶段147：三步几何非线性静力延续、元素应力-free 重新激活与
 * ADD/ADD=STRAINFREE/ADD=WITH STRAIN 解析及错误测试。
 */
#define S147_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"                               \
    "*ELSET,ELSET=E1\n1\n*ELSET,ELSET=E2\n2\n"                                \
    "*NSET,NSET=LEFT\n1,4,5,8\n"                                              \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S147_STEP1(load, extra)                                               \
    "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*CLOAD\n9,1," load "\n" extra
#define S147_STEP(load, extra)                                                \
    "*STEP\n*STATIC,DIRECT\n1.,1.\n*CLOAD\n9,1," load "\n" extra

/*
 * 检查三步 NLGEOM 正例：第二/第三 *STEP 继承几何非线性，三步元素模型
 * 变更（REMOVE、ADD=STRAINFREE、ADD=WITH STRAIN）快照分离，载荷与输出
 * 请求快照独立，三步活动状态推演正确。
 */
void test_stage147_three_step_parser_positive(void)
{
    static const char *const text =
        S147_MESH
        S147_STEP1("1.", "*EL PRINT,ELSET=E1\nS\n"
                          "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1,2\n"
                          "*END STEP\n")
        S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD=STRAINFREE\n1\n"
                         "*END STEP\n")
        S147_STEP("3.", "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n"
                         "*END STEP\n");
    static const char *const plain_add =
        S147_MESH
        S147_STEP1("1.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
                          "*END STEP\n")
        S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD\n1\n*END STEP\n")
        S147_STEP("3.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
                         "*END STEP\n");
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    unsigned char *states = NULL;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage147_three_step_positive.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_three_step_nlgeom == 1 &&
              spec.static_two_step_nlgeom == 0 && spec.step_count == 3 &&
              spec.nlgeom == 1 && spec.preload_nlgeom == 1 &&
              spec.preload_from_static == 1 && spec.has_preload == 1,
          "三步 NLGEOM 应继承几何非线性并设置三步序列标记");
    CHECK(spec.preload_element_change_count == 2 &&
              spec.preload_element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_REMOVE &&
              spec.second_element_change_count == 1 &&
              spec.second_element_changes[0].element_index == 0 &&
              spec.second_element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_ADD &&
              spec.element_change_count == 1 &&
              spec.element_changes[0].element_index == 1 &&
              spec.element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN,
          "三步元素模型变更应分别保存 REMOVE/STRAINFREE/WITH STRAIN 记录");
    CHECK(spec.preload_load_count == 1 &&
              fabs(spec.preload_loads[0].value - 1.0) < 1e-12 &&
              spec.second_load_count == 1 &&
              fabs(spec.second_loads[0].value - 2.0) < 1e-12 &&
              model.load_count == 1 &&
              fabs(model.loads[0].value - 3.0) < 1e-12,
          "三步集中力快照应分别保存各步载荷且当前模型为第三步载荷");
    CHECK(spec.preload_print.el_print_s == 1 &&
              strcmp(spec.preload_print.el_print_elset, "E1") == 0 &&
              spec.second_print.el_print_s == 0 &&
              spec.el_print_s == 0,
          "第一步 *EL PRINT 应进入预载快照且第二/第三打印请求独立");
    status = ccx_analysis_element_change_states_three(
        &model, spec.preload_element_changes,
        spec.preload_element_change_count, spec.second_element_changes,
        spec.second_element_change_count, spec.element_changes,
        spec.element_change_count, &states, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(states != NULL && states[0] == 0 && states[1] == 0 &&
              states[2] == 1 && states[3] == 0 && states[4] == 1 &&
              states[5] == 1,
          "三步活动状态应依次推演为双移除、仅单元 1 活动、双活动");
    free(states);
    states = NULL;
    ccx_analysis_spec_free(&spec);
    CHECK(spec.second_loads == NULL && spec.second_element_changes == NULL &&
              spec.second_equations == NULL && spec.second_constraints == NULL,
          "释放三步分析请求应清理第二分析步快照数组");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage147_plain_add.inp", plain_add, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_three_step_nlgeom == 1 &&
              spec.second_element_change_count == 1 &&
              spec.second_element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_ADD,
          "无取值 ADD 应按应力-free 激活解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查三步 NLGEOM 元素模型变更错误：第四步、混合分析、动作冲突、
 * MECHSTRAINTORESIDUAL 未支持、跨步状态冲突、活动单元重复激活与
 * C3D8I 拒绝。
 */
void test_stage147_three_step_parser_errors(void)
{
    static const char *const base =
        S147_MESH
        S147_STEP1("1.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n")
        S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD=STRAINFREE\n1\n"
                         "*END STEP\n");
    static const char *const c3d8i_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    char text[4096];

    snprintf(text, sizeof(text), "%s%s", base,
             S147_STEP("3.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
                            "*END STEP\n"
                            "*STEP\n*STATIC\n*END STEP\n"
                            "*STEP\n*STATIC\n*END STEP\n"
                            "*STEP\n*STATIC\n*END STEP\n"));
    expect_parse_failure("stage147_fourth_step.inp", text,
                         "最多支持五个分析步");
    snprintf(text, sizeof(text), "%s%s%s", S147_MESH,
             S147_STEP1("1.", "*END STEP\n"),
             S147_STEP("2.", "*END STEP\n"
                              "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n"));
    expect_parse_failure("stage147_mixed.inp", text, "第三");
    snprintf(text, sizeof(text), "%s%s%s", S147_MESH,
             S147_STEP1("1.", "*END STEP\n"),
             S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD,REMOVE\n1\n"
                              "*END STEP\n"));
    expect_parse_failure("stage147_add_remove.inp", text, "同时");
    snprintf(text, sizeof(text), "%s%s%s", S147_MESH,
             S147_STEP1("1.", "*END STEP\n"),
             S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,"
                              "MECHSTRAINTORESIDUAL,REMOVE\n1\n"
                              "*END STEP\n"));
    expect_parse_failure("stage147_mech.inp", text,
                         "MECHSTRAINTORESIDUAL");
    snprintf(text, sizeof(text), "%s%s%s", S147_MESH,
             S147_STEP1("1.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
                              "*END STEP\n"),
             S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
                              "*END STEP\n"));
    expect_parse_failure("stage147_remove_removed.inp", text,
                         "已处于移除");
    snprintf(text, sizeof(text), "%s%s%s", S147_MESH,
             S147_STEP1("1.", "*END STEP\n"),
             S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD\n1\n"
                              "*END STEP\n"));
    expect_parse_failure("stage147_add_active.inp", text, "已处于活动");
    snprintf(text, sizeof(text), "%s%s%s", c3d8i_mesh,
             S147_STEP1("1.", "*END STEP\n"),
             S147_STEP("2.", "*MODEL CHANGE,TYPE=ELEMENT,ADD\n1\n"
                              "*END STEP\n"));
    expect_parse_failure("stage147_c3d8i.inp", text, "三维线弹性实体单元");
}
