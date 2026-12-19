#include "test_core_common.h"

/*
 * 阶段146：两步几何非线性静力 *MODEL CHANGE,TYPE=ELEMENT 元素移除与
 * ADD=WITH STRAIN 重新激活解析测试。
 */
#define S146_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"                               \
    "*ELSET,ELSET=E1\n1\n*ELSET,ELSET=E2\n2\n"                                \
    "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=N9\n9\n"                            \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S146_STEP1                                                            \
    "*STEP,NLGEOM\n*STATIC\n*CLOAD\n9,1,1.\n"
#define S146_STEP2 "*STEP,NLGEOM\n*STATIC\n*CLOAD\n9,1,1.\n"

/*
 * 检查 TYPE=ELEMENT 正例：REMOVE 与 ADD=WITH STRAIN 元素号/ELSET 展开、
 * 多行数据、两步快照分离及文件输出请求快照。
 */
void test_stage146_element_model_change_parser_positive(void)
{
    static const char *const text =
        S146_MESH S146_STEP1
        "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\nE1\n2\n"
        "*EL FILE\nS,NOE\n*END STEP\n"
        S146_STEP2
        "*model change,type=element,add=with strain\n1,2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    unsigned char *states = NULL;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage146_element_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_two_step_nlgeom == 1 && spec.step_count == 2 &&
              spec.nlgeom == 1 && spec.preload_nlgeom == 1,
          "含元素模型变更的两步 NLGEOM 应保存两步非线性标记");
    CHECK(spec.preload_element_change_count == 2 &&
              spec.element_change_count == 2 &&
              spec.preload_element_changes[0].element_index == 0 &&
              spec.preload_element_changes[1].element_index == 1 &&
              spec.preload_element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_REMOVE &&
              spec.element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN,
          "REMOVE/ADD=WITH STRAIN 应按单元号或 ELSET 展开并分别保存两步记录");
    CHECK(spec.preload_print.el_file_s == 1 &&
              spec.preload_print.el_file_noe == 1 &&
              spec.el_file_s == 0 && spec.el_file_noe == 0,
          "第一分析步 *EL FILE 应保存到预载快照且与第二分析步请求分离");
    status = ccx_analysis_element_change_states(
        &model, spec.preload_element_changes,
        spec.preload_element_change_count, spec.element_changes,
        spec.element_change_count, &states, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(states != NULL && states[0] == 0 && states[1] == 0 &&
              states[2] == 1 && states[3] == 1,
          "第一分析步应移除两单元，第二分析步带应变重新激活两单元");
    free(states);
    ccx_analysis_spec_clear_element_changes(&spec);
    CHECK(spec.element_change_count == 0 &&
              spec.element_change_capacity >= 2 &&
              spec.preload_element_change_count == 2,
          "清空当前步元素变更应保留容量且不影响预载快照");
    ccx_analysis_spec_free(&spec);
    CHECK(spec.element_changes == NULL &&
              spec.preload_element_changes == NULL,
          "释放分析请求应清理两步元素变更数组");
    ccx_model_free(&model);
}

/*
 * 检查元素模型变更错误：步外、单步/非 NLGEOM、动作冲突、未知单元/集合、
 * 非三维实体、重复、应力-free ADD/STRAINFREE/MECHSTRAINTORESIDUAL、第三步、
 * 状态冲突与接触模型变更混用。
 */
void test_stage146_element_model_change_parser_errors(void)
{
    static const char *const contact_base =
        "*NSET,NSET=NS\n9\n"
        "*SURFACE,NAME=SM\n1,S1\n"
        "*SURFACE,NAME=SS,TYPE=NODE\nNS\n"
        "*SURFACE INTERACTION,NAME=SI\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI\nSS,SM\n";
    static const char *const c3d8i_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    char text[4096];

    expect_parse_failure("stage146_outside_step.inp",
                         S146_MESH "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n",
                         "未结束");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n", "");
    expect_parse_failure("stage146_single_step.inp",
                         text, "仅支持两步");
    snprintf(text, sizeof(text), "%s%s", S146_MESH,
             "*STEP\n*STATIC\n*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
             "*END STEP\n");
    expect_parse_failure("stage146_linear.inp", text, "几何非线性");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE,ADD=WITH STRAIN\n1\n"
             "*END STEP\n" S146_STEP2, "*END STEP\n");
    expect_parse_failure("stage146_add_remove.inp", text, "同时");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT\n1\n*END STEP\n" S146_STEP2,
             "*END STEP\n");
    expect_parse_failure("stage146_no_action.inp", text, "必须指定");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n99\n*END STEP\n" S146_STEP2,
             "*END STEP\n");
    expect_parse_failure("stage146_unknown_elem.inp", text, "不存在的单元");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\nNOSET\n*END STEP\n"
             S146_STEP2, "*END STEP\n");
    expect_parse_failure("stage146_unknown_set.inp", text, "单元集合");
    snprintf(text, sizeof(text), "%s%s%s%s", c3d8i_mesh, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n" S146_STEP2,
             "*END STEP\n");
    expect_parse_failure("stage146_c3d8i.inp", text, "三维实体");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1,1\n*END STEP\n" S146_STEP2,
             "*END STEP\n");
    expect_parse_failure("stage146_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,ADD\n1\n*END STEP\n" S146_STEP2,
             "*END STEP\n");
    expect_parse_failure("stage146_add_stressfree.inp", text, "已处于活动");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,ADD=STRAINFREE\n1\n*END STEP\n"
             S146_STEP2, "*END STEP\n");
    expect_parse_failure("stage146_strainfree.inp", text, "已处于活动");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL\n1\n"
             "*END STEP\n" S146_STEP2, "*END STEP\n");
    expect_parse_failure("stage146_mech.inp", text, "MECHSTRAINTORESIDUAL");
    snprintf(text, sizeof(text), "%s%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n" S146_STEP2,
             "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n1\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n", "");
    expect_parse_failure("stage146_third_step.inp", text,
                         "最多支持五个分析步");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n" S146_STEP2,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n");
    expect_parse_failure("stage146_remove_removed.inp", text,
                         "已处于移除");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, S146_STEP1,
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n" S146_STEP2,
             "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n*END STEP\n");
    expect_parse_failure("stage146_add_active.inp", text, "已处于活动");
    snprintf(text, sizeof(text), "%s%s%s%s", S146_MESH, contact_base,
             S146_STEP1
             "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSS,SM\n"
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n", "");
    expect_parse_failure("stage146_mix_contact.inp", text, "不能混用");
}
