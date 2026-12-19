#include "test_core_common.h"

/*
 * 阶段148：五步几何非线性静力、*MODEL CHANGE MECHSTRAINTORESIDUAL、
 * *BOUNDARY,FIXED/OP=NEW 与多步 *DLOAD 解析测试。
 */
#define S148_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,2,0,0\n10,2,1,0\n11,2,0,1\n12,2,1,1\n"                                 \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,11,12,7\n"                               \
    "*ELSET,ELSET=E1\n1\n*ELSET,ELSET=E2\n2\n"                                \
    "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=MID\n2,3,6,7\n"                     \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*BOUNDARY\nLEFT,1,3\n"
#define S148_STEP(extra)                                                      \
    "*STEP\n*STATIC,DIRECT\n1.,1.\n" extra "*END STEP\n"

/*
 * 检查五步 NLGEOM 正例解析：省略 NLGEOM 的后续步继承状态、五步载荷/
 * 分布载荷/约束/输出/元素模型变更快照分离、DLOAD 覆盖与 OP=NEW/FIXED。
 */
void test_stage148_five_step_parser_positive(void)
{
    static const char *const text =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
        "*CLOAD\n2,1,1.\n*EL PRINT,ELSET=E2\nS\n*END STEP\n"
        S148_STEP("*CLOAD\n2,1,2.\n*DLOAD\n1,P1,0.5\n"
                  "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n")
        S148_STEP("*BOUNDARY,FIXED\nMID,1,3\n"
                  "*MODEL CHANGE,TYPE=ELEMENT,ADD=WITH STRAIN\n2\n")
        S148_STEP("*DLOAD\n1,P1,0.75\n"
                  "*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL\n2\n")
        S148_STEP("*BOUNDARY,OP=NEW\nLEFT,1,3\n");
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    unsigned char *states = NULL;
    const CcxElementChange *arrays[5];
    ccx_int counts[5];
    const CcxConstraint *fixed_constraint;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage148_five_step_positive.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 5 && spec.static_five_step_nlgeom == 1 &&
              spec.static_four_step_nlgeom == 0 &&
              spec.static_three_step_nlgeom == 0 &&
              spec.static_two_step_nlgeom == 0 && spec.nlgeom == 1 &&
              spec.preload_nlgeom == 1 && spec.has_preload == 1,
          "五步 NLGEOM 应继承几何非线性并设置五步序列标记");
    CHECK(spec.second_element_change_count == 1 &&
              spec.second_element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_REMOVE &&
              spec.nlgeom_extra_steps[0].element_change_count == 1 &&
              spec.nlgeom_extra_steps[0].element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN &&
              spec.nlgeom_extra_steps[1].element_change_count == 1 &&
              spec.nlgeom_extra_steps[1].element_changes[0].action ==
                  CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL &&
              spec.element_change_count == 0,
          "五步元素模型变更应分别保存 REMOVE/WITH STRAIN/MECH 记录");
    CHECK(spec.preload_load_count == 1 &&
              fabs(spec.preload_loads[0].value - 1.0) < 1e-12 &&
              spec.second_load_count == 1 &&
              fabs(spec.second_loads[0].value - 2.0) < 1e-12 &&
              spec.nlgeom_extra_steps[0].load_count == 1 &&
              fabs(spec.nlgeom_extra_steps[0].loads[0].value - 2.0) < 1e-12 &&
              spec.nlgeom_extra_steps[1].load_count == 1 &&
              fabs(spec.nlgeom_extra_steps[1].loads[0].value - 2.0) < 1e-12 &&
              model.load_count == 1 && fabs(model.loads[0].value - 2.0) < 1e-12,
          "五步集中力应持久继承且各步快照独立");
    CHECK(spec.second_dload_count == 1 &&
              fabs(spec.second_dloads[0].magnitude - 0.5) < 1e-12 &&
              spec.nlgeom_extra_steps[0].dload_count == 1 &&
              fabs(spec.nlgeom_extra_steps[0].dloads[0].magnitude - 0.5) <
                  1e-12 &&
              spec.nlgeom_extra_steps[1].dload_count == 1 &&
              fabs(spec.nlgeom_extra_steps[1].dloads[0].magnitude - 0.75) <
                  1e-12 &&
              model.dload_count == 1 &&
              fabs(model.dloads[0].magnitude - 0.75) < 1e-12,
          "多步 DLOAD 压力应持久并在同单元面重定义时覆盖");
    fixed_constraint = NULL;
    for (i = 0; i < spec.nlgeom_extra_steps[0].constraint_count; ++i) {
        if (spec.nlgeom_extra_steps[0].constraints[i].node_index == 1 &&
            (spec.nlgeom_extra_steps[0].constraints[i].fixed_mask & 7U) ==
                7U) {
            fixed_constraint =
                &spec.nlgeom_extra_steps[0].constraints[i];
        }
    }
    CHECK(fixed_constraint != NULL &&
              model.constraint_count == 4 &&
              model.constraints[0].node_index == 0 &&
              model.constraints[0].fixed_mask == 0,
          "*BOUNDARY,FIXED 应保存固定标记且 *BOUNDARY,OP=NEW 清除旧约束");
    CHECK(spec.preload_print.el_print_s == 1 &&
              strcmp(spec.preload_print.el_print_elset, "E2") == 0 &&
              spec.second_print.el_print_s == 0 &&
              spec.nlgeom_extra_steps[0].print.el_print_s == 0 &&
              spec.nlgeom_extra_steps[1].print.el_print_s == 0,
          "第一步 *EL PRINT 应进入预载快照且后续步打印请求独立");
    arrays[0] = spec.preload_element_changes;
    counts[0] = spec.preload_element_change_count;
    arrays[1] = spec.second_element_changes;
    counts[1] = spec.second_element_change_count;
    arrays[2] = spec.nlgeom_extra_steps[0].element_changes;
    counts[2] = spec.nlgeom_extra_steps[0].element_change_count;
    arrays[3] = spec.nlgeom_extra_steps[1].element_changes;
    counts[3] = spec.nlgeom_extra_steps[1].element_change_count;
    arrays[4] = spec.element_changes;
    counts[4] = spec.element_change_count;
    status = ccx_analysis_element_change_states_multi(
        &model, arrays, counts, 5, &states, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(states[0] == 1 && states[1] == 1 && states[2] == 1 &&
              states[3] == 0 && states[4] == 1 && states[5] == 1 &&
              states[6] == 1 && states[7] == 1 && states[8] == 1 &&
              states[9] == 1,
          "五步活动状态应依次推演为双活动/移除单元 2/重新激活/保持");
    free(states);
    ccx_analysis_spec_free(&spec);
    CHECK(spec.nlgeom_extra_steps[0].loads == NULL &&
              spec.nlgeom_extra_steps[0].dloads == NULL &&
              spec.nlgeom_extra_steps[0].constraints == NULL &&
              spec.nlgeom_extra_steps[1].element_changes == NULL,
          "释放五步分析请求应清理额外步快照数组");
    ccx_model_free(&model);
}

/*
 * 检查阶段148 关键字错误：第六步、FIXED 位置/组合/旋转、OP 非法取值、
 * MECH 动作冲突/步位置/移除单元/C3D8I/同一步混用与不支持 DLOAD。
 */
void test_stage148_parser_errors(void)
{
    static const char *const base =
        S148_MESH
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n*END STEP\n"
        S148_STEP("")
        S148_STEP("")
        S148_STEP("")
        S148_STEP("");
    static const char *const c3d8i_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    char text[4096];

    snprintf(text, sizeof(text), "%s%s", base, S148_STEP(""));
    expect_parse_failure("stage148_sixth_step.inp", text, "最多支持五个");
    snprintf(text, sizeof(text), "%s%s", S148_MESH,
             "*BOUNDARY,FIXED\nMID,1,3\n*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("stage148_fixed_before_step.inp", text, "FIXED");
    snprintf(text, sizeof(text), "%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*BOUNDARY,FIXED\nMID,1,3\n*END STEP\n");
    expect_parse_failure("stage148_fixed_single.inp", text, "仅支持多步");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             S148_STEP("*BOUNDARY,FIXED\nMID,4,6\n"));
    expect_parse_failure("stage148_fixed_rotation.inp", text, "平动自由度");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             S148_STEP("*BOUNDARY,FIXED\nMID,1,3,0.\n"));
    expect_parse_failure("stage148_fixed_value.inp", text,
                         "不应同时给出指定位移数值");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             S148_STEP("*BOUNDARY,OP=BAD\nLEFT,1,3\n"));
    expect_parse_failure("stage148_op_bad.inp", text, "只支持 NEW 或 MOD");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             S148_STEP("*MODEL CHANGE,TYPE=ELEMENT,"
                       "MECHSTRAINTORESIDUAL,REMOVE\n2\n"));
    expect_parse_failure("stage148_mech_conflict.inp", text, "不能与");
    snprintf(text, sizeof(text), "%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n"
             "*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL\n1\n"
             "*END STEP\n");
    expect_parse_failure("stage148_mech_single.inp", text,
                         "MECHSTRAINTORESIDUAL");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n",
             S148_STEP("*MODEL CHANGE,TYPE=ELEMENT,"
                       "MECHSTRAINTORESIDUAL\n2\n"));
    expect_parse_failure("stage148_mech_removed.inp", text, "移除状态");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.\n"
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n*END STEP\n",
             S148_STEP("*MODEL CHANGE,TYPE=ELEMENT,MECHSTRAINTORESIDUAL\n1\n"
                       "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n2\n"));
    expect_parse_failure("stage148_mech_mixed.inp", text, "同一分析步混用");
    snprintf(text, sizeof(text), "%s%s%s", c3d8i_mesh,
             "*STEP,NLGEOM\n*STATIC\n"
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n*END STEP\n",
             S148_STEP("*MODEL CHANGE,TYPE=ELEMENT,"
                       "MECHSTRAINTORESIDUAL\n1\n"));
    expect_parse_failure("stage148_mech_c3d8i.inp", text, "三维实体");
    snprintf(text, sizeof(text), "%s%s%s", S148_MESH,
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             S148_STEP("*DLOAD\n1,GRAV,1.,0,0,-1.\n"));
    expect_parse_failure("stage148_dload_grav.inp", text,
                         "仅支持三维实体面压力");
}
