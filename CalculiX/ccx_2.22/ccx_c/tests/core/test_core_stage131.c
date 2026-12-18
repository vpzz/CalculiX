#include "test_core_common.h"

/*
 * 阶段131 *MODEL CHANGE,TYPE=CONTACT PAIR 解析与生命周期测试。
 */
#define S131_BASE                                                            \
    "*NODE\n"                                                                \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                   \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"                               \
    "*NSET,NSET=NSLAV\n1,2,3,4\n*NSET,NSET=NSLAV2\n5,6,7,8\n"             \
    "*SURFACE,NAME=SMAST\n1,S2\n*SURFACE,NAME=SMAST2\n1,S4\n"             \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                               \
    "*SURFACE,NAME=SSLAV2,TYPE=NODE\nNSLAV2\n"                             \
    "*SURFACE INTERACTION,NAME=SI1\n"                                      \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"               \
    "*CONTACT PAIR,INTERACTION=SI1\nSSLAV,SMAST\n"                         \
    "*CONTACT PAIR,INTERACTION=SI1\nSSLAV2,SMAST2\n"
#define S131_PO "*STEP,PERTURBATION\n"
#define S131_F "*FREQUENCY\n1\n*END STEP\n"
#define S131_MCR "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"

/* 检查 TYPE 空格/无空格形式、REMOVE/ADD 位置、同对覆盖与多对多卡片。 */
void test_stage131_model_change_parser_positive(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;
    const char *remove_before =
        S131_BASE S131_PO S131_MCR S131_F;
    const char *add_after =
        S131_BASE S131_PO "*FREQUENCY\n1\n"
        "*model change,type=contactpair,add\nsSlav,sMaSt\n*END STEP\n";
    const char *remove_add =
        S131_BASE S131_PO S131_MCR
        "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD\nSSLAV,SMAST\n"
        S131_F;
    const char *multi =
        S131_BASE S131_PO S131_MCR
        "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD\nSSLAV2,SMAST2\n"
        "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
        S131_F;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage131_remove_before.inp", remove_before,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_pair_change_count == 1 &&
              spec.contact_pair_changes[0].pair_index == 0 &&
              spec.contact_pair_changes[0].disabled == 1,
          "REMOVE 应记录第 0 个接触对禁用");
    CHECK(spec.frequency_perturbation == 1 && spec.step_count == 1,
          "扰动频率步应保存模型变更并正常结束");
    ccx_analysis_spec_clear_contact_changes(&spec);
    CHECK(spec.contact_pair_change_count == 0 &&
              spec.contact_pair_change_capacity >= 1,
          "清空当前步变更记录应保留数组容量");
    for (i = 0; i < 10; ++i) {
        status = ccx_analysis_spec_append_contact_change(
            &spec, (ccx_int)(i % 2), (i % 3) == 0, &error);
        REQUIRE(status == CCX_OK, error.message);
    }
    CHECK(spec.contact_pair_change_count == 10 &&
              spec.contact_pair_change_capacity >= 10 &&
              spec.contact_pair_changes[9].disabled == 1,
          "变更记录应动态增长并保存动作标志");
    ccx_analysis_spec_free(&spec);
    CHECK(spec.contact_pair_changes == NULL &&
              spec.contact_pair_change_count == 0,
          "释放分析请求应清理接触对变更数组");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage131_add_after.inp", add_after, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_pair_change_count == 1 &&
              spec.contact_pair_changes[0].pair_index == 0 &&
              spec.contact_pair_changes[0].disabled == 0,
          "分析类型后的小写 ADD 与无空格 TYPE 应解析为启用");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage131_remove_add.inp", remove_add, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_pair_change_count == 2 &&
              spec.contact_pair_changes[0].disabled == 1 &&
              spec.contact_pair_changes[1].disabled == 0,
          "同一接触对 REMOVE 后 ADD 应按顺序保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage131_multi.inp", multi, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_pair_change_count == 3 &&
              spec.contact_pair_changes[0].pair_index == 0 &&
              spec.contact_pair_changes[1].pair_index == 1 &&
              spec.contact_pair_changes[2].pair_index == 0 &&
              spec.contact_pair_changes[2].disabled == 1,
          "多卡片应按顺序记录不同接触对与最后动作");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查位置、选项、数据行、面/接触对匹配、跨步与步类型错误边界。
 * 每个用例由 S131_BASE 前缀加 body 组成，并要求错误信息包含 token。
 */
void test_stage131_model_change_parser_errors(void)
{
    typedef struct S131ErrorCase {
        const char *name;
        const char *body;
        const char *token;
    } S131ErrorCase;
    static const S131ErrorCase cases[] = {
        {"stage131_before_step.inp", S131_MCR, "未结束"},
        {"stage131_after_step.inp", S131_PO S131_F S131_MCR, "结束"},
        {"stage131_missing_type.inp",
         S131_PO "*MODEL CHANGE,REMOVE\nSSLAV,SMAST\n" S131_F, "TYPE"},
        {"stage131_element.inp",
         S131_PO "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\nSSLAV,SMAST\n" S131_F,
         "TYPE=ELEMENT"},
        {"stage131_add_remove.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD,REMOVE\nSSLAV,SMAST\n"
         S131_F, "同时"},
        {"stage131_no_action.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR\nSSLAV,SMAST\n" S131_F,
         "ADD 或 REMOVE"},
        {"stage131_unknown_option.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,FOO=1,REMOVE\nSSLAV,SMAST\n"
         S131_F, "不支持选项"},
        {"stage131_empty_value.inp",
         S131_PO "*MODEL CHANGE,TYPE=,REMOVE\nSSLAV,SMAST\n" S131_F, "选项"},
        {"stage131_duplicate_option.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,TYPE=CONTACT PAIR,REMOVE\n"
         "SSLAV,SMAST\n" S131_F, "选项重复"},
        {"stage131_missing_data.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\n" S131_F,
         "一行数据"},
        {"stage131_multi_data.inp",
         S131_PO S131_MCR "SSLAV,SMAST\n" S131_F, "一行数据"},
        {"stage131_one_field.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV\n" S131_F,
         "两个字段"},
        {"stage131_three_fields.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\n"
         "SSLAV,SMAST,EXTRA\n" S131_F, "两个字段"},
        {"stage131_empty_field.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,\n" S131_F,
         "两个字段"},
        {"stage131_unknown_surface.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,NOPE\n"
         S131_F, "不存在的面"},
        {"stage131_unknown_pair.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST2\n"
         S131_F, "接触对"},
        {"stage131_reversed.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSMAST,SSLAV\n"
         S131_F, "主从顺序反了"},
        {"stage131_next_step.inp",
         S131_PO S131_MCR S131_F S131_PO S131_F, "下一个分析步"},
        {"stage131_static.inp",
         "*STEP\n" S131_MCR "*STATIC\n*END STEP\n", "仅支持频率"},
        {"stage131_dynamic.inp",
         "*STEP\n" S131_MCR "*DYNAMIC\n0.1,1.\n*END STEP\n",
         "仅支持频率"},
        {"stage131_withstrain.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD=WITH STRAIN\n"
         "SSLAV,SMAST\n" S131_F, "WITH STRAIN"},
        {"stage131_mechstrain.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,MECHSTRAINTORESIDUAL,REMOVE\n"
         "SSLAV,SMAST\n" S131_F, "MECHSTRAINTORESIDUAL"},
        {"stage131_remove_value.inp",
         S131_PO "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE=ALL\nSSLAV,SMAST\n"
         S131_F, "不接受取值"}
    };
    char text[4096];
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s", S131_BASE, cases[i].body);
        expect_parse_failure(cases[i].name, text, cases[i].token);
    }
}
