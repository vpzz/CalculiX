#include "test_core_common.h"

/*
 * 阶段130 *CONTACT DAMPING 解析与模型字段测试。
 */
#define S130_BASE                                                            \
    "*NODE,NSET=NALL\n"                                                      \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                 \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                   \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"                               \
    "*BOUNDARY\n1,1,3\n"
#define S130_STEP "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n"

/* 检查缺省切向比例、显式 TANGENTFRACTION、零阻尼与多相互作用独立保存。 */
void test_stage130_contact_damping_parser_positive(void)
{
    static const char *const default_case =
        S130_BASE
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING\n2.5e-4\n" S130_STEP;
    static const char *const explicit_case =
        S130_BASE
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*contactdamping,TANGENTFRACTION=1.5\n0.\n" S130_STEP;
    static const char *const multi_case =
        S130_BASE
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING\n1.e-5\n"
        "*SURFACE INTERACTION,NAME=SI2\n"
        "*CONTACT DAMPING,TANGENTFRACTION=2.\n3.e-4\n" S130_STEP;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage130_default.inp", default_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.interaction_count == 1 &&
              model.interactions[0].contact_damping_defined &&
              fabs(model.interactions[0].contact_damping - 2.5e-4) < 1e-15 &&
              model.interactions[0].contact_damping_tangent_fraction == 0.0,
          "缺省 TANGENTFRACTION 应为 0 且保存法向阻尼系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage130_explicit.inp", explicit_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.interaction_count == 1 &&
              model.interactions[0].contact_damping_defined &&
              model.interactions[0].contact_damping == 0.0 &&
              fabs(model.interactions[0].contact_damping_tangent_fraction -
                   1.5) < 1e-15,
          "应接受小写别名并保存 TANGENTFRACTION 与零阻尼");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage130_multi.inp", multi_case, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.interaction_count == 2 &&
              fabs(model.interactions[0].contact_damping - 1.e-5) < 1e-16 &&
              model.interactions[0].contact_damping_tangent_fraction == 0.0 &&
              fabs(model.interactions[1].contact_damping - 3.e-4) < 1e-15 &&
              fabs(model.interactions[1].contact_damping_tangent_fraction -
                   2.0) < 1e-15,
          "不同相互作用应独立保存各自的接触阻尼定义");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查步内/重复定义/缺少相互作用/选项与数据行非法等错误边界。 */
void test_stage130_contact_damping_parser_errors(void)
{
    static const char *const no_interaction =
        S130_BASE "*CONTACT DAMPING\n1.\n" S130_STEP;
    static const char *const inside_step =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*STEP\n*STATIC\n"
        "*CONTACT DAMPING\n1.\n*END STEP\n";
    static const char *const after_step =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*STEP\n*STATIC\n*END STEP\n*CONTACT DAMPING\n1.\n";
    static const char *const duplicate_interaction =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n1.\n"
        "*CONTACT DAMPING\n2.\n" S130_STEP;
    static const char *const unknown_option =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING,FOO=1.\n1.\n" S130_STEP;
    static const char *const duplicate_option =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING,TANGENTFRACTION=1.,TANGENTFRACTION=2.\n1.\n"
        S130_STEP;
    static const char *const bad_fraction =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING,TANGENTFRACTION=-1.\n1.\n" S130_STEP;
    static const char *const nonnumeric_fraction =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING,TANGENTFRACTION=abc\n1.\n" S130_STEP;
    static const char *const empty_fraction =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n"
        "*CONTACT DAMPING,TANGENTFRACTION=\n1.\n" S130_STEP;
    static const char *const missing_data =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        S130_STEP;
    static const char *const multi_data =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        "1.\n2.\n" S130_STEP;
    static const char *const multi_field =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        "1.,2.\n" S130_STEP;
    static const char *const nonnumeric =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        "abc\n" S130_STEP;
    static const char *const negative =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        "-1.\n" S130_STEP;
    static const char *const nonfinite =
        S130_BASE "*SURFACE INTERACTION,NAME=SI1\n*CONTACT DAMPING\n"
        "1.e999\n" S130_STEP;

    expect_parse_failure("stage130_no_interaction.inp", no_interaction,
                         "*SURFACE INTERACTION");
    expect_parse_failure("stage130_inside_step.inp", inside_step,
                         "*STEP 之前");
    expect_parse_failure("stage130_after_step.inp", after_step, "结束");
    expect_parse_failure("stage130_duplicate.inp", duplicate_interaction,
                         "重复定义");
    expect_parse_failure("stage130_unknown.inp", unknown_option, "不支持选项");
    expect_parse_failure("stage130_dup_option.inp", duplicate_option,
                         "选项重复");
    expect_parse_failure("stage130_bad_fraction.inp", bad_fraction,
                         "TANGENTFRACTION");
    expect_parse_failure("stage130_nonnum_fraction.inp", nonnumeric_fraction,
                         "TANGENTFRACTION");
    expect_parse_failure("stage130_empty_fraction.inp", empty_fraction,
                         "选项");
    expect_parse_failure("stage130_missing_data.inp", missing_data, "一行数据");
    expect_parse_failure("stage130_multi_data.inp", multi_data, "重复定义");
    expect_parse_failure("stage130_multi_field.inp", multi_field,
                         "*CONTACT DAMPING");
    expect_parse_failure("stage130_nonnumeric.inp", nonnumeric,
                         "*CONTACT DAMPING");
    expect_parse_failure("stage130_negative.inp", negative, "*CONTACT DAMPING");
    expect_parse_failure("stage130_nonfinite.inp", nonfinite, "*CONTACT DAMPING");
}
