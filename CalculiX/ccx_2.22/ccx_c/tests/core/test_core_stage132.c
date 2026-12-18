#include "test_core_common.h"

/*
 * 阶段132 *ELEMENT,TYPE=GAPUNI 与 *GAP 解析及错误边界测试。
 */
#define S132_HEAD                                                            \
    "*NODE\n"                                                                \
    "1,0,0,0\n2,0,0,1\n"                                                    \
    "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n"
#define S132_STEP "*STEP,NLGEOM\n*STATIC\n*END STEP\n"

/* 检查缺省参数、官方字段5空格式、忽略字段、多集合与多单元赋值。 */
void test_stage132_gap_parser_positive(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int set_index;
    double normal[3] = {0.0, 0.0, 1.0};
    int status;
    const char *defaults =
        S132_HEAD
        "*GAP,ELSET=G1\n"
        "-0.25,0.,1.,0.\n" S132_STEP;
    const char *official =
        S132_HEAD
        "*gap,elset=g1\n"
        "0.5,0.,0.,2.,,2.5e5,0.2\n" S132_STEP;
    const char *partial =
        S132_HEAD
        "*GAP,ELSET=G1\n"
        "0.,0.,0.,1.,,5000.\n" S132_STEP;
    const char *ignored =
        S132_HEAD
        "*GAP,ELSET=G1\n"
        "0.,0.,0.,1.,ignored\n" S132_STEP;
    const char *multi =
        "*NODE\n1,0,0,0\n2,0,0,1\n3,0,0,2\n4,0,0,3\n"
        "*ELEMENT,TYPE=GAPUNI,ELSET=G1\n1,1,2\n2,3,4\n"
        "*ELEMENT,TYPE=GAPUNI,ELSET=G2\n3,2,3\n"
        "*GAP,ELSET=G1\n0.,1.,0.,0.\n"
        "*GAP,ELSET=G2\n0.,0.,1.,0.,,100.,0.05\n" S132_STEP;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage132_defaults.inp", defaults, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.element_count == 1 &&
              model.elements[0].type == CCX_ELEMENT_GAPUNI &&
              model.elements[0].node_count == 2 &&
              model.elements[0].gap_defined == 1 &&
              model.elements[0].gap_clearance == -0.25 &&
              model.elements[0].gap_normal[1] == 1.0 &&
              model.elements[0].gap_stiffness == 1.0e12 &&
              model.elements[0].gap_infinity_force == 1.0e-3,
          "4 字段 *GAP 应解析并采用缺省 k=1e12、F_inf=1e-3");
    status = ccx_model_add_element_set(&model, "EMPTY", &set_index, &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_set_gap(&model, "EMPTY", 0.0, normal, 1.0e5, 0.1,
                               &error);
    CHECK(status != CCX_OK && strstr(error.message, "不存在或为空") != NULL,
          "空单元集合的 *GAP 定义应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage132_official.inp", official, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.elements[0].gap_clearance == 0.5 &&
              model.elements[0].gap_normal[2] == 2.0 &&
              model.elements[0].gap_stiffness == 2.5e5 &&
              model.elements[0].gap_infinity_force == 0.2,
          "官方 7 字段格式应跳过空字段 5 并读取非归一化法向及 k/F_inf");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage132_partial.inp", partial, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.elements[0].gap_stiffness == 5000.0 &&
              model.elements[0].gap_infinity_force == 1.0e-3,
          "6 字段 *GAP 应读取 k 并采用缺省 F_inf");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage132_ignored.inp", ignored, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.elements[0].gap_stiffness == 1.0e12 &&
              model.elements[0].gap_infinity_force == 1.0e-3,
          "字段 5 非空时应被忽略并采用缺省 k/F_inf");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage132_multi.inp", multi, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.element_count == 3 &&
              model.elements[0].gap_stiffness == 1.0e12 &&
              model.elements[1].gap_normal[0] == 1.0 &&
              model.elements[2].gap_defined == 1 &&
              model.elements[2].gap_stiffness == 100.0 &&
              model.elements[2].gap_infinity_force == 0.05,
          "多个 GAPUNI 与多个 *GAP 集合应按集合分别赋值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 *GAP 位置、选项、数据行、集合/单元类型与重复定义错误边界。 */
void test_stage132_gap_parser_errors(void)
{
    typedef struct S132ErrorCase {
        const char *name;
        const char *body;
        const char *token;
    } S132ErrorCase;
    static const S132ErrorCase cases[] = {
        {"stage132_in_step.inp",
         "*STEP,NLGEOM\n*STATIC\n*GAP,ELSET=G1\n0.,0.,0.,1.\n*END STEP\n",
         "所有 *STEP 之前"},
        {"stage132_after_step.inp",
         S132_STEP "*GAP,ELSET=G1\n0.,0.,0.,1.\n", "结束"},
        {"stage132_no_elset.inp",
         "*GAP\n0.,0.,0.,1.\n" S132_STEP, "缺少 ELSET"},
        {"stage132_unknown_elset.inp",
         "*GAP,ELSET=NOPE\n0.,0.,0.,1.\n" S132_STEP, "不存在或为空"},
        {"stage132_unknown_option.inp",
         "*GAP,ELSET=G1,FOO=1\n0.,0.,0.,1.\n" S132_STEP, "不支持选项"},
        {"stage132_duplicate_option.inp",
         "*GAP,ELSET=G1,ELSET=G1\n0.,0.,0.,1.\n" S132_STEP, "选项重复"},
        {"stage132_empty_option.inp",
         "*GAP,ELSET=\n0.,0.,0.,1.\n" S132_STEP, "选项"},
        {"stage132_missing_data.inp",
         "*GAP,ELSET=G1\n" S132_STEP, "一行数据"},
        {"stage132_multi_data.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.\n0.,0.,0.,1.\n" S132_STEP,
         "一行数据"},
        {"stage132_short_data.inp",
         "*GAP,ELSET=G1\n0.,0.,1.\n" S132_STEP, "4 到 7"},
        {"stage132_long_data.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.,,1e5,0.1,2.\n" S132_STEP, "4 到 7"},
        {"stage132_nonnumeric.inp",
         "*GAP,ELSET=G1\nx,0.,0.,1.\n" S132_STEP, "有限数"},
        {"stage132_nonfinite.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.,,1.e999,0.1\n" S132_STEP, "有限数"},
        {"stage132_zero_normal.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,0.\n" S132_STEP, "法向"},
        {"stage132_bad_k.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.,,0.\n" S132_STEP, "弹簧常数"},
        {"stage132_bad_finf.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.,,1e5,0.\n" S132_STEP, "极限力"},
        {"stage132_duplicate_gap.inp",
         "*GAP,ELSET=G1\n0.,0.,0.,1.\n"
         "*GAP,ELSET=G1\n0.,0.,1.,0.\n" S132_STEP, "重复"},
        {"stage132_non_gap_set.inp",
         "*ELEMENT,TYPE=T3D2,ELSET=G2\n2,1,2\n"
         "*GAP,ELSET=G2\n0.,0.,0.,1.\n" S132_STEP, "只能赋予 GAPUNI"},
        {"stage132_solid_section.inp",
         "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
         "*SOLID SECTION,ELSET=G1,MATERIAL=M\n" S132_STEP,
         "GAPUNI"},
        {"stage132_spring.inp",
         "*SPRING,ELSET=G1\n10.\n" S132_STEP, "弹簧"},
        {"stage132_missing_gap.inp", S132_STEP, "缺少 *GAP"},
        {"stage132_missing_node.inp",
         "*ELEMENT,TYPE=GAPUNI,ELSET=G3\n2,1\n" S132_STEP, "不完整"},
        {"stage132_unknown_node.inp",
         "*ELEMENT,TYPE=GAPUNI,ELSET=G3\n2,1,9\n" S132_STEP,
         "不存在的节点"},
        {"stage132_extra_node.inp",
         "*ELEMENT,TYPE=GAPUNI,ELSET=G3\n2,1,2,2\n" S132_STEP, "字段过多"}
    };
    char text[4096];
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s", S132_HEAD, cases[i].body);
        expect_parse_failure(cases[i].name, text, cases[i].token);
    }
}
