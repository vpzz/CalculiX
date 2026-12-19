#include "test_core_common.h"

/*
 * 检查模态与屈曲分析步中空 *NODE PRINT 与 *EL PRINT 块的解析语义，
 * 以及静态/动力步空打印块、空文件块的既有错误边界。
 * 覆盖：模态/屈曲空块无条件接受并把打印频率置零；NSET/ELSET 选项保留；
 * 模态/屈曲显式 FREQUENCY 仍被空块关闭；静态/动力空块缺少分量行报错；
 * 静态 FREQUENCY=0 空块仍关闭输出；模态空 *NODE FILE 仍报错，空 *EL FILE 按无分量请求接受。
 */
void test_empty_print_block_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=N1\n1\n"
        "*ELSET,ELSET=E1\n1\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n10.\n";
    static const char *const modal_both =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=N1\n"
        "*EL PRINT,ELSET=E1\n"
        "*END STEP\n";
    static const char *const modal_forced =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=3\n"
        "*EL PRINT,ELSET=E1,FREQUENCY=4\n"
        "*END STEP\n";
    static const char *const buckle_both =
        "*STEP\n*BUCKLE\n1\n*CLOAD\n2,1,-1.\n"
        "*NODE PRINT,NSET=N1\n"
        "*EL PRINT,ELSET=E1\n"
        "*END STEP\n";
    static const char *const static_zero =
        "*STEP\n*STATIC\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=0\n"
        "*EL PRINT,ELSET=E1,FREQUENCY=0\n"
        "*END STEP\n";
    static const char *const static_empty_node =
        "*STEP\n*STATIC\n*NODE PRINT,NSET=N1\n*END STEP\n";
    static const char *const static_empty_el =
        "*STEP\n*STATIC\n*EL PRINT,ELSET=E1\n*END STEP\n";
    static const char *const dynamic_empty_node =
        "*STEP\n*DYNAMIC\n0.1,1.\n*NODE PRINT,NSET=N1\n*END STEP\n";
    static const char *const modal_empty_node_file =
        "*STEP\n*FREQUENCY\n1\n*NODE FILE\n*END STEP\n";
    static const char *const modal_empty_el_file =
        "*STEP\n*FREQUENCY\n1\n*EL FILE\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s", base, modal_both);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_modal_empty.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.node_print_u && !spec.node_print_rot &&
              !spec.node_print_nt && !spec.node_print_rf &&
              !spec.node_print_v && spec.node_print_frequency == 0.0,
          "模态步空 *NODE PRINT 应视为无打印请求并关闭节点打印频率");
    CHECK(!spec.el_print_s && !spec.el_print_e && !spec.el_print_peeq &&
              !spec.el_print_cent && !spec.el_print_coord &&
              spec.el_print_frequency == 0.0,
          "模态步空 *EL PRINT 应视为无打印请求并关闭单元打印频率");
    CHECK(strcmp(spec.node_print_nset, "N1") == 0 &&
              strcmp(spec.el_print_elset, "E1") == 0,
          "模态步空打印块仍应保存 NSET/ELSET 选项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, modal_forced);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_modal_empty_forced.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_frequency == 0.0 &&
              spec.el_print_frequency == 0.0,
          "模态步空打印块即使给出 FREQUENCY 也应按无打印请求关闭");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, buckle_both);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_buckle_empty.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_buckle && !spec.node_print_u && !spec.el_print_s &&
              spec.node_print_frequency == 0.0 &&
              spec.el_print_frequency == 0.0,
          "屈曲步空 *NODE PRINT 与 *EL PRINT 应作为无打印请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, static_zero);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_static_zero.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.node_print_u && !spec.el_print_s &&
              spec.node_print_frequency == 0.0 &&
              spec.el_print_frequency == 0.0,
          "静态步 FREQUENCY=0 空打印块应沿用既有关闭语义");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, static_empty_node);
    expect_parse_failure("stage56_static_empty_node.inp", text,
                         "缺少输出分量行");
    snprintf(text, sizeof(text), "%s%s", base, static_empty_el);
    expect_parse_failure("stage56_static_empty_el.inp", text,
                         "缺少输出分量行");
    snprintf(text, sizeof(text), "%s%s", base, dynamic_empty_node);
    expect_parse_failure("stage56_dynamic_empty_node.inp", text,
                         "缺少输出分量行");
    snprintf(text, sizeof(text), "%s%s", base, modal_empty_node_file);
    expect_parse_failure("stage56_modal_empty_node_file.inp", text,
                         "缺少数据行");
    snprintf(text, sizeof(text), "%s%s", base, modal_empty_el_file);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_modal_empty_el_file.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_s && !spec.el_file_e && !spec.el_file_me &&
              !spec.el_file_the && spec.el_file_frequency == 1,
          "模态空 *EL FILE 应作为无分量文件请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 SPRING1/SPRING2 节点活动自由度掩码扩展：弹簧节点三个平移自由度
 * 均视为活动，同时保留 *SPRING 指定的自由度（含 4～6 转动自由度）。
 */
void test_spring_active_mask_translations(void)
{
    static const char *const spring2_base =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1,2\n10.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const spring2_rot =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1,4\n10.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const spring1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n2\n10.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    unsigned char *active = NULL;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_spring2_mask.inp", spring2_base, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0] && active[1] && active[2] &&
              active[6] && active[7] && active[8],
          "SPRING2 两节点三个平移自由度都应为活动");
    CHECK(!active[3] && !active[4] && !active[5] &&
              !active[9] && !active[10] && !active[11],
          "SPRING2 未指定的转动自由度应保持不活动");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_spring2_rot_mask.inp", spring2_rot,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0] && active[1] && active[2] &&
              active[6] && active[7] && active[8] && active[9],
          "SPRING2 翻译自由度与指定转动自由度 4 应同时为活动");
    CHECK(!active[10] && !active[11],
          "SPRING2 未指定的其余转动自由度应不活动");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage56_spring1_mask.inp", spring1, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[1 * 6] && active[1 * 6 + 1] && active[1 * 6 + 2] &&
              !active[1 * 6 + 3] && !active[1 * 6 + 4] &&
              !active[1 * 6 + 5],
          "SPRING1 节点三个平移自由度应为活动且转动自由度不活动");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
