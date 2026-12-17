#include "test_core_common.h"

/* 阶段120解析测试基础模型：两节点桁架、N1/N2 节点集与 E1 单元集。 */
static const char *const c120_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n"
    "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n3.\n"
    "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/* 检查动力多 NODE PRINT 块、NSET/ELSET 过滤与频率继承解析正例。 */
void test_stage120_dynamic_multiblock_parser(void)
{
    static const char *const dyn =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=2\nU\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=3\nV,RF\n"
        "*EL FILE,NSET=N2,FREQUENCY=4\nENER,S,E\n*END STEP\n";
    static const char *const inherit =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=7\nU\n"
        "*EL FILE,ELSET=E1\nENER\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s", c120_base, dyn);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s120_dyn_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_request_count == 2 &&
              strcmp(spec.node_print_requests[0].nset, "N1") == 0 &&
              spec.node_print_requests[0].u &&
              !spec.node_print_requests[0].v &&
              spec.node_print_requests[0].frequency == 2.0 &&
              strcmp(spec.node_print_requests[1].nset, "N2") == 0 &&
              spec.node_print_requests[1].v &&
              spec.node_print_requests[1].rf &&
              spec.node_print_requests[1].frequency == 3.0,
          "动力多个 NODE PRINT 块应按输入顺序保存集合/分量/频率");
    CHECK(strcmp(spec.el_file_nset, "N2") == 0 &&
              spec.el_file_elset[0] == '\0' && spec.el_file_ener &&
              spec.el_file_s && spec.el_file_e &&
              spec.el_file_frequency == 4,
          "动力 EL FILE,NSET 应保存过滤、分量与显式频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", c120_base, inherit);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s120_el_inherit.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(strcmp(spec.el_file_elset, "E1") == 0 &&
              spec.el_file_nset[0] == '\0' && spec.el_file_frequency == 7,
          "过滤 EL FILE 未给频率时应沿用步内最近显式输出频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查模态动力多块、时点集与第二模态步/预载快照深拷贝和复位。 */
void test_stage120_modal_preload_snapshot(void)
{
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal1 =
        "*STEP\n*MODAL DYNAMIC,DIRECT=YES\n0.001,0.01\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=2\nU\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=5\nV\n*END STEP\n";
    static const char *const modal2 =
        "*STEP\n*MODAL DYNAMIC,DIRECT=YES\n0.002,0.02\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=1\nU\n*END STEP\n";
    static const char *const tps =
        "*TIME POINTS,NAME=A\n2.e-5,7.e-5\n"
        "*TIME POINTS,NAME=B\n4.e-5\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=A\nU\n"
        "*NODE PRINT,NSET=N2,TIMEPOINTS=B\nV\n*END STEP\n";
    static const char *const preload =
        "*STEP\n*STATIC\n1.,1.\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=2\nU\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=4\nRF\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s%s%s", c120_base, freq, modal1,
             modal2);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s120_modal_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_previous_modal_dynamic &&
              spec.previous_modal_dynamic.node_print_request_count == 2 &&
              spec.previous_modal_dynamic.node_print_requests != NULL &&
              spec.previous_modal_dynamic.node_print_requests[0].u &&
              spec.previous_modal_dynamic.node_print_requests[0].frequency ==
                  2.0 &&
              spec.previous_modal_dynamic.node_print_requests[1].v &&
              spec.previous_modal_dynamic.node_print_requests[1].frequency ==
                  5.0 &&
              spec.node_print_request_count == 1 &&
              spec.node_print_requests[0].u &&
              strcmp(spec.node_print_requests[0].nset, "N1") == 0,
          "第二模态动力步应深拷贝多块请求并复位当前请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", c120_base, tps);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s120_modal_tp_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_request_count == 2 &&
              strcmp(spec.node_print_requests[0].timepoints, "A") == 0 &&
              spec.node_print_requests[0].u &&
              strcmp(spec.node_print_requests[1].timepoints, "B") == 0 &&
              spec.node_print_requests[1].v,
          "模态动力多个 TIMEPOINTS 块应各自保存时间点集与分量");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", c120_base, preload);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s120_preload_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload &&
              spec.preload_print.node_print_request_count == 2 &&
              spec.preload_print.node_print_requests != NULL &&
              spec.preload_print.node_print_requests[0].u &&
              spec.preload_print.node_print_requests[0].frequency == 2.0 &&
              spec.preload_print.node_print_requests[1].rf &&
              spec.preload_print.node_print_requests[1].frequency == 4.0 &&
              spec.node_print_request_count == 0,
          "线性静力预载应深拷贝多块请求并在第二分析步复位");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查阶段120解析错误边界：NSET/ELSET 组合与非法引用、静态拒绝、重复规则。 */
void test_stage120_parser_errors(void)
{
    static const char *const both =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*EL FILE,NSET=N1,ELSET=E1\nENER\n*END STEP\n";
    static const char *const unknown_nset =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*EL FILE,NSET=NOPE\nENER\n*END STEP\n";
    static const char *const unknown_elset =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*EL FILE,ELSET=NOPE\nENER\n*END STEP\n";
    static const char *const static_nset =
        "*STEP\n*STATIC\n*EL FILE,NSET=N1\nENER\n*END STEP\n";
    static const char *const empty_nset =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*EL FILE,NSET=\nENER\n*END STEP\n";
    static const char *const dup_option =
        "*STEP\n*DYNAMIC,DIRECT\n0.001,0.01\n"
        "*EL FILE,NSET=N1,NSET=N2\nENER\n*END STEP\n";
    static const char *const nlgeom_dup =
        "*STEP,NLGEOM\n*STATIC\n*NODE PRINT,NSET=N1\nU\n"
        "*NODE PRINT,NSET=N2\nU\n*END STEP\n";
    char text[8192];

    snprintf(text, sizeof(text), "%s%s", c120_base, both);
    expect_parse_failure("s120_both.inp", text, "不能同时使用");
    snprintf(text, sizeof(text), "%s%s", c120_base, unknown_nset);
    expect_parse_failure("s120_bad_nset.inp", text, "不存在的节点集合");
    snprintf(text, sizeof(text), "%s%s", c120_base, unknown_elset);
    expect_parse_failure("s120_bad_elset.inp", text, "不存在的单元集合");
    snprintf(text, sizeof(text), "%s%s", c120_base, static_nset);
    expect_parse_failure("s120_static_nset.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s%s", c120_base, empty_nset);
    expect_parse_failure("s120_empty_nset.inp", text, "名称=值");
    snprintf(text, sizeof(text), "%s%s", c120_base, dup_option);
    expect_parse_failure("s120_dup_nset.inp", text, "重复");
    snprintf(text, sizeof(text), "%s%s", c120_base, nlgeom_dup);
    expect_parse_failure("s120_nlgeom_dup.inp", text, "*NODE PRINT 重复定义");
}
