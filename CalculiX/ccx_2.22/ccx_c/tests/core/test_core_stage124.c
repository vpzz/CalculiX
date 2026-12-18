#include "test_core_common.h"

/*
 * 阶段124 *EL PRINT,GLOBAL 解析、预载快照、第二分析步复位和模态动力步骤
 * 快照测试。
 */
#define S124_BASE                                                            \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                \
    "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"                              \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"                               \
    "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.1,,M\n0.2,,M\n"                \
    "*BOUNDARY\n1,1,6\n4,1,6\n"

/* 检查 GLOBAL=NO/YES 解析、频率/集合保存、预载快照和分步复位。 */
void test_stage124_composite_print_parser(void)
{
    static const char *const preload =
        S124_BASE
        "*STEP\n*STATIC\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=2,GLOBAL=NO\nS,E,ME\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const global_yes =
        S124_BASE
        "*STEP\n*STATIC\n"
        "*EL PRINT,ELSET=EALL,GLOBAL=YES\nS\n*END STEP\n";
    static const char *const bad_global =
        S124_BASE
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL,GLOBAL=MAYBE\nS\n"
        "*END STEP\n";
    static const char *const empty_global =
        S124_BASE
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL,GLOBAL=\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage124_preload.inp", preload, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.preload_print.el_print_global == 2 &&
              spec.preload_print.el_print_s &&
              spec.preload_print.el_print_e &&
              spec.preload_print.el_print_me &&
              spec.preload_print.el_print_frequency == 2.0 &&
              strcmp(spec.preload_print.el_print_elset, "EALL") == 0,
          "预载快照应保存复合壳 *EL PRINT 局部输出与频率/集合");
    CHECK(spec.el_print_global == 0 && spec.el_print_s == 0 &&
              spec.el_print_e == 0 && spec.el_print_me == 0 &&
              spec.el_print_elset[0] == '\0' &&
              spec.el_print_frequency == 1.0,
          "第二分析步应复位 *EL PRINT 分量、集合、频率与 GLOBAL 状态");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    ccx_error_init(&error); ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage124_yes.inp", global_yes, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_global == 1 && spec.el_print_s &&
              strcmp(spec.el_print_elset, "EALL") == 0,
          "*EL PRINT,GLOBAL=YES 应解析并保存集合");
    {
        CcxModalDynamicStep step;
        CcxAnalysisSpec target;
        memset(&step, 0, sizeof(step));
        ccx_analysis_spec_init(&target);
        ccx_analysis_modal_step_snapshot(&step, &spec);
        ccx_analysis_modal_step_apply(&target, &step);
        CHECK(target.el_print_global == 1,
              "模态动力步骤快照应保存并恢复 *EL PRINT,GLOBAL 状态");
        ccx_analysis_spec_free(&target);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    expect_parse_failure("stage124_bad_global.inp", bad_global,
                         "GLOBAL 仅支持 YES 或 NO");
    expect_parse_failure("stage124_empty_global.inp", empty_global,
                         "关键字选项必须为 名称=值 形式");
}
