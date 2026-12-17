#include "test_core_common.h"

/*
 * 检查频率存储步后连续两个 *MODAL DYNAMIC 步的解析、独立配置快照、
 * 载荷/阻尼/输出请求复位以及步顺序、第四步和不支持组合的拒绝。
 */
void test_modal_multistep_parser(void)
{
    static const char *const base =
        "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*NSET,NSET=N1\n1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n";
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const first_modal =
        "*STEP,INC=7\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*MODAL DAMPING\n1,0.2\n"
        "*CLOAD,AMPLITUDE=A1\n1,1,1.\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=1\nU\n*END STEP\n";
    static const char *const second_modal =
        "*STEP,INC=9\n*MODAL DYNAMIC\n0.02,0.2\n"
        "*MODAL DAMPING\n1,0.05\n"
        "*CLOAD\n1,1,2.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU,V\n*END STEP\n";
    static const char *const fourth_step =
        "*STEP\n*MODAL DYNAMIC\n0.02,0.2\n*END STEP\n";
    static const char *const third_static =
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const third_steady =
        "*STEP\n*STEADY STATE DYNAMICS\n1,10.,2\n*END STEP\n";
    static const char *const third_direct_no =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n0.02,0.2\n*END STEP\n";
    static const char *const first_direct_no =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n0.01,0.1\n*END STEP\n";
    static const char *const first_base_motion =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    static const char *const third_base_motion =
        "*STEP\n*MODAL DYNAMIC\n0.02,0.2\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    static const char *const third_boundary =
        "*STEP\n*MODAL DYNAMIC\n0.02,0.2\n"
        "*BOUNDARY,AMPLITUDE=A1\n1,2\n*END STEP\n";
    static const char *const third_wrong =
        "*STEP\n*DYNAMIC\n0.001,0.2\n*END STEP\n";
    static const char *const steady_then_modal =
        "*STEP\n*STEADY STATE DYNAMICS\n1,10.,2\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.02,0.2\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             second_modal);
    status = parse_text_case("modal_multistep_parse.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 3 && spec.has_modal_dynamic &&
              spec.has_previous_modal_dynamic &&
              spec.previous_frequency_storage,
          "三步模态动力解析状态错误");
    CHECK(fabs(spec.previous_modal_dynamic.modal_dynamic_initial_increment -
               0.01) < 1e-12 &&
              fabs(spec.previous_modal_dynamic.modal_dynamic_time_period -
                   0.1) < 1e-12 &&
              spec.previous_modal_dynamic.step_max_increments == 7,
          "第一步模态动力时间参数快照错误");
    CHECK(spec.previous_modal_dynamic.modal_damping_defined &&
              spec.previous_modal_dynamic.modal_damping_range_count == 1 &&
              fabs(spec.previous_modal_dynamic.modal_damping_ranges[0].zeta -
                   0.2) < 1e-12 &&
              spec.modal_damping_defined &&
              spec.modal_damping_range_count == 1 &&
              fabs(spec.modal_damping_ranges[0].zeta - 0.05) < 1e-12,
          "两个模态动力步的模态阻尼配置应独立保存");
    CHECK(spec.previous_modal_dynamic.load_count == 1 &&
              fabs(spec.previous_modal_dynamic.loads[0].value - 1.0) <
                  1e-12 &&
              spec.previous_modal_dynamic.loads[0].amplitude_index >= 0 &&
              model.load_count == 1 && fabs(model.loads[0].value - 2.0) <
                                          1e-12,
          "两个模态动力步载荷快照与当前载荷应独立且不叠加");
    CHECK(spec.previous_modal_dynamic.node_print_u &&
              !spec.previous_modal_dynamic.node_print_v &&
              strcmp(spec.previous_modal_dynamic.node_print_nset, "N1") == 0 &&
              spec.node_print_u && spec.node_print_v &&
              strcmp(spec.node_print_nset, "NALL") == 0 &&
              fabs(spec.modal_dynamic_initial_increment - 0.02) < 1e-12 &&
              spec.step_max_increments == 9,
          "第二步模态动力时间参数与输出请求应独立解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", base, freq, first_modal);
    status = parse_text_case("modal_multistep_single.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && !spec.has_previous_modal_dynamic &&
              spec.has_modal_dynamic,
          "单模态动力步不应设置前一步快照");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s%s", base, freq, first_modal,
             second_modal, fourth_step);
    expect_parse_failure("modal_multistep_fourth.inp", text, "最多支持三个");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_static);
    expect_parse_failure("modal_multistep_third_static.inp", text,
                         "只允许");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_wrong);
    expect_parse_failure("modal_multistep_third_dynamic.inp", text,
                         "只允许");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_steady);
    expect_parse_failure("modal_multistep_third_steady.inp", text,
                         "第三个分析步只支持");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_direct_no);
    expect_parse_failure("modal_multistep_third_direct_no.inp", text,
                         "固定步长");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_direct_no,
             second_modal);
    expect_parse_failure("modal_multistep_first_direct_no.inp", text,
                         "多步模态动力暂不支持");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_base_motion,
             second_modal);
    expect_parse_failure("modal_multistep_first_base_motion.inp", text,
                         "BASE MOTION");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_base_motion);
    expect_parse_failure("modal_multistep_third_base_motion.inp", text,
                         "BASE MOTION");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, first_modal,
             third_boundary);
    expect_parse_failure("modal_multistep_third_boundary.inp", text,
                         "BOUNDARY,AMPLITUDE");
    snprintf(text, sizeof(text), "%s%s%s%s", base, freq, steady_then_modal,
             "");
    expect_parse_failure("modal_multistep_after_steady.inp", text,
                         "第三个分析步只能接在");
}
