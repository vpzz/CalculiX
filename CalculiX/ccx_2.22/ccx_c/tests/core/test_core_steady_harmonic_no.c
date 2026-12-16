#include "test_core_common.h"

/*
 * HARMONIC=NO 解析测试基础模型：节点 1 全部固定，节点 2 的 1 自由度经
 * SPRING2 连接节点 1 并由 MASS 赋予质量；节点 2 的 2/3 自由度固定。
 */
static const char *const harmonic_no_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*NSET,NSET=CN1\n1\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 频率存储分析步文本。
 */
static const char *const harmonic_no_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 查找节点指定自由度的模型全局约束是否为零且无振幅。
 * model：模型；node_index：节点索引；dof：自由度 1..6。
 * 返回值：找到且为零固定无振幅返回 1，否则返回 0。
 */
static int harmonic_no_zero_constraint(const CcxModel *model,
                                       ccx_int node_index, int dof)
{
    size_t i;

    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];

        if (constraint->node_index == node_index &&
            (constraint->dof_mask &
             (1U << (unsigned int)(dof - 1))) != 0) {
            return constraint->prescribed[dof - 1] == 0.0 &&
                   constraint->amplitude_index[dof - 1] == -1;
        }
    }
    return 0;
}

/*
 * 检查 HARMONIC=NO 数据行、时间振幅边界与输出请求的积极解析路径，
 * 并确认 HARMONIC=YES 回归与模型全局零约束保持不变。
 */
void test_steady_harmonic_no_parser_positive(void)
{
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,0.5,0.,1.,1.\n";
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "12000.,14000.,3,1.,20,0.,0.8333E-4\n"
        "*MODAL DAMPING,RAYLEIGH\n"
        ",,5000.,0.\n"
        "*BOUNDARY,AMPLITUDE=A1\n"
        "CN1,1,1,1.\n"
        "*NODE PRINT,NSET=NALL\n"
        "U,ROT,RF\n"
        "*END STEP\n";
    static const char *const step_constant =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "0.,1.,1,0.5,1,0.,1.\n"
        "*BOUNDARY\n"
        "1,1,1,0.5\n"
        "*END STEP\n";
    static const char *const step_yes =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", harmonic_no_base,
                     amplitude, harmonic_no_freq, step) <
                (int)sizeof(text),
            "构造 HARMONIC=NO 时间振幅边界输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_hno_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_steady_state == 1 &&
              spec.steady_state_harmonic == 0 &&
              spec.previous_frequency_storage == 1,
          "第二步应解析为 HARMONIC=NO 稳态频响且前步为频率存储");
    CHECK(fabs(spec.steady_state_frequency_lower - 12000.0) < 1.0e-12 &&
              fabs(spec.steady_state_frequency_upper - 14000.0) < 1.0e-12 &&
              spec.steady_state_frequency_points == 3 &&
              fabs(spec.steady_state_bias - 1.0) < 1.0e-12 &&
              spec.steady_state_time_points == 20 &&
              fabs(spec.steady_state_tmin) < 1.0e-12 &&
              fabs(spec.steady_state_tmax - 0.8333E-4) < 1.0e-15,
          "HARMONIC=NO 七个数据字段应正确保存");
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].node_index == 0 &&
              spec.steady_boundary_overrides[0].dof == 1 &&
              fabs(spec.steady_boundary_overrides[0].value - 1.0) <
                  1.0e-12 &&
              spec.steady_boundary_overrides[0].amplitude_index == 0,
          "步内 *BOUNDARY,AMPLITUDE 应保存覆盖幅值与振幅索引");
    CHECK(harmonic_no_zero_constraint(&model, 0, 1),
          "步内时间振幅边界不应修改模型全局零约束");
    CHECK(spec.steady_node_print_count == 1 &&
              spec.steady_node_prints[0].u &&
              spec.steady_node_prints[0].rot &&
              spec.steady_node_prints[0].rf,
          "HARMONIC=NO 应接受 *NODE PRINT 的 U/ROT/RF 块");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", harmonic_no_base,
                     harmonic_no_freq, step_constant) < (int)sizeof(text),
            "构造 HARMONIC=NO 常数边界与单点数据输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_hno_constant.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_state_frequency_lower == 0.0 &&
              spec.steady_state_frequency_points == 1 &&
              fabs(spec.steady_state_bias - 0.5) < 1.0e-12 &&
              spec.steady_state_time_points == 1 &&
              spec.steady_state_tmin == 0.0 &&
              spec.steady_state_tmax == 1.0,
          "HARMONIC=NO 应接受 fmin=0、ndata=1、bias=0.5、nfour=1");
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].amplitude_index == -1 &&
              fabs(spec.steady_boundary_overrides[0].value - 0.5) <
                  1.0e-12,
          "无振幅 *BOUNDARY 应保存为常数时间历史覆盖");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", harmonic_no_base,
                     harmonic_no_freq, step_yes) < (int)sizeof(text),
            "构造 HARMONIC=YES 回归输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_hno_yes.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_state_harmonic == 1 &&
              fabs(spec.steady_state_frequency_lower - 10.0) < 1.0e-12 &&
              fabs(spec.steady_state_frequency_upper - 20.0) < 1.0e-12,
          "HARMONIC=YES 默认语义应保持不变");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 HARMONIC=NO 数据行、时间振幅边界、输出请求与位置规则的代表性
 * 错误边界，以及 HARMONIC=YES 对振幅边界的既有拒绝。
 */
void test_steady_harmonic_no_parser_errors(void)
{
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    static const char *const cases[][2] = {
        {"six_fields",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,2.,3,1.,4,0.\n*END STEP\n"},
        {"bad_fmin",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "-1.,2.,3,1.,4,0.,1.\n*END STEP\n"},
        {"bad_range",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "2.,1.,3,1.,4,0.,1.\n*END STEP\n"},
        {"bad_ndata",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,2.,x,1.,4,0.,1.\n*END STEP\n"},
        {"bad_bias",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,2.,3,0.,4,0.,1.\n*END STEP\n"},
        {"bad_nfour",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,2.,3,1.,0,0.,1.\n*END STEP\n"},
        {"bad_tmax",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,2.,3,1.,4,1.,1.\n*END STEP\n"},
        {"bad_inf",
         "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
         "1.,inf,3,1.,4,0.,1.\n*END STEP\n"}
    };
    static const char *const needles[] = {
        "7 个字段", "fmin", "fmax", "ndata",
        "bias", "nfour", "tmax", "有限数"
    };
    static const char *const step_amp =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n"
        "*BOUNDARY,AMPLITUDE=NOPE\n1,1,1,1.\n*END STEP\n";
    static const char *const step_base_motion =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1\n*END STEP\n";
    static const char *const step_node_file =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n*NODE FILE\nU\n*END STEP\n";
    static const char *const step_el_print =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n*EL PRINT\nS\n*END STEP\n";
    static const char *const step_yes_amp =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=YES\n"
        "1.,2.\n*BOUNDARY,AMPLITUDE=A1\n1,1,1,1.\n*END STEP\n";
    static const char *const missing_previous =
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n*END STEP\n";
    char text[4096];
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s", harmonic_no_base,
                         harmonic_no_freq, cases[i][1]) <
                    (int)sizeof(text),
                "构造 HARMONIC=NO 数据行错误输入失败");
        expect_parse_failure(cases[i][0], text, needles[i]);
    }
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", harmonic_no_base,
                     amplitude, harmonic_no_freq, step_amp) <
                (int)sizeof(text),
            "构造未知时间振幅输入失败");
    expect_parse_failure("steady_hno_amp_unknown.inp", text, "不存在的振幅");
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", harmonic_no_base,
                     amplitude, harmonic_no_freq, step_base_motion) <
                (int)sizeof(text),
            "构造 HARMONIC=NO 基础运动拒绝输入失败");
    expect_parse_failure("steady_hno_base_motion.inp", text, "BASE MOTION");
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", harmonic_no_base,
                     harmonic_no_freq, step_node_file) < (int)sizeof(text),
            "构造 HARMONIC=NO NODE FILE 拒绝输入失败");
    expect_parse_failure("steady_hno_node_file.inp", text, "NODE FILE");
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", harmonic_no_base,
                     harmonic_no_freq, step_el_print) < (int)sizeof(text),
            "构造 HARMONIC=NO EL PRINT 拒绝输入失败");
    expect_parse_failure("steady_hno_el_print.inp", text, "EL PRINT");
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", harmonic_no_base,
                     amplitude, harmonic_no_freq, step_yes_amp) <
                (int)sizeof(text),
            "构造 HARMONIC=YES 振幅拒绝输入失败");
    expect_parse_failure("steady_hno_yes_amp.inp", text, "不支持振幅");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", harmonic_no_base,
                     missing_previous) < (int)sizeof(text),
            "构造缺前步 HARMONIC=NO 输入失败");
    expect_parse_failure("steady_hno_missing_prev.inp", text,
                         "需要前一个");
}
