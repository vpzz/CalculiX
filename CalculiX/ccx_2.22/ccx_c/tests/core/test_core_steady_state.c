#include "test_core_common.h"

/*
 * 单自由度弹簧-质量模型及频率存储步基础文本，用于稳态频响解析测试。
 */
static const char *const steady_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n"
    "1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n"
    "2,1\n"
    "*SPRING,ELSET=ES\n"
    "1\n1000.\n"
    "*MASS,ELSET=EM\n"
    "1.\n"
    "*BOUNDARY\n"
    "1,2,3\n";

/*
 * 频率存储分析步文本。
 */
static const char *const steady_freq_step =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查 *STEADY STATE DYNAMICS、*MODAL DAMPING 和稳态输出积极解析路径。
 */
void test_steady_state_parser_positive(void)
{
    static const char *const step_rayleigh =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=YES\n"
        "10.,20.,5,2.\n"
        "*CLOAD\n"
        "1,1,2.\n"
        "*MODAL DAMPING,RAYLEIGH\n"
        ",,50.,0.5\n"
        "*NODE PRINT,NSET=NALL\n"
        "U,ROT,RF\n"
        "*EL PRINT,ELSET=ES\n"
        "S,E\n"
        "*END STEP\n";
    static const char *const step_direct =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "5.,15.\n"
        "*CLOAD,AMPLITUDE=FREQAMP\n"
        "1,1,1.\n"
        "*MODAL DAMPING,MODAL=DIRECT\n"
        "1,2,0.02\n"
        "3,0.05\n"
        "*END STEP\n";
    static const char *const step_two_fields =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "1.,2.,4\n"
        "*MODAL DAMPING\n"
        "1,0.01\n"
        "*NODE PRINT\n"
        "U\n"
        "*END STEP\n";
    static const char *const s4_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\n1,S1\n"
        "*BOUNDARY\nNALL,1,2\n";
    static const char *const s4_steady =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,2.\n"
        "*DSLOAD\nTOP,P,2.\n"
        "*DLOAD\n1,P,1.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_base,
                     steady_freq_step, step_rayleigh) < (int)sizeof(text),
            "构造稳态频响 Rayleigh 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_parse_rayleigh.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_steady_state == 1 && spec.previous_frequency_storage == 1 &&
              spec.step_count == 2,
          "第二步应解析为 *STEADY STATE DYNAMICS 并记录前频率存储步");
    CHECK(fabs(spec.steady_state_frequency_lower - 10.0) < 1.0e-12 &&
              fabs(spec.steady_state_frequency_upper - 20.0) < 1.0e-12 &&
              spec.steady_state_frequency_points == 5 &&
              fabs(spec.steady_state_bias - 2.0) < 1.0e-12,
          "稳态频响频率范围、点数和 bias 应正确保存");
    CHECK(spec.modal_damping_defined == 1 &&
              spec.modal_damping_rayleigh == 1 &&
              fabs(spec.modal_damping_alpha - 50.0) < 1.0e-12 &&
              fabs(spec.modal_damping_beta - 0.5) < 1.0e-12,
          "*MODAL DAMPING,RAYLEIGH 应保存 α、β");
    CHECK(model.load_count == 1 &&
              fabs(model.loads[0].value - 2.0) < 1.0e-12 &&
              model.loads[0].dof == 1,
          "稳态频响步 *CLOAD 应保存谐波载荷幅值");
    CHECK(spec.node_print_u && spec.node_print_rot && spec.node_print_rf &&
              spec.el_print_s && spec.el_print_e,
          "稳态频响应接受 U/ROT/RF 与 S/E 打印请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*AMPLITUDE,NAME=FREQAMP\n0.,1.,10.,2.\n%s%s",
                     steady_base, steady_freq_step, step_direct) <
                (int)sizeof(text),
            "构造稳态频响直接模态阻尼输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_parse_direct.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_state_frequency_points == 20 &&
              fabs(spec.steady_state_bias - 3.0) < 1.0e-12,
          "缺省数据点数和 bias 应为 20 和 3");
    CHECK(spec.modal_damping_defined && !spec.modal_damping_rayleigh &&
              spec.modal_damping_range_count == 2 &&
              spec.modal_damping_ranges[0].low_mode == 1 &&
              spec.modal_damping_ranges[0].high_mode == 2 &&
              fabs(spec.modal_damping_ranges[0].zeta - 0.02) < 1.0e-12 &&
              spec.modal_damping_ranges[1].low_mode == 3 &&
              spec.modal_damping_ranges[1].high_mode == 3 &&
              fabs(spec.modal_damping_ranges[1].zeta - 0.05) < 1.0e-12,
          "直接模态阻尼应保存模态范围与阻尼比");
    CHECK(model.amplitude_count == 1 && model.load_count == 1 &&
              model.loads[0].amplitude_index == 0,
          "稳态频响 *CLOAD 应关联 *AMPLITUDE");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_base,
                     steady_freq_step, step_two_fields) < (int)sizeof(text),
            "构造两字段模态阻尼输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_parse_two_fields.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_damping_range_count == 1 &&
              spec.modal_damping_ranges[0].low_mode == 1 &&
              spec.modal_damping_ranges[0].high_mode == 1 &&
              fabs(spec.modal_damping_ranges[0].zeta - 0.01) < 1.0e-12 &&
              spec.steady_state_frequency_points == 4 &&
              fabs(spec.steady_state_bias - 3.0) < 1.0e-12,
          "两字段模态阻尼应把终止模态号默认为起始模态号");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", s4_base, s4_steady) <
                (int)sizeof(text),
            "构造稳态频响 DSLOAD/DLOAD 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_parse_dsload.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_steady_state && model.dload_count == 2,
          "稳态频响应接受 *DSLOAD 和 *DLOAD 压力载荷");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *STEADY STATE DYNAMICS 的步结构、数据行、选项和输出分量错误边界。
 */
void test_steady_state_parser_errors(void)
{
    static const char *const missing_previous =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const previous_no_storage =
        "*STEP\n*FREQUENCY,STORAGE=NO\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const previous_static =
        "*STEP\n*STATIC\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const duplicate_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const missing_data =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n*END STEP\n";
    static const char *const duplicate_data =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n10.,20.\n*END STEP\n";
    static const char *const one_field =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.\n*END STEP\n";
    static const char *const five_fields =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.,3,2.,1.\n*END STEP\n";
    static const char *const zero_lower =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.,20.\n*END STEP\n";
    static const char *const negative_lower =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n-1.,20.\n*END STEP\n";
    static const char *const zero_upper =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,0.\n*END STEP\n";
    static const char *const reversed_range =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n20.,10.\n*END STEP\n";
    static const char *const nan_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\nnan,20.\n*END STEP\n";
    static const char *const inf_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,inf\n*END STEP\n";
    static const char *const bad_points =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.,1\n*END STEP\n";
    static const char *const noninteger_points =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.,2.5\n*END STEP\n";
    static const char *const bad_bias =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.,3,0.5\n*END STEP\n";
    static const char *const harmonic_no =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n10.,20.\n*END STEP\n";
    static const char *const harmonic_bad =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=MAYBE\n10.,20.\n*END STEP\n";
    static const char *const harmonic_empty =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC\n10.,20.\n*END STEP\n";
    static const char *const solver_option =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS,SOLVER=SPOOLES\n10.,20.\n*END STEP\n";
    static const char *const inc_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP,INC=2\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const nlgeom_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP,NLGEOM\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const node_in_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE\n9,0,0,0\n*END STEP\n";
    static const char *const bad_node_print =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE PRINT\nNT\n*END STEP\n";
    static const char *const bad_node_print_v =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE PRINT\nV\n*END STEP\n";
    static const char *const bad_el_print =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL PRINT\nPEEQ\n*END STEP\n";
    static const char *const bad_el_print_cent =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL PRINT\nCENT\n*END STEP\n";
    static const char *const bad_el_print_coord =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL PRINT\nCOORD\n*END STEP\n";
    static const char *const node_file =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nU\n*END STEP\n";
    static const char *const el_file =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nS\n*END STEP\n";
    static const char *const print_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE PRINT,FREQUENCY=1\nU\n*END STEP\n";
    static const char *const nonzero_freq_load =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD\n1,1,1.\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    char text[4096];
    int i;
    struct {
        const char *name;
        const char *step;
        const char *needle;
    } cases[] = {
        {"steady_missing_previous.inp", missing_previous,
         "FREQUENCY,STORAGE=YES"},
        {"steady_previous_no_storage.inp", previous_no_storage,
         "FREQUENCY,STORAGE=YES"},
        {"steady_previous_static.inp", previous_static, "静力预载"},
        {"steady_duplicate_step.inp", duplicate_step, "重复定义"},
        {"steady_missing_data.inp", missing_data, "一行数据"},
        {"steady_duplicate_data.inp", duplicate_data, "最多允许一行"},
        {"steady_one_field.inp", one_field, "2 到 4"},
        {"steady_five_fields.inp", five_fields, "2 到 4"},
        {"steady_zero_lower.inp", zero_lower, "下界"},
        {"steady_negative_lower.inp", negative_lower, "下界"},
        {"steady_zero_upper.inp", zero_upper, "上界"},
        {"steady_reversed_range.inp", reversed_range, "不能小于"},
        {"steady_nan_frequency.inp", nan_frequency, "有限数"},
        {"steady_inf_frequency.inp", inf_frequency, "有限数"},
        {"steady_bad_points.inp", bad_points, "数据点数"},
        {"steady_noninteger_points.inp", noninteger_points, "数据点数"},
        {"steady_bad_bias.inp", bad_bias, "bias"},
        {"steady_harmonic_no.inp", harmonic_no, "HARMONIC=NO"},
        {"steady_harmonic_bad.inp", harmonic_bad, "HARMONIC"},
        {"steady_harmonic_empty.inp", harmonic_empty, "HARMONIC"},
        {"steady_solver_option.inp", solver_option, "不支持"},
        {"steady_inc_step.inp", inc_step, "STEP,INC"},
        {"steady_nlgeom_step.inp", nlgeom_step, "几何非线性"},
        {"steady_node_in_step.inp", node_in_step, "STEP 之前"},
        {"steady_bad_node_print.inp", bad_node_print, "NT"},
        {"steady_bad_node_print_v.inp", bad_node_print_v, "V"},
        {"steady_bad_el_print.inp", bad_el_print, "PEEQ"},
        {"steady_bad_el_print_cent.inp", bad_el_print_cent, "CENT"},
        {"steady_bad_el_print_coord.inp", bad_el_print_coord, "COORD"},
        {"steady_node_file.inp", node_file, "NODE FILE"},
        {"steady_el_file.inp", el_file, "EL FILE"},
        {"steady_print_frequency.inp", print_frequency, "FREQUENCY"},
        {"steady_nonzero_freq_load.inp", nonzero_freq_load, "CLOAD"}
    };

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_base,
                         cases[i].step) < (int)sizeof(text),
                "构造稳态频响错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
}

/*
 * 检查 *DAMPING,STRUCTURAL 的解析正例、组合、重复更新语义、零值边界，
 * 以及空/非数值/负数/非有限/未知选项/步内位置和非稳态分析步错误边界。
 */
void test_structural_damping_parser(void)
{
    static const char *const steady_step =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n*END STEP\n";
    static const char *const dynamic_step =
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const static_step =
        "*STEP\n*STATIC\n1.,1.\n*END STEP\n";
    static const char *const freq_only_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const freq_modal_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    struct {
        const char *name;
        const char *pre;
        const char *step;
        const char *needle;
    } cases[] = {
        {"struct_damping_option_empty.inp", "*DAMPING,STRUCTURAL\n",
         steady_step, "STRUCTURAL"},
        {"struct_damping_value_empty.inp", "*DAMPING,STRUCTURAL=\n",
         steady_step, "名称=值"},
        {"struct_damping_text.inp", "*DAMPING,STRUCTURAL=abc\n",
         steady_step, "STRUCTURAL"},
        {"struct_damping_negative.inp", "*DAMPING,STRUCTURAL=-0.01\n",
         steady_step, "非负"},
        {"struct_damping_nan.inp", "*DAMPING,STRUCTURAL=nan\n",
         steady_step, "非负"},
        {"struct_damping_inf.inp", "*DAMPING,STRUCTURAL=inf\n",
         steady_step, "非负"},
        {"struct_damping_unknown_option.inp",
         "*DAMPING,STRUCTURAL=0.03,FOO=1\n", steady_step, "FOO"},
        {"struct_damping_no_option.inp", "*DAMPING\n", steady_step,
         "需要"},
        {"struct_damping_inside_step.inp", "",
         "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
         "*DAMPING,STRUCTURAL=0.03\n*END STEP\n", "STEP 之前"},
        {"struct_damping_dynamic.inp", "*DAMPING,STRUCTURAL=0.02\n",
         dynamic_step, "STRUCTURAL"},
        {"struct_damping_alpha_dynamic.inp",
         "*DAMPING,ALPHA=1.,STRUCTURAL=0.02\n", dynamic_step,
         "STRUCTURAL"},
        {"struct_damping_freq_only.inp", "*DAMPING,STRUCTURAL=0.02\n",
         freq_only_step, "STRUCTURAL"},
        {"struct_damping_static.inp", "*DAMPING,STRUCTURAL=0.02\n",
         static_step, "STRUCTURAL"},
        {"struct_damping_modal_dynamic.inp",
         "*DAMPING,STRUCTURAL=0.02\n", freq_modal_step, "STRUCTURAL"}
    };
    size_t i;

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.03\n%s%s", steady_base,
                     steady_freq_step, steady_step) < (int)sizeof(text),
            "构造结构阻尼解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("struct_damping_only.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.structural_damping_defined == 1 &&
              fabs(spec.structural_damping - 0.03) < 1.0e-12 &&
              spec.rayleigh_damping_defined == 0 &&
              spec.rayleigh_alpha == 0.0 && spec.rayleigh_beta == 0.0,
          "*DAMPING,STRUCTURAL 应保存结构阻尼且不设置 Rayleigh 标记");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.04\n%s%s",
                     steady_base, steady_freq_step, steady_step) <
                (int)sizeof(text),
            "构造结构阻尼与 Rayleigh 组合解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("struct_damping_combined.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.rayleigh_damping_defined == 1 &&
              spec.structural_damping_defined == 1 &&
              fabs(spec.rayleigh_alpha - 2.0) < 1.0e-12 &&
              fabs(spec.rayleigh_beta - 0.001) < 1.0e-12 &&
              fabs(spec.structural_damping - 0.04) < 1.0e-12,
          "*DAMPING 应同时保存 ALPHA/BETA 与 STRUCTURAL");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,ALPHA=1.\n"
                     "*DAMPING,STRUCTURAL=0.02\n"
                     "*DAMPING,BETA=0.1,STRUCTURAL=0.03\n%s%s",
                     steady_base, steady_freq_step, steady_step) <
                (int)sizeof(text),
            "构造重复 *DAMPING 解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("struct_damping_repeat.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.rayleigh_damping_defined == 1 &&
              spec.structural_damping_defined == 1 &&
              fabs(spec.rayleigh_alpha - 1.0) < 1.0e-12 &&
              fabs(spec.rayleigh_beta - 0.1) < 1.0e-12 &&
              fabs(spec.structural_damping - 0.03) < 1.0e-12,
          "重复 *DAMPING 调用应保留未给选项并更新 STRUCTURAL");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.\n%s%s", steady_base,
                     steady_freq_step, steady_step) < (int)sizeof(text),
            "构造零结构阻尼解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("struct_damping_zero.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.structural_damping_defined == 1 &&
              spec.structural_damping == 0.0 &&
              spec.rayleigh_damping_defined == 0,
          "*DAMPING,STRUCTURAL=0 应接受并保存零结构阻尼");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.03\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                     "*MODAL DAMPING,RAYLEIGH\n,,2.,0.\n*END STEP\n",
                     steady_base, steady_freq_step) < (int)sizeof(text),
            "构造结构阻尼与模态阻尼共存解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("struct_damping_modal_coexist.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.structural_damping_defined == 1 &&
              spec.modal_damping_defined == 1,
          "稳态步应允许全局结构阻尼与 *MODAL DAMPING 同时出现供后者覆盖");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_base,
                         cases[i].pre, cases[i].step) < (int)sizeof(text),
                "构造结构阻尼错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
}

/*
 * 检查 *MODAL DAMPING 的选项、数据行、重复定义、范围和拓扑错误边界。
 */
void test_modal_damping_parser_errors(void)
{
    static const char *const base_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n";
    static const char *const outside_step =
        "*MODAL DAMPING\n1,0.02\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const static_step =
        "*STEP\n*STATIC\n*MODAL DAMPING\n1,0.02\n*END STEP\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*MODAL DAMPING\n1,0.02\n"
        "*END STEP\n";
    static const char *const unknown_option =
        "*MODAL DAMPING,STRUCTURAL\n1,0.02\n";
    static const char *const both_options =
        "*MODAL DAMPING,RAYLEIGH,MODAL=DIRECT\n,,1.,0.\n";
    static const char *const bad_modal =
        "*MODAL DAMPING,MODAL=FOO\n1,0.02\n";
    static const char *const rayleigh_value =
        "*MODAL DAMPING,RAYLEIGH=YES\n,,1.,0.\n";
    static const char *const rayleigh_three =
        "*MODAL DAMPING,RAYLEIGH\n,1.,0.\n";
    static const char *const rayleigh_five =
        "*MODAL DAMPING,RAYLEIGH\n,,1.,0.,1.\n";
    static const char *const rayleigh_negative =
        "*MODAL DAMPING,RAYLEIGH\n,, -1.,0.\n";
    static const char *const rayleigh_nan =
        "*MODAL DAMPING,RAYLEIGH\n,,nan,0.\n";
    static const char *const rayleigh_missing =
        "*MODAL DAMPING,RAYLEIGH\n*END STEP\n";
    static const char *const rayleigh_duplicate =
        "*MODAL DAMPING,RAYLEIGH\n,,1.,0.\n,,1.,0.\n";
    static const char *const direct_missing =
        "*MODAL DAMPING\n*END STEP\n";
    static const char *const direct_one =
        "*MODAL DAMPING\n1\n";
    static const char *const direct_four =
        "*MODAL DAMPING\n1,2,0.02,1.\n";
    static const char *const direct_zero =
        "*MODAL DAMPING\n0,0.02\n";
    static const char *const direct_noninteger =
        "*MODAL DAMPING\n1.5,0.02\n";
    static const char *const direct_reversed =
        "*MODAL DAMPING\n3,2,0.02\n";
    static const char *const direct_negative_zeta =
        "*MODAL DAMPING\n1,-0.02\n";
    static const char *const direct_nan_zeta =
        "*MODAL DAMPING\n1,nan\n";
    static const char *const direct_overlap =
        "*MODAL DAMPING\n1,2,0.02\n2,3,0.03\n";
    static const char *const duplicate_keyword =
        "*MODAL DAMPING\n1,0.02\n*MODAL DAMPING\n2,0.03\n";
    char text[4096];
    struct {
        const char *name;
        const char *body;
        const char *needle;
        int append_end;
    } cases[] = {
        {"modal_damping_outside.inp", outside_step, "未支持", 0},
        {"modal_damping_static.inp", static_step, "未支持", 0},
        {"modal_damping_freq.inp", freq_step, "未支持", 0},
        {"modal_damping_unknown.inp", unknown_option, "不支持", 1},
        {"modal_damping_both.inp", both_options, "互斥", 1},
        {"modal_damping_bad_modal.inp", bad_modal, "MODAL", 1},
        {"modal_damping_rayleigh_value.inp", rayleigh_value,
         "不接受取值", 1},
        {"modal_damping_rayleigh_three.inp", rayleigh_three, "4 个", 1},
        {"modal_damping_rayleigh_five.inp", rayleigh_five, "字段过多", 1},
        {"modal_damping_rayleigh_negative.inp", rayleigh_negative,
         "非负有限数", 1},
        {"modal_damping_rayleigh_nan.inp", rayleigh_nan, "非负有限数", 1},
        {"modal_damping_rayleigh_missing.inp", rayleigh_missing,
         "一行数据", 1},
        {"modal_damping_rayleigh_duplicate.inp", rayleigh_duplicate,
         "只能有一行", 1},
        {"modal_damping_direct_missing.inp", direct_missing, "缺少", 1},
        {"modal_damping_direct_one.inp", direct_one, "2 到 3", 1},
        {"modal_damping_direct_four.inp", direct_four, "2 到 3", 1},
        {"modal_damping_direct_zero.inp", direct_zero, "正整数", 1},
        {"modal_damping_direct_noninteger.inp", direct_noninteger,
         "正整数", 1},
        {"modal_damping_direct_reversed.inp", direct_reversed, "范围", 1},
        {"modal_damping_direct_negative_zeta.inp", direct_negative_zeta,
         "非负有限数", 1},
        {"modal_damping_direct_nan_zeta.inp", direct_nan_zeta,
         "有限数", 1},
        {"modal_damping_direct_overlap.inp", direct_overlap,
         "重复或重叠", 1},
        {"modal_damping_duplicate_keyword.inp", duplicate_keyword,
         "重复定义", 1}
    };
    int i;

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        if (cases[i].append_end) {
            REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", steady_base,
                             base_step, cases[i].body, "*END STEP\n") <
                        (int)sizeof(text),
                    "构造模态阻尼错误输入失败");
        } else {
            REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_base,
                             cases[i].body) < (int)sizeof(text),
                    "构造模态阻尼错误输入失败");
        }
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
}
