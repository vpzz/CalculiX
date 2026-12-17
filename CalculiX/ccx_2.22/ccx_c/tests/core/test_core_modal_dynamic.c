#include "test_core_common.h"

/*
 * 检查 *FREQUENCY,STORAGE 与 *MODAL DYNAMIC 的解析、两分析步控制、
 * 载荷/振幅/初始条件/输出请求接受以及选项、数据行和步结构错误边界。
 */
void test_modal_dynamic_parser(void)
{
    static const char *const base =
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
    static const char *const two_step =
        "*STEP\n"
        "*FREQUENCY,STORAGE=YES\n"
        "2\n"
        "*END STEP\n"
        "*STEP,INC=5\n"
        "*MODAL DYNAMIC,DIRECT\n"
        "0.1,1.\n"
        "*CLOAD\n"
        "1,1,2.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\n"
        "U,V,RF\n"
        "*NODE FILE,FREQUENCY=1\n"
        "U,V\n"
        "*EL FILE\n"
        "S,E,ENER\n"
        "*END STEP\n";
    static const char *const frequency_no_storage =
        "*STEP\n*FREQUENCY,STORAGE=NO\n1\n*END STEP\n";
    static const char *const frequency_default =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const frequency_storage_single =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const amplitude_total =
        "*AMPLITUDE,NAME=A1,TIME=TOTAL TIME\n0.,0.,1.,1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
        "*CLOAD,AMPLITUDE=A1\n1,1,1.\n*END STEP\n";
    static const char *const initial_condition =
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n1,1,0.01\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const output_reset =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=2\nU\n"
        "*EL PRINT,ELSET=ES,FREQUENCY=3\nS\n"
        "*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const direct_yes =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,DIRECT=YES\n0.1,1.\n*END STEP\n";
    static const char *const missing_previous =
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const previous_no_storage =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const previous_static =
        "*STEP\n*STATIC\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const wrong_second_static =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const wrong_second_dynamic =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const wrong_second_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const wrong_second_buckle =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*BUCKLE\n1\n*CLOAD\n1,1,1.\n*END STEP\n";
    static const char *const first_step_load =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*CLOAD\n1,1,1.\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const outer_direct_no =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n0.1,1.\n*END STEP\n";
    static const char *const bad_option =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,SOLVER=SPOOLES\n0.1,1.\n*END STEP\n";
    static const char *const unsupported_storage =
        "*STEP\n*FREQUENCY,STORAGE=MAYBE\n1\n*END STEP\n";
    static const char *const frequency_bad_option =
        "*STEP\n*FREQUENCY,FOO=YES\n1\n*END STEP\n";
    static const char *const modal_damping =
        "*MODAL DAMPING\n1,0.02\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const modal_outside_step =
        "*MODAL DYNAMIC\n0.1,1.\n";
    static const char *const one_field =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1\n*END STEP\n";
    static const char *const five_fields =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.,0.,1.,0.\n*END STEP\n";
    static const char *const negative_initial =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n-0.1,1.\n*END STEP\n";
    static const char *const zero_period =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,0.\n*END STEP\n";
    static const char *const initial_over_period =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n2.,1.\n*END STEP\n";
    static const char *const reversed_minmax =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.,0.5,0.2\n*END STEP\n";
    static const char *const duplicate_data =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n0.2,1.\n*END STEP\n";
    static const char *const missing_data =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n*END STEP\n";
    static const char *const node_in_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
        "*NODE\n2,0,0,0\n*END STEP\n";
    static const char *const material_in_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
        "*MATERIAL,NAME=X\n*END STEP\n";
    static const char *const nlgeom_previous =
        "*STEP,NLGEOM\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, two_step) <
                (int)sizeof(text),
            "构造模态动力两步输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_parse_two_step.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_modal_dynamic == 1 && spec.has_frequency == 0 &&
              spec.previous_frequency_storage == 1,
          "第二步应解析为 *MODAL DYNAMIC 并记录前一频率存储步");
    CHECK(spec.eigen_count == 2 && spec.step_max_increments == 5,
          "应保留频率模态请求数并接受 *STEP,INC 上限");
    CHECK(fabs(spec.modal_dynamic_initial_increment - 0.1) < 1.0e-12 &&
              fabs(spec.modal_dynamic_time_period - 1.0) < 1.0e-12 &&
              spec.modal_dynamic_direct == 1,
          "模态动力时间参数与 DIRECT 标记应正确保存");
    CHECK(spec.node_print_u && spec.node_print_v && spec.node_print_rf &&
              spec.node_print_frequency == 1.0,
          "模态动力步应接受 U/V/RF 节点打印请求");
    CHECK(spec.node_file_u && spec.node_file_v && spec.el_file_s &&
              spec.el_file_e && spec.el_file_ener,
          "模态动力步应接受 U/V 文件输出与 S/E/ENER 单元文件输出");
    CHECK(model.load_count == 1 && spec.step_count == 2,
          "模态动力步集中力与两步计数应正确");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        struct {
            const char *name;
            const char *step;
            int expected_storage;
        } cases[3] = {
            {"modal_storage_no.inp", frequency_no_storage, 0},
            {"modal_storage_default.inp", frequency_default, 0},
            {"modal_storage_single.inp", frequency_storage_single, 1}
        };
        size_t i;

        for (i = 0; i < 3; ++i) {
            REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                             cases[i].step) < (int)sizeof(text),
                    "构造频率存储选项输入失败");
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            status = parse_text_case(cases[i].name, text, &model, &spec,
                                     &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(spec.has_frequency == 1 &&
                      spec.frequency_storage ==
                          cases[i].expected_storage,
                  "*FREQUENCY 的 STORAGE=YES/NO/缺省应正确保存");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, amplitude_total) <
                (int)sizeof(text),
            "构造模态动力振幅输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_parse_amplitude.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.amplitude_count == 1 &&
              model.amplitudes[0].total_time == 1 &&
              model.load_count == 1 &&
              model.loads[0].amplitude_index == 0,
          "模态动力 *CLOAD 应关联 TIME=TOTAL TIME 振幅");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, initial_condition) <
                (int)sizeof(text),
            "构造模态动力初始条件输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_parse_initial.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.initial_displacement_count == 1,
          "模态动力应接受初始位移条件");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, output_reset) <
                (int)sizeof(text),
            "构造第二分析步输出复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_parse_reset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.node_print_u && !spec.el_print_s &&
              spec.node_print_frequency == 1.0 &&
              spec.el_print_frequency == 1.0 &&
              spec.node_print_nset[0] == '\0' &&
              spec.el_print_elset[0] == '\0',
          "第二模态动力步开始应复位前一频率步打印请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, direct_yes) <
                (int)sizeof(text),
            "构造 DIRECT=YES 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_parse_direct_yes.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_dynamic_direct == 1,
          "*MODAL DYNAMIC,DIRECT=YES 应接受固定步长选项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const direct_damping_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*MODAL DAMPING\n1,2,0.03\n3,0.05\n*END STEP\n";
        static const char *const rayleigh_damping_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*MODAL DAMPING,RAYLEIGH\n,,2.,0.5\n*END STEP\n";

        REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                         direct_damping_step) < (int)sizeof(text),
                "构造模态动力直接模态阻尼输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("modal_parse_direct_damping.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.modal_damping_defined == 1 &&
                  spec.modal_damping_rayleigh == 0 &&
                  spec.modal_damping_range_count == 2 &&
                  spec.modal_damping_ranges[0].low_mode == 1 &&
                  spec.modal_damping_ranges[0].high_mode == 2 &&
                  fabs(spec.modal_damping_ranges[0].zeta - 0.03) < 1.0e-12 &&
                  spec.modal_damping_ranges[1].low_mode == 3 &&
                  spec.modal_damping_ranges[1].high_mode == 3 &&
                  fabs(spec.modal_damping_ranges[1].zeta - 0.05) < 1.0e-12,
              "模态动力步应接受 *MODAL DAMPING 直接模态阻尼区间");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                         rayleigh_damping_step) < (int)sizeof(text),
                "构造模态动力 Rayleigh 模态阻尼输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("modal_parse_rayleigh_damping.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.modal_damping_defined == 1 &&
                  spec.modal_damping_rayleigh == 1 &&
                  fabs(spec.modal_damping_alpha - 2.0) < 1.0e-12 &&
                  fabs(spec.modal_damping_beta - 0.5) < 1.0e-12,
              "模态动力步应接受 *MODAL DAMPING,RAYLEIGH 的 α、β");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        static const char *const damping_overlap_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*MODAL DAMPING\n1,2,0.02\n2,3,0.03\n*END STEP\n";
        static const char *const damping_duplicate_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*MODAL DAMPING,RAYLEIGH\n,,1.,0.\n"
            "*MODAL DAMPING\n1,0.02\n*END STEP\n";
        static const char *const damping_missing_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*MODAL DAMPING,RAYLEIGH\n*END STEP\n";

        snprintf(text, sizeof(text), "%s%s", base, damping_overlap_step);
        expect_parse_failure("modal_damping_overlap_step.inp", text,
                             "重复或重叠");
        snprintf(text, sizeof(text), "%s%s", base, damping_duplicate_step);
        expect_parse_failure("modal_damping_duplicate_step.inp", text,
                             "重复定义");
        snprintf(text, sizeof(text), "%s%s", base, damping_missing_step);
        expect_parse_failure("modal_damping_missing_step.inp", text,
                             "一行数据");
    }

    snprintf(text, sizeof(text), "%s%s", base, missing_previous);
    expect_parse_failure("modal_missing_previous.inp", text,
                         "FREQUENCY,STORAGE=YES");
    snprintf(text, sizeof(text), "%s%s", base, previous_no_storage);
    expect_parse_failure("modal_previous_no_storage.inp", text,
                         "FREQUENCY,STORAGE=YES");
    snprintf(text, sizeof(text), "%s%s", base, previous_static);
    expect_parse_failure("modal_previous_static.inp", text,
                         "FREQUENCY,STORAGE=YES");
    snprintf(text, sizeof(text), "%s%s", base, wrong_second_static);
    expect_parse_failure("modal_wrong_second_static.inp", text,
                         "只允许 *MODAL DYNAMIC");
    snprintf(text, sizeof(text), "%s%s", base, wrong_second_dynamic);
    expect_parse_failure("modal_wrong_second_dynamic.inp", text,
                         "只允许 *MODAL DYNAMIC");
    snprintf(text, sizeof(text), "%s%s", base, wrong_second_frequency);
    expect_parse_failure("modal_wrong_second_frequency.inp", text,
                         "只允许 *MODAL DYNAMIC");
    snprintf(text, sizeof(text), "%s%s", base, wrong_second_buckle);
    expect_parse_failure("modal_wrong_second_buckle.inp", text,
                         "只允许 *MODAL DYNAMIC");
    snprintf(text, sizeof(text), "%s%s", base, first_step_load);
    expect_parse_failure("modal_first_step_load.inp", text, "CLOAD");
    snprintf(text, sizeof(text), "%s%s", base, outer_direct_no);
    {
        CcxModel direct_model;
        CcxAnalysisSpec direct_spec;
        CcxError direct_error;

        ccx_error_init(&direct_error);
        ccx_model_init(&direct_model);
        ccx_analysis_spec_init(&direct_spec);
        status = parse_text_case("modal_direct_no.inp", text, &direct_model,
                                 &direct_spec, &direct_error);
        CHECK(status == CCX_OK, direct_error.message);
        CHECK(direct_spec.modal_dynamic_direct == 0 &&
                  fabs(direct_spec.modal_dynamic_deltmx - 1.0e30) < 1.0e29,
              "DIRECT=NO 应启用自适应步长并保存缺省 DELTMX");
        ccx_analysis_spec_free(&direct_spec);
        ccx_model_free(&direct_model);
    }
    snprintf(text, sizeof(text), "%s%s", base, bad_option);
    expect_parse_failure("modal_bad_option.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s%s", base, unsupported_storage);
    expect_parse_failure("modal_bad_storage.inp", text, "STORAGE");
    snprintf(text, sizeof(text), "%s%s", base, frequency_bad_option);
    expect_parse_failure("modal_frequency_bad_option.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s%s", base, modal_damping);
    expect_parse_failure("modal_damping_keyword.inp", text, "未支持");
    snprintf(text, sizeof(text), "%s%s", base, modal_outside_step);
    expect_parse_failure("modal_outside_step.inp", text, "STEP");
    snprintf(text, sizeof(text), "%s%s", base, one_field);
    expect_parse_failure("modal_one_field.inp", text, "2 到 4");
    snprintf(text, sizeof(text), "%s%s", base, five_fields);
    expect_parse_failure("modal_five_fields.inp", text, "2 到 4");
    snprintf(text, sizeof(text), "%s%s", base, negative_initial);
    expect_parse_failure("modal_negative_initial.inp", text, "初始增量");
    snprintf(text, sizeof(text), "%s%s", base, zero_period);
    expect_parse_failure("modal_zero_period.inp", text, "总时间");
    snprintf(text, sizeof(text), "%s%s", base, initial_over_period);
    expect_parse_failure("modal_initial_over_period.inp", text,
                         "不能大于");
    snprintf(text, sizeof(text), "%s%s", base, reversed_minmax);
    expect_parse_failure("modal_reversed_minmax.inp", text, "最小增量");
    snprintf(text, sizeof(text), "%s%s", base, duplicate_data);
    expect_parse_failure("modal_duplicate_data.inp", text, "最多允许一行");
    snprintf(text, sizeof(text), "%s%s", base, missing_data);
    expect_parse_failure("modal_missing_data.inp", text,
                         "需要且只能有一行数据");
    snprintf(text, sizeof(text), "%s%s", base, node_in_step);
    expect_parse_failure("modal_node_in_step.inp", text, "STEP 之前");
    snprintf(text, sizeof(text), "%s%s", base, material_in_step);
    expect_parse_failure("modal_material_in_step.inp", text, "STEP 之前");
    snprintf(text, sizeof(text), "%s%s", base, nlgeom_previous);
    expect_parse_failure("modal_nlgeom_previous.inp", text, "几何非线性");

    {
        static const char *const el_totals_ok =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC,SOLVER=ITERATIVE SCALING\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,FREQUENCY=2,TOTALS=ONLY\n"
            "ELSE,ELKE,EVOL\n*END STEP\n";
        static const char *const cholesky_ok =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC,SOLVER=ITERATIVE CHOLESKY\n0.1,1.\n"
            "*END STEP\n";
        static const char *const totals_yes =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,TOTALS=YES\nELSE,ELKE,EVOL\n*END STEP\n";
        static const char *const totals_yes_static =
            "*STEP\n*STATIC\n*EL PRINT,ELSET=ES,TOTALS=YES\n"
            "ELSE\n*END STEP\n";
        static const char *const totals_yes_mixed =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,TOTALS=YES\nS,ELSE\n*END STEP\n";
        static const char *const totals_invalid =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,TOTALS=MAYBE\nELSE\n*END STEP\n";
        static const char *const totals_empty =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,TOTALS\nELSE\n*END STEP\n";
        static const char *const totals_duplicate =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES,TOTALS=ONLY,TOTALS=ONLY\n"
            "ELSE\n*END STEP\n";
        static const char *const label_without_totals =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*EL PRINT,ELSET=ES\nELSE,ELKE,EVOL\n*END STEP\n";
        static const char *const static_label =
            "*STEP\n*STATIC\n*EL PRINT,ELSET=ES\nELSE\n*END STEP\n";
        static const char *const static_totals =
            "*STEP\n*STATIC\n*EL PRINT,ELSET=ES,TOTALS=ONLY\n"
            "ELSE\n*END STEP\n";
        static const char *const solver_bad =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC,SOLVER=ITERATIVE FOO\n"
            "0.1,1.\n*END STEP\n";
        static const char *const solver_empty =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC,SOLVER\n0.1,1.\n*END STEP\n";

        REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                         el_totals_ok) < (int)sizeof(text),
                "构造模态动力总能量解析输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("modal_el_totals.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.el_print_totals == 2 && spec.el_print_else &&
                  spec.el_print_elke && spec.el_print_evol &&
                  spec.el_print_frequency == 2.0 &&
                  strcmp(spec.el_print_elset, "ES") == 0,
              "*EL PRINT,TOTALS=ONLY 与 ELSE/ELKE/EVOL 应正确保存");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(text, sizeof(text), "%s%s", base, cholesky_ok);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("modal_solver_cholesky.inp", text, &model,
                                 &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.has_modal_dynamic == 1,
              "*MODAL DYNAMIC 应接受 SOLVER=ITERATIVE CHOLESKY");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(text, sizeof(text), "%s%s", base, totals_yes);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("modal_totals_yes.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.el_print_totals == 1 && spec.el_print_else &&
                  spec.el_print_elke && spec.el_print_evol,
              "*EL PRINT,TOTALS=YES 与 ELSE/ELKE/EVOL 应正确保存");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        snprintf(text, sizeof(text), "%s%s", base, totals_yes_static);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("static_totals_yes.inp", text, &model,
                                 &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.el_print_totals == 1 && spec.el_print_else,
              "静力 *EL PRINT,TOTALS=YES 应允许 ELSE 总量请求");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        snprintf(text, sizeof(text), "%s%s", base, totals_yes_mixed);
        expect_parse_failure("modal_totals_yes_mixed.inp", text,
                             "ELSE/ELKE/EVOL");
        snprintf(text, sizeof(text), "%s%s", base, totals_invalid);
        expect_parse_failure("modal_totals_invalid.inp", text, "YES 或 ONLY");
        snprintf(text, sizeof(text), "%s%s", base, totals_empty);
        expect_parse_failure("modal_totals_empty.inp", text, "不能为空");
        snprintf(text, sizeof(text), "%s%s", base, totals_duplicate);
        expect_parse_failure("modal_totals_duplicate.inp", text, "重复");
        snprintf(text, sizeof(text), "%s%s", base, label_without_totals);
        expect_parse_failure("modal_label_no_totals.inp", text, "TOTALS=YES");
        snprintf(text, sizeof(text), "%s%s", base, static_label);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("static_el_label.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.el_print_else && spec.el_print_totals == 0,
              "静力 *EL PRINT,ELSE 应解析为非总计逐单元输出");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        snprintf(text, sizeof(text), "%s%s", base, static_totals);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("static_el_totals.inp", text, &model,
                                 &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.el_print_totals == 2 && spec.el_print_else,
              "静力 *EL PRINT,TOTALS=ONLY 应允许 ELSE 总量请求");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        snprintf(text, sizeof(text), "%s%s", base, solver_bad);
        expect_parse_failure("modal_solver_bad.inp", text, "不支持");
        snprintf(text, sizeof(text), "%s%s", base, solver_empty);
        expect_parse_failure("modal_solver_empty.inp", text, "不能为空");
    }
}
