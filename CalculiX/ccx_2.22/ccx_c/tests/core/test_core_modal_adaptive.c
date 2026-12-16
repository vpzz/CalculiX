#include "test_core_common.h"

/*
 * 单自由度弹簧-质量基础输入：节点 1 仅 x 平动自由，足以通过完整输入校验。
 */
static const char *const adaptive_core_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 构造两步模态动力输入：频率存储步后接指定 *MODAL DYNAMIC 分析步文本。
 * buffer：输出缓冲；size：容量；pre_step：步前关键字文本；step：模态动力步；
 * 返回值：成功返回 1，缓冲不足返回 0。
 */
static int build_adaptive_input(char *buffer, size_t size,
                                const char *pre_step, const char *step)
{
    int written = snprintf(buffer, size,
                           "%s%s*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
                           "*END STEP\n%s",
                           adaptive_core_base, pre_step, step);

    return written >= 0 && (size_t)written < size;
}

/*
 * 检查 *MODAL DYNAMIC,DIRECT=NO/DELTMX 与 STEADY STATE 选项及数据行的
 * 正反例：选项保存、精度语义、冲突、重复、非法值和未知选项。
 */
void test_modal_adaptive_parser(void)
{
    static const char *const direct_no_step =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX=1.\n"
        "1.E-7,1.E-4\n*END STEP\n";
    static const char *const steady_step =
        "*STEP\n*MODAL DYNAMIC,STEADY STATE\n1.E-5,1.E-3\n*END STEP\n";
    static const char *const steady_alias_step =
        "*STEP\n*MODAL DYNAMIC,steadystate\n1.E-5,1.E-3,1.E-8,1.E-2\n"
        "*END STEP\n";
    static const char *const steady_adaptive_step =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX=2.,STEADY STATE\n"
        "1.E-5,1.E-4\n*END STEP\n";
    static const char *const deltmx_without_direct =
        "*STEP\n*MODAL DYNAMIC,DELTMX=1.\n1.E-5,1.E-4\n*END STEP\n";
    static const char *const deltmx_with_yes =
        "*STEP\n*MODAL DYNAMIC,DIRECT=YES,DELTMX=1.\n"
        "1.E-5,1.E-4\n*END STEP\n";
    static const char *const deltmx_zero =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX=0.\n"
        "1.E-5,1.E-4\n*END STEP\n";
    static const char *const deltmx_empty =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX\n1.E-5,1.E-4\n*END STEP\n";
    static const char *const deltmx_duplicate =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX=1.,DELTMX=2.\n"
        "1.E-5,1.E-4\n*END STEP\n";
    static const char *const direct_maybe =
        "*STEP\n*MODAL DYNAMIC,DIRECT=MAYBE\n1.E-5,1.E-4\n*END STEP\n";
    static const char *const steady_value =
        "*STEP\n*MODAL DYNAMIC,STEADY STATE=YES\n1.E-5,1.E-3\n*END STEP\n";
    static const char *const steady_duplicate =
        "*STEP\n*MODAL DYNAMIC,STEADY STATE,STEADYSTATE\n"
        "1.E-5,1.E-3\n*END STEP\n";
    static const char *const steady_zero_precision =
        "*STEP\n*MODAL DYNAMIC,STEADY STATE\n1.E-5,0.\n*END STEP\n";
    static const char *const steady_zero_initial =
        "*STEP\n*MODAL DYNAMIC,STEADY STATE\n0.,1.E-3\n*END STEP\n";
    static const char *const unknown_option =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,FOO=1\n1.E-5,1.E-4\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(build_adaptive_input(text, sizeof(text), "", direct_no_step),
            "构造 DIRECT=NO 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_adaptive_direct_no.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_dynamic_direct == 0 &&
              fabs(spec.modal_dynamic_deltmx - 1.0) < 1.0e-12 &&
              spec.modal_dynamic_steady == 0 &&
              fabs(spec.modal_dynamic_initial_increment - 1.0e-7) < 1.0e-20 &&
              fabs(spec.modal_dynamic_time_period - 1.0e-4) < 1.0e-16,
          "DIRECT=NO 与 DELTMX 应保存至分析请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(build_adaptive_input(text, sizeof(text), "", steady_step),
            "构造 STEADY STATE 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_adaptive_steady.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_dynamic_direct == 1 && spec.modal_dynamic_steady == 1 &&
              fabs(spec.modal_dynamic_precision - 1.0e-3) < 1.0e-12 &&
              fabs(spec.modal_dynamic_time_period - 1.0e10) < 1.0e5 &&
              fabs(spec.modal_dynamic_initial_increment - 1.0e-5) < 1.0e-18,
          "STEADY STATE 第二字段应保存为精度且总时间取 1e10");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(build_adaptive_input(text, sizeof(text), "", steady_alias_step),
            "构造 STEADYSTATE 别名输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_adaptive_steady_alias.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_dynamic_steady == 1 &&
              fabs(spec.modal_dynamic_precision - 1.0e-3) < 1.0e-12 &&
              fabs(spec.modal_dynamic_min_increment - 1.0e-8) < 1.0e-20 &&
              fabs(spec.modal_dynamic_max_increment - 1.0e-2) < 1.0e-14,
          "STEADYSTATE 别名及可选 tmin/tmax 应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(build_adaptive_input(text, sizeof(text), "",
                                 steady_adaptive_step),
            "构造 STEADY STATE+DIRECT=NO 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("modal_adaptive_steady_direct_no.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.modal_dynamic_direct == 0 && spec.modal_dynamic_steady == 1 &&
              fabs(spec.modal_dynamic_deltmx - 2.0) < 1.0e-12,
          "STEADY STATE 与 DIRECT=NO/DELTMX 组合应被接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_adaptive_input(text, sizeof(text), "", deltmx_without_direct);
    expect_parse_failure("modal_deltmx_no_direct.inp", text, "仅允许与 DIRECT=NO");
    build_adaptive_input(text, sizeof(text), "", deltmx_with_yes);
    expect_parse_failure("modal_deltmx_direct_yes.inp", text, "仅允许与 DIRECT=NO");
    build_adaptive_input(text, sizeof(text), "", deltmx_zero);
    expect_parse_failure("modal_deltmx_zero.inp", text, "DELTMX");
    build_adaptive_input(text, sizeof(text), "", deltmx_empty);
    expect_parse_failure("modal_deltmx_empty.inp", text, "DELTMX");
    build_adaptive_input(text, sizeof(text), "", deltmx_duplicate);
    expect_parse_failure("modal_deltmx_duplicate.inp", text, "重复");
    build_adaptive_input(text, sizeof(text), "", direct_maybe);
    expect_parse_failure("modal_direct_maybe.inp", text, "DIRECT");
    build_adaptive_input(text, sizeof(text), "", steady_value);
    expect_parse_failure("modal_steady_value.inp", text, "不接受取值");
    build_adaptive_input(text, sizeof(text), "", steady_duplicate);
    expect_parse_failure("modal_steady_duplicate.inp", text, "重复");
    build_adaptive_input(text, sizeof(text), "", steady_zero_precision);
    expect_parse_failure("modal_steady_precision.inp", text, "精度");
    build_adaptive_input(text, sizeof(text), "", steady_zero_initial);
    expect_parse_failure("modal_steady_initial.inp", text, "初始增量");
    build_adaptive_input(text, sizeof(text), "", unknown_option);
    expect_parse_failure("modal_unknown_option.inp", text, "不支持");
}

/*
 * 检查 *TIME POINTS 的命名、多值、GENERATE 序列生成、重复/未知/非递增/
 * 非有限值以及位于 *STEP 之后等错误边界。
 */
void test_time_points_parser(void)
{
    static const char *const modal_print =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n0.001,1.\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=%s\nU\n*END STEP\n";
    char step[1024];
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(step, sizeof(step), modal_print, "TP1");
    REQUIRE(build_adaptive_input(
                text, sizeof(text),
                "*TIME POINTS,NAME=TP1\n0.,1.e-5,2.e-5\n3.e-5\n", step),
            "构造 TIME POINTS 多行输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("time_points_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.time_point_set_count == 1 &&
              strcmp(spec.time_point_sets[0].name, "TP1") == 0 &&
              spec.time_point_sets[0].count == 4 &&
              fabs(spec.time_point_sets[0].values[0]) < 1.0e-20 &&
              fabs(spec.time_point_sets[0].values[1] - 1.0e-5) < 1.0e-18 &&
              fabs(spec.time_point_sets[0].values[2] - 2.0e-5) < 1.0e-18 &&
              fabs(spec.time_point_sets[0].values[3] - 3.0e-5) < 1.0e-18 &&
              strcmp(spec.node_print_timepoints, "TP1") == 0,
          "多行非 GENERATE 时间点与 NODE PRINT 引用应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(step, sizeof(step), modal_print, "TPG");
    REQUIRE(build_adaptive_input(
                text, sizeof(text),
                "*time points,name=tpg,GENERATE\n0.,1.e-4,2.5e-5\n", step),
            "构造 GENERATE 时间点输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("time_points_generate.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.time_point_set_count == 1 &&
              spec.time_point_sets[0].count == 5 &&
              fabs(spec.time_point_sets[0].values[4] - 1.0e-4) < 1.0e-16 &&
              fabs(spec.time_point_sets[0].values[1] - 2.5e-5) < 1.0e-18,
          "GENERATE 应生成含端点且无重复的时间点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(step, sizeof(step), modal_print, "TP2");
    REQUIRE(build_adaptive_input(
                text, sizeof(text),
                "*TIME POINTS,NAME=TP1\n5.e-5\n"
                "*TIME POINTS,NAME=TP2,GENERATE\n"
                "1.e-5,4.e-5,1.e-5\n", step),
            "构造多集合与非整除 GENERATE 测试输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("time_points_generate_rem.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.time_point_set_count == 2 &&
              spec.time_point_sets[1].count == 4 &&
              fabs(spec.time_point_sets[1].values[3] - 4.0e-5) < 1.0e-18 &&
              strcmp(spec.node_print_timepoints, "TP2") == 0,
          "多时间点集与非整除 GENERATE 端点应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_adaptive_input(text, sizeof(text),
                         "*TIME POINTS,NAME=A1\n1.e-5\n"
                         "*TIME POINTS,NAME=A1\n2.e-5\n", step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("time_points_duplicate.inp", text, &model,
                             &spec, &error);
    CHECK(status != CCX_OK && strstr(error.message, "重复") != NULL,
          "重复 NAME 应报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const struct {
            const char *name;
            const char *timepoints;
            const char *needle;
        } cases[] = {
            {"tp_missing_name.inp", "*TIME POINTS\n1.e-5\n", "NAME"},
            {"tp_unknown_option.inp", "*TIME POINTS,NAME=A,FOO=1\n1.\n",
             "不支持"},
            {"tp_total_time.inp",
             "*TIME POINTS,NAME=A,TIME=TOTALTIME\n1.\n", "尚未实现"},
            {"tp_missing_data.inp", "*TIME POINTS,NAME=A\n", "缺少数据行"},
            {"tp_non_increasing.inp",
             "*TIME POINTS,NAME=A\n1.e-5,1.e-5\n", "严格递增"},
            {"tp_decreasing.inp",
             "*TIME POINTS,NAME=A\n2.e-5,1.e-5\n", "严格递增"},
            {"tp_negative.inp", "*TIME POINTS,NAME=A\n-1.e-5\n", "非负"},
            {"tp_nonfinite.inp", "*TIME POINTS,NAME=A\ninf\n", "非负"},
            {"tp_too_many.inp",
             "*TIME POINTS,NAME=A\n0,1,2,3,4,5,6,7,8\n", "最多允许 8"},
            {"tp_gen_fields.inp",
             "*TIME POINTS,NAME=A,GENERATE\n0.,1.\n", "3 个字段"},
            {"tp_gen_increment.inp",
             "*TIME POINTS,NAME=A,GENERATE\n0.,1.,0.\n", "增量"},
            {"tp_gen_order.inp",
             "*TIME POINTS,NAME=A,GENERATE\n2.,1.,0.1\n", "终止时间"},
            {"tp_gen_two_lines.inp",
             "*TIME POINTS,NAME=A,GENERATE\n0.,1.,0.1\n0.,2.,0.1\n",
             "一行数据"},
            {"tp_after_step.inp",
             "*STEP\n*TIME POINTS,NAME=A\n1.\n*END STEP\n", "STEP"},
        };
        size_t i;

        for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
            if (strstr(cases[i].timepoints, "*STEP") != NULL) {
                snprintf(text, sizeof(text), "%s%s%s",
                         adaptive_core_base, cases[i].timepoints, step);
            } else {
                build_adaptive_input(text, sizeof(text),
                                     cases[i].timepoints, step);
            }
            expect_parse_failure(cases[i].name, text, cases[i].needle);
        }
    }
}

/*
 * 检查 *NODE PRINT,TIMEPOINTS 仅在 *MODAL DYNAMIC,DIRECT=NO 步内接受，
 * 并拒绝未知名称、空值、与 FREQUENCY 冲突以及 EL/CONTACT/SECTION PRINT
 * 的 TIMEPOINTS 请求。
 */
void test_node_print_timepoints_parser(void)
{
    static const char *const tp_pre =
        "*TIME POINTS,NAME=TP1\n1.e-5,2.e-5\n";
    static const char *const direct_yes =
        "*STEP\n*MODAL DYNAMIC,DIRECT=YES\n1.,2.\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=TP1\nU\n*END STEP\n";
    static const char *const direct_no_ok =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=TP1\nU\n*END STEP\n";
    static const char *const unknown_tp =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=NOPE\nU\n*END STEP\n";
    static const char *const empty_tp =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS\nU\n*END STEP\n";
    static const char *const conflict_frequency =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=2,TIMEPOINTS=TP1\nU\n*END STEP\n";
    static const char *const el_print_tp =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*EL PRINT,ELSET=ES,TIMEPOINTS=TP1\nS\n*END STEP\n";
    static const char *const contact_print_tp =
        "*STEP\n*STATIC\n*CONTACT PRINT,TIMEPOINTS=TP1\nCDIS\n*END STEP\n";
    static const char *const section_print_tp =
        "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP,TIMEPOINTS=TP1\n"
        "SOF\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(build_adaptive_input(text, sizeof(text), tp_pre, direct_no_ok),
            "构造 NODE PRINT TIMEPOINTS 正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("node_print_timepoints_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_u == 1 &&
              strcmp(spec.node_print_timepoints, "TP1") == 0 &&
              spec.modal_dynamic_direct == 0,
          "NODE PRINT,TIMEPOINTS 应保存引用并保留 DIRECT=NO 标记");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    build_adaptive_input(text, sizeof(text), tp_pre, direct_yes);
    expect_parse_failure("node_print_tp_direct_yes.inp", text,
                         "仅允许用于 *MODAL DYNAMIC,DIRECT=NO");
    build_adaptive_input(text, sizeof(text), tp_pre, unknown_tp);
    expect_parse_failure("node_print_tp_unknown.inp", text, "未知的时间点集");
    build_adaptive_input(text, sizeof(text), tp_pre, empty_tp);
    expect_parse_failure("node_print_tp_empty.inp", text, "不能为空");
    build_adaptive_input(text, sizeof(text), tp_pre, conflict_frequency);
    expect_parse_failure("node_print_tp_frequency.inp", text,
                         "不能同时使用");
    build_adaptive_input(text, sizeof(text), tp_pre, el_print_tp);
    expect_parse_failure("el_print_tp.inp", text, "尚未实现");
    {
        char static_pre[512];

        snprintf(static_pre, sizeof(static_pre), "%s%s",
                 adaptive_core_base, tp_pre);
        REQUIRE(snprintf(text, sizeof(text), "%s%s",
                         static_pre, contact_print_tp) <
                    (int)sizeof(text),
                "构造 CONTACT PRINT TIMEPOINTS 输入失败");
        expect_parse_failure("contact_print_tp.inp", text, "尚未实现");
        snprintf(text, sizeof(text), "%s%s", static_pre, section_print_tp);
        expect_parse_failure("section_print_tp.inp", text, "尚未实现");
    }
    {
        char static_text[4096];
        static const char *const no_tp_static =
            "*STEP\n*STATIC\n*NODE PRINT,TIMEPOINTS=TP1\nU\n*END STEP\n";
        char pre_with_tp[512];

        snprintf(pre_with_tp, sizeof(pre_with_tp), "%s%s",
                 adaptive_core_base, tp_pre);
        REQUIRE(snprintf(static_text, sizeof(static_text), "%s%s",
                         pre_with_tp, no_tp_static) <
                    (int)sizeof(static_text),
                "构造静态步 TIMEPOINTS 输入失败");
        expect_parse_failure("node_print_tp_static.inp", static_text,
                             "仅允许用于 *MODAL DYNAMIC,DIRECT=NO");
    }
}
