#include "test_core_common.h"
#include "connection.h"

/*
 * 检查常值 *DASHPOT 的既有解析行为：DASHPOTA 单字段系数、DASHPOT1/2
 * 整数自由度行与系数行、常值定义写入单元字段、模型查询、正系数边界、
 * 静态与动力步中的常量阻尼器兼容。
 */
void test_dashpot_parser_constant_compat(void)
{
    static const char *const dashpota =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const dashpot1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n1,1\n"
        "*DASHPOT,ELSET=ED\n3\n2.5\n"
        "*STEP\n*DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const dashpot2 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n1,2\n0.25\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const zero_coeff =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const negative_coeff =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n-1.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const infinite_coeff =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\ninf\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_dof =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n1\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double coefficient;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_const_a.inp", dashpota, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOTA 常值阻尼系数应解析成功");
    CHECK(model.elements[0].dashpot_defined == 1 &&
              fabs(model.elements[0].dashpot_coefficient - 0.5) < 1.0e-14 &&
              model.elements[0].dashpot_table_index == CCX_INDEX_NONE &&
              model.elements[0].dashpot_dof1 == 0 &&
              model.elements[0].dashpot_dof2 == 0,
          "DASHPOTA 单字段常值应保存系数且无自由度行和频率表");
    CHECK(model.dashpot_table_count == 0 &&
              ccx_model_has_frequency_dependent_dashpot(&model) == 0 &&
              ccx_model_validate_dashpot_tables(&model, &error) == CCX_OK,
          "常值阻尼器不应创建频率表并通过校验");
    CHECK(ccx_model_element_dashpot_coefficient(&model, &model.elements[0],
                                                123.0, &coefficient,
                                                &error) == CCX_OK &&
              fabs(coefficient - 0.5) < 1.0e-14,
          "常值阻尼器按任意频率查询均返回保存系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_const_1.inp", dashpot1, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOT1 自由度行和常值系数应解析成功");
    CHECK(model.elements[0].dashpot_dof1 == 3 &&
              model.elements[0].dashpot_dof2 == 0 &&
              fabs(model.elements[0].dashpot_coefficient - 2.5) < 1.0e-14 &&
              model.elements[0].dashpot_table_index == CCX_INDEX_NONE,
          "DASHPOT1 应保存方向自由度和常值系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_const_2.inp", dashpot2, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOT2 双自由度行和常值系数应解析成功");
    CHECK(model.elements[0].dashpot_dof1 == 1 &&
              model.elements[0].dashpot_dof2 == 2 &&
              fabs(model.elements[0].dashpot_coefficient - 0.25) < 1.0e-14,
          "DASHPOT2 应保存两个方向自由度和常值系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure("dashpot_const_zero.inp", zero_coeff, "正的有限数");
    expect_parse_failure("dashpot_const_negative.inp", negative_coeff,
                         "正的有限数");
    expect_parse_failure("dashpot_const_infinite.inp", infinite_coeff,
                         "有限数");
    expect_parse_failure("dashpot_const_bad_dof.inp", bad_dof, "两个 1 到 6");
}

/*
 * 检查频率相关 *DASHPOT 表正例：DASHPOTA/1/2 两列多行保存、模型表深拷贝、
 * 稳态两分析步接受、多个 *NODE PRINT 块保存以及模型求值规则
 * （区间线性插值、断点、端点外推、单元查询和错误索引/频率）。
 */
void test_dashpot_parser_table_positive(void)
{
    static const char *const table_a =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n"
        "1.e-6,63000.\n1.e-7,63711.56\n1.e-6,64000.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n63000.,64000.\n"
        "*NODE PRINT,NSET=N1\nU\n"
        "*NODE PRINT,NSET=N2\nRF\n*END STEP\n";
    static const char *const table_1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n1,1\n"
        "*DASHPOT,ELSET=ED\n2\n0.,0.\n2.,100.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,2.\n*END STEP\n";
    static const char *const table_2 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n1,1,2\n"
        "*DASHPOT,ELSET=ED\n1,3\n0.5,0.\n1.5,50.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,2.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double coefficient;
    double saved_frequency;
    size_t saved_count;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_table_a.inp", table_a, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOTA 频率表稳态两分析步应解析成功");
    CHECK(model.dashpot_table_count == 1 &&
              model.elements[0].dashpot_table_index == 0 &&
              model.elements[0].dashpot_defined == 1 &&
              model.elements[0].dashpot_coefficient == 0.0 &&
              ccx_model_has_frequency_dependent_dashpot(&model) == 1,
          "频率表应保存到模型并由阻尼器单元引用");
    CHECK(model.dashpot_tables[0].count == 3 &&
              model.dashpot_tables[0].capacity >= 3 &&
              model.dashpot_tables[0].points != NULL &&
              fabs(model.dashpot_tables[0].points[0].coefficient - 1.0e-6) <
                  1.0e-18 &&
              fabs(model.dashpot_tables[0].points[0].frequency - 63000.0) <
                  1.0e-9 &&
              fabs(model.dashpot_tables[0].points[1].coefficient - 1.0e-7) <
                  1.0e-18 &&
              fabs(model.dashpot_tables[0].points[1].frequency - 63711.56) <
                  1.0e-9 &&
              fabs(model.dashpot_tables[0].points[2].frequency - 64000.0) <
                  1.0e-9,
          "频率表应按 系数,频率 列顺序保存全部数据点");
    CHECK(ccx_model_validate_dashpot_tables(&model, &error) == CCX_OK,
          "已解析频率表应通过模型校验");
    CHECK(spec.has_steady_state == 1 &&
              spec.previous_frequency_storage == 1 &&
              spec.steady_node_print_count == 2 &&
              strcmp(spec.steady_node_prints[0].nset, "N1") == 0 &&
              spec.steady_node_prints[0].u == 1 &&
              spec.steady_node_prints[0].rf == 0 &&
              strcmp(spec.steady_node_prints[1].nset, "N2") == 0 &&
              spec.steady_node_prints[1].u == 0 &&
              spec.steady_node_prints[1].rf == 1,
          "稳态步应接受两个 *NODE PRINT 块并按顺序保存集合与分量");
    status = ccx_model_dashpot_coefficient_at(&model, 0, 62900.0,
                                              &coefficient, &error);
    CHECK(status == CCX_OK && fabs(coefficient - 1.0e-6) < 1.0e-18,
          "低于首频率应取首点系数");
    status = ccx_model_dashpot_coefficient_at(&model, 0, 63000.0,
                                              &coefficient, &error);
    CHECK(status == CCX_OK && fabs(coefficient - 1.0e-6) < 1.0e-18,
          "首频率点应取首点系数");
    status = ccx_model_dashpot_coefficient_at(&model, 0, 63711.56,
                                              &coefficient, &error);
    CHECK(status == CCX_OK && fabs(coefficient - 1.0e-7) < 1.0e-18,
          "内部断点应取精确数据点系数");
    status = ccx_model_dashpot_coefficient_at(&model, 0,
                                              63711.56 +
                                                  (64000.0 - 63711.56) / 2.0,
                                              &coefficient, &error);
    CHECK(status == CCX_OK &&
              fabs(coefficient - 5.5e-7) < 1.0e-12,
          "区间内应按频率分段线性插值");
    status = ccx_model_dashpot_coefficient_at(&model, 0, 70000.0,
                                              &coefficient, &error);
    CHECK(status == CCX_OK && fabs(coefficient - 1.0e-6) < 1.0e-18,
          "高于末频率应取末点系数");
    ccx_error_init(&error);
    CHECK(ccx_model_dashpot_coefficient_at(&model, 0, -1.0, &coefficient,
                                           &error) != CCX_OK &&
              strstr(error.message, "非负有限数") != NULL,
          "负查询频率应明确报错");
    ccx_error_init(&error);
    CHECK(ccx_model_dashpot_coefficient_at(&model, 0, 63000.0, &coefficient,
                                           &error) == CCX_OK &&
              ccx_model_dashpot_coefficient_at(&model, 1, 63000.0,
                                               &coefficient,
                                               &error) != CCX_OK &&
              strstr(error.message, "索引") != NULL,
          "无效表索引应明确报错");
    ccx_error_init(&error);
    CHECK(ccx_model_dashpot_coefficient_at(&model, 0, NAN, &coefficient,
                                           &error) != CCX_OK &&
              strstr(error.message, "有限数") != NULL,
          "非有限查询频率应明确报错");
    ccx_error_init(&error);
    {
        double coordinates[2][3] = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
        double damping[144];

        CHECK(ccx_model_element_dashpot_coefficient(
                  &model, &model.elements[0], 63000.0, &coefficient,
                  &error) == CCX_OK &&
                  fabs(coefficient - 1.0e-6) < 1.0e-18,
              "频率表单元按频率查询系数应正确");
        CHECK(ccx_connection_damping(&model.elements[0],
                                     (const double (*)[3])coordinates,
                                     damping, &error) != CCX_OK &&
                  strstr(error.message, "稳态频响") != NULL,
              "常值阻尼接口应拒绝频率表单元");
        ccx_error_init(&error);
        CHECK(ccx_connection_damping_coefficient(
                  &model.elements[0], (const double (*)[3])coordinates,
                  coefficient, damping, &error) == CCX_OK &&
                  fabs(damping[0] - 1.0e-6) < 1.0e-18 &&
                  fabs(damping[6 * 12 + 6] - 1.0e-6) < 1.0e-18 &&
                  fabs(damping[6] + 1.0e-6) < 1.0e-18 &&
                  fabs(damping[6 * 12] + 1.0e-6) < 1.0e-18,
              "带系数阻尼接口应按给定系数组装局部阻尼矩阵");
    }
    saved_frequency = model.dashpot_tables[0].points[1].frequency;
    model.dashpot_tables[0].points[1].frequency =
        model.dashpot_tables[0].points[0].frequency;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_dashpot_tables(&model, &error) != CCX_OK &&
              strstr(error.message, "严格递增") != NULL,
          "模型中频率重复应被校验拒绝");
    model.dashpot_tables[0].points[1].frequency = saved_frequency;
    saved_count = model.dashpot_tables[0].count;
    model.dashpot_tables[0].count = 1;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_dashpot_tables(&model, &error) != CCX_OK &&
              strstr(error.message, "至少需要 2") != NULL,
          "模型中频率表少于两点应被校验拒绝");
    model.dashpot_tables[0].count = saved_count;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    CHECK(model.dashpot_table_count == 0 &&
              model.dashpot_tables == NULL,
          "释放模型应清空并释放频率表数组");

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_table_1.inp", table_1, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOT1 自由度行加频率表应解析成功");
    CHECK(model.elements[0].dashpot_dof1 == 2 &&
              model.elements[0].dashpot_table_index == 0 &&
              model.dashpot_tables[0].count == 2 &&
              model.dashpot_tables[0].points[0].coefficient == 0.0,
          "DASHPOT1 频率表应保存自由度与允许零系数数据点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_table_2.inp", table_2, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "DASHPOT2 双自由度行加频率表应解析成功");
    CHECK(model.elements[0].dashpot_dof1 == 1 &&
              model.elements[0].dashpot_dof2 == 3 &&
              model.elements[0].dashpot_table_index == 0 &&
              fabs(model.dashpot_tables[0].points[1].frequency - 50.0) <
                  1.0e-12,
          "DASHPOT2 频率表应保存两个自由度与表数据");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查频率相关 *DASHPOT 表的错误边界：混用列数、温度列、字段数、
 * 空数据、点数不足、频率非递增/非有限/负值、系数负/非有限、非数值、
 * 选项/ELSET/单元类别/重复定义/步内位置错误。
 */
void test_dashpot_parser_table_errors(void)
{
    const char *header =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n";
    const char *step = "*STEP\n*STATIC\n*END STEP\n";
    char text[2048];

    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=ED\n1.\n2.,1.\n%s",
             header, step);
    expect_parse_failure("dashpot_mix_1_2.inp", text, "混用");
    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=ED\n1.,0.\n2.,1.\n1.\n%s",
             header, step);
    expect_parse_failure("dashpot_mix_2_1.inp", text, "混用");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.,20.\n2.,1.,20.\n%s", header, step);
    expect_parse_failure("dashpot_three_fields.inp", text, "温度");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.,20.,5.\n%s", header, step);
    expect_parse_failure("dashpot_four_fields.inp", text, "字段");
    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=ED\n1.,0.\n%s", header,
             step);
    expect_parse_failure("dashpot_one_point.inp", text, "至少需要 2");
    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=ED\n%s", header, step);
    expect_parse_failure("dashpot_empty.inp", text, "缺少");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\n1.,0.\n%s", header, step);
    expect_parse_failure("dashpot_duplicate_freq.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,20.\n1.,10.\n%s", header, step);
    expect_parse_failure("dashpot_decreasing_freq.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\n1.,nan\n%s", header, step);
    expect_parse_failure("dashpot_nan_freq.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\n1.,inf\n%s", header, step);
    expect_parse_failure("dashpot_inf_freq.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\n1.,-1.\n%s", header, step);
    expect_parse_failure("dashpot_negative_freq.inp", text, "非负有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\n-1.,10.\n%s", header, step);
    expect_parse_failure("dashpot_negative_coeff.inp", text, "非负有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\ninf,10.\n%s", header, step);
    expect_parse_failure("dashpot_inf_coeff.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED\n1.,0.\nabc,10.\n%s", header, step);
    expect_parse_failure("dashpot_bad_number.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*DASHPOT,ELSET=ED,BOGUS=1\n1.\n%s", header, step);
    expect_parse_failure("dashpot_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text), "%s*DASHPOT\n1.\n%s", header, step);
    expect_parse_failure("dashpot_missing_elset.inp", text, "缺少 ELSET");
    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=NOSET\n1.\n%s", header,
             step);
    expect_parse_failure("dashpot_unknown_elset.inp", text, "不存在或为空");
    snprintf(text, sizeof(text), "%s*DASHPOT,ELSET=ED\n1.\n"
             "*DASHPOT,ELSET=ED\n1.\n%s", header, step);
    expect_parse_failure("dashpot_duplicate_definition.inp", text, "重复");
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ED\n1,1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
             "*SOLID SECTION,ELSET=ED,MATERIAL=M\n1.\n"
             "*DASHPOT,ELSET=ED\n1.\n%s", step);
    expect_parse_failure("dashpot_not_dashpot.inp", text,
                         "只能赋予阻尼器单元");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DASHPOT,ELSET=ED\n1.\n*END STEP\n",
             header);
    expect_parse_failure("dashpot_after_step.inp", text,
                         "必须位于 *STEP 之前");
}

/*
 * 检查频率相关阻尼器表与非稳态分析组合的拒绝：静力、动力、模态动力、
 * 仅频率和屈曲均明确报错，并验证模型设置接口失败时不修改已有模型/单元。
 */
void test_dashpot_table_analysis_restrictions(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n"
        "*DASHPOT,ELSET=ED\n1\n0.5,1.\n1.0,10.\n";
    static const char *const static_step = "*STEP\n*STATIC\n*END STEP\n";
    static const char *const dynamic_step =
        "*STEP\n*DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const frequency_only =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_dynamic =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const buckle_step = "*STEP\n*BUCKLE\n1\n*END STEP\n";
    static const char *const valid_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,10.\n*END STEP\n";
    static const char *const parse_target =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n1,1,2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxDashpotPoint bad_points[2];
    CcxDashpotPoint good_points[2];
    int status;

    snprintf(text, sizeof(text), "%s%s", base, static_step);
    expect_parse_failure("dashpot_table_static.inp", text,
                         "频率相关阻尼器表仅支持");
    snprintf(text, sizeof(text), "%s%s", base, dynamic_step);
    expect_parse_failure("dashpot_table_dynamic.inp", text,
                         "频率相关阻尼器表仅支持");
    snprintf(text, sizeof(text), "%s%s", base, frequency_only);
    expect_parse_failure("dashpot_table_freq_only.inp", text,
                         "频率相关阻尼器表仅支持");
    snprintf(text, sizeof(text), "%s%s", base, modal_dynamic);
    expect_parse_failure("dashpot_table_modal_dynamic.inp", text,
                         "频率相关阻尼器表仅支持");
    snprintf(text, sizeof(text), "%s%s", base, buckle_step);
    expect_parse_failure("dashpot_table_buckle.inp", text,
                         "频率相关阻尼器表仅支持");
    snprintf(text, sizeof(text), "%s%s", base, valid_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_table_steady_ok.inp", text, &model,
                             &spec, &error);
    CHECK(status == CCX_OK && spec.has_steady_state == 1,
          "频率相关阻尼器表应接受 *FREQUENCY,STORAGE=YES 后的稳态频响步");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dashpot_table_model_target.inp", parse_target,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK,
            "未定义阻尼器的单元模型应可解析以测试模型表接口原子性");
    bad_points[0].coefficient = 1.0;
    bad_points[0].frequency = 10.0;
    bad_points[1].coefficient = 1.0;
    bad_points[1].frequency = 10.0;
    status = ccx_model_set_dashpot_table(&model, "ED", 0, 0, bad_points, 2,
                                         &error);
    CHECK(status != CCX_OK && strstr(error.message, "严格递增") != NULL,
          "非法频率表设置应明确报错");
    CHECK(model.elements[0].dashpot_defined == 0 &&
              model.elements[0].dashpot_table_index == CCX_INDEX_NONE &&
              model.dashpot_table_count == 0,
          "频率表设置失败不应修改模型表数组或单元字段");
    good_points[0].coefficient = 1.0;
    good_points[0].frequency = 0.0;
    good_points[1].coefficient = 2.0;
    good_points[1].frequency = 10.0;
    status = ccx_model_set_dashpot_table(&model, "ED", 0, 0, good_points, 2,
                                         &error);
    CHECK(status == CCX_OK && model.dashpot_table_count == 1 &&
              model.elements[0].dashpot_defined == 1 &&
              model.elements[0].dashpot_table_index == 0 &&
              model.elements[0].dashpot_coefficient == 0.0,
          "合法频率表应原子写入模型及单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
