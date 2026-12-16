#include "test_core_common.h"
#include "connection.h"

/*
 * 测试 *SPRING,NONLINEAR 的解析、曲线保存、求值规则和错误边界。
 * 覆盖 SPRINGA/SPRING1/SPRING2 正例、非线性与线性定义冲突、曲线点数、
 * 字段数/非有限/非递增/重复位移、选项和位置错误，以及曲线分段线性插值、
 * 内部断点右侧斜率、端点常值外推、压缩侧负位移与负力。
 */
void test_spring_nonlinear_parser(void)
{
    static const char *const springa_nonlinear =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const springa_linear =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const spring1_curve =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n2\n"
        "-20.,-2.\n0.,0.\n15.,1.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const spring2_curve =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1,2\n"
        "0.,0.\n10.,1.\n5.,2.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const two_curves =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n3,2.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=E2\n2,2,3\n"
        "*SPRING,ELSET=E1,NONLINEAR\n0.,0.\n10.,1.\n"
        "*SPRING,ELSET=E2,NONLINEAR\n0.,0.\n20.,2.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    const char *bad_header =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n";
    char text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double force;
    double tangent;
    double saved_displacement;
    double coordinates[2][3];
    double stiffness[144];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nonlinear_a.inp", springa_nonlinear,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "SPRINGA 非线性弹簧输入应解析成功");
    CHECK(model.spring_curve_count == 1,
          "非线性弹簧应保存一条力-位移曲线");
    CHECK(model.elements[0].spring_defined == 1 &&
              model.elements[0].spring_nonlinear == 1 &&
              model.elements[0].spring_stiffness == 0.0 &&
              model.elements[0].spring_curve_index == 0,
          "SPRINGA 单元应关联非线性曲线索引");
    CHECK(model.spring_curves[0].count == 3 &&
              model.spring_curves[0].capacity >= 3 &&
              model.spring_curves[0].points != NULL,
          "曲线应保存全部数据点和容量");
    CHECK(model.spring_curves[0].temperature_dependent == 0 &&
              model.spring_curves[0].groups == NULL &&
              model.spring_curves[0].group_count == 0 &&
              ccx_model_has_temperature_dependent_spring(&model) == 0,
          "常值两列曲线不应带有温度组");
    CHECK(fabs(model.spring_curves[0].points[0].force - 0.0) < 1.0e-14 &&
              fabs(model.spring_curves[0].points[1].force - 10.0) < 1.0e-14 &&
              fabs(model.spring_curves[0].points[2].displacement - 20.0) <
                  1.0e-14,
          "曲线数据列顺序应为力、位移");
    CHECK(ccx_model_validate_spring_curves(&model, &error) == CCX_OK,
          "已解析非线性弹簧曲线应通过模型校验");
    CHECK(ccx_model_has_nonlinear_spring(&model) == 1,
          "模型应检测到非线性弹簧");
    CHECK(ccx_model_spring_curve_eval(&model, 0, -1.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 0.0) < 1.0e-14 && tangent == 0.0,
          "位移低于首点时保持首点力且切线为零");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 0.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force) < 1.0e-14 && fabs(tangent - 10.0) < 1.0e-14,
          "首点处应取首段斜率");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 0.5, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 5.0) < 1.0e-12 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "首段线性插值力和切线应正确");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 1.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 10.0) < 1.0e-12 &&
              fabs(tangent - 90.0 / 19.0) < 1.0e-12,
          "内部断点应取右侧段斜率");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 1.0 + 19.0 / 90.0,
                                      &force, &tangent, &error) == CCX_OK &&
              fabs(force - 11.0) < 1.0e-12 &&
              fabs(tangent - 90.0 / 19.0) < 1.0e-12,
          "第二段应插值出官方 spring2 对应力 11");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 20.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 100.0) < 1.0e-12 && tangent == 0.0,
          "末点保持末点力且切线为零");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 35.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 100.0) < 1.0e-12 && tangent == 0.0,
          "末点以上应保持末点常力外推且切线为零");
    saved_displacement = model.spring_curves[0].points[1].displacement;
    model.spring_curves[0].points[1].displacement =
        model.spring_curves[0].points[0].displacement;
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "严格递增") != NULL,
          "模型校验应拒绝重复位移曲线");
    model.spring_curves[0].points[1].displacement = saved_displacement;
    ccx_error_init(&error);
    CHECK(ccx_model_spring_curve_eval(&model, 5, 0.0, &force, &tangent,
                                      &error) != CCX_OK,
          "无效曲线索引应报错");
    ccx_error_init(&error);
    coordinates[0][0] = 0.0;
    coordinates[0][1] = 0.0;
    coordinates[0][2] = 0.0;
    coordinates[1][0] = 1.0;
    coordinates[1][1] = 0.0;
    coordinates[1][2] = 0.0;
    CHECK(ccx_connection_stiffness(&model.elements[0],
                                   (const double (*)[3])coordinates,
                                   stiffness, &error) != CCX_OK &&
              strstr(error.message, "非线性弹簧") != NULL,
          "非线性弹簧不得被当作线性刚度调用");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nonlinear_linear.inp", springa_linear,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "线性弹簧输入应保持可用");
    CHECK(model.spring_curve_count == 0 &&
              model.elements[0].spring_nonlinear == 0 &&
              model.elements[0].spring_curve_index == CCX_INDEX_NONE &&
              fabs(model.elements[0].spring_stiffness - 10.0) < 1.0e-14,
          "线性弹簧不应创建曲线且刚度保持不变");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nonlinear_1.inp", spring1_curve, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, "SPRING1 非线性弹簧输入应解析成功");
    CHECK(model.elements[0].spring_dof1 == 2 &&
              model.elements[0].spring_dof2 == 0 &&
              model.elements[0].spring_nonlinear == 1,
          "SPRING1 应保存自由度行并关联曲线");
    CHECK(ccx_model_spring_curve_eval(&model, 0, -3.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force + 20.0) < 1.0e-12 && tangent == 0.0,
          "压缩侧低于首点应保持首点负力且切线为零");
    CHECK(ccx_model_spring_curve_eval(&model, 0, -1.0, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force + 10.0) < 1.0e-12 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "压缩侧负位移区间应正确插值");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 0.5, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 7.5) < 1.0e-12 &&
              fabs(tangent - 15.0) < 1.0e-12,
          "零位移断点后应取第二段斜率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nonlinear_2.inp", spring2_curve, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, "SPRING2 非线性弹簧输入应解析成功");
    CHECK(model.elements[0].spring_dof1 == 1 &&
              model.elements[0].spring_dof2 == 2 &&
              model.elements[0].spring_curve_index == 0,
          "SPRING2 应保存两个自由度和曲线索引");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 1.5, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 7.5) < 1.0e-12 &&
              fabs(tangent + 5.0) < 1.0e-12,
          "允许非单调力曲线并给出负切线");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nonlinear_two.inp", two_curves, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, "多个 *SPRING,NONLINEAR 定义应解析成功");
    CHECK(model.spring_curve_count == 2 &&
              model.elements[0].spring_curve_index == 0 &&
              model.elements[1].spring_curve_index == 1 &&
              fabs(model.spring_curves[1].points[1].force - 20.0) < 1.0e-14,
          "每个 ELSET 应保存独立曲线并关联对应单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,FOO\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR=YES\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_option_value.inp", text, "无值选项");
    snprintf(text, sizeof(text),
             "%s*SPRING,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_no_elset.inp", text, "缺少 ELSET");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=NOELSET,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_bad_elset.inp", text, "不存在或为空");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_not_spring.inp", text, "只能赋予弹簧单元");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_one_point.inp", text, "至少需要 2");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_no_point.inp", text, "至少需要 2");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_one_field.inp", text, "力和位移两个字段");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "0.,0.,20.\n10.,1.,20.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_mixed_columns.inp", text, "不能混用");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,1.,2.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_four_fields.inp", text,
                         "力和位移两个字段");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\nnan,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_nan.inp", text, "必须为有限数");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_duplicate_point.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,2.\n20.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_decreasing_point.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_spring1_no_dof.inp", text, "自由度");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n7\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_spring1_bad_dof.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n1,2\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_spring1_two_dofs.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n1\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_spring2_one_dof.inp", text, "两个 1 到 6");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n1,7\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_spring2_bad_dof.inp", text, "两个 1 到 6");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n1\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_springa_dof.inp", text, "力和位移两个字段");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL\n10.\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_after_linear.inp", text, "重复");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*SPRING,ELSET=EALL\n10.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_before_linear.inp", text, "重复");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n2,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_mixed_types.inp", text, "混合不同弹簧类型");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "*END STEP\n");
    expect_parse_failure("spring_nl_after_step.inp", text, "必须位于 *STEP 之前");
}

/*
 * 测试温度相关非线性弹簧曲线（力,位移,温度三列）的解析、模型保存与错误边界。
 * 覆盖 SPRINGA/SPRING1/SPRING2 多温度组正例、温度组与点数据保存、模型校验、
 * 两列/三列混用、温度不递增、温度组点数不足、组内位移不递增、字段数、
 * 非有限数、空数据、重复定义、非弹簧集合和步内位置错误。
 */
void test_spring_nonlinear_temperature_parser(void)
{
    static const char *const springa_temperature =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.,0.\n10.,1.,0.\n100.,20.,0.\n"
        "0.,0.,100.\n20.,1.,100.\n30.,2.,100.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const spring1_temperature =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n2\n"
        "0.,0.,0.\n10.,1.,0.\n0.,0.,50.\n20.,1.,50.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const spring2_temperature =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1,2\n"
        "0.,0.,0.\n10.,1.,0.\n0.,0.,50.\n20.,1.,50.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    const char *bad_header =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double force;
    double tangent;
    double saved_temperature;
    double saved_displacement;
    size_t saved_count;
    size_t saved_group_count;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nl_temp_a.inp", springa_temperature,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "SPRINGA 温度相关非线性弹簧应解析成功");
    CHECK(model.spring_curve_count == 1 &&
              model.elements[0].spring_nonlinear == 1 &&
              model.elements[0].spring_curve_index == 0 &&
              model.elements[0].spring_dof1 == 0 &&
              model.elements[0].spring_dof2 == 0,
          "SPRINGA 应关联温度相关曲线且无方向自由度");
    CHECK(model.spring_curves[0].temperature_dependent == 1 &&
              model.spring_curves[0].group_count == 2 &&
              model.spring_curves[0].groups != NULL &&
              model.spring_curves[0].points == NULL &&
              model.spring_curves[0].count == 0,
          "三列曲线应保存两个温度组且不保存常值点");
    CHECK(fabs(model.spring_curves[0].groups[0].temperature) < 1.0e-14 &&
              model.spring_curves[0].groups[0].count == 3 &&
              model.spring_curves[0].groups[0].points != NULL &&
              fabs(model.spring_curves[0].groups[0].points[1].force - 10.0) <
                  1.0e-14 &&
              fabs(model.spring_curves[0].groups[0].points[2].displacement -
                   20.0) < 1.0e-14,
          "第一温度组应保存温度 0 和力-位移数据点");
    CHECK(fabs(model.spring_curves[0].groups[1].temperature - 100.0) <
                  1.0e-14 &&
              model.spring_curves[0].groups[1].count == 3 &&
              fabs(model.spring_curves[0].groups[1].points[0].force) <
                  1.0e-14 &&
              fabs(model.spring_curves[0].groups[1].points[2].force - 30.0) <
                  1.0e-14,
          "第二温度组应保存温度 100 和对应曲线点");
    CHECK(ccx_model_validate_spring_curves(&model, &error) == CCX_OK &&
              ccx_model_has_nonlinear_spring(&model) == 1 &&
              ccx_model_has_temperature_dependent_spring(&model) == 1 &&
              ccx_model_spring_curve_is_temperature_dependent(&model, 0) ==
                  1,
          "温度相关曲线应通过模型校验并标记温度相关");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 0.5, &force, &tangent,
                                      &error) == CCX_OK &&
              fabs(force - 5.0) < 1.0e-12 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "常值温度包装接口应按查询温度 0 求值");
    saved_temperature = model.spring_curves[0].groups[1].temperature;
    model.spring_curves[0].groups[1].temperature =
        model.spring_curves[0].groups[0].temperature;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "严格递增") != NULL,
          "模型校验应拒绝温度组温度不递增");
    ccx_error_init(&error);
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 50.0, &force, &tangent, &error) != CCX_OK &&
              strstr(error.message, "严格递增") != NULL,
          "温度曲线求值应拒绝温度组温度不递增");
    model.spring_curves[0].groups[1].temperature = saved_temperature;
    saved_displacement =
        model.spring_curves[0].groups[1].points[1].displacement;
    model.spring_curves[0].groups[1].points[1].displacement =
        model.spring_curves[0].groups[1].points[0].displacement;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "严格递增") != NULL,
          "模型校验应拒绝温度组内重复位移");
    model.spring_curves[0].groups[1].points[1].displacement =
        saved_displacement;
    saved_count = model.spring_curves[0].groups[0].count;
    model.spring_curves[0].groups[0].count = 1;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "至少需要 2") != NULL,
          "模型校验应拒绝少于两个点的温度组");
    model.spring_curves[0].groups[0].count = saved_count;
    saved_temperature = model.spring_curves[0].groups[1].temperature;
    model.spring_curves[0].groups[1].temperature = NAN;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "有限数") != NULL,
          "模型校验应拒绝非有限温度");
    model.spring_curves[0].groups[1].temperature = saved_temperature;
    saved_group_count = model.spring_curves[0].group_count;
    model.spring_curves[0].group_count = 1;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) != CCX_OK &&
              strstr(error.message, "至少需要 2 个温度组") != NULL,
          "模型校验应拒绝少于两个温度组的曲线");
    model.spring_curves[0].group_count = saved_group_count;
    ccx_error_init(&error);
    CHECK(ccx_model_validate_spring_curves(&model, &error) == CCX_OK,
          "恢复后的温度相关曲线应重新通过校验");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nl_temp_1.inp", spring1_temperature,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "SPRING1 温度相关非线性弹簧应解析成功");
    CHECK(model.elements[0].spring_dof1 == 2 &&
              model.elements[0].spring_dof2 == 0 &&
              model.spring_curves[0].temperature_dependent == 1 &&
              model.spring_curves[0].group_count == 2,
          "SPRING1 应保存自由度行与温度相关曲线");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nl_temp_2.inp", spring2_temperature,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "SPRING2 温度相关非线性弹簧应解析成功");
    CHECK(model.elements[0].spring_dof1 == 1 &&
              model.elements[0].spring_dof2 == 2 &&
              model.spring_curves[0].temperature_dependent == 1 &&
              model.spring_curves[0].group_count == 2,
          "SPRING2 应保存两个自由度与温度相关曲线");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
             "0.,0.,100.\n20.,1.,100.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_mix_23.inp", text, "不能混用");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n0.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_mix_32.inp", text, "不能混用");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n0.,0.,50.\n10.,1.,50.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_decrease.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n0.,0.,0.\n10.,1.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_repeat_group.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_one_point.inp", text,
                         "每个温度组至少需要 2 个数据点");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "20.,2.,0.\n*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_one_group.inp", text,
                         "至少需要 2 个温度组");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n10.,1.,100.\n5.,0.5,100.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_decreasing_disp.inp", text,
                         "位移必须严格递增");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n10.,1.,100.\n10.,1.,100.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_duplicate_disp.inp", text,
                         "位移必须严格递增");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.,1.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_four_fields.inp", text,
                         "力和位移两个字段");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_one_field.inp", text,
                         "力和位移两个字段");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,nan\n10.,1.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_nan_temp.inp", text,
                         "温度必须为有限数");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\nnan,0.,0.\n10.,1.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_nan_force.inp", text,
                         "必须为有限数");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,nan,0.\n10.,1.,0.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_nan_disp.inp", text,
                         "必须为有限数");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_empty.inp", text, "至少需要 2");
    snprintf(text, sizeof(text),
             "*NODE\n1,0.,0.,0.\n2,1.,0.,0.\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("spring_nl_temp_not_spring.inp", text,
                         "只能赋予弹簧单元");
    snprintf(text, sizeof(text),
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n*SPRING,ELSET=EALL\n10.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n"
             "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,0.\n10.,1.,0.\n"
             "0.,0.,100.\n20.,1.,100.\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temp_after_step.inp", text,
                         "必须位于 *STEP 之前");
}

/*
 * 测试温度相关非线性弹簧曲线的力和切线求值规则。
 * 覆盖查询温度低于首组、等于组温、组间线性插值、高于末组、端点常值外推、
 * 组内断点右侧斜率、软化曲线负切线插值、常值包装接口以及非有限/索引错误。
 */
void test_spring_nonlinear_temperature_eval(void)
{
    static const char *const temperature_curve =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.,0.\n10.,1.,0.\n100.,20.,0.\n"
        "0.,0.,100.\n20.,1.,100.\n30.,2.,100.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const softening_curve =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n"
        "0.,0.,0.\n10.,1.,0.\n"
        "10.,0.,10.\n0.,1.,10.\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double force;
    double tangent;
    double wrapper_force;
    double wrapper_tangent;
    double expected_slope = 90.0 / 19.0;
    double expected_mid_tangent = (90.0 / 19.0 + 10.0) / 2.0;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nl_temp_eval.inp", temperature_curve,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "温度曲线求值测试输入应解析成功");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, -10.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 5.0) < 1.0e-12 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "温度低于首组时应取首组曲线值");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.0, 0.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force) < 1.0e-14 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "首组首点应取首段斜率");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 1.0, 0.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 10.0) < 1.0e-12 &&
              fabs(tangent - expected_slope) < 1.0e-12,
          "组内断点应取右侧段斜率");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 1.0 + 19.0 / 90.0, 0.0, &force, &tangent,
              &error) == CCX_OK &&
              fabs(force - 11.0) < 1.0e-12 &&
              fabs(tangent - expected_slope) < 1.0e-12,
          "首组第二段应正确插值");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 20.0, 0.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 100.0) < 1.0e-12 && tangent == 0.0,
          "组内末点应保持常力且切线为零");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 35.0, 0.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 100.0) < 1.0e-12 && tangent == 0.0,
          "组内末点以上应常值外推且切线为零");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 100.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 10.0) < 1.0e-12 &&
              fabs(tangent - 20.0) < 1.0e-12,
          "组温 100 处应取第二温度组曲线");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 1.0, 100.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 20.0) < 1.0e-12 &&
              fabs(tangent - 10.0) < 1.0e-12,
          "组温 100 处断点应取右侧斜率 10");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 25.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 6.25) < 1.0e-12 &&
              fabs(tangent - 12.5) < 1.0e-12,
          "温度 25 应按比例插值力和切线");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 1.0, 50.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 15.0) < 1.0e-12 &&
              fabs(tangent - expected_mid_tangent) < 1.0e-12,
          "温度 50 断点处应插值两组右侧斜率对应的力与切线");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 150.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 10.0) < 1.0e-12 &&
              fabs(tangent - 20.0) < 1.0e-12,
          "温度高于末组时应取末组曲线值");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 5.0, 150.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 30.0) < 1.0e-12 && tangent == 0.0,
          "高于末组且超过位移末点时应取末组末点常力");
    CHECK(ccx_model_spring_curve_eval(&model, 0, 0.5, &wrapper_force,
                                      &wrapper_tangent,
                                      &error) == CCX_OK &&
              ccx_model_spring_curve_eval_temperature(
                  &model, 0, 0.5, 0.0, &force, &tangent, &error) == CCX_OK &&
              fabs(wrapper_force - force) < 1.0e-12 &&
              fabs(wrapper_tangent - tangent) < 1.0e-12,
          "常值温度包装接口应与查询温度 0 求值一致");
    ccx_error_init(&error);
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, NAN, &force, &tangent, &error) != CCX_OK &&
              strstr(error.message, "温度") != NULL,
          "非有限温度求值应报错");
    ccx_error_init(&error);
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, NAN, 0.0, &force, &tangent, &error) != CCX_OK &&
              strstr(error.message, "位移") != NULL,
          "非有限位移求值应报错");
    ccx_error_init(&error);
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 9, 0.5, 0.0, &force, &tangent, &error) != CCX_OK &&
              strstr(error.message, "索引") != NULL,
          "无效曲线索引温度求值应报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("spring_nl_temp_softening.inp", softening_curve,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, "软化温度曲线测试输入应解析成功");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 5.0, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 5.0) < 1.0e-12 &&
              fabs(tangent) < 1.0e-12,
          "软化曲线中点切线应线性插值为零");
    CHECK(ccx_model_spring_curve_eval_temperature(
              &model, 0, 0.5, 7.5, &force, &tangent, &error) == CCX_OK &&
              fabs(force - 5.0) < 1.0e-12 &&
              fabs(tangent + 5.0) < 1.0e-12,
          "软化曲线负切线应按温度线性插值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
