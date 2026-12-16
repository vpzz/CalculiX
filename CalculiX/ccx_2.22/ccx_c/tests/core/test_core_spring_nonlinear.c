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
             "%s*SPRING,ELSET=EALL,NONLINEAR\n0.,0.,20.\n10.,1.\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", bad_header);
    expect_parse_failure("spring_nl_temperature.inp", text, "温度相关曲线");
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
