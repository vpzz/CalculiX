#include "test_core_common.h"

/* 阶段156：稳态耦合温度-位移与线性静力+耦合稳态两步混合解析测试。 */
#define S156_MESH                                                              \
    "*NODE,NSET=NALL\n"                                                        \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                    \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"                  \
    "*EXPANSION\n1.E-5\n*CONDUCTIVITY\n1.\n*SPECIFIC HEAT\n1.\n"             \
    "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,STEFAN BOLTZMANN=5.669E-8\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                              \
    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,1000.\n"
#define S156_PRINT                                                             \
    "*NODE PRINT,NSET=NALL\nU,NT\n*EL PRINT,ELSET=EALL\nS\n"
#define S156_STATIC                                                            \
    "*STEP\n*STATIC\n*TEMPERATURE\nNALL,0.\n" S156_PRINT "*END STEP\n"
#define S156_STEADY(DATA)                                                      \
    "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"           \
    DATA "*BOUNDARY\n1,11,11,1000.\n" S156_PRINT "*END STEP\n"

/* 检查单步稳态耦合和静态+耦合稳态两步混合的解析、输出与温度边界保存。 */
void test_stage156_coupled_steady_parser(void)
{
    static const char *const single =
        S156_MESH
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".5,1.\n*BOUNDARY\nNALL,11,11,200.\n" S156_PRINT "*END STEP\n";
    static const char *const mixed =
        S156_MESH S156_STATIC S156_STEADY(".5,1.\n");
    static const char *const mixed_linear =
        S156_MESH S156_STATIC
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n"
        ".25,1.\n*BOUNDARY\n1,11,11,1000.\n" S156_PRINT "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage156_single.inp", single, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 1 && spec.has_coupled == 1 &&
              spec.coupled_steady_state == 1 &&
              spec.static_coupled_steady_two_step == 0 &&
              spec.has_static == 0 && spec.has_preload == 0 &&
              fabs(spec.coupled_initial_increment - 0.5) < 1e-15 &&
              fabs(spec.coupled_time_period - 1.0) < 1e-15,
          "单步 STEADY STATE 耦合标志与时间参数应正确保存");
    CHECK(spec.thermal_boundary_count == 8 && spec.node_print_u == 1 &&
              spec.node_print_nt == 1 && spec.el_print_s == 1 &&
              strcmp(spec.node_print_nset, "NALL") == 0 &&
              strcmp(spec.el_print_elset, "EALL") == 0,
          "稳态耦合温度边界与 U/NT/S 输出请求应保留");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage156_mixed.inp", mixed, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.has_coupled == 1 &&
              spec.coupled_steady_state == 1 &&
              spec.static_coupled_steady_two_step == 1 &&
              spec.has_static == 0 && spec.nlgeom == 1 &&
              spec.has_preload == 1 && spec.preload_from_static == 1 &&
              spec.preload_nlgeom == 0,
          "静态+耦合稳态两步序列应保存混合与继承标志");
    CHECK(spec.preload_temperature_count == 8 &&
              spec.preload_print.node_print_u == 1 &&
              spec.preload_print.node_print_nt == 1 &&
              spec.preload_print.el_print_s == 1 &&
              spec.preload_print.node_print_request_count == 1 &&
              spec.node_print_u == 1 && spec.node_print_nt == 1 &&
              spec.el_print_s == 1 && spec.thermal_boundary_count == 1,
          "第一静力步温度/打印快照与第二耦合步打印/温度边界应分别保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage156_mixed_linear.inp", mixed_linear,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_coupled_steady_two_step == 1 && spec.nlgeom == 0 &&
              fabs(spec.coupled_initial_increment - 0.25) < 1e-15,
          "无 NLGEOM 的静态+耦合稳态两步混合也应接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查位置、序列/组合冲突、数据字段、接触和输出范围错误。 */
void test_stage156_coupled_steady_errors(void)
{
    static const char *const outside =
        S156_MESH "*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n";
    static const char *const transient_mixed =
        S156_MESH S156_STATIC
        "*STEP,NLGEOM\n*COUPLED TEMPERATURE-DISPLACEMENT\n.5,1.\n"
        "*BOUNDARY\n1,11,11,1000.\n*END STEP\n";
    static const char *const nl_first =
        S156_MESH
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,0.\n*END STEP\n"
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\n1,11,11,1000.\n*END STEP\n";
    static const char *const third_step =
        S156_MESH S156_STATIC S156_STEADY(".5,1.\n")
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_data =
        S156_MESH
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5\n"
        "*BOUNDARY\n1,11,11,1000.\n*END STEP\n";
    static const char *const bad_output =
        S156_MESH
        "*STEP\n*COUPLED TEMPERATURE-DISPLACEMENT,STEADY STATE\n.5,1.\n"
        "*BOUNDARY\nNALL,11,11,100.\n*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";

    expect_parse_failure("stage156_outside.inp", outside,
                         "必须位于未结束的 *STEP");
    expect_parse_failure("stage156_transient.inp", transient_mixed,
                         "仅支持 STEADY STATE");
    expect_parse_failure("stage156_nlfirst.inp", nl_first,
                         "第一分析步必须为线性静力");
    expect_parse_failure("stage156_third.inp", third_step,
                         "不支持第三个分析步");
    expect_parse_failure("stage156_data.inp", bad_data,
                         "需要 2 到 4 个字段");
    expect_parse_failure("stage156_output.inp", bad_output,
                         "暂不支持该打印");
}
