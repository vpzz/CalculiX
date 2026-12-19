#include "test_core_common.h"

/* 阶段159：显式罚接触、静力→显式两步与 *CHANGE CONTACT TYPE 解析测试。 */
#define S159_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                        \
    "1,1,1,0\n2,1,0,0\n3,1,0,1\n4,1,1,1\n"                                    \
    "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"                                    \
    "9,0.75,0.75,1\n10,0.75,0.25,1\n11,0.75,0.25,1.5\n12,0.75,0.75,1.5\n"    \
    "13,0.25,0.75,1\n14,0.25,0.25,1\n15,0.25,0.25,1.5\n16,0.25,0.75,1.5\n"    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "2,9,10,11,12,13,14,15,16\n"                                              \
    "*SURFACE,NAME=SSL\n2,S3\n*SURFACE,NAME=SMAST\n1,S5\n"
#define S159_MATERIAL                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.\n*DENSITY\n7.8E-9\n"             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S159_FIX                                                              \
    "*NSET,NSET=NTOP\n11,12,15,16\n*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n"          \
    "4,1,3\n5,1,3\n6,1,3\n7,1,3\n8,1,3\nNTOP,1,2\n"
#define S159_STATIC                                                           \
    "*STEP,NLGEOM\n*STATIC\n1.e-20,1.e-20\n*DLOAD\n2,P5,100.\n"               \
    "*NODE FILE,FREQUENCY=5\nU\n*EL FILE,FREQUENCY=5\nS,NOE\n*END STEP\n"
#define S159_S2S                                                              \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSL,SMAST\n"     \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,3.\n"               \
    "*FRICTION\n0.2,1.e5\n"
#define S159_N2S                                                              \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSL,SMAST\n"        \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,0.1\n"              \
    "*FRICTION\n1.e10,1.e5\n"

/*
 * 检查显式 N2S/S2S 罚接触、LINEAR/HARD 与空白初始增量解析。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_explicit_contact_parser(void)
{
    static const char *const n2s =
        S159_MESH S159_N2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM,INC=100\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*DLOAD\n2,P5,100.\n*NODE PRINT,NSET=NTOP,FREQUENCY=1\nU\n"
        "*END STEP\n";
    static const char *const s2s =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM,INC=100\n*DYNAMIC,EXPLICIT\n1.e-8,1.e-7,,1.e-8\n"
        "*DLOAD\n2,P5,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage159_n2s.inp", n2s, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pair_count == 1 &&
              model.contact_pairs[0].type == 1,
          "显式 NODE TO SURFACE 接触对应解析为类型 1");
    CHECK(spec.dynamic_explicit && spec.nlgeom &&
              fabs(spec.dynamic_initial_increment) < 1.0e-30 &&
              fabs(spec.dynamic_time_period - 2.0e-8) < 1.0e-22 &&
              fabs(spec.dynamic_min_increment) < 1.0e-30,
          "显式空白初始增量应保留为 0 且总时间正确");
    CHECK(model.interactions[0].behavior_linear &&
              model.interactions[0].friction_defined &&
              fabs(model.interactions[0].linear_tension - 0.1) < 1.0e-15 &&
              fabs(model.interactions[0].friction_coefficient - 1.0e10) <
                  1.0,
          "LINEAR 与 *FRICTION 参数应解析保存");
    CHECK(spec.node_print_u && spec.node_print_frequency == 1.0,
          "*NODE PRINT 输出请求应保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage159_s2s.inp", s2s, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pair_count == 1 &&
              model.contact_pairs[0].type == 2,
          "显式 SURFACE TO SURFACE 接触对应解析为类型 2");
    CHECK(spec.dynamic_explicit && spec.nlgeom &&
              fabs(spec.dynamic_initial_increment - 1.0e-8) < 1.0e-22 &&
              fabs(spec.dynamic_min_increment) < 1.0e-30 &&
              fabs(spec.dynamic_max_increment - 1.0e-8) < 1.0e-22,
          "显式 S2S 时间行应保存初始/最大增量且第三字段为空保持 0");
    CHECK(model.interactions[0].behavior_linear &&
              model.interactions[0].friction_defined &&
              fabs(model.interactions[0].friction_coefficient - 0.2) <
                  1.0e-15,
          "显式 S2S LINEAR 与摩擦系数应解析保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查静力预载→显式动力两步与 *CHANGE CONTACT TYPE 解析、输出继承与
 * 频率合并。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_hybrid_change_parser(void)
{
    static const char *const hybrid_n2s =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX S159_STATIC
        "*STEP,NLGEOM,INC=1000\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*CHANGE CONTACT TYPE,TO NODE TO SURFACE\n"
        "*CLOAD\n11,3,-1.\n*END STEP\n";
    static const char *const hybrid_massless =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*STATIC\n1.e-20,1.e-20\n*DLOAD\n2,P5,100.\n"
        "*NODE FILE\nU\n*END STEP\n"
        "*STEP,NLGEOM,INC=1000\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*CHANGE CONTACT TYPE,TO MASSLESS\n"
        "*CONTACT PRINT,FREQUENCY=1000\nCELS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage159_hyb_n2s.inp", hybrid_n2s, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_explicit_two_step == 1 && spec.step_count == 2 &&
              spec.has_preload && spec.preload_from_static &&
              spec.preload_nlgeom && spec.dynamic_explicit,
          "静力预载+显式两步应设置 static_explicit_two_step 标志");
    CHECK(spec.contact_type_change_count == 1 &&
              spec.contact_type_changes[0].step_number == 2 &&
              spec.contact_type_changes[0].target_type == 1,
          "*CHANGE CONTACT TYPE,TO NODE TO SURFACE 应记录第二分析步目标类型 1");
    CHECK(spec.node_file_u && spec.el_file_s &&
              spec.node_file_frequency == 5.0 &&
              spec.el_file_frequency == 5.0 &&
              spec.preload_print.node_file_u,
          "第二显式步应继承第一静力步 NODE FILE/EL FILE 请求与频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage159_hyb_ml.inp", hybrid_massless, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_explicit_two_step == 1 &&
              spec.contact_type_change_count == 1 &&
              spec.contact_type_changes[0].target_type == 3 &&
              spec.contact_print_cels && spec.node_file_u,
          "TO MASSLESS 应记录目标类型 3 并保留继承请求");
    CHECK(fabs(spec.node_file_frequency - 1000.0) < 1.0e-12 &&
              fabs(spec.contact_print_frequency - 1000.0) < 1.0e-12,
          "第二显式步打印 FREQUENCY=1000 应按旧程序单一频率语义合并"
          "文件输出频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查阶段159解析错误边界：静态步/步外/无接触对/未知目标/重复定义、
 * 非 NLGEOM 第二显式步。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_parser_errors(void)
{
    static const char *const static_change =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP\n*STATIC\n*CHANGE CONTACT TYPE,TO MASSLESS\n*END STEP\n";
    static const char *const outside_change =
        S159_MESH S159_S2S S159_MATERIAL
        "*CHANGE CONTACT TYPE,TO MASSLESS\n";
    static const char *const no_contact =
        S159_MESH S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n,1.e-8\n"
        "*CHANGE CONTACT TYPE,TO NODE TO SURFACE\n*END STEP\n";
    static const char *const unknown_target =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n,1.e-8\n"
        "*CHANGE CONTACT TYPE,TO MORTAR\n*END STEP\n";
    static const char *const empty_target =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n,1.e-8\n"
        "*CHANGE CONTACT TYPE\n*END STEP\n";
    static const char *const duplicate_change =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n,1.e-8\n"
        "*CHANGE CONTACT TYPE,TO MASSLESS\n"
        "*CHANGE CONTACT TYPE,TO NODE TO SURFACE\n*END STEP\n";
    static const char *const hybrid_no_nlgeom =
        S159_MESH S159_S2S S159_MATERIAL S159_FIX S159_STATIC
        "*STEP\n*DYNAMIC,EXPLICIT\n,2.e-8\n*END STEP\n";

    expect_parse_failure("stage159_static_change.inp", static_change,
                         "显式动力");
    expect_parse_failure("stage159_outside_change.inp", outside_change,
                         "*STEP");
    expect_parse_failure("stage159_no_contact.inp", no_contact,
                         "*CONTACT PAIR");
    expect_parse_failure("stage159_unknown_target.inp", unknown_target,
                         "不支持");
    expect_parse_failure("stage159_empty_target.inp", empty_target,
                         "目标");
    expect_parse_failure("stage159_duplicate_change.inp", duplicate_change,
                         "重复");
    expect_parse_failure("stage159_hybrid_no_nlgeom.inp", hybrid_no_nlgeom,
                         "NLGEOM");
}
