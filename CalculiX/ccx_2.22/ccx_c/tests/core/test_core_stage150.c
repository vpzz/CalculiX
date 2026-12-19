#include "test_core_common.h"

/*
 * 阶段150：多步几何非线性接触 *CHANGE SURFACE BEHAVIOR / *CHANGE FRICTION
 * 解析、跨步生效快照与错误边界测试。
 */
#define S150_MESH                                                             \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NSLAV\n5,6,7,8\n"                                             \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\n1,1,3\n"               \
    "*SURFACE,NAME=SMAST\n1,S5\n"                                             \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                  \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"       \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.e9\n"                     \
    "*FRICTION\n.0001,1.e3\n"
#define S150_STATIC "*STATIC,DIRECT\n1.,1.\n"
#define S150_NLSTEP "*STEP,NLGEOM\n" S150_STATIC "*END STEP\n"
#define S150_LINSTEP "*STEP\n" S150_STATIC
#define S150_STEP1 S150_MESH S150_NLSTEP
#define S150_STEP2 S150_STEP1 S150_LINSTEP

/* 检查 *CHANGE SURFACE BEHAVIOR 解析、原定义不变与按步构造交互参数。 */
void test_stage150_contact_behavior_parser_positive(void)
{
    static const char *const text =
        S150_STEP1 "*STEP\n" S150_STATIC
        "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n"
        "*END STEP\n";
    static const char *const snapshot =
        S150_MESH "*STEP,NLGEOM\n" S150_STATIC
        "*NODE FILE,FREQUENCY=1\nU\n*CONTACT FILE\nCDISP,CSTRESS\n"
        "*END STEP\n*STEP\n" S150_STATIC "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSurfaceInteraction *interactions = NULL;
    ccx_int count = 0;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage150_snapshot.inp", snapshot, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.static_two_step_nlgeom == 1 &&
              spec.preload_print.contact_file_cdisp == 1 &&
              spec.preload_print.contact_file_cstress == 1,
          "两步 NLGEOM 应记录接触文件输出快照与序列标记");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage150_behavior.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(spec.contact_behavior_change_count == 1, "应记录一条行为变更");
    CHECK(spec.contact_behavior_changes[0].kind ==
                  CCX_CONTACT_CHANGE_BEHAVIOR &&
              spec.contact_behavior_changes[0].step_number == 2 &&
              spec.contact_behavior_changes[0].behavior_linear == 1 &&
              fabs(spec.contact_behavior_changes[0].normal_stiffness -
                   1.0e9) < 1.0,
          "行为变更应记录第 2 步线性刚度参数");
    CHECK(model.interactions[0].behavior_tied == 1 &&
              model.interactions[0].behavior_linear == 0 &&
              fabs(model.interactions[0].normal_stiffness - 1.0e9) < 1.0,
          "解析行为变更不得修改模型原始相互作用");
    status = ccx_analysis_build_step_interactions(&model, &spec, 1,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(count == 1 && interactions[0].behavior_tied == 1,
          "第 1 步相互作用应保持初始 TIED 行为");
    ccx_analysis_free_step_interactions(interactions, count);
    interactions = NULL;
    status = ccx_analysis_build_step_interactions(&model, &spec, 2,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(count == 1 && interactions[0].behavior_linear == 1 &&
              interactions[0].behavior_tied == 0 &&
              fabs(interactions[0].normal_stiffness - 1.0e9) < 1.0,
          "第 2 步相互作用应切换为 LINEAR 行为");
    ccx_analysis_free_step_interactions(interactions, count);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 *CHANGE FRICTION 五步累计生效、原参数保持及表格/指数行为深拷贝。 */
void test_stage150_contact_friction_and_table_positive(void)
{
    static const char *const friction =
        S150_STEP1 "*STEP\n" S150_STATIC "*END STEP\n"
        "*STEP\n" S150_STATIC "*END STEP\n"
        "*STEP\n" S150_STATIC
        "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.2,1.e3\n"
        "*END STEP\n*STEP\n" S150_STATIC "*END STEP\n";
    static const char *const behavior =
        S150_STEP1 "*STEP\n" S150_STATIC
        "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
        "1.e-4,10.\n*END STEP\n"
        "*STEP\n" S150_STATIC
        "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n10.,0.001\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSurfaceInteraction *interactions = NULL;
    ccx_int count = 0;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage150_friction.inp", friction, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(spec.contact_behavior_change_count == 1, "应记录一条摩擦变更");
    CHECK(spec.contact_behavior_changes[0].kind ==
                  CCX_CONTACT_CHANGE_FRICTION &&
              spec.contact_behavior_changes[0].step_number == 4 &&
              fabs(spec.contact_behavior_changes[0].friction_coefficient -
                   0.2) < 1e-15 &&
              fabs(spec.contact_behavior_changes[0].friction_stiffness -
                   1.0e3) < 1e-12,
          "摩擦变更应记录第 4 步系数与刚度");
    CHECK(fabs(model.interactions[0].friction_coefficient - 0.0001) <
              1e-15 &&
              fabs(model.interactions[0].friction_stiffness - 1.0e3) <
                  1e-12,
          "解析摩擦变更不得修改模型原始摩擦参数");
    status = ccx_analysis_build_step_interactions(&model, &spec, 3,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(interactions[0].friction_coefficient - 0.0001) < 1e-15,
          "第 3 步剪切前的摩擦系数应保持初始值");
    ccx_analysis_free_step_interactions(interactions, count);
    interactions = NULL;
    status = ccx_analysis_build_step_interactions(&model, &spec, 4,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(interactions[0].friction_coefficient - 0.2) < 1e-15 &&
              fabs(interactions[0].friction_stiffness - 1.0e3) < 1e-12,
          "第 4 步应使用变更后的摩擦系数与刚度");
    ccx_analysis_free_step_interactions(interactions, count);
    interactions = NULL;
    status = ccx_analysis_build_step_interactions(&model, &spec, 5,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(interactions[0].friction_coefficient - 0.2) < 1e-15,
          "变更应持续生效到第 5 步");
    ccx_analysis_free_step_interactions(interactions, count);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage150_behavior_laws.inp", behavior, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_behavior_change_count == 2 &&
              spec.contact_behavior_changes[0].behavior_exponential == 1 &&
              spec.contact_behavior_changes[1].behavior_tabular == 1 &&
              spec.contact_behavior_changes[1].tabular_count == 2,
          "指数与表格行为变更应按步记录并深拷贝表格点");
    status = ccx_analysis_build_step_interactions(&model, &spec, 2,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(interactions[0].behavior_exponential == 1 &&
              fabs(interactions[0].exponential_p0 - 10.0) < 1e-15,
          "第 2 步应使用指数行为参数");
    ccx_analysis_free_step_interactions(interactions, count);
    interactions = NULL;
    status = ccx_analysis_build_step_interactions(&model, &spec, 3,
                                                  &interactions, &count,
                                                  &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(interactions[0].behavior_tabular == 1 &&
              interactions[0].tabular_count == 2 &&
              fabs(interactions[0].tabular_points[1].pressure - 10.0) <
                  1e-15,
          "第 3 步应切换表格行为并保留表格点");
    ccx_analysis_free_step_interactions(interactions, count);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查四步接触 + 用户 *EQUATION 组合解析。 */
void test_stage150_equation_contact_parser_positive(void)
{
    static const char *const text =
        S150_MESH "*EQUATION\n2\n4,3,1.,3,3,-1.\n"
        "*STEP,NLGEOM\n" S150_STATIC "*END STEP\n"
        "*STEP,NLGEOM\n" S150_STATIC "*END STEP\n"
        "*STEP,NLGEOM\n" S150_STATIC "*END STEP\n"
        "*STEP,NLGEOM\n" S150_STATIC "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage150_equation.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_four_step_nlgeom == 1 && spec.step_count == 4 &&
              model.equation_count == 1 && model.contact_pair_count == 1,
          "四步 NLGEOM 接触与用户方程组合应正常解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 *CHANGE 接触变更的选项、交互、数据、位置、重复与组合错误。 */
void test_stage150_contact_change_parser_errors(void)
{
    typedef struct S150ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S150ErrorCase;
    static const S150ErrorCase cases[] = {
        {"stage150_before_step.inp",
         S150_MESH "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n",
         "必须位于未结束的 *STEP 内"},
        {"stage150_after_step.inp",
         S150_STEP1 "*CHANGE FRICTION,INTERACTION=SI1\n"
         "*FRICTION\n0.2,1.e3\n", "分析步结束"},
        {"stage150_missing_option.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n*END STEP\n",
         "缺少非空 INTERACTION"},
        {"stage150_unknown_interaction.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI9\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n*END STEP\n",
         "不存在的相互作用"},
        {"stage150_unused_interaction.inp",
         S150_MESH "*SURFACE INTERACTION,NAME=SI2\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n"
         S150_NLSTEP S150_LINSTEP
         "*CHANGE FRICTION,INTERACTION=SI2\n"
         "*FRICTION\n0.2,1.e3\n", "未被任何 *CONTACT PAIR 引用"},
        {"stage150_bad_option.inp",
         S150_STEP2 "*CHANGE FRICTION,INTERACTION=SI1,FOO=1\n"
         "*FRICTION\n0.2,1.e3\n*END STEP\n", "不支持选项"},
        {"stage150_missing_behavior_kw.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n*END STEP\n",
         "必须紧跟 *SURFACE BEHAVIOR"},
        {"stage150_missing_friction_kw.inp",
         S150_STEP2 "*CHANGE FRICTION,INTERACTION=SI1\n*END STEP\n",
         "必须紧跟 *FRICTION"},
        {"stage150_unknown_behavior.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=FOO\n1.e9\n*END STEP\n",
         "只支持"},
        {"stage150_missing_data.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n*END STEP\n",
         "需要且只能有一行数据"},
        {"stage150_bad_stiffness.inp",
         S150_STEP2 "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n-1.\n*END STEP\n",
         "需要正法向刚度"},
        {"stage150_bad_friction.inp",
         S150_STEP2 "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n"
         "-1.,1.e3\n*END STEP\n", "*FRICTION"},
        {"stage150_duplicate.inp",
         S150_STEP2 "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.2,1.e3\n"
         "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.3,1.e3\n*END STEP\n",
         "重复定义"},
        {"stage150_behavior_in_step.inp",
         S150_MESH "*STEP,NLGEOM\n" S150_STATIC
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n"
         "*END STEP\n", "必须位于 *STEP 之前"},
        {"stage150_single_step.inp",
         S150_MESH "*STEP,NLGEOM\n" S150_STATIC
         "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.2,1.e3\n"
         "*END STEP\n", "两步至五步"},
        {"stage150_model_change_combo.inp",
         S150_STEP2 "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
         "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.2,1.e3\n"
         "*END STEP\n", "暂不支持与元素或截面模型变更组合"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
