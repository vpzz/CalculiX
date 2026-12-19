#include "test_core_common.h"

/*
 * 阶段151：多步几何非线性接触 *MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE/ADD
 * 步快照/延续语义与温度/热膨胀多步接触解析测试。
 */
#define S151_GRID                                                            \
    "*NODE,NSET=NALL\n"                                                      \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                   \
    "*NSET,NSET=NSLAV\n5,6,7,8\n"                                            \
    "*SURFACE,NAME=SMAST\n1,S5\n"                                            \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                 \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"      \
    "*SURFACE INTERACTION,NAME=SI1\n"                                        \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n"
#define S151_MAT "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
#define S151_MAT_EXP                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n0.\n*DENSITY\n1.\n"
#define S151_SEC "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S151_MESH S151_GRID S151_MAT S151_SEC
#define S151_MESH_EXP S151_GRID S151_MAT_EXP S151_SEC
#define S151_NLSTEP "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
#define S151_NLEND "*END STEP\n"
#define S151_REMOVE                                                          \
    "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,SMAST\n"
#define S151_ADD "*MODEL CHANGE,TYPE=CONTACT PAIR,ADD\nSSLAV,SMAST\n"

/* 检查两步 REMOVE/ADD 步快照与三步延续快照，以及频率扰动重复动作兼容。 */
void test_stage151_contact_pair_change_snapshots(void)
{
    const char *two_step = S151_MESH
        S151_NLSTEP S151_REMOVE S151_NLEND
        S151_NLSTEP S151_ADD S151_NLEND;
    const char *three_step = S151_MESH
        S151_NLSTEP S151_REMOVE S151_NLEND
        S151_NLSTEP S151_ADD S151_NLEND
        S151_NLSTEP S151_NLEND;
    const char *frequency = S151_MESH
        "*STEP,PERTURBATION\n" S151_REMOVE S151_ADD
        "*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage151_two_step.inp", two_step, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.static_two_step_nlgeom == 1 &&
              spec.preload_contact_pair_change_count == 1 &&
              spec.preload_contact_pair_changes[0].pair_index == 0 &&
              spec.preload_contact_pair_changes[0].disabled == 1 &&
              spec.contact_pair_change_count == 1 &&
              spec.contact_pair_changes[0].disabled == 0,
          "两步 NLGEOM 应保存第 1 步 REMOVE 快照与第 2 步 ADD");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage151_three_step.inp", three_step, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_three_step_nlgeom == 1 &&
              spec.preload_contact_pair_change_count == 1 &&
              spec.second_contact_pair_change_count == 1 &&
              spec.second_contact_pair_changes[0].disabled == 0 &&
              spec.contact_pair_change_count == 0,
          "三步 NLGEOM 应保留前两步接触对变更快照且第 3 步无新变更");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage151_frequency.inp", frequency, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_pair_change_count == 2 &&
              spec.contact_pair_changes[0].disabled == 1 &&
              spec.contact_pair_changes[1].disabled == 0,
          "频率/扰动频率步应保留同对 REMOVE/ADD 顺序语义");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查多步 NLGEOM 接触温度/初始温度/常值与零热膨胀解析正例。 */
void test_stage151_contact_temperature_parser_positive(void)
{
    const char *zero = S151_MESH_EXP
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,273.\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*TEMPERATURE\nNALL,473.\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n" S151_REMOVE "*END STEP\n";
    const char *expanded = S151_MESH_EXP
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*TEMPERATURE\nNALL,200.\n*END STEP\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage151_temp_zero.inp", zero, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.static_three_step_nlgeom == 1 &&
              spec.preload_temperature_count >= 1 &&
              fabs(spec.preload_temperatures[0].value - 473.0) < 1e-12 &&
              fabs(model.nodes[0].initial_temperature - 273.0) < 1e-12 &&
              spec.second_temperature_count == 0 &&
              spec.temperature_count == 0 &&
              spec.contact_pair_change_count == 1 &&
              spec.contact_pair_changes[0].disabled == 1,
          "多步接触温度步应保存初始温度、步温度快照与第 3 步接触对移除");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage151_temp_expansion.inp",
                             expanded, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_defined &&
              fabs(model.materials[0].expansion) < 1e-15 &&
              model.materials[0].expansion_type == CCX_EXPANSION_ISOTROPIC,
          "多步接触温度解析应接受常值各向同性零热膨胀材料");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查接触对模型变更与温度组合的明确错误边界。 */
void test_stage151_parser_errors(void)
{
    char text[8192];
    const char *temp_base_suffix =
        S151_SEC "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*TEMPERATURE\nNALL,100.\n"
        "*END STEP\n*STEP,NLGEOM\n*STATIC\n1.,1.\n*END STEP\n";

    snprintf(text, sizeof(text), "%s", S151_MESH S151_REMOVE);
    expect_parse_failure("stage151_outside.inp", text, "未结束");
    snprintf(text, sizeof(text), "%s",
             S151_MESH "*STEP\n*STATIC\n" S151_REMOVE "*END STEP\n");
    expect_parse_failure("stage151_linear.inp", text, "仅支持频率");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP S151_REMOVE S151_NLEND);
    expect_parse_failure("stage151_single_nl.inp", text, "两步至五步");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP S151_REMOVE S151_ADD S151_NLEND);
    expect_parse_failure("stage151_repeat.inp", text, "重复或冲突");
    snprintf(text, sizeof(text), "%s",
             S151_MESH "*STEP,NLGEOM\n*STATIC\n"
             "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSMAST,SSLAV\n*END STEP\n");
    expect_parse_failure("stage151_reverse.inp", text, "主从顺序反了");
    snprintf(text, sizeof(text), "%s",
             S151_MESH "*STEP,NLGEOM\n*STATIC\n"
             "*MODEL CHANGE,TYPE=CONTACT PAIR,REMOVE\nSSLAV,NOPE\n*END STEP\n");
    expect_parse_failure("stage151_surface.inp", text, "不存在的面");
    snprintf(text, sizeof(text), "%s",
             S151_MESH "*STEP,NLGEOM\n*STATIC\n"
             "*MODEL CHANGE,TYPE=CONTACT PAIR,FOO=1,REMOVE\n"
             "SSLAV,SMAST\n*END STEP\n");
    expect_parse_failure("stage151_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP
             "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n" S151_REMOVE
             S151_NLEND);
    expect_parse_failure("stage151_mix_element.inp", text, "不能混用");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP "*CHANGE SURFACE BEHAVIOR,INTERACTION=SI1\n"
             "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e9\n"
             S151_REMOVE S151_NLEND);
    expect_parse_failure("stage151_mix_behavior.inp", text, "混用");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP S151_REMOVE S151_NLEND
             S151_NLSTEP "*MODEL CHANGE,TYPE=ELEMENT,REMOVE\n1\n"
             S151_NLEND);
    expect_parse_failure("stage151_mix_cross_step.inp", text, "混用");
    snprintf(text, sizeof(text), "%s",
             S151_MESH S151_NLSTEP S151_REMOVE S151_NLEND
             S151_NLSTEP S151_NLEND S151_NLSTEP S151_NLEND
             S151_NLSTEP S151_NLEND S151_NLSTEP S151_NLEND
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n");
    expect_parse_failure("stage151_sixth.inp", text, "最多支持五个分析步");
    snprintf(text, sizeof(text), "%s%s%s", S151_GRID,
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*EXPANSION\n1.e-5,0.\n2.e-5,100.\n", temp_base_suffix);
    expect_parse_failure("stage151_temp_dependent.inp", text,
                         "常值各向同性线弹性");
    snprintf(text, sizeof(text), "%s%s%s", S151_GRID,
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*EXPANSION\n0.\n*PLASTIC\n10.,0.\n", temp_base_suffix);
    expect_parse_failure("stage151_plastic.inp", text, "材料非线性");
}
