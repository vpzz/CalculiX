#include "test_core_common.h"

/*
 * 各向异性热膨胀 *EXPANSION,TYPE=ISO/ORTHO/ANISO 的输入解析测试。
 * 包含正例字段/温度数据保存、各类型别名、与各向异性弹性和温度载荷的
 * 组合接受，以及完整错误边界、非实体/二维/非线性/接触组合拒绝。
 */

static const char *const expansion_mesh3d =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";

static const char *const expansion_section_step =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
    "*STEP\n*STATIC\n*END STEP\n";

static const char *const expansion_section =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";

/*
 * 解析带三维立方体网格、指定材料块和可选截面/分析步的输入文本。
 * name：输入文件名；material_block：材料定义块；tail：截面与分析步文本；
 * model、spec：输出模型和分析请求；error：错误对象。
 * 返回值：解析成功返回 CCX_OK，否则返回错误码。
 */
static int parse_expansion_material_case(const char *name,
                                         const char *material_block,
                                         const char *tail, CcxModel *model,
                                         CcxAnalysisSpec *spec,
                                         CcxError *error)
{
    char text[8192];
    int length;

    length = snprintf(text, sizeof(text), "%s%s%s", expansion_mesh3d,
                      material_block, tail);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "构造热膨胀测试输入失败");
        return error->code;
    }
    return parse_text_case(name, text, model, spec, error);
}

/*
 * 检查 *EXPANSION 类型别名、常值/温度数据行和 ZERO 的正例解析。
 */
void test_expansion_anisotropic_parser_positive(void)
{
    static const char *const iso_default =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,ZERO=10.\n1.5e-5\n";
    static const char *const ortho_const =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=5.\n1e-5,2e-5,3e-5\n";
    static const char *const ortho_alias_temperature =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ORTHOTROPIC,ZERO=20.\n"
        "1e-5,2e-5,3e-5,0.\n2e-5,4e-5,6e-5,100.\n";
    static const char *const aniso_const =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISO,ZERO=0.\n"
        "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6\n";
    static const char *const aniso_alias_temperature =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ANISOTROPIC\n"
        "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6,10.\n"
        "2e-5,4e-5,6e-5,8e-6,1e-5,1.2e-5,110.\n";
    static const char *const iso_alias_temperature =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,TYPE=ISOTROPIC,ZERO=0.\n1e-5,0.\n2e-5,100.\n";
    static const char *const aniso_elastic_iso_expansion =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "300000.,110000.,320000.,130000.,140000.,350000.,"
        "160000.,170000.,180000.,390000.,200000.,210000.,"
        "220000.,230000.,440000.,250000.,260000.,270000.,"
        "280000.,290000.,500000.\n"
        "*EXPANSION\n2e-5\n";
    static const char *const expansion_before_elastic =
        "*MATERIAL,NAME=M\n*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n"
        "*ELASTIC,TYPE=ORTHO\n"
        "1000.,300.,2000.,200.,250.,3000.,400.,500.,600.\n";
    static const char *const engineering_expansion =
        "*MATERIAL,NAME=M\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n"
        "*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n";
    static const char *const temperature_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_iso_default.inp", iso_default, expansion_section_step, &model,
        &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_defined == 1 &&
              model.materials[0].expansion_type ==
                  CCX_EXPANSION_ISOTROPIC &&
              fabs(model.materials[0].expansion - 1.5e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_zero - 10.0) < 1.0e-12 &&
              fabs(model.materials[0].expansion_vector[0] - 1.5e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_vector[1] - 1.5e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_vector[2] - 1.5e-5) < 1.0e-16 &&
              model.materials[0].expansion_vector[3] == 0.0,
          "默认 TYPE=ISO 应保存各向同性常膨胀系数和 ZERO");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_ortho_const.inp", ortho_const, expansion_section_step, &model,
        &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ORTHOTROPIC &&
              fabs(model.materials[0].expansion_vector[0] - 1e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_vector[1] - 2e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_vector[2] - 3e-5) < 1.0e-16 &&
              model.materials[0].expansion_vector[3] == 0.0 &&
              model.materials[0].expansion_vector[5] == 0.0,
          "TYPE=ORTHO 应保存三个正分量并把高阶分量清零");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_ortho_alias.inp", ortho_alias_temperature,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ORTHOTROPIC &&
              model.materials[0].expansion_temperature_dependent == 1 &&
              model.materials[0].expansion_point_count == 2 &&
              fabs(model.materials[0].expansion_points[0].temperature) <
                  1.0e-12 &&
              fabs(model.materials[0].expansion_points[1].coefficients[2] -
                   6e-5) < 1.0e-16 &&
              fabs(model.materials[0].expansion_points[1].expansion - 2e-5) <
                  1.0e-16 &&
              fabs(model.materials[0].expansion_zero - 20.0) < 1.0e-12,
          "TYPE=ORTHOTROPIC 温度点应保存温度和三分量系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_aniso_const.inp", aniso_const, expansion_section_step, &model,
        &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ANISOTROPIC &&
              fabs(model.materials[0].expansion_vector[3] - 4e-6) < 1.0e-18 &&
              fabs(model.materials[0].expansion_vector[4] - 5e-6) < 1.0e-18 &&
              fabs(model.materials[0].expansion_vector[5] - 6e-6) < 1.0e-18,
          "TYPE=ANISO 应保存六个分量的常膨胀系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_aniso_alias.inp", aniso_alias_temperature,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ANISOTROPIC &&
              model.materials[0].expansion_point_count == 2 &&
              fabs(model.materials[0].expansion_points[1].coefficients[3] -
                   8e-6) < 1.0e-18 &&
              fabs(model.materials[0].expansion_points[1].coefficients[5] -
                   1.2e-5) < 1.0e-18,
          "TYPE=ANISOTROPIC 温度点应保存六个系数和温度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "exp_iso_alias_like.inp", iso_alias_temperature,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ISOTROPIC &&
              model.materials[0].expansion_point_count == 2 &&
              fabs(model.materials[0].expansion_points[1].expansion - 2e-5) <
                  1.0e-16,
          "TYPE=ISOTROPIC 温度数据点应使用兼容标量字段保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性弹性与 *EXPANSION、*TEMPERATURE 组合在三维实体上接受。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "aniso_elastic_expansion.inp", aniso_elastic_iso_expansion,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              model.materials[0].expansion_defined == 1,
          "各向异性弹性材料应接受常值 *EXPANSION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "aniso_elastic_temperature.inp", aniso_elastic_iso_expansion,
        temperature_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              spec.temperature_count == model.node_count,
          "各向异性弹性实体应接受温度载荷输入");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "expansion_before_elastic.inp", expansion_before_elastic,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type == CCX_EXPANSION_ORTHOTROPIC &&
              model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC,
          "*EXPANSION 先于各向异性弹性定义应允许");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_expansion_material_case(
        "engineering_expansion_ok.inp", engineering_expansion,
        expansion_section_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].expansion_type ==
                  CCX_EXPANSION_ORTHOTROPIC,
          "工程常数实体应接受 *EXPANSION,TYPE=ORTHO");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EXPANSION 各类非法输入、组合限制与二维面外剪拒绝。
 */
void test_expansion_anisotropic_parser_errors(void)
{
    static const char *const mat_iso =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[8192];
    int length;
    int status;

    /* 未知 TYPE 与字段数不符。 */
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=SPHERICAL\n1e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造未知 TYPE 输入失败");
    expect_parse_failure("exp_bad_type.inp", text, "TYPE");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5,2e-5,3e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 ISO 字段过多输入失败");
    expect_parse_failure("exp_iso_extra.inp", text, "需要");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ORTHO\n1e-5,2e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 ORTHO 字段不足输入失败");
    expect_parse_failure("exp_ortho_missing.inp", text, "需要");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5,4e-5,5e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 ORTHO 字段过多输入失败");
    expect_parse_failure("exp_ortho_extra.inp", text, "需要");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ANISO\n1e-5,2e-5,3e-5,4e-6,5e-6\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 ANISO 字段不足输入失败");
    expect_parse_failure("exp_aniso_missing.inp", text, "需要");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ANISO\n"
                      "1e-5,2e-5,3e-5,4e-6,5e-6,6e-6,7e-6,10.\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 ANISO 字段过多输入失败");
    expect_parse_failure("exp_aniso_extra.inp", text, "需要");

    /* 非有限数、ZERO 非有限和缺少 *MATERIAL。 */
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ORTHO\n1e-5,1e999,3e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造非有限系数输入失败");
    expect_parse_failure("exp_nonfinite.inp", text, "有限数");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION,TYPE=ORTHO,ZERO=nan\n"
                      "1e-5,2e-5,3e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造非有限 ZERO 输入失败");
    expect_parse_failure("exp_zero_nonfinite.inp", text, "ZERO");
    length = snprintf(text, sizeof(text),
                      "%s*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n%s",
                      expansion_mesh3d, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造缺少 MATERIAL 输入失败");
    expect_parse_failure("exp_no_material.inp", text, "*MATERIAL");

    /* 位于 *STEP 之后、重复定义、常值与温度混用、温度非递增与空数据。 */
    length = snprintf(text, sizeof(text),
                      "%s%s%s*STEP\n*STATIC\n*EXPANSION\n1e-5\n*END STEP\n",
                      expansion_mesh3d, mat_iso, expansion_section);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造步内 EXPANSION 输入失败");
    expect_parse_failure("exp_in_step.inp", text, "*STEP");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5\n*EXPANSION\n2e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造重复 EXPANSION 输入失败");
    expect_parse_failure("exp_duplicate.inp", text, "重复定义");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5\n2e-5,100.\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造常值后温度行输入失败");
    expect_parse_failure("exp_const_then_temp.inp", text, "混合");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5,0.\n2e-5\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造温度行后常值输入失败");
    expect_parse_failure("exp_temp_then_const.inp", text, "混合");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5,100.\n2e-5,100.\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造重复温度输入失败");
    expect_parse_failure("exp_temp_equal.inp", text, "递增");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n1e-5,100.\n2e-5,50.\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造温度递减输入失败");
    expect_parse_failure("exp_temp_decreasing.inp", text, "递增");
    length = snprintf(text, sizeof(text),
                      "%s%s*EXPANSION\n%s",
                      expansion_mesh3d, mat_iso, expansion_section_step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造空 EXPANSION 输入失败");
    expect_parse_failure("exp_empty.inp", text, "数据行");

    /* 桁架/梁拒绝各向异性热膨胀，壳接受各向异性与正交各向异性膨胀。 */
    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "%s*EXPANSION,TYPE=ORTHO\n1e-5,1e-5,1e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        mat_iso);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造桁架各向异性膨胀输入失败");
    expect_parse_failure("exp_truss_ortho.inp", text, "只支持实体单元");
    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "%s*EXPANSION,TYPE=ANISO\n1e-5,2e-5,3e-5,0,0,0\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        mat_iso);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造壳各向异性膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("exp_shell_aniso_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_type ==
                  CCX_EXPANSION_ANISOTROPIC &&
              fabs(model.materials[0].expansion_vector[3] - 0.) < 1.0e-18,
          "壳单元应接受 ANISO 热膨胀并保存六分量系数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "%s*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        mat_iso);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造梁各向异性膨胀输入失败");
    expect_parse_failure("exp_beam_ortho.inp", text, "只支持实体单元");

    /* 各向异性膨胀与非弹性材料及接触/绑定、NLGEOM 组合拒绝。 */
    {
        static const char *const plastic_block =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n"
            "*PLASTIC\n200.,0.\n";
        static const char *const creep_block =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*EXPANSION,TYPE=ANISO\n1e-5,2e-5,3e-5,0,0,0\n"
            "*CREEP,LAW=NORTON\n1.,2.\n";
        static const char *const hyper_block =
            "*MATERIAL,NAME=M\n*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n"
            "*HYPERELASTIC,NEO HOOKE\n0.5,0.01\n";
        static const char *const foam_block =
            "*MATERIAL,NAME=M\n*EXPANSION,TYPE=ANISO\n"
            "1e-5,2e-5,3e-5,0,0,0\n*HYPERFOAM,N=1\n1.,1.,0.2\n";

        length = snprintf(text, sizeof(text), "%s%s%s", expansion_mesh3d,
                          plastic_block, expansion_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造塑性组合输入失败");
        expect_parse_failure("exp_plastic.inp", text, "PLASTIC");
        length = snprintf(text, sizeof(text), "%s%s%s", expansion_mesh3d,
                          creep_block, expansion_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造蠕变组合输入失败");
        expect_parse_failure("exp_creep.inp", text, "CREEP");
        length = snprintf(text, sizeof(text),
                          "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
                          "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
                          "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                          "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                          hyper_block);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造超弹性组合输入失败");
        expect_parse_failure("exp_hyperelastic.inp", text, "各向异性热膨胀");
        length = snprintf(text, sizeof(text),
                          "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
                          "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
                          "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                          "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                          foam_block);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造泡沫超弹性组合输入失败");
        expect_parse_failure("exp_hyperfoam.inp", text, "各向异性热膨胀");
    }
    {
        static const char *const ortho_mat =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*EXPANSION,TYPE=ORTHO\n1e-5,2e-5,3e-5\n";
        length = snprintf(
            text, sizeof(text),
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
            "*SURFACE,NAME=SMAST\n1,S1\n"
            "*TIE,NAME=T1\nSSLAV,SMAST\n"
            "*STEP\n*STATIC\n*END STEP\n",
            ortho_mat);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造绑定组合输入失败");
        expect_parse_failure("exp_tie.inp", text, "接触或绑定");
        length = snprintf(
            text, sizeof(text),
            "%s%s%s*STEP,NLGEOM\n*STATIC\n*END STEP\n", expansion_mesh3d,
            ortho_mat, expansion_section);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造 NLGEOM 组合输入失败");
        expect_parse_failure("exp_nlgeom.inp", text, "线性静力");
    }

    /* 二维实体 ANISO 面外剪系数非零拒绝，ORTHO 与零面外剪 ANISO 接受。 */
    {
        static const char *const plane_mesh =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n";
        static const char *const mat_plane =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
        static const char *const plane_section_step =
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*STEP\n*STATIC\n*END STEP\n";

        length = snprintf(text, sizeof(text),
                          "%s%s*EXPANSION,TYPE=ANISO\n"
                          "1e-5,2e-5,3e-5,4e-6,1e-6,0.\n%s",
                          plane_mesh, mat_plane, plane_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造二维面外剪 xz 输入失败");
        expect_parse_failure("exp_2d_aniso_xz.inp", text, "二维实体");
        length = snprintf(text, sizeof(text),
                          "%s%s*EXPANSION,TYPE=ANISO\n"
                          "1e-5,2e-5,3e-5,4e-6,0.,1e-6\n%s",
                          plane_mesh, mat_plane, plane_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造二维面外剪 yz 输入失败");
        expect_parse_failure("exp_2d_aniso_yz.inp", text, "二维实体");

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        length = snprintf(text, sizeof(text),
                          "%s%s*EXPANSION,TYPE=ANISO\n"
                          "1e-5,2e-5,3e-5,4e-6,0.,0.\n%s",
                          plane_mesh, mat_plane, plane_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造二维面内剪 ANISO 输入失败");
        status = parse_text_case("exp_2d_aniso_ok.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.materials[0].expansion_type ==
                      CCX_EXPANSION_ANISOTROPIC &&
                  fabs(model.materials[0].expansion_vector[3] - 4e-6) <
                      1.0e-18,
              "二维实体应接受面内剪非零且面外剪为零的 ANISO 膨胀");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        length = snprintf(text, sizeof(text),
                          "%s%s*EXPANSION,TYPE=ORTHO\n"
                          "1e-5,2e-5,3e-5\n%s",
                          plane_mesh, mat_plane, plane_section_step);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造二维 ORTHO 输入失败");
        status = parse_text_case("exp_2d_ortho_ok.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.materials[0].expansion_type ==
                  CCX_EXPANSION_ORTHOTROPIC,
              "二维实体应接受三分量 ORTHO 膨胀");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
