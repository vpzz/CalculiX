#include "test_core_common.h"

/*
 * 阶段129 *EL FILE,SECTION FORCES 与 *NODE FILE,OUTPUT=2D 解析测试。
 */
#define S129_BASE                                                            \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"                                  \
    "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"                                \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"                              \
    "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n0.2,0.1\n"         \
    "0.,1.,0.\n"                                                           \
    "*BOUNDARY\n2,1,6\n"

/* 检查 SECTION FORCES 正例、大小写/别名、组合输出与子步字段复位。 */
void test_stage129_section_forces_parser_positive(void)
{
    static const char *const combined =
        S129_BASE
        "*STEP\n*STATIC\n*CLOAD\n1,2,3.\n"
        "*NODE FILE,OUTPUT=2D,FREQUENCY=2\nU\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=3\nS,E,ME\n"
        "*EL FILE,SECTION FORCES,FREQUENCY=2,OUTPUT=2D\nS,NOE\n"
        "*END STEP\n";
    static const char *const compact =
        S129_BASE
        "*STEP\n*STATIC\n*el file,sectionforces,output=2d\ns,noe\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage129_combined.inp", combined, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_file_u && spec.el_file_section_forces && spec.el_file_s &&
              spec.el_file_noe && spec.el_file_frequency == 2 &&
              spec.el_print_s && spec.el_print_e && spec.el_print_me &&
              spec.el_print_frequency == 3.0 &&
              strcmp(spec.el_print_elset, "EALL") == 0,
          "SECTION FORCES 应与 OUTPUT=2D、NOE、频率和 *EL PRINT 共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage129_compact.inp", compact, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_section_forces && spec.el_file_s && spec.el_file_noe,
          "section forces/sectionforces 别名与大小写应被接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 SECTION FORCES 与 OUTPUT=2D/非梁/非静力/非法选项的错误边界。 */
void test_stage129_section_forces_parser_errors(void)
{
    static const char *const no_stress =
        S129_BASE
        "*STEP\n*STATIC\n*EL FILE,SECTION FORCES\nE\n*END STEP\n";
    static const char *const output_3d =
        S129_BASE
        "*STEP\n*STATIC\n*EL FILE,SECTION FORCES,OUTPUT=3D\nS\n"
        "*END STEP\n";
    static const char *const dynamic_step =
        S129_BASE
        "*STEP\n*DYNAMIC\n0.1,1.\n*EL FILE,SECTION FORCES\nS\n*END STEP\n";
    static const char *const nlgeom_step =
        S129_BASE
        "*STEP,NLGEOM\n*STATIC\n*EL FILE,SECTION FORCES\nS\n*END STEP\n";
    static const char *const bad_global =
        S129_BASE
        "*STEP\n*STATIC\n*EL FILE,GLOBAL=YES\nS\n*END STEP\n";
    static const char *const truss_model =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.01\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*EL FILE,SECTION FORCES\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    expect_parse_failure("stage129_no_s.inp", no_stress,
                         "需要同时请求 S 输出");
    expect_parse_failure("stage129_output3d.inp", output_3d,
                         "与 OUTPUT=3D 互斥");
    expect_parse_failure("stage129_dynamic.inp", dynamic_step,
                         "仅支持线性静力分析步");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage129_nlgeom.inp", nlgeom_step, &model,
                             &spec, &error);
    CHECK(status == CCX_OK,
          "NLGEOM SECTION FORCES 应在解析阶段接受");
    CHECK(status == CCX_OK && spec.el_file_section_forces && spec.el_file_s,
          "NLGEOM SECTION FORCES 请求标志应保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    expect_parse_failure("stage129_global.inp", bad_global,
                         "不支持选项 GLOBAL");
    status = run_static_text_case("stage129_truss.inp", truss_model, &model,
                                  &spec, &result, &error);
    CHECK(status != CCX_OK && strstr(error.message, "仅支持梁单元") != NULL,
          "非梁单元的 SECTION FORCES 应明确拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
