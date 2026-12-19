#include "test_core_common.h"

/*
 * 检查 *EL PRINT,ME 与 *EL FILE,ME 的解析正反例、组合分量、ELSET/FREQUENCY
 * 预载快照与第二分析步复位、TOTALS 组合拒绝及未支持分量保持拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage97_me_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const preload_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,3\n";
    static const char *const modal_base =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,DIRECT\n0.1,1.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL,FREQUENCY=1\nS,E,me\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage97_me_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_me && spec.el_print_e && spec.el_print_s &&
              strcmp(spec.el_print_elset, "EALL") == 0 &&
              spec.el_print_frequency == 1.0,
          "静力 *EL PRINT 的 E/ME/S 组合应解析并保存集合与频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nME\n*END STEP\n"
             "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage97_me_reset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_dynamic && !spec.el_print_me,
          "第二分析步应复位 *EL PRINT,ME 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nE,ME\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n", preload_prefix);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage97_me_preload.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload && spec.preload_print.el_print_me &&
              spec.preload_print.el_print_e && !spec.el_print_me,
          "预载步 *EL PRINT,ME 应写入快照且第二分析步当前请求复位");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*EL PRINT,ELSET=ES,TOTALS=YES\n"
             "ME\n*END STEP\n", modal_base);
    expect_parse_failure("stage97_me_totals.inp", text, "不支持 ME");

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nME,UNKNOWN\n*END STEP\n", base);
    expect_parse_failure("stage97_me_unknown.inp", text, "不支持输出项");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nTHE\n*END STEP\n", base);
    expect_parse_failure("stage97_print_the.inp", text, "THE 输出尚未实现");
    snprintf(text, sizeof(text), "%s*EL PRINT,ELSET=EALL\nME\n", base);
    expect_parse_failure("stage97_me_outside.inp", text, "必须位于");
}

/*
 * 检查 *EL FILE,ME 的静力解析、第二分析步复位与非静力步拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage97_el_file_me_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    char text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL FILE\nME,S\n*END STEP\n"
             "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage97_file_me_reset.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_s && !spec.el_file_me && !spec.el_file_e,
          "静力 *EL FILE,ME 应解析且第二分析步复位");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*EL FILE\nME\n*END STEP\n", base);
    expect_parse_failure("stage97_file_me_dynamic.inp", text, "静力");
    snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n"
             "*EL FILE\nME\n*END STEP\n", base);
    expect_parse_failure("stage97_file_me_frequency.inp", text, "静力");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL FILE\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage97_file_empty.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_s && !spec.el_file_me && !spec.el_file_e,
          "空 *EL FILE 应作为无分量文件请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查温升三维实体 *EL PRINT E,ME,S 的积分点机械应变关系、DAT 块标题与
 * 顺序，*EL FILE,ME 独立写出 MESTRAIN 块，以及无热应变/非线性静力路径
 * 与缺失结果数组的明确报错。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage97_me_numeric_output(void)
{
    static const char *const heated =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,ZERO=0.\n1.e-4\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\nNALL,1,1\n1,2,3\n3,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=1\nE,ME,S\n*END STEP\n";
    static const char *const heated_file =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION,ZERO=0.\n1.e-4\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\nNALL,1,1\n1,2,3\n3,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL FILE\nME\n*END STEP\n";
    static const char *const truss_no_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1000.\n"
        "*EL PRINT,ELSET=EALL\nE,ME\n*END STEP\n";
    static const char *const truss_nlgeom =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*EL PRINT,ELSET=EALL\nE,ME\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    double max_diff = 0.0;
    int i;
    int status;

    status = run_static_text_case("stage97_heated.inp", heated, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_mechanical_strain != NULL,
            "温升实体结果应包含积分点机械应变");
    for (i = 0; i < result.element_ip_count[0] * 6; ++i) {
        double thermal =
            result.element_strain[i] - result.element_mechanical_strain[i];
        double expected = (i % 6 < 3) ? 1.0e-2 : 0.0;
        max_diff = fmax(max_diff, fabs(thermal - expected));
    }
    CHECK(max_diff < 1.0e-12, "温升实体 E-ME 应等于热应变");
    snprintf(base, sizeof(base), "%s/stage97_heated", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    CHECK(file_contains(dat_path,
                        "mechanical strains (elem, integ.pnt.,exx,eyy,ezz,"
                        "exy,exz,eyz) for set EALL and time"),
          "DAT 应写出与旧程序一致的 ME 块标题");
    CHECK(file_contains(dat_path, "-1.000000E-02"),
          "DAT ME 块应输出扣除热应变后的机械应变数值");
    {
        int e_line = file_line_with(dat_path, "strains (elem, integ.pnt.,");
        int me_line = file_line_with(dat_path,
                                     "mechanical strains (elem, integ.pnt.,");
        int s_line = file_line_with(dat_path, "stresses (elem, integ.pnt.,");
        CHECK(e_line > 0 && me_line > e_line && s_line > me_line,
              "DAT 块顺序应为 E、ME、S");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("stage97_heated_file.inp", heated_file,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/stage97_heated_file", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  MESTRAIN    6    1") &&
              !file_contains(frd_path, " -4  TOSTRAIN") &&
              !file_contains(frd_path, " -4  THSTRAIN"),
          "*EL FILE,ME 独立请求应只写 MESTRAIN 块");
    REQUIRE(read_frd_last_node_value(frd_path, "MESTRAIN", 1, 0, &value),
            "FRD MESTRAIN 块应包含节点 1");
    CHECK(fabs(value + 1.0e-2) < 1.0e-9, "节点 1 MEXX 应为 -0.01");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("stage97_truss.inp", truss_no_thermal,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_mechanical_strain != NULL,
            "无温升桁架结果应包含机械应变");
    CHECK(fabs(result.element_mechanical_strain[0] -
               result.element_strain[0]) < 1.0e-15,
          "无温升时 ME 应等于 E");
    snprintf(base, sizeof(base), "%s/stage97_truss", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    CHECK(file_contains(dat_path, "mechanical strains (elem, integ.pnt.,") &&
              !file_contains(dat_path, "stresses (elem, integ.pnt.,"),
          "未请求 S 时不应写出应力块");
    {
        double *saved = result.element_mechanical_strain;
        result.element_mechanical_strain = NULL;
        ccx_output_write_results(&model, &spec, &result, base, &error);
        CHECK(strstr(error.message, "缺少") != NULL,
              "缺少机械应变数组时应明确报错而非输出零值");
        result.element_mechanical_strain = saved;
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("stage97_truss_nl.inp", truss_nlgeom,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_mechanical_strain != NULL,
            "非线性静力结果应包含机械应变");
    CHECK(fabs(result.element_mechanical_strain[0] -
               result.element_strain[0]) < 1.0e-15 &&
              result.nodal_mechanical_strain != NULL,
          "无温升非线性静力 ME 应等于 E 且具备节点平均机械应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 检查壳与梁代表单元带温升 *EL PRINT E,ME 时 E-ME 等于热应变。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage97_shell_beam_me(void)
{
    static const char *const shell_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION\n1.e-4\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL PRINT,ELSET=EALL\nE,ME,S\n*END STEP\n";
    static const char *const beam_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*EXPANSION\n1.e-4\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL PRINT,ELSET=EALL\nE,ME,S\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int point;
    int component;

    status = run_static_text_case("stage97_shell_me.inp", shell_input, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_mechanical_strain != NULL,
            "壳结果应包含积分点机械应变");
    for (point = 0; point < result.element_ip_count[0]; ++point) {
        for (component = 0; component < 6; ++component) {
            double thermal =
                result.element_strain[(size_t)point * 6 + (size_t)component] -
                result.element_mechanical_strain[(size_t)point * 6 +
                                                 (size_t)component];
            double expected = (component < 3) ? 1.0e-2 : 0.0;
            CHECK(fabs(thermal - expected) < 1.0e-12,
                  "壳 E-ME 应等于热应变");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("stage97_beam_me.inp", beam_input, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_mechanical_strain != NULL,
            "梁结果应包含积分点机械应变");
    for (component = 0; component < 6; ++component) {
        double thermal = result.element_strain[component] -
                         result.element_mechanical_strain[component];
        double expected = (component < 3) ? 1.0e-2 : 0.0;
        CHECK(fabs(thermal - expected) < 1.0e-12,
              "梁 E-ME 应等于热应变");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段97 *EL PRINT,ME 与 *EL FILE,ME 解析、数值输出测试。
 * 无参数、无返回值。
 */
void test_stage97_me_output(void)
{
    test_stage97_me_parser();
    test_stage97_el_file_me_parser();
    test_stage97_me_numeric_output();
    test_stage97_shell_beam_me();
}
