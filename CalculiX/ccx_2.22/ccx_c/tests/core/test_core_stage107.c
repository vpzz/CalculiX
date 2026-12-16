#include "test_core_common.h"

/*
 * 检查静力 *EL FILE,ENER 解析组合、第二分析步/预载复位、非静力步拒绝，
 * 以及静力 FRD ENER 块格式、节点能量值与缺失结果数组的明确报错。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage107_file_energy_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n4,1,3\n5,1,3\n8,1,3\n"
        "2,1,1,0.01\n3,1,1,0.01\n6,1,1,0.01\n7,1,1,0.01\n"
        "NALL,2,3\n";
    char text[4096];
    char base_name[1024];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    double *saved = NULL;
    int status;

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL FILE,FREQUENCY=2\nS,E,THE,ME,PEEQ,NOE,ENER\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage107_file_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_s && spec.el_file_e && spec.el_file_the &&
              spec.el_file_me && spec.el_file_peeq && spec.el_file_noe &&
              spec.el_file_ener && spec.el_file_frequency == 2,
          "静力 *EL FILE,ENER 应与 S/E/THE/ME/PEEQ/NOE 共存并保存频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL FILE\nENER\n"
             "*END STEP\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage107_file_reset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_dynamic && !spec.el_file_ener,
          "第二分析步应复位静力 *EL FILE,ENER 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL FILE\nENER\n"
             "*END STEP\n*STEP\n*FREQUENCY\n1\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage107_file_preload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload && !spec.el_file_ener,
          "预载步 ENER 文件输出应保持既有规则并在第二分析步复位");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL FILE,NSET=NALL\nENER\n*END STEP\n", base);
    expect_parse_failure("stage107_file_nset.inp", text, "NSET");
    snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n"
             "*EL FILE\nENER\n*END STEP\n", base);
    expect_parse_failure("stage107_file_frequency.inp", text, "仅支持");
    snprintf(text, sizeof(text), "%s*STEP\n*BUCKLE\n1\n"
             "*EL FILE\nENER\n*END STEP\n", base);
    expect_parse_failure("stage107_file_buckle.inp", text, "仅支持");
    snprintf(text, sizeof(text), "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*EL FILE\nENER\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage107_file_dynamic.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_ener,
          "动力步既有 *EL FILE,ENER 路径应保持可用");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\n"
             "ENER,ELSE,EVOL\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage107_print_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_ener && spec.el_print_else && spec.el_print_evol,
          "静力 *EL PRINT ENER/ELSE/EVOL 解析应保持可用");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL FILE\nENER\n"
             "*EL PRINT,ELSET=EALL\nENER\n*END STEP\n", base);
    status = run_static_text_case("stage107_frd.inp", text, &model, &spec,
                                  &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.nodal_energy_density != NULL,
            "静力结果应包含节点平均能量密度数组");
    snprintf(base_name, sizeof(base_name), "%s/stage107_frd",
             g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_name);
    CHECK(file_contains(frd_path, " -4  ENER        1    1") &&
              file_contains(frd_path, " -5  ENER        1    1    0    0"),
          "静力 FRD ENER 块头应与旧程序格式一致");
    REQUIRE(read_frd_last_node_value(frd_path, "ENER", 1, 0, &value),
            "FRD ENER 块应包含节点 1");
    CHECK(fabs(value - 0.05) < 1.0e-9,
          "单轴实体节点平均能量密度应外推为 0.05");

    saved = result.element_energy_density;
    result.element_energy_density = NULL;
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    CHECK(status != CCX_OK && strstr(error.message, "缺少") != NULL,
          "缺少积分点能量数组时输出应明确报错");
    result.element_energy_density = saved;
    saved = result.nodal_energy_density;
    result.nodal_energy_density = NULL;
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    CHECK(status != CCX_OK && strstr(error.message, "ENER") != NULL,
          "缺少节点能量数组时 FRD ENER 输出应明确报错");
    result.nodal_energy_density = saved;
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段107 *EL FILE,ENER 解析与 FRD 输出测试。
 * 无参数、无返回值。
 */
void test_stage107_file_energy(void)
{
    test_stage107_file_energy_parser();
}
