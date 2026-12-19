#include "test_core_common.h"

/*
 * 检查文件按行读取时 first 文本是否出现在 second 文本之前。
 * path：文件路径；first、second：待查找文本。
 * 返回值：两者都出现且 first 在前返回 1，否则返回 0。
 */
static int file_text_order(const char *path, const char *first,
                           const char *second)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    long first_pos = -1;
    long second_pos = -1;
    long position = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (first_pos < 0 && strstr(line, first) != NULL) {
            first_pos = position;
        }
        if (second_pos < 0 && strstr(line, second) != NULL) {
            second_pos = position;
        }
        position += (long)strlen(line);
    }
    fclose(file);
    return first_pos >= 0 && second_pos >= 0 && first_pos < second_pos;
}

/*
 * 检查 *EL FILE,THE 的解析正例、第二分析步复位、*EL PRINT,THE 拒绝和
 * 非静力分析步/错误选项/空块拒绝。
 */
static void test_el_file_the_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const reset =
        "*STEP\n*STATIC\n*EL FILE\nTHE\n*END STEP\n"
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL FILE\nTHE,S\n"
             "*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("the_static.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK && spec.el_file_the && spec.el_file_s &&
              !spec.el_file_e,
          "静力 *EL FILE 的 THE 应解析并登记热应变和应力输出");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, reset);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("the_reset.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK && spec.has_dynamic && !spec.el_file_the,
          "第二分析步应复位 *EL FILE,THE 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*EL FILE\nTHE\n*END STEP\n", base);
    expect_parse_failure("the_dynamic.inp", text, "静力");
    snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n"
             "*EL FILE\nTHE\n*END STEP\n", base);
    expect_parse_failure("the_frequency.inp", text, "静力");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nTHE\n*END STEP\n", base);
    expect_parse_failure("print_the.inp", text, "THE 输出尚未实现");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*EL FILE\n"
             "*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("the_empty.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_the && !spec.el_file_s && !spec.el_file_e,
          "空 *EL FILE 应作为无分量文件请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL FILE,OUTPUT=2D\nTHE\n*END STEP\n", base);
    expect_parse_failure("the_output.inp", text, "OUTPUT=3D");
}

/*
 * 检查嵌套 *ELSET 集合名引用、未知集合拒绝以及 *BEAM SECTION 材料前向引用。
 */
static void test_elset_and_forward_material_parser(void)
{
    static const char *const nested =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=LINKS\n1,1,2\n"
        "*ELEMENT,TYPE=B31,ELSET=RECHTS\n2,2,3\n"
        "*ELSET,ELSET=ELALL\nLINKS, RECHTS\n"
        "*BEAM SECTION,ELSET=ELALL,MATERIAL=STEEL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000.,0.3\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*ELSET,ELSET=E2\nNOPE\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int set_index;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("nested_elset.inp", nested, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, "嵌套 *ELSET 与材料前向引用应解析成功");
    set_index = ccx_model_find_element_set(&model, "ELALL");
    CHECK(set_index != CCX_INDEX_NONE &&
              model.element_sets[set_index].count == 2 &&
              model.element_sets[set_index].ids[0] == 1 &&
              model.element_sets[set_index].ids[1] == 2,
          "嵌套 *ELSET 应复制被引用集合的全部单元号");
    CHECK(model.section_count == 1 &&
              model.materials[model.sections[0].material_index].elastic_defined,
          "梁截面材料前向引用应在输入末尾解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure("unknown_elset.inp", unknown, "不存在的单元集合");
}

/*
 * 检查带温升三维实体 *EL FILE,THE 的积分点机械应变、FRD THSTRAIN 数值、
 * 块头/顺序/组合，以及零热应变和几何非线性路径拒绝。
 */
static void test_thermal_strain_frd_output(void)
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
        "*EL FILE\nS,THE\n*END STEP\n";
    static const char *const zero_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1000.\n"
        "*EL FILE\nS,E,THE\n*END STEP\n";
    static const char *const nlgeom_the =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*EL FILE\nTHE\n*END STEP\n";
    char base[1024];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    double max_diff = 0.0;
    int i;
    int status;

    status = run_static_text_case("the_heated.inp", heated, &model, &spec,
                                  &result, &error);
    REQUIRE(status == CCX_OK, "带温升实体 THE 算例应求解成功");
    REQUIRE(result.element_mechanical_strain != NULL &&
                result.nodal_mechanical_strain != NULL,
            "线性静力结果应分配机械应变数组");
    for (i = 0; i < result.element_ip_count[0] * 6; ++i) {
        double thermal =
            result.element_strain[i] - result.element_mechanical_strain[i];
        double expected = (i % 6 < 3) ? 1.0e-2 : 0.0;
        max_diff = fmax(max_diff, fabs(thermal - expected));
    }
    CHECK(max_diff < 1.0e-12,
          "积分点总应变减机械应变应等于热应变");
    snprintf(base, sizeof(base), "%s/the_heated", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "带温升实体 FRD 应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  STRESS      6    1") &&
              file_contains(frd_path, " -4  TOSTRAIN    6    1") &&
              file_contains(frd_path, " -4  MESTRAIN    6    1") &&
              file_contains(frd_path, " -4  THSTRAIN    6    1") &&
              file_contains(frd_path, " -5  THXX        1    4    1    1") &&
              file_contains(frd_path, " -5  THZX        1    4    3    1"),
          "FRD 应包含 STRESS/TOSTRAIN/MESTRAIN/THSTRAIN 块头和分量行");
    CHECK(file_text_order(frd_path, " -4  TOSTRAIN",
                          " -4  MESTRAIN") &&
              file_text_order(frd_path, " -4  MESTRAIN",
                              " -4  THSTRAIN"),
          "FRD 应变块顺序应为 TOSTRAIN、MESTRAIN、THSTRAIN");
    REQUIRE(read_frd_last_node_value(frd_path, "THSTRAIN", 1, 0, &value),
            "THSTRAIN 块应包含节点 1");
    CHECK(fabs(value - 1.0e-2) < 1.0e-9, "节点 1 THXX 应为热应变");
    REQUIRE(read_frd_last_node_value(frd_path, "THSTRAIN", 8, 1, &value),
            "THSTRAIN 块应包含节点 8");
    CHECK(fabs(value - 1.0e-2) < 1.0e-9, "节点 8 THYY 应为热应变");
    REQUIRE(read_frd_last_node_value(frd_path, "MESTRAIN", 1, 0, &value),
            "MESTRAIN 块应包含节点 1");
    CHECK(fabs(value + 1.0e-2) < 1.0e-9, "节点 1 MEXX 应为负热应变");
    REQUIRE(read_frd_last_node_value(frd_path, "TOSTRAIN", 1, 0, &value),
            "TOSTRAIN 块应包含节点 1");
    CHECK(fabs(value) < 1.0e-10, "x 向约束下节点 1 EXX 应为零");
    REQUIRE(read_frd_last_node_value(frd_path, "TOSTRAIN", 1, 1, &value),
            "TOSTRAIN 块应包含节点 1 EYY");
    CHECK(fabs(value - 1.3e-2) < 1.0e-9, "节点 1 EYY 应为 0.013");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("the_zero_thermal.inp", zero_thermal,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, "无温差 THE 算例应求解成功");
    snprintf(base, sizeof(base), "%s/the_zero_thermal", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "无温差 THE FRD 应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  TOSTRAIN") &&
              file_contains(frd_path, " -4  MESTRAIN") &&
              file_contains(frd_path, " -4  THSTRAIN"),
          "无温差且同时请求 S、E、THE 时应写出全部应变块");
    REQUIRE(read_frd_last_node_value(frd_path, "THSTRAIN", 2, 0, &value),
            "无温差 THSTRAIN 块应包含节点 2");
    CHECK(fabs(value) < 1.0e-12, "无温差 THXX 应为零");
    REQUIRE(read_frd_last_node_value(frd_path, "MESTRAIN", 2, 0, &value),
            "无温差 MESTRAIN 块应包含节点 2");
    CHECK(fabs(value - 1.0) < 1.0e-9, "受拉桁架 MESTRAIN 应等于总应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("the_nlgeom.inp", nlgeom_the, &model,
                                  &spec, &result, &error);
    CHECK(status != CCX_OK && strstr(error.message, "线性静力") != NULL,
          "NLGEOM 静力步请求 THE 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段91 *EL FILE,THE 解析、嵌套 ELSET 前向材料和热应变 FRD 测试。
 */
void test_stage91_el_file_the(void)
{
    test_el_file_the_parser();
    test_elset_and_forward_material_parser();
    test_thermal_strain_frd_output();
}
