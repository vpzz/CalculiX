#include "analysis.h"
#include "element.h"
#include "input.h"
#include "model.h"
#include "output.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int g_checks = 0;
static int g_failures = 0;
static const char *g_workdir = ".";

#define REQUIRE(condition, message)                                           \
    do {                                                                      \
        ++g_checks;                                                           \
        if (!(condition)) {                                                   \
            ++g_failures;                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define CHECK(condition, message)                                             \
    do {                                                                      \
        ++g_checks;                                                           \
        if (!(condition)) {                                                   \
            ++g_failures;                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 在测试工作目录中写出一个自建输入文件。
 * name：不含路径的文件名；text：文件内容；path：输出完整路径；path_size：路径缓冲区大小。
 * 返回值：成功返回 1，路径过长或写入失败返回 0。
 */
static int write_input_text(const char *name, const char *text, char *path,
                            size_t path_size)
{
    FILE *file;
    int length;

    length = snprintf(path, path_size, "%s/%s", g_workdir, name);
    if (length < 0 || (size_t)length >= path_size) {
        return 0;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        return 0;
    }
    if (fputs(text, file) == EOF) {
        fclose(file);
        return 0;
    }
    return fclose(file) == 0;
}

/*
 * 判断文本文件中是否包含指定子串。
 * path：文件路径；needle：待查找文本。
 * 返回值：包含返回 1，否则返回 0。
 */
static int file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 解析自建输入文本。
 * name：测试文件名；text：输入内容；model：已初始化模型；spec：已初始化分析请求；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，文件写入或解析失败返回相应错误码。
 */
static int parse_text_case(const char *name, const char *text, CcxModel *model,
                           CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];

    if (!write_input_text(name, text, path, sizeof(path))) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 检查模块级桁架几何、局部刚度、整体刚度、刚体平移和轴向变形关系。
 */
static void test_truss_stiffness(void)
{
    CcxMaterial material;
    CcxTrussGeometry geometry;
    CcxError error;
    double node1[3] = {0.0, 0.0, 0.0};
    double node2[3] = {2.0, 0.0, 0.0};
    double local[4];
    double global[36];
    double rigid[6] = {0.1, -0.2, 0.3, 0.1, -0.2, 0.3};
    double extension[6] = {0.0, 0.0, 0.0, 0.001, 0.0, 0.0};
    double expected[6] = {-1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
    double force[6];
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "TEST");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;

    status = ccx_truss_geometry(node1, node2, &geometry, &error);
    REQUIRE(status == CCX_OK, "桁架几何计算失败");
    CHECK(fabs(geometry.length - 2.0) < 1.0e-12, "桁架长度应为 2");
    CHECK(fabs(geometry.direction[0] - 1.0) < 1.0e-12, "方向应沿 x 轴");
    CHECK(fabs(geometry.direction[1]) < 1.0e-12, "方向 y 分量应为零");
    CHECK(fabs(geometry.direction[2]) < 1.0e-12, "方向 z 分量应为零");

    status = ccx_truss_local_stiffness(&geometry, &material, 2.0, local,
                                       &error);
    REQUIRE(status == CCX_OK, "局部刚度计算失败");
    CHECK(fabs(local[0] - 1000.0) < 1.0e-12, "局部刚度 K11 错误");
    CHECK(fabs(local[1] + 1000.0) < 1.0e-12, "局部刚度 K12 错误");
    CHECK(fabs(local[2] + 1000.0) < 1.0e-12, "局部刚度 K21 错误");
    CHECK(fabs(local[3] - 1000.0) < 1.0e-12, "局部刚度 K22 错误");

    status = ccx_truss_stiffness(&geometry, &material, 2.0, global, &error);
    REQUIRE(status == CCX_OK, "整体刚度计算失败");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            CHECK(fabs(global[i * 6 + j] - global[j * 6 + i]) < 1.0e-12,
                  "整体刚度矩阵应对称");
        }
    }
    for (i = 0; i < 6; ++i) {
        force[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            force[i] += global[i * 6 + j] * rigid[j];
        }
        CHECK(fabs(force[i]) < 1.0e-10, "刚体平移应产生零节点力");
    }
    for (i = 0; i < 6; ++i) {
        force[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            force[i] += global[i * 6 + j] * extension[j];
        }
        CHECK(fabs(force[i] - expected[i]) < 1.0e-10,
              "轴向变形对应的单元端力错误");
    }
}

/*
 * 解析并求解单杆轴向拉伸输入，检查位移、应力、杆力、反力和节点平衡。
 */
static void test_single_bar(void)
{
    static const char *const input =
        "*NODE\n"
        "1,0,0,0\n"
        "2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2\n"
        "1,1,2\n"
        "*NSET,NSET=ALL\n"
        "1,2\n"
        "*NSET,NSET=FIXED\n"
        "1\n"
        "*ELSET,ELSET=ROD\n"
        "1\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "200E9,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1E-4\n"
        "*BOUNDARY\n"
        "FIXED,1,3\n"
        "2,2,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1000\n"
        "*EL PRINT,ELSET=ROD,FREQUENCY=1\n"
        "S\n"
        "*NODE PRINT,NSET=ALL,FREQUENCY=1\n"
        "U,RF\n"
        "*NODE FILE,OUTPUT=3D\n"
        "U,RF\n"
        "*EL FILE,OUTPUT=3D\n"
        "S,NOE\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char output_base[512];
    char path[1024];
    int length;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("single_bar.inp", input, &model, &spec, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    status = ccx_analyze_static(&model, &spec, &result, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    CHECK(result.free_dof_count == 1, "单杆应只有一个自由方程");
    CHECK(fabs(result.displacements[3] - 1.0e-4) < 1.0e-12,
          "杆端轴向位移应为 FL/(EA)");
    CHECK(fabs(result.displacements[0]) < 1.0e-15, "固定端位移应为零");
    CHECK(fabs(result.element_axial_stress[0] - 1.0e7) < 1.0e-3,
          "杆轴向应力应为 F/A");
    CHECK(fabs(result.element_axial_force[0] - 1000.0) < 1.0e-6,
          "杆轴向力应为 1000");
    CHECK(fabs(result.reactions[0] + 1000.0) < 1.0e-6,
          "固定端 x 反力应为 -1000");
    CHECK(fabs(result.reactions[1]) < 1.0e-9, "固定端 y 反力应为零");
    CHECK(fabs(result.reactions[2]) < 1.0e-9, "固定端 z 反力应为零");
    CHECK(fabs(result.reactions[3]) < 1.0e-8, "自由端 x 平衡残差应为零");
    CHECK(result.max_free_residual < 1.0e-8, "自由节点平衡残差过大");
    CHECK(fabs(result.reactions[0] + result.reactions[3] + 1000.0) < 1.0e-6,
          "外载与支反力总和应为零");

    length = snprintf(output_base, sizeof(output_base), "%s/single_bar", g_workdir);
    REQUIRE(length >= 0 && (size_t)length < sizeof(output_base),
            "单杆输出路径过长");
    status = ccx_output_write_results(&model, &spec, &result, output_base,
                                      &error);
    REQUIRE(status == CCX_OK, "单杆结果文件写出失败");
    snprintf(path, sizeof(path), "%s.dat", output_base);
    CHECK(file_contains(path, "displacements"), ".dat 缺少节点位移块");
    CHECK(file_contains(path, "forces"), ".dat 缺少节点反力块");
    CHECK(file_contains(path, "stresses"), ".dat 缺少单元应力块");
    CHECK(file_contains(path, "1.000000E-04"), ".dat 位移数值错误");
    snprintf(path, sizeof(path), "%s.frd", output_base);
    CHECK(file_contains(path, "-4  DISP"), ".frd 缺少位移块");
    CHECK(file_contains(path, "-4  FORC"), ".frd 缺少反力块");
    CHECK(file_contains(path, "-4  STRESS"), ".frd 缺少应力块");
    CHECK(file_contains(path, " 9999"), ".frd 缺少结束标记");

cleanup:
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 解析并求解两杆平面桁架，检查非对角刚度耦合、双自由方程和杆力分配。
 */
static void test_two_bar_truss(void)
{
    static const char *const input =
        "*NODE,NSET=ALL\n"
        "1,0,0,0\n"
        "2,2,0,0\n"
        "3,0,2,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=BARS\n"
        "1,1,2\n"
        "2,3,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=BARS,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "3,1,3\n"
        "2,3,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
        "*NODE PRINT,NSET=ALL\n"
        "U,RF\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("two_bar_truss.inp", input, &model, &spec, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    status = ccx_analyze_static(&model, &spec, &result, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    CHECK(result.free_dof_count == 2, "两杆桁架应有两个自由方程");
    CHECK(fabs(result.displacements[3] - 2.0e-3) < 1.0e-12,
          "两杆桁架节点 2 的 x 位移错误");
    CHECK(fabs(result.displacements[4] - 2.0e-3) < 1.0e-12,
          "非对角刚度耦合对应的 y 位移错误");
    CHECK(fabs(result.displacements[5]) < 1.0e-15,
          "受约束的 z 位移应为零");
    CHECK(fabs(result.element_axial_stress[0] - 1.0) < 1.0e-10,
          "第一根杆的轴向应力应为 1");
    CHECK(fabs(result.element_axial_stress[1]) < 1.0e-10,
          "第二根杆的轴向应力应为零");
    CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8,
          "固定节点 1 的 x 反力应为 -1");
    CHECK(result.max_free_residual < 1.0e-8,
          "两杆桁架自由节点平衡残差过大");

cleanup:
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 断言给定自建输入在解析阶段失败，并且错误信息包含指定关键字。
 * name：测试文件名；text：输入内容；needle：错误信息中应出现的中文关键字。
 */
static void expect_parse_failure(const char *name, const char *text,
                                 const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case(name, text, &model, &spec, &error);
    CHECK(status != CCX_OK, "错误输入应被解析器拒绝");
    if (status != CCX_OK && needle != NULL) {
        if (strstr(error.message, needle) == NULL) {
            fprintf(stderr, "  输入 %s 的错误信息不符合预期：%s\n", name,
                    error.message);
        }
        CHECK(strstr(error.message, needle) != NULL, "错误信息未指出具体问题");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查缺失材料、非法截面、缺失弹性常数、重复定义和未支持关键字或选项。
 */
static void test_input_errors(void)
{
    static const char *const missing_material =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=MISSING\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const illegal_section =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n0\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_elastic =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_node =
        "*NODE\n1,0,0,0\n1,1,0,0\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_element =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n1,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_material =
        "*NODE\n1,0,0,0\n"
        "*MATERIAL,NAME=STEEL\n*MATERIAL,NAME=STEEL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_section =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_boundary =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*BOUNDARY\n1,1,2\n1,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unsupported_card =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*MODAL DYNAMIC\n*END STEP\n";
    static const char *const unsupported_element =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=SOLID\n1,1,2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unsupported_option =
        "*NODE,NSET=ALL,FOO=1\n1,0,0,0\n"
        "*STEP\n*STATIC\n*END STEP\n";

    expect_parse_failure("missing_material.inp", missing_material, "材料");
    expect_parse_failure("illegal_section.inp", illegal_section, "截面");
    expect_parse_failure("missing_elastic.inp", missing_elastic, "ELASTIC");
    expect_parse_failure("duplicate_node.inp", duplicate_node, "重复");
    expect_parse_failure("duplicate_element.inp", duplicate_element, "重复");
    expect_parse_failure("duplicate_material.inp", duplicate_material, "重复");
    expect_parse_failure("duplicate_section.inp", duplicate_section, "重复");
    expect_parse_failure("duplicate_boundary.inp", duplicate_boundary, "重复");
    expect_parse_failure("unsupported_card.inp", unsupported_card, "未支持");
    expect_parse_failure("unsupported_element.inp", unsupported_element, "不支持");
    expect_parse_failure("unsupported_option.inp", unsupported_option, "不支持");
}

/*
 * 检查自由悬空自由度在求解前被模型检查明确拒绝。
 */
static void test_dangling_dof(void)
{
    static const char *const input =
        "*NODE,NSET=ALL\n"
        "1,0,0,0\n"
        "2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n"
        "1,1,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "2,1,1\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("dangling_dof.inp", input, &model, &spec, &error);
    CHECK(status == CCX_OK, "悬空自由度测试输入应能完成解析");
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status != CCX_OK, "悬空自由度应在求解前被拒绝");
        if (status != CCX_OK) {
            if (strstr(error.message, "悬空") == NULL) {
                fprintf(stderr, "  悬空自由度错误信息不符合预期：%s\n",
                        error.message);
            }
            CHECK(strstr(error.message, "悬空") != NULL,
                  "错误信息应明确指出悬空自由度");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查总刚含未约束刚体位移分量时，SPOOLES 分解失败会被转换为明确错误。
 */
static void test_singular_system(void)
{
    static const char *const input =
        "*NODE\n"
        "1,0,0,0\n"
        "2,1,0,0\n"
        "3,10,0,0\n"
        "4,11,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n"
        "1,1,2\n"
        "2,3,4\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "2,2,3\n"
        "3,2,3\n"
        "4,2,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("singular_system.inp", input, &model, &spec, &error);
    CHECK(status == CCX_OK, "奇异系统测试输入应能完成解析");
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status != CCX_OK, "含刚体位移分量的总刚应被求解器拒绝");
        if (status != CCX_OK) {
            if (strstr(error.message, "SPOOLES") == NULL &&
                strstr(error.message, "奇异") == NULL) {
                fprintf(stderr, "  奇异系统错误信息不符合预期：%s\n",
                        error.message);
            }
            CHECK(strstr(error.message, "SPOOLES") != NULL ||
                  strstr(error.message, "奇异") != NULL,
                  "错误信息应指出求解器分解失败或矩阵奇异");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段1模块测试并汇总检查数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在失败返回 1。
 */
int main(int argc, char **argv)
{
    if (argc > 1) {
        g_workdir = argv[1];
    }
    test_truss_stiffness();
    test_single_bar();
    test_two_bar_truss();
    test_input_errors();
    test_dangling_dof();
    test_singular_system();
    if (g_failures != 0) {
        fprintf(stderr, "模块测试失败：%d/%d 项检查未通过\n", g_failures,
                g_checks);
        return 1;
    }
    printf("模块测试通过：%d 项检查\n", g_checks);
    return 0;
}
