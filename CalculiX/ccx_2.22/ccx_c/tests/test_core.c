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
 * 返回文本文件中第一处包含指定子串的行号。
 * path：文件路径；needle：待查找文本。
 * 返回值：找到返回从 1 开始的行号，未找到或打开失败返回 0。
 */
static int file_line_with(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int number = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        ++number;
        if (strstr(line, needle) != NULL) {
            fclose(file);
            return number;
        }
    }
    fclose(file);
    return 0;
}

/*
 * 读取 DAT 文件中最后一次出现的指定节点结果块中的某节点数值。
 * path：文件路径；needle：块标题片段；node_id：节点号；components：分量数
 * （1 或 3）；values：输出数值数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_dat_last_node_values(const char *path, const char *needle,
                                     int node_id, int components,
                                     double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            in_block = 1;
            continue;
        }
        if (in_block &&
            (strstr(line, " for set ") != NULL ||
             strstr(line, "INCREMENT") != NULL ||
             strstr(line, " S T E P") != NULL)) {
            in_block = 0;
            continue;
        }
        if (in_block) {
            long long id;
            double data[3];
            int parsed;

            memset(data, 0, sizeof(data));
            if (components == 3) {
                parsed = sscanf(line, "%lld %lf %lf %lf", &id, &data[0],
                                &data[1], &data[2]);
            } else if (components == 1) {
                parsed = sscanf(line, "%lld %lf", &id, &data[0]);
            } else {
                parsed = 0;
            }
            if (parsed == 1 + components && id == (long long)node_id) {
                int c;
                for (c = 0; c < components; ++c) {
                    values[c] = data[c];
                }
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 FRD 文件中最后一次出现的指定节点结果块中某节点的单个分量。
 * path：文件路径；block：块名；node_id：节点号；component：从 0 开始的分量号；
 * value：输出数值。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_frd_last_node_value(const char *path, const char *block,
                                    int node_id, int component, double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
            } else {
                in_block = 0;
            }
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long id = strtol(line + 3, NULL, 10);
            if (id == (long)node_id) {
                char field[16];
                memcpy(field, line + 13 + 12 * component, 12);
                field[12] = '\0';
                *value = strtod(field, NULL);
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 解析并求解一个线性静力输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，解析或求解失败返回相应错误码。
 */
static int parse_text_case(const char *name, const char *text, CcxModel *model,
                           CcxAnalysisSpec *spec, CcxError *error);

static int run_static_text_case(const char *name, const char *text,
                                CcxModel *model, CcxAnalysisSpec *spec,
                                CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_text_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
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
    if (status == CCX_OK) {
        fprintf(stderr, "  输入 %s 意外解析成功\n", name);
    }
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
 * 检查 *NODAL THICKNESS 与 *SHELL SECTION,NODAL THICKNESS 的解析、字段保存
 * 和错误边界。
 */
static void test_nodal_thickness_parser(void)
{
    static const char *const valid =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=NS1\n2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.,NODAL THICKNESS\n"
        "0.5\n"
        "*NODAL THICKNESS\n"
        "1,0.1\nNS1,0.2\n4,0.4\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_node =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n1,0.2\n2,0.1\n3,0.1\n4,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonpositive =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,nan\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_node =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n9,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_set =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\nMISSING,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const empty_data =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const inside_step =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*STEP\n*STATIC\n*NODAL THICKNESS\n1,0.1\n*END STEP\n";
    static const char *const beam_multi_value =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,0.1,0.2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const beam_section_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
        "NODAL THICKNESS\n0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonzero_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.1,"
        "NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const option_with_value =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS=1\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS,FOO=1\n1,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_thickness =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const section_before_nodal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_nodal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("nodal_thickness_valid.inp", valid, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.section_count == 1, "壳截面应已建立");
    CHECK(model.sections[0].nodal_thickness == 1,
          "壳截面应保存 NODAL THICKNESS 标志");
    CHECK(fabs(model.sections[0].area - 0.5) < 1.0e-14,
          "壳截面名义厚度应保留");
    CHECK(ccx_model_get_nodal_thickness(&model, 0, NULL) == 1 &&
              fabs(model.nodes[0].nodal_thickness - 0.1) < 1.0e-14,
          "节点 1 厚度应为 0.1");
    for (i = 1; i <= 2; ++i) {
        CHECK(model.nodes[i].nodal_thickness_defined &&
                  fabs(model.nodes[i].nodal_thickness - 0.2) < 1.0e-14,
              "节点集展开后的节点厚度应为 0.2");
    }
    CHECK(model.nodes[3].nodal_thickness_defined &&
              fabs(model.nodes[3].nodal_thickness - 0.4) < 1.0e-14,
          "节点 4 厚度应为 0.4");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = parse_text_case("nodal_thickness_before_section.inp",
                             section_before_nodal, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.sections[0].nodal_thickness == 1,
          "节点厚度置于截面之前也应解析成功");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("shell_section_nodal_offset_ok.inp",
                             nonzero_offset, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.sections[0].nodal_thickness == 1 &&
              fabs(model.sections[0].offset - 0.1) < 1.0e-14,
          "壳截面 OFFSET 与 NODAL THICKNESS 组合应解析成功并保存字段");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure("nodal_thickness_missing_node.inp", missing_node,
                         "缺少节点");
    expect_parse_failure("nodal_thickness_duplicate.inp", duplicate, "重复");
    expect_parse_failure("nodal_thickness_nonpositive.inp", nonpositive, "正");
    expect_parse_failure("nodal_thickness_nonfinite.inp", nonfinite, "有限");
    expect_parse_failure("nodal_thickness_unknown_node.inp", unknown_node,
                         "不存在");
    expect_parse_failure("nodal_thickness_unknown_set.inp", unknown_set,
                         "不存在");
    expect_parse_failure("nodal_thickness_empty.inp", empty_data, "缺少数据");
    expect_parse_failure("nodal_thickness_inside_step.inp", inside_step,
                         "*STEP 之前");
    expect_parse_failure("nodal_thickness_beam_multi.inp", beam_multi_value,
                         "未支持");
    expect_parse_failure("beam_section_nodal_thickness.inp",
                         beam_section_option, "未支持");
    expect_parse_failure("shell_section_nodal_value.inp", option_with_value,
                         "无值选项");
    expect_parse_failure("nodal_thickness_option.inp", unknown_option,
                         "不支持");
    expect_parse_failure("nodal_thickness_missing_value.inp", missing_thickness,
                         "需要");
    expect_parse_failure("nodal_thickness_contact.inp", contact_nodal,
                         "接触或绑定");
}

/*
 * 检查 *SHELL SECTION 的 OFFSET 解析、字段保存及与节点厚度、实体和梁截面的
 * 组合限制。
 */
static void test_shell_offset_parser(void)
{
    static const char *const format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL%s\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonnumeric =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=abc\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_nan =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=nan\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_inf =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=inf\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSETX=0.1\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const solid_nonzero_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n"
        "1.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET=0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n0.5\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n0.5\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[1024];
    int status;

    {
        static const char *const options[4] = {
            ",OFFSET=0.25", ",OFFSET=-0.3", ",OFFSET=0.", ""
        };
        static const double expected[4] = {0.25, -0.3, 0.0, 0.0};
        int i;

        for (i = 0; i < 4; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), format, options[i]);
            status = parse_text_case("shell_offset_valid.inp", text, &model,
                                     &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1,
                  "带 OFFSET 的壳截面应已建立");
            CHECK(fabs(model.sections[0].offset - expected[i]) < 1.0e-14,
                  "壳截面应保存解析得到的 OFFSET 数值");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const combined[2] = {
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=-0.2,"
            "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n",
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25,"
            "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n"
        };
        static const double expected_combined[2] = {-0.2, 0.25};
        int i;
        static const char *const prefix =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";

        for (i = 0; i < 2; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), "%s%s*STEP\n*STATIC\n*END STEP\n",
                     prefix, combined[i]);
            status = parse_text_case("shell_offset_nodal_combined.inp", text,
                                     &model, &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1 &&
                      fabs(model.sections[0].offset -
                           expected_combined[i]) < 1.0e-14 &&
                      model.sections[0].nodal_thickness == 1,
                  "壳截面 OFFSET 与 NODAL THICKNESS 组合应解析并保存两项字段");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    expect_parse_failure("shell_offset_nonnumeric.inp", nonnumeric,
                         "有限数值");
    expect_parse_failure("shell_offset_nan.inp", nonfinite_nan, "有限数值");
    expect_parse_failure("shell_offset_inf.inp", nonfinite_inf, "有限数值");
    expect_parse_failure("shell_offset_unknown.inp", unknown_option, "不支持");
    expect_parse_failure("solid_section_offset_nonzero.inp",
                         solid_nonzero_offset, "OFFSET");
    expect_parse_failure("beam_section_offset.inp", beam_offset, "不支持");
    expect_parse_failure("contact_shell_offset.inp", contact_offset,
                         "接触或绑定");
    expect_parse_failure("tie_shell_offset.inp", tie_offset, "接触或绑定");
}

/*
 * 检查 *DSLOAD 的解析、表面展开、振幅关联、壳面 1/2 约定和错误边界。
 */
static void test_dsload_parser(void)
{
    static const char *const solid_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,1.\n"
        "*SURFACE,NAME=S_TOP\n1,S2\n"
        "*SURFACE,NAME=S_SET\nEALL,S1\n"
        "*SURFACE,NAME=S_MULTI\n1,S2\n1,S6\n"
        "*STEP\n*STATIC\n"
        "*DSLOAD,AMPLITUDE=A1\n"
        "S_TOP,P,-1.\n"
        "S_SET,p,2.0\n"
        "*DSLOAD\n"
        "S_MULTI,P,3.5\n"
        "*END STEP\n";
    static const char *const shell_input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*SURFACE,NAME=S1F\n1,S1\n"
        "*SURFACE,NAME=S2F\n1,S2\n"
        "*STEP\n*STATIC\n*DSLOAD\n"
        "S1F,P,2.5\nS2F,P,2.5\n"
        "*END STEP\n";
    static const char *const cube_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S2\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dsload_solid.inp", solid_input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 4, "DSLOAD 应展开为 4 条压力记录");
    {
        static const int faces[4] = {2, 1, 2, 6};
        static const double magnitudes[4] = {-1.0, 2.0, 3.5, 3.5};
        static const ccx_int amplitudes[4] = {0, 0, -1, -1};
        int i;

        for (i = 0; i < 4; ++i) {
            CHECK(model.dloads[i].kind == CCX_DLOAD_PRESSURE,
                  "实体表面应生成实体面压力记录");
            CHECK(model.dloads[i].element_index == 0,
                  "表面应展开到所属实体单元");
            CHECK(model.dloads[i].face == faces[i],
                  "表面面编号应正确展开");
            CHECK(fabs(model.dloads[i].magnitude - magnitudes[i]) <
                      1.0e-14,
                  "表面压力值应保持原值");
            CHECK(model.dloads[i].amplitude_index == amplitudes[i],
                  "DSLOAD 振幅应只在带 AMPLITUDE 的块关联");
        }
    }
    CHECK(model.surfaces[0].face_count == 1 &&
              model.surfaces[1].face_count == 1 &&
              model.surfaces[2].face_count == 2,
          "三个表面的面记录数量应正确");
    {
        double pressure = 1.0;
        ccx_int amplitude = -1;
        model.elements[0].type = CCX_ELEMENT_T3D2;
        ccx_error_init(&error);
        status = ccx_model_add_surface_pressure(&model, 0, pressure,
                                                amplitude, &error);
        CHECK(status != CCX_OK &&
                  strstr(error.message, "只支持实体和壳") != NULL,
              "不支持的面单元类别应明确报错");
        model.elements[0].type = CCX_ELEMENT_C3D8;
        model.surfaces[0].face_count = 0;
        ccx_error_init(&error);
        status = ccx_model_add_surface_pressure(&model, 0, pressure,
                                                amplitude, &error);
        CHECK(status != CCX_OK &&
                  strstr(error.message, "没有单元面") != NULL,
              "面列表为空的表面应明确报错");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dsload_shell.inp", shell_input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 2, "壳表面应展开为 2 条壳压力记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[0].face == 1 &&
              fabs(model.dloads[0].magnitude - 2.5) < 1.0e-14 &&
              model.dloads[0].amplitude_index == -1,
          "壳面 S1 压力应沿用既有壳压力方向");
    CHECK(model.dloads[1].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[1].face == 2 &&
              fabs(model.dloads[1].magnitude + 2.5) < 1.0e-14,
          "壳面 S2 压力方向应相对 S1 取反");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n%s*END STEP\n",
             cube_prefix, "*DSLOAD\nS1,P1,1.\n");
    status = parse_text_case("dsload_bad_label.inp", text, &model, &spec,
                             &error);
    CHECK(status != CCX_OK && strstr(error.message, "不支持") != NULL,
          "DSLOAD 非 P 标签应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const blocks[] = {
            "*DSLOAD\nS1,P\n",
            "*DSLOAD\nS1,P,1.,2.\n",
            "*DSLOAD\nS1,P,nan\n",
            "*DSLOAD\nMISSING,P,1.\n",
            "*DSLOAD\nS1,GRAV,1.\n",
            "*DSLOAD,FOO=1\nS1,P,1.\n",
            "*DSLOAD,AMPLITUDE=NOPE\nS1,P,1.\n"
        };
        static const char *const needles[] = {
            "3 个字段", "3 个字段", "有限", "不存在", "不支持", "不支持",
            "不存在"
        };
        size_t i;

        for (i = 0; i < sizeof(blocks) / sizeof(blocks[0]); ++i) {
            char name[64];

            snprintf(text, sizeof(text),
                     "%s*STEP\n*STATIC\n%s*END STEP\n", cube_prefix,
                     blocks[i]);
            snprintf(name, sizeof(name), "dsload_error_%d.inp", (int)i);
            expect_parse_failure(name, text, needles[i]);
        }
    }

    snprintf(text, sizeof(text),
             "%s*SURFACE,NAME=SN,TYPE=NODE\n1\n"
             "*STEP\n*STATIC\n*DSLOAD\nSN,P,1.\n*END STEP\n",
             cube_prefix);
    expect_parse_failure("dsload_node_surface.inp", text, "单元面");

    snprintf(text, sizeof(text),
             "%s*DSLOAD\nS1,P,1.\n*STEP\n*STATIC\n*END STEP\n",
             cube_prefix);
    expect_parse_failure("dsload_outside_step.inp", text, "必须位于");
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
 * 构造带单个 C3D8 单元的离心载荷测试输入。
 * text：输出输入文本；size：缓冲区大小；pre_step：*STEP 前附加关键字文本；
 * density：*DENSITY 块文本，可为空；dload_block：步内 *DLOAD 块；
 * print_block：步内 *EL PRINT 或 *EL FILE 块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_centrifugal_cube(char *text, size_t size,
                                  const char *pre_step, const char *density,
                                  const char *dload_block,
                                  const char *print_block)
{
    int length;

    length = snprintf(
        text, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n%s\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "%s*STEP\n*STATIC\n%s%s*END STEP\n",
        density, pre_step, dload_block, print_block);
    return length > 0 && (size_t)length < size;
}

/*
 * 检查 *DLOAD CENTRIF 的解析、错误边界和 *EL PRINT,CENT 请求。
 */
static void test_centrifugal_parser(void)
{
    static const char *const amplitude_block =
        "*DLOAD,AMPLITUDE=A1\n"
        "EALL,CENTRIF,2.5,0.1,0.2,0.3,0.,0.,2.\n";
    static const char *const element_block =
        "*DLOAD\n"
        "1,CENTRIF,2.5,0.1,0.2,0.3,0.,0.,2.\n";
    static const char *const print_block =
        "*EL PRINT,ELSET=EALL\nS,CENT\n";
    static const char *const pre_step =
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,1.\n";
    static const char *const density = "*DENSITY\n2.\n";
    static const char *const plane_bad_axis =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,1.,0.,0.\n*END STEP\n";
    static const char *const cax_bad_axis =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_bad_center =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.5,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const spring_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const dashpot_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=EALL\n1,1,2\n"
        "*DASHPOT,ELSET=EALL\n0.5\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    REQUIRE(build_centrifugal_cube(text, sizeof(text), pre_step, density,
                                   amplitude_block, print_block),
            "构造离心载荷集合输入失败");
    status = parse_text_case("centrif_set.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK, "集合形式 CENTRIF 应解析成功");
    if (status == CCX_OK) {
        CHECK(model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF,
              "应生成一个 CENTRIF 分布载荷记录");
        CHECK(model.dloads[0].element_index == 0,
              "CENTRIF 应展开到集合内单元");
        CHECK(fabs(model.dloads[0].omega_squared - 2.5) < 1.0e-14,
              "CENTRIF 应保存 ω²");
        CHECK(fabs(model.dloads[0].center[0] - 0.1) < 1.0e-14 &&
                  fabs(model.dloads[0].center[1] - 0.2) < 1.0e-14 &&
                  fabs(model.dloads[0].center[2] - 0.3) < 1.0e-14,
              "CENTRIF 应保存轴上参考点");
        CHECK(fabs(model.dloads[0].axis[0]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[1]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[2] - 1.0) < 1.0e-14,
              "CENTRIF 轴向应内部归一化");
        CHECK(model.dloads[0].amplitude_index == 0,
              "CENTRIF 应关联 *DLOAD,AMPLITUDE 曲线");
        CHECK(spec.el_print_cent == 1 && spec.el_print_s == 1,
              "*EL PRINT 应同时登记 S 和 CENT 请求");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   element_block, print_block),
            "构造离心载荷单元输入失败");
    status = parse_text_case("centrif_element.inp", text, &model, &spec,
                             &error);
    CHECK(status == CCX_OK && model.dload_count == 1 &&
              fabs(model.dloads[0].omega_squared - 2.5) < 1.0e-14,
          "单元号形式 CENTRIF 应解析成功并保存 ω²");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,0.,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造 ω² 为零输入失败");
    expect_parse_failure("centrif_zero_omega.inp", text, "ω²");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,-2.,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造负 ω² 输入失败");
    expect_parse_failure("centrif_negative_omega.inp", text, "ω²");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,inf,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造非有限 ω² 输入失败");
    expect_parse_failure("centrif_inf_omega.inp", text, "CENTRIF");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,0.\n",
                                   print_block),
            "构造零轴向输入失败");
    expect_parse_failure("centrif_zero_axis.inp", text, "轴向");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.\n",
                                   print_block),
            "构造缺字段输入失败");
    expect_parse_failure("centrif_missing_fields.inp", text, "9");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.,7.\n",
                                   print_block),
            "构造多字段输入失败");
    expect_parse_failure("centrif_extra_fields.inp", text, "9");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "99,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造未知单元输入失败");
    expect_parse_failure("centrif_unknown_element.inp", text, "不存在");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "NOSET,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造未知集合输入失败");
    expect_parse_failure("centrif_unknown_set.inp", text, "不存在");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", "",
                                   element_block, print_block),
            "构造缺密度输入失败");
    expect_parse_failure("centrif_no_density.inp", text, "DENSITY");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n"
                                   "EALL,CENTRIF,3.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造重复 CENTRIF 输入失败");
    expect_parse_failure("centrif_duplicate.inp", text, "多个");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   element_block,
                                   "*EL FILE\nCENT\n"),
            "构造 EL FILE CENT 输入失败");
    expect_parse_failure("centrif_el_file_cent.inp", text, "CENT");

    expect_parse_failure("centrif_plane_bad_axis.inp", plane_bad_axis,
                         "平面");
    expect_parse_failure("centrif_cax_bad_axis.inp", cax_bad_axis, "y 轴");
    expect_parse_failure("centrif_cax_bad_center.inp", cax_bad_center, "r=0");
    expect_parse_failure("centrif_spring.inp", spring_input, "只作用于");
    expect_parse_failure("centrif_dashpot.inp", dashpot_input, "只作用于");
}

/*
 * 检查 .dat 中离心力块内容、未加载单元零值以及位于应力块之后。
 */
static void test_centrifugal_dat_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,0.5\n6,1,0,0.5\n7,1,1,0.5\n8,0,1,0.5\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=BOTTOM\n1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "*BOUNDARY\nBOTTOM,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "1,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int stress_line;
    int centrif_line;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("centrif_output.inp", input, &model, &spec,
                             &error);
    CHECK(status == CCX_OK, "离心输出测试输入应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.el_print_s == 1 && spec.el_print_cent == 1,
              "应同时请求 S 和 CENT 输出");
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status == CCX_OK, "离心输出测试应求解成功");
    }
    if (status == CCX_OK) {
        snprintf(base, sizeof(base), "%s/centrif_output", g_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        CHECK(status == CCX_OK, "离心输出测试结果文件应写出");
    }
    if (status == CCX_OK) {
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        CHECK(file_contains(dat_path, "stresses (elem, integ.pnt."),
              ".dat 应包含应力块");
        CHECK(file_contains(dat_path,
                            "centrifugal force(element,omega square) for set EALL"),
              ".dat 应包含离心力块");
        CHECK(file_contains(dat_path, "         1  2.500000E+00"),
              "离心力块元素 1 应输出 ω²=2.5");
        CHECK(file_contains(dat_path, "         2  0.000000E+00"),
              "无离心载荷元素应输出 0");
        stress_line = file_line_with(dat_path, "stresses (");
        centrif_line = file_line_with(dat_path, "centrifugal force");
        CHECK(stress_line > 0 && centrif_line > stress_line,
              "离心力块应位于应力块之后");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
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
 * 检查 ROT、NT、PEEQ 输出分量解析、非法分量和 *STEP 标志复位。
 */
static void test_output_component_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n";
    static const char *const blocks =
        "*NODE PRINT,NSET=NALL\nU,ROT,NT,RF\n"
        "*NODE FILE\nU,ROT,NT\n"
        "*EL FILE\nS,E,PEEQ\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const reset_blocks =
        "*NODE PRINT,NSET=NALL\nU,ROT,NT,RF\n"
        "*NODE FILE\nU,ROT,NT\n"
        "*EL FILE\nS,E,PEEQ\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n"
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s*END STEP\n", base, blocks);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("output_components.inp", text, &model, &spec,
                             &error);
    CHECK(status == CCX_OK, "ROT/NT/PEEQ 输出分量应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.node_print_rot && spec.node_print_nt &&
                  spec.node_print_u && spec.node_print_rf,
              "应登记节点位移、转角、温度和反力打印");
        CHECK(spec.node_file_rot && spec.node_file_u && spec.node_file_nt,
              "应登记节点位移、转角和温度文件输出");
        CHECK(spec.el_file_s && spec.el_file_e && spec.el_file_peeq,
              "应登记单元应力、应变和等效塑性应变文件输出");
        CHECK(spec.el_print_s && spec.el_print_e && spec.el_print_peeq,
              "应登记单元应力、应变和等效塑性应变打印");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, reset_blocks);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("output_reset.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK, "两分析步输出复位输入应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.has_dynamic && !spec.node_print_u &&
                  !spec.node_print_rot && !spec.node_print_nt &&
                  !spec.node_file_rot && !spec.node_file_nt &&
                  !spec.el_file_s &&
                  !spec.el_file_peeq && !spec.el_print_s &&
                  !spec.el_print_peeq,
              "新分析步应复位全部节点和单元输出标志");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*NODE PRINT,NSET=NALL\nBOGUS\n*END STEP\n",
             base);
    expect_parse_failure("output_bad_node_print.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s*NODE FILE\nBOGUS\n*END STEP\n", base);
    expect_parse_failure("output_node_file_bogus.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s*EL FILE\nSDV\n*END STEP\n", base);
    expect_parse_failure("output_el_file_sdv.inp", text, "SDV");
    snprintf(text, sizeof(text), "%s*EL PRINT,ELSET=EALL\nSDV\n*END STEP\n",
             base);
    expect_parse_failure("output_el_print_sdv.inp", text, "SDV");
}

/*
 * 检查 B31 扭转和悬臂弯曲转角、S4 壳刚体转角的 DAT/FRD 输出解析值。
 */
static void test_rotation_output(void)
{
    static const char *const torsion =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=CIRC\n"
        "0.1,0.1\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n2,1,3\n2,4,5\n"
        "*STEP\n*STATIC\n*CLOAD\n2,6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    static const char *const bending =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    static const char *const shell_rotation =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n"
        "1,1,3,0.\n1,4,4,0.01\n1,5,6,0.\n"
        "2,1,3,0.\n2,4,4,0.01\n2,5,6,0.\n"
        "3,1,2,0.\n3,3,3,0.01\n3,4,4,0.01\n3,5,6,0.\n"
        "4,1,2,0.\n4,3,3,0.01\n4,4,4,0.01\n4,5,6,0.\n"
        "*STEP\n*STATIC\n"
        "*NODE PRINT,NSET=NALL\nROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected;
    double values[3];
    double frd_value = 0.0;
    int status;

    status = run_static_text_case("rot_b31_torsion.inp", torsion, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "B31 扭转转角测试应求解成功");
    expected = 1.0 / (400.0 * 3.14159265358979323846 * 0.1 * 0.1 * 0.1 *
                      0.1 / 32.0);
    CHECK(fabs(result.rotations[1 * 3 + 2] - expected) <
              1.0e-7 * expected,
          "B31 圆截面扭转角应为 TL/(GJ)");
    snprintf(base, sizeof(base), "%s/rot_b31_torsion", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "B31 扭转结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(dat_path,
                        "rotations (rotx,roty,rotz) for set NALL and time"),
          "DAT 应包含官方格式节点转角块标题");
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                      values),
            "DAT 转角块应包含节点 2");
    CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
          "DAT 输出扭转角应与解析值一致");
    CHECK(file_contains(frd_path, " -4  ROT         4    1") &&
              file_contains(frd_path, " -5  ROTX        1    2    1    0") &&
              file_contains(frd_path, " -5  ROTY        1    2    2    0") &&
              file_contains(frd_path, " -5  ROTZ        1    2    3    0"),
          "FRD 应包含 ROT/ROTX/ROTY/ROTZ 块定义");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 2, &frd_value),
          "FRD 转角块应包含节点 2");
    CHECK(fabs(frd_value - expected) < 1.0e-4 * expected,
          "FRD 输出扭转角应与解析值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("rot_b31_bending.inp", bending, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "B31 悬臂弯曲转角测试应求解成功");
    expected = 1.0 / (2.0 * 1000.0 * (0.05 * 0.1 * 0.1 * 0.1 / 12.0));
    CHECK(fabs(result.rotations[1 * 3 + 1] - expected) <
              1.0e-7 * expected,
          "B31 悬臂端转角应为 FL^2/(2EI)");
    snprintf(base, sizeof(base), "%s/rot_b31_bending", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "B31 弯曲结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                      values),
            "DAT 弯曲转角块应包含节点 2");
    CHECK(fabs(values[1] - expected) < 1.0e-5 * expected,
          "DAT 悬臂端转角应与解析值一致");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 1, &frd_value),
          "FRD 弯曲转角块应包含节点 2");
    CHECK(fabs(frd_value - expected) < 1.0e-4 * expected,
          "FRD 悬臂端转角应与解析值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("rot_s4_rigid.inp", shell_rotation, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "S4 刚体转动测试应求解成功");
    CHECK(fabs(result.rotations[2 * 3 + 0] - 0.01) < 1.0e-10 &&
              fabs(result.rotations[0] - 0.01) < 1.0e-10,
          "S4 壳节点转角应等于指定位移解析转角");
    snprintf(base, sizeof(base), "%s/rot_s4_rigid", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "S4 刚体转动结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 3, 3,
                                      values),
            "DAT 壳转角块应包含节点 3");
    CHECK(fabs(values[0] - 0.01) < 1.0e-6,
          "DAT 壳节点转角应与解析转角一致");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 3, 0, &frd_value),
          "FRD 壳转角块应包含节点 3");
    CHECK(fabs(frd_value - 0.01) < 1.0e-6,
          "FRD 壳节点转角应与解析转角一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查初始温度和 *TEMPERATURE 覆盖下的节点温度 DAT 输出、NSET 过滤和集合展开。
 */
static void test_temperature_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=HOT,GENERATE\n2,3,1\n"
        "*NSET,NSET=PART\n1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nHOT,100.\n"
        "*NODE PRINT,NSET=PART\nNT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    int status;

    status = run_static_text_case("temp_node_print.inp", input, &model, &spec,
                                  &result, &error);
    REQUIRE(status == CCX_OK, "节点温度输出测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_print", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "节点温度结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    CHECK(file_contains(dat_path,
                        "temperatures for set PART and time"),
          "DAT 应包含官方格式节点温度块标题");
    REQUIRE(read_dat_last_node_values(dat_path, "temperatures for set", 1, 1,
                                      &value),
            "DAT 温度块应包含节点 1");
    CHECK(fabs(value - 20.0) < 1.0e-6,
          "未覆盖节点应输出初始温度 20");
    REQUIRE(read_dat_last_node_values(dat_path, "temperatures for set", 2, 1,
                                      &value),
            "DAT 温度块应包含节点 2");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "集合展开后的节点应输出 *TEMPERATURE 覆盖值 100");
    CHECK(!file_contains(dat_path, "         3  1.000000E+02"),
          "NSET 过滤外的节点 3 不应写入温度块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *NODE FILE,NT 的 FRD NDTEMP 标量块：初始温度与 *TEMPERATURE 覆盖值、
 * 无温度场默认零值、与节点位移块共存以及块头和步长记录头格式。
 */
static void test_node_file_temperature_output(void)
{
    static const char *const override_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=HOT,GENERATE\n2,3,1\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nHOT,100.\n"
        "*NODE FILE\nU,NT\n*END STEP\n";
    static const char *const zero_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*NODE FILE\nNT\n*END STEP\n";
    char base[1024];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    int status;

    status = run_static_text_case("temp_node_file_override.inp",
                                  override_input, &model, &spec, &result,
                                  &error);
    REQUIRE(status == CCX_OK, "节点温度文件输出覆盖测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_file_override", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "节点温度文件结果应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  NDTEMP      1    1") &&
              file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
          "FRD 应包含官方命名 NDTEMP 温度块头");
    CHECK(file_contains(frd_path, " -4  DISP"),
          "NDTEMP 块应与节点位移块共存");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 1, 0, &value),
            "FRD NDTEMP 块应包含节点 1");
    CHECK(fabs(value - 20.0) < 1.0e-6,
          "未覆盖节点应输出初始温度 20");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 2, 0, &value),
            "FRD NDTEMP 块应包含节点 2");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "集合展开后的节点应输出 *TEMPERATURE 覆盖值 100");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 3, 0, &value),
            "FRD NDTEMP 块应包含节点 3");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "覆盖集合内末节点应输出 *TEMPERATURE 目标值 100");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("temp_node_file_zero.inp", zero_input,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, "无温度场节点温度文件测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_file_zero", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "无温度场节点温度文件应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  NDTEMP      1    1") &&
              file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
          "无温度场时仍应写出 NDTEMP 块");
    CHECK(file_contains(frd_path, " 1PSTEP"),
          "仅请求 NT 时应写出 FRD 步长记录头");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 1, 0, &value),
            "无温度场 NDTEMP 块应包含节点 1");
    CHECK(fabs(value) < 1.0e-12, "无温度场节点 1 温度应为零");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 2, 0, &value),
            "无温度场 NDTEMP 块应包含节点 2");
    CHECK(fabs(value) < 1.0e-12, "无温度场节点 2 温度应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *BEAM SECTION 的 OFFSET1/OFFSET2 解析、字段保存、正负零值、非法值、
 * PIPE/BOX 非零偏移解析与字段保存、非有限与未知选项错误、节点厚度拒绝以及接触/绑定组合拒绝。
 */
static void test_beam_offset_parser(void)
{
    static const char *const format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT%s\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const pipe_zero_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=%s%s\n"
        "%s\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonnumeric =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=abc\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_nan =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=nan\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_inf =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET2=inf\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSETX=0.1\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const pipe_nonfinite =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE,OFFSET1=nan\n"
        "0.05,0.01\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const box_unknown =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=BOX,OFFSETX=0.1\n"
        "0.1,0.1,0.01,0.01,0.01,0.01\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nodal_thickness =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=0.2,"
        "NODAL THICKNESS\n0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=RECT,OFFSET1=0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=RECT,OFFSET2=-0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_pipe_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=PIPE,OFFSET1=0.2\n"
        "0.05,0.01\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_box_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=BOX,OFFSET2=-0.1\n"
        "0.1,0.1,0.01,0.01,0.01,0.01\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[2048];
    int status;
    int i;

    {
        static const char *const options[6] = {
            "", ",OFFSET1=0.25", ",OFFSET1=-0.3", ",OFFSET2=0.2",
            ",OFFSET1=0.1,OFFSET2=-0.4", ",OFFSET1=0.,OFFSET2=0."
        };
        static const double expected1[6] = {0.0, 0.25, -0.3, 0.0, 0.1, 0.0};
        static const double expected2[6] = {0.0, 0.0, 0.0, 0.2, -0.4, 0.0};

        for (i = 0; i < 6; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), format, options[i]);
            status = parse_text_case("beam_offset_valid.inp", text, &model,
                                     &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1,
                  "带 OFFSET1/OFFSET2 的梁截面应已建立");
            CHECK(fabs(model.sections[0].beam_offset1 - expected1[i]) <
                      1.0e-14 &&
                      fabs(model.sections[0].beam_offset2 - expected2[i]) <
                          1.0e-14,
                  "梁截面应保存解析得到的 OFFSET1 和 OFFSET2 数值");
            CHECK(model.sections[0].offset == 0.0,
                  "梁截面不应修改壳/实体共用的 offset 字段");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const sections[2] = {"PIPE", "BOX"};
        static const char *const data[2] = {
            "0.05,0.01", "0.1,0.1,0.01,0.01,0.01,0.01"
        };
        static const char *const options[3] = {
            ",OFFSET1=0.,OFFSET2=0.",
            ",OFFSET1=0.2",
            ",OFFSET1=-0.1,OFFSET2=0.25"
        };
        static const double expected1[3] = {0.0, 0.2, -0.1};
        static const double expected2[3] = {0.0, 0.0, 0.25};
        int s;
        int o;

        for (s = 0; s < 2; ++s) {
            for (o = 0; o < 3; ++o) {
                ccx_error_init(&error);
                ccx_model_init(&model);
                ccx_analysis_spec_init(&spec);
                snprintf(text, sizeof(text), pipe_zero_format, sections[s],
                         options[o], data[s]);
                status = parse_text_case("beam_offset_pipe_box.inp", text,
                                         &model, &spec, &error);
                REQUIRE(status == CCX_OK, error.message);
                CHECK(model.sections[0].beam_offset1 ==
                          expected1[o] &&
                          model.sections[0].beam_offset2 == expected2[o],
                      "PIPE/BOX 应保存解析得到的 OFFSET1 和 OFFSET2");
                CHECK(model.sections[0].beam_shape == (s == 0 ? 3 : 4) &&
                          model.sections[0].beam_dim1 ==
                              model.sections[0].beam_params[0],
                      "PIPE/BOX 偏移截面应保留形状与尺寸参数");
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
    expect_parse_failure("beam_offset_nonnumeric.inp", nonnumeric,
                         "有限数值");
    expect_parse_failure("beam_offset_nan.inp", nonfinite_nan, "有限数值");
    expect_parse_failure("beam_offset_inf.inp", nonfinite_inf, "有限数值");
    expect_parse_failure("beam_offset_unknown.inp", unknown_option, "不支持");
    expect_parse_failure("beam_offset_pipe_nan.inp", pipe_nonfinite,
                         "有限数值");
    expect_parse_failure("beam_offset_box_unknown.inp", box_unknown,
                         "不支持");
    expect_parse_failure("beam_offset_nodal_thickness.inp", nodal_thickness,
                         "NODAL THICKNESS");
    expect_parse_failure("beam_offset_contact.inp", contact_beam_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_tie.inp", tie_beam_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_pipe_contact.inp", contact_pipe_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_box_tie.inp", tie_box_offset,
                         "接触或绑定");
}


/*
 * 检查带转动自由度梁/壳节点的 *RIGID BODY 关键字解析和方程数量。
 */
static void test_rigid_body_rotational_parser(void)
{
    static const char *const beam_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*NSET,NSET=TIP\n2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const shell_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*RIGID BODY,ELSET=E1,REF NODE=5,ROT NODE=6\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("rb_rot_beam_parser.inp", beam_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.rigid_body_count == 1 &&
              model.rigid_bodies[0].node_count == 1 &&
              model.equation_count == 6,
          "梁节点刚性体应解析并生成 6 个自由度方程");
    CHECK(model.equations[3].term_count == 2 &&
              model.equations[3].terms[0].dof == 4 &&
              model.equations[3].terms[1].dof == 1 &&
              fabs(model.equations[3].terms[1].coefficient + 1.0) <
                  1.0e-12,
          "梁节点首个转动方程应把自由度 4 约束为 ROT 自由度 1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("rb_rot_shell_parser.inp", shell_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.rigid_body_count == 1 &&
              model.rigid_bodies[0].node_count == 4 &&
              model.equation_count == 24,
          "S4 壳 ELSET 刚性体应解析并生成 4*6 个方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *KINEMATIC 转动自由度 4～6 的解析、方程生成、错误边界和
 * 耦合转角结果输出。
 */
static void test_kinematic_rotational_parser(void)
{
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n";
    static const char *const solid_prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SURFACE,TYPE=NODE,NAME=S\n2\n";
    static const char *const mixed_prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,1,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ET\n2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.\n"
        "*SURFACE,TYPE=NODE,NAME=S\n2\n4\n";
    static const char *const torsion_output =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n3,0,0,2\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=CIRC\n"
        "0.1,0.1\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,6,1.\n"
        "*NODE PRINT,NSET=NALL\nROT\n*NODE FILE\nROT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    double expected;
    double values[3];
    double frd_value = 0.0;
    int i;
    int status;

    /* 仅转动自由度 4～6：每个表面节点生成 3 个转动方程，参考节点转动被激活。 */
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kin_rot_only.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 3, "仅转动耦合应生成 3 个方程");
    for (i = 0; i < 3; ++i) {
        CHECK(model.equations[i].term_count == 2 &&
                  model.equations[i].terms[0].node_index == 1 &&
                  model.equations[i].terms[0].dof == i + 4 &&
                  fabs(model.equations[i].terms[0].coefficient - 1.0) <
                      1.0e-12 &&
                  model.equations[i].terms[1].node_index == 2 &&
                  model.equations[i].terms[1].dof == i + 4 &&
                  fabs(model.equations[i].terms[1].coefficient + 1.0) <
                      1.0e-12,
              "转动耦合方程应为 theta_node - theta_ref = 0");
    }
    {
        unsigned char *active = NULL;
        status = ccx_analysis_build_active_mask(&model, &active, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(active[1 * 6 + 3] && active[1 * 6 + 4] && active[1 * 6 + 5] &&
                  active[2 * 6 + 3] && active[2 * 6 + 4] &&
                  active[2 * 6 + 5],
              "表面节点与无单元连接的参考节点转动自由度应为活动");
        free(active);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单自由度范围只生成对应方程；1～6 范围同时生成平移方程和转动方程。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n5\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    status = parse_text_case("kin_rot_single.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 1 &&
              model.equations[0].terms[0].dof == 5 &&
              model.equations[0].terms[1].dof == 5,
          "单个转动自由度应只生成对应方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,3\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    status = parse_text_case("kin_all_dofs.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 6, "1～6 自由度应生成 6 个方程");
    CHECK(model.equations[0].term_count == 2 &&
              model.equations[0].terms[0].dof == 1 &&
              model.equations[0].terms[1].dof == 1,
          "r=(-1,0,0) 时 x 方向平移方程只含节点与参考节点同向项");
    CHECK(model.equations[1].term_count == 3 &&
              model.equations[1].terms[0].dof == 2 &&
              model.equations[1].terms[2].node_index == 2 &&
              model.equations[1].terms[2].dof == 6 &&
              fabs(model.equations[1].terms[2].coefficient - 1.0) <
                  1.0e-12,
          "平移-转动交叉项系数应符合 r 的刚体运动符号");
    CHECK(model.equations[3].terms[0].dof == 4 &&
              model.equations[4].terms[0].dof == 5 &&
              model.equations[5].terms[0].dof == 6,
          "后三个方程应为转动自由度 4～6");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 参考节点与表面节点重合（r=0）时平移方程不含交叉项且仍生成转动方程。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n*STEP\n*STATIC\n*END STEP\n");
    status = parse_text_case("kin_zero_offset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 6 &&
              model.equations[0].term_count == 2 &&
              model.equations[1].term_count == 2 &&
              model.equations[2].term_count == 2 &&
              model.equations[3].term_count == 2,
          "r=0 时平移和转动方程都只含节点与参考节点两项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n0\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_zero.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,7\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_seven.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n6,4\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_reverse.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\nA\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_text.inp", text, "起始自由度");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_missing.inp", text, "缺少数据行");
    snprintf(text, sizeof(text),
             "%s*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_without_coupling.inp", text, "紧跟");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_missing_kinematic.inp", text, "KINEMATIC");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC,FOO=1\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,ORIENTATION=O1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_orientation.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n5,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=99,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_bad_ref.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=0,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_zero_ref.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*COUPLING,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_missing_ref.inp", text, "REF NODE");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             solid_prefix);
    expect_parse_failure("kin_rotation_on_solid.inp", text, "转动自由度");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=5,SURFACE=S,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             mixed_prefix);
    expect_parse_failure("kin_rotation_mixed.inp", text, "转动自由度");

    /* 参考节点转动自由度无单元连接时，耦合转角结果及 DAT/FRD ROT 输出。 */
    {
        CcxStaticResult result;
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_text_case("kin_rot_torsion.inp", torsion_output,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        REQUIRE(status == CCX_OK, error.message);
        expected = 1.0 / (400.0 * 3.14159265358979323846 *
                          0.1 * 0.1 * 0.1 * 0.1 / 32.0);
        CHECK(fabs(result.rotations[1 * 3 + 2] - expected) <
                  1.0e-7 * expected &&
                  fabs(result.rotations[2 * 3 + 2] - expected) <
                      1.0e-7 * expected,
              "耦合表面节点与参考节点转角应等于圆截面扭角 TL/(GJ)");
        CHECK(fabs(result.displacements[1 * 3 + 0]) < 1.0e-12 &&
                  fabs(result.displacements[1 * 3 + 1]) < 1.0e-12,
              "纯转动耦合不应产生平动位移");
        snprintf(base, sizeof(base), "%s/kin_rot_torsion", g_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz) for set"),
              "耦合算例 DAT 应写出节点转角块");
        REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                          values),
                "耦合算例 DAT 转角块应包含表面节点 2");
        CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
              "耦合算例 DAT 表面节点转角应与解析值一致");
        REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 3, 3,
                                          values),
                "耦合算例 DAT 转角块应包含参考节点 3");
        CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
              "耦合算例 DAT 参考节点转角应与解析值一致");
        CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 2, &frd_value) &&
                  fabs(frd_value - expected) < 1.0e-4 * expected,
              "耦合算例 FRD 表面节点 ROT 转角应与解析值一致");
        CHECK(read_frd_last_node_value(frd_path, "ROT", 3, 2, &frd_value) &&
                  fabs(frd_value - expected) < 1.0e-4 * expected,
              "耦合算例 FRD 参考节点 ROT 转角应与解析值一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
    }
    ccx_model_free(&model);
}

/*
 * 检查 MASS 点质量单元与 *MASS 关键字的解析、类型属性、活动自由度和错误边界。
 */
static void test_mass_parser(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n1,1\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxElementType type = CCX_ELEMENT_T3D2;
    const CcxElementTypeInfo *info;
    unsigned char *active = NULL;
    ccx_int set_index;
    char text[4096];
    int status;

    CHECK(ccx_element_type_from_name("MASS", &type) &&
              type == CCX_ELEMENT_MASS,
          "MASS 单元类型名称应不区分大小写解析");
    CHECK(ccx_element_type_from_name("mass", &type) &&
              type == CCX_ELEMENT_MASS,
          "小写 mass 单元类型名称应解析");
    info = ccx_element_type_info(CCX_ELEMENT_MASS);
    REQUIRE(info != NULL, "MASS 单元类型信息应存在");
    CHECK(info->category == CCX_CATEGORY_MASS && info->node_count == 1 &&
              info->dof_per_node == 3 && info->integration_point_count == 0 &&
              info->face_count == 0,
          "MASS 单元应为单节点、3 平移自由度、无积分点和载荷面");

    /* 基本正例：单节点 MASS、ELSET、质量值、活动自由度。 */
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n2.5\n*STEP\n*STATIC\n*END STEP\n", prefix);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_basic.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.element_count == 1, "应解析一个 MASS 单元");
    CHECK(model.elements[0].type == CCX_ELEMENT_MASS &&
              model.elements[0].node_count == 1 &&
              model.elements[0].node_index[0] == 0,
          "MASS 单元应保存单个节点索引");
    CHECK(model.elements[0].mass_defined == 1 &&
              fabs(model.elements[0].mass_value - 2.5) < 1.0e-14,
          "MASS 单元应保存 *MASS 质量值");
    set_index = ccx_model_find_element_set(&model, "EM");
    CHECK(set_index != CCX_INDEX_NONE &&
              model.element_sets[set_index].count == 1,
          "*ELEMENT ELSET 应包含 MASS 单元");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0] && active[1] && active[2] && !active[3] &&
              !active[4] && !active[5],
          "仅连接 MASS 的节点应激活 3 个平移自由度");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 一个 *ELSET 汇总多个 MASS 单元，共用同一质量值。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=MASS\n1,1\n2,2\n"
             "*ELSET,ELSET=EM\n1\n"
             "*ELSET,ELSET=EM\n2\n"
             "*MASS,ELSET=EM\n3.5\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_multi.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.element_count == 2 &&
              model.elements[0].mass_defined &&
              model.elements[1].mass_defined &&
              fabs(model.elements[0].mass_value - 3.5) < 1.0e-14 &&
              fabs(model.elements[1].mass_value - 3.5) < 1.0e-14,
          "同一点质量集合的多个 MASS 单元应共用质量值");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0 * 6] && active[0 * 6 + 1] && active[0 * 6 + 2] &&
              active[1 * 6] && active[1 * 6 + 1] && active[1 * 6 + 2],
          "多个 MASS 节点应激活各自平移自由度");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 不同 ELSET 的 MASS 块可赋予不同质量值。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=MASS,ELSET=E1\n1,1\n"
             "*ELEMENT,TYPE=MASS,ELSET=E2\n2,2\n"
             "*MASS,ELSET=E1\n1.0\n"
             "*MASS,ELSET=E2\n2.0\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_two_sets.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.elements[0].mass_value - 1.0) < 1.0e-14 &&
              fabs(model.elements[1].mass_value - 2.0) < 1.0e-14,
          "不同 ELSET 块应保存各自质量值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    snprintf(text, sizeof(text),
             "%s*MASS\n2.5\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_missing_elset.inp", text, "缺少 ELSET");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_missing_data.inp", text, "缺少完整");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n,\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_empty_data.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\nabc\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_text_data.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n0.0\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_zero.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n-1.0\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_negative.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\nnan\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_nan.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0e999\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_inf.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0,2.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_two_fields.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n2.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_two_rows.inp", text, "只能有一行");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=NO_SUCH\n1.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_unknown_set.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM,TEMPERATURE\n1.0\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n*MASS,ELSET=EM\n2.0\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ET\n1,1,2\n"
             "*ELEMENT,TYPE=MASS,ELSET=EM\n2,3\n"
             "*MASS,ELSET=ET\n1.0\n*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("mass_wrong_set.inp", text, "只能赋予 MASS");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EM,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_solid_section.inp", text, "点质量");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EC\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=MASS,ELSET=EM\n2,8\n"
             "*ELSET,ELSET=MIX\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=MIX,MATERIAL=EL\n"
             "*MASS,ELSET=EM\n1.0\n*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("mass_mixed_solid_section.inp", text, "点质量");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*MASS,ELSET=EM\n1.0\n*END STEP\n", prefix);
    expect_parse_failure("mass_inside_step.inp", text, "*STEP 之前");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_undefined.inp", text, "缺少 *MASS 定义");
    expect_parse_failure("mass_extra_node.inp",
                         "*NODE\n1,0,0,0\n2,1,0,0\n"
                         "*ELEMENT,TYPE=MASS\n1,1,2\n"
                         "*STEP\n*STATIC\n*END STEP\n", "字段过多");
    expect_parse_failure("mass_unknown_node.inp",
                         "*NODE\n1,0,0,0\n"
                         "*ELEMENT,TYPE=MASS\n1,9\n"
                         "*STEP\n*STATIC\n*END STEP\n", "不存在的节点");
}

/*
 * 检查 *ELASTIC 的各向异性与正交各向异性解析、常数顺序、字段校验和组合拒绝。
 */
static void test_anisotropic_elastic_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const aniso_constants =
        "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
        "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
        "260000.,270000.,280000.,290000.,500000.\n";
    static const char *const aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const diag21 =
        "1000.,0.,2000.,0.,0.,3000.,0.,0.,0.,400.,0.,0.,0.,0.,500.,"
        "0.,0.,0.,0.,0.,600.\n";
    static const char *const nonpd21 =
        "1000.,1500.,1000.,0.,0.,1000.,0.,0.,0.,500.,0.,0.,0.,400.,0.,"
        "0.,0.,0.,0.,0.,300.\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1200,400,1200,400,400,1200,400,400\n400\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;
    int j;

    /* 官方顺序 21 常数分三行累计：检查全部关键映射和对称性。 */
    snprintf(text, sizeof(text), "%s%s%s%s", mesh3d, aniso_material,
             aniso_constants, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_basic.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.material_count == 1, "应解析一个材料");
    CHECK(model.materials[0].elastic_defined &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性材料应标记 ANISOTROPIC 类型");
    CHECK(model.materials[0].young == 0.0 &&
              model.materials[0].poisson == 0.0,
          "各向异性材料不应使用各向同性 E、nu 字段");
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 300000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[1] - 110000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[2] - 130000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[3] - 160000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[4] - 200000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[5] - 250000.0) < 1.0e-6,
          "各向异性正应力-剪应力耦合常数映射错误");
    CHECK(fabs(model.materials[0].elastic_matrix[7] - 320000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[8] - 140000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[9] - 170000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[10] - 210000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[11] - 260000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[14] - 350000.0) < 1.0e-6,
          "各向异性 yy、zz 刚度和耦合常数映射错误");
    CHECK(fabs(model.materials[0].elastic_matrix[21] - 390000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[23] - 280000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[28] - 440000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[35] - 500000.0) < 1.0e-6,
          "各向异性剪切刚度映射错误");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            CHECK(fabs(model.materials[0].elastic_matrix[i * 6 + j] -
                       model.materials[0].elastic_matrix[j * 6 + i]) < 1.0e-9,
                  "各向异性刚度矩阵应保持对称");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单行 21 常数对角矩阵：验证单行累计和零耦合项。 */
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, diag21,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_single_line.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              fabs(model.materials[0].elastic_matrix[0] - 1000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[7] - 2000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[14] - 3000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 500.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12 &&
              model.materials[0].elastic_matrix[1] == 0.0,
          "单行各向异性对角常数应正确映射");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 旧格式两行 ORTHO：8+1 个常数，正应力与剪应力无耦合。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, ortho_material,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_two_lines.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
              fabs(model.materials[0].elastic_matrix[0] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[1] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[2] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[7] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[8] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[14] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 400.0) < 1.0e-12 &&
              model.materials[0].elastic_matrix[3] == 0.0,
          "正交各向异性 9 常数应正确填充对角与剪切项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* ORTHOTROPIC 别名与单行 9 常数。 */
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHOTROPIC\n"
             "1200,400,1200,400,400,1200,400,400,400\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orthotropic_alias.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
              fabs(model.materials[0].elastic_matrix[35] - 400.0) < 1.0e-12,
          "TYPE=ORTHOTROPIC 应按正交各向异性解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 字段不足、多余/温度列、非数值和非有限值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "%s", mesh3d, section_step);
    expect_parse_failure("aniso_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s%s%s1.0\n%s", mesh3d, aniso_material,
             aniso_constants, section_step);
    expect_parse_failure("aniso_extra.inp", text, "只接受 21");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,abc,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.\n%s",
             mesh3d, section_step);
    expect_parse_failure("aniso_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,1e999,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.\n%s",
             mesh3d, section_step);
    expect_parse_failure("aniso_non_finite.inp", text, "有限数");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, nonpd21,
             section_step);
    expect_parse_failure("aniso_non_pd.inp", text, "正定");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHO\n"
             "1200,400,1200,400,400,1200,400,400,400,400,1.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_extra.inp", text, "只接受 9");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHO\n1200,400,1200,400,400,1200,400,400\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=UNKNOWN\n1000.,0.3\n%s", mesh3d, section_step);
    expect_parse_failure("elastic_unknown_type.inp", text, "不支持");

    /* 与塑性、蠕变、超弹性、热膨胀组合和重复定义均拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s*PLASTIC\n300.,0.\n%s", mesh3d,
             aniso_material, aniso_constants, section_step);
    expect_parse_failure("aniso_plastic.inp", text, "PLASTIC");
    snprintf(text, sizeof(text), "%s%s%s*CREEP,LAW=NORTON\n1.,2.\n%s",
             mesh3d, aniso_material, aniso_constants, section_step);
    expect_parse_failure("aniso_creep.inp", text, "CREEP");
    snprintf(text, sizeof(text), "%s%s%s*EXPANSION\n1e-5\n%s", mesh3d,
             aniso_material, aniso_constants, section_step);
    expect_parse_failure("aniso_expansion.inp", text, "EXPANSION");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n*EXPANSION\n1e-5\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, aniso_constants,
             section_step);
    expect_parse_failure("aniso_expansion_first.inp", text, "EXPANSION");
    snprintf(text, sizeof(text), "%s%s%s*HYPERELASTIC,NEO HOOKE\n0.5,0.01\n%s",
             mesh3d, aniso_material, aniso_constants, section_step);
    expect_parse_failure("aniso_hyperelastic.inp", text, "HYPERELASTIC");
    snprintf(text, sizeof(text), "%s%s%s*ELASTIC,TYPE=ANISOTROPIC\n%s%s",
             mesh3d, aniso_material, aniso_constants, aniso_constants,
             section_step);
    expect_parse_failure("aniso_duplicate.inp", text, "重复定义");

    /* 温度载荷仍明确拒绝；非零初始温度允许用于温度相关矩阵求值。 */
    snprintf(text, sizeof(text), "%s%s%s*STEP\n*STATIC\n*TEMPERATURE\n"
             "NALL,100.\n*END STEP\n", mesh3d, aniso_material,
             aniso_constants);
    expect_parse_failure("aniso_temperature.inp", text, "温度载荷");

    /* 二维实体、轴对称、桁架、梁和壳使用各向异性材料时明确拒绝。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_plane_stress.inp", text, "只支持三维实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
             "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_axisym.inp", text, "只支持三维实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_truss.inp", text, "只支持三维实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
             "%s%s*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_beam.inp", text, "只支持三维实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_shell.inp", text, "只支持三维实体单元");

    /* 接触/绑定与各向异性材料组合明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
             "*SURFACE,NAME=SMAST\n1,S1\n"
             "*TIE,NAME=T1\nSSLAV,SMAST\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, aniso_material, aniso_constants);
    expect_parse_failure("aniso_tie.inp", text, "接触或绑定");
}

/*
 * 检查 *ELASTIC,TYPE=ENGINEERING CONSTANTS 的工程常数顺序、柔度求逆得到的
 * 刚度矩阵、旧格式 8+1 数据行、单行/别名、温度数据、方向/分布组合以及
 * 字段、数值、正定、温度和材料组合错误边界。
 */
static void test_engineering_constants_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const old_format =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n";
    static const char *const single_format =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n";
    static const char *const isotropic_equivalent =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,0.3,0.3,0.3,384.61538461538464,"
        "384.61538461538464\n"
        "384.61538461538464\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,20.\n"
        "2000.,4000.,6000.,0.2,0.1,0.15,800.,1000.\n"
        "1200.,80.\n";
    static const char *const single_temperature_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.\n";
    static const char *const orientation_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n";
    static const char *const oriented_section =
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const distributed_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_nonpositive_e =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "0.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n";
    static const char *const bad_nonpositive_g =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,-500.\n600.\n";
    static const char *const bad_poisson =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,1.1,0.,0.,400.,500.\n600.\n";
    static const char *const nonincreasing_temperature =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,100.\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,50.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    /* 旧程序格式：第一行 8 个常数，第二行 G23，检查柔度求逆后的全部项。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, old_format, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_old_format.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.material_count == 1, "应解析一个工程常数材料");
    CHECK(model.materials[0].elastic_defined &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              model.materials[0].young == 0.0 &&
              model.materials[0].poisson == 0.0,
          "工程常数材料应保存 ENGINEERING 类型并清零各向同性参数");
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 1152.6990754548165) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[1] - 530.8678795108858) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[2] - 465.2549955263943) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[7] - 2314.345362362064) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[8] - 679.9880703847302) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[14] -
                   3292.5738144944826) < 1.0e-9,
          "工程常数正应力刚度项应与柔度矩阵求逆一致");
    CHECK(fabs(model.materials[0].elastic_matrix[6] -
               model.materials[0].elastic_matrix[1]) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[12] -
                   model.materials[0].elastic_matrix[2]) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[13] -
                   model.materials[0].elastic_matrix[8]) < 1.0e-12 &&
              model.materials[0].elastic_matrix[3] == 0.0 &&
              model.materials[0].elastic_matrix[4] == 0.0 &&
              model.materials[0].elastic_matrix[5] == 0.0,
          "工程常数刚度矩阵应保持对称且无正应力-剪应力耦合");
    CHECK(fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 500.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12,
          "工程常数 G12、G13、G23 应映射到三个剪切对角元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单行 9 常数与不带空格别名应得到同一矩阵。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, single_format,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_single_line.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              fabs(model.materials[0].elastic_matrix[0] - 1152.6990754548165) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12,
          "单行 9 个工程常数应按旧顺序解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERINGCONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_alias.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
              fabs(model.materials[0].elastic_matrix[14] -
                   3292.5738144944826) < 1.0e-9,
          "不带空格的 ENGINEERINGCONSTANTS 别名应按工程常数解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性等效工程常数应与 E、nu 公式矩阵一致。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, isotropic_equivalent,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_isotropic.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 1346.1538461538462) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[1] - 576.9230769230769) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[7] - 1346.1538461538462) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[14] -
                   1346.1538461538462) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[21] - 384.61538461538464) <
                  1.0e-9 &&
              fabs(model.materials[0].elastic_matrix[35] - 384.61538461538464) <
                  1.0e-9,
          "各向同性等效工程常数应还原 E、nu 各向同性刚度矩阵");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度列、多温度点与单行带温度列。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, temperature_material,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_temperature.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 2 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   20.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[1].temperature -
                   80.0) < 1.0e-12,
          "工程常数应保存严格递增的两个温度点");
    CHECK(fabs(model.materials[0].elastic_matrix_points[0].matrix[0] -
               1152.6990754548165) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[0] -
                   2305.398150909633) < 1.0e-9 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[35] -
                   1200.0) < 1.0e-9,
          "工程常数温度点应按各自常数转换为刚度矩阵");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", mesh3d,
             single_temperature_material,
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_single_temperature.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_matrix_point_count == 1 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   20.0) < 1.0e-12,
          "单行 9 常数加温度列应解析为一个温度点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 与 *ORIENTATION 和 *DISTRIBUTION 组合应解析通过并保存引用。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, orientation_material,
             oriented_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_orientation.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 1 &&
              model.sections[0].orientation_index == 0 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING,
          "工程常数材料应可与矩形 *ORIENTATION 组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, orientation_material,
             distributed_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("engineering_distribution.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.distribution_count == 1 && model.orientation_count == 1 &&
              model.orientations[0].distribution_index == 0,
          "工程常数材料应可与分布方向 *DISTRIBUTION 组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 字段不足、字段过多、非数值和非有限值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, single_format,
             section_step);
    {
        char extra[1024];
        snprintf(extra, sizeof(extra),
                 "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
                 "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.,1.\n%s",
                 mesh3d, section_step);
        expect_parse_failure("engineering_extra.inp", extra, "只接受 9");
    }
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,abc,0.15,400.,500.\n600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,1e999.\n600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_non_finite.inp", text, "有限数");

    /* E/G 非正、泊松比破坏柔度正定、温度非递增和常值/温度混用。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_nonpositive_e,
             section_step);
    expect_parse_failure("engineering_bad_e.inp", text, "必须大于 0");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_nonpositive_g,
             section_step);
    expect_parse_failure("engineering_bad_g.inp", text, "必须大于 0");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, bad_poisson,
             section_step);
    expect_parse_failure("engineering_bad_poisson.inp", text, "正定");
    snprintf(text, sizeof(text), "%s%s%s", mesh3d,
             nonincreasing_temperature, section_step);
    expect_parse_failure("engineering_temp_order.inp", text, "严格递增");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.,20.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_mixed_temp.inp", text,
                         "不能混合常值和温度相关");

    /* 重复定义、与非线性/膨胀组合、非三维实体、温度载荷和绑定拒绝。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n"
             "*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
             "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.,600.\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*PLASTIC\n300.,0.\n%s", mesh3d, single_format,
             section_step);
    expect_parse_failure("engineering_plastic.inp", text, "PLASTIC");
    snprintf(text, sizeof(text),
             "%s%s*CREEP,LAW=NORTON\n1.,2.\n%s", mesh3d, single_format,
             section_step);
    expect_parse_failure("engineering_creep.inp", text, "CREEP");
    snprintf(text, sizeof(text),
             "%s%s*EXPANSION\n1e-5\n%s", mesh3d, single_format,
             section_step);
    expect_parse_failure("engineering_expansion.inp", text, "EXPANSION");
    snprintf(text, sizeof(text),
             "%s%s*HYPERELASTIC,NEO HOOKE\n0.5,0.01\n%s", mesh3d,
             single_format, section_step);
    expect_parse_failure("engineering_hyperelastic.inp", text,
                         "HYPERELASTIC");
    snprintf(text, sizeof(text),
             "%s%s*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             mesh3d, single_format);
    expect_parse_failure("engineering_temperature_load.inp", text, "温度载荷");
    snprintf(text, sizeof(text),
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
             "*SURFACE,NAME=SMAST\n1,S1\n"
             "*TIE,NAME=T1\nSSLAV,SMAST\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, single_format);
    expect_parse_failure("engineering_tie.inp", text, "接触或绑定");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
             "%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             single_format);
    expect_parse_failure("engineering_plane_stress.inp", text,
                         "只支持三维实体单元");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=UNKNOWN\n1000.,0.3\n%s",
             mesh3d, section_step);
    expect_parse_failure("engineering_unknown_option.inp", text, "不支持");
}

/*
 * 检查 *ORIENTATION 矩形方向解析、*SOLID SECTION 方向引用以及各向异性/
 * 正交各向异性弹性温度数据格式的正例和错误边界。
 */
static void test_orientation_and_anisotropic_temperature_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const or_section =
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    /* 默认矩形方向：局部 1 轴为整体 z，局部 2 轴为整体 x，局部 3 轴为整体 y。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, iso_material, or_section);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_basic.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.orientation_count == 1, "应解析一个材料方向");
    CHECK(strcmp(model.orientations[0].name, "OR") == 0 &&
              model.orientations[0].system == 1,
          "材料方向名称和默认矩形坐标系应正确保存");
    {
        static const double expected[9] = {
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0,
            1.0, 0.0, 0.0
        };
        for (i = 0; i < 9; ++i) {
            CHECK(fabs(model.orientations[0].axes[i] - expected[i]) <
                      1.0e-12,
                  "矩形方向方向余弦构造错误");
        }
    }
    CHECK(model.section_count == 1 &&
              model.sections[0].orientation_index == 0,
          "截面应保存方向索引 0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 SYSTEM=RECTANGULAR 和可选旋转行（绕局部 3 轴 90 度）。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=ROT,SYSTEM=RECTANGULAR\n"
             "1.,0.,0.,0.,1.,0.\n3,90.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=ROT\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_rotated.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.orientation_count == 1, "应解析一个带旋转的方向");
    {
        static const double expected[9] = {
            0.0, -1.0, 0.0,
            1.0, 0.0, 0.0,
            0.0, 0.0, 1.0
        };
        for (i = 0; i < 9; ++i) {
            CHECK(fabs(model.orientations[0].axes[i] - expected[i]) <
                      1.0e-12,
                  "绕局部 3 轴 90 度旋转方向余弦错误");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个方向按名称选择，截面保存第二个方向索引。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR2\n0.,0.,1.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR2\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orientation_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 2 &&
              model.sections[0].orientation_index == 1 &&
              fabs(model.orientations[1].axes[0]) < 1.0e-12 &&
              fabs(model.orientations[1].axes[6] - 1.0) < 1.0e-12,
          "多方向定义和截面方向选择错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 方向格式错误边界。 */
    snprintf(text, sizeof(text), "%s%s*ORIENTATION\n0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_missing_name.inp", text, "NAME");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR,BOGUS=1\n0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=or\n1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_missing_data.inp", text, "缺少六个");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_bad_count.inp", text, "六个");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,1e999\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_nonfinite.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_zero_axis.inp", text, "退化");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_parallel_axis.inp", text, "平行");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n4,90.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_bad_rotation_axis.inp", text, "1、2 或 3");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n3,90.\n1,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_extra_line.inp", text, "最多两行");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,1.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_cylindrical.inp", text, "圆柱");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR,SYSTEM=SPHERICAL\n"
             "0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, section_step);
    expect_parse_failure("orientation_unknown_system.inp", text, "不支持");
    snprintf(text, sizeof(text),
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=NONE\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_undefined_ref.inp", text,
                         "不存在的材料方向");
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
             "*STEP\n*STATIC\n*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
             "*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("orientation_inside_step.inp", text, "*STEP");

    /* ORIENTATION 只支持三维实体截面。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n%s"
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             iso_material);
    expect_parse_failure("orientation_plane.inp", text,
                         "ORIENTATION 只支持三维实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n%s"
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             iso_material);
    expect_parse_failure("orientation_truss.inp", text,
                         "ORIENTATION 只支持三维实体单元");

    /* 正交各向异性温度数据：旧格式两行 8+1 常数，第二行附温度列。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHOTROPIC\n"
             "500000.,157200.,400000.,157200.,157200.,300000.,126200.,126200.,\n"
             "126200.,294.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_single.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.materials[0].elastic_matrix_point_count == 1,
            "单温度点正交数据应保存一个温度点");
    CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC,
          "正交温度数据应标记温度相关类型");
    CHECK(fabs(model.materials[0].elastic_matrix_points[0].temperature -
               294.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[0] -
                   500000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[35] -
                   126200.0) < 1.0e-6,
          "正交温度点温度和矩阵应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 一般各向异性温度数据：旧格式三行 8+8+5 常数，最后一行附温度列。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.,294.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_temperature_single.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_matrix_point_count == 1 &&
              fabs(model.materials[0].elastic_matrix_points[0].matrix[21] -
                   390000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix_points[0].temperature -
                   294.0) < 1.0e-12,
          "各向异性温度点和矩阵应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个温度点（每点一行 9 常数+温度）。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,200.\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_multi.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_matrix_point_count == 2 &&
              fabs(model.materials[0].elastic_matrix_points[1].temperature -
                   200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix_points[1].matrix[0] -
                   2000.0) < 1.0e-6,
          "多温度点数据应按温度严格递增保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度数据错误边界。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,200.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,100.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_decreasing.inp", text,
                         "严格递增");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700\n"
             "2000,800,4000,800,800,6000,1000,1200,1400,100.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_mixed.inp", text, "混合");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800,6000,1000,1200,1400\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_mixed2.inp", text, "混合");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100,1.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_extra.inp", text, "只接受 9");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,abc.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "1000,2000,1000,0,0,1000,500,600,700,200.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_non_pd.inp", text, "正定");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "2000,800,4000,800,800\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_incomplete.inp", text,
                         "数据不完整");
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700.\n1.0\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_temperature_extra_line.inp", text,
                         "只接受 9");

    /* 非零初始温度现在可用于温度相关各向异性矩阵求值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "1000,400,2000,400,400,3000,500,600,700,100.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,150.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_temperature_initial.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.nodes[0].initial_temperature - 150.0) < 1.0e-12,
          "各向异性材料应允许非零初始温度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DISTRIBUTION 默认方向/单元集覆盖方向解析、*ORIENTATION 分布名称
 * 引用（含额外旋转）、前向单元集引用的 *SOLID SECTION 以及逐单元方向查询
 * 的正例和错误边界。
 */
static void test_distribution_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const step =
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double axes[9];
    int status;

    /* 默认方向 + 稍后定义的单元集 E2 覆盖方向，截面与方向均前向引用单元集。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "E2,0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=OR\n"
             "DI\n"
             "*SOLID SECTION,ELSET=LATE,MATERIAL=EL,ORIENTATION=OR\n"
             "*ELSET,ELSET=LATE\n1\n"
             "*ELSET,ELSET=E2\n1\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_basic.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.distribution_count == 1, "应解析一个分布方向");
    CHECK(strcmp(model.distributions[0].name, "DI") == 0 &&
              model.distributions[0].has_default == 1,
          "分布名称与默认方向标记应正确保存");
    CHECK(fabs(model.distributions[0].default_raw[0] - 1.0) < 1.0e-14 &&
              fabs(model.distributions[0].default_raw[4] - 1.0) < 1.0e-14,
          "分布默认方向六个数据应正确保存");
    REQUIRE(model.distributions[0].entry_count == 1,
            "应保存一个单元集覆盖方向");
    CHECK(strcmp(model.distributions[0].entries[0].elset, "E2") == 0 &&
              model.distributions[0].entries[0].elset_index >= 0,
          "覆盖方向单元集名称应在输入结束时解析为索引");
    REQUIRE(model.orientation_count == 1, "应解析一个引用分布的方向");
    CHECK(model.orientations[0].distribution_index == 0 &&
              model.sections[0].orientation_index == 0 &&
              model.section_count == 1,
          "方向应保存分布索引且前向引用截面应成功绑定");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 1, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[6] - 1.0) < 1.0e-12 && fabs(axes[1] - 1.0) < 1.0e-12 &&
              fabs(axes[5] - 1.0) < 1.0e-12,
          "单元属于覆盖单元集时应采用覆盖方向正交基");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 999, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[0] - 1.0) < 1.0e-12 && fabs(axes[4] - 1.0) < 1.0e-12 &&
              fabs(axes[8] - 1.0) < 1.0e-12,
          "不在覆盖单元集中的单元应采用默认方向");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 分布名称引用允许追加第二行旋转，逐单元方向在默认方向上应用旋转。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\n"
             "DI\n"
             "3,90.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_rotation.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.orientation_count == 1 &&
              model.orientations[0].rotation_axis == 3 &&
              fabs(model.orientations[0].rotation_angle - 90.0) < 1.0e-12,
          "分布引用方向应保存额外旋转轴和角度");
    status = ccx_model_orientation_axes_for_element(
        &model, 0, 1, axes, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(axes[3] - 1.0) < 1.0e-12 && fabs(axes[0]) < 1.0e-12 &&
              fabs(axes[1] + 1.0) < 1.0e-12,
          "分布引用方向的额外旋转应作用于有效方向");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多分布、多方向：每个方向分别记录对应分布索引。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI1\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*DISTRIBUTION,NAME=DI2\n"
             ",0.,0.,1.,1.,0.,0.\n"
             "*ORIENTATION,NAME=OR1\nDI1\n"
             "*ORIENTATION,NAME=OR2\nDI2\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR2\n"
             "%s",
             mesh3d, ortho_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_multi.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.distribution_count == 2 &&
              model.orientations[0].distribution_index == 0 &&
              model.orientations[1].distribution_index == 1 &&
              model.sections[0].orientation_index == 1,
          "多分布与多方向引用索引应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性材料配合分布方向解析。 */
    snprintf(text, sizeof(text),
             "%s%s"
             "*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
             "%s",
             mesh3d, iso_material, step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("distribution_isotropic.inp", text, &model,
                             &spec, &error);
    CHECK(status == CCX_OK, "各向同性材料应允许分布方向解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *DISTRIBUTION 关键字的正反例。 */
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_name.inp", text, "NAME");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI,BOGUS=1\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_unknown_option.inp", text,
                         "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI,LOCATION=1\n"
             ",1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_location_option.inp", text,
                         "不支持选项");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*DISTRIBUTION,NAME=di\n,1.,0.,0.,0.,1.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate.inp", text, "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*STEP\n*STATIC\n*DISTRIBUTION,NAME=DI\n"
             ",1.,0.,0.,0.,1.,0.\n*END STEP\n",
             mesh3d, iso_material);
    expect_parse_failure("distribution_inside_step.inp", text, "*STEP");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_data.inp", text,
                         "缺少默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n"
             "E1,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_missing_default.inp", text,
                         "缺少默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             ",0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate_default.inp", text,
                         "默认方向行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "EALL,0.,0.,1.,1.,0.,0.\n"
             "EALL,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_duplicate_elset.inp", text,
                         "覆盖重复");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_bad_count.inp", text,
                         "6 个方向数");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,1e999\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_nonfinite.inp", text, "有限数");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_zero_axis.inp", text, "退化");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_parallel_axis.inp", text, "平行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "E9,0.,0.,1.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_unknown_elset.inp", text,
                         "不存在的单元集");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "E1,0.,0.,0.,1.,0.,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_zero_override.inp", text, "退化");

    /* *ORIENTATION 分布引用与格式错误边界。 */
    snprintf(text, sizeof(text),
             "%s%s*ORIENTATION,NAME=OR\nNOPE\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_unknown_distribution.inp", text,
                         "不存在的分布方向");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\n1.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_numeric_single.inp", text, "六个");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI,EXTRA\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_distribution_extra_field.inp", text,
                         "六个");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n3,90.\n2,0.\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("orientation_distribution_extra_line.inp", text,
                         "最多两行");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR,SYSTEM=CYLINDRICAL\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_cylindrical.inp", text, "圆柱");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*ORIENTATION,NAME=or\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_orientation_duplicate.inp", text,
                         "重复定义");
    snprintf(text, sizeof(text),
             "%s%s*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR1\nDI\n"
             "*ORIENTATION,NAME=OR2\nDI\n%s",
             mesh3d, iso_material, step);
    expect_parse_failure("distribution_orientation_multiple_ref.inp", text,
                         "已被其他材料方向引用");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n%s"
             "*DISTRIBUTION,NAME=DI\n,1.,0.,0.,0.,1.,0.\n"
             "*ORIENTATION,NAME=OR\nDI\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n1.\n"
             "%s",
             iso_material, step);
    expect_parse_failure("distribution_orientation_plane.inp", text,
                         "ORIENTATION 只支持三维实体单元");
}

/*
 * 检查 *EL PRINT,COORD 解析以及三维实体积分点整体坐标块写出。
 */
static void test_coord_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n"
        "*STEP\n*STATIC\n"
        "*CLOAD\n5,3,0.25\n6,3,0.25\n7,3,0.25\n8,3,0.25\n"
        "*EL PRINT,ELSET=EALL\nS,COORD\n"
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
    status = parse_text_case("coord_output.inp", input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_coord && spec.el_print_s,
          "*EL PRINT 应登记 COORD 和 S 输出请求");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    length = snprintf(output_base, sizeof(output_base), "%s/coord_output",
                      g_workdir);
    REQUIRE(length >= 0 && (size_t)length < sizeof(output_base),
            "坐标输出路径过长");
    status = ccx_output_write_results(&model, &spec, &result, output_base,
                                      &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", output_base);
    CHECK(file_contains(path,
                        "global coordinates (elem, integ.pnt.,x,y,z) for "
                        "set EALL"),
          ".dat 缺少积分点整体坐标块");
    CHECK(file_contains(path, "2.113249E-01"),
          ".dat 积分点整体坐标数值错误");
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
    test_nodal_thickness_parser();
    test_shell_offset_parser();
    test_beam_offset_parser();
    test_dsload_parser();
    test_centrifugal_parser();
    test_centrifugal_dat_output();
    test_dangling_dof();
    test_singular_system();
    test_output_component_parser();
    test_rotation_output();
    test_temperature_output();
    test_node_file_temperature_output();
    test_rigid_body_rotational_parser();
    test_kinematic_rotational_parser();
    test_mass_parser();
    test_anisotropic_elastic_parser();
    test_engineering_constants_parser();
    test_orientation_and_anisotropic_temperature_parser();
    test_distribution_parser();
    test_coord_output();
    if (g_failures != 0) {
        fprintf(stderr, "模块测试失败：%d/%d 项检查未通过\n", g_failures,
                g_checks);
        return 1;
    }
    printf("模块测试通过：%d 项检查\n", g_checks);
    return 0;
}
