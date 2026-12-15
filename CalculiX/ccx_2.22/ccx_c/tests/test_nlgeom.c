#include "analysis.h"
#include "input.h"
#include "model.h"
#include "output.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_nl_checks = 0;
static int g_nl_failures = 0;
static const char *g_nl_workdir = ".";

#define NL_REQUIRE(condition, message)                                       \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define NL_CHECK(condition, message)                                         \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足或格式错误返回 0。
 */
static int append_format(char *buffer, size_t size, size_t *used,
                         const char *format, ...)
{
    va_list args;
    int written;

    if (*used >= size) {
        return 0;
    }
    va_start(args, format);
    written = vsnprintf(buffer + *used, size - *used, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= size - *used) {
        return 0;
    }
    *used += (size_t)written;
    return 1;
}

/*
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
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
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_nl_case(const char *name, const char *text, CcxModel *model,
                         CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_nl_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个完整几何非线性输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_nl_case(const char *name, const char *text, CcxModel *model,
                       CcxAnalysisSpec *spec, CcxStaticResult *result,
                       CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_nl_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 构造单轴型桁架测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部集中力；static_line：*STATIC 数据行；extra：附加在分析步内的字符串；
 * use_temperature：是否附加温度载荷。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_truss_case(char *buffer, size_t size, int nlgeom, double load,
                            const char *static_line, const char *extra,
                            int use_temperature)
{
    size_t used = 0;
    if (!append_format(buffer, size, &used,
                       "*NODE\n1,0,0,0\n2,1,0,0\n"
                       "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n"
                       "*NSET,NSET=NALL\n1,2\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n"
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                       "*BOUNDARY\n1,1,3\n2,2,3\n"
                       "*STEP%s\n*STATIC\n%s\n*CLOAD\n2,1,%.17g\n%s"
                       "",
                       nlgeom ? ",NLGEOM" : "", static_line, load,
                       extra != NULL ? extra : "")) {
        return 0;
    }
    if (use_temperature) {
        if (!append_format(buffer, size, &used,
                           "*TEMPERATURE\n2,10.\n")) {
            return 0;
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=NALL\nU\n*END STEP\n");
}

/*
 * 构造八单元 B31 悬臂梁测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部竖向集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_beam_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (i = 0; i < 9; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           2.0 * (double)i / 8.0)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=B31,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < 8; ++i) {
        if (!append_format(buffer, size, &used, "%d,%d,%d\n", i + 1, i + 1,
                           i + 2)) {
            return 0;
        }
    }
    return append_format(
        buffer, size, &used,
        "*NSET,NSET=NALL\n1,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.05,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n"
        "*CLOAD\n9,2,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
        nlgeom ? ",NLGEOM" : "", load);
}

/*
 * 构造四单元 B32 悬臂梁测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端部竖向集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_b32_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (i = 0; i < 9; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           0.25 * (double)i)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=B32,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < 4; ++i) {
        if (!append_format(buffer, size, &used, "%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 2, 2 * i + 3)) {
            return 0;
        }
    }
    return append_format(
        buffer, size, &used,
        "*NSET,NSET=NALL\n1,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.05,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n"
        "*CLOAD\n9,2,%.17g\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
        nlgeom ? ",NLGEOM" : "", load);
}

/*
 * 构造四单元 C3D8 悬臂实体测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端面竖向总集中力；element_type：实体单元类型名。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_solid_case(char *buffer, size_t size, int nlgeom, double load,
                            const char *element_type)
{
    size_t used = 0;
    int ix;
    int iy;
    int iz;
    int ids[5][2][2];
    int id = 0;
    int e;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (ix = 0; ix <= 4; ++ix) {
        for (iy = 0; iy < 2; ++iy) {
            for (iz = 0; iz < 2; ++iz) {
                ++id;
                ids[ix][iy][iz] = id;
                if (!append_format(buffer, size, &used, "%d,%d,%d,%d\n", id,
                                   ix, iy, iz)) {
                    return 0;
                }
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n", element_type)) {
        return 0;
    }
    for (e = 0; e < 4; ++e) {
        if (!append_format(
                buffer, size, &used, "%d,%d,%d,%d,%d,%d,%d,%d,%d\n", e + 1,
                ids[e][0][0], ids[e][1][0], ids[e][1][1], ids[e][0][1],
                ids[e + 1][0][0], ids[e + 1][1][0], ids[e + 1][1][1],
                ids[e + 1][0][1])) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*NSET,NSET=LEFT\n%d,%d,%d,%d\n"
                       "*NSET,NSET=RIGHT\n%d,%d,%d,%d\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "*BOUNDARY\nLEFT,1,3\n"
                       "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n*CLOAD\n",
                       ids[0][0][0], ids[0][0][1], ids[0][1][0], ids[0][1][1],
                       ids[4][0][0], ids[4][0][1], ids[4][1][0], ids[4][1][1],
                       nlgeom ? ",NLGEOM" : "")) {
        return 0;
    }
    for (iy = 0; iy < 2; ++iy) {
        for (iz = 0; iz < 2; ++iz) {
            if (!append_format(buffer, size, &used, "%d,2,%.17g\n",
                               ids[4][iy][iz], -load / 4.0)) {
                return 0;
            }
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=LEFT\nU,RF\n*END STEP\n");
}

/*
 * 构造八单元 S4 悬臂壳测试输入。
 * buffer：输出文本；size：缓冲区大小；nlgeom：是否启用几何非线性；
 * load：端边法向总集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_shell_case(char *buffer, size_t size, int nlgeom, double load)
{
    size_t used = 0;
    int ix;
    int iy;
    int ids[5][3];
    int id = 0;
    int e = 0;
    int i;

    if (!append_format(buffer, size, &used, "*NODE\n")) {
        return 0;
    }
    for (ix = 0; ix <= 4; ++ix) {
        for (iy = 0; iy <= 2; ++iy) {
            ++id;
            ids[ix][iy] = id;
            if (!append_format(buffer, size, &used, "%d,%d,%d,0\n", id, ix,
                               iy)) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (ix = 0; ix < 4; ++ix) {
        for (iy = 0; iy < 2; ++iy) {
            ++e;
            if (!append_format(buffer, size, &used, "%d,%d,%d,%d,%d\n", e,
                               ids[ix][iy], ids[ix + 1][iy],
                               ids[ix + 1][iy + 1], ids[ix][iy + 1])) {
                return 0;
            }
        }
    }
    if (!append_format(buffer, size, &used,
                       "*NSET,NSET=LEFT\n%d,%d,%d\n"
                       "*NSET,NSET=RIGHT\n%d,%d,%d\n"
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                       "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
                       "*BOUNDARY\nLEFT,1,6\n"
                       "*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n*CLOAD\n",
                       ids[0][0], ids[0][1], ids[0][2], ids[4][0], ids[4][1],
                       ids[4][2], nlgeom ? ",NLGEOM" : "")) {
        return 0;
    }
    for (i = 0; i <= 2; ++i) {
        if (!append_format(buffer, size, &used, "%d,3,%.17g\n", ids[4][i],
                           load / 3.0)) {
            return 0;
        }
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=LEFT\nRF\n*END STEP\n");
}

/*
 * 测试 *STEP,NLGEOM 和 *STATIC 数据行的解析与错误检查。
 */
static void test_nlgeom_parser(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5,
                                "0.2,1.,1e-6,0.5", "", 0),
               "构造解析测试桁架输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser.inp", text, &model, &spec, &error);
    NL_CHECK(status == CCX_OK, "*STEP,NLGEOM 应能正常解析");
    NL_CHECK(spec.nlgeom == 1, "解析后应标记几何非线性");
    NL_CHECK(fabs(spec.static_initial_increment - 0.2) < 1.0e-12,
             "*STATIC 初始增量应被保存");
    NL_CHECK(fabs(spec.static_time_period - 1.0) < 1.0e-12,
             "*STATIC 分析步总时间应为 1");
    NL_CHECK(fabs(spec.static_min_increment - 1.0e-6) < 1.0e-18,
             "*STATIC 最小增量应被保存");
    NL_CHECK(fabs(spec.static_max_increment - 0.5) < 1.0e-12,
             "*STATIC 最大增量应被保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 0),
               "构造默认增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_default.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status == CCX_OK, "省略 *STATIC 数据行应使用默认增量");
    NL_CHECK(fabs(spec.static_initial_increment - 1.0) < 1.0e-12 &&
                 fabs(spec.static_max_increment - 1.0) < 1.0e-12,
             "默认初始和最大增量应为 1");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "2.0",
                                "", 0),
               "构造非法初始增量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_bad_increment.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "增量") != NULL,
             "初始增量超过最大增量应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n"
             "*NSET,NSET=NALL\n1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.5\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_nl_case("nl_parser_two_steps.inp", text, &model, &spec,
                           &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "第二") != NULL,
             "几何非线性后继续第二分析步应报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 测试桁架大变形精确解、小载荷线性一致性及结果文件输出。
 */
static void test_truss_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double root = 1.324717957244746;
    double linear_u;
    double nonlinear_u;
    char base[1024];
    char path[1200];
    int status;

    NL_REQUIRE(build_truss_case(
                   text, sizeof(text), 1, 0.5, "0.2,1.,1e-6,0.2",
                   "*NODE FILE\nU\n", 0),
               "构造桁架大变形输入失败");
    status = run_nl_case("nl_truss_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "桁架大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - (root - 1.0)) < 1.0e-7,
             "桁架大变形端部位移应等于精确解");
    NL_CHECK(fabs(result.element_axial_force[0] - 0.5) < 1.0e-7,
             "桁架大变形轴力应等于外载荷");
    NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0,
             "应返回几何非线性和满载荷状态");
    NL_CHECK(result.increment_count >= 5 && result.iteration_count > 0,
             "最大增量 0.2 时应完成多个载荷增量");
    NL_CHECK(result.max_free_residual < 1.0e-6,
             "桁架大变形最终残差应很小");
    snprintf(base, sizeof(base), "%s/nl_truss_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_CHECK(status == CCX_OK, "几何非线性桁架结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements"), "DAT 应包含位移表");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, "DISP"), "FRD 应包含位移结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 0, 1.0e-6, "",
                                "", 0),
               "构造桁架线性小载荷输入失败");
    status = run_nl_case("nl_truss_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架线性小载荷应求解成功");
    linear_u = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 1.0e-6, "",
                                "", 0),
               "构造桁架非线性小载荷输入失败");
    status = run_nl_case("nl_truss_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "桁架非线性小载荷应求解成功");
    nonlinear_u = result.displacements[3];
    NL_CHECK(fabs(nonlinear_u - linear_u) <=
                 1.0e-5 * fmax(1.0e-12, fabs(linear_u)),
             "桁架小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31 梁小载荷线性一致性和大转动平衡。
 */
static void test_beam_nlgeom(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    int status;

    NL_REQUIRE(build_beam_case(text, sizeof(text), 0, 1.0e-4),
               "构造梁线性小载荷输入失败");
    status = run_nl_case("nl_beam_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 1.0e-4),
               "构造梁非线性小载荷输入失败");
    status = run_nl_case("nl_beam_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "梁非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "梁小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_beam_case(text, sizeof(text), 1, 50.0),
               "构造梁大变形输入失败");
    status = run_nl_case("nl_beam_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "梁大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "梁大变形应完成满载荷求解");
    NL_CHECK(result.displacements[8 * 3 + 0] < -1.0 &&
                 result.displacements[8 * 3 + 1] > 1.0,
             "梁大变形端部应产生明显水平收缩和竖向位移");
    NL_CHECK(fabs(result.reactions[0 * 3 + 1] + 50.0) < 1.0e-3,
             "梁根部竖向反力应平衡端部载荷");
    NL_CHECK(fabs(result.reaction_moments[0 * 3 + 2] +
                  50.0 * (2.0 + result.displacements[8 * 3 + 0])) < 1.0e-3,
             "梁根部弯矩应满足大变形整体力矩平衡");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "梁大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 0, 1.0e-4),
               "构造 B32 线性小载荷输入失败");
    status = run_nl_case("nl_b32_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 线性小载荷应求解成功");
    linear_tip = result.displacements[8 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_b32_case(text, sizeof(text), 1, 1.0e-4),
               "构造 B32 非线性小载荷输入失败");
    status = run_nl_case("nl_b32_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "B32 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[8 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "B32 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 C3D8 实体小载荷线性一致性和大变形收敛平衡。
 */
static void test_solid_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8"),
               "构造实体线性小载荷输入失败");
    status = run_nl_case("nl_solid_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8"),
               "构造实体非线性小载荷输入失败");
    status = run_nl_case("nl_solid_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "实体小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8"),
               "构造实体大变形输入失败");
    status = run_nl_case("nl_solid_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "实体大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "实体大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "实体大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "实体固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "实体大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4, "C3D8R"),
               "构造 C3D8R 线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4, "C3D8R"),
               "构造 C3D8R 非线性小载荷输入失败");
    status = run_nl_case("nl_solid_r_nonlinear_small.inp", text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[19 * 3 + 1];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "C3D8R 小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0, "C3D8R"),
               "构造 C3D8R 大变形输入失败");
    status = run_nl_case("nl_solid_r_large.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "C3D8R 大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "C3D8R 大变形应完成满载荷求解");
    NL_CHECK(result.displacements[19 * 3 + 1] < -1.0,
             "C3D8R 大变形端部竖向位移应明显大于线性范围");
    reaction_sum = 0.0;
    for (node = 0; node < 20; ++node) {
        if (node == 0 || node == 1 || node == 2 || node == 3) {
            reaction_sum += result.reactions[node * 3 + 1];
        }
    }
    NL_CHECK(fabs(reaction_sum - 20.0) < 1.0e-3,
             "C3D8R 固定端竖向反力总和应平衡 20 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "C3D8R 大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S4 壳小载荷线性一致性和大变形收敛平衡。
 */
static void test_shell_nlgeom(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_tip;
    double nonlinear_tip;
    double reaction_sum;
    int node;
    int status;

    NL_REQUIRE(build_shell_case(text, sizeof(text), 0, 1.0e-6),
               "构造壳线性小载荷输入失败");
    status = run_nl_case("nl_shell_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳线性小载荷应求解成功");
    linear_tip = result.displacements[14 * 3 + 2];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 1.0e-6),
               "构造壳非线性小载荷输入失败");
    status = run_nl_case("nl_shell_nonlinear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "壳非线性小载荷应求解成功");
    nonlinear_tip = result.displacements[14 * 3 + 2];
    NL_CHECK(fabs(nonlinear_tip - linear_tip) <=
                 1.0e-4 * fmax(1.0e-12, fabs(linear_tip)),
             "壳小载荷非线性位移应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_shell_case(text, sizeof(text), 1, 0.1),
               "构造壳大变形输入失败");
    status = run_nl_case("nl_shell_large.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "壳大变形算例应求解成功");
    NL_CHECK(result.final_load_factor == 1.0 && result.is_nonlinear == 1,
             "壳大变形应完成满载荷求解");
    NL_CHECK(result.displacements[14 * 3 + 2] > 2.0,
             "壳大变形端部法向位移应明显增大");
    reaction_sum = 0.0;
    for (node = 0; node < 3; ++node) {
        reaction_sum += result.reactions[node * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum + 0.1) < 1.0e-4,
             "壳固定边竖向反力总和应平衡 0.1 的外载荷");
    NL_CHECK(result.max_free_residual < 1.0e-4,
             "壳大变形最终残差应很小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零壳截面偏移与几何非线性、材料非线性增量静力路径的组合拒绝。
 */
static void test_shell_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,0.01\n4,3,0.01\n"
        "*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,0.001\n4,1,0.001\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_offset_nlgeom.inp", nlgeom_input, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与壳偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非零梁截面偏移与几何非线性和材料非线性增量静力路径的组合拒绝。
 */
static void test_beam_offset_nonlinear_rejection(void)
{
    static const char *const nlgeom_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET1=0.2\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
    static const char *const plastic_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET2=-0.3\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,0.5\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_offset_nlgeom.inp", nlgeom_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "几何非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_offset_plastic.inp", plastic_input, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "OFFSET") != NULL,
             "材料非线性与梁偏移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 SPRINGA 有限长度大变形和 SPRING1 在 NLGEOM 下的固定方向刚度。
 */
static void test_spring_nlgeom(void)
{
    const char *springa =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,10.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    const char *spring1 =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*NSET,NSET=NALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_springa_large.inp", springa, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "SPRINGA 大变形算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 1.0) < 1.0e-8,
             "SPRINGA 在 F/k=1 时应产生单位伸长");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_spring1.inp", spring1, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, "SPRING1 几何非线性算例应求解成功");
    NL_CHECK(fabs(result.displacements[3] - 0.1) < 1.0e-10,
             "SPRING1 固定方向位移应为 F/k=0.1");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性模式下应明确拒绝的模型与载荷组合。
 */
static void test_nlgeom_errors(void)
{
    const char *plane =
        "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    const char *axisymmetric_quad =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    const char *axisymmetric_quad8 =
        "*NODE\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=E\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_error_plane.inp", plane, &model, &spec, &result,
                         &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "二维实体") != NULL,
             "几何非线性暂不支持二维实体时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_error_cax4r.inp", axisymmetric_quad, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "二维实体") != NULL,
             "CAX4R 几何非线性应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_error_cax8r.inp", axisymmetric_quad8, &model,
                         &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "二维实体") != NULL,
             "CAX8R 几何非线性应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 1),
               "构造缺少膨胀系数的非线性温度输入失败");
    status = run_nl_case("nl_error_temperature.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "EXPANSION") != NULL,
             "非实体非线性温度载荷缺少 *EXPANSION 时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试几何非线性静力中的非零指定位移和 *BOUNDARY,AMPLITUDE。
 */
static void test_nlgeom_prescribed(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n3,1,1,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*END STEP\n";
    const char *amplitudes =
        "*AMPLITUDE,NAME=BA\n0.,0.,1.,0.5\n";
    char with_amplitude[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int written;

    status = run_nl_case("nl_presc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.05) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.1) < 1.0e-10,
             "非零指定位移应满足对称链式桁架位移解");
    NL_CHECK(fabs(result.reactions[0] + 53.8125) < 1.0e-6 &&
                 fabs(result.reactions[6] - 53.8125) < 1.0e-6,
             "非零指定位移应产生正确的端部反力");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非零指定位移下自由方程应平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(with_amplitude, sizeof(with_amplitude), "%s%s",
                       amplitudes, input);
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(with_amplitude),
               "构造振幅边界输入失败");
    {
        char *boundary = strstr(with_amplitude, "*BOUNDARY");
        if (boundary != NULL) {
            memmove(boundary + strlen("*BOUNDARY") + strlen(",AMPLITUDE=BA"),
                    boundary + strlen("*BOUNDARY"),
                    strlen(boundary + strlen("*BOUNDARY")) + 1);
            memcpy(boundary, "*BOUNDARY,AMPLITUDE=BA",
                   strlen("*BOUNDARY,AMPLITUDE=BA"));
        }
    }
    status = run_nl_case("nl_presc_amp.inp", with_amplitude, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.025) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.05) < 1.0e-10,
             "边界振幅应缩放非零指定位移");
    NL_CHECK(fabs(result.reactions[6] - 25.9453125) < 1.0e-6,
             "边界振幅缩放后反力应与末态位移一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造均匀受热的单 C3D8 立方体输入，static_line 为 *STATIC 行，
 * 其中 direct 为 1 时使用 *STATIC,DIRECT。
 * buffer：输出文本；size：缓冲区大小；direct：是否启用 DIRECT；
 * static_line：*STATIC 数据行。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_thermal_cube(char *buffer, size_t size, int direct,
                              const char *static_line)
{
    return snprintf(
               buffer, size,
               "*NODE,NSET=NALL\n"
               "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
               "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
               "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
               "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
               "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
               "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
               "*STEP,NLGEOM\n*STATIC%s\n%s\n"
               "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
               "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
               "*TEMPERATURE\nNALL,100.\n"
               "*NODE PRINT,NSET=NALL\nU\nRF\n*END STEP\n",
               direct ? ",DIRECT" : "", static_line) < (int)size;
}

/*
 * 测试几何非线性静力温度载荷的自由热膨胀精确解和增量历史输出。
 */
static void test_nlgeom_temperature_and_direct(void)
{
    char text[4096];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double alpha_temperature = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * alpha_temperature) - 1.0;
    int status;
    int i;

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 0, ""),
               "构造非线性热膨胀输入失败");
    status = run_nl_case("nl_thermal_free.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result.displacements[14] - expected) < 1.0e-10,
             "均匀热膨胀位移应等于 Green-Lagrange 热应变精确解");
    for (i = 0; i < 8; ++i) {
        NL_CHECK(fabs(result.reactions[i * 3]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 1]) < 1.0e-6 &&
                     fabs(result.reactions[i * 3 + 2]) < 1.0e-6,
                 "自由热膨胀反力应接近零");
    }
    for (i = 0; i < 8 * 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i]) < 1.0e-5,
                 "自由热膨胀应力应接近零");
    }
    NL_CHECK(result.history_count >= 1,
             "非线性静力应记录收敛增量历史");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造 DIRECT 热膨胀输入失败");
    status = run_nl_case("nl_thermal_direct.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(spec.static_direct == 1, "应解析 *STATIC,DIRECT 选项");
    NL_CHECK(result.history_count == 4, "固定增量应恰好完成四个增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "固定增量历史序号、时间和残差应正确");
    }
    snprintf(base, sizeof(base), "%s/nl_thermal_direct_out", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, "固定增量结果文件应能写出");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "2.500000E-01") &&
                 file_contains(path, "5.000000E-01") &&
                 file_contains(path, "7.500000E-01"),
             "STA 应逐增量记录时间");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "ITER") &&
                 file_contains(path, "RESID"),
             "CVG 应包含收敛摘要表头");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带 INC 限制的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=2\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_limit.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
             "非线性静力应遵守 *STEP,INC 增量上限");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_thermal_cube(text, sizeof(text), 1,
                                  "0.25,1.,1e-6,1.0"),
               "构造带充足 INC 上限的 DIRECT 输入失败");
    {
        const char *old_step = "*STEP,NLGEOM\n";
        char *step = strstr(text, old_step);
        const char *new_step = "*STEP,NLGEOM,INC=4\n";
        NL_REQUIRE(step != NULL, "应能找到 NLGEOM 步行");
        memmove(step + strlen(new_step), step + strlen(old_step),
                strlen(step + strlen(old_step)) + 1);
        memcpy(step, new_step, strlen(new_step));
    }
    status = run_nl_case("nl_direct_inc_ok.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status == CCX_OK && result.history_count == 4,
             "增量上限等于实际增量数时应成功完成");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造非线性静力单轴拉伸立方体输入文本。
 * buffer：输出缓冲区；size：缓冲区大小；material_block：材料定义文本；
 * element_type：单元类型名。返回值：成功返回 1，空间不足返回 0。
 */
static int build_nl_tension_cube(char *buffer, size_t size,
                                 const char *material_block,
                                 const char *element_type)
{
    return snprintf(
               buffer, size,
               "*NODE,NSET=NALL\n"
               "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
               "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
               "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
               "*NSET,NSET=X0\n1,4,5,8\n"
               "%s"
               "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
               "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
               "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
               "*STEP,NLGEOM\n*STATIC\n"
               "*CLOAD\n2,1,2.5\n3,1,2.5\n6,1,2.5\n7,1,2.5\n"
               "*END STEP\n",
               element_type, material_block) < (int)size;
}

/*
 * 检查非线性静力温度相关热膨胀、初始温度处的弹性模量和减缩单元沙漏温度。
 */
static void test_nlgeom_temperature_dependent(void)
{
    static const char *const free_thermal_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const variable_material =
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n";
    static const char *const constant_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n500.,0.3\n";
    char text[4096];
    CcxModel model_variable;
    CcxModel model_constant;
    CcxAnalysisSpec spec_variable;
    CcxAnalysisSpec spec_constant;
    CcxStaticResult result_variable;
    CcxStaticResult result_constant;
    CcxError error;
    double thermal_strain = 2.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal_strain) - 1.0;
    double max_difference;
    int i;
    int status;

    status = run_nl_case("nl_temp_free_thermal.inp", free_thermal_input,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result_variable.displacements[3] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[6] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[7] - expected) < 1.0e-10 &&
                 fabs(result_variable.displacements[14] - expected) <
                     1.0e-10,
             "非线性温度相关自由热膨胀位移错误");
    for (i = 0; i < 48; ++i) {
        NL_CHECK(fabs(result_variable.element_stress[i]) < 1.0e-5,
                 "非线性温度相关自由热膨胀应力应接近零");
    }
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8"),
               "构造温度相关非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8"),
               "构造常值非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "非线性初始温度处弹性模量应取 E(100)=500");
    max_difference = 0.0;
    for (i = 0; i < 8 * 6; ++i) {
        double difference = fabs(result_variable.element_stress[i] -
                                 result_constant.element_stress[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-8,
             "非线性初始温度处积分点应力应与常值 E(100) 一致");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);

    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), variable_material,
                                     "C3D8R"),
               "构造温度相关减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_variable_tension_r.inp", text,
                         &model_variable, &spec_variable,
                         &result_variable, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(build_nl_tension_cube(text, sizeof(text), constant_material,
                                     "C3D8R"),
               "构造常值减缩非线性拉伸输入失败");
    status = run_nl_case("nl_temp_constant_tension_r.inp", text,
                         &model_constant, &spec_constant,
                         &result_constant, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 8 * 3; ++i) {
        double difference = fabs(result_variable.displacements[i] -
                                 result_constant.displacements[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference < 1.0e-10,
             "C3D8R 初始温度处刚度与沙漏项应取 E(100)=500");
    ccx_static_result_free(&result_variable);
    ccx_analysis_spec_free(&spec_variable);
    ccx_model_free(&model_variable);
    ccx_static_result_free(&result_constant);
    ccx_analysis_spec_free(&spec_constant);
    ccx_model_free(&model_constant);
}

/*
 * 测试几何非线性静力中的齐次多点约束消元。
 */
static void test_nlgeom_mpc(void)
{
    const char *input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stretch;
    int status;

    status = run_nl_case("nl_mpc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 1,
             "多点约束消元后应只剩一个自由方程");
    NL_CHECK(fabs(result.displacements[3] - result.displacements[6]) <
                 1.0e-12,
             "多点约束应保持依赖自由度位移相等");
    stretch = 1.0 + result.displacements[3];
    NL_CHECK(fabs(500.0 * (stretch * stretch * stretch - stretch) - 1.0) <
                 1.0e-8,
             "非线性桁架与多点约束组合应满足精确平衡方程");
    NL_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "非线性多点约束反力应平衡外载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力中的离心死载荷：小载荷与线性静力一致、振幅缩放和收敛残差。
 */
static void test_nlgeom_centrifugal(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD,AMPLITUDE=A1\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const half_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DLOAD\n"
        "EALL,CENTRIF,0.00005,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    int status;

    status = run_nl_case("centrif_linear_truss.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_nonlinear_truss.inp", nonlinear_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷非线性离心桁架位移应与线性静力一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2,
             "非线性离心静力应执行增量求解");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "非线性离心静力自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_amplitude_truss.inp", amplitude_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] -
                  0.5 * linear_displacement) < 1.0e-10,
             "振幅末值 0.5 的非线性离心载荷应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("centrif_half_truss.inp", half_input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - 0.5 * linear_displacement) <
                 1.0e-10,
             "半幅值非线性离心载荷结果应等于振幅缩放结果");
    NL_CHECK(fabs(linear_displacement -
                  2.0 * 1.0e-4 * 8.0 / (3.0 * 1000.0)) < 1.0e-12,
             "旋转桁架端部小载荷位移解析值错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力中的 *DSLOAD 表面压力：小载荷一致性、死载荷缩放和振幅。
 */
static void test_nlgeom_dsload_pressure(void)
{
    static const char *const linear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const nonlinear_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD\nTOP,P,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const amplitude_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,0.5\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,1.0\n*DSLOAD,AMPLITUDE=A1\n"
        "TOP,P,0.01\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement;
    double reaction_sum;
    int i;
    int status;

    status = run_nl_case("dsload_linear_cube.inp", linear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_displacement = result.displacements[4 * 3 + 2];
    NL_CHECK(fabs(linear_displacement + 0.00001) < 1.0e-12,
             "线性静力 DSLOAD 压力顶面位移应为 -0.00001");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_nonlinear_cube.inp", nonlinear_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  linear_displacement) <=
                 1.0e-4 * fabs(linear_displacement),
             "小载荷 DSLOAD 压力非线性位移应与线性一致");
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-8,
             "DSLOAD 压力非线性静力应正常增量收敛");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    NL_CHECK(fabs(reaction_sum - 0.01) < 1.0e-9,
             "非线性 DSLOAD 压力总反力应平衡表面载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("dsload_amplitude_cube.inp", amplitude_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[4 * 3 + 2] -
                  0.5 * linear_displacement) <=
                 1.0e-4 * fabs(0.5 * linear_displacement),
             "DSLOAD 压力振幅末值 0.5 应按比例缩放");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查非线性静力步中初始温度和 *TEMPERATURE 覆盖的节点温度 DAT 输出。
 */
static void test_nlgeom_temperature_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=TOP\n5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-4\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nX0,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*TEMPERATURE\nTOP,100.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=TOP\nNT\n"
        "*NODE FILE\nNT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_temp_nt.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1,
             "温度节点输出算例应来自非线性静力分析");
    snprintf(base, sizeof(base), "%s/nl_temp_nt", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "temperatures for set TOP and time"),
             "非线性 DAT 应包含节点温度块标题");
    NL_CHECK(file_contains(path, "         5  1.000000E+02") &&
                 file_contains(path, "         6  1.000000E+02") &&
                 file_contains(path, "         7  1.000000E+02") &&
                 file_contains(path, "         8  1.000000E+02"),
             "非线性节点温度应输出集合覆盖后的 100");
    NL_CHECK(!file_contains(path, "         1  2.000000E+01"),
             "NSET 过滤外的节点 1 不应写入温度块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -5  NDTEMP      1    1    0    0"),
             "非线性 FRD 应包含官方命名 NDTEMP 温度块头");
    NL_CHECK(file_contains(path, " -1         5 1.00000E+02") &&
                 file_contains(path, " -1         8 1.00000E+02"),
             "非线性 NDTEMP 应输出目标温度 100");
    NL_CHECK(file_contains(path, " -1         1 2.00000E+01"),
             "非线性 NDTEMP 未覆盖节点应输出初始温度 20");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查几何非线性静力步中节点转角 DAT/FRD 输出。
 */
static void test_nlgeom_rotation_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n"
        "*CLOAD\n2,1,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_beam_rot.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 &&
                 fabs(result.rotations[1 * 3 + 1]) > 1.0e-6,
             "非线性梁结果应保存非零节点转角");
    snprintf(base, sizeof(base), "%s/nl_beam_rot", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "rotations (rotx,roty,rotz) for set NALL"),
             "非线性 DAT 应包含节点转角块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  ROT         4    1"),
             "非线性 FRD 应包含节点转角块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 给出壳单元温度测试所用平面网格的节点坐标。
 * type：壳类型名称；coords：输出最多 8 个节点的 x、y 坐标。
 * 返回值：成功返回节点数量，未知类型返回 0。
 */
static int shell_temperature_coordinates(const char *type, double coords[8][2])
{
    int i;
    if (strcmp(type, "S3") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 0.0; coords[2][1] = 1.0;
        return 3;
    }
    if (strcmp(type, "S4") == 0 || strcmp(type, "S4R") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 1.0; coords[2][1] = 1.0;
        coords[3][0] = 0.0; coords[3][1] = 1.0;
        return 4;
    }
    if (strcmp(type, "S6") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 0.0; coords[2][1] = 1.0;
        coords[3][0] = 0.5; coords[3][1] = 0.0;
        coords[4][0] = 0.5; coords[4][1] = 0.5;
        coords[5][0] = 0.0; coords[5][1] = 0.5;
        return 6;
    }
    if (strcmp(type, "S8") == 0 || strcmp(type, "S8R") == 0) {
        coords[0][0] = 0.0; coords[0][1] = 0.0;
        coords[1][0] = 1.0; coords[1][1] = 0.0;
        coords[2][0] = 1.0; coords[2][1] = 1.0;
        coords[3][0] = 0.0; coords[3][1] = 1.0;
        coords[4][0] = 0.5; coords[4][1] = 0.0;
        coords[5][0] = 1.0; coords[5][1] = 0.5;
        coords[6][0] = 0.5; coords[6][1] = 1.0;
        coords[7][0] = 0.0; coords[7][1] = 0.5;
        return 8;
    }
    for (i = 0; i < 8; ++i) {
        coords[i][0] = 0.0;
        coords[i][1] = 0.0;
    }
    return 0;
}

/*
 * 构造梁单元几何非线性温度测试输入。
 * buffer、size：输出缓冲区和容量；type：B31/B32/B31R/B32R；
 * constrained：1 表示固定两端轴向位移，0 表示仅固定起点允许自由膨胀；
 * temperature_dependent：1 使用温度相关 *ELASTIC 与 *EXPANSION 数据。
 * 返回值：成功返回 1，缓冲区不足或未知类型返回 0。
 */
static int build_beam_temperature_input(char *buffer, size_t size,
                                        const char *type, int constrained,
                                        int temperature_dependent)
{
    size_t used = 0;
    int is_b32 = (strcmp(type, "B32") == 0 || strcmp(type, "B32R") == 0);
    int node_count = is_b32 ? 3 : 2;
    int i;
    int end_node = node_count;

    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,0,0\n", i + 1,
                           (double)i / (double)(node_count - 1))) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "\n%s",
                       temperature_dependent
                           ? "*MATERIAL,NAME=EL\n*ELASTIC\n"
                             "1000.,0.3,0.\n200.,0.3,100.\n"
                             "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
                           : "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
                       "0.1,0.05\n0.,1.,0.\n"
                       "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                       "*BOUNDARY\n1,1,6\n")) {
        return 0;
    }
    if (constrained &&
        !append_format(buffer, size, &used, "%d,1,1\n", end_node)) {
        return 0;
    }
    return append_format(buffer, size, &used,
                         "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                         "*NODE PRINT,NSET=NALL\nU\nRF\n"
                         "*EL PRINT,ELSET=EALL\nS\n*END STEP\n");
}

/*
 * 构造壳单元几何非线性温度测试输入。
 * buffer、size：输出缓冲区和容量；type：S3/S4/S4R/S6/S8/S8R；
 * constrained：1 表示固定全部节点平动，0 表示允许自由面内膨胀的约束；
 * temperature_dependent：1 使用温度相关 *ELASTIC 与 *EXPANSION 数据。
 * 返回值：成功返回 1，缓冲区不足或未知类型返回 0。
 */
static int build_shell_temperature_input(char *buffer, size_t size,
                                         const char *type, int constrained,
                                         int temperature_dependent)
{
    double coords[8][2];
    size_t used = 0;
    int node_count = shell_temperature_coordinates(type, coords);
    int i;
    const char *boundary;
    int free_triangle = (strcmp(type, "S3") == 0 ||
                         strcmp(type, "S6") == 0) ? 1 : 0;

    if (node_count <= 0) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, "%d,%.17g,%.17g,0\n",
                           i + 1, coords[i][0], coords[i][1])) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used,
                       "*ELEMENT,TYPE=%s,ELSET=EALL\n1", type)) {
        return 0;
    }
    for (i = 0; i < node_count; ++i) {
        if (!append_format(buffer, size, &used, ",%d", i + 1)) {
            return 0;
        }
    }
    if (!append_format(buffer, size, &used, "\n%s",
                       temperature_dependent
                           ? "*MATERIAL,NAME=EL\n*ELASTIC\n"
                             "1000.,0.3,0.\n200.,0.3,100.\n"
                             "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
                           : "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    boundary = constrained
                   ? "NALL,1,3\n"
                   : (free_triangle
                          ? "1,1,2\n2,2,2\n3,1,1\nNALL,3,6\n"
                          : "1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n");
    return append_format(buffer, size, &used,
                         "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                         "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                         "*BOUNDARY\n%s"
                         "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                         "*NODE PRINT,NSET=NALL\nU\nRF\n"
                         "*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
                         boundary);
}

/*
 * 测试桁架非线性静力温度载荷：自由膨胀、零温差、约束热应力和温度相关材料。
 */
static void test_nlgeom_nonsolid_temperature_truss(void)
{
    static const char *const free_constant =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const zero_delta =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,50.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,50.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const constrained_chain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_free =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n2,200.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const temp_dependent_constrained =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n3,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double expected = sqrt(1.0 + 2.0 * thermal) - 1.0;
    double expected_dep;
    double thermal_dep = 2.0e-5 * 100.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_free.inp", free_constant, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-10,
             "桁架自由热膨胀位移应等于 Green-Lagrange 精确解");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "桁架自由热膨胀应力和自由方程残差应接近零");
    for (i = 0; i < 2 * 3; ++i) {
        NL_CHECK(fabs(result.reactions[i]) < 1.0e-8,
                 "桁架自由热膨胀反力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_zero.inp", zero_delta, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12 &&
                 fabs(result.element_stress[0]) < 1.0e-9 &&
                 result.max_free_residual < 1.0e-8,
             "桁架零温差应保持零位移、零应力和自由方程平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_constrained.inp", constrained_chain,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3]) < 1.0e-12,
             "两端约束桁架中间节点位移应为零");
    NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 1000.0 * thermal) <
                     1.0e-6,
             "两端约束桁架轴向热应力应等于 -E*alpha*ΔT");
    NL_CHECK(fabs(result.reactions[0] - 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[6] + 1000.0 * thermal) < 1.0e-6 &&
                 fabs(result.reactions[3]) < 1.0e-8,
             "两端约束桁架端部反力和平衡应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expected_dep = sqrt(1.0 + 2.0 * thermal_dep) - 1.0;
    status = run_nl_case("nl_truss_temp_dep_free.inp", temp_dependent_free,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - expected_dep) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "桁架温度相关平均温度自由热膨胀应按 secant 热应变解析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_truss_temp_dep_constrained.inp",
                         temp_dependent_constrained, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) < 1.0e-6 &&
                 fabs(result.element_stress[6] + 200.0 * thermal_dep) <
                     1.0e-6,
             "桁架温度相关约束热应力应使用 E(100) 与 secant 膨胀系数");
    NL_CHECK(fabs(result.reactions[0] - 200.0 * thermal_dep) < 1.0e-6,
             "桁架温度相关约束热反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 B31/B32/B31R/B32R 非线性温度载荷自由膨胀、轴向热应力和 B32 权重。
 */
static void test_nlgeom_nonsolid_temperature_beams(void)
{
    static const char *const types[4] = {"B31", "B32", "B31R", "B32R"};
    static const char *const weighted_b32 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n400.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.5e-5,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "1.,1.\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n3,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\n1,100.\n2,0.\n3,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    int t;
    int status;

    for (t = 0; t < 4; ++t) {
        int is_b32 = (t == 1 || t == 3);
        double end_displacement;
        double mid_displacement = 0.0;
        double end_reaction;

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 0),
                   "构造梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_displacement = result.displacements[(is_b32 ? 2 : 1) * 3];
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(end_displacement - thermal) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "梁类型自由热膨胀位移和应力应满足局部小应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 0),
                   "构造梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        end_reaction = result.reactions[(is_b32 ? 2 : 1) * 3];
        NL_CHECK(fabs(result.element_stress[0] + 1000.0 * thermal) <
                     1.0e-6 &&
                     fabs(result.reactions[0] - 0.005 * 1000.0 * thermal) <
                         1.0e-7 &&
                     fabs(end_reaction + 0.005 * 1000.0 * thermal) <
                         1.0e-7,
                 "梁约束轴向热应力与反力应等于 -E*alpha*ΔT 和 E*A*alpha*ΔT");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                0, 1),
                   "构造温度相关梁自由热膨胀输入失败");
        status = run_nl_case("nl_beam_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        if (is_b32) {
            mid_displacement = result.displacements[1 * 3];
        }
        NL_CHECK(fabs(result.displacements[(is_b32 ? 2 : 1) * 3] -
                      thermal_dep) < 1.0e-9 &&
                     fabs(mid_displacement -
                          (is_b32 ? 0.5 * thermal_dep : 0.0)) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-7,
                 "温度相关梁自由热膨胀应按平均温度 secant 热应变解析");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_beam_temperature_input(text, sizeof(text), types[t],
                                                1, 1),
                   "构造温度相关梁约束热应力输入失败");
        status = run_nl_case("nl_beam_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] + 200.0 * thermal_dep) <
                     1.0e-6,
                 "温度相关梁约束热应力应使用 E(100) 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_beam_temp_b32_weighted.inp", weighted_b32,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_stress[0] + 0.4) < 1.0e-8,
             "B32 温度相关材料应按 (1,4,1)/6 加权平均温度解析");
    NL_CHECK(fabs(result.reactions[0] - 0.4) < 1.0e-8 &&
                 fabs(result.reactions[6] + 0.4) < 1.0e-8,
             "B32 加权平均温度热轴力反力应等于 E*A*alpha_eff*ΔT");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 S3/S4/S4R/S6/S8/S8R 非线性温度载荷自由膨胀、约束热应力和温度相关材料。
 */
static void test_nlgeom_nonsolid_temperature_shells(void)
{
    static const char *const types[6] = {"S3", "S4", "S4R",
                                         "S6", "S8", "S8R"};
    static const char *const nodal_thickness_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double coords[8][2];
    double thermal = 1.0e-5 * 100.0;
    double thermal_dep = 2.0e-5 * 100.0;
    double constrained_stress = -1000.0 * thermal / (1.0 - 0.3);
    double constrained_dep = -200.0 * thermal_dep / (1.0 - 0.3);
    int node_count;
    int t;
    int i;
    int ip;
    int status;

    for (t = 0; t < 6; ++t) {
        int point_count;

        node_count = shell_temperature_coordinates(types[t], coords);
        NL_REQUIRE(node_count > 0, "壳类型节点坐标无效");

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 0),
                   "构造壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_free.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal * coords[i][1]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 2]) < 1.0e-10,
                     "壳自由热膨胀位移应为均匀面内膨胀");
        }
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            for (i = 0; i < 6; ++i) {
                NL_CHECK(fabs(result.element_stress[ip * 6 + i]) < 1.0e-8,
                         "壳自由热膨胀积分点应力应接近零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 0),
                   "构造壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_constrained.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        point_count = result.element_ip_count[0];
        for (ip = 0; ip < point_count; ++ip) {
            NL_CHECK(fabs(result.element_stress[ip * 6] -
                          constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 1] -
                              constrained_stress) < 1.0e-5 &&
                         fabs(result.element_stress[ip * 6 + 3]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 4]) < 1.0e-7 &&
                         fabs(result.element_stress[ip * 6 + 5]) < 1.0e-7,
                     "壳约束双轴热应力应等于 -E*alpha*ΔT/(1-ν)");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 0, 1),
                   "构造温度相关壳自由热膨胀输入失败");
        status = run_nl_case("nl_shell_temp_dep_free.inp", text, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            NL_CHECK(fabs(result.displacements[i * 3] -
                          thermal_dep * coords[i][0]) < 1.0e-10 &&
                         fabs(result.displacements[i * 3 + 1] -
                              thermal_dep * coords[i][1]) < 1.0e-10,
                     "温度相关壳自由热膨胀应使用 secant 热应变");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_shell_temperature_input(text, sizeof(text), types[t],
                                                 1, 1),
                   "构造温度相关壳约束热应力输入失败");
        status = run_nl_case("nl_shell_temp_dep_constrained.inp", text,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.element_stress[0] - constrained_dep) < 1.0e-5 &&
                     fabs(result.element_stress[1] - constrained_dep) <
                         1.0e-5,
                 "温度相关壳约束双轴热应力应使用平均温度 E 与 secant 膨胀系数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_nl_case("nl_shell_temp_nodal_thickness.inp",
                         nodal_thickness_input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[2 * 3] - thermal) < 1.0e-10 &&
                 fabs(result.displacements[2 * 3 + 1] - thermal) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-8,
             "壳节点厚度自由热膨胀应与等厚线性路径一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非线性温度大变形自由膨胀精确解、*STATIC,DIRECT 增量历史和残差平衡。
 */
static void test_nlgeom_nonsolid_temperature_direct(void)
{
    static const char *const truss_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.25,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_direct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1e-6,1.0\n"
        "*TEMPERATURE\nNALL,10.\n"
        "*NODE PRINT,NSET=NALL\nU\nRF\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected = sqrt(1.0 + 2.0 * 1.0e-3 * 100.0) - 1.0;
    int i;
    int status;

    status = run_nl_case("nl_truss_temp_direct.inp", truss_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 4 &&
                 spec.static_direct == 1,
             "桁架温度 DIRECT 应恰好完成四个固定增量");
    for (i = 0; i < result.history_count; ++i) {
        NL_CHECK(result.history_increments[i] == i + 1 &&
                     fabs(result.history_times[i] -
                          0.25 * (double)(i + 1)) < 1.0e-12 &&
                     result.history_iterations[i] >= 1 &&
                     result.history_residuals[i] < 1.0e-8,
                 "桁架温度 DIRECT 增量历史应逐级加载到目标温度");
    }
    NL_CHECK(fabs(result.displacements[3] - expected) < 1.0e-9,
             "桁架大温差自由热膨胀应满足 lambda=sqrt(1+2*alpha*ΔT)");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                 fabs(result.reactions[0]) < 1.0e-7 &&
                 result.max_free_residual < 1.0e-8,
             "桁架大温差自由热膨胀应力和反力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_beam_temp_direct.inp", beam_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[2 * 3] - 0.01) < 1.0e-9 &&
                 fabs(result.displacements[1 * 3] - 0.005) < 1.0e-9 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "梁大温差自由热膨胀应按局部小应变精确解线性分布");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_shell_temp_direct.inp", shell_direct, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.history_count == 2 &&
                 fabs(result.displacements[3] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[6] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[7] - 0.01) < 1.0e-10 &&
                 fabs(result.displacements[10] - 0.01) < 1.0e-10 &&
                 fabs(result.element_stress[0]) < 1.0e-7,
             "壳大温差自由热膨胀应按局部小应变精确解均匀膨胀");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度载荷与机械/离心/分布/重力/压力组合下非线性与线性小载荷结果一致性。
 */
static void test_nlgeom_nonsolid_temperature_consistency(void)
{
    static const char *const truss_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*CLOAD\n2,1,0.1\n*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const centrif_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP%s\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,0.0001,0.,0.,0.,0.,0.,1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const beam_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P2,1.e-7\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_gravity_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\nEALL,GRAV,1.e-4,0.,0.,-1.\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    static const char *const shell_pressure_template =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP%s\n*STATIC\n*DLOAD\n1,P,1.e-4\n"
        "*TEMPERATURE\nNALL,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*END STEP\n";
    char linear[4096];
    char nonlinear[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_u;
    double linear_v;
    double linear_w;
    double linear_stress;
    int status;
    int written;

    written = snprintf(linear, sizeof(linear), truss_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), truss_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_truss_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-7 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-8,
             "小载荷小温差桁架非线性位移和轴力应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), centrif_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造桁架离心线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), centrif_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造桁架离心非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_centrif_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与离心组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), beam_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造梁分布载荷线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_lin.inp", linear, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), beam_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造梁分布载荷非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_beam_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与梁分布载荷组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_gravity_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳重力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_gravity_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳重力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_gravity_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 1.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 1.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 1.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳重力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    written = snprintf(linear, sizeof(linear), shell_pressure_template, "");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(linear),
               "构造壳压力线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_lin.inp", linear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    linear_u = result.displacements[3];
    linear_v = result.displacements[4];
    linear_w = result.displacements[5];
    linear_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    written = snprintf(nonlinear, sizeof(nonlinear), shell_pressure_template,
                       ",NLGEOM");
    NL_REQUIRE(written > 0 && (size_t)written < sizeof(nonlinear),
               "构造壳压力非线性温度输入失败");
    status = run_nl_case("nl_temp_cons_pressure_nl.inp", nonlinear, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[3] - linear_u) < 5.0e-8 &&
                 fabs(result.displacements[4] - linear_v) < 5.0e-8 &&
                 fabs(result.displacements[5] - linear_w) < 5.0e-8 &&
                 fabs(result.element_stress[0] - linear_stress) < 1.0e-5,
             "温度与壳压力组合小载荷非线性结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度相关弹性模量在非实体单元中的刚度变化（膨胀系数为零）。
 */
static void test_nlgeom_nonsolid_temperature_stiffness(void)
{
    static const char *const temp_dependent =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3,0.\n200.,0.3,100.\n"
        "*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_200 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n200.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const constant_1000 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dependent_u;
    double dependent_stress;
    double reference_u;
    double constant_u;
    int status;

    status = run_nl_case("nl_temp_stiffness_dep.inp", temp_dependent, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    dependent_u = result.displacements[3];
    dependent_stress = result.element_stress[0];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_200.inp", constant_200, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    reference_u = result.displacements[3];
    NL_CHECK(fabs(dependent_u - reference_u) < 1.0e-10 &&
                 fabs(dependent_stress - result.element_stress[0]) <
                     1.0e-8,
             "温度相关 E 在目标温度处应等于常值 E(100)=200 的刚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_temp_stiffness_1000.inp", constant_1000, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    constant_u = result.displacements[3];
    NL_CHECK(dependent_u > 2.0 * constant_u,
             "温度加载后温度相关 E 应使桁架轴向位移显著增大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试非实体非线性温度载荷的错误边界和组合限制。
 */
static void test_nlgeom_nonsolid_temperature_errors(void)
{
    static const char *const spring_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const hyperelastic_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n4,1,1\n5,1,1\n8,1,1\n"
        "2,2,2\n5,2,2\n6,2,2\n2,3,3\n3,3,3\n4,3,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const plane_input =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n4,1,1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const axisymmetric_input =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=E\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n1,2,2\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const tied_truss_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*ELEMENT,TYPE=T3D2,ELSET=TRUSS\n3,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=TRUSS,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    const char *inputs[5] = {spring_input, hyperelastic_input, plane_input,
                             axisymmetric_input, tied_truss_input};
    const char *tokens[5] = {"连接", "超弹性", "二维实体", "二维实体",
                             "接触"};
    const char *messages[5] = {
        "连接单元非线性温度载荷应明确报错",
        "超弹性材料非线性温度载荷应明确报错",
        "平面实体的非线性温度载荷应明确报错",
        "轴对称实体的非线性温度载荷应明确报错",
        "接触或绑定与非实体温度组合应明确报错"};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 5; ++i) {
        status = run_nl_case("nl_temp_error.inp", inputs[i], &model, &spec,
                             &result, &error);
        NL_CHECK(status != CCX_OK && strstr(error.message, tokens[i]) != NULL,
                 messages[i]);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 运行全部阶段5几何非线性测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_nl_workdir = argv[1];
    }
    test_nlgeom_parser();
    test_truss_nlgeom();
    test_beam_nlgeom();
    test_solid_nlgeom();
    test_shell_nlgeom();
    test_shell_offset_nonlinear_rejection();
    test_beam_offset_nonlinear_rejection();
    test_spring_nlgeom();
    test_nlgeom_errors();
    test_nlgeom_prescribed();
    test_nlgeom_temperature_and_direct();
    test_nlgeom_temperature_dependent();
    test_nlgeom_nonsolid_temperature_truss();
    test_nlgeom_nonsolid_temperature_beams();
    test_nlgeom_nonsolid_temperature_shells();
    test_nlgeom_nonsolid_temperature_direct();
    test_nlgeom_nonsolid_temperature_consistency();
    test_nlgeom_nonsolid_temperature_stiffness();
    test_nlgeom_nonsolid_temperature_errors();
    test_nlgeom_mpc();
    test_nlgeom_centrifugal();
    test_nlgeom_dsload_pressure();
    test_nlgeom_temperature_output();
    test_nlgeom_rotation_output();
    if (g_nl_failures == 0) {
        printf("几何非线性测试通过：%d 项检查\n", g_nl_checks);
    } else {
        printf("几何非线性测试失败：%d/%d 项检查未通过\n",
               g_nl_failures, g_nl_checks);
    }
    return g_nl_failures == 0 ? 0 : 1;
}
