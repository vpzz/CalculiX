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
 * load：端面竖向总集中力。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_solid_case(char *buffer, size_t size, int nlgeom, double load)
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
                       "*ELEMENT,TYPE=C3D8,ELSET=EALL\n")) {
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

    NL_REQUIRE(build_solid_case(text, sizeof(text), 0, 1.0e-4),
               "构造实体线性小载荷输入失败");
    status = run_nl_case("nl_solid_linear_small.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, "实体线性小载荷应求解成功");
    linear_tip = result.displacements[19 * 3 + 1];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 1.0e-4),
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

    NL_REQUIRE(build_solid_case(text, sizeof(text), 1, 20.0),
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
    const char *equation =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n3,2,3\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,2,1.\n*END STEP\n";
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

    status = run_nl_case("nl_error_equation.inp", equation, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "多点约束") != NULL,
             "几何非线性中多点约束或运动耦合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_truss_case(text, sizeof(text), 1, 0.5, "",
                                "", 1),
               "构造含温度载荷的非线性输入失败");
    status = run_nl_case("nl_error_temperature.inp", text, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
             "几何非线性暂不支持温度载荷时应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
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
    test_spring_nlgeom();
    test_nlgeom_errors();
    if (g_nl_failures == 0) {
        printf("几何非线性测试通过：%d 项检查\n", g_nl_checks);
    } else {
        printf("几何非线性测试失败：%d/%d 项检查未通过\n",
               g_nl_failures, g_nl_checks);
    }
    return g_nl_failures == 0 ? 0 : 1;
}
