#include "analysis.h"
#include "element.h"
#include "input.h"
#include "model.h"
#include "output.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_dyn_checks = 0;
static int g_dyn_failures = 0;
static const char *g_dyn_workdir = ".";

#define DYN_REQUIRE(condition, message)                                     \
    do {                                                                    \
        ++g_dyn_checks;                                                     \
        if (!(condition)) {                                                 \
            ++g_dyn_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                         \
        }                                                                   \
    } while (0)

#define DYN_CHECK(condition, message)                                       \
    do {                                                                    \
        ++g_dyn_checks;                                                     \
        if (!(condition)) {                                                 \
            ++g_dyn_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                   \
    } while (0)

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足返回 0。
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
static int parse_dyn_case(const char *name, const char *text, CcxModel *model,
                          CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_dyn_workdir, name);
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
 * 解析并运行动力学输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_dyn_case(const char *name, const char *text, CcxModel *model,
                        CcxAnalysisSpec *spec, CcxStaticResult *result,
                        CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_dyn_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(model, spec, result, error);
    }
    return status;
}

/*
 * 构造单自由度 T3D2 动力学基础输入文本。
 * buffer：输出文本；size：缓冲区大小；pre_step：步骤前附加定义，可为空串；
 * step_block：完整分析步文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_sdof_text(char *buffer, size_t size, const char *pre_step,
                           const char *step_block)
{
    size_t used = 0;

    if (!append_format(buffer, size, &used,
                       "*NODE\n"
                       "1,0.,0.,0.\n"
                       "2,1.,0.,0.\n"
                       "*ELEMENT,TYPE=T3D2,ELSET=E1\n"
                       "1,1,2\n"
                       "*MATERIAL,NAME=M1\n"
                       "*ELASTIC\n"
                       "1000.,0.\n"
                       "*DENSITY\n"
                       "3.\n"
                       "*SOLID SECTION,ELSET=E1,MATERIAL=M1\n"
                       "1.\n"
                       "*BOUNDARY\n"
                       "1,1,3\n"
                       "2,2,3\n"
                       "%s"
                       "%s",
                       pre_step, step_block)) {
        return 0;
    }
    return 1;
}

/*
 * 构造带基础定义、但分析步可替换的输入文本，用于解析错误测试。
 * buffer：输出文本；size：缓冲区大小；step_block：分析步文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_parser_text(char *buffer, size_t size, const char *step_block)
{
    return build_sdof_text(buffer, size, "", step_block);
}

/*
 * 断言一个输入文本解析失败并包含指定错误片段。
 * name：测试文件名；text：输入文本；needle：期望的错误信息片段；
 * description：断言说明。返回值：成功记录检查并返回，不返回调用方状态。
 */
static void expect_parse_error(const char *name, const char *text,
                               const char *needle, const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case(name, text, &model, &spec, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
              description);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试动力学输入解析、选项校验和错误输入。
 */
static void test_dynamics_parser(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    static const char *const invalid_cases[][3] = {
        {"dyn_err_outside.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n"
         "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*DYNAMIC\n0.1,1.\n*STEP\n*STATIC\n*END STEP\n",
         "DYNAMIC"},
        {"dyn_err_alpha.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*DYNAMIC,ALPHA=-0.5\n0.1,1.\n*END STEP\n",
         "ALPHA"},
        {"dyn_err_explicit_alpha.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*DYNAMIC,EXPLICIT,ALPHA=0.\n0.1,1.\n*END STEP\n",
         "ALPHA"},
        {"dyn_err_data.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*DYNAMIC\n0.1\n*END STEP\n",
         "DYNAMIC"},
        {"dyn_err_period.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*DYNAMIC\n0.1,0.\n*END STEP\n",
         "DYNAMIC"},
        {"dyn_err_structural.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*DAMPING,STRUCTURAL=0.02\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "STRUCTURAL"},
        {"dyn_err_damping_order.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*STEP\n*DYNAMIC\n0.1,1.\n*DAMPING,ALPHA=1.\n*END STEP\n",
         "STEP"},
        {"dyn_err_damping_negative.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*DAMPING,ALPHA=-1.\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "非负"},
        {"dyn_err_ic_dof.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,7,1.\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "自由度"},
        {"dyn_err_ic_order.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*STEP\n*DYNAMIC\n0.1,1.\n*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n*END STEP\n",
         "STEP"},
        {"dyn_err_inc.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*STEP,INC=0\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "INC"},
        {"dyn_err_option.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*STEP\n*DYNAMIC,SOLVER=SPOOLES\n0.1,1.\n*END STEP\n",
         "SOLVER"},
        {"dyn_err_duplicate.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*STEP\n*DYNAMIC\n0.1,1.\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "分析类型"},
        {"dyn_err_damping_static.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*DAMPING,ALPHA=1.\n*STEP\n*STATIC\n1.,1.\n*END STEP\n",
         "DAMPING"},
        {"dyn_err_velocity_static.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n1.,1.\n*NODE FILE\nV\n*END STEP\n",
         "DYNAMIC"},
        {"dyn_err_freq_node_file.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n1.,1.\n"
         "*NODE FILE,FREQUENCY=2147483648\nU\n*END STEP\n",
         "INT_MAX"},
        {"dyn_err_freq_el_file.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n1.,1.\n"
         "*EL FILE,FREQUENCY=2147483648\nS\n*END STEP\n",
         "INT_MAX"},
        {"dyn_err_freq_node_print.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n1.,1.\n"
         "*NODE PRINT,FREQUENCY=2147483648\nU\n*END STEP\n",
         "INT_MAX"},
        {"dyn_err_freq_el_print.inp",
         "*NODE\n1,0,0,0\n2,1,0,0\n*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
         "*MATERIAL,NAME=M\n*ELASTIC\n1.,0.\n*DENSITY\n1.\n*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
         "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n1.,1.\n"
         "*EL PRINT,FREQUENCY=2147483648\nS\n*END STEP\n",
         "INT_MAX"}
    };
    size_t i;

    DYN_REQUIRE(build_parser_text(
                    text, sizeof(text),
                    "*STEP,INC=20\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.01,0.05,0.001,0.02\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE,FREQUENCY=2\n"
                    "U,V\n"
                    "*EL FILE\n"
                    "ENER\n"
                    "*NODE PRINT\n"
                    "V\n"
                    "*END STEP\n"),
                "构造动力学解析测试输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_parser_valid.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "有效 *DYNAMIC 隐式输入应解析成功");
    DYN_CHECK(spec.has_dynamic == 1 && spec.dynamic_explicit == 0 &&
                  spec.dynamic_direct == 0,
              "应记录隐式动力步和默认非 DIRECT");
    DYN_CHECK(fabs(spec.dynamic_alpha) < 1.0e-14 &&
                  fabs(spec.dynamic_initial_increment - 0.01) < 1.0e-14 &&
                  fabs(spec.dynamic_time_period - 0.05) < 1.0e-14 &&
                  fabs(spec.dynamic_min_increment - 0.001) < 1.0e-14 &&
                  fabs(spec.dynamic_max_increment - 0.02) < 1.0e-14,
              "应正确解析 HHT 参数和时间增量");
    DYN_CHECK(spec.step_max_increments == 20 &&
                  spec.node_file_frequency == 2 &&
                  spec.el_file_frequency == 1 &&
                  spec.node_file_v && spec.el_file_ener && spec.node_print_v,
              "应正确解析 INC、输出频率和动态输出分量");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_parser_text(
                    text, sizeof(text),
                    "*STEP,INC=1100\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.01,0.1\n"
                    "*END STEP\n"),
                "构造显式动力解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_parser_explicit.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "有效 *DYNAMIC,EXPLICIT 输入应解析成功");
    DYN_CHECK(spec.has_dynamic && spec.dynamic_explicit &&
                  spec.step_max_increments == 1100,
              "应记录显式动力步和 INC 上限");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_parser_text(
                    text, sizeof(text),
                    "*STEP\n"
                    "*DYNAMIC,DIRECT\n"
                    "0.01,0.05\n"
                    "*END STEP\n"),
                "构造 DIRECT 动力解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_parser_direct.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "有效 *DYNAMIC,DIRECT 输入应解析成功");
    DYN_CHECK(spec.dynamic_direct &&
                  fabs(spec.dynamic_min_increment - 0.01) < 1.0e-14 &&
                  fabs(spec.dynamic_max_increment - 0.01) < 1.0e-14,
              "DIRECT 步长应固定为初始增量");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*DAMPING,ALPHA=2.,BETA=0.001\n"
                    "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n"
                    "2,1,0.1\n"
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP\n*DYNAMIC\n0.01,0.05\n*END STEP\n"),
                "构造阻尼与初始条件解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_parser_damping.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "有效 *DAMPING 与运动初始条件应解析成功");
    DYN_CHECK(spec.rayleigh_damping_defined &&
                  fabs(spec.rayleigh_alpha - 2.0) < 1.0e-14 &&
                  fabs(spec.rayleigh_beta - 0.001) < 1.0e-14 &&
                  spec.initial_displacement_count == 1 &&
                  spec.initial_velocity_count == 1 &&
                  fabs(spec.initial_displacements[0].value - 0.1) < 1.0e-14,
              "应正确保存 Rayleigh 阻尼和初始位移/速度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(invalid_cases) / sizeof(invalid_cases[0]); ++i) {
        expect_parse_error(invalid_cases[i][0], invalid_cases[i][1],
                           invalid_cases[i][2],
                           "非法动力学输入应返回明确错误");
    }

    DYN_REQUIRE(build_parser_text(
                    text, sizeof(text),
                    "*STEP,NLGEOM\n"
                    "*DYNAMIC\n"
                    "0.01,0.05\n"
                    "*END STEP\n"),
                "构造 NLGEOM 动力拒绝输入失败");
    status = run_dyn_case("dyn_err_nlgeom.inp", text, &model, &spec, &result,
                          &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
              "动力学步使用 NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试单自由度隐式无阻尼阶跃响应、初始条件和 Rayleigh 阻尼。
 */
static void test_implicit_dynamics(void)
{
    char text[4096];
    char base[1024];
    char dat_path[1024];
    char frd_path[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega = sqrt(1000.0);
    double time = 0.05;
    double analytic_u;
    double analytic_v;
    double tolerance = 5.0e-4;
    int status;
    ccx_int last;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE\n"
                    "U,V\n"
                    "*EL FILE\n"
                    "ENER\n"
                    "*NODE PRINT\n"
                    "U,V\n"
                    "*END STEP\n"),
                "构造隐式无阻尼测试输入失败");
    status = run_dyn_case("dyn_sdof_implicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "隐式单自由度算例应求解成功");
    analytic_u = (1.0 - cos(omega * time)) / 1000.0;
    analytic_v = sin(omega * time) / omega;
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.free_dof_count == 1,
              "隐式结果应标记动态且自由方程数为 1");
    DYN_CHECK(result.dynamic_increment_count == 50 &&
                  fabs(result.dynamic_min_time_step - 0.001) < 1.0e-14 &&
                  fabs(result.dynamic_max_time_step - 0.001) < 1.0e-14,
              "隐式 t=0.05、dt=0.001 应完成 50 个等步长增量");
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  tolerance * fabs(analytic_u),
              "隐式阶跃响应位移应与解析解一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(result.dynamic_output_count == 50 &&
                  fabs(result.dynamic_times[last] - time) < 1.0e-14,
              "动态快照数量和末时刻应正确");
    DYN_CHECK(fabs(result.dynamic_velocities[last * 12 + 6] - analytic_v) <=
                  tolerance * fabs(analytic_v),
              "隐式阶跃响应速度应与解析解一致");
    DYN_CHECK(fabs(result.reactions[0] +
                   (1000.0 * analytic_u - 0.5 * cos(omega * time))) <=
                  tolerance * 1.02,
              "固定端动态反力应包含弹性恢复力和一致质量惯性耦合");
    DYN_CHECK(result.dynamic_energies != NULL &&
                  result.dynamic_energies[last * 2] >= -1.0e-12,
              "动态应变能应保存且非负");

    if (snprintf(base, sizeof(base), "%s/dyn_sdof_implicit", g_dyn_workdir) >=
            (int)sizeof(base) ||
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base) >=
            (int)sizeof(dat_path) ||
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base) >=
            (int)sizeof(frd_path)) {
        DYN_CHECK(0, "输出路径构造失败");
    } else {
        status = ccx_output_write_results(&model, &spec, &result, base, &error);
        DYN_CHECK(status == CCX_OK, "隐式动态结果文件应写出成功");
        DYN_CHECK(file_contains(frd_path, "DISP") &&
                      file_contains(frd_path, "VELO") &&
                      file_contains(frd_path, "ENER"),
                  "动态 FRD 应包含位移、速度和能量块");
        DYN_CHECK(file_contains(dat_path, "velocities") &&
                      file_contains(dat_path, "displacements"),
                  "动态 DAT 应包含位移和速度打印块");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*DAMPING,ALPHA=2.,BETA=0.\n"
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*END STEP\n"),
                "构造隐式阻尼初始速度测试输入失败");
    status = run_dyn_case("dyn_sdof_rayleigh.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "Rayleigh 阻尼自由振动应求解成功");
    analytic_u = exp(-0.0316227766016838 * omega * time) / omega *
                 sqrt(1.0 - 0.001) *
                 sin(omega * sqrt(1.0 - 0.001) * time) /
                 sqrt(1.0 - 0.001);
    /* 使用标准阻尼单自由度公式：v0/ωd * exp(-ζωt) * sin(ωd t)。 */
    analytic_u = exp(-0.0316227766016838 * omega * time) *
                 sin(omega * sqrt(1.0 - 0.001) * time) /
                 (omega * sqrt(1.0 - 0.001));
    analytic_v = exp(-0.0316227766016838 * omega * time) *
                 (cos(omega * sqrt(1.0 - 0.001) * time) -
                  0.0316227766016838 / sqrt(1.0 - 0.001) *
                      sin(omega * sqrt(1.0 - 0.001) * time));
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "Rayleigh 质量阻尼位移应与解析解一致");
    DYN_CHECK(fabs(result.dynamic_velocities[last * 12 + 6] - analytic_v) <=
                  5.0e-3 * fabs(analytic_v),
              "Rayleigh 质量阻尼速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*DAMPING,BETA=0.001\n"
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*END STEP\n"),
                "构造刚度比例阻尼测试输入失败");
    status = run_dyn_case("dyn_sdof_beta.inp", text, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, "BETA 阻尼自由振动应求解成功");
    analytic_u = exp(-0.0158113883008419 * omega * time) *
                 sin(omega * sqrt(1.0 - 0.00025) * time) /
                 (omega * sqrt(1.0 - 0.00025));
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "Rayleigh 刚度阻尼位移应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n"
                    "2,1,0.1\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*END STEP\n"),
                "构造初始位移测试输入失败");
    status = run_dyn_case("dyn_sdof_initial_displacement.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, "初始位移自由振动应求解成功");
    DYN_CHECK(fabs(result.displacements[3] - 0.1 * cos(omega * time)) <=
                  5.0e-4 * 0.1,
              "初始位移自由振动位移应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*AMPLITUDE,NAME=RAMP\n"
                    "0.,0.\n"
                    "0.05,1.\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*CLOAD,AMPLITUDE=RAMP\n"
                    "2,1,1.\n"
                    "*END STEP\n"),
                "构造线性斜坡振幅动力输入失败");
    status = run_dyn_case("dyn_sdof_amplitude.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "带 *AMPLITUDE 的动力步应求解成功");
    analytic_u = (1.0 - sin(omega * time) / (omega * time)) / 1000.0;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "线性斜坡载荷下的位移应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 DASHPOT1 阻尼器单元和静力预载后接动力步。
 */
static void test_dashpot_and_preload(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega = sqrt(1000.0);
    double time = 0.05;
    double analytic_u;
    double analytic_v;
    int status;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*ELEMENT,TYPE=DASHPOT1,ELSET=D1\n"
                    "2,2\n"
                    "*DASHPOT,ELSET=D1\n"
                    "1\n"
                    "2.\n"
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*END STEP\n"),
                "构造 DASHPOT1 阻尼测试输入失败");
    status = run_dyn_case("dyn_sdof_dashpot.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "阻尼器单元自由振动应求解成功");
    analytic_u = exp(-0.0316227766016838 * omega * time) *
                 sin(omega * sqrt(1.0 - 0.001) * time) /
                 (omega * sqrt(1.0 - 0.001));
    analytic_v = exp(-0.0316227766016838 * omega * time) *
                 (cos(omega * sqrt(1.0 - 0.001) * time) -
                  0.0316227766016838 / sqrt(1.0 - 0.001) *
                      sin(omega * sqrt(1.0 - 0.001) * time));
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "DASHPOT1 阻尼位移应与解析解一致");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (result.dynamic_output_count - 1) * 12 + 6] -
                  analytic_v) <= 5.0e-3 * fabs(analytic_v),
              "DASHPOT1 阻尼速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*STATIC\n"
                    "1.,1.\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*END STEP\n"
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*END STEP\n"),
                "构造静力预载后动力测试输入失败");
    status = run_dyn_case("dyn_preload.inp", text, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, "静力预载后接动力步应求解成功");
    DYN_CHECK(spec.has_preload == 1 &&
                  fabs(result.displacements[3] - 0.001 * cos(omega * time)) <=
                      5.0e-4 * 0.001,
              "动力步应从静力预载位移开始自由振动");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试显式中心差分、稳定时间步限制和显式输出。
 */
static void test_explicit_dynamics(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double analytic_u;
    double analytic_v;
    double critical;
    double time = 0.05;
    int status;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP,INC=100\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.0025,0.05\n"
                    "*NODE PRINT\n"
                    "U,V\n"
                    "*END STEP\n"),
                "构造显式自由振动输入失败");
    status = run_dyn_case("dyn_sdof_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "显式自由振动应求解成功");
    omega = sqrt(1000.0 / 1.5);
    analytic_u = sin(omega * time) / omega;
    analytic_v = cos(omega * time);
    critical = 2.0 / omega;
    DYN_CHECK(result.is_dynamic && result.is_explicit &&
                  result.dynamic_increment_count == 20,
              "显式 dt=0.0025、t=0.05 应完成 20 个增量");
    DYN_CHECK(fabs(result.dynamic_critical_time_step - critical) <=
                  1.0e-6 * critical,
              "显式 Gershgorin 临界时间步应与解析稳定界一致");
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u) &&
                  fabs(result.dynamic_velocities[
                      (result.dynamic_output_count - 1) * 12 + 6] -
                  analytic_v) <= 2.0e-3 * fabs(analytic_v),
              "显式中心差分位移和速度应接近解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
                    "2,1,1.\n",
                    "*STEP,INC=100\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.1,0.1\n"
                    "*END STEP\n"),
                "构造显式稳定步长截断输入失败");
    status = run_dyn_case("dyn_sdof_explicit_clamp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, "显式稳定步长截断算例应求解成功");
    DYN_CHECK(result.dynamic_critical_time_step > 0.0 &&
                  result.dynamic_max_time_step <=
                      0.8 * result.dynamic_critical_time_step + 1.0e-12 &&
                  fabs(result.dynamic_times[
                      result.dynamic_output_count - 1] - 0.1) < 1.0e-12,
              "用户步长超过稳定界时应被压缩到安全稳定步长");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力学刚度按节点初始温度解析温度相关弹性模量。
 */
static void test_temperature_dependent_dynamics(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M1\n"
        "*ELASTIC\n1000.,0.,0.\n500.,0.,100.\n"
        "*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M1\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n2,1,0.1\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega = sqrt(500.0);
    int status;

    status = run_dyn_case("dyn_temp_dependent.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(result.displacements[3] - 0.1 * cos(omega * 0.05)) <=
                  5.0e-4 * 0.1,
              "初始温度 100 时动力刚度应使用 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力分析步中的 *DLOAD CENTRIF 被明确拒绝。
 */
static void test_dynamics_centrifugal_rejection(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_dyn_case("dyn_centrif_reject.inp", input, &model, &spec,
                            &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "CENTRIF") != NULL,
              "动力分析步 CENTRIF 应明确报错");
    DYN_CHECK(strstr(error.message, "动力") != NULL,
              "动力步 CENTRIF 错误信息应指出不支持动力分析");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 CAX4R 与 CAX8R 的质量路径和单自由度轴向阶跃动力响应。
 * 矩形轴对称单元 r∈[1,2]、z∈[0,1] 只保留节点 3 轴向自由度，
 * 由单元刚度/质量得到 ω，阶跃力 F=1 的解析位移为 (F/k)(1-cos(ωt))。
 */
static void test_axisym_reduced_dynamics(void)
{
    static const double quad_coords[8][3] = {
        {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 1.0, 0.0},
        {1.0, 1.0, 0.0}, {1.5, 0.0, 0.0}, {2.0, 0.5, 0.0},
        {1.5, 1.0, 0.0}, {1.0, 0.5, 0.0}
    };
    struct {
        const char *name;
        const char *type_name;
        const char *nodes;
        const char *element;
        const char *boundary;
        CcxElementType type;
    } cases[2] = {
        {
            "dyn_cax4r.inp", "CAX4R",
            "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n",
            "1,1,2,3,4\n",
            "1,1,2\n2,1,2\n4,1,2\n3,1,1\n",
            CCX_ELEMENT_CAX4R
        },
        {
            "dyn_cax8r.inp", "CAX8R",
            "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
            "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n",
            "1,1,2,3,4,5,6,7,8\n",
            "1,1,2\n2,1,2\n4,1,2\n5,1,2\n6,1,2\n7,1,2\n"
            "8,1,2\n3,1,1\n",
            CCX_ELEMENT_CAX8R
        }
    };
    size_t case_index;

    for (case_index = 0; case_index < 2; ++case_index) {
        CcxSolidGeometry geometry;
        CcxMaterial material;
        CcxError error;
        const CcxElementTypeInfo *info;
        double stiffness[16 * 16];
        double mass[16 * 16];
        double k;
        double m;
        double omega;
        double period;
        double dt;
        double time;
        double analytic_u;
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        int dof_count;
        int index;
        int status;

        info = ccx_element_type_info(cases[case_index].type);
        DYN_REQUIRE(info != NULL, "轴对称减缩单元类型信息缺失");
        ccx_error_init(&error);
        status = ccx_solid_geometry_init(
            cases[case_index].type, (const double (*)[3])quad_coords,
            info->node_count, 1.0, &geometry, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        memset(&material, 0, sizeof(material));
        snprintf(material.name, sizeof(material.name), "MAT");
        material.young = 1000.0;
        material.poisson = 0.3;
        material.elastic_defined = 1;
        material.density = 2.0;
        material.density_defined = 1;
        dof_count = info->node_count * 2;
        memset(stiffness, 0, sizeof(stiffness));
        memset(mass, 0, sizeof(mass));
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&geometry, &material, mass, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        index = 2 * 2 + 1;
        k = stiffness[index * dof_count + index];
        m = mass[index * dof_count + index];
        omega = sqrt(k / m);
        period = 2.0 * 3.14159265358979323846 / omega;
        dt = period / 1000.0;
        time = 250.0 * dt;
        analytic_u = (1.0 - cos(omega * time)) / k;
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n%s"
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                 "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
                 "*BOUNDARY\n%s"
                 "*STEP\n*DYNAMIC,ALPHA=0.\n%.17g,%.17g\n"
                 "*CLOAD\n3,2,1.\n"
                 "*NODE PRINT,NSET=NALL\nU,V\n*END STEP\n",
                 cases[case_index].nodes, cases[case_index].type_name,
                 cases[case_index].element, cases[case_index].boundary,
                 dt, time);
        status = run_dyn_case(cases[case_index].name, text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                      result.free_dof_count == 1,
                  "轴对称减缩单元动力模型应只有 1 个自由方程");
        DYN_CHECK(fabs(result.displacements[2 * 3 + 1] - analytic_u) <=
                      2.0e-3 * fabs(analytic_u),
                  "CAX4R/CAX8R 单自由度阶跃动力位移应与解析响应一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 运行全部阶段8结构动力学测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_dyn_workdir = argv[1];
    }
    test_dynamics_parser();
    test_implicit_dynamics();
    test_dashpot_and_preload();
    test_explicit_dynamics();
    test_temperature_dependent_dynamics();
    test_dynamics_centrifugal_rejection();
    test_axisym_reduced_dynamics();
    if (g_dyn_failures == 0) {
        printf("结构动力学测试通过：%d 项检查\n", g_dyn_checks);
    } else {
        printf("结构动力学测试失败：%d/%d 项检查未通过\n",
               g_dyn_failures, g_dyn_checks);
    }
    return g_dyn_failures == 0 ? 0 : 1;
}
