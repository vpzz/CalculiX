#include "analysis.h"
#include "element.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include "shell.h"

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
 * 统计文本文件中包含指定子串的行数。
 * path：文件路径；needle：待统计的子串；返回值：匹配行数，打开失败返回 0。
 */
static int count_lines_with(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int count = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            ++count;
        }
    }
    fclose(file);
    return count;
}

/*
 * 读取 FRD 文件中最后一次出现的指定节点结果块。
 * path：文件路径；block：块名（如 STRESS、TOSTRAIN、ROT）；model：模型；
 * components：块分量数；values：输出 node_count*components 数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_frd_last_block(const char *path, const char *block,
                               const CcxModel *model, int components,
                               double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;
    size_t i;

    if (file == NULL) {
        return 0;
    }
    memset(values, 0,
           (size_t)model->node_count * (size_t)components * sizeof(*values));
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
                found = 1;
                memset(values, 0,
                       (size_t)model->node_count * (size_t)components *
                           sizeof(*values));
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
            long node_id = strtol(line + 3, NULL, 10);
            int index = -1;
            int c;
            for (i = 0; i < (size_t)model->node_count; ++i) {
                if (model->nodes[i].id == (ccx_int)node_id) {
                    index = (int)i;
                    break;
                }
            }
            if (index < 0) {
                continue;
            }
            for (c = 0; c < components; ++c) {
                char field[16];
                memcpy(field, line + 13 + 12 * c, 12);
                field[12] = '\0';
                values[(size_t)index * (size_t)components + (size_t)c] =
                    strtod(field, NULL);
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 DAT 文件中最后一次出现的指定单元积分点结果块中的一行。
 * path：文件路径；needle：块标题片段；element_id：单元号；point：从 1 开始的
 * 积分点号；components：数值分量数（支持 1 到 6）；values：输出数值数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_dat_last_element_row(const char *path, const char *needle,
                                     int element_id, int point,
                                     int components, double *values)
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
            long long element;
            int pnt;
            double data[6];
            int parsed;

            memset(data, 0, sizeof(data));
            if (components == 6) {
                parsed = sscanf(line,
                                "%lld %d %lf %lf %lf %lf %lf %lf",
                                &element, &pnt, &data[0], &data[1], &data[2],
                                &data[3], &data[4], &data[5]);
            } else if (components == 1) {
                parsed = sscanf(line, "%lld %d %lf", &element, &pnt,
                                &data[0]);
            } else {
                parsed = 0;
            }
            if (parsed == 2 + components &&
                element == (long long)element_id && pnt == point) {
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
 * 读取 DAT 文件中最后一次出现的指定节点结果块。
 * path：文件路径；needle：块标题片段；model：模型；components：分量数（1 或 3）；
 * values：输出 node_count*components 数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_dat_last_nodal_block(const char *path, const char *needle,
                                     const CcxModel *model, int components,
                                     double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;
    size_t i;

    if (file == NULL) {
        return 0;
    }
    memset(values, 0,
           (size_t)model->node_count * (size_t)components * sizeof(*values));
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            in_block = 1;
            found = 1;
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
            long long node_id;
            double data[3];
            int parsed;

            memset(data, 0, sizeof(data));
            if (components == 3) {
                parsed = sscanf(line, "%lld %lf %lf %lf", &node_id, &data[0],
                                &data[1], &data[2]);
            } else if (components == 1) {
                parsed = sscanf(line, "%lld %lf", &node_id, &data[0]);
            } else {
                parsed = 0;
            }
            if (parsed == 1 + components) {
                for (i = 0; i < (size_t)model->node_count; ++i) {
                    int c;
                    if (model->nodes[i].id != (ccx_int)node_id) {
                        continue;
                    }
                    for (c = 0; c < components; ++c) {
                        values[i * (size_t)components + (size_t)c] = data[c];
                    }
                }
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 DAT 文件中最后一次出现的离心力块中指定单元所在行的 ω²。
 * path：文件路径；element_id：单元号；omega：输出 ω²。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_dat_last_centrifugal(const char *path, int element_id,
                                     double *omega)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "centrifugal force(element,omega square)") != NULL) {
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
            long long element;
            double value;

            if (sscanf(line, "%lld %lf", &element, &value) == 2 &&
                element == (long long)element_id) {
                *omega = value;
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 生成与给定模型节点和自由度对应的全约束静力输入文本。
 * buffer：输出文本；size：缓冲区大小；prefix：网格、材料和截面定义；
 * model：模型；global_u：长度 6*node_count 的整体位移；active_dofs：活动自由度
 * 数组（1 到 6）；active_count：活动自由度数量。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_prescribed_static_text(char *buffer, size_t size,
                                        const char *prefix,
                                        const CcxModel *model,
                                        const double *global_u,
                                        const int *active_dofs,
                                        int active_count)
{
    size_t used = 0;
    size_t i;
    int j;

    if (!append_format(buffer, size, &used, "%s*BOUNDARY\n", prefix)) {
        return 0;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < active_count; ++j) {
            int dof = active_dofs[j];
            if (!append_format(buffer, size, &used, "%" PRId64 ",%d,%d,%.17g\n",
                               model->nodes[i].id, dof, dof,
                               global_u[i * 6 + (size_t)(dof - 1)])) {
                return 0;
            }
        }
    }
    return append_format(buffer, size, &used,
                         "*STEP\n*STATIC\n*END STEP\n");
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
 * 对同一模型分别运行静力与隐式动力离心载荷分析步，并比较全部节点的
 * 反力和反力矩。total_force/total_moment 为动力结果反力/反力矩总和，
 * 允许传 NULL。tolerance 为相对比较容差（以 1 为下限）。
 */
static void compare_centrifugal_static_dynamic(const char *name,
                                               const char *prefix,
                                               const char *static_step,
                                               const char *dynamic_step,
                                               double tolerance,
                                               double total_force[3],
                                               double total_moment[3],
                                               const char *description)
{
    char text[8192];
    char file_name[256];
    CcxModel static_model;
    CcxModel dynamic_model;
    CcxAnalysisSpec static_spec;
    CcxAnalysisSpec dynamic_spec;
    CcxStaticResult static_result;
    CcxStaticResult dynamic_result;
    CcxError error;
    int status;
    int c;
    size_t i;

    snprintf(file_name, sizeof(file_name), "%s_static.inp", name);
    snprintf(text, sizeof(text), "%s%s", prefix, static_step);
    ccx_error_init(&error);
    ccx_model_init(&static_model);
    ccx_analysis_spec_init(&static_spec);
    ccx_static_result_init(&static_result);
    status = parse_dyn_case(file_name, text, &static_model, &static_spec,
                            &error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(&static_model, &static_spec,
                                    &static_result, &error);
    }
    DYN_REQUIRE(status == CCX_OK, error.message);

    snprintf(file_name, sizeof(file_name), "%s_dynamic.inp", name);
    snprintf(text, sizeof(text), "%s%s", prefix, dynamic_step);
    ccx_error_init(&error);
    ccx_model_init(&dynamic_model);
    ccx_analysis_spec_init(&dynamic_spec);
    ccx_static_result_init(&dynamic_result);
    status = parse_dyn_case(file_name, text, &dynamic_model, &dynamic_spec,
                            &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&dynamic_model, &dynamic_spec,
                                     &dynamic_result, &error);
    }
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(dynamic_result.is_dynamic == 1 &&
                  static_model.node_count == dynamic_model.node_count,
              "离心载荷静力/动力比较模型的节点数量应一致");
    for (i = 0; i < (size_t)static_model.node_count * 3; ++i) {
        double scale = fmax(1.0, fabs(static_result.reactions[i]));
        double moment_scale =
            fmax(1.0, fabs(static_result.reaction_moments[i]));

        DYN_CHECK(fabs(static_result.reactions[i] -
                       dynamic_result.reactions[i]) <=
                      tolerance * scale,
                  description);
        DYN_CHECK(fabs(static_result.reaction_moments[i] -
                       dynamic_result.reaction_moments[i]) <=
                      tolerance * moment_scale,
                  description);
    }
    if (total_force != NULL) {
        for (c = 0; c < 3; ++c) {
            total_force[c] = 0.0;
        }
        for (i = 0; i < (size_t)dynamic_model.node_count; ++i) {
            for (c = 0; c < 3; ++c) {
                total_force[c] +=
                    dynamic_result.reactions[i * 3 + (size_t)c];
            }
        }
    }
    if (total_moment != NULL) {
        for (c = 0; c < 3; ++c) {
            total_moment[c] = 0.0;
        }
        for (i = 0; i < (size_t)dynamic_model.node_count; ++i) {
            const double *r = dynamic_model.nodes[i].xyz;
            const double *f = &dynamic_result.reactions[i * 3];

            total_moment[0] +=
                dynamic_result.reaction_moments[i * 3] +
                r[1] * f[2] - r[2] * f[1];
            total_moment[1] +=
                dynamic_result.reaction_moments[i * 3 + 1] +
                r[2] * f[0] - r[0] * f[2];
            total_moment[2] +=
                dynamic_result.reaction_moments[i * 3 + 2] +
                r[0] * f[1] - r[1] * f[0];
        }
    }
    ccx_static_result_free(&static_result);
    ccx_static_result_free(&dynamic_result);
    ccx_analysis_spec_free(&static_spec);
    ccx_analysis_spec_free(&dynamic_spec);
    ccx_model_free(&static_model);
    ccx_model_free(&dynamic_model);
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
 * 检查动力分析步中的 *DLOAD CENTRIF 解析、振幅关联、显式步正例以及
 * 轴/ω²/密度/函数类别等既有错误边界和动力材料/几何组合拒绝。
 */
static void test_dynamics_centrifugal_parser(void)
{
    static const char *const plane_bad_axis =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,1.,0.,0.\n*END STEP\n";
    static const char *const cax_bad_axis =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_bad_center =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.5,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const spring_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=E1\n1,1,2\n"
        "*SPRING,ELSET=E1\n10.\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const dashpot_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=E1\n1,1,2\n"
        "*DASHPOT,ELSET=E1\n0.5\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const plastic_input =
        "*NODE\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*PLASTIC\n300.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const nonzero_boundary_input =
        "*NODE\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n2,1,1,0.1\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
        "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.01,0.1\n"
                    "*DLOAD\n"
                    "E1,CENTRIF,2.,0.1,0.2,0.3,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造隐式动力 CENTRIF 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_implicit.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "隐式动力步 CENTRIF 应解析成功");
    DYN_CHECK(spec.has_dynamic && model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF &&
                  model.dloads[0].element_index == 0,
              "隐式动力步应生成一个 CENTRIF 分布载荷记录");
    DYN_CHECK(fabs(model.dloads[0].omega_squared - 2.0) < 1.0e-14,
              "动力 CENTRIF 应保存 ω²");
    DYN_CHECK(fabs(model.dloads[0].center[0] - 0.1) < 1.0e-14 &&
                  fabs(model.dloads[0].center[1] - 0.2) < 1.0e-14 &&
                  fabs(model.dloads[0].center[2] - 0.3) < 1.0e-14,
              "动力 CENTRIF 应保存轴上参考点");
    DYN_CHECK(fabs(model.dloads[0].axis[0]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[1]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[2] - 1.0) < 1.0e-14 &&
                  model.dloads[0].amplitude_index == -1,
              "动力 CENTRIF 轴向应归一化且无振幅时振幅索引为 -1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*AMPLITUDE,NAME=A1\n0.,0.5\n1.,0.5\n",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.01,0.1\n"
                    "*DLOAD,AMPLITUDE=A1\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造动力 CENTRIF 振幅解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_amplitude.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "动力步带 *AMPLITUDE 的 CENTRIF 应解析成功");
    DYN_CHECK(model.dload_count == 1 &&
                  model.dloads[0].amplitude_index == 0,
              "动力 CENTRIF 应关联 *DLOAD,AMPLITUDE 曲线");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP,INC=20\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.001,0.01\n"
                    "*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*END STEP\n"),
                "构造显式动力 CENTRIF 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_centrif_explicit.inp", text, &model,
                               &spec, &error) == CCX_OK,
                "显式动力步 CENTRIF 应解析成功");
    DYN_CHECK(spec.dynamic_explicit && model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF,
              "显式动力步应记录 CENTRIF 与显式标志");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,0.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力 ω² 为零输入失败");
    expect_parse_error("dyn_centrif_zero_omega.inp", text, "ω²",
                       "动力 CENTRIF 的 ω² 为零应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,-2.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力负 ω² 输入失败");
    expect_parse_error("dyn_centrif_negative_omega.inp", text, "ω²",
                       "动力 CENTRIF 的 ω² 为负应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,0.\n*END STEP\n"),
                "构造动力零轴向输入失败");
    expect_parse_error("dyn_centrif_zero_axis.inp", text, "轴向",
                       "动力 CENTRIF 轴向为零应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.\n*END STEP\n"),
                "构造动力 CENTRIF 缺字段输入失败");
    expect_parse_error("dyn_centrif_short.inp", text, "9",
                       "动力 CENTRIF 字段不足应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "E1,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力重复 CENTRIF 输入失败");
    expect_parse_error("dyn_centrif_duplicate.inp", text, "多个",
                       "动力步同一单元重复 CENTRIF 应明确报错");
    expect_parse_error("dyn_centrif_plane_axis.inp", plane_bad_axis, "平面",
                       "动力平面单元 CENTRIF 轴不平行 z 应明确报错");
    expect_parse_error("dyn_centrif_cax_axis.inp", cax_bad_axis, "y 轴",
                       "动力轴对称单元 CENTRIF 轴不平行 y 应明确报错");
    expect_parse_error("dyn_centrif_cax_center.inp", cax_bad_center, "r=0",
                       "动力轴对称单元 CENTRIF 轴上点 x 非零应明确报错");
    expect_parse_error("dyn_centrif_spring.inp", spring_input, "只作用于",
                       "动力弹簧单元 CENTRIF 应明确报错");
    expect_parse_error("dyn_centrif_dashpot.inp", dashpot_input, "只作用于",
                       "动力阻尼器单元 CENTRIF 应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n"
                    "*EL FILE\nCENT\n*END STEP\n"),
                "构造动力 EL FILE CENT 拒绝输入失败");
    expect_parse_error("dyn_centrif_el_file_cent.inp", text, "CENT",
                       "动力 *EL FILE,CENT 应明确报错");
    status = run_dyn_case("dyn_centrif_plastic.inp", plastic_input, &model,
                          &spec, &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "PLASTIC") != NULL,
              "动力 CENTRIF 与 *PLASTIC 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP,NLGEOM\n*DYNAMIC\n0.001,0.01\n*DLOAD\n"
                    "E1,CENTRIF,2.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                "构造动力 CENTRIF 与 NLGEOM 组合输入失败");
    status = run_dyn_case("dyn_centrif_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
              "动力 CENTRIF 与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = run_dyn_case("dyn_centrif_nonzero_bc.inp",
                          nonzero_boundary_input, &model, &spec, &result,
                          &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "非零") != NULL,
              "动力 CENTRIF 与非零指定位移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力步 *DLOAD CENTRIF 的单自由度桁架解析响应：
 * 常值阶跃隐式响应（位移、速度、反力、应变能）、振幅斜坡与等价集中力
 * 一致性、初始条件叠加、阻尼一致性、静力预载后自由振动、显式等价性
 * 以及显式首步初始加速度。
 */
static void test_dynamics_centrifugal_truss_response(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const constant_step =
        "*STEP\n"
        "*DYNAMIC,ALPHA=0.\n"
        "0.001,0.05\n"
        "*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT\n"
        "U,V,RF\n"
        "*EL FILE\n"
        "ENER\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxModel reference_model;
    CcxAnalysisSpec reference_spec;
    CcxError error;
    double omega = sqrt(375.0);
    double time = 0.05;
    double static_u = 0.016;
    double analytic_u;
    double analytic_v;
    double cos_phase;
    double ramp_u;
    double ramp_v;
    double constant_u;
    double max_diff;
    double energy_sum;
    int status;
    ccx_int last;

    snprintf(text, sizeof(text), "%s%s", base, constant_step);
    status = run_dyn_case("dyn_centrif_truss_implicit.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    cos_phase = cos(omega * time);
    analytic_u = static_u * (1.0 - cos_phase);
    analytic_v = static_u * omega * sin(omega * time);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.dynamic_increment_count == 50 &&
                  result.dynamic_output_count == 50,
              "离心常值桁架隐式动力应完成 50 个增量并保存快照");
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "离心常值阶跃位移应与 ρω²L³/(3E)(1-cos ωt) 一致");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <= 5.0e-3 * fabs(analytic_v),
              "离心常值阶跃末态速度应与解析速度一致");
    DYN_CHECK(fabs(result.reactions[0] + 6.0 * (1.0 - cos_phase)) <=
                  2.0e-3 * fabs(6.0 * (1.0 - cos_phase)),
              "离心常值阶跃固定端反力应等于一致质量惯性项与外力之差");
    DYN_CHECK(result.dynamic_energies != NULL,
              "动力离心算例请求 *EL FILE,ENER 后应保存应变能");
    if (result.dynamic_energies != NULL) {
        energy_sum = result.dynamic_energies[
                         (size_t)last * (size_t)model.node_count] +
                     result.dynamic_energies[
                         (size_t)last * (size_t)model.node_count + 1];
        DYN_CHECK(fabs(energy_sum -
                       0.5 * 250.0 * result.displacements[3] *
                           result.displacements[3]) <=
                      1.0e-8 * fmax(1.0, energy_sum),
                  "离心动力应变能应等于 0.5*u^T*K*u");
    }
    constant_u = result.displacements[3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 振幅斜坡：与同幅值、同曲线的等价节点集中力响应一致。 */
    snprintf(text, sizeof(text),
             "%s*AMPLITUDE,NAME=RAMP\n0.,0.\n0.05,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
             "*DLOAD,AMPLITUDE=RAMP\n"
             "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_ramp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ramp_u = result.displacements[3];
    ramp_v = result.dynamic_velocities[
        (size_t)(result.dynamic_output_count - 1) * 12 + 6];
    DYN_CHECK(fabs(ramp_u - constant_u) > 1.0e-5,
              "振幅斜坡离心响应应不同于常值阶跃响应");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*AMPLITUDE,NAME=RAMP\n0.,0.\n0.05,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
             "*CLOAD,AMPLITUDE=RAMP\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_ramp_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = reference.dynamic_output_count - 1;
    DYN_CHECK(fabs(reference.displacements[3] - ramp_u) < 1.0e-10 &&
                  fabs(reference.dynamic_velocities[
                          (size_t)last * 12 + 6] - ramp_v) < 1.0e-10,
              "振幅斜坡离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);

    /* 初始位移和初始速度叠加。 */
    snprintf(text, sizeof(text),
             "%s*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n2,1,0.1\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_initial.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = static_u * (1.0 - cos_phase) + 0.1 * cos_phase +
                 sin(omega * time) / omega;
    analytic_v = static_u * omega * sin(omega * time) -
                 0.1 * omega * sin(omega * time) + cos(omega * time);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "离心载荷与初始位移/速度叠加位移应与解析解一致");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <= 2.0e-3 * fabs(analytic_v),
              "离心载荷与初始位移/速度叠加速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* Rayleigh 质量阻尼与初始条件下与等价节点集中力响应一致。 */
    snprintf(text, sizeof(text),
             "%s*DAMPING,ALPHA=2.\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,0.5\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_damped.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    max_diff = fabs(result.displacements[3]);
    snprintf(text, sizeof(text),
             "%s*DAMPING,ALPHA=2.\n"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,0.5\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
             "*CLOAD\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_damped_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(max_diff > 1.0e-6 &&
                  fabs(result.displacements[3] -
                       reference.displacements[3]) < 1.0e-10,
              "阻尼离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力离心预载后接动力自由振动：初始位移为静力解 0.016。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n"
             "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_preload.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = result.dynamic_output_count - 1;
    DYN_CHECK(spec.has_preload && spec.preload_dload_count == 1 &&
                  fabs(result.displacements[3] -
                       static_u * cos(omega * time)) <=
                      5.0e-4 * static_u,
              "静力离心预载后动力自由振动应始于静力位移 0.016");
    DYN_CHECK(fabs(result.dynamic_velocities[
                      (size_t)last * (size_t)model.node_count * 6 + 6] +
                  static_u * omega * sin(omega * time)) <=
                  2.0e-3 * fabs(static_u * omega * sin(omega * time)),
              "静力离心预载后动力末态速度应与解析自由振动一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式常值离心与等价节点集中力一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0005,0.02\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n",
             base);
    status = run_dyn_case("dyn_centrif_truss_explicit.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && result.dynamic_increment_count == 40 &&
                  fabs(result.displacements[3]) > 1.0e-5,
              "显式离心常值响应应完成 40 个增量且位移非零");
    max_diff = result.displacements[3];
    snprintf(text, sizeof(text),
             "%s*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0005,0.02\n"
             "*CLOAD\n2,1,4.\n*END STEP\n",
             base);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_centrif_truss_explicit_cload.inp", text,
                          &reference_model, &reference_spec, &reference,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    last = reference.dynamic_output_count - 1;
    DYN_CHECK(fabs(reference.displacements[3] - max_diff) < 1.0e-10 &&
                  fabs(reference.dynamic_velocities[
                          (size_t)last * 12 + 6]) > 1.0e-5,
              "显式离心响应应与等价节点集中力响应一致");
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&reference_model);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 极小刚度显式单步：首步位移验证初始加速度由离心载荷与一致质量给出。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1.e-6,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.001\n"
             "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
             "*END STEP\n");
    status = run_dyn_case("dyn_centrif_truss_explicit_a0.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 1 &&
                  fabs(result.displacements[3] - 3.0e-6) <=
                      1.0e-3 * 3.0e-6,
              "显式离心首步位移应为 0.5*h^2*F/M，验证初始加速度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力 CENTRIF 在实体（C3D8/C3D8R）、轴对称（CAX4/CAX4R）、
 * 偏移梁（B32）和偏移壳（S4）中的等效节点载荷与静力装配一致，
 * 并核对解析合力与偏移力矩。
 */
static void test_dynamics_centrifugal_element_loads(void)
{
    static const char *const solid_prefix_format =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nNALL,1,2\n"
        "2,3,3\n3,3,3\n4,3,3\n5,3,3\n6,3,3\n7,3,3\n8,3,3\n";
    static const char *const cax_prefix_format =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,1,1\n2,2,2\n3,2,2\n4,2,2\n";
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
        "OFFSET1=0.25,OFFSET2=0.1\n"
        "0.1,0.2\n0.,0.,-1.\n"
        "*BOUNDARY\n1,1,2\n1,4,6\n2,1,6\n3,1,6\n";
    static const char *const shell_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25\n0.1\n"
        "*BOUNDARY\n1,1,2\n1,4,6\n2,1,6\n3,1,6\n4,1,6\n";
    static const char *const solid_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const solid_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const cax_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const beam_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const beam_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const shell_static_step =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const shell_dynamic_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char prefix[4096];
    double force[3];
    double moment[3];
    double r_perp;
    double beam_force;
    double shell_e = 0.25 * 0.1;

    snprintf(prefix, sizeof(prefix), solid_prefix_format, "C3D8");
    compare_centrifugal_static_dynamic("dyn_centrif_c3d8", prefix,
                                        solid_static_step,
                                        solid_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "C3D8 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 3.0) < 1.0e-8 &&
                  fabs(force[1] + 3.0) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8,
              "C3D8 离心合力应为 ρω²V(xc,yc,0)=(-3,-3,0) 的反力");

    snprintf(prefix, sizeof(prefix), solid_prefix_format, "C3D8R");
    compare_centrifugal_static_dynamic("dyn_centrif_c3d8r", prefix,
                                        solid_static_step,
                                        solid_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "C3D8R 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 3.0) < 1.0e-8 &&
                  fabs(force[1] + 3.0) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8,
              "C3D8R 离心合力应与解析体力合力一致");

    snprintf(prefix, sizeof(prefix), cax_prefix_format, "CAX4");
    compare_centrifugal_static_dynamic("dyn_centrif_cax4", prefix,
                                        cax_static_step, cax_dynamic_step,
                                        1.0e-9, force, moment,
                                        "CAX4 动力离心节点力应与静力一致");
    DYN_CHECK(fabs(force[0] + 28.0 * 3.14159265358979323846) < 1.0e-8 &&
                  fabs(force[1]) < 1.0e-8,
              "CAX4 离心径向合力应为 2πρω²∫r²drdz=28π 的反力");

    snprintf(prefix, sizeof(prefix), cax_prefix_format, "CAX4R");
    compare_centrifugal_static_dynamic("dyn_centrif_cax4r", prefix,
                                        cax_static_step, cax_dynamic_step,
                                        1.0e-9, force, moment,
                                        "CAX4R 动力离心节点力应与静力一致");
    DYN_CHECK(fabs(force[0] + 28.0 * 3.14159265358979323846) < 1.0e-8 &&
                  fabs(force[1]) < 1.0e-8,
              "CAX4R 离心径向合力应与解析体力合力一致");

    compare_centrifugal_static_dynamic("dyn_centrif_b32_offset", beam_prefix,
                                        beam_static_step, beam_dynamic_step,
                                        1.0e-9, force, moment,
                                        "偏移 B32 动力离心节点力/力矩应与静力一致");
    r_perp = sqrt(0.025 * 0.025 + 0.02 * 0.02);
    beam_force = 2.0 * 0.1 * 0.2 * 2.0 * 3.0 * r_perp;
    DYN_CHECK(fabs(force[0] + 0.24) < 1.0e-8 &&
                  fabs(force[1] - 0.0048) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8 &&
                  fabs(moment[0] + 0.00012) < 1.0e-8 &&
                  fabs(moment[1] + 0.006) < 1.0e-8 &&
                  fabs(moment[2]) < 1.0e-8 &&
                  fabs(beam_force - 0.08 * 3.0 * r_perp) < 1.0e-12,
              "偏移 B32 离心合力与力矩应由重心偏移半径解析确定");

    compare_centrifugal_static_dynamic("dyn_centrif_s4_offset", shell_prefix,
                                        shell_static_step,
                                        shell_dynamic_step, 1.0e-9, force,
                                        moment,
                                        "偏移 S4 动力离心节点力/力矩应与静力一致");
    DYN_CHECK(fabs(force[0] + 0.3) < 1.0e-8 &&
                  fabs(force[1] + 0.3) < 1.0e-8 &&
                  fabs(force[2]) < 1.0e-8 &&
                  fabs(moment[0] - shell_e * 0.3) < 1.0e-8 &&
                  fabs(moment[1] + shell_e * 0.3) < 1.0e-8 &&
                  fabs(moment[2]) < 1.0e-8,
              "偏移 S4 离心合力与偏移力矩应与解析值一致");
}

/*
 * 检查动力 *EL PRINT,CENT 的 DAT 输出块、频率和输入 ω² 值（不按时间/振幅
 * 缩放），并验证 CENTRIF 动力步与 S/E/ROT/NT/ENER 输出路径兼容。
 */
static void test_dynamics_centrifugal_output(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*DLOAD\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE FILE\nU,V,ROT,NT,RF\n"
        "*NODE PRINT\nU,V,ROT,NT,RF\n"
        "*EL FILE\nS,E,ENER\n"
        "*EL PRINT\nS,E,CENT\n*END STEP\n";
    static const char *const amplitude_prefix =
        "*AMPLITUDE,NAME=HALF\n0.,0.5\n1.,0.5\n";
    static const char *const amplitude_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*DLOAD,AMPLITUDE=HALF\nEALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT\nU\n*EL PRINT\nCENT\n*END STEP\n";
    char text[8192];
    char base_name[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega_input = 0.0;
    double omega_half = 0.0;
    double dat_values[6];
    double omega = sqrt(375.0);
    double analytic_u = 0.016 * (1.0 - cos(omega * 0.02));
    double analytic_strain = analytic_u / 2.0;
    double analytic_stress = 1000.0 * analytic_strain;
    double amplitude_displacement;
    double constant_displacement;
    ccx_int last;
    int status;

    snprintf(text, sizeof(text), "%s%s", base, step);
    status = run_dyn_case("dyn_centrif_output.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.el_print_cent == 1 && spec.el_print_s &&
                  spec.el_print_e && spec.el_file_s && spec.el_file_e &&
                  spec.el_file_ener && spec.node_print_u &&
                  spec.node_print_v && spec.node_print_rf &&
                  spec.node_print_rot && spec.node_print_nt,
              "动力 CENTRIF 步应登记 CENT 与 S/E/ROT/NT/ENER 输出");
    constant_displacement = result.displacements[3];
    DYN_CHECK(fabs(constant_displacement - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "动力 CENT 输出算例位移应与解析解一致");
    snprintf(base_name, sizeof(base_name), "%s/dyn_centrif_output",
             g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_name);
    DYN_CHECK(count_lines_with(dat_path,
                               "centrifugal force(element,omega square)") ==
                  20,
              "动力 *EL PRINT,CENT 应按每个快照写出 20 个离心力块");
    DYN_REQUIRE(read_dat_last_centrifugal(dat_path, 1, &omega_input),
                "动力 DAT 应包含单元离心力行");
    DYN_CHECK(fabs(omega_input - 3.0) < 1.0e-12,
              "动力 DAT 离心力应输出输入 ω²=3 而不按振幅缩放");
    DYN_CHECK(file_contains(dat_path, "strains (elem") &&
                  file_contains(dat_path, "stresses (elem") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)") &&
                  file_contains(dat_path, "rotations (rotx,roty,rotz)") &&
                  file_contains(dat_path, "temperatures for set"),
              "动力 CENTRIF DAT 应包含 S/E/速度/反力/ROT/NT 块");
    DYN_CHECK(file_contains(frd_path, "DISP") &&
                  file_contains(frd_path, "VELO") &&
                  file_contains(frd_path, "FORC") &&
                  file_contains(frd_path, "STRESS") &&
                  file_contains(frd_path, "TOSTRAIN") &&
                  file_contains(frd_path, "ROT") &&
                  file_contains(frd_path, "NDTEMP") &&
                  file_contains(frd_path, "ENER"),
              "动力 CENTRIF FRD 应包含位移/速度/力/应力/应变/ROT/NT/能量块");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "动力 CENTRIF DAT 应包含单元应力行");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 CENTRIF 单元应力应与快照位移解析值一致");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "动力 CENTRIF DAT 应包含单元应变行");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 CENTRIF 单元应变应与快照位移解析值一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(result.dynamic_energies != NULL &&
                  result.dynamic_energies[
                      (size_t)last * (size_t)model.node_count] +
                          result.dynamic_energies[
                              (size_t)last * (size_t)model.node_count + 1] >
                      0.0,
              "动力 CENTRIF 能量输出应为正应变能");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", base, amplitude_prefix,
             amplitude_step);
    status = run_dyn_case("dyn_centrif_output_amplitude.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    amplitude_displacement = result.displacements[3];
    DYN_CHECK(fabs(amplitude_displacement -
                   0.5 * constant_displacement) <=
                  1.0e-8 * fabs(constant_displacement),
              "振幅 0.5 的离心位移应等于常值结果的一半");
    snprintf(base_name, sizeof(base_name),
             "%s/dyn_centrif_output_amplitude", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    DYN_REQUIRE(read_dat_last_centrifugal(dat_path, 1, &omega_half),
                "振幅步 DAT 应包含单元离心力行");
    DYN_CHECK(fabs(omega_half - 3.0) < 1.0e-12 &&
                  count_lines_with(dat_path,
                                   "centrifugal force(element") == 20,
              "振幅步离心力输出仍为输入 ω² 且按快照频率输出");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力步中 *DSLOAD 压力的常值路径、振幅路径以及与 DLOAD 的一致性。
 */
static void test_dynamics_dsload_pressure(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n";
    static const char *const constant_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.0025,0.05\n"
        "*DSLOAD\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const dload_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.0025,0.05\n"
        "*DLOAD\n1,P2,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const amplitude_prefix =
        "*AMPLITUDE,NAME=HALF\n0.,0.5\n1.,0.5\n";
    static const char *const amplitude_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.0025,0.05\n"
        "*DSLOAD,AMPLITUDE=HALF\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double constant_displacement;
    double max_ratio_diff = 0.0;
    int i;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                         constant_step) < (int)sizeof(text),
                "构造 DSLOAD 常值动力输入失败");
    status = run_dyn_case("dyn_dsload_constant.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.dynamic_increment_count == 20,
              "DSLOAD 常值动力应完成 20 个增量");
    constant_displacement = result.displacements[4 * 3 + 2];
    DYN_CHECK(fabs(constant_displacement) > 1.0e-8,
              "DSLOAD 常值压力动力位移不应为零");

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix, dload_step) <
                    (int)sizeof(text),
                "构造等价 DLOAD 动力输入失败");
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_dyn_case("dyn_dload_constant.inp", text, &reference_model,
                          &reference_spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        if (diff > max_ratio_diff) {
            max_ratio_diff = diff;
        }
    }
    for (i = 0; i < model.node_count * 6; ++i) {
        double diff_v = fabs(result.dynamic_velocities[
                                 (size_t)(result.dynamic_output_count - 1) *
                                     (size_t)model.node_count * 6 +
                                 (size_t)i] -
                             reference.dynamic_velocities[
                                 (size_t)(reference.dynamic_output_count - 1) *
                                     (size_t)model.node_count * 6 +
                                 (size_t)i]);
        if (diff_v > max_ratio_diff) {
            max_ratio_diff = diff_v;
        }
    }
    DYN_CHECK(max_ratio_diff < 1.0e-10,
              "DSLOAD 常值压力动力结果应与等价 DLOAD P2 一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", prefix,
                         amplitude_prefix, amplitude_step) <
                    (int)sizeof(text),
                "构造 DSLOAD 振幅动力输入失败");
    status = run_dyn_case("dyn_dsload_amplitude.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(result.displacements[4 * 3 + 2] -
                   0.5 * constant_displacement) <=
                  1.0e-9 * fabs(constant_displacement),
              "DSLOAD 常值振幅 0.5 动力位移应等于常值载荷结果的一半");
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
 * 检查动力分析中新增输出分量的解析、动态限制和非法分量拒绝。
 */
static void test_dynamic_output_parser_errors(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE\n"
                    "U,ROT,NT,V\n"
                    "*EL FILE\n"
                    "S,E,PEEQ\n"
                    "*NODE PRINT\n"
                    "U,ROT,NT,V\n"
                    "*EL PRINT\n"
                    "S,E,PEEQ\n"
                    "*END STEP\n"),
                "构造动力 S/E/ROT/NT/PEEQ 输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_output_valid.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "动力 S/E/ROT/NT/PEEQ 输出应解析成功");
    DYN_CHECK(spec.node_file_rot && spec.node_print_rot &&
                  spec.el_file_s && spec.el_file_e && spec.el_print_s &&
                  spec.el_print_e && spec.node_file_nt && spec.node_print_nt &&
                  spec.el_file_peeq && spec.el_print_peeq,
              "应登记动力 ROT、NT、S、E、PEEQ 输出请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL FILE\nSDV\n*END STEP\n"),
                "构造动力 EL FILE SDV 拒绝输入失败");
    expect_parse_error("dyn_err_el_file_sdv.inp", text, "SDV",
                       "*EL FILE SDV 应明确报错");

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL FILE\nCENT\n*END STEP\n"),
                "构造动力 EL FILE CENT 拒绝输入失败");
    expect_parse_error("dyn_err_el_file_cent.inp", text, "CENT",
                       "*EL FILE CENT 应明确报错");

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL PRINT\nCENT\n*END STEP\n"),
                "构造动力 EL PRINT CENT 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_el_print_cent.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "动力步 *EL PRINT,CENT 应解析成功");
    DYN_CHECK(spec.el_print_cent == 1,
              "动力步应登记 *EL PRINT,CENT 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查单自由度桁架隐式和显式动力算例的 S/E 输出解析值。
 */
static void test_dynamic_sdof_element_output(void)
{
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double time = 0.05;
    double analytic_u;
    double analytic_stress;
    double analytic_strain;
    double dat_values[6];
    double frd_stress[12];
    double frd_strain[12];
    double frd_rot[6];
    double dat_rot[6];
    int status;
    int c;
    int i;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE\n"
                    "U,ROT\n"
                    "*EL FILE\n"
                    "S,E\n"
                    "*NODE PRINT\n"
                    "U,ROT\n"
                    "*EL PRINT\n"
                    "S,E\n"
                    "*END STEP\n"),
                "构造隐式桁架 S/E 输出输入失败");
    status = run_dyn_case("dyn_sdof_se_implicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    omega = sqrt(1000.0);
    analytic_u = (1.0 - cos(omega * time)) / 1000.0;
    analytic_strain = analytic_u;
    analytic_stress = 1000.0 * analytic_u;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "隐式桁架末态位移应与解析解一致");
    snprintf(base, sizeof(base), "%s/dyn_sdof_se_implicit", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz)"),
              "动力 DAT 应包含节点转角块");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "动力 DAT 应包含单元应力块");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 DAT 应力应与解析应力一致");
    for (c = 1; c < 6; ++c) {
        DYN_CHECK(fabs(dat_values[c]) < 1.0e-6,
                  "动力 DAT 桁架应力非轴向分量应为零");
    }
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "动力 DAT 应包含单元应变块");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 DAT 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "STRESS", &model, 6,
                                    frd_stress),
                "动力 FRD 应包含应力块");
    DYN_CHECK(fabs(frd_stress[1 * 6 + 0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 FRD 应力应与解析应力一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "TOSTRAIN", &model, 6,
                                    frd_strain),
                "动力 FRD 应包含应变块");
    DYN_CHECK(fabs(frd_strain[1 * 6 + 0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 FRD 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ROT", &model, 3, frd_rot),
                "动力 FRD 应包含转角块");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "rotations (rotx",
                                          &model, 3, dat_rot),
                "动力 DAT 应包含转角数据块");
    for (i = 0; i < model.node_count; ++i) {
        for (c = 0; c < 3; ++c) {
            DYN_CHECK(fabs(frd_rot[i * 3 + c]) < 1.0e-6 &&
                          fabs(dat_rot[i * 3 + c]) < 1.0e-6,
                      "桁架动力转角应为零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n",
                    "*STEP,INC=100\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.0025,0.05\n"
                    "*NODE PRINT\n"
                    "U,ROT\n"
                    "*EL PRINT\n"
                    "S,E\n"
                    "*NODE FILE\n"
                    "U,ROT\n"
                    "*EL FILE\n"
                    "S,E\n"
                    "*END STEP\n"),
                "构造显式桁架 S/E 输出输入失败");
    status = run_dyn_case("dyn_sdof_se_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    omega = sqrt(1000.0 / 1.5);
    analytic_u = sin(omega * time) / omega;
    analytic_strain = analytic_u;
    analytic_stress = 1000.0 * analytic_u;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  3.0e-3 * fabs(analytic_u),
              "显式桁架末态位移应与解析解一致");
    snprintf(base, sizeof(base), "%s/dyn_sdof_se_explicit", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "显式动力 DAT 应包含应力块");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  3.0e-3 * fabs(analytic_stress),
              "显式动力 DAT 应力应与解析应力一致");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "显式动力 DAT 应包含应变块");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  3.0e-3 * fabs(analytic_strain),
              "显式动力 DAT 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "STRESS", &model, 6,
                                    frd_stress),
                "显式动力 FRD 应包含应力块");
    DYN_CHECK(fabs(frd_stress[1 * 6 + 0] - analytic_stress) <=
                  3.0e-3 * fabs(analytic_stress),
              "显式动力 FRD 应力应与解析应力一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "TOSTRAIN", &model, 6,
                                    frd_strain),
                "显式动力 FRD 应包含应变块");
    DYN_CHECK(fabs(frd_strain[1 * 6 + 0] - analytic_strain) <=
                  3.0e-3 * fabs(analytic_strain),
              "显式动力 FRD 应变应与解析应变一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力 *EL PRINT 的 ELSET 过滤和块标题集合名。
 */
static void test_dynamic_element_print_filter(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.005\n"
        "*CLOAD\n3,1,1.\n"
        "*EL PRINT,ELSET=E1\nS,E\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double values[6];
    int status;

    status = run_dyn_case("dyn_el_print_elset.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/dyn_el_print_elset", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    DYN_CHECK(file_contains(dat_path,
                            "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
                            " for set E1 and time"),
              "动力单元应力块标题应使用 ELSET 名称");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, values),
                "动力 DAT 应包含集合内单元应力行");
    DYN_CHECK(fabs(values[0]) > 1.0e-8,
              "动力集合内单元应力应非零");
    DYN_CHECK(!read_dat_last_element_row(dat_path, "stresses (elem", 2, 1,
                                         6, values),
              "动力 DAT 不应包含 ELSET 外的单元应力行");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查实体、梁和壳动力快照的 S/E 与 ROT 输出和相同位移静力结果一致。
 */
static void test_dynamic_element_output_consistency(void)
{
    static const int solid_dofs[3] = {1, 2, 3};
    static const int six_dofs[6] = {1, 2, 3, 4, 5, 6};
    static const char *const solid_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
    static const char *const solid_fixed =
        "*BOUNDARY\n1,1,3\n4,1,3\n5,1,3\n8,1,3\n";
    static const char *const solid_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n"
        "2,1,0.25\n3,1,0.25\n6,1,0.25\n7,1,0.25\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n";
    static const char *const beam_fixed = "*BOUNDARY\n1,1,6\n";
    static const char *const beam_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n2,3,1.\n2,5,0.5\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    static const char *const shell_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n";
    static const char *const shell_fixed =
        "*BOUNDARY\n1,1,6\n4,1,6\n";
    static const char *const shell_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n3,1,1.\n2,3,0.5\n3,3,0.5\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    struct ElementCase {
        const char *name;
        const char *prefix;
        const char *fixed_boundary;
        const char *step;
        const int *active_dofs;
        int active_count;
    };
    static const struct ElementCase cases[3] = {
        {"dyn_solid_se", solid_prefix, solid_fixed, solid_step,
         solid_dofs, 3},
        {"dyn_beam_se", beam_prefix, beam_fixed, beam_step,
         six_dofs, 6},
        {"dyn_shell_se", shell_prefix, shell_fixed, shell_step,
         six_dofs, 6}
    };
    static const int frd_order[6] = {0, 1, 2, 3, 5, 4};
    size_t case_index;

    for (case_index = 0; case_index < 3; ++case_index) {
        const struct ElementCase *item = &cases[case_index];
        char dyn_text[16384];
        char static_text[16384];
        char dyn_name[128];
        char static_name[128];
        char dyn_base[1024];
        char static_base[1024];
        char dyn_dat[1100];
        char dyn_frd[1100];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxModel static_model;
        CcxAnalysisSpec static_spec;
        CcxStaticResult static_result;
        CcxStaticResult eval_result;
        CcxError error;
        ccx_int last;
        const double *u;
        double max_stress = 0.0;
        double max_eval_stress_diff = 0.0;
        double max_eval_strain_diff = 0.0;
        double max_eval_nodal_stress_diff = 0.0;
        double max_eval_nodal_strain_diff = 0.0;
        double max_dat_stress_diff = 0.0;
        double max_dat_strain_diff = 0.0;
        double max_frd_stress_diff = 0.0;
        double max_frd_strain_diff = 0.0;
        double max_dat_rot_diff = 0.0;
        double max_frd_rot_diff = 0.0;
        double scale = 1.0;
        double frd_stress[8 * 6];
        double frd_strain[8 * 6];
        double frd_rot[8 * 3];
        double dat_rot[8 * 3];
        double data[6];
        size_t i;
        int point;
        int c;
        int k;
        int status;

        snprintf(dyn_text, sizeof(dyn_text), "%s%s%s", item->prefix,
                 item->fixed_boundary, item->step);
        snprintf(dyn_name, sizeof(dyn_name), "%s.inp", item->name);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_dyn_case(dyn_name, dyn_text, &model, &spec, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.dynamic_output_count > 0,
                    "动力算例应生成输出快照");
        snprintf(dyn_base, sizeof(dyn_base), "%s/%s", g_dyn_workdir,
                 item->name);
        status = ccx_output_write_results(&model, &spec, &result, dyn_base,
                                          &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dyn_dat, sizeof(dyn_dat), "%s.dat", dyn_base);
        snprintf(dyn_frd, sizeof(dyn_frd), "%s.frd", dyn_base);
        last = result.dynamic_output_count - 1;
        u = &result.dynamic_displacements[
            (size_t)last * (size_t)model.node_count * 6];
        snprintf(static_name, sizeof(static_name), "%s_static.inp",
                 item->name);
        DYN_REQUIRE(build_prescribed_static_text(
                        static_text, sizeof(static_text), item->prefix, &model,
                        u, item->active_dofs, item->active_count),
                    "构造全约束静力输入失败");
        ccx_error_init(&error);
        ccx_model_init(&static_model);
        ccx_analysis_spec_init(&static_spec);
        ccx_static_result_init(&static_result);
        status = parse_dyn_case(static_name, static_text, &static_model,
                                &static_spec, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&static_model, &static_spec,
                                    &static_result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        static_spec.el_file_s = 1;
        static_spec.el_file_e = 1;
        static_spec.el_print_s = 1;
        static_spec.el_print_e = 1;
        static_spec.el_file_frequency = 1;
        static_spec.el_print_frequency = 1.0;
        snprintf(static_base, sizeof(static_base), "%s/%s_static",
                 g_dyn_workdir, item->name);
        status = ccx_output_write_results(&static_model, &static_spec,
                                          &static_result, static_base, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);

        ccx_static_result_init(&eval_result);
        status = ccx_analysis_evaluate_linear_results(&model, &spec, u,
                                                      &eval_result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < (size_t)model.element_count; ++i) {
            ccx_int offset = static_result.element_ip_offset[i];
            DYN_CHECK(eval_result.element_ip_count[i] ==
                          static_result.element_ip_count[i],
                      "动力快照与静力结果的积分点数应一致");
            for (point = 0; point < static_result.element_ip_count[i];
                 ++point) {
                for (c = 0; c < 6; ++c) {
                    double s_val = static_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double e_val = static_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff_s = fabs(eval_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c] -
                        s_val);
                    double diff_e = fabs(eval_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c] -
                        e_val);
                    if (diff_s > max_eval_stress_diff) {
                        max_eval_stress_diff = diff_s;
                    }
                    if (diff_e > max_eval_strain_diff) {
                        max_eval_strain_diff = diff_e;
                    }
                    if (fabs(s_val) > max_stress) {
                        max_stress = fabs(s_val);
                    }
                    if (fabs(e_val) > scale) {
                        scale = fabs(e_val);
                    }
                    if (fabs(s_val) > scale) {
                        scale = fabs(s_val);
                    }
                }
            }
        }
        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            double s_val = static_result.nodal_stress[i];
            double e_val = static_result.nodal_strain[i];
            double diff_s = fabs(eval_result.nodal_stress[i] - s_val);
            double diff_e = fabs(eval_result.nodal_strain[i] - e_val);
            if (diff_s > max_eval_nodal_stress_diff) {
                max_eval_nodal_stress_diff = diff_s;
            }
            if (diff_e > max_eval_nodal_strain_diff) {
                max_eval_nodal_strain_diff = diff_e;
            }
        }
        DYN_CHECK(max_stress > 1.0e-8,
                  "动力实体/梁/壳快照应输出非零应力");
        DYN_CHECK(max_eval_stress_diff <= 1.0e-9 * scale &&
                      max_eval_strain_diff <= 1.0e-9 * scale,
                  "动力快照积分点应力/应变应与同位移静力结果一致");
        DYN_CHECK(max_eval_nodal_stress_diff <= 1.0e-9 * scale &&
                      max_eval_nodal_strain_diff <= 1.0e-9 * scale,
                  "动力快照节点平均应力/应变应与同位移静力结果一致");

        for (i = 0; i < (size_t)model.element_count; ++i) {
            ccx_int offset = static_result.element_ip_offset[i];
            for (point = 0; point < static_result.element_ip_count[i];
                 ++point) {
                DYN_REQUIRE(read_dat_last_element_row(
                                dyn_dat, "stresses (elem",
                                (int)model.elements[i].id, point + 1, 6, data),
                            "动力 DAT 应包含快照应力行");
                for (c = 0; c < 6; ++c) {
                    double ref = static_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff = fabs(data[c] - ref);
                    if (diff > max_dat_stress_diff) {
                        max_dat_stress_diff = diff;
                    }
                }
                DYN_REQUIRE(read_dat_last_element_row(
                                dyn_dat, "strains (elem",
                                (int)model.elements[i].id, point + 1, 6, data),
                            "动力 DAT 应包含快照应变行");
                for (c = 0; c < 6; ++c) {
                    double ref = static_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff = fabs(data[c] - ref);
                    if (diff > max_dat_strain_diff) {
                        max_dat_strain_diff = diff;
                    }
                }
            }
        }
        DYN_CHECK(max_dat_stress_diff <= 1.0e-4 * scale &&
                      max_dat_strain_diff <= 1.0e-4 * scale,
                  "动力 DAT 积分点 S/E 应与同位移静力结果一致");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "STRESS", &model, 6,
                                        frd_stress),
                    "动力 FRD 应包含应力块");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "TOSTRAIN", &model, 6,
                                        frd_strain),
                    "动力 FRD 应包含应变块");
        for (i = 0; i < (size_t)model.node_count; ++i) {
            for (c = 0; c < 6; ++c) {
                double ref_s = static_result.nodal_stress[
                    i * 6 + (size_t)frd_order[c]];
                double ref_e = static_result.nodal_strain[
                    i * 6 + (size_t)frd_order[c]];
                double diff_s = fabs(frd_stress[i * 6 + (size_t)c] - ref_s);
                double diff_e = fabs(frd_strain[i * 6 + (size_t)c] - ref_e);
                if (diff_s > max_frd_stress_diff) {
                    max_frd_stress_diff = diff_s;
                }
                if (diff_e > max_frd_strain_diff) {
                    max_frd_strain_diff = diff_e;
                }
            }
        }
        DYN_CHECK(max_frd_stress_diff <= 1.0e-4 * scale &&
                      max_frd_strain_diff <= 1.0e-4 * scale,
                  "动力 FRD 节点 S/E 应与同位移静力结果一致");
        DYN_REQUIRE(read_dat_last_nodal_block(dyn_dat, "rotations (rotx",
                                              &model, 3, dat_rot),
                    "动力 DAT 应包含转角块");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "ROT", &model, 3, frd_rot),
                    "动力 FRD 应包含转角块");
        for (i = 0; i < (size_t)model.node_count; ++i) {
            for (k = 0; k < 3; ++k) {
                double ref = u[i * 6 + 3 + (size_t)k];
                double diff_dat = fabs(dat_rot[i * 3 + (size_t)k] - ref);
                double diff_frd = fabs(frd_rot[i * 3 + (size_t)k] - ref);
                if (diff_dat > max_dat_rot_diff) {
                    max_dat_rot_diff = diff_dat;
                }
                if (diff_frd > max_frd_rot_diff) {
                    max_frd_rot_diff = diff_frd;
                }
            }
        }
        DYN_CHECK(max_dat_rot_diff <= 1.0e-4 &&
                      max_frd_rot_diff <= 1.0e-4,
                  "动力 DAT/FRD 转角应与快照转角自由度一致");

        ccx_static_result_free(&eval_result);
        ccx_static_result_free(&static_result);
        ccx_analysis_spec_free(&static_spec);
        ccx_model_free(&static_model);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}


/*
 * 检查壳节点厚度的动力一致性：均匀节点厚度与等厚截面响应一致，
 * 变厚度响应不同；单自由度壳的双倍厚度阶跃响应与刚度/质量同比例缩放一致。
 */
static void test_nodal_thickness_dynamics(void)
{
    static const char *const full_uniform_nodal =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.1\n4,0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const full_uniform_section =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const full_variable =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.2\n4,0.2\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const sdof_prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const sdof_boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n3,1,2\n3,4,6\n4,1,6\n";
    static const char *const sdof_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,3,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double uniform_nodal_value;
    double uniform_section_value;
    double variable_value;
    double response_small;
    double response_large;
    double expected_analytic;
    double nodal_thickness[4];
    double coordinates[4][3];
    double stiffness[24 * 24];
    double mass[24 * 24];
    const CcxSection *section;
    const CcxElement *element;
    const CcxMaterial *material;
    CcxShellGeometry geometry;
    double omega;
    int local_free_dof = 0;
    int status;
    int i;
    int j;
    int thickness_case;

    status = run_dyn_case("dyn_shell_nodal_uniform.inp", full_uniform_nodal,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic, "壳节点厚度动态结果应标记为动力");
    uniform_nodal_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(result.dynamic_output_count >= 1 &&
                  result.dynamic_displacements != NULL,
              "壳节点厚度动态结果应包含快照");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("dyn_shell_section_uniform.inp",
                          full_uniform_section, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    uniform_section_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(fabs(uniform_nodal_value - uniform_section_value) <
                  1.0e-10,
              "均匀节点厚度动力响应应与等厚截面一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("dyn_shell_nodal_variable.inp", full_variable,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    variable_value = result.displacements[2 * 3 + 2];
    DYN_CHECK(fabs(variable_value - uniform_section_value) >
                  1.0e-5 * fabs(variable_value),
              "变厚度壳动力响应应不同于名义厚度等厚壳");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (thickness_case = 0; thickness_case < 2; ++thickness_case) {
        char text[4096];
        char name[64];
        double thickness = (thickness_case == 0) ? 0.1 : 0.2;
        size_t used = 0;

        if (!append_format(text, sizeof(text), &used, "%s", sdof_prefix) ||
            !append_format(
                text, sizeof(text), &used,
                "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n"
                "0.5\n*NODAL THICKNESS\n"
                "1,%.17g\n2,%.17g\n3,%.17g\n4,%.17g\n%s%s",
                thickness, thickness, thickness, thickness, sdof_boundary,
                sdof_step)) {
            DYN_CHECK(0, "构造单自由度壳动力输入失败");
            continue;
        }
        snprintf(name, sizeof(name), "dyn_shell_sdof_nodal_%d.inp",
                 thickness_case);
        status = run_dyn_case(name, text, &model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        if (thickness_case == 0) {
            response_small = result.displacements[2 * 3 + 2];
            section = &model.sections[0];
            element = &model.elements[0];
            material = &model.materials[section->material_index];
            for (i = 0; i < 4; ++i) {
                ccx_int node_index = element->node_index[i];
                coordinates[i][0] = model.nodes[node_index].xyz[0];
                coordinates[i][1] = model.nodes[node_index].xyz[1];
                coordinates[i][2] = model.nodes[node_index].xyz[2];
                if (node_index == 2) {
                    local_free_dof = i * 6 + 2;
                }
            }
            status = ccx_model_element_nodal_thickness(
                &model, element, nodal_thickness, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                element->type, (const double (*)[3])coordinates, 4,
                section->area, nodal_thickness, &geometry, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            memset(stiffness, 0, sizeof(stiffness));
            memset(mass, 0, sizeof(mass));
            status = ccx_shell_stiffness(&geometry, material, stiffness,
                                         &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&geometry, material, mass, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            omega = sqrt(stiffness[local_free_dof * 24 + local_free_dof] /
                         mass[local_free_dof * 24 + local_free_dof]);
            expected_analytic =
                (1.0 / stiffness[local_free_dof * 24 + local_free_dof]) *
                (1.0 - cos(omega * 0.01));
            DYN_CHECK(fabs(response_small - expected_analytic) <=
                          5.0e-4 * fabs(expected_analytic),
                      "单自由度壳节点厚度动力响应应与解析解一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            response_large = result.displacements[2 * 3 + 2];
            DYN_CHECK(fabs(response_small - 2.0 * response_large) <=
                          1.0e-9 * fabs(response_small),
                      "双倍厚度壳 K/M 同比缩放时阶跃位移幅值应减半且频率不变");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    (void)j;
}

/*
 * 检查壳截面偏移的动力响应一致性：横向载荷下偏移壳与零偏移壳的中面位移
 * 与转角一致，参考面轴向载荷经偏移耦合产生不同的横向动力响应。
 */
static void test_shell_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n";
    static const char *const transverse_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,3,0.1\n4,3,0.1\n*END STEP\n";
    static const char *const axial_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    double offsets[3] = {0.0, 0.25, -0.25};
    double transverse_w[2] = {0.0, 0.0};
    double transverse_rot[2] = {0.0, 0.0};
    double axial_w[3] = {0.0, 0.0, 0.0};
    int i;

    for (i = 0; i < 2; ++i) {
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text),
                 "%s*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n"
                 "0.1\n%s%s",
                 prefix, offsets[i], boundary, transverse_step);
        status = run_dyn_case("dyn_offset_transverse.inp", text, &model,
                              &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.is_dynamic, "偏移壳动力结果应标记为动力");
        transverse_w[i] = result.displacements[2 * 3 + 2];
        transverse_rot[i] = result.rotations[2 * 3 + 1];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    DYN_CHECK(fabs(transverse_w[0]) > 1.0e-8,
              "零偏移壳横向动力响应应为非零");
    DYN_CHECK(fabs(transverse_w[1] - transverse_w[0]) <
                  1.0e-10 * fabs(transverse_w[0]),
              "同一横向载荷下偏移壳动力中面位移应与零偏移一致");
    DYN_CHECK(fabs(transverse_rot[1] - transverse_rot[0]) <
                  1.0e-10 * fmax(fabs(transverse_rot[0]), 1.0e-12),
              "同一横向载荷下偏移壳动力转角应与零偏移一致");

    for (i = 0; i < 3; ++i) {
        char text[4096];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text),
                 "%s*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n"
                 "0.1\n%s%s",
                 prefix, offsets[i], boundary, axial_step);
        status = run_dyn_case("dyn_offset_axial.inp", text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        axial_w[i] = result.displacements[2 * 3 + 2];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    DYN_CHECK(fabs(axial_w[0]) < 1.0e-12,
              "零偏移壳参考面轴向动力载荷不应产生横向位移");
    DYN_CHECK(fabs(axial_w[1]) > 1.0e-10 &&
                  fabs(axial_w[1] + axial_w[2]) <
                      1.0e-10 * fabs(axial_w[1]),
              "偏移壳轴向动力载荷应产生正负偏移对称的横向响应");
}

/*
 * 检查壳非零偏移与节点厚度组合在隐式和显式动力路径中的一致性：
 * 均匀节点厚度偏移与阶段23等厚偏移响应一致，变厚度偏移响应有限且不同于
 * 等厚结果。
 */
static void test_shell_variable_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const sections[3] = {
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25\n0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.1\n4,0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.25,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.2\n4,0.2\n"
    };
    static const char *const boundary =
        "*BOUNDARY\n1,1,6\n2,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n4,1,0.1\n*END STEP\n";
    const char *const names[3] = {"equal", "nodal_uniform", "nodal_variable"};
    int explicit_flag;
    int s;

    for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
        double displacement[3] = {0.0, 0.0, 0.0};
        double lateral[3] = {0.0, 0.0, 0.0};
        for (s = 0; s < 3; ++s) {
            char text[4096];
            char name[128];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status;

            snprintf(text, sizeof(text), "%s%s%s%s", prefix, sections[s],
                     boundary,
                     explicit_flag ? explicit_step : implicit_step);
            snprintf(name, sizeof(name),
                     "dyn_offset_shell_nodal_%s_%s.inp", names[s],
                     explicit_flag ? "explicit" : "implicit");
            status = run_dyn_case(name, text, &model, &spec, &result, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.is_dynamic, "壳偏移节点厚度动力结果应标记为动力");
            DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                      "壳偏移节点厚度隐式/显式动力标志应正确");
            displacement[s] = result.displacements[2 * 3 + 0];
            lateral[s] = result.displacements[2 * 3 + 2];
            DYN_CHECK(isfinite(displacement[s]) && isfinite(lateral[s]),
                      "壳偏移节点厚度动力响应应为有限数");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        DYN_CHECK(fabs(displacement[0]) > 1.0e-9,
                  "壳偏移动力轴向响应应为非零");
        DYN_CHECK(fabs(displacement[1] - displacement[0]) <
                      1.0e-8 * fmax(fabs(displacement[0]), 1.0e-12) &&
                      fabs(lateral[1] - lateral[0]) <
                          1.0e-8 * fmax(fabs(lateral[0]), 1.0e-12),
                  "均匀节点厚度偏移壳动力响应应与阶段23等厚偏移一致");
        DYN_CHECK(fabs(displacement[2] - displacement[0]) >
                          1.0e-6 * fmax(fabs(displacement[0]), 1.0e-12) ||
                      fabs(lateral[2] - lateral[0]) >
                          1.0e-6 * fmax(fabs(lateral[0]), 1.0e-12),
                  "变厚度偏移壳动力响应应不同于等厚偏移结果");
    }
}

/*
 * 检查梁截面偏移在隐式和显式动力路径中与变换关系一致：同一重心横向载荷下
 * 偏移梁参考轴横向位移与转角应与零偏移梁一致。
 */
static void test_beam_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,"
        "OFFSET1=%.17g,OFFSET2=%.17g\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n*END STEP\n";
    double offsets[2][2] = {{0.0, 0.0}, {0.25, 0.0}};
    int explicit_flag;

    for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
        double displacement[2] = {0.0, 0.0};
        double rotation[2] = {0.0, 0.0};
        int i;

        for (i = 0; i < 2; ++i) {
            char text[4096];
            char header[2048];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxStaticResult result;
            CcxError error;
            int status;

            snprintf(header, sizeof(header), prefix, offsets[i][0],
                     offsets[i][1]);
            snprintf(text, sizeof(text), "%s%s", header,
                     explicit_flag ? explicit_step : implicit_step);
            status = run_dyn_case(
                explicit_flag ? "dyn_offset_beam_explicit.inp"
                              : "dyn_offset_beam_implicit.inp",
                text, &model, &spec, &result, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.is_dynamic, "偏移梁动力结果应标记为动力");
            DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                      "偏移梁隐式/显式动力标志应正确");
            displacement[i] = result.displacements[2 * 3 + 0];
            rotation[i] = result.rotations[2 * 3 + 1];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        DYN_CHECK(fabs(displacement[0]) > 1.0e-8,
                  "零偏移梁动力横向响应应为非零");
        DYN_CHECK(fabs(displacement[1] - displacement[0]) <
                      1.0e-8 * fabs(displacement[0]),
                  "同一重心横向载荷下偏移梁动力横向位移应与零偏移一致");
        DYN_CHECK(fabs(rotation[1] - rotation[0]) <
                      1.0e-8 * fmax(fabs(rotation[0]), 1.0e-12),
                  "同一重心横向载荷下偏移梁动力转角应与零偏移一致");
    }
}

/*
 * 检查隐式和显式动力步 *NODE PRINT 与 *NODE FILE NT 温度块与值：按节点打印/文件频率
 * 输出快照，值取模型节点初始温度（未设置节点为零），并检查显式步零 PEEQ 输出。
 */
static void test_dynamic_temperature_output(void)
{
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dat_temp[2];
    double frd_temp[2];
    double pe_value = 0.0;
    ccx_int snapshot;
    ccx_int final_increment;
    int expected_blocks = 0;
    int status;
    size_t i;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*NSET,NSET=HOT\n2\n"
                    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nHOT,40.\n",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.005\n"
                    "*NODE PRINT,NSET=HOT,FREQUENCY=2\nNT\n"
                    "*NODE FILE,FREQUENCY=2\nNT\n*END STEP\n"),
                "构造隐式动力温度输出输入失败");
    status = run_dyn_case("dyn_implicit_nt.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.node_print_nt && spec.node_file_nt,
              "隐式动力应登记节点温度和文件温度输出");
    final_increment = result.dynamic_increment_count;
    for (snapshot = 0; snapshot < result.dynamic_output_count; ++snapshot) {
        ccx_int increment = result.dynamic_increments[snapshot];
        if (increment == final_increment || (increment % 2) == 0) {
            ++expected_blocks;
        }
    }
    DYN_CHECK(expected_blocks >= 2,
              "隐式动力 NT 应按频率保存多个输出快照");
    snprintf(base, sizeof(base), "%s/dyn_implicit_nt", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path,
                            "temperatures for set HOT and time"),
              "隐式动力 DAT 应包含使用 NSET 名称的节点温度块标题");
    DYN_CHECK(count_lines_with(dat_path,
                               "temperatures for set HOT and time") ==
                  expected_blocks,
              "隐式动力 DAT 温度块数量应匹配输出快照数");
    DYN_CHECK(!file_contains(dat_path, "         1  0.000000E+00"),
              "隐式动力 DAT 温度块应按 NSET 过滤节点");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "隐式动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[0]) < 1.0e-12 &&
                  fabs(dat_temp[1] - 40.0) < 1.0e-6,
              "隐式动力 DAT 温度应为节点初始温度 0 和 40");
    DYN_CHECK(count_lines_with(frd_path, " -4  NDTEMP      1    1") ==
                  expected_blocks,
              "隐式动力 FRD 应按快照写出 NDTEMP 块");
    DYN_CHECK(file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
              "隐式动力 FRD 应包含 NDTEMP 分量行");
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "隐式动力 FRD 应包含 NDTEMP 块");
    DYN_CHECK(fabs(frd_temp[0]) < 1.0e-12 &&
                  fabs(frd_temp[1] - 40.0) < 1.0e-6,
              "隐式动力 FRD 温度应为节点初始温度 0 和 40");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*NSET,NSET=HOT\n2\n"
                    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nHOT,40.\n",
                    "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0025,0.01\n"
                    "*NODE PRINT\nNT\n*NODE FILE\nNT\n"
                    "*EL PRINT\nPEEQ\n*EL FILE\nPEEQ\n*END STEP\n"),
                "构造显式动力温度/PEEQ 输出输入失败");
    status = run_dyn_case("dyn_explicit_nt_peeq.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && result.is_explicit,
              "显式动力温度/PEEQ 结果应标记为显式动力");
    snprintf(base, sizeof(base), "%s/dyn_explicit_nt_peeq", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path,
                            "temperatures for set ALL and time"),
              "显式动力 DAT 应包含节点温度块标题");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "显式动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[0]) < 1.0e-12 &&
                  fabs(dat_temp[1] - 40.0) < 1.0e-6,
              "显式动力 DAT 温度应为节点初始温度 0 和 40");
    DYN_CHECK(file_contains(frd_path, " -4  NDTEMP      1    1"),
              "显式动力 FRD 应包含 NDTEMP 块");
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "显式动力 FRD 应包含 NDTEMP 数据");
    DYN_CHECK(fabs(frd_temp[0]) < 1.0e-12 &&
                  fabs(frd_temp[1] - 40.0) < 1.0e-6,
              "显式动力 FRD 温度应为节点初始温度 0 和 40");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "equivalent plastic strain",
                                          1, 1, 1, &pe_value),
                "显式动力 DAT 应包含 PEEQ 零块");
    DYN_CHECK(fabs(pe_value) < 1.0e-12,
              "显式动力 DAT PEEQ 应为零");
    DYN_CHECK(file_contains(frd_path, " -4  PE          1    1"),
              "显式动力 FRD 应包含 PEEQ 零块");
    {
        double pe_values[2];
        DYN_REQUIRE(read_frd_last_block(frd_path, "PE", &model, 1,
                                        pe_values),
                    "显式动力 FRD 应包含 PE 数据");
        for (i = 0; i < 2; ++i) {
            DYN_CHECK(fabs(pe_values[i]) < 1.0e-12,
                      "显式动力 FRD PEEQ 节点值应为零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查隐式动力多快照 *EL PRINT 与 *EL FILE PEEQ 零块、ELSET 过滤和频率控制。
 */
static void test_dynamic_peeq_output(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.005\n"
        "*CLOAD\n3,1,1.\n"
        "*EL PRINT,ELSET=E1,FREQUENCY=2\nPEEQ\n"
        "*EL FILE,FREQUENCY=2\nPEEQ\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    double pe_values[3];
    ccx_int snapshot;
    ccx_int final_increment;
    int expected_blocks = 0;
    int status;
    size_t i;

    status = run_dyn_case("dyn_el_peeq_multi.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.el_print_peeq && spec.el_file_peeq,
              "动力应登记 PEEQ 打印和文件输出");
    final_increment = result.dynamic_increment_count;
    for (snapshot = 0; snapshot < result.dynamic_output_count; ++snapshot) {
        ccx_int increment = result.dynamic_increments[snapshot];
        if (increment == final_increment || (increment % 2) == 0) {
            ++expected_blocks;
        }
    }
    DYN_CHECK(expected_blocks >= 2,
              "动力 PEEQ 应按频率保存多个输出快照");
    snprintf(base, sizeof(base), "%s/dyn_el_peeq_multi", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(
                  dat_path,
                  "equivalent plastic strain (elem, integ.pnt.,peeq)"
                  " for set E1 and time"),
              "动力 DAT PEEQ 块标题应使用 ELSET 名称");
    DYN_CHECK(count_lines_with(
                  dat_path,
                  "equivalent plastic strain (elem, integ.pnt.,peeq)") ==
                  expected_blocks,
              "动力 DAT PEEQ 块数量应匹配输出快照数");
    DYN_REQUIRE(read_dat_last_element_row(dat_path,
                                          "equivalent plastic strain",
                                          1, 1, 1, &value),
                "动力 DAT PEEQ 块应包含 ELSET 内单元 1");
    DYN_CHECK(fabs(value) < 1.0e-12,
              "动力 DAT PEEQ 零块应输出零值");
    DYN_CHECK(!read_dat_last_element_row(dat_path,
                                         "equivalent plastic strain",
                                         2, 1, 1, &value),
              "动力 DAT PEEQ 块不应包含 ELSET 外单元 2");
    DYN_CHECK(count_lines_with(frd_path, " -4  PE          1    1") ==
                  expected_blocks,
              "动力 FRD 应按快照写出 PE 零块");
    DYN_CHECK(file_contains(frd_path, " -5  PE          1    1    0    0"),
              "动力 FRD 应包含 PE 分量行");
    DYN_REQUIRE(read_frd_last_block(frd_path, "PE", &model, 1, pe_values),
                "动力 FRD 应包含 PE 数据块");
    for (i = 0; i < 3; ++i) {
        DYN_CHECK(fabs(pe_values[i]) < 1.0e-12,
                  "动力 FRD PE 节点值应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 PIPE/BOX 梁截面非零偏移在隐式和显式动力路径中的变换一致性：
 * 在重心轴施加横向载荷时，偏移梁重心横向位移与转角应与同截面零偏移一致。
 */
static void test_beam_pipe_box_offset_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,%s"
        "*BOUNDARY\n1,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n"
        "*CLOAD\n3,1,0.1\n3,6,%.17g\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0002,0.002\n"
        "*CLOAD\n3,1,0.1\n3,6,%.17g\n*END STEP\n";
    static const char *const sections[4] = {
        "SECTION=PIPE,OFFSET1=0.,OFFSET2=0.\n0.05,0.01\n1.,0.,0.\n",
        "SECTION=PIPE,OFFSET1=0.25,OFFSET2=0.2\n0.05,0.01\n"
        "1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=0.,OFFSET2=0.\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=-0.15,OFFSET2=0.2\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n"
    };
    double offset2_dim[2] = {0.1, 0.08};
    double offset2_values[2] = {0.2, 0.2};
    int section_index;
    int explicit_flag;
    int variant;

    for (section_index = 0; section_index < 2; ++section_index) {
        double r2 = -offset2_values[section_index] *
                    offset2_dim[section_index];
        for (explicit_flag = 0; explicit_flag < 2; ++explicit_flag) {
            double centroid_lateral[2] = {0.0, 0.0};
            double rotation[2] = {0.0, 0.0};
            for (variant = 0; variant < 2; ++variant) {
                char text[4096];
                char header[2048];
                char step[1024];
                CcxModel model;
                CcxAnalysisSpec spec;
                CcxStaticResult result;
                CcxError error;
                int status;
                double local_r2 = (variant == 0) ? 0.0 : r2;

                snprintf(step, sizeof(step),
                         explicit_flag ? explicit_step : implicit_step,
                         -0.1 * local_r2);
                snprintf(header, sizeof(header), prefix,
                         sections[section_index * 2 + variant]);
                snprintf(text, sizeof(text), "%s%s", header, step);
                status = run_dyn_case(
                    explicit_flag ? "dyn_pipe_box_offset_explicit.inp"
                                  : "dyn_pipe_box_offset_implicit.inp",
                    text, &model, &spec, &result, &error);
                DYN_REQUIRE(status == CCX_OK, error.message);
                DYN_REQUIRE(result.is_dynamic,
                            "PIPE/BOX 偏移梁动力结果应标记为动力");
                DYN_CHECK((explicit_flag != 0) == (result.is_explicit != 0),
                          "PIPE/BOX 偏移梁隐式/显式动力标志应正确");
                centroid_lateral[variant] =
                    result.displacements[2 * 3 + 0] -
                    local_r2 * result.rotations[2 * 3 + 2];
                rotation[variant] = result.rotations[2 * 3 + 1];
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
            DYN_CHECK(fabs(centroid_lateral[0]) > 1.0e-9,
                      "PIPE/BOX 零偏移梁动力横向响应应为非零");
            DYN_CHECK(fabs(centroid_lateral[1] - centroid_lateral[0]) <
                          1.0e-7 * fmax(fabs(centroid_lateral[0]), 1.0e-12),
                      "PIPE/BOX 偏移梁动力重心横向位移应与零偏移一致");
            DYN_CHECK(fabs(rotation[1] - rotation[0]) <
                          1.0e-7 * fmax(fabs(rotation[0]), 1.0e-12),
                      "PIPE/BOX 偏移梁动力转角应与零偏移一致");
        }
    }
}

/*
 * 检查 *RIGID BODY 在隐式动力学中的解析响应、预载路径、质量投影一致性和
 * ROT/NT 输出，并验证显式动力学明确拒绝。
 * 两根竖向桁架与刚性体组成等效单/双自由度系统：两桁架 k=100，
 * 顶部节点质量各 1/3，REF_z 等效质量 2/3、刚度 200（omega^2=300），
 * ROT_y 等效质量 4/3、刚度 200（omega^2=150）。
 */
static void test_rigid_body_dynamics(void)
{
    static const char *const sdof_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    static const char *const two_dof_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,1\n6,3,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double expected;
    double frd_disp[18];
    double frd_rot[18];
    double frd_temp[6];
    double dat_rot[18];
    double dat_temp[6];
    ccx_int node5;
    ccx_int node6;
    ccx_int node3;
    ccx_int node4;
    int status;
    size_t i;

    /* 单自由度自由振动：初始速度 1，u(t)=sin(omega*t)/omega。 */
    snprintf(text, sizeof(text),
             "%s"
             "*INITIAL CONDITIONS,TYPE=VELOCITY\n"
             "3,3,1.\n4,3,1.\n5,3,1.\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n"
             "*NODE PRINT\nU\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_free.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.free_dof_count == 1 && result.is_dynamic &&
                  !result.is_explicit,
              "刚性体单自由度模型应只有一个隐式动力自由方程");
    omega = sqrt(300.0);
    expected = sin(omega * 0.1) / omega;
    node5 = ccx_model_find_node(&model, 5);
    DYN_CHECK(fabs(result.displacements[node5 * 3 + 2] - expected) <=
                  1.0e-3 * fabs(expected),
              "刚性体自由振动位移应与解析 sin(omega*t)/omega 一致");
    for (i = 1; i <= 3; ++i) {
        ccx_int node = ccx_model_find_node(&model, (ccx_int)i);
        if (i == 1 || i == 2) {
            continue;
        }
        DYN_CHECK(fabs(result.displacements[node * 3 + 2] -
                       result.displacements[node5 * 3 + 2]) < 1.0e-10,
                  "刚性体从节点位移应等于 REF 节点位移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力预载后接隐式动力：初始位移 0.1，u(t)=0.1*cos(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n5,3,20.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n"
             "*NODE PRINT\nU\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_preload.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.has_preload && result.free_dof_count == 1,
              "刚性体静力预载后应形成隐式动力预载路径");
    expected = 0.1 * cos(omega * 0.1);
    node5 = ccx_model_find_node(&model, 5);
    DYN_CHECK(fabs(result.displacements[node5 * 3 + 2] - expected) <=
                  2.0e-3 * fabs(expected),
              "刚性体预载后自由振动位移应与 0.1*cos(omega*t) 一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 双自由度预载转动响应及 ROT/NT 输出：ROT_y 初始 0.2，omega^2=150。 */
    snprintf(text, sizeof(text),
             "%s"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\n6,25.\n"
             "*STEP\n*STATIC\n*CLOAD\n6,2,40.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n"
             "*NODE FILE\nU,ROT,NT\n*NODE PRINT\nU,ROT,NT\n"
             "*END STEP\n",
             two_dof_base);
    status = run_dyn_case("rb_rigid_dyn_rot.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.free_dof_count == 2 && spec.node_file_rot &&
                  spec.node_file_nt && spec.node_print_rot &&
                  spec.node_print_nt,
              "刚性体双自由度预载动力应保留两个自由方程并登记 ROT/NT 输出");
    node3 = ccx_model_find_node(&model, 3);
    node4 = ccx_model_find_node(&model, 4);
    node5 = ccx_model_find_node(&model, 5);
    node6 = ccx_model_find_node(&model, 6);
    expected = 0.2 * cos(sqrt(150.0) * 0.1);
    DYN_CHECK(fabs(result.displacements[node6 * 3 + 1] - expected) <=
                  2.0e-3 * fabs(expected),
              "ROT NODE 广义转角应满足 0.2*cos(sqrt(150)*t)");
    DYN_CHECK(fabs(result.displacements[node3 * 3 + 2] - expected) <
                  2.0e-3 * fabs(expected) &&
                  fabs(result.displacements[node4 * 3 + 2] + expected) <
                      2.0e-3 * fabs(expected) &&
                  fabs(result.displacements[node5 * 3 + 2]) < 1.0e-10,
              "刚性体从节点位移应符合 u=u_ref+theta×r 且 REF_z 保持为零");
    snprintf(base, sizeof(base), "%s/rb_rigid_dyn_rot", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz)") &&
                  file_contains(dat_path, "temperatures for set ALL and time"),
              "刚性体动力 DAT 应包含 ROT 与 NT 输出块");
    DYN_REQUIRE(read_frd_last_block(frd_path, "DISP", &model, 3, frd_disp),
                "刚性体动力 FRD 应包含 DISP 块");
    DYN_CHECK(fabs(frd_disp[node6 * 3 + 1] - expected) <=
                  2.0e-3 * fabs(expected) &&
                  fabs(frd_disp[node3 * 3 + 2] - expected) <=
                      2.0e-3 * fabs(expected),
              "FRD 位移输出应在 ROT NODE 写出广义转角并在从节点写出刚性位移");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ROT", &model, 3, frd_rot),
                "刚性体动力 FRD 应包含 ROT 块");
    for (i = 0; i < (size_t)model.node_count * 3; ++i) {
        DYN_CHECK(fabs(frd_rot[i]) < 1.0e-12,
                  "实体刚性体模型没有物理转动自由度，ROT 输出应为零");
    }
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "刚性体动力 FRD 应包含 NDTEMP 块");
    DYN_CHECK(fabs(frd_temp[node6] - 25.0) < 1.0e-6 &&
                  fabs(frd_temp[node5]) < 1.0e-12,
              "刚性体动力 FRD 温度应取节点初始温度并覆盖主节点");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "rotations (rotx",
                                          &model, 3, dat_rot),
                "刚性体动力 DAT 应包含节点转角数据");
    for (i = 0; i < (size_t)model.node_count * 3; ++i) {
        DYN_CHECK(fabs(dat_rot[i]) < 1.0e-12,
                  "实体刚性体 DAT 的 ROT 数据应为零");
    }
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "刚性体动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[node6] - 25.0) < 1.0e-6 &&
                  fabs(dat_temp[node5]) < 1.0e-12,
              "刚性体动力 DAT 温度应覆盖 ROT NODE 主节点");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式动力学与刚性体组合应明确报错。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*END STEP\n",
             sdof_base);
    status = run_dyn_case("rb_rigid_dyn_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "显式") != NULL,
              "刚性体与显式动力学组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 检查梁/壳转动节点刚性体的隐式动力与预载响应解析解。
 */
static void test_rigid_body_rotational_dynamics(void)
{
    static const char *const beam_base =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,0,0\n4,10,20,30\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*NSET,NSET=TIP\n2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n3,2,3\n4,1,3\n"
        "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n";
    static const char *const shell_base =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,0,0,0\n6,0,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
        "*NSET,NSET=ALLS\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
        "*BOUNDARY\n5,1,3\n6,2,3\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double expected;
    ccx_int ref;
    ccx_int rot;
    ccx_int node1;
    ccx_int node3;
    ccx_int node4;
    int status;

    /* B31 轴向单自由度：ω²=3E/(ρL²)=300，预载 u0=FL/(EA)=1。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n*END STEP\n",
             beam_base);
    status = run_dyn_case("rb_rot_dyn_beam_axial.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.free_dof_count == 1,
              "梁轴向刚性体动力模型应只有一个隐式自由方程");
    omega = sqrt(3.0 * 100.0 / (1.0 * 1.0));
    expected = cos(omega * 0.1);
    ref = ccx_model_find_node(&model, 3);
    {
        ccx_int tip = ccx_model_find_node(&model, 2);

        DYN_CHECK(fabs(result.displacements[ref * 3 + 0] - expected) <=
                      2.0e-3 * fabs(expected),
                  "梁刚性体轴向预载自由振动应满足 cos(sqrt(300)*t)");
        DYN_CHECK(fabs(result.displacements[tip * 3 + 0] -
                       result.displacements[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 0]) < 1.0e-10,
                  "梁从节点位移应等于 REF 平移且转角受约束为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳纯刚体转动单自由度：预载 q0=M/k=0.01，ω²=k/M_eff。 */
    snprintf(text, sizeof(text),
             "%s"
             "*STEP\n*STATIC\n*CLOAD\n6,1,1.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.0005,0.1\n*END STEP\n",
             shell_base);
    status = run_dyn_case("rb_rot_dyn_shell_rot.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && !result.is_explicit &&
                  result.free_dof_count == 1,
              "壳纯刚体转动动力模型应只有一个隐式自由方程");
    {
        double mass = 2.0 * 0.1 / 3.0 + 2.0 * 0.001 / 12.0;
        double q0 = 1.0 / 100.0;

        omega = sqrt(100.0 / mass);
        expected = q0 * cos(omega * 0.1);
        rot = ccx_model_find_node(&model, 6);
        node1 = ccx_model_find_node(&model, 1);
        node3 = ccx_model_find_node(&model, 3);
        node4 = ccx_model_find_node(&model, 4);
        DYN_CHECK(fabs(result.displacements[rot * 3 + 0] - expected) <=
                      3.0e-3 * fabs(expected),
                  "壳刚体转动预载自由振动应满足 q0*cos(sqrt(k/M)*t)");
        DYN_CHECK(fabs(result.displacements[node1 * 3 + 2]) < 1.0e-10 &&
                      fabs(result.displacements[node3 * 3 + 2] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                      fabs(result.displacements[node4 * 3 + 2] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node3 * 3 + 0] -
                           result.displacements[rot * 3 + 0]) < 1.0e-10,
                  "壳刚体转动动力位移与转角应等于广义转角乘 r");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 带梁转动节点的显式动力仍应明确拒绝。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*END STEP\n",
             beam_base);
    status = run_dyn_case("rb_rot_dyn_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "显式") != NULL,
              "梁转动节点刚性体与显式动力学组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 比较两个动力结果前 node_count 个节点的位移与转角最大绝对差。
 * a、b：待比较结果；node_count：比较的节点数量。
 * 返回值：最大绝对差。
 */
static double kinematic_dynamic_result_difference(const CcxStaticResult *a,
                                                  const CcxStaticResult *b,
                                                  ccx_int node_count)
{
    double maximum = 0.0;
    ccx_int i;

    for (i = 0; i < node_count * 3; ++i) {
        double difference = fabs(a->displacements[i] - b->displacements[i]);

        if (difference > maximum) {
            maximum = difference;
        }
        difference = fabs(a->rotations[i] - b->rotations[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 计算动力结果前 node_count 个节点位移和转角的最大绝对值。
 * result：动力结果；node_count：节点数量。返回值：最大绝对值。
 */
static double kinematic_dynamic_result_scale(const CcxStaticResult *result,
                                             ccx_int node_count)
{
    double scale = 0.0;
    ccx_int i;

    for (i = 0; i < node_count * 3; ++i) {
        if (fabs(result->displacements[i]) > scale) {
            scale = fabs(result->displacements[i]);
        }
        if (fabs(result->rotations[i]) > scale) {
            scale = fabs(result->rotations[i]);
        }
    }
    return scale;
}

/*
 * 检查 *KINEMATIC 转动耦合在隐式/显式动力中的响应、参考节点质量/转动
 * 惯量投影和显式质量限制。
 */
static void test_kinematic_rotational_dynamics(void)
{
    static const char *const b31_implicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_implicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.1\n*CLOAD\n2,4,1.\n*END STEP\n";
    static const char *const s4_explicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=5,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n5,5,1.\n*END STEP\n";
    static const char *const s4_explicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n2,5,1.\n*END STEP\n";
    static const char *const b32_explicit_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n3\n"
        "*COUPLING,REF NODE=4,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n4,4,1.\n*END STEP\n";
    static const char *const b32_explicit_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_explicit =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.001,0.1\n*CLOAD\n3,4,1.\n*END STEP\n";
    static const char *const b31_preload_coupled =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,-0.01\n*END STEP\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n3,3,0.001\n*END STEP\n";
    static const char *const b31_preload_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,-0.01\n*END STEP\n"
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n2,3,0.001\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double difference;
    double scale;
    int status;

    /* 隐式 B31 纯转动耦合与直接端部力矩响应一致。 */
    status = run_dyn_case("kin_b31_imp_plain.inp", b31_implicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_dynamic && !reference.is_explicit,
                "直接 B31 隐式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_b31_imp_coupled.inp", b31_implicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && !result.is_explicit,
                "耦合 B31 隐式动力标志错误");
    DYN_CHECK(result.free_dof_count == reference.free_dof_count &&
                  result.free_dof_count == 6,
              "纯转动耦合隐式动力应激活参考节点 3 个转动自由度");
    {
        ccx_int node2 = ccx_model_find_node(&model, 2);
        ccx_int ref = ccx_model_find_node(&model, 3);
        DYN_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10 &&
                      fabs(result.rotations[ref * 3 + 0]) > 1.0e-6,
                  "隐式动力耦合表面节点转角应等于参考节点转角");
    }
    difference = kinematic_dynamic_result_difference(&result, &reference, 2);
    scale = kinematic_dynamic_result_scale(&reference, 2);
    DYN_CHECK(difference <= 1.0e-8 * (scale > 1.0 ? scale : 1.0),
              "隐式 B31 转动耦合动力响应应与直接模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 S4 纯转动耦合与直接节点力矩响应一致。 */
    status = run_dyn_case("kin_s4_exp_plain.inp", s4_explicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_explicit, "直接 S4 显式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_s4_exp_coupled.inp", s4_explicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_explicit, "耦合 S4 显式动力标志错误");
    {
        ccx_int node2 = ccx_model_find_node(&model, 2);
        ccx_int ref = ccx_model_find_node(&model, 5);
        DYN_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[node2 * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10 &&
                      fabs(result.rotations[ref * 3 + 1]) > 1.0e-3,
                  "显式动力 S4 耦合表面节点转角应等于参考节点转角");
        difference = kinematic_dynamic_result_difference(&result, &reference,
                                                        4);
        scale = kinematic_dynamic_result_scale(&reference, 4);
        DYN_CHECK(difference <= 1.0e-7 * (scale > 1.0 ? scale : 1.0),
                  "显式 S4 转动耦合动力响应应与直接模型一致");
    }
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式 B32 纯转动耦合与直接端部扭矩响应一致。 */
    status = run_dyn_case("kin_b32_exp_plain.inp", b32_explicit_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_explicit, "直接 B32 显式动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_b32_exp_coupled.inp", b32_explicit_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_explicit, "耦合 B32 显式动力标志错误");
    {
        ccx_int tip = ccx_model_find_node(&model, 3);
        ccx_int ref = ccx_model_find_node(&model, 4);
        DYN_CHECK(fabs(result.rotations[tip * 3 + 0] -
                       result.rotations[ref * 3 + 0]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 1] -
                           result.rotations[ref * 3 + 1]) < 1.0e-10 &&
                      fabs(result.rotations[tip * 3 + 2] -
                           result.rotations[ref * 3 + 2]) < 1.0e-10,
                  "显式动力 B32 耦合表面节点转角应等于参考节点转角");
        difference = kinematic_dynamic_result_difference(&result, &reference,
                                                        3);
        scale = kinematic_dynamic_result_scale(&reference, 3);
        DYN_CHECK(difference <= 1.0e-7 * (scale > 1.0 ? scale : 1.0),
                  "显式 B32 转动耦合动力响应应与直接模型一致");
    }
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 显式路径缺少转动集中质量，应保持既有明确报错。 */
    status = run_dyn_case("kin_b31_exp.inp", b31_explicit, &model, &spec,
                          &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "质量") != NULL,
              "B31 显式动力转动耦合缺少转动集中质量应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 线性静力预载后接隐式动力：组合耦合与直接模型响应一致。 */
    status = run_dyn_case("kin_preload_plain.inp", b31_preload_plain, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(reference.is_dynamic && !reference.is_explicit,
                "直接预载动力标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_dyn_case("kin_preload_coupled.inp", b31_preload_coupled,
                          &model, &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && !result.is_explicit,
                "耦合预载动力标志错误");
    difference = kinematic_dynamic_result_difference(&result, &reference, 2);
    scale = kinematic_dynamic_result_scale(&reference, 2);
    DYN_CHECK(difference <= 1.0e-8 * (scale > 1.0 ? scale : 1.0) &&
                  scale > 1.0e-8,
              "静力预载后组合耦合隐式动力响应应与直接模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/*
 * 运行全部阶段8结构动力学测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
/*
 * 检查 MASS 点质量单元的动力学行为：隐式阶跃与预载自由振动、显式初始加速度
 * 与自由振动、反力以及多点约束质量投影。
 */
static void test_mass_dynamics(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n";
    char text[4096];
    char base_name[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double analytic_u;
    double analytic_v;
    double amplitude;
    double time = 0.05;
    ccx_int last;
    int status;

    omega = sqrt(100.0 / 2.0);

    /* 隐式阶跃响应：F/k*(1-cos(omega*t))，反力 -k*u。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,ALPHA=0.\n0.0005,0.05\n"
             "*CLOAD\n2,1,10.\n*NODE PRINT\nU,V,RF\n"
             "*NODE FILE\nU,V,RF\n*EL FILE\nENER\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_implicit_step.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = 0.1 * (1.0 - cos(omega * time));
    analytic_v = 0.1 * omega * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  1.0e-3 * fabs(analytic_u),
              "MASS 隐式阶跃位移应与解析解一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.dynamic_velocities[
                       (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <=
                  1.0e-3 * fabs(analytic_v),
              "MASS 隐式阶跃速度应与解析解一致");
    DYN_CHECK(fabs(result.reactions[0] + 100.0 * analytic_u) <=
                  1.0e-4 * fabs(100.0 * analytic_u),
              "MASS 隐式阶跃固定端反力应为 -k*u");
    DYN_CHECK(result.dynamic_increment_count == 100,
              "MASS 隐式动力步应与固定步长一致");
    snprintf(base_name, sizeof(base_name), "%s/mass_dyn_output",
             g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_name,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_name);
    DYN_CHECK(file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)"),
              "MASS 动力 DAT 应写出位移、速度和反力块");
    DYN_CHECK(file_contains(frd_path, "DISP") &&
                  file_contains(frd_path, "VELO") &&
                  file_contains(frd_path, "FORC") &&
                  file_contains(frd_path, "ENER"),
              "MASS 动力 FRD 应写出位移、速度、反力和能量块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 静力预载后自由振动：u0*cos(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,1,10.\n*END STEP\n"
             "*STEP\n*DYNAMIC,ALPHA=0.\n0.0005,0.05\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_implicit_preload.inp", text, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    analytic_u = 0.1 * cos(omega * time);
    analytic_v = -0.1 * omega * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  1.0e-3 * fabs(analytic_u),
              "MASS 预载自由振动位移应与解析解一致");
    last = result.dynamic_output_count - 1;
    DYN_CHECK(fabs(result.dynamic_velocities[
                       (size_t)last * (size_t)model.node_count * 6 + 6] -
                  analytic_v) <=
                  1.0e-3 * fabs(analytic_v),
              "MASS 预载自由振动速度应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式单步：u1=0.5*h^2*F/M 验证点质量进入初始加速度。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0001\n"
             "*CLOAD\n2,1,10.\n*END STEP\n", base);
    status = run_dyn_case("mass_dyn_explicit_step.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(result.displacements[3] - 2.5e-8) <= 1.0e-12,
              "MASS 显式单步首位移应为 0.5*h^2*F/M");
    DYN_CHECK(result.dynamic_increment_count == 1,
              "MASS 显式单步应只有一个增量");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式初始速度自由振动：u=(v0/omega)*sin(omega*t)。 */
    snprintf(text, sizeof(text),
             "%s*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n"
             "*STEP\n*DYNAMIC,EXPLICIT\n0.0005,0.05\n*END STEP\n",
             base);
    status = run_dyn_case("mass_dyn_explicit_free.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    amplitude = 1.0 / omega;
    analytic_u = amplitude * sin(omega * time);
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "MASS 显式自由振动位移应与解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *EQUATION 将两个节点质量投影到同一自由方程，响应与总量 2、k=100 一致。 */
    {
        static const char *const equation_base =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
            "*SPRING,ELSET=ES\n1\n100.\n"
            "*MASS,ELSET=EM\n1.\n"
            "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
            "*BOUNDARY\n1,2,3\n2,2,3\n";
        snprintf(text, sizeof(text),
                 "%s*STEP\n*DYNAMIC,ALPHA=0.\n0.0005,0.05\n"
                 "*CLOAD\n1,1,10.\n*END STEP\n", equation_base);
        status = run_dyn_case("mass_dyn_equation.inp", text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        analytic_u = 0.1 * (1.0 - cos(omega * time));
        DYN_CHECK(fabs(result.displacements[0] - analytic_u) <=
                      1.0e-3 * fabs(analytic_u) &&
                      fabs(result.displacements[3] - analytic_u) <=
                      1.0e-3 * fabs(analytic_u),
                  "MPC 连接的 MASS 隐式响应应与总质量解析解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(text, sizeof(text),
                 "%s*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0001\n"
                 "*CLOAD\n1,1,10.\n*END STEP\n", equation_base);
        status = run_dyn_case("mass_dyn_equation_explicit.inp", text,
                              &model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(fabs(result.displacements[0] - 2.5e-8) <= 1.0e-12,
                  "MPC 连接的 MASS 显式首位移应使用对角集中质量");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 比较两个动力/静力结果的平移位移最大绝对差。
 * a、b：结果对象；count：需要比较的位移分量数。
 * 返回值：最大绝对差。
 */
static double dynamic_disp_difference(const CcxStaticResult *a,
                                      const CcxStaticResult *b, int count)
{
    double max_diff = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        double diff = fabs(a->displacements[i] - b->displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    return max_diff;
}

/*
 * 检查各向异性三维实体隐式和显式动力路径使用对应 D 矩阵并随刚度变化。
 */
static void test_anisotropic_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const iso1000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const iso2000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n2000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const aniso1000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,1000,0,0,1000,0,0,0,500,0,0,0,0,500,0,0,0,0,0,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const aniso2000_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "2000,0,2000,0,0,2000,0,0,0,1000,0,0,0,0,1000,0,0,0,0,0,1000\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int status;

    /* 隐式：各向异性各向同性退化与各向同性结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso1000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(model.node_count == 8, "隐式各向同性参考应有 8 个节点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso1000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_aniso.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向异性各向同性退化位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 隐式：刚度加倍各向异性应与 E=2000 各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso2000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_iso2.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso2000_material,
             implicit_step);
    status = run_dyn_case("aniso_dyn_imp_aniso2.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向异性刚度加倍位移应与对应各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);

    /* 显式：与各向同性退化和刚度加倍对应结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso1000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso1000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_aniso.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向异性各向同性退化位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso2000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_iso2.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso2000_material,
             explicit_step);
    status = run_dyn_case("aniso_dyn_exp_aniso2.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    {
        int i;
        for (i = 0; i < model.node_count * 3; ++i) {
            if (fabs(reference.displacements[i]) > scale) {
                scale = fabs(reference.displacements[i]);
            }
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向异性刚度加倍位移应与对应各向同性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_static_result_free(&reference);
}

/*
 * 检查隐式和显式动力路径中各向异性材料方向变换：带 90 度方向旋转的
 * 正交各向异性材料应与交换 x、y 性质的无方向材料位移一致。
 */
static void test_orientation_anisotropic_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const oriented_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n"
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const swapped_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "2000,300,1000,250,200,3000,400,600,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式 HHT-α。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             implicit_step);
    status = run_dyn_case("orientation_dyn_imp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             implicit_step);
    status = run_dyn_case("orientation_dyn_imp_or.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力方向旋转正交各向异性位移应与交换性质材料一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式中心差分。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             explicit_step);
    status = run_dyn_case("orientation_dyn_exp_ref.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             explicit_step);
    status = run_dyn_case("orientation_dyn_exp_or.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力方向旋转正交各向异性位移应与交换性质材料一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查分布方向覆盖单元集在隐式 HHT-α 和显式中心差分动力路径中的逐单元
 * 方向选择，与直接方向定义结果一致。
 */
static void test_distribution_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n";
    static const char *const direct =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式 HHT-α。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             implicit_step);
    status = run_dyn_case("distribution_dyn_imp_ref.inp", text, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             implicit_step);
    status = run_dyn_case("distribution_dyn_imp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力分布方向覆盖元位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式中心差分。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             explicit_step);
    status = run_dyn_case("distribution_dyn_exp_ref.inp", text, &model,
                          &spec, &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             explicit_step);
    status = run_dyn_case("distribution_dyn_exp.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力分布方向覆盖元位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查工程常数各向异性线弹性的隐式 HHT-α 与显式中心差分动力路径：
 * 各向同性等效工程常数位移与 E、nu 各向同性一致，工程常数与直接方向
 * 及分布方向组合的隐式、显式动力位移一致。
 */
static void test_engineering_dynamics(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,0.,0.,0.,500.,500.\n500.\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_material_only =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n"
        "*DENSITY\n1.\n";
    static const char *const direct_section =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.02\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0001,0.0002\n"
        "*CLOAD\n7,1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double diff;
    double scale;
    int i;
    int status;

    /* 隐式：各向同性等效工程常数与各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             implicit_step);
    status = run_dyn_case("eng_dyn_imp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             implicit_step);
    status = run_dyn_case("eng_dyn_imp_eng.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力各向同性等效工程常数位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式：各向同性等效工程常数与各向同性一致。 */
    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             explicit_step);
    status = run_dyn_case("eng_dyn_exp_iso.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             explicit_step);
    status = run_dyn_case("eng_dyn_exp_eng.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力各向同性等效工程常数位移应与各向同性一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 隐式：工程常数直接方向与分布方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             direct_section, implicit_step);
    status = run_dyn_case("eng_dyn_imp_direct.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             distributed_section, implicit_step);
    status = run_dyn_case("eng_dyn_imp_dist.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "隐式动力工程常数分布方向位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 显式：工程常数直接方向与分布方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             direct_section, explicit_step);
    status = run_dyn_case("eng_dyn_exp_direct.inp", text, &model, &spec,
                          &reference, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             distributed_section, explicit_step);
    status = run_dyn_case("eng_dyn_exp_dist.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    diff = dynamic_disp_difference(&result, &reference, model.node_count * 3);
    scale = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        if (fabs(reference.displacements[i]) > scale) {
            scale = fabs(reference.displacements[i]);
        }
    }
    DYN_CHECK(diff <= 1.0e-8 * (scale + 1.0),
              "显式动力工程常数分布方向位移应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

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
    test_dynamics_centrifugal_parser();
    test_dynamics_centrifugal_truss_response();
    test_dynamics_centrifugal_element_loads();
    test_dynamics_centrifugal_output();
    test_dynamics_dsload_pressure();
    test_axisym_reduced_dynamics();
    test_dynamic_output_parser_errors();
    test_dynamic_sdof_element_output();
    test_dynamic_element_print_filter();
    test_dynamic_element_output_consistency();
    test_nodal_thickness_dynamics();
    test_shell_offset_dynamics();
    test_shell_variable_offset_dynamics();
    test_beam_offset_dynamics();
    test_beam_pipe_box_offset_dynamics();
    test_dynamic_temperature_output();
    test_dynamic_peeq_output();
    test_rigid_body_dynamics();
    test_rigid_body_rotational_dynamics();
    test_kinematic_rotational_dynamics();
    test_mass_dynamics();
    test_anisotropic_dynamics();
    test_orientation_anisotropic_dynamics();
    test_distribution_dynamics();
    test_engineering_dynamics();
    if (g_dyn_failures == 0) {
        printf("结构动力学测试通过：%d 项检查\n", g_dyn_checks);
    } else {
        printf("结构动力学测试失败：%d/%d 项检查未通过\n",
               g_dyn_failures, g_dyn_checks);
    }
    return g_dyn_failures == 0 ? 0 : 1;
}
