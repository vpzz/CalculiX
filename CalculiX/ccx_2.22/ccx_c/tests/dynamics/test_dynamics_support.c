#include "test_dynamics_common.h"

/* 当前测试累计检查数和失败数。 */
int g_dyn_checks = 0;

int g_dyn_failures = 0;

const char *g_dyn_workdir = ".";

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足返回 0。
 */
int append_format(char *buffer, size_t size, size_t *used,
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
int file_contains(const char *path, const char *needle)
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
int count_lines_with(const char *path, const char *needle)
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
int read_frd_last_block(const char *path, const char *block,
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
int read_dat_last_element_row(const char *path, const char *needle,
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
int read_dat_last_nodal_block(const char *path, const char *needle,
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
int read_dat_last_centrifugal(const char *path, int element_id,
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
int build_prescribed_static_text(char *buffer, size_t size,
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
int parse_dyn_case(const char *name, const char *text, CcxModel *model,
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
int run_dyn_case(const char *name, const char *text, CcxModel *model,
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
void compare_centrifugal_static_dynamic(const char *name,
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
int build_sdof_text(char *buffer, size_t size, const char *pre_step,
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
int build_parser_text(char *buffer, size_t size, const char *step_block)
{
    return build_sdof_text(buffer, size, "", step_block);
}

/*
 * 断言一个输入文本解析失败并包含指定错误片段。
 * name：测试文件名；text：输入文本；needle：期望的错误信息片段；
 * description：断言说明。返回值：成功记录检查并返回，不返回调用方状态。
 */
void expect_parse_error(const char *name, const char *text,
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
 * 比较两个动力结果前 node_count 个节点的位移与转角最大绝对差。
 * a、b：待比较结果；node_count：比较的节点数量。
 * 返回值：最大绝对差。
 */
double kinematic_dynamic_result_difference(const CcxStaticResult *a,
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
double kinematic_dynamic_result_scale(const CcxStaticResult *result,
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
 * 比较两个动力/静力结果的平移位移最大绝对差。
 * a、b：结果对象；count：需要比较的位移分量数。
 * 返回值：最大绝对差。
 */
double dynamic_disp_difference(const CcxStaticResult *a,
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
