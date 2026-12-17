/*
 * 结果输出：稳态频响 FRD 结果块输出源文件。
 * 按频率点写出实部/虚部位移、转角、反力、应力、应变块以及位移幅值/相位块。
 */

#include "output_internal.h"
#include <math.h>

/* 相位由弧度转换为角度使用的圆周率。 */
static const double steady_frd_pi = 3.14159265358979323846;

/*
 * 稳态频响 FRD 节点过滤结果。
 * mask 为 NULL 表示不过滤（全部节点）；否则按模型节点顺序保存 1 选中、
 * 0 未选中的掩码；count 为选中节点数量。
 */
typedef struct SteadyFrdSelection {
    unsigned char *mask;               /* 节点掩码，NULL 表示全部节点。 */
    size_t count;                      /* 选中节点数量。 */
} SteadyFrdSelection;

/*
 * 构造稳态频响节点块过滤集合：空名称表示全部节点，否则按节点集合标记
 * 模型节点顺序上的成员。集合不存在、为空或集合成员无效时明确报错。
 * model：模型；set_name：NSET 名称或空串；selection：输出过滤集合；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int steady_frd_build_node_selection(const CcxModel *model,
                                           const char *set_name,
                                           SteadyFrdSelection *selection,
                                           CcxError *error)
{
    const CcxIdSet *set;
    ccx_int set_index;
    size_t i;

    memset(selection, 0, sizeof(*selection));
    if (set_name == NULL || set_name[0] == '\0') {
        selection->count = (size_t)ccx_model_output_node_count(model);
        return CCX_OK;
    }
    set_index = ccx_model_find_node_set(model, set_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 节点集合不存在：%s", set_name);
        return error->code;
    }
    set = &model->node_sets[set_index];
    if (set->count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 节点集合为空：%s", set_name);
        return error->code;
    }
    selection->mask = (unsigned char *)calloc((size_t)model->node_count, 1);
    if (selection->mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响 FRD 节点过滤掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)set->count; ++i) {
        ccx_int node_index = ccx_model_find_node(model, set->ids[i]);

        if (node_index == CCX_INDEX_NONE ||
            model->nodes[node_index].internal) {
            if (node_index != CCX_INDEX_NONE) {
                continue;
            }
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响 FRD 节点集合引用了不存在的节点");
            return error->code;
        }
        if (!selection->mask[node_index]) {
            selection->mask[node_index] = 1;
            ++selection->count;
        }
    }
    if (selection->count == 0) {
        free(selection->mask);
        selection->mask = NULL;
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 节点集合为空：%s", set_name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 构造稳态频响单元块过滤集合：空名称表示全部节点；否则取选中单元集合
 * 中全部单元节点的并集，按模型节点顺序去重，供节点平均应力/应变等单元
 * 结果块过滤。单元集合不存在、为空或含无效单元/节点时明确报错。
 * model：模型；set_name：ELSET 名称或空串；selection：输出过滤集合；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int steady_frd_build_element_selection(const CcxModel *model,
                                              const char *set_name,
                                              SteadyFrdSelection *selection,
                                              CcxError *error)
{
    const CcxIdSet *set;
    ccx_int set_index;
    size_t i;

    memset(selection, 0, sizeof(*selection));
    if (set_name == NULL || set_name[0] == '\0') {
        selection->count = (size_t)ccx_model_output_node_count(model);
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, set_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 单元集合不存在：%s", set_name);
        return error->code;
    }
    set = &model->element_sets[set_index];
    if (set->count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 单元集合为空：%s", set_name);
        return error->code;
    }
    selection->mask = (unsigned char *)calloc((size_t)model->node_count, 1);
    if (selection->mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响 FRD 单元过滤掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)set->count; ++i) {
        ccx_int element_index = ccx_model_find_element(model, set->ids[i]);
        const CcxElement *element;
        int j;

        if (element_index == CCX_INDEX_NONE) {
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响 FRD 单元集合引用了不存在的单元");
            return error->code;
        }
        element = &model->elements[element_index];
        for (j = 0; j < element->node_count; ++j) {
            ccx_int node_index = element->node_index[j];

            if (node_index < 0 || node_index >= model->node_count) {
                free(selection->mask);
                selection->mask = NULL;
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响 FRD 单元集合节点索引无效");
                return error->code;
            }
            if (model->nodes[node_index].internal) {
                continue;
            }
            if (!selection->mask[node_index]) {
                selection->mask[node_index] = 1;
                ++selection->count;
            }
        }
    }
    if (selection->count == 0) {
        free(selection->mask);
        selection->mask = NULL;
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 单元集合未包含任何节点：%s", set_name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 判断模型节点是否属于过滤集合。
 * selection：过滤集合；node_index：模型节点数组索引。
 * 返回值：选中返回 1，未选中返回 0。
 */
static int steady_frd_selected(const SteadyFrdSelection *selection,
                               size_t node_index)
{
    return selection->mask == NULL || selection->mask[node_index] != 0;
}

/*
 * 释放过滤集合的节点掩码并清零。
 * selection：待释放的过滤集合。
 */
static void steady_frd_selection_free(SteadyFrdSelection *selection)
{
    free(selection->mask);
    selection->mask = NULL;
    selection->count = 0;
}

/*
 * 判断稳态频响频率点是否按 FREQUENCY 间隔选中：正间隔 n 选中从 0 开始
 * 索引可被 n 整除的频率点（0,n,2n,...，与旧程序 steadystate.c 频率循环
 * l=0;l<ndatatot;l+=jout 一致）；0 或负值关闭该输出。
 * frequency_index：从 0 开始的频率点索引；interval：输出间隔。
 * 返回值：应输出返回 1，否则返回 0。
 */
static int steady_frd_frequency_due(ccx_int frequency_index, int interval)
{
    if (interval <= 0 || frequency_index < 0) {
        return 0;
    }
    return (frequency_index % (ccx_int)interval) == 0 ? 1 : 0;
}

/*
 * 把文本按固定宽度写入目标字段：不足宽度右侧补空格，超出宽度截断。
 * dest：目标字段首地址，至少 width 字节；width：字段宽度；
 * text：源文本。
 */
static void steady_frd_put_field(char *dest, size_t width, const char *text)
{
    size_t length = strlen(text);
    size_t i;

    for (i = 0; i < width; ++i) {
        dest[i] = (i < length) ? text[i] : ' ';
    }
}

/*
 * 按旧 FRD 头格式把频率时间格式化为 12 字符文本：正数且 log10 位于 [0,10)
 * 时使用固定小数位，其他情况使用科学计数法。
 * time：频率值（cycles/time）；out：输出缓冲区，至少 13 字节，写入 12 字符
 * 与结尾 NUL。
 */
static void steady_frd_time_text(double time, char out[13])
{
    char buffer[64];
    int decimals;

    if (time <= 0.0) {
        snprintf(buffer, sizeof(buffer), "%12.5E", time);
    } else {
        double logarithm = log10(time);

        if (logarithm >= 0.0 && logarithm < 10.0) {
            decimals = 10 - (int)floor(logarithm + 1.0);
            if (decimals < 0) {
                decimals = 0;
            } else if (decimals > 9) {
                decimals = 9;
            }
            snprintf(buffer, sizeof(buffer), "%12.*f", decimals, time);
        } else {
            snprintf(buffer, sizeof(buffer), "%12.5E", time);
        }
    }
    steady_frd_put_field(out, 12, buffer);
    out[12] = '\0';
}

/*
 * 写出稳态频响单个 FRD 结果块的 1PSTEP 与 100CL 记录头。
 * output_node_count：该结果块写出的节点行数量（过滤后数量）；
 * block_counter：结果块序号（从 1 开始）；
 * kode：旧格式增量/频率块标识（模态数加频率点序号加一）；time：频率值
 * （cycles/time）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_step_header(size_t output_node_count,
                                  ccx_int block_counter, ccx_int kode,
                                  double time, FILE *file, CcxError *error)
{
    char line1[71];
    char line2[76];
    char field[64];
    char time_text[13];

    memset(line1, ' ', 70);
    memcpy(line1, "    1PSTEP", 10);
    snprintf(field, sizeof(field), "%12" PRId64, block_counter);
    steady_frd_put_field(line1 + 24, 12, field);
    snprintf(field, sizeof(field), "%12d", 0);
    steady_frd_put_field(line1 + 36, 12, field);
    snprintf(field, sizeof(field), "%12d", 2);
    steady_frd_put_field(line1 + 48, 12, field);
    line1[60] = ' ';
    line1[70] = '\0';

    memset(line2, ' ', 75);
    memcpy(line2, "  100CL", 7);
    snprintf(field, sizeof(field), "%5" PRId64, 100 + kode);
    steady_frd_put_field(line2 + 7, 5, field);
    steady_frd_time_text(time, time_text);
    memcpy(line2 + 12, time_text, 12);
    snprintf(field, sizeof(field), "%12zu", output_node_count);
    steady_frd_put_field(line2 + 24, 12, field);
    line2[57] = '1';
    snprintf(field, sizeof(field), "%5" PRId64, kode);
    steady_frd_put_field(line2 + 58, 5, field);
    line2[74] = '1';
    line2[75] = '\0';

    if (write_text(file, "%s\n%s\n", line1, line2) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响 FRD 记录头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出稳态频响 FRD 三分量平移类结果块（DISP、DISPI 或 ROT、ROTI 等由调用方
 * 指定块名和分量行标签）。
 * model：模型；values：按 stride 连续存放的节点状态数组；stride：每节点
 * 数值数量；offset：首个分量偏移；block：块名（最多 8 字符）；labels：三个
 * 分量标签与 ALL 标签数组，共 4 项；selection：节点过滤集合；file：输出
 * 文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_write_vector_block(const CcxModel *model,
                                         const double *values, size_t stride,
                                         size_t offset, const char *block,
                                         const char *const labels[4],
                                         const SteadyFrdSelection *selection,
                                         FILE *file, CcxError *error)
{
    size_t i;

    if (write_text(file,
                   " -4  %-8s    4    1\n"
                   " -5  %-12s1    2    1    0\n"
                   " -5  %-12s1    2    2    0\n"
                   " -5  %-12s1    2    3    0\n"
                   " -5  %-12s1    2    0    0    1ALL\n",
                   block, labels[0], labels[1], labels[2], labels[3]) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        const double *value = &values[i * stride + offset];

        if (model->nodes[i].internal) {
            continue;
        }
        if (!steady_frd_selected(selection, i)) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, value[0], value[1], value[2]) ==
            EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响 FRD 向量块失败");
    return error->code;
}

/*
 * 写出稳态频响 FRD 六分量节点应力或应变块（STRESS、STRESSI、TOSTRAIN、
 * TOSTRAII）。数值取自线性弹性节点平均结果，分量顺序转换为 EXX/EYY/EZZ/
 * EXY/EYZ/EZX 或对应应力形式；应变的三个剪分量由内部工程剪应变除以二
 * 转为张量剪应变，与旧程序 FRD 输出约定一致。
 * model：模型；result：线性弹性节点结果；strain：1 写应变，0 写应力；
 * block：FRD 块名；selection：节点过滤集合；file：输出文件；error：错误
 * 对象。
 * 返回值：成功返回 CCX_OK，结果缺失返回 CCX_ERR_MODEL，写入失败返回
 * CCX_ERR_IO。
 */
static int steady_frd_write_tensor_block(const CcxModel *model,
                                         const CcxStaticResult *result,
                                         int strain, const char *block,
                                         const SteadyFrdSelection *selection,
                                         FILE *file, CcxError *error)
{
    const double *values = strain ? result->nodal_strain
                                  : result->nodal_stress;
    const char *prefix = strain ? "E" : "S";
    size_t i;

    if (values == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 应力/应变结果数组缺失");
        return error->code;
    }
    if (write_text(file,
                   " -4  %-8s    6    1\n"
                   " -5  %sXX         1    4    1    1\n"
                   " -5  %sYY         1    4    2    2\n"
                   " -5  %sZZ         1    4    3    3\n"
                   " -5  %sXY         1    4    1    2\n"
                   " -5  %sYZ         1    4    2    3\n"
                   " -5  %sZX         1    4    3    1\n",
                   block, prefix, prefix, prefix, prefix, prefix, prefix) ==
        EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        const double *value = &values[i * 6];
        double shear_scale = strain ? 0.5 : 1.0;

        if (model->nodes[i].internal) {
            continue;
        }
        if (!steady_frd_selected(selection, i)) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, value[0], value[1], value[2],
                       value[3] * shear_scale,
                       value[5] * shear_scale,
                       value[4] * shear_scale) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0,
                  "写入稳态频响 FRD 应力/应变块失败");
    return error->code;
}

/*
 * 计算稳态频响单个复分量的幅值和相位（度）。幅值小于 1e-10 时相位为零；
 * 实部绝对值小于 1e-10 时相位为正负 90 度；否则按 atan(虚部/实部) 转为
 * 角度并在实部为负时加 180 度。
 * real、imag：复分量实部、虚部；magnitude：输出幅值；phase：输出相位。
 */
static void steady_frd_magnitude_phase(double real, double imag,
                                       double *magnitude, double *phase)
{
    double mag = sqrt(real * real + imag * imag);

    *magnitude = mag;
    if (mag < 1.0e-10) {
        *phase = 0.0;
    } else if (fabs(real) < 1.0e-10) {
        *phase = (imag > 0.0) ? 90.0 : -90.0;
    } else {
        double angle = atan(imag / real) * 180.0 / steady_frd_pi;

        if (real < 0.0) {
            angle += 180.0;
        }
        *phase = angle;
    }
}

/*
 * 写出稳态频响 FRD 节点位移幅值/相位块 PDISP，每节点依次输出 MAG1、MAG2、
 * MAG3、PHA1、PHA2、PHA3。
 * model：模型；real：复位移实部（每节点 6 分量）；imag：复位移虚部（每节点
 * 6 分量）；selection：节点过滤集合；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_write_pdisp_block(const CcxModel *model,
                                        const double *real,
                                        const double *imag,
                                        const SteadyFrdSelection *selection,
                                        FILE *file,
                                        CcxError *error)
{
    size_t i;
    int c;

    if (write_text(file,
                   " -4  PDISP       6    1\n"
                   " -5  MAG1        1   12    1    0\n"
                   " -5  MAG2        1   12    2    0\n"
                   " -5  MAG3        1   12    3    0\n"
                   " -5  PHA1        1   12    4    0\n"
                   " -5  PHA2        1   12    5    0\n"
                   " -5  PHA3        1   12    6    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        double magnitude[3];
        double phase[3];

        if (model->nodes[i].internal) {
            continue;
        }
        if (!steady_frd_selected(selection, i)) {
            continue;
        }
        for (c = 0; c < 3; ++c) {
            steady_frd_magnitude_phase(real[i * 6 + (size_t)c],
                                       imag[i * 6 + (size_t)c],
                                       &magnitude[c], &phase[c]);
        }
        if (write_text(file,
                       " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, magnitude[0], magnitude[1],
                       magnitude[2], phase[0], phase[1], phase[2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响 FRD 位移幅相块失败");
    return error->code;
}

/*
 * 写出稳态频响 FRD 节点应力幅值/相位块 PSTRESS，每节点输出 12 个分量：
 * MAGXX 到 MAGZX 与 PHAXX 到 PHAZX。幅值和相位由实部/虚部节点平均应力
 * 按 FRD 分量顺序（XX、YY、ZZ、XY、YZ、ZX）换算，相位规则与 PDISP 一致。
 * model：模型；real_result：实部线性节点结果；imag_result：虚部线性节点
 * 结果；selection：节点过滤集合；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，结果缺失返回 CCX_ERR_MODEL，写入失败返回
 * CCX_ERR_IO。
 */
static int steady_frd_write_pstress_block(const CcxModel *model,
                                          const CcxStaticResult *real_result,
                                          const CcxStaticResult *imag_result,
                                          const SteadyFrdSelection *selection,
                                          FILE *file, CcxError *error)
{
    static const int component_order[6] = {0, 1, 2, 3, 5, 4};
    size_t i;
    int c;

    if (real_result->nodal_stress == NULL ||
        imag_result->nodal_stress == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 应力幅相结果数组缺失");
        return error->code;
    }
    if (write_text(file,
                   " -4  PSTRESS    12    1\n"
                   " -5  MAGXX       1   14    1    1\n"
                   " -5  MAGYY       1   14    2    2\n"
                   " -5  MAGZZ       1   14    3    3\n"
                   " -5  MAGXY       1   14    1    2\n"
                   " -5  MAGYZ       1   14    2    3\n"
                   " -5  MAGZX       1   14    3    1\n"
                   " -5  PHAXX       1   14    1    1\n"
                   " -5  PHAYY       1   14    2    2\n"
                   " -5  PHAZZ       1   14    3    3\n"
                   " -5  PHAXY       1   14    1    2\n"
                   " -5  PHAYZ       1   14    2    3\n"
                   " -5  PHAZX       1   14    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        double magnitude[6];
        double phase[6];

        if (model->nodes[i].internal) {
            continue;
        }
        if (!steady_frd_selected(selection, i)) {
            continue;
        }
        for (c = 0; c < 6; ++c) {
            size_t component = (size_t)component_order[c];

            steady_frd_magnitude_phase(
                real_result->nodal_stress[i * 6 + component],
                imag_result->nodal_stress[i * 6 + component],
                &magnitude[c], &phase[c]);
        }
        if (write_text(file,
                       " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E%12.5E"
                       "%12.5E\n"
                       " -2          %12.5E%12.5E%12.5E%12.5E%12.5E"
                       "%12.5E\n",
                       model->nodes[i].id, magnitude[0], magnitude[1],
                       magnitude[2], magnitude[3], magnitude[4],
                       magnitude[5], phase[0], phase[1], phase[2],
                       phase[3], phase[4], phase[5]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响 FRD 应力幅相块失败");
    return error->code;
}

/*
 * 写出稳态频响完整 FRD 文件：网格、逐频率点的实部/虚部结果块
 * （DISP/DISPI、ROT/ROTI、STRESS/STRESSI、TOSTRAIN/TOSTRAII、
 * FORC/FORCI）、位移幅值/相位块 PDISP 及请求时的应力幅值/相位块 PSTRESS，
 * 最后写出结束标记。每个结果块前写出 1PSTEP/100CL 头；同一频率点各块
 * 使用相同 kode，kode 为存储模态数量加频率点序号加一。过滤约定：
 * *NODE FILE 的 NSET 只过滤节点块，*EL FILE 的 ELSET 只过滤单元结果块
 * 且取选中单元全部节点的并集，两者均按模型节点顺序写出；FREQUENCY=n
 * 对每个请求独立按频率点索引（从 0 开始）每 n 点输出一次，0 关闭。
 * model：模型；spec：分析请求；result：稳态频响结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，线性结果计算或写入失败返回相应错误码。
 */
int write_frd_steady_file(const CcxModel *model,
                          const CcxAnalysisSpec *spec,
                          const CcxSteadyStateResult *result, FILE *file,
                          CcxError *error)
{
    static const char *const disp_labels[4] = {"D1", "D2", "D3", "ALL"};
    static const char *const rot_labels[4] = {"ROTX", "ROTY", "ROTZ", "ALL"};
    static const char *const force_labels[4] = {"F1", "F2", "F3", "ALL"};
    size_t global_dof_count = (size_t)model->node_count * 6;
    int has_node_file = spec->node_file_u || spec->node_file_rot ||
                        spec->node_file_rf || spec->node_file_pu;
    int has_el_file = spec->el_file_s || spec->el_file_e ||
                      spec->el_file_phs;
    int node_will_write;
    int el_will_write;
    int status = CCX_OK;
    ccx_int block_counter = 1;
    ccx_int frequency_index;
    SteadyFrdSelection node_selection;
    SteadyFrdSelection element_selection;

    if (model == NULL || spec == NULL || result == NULL || file == NULL ||
        error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响 FRD 输出参数为空");
        return error->code;
    }
    memset(&node_selection, 0, sizeof(node_selection));
    memset(&element_selection, 0, sizeof(element_selection));
    status = steady_frd_build_node_selection(model, spec->node_file_nset,
                                             &node_selection, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = steady_frd_build_element_selection(model, spec->el_file_elset,
                                                &element_selection, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    node_will_write = has_node_file && spec->node_file_frequency > 0;
    el_will_write = has_el_file && spec->el_file_frequency > 0;
    if (!node_will_write && !el_will_write) {
        if (write_text(file, " 9999\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入稳态频响 FRD 结束标记失败");
            status = error->code;
        }
        goto cleanup;
    }
    if (result->frequency_count > 0 &&
        (result->frequencies == NULL ||
         result->displacements_real == NULL ||
         result->displacements_imag == NULL ||
         (node_will_write && spec->node_file_rf &&
          (result->reactions_real == NULL ||
           result->reactions_imag == NULL)))) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 输出所需结果数组缺失");
        status = error->code;
        goto cleanup;
    }
    for (frequency_index = 0; frequency_index < result->frequency_count;
         ++frequency_index) {
        size_t base = (size_t)frequency_index * global_dof_count;
        double time = result->frequencies[frequency_index];
        ccx_int kode = result->mode_count + frequency_index + 1;
        int node_due = node_will_write &&
                       steady_frd_frequency_due(frequency_index,
                                                spec->node_file_frequency);
        int el_due = el_will_write &&
                     steady_frd_frequency_due(frequency_index,
                                              spec->el_file_frequency);
        const double *displacement_real;
        const double *displacement_imag;
        const double *reaction_real = NULL;
        const double *reaction_imag = NULL;
        CcxAnalysisSpec local_spec = *spec;
        CcxStaticResult real_result;
        CcxStaticResult imag_result;
        int has_results = 0;

        if (!node_due && !el_due) {
            continue;
        }
        displacement_real = &result->displacements_real[base];
        displacement_imag = &result->displacements_imag[base];
        if (node_due && spec->node_file_rf) {
            reaction_real = &result->reactions_real[base];
            reaction_imag = &result->reactions_imag[base];
        }
        ccx_static_result_init(&real_result);
        ccx_static_result_init(&imag_result);
        local_spec.step_time = time;
        if (el_due) {
            status = ccx_analysis_evaluate_linear_results(
                model, &local_spec, displacement_real, &real_result, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = ccx_analysis_evaluate_linear_results(
                model, &local_spec, displacement_imag, &imag_result, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            has_results = 1;
        }
        if (node_due && spec->node_file_u) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_real, 6, 0, "DISP", disp_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_rot) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_real, 6, 3, "ROT", rot_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (has_results && spec->el_file_s) {
            status = steady_frd_step_header(element_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &real_result, 0, "STRESS", &element_selection, file,
                error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (has_results && spec->el_file_e) {
            status = steady_frd_step_header(element_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &real_result, 1, "TOSTRAIN", &element_selection,
                file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_rf) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, reaction_real, 6, 0, "FORC", force_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_u) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_imag, 6, 0, "DISPI", disp_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_rot) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_imag, 6, 3, "ROTI", rot_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (has_results && spec->el_file_s) {
            status = steady_frd_step_header(element_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &imag_result, 0, "STRESSI", &element_selection,
                file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (has_results && spec->el_file_e) {
            status = steady_frd_step_header(element_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &imag_result, 1, "TOSTRAII", &element_selection,
                file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_rf) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_vector_block(
                model, reaction_imag, 6, 0, "FORCI", force_labels,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (node_due && spec->node_file_pu) {
            status = steady_frd_step_header(node_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_pdisp_block(
                model, displacement_real, displacement_imag,
                &node_selection, file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }
        if (has_results && spec->el_file_phs) {
            status = steady_frd_step_header(element_selection.count,
                                            block_counter++, kode, time,
                                            file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
            status = steady_frd_write_pstress_block(
                model, &real_result, &imag_result, &element_selection,
                file, error);
            if (status != CCX_OK) {
                goto frequency_cleanup;
            }
        }

frequency_cleanup:
        ccx_static_result_free(&real_result);
        ccx_static_result_free(&imag_result);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入稳态频响 FRD 结束标记失败");
        status = error->code;
    }

cleanup:
    steady_frd_selection_free(&node_selection);
    steady_frd_selection_free(&element_selection);
    return status;
}
