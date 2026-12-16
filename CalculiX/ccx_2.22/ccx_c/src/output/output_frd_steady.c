/*
 * 结果输出：稳态频响 FRD 结果块输出源文件。
 * 按频率点写出实部/虚部位移、转角、反力、应力、应变块以及位移幅值/相位块。
 */

#include "output_internal.h"
#include <math.h>

/* 相位由弧度转换为角度使用的圆周率。 */
static const double steady_frd_pi = 3.14159265358979323846;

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
 * model：模型，提供节点数量；block_counter：结果块序号（从 1 开始）；
 * kode：旧格式增量/频率块标识（模态数加频率点序号加一）；time：频率值
 * （cycles/time）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_step_header(const CcxModel *model,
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
    snprintf(field, sizeof(field), "%12zu", (size_t)model->node_count);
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
 * 分量标签与 ALL 标签数组，共 4 项；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_write_vector_block(const CcxModel *model,
                                         const double *values, size_t stride,
                                         size_t offset, const char *block,
                                         const char *const labels[4],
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
 * block：FRD 块名；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，结果缺失返回 CCX_ERR_MODEL，写入失败返回
 * CCX_ERR_IO。
 */
static int steady_frd_write_tensor_block(const CcxModel *model,
                                         const CcxStaticResult *result,
                                         int strain, const char *block,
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
 * 6 分量）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_frd_write_pdisp_block(const CcxModel *model,
                                        const double *real,
                                        const double *imag, FILE *file,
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
 * 结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，结果缺失返回 CCX_ERR_MODEL，写入失败返回
 * CCX_ERR_IO。
 */
static int steady_frd_write_pstress_block(const CcxModel *model,
                                          const CcxStaticResult *real_result,
                                          const CcxStaticResult *imag_result,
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
 * 使用相同 kode，kode 为存储模态数量加频率点序号加一。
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
    ccx_int block_counter = 1;
    ccx_int frequency_index;
    int status;

    if (model == NULL || spec == NULL || result == NULL || file == NULL ||
        error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响 FRD 输出参数为空");
        return error->code;
    }
    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!has_node_file && !has_el_file) {
        if (write_text(file, " 9999\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入稳态频响 FRD 结束标记失败");
            return error->code;
        }
        return CCX_OK;
    }
    if (result->frequency_count > 0 &&
        (result->frequencies == NULL ||
         result->displacements_real == NULL ||
         result->displacements_imag == NULL ||
         (spec->node_file_rf &&
          (result->reactions_real == NULL ||
           result->reactions_imag == NULL)))) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响 FRD 输出所需结果数组缺失");
        return error->code;
    }
    for (frequency_index = 0; frequency_index < result->frequency_count;
         ++frequency_index) {
        size_t base = (size_t)frequency_index * global_dof_count;
        double time = result->frequencies[frequency_index];
        ccx_int kode = result->mode_count + frequency_index + 1;
        const double *displacement_real =
            &result->displacements_real[base];
        const double *displacement_imag =
            &result->displacements_imag[base];
        const double *reaction_real = NULL;
        const double *reaction_imag = NULL;
        CcxAnalysisSpec local_spec = *spec;
        CcxStaticResult real_result;
        CcxStaticResult imag_result;
        int has_results = 0;

        if (spec->node_file_rf) {
            reaction_real = &result->reactions_real[base];
            reaction_imag = &result->reactions_imag[base];
        }
        ccx_static_result_init(&real_result);
        ccx_static_result_init(&imag_result);
        local_spec.step_time = time;
        if (has_el_file) {
            status = ccx_analysis_evaluate_linear_results(
                model, &local_spec, displacement_real, &real_result, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_analysis_evaluate_linear_results(
                model, &local_spec, displacement_imag, &imag_result, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            has_results = 1;
        }

        if (spec->node_file_u) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_real, 6, 0, "DISP", disp_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_rot) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_real, 6, 3, "ROT", rot_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_results && spec->el_file_s) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &real_result, 0, "STRESS", file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_results && spec->el_file_e) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &real_result, 1, "TOSTRAIN", file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_rf) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, reaction_real, 6, 0, "FORC", force_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_u) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_imag, 6, 0, "DISPI", disp_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_rot) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, displacement_imag, 6, 3, "ROTI", rot_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_results && spec->el_file_s) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &imag_result, 0, "STRESSI", file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_results && spec->el_file_e) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_tensor_block(
                model, &imag_result, 1, "TOSTRAII", file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_rf) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_vector_block(
                model, reaction_imag, 6, 0, "FORCI", force_labels, file,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (spec->node_file_pu) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_pdisp_block(
                model, displacement_real, displacement_imag, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (has_results && spec->el_file_phs) {
            status = steady_frd_step_header(model, block_counter++, kode,
                                            time, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = steady_frd_write_pstress_block(
                model, &real_result, &imag_result, file, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        status = CCX_OK;

cleanup:
        ccx_static_result_free(&real_result);
        ccx_static_result_free(&imag_result);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入稳态频响 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}
