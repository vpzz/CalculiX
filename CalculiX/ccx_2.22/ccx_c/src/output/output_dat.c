/*
 * 结果输出：output_dat 源文件。
 */

#include "output_internal.h"
#include "element.h"
#include <math.h>

/*
 * 按旧程序 Fortran E14.7 格式将一个实数写入缓冲区：非负数以空格开头，
 * 尾数采用 0.ddddddd 形式，指数为带符号两位数字，总宽度 14。
 * value：待格式化值；buffer：输出缓冲区；size：缓冲区长度。
 */
void format_fortran_e14_7(double value, char *buffer, size_t size)
{
    char sign = ' ';
    double scaled;
    int exponent = 0;
    long digits;

    if (!isfinite(value)) {
        snprintf(buffer, size, "%14.7E", value);
        return;
    }
    if (value < 0.0) {
        sign = '-';
        scaled = -value;
    } else {
        scaled = value;
    }
    if (scaled == 0.0) {
        snprintf(buffer, size, " 0.0000000E+00");
        return;
    }
    while (scaled >= 1.0) {
        scaled /= 10.0;
        ++exponent;
    }
    while (scaled < 0.1) {
        scaled *= 10.0;
        --exponent;
    }
    digits = (long)llround(scaled * 1.0e7);
    if (digits >= 10000000L) {
        digits = 1000000L;
        ++exponent;
    }
    if (digits < 1000000L) {
        digits = 1000000L;
    }
    snprintf(buffer, size, "%c0.%07ldE%+03d", sign, digits, exponent);
}

/*
 * 把一阶模态的六个分量按 14 字符 Fortran E14.7 字段写出行。
 * file：输出文件；prefix：行首 7 字符字段；values：六个分量值；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_fortran_e14_7_row(FILE *file, const char *prefix,
                                   const double *values, CcxError *error)
{
    char fields[6][32];
    int j;

    for (j = 0; j < 6; ++j) {
        format_fortran_e14_7(values[j], fields[j], sizeof(fields[j]));
    }
    if (write_text(file, "%s  %s  %s  %s  %s  %s  %s\n", prefix, fields[0],
                   fields[1], fields[2], fields[3], fields[4],
                   fields[5]) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入模态质量表行失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 在特征值表之后写出 CalculiX 参考格式的参与系数表、有效模态质量表和
 * 总有效质量表；屈曲或未计算质量表时直接返回。
 * result：模态结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_dat_eigen_modal_mass(const CcxEigenResult *result, FILE *file,
                               CcxError *error)
{
    static const char *const columns =
        "MODE NO.   X-COMPONENT     Y-COMPONENT     Z-COMPONENT"
        "     X-ROTATION      Y-ROTATION      Z-ROTATION";
    static const char *const spaces = "       ";
    ccx_int mode;
    int status;

    if (result->is_buckling || result->participation_factors == NULL ||
        result->effective_modal_mass == NULL ||
        result->effective_modal_mass_total == NULL ||
        result->total_effective_mass == NULL) {
        return CCX_OK;
    }
    if (write_text(file,
                   "\n     P A R T I C I P A T I O N   F A C T O R S\n\n"
                   "%s\n\n",
                   columns) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入参与系数表头失败");
        return error->code;
    }
    for (mode = 0; mode < result->mode_count; ++mode) {
        char prefix[32];

        snprintf(prefix, sizeof(prefix), "%7" PRId64, mode + 1);
        status = write_fortran_e14_7_row(
            file, prefix, &result->participation_factors[(size_t)mode * 6],
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (write_text(file,
                   "\n     E F F E C T I V E   M O D A L   M A S S\n\n"
                   "%s\n\n",
                   columns) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入有效模态质量表头失败");
        return error->code;
    }
    for (mode = 0; mode < result->mode_count; ++mode) {
        char prefix[32];

        snprintf(prefix, sizeof(prefix), "%7" PRId64, mode + 1);
        status = write_fortran_e14_7_row(
            file, prefix, &result->effective_modal_mass[(size_t)mode * 6],
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = write_fortran_e14_7_row(file, "TOTAL  ",
                                     result->effective_modal_mass_total,
                                     error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file,
                   "\n     T O T A L   E F F E C T I V E   M A S S\n\n"
                   "%s\n\n",
                   columns) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入总有效质量表头失败");
        return error->code;
    }
    status = write_fortran_e14_7_row(file, spaces,
                                     result->total_effective_mass, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file, "\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入模态质量表结束空行失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 遍历节点打印的节点范围，返回指定序号对应的节点索引。
 * model：模型；spec：分析请求；position：范围内序号；node_index：输出节点索引；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效或索引越界返回相应错误码。
 */
int printed_node_at(const CcxModel *model, const CcxAnalysisSpec *spec,
                           size_t position, ccx_int *node_index,
                           CcxError *error)
{
    ccx_int set_index;
    ccx_int node_id;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        if (position >= (size_t)model->node_sets[set_index].count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合索引越界");
            return error->code;
        }
        node_id = model->node_sets[set_index].ids[position];
        *node_index = ccx_model_find_node(model, node_id);
    } else {
        size_t i;
        size_t visible = 0;
        ccx_int found = CCX_INDEX_NONE;

        for (i = 0; i < (size_t)model->node_count; ++i) {
            if (model->nodes[i].internal) {
                continue;
            }
            if (visible == position) {
                found = (ccx_int)i;
                break;
            }
            ++visible;
        }
        if (found == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印索引越界");
            return error->code;
        }
        *node_index = found;
    }
    if (*node_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印引用了不存在的节点");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 获取节点打印范围内的节点数量。
 * model：模型；spec：分析请求；count：输出节点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
int printed_node_count(const CcxModel *model,
                              const CcxAnalysisSpec *spec, size_t *count,
                              CcxError *error)
{
    ccx_int set_index;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        *count = model->node_sets[set_index].count;
    } else {
        *count = (size_t)ccx_model_output_node_count(model);
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出节点位移块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_displacement(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n displacements (vx,vy,vz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            vx            vy            vz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        double values[3];
        int local_row = 0;

        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!spec->node_print_global &&
            ccx_model_node_has_transform(model, node_index)) {
            ccx_model_node_transform_global_to_local(
                model, node_index, &result->displacements[node_index * 3],
                values);
            local_row = 1;
        } else {
            values[0] = result->displacements[node_index * 3];
            values[1] = result->displacements[node_index * 3 + 1];
            values[2] = result->displacements[node_index * 3 + 2];
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E%s\n",
                       model->nodes[node_index].id, values[0], values[1],
                       values[2], local_row ? " L" : "") == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 位移块失败");
    return error->code;
}

/*
 * 把分析步时间格式化为 .dat 输出块标题后缀 "and time ..."。
 * time：分析步时间；buffer：输出缓冲；size：缓冲长度。
 */
static void format_output_time_label(double time, char *buffer, size_t size)
{
    if (size == 0) {
        return;
    }
    snprintf(buffer, size, "and time %14.7E", time);
}

/*
 * 在 .dat 文件中写出三分量节点向量块（位移或转角），支持 NSET 过滤。
 * model：模型；spec：分析请求；values：节点状态数组；stride：每个节点分量
 * 数量；offset：块三分量的起始偏移；title：块标题；columns：含节点列的
 * 完整列标题行；label：标题后缀（"and time ..." 或模态标识）；file：输出
 * 文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_dof3_block(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const double *values, size_t stride,
                                size_t offset, const char *title,
                                const char *columns, const char *label,
                                int rotate_translations, FILE *file,
                                CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset
                                                  : "ALL";
    if (write_text(file, "\n %s for set %s %s\n\n%s\n", title, set_name,
                   label, columns) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        const double *value;
        double rotated[3];
        const double *displayed;
        int local_row = 0;

        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        value = &values[(size_t)node_index * stride + offset];
        displayed = value;
        if (rotate_translations && !spec->node_print_global &&
            ccx_model_node_has_transform(model, node_index)) {
            ccx_model_node_transform_global_to_local(model, node_index,
                                                     value, rotated);
            displayed = rotated;
            local_row = 1;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E%s\n",
                       model->nodes[node_index].id, displayed[0],
                       displayed[1], displayed[2],
                       local_row ? " L" : "") == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 节点向量块失败");
    return error->code;
}

/*
 * 在 .dat 文件中按给定时间写出节点转角块，按 stride 和 offset 读取三个转角。
 * model：模型；spec：分析请求；values：节点状态数组；stride：每个节点分量
 * 数量；offset：转角起始偏移；time：块标题中的时间；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_rotation_values(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const double *values, size_t stride,
                                     size_t offset, double time, FILE *file,
                                     CcxError *error)
{
    char label[64];

    format_output_time_label(time, label, sizeof(label));
    return write_dat_dof3_block(
        model, spec, values, stride, offset,
        "rotations (rotx,roty,rotz)",
        "        node           rotx           roty           rotz", label,
        0, file, error);
}

/*
 * 取指定节点的当前总温度：初始温度加分析步 *TEMPERATURE 覆盖值，重复覆盖时
 * 取数组中的最后一个值。
 * model：模型；spec：分析请求；node_index：节点索引。
 * 返回值：节点当前总温度。
 */
double output_node_total_temperature(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     ccx_int node_index)
{
    double temperature = model->nodes[node_index].initial_temperature;
    ccx_int i;

    for (i = 0; i < spec->temperature_count; ++i) {
        if (spec->temperatures[i].node_index == node_index) {
            temperature = spec->temperatures[i].value;
        }
    }
    return temperature;
}

/*
 * 在 .dat 文件中按给定时间写出节点温度块，标题与官方 temperatures 块一致；
 * initial_only 为 1 时仅取模型节点初始温度，否则取初始温度加 *TEMPERATURE 覆盖。
 * model：模型；spec：分析请求；time：块标题中的时间；initial_only：是否仅用
 * 初始温度；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_temperature(const CcxModel *model,
                          const CcxAnalysisSpec *spec, double time,
                          int initial_only, FILE *file, CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n temperatures for set %s and time"
                         " %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        double value = initial_only
                           ? model->nodes[node_index].initial_temperature
                           : output_node_total_temperature(model, spec,
                                                           node_index);
        if (write_text(file, "%10" PRId64 "%14.6E\n",
                       model->nodes[node_index].id, value) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 温度块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出节点反力块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_reaction(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              const CcxStaticResult *result, FILE *file,
                              CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    const double *forces;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    forces = (result->internal_forces != NULL) ? result->internal_forces
                                               : result->reactions;
    if (write_text(file, "\n forces (fx,fy,fz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            fx            fy            fz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        double values[3];
        int local_row = 0;

        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!spec->node_print_global &&
            ccx_model_node_has_transform(model, node_index)) {
            ccx_model_node_transform_global_to_local(
                model, node_index, &forces[node_index * 3], values);
            local_row = 1;
        } else {
            values[0] = forces[node_index * 3];
            values[1] = forces[node_index * 3 + 1];
            values[2] = forces[node_index * 3 + 2];
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E%s\n",
                       model->nodes[node_index].id, values[0], values[1],
                       values[2], local_row ? " L" : "") == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 反力块失败");
    return error->code;
}

/*
 * 写出 .dat 中选定节点集合的反力总和块（TOTALS=YES/ONLY）。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合/节点无效或写入失败返回相应错误码。
 * 合计值为所选 NSET 全部节点三个平移反力分量之和，标题和数值行沿用旧
 * printout.f 的总力块格式。
 */
static int write_dat_reaction_total(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxStaticResult *result, FILE *file,
                                    CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    const double *forces;
    double sum[3] = {0.0, 0.0, 0.0};
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0')
                   ? spec->node_print_nset
                   : "ALL";
    forces = (result->internal_forces != NULL) ? result->internal_forces
                                               : result->reactions;
    for (i = 0; i < count; ++i) {
        int c;

        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        for (c = 0; c < 3; ++c) {
            double value = forces[node_index * 3 + (ccx_int)c];

            if (!isfinite(value)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "节点反力总计含非有限值");
                return error->code;
            }
            sum[c] += value;
        }
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(sum[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "节点反力总计含非有限值");
            return error->code;
        }
    }
    {
        char time_buffer[32];

        format_fortran_e14_7(spec->step_time, time_buffer,
                             sizeof(time_buffer));
        if (write_text(file, "\n total force (fx,fy,fz) for set %s and time"
                             " %s\n\n"
                             "      %14.6E%14.6E%14.6E\n",
                       set_name, time_buffer, sum[0], sum[1], sum[2]) ==
            EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入 .dat 节点反力总计块失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断单元是否属于 .dat 应力打印的筛选集合。
 * model：模型；spec：分析请求；element_index：单元索引；include：输出是否包含；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
static int element_in_print_set(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                ccx_int element_index, int *include,
                                CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *include = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *include = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *include = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 选择单元某积分点的输出结果数组并生成复合壳局部输出层标识。
 * model：模型；spec：分析请求；result：静力结果；element_index：单元数组
 * 索引；point_index：全局积分点索引；global_values、local_values：整体与
 * 复合壳层材料局部六分量数组；values：输出值指针；local_mode：输出是否
 * 采用层局部坐标；label：输出层标识（局部模式下生成）；error：错误对象。
 * 返回值：成功返回 CCX_OK；缺少局部结果、显式 GLOBAL=NO 用于非复合壳
 * 单元或层索引无效返回相应错误码。
 */
static int dat_point_values(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result,
                            size_t element_index, size_t point_index,
                            const double *global_values,
                            const double *local_values,
                            const double **values, int *local_mode,
                            char label[256], CcxError *error)
{
    const CcxElement *element;
    const CcxSection *section;
    ccx_int layer = -1;
    ccx_int orientation_index;
    const char *prefix = "";
    int use_local = 0;

    if (model == NULL || spec == NULL || result == NULL ||
        global_values == NULL || values == NULL || local_mode == NULL ||
        label == NULL || element_index >= (size_t)model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元积分点输出选择参数无效");
        return error->code;
    }
    element = &model->elements[element_index];
    if (result->element_ip_layer != NULL) {
        layer = result->element_ip_layer[point_index];
    }
    label[0] = '\0';
    if (layer >= 0) {
        if (!(element->section_index >= 0 &&
              element->section_index < model->section_count)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "复合壳单元截面索引无效");
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (!section->composite || layer >= section->layer_count ||
            section->layers == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "复合壳结果层索引与截面不一致");
            return error->code;
        }
        use_local = (spec->el_print_global != 1);
        if (use_local) {
            if (local_values == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "缺少复合壳层局部结果数组，无法局部输出");
                return error->code;
            }
            orientation_index =
                section->layers[layer].orientation_index;
            if (orientation_index == CCX_INDEX_NONE) {
                orientation_index = section->orientation_index;
            }
            if (orientation_index != CCX_INDEX_NONE) {
                if (orientation_index < 0 ||
                    orientation_index >= model->orientation_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "复合壳层方向索引无效");
                    return error->code;
                }
                prefix = model->orientations[orientation_index].name;
            }
            if (prefix[0] != '\0') {
                snprintf(label, 256, "%s_shell_%010" PRId64, prefix,
                         element->id);
            } else {
                snprintf(label, 256, "_shell_%010" PRId64, element->id);
            }
        }
        *values = use_local ? &local_values[point_index * 6]
                            : &global_values[point_index * 6];
    } else {
        if (spec->el_print_global == 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*EL PRINT,GLOBAL=NO 局部输出仅支持复合壳单元：%"
                          PRId64, element->id);
            return error->code;
        }
        *values = &global_values[point_index * 6];
    }
    *local_mode = use_local;
    return CCX_OK;
}

/*
 * 按给定标题后缀写出单元积分点应力块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；label：块标题后缀
 * （"and time ..." 或模态标识）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_stress_labeled(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxStaticResult *result,
                                    const char *label, FILE *file,
                                    CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
                         " for set %s %s\n\n",
                   set_name, label) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value = NULL;
            char layer_label[256];
            int local_mode = 0;

            status = dat_point_values(
                model, spec, result, i, (size_t)offset + point,
                result->element_stress, result->element_local_stress,
                &value, &local_mode, layer_label, error);
            if (status != CCX_OK) {
                return status;
            }
            if (local_mode) {
                if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                     "%14.6E%14.6E%14.6E %-20.20s\n",
                               model->elements[i].id, point + 1, value[0],
                               value[1], value[2], value[3], value[4],
                               value[5], layer_label) == EOF) {
                    goto failure;
                }
            } else if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                        "%14.6E%14.6E%14.6E\n",
                                  model->elements[i].id, point + 1, value[0],
                                  value[1], value[2], value[3], value[4],
                                  value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应力块失败");
    return error->code;
}

/*
 * 在 .dat 文件中按给定时间写出单元积分点应力块。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_stress(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, double time,
                            FILE *file, CcxError *error)
{
    char label[64];

    format_output_time_label(time, label, sizeof(label));
    return write_dat_stress_labeled(model, spec, result, label, file, error);
}

/*
 * 在 .dat 文件中写出三维实体单元积分点的整体坐标块。
 * model：模型；spec：分析请求（提供 ELSET 过滤）；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK；打印集合含非三维实体单元、几何/形函数求值失败
 * 或写入失败返回相应错误码。
 * 坐标由单元参考构型节点坐标和积分点自然坐标处的形状函数插值得到，按单元
 * 和积分点逐行输出。
 */
int write_dat_coordinates(const CcxModel *model,
                          const CcxAnalysisSpec *spec, double time,
                          FILE *file, CcxError *error)
{
    char label[64];
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";
    size_t i;
    int include = 0;
    int status;

    format_output_time_label(time, label, sizeof(label));
    if (write_text(file, "\n global coordinates (elem, integ.pnt.,x,y,z)"
                         " for set %s %s\n\n",
                   set_name, label) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 坐标块失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        const CcxQuadratureRule *rule;
        CcxSolidGeometry geometry;
        double coordinates[CCX_MAX_ELEMENT_NODES][3];
        size_t point;
        int node;

        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (element->removed) {
            continue;
        }
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            ccx_element_type_is_axisymmetric(info->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "COORD 输出仅支持三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        for (node = 0; node < element->node_count; ++node) {
            const CcxNode *model_node =
                &model->nodes[element->node_index[node]];
            coordinates[node][0] = model_node->xyz[0];
            coordinates[node][1] = model_node->xyz[1];
            coordinates[node][2] = model_node->xyz[2];
        }
        status = ccx_solid_geometry_init(
            element->type, (const double (*)[3])coordinates,
            element->node_count, 1.0, &geometry, error);
        if (status != CCX_OK) {
            return status;
        }
        rule = ccx_solid_quadrature(element->type);
        if (rule == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "实体单元积分规则缺失：%" PRId64, element->id);
            return error->code;
        }
        for (point = 0; point < (size_t)rule->point_count; ++point) {
            CcxSolidShape shape;
            double xyz[3] = {0.0, 0.0, 0.0};
            int k;

            status = ccx_solid_shape_evaluate(
                &geometry, &rule->points[point], &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            for (node = 0; node < element->node_count; ++node) {
                for (k = 0; k < 3; ++k) {
                    xyz[k] += shape.shape[node] * coordinates[node][k];
                }
            }
            if (write_text(file,
                           "%10" PRId64 " %3zu%14.6E%14.6E%14.6E\n",
                           element->id, point + 1, xyz[0], xyz[1],
                           xyz[2]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入 .dat 坐标块失败");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出离心力块，按所选单元逐行输出元素号和 ω²。
 * model：模型；spec：分析请求；time：块标题中的分析步时间；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败或单元打印集合无效返回相应错误码。
 * 未施加 CENTRIF 载荷的单元输出 0；输出值为输入的角速度平方，不按分析步时间
 * 或振幅缩放；输出格式与官方 centrifugal force 块兼容。
 */
int write_dat_centrifugal(const CcxModel *model,
                          const CcxAnalysisSpec *spec, double time,
                          FILE *file, CcxError *error)
{
    size_t i;
    ccx_int dload_index;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n centrifugal force(element,omega square) for set %s"
                         " and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        double omega_squared = 0.0;

        if (model->elements[i].removed) {
            continue;
        }
        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        for (dload_index = 0; dload_index < model->dload_count;
             ++dload_index) {
            const CcxDistributedLoad *load = &model->dloads[dload_index];
            if (load->kind == CCX_DLOAD_CENTRIF &&
                load->element_index == (ccx_int)i) {
                omega_squared = load->omega_squared;
                break;
            }
        }
        if (write_text(file, "%10" PRId64 "%14.6E\n",
                       model->elements[i].id, omega_squared) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 离心力块失败");
    return error->code;
}

/*
 * 按给定标题后缀写出单元积分点总应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；label：块标题后缀
 * （"and time ..." 或模态标识）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_strain_labeled(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxStaticResult *result,
                                    const char *label, FILE *file,
                                    CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz)"
                         " for set %s %s\n\n",
                   set_name, label) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value = NULL;
            char layer_label[256];
            int local_mode = 0;

            status = dat_point_values(
                model, spec, result, i, (size_t)offset + point,
                result->element_strain, result->element_local_strain,
                &value, &local_mode, layer_label, error);
            if (status != CCX_OK) {
                return status;
            }
            if (local_mode) {
                if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                     "%14.6E%14.6E%14.6E %-20.20s\n",
                               model->elements[i].id, point + 1, value[0],
                               value[1], value[2], value[3], value[4],
                               value[5], layer_label) == EOF) {
                    goto failure;
                }
            } else if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                        "%14.6E%14.6E%14.6E\n",
                                  model->elements[i].id, point + 1, value[0],
                                  value[1], value[2], value[3], value[4],
                                  value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应变块失败");
    return error->code;
}

/*
 * 在 .dat 文件中按给定时间写出单元积分点总应变块。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_strain(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, double time,
                            FILE *file, CcxError *error)
{
    char label[64];

    format_output_time_label(time, label, sizeof(label));
    return write_dat_strain_labeled(model, spec, result, label, file, error);
}

/*
 * 按给定标题后缀写出单元积分点机械应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；label：块标题后缀
 * （"and time ..." 或模态标识）；file：输出文件；error：错误对象。
 * 机械应变取结果中的积分点机械应变数组；数组缺失时明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_mechanical_strain_labeled(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *result, const char *label, FILE *file,
    CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (result == NULL || result->element_mechanical_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少单元积分点机械应变结果，无法写出 ME 块");
        return error->code;
    }
    if (write_text(file,
                   "\n mechanical strains (elem, integ.pnt.,exx,eyy,ezz,"
                   "exy,exz,eyz) for set %s %s\n\n",
                   set_name, label) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value = NULL;
            char layer_label[256];
            int local_mode = 0;

            status = dat_point_values(
                model, spec, result, i, (size_t)offset + point,
                result->element_mechanical_strain,
                result->element_local_mechanical_strain,
                &value, &local_mode, layer_label, error);
            if (status != CCX_OK) {
                return status;
            }
            if (local_mode) {
                if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                     "%14.6E%14.6E%14.6E %-20.20s\n",
                               model->elements[i].id, point + 1, value[0],
                               value[1], value[2], value[3], value[4],
                               value[5], layer_label) == EOF) {
                    goto failure;
                }
            } else if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                        "%14.6E%14.6E%14.6E\n",
                                  model->elements[i].id, point + 1, value[0],
                                  value[1], value[2], value[3], value[4],
                                  value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 机械应变块失败");
    return error->code;
}

/*
 * 在 .dat 文件中按给定时间写出单元积分点机械应变块。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_mechanical_strain(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxStaticResult *result, double time,
                                FILE *file, CcxError *error)
{
    char label[64];

    format_output_time_label(time, label, sizeof(label));
    return write_dat_mechanical_strain_labeled(model, spec, result, label,
                                               file, error);
}

/*
 * 在 .dat 文件中写出等效塑性应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。线性弹性结果的等效塑性应变按零输出。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_peeq(const CcxModel *model,
                   const CcxAnalysisSpec *spec,
                   const CcxStaticResult *result, double time,
                   FILE *file, CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n equivalent plastic strain (elem, integ.pnt.,peeq)"
                         " for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            double value = 0.0;
            if (result->element_equivalent_plastic_strain != NULL) {
                value = result->element_equivalent_plastic_strain[
                    (size_t)offset + point];
            }
            if (write_text(file, "%10" PRId64 " %3zu%14.6E\n",
                           model->elements[i].id, point + 1, value) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 等效塑性应变块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出静力积分点内部能量密度块。
 * model：模型；spec：分析请求（提供 ELSET 过滤）；result：静力结果；
 * time：块标题时间；file：输出文件；error：错误对象。
 * 支持实体、壳、薄膜、梁和桁架单元；MASS/DCOUP/弹簧/阻尼器等无法获得
 * 积分点能量或参考体积的单元以及缺少能量数组时明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_energy_density(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result, double time,
                             FILE *file, CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (result == NULL || result->element_energy_density == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少单元积分点能量密度结果，无法写出 ENER 块");
        return error->code;
    }
    if (write_text(file,
                   "\n internal energy density (elem, integ.pnt.,energy) "
                   "for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);

        if (model->elements[i].removed) {
            continue;
        }
        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (info == NULL ||
            !ccx_static_energy_category_supported(info->category) ||
            result->element_ip_count[i] <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "静力能量输出无法获得该单元类别的能量：%" PRId64,
                          model->elements[i].id);
            return error->code;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i];
             ++point) {
            if (write_text(file, "%10" PRId64 " %3zu%14.6E\n",
                           model->elements[i].id, point + 1,
                           result->element_energy_density[
                               (size_t)offset + point]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 能量密度块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出静力逐单元内能或体积块。
 * model：模型；spec：分析请求；result：静力结果；time：块标题时间；
 * values：逐单元数值数组；title：块标题；file：输出文件；error：错误对象。
 * 支持实体、壳、薄膜、梁和桁架单元；其他无法获得能量/体积的单元、
 * 数组缺失或写入失败明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_static_element_block(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const CcxStaticResult *result,
                                          double time, const double *values,
                                          const char *title, FILE *file,
                                          CcxError *error)
{
    size_t i;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (result == NULL || values == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少静力逐单元能量或体积结果数组");
        return error->code;
    }
    if (write_text(file, "\n %s for set %s and time %14.7E\n\n",
                   title, set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);

        if (model->elements[i].removed) {
            continue;
        }
        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (info == NULL ||
            !ccx_static_energy_category_supported(info->category)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "静力能量/体积输出无法获得该单元类别的数据：%" PRId64,
                          model->elements[i].id);
            return error->code;
        }
        if (write_text(file, "%10" PRId64 " %13.6E\n",
                       model->elements[i].id, values[i]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 单元能量/体积块失败");
    return error->code;
}

/*
 * 写出静力 *EL PRINT,TOTALS 的选定集合单元总量块（ELSE/EVOL）。
 * model：模型；spec：分析请求；result：静力结果；time：输出时间；
 * values：逐单元值数组（内能或体积）；title：块标题；file：输出文件；
 * error：错误对象。函数按 ELSET 过滤并跳过已移除单元，求和后按旧程序总量块
 * 格式写出标题与数值行；缺少结果数组或值非有限时明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_static_total_block(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        const CcxStaticResult *result,
                                        double time, const double *values,
                                        const char *title, FILE *file,
                                        CcxError *error)
{
    size_t i;
    double total = 0.0;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (result == NULL || values == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少静力逐单元能量或体积结果数组");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);
        int include = 0;
        int status;

        if (model->elements[i].removed) {
            continue;
        }
        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (info == NULL ||
            !ccx_static_energy_category_supported(info->category)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "静力能量/体积总量输出无法获得该单元类别的数据：%"
                          PRId64,
                          model->elements[i].id);
            return error->code;
        }
        if (!isfinite(values[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "静力能量/体积总量含非有限值");
            return error->code;
        }
        total += values[i];
    }
    if (!isfinite(total)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "静力能量/体积总量含非有限值");
        return error->code;
    }
    if (write_text(file, "\n %s for set %s and time %14.7E\n\n",
                   title, set_name, time) == EOF ||
        write_text(file, "       %13.6E\n", total) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入 .dat 静力总量块失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 把接触从节点最终状态写入 .dat 文件。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 每条记录包含从节点号、激活/粘着标志、间隙、压力、物理切向应力和滑移。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_contact(const CcxModel *model,
                             const CcxStaticResult *result, FILE *file,
                             CcxError *error)
{
    ccx_int i;
    int has_node = 0;

    for (i = 0; i < result->contact_status_count; ++i) {
        if (!result->contact_statuses[i].surface_to_surface &&
            !result->contact_statuses[i].mortar) {
            has_node = 1;
            break;
        }
    }
    if (!has_node) {
        return CCX_OK;
    }
    if (write_text(file,
                   "\n contact status (slave node, active, stick, gap, "
                   "pressure, tx, ty, tz, slip)\n"
                   "     slave active stick          gap     pressure"
                   "            tx            ty            tz        slip\n")
        == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入接触状态表失败");
        return error->code;
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];
        ccx_int node_id;

        if (status->surface_to_surface) {
            continue;
        }
        node_id = model->nodes[status->slave_node_index].id;
        if (write_text(file,
                       "%10" PRId64 " %6d %5d %12.6E %12.6E"
                       " %12.6E %12.6E %12.6E %12.6E\n",
                       node_id, status->active, status->stick,
                       status->gap, status->pressure, status->traction[0],
                       status->traction[1], status->traction[2],
                       status->slip) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入接触状态失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按旧程序面接触输出约定由主面法向构造局部切向基：优先整体 x 轴在
 * 切平面上的投影，法向几乎沿 x 轴时改用整体 z 轴投影，t2 = normal × t1。
 * normal：单位主面法向；t1、t2：输出单位正交切向向量。
 */
static void dat_legacy_contact_basis(const double normal[3],
                                     double t1[3], double t2[3])
{
    double length;
    int a;

    if (1.0 - fabs(normal[0]) < 1.5231e-6) {
        t1[0] = -normal[2] * normal[0];
        t1[1] = -normal[2] * normal[1];
        t1[2] = 1.0 - normal[2] * normal[2];
    } else {
        t1[0] = 1.0 - normal[0] * normal[0];
        t1[1] = -normal[0] * normal[1];
        t1[2] = -normal[0] * normal[2];
    }
    length = sqrt(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]);
    if (!(length > 1.0e-20)) {
        t1[0] = 0.0;
        t1[1] = 1.0;
        t1[2] = 0.0;
        length = 1.0;
    }
    for (a = 0; a < 3; ++a) {
        t1[a] /= length;
    }
    t2[0] = normal[1] * t1[2] - normal[2] * t1[1];
    t2[1] = normal[2] * t1[0] - normal[0] * t1[2];
    t2[2] = normal[0] * t1[1] - normal[1] * t1[0];
}

/*
 * 把节点-面接触状态转换到旧程序 DAT 输出约定：相对位移投影到旧切向基，
 * 切向接触应力投影到旧切向基并取旧程序接触应力符号；未激活状态切向
 * 分量输出零。
 * contact：接触状态；rel1、rel2：输出相对位移切向分量；
 * tra1、tra2：输出切向接触应力分量。
 */
static void dat_legacy_contact_values(const CcxContactStatus *contact,
                                      double *rel1, double *rel2,
                                      double *tra1, double *tra2)
{
    double t1[3];
    double t2[3];
    double relative[3] = {0.0, 0.0, 0.0};
    double traction[3] = {0.0, 0.0, 0.0};
    int a;

    *rel1 = 0.0;
    *rel2 = 0.0;
    *tra1 = 0.0;
    *tra2 = 0.0;
    if (!contact->active) {
        return;
    }
    for (a = 0; a < 3; ++a) {
        relative[a] = contact->local_relative[0] * contact->tangent1[a] +
                      contact->local_relative[1] * contact->tangent2[a];
        traction[a] = contact->local_traction[0] * contact->tangent1[a] +
                      contact->local_traction[1] * contact->tangent2[a];
    }
    dat_legacy_contact_basis(contact->normal, t1, t2);
    *rel1 = relative[0] * t1[0] + relative[1] * t1[1] +
            relative[2] * t1[2];
    *rel2 = relative[0] * t2[0] + relative[1] * t2[1] +
            relative[2] * t2[2];
    *tra1 = -(traction[0] * t1[0] + traction[1] * t1[1] +
              traction[2] * t1[2]);
    *tra2 = -(traction[0] * t2[0] + traction[1] * t2[1] +
              traction[2] * t2[2]);
}

/*
 * 按从节点号升序（同节点号按原状态顺序）查找下一个通过过滤的节点-面
 * 接触状态，供旧程序兼容 DAT 输出排序。
 * model：模型；spec：分析请求；result：静力结果；have_last、last_id、
 * last_index：上一个已输出状态信息；found：输出状态索引或 CCX_INDEX_NONE；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，接触状态无效返回相应错误码。
 */
static int dat_legacy_next_node(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxStaticResult *result,
                                int have_last, ccx_int last_id,
                                ccx_int last_index, ccx_int *found,
                                CcxError *error)
{
    ccx_int i;
    ccx_int best = CCX_INDEX_NONE;
    ccx_int best_id = 0;

    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *contact = &result->contact_statuses[i];
        ccx_int node_id;
        int include = 0;
        int status;

        if (contact->surface_to_surface) {
            continue;
        }
        if (contact->slave_node_index < 0 ||
            (size_t)contact->slave_node_index >= (size_t)model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触状态的从节点索引越界");
            return error->code;
        }
        node_id = model->nodes[contact->slave_node_index].id;
        if (have_last &&
            (node_id < last_id ||
             (node_id == last_id && i <= last_index))) {
            continue;
        }
        status = contact_print_selected(model, spec, contact, &include,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (best == CCX_INDEX_NONE || node_id < best_id ||
            (node_id == best_id && i < best)) {
            best = i;
            best_id = node_id;
        }
    }
    *found = best;
    return CCX_OK;
}

/*
 * 按 *CONTACT PRINT 请求在 DAT 文件中写出接触位移、接触应力、逐从节点
 * 接触能块及其后的总量统计块。CDIS 块每行给出从节点号、法向相对接触
 * 位移（即间隙 COPEN）以及局部切向基下的两个相对位移分量；CSTR 块每行
 * 给出从节点号、接触压力以及局部切向基下的两个切向接触应力分量。未激活
 * 从节点仍输出，压力和切向应力为零；可通过 SLAVE/MASTER 面过滤记录。
 * 多步 NLGEOM 结果输出（contact_print_legacy 置位）时按旧程序切向基、
 * 切向应力符号和从节点号升序写出节点-面接触行。
 * 当 TOTALS=ONLY（contact_print_totals==2）时抑制 CDIS/CSTR 逐从节点块，
 * 仅由后续扩展接口写出总接触能及 CNUM/CF/CFN/CFS 统计块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，接触对无效或写入失败返回相应错误码。
 */
static int write_dat_contact_print(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxStaticResult *result, FILE *file,
                                   CcxError *error)
{
    ccx_int i;
    int status;
    int legacy = (spec->contact_print_legacy != 0) ? 1 : 0;
    char time_field[32];

    if (legacy) {
        format_fortran_e14_7(spec->step_time, time_field,
                             sizeof(time_field));
    } else {
        snprintf(time_field, sizeof(time_field), "%14.7E",
                 spec->step_time);
    }

    if (spec->contact_print_frequency == 0.0) {
        return CCX_OK;
    }
    if (spec->contact_print_cdis && spec->contact_print_totals != 2) {
        int has_node = 0;
        int has_surface = 0;

        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;

            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (contact->surface_to_surface) {
                has_surface = 1;
            } else {
                has_node = 1;
            }
        }
        if (has_node) {
            int write_status;

            if (legacy) {
                write_status = write_text(
                    file,
                    "\n relative contact displacement (slave node,"
                    "normal,tang1,tang2) for all contact elements and "
                    "time%s\n\n",
                    time_field);
            } else {
                write_status = write_text(
                    file,
                    "\n relative contact displacement (slave node,"
                    "normal,tang1,tang2) for all contact elements and "
                    "time %14.7E\n\n",
                    spec->step_time);
            }
            if (write_status == EOF) {
                goto failure;
            }
        }
        if (has_surface && write_text(
                file,
                "\n relative contact displacement (slave element+face,"
                "normal,tang1,tang2) for all contact elements and "
                "time %14.7E\n\n",
                spec->step_time) == EOF) {
            goto failure;
        }
        if (legacy && has_node) {
            int have_last = 0;
            ccx_int last_id = 0;
            ccx_int last_index = -1;
            ccx_int found;

            for (;;) {
                const CcxContactStatus *contact;
                double rel1;
                double rel2;
                double tra1;
                double tra2;

                status = dat_legacy_next_node(model, spec, result,
                                              have_last, last_id,
                                              last_index, &found, error);
                if (status != CCX_OK) {
                    return status;
                }
                if (found == CCX_INDEX_NONE) {
                    break;
                }
                contact = &result->contact_statuses[found];
                dat_legacy_contact_values(contact, &rel1, &rel2, &tra1,
                                          &tra2);
                (void)tra1;
                (void)tra2;
                if (write_text(
                        file,
                        "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                        model->nodes[contact->slave_node_index].id,
                        contact->gap, rel1, rel2) == EOF) {
                    goto failure;
                }
                last_id = model->nodes[contact->slave_node_index].id;
                last_index = found;
                have_last = 1;
            }
        }
        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;

            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (contact->surface_to_surface) {
                if (contact->slave_element_index < 0 ||
                    (size_t)contact->slave_element_index >=
                        (size_t)model->element_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "面面接触状态引用了无效的从面单元");
                    return error->code;
                }
                if (write_text(file,
                               "%10" PRId64 " %10d %13.6E %13.6E %13.6E\n",
                               model->elements[contact->slave_element_index]
                                   .id,
                               contact->slave_face, contact->gap,
                               contact->local_relative[0],
                               contact->local_relative[1]) == EOF) {
                    goto failure;
                }
            } else if (!legacy && write_text(
                           file,
                           "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                           model->nodes[contact->slave_node_index].id,
                           contact->gap, contact->local_relative[0],
                           contact->local_relative[1]) == EOF) {
                goto failure;
            }
        }
    }
    if (spec->contact_print_cstr && spec->contact_print_totals != 2) {
        int has_node = 0;
        int has_surface = 0;

        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;

            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (contact->surface_to_surface) {
                has_surface = 1;
            } else {
                has_node = 1;
            }
        }
        if (has_node) {
            int write_status;

            if (legacy) {
                write_status = write_text(
                    file,
                    "\n contact stress (slave node,press,tang1,tang2) "
                    "for all contact elements and time%s\n\n",
                    time_field);
            } else {
                write_status = write_text(
                    file,
                    "\n contact stress (slave node,press,tang1,tang2) "
                    "for all contact elements and time %14.7E\n\n",
                    spec->step_time);
            }
            if (write_status == EOF) {
                goto failure;
            }
        }
        if (has_surface && write_text(
                file,
                "\n contact stress (slave element+face,press,tang1,tang2) "
                "for all contact elements and time %14.7E\n\n",
                spec->step_time) == EOF) {
            goto failure;
        }
        if (legacy && has_node) {
            int have_last = 0;
            ccx_int last_id = 0;
            ccx_int last_index = -1;
            ccx_int found;

            for (;;) {
                const CcxContactStatus *contact;
                double rel1;
                double rel2;
                double tra1;
                double tra2;

                status = dat_legacy_next_node(model, spec, result,
                                              have_last, last_id,
                                              last_index, &found, error);
                if (status != CCX_OK) {
                    return status;
                }
                if (found == CCX_INDEX_NONE) {
                    break;
                }
                contact = &result->contact_statuses[found];
                dat_legacy_contact_values(contact, &rel1, &rel2, &tra1,
                                          &tra2);
                (void)rel1;
                (void)rel2;
                if (write_text(
                        file,
                        "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                        model->nodes[contact->slave_node_index].id,
                        contact->pressure, tra1, tra2) == EOF) {
                    goto failure;
                }
                last_id = model->nodes[contact->slave_node_index].id;
                last_index = found;
                have_last = 1;
            }
        }
        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;

            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (contact->surface_to_surface) {
                if (contact->slave_element_index < 0 ||
                    (size_t)contact->slave_element_index >=
                        (size_t)model->element_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "面面接触状态引用了无效的从面单元");
                    return error->code;
                }
                if (write_text(file,
                               "%10" PRId64 " %10d %13.6E %13.6E %13.6E\n",
                               model->elements[contact->slave_element_index]
                                   .id,
                               contact->slave_face, contact->pressure,
                               contact->local_traction[0],
                               contact->local_traction[1]) == EOF) {
                    goto failure;
                }
            } else if (!legacy && write_text(
                           file,
                           "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                           model->nodes[contact->slave_node_index].id,
                           contact->pressure, contact->local_traction[0],
                           contact->local_traction[1]) == EOF) {
                goto failure;
            }
        }
    }
    status = write_dat_contact_extended(model, spec, result, file, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 接触打印块失败");
    return error->code;
}

/*
 * 写出 .dat 文件，按请求包含节点位移、节点转角、节点温度、节点反力、单元
 * 应变、单元应力、离心力和等效塑性应变打印块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_file_core(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxStaticResult *result, FILE *file,
                               CcxError *error, int legacy_header,
                               int write_step_header,
                               int write_increment_header,
                               int step_number_override,
                               ccx_int increment_number)
{
    int status;
    int contact_print;
    int section_print;
    int preceding_print;
    int step_number =
        (step_number_override > 0)
            ? step_number_override
            : ((spec->output_step_number > 0) ? spec->output_step_number
                                              : 1);
    int has_print;

    section_print = (spec->section_print_count > 0) ? 1 : 0;
    contact_print = (spec->contact_print_frequency != 0.0 &&
                     (spec->contact_print_cdis ||
                      spec->contact_print_cstr ||
                      spec->contact_print_cels ||
                      spec->contact_print_cnum ||
                      spec->contact_print_cf ||
                      spec->contact_print_cfn ||
                      spec->contact_print_cfs)) ? 1 : 0;
    has_print =
        (spec->node_print_u || spec->node_print_rot || spec->node_print_nt ||
         spec->node_print_rf || spec->el_print_s || spec->el_print_e ||
         spec->el_print_me || spec->el_print_peeq || spec->el_print_cent ||
         spec->el_print_coord || spec->el_print_ener ||
         spec->el_print_else || spec->el_print_evol ||
         spec->node_print_request_count > 0 || contact_print ||
         section_print) ? 1 : 0;
    if (has_print) {
        if (legacy_header) {
            if (write_text(file,
                           "\n                        S T E P%8d\n\n\n"
                           "                                INCREMENT%6" PRId64
                           "\n",
                           step_number, increment_number) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入 .dat 步长头失败");
                return error->code;
            }
        } else {
            if (write_step_header) {
                if (write_text(file,
                               "\n                        S T E P%8d\n\n\n",
                               step_number) == EOF) {
                    ccx_error_set(error, CCX_ERR_IO, 0,
                                  "写入 .dat 步长头失败");
                    return error->code;
                }
            }
            if (write_increment_header) {
                if (!write_step_header &&
                    write_text(file, "\n") == EOF) {
                    ccx_error_set(error, CCX_ERR_IO, 0,
                                  "写入 .dat 增量分隔失败");
                    return error->code;
                }
                if (write_text(file,
                               "                                INCREMENT"
                               "%6" PRId64 "\n\n",
                               increment_number) == EOF) {
                    ccx_error_set(error, CCX_ERR_IO, 0,
                                  "写入 .dat 增量头失败");
                    return error->code;
                }
            }
        }
    }
    if (spec->node_print_request_count > 0) {
        ccx_int request_index;

        for (request_index = 0;
             request_index < spec->node_print_request_count;
             ++request_index) {
            const CcxNodePrintRequest *request =
                &spec->node_print_requests[request_index];
            CcxAnalysisSpec local = *spec;

            local.node_print_u = request->u;
            local.node_print_rot = request->rot;
            local.node_print_nt = request->nt;
            local.node_print_rf = request->rf;
            local.node_print_totals = request->totals;
            local.node_print_global = request->global;
            local.node_print_v = request->v;
            local.node_print_frequency = request->frequency;
            memcpy(local.node_print_nset, request->nset,
                   sizeof(local.node_print_nset));
            memcpy(local.node_print_timepoints, request->timepoints,
                   sizeof(local.node_print_timepoints));
            if (local.node_print_u) {
                status = write_dat_displacement(model, &local, result, file,
                                                error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_rot) {
                status = write_dat_rotation_values(
                    model, &local, result->rotations, 3, 0, local.step_time,
                    file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_rf && local.node_print_totals != 2) {
                status = write_dat_reaction(model, &local, result, file,
                                            error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_totals != 0) {
                status = write_dat_reaction_total(model, &local, result, file,
                                                  error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (local.node_print_nt) {
                status = write_dat_temperature(model, &local,
                                               local.step_time, 0, file,
                                               error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    } else {
        if (spec->node_print_u) {
            status = write_dat_displacement(model, spec, result, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->node_print_rot) {
            status = write_dat_rotation_values(
                model, spec, result->rotations, 3, 0, spec->step_time, file,
                error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->node_print_rf && spec->node_print_totals != 2) {
            status = write_dat_reaction(model, spec, result, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->node_print_totals != 0) {
            status =
                write_dat_reaction_total(model, spec, result, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->node_print_nt) {
            status = write_dat_temperature(model, spec, spec->step_time, 0,
                                           file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    if (spec->el_print_e) {
        status = write_dat_strain(model, spec, result, spec->step_time, file,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_me) {
        status = write_dat_mechanical_strain(model, spec, result,
                                             spec->step_time, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_s) {
        status = write_dat_stress(model, spec, result, spec->step_time, file,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_ener) {
        status = write_dat_energy_density(model, spec, result,
                                          spec->step_time, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_cent) {
        status = write_dat_centrifugal(model, spec, spec->step_time, file,
                                       error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_coord) {
        status = write_dat_coordinates(model, spec, spec->step_time, file,
                                       error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_peeq) {
        status = write_dat_peeq(model, spec, result, spec->step_time, file,
                                error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_else && spec->el_print_totals != 2) {
        status = write_dat_static_element_block(
            model, spec, result, spec->step_time,
            result->element_internal_energy,
            "internal energy (element, energy)", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_else && spec->el_print_totals != 0) {
        status = write_dat_static_total_block(
            model, spec, result, spec->step_time,
            result->element_internal_energy, "total internal energy", file,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_evol && spec->el_print_totals != 2) {
        status = write_dat_static_element_block(
            model, spec, result, spec->step_time, result->element_volume,
            "volume (element, volume)", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_evol && spec->el_print_totals != 0) {
        status = write_dat_static_total_block(
            model, spec, result, spec->step_time, result->element_volume,
            "total volume", file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (section_print) {
        preceding_print = (spec->node_print_u || spec->node_print_rot ||
                           spec->node_print_nt || spec->node_print_rf ||
                           spec->el_print_s || spec->el_print_e ||
                           spec->el_print_me || spec->el_print_peeq ||
                           spec->el_print_cent || spec->el_print_coord ||
                           spec->el_print_ener || spec->el_print_else ||
                           spec->el_print_evol) ? 1 : 0;
        status = write_dat_section_prints(model, spec, result,
                                          preceding_print, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (result->contact_status_count > 0) {
        status = write_dat_contact(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (contact_print) {
        status = write_dat_contact_print(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出单分析步 .dat 文件（兼容既有调用）：在结果块前写入传统步长与
 * INCREMENT 1 合并标题。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                   const CcxStaticResult *result, FILE *file,
                   CcxError *error)
{
    ccx_int increment = 1;

    if (result != NULL && result->is_nonlinear &&
        result->increment_count > 0) {
        increment = result->increment_count;
    }
    return write_dat_file_core(model, spec, result, file, error, 1, 1, 1,
                               0, increment);
}

/*
 * 写出稳态耦合单个增量结果块：可控制是否写 STEP 标题，并给定增量号。
 * model：模型；spec：带本增量温度覆盖与累计时间的分析请求副本；result：
 * 本增量结果；file：输出文件；step_number：分析步号；increment_number：
 * 增量号；write_step_header：1 写 STEP 标题，0 仅写 INCREMENT 头；error：
 * 错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回相应错误码。
 */
int write_dat_coupled_steady_increment(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       const CcxStaticResult *result,
                                       FILE *file, int step_number,
                                       ccx_int increment_number,
                                       int write_step_header,
                                       CcxError *error)
{
    return write_dat_file_core(model, spec, result, file, error, 0,
                               write_step_header, 1, step_number,
                               increment_number);
}

/*
 * 写出两步几何非线性静力分析某一步的逐增量 .dat 结果块：首次调用写出
 * STEP 标题，每个收敛增量写出独立 INCREMENT 头并使用累计步时间。
 * model：模型；spec：本步分析请求副本；result：本步结果；file：输出文件；
 * time_offset：本步之前累计的分析总时间；step_number：分析步号；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_nlgeom_increments(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxStaticResult *result, FILE *file,
                                double time_offset, int step_number,
                                CcxError *error)
{
    ccx_int k;
    int status;
    double frequency = 0.0;
    long long integer_frequency;
    int printed_any = 0;

    if (spec->node_print_u || spec->node_print_rot ||
        spec->node_print_nt || spec->node_print_rf || spec->node_print_v) {
        if (spec->node_print_frequency > 0.0 &&
            (frequency <= 0.0 ||
             spec->node_print_frequency < frequency)) {
            frequency = spec->node_print_frequency;
        }
    }
    if (spec->el_print_s || spec->el_print_e || spec->el_print_me ||
        spec->el_print_peeq || spec->el_print_cent ||
        spec->el_print_coord || spec->el_print_ener ||
        spec->el_print_else || spec->el_print_evol ||
        spec->el_print_totals) {
        if (spec->el_print_frequency > 0.0 &&
            (frequency <= 0.0 ||
             spec->el_print_frequency < frequency)) {
            frequency = spec->el_print_frequency;
        }
    }
    if (spec->contact_print_cdis || spec->contact_print_cstr ||
        spec->contact_print_cels || spec->contact_print_cnum ||
        spec->contact_print_cf || spec->contact_print_cfn ||
        spec->contact_print_cfs) {
        if (spec->contact_print_frequency > 0.0 &&
            (frequency <= 0.0 ||
             spec->contact_print_frequency < frequency)) {
            frequency = spec->contact_print_frequency;
        }
    }
    {
        ccx_int request_index;

        for (request_index = 0;
             request_index < spec->node_print_request_count;
             ++request_index) {
            double request_frequency =
                spec->node_print_requests[request_index].frequency;

            if (request_frequency > 0.0 &&
                (frequency <= 0.0 || request_frequency < frequency)) {
                frequency = request_frequency;
            }
        }
    }
    if (frequency <= 0.0) {
        frequency = 1.0;
    }
    integer_frequency = (long long)(frequency + 0.5);
    if (integer_frequency < 1) {
        integer_frequency = 1;
    }

    if (result->nl_snapshot_count <= 0 || result->nl_snapshots == NULL ||
        result->nl_snapshot_times == NULL) {
        CcxAnalysisSpec local = *spec;

        local.step_time = time_offset + spec->step_time;
        return write_dat_file_core(model, &local, result, file, error, 0,
                                   1, 1, step_number, 1);
    }
    for (k = 0; k < result->nl_snapshot_count; ++k) {
        CcxAnalysisSpec local = *spec;

        if (k != result->nl_snapshot_count - 1 &&
            integer_frequency > 1 &&
            ((long long)k + 1) % integer_frequency != 0) {
            continue;
        }
        local.output_step_number = step_number;
        local.step_time = time_offset + result->nl_snapshot_times[k];
        status = write_dat_file_core(
            model, &local, &result->nl_snapshots[k], file, error, 0,
            printed_any ? 0 : 1, 1, step_number, k + 1);
        if (status != CCX_OK) {
            return status;
        }
        printed_any = 1;
    }
    return CCX_OK;
}

/*
 * 写出单个模态或屈曲模态的 .dat 标题：模态号以及特征值、频率或屈曲因子。
 * result：特征值结果；mode：模态索引（从 0 开始）；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_eigen_mode_header(const CcxEigenResult *result,
                                       ccx_int mode, FILE *file,
                                       CcxError *error)
{
    if (result->is_buckling) {
        if (write_text(file,
                       "\n                        S T E P%8d\n\n\n"
                       "                        M O D E %10" PRId64
                       "  BUCKLING FACTOR %14.7E\n",
                       result->has_preload_result ? 2 : 1,
                       mode + 1, result->eigenvalues[mode]) == EOF) {
            goto failure;
        }
    } else {
        if (write_text(file,
                       "\n                        S T E P%8d\n\n\n"
                       "                        M O D E %10" PRId64
                       "  EIGENVALUE %14.7E  FREQUENCY %14.7E\n",
                       result->has_preload_result ? 2 : 1,
                       mode + 1, result->eigenvalues[mode],
                       result->frequencies[mode]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态或屈曲输出标题失败");
    return error->code;
}

/*
 * 生成模态 .dat 块标题后缀，包含模态号及特征值、频率或屈曲因子。
 * result：特征值结果；mode：模态索引（从 0 开始）；buffer：输出缓冲；
 * size：缓冲长度；长度不足时缓冲首字符置零。
 */
static void eigen_mode_label(const CcxEigenResult *result, ccx_int mode,
                             char *buffer, size_t size)
{
    int length;

    if (size == 0) {
        return;
    }
    if (result->is_buckling) {
        length = snprintf(buffer, size,
                          "and mode %" PRId64 ", buckling factor %14.7E",
                          mode + 1, result->eigenvalues[mode]);
    } else {
        length = snprintf(buffer, size,
                          "and mode %" PRId64
                          ", eigenvalue %14.7E, frequency %14.7E",
                          mode + 1, result->eigenvalues[mode],
                          result->frequencies[mode]);
    }
    if (length < 0 || (size_t)length >= size) {
        buffer[0] = '\0';
    }
}

/*
 * 写出指定模态或屈曲模态的全部请求 .dat 结果块：按 NSET 过滤的节点位移 U、
 * 节点转角 ROT 和按 ELSET 过滤的单元总应变 E、单元应力 S。输出频率使用
 * `*NODE PRINT`/`*EL PRINT` 的 FREQUENCY 选项，每 n 阶输出一次（从第 1 阶起）；
 * 频率为 0 时不写对应块。单元 S/E 来自按同一振型向量由线性静力单元结果
 * 逻辑预先计算的 mode_results。
 * model：模型；spec：分析请求；result：特征值结果；mode：模态索引（从 0
 * 开始）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元结果缺失或写入失败返回相应错误码。
 */
int write_dat_eigen_mode(const CcxModel *model,
                         const CcxAnalysisSpec *spec,
                         const CcxEigenResult *result, ccx_int mode,
                         FILE *file, CcxError *error)
{
    ccx_int mode_number = mode + 1;
    int node_due = eigen_mode_output_due(mode_number,
                                         spec->node_print_frequency);
    int element_due = eigen_mode_output_due(mode_number,
                                            spec->el_print_frequency);
    int has_node = node_due && (spec->node_print_u || spec->node_print_rot ||
                                spec->node_print_rf);
    int has_element = element_due && (spec->el_print_s || spec->el_print_e ||
                                      spec->el_print_me);
    size_t global_dof_count = (size_t)model->node_count * 6;
    const double *mode_shape;
    char label[160];
    int status;

    if (!has_node && !has_element) {
        return CCX_OK;
    }
    if (has_element && result->mode_results == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "模态或屈曲单元结果数组缺失，无法写出 S/E 块");
        return error->code;
    }
    mode_shape = &result->mode_shapes[(size_t)mode * global_dof_count];
    status = write_dat_eigen_mode_header(result, mode, file, error);
    if (status != CCX_OK) {
        return status;
    }
    eigen_mode_label(result, mode, label, sizeof(label));
    if (has_node && spec->node_print_u) {
        status = write_dat_dof3_block(
            model, spec, mode_shape, 6, 0, "displacements (vx,vy,vz)",
            "        node            vx            vy            vz", label,
            1, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_node && spec->node_print_rot) {
        status = write_dat_dof3_block(
            model, spec, mode_shape, 6, 3, "rotations (rotx,roty,rotz)",
            "        node           rotx           roty           rotz", label,
            0, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_node && spec->node_print_rf) {
        status = write_dat_reaction(model, spec, &result->mode_results[mode],
                                    file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_element && spec->el_print_e) {
        status = write_dat_strain_labeled(model, spec,
                                          &result->mode_results[mode], label,
                                          file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_element && spec->el_print_me) {
        status = write_dat_mechanical_strain_labeled(
            model, spec, &result->mode_results[mode], label, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_element && spec->el_print_s) {
        status = write_dat_stress_labeled(model, spec,
                                          &result->mode_results[mode], label,
                                          file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}
