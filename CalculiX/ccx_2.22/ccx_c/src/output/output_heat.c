/*
 * 结果输出：output_heat 源文件。
 * 按官方参考格式写出稳态热传导 .dat 温度、热生成与热流块及 .frd/.sta/.cvg。
 */

#include "output_internal.h"
#include <ctype.h>

/*
 * 把集合名称复制为大写文本，与旧程序 DAT 标题中的集合名大小写一致。
 * source：源名称；destination：输出缓冲区；size：缓冲区长度。
 */
static void heat_upper_name(const char *source, char *destination, size_t size)
{
    size_t i;

    if (size == 0) {
        return;
    }
    snprintf(destination, size, "%s", source != NULL ? source : "");
    for (i = 0; destination[i] != '\0'; ++i) {
        destination[i] = (char)toupper((unsigned char)destination[i]);
    }
}

/*
 * 判断单元是否包含在 *EL PRINT,ELSET 指定的输出集合中。
 * model：模型；spec：分析请求；element_index：单元数组索引；include：输出
 * 是否包含该单元；error：错误对象。
 * 返回值：成功返回 CCX_OK，集合不存在返回 CCX_ERR_MODEL。
 */
static int heat_element_selected(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 size_t element_index, int *include,
                                 CcxError *error)
{
    ccx_int set_index;
    ccx_int i;
    ccx_int element_id = model->elements[element_index].id;

    *include = 0;
    if (spec->el_print_elset[0] == '\0') {
        *include = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    for (i = 0; i < model->element_sets[set_index].count; ++i) {
        if (model->element_sets[set_index].ids[i] == element_id) {
            *include = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 判断瞬态热传导当前增量是否按打印频率输出。
 * increment：从 1 开始的增量号；frequency：输出频率，0 表示不输出。
 * 返回值：应输出返回 1，否则返回 0。
 */
static int heat_increment_due(ccx_int increment, double frequency)
{
    ccx_int step;

    if (!(frequency > 0.0)) {
        return 0;
    }
    step = (ccx_int)frequency;
    if (step <= 0) {
        return 0;
    }
    return (increment % step) == 0;
}

/*
 * 写出一个增量（或稳态结果）的 NT/RFL/HFL 打印块。
 * model：模型；spec：分析请求；temperature：节点温度；heat_generation：
 * 节点热生成；element_fluxes：积分点热流三分量；time：步时间；
 * include_nt、include_rfl、include_hfl：各分量的输出标志；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败或集合无效返回相应
 * 错误码。
 */
static int heat_write_dat_blocks(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 const double *temperature,
                                 const double *heat_generation,
                                 const double *element_fluxes,
                                 const ccx_int *ip_offset,
                                 const int *ip_count, double time,
                                 int include_nt, int include_rfl,
                                 int include_hfl, FILE *file,
                                 CcxError *error)
{
    char set_name[CCX_NAME_MAX];
    char time_field[32];
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    int status;

    format_fortran_e14_7(time, time_field, sizeof(time_field));
    if (include_nt || include_rfl) {
        status = printed_node_count(model, spec, &count, error);
        if (status != CCX_OK) {
            return status;
        }
        heat_upper_name(
            spec->node_print_nset[0] != '\0' ? spec->node_print_nset : "ALL",
            set_name, sizeof(set_name));
    }
    if (include_nt) {
        if (write_text(file,
                       "\n temperatures for set %s and time %s\n\n",
                       set_name, time_field) == EOF) {
            goto failure;
        }
        for (i = 0; i < count; ++i) {
            status = printed_node_at(model, spec, i, &node_index, error);
            if (status != CCX_OK) {
                return status;
            }
            if (write_text(file, "%10" PRId64 "%14.6E\n",
                           model->nodes[node_index].id,
                           temperature[node_index]) == EOF) {
                goto failure;
            }
        }
    }
    if (include_rfl) {
        if (write_text(file,
                       "\n heat generation for set %s and time %s\n\n",
                       set_name, time_field) == EOF) {
            goto failure;
        }
        for (i = 0; i < count; ++i) {
            status = printed_node_at(model, spec, i, &node_index, error);
            if (status != CCX_OK) {
                return status;
            }
            if (write_text(file, "%10" PRId64 "%14.6E\n",
                           model->nodes[node_index].id,
                           heat_generation[node_index]) == EOF) {
                goto failure;
            }
        }
    }
    if (include_hfl) {
        char element_set_name[CCX_NAME_MAX];

        heat_upper_name(
            spec->el_print_elset[0] != '\0' ? spec->el_print_elset : "ALL",
            element_set_name, sizeof(element_set_name));
        if (write_text(file,
                       "\n heat flux (elem, integ.pnt.,qx,qy,qz) for set%s"
                       " and time %s\n\n",
                       element_set_name, time_field) == EOF) {
            goto failure;
        }
        for (i = 0; i < (size_t)model->element_count; ++i) {
            int include = 0;
            int point;

            if (model->elements[i].removed) {
                continue;
            }
            status = heat_element_selected(model, spec, i, &include, error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            for (point = 0; point < ip_count[i]; ++point) {
                size_t base =
                    ((size_t)ip_offset[i] + (size_t)point) * 3;

                if (write_text(file,
                               "%10" PRId64 " %3d%14.6E%14.6E%14.6E\n",
                               model->elements[i].id, point + 1,
                               element_fluxes[base],
                               element_fluxes[base + 1],
                               element_fluxes[base + 2]) == EOF) {
                    goto failure;
                }
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入热传导 .dat 块失败");
    return error->code;
}

/*
 * 按参考格式写出热传导 DAT 块：稳态单增量或瞬态全部输出增量历史；
 * 每增量按 FREQUENCY 输出 NT/RFL/HFL，时间取各增量步时间。
 * model：模型；spec：分析请求；result：热结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败或集合无效返回相应错误码。
 */
static int write_dat_heat_file(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxHeatResult *result, FILE *file,
                               CcxError *error)
{
    int status;
    size_t node_count = (size_t)result->node_count;
    size_t total_ip = 0;
    int wrote_step = 0;

    if (!spec->node_print_nt && !spec->node_print_rfl &&
        !spec->el_print_hfl) {
        return CCX_OK;
    }
    if (result->element_ip_offset != NULL && result->element_count > 0) {
        total_ip = (size_t)result->element_ip_offset[result->element_count];
    }
    if (!result->transient) {
        if (write_text(file,
                       "\n                        S T E P%8d\n\n"
                       "\n                                INCREMENT %5d"
                       "\n\n",
                       1, 1) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入热分析 .dat 步长头失败");
            return error->code;
        }
        return heat_write_dat_blocks(
            model, spec, result->temperatures, result->heat_generation,
            result->element_fluxes, result->element_ip_offset,
            result->element_ip_count, result->time, spec->node_print_nt,
            spec->node_print_rfl, spec->el_print_hfl, file, error);
    }
    for (ccx_int index = 0; index < result->increment_count; ++index) {
        ccx_int increment = index + 1;
        int include_nt;
        int include_rfl;
        int include_hfl;
        const double *temperature;
        const double *heat_generation;
        const double *element_fluxes;

        include_nt = spec->node_print_nt &&
                     heat_increment_due(increment,
                                        spec->node_print_frequency);
        include_rfl = spec->node_print_rfl &&
                      heat_increment_due(increment,
                                         spec->node_print_frequency);
        include_hfl = spec->el_print_hfl &&
                      heat_increment_due(increment, spec->el_print_frequency);
        if (!include_nt && !include_rfl && !include_hfl) {
            continue;
        }
        if (!wrote_step) {
            if (write_text(file, "\n                        S T E P%8d\n\n",
                           1) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入热分析 .dat 步长头失败");
                return error->code;
            }
            wrote_step = 1;
        }
        if (write_text(file, "\n                                INCREMENT %5d"
                             "\n\n", (int)increment) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入热分析 .dat 增量头失败");
            return error->code;
        }
        temperature = result->increment_temperatures +
                      (size_t)index * node_count;
        heat_generation = result->increment_heat_generation +
                          (size_t)index * node_count;
        element_fluxes = result->increment_element_fluxes +
                         (size_t)index * total_ip * 3;
        status = heat_write_dat_blocks(
            model, spec, temperature, heat_generation, element_fluxes,
            result->element_ip_offset, result->element_ip_count,
            result->increment_times[index], include_nt, include_rfl,
            include_hfl, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出稳态热传导全部结果文件：.dat 打印块、仅含网格的 .frd、.sta 摘要行与
 * .cvg 表头。FRD 热结果输出未实现，*NODE FILE、*EL FILE 已在解析阶段拒绝。
 * model：模型；spec：分析请求；result：热结果；output_base：不含扩展名的
 * 输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_heat_results(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxHeatResult *result,
                                  const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_heat_file(model, spec, result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }
    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_mesh(model, file, error);
    if (status == CCX_OK && write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入热分析 FRD 结束标记失败");
        status = error->code;
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }
    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_sta_file(spec, NULL, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }
    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_cvg_file(NULL, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}
