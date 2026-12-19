/*
 * 结果输出：output_coupled 源文件。
 * 写出瞬态耦合温度-位移分析的多增量接触打印 DAT 块、仅含网格的 FRD、
 * 增量摘要 STA 与收敛 CVG 文件。
 */

#include "output_internal.h"
#include "contact.h"
#include <math.h>

/*
 * 接触打印行排序记录：节点号与对应接触状态指针。
 */
typedef struct CoupledContactRow {
    ccx_int node_id;
    const CcxContactStatus *status;
} CoupledContactRow;

/*
 * 比较两接触打印行按节点号升序。
 * left、right：CoupledContactRow 指针。返回值：标准 qsort 比较结果。
 */
static int coupled_contact_row_compare(const void *left, const void *right)
{
    const CoupledContactRow *a = (const CoupledContactRow *)left;
    const CoupledContactRow *b = (const CoupledContactRow *)right;

    if (a->node_id != b->node_id) {
        return (a->node_id < b->node_id) ? -1 : 1;
    }
    return 0;
}

/*
 * 判断增量是否按输出频率打印。
 * increment：从 1 开始的增量号；frequency：频率设置，0 表示关闭。
 * 返回值：应输出返回 1，否则返回 0。
 */
static int coupled_increment_due(ccx_int increment, double frequency)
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
 * 按旧程序格式写出单个增量的 CDIS 或 CSTRESS 块，仅包含激活的从节点行。
 * model：模型；spec：分析请求；statuses：本增量全部接触状态；count：状态数；
 * time：增量时间；kind：0 表示 CDIS，1 表示 CSTRESS；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或过滤错误返回相应错误码。
 */
static int coupled_write_contact_block(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       const CcxContactStatus *statuses,
                                       ccx_int count, double time, int kind,
                                       FILE *file, CcxError *error)
{
    CoupledContactRow *rows = NULL;
    size_t row_count = 0;
    size_t capacity = 0;
    ccx_int i;
    char time_field[32];

    if (count > 0) {
        rows = (CoupledContactRow *)malloc((size_t)count * sizeof(*rows));
        if (rows == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配耦合接触打印行数组失败");
            return error->code;
        }
        capacity = (size_t)count;
    }
    for (i = 0; i < count; ++i) {
        const CcxContactStatus *status = &statuses[i];
        int include = 0;
        int filter_status;

        if (!status->active || status->surface_to_surface) {
            continue;
        }
        filter_status = contact_print_selected(model, spec, status, &include,
                                               error);
        if (filter_status != CCX_OK) {
            free(rows);
            return filter_status;
        }
        if (!include) {
            continue;
        }
        if (status->slave_node_index < 0 ||
            status->slave_node_index >= model->node_count) {
            free(rows);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "耦合接触状态引用了无效从节点");
            return error->code;
        }
        if (row_count < capacity) {
            rows[row_count].node_id =
                model->nodes[status->slave_node_index].id;
            rows[row_count].status = status;
            ++row_count;
        }
    }
    if (row_count > 1) {
        qsort(rows, row_count, sizeof(*rows),
              coupled_contact_row_compare);
    }
    format_fortran_e14_7(time, time_field, sizeof(time_field));
    if (kind == 0) {
        if (write_text(file,
                       " relative contact displacement (slave node,"
                       "normal,tang1,tang2) for all contact elements and "
                       "time%s\n\n", time_field) == EOF) {
            free(rows);
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 CDIS 标题失败");
            return error->code;
        }
    } else {
        if (write_text(file,
                       " contact stress (slave node,press,tang1,tang2) for "
                       "all contact elements and time%s\n\n",
                       time_field) == EOF) {
            free(rows);
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 CSTRESS 标题失败");
            return error->code;
        }
    }
    for (i = 0; i < (ccx_int)row_count; ++i) {
        const CcxContactStatus *status = rows[i].status;

        if (kind == 0) {
            if (write_text(file,
                           "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                           rows[i].node_id, status->gap, 0.0, 0.0) == EOF) {
                free(rows);
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入耦合 CDIS 数据失败");
                return error->code;
            }
        } else if (write_text(file,
                              "%10" PRId64 " %13.6E %13.6E %13.6E\n",
                              rows[i].node_id, status->pressure, 0.0,
                              0.0) == EOF) {
            free(rows);
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 CSTRESS 数据失败");
            return error->code;
        }
    }
    free(rows);
    return CCX_OK;
}

/*
 * 写出耦合分析 DAT 文件：按 STEP/INCREMENT 头与指定频率输出 CDIS/CSTRESS
 * 块；本实现仅支持接触打印请求。
 * model：模型；spec：分析请求；result：耦合结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入错误返回相应错误码。
 */
static int write_dat_coupled_file(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxCoupledResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int inc;
    int any_print = spec->contact_print_cdis || spec->contact_print_cstr;
    int status;

    if (!any_print || !(spec->contact_print_frequency > 0.0)) {
        return CCX_OK;
    }
    if (write_text(file, "\n                        S T E P       1\n\n\n")
        == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入耦合 .dat 步长头失败");
        return error->code;
    }
    for (inc = 0; inc < result->increment_count; ++inc) {
        ccx_int increment_number = inc + 1;
        ccx_int offset = result->contact_offsets[inc];
        const CcxContactStatus *statuses =
            result->contact_history + offset;

        if (!coupled_increment_due(increment_number,
                                   spec->contact_print_frequency)) {
            continue;
        }
        if (write_text(file,
                       "                                INCREMENT%6" PRId64
                       "\n\n\n", increment_number) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 .dat 增量头失败");
            return error->code;
        }
        if (spec->contact_print_cdis) {
            status = coupled_write_contact_block(
                model, spec, statuses, result->contact_record_count,
                result->increment_times[inc], 0, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (spec->contact_print_cstr) {
            status = coupled_write_contact_block(
                model, spec, statuses, result->contact_record_count,
                result->increment_times[inc], 1, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (inc + 1 < result->increment_count &&
            write_text(file, "\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 .dat 块间空行失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 写出耦合分析 STA 摘要：表头与每个增量一行。
 * spec：分析请求；result：耦合结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_coupled_file(const CcxAnalysisSpec *spec,
                                  const CcxCoupledResult *result, FILE *file,
                                  CcxError *error)
{
    double previous_time = 0.0;
    ccx_int inc;

    (void)spec;
    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入耦合 .sta 文件失败");
        return error->code;
    }
    for (inc = 0; inc < result->increment_count; ++inc) {
        double time = result->increment_times[inc];
        double increment_time = time - previous_time;

        if (write_text(file,
                       "     1%11" PRId64 "     1%10" PRId64
                       "%14.6E%14.6E%14.6E\n",
                       (ccx_int)inc + 1,
                       (ccx_int)result->increment_iterations[inc],
                       time, time, increment_time) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入耦合 .sta 数据失败");
            return error->code;
        }
        previous_time = time;
    }
    return CCX_OK;
}

/*
 * 写出耦合分析 CVG 收敛摘要：表头与每增量力/热流相对残差。
 * result：耦合结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_coupled_file(const CcxCoupledResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int inc;

    if (write_text(file, "SUMMARY OF C0NVERGENCE INFORMATION\n"
                         "  STEP   INC  ATT   ITER     CONT.   RESID."
                         "        CORR.      RESID.      CORR.\n"
                         "                              EL.    FORCE"
                         "         DISP       FLUX        TEMP.\n"
                         "                              (#)     (%%)"
                         "           (%%)        (%%)        (%%)"
                         "         (%%) \n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入耦合 .cvg 文件失败");
        return error->code;
    }
    for (inc = 0; inc < result->increment_count; ++inc) {
        if (write_text(file,
                       "     1%6" PRId64 "%6d%8" PRId64
                       "%14.6E%14.6E%14.6E%14.6E%14.6E\n",
                       (ccx_int)inc + 1, 1,
                       (ccx_int)result->increment_iterations[inc], 0.0,
                       100.0 * result->increment_residuals[inc], 0.0,
                       100.0 * result->increment_flux_residuals[inc], 0.0)
            == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入耦合 .cvg 数据失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 写出瞬态耦合温度-位移分析的全部结果文件：.dat 接触打印块、.frd 网格、
 * .sta 增量摘要与 .cvg 收敛摘要。
 * model：模型；spec：分析请求；result：耦合结果；output_base：不含扩展名
 * 的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，打开/写入失败返回 CCX_ERR_IO。
 */
int ccx_output_write_coupled_results(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxCoupledResult *result,
                                     const char *output_base,
                                     CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_coupled_file(model, spec, result, file, error);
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
        ccx_error_set(error, CCX_ERR_IO, 0, "写入耦合 FRD 结束标记失败");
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
    status = write_sta_coupled_file(spec, result, file, error);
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
    status = write_cvg_coupled_file(result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}

/*
 * 为稳态耦合输出构造带本增量温度覆盖的局部分析请求。
 * model：模型；spec：原分析请求；result：稳态耦合结果；increment：增量索引；
 * local：输出局部请求；entries：调用者提供的温度记录数组；step_time：本
 * 增量累计时间；step_number：分析步号。
 * 返回值：无。函数修改 local 与 entries，不转移指针所有权。
 */
static void coupled_steady_output_spec(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       const CcxCoupledSteadyResult *result,
                                       ccx_int increment,
                                       CcxAnalysisSpec *local,
                                       CcxTemperatureEntry *entries,
                                       double step_time, int step_number)
{
    size_t i;

    *local = *spec;
    local->has_coupled = 0;
    local->coupled_steady_state = 0;
    local->static_coupled_steady_two_step = 0;
    local->has_static = 1;
    local->has_preload = 0;
    local->preload_from_static = 0;
    local->step_count = 1;
    local->output_step_number = step_number;
    local->step_time = step_time;
    for (i = 0; i < (size_t)model->node_count; ++i) {
        entries[i].node_index = (ccx_int)i;
        entries[i].value = result->increment_temperatures[
            (size_t)increment * (size_t)model->node_count + i];
    }
    local->temperatures = entries;
    local->temperature_count = model->node_count;
    local->temperature_capacity = (size_t)model->node_count;
}

/*
 * 写出稳态耦合分析的 DAT 文件：先写第一步（若为两步混合）再写稳态耦合
 * 各增量的 U/NT/S 等打印块，标题时间采用累计总时间。
 * model：模型；spec：分析请求；result：稳态耦合结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回相应错误码。
 */
static int write_dat_coupled_steady_file(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const CcxCoupledSteadyResult *result,
                                         FILE *file, CcxError *error)
{
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec local;
    CcxTemperatureEntry *entries = NULL;
    double offset = 0.0;
    int step_number = 1;
    ccx_int inc;
    int status;

    entries = (CcxTemperatureEntry *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*entries));
    if (entries == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态耦合输出温度记录失败");
        return error->code;
    }
    if (result->has_first_step) {
        apply_print_snapshot(&first_spec, &spec->preload_print);
        first_spec.temperatures = spec->preload_temperatures;
        first_spec.temperature_count = spec->preload_temperature_count;
        first_spec.temperature_capacity = spec->preload_temperature_capacity;
        first_spec.has_coupled = 0;
        first_spec.coupled_steady_state = 0;
        first_spec.static_coupled_steady_two_step = 0;
        first_spec.has_static = 1;
        first_spec.output_step_number = 1;
        first_spec.step_time =
            (spec->preload_static_time_period > 0.0)
                ? spec->preload_static_time_period
                : first_spec.step_time;
        offset = first_spec.step_time;
        step_number = 2;
        status = write_dat_file(model, &first_spec, &result->first_step,
                                file, error);
        if (status != CCX_OK) {
            free(entries);
            return status;
        }
    }
    for (inc = 0; inc < result->increment_count; ++inc) {
        coupled_steady_output_spec(
            model, spec, result, inc, &local, entries,
            offset + result->increment_times[inc], step_number);
        status = write_dat_coupled_steady_increment(
            model, &local, &result->increment_results[inc], file,
            step_number, inc + 1, inc == 0, error);
        if (status != CCX_OK) {
            free(entries);
            return status;
        }
    }
    free(entries);
    return CCX_OK;
}

/*
 * 写出稳态耦合分析的 FRD 文件：网格一次，随后按步与增量写结果块。
 * model：模型；spec：分析请求；result：稳态耦合结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回相应错误码。
 */
static int write_frd_coupled_steady_file(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const CcxCoupledSteadyResult *result,
                                         FILE *file, CcxError *error)
{
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec local;
    CcxTemperatureEntry *entries = NULL;
    double offset = 0.0;
    int step_number = 1;
    ccx_int inc;
    int status;

    entries = (CcxTemperatureEntry *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*entries));
    if (entries == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态耦合 FRD 输出温度记录失败");
        return error->code;
    }
    status = write_frd_mesh(model, file, error);
    if (status == CCX_OK && result->has_first_step) {
        apply_print_snapshot(&first_spec, &spec->preload_print);
        first_spec.has_coupled = 0;
        first_spec.has_static = 1;
        first_spec.output_step_number = 1;
        first_spec.step_time =
            (spec->preload_static_time_period > 0.0)
                ? spec->preload_static_time_period
                : first_spec.step_time;
        offset = first_spec.step_time;
        step_number = 2;
        status = write_frd_static_blocks(model, &first_spec,
                                         &result->first_step, file, error);
    }
    for (inc = 0; status == CCX_OK && inc < result->increment_count; ++inc) {
        coupled_steady_output_spec(
            model, spec, result, inc, &local, entries,
            offset + result->increment_times[inc], step_number);
        status = write_frd_static_blocks(model, &local,
                                         &result->increment_results[inc],
                                         file, error);
    }
    if (status == CCX_OK && write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入稳态耦合 FRD 结束标记失败");
        status = error->code;
    }
    free(entries);
    return status;
}

/*
 * 写出稳态耦合分析的 STA 摘要文件：按步和增量写累计时间、步内时间与
 * 增量时间。
 * spec：分析请求；result：稳态耦合结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_coupled_steady_file(const CcxAnalysisSpec *spec,
                                         const CcxCoupledSteadyResult *result,
                                         FILE *file, CcxError *error)
{
    double offset = 0.0;
    int step_number = 1;
    double previous = 0.0;
    ccx_int inc;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入稳态耦合 .sta 文件失败");
        return error->code;
    }
    if (result->has_first_step) {
        offset = (spec->preload_static_time_period > 0.0)
                     ? spec->preload_static_time_period
                     : 1.0;
        if (write_text(file,
                       "     1          1     1     1%14.6E%14.6E%14.6E\n",
                       offset, offset, offset) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入稳态耦合 .sta 数据失败");
            return error->code;
        }
        step_number = 2;
    }
    for (inc = 0; inc < result->increment_count; ++inc) {
        double local_time = result->increment_times[inc];
        double total_time = offset + local_time;
        double increment_time = local_time - previous;

        if (write_text(file,
                       "     %d%11" PRId64 "     1     1%14.6E%14.6E"
                       "%14.6E\n",
                       step_number, (ccx_int)inc + 1, total_time,
                       local_time, increment_time) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入稳态耦合 .sta 数据失败");
            return error->code;
        }
        previous = local_time;
    }
    return CCX_OK;
}

/*
 * 写出稳态耦合温度-位移分析的全部结果文件：.dat 打印块、.frd 网格与
 * 结果块、.sta 增量摘要和 .cvg 收敛摘要。
 * model：模型；spec：分析请求；result：稳态耦合结果；output_base：不含
 * 扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，打开或写入失败返回相应错误码。
 */
int ccx_output_write_coupled_steady_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxCoupledSteadyResult *result, const char *output_base,
    CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_coupled_steady_file(model, spec, result, file, error);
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
    status = write_frd_coupled_steady_file(model, spec, result, file, error);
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
    status = write_sta_coupled_steady_file(spec, result, file, error);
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
