/*
 * 结果输出：output 源文件。
 */

#include "output_internal.h"

/*
 * 在基础路径后追加扩展名并打开输出文件。
 * base：不含扩展名的输出路径；suffix：扩展名，包含点号；file：输出文件指针地址；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，路径分配或打开失败返回 CCX_ERR_IO。
 */
int open_output_file(const char *base, const char *suffix, FILE **file,
                     CcxError *error)
{
    size_t length = strlen(base) + strlen(suffix) + 1;
    char *path = (char *)malloc(length);

    if (path == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配输出路径失败");
        return error->code;
    }
    snprintf(path, length, "%s%s", base, suffix);
    *file = fopen(path, "w");
    if (*file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "打开输出文件失败：%s", path);
        free(path);
        return error->code;
    }
    free(path);
    return CCX_OK;
}

/*
 * 检查并关闭输出文件，把写入错误转换为统一错误码。
 * file：待关闭文件；name：输出文件类别；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或关闭失败返回 CCX_ERR_IO。
 */
int close_output_file(FILE *file, const char *name, CcxError *error)
{
    int failed = ferror(file);

    if (fclose(file) != 0) {
        failed = 1;
    }
    if (failed) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 %s 文件失败", name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 输出 ASCII 二进制计算结果文件，检查每一步写入状态以便统一收尾。
 * stream：输出流；format：printf 格式串；后续参数：格式参数。
 * 返回值：成功返回 0；流已出错返回 EOF。
 */
int write_text(FILE *stream, const char *format, ...)
{
    va_list args;
    int status;

    va_start(args, format);
    status = vfprintf(stream, format, args);
    va_end(args);
    if (status < 0 || ferror(stream)) {
        return EOF;
    }
    return status;
}

/*
 * 判断模态或屈曲步的输出频率是否选中指定模态。
 * mode_index：从 1 开始的模态号；frequency：输出频率，n 表示从第 1 阶起
 * 每 n 阶输出一次，0 表示关闭逐模态输出。
 * 返回值：选中返回 1，否则返回 0。
 */
int eigen_mode_output_due(ccx_int mode_index, double frequency)
{
    ccx_int step;

    if (!(frequency >= 1.0) || mode_index < 1) {
        return 0;
    }
    step = (ccx_int)frequency;
    if (step < 1) {
        return 0;
    }
    return ((mode_index - 1) % step == 0) ? 1 : 0;
}

/*
 * 写出 .sta 静力步摘要文件；非线性静力按收敛增量逐行记录。
 * spec：分析请求；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_sta_file(const CcxAnalysisSpec *spec,
                   const CcxStaticResult *result, FILE *file,
                   CcxError *error)
{
    double time = spec->step_time;
    ccx_int i;
    double previous_time = 0.0;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
        return error->code;
    }
    if (result != NULL && result->history_count > 0) {
        for (i = 0; i < result->history_count; ++i) {
            double step_time = result->history_times[i];
            double increment_time = step_time - previous_time;
            if (write_text(file,
                           "     1%11" PRId64 "     1%11" PRId64
                           "%14.6E%14.6E%14.6E\n",
                           result->history_increments[i],
                           result->history_iterations[i], step_time,
                           step_time, increment_time) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
                return error->code;
            }
            previous_time = step_time;
        }
        return CCX_OK;
    }
    if (write_text(file,
                   "     1          1     1     1%14.6E%14.6E%14.6E\n",
                   time, time, time) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出动态分析的 STA 摘要文件，每个保存的输出时刻对应一行记录。
 * 多步模态动力按快照步号写出 STEP 列，并用前一分析步总时间把累计时间
 * 换算为局部分析步时间。
 * spec：分析请求；result：动态结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_dynamic_file(const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    double previous_time = 0.0;
    int previous_step = 0;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
        return error->code;
    }
    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        double time = result->dynamic_times[snapshot];
        int step_number =
            (result->dynamic_step_numbers != NULL)
                ? result->dynamic_step_numbers[snapshot]
                : ((result->dynamic_step_number > 0)
                       ? result->dynamic_step_number
                       : 1);
        double step_time = time;
        double increment_time;

        if (step_number == 3 && spec != NULL &&
            spec->has_previous_modal_dynamic) {
            step_time = time - spec->previous_modal_dynamic
                                   .modal_dynamic_time_period;
        }
        if (step_number != previous_step) {
            previous_time = 0.0;
            previous_step = step_number;
        }
        increment_time = step_time - previous_time;

        if (write_text(file,
                       "     %d%11" PRId64 "     1     1%14.6E%14.6E%14.6E\n",
                       step_number,
                       result->dynamic_increments[snapshot], time, step_time,
                       increment_time) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
            return error->code;
        }
        previous_time = step_time;
    }
    return CCX_OK;
}

/*
 * 写出 .cvg 收敛摘要表头；非线性静力按收敛增量记录迭代次数和相对残差。
 * result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_cvg_file(const CcxStaticResult *result, FILE *file,
                   CcxError *error)
{
    ccx_int i;

    if (write_text(file, "SUMMARY OF C0NVERGENCE INFORMATION\n"
                         "  STEP   INC  ATT   ITER     CONT.   RESID."
                         "        CORR.      RESID.      CORR.\n"
                         "                              EL.    FORCE"
                         "         DISP       FLUX        TEMP.\n"
                         "                              (#)     (%%)"
                         "           (%%)        (%%)        (%%)"
                         "         (%%) \n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .cvg 文件失败");
        return error->code;
    }
    if (result == NULL) {
        return CCX_OK;
    }
    for (i = 0; i < result->history_count; ++i) {
        if (write_text(file,
                       "     1%6" PRId64 "%6d%8" PRId64
                       "%14.6E%14.6E%14.6E%14.6E%14.6E\n",
                       result->history_increments[i], 1,
                       result->history_iterations[i], 0.0,
                       100.0 * result->history_residuals[i], 0.0, 0.0,
                       0.0) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入 .cvg 文件失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 生成阶段1全部结果文件：.dat、.frd、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：静力结果；output_base：不含扩展名的输出路径；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_results(const CcxModel *model, const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result,
                             const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (result->is_dynamic) {
        status = write_dat_dynamic_file(model, spec, result, file, error);
    } else {
        status = write_dat_file(model, spec, result, file, error);
    }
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
    if (result->is_dynamic) {
        status = write_frd_dynamic_file(model, spec, result, file, error);
    } else {
        status = write_frd_file(model, spec, result, file, error);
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
    if (result->is_dynamic) {
        status = write_sta_dynamic_file(spec, result, file, error);
    } else {
        status = write_sta_file(spec, result, file, error);
    }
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
    status = write_cvg_file(result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}

/*
 * 把预载步打印请求快照写入分析请求副本，供复用静态 DAT 写出函数。
 * target：分析请求副本；spec：当前分析请求（含预载打印快照）。
 * 返回值：无。函数修改 target 的打印分量、频率、集合/接触过滤、温度覆盖和
 * 步时间字段，不修改指针所有权或模型数据。
 */
void apply_print_snapshot(CcxAnalysisSpec *target,
                                 const CcxPreloadPrintSpec *snapshot)
{
    target->node_print_u = snapshot->node_print_u;
    target->node_print_rot = snapshot->node_print_rot;
    target->node_print_nt = snapshot->node_print_nt;
    target->node_print_rf = snapshot->node_print_rf;
    target->node_print_totals = snapshot->node_print_totals;
    target->node_print_global = snapshot->node_print_global;
    target->node_print_v = snapshot->node_print_v;
    target->node_print_requests = snapshot->node_print_requests;
    target->node_print_request_count =
        snapshot->node_print_request_count;
    target->node_print_request_capacity =
        snapshot->node_print_request_capacity;
    target->el_print_s = snapshot->el_print_s;
    target->el_print_e = snapshot->el_print_e;
    target->el_print_me = snapshot->el_print_me;
    target->el_print_peeq = snapshot->el_print_peeq;
    target->el_print_cent = snapshot->el_print_cent;
    target->el_print_coord = snapshot->el_print_coord;
    target->el_print_ener = snapshot->el_print_ener;
    target->el_print_else = snapshot->el_print_else;
    target->el_print_evol = snapshot->el_print_evol;
    target->el_print_elke = snapshot->el_print_elke;
    target->el_print_global = snapshot->el_print_global;
    target->node_file_u = snapshot->node_file_u;
    target->node_file_rot = snapshot->node_file_rot;
    target->node_file_nt = snapshot->node_file_nt;
    target->node_file_rf = snapshot->node_file_rf;
    target->node_file_pu = snapshot->node_file_pu;
    target->node_file_v = snapshot->node_file_v;
    target->node_file_frequency = snapshot->node_file_frequency;
    target->node_file_explicit = snapshot->node_file_explicit;
    memcpy(target->node_file_nset, snapshot->node_file_nset,
           sizeof(target->node_file_nset));
    target->el_file_s = snapshot->el_file_s;
    target->el_file_section_forces =
        snapshot->el_file_section_forces;
    target->el_file_e = snapshot->el_file_e;
    target->el_file_the = snapshot->el_file_the;
    target->el_file_me = snapshot->el_file_me;
    target->el_file_phs = snapshot->el_file_phs;
    target->el_file_peeq = snapshot->el_file_peeq;
    target->el_file_sdv = snapshot->el_file_sdv;
    target->el_file_noe = snapshot->el_file_noe;
    target->el_file_ener = snapshot->el_file_ener;
    target->el_file_frequency = snapshot->el_file_frequency;
    memcpy(target->el_file_elset, snapshot->el_file_elset,
           sizeof(target->el_file_elset));
    memcpy(target->el_file_nset, snapshot->el_file_nset,
           sizeof(target->el_file_nset));
    target->contact_file_cdisp = snapshot->contact_file_cdisp;
    target->contact_file_cstress = snapshot->contact_file_cstress;
    target->contact_file_cels = snapshot->contact_file_cels;
    target->contact_file_frequency = snapshot->contact_file_frequency;
    memcpy(target->contact_file_nset, snapshot->contact_file_nset,
           sizeof(target->contact_file_nset));
    target->node_print_frequency = snapshot->node_print_frequency;
    target->el_print_frequency = snapshot->el_print_frequency;
    memcpy(target->node_print_nset, snapshot->node_print_nset,
           sizeof(target->node_print_nset));
    memcpy(target->el_print_elset, snapshot->el_print_elset,
           sizeof(target->el_print_elset));
    target->contact_print_cdis = snapshot->contact_print_cdis;
    target->contact_print_cstr = snapshot->contact_print_cstr;
    target->contact_print_cels = snapshot->contact_print_cels;
    target->contact_print_cnum = snapshot->contact_print_cnum;
    target->contact_print_cf = snapshot->contact_print_cf;
    target->contact_print_cfn = snapshot->contact_print_cfn;
    target->contact_print_cfs = snapshot->contact_print_cfs;
    target->contact_print_totals = snapshot->contact_print_totals;
    target->contact_print_frequency =
        snapshot->contact_print_frequency;
    memcpy(target->contact_print_slave,
           snapshot->contact_print_slave,
           sizeof(target->contact_print_slave));
    memcpy(target->contact_print_master,
           snapshot->contact_print_master,
           sizeof(target->contact_print_master));
    memcpy(target->contact_print_nset,
           snapshot->contact_print_nset,
           sizeof(target->contact_print_nset));
    target->step_time = snapshot->step_time;
    target->has_static = 1;
    target->has_dynamic = 0;
}

/*
 * 把预载步打印请求快照与温度覆盖写入分析请求副本。
 * target：分析请求副本；spec：当前分析请求（含预载打印快照）。
 * 返回值：无。函数修改 target 的打印分量、频率、集合/接触过滤、温度覆盖和
 * 步时间字段，不修改指针所有权或模型数据。
 */
static void apply_preload_print_snapshot(CcxAnalysisSpec *target,
                                         const CcxAnalysisSpec *spec)
{
    apply_print_snapshot(target, &spec->preload_print);
    target->temperatures = (CcxTemperatureEntry *)spec->preload_temperatures;
    target->temperature_count = spec->preload_temperature_count;
}

/*
 * 写出两步线性静力分析的 .sta 摘要文件：第一步和第二步各写一行，累计
 * 总时间按步周期递增，步内时间为各自步周期。
 * first_period：第一静力步时间周期；second_period：第二静力步时间周期；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_two_static_file(double first_period,
                                     double second_period, FILE *file,
                                     CcxError *error)
{
    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF ||
        write_text(file,
                   "     1          1     1     1%14.6E%14.6E%14.6E\n",
                   first_period, first_period, first_period) == EOF ||
        write_text(file,
                   "     2          1     1     1%14.6E%14.6E%14.6E\n",
                   first_period + second_period, second_period,
                   second_period) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入两步静力 .sta 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 生成两步线性静力结果文件：.dat 依次写第一步和第二步打印块，.frd 网格
 * 只写一次后依次写两步结果块（步号 1/2，时间 1/2 为累计时间），.sta 写
 * 两行增量摘要，.cvg 写表头。第一步输出请求使用预载打印/文件快照，第二步
 * 使用当前分析请求；单步输出路径不受影响。
 * model：模型；spec：两步分析请求；first、second：两步静力结果；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_two_static_results(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        const CcxStaticResult *first,
                                        const CcxStaticResult *second,
                                        const char *output_base,
                                        CcxError *error)
{
    FILE *file = NULL;
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec second_spec = *spec;
    double first_period;
    double second_period;
    int status;

    apply_preload_print_snapshot(&first_spec, spec);
    first_spec.output_step_number = 1;
    first_spec.has_preload = 0;
    first_spec.static_two_step = 0;
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_period = first_spec.step_time;
    second_period = spec->step_time;
    second_spec.output_step_number = 2;
    second_spec.has_preload = 0;
    second_spec.static_two_step = 0;
    second_spec.preload_from_static = 0;
    second_spec.step_time = first_period + second_period;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_file(model, &first_spec, first, file, error);
    if (status == CCX_OK) {
        status = write_dat_file(model, &second_spec, second, file, error);
    }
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
    status = write_frd_two_static_file(model, &first_spec, first,
                                       &second_spec, second, file, error);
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
    status = write_sta_two_static_file(first_period, second_period, file,
                                       error);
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

/*
 * 写出几何非线性静力多分析步的 .sta 摘要文件：逐步逐收敛增量输出总时间、
 * 步内时间和增量时间。
 * time_offsets：每分析步起始累计时间数组；results：各步结果数组；
 * step_count：分析步数量；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_sta_geometric_steps_file(
    const double *time_offsets, const CcxStaticResult *const *results,
    int step_count, FILE *file, CcxError *error)
{
    int step_index;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入几何非线性 .sta 表头失败");
        return error->code;
    }
    for (step_index = 0; step_index < step_count; ++step_index) {
        const CcxStaticResult *result = results[step_index];
        double offset = time_offsets[step_index];
        double previous_time = 0.0;
        ccx_int k;

        if (result->history_count <= 0 ||
            result->history_times == NULL) {
            continue;
        }
        for (k = 0; k < result->history_count; ++k) {
            double local_time = result->history_times[k];
            double increment_time = local_time - previous_time;

            if (write_text(
                    file,
                    "     %d%11" PRId64 "     1%11" PRId64
                    "%14.6E%14.6E%14.6E\n",
                    step_index + 1,
                    (result->history_increments != NULL)
                        ? result->history_increments[k]
                        : (k + 1),
                    (result->history_iterations != NULL)
                        ? result->history_iterations[k]
                        : 1,
                    offset + local_time, local_time,
                    increment_time) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入几何非线性 .sta 记录失败");
                return error->code;
            }
            previous_time = local_time;
        }
    }
    return CCX_OK;
}

/*
 * 写出两步几何非线性静力分析的 .sta 摘要文件。
 * first_period：第一分析步时间周期；first、second：两步结果；file：输出
 * 文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_geometric_two_step_file(
    double first_period, const CcxStaticResult *first,
    const CcxStaticResult *second, FILE *file, CcxError *error)
{
    const double offsets[2] = {0.0, first_period};
    const CcxStaticResult *results[2] = {first, second};

    return write_sta_geometric_steps_file(offsets, results, 2, file, error);
}

/*
 * 写出三步几何非线性静力分析的 .sta 摘要文件。
 * first_period、second_period：前两分析步时间周期；first、second、third：
 * 三步结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_geometric_three_step_file(
    double first_period, double second_period,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const CcxStaticResult *third, FILE *file, CcxError *error)
{
    const double offsets[3] = {0.0, first_period,
                               first_period + second_period};
    const CcxStaticResult *results[3] = {first, second, third};

    return write_sta_geometric_steps_file(offsets, results, 3, file, error);
}

/*
 * 写出几何非线性静力多分析步的 .cvg 收敛摘要文件。
 * results：各步结果数组；step_count：分析步数量；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_cvg_geometric_steps_file(
    const CcxStaticResult *const *results, int step_count,
    FILE *file, CcxError *error)
{
    int step_index;

    if (write_text(file, "SUMMARY OF C0NVERGENCE INFORMATION\n"
                         "  STEP   INC  ATT   ITER     CONT.   RESID."
                         "        CORR.      RESID.      CORR.\n"
                         "                              EL.    FORCE"
                         "         DISP       FLUX        TEMP.\n"
                         "                              (#)     (%%)"
                         "           (%%)        (%%)        (%%)"
                         "         (%%) \n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0,
                      "写入几何非线性 .cvg 表头失败");
        return error->code;
    }
    for (step_index = 0; step_index < step_count; ++step_index) {
        const CcxStaticResult *result = results[step_index];
        ccx_int k;

        if (result->history_count <= 0) {
            continue;
        }
        for (k = 0; k < result->history_count; ++k) {
            if (write_text(
                    file,
                    "     %d%6" PRId64 "%6d%8" PRId64
                    "%14.6E%14.6E%14.6E%14.6E%14.6E\n",
                    step_index + 1,
                    (result->history_increments != NULL)
                        ? result->history_increments[k]
                        : (k + 1),
                    1,
                    (result->history_iterations != NULL)
                        ? result->history_iterations[k]
                        : 1,
                    0.0,
                    100.0 *
                        ((result->history_residuals != NULL)
                             ? result->history_residuals[k]
                             : 0.0),
                    0.0, 0.0, 0.0) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入几何非线性 .cvg 记录失败");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出两步几何非线性静力分析的 .cvg 收敛摘要文件。
 * first、second：两步结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_geometric_two_step_file(
    const CcxStaticResult *first, const CcxStaticResult *second,
    FILE *file, CcxError *error)
{
    const CcxStaticResult *results[2] = {first, second};

    return write_cvg_geometric_steps_file(results, 2, file, error);
}

/*
 * 写出三步几何非线性静力分析的 .cvg 收敛摘要文件。
 * first、second、third：三步结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_geometric_three_step_file(
    const CcxStaticResult *first, const CcxStaticResult *second,
    const CcxStaticResult *third, FILE *file, CcxError *error)
{
    const CcxStaticResult *results[3] = {first, second, third};

    return write_cvg_geometric_steps_file(results, 3, file, error);
}

/*
 * 当第二分析步未给出任何文件输出请求时，按旧程序输出请求跨分析步保持
 * 的语义继承第一分析步的 NODE FILE/EL FILE/CONTACT FILE 请求字段。
 * second：第二分析步请求副本（被修改）；first：第一分析步请求副本。
 */
void inherit_two_step_file_requests(CcxAnalysisSpec *second,
                                           const CcxAnalysisSpec *first)
{
    int node_file_has =
        second->node_file_u || second->node_file_rot ||
        second->node_file_nt || second->node_file_rf ||
        second->node_file_pu || second->node_file_v;
    int el_file_has =
        second->el_file_s || second->el_file_section_forces ||
        second->el_file_e || second->el_file_the || second->el_file_me ||
        second->el_file_phs || second->el_file_peeq ||
        second->el_file_sdv || second->el_file_noe ||
        second->el_file_ener;
    int contact_file_has =
        (second->contact_file_frequency == 0.0) ||
        (second->contact_file_frequency != 0.0 &&
         (second->contact_file_cdisp || second->contact_file_cstress ||
          second->contact_file_cels));

    if (!node_file_has && !second->node_file_explicit) {
        second->node_file_u = first->node_file_u;
        second->node_file_rot = first->node_file_rot;
        second->node_file_nt = first->node_file_nt;
        second->node_file_rf = first->node_file_rf;
        second->node_file_pu = first->node_file_pu;
        second->node_file_v = first->node_file_v;
        second->node_file_frequency = first->node_file_frequency;
        memcpy(second->node_file_nset, first->node_file_nset,
               sizeof(second->node_file_nset));
    }
    if (!el_file_has) {
        second->el_file_s = first->el_file_s;
        second->el_file_section_forces = first->el_file_section_forces;
        second->el_file_e = first->el_file_e;
        second->el_file_the = first->el_file_the;
        second->el_file_me = first->el_file_me;
        second->el_file_phs = first->el_file_phs;
        second->el_file_peeq = first->el_file_peeq;
        second->el_file_sdv = first->el_file_sdv;
        second->el_file_noe = first->el_file_noe;
        second->el_file_ener = first->el_file_ener;
        second->el_file_frequency = first->el_file_frequency;
        memcpy(second->el_file_elset, first->el_file_elset,
               sizeof(second->el_file_elset));
        memcpy(second->el_file_nset, first->el_file_nset,
               sizeof(second->el_file_nset));
    }
    if (!contact_file_has) {
        second->contact_file_cdisp = first->contact_file_cdisp;
        second->contact_file_cstress = first->contact_file_cstress;
        second->contact_file_cels = first->contact_file_cels;
        second->contact_file_frequency = first->contact_file_frequency;
        memcpy(second->contact_file_nset, first->contact_file_nset,
               sizeof(second->contact_file_nset));
    }
}

/*
 * 判断分析请求是否包含任何 DAT 打印请求。
 * spec：分析请求。
 * 返回值：存在节点、单元、接触或截面打印请求返回 1，否则返回 0。
 */
static int spec_has_dat_print(const CcxAnalysisSpec *spec)
{
    return (spec->node_print_u || spec->node_print_rot ||
            spec->node_print_nt || spec->node_print_rf ||
            spec->el_print_s || spec->el_print_e ||
            spec->el_print_me || spec->el_print_peeq ||
            spec->el_print_cent || spec->el_print_coord ||
            spec->el_print_ener || spec->el_print_else ||
            spec->el_print_evol ||
            spec->node_print_request_count > 0 ||
            spec->section_print_count > 0 ||
            (spec->contact_print_frequency != 0.0 &&
             (spec->contact_print_cdis || spec->contact_print_cstr ||
              spec->contact_print_cels ||
              spec->contact_print_cnum || spec->contact_print_cf ||
              spec->contact_print_cfn ||
              spec->contact_print_cfs)))
               ? 1
               : 0;
}

/*
 * 当后续分析步未给出任何 DAT 打印请求时，按旧程序输出请求跨分析步保持
 * 的语义继承前一分析步的有效打印请求字段。
 * target：当前分析步请求副本（被修改）；previous：前一分析步有效请求。
 * 返回值：无。
 */
void inherit_dat_print_requests(CcxAnalysisSpec *target,
                                       const CcxAnalysisSpec *previous)
{
    if (spec_has_dat_print(target)) {
        return;
    }
    target->node_print_u = previous->node_print_u;
    target->node_print_rot = previous->node_print_rot;
    target->node_print_nt = previous->node_print_nt;
    target->node_print_rf = previous->node_print_rf;
    target->node_print_totals = previous->node_print_totals;
    target->node_print_global = previous->node_print_global;
    target->node_print_v = previous->node_print_v;
    target->node_print_requests = previous->node_print_requests;
    target->node_print_request_count = previous->node_print_request_count;
    target->node_print_request_capacity =
        previous->node_print_request_capacity;
    target->node_print_frequency = previous->node_print_frequency;
    memcpy(target->node_print_nset, previous->node_print_nset,
           sizeof(target->node_print_nset));
    target->el_print_s = previous->el_print_s;
    target->el_print_e = previous->el_print_e;
    target->el_print_me = previous->el_print_me;
    target->el_print_peeq = previous->el_print_peeq;
    target->el_print_cent = previous->el_print_cent;
    target->el_print_coord = previous->el_print_coord;
    target->el_print_ener = previous->el_print_ener;
    target->el_print_else = previous->el_print_else;
    target->el_print_evol = previous->el_print_evol;
    target->el_print_elke = previous->el_print_elke;
    target->el_print_global = previous->el_print_global;
    target->el_print_frequency = previous->el_print_frequency;
    memcpy(target->el_print_elset, previous->el_print_elset,
           sizeof(target->el_print_elset));
    target->section_print_count = previous->section_print_count;
    target->section_prints = previous->section_prints;
    target->section_print_capacity = previous->section_print_capacity;
    target->contact_print_cdis = previous->contact_print_cdis;
    target->contact_print_cstr = previous->contact_print_cstr;
    target->contact_print_cels = previous->contact_print_cels;
    target->contact_print_cnum = previous->contact_print_cnum;
    target->contact_print_cf = previous->contact_print_cf;
    target->contact_print_cfn = previous->contact_print_cfn;
    target->contact_print_cfs = previous->contact_print_cfs;
    target->contact_print_totals = previous->contact_print_totals;
    target->contact_print_frequency = previous->contact_print_frequency;
    memcpy(target->contact_print_slave, previous->contact_print_slave,
           sizeof(target->contact_print_slave));
    memcpy(target->contact_print_master, previous->contact_print_master,
           sizeof(target->contact_print_master));
    memcpy(target->contact_print_nset, previous->contact_print_nset,
           sizeof(target->contact_print_nset));
}

/*
 * 生成两步几何非线性静力结果文件：.dat 逐步写出各收敛增量结果块及
 * 累计时间标题，.frd 逐步逐增量写出结果块，.sta 与 .cvg 逐增量记录。
 * model：模型；spec：两步分析请求；first、second：两步静力结果；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_geometric_two_step_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec second_spec = *spec;
    unsigned char *element_states = NULL;
    CcxModel first_model;
    CcxModel second_model;
    CcxElement *first_elements = NULL;
    CcxElement *second_elements = NULL;
    CcxNode *first_nodes = NULL;
    CcxNode *second_nodes = NULL;
    double first_period = spec->preload_static_time_period;
    double second_period = spec->static_time_period;
    int status;

    status = ccx_analysis_element_change_states(
        model, spec->preload_element_changes,
        spec->preload_element_change_count, spec->element_changes,
        spec->element_change_count, &element_states, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_create_step_model(
        model, element_states, &first_model, &first_elements, &first_nodes,
        error);
    if (status != CCX_OK) {
        free(element_states);
        return status;
    }
    status = ccx_analysis_create_step_model(
        model, element_states + (size_t)model->element_count, &second_model,
        &second_elements, &second_nodes, error);
    if (status != CCX_OK) {
        ccx_analysis_destroy_step_model(&first_model, first_elements,
                                        first_nodes);
        free(element_states);
        return status;
    }
    free(element_states);
    element_states = NULL;
    apply_preload_print_snapshot(&first_spec, spec);
    first_spec.output_step_number = 1;
    first_spec.has_preload = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_spec.step_time = first_period;
    first_spec.contact_print_legacy = 1;
    second_spec.output_step_number = 2;
    second_spec.has_preload = 0;
    second_spec.static_two_step = 0;
    second_spec.static_two_step_nlgeom = 0;
    second_spec.preload_from_static = 0;
    second_spec.step_time = second_period;
    second_spec.contact_print_legacy = 1;
    inherit_two_step_file_requests(&second_spec, &first_spec);
    inherit_dat_print_requests(&second_spec, &first_spec);

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_dat_nlgeom_increments(&first_model, &first_spec, first,
                                         file, 0.0, 1, error);
    if (status == CCX_OK) {
        status = write_dat_nlgeom_increments(
            &second_model, &second_spec, second, file, first_period, 2,
            error);
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_frd_nlgeom_two_step_file(
        &first_model, &first_spec, first, &second_model, &second_spec,
        second, first_period, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_sta_geometric_two_step_file(first_period, first, second,
                                               file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_cvg_geometric_two_step_file(first, second, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }

cleanup:
    ccx_analysis_destroy_step_model(&second_model, second_elements,
                                    second_nodes);
    ccx_analysis_destroy_step_model(&first_model, first_elements, first_nodes);
    return status;
}

/*
 * 生成三步几何非线性静力结果文件：.dat 逐步写出各收敛增量结果块及
 * 累计时间标题，.frd 逐步逐增量写出结果块，.sta 与 .cvg 逐增量记录；
 * 各步分别使用预载快照、第二分析步快照和当前分析步的打印/文件请求。
 * model：模型；spec：三步分析请求；first、second、third：三步静力结果；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_geometric_three_step_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const CcxStaticResult *third, const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec second_spec = *spec;
    CcxAnalysisSpec third_spec = *spec;
    unsigned char *element_states = NULL;
    CcxModel first_model;
    CcxModel second_model;
    CcxModel third_model;
    CcxElement *first_elements = NULL;
    CcxElement *second_elements = NULL;
    CcxElement *third_elements = NULL;
    CcxNode *first_nodes = NULL;
    CcxNode *second_nodes = NULL;
    CcxNode *third_nodes = NULL;
    double first_period = spec->preload_static_time_period;
    double second_period = spec->second_static_time_period;
    double third_period = spec->static_time_period;
    size_t element_count = (size_t)model->element_count;
    int status;

    status = ccx_analysis_element_change_states_three(
        model, spec->preload_element_changes,
        spec->preload_element_change_count, spec->second_element_changes,
        spec->second_element_change_count, spec->element_changes,
        spec->element_change_count, &element_states, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_create_step_model(
        model, element_states, &first_model, &first_elements, &first_nodes,
        error);
    if (status != CCX_OK) {
        free(element_states);
        return status;
    }
    status = ccx_analysis_create_step_model(
        model, element_states + element_count, &second_model,
        &second_elements, &second_nodes, error);
    if (status != CCX_OK) {
        ccx_analysis_destroy_step_model(&first_model, first_elements,
                                        first_nodes);
        free(element_states);
        return status;
    }
    status = ccx_analysis_create_step_model(
        model, element_states + element_count * 2, &third_model,
        &third_elements, &third_nodes, error);
    if (status != CCX_OK) {
        ccx_analysis_destroy_step_model(&second_model, second_elements,
                                        second_nodes);
        ccx_analysis_destroy_step_model(&first_model, first_elements,
                                        first_nodes);
        free(element_states);
        return status;
    }
    free(element_states);
    element_states = NULL;

    apply_preload_print_snapshot(&first_spec, spec);
    first_spec.output_step_number = 1;
    first_spec.has_preload = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.static_three_step_nlgeom = 0;
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_spec.step_time = first_period;
    first_spec.contact_print_legacy = 1;

    apply_print_snapshot(&second_spec, &spec->second_print);
    second_spec.temperatures =
        (CcxTemperatureEntry *)spec->second_temperatures;
    second_spec.temperature_count = spec->second_temperature_count;
    second_spec.output_step_number = 2;
    second_spec.has_preload = 0;
    second_spec.static_two_step = 0;
    second_spec.static_two_step_nlgeom = 0;
    second_spec.static_three_step_nlgeom = 0;
    second_spec.preload_from_static = 0;
    second_spec.step_count = 2;
    second_spec.step_time = second_period;
    second_spec.contact_print_legacy = 1;
    inherit_two_step_file_requests(&second_spec, &first_spec);
    inherit_dat_print_requests(&second_spec, &first_spec);

    third_spec.output_step_number = 3;
    third_spec.has_preload = 0;
    third_spec.static_two_step = 0;
    third_spec.static_two_step_nlgeom = 0;
    third_spec.static_three_step_nlgeom = 0;
    third_spec.preload_from_static = 0;
    third_spec.step_count = 3;
    third_spec.step_time = third_period;
    third_spec.contact_print_legacy = 1;
    inherit_two_step_file_requests(&third_spec, &second_spec);
    inherit_dat_print_requests(&third_spec, &second_spec);

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_dat_nlgeom_increments(&first_model, &first_spec, first,
                                         file, 0.0, 1, error);
    if (status == CCX_OK) {
        status = write_dat_nlgeom_increments(
            &second_model, &second_spec, second, file, first_period, 2,
            error);
    }
    if (status == CCX_OK) {
        status = write_dat_nlgeom_increments(
            &third_model, &third_spec, third, file,
            first_period + second_period, 3, error);
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_frd_nlgeom_three_step_file(
        &first_model, &first_spec, first, &second_model, &second_spec,
        second, &third_model, &third_spec, third, first_period,
        second_period, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_sta_geometric_three_step_file(
        first_period, second_period, first, second, third, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = write_cvg_geometric_three_step_file(first, second, third, file,
                                                 error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }

cleanup:
    ccx_analysis_destroy_step_model(&third_model, third_elements,
                                    third_nodes);
    ccx_analysis_destroy_step_model(&second_model, second_elements,
                                    second_nodes);
    ccx_analysis_destroy_step_model(&first_model, first_elements, first_nodes);
    return status;
}

/*
 * 写出模态特征值或屈曲因子表到 .dat 文件。
 * model：模型；spec：分析请求；result：特征值结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_dat_eigen_file(const CcxModel *model,
                         const CcxAnalysisSpec *spec,
                         const CcxEigenResult *result, FILE *file,
                         CcxError *error)
{
    ccx_int mode;
    int step_number = (result->step_number > 0)
                          ? result->step_number
                          : (result->has_preload_result ? 2 : 1);
    int status;

    (void)model;
    (void)spec;
    if (result->is_buckling) {
        if (write_text(file,
                       "\n                        S T E P%8d\n\n\n"
                       "     B U C K L I N G   F A C T O R   O U T P U T\n\n"
                       " MODE NO       BUCKLING\n"
                       "                FACTOR\n\n", step_number) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file, "%7" PRId64 "   %12.7E\n",
                           mode + 1, result->eigenvalues[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲因子失败");
                return error->code;
            }
        }
    } else {
        if (write_text(file,
                       "\n                        S T E P%8d\n\n\n"
                       "     E I G E N V A L U E   O U T P U T\n\n"
                       " MODE NO    EIGENVALUE                       FREQUENCY\n"
                       "                                     REAL PART"
                       "            IMAGINARY PART\n"
                       "                           (RAD/TIME)      "
                       "(CYCLES/TIME     (RAD/TIME)\n\n", step_number) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入模态输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file,
                           "%7" PRId64 "   %12.7E   %12.7E   %12.7E"
                           "   0.0000000E+00\n",
                           mode + 1, result->eigenvalues[mode],
                           result->omegas[mode],
                           result->frequencies[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入模态特征值失败");
                return error->code;
            }
        }
        status = write_dat_eigen_modal_mass(result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 生成模态或屈曲结果文件：.dat 因子表和按模态的 U/ROT/S/E 打印块、.frd 网格
 * 与按模态的 DISP/ROT/STRESS/TOSTRAIN 块、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：特征值结果；output_base：不含扩展名的输出路径；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_eigen_results(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxEigenResult *result,
                                   const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;
    ccx_int mode;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (result->has_prior_frequency && result->prior_frequency != NULL) {
        status = write_dat_eigen_file(model, spec, result->prior_frequency,
                                      file, error);
    }
    if (result->has_preload_result) {
        CcxAnalysisSpec preload_spec = *spec;

        if (status == CCX_OK) {
            apply_preload_print_snapshot(&preload_spec, spec);
            status = write_dat_file(model, &preload_spec,
                                    &result->preload_result, file, error);
        }
    }
    if (status == CCX_OK) {
        status = write_dat_eigen_file(model, spec, result, file, error);
    }
    if (status == CCX_OK) {
        for (mode = 0; mode < result->mode_count && status == CCX_OK;
             ++mode) {
            status = write_dat_eigen_mode(model, spec, result, mode, file,
                                          error);
        }
    }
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
    if (status == CCX_OK) {
        for (mode = 0; mode < result->mode_count && status == CCX_OK; ++mode) {
            status = write_frd_eigen_mode(model, spec, result, mode, file,
                                          error);
        }
    }
    if (status == CCX_OK &&
        write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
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

/*
 * 生成模态动力结果文件：.dat 先写出第一步特征值表（STEP 1），再按既有动力
 * 快照格式写出第二步模态动力位移/速度/反力等块（STEP 2）；.frd 写出网格与
 * 动力快照结果块；.sta 按快照增量记录；.cvg 写表头。
 * model：模型；spec：分析请求；result：模态动力结果；modes：存储的频率模态；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_modal_dynamic_results(const CcxModel *model,
                                           const CcxAnalysisSpec *spec,
                                           const CcxStaticResult *result,
                                           const CcxEigenResult *modes,
                                           const char *output_base,
                                           CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (modes->has_preload_result) {
        CcxAnalysisSpec preload_spec = *spec;

        apply_preload_print_snapshot(&preload_spec, spec);
        status = write_dat_file(model, &preload_spec, &modes->preload_result,
                                file, error);
    }
    if (status == CCX_OK) {
        status = write_dat_eigen_file(model, spec, modes, file, error);
    }
    if (status == CCX_OK) {
        status = write_dat_dynamic_file(model, spec, result, file, error);
    }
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
    status = write_frd_dynamic_file(model, spec, result, file, error);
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
    status = write_sta_dynamic_file(spec, result, file, error);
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
    status = write_cvg_file(result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}

/*
 * 生成静力预载+显式动力两步混合分析结果文件：第一静力步使用预载快照的
 * 文件/打印请求，第二显式步使用继承并合并频率后的请求；先写第一静力步
 * DAT/FRD 块，再写第二显式步块。
 * model：模型；spec：两步分析请求；first、second：静力与显式动力结果；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_static_explicit_results(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *first, const CcxStaticResult *second,
    const char *output_base, CcxError *error)
{
    CcxAnalysisSpec first_spec = *spec;
    CcxAnalysisSpec second_spec = *spec;
    FILE *file = NULL;
    int status;

    apply_print_snapshot(&first_spec, &spec->preload_print);
    first_spec.has_preload = 0;
    first_spec.preload_from_static = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.static_three_step_nlgeom = 0;
    first_spec.static_four_step_nlgeom = 0;
    first_spec.static_five_step_nlgeom = 0;
    first_spec.static_explicit_two_step = 0;
    first_spec.has_static = 1;
    first_spec.has_dynamic = 0;
    first_spec.dynamic_explicit = 0;
    first_spec.step_count = 1;
    first_spec.output_step_number = 1;
    first_spec.nlgeom = spec->preload_nlgeom;
    first_spec.step_time = spec->preload_print.step_time;
    second_spec.has_preload = 0;
    second_spec.preload_from_static = 0;
    second_spec.static_explicit_two_step = 0;
    second_spec.has_static = 0;
    second_spec.step_count = 2;
    second_spec.output_step_number = 2;
    second_spec.step_time = spec->dynamic_time_period;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_static_explicit_file(model, &first_spec, first,
                                            &second_spec, second, file,
                                            error);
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
    status = write_frd_static_explicit_file(model, &first_spec, first,
                                            &second_spec, second, file,
                                            error);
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
    status = write_sta_dynamic_file(&second_spec, second, file, error);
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
    status = write_cvg_file(second, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}
