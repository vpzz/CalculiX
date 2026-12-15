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
static int open_output_file(const char *base, const char *suffix, FILE **file,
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
static int close_output_file(FILE *file, const char *name, CcxError *error)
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
 * 写出 .sta 静力步摘要文件；非线性静力按收敛增量逐行记录。
 * spec：分析请求；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_file(const CcxAnalysisSpec *spec,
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
 * result：动态结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_dynamic_file(const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    double previous_time = 0.0;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
        return error->code;
    }
    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        double time = result->dynamic_times[snapshot];
        double increment_time = time - previous_time;

        if (write_text(file,
                       "     1%11" PRId64 "     1     1%14.6E%14.6E%14.6E\n",
                       result->dynamic_increments[snapshot], time, time,
                       increment_time) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
            return error->code;
        }
        previous_time = time;
    }
    return CCX_OK;
}

/*
 * 写出 .cvg 收敛摘要表头；非线性静力按收敛增量记录迭代次数和相对残差。
 * result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_file(const CcxStaticResult *result, FILE *file,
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
        status = write_sta_dynamic_file(result, file, error);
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
 * 写出模态特征值或屈曲因子表到 .dat 文件。
 * model：模型；spec：分析请求；result：特征值结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_eigen_file(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxEigenResult *result, FILE *file,
                                CcxError *error)
{
    ccx_int mode;

    (void)model;
    (void)spec;
    if (result->is_buckling) {
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "     B U C K L I N G   F A C T O R   O U T P U T\n\n"
                       " MODE NO       BUCKLING\n"
                       "                FACTOR\n\n") == EOF) {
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
                       "\n                        S T E P       1\n\n\n"
                       "     E I G E N V A L U E   O U T P U T\n\n"
                       " MODE NO    EIGENVALUE                       FREQUENCY\n"
                       "                                     REAL PART"
                       "            IMAGINARY PART\n"
                       "                           (RAD/TIME)      "
                       "(CYCLES/TIME     (RAD/TIME)\n\n") == EOF) {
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
    }
    return CCX_OK;
}

/*
 * 写出一个模态振型的 FRD 节点位移块。
 * model：模型；result：特征值结果；mode：模态索引；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_mode_displacement(const CcxModel *model,
                                       const CcxEigenResult *result,
                                       ccx_int mode, FILE *file,
                                       CcxError *error)
{
    size_t i;
    size_t global_dof_count = (size_t)model->node_count * 6;
    const double *mode_shape =
        &result->mode_shapes[(size_t)mode * global_dof_count];

    if (write_text(file, " -4  DISP        4    1\n"
                         " -5  D1          1    2    1    0\n"
                         " -5  D2          1    2    2    0\n"
                         " -5  D3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, mode_shape[i * 6],
                       mode_shape[i * 6 + 1], mode_shape[i * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态振型失败");
    return error->code;
}

/*
 * 生成模态或屈曲结果文件：.dat 因子表、.frd 网格与可选振型、.sta 和 .cvg。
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
    status = write_dat_eigen_file(model, spec, result, file, error);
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
    if (status == CCX_OK && spec->node_file_u) {
        for (mode = 0; mode < result->mode_count && status == CCX_OK; ++mode) {
            status = write_frd_step_header(model, spec, file, error);
            if (status == CCX_OK) {
                status = write_frd_mode_displacement(model, result, mode,
                                                     file, error);
            }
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
