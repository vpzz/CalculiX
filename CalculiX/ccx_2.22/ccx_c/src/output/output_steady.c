/*
 * 稳态谐响应结果输出：output_steady 源文件。
 * 写出 .dat 特征值表、各频率点模态参与坐标及复位移/转角/反力/应力/应变块，
 * 并生成网格 FRD、STA 摘要和 CVG 表头。
 */

#include "output_internal.h"

/*
 * 在 .dat 中写出稳态频响某频率点的模态参与坐标表。
 * modes：存储模态结果；result：稳态频响结果；frequency_index：频率点索引；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_write_participation(const CcxEigenResult *modes,
                                      const CcxSteadyStateResult *result,
                                      ccx_int frequency_index, FILE *file,
                                      CcxError *error)
{
    double frequency = result->frequencies[frequency_index];
    size_t base = (size_t)frequency_index * (size_t)result->mode_count;
    ccx_int mode;

    if (write_text(file,
                   "\nP A R T I C I P A T I O N   F A C T O R S   F O R   "
                   "F R E Q U E N C Y   %20.13E (CYCLES/TIME)\n\n"
                   "MODE NO    FREQUENCY               FACTOR\n"
                   "          (CYCLES/TIME)      REAL        IMAGINARY\n\n",
                   frequency) == EOF) {
        goto failure;
    }
    for (mode = 0; mode < result->mode_count; ++mode) {
        if (write_text(file, "%7" PRId64 "  %14.7E  %14.7E  %14.7E\n",
                       mode + 1, modes->frequencies[mode],
                       result->modal_factor_real[base + (size_t)mode],
                       result->modal_factor_imag[base + (size_t)mode]) ==
            EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0,
                  "写入稳态频响模态参与坐标块失败");
    return error->code;
}

/*
 * 在 .dat 中写出一个三分量节点向量块，数据采用每节点 6 自由度布局。
 * model：模型；spec：分析请求；values：节点状态数组；offset：分量偏移；
 * time：块标题中的频率（cycles/time）；title：块标题；columns：列标题；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int steady_write_vector_block(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const double *values, size_t offset,
                                     double time, const char *title,
                                     const char *columns, FILE *file,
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
    if (write_text(file, "\n %s for set %s and time %14.7E\n\n%s\n", title,
                   set_name, time, columns) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        const double *value;

        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        value = &values[(size_t)node_index * 6 + offset];
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id, value[0], value[1],
                       value[2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响节点向量块失败");
    return error->code;
}

/*
 * 按单个 *NODE PRINT 块请求写出稳态频响一个复部分的节点向量块。
 * model：模型；spec：分析请求；request：节点打印请求；displacement：
 * 复位移分量数组（实部或虚部）；reaction：复反力分量数组；time：块标题
 * 频率；file：输出文件；error：错误对象。按 U、ROT、RF 顺序写出请求分量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_write_node_print_request(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxSteadyNodePrint *request, const double *displacement,
    const double *reaction, double time, FILE *file, CcxError *error)
{
    CcxAnalysisSpec local_spec = *spec;
    int status;

    snprintf(local_spec.node_print_nset, sizeof(local_spec.node_print_nset),
             "%s", request->nset);
    local_spec.node_print_u = request->u;
    local_spec.node_print_rot = request->rot;
    local_spec.node_print_rf = request->rf;
    local_spec.step_time = time;
    if (request->u) {
        status = steady_write_vector_block(
            model, &local_spec, displacement, 0, time,
            "displacements (vx,vy,vz)",
            "        node            vx            vy            vz", file,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (request->rot) {
        status = write_dat_rotation_values(model, &local_spec, displacement,
                                           6, 3, time, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (request->rf) {
        status = steady_write_vector_block(
            model, &local_spec, reaction, 0, time, "forces (fx,fy,fz)",
            "        node            fx            fy            fz", file,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出稳态频响一个频率点一个复部分（实部或虚部）的请求打印块。
 * model：模型；spec：分析请求；result：稳态频响结果；frequency_index：
 * 频率点索引；imaginary：0 写实部，1 写虚部；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_write_response_pass(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const CcxSteadyStateResult *result,
                                      ccx_int frequency_index,
                                      int imaginary, FILE *file,
                                      CcxError *error)
{
    size_t base = (size_t)frequency_index *
                  (size_t)model->node_count * 6;
    double time = result->frequencies[frequency_index];
    const double *displacement = imaginary
                                     ? &result->displacements_imag[base]
                                     : &result->displacements_real[base];
    const double *reaction = imaginary
                                 ? &result->reactions_imag[base]
                                 : &result->reactions_real[base];
    CcxAnalysisSpec local_spec = *spec;
    int status;
    ccx_int request_index;

    local_spec.step_time = time;
    if (spec->steady_node_print_count > 0) {
        for (request_index = 0;
             request_index < spec->steady_node_print_count;
             ++request_index) {
            status = steady_write_node_print_request(
                model, spec, &spec->steady_node_prints[request_index],
                displacement, reaction, time, file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    } else {
        CcxSteadyNodePrint fallback;

        memset(&fallback, 0, sizeof(fallback));
        snprintf(fallback.nset, sizeof(fallback.nset), "%s",
                 spec->node_print_nset);
        fallback.u = spec->node_print_u;
        fallback.rot = spec->node_print_rot;
        fallback.rf = spec->node_print_rf;
        status = steady_write_node_print_request(
            model, spec, &fallback, displacement, reaction, time, file,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_e || spec->el_print_s || spec->el_print_me) {
        CcxStaticResult linear_result;

        ccx_static_result_init(&linear_result);
        status = ccx_analysis_evaluate_linear_results(
            model, &local_spec, displacement, &linear_result, error);
        if (status != CCX_OK) {
            ccx_static_result_free(&linear_result);
            return status;
        }
        if (spec->el_print_e) {
            status = write_dat_strain(model, &local_spec, &linear_result,
                                      time, file, error);
        }
        if (status == CCX_OK && spec->el_print_me) {
            status = write_dat_mechanical_strain(
                model, &local_spec, &linear_result, time, file, error);
        }
        if (status == CCX_OK && spec->el_print_s) {
            status = write_dat_stress(model, &local_spec, &linear_result,
                                      time, file, error);
        }
        ccx_static_result_free(&linear_result);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出 HARMONIC=NO 非简谐周期响应一个时间点的请求打印块。
 * model：模型；spec：分析请求（含多个 *NODE PRINT 块请求）；displacement：
 * 该时间点整体节点位移（每节点 6 分量）；reaction：该时间点整体反力；
 * time：输出时间；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_write_nonharmonic_time_block(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const double *displacement, const double *reaction, double time,
    FILE *file, CcxError *error)
{
    int status;

    CcxSteadyNodePrint fallback;
    const CcxSteadyNodePrint *requests = spec->steady_node_prints;
    ccx_int request_count = spec->steady_node_print_count;

    if (request_count <= 0) {
        memset(&fallback, 0, sizeof(fallback));
        snprintf(fallback.nset, sizeof(fallback.nset), "%s",
                 spec->node_print_nset);
        fallback.u = spec->node_print_u;
        fallback.rot = spec->node_print_rot;
        fallback.rf = spec->node_print_rf;
        requests = &fallback;
        request_count = 1;
    }
    for (int r = 0; r < request_count; ++r) {
        const CcxSteadyNodePrint *request = &requests[r];
        CcxAnalysisSpec local_spec = *spec;
        size_t count = 0;
        size_t i;
        ccx_int node_index;
        char time_text[32];
        const char *set_name;

        snprintf(local_spec.node_print_nset,
                 sizeof(local_spec.node_print_nset), "%s", request->nset);
        set_name = (request->nset[0] != '\0') ? request->nset : "ALL";
        format_fortran_e14_7(time, time_text, sizeof(time_text));
        status = printed_node_count(model, &local_spec, &count, error);
        if (status != CCX_OK) {
            return status;
        }
        for (int component = 0; component < 3; ++component) {
            const char *title;
            size_t offset;
            const double *values;
            int enabled;

            if (component == 0) {
                title = "displacements (vx,vy,vz)";
                offset = 0;
                values = displacement;
                enabled = request->u;
            } else if (component == 1) {
                title = "rotations (rotx,roty,rotz)";
                offset = 3;
                values = displacement;
                enabled = request->rot;
            } else {
                title = "forces (fx,fy,fz)";
                offset = 0;
                values = reaction;
                enabled = request->rf;
            }
            if (!enabled) {
                continue;
            }
            if (write_text(file,
                           "\n %s for set %s and time %s\n\n",
                           title, set_name, time_text) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0,
                              "写入非简谐周期响应时间块头失败");
                return error->code;
            }
            for (i = 0; i < count; ++i) {
                const double *value;

                status = printed_node_at(model, &local_spec, i, &node_index,
                                         error);
                if (status != CCX_OK) {
                    return status;
                }
                value = &values[(size_t)node_index * 6 + offset];
                if (write_text(file,
                               "%10" PRId64 "%14.6E%14.6E%14.6E\n",
                               model->nodes[node_index].id, value[0],
                               value[1], value[2]) == EOF) {
                    ccx_error_set(error, CCX_ERR_IO, 0,
                                  "写入非简谐周期响应时间块节点行失败");
                    return error->code;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出稳态频响分析的 .dat、.frd、.sta 和 .cvg 文件。
 * model：模型；spec：分析请求；result：稳态频响结果；modes：存储模态结果；
 * output_base：不含扩展名的输出路径；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_steady_state_results(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const CcxSteadyStateResult *result,
                                          const CcxEigenResult *modes,
                                          const char *output_base,
                                          CcxError *error)
{
    FILE *file = NULL;
    int status;
    ccx_int l;
    int has_print = spec->node_print_u || spec->node_print_rot ||
                    spec->node_print_rf || spec->steady_node_print_count > 0 ||
                    spec->el_print_s ||
                    spec->el_print_e || spec->el_print_me;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_eigen_file(model, spec, modes, file, error);
    if (status == CCX_OK &&
        write_text(file, "\n                        S T E P       2\n\n") ==
            EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入稳态频响步长头失败");
        status = error->code;
    }
    if (result->is_nonharmonic) {
        for (l = 0; l < result->frequency_count && status == CCX_OK; ++l) {
            size_t base = (size_t)l * (size_t)model->node_count * 6;

            if (has_print) {
                status = steady_write_nonharmonic_time_block(
                    model, spec, &result->displacements_real[base],
                    &result->reactions_real[base],
                    result->frequencies[l], file, error);
            }
        }
    } else {
        for (l = 0; l < result->frequency_count && status == CCX_OK; ++l) {
            status = steady_write_participation(modes, result, l, file,
                                                error);
            if (status == CCX_OK && has_print) {
                status = steady_write_response_pass(model, spec, result, l, 0,
                                                    file, error);
            }
            if (status == CCX_OK && has_print) {
                status = steady_write_response_pass(model, spec, result, l, 1,
                                                    file, error);
            }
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
    status = write_frd_steady_file(model, spec, result, file, error);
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
