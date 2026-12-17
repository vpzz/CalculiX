/*
 * 模态动力自适应时间步（DIRECT=NO/DELTMX）、TIME POINTS 强制落点与
 * STEADY STATE 稳态终止循环。
 */

#include "analysis_modal_internal.h"

/*
 * 在升序时间点数组中查找不大于给定时间的最大元素位置。
 * values：升序时间点数组；count：数组长度；time：查询时间。
 * 返回值：满足 values[k] <= time 的元素个数（0 到 count），该数值也对应
 * 旧程序 1 起始二分查找返回的最后一个不大于 time 的下标。
 */
static ccx_int modal_timepoint_count_le(const double *values, ccx_int count,
                                        double time)
{
    ccx_int low = 0;
    ccx_int high = count;

    while (low < high) {
        ccx_int middle = low + (high - low) / 2;

        if (values[middle] <= time) {
            low = middle + 1;
        } else {
            high = middle;
        }
    }
    return low;
}

/*
 * 在自适应循环开始时按旧程序 checktime 规则调整初始增量：若首个时间点
 * 早于初始增量则把初始增量缩短到该时间点，并推进下一个时间点索引。
 * set：时间点集；period：分析步总时间；initial_step：输入输出初始增量；
 * tmin_actual：实际时间单位的最小增量；inext：输入输出下一个时间点
 * 1 起始索引；itp：输出是否落在时间点；error：错误对象。
 * 返回值：成功返回 CCX_OK，时间点早于最小增量或为空返回错误码。
 */
static int modal_check_initial_timepoint(const CcxTimePointSet *set,
                                         double period,
                                         double *initial_step,
                                         double tmin_actual, ccx_int *inext,
                                         int *itp, CcxError *error)
{
    ccx_int id;
    ccx_int inew;
    double reftime;

    if (set == NULL || set->count <= 0) {
        *itp = 0;
        return CCX_OK;
    }
    id = modal_timepoint_count_le(set->values, set->count, 0.0);
    *inext = id + 1;
    reftime = *initial_step;
    inew = modal_timepoint_count_le(set->values, set->count, reftime) + 1;
    if (*inext == inew && inew <= set->count) {
        if (set->values[inew - 1] - reftime < 1.0e-6 * period) {
            ++inew;
        }
    }
    if (inew > *inext) {
        *initial_step = set->values[*inext - 1];
        ++(*inext);
        *itp = 1;
        if (*initial_step < tmin_actual) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*TIME POINTS 时间点早于 MODAL DYNAMIC 的最小增量");
            return error->code;
        }
    } else {
        *itp = 0;
    }
    return CCX_OK;
}

/*
 * 按旧程序 checkinclength 规则限制候选时间步：先限制到最大增量，再在
 * 即将越过下一个 TIME POINTS 时间点时缩短并记录 itp=1，最后限制到步末。
 * theta：当前归一化步时间；dtheta：输入输出归一化候选步长；
 * dthetaref：输入输出步长参考值；time_start：当前实际时间；
 * period：分析步总时间；tmax_norm、tmin_norm：归一化最大/最小步长；
 * set：时间点集（可为 NULL）；inext：输入输出下一个时间点 1 起始索引；
 * itp：输出是否命中时间点。
 */
static void modal_limit_increment(double theta, double *dtheta,
                                  double *dthetaref, double time_start,
                                  double period, double tmax_norm,
                                  double tmin_norm,
                                  const CcxTimePointSet *set,
                                  ccx_int *inext, int *itp)
{
    if (*dtheta > tmax_norm) {
        *dtheta = tmax_norm;
    }
    if (set != NULL && set->count > 0) {
        double reftime = time_start + (*dtheta) * period;
        ccx_int inew =
            modal_timepoint_count_le(set->values, set->count, reftime) + 1;
        int reduce_increment = 0;

        if (*inext < set->count) {
            if (fabs((set->values[*inext - 1] - reftime) / period) <
                tmin_norm) {
                reduce_increment = 1;
            }
        }
        if (*inext < inew || reduce_increment) {
            *dtheta = (set->values[*inext - 1] - time_start) / period;
            ++(*inext);
            *itp = 1;
        } else {
            *itp = 0;
        }
    } else {
        *itp = 0;
    }
    if (*dtheta > 1.0 - theta) {
        *dtheta = 1.0 - theta;
        *dthetaref = *dtheta;
    }
}

/*
 * 计算稳态终止判据的最大节点平移位移绝对值并检查有限性。
 * model：模型；u_global：整体自由度位移数组。
 * 返回值：最大平移位移绝对值；出现非有限值时返回错误码。
 */
static int modal_max_translation(const CcxModel *model,
                                 const double *u_global, double *resultmax,
                                 CcxError *error)
{
    size_t node;
    double maximum = 0.0;

    for (node = 0; node < (size_t)model->node_count; ++node) {
        int component;

        for (component = 0; component < 3; ++component) {
            double value = u_global[node * 6 + (size_t)component];

            if (!isfinite(value)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态模态动力位移出现非有限值");
                return error->code;
            }
            if (fabs(value) > maximum) {
                maximum = fabs(value);
            }
        }
    }
    *resultmax = maximum;
    return CCX_OK;
}

/*
 * 运行模态动力的自适应/稳态时间步循环：DIRECT=NO 时按 1.5 倍增长、
 * DELTMX 力增量限幅和时间点强制落点推进；STEADY STATE 时按相邻增量
 * 最大平移位移相对变化小于精度停止；DIRECT=YES 的稳态步保持固定步长。
 * loop：循环共享状态，见 CcxModalLoopContext；
 * increment_out：输出完成的总增量数；min_step_out、max_step_out：输出实际
 * 使用的实际时间最小/最大步长；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入/求解/内存错误返回相应错误码。
 */
int ccx_modal_run_variable_loop(CcxModalLoopContext *loop,
                                ccx_int *increment_out,
                                double *min_step_out, double *max_step_out,
                                CcxError *error)
{
    const CcxAnalysisSpec *spec = loop->spec;
    const CcxModel *model = loop->model;
    const CcxEigenResult *modes = loop->modes;
    CcxDynamicSystem *system = loop->system;
    CcxStaticResult *result = loop->result;
    int steady = spec->modal_dynamic_steady;
    int adaptive = (spec->modal_dynamic_direct == 0);
    double period = loop->period;
    double tmin_actual = spec->modal_dynamic_min_increment;
    double tmax_actual = spec->modal_dynamic_max_increment;
    double tmin_norm;
    double tmax_norm;
    double initial_actual = loop->initial_step;
    double dtheta;
    double dthetaref;
    double theta = 0.0;
    double time = 0.0;
    double min_used = 0.0;
    double max_used = 0.0;
    double precision = spec->modal_dynamic_precision;
    double resultmaxprev = 0.0;
    const CcxTimePointSet *timepoints = NULL;
    ccx_int tp_count = 0;
    ccx_int inext = 1;
    int itp = 0;
    ccx_int increment = 0;
    int converged = 0;
    double *free_load_prev = NULL;
    double *free_load_new = NULL;
    size_t free_allocation = (size_t)(loop->free_count > 0
                                          ? loop->free_count
                                          : 1);
    int status = CCX_OK;

    if (!(period > 0.0) || !isfinite(period) ||
        !(initial_actual > 0.0) || !isfinite(initial_actual)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "模态动力时间步参数无效");
        return error->code;
    }
    if (steady && (!(precision > 0.0) || !isfinite(precision))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DYNAMIC,STEADY STATE 相对位移精度必须为正");
        return error->code;
    }
    if (steady) {
        if (tmin_actual < 0.0) {
            tmin_actual = 1.0e-10;
        }
        if (tmax_actual < 1.0e-10) {
            tmax_actual = 1.0e30;
        }
    } else if (adaptive) {
        if (tmin_actual < 1.0e-10 * period) {
            tmin_actual = fmin(initial_actual, 1.0e-10 * period);
        }
        if (tmax_actual < 1.0e-10) {
            tmax_actual = 1.0e30;
        }
    }
    tmin_norm = tmin_actual / period;
    tmax_norm = tmax_actual / period;
    if (loop->timepoints != NULL) {
        if (!adaptive) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "时间点输出仅支持 *MODAL DYNAMIC,DIRECT=NO");
            return error->code;
        }
        timepoints = loop->timepoints;
        tp_count = timepoints->count;
    }
    if (adaptive) {
        status = modal_check_initial_timepoint(timepoints, period,
                                               &initial_actual, tmin_actual,
                                               &inext, &itp, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    dtheta = initial_actual / period;
    dthetaref = dtheta;
    free_load_prev = (double *)calloc(free_allocation,
                                      sizeof(*free_load_prev));
    free_load_new = (double *)calloc(free_allocation,
                                     sizeof(*free_load_new));
    if (free_load_prev == NULL || free_load_new == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配模态动力自适应载荷差分数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system->loads, 0.0, loop->free_count,
                             (ccx_int)loop->global_dof_count,
                             free_load_prev, NULL);

    while (1.0 - theta > 1.0e-6) {
        double time_start = time;
        double reltime;
        double t_new;
        double h;
        double step_used;
        int step_end;
        int due;
        ccx_int mode;
        ccx_int i;

        if (increment >= loop->max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "模态动力达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        ++increment;
        if (adaptive && increment != 1) {
            dtheta = dthetaref * 1.5;
            dthetaref = dtheta;
            modal_limit_increment(theta, &dtheta, &dthetaref, time_start,
                                  period, tmax_norm, tmin_norm, timepoints,
                                  &inext, &itp);
        }
        reltime = theta + dtheta;
        t_new = reltime * period;
        h = dtheta * period;
        dyn_evaluate_load_vector(model, &system->loads, t_new,
                                 loop->free_count,
                                 (ccx_int)loop->global_dof_count,
                                 free_load_new, loop->external);
        ccx_modal_project_forces(modes, loop->external, loop->mode_count,
                                 loop->global_dof_count, loop->f1);
        if (adaptive) {
            double fextmax = 0.0;
            double deltmx = spec->modal_dynamic_deltmx;

            for (i = 0; i < loop->free_count; ++i) {
                double difference =
                    fabs(free_load_new[i] - free_load_prev[i]);

                if (difference > fextmax) {
                    fextmax = difference;
                }
            }
            if (fextmax > deltmx &&
                ((itp == 1 && dtheta > tmin_norm) || itp == 0)) {
                dtheta = dtheta * deltmx / fextmax;
                dthetaref = dtheta;
                if (itp == 1) {
                    if (inext > 1) {
                        --inext;
                    }
                    itp = 0;
                }
                if (dtheta < tmin_norm) {
                    dtheta = tmin_norm;
                }
                if (dtheta > 1.0 - theta) {
                    dtheta = 1.0 - theta;
                    dthetaref = dtheta;
                }
                if (!(dtheta > 0.0) || !isfinite(dtheta)) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "模态动力自适应时间增量无效");
                    status = error->code;
                    goto cleanup;
                }
                reltime = theta + dtheta;
                t_new = reltime * period;
                h = dtheta * period;
                dyn_evaluate_load_vector(model, &system->loads, t_new,
                                         loop->free_count,
                                         (ccx_int)loop->global_dof_count,
                                         free_load_new, loop->external);
                ccx_modal_project_forces(modes, loop->external,
                                         loop->mode_count,
                                         loop->global_dof_count, loop->f1);
            }
        }
        if (loop->has_c_modal) {
            status = ccx_modal_integrate_coupled(
                loop->mode_count, loop->omega, loop->zeta, loop->c_modal, h,
                loop->f0, loop->f1, loop->q, loop->v, loop->a, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        } else {
            for (mode = 0; mode < loop->mode_count; ++mode) {
                status = ccx_modal_integrate_step(
                    loop->omega[mode], loop->zeta[mode], h, loop->f0[mode],
                    loop->f1[mode], &loop->q[mode], &loop->v[mode],
                    &loop->a[mode], error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
        ccx_modal_assemble_global(modes, loop->mode_count,
                                  loop->global_dof_count, loop->q, loop->v,
                                  loop->a, loop->u_global, loop->v_global,
                                  loop->a_global);
        theta += dtheta;
        time = t_new;
        step_used = h;
        if (increment == 1 || step_used < min_used) {
            min_used = step_used;
        }
        if (step_used > max_used) {
            max_used = step_used;
        }
        {
            double *swap = free_load_prev;

            free_load_prev = free_load_new;
            free_load_new = swap;
        }
        {
            double *swap = loop->f0;

            loop->f0 = loop->f1;
            loop->f1 = swap;
        }
        if (steady) {
            double resultmax = 0.0;
            double change;

            status = modal_max_translation(model, loop->u_global,
                                           &resultmax, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (resultmax == 0.0) {
                change = (resultmaxprev == 0.0) ? 0.0 : HUGE_VAL;
            } else {
                change = fabs((resultmax - resultmaxprev) / resultmax);
            }
            if (change < precision) {
                converged = 1;
            } else {
                resultmaxprev = resultmax;
            }
        }
        step_end = (1.0 - theta <= 1.0e-6);
        if (steady) {
            due = (loop->stride > 0 &&
                   (increment % loop->stride) == 0) ||
                  converged || step_end;
        } else if (tp_count > 0) {
            due = (itp == 1) || step_end ||
                  (loop->stride > 0 &&
                   (increment % loop->stride) == 0);
        } else {
            due = (loop->stride > 0 &&
                   (increment % loop->stride) == 0) ||
                  step_end;
        }
        if (due) {
            ccx_modal_extract_free(system, loop->u_global, loop->u_free);
            ccx_modal_extract_free(system, loop->v_global, loop->v_free);
            ccx_modal_extract_free(system, loop->a_global, loop->a_free);
            status = dyn_store_snapshot(
                model, system, result, loop->u_free, loop->v_free,
                loop->a_free, time, increment, loop->store_energy, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (converged) {
            break;
        }
    }
    *increment_out = increment;
    *min_step_out = min_used;
    *max_step_out = max_used;
    status = CCX_OK;

cleanup:
    free(free_load_new);
    free(free_load_prev);
    return status;
}
