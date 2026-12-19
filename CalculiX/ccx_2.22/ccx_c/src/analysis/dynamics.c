/*
 * 结构动力学：dynamics 源文件。
 */

#include "dynamics_internal.h"

/*
 * 执行隐式 HHT-α / Newmark 结构动力学时间积分。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、v_free、
 * a_free：初始自由方程状态；time_period：分析步总时间；stride：快照间隔；
 * store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
static int dyn_run_implicit(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error)
{
    const double alpha = spec->dynamic_alpha;
    const double gamma = 0.5 - alpha;
    const double beta = 0.25 * (1.0 - alpha) * (1.0 - alpha);
    double time = 0.0;
    double increment_size = spec->dynamic_initial_increment;
    /* 旧程序 DIRECT=NO 隐式动力在收敛后按 1.5 倍增长步长，首次收敛
     * 只置稳定标志不增长；DIRECT=1 保持输入固定步长。 */
    int adaptive_increment = spec->dynamic_direct ? 0 : 1;
    int istab = 0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 100000;
    double *f_old = NULL;
    double *f_new = NULL;
    double *rhs = NULL;
    double *u_pred = NULL;
    double *v_pred = NULL;
    double *u_new = NULL;
    double *a_new = NULL;
    double *v_new = NULL;
    double *temp = NULL;
    double *ma_pred = NULL;
    double *c_temp = NULL;
    double *k_uold = NULL;
    double *k_eff_solution = NULL;
    double *u_eval = NULL;
    double *global_u = NULL;
    double *newton_ref = NULL;
    double *newton_cur = NULL;
    int has_newton = 0;
    CcxSolverEntry *k_effective = NULL;
    size_t k_effective_count = 0;
    CcxSolverInfo solver_info;
    int status = CCX_OK;
    ccx_int i;

    if (!(increment_size > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "隐式动力学初始增量必须为正");
        return error->code;
    }
    increment_size = spec->dynamic_initial_increment;
    if (spec->dynamic_max_increment > 0.0 &&
        increment_size > spec->dynamic_max_increment) {
        increment_size = spec->dynamic_max_increment;
    }
    if (spec->dynamic_min_increment > 0.0 &&
        increment_size < spec->dynamic_min_increment) {
        increment_size = spec->dynamic_min_increment;
    }
    if (increment_size > time_period) {
        increment_size = time_period;
    }
    f_old = (double *)calloc((size_t)system->free_count, sizeof(*f_old));
    f_new = (double *)calloc((size_t)system->free_count, sizeof(*f_new));
    rhs = (double *)calloc((size_t)system->free_count, sizeof(*rhs));
    u_pred = (double *)calloc((size_t)system->free_count, sizeof(*u_pred));
    v_pred = (double *)calloc((size_t)system->free_count, sizeof(*v_pred));
    u_new = (double *)calloc((size_t)system->free_count, sizeof(*u_new));
    a_new = (double *)calloc((size_t)system->free_count, sizeof(*a_new));
    v_new = (double *)calloc((size_t)system->free_count, sizeof(*v_new));
    temp = (double *)calloc((size_t)system->free_count, sizeof(*temp));
    ma_pred = (double *)calloc((size_t)system->free_count, sizeof(*ma_pred));
    c_temp = (double *)calloc((size_t)system->free_count, sizeof(*c_temp));
    k_uold = (double *)calloc((size_t)system->free_count, sizeof(*k_uold));
    k_eff_solution = (double *)calloc((size_t)system->free_count,
                                      sizeof(*k_eff_solution));
    has_newton = dyn_model_has_newton(model);
    if (has_newton) {
        u_eval = (double *)calloc((size_t)system->free_count,
                                  sizeof(*u_eval));
        global_u = (double *)calloc(
            (size_t)(system->global_dof_count > 0
                         ? system->global_dof_count
                         : 1),
            sizeof(*global_u));
        newton_ref = (double *)calloc((size_t)system->free_count,
                                      sizeof(*newton_ref));
        newton_cur = (double *)calloc((size_t)system->free_count,
                                      sizeof(*newton_cur));
    }
    if (f_old == NULL || f_new == NULL || rhs == NULL || u_pred == NULL ||
        v_pred == NULL || u_new == NULL || a_new == NULL || v_new == NULL ||
        temp == NULL || ma_pred == NULL || c_temp == NULL || k_uold == NULL ||
        k_eff_solution == NULL ||
        (has_newton && (u_eval == NULL || global_u == NULL ||
                        newton_ref == NULL || newton_cur == NULL))) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配隐式动力学工作数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system->loads, 0.0, system->free_count,
                             system->global_dof_count, f_old, NULL);
    if (has_newton) {
        status = dyn_newton_load_vector(model, system, NULL, newton_ref, NULL,
                                        error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_expand_free_vector(system, u_free, global_u);
        status = dyn_newton_load_vector(model, system, global_u, newton_cur,
                                        NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < system->free_count; ++i) {
            f_old[i] += newton_cur[i] - newton_ref[i];
        }
    }
    while (time < time_period - 1.0e-12 * time_period) {
        double step = increment_size;
        double remaining = time_period - time;
        double cm;
        double cc;
        double ck;
        double gamma_over_beta_h;

        if (remaining < step) {
            step = remaining;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "隐式动力学达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        if (increment == 0 || step < min_time_step) {
            min_time_step = step;
        }
        if (step > max_time_step) {
            max_time_step = step;
        }
        cm = 1.0 / (beta * step * step);
        cc = (1.0 + alpha) * gamma / (beta * step);
        ck = 1.0 + alpha;
        gamma_over_beta_h = gamma / (beta * step);
        for (i = 0; i < system->free_count; ++i) {
            u_pred[i] = u_free[i] + step * v_free[i] +
                        step * step * (0.5 - beta) * a_free[i];
            v_pred[i] = v_free[i] + step * (1.0 - gamma) * a_free[i];
            if (has_newton) {
                /* 旧程序 newton.f 以当前（预测）构型计算质心/质量；预测位移
                 * 取等加速度外推 u + h*v + 0.5*h^2*a。 */
                u_eval[i] = u_free[i] + step * v_free[i] +
                            0.5 * step * step * a_free[i];
            }
        }
        if (has_newton) {
            dyn_expand_free_vector(system, u_eval, global_u);
            status = dyn_newton_load_vector(model, system, global_u,
                                            newton_cur, NULL, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        dyn_evaluate_load_vector(model, &system->loads, time + step,
                                 system->free_count,
                                 system->global_dof_count, f_new, NULL);
        if (has_newton) {
            for (i = 0; i < system->free_count; ++i) {
                f_new[i] += newton_cur[i] - newton_ref[i];
            }
        }
        dyn_matvec(system->mass, system->mass_count, system->free_count,
                   u_pred, ma_pred);
        for (i = 0; i < system->free_count; ++i) {
            temp[i] = (1.0 + alpha) *
                          (gamma_over_beta_h * u_pred[i] - v_pred[i]) +
                      alpha * v_free[i];
        }
        dyn_matvec(system->damping, system->damping_count, system->free_count,
                   temp, c_temp);
        dyn_matvec(system->stiffness, system->stiffness_count,
                   system->free_count, u_free, k_uold);
        for (i = 0; i < system->free_count; ++i) {
            rhs[i] = (1.0 + alpha) * f_new[i] - alpha * f_old[i] +
                     cm * ma_pred[i] + c_temp[i] + alpha * k_uold[i];
        }
        status = dyn_combine_entries(
            system->mass, system->mass_count, cm, system->damping,
            system->damping_count, cc, system->stiffness,
            system->stiffness_count, ck, &k_effective, &k_effective_count,
            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memset(&solver_info, 0, sizeof(solver_info));
        status = ccx_solver_spooles_solve(system->free_count, k_effective,
                                          k_effective_count, rhs,
                                          k_eff_solution, &solver_info, error);
        free(k_effective);
        k_effective = NULL;
        k_effective_count = 0;
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < system->free_count; ++i) {
            u_new[i] = k_eff_solution[i];
            a_new[i] = (u_new[i] - u_pred[i]) / (beta * step * step);
            v_new[i] = v_pred[i] + gamma * step * a_new[i];
            u_free[i] = u_new[i];
            v_free[i] = v_new[i];
            a_free[i] = a_new[i];
        }
        time += step;
        if (step == remaining) {
            time = time_period;
        }
        memcpy(f_old, f_new, (size_t)system->free_count * sizeof(*f_old));
        ++increment;
        if (adaptive_increment) {
            if (istab != 0) {
                increment_size *= 1.5;
                if (spec->dynamic_max_increment > 0.0 &&
                    increment_size > spec->dynamic_max_increment) {
                    increment_size = spec->dynamic_max_increment;
                }
                if (spec->dynamic_min_increment > 0.0 &&
                    increment_size < spec->dynamic_min_increment) {
                    increment_size = spec->dynamic_min_increment;
                }
            } else {
                istab = 1;
            }
        }
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free, v_free,
                                        a_free, time, increment, store_energy,
                                        error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    result->dynamic_critical_time_step = 0.0;
    status = CCX_OK;

cleanup:
    free(k_effective);
    free(newton_cur);
    free(newton_ref);
    free(global_u);
    free(u_eval);
    free(k_eff_solution);
    free(k_uold);
    free(c_temp);
    free(ma_pred);
    free(temp);
    free(v_new);
    free(a_new);
    free(u_new);
    free(v_pred);
    free(u_pred);
    free(rhs);
    free(f_new);
    free(f_old);
    return status;
}

/*
 * 执行显式中心差分结构动力学时间积分。
 * model：模型；spec：分析请求；system：动力系统；result：结果；u_free、v_free、
 * a_free：初始自由方程状态；time_period：分析步总时间；stride：快照间隔；
 * store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
static int dyn_run_explicit(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            CcxDynamicSystem *system,
                            CcxStaticResult *result, double *u_free,
                            double *v_free, double *a_free,
                            double time_period, ccx_int stride,
                            int store_energy, CcxError *error)
{
    double *mass_diagonal = NULL;
    double *f_new = NULL;
    double *kv = NULL;
    double *cv = NULL;
    double *u_new = NULL;
    double *v_half = NULL;
    double *v_new = NULL;
    double *a_new = NULL;
    double *rhs_new = NULL;
    CcxSolverEntry *mass_entries = NULL;
    size_t mass_entry_count = 0;
    CcxSolverInfo mass_info;
    int use_offset_mass = ccx_dynamics_model_has_beam_offset(model) ||
                          ccx_dynamics_model_has_shell_offset(model) ||
                          ccx_model_has_composite_shell_section(model);
    double stable;
    double step;
    double time = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 1000000;
    ccx_int i;
    int status = CCX_OK;

    if (use_offset_mass) {
        status = dyn_build_explicit_mass(model, system, &mass_entries,
                                         &mass_entry_count, &mass_diagonal,
                                         error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        status = dyn_build_lumped_free_mass(system, &mass_diagonal, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    stable = dyn_explicit_stable_step(system, mass_diagonal, error);
    if (error->code != CCX_OK) {
        free(mass_diagonal);
        return error->code;
    }
    result->dynamic_critical_time_step = stable;
    if (stable > 0.0) {
        step = 0.8 * stable;
        if (spec->dynamic_initial_increment > 0.0 &&
            spec->dynamic_initial_increment < step) {
            step = spec->dynamic_initial_increment;
        }
    } else {
        step = spec->dynamic_initial_increment;
        if (!(step > 0.0)) {
            step = time_period / 1000.0;
        }
    }
    if (spec->dynamic_max_increment > 0.0 && step > spec->dynamic_max_increment) {
        step = spec->dynamic_max_increment;
    }
    if (step > time_period) {
        step = time_period;
    }
    if (!(step > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "显式动力学时间增量必须为正");
        free(mass_diagonal);
        return error->code;
    }
    f_new = (double *)calloc((size_t)system->free_count, sizeof(*f_new));
    kv = (double *)calloc((size_t)system->free_count, sizeof(*kv));
    cv = (double *)calloc((size_t)system->free_count, sizeof(*cv));
    u_new = (double *)calloc((size_t)system->free_count, sizeof(*u_new));
    v_half = (double *)calloc((size_t)system->free_count, sizeof(*v_half));
    v_new = (double *)calloc((size_t)system->free_count, sizeof(*v_new));
    a_new = (double *)calloc((size_t)system->free_count, sizeof(*a_new));
    rhs_new = (double *)calloc((size_t)system->free_count, sizeof(*rhs_new));
    if (f_new == NULL || kv == NULL || cv == NULL ||
        u_new == NULL || v_half == NULL || v_new == NULL || a_new == NULL ||
        rhs_new == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配显式动力学工作数组失败");
        status = error->code;
        goto cleanup;
    }
    while (time < time_period - 1.0e-12 * time_period) {
        double h = step;
        double remaining = time_period - time;

        if (remaining < h) {
            h = remaining;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式动力学达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        if (increment == 0 || h < min_time_step) {
            min_time_step = h;
        }
        if (h > max_time_step) {
            max_time_step = h;
        }
        for (i = 0; i < system->free_count; ++i) {
            v_half[i] = v_free[i] + 0.5 * h * a_free[i];
        }
        for (i = 0; i < system->free_count; ++i) {
            u_new[i] = u_free[i] + h * v_half[i];
        }
        dyn_evaluate_load_vector(model, &system->loads, time + h,
                                 system->free_count,
                                 system->global_dof_count, f_new, NULL);
        dyn_matvec(system->stiffness, system->stiffness_count,
                   system->free_count, u_new, kv);
        dyn_matvec(system->damping, system->damping_count,
                   system->free_count, v_half, cv);
        if (use_offset_mass) {
            for (i = 0; i < system->free_count; ++i) {
                rhs_new[i] = f_new[i] - cv[i] - kv[i];
            }
            memset(&mass_info, 0, sizeof(mass_info));
            status = ccx_solver_spooles_solve(
                system->free_count, mass_entries, mass_entry_count, rhs_new,
                a_new, &mass_info, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (i = 0; i < system->free_count; ++i) {
                v_new[i] = v_half[i] + 0.5 * h * a_new[i];
            }
        } else {
            for (i = 0; i < system->free_count; ++i) {
                a_new[i] = (f_new[i] - cv[i] - kv[i]) / mass_diagonal[i];
                v_new[i] = v_half[i] + 0.5 * h * a_new[i];
            }
        }
        for (i = 0; i < system->free_count; ++i) {
            u_free[i] = u_new[i];
            v_free[i] = v_new[i];
            a_free[i] = a_new[i];
        }
        time += h;
        if (h == remaining) {
            time = time_period;
        }
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            status = dyn_store_snapshot(model, system, result, u_free, v_free,
                                        a_free, time, increment, store_energy,
                                        error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    status = CCX_OK;

cleanup:
    free(a_new);
    free(v_new);
    free(v_half);
    free(u_new);
    free(cv);
    free(kv);
    free(f_new);
    free(rhs_new);
    free(mass_entries);
    free(mass_diagonal);
    return status;
}

/*
 * 执行一个线性隐式或显式结构动力学分析步。
 * model：已解析模型；spec：分析请求；result：调用前初始化的结果；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 该入口支持线性弹性单元、*EQUATION 多点约束、零位移固定边界、
 * 初始位移/速度、Rayleigh 阻尼、阻尼器单元和 *AMPLITUDE 载荷。
 */
static int dyn_analyze_dynamic_impl(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxModel *preload_base_model,
                                    CcxStaticResult *preload_out,
                                    CcxStaticResult *result, CcxError *error)
{
    CcxDynamicSystem system;
    CcxStaticResult preload_result;
    double *u_free = NULL;
    double *v_free = NULL;
    double *a_free = NULL;
    double *f0 = NULL;
    double *rhs = NULL;
    double *kv = NULL;
    double *cv = NULL;
    double *newton_ref = NULL;
    double *newton_cur = NULL;
    double *global_u = NULL;
    double *local_stiffness = NULL;
    double *local_initial_stiffness = NULL;
    double *local_mass = NULL;
    double *local_damping = NULL;
    ccx_int *global_dof = NULL;
    CcxSolverEntry *dash_entries = NULL;
    CcxSolverEntry *initial_matrix = NULL;
    double *initial_solution = NULL;
    size_t dash_count = 0;
    size_t dash_capacity = 0;
    size_t k_capacity = 0;
    size_t initial_k_capacity = 0;
    size_t m_capacity = 0;
    ccx_int global_dof_count;
    size_t global_dof_size;
    ccx_int free_count;
    ccx_int stride;
    int store_energy;
    int has_preload;
    int status = CCX_OK;
    int i;
    size_t element_index;
    ccx_int q;
    double max_mass = 0.0;
    double mass_tolerance;
    double time_period;

    memset(&system, 0, sizeof(system));
    ccx_static_result_init(&preload_result);
    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持 *DYNAMIC 动力分析");
        return error->code;
    }
    if (spec == NULL || model == NULL || result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "动力学分析参数为空");
        return error->code;
    }
    if (ccx_model_has_membrane(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "薄膜单元仅支持静力分析（线性静力或 *STEP,NLGEOM），"
                      "暂不支持动力学分析");
        return error->code;
    }
    if (ccx_model_has_c3d8i(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "C3D8I 不协调模式实体单元暂不支持 *DYNAMIC 隐式或"
                      "显式动力分析（一致质量矩阵在内部模式空间秩亏）："
                      "C3D8I 单元需从动力模型移除或改用 C3D8/C3D8R");
        return error->code;
    }
    if (!spec->has_dynamic) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "当前分析步不是 *DYNAMIC");
        return error->code;
    }
    if (model->rigid_body_count > 0 && spec->dynamic_explicit) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*RIGID BODY 暂不支持显式动力学分析（多点约束集中质量"
                      "产生非对角耦合，无法保持对角质量路径）");
        return error->code;
    }
    if (spec->nlgeom) {
        status = dyn_validate_nlgeom_explicit(model, spec, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持 *PLASTIC、*HYPERELASTIC 或 *HYPERFOAM");
        return error->code;
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持非线性弹簧 (*SPRING,NONLINEAR)");
        return error->code;
    }
    if (model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持 *TIE 绑定");
        return error->code;
    }
    if (model->contact_pair_count > 0) {
        status = dyn_contact_validate(model, spec, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前阶段动力学不支持温度载荷");
        return error->code;
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，动力学只支持固定零位移");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_build_active_mask(model, &system.active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    global_dof_count = model->node_count * 6;
    global_dof_size = (size_t)global_dof_count;
    system.node_count = model->node_count;
    system.global_dof_count = global_dof_count;
    system.rayleigh_alpha = spec->rayleigh_alpha;
    system.rayleigh_beta = spec->rayleigh_beta;
    system.implicit_solid_mass = spec->dynamic_explicit ? 0 : 1;
    system.fixed = (unsigned char *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system.fixed));
    if (system.fixed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配固定自由度掩码失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->constraint_count;
         ++element_index) {
        ccx_int node = model->constraints[element_index].node_index;
        for (i = 0; i < 6; ++i) {
            if ((model->constraints[element_index].dof_mask &
                 (1U << (unsigned int)i)) != 0) {
                system.fixed[node * 6 + i] = 1;
            }
        }
    }
    status = dyn_build_dof_map(model, system.active, system.fixed,
                               &system.free_index, &system.expansions,
                               &system.free_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    free_count = system.free_count;
    system.mass_diagonal = (double *)calloc((size_t)free_count,
                                            sizeof(*system.mass_diagonal));
    system.lumped_global = (double *)calloc(
        global_dof_size > 0 ? global_dof_size : 1, sizeof(*system.lumped_global));
    local_stiffness = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_stiffness));
    local_initial_stiffness = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS *
        sizeof(*local_initial_stiffness));
    local_mass = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_mass));
    local_damping = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*local_damping));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (system.mass_diagonal == NULL || system.lumped_global == NULL ||
        local_stiffness == NULL || local_initial_stiffness == NULL ||
        local_mass == NULL || local_damping == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int local_i;
        int local_j;
        double row_sum;
        double total_mass = 0.0;
        double diagonal_sum = 0.0;
        int positive_row_sum = 1;

        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        dyn_element_global_dofs(element, global_dof);
        status = dyn_element_local_matrices(
            model, element, local_stiffness, local_mass, local_damping,
            system.implicit_solid_mass,
            spec->dynamic_explicit ? NULL : local_initial_stiffness, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_stiffness, local_count, global_dof, &system,
            &system.stiffness, &system.stiffness_count, &k_capacity, NULL,
            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (!spec->dynamic_explicit) {
            const double *initial_local =
                (info->category == CCX_CATEGORY_SOLID)
                    ? local_initial_stiffness
                    : local_stiffness;

            status = dyn_assemble_element_matrix(
                initial_local, local_count, global_dof, &system,
                &system.initial_stiffness, &system.initial_stiffness_count,
                &initial_k_capacity, NULL, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        status = dyn_assemble_element_matrix(
            local_mass, local_count, global_dof, &system, &system.mass,
            &system.mass_count, &m_capacity, system.mass_diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_damping, local_count, global_dof, &system, &dash_entries,
            &dash_count, &dash_capacity, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (local_i = 0; local_i < local_count; ++local_i) {
            row_sum = 0.0;
            for (local_j = 0; local_j < local_count; ++local_j) {
                row_sum += local_mass[local_i * local_count + local_j];
            }
            total_mass += row_sum;
            diagonal_sum += local_mass[local_i * local_count + local_i];
            if (!(row_sum > 0.0)) {
                positive_row_sum = 0;
            }
        }
        if (positive_row_sum || !(total_mass > 0.0) ||
            !(diagonal_sum > 0.0) ||
            info->category != CCX_CATEGORY_SOLID ||
            (info->family != CCX_SHAPE_QUAD8 &&
             info->family != CCX_SHAPE_HEX20)) {
            for (local_i = 0; local_i < local_count; ++local_i) {
                row_sum = 0.0;
                for (local_j = 0; local_j < local_count; ++local_j) {
                    row_sum += local_mass[local_i * local_count + local_j];
                }
                system.lumped_global[global_dof[local_i]] += row_sum;
            }
        } else {
            /*
             * 八节点 Serendipity 等二次单元角点一致质量行和可能为负，
             * 此时改用对角缩放（HRZ）集中质量保持总质量和非负节点质量。
             */
            double scale = total_mass / diagonal_sum;

            for (local_i = 0; local_i < local_count; ++local_i) {
                system.lumped_global[global_dof[local_i]] +=
                    local_mass[local_i * local_count + local_i] * scale;
            }
        }
    }
    if (model->contact_pair_count > 0 && !spec->dynamic_explicit) {
        status = dyn_contact_assemble(
            model, &system, &dash_entries, &dash_count, &dash_capacity,
            &k_capacity, &initial_k_capacity, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (spec->dynamic_explicit &&
        !ccx_dynamics_model_has_beam_offset(model) &&
        !ccx_dynamics_model_has_shell_offset(model) &&
        !ccx_model_has_composite_shell_section(model)) {
        double *lumped_free = NULL;
        CcxSolverEntry *mass_diag_entries = NULL;
        size_t diag_count = 0;

        status = dyn_build_lumped_free_mass(&system, &lumped_free, error);
        if (status == CCX_OK) {
            mass_diag_entries = (CcxSolverEntry *)calloc(
                (size_t)(free_count > 0 ? free_count : 1),
                sizeof(*mass_diag_entries));
            if (mass_diag_entries == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配显式集中质量阻尼条目失败");
                status = error->code;
            } else {
                for (q = 0; q < free_count; ++q) {
                    mass_diag_entries[q].row = q;
                    mass_diag_entries[q].col = q;
                    mass_diag_entries[q].value = lumped_free[q];
                }
                diag_count = (size_t)free_count;
            }
        }
        free(lumped_free);
        if (status == CCX_OK) {
            status = dyn_combine_entries(
                mass_diag_entries, diag_count, spec->rayleigh_alpha,
                system.stiffness, system.stiffness_count,
                spec->rayleigh_beta, dash_entries, dash_count, 1.0,
                &system.damping, &system.damping_count, error);
        }
        free(mass_diag_entries);
    } else {
        status = dyn_combine_entries(
            system.mass, system.mass_count, spec->rayleigh_alpha,
            system.stiffness, system.stiffness_count, spec->rayleigh_beta,
            dash_entries, dash_count, 1.0, &system.damping,
            &system.damping_count, error);
    }
    free(dash_entries);
    dash_entries = NULL;
    dash_count = 0;
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (q = 0; q < free_count; ++q) {
        if (fabs(system.mass_diagonal[q]) > max_mass) {
            max_mass = fabs(system.mass_diagonal[q]);
        }
    }
    mass_tolerance = 1.0e-12 * (max_mass > 1.0 ? max_mass : 1.0);
    if (!(max_mass > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学质量矩阵为空");
        status = error->code;
        goto cleanup;
    }
    for (q = 0; q < free_count; ++q) {
        if (!(system.mass_diagonal[q] > mass_tolerance)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动力自由度 %" PRId64 " 缺少质量", q + 1);
            status = error->code;
            goto cleanup;
        }
    }
    status = dyn_build_load_set(model, &system, &system.loads, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    u_free = (double *)calloc((size_t)free_count, sizeof(*u_free));
    v_free = (double *)calloc((size_t)free_count, sizeof(*v_free));
    a_free = (double *)calloc((size_t)free_count, sizeof(*a_free));
    f0 = (double *)calloc((size_t)free_count, sizeof(*f0));
    rhs = (double *)calloc((size_t)free_count, sizeof(*rhs));
    kv = (double *)calloc((size_t)free_count, sizeof(*kv));
    cv = (double *)calloc((size_t)free_count, sizeof(*cv));
    if (u_free == NULL || v_free == NULL || a_free == NULL || f0 == NULL ||
        rhs == NULL || kv == NULL || cv == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学状态向量失败");
        status = error->code;
        goto cleanup;
    }
    has_preload = spec->has_preload;
    if (has_preload) {
        system.loads.total_time_offset = spec->preload_print.step_time;
    }
    if (has_preload) {
        CcxModel preload_model =
            (preload_base_model != NULL) ? *preload_base_model : *model;
        CcxAnalysisSpec preload_spec = *spec;

        preload_model.loads = spec->preload_loads;
        preload_model.load_count = spec->preload_load_count;
        preload_model.dloads = spec->preload_dloads;
        preload_model.dload_count = spec->preload_dload_count;
        ccx_analysis_apply_preload_equations(spec, &preload_model);
        ccx_analysis_apply_preload_constraints(spec, &preload_model);
        preload_spec.temperatures = spec->preload_temperatures;
        preload_spec.temperature_count = spec->preload_temperature_count;
        preload_spec.has_preload = 0;
        preload_spec.has_static = 1;
        preload_spec.has_dynamic = 0;
        preload_spec.dynamic_explicit = 0;
        preload_spec.has_modal_dynamic = 0;
        preload_spec.has_frequency = 0;
        preload_spec.has_steady_state = 0;
        preload_spec.has_buckle = 0;
        preload_spec.has_visco = 0;
        preload_spec.has_heat = 0;
        preload_spec.has_coupled = 0;
        preload_spec.perturbation = 0;
        preload_spec.step_count = 1;
        preload_spec.output_step_number = 1;
        preload_spec.nlgeom = spec->preload_nlgeom;
        preload_spec.static_two_step = 0;
        preload_spec.static_two_step_nlgeom = 0;
        preload_spec.static_three_step_nlgeom = 0;
        preload_spec.static_four_step_nlgeom = 0;
        preload_spec.static_five_step_nlgeom = 0;
        preload_spec.static_explicit_two_step = 0;
        preload_spec.preload_from_static = 0;
        preload_spec.static_initial_increment =
            spec->preload_static_initial_increment;
        preload_spec.static_time_period =
            spec->preload_static_time_period;
        preload_spec.static_min_increment =
            spec->preload_static_min_increment;
        preload_spec.static_max_increment =
            spec->preload_static_max_increment;
        preload_spec.static_direct = spec->preload_static_direct;
        preload_spec.step_max_increments =
            spec->preload_step_max_increments;
        preload_spec.step_time = spec->preload_print.step_time;
        status = ccx_analyze_static(&preload_model, &preload_spec,
                                    &preload_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_initial_from_preload(
            model, u_free, &preload_result, system.free_index,
            system.expansions, global_dof_count, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    status = dyn_prepare_initial_state(model, spec, &system, has_preload,
                                       u_free, v_free, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system.loads, 0.0, free_count,
                             global_dof_count, f0, NULL);
    if (dyn_model_has_newton(model)) {
        newton_ref = (double *)calloc((size_t)free_count,
                                      sizeof(*newton_ref));
        newton_cur = (double *)calloc((size_t)free_count,
                                      sizeof(*newton_cur));
        global_u = (double *)calloc(
            (size_t)(global_dof_count > 0 ? global_dof_count : 1),
            sizeof(*global_u));
        if (newton_ref == NULL || newton_cur == NULL || global_u == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 NEWTON 初始载荷数组失败");
            status = error->code;
            goto cleanup;
        }
        status = dyn_newton_load_vector(model, &system, NULL, newton_ref,
                                        NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_expand_free_vector(&system, u_free, global_u);
        status = dyn_newton_load_vector(model, &system, global_u, newton_cur,
                                        NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (q = 0; q < free_count; ++q) {
            f0[q] += newton_cur[q] - newton_ref[q];
        }
    }
    if (spec->dynamic_explicit && !spec->nlgeom) {
        int offset_mass =
            ccx_dynamics_model_has_beam_offset(model) ||
            ccx_dynamics_model_has_shell_offset(model) ||
            ccx_model_has_composite_shell_section(model);
        int has_3d_solid = 0;
        size_t check_index;

        for (check_index = 0;
             check_index < (size_t)model->element_count; ++check_index) {
            const CcxElement *element = &model->elements[check_index];
            const CcxElementTypeInfo *info =
                ccx_element_type_info(element->type);

            if (!element->removed && info != NULL &&
                info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 3) {
                has_3d_solid = 1;
                break;
            }
        }
        dyn_matvec(system.stiffness, system.stiffness_count, free_count,
                   u_free, kv);
        dyn_matvec(system.damping, system.damping_count, free_count, v_free,
                   cv);
        for (q = 0; q < free_count; ++q) {
            rhs[q] = f0[q] - cv[q] - kv[q];
        }
        if (offset_mass) {
            status = dyn_solve_mass_acceleration(&system, rhs, a_free,
                                                 error);
        } else if (has_3d_solid) {
            double *explicit_mass_diagonal = NULL;

            status = dyn_build_lumped_free_mass(&system,
                                                &explicit_mass_diagonal,
                                                error);
            if (status == CCX_OK) {
                for (q = 0; q < free_count; ++q) {
                    a_free[q] = rhs[q] / explicit_mass_diagonal[q];
                }
            }
            free(explicit_mass_diagonal);
        } else {
            status = dyn_solve_mass_acceleration(&system, rhs, a_free,
                                                 error);
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else {
        /*
         * 旧程序隐式动力初始加速度：在 t=0 以完全积分质量/刚度装配
         * (M + beta*(dt/10)^2*(1+alpha)*K_full) a0 = f_ext(0) - K_full u0，
         * 不含阻尼力项；初始增量取输入初始增量。
         */
        double alpha = spec->dynamic_alpha;
        double beta = 0.25 * (1.0 - alpha) * (1.0 - alpha);
        double initial_dt = spec->dynamic_initial_increment / 10.0;
        double scal1 = beta * initial_dt * initial_dt * (1.0 + alpha);
        CcxSolverInfo solver_info;
        size_t initial_matrix_count = 0;

        dyn_matvec(system.initial_stiffness, system.initial_stiffness_count,
                   free_count, u_free, kv);
        for (q = 0; q < free_count; ++q) {
            rhs[q] = f0[q] - kv[q];
        }
        status = dyn_combine_entries(
            system.mass, system.mass_count, 1.0, system.initial_stiffness,
            system.initial_stiffness_count, scal1, NULL, 0, 0.0,
            &initial_matrix, &initial_matrix_count, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        initial_solution = (double *)calloc((size_t)free_count,
                                            sizeof(*initial_solution));
        if (initial_solution == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配初始加速度数组失败");
            status = error->code;
            goto cleanup;
        }
        memset(&solver_info, 0, sizeof(solver_info));
        status = ccx_solver_spooles_solve(
            free_count, initial_matrix, initial_matrix_count, rhs,
            initial_solution, &solver_info, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memcpy(a_free, initial_solution,
               (size_t)free_count * sizeof(*a_free));
    }
    result->free_dof_count = free_count;
    result->increment_count = 0;
    result->iteration_count = 0;
    result->final_load_factor = 1.0;
    stride = dyn_output_stride(spec);
    store_energy = spec->el_file_ener;
    time_period = spec->dynamic_time_period;
    if (spec->dynamic_explicit) {
        int all_massless =
            (model->contact_pair_count > 0) ? 1 : 0;
        ccx_int contact_index;

        for (contact_index = 0;
             contact_index < model->contact_pair_count; ++contact_index) {
            if (model->contact_pairs[contact_index].type != 3) {
                all_massless = 0;
                break;
            }
        }
        if (model->contact_pair_count > 0 && all_massless) {
            status = dyn_run_explicit_massless(
                model, spec, &system, result, u_free, v_free, a_free,
                time_period, stride, store_energy, error);
        } else if (model->contact_pair_count > 0) {
            status = dyn_run_explicit_penalty(
                model, spec, &system, result, u_free, v_free, a_free,
                time_period, stride, store_energy,
                has_preload ? &preload_result : NULL, error);
        } else if (spec->nlgeom) {
            status = dyn_run_explicit_nlgeom(
                model, spec, &system, result, u_free, v_free, a_free,
                time_period, stride, store_energy, error);
        } else {
            status = dyn_run_explicit(model, spec, &system, result, u_free,
                                      v_free, a_free, time_period, stride,
                                      store_energy, error);
        }
    } else {
        status = dyn_run_implicit(model, spec, &system, result, u_free, v_free,
                                  a_free, time_period, stride, store_energy,
                                  error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (result->dynamic_output_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "动力学分析没有生成结果快照");
        status = error->code;
        goto cleanup;
    }
    result->displacements = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->displacements));
    result->rotations = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->rotations));
    result->reactions = (double *)calloc((size_t)model->node_count * 3,
                                         sizeof(*result->reactions));
    result->reaction_moments = (double *)calloc(
        (size_t)model->node_count * 3, sizeof(*result->reaction_moments));
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学最终结果数组失败");
        status = error->code;
        goto cleanup;
    }
    {
        ccx_int last = result->dynamic_output_count - 1;
        const double *u_last = &result->dynamic_displacements[
            (size_t)last * (size_t)model->node_count * 6];
        const double *r_last = &result->dynamic_reactions[
            (size_t)last * (size_t)model->node_count * 6];

        for (element_index = 0; element_index < (size_t)model->node_count;
             ++element_index) {
            for (i = 0; i < 3; ++i) {
                result->displacements[element_index * 3 + (size_t)i] =
                    u_last[element_index * 6 + (size_t)i];
                result->rotations[element_index * 3 + (size_t)i] =
                    u_last[element_index * 6 + 3 + (size_t)i];
                result->reactions[element_index * 3 + (size_t)i] =
                    r_last[element_index * 6 + (size_t)i];
                result->reaction_moments[element_index * 3 + (size_t)i] =
                    r_last[element_index * 6 + 3 + (size_t)i];
            }
        }
    }
    result->max_free_residual = 0.0;
    result->is_dynamic = 1;
    result->is_explicit = spec->dynamic_explicit;
    result->is_nonlinear = spec->nlgeom ? 1 : 0;
    result->is_material_nonlinear = 0;
    result->is_contact_nonlinear = 0;
    result->increment_count = result->dynamic_increment_count;
    result->iteration_count = result->dynamic_increment_count;
    result->final_load_factor = 1.0;
    if (spec->static_explicit_two_step) {
        result->dynamic_step_number = 2;
    }
    status = CCX_OK;
    if (preload_out != NULL && has_preload) {
        *preload_out = preload_result;
        ccx_static_result_init(&preload_result);
    }

cleanup:
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    ccx_static_result_free(&preload_result);
    free(dash_entries);
    free(cv);
    free(kv);
    free(rhs);
    free(f0);
    free(a_free);
    free(v_free);
    free(u_free);
    free(initial_solution);
    free(global_u);
    free(newton_cur);
    free(newton_ref);
    free(initial_matrix);
    free(global_dof);
    free(local_damping);
    free(local_mass);
    free(local_initial_stiffness);
    free(local_stiffness);
    dyn_system_free(&system);
    return status;
}

/*
 * 为显式动力分析准备有效模型副本：按 *CHANGE CONTACT TYPE 记录切换全部
 * 接触对类型，并在静力预载+显式两步混合序列中合并第一静力步持久载荷与
 * 第二显式步覆盖载荷/分布载荷。
 * model：原模型；spec：分析请求；effective：输出有效模型（浅复制）；
 * pairs_out、loads_out、dloads_out：输出需释放的拥有数组地址；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int dyn_prepare_effective_model(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxModel *effective,
                                       CcxContactPair **pairs_out,
                                       CcxLoad **loads_out,
                                       CcxDistributedLoad **dloads_out,
                                       CcxError *error)
{
    int target_type = 0;
    ccx_int i;
    ccx_int j;

    *effective = *model;
    *pairs_out = NULL;
    *loads_out = NULL;
    *dloads_out = NULL;
    if (spec->contact_type_change_count > 0) {
        for (i = 0; i < spec->contact_type_change_count; ++i) {
            if (spec->contact_type_changes[i].step_number ==
                spec->step_count) {
                target_type = spec->contact_type_changes[i].target_type;
            }
        }
    }
    if (target_type != 0 && model->contact_pair_count > 0) {
        CcxContactPair *pairs = (CcxContactPair *)malloc(
            (size_t)model->contact_pair_count * sizeof(*pairs));

        if (pairs == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触类型切换接触对副本失败");
            return error->code;
        }
        memcpy(pairs, model->contact_pairs,
               (size_t)model->contact_pair_count * sizeof(*pairs));
        for (i = 0; i < model->contact_pair_count; ++i) {
            pairs[i].type = target_type;
        }
        effective->contact_pairs = pairs;
        effective->contact_pair_capacity = (size_t)model->contact_pair_count;
        *pairs_out = pairs;
    }
    if (spec->static_explicit_two_step && spec->has_preload) {
        ccx_int max_loads = spec->preload_load_count + model->load_count;
        ccx_int max_dloads = spec->preload_dload_count + model->dload_count;

        if (max_loads > 0) {
            CcxLoad *loads = (CcxLoad *)calloc(
                (size_t)max_loads, sizeof(*loads));
            ccx_int count = 0;

            if (loads == NULL) {
                free(*pairs_out);
                *pairs_out = NULL;
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配两步混合集中力数组合并失败");
                return error->code;
            }
            for (i = 0; i < spec->preload_load_count; ++i) {
                loads[count++] = spec->preload_loads[i];
            }
            for (i = 0; i < model->load_count; ++i) {
                int replaced = 0;

                for (j = 0; j < count; ++j) {
                    if (loads[j].node_index == model->loads[i].node_index &&
                        loads[j].dof == model->loads[i].dof) {
                        loads[j] = model->loads[i];
                        replaced = 1;
                        break;
                    }
                }
                if (!replaced) {
                    loads[count++] = model->loads[i];
                }
            }
            effective->loads = loads;
            effective->load_count = count;
            effective->load_capacity = (size_t)max_loads;
            *loads_out = loads;
        }
        if (max_dloads > 0) {
            CcxDistributedLoad *dloads = (CcxDistributedLoad *)calloc(
                (size_t)max_dloads, sizeof(*dloads));
            ccx_int count = 0;

            if (dloads == NULL) {
                free(*loads_out);
                *loads_out = NULL;
                free(*pairs_out);
                *pairs_out = NULL;
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配两步混合分布载荷数组合并失败");
                return error->code;
            }
            for (i = 0; i < spec->preload_dload_count; ++i) {
                dloads[count++] = spec->preload_dloads[i];
            }
            for (i = 0; i < model->dload_count; ++i) {
                int replaced = 0;

                for (j = 0; j < count; ++j) {
                    if (dloads[j].kind == model->dloads[i].kind &&
                        dloads[j].element_index ==
                            model->dloads[i].element_index &&
                        dloads[j].face == model->dloads[i].face) {
                        dloads[j] = model->dloads[i];
                        replaced = 1;
                        break;
                    }
                }
                if (!replaced) {
                    dloads[count++] = model->dloads[i];
                }
            }
            effective->dloads = dloads;
            effective->dload_count = count;
            effective->dload_capacity = (size_t)max_dloads;
            *dloads_out = dloads;
        }
    }
    return CCX_OK;
}

/*
 * 执行单分析步（或线性/隐式/模态预载）动力分析入口。
 * model：已解析模型；spec：分析请求；result：结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 静力到显式动力两步混合序列委托给专用入口并丢弃内部静力结果副本。
 */
int ccx_analyze_dynamic(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxStaticResult *result, CcxError *error)
{
    CcxModel effective;
    CcxContactPair *pairs = NULL;
    CcxLoad *loads = NULL;
    CcxDistributedLoad *dloads = NULL;
    int status;

    if (model == NULL || spec == NULL || result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "动力学分析参数为空");
        return error->code;
    }
    if (spec->static_explicit_two_step) {
        CcxStaticResult static_result;

        ccx_static_result_init(&static_result);
        status = ccx_analyze_static_explicit_two_step(
            model, spec, &static_result, result, error);
        ccx_static_result_free(&static_result);
        return status;
    }
    status = dyn_prepare_effective_model(model, spec, &effective, &pairs,
                                         &loads, &dloads, error);
    if (status != CCX_OK) {
        return status;
    }
    status = dyn_analyze_dynamic_impl(&effective, spec, NULL, NULL, result,
                                      error);
    free(pairs);
    free(loads);
    free(dloads);
    return status;
}

/*
 * 执行静力预载+显式动力两步混合分析入口：第一 NLGEOM 静力步结果与第二
 * 显式动力步结果分别返回，用于写出合并的多步 DAT/FRD。
 * model：已解析模型；spec：两步分析请求；static_result：输出第一静力步
 * 结果；dynamic_result：输出第二显式步结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analyze_static_explicit_two_step(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    CcxStaticResult *static_result, CcxStaticResult *dynamic_result,
    CcxError *error)
{
    CcxModel effective;
    CcxContactPair *pairs = NULL;
    CcxLoad *loads = NULL;
    CcxDistributedLoad *dloads = NULL;
    int status;

    if (model == NULL || spec == NULL || static_result == NULL ||
        dynamic_result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "静力到显式动力两步混合求解参数为空");
        return error->code;
    }
    if (!spec->static_explicit_two_step) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "当前输入不是静力到显式动力两步混合序列");
        return error->code;
    }
    status = dyn_prepare_effective_model(model, spec, &effective, &pairs,
                                         &loads, &dloads, error);
    if (status != CCX_OK) {
        return status;
    }
    status = dyn_analyze_dynamic_impl(&effective, spec, model,
                                      static_result, dynamic_result,
                                      error);
    free(pairs);
    free(loads);
    free(dloads);
    return status;
}
