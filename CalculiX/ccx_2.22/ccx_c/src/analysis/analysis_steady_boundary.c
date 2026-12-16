/*
 * 稳态频响指定位移边界辅助：静态特解、零阶边界场、质量投影与阻尼器静态投影。
 */

#include "analysis_steady_boundary.h"

/*
 * 构造稳态频响步内指定位移的整体向量 u_b 并校验覆盖记录。
 * model：模型；spec：分析请求；global_dof_count：整体自由度数；
 * ub_out：输出长度 global_dof_count 的实部指定位移向量，无覆盖时置 NULL；
 * error：错误对象。覆盖记录要求节点/自由度有效、数值有限、对应模型
 * 全局约束已固定为零且不带振幅，同一节点同一自由度重复记录必须数值一致。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_build_displacement_boundary(const CcxModel *model,
                                              const CcxAnalysisSpec *spec,
                                              size_t global_dof_count,
                                              double **ub_out,
                                              CcxError *error)
{
    double *ub = NULL;
    ccx_int i;
    size_t index;

    *ub_out = NULL;
    if (spec->steady_boundary_override_count <= 0) {
        return CCX_OK;
    }
    if (spec->steady_boundary_overrides == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响指定位移覆盖记录数组为空");
        return error->code;
    }
    ub = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*ub));
    if (ub == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响指定位移向量失败");
        return error->code;
    }
    for (i = 0; i < spec->steady_boundary_override_count; ++i) {
        const CcxSteadyBoundaryOverride *entry =
            &spec->steady_boundary_overrides[i];
        int covered = 0;
        size_t j;
        size_t constraint_index;

        if (entry->node_index < 0 ||
            entry->node_index >= model->node_count ||
            entry->dof < 1 || entry->dof > 6 ||
            !isfinite(entry->value)) {
            free(ub);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移覆盖记录无效");
            return error->code;
        }
        for (j = 0; j < (size_t)i; ++j) {
            const CcxSteadyBoundaryOverride *previous =
                &spec->steady_boundary_overrides[j];

            if (previous->node_index == entry->node_index &&
                previous->dof == entry->dof) {
                if (previous->value != entry->value) {
                    free(ub);
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "稳态频响指定位移重复定义冲突（节点索引 "
                                  "%" PRId64 "，自由度 %d）",
                                  entry->node_index, entry->dof);
                    return error->code;
                }
                covered = 1;
                break;
            }
        }
        if (covered) {
            continue;
        }
        covered = 0;
        for (constraint_index = 0;
             constraint_index < (size_t)model->constraint_count;
             ++constraint_index) {
            const CcxConstraint *constraint =
                &model->constraints[constraint_index];
            unsigned int bit =
                1U << (unsigned int)(entry->dof - 1);

            if (constraint->node_index != entry->node_index ||
                (constraint->dof_mask & bit) == 0) {
                continue;
            }
            if (constraint->amplitude_index[entry->dof - 1] != -1) {
                free(ub);
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "稳态频响指定位移不支持振幅");
                return error->code;
            }
            if (constraint->prescribed[entry->dof - 1] != 0.0) {
                free(ub);
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "稳态频响不支持模型全局非零指定位移");
                return error->code;
            }
            covered = 1;
            break;
        }
        if (!covered) {
            free(ub);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移所在自由度未固定：节点 %" PRId64
                          " 自由度 %d",
                          model->nodes[entry->node_index].id, entry->dof);
            return error->code;
        }
        index = (size_t)entry->node_index * 6 +
                (size_t)(entry->dof - 1);
        if (index >= global_dof_count) {
            free(ub);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移自由度索引越界");
            return error->code;
        }
        ub[index] = entry->value;
    }
    *ub_out = ub;
    return CCX_OK;
}

/*
 * 递归解析一个整体自由度在零阶静态边界场中的取值：固定自由度取指定位移
 * 覆盖值，依赖自由度按齐次多点约束方程展开为其引用自由度取值的线性组合，
 * 自由自由度取零。state：0 未访问，1 访问中（检测循环），2 已完成；
 * u0：输出零阶静态边界场；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_resolve_static_offset(ccx_int dof, const CcxModel *model,
                                        const ccx_int *dependent_equation,
                                        const double *ub, double *u0,
                                        unsigned char *state,
                                        CcxError *error)
{
    ccx_int equation_index;
    const CcxMpcEquation *equation;
    double dependent_coefficient;
    int i;

    if (state[dof] == 2) {
        return CCX_OK;
    }
    if (state[dof] == 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响指定位移与多点约束形成循环依赖");
        return error->code;
    }
    state[dof] = 1;
    equation_index = dependent_equation[dof];
    if (equation_index < 0) {
        u0[dof] = ub[dof];
    } else {
        double dependent_value = 0.0;

        equation = &model->equations[equation_index];
        dependent_coefficient = equation->terms[0].coefficient;
        if (dependent_coefficient == 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响多点约束依赖项系数为零");
            return error->code;
        }
        for (i = 1; i < equation->term_count; ++i) {
            ccx_int other = equation->terms[i].node_index * 6 +
                            (equation->terms[i].dof - 1);
            double coefficient;

            if (other < 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响多点约束自由度索引无效");
                return error->code;
            }
            coefficient = -equation->terms[i].coefficient /
                          dependent_coefficient;
            if (coefficient == 0.0) {
                continue;
            }
            if (steady_resolve_static_offset(other, model,
                                             dependent_equation, ub, u0,
                                             state, error) != CCX_OK) {
                return error->code;
            }
            dependent_value += coefficient * u0[other];
        }
        u0[dof] = dependent_value;
        if (!isfinite(u0[dof])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响指定位移多点约束偏移非有限");
            return error->code;
        }
    }
    state[dof] = 2;
    return CCX_OK;
}

/*
 * 构造稳态频响零阶静态边界场 u0：固定自由度填入 *BOUNDARY 覆盖幅值
 * （未覆盖固定自由度为 0），依赖自由度按模型 *EQUATION（含由运动耦合或
 * 刚性体转换的方程）由固定自由度偏移与自由自由度零值递推得到。
 * model：模型；ub：只含固定自由度覆盖值的整体向量；global_dof_count：
 * 整体自由度数；u0_out：输出长度 global_dof_count 的零阶静态边界场；
 * error：错误对象。无多点约束时 u0 与 ub 相同。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_build_static_field(const CcxModel *model,
                                     const double *ub,
                                     size_t global_dof_count,
                                     double **u0_out, CcxError *error)
{
    double *u0 = NULL;
    ccx_int *dependent_equation = NULL;
    unsigned char *state = NULL;
    size_t i;
    size_t g;
    int status = CCX_OK;

    *u0_out = NULL;
    u0 = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                          sizeof(*u0));
    if (u0 == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响零阶静态边界场失败");
        return error->code;
    }
    if (model->equation_count <= 0) {
        for (g = 0; g < global_dof_count; ++g) {
            u0[g] = ub[g];
        }
        *u0_out = u0;
        return CCX_OK;
    }
    dependent_equation = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) *
        sizeof(*dependent_equation));
    state = (unsigned char *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*state));
    if (dependent_equation == NULL || state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响多点约束偏移数组失败");
        status = error->code;
        goto cleanup;
    }
    for (g = 0; g < global_dof_count; ++g) {
        dependent_equation[g] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        ccx_int dependent;

        if (equation->term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        dependent = equation->terms[0].node_index * 6 +
                    (ccx_int)(equation->terms[0].dof - 1);
        if (dependent < 0 || (size_t)dependent >= global_dof_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响多点约束依赖自由度索引无效");
            status = error->code;
            goto cleanup;
        }
        dependent_equation[dependent] = (ccx_int)i;
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (dependent_equation[g] >= 0) {
            status = steady_resolve_static_offset(
                (ccx_int)g, model, dependent_equation, ub, u0, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        } else {
            u0[g] = ub[g];
        }
    }
    status = CCX_OK;

cleanup:
    free(state);
    free(dependent_equation);
    if (status != CCX_OK) {
        free(u0);
        return status;
    }
    *u0_out = u0;
    return CCX_OK;
}

/*
 * 求解指定位移下的静力特解 u_p：在自由方程空间求解
 * K_ff u_p = -K_fb u_b（包含多点约束自由度展开），用于旧程序约定的
 * 模态叠加 u = u_p + u_b + sum(phi_i * q_i)。无指定位移或全部指定位移
 * 为零时返回全零向量；若右端刚度力向量为零（刚体平动情形），按旧程序
 * 将全部自由方程取首个非零边界值。u_p 在固定自由度上为零，依赖自由度
 * 按齐次展开填充。
 * model：模型；system：已建立自由度映射的动力系统；ub：长度
 * global_dof_count 的指定位移向量；global_dof_count：整体自由度数；
 * u_global_out：输出长度 global_dof_count 的静力特解向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_solve_static_particular(const CcxModel *model,
                                          const CcxDynamicSystem *system,
                                          const double *ub,
                                          size_t global_dof_count,
                                          double **u_global_out,
                                          CcxError *error)
{
    double *part = NULL;
    double *kb_global = NULL;
    double *rhs = NULL;
    double *u_free = NULL;
    CcxSolverEntry *entries = NULL;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    double *local_k = NULL;
    double *local_ub = NULL;
    double *local_force = NULL;
    ccx_int *global_dof = NULL;
    CcxSolverInfo solver_info;
    size_t element_index;
    size_t g;
    int any_nonzero = 0;
    int index;
    double first_boundary = 0.0;
    double rhs_norm = 0.0;
    int status = CCX_OK;

    *u_global_out = NULL;
    memset(&solver_info, 0, sizeof(solver_info));
    part = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                            sizeof(*part));
    if (part == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响静力特解数组失败");
        return error->code;
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (ub[g] != 0.0) {
            if (!any_nonzero) {
                first_boundary = ub[g];
            }
            any_nonzero = 1;
        }
    }
    if (!any_nonzero) {
        *u_global_out = part;
        return CCX_OK;
    }
    if (system->free_count <= 0) {
        free(part);
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响指定位移静力求解没有自由自由度");
        return error->code;
    }
    kb_global = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*kb_global));
    rhs = (double *)calloc((size_t)system->free_count, sizeof(*rhs));
    u_free = (double *)calloc((size_t)system->free_count, sizeof(*u_free));
    local_k = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*local_k));
    local_ub = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                sizeof(*local_ub));
    local_force = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*local_force));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    if (kb_global == NULL || rhs == NULL || u_free == NULL ||
        local_k == NULL || local_ub == NULL || local_force == NULL ||
        global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响指定位移静力求解数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count;
        int any_local = 0;
        int a;
        int b;

        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            status = error->code;
            goto cleanup;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 ||
            local_count > CCX_MAX_ELEMENT_DOFS) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移单元局部自由度数量无效");
            status = error->code;
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        status = dyn_element_local_matrices(
            model, element, local_k, NULL, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_assemble_element_matrix(
            local_k, local_count, global_dof, system, &entries,
            &entry_count, &entry_capacity, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (a = 0; a < local_count; ++a) {
            if (global_dof[a] < 0 ||
                (size_t)global_dof[a] >= global_dof_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响指定位移单元自由度越界");
                status = error->code;
                goto cleanup;
            }
            local_ub[a] = ub[global_dof[a]];
            if (local_ub[a] != 0.0) {
                any_local = 1;
            }
        }
        if (!any_local) {
            continue;
        }
        for (a = 0; a < local_count; ++a) {
            double sum = 0.0;

            for (b = 0; b < local_count; ++b) {
                sum += local_k[(size_t)a * (size_t)local_count +
                               (size_t)b] *
                       local_ub[b];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响指定位移静力单元力非有限");
                status = error->code;
                goto cleanup;
            }
            local_force[a] = sum;
        }
        for (a = 0; a < local_count; ++a) {
            kb_global[global_dof[a]] += local_force[a];
        }
    }
    for (g = 0; g < global_dof_count; ++g) {
        double value = kb_global[g];

        if (value == 0.0) {
            continue;
        }
        if (system->free_index[g] != CCX_INDEX_NONE) {
            rhs[system->free_index[g]] -= value;
        } else if (system->expansions[g].count > 0) {
            for (index = 0; index < system->expansions[g].count; ++index) {
                rhs[system->expansions[g].terms[index].index] -=
                    system->expansions[g].terms[index].coefficient * value;
            }
        }
    }
    for (index = 0; index < system->free_count; ++index) {
        rhs_norm += rhs[index] * rhs[index];
    }
    if (rhs_norm == 0.0) {
        for (index = 0; index < system->free_count; ++index) {
            u_free[index] = first_boundary;
        }
    } else {
        status = ccx_solver_spooles_solve(
            (ccx_int)system->free_count, entries, entry_count, rhs, u_free,
            &solver_info, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    for (index = 0; index < system->free_count; ++index) {
        if (!isfinite(u_free[index])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响指定位移静力特解非有限");
            status = error->code;
            goto cleanup;
        }
    }
    dyn_expand_free_vector(system, u_free, part);
    for (g = 0; g < global_dof_count; ++g) {
        if (!isfinite(part[g])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响指定位移静力特解展开非有限");
            status = error->code;
            goto cleanup;
        }
    }
    status = CCX_OK;

cleanup:
    free(global_dof);
    free(local_force);
    free(local_ub);
    free(local_k);
    free(u_free);
    free(rhs);
    free(kb_global);
    free(entries);
    if (status != CCX_OK) {
        free(part);
        return status;
    }
    *u_global_out = part;
    return CCX_OK;
}

/*
 * 计算整体向量 x 经单元质量矩阵作用后在存储模态上的投影
 * a_i = phi_i^T M x（使用各单元局部质量矩阵与整体模态振型）。
 * model：模型；modes：存储模态结果；x：长度 global_dof_count 的整体向量；
 * global_dof_count：整体自由度数；mode_count：模态数；projection_out：输出
 * 长度 mode_count 的投影数组；error：错误对象。无边界连接单元的残差为零。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_project_mass_vector(const CcxModel *model,
                                      const CcxEigenResult *modes,
                                      const double *x,
                                      size_t global_dof_count,
                                      size_t mode_count,
                                      double **projection_out,
                                      CcxError *error)
{
    double *projection = NULL;
    double *local_m = NULL;
    double *local_x = NULL;
    double *local_mx = NULL;
    ccx_int *global_dof = NULL;
    size_t element_index;
    size_t mode;

    *projection_out = NULL;
    projection = (double *)calloc(mode_count > 0 ? mode_count : 1,
                                  sizeof(*projection));
    local_m = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*local_m));
    local_x = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                               sizeof(*local_x));
    local_mx = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                sizeof(*local_mx));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    if (projection == NULL || local_m == NULL || local_x == NULL ||
        local_mx == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响质量投影数组失败");
        goto failure;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count;
        int any_nonzero = 0;
        int a;
        int b;
        int status;

        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            goto failure;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 || local_count > CCX_MAX_ELEMENT_DOFS) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响质量投影单元局部自由度数量无效");
            goto failure;
        }
        dyn_element_global_dofs(element, global_dof);
        for (a = 0; a < local_count; ++a) {
            if (global_dof[a] < 0 ||
                (size_t)global_dof[a] >= global_dof_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响质量投影单元自由度越界");
                goto failure;
            }
            local_x[a] = x[global_dof[a]];
            if (local_x[a] != 0.0) {
                any_nonzero = 1;
            }
        }
        if (!any_nonzero) {
            continue;
        }
        status = dyn_element_local_matrices(
            model, element, NULL, local_m, NULL, error);
        if (status != CCX_OK) {
            goto failure;
        }
        for (a = 0; a < local_count; ++a) {
            double sum = 0.0;

            for (b = 0; b < local_count; ++b) {
                sum += local_m[(size_t)a * (size_t)local_count +
                               (size_t)b] *
                       local_x[b];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响质量投影单元残差非有限");
                goto failure;
            }
            local_mx[a] = sum;
        }
        for (mode = 0; mode < mode_count; ++mode) {
            const double *shape =
                &modes->mode_shapes[mode * global_dof_count];
            double sum = 0.0;

            for (a = 0; a < local_count; ++a) {
                sum += shape[global_dof[a]] * local_mx[a];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响质量投影非有限");
                goto failure;
            }
            projection[mode] += sum;
        }
    }
    free(global_dof);
    free(local_mx);
    free(local_x);
    free(local_m);
    *projection_out = projection;
    return CCX_OK;

failure:
    free(global_dof);
    free(local_mx);
    free(local_x);
    free(local_m);
    free(projection);
    return error->code;
}

/*
 * 计算当前频率下全部阻尼器单元对静态位移（静力特解加指定位移）的模态
 * 投影 c_i = phi_i^T C_dashpot(f) u_static。
 * model：模型；modes：存储模态结果；displacement：长度 global_dof_count 的
 * 静态位移向量；frequency：频率（cycles/time）；c_proj：输出长度
 * mode_count 的累加数组，调用前由调用方清零；error：错误对象。系数由频率
 * 相关表或常值按阶段63规则求值。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_dashpot_displacement_vector(const CcxModel *model,
                                          const CcxEigenResult *modes,
                                          const double *displacement,
                                          double frequency, double *c_proj,
                                          CcxError *error)
{
    size_t element_index;
    size_t global_dof_count = (size_t)model->node_count * 6;
    size_t mode_count = (size_t)modes->mode_count;
    ccx_int global_dof[12];

    if (displacement == NULL) {
        return CCX_OK;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        double coordinates[CCX_MAX_ELEMENT_NODES][3];
        double local_damping[12 * 12];
        double local_force[12];
        double coefficient;
        int local_count;
        int node_index;
        int a;
        int b;
        size_t mode;
        int status;

        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            continue;
        }
        local_count = element->node_count * info->dof_per_node;
        if (local_count <= 0 || local_count > 12) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "阻尼器单元局部自由度数量无效");
            return error->code;
        }
        for (node_index = 0; node_index < element->node_count;
             ++node_index) {
            const CcxNode *node =
                &model->nodes[element->node_index[node_index]];

            coordinates[node_index][0] = node->xyz[0];
            coordinates[node_index][1] = node->xyz[1];
            coordinates[node_index][2] = node->xyz[2];
        }
        status = ccx_model_element_dashpot_coefficient(
            model, element, frequency, &coefficient, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_connection_damping_coefficient(
            element, (const double (*)[3])coordinates, coefficient,
            local_damping, error);
        if (status != CCX_OK) {
            return status;
        }
        dyn_element_global_dofs(element, global_dof);
        for (a = 0; a < local_count; ++a) {
            double sum = 0.0;

            for (b = 0; b < local_count; ++b) {
                sum += local_damping[a * local_count + b] *
                       displacement[global_dof[b]];
            }
            local_force[a] = sum;
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响阻尼器指定位移残差非有限");
                return error->code;
            }
        }
        for (mode = 0; mode < mode_count; ++mode) {
            const double *shape =
                &modes->mode_shapes[mode * global_dof_count];
            double sum = 0.0;

            for (a = 0; a < local_count; ++a) {
                sum += shape[global_dof[a]] * local_force[a];
            }
            if (!isfinite(sum)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响阻尼器指定位移模态投影非有限");
                return error->code;
            }
            c_proj[mode] += sum;
        }
    }
    return CCX_OK;
}

