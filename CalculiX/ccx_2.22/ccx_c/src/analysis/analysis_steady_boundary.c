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
            !isfinite(entry->value) || entry->amplitude_index != -1) {
            free(ub);
            if (entry->amplitude_index != -1) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "稳态频响指定位移不支持振幅");
            } else {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响指定位移覆盖记录无效");
            }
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
 * 将全部自由方程取首个非零边界值；若边界非零分量方向与任何自由方程
 * 方向都不相同（边界位移作用在无刚度耦合的方向），则保持零特解，避免
 * 把正交方向的基础运动误当刚体平动。u_p 在固定自由度上为零，依赖自由度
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
            model, element, local_k, NULL, NULL, 0, NULL, error);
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
        unsigned int boundary_directions = 0;
        unsigned int free_directions = 0;

        for (g = 0; g < global_dof_count; ++g) {
            if (ub[g] != 0.0) {
                boundary_directions |= 1U << (unsigned int)(g % 6);
            }
            if (system->free_index[g] != CCX_INDEX_NONE) {
                free_directions |= 1U << (unsigned int)(g % 6);
            }
        }
        if ((boundary_directions & free_directions) != 0) {
            for (index = 0; index < system->free_count; ++index) {
                u_free[index] = first_boundary;
            }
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
            model, element, NULL, local_m, NULL, 0, NULL, error);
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

/*
 * 初始化稳态频响边界激励基向量集合为空。
 * bases：待初始化的集合，允许为 NULL。
 */
void ccx_steady_boundary_bases_init(CcxSteadyBoundaryBases *bases)
{
    if (bases != NULL) {
        bases->items = NULL;
        bases->count = 0;
    }
}

/*
 * 释放单个边界激励基向量拥有的数组并清零。
 * basis：待释放的基向量。
 */
static void steady_boundary_basis_free(CcxSteadyBoundaryBasis *basis)
{
    if (basis == NULL) {
        return;
    }
    free(basis->static_total);
    free(basis->mass_projection);
    free(basis->dashpot_projection);
    memset(basis, 0, sizeof(*basis));
}

/*
 * 释放稳态频响边界激励基向量集合的全部基向量并清零。
 * bases：待释放的集合，允许为 NULL。
 */
void ccx_steady_boundary_bases_free(CcxSteadyBoundaryBases *bases)
{
    int i;

    if (bases == NULL) {
        return;
    }
    if (bases->items != NULL) {
        for (i = 0; i < bases->count; ++i) {
            steady_boundary_basis_free(&bases->items[i]);
        }
        free(bases->items);
    }
    bases->items = NULL;
    bases->count = 0;
}

/*
 * 由单位边界向量 ub 计算单个边界激励基向量：零阶静态边界场 u0、
 * 静力特解 u_p、两者之和 static_total、质量投影 A_i（多点约束依赖
 * 自由度偏移计入质量场，固定边界自由度质量耦合按阶段65约定省略），
 * 以及常值阻尼器静态位移投影（仅常值阻尼器且要求预计算时）。
 * model：模型；system：自由度映射与静力矩阵条目；modes：存储模态；
 * ub：长度 global_dof_count 的边界向量；global_dof_count：整体自由度数；
 * mode_count：模态数；has_dashpot：模型是否含阻尼器；dashpot_frequency_
 * dependent：阻尼器是否使用频率相关表；basis：输出基向量（调用前已清零）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int steady_build_one_basis(const CcxModel *model,
                                  const CcxDynamicSystem *system,
                                  const CcxEigenResult *modes, const double *ub,
                                  size_t global_dof_count, size_t mode_count,
                                  int has_dashpot,
                                  int dashpot_frequency_dependent,
                                  CcxSteadyBoundaryBasis *basis,
                                  CcxError *error)
{
    double *u0 = NULL;
    double *up = NULL;
    double *mass_field = NULL;
    const double *mass_input;
    size_t i;
    int status;

    status = ccx_steady_build_static_field(model, ub, global_dof_count, &u0,
                                           error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_steady_solve_static_particular(model, system, u0,
                                                global_dof_count, &up, error);
    if (status != CCX_OK) {
        free(u0);
        return status;
    }
    basis->static_total = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1,
        sizeof(*basis->static_total));
    if (basis->static_total == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响边界静态位移基向量失败");
        free(up);
        free(u0);
        return error->code;
    }
    for (i = 0; i < global_dof_count; ++i) {
        basis->static_total[i] = up[i] + u0[i];
        if (!isfinite(basis->static_total[i])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响边界静态位移非有限");
            free(up);
            free(u0);
            return error->code;
        }
    }
    if (model->equation_count > 0) {
        mass_field = (double *)malloc(
            (global_dof_count > 0 ? global_dof_count : 1) *
            sizeof(*mass_field));
        if (mass_field == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响边界质量场基向量失败");
            free(up);
            free(u0);
            return error->code;
        }
        for (i = 0; i < global_dof_count; ++i) {
            mass_field[i] = up[i];
        }
        for (i = 0; i < (size_t)model->equation_count; ++i) {
            const CcxMpcEquation *equation = &model->equations[i];
            ccx_int dependent = equation->terms[0].node_index * 6 +
                                (ccx_int)(equation->terms[0].dof - 1);

            if (dependent >= 0 && (size_t)dependent < global_dof_count) {
                mass_field[dependent] += u0[dependent];
            }
        }
        mass_input = mass_field;
    } else {
        mass_input = up;
    }
    status = ccx_steady_project_mass_vector(
        model, modes, mass_input, global_dof_count, mode_count,
        &basis->mass_projection, error);
    free(mass_field);
    free(up);
    free(u0);
    if (status != CCX_OK) {
        return status;
    }
    if (has_dashpot && !dashpot_frequency_dependent) {
        basis->dashpot_projection = (double *)calloc(
            mode_count > 0 ? mode_count : 1,
            sizeof(*basis->dashpot_projection));
        if (basis->dashpot_projection == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响边界阻尼器投影基向量失败");
            return error->code;
        }
        status = ccx_steady_dashpot_displacement_vector(
            model, modes, basis->static_total, 0.0,
            basis->dashpot_projection, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 构造稳态频响全部边界激励基向量：若存在阶段65步内 *BOUNDARY 覆盖，
 * 第一个基向量为常值指定位移覆盖向量；随后每个 *BASE MOTION 请求生成
 * 一个基向量，其单位边界向量在模型全部固定约束中该方向自由度的位置
 * 取 1，其他为 0。基础运动不修改模型全局约束。
 * model：模型；spec：分析请求；system：自由度映射与静力矩阵条目；
 * modes：存储模态；global_dof_count：整体自由度数；mode_count：模态数；
 * has_dashpot：模型是否含阻尼器；dashpot_frequency_dependent：阻尼器是否
 * 使用频率相关表；bases：输出基向量集合；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_build_boundary_bases(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxDynamicSystem *system,
                                    const CcxEigenResult *modes,
                                    size_t global_dof_count,
                                    size_t mode_count, int has_dashpot,
                                    int dashpot_frequency_dependent,
                                    CcxSteadyBoundaryBases *bases,
                                    CcxError *error)
{
    int base_count = 0;
    int total_count;
    int item_index = 0;
    int base_index;
    int status;

    ccx_steady_boundary_bases_init(bases);
    if (spec->steady_base_motion_count > 0) {
        if (spec->steady_base_motions == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响基础运动请求数组为空");
            return error->code;
        }
        base_count = (int)spec->steady_base_motion_count;
    }
    total_count = base_count +
                  ((spec->steady_boundary_override_count > 0) ? 1 : 0);
    if (total_count <= 0) {
        return CCX_OK;
    }
    bases->items = (CcxSteadyBoundaryBasis *)calloc(
        (size_t)total_count, sizeof(*bases->items));
    if (bases->items == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态频响边界激励基向量数组失败");
        return error->code;
    }
    bases->count = total_count;
    if (spec->steady_boundary_override_count > 0) {
        double *ub = NULL;
        CcxSteadyBoundaryBasis *item = &bases->items[item_index];

        status = ccx_steady_build_displacement_boundary(
            model, spec, global_dof_count, &ub, error);
        if (status != CCX_OK) {
            ccx_steady_boundary_bases_free(bases);
            return status;
        }
        if (ub == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响步内指定位移向量构造失败");
            ccx_steady_boundary_bases_free(bases);
            return error->code;
        }
        item->kind = 0;
        item->dof = 0;
        item->amplitude_index = -1;
        item->acceleration = 0;
        status = steady_build_one_basis(
            model, system, modes, ub, global_dof_count, mode_count,
            has_dashpot, dashpot_frequency_dependent, item, error);
        free(ub);
        if (status != CCX_OK) {
            ccx_steady_boundary_bases_free(bases);
            return status;
        }
        ++item_index;
    }
    for (base_index = 0; base_index < base_count; ++base_index) {
        const CcxSteadyBaseMotion *entry =
            &spec->steady_base_motions[base_index];
        CcxSteadyBoundaryBasis *item = &bases->items[item_index];
        double *ub;
        size_t constraint_index;

        if (entry->dof < 1 || entry->dof > 3 ||
            entry->amplitude_index < 0 ||
            entry->amplitude_index >= model->amplitude_count ||
            (entry->acceleration != 0 && entry->acceleration != 1)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "稳态频响基础运动请求无效或引用了不存在的振幅");
            ccx_steady_boundary_bases_free(bases);
            return error->code;
        }
        ub = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1, sizeof(*ub));
        if (ub == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响基础运动单位边界向量失败");
            ccx_steady_boundary_bases_free(bases);
            return error->code;
        }
        for (constraint_index = 0;
             constraint_index < (size_t)model->constraint_count;
             ++constraint_index) {
            const CcxConstraint *constraint =
                &model->constraints[constraint_index];
            unsigned int bit =
                1U << (unsigned int)(entry->dof - 1);

            if ((constraint->dof_mask & bit) == 0) {
                continue;
            }
            if (constraint->node_index < 0 ||
                constraint->node_index >= model->node_count) {
                free(ub);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响基础运动约束节点索引无效");
                ccx_steady_boundary_bases_free(bases);
                return error->code;
            }
            {
                size_t index =
                    (size_t)constraint->node_index * 6 +
                    (size_t)(entry->dof - 1);

                if (index < global_dof_count) {
                    ub[index] = 1.0;
                }
            }
        }
        item->kind = 1;
        item->dof = entry->dof;
        item->amplitude_index = entry->amplitude_index;
        item->acceleration = entry->acceleration;
        status = steady_build_one_basis(
            model, system, modes, ub, global_dof_count, mode_count,
            has_dashpot, dashpot_frequency_dependent, item, error);
        free(ub);
        if (status != CCX_OK) {
            ccx_steady_boundary_bases_free(bases);
            return status;
        }
        ++item_index;
    }
    return CCX_OK;
}

/*
 * 为 *STEADY STATE DYNAMICS,HARMONIC=NO 构造时间周期指定位移边界基向量：
 * 校验全部步内 *BOUNDARY 覆盖记录（节点、自由度、数值、振幅索引、全局
 * 零约束及重复冲突），按振幅曲线索引将覆盖记录分组，每组构造一个边界
 * 向量 ub（同组各覆盖按其指定位移值累加到对应自由度），再复用常值边界
 * 基构造流程得到 static_total、mass_projection 与常值阻尼器投影。
 * 基向量 kind=2，amplitude_index 为组对应的振幅索引，-1 表示无振幅的
 * 常值时间历史（仅直流分量）。
 * model：模型；spec：分析请求；system：自由度映射与静力矩阵；modes：存储
 * 模态；global_dof_count：整体自由度数；mode_count：模态数；has_dashpot：
 * 是否含阻尼器；dashpot_frequency_dependent：阻尼器是否频率相关；bases：
 * 输出基向量集合；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_build_nonharmonic_boundary_bases(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxDynamicSystem *system, const CcxEigenResult *modes,
    size_t global_dof_count, size_t mode_count, int has_dashpot,
    int dashpot_frequency_dependent, CcxSteadyBoundaryBases *bases,
    CcxError *error)
{
    size_t total = (size_t)spec->steady_boundary_override_count;
    ccx_int *unique = NULL;
    ccx_int *group_map = NULL;
    ccx_int *group_amp = NULL;
    size_t unique_count = 0;
    int group_count = 0;
    size_t i;
    int status = CCX_OK;

    ccx_steady_boundary_bases_init(bases);
    if (total == 0) {
        return CCX_OK;
    }
    if (spec->steady_boundary_overrides == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响指定位移覆盖记录数组为空");
        return error->code;
    }
    unique = (ccx_int *)malloc(total * sizeof(*unique));
    group_map = (ccx_int *)malloc(total * sizeof(*group_map));
    group_amp = (ccx_int *)malloc(total * sizeof(*group_amp));
    if (unique == NULL || group_map == NULL || group_amp == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非简谐周期指定位移分组数组失败");
        free(unique);
        free(group_map);
        free(group_amp);
        return error->code;
    }
    for (i = 0; i < total; ++i) {
        const CcxSteadyBoundaryOverride *entry =
            &spec->steady_boundary_overrides[i];
        size_t j;

        if (entry->node_index < 0 ||
            entry->node_index >= model->node_count ||
            entry->dof < 1 || entry->dof > 6 ||
            !isfinite(entry->value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移覆盖记录无效");
            status = error->code;
            goto cleanup;
        }
        if (entry->amplitude_index < -1 ||
            entry->amplitude_index >= model->amplitude_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响指定位移覆盖记录引用了无效振幅索引");
            status = error->code;
            goto cleanup;
        }
        {
            int covered = 0;
            size_t c;

            for (c = 0; c < (size_t)model->constraint_count; ++c) {
                const CcxConstraint *constraint = &model->constraints[c];
                unsigned int bit =
                    1U << (unsigned int)(entry->dof - 1);

                if (constraint->node_index != entry->node_index ||
                    (constraint->dof_mask & bit) == 0) {
                    continue;
                }
                if (constraint->amplitude_index[entry->dof - 1] != -1) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "稳态频响指定位移不支持振幅");
                    status = error->code;
                    goto cleanup;
                }
                if (constraint->prescribed[entry->dof - 1] != 0.0) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "稳态频响不支持模型全局非零指定位移");
                    status = error->code;
                    goto cleanup;
                }
                covered = 1;
                break;
            }
            if (!covered) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响指定位移所在自由度未固定：节点 %"
                              PRId64 " 自由度 %d",
                              model->nodes[entry->node_index].id,
                              entry->dof);
                status = error->code;
                goto cleanup;
            }
        }
        for (j = 0; j < unique_count; ++j) {
            const CcxSteadyBoundaryOverride *previous =
                &spec->steady_boundary_overrides[unique[j]];

            if (previous->node_index == entry->node_index &&
                previous->dof == entry->dof) {
                if (previous->value != entry->value ||
                    previous->amplitude_index != entry->amplitude_index) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "稳态频响指定位移重复定义冲突（节点索引 %"
                                  PRId64 "，自由度 %d）",
                                  entry->node_index, entry->dof);
                    status = error->code;
                    goto cleanup;
                }
                break;
            }
        }
        if (j < unique_count) {
            continue;
        }
        unique[unique_count++] = (ccx_int)i;
    }
    for (i = 0; i < unique_count; ++i) {
        const CcxSteadyBoundaryOverride *entry =
            &spec->steady_boundary_overrides[unique[i]];
        int g;

        for (g = 0; g < group_count; ++g) {
            if (group_amp[g] == entry->amplitude_index) {
                break;
            }
        }
        if (g == group_count) {
            group_amp[group_count] = entry->amplitude_index;
            ++group_count;
        }
        group_map[i] = g;
    }
    bases->items = (CcxSteadyBoundaryBasis *)calloc(
        (size_t)group_count, sizeof(*bases->items));
    if (bases->items == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非简谐周期指定位移基向量数组失败");
        status = error->code;
        goto cleanup;
    }
    bases->count = group_count;
    for (int g = 0; g < group_count; ++g) {
        double *ub = (double *)calloc(
            global_dof_count > 0 ? global_dof_count : 1, sizeof(*ub));
        CcxSteadyBoundaryBasis *item = &bases->items[g];

        if (ub == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非简谐周期指定位移向量失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < unique_count; ++i) {
            const CcxSteadyBoundaryOverride *entry;
            size_t index;

            if (group_map[i] != g) {
                continue;
            }
            entry = &spec->steady_boundary_overrides[unique[i]];
            index = (size_t)entry->node_index * 6 +
                    (size_t)(entry->dof - 1);
            if (index >= global_dof_count) {
                free(ub);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响指定位移自由度索引越界");
                status = error->code;
                goto cleanup;
            }
            ub[index] = entry->value;
        }
        item->kind = 2;
        item->dof = 0;
        item->amplitude_index = group_amp[g];
        item->acceleration = 0;
        status = steady_build_one_basis(
            model, system, modes, ub, global_dof_count, mode_count,
            has_dashpot, dashpot_frequency_dependent, item, error);
        free(ub);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    status = CCX_OK;

cleanup:
    free(group_amp);
    free(group_map);
    free(unique);
    if (status != CCX_OK) {
        ccx_steady_boundary_bases_free(bases);
    }
    return status;
}

/*
 * 按当前角频率计算各边界激励基向量的缩放系数：常值指定位移覆盖基
 * 系数恒为 1；基础运动基按振幅曲线在当前频率（cycles/time）的幅值
 * A(f) 求值，TYPE=DISPLACEMENT 时系数为 A(f)，TYPE=ACCELERATION 时
 * 按旧程序约定系数为 A(f)/(-omega^2)。参数或结果非有限时明确报错。
 * model：模型；bases：边界激励基向量集合；omega：角频率（rad/time）；
 * frequency_cycles：频率（cycles/time），用于振幅求值；coefficients：输出
 * 长度 bases->count 的系数数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_steady_evaluate_boundary_coefficients(
    const CcxModel *model, const CcxSteadyBoundaryBases *bases, double omega,
    double frequency_cycles, double *coefficients, CcxError *error)
{
    int i;

    if (bases->count <= 0) {
        return CCX_OK;
    }
    if (coefficients == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响基础运动系数数组为空");
        return error->code;
    }
    for (i = 0; i < bases->count; ++i) {
        const CcxSteadyBoundaryBasis *basis = &bases->items[i];
        double coefficient;

        if (basis->kind == 0) {
            coefficient = 1.0;
        } else if (basis->kind == 1) {
            double amplitude;
            double omega_squared;

            if (basis->amplitude_index < 0 ||
                basis->amplitude_index >= model->amplitude_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "稳态频响基础运动振幅索引无效");
                return error->code;
            }
            amplitude = ccx_model_amplitude_value_time(
                model, basis->amplitude_index, frequency_cycles, 0.0);
            if (!isfinite(amplitude)) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "稳态频响基础运动振幅值非有限");
                return error->code;
            }
            if (basis->acceleration) {
                omega_squared = omega * omega;
                if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态频响基础运动角频率无效");
                    return error->code;
                }
                coefficient = amplitude / (-omega_squared);
            } else {
                coefficient = amplitude;
            }
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态频响边界激励基向量类型无效");
            return error->code;
        }
        if (!isfinite(coefficient)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响基础运动边界系数非有限");
            return error->code;
        }
        coefficients[i] = coefficient;
    }
    return CCX_OK;
}

/*
 * 按给定基向量系数线性组合静态位移、质量投影与（常值阻尼器）阻尼器
 * 投影；组合结果逐分量累加并检查有限性。
 * bases：边界激励基向量集合；coefficients：长度 bases->count 的系数；
 * global_dof_count：整体自由度数；mode_count：模态数；include_dashpot：
 * 是否组合阻尼器投影；static_total：输出整体静态位移（长度
 * global_dof_count）；mass_projection：输出质量投影（长度 mode_count）；
 * dashpot_projection：输出阻尼器投影（长度 mode_count，可为 NULL）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，结果非有限返回 CCX_ERR_SOLVER。
 */
int ccx_steady_combine_boundary_bases(
    const CcxSteadyBoundaryBases *bases, const double *coefficients,
    size_t global_dof_count, size_t mode_count, int include_dashpot,
    double *static_total, double *mass_projection, double *dashpot_projection,
    CcxError *error)
{
    int i;
    size_t g;
    size_t mode;

    if (bases->count <= 0) {
        return CCX_OK;
    }
    if (coefficients == NULL || static_total == NULL ||
        mass_projection == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态频响边界激励组合参数为空");
        return error->code;
    }
    memset(static_total, 0, global_dof_count * sizeof(*static_total));
    memset(mass_projection, 0, mode_count * sizeof(*mass_projection));
    if (include_dashpot && dashpot_projection != NULL) {
        memset(dashpot_projection, 0,
               mode_count * sizeof(*dashpot_projection));
    }
    for (i = 0; i < bases->count; ++i) {
        const CcxSteadyBoundaryBasis *basis = &bases->items[i];
        double coefficient = coefficients[i];

        if (coefficient == 0.0) {
            continue;
        }
        for (g = 0; g < global_dof_count; ++g) {
            static_total[g] += coefficient * basis->static_total[g];
        }
        for (mode = 0; mode < mode_count; ++mode) {
            mass_projection[mode] +=
                coefficient * basis->mass_projection[mode];
        }
        if (include_dashpot && dashpot_projection != NULL &&
            basis->dashpot_projection != NULL) {
            for (mode = 0; mode < mode_count; ++mode) {
                dashpot_projection[mode] +=
                    coefficient * basis->dashpot_projection[mode];
            }
        }
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (!isfinite(static_total[g])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响基础运动静态位移非有限");
            return error->code;
        }
    }
    for (mode = 0; mode < mode_count; ++mode) {
        if (!isfinite(mass_projection[mode])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响基础运动质量投影非有限");
            return error->code;
        }
        if (include_dashpot && dashpot_projection != NULL &&
            !isfinite(dashpot_projection[mode])) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态频响基础运动阻尼器投影非有限");
            return error->code;
        }
    }
    return CCX_OK;
}
