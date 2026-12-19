/*
 * 结构动力学：dynamics_state 源文件。
 */

#include "dynamics_internal.h"

/*
 * 用 Gershgorin 界估算显式中心差分稳定临界时间步 2/omega_max。
 * system：动力学系统；mass_diagonal：自由方程对角质量；error：错误对象。
 * 返回值：大于零的临界时间步；刚度全为零时返回 0 表示无刚度限制。
 */
double dyn_explicit_stable_step(const CcxDynamicSystem *system,
                                       const double *mass_diagonal,
                                       CcxError *error)
{
    double *row_sum;
    double lambda_bound = 0.0;
    size_t i;
    ccx_int row;
    double result;

    row_sum = (double *)calloc((size_t)system->free_count, sizeof(*row_sum));
    if (row_sum == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稳定时间步估算数组失败");
        return 0.0;
    }
    for (i = 0; i < system->stiffness_count; ++i) {
        const CcxSolverEntry *entry = &system->stiffness[i];
        row_sum[entry->row] += fabs(entry->value);
    }
    for (row = 0; row < system->free_count; ++row) {
        double value = row_sum[row] / mass_diagonal[row];
        if (value > lambda_bound) {
            lambda_bound = value;
        }
    }
    free(row_sum);
    if (!(lambda_bound > 0.0)) {
        return 0.0;
    }
    result = 2.0 / sqrt(lambda_bound);
    if (!isfinite(result) || !(result > 0.0)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "显式稳定时间步计算无效");
        return 0.0;
    }
    return result;
}

/*
 * 计算给定整体位移、速度和加速度状态下的整体动态残差和单元应变能。
 * model：模型；system：动力学系统；u、v、a：整体状态向量；
 * external：整体外载荷向量；residual：输出长度 global_dof_count 的残差；
 * energy_node：输出长度 node_count 的节点分配应变能，允许为 NULL；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_global_state_residual(const CcxModel *model,
                                     const CcxDynamicSystem *system,
                                     const double *u, const double *v,
                                     const double *a, const double *external,
                                     double *residual, double *energy_node,
                                     CcxError *error)
{
    double *stiffness = NULL;
    double *mass = NULL;
    double *damping = NULL;
    double *local_u = NULL;
    double *local_v = NULL;
    double *local_a = NULL;
    double *local_internal = NULL;
    ccx_int *global_dof = NULL;
    size_t i;
    ccx_int g;
    int status = CCX_OK;

    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    mass = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                            CCX_MAX_ELEMENT_DOFS * sizeof(*mass));
    damping = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                               CCX_MAX_ELEMENT_DOFS * sizeof(*damping));
    local_u = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_u));
    local_v = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_v));
    local_a = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_a));
    local_internal = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                      sizeof(*local_internal));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (stiffness == NULL || mass == NULL || damping == NULL ||
        local_u == NULL || local_v == NULL || local_a == NULL ||
        local_internal == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配动态残差计算数组失败");
        status = error->code;
        goto cleanup;
    }
    memset(residual, 0, (size_t)system->global_dof_count * sizeof(*residual));
    if (energy_node != NULL) {
        memset(energy_node, 0, (size_t)system->node_count *
                               sizeof(*energy_node));
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int p;
        int q;
        double element_energy = 0.0;

        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        status = dyn_element_local_matrices(model, element, stiffness, mass,
                                            damping,
                                            system->implicit_solid_mass, NULL,
                                            error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        for (p = 0; p < local_count; ++p) {
            ccx_int dof = global_dof[p];
            local_u[p] = u[dof];
            local_v[p] = v[dof];
            local_a[p] = a[dof];
            local_internal[p] = 0.0;
        }
        for (p = 0; p < local_count; ++p) {
            double ku = 0.0;
            double mv = 0.0;
            double ma = 0.0;
            double cv = 0.0;
            for (q = 0; q < local_count; ++q) {
                ku += stiffness[p * local_count + q] * local_u[q];
                mv += mass[p * local_count + q] * local_v[q];
                ma += mass[p * local_count + q] * local_a[q];
                cv += damping[p * local_count + q] * local_v[q];
            }
            local_internal[p] = ku + ma + cv +
                                system->rayleigh_alpha * mv +
                                system->rayleigh_beta * ku;
            if (energy_node != NULL) {
                element_energy += 0.5 * local_u[p] * ku;
            }
        }
        for (p = 0; p < local_count; ++p) {
            residual[global_dof[p]] += local_internal[p];
        }
        if (energy_node != NULL) {
            double share = element_energy / (double)element->node_count;
            for (p = 0; p < element->node_count; ++p) {
                energy_node[element->node_index[p]] += share;
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        residual[g] -= external[g];
    }

cleanup:
    free(global_dof);
    free(local_internal);
    free(local_a);
    free(local_v);
    free(local_u);
    free(damping);
    free(mass);
    free(stiffness);
    return status;
}

/*
 * 向动态结果追加一个时间快照并复制状态数组。
 * result：动态结果；increment：增量序号；time：分析步时间；
 * u、v、a：整体空间 6 自由度状态，长度 6*node_count；
 * reactions：整体动态残差，长度 6*node_count；energy_node：节点分配应变能，
 * 未请求时为 NULL；store_energy：是否保存能量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_result_append_snapshot(CcxStaticResult *result, ccx_int increment,
                                      double time, const double *u,
                                      const double *v, const double *a,
                                      const double *reactions,
                                      const double *energy_node,
                                      int store_energy, ccx_int node_count,
                                      CcxError *error)
{
    ccx_int old_count = result->dynamic_output_count;
    ccx_int new_count = old_count + 1;
    size_t six_dofs = (size_t)node_count * 6;
    size_t three_dofs = (size_t)node_count * 3;
    ccx_int *new_increments;
    double *new_values;

    new_increments = (ccx_int *)realloc(
        result->dynamic_increments, (size_t)new_count * sizeof(*new_increments));
    if (new_increments == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果增量数组失败");
        return error->code;
    }
    result->dynamic_increments = new_increments;
    result->dynamic_increments[old_count] = increment;

    new_values = (double *)realloc(result->dynamic_times,
                                   (size_t)new_count * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果时间数组失败");
        return error->code;
    }
    result->dynamic_times = new_values;
    result->dynamic_times[old_count] = time;

    new_values = (double *)realloc(
        result->dynamic_displacements,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果位移数组失败");
        return error->code;
    }
    result->dynamic_displacements = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], u,
           six_dofs * sizeof(*u));

    new_values = (double *)realloc(
        result->dynamic_velocities,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果速度数组失败");
        return error->code;
    }
    result->dynamic_velocities = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], v,
           six_dofs * sizeof(*v));

    new_values = (double *)realloc(
        result->dynamic_accelerations,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果加速度数组失败");
        return error->code;
    }
    result->dynamic_accelerations = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], a,
           six_dofs * sizeof(*a));

    new_values = (double *)realloc(
        result->dynamic_reactions,
        (size_t)new_count * six_dofs * sizeof(*new_values));
    if (new_values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果反力数组失败");
        return error->code;
    }
    result->dynamic_reactions = new_values;
    memcpy(&new_values[(size_t)old_count * six_dofs], reactions,
           six_dofs * sizeof(*reactions));
    (void)three_dofs;

    if (store_energy) {
        new_values = (double *)realloc(
            result->dynamic_energies,
            (size_t)new_count * (size_t)node_count * sizeof(*new_values));
        if (new_values == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果能量数组失败");
            return error->code;
        }
        result->dynamic_energies = new_values;
        memcpy(&new_values[(size_t)old_count * (size_t)node_count], energy_node,
               (size_t)node_count * sizeof(*energy_node));
    }
    result->dynamic_output_count = new_count;
    return CCX_OK;
}

/*
 * 计算并保存指定时间点的动态结果快照。
 * model：模型；system：动力学系统；result：动态结果；u_free、v_free、a_free：
 * 自由方程状态；time：分析步时间；increment：增量序号；store_energy：是否保存
 * 应变能；error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int dyn_store_snapshot(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxStaticResult *result, const double *u_free,
                              const double *v_free, const double *a_free,
                              double time, ccx_int increment, int store_energy,
                              CcxError *error)
{
    double *u = NULL;
    double *v = NULL;
    double *a = NULL;
    double *external = NULL;
    double *residual = NULL;
    double *energy = NULL;
    double *newton_ref_free = NULL;
    double *newton_cur_free = NULL;
    double *newton_ref_global = NULL;
    double *newton_cur_global = NULL;
    int status;

    u = (double *)calloc((size_t)system->global_dof_count, sizeof(*u));
    v = (double *)calloc((size_t)system->global_dof_count, sizeof(*v));
    a = (double *)calloc((size_t)system->global_dof_count, sizeof(*a));
    external = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*external));
    residual = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*residual));
    if (store_energy) {
        energy = (double *)calloc((size_t)system->node_count, sizeof(*energy));
    }
    if (u == NULL || v == NULL || a == NULL || external == NULL ||
        residual == NULL || (store_energy && energy == NULL)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动态快照状态数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_expand_free_vector(system, u_free, u);
    dyn_expand_free_vector(system, v_free, v);
    dyn_expand_free_vector(system, a_free, a);
    dyn_evaluate_load_vector(model, &system->loads, time, system->free_count,
                             system->global_dof_count, NULL, external);
    if (dyn_model_has_newton(model)) {
        size_t global_count = (size_t)system->global_dof_count;
        ccx_int g;

        newton_ref_free = (double *)calloc(
            (size_t)(system->free_count > 0 ? system->free_count : 1),
            sizeof(*newton_ref_free));
        newton_cur_free = (double *)calloc(
            (size_t)(system->free_count > 0 ? system->free_count : 1),
            sizeof(*newton_cur_free));
        newton_ref_global = (double *)calloc(
            global_count > 0 ? global_count : 1, sizeof(*newton_ref_global));
        newton_cur_global = (double *)calloc(
            global_count > 0 ? global_count : 1, sizeof(*newton_cur_global));
        if (newton_ref_free == NULL || newton_cur_free == NULL ||
            newton_ref_global == NULL || newton_cur_global == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 NEWTON 快照载荷数组失败");
            status = error->code;
            goto cleanup;
        }
        status = dyn_newton_load_vector(model, system, NULL, newton_ref_free,
                                        newton_ref_global, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = dyn_newton_load_vector(model, system, u, newton_cur_free,
                                        newton_cur_global, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (g = 0; g < system->global_dof_count; ++g) {
            external[g] += newton_cur_global[g] - newton_ref_global[g];
        }
    }
    status = dyn_global_state_residual(model, system, u, v, a, external,
                                       residual, energy, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = dyn_result_append_snapshot(result, increment, time, u, v, a,
                                        residual, energy, store_energy,
                                        system->node_count, error);

cleanup:
    free(newton_cur_global);
    free(newton_ref_global);
    free(newton_cur_free);
    free(newton_ref_free);
    free(energy);
    free(residual);
    free(external);
    free(a);
    free(v);
    free(u);
    return status;
}

/*
 * 计算并保存给定整体状态向量的动态结果快照（用于模态动力基础运动等
 * 含非零固定自由度位移与速度的路径）。
 * model：模型；system：动力学系统；result：动态结果；u、v、a：长度
 * global_dof_count 的整体位移、速度和加速度；time：分析步时间；
 * increment：增量序号；store_energy：是否保存应变能；error：错误对象。
 * 外部载荷按给定时间从系统载荷组求值，残差和单元应变能按整体状态计算，
 * 快照直接复制整体状态数组。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int dyn_store_snapshot_global(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxStaticResult *result, const double *u,
                              const double *v, const double *a, double time,
                              ccx_int increment, int store_energy,
                              CcxError *error)
{
    double *external = NULL;
    double *residual = NULL;
    double *energy = NULL;
    int status;

    if (model == NULL || system == NULL || result == NULL || u == NULL ||
        v == NULL || a == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动态整体快照参数为空");
        return error->code;
    }
    external = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*external));
    residual = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*residual));
    if (store_energy) {
        energy = (double *)calloc((size_t)system->node_count, sizeof(*energy));
    }
    if (external == NULL || residual == NULL ||
        (store_energy && energy == NULL)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配动态整体快照状态数组失败");
        status = error->code;
        goto cleanup;
    }
    dyn_evaluate_load_vector(model, &system->loads, time, system->free_count,
                             system->global_dof_count, NULL, external);
    status = dyn_global_state_residual(model, system, u, v, a, external,
                                       residual, energy, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = dyn_result_append_snapshot(result, increment, time, u, v, a,
                                        residual, energy, store_energy,
                                        system->node_count, error);

cleanup:
    free(energy);
    free(residual);
    free(external);
    return status;
}

/*
 * 计算两个正整数的最大公约数。
 * a、b：输入整数；返回值：最大公约数，零输入按另一个数返回。
 */
static ccx_int dyn_gcd(ccx_int a, ccx_int b)
{
    while (b != 0) {
        ccx_int remainder = a % b;
        a = b;
        b = remainder;
    }
    return a < 0 ? -a : a;
}

/*
 * 根据输出请求计算时间快照保存间隔，返回 0 表示只保存最终时刻。
 * spec：分析请求。节点文件和单元文件频率为正时取最大公约数；
 * 全部输出频率为零或没有输出请求时返回 0。
 */
ccx_int dyn_output_stride(const CcxAnalysisSpec *spec)
{
    ccx_int stride = 0;
    ccx_int frequency;
    int node_file = spec->node_file_u || spec->node_file_rot ||
                    spec->node_file_nt || spec->node_file_v ||
                    spec->node_file_rf;
    int el_file = spec->el_file_ener || spec->el_file_s ||
                  spec->el_file_e || spec->el_file_peeq;
    int node_print = spec->node_print_u || spec->node_print_rot ||
                     spec->node_print_nt || spec->node_print_rf ||
                     spec->node_print_v;
    int el_print = spec->el_print_s || spec->el_print_e ||
                   spec->el_print_me || spec->el_print_cent ||
                   spec->el_print_peeq ||
                   spec->el_print_coord || spec->el_print_else ||
                   spec->el_print_elke || spec->el_print_evol;

    if (node_file) {
        frequency = spec->node_file_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (el_file) {
        frequency = spec->el_file_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (spec->node_print_request_count > 0) {
        ccx_int i;

        for (i = 0; i < spec->node_print_request_count; ++i) {
            const CcxNodePrintRequest *request =
                &spec->node_print_requests[i];

            /* 使用 TIMEPOINTS 的块由自适应时点网格控制快照，不参与步长。 */
            if (request->timepoints[0] != '\0') {
                continue;
            }
            frequency = (ccx_int)request->frequency;
            if (frequency > 0) {
                stride = (stride == 0) ? frequency
                                       : dyn_gcd(stride, frequency);
            }
        }
    } else if (node_print) {
        frequency = (ccx_int)spec->node_print_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    if (el_print) {
        frequency = (ccx_int)spec->el_print_frequency;
        if (frequency > 0) {
            stride = (stride == 0) ? frequency : dyn_gcd(stride, frequency);
        }
    }
    return stride;
}

/*
 * 把静态预载结果平移部分转换为整体位移向量并检查多点约束一致性。
 * model：模型；free_u：输出自由方程初始位移；preload：预载分析结果；
 * free_index、expansions：自由度映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，初始状态与多点约束不一致返回相应错误码。
 */
int dyn_initial_from_preload(const CcxModel *model, double *free_u,
                                    const CcxStaticResult *preload,
                                    const ccx_int *free_index,
                                    const CcxDofExpansion *expansions,
                                    ccx_int global_dof_count,
                                    CcxError *error)
{
    double *global_u;
    ccx_int g;
    ccx_int j;
    size_t i;

    global_u = (double *)calloc((size_t)global_dof_count, sizeof(*global_u));
    if (global_u == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配预载位移数组失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        global_u[i * 6] = preload->displacements[i * 3];
        global_u[i * 6 + 1] = preload->displacements[i * 3 + 1];
        global_u[i * 6 + 2] = preload->displacements[i * 3 + 2];
        global_u[i * 6 + 3] = preload->rotations[i * 3];
        global_u[i * 6 + 4] = preload->rotations[i * 3 + 1];
        global_u[i * 6 + 5] = preload->rotations[i * 3 + 2];
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (free_index[g] != CCX_INDEX_NONE) {
            free_u[free_index[g]] = global_u[g];
        }
    }
    for (g = 0; g < global_dof_count; ++g) {
        if (free_index[g] == CCX_INDEX_NONE && expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < expansions[g].count; ++j) {
                value += expansions[g].terms[j].coefficient *
                         free_u[expansions[g].terms[j].index];
            }
            if (fabs(value - global_u[g]) >
                1.0e-8 * (1.0 + fabs(global_u[g]))) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "静力预载位移不满足多点约束");
                free(global_u);
                return error->code;
            }
        }
    }
    free(global_u);
    return CCX_OK;
}

/*
 * 把输入初始条件记录映射到整体初始位移和速度，并校验边界与多点约束一致性。
 * model：模型；spec：分析请求；system：动力学系统；has_preload：是否有静力预载；
 * u_free：输出自由方程初始位移；v_free：输出自由方程初始速度；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入违反约束返回相应错误码。
 */
int dyn_prepare_initial_state(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const CcxDynamicSystem *system,
                                     int has_preload, double *u_free,
                                     double *v_free, CcxError *error)
{
    double *global_u;
    double *global_v;
    ccx_int g;
    ccx_int j;
    size_t i;

    (void)model;
    global_u = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*global_u));
    global_v = (double *)calloc((size_t)system->global_dof_count,
                                sizeof(*global_v));
    if (global_u == NULL || global_v == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配初始状态数组失败");
        free(global_u);
        free(global_v);
        return error->code;
    }
    for (i = 0; i < (size_t)spec->initial_displacement_count; ++i) {
        const CcxInitialCondition *entry = &spec->initial_displacements[i];
        ccx_int gdof = entry->node_index * 6 + (entry->dof - 1);
        global_u[gdof] = entry->value;
    }
    for (i = 0; i < (size_t)spec->initial_velocity_count; ++i) {
        const CcxInitialCondition *entry = &spec->initial_velocities[i];
        ccx_int gdof = entry->node_index * 6 + (entry->dof - 1);
        global_v[gdof] = entry->value;
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (!system->active[g] &&
            (global_u[g] != 0.0 || global_v[g] != 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "初始条件作用在非活动自由度上");
            free(global_u);
            free(global_v);
            return error->code;
        }
        if (system->fixed[g] &&
            (global_u[g] != 0.0 || global_v[g] != 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "固定自由度存在非零初始条件");
            free(global_u);
            free(global_v);
            return error->code;
        }
    }
    if (has_preload) {
        for (i = 0; i < (size_t)spec->initial_displacement_count; ++i) {
            const CcxInitialCondition *entry = &spec->initial_displacements[i];
            if (entry->value != 0.0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "静力预载步后不能同时给出非零初始位移");
                free(global_u);
                free(global_v);
                return error->code;
            }
        }
    } else {
        for (g = 0; g < system->global_dof_count; ++g) {
            if (system->free_index[g] != CCX_INDEX_NONE) {
                u_free[system->free_index[g]] = global_u[g];
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] != CCX_INDEX_NONE) {
            v_free[system->free_index[g]] = global_v[g];
        }
    }
    if (!has_preload) {
        for (g = 0; g < system->global_dof_count; ++g) {
            if (system->free_index[g] == CCX_INDEX_NONE &&
                system->expansions[g].count > 0) {
                double value = 0.0;
                for (j = 0; j < system->expansions[g].count; ++j) {
                    value += system->expansions[g].terms[j].coefficient *
                             u_free[system->expansions[g].terms[j].index];
                }
                if (fabs(value - global_u[g]) >
                    1.0e-10 * (1.0 + fabs(global_u[g]))) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "初始位移不满足多点约束");
                    free(global_u);
                    free(global_v);
                    return error->code;
                }
            }
        }
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] == CCX_INDEX_NONE &&
            system->expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < system->expansions[g].count; ++j) {
                value += system->expansions[g].terms[j].coefficient *
                         v_free[system->expansions[g].terms[j].index];
            }
            if (fabs(value - global_v[g]) >
                1.0e-10 * (1.0 + fabs(global_v[g]))) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "初始速度不满足多点约束");
                free(global_u);
                free(global_v);
                return error->code;
            }
        }
    }
    free(global_u);
    free(global_v);
    return CCX_OK;
}

/*
 * 构造显式动力学的集中质量矩阵。
 * model：模型；system：动力学系统；entries_out：输出稀疏条目数组；
 * entry_count_out：输出条目数量；diagonal_out：输出自由方程质量对角估计；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 对非偏梁单元沿用局部质量矩阵行和的集中质量；对非零偏移梁单元先在
 * 重心轴求零偏移局部质量行和，再按 M_lump = G^T*diag(D_c)*G 变换到参考轴，
 * 以保持参考自由度下集中质量的正定性和重心坐标动力响应一致性；
 * 对含非零偏移的壳单元保留局部一致质量块，避免偏移耦合导致转角行和
 * 非正，由调用方通过 SPOOLES 求解质量方程。
 */
int dyn_build_explicit_mass(const CcxModel *model,
                                   const CcxDynamicSystem *system,
                                   CcxSolverEntry **entries_out,
                                   size_t *entry_count_out,
                                   double **diagonal_out, CcxError *error)
{
    CcxSolverEntry *entries = NULL;
    double *diagonal = NULL;
    double *local_mass = NULL;
    double *local_lump = NULL;
    double *mass_zero = NULL;
    ccx_int *global_dof = NULL;
    size_t entry_count = 0;
    size_t capacity = 0;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    size_t element_index;
    int status = CCX_OK;

    local_mass = (double *)malloc(matrix_size * sizeof(*local_mass));
    local_lump = (double *)malloc(matrix_size * sizeof(*local_lump));
    mass_zero = (double *)malloc(matrix_size * sizeof(*mass_zero));
    global_dof = (ccx_int *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                   sizeof(*global_dof));
    diagonal = (double *)calloc(
        system->free_count > 0 ? (size_t)system->free_count : 1,
        sizeof(*diagonal));
    if (local_mass == NULL || local_lump == NULL || mass_zero == NULL ||
        global_dof == NULL || diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式集中质量装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < (size_t)model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        int i;
        int j;
        int k;

        if (info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        dyn_element_global_dofs(element, global_dof);
        status = dyn_element_local_matrices(model, element, NULL, local_mass,
                                            NULL, 0, NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memset(local_lump, 0,
               (size_t)local_count * (size_t)local_count *
                   sizeof(*local_lump));
        if (info->category == CCX_CATEGORY_BEAM) {
            const CcxSection *section = &model->sections[element->section_index];
            if (section->beam_offset1 != 0.0 ||
                section->beam_offset2 != 0.0) {
                CcxBeamGeometry geometry;
                CcxSection zero_section = *section;
                double transform[18 * 18];
                double *row_sum;
                double *centroid_mass;

                zero_section.beam_offset1 = 0.0;
                zero_section.beam_offset2 = 0.0;
                status = dyn_build_beam_geometry(model, element, section,
                                                 &geometry, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = ccx_beam_mass(
                    element->type, &geometry, &zero_section,
                    &model->materials[section->material_index], mass_zero,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                row_sum = (double *)calloc((size_t)local_count,
                                           sizeof(*row_sum));
                centroid_mass = (double *)calloc(
                    (size_t)local_count * (size_t)local_count,
                    sizeof(*centroid_mass));
                if (row_sum == NULL || centroid_mass == NULL) {
                    free(row_sum);
                    free(centroid_mass);
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配显式梁集中质量数组失败");
                    status = error->code;
                    goto cleanup;
                }
                for (i = 0; i < local_count; ++i) {
                    for (j = 0; j < local_count; ++j) {
                        row_sum[i] += mass_zero[i * local_count + j];
                    }
                }
                {
                    int positive = 1;
                    for (i = 0; i < local_count; ++i) {
                        if (!(row_sum[i] > 0.0)) {
                            positive = 0;
                            break;
                        }
                    }
                    if (!positive) {
                        for (i = 0; i < local_count; ++i) {
                            row_sum[i] = mass_zero[i * local_count + i];
                        }
                    }
                }
                status = dyn_beam_offset_transform(&geometry, section,
                                                   transform, error);
                if (status != CCX_OK) {
                    free(row_sum);
                    free(centroid_mass);
                    goto cleanup;
                }
                for (i = 0; i < local_count; ++i) {
                    for (j = 0; j < local_count; ++j) {
                        double value = 0.0;
                        for (k = 0; k < local_count; ++k) {
                            value += transform[k * local_count + i] *
                                     row_sum[k] *
                                     transform[k * local_count + j];
                        }
                        centroid_mass[i * local_count + j] = value;
                    }
                }
                memcpy(local_lump, centroid_mass,
                       (size_t)local_count * (size_t)local_count *
                           sizeof(*local_lump));
                free(row_sum);
                free(centroid_mass);
            } else {
                for (i = 0; i < local_count; ++i) {
                    double row_sum = 0.0;
                    for (j = 0; j < local_count; ++j) {
                        row_sum += local_mass[i * local_count + j];
                    }
                    local_lump[i * local_count + i] = row_sum;
                }
            }
        } else if (info->category == CCX_CATEGORY_SHELL &&
                   (model->sections[element->section_index].offset != 0.0 ||
                    model->sections[element->section_index].composite)) {
            /*
             * 偏移壳采用一致质量块装配：偏移引起的平动-转角耦合会使
             * 质量行和的转角分量可能非正，直接对角集中会失去正性；
             * 保留局部一致质量矩阵并由 SPOOLES 求解质量方程。
             */
            memcpy(local_lump, local_mass,
                   (size_t)local_count * (size_t)local_count *
                       sizeof(*local_lump));
        } else if (info->category != CCX_CATEGORY_SPRING &&
                   info->category != CCX_CATEGORY_DASHPOT) {
            for (i = 0; i < local_count; ++i) {
                double row_sum = 0.0;
                for (j = 0; j < local_count; ++j) {
                    row_sum += local_mass[i * local_count + j];
                }
                local_lump[i * local_count + i] = row_sum;
            }
        }
        status = dyn_assemble_element_matrix(
            local_lump, local_count, global_dof, system, &entries,
            &entry_count, &capacity, diagonal, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    *entries_out = entries;
    *entry_count_out = entry_count;
    *diagonal_out = diagonal;
    free(local_mass);
    free(local_lump);
    free(mass_zero);
    free(global_dof);
    return CCX_OK;

cleanup:
    free(entries);
    free(diagonal);
    free(local_mass);
    free(local_lump);
    free(mass_zero);
    free(global_dof);
    return status;
}

/*
 * 用 SPOOLES 求解 M*a = rhs，得到自由方程初始加速度向量。
 * system：动力学系统；rhs：自由方程右端；acceleration：输出自由方程加速度；
 * error：错误对象。返回值：成功返回 CCX_OK，奇异或内存不足返回相应错误码。
 */
int dyn_solve_mass_acceleration(const CcxDynamicSystem *system,
                                       const double *rhs, double *acceleration,
                                       CcxError *error)
{
    CcxSolverInfo info;

    memset(&info, 0, sizeof(info));
    if (system->mass_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学质量矩阵为空");
        return error->code;
    }
    return ccx_solver_spooles_solve(system->free_count, system->mass,
                                    system->mass_count, rhs, acceleration,
                                    &info, error);
}

/*
 * 追加一个显式接触动力快照：复制整体位移/速度/加速度/自定义反力，并按
 * 快照连续保存逐单元内能与动能数组。
 * model：模型；system：动力系统；result：动态结果；u、v、a：整体状态；
 * reactions：整体自定义反力；element_internal、element_kinetic：逐单元
 * 内能与动能数组（允许为 NULL）；time：分析步时间；increment：增量序号；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
int dyn_store_snapshot_custom(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxStaticResult *result, const double *u,
                              const double *v, const double *a,
                              const double *reactions,
                              const double *element_internal,
                              const double *element_kinetic, double time,
                              ccx_int increment, CcxError *error)
{
    ccx_int old_count;
    ccx_int new_count;
    size_t six_dofs;
    size_t element_count;
    double *values;

    if (model == NULL || system == NULL || result == NULL || u == NULL ||
        v == NULL || a == NULL || reactions == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "自定义动态快照参数为空");
        return error->code;
    }
    old_count = result->dynamic_output_count;
    new_count = old_count + 1;
    six_dofs = (size_t)system->node_count * 6;
    element_count = (size_t)model->element_count;
    values = (double *)realloc(result->dynamic_increments,
                               (size_t)new_count *
                                   sizeof(*result->dynamic_increments));
    if (values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果增量数组失败");
        return error->code;
    }
    result->dynamic_increments = (ccx_int *)values;
    result->dynamic_increments[old_count] = increment;
    values = (double *)realloc(result->dynamic_times,
                               (size_t)new_count * sizeof(*values));
    if (values == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "扩展动态结果时间数组失败");
        return error->code;
    }
    result->dynamic_times = values;
    result->dynamic_times[old_count] = time;
    {
        const double *sources[4] = {u, v, a, reactions};
        double **targets[4] = {&result->dynamic_displacements,
                               &result->dynamic_velocities,
                               &result->dynamic_accelerations,
                               &result->dynamic_reactions};
        int k;

        for (k = 0; k < 4; ++k) {
            double *target = (double *)realloc(
                *targets[k],
                (size_t)new_count * six_dofs * sizeof(*target));
            if (target == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "扩展动态结果状态数组失败");
                return error->code;
            }
            *targets[k] = target;
            memcpy(&target[(size_t)old_count * six_dofs], sources[k],
                   six_dofs * sizeof(*sources[k]));
        }
    }
    if (element_count > 0) {
        double *internal = (double *)realloc(
            result->dynamic_element_internal_energy,
            (size_t)new_count * element_count * sizeof(*internal));
        double *kinetic;

        if (internal == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "扩展动态逐单元内能数组失败");
            return error->code;
        }
        result->dynamic_element_internal_energy = internal;
        kinetic = (double *)realloc(
            result->dynamic_element_kinetic_energy,
            (size_t)new_count * element_count * sizeof(*kinetic));
        if (kinetic == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "扩展动态逐单元动能数组失败");
            return error->code;
        }
        result->dynamic_element_kinetic_energy = kinetic;
        if (element_internal != NULL) {
            memcpy(&internal[(size_t)old_count * element_count],
                   element_internal, element_count * sizeof(*internal));
        } else {
            memset(&internal[(size_t)old_count * element_count], 0,
                   element_count * sizeof(*internal));
        }
        if (element_kinetic != NULL) {
            memcpy(&kinetic[(size_t)old_count * element_count],
                   element_kinetic, element_count * sizeof(*kinetic));
        } else {
            memset(&kinetic[(size_t)old_count * element_count], 0,
                   element_count * sizeof(*kinetic));
        }
    }
    result->dynamic_output_count = new_count;
    return CCX_OK;
}
