/*
 * 稳态耦合温度-位移求解：coupled_steady 源文件。
 * 实现单分析步稳态耦合与“线性静力+耦合稳态”两步混合序列的顺序求解：
 * 每个增量先按温度边界 ramp 求解稳态导热，再按当前温度场求解线性或
 * 几何非线性热弹性静力平衡。
 */

#include "analysis_internal.h"
#include "coupled_internal.h"
#include "heat_internal.h"
#include "nlgeom_internal.h"
#include "solver.h"
#include "element.h"

/*
 * 初始化稳态耦合结果结构并清零。
 * result：待初始化的结果结构。
 */
void ccx_coupled_steady_result_init(CcxCoupledSteadyResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放稳态耦合结果拥有的全部动态数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_coupled_steady_result_free(CcxCoupledSteadyResult *result)
{
    ccx_int i;

    if (result == NULL) {
        return;
    }
    free(result->increment_times);
    free(result->increment_temperatures);
    if (result->increment_results != NULL) {
        for (i = 0; i < result->increment_count; ++i) {
            ccx_static_result_free(&result->increment_results[i]);
        }
        free(result->increment_results);
    }
    ccx_static_result_free(&result->first_step);
    ccx_coupled_steady_result_init(result);
}

/*
 * 按稳态导热方程组装自由温度方程的稀疏矩阵与右端向量。
 * model：模型；map：热自由度映射（fixed_value 为当前增量边界值）；
 * entries/count/capacity：自由方程条目数组；rhs：右端向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或内存错误返回相应错误码。
 */
static int steady_assemble_thermal(const CcxModel *model,
                                   const CcxCoupledThermalMap *map,
                                   CcxSolverEntry **entries, size_t *count,
                                   size_t *capacity, double *rhs,
                                   CcxError *error)
{
    size_t element_count = (size_t)model->element_count;
    size_t element_index;

    for (element_index = 0; element_index < element_count; ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxSection *section;
        const CcxMaterial *material;
        const CcxQuadratureRule *rule;
        CcxSolidGeometry geometry;
        int point;
        int node_a;
        int node_b;
        int node_count;
        int status;

        if (element->removed) {
            continue;
        }
        if (element->section_index < 0 ||
            (size_t)element->section_index >= (size_t)model->section_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态耦合单元截面索引无效：%" PRId64, element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            (size_t)section->material_index >=
                (size_t)model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "稳态耦合单元材料索引无效：%" PRId64, element->id);
            return error->code;
        }
        material = &model->materials[section->material_index];
        rule = ccx_solid_quadrature(element->type);
        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (rule == NULL || rule->point_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "稳态耦合导热单元缺少积分规则：%" PRId64,
                          element->id);
            return error->code;
        }
        node_count = ccx_heat_element_node_count(element);
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double weight;

            status = ccx_solid_shape_evaluate(&geometry, &rule->points[point],
                                              &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                return status;
            }
            for (node_a = 0; node_a < node_count; ++node_a) {
                ccx_int global_a = element->node_index[node_a];
                ccx_int row;

                if (map->fixed[global_a]) {
                    continue;
                }
                row = map->free_index[global_a];
                for (node_b = 0; node_b < node_count; ++node_b) {
                    ccx_int global_b = element->node_index[node_b];
                    double dot = 0.0;
                    double value;
                    int d;

                    for (d = 0; d < 3; ++d) {
                        dot += shape.derivative_global[node_a][d] *
                               shape.derivative_global[node_b][d];
                    }
                    value = material->conductivity * weight * dot;
                    if (value == 0.0) {
                        continue;
                    }
                    if (map->fixed[global_b]) {
                        rhs[row] -= value * map->fixed_value[global_b];
                    } else {
                        status = coupled_add_entry(
                            entries, count, capacity, row,
                            map->free_index[global_b], value, error);
                        if (status != CCX_OK) {
                            return status;
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 求解当前边界温度下的稳态导热场。
 * model：模型；map：热自由度映射；temperature_new：输出各节点温度；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，矩阵奇异或内存错误返回相应错误码。
 */
static int steady_solve_temperature(const CcxModel *model,
                                    const CcxCoupledThermalMap *map,
                                    double *temperature_new,
                                    CcxError *error)
{
    size_t node_count = (size_t)model->node_count;
    size_t free_count = (size_t)map->free_count;
    CcxSolverEntry *entries = NULL;
    size_t entry_count = 0;
    size_t entry_capacity = 0;
    double *rhs = NULL;
    double *solution = NULL;
    size_t i;
    int status;

    rhs = (double *)calloc(free_count > 0 ? free_count : 1, sizeof(*rhs));
    solution = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*solution));
    if (rhs == NULL || solution == NULL) {
        free(rhs);
        free(solution);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态耦合导热方程向量失败");
        return error->code;
    }
    status = steady_assemble_thermal(model, map, &entries, &entry_count,
                                     &entry_capacity, rhs, error);
    if (status == CCX_OK) {
        status = coupled_solve_linear(free_count, entries, entry_count, rhs,
                                      solution, error);
    }
    if (status == CCX_OK) {
        for (i = 0; i < node_count; ++i) {
            if (map->fixed[i]) {
                temperature_new[i] = map->fixed_value[i];
            } else {
                temperature_new[i] = solution[map->free_index[i]];
                if (!isfinite(temperature_new[i])) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "稳态耦合温度解包含非有限数");
                    status = error->code;
                    break;
                }
            }
        }
    }
    free(entries);
    free(rhs);
    free(solution);
    return status;
}

/*
 * 为机械求解构造局部请求：清除耦合/多步标志并写入当前温度场。
 * spec：原分析请求；temperature：各节点当前总温度；entries：输出温度记录数组
 * （由调用者分配并释放）；local：输出局部请求；nlgeom：是否几何非线性；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int steady_build_mechanical_spec(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        const double *temperature,
                                        CcxTemperatureEntry *entries,
                                        CcxAnalysisSpec *local, int nlgeom,
                                        CcxError *error)
{
    size_t i;

    ccx_analysis_spec_init(local);
    local->has_static = 1;
    local->nlgeom = nlgeom;
    local->step_count = 1;
    local->output_step_number = 1;
    local->step_time = 1.0;
    local->static_time_period = 1.0;
    local->static_initial_increment = 1.0;
    local->static_min_increment = 1.0;
    local->static_max_increment = 1.0;
    local->static_direct = 1;
    local->controls_i0 = spec->controls_i0;
    local->controls_time_incrementation =
        spec->controls_time_incrementation;
    memcpy(local->controls_integer, spec->controls_integer,
           sizeof(local->controls_integer));
    memcpy(local->controls_real, spec->controls_real,
           sizeof(local->controls_real));
    for (i = 0; i < (size_t)model->node_count; ++i) {
        entries[i].node_index = (ccx_int)i;
        entries[i].value = temperature[i];
    }
    local->temperatures = entries;
    local->temperature_count = model->node_count;
    local->temperature_capacity = (size_t)model->node_count;
    (void)error;
    return CCX_OK;
}

/*
 * 按给定温度场求解线性热弹性静力平衡。
 * model：模型；spec：分析请求；temperature：各节点总温度；result：输出结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或内存错误返回相应错误码。
 */
static int steady_solve_mechanical_linear(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const double *temperature,
                                          CcxStaticResult *result,
                                          CcxError *error)
{
    CcxAnalysisSpec local;
    CcxTemperatureEntry *entries = NULL;
    int status;

    entries = (CcxTemperatureEntry *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*entries));
    if (entries == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态机械温度记录失败");
        return error->code;
    }
    status = steady_build_mechanical_spec(model, spec, temperature, entries,
                                          &local, 0, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, &local, result, error);
    }
    free(entries);
    return status;
}

/*
 * 按给定温度场和上一增量位移求解几何非线性热弹性静力平衡。
 * 机械应变采用旧耦合路径的 F-Theta 约定，使均匀自由热膨胀不产生残余
 * 应力；每个稳态增量作为一次固定增量 Newton 求解。
 * model：模型；spec：分析请求；temperature：各节点总温度；
 * prev_u：上一增量末 6 自由度总位移（输入，不修改）；result：输出结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，不收敛或内存错误返回相应错误码。
 */
static int steady_solve_mechanical_nl(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const double *temperature,
                                      const double *prev_u,
                                      CcxStaticResult *result,
                                      CcxError *error)
{
    CcxAnalysisSpec local;
    CcxTemperatureEntry *entries = NULL;
    CcxNlWorkspace workspace;
    size_t node_count = (size_t)model->node_count;
    size_t global_count = node_count * 6;
    int iterations = 0;
    double residual = 0.0;
    size_t i;
    int status;

    memset(&workspace, 0, sizeof(workspace));
    entries = (CcxTemperatureEntry *)calloc(
        node_count > 0 ? node_count : 1, sizeof(*entries));
    if (entries == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态机械温度记录失败");
        return error->code;
    }
    status = steady_build_mechanical_spec(model, spec, temperature, entries,
                                          &local, 1, error);
    if (status == CCX_OK) {
        status = nl_workspace_init(&workspace, model, &local, NULL, error);
    }
    if (status == CCX_OK) {
        workspace.temperature_direct = 1;
        workspace.has_temperature = 1;
        workspace.prescribed_step = 1;
        workspace.absolute_residual_tolerance = 1.0e-8;
        for (i = 0; i < node_count; ++i) {
            workspace.temperature_total[i] = temperature[i];
            workspace.temperature_change[i] =
                temperature[i] - model->nodes[i].initial_temperature;
        }
        for (i = 0; i < (size_t)model->element_count; ++i) {
            workspace.elements[i].legacy_thermal_stretch = 1;
        }
        for (i = 0; i < global_count; ++i) {
            ccx_int free_index = workspace.free_index[i];

            if (free_index != CCX_INDEX_NONE) {
                workspace.u_free[free_index] = prev_u[i];
            }
        }
        status = nl_solve_increment(&workspace, 1.0, workspace.u_free,
                                    workspace.work_u, &iterations, error);
    }
    if (status == CCX_OK) {
        status = nl_commit_trial_history(&workspace, workspace.work_u, 1.0,
                                         &residual, error);
    }
    if (status == CCX_OK) {
        status = nl_prepare_result(&workspace, result, error);
    }
    if (status == CCX_OK) {
        status = nl_collect_element_results(&workspace, result, error);
    }
    if (status == CCX_OK) {
        result->is_nonlinear = 1;
        result->is_material_nonlinear = 0;
        result->is_contact_nonlinear = 0;
        result->increment_count = 1;
        result->iteration_count = iterations;
        result->final_load_factor = 1.0;
        result->max_free_residual = residual;
    } else {
        ccx_static_result_free(result);
    }
    nl_workspace_free(&workspace);
    free(entries);
    return status;
}

/*
 * 从静力结果提取 6 自由度整体总位移向量。
 * model：模型；result：静力结果；prev_u：输出长度 6*node_count 的位移向量。
 */
static void steady_result_to_displacement(const CcxModel *model,
                                          const CcxStaticResult *result,
                                          double *prev_u)
{
    size_t node_count = (size_t)model->node_count;
    size_t i;
    int d;

    for (i = 0; i < node_count; ++i) {
        for (d = 0; d < 3; ++d) {
            prev_u[i * 6 + (size_t)d] =
                (result->displacements != NULL)
                    ? result->displacements[i * 3 + (size_t)d]
                    : 0.0;
            prev_u[i * 6 + 3 + (size_t)d] =
                (result->rotations != NULL)
                    ? result->rotations[i * 3 + (size_t)d]
                    : 0.0;
        }
    }
}

/*
 * 求解两步混合序列的第一线性静力步并使用预载快照约束/载荷/温度。
 * model：模型；spec：分析请求；result：输出第一静力步结果；
 * temperature_state：输出第一静力步末各节点总温度；first_period：输出第一
 * 分析步时间周期；error：错误对象。
 * 返回值：成功返回 CCX_OK，校验或求解失败返回相应错误码。
 */
static int steady_solve_first_static(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     CcxStaticResult *result,
                                     double *temperature_state,
                                     double *first_period, CcxError *error)
{
    CcxModel first_model = *model;
    CcxAnalysisSpec first_spec = *spec;
    size_t node_count = (size_t)model->node_count;
    size_t i;
    int status;

    first_model.loads = spec->preload_loads;
    first_model.load_count = spec->preload_load_count;
    first_model.load_capacity =
        (spec->preload_load_count > 0) ? (size_t)spec->preload_load_count : 0;
    first_model.dloads = spec->preload_dloads;
    first_model.dload_count = spec->preload_dload_count;
    first_model.dload_capacity =
        (spec->preload_dload_count > 0)
            ? (size_t)spec->preload_dload_count
            : 0;
    first_model.constraints = spec->preload_constraints;
    first_model.constraint_count = spec->preload_constraint_count;
    first_model.constraint_capacity = spec->preload_constraint_capacity;
    first_model.equations = spec->preload_equations;
    first_model.equation_count = spec->preload_equation_count;
    first_model.equation_capacity =
        (spec->preload_equation_count > 0)
            ? (size_t)spec->preload_equation_count
            : 0;
    first_spec.has_static = 1;
    first_spec.has_coupled = 0;
    first_spec.coupled_steady_state = 0;
    first_spec.static_coupled_steady_two_step = 0;
    first_spec.step_count = 1;
    first_spec.output_step_number = 1;
    first_spec.has_preload = 0;
    first_spec.preload_from_static = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.nlgeom = 0;
    first_spec.perturbation = 0;
    first_spec.has_heat = 0;
    first_spec.has_dynamic = 0;
    first_spec.has_frequency = 0;
    first_spec.has_buckle = 0;
    first_spec.has_modal_dynamic = 0;
    first_spec.has_steady_state = 0;
    first_spec.has_visco = 0;
    first_spec.temperatures = spec->preload_temperatures;
    first_spec.temperature_count = spec->preload_temperature_count;
    first_spec.temperature_capacity = spec->preload_temperature_capacity;
    first_spec.static_initial_increment = spec->preload_static_initial_increment;
    first_spec.static_time_period = spec->preload_static_time_period;
    first_spec.static_min_increment = spec->preload_static_min_increment;
    first_spec.static_max_increment = spec->preload_static_max_increment;
    first_spec.static_direct = spec->preload_static_direct;
    first_spec.step_max_increments = spec->preload_step_max_increments;
    first_spec.step_time = (first_spec.static_time_period > 0.0)
                               ? first_spec.static_time_period
                               : 1.0;
    first_spec.node_print_u = 0;
    first_spec.node_print_rot = 0;
    first_spec.node_print_nt = 0;
    first_spec.node_print_rf = 0;
    first_spec.el_print_s = 0;
    first_spec.el_print_e = 0;
    first_spec.el_print_me = 0;
    first_spec.node_print_request_count = 0;
    first_spec.node_file_u = 0;
    first_spec.node_file_rot = 0;
    first_spec.node_file_nt = 0;
    first_spec.node_file_rf = 0;
    first_spec.el_file_s = 0;
    first_spec.el_file_e = 0;
    first_spec.el_file_me = 0;
    first_spec.el_file_the = 0;
    *first_period = first_spec.step_time;
    status = ccx_analyze_static(&first_model, &first_spec, result, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < node_count; ++i) {
        temperature_state[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->preload_temperature_count; ++i) {
        ccx_int node = spec->preload_temperatures[i].node_index;

        if (node >= 0 && (size_t)node < node_count) {
            temperature_state[node] = spec->preload_temperatures[i].value;
        }
    }
    return CCX_OK;
}

/*
 * 求解稳态耦合温度-位移分析（单分析步或静态+耦合稳态两步混合序列）。
 * model：模型；spec：分析请求；result：调用前已初始化的结果结构；error：
 * 错误对象。
 * 返回值：成功返回 CCX_OK 并填充结果；校验、求解或内存失败返回相应错误码。
 */
int ccx_analyze_coupled_steady(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxCoupledSteadyResult *result,
                              CcxError *error)
{
    size_t node_count;
    size_t global_count;
    int mixed;
    double period;
    double minimum;
    double maximum;
    double initial;
    double first_period = 0.0;
    double time = 0.0;
    double delta;
    ccx_int increment = 0;
    ccx_int max_increments;
    CcxCoupledThermalMap map;
    double *step_start_temperature = NULL;
    double *temperature = NULL;
    double *temperature_new = NULL;
    double *prev_u = NULL;
    int status;

    if (result == NULL || model == NULL || spec == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态耦合温度-位移输入为空");
        return error->code;
    }
    ccx_coupled_steady_result_init(result);
    memset(&map, 0, sizeof(map));
    status = ccx_analysis_validate_coupled(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!spec->coupled_steady_state) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "稳态耦合求解器需要 STEADY STATE 选项");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "稳态耦合温度-位移顺序求解暂不支持接触或绑定组合");
        return error->code;
    }
    node_count = (size_t)model->node_count;
    global_count = node_count * 6;
    mixed = spec->static_coupled_steady_two_step;
    period = spec->coupled_time_period;
    minimum = spec->coupled_min_increment;
    maximum = spec->coupled_max_increment;
    initial = spec->coupled_initial_increment;
    if (initial > maximum) {
        initial = maximum;
    }
    if (initial < minimum) {
        initial = minimum;
    }
    if (initial > period) {
        initial = period;
    }
    delta = initial;
    max_increments = spec->step_max_increments > 0
                         ? spec->step_max_increments
                         : 100000;
    step_start_temperature =
        (double *)calloc(node_count > 0 ? node_count : 1,
                         sizeof(*step_start_temperature));
    temperature = (double *)calloc(node_count > 0 ? node_count : 1,
                                   sizeof(*temperature));
    temperature_new = (double *)calloc(node_count > 0 ? node_count : 1,
                                       sizeof(*temperature_new));
    prev_u = (double *)calloc(global_count > 0 ? global_count : 1,
                              sizeof(*prev_u));
    if (step_start_temperature == NULL || temperature == NULL ||
        temperature_new == NULL || prev_u == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配稳态耦合求解工作数组失败");
        status = error->code;
        goto cleanup;
    }
    if (mixed) {
        size_t i;

        status = steady_solve_first_static(model, spec, &result->first_step,
                                           step_start_temperature,
                                           &first_period, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        result->has_first_step = 1;
        for (i = 0; i < node_count; ++i) {
            temperature[i] = step_start_temperature[i];
        }
        steady_result_to_displacement(model, &result->first_step, prev_u);
    } else {
        size_t i;

        for (i = 0; i < node_count; ++i) {
            step_start_temperature[i] =
                model->nodes[i].initial_temperature;
            temperature[i] = step_start_temperature[i];
        }
    }
    status = coupled_build_thermal_map(model, spec, &map, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    while (time < period - 1.0e-12 * period) {
        double remaining;
        double step;
        double target;
        double fraction;
        double max_residual = 0.0;
        CcxStaticResult increment_result;
        CcxStaticResult *grown = NULL;
        double *new_temperatures = NULL;
        double *new_times = NULL;
        size_t i;

        ccx_static_result_init(&increment_result);
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "稳态耦合温度-位移达到增量数量上限");
            status = error->code;
            goto cleanup;
        }
        remaining = period - time;
        step = delta;
        if (step >= remaining - 1.0e-12 * period) {
            step = remaining;
        }
        if (step < minimum * (1.0 - 1.0e-12)) {
            step = minimum;
        }
        target = time + step;
        if (target > period) {
            target = period;
        }
        fraction = target / period;
        for (i = 0; i < (size_t)spec->thermal_boundary_count; ++i) {
            const CcxThermalBoundary *boundary =
                &spec->thermal_boundaries[i];
            ccx_int node = boundary->node_index;
            double start = step_start_temperature[node];

            map.fixed_value[node] =
                start + (boundary->value - start) * fraction;
        }
        status = steady_solve_temperature(model, &map, temperature_new,
                                          error);
        if (status == CCX_OK) {
            if (spec->nlgeom) {
                status = steady_solve_mechanical_nl(
                    model, spec, temperature_new, prev_u, &increment_result,
                    error);
            } else {
                status = steady_solve_mechanical_linear(
                    model, spec, temperature_new, &increment_result, error);
            }
        }
        if (status != CCX_OK) {
            ccx_static_result_free(&increment_result);
            if (!spec->coupled_direct &&
                step > minimum * (1.0 + 1.0e-9)) {
                delta = step * 0.5;
                if (delta < minimum) {
                    delta = minimum;
                }
                ccx_error_init(error);
                status = CCX_OK;
                continue;
            }
            goto cleanup;
        }
        new_times = (double *)realloc(
            result->increment_times,
            (size_t)(result->increment_count + 1) * sizeof(*new_times));
        if (new_times == NULL) {
            ccx_static_result_free(&increment_result);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "扩展稳态耦合增量时间数组失败");
            status = error->code;
            goto cleanup;
        }
        result->increment_times = new_times;
        new_temperatures = (double *)realloc(
            result->increment_temperatures,
            (size_t)(result->increment_count + 1) * node_count *
                sizeof(*new_temperatures));
        if (new_temperatures == NULL) {
            ccx_static_result_free(&increment_result);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "扩展稳态耦合增量温度数组失败");
            status = error->code;
            goto cleanup;
        }
        result->increment_temperatures = new_temperatures;
        grown = (CcxStaticResult *)realloc(
            result->increment_results,
            (size_t)(result->increment_count + 1) * sizeof(*grown));
        if (grown == NULL) {
            ccx_static_result_free(&increment_result);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "扩展稳态耦合增量结果数组失败");
            status = error->code;
            goto cleanup;
        }
        result->increment_results = grown;
        result->increment_times[result->increment_count] = target;
        memcpy(result->increment_temperatures +
                   (size_t)result->increment_count * node_count,
               temperature_new, node_count * sizeof(*temperature_new));
        result->increment_results[result->increment_count] = increment_result;
        result->increment_count++;
        increment++;
        max_residual = increment_result.max_free_residual;
        result->max_free_residual = max_residual;
        for (i = 0; i < node_count; ++i) {
            temperature[i] = temperature_new[i];
        }
        steady_result_to_displacement(model,
                                      &result->increment_results[
                                          result->increment_count - 1],
                                      prev_u);
        time = target;
        if (!spec->coupled_direct) {
            delta = step * 1.5;
            if (delta > maximum) {
                delta = maximum;
            }
            if (delta < minimum) {
                delta = minimum;
            }
        }
    }
    result->node_count = model->node_count;
    result->element_count = model->element_count;
    status = CCX_OK;

cleanup:
    free(step_start_temperature);
    free(temperature);
    free(temperature_new);
    free(prev_u);
    coupled_free_thermal_map(&map);
    if (status != CCX_OK) {
        ccx_coupled_steady_result_free(result);
    }
    return status;
}
