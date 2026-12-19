/*
 * 几何非线性静力分析：四步/五步状态延续求解源文件。
 * 每一步独立快照载荷、分布载荷、约束、方程、输出请求与元素模型变更，
 * 继承上一步末总位移并按连续时间步求解；支持 *MODEL CHANGE 的 REMOVE、
 * ADD/ADD=STRAINFREE、ADD=WITH STRAIN 与 MECHSTRAINTORESIDUAL，以及
 * *BOUNDARY 的 FIXED/OP=NEW 语义，逐步保存逐增量结果快照。
 */

#include "nlgeom_internal.h"

/*
 * 多步几何非线性序列中单个分析步的输入视图。
 * 指针只读引用分析请求或模型拥有的快照数组，不拥有内存。
 */
typedef struct NlMultiStepView {
    double static_initial_increment;   /* 本步初始增量比例。 */
    double static_time_period;         /* 本步总时间。 */
    double static_min_increment;       /* 本步最小增量。 */
    double static_max_increment;       /* 本步最大增量。 */
    int static_direct;                 /* 本步是否固定增量。 */
    ccx_int step_max_increments;       /* 本步增量上限。 */
    const CcxLoad *loads;              /* 本步集中力快照。 */
    ccx_int load_count;                /* 集中力数量。 */
    const CcxDistributedLoad *dloads;  /* 本步分布载荷快照。 */
    ccx_int dload_count;               /* 分布载荷数量。 */
    const CcxTemperatureEntry *temperatures; /* 本步温度覆盖。 */
    ccx_int temperature_count;         /* 温度记录数量。 */
    const CcxMpcEquation *equations;   /* 本步方程快照。 */
    ccx_int equation_count;            /* 方程数量。 */
    const CcxConstraint *constraints;  /* 本步位移约束快照。 */
    ccx_int constraint_count;          /* 约束数量。 */
    const CcxElementChange *changes;   /* 本步元素模型变更。 */
    ccx_int change_count;              /* 元素模型变更数量。 */
    const CcxContactPairChange *contact_changes; /* 本步接触对模型变更。 */
    ccx_int contact_change_count;      /* 接触对模型变更数量。 */
} NlMultiStepView;

/*
 * 把指定分析步的输入字段填入只读视图：第 1 步取自预载快照，第 2 步取自
 * 第二分析步快照，第 3、4 步取自额外快照，最后一步取自当前模型与分析请求。
 * model：模型；spec：分析请求；step_count：总步数；index：0 基分析步号；
 * view：输出视图。
 * 返回值：无。
 */
static void multi_step_fill_view(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 int step_count, int index,
                                 NlMultiStepView *view)
{
    memset(view, 0, sizeof(*view));
    if (index == step_count - 1 && index >= 2) {
        view->static_initial_increment = spec->static_initial_increment;
        view->static_time_period = spec->static_time_period;
        view->static_min_increment = spec->static_min_increment;
        view->static_max_increment = spec->static_max_increment;
        view->static_direct = spec->static_direct;
        view->step_max_increments = spec->step_max_increments;
        view->loads = model->loads;
        view->load_count = model->load_count;
        view->dloads = model->dloads;
        view->dload_count = model->dload_count;
        view->temperatures = spec->temperatures;
        view->temperature_count = spec->temperature_count;
        view->equations = model->equations;
        view->equation_count = model->equation_count;
        view->constraints = model->constraints;
        view->constraint_count = model->constraint_count;
        view->changes = spec->element_changes;
        view->change_count = spec->element_change_count;
        view->contact_changes = spec->contact_pair_changes;
        view->contact_change_count = spec->contact_pair_change_count;
        return;
    }
    if (index == 0) {
        view->static_initial_increment =
            spec->preload_static_initial_increment;
        view->static_time_period = spec->preload_static_time_period;
        view->static_min_increment = spec->preload_static_min_increment;
        view->static_max_increment = spec->preload_static_max_increment;
        view->static_direct = spec->preload_static_direct;
        view->step_max_increments = spec->preload_step_max_increments;
        view->loads = spec->preload_loads;
        view->load_count = spec->preload_load_count;
        view->dloads = spec->preload_dloads;
        view->dload_count = spec->preload_dload_count;
        view->temperatures = spec->preload_temperatures;
        view->temperature_count = spec->preload_temperature_count;
        view->equations = spec->preload_equations;
        view->equation_count = spec->preload_equation_count;
        view->constraints = spec->preload_constraints;
        view->constraint_count = spec->preload_constraint_count;
        view->changes = spec->preload_element_changes;
        view->change_count = spec->preload_element_change_count;
        view->contact_changes = spec->preload_contact_pair_changes;
        view->contact_change_count =
            spec->preload_contact_pair_change_count;
        return;
    }
    if (index == 1) {
        view->static_initial_increment =
            spec->second_static_initial_increment;
        view->static_time_period = spec->second_static_time_period;
        view->static_min_increment = spec->second_static_min_increment;
        view->static_max_increment = spec->second_static_max_increment;
        view->static_direct = spec->second_static_direct;
        view->step_max_increments = spec->second_step_max_increments;
        view->loads = spec->second_loads;
        view->load_count = spec->second_load_count;
        view->dloads = spec->second_dloads;
        view->dload_count = spec->second_dload_count;
        view->temperatures = spec->second_temperatures;
        view->temperature_count = spec->second_temperature_count;
        view->equations = spec->second_equations;
        view->equation_count = spec->second_equation_count;
        view->constraints = spec->second_constraints;
        view->constraint_count = spec->second_constraint_count;
        view->changes = spec->second_element_changes;
        view->change_count = spec->second_element_change_count;
        view->contact_changes = spec->second_contact_pair_changes;
        view->contact_change_count =
            spec->second_contact_pair_change_count;
        return;
    }
    {
        const CcxNlgeomStepSnapshot *snapshot =
            &spec->nlgeom_extra_steps[index - 2];
        const CcxPreloadPrintSpec *print = &snapshot->print;

        view->static_initial_increment =
            snapshot->static_initial_increment;
        view->static_time_period = snapshot->static_time_period;
        view->static_min_increment = snapshot->static_min_increment;
        view->static_max_increment = snapshot->static_max_increment;
        view->static_direct = snapshot->static_direct;
        view->step_max_increments = snapshot->step_max_increments;
        view->loads = snapshot->loads;
        view->load_count = snapshot->load_count;
        view->dloads = snapshot->dloads;
        view->dload_count = snapshot->dload_count;
        view->temperatures = snapshot->temperatures;
        view->temperature_count = snapshot->temperature_count;
        view->equations = snapshot->equations;
        view->equation_count = snapshot->equation_count;
        view->constraints = snapshot->constraints;
        view->constraint_count = snapshot->constraint_count;
        view->changes = snapshot->element_changes;
        view->change_count = snapshot->element_change_count;
        view->contact_changes = snapshot->contact_pair_changes;
        view->contact_change_count = snapshot->contact_pair_change_count;
        (void)print;
    }
}

/*
 * 按前一分析步集中力建立当前步集中载荷起始值数组：同节点、自由度与
 * 载荷工况时取前一步数值，否则起始为零。
 * loads/count：当前步载荷；previous/previous_count：前一步载荷；
 * baseline：输出起始值数组，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int multi_step_build_load_baseline(const CcxLoad *loads,
                                          ccx_int load_count,
                                          const CcxLoad *previous,
                                          ccx_int previous_count,
                                          double **baseline,
                                          CcxError *error)
{
    ccx_int i;
    ccx_int j;

    *baseline = (double *)calloc(
        load_count > 0 ? (size_t)load_count : 1, sizeof(**baseline));
    if (*baseline == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步几何非线性载荷起点数组失败");
        return error->code;
    }
    for (i = 0; i < load_count; ++i) {
        for (j = 0; j < previous_count; ++j) {
            if (previous[j].node_index == loads[i].node_index &&
                previous[j].dof == loads[i].dof &&
                previous[j].load_case == loads[i].load_case) {
                (*baseline)[i] = previous[j].value;
                break;
            }
        }
    }
    return CCX_OK;
}

/*
 * 按前一分析步分布载荷建立当前步分布载荷起始值数组。
 * dloads/count：当前步载荷；previous/previous_count：前一步载荷；
 * baseline：输出起始值数组，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int multi_step_build_dload_baseline(
    const CcxDistributedLoad *dloads, ccx_int dload_count,
    const CcxDistributedLoad *previous, ccx_int previous_count,
    double **baseline, CcxError *error)
{
    ccx_int i;
    ccx_int j;

    *baseline = (double *)calloc(
        dload_count > 0 ? (size_t)dload_count : 1, sizeof(**baseline));
    if (*baseline == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步几何非线性分布载荷起点数组失败");
        return error->code;
    }
    for (i = 0; i < dload_count; ++i) {
        for (j = 0; j < previous_count; ++j) {
            if (previous[j].element_index == dloads[i].element_index &&
                previous[j].kind == dloads[i].kind &&
                previous[j].face == dloads[i].face &&
                previous[j].load_case == dloads[i].load_case) {
                (*baseline)[i] = previous[j].magnitude;
                break;
            }
        }
    }
    return CCX_OK;
}

/*
 * 由前一分析步约束快照建立当前步指定位移起始值数组，并把当前步
 * *BOUNDARY,FIXED 目标自由度的起始值设为上一分析步末位移，使固定位移
 * 在分析步内保持常量。
 * model：模型；previous：前一步约束；previous_count：前一步约束数量；
 * current：当前步约束；current_count：当前步约束数量；prev_u：上一分析
 * 步末位移；prescribed：输出长度 6*node_count 数组，由调用方释放；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int multi_step_build_prescribed(const CcxModel *model,
                                       const CcxConstraint *previous,
                                       ccx_int previous_count,
                                       const CcxConstraint *current,
                                       ccx_int current_count,
                                       const double *prev_u,
                                       double **prescribed,
                                       CcxError *error)
{
    size_t dof_count = (size_t)model->node_count * 6;
    ccx_int i;
    int a;

    *prescribed = (double *)calloc(dof_count > 0 ? dof_count : 1,
                                   sizeof(**prescribed));
    if (*prescribed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步几何非线性指定位移起点数组失败");
        return error->code;
    }
    for (i = 0; i < previous_count; ++i) {
        const CcxConstraint *constraint = &previous[i];

        if (constraint->node_index < 0 ||
            constraint->node_index >= model->node_count) {
            continue;
        }
        for (a = 0; a < 6; ++a) {
            if ((constraint->dof_mask & (1U << (unsigned int)a)) != 0) {
                if ((constraint->fixed_mask &
                     (1U << (unsigned int)a)) != 0) {
                    (*prescribed)[(size_t)constraint->node_index * 6 +
                                  (size_t)a] =
                        prev_u[(size_t)constraint->node_index * 6 +
                               (size_t)a];
                } else {
                    (*prescribed)[(size_t)constraint->node_index * 6 +
                                  (size_t)a] = constraint->prescribed[a];
                }
            }
        }
    }
    for (i = 0; i < current_count; ++i) {
        const CcxConstraint *constraint = &current[i];

        if (constraint->node_index < 0 ||
            constraint->node_index >= model->node_count) {
            continue;
        }
        for (a = 0; a < 6; ++a) {
            if ((constraint->fixed_mask &
                 (1U << (unsigned int)a)) != 0) {
                (*prescribed)[(size_t)constraint->node_index * 6 +
                              (size_t)a] =
                    prev_u[(size_t)constraint->node_index * 6 +
                           (size_t)a];
            }
        }
    }
    return CCX_OK;
}

/*
 * 按当前步活动状态复制单元数组并设置 removed 标志。
 * model：模型；state：长度 element_count 的活动状态；elements：输出
 * 单元数组，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int multi_step_copy_elements(const CcxModel *model,
                                    const unsigned char *state,
                                    CcxElement **elements,
                                    CcxError *error)
{
    ccx_int i;

    *elements = (CcxElement *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(**elements));
    if (*elements == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步几何非线性单元状态副本失败");
        return error->code;
    }
    if (model->element_count > 0) {
        memcpy(*elements, model->elements,
               (size_t)model->element_count * sizeof(**elements));
    }
    for (i = 0; i < model->element_count; ++i) {
        (*elements)[i].removed = state[i] ? 0 : 1;
    }
    return CCX_OK;
}

/*
 * 求解四步或五步几何非线性静力序列：每步继承上一步末总位移并按其
 * 独立快照的载荷、分布载荷、约束、方程、步参数与元素模型变更求解，
 * 结果依次写入 results[0..step_count-1]（调用前已初始化）。
 * model：解析后的模型；spec：解析后的分析请求；results：输出结果数组；
 * step_count：分析步数量（4 或 5）；error：错误对象。
 * 返回值：成功返回 CCX_OK，校验、求解或内存失败返回相应错误码。
 */
int ccx_analyze_geometric_static_multi_step(const CcxModel *model,
                                            const CcxAnalysisSpec *spec,
                                            CcxStaticResult *const *results,
                                            int step_count,
                                            CcxError *error)
{
    NlMultiStepView views[5];
    const CcxElementChange *change_arrays[5];
    ccx_int change_counts[5];
    unsigned char *element_states = NULL;
    ccx_int dist_index = CCX_INDEX_NONE;
    const CcxMpcDefinition *definition = NULL;
    int has_dist;
    size_t global_dof_count;
    size_t element_count;
    double *prev_u = NULL;
    double *load_baseline = NULL;
    double *dload_baseline = NULL;
    double *prescribed_start = NULL;
    CcxElement *elements = NULL;
    unsigned char *pair_disabled = NULL;
    unsigned char *pair_ramp = NULL;
    double *temperature_state = NULL;
    NlInitialStrainMap strain_map;
    int strain_map_ready = 0;
    int dist_active = 0;
    double dist_force = 0.0;
    CcxSurfaceInteraction *step_interactions = NULL;
    ccx_int step_interaction_count = 0;
    CcxContactStateStore contact_store;
    int step;
    int status;

    if (model == NULL || spec == NULL || results == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多步几何非线性静力求解参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (step_count < 4 || step_count > 5) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "多步几何非线性静力序列只支持四步或五步");
        return error->code;
    }
    ccx_contact_state_store_init(&contact_store);
    status = nl_validate_nlgeom_sequence_model(model, spec, step_count,
                                               error);
    if (status != CCX_OK) {
        return status;
    }
    for (step = 0; step < step_count; ++step) {
        multi_step_fill_view(model, spec, step_count, step, &views[step]);
        change_arrays[step] = views[step].changes;
        change_counts[step] = views[step].change_count;
    }
    status = ccx_analysis_element_change_states_multi(
        model, change_arrays, change_counts, step_count, &element_states,
        error);
    if (status != CCX_OK) {
        return status;
    }
    element_count = (size_t)model->element_count;
    for (step = 0; step < step_count; ++step) {
        size_t active_count = 0;
        size_t e;

        for (e = 0; e < element_count; ++e) {
            if (element_states[(size_t)step * element_count + e]) {
                ++active_count;
            }
        }
        if (active_count == 0) {
            free(element_states);
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "多步几何非线性静力第 %d 分析步无活动单元",
                          step + 1);
            return error->code;
        }
    }
    status = nl_initial_strain_map_init(model, &strain_map, error);
    if (status != CCX_OK) {
        free(element_states);
        return status;
    }
    strain_map_ready = 1;
    pair_disabled = (unsigned char *)calloc(
        model->contact_pair_count > 0
            ? (size_t)model->contact_pair_count
            : 1,
        sizeof(*pair_disabled));
    pair_ramp = (unsigned char *)calloc(
        model->contact_pair_count > 0
            ? (size_t)model->contact_pair_count
            : 1,
        sizeof(*pair_ramp));
    if (pair_disabled == NULL || pair_ramp == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步接触对禁用或激活状态数组失败");
        free(pair_disabled);
        free(pair_ramp);
        nl_initial_strain_map_free(&strain_map);
        free(element_states);
        return error->code;
    }
    status = nl_temperature_state_init(model, &temperature_state, error);
    if (status != CCX_OK) {
        free(pair_disabled);
        free(pair_ramp);
        nl_initial_strain_map_free(&strain_map);
        free(element_states);
        return status;
    }
    {
        ccx_int i;

        for (i = 0; i < model->mpc_definition_count; ++i) {
            if (model->mpc_definitions[i].kind == CCX_MPC_CONSTRAINT_DIST) {
                dist_index = i;
                break;
            }
        }
    }
    has_dist = (dist_index != CCX_INDEX_NONE) ? 1 : 0;
    if (has_dist) {
        definition = &model->mpc_definitions[dist_index];
    }
    global_dof_count = (size_t)model->node_count * 6;
    prev_u = (double *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                              sizeof(*prev_u));
    if (prev_u == NULL) {
        nl_initial_strain_map_free(&strain_map);
        free(pair_disabled);
        free(pair_ramp);
        free(temperature_state);
        free(element_states);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步几何非线性初始位移数组失败");
        return error->code;
    }
    status = CCX_OK;
    {
        double amplitude_offset = 0.0;

    for (step = 0; step < step_count; ++step) {
        CcxModel step_model = *model;
        CcxAnalysisSpec step_spec = *spec;
        const NlMultiStepView *view = &views[step];
        unsigned char *state =
            element_states + (size_t)step * element_count;

        status = multi_step_copy_elements(model, state, &elements, error);
        if (status != CCX_OK) {
            break;
        }
        step_model.elements = elements;
        step_model.element_capacity = element_count;
        step_model.loads = (CcxLoad *)view->loads;
        step_model.load_count = view->load_count;
        step_model.load_capacity =
            (view->load_count > 0) ? (size_t)view->load_count : 0;
        step_model.dloads = (CcxDistributedLoad *)view->dloads;
        step_model.dload_count = view->dload_count;
        step_model.dload_capacity =
            (view->dload_count > 0) ? (size_t)view->dload_count : 0;
        step_model.constraints = (CcxConstraint *)view->constraints;
        step_model.constraint_count = view->constraint_count;
        step_model.constraint_capacity =
            (view->constraint_count > 0)
                ? (size_t)view->constraint_count
                : 0;
        step_model.equations = (CcxMpcEquation *)view->equations;
        step_model.equation_count = view->equation_count;
        step_model.equation_capacity =
            (view->equation_count > 0) ? (size_t)view->equation_count : 0;

        step_spec.has_preload = 0;
        step_spec.static_two_step = 0;
        step_spec.static_two_step_nlgeom = 0;
        step_spec.static_three_step_nlgeom = 0;
        step_spec.static_four_step_nlgeom = 0;
        step_spec.static_five_step_nlgeom = 0;
        step_spec.preload_from_static = 0;
        step_spec.step_count = step + 1;
        step_spec.output_step_number = step + 1;
        step_spec.nlgeom = 1;
        step_spec.static_initial_increment =
            view->static_initial_increment;
        step_spec.static_time_period = view->static_time_period;
        step_spec.static_min_increment = view->static_min_increment;
        step_spec.static_max_increment = view->static_max_increment;
        step_spec.static_direct = view->static_direct;
        step_spec.step_max_increments = view->step_max_increments;
        step_spec.step_time = view->static_time_period;
        step_spec.amplitude_time_offset = amplitude_offset;
        step_spec.temperatures = (CcxTemperatureEntry *)view->temperatures;
        step_spec.temperature_count = view->temperature_count;
        step_spec.temperature_capacity =
            (view->temperature_count > 0)
                ? (size_t)view->temperature_count
                : 0;
        step_spec.contact_pair_change_count = 0;
        status = nl_apply_contact_pair_changes(
            model, pair_disabled, view->contact_changes,
            view->contact_change_count, error);
        if (status == CCX_OK) {
            status = nl_build_contact_pair_ramp(
                model, pair_ramp, view->contact_changes,
                view->contact_change_count, error);
        }
        if (status != CCX_OK) {
            free(elements);
            elements = NULL;
            break;
        }

        load_baseline = NULL;
        dload_baseline = NULL;
        prescribed_start = NULL;
        if (step > 0) {
            status = multi_step_build_load_baseline(
                view->loads, view->load_count, views[step - 1].loads,
                views[step - 1].load_count, &load_baseline, error);
            if (status != CCX_OK) {
                free(elements);
                elements = NULL;
                break;
            }
            status = multi_step_build_dload_baseline(
                view->dloads, view->dload_count, views[step - 1].dloads,
                views[step - 1].dload_count, &dload_baseline, error);
            if (status != CCX_OK) {
                free(elements);
                elements = NULL;
                free(load_baseline);
                load_baseline = NULL;
                break;
            }
            status = multi_step_build_prescribed(
                model, views[step - 1].constraints,
                views[step - 1].constraint_count, view->constraints,
                view->constraint_count, prev_u, &prescribed_start, error);
            if (status != CCX_OK) {
                free(elements);
                elements = NULL;
                free(load_baseline);
                load_baseline = NULL;
                free(dload_baseline);
                dload_baseline = NULL;
                break;
            }
        }
        status = ccx_analysis_build_step_interactions(
            model, spec, step + 1, &step_interactions,
            &step_interaction_count, error);
        if (status != CCX_OK) {
            free(elements);
            elements = NULL;
            break;
        }
        step_model.interactions = step_interactions;
        step_model.interaction_count = model->interaction_count;
        step_model.interaction_capacity =
            (step_interaction_count > 0)
                ? (size_t)step_interaction_count
                : 0;
        status = nl_run_analysis_step(
            &step_model, &step_spec, has_dist, definition, results[step],
            prev_u, &dist_active, &dist_force, load_baseline,
            prescribed_start, dload_baseline, view->changes,
            view->change_count, &strain_map, &contact_store,
            pair_disabled, pair_ramp, temperature_state, error);
        ccx_analysis_free_step_interactions(step_interactions,
                                            step_interaction_count);
        step_interactions = NULL;
        step_interaction_count = 0;
        free(elements);
        elements = NULL;
        free(load_baseline);
        load_baseline = NULL;
        free(dload_baseline);
        dload_baseline = NULL;
        free(prescribed_start);
        prescribed_start = NULL;
        if (status != CCX_OK) {
            break;
        }
        nl_temperature_state_advance(
            temperature_state, view->temperatures,
            view->temperature_count);
        amplitude_offset += view->static_time_period;
      }
    }
    free(elements);
    free(load_baseline);
    free(dload_baseline);
    free(prescribed_start);
    free(prev_u);
    free(pair_disabled);
    free(pair_ramp);
    free(temperature_state);
    free(element_states);
    ccx_analysis_free_step_interactions(step_interactions,
                                        step_interaction_count);
    ccx_contact_state_store_free(&contact_store);
    if (strain_map_ready) {
        nl_initial_strain_map_free(&strain_map);
    }
    return status;
}
