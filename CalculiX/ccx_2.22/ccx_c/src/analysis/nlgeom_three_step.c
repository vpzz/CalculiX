/*
 * 几何非线性静力分析：三步状态延续求解源文件。
 * 三个连续 NLGEOM 静力分析步依次继承前一步末总位移与载荷/边界/输出
 * 快照；支持元素移除与应力-free 重新激活，逐步保存独立结果快照。
 */

#include "nlgeom_internal.h"

/*
 * 按前一分析步载荷建立当前分析步集中载荷的起始值数组：同节点、自由度
 * 和载荷工况的载荷取前一步数值，否则起始为零。
 * loads：当前步集中载荷数组；load_count：当前步载荷数量；previous：
 * 前一步集中载荷数组；previous_count：前一步载荷数量；baseline：输出
 * 起始值数组，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int three_step_build_load_baseline(const CcxLoad *loads,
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
                      "分配三步几何非线性载荷起点数组失败");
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
 * 按前一分析步位移约束快照建立当前分析步固定自由度的指定位移起始值。
 * model：模型；constraints：前一步约束快照；constraint_count：快照数量；
 * prescribed：输出长度 6*node_count 的起始值数组，由调用方释放；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int three_step_build_prescribed(const CcxModel *model,
                                       const CcxConstraint *constraints,
                                       ccx_int constraint_count,
                                       double **prescribed,
                                       CcxError *error)
{
    size_t dof_count = (size_t)model->node_count * 6;
    ccx_int i;

    *prescribed = (double *)calloc(dof_count > 0 ? dof_count : 1,
                                   sizeof(**prescribed));
    if (*prescribed == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配三步几何非线性指定位移起点数组失败");
        return error->code;
    }
    for (i = 0; i < constraint_count; ++i) {
        const CcxConstraint *constraint = &constraints[i];
        int a;

        if (constraint->node_index < 0 ||
            constraint->node_index >= model->node_count) {
            continue;
        }
        for (a = 0; a < 6; ++a) {
            if ((constraint->dof_mask & (1U << (unsigned int)a)) != 0) {
                (*prescribed)[(size_t)constraint->node_index * 6 +
                              (size_t)a] = constraint->prescribed[a];
            }
        }
    }
    return CCX_OK;
}

/*
 * 按前一分析步分布载荷建立当前分析步分布载荷起始值数组：同单元、面、
 * 载荷类型与载荷工况匹配时取前一步幅值，否则起始为零。
 * dloads：当前步分布载荷；dload_count：数量；previous：前一步分布载荷；
 * previous_count：前一步数量；baseline：输出起始值数组，由调用方释放；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int three_step_build_dload_baseline(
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
                      "分配三步几何非线性分布载荷起点数组失败");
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
 * 创建某分析步的单元数组副本并按活动状态设置移除标记。
 * model：原始模型；element_states：该步活动状态数组；elements：输出
 * 单元数组地址，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int three_step_copy_elements(const CcxModel *model,
                                    const unsigned char *element_states,
                                    CcxElement **elements,
                                    CcxError *error)
{
    ccx_int i;

    *elements = (CcxElement *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(**elements));
    if (*elements == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配三步几何非线性单元状态副本失败");
        return error->code;
    }
    if (model->element_count > 0) {
        memcpy(*elements, model->elements,
               (size_t)model->element_count * sizeof(**elements));
    }
    for (i = 0; i < model->element_count; ++i) {
        (*elements)[i].removed = element_states[i] ? 0 : 1;
    }
    return CCX_OK;
}

/*
 * 求解三步几何非线性静力序列：三步依次继承前一分析步末总位移，并按
 * 各自快照的载荷、边界、方程与输出请求求解；每步使用对应元素模型变更
 * 状态与跨步应力-free 初始应变映射，结果分别写入 first、second、third。
 * model：解析后的模型；spec：解析后的三步分析请求；first、second、third：
 * 三步结果，调用前已初始化；error：错误对象。
 * 返回值：成功返回 CCX_OK，校验、求解或内存失败返回相应错误码。
 */
int ccx_analyze_geometric_static_three_step(const CcxModel *model,
                                            const CcxAnalysisSpec *spec,
                                            CcxStaticResult *first,
                                            CcxStaticResult *second,
                                            CcxStaticResult *third,
                                            CcxError *error)
{
    CcxModel first_model;
    CcxModel second_model;
    CcxModel third_model;
    CcxAnalysisSpec first_spec;
    CcxAnalysisSpec second_spec;
    CcxAnalysisSpec third_spec;
    ccx_int dist_index;
    const CcxMpcDefinition *definition = NULL;
    int has_dist;
    size_t global_dof_count;
    double *prev_u = NULL;
    double *load_baseline = NULL;
    double *dload_baseline = NULL;
    double *prescribed_start = NULL;
    unsigned char *element_states = NULL;
    unsigned char *pair_disabled = NULL;
    unsigned char *pair_ramp = NULL;
    double *temperature_state = NULL;
    CcxElement *elements = NULL;
    CcxSurfaceInteraction *first_interactions = NULL;
    CcxSurfaceInteraction *second_interactions = NULL;
    CcxSurfaceInteraction *third_interactions = NULL;
    ccx_int first_interaction_count = 0;
    ccx_int second_interaction_count = 0;
    ccx_int third_interaction_count = 0;
    CcxContactStateStore contact_store;
    NlInitialStrainMap strain_map;
    int dist_active = 0;
    double dist_force = 0.0;
    size_t element_count;
    int status;

    ccx_contact_state_store_init(&contact_store);

    if (model == NULL || spec == NULL || first == NULL || second == NULL ||
        third == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "三步几何非线性静力求解参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    status = nl_validate_nlgeom_sequence_model(model, spec, 3, error);
    if (status != CCX_OK) {
        return status;
    }
    element_count = (size_t)model->element_count;
    status = ccx_analysis_element_change_states_three(
        model, spec->preload_element_changes,
        spec->preload_element_change_count, spec->second_element_changes,
        spec->second_element_change_count, spec->element_changes,
        spec->element_change_count, &element_states, error);
    if (status != CCX_OK) {
        return status;
    }
    status = nl_initial_strain_map_init(model, &strain_map, error);
    if (status != CCX_OK) {
        free(element_states);
        return status;
    }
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
                      "分配三步接触对禁用或激活状态数组失败");
        free(pair_disabled);
        free(pair_ramp);
        free(element_states);
        nl_initial_strain_map_free(&strain_map);
        return error->code;
    }
    status = nl_temperature_state_init(model, &temperature_state, error);
    if (status != CCX_OK) {
        free(pair_disabled);
        free(pair_ramp);
        free(element_states);
        nl_initial_strain_map_free(&strain_map);
        return status;
    }
    dist_index = CCX_INDEX_NONE;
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
        free(element_states);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配三步几何非线性初始位移数组失败");
        return error->code;
    }

    /* 第一分析步：预载快照模型从零位移开始求解。 */
    first_model = *model;
    status = three_step_copy_elements(model, element_states, &elements,
                                      error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    first_model.elements = elements;
    first_model.element_capacity = element_count;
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
    first_spec = *spec;
    first_spec.has_preload = 0;
    first_spec.static_two_step = 0;
    first_spec.static_two_step_nlgeom = 0;
    first_spec.static_three_step_nlgeom = 0;
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_spec.output_step_number = 1;
    first_spec.nlgeom = 1;
    first_spec.static_initial_increment =
        spec->preload_static_initial_increment;
    first_spec.static_time_period = spec->preload_static_time_period;
    first_spec.static_min_increment = spec->preload_static_min_increment;
    first_spec.static_max_increment = spec->preload_static_max_increment;
    first_spec.static_direct = spec->preload_static_direct;
    first_spec.step_max_increments = spec->preload_step_max_increments;
    first_spec.step_time = spec->preload_static_time_period;
    first_spec.amplitude_time_offset = 0.0;
    first_spec.temperatures = spec->preload_temperatures;
    first_spec.temperature_count = spec->preload_temperature_count;
    first_spec.temperature_capacity = spec->preload_temperature_capacity;
    first_spec.contact_pair_change_count = 0;
    status = nl_apply_contact_pair_changes(
        model, pair_disabled, spec->preload_contact_pair_changes,
        spec->preload_contact_pair_change_count, error);
    if (status == CCX_OK) {
        status = nl_build_contact_pair_ramp(
            model, pair_ramp, spec->preload_contact_pair_changes,
            spec->preload_contact_pair_change_count, error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = ccx_analysis_build_step_interactions(
        model, spec, 1, &first_interactions, &first_interaction_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    first_model.interactions = first_interactions;
    first_model.interaction_count = model->interaction_count;
    first_model.interaction_capacity =
        (first_interaction_count > 0) ? (size_t)first_interaction_count : 0;
    status = nl_run_analysis_step(
        &first_model, &first_spec, has_dist, definition, first, prev_u,
        &dist_active, &dist_force, NULL, NULL, NULL,
        spec->preload_element_changes, spec->preload_element_change_count,
        &strain_map, &contact_store, pair_disabled, pair_ramp, temperature_state,
        error);
    ccx_analysis_free_step_interactions(first_interactions,
                                        first_interaction_count);
    first_interactions = NULL;
    free(elements);
    elements = NULL;
    if (status != CCX_OK) {
        goto cleanup;
    }
    nl_temperature_state_advance(
        temperature_state, spec->preload_temperatures,
        spec->preload_temperature_count);

    /* 第二分析步：使用第二分析步快照并从第一分析步末位移继续。 */
    second_model = *model;
    status = three_step_copy_elements(
        model, element_states + element_count, &elements, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    second_model.elements = elements;
    second_model.element_capacity = element_count;
    second_model.loads = spec->second_loads;
    second_model.load_count = spec->second_load_count;
    second_model.load_capacity =
        (spec->second_load_count > 0) ? spec->second_load_capacity : 0;
    second_model.dloads = spec->second_dloads;
    second_model.dload_count = spec->second_dload_count;
    second_model.dload_capacity =
        (spec->second_dload_count > 0) ? spec->second_dload_capacity : 0;
    second_model.constraints = spec->second_constraints;
    second_model.constraint_count = spec->second_constraint_count;
    second_model.constraint_capacity = spec->second_constraint_capacity;
    second_model.equations = spec->second_equations;
    second_model.equation_count = spec->second_equation_count;
    second_model.equation_capacity =
        (spec->second_equation_count > 0)
            ? (size_t)spec->second_equation_count
            : 0;
    second_spec = *spec;
    second_spec.has_preload = 0;
    second_spec.static_two_step = 0;
    second_spec.static_two_step_nlgeom = 0;
    second_spec.static_three_step_nlgeom = 0;
    second_spec.preload_from_static = 0;
    second_spec.step_count = 2;
    second_spec.output_step_number = 2;
    second_spec.nlgeom = 1;
    second_spec.static_initial_increment =
        spec->second_static_initial_increment;
    second_spec.static_time_period = spec->second_static_time_period;
    second_spec.static_min_increment = spec->second_static_min_increment;
    second_spec.static_max_increment = spec->second_static_max_increment;
    second_spec.static_direct = spec->second_static_direct;
    second_spec.step_max_increments = spec->second_step_max_increments;
    second_spec.step_time = spec->second_static_time_period;
    second_spec.amplitude_time_offset = spec->preload_static_time_period;
    second_spec.temperatures = spec->second_temperatures;
    second_spec.temperature_count = spec->second_temperature_count;
    second_spec.temperature_capacity = spec->second_temperature_capacity;
    second_spec.contact_pair_change_count = 0;
    status = nl_apply_contact_pair_changes(
        model, pair_disabled, spec->second_contact_pair_changes,
        spec->second_contact_pair_change_count, error);
    if (status == CCX_OK) {
        status = nl_build_contact_pair_ramp(
            model, pair_ramp, spec->second_contact_pair_changes,
            spec->second_contact_pair_change_count, error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = ccx_analysis_build_step_interactions(
        model, spec, 2, &second_interactions, &second_interaction_count,
        error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    second_model.interactions = second_interactions;
    second_model.interaction_count = model->interaction_count;
    second_model.interaction_capacity =
        (second_interaction_count > 0)
            ? (size_t)second_interaction_count
            : 0;
    status = three_step_build_load_baseline(
        second_model.loads, second_model.load_count, spec->preload_loads,
        spec->preload_load_count, &load_baseline, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = three_step_build_prescribed(
        model, spec->preload_constraints, spec->preload_constraint_count,
        &prescribed_start, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = three_step_build_dload_baseline(
        second_model.dloads, second_model.dload_count,
        spec->preload_dloads, spec->preload_dload_count,
        &dload_baseline, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = nl_run_analysis_step(
        &second_model, &second_spec, has_dist, definition, second, prev_u,
        &dist_active, &dist_force, load_baseline, prescribed_start,
        dload_baseline,
        spec->second_element_changes, spec->second_element_change_count,
        &strain_map, &contact_store, pair_disabled, pair_ramp, temperature_state,
        error);
    ccx_analysis_free_step_interactions(second_interactions,
                                        second_interaction_count);
    second_interactions = NULL;
    free(elements);
    elements = NULL;
    free(load_baseline);
    load_baseline = NULL;
    free(dload_baseline);
    dload_baseline = NULL;
    free(prescribed_start);
    prescribed_start = NULL;
    if (status != CCX_OK) {
        goto cleanup;
    }
    nl_temperature_state_advance(
        temperature_state, spec->second_temperatures,
        spec->second_temperature_count);

    /* 第三分析步：使用当前模型载荷/边界与元素模型变更从第二分析步末继续。 */
    third_model = *model;
    status = three_step_copy_elements(
        model, element_states + element_count * 2, &elements, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    third_model.elements = elements;
    third_model.element_capacity = element_count;
    third_spec = *spec;
    third_spec.has_preload = 0;
    third_spec.static_two_step = 0;
    third_spec.static_two_step_nlgeom = 0;
    third_spec.static_three_step_nlgeom = 0;
    third_spec.preload_from_static = 0;
    third_spec.step_count = 3;
    third_spec.output_step_number = 3;
    third_spec.nlgeom = 1;
    third_spec.step_time = spec->static_time_period;
    third_spec.amplitude_time_offset =
        spec->preload_static_time_period + spec->second_static_time_period;
    third_spec.contact_pair_change_count = 0;
    status = nl_apply_contact_pair_changes(
        model, pair_disabled, spec->contact_pair_changes,
        spec->contact_pair_change_count, error);
    if (status == CCX_OK) {
        status = nl_build_contact_pair_ramp(
            model, pair_ramp, spec->contact_pair_changes,
            spec->contact_pair_change_count, error);
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = ccx_analysis_build_step_interactions(
        model, spec, 3, &third_interactions, &third_interaction_count,
        error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    third_model.interactions = third_interactions;
    third_model.interaction_count = model->interaction_count;
    third_model.interaction_capacity =
        (third_interaction_count > 0) ? (size_t)third_interaction_count : 0;
    status = three_step_build_load_baseline(
        third_model.loads, third_model.load_count, spec->second_loads,
        spec->second_load_count, &load_baseline, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = three_step_build_prescribed(
        model, spec->second_constraints, spec->second_constraint_count,
        &prescribed_start, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = three_step_build_dload_baseline(
        third_model.dloads, third_model.dload_count,
        spec->second_dloads, spec->second_dload_count,
        &dload_baseline, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = nl_run_analysis_step(
        &third_model, &third_spec, has_dist, definition, third, prev_u,
        &dist_active, &dist_force, load_baseline, prescribed_start,
        dload_baseline,
        spec->element_changes, spec->element_change_count, &strain_map,
        &contact_store, pair_disabled, pair_ramp, temperature_state, error);
    ccx_analysis_free_step_interactions(third_interactions,
                                        third_interaction_count);
    third_interactions = NULL;

cleanup:
    ccx_analysis_free_step_interactions(first_interactions,
                                        first_interaction_count);
    ccx_analysis_free_step_interactions(second_interactions,
                                        second_interaction_count);
    ccx_analysis_free_step_interactions(third_interactions,
                                        third_interaction_count);
    ccx_contact_state_store_free(&contact_store);
    free(pair_disabled);
    free(pair_ramp);
    free(temperature_state);
    free(elements);
    free(load_baseline);
    free(dload_baseline);
    free(prescribed_start);
    free(prev_u);
    free(element_states);
    nl_initial_strain_map_free(&strain_map);
    return status;
}
