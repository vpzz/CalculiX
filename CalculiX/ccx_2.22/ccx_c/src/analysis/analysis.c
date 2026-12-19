/*
 * 线性静力、模态与屈曲分析：analysis 源文件。
 */

#include "analysis_internal.h"

/*
 * 初始化分析请求结构，设置默认步时间和输出标记。
 * spec：待初始化的分析请求。
 */
void ccx_analysis_spec_init(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    memset(spec, 0, sizeof(*spec));
    spec->step_time = 1.0;
    spec->steady_state_harmonic = 1;
    spec->steady_state_time_points = 20;
    spec->steady_state_tmin = 0.0;
    spec->steady_state_tmax = 1.0;
    spec->static_initial_increment = 1.0;
    spec->static_time_period = 1.0;
    spec->static_min_increment = 1.0e-6;
    spec->static_max_increment = 1.0;
    spec->coupled_alpha = -0.05;
    spec->coupled_initial_increment = 1.0;
    spec->coupled_time_period = 1.0;
    spec->coupled_min_increment = 1.0e-6;
    spec->coupled_max_increment = 1.0e30;
    spec->coupled_deltmx = 1.0e30;
    spec->dynamic_alpha = -0.05;
    spec->dynamic_initial_increment = 1.0;
    spec->dynamic_time_period = 1.0;
    spec->dynamic_min_increment = 1.0e-10;
    spec->dynamic_max_increment = 1.0;
    spec->modal_dynamic_deltmx = 1.0e30;
    spec->el_print_frequency = 1.0;
    spec->node_print_frequency = 1.0;
    spec->node_file_frequency = 1;
    spec->el_file_frequency = 1;
    spec->contact_file_frequency = 1.0;
    spec->contact_print_frequency = 1.0;
    {
        static const double field_defaults[8] = {
            0.005, 0.01, 0.0, 0.0, 0.02, 1.0e-5, 1.0e-3, 1.0e-8
        };
        int field_index;

        for (field_index = 0; field_index < 8; ++field_index) {
            spec->controls_field[field_index] =
                field_defaults[field_index];
        }
    }
}

/*
 * 释放分析请求拥有的温度记录数组并清零。
 * spec：待释放的分析请求，允许为 NULL。
 */
void ccx_analysis_spec_free(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    if (spec->has_previous_modal_dynamic) {
        free(spec->previous_modal_dynamic.modal_damping_ranges);
        free(spec->previous_modal_dynamic.loads);
        free(spec->previous_modal_dynamic.dloads);
        free(spec->previous_modal_dynamic.node_print_requests);
    }
    free(spec->preload_print.node_print_requests);
    free(spec->second_print.node_print_requests);
    free(spec->contact_type_changes);
    free(spec->temperatures);
    free(spec->preload_loads);
    free(spec->preload_dloads);
    free(spec->preload_temperatures);
    free(spec->second_loads);
    free(spec->second_dloads);
    free(spec->second_temperatures);
    ccx_model_free_equation_snapshot(spec->preload_equations,
                                     spec->preload_equation_count);
    ccx_model_free_constraint_snapshot(spec->preload_constraints);
    ccx_model_free_equation_snapshot(spec->second_equations,
                                     spec->second_equation_count);
    ccx_model_free_constraint_snapshot(spec->second_constraints);
    ccx_model_free_constraint_snapshot(
        spec->initial_frequency_constraints);
    free(spec->initial_displacements);
    free(spec->initial_velocities);
    free(spec->modal_damping_ranges);
    free(spec->steady_node_prints);
    free(spec->node_print_requests);
    free(spec->steady_boundary_overrides);
    free(spec->steady_base_motions);
    free(spec->section_prints);
    free(spec->initial_strain_increases);
    free(spec->solid_section_changes);
    free(spec->contact_pair_changes);
    {
        ccx_int change_index;

        for (change_index = 0;
             change_index < spec->contact_behavior_change_count;
             ++change_index) {
            free(spec->contact_behavior_changes[change_index]
                     .tabular_points);
        }
    }
    free(spec->contact_behavior_changes);
    free(spec->element_changes);
    free(spec->preload_element_changes);
    free(spec->second_element_changes);
    free(spec->preload_contact_pair_changes);
    free(spec->second_contact_pair_changes);
    {
        int extra;

        for (extra = 0; extra < 2; ++extra) {
            CcxNlgeomStepSnapshot *snapshot =
                &spec->nlgeom_extra_steps[extra];

            free(snapshot->print.node_print_requests);
            free(snapshot->loads);
            free(snapshot->dloads);
            free(snapshot->temperatures);
            ccx_model_free_equation_snapshot(snapshot->equations,
                                             snapshot->equation_count);
            ccx_model_free_constraint_snapshot(snapshot->constraints);
            free(snapshot->element_changes);
            free(snapshot->contact_pair_changes);
            memset(snapshot, 0, sizeof(*snapshot));
        }
    }
    ccx_analysis_spec_clear_thermal(spec);
    {
        ccx_int i;

        for (i = 0; i < spec->time_point_set_count; ++i) {
            free(spec->time_point_sets[i].values);
        }
    }
    free(spec->time_point_sets);
    ccx_analysis_spec_init(spec);
}

/*
 * 清空当前分析步的接触对模型变更记录并保留已分配数组容量。
 * spec：分析请求，允许为 NULL；函数仅把记录数量置零。
 */
void ccx_analysis_spec_clear_contact_changes(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    spec->contact_pair_change_count = 0;
}

/*
 * 清空当前分析步的 *CHANGE CONTACT TYPE 记录并保留已分配数组容量。
 * spec：分析请求，允许为 NULL；函数仅把记录数量置零。
 */
void ccx_analysis_spec_clear_contact_type_changes(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    spec->contact_type_change_count = 0;
}

/*
 * 追加一条 *CHANGE CONTACT TYPE 切换记录。
 * spec：分析请求；step_number：生效分析步号；target_type：目标接触类型
 * （1=NODE TO SURFACE，3=MASSLESS）；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_append_contact_type_change(
    CcxAnalysisSpec *spec, int step_number, int target_type,
    CcxError *error)
{
    CcxContactTypeChange *records;
    size_t new_capacity;

    if (spec == NULL || error == NULL || step_number < 1 ||
        (target_type != 1 && target_type != 3)) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "接触类型切换记录参数无效");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if ((size_t)spec->contact_type_change_count ==
        spec->contact_type_change_capacity) {
        new_capacity = (spec->contact_type_change_capacity == 0)
                           ? 4
                           : spec->contact_type_change_capacity * 2;
        records = (CcxContactTypeChange *)realloc(
            spec->contact_type_changes,
            new_capacity * sizeof(*records));
        if (records == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触类型切换记录失败");
            return error->code;
        }
        spec->contact_type_changes = records;
        spec->contact_type_change_capacity = new_capacity;
    }
    spec->contact_type_changes[spec->contact_type_change_count].step_number =
        step_number;
    spec->contact_type_changes[spec->contact_type_change_count].target_type =
        target_type;
    ++spec->contact_type_change_count;
    return CCX_OK;
}

/*
 * 向当前分析步的接触对模型变更记录追加一条动作。
 * spec：分析请求；pair_index：模型接触对数组索引；disabled：1 表示
 * REMOVE 禁用，0 表示 ADD 启用；error：错误对象。
 * 返回值：成功返回 CCX_OK，接触对索引无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_append_contact_change(CcxAnalysisSpec *spec,
                                            ccx_int pair_index, int disabled,
                                            CcxError *error)
{
    CcxContactPairChange *new_changes;
    size_t new_capacity;

    if (spec == NULL || pair_index < 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触对模型变更记录无效");
        return error->code;
    }
    if ((size_t)spec->contact_pair_change_count ==
        spec->contact_pair_change_capacity) {
        new_capacity = (spec->contact_pair_change_capacity == 0)
                           ? 8
                           : spec->contact_pair_change_capacity * 2;
        if (new_capacity < spec->contact_pair_change_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_changes)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "接触对模型变更记录过多");
            return error->code;
        }
        new_changes = (CcxContactPairChange *)realloc(
            spec->contact_pair_changes,
            new_capacity * sizeof(*spec->contact_pair_changes));
        if (new_changes == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触对模型变更记录失败");
            return error->code;
        }
        spec->contact_pair_changes = new_changes;
        spec->contact_pair_change_capacity = new_capacity;
    }
    spec->contact_pair_changes[spec->contact_pair_change_count].pair_index =
        pair_index;
    spec->contact_pair_changes[spec->contact_pair_change_count].disabled =
        disabled ? 1 : 0;
    ++spec->contact_pair_change_count;
    return CCX_OK;
}

/*
 * 清空接触行为/摩擦步变更记录并释放各记录表格点数组，保留记录数组容量。
 * spec：分析请求，允许为 NULL。
 */
void ccx_analysis_spec_clear_contact_behavior_changes(CcxAnalysisSpec *spec)
{
    ccx_int i;

    if (spec == NULL) {
        return;
    }
    for (i = 0; i < spec->contact_behavior_change_count; ++i) {
        free(spec->contact_behavior_changes[i].tabular_points);
        spec->contact_behavior_changes[i].tabular_points = NULL;
    }
    spec->contact_behavior_change_count = 0;
}

/*
 * 向接触行为/摩擦跨步变更记录数组追加一条记录并深拷贝表格点。
 * spec：分析请求；change：待追加记录；error：错误对象。同一分析步内
 * 同一相互作用同一类型的重复变更拒绝；成功时返回 CCX_OK 并复制记录。
 * 返回值：成功返回 CCX_OK，重复、索引无效或内存不足返回相应错误码。
 */
int ccx_analysis_spec_append_contact_behavior_change(
    CcxAnalysisSpec *spec, const CcxContactBehaviorChange *change,
    CcxError *error)
{
    CcxContactBehaviorChange *target;
    CcxContactBehaviorChange *new_changes;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || change == NULL ||
        (change->kind != CCX_CONTACT_CHANGE_BEHAVIOR &&
         change->kind != CCX_CONTACT_CHANGE_FRICTION) ||
        change->interaction_index < 0 || change->step_number < 1) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "接触行为/摩擦变更记录无效");
        return error->code;
    }
    for (i = 0; i < spec->contact_behavior_change_count; ++i) {
        const CcxContactBehaviorChange *existing =
            &spec->contact_behavior_changes[i];

        if (existing->step_number == change->step_number &&
            existing->interaction_index == change->interaction_index &&
            existing->kind == change->kind) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一分析步对同一相互作用重复定义同类 *CHANGE "
                          "接触变更");
            return error->code;
        }
    }
    if ((size_t)spec->contact_behavior_change_count ==
        spec->contact_behavior_change_capacity) {
        new_capacity = (spec->contact_behavior_change_capacity == 0)
                           ? 8
                           : spec->contact_behavior_change_capacity * 2;
        if (new_capacity < spec->contact_behavior_change_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_changes)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "接触行为/摩擦变更记录过多");
            return error->code;
        }
        new_changes = (CcxContactBehaviorChange *)realloc(
            spec->contact_behavior_changes,
            new_capacity * sizeof(*new_changes));
        if (new_changes == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触行为/摩擦变更记录失败");
            return error->code;
        }
        spec->contact_behavior_changes = new_changes;
        spec->contact_behavior_change_capacity = new_capacity;
    }
    target = &spec->contact_behavior_changes[
        spec->contact_behavior_change_count];
    *target = *change;
    target->tabular_points = NULL;
    if (change->tabular_count > 0) {
        if (change->tabular_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触行为变更表格点数组为空");
            return error->code;
        }
        target->tabular_points = (CcxContactTabularPoint *)malloc(
            (size_t)change->tabular_count * sizeof(*target->tabular_points));
        if (target->tabular_points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触行为变更表格点失败");
            return error->code;
        }
        memcpy(target->tabular_points, change->tabular_points,
               (size_t)change->tabular_count *
                   sizeof(*target->tabular_points));
    }
    ++spec->contact_behavior_change_count;
    return CCX_OK;
}

/*
 * 清空当前分析步的元素模型变更记录并保留已分配数组容量。
 * spec：分析请求，允许为 NULL；函数仅把记录数量置零。
 */
void ccx_analysis_spec_clear_element_changes(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    spec->element_change_count = 0;
}

/*
 * 向当前分析步的元素模型变更记录追加一条动作，并拒绝同一分析步内同一
 * 单元的重复记录（包括相反动作）。
 * spec：分析请求；element_index：模型单元数组索引；action：变更动作编号；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，索引或动作无效、重复记录或内存不足返回相应错误码。
 */
int ccx_analysis_spec_append_element_change(CcxAnalysisSpec *spec,
                                            ccx_int element_index,
                                            int action, CcxError *error)
{
    CcxElementChange *new_changes;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || element_index < 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "元素模型变更记录无效");
        return error->code;
    }
    if (action < CCX_ELEMENT_CHANGE_REMOVE ||
        action > CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "元素模型变更动作无效");
        return error->code;
    }
    for (i = 0; i < spec->element_change_count; ++i) {
        if (spec->element_changes[i].element_index == element_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MODEL CHANGE,TYPE=ELEMENT 在同一分析步内重复"
                          "定义同一单元");
            return error->code;
        }
    }
    if ((size_t)spec->element_change_count ==
        spec->element_change_capacity) {
        new_capacity = (spec->element_change_capacity == 0)
                           ? 8
                           : spec->element_change_capacity * 2;
        if (new_capacity < spec->element_change_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_changes)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "元素模型变更记录过多");
            return error->code;
        }
        new_changes = (CcxElementChange *)realloc(
            spec->element_changes,
            new_capacity * sizeof(*spec->element_changes));
        if (new_changes == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配元素模型变更记录失败");
            return error->code;
        }
        spec->element_changes = new_changes;
        spec->element_change_capacity = new_capacity;
    }
    spec->element_changes[spec->element_change_count].element_index =
        element_index;
    spec->element_changes[spec->element_change_count].action = action;
    ++spec->element_change_count;
    return CCX_OK;
}

/*
 * 把一条分析步的元素模型变更序列应用到活动状态数组。
 * element_count：单元数量；state：长度 element_count 的活动状态数组；
 * changes：变更记录数组；count：记录数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效、动作不支持或状态与动作冲突返回
 * 相应错误码。
 */
static int apply_element_changes(ccx_int element_count,
                                 unsigned char *state,
                                 const CcxElementChange *changes,
                                 ccx_int count, CcxError *error)
{
    ccx_int i;

    if (count > 0 && changes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "元素模型变更记录数组为空");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        ccx_int index = changes[i].element_index;

        if (index < 0 || index >= element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "元素模型变更引用了不存在的单元索引");
            return error->code;
        }
        if (changes[i].action == CCX_ELEMENT_CHANGE_REMOVE) {
            if (!state[index]) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*MODEL CHANGE,TYPE=ELEMENT,REMOVE 目标单元"
                              "已处于移除状态");
                return error->code;
            }
            state[index] = 0;
        } else if (changes[i].action == CCX_ELEMENT_CHANGE_ADD ||
                   changes[i].action ==
                       CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN) {
            if (state[index]) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*MODEL CHANGE,TYPE=ELEMENT,ADD 目标单元"
                              "已处于活动状态");
                return error->code;
            }
            state[index] = 1;
        } else if (changes[i].action ==
                   CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL) {
            if (!state[index]) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "MECHSTRAINTORESIDUAL 目标单元已处于移除状态");
                return error->code;
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "元素模型变更动作不受支持");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 计算两步元素模型变更后的活动状态：输出数组前 element_count 项为第一
 * 分析步末状态，后 element_count 项为第二分析步末状态。初始状态取模型中
 * 未被预移除的单元为活动。
 * model：模型；first_changes/first_count：第一分析步记录；
 * second_changes/second_count：第二分析步记录；states：输出活动状态数组，
 * 由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，动作无效、状态冲突或内存不足返回相应错误码。
 */
int ccx_analysis_element_change_states(
    const CcxModel *model,
    const CcxElementChange *first_changes, ccx_int first_count,
    const CcxElementChange *second_changes, ccx_int second_count,
    unsigned char **states, CcxError *error)
{
    size_t element_count;
    size_t total;
    unsigned char *result;
    size_t i;
    int status;

    if (model == NULL || states == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "元素模型变更状态计算参数为空");
        return error->code;
    }
    *states = NULL;
    element_count = (size_t)model->element_count;
    total = element_count * 2;
    result = (unsigned char *)calloc(total > 0 ? total : 1, 1);
    if (result == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配元素模型变更状态数组失败");
        return error->code;
    }
    for (i = 0; i < element_count; ++i) {
        result[i] = model->elements[i].removed ? 0 : 1;
    }
    status = apply_element_changes(model->element_count, result,
                                   first_changes, first_count, error);
    if (status != CCX_OK) {
        free(result);
        return status;
    }
    if (element_count > 0) {
        memcpy(&result[element_count], result, element_count);
    }
    status = apply_element_changes(model->element_count,
                                   &result[element_count],
                                   second_changes, second_count, error);
    if (status != CCX_OK) {
        free(result);
        return status;
    }
    *states = result;
    return CCX_OK;
}

/*
 * 计算三步元素模型变更后各分析步末的活动状态：输出数组依次为第 1、2、
 * 3 分析步末状态（每步 element_count 项）。初始状态取模型中未被预移除的
 * 单元为活动。
 * model：模型；first/second/third_changes：三步元素模型变更记录数组；
 * counts：对应记录数量；states：输出活动状态数组，由调用方释放；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，动作无效、状态冲突或内存不足返回相应错误码。
 */
int ccx_analysis_element_change_states_three(
    const CcxModel *model,
    const CcxElementChange *first_changes, ccx_int first_count,
    const CcxElementChange *second_changes, ccx_int second_count,
    const CcxElementChange *third_changes, ccx_int third_count,
    unsigned char **states, CcxError *error)
{
    size_t element_count;
    size_t total;
    unsigned char *result;
    size_t i;
    int status;

    if (model == NULL || states == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "元素模型变更状态计算参数为空");
        return error->code;
    }
    *states = NULL;
    element_count = (size_t)model->element_count;
    total = element_count * 3;
    result = (unsigned char *)calloc(total > 0 ? total : 1, 1);
    if (result == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配三步元素模型变更状态数组失败");
        return error->code;
    }
    for (i = 0; i < element_count; ++i) {
        result[i] = model->elements[i].removed ? 0 : 1;
    }
    status = apply_element_changes(model->element_count, result,
                                   first_changes, first_count, error);
    if (status != CCX_OK) {
        free(result);
        return status;
    }
    if (element_count > 0) {
        memcpy(&result[element_count], result, element_count);
    }
    status = apply_element_changes(model->element_count,
                                   &result[element_count],
                                   second_changes, second_count, error);
    if (status != CCX_OK) {
        free(result);
        return status;
    }
    if (element_count > 0) {
        memcpy(&result[element_count * 2], &result[element_count],
               element_count);
    }
    status = apply_element_changes(model->element_count,
                                   &result[element_count * 2],
                                   third_changes, third_count, error);
    if (status != CCX_OK) {
        free(result);
        return status;
    }
    *states = result;
    return CCX_OK;
}

/*
 * 计算最多五步元素模型变更后每一步的活动状态：输出数组第 s 段
 * （长度 element_count）为第 s+1 分析步末状态。
 * model：模型；changes：每步元素模型变更记录指针数组；change_counts：
 * 每步记录数量；step_count：分析步数量（1 到 5）；states：输出活动状态
 * 数组，由调用方释放；error：错误对象。
 * 返回值：成功返回 CCX_OK，动作无效、状态冲突或内存不足返回相应错误码。
 */
int ccx_analysis_element_change_states_multi(
    const CcxModel *model, const CcxElementChange *const *changes,
    const ccx_int *change_counts, int step_count, unsigned char **states,
    CcxError *error)
{
    size_t element_count;
    size_t total;
    unsigned char *result;
    size_t i;
    int step;
    int status;

    if (model == NULL || states == NULL || step_count < 1 ||
        step_count > 5 || changes == NULL || change_counts == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "多步元素模型变更状态计算参数无效");
        return error->code;
    }
    *states = NULL;
    element_count = (size_t)model->element_count;
    total = element_count * (size_t)step_count;
    result = (unsigned char *)calloc(total > 0 ? total : 1, 1);
    if (result == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配多步元素模型变更状态数组失败");
        return error->code;
    }
    for (i = 0; i < element_count; ++i) {
        result[i] = model->elements[i].removed ? 0 : 1;
    }
    for (step = 0; step < step_count; ++step) {
        if (step > 0 && element_count > 0) {
            memcpy(&result[(size_t)step * element_count],
                   &result[(size_t)(step - 1) * element_count],
                   element_count);
        }
        status = apply_element_changes(
            model->element_count,
            &result[(size_t)step * element_count], changes[step],
            change_counts[step], error);
        if (status != CCX_OK) {
            free(result);
            return status;
        }
    }
    *states = result;
    return CCX_OK;
}

/*
 * 按活动单元状态创建单分析步输出/求解模型浅复制：复制单元数组并按状态
 * 设置 removed 标志；复制节点数组并把仅被移除单元引用、不再被活动单元
 * 引用的节点标记为 internal，以匹配旧程序 FRD 只输出活动网格节点的行为。
 * model：原模型；state：长度 element_count 的活动状态；step_model：输出
 * 浅复制模型（不拥有其它共享数组）；elements/nodes：输出新分配数组；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_analysis_create_step_model(const CcxModel *model,
                                   const unsigned char *state,
                                   CcxModel *step_model,
                                   CcxElement **elements,
                                   CcxNode **nodes, CcxError *error)
{
    size_t element_count;
    size_t node_count;
    CcxElement *element_copy;
    CcxNode *node_copy;
    unsigned char *used_active;
    unsigned char *used_removed;
    size_t i;
    int j;

    if (model == NULL || step_model == NULL || elements == NULL ||
        nodes == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "单分析步模型构建参数为空");
        return error->code;
    }
    *elements = NULL;
    *nodes = NULL;
    element_count = (size_t)model->element_count;
    node_count = (size_t)model->node_count;
    element_copy = (CcxElement *)calloc(
        element_count > 0 ? element_count : 1, sizeof(*element_copy));
    node_copy = (CcxNode *)calloc(
        node_count > 0 ? node_count : 1, sizeof(*node_copy));
    used_active = (unsigned char *)calloc(
        node_count > 0 ? node_count : 1, 1);
    used_removed = (unsigned char *)calloc(
        node_count > 0 ? node_count : 1, 1);
    if (element_copy == NULL || node_copy == NULL ||
        used_active == NULL || used_removed == NULL) {
        free(element_copy);
        free(node_copy);
        free(used_active);
        free(used_removed);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配单分析步模型副本失败");
        return error->code;
    }
    if (element_count > 0) {
        memcpy(element_copy, model->elements,
               element_count * sizeof(*element_copy));
    }
    if (node_count > 0) {
        memcpy(node_copy, model->nodes,
               node_count * sizeof(*node_copy));
    }
    for (i = 0; i < element_count; ++i) {
        CcxElement *element = &element_copy[i];

        element->removed = (state != NULL && state[i]) ? 0 : 1;
        for (j = 0; j < element->node_count; ++j) {
            ccx_int node = element->node_index[j];

            if (node < 0 || (size_t)node >= node_count) {
                continue;
            }
            if (element->removed) {
                used_removed[node] = 1;
            } else {
                used_active[node] = 1;
            }
        }
    }
    for (i = 0; i < node_count; ++i) {
        if (used_removed[i] && !used_active[i]) {
            node_copy[i].internal = 1;
        }
    }
    free(used_active);
    free(used_removed);
    *step_model = *model;
    step_model->nodes = node_copy;
    step_model->node_capacity = node_count;
    step_model->elements = element_copy;
    step_model->element_capacity = element_count;
    *elements = element_copy;
    *nodes = node_copy;
    return CCX_OK;
}

/*
 * 释放由 ccx_analysis_create_step_model 创建的模型浅复制数组；不释放
 * 与原模型共享的其它数组。
 * step_model：浅复制模型，允许为 NULL；elements/nodes：对应副本数组。
 */
void ccx_analysis_destroy_step_model(CcxModel *step_model,
                                     CcxElement *elements, CcxNode *nodes)
{
    free(elements);
    free(nodes);
    if (step_model != NULL) {
        step_model->elements = NULL;
        step_model->nodes = NULL;
    }
}

/*
 * 把当前分析请求中的模态动力步时间、阻尼和输出字段复制到步骤快照。
 * step：输出快照，数组指针字段在这里清零，由调用者另行深拷贝载荷与阻尼区间；
 * spec：当前分析请求。不修改 spec，也不接管任何数组所有权。
 */
void ccx_analysis_modal_step_snapshot(CcxModalDynamicStep *step,
                                      const CcxAnalysisSpec *spec)
{
    memset(step, 0, sizeof(*step));
    step->modal_dynamic_direct = spec->modal_dynamic_direct;
    step->modal_dynamic_initial_increment =
        spec->modal_dynamic_initial_increment;
    step->modal_dynamic_time_period = spec->modal_dynamic_time_period;
    step->modal_dynamic_min_increment = spec->modal_dynamic_min_increment;
    step->modal_dynamic_max_increment = spec->modal_dynamic_max_increment;
    step->modal_dynamic_deltmx = spec->modal_dynamic_deltmx;
    step->modal_dynamic_steady = spec->modal_dynamic_steady;
    step->modal_dynamic_precision = spec->modal_dynamic_precision;
    step->step_max_increments = spec->step_max_increments;
    step->modal_damping_defined = spec->modal_damping_defined;
    step->modal_damping_rayleigh = spec->modal_damping_rayleigh;
    step->modal_damping_alpha = spec->modal_damping_alpha;
    step->modal_damping_beta = spec->modal_damping_beta;
    step->steady_base_motion_count = spec->steady_base_motion_count;
    step->steady_boundary_override_count =
        spec->steady_boundary_override_count;
    step->node_file_u = spec->node_file_u;
    step->node_file_rot = spec->node_file_rot;
    step->node_file_nt = spec->node_file_nt;
    step->node_file_rf = spec->node_file_rf;
    step->node_file_pu = spec->node_file_pu;
    step->node_file_v = spec->node_file_v;
    step->node_file_frequency = spec->node_file_frequency;
    memcpy(step->node_file_nset, spec->node_file_nset,
           sizeof(step->node_file_nset));
    step->el_file_s = spec->el_file_s;
    step->el_file_section_forces = spec->el_file_section_forces;
    step->el_file_e = spec->el_file_e;
    step->el_file_the = spec->el_file_the;
    step->el_file_me = spec->el_file_me;
    step->el_file_phs = spec->el_file_phs;
    step->el_file_peeq = spec->el_file_peeq;
    step->el_file_noe = spec->el_file_noe;
    step->el_file_ener = spec->el_file_ener;
    step->el_file_frequency = spec->el_file_frequency;
    memcpy(step->el_file_elset, spec->el_file_elset,
           sizeof(step->el_file_elset));
    memcpy(step->el_file_nset, spec->el_file_nset,
           sizeof(step->el_file_nset));
    step->node_print_u = spec->node_print_u;
    step->node_print_rot = spec->node_print_rot;
    step->node_print_nt = spec->node_print_nt;
    step->node_print_rf = spec->node_print_rf;
    step->node_print_totals = spec->node_print_totals;
    step->node_print_global = spec->node_print_global;
    step->node_print_v = spec->node_print_v;
    step->node_print_frequency = spec->node_print_frequency;
    memcpy(step->node_print_nset, spec->node_print_nset,
           sizeof(step->node_print_nset));
    memcpy(step->node_print_timepoints, spec->node_print_timepoints,
           sizeof(step->node_print_timepoints));
    step->el_print_s = spec->el_print_s;
    step->el_print_e = spec->el_print_e;
    step->el_print_me = spec->el_print_me;
    step->el_print_peeq = spec->el_print_peeq;
    step->el_print_cent = spec->el_print_cent;
    step->el_print_coord = spec->el_print_coord;
    step->el_print_else = spec->el_print_else;
    step->el_print_elke = spec->el_print_elke;
    step->el_print_evol = spec->el_print_evol;
    step->el_print_totals = spec->el_print_totals;
    step->el_print_global = spec->el_print_global;
    step->el_print_frequency = spec->el_print_frequency;
    memcpy(step->el_print_elset, spec->el_print_elset,
           sizeof(step->el_print_elset));
    step->contact_file_cdisp = spec->contact_file_cdisp;
    step->contact_file_cstress = spec->contact_file_cstress;
    step->contact_file_cels = spec->contact_file_cels;
    step->contact_file_frequency = spec->contact_file_frequency;
    memcpy(step->contact_file_nset, spec->contact_file_nset,
           sizeof(step->contact_file_nset));
    step->contact_print_cdis = spec->contact_print_cdis;
    step->contact_print_cstr = spec->contact_print_cstr;
    step->contact_print_cels = spec->contact_print_cels;
    step->contact_print_cnum = spec->contact_print_cnum;
    step->contact_print_cf = spec->contact_print_cf;
    step->contact_print_cfn = spec->contact_print_cfn;
    step->contact_print_cfs = spec->contact_print_cfs;
    step->contact_print_totals = spec->contact_print_totals;
    step->contact_print_frequency = spec->contact_print_frequency;
    memcpy(step->contact_print_slave, spec->contact_print_slave,
           sizeof(step->contact_print_slave));
    memcpy(step->contact_print_master, spec->contact_print_master,
           sizeof(step->contact_print_master));
    memcpy(step->contact_print_nset, spec->contact_print_nset,
           sizeof(step->contact_print_nset));
}

/*
 * 把模态动力步骤快照的标量请求字段写回临时分析请求副本。
 * target：调用者拥有的分析请求副本，通常由当前请求浅拷贝得到；
 * step：已保存的模态动力步骤快照。阻尼区间数组指针直接指向快照，不转移
 * 所有权；载荷由调用者另行设置模型副本的 loads/dloads 指针。
 */
void ccx_analysis_modal_step_apply(CcxAnalysisSpec *target,
                                   const CcxModalDynamicStep *step)
{
    target->modal_dynamic_direct = step->modal_dynamic_direct;
    target->modal_dynamic_initial_increment =
        step->modal_dynamic_initial_increment;
    target->modal_dynamic_time_period = step->modal_dynamic_time_period;
    target->modal_dynamic_min_increment = step->modal_dynamic_min_increment;
    target->modal_dynamic_max_increment = step->modal_dynamic_max_increment;
    target->modal_dynamic_deltmx = step->modal_dynamic_deltmx;
    target->modal_dynamic_steady = step->modal_dynamic_steady;
    target->modal_dynamic_precision = step->modal_dynamic_precision;
    target->step_max_increments = step->step_max_increments;
    target->modal_damping_defined = step->modal_damping_defined;
    target->modal_damping_rayleigh = step->modal_damping_rayleigh;
    target->modal_damping_alpha = step->modal_damping_alpha;
    target->modal_damping_beta = step->modal_damping_beta;
    target->modal_damping_ranges = step->modal_damping_ranges;
    target->modal_damping_range_count = step->modal_damping_range_count;
    target->modal_damping_range_capacity = step->modal_damping_range_capacity;
    target->steady_base_motion_count = step->steady_base_motion_count;
    target->steady_boundary_override_count =
        step->steady_boundary_override_count;
    target->node_file_u = step->node_file_u;
    target->node_file_rot = step->node_file_rot;
    target->node_file_nt = step->node_file_nt;
    target->node_file_rf = step->node_file_rf;
    target->node_file_pu = step->node_file_pu;
    target->node_file_v = step->node_file_v;
    target->node_file_frequency = step->node_file_frequency;
    memcpy(target->node_file_nset, step->node_file_nset,
           sizeof(target->node_file_nset));
    target->el_file_s = step->el_file_s;
    target->el_file_section_forces = step->el_file_section_forces;
    target->el_file_e = step->el_file_e;
    target->el_file_the = step->el_file_the;
    target->el_file_me = step->el_file_me;
    target->el_file_phs = step->el_file_phs;
    target->el_file_peeq = step->el_file_peeq;
    target->el_file_noe = step->el_file_noe;
    target->el_file_ener = step->el_file_ener;
    target->el_file_frequency = step->el_file_frequency;
    memcpy(target->el_file_elset, step->el_file_elset,
           sizeof(target->el_file_elset));
    memcpy(target->el_file_nset, step->el_file_nset,
           sizeof(target->el_file_nset));
    target->node_print_requests = step->node_print_requests;
    target->node_print_request_count = step->node_print_request_count;
    target->node_print_request_capacity = step->node_print_request_capacity;
    target->node_print_u = step->node_print_u;
    target->node_print_rot = step->node_print_rot;
    target->node_print_nt = step->node_print_nt;
    target->node_print_rf = step->node_print_rf;
    target->node_print_totals = step->node_print_totals;
    target->node_print_global = step->node_print_global;
    target->node_print_v = step->node_print_v;
    target->node_print_frequency = step->node_print_frequency;
    memcpy(target->node_print_nset, step->node_print_nset,
           sizeof(target->node_print_nset));
    memcpy(target->node_print_timepoints, step->node_print_timepoints,
           sizeof(target->node_print_timepoints));
    target->el_print_s = step->el_print_s;
    target->el_print_e = step->el_print_e;
    target->el_print_me = step->el_print_me;
    target->el_print_peeq = step->el_print_peeq;
    target->el_print_cent = step->el_print_cent;
    target->el_print_coord = step->el_print_coord;
    target->el_print_else = step->el_print_else;
    target->el_print_elke = step->el_print_elke;
    target->el_print_evol = step->el_print_evol;
    target->el_print_totals = step->el_print_totals;
    target->el_print_global = step->el_print_global;
    target->el_print_frequency = step->el_print_frequency;
    memcpy(target->el_print_elset, step->el_print_elset,
           sizeof(target->el_print_elset));
    target->contact_file_cdisp = step->contact_file_cdisp;
    target->contact_file_cstress = step->contact_file_cstress;
    target->contact_file_cels = step->contact_file_cels;
    target->contact_file_frequency = step->contact_file_frequency;
    memcpy(target->contact_file_nset, step->contact_file_nset,
           sizeof(target->contact_file_nset));
    target->contact_print_cdis = step->contact_print_cdis;
    target->contact_print_cstr = step->contact_print_cstr;
    target->contact_print_cels = step->contact_print_cels;
    target->contact_print_cnum = step->contact_print_cnum;
    target->contact_print_cf = step->contact_print_cf;
    target->contact_print_cfn = step->contact_print_cfn;
    target->contact_print_cfs = step->contact_print_cfs;
    target->contact_print_totals = step->contact_print_totals;
    target->contact_print_frequency = step->contact_print_frequency;
    memcpy(target->contact_print_slave, step->contact_print_slave,
           sizeof(target->contact_print_slave));
    memcpy(target->contact_print_master, step->contact_print_master,
           sizeof(target->contact_print_master));
    memcpy(target->contact_print_nset, step->contact_print_nset,
           sizeof(target->contact_print_nset));
}

/*
 * 为预载静力求解副本恢复打开第二分析步前保存的原始方程快照。
 * spec：分析请求，提供 preload_equations/preload_equation_count；
 * preload_model：临时模型副本，调用后其方程数组指向快照，不拥有快照内存。
 * 返回值：无。
 */
void ccx_analysis_apply_preload_equations(const CcxAnalysisSpec *spec,
                                          CcxModel *preload_model)
{
    preload_model->equations = spec->preload_equations;
    preload_model->equation_count = spec->preload_equation_count;
    preload_model->equation_capacity =
        (spec->preload_equation_count > 0)
            ? (size_t)spec->preload_equation_count
            : 0;
}

/*
 * 为预载静力求解副本恢复打开第二分析步前保存的原始位移约束快照。
 * spec：分析请求，提供 preload_constraints/preload_constraint_count/
 * preload_constraint_capacity；preload_model：临时模型副本，调用后其
 * 约束数组指向快照，不拥有快照内存。
 * 返回值：无。
 */
void ccx_analysis_apply_preload_constraints(const CcxAnalysisSpec *spec,
                                            CcxModel *preload_model)
{
    preload_model->constraints = spec->preload_constraints;
    preload_model->constraint_count = spec->preload_constraint_count;
    preload_model->constraint_capacity = spec->preload_constraint_capacity;
}

/*
 * 向分析请求追加一条 *MODAL DAMPING 直接模态阻尼区间记录。
 * spec：分析请求；low_mode、high_mode：从 1 开始的模态号闭区间；
 * zeta：模态粘性阻尼比；error：错误对象。模态号非法、阻尼比非法、
 * 区间重复或重叠或内存不足时返回相应错误码。
 * 返回值：成功返回 CCX_OK。
 */
int ccx_analysis_spec_add_modal_damping_range(CcxAnalysisSpec *spec,
                                              ccx_int low_mode,
                                              ccx_int high_mode, double zeta,
                                              CcxError *error)
{
    CcxModalDampingRange *new_ranges;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || low_mode <= 0 || high_mode < low_mode) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DAMPING 模态范围必须满足 1 <= 起始 <= 终止");
        return error->code;
    }
    if (!isfinite(zeta) || zeta < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MODAL DAMPING 模态阻尼比必须为非负有限数");
        return error->code;
    }
    for (i = 0; i < spec->modal_damping_range_count; ++i) {
        const CcxModalDampingRange *range =
            &spec->modal_damping_ranges[i];
        if (!(high_mode < range->low_mode || low_mode > range->high_mode)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MODAL DAMPING 模态范围重复或重叠");
            return error->code;
        }
    }
    if ((size_t)spec->modal_damping_range_count ==
        spec->modal_damping_range_capacity) {
        new_capacity = (spec->modal_damping_range_capacity == 0)
                           ? 8
                           : spec->modal_damping_range_capacity * 2;
        if (new_capacity < spec->modal_damping_range_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_ranges)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "模态阻尼区间数量过多");
            return error->code;
        }
        new_ranges = (CcxModalDampingRange *)realloc(
            spec->modal_damping_ranges,
            new_capacity * sizeof(*new_ranges));
        if (new_ranges == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态阻尼区间数组失败");
            return error->code;
        }
        spec->modal_damping_ranges = new_ranges;
        spec->modal_damping_range_capacity = new_capacity;
    }
    spec->modal_damping_ranges[spec->modal_damping_range_count].low_mode =
        low_mode;
    spec->modal_damping_ranges[spec->modal_damping_range_count].high_mode =
        high_mode;
    spec->modal_damping_ranges[spec->modal_damping_range_count].zeta = zeta;
    ++spec->modal_damping_range_count;
    return CCX_OK;
}

/*
 * 向分析请求追加一个稳态频响 *NODE PRINT 块请求。
 * spec：分析请求；nset：节点集合名称，空串表示全部节点；error：错误对象。
 * 返回新的请求索引（从 0 开始），失败返回 -1 并记录错误。
 */
int ccx_analysis_spec_add_steady_node_print(CcxAnalysisSpec *spec,
                                            const char *nset,
                                            CcxError *error)
{
    CcxSteadyNodePrint *new_requests;
    size_t new_capacity;
    ccx_int index;

    if (spec == NULL || nset == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响节点打印请求参数为空");
        return -1;
    }
    if (strlen(nset) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响节点打印集合名称过长");
        return -1;
    }
    if ((size_t)spec->steady_node_print_count ==
        spec->steady_node_print_capacity) {
        new_capacity = (spec->steady_node_print_capacity == 0)
                           ? 4
                           : spec->steady_node_print_capacity * 2;
        if (new_capacity < spec->steady_node_print_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_requests)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "稳态频响节点打印请求数量过大");
            return -1;
        }
        new_requests = (CcxSteadyNodePrint *)realloc(
            spec->steady_node_prints, new_capacity * sizeof(*new_requests));
        if (new_requests == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响节点打印请求数组失败");
            return -1;
        }
        spec->steady_node_prints = new_requests;
        spec->steady_node_print_capacity = new_capacity;
    }
    index = spec->steady_node_print_count;
    memset(&spec->steady_node_prints[index], 0,
           sizeof(spec->steady_node_prints[index]));
    snprintf(spec->steady_node_prints[index].nset, CCX_NAME_MAX, "%s", nset);
    ++spec->steady_node_print_count;
    return index;
}

/*
 * 向分析请求追加一个新的节点打印请求并清零各分量标志。
 * spec：分析请求；error：错误对象。
 * 返回值：成功返回新请求的 0 基索引，内存不足返回 -1。
 */
int ccx_analysis_spec_add_node_print_request(CcxAnalysisSpec *spec,
                                             CcxError *error)
{
    CcxNodePrintRequest *new_requests;
    size_t new_capacity;
    ccx_int index;

    if (spec == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点打印请求参数为空");
        return -1;
    }
    if ((size_t)spec->node_print_request_count ==
        spec->node_print_request_capacity) {
        new_capacity = (spec->node_print_request_capacity == 0)
                           ? 4
                           : spec->node_print_request_capacity * 2;
        if (new_capacity < spec->node_print_request_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_requests)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "节点打印请求数量过大");
            return -1;
        }
        new_requests = (CcxNodePrintRequest *)realloc(
            spec->node_print_requests, new_capacity * sizeof(*new_requests));
        if (new_requests == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配节点打印请求数组失败");
            return -1;
        }
        spec->node_print_requests = new_requests;
        spec->node_print_request_capacity = new_capacity;
    }
    index = spec->node_print_request_count;
    memset(&spec->node_print_requests[index], 0,
           sizeof(spec->node_print_requests[index]));
    ++spec->node_print_request_count;
    return index;
}

/*
 * 向分析请求追加一条稳态频响步内 *BOUNDARY 指定位移覆盖记录。
 * spec：分析请求；node_index：节点的 0 基索引；dof：整体自由度 1 到 6；
 * value：实部位移幅值；error：错误对象。同一节点同一自由度重复且数值
 * 相同视为幂等成功，数值不同则明确报重复定义冲突；内存不足返回相应错误码。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_steady_boundary_override(
    CcxAnalysisSpec *spec, ccx_int node_index, int dof, double value,
    CcxError *error)
{
    return ccx_analysis_spec_add_steady_boundary_override_amplitude(
        spec, node_index, dof, value, -1, error);
}

/*
 * 向分析请求追加一条稳态频响步内 *BOUNDARY 指定位移覆盖记录，并可选
 * 关联时间振幅曲线索引。同节点同自由度重复记录要求幅值与振幅索引均
 * 相同（幂等），否则报重复定义冲突；振幅索引 -1 表示无振幅时间曲线。
 * spec：分析请求；node_index：节点索引；dof：整体自由度 1 到 6；
 * value：指定位移幅值；amplitude_index：振幅曲线索引或 -1；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_steady_boundary_override_amplitude(
    CcxAnalysisSpec *spec, ccx_int node_index, int dof, double value,
    ccx_int amplitude_index, CcxError *error)
{
    CcxSteadyBoundaryOverride *new_entries;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || node_index < 0 || dof < 1 || dof > 6 ||
        !isfinite(value) || amplitude_index < -1) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响指定位移覆盖记录参数无效");
        return error->code;
    }
    for (i = 0; i < spec->steady_boundary_override_count; ++i) {
        const CcxSteadyBoundaryOverride *entry =
            &spec->steady_boundary_overrides[i];

        if (entry->node_index == node_index && entry->dof == dof) {
            if (entry->value == value &&
                entry->amplitude_index == amplitude_index) {
                return CCX_OK;
            }
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "稳态频响指定位移重复定义冲突（节点索引 %" PRId64
                          "，自由度 %d）",
                          node_index, dof);
            return error->code;
        }
    }
    if ((size_t)spec->steady_boundary_override_count ==
        spec->steady_boundary_override_capacity) {
        new_capacity = (spec->steady_boundary_override_capacity == 0)
                           ? 8
                           : spec->steady_boundary_override_capacity * 2;
        if (new_capacity < spec->steady_boundary_override_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "稳态频响指定位移覆盖记录数量过大");
            return error->code;
        }
        new_entries = (CcxSteadyBoundaryOverride *)realloc(
            spec->steady_boundary_overrides,
            new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响指定位移覆盖数组失败");
            return error->code;
        }
        spec->steady_boundary_overrides = new_entries;
        spec->steady_boundary_override_capacity = new_capacity;
    }
    spec->steady_boundary_overrides[spec->steady_boundary_override_count]
        .node_index = node_index;
    spec->steady_boundary_overrides[spec->steady_boundary_override_count].dof =
        dof;
    spec->steady_boundary_overrides[spec->steady_boundary_override_count]
        .value = value;
    spec->steady_boundary_overrides[spec->steady_boundary_override_count]
        .amplitude_index = amplitude_index;
    ++spec->steady_boundary_override_count;
    return CCX_OK;
}

/*
 * 清空分析请求拥有的稳态频响指定位移覆盖记录并释放其数组。
 * spec：分析请求，允许为 NULL。用于新分析步开始时复位覆盖状态。
 */
void ccx_analysis_spec_clear_steady_boundaries(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->steady_boundary_overrides);
    spec->steady_boundary_overrides = NULL;
    spec->steady_boundary_override_count = 0;
    spec->steady_boundary_override_capacity = 0;
}

/*
 * 向分析请求追加或覆盖一条稳态频响 *BASE MOTION 基础运动请求。
 * spec：分析请求；dof：基础运动方向自由度 1 到 3；amplitude_index：振幅
 * 曲线索引（非负）；acceleration：1 表示 TYPE=ACCELERATION，0 表示
 * TYPE=DISPLACEMENT；error：错误对象。同一 dof 已存在时按旧程序语义用
 * 后定义覆盖前定义的振幅与类型，不新增记录；参数非法或内存不足报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_steady_base_motion(CcxAnalysisSpec *spec, int dof,
                                             ccx_int amplitude_index,
                                             int acceleration,
                                             CcxError *error)
{
    CcxSteadyBaseMotion *new_entries;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || dof < 1 || dof > 3 || amplitude_index < 0 ||
        (acceleration != 0 && acceleration != 1)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "稳态频响基础运动请求参数无效");
        return error->code;
    }
    for (i = 0; i < spec->steady_base_motion_count; ++i) {
        CcxSteadyBaseMotion *entry = &spec->steady_base_motions[i];

        if (entry->dof == dof) {
            entry->amplitude_index = amplitude_index;
            entry->acceleration = acceleration;
            return CCX_OK;
        }
    }
    if ((size_t)spec->steady_base_motion_count ==
        spec->steady_base_motion_capacity) {
        new_capacity = (spec->steady_base_motion_capacity == 0)
                           ? 4
                           : spec->steady_base_motion_capacity * 2;
        if (new_capacity < spec->steady_base_motion_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "稳态频响基础运动请求数量过大");
            return error->code;
        }
        new_entries = (CcxSteadyBaseMotion *)realloc(
            spec->steady_base_motions, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配稳态频响基础运动请求数组失败");
            return error->code;
        }
        spec->steady_base_motions = new_entries;
        spec->steady_base_motion_capacity = new_capacity;
    }
    spec->steady_base_motions[spec->steady_base_motion_count].dof = dof;
    spec->steady_base_motions[spec->steady_base_motion_count]
        .amplitude_index = amplitude_index;
    spec->steady_base_motions[spec->steady_base_motion_count].acceleration =
        acceleration;
    ++spec->steady_base_motion_count;
    return CCX_OK;
}

/*
 * 清空分析请求拥有的稳态频响 *BASE MOTION 请求并释放其数组。
 * spec：分析请求，允许为 NULL。用于新分析步开始时复位基础运动状态。
 */
void ccx_analysis_spec_clear_steady_base_motions(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->steady_base_motions);
    spec->steady_base_motions = NULL;
    spec->steady_base_motion_count = 0;
    spec->steady_base_motion_capacity = 0;
}

/*
 * 向分析请求追加一条 *SECTION PRINT 截面统计输出请求。
 * spec：分析请求；name：NAME 输出请求名称；surface：SURFACE 表面名称；
 * surface_index：解析得到的模型表面索引；sof、som：SOF/SOAREA 与 SOM 标签
 * 标志；error：错误对象。名称或表面为空/过长、名称或表面请求重复、索引非法
 * 或内存不足时设置错误并返回相应错误码；成功后请求按出现顺序追加。
 * 返回值：成功返回 CCX_OK。
 */
int ccx_analysis_spec_add_section_print(CcxAnalysisSpec *spec,
                                        const char *name,
                                        const char *surface,
                                        ccx_int surface_index, int sof, int som,
                                        CcxError *error)
{
    CcxSectionPrintRequest *new_entries;
    size_t new_capacity;
    ccx_int i;

    if (spec == NULL || name == NULL || surface == NULL ||
        name[0] == '\0' || surface[0] == '\0' ||
        strlen(name) >= CCX_NAME_MAX || strlen(surface) >= CCX_NAME_MAX ||
        surface_index < 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*SECTION PRINT 请求参数无效");
        return error->code;
    }
    for (i = 0; i < spec->section_print_count; ++i) {
        const CcxSectionPrintRequest *entry = &spec->section_prints[i];

        if (ccx_names_equal(entry->name, name)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*SECTION PRINT 的 NAME 重复定义：%s", name);
            return error->code;
        }
        if (ccx_names_equal(entry->surface, surface)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*SECTION PRINT 的 SURFACE 重复定义：%s", surface);
            return error->code;
        }
    }
    if ((size_t)spec->section_print_count == spec->section_print_capacity) {
        new_capacity = (spec->section_print_capacity == 0)
                           ? 4
                           : spec->section_print_capacity * 2;
        if (new_capacity < spec->section_print_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "*SECTION PRINT 请求数量过大");
            return error->code;
        }
        new_entries = (CcxSectionPrintRequest *)realloc(
            spec->section_prints, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 *SECTION PRINT 请求数组失败");
            return error->code;
        }
        spec->section_prints = new_entries;
        spec->section_print_capacity = new_capacity;
    }
    memset(&spec->section_prints[spec->section_print_count], 0,
           sizeof(*spec->section_prints));
    snprintf(spec->section_prints[spec->section_print_count].name,
             sizeof(spec->section_prints[0].name), "%s", name);
    snprintf(spec->section_prints[spec->section_print_count].surface,
             sizeof(spec->section_prints[0].surface), "%s", surface);
    spec->section_prints[spec->section_print_count].surface_index =
        surface_index;
    spec->section_prints[spec->section_print_count].sof = sof ? 1 : 0;
    spec->section_prints[spec->section_print_count].som = som ? 1 : 0;
    ++spec->section_print_count;
    return CCX_OK;
}

/*
 * 清空分析请求拥有的 *SECTION PRINT 请求并释放其数组。
 * spec：分析请求，允许为 NULL。用于新 *STEP 复位和请求生命周期清理。
 */
void ccx_analysis_spec_clear_section_prints(CcxAnalysisSpec *spec)
{
    if (spec == NULL) {
        return;
    }
    free(spec->section_prints);
    spec->section_prints = NULL;
    spec->section_print_count = 0;
    spec->section_print_capacity = 0;
}

/*
 * 追加一条 *CHANGE SOLID SECTION 材料修改请求并保留输入顺序。
 * spec：分析请求；elset：已校验的单元集合名称；material：已校验的材料名称；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；名称为空、过长或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_solid_section_change(CcxAnalysisSpec *spec,
                                               const char *elset,
                                               const char *material,
                                               CcxError *error)
{
    CcxSolidSectionChange *new_entries;
    size_t new_capacity;

    if (spec == NULL || elset == NULL || material == NULL ||
        elset[0] == '\0' || material[0] == '\0' ||
        strlen(elset) >= CCX_NAME_MAX || strlen(material) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CHANGE SOLID SECTION 的集合或材料名称无效");
        return error->code;
    }
    if ((size_t)spec->solid_section_change_count ==
        spec->solid_section_change_capacity) {
        new_capacity = (spec->solid_section_change_capacity == 0)
                           ? 4
                           : spec->solid_section_change_capacity * 2;
        if (new_capacity < spec->solid_section_change_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "实体截面材料修改请求过多");
            return error->code;
        }
        new_entries = (CcxSolidSectionChange *)realloc(
            spec->solid_section_changes,
            new_capacity * sizeof(*spec->solid_section_changes));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配实体截面材料修改请求失败");
            return error->code;
        }
        spec->solid_section_changes = new_entries;
        spec->solid_section_change_capacity = new_capacity;
    }
    snprintf(spec->solid_section_changes[spec->solid_section_change_count].elset,
             sizeof(spec->solid_section_changes[0].elset), "%s", elset);
    snprintf(
        spec->solid_section_changes[spec->solid_section_change_count].material,
        sizeof(spec->solid_section_changes[0].material), "%s", material);
    ++spec->solid_section_change_count;
    return CCX_OK;
}

/*
 * 追加一条第二线性静力步 *INITIAL STRAIN INCREASE 记录。
 * spec：分析请求；element_index：已校验的单元数组索引；integration_point：
 * 从 0 开始的积分点序号；values：六个应变增量；error：错误对象。
 * 返回值：成功返回 CCX_OK；索引无效、数值非有限或内存不足返回相应错误码。
 */
int ccx_analysis_spec_add_initial_strain_increase(
    CcxAnalysisSpec *spec, ccx_int element_index, int integration_point,
    const double values[6], CcxError *error)
{
    CcxInitialStrainIncrease *new_entries;
    size_t new_capacity;
    int i;

    if (spec == NULL || values == NULL || element_index < 0 ||
        integration_point < 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*INITIAL STRAIN INCREASE 记录参数无效");
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(values[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*INITIAL STRAIN INCREASE 分量必须为有限数");
            return error->code;
        }
    }
    if ((size_t)spec->initial_strain_increase_count ==
        spec->initial_strain_increase_capacity) {
        new_capacity = (spec->initial_strain_increase_capacity == 0)
                           ? 8
                           : spec->initial_strain_increase_capacity * 2;
        if (new_capacity < spec->initial_strain_increase_capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "初始塑性应变增量记录过多");
            return error->code;
        }
        new_entries = (CcxInitialStrainIncrease *)realloc(
            spec->initial_strain_increases,
            new_capacity * sizeof(*spec->initial_strain_increases));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配初始塑性应变增量记录失败");
            return error->code;
        }
        spec->initial_strain_increases = new_entries;
        spec->initial_strain_increase_capacity = new_capacity;
    }
    {
        size_t index = (size_t)spec->initial_strain_increase_count;

        spec->initial_strain_increases[index].element_index = element_index;
        spec->initial_strain_increases[index].integration_point =
            integration_point;
        memcpy(spec->initial_strain_increases[index].values, values,
               6 * sizeof(double));
    }
    ++spec->initial_strain_increase_count;
    return CCX_OK;
}

/*
 * 向分析请求追加一条当前步的节点温度记录。
 * spec：分析请求；node_index：节点索引；value：温度值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_analysis_spec_add_temperature(CcxAnalysisSpec *spec, ccx_int node_index,
                                      double value, CcxError *error)
{
    CcxTemperatureEntry *new_entries;
    size_t new_capacity;

    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "温度值必须为有限数");
        return error->code;
    }
    if ((size_t)spec->temperature_count == spec->temperature_capacity) {
        new_capacity = (spec->temperature_capacity == 0)
                           ? 16
                           : spec->temperature_capacity * 2;
        new_entries = (CcxTemperatureEntry *)realloc(
            spec->temperatures, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配温度记录数组失败");
            return error->code;
        }
        spec->temperatures = new_entries;
        spec->temperature_capacity = new_capacity;
    }
    spec->temperatures[spec->temperature_count].node_index = node_index;
    spec->temperatures[spec->temperature_count].value = value;
    ++spec->temperature_count;
    return CCX_OK;
}

/*
 * 向分析请求追加一条动力学初始位移或初始速度记录。
 * spec：分析请求；node_index：节点索引；dof：1 到 6 的整体自由度；
 * value：初始值；velocity：1 表示初始速度，0 表示初始位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效或内存不足返回相应错误码。
 */
static int analysis_spec_add_initial_condition(CcxAnalysisSpec *spec,
                                               ccx_int node_index, int dof,
                                               double value, int velocity,
                                               CcxError *error)
{
    CcxInitialCondition **entries;
    ccx_int *count;
    size_t *capacity;
    CcxInitialCondition *new_entries;
    size_t new_capacity;

    if (node_index < 0 || dof < 1 || dof > 6 || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "初始条件记录无效");
        return error->code;
    }
    if (velocity) {
        entries = &spec->initial_velocities;
        count = &spec->initial_velocity_count;
        capacity = &spec->initial_velocity_capacity;
    } else {
        entries = &spec->initial_displacements;
        count = &spec->initial_displacement_count;
        capacity = &spec->initial_displacement_capacity;
    }
    if ((size_t)*count == *capacity) {
        new_capacity = (*capacity == 0) ? 16 : *capacity * 2;
        new_entries = (CcxInitialCondition *)realloc(
            *entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学初始条件数组失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].node_index = node_index;
    (*entries)[*count].dof = dof;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 向分析请求追加一条初始位移记录。
 * spec：分析请求；node_index：节点索引；dof：整体自由度；value：初始位移；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_initial_displacement(CcxAnalysisSpec *spec,
                                               ccx_int node_index, int dof,
                                               double value, CcxError *error)
{
    return analysis_spec_add_initial_condition(spec, node_index, dof, value, 0,
                                               error);
}

/*
 * 向分析请求追加一条初始速度记录。
 * spec：分析请求；node_index：节点索引；dof：整体自由度；value：初始速度；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analysis_spec_add_initial_velocity(CcxAnalysisSpec *spec,
                                           ccx_int node_index, int dof,
                                           double value, CcxError *error)
{
    return analysis_spec_add_initial_condition(spec, node_index, dof, value, 1,
                                               error);
}

/*
 * 计算单元局部自由度对应的整体 6 自由度节点索引。
 * element：单元；global_dof：输出局部自由度到整体自由度的映射。
 */
void element_global_dofs(const CcxElement *element, ccx_int *global_dof)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int i;
    int j;

    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 6 + j;
        }
    }
}

/*
 * 由模型节点和截面构造当前实体单元的局部几何对象。
 * model：模型；element：实体单元；section：所属截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int build_solid_geometry(const CcxModel *model, const CcxElement *element,
                                const CcxSection *section,
                                CcxSolidGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double temperatures[CCX_MAX_ELEMENT_NODES];
    double nodal_thickness[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
        temperatures[i] = model->nodes[element->node_index[i]]
                              .initial_temperature;
    }
    status = ccx_solid_geometry_init(element->type,
                                     (const double (*)[3])coordinates,
                                     element->node_count, section->area,
                                     geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    if (section->nodal_thickness) {
        status = ccx_model_element_nodal_thickness(
            model, element, nodal_thickness, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_solid_geometry_set_nodal_thickness(
            geometry, nodal_thickness, element->node_count, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = ccx_solid_geometry_set_temperature(geometry, temperatures,
                                                element->node_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (section->orientation_index != CCX_INDEX_NONE) {
        double axes[9];
        double axis_origin[3];
        double axis_direction[3];
        int system = 1;

        status = ccx_model_orientation_definition_for_element(
            model, section->orientation_index, element->id, &system, axes,
            axis_origin, axis_direction, error);
        if (status != CCX_OK) {
            return status;
        }
        if (system == 2) {
            return ccx_solid_geometry_set_cylindrical_orientation(
                geometry, axis_origin, axis_direction, error);
        }
        return ccx_solid_geometry_set_orientation(geometry, axes, error);
    }
    return CCX_OK;
}

/*
 * 用节点总温度数组覆盖实体单元几何的节点温度。
 * model：模型；element：实体单元；total_temperature：长度 node_count 的节点总
 * 温度数组，传 NULL 时取模型节点的初始温度；geometry：目标几何；error：错误
 * 对象。返回值：成功返回 CCX_OK，节点温度无效返回相应错误码。
 */
int analysis_set_solid_temperature(const CcxModel *model,
                                          const CcxElement *element,
                                          const double *total_temperature,
                                          CcxSolidGeometry *geometry,
                                          CcxError *error)
{
    double temperatures[CCX_MAX_ELEMENT_NODES];
    int i;

    for (i = 0; i < element->node_count; ++i) {
        temperatures[i] =
            (total_temperature != NULL)
                ? total_temperature[element->node_index[i]]
                : model->nodes[element->node_index[i]].initial_temperature;
    }
    return ccx_solid_geometry_set_temperature(geometry, temperatures,
                                              element->node_count, error);
}

/*
 * 按单元平均温度解析非实体单元材料常值字段。
 * model：模型；element：单元；material：原始材料；total_temperature：长度
 * node_count 的节点总温度数组，传 NULL 时使用初始温度；resolved：输出只读浅
 * 拷贝；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料温度插值失败返回相应错误码。
 * 温度平均权重与单元热载荷一致：B32 按 (1,4,1)/6 加权，其余单元按节点算术
 * 平均；温度相关热膨胀系数转换为该平均温度区间上的 secant 等效系数，使既有
 * 温差热载荷接口可直接使用。
 */
int analysis_resolve_element_material(const CcxModel *model,
                                             const CcxElement *element,
                                             const CcxMaterial *material,
                                             const double *total_temperature,
                                             CcxMaterial *resolved,
                                             CcxError *error)
{
    double current_temperature = 0.0;
    double initial_temperature = 0.0;
    double delta;
    double weight;
    int i;
    int status;

    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        current_temperature +=
            weight *
            ((total_temperature != NULL)
                 ? total_temperature[element->node_index[i]]
                 : model->nodes[element->node_index[i]].initial_temperature);
        initial_temperature +=
            weight * model->nodes[element->node_index[i]].initial_temperature;
    }
    status = ccx_material_resolve_temperature(
        material, current_temperature, resolved, error);
    if (status != CCX_OK) {
        return status;
    }
    if (material->expansion_defined &&
        material->expansion_temperature_dependent) {
        double thermal_strain[6];

        status = ccx_elastic_thermal_strain_temperature(
            material, current_temperature, initial_temperature,
            thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        delta = current_temperature - initial_temperature;
        for (i = 0; i < 6; ++i) {
            resolved->expansion_vector[i] =
                (delta != 0.0) ? (thermal_strain[i] / delta)
                               : resolved->expansion_vector[i];
        }
        resolved->expansion = resolved->expansion_vector[0];
    }
    return CCX_OK;
}

/*
 * 由模型节点、梁截面和材料构造当前梁单元的几何对象。
 * model：模型；element：梁单元；section：梁截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int build_beam_geometry(const CcxModel *model, const CcxElement *element,
                               const CcxSection *section,
                               CcxBeamGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
    return ccx_beam_geometry(element->type,
                             (const double (*)[3])coordinates,
                             element->node_count, section->beam_axis,
                             geometry, error);
}

/*
 * 由模型节点、壳截面和节点总温度构造当前壳单元的几何对象。
 * model：模型；element：壳单元；section：壳截面；total_temperature：节点
 * 总温度数组，NULL 表示使用初始温度；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 复合壳按单元平均温度保存层材料解析温度；单层壳行为与既有构造一致。
 */
int build_shell_geometry_temperature(const CcxModel *model,
                                     const CcxElement *element,
                                     const CcxSection *section,
                                     const double *total_temperature,
                                     CcxShellGeometry *geometry,
                                     CcxError *error)
{
    return ccx_shell_geometry_build(model, element, section,
                                    total_temperature, geometry, error);
}

/*
 * 由模型节点和壳截面构造当前壳单元的几何对象，使用节点初始温度。
 * model：模型；element：壳单元；section：壳截面；geometry：输出几何；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int build_shell_geometry(const CcxModel *model, const CcxElement *element,
                                const CcxSection *section,
                                CcxShellGeometry *geometry, CcxError *error)
{
    return build_shell_geometry_temperature(model, element, section, NULL,
                                            geometry, error);
}

/*
 * 取当前单元节点整体坐标数组。
 * model：模型；element：单元；coordinates：输出坐标数组。
 */
void element_coordinates(const CcxModel *model, const CcxElement *element,
                                double coordinates[CCX_MAX_ELEMENT_NODES][3])
{
    int i;
    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
}

/*
 * 判断节点连接的几何类别，用于 MASS 点质量单元的活动自由度和离心轴约束。
 * model：模型；node_index：节点数组索引。
 * 返回值：位掩码，第 0 位表示连接平面实体（CPS/CPE），第 1 位表示连接
 * 轴对称实体（CAX），第 2 位表示连接三维实体、桁架、梁或壳。
 */
static int mass_node_geometry_class(const CcxModel *model,
                                    ccx_int node_index)
{
    int mask = 0;
    size_t i;
    int j;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        int contains = 0;

        if (element->removed) {
            continue;
        }
        for (j = 0; j < element->node_count; ++j) {
            if (element->node_index[j] == node_index) {
                contains = 1;
                break;
            }
        }
        if (!contains) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SOLID && info->dimension == 2) {
            if (ccx_element_type_is_axisymmetric(info->type)) {
                mask |= 2;
            } else {
                mask |= 1;
            }
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_TRUSS ||
                   info->category == CCX_CATEGORY_BEAM ||
                   info->category == CCX_CATEGORY_SHELL ||
                   info->category == CCX_CATEGORY_MEMBRANE) {
            mask |= 4;
        }
    }
    return mask;
}

/*
 * 校验模型在静力分析前的完整性，包括材料、截面、几何、载荷和连接定义。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型有效返回 CCX_OK，否则返回相应错误码。
 */
/*
 * 校验 Mohr-Coulomb 材料的硬化曲线与当前分析范围。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：无 Mohr-Coulomb 材料或组合合法返回 CCX_OK；硬化曲线缺失、
 * 温度相关材料、非单分析步小应变静力、温度载荷、SDV 输出、接触/绑定、
 * 预紧、刚性体/耦合组合或非三维实体单元返回相应错误码。
 */
static int analysis_validate_mohr_coulomb(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          CcxError *error)
{
    size_t i;
    int has_mohr = 0;
    int has_tied_interaction = 0;

    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (material->mohr_hardening_defined &&
            !material->mohr_coulomb_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*MOHR COULOMB HARDENING 缺少前置 *MOHR COULOMB：%s",
                          material->name);
            return error->code;
        }
        if (!material->mohr_coulomb_defined) {
            continue;
        }
        has_mohr = 1;
        if (!material->mohr_hardening_defined ||
            material->mohr_point_count <= 0 ||
            material->mohr_points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 材料缺少 *MOHR COULOMB HARDENING "
                          "曲线：%s", material->name);
            return error->code;
        }
        if (material->elastic_temperature_dependent ||
            material->expansion_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "Mohr-Coulomb 不支持温度相关 *ELASTIC 或 "
                          "*EXPANSION：%s", material->name);
            return error->code;
        }
    }
    if (!has_mohr) {
        return CCX_OK;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
            break;
        }
    }
    if (!spec->has_static || spec->has_dynamic || spec->has_frequency ||
        spec->has_buckle || spec->has_modal_dynamic ||
        spec->has_steady_state || spec->has_visco || spec->nlgeom ||
        spec->has_preload || spec->perturbation || spec->step_count > 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 仅支持单分析步小应变静力分析，不支持 "
                      "NLGEOM、*VISCO、动力、模态、屈曲、稳态、预载、扰动"
                      "或多分析步");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 不支持温度载荷或温度相关材料");
        return error->code;
    }
    if (spec->el_file_sdv) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 不支持 *EL FILE 的 SDV 输出");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        has_tied_interaction) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 不支持接触或绑定组合");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 不支持与 *PRE-TENSION SECTION 组合");
        return error->code;
    }
    if (model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 不支持与 *RIGID BODY、*COUPLING 或 "
                      "*DISTRIBUTING 组合");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        const CcxSection *section;
        const CcxMaterial *material;

        if (element->removed || element->section_index < 0 ||
            (size_t)element->section_index >= (size_t)model->section_count) {
            continue;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            (size_t)section->material_index >=
                (size_t)model->material_count) {
            continue;
        }
        material = &model->materials[section->material_index];
        if (!material->mohr_coulomb_defined) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "Mohr-Coulomb 仅支持三维实体单元 "
                          "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/"
                          "C3D20R：%" PRId64, element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 校验 GAPUNI 间隙单元及其 *STEP,NLGEOM 线弹性静力使用范围。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：无 GAP 或组合合法返回 CCX_OK；分析类型不支持、与其他非线性/
 * 接触/绑定/预紧/变换/温度/耦合组合，或 GAP 参数无效时返回相应错误码。
 */
static int analysis_validate_gap_model(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxError *error)
{
    size_t i;
    int has_gap = 0;
    int has_tied_interaction = 0;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            continue;
        }
        if (info->category == CCX_CATEGORY_GAP) {
            has_gap = 1;
        } else if (element->gap_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*GAP 定义只能赋予 GAPUNI 单元：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    if (!has_gap) {
        return CCX_OK;
    }
    if (!spec->has_static || !spec->nlgeom || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->has_preload || spec->perturbation ||
        spec->step_count > 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 仅支持单分析步 *STEP,NLGEOM 线弹性静力分析");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与材料非线性组合");
        return error->code;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
            break;
        }
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        has_tied_interaction) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与接触或绑定组合");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与 *PRE-TENSION SECTION 组合");
        return error->code;
    }
    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与 *TRANSFORM 组合");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与温度载荷组合");
        return error->code;
    }
    if (model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GAPUNI 不支持与 *RIGID BODY、*COUPLING 或 *DISTRIBUTING "
                      "组合");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        double norm_squared;
        int k;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_GAP) {
            continue;
        }
        if (!element->gap_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 单元缺少 *GAP 定义：%" PRId64, element->id);
            return error->code;
        }
        if (element->node_count != 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "GAPUNI 单元节点数量无效：%" PRId64, element->id);
            return error->code;
        }
        if (element->section_index != CCX_INDEX_NONE ||
            element->spring_defined || element->dashpot_defined ||
            element->mass_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "GAPUNI 单元不接受 *SOLID SECTION、*SPRING、"
                          "*DASHPOT 或 *MASS 定义：%" PRId64, element->id);
            return error->code;
        }
        if (!isfinite(element->gap_clearance)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 初始间隙无效：%" PRId64, element->id);
            return error->code;
        }
        norm_squared = 0.0;
        for (k = 0; k < 3; ++k) {
            if (!isfinite(element->gap_normal[k])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "GAPUNI 法向分量为非有限数：%" PRId64,
                              element->id);
                return error->code;
            }
            norm_squared += element->gap_normal[k] * element->gap_normal[k];
        }
        if (!(norm_squared > 0.0) || !isfinite(norm_squared)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 法向向量不能为零：%" PRId64, element->id);
            return error->code;
        }
        if (!(element->gap_stiffness > 0.0) ||
            !isfinite(element->gap_stiffness)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 弹簧常数必须为正的有限数：%" PRId64,
                          element->id);
            return error->code;
        }
        if (!(element->gap_infinity_force > 0.0) ||
            !isfinite(element->gap_infinity_force)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 大间隙极限力必须为正的有限数：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断材料是否是可供两步线性静力及 *CHANGE SOLID SECTION 使用的常值线弹性
 * 材料：必须已定义 *ELASTIC，且不含塑性、蠕变、超弹性、泡沫、Mohr-Coulomb、
 * Johnson-Cook、循环硬化或温度相关数据。
 * material：材料记录，允许为 NULL。
 * 返回值：符合常值线弹性返回 1，否则返回 0。
 */
static int material_is_constant_linear_elastic(const CcxMaterial *material)
{
    if (material == NULL || !material->elastic_defined) {
        return 0;
    }
    if (material->elastic_temperature_dependent ||
        material->plastic_temperature_dependent ||
        material->creep_temperature_dependent ||
        material->expansion_temperature_dependent ||
        material->density_temperature_dependent) {
        return 0;
    }
    if (material->plastic_defined || material->creep_defined ||
        material->hyperelastic_defined || material->hyperfoam_defined ||
        material->mohr_coulomb_defined || material->mohr_hardening_defined ||
        material->johnson_cook_defined || material->johnson_cook_rate_defined ||
        material->cyclic_point_count > 0 ||
        material->plastic_point_count > 0 ||
        material->creep_point_count > 0 ||
        material->mohr_point_count > 0) {
        return 0;
    }
    return 1;
}

/*
 * 校验一条 *CHANGE SOLID SECTION 请求引用的单元集合、三维实体单元和常值
 * 线弹性材料。
 * model：模型；change：修改请求；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int validate_solid_section_change_entry(
    const CcxModel *model, const CcxSolidSectionChange *change,
    CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    size_t k;

    if (change == NULL || change->elset[0] == '\0' ||
        change->material[0] == '\0') {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CHANGE SOLID SECTION 请求内容无效");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, change->elset);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CHANGE SOLID SECTION 引用了不存在或为空的单元集合：%s",
                      change->elset);
        return error->code;
    }
    material_index = ccx_model_find_material(model, change->material);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*CHANGE SOLID SECTION 引用了不存在的材料：%s",
                      change->material);
        return error->code;
    }
    if (!material_is_constant_linear_elastic(
            &model->materials[material_index])) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*CHANGE SOLID SECTION 只支持常值线弹性材料：%s",
                      change->material);
        return error->code;
    }
    for (k = 0; k < (size_t)model->element_sets[set_index].count; ++k) {
        ccx_int element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[k]);
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元集合引用了不存在的单元");
            return error->code;
        }
        element = &model->elements[element_index];
        info = ccx_element_type_info(element->type);
        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID || info->dimension != 3 ||
            ccx_element_type_is_axisymmetric(info->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*CHANGE SOLID SECTION 只支持三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 校验初始塑性应变（*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN 与
 * *INITIAL STRAIN INCREASE）的分析、模型与组合边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型未定义初始塑性应变或组合合法返回 CCX_OK，否则返回未支持
 * 分析类型、非三维实体、非线性材料、接触/绑定、预紧、变换、刚性体、耦合、
 * 振幅、温度载荷或非法记录位置的明确错误码。
 */
int ccx_analysis_validate_initial_plastic_strain(
    const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error)
{
    size_t i;
    int has_tied_interaction = 0;
    int has_initial;

    if (model == NULL || spec == NULL) {
        return CCX_OK;
    }
    has_initial = model->initial_plastic_strain_defined ||
                  model->initial_plastic_strain_count > 0 ||
                  spec->initial_strain_increase_count > 0;
    if (!has_initial) {
        return CCX_OK;
    }
    if (!spec->has_static || spec->nlgeom || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->perturbation || spec->dynamic_explicit) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变仅支持单步或两步线性静力分析，不支持"
                      " NLGEOM、*VISCO、动力、模态、屈曲、稳态或扰动分析");
        return error->code;
    }
    if (spec->has_preload && !spec->preload_from_static) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变不支持静力预载组合");
        return error->code;
    }
    if (spec->step_count > 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变仅支持单分析步或两步线性静力");
        return error->code;
    }
    if (spec->initial_strain_increase_count > 0 &&
        (!spec->static_two_step || spec->step_count != 2 ||
         !spec->preload_from_static ||
         !model->initial_plastic_strain_defined ||
         model->initial_plastic_strain_count <= 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*INITIAL STRAIN INCREASE 仅支持位于定义了 "
                      "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN 的第二线性静力"
                      "分析步");
        return error->code;
    }
    if (spec->temperature_count > 0 || spec->preload_temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变不支持温度载荷");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变不支持材料非线性或非线性弹簧");
        return error->code;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
        }
    }
    if (model->amplitude_count > 0 || model->contact_pair_count > 0 ||
        model->tie_count > 0 || has_tied_interaction ||
        model->interaction_count > 0 ||
        ccx_model_has_transforms(model) || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始塑性应变不支持接触、绑定、预紧、*TRANSFORM、"
                      "*RIGID BODY、耦合、分布耦合或 *AMPLITUDE");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (!material_is_constant_linear_elastic(&model->materials[i])) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始塑性应变只支持常值线弹性材料：%s",
                          model->materials[i].name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            !ccx_model_solid_supports_initial_plastic_strain(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始塑性应变只支持三维实体模型"
                          "（C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R）："
                          "单元 %" PRId64,
                          element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->initial_plastic_strain_count; ++i) {
        const CcxInitialPlasticStrain *entry =
            &model->initial_plastic_strains[i];
        int k;
        int status = ccx_model_initial_plastic_strain_location(
            model, entry->element_index, entry->integration_point, error);

        if (status != CCX_OK) {
            return status;
        }
        for (k = 0; k < 6; ++k) {
            if (!isfinite(entry->values[k])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "初始塑性应变分量必须为有限数");
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)spec->initial_strain_increase_count; ++i) {
        const CcxInitialStrainIncrease *entry =
            &spec->initial_strain_increases[i];
        int k;
        int status = ccx_model_initial_plastic_strain_location(
            model, entry->element_index, entry->integration_point, error);

        if (status != CCX_OK) {
            return status;
        }
        for (k = 0; k < 6; ++k) {
            if (!isfinite(entry->values[k])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*INITIAL STRAIN INCREASE 分量必须为有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验初始残余应力（*INITIAL CONDITIONS,TYPE=STRESS）的分析、模型与组合
 * 边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型未定义初始应力或组合合法返回 CCX_OK，否则返回未支持分析
 * 类型、非单步线性静力、与初始塑性应变组合、材料非线性、非三维实体、
 * 接触/绑定、预紧、变换、刚性体、耦合、振幅、温度载荷或非法记录位置的
 * 明确错误码。
 */
int ccx_analysis_validate_initial_stress(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxError *error)
{
    size_t i;
    int has_tied_interaction = 0;
    int has_initial;

    if (model == NULL || spec == NULL) {
        return CCX_OK;
    }
    has_initial = model->initial_stress_defined ||
                  model->initial_stress_count > 0;
    if (!has_initial) {
        return CCX_OK;
    }
    if (model->initial_plastic_strain_defined ||
        model->initial_plastic_strain_count > 0 ||
        spec->initial_strain_increase_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力不支持与初始塑性应变或 *INITIAL STRAIN "
                      "INCREASE 组合");
        return error->code;
    }
    if (!spec->has_static || spec->nlgeom || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state ||
        spec->has_visco || spec->perturbation || spec->dynamic_explicit ||
        spec->has_heat || spec->step_count != 1 || spec->static_two_step ||
        spec->has_preload) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力仅支持单分析步三维实体线弹性静力分析，不支持"
                      " NLGEOM、两步/多步、预紧、动力、模态、屈曲、稳态、"
                      "热或扰动分析");
        return error->code;
    }
    if (spec->temperature_count > 0 || spec->preload_temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力不支持温度载荷");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力不支持材料非线性或非线性弹簧");
        return error->code;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
        }
    }
    if (model->amplitude_count > 0 || model->contact_pair_count > 0 ||
        model->tie_count > 0 || has_tied_interaction ||
        model->interaction_count > 0 ||
        ccx_model_has_transforms(model) || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力不支持接触、绑定、预紧、*TRANSFORM、"
                      "*RIGID BODY、耦合、分布耦合或 *AMPLITUDE");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material_is_constant_linear_elastic(material) ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始应力只支持常值各向同性线弹性材料：%s",
                          material->name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            !ccx_model_solid_supports_initial_stress(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始应力只支持三维实体模型"
                          "（C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/"
                          "C3D20R）：单元 %" PRId64,
                          element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->initial_stress_count; ++i) {
        const CcxInitialStress *entry = &model->initial_stresses[i];
        int k;
        int status = ccx_model_initial_stress_location(
            model, entry->element_index, entry->integration_point, error);

        if (status != CCX_OK) {
            return status;
        }
        for (k = 0; k < 6; ++k) {
            if (!isfinite(entry->values[k])) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "初始应力分量必须为有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 校验两步线性静力语义：第一分析步必须是线性静力预载快照，模型不含几何/
 * 材料/接触非线性、温度载荷、特殊约束、间隙、预紧或耦合，并校验全部
 * *CHANGE SOLID SECTION 请求。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：支持返回 CCX_OK，否则返回明确错误码。
 */
static int validate_two_static_sequence(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        CcxError *error)
{
    size_t i;

    if (!spec->static_two_step || spec->step_count != 2 ||
        !spec->has_static || !spec->has_preload ||
        !spec->preload_from_static) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "两步线性静力序列状态无效");
        return error->code;
    }
    if (spec->nlgeom || spec->preload_nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "第二分析步不支持几何非线性");
        return error->code;
    }
    if (model->initial_stress_defined ||
        model->initial_stress_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力仅支持单分析步线性静力，不支持两步线性静力");
        return error->code;
    }
    if (spec->perturbation || spec->has_visco || spec->has_dynamic ||
        spec->has_frequency || spec->has_buckle ||
        spec->has_modal_dynamic || spec->has_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "第二分析步不支持扰动、黏塑性、动力、模态或屈曲分析");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model) ||
        ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "两步线性静力不支持材料非线性或非线性弹簧");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (!material_is_constant_linear_elastic(&model->materials[i])) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "两步线性静力只支持常值线弹性材料：%s",
                          model->materials[i].name);
            return error->code;
        }
    }
    if (model->amplitude_count > 0 || model->contact_pair_count > 0 ||
        model->tie_count > 0 || spec->section_print_count > 0 ||
        ccx_model_has_transforms(model) || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "两步线性静力不支持振幅、接触/绑定、*SECTION PRINT、"
                      "*TRANSFORM、*RIGID BODY、*COUPLING、分布耦合或预紧");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);

        if (element->removed) {
            continue;
        }
        if ((info != NULL && info->category == CCX_CATEGORY_GAP) ||
            element->gap_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "两步线性静力不支持 GAPUNI 间隙单元");
            return error->code;
        }
    }
    if (spec->preload_temperature_count > 0 || spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "两步线性静力不支持温度载荷");
        return error->code;
    }
    if (spec->el_file_section_forces || spec->el_file_sdv) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "两步线性静力不支持 SECTION FORCES 或 SDV 输出");
        return error->code;
    }
    if (spec->preload_load_count > 0 && spec->preload_loads == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "第一静力步集中力快照为空");
        return error->code;
    }
    if (spec->preload_dload_count > 0 && spec->preload_dloads == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "第一静力步分布载荷快照为空");
        return error->code;
    }
    if (spec->initial_strain_increase_count > 0) {
        if (!model->initial_plastic_strain_defined ||
            model->initial_plastic_strain_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*INITIAL STRAIN INCREASE 需要前置 "
                          "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN");
            return error->code;
        }
        for (i = 0; i < (size_t)spec->initial_strain_increase_count; ++i) {
            const CcxInitialStrainIncrease *entry =
                &spec->initial_strain_increases[i];
            int k;
            int status = ccx_model_initial_plastic_strain_location(
                model, entry->element_index, entry->integration_point,
                error);

            if (status != CCX_OK) {
                return status;
            }
            for (k = 0; k < 6; ++k) {
                if (!isfinite(entry->values[k])) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "*INITIAL STRAIN INCREASE 分量必须为有限数");
                    return error->code;
                }
            }
        }
    }
    for (i = 0; i < (size_t)spec->solid_section_change_count; ++i) {
        int status = validate_solid_section_change_entry(
            model, &spec->solid_section_changes[i], error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 扩展修改后模型的截面副本容量。
 * sections：截面副本数组地址；capacity：容量地址；needed：所需条目数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int reserve_section_copy(CcxSection **sections, size_t *capacity,
                                size_t needed, CcxError *error)
{
    CcxSection *new_sections;
    size_t new_capacity;

    if (needed <= *capacity) {
        return CCX_OK;
    }
    new_capacity = (*capacity == 0) ? 8 : *capacity;
    while (new_capacity < needed) {
        if (new_capacity > SIZE_MAX / 2) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "截面副本数量过多");
            return error->code;
        }
        new_capacity *= 2;
    }
    if (new_capacity > SIZE_MAX / sizeof(*new_sections)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "截面副本数量过多");
        return error->code;
    }
    new_sections = (CcxSection *)realloc(
        *sections, new_capacity * sizeof(*new_sections));
    if (new_sections == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配截面副本失败");
        return error->code;
    }
    *sections = new_sections;
    *capacity = new_capacity;
    return CCX_OK;
}

/*
 * 为第二静力步构造带材料修改的模型副本：深拷贝单元数组和截面数组，
 * 对每个被 *CHANGE SOLID SECTION 修改的单元复制其原截面并写入新材料；
 * 多个卡片按输入顺序生效，后定义覆盖前定义，原模型保持不变。
 * model：原模型；spec：分析请求；changed：输出模型副本；allocated_elements、
 * allocated_sections：输出供调用方释放的单元与截面数组；error：错误对象。
 * 返回值：成功返回 CCX_OK；请求无效或内存不足返回相应错误码。
 */
static int build_changed_two_step_model(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        CcxModel *changed,
                                        CcxElement **allocated_elements,
                                        CcxSection **allocated_sections,
                                        CcxInitialPlasticStrain **allocated_strains,
                                        CcxError *error)
{
    CcxElement *elements = NULL;
    CcxSection *sections = NULL;
    CcxInitialPlasticStrain *strains = NULL;
    ccx_int strain_count = 0;
    ccx_int *clone_of = NULL;
    size_t section_capacity = 0;
    ccx_int section_count = 0;
    ccx_int change_index;
    size_t i;
    int status;

    *allocated_elements = NULL;
    *allocated_sections = NULL;
    *allocated_strains = NULL;
    if (model->element_count > 0) {
        elements = (CcxElement *)malloc(
            (size_t)model->element_count * sizeof(*elements));
        if (elements == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配单元副本失败");
            return error->code;
        }
        memcpy(elements, model->elements,
               (size_t)model->element_count * sizeof(*elements));
    }
    if (model->section_count > 0) {
        status = reserve_section_copy(&sections, &section_capacity,
                                      (size_t)model->section_count, error);
        if (status != CCX_OK) {
            free(elements);
            return status;
        }
        memcpy(sections, model->sections,
               (size_t)model->section_count * sizeof(*sections));
        section_count = model->section_count;
    }
    if (model->element_count > 0) {
        clone_of = (ccx_int *)malloc(
            (size_t)model->element_count * sizeof(*clone_of));
        if (clone_of == NULL) {
            free(elements);
            free(sections);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配单元截面映射失败");
            return error->code;
        }
        for (i = 0; i < (size_t)model->element_count; ++i) {
            clone_of[i] = CCX_INDEX_NONE;
        }
    }
    for (change_index = 0;
         change_index < spec->solid_section_change_count; ++change_index) {
        const CcxSolidSectionChange *change =
            &spec->solid_section_changes[change_index];
        ccx_int set_index =
            ccx_model_find_element_set(model, change->elset);
        ccx_int material_index =
            ccx_model_find_material(model, change->material);
        size_t k;

        if (set_index == CCX_INDEX_NONE ||
            model->element_sets[set_index].count <= 0 ||
            material_index == CCX_INDEX_NONE) {
            free(elements);
            free(sections);
            free(clone_of);
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*CHANGE SOLID SECTION 引用了无效集合或材料");
            return error->code;
        }
        for (k = 0; k < (size_t)model->element_sets[set_index].count; ++k) {
            ccx_int element_index = ccx_model_find_element(
                model, model->element_sets[set_index].ids[k]);

            if (element_index == CCX_INDEX_NONE) {
                free(elements);
                free(sections);
                free(clone_of);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "单元集合引用了不存在的单元");
                return error->code;
            }
            if (clone_of[element_index] == CCX_INDEX_NONE) {
                ccx_int source_index = elements[element_index].section_index;
                CcxSection clone;

                if (source_index < 0 ||
                    source_index >= section_count) {
                    free(elements);
                    free(sections);
                    free(clone_of);
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "待修改材料单元缺少有效截面");
                    return error->code;
                }
                status = reserve_section_copy(
                    &sections, &section_capacity,
                    (size_t)section_count + 1, error);
                if (status != CCX_OK) {
                    free(elements);
                    free(sections);
                    free(clone_of);
                    return status;
                }
                clone = sections[source_index];
                clone.material_index = material_index;
                clone.layers = NULL;
                clone.layer_count = 0;
                clone.composite = 0;
                sections[section_count] = clone;
                clone_of[element_index] = section_count;
                elements[element_index].section_index = section_count;
                ++section_count;
            } else {
                sections[clone_of[element_index]].material_index =
                    material_index;
            }
        }
    }
    free(clone_of);
    {
        size_t base_count =
            (size_t)model->initial_plastic_strain_count;
        size_t increase_count =
            (size_t)spec->initial_strain_increase_count;
        size_t strain_capacity = base_count + increase_count;
        ccx_int increase_index;

        if (strain_capacity > 0) {
            if (strain_capacity >
                SIZE_MAX / sizeof(*strains)) {
                free(elements);
                free(sections);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "初始塑性应变记录数量过多");
                return error->code;
            }
            strains = (CcxInitialPlasticStrain *)malloc(
                strain_capacity * sizeof(*strains));
            if (strains == NULL) {
                free(elements);
                free(sections);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配第二静力步初始塑性应变副本失败");
                return error->code;
            }
            if (base_count > 0) {
                memcpy(strains, model->initial_plastic_strains,
                       base_count * sizeof(*strains));
            }
            strain_count = (ccx_int)base_count;
        }
        for (increase_index = 0;
             increase_index < spec->initial_strain_increase_count;
             ++increase_index) {
            const CcxInitialStrainIncrease *increase =
                &spec->initial_strain_increases[increase_index];
            ccx_int found = CCX_INDEX_NONE;
            ccx_int k;

            for (k = 0; k < strain_count; ++k) {
                if (strains[k].element_index ==
                        increase->element_index &&
                    strains[k].integration_point ==
                        increase->integration_point) {
                    found = k;
                    break;
                }
            }
            if (found != CCX_INDEX_NONE) {
                int component;

                for (component = 0; component < 6; ++component) {
                    strains[found].values[component] +=
                        increase->values[component];
                }
            } else {
                strains[strain_count].element_index =
                    increase->element_index;
                strains[strain_count].integration_point =
                    increase->integration_point;
                memcpy(strains[strain_count].values,
                       increase->values, 6 * sizeof(double));
                ++strain_count;
            }
        }
    }
    memset(changed, 0, sizeof(*changed));
    *changed = *model;
    changed->elements = elements;
    changed->element_count = model->element_count;
    changed->element_capacity = (size_t)model->element_count;
    changed->sections = sections;
    changed->section_count = section_count;
    changed->section_capacity = section_capacity;
    changed->initial_plastic_strains = strains;
    changed->initial_plastic_strain_count = strain_count;
    changed->initial_plastic_strain_capacity = (size_t)strain_count;
    if (spec->initial_strain_increase_count > 0) {
        changed->initial_plastic_strain_defined = 1;
    }
    *allocated_elements = elements;
    *allocated_sections = sections;
    *allocated_strains = strains;
    return CCX_OK;
}

/*
 * 求解两步线性静力序列：第一步使用预载快照的载荷、分布载荷、约束、方程和
 * 温度，保持原模型材料；第二步使用合并后的载荷/约束模型与按顺序应用
 * *CHANGE SOLID SECTION 后的截面材料。两套结果分别写入 first 与 second，
 * 两步之间不共享会相互覆盖的结果数组。
 * model：解析后的模型；spec：两步分析请求；first、second：输出结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analyze_static_two_step(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxStaticResult *first,
                                CcxStaticResult *second,
                                CcxError *error)
{
    CcxModel first_model;
    CcxAnalysisSpec first_spec;
    CcxModel second_model;
    CcxAnalysisSpec second_spec;
    CcxElement *allocated_elements = NULL;
    CcxSection *allocated_sections = NULL;
    CcxInitialPlasticStrain *allocated_strains = NULL;
    int status;

    if (model == NULL || spec == NULL || first == NULL || second == NULL ||
        error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "两步线性静力求解参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    status = validate_two_static_sequence(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    first_model = *model;
    first_model.loads = spec->preload_loads;
    first_model.load_count = spec->preload_load_count;
    first_model.load_capacity =
        (spec->preload_load_count > 0)
            ? (size_t)spec->preload_load_count
            : 0;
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
    first_spec.preload_from_static = 0;
    first_spec.step_count = 1;
    first_spec.output_step_number = 1;
    first_spec.initial_strain_increase_count = 0;
    first_spec.temperatures = spec->preload_temperatures;
    first_spec.temperature_count = spec->preload_temperature_count;
    first_spec.temperature_capacity = spec->preload_temperature_capacity;
    status = ccx_analyze_static(&first_model, &first_spec, first, error);
    if (status != CCX_OK) {
        return status;
    }
    status = build_changed_two_step_model(
        model, spec, &second_model, &allocated_elements,
        &allocated_sections, &allocated_strains, error);
    if (status != CCX_OK) {
        return status;
    }
    second_spec = *spec;
    second_spec.has_preload = 0;
    second_spec.static_two_step = 0;
    second_spec.preload_from_static = 0;
    second_spec.output_step_number = 2;
    second_spec.initial_strain_increase_count = 0;
    status = ccx_analyze_static(&second_model, &second_spec, second, error);
    free(allocated_elements);
    free(allocated_sections);
    free(allocated_strains);
    return status;
}

/*
 * 校验 *DLOAD,NEWTON 单元间引力载荷的模型与分析组合边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型无 NEWTON 载荷或组合合法返回 CCX_OK；未定义正引力常数、
 * 非单分析步隐式线性线性动力、存在接触/绑定/预紧/刚性体/耦合/变换、
 * 目标非三维实体或密度无效、源密度温度相关、C3D8I 或重复目标返回相应
 * 错误码。非实体单元不参与引力源，密度缺失或非正的实体源质量按零贡献。
 */
int ccx_analysis_validate_newton(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error)
{
    size_t i;
    size_t j;
    int has_newton = 0;
    int has_tied_interaction = 0;

    if (model == NULL || spec == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "NEWTON 校验参数为空");
        return error->code;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].kind == CCX_DLOAD_NEWTON) {
            has_newton = 1;
            break;
        }
    }
    if (!has_newton) {
        return CCX_OK;
    }
    if (!model->newton_gravity_defined ||
        !isfinite(model->newton_gravity) ||
        !(model->newton_gravity > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "NEWTON 载荷需要 *PHYSICAL CONSTANTS 定义正的 "
                      "NEWTON GRAVITY");
        return error->code;
    }
    if (!spec->has_dynamic || spec->nlgeom || spec->dynamic_explicit ||
        spec->has_static || spec->has_visco || spec->has_frequency ||
        spec->has_buckle || spec->has_modal_dynamic ||
        spec->has_steady_state || spec->has_preload || spec->perturbation ||
        spec->step_count != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NEWTON 载荷仅支持单分析步隐式线性 *DYNAMIC");
        return error->code;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
            break;
        }
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        has_tied_interaction || model->pretension.defined ||
        model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NEWTON 载荷暂不支持与接触、绑定、预紧、刚性体、耦合或 "
                      "*TRANSFORM 组合");
        return error->code;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxElement *element;
        const CcxElementTypeInfo *info;
        const CcxSection *section;
        const CcxMaterial *material;

        if (dload->kind != CCX_DLOAD_NEWTON) {
            continue;
        }
        if (dload->element_index < 0 ||
            dload->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 载荷目标单元索引无效");
            return error->code;
        }
        if (dload->amplitude_index >= 0 || dload->load_case != 1) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 载荷不支持振幅或非实部载荷工况");
            return error->code;
        }
        element = &model->elements[dload->element_index];
        info = ccx_element_type_info(element->type);
        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID || info->dimension != 3 ||
            element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 载荷只支持活动三维实体单元 "
                          "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R");
            return error->code;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 目标单元缺少截面：%" PRId64, element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 目标单元截面引用了不存在的材料");
            return error->code;
        }
        material = &model->materials[section->material_index];
        if (material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 目标单元暂不支持温度相关 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "NEWTON 目标单元需要材料定义正的 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        for (j = 0; j < i; ++j) {
            if (model->dloads[j].kind == CCX_DLOAD_NEWTON &&
                model->dloads[j].element_index == dload->element_index) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "同一单元不能定义多个 NEWTON 载荷：%" PRId64,
                              element->id);
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        const CcxSection *section;
        const CcxMaterial *material;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            continue;
        }
        if (element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 载荷暂不支持 C3D8I 不协调模式实体单元");
            return error->code;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源实体单元缺少截面：%" PRId64,
                          element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源实体单元截面引用了不存在的材料");
            return error->code;
        }
        material = &model->materials[section->material_index];
        if (material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 引力源暂不支持温度相关 *DENSITY：%s",
                          material->name);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断单元类型是否属于本阶段 NLGEOM 刚性体支持的三维实体单元。
 * type：单元类型编号。
 * 返回值：属于 C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R 返回 1，
 * 其余类型（含 C3D8I）返回 0。
 */
static int analysis_rigid_nlgeom_solid_type(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 校验 *STEP,NLGEOM 下 *RIGID BODY 有限转动约束的支持范围与组合限制。
 * model：模型；spec：分析请求；error：错误对象。仅当启用 NLGEOM 且模型含
 * 刚性体时执行限制检查：要求单分析步线弹性静力、单个刚性体、全部三维实体
 * 从节点、常值各向同性线弹性材料、无接触/绑定、预紧、变换、耦合、温度、
 * 多步/预载、动力/模态/屈曲/稳态组合；并检查 REF/ROT 节点不同、从节点
 * 连接三维实体且模型中不存在刚性体方程以外的多点约束。
 * 返回值：合法返回 CCX_OK；任何不支持组合返回 CCX_ERR_UNSUPPORTED 并写入
 * 明确错误信息，结构记录或引用的索引无效返回相应错误码。
 */
int ccx_analysis_validate_rigid_nlgeom(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxError *error)
{
    size_t i;
    ccx_int expected_equations = 0;
    int has_tied_interaction = 0;
    int status;

    if (model == NULL || spec == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "NLGEOM 刚性体校验参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (model->rigid_body_count <= 0 || !spec->nlgeom) {
        return CCX_OK;
    }
    status = ccx_model_validate_rigid_bodies(model, error);
    if (status != CCX_OK) {
        return status;
    }
    if (model->rigid_body_count != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体暂不支持多个 *RIGID BODY 定义");
        return error->code;
    }
    {
        const CcxRigidBody *body = &model->rigid_bodies[0];

        if (body->ref_node_index == body->rot_node_index) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NLGEOM 刚性体的 REF NODE 与 ROT NODE 不能为同一节点");
            return error->code;
        }
    }
    if (!spec->has_static || spec->has_dynamic || spec->has_frequency ||
        spec->has_buckle || spec->has_modal_dynamic ||
        spec->has_steady_state || spec->has_visco || spec->perturbation ||
        spec->has_preload || spec->step_count > 1 ||
        spec->static_two_step || spec->dynamic_explicit) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体仅支持单分析步线弹性静力，不支持动力、"
                      "模态、屈曲、稳态、黏塑性、预载、扰动或多分析步");
        return error->code;
    }
    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持与 *TRANSFORM 组合");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体仅支持常值线弹性材料，不支持材料非线性");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (model->materials[i].elastic_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NLGEOM 刚性体仅支持常值线弹性材料：%s",
                          model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].elastic_type != CCX_ELASTIC_ISOTROPIC) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NLGEOM 刚性体仅支持各向同性线弹性材料：%s",
                          model->materials[i].name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
            break;
        }
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        has_tied_interaction) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持接触或绑定组合");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持与 *PRE-TENSION SECTION 组合");
        return error->code;
    }
    if (model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持与 *COUPLING 或 *DISTRIBUTING 组合");
        return error->code;
    }
    if (spec->temperature_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持温度载荷");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NLGEOM 刚性体模型单元类型无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NLGEOM 刚性体仅支持三维实体单元模型：单元 %" PRId64
                          "（%s）",
                          element->id, info->name);
            return error->code;
        }
        if (!analysis_rigid_nlgeom_solid_type(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NLGEOM 刚性体仅支持 C3D4/C3D6/C3D8/C3D8R/C3D10/"
                          "C3D15/C3D20/C3D20R 三维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    {
        const CcxRigidBody *body = &model->rigid_bodies[0];
        ccx_int n;

        expected_equations = body->node_count * 3;
        for (n = 0; n < body->node_count; ++n) {
            ccx_int node = body->node_indices[n];
            int connected = 0;

            for (i = 0; i < (size_t)model->element_count; ++i) {
                const CcxElement *element = &model->elements[i];
                int j;

                if (element->removed) {
                    continue;
                }
                for (j = 0; j < element->node_count; ++j) {
                    if (element->node_index[j] == node) {
                        connected = 1;
                        break;
                    }
                }
                if (connected) {
                    break;
                }
            }
            if (!connected) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "NLGEOM 刚性体从节点 %" PRId64
                              " 未连接三维实体单元",
                              model->nodes[node].id);
                return error->code;
            }
        }
    }
    if (model->equation_count != expected_equations) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NLGEOM 刚性体不支持与其他多点约束或耦合组合");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 校验 *MPC 几何约束（BEAM、STRAIGHT、PLANE、MEANROT）的适用范围与
 * 组合限制。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：无几何 MPC 或合法返回 CCX_OK；分析类型、单元、材料、载荷或
 * 其他约束组合不支持以及几何 MPC 结构无效返回相应错误码。
 */
int ccx_analysis_validate_mpc(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxError *error)
{
    size_t i;
    size_t j;
    int has_tied_interaction = 0;
    int meanrot_count = 0;
    int other_mpc_count = 0;
    int dist_count = 0;
    int two_step_nlgeom_ok;

    if (model == NULL || spec == NULL || error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MPC 几何约束校验参数为空");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    if (model->mpc_definition_count <= 0) {
        return CCX_OK;
    }
    for (i = 0; i < (size_t)model->mpc_definition_count; ++i) {
        int kind = model->mpc_definitions[i].kind;

        if (kind == CCX_MPC_CONSTRAINT_MEANROT) {
            ++meanrot_count;
        } else if (kind >= CCX_MPC_CONSTRAINT_BEAM &&
                   kind <= CCX_MPC_CONSTRAINT_PLANE) {
            ++other_mpc_count;
        } else if (kind == CCX_MPC_CONSTRAINT_DIST) {
            ++dist_count;
        }
    }
    if (dist_count > 0) {
        if (dist_count != 1) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "DIST *MPC 仅支持单一定义");
            return error->code;
        }
        if (meanrot_count > 0 || other_mpc_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "DIST *MPC 不支持与 BEAM/STRAIGHT/PLANE/MEANROT "
                          "或其他 *MPC 组合");
            return error->code;
        }
    }
    if (meanrot_count > 0) {
        if (meanrot_count != 1) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MEANROT *MPC 目前仅支持单一定义");
            return error->code;
        }
        if (other_mpc_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MEANROT *MPC 不支持与 BEAM/STRAIGHT/PLANE "
                          "或其他多点约束组合");
            return error->code;
        }
    }
    two_step_nlgeom_ok = (dist_count > 0 && spec->static_two_step_nlgeom &&
                          spec->step_count == 2 && spec->has_preload &&
                          spec->preload_from_static && spec->nlgeom) ? 1 : 0;
    if (!spec->has_static || spec->has_dynamic || spec->has_frequency ||
        spec->has_buckle || spec->has_modal_dynamic ||
        spec->has_steady_state || spec->has_visco || spec->has_heat ||
        spec->perturbation || spec->static_two_step ||
        spec->dynamic_explicit || spec->step_count > 2 ||
        ((spec->has_preload || spec->step_count != 1) &&
         !two_step_nlgeom_ok)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何 *MPC 仅支持单分析步静态或 NLGEOM "
                      "静力分析，不支持动力、模态、屈曲、稳态、热、"
                      "*STEP,PERTURBATION 扰动、预载或多分析步");
        return error->code;
    }
    if (!spec->nlgeom && ccx_model_mpc_requires_nlgeom(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "BEAM/STRAIGHT/PLANE *MPC 需要几何非线性 NLGEOM 路径");
        return error->code;
    }
    if (spec->temperature_count > 0 || model->amplitude_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何 *MPC 不支持温度载荷或 *AMPLITUDE");
        return error->code;
    }
    for (i = 0; i < (size_t)model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            has_tied_interaction = 1;
        }
    }
    if (model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined ||
        ccx_model_has_transforms(model) ||
        model->contact_pair_count > 0 || model->tie_count > 0 ||
        has_tied_interaction) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "几何 *MPC 不支持与 *RIGID BODY、"
                      "*COUPLING、*DISTRIBUTING、*PRE-TENSION SECTION、"
                      "*TRANSFORM、接触或绑定组合");
        return error->code;
    }
    if ((meanrot_count > 0 || dist_count > 0) &&
        model->equation_count != 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "MEANROT/DIST *MPC 需要且只能生成一个约束方程");
        return error->code;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        ccx_int dep_node;
        int dep_dof;

        if (equation->mpc_kind == CCX_MPC_CONSTRAINT_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何 *MPC 不支持与用户 *EQUATION "
                          "或其他多点约束组合");
            return error->code;
        }
        if (meanrot_count > 0) {
            if (equation->mpc_kind != CCX_MPC_CONSTRAINT_MEANROT) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "MEANROT *MPC 方程类型无效");
                return error->code;
            }
        } else if (dist_count > 0) {
            if (equation->mpc_kind != CCX_MPC_CONSTRAINT_DIST) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "DIST *MPC 方程类型无效");
                return error->code;
            }
        } else if (equation->mpc_kind < CCX_MPC_CONSTRAINT_BEAM ||
                   equation->mpc_kind > CCX_MPC_CONSTRAINT_PLANE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "几何 *MPC 方程类型无效");
            return error->code;
        }
        if (equation->terms == NULL || equation->term_count < 2 ||
            equation->mpc_group < 0 ||
            equation->mpc_group >= model->mpc_definition_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "几何 *MPC 方程结构或约束定义索引无效");
            return error->code;
        }
        dep_node = equation->terms[0].node_index;
        dep_dof = equation->terms[0].dof;
        if (dep_node < 0 || dep_node >= model->node_count ||
            dep_dof < 1 || dep_dof > 3 ||
            !isfinite(equation->terms[0].coefficient) ||
            equation->terms[0].coefficient == 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "几何 *MPC 依赖节点、平移自由度或系数无效");
            return error->code;
        }
        if (meanrot_count > 0) {
            const CcxMpcDefinition *definition =
                &model->mpc_definitions[equation->mpc_group];
            int in_cloud = 0;

            for (j = 0; j < (size_t)definition->node_count; ++j) {
                if (definition->node_indices != NULL &&
                    definition->node_indices[j] == dep_node) {
                    in_cloud = 1;
                    break;
                }
            }
            if (!in_cloud) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "MEANROT *MPC 依赖自由度必须位于节点云中");
                return error->code;
            }
        }
        for (j = 0; j < (size_t)model->constraint_count; ++j) {
            const CcxConstraint *constraint = &model->constraints[j];

            if (constraint->node_index == dep_node &&
                (constraint->dof_mask &
                 (1U << (unsigned int)(dep_dof - 1))) != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "几何 *MPC 依赖自由度同时被 *BOUNDARY 固定："
                              "节点 %" PRId64 " 自由度 %d",
                              model->nodes[dep_node].id, dep_dof);
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->mpc_definition_count; ++i) {
        const CcxMpcDefinition *definition = &model->mpc_definitions[i];

        if (definition->kind == CCX_MPC_CONSTRAINT_MEANROT) {
            double ax[3];
            double norm;

            if (definition->node_indices == NULL ||
                definition->node_count <= 0 ||
                definition->axis_node_index < 0 ||
                definition->axis_node_index >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "MEANROT *MPC 约束定义结构无效");
                return error->code;
            }
            for (j = 0; j < (size_t)definition->node_count; ++j) {
                ccx_int node = definition->node_indices[j];
                size_t k;

                if (node < 0 || node >= model->node_count ||
                    node == definition->axis_node_index) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "MEANROT *MPC 节点云节点或转轴节点无效");
                    return error->code;
                }
                for (k = 0; k < j; ++k) {
                    if (definition->node_indices[k] == node) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "MEANROT *MPC 节点云存在重复节点");
                        return error->code;
                    }
                }
            }
            for (j = 0; j < 3; ++j) {
                ax[j] = model->nodes[definition->axis_node_index].xyz[j];
            }
            norm = sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
            if (!(norm >= 1.0e-10)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "MEANROT *MPC 转轴向量长度为零或退化");
                return error->code;
            }
            continue;
        }
        if (definition->kind == CCX_MPC_CONSTRAINT_DIST) {
            ccx_int node_a;
            ccx_int node_b;
            ccx_int node_c;

            if (definition->node_indices == NULL ||
                definition->node_count != 3 ||
                definition->axis_node_index < 0 ||
                definition->axis_node_index >= model->node_count ||
                definition->jmax < 0 || definition->jmax > 2 ||
                !(definition->reference_length > 0.0) ||
                !isfinite(definition->reference_length)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "DIST *MPC 约束定义结构无效");
                return error->code;
            }
            node_a = definition->node_indices[0];
            node_b = definition->node_indices[1];
            node_c = definition->node_indices[2];
            if (node_a < 0 || node_a >= model->node_count ||
                node_b < 0 || node_b >= model->node_count ||
                node_c < 0 || node_c >= model->node_count ||
                node_a == node_b || node_c == node_a || node_c == node_b ||
                node_c != definition->axis_node_index) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "DIST *MPC 节点或虚拟节点 C 无效");
                return error->code;
            }
            continue;
        }
        if (definition->kind < CCX_MPC_CONSTRAINT_BEAM ||
            definition->kind > CCX_MPC_CONSTRAINT_PLANE ||
            definition->node_indices == NULL ||
            definition->node_count <= 0 || definition->jmax < 0 ||
            definition->jmax > 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "几何 *MPC 约束定义结构无效");
            return error->code;
        }
        if (definition->kind == CCX_MPC_CONSTRAINT_BEAM &&
            (definition->node_count != 2 ||
             !(definition->reference_length > 0.0))) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "BEAM *MPC 约束定义无效");
            return error->code;
        }
        if (definition->kind == CCX_MPC_CONSTRAINT_STRAIGHT &&
            definition->node_count < 3) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "STRAIGHT *MPC 约束定义节点不足");
            return error->code;
        }
        if (definition->kind == CCX_MPC_CONSTRAINT_PLANE &&
            definition->node_count < 4) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "PLANE *MPC 约束定义节点不足");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL ||
            info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何 *MPC 仅支持三维实体单元模型：单元 %" PRId64,
                          element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined ||
            material->hyperfoam_defined ||
            material->johnson_cook_defined ||
            material->mohr_coulomb_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何 *MPC 仅支持常值各向同性线弹性材料：%s",
                          material->name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        if (model->loads[i].amplitude_index >= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何 *MPC 不支持振幅载荷");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].amplitude_index >= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何 *MPC 不支持振幅载荷");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 校验 T2D2 二维桁架与 T3D3 三节点二次桁架的支持范围。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：模型不含 T2D2/T3D3 或全部约束满足时返回 CCX_OK；出现不支持的
 * 分析类型、单元混合、材料模型、载荷或模型特性时返回相应错误码。
 * T2D2 仅支持单分析步线性静力并与二维平面/轴对称实体混合；T3D3 仅支持
 * 纯 T3D3 模型的单分析步线性静力或几何非线性静力，允许 GRAV 重力体力。
 */
static int analysis_validate_truss_extension_types(
    const CcxModel *model, const CcxAnalysisSpec *spec, CcxError *error)
{
    size_t i;
    int has_t2d2 = 0;
    int has_t3d3 = 0;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];

        if (element->removed) {
            continue;
        }
        if (element->type == CCX_ELEMENT_T2D2) {
            has_t2d2 = 1;
        } else if (element->type == CCX_ELEMENT_T3D3) {
            has_t3d3 = 1;
        }
    }
    if (!has_t2d2 && !has_t3d3) {
        return CCX_OK;
    }
    if (has_t2d2 && has_t3d3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2 与 T3D3 桁架单元不能在同一模型中混合使用");
        return error->code;
    }
    if (!spec->has_static || spec->has_dynamic || spec->has_frequency ||
        spec->has_buckle || spec->has_modal_dynamic ||
        spec->has_steady_state || spec->has_visco || spec->has_heat ||
        spec->has_preload || spec->static_two_step ||
        spec->step_count > 1 || spec->perturbation) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2/T3D3 桁架仅支持单分析步静力分析");
        return error->code;
    }
    if (has_t2d2 && spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2 二维桁架不支持几何非线性（*STEP,NLGEOM）");
        return error->code;
    }
    if (spec->temperature_count > 0 ||
        model->initial_plastic_strain_defined ||
        model->initial_plastic_strain_count > 0 ||
        spec->initial_strain_increase_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2/T3D3 桁架不支持温度载荷或初始塑性应变");
        return error->code;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].initial_temperature_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T2D2/T3D3 桁架不支持节点温度定义");
            return error->code;
        }
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0 ||
        model->pretension.defined || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->equation_count > 0 || model->mpc_definition_count > 0 ||
        ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2/T3D3 桁架不支持接触/绑定、预紧、刚性体、耦合、"
                      "多点约束或 *TRANSFORM");
        return error->code;
    }
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "T2D2/T3D3 桁架只支持常值各向同性线弹性材料");
        return error->code;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined ||
            material->hyperfoam_defined ||
            material->johnson_cook_defined ||
            material->mohr_coulomb_defined ||
            material->expansion_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T2D2/T3D3 桁架只支持无热膨胀的常值各向同性线弹性"
                          "材料：%s", material->name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (has_t2d2 &&
            !(element->type == CCX_ELEMENT_T2D2 ||
              (info->category == CCX_CATEGORY_SOLID &&
               info->dimension == 2))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T2D2 模型只能与二维平面/轴对称实体单元混合：单元 %"
                          PRId64, element->id);
            return error->code;
        }
        if (has_t3d3 && element->type != CCX_ELEMENT_T3D3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T3D3 模型仅支持纯 T3D3 桁架单元，不能包含单元 %"
                          PRId64, element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *load = &model->dloads[i];

        if (has_t2d2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T2D2 二维桁架不支持分布载荷（重力/离心/压力）");
            return error->code;
        }
        if (load->kind != CCX_DLOAD_GRAVITY) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "T3D3 桁架只支持 GRAV 重力体力分布载荷");
            return error->code;
        }
    }
    return CCX_OK;
}

int ccx_analysis_validate_model(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error)
{
    size_t i;
    CcxTrussGeometry truss_geometry;
    double truss3_coordinates[3][3];
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxMembraneGeometry membrane_geometry;
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;

    if (model->node_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "模型中没有节点");
        return error->code;
    }
    if (model->element_count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "模型中没有单元");
        return error->code;
    }
    if (ccx_analysis_validate_initial_plastic_strain(model, spec, error) !=
        CCX_OK) {
        return error->code;
    }
    if (ccx_analysis_validate_initial_stress(model, spec, error) !=
        CCX_OK) {
        return error->code;
    }
    if (analysis_validate_truss_extension_types(model, spec, error) !=
        CCX_OK) {
        return error->code;
    }
    if (model->mpc_definition_count > 0) {
        if (ccx_analysis_validate_mpc(model, spec, error) != CCX_OK) {
            return error->code;
        }
    }
    if (model->rigid_body_count > 0 && spec->nlgeom) {
        if (ccx_analysis_validate_rigid_nlgeom(model, spec, error) !=
            CCX_OK) {
            return error->code;
        }
    }
    if (ccx_analysis_validate_newton(model, spec, error) != CCX_OK) {
        return error->code;
    }
    if (analysis_validate_gap_model(model, spec, error) != CCX_OK) {
        return error->code;
    }
    if (analysis_validate_mohr_coulomb(model, spec, error) != CCX_OK) {
        return error->code;
    }
    if (spec->el_file_sdv && !ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*EL FILE 的 SDV 输出仅支持材料非线性静力分析");
        return error->code;
    }
    if (spec->contact_pair_change_count > 0) {
        ccx_int change_index;

        if (!spec->has_frequency &&
            !((spec->static_two_step_nlgeom ||
               spec->static_three_step_nlgeom ||
               spec->static_four_step_nlgeom ||
               spec->static_five_step_nlgeom) &&
              spec->has_static && spec->nlgeom &&
              spec->preload_nlgeom && spec->preload_from_static &&
              spec->step_count >= 2 && spec->step_count <= 5 &&
              model->contact_pair_count > 0)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MODEL CHANGE 仅支持频率/扰动频率分析步或"
                          "两步至五步几何非线性静力分析步");
            return error->code;
        }
        if (spec->contact_pair_changes == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触对模型变更记录数组为空");
            return error->code;
        }
        for (change_index = 0;
             change_index < spec->contact_pair_change_count;
             ++change_index) {
            const CcxContactPairChange *change =
                &spec->contact_pair_changes[change_index];

            if (change->pair_index < 0 ||
                change->pair_index >= model->contact_pair_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触对模型变更引用了不存在的接触对索引：%" PRId64,
                              change->pair_index);
                return error->code;
            }
        }
    }
    if (spec->el_file_section_forces) {
        int has_beam = 0;
        int has_t3d3 = 0;

        if (!spec->el_file_s) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*EL FILE 的 SECTION FORCES 需要同时请求 S 输出");
            return error->code;
        }
        if (!spec->has_static || spec->has_dynamic ||
            spec->has_frequency || spec->has_buckle ||
            spec->has_modal_dynamic || spec->has_steady_state ||
            spec->has_visco || spec->has_preload ||
            spec->step_count > 1 ||
            ccx_model_has_material_nonlinearity(model) ||
            model->contact_pair_count > 0 || model->tie_count > 0 ||
            model->pretension.defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*EL FILE 的 SECTION FORCES 仅支持单分析步静力"
                          "（梁线性静力或 T3D3 线性/几何非线性静力，"
                          "不支持材料非线性、接触/绑定、预紧或预载组合）");
            return error->code;
        }
        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElement *section_element = &model->elements[i];
            const CcxElementTypeInfo *section_info;

            if (section_element->removed) {
                continue;
            }
            section_info = ccx_element_type_info(section_element->type);
            if (section_info != NULL &&
                section_info->category == CCX_CATEGORY_BEAM) {
                has_beam = 1;
            } else if (section_element->type == CCX_ELEMENT_T3D3) {
                has_t3d3 = 1;
            } else {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "*EL FILE 的 SECTION FORCES 仅支持梁单元或 "
                              "T3D3 桁架单元，单元 %" PRId64 " 不受支持",
                              section_element->id);
                return error->code;
            }
        }
        if (has_beam && has_t3d3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*EL FILE 的 SECTION FORCES 不支持梁与 T3D3 混合模型");
            return error->code;
        }
        if (has_beam && spec->nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "梁单元 *EL FILE 的 SECTION FORCES 仅支持线性静力");
            return error->code;
        }
        if (!has_beam && !has_t3d3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*EL FILE 的 SECTION FORCES 模型缺少梁或 T3D3 单元");
            return error->code;
        }
    }
    if (model->pretension.defined) {
        if (ccx_model_validate_pretension_section(model, error) != CCX_OK) {
            return error->code;
        }
        if (spec->step_count > 1 || spec->has_preload || spec->nlgeom ||
            spec->perturbation || spec->has_dynamic || spec->has_frequency ||
            spec->has_buckle || spec->has_modal_dynamic ||
            spec->has_steady_state) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面仅支持单个线性静力分析步，不支持 NLGEOM、"
                          "第二分析步、动力、模态、屈曲或稳态频响");
            return error->code;
        }
        if (ccx_model_has_material_nonlinearity(model) ||
            model->coupling_definition_count > 0 ||
            (!model->pretension.is_beam &&
             model->distributing_coupling_count > 0) ||
            model->rigid_body_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面不支持材料非线性、耦合或刚性体组合"
                          "（接触与绑定仅支持小应变线弹性静力组合）");
            return error->code;
        }
        if (spec->section_print_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "预紧截面暂不支持 *SECTION PRINT 组合");
            return error->code;
        }
    }
    if (ccx_model_validate_distributing_couplings(model, error) != CCX_OK) {
        return error->code;
    }
    if (ccx_model_validate_solid_orientations(model, error) != CCX_OK) {
        return error->code;
    }
    if (analysis_validate_distributing_spec(model, spec, error) != CCX_OK) {
        return error->code;
    }
    if (ccx_model_validate_composite_shell_sections(model, error) != CCX_OK) {
        return error->code;
    }
    if (ccx_model_has_composite_shell_section(model)) {
        if (model->contact_pair_count > 0 || model->tie_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "复合壳截面暂不支持接触或绑定组合");
            return error->code;
        }
        if (spec->has_buckle) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "复合壳截面暂不支持屈曲分析");
            return error->code;
        }
        if (spec->has_modal_dynamic || spec->has_steady_state) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "复合壳截面暂不支持模态动力或稳态频响分析");
            return error->code;
        }
    }
    if (ccx_model_validate_spring_curves(model, error) != CCX_OK) {
        return error->code;
    }
    if (ccx_model_validate_dashpot_tables(model, error) != CCX_OK) {
        return error->code;
    }
    if (ccx_model_has_frequency_dependent_dashpot(model) &&
        !spec->has_steady_state && !spec->has_frequency) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "频率相关阻尼器表仅支持稳态频响分析，不支持当前分析类型");
        return error->code;
    }
    if (spec->node_file_pu && !spec->has_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*NODE FILE 的 PU 输出仅支持 "
                      "*STEADY STATE DYNAMICS 分析步");
        return error->code;
    }
    if (spec->el_file_phs && !spec->has_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*EL FILE 的 PHS 输出仅支持 "
                      "*STEADY STATE DYNAMICS 分析步");
        return error->code;
    }
    if (spec->steady_base_motion_count > 0 && !spec->has_steady_state &&
        !spec->has_modal_dynamic) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*BASE MOTION 仅支持 *STEADY STATE DYNAMICS 或 "
                      "*MODAL DYNAMIC 分析步");
        return error->code;
    }
    if (spec->steady_base_motion_count > 0 &&
        spec->steady_base_motions == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "基础运动请求数组为空");
        return error->code;
    }
    for (i = 0; i < (size_t)spec->steady_base_motion_count; ++i) {
        const CcxSteadyBaseMotion *entry = &spec->steady_base_motions[i];

        if (entry->dof < 1 || entry->dof > 3 ||
            entry->amplitude_index < 0 ||
            entry->amplitude_index >= model->amplitude_count ||
            (entry->acceleration != 0 && entry->acceleration != 1)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "基础运动请求无效或引用了不存在的振幅");
            return error->code;
        }
        if (spec->has_modal_dynamic && entry->acceleration != 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*MODAL DYNAMIC 中的 *BASE MOTION 仅支持 "
                          "TYPE=DISPLACEMENT，不支持 TYPE=ACCELERATION");
            return error->code;
        }
    }
    if (spec->section_print_count > 0) {
        if (!spec->has_static || spec->has_dynamic || spec->has_frequency ||
            spec->has_buckle || spec->has_modal_dynamic ||
            spec->has_steady_state) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*SECTION PRINT 仅支持静力分析步");
            return error->code;
        }
        if (spec->section_prints == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*SECTION PRINT 请求数组为空");
            return error->code;
        }
        for (i = 0; i < (size_t)spec->section_print_count; ++i) {
            const CcxSectionPrintRequest *request =
                &spec->section_prints[i];

            if (request->name[0] == '\0' || request->surface[0] == '\0' ||
                (!request->sof && !request->som)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*SECTION PRINT 请求内容无效");
                return error->code;
            }
            if (ccx_model_validate_section_print_surface(
                    model, request->surface_index, error) != CCX_OK) {
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (!model->materials[i].elastic_defined &&
            !model->materials[i].hyperelastic_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料缺少 *ELASTIC、*HYPERELASTIC 或 *HYPERFOAM：%s",
                          model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].plastic_defined &&
            model->materials[i].plastic_hardening ==
                CCX_PLASTIC_HARDENING_COMBINED &&
            (model->materials[i].cyclic_point_count == 0 ||
             model->materials[i].cyclic_points == NULL)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "HARDENING=COMBINED 需要 *CYCLIC HARDENING 曲线：%s",
                          model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].plastic_defined &&
            model->materials[i].plastic_hardening ==
                CCX_PLASTIC_HARDENING_JOHNSON_COOK &&
            (!model->materials[i].johnson_cook_defined ||
             !model->materials[i].johnson_cook_rate_defined)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "Johnson-Cook *PLASTIC 缺少 *RATE DEPENDENT "
                          "或参数不完整：%s", model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].johnson_cook_rate_defined &&
            (!model->materials[i].plastic_defined ||
             model->materials[i].plastic_hardening !=
                 CCX_PLASTIC_HARDENING_JOHNSON_COOK)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*RATE DEPENDENT 仅能与 HARDENING=JOHNSON COOK 的 "
                          "*PLASTIC 配对：%s", model->materials[i].name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (model->materials[i].elastic_type != CCX_ELASTIC_ISOTROPIC &&
            (model->contact_pair_count > 0 || model->tie_count > 0)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性/正交各向异性/工程常数线弹性暂不支持接触或绑定：%s",
                          model->materials[i].name);
            return error->code;
        }
        if (model->materials[i].elastic_type != CCX_ELASTIC_ISOTROPIC &&
            model->materials[i].creep_defined) {
            if (model->materials[i].plastic_defined &&
                model->materials[i].plastic_hardening !=
                    CCX_PLASTIC_HARDENING_ISOTROPIC) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性与 "
                              "*PLASTIC 非各向同性硬化和 *CREEP 组合不支持：%s",
                              model->materials[i].name);
                return error->code;
            }
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性与 "
                              "*CREEP 组合仅支持小应变静力，不支持 NLGEOM：%s",
                              model->materials[i].name);
                return error->code;
            }
        }
        if (model->materials[i].expansion_defined &&
            model->materials[i].expansion_type != CCX_EXPANSION_ISOTROPIC) {
            if (model->contact_pair_count > 0 || model->tie_count > 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性热膨胀不支持接触或绑定：%s",
                              model->materials[i].name);
                return error->code;
            }
            if (model->materials[i].plastic_defined ||
                model->materials[i].creep_defined ||
                model->materials[i].hyperelastic_defined ||
                model->materials[i].hyperfoam_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性热膨胀不支持与塑性、循环硬化、蠕变或"
                              "超弹性组合：%s",
                              model->materials[i].name);
                return error->code;
            }
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性热膨胀仅支持线性静力，不支持 NLGEOM：%s",
                              model->materials[i].name);
                return error->code;
            }
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            if (info->category == CCX_CATEGORY_SPRING && !element->spring_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "弹簧单元缺少 *SPRING 定义：%" PRId64, element->id);
                return error->code;
            }
            if (info->category == CCX_CATEGORY_DASHPOT && !element->dashpot_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
                return error->code;
            }
            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                double dx = model->nodes[element->node_index[1]].xyz[0] -
                            model->nodes[element->node_index[0]].xyz[0];
                double dy = model->nodes[element->node_index[1]].xyz[1] -
                            model->nodes[element->node_index[0]].xyz[1];
                double dz = model->nodes[element->node_index[1]].xyz[2] -
                            model->nodes[element->node_index[0]].xyz[2];
                if (!(dx * dx + dy * dy + dz * dz > 0.0)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴向弹簧或阻尼器长度为零：%" PRId64, element->id);
                    return error->code;
                }
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            if (!element->mass_defined) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "点质量单元缺少 *MASS 定义：%" PRId64,
                              element->id);
                return error->code;
            }
            if (!(element->mass_value > 0.0) ||
                !isfinite(element->mass_value)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "点质量单元质量必须为正的有限数：%" PRId64,
                              element->id);
                return error->code;
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_DCOUP) {
            if (element->node_count != 1 ||
                element->node_index[0] < 0 ||
                element->node_index[0] >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "DCOUP3D 单元节点定义无效：%" PRId64,
                              element->id);
                return error->code;
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_GAP) {
            continue;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元缺少截面：%" PRId64,
                          element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "截面引用了不存在的材料");
            return error->code;
        }
        material = &model->materials[section->material_index];
        if (!material->elastic_defined && !material->hyperelastic_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元材料无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性/正交各向异性/工程常数线弹性只支持实体单元和壳单元：%"
                          PRId64,
                          element->id);
            return error->code;
        }
        if (material->elastic_type != CCX_ELASTIC_ISOTROPIC &&
            material->creep_defined &&
            !(info->category == CCX_CATEGORY_SOLID &&
              info->dimension == 3)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性/正交各向异性/工程常数线弹性与 *CREEP "
                          "组合仅支持三维实体小应变静力：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->expansion_defined &&
            material->expansion_type != CCX_EXPANSION_ISOTROPIC &&
            info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性热膨胀只支持实体单元和壳单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material->expansion_defined &&
            material->expansion_type == CCX_EXPANSION_ANISOTROPIC &&
            info->category == CCX_CATEGORY_SOLID && info->dimension == 2 &&
            ccx_material_expansion_has_out_of_plane_shear(material)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维实体不支持 αxz/αyz 非零的各向异性热膨胀：%"
                          PRId64,
                          element->id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            if (section->kind != CCX_SECTION_SOLID ||
                section->dimension != info->dimension ||
                !(section->area > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架截面类型或面积无效");
                return error->code;
            }
            if (element->type == CCX_ELEMENT_T2D2) {
                if (ccx_truss_2d_geometry(
                        model->nodes[element->node_index[0]].xyz,
                        model->nodes[element->node_index[1]].xyz,
                        &truss_geometry, error) != CCX_OK) {
                    return error->code;
                }
            } else if (element->type == CCX_ELEMENT_T3D3) {
                double reference_length;
                int a;
                int b;

                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        truss3_coordinates[a][b] =
                            model->nodes[element->node_index[a]].xyz[b];
                    }
                }
                if (ccx_truss_3d_reference_length(
                                                  (const double (*)[3])
                                                      truss3_coordinates,
                                                  &reference_length,
                                                  error) != CCX_OK) {
                    return error->code;
                }
            } else if (ccx_truss_geometry(
                           model->nodes[element->node_index[0]].xyz,
                           model->nodes[element->node_index[1]].xyz,
                           &truss_geometry, error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_SOLID) {
            if (section->kind != CCX_SECTION_SOLID ||
                section->dimension != info->dimension) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "单元 %" PRId64 " 与截面类别或维数不一致", element->id);
                return error->code;
            }
            if (build_solid_geometry(model, element, section, &solid_geometry,
                                     error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            if (section->kind != CCX_SECTION_BEAM) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "梁单元缺少梁截面：%" PRId64, element->id);
                return error->code;
            }
            if (build_beam_geometry(model, element, section, &beam_geometry,
                                    error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            if (section->kind != CCX_SECTION_SHELL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳单元缺少壳截面：%" PRId64, element->id);
                return error->code;
            }
            if (build_shell_geometry(model, element, section, &shell_geometry,
                                     error) != CCX_OK) {
                return error->code;
            }
        } else if (info->category == CCX_CATEGORY_MEMBRANE) {
            if (section->kind != CCX_SECTION_MEMBRANE) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "薄膜单元缺少薄膜截面：%" PRId64, element->id);
                return error->code;
            }
            if (!material->elastic_defined || material->hyperelastic_defined ||
                material->hyperfoam_defined || material->plastic_defined ||
                material->creep_defined || material->johnson_cook_defined ||
                material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "薄膜单元只支持各向同性线弹性材料：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material->expansion_defined &&
                material->expansion_type != CCX_EXPANSION_ISOTROPIC) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "薄膜单元只支持各向同性热膨胀：%" PRId64,
                              element->id);
                return error->code;
            }
            if (build_membrane_geometry(model, element, section,
                                        &membrane_geometry,
                                        error) != CCX_OK) {
                return error->code;
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "单元类别不支持");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        if (model->loads[i].node_index < 0 ||
            model->loads[i].node_index >= model->node_count ||
            model->loads[i].dof < 1 || model->loads[i].dof > 6 ||
            !isfinite(model->loads[i].value)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "集中载荷记录无效");
            return error->code;
        }
        if (model->loads[i].load_case < 0 ||
            model->loads[i].load_case > 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "集中载荷记录的 LOAD CASE 无效");
            return error->code;
        }
        if (model->loads[i].load_case == 2 && !spec->has_steady_state) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*CLOAD 的 LOAD CASE=2 仅支持 "
                          "*STEADY STATE DYNAMICS 分析");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *load = &model->dloads[i];
        if (load->pressure_node_index >= 0) {
            if (load->pressure_node_index >= model->node_count ||
                !ccx_model_constraint_value(model, load->pressure_node_index,
                                            2, NULL, NULL)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "*DLOAD P?NP 引用的节点缺少第 2 自由度约束");
                return error->code;
            }
        }
        if (load->element_index < 0 ||
            load->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷单元索引无效");
            return error->code;
        }
        if (load->load_case < 0 || load->load_case > 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布载荷记录的 LOAD CASE 无效");
            return error->code;
        }
        if (load->load_case == 2 && !spec->has_steady_state) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*DLOAD/*DSLOAD 的 LOAD CASE=2 仅支持 "
                          "*STEADY STATE DYNAMICS 分析");
            return error->code;
        }
        element = &model->elements[load->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷单元类型无效");
            return error->code;
        }
        section = NULL;
        material = NULL;
        if (info->category == CCX_CATEGORY_GAP) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "GAPUNI 单元不支持分布载荷：%" PRId64, element->id);
            return error->code;
        }
        if (info->category != CCX_CATEGORY_MASS) {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
        } else if (load->kind != CCX_DLOAD_GRAVITY &&
                   load->kind != CCX_DLOAD_CENTRIF) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MASS 点质量单元只支持 GRAV 和 CENTRIF 分布载荷");
            return error->code;
        }
        if (load->kind == CCX_DLOAD_PRESSURE) {
            if (info->category != CCX_CATEGORY_SOLID ||
                load->face < 1 || load->face > info->face_count ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "实体压力载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_SHELL_PRESSURE) {
            if (info->category != CCX_CATEGORY_SHELL ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "壳压力载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_BEAM_PRESSURE) {
            if (info->category != CCX_CATEGORY_BEAM ||
                (load->face != 1 && load->face != 2) ||
                !isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0, "梁分布载荷记录无效");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_GRAVITY) {
            if (info->category != CCX_CATEGORY_SOLID &&
                info->category != CCX_CATEGORY_BEAM &&
                info->category != CCX_CATEGORY_SHELL &&
                info->category != CCX_CATEGORY_MASS &&
                info->category != CCX_CATEGORY_MEMBRANE &&
                !(info->category == CCX_CATEGORY_TRUSS &&
                  element->type == CCX_ELEMENT_T3D3)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "GRAV 体力只作用于实体、梁、壳、薄膜、T3D3 "
                              "二次桁架和 MASS 点质量单元");
                return error->code;
            }
            if (!isfinite(load->magnitude)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "重力幅值必须为有限数");
                return error->code;
            }
            if (info->category != CCX_CATEGORY_MASS &&
                (!material->density_defined ||
                 !(material->density > 0.0))) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "GRAV 体力需要材料定义 *DENSITY");
                return error->code;
            }
        } else if (load->kind == CCX_DLOAD_CENTRIF) {
            double norm;
            double ax[3];
            int k;
            size_t j;

            if (info->category != CCX_CATEGORY_SOLID &&
                info->category != CCX_CATEGORY_TRUSS &&
                info->category != CCX_CATEGORY_BEAM &&
                info->category != CCX_CATEGORY_SHELL &&
                info->category != CCX_CATEGORY_MASS &&
                info->category != CCX_CATEGORY_MEMBRANE) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "CENTRIF 离心载荷只作用于实体、桁架、梁、壳、薄膜和 "
                              "MASS 点质量单元");
                return error->code;
            }
            if (info->category != CCX_CATEGORY_MASS &&
                (!material->density_defined || !(material->density > 0.0) ||
                 !isfinite(material->density))) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 载荷需要材料定义正的 *DENSITY");
                return error->code;
            }
            if (!isfinite(load->omega_squared) ||
                !(load->omega_squared > 0.0)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 的 ω² 必须为正的有限数");
                return error->code;
            }
            norm = 0.0;
            for (k = 0; k < 3; ++k) {
                if (!isfinite(load->center[k]) ||
                    !isfinite(load->axis[k])) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "CENTRIF 轴上点和轴向分量必须为有限数");
                    return error->code;
                }
                norm += load->axis[k] * load->axis[k];
            }
            norm = sqrt(norm);
            if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "CENTRIF 旋转轴向量长度必须大于 1e-14");
                return error->code;
            }
            for (k = 0; k < 3; ++k) {
                ax[k] = load->axis[k] / norm;
            }
            if (info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 2) {
                if (ccx_element_type_is_axisymmetric(element->type)) {
                    if (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                        fabs(ax[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "轴对称单元 CENTRIF 旋转轴必须平行全局 y 轴");
                        return error->code;
                    }
                    if (fabs(load->center[0]) >
                        CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_INPUT, 0,
                                      "轴对称单元 CENTRIF 旋转轴必须通过 r=0");
                        return error->code;
                    }
                } else if (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                           fabs(ax[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "平面单元 CENTRIF 旋转轴必须平行全局 z 轴");
                    return error->code;
                }
            }
            if (info->category == CCX_CATEGORY_MASS) {
                int geometry_class = mass_node_geometry_class(
                    model, element->node_index[0]);
                if ((geometry_class & 2) != 0) {
                    if (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                        fabs(ax[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "点质量单元所在轴对称节点的 CENTRIF "
                                      "旋转轴必须平行全局 y 轴");
                        return error->code;
                    }
                    if (fabs(load->center[0]) >
                        CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                        ccx_error_set(error, CCX_ERR_INPUT, 0,
                                      "点质量单元所在轴对称节点的 CENTRIF "
                                      "旋转轴必须通过 r=0");
                        return error->code;
                    }
                }
                if ((geometry_class & 1) != 0 &&
                    (fabs(ax[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                     fabs(ax[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "点质量单元所在平面节点的 CENTRIF "
                                  "旋转轴必须平行全局 z 轴");
                    return error->code;
                }
            }
            for (j = 0; j < i; ++j) {
                if (model->dloads[j].kind == CCX_DLOAD_CENTRIF &&
                    model->dloads[j].element_index == load->element_index) {
                    ccx_error_set(error, CCX_ERR_INPUT, 0,
                                  "同一单元不能定义多个 CENTRIF 载荷");
                    return error->code;
                }
            }
        } else if (load->kind == CCX_DLOAD_NEWTON) {
            if (info->category != CCX_CATEGORY_SOLID ||
                info->dimension != 3 ||
                element->type == CCX_ELEMENT_C3D8I) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "NEWTON 载荷只支持三维实体单元");
                return error->code;
            }
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷类型无效");
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        if (spec->temperatures[i].node_index < 0 ||
            spec->temperatures[i].node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "温度载荷引用了不存在的节点");
            return error->code;
        }
    }
    if (model->rigid_body_count > 0 && !spec->nlgeom) {
        if (ccx_model_has_material_nonlinearity(model) ||
            model->contact_pair_count > 0 || model->tie_count > 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*RIGID BODY 不支持几何非线性、材料非线性或接触/绑定组合");
            return error->code;
        }
        if (ccx_model_validate_rigid_bodies(model, error) != CCX_OK) {
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 根据单元类别和引用自由度建立全局 6 自由度活动掩码。
 * model：模型；active：输出长度 6*node_count 的掩码数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_analysis_build_active_mask(const CcxModel *model,
                                   unsigned char **active,
                                   CcxError *error)
{
    size_t global_dof = (size_t)model->node_count * 6;
    unsigned char *mask;
    size_t i;
    int j;

    mask = (unsigned char *)calloc(global_dof > 0 ? global_dof : 1, sizeof(*mask));
    if (mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配自由度活动掩码失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        if (element->removed) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            int first = (info->category == CCX_CATEGORY_SPRING)
                            ? element->spring_dof1 : element->dashpot_dof1;
            int second = (info->category == CCX_CATEGORY_SPRING)
                             ? element->spring_dof2 : element->dashpot_dof2;
            if (element->type == CCX_ELEMENT_SPRINGA ||
                element->type == CCX_ELEMENT_DASHPOTA) {
                for (j = 0; j < element->node_count; ++j) {
                    int k;
                    for (k = 0; k < 3; ++k) {
                        mask[element->node_index[j] * 6 + k] = 1;
                    }
                }
            } else if (element->type == CCX_ELEMENT_SPRING1 ||
                       element->type == CCX_ELEMENT_DASHPOT1) {
                if (first >= 1 && first <= 6) {
                    mask[element->node_index[0] * 6 + first - 1] = 1;
                }
                if (element->type == CCX_ELEMENT_SPRING1) {
                    int node_pos;
                    int k;
                    for (node_pos = 0; node_pos < element->node_count;
                         ++node_pos) {
                        for (k = 0; k < 3; ++k) {
                            mask[element->node_index[node_pos] * 6 + k] = 1;
                        }
                    }
                }
            } else {
                if (first >= 1 && first <= 6) {
                    mask[element->node_index[0] * 6 + first - 1] = 1;
                }
                if (second >= 1 && second <= 6) {
                    mask[element->node_index[1] * 6 + second - 1] = 1;
                }
                if (element->type == CCX_ELEMENT_SPRING2) {
                    int node_pos;
                    int k;
                    for (node_pos = 0; node_pos < element->node_count;
                         ++node_pos) {
                        for (k = 0; k < 3; ++k) {
                            mask[element->node_index[node_pos] * 6 + k] = 1;
                        }
                    }
                }
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            int geometry_class = mass_node_geometry_class(
                model, element->node_index[0]);
            size_t base = (size_t)element->node_index[0] * 6;
            mask[base + 0] = 1;
            mask[base + 1] = 1;
            if ((geometry_class & 3) == 0 ||
                (geometry_class & 4) != 0) {
                mask[base + 2] = 1;
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_DCOUP) {
            size_t base = (size_t)element->node_index[0] * 6;
            mask[base + 0] = 1;
            mask[base + 1] = 1;
            mask[base + 2] = 1;
            continue;
        }
        if (info->category == CCX_CATEGORY_GAP) {
            int node_pos;
            int k;
            for (node_pos = 0; node_pos < element->node_count; ++node_pos) {
                size_t base = (size_t)element->node_index[node_pos] * 6;
                for (k = 0; k < 3; ++k) {
                    mask[base + (size_t)k] = 1;
                }
            }
            continue;
        }
        for (j = 0; j < element->node_count; ++j) {
            size_t base = (size_t)element->node_index[j] * 6;
            if (info->category == CCX_CATEGORY_SOLID) {
                if (info->dimension == 2) {
                    mask[base + 0] = 1;
                    mask[base + 1] = 1;
                } else {
                    mask[base + 0] = 1;
                    mask[base + 1] = 1;
                    mask[base + 2] = 1;
                }
            } else if (info->category == CCX_CATEGORY_TRUSS &&
                       element->type == CCX_ELEMENT_T2D2) {
                mask[base + 0] = 1;
                mask[base + 1] = 1;
            } else if (info->category == CCX_CATEGORY_TRUSS ||
                       info->category == CCX_CATEGORY_MEMBRANE) {
                mask[base + 0] = 1;
                mask[base + 1] = 1;
                mask[base + 2] = 1;
            } else {
                int k;
                for (k = 0; k < 6; ++k) {
                    mask[base + k] = 1;
                }
            }
        }
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        int t;
        for (t = 0; t < model->equations[i].term_count; ++t) {
            const CcxMpcTerm *term = &model->equations[i].terms[t];
            mask[term->node_index * 6 + (term->dof - 1)] = 1;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *load = &model->dloads[i];
        if (load->pressure_node_index >= 0 &&
            load->pressure_node_index < model->node_count) {
            mask[load->pressure_node_index * 6 + 1] = 1;
        }
    }
    *active = mask;
    return CCX_OK;
}

/*
 * 由模型节点、薄膜截面构造薄膜单元参考几何对象。
 * model：模型；element：薄膜单元；section：薄膜截面（area 为厚度）；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点不足、平面性超差或厚度无效返回错误码。
 */
int build_membrane_geometry(const CcxModel *model,
                            const CcxElement *element,
                            const CcxSection *section,
                            CcxMembraneGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];

    element_coordinates(model, element, coordinates);
    return ccx_membrane_geometry_init(
        element->type, (const double (*)[3])coordinates, element->node_count,
        section->area, geometry, error);
}
