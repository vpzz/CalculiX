/*
 * 输入解析：input_load 源文件。
 */

#include "input_internal.h"

/*
 * 判断解析器是否位于两步至五步 NLGEOM 静力序列的分析步内。
 * state：解析器状态。
 * 返回值：位于多步 NLGEOM 静力步返回 1，否则返回 0。
 */
static int nlgeom_multistep_active(const CcxParserState *state)
{
    return (state->spec->has_step && !state->spec->step_closed &&
            state->spec->has_static && state->spec->nlgeom &&
            state->spec->step_count >= 2 &&
            state->spec->preload_from_static &&
            state->spec->preload_nlgeom) ? 1 : 0;
}

/*
 * 为指定节点添加自由度约束并保存指定位移值与振幅索引。
 * state：解析器状态；node_index：节点索引；first_dof：起始自由度；
 * last_dof：终止自由度；value：指定位移值。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_boundary(CcxParserState *state, ccx_int node_index,
                          int first_dof, int last_dof, double value)
{
    int status;

    status = ccx_model_update_constraint_fixed(
        state->model, node_index, first_dof, last_dof, value,
        state->boundary_amplitude,
        (state->spec->step_count > 0) ? 1 : 0, state->boundary_fixed,
        state->error);
    stamp_error_line(state);
    return status;
}

/*
 * 在稳态热传导步内保存一个节点的温度边界（自由度 11）。
 * state：解析器状态；node_index：节点数组索引；value：指定温度值。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int apply_thermal_boundary(CcxParserState *state, ccx_int node_index,
                                  double value)
{
    int status = ccx_analysis_spec_set_thermal_boundary(
        state->spec, node_index, value, state->error);

    stamp_error_line(state);
    return status;
}

/*
 * 在 *STEADY STATE DYNAMICS 分析步内处理一行 *BOUNDARY 指定位移：
 * 校验与已有全局约束不冲突（已有约束必须为零且无振幅），对尚未约束的
 * 自由度在模型中加入零值固定约束，并在分析请求中记录实部简谐指定位移
 * 覆盖；不修改已有全局约束的零值，因而前导频率/模态步仍使用零位移边界。
 * state：解析器状态；node_index：节点索引；first_dof：起始自由度；
 * last_dof：终止自由度；value：指定位移幅值。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_steady_boundary(CcxParserState *state, ccx_int node_index,
                                 int first_dof, int last_dof, double value,
                                 ccx_int amplitude_index)
{
    int dof;
    size_t i;
    int status;

    for (dof = first_dof; dof <= last_dof; ++dof) {
        unsigned int bit = 1U << (unsigned int)(dof - 1);
        int covered = 0;

        for (i = 0; i < (size_t)state->model->constraint_count; ++i) {
            const CcxConstraint *constraint =
                &state->model->constraints[i];

            if (constraint->node_index != node_index ||
                (constraint->dof_mask & bit) == 0) {
                continue;
            }
            if (constraint->amplitude_index[dof - 1] != -1) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "稳态频响指定位移不支持振幅（*BOUNDARY,AMPLITUDE）");
                return state->error->code;
            }
            if (constraint->prescribed[dof - 1] != 0.0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "稳态频响不支持模型全局非零指定位移（节点 %" PRId64
                              "，自由度 %d）",
                              state->model->nodes[node_index].id, dof);
                return state->error->code;
            }
            covered = 1;
            break;
        }
        if (!covered) {
            status = ccx_model_add_constraint(
                state->model, node_index, dof, dof, 0.0, -1, state->error);
            stamp_error_line(state);
            if (status != CCX_OK) {
                return status;
            }
        }
        status =
            ccx_analysis_spec_add_steady_boundary_override_amplitude(
                state->spec, node_index, dof, value, amplitude_index,
                state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 在 *MODAL DYNAMIC 分析步内处理一行带 AMPLITUDE 的 *BOUNDARY 指定位移：
 * 目标自由度必须已在模型中固定为零且不带振幅（不修改全局零约束，前导
 * 频率存储步仍使用零边界特征值），并在分析请求中记录时间周期指定位移
 * 覆盖；同一节点同一自由度的重复记录按既有覆盖接口规则幂等或报冲突。
 * state：解析器状态；node_index：节点索引；first_dof：起始自由度；
 * last_dof：终止自由度；value：指定位移幅值；amplitude_index：时间振幅
 * 曲线索引。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_modal_dynamic_boundary(CcxParserState *state,
                                        ccx_int node_index, int first_dof,
                                        int last_dof, double value,
                                        ccx_int amplitude_index)
{
    int dof;
    size_t i;
    int status;

    for (dof = first_dof; dof <= last_dof; ++dof) {
        unsigned int bit = 1U << (unsigned int)(dof - 1);
        int covered = 0;

        for (i = 0; i < (size_t)state->model->constraint_count; ++i) {
            const CcxConstraint *constraint =
                &state->model->constraints[i];

            if (constraint->node_index != node_index ||
                (constraint->dof_mask & bit) == 0) {
                continue;
            }
            if (constraint->amplitude_index[dof - 1] != -1) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "模态动力步内指定位移不支持覆盖带振幅的既有"
                              "约束（节点 %" PRId64 "，自由度 %d）",
                              state->model->nodes[node_index].id, dof);
                return state->error->code;
            }
            if (constraint->prescribed[dof - 1] != 0.0) {
                ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                              "模态动力步内指定位移不支持模型全局非零"
                              "指定位移（节点 %" PRId64 "，自由度 %d）",
                              state->model->nodes[node_index].id, dof);
                return state->error->code;
            }
            covered = 1;
            break;
        }
        if (!covered) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "模态动力步内指定位移的目标自由度未在模型中"
                          "固定（节点 %" PRId64 "，自由度 %d）",
                          state->model->nodes[node_index].id, dof);
            return state->error->code;
        }
        status =
            ccx_analysis_spec_add_steady_boundary_override_amplitude(
                state->spec, node_index, dof, value, amplitude_index,
                state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *BOUNDARY 数据，输入可以是节点号或节点集合名称。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_boundary_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int token_id;
    ccx_int node_index;
    ccx_int set_index;
    ccx_int first_value;
    ccx_int last_value;
    size_t i;
    int first_dof;
    int last_dof;
    int is_heat;
    int is_coupled;
    int is_steady;
    int is_modal_dynamic;
    double prescribed = 0.0;
    int status;

    if (count < 2 || count > 4) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 数据行需要 节点或集合,起始自由度[,终止自由度[,数值]]");
        return state->error->code;
    }
    if (fields[0] == NULL || fields[0][0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 数据行的节点或集合不能为空");
        return state->error->code;
    }
    if (fields[1] == NULL || fields[1][0] == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度编号无效");
        return state->error->code;
    }
    if (count == 4 && fields[3] != NULL && fields[3][0] != '\0') {
        if (!ccx_parse_double(fields[3], &prescribed)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 指定位移数值无效");
            return state->error->code;
        }
        if (!isfinite(prescribed)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 指定位移数值必须为有限数");
            return state->error->code;
        }
    }
    if (!ccx_parse_int64(fields[1], &first_value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度编号无效");
        return state->error->code;
    }
    if (count >= 3 && fields[2] != NULL && fields[2][0] != '\0') {
        if (!ccx_parse_int64(fields[2], &last_value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 自由度编号无效");
            return state->error->code;
        }
    } else {
        last_value = first_value;
    }
    is_heat = (state->spec->has_heat && state->spec->has_step &&
               !state->spec->step_closed) ? 1 : 0;
    is_coupled = (state->spec->has_coupled && state->spec->has_step &&
                  !state->spec->step_closed) ? 1 : 0;
    if (is_heat) {
        if (first_value != 11 || last_value != 11) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "稳态热传导 *BOUNDARY 仅支持自由度 11（温度），"
                          "且起止自由度必须均为 11");
            return state->error->code;
        }
    } else if (is_coupled) {
        if (!((first_value == 11 && last_value == 11) ||
              (first_value >= 1 && first_value <= 6 &&
               last_value >= first_value && last_value <= 6))) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "耦合温度-位移 *BOUNDARY 仅支持机械自由度 1 到 6 "
                          "或温度自由度 11（起止均为 11）");
            return state->error->code;
        }
    } else if (first_value < 1 || first_value > 6 ||
               last_value < first_value || last_value > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 自由度范围必须位于 1 到 6");
        return state->error->code;
    }
    first_dof = (int)first_value;
    last_dof = (int)last_value;
    if (state->boundary_fixed) {
        if (last_dof > 3) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*BOUNDARY,FIXED 仅支持平动自由度 1 到 3");
            return state->error->code;
        }
        if (count == 4 && fields[3] != NULL && fields[3][0] != '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY,FIXED 不应同时给出指定位移数值");
            return state->error->code;
        }
    }
    is_steady = (state->spec->has_steady_state && state->spec->has_step &&
                 !state->spec->step_closed) ? 1 : 0;
    is_modal_dynamic = (state->spec->has_modal_dynamic &&
                        state->spec->has_step &&
                        !state->spec->step_closed) ? 1 : 0;
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 引用了不存在的节点：%" PRId64, token_id);
            return state->error->code;
        }
        if (is_heat) {
            return apply_thermal_boundary(state, node_index, prescribed);
        }
        if (is_coupled && first_value == 11) {
            return apply_thermal_boundary(state, node_index, prescribed);
        }
        if (is_steady) {
            return apply_steady_boundary(state, node_index, first_dof,
                                         last_dof, prescribed,
                                         state->boundary_amplitude);
        }
        if (is_modal_dynamic && state->boundary_amplitude != -1) {
            return apply_modal_dynamic_boundary(
                state, node_index, first_dof, last_dof, prescribed,
                state->boundary_amplitude);
        }
        return apply_boundary(state, node_index, first_dof, last_dof,
                              prescribed);
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 引用了不存在的节点集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*BOUNDARY 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        token_id = state->model->node_sets[set_index].ids[i];
        node_index = ccx_model_find_node(state->model, token_id);
        if (is_heat) {
            status = apply_thermal_boundary(state, node_index, prescribed);
        } else if (is_coupled && first_value == 11) {
            status = apply_thermal_boundary(state, node_index, prescribed);
        } else if (is_steady) {
            status = apply_steady_boundary(state, node_index, first_dof,
                                           last_dof, prescribed,
                                           state->boundary_amplitude);
        } else if (is_modal_dynamic && state->boundary_amplitude != -1) {
            status = apply_modal_dynamic_boundary(
                state, node_index, first_dof, last_dof, prescribed,
                state->boundary_amplitude);
        } else {
            status = apply_boundary(state, node_index, first_dof, last_dof,
                                    prescribed);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析一行 *AMPLITUDE 数据：由一个或多个时间-比例数据对组成。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数、时间顺序或数值无效返回相应错误码。
 */
int parse_amplitude_data(CcxParserState *state, char *fields[],
                                int count)
{
    double time;
    double value;
    int i;
    int status;

    if (count < 2 || count % 2 != 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*AMPLITUDE 数据行需要成对的时间、比例值");
        return state->error->code;
    }
    for (i = 0; i < count; i += 2) {
        if (!ccx_parse_double(fields[i], &time) ||
            !ccx_parse_double(fields[i + 1], &value)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*AMPLITUDE 数据必须为有限数");
            return state->error->code;
        }
        status = ccx_model_add_amplitude_point(
            state->model, state->active_amplitude, time, value,
            state->error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 从关键字选项中解析 LOAD CASE 载荷工况。
 * state：解析器状态；keyword：关键字结构；keyword_name：关键字名称文本
 * （用于错误信息）；load_case：输出载荷工况，缺省为 1（实部），2 为虚部。
 * 兼容官方写法 "LOAD CASE" 和无空格 "LOADCASE"，取值只能为整数 1 或 2；
 * 该选项仅允许出现在 *STEADY STATE DYNAMICS 分析步内，非整数、0、负数、
 * 大于 2、空值、重复冲突值和非稳态步使用均明确报错。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_load_case_options(CcxParserState *state,
                                   const CcxKeyword *keyword,
                                   const char *keyword_name, int *load_case)
{
    int found = 0;
    int value = 1;
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];
        const char *text = keyword->option_value[i];
        ccx_int parsed;

        if (!ccx_names_equal(name, "LOAD CASE") &&
            !ccx_names_equal(name, "LOADCASE")) {
            continue;
        }
        if (text == NULL || *text == '\0' || !ccx_parse_int64(text, &parsed) ||
            (parsed != 1 && parsed != 2)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 的 LOAD CASE 必须为整数 1 或 2", keyword_name);
            return state->error->code;
        }
        if (found && (int)parsed != value) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 的 LOAD CASE 重复给出冲突值", keyword_name);
            return state->error->code;
        }
        value = (int)parsed;
        found = 1;
    }
    if (found && !state->spec->has_steady_state) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 的 LOAD CASE 仅允许用于 *STEADY STATE DYNAMICS "
                      "分析步", keyword_name);
        return state->error->code;
    }
    *load_case = value;
    return CCX_OK;
}

/*
 * 将一行 *CLOAD 施加到目标节点：若节点是分布耦合参考节点，则转换为
 * 耦合表面节点上的等效集中力；否则按普通集中载荷加入模型。
 * state：解析器状态；node_index：目标节点索引；dof：自由度 1～6；
 * value：载荷值。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int apply_cload_node(CcxParserState *state, ccx_int node_index,
                            int dof, double value)
{
    ccx_int coupling_index;
    ccx_int load_index;
    int status;

    coupling_index = ccx_model_find_distributing_coupling_by_ref(
        state->model, node_index);
    if (coupling_index != CCX_INDEX_NONE) {
        status = ccx_model_expand_distributing_load(
            state->model, coupling_index, dof, value,
            state->load_amplitude, state->load_case, state->error);
        stamp_error_line(state);
        return status;
    }
    if (state->spec->nlgeom) {
        for (load_index = 0; load_index < state->model->load_count;
             ++load_index) {
            CcxLoad *load = &state->model->loads[load_index];

            if (load->node_index == node_index && load->dof == dof &&
                load->load_case == state->load_case) {
                load->value = value;
                load->amplitude_index = state->load_amplitude;
                return CCX_OK;
            }
        }
    }
    status = ccx_model_add_load_case(state->model, node_index, dof, value,
                                     state->load_case, state->error);
    stamp_error_line(state);
    if (status == CCX_OK) {
        state->model->loads[state->model->load_count - 1].amplitude_index =
            state->load_amplitude;
    }
    return status;
}

/*
 * 解析一行 *CLOAD 数据：节点号、自由度和集中力值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_cload_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int token_id;
    ccx_int dof_value;
    ccx_int node_index;
    ccx_int set_index;
    double value;
    int status;
    size_t i;

    if (count != 3 || !ccx_parse_int64(fields[1], &dof_value) ||
        !ccx_parse_double(fields[2], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 数据行需要 节点号或集合,自由度,集中力值");
        return state->error->code;
    }
    if (dof_value < 1 || dof_value > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 自由度必须为 1 到 6");
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &token_id)) {
        node_index = ccx_model_find_node(state->model, token_id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CLOAD 引用了不存在的节点：%" PRId64, token_id);
            return state->error->code;
        }
        return apply_cload_node(state, node_index, (int)dof_value, value);
    }
    set_index = ccx_model_find_node_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 引用了不存在的节点集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 引用的节点集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        status = apply_cload_node(state, node_index, (int)dof_value,
                                  value);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 对单个节点施加初始温度或当前步温度，并同步到该节点的预紧复制节点。
 * state：解析器状态；node_index：目标节点数组索引；value：温度值；
 * initial：1 表示初始温度，0 表示当前步温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int apply_temperature_to_node(CcxParserState *state, ccx_int node_index,
                                     double value, int initial,
                                     CcxError *error)
{
    ccx_int copy;
    int status;

    if (initial) {
        status = ccx_model_set_initial_temperature(state->model, node_index,
                                                   value, error);
    } else {
        status = ccx_analysis_spec_add_temperature(state->spec, node_index,
                                                   value, error);
    }
    if (status != CCX_OK) {
        return status;
    }
    copy = ccx_model_pretension_copy_node(state->model, node_index);
    if (copy == CCX_INDEX_NONE) {
        return CCX_OK;
    }
    if (initial) {
        return ccx_model_set_initial_temperature(state->model, copy, value,
                                                 error);
    }
    return ccx_analysis_spec_add_temperature(state->spec, copy, value, error);
}

/*
 * 向节点或节点集合写入初始温度或当前步温度。
 * state：解析器状态；target：节点号或节点集合名称；value：温度值；
 * initial：1 表示初始温度，0 表示当前步温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int apply_temperature_target(CcxParserState *state, const char *target,
                                    double value, int initial, CcxError *error)
{
    ccx_int id;
    ccx_int node_index;
    ccx_int set_index;
    size_t i;
    int status;

    if (ccx_parse_int64(target, &id)) {
        node_index = ccx_model_find_node(state->model, id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "温度载荷引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        status = apply_temperature_to_node(state, node_index, value,
                                           initial, error);
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "温度载荷引用了不存在的节点集合：%s", target);
        return error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "温度载荷引用的节点集合为空：%s", target);
        return error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        status = apply_temperature_to_node(state, node_index, value,
                                           initial, error);
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *TEMPERATURE 一行数据：节点号或集合名称以及温度值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_temperature_data(CcxParserState *state, char *fields[], int count)
{
    double value;

    if (count != 2 || !ccx_parse_double(fields[1], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TEMPERATURE 数据行需要 节点或集合,温度值");
        return state->error->code;
    }
    return apply_temperature_target(state, fields[0], value, 0, state->error);
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=TEMPERATURE 一行数据。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_initial_temperature_data(CcxParserState *state,
                                          char *fields[], int count)
{
    double value;

    if (count != 2 || !ccx_parse_double(fields[1], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 温度数据需要 节点或集合,温度值");
        return state->error->code;
    }
    return apply_temperature_target(state, fields[0], value, 1, state->error);
}

/*
 * 为一个具体单元添加 *DLOAD 记录，按单元类别解释载荷标签。
 * state：解析器状态；element：目标单元；label：载荷标签；face：P1..P6 中的面号，
 * P 为 0；magnitude：载荷幅值；direction：GRAV 方向；gravity：是否为重力；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int add_dload_for_element(CcxParserState *state, const CcxElement *element,
                                 const char *label, int face, double magnitude,
                                 const double direction[3], int gravity,
                                 int newton, CcxError *error)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    int status;

    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷目标单元类型无效");
        return error->code;
    }
    if (newton) {
        status = ccx_model_add_newton(state->model, element, error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (gravity) {
        status = ccx_model_add_gravity_case(state->model, element, magnitude,
                                            direction, state->load_case,
                                            error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (ccx_names_equal(label, "P")) {
        if (info->category == CCX_CATEGORY_MEMBRANE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                          "薄膜单元不支持压力载荷（*DLOAD P）");
            return error->code;
        }
        if (info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                          "标签 P 只用于壳单元");
            return error->code;
        }
        status = ccx_model_add_shell_pressure_case(
            state->model, element, magnitude, state->load_case, error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (info->category == CCX_CATEGORY_BEAM) {
        if (face != 1 && face != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                          "梁单元只支持 P1 和 P2 分布载荷");
            return error->code;
        }
        status = ccx_model_add_beam_pressure_case(
            state->model, element, face, magnitude, state->load_case,
            error);
        if (status != CCX_OK) {
            stamp_error_line(state);
        }
        return status;
    }
    if (info->category == CCX_CATEGORY_MEMBRANE) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                      "薄膜单元不支持压力载荷（*DLOAD %s）", label);
        return error->code;
    }
    if (info->category != CCX_CATEGORY_SOLID) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, state->line,
                      "该单元类别不支持 *DLOAD 标签 %s", label);
        return error->code;
    }
    status = ccx_model_add_pressure_case(state->model, element, face,
                                         magnitude, state->load_case, error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 识别 *DLOAD 载荷标签 P1NP 到 P6NP（大小写不敏感）。
 * label：载荷标签；face：识别成功时写入面号 1 到 6。
 * 返回值：匹配返回 1，否则返回 0。
 */
static int parse_pressure_node_label(const char *label, int *face)
{
    if (label == NULL || strlen(label) != 4 ||
        toupper((unsigned char)label[0]) != 'P' ||
        label[1] < '1' || label[1] > '6' ||
        toupper((unsigned char)label[2]) != 'N' ||
        toupper((unsigned char)label[3]) != 'P') {
        return 0;
    }
    *face = label[1] - '0';
    return 1;
}

/*
 * 把 P?NP 压力边界施加到单个单元：记录面压力并保存引用节点索引。
 * state：解析器状态；element：目标单元；face：标签面号 1 到 6；
 * node_index：压力取值节点索引。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码并补记输入行号。
 */
static int apply_pressure_node_to_element(CcxParserState *state,
                                          const CcxElement *element, int face,
                                          ccx_int node_index)
{
    const CcxElementTypeInfo *info =
        ccx_element_type_info(element->type);
    CcxDistributedLoad *record;
    int status;

    if (info == NULL) {
        ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                      "*DLOAD P?NP 目标单元类型无效");
        return state->error->code;
    }
    if (info->category == CCX_CATEGORY_MEMBRANE) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "薄膜单元不支持压力载荷（*DLOAD P%dNP）", face);
        return state->error->code;
    }
    if (info->category == CCX_CATEGORY_SHELL) {
        status = ccx_model_add_shell_pressure_case(
            state->model, element, 0.0, state->load_case, state->error);
    } else if (info->category == CCX_CATEGORY_BEAM) {
        if (face != 1 && face != 2) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "梁单元只支持 P1NP 和 P2NP 压力边界");
            return state->error->code;
        }
        status = ccx_model_add_beam_pressure_case(
            state->model, element, face, 0.0, state->load_case,
            state->error);
    } else if (info->category == CCX_CATEGORY_SOLID) {
        status = ccx_model_add_pressure_case(
            state->model, element, face, 0.0, state->load_case,
            state->error);
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "该单元类别不支持 *DLOAD 标签 P%dNP", face);
        return state->error->code;
    }
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    record = &state->model->dloads[state->model->dload_count - 1];
    record->pressure_node_index = node_index;
    record->magnitude = 0.0;
    record->amplitude_index = state->load_amplitude;
    record->face = face;
    return CCX_OK;
}

/*
 * 把一个已解析的 *DLOAD 载荷记录施加到单个单元并关联当前振幅。
 * state：解析器状态；element：目标单元；centrifugal：1 表示 CENTRIF 离心载荷；
 * label：载荷标签；face：面号；magnitude：幅值；direction：GRAV 方向；
 * gravity：1 表示 GRAV；omega_squared：离心角速度平方；center：旋转轴参考点；
 * axis：旋转轴方向向量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码并补记输入行号。
 */
static int apply_dload_to_element(CcxParserState *state,
                                  const CcxElement *element, int centrifugal,
                                  const char *label, int face, double magnitude,
                                  const double direction[3], int gravity,
                                  int newton, double omega_squared,
                                  const double center[3], const double axis[3])
{
    int status;

    if (centrifugal) {
        status = ccx_model_add_centrifugal_case(
            state->model, element, omega_squared, center, axis,
            state->load_case, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    } else {
        status = add_dload_for_element(state, element, label, face, magnitude,
                                       direction, gravity, newton,
                                       state->error);
        if (status != CCX_OK) {
            return status;
        }
    }
    state->model->dloads[state->model->dload_count - 1].amplitude_index =
        state->load_amplitude;
    if (nlgeom_multistep_active(state) && !centrifugal && !gravity &&
        !newton) {
        ccx_int new_index = state->model->dload_count - 1;
        ccx_int element_index =
            state->model->dloads[new_index].element_index;
        int face_value = state->model->dloads[new_index].face;
        ccx_int i;

        if (state->model->dloads[new_index].kind ==
            CCX_DLOAD_PRESSURE) {
            for (i = 0; i < new_index; ++i) {
                CcxDistributedLoad *existing = &state->model->dloads[i];

                if (existing->element_index == element_index &&
                    existing->kind == CCX_DLOAD_PRESSURE &&
                    existing->face == face_value &&
                    existing->load_case ==
                        state->model->dloads[new_index].load_case) {
                    memmove(existing, existing + 1,
                            (size_t)(new_index - i) *
                                sizeof(*existing));
                    --state->model->dload_count;
                    break;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 解析 *DLOAD 一行数据，支持实体 P1..P6、壳 P、梁 P1/P2、GRAV 重力和
 * CENTRIF 离心体力（动力步作为惯性系死载荷接受）。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_dload_data(CcxParserState *state, char *fields[], int count)
{
    const char *label;
    ccx_int target_id;
    ccx_int element_index;
    ccx_int set_index;
    double magnitude = 0.0;
    double direction[3] = {0.0, 0.0, 0.0};
    double omega_squared = 0.0;
    double center[3] = {0.0, 0.0, 0.0};
    double axis[3] = {0.0, 0.0, 0.0};
    int gravity = 0;
    int newton;
    int centrifugal;
    int face = 0;
    int status;
    size_t i;
    int is_shell_pressure;
    int is_pressure_node = 0;
    int pressure_node_face = 0;
    ccx_int pressure_node_index = CCX_INDEX_NONE;
    const CcxElement *element;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 数据行需要 单元或集合,类型,...");
        return state->error->code;
    }
    label = fields[1];
    is_pressure_node = parse_pressure_node_label(label, &pressure_node_face);
    centrifugal = ccx_names_equal(label, "CENTRIF");
    newton = ccx_names_equal(label, "NEWTON");
    if (nlgeom_multistep_active(state)) {
        int valid_face_label =
            (strlen(label) == 2 && toupper((unsigned char)label[0]) == 'P' &&
             label[1] >= '1' && label[1] <= '6');

        if (!valid_face_label || is_pressure_node || centrifugal ||
            newton || ccx_names_equal(label, "GRAV") ||
            ccx_names_equal(label, "P")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "多步几何非线性静力 *DLOAD 仅支持三维实体面压力 "
                          "P1 到 P6");
            return state->error->code;
        }
    }
    if (newton) {
        if (count != 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD NEWTON 数据行需要且只能有 2 个字段："
                          "单元或集合,NEWTON");
            return state->error->code;
        }
        if (state->dload_amplitude_given ||
            state->dload_load_case_given) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DLOAD 的 AMPLITUDE 或 LOAD CASE 选项不支持与 "
                          "NEWTON 载荷组合");
            return state->error->code;
        }
        if (!state->model->newton_gravity_defined ||
            !isfinite(state->model->newton_gravity) ||
            !(state->model->newton_gravity > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD NEWTON 需要在 *STEP 之前定义正的 "
                          "*PHYSICAL CONSTANTS,NEWTON GRAVITY");
            return state->error->code;
        }
        if (!state->spec->has_dynamic || state->spec->dynamic_explicit ||
            state->spec->nlgeom || state->spec->perturbation ||
            state->spec->has_preload || state->spec->step_count != 1 ||
            state->spec->has_static || state->spec->has_visco ||
            state->spec->has_frequency || state->spec->has_buckle ||
            state->spec->has_modal_dynamic ||
            state->spec->has_steady_state) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "NEWTON 载荷仅支持单分析步隐式线性 *DYNAMIC"
                          "（不支持 STATIC/VISCO/模态/屈曲/稳态/模态动力/"
                          "显式/预载/多步/扰动/NLGEOM）");
            return state->error->code;
        }
    } else if (is_pressure_node) {
        ccx_int node_id;

        face = pressure_node_face;
        if (count != 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD P?NP 数据行需要 单元或集合,标签,节点号");
            return state->error->code;
        }
        if (!ccx_parse_int64(fields[2], &node_id)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD P?NP 的第三字段必须为整数节点号");
            return state->error->code;
        }
        pressure_node_index = ccx_model_find_node(state->model, node_id);
        if (pressure_node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD P?NP 引用了不存在的节点：%" PRId64,
                          node_id);
            return state->error->code;
        }
    } else if (centrifugal) {
        if (count != 9 ||
            !ccx_parse_double(fields[2], &omega_squared) ||
            !ccx_parse_double(fields[3], &center[0]) ||
            !ccx_parse_double(fields[4], &center[1]) ||
            !ccx_parse_double(fields[5], &center[2]) ||
            !ccx_parse_double(fields[6], &axis[0]) ||
            !ccx_parse_double(fields[7], &axis[1]) ||
            !ccx_parse_double(fields[8], &axis[2])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD CENTRIF 需要 9 个有限数字字段："
                          "单元或集合,CENTRIF,ω²,x0,y0,z0,ax,ay,az");
            return state->error->code;
        }
        if (!(omega_squared > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD CENTRIF 的 ω² 必须为正的有限数");
            return state->error->code;
        }
    } else if (count < 3 || !ccx_parse_double(fields[2], &magnitude)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 数据行需要 单元或集合,类型,幅值");
        return state->error->code;
    }
    gravity = ccx_names_equal(label, "GRAV");
    is_shell_pressure = ccx_names_equal(label, "P");
    if (is_pressure_node) {
        /* P?NP 的载荷值在分析装配时由节点约束取值。 */
    } else if (newton) {
        /* NEWTON 数据行已在上方完成字段、选项、常数和分析步校验。 */
    } else if (gravity) {
        if (count != 6 ||
            !ccx_parse_double(fields[3], &direction[0]) ||
            !ccx_parse_double(fields[4], &direction[1]) ||
            !ccx_parse_double(fields[5], &direction[2])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD GRAV 需要 集合或单元,GRAV,幅值,dx,dy,dz");
            return state->error->code;
        }
    } else if (!centrifugal && count == 3 &&
               (label[0] == 'P' || label[0] == 'p') &&
               label[1] >= '1' && label[1] <= '6' && label[2] == '\0') {
        face = label[1] - '0';
    } else if (!centrifugal && !(is_shell_pressure && count == 3)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DLOAD 不支持载荷类型：%s", label);
        return state->error->code;
    }
    if (ccx_parse_int64(fields[0], &target_id)) {
        element_index = ccx_model_find_element(state->model, target_id);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD 引用了不存在的单元：%" PRId64, target_id);
            return state->error->code;
        }
        element = &state->model->elements[element_index];
        if (is_pressure_node) {
            return apply_pressure_node_to_element(
                state, element, face, pressure_node_index);
        }
        status = apply_dload_to_element(state, element, centrifugal, label,
                                        face, magnitude, direction, gravity,
                                        newton, omega_squared, center, axis);
        return status;
    }
    set_index = ccx_model_find_element_set(state->model, fields[0]);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 引用了不存在的单元集合：%s", fields[0]);
        return state->error->code;
    }
    if (state->model->element_sets[set_index].count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 引用的单元集合为空：%s", fields[0]);
        return state->error->code;
    }
    for (i = 0; i < (size_t)state->model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            state->model, state->model->element_sets[set_index].ids[i]);
        element = &state->model->elements[element_index];
        if (is_pressure_node) {
            status = apply_pressure_node_to_element(
                state, element, face, pressure_node_index);
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        status = apply_dload_to_element(state, element, centrifugal, label,
                                        face, magnitude, direction, gravity,
                                        newton, omega_squared, center, axis);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *DSLOAD 一行数据：表面名,P,压力值。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 只支持载荷标签 P（大小写不敏感）；其他标签按未支持报错。压力和表面校验
 * 由 ccx_model_add_surface_pressure 完成，并把逐单元压力记录关联当前振幅。
 */
int parse_dsload_data(CcxParserState *state, char *fields[], int count)
{
    const char *label;
    ccx_int surface_index;
    double pressure;
    int status;

    if (count < 2) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 数据行需要 表面名,P,压力值");
        return state->error->code;
    }
    label = fields[1];
    if (!ccx_names_equal(label, "P")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DSLOAD 不支持载荷标签 %s（只支持 P）", label);
        return state->error->code;
    }
    if (count != 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 数据行需要且只能有 3 个字段：表面名,P,压力值");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[2], &pressure) || !isfinite(pressure)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 压力值必须为有限数");
        return state->error->code;
    }
    surface_index = ccx_model_find_surface(state->model, fields[0]);
    if (surface_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 引用了不存在的表面：%s", fields[0]);
        return state->error->code;
    }
    status = ccx_model_add_surface_pressure_case(
        state->model, surface_index, pressure, state->load_amplitude,
        state->load_case, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 解析 *KINEMATIC 的自由度范围数据行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_kinematic_data(CcxParserState *state, char *fields[],
                                int count)
{
    ccx_int first;
    ccx_int last;
    int d;

    if (count < 1 || count > 2 ||
        !ccx_parse_int64(fields[0], &first) ||
        (count == 2 && !ccx_parse_int64(fields[1], &last))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 数据行需要 起始自由度[,终止自由度]");
        return state->error->code;
    }
    if (count == 1) {
        last = first;
    }
    if (first < 1 || first > 6 || last < first || last > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 自由度范围必须位于 1 到 6");
        return state->error->code;
    }
    if (state->coupling_orientation_index != CCX_INDEX_NONE && last > 3) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "方向运动耦合仅支持平动自由度 1 到 3");
        return state->error->code;
    }
    for (d = (int)first; d <= (int)last; ++d) {
        if (state->kinematic_dofs[d - 1]) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*KINEMATIC 自由度范围重复定义");
            return state->error->code;
        }
    }
    for (d = (int)first; d <= (int)last; ++d) {
        state->kinematic_dofs[d - 1] = 1;
    }
    return CCX_OK;
}

/*
 * 向节点或节点集合写入一条初始位移或初始速度记录。
 * state：解析器状态；target：节点号或节点集合名称；dof：整体自由度；
 * value：初始值；velocity：1 速度，0 位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点不存在或内存不足返回相应错误码。
 */
static int apply_initial_motion_target(CcxParserState *state,
                                        const char *target, int dof,
                                        double value, int velocity,
                                        CcxError *error)
{
    ccx_int id;
    ccx_int node_index;
    ccx_int set_index;
    size_t i;
    int status;

    if (ccx_parse_int64(target, &id)) {
        node_index = ccx_model_find_node(state->model, id);
        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, state->line,
                          "初始条件引用了不存在的节点：%" PRId64, id);
            return error->code;
        }
        if (velocity) {
            status = ccx_analysis_spec_add_initial_velocity(
                state->spec, node_index, dof, value, error);
        } else {
            status = ccx_analysis_spec_add_initial_displacement(
                state->spec, node_index, dof, value, error);
        }
        stamp_error_line(state);
        return status;
    }
    set_index = ccx_model_find_node_set(state->model, target);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "初始条件引用了不存在的节点集合：%s", target);
        return error->code;
    }
    if (state->model->node_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, state->line,
                      "初始条件引用的节点集合为空：%s", target);
        return error->code;
    }
    for (i = 0; i < (size_t)state->model->node_sets[set_index].count; ++i) {
        node_index = ccx_model_find_node(
            state->model, state->model->node_sets[set_index].ids[i]);
        if (velocity) {
            status = ccx_analysis_spec_add_initial_velocity(
                state->spec, node_index, dof, value, error);
        } else {
            status = ccx_analysis_spec_add_initial_displacement(
                state->spec, node_index, dof, value, error);
        }
        stamp_error_line(state);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=DISPLACEMENT/VELOCITY 的一行数据。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，格式或范围错误返回相应错误码。
 */
static int parse_initial_motion_data(CcxParserState *state, char *fields[],
                                     int count)
{
    ccx_int dof_value;
    double value;
    int velocity = (state->initial_condition_type == 2) ? 1 : 0;

    if (count != 3 || !ccx_parse_int64(fields[1], &dof_value) ||
        dof_value < 1 || dof_value > 6 ||
        !ccx_parse_double(fields[2], &value)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 运动数据需要 节点或集合,自由度,初值，"
                      "自由度范围为 1 到 6");
        return state->error->code;
    }
    return apply_initial_motion_target(state, fields[0], (int)dof_value, value,
                                      velocity, state->error);
}

/*
 * 按当前 *INITIAL CONDITIONS 类型解析温度、位移或速度数据行。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_initial_condition_data(CcxParserState *state, char *fields[],
                                        int count)
{
    if (state->initial_condition_type == 3) {
        return parse_initial_plastic_strain_data(state, fields, count);
    }
    if (state->initial_condition_type == 4) {
        return parse_initial_stress_data(state, fields, count);
    }
    if (state->initial_condition_type == 1 ||
        state->initial_condition_type == 2) {
        return parse_initial_motion_data(state, fields, count);
    }
    return parse_initial_temperature_data(state, fields, count);
}

/*
 * 解析 *BOUNDARY 的 OP 选项：支持大小写不敏感的 OP=NEW、OP=MOD 以及
 * 无等号的紧凑写法 OPNEW、OPMOD；拒绝空值、未知值、带值紧凑写法和
 * 多个 OP 选项重复冲突。
 * state：解析器状态；keyword：关键字结构；op_new：输出 1 表示 NEW，
 * 0 表示 MOD；op_defined：输出是否显式给出 OP 选项。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int parse_boundary_op(CcxParserState *state, const CcxKeyword *keyword,
                             int *op_new, int *op_defined)
{
    int found = 0;
    int new_mode = 0;
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];
        const char *value = keyword->option_value[i];
        int current_new;

        if (ccx_names_equal(name, "OP")) {
            if (value == NULL || *value == '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*BOUNDARY 的 OP 选项必须给出 NEW 或 MOD");
                return state->error->code;
            }
            if (ccx_names_equal(value, "NEW")) {
                current_new = 1;
            } else if (ccx_names_equal(value, "MOD")) {
                current_new = 0;
            } else {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*BOUNDARY 的 OP 选项只支持 NEW 或 MOD：%s",
                              value);
                return state->error->code;
            }
        } else if (ccx_names_equal(name, "OPNEW") ||
                   ccx_names_equal(name, "OPMOD")) {
            if (value != NULL && *value != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*BOUNDARY 的 %s 选项不接受取值：%s", name,
                              value);
                return state->error->code;
            }
            current_new = ccx_names_equal(name, "OPNEW") ? 1 : 0;
        } else {
            continue;
        }
        if (found) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 的 OP 选项重复给出");
            return state->error->code;
        }
        found = 1;
        new_mode = current_new;
    }
    *op_new = new_mode;
    *op_defined = found;
    return CCX_OK;
}

/*
 * 拒绝 *CLOAD、*DLOAD 或 *DSLOAD 上的 OP 选项，本阶段集中力与分布载荷
 * 的 OP=NEW/OP=MOD 尚未实现，必须明确报错而非静默忽略。
 * state：解析器状态；keyword：关键字结构；keyword_name：关键字名称。
 * 返回值：发现 OP 选项返回 CCX_ERR_UNSUPPORTED，否则返回 CCX_OK。
 */
static int reject_load_op_option(CcxParserState *state,
                                 const CcxKeyword *keyword,
                                 const char *keyword_name)
{
    int i;

    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];

        if (ccx_names_equal(name, "OP") ||
            ccx_names_equal(name, "OPNEW") ||
            ccx_names_equal(name, "OPMOD")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "%s 的 OP=NEW/OP=MOD 选项尚未支持", keyword_name);
            return state->error->code;
        }
    }
    return CCX_OK;
}

/*
 * 处理 *BOUNDARY 关键字：解析 AMPLITUDE 与 OP=NEW/OP=MOD 并开始约束数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_boundary(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE", "FIXED", "OP",
                                          "OPNEW", "OPMOD"};
    const char *amplitude_name;
    const char *fixed_text;
    ccx_int amplitude_index = CCX_INDEX_NONE;
    int op_new = 0;
    int op_defined = 0;
    int fixed = 0;
    int in_heat;
    int in_coupled;
    int in_steady;
    int in_modal_dynamic;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    status = parse_boundary_op(state, keyword, &op_new, &op_defined);
    if (status != CCX_OK) {
        return status;
    }
    in_steady = (state->spec->has_steady_state && state->spec->has_step &&
                 !state->spec->step_closed) ? 1 : 0;
    in_modal_dynamic = (state->spec->has_modal_dynamic &&
                        state->spec->has_step &&
                        !state->spec->step_closed) ? 1 : 0;
    in_heat = (state->spec->has_heat && state->spec->has_step &&
               !state->spec->step_closed) ? 1 : 0;
    in_coupled = (state->spec->has_coupled && state->spec->has_step &&
                  !state->spec->step_closed) ? 1 : 0;
    fixed_text = find_option(keyword, "FIXED");
    if (fixed_text != NULL) {
        if (*fixed_text != '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 的 FIXED 选项不接受取值");
            return state->error->code;
        }
        if (in_heat || in_coupled || in_steady || in_modal_dynamic ||
            !state->spec->has_step || state->spec->step_closed ||
            !state->spec->nlgeom ||
            state->spec->step_count < 2 ||
            !state->spec->preload_from_static ||
            !state->spec->preload_nlgeom ||
            state->spec->perturbation || state->spec->has_dynamic ||
            state->spec->has_frequency || state->spec->has_buckle ||
            state->spec->has_visco) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*BOUNDARY,FIXED 仅支持多步 NLGEOM 静力分析步"
                          "且需要前一分析步");
            return state->error->code;
        }
        if (find_option(keyword, "AMPLITUDE") != NULL) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*BOUNDARY,FIXED 不支持 AMPLITUDE 选项");
            return state->error->code;
        }
        fixed = 1;
    }
    if (op_new && in_steady) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*BOUNDARY,OP=NEW 不支持用于稳态频响分析步");
        return state->error->code;
    }
    if (op_new && in_modal_dynamic) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*BOUNDARY,OP=NEW 不支持用于模态动力分析步");
        return state->error->code;
    }
    if (state->spec->has_steady_state && state->spec->has_step &&
        !state->spec->step_closed &&
        state->spec->steady_state_harmonic != 0 &&
        find_option(keyword, "AMPLITUDE") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "稳态频响 HARMONIC=YES 指定位移不支持振幅"
                      "（*BOUNDARY,AMPLITUDE）");
        return state->error->code;
    }
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        if (in_heat) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "稳态热传导不支持 *BOUNDARY,AMPLITUDE");
            return state->error->code;
        }
        if (in_coupled) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "耦合温度-位移暂不支持 *BOUNDARY,AMPLITUDE");
            return state->error->code;
        }
        if (state->spec->has_modal_dynamic && state->spec->step_count >= 3) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "多步模态动力暂不支持步内 *BOUNDARY,AMPLITUDE");
            return state->error->code;
        }
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*BOUNDARY 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
    }
    state->boundary_amplitude = amplitude_index;
    state->boundary_op_new = op_new;
    state->boundary_op_defined = op_defined;
    state->boundary_fixed = fixed;
    if (op_new) {
        if (in_heat) {
            ccx_analysis_spec_clear_thermal_boundaries(state->spec);
        } else if (in_coupled) {
            ccx_analysis_spec_clear_thermal_boundaries(state->spec);
            ccx_model_clear_constraints(state->model);
        } else {
            ccx_model_clear_constraints(state->model);
        }
    }
    begin_block(state, BLOCK_BOUNDARY);
    return CCX_OK;
}

/*
 * 处理 *AMPLITUDE 关键字：建立按分析步时间插值的载荷振幅曲线。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、名称、振幅重复或 TIME 选项无效返回
 * 相应错误码。
 */
int handle_amplitude(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NAME", "TIME"};
    const char *name;
    const char *time_option;
    ccx_int amplitude_index;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*AMPLITUDE 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    name = find_option(keyword, "NAME");
    if (name == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*AMPLITUDE 缺少 NAME 选项");
        return state->error->code;
    }
    time_option = find_option(keyword, "TIME");
    if (time_option != NULL &&
        !ccx_names_equal(time_option, "STEP TIME") &&
        !ccx_names_equal(time_option, "TOTAL TIME")) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*AMPLITUDE,TIME 只支持 STEP TIME 或 TOTAL TIME");
        return state->error->code;
    }
    status = ccx_model_add_amplitude(state->model, name, &amplitude_index,
                                     state->error);
    stamp_error_line(state);
    if (status != CCX_OK) {
        return status;
    }
    state->model->amplitudes[amplitude_index].total_time =
        (time_option != NULL &&
         ccx_names_equal(time_option, "TOTAL TIME"))
            ? 1
            : 0;
    state->active_amplitude = amplitude_index;
    begin_block(state, BLOCK_AMPLITUDE);
    return CCX_OK;
}

/*
 * 处理 *INITIAL CONDITIONS 关键字：支持温度和动力学位移/速度初值。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_initial_conditions(CcxParserState *state,
                                     const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"TYPE", "USER"};
    const char *type;
    int has_user;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    type = find_option(keyword, "TYPE");
    if (type == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL CONDITIONS 缺少 TYPE 选项");
        return state->error->code;
    }
    has_user = (find_option(keyword, "USER") != NULL) ? 1 : 0;
    if (ccx_names_equal(type, "TEMPERATURE")) {
        if (has_user) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*INITIAL CONDITIONS USER 选项仅用于 TYPE=STRESS "
                          "且 sigini 用户子程序尚未支持");
            return state->error->code;
        }
        state->initial_condition_type = 0;
    } else if (ccx_names_equal(type, "DISPLACEMENT")) {
        if (has_user) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*INITIAL CONDITIONS USER 选项仅用于 TYPE=STRESS "
                          "且 sigini 用户子程序尚未支持");
            return state->error->code;
        }
        state->initial_condition_type = 1;
    } else if (ccx_names_equal(type, "VELOCITY")) {
        if (has_user) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*INITIAL CONDITIONS USER 选项仅用于 TYPE=STRESS "
                          "且 sigini 用户子程序尚未支持");
            return state->error->code;
        }
        state->initial_condition_type = 2;
    } else if (input_option_matches_compact(type, "PLASTICSTRAIN")) {
        if (has_user) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*INITIAL CONDITIONS USER 选项仅用于 TYPE=STRESS "
                          "且 sigini 用户子程序尚未支持");
            return state->error->code;
        }
        state->initial_condition_type = 3;
    } else if (input_option_matches_compact(type, "STRESS")) {
        if (has_user) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*INITIAL CONDITIONS,TYPE=STRESS,USER（sigini "
                          "用户子程序）尚未支持");
            return state->error->code;
        }
        state->initial_condition_type = 4;
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL CONDITIONS 只支持 TYPE=TEMPERATURE、"
                      "TYPE=DISPLACEMENT、TYPE=VELOCITY、"
                      "TYPE=PLASTIC STRAIN 和 TYPE=STRESS");
        return state->error->code;
    }
    begin_block(state, BLOCK_INITIAL_CONDITIONS);
    return CCX_OK;
}

/*
 * 处理 *TEMPERATURE 关键字：要求位于未结束的静力步内。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_temperature(CcxParserState *state,
                              const CcxKeyword *keyword)
{
    int status;

    if (!state->spec->has_step || !state->spec->has_static ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TEMPERATURE 必须位于未结束的 *STATIC 分析步内");
        return state->error->code;
    }
    if (state->spec->static_two_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步线性静力不支持温度载荷");
        return state->error->code;
    }
    if (state->spec->static_two_step_nlgeom &&
        state->model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "两步几何非线性静力不支持温度载荷");
        return state->error->code;
    }
    if (state->spec->nlgeom && state->spec->step_count >= 3 &&
        state->spec->preload_from_static &&
        state->spec->preload_nlgeom &&
        state->model->contact_pair_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步几何非线性静力不支持温度载荷");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    begin_block(state, BLOCK_TEMPERATURE);
    return CCX_OK;
}

/*
 * 处理 *DLOAD 关键字：要求位于未结束的分析步内，解析 AMPLITUDE 与
 * LOAD CASE 选项并开始载荷数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_dload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE", "LOAD CASE",
                                          "LOADCASE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    status = reject_load_op_option(state, keyword, "*DLOAD");
    if (status != CCX_OK) {
        return status;
    }
    state->dload_amplitude_given = 0;
    state->dload_load_case_given = 0;
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic || state->spec->has_modal_dynamic ||
          state->spec->has_steady_state) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE、*MODAL DYNAMIC 或 *STEADY STATE DYNAMICS "
                      "分析步内");
        return state->error->code;
    }
    if (nlgeom_multistep_active(state) &&
        (find_option(keyword, "LOAD CASE") != NULL ||
         find_option(keyword, "LOADCASE") != NULL)) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "多步几何非线性静力 *DLOAD 不支持 LOAD CASE 选项");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    status = parse_load_case_options(state, keyword, "*DLOAD",
                                     &state->load_case);
    if (status != CCX_OK) {
        return status;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
        state->dload_amplitude_given = 1;
    }
    state->dload_load_case_given =
        (find_option(keyword, "LOAD CASE") != NULL ||
         find_option(keyword, "LOADCASE") != NULL)
            ? 1
            : 0;
    begin_block(state, BLOCK_DLOAD);
    return CCX_OK;
}

/*
 * 处理 *DSLOAD 关键字：要求位于未结束的静力、屈曲或动力步内，
 * 支持与 *DLOAD 相同的 AMPLITUDE、LOAD CASE 选项和位置规则。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_dsload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE", "LOAD CASE",
                                          "LOADCASE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    status = reject_load_op_option(state, keyword, "*DSLOAD");
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic || state->spec->has_modal_dynamic ||
          state->spec->has_steady_state) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DSLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE、*MODAL DYNAMIC 或 *STEADY STATE DYNAMICS "
                      "分析步内");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    status = parse_load_case_options(state, keyword, "*DSLOAD",
                                     &state->load_case);
    if (status != CCX_OK) {
        return status;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DSLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
    }
    begin_block(state, BLOCK_DSLOAD);
    return CCX_OK;
}

/*
 * 处理 *KINEMATIC 关键字：校验其紧跟 *COUPLING 并开始读取自由度范围。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_kinematic(CcxParserState *state, const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->coupling_pending) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*KINEMATIC 必须紧跟在 *COUPLING 之后");
        return state->error->code;
    }
    state->coupling_pending = 0;
    state->kinematic_dofs[0] = 0;
    state->kinematic_dofs[1] = 0;
    state->kinematic_dofs[2] = 0;
    state->kinematic_dofs[3] = 0;
    state->kinematic_dofs[4] = 0;
    state->kinematic_dofs[5] = 0;
    begin_block(state, BLOCK_KINEMATIC);
    return CCX_OK;
}

/*
 * 处理 *CLOAD 关键字：要求位于已开始分析步内，解析 AMPLITUDE 与
 * LOAD CASE 选项并开始载荷数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_cload(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"AMPLITUDE", "LOAD CASE",
                                          "LOADCASE"};
    const char *amplitude_name;
    ccx_int amplitude_index;
    int status;

    status = reject_load_op_option(state, keyword, "*CLOAD");
    if (status != CCX_OK) {
        return status;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step ||
        !(state->spec->has_static || state->spec->has_buckle ||
          state->spec->has_dynamic || state->spec->has_modal_dynamic ||
          state->spec->has_steady_state ||
          (state->spec->has_frequency &&
           state->spec->frequency_storage)) ||
        state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CLOAD 必须位于未结束的 *STATIC、*DYNAMIC 或 "
                      "*BUCKLE、*MODAL DYNAMIC 或 *STEADY STATE DYNAMICS "
                      "分析步内");
        return state->error->code;
    }
    status = parse_load_case_options(state, keyword, "*CLOAD",
                                     &state->load_case);
    if (status != CCX_OK) {
        return status;
    }
    state->load_amplitude = CCX_INDEX_NONE;
    amplitude_name = find_option(keyword, "AMPLITUDE");
    if (amplitude_name != NULL) {
        amplitude_index = ccx_model_find_amplitude(state->model,
                                                   amplitude_name);
        if (amplitude_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CLOAD 引用了不存在的振幅：%s", amplitude_name);
            return state->error->code;
        }
        state->load_amplitude = amplitude_index;
    }
    begin_block(state, BLOCK_CLOAD);
    return CCX_OK;
}
