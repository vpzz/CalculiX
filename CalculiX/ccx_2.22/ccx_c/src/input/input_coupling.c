/*
 * 输入解析：input_coupling 源文件。
 * 处理 *COUPLING 后的 *DISTRIBUTING 关键字与数据行。
 */

#include "input_internal.h"

/*
 * 处理 *DISTRIBUTING 关键字：校验其紧跟 *COUPLING、位于 *STEP 前且
 * 不带不支持的选项，并开始读取参考节点转动自由度数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_distributing(CcxParserState *state, const CcxKeyword *keyword)
{
    int i;
    int status;

    if (!state->coupling_pending) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 必须紧跟在 *COUPLING 之后");
        return state->error->code;
    }
    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*DISTRIBUTING 必须位于 *STEP 之前");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *name = keyword->option_name[i];

        if (ccx_names_equal(name, "CYCLIC SYMMETRY") ||
            ccx_names_equal(name, "CYCLICSYMMETRY")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*DISTRIBUTING 的 CYCLIC SYMMETRY 选项尚未支持");
            return state->error->code;
        }
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "关键字 *DISTRIBUTING 不支持选项 %s", name);
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    state->coupling_pending = 0;
    state->distributing_rotational_mask = 0;
    begin_block(state, BLOCK_DISTRIBUTING);
    return CCX_OK;
}

/*
 * 解析一行 *DISTRIBUTING 数据：选择参考节点转动自由度 4～6 的范围。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；非整数、越界、范围逆序或重复自由度报错。
 */
int parse_distributing_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int first;
    ccx_int last;
    int d;

    if (count < 1 || count > 2 ||
        !ccx_parse_int64(fields[0], &first) ||
        (count == 2 && !ccx_parse_int64(fields[1], &last))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 数据行需要 起始自由度[,终止自由度]");
        return state->error->code;
    }
    if (count == 1) {
        last = first;
    }
    if (first < 4 || first > 6 || last < 4 || last > 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 自由度范围必须位于 4 到 6");
        return state->error->code;
    }
    if (last < first) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DISTRIBUTING 自由度范围逆序");
        return state->error->code;
    }
    for (d = (int)first; d <= (int)last; ++d) {
        if ((state->distributing_rotational_mask & (1 << (d - 4))) != 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DISTRIBUTING 自由度重复定义：%d", d);
            return state->error->code;
        }
    }
    for (d = (int)first; d <= (int)last; ++d) {
        state->distributing_rotational_mask |= 1 << (d - 4);
    }
    return CCX_OK;
}

/*
 * 在 *DISTRIBUTING 数据块结束时计算并提交分布耦合定义。
 * state：解析器状态；line：数据块起始行号。
 * 返回值：成功返回 CCX_OK，几何、冲突或内存错误返回相应错误码。
 */
int finish_distributing_block(CcxParserState *state, size_t line)
{
    int status;

    status = ccx_model_add_distributing_coupling(
        state->model, state->coupling_name, state->coupling_ref_node,
        state->coupling_surface, state->distributing_rotational_mask,
        state->error);
    if (status != CCX_OK && state->error->line == 0) {
        state->error->line = line;
    }
    return status;
}

/*
 * 校验分析请求中的温度、初始条件、预载与指定位移覆盖没有作用在
 * 分布耦合参考节点上。
 * state：解析器状态。
 * 返回值：有效返回 CCX_OK，否则返回明确错误码。
 */
int validate_distributing_spec_uses(CcxParserState *state)
{
    size_t i;

    for (i = 0; i < (size_t)state->spec->temperature_count; ++i) {
        ccx_int node = state->spec->temperatures[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->preload_temperature_count; ++i) {
        ccx_int node = state->spec->preload_temperatures[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->initial_displacement_count; ++i) {
        ccx_int node = state->spec->initial_displacements[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "初始位移不能作用于分布耦合参考节点：节点 %" PRId64,
                          state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->initial_velocity_count; ++i) {
        ccx_int node = state->spec->initial_velocities[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "初始速度不能作用于分布耦合参考节点：节点 %" PRId64,
                          state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->preload_load_count; ++i) {
        ccx_int node = state->spec->preload_loads[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "分布耦合参考节点上存在未转换的预载集中载荷：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    for (i = 0; i < (size_t)state->spec->steady_boundary_override_count;
         ++i) {
        ccx_int node = state->spec->steady_boundary_overrides[i].node_index;
        if (node >= 0 && node < state->model->node_count &&
            ccx_model_find_distributing_coupling_by_ref(state->model,
                                                        node) !=
                CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "指定位移覆盖不能作用于分布耦合参考节点：节点 %"
                          PRId64, state->model->nodes[node].id);
            return state->error->code;
        }
    }
    return CCX_OK;
}
