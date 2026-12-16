/*
 * 输入解析：*TIME POINTS 命名时间点集。
 */

#include "input_internal.h"

/*
 * 处理 *TIME POINTS 关键字：校验选项与位置，创建空时间点集并开始数据块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、选项或名称错误返回相应错误码。
 */
int handle_time_points(CcxParserState *state, const CcxKeyword *keyword)
{
    const char *name = NULL;
    int generate = 0;
    int i;
    ccx_int index;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 必须位于所有 *STEP 定义之前");
        return state->error->code;
    }
    for (i = 0; i < keyword->option_count; ++i) {
        const char *option = keyword->option_name[i];
        const char *value = keyword->option_value[i];

        if (ccx_names_equal(option, "NAME")) {
            name = value;
        } else if (ccx_names_equal(option, "GENERATE")) {
            if (*value != '\0') {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*TIME POINTS 的 GENERATE 选项不接受取值");
                return state->error->code;
            }
            generate = 1;
        } else if (ccx_names_equal(option, "TIME")) {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TIME POINTS 的 TIME=%s 选项本阶段尚未实现",
                          *value != '\0' ? value : "(空)");
            return state->error->code;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TIME POINTS 不支持选项 %s", option);
            return state->error->code;
        }
    }
    if (name == NULL || *name == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 缺少非空的 NAME 选项");
        return state->error->code;
    }
    if (strlen(name) >= sizeof(state->spec->time_point_sets[0].name)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 的 NAME 过长");
        return state->error->code;
    }
    status = ccx_analysis_spec_add_time_point_set(state->spec, name, &index,
                                                  state->error);
    if (status != CCX_OK) {
        state->error->line = state->line;
        return status;
    }
    state->active_time_point_set = index;
    state->time_point_generate = generate;
    begin_block(state, BLOCK_TIME_POINTS);
    return CCX_OK;
}

/*
 * 解析 *TIME POINTS 的一行数据：普通模式读取 1 到 8 个时间值，
 * GENERATE 模式读取起始时间、终止时间和增量并生成含端点的时间序列。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段、数值、顺序或内存错误返回相应错误码。
 */
int parse_time_points_data(CcxParserState *state, char *fields[], int count)
{
    ccx_int set_index = state->active_time_point_set;
    int status;
    int i;

    if (set_index == CCX_INDEX_NONE ||
        set_index >= state->spec->time_point_set_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 数据行缺少有效集合上下文");
        return state->error->code;
    }
    if (state->time_point_generate) {
        double start;
        double stop;
        double increment;
        double ratio;
        ccx_int full_steps;
        ccx_int k;
        const CcxTimePointSet *set;

        if (state->block_data_count >= 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS,GENERATE 只允许一行数据");
            return state->error->code;
        }
        if (count != 3) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS,GENERATE 数据行需要 3 个字段："
                          "起始时间,终止时间,增量");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[0], &start) || !isfinite(start) ||
            start < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS,GENERATE 起始时间必须为非负有限数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[1], &stop) || !isfinite(stop) ||
            stop < start) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS,GENERATE 终止时间必须为不小于起始时间"
                          "的有限数");
            return state->error->code;
        }
        if (!ccx_parse_double(fields[2], &increment) ||
            !isfinite(increment) || !(increment > 0.0)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS,GENERATE 增量必须为正的有限数");
            return state->error->code;
        }
        ratio = (stop - start) / increment;
        if (!isfinite(ratio) || ratio > 1.0e7) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "*TIME POINTS,GENERATE 生成的时间点过多");
            return state->error->code;
        }
        full_steps = (ccx_int)floor(ratio);
        status = ccx_analysis_spec_add_time_point(state->spec, set_index,
                                                  start, state->error);
        if (status != CCX_OK) {
            state->error->line = state->line;
            return status;
        }
        for (k = 1; k <= full_steps; ++k) {
            double value = start + (double)k * increment;

            if (!(value < stop)) {
                break;
            }
            status = ccx_analysis_spec_add_time_point(
                state->spec, set_index, value, state->error);
            if (status != CCX_OK) {
                state->error->line = state->line;
                return status;
            }
        }
        set = &state->spec->time_point_sets[set_index];
        if (set->count == 0 ||
            set->values[set->count - 1] < stop) {
            status = ccx_analysis_spec_add_time_point(
                state->spec, set_index, stop, state->error);
            if (status != CCX_OK) {
                state->error->line = state->line;
                return status;
            }
        }
        return CCX_OK;
    }
    if (count < 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 数据行为空");
        return state->error->code;
    }
    if (count > 8) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TIME POINTS 每行最多允许 8 个时间值");
        return state->error->code;
    }
    for (i = 0; i < count; ++i) {
        double value;

        if (!ccx_parse_double(fields[i], &value) || !isfinite(value) ||
            value < 0.0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TIME POINTS 时间值必须为非负有限数");
            return state->error->code;
        }
        status = ccx_analysis_spec_add_time_point(
            state->spec, set_index, value, state->error);
        if (status != CCX_OK) {
            state->error->line = state->line;
            return status;
        }
    }
    return CCX_OK;
}

/*
 * *TIME POINTS 块结束检查：普通模式至少一行数据，GENERATE 模式恰好一行，
 * 且集合至少包含一个时间点。
 * state：解析器状态；line：块起始行号。
 * 返回值：有效返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
int finish_time_points_block(CcxParserState *state, size_t line)
{
    ccx_int set_index = state->active_time_point_set;
    const CcxTimePointSet *set;

    if (state->block_data_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*TIME POINTS 缺少数据行");
        return state->error->code;
    }
    if (state->time_point_generate && state->block_data_count != 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*TIME POINTS,GENERATE 需要且只能有一行数据");
        return state->error->code;
    }
    if (set_index == CCX_INDEX_NONE ||
        set_index >= state->spec->time_point_set_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*TIME POINTS 集合内部状态无效");
        return state->error->code;
    }
    set = &state->spec->time_point_sets[set_index];
    if (set->count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*TIME POINTS 集合至少需要一个时间点");
        return state->error->code;
    }
    return CCX_OK;
}
