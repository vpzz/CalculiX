/*
 * 输入解析：input_controls 源文件。
 * 解析 *CONTROLS,PARAMETERS=TIME INCREMENTATION、FIELD 与 LINE SEARCH
 * 控制参数。
 */

#include "input_internal.h"

/*
 * 处理 *CONTROLS 关键字，接受 PARAMETERS=TIME INCREMENTATION、
 * PARAMETERS=FIELD 与 PARAMETERS=LINE SEARCH。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；缺少或未知参数值、关键字位于 *STEP 之后时返回错误码。
 */
int handle_controls(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"PARAMETERS"};
    const char *parameters;
    int i;
    int status;

    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    parameters = find_option(keyword, "PARAMETERS");
    if (parameters == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTROLS 需要 PARAMETERS=TIME INCREMENTATION 选项");
        return state->error->code;
    }
    if (ccx_names_equal(parameters, "TIME INCREMENTATION")) {
        state->spec->controls_time_incrementation = 1;
        state->spec->controls_line_search_defined = 0;
        state->spec->controls_field_defined = 0;
        state->spec->controls_i0 = 0;
        for (i = 0; i < 8; ++i) {
            state->spec->controls_integer[i] = 0;
            state->spec->controls_real[i] = 0.0;
        }
    } else if (ccx_names_equal(parameters, "LINE SEARCH") ||
               ccx_names_equal(parameters, "LINESEARCH")) {
        state->spec->controls_line_search_defined = 1;
        state->spec->controls_field_defined = 0;
        state->spec->controls_line_search[0] = 1.5;
        state->spec->controls_line_search[1] = 0.25;
        state->spec->controls_line_search[2] = 1.01;
        state->spec->controls_line_search[3] = 1.0;
        state->spec->controls_line_search[4] = 1.0;
    } else if (ccx_names_equal(parameters, "FIELD")) {
        static const double defaults[8] = {
            0.005, 0.01, 0.0, 0.0, 0.02, 1.0e-5, 1.0e-3, 1.0e-8
        };

        state->spec->controls_time_incrementation = 0;
        state->spec->controls_line_search_defined = 0;
        state->spec->controls_field_defined = 1;
        for (i = 0; i < 8; ++i) {
            state->spec->controls_field[i] = defaults[i];
        }
    } else {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*CONTROLS 仅支持 PARAMETERS=TIME INCREMENTATION 或 "
                      "PARAMETERS=FIELD 或 PARAMETERS=LINE SEARCH，不支持 %s",
                      parameters);
        return state->error->code;
    }
    begin_block(state, BLOCK_CONTROLS);
    return CCX_OK;
}

/*
 * 解析 *CONTROLS 的数据行：TIME INCREMENTATION 读取最多两行整数/实数
 * 控制参数，FIELD 读取最多一行八个实数控制参数（空字段保留默认），
 * LINE SEARCH 读取最多一行五个实数控制参数（空字段保留默认）。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；字段过多、非整数第一行、非有限参数或超出行数
 * 限制时返回相应错误码。
 */
int parse_controls_data(CcxParserState *state, char *fields[], int count)
{
    double value;
    int i;

    if (state->spec->controls_field_defined) {
        if (state->block_data_count >= 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTROLS,PARAMETERS=FIELD 最多一行数据");
            return state->error->code;
        }
        if (count < 1 || count > 8) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTROLS,PARAMETERS=FIELD 数据行需要 1 到 8 个参数");
            return state->error->code;
        }
        for (i = 0; i < count && i < 8; ++i) {
            if (fields[i] == NULL || fields[i][0] == '\0') {
                continue;
            }
            if (!ccx_parse_double(fields[i], &value) ||
                !isfinite(value) || value < 0.0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CONTROLS FIELD 参数必须为非负有限实数");
                return state->error->code;
            }
            state->spec->controls_field[i] = value;
        }
        return CCX_OK;
    }
    if (state->spec->controls_line_search_defined) {
        if (state->block_data_count >= 1) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTROLS,PARAMETERS=LINE SEARCH 最多一行数据");
            return state->error->code;
        }
        if (count < 1 || count > 5) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTROLS,PARAMETERS=LINE SEARCH 数据行需要 1 到 "
                          "5 个参数");
            return state->error->code;
        }
        for (i = 0; i < count && i < 5; ++i) {
            if (fields[i] == NULL || fields[i][0] == '\0') {
                continue;
            }
            if (!ccx_parse_double(fields[i], &value) || !isfinite(value)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CONTROLS 线搜索参数必须为有限实数");
                return state->error->code;
            }
            state->spec->controls_line_search[i] = value;
        }
        return CCX_OK;
    }
    if (count < 1 || count > 8) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*CONTROLS 数据行需要 1 到 8 个参数");
        return state->error->code;
    }
    if (state->block_data_count == 0) {
        for (i = 0; i < count; ++i) {
            if (!ccx_parse_double(fields[i], &value) ||
                !isfinite(value) || value != floor(value) ||
                value < -2147483647.0 || value > 2147483647.0) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CONTROLS 时间增量第一行参数必须为整数");
                return state->error->code;
            }
            state->spec->controls_integer[i] = (int)value;
        }
        if (state->spec->controls_integer[0] < 0) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*CONTROLS 第一行 i0 不能为负数");
            return state->error->code;
        }
        state->spec->controls_i0 = state->spec->controls_integer[0];
        return CCX_OK;
    }
    if (state->block_data_count == 1) {
        for (i = 0; i < count; ++i) {
            if (!ccx_parse_double(fields[i], &value) || !isfinite(value)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*CONTROLS 时间增量第二行参数必须为有限实数");
                return state->error->code;
            }
            state->spec->controls_real[i] = value;
        }
        return CCX_OK;
    }
    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                  "*CONTROLS,PARAMETERS=TIME INCREMENTATION 最多两行数据");
    return state->error->code;
}
