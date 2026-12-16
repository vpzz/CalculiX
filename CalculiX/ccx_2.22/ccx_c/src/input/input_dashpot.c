/*
 * 输入解析：*DASHPOT 常值阻尼与频率相关阻尼表源文件。
 */

#include "input_internal.h"

/*
 * 复位当前 *DASHPOT 块的暂存频率表计数和模式，保留已分配缓冲区。
 * state：解析器状态；点计数与数据模式清零。无返回值。
 */
void dashpot_parser_reset(CcxParserState *state)
{
    state->dashpot_point_count = 0;
    state->dashpot_mode = 0;
}

/*
 * 把一行“系数,频率”追加到当前 *DASHPOT 块的暂存频率表。
 * state：解析器状态；coefficient：阻尼系数；frequency：频率；line：输入行号。
 * 要求系数与频率非负有限且频率相对上一点严格递增。
 * 返回值：成功返回 CCX_OK，数据或内存错误返回相应错误码。
 */
static int dashpot_append_point(CcxParserState *state, double coefficient,
                                double frequency, size_t line)
{
    CcxDashpotPoint *points;
    size_t new_capacity;

    if (!isfinite(coefficient) || coefficient < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*DASHPOT 频率表阻尼系数必须为非负有限数");
        return state->error->code;
    }
    if (!isfinite(frequency) || frequency < 0.0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*DASHPOT 频率表频率必须为非负有限数");
        return state->error->code;
    }
    if (state->dashpot_point_count > 0 &&
        !(frequency >
          state->dashpot_points[state->dashpot_point_count - 1].frequency)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*DASHPOT 频率表频率必须严格递增（不允许重复或递减）");
        return state->error->code;
    }
    if (state->dashpot_point_count == state->dashpot_point_capacity) {
        new_capacity = (state->dashpot_point_capacity == 0)
                           ? 8
                           : state->dashpot_point_capacity * 2;
        if (new_capacity < state->dashpot_point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, line,
                          "频率相关阻尼器表点数过大");
            return state->error->code;
        }
        points = (CcxDashpotPoint *)realloc(
            state->dashpot_points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, line,
                          "分配频率相关阻尼器表暂存数据失败");
            return state->error->code;
        }
        state->dashpot_points = points;
        state->dashpot_point_capacity = new_capacity;
    }
    state->dashpot_points[state->dashpot_point_count].coefficient =
        coefficient;
    state->dashpot_points[state->dashpot_point_count].frequency = frequency;
    ++state->dashpot_point_count;
    return CCX_OK;
}

/*
 * 解析 *DASHPOT 的自由度行、常值阻尼系数行或“系数,频率”频率表行。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 同一块内第一行非自由度数据决定模式：单字段为常值系数并立即写入模型，
 * 两字段为频率表暂存至块结束原子提交；混用、三字段温度及非法数值明确报错。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_dashpot_data(CcxParserState *state, char *fields[], int count)
{
    const CcxElementTypeInfo *info;
    ccx_int dof_value;
    double coefficient;
    double frequency;
    int status;
    int needs_dofs;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    if (info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 只能赋予阻尼器单元");
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_DASHPOT1 ||
                  info->type == CCX_ELEMENT_DASHPOT2);
    if (needs_dofs && !state->connection_has_dofs) {
        if (count < 1 || count > 2 ||
            !ccx_parse_int64(fields[0], &dof_value) ||
            dof_value < 1 || dof_value > 6) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 自由度行无效");
            return state->error->code;
        }
        state->connection_dof1 = (int)dof_value;
        if (info->type == CCX_ELEMENT_DASHPOT2) {
            if (count != 2 || !ccx_parse_int64(fields[1], &dof_value) ||
                dof_value < 1 || dof_value > 6) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "DASHPOT2 需要两个 1 到 6 的自由度");
                return state->error->code;
            }
            state->connection_dof2 = (int)dof_value;
        } else {
            state->connection_dof2 = 0;
        }
        state->connection_has_dofs = 1;
        return CCX_OK;
    }
    if (count == 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 频率表不支持第三列温度（温度相关阻尼未支持）");
        return state->error->code;
    }
    if (state->dashpot_mode == 1) {
        if (count == 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "同一 *DASHPOT 块不能混用单字段常值系数和两列频率表");
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 常值系数块只能给出一行单字段阻尼系数");
        }
        return state->error->code;
    }
    if (state->dashpot_mode == 0) {
        if (count == 1) {
            if (!ccx_parse_double(fields[0], &coefficient) ||
                !isfinite(coefficient)) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*DASHPOT 常值阻尼系数必须为有限数");
                return state->error->code;
            }
            status = ccx_model_set_dashpot(
                state->model, state->property_elset, state->connection_dof1,
                state->connection_dof2, coefficient, state->error);
            stamp_error_line(state);
            if (status == CCX_OK) {
                state->connection_completed = 1;
                state->dashpot_mode = 1;
            }
            return status;
        }
        if (count == 2) {
            state->dashpot_mode = 2;
        } else {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 数据行需要单字段常值系数或两列 系数,频率");
            return state->error->code;
        }
    }
    if (state->dashpot_mode == 2) {
        if (count != 2) {
            if (count == 1) {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "同一 *DASHPOT 块不能混用单字段常值系数和两列"
                              "频率表");
            } else {
                ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                              "*DASHPOT 频率表数据行需要 系数,频率 两个字段");
            }
            return state->error->code;
        }
        if (!ccx_parse_double(fields[0], &coefficient) ||
            !ccx_parse_double(fields[1], &frequency)) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*DASHPOT 频率表系数和频率必须为有限数");
            return state->error->code;
        }
        return dashpot_append_point(state, coefficient, frequency,
                                    state->line);
    }
    ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                  "*DASHPOT 数据模式无效");
    return state->error->code;
}

/*
 * 结束 *DASHPOT 数据块：常值块检查是否已完成，频率表块检查自由度行和
 * 至少两个数据点后把暂存表原子写入模型阻尼器单元。
 * state：解析器状态；line：关键字所在行号。
 * 返回值：成功返回 CCX_OK，数据不完整或模型校验失败返回相应错误码。
 */
int finish_dashpot_block(CcxParserState *state, size_t line)
{
    const CcxElementTypeInfo *info;
    int needs_dofs;
    int status;

    info = property_element_info(state, state->property_elset);
    if (info == NULL) {
        stamp_error_line(state);
        return state->error->code;
    }
    needs_dofs = (info->type == CCX_ELEMENT_DASHPOT1 ||
                  info->type == CCX_ELEMENT_DASHPOT2);
    if (needs_dofs && !state->connection_has_dofs) {
        ccx_error_set(state->error, CCX_ERR_INPUT, line,
                      "*DASHPOT 缺少整数自由度行");
        return state->error->code;
    }
    if (state->dashpot_mode == 2) {
        if (state->dashpot_point_count < 2) {
            ccx_error_set(state->error, CCX_ERR_INPUT, line,
                          "频率相关阻尼器表至少需要 2 个数据点");
            return state->error->code;
        }
        status = ccx_model_set_dashpot_table(
            state->model, state->property_elset, state->connection_dof1,
            state->connection_dof2, state->dashpot_points,
            state->dashpot_point_count, state->error);
        stamp_error_line(state);
        if (status == CCX_OK) {
            state->connection_completed = 1;
            dashpot_parser_reset(state);
        }
        return status;
    }
    if (state->dashpot_mode == 1 && state->connection_completed) {
        dashpot_parser_reset(state);
        return CCX_OK;
    }
    ccx_error_set(state->error, CCX_ERR_INPUT, line,
                  "关键字 %s 缺少完整的属性数据", state->last_keyword);
    return state->error->code;
}

/*
 * 处理 *DASHPOT 关键字：保存阻尼器单元集合并开始读取阻尼系数或频率表行。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_dashpot(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*DASHPOT 缺少 ELSET 选项");
        return state->error->code;
    }
    snprintf(state->property_elset, sizeof(state->property_elset), "%s", elset);
    state->connection_has_dofs = 0;
    state->connection_dof1 = 0;
    state->connection_dof2 = 0;
    state->connection_completed = 0;
    dashpot_parser_reset(state);
    begin_block(state, BLOCK_DASHPOT);
    return CCX_OK;
}
