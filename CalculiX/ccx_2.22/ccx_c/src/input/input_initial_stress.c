/*
 * 输入解析：初始残余应力（*INITIAL CONDITIONS,TYPE=STRESS）。
 */

#include "input_internal.h"

/*
 * 解析一行初始应力数据：单元号,积分点号,六个应力分量。
 * state：解析器状态；fields：字段数组；count：字段数量；
 * element_index：输出单元数组索引；point_index：输出从 0 开始的积分点序号；
 * values：输出六分量应力。
 * 返回值：成功返回 CCX_OK；字段数、整数、有限数值、单元类型或积分点
 * 范围错误返回相应错误码。
 */
static int parse_initial_stress_line(CcxParserState *state, char *fields[],
                                     int count, ccx_int *element_index,
                                     int *point_index, double values[6])
{
    ccx_int element_id;
    ccx_int ip_value;
    int i;
    int status;

    if (count != 8) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 数据行需要 单元号,积分点号,六个应力分量",
                      state->last_keyword);
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[0], &element_id)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 单元号必须为正整数", state->last_keyword);
        return state->error->code;
    }
    *element_index = ccx_model_find_element(state->model, element_id);
    if (*element_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 引用了不存在的单元：%" PRId64,
                      state->last_keyword, element_id);
        return state->error->code;
    }
    if (!ccx_parse_int64(fields[1], &ip_value) || ip_value < 1 ||
        ip_value > INT_MAX) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 积分点号必须为从 1 开始的正整数",
                      state->last_keyword);
        return state->error->code;
    }
    status = ccx_model_initial_stress_location(
        state->model, *element_index, (int)(ip_value - 1), state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    for (i = 0; i < 6; ++i) {
        if (!ccx_parse_double(fields[i + 2], &values[i]) ||
            !isfinite(values[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 应力分量必须为有限数", state->last_keyword);
            return state->error->code;
        }
    }
    *point_index = (int)(ip_value - 1);
    return CCX_OK;
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=STRESS 的一行数据并写入模型。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_initial_stress_data(CcxParserState *state, char *fields[],
                              int count)
{
    ccx_int element_index = CCX_INDEX_NONE;
    int point_index = 0;
    double values[6];
    int status;

    status = parse_initial_stress_line(state, fields, count, &element_index,
                                       &point_index, values);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_model_set_initial_stress(state->model, element_index,
                                          point_index, values, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}
