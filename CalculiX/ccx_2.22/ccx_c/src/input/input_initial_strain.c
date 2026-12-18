/*
 * 输入解析：初始塑性应变与第二线性静力步初始应变增量。
 */

#include "input_internal.h"

/*
 * 比较选项值与去除空白后的规范名称，忽略大小写和 ASCII 空白。
 * value：输入选项取值；canonical：不含空白的规范大写名称。
 * 返回值：去除空白后相等返回 1，否则返回 0。
 */
int input_option_matches_compact(const char *value, const char *canonical)
{
    size_t left;
    size_t right = 0;

    if (value == NULL || canonical == NULL) {
        return 0;
    }
    for (left = 0; value[left] != '\0'; ++left) {
        unsigned char ch = (unsigned char)value[left];

        if (isspace(ch)) {
            continue;
        }
        if (canonical[right] == '\0' ||
            toupper(ch) != (unsigned char)canonical[right]) {
            return 0;
        }
        ++right;
    }
    return canonical[right] == '\0';
}

/*
 * 解析一行初始塑性应变数据：单元号,积分点号,六个应变分量。
 * state：解析器状态；fields：字段数组；count：字段数量；
 * element_index：输出单元数组索引；point_index：输出从 0 开始的积分点序号；
 * values：输出六分量应变。
 * 返回值：成功返回 CCX_OK；字段数、整数、有限数值、单元类型或积分点
 * 范围错误返回相应错误码。
 */
static int parse_initial_strain_line(CcxParserState *state, char *fields[],
                                     int count, ccx_int *element_index,
                                     int *point_index, double values[6])
{
    ccx_int element_id;
    ccx_int ip_value;
    int i;
    int status;

    if (count != 8) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "%s 数据行需要 单元号,积分点号,六个应变分量",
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
    status = ccx_model_initial_plastic_strain_location(
        state->model, *element_index, (int)(ip_value - 1), state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    for (i = 0; i < 6; ++i) {
        if (!ccx_parse_double(fields[i + 2], &values[i]) ||
            !isfinite(values[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "%s 应变分量必须为有限数", state->last_keyword);
            return state->error->code;
        }
    }
    *point_index = (int)(ip_value - 1);
    return CCX_OK;
}

/*
 * 解析 *INITIAL CONDITIONS,TYPE=PLASTIC STRAIN 的一行数据并写入模型。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_initial_plastic_strain_data(CcxParserState *state, char *fields[],
                                      int count)
{
    ccx_int element_index;
    int point_index;
    double values[6];
    int status;

    status = parse_initial_strain_line(state, fields, count, &element_index,
                                       &point_index, values);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_model_set_initial_plastic_strain(
        state->model, element_index, point_index, values, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 解析 *INITIAL STRAIN INCREASE 的一行数据并追加到第二静力步增量记录。
 * state：解析器状态；fields：字段数组；count：字段数量。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int parse_initial_strain_increase_data(CcxParserState *state, char *fields[],
                                       int count)
{
    ccx_int element_index;
    int point_index;
    double values[6];
    int status;

    status = parse_initial_strain_line(state, fields, count, &element_index,
                                       &point_index, values);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_analysis_spec_add_initial_strain_increase(
        state->spec, element_index, point_index, values, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}

/*
 * 处理 *INITIAL STRAIN INCREASE 关键字：仅允许位于第二线性静力分析步
 * 内部，要求已定义 *INITIAL CONDITIONS,TYPE=PLASTIC STRAIN 且模型处于
 * 两步线性静力支持范围。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int handle_initial_strain_increase(CcxParserState *state,
                                   const CcxKeyword *keyword)
{
    int status;

    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    if (!state->spec->has_step || state->spec->step_closed) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*INITIAL STRAIN INCREASE 必须位于未结束的 *STEP 内");
        return state->error->code;
    }
    if (!state->model->initial_plastic_strain_defined ||
        state->model->initial_plastic_strain_count <= 0) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL STRAIN INCREASE 需要前置 "
                      "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN");
        return state->error->code;
    }
    if (state->spec->step_count != 2 || !state->spec->static_two_step ||
        !state->spec->has_static || !state->spec->preload_from_static) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL STRAIN INCREASE 仅支持位于第二线性静力分析步");
        return state->error->code;
    }
    if (state->spec->nlgeom || state->spec->has_visco ||
        state->spec->has_dynamic || state->spec->has_frequency ||
        state->spec->has_buckle || state->spec->has_modal_dynamic ||
        state->spec->has_steady_state || state->spec->perturbation ||
        ccx_model_has_material_nonlinearity(state->model) ||
        ccx_model_has_nonlinear_spring(state->model) ||
        state->model->contact_pair_count > 0 ||
        state->model->tie_count > 0 || state->model->pretension.defined) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*INITIAL STRAIN INCREASE 仅支持两步线性静力，不支持"
                      " NLGEOM、材料非线性、接触/绑定、预紧、动力、模态、"
                      "屈曲、稳态或黏塑性分析");
        return state->error->code;
    }
    begin_block(state, BLOCK_INITIAL_STRAIN_INCREASE);
    return CCX_OK;
}
