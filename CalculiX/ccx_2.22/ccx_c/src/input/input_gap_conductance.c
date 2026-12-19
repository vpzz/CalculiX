/*
 * 输入解析：input_gap_conductance 源文件。
 * 处理 *GAP CONDUCTANCE 关键字及其“导热系数,压力,温度”数据行。
 */

#include "input_internal.h"

/*
 * 处理 *GAP CONDUCTANCE 关键字：要求位于所有分析步之前、紧随已定义
 * *SURFACE BEHAVIOR 的当前 *SURFACE INTERACTION 块内，拒绝选项与重复定义。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，位置、上下文、选项或重复定义错误返回相应
 * 错误码。成功时标记相互作用已定义间隙导热并开始数据块。
 */
int handle_gap_conductance(CcxParserState *state,
                           const CcxKeyword *keyword)
{
    CcxSurfaceInteraction *interaction;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    if (state->active_interaction == CCX_INDEX_NONE ||
        state->active_interaction < 0 ||
        state->active_interaction >= state->model->interaction_count) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 前缺少 *SURFACE INTERACTION");
        return state->error->code;
    }
    interaction =
        &state->model->interactions[state->active_interaction];
    if (!interaction->behavior_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 必须位于 *SURFACE BEHAVIOR 之后");
        return state->error->code;
    }
    if (interaction->gap_conductance_defined) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "相互作用重复定义 *GAP CONDUCTANCE：%s",
                      interaction->name);
        return state->error->code;
    }
    if (find_option(keyword, "USER") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*GAP CONDUCTANCE,USER 需要用户子程序 gapcon，尚未支持");
        return state->error->code;
    }
    status = validate_options(keyword, NULL, 0, state);
    if (status != CCX_OK) {
        return status;
    }
    interaction->gap_conductance_defined = 1;
    begin_block(state, BLOCK_GAP_CONDUCTANCE);
    return CCX_OK;
}

/*
 * 解析一行 *GAP CONDUCTANCE 数据：导热系数[,压力[,温度]]。
 * 与旧程序 gapconductances.f 一致，第一字段为导热系数，第二字段为压力
 * （省略时为 0），第三字段为温度（省略时为 0）；单一数据行表示常值导热。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK，字段数量、数值、压力顺序或温度相关表错误
 * 返回相应错误码。
 */
int parse_gap_conductance_data(CcxParserState *state, char *fields[],
                               int count)
{
    double conductance;
    double pressure = 0.0;
    double temperature = 0.0;
    int status;

    if (count < 1 || count > 3) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 数据行需要 1 到 3 个字段"
                      "（导热系数[,压力[,温度]]）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &conductance) ||
        !isfinite(conductance) || !(conductance > 0.0)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 导热系数必须为正的有限数");
        return state->error->code;
    }
    if (count >= 2 &&
        (!ccx_parse_double(fields[1], &pressure) ||
         !isfinite(pressure))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 压力必须为有限数");
        return state->error->code;
    }
    if (count >= 3 &&
        (!ccx_parse_double(fields[2], &temperature) ||
         !isfinite(temperature))) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP CONDUCTANCE 温度必须为有限数");
        return state->error->code;
    }
    status = ccx_model_add_gap_conductance_point(
        state->model, state->active_interaction, conductance, pressure,
        temperature, state->error);
    if (status != CCX_OK) {
        stamp_error_line(state);
    }
    return status;
}
