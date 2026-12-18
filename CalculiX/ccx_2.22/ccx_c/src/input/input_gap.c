/*
 * 输入解析：GAP 间隙定义关键字源文件。
 */

#include "input_internal.h"

/*
 * 处理 *GAP 关键字：要求在 *STEP 之前并只接受 ELSET 选项。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位置错误、选项非法或缺少 ELSET 返回相应错误码。
 * 本函数保存集合名称并开始只允许一行数据的 *GAP 数据块。
 */
int handle_gap(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"ELSET"};
    const char *elset;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 必须位于所有 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    elset = find_option(keyword, "ELSET");
    if (elset == NULL || *elset == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 缺少 ELSET 选项");
        return state->error->code;
    }
    if (strlen(elset) >= sizeof(state->gap_elset)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 的 ELSET 名称过长");
        return state->error->code;
    }
    snprintf(state->gap_elset, sizeof(state->gap_elset), "%s", elset);
    begin_block(state, BLOCK_GAP);
    return CCX_OK;
}

/*
 * 解析 *GAP 的唯一数据行：初始间隙、法向三分量、忽略字段、弹簧常数和
 * 大间隙极限力。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；重复数据行、字段数不在 4～7、非有限数、零法向、
 * 非正弹簧常数或极限力、集合无效或重复定义返回相应错误码。
 * 字段 5（索引 4）按旧程序习惯忽略；缺少字段 6/7 时分别采用缺省
 * k=1e12 与 F_inf=1e-3。法向向量按给定值使用，不归一化。
 */
int parse_gap_data(CcxParserState *state, char *fields[], int count)
{
    double clearance = 0.0;
    double normal[3] = {0.0, 0.0, 0.0};
    double stiffness = 1.0e12;
    double infinity_force = 1.0e-3;
    int status;

    if (state->block_data_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 需要且只能有一行数据");
        return state->error->code;
    }
    if (count < 4 || count > 7) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 数据行需要 4 到 7 个字段"
                      "（初始间隙、法向三分量、忽略字段、弹簧常数、极限力）");
        return state->error->code;
    }
    if (!ccx_parse_double(fields[0], &clearance) ||
        !ccx_parse_double(fields[1], &normal[0]) ||
        !ccx_parse_double(fields[2], &normal[1]) ||
        !ccx_parse_double(fields[3], &normal[2])) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 初始间隙和法向分量必须为有限数");
        return state->error->code;
    }
    if (count >= 6 && !ccx_parse_double(fields[5], &stiffness)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 弹簧常数必须为有限数");
        return state->error->code;
    }
    if (count >= 7 && !ccx_parse_double(fields[6], &infinity_force)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*GAP 大间隙极限力必须为有限数");
        return state->error->code;
    }
    status = ccx_model_set_gap(state->model, state->gap_elset, clearance,
                               normal, stiffness, infinity_force,
                               state->error);
    stamp_error_line(state);
    return status;
}
