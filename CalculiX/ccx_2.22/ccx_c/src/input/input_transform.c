/*
 * 输入解析：input_transform 源文件。
 * 处理 *TRANSFORM 节点局部坐标系定义关键字及六个数据值。
 */

#include "input_internal.h"

/*
 * 处理 *TRANSFORM 关键字：解析 NSET 与 TYPE 选项并进入数据行块。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK；位于分析步内、选项非法、缺少/未知/空节点集合、
 * TYPE 非法或别名重复返回相应错误码。
 */
int handle_transform(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "TYPE"};
    const char *nset;
    const char *type;
    ccx_int set_index;
    int system = 1;
    int status;

    if (state->spec->has_step || state->spec->step_count > 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 必须位于所有 *STEP 定义之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset = find_option(keyword, "NSET");
    if (nset == NULL || *nset == '\0') {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 需要 NSET 节点集合");
        return state->error->code;
    }
    set_index = ccx_model_find_node_set(state->model, nset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 引用了未定义的节点集合：%s", nset);
        return state->error->code;
    }
    if (state->model->node_sets[set_index].count <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 引用的节点集合为空：%s", nset);
        return state->error->code;
    }
    if (strlen(nset) >= sizeof(state->transform_nset)) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 的 NSET 名称过长");
        return state->error->code;
    }
    type = find_option(keyword, "TYPE");
    if (type != NULL) {
        if (*type == '\0') {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TRANSFORM 的 TYPE 不能为空");
            return state->error->code;
        }
        if (ccx_names_equal(type, "C")) {
            system = 2;
        } else if (ccx_names_equal(type, "R")) {
            system = 1;
        } else {
            ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                          "*TRANSFORM 的 TYPE 仅支持 C 或 R：%s", type);
            return state->error->code;
        }
    }
    snprintf(state->transform_nset, sizeof(state->transform_nset), "%s",
             nset);
    state->transform_system = system;
    begin_block(state, BLOCK_TRANSFORM);
    return CCX_OK;
}

/*
 * 解析 *TRANSFORM 的唯一一行六个数据值并写入模型。
 * state：解析器状态；fields：数据字段；count：字段数量。
 * 返回值：成功返回 CCX_OK；重复数据行、字段数不是六、数值无效或模型
 * 变换定义错误返回相应错误码。
 */
int parse_transform_data(CcxParserState *state, char *fields[], int count)
{
    double raw[6];
    int i;
    int status;

    if (state->block_data_count >= 1) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 需要且只能有一行数据");
        return state->error->code;
    }
    if (count != 6) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*TRANSFORM 数据行需要且只能有六个数值");
        return state->error->code;
    }
    for (i = 0; i < 6; ++i) {
        if (!ccx_parse_double(fields[i], &raw[i]) || !isfinite(raw[i])) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*TRANSFORM 数据必须为六个有限数");
            return state->error->code;
        }
    }
    status = ccx_model_add_transform(state->model, state->transform_nset,
                                     state->transform_system, raw,
                                     state->error);
    stamp_error_line(state);
    return status;
}
