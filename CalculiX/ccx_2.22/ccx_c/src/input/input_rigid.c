/*
 * 输入解析：刚性体关键字 *RIGID BODY 源文件。
 * 解析节点集合、平移参考节点和转动广义坐标节点，展开节点集合并生成线性
 * 刚性体约束方程。
 */

#include "input_internal.h"

/*
 * 处理 *RIGID BODY 关键字：校验位置和选项，解析 NSET、REF NODE、ROT NODE，
 * 展开节点集合后向模型加入刚性体记录和线性多点约束方程。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，输入无效、未知选项或组合不支持返回相应错误码。
 */
int handle_rigid_body(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "REF NODE", "ROT NODE"};
    const char *nset_name;
    const char *ref_text;
    const char *rot_text;
    ccx_int ref_id;
    ccx_int rot_id;
    ccx_int ref_index;
    ccx_int rot_index;
    ccx_int set_index;
    const CcxIdSet *set;
    ccx_int *node_indices = NULL;
    ccx_int node_count = 0;
    ccx_int i;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 必须位于 *STEP 之前");
        return state->error->code;
    }
    if (find_option(keyword, "ELSET") != NULL) {
        ccx_error_set(state->error, CCX_ERR_UNSUPPORTED, state->line,
                      "*RIGID BODY 的 ELSET 形式本阶段未支持，只支持 NSET");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset_name = find_option(keyword, "NSET");
    ref_text = find_option(keyword, "REF NODE");
    rot_text = find_option(keyword, "ROT NODE");
    if (nset_name == NULL || ref_text == NULL || rot_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 需要 NSET、REF NODE 和 ROT NODE 选项");
        return state->error->code;
    }
    set_index = ccx_model_find_node_set(state->model, nset_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 引用了不存在的节点集合：%s", nset_name);
        return state->error->code;
    }
    if (!ccx_parse_int64(ref_text, &ref_id) || ref_id <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 的 REF NODE 必须为正整数节点号");
        return state->error->code;
    }
    if (!ccx_parse_int64(rot_text, &rot_id) || rot_id <= 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 的 ROT NODE 必须为正整数节点号");
        return state->error->code;
    }
    ref_index = ccx_model_find_node(state->model, ref_id);
    if (ref_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 引用了不存在的参考节点：%" PRId64,
                      ref_id);
        return state->error->code;
    }
    rot_index = ccx_model_find_node(state->model, rot_id);
    if (rot_index == CCX_INDEX_NONE) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 引用了不存在的转动节点：%" PRId64,
                      rot_id);
        return state->error->code;
    }
    set = &state->model->node_sets[set_index];
    if (set->count <= 0 || set->ids == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 引用的节点集合为空：%s", nset_name);
        return state->error->code;
    }
    node_indices = (ccx_int *)malloc((size_t)set->count *
                                     sizeof(*node_indices));
    if (node_indices == NULL) {
        ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                      "分配刚性体节点列表失败");
        return state->error->code;
    }
    for (i = 0; i < set->count; ++i) {
        ccx_int node_index = ccx_model_find_node(state->model, set->ids[i]);

        if (node_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_MODEL, state->line,
                          "刚性体节点集合成员不存在：%" PRId64,
                          set->ids[i]);
            free(node_indices);
            return state->error->code;
        }
        if (node_index == ref_index || node_index == rot_index) {
            continue;
        }
        node_indices[node_count++] = node_index;
    }
    if (node_count == 0) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 节点集合除 REF NODE 与 ROT NODE 外为空");
        free(node_indices);
        return state->error->code;
    }
    status = ccx_model_add_rigid_body(state->model, nset_name, ref_index,
                                      rot_index, node_indices, node_count,
                                      state->error);
    free(node_indices);
    if (status != CCX_OK) {
        stamp_error_line(state);
        return status;
    }
    state->block = BLOCK_NONE;
    state->block_line = 0;
    state->block_data_count = 0;
    return CCX_OK;
}
