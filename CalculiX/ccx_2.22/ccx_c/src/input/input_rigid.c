/*
 * 输入解析：刚性体关键字 *RIGID BODY 源文件。
 * 解析节点集合或单元集合、平移参考节点和转动广义坐标节点，展开从节点
 * 集合并生成线性刚性体约束方程。
 */

#include "input_internal.h"

/*
 * 把单元集合内三维实体、梁或壳单元的全部节点展开为去重后的从节点数组。
 * model：模型；set：单元集合；elset_name：集合名称；ref_index：REF NODE 的
 * 节点数组索引；rot_index：ROT NODE 的节点数组索引；nodes_out：输出从节点
 * 索引数组（由调用方释放）；count_out：输出从节点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK；单元集合为空、成员不存在、包含三维实体/梁/壳
 * 以外的单元或内存不足时返回相应错误码。展开过程中按节点数组索引去重，
 * 并跳过 REF NODE 与 ROT NODE。
 */
static int rigid_body_expand_elset(const CcxModel *model, const CcxIdSet *set,
                                   const char *elset_name, ccx_int ref_index,
                                   ccx_int rot_index, ccx_int **nodes_out,
                                   ccx_int *count_out, CcxError *error)
{
    ccx_int *nodes = NULL;
    unsigned char *seen = NULL;
    size_t total = 0;
    size_t i;
    ccx_int count = 0;
    int j;

    if (set->count <= 0 || set->ids == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*RIGID BODY 引用的单元集合为空：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)set->count; ++i) {
        ccx_int element_index =
            ccx_model_find_element(model, set->ids[i]);
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "刚性体单元集合成员不存在：%" PRId64,
                          set->ids[i]);
            return error->code;
        }
        element = &model->elements[element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "刚性体单元集合成员类型无效：%" PRId64,
                          element->id);
            return error->code;
        }
        if (!((info->category == CCX_CATEGORY_SOLID &&
               info->dimension == 3) ||
              info->category == CCX_CATEGORY_BEAM ||
              info->category == CCX_CATEGORY_SHELL)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*RIGID BODY 的 ELSET 只允许三维实体、梁或壳单元："
                          "单元 %" PRId64 "（%s）",
                          element->id, info->name);
            return error->code;
        }
        if ((size_t)element->node_count >
            (SIZE_MAX - total) / sizeof(*nodes)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "刚性体单元集合节点数量过多");
            return error->code;
        }
        total += (size_t)element->node_count;
    }
    if (total == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*RIGID BODY 引用的单元集合为空：%s", elset_name);
        return error->code;
    }
    nodes = (ccx_int *)malloc(total * sizeof(*nodes));
    seen = (unsigned char *)calloc(
        model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*seen));
    if (nodes == NULL || seen == NULL) {
        free(nodes);
        free(seen);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配刚性体单元集合节点数组失败");
        return error->code;
    }
    for (i = 0; i < (size_t)set->count; ++i) {
        ccx_int element_index =
            ccx_model_find_element(model, set->ids[i]);
        const CcxElement *element = &model->elements[element_index];

        for (j = 0; j < element->node_count; ++j) {
            ccx_int node = element->node_index[j];

            if (node < 0 || node >= model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "刚性体单元引用了无效节点索引");
                free(nodes);
                free(seen);
                return error->code;
            }
            if (node == ref_index || node == rot_index || seen[node] != 0) {
                continue;
            }
            seen[node] = 1;
            nodes[count++] = node;
        }
    }
    free(seen);
    if (count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*RIGID BODY 的单元集合除 REF NODE 与 ROT NODE 外为空");
        free(nodes);
        return error->code;
    }
    *nodes_out = nodes;
    *count_out = count;
    return CCX_OK;
}

/*
 * 处理 *RIGID BODY 关键字：校验位置和选项，解析 NSET 或 ELSET、REF NODE、
 * ROT NODE，展开从节点后向模型加入刚性体记录和线性多点约束方程。
 * state：解析器状态；keyword：关键字结构。
 * 返回值：成功返回 CCX_OK，输入无效、未知选项或组合不支持返回相应错误码。
 * NSET 与 ELSET 必须且只能给出一个；ELSET 允许展开三维实体、梁和壳单元
 * 的节点，梁/壳节点随后生成平移与转动约束方程。
 */
int handle_rigid_body(CcxParserState *state, const CcxKeyword *keyword)
{
    static const char *const allowed[] = {"NSET", "ELSET", "REF NODE",
                                          "ROT NODE"};
    const char *nset_name;
    const char *elset_name;
    const char *set_name;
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
    size_t alloc_count;
    int status;

    if (state->spec->has_step) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 必须位于 *STEP 之前");
        return state->error->code;
    }
    status = validate_options(keyword, allowed,
                              sizeof(allowed) / sizeof(allowed[0]), state);
    if (status != CCX_OK) {
        return status;
    }
    nset_name = find_option(keyword, "NSET");
    elset_name = find_option(keyword, "ELSET");
    ref_text = find_option(keyword, "REF NODE");
    rot_text = find_option(keyword, "ROT NODE");
    if (nset_name != NULL && elset_name != NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 不能同时给出 NSET 和 ELSET");
        return state->error->code;
    }
    if ((nset_name == NULL && elset_name == NULL) || ref_text == NULL ||
        rot_text == NULL) {
        ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                      "*RIGID BODY 需要 NSET 或 ELSET、REF NODE 和 ROT NODE 选项");
        return state->error->code;
    }
    if (nset_name != NULL) {
        set_name = nset_name;
        set_index = ccx_model_find_node_set(state->model, nset_name);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RIGID BODY 引用了不存在的节点集合：%s", nset_name);
            return state->error->code;
        }
    } else {
        set_name = elset_name;
        set_index = ccx_model_find_element_set(state->model, elset_name);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RIGID BODY 引用了不存在的单元集合：%s", elset_name);
            return state->error->code;
        }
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
    set = (nset_name != NULL) ? &state->model->node_sets[set_index]
                              : &state->model->element_sets[set_index];
    if (nset_name != NULL) {
        if (set->count <= 0 || set->ids == NULL) {
            ccx_error_set(state->error, CCX_ERR_INPUT, state->line,
                          "*RIGID BODY 引用的节点集合为空：%s", nset_name);
            return state->error->code;
        }
        alloc_count = (size_t)set->count;
        node_indices = (ccx_int *)malloc(alloc_count * sizeof(*node_indices));
        if (node_indices == NULL) {
            ccx_error_set(state->error, CCX_ERR_MEMORY, state->line,
                          "分配刚性体节点列表失败");
            return state->error->code;
        }
        for (i = 0; i < set->count; ++i) {
            ccx_int node_index =
                ccx_model_find_node(state->model, set->ids[i]);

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
    } else {
        status = rigid_body_expand_elset(state->model, set, elset_name,
                                         ref_index, rot_index, &node_indices,
                                         &node_count, state->error);
        if (status != CCX_OK) {
            stamp_error_line(state);
            return status;
        }
    }
    status = ccx_model_add_rigid_body(state->model, set_name, ref_index,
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
