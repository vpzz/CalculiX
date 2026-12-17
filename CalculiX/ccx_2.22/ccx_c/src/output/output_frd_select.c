/*
 * 结果输出：动态 FRD 节点选择过滤辅助源文件。
 * 按 *EL FILE 的 NSET 节点集或 ELSET 单元集生成模型节点掩码。
 */

#include "output_internal.h"

/*
 * 按 NSET 或 ELSET 构造动态/模态动力 FRD 结果块的节点过滤集合。
 * 名称均为空时 mask 为 NULL 表示输出全部外部节点；NSET 直接取集合节点；
 * ELSET 取所选单元全部节点的去重并集并跳过内部节点。两者同时非空、
 * 集合不存在或为空、引用不存在节点/单元时明确报错。
 * model：模型；nset_name：节点集合名称或空串/NULL；
 * elset_name：单元集合名称或空串/NULL；selection：输出过滤集合；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_frd_build_selection(const CcxModel *model, const char *nset_name,
                            const char *elset_name,
                            CcxFrdNodeSelection *selection, CcxError *error)
{
    const CcxIdSet *set;
    ccx_int set_index;
    size_t i;

    if (model == NULL || selection == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "FRD 节点选择参数为空");
        return error->code;
    }
    memset(selection, 0, sizeof(*selection));
    if (nset_name != NULL && nset_name[0] != '\0' &&
        elset_name != NULL && elset_name[0] != '\0') {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*EL FILE 的 NSET 与 ELSET 不能同时使用");
        return error->code;
    }
    if ((nset_name == NULL || nset_name[0] == '\0') &&
        (elset_name == NULL || elset_name[0] == '\0')) {
        selection->count = (size_t)ccx_model_output_node_count(model);
        return CCX_OK;
    }
    selection->mask = (unsigned char *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1, 1);
    if (selection->mask == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配动态 FRD 节点过滤掩码失败");
        return error->code;
    }
    if (nset_name != NULL && nset_name[0] != '\0') {
        set_index = ccx_model_find_node_set(model, nset_name);
        if (set_index == CCX_INDEX_NONE) {
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动态 FRD 节点集合不存在：%s", nset_name);
            return error->code;
        }
        set = &model->node_sets[set_index];
        if (set->count <= 0) {
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动态 FRD 节点集合为空：%s", nset_name);
            return error->code;
        }
        for (i = 0; i < (size_t)set->count; ++i) {
            ccx_int node_index = ccx_model_find_node(model, set->ids[i]);

            if (node_index == CCX_INDEX_NONE) {
                free(selection->mask);
                selection->mask = NULL;
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "动态 FRD 节点集合引用了不存在的节点");
                return error->code;
            }
            if (model->nodes[node_index].internal) {
                continue;
            }
            if (!selection->mask[node_index]) {
                selection->mask[node_index] = 1;
                ++selection->count;
            }
        }
    } else {
        set_index = ccx_model_find_element_set(model, elset_name);
        if (set_index == CCX_INDEX_NONE) {
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动态 FRD 单元集合不存在：%s", elset_name);
            return error->code;
        }
        set = &model->element_sets[set_index];
        if (set->count <= 0) {
            free(selection->mask);
            selection->mask = NULL;
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动态 FRD 单元集合为空：%s", elset_name);
            return error->code;
        }
        for (i = 0; i < (size_t)set->count; ++i) {
            ccx_int element_index = ccx_model_find_element(model, set->ids[i]);
            const CcxElement *element;
            int j;

            if (element_index == CCX_INDEX_NONE) {
                free(selection->mask);
                selection->mask = NULL;
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "动态 FRD 单元集合引用了不存在的单元");
                return error->code;
            }
            element = &model->elements[element_index];
            for (j = 0; j < element->node_count; ++j) {
                ccx_int node_index = element->node_index[j];

                if (node_index < 0 || node_index >= model->node_count) {
                    free(selection->mask);
                    selection->mask = NULL;
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "动态 FRD 单元集合节点索引无效");
                    return error->code;
                }
                if (model->nodes[node_index].internal) {
                    continue;
                }
                if (!selection->mask[node_index]) {
                    selection->mask[node_index] = 1;
                    ++selection->count;
                }
            }
        }
    }
    if (selection->count == 0) {
        free(selection->mask);
        selection->mask = NULL;
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "动态 FRD 输出集合未包含任何外部节点");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 释放动态 FRD 节点过滤集合并清零。
 * selection：待释放的过滤集合，允许为 NULL。
 */
void ccx_frd_selection_free(CcxFrdNodeSelection *selection)
{
    if (selection == NULL) {
        return;
    }
    free(selection->mask);
    selection->mask = NULL;
    selection->count = 0;
}

/*
 * 判断节点是否通过动态 FRD 选择过滤。
 * selection：过滤集合，NULL 或 mask 为 NULL 表示全部；node_index：节点索引。
 * 返回值：选中返回 1，否则返回 0。
 */
int ccx_frd_selection_contains(const CcxFrdNodeSelection *selection,
                               size_t node_index)
{
    if (selection == NULL || selection->mask == NULL) {
        return 1;
    }
    return selection->mask[node_index] != 0 ? 1 : 0;
}
