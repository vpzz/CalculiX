/*
 * 接触与绑定：contact_state 源文件，跨分析步接触已提交状态保存与恢复。
 * 按接触对索引保存节点面从节点状态或面面接触积分片状态，使多步静力
 * 接触延续摩擦粘着/滑移、相对位移与间隙历史。
 */

#include "contact.h"
#include <stdlib.h>
#include <string.h>

/*
 * 初始化空的接触状态存储。
 * store：待初始化存储，允许为 NULL。
 */
void ccx_contact_state_store_init(CcxContactStateStore *store)
{
    if (store != NULL) {
        memset(store, 0, sizeof(*store));
    }
}

/*
 * 释放接触状态存储拥有的全部状态数组并清零。
 * store：待释放存储，允许为 NULL。
 */
void ccx_contact_state_store_free(CcxContactStateStore *store)
{
    int i;

    if (store == NULL) {
        return;
    }
    if (store->pairs != NULL) {
        for (i = 0; i < store->pair_count; ++i) {
            free(store->pairs[i].slave_states);
            free(store->pairs[i].patch_states);
        }
        free(store->pairs);
    }
    memset(store, 0, sizeof(*store));
}

/*
 * 从接触工作区捕获已提交状态到跨步存储。
 * store：目标存储，原有内容先被释放；workspace：接触工作区；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_contact_state_store_capture(CcxContactStateStore *store,
                                    const CcxContactWorkspace *workspace,
                                    CcxError *error)
{
    int i;

    if (store == NULL || workspace == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "捕获接触状态参数为空");
        return error->code;
    }
    ccx_contact_state_store_free(store);
    if (workspace->pair_count <= 0) {
        return CCX_OK;
    }
    store->pairs = (CcxContactPairState *)calloc(
        (size_t)workspace->pair_count, sizeof(*store->pairs));
    if (store->pairs == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配跨步接触状态数组失败");
        return error->code;
    }
    store->pair_count = workspace->pair_count;
    for (i = 0; i < workspace->pair_count; ++i) {
        const CcxContactPairCache *cache = &workspace->pairs[i];
        CcxContactPairState *state = &store->pairs[i];

        state->surface_to_surface = cache->surface_to_surface;
        if (cache->disabled) {
            /*
             * 被 REMOVE 禁用的接触对不参与本步接触状态推进；捕获为空状态，
             * 后续 ADD 重新启用时按当前构型重新检测接触，不继承移除前的
             * 接触力/粘着历史。
             */
            state->slave_count = 0;
            state->patch_count = 0;
            continue;
        }
        if (cache->surface_to_surface) {
            ccx_int patch_index;

            state->patch_count = cache->patch_count;
            if (cache->patch_count <= 0) {
                continue;
            }
            state->patch_states = (CcxContactNodeState *)calloc(
                (size_t)cache->patch_count,
                sizeof(*state->patch_states));
            if (state->patch_states == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配跨步面面接触状态失败");
                ccx_contact_state_store_free(store);
                return error->code;
            }
            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                state->patch_states[patch_index] =
                    cache->patches[patch_index].committed;
            }
        } else {
            state->slave_count = cache->slave_count;
            if (cache->slave_count <= 0 || cache->committed == NULL) {
                continue;
            }
            state->slave_states = (CcxContactNodeState *)malloc(
                (size_t)cache->slave_count * sizeof(*state->slave_states));
            if (state->slave_states == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配跨步节点接触状态失败");
                ccx_contact_state_store_free(store);
                return error->code;
            }
            memcpy(state->slave_states, cache->committed,
                   (size_t)cache->slave_count *
                       sizeof(*state->slave_states));
        }
    }
    return CCX_OK;
}

/*
 * 把跨分析步已提交接触状态导入新建的接触工作区作为其已提交与试验初值。
 * 接触对数量、接触类型、从节点或积分片数量不一致时报错；存储中该对
 * 尚无状态（数量为零）或工作区该对当前无状态时保持零初值。
 * workspace：目标接触工作区；store：源状态存储；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引或数量不匹配返回相应错误码。
 */
int ccx_contact_workspace_import_state(
    CcxContactWorkspace *workspace, const CcxContactStateStore *store,
    CcxError *error)
{
    int i;

    if (workspace == NULL || store == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "导入接触状态参数为空");
        return error->code;
    }
    if (store->pair_count <= 0) {
        return CCX_OK;
    }
    if (store->pair_count != workspace->pair_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "跨步接触状态接触对数量与模型不一致");
        return error->code;
    }
    for (i = 0; i < workspace->pair_count; ++i) {
        CcxContactPairCache *cache = &workspace->pairs[i];
        const CcxContactPairState *state = &store->pairs[i];

        if (state->surface_to_surface != cache->surface_to_surface) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "跨步接触状态接触类型与模型不一致");
            return error->code;
        }
        if (cache->surface_to_surface) {
            ccx_int patch_index;

            if (state->patch_count == 0 || cache->patch_count <= 0) {
                continue;
            }
            if (state->patch_count != cache->patch_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "跨步接触状态积分片数量与模型不一致");
                return error->code;
            }
            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                cache->patches[patch_index].committed =
                    state->patch_states[patch_index];
                cache->patches[patch_index].trial =
                    state->patch_states[patch_index];
            }
        } else {
            if (state->slave_count == 0 || cache->slave_count <= 0) {
                continue;
            }
            if (state->slave_count != cache->slave_count ||
                cache->committed == NULL || cache->trial == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "跨步接触状态从节点数量与模型不一致");
                return error->code;
            }
            memcpy(cache->committed, state->slave_states,
                   (size_t)cache->slave_count *
                       sizeof(*cache->committed));
            memcpy(cache->trial, state->slave_states,
                   (size_t)cache->slave_count *
                       sizeof(*cache->trial));
        }
    }
    return CCX_OK;
}
