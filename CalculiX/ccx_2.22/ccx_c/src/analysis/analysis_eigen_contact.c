/*
 * 模态分析中的接触与绑定线性化切线刚度装配。
 * 复用既有接触工作区在参考构型或静力预载构型计算法向/切向接触切线与
 * 绑定罚函数切线，并通过自由度展开投影到基本自由方程刚度矩阵。
 */

#include "analysis_internal.h"
#include "contact.h"
#include "nlgeom_internal.h"

/*
 * 把稀疏刚度条目追加到特征值刚度数组并按需扩容。
 * entries、count、capacity：条目数组地址、条目数和容量地址；
 * row、col：自由方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int eigen_contact_append_entry(CcxSolverEntry **entries,
                                      size_t *count, size_t *capacity,
                                      ccx_int row, ccx_int col, double value,
                                      CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (*count == *capacity) {
        new_capacity = (*capacity == 0) ? 256 : *capacity * 2;
        if (new_capacity < *capacity ||
            new_capacity > SIZE_MAX / sizeof(*new_entries)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "接触特征值切线稀疏条目过多");
            return error->code;
        }
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触特征值切线稀疏条目失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].row = row;
    (*entries)[*count].col = col;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 取一个整体自由度在基本自由方程上的展开项。
 * free_index：整体自由度到自由方程映射；expansions：依赖自由度展开式；
 * dof：整体自由度索引；single：单元素临时存储；terms：输出项指针；
 * count：输出项数。
 */
static void eigen_contact_dof_terms(const ccx_int *free_index,
                                    const CcxDofExpansion *expansions,
                                    ccx_int dof, CcxDofTerm *single,
                                    const CcxDofTerm **terms, int *count)
{
    if (free_index[dof] != CCX_INDEX_NONE) {
        single->index = free_index[dof];
        single->coefficient = 1.0;
        *terms = single;
        *count = 1;
    } else if (expansions[dof].count > 0) {
        *terms = expansions[dof].terms;
        *count = expansions[dof].count;
    } else {
        *terms = NULL;
        *count = 0;
    }
}

/* 接触特征值切线条目装配回调上下文。 */
typedef struct CcxEigenContactSink {
    CcxSolverEntry **entries;          /* 稀疏条目数组地址。 */
    size_t *entry_count;               /* 稀疏条目数量地址。 */
    size_t *entry_capacity;            /* 稀疏条目容量地址。 */
    const ccx_int *free_index;         /* 整体自由度到自由方程映射。 */
    const CcxDofExpansion *expansions; /* 依赖自由度展开式数组。 */
    double *diagonal;                  /* 自由方程对角线数组。 */
    size_t global_dof_count;           /* 整体自由度总数。 */
    CcxError *error;                   /* 错误对象。 */
    int failed;                        /* 条目追加失败标志。 */
} CcxEigenContactSink;

/*
 * 把接触或绑定的整体平移切线条目映射到基本自由方程并追加到刚度数组。
 * context：CcxEigenContactSink 上下文；row_dof、col_dof：整体平移自由度索引；
 * value：切线刚度增量。函数修改稀疏条目数组、对角线数组和失败标志。
 */
static void eigen_contact_entry_sink(void *context, ccx_int row_dof,
                                     ccx_int col_dof, double value)
{
    CcxEigenContactSink *sink = (CcxEigenContactSink *)context;
    CcxDofTerm single_row;
    CcxDofTerm single_col;
    const CcxDofTerm *row_terms;
    const CcxDofTerm *col_terms;
    int row_count;
    int col_count;
    int i;
    int j;

    if (sink->failed || value == 0.0 || row_dof < 0 ||
        col_dof < 0 ||
        (size_t)row_dof >= sink->global_dof_count ||
        (size_t)col_dof >= sink->global_dof_count) {
        return;
    }
    eigen_contact_dof_terms(sink->free_index, sink->expansions, row_dof,
                            &single_row, &row_terms, &row_count);
    eigen_contact_dof_terms(sink->free_index, sink->expansions, col_dof,
                            &single_col, &col_terms, &col_count);
    if (row_count == 0 || col_count == 0) {
        return;
    }
    for (i = 0; i < row_count; ++i) {
        for (j = 0; j < col_count; ++j) {
            ccx_int row = row_terms[i].index;
            ccx_int col = col_terms[j].index;
            double transformed = value * row_terms[i].coefficient *
                                 col_terms[j].coefficient;

            if (transformed == 0.0) {
                continue;
            }
            if (eigen_contact_append_entry(
                    sink->entries, sink->entry_count, sink->entry_capacity,
                    row, col, transformed, sink->error) != CCX_OK) {
                sink->failed = 1;
                return;
            }
            if (row == col) {
                sink->diagonal[row] += transformed;
            }
        }
    }
}

/*
 * 特征值接触切线装配期间忽略残差内力回调。
 * context：未使用；dof：整体自由度；value：内力值。
 */
static void eigen_contact_force_sink(void *context, ccx_int dof,
                                     double value)
{
    (void)context;
    (void)dof;
    (void)value;
}

/*
 * 校验接触或绑定模型在频率分析中的适用性。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：适用返回 CCX_OK，屈曲、温度、非实体单元、C3D8I 或混合维数
 * 返回相应错误码。
 */
int ccx_eigen_validate_contact_frequency(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxError *error)
{
    int has_2d = 0;
    int has_3d = 0;
    size_t i;

    if (model->contact_pair_count <= 0 && model->tie_count <= 0) {
        return CCX_OK;
    }
    if (spec->has_buckle) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "屈曲分析暂不支持接触或绑定模型");
        return error->code;
    }
    if (model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触或绑定频率分析暂不支持 *PRE-TENSION SECTION");
        return error->code;
    }
    if (spec->temperature_count > 0 ||
        (spec->has_preload && spec->preload_temperature_count > 0)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触或绑定频率分析暂不支持温度载荷");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触或绑定频率分析只支持三维实体或二维实体单元：%"
                          PRId64, element->id);
            return error->code;
        }
        if (element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "C3D8I 不协调模式实体单元不支持接触或绑定频率分析：%"
                          PRId64, element->id);
            return error->code;
        }
        if (info->dimension == 2) {
            has_2d = 1;
        } else {
            has_3d = 1;
        }
    }
    if (has_2d && has_3d) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触或绑定频率分析不能混合二维和三维实体单元");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 估算接触/绑定频率求解使用的绑定罚刚度尺度。
 * model：模型；spec：分析请求；scale：输出最大单元切线对角值；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，单元缓存或材料求值失败返回相应错误码。
 * 与非线性静力初始化在零位移参考构型估算的尺度规则一致，使预载前后
 * 绑定罚刚度保持相同定义。
 */
static int eigen_contact_estimate_scale(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        double *scale, CcxError *error)
{
    ccx_int *state_offset = NULL;
    CcxMaterialHistory *history = NULL;
    size_t total_state = 0;
    size_t i;
    double maximum = 0.0;
    int status = CCX_OK;
    int small_strain;

    state_offset = (ccx_int *)calloc(
        model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*state_offset));
    if (state_offset == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触绑定刚度估算状态偏移失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        const CcxQuadratureRule *rule;

        state_offset[i] = -1;
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID) {
            continue;
        }
        rule = ccx_solid_quadrature(element->type);
        state_offset[i] = (ccx_int)total_state;
        total_state += (rule != NULL) ? (size_t)rule->point_count : 0;
    }
    history = (CcxMaterialHistory *)calloc(
        total_state > 0 ? total_state : 1, sizeof(*history));
    if (history == NULL) {
        free(state_offset);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触绑定刚度估算材料历史失败");
        return error->code;
    }
    small_strain =
        (spec->has_preload ? (spec->preload_nlgeom ? 0 : 1)
                           : (spec->nlgeom ? 0 : 1));
    for (i = 0; i < (size_t)model->element_count; ++i) {
        CcxNlElementCache cache;
        double local_u[CCX_MAX_ELEMENT_DOFS];
        double local_f[CCX_MAX_ELEMENT_DOFS];
        double local_k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double local_change[CCX_MAX_ELEMENT_NODES];
        double local_total[CCX_MAX_ELEMENT_NODES];
        const CcxMaterialHistory *element_history = NULL;
        int dof_count;
        int a;

        if (state_offset[i] < 0) {
            continue;
        }
        status = nl_build_element_cache(model, (ccx_int)i, &cache, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        cache.small_strain = small_strain;
        cache.symmetrize_tangent = 1;
        dof_count = cache.local_dof_count;
        memset(local_u, 0, sizeof(local_u));
        memset(local_f, 0, sizeof(local_f));
        memset(local_k, 0, sizeof(local_k));
        memset(local_change, 0, sizeof(local_change));
        for (a = 0; a < cache.node_count; ++a) {
            local_total[a] =
                model->nodes[cache.element->node_index[a]]
                    .initial_temperature;
        }
        if (state_offset[i] >= 0) {
            element_history = &history[state_offset[i]];
        }
        status = nl_element_internal(&cache, local_u, local_f, local_k,
                                     element_history, NULL, local_change,
                                     local_total, 0.0, 0.0, error);
        if (status != CCX_OK) {
            free(cache.local_stiffness);
            goto cleanup;
        }
        for (a = 0; a < dof_count; ++a) {
            double value =
                fabs(local_k[(size_t)a * (size_t)dof_count + (size_t)a]);

            if (value > maximum) {
                maximum = value;
            }
        }
        free(cache.local_stiffness);
    }
    if (!(maximum > 0.0) || !isfinite(maximum)) {
        maximum = 1.0;
    }
    *scale = maximum;

cleanup:
    free(history);
    free(state_offset);
    return status;
}

/*
 * 用已提交接触状态记录恢复单个接触节点或积分片状态。
 * state：输出接触状态；status：预载静力结果中的接触状态记录。
 */
static void eigen_contact_restore_state(CcxContactNodeState *state,
                                        const CcxContactStatus *status)
{
    int a;

    memset(state, 0, sizeof(*state));
    state->active = status->active;
    state->stick = status->stick;
    state->face_index = status->master_face_index;
    state->xi = status->xi;
    state->eta = status->eta;
    state->gap = status->gap;
    state->pressure = status->pressure;
    state->slip = status->slip;
    state->slave_area = status->slave_area;
    state->contact_energy = status->contact_energy;
    state->local_traction[0] = status->local_traction[0];
    state->local_traction[1] = status->local_traction[1];
    state->local_relative[0] = status->local_relative[0];
    state->local_relative[1] = status->local_relative[1];
    for (a = 0; a < 3; ++a) {
        state->normal[a] = status->normal[a];
        state->tangent1[a] = status->tangent1[a];
        state->tangent2[a] = status->tangent2[a];
        state->traction[a] = status->traction[a];
        state->relative_displacement[a] =
            status->relative_displacement[a];
    }
}

/*
 * 把预载静力结果保存的接触状态恢复到新构建的接触工作区。
 * workspace：接触工作区；preload_result：预载静力结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，状态记录数量或顺序不匹配返回 CCX_ERR_MODEL。
 * 只恢复非 TIED 接触对的已提交/试验状态；TIED 对与 *TIE 锚点无历史状态。
 */
static int eigen_contact_restore_preload(const CcxContactWorkspace *workspace,
                                         const CcxStaticResult *preload_result,
                                         CcxError *error)
{
    size_t expected = 0;
    size_t offset = 0;
    int pair_index;

    if (preload_result == NULL) {
        return CCX_OK;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        const CcxContactPairCache *cache = &workspace->pairs[pair_index];

        if (cache->tied) {
            continue;
        }
        expected += cache->surface_to_surface
                        ? (size_t)cache->patch_count
                        : (size_t)cache->slave_count;
    }
    if ((size_t)preload_result->contact_status_count != expected) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "预载接触状态数量与接触缓存不一致");
        return error->code;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        ccx_int j;

        if (cache->tied) {
            continue;
        }
        if (cache->surface_to_surface) {
            for (j = 0; j < cache->patch_count; ++j) {
                const CcxContactStatus *status =
                    &preload_result->contact_statuses[offset++];
                CcxContactPatch *patch = &cache->patches[j];

                if (status->pair_index != pair_index ||
                    !status->surface_to_surface) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "预载面面接触状态顺序不一致");
                    return error->code;
                }
                eigen_contact_restore_state(&patch->committed, status);
                patch->trial = patch->committed;
            }
        } else {
            for (j = 0; j < cache->slave_count; ++j) {
                const CcxContactStatus *status =
                    &preload_result->contact_statuses[offset++];

                if (status->pair_index != pair_index ||
                    status->surface_to_surface ||
                    status->slave_node_index != cache->slave_nodes[j]) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "预载节点面接触状态顺序不一致");
                    return error->code;
                }
                eigen_contact_restore_state(&cache->committed[j], status);
                cache->trial[j] = cache->committed[j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 在参考状态或静力预载状态装配接触与绑定切线刚度到特征值刚度数组。
 * model：模型；spec：分析请求；preload_result：预载静力结果，无预载时为 NULL；
 * free_index：整体自由度到自由方程映射；expansions：依赖自由度展开式；
 * free_count：基本自由方程数量；entries：稀疏条目数组地址；entry_count：
 * 条目数量地址；entry_capacity：条目容量地址；diagonal：自由方程对角线数组；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，接触工作区构建、状态恢复、接触装配或条目追加
 * 失败返回相应错误码。只有 PERTURBATION 频率步调用本函数；接触/绑定在
 * 预载 NLGEOM 构型下按当前几何计算，并用预载静力提交的粘着/滑动状态
 * 选择摩擦切线分支。
 */
int ccx_eigen_assemble_contact_tangent(
    const CcxModel *model, const CcxAnalysisSpec *spec,
    const CcxStaticResult *preload_result, const ccx_int *free_index,
    const CcxDofExpansion *expansions, size_t free_count,
    CcxSolverEntry **entries, size_t *entry_count, size_t *entry_capacity,
    double *diagonal, CcxError *error)
{
    CcxContactWorkspace workspace;
    CcxEigenContactSink sink;
    double *u_global = NULL;
    double tie_stiffness = 1.0;
    int needs_tie = 0;
    int finite_sliding;
    int pair_index;
    int status = CCX_OK;
    size_t node_global_dof;
    size_t i;
    ccx_int c;

    (void)free_count;
    if (model->contact_pair_count <= 0 && model->tie_count <= 0) {
        return CCX_OK;
    }
    memset(&workspace, 0, sizeof(workspace));
    if (model->tie_count > 0) {
        needs_tie = 1;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        ccx_int interaction_index = ccx_model_find_interaction(
            model, model->contact_pairs[pair_index].interaction);

        if (interaction_index != CCX_INDEX_NONE &&
            model->interactions[interaction_index].behavior_tied) {
            needs_tie = 1;
        }
    }
    if (needs_tie) {
        double scale = 1.0;

        status = eigen_contact_estimate_scale(model, spec, &scale, error);
        if (status != CCX_OK) {
            return status;
        }
        tie_stiffness = 1.0e4 * scale;
    }
    finite_sliding = (spec->has_preload && spec->preload_nlgeom) ? 1 : 0;
    status = ccx_contact_workspace_build(&workspace, model, finite_sliding,
                                         tie_stiffness, error);
    if (status != CCX_OK) {
        return status;
    }
    workspace.symmetric_tangent = 1;
    workspace.use_committed_stick_state = 1;
    for (i = 0; (ccx_int)i < spec->contact_pair_change_count; ++i) {
        const CcxContactPairChange *change =
            &spec->contact_pair_changes[i];

        status = ccx_contact_workspace_set_pair_disabled(
            &workspace, change->pair_index, change->disabled, error);
        if (status != CCX_OK) {
            ccx_contact_workspace_free(&workspace);
            return status;
        }
    }
    if (spec->has_preload) {
        /*
         * 禁用接触对仍保留在工作区中并按其顺序消费预载接触状态记录，
         * 仅在后续 ccx_contact_assemble 中跳过其切线与力贡献，避免状态错位。
         */
        status = eigen_contact_restore_preload(&workspace, preload_result,
                                               error);
        if (status != CCX_OK) {
            ccx_contact_workspace_free(&workspace);
            return status;
        }
    }
    node_global_dof = (size_t)model->node_count * 6;
    u_global = (double *)calloc(
        node_global_dof > 0 ? node_global_dof : 1, sizeof(*u_global));
    if (u_global == NULL) {
        ccx_contact_workspace_free(&workspace);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触特征值切线位移数组失败");
        return error->code;
    }
    if (spec->has_preload && preload_result != NULL &&
        preload_result->displacements != NULL) {
        for (i = 0; i < (size_t)model->node_count; ++i) {
            for (c = 0; c < 3; ++c) {
                u_global[i * 6 + (size_t)c] =
                    preload_result->displacements[i * 3 + (size_t)c];
            }
        }
    }
    memset(&sink, 0, sizeof(sink));
    sink.entries = entries;
    sink.entry_count = entry_count;
    sink.entry_capacity = entry_capacity;
    sink.free_index = free_index;
    sink.expansions = expansions;
    sink.diagonal = diagonal;
    sink.global_dof_count = node_global_dof;
    sink.error = error;
    status = ccx_contact_assemble(&workspace, u_global, 1,
                                  eigen_contact_force_sink,
                                  eigen_contact_entry_sink, &sink, error);
    free(u_global);
    ccx_contact_workspace_free(&workspace);
    if (status != CCX_OK) {
        return status;
    }
    if (sink.failed) {
        return error->code;
    }
    return CCX_OK;
}
