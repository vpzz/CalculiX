/*
 * 结构动力学：隐式动力三维节点-面接触线性化刚度与接触阻尼装配。
 */

#include "dynamics_internal.h"
#include "contact.h"

/*
 * 接触刚度装配回调上下文。
 * system 为动力系统；stiffness_capacity、initial_stiffness_capacity 为
 * 刚度与初始刚度条目数组容量指针；add_initial 表示是否同时写入初始刚度；
 * status 记录回调期间首个错误；error 为错误对象。
 */
typedef struct CcxDynamicContactSinkContext {
    CcxDynamicSystem *system;
    size_t *stiffness_capacity;
    size_t *initial_stiffness_capacity;
    int add_initial;
    int status;
    CcxError *error;
} CcxDynamicContactSinkContext;

/*
 * 在接触装配中忽略参考构型初始接触压力对应的残差内力。
 * context：未使用；global_dof：整体自由度；value：内力值。
 * 本阶段按参考构型切线描述接触，不把常数压力项加入外部载荷。
 */
static void dyn_contact_discard_force(void *context, ccx_int global_dof,
                                      double value)
{
    (void)context;
    (void)global_dof;
    (void)value;
}

/*
 * 把接触评估返回的局部切线条目经动力学自由度映射写入刚度和初始刚度。
 * context：装配上下文；row_dof、col_dof：整体平移自由度索引；
 * value：切线刚度值。若任一映射写入失败则保存错误并跳过后续条目。
 */
static void dyn_contact_stiffness_sink(void *context, ccx_int row_dof,
                                       ccx_int col_dof, double value)
{
    CcxDynamicContactSinkContext *sink =
        (CcxDynamicContactSinkContext *)context;

    if (sink->status != CCX_OK || value == 0.0) {
        return;
    }
    sink->status = dyn_assemble_entry(
        sink->system, row_dof, col_dof, value, &sink->system->stiffness,
        &sink->system->stiffness_count, sink->stiffness_capacity,
        sink->error);
    if (sink->status == CCX_OK && sink->add_initial) {
        sink->status = dyn_assemble_entry(
            sink->system, row_dof, col_dof, value,
            &sink->system->initial_stiffness,
            &sink->system->initial_stiffness_count,
            sink->initial_stiffness_capacity, sink->error);
    }
}

/*
 * 校验隐式动力学与接触组合的支持边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：合法返回 CCX_OK；显式动力、预载、*TIE、面面接触、TIED 或摩擦
 * 等未支持组合返回 CCX_ERR_UNSUPPORTED/CCX_ERR_INPUT 并填写错误消息。
 */
int dyn_contact_validate(const CcxModel *model,
                         const CcxAnalysisSpec *spec, CcxError *error)
{
    ccx_int pair_index;

    if (model->contact_pair_count <= 0) {
        return CCX_OK;
    }
    if (spec->dynamic_explicit) {
        int has_massless = 0;
        int has_penalty = 0;

        for (pair_index = 0; pair_index < model->contact_pair_count;
             ++pair_index) {
            if (model->contact_pairs[pair_index].type == 3) {
                has_massless = 1;
            } else {
                has_penalty = 1;
            }
        }
        if (has_massless && has_penalty) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式动力接触对不能混合 MASSLESS 与非质量less类型");
            return error->code;
        }
        if (has_massless) {
            return dyn_massless_contact_validate(model, spec, error);
        }
        return dyn_penalty_contact_validate(model, spec, error);
    }
    if (model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "隐式动力接触暂不支持与 *TIE 绑定组合");
        return error->code;
    }
    if (spec->has_preload) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "含接触的预载动力学暂不支持");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        ccx_int interaction_index;
        const CcxSurfaceInteraction *interaction;

        if (pair->type == 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*CONTACT PAIR,TYPE=MASSLESS 仅支持 "
                          "*DYNAMIC,EXPLICIT 显式动力学");
            return error->code;
        }
        if (pair->type == 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触仅支持 TYPE=NODE TO SURFACE，"
                          "暂不支持 TYPE=SURFACE TO SURFACE");
            return error->code;
        }
        if (pair->type != 1) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触仅支持 TYPE=NODE TO SURFACE");
            return error->code;
        }
        interaction_index = ccx_model_find_interaction(model,
                                                       pair->interaction);
        if (interaction_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            return error->code;
        }
        interaction = &model->interactions[interaction_index];
        if (!interaction->behavior_defined ||
            (!interaction->behavior_linear &&
             !interaction->behavior_hard &&
             !interaction->behavior_exponential &&
             !interaction->behavior_tied &&
             !interaction->behavior_tabular)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触相互作用缺少 *SURFACE BEHAVIOR：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->behavior_tied) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持 TIED 接触对：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->friction_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持 *FRICTION：%s",
                          pair->interaction);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 在零位移参考构型装配三维节点-面接触切线刚度与接触阻尼矩阵。
 * model：模型；system：动力系统（已建立自由度映射）；dash_entries、
 * dash_count、dash_capacity：接触阻尼稀疏条目状态；stiffness_capacity、
 * initial_stiffness_capacity：刚度与初始刚度条目容量地址；error：错误对象。
 * 接触刚度由零位移接触评估切线得到并同时写入 system.stiffness 与
 * system.initial_stiffness；接触阻尼按相互作用阻尼系数与切向比例在从节点
 * 面积、法向和主面权重上装配后写入 dash_entries。返回值：成功返回 CCX_OK，
 * 接触几何、二维/绑定/摩擦组合或内存失败返回相应错误码。
 */
int dyn_contact_assemble(const CcxModel *model, CcxDynamicSystem *system,
                         CcxSolverEntry **dash_entries, size_t *dash_count,
                         size_t *dash_capacity, size_t *stiffness_capacity,
                         size_t *initial_stiffness_capacity,
                         CcxError *error)
{
    CcxContactWorkspace workspace;
    CcxDynamicContactSinkContext sink;
    double *zero_u = NULL;
    ccx_int global_dof_count;
    int status = CCX_OK;
    int pair_index;

    memset(&workspace, 0, sizeof(workspace));
    if (model->contact_pair_count <= 0) {
        return CCX_OK;
    }
    status = ccx_contact_workspace_build(&workspace, model, 0, 0.0, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (pair_index = 0; pair_index < workspace.pair_count; ++pair_index) {
        const CcxContactPairCache *cache = &workspace.pairs[pair_index];

        if (cache->dimension2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持二维或轴对称实体接触");
            status = error->code;
            goto cleanup;
        }
        if (cache->tied) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持 TIED 接触对");
            status = error->code;
            goto cleanup;
        }
        if (cache->surface_to_surface) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持 TYPE=SURFACE TO SURFACE");
            status = error->code;
            goto cleanup;
        }
        if (cache->friction_enabled) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "隐式动力接触暂不支持 *FRICTION");
            status = error->code;
            goto cleanup;
        }
    }
    global_dof_count = model->node_count * 6;
    zero_u = (double *)calloc(
        global_dof_count > 0 ? (size_t)global_dof_count : 1, sizeof(*zero_u));
    if (zero_u == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配动力接触零位移向量失败");
        status = error->code;
        goto cleanup;
    }
    sink.system = system;
    sink.stiffness_capacity = stiffness_capacity;
    sink.initial_stiffness_capacity = initial_stiffness_capacity;
    sink.add_initial = 1;
    sink.status = CCX_OK;
    sink.error = error;
    status = ccx_contact_assemble(&workspace, zero_u, 1,
                                  dyn_contact_discard_force,
                                  dyn_contact_stiffness_sink, &sink, error);
    if (status == CCX_OK) {
        status = sink.status;
    }
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (pair_index = 0; pair_index < workspace.pair_count; ++pair_index) {
        const CcxContactPairCache *cache = &workspace.pairs[pair_index];
        double damping;
        double tangent_fraction;
        ccx_int slave_index;

        damping = (cache->interaction != NULL &&
                   cache->interaction->contact_damping_defined)
                      ? cache->interaction->contact_damping
                      : 0.0;
        tangent_fraction =
            (cache->interaction != NULL &&
             cache->interaction->contact_damping_defined)
                ? cache->interaction->contact_damping_tangent_fraction
                : 0.0;
        if (!(damping > 0.0)) {
            continue;
        }
        for (slave_index = 0; slave_index < cache->slave_count;
             ++slave_index) {
            const CcxContactNodeState *state =
                &cache->trial[slave_index];
            CcxContactProjection projection;
            ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
            double signs[CCX_CONTACT_MAX_LOCAL_NODES];
            double relative[3][3];
            ccx_int slave_node;
            ccx_int local_count;
            ccx_int i;
            int a;
            int b;

            if (!state->active) {
                continue;
            }
            if (!(state->slave_area > 0.0) ||
                !isfinite(state->slave_area)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "动力接触激活从节点面积无效");
                status = error->code;
                goto cleanup;
            }
            slave_node = cache->slave_nodes[slave_index];
            status = ccx_contact_project_point(
                cache->master_surface, model, NULL,
                model->nodes[slave_node].xyz, &projection, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            local_count = projection.master_node_count + 1;
            if (local_count > CCX_CONTACT_MAX_LOCAL_NODES) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "动力接触局部节点数量超限");
                status = error->code;
                goto cleanup;
            }
            local_nodes[0] = slave_node;
            signs[0] = 1.0;
            for (i = 0; i < projection.master_node_count; ++i) {
                local_nodes[i + 1] = projection.master_nodes[i];
                signs[i + 1] = -projection.weights[i];
            }
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    double normal_product =
                        state->normal[a] * state->normal[b];
                    double identity = (a == b) ? 1.0 : 0.0;
                    relative[a][b] =
                        state->slave_area * damping * normal_product;
                    if (tangent_fraction > 0.0) {
                        relative[a][b] +=
                            state->slave_area * damping * tangent_fraction *
                            (identity - normal_product);
                    }
                }
            }
            for (i = 0; i < local_count; ++i) {
                for (ccx_int j = 0; j < local_count; ++j) {
                    double block_scale = signs[i] * signs[j];
                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            double value =
                                block_scale * relative[a][b];
                            if (value == 0.0) {
                                continue;
                            }
                            status = dyn_assemble_entry(
                                system, local_nodes[i] * 6 + a,
                                local_nodes[j] * 6 + b, value, dash_entries,
                                dash_count, dash_capacity, error);
                            if (status != CCX_OK) {
                                goto cleanup;
                            }
                        }
                    }
                }
            }
        }
    }
    status = CCX_OK;

cleanup:
    free(zero_u);
    ccx_contact_workspace_free(&workspace);
    return status;
}
