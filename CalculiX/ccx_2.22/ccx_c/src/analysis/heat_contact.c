/*
 * 热传导接触间隙导热：heat_contact 源文件。
 * 校验纯热分析中的 *GAP CONDUCTANCE 接触对，按接触几何、从面代表面积
 * 与主面投影权重装配界面导热刚度 h*A*(T_slave-T_master) 的对称贡献。
 */

#include "heat_internal.h"
#include "../contact/contact_internal.h"

/* 单个间隙导热局部节点列表容量（从面 8 节点加主面 8 节点）。 */
#define HEAT_CONTACT_LOCAL_MAX 16

/*
 * 校验纯热传导分析中的接触与绑定定义。
 * model：模型；error：错误对象。
 * 返回值：无接触时返回 CCX_OK；每个接触对的相互作用必须已定义
 * *SURFACE BEHAVIOR 与 *GAP CONDUCTANCE，且不得为 TIED、摩擦或接触阻尼
 * 机械组合；存在 *TIE 时明确拒绝。
 */
int ccx_heat_validate_contact(const CcxModel *model, CcxError *error)
{
    ccx_int pair_index;

    if (model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "纯热传导不支持 *TIE 绑定定义");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        const CcxSurfaceInteraction *interaction;
        ccx_int interaction_index;

        if (pair->slave_surface < 0 ||
            pair->slave_surface >= model->surface_count ||
            pair->master_surface < 0 ||
            pair->master_surface >= model->surface_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "纯热传导接触对引用了不存在的表面");
            return error->code;
        }
        interaction_index =
            ccx_model_find_interaction(model, pair->interaction);
        if (interaction_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "纯热传导接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            return error->code;
        }
        interaction = &model->interactions[interaction_index];
        if (!interaction->behavior_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "纯热传导接触对相互作用缺少 *SURFACE BEHAVIOR：%s",
                          interaction->name);
            return error->code;
        }
        if (!interaction->gap_conductance_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "纯热传导接触对缺少 *GAP CONDUCTANCE：%s",
                          interaction->name);
            return error->code;
        }
        if (interaction->behavior_tied) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "纯热传导间隙导热不支持 TIED 绑定接触：%s",
                          interaction->name);
            return error->code;
        }
        if (interaction->friction_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "纯热传导间隙导热不支持 *FRICTION 摩擦组合：%s",
                          interaction->name);
            return error->code;
        }
        if (interaction->contact_damping_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "纯热传导间隙导热不支持 *CONTACT DAMPING 组合：%s",
                          interaction->name);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按接触压力-过盈规律计算当前参考构型间隙下的接触压力。
 * cache：接触对缓存（含压力规律参数）；gap：法向间隙（负值为过盈）；
 * pressure：输出接触压力；error：错误对象。
 * 返回值：成功返回 CCX_OK，压力规律或表格参数无效返回相应错误码。
 */
static int heat_contact_pressure(const CcxContactPairCache *cache,
                                 double gap, double *pressure,
                                 CcxError *error)
{
    double tangent;
    double energy;

    if (cache->pressure_law == 3 &&
        (cache->tabular_points == NULL || cache->tabular_count < 2)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热接触的 TABULAR 压力表无效");
        return error->code;
    }
    contact_normal_law_values(
        cache->pressure_law, cache->normal_stiffness, cache->exponential_beta,
        cache->exponential_p0, cache->linear_epsilon, cache->tabular_points,
        cache->tabular_count, gap, pressure, &tangent, &energy);
    if (!isfinite(*pressure)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热接触压力计算得到非有限数");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 向稀疏矩阵追加局部节点列表 a 生成的间隙导热条目 c*a_p*a_q。
 * entries/count/capacity：稀疏条目数组与容量；nodes：局部节点索引；
 * weights：局部温度插值系数（从面正、主面负）；count_local：局部节点数；
 * coefficient：h*A；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点无效、数值非有限或内存不足返回错误码。
 */
static int heat_contact_add_local(CcxSolverEntry **entries, size_t *count,
                                  size_t *capacity,
                                  const ccx_int nodes[HEAT_CONTACT_LOCAL_MAX],
                                  const double weights[HEAT_CONTACT_LOCAL_MAX],
                                  int count_local, double coefficient,
                                  ccx_int node_count, CcxError *error)
{
    int p;
    int q;

    if (!(coefficient > 0.0) || !isfinite(coefficient)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热 h*A 必须为正的有限数");
        return error->code;
    }
    for (p = 0; p < count_local; ++p) {
        if (nodes[p] < 0 || nodes[p] >= node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "间隙导热引用了不存在的接触节点");
            return error->code;
        }
        for (q = 0; q < count_local; ++q) {
            double value = coefficient * weights[p] * weights[q];
            int status;

            if (value == 0.0) {
                continue;
            }
            if (!isfinite(value)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "间隙导热刚度条目不是有限数");
                return error->code;
            }
            status = ccx_heat_append_entry(entries, count, capacity, nodes[p],
                                           nodes[q], value, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 为一个间隙导热节点-面接触对生成全部从节点的热刚度条目。
 * model：模型；cache：接触对缓存（从节点面积已按参考构型计算）；
 * entries/count/capacity：全局节点索引稀疏条目；error：错误对象。
 * 返回值：成功返回 CCX_OK，投影、面积、压力、导热系数或内存错误返回
 * 相应错误码。每个从节点按 h*A 生成从节点与主面插值权重的对称贡献。
 */
static int heat_contact_node_pair(const CcxModel *model,
                                  const CcxContactPairCache *cache,
                                  CcxSolverEntry **entries, size_t *count,
                                  size_t *capacity, CcxError *error)
{
    const CcxSurfaceInteraction *interaction = cache->interaction;
    ccx_int slave_index;

    for (slave_index = 0; slave_index < cache->slave_count; ++slave_index) {
        ccx_int slave_node = cache->slave_nodes[slave_index];
        const double *xyz;
        CcxContactProjection projection;
        ccx_int nodes[HEAT_CONTACT_LOCAL_MAX];
        double weights[HEAT_CONTACT_LOCAL_MAX];
        double area;
        double gap;
        double gap_shift;
        double pressure;
        double conductance;
        double coefficient;
        int local_count = 0;
        int j;
        int status;

        if (slave_node < 0 || slave_node >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "间隙导热从节点索引无效");
            return error->code;
        }
        xyz = model->nodes[slave_node].xyz;
        status = ccx_contact_project_point(cache->master_surface, model, NULL,
                                           xyz, &projection, error);
        if (status != CCX_OK) {
            return status;
        }
        area = cache->slave_areas[slave_index];
        if (!(area > 0.0)) {
            status = contact_master_fallback_area(model, &projection, NULL,
                                                  &area, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        gap_shift = (cache->slave_gap_shift != NULL)
                        ? cache->slave_gap_shift[slave_index]
                        : 0.0;
        gap = (xyz[0] - projection.point[0]) * projection.normal[0] +
              (xyz[1] - projection.point[1]) * projection.normal[1] +
              (xyz[2] - projection.point[2]) * projection.normal[2] +
              gap_shift;
        status = heat_contact_pressure(cache, gap, &pressure, error);
        if (status != CCX_OK) {
            return status;
        }
        conductance = ccx_model_eval_gap_conductance(
            interaction, pressure, 0.0, error);
        if (!(conductance > 0.0) || !isfinite(conductance)) {
            if (error->code == CCX_OK) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "间隙导热系数必须为正的有限数");
            }
            return error->code;
        }
        coefficient = conductance * area;
        nodes[local_count] = slave_node;
        weights[local_count] = 1.0;
        ++local_count;
        for (j = 0; j < projection.master_node_count; ++j) {
            nodes[local_count] = projection.master_nodes[j];
            weights[local_count] = -projection.weights[j];
            ++local_count;
        }
        status = heat_contact_add_local(
            entries, count, capacity, nodes, weights, local_count,
            coefficient, model->node_count, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 为一个间隙导热面-面接触积分片生成热刚度条目。
 * model：模型；cache：接触对缓存；patch：从面积分片；entries/count/
 * capacity：全局节点索引稀疏条目；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何退化、投影、压力、导热系数或内存错误
 * 返回相应错误码。积分片按从面形函数与主面投影形函数生成
 * h*A*(Σ w_k T_k - Σ N_j T_j) 的对称刚度贡献。
 */
static int heat_contact_surface_patch(const CcxModel *model,
                                      const CcxContactPairCache *cache,
                                      const CcxContactPatch *patch,
                                      CcxSolverEntry **entries,
                                      size_t *count, size_t *capacity,
                                      CcxError *error)
{
    const CcxSurfaceInteraction *interaction = cache->interaction;
    double shape[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    double point[3] = {0.0, 0.0, 0.0};
    double tangent_r[3] = {0.0, 0.0, 0.0};
    double tangent_s[3] = {0.0, 0.0, 0.0};
    double cross[3];
    double area;
    double gap;
    double pressure;
    double conductance;
    double coefficient;
    CcxContactProjection projection;
    ccx_int nodes[HEAT_CONTACT_LOCAL_MAX];
    double weights[HEAT_CONTACT_LOCAL_MAX];
    int local_count = 0;
    int k;
    int j;
    int status;

    if (patch->node_count < 3 || patch->node_count > 8 ||
        !contact_surface_face_shape(patch->node_count, patch->natural_r,
                                    patch->natural_s, shape, dr, ds)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "间隙导热面面接触积分片形函数不受支持");
        return error->code;
    }
    for (k = 0; k < patch->node_count; ++k) {
        ccx_int node = patch->slave_nodes[k];
        int c;

        if (node < 0 || node >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "间隙导热面面接触从节点索引无效");
            return error->code;
        }
        for (c = 0; c < 3; ++c) {
            double value = model->nodes[node].xyz[c];

            point[c] += shape[k] * value;
            tangent_r[c] += dr[k] * value;
            tangent_s[c] += ds[k] * value;
        }
    }
    cross[0] = tangent_r[1] * tangent_s[2] - tangent_r[2] * tangent_s[1];
    cross[1] = tangent_r[2] * tangent_s[0] - tangent_r[0] * tangent_s[2];
    cross[2] = tangent_r[0] * tangent_s[1] - tangent_r[1] * tangent_s[0];
    area = patch->weight_factor * sqrt(cross[0] * cross[0] +
                                       cross[1] * cross[1] +
                                       cross[2] * cross[2]);
    if (!(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热面面接触积分片面积无效");
        return error->code;
    }
    status = ccx_contact_project_point(cache->master_surface, model, NULL,
                                       point, &projection, error);
    if (status != CCX_OK) {
        return status;
    }
    gap = (point[0] - projection.point[0]) * projection.normal[0] +
          (point[1] - projection.point[1]) * projection.normal[1] +
          (point[2] - projection.point[2]) * projection.normal[2] +
          patch->gap_shift;
    status = heat_contact_pressure(cache, gap, &pressure, error);
    if (status != CCX_OK) {
        return status;
    }
    conductance = ccx_model_eval_gap_conductance(interaction, pressure, 0.0,
                                                 error);
    if (!(conductance > 0.0) || !isfinite(conductance)) {
        if (error->code == CCX_OK) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "间隙导热系数必须为正的有限数");
        }
        return error->code;
    }
    coefficient = conductance * area;
    for (k = 0; k < patch->node_count; ++k) {
        nodes[local_count] = patch->slave_nodes[k];
        weights[local_count] = shape[k];
        ++local_count;
    }
    for (j = 0; j < projection.master_node_count; ++j) {
        nodes[local_count] = projection.master_nodes[j];
        weights[local_count] = -projection.weights[j];
        ++local_count;
    }
    return heat_contact_add_local(entries, count, capacity, nodes, weights,
                                  local_count, coefficient, model->node_count,
                                  error);
}

/*
 * 生成纯热传导全部 *GAP CONDUCTANCE 接触对的界面导热刚度条目。
 * model：模型；entries/count/capacity：输出全局节点索引稀疏条目数组；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，接触校验、接触工作区构建、几何投影、表格
 * 求值或内存错误返回相应错误码。当前仅支持三维节点-面与面-面接触对。
 */
int ccx_heat_contact_entries(const CcxModel *model,
                             CcxSolverEntry **entries, size_t *count,
                             size_t *capacity, CcxError *error)
{
    CcxContactWorkspace workspace;
    int pair_index;
    int status;

    if (model->contact_pair_count <= 0) {
        return CCX_OK;
    }
    status = ccx_heat_validate_contact(model, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(&workspace, 0, sizeof(workspace));
    status = ccx_contact_workspace_build(&workspace, model, 0, 1.0, error);
    if (status != CCX_OK) {
        return status;
    }
    for (pair_index = 0; pair_index < workspace.pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace.pairs[pair_index];

        if (cache->disabled) {
            continue;
        }
        if (cache->interaction == NULL ||
            !cache->interaction->gap_conductance_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "间隙导热接触对缺少 *GAP CONDUCTANCE");
            status = error->code;
            goto cleanup;
        }
        if (cache->dimension2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "纯热传导间隙导热暂不支持二维/轴对称接触对");
            status = error->code;
            goto cleanup;
        }
        if (cache->surface_to_surface) {
            ccx_int patch_index;

            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                status = heat_contact_surface_patch(
                    model, cache, &cache->patches[patch_index], entries,
                    count, capacity, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        } else {
            status = heat_contact_node_pair(model, cache, entries, count,
                                            capacity, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    status = CCX_OK;

cleanup:
    ccx_contact_workspace_free(&workspace);
    return status;
}
