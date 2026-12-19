/*
 * 接触与绑定：contact 源文件。
 */

#include "contact_internal.h"

/*
 * 判断节点号是否属于指定节点集。
 * model：模型；set_name：节点集名称；node_index：节点数组索引。
 * 返回值：节点集存在且包含该节点返回 1，否则返回 0。
 */
static int contact_node_in_set(const CcxModel *model, const char *set_name,
                               ccx_int node_index)
{
    ccx_int set_index;
    size_t i;

    if (set_name == NULL || set_name[0] == '\0' || node_index < 0 ||
        (size_t)node_index >= (size_t)model->node_count) {
        return 0;
    }
    set_index = ccx_model_find_node_set(model, set_name);
    if (set_index == CCX_INDEX_NONE) {
        return 0;
    }
    for (i = 0; i < (size_t)model->node_sets[set_index].count; ++i) {
        if (model->node_sets[set_index].ids[i] ==
            model->nodes[node_index].id) {
            return 1;
        }
    }
    return 0;
}

/*
 * 初始化空的接触求解工作区。
 * workspace：待初始化工作区。
 */
static void ccx_contact_workspace_init(CcxContactWorkspace *workspace)
{
    if (workspace != NULL) {
        memset(workspace, 0, sizeof(*workspace));
    }
}

/*
 * 释放接触求解工作区拥有的全部缓存并清零。
 * workspace：待释放工作区。
 */
void ccx_contact_workspace_free(CcxContactWorkspace *workspace)
{
    int i;

    if (workspace == NULL) {
        return;
    }
    if (workspace->pairs != NULL) {
        for (i = 0; i < workspace->pair_count; ++i) {
            free(workspace->pairs[i].slave_nodes);
            free(workspace->pairs[i].frozen_active);
            free(workspace->pairs[i].slave_areas);
            free(workspace->pairs[i].slave_gap_shift);
            free(workspace->pairs[i].slave_ramp_start_gap);
            free(workspace->pairs[i].committed);
            free(workspace->pairs[i].trial);
            free(workspace->pairs[i].patches);
            free(workspace->pairs[i].slave_stiffness_scale);
            free(workspace->pairs[i].patch_stiffness_scale);
            free(workspace->pairs[i].mortar_master_nodes);
            free(workspace->pairs[i].mortar_a);
            free(workspace->pairs[i].mortar_c);
            free(workspace->pairs[i].mortar_b);
            free(workspace->pairs[i].mortar_d);
            free(workspace->pairs[i].mortar_gap_offset);
            free(workspace->pairs[i].mortar_normal);
            free(workspace->pairs[i].mortar_tangent1);
            free(workspace->pairs[i].mortar_tangent2);
        }
        free(workspace->pairs);
    }
    if (workspace->ties != NULL) {
        for (i = 0; i < workspace->tie_count; ++i) {
            free(workspace->ties[i].anchors);
        }
        free(workspace->ties);
    }
    free(workspace->u_scratch);
    memset(workspace, 0, sizeof(*workspace));
}

/*
 * 为显式罚接触刚度缩放分配每从节点/每积分片缩放因子数组并初始化为 1。
 * workspace：已建立的接触工作区；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_contact_workspace_init_stiffness_scales(
    CcxContactWorkspace *workspace, CcxError *error)
{
    int pair_index;
    ccx_int i;

    if (workspace == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触工作区为空");
        return error->code;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];

        if (cache->surface_to_surface) {
            if (cache->patch_count <= 0) {
                continue;
            }
            free(cache->patch_stiffness_scale);
            cache->patch_stiffness_scale = (double *)malloc(
                (size_t)cache->patch_count *
                sizeof(*cache->patch_stiffness_scale));
            if (cache->patch_stiffness_scale == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配面面接触刚度缩放因子失败");
                return error->code;
            }
            for (i = 0; i < cache->patch_count; ++i) {
                cache->patch_stiffness_scale[i] = 1.0;
            }
        } else {
            if (cache->slave_count <= 0) {
                continue;
            }
            free(cache->slave_stiffness_scale);
            cache->slave_stiffness_scale = (double *)malloc(
                (size_t)cache->slave_count *
                sizeof(*cache->slave_stiffness_scale));
            if (cache->slave_stiffness_scale == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配节点面接触刚度缩放因子失败");
                return error->code;
            }
            for (i = 0; i < cache->slave_count; ++i) {
                cache->slave_stiffness_scale[i] = 1.0;
            }
        }
    }
    return CCX_OK;
}

/*
 * 根据模型建立接触对与绑定求解缓存。
 * workspace：待构建工作区；model：模型；finite_sliding：是否按当前构型更新接触几何；
 * tie_stiffness：绑定罚刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，面、相互作用或内存无效返回相应错误码。
 */
int ccx_contact_workspace_build(CcxContactWorkspace *workspace,
                                const CcxModel *model, int finite_sliding,
                                double tie_stiffness, CcxError *error)
{
    int pair_index;
    int tie_index;
    int tied_pair_count = 0;
    int total_tie_count;

    ccx_contact_workspace_free(workspace);
    ccx_contact_workspace_init(workspace);
    workspace->model = model;
    workspace->finite_sliding = finite_sliding ? 1 : 0;
    workspace->tie_stiffness = tie_stiffness;
    workspace->contact_ramp_fraction = 1.0;
    if (model->contact_pair_count > 0) {
        workspace->pairs = (CcxContactPairCache *)calloc(
            (size_t)model->contact_pair_count, sizeof(*workspace->pairs));
        if (workspace->pairs == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触对缓存失败");
            return error->code;
        }
        workspace->pair_count = (int)model->contact_pair_count;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        ccx_int interaction_index;
        ccx_int i;
        int status;

        cache->pair = pair;
        cache->slave_surface = &model->surfaces[pair->slave_surface];
        cache->master_surface = &model->surfaces[pair->master_surface];
        cache->disabled = 0;
        cache->activation_ramp = 0;
        cache->tie_index = -1;
        {
            int master_planar = 0;
            int master_axisymmetric = 0;
            int master_determined = 0;
            int slave_planar = 0;
            int slave_axisymmetric = 0;
            int slave_determined = 0;

            status = contact_surface_planar_dimension(
                model, cache->master_surface, &master_planar,
                &master_axisymmetric, &master_determined, error);
            if (status != CCX_OK) {
                goto failed;
            }
            status = contact_surface_planar_dimension(
                model, cache->slave_surface, &slave_planar,
                &slave_axisymmetric, &slave_determined, error);
            if (status != CCX_OK) {
                goto failed;
            }
            if (master_determined && slave_determined &&
                master_planar != slave_planar) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "接触对从面和主面不能混合二维和三维单元");
                goto failed;
            }
            if (master_planar && slave_planar &&
                master_axisymmetric != slave_axisymmetric) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "接触对从面和主面不能混合平面和轴对称单元");
                goto failed;
            }
            cache->dimension2 = master_planar || slave_planar;
            cache->axisymmetric =
                cache->dimension2
                    ? (master_planar ? master_axisymmetric
                                     : slave_axisymmetric)
                    : 0;
        }
        if (contact_validate_surface(model, cache->slave_surface, 0, error) !=
                CCX_OK ||
            contact_validate_surface(model, cache->master_surface, 1, error) !=
                CCX_OK) {
            goto failed;
        }
        cache->surface_to_surface = (pair->type == 2) ? 1 : 0;
        if (cache->surface_to_surface) {
            status = contact_s2s_validate_pair(model, cache, error);
            if (status != CCX_OK) {
                goto failed;
            }
        }
        interaction_index =
            ccx_model_find_interaction(model, pair->interaction);
        if (interaction_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "接触对引用了未定义的相互作用：%s",
                          pair->interaction);
            goto failed;
        }
        cache->interaction = &model->interactions[interaction_index];
        if (pair->type == 4) {
            status = contact_mortar_prepare_pair(model, cache, error);
            if (status != CCX_OK) {
                goto failed;
            }
            status = contact_mortar_build_pair(model, cache, error);
            if (status != CCX_OK) {
                goto failed;
            }
            continue;
        }
        if (!cache->interaction->behavior_defined ||
            (!cache->interaction->behavior_linear &&
             !cache->interaction->behavior_hard &&
             !cache->interaction->behavior_exponential &&
             !cache->interaction->behavior_tied &&
             !cache->interaction->behavior_tabular)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触相互作用缺少 *SURFACE BEHAVIOR：%s",
                          pair->interaction);
            goto failed;
        }
        cache->tied = cache->interaction->behavior_tied ? 1 : 0;
        if (cache->tied) {
            if (pair->adjust_mode != 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "TIED 接触暂不支持 *CONTACT PAIR 的 ADJUST：%s",
                              pair->interaction);
                goto failed;
            }
            if (pair->clearance_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "TIED 接触暂不支持 *CLEARANCE：%s",
                              pair->interaction);
                goto failed;
            }
            if (pair->type == 2 &&
                cache->interaction->normal_stiffness > 0.0) {
                cache->tied = 0;
                cache->tied_patch = 1;
            } else {
                ++tied_pair_count;
                continue;
            }
        }
        cache->normal_stiffness = cache->interaction->normal_stiffness;
        cache->pressure_law = 0;
        cache->linear_tension = 0.0;
        cache->linear_c0 = 0.0;
        cache->linear_epsilon = 0.0;
        cache->tabular_points = NULL;
        cache->tabular_count = 0;
        cache->exponential_c0 = 0.0;
        cache->exponential_p0 = 0.0;
        cache->exponential_beta = 0.0;
        if (cache->interaction->behavior_hard &&
            !(cache->normal_stiffness > 0.0)) {
            ccx_int material_index;
            for (material_index = 0;
                 material_index < model->material_count; ++material_index) {
                const CcxMaterial *material =
                    &model->materials[material_index];
                if (material->elastic_defined &&
                    material->young > 0.0 &&
                    isfinite(material->young)) {
                    cache->normal_stiffness = 50.0 * material->young;
                    break;
                }
            }
            if (!(cache->normal_stiffness > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "HARD 接触无法从弹性材料确定默认法向刚度");
                goto failed;
            }
        }
        if (cache->interaction->behavior_exponential) {
            cache->pressure_law = 1;
            cache->exponential_c0 =
                cache->interaction->exponential_c0;
            cache->exponential_p0 =
                cache->interaction->exponential_p0;
            cache->exponential_beta =
                log(100.0) / cache->exponential_c0;
            cache->normal_stiffness =
                cache->exponential_beta * cache->exponential_p0;
        } else if (cache->interaction->behavior_linear &&
                   cache->interaction->linear_extended) {
            const double pi = 3.14159265358979323846;
            cache->pressure_law = 2;
            cache->linear_tension = cache->interaction->linear_tension;
            cache->linear_c0 = cache->interaction->linear_c0;
            cache->linear_epsilon =
                cache->linear_tension * pi / cache->normal_stiffness;
            if (!isfinite(cache->linear_epsilon) ||
                !(cache->linear_epsilon > 0.0) ||
                !(cache->linear_c0 > 0.0) ||
                !isfinite(cache->linear_c0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "线性扩展接触参数 epsilon 或 c0 无效");
                goto failed;
            }
        } else if (cache->interaction->behavior_tabular) {
            cache->pressure_law = 3;
            cache->tabular_points = cache->interaction->tabular_points;
            cache->tabular_count = cache->interaction->tabular_count;
            if (cache->tabular_points == NULL ||
                cache->tabular_count < 2) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "TABULAR 接触至少需要两个数据点");
                goto failed;
            }
            for (i = 0; i < cache->tabular_count; ++i) {
                if (!isfinite(cache->tabular_points[i].overclosure) ||
                    !isfinite(cache->tabular_points[i].pressure) ||
                    (i > 0 &&
                     !(cache->tabular_points[i].overclosure >
                       cache->tabular_points[i - 1].overclosure +
                           1.0e-10))) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "TABULAR 接触表格数据无效或过盈量未严格递增");
                    goto failed;
                }
            }
        }
        cache->friction_enabled =
            cache->interaction->friction_defined ? 1 : 0;
        cache->friction_coefficient =
            cache->interaction->friction_coefficient;
        if (cache->interaction->friction_stiffness > 0.0) {
            cache->friction_stiffness =
                cache->interaction->friction_stiffness;
        } else if (cache->pressure_law == 3) {
            ccx_int material_index;
            double default_stiffness = 0.0;
            for (material_index = 0;
                 material_index < model->material_count; ++material_index) {
                const CcxMaterial *material =
                    &model->materials[material_index];
                if (material->elastic_defined &&
                    material->young > 0.0 &&
                    isfinite(material->young)) {
                    default_stiffness = 0.5 * material->young;
                    break;
                }
            }
            if (cache->friction_enabled &&
                !(default_stiffness > 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "TABULAR 接触摩擦无法从弹性材料确定默认切向刚度");
                goto failed;
            }
            cache->friction_stiffness = default_stiffness;
        } else {
            cache->friction_stiffness = cache->normal_stiffness;
        }
        if (cache->surface_to_surface) {
            status = contact_s2s_build_patches(model, cache, error);
            if (status != CCX_OK) {
                goto failed;
            }
            cache->slave_count = 0;
            continue;
        }
        cache->slave_count = cache->slave_surface->node_count;
        cache->slave_nodes = (ccx_int *)malloc(
            (size_t)cache->slave_count * sizeof(*cache->slave_nodes));
        cache->committed = (CcxContactNodeState *)calloc(
            (size_t)cache->slave_count, sizeof(*cache->committed));
        cache->trial = (CcxContactNodeState *)calloc(
            (size_t)cache->slave_count, sizeof(*cache->trial));
        if (cache->slave_nodes == NULL || cache->committed == NULL ||
            cache->trial == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触节点状态失败");
            goto failed;
        }
        for (i = 0; i < cache->slave_count; ++i) {
            cache->slave_nodes[i] = cache->slave_surface->node_indices[i];
            cache->committed[i].face_index = CCX_INDEX_NONE;
            cache->trial[i].face_index = CCX_INDEX_NONE;
        }
        if (contact_compute_slave_areas(model, cache, error) != CCX_OK) {
            goto failed;
        }
        if (pair->clearance_defined) {
            cache->slave_gap_shift = (double *)calloc(
                (size_t)cache->slave_count,
                sizeof(*cache->slave_gap_shift));
            if (cache->slave_gap_shift == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配接触间隙调整数组失败");
                goto failed;
            }
            for (i = 0; i < cache->slave_count; ++i) {
                ccx_int slave_node = cache->slave_nodes[i];
                CcxContactProjection projection;
                double initial_gap;
                int component;
                if (contact_project_surface(
                        cache->master_surface, model, NULL,
                        model->nodes[slave_node].xyz, &projection,
                        error) != CCX_OK) {
                    goto failed;
                }
                initial_gap = 0.0;
                for (component = 0; component < 3; ++component) {
                    initial_gap +=
                        (model->nodes[slave_node].xyz[component] -
                         projection.point[component]) *
                        projection.normal[component];
                }
                cache->slave_gap_shift[i] =
                    pair->clearance - initial_gap;
            }
        } else if (pair->adjust_mode != 0) {
            cache->slave_gap_shift = (double *)calloc(
                (size_t)cache->slave_count,
                sizeof(*cache->slave_gap_shift));
            if (cache->slave_gap_shift == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配接触间隙调整数组失败");
                goto failed;
            }
            for (i = 0; i < cache->slave_count; ++i) {
                ccx_int slave_node = cache->slave_nodes[i];
                CcxContactProjection projection;
                double initial_gap;
                int component;
                int selected = 0;

                if (contact_project_surface(
                        cache->master_surface, model, NULL,
                        model->nodes[slave_node].xyz, &projection,
                        error) != CCX_OK) {
                    goto failed;
                }
                initial_gap = 0.0;
                for (component = 0; component < 3; ++component) {
                    initial_gap +=
                        (model->nodes[slave_node].xyz[component] -
                         projection.point[component]) *
                        projection.normal[component];
                }
                if (pair->adjust_mode == 1) {
                    selected = (initial_gap <= pair->adjust_value) ? 1 : 0;
                } else {
                    selected = contact_node_in_set(
                        model, pair->adjust_nset, slave_node);
                }
                cache->slave_gap_shift[i] =
                    selected ? -initial_gap : 0.0;
            }
        }
    }
    total_tie_count = (int)model->tie_count + tied_pair_count;
    if (total_tie_count > 0) {
        workspace->ties = (CcxTieCache *)calloc(
            (size_t)total_tie_count, sizeof(*workspace->ties));
        if (workspace->ties == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配绑定缓存失败");
            goto failed;
        }
        workspace->tie_count = total_tie_count;
    }
    if (workspace->tie_count > 0 &&
        (!isfinite(tie_stiffness) || !(tie_stiffness > 0.0))) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "绑定罚刚度必须为正数");
        goto failed;
    }
    tie_index = 0;
    for (; tie_index < (int)model->tie_count; ++tie_index) {
        CcxTieCache *cache = &workspace->ties[tie_index];
        const CcxTie *tie = &model->ties[tie_index];
        int status;

        cache->tie = tie;
        status = contact_build_tie_cache(
            cache, model, &model->surfaces[tie->slave_surface],
            &model->surfaces[tie->master_surface], tie->position_tolerance,
            tie->adjust, error);
        if (status != CCX_OK) {
            goto failed;
        }
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        const CcxContactPairCache *pair = &workspace->pairs[pair_index];
        CcxTieCache *cache;
        int status;
        if (!pair->tied) {
            continue;
        }
        cache = &workspace->ties[tie_index++];
        cache->tie = NULL;
        workspace->pairs[pair_index].tie_index = (ccx_int)(tie_index - 1);
        status = contact_build_tie_cache(
            cache, model, pair->slave_surface, pair->master_surface, 0.0, 1,
            error);
        if (status != CCX_OK) {
            goto failed;
        }
    }
    return CCX_OK;

failed:
    ccx_contact_workspace_free(workspace);
    return error->code;
}

/*
 * 计算表格压力-过盈接触在给定过盈量下的单位面积弹簧能量积分。
 * points、count：按过盈量严格递增的表格点和点数；
 * overclosure：当前过盈量（d = -gap，可为正或负）；
 * pressure：表格规律在当前过盈量下的压力。
 * 返回值：按旧程序 calcspringforc 表格积分约定得到的单位面积能量：
 * 从表格首点之前取首点常值压力乘过盈量，首点处计入 p0*d0 初项，
 * 表内按分段线性梯形积分，末点之后按末点常值压力线性累加；
 * 因此表格从零过盈、零压力开始时能量从零连续增长，否则包含首点初项。
 */
static double contact_tabular_energy(
    const CcxContactTabularPoint *points, ccx_int count,
    double overclosure, double pressure)
{
    double energy;
    ccx_int last;
    ccx_int low;
    ccx_int high;
    ccx_int i;

    if (count <= 0) {
        return 0.0;
    }
    last = count - 1;
    if (overclosure < points[0].overclosure) {
        return points[0].pressure * overclosure;
    }
    energy = points[0].pressure * points[0].overclosure;
    low = 0;
    high = last;
    while (high - low > 1) {
        ccx_int middle = low + (high - low) / 2;
        if (overclosure >= points[middle].overclosure) {
            low = middle;
        } else {
            high = middle;
        }
    }
    if (overclosure >= points[last].overclosure) {
        low = last;
    }
    for (i = 1; i <= low; ++i) {
        energy += (points[i].overclosure - points[i - 1].overclosure) *
                  (points[i].pressure + points[i - 1].pressure) * 0.5;
    }
    if (low == last) {
        energy += (overclosure - points[last].overclosure) *
                  points[last].pressure;
    } else {
        energy += (overclosure - points[low].overclosure) *
                  (pressure + points[low].pressure) * 0.5;
    }
    return energy;
}

/*
 * 计算激活接触弹簧在当前过盈量下的单位面积法向接触能量。
 * pressure_law：0 线性，1 指数，2 线性扩展 arctan，3 表格；
 * normal_stiffness：线性法向罚刚度；exponential_beta、exponential_p0：
 * 指数规律参数；linear_epsilon：线性扩展平滑长度；
 * tabular_points、tabular_count：表格点与点数；
 * gap：当前法向间隙（负值为过盈）；pressure：当前压力规律给出的压力。
 * 返回值：单位面积能量 ∫ p(u) du（按各压力规律的过盈量积分约定），
 * 线性规律为 0.5*K*max(-gap,0)^2，指数规律为 (p-p0)/beta，
 * 线性扩展为 arctan 压力函数的解析原函数，表格按旧程序分段梯形规则。
 */
static double contact_normal_energy_density(
    int pressure_law, double normal_stiffness, double exponential_beta,
    double exponential_p0, double linear_epsilon,
    const CcxContactTabularPoint *tabular_points, ccx_int tabular_count,
    double gap, double pressure)
{
    double overclosure = -gap;

    if (pressure_law == 1) {
        if (!(exponential_beta > 0.0)) {
            return 0.0;
        }
        return (pressure - exponential_p0) / exponential_beta;
    }
    if (pressure_law == 2) {
        const double pi = 3.14159265358979323846;
        double ratio = overclosure / linear_epsilon;
        double angle = atan(ratio);
        return normal_stiffness *
               (0.25 * overclosure * overclosure +
                (0.5 * (overclosure * overclosure +
                        linear_epsilon * linear_epsilon) * angle -
                 0.5 * linear_epsilon * overclosure) /
                    pi);
    }
    if (pressure_law == 3) {
        return contact_tabular_energy(tabular_points, tabular_count,
                                      overclosure, pressure);
    }
    return 0.5 * pressure * overclosure;
}

/*
 * 计算指定压力-过盈规律下接触激活判断使用的间隙容差。
 * pressure_law：0 线性既有，1 指数，2 线性扩展，3 表格；
 * exponential_c0：指数关系作用距离；linear_c0：线性扩展弹簧阈值系数；
 * area：从节点面积或面面积分片面积；point_norm：从面点坐标范数。
 * 返回值：间隙大于该容差时判定为分离。
 */
double contact_normal_activation_tolerance(int pressure_law,
                                           double exponential_c0,
                                           double linear_c0, double area,
                                           double point_norm)
{
    if (pressure_law == 1) {
        return exponential_c0;
    }
    if (pressure_law == 2) {
        return linear_c0 * sqrt(area);
    }
    if (pressure_law == 3) {
        return 1.0e-3 * sqrt(area);
    }
    return 1.0e-10 * (1.0 + point_norm);
}

/*
 * 计算指定压力-过盈规律在给定间隙下的压力、切线刚度和单位面积能量。
 * pressure_law：0 线性既有，1 指数，2 线性扩展，3 表格；
 * normal_stiffness：线性法向罚刚度；exponential_beta、exponential_p0：
 * 指数关系参数；linear_epsilon：线性扩展平滑长度；
 * tabular_points、tabular_count：表格点与点数；gap：当前法向间隙；
 * pressure：输出接触压力；tangent_stiffness：输出压力对过盈量的导数；
 * energy_density：输出单位面积弹簧能量。函数只写输出参数。
 */
void contact_normal_law_values(int pressure_law, double normal_stiffness,
                               double exponential_beta,
                               double exponential_p0, double linear_epsilon,
                               const CcxContactTabularPoint *tabular_points,
                               ccx_int tabular_count, double gap,
                               double *pressure,
                               double *tangent_stiffness,
                               double *energy_density)
{
    double active_gap = gap < 0.0 ? gap : 0.0;
    double value;
    double derivative;

    if (pressure_law == 1) {
        value = exponential_p0 * exp(-exponential_beta * gap);
        derivative = exponential_beta * value;
    } else if (pressure_law == 2) {
        const double pi = 3.14159265358979323846;
        double overclosure = -gap;
        double ratio = overclosure / linear_epsilon;
        double factor = 0.5 + atan(ratio) / pi;
        value = normal_stiffness * overclosure * factor;
        if (fabs(ratio) > 1.0e150) {
            derivative = normal_stiffness * factor;
        } else {
            derivative =
                normal_stiffness *
                (factor + ratio / (pi * (1.0 + ratio * ratio)));
        }
    } else if (pressure_law == 3) {
        double overclosure = -gap;
        double slope;
        double first_overclosure = tabular_points[0].overclosure;
        double last_overclosure =
            tabular_points[tabular_count - 1].overclosure;
        if (overclosure < first_overclosure) {
            value = tabular_points[0].pressure;
            slope = 0.0;
        } else if (overclosure > last_overclosure) {
            value = tabular_points[tabular_count - 1].pressure;
            slope = 0.0;
        } else {
            ccx_int low = 0;
            ccx_int high = tabular_count - 1;
            while (high - low > 1) {
                ccx_int middle = low + (high - low) / 2;
                if (overclosure < tabular_points[middle].overclosure) {
                    high = middle;
                } else {
                    low = middle;
                }
            }
            slope = (tabular_points[high].pressure -
                     tabular_points[low].pressure) /
                    (tabular_points[high].overclosure -
                     tabular_points[low].overclosure);
            value = tabular_points[low].pressure +
                    slope * (overclosure - tabular_points[low].overclosure);
        }
        derivative = slope;
    } else {
        value = -normal_stiffness * active_gap;
        derivative = normal_stiffness;
    }
    *pressure = value;
    *tangent_stiffness = derivative;
    *energy_density = contact_normal_energy_density(
        pressure_law, normal_stiffness, exponential_beta, exponential_p0,
        linear_epsilon, tabular_points, tabular_count, gap, value);
}

/*
 * 计算单个从节点在指定法向压力-过盈规律下的接触与库仑摩擦贡献。
 * model：模型；master_surface：主面；slave_node：从节点索引；
 * u_global：整体位移向量；committed：已提交接触状态；finite_sliding：
 * 是否按当前构型搜索主面；slave_area：从节点代表面积；normal_stiffness：
 * 线性法向罚刚度；pressure_law：0 线性既有，1 指数，2 线性扩展，3 表格；
 * exponential_beta：指数衰减系数 ln(100)/c0；exponential_p0：零间隙压力；
 * exponential_c0：指数关系作用距离；linear_epsilon：线性扩展平滑长度；
 * linear_c0：线性扩展接触弹簧阈值系数；tabular_points、tabular_count：
 * 表格过盈-压力点和点数；gap_shift：附加到原始法向间隙上的初始间隙调整量；
 * friction_enabled：
 * 是否启用摩擦；friction_coefficient：摩擦系数；friction_stiffness：切向罚刚度；
 * symmetric_tangent：是否把局部切线对称化；use_committed_stick_state：
 * 是否按已提交状态的粘着/滑动标志决定切线分支；trial：输出试验状态；
 * local_node_count：输出局部节点数；local_nodes：输出从节点加主面节点索引；
 * force：输出各局部节点的三个残差内力分量；tangent：输出局部切线矩阵；
 * error：错误对象。三维接触的 slave_area 为零时按主面投影点局部
 * Jacobian 回退（3 节点主面 dm/2，其余 dm*4），回退面积用于压力、
 * 接触力、切线与接触能输出。返回值：成功返回 CCX_OK，主面投影失败
 * 返回相应错误码。
 */
static int contact_evaluate_node_law(
    const CcxModel *model,
    const CcxSurface *master_surface,
    ccx_int slave_node,
    const double *u_global,
    const CcxContactNodeState *committed,
    int finite_sliding,
    double slave_area,
    double normal_stiffness,
    int pressure_law,
    double exponential_beta,
    double exponential_p0,
    double exponential_c0,
    double linear_epsilon,
    double linear_c0,
    const CcxContactTabularPoint *tabular_points,
    ccx_int tabular_count,
    double gap_shift,
    int friction_enabled,
    double friction_coefficient,
    double friction_stiffness,
    int symmetric_tangent,
    int use_committed_stick_state,
    int dimension2,
    int force_active,
    int explicit_penalty,
    CcxContactNodeState *trial,
    ccx_int *local_node_count,
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3],
    double tangent[CCX_CONTACT_LOCAL_DOFS]
                   [CCX_CONTACT_LOCAL_DOFS],
    CcxError *error)
{
    CcxContactProjection projection;
    double slave_position[3];
    double master_position[3];
    double master_displacement[3] = {0.0, 0.0, 0.0};
    double slave_displacement[3];
    double relative_displacement[3];
    double gap;
    double raw_area = slave_area;
    double effective_area = slave_area;
    int i;
    int a;
    int b;

    *local_node_count = 0;
    memset(force, 0, CCX_CONTACT_MAX_LOCAL_NODES * sizeof(*force));
    memset(tangent, 0,
           CCX_CONTACT_LOCAL_DOFS * CCX_CONTACT_LOCAL_DOFS *
               sizeof(**tangent));
    if (!isfinite(slave_area) ||
        (dimension2 && !(slave_area > 0.0))) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触从节点面积必须为正的有限数");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        slave_displacement[a] = u_global[slave_node * 6 + a];
        slave_position[a] = model->nodes[slave_node].xyz[a] +
                            slave_displacement[a];
    }
    if (finite_sliding) {
        if (contact_project_surface(master_surface, model, u_global,
                                    slave_position, &projection, error) !=
            CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    } else {
        const double *projection_point = slave_position;
        if (!dimension2) {
            /*
             * 三维小应变接触按参考构型的小滑动投影：从节点参考位置
             * 投影到参考主面并冻结投影形函数，避免主面权值随切向位移
             * 变化而切线缺少投影导数，保持与应力/面积一致的 Newton 切线。
             */
            projection_point = model->nodes[slave_node].xyz;
        }
        if (contact_project_surface(master_surface, model, NULL,
                                    projection_point, &projection, error) !=
            CCX_OK) {
            return error->code;
        }
        for (a = 0; a < 3; ++a) {
            master_position[a] = projection.point[a];
        }
    }
    if (!dimension2 && !(effective_area > 0.0)) {
        int status = contact_master_fallback_area(model, &projection,
                                                  u_global,
                                                  &effective_area, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (!(effective_area > 0.0) || !isfinite(effective_area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触从节点面积必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < projection.master_node_count; ++i) {
        ccx_int node = projection.master_nodes[i];
        for (a = 0; a < 3; ++a) {
            double displacement = u_global[node * 6 + a];
            master_displacement[a] +=
                projection.weights[i] * displacement;
            if (!finite_sliding) {
                master_position[a] +=
                    projection.weights[i] * displacement;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        relative_displacement[a] =
            slave_displacement[a] - master_displacement[a];
    }
    if (dimension2) {
        relative_displacement[2] = 0.0;
    }
    gap = (slave_position[0] - master_position[0]) *
              projection.normal[0] +
          (slave_position[1] - master_position[1]) *
              projection.normal[1] +
          (slave_position[2] - master_position[2]) *
              projection.normal[2];
    gap += gap_shift;
    *trial = *committed;
    trial->face_index = projection.face_index;
    trial->slave_area = effective_area;
    trial->xi = projection.xi;
    trial->eta = projection.eta;
    trial->gap = gap;
    for (a = 0; a < 3; ++a) {
        trial->normal[a] = projection.normal[a];
        trial->tangent1[a] = projection.tangent1[a];
        trial->tangent2[a] = projection.tangent2[a];
    }
    trial->local_relative[0] = 0.0;
    trial->local_relative[1] = 0.0;
    for (a = 0; a < 3; ++a) {
        trial->local_relative[0] +=
            relative_displacement[a] * trial->tangent1[a];
        trial->local_relative[1] +=
            relative_displacement[a] * trial->tangent2[a];
    }
    {
        double activation_tolerance;
        if (!dimension2 && !(raw_area > 0.0) &&
            (pressure_law == 2 || pressure_law == 3)) {
            activation_tolerance = 1.0e-10;
        } else {
            activation_tolerance = contact_normal_activation_tolerance(
                pressure_law, exponential_c0, linear_c0,
                dimension2 ? effective_area : raw_area,
                contact_norm3(slave_position));
        }
        if (!force_active && gap > activation_tolerance) {
        trial->active = 0;
        trial->stick = 0;
        trial->pressure = 0.0;
        trial->contact_energy = 0.0;
        trial->traction[0] = 0.0;
        trial->traction[1] = 0.0;
        trial->traction[2] = 0.0;
        trial->local_traction[0] = 0.0;
        trial->local_traction[1] = 0.0;
        for (a = 0; a < 3; ++a) {
            trial->relative_displacement[a] = relative_displacement[a];
        }
        return CCX_OK;
        }
    }
    {
        double pressure;
        double tangent_stiffness;
        double energy_density;
        double residual_traction[3] = {0.0, 0.0, 0.0};
        double tangent_relative[3][3] = {{0.0}};
        double projection_tangent[3][3] = {{0.0}};
        int stick = 1;
        int slip_branch = 0;

        contact_normal_law_values(
            pressure_law, normal_stiffness, exponential_beta,
            exponential_p0, linear_epsilon, tabular_points, tabular_count,
            gap, &pressure, &tangent_stiffness, &energy_density);
        if (explicit_penalty && gap >= 0.0) {
            pressure = 0.0;
            tangent_stiffness = 0.0;
            energy_density = 0.0;
        }

        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                if (dimension2 && (a == 2 || b == 2)) {
                    projection_tangent[a][b] = 0.0;
                } else {
                    projection_tangent[a][b] =
                        (a == b ? 1.0 : 0.0) -
                        projection.normal[a] * projection.normal[b];
                }
            }
        }
        if (friction_enabled && explicit_penalty && pressure <= 0.0) {
            for (a = 0; a < 3; ++a) {
                residual_traction[a] = 0.0;
                for (b = 0; b < 3; ++b) {
                    tangent_relative[a][b] =
                        tangent_stiffness * projection.normal[a] *
                            projection.normal[b];
                }
            }
            stick = 0;
        } else if (friction_enabled) {
            double delta_relative[3];
            double delta_tangent[3];
            double trial_residual[3] = {0.0, 0.0, 0.0};
            double dot_normal = 0.0;
            double trial_norm;
            double capacity = friction_coefficient * fabs(pressure);
            double pressure_sign = (pressure >= 0.0) ? 1.0 : -1.0;

            for (a = 0; a < 3; ++a) {
                delta_relative[a] =
                    relative_displacement[a] -
                    committed->relative_displacement[a];
                dot_normal += delta_relative[a] * projection.normal[a];
            }
            if (dimension2) {
                delta_relative[2] = 0.0;
            }
            for (a = 0; a < 3; ++a) {
                delta_tangent[a] =
                    delta_relative[a] - dot_normal * projection.normal[a];
                trial_residual[a] =
                    -committed->traction[a] +
                    friction_stiffness * delta_tangent[a];
            }
            trial_norm = contact_norm3(trial_residual);
            if (use_committed_stick_state && committed->active) {
                slip_branch = committed->stick ? 0 : 1;
            } else {
                slip_branch =
                    (trial_norm > capacity && trial_norm > 1.0e-30) ? 1 : 0;
            }
            if (slip_branch) {
                double direction[3];
                double slip_increment =
                    (trial_norm - capacity) / friction_stiffness;
                double direction_norm =
                    (trial_norm > 1.0e-30) ? trial_norm : 0.0;
                stick = 0;
                for (a = 0; a < 3; ++a) {
                    direction[a] = (direction_norm > 0.0)
                                       ? trial_residual[a] / direction_norm
                                       : 0.0;
                    residual_traction[a] = capacity * direction[a];
                }
                trial->slip += slip_increment;
                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        double tangent_part =
                            direction_norm > 0.0
                                ? capacity * friction_stiffness /
                                      direction_norm *
                                      (projection_tangent[a][b] -
                                       direction[a] * direction[b])
                                : 0.0;
                        double coupling =
                            -pressure_sign * friction_coefficient *
                            tangent_stiffness * direction[a] *
                            projection.normal[b];
                        tangent_relative[a][b] =
                            tangent_stiffness * projection.normal[a] *
                                projection.normal[b] +
                            tangent_part + coupling;
                    }
                }
            } else {
                for (a = 0; a < 3; ++a) {
                    residual_traction[a] = trial_residual[a];
                }
                for (a = 0; a < 3; ++a) {
                    for (b = 0; b < 3; ++b) {
                        tangent_relative[a][b] =
                            tangent_stiffness * projection.normal[a] *
                                projection.normal[b] +
                            friction_stiffness *
                                projection_tangent[a][b];
                    }
                }
            }
        } else {
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    tangent_relative[a][b] =
                        tangent_stiffness * projection.normal[a] *
                            projection.normal[b];
                }
            }
        }
        if (symmetric_tangent) {
            for (a = 0; a < 3; ++a) {
                for (b = a + 1; b < 3; ++b) {
                    double average =
                        0.5 * (tangent_relative[a][b] +
                               tangent_relative[b][a]);
                    tangent_relative[a][b] = average;
                    tangent_relative[b][a] = average;
                }
            }
        }
        trial->active = 1;
        trial->stick = stick;
        trial->pressure = pressure;
        trial->contact_energy = effective_area * energy_density;
        for (a = 0; a < 3; ++a) {
            trial->traction[a] = -residual_traction[a];
            trial->relative_displacement[a] = relative_displacement[a];
        }
        if (dimension2) {
            trial->traction[2] = 0.0;
            trial->relative_displacement[2] = 0.0;
        }
        trial->local_traction[0] = 0.0;
        trial->local_traction[1] = 0.0;
        for (a = 0; a < 3; ++a) {
            trial->local_traction[0] +=
                trial->traction[a] * trial->tangent1[a];
            trial->local_traction[1] +=
                trial->traction[a] * trial->tangent2[a];
        }
        if (dimension2) {
            trial->local_traction[1] = 0.0;
        }
        *local_node_count = projection.master_node_count + 1;
        local_nodes[0] = slave_node;
        for (i = 0; i < projection.master_node_count; ++i) {
            local_nodes[i + 1] = projection.master_nodes[i];
        }
        {
            double residual[3];
            double signs[CCX_CONTACT_MAX_LOCAL_NODES];
            for (a = 0; a < 3; ++a) {
                residual[a] =
                    -pressure * projection.normal[a] +
                    residual_traction[a];
            }
            signs[0] = 1.0;
            for (i = 0; i < projection.master_node_count; ++i) {
                signs[i + 1] = -projection.weights[i];
            }
            for (i = 0; i < *local_node_count; ++i) {
                for (a = 0; a < 3; ++a) {
                    force[i][a] =
                        (dimension2 && a == 2)
                            ? 0.0
                            : effective_area * signs[i] * residual[a];
                }
            }
            for (i = 0; i < *local_node_count; ++i) {
                for (b = 0; b < *local_node_count; ++b) {
                    double block_scale = signs[i] * signs[b];
                    for (a = 0; a < 3; ++a) {
                        int c;
                        for (c = 0; c < 3; ++c) {
                            tangent[i * 3 + a][b * 3 + c] =
                                (dimension2 && (a == 2 || c == 2))
                                    ? 0.0
                                    : effective_area * block_scale *
                                          tangent_relative[a][c];
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算单个从节点的线性法向罚接触与库仑摩擦贡献。
 * 参数含义与 contact_evaluate_node_law 相同，压力-过盈关系固定为线性。
 * 返回值：成功返回 CCX_OK，主面投影失败返回相应错误码。
 */
int ccx_contact_evaluate_node(const CcxModel *model,
                              const CcxSurface *master_surface,
                              ccx_int slave_node,
                              const double *u_global,
                              const CcxContactNodeState *committed,
                              int finite_sliding,
                              double slave_area,
                              double normal_stiffness,
                              int friction_enabled,
                              double friction_coefficient,
                              double friction_stiffness,
                              int symmetric_tangent,
                              CcxContactNodeState *trial,
                              ccx_int *local_node_count,
                              ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
                              double force[CCX_CONTACT_MAX_LOCAL_NODES][3],
                              double tangent[CCX_CONTACT_LOCAL_DOFS]
                                             [CCX_CONTACT_LOCAL_DOFS],
                              CcxError *error)
{
    return contact_evaluate_node_law(
        model, master_surface, slave_node, u_global, committed,
        finite_sliding, slave_area, normal_stiffness, 0, 0.0, 0.0, 0.0,
        0.0, 0.0, NULL, 0, 0.0, friction_enabled, friction_coefficient,
        friction_stiffness, symmetric_tangent, 0, 0, 0, 0, trial,
        local_node_count,
        local_nodes, force, tangent, error);
}

/*
 * 在给定局部节点力数组中查找指定节点的三个力分量。
 * node_count：局部节点数量；nodes：局部节点索引数组；
 * forces：局部节点力数组；node：待查节点索引；result：输出三个分量；
 * 未找到时输出零。函数修改 result。
 */
static void contact_local_force_lookup(
    ccx_int node_count, const ccx_int *nodes,
    double forces[CCX_CONTACT_MAX_LOCAL_NODES][3], ccx_int node,
    double result[3])
{
    ccx_int i;
    int a;

    result[0] = 0.0;
    result[1] = 0.0;
    result[2] = 0.0;
    for (i = 0; i < node_count; ++i) {
        if (nodes[i] == node) {
            for (a = 0; a < 3; ++a) {
                result[a] = forces[i][a];
            }
            return;
        }
    }
}

/*
 * 在位移暂存数组中对单个节点分量施加偏移并重新评估接触节点力。
 * workspace：接触工作区；cache：当前接触对缓存；slave_index：从节点序号；
 * node：被扰动节点索引；component：被扰动平移分量；base_value：原始位移；
 * delta：位移偏移量；perturbed_count：输出局部节点数；perturbed_nodes、
 * perturbed_force：输出扰动后的局部节点及节点力；error：错误对象。
 * 函数暂时修改 workspace->u_scratch 并在返回前恢复；扰动调用会覆写该接触
 * 对的试验状态，由调用方统一恢复基准试验状态。
 * 返回值：成功返回 CCX_OK，接触评估失败返回相应错误码。
 */
static int contact_dimension2_shifted_force(
    CcxContactWorkspace *workspace, CcxContactPairCache *cache,
    ccx_int slave_index, ccx_int node, int component, double base_value,
    double delta, ccx_int *perturbed_count,
    ccx_int perturbed_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
    double perturbed_force[CCX_CONTACT_MAX_LOCAL_NODES][3],
    CcxError *error)
{
    CcxContactNodeState perturbed_trial;
    double perturbed_tangent[CCX_CONTACT_LOCAL_DOFS]
                            [CCX_CONTACT_LOCAL_DOFS];
    int status;

    workspace->u_scratch[node * 6 + component] = base_value + delta;
    *perturbed_count = 0;
    status = contact_evaluate_node_law(
        workspace->model, cache->master_surface,
        cache->slave_nodes[slave_index], workspace->u_scratch,
        &cache->committed[slave_index], workspace->finite_sliding,
        cache->slave_areas[slave_index], cache->normal_stiffness,
        cache->pressure_law, cache->exponential_beta,
        cache->exponential_p0, cache->exponential_c0,
        cache->linear_epsilon, cache->linear_c0, cache->tabular_points,
        cache->tabular_count,
        cache->slave_gap_shift != NULL
            ? cache->slave_gap_shift[slave_index]
            : 0.0,
        cache->friction_enabled, cache->friction_coefficient,
        cache->friction_stiffness, 0, 0, cache->dimension2, 0,
        workspace->explicit_penalty,
        &perturbed_trial, perturbed_count, perturbed_nodes,
        perturbed_force, perturbed_tangent, error);
    workspace->u_scratch[node * 6 + component] = base_value;
    return status;
}

/*
 * 用中心差分计算二维 NLGEOM 接触节点在当前构型下的局部一致切线。
 * workspace：接触工作区；cache：当前接触对缓存；slave_index：从节点序号；
 * u_global：当前整体位移向量；local_node_count：基准局部节点数；
 * local_nodes：基准局部节点索引，从节点在前、主面节点在后；
 * tangent：输出局部切线矩阵；error：错误对象。
 * 数值微分保持从节点代表面积不变，计入主面投影、权重、法向随当前构型的
 * 变化以及接触律与摩擦的响应；基准试验状态在返回前恢复。基准状态未激活
 * 或间隙接近零时保留调用方已计算的接触材料切线。
 * 返回值：成功返回 CCX_OK，扰动评估失败或内存不足返回相应错误码。
 */
static int contact_dimension2_nlgeom_tangent(
    CcxContactWorkspace *workspace, CcxContactPairCache *cache,
    ccx_int slave_index, const double *u_global,
    ccx_int local_node_count,
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
    double tangent[CCX_CONTACT_LOCAL_DOFS][CCX_CONTACT_LOCAL_DOFS],
    CcxError *error)
{
    size_t scratch_count =
        (size_t)workspace->model->node_count * 6;
    CcxContactNodeState saved_trial;
    ccx_int row_node;
    int status;

    if (workspace->u_scratch == NULL) {
        workspace->u_scratch = (double *)malloc(
            (scratch_count > 0 ? scratch_count : 1) * sizeof(double));
        if (workspace->u_scratch == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配接触数值切线位移暂存数组失败");
            return error->code;
        }
    }
    memcpy(workspace->u_scratch, u_global,
           (scratch_count > 0 ? scratch_count : 1) * sizeof(double));
    saved_trial = cache->trial[slave_index];
    if (!saved_trial.active || saved_trial.gap >= -1.0e-11) {
        return CCX_OK;
    }
    memset(tangent, 0,
           CCX_CONTACT_LOCAL_DOFS * CCX_CONTACT_LOCAL_DOFS *
               sizeof(**tangent));
    for (row_node = 0; row_node < local_node_count; ++row_node) {
        ccx_int node = local_nodes[row_node];
        int component;

        for (component = 0; component < 2; ++component) {
            double base_value = workspace->u_scratch[node * 6 + component];
            double step = 1.0e-8 * (1.0 + fabs(base_value));
            double gap_scale = 0.25 * (-saved_trial.gap);
            ccx_int plus_count = 0;
            ccx_int minus_count = 0;
            ccx_int plus_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
            ccx_int minus_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
            double plus_force[CCX_CONTACT_MAX_LOCAL_NODES][3];
            double minus_force[CCX_CONTACT_MAX_LOCAL_NODES][3];
            ccx_int check_node;

            if (step > gap_scale) {
                step = gap_scale;
            }
            status = contact_dimension2_shifted_force(
                workspace, cache, slave_index, node, component,
                base_value, step, &plus_count, plus_nodes, plus_force,
                error);
            if (status != CCX_OK) {
                cache->trial[slave_index] = saved_trial;
                return status;
            }
            status = contact_dimension2_shifted_force(
                workspace, cache, slave_index, node, component,
                base_value, -step, &minus_count, minus_nodes, minus_force,
                error);
            if (status != CCX_OK) {
                cache->trial[slave_index] = saved_trial;
                return status;
            }
            for (check_node = 0; check_node < local_node_count;
                 ++check_node) {
                double plus[3];
                double minus[3];
                int force_component;

                contact_local_force_lookup(
                    plus_count, plus_nodes, plus_force,
                    local_nodes[check_node], plus);
                contact_local_force_lookup(
                    minus_count, minus_nodes, minus_force,
                    local_nodes[check_node], minus);
                for (force_component = 0; force_component < 2;
                     ++force_component) {
                    tangent[check_node * 3 + force_component]
                           [row_node * 3 + component] =
                        (plus[force_component] -
                         minus[force_component]) /
                        (2.0 * step);
                }
            }
        }
    }
    cache->trial[slave_index] = saved_trial;
    return CCX_OK;
}

/*
 * 计算并累加单个绑定锚点的罚函数贡献。
 * workspace：接触工作区；anchor：绑定锚点；u_global：整体位移向量；
 * dimension2：非零表示只装配面内 x/y 两个平动自由度；tangent_needed：
 * 是否需要切线；force_sink、entry_sink：装配回调；
 * sink_context：回调上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK。
 */
static int contact_assemble_tie_anchor(const CcxContactWorkspace *workspace,
                                       const CcxTieAnchor *anchor,
                                       const double *u_global,
                                       int dimension2,
                                       int tangent_needed,
                                       CcxContactForceSink force_sink,
                                       CcxContactEntrySink entry_sink,
                                       void *sink_context, CcxError *error)
{
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
    double signs[CCX_CONTACT_MAX_LOCAL_NODES];
    double difference[3];
    int components = dimension2 ? 2 : 3;
    ccx_int node_count;
    ccx_int i;
    int a;
    int b;
    int c;

    (void)error;
    node_count = anchor->master_node_count + 1;
    local_nodes[0] = anchor->slave_node;
    signs[0] = 1.0;
    for (a = 0; a < components; ++a) {
        difference[a] = u_global[anchor->slave_node * 6 + a] -
                        anchor->offset[a];
    }
    for (i = 0; i < (ccx_int)anchor->master_node_count; ++i) {
        local_nodes[i + 1] = anchor->master_nodes[i];
        signs[i + 1] = -anchor->weights[i];
        for (a = 0; a < components; ++a) {
            difference[a] -= anchor->weights[i] *
                              u_global[anchor->master_nodes[i] * 6 + a];
        }
    }
    memset(force, 0, sizeof(force));
    for (i = 0; i < node_count; ++i) {
        for (a = 0; a < components; ++a) {
            force[i][a] = signs[i] * workspace->tie_stiffness * difference[a];
            force_sink(sink_context, local_nodes[i] * 6 + a, force[i][a]);
        }
    }
    if (tangent_needed && entry_sink != NULL) {
        for (i = 0; i < node_count; ++i) {
            for (b = 0; b < node_count; ++b) {
                double scale = workspace->tie_stiffness * signs[i] * signs[b];
                for (a = 0; a < components; ++a) {
                    for (c = 0; c < components; ++c) {
                        double value = (a == c) ? scale : 0.0;
                        if (value != 0.0) {
                            entry_sink(sink_context, local_nodes[i] * 6 + a,
                                       local_nodes[b] * 6 + c, value);
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 设置接触对及其关联绑定缓存的禁用标志。
 * workspace：接触工作区；pair_index：接触对缓存索引；disabled：非零表示
 * 该接触对在当前分析步被 *MODEL CHANGE,REMOVE 禁用；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引或绑定缓存索引无效返回 CCX_ERR_MODEL。
 * 禁用后接触对及其 TIED 绑定缓存仍保留以维持预载状态记录偏移，
 * 但 ccx_contact_assemble 跳过其全部力与切线贡献。
 */
int ccx_contact_workspace_set_pair_disabled(CcxContactWorkspace *workspace,
                                            ccx_int pair_index, int disabled,
                                            CcxError *error)
{
    CcxContactPairCache *cache;

    if (workspace == NULL || pair_index < 0 ||
        pair_index >= (ccx_int)workspace->pair_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触对缓存索引无效");
        return error->code;
    }
    cache = &workspace->pairs[pair_index];
    cache->disabled = disabled ? 1 : 0;
    if (cache->tie_index >= 0) {
        if (cache->tie_index >= (ccx_int)workspace->tie_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触对绑定缓存索引无效");
            return error->code;
        }
        workspace->ties[cache->tie_index].disabled = disabled ? 1 : 0;
    }
    return CCX_OK;
}

/*
 * 计算节点-面接触对单个从节点在给定位移下的法向间隙（含初始间隙调整）。
 * workspace：接触工作区；cache：接触对缓存；slave_index：从节点序号；
 * u_global：整体位移；gap：输出法向间隙；error：错误对象。
 * 返回值：成功返回 CCX_OK，投影失败返回相应错误码。
 */
static int contact_node_start_gap(const CcxContactWorkspace *workspace,
                                  const CcxContactPairCache *cache,
                                  ccx_int slave_index,
                                  const double *u_global, double *gap,
                                  CcxError *error)
{
    const CcxModel *model = workspace->model;
    ccx_int slave_node = cache->slave_nodes[slave_index];
    CcxContactProjection projection;
    double slave_position[3];
    double master_position[3];
    double master_displacement[3] = {0.0, 0.0, 0.0};
    int i;
    int a;

    for (a = 0; a < 3; ++a) {
        slave_position[a] = model->nodes[slave_node].xyz[a] +
                            u_global[(size_t)slave_node * 6 + (size_t)a];
    }
    if (workspace->finite_sliding) {
        if (contact_project_surface(cache->master_surface, model, u_global,
                                    slave_position, &projection,
                                    error) != CCX_OK) {
            return error->code;
        }
    } else {
        const double *projection_point = slave_position;

        if (!cache->dimension2) {
            projection_point = model->nodes[slave_node].xyz;
        }
        if (contact_project_surface(cache->master_surface, model, NULL,
                                    projection_point, &projection,
                                    error) != CCX_OK) {
            return error->code;
        }
    }
    for (a = 0; a < 3; ++a) {
        master_position[a] = projection.point[a];
    }
    for (i = 0; i < projection.master_node_count; ++i) {
        ccx_int node = projection.master_nodes[i];

        for (a = 0; a < 3; ++a) {
            double displacement = u_global[(size_t)node * 6 + (size_t)a];

            master_displacement[a] +=
                projection.weights[i] * displacement;
            if (!workspace->finite_sliding) {
                master_position[a] +=
                    projection.weights[i] * displacement;
            }
        }
    }
    *gap = 0.0;
    for (a = 0; a < 3; ++a) {
        *gap += (slave_position[a] - master_position[a]) *
                projection.normal[a];
    }
    if (cache->slave_gap_shift != NULL) {
        *gap += cache->slave_gap_shift[slave_index];
    }
    return CCX_OK;
}

/*
 * 为当前步由 *MODEL CHANGE ADD 重新启用的接触对记录步起始法向间隙，
 * 使接触间隙在分析步内按步时间线性释放（旧程序 tietol(4) 激活语义）。
 * workspace：接触工作区；pair_index：接触对缓存索引；u_global：步起始
 * 整体位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引无效或投影失败返回相应错误码。
 */
int ccx_contact_workspace_prepare_pair_ramp(CcxContactWorkspace *workspace,
                                            ccx_int pair_index,
                                            const double *u_global,
                                            CcxError *error)
{
    CcxContactPairCache *cache;
    ccx_int i;

    if (workspace == NULL || pair_index < 0 ||
        pair_index >= (ccx_int)workspace->pair_count ||
        u_global == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触对激活间隙参数或索引无效");
        return error->code;
    }
    cache = &workspace->pairs[pair_index];
    cache->activation_ramp = 1;
    if (cache->tied) {
        return CCX_OK;
    }
    if (cache->surface_to_surface) {
        return contact_s2s_prepare_ramp(workspace, cache, u_global, error);
    }
    if (cache->slave_count <= 0) {
        return CCX_OK;
    }
    free(cache->slave_ramp_start_gap);
    cache->slave_ramp_start_gap = (double *)calloc(
        (size_t)cache->slave_count,
        sizeof(*cache->slave_ramp_start_gap));
    if (cache->slave_ramp_start_gap == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触对激活间隙数组失败");
        return error->code;
    }
    for (i = 0; i < cache->slave_count; ++i) {
        int status = contact_node_start_gap(
            workspace, cache, i, u_global,
            &cache->slave_ramp_start_gap[i], error);

        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 在 NLGEOM 下按当前位移构型刷新接触对的从节点代表面积。
 * workspace：接触工作区；u_global：整体位移向量；error：错误对象。
 * 对非绑定节点-面接触对（二维/轴对称及三维）在 finite_sliding
 * （NLGEOM）路径更新从节点面积：二维按当前线边长度与厚度/2*pi*r，
 * 三维按旧程序从节点相邻外部面/单元从面面积；小应变接触保持参考
 * 构型面积，面面接触积分片自行按构型计算。
 * 返回值：成功返回 CCX_OK，几何无效返回相应错误码。
 */
static int contact_refresh_slave_areas(CcxContactWorkspace *workspace,
                                       const double *u_global,
                                       CcxError *error)
{
    int pair_index;

    if (!workspace->finite_sliding || workspace->freeze_slave_areas) {
        return CCX_OK;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        int status;

        if (cache->disabled) {
            continue;
        }
        if (cache->tied || cache->surface_to_surface || cache->mortar ||
            cache->slave_count <= 0) {
            continue;
        }
        if (cache->frozen_active != NULL) {
            continue;
        }
        status = contact_update_slave_areas(workspace->model, cache, u_global,
                                            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 装配全部接触对与绑定在当前位移下的残差内力和切线贡献。
 * workspace：接触工作区；u_global：整体位移向量；tangent_needed：是否需要切线；
 * force_sink：内力累加回调；entry_sink：切线条目累加回调；sink_context：
 * 回调上下文；error：错误对象。NLGEOM 下先按当前构型刷新二维从节点面积，
 * 再更新全部接触从节点的试验状态。
 * 返回值：成功返回 CCX_OK，接触投影失败返回相应错误码。
 */
/*
 * 刷新接触工作区从节点代表面积（显式罚接触增量起始调用）。
 * workspace：接触工作区；u_global：当前整体位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或内存错误返回相应错误码。
 */
int ccx_contact_workspace_refresh_areas(CcxContactWorkspace *workspace,
                                        const double *u_global,
                                        CcxError *error)
{
    if (workspace == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "接触工作区为空");
        return error->code;
    }
    workspace->freeze_slave_areas = 0;
    return contact_refresh_slave_areas(workspace, u_global, error);
}

int ccx_contact_assemble(CcxContactWorkspace *workspace,
                         const double *u_global, int tangent_needed,
                         CcxContactForceSink force_sink,
                         CcxContactEntrySink entry_sink, void *sink_context,
                         CcxError *error)
{
    int pair_index;
    int tie_index;
    int status;

    status = contact_refresh_slave_areas(workspace, u_global, error);
    if (status != CCX_OK) {
        return status;
    }

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        ccx_int slave_index;
        if (cache->disabled) {
            continue;
        }
        if (cache->mortar) {
            status = contact_mortar_assemble_pair(
                workspace, cache, u_global, tangent_needed, force_sink,
                entry_sink, sink_context, error);
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        if (cache->tied) {
            continue;
        }
        if (cache->surface_to_surface) {
            status = contact_s2s_assemble_pair(
                workspace, cache, u_global, tangent_needed, force_sink,
                entry_sink, sink_context, error);
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        for (slave_index = 0; slave_index < cache->slave_count;
             ++slave_index) {
            ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
            double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
            double tangent[CCX_CONTACT_LOCAL_DOFS]
                          [CCX_CONTACT_LOCAL_DOFS];
            ccx_int local_node_count = 0;
            ccx_int i;
            double gap_shift = (cache->slave_gap_shift != NULL)
                                   ? cache->slave_gap_shift[slave_index]
                                   : 0.0;

            if (cache->activation_ramp &&
                cache->slave_ramp_start_gap != NULL) {
                double fraction = workspace->contact_ramp_fraction;

                if (fraction < 0.0) {
                    fraction = 0.0;
                } else if (fraction > 1.0) {
                    fraction = 1.0;
                }
                gap_shift -= cache->slave_ramp_start_gap[slave_index] *
                             (1.0 - fraction);
            }

            {
                int frozen = (cache->frozen_active != NULL)
                                 ? (int)cache->frozen_active[slave_index]
                                 : -1;

                {
                    double stiffness_scale =
                        (cache->slave_stiffness_scale != NULL)
                            ? cache->slave_stiffness_scale[slave_index]
                            : 1.0;
                    double friction_stiffness =
                        cache->friction_stiffness * stiffness_scale;

                    status = contact_evaluate_node_law(
                        workspace->model, cache->master_surface,
                        cache->slave_nodes[slave_index], u_global,
                        &cache->committed[slave_index],
                        workspace->finite_sliding,
                        cache->slave_areas[slave_index],
                        cache->normal_stiffness * stiffness_scale,
                        cache->pressure_law, cache->exponential_beta,
                        cache->exponential_p0, cache->exponential_c0,
                        cache->linear_epsilon, cache->linear_c0,
                        cache->tabular_points, cache->tabular_count,
                        gap_shift,
                        cache->friction_enabled,
                        cache->friction_coefficient, friction_stiffness,
                        workspace->symmetric_tangent,
                        workspace->use_committed_stick_state,
                        cache->dimension2, frozen == 1,
                        workspace->explicit_penalty,
                        &cache->trial[slave_index], &local_node_count,
                        local_nodes, force, tangent, error);
                }
                if (status != CCX_OK) {
                    return status;
                }
                if (frozen == 0) {
                    cache->trial[slave_index].active = 0;
                    cache->trial[slave_index].stick = 0;
                    cache->trial[slave_index].pressure = 0.0;
                    cache->trial[slave_index].contact_energy = 0.0;
                    cache->trial[slave_index].traction[0] = 0.0;
                    cache->trial[slave_index].traction[1] = 0.0;
                    cache->trial[slave_index].traction[2] = 0.0;
                    cache->trial[slave_index].local_traction[0] = 0.0;
                    cache->trial[slave_index].local_traction[1] = 0.0;
                    local_node_count = 0;
                }
            }
            if (tangent_needed && entry_sink != NULL &&
                local_node_count > 0 && workspace->finite_sliding &&
                cache->dimension2) {
                status = contact_dimension2_nlgeom_tangent(
                    workspace, cache, slave_index, u_global,
                    local_node_count, local_nodes, tangent, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            for (i = 0; i < local_node_count; ++i) {
                int c;
                for (c = 0; c < 3; ++c) {
                    if (force[i][c] != 0.0) {
                        force_sink(sink_context, local_nodes[i] * 6 + c,
                                   force[i][c]);
                    }
                }
            }
            if (tangent_needed && entry_sink != NULL &&
                local_node_count > 0) {
                ccx_int local_dof_count = local_node_count * 3;
                ccx_int row;
                ccx_int col;
                for (row = 0; row < local_dof_count; ++row) {
                    for (col = 0; col < local_dof_count; ++col) {
                        double value = tangent[row][col];
                        if (value != 0.0) {
                            entry_sink(sink_context,
                                       local_nodes[row / 3] * 6 + (row % 3),
                                       local_nodes[col / 3] * 6 + (col % 3),
                                       value);
                        }
                    }
                }
            }
        }
    }
    for (tie_index = 0; tie_index < workspace->tie_count; ++tie_index) {
        const CcxTieCache *cache = &workspace->ties[tie_index];
        ccx_int anchor_index;
        if (cache->disabled) {
            continue;
        }
        for (anchor_index = 0; anchor_index < cache->anchor_count;
             ++anchor_index) {
            contact_assemble_tie_anchor(workspace,
                                        &cache->anchors[anchor_index],
                                        u_global, cache->dimension2,
                                        tangent_needed, force_sink,
                                        entry_sink, sink_context, error);
        }
    }
    return CCX_OK;
}

/*
 * 把全部接触从节点的试验状态提交为已提交状态。
 * workspace：接触工作区；每个增量收敛完成装配后调用，修改已提交状态数组。
 */
void ccx_contact_commit(CcxContactWorkspace *workspace)
{
    int pair_index;

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        CcxContactPairCache *cache = &workspace->pairs[pair_index];
        ccx_int patch_index;

        if (cache->disabled) {
            continue;
        }
        if (cache->tied) {
            continue;
        }
        if (cache->surface_to_surface) {
            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                cache->patches[patch_index].committed =
                    cache->patches[patch_index].trial;
            }
            continue;
        }
        if (cache->slave_count <= 0) {
            continue;
        }
        memcpy(cache->committed, cache->trial,
               (size_t)cache->slave_count * sizeof(*cache->committed));
    }
}

/*
 * 把接触工作区的已提交状态写入静力结果结构。
 * workspace：接触工作区；result：已初始化的静力结果；error：错误对象。
 * 函数为 result 分配并填写接触状态数组。返回值：成功返回 CCX_OK，
 * 内存不足返回 CCX_ERR_MEMORY。
 */
int ccx_contact_fill_result(const CcxContactWorkspace *workspace,
                            struct CcxStaticResult *result, CcxError *error)
{
    ccx_int total = 0;
    ccx_int offset = 0;
    int pair_index;
    int slave_index;

    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        if (workspace->pairs[pair_index].disabled) {
            continue;
        }
        total += workspace->pairs[pair_index].surface_to_surface
                     ? workspace->pairs[pair_index].patch_count
                     : workspace->pairs[pair_index].slave_count;
    }
    result->contact_status_count = total;
    result->contact_statuses = NULL;
    if (total <= 0) {
        return CCX_OK;
    }
    result->contact_statuses = (CcxContactStatus *)calloc(
        (size_t)total, sizeof(*result->contact_statuses));
    if (result->contact_statuses == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配接触状态结果失败");
        return error->code;
    }
    for (pair_index = 0; pair_index < workspace->pair_count; ++pair_index) {
        const CcxContactPairCache *cache = &workspace->pairs[pair_index];
        ccx_int patch_index;

        if (cache->disabled) {
            continue;
        }
        if (cache->surface_to_surface) {
            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                const CcxContactPatch *patch = &cache->patches[patch_index];
                const CcxContactNodeState *state = &patch->committed;
                CcxContactStatus *status =
                    &result->contact_statuses[offset++];
                int k;

                status->pair_index = pair_index;
                status->slave_node_index = -1;
                status->surface_to_surface = 1;
                status->mortar = 0;
                status->slave_element_index = patch->slave_element_index;
                status->slave_face = patch->slave_face;
                status->slave_face_node_count = patch->node_count;
                for (k = 0; k < patch->node_count &&
                            k < CCX_CONTACT_MAX_FACE_NODES; ++k) {
                    status->slave_face_nodes[k] = patch->slave_nodes[k];
                    status->slave_face_weights[k] =
                        patch->slave_weights[k];
                }
                status->active = state->active;
                status->stick = state->stick;
                status->gap = state->gap;
                status->tangent1[0] = state->tangent1[0];
                status->tangent1[1] = state->tangent1[1];
                status->tangent1[2] = state->tangent1[2];
                status->tangent2[0] = state->tangent2[0];
                status->tangent2[1] = state->tangent2[1];
                status->tangent2[2] = state->tangent2[2];
                status->pressure = state->pressure;
                status->normal[0] = state->normal[0];
                status->normal[1] = state->normal[1];
                status->normal[2] = state->normal[2];
                status->traction[0] = state->traction[0];
                status->traction[1] = state->traction[1];
                status->traction[2] = state->traction[2];
                status->local_traction[0] = state->local_traction[0];
                status->local_traction[1] = state->local_traction[1];
                status->local_relative[0] = state->local_relative[0];
                status->local_relative[1] = state->local_relative[1];
                status->relative_displacement[0] =
                    state->relative_displacement[0];
                status->relative_displacement[1] =
                    state->relative_displacement[1];
                status->relative_displacement[2] =
                    state->relative_displacement[2];
                status->slip = state->slip;
                status->slave_area = state->slave_area;
                status->contact_energy = state->contact_energy;
                status->xi = state->xi;
                status->eta = state->eta;
                status->master_face_index = state->face_index;
            }
            continue;
        }
        for (slave_index = 0; slave_index < (int)cache->slave_count;
             ++slave_index) {
            const CcxContactNodeState *state =
                &cache->committed[slave_index];
            CcxContactStatus *status =
                &result->contact_statuses[offset++];
            status->pair_index = pair_index;
            status->slave_node_index = cache->slave_nodes[slave_index];
            status->surface_to_surface = 0;
            status->mortar = cache->mortar;
            status->slave_element_index = -1;
            status->slave_face = 0;
            status->slave_face_node_count = 0;
            status->active = state->active;
            status->stick = state->stick;
            status->gap = state->gap;
            status->tangent1[0] = state->tangent1[0];
            status->tangent1[1] = state->tangent1[1];
            status->tangent1[2] = state->tangent1[2];
            status->tangent2[0] = state->tangent2[0];
            status->tangent2[1] = state->tangent2[1];
            status->tangent2[2] = state->tangent2[2];
            status->pressure = state->pressure;
            status->normal[0] = state->normal[0];
            status->normal[1] = state->normal[1];
            status->normal[2] = state->normal[2];
            status->traction[0] = state->traction[0];
            status->traction[1] = state->traction[1];
            status->traction[2] = state->traction[2];
            status->local_traction[0] = state->local_traction[0];
            status->local_traction[1] = state->local_traction[1];
            status->local_relative[0] = state->local_relative[0];
            status->local_relative[1] = state->local_relative[1];
            status->relative_displacement[0] = state->relative_displacement[0];
            status->relative_displacement[1] = state->relative_displacement[1];
            status->relative_displacement[2] = state->relative_displacement[2];
            status->slip = state->slip;
            status->slave_area = state->slave_area;
            status->contact_energy = state->contact_energy;
            status->xi = state->xi;
            status->eta = state->eta;
            status->master_face_index = state->face_index;
        }
    }
    return CCX_OK;
}
