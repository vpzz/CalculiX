/*
 * 显式动力学非质量less罚接触（SURFACE TO SURFACE / NODE TO SURFACE）：
 * dynamics_penalty 源文件。
 * 按旧程序显式罚接触语义，对线性压力-过闭关系接触对在每个显式增量计算
 * 接触弹簧力/摩擦/接触能量，并按接触弹簧稳定时间步进行刚度自动缩减；
 * 同时支持静力预载步末位移与接触状态的继承。
 */

#include "dynamics_internal.h"
#include "nlgeom_internal.h"
#include "contact.h"
#include "../elements/solid_face.h"

/*
 * 显式罚接触求解上下文。
 * model、spec、system 为只读/共享输入；caches 为单元几何非线性缓存；
 * contact 为接触工作区；mass_diag/mass_entries 为显式集中质量；
 * element_lump 保存每单元各节点的集中质量，供逐单元动能输出。
 */
typedef struct PenaltyExplicitContext {
    const CcxModel *model;
    const CcxAnalysisSpec *spec;
    CcxDynamicSystem *system;
    CcxNlElementCache *caches;
    size_t element_count;
    double *mass_diag;
    CcxSolverEntry *mass_entries;
    size_t mass_count;
    size_t mass_capacity;
    int use_sms;
    double rayleigh_alpha;
    double alpha_hht;
    double beta_newmark;
    double gamma_newmark;
    double *global_u;
    double *global_f;
    double *local_u;
    double *local_f;
    ccx_int *global_dof;
    double *node_max_mass;
    double *element_lump;
    double *element_consistent;
    CcxContactWorkspace contact;
    double *contact_global_force;
    double contact_dtcont;
    double contact_step;
    int contact_element_count;
    int contact_initialized;
} PenaltyExplicitContext;

/*
 * 接触力累加回调上下文。
 * force 指向整体自由度接触力数组，回调按整体自由度索引累加内力。
 */
typedef struct PenaltyContactSink {
    double *force;
} PenaltyContactSink;

/*
 * 向整体自由度接触力数组累加一个接触内力分量。
 * context：PenaltyContactSink 指针；global_dof：整体自由度索引；
 * value：接触残差内力增量。
 */
static void penalty_contact_sink(void *context, ccx_int global_dof,
                                 double value)
{
    PenaltyContactSink *sink = (PenaltyContactSink *)context;

    sink->force[global_dof] += value;
}

/*
 * 校验显式罚接触的模型与分析组合边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：合法返回 CCX_OK；不支持的接触类型、行为、材料、单元或组合
 * 返回相应错误码与明确消息。
 */
int dyn_penalty_contact_validate(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error)
{
    ccx_int pair_index;
    size_t i;

    if (model->contact_pair_count <= 0) {
        return CCX_OK;
    }
    if (!spec->dynamic_explicit) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触仅支持 *DYNAMIC,EXPLICIT 显式动力学分析步");
        return error->code;
    }
    if (spec->has_preload && !spec->static_explicit_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触仅支持单分析步或静力预载+显式两步混合序列");
        return error->code;
    }
    if (spec->step_count > 1 && !spec->static_explicit_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触仅支持单分析步或静力预载+显式两步混合序列");
        return error->code;
    }
    if (spec->dynamic_direct) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触暂不支持 *DYNAMIC,EXPLICIT,DIRECT");
        return error->code;
    }
    if (spec->rayleigh_beta != 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触只支持质量比例 Rayleigh 阻尼 "
                      "(*DAMPING,ALPHA)，要求 BETA=0");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        const CcxSurface *slave;
        const CcxSurface *master;
        ccx_int interaction_index;
        const CcxSurfaceInteraction *interaction;

        if (pair->type != 1 && pair->type != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触仅支持 NODE TO SURFACE 或 "
                          "SURFACE TO SURFACE 接触对");
            return error->code;
        }
        if (pair->slave_surface < 0 || pair->slave_surface >=
                model->surface_count || pair->master_surface < 0 ||
            pair->master_surface >= model->surface_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式罚接触对引用了不存在的面");
            return error->code;
        }
        slave = &model->surfaces[pair->slave_surface];
        master = &model->surfaces[pair->master_surface];
        if (slave->type != CCX_SURFACE_ELEMENT ||
            master->type != CCX_SURFACE_ELEMENT) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触只支持 TYPE=ELEMENT 单元面");
            return error->code;
        }
        if (slave->node_count <= 0 || master->node_count <= 0 ||
            master->face_count <= 0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式罚接触从面或主面没有有效节点/单元面");
            return error->code;
        }
        if (pair->clearance_defined || pair->adjust_mode != 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触暂不支持 *CLEARANCE 或 ADJUST");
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
        if (!interaction->behavior_defined || !interaction->behavior_linear ||
            interaction->behavior_tied || interaction->behavior_hard ||
            interaction->behavior_exponential ||
            interaction->behavior_tabular) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触仅支持 "
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->contact_damping_defined ||
            interaction->gap_conductance_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触不支持接触阻尼或间隙导热：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->friction_defined &&
            (!isfinite(interaction->friction_coefficient) ||
             interaction->friction_coefficient < 0.0 ||
             !isfinite(interaction->friction_stiffness) ||
             interaction->friction_stiffness < 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "显式罚接触摩擦参数无效：%s",
                          pair->interaction);
            return error->code;
        }
    }
    if (model->tie_count > 0 || model->mpc_definition_count > 0 ||
        model->equation_count > 0 || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式罚接触不支持 *TIE、*MPC、*EQUATION、*RIGID BODY、"
                      "*COUPLING 或预紧组合");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 ||
            !nl_explicit_solid_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触仅支持三维实体单元 "
                          "C3D8/C3D8R/C3D20/C3D20R/C3D4/C3D6/C3D10/C3D15："
                          "单元 %" PRId64, element->id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触仅支持常值各向同性线弹性材料：%s",
                          material->name);
            return error->code;
        }
        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "显式罚接触需要正的 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        if (!(material->young > 0.0) || !isfinite(material->young) ||
            !isfinite(material->poisson)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式罚接触弹性常数无效：%s", material->name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];

        if (dload->kind != CCX_DLOAD_PRESSURE ||
            dload->pressure_node_index >= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触仅支持 *DLOAD 实体面压力");
            return error->code;
        }
    }
    if (model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "显式罚接触模型没有三维实体单元");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算材料参考构型最大弹性波速（各向同性常值材料）。
 * material：材料；speed：输出波速；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或弹性/密度无效返回错误码。
 */
static int penalty_wave_speed(const CcxMaterial *material, double *speed,
                              CcxError *error)
{
    double nu;
    double factor;
    double value;

    if (material == NULL || speed == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "显式罚接触波速计算输入为空");
        return error->code;
    }
    nu = material->poisson;
    factor = (1.0 + nu) * (1.0 - 2.0 * nu);
    if (!material->elastic_defined || !material->density_defined ||
        !(material->density > 0.0) || !(material->young > 0.0) ||
        !(factor > 0.0) || !isfinite(material->young) ||
        !isfinite(nu) || !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "显式罚接触材料波速参数无效：%s", material->name);
        return error->code;
    }
    value = material->young * (1.0 - nu) /
            (factor * material->density);
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "显式罚接触材料波速无效：%s", material->name);
        return error->code;
    }
    *speed = sqrt(value);
    return CCX_OK;
}

/*
 * 统计当前接触工作区已提交状态中激活的接触元素数量。
 * context：求解上下文。返回值：激活接触元素数（节点面为激活从节点数，
 * 面面为激活积分片数）。
 */
static int penalty_active_contact_count(const PenaltyExplicitContext *context)
{
    int count = 0;
    int pair_index;

    for (pair_index = 0; pair_index < context->contact.pair_count;
         ++pair_index) {
        const CcxContactPairCache *cache =
            &context->contact.pairs[pair_index];
        ccx_int i;

        if (cache->disabled || cache->tied) {
            continue;
        }
        if (cache->surface_to_surface) {
            for (i = 0; i < cache->patch_count; ++i) {
                if (cache->patches[i].committed.active) {
                    ++count;
                }
            }
        } else {
            for (i = 0; i < cache->slave_count; ++i) {
                if (cache->committed[i].active) {
                    ++count;
                }
            }
        }
    }
    return count;
}

/*
 * 汇总一个节点三个平动自由度的最大显式集中质量；固定自由度按零处理。
 * context：求解上下文；node：节点数组索引。返回值：最大质量。
 */
static double penalty_node_mass(const PenaltyExplicitContext *context,
                                ccx_int node)
{
    double maximum = 0.0;
    int c;

    for (c = 0; c < 3; ++c) {
        ccx_int idx = context->system->free_index[node * 6 + (size_t)c];

        if (idx != CCX_INDEX_NONE) {
            double value = context->mass_diag[idx];

            if (value > maximum) {
                maximum = value;
            }
        }
    }
    return maximum;
}

/*
 * 按旧程序 calcstabletimeinccont 口径计算接触弹簧临界时间步，并在需要
 * 满足最小时间增量时缩减各接触弹簧刚度缩放因子。
 * context：求解上下文；u_free：当前自由方程位移；error：错误对象。
 * 返回值：成功返回 CCX_OK，投影或内存失败返回错误码。
 * 修改各接触对缓存的刚度缩放因子与 contact_dtcont/contact_step。
 */
static int penalty_update_contact_scales(PenaltyExplicitContext *context,
                                         const double *u_free,
                                         CcxError *error)
{
    const CcxAnalysisSpec *spec = context->spec;
    CcxDynamicSystem *system = context->system;
    double *global_u = context->global_u;
    double alpha = context->alpha_hht;
    double bet = (1.0 - alpha) * (1.0 - alpha) / 4.0;
    double gam = 0.5 - alpha;
    double x = gam + 2.0 * alpha * (gam - bet);
    double critom;
    double dtcont = 1.0e30;
    double target = 0.0;
    double cutoff;
    int active_count = 0;
    int pair_index;
    ccx_int g;

    if (!(x > 0.0)) {
        x = 0.5;
    }
    critom = 0.98 * sqrt(2.0 * x) / x;
    dyn_expand_free_vector(system, u_free, global_u);
    /* 先以当前缩放刷新接触状态与激活集，再计算各接触弹簧临界步。 */
    memset(context->contact_global_force, 0,
           (size_t)system->global_dof_count *
               sizeof(*context->contact_global_force));
    {
        PenaltyContactSink sink;

        sink.force = context->contact_global_force;
        if (ccx_contact_assemble(&context->contact, global_u, 0,
                                 penalty_contact_sink, NULL, &sink,
                                 error) != CCX_OK) {
            return error->code;
        }
    }
    for (pair_index = 0; pair_index < context->contact.pair_count;
         ++pair_index) {
        CcxContactPairCache *cache =
            &context->contact.pairs[pair_index];
        const CcxSurface *master_surface = cache->master_surface;

        if (cache->disabled || cache->tied) {
            continue;
        }
        if (cache->surface_to_surface) {
            ccx_int patch_index;

            for (patch_index = 0; patch_index < cache->patch_count;
                 ++patch_index) {
                CcxContactPatch *patch = &cache->patches[patch_index];
                const CcxContactNodeState *state = &patch->committed;
                double springmm = 0.0;
                double springms = 0.0;
                double xk;
                double crit;
                int m;
                int nslave = patch->node_count;
                int nmaster;
                double scale = 1.0;

                if (!state->active) {
                    if (cache->patch_stiffness_scale != NULL) {
                        cache->patch_stiffness_scale[patch_index] = 1.0;
                    }
                    continue;
                }
                ++active_count;
                if (nslave <= 0 || state->face_index < 0 ||
                    state->face_index >= master_surface->face_count) {
                    continue;
                }
                nmaster =
                    master_surface->faces[state->face_index].node_count;
                for (m = 0; m < nslave; ++m) {
                    springms += penalty_node_mass(
                        context, patch->slave_nodes[m]);
                }
                for (m = 0; m < nmaster; ++m) {
                    springmm += penalty_node_mass(
                        context,
                        master_surface->faces[state->face_index]
                            .node_indices[m]);
                }
                if (nslave > 0) {
                    springms /= (double)nslave;
                }
                if (nmaster > 0) {
                    springmm /= (double)nmaster;
                }
                if (springmm <= 0.0 && springms <= 0.0) {
                    if (cache->patch_stiffness_scale != NULL) {
                        cache->patch_stiffness_scale[patch_index] = 1.0;
                    }
                    continue;
                }
                if (springmm <= 0.0) {
                    springmm = springms;
                } else if (springms <= 0.0) {
                    springms = springmm;
                }
                springmm *= 0.5;
                springms *= 0.5;
                xk = cache->normal_stiffness * state->slave_area;
                if (!(xk > 0.0) || !(springmm > 0.0) ||
                    !(springms > 0.0)) {
                    if (cache->patch_stiffness_scale != NULL) {
                        cache->patch_stiffness_scale[patch_index] = 1.0;
                    }
                    continue;
                }
                crit = 0.1 * critom *
                       sqrt(springmm * springms /
                            ((springmm + springms) * xk));
                if (crit < dtcont) {
                    dtcont = crit;
                }
                if (cache->patch_stiffness_scale != NULL) {
                    cache->patch_stiffness_scale[patch_index] = crit;
                }
                (void)scale;
            }
        } else {
            ccx_int slave_index;

            for (slave_index = 0; slave_index < cache->slave_count;
                 ++slave_index) {
                const CcxContactNodeState *state =
                    &cache->committed[slave_index];
                ccx_int node = cache->slave_nodes[slave_index];
                CcxContactProjection projection;
                double point[3];
                double springmm = 0.0;
                double springms;
                double xk;
                double crit;
                int c;
                int m;

                if (!state->active) {
                    if (cache->slave_stiffness_scale != NULL) {
                        cache->slave_stiffness_scale[slave_index] = 1.0;
                    }
                    continue;
                }
                ++active_count;
                for (c = 0; c < 3; ++c) {
                    point[c] = context->model->nodes[node].xyz[c] +
                               global_u[node * 6 + (size_t)c];
                }
                if (ccx_contact_project_point(master_surface,
                                              context->model, global_u,
                                              point, &projection,
                                              error) != CCX_OK) {
                    return error->code;
                }
                springms = penalty_node_mass(context, node);
                for (m = 0; m < projection.master_node_count; ++m) {
                    springmm += penalty_node_mass(
                        context, projection.master_nodes[m]);
                }
                if (projection.master_node_count > 0) {
                    springmm /=
                        (double)projection.master_node_count;
                }
                if (springmm <= 0.0 && springms <= 0.0) {
                    if (cache->slave_stiffness_scale != NULL) {
                        cache->slave_stiffness_scale[slave_index] = 1.0;
                    }
                    continue;
                }
                if (springmm <= 0.0) {
                    springmm = springms;
                } else if (springms <= 0.0) {
                    springms = springmm;
                }
                springmm *= 0.5;
                springms *= 0.5;
                xk = cache->normal_stiffness *
                     cache->slave_areas[slave_index];
                if (!(xk > 0.0) || !(springmm > 0.0) ||
                    !(springms > 0.0)) {
                    if (cache->slave_stiffness_scale != NULL) {
                        cache->slave_stiffness_scale[slave_index] = 1.0;
                    }
                    continue;
                }
                crit = critom * sqrt(springmm * springms /
                                     ((springmm + springms) * xk));
                if (crit < dtcont) {
                    dtcont = crit;
                }
                if (cache->slave_stiffness_scale != NULL) {
                    cache->slave_stiffness_scale[slave_index] = crit;
                }
            }
        }
    }
    if (spec->dynamic_min_increment > 0.0) {
        target = spec->dynamic_min_increment;
    }
    if (target > 0.0 && dtcont < target / 0.8) {
        cutoff = target / 0.8;
        for (pair_index = 0; pair_index < context->contact.pair_count;
             ++pair_index) {
            CcxContactPairCache *cache =
                &context->contact.pairs[pair_index];
            ccx_int i;

            if (cache->surface_to_surface) {
                for (i = 0; i < cache->patch_count; ++i) {
                    if (cache->patch_stiffness_scale != NULL) {
                        double crit = cache->patch_stiffness_scale[i];
                        cache->patch_stiffness_scale[i] =
                            (crit > 0.0 && crit < cutoff)
                                ? (crit / cutoff) * (crit / cutoff)
                                : 1.0;
                    }
                }
            } else {
                for (i = 0; i < cache->slave_count; ++i) {
                    if (cache->slave_stiffness_scale != NULL) {
                        double crit = cache->slave_stiffness_scale[i];
                        cache->slave_stiffness_scale[i] =
                            (crit > 0.0 && crit < cutoff)
                                ? (crit / cutoff) * (crit / cutoff)
                                : 1.0;
                    }
                }
            }
        }
    } else {
        for (pair_index = 0; pair_index < context->contact.pair_count;
             ++pair_index) {
            CcxContactPairCache *cache =
                &context->contact.pairs[pair_index];
            ccx_int i;

            if (cache->surface_to_surface) {
                for (i = 0; i < cache->patch_count; ++i) {
                    if (cache->patch_stiffness_scale != NULL) {
                        cache->patch_stiffness_scale[i] = 1.0;
                    }
                }
            } else {
                for (i = 0; i < cache->slave_count; ++i) {
                    if (cache->slave_stiffness_scale != NULL) {
                        cache->slave_stiffness_scale[i] = 1.0;
                    }
                }
            }
        }
    }
    context->contact_dtcont = dtcont;
    context->contact_element_count = active_count;
    context->contact_initialized = 1;
    /* 保存接触选择步；与体积稳定步的合并由调用方完成。 */
    context->contact_step = 0.0;
    (void)g;
    return CCX_OK;
}

/*
 * 求解显式质量方程 M*a = rhs（支持选择性质量缩放稠密质量矩阵）。
 * context：求解上下文；rhs：右端向量；acceleration：输出加速度；error：
 * 错误对象。返回值：成功返回 CCX_OK，求解失败返回相应错误码。
 */
static int penalty_solve_mass(const PenaltyExplicitContext *context,
                              const double *rhs, double *acceleration,
                              CcxError *error)
{
    if (context->use_sms) {
        CcxSolverInfo info;

        memset(&info, 0, sizeof(info));
        return ccx_solver_spooles_solve(
            context->system->free_count, context->mass_entries,
            context->mass_count, rhs, acceleration, &info, error);
    }
    {
        ccx_int i;
        ccx_int count = context->system->free_count;

        for (i = 0; i < count; ++i) {
            acceleration[i] = rhs[i] / context->mass_diag[i];
        }
    }
    return CCX_OK;
}

/*
 * 建立显式罚接触单元缓存、集中质量与体积稳定时间步。
 * context：求解上下文；step：输出选定体积时间步；critical：输出安全稳定
 * 时间步；error：错误对象。返回值：成功返回 CCX_OK，失败返回错误码。
 * 集中质量按旧程序显式规则对 C3D20/C3D10/C3D15 区分角点与中节点缩放，
 * 并保存每单元节点集中质量供动能输出；第三字段质量缩放目标激活时叠加
 * 选择性质量缩放耦合矩阵。
 */
static int penalty_prepare(PenaltyExplicitContext *context, double *step,
                           double *critical, CcxError *error)
{
    CcxDynamicSystem *system = context->system;
    const CcxModel *model = context->model;
    const CcxAnalysisSpec *spec = context->spec;
    double *local_mass = NULL;
    double *local_lump = NULL;
    double *local_matrix = NULL;
    double *crit = NULL;
    double *beta = NULL;
    size_t matrix_size = (size_t)CCX_MAX_ELEMENT_DOFS *
                         (size_t)CCX_MAX_ELEMENT_DOFS;
    size_t element_count = context->element_count;
    double alpha = context->alpha_hht;
    double aa;
    double critom;
    double dtvol_raw = 1.0e30;
    double target = 0.0;
    double safefac = 0.8 / 1.3;
    double period = spec->dynamic_time_period;
    double tmax_abs = period;
    double dtvol;
    int use_scaling = 0;
    size_t element_index;
    int status = CCX_OK;

    local_mass = (double *)malloc(matrix_size * sizeof(*local_mass));
    local_lump = (double *)malloc((size_t)CCX_MAX_ELEMENT_DOFS *
                                  sizeof(*local_lump));
    local_matrix = (double *)malloc(matrix_size * sizeof(*local_matrix));
    crit = (double *)calloc(element_count > 0 ? element_count : 1,
                            sizeof(*crit));
    beta = (double *)calloc(element_count > 0 ? element_count : 1,
                            sizeof(*beta));
    if (local_mass == NULL || local_lump == NULL || local_matrix == NULL ||
        crit == NULL || beta == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式罚接触质量数组失败");
        status = error->code;
        goto cleanup;
    }
    aa = 1.0 - alpha * (1.0 + alpha * (2.0 + alpha));
    critom = 0.98 * sqrt(-aa * (-4.0)) / aa;
    if (spec->dynamic_direct) {
        target = spec->dynamic_initial_increment;
        if (target > 0.0) {
            tmax_abs = target;
        }
    } else if (spec->dynamic_min_increment > 0.0) {
        target = spec->dynamic_min_increment;
    }
    if (spec->dynamic_max_increment > 0.0 && !spec->dynamic_direct) {
        tmax_abs = spec->dynamic_max_increment;
        if (tmax_abs > period) {
            tmax_abs = period;
        }
    }
    for (element_index = 0; element_index < element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        double volume = 0.0;
        double hmin = 0.0;
        double wavespeed = 0.0;
        double elemfac;

        if (element->removed) {
            crit[element_index] = 1.0e30;
            continue;
        }
        status = penalty_wave_speed(cache->material, &wavespeed, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = nl_explicit_element_hmin(cache, &volume, &hmin, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        elemfac = nl_explicit_element_factor(element->type);
        crit[element_index] = critom * hmin * elemfac /
                              (2.0 * wavespeed);
        if (crit[element_index] < dtvol_raw) {
            dtvol_raw = crit[element_index];
        }
        (void)volume;
    }
    if (!(dtvol_raw > 0.0) || !isfinite(dtvol_raw)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "显式罚接触稳定时间步无效");
        status = error->code;
        goto cleanup;
    }
    if (target > 0.0 && dtvol_raw < target / safefac) {
        double target_raw = target / safefac;

        use_scaling = 1;
        for (element_index = 0; element_index < element_count;
             ++element_index) {
            if (crit[element_index] > 0.0 &&
                crit[element_index] < target_raw) {
                double ratio = target_raw / crit[element_index];

                beta[element_index] = ratio * ratio - 1.0;
            }
        }
    }
    dtvol = dtvol_raw * safefac;
    if (dtvol > tmax_abs) {
        *step = tmax_abs;
    } else if (dtvol < target) {
        *step = target;
    } else {
        *step = dtvol;
    }
    if (!(*step > 0.0) || !isfinite(*step)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "显式罚接触选定时间步无效");
        status = error->code;
        goto cleanup;
    }
    if (period > 0.0 && *step > period) {
        *step = period;
    }
    *critical = dtvol;
    context->use_sms = use_scaling;
    context->mass_diag = (double *)calloc(
        system->free_count > 0 ? (size_t)system->free_count : 1,
        sizeof(*context->mass_diag));
    context->element_lump = (double *)calloc(
        element_count > 0 ? element_count * CCX_MAX_ELEMENT_NODES : 1,
        sizeof(*context->element_lump));
    context->element_consistent = (double *)calloc(
        element_count > 0 ? element_count * CCX_MAX_ELEMENT_DOFS *
                                CCX_MAX_ELEMENT_DOFS : 1,
        sizeof(*context->element_consistent));
    if (context->mass_diag == NULL || context->element_lump == NULL ||
        context->element_consistent == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式罚接触质量对角数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        int node_count = element->node_count;
        int local_count = node_count * 3;
        int nopev;
        double summass = 0.0;
        double sume = 0.0;
        double summ = 0.0;
        double factore = 1.0;
        double factorm = 1.0;
        int i;
        int j;
        int c;

        if (element->removed) {
            continue;
        }
        status = ccx_solid_mass_explicit(&cache->solid, cache->material,
                                         local_mass, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        {
            int mi_;
            int mj_;
            for (mi_ = 0; mi_ < local_count; ++mi_) {
                for (mj_ = 0; mj_ < local_count; ++mj_) {
                    context->element_consistent[
                        element_index * CCX_MAX_ELEMENT_DOFS *
                            CCX_MAX_ELEMENT_DOFS +
                        (size_t)mi_ * CCX_MAX_ELEMENT_DOFS + (size_t)mj_] =
                        local_mass[(size_t)mi_ * (size_t)local_count +
                                   (size_t)mj_];
                }
            }
        }
        for (i = 0; i < local_count; ++i) {
            local_lump[i] = 0.0;
        }
        for (i = 0; i < node_count; ++i) {
            for (j = 0; j < node_count; ++j) {
                summass += local_mass[(size_t)(i * 3) *
                                          (size_t)local_count +
                                      (size_t)(j * 3)];
            }
        }
        switch (element->type) {
        case CCX_ELEMENT_C3D20:
        case CCX_ELEMENT_C3D20R:
            nopev = 8;
            break;
        case CCX_ELEMENT_C3D10:
            nopev = 4;
            break;
        case CCX_ELEMENT_C3D15:
            nopev = 6;
            break;
        case CCX_ELEMENT_C3D6:
            nopev = 6;
            break;
        case CCX_ELEMENT_C3D4:
            nopev = 4;
            break;
        default:
            nopev = node_count;
            break;
        }
        for (i = 0; i < node_count; ++i) {
            double diagonal =
                local_mass[(size_t)(i * 3) * (size_t)local_count +
                           (size_t)(i * 3)];

            if (i < nopev) {
                sume += diagonal;
            } else {
                summ += diagonal;
            }
        }
        if (node_count == 20) {
            double alp = 0.2917;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else if (node_count == 10) {
            double alp = 0.1203;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else if (node_count == 15) {
            double alp = 0.2141;

            factore = summass * alp / (1.0 + alp) / sume;
            factorm = summass / (1.0 + alp) / summ;
        } else {
            factore = summass / sume;
            factorm = factore;
        }
        for (i = 0; i < node_count; ++i) {
            double diagonal =
                local_mass[(size_t)(i * 3) * (size_t)local_count +
                           (size_t)(i * 3)];
            double factor = (i < nopev) ? factore : factorm;
            double mass = diagonal * factor;

            if (!(mass > 0.0) || !isfinite(mass)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "显式集中质量非正：%" PRId64, element->id);
                status = error->code;
                goto cleanup;
            }
            for (c = 0; c < 3; ++c) {
                local_lump[i * 3 + c] = mass;
            }
            context->element_lump[element_index * CCX_MAX_ELEMENT_NODES +
                                  (size_t)i] = mass;
        }
        memset(local_matrix, 0,
               (size_t)local_count * (size_t)local_count *
                   sizeof(*local_matrix));
        for (i = 0; i < local_count; ++i) {
            local_matrix[(size_t)i * (size_t)local_count + (size_t)i] =
                local_lump[i];
        }
        if (use_scaling && beta[element_index] > 0.0) {
            double smfactor = beta[element_index] * summass /
                              ((double)(node_count - 1) *
                               (double)node_count);

            for (i = 0; i < local_count; ++i) {
                local_matrix[(size_t)i * (size_t)local_count + (size_t)i] +=
                    (double)(node_count - 1) * smfactor;
            }
            for (i = 0; i < node_count; ++i) {
                for (j = i + 1; j < node_count; ++j) {
                    for (c = 0; c < 3; ++c) {
                        size_t row = (size_t)(i * 3 + c);
                        size_t col = (size_t)(j * 3 + c);

                        local_matrix[row * (size_t)local_count + col] -=
                            smfactor;
                        local_matrix[col * (size_t)local_count + row] -=
                            smfactor;
                    }
                }
            }
        }
        dyn_element_global_dofs(element, context->global_dof);
        status = dyn_assemble_element_matrix(
            local_matrix, local_count, context->global_dof, system,
            &context->mass_entries, &context->mass_count,
            &context->mass_capacity, context->mass_diag, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (!use_scaling) {
        free(context->mass_entries);
        context->mass_entries = NULL;
        context->mass_count = 0;
        context->mass_capacity = 0;
    }
    for (element_index = 0; element_index < (size_t)system->free_count;
         ++element_index) {
        if (!(context->mass_diag[element_index] > 0.0) ||
            !isfinite(context->mass_diag[element_index])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式罚接触自由度缺少正集中质量");
            status = error->code;
            goto cleanup;
        }
    }
cleanup:
    free(beta);
    free(crit);
    free(local_matrix);
    free(local_lump);
    free(local_mass);
    return status;
}

/*
 * 计算当前整体位移下的外载荷自由方程向量，含随动面压力修正。
 * context：求解上下文；u_free：当前自由方程位移（可空）；time：分析步时间；
 * f_out：输出自由方程外载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，载荷或几何求值失败返回错误码。
 */
static int penalty_external_force(PenaltyExplicitContext *context,
                                  const double *u_free, double time,
                                  double *f_out, CcxError *error)
{
    const CcxModel *model = context->model;
    CcxDynamicSystem *system = context->system;
    double *reference_load = NULL;
    double *follower_load = NULL;
    size_t dload_index;
    int status = CCX_OK;
    ccx_int free_count = system->free_count;

    dyn_evaluate_load_vector(model, &system->loads, time, free_count,
                             system->global_dof_count, f_out, NULL);
    if (model->dload_count <= 0) {
        return CCX_OK;
    }
    reference_load = (double *)calloc((size_t)CCX_MAX_ELEMENT_DOFS,
                                      sizeof(*reference_load));
    follower_load = (double *)calloc((size_t)CCX_MAX_ELEMENT_DOFS,
                                     sizeof(*follower_load));
    if (reference_load == NULL || follower_load == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式罚接触随动压力数组失败");
        free(reference_load);
        free(follower_load);
        return error->code;
    }
    if (u_free != NULL) {
        dyn_expand_free_vector(system, u_free, context->global_u);
    } else {
        memset(context->global_u, 0,
               (size_t)system->global_dof_count *
                   sizeof(*context->global_u));
    }
    for (dload_index = 0; dload_index < (size_t)model->dload_count;
         ++dload_index) {
        const CcxDistributedLoad *dload = &model->dloads[dload_index];
        const CcxElement *element = &model->elements[dload->element_index];
        const CcxNlElementCache *cache =
            &context->caches[dload->element_index];
        const CcxElementTypeInfo *info = cache->info;
        int local_count = element->node_count * info->dof_per_node;
        double factor;
        int a;
        int c;
        int p;

        if (dload->kind != CCX_DLOAD_PRESSURE) {
            continue;
        }
        factor = 1.0;
        if (dload->amplitude_index >= 0) {
            factor = ccx_model_amplitude_value_time(
                model, dload->amplitude_index, time,
                system->loads.total_time_offset);
        }
        if (factor == 0.0) {
            continue;
        }
        status = ccx_solid_pressure_load(&cache->solid, dload->face,
                                         dload->magnitude, reference_load,
                                         error);
        if (status != CCX_OK) {
            break;
        }
        for (a = 0; a < element->node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    context->global_u[node * 6 + (size_t)c];
            }
        }
        status = ccx_solid_pressure_load_follower(
            &cache->solid, context->local_u, dload->face, dload->magnitude,
            follower_load, NULL, 0, error);
        if (status != CCX_OK) {
            break;
        }
        dyn_element_global_dofs(element, context->global_dof);
        for (p = 0; p < local_count; ++p) {
            double delta = factor *
                           (follower_load[p] - reference_load[p]);
            ccx_int g = context->global_dof[p];

            if (delta == 0.0) {
                continue;
            }
            if (system->free_index[g] != CCX_INDEX_NONE) {
                f_out[system->free_index[g]] += delta;
            } else if (system->expansions[g].count > 0) {
                const CcxDofExpansion *expansion = &system->expansions[g];
                int k;

                for (k = 0; k < expansion->count; ++k) {
                    f_out[expansion->terms[k].index] +=
                        expansion->terms[k].coefficient * delta;
                }
            }
        }
    }
    free(follower_load);
    free(reference_load);
    return status;
}

/*
 * 计算给定整体位移下的单元几何非线性内力与接触力（整体自由度空间）。
 * context：求解上下文；global_u：整体位移向量；step_time：分析步时间；
 * global_internal：输出整体内力（单元与接触合力）；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元或接触求值失败返回错误码。
 */
static int penalty_global_internal_force(PenaltyExplicitContext *context,
                                         const double *global_u,
                                         double step_time,
                                         int include_contact,
                                         double *global_internal,
                                         CcxError *error)
{
    CcxDynamicSystem *system = context->system;
    size_t element_index;
    PenaltyContactSink sink;
    int status;

    memset(global_internal, 0,
           (size_t)system->global_dof_count * sizeof(*global_internal));
    for (element_index = 0; element_index < context->element_count;
         ++element_index) {
        const CcxElement *element = &context->model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        int node_count = element->node_count;
        int a;
        int c;

        if (element->removed) {
            continue;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    global_u[node * 6 + (size_t)c];
            }
        }
        status = nl_solid_internal(
            cache, context->local_u, context->local_f, NULL, NULL, NULL,
            NULL, NULL, NULL, NULL, 0.0, step_time, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                global_internal[node * 6 + (size_t)c] +=
                    context->local_f[a * 3 + c];
            }
        }
    }
    if (include_contact && context->contact.pair_count > 0) {
        sink.force = global_internal;
        status = ccx_contact_assemble(&context->contact, global_u, 0,
                                      penalty_contact_sink, NULL, &sink,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 把整体自由度内力映射到自由方程空间并累加展开项。
 * context：求解上下文；global_internal：整体内力；f_free：输出自由方程内力。
 */
static void penalty_map_global_to_free(const PenaltyExplicitContext *context,
                                       const double *global_internal,
                                       double *f_free)
{
    const CcxDynamicSystem *system = context->system;
    ccx_int g;

    memset(f_free, 0,
           (size_t)system->free_count * sizeof(*f_free));
    for (g = 0; g < system->global_dof_count; ++g) {
        double value = global_internal[g];

        if (value == 0.0) {
            continue;
        }
        if (system->free_index[g] != CCX_INDEX_NONE) {
            f_free[system->free_index[g]] += value;
        } else if (system->expansions[g].count > 0) {
            const CcxDofExpansion *expansion = &system->expansions[g];
            int k;

            for (k = 0; k < expansion->count; ++k) {
                f_free[expansion->terms[k].index] +=
                    expansion->terms[k].coefficient * value;
            }
        }
    }
}

/*
 * 计算当前整体位移下的单元几何非线性内力自由方程向量。
 * context：求解上下文；u_free：自由方程位移；f_free：输出自由方程内力；
 * step_time：分析步时间；error：错误对象。同时更新 context->global_f 为
 * 含接触力的整体内力。返回值：成功返回 CCX_OK，失败返回错误码。
 */
static int penalty_internal_force(PenaltyExplicitContext *context,
                                  const double *u_free, double *f_free,
                                  double step_time, int include_contact,
                                  CcxError *error)
{
    int status;

    dyn_expand_free_vector(context->system, u_free, context->global_u);
    status = penalty_global_internal_force(context, context->global_u,
                                           step_time, include_contact,
                                           context->global_f, error);
    if (status != CCX_OK) {
        return status;
    }
    penalty_map_global_to_free(context, context->global_f, f_free);
    return CCX_OK;
}

/*
 * 计算每个单元的内能与动能（用于 *EL PRINT 的 ELSE/ELKE 输出）。
 * context：求解上下文；global_u、global_v：整体位移与速度；
 * internal_out、kinetic_out：输出逐单元内能与动能数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元求值或积分规则失败返回错误码。
 */
static int penalty_element_energies(PenaltyExplicitContext *context,
                                    const double *global_u,
                                    const double *global_v,
                                    double *internal_out,
                                    double *kinetic_out, CcxError *error)
{
    size_t element_index;

    for (element_index = 0; element_index < context->element_count;
         ++element_index) {
        const CcxElement *element = &context->model->elements[element_index];
        const CcxNlElementCache *cache = &context->caches[element_index];
        const CcxQuadratureRule *rule;
        CcxSolidPointResult points[64];
        int point_count = 0;
        int node_count = element->node_count;
        double internal = 0.0;
        double kinetic = 0.0;
        int a;
        int c;
        int p;
        int status;

        internal_out[element_index] = 0.0;
        kinetic_out[element_index] = 0.0;
        if (element->removed) {
            continue;
        }
        for (a = 0; a < node_count; ++a) {
            ccx_int node = element->node_index[a];

            for (c = 0; c < 3; ++c) {
                context->local_u[a * 3 + c] =
                    global_u[node * 6 + (size_t)c];
            }
        }
        status = nl_solid_internal(
            cache, context->local_u, context->local_f, NULL, points,
            &point_count, NULL, NULL, NULL, NULL, 0.0, 0.0, error);
        if (status != CCX_OK) {
            return status;
        }
        rule = ccx_solid_quadrature(element->type);
        if (rule == NULL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式罚接触能量输出缺少实体积分规则");
            return error->code;
        }
        for (p = 0; p < point_count && p < rule->point_count; ++p) {
            CcxSolidShape shape;
            double density;
            double weight;

            status = ccx_solid_shape_evaluate(&cache->solid,
                                              &rule->points[p], &shape,
                                              error);
            if (status != CCX_OK) {
                return status;
            }
            density = 0.5 * (points[p].stress[0] * points[p].strain[0] +
                             points[p].stress[1] * points[p].strain[1] +
                             points[p].stress[2] * points[p].strain[2] +
                             points[p].stress[3] * points[p].strain[3] +
                             points[p].stress[4] * points[p].strain[4] +
                             points[p].stress[5] * points[p].strain[5]);
            weight = rule->points[p].weight * shape.jacobian_det;
            internal += density * weight;
        }
        {
            const double *mm = &context->element_consistent[
                element_index * CCX_MAX_ELEMENT_DOFS *
                CCX_MAX_ELEMENT_DOFS];
            int lc = node_count * 3;
            int vi;
            int vj;

            for (vi = 0; vi < lc; ++vi) {
                ccx_int node_i = element->node_index[vi / 3];
                int ci = vi % 3;
                double vi_val =
                    global_v[node_i * 6 + (size_t)ci];

                for (vj = 0; vj < lc; ++vj) {
                    ccx_int node_j = element->node_index[vj / 3];
                    int cj = vj % 3;
                    double vj_val =
                        global_v[node_j * 6 + (size_t)cj];

                    kinetic += 0.5 * vi_val *
                               mm[(size_t)vi * CCX_MAX_ELEMENT_DOFS +
                                  (size_t)vj] * vj_val;
                }
            }
            (void)a;
        }
        internal_out[element_index] = internal;
        kinetic_out[element_index] = kinetic;
    }
    return CCX_OK;
}

/*
 * 根据体积稳定步与接触临界步计算旧程序口径的显式选定时间步。
 * context：求解上下文；vol_step：体积稳定步（已含体积安全系数）；
 * spec：分析请求。返回值：选定时间步。
 */
static double penalty_select_step(const PenaltyExplicitContext *context,
                                  double vol_step,
                                  const CcxAnalysisSpec *spec)
{
    double target = (spec->dynamic_min_increment > 0.0)
                        ? spec->dynamic_min_increment
                        : 0.0;
    double tmax = spec->dynamic_time_period;
    double selected;

    if (spec->dynamic_max_increment > 0.0) {
        tmax = spec->dynamic_max_increment;
        if (tmax > spec->dynamic_time_period) {
            tmax = spec->dynamic_time_period;
        }
    }
    selected = vol_step;
    if (context->contact_initialized &&
        context->contact_dtcont < 1.0e29) {
        double contact_limit = context->contact_dtcont * 0.8;

        if (contact_limit < selected) {
            selected = contact_limit;
        }
    }
    if (target > 0.0 && selected < target) {
        selected = target;
    }
    if (selected > tmax) {
        selected = tmax;
    }
    if (spec->dynamic_time_period > 0.0 &&
        selected > spec->dynamic_time_period) {
        selected = spec->dynamic_time_period;
    }
    return selected;
}

/*
 * 把静力预载结果中的节点面接触状态导入显式接触工作区已提交状态。
 * context：求解上下文；initial：静力预载结果（可空）。
 * 仅同类型 NODE TO SURFACE 状态按接触对与从节点索引匹配导入；面面接触
 * 或切换类型的接触对保持零初始历史。返回值：无。
 */
static void penalty_import_contact_state(PenaltyExplicitContext *context,
                                         const CcxStaticResult *initial)
{
    ccx_int s;
    int pair_index;

    if (initial == NULL || initial->contact_statuses == NULL) {
        return;
    }
    for (s = 0; s < initial->contact_status_count; ++s) {
        const CcxContactStatus *status = &initial->contact_statuses[s];
        CcxContactPairCache *cache;
        ccx_int slave_index;

        if (status->surface_to_surface || status->pair_index < 0 ||
            status->pair_index >= context->contact.pair_count) {
            continue;
        }
        cache = &context->contact.pairs[status->pair_index];
        if (cache->surface_to_surface) {
            continue;
        }
        for (slave_index = 0; slave_index < cache->slave_count;
             ++slave_index) {
            CcxContactNodeState *state;
            int c;

            if (cache->slave_nodes[slave_index] !=
                status->slave_node_index) {
                continue;
            }
            state = &cache->committed[slave_index];
            memset(state, 0, sizeof(*state));
            state->active = status->active;
            state->stick = status->stick;
            state->face_index = status->master_face_index;
            state->xi = status->xi;
            state->eta = status->eta;
            state->gap = status->gap;
            for (c = 0; c < 3; ++c) {
                state->normal[c] = status->normal[c];
                state->tangent1[c] = status->tangent1[c];
                state->tangent2[c] = status->tangent2[c];
                state->traction[c] = status->traction[c];
                state->relative_displacement[c] =
                    status->relative_displacement[c];
            }
            state->pressure = status->pressure;
            state->local_traction[0] = status->local_traction[0];
            state->local_traction[1] = status->local_traction[1];
            state->local_relative[0] = status->local_relative[0];
            state->local_relative[1] = status->local_relative[1];
            state->slip = status->slip;
            state->slave_area = status->slave_area;
            state->contact_energy = status->contact_energy;
            cache->trial[slave_index] = *state;
            break;
        }
    }
    (void)pair_index;
}

/*
 * 执行显式罚接触动力分析步。
 * model：模型；spec：分析请求（含继承后的输出请求/频率）；system：动力系统；
 * result：结果；u_free、v_free、a_free：初始自由方程位移/速度/加速度；
 * time_period：分析步总时间；stride：快照间隔；store_energy：是否保存能量；
 * initial_contact_result：静力预载接触结果（可空）；error：错误对象。
 * 返回值：成功返回 CCX_OK，求解或输入失败返回相应错误码。
 */
int dyn_run_explicit_penalty(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             CcxDynamicSystem *system,
                             CcxStaticResult *result, double *u_free,
                             double *v_free, double *a_free,
                             double time_period, ccx_int stride,
                             int store_energy,
                             const CcxStaticResult *initial_contact_result,
                             CcxError *error)
{
    PenaltyExplicitContext context;
    double *f_ext_new = NULL;
    double *f_int_new = NULL;
    double *f_int_pred = NULL;
    double *u_pred = NULL;
    double *v_pred = NULL;
    double *a_new = NULL;
    double *rhs = NULL;
    double *cv_old = NULL;
    double *cv_pred = NULL;
    double *f_ext_old = NULL;
    double *f_int_old = NULL;
    double *ext_global = NULL;
    double *u_global = NULL;
    double *v_global = NULL;
    double *a_global = NULL;
    double *reactions_global = NULL;
    double *element_internal = NULL;
    double *element_kinetic = NULL;
    double vol_step = 0.0;
    double critical = 0.0;
    double step = 0.0;
    double time = 0.0;
    double min_time_step = 0.0;
    double max_time_step = 0.0;
    double alpha_damp = spec->rayleigh_alpha;
    ccx_int increment = 0;
    ccx_int max_increments = spec->step_max_increments > 0
                                 ? spec->step_max_increments
                                 : 1000000;
    ccx_int free_count = system->free_count;
    ccx_int global_count = system->global_dof_count;
    ccx_int g;
    ccx_int i;
    size_t element_index;
    int status = CCX_OK;

    memset(&context, 0, sizeof(context));
    context.model = model;
    context.spec = spec;
    context.system = system;
    context.element_count = (size_t)model->element_count;
    context.rayleigh_alpha = alpha_damp;
    context.alpha_hht = spec->dynamic_alpha;
    context.beta_newmark =
        0.25 * (1.0 - context.alpha_hht) * (1.0 - context.alpha_hht);
    context.gamma_newmark = 0.5 - context.alpha_hht;
    context.caches = (CcxNlElementCache *)calloc(
        context.element_count > 0 ? context.element_count : 1,
        sizeof(*context.caches));
    context.global_u = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1),
        sizeof(*context.global_u));
    context.global_f = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1),
        sizeof(*context.global_f));
    context.local_u = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.local_u));
    context.local_f = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.local_f));
    context.global_dof = (ccx_int *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS, sizeof(*context.global_dof));
    context.contact_global_force = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1),
        sizeof(*context.contact_global_force));
    context.node_max_mass = (double *)calloc(
        (size_t)(model->node_count > 0 ? model->node_count : 1),
        sizeof(*context.node_max_mass));
    if (context.caches == NULL || context.global_u == NULL ||
        context.global_f == NULL || context.local_u == NULL ||
        context.local_f == NULL || context.global_dof == NULL ||
        context.contact_global_force == NULL ||
        context.node_max_mass == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式罚接触上下文数组失败");
        status = error->code;
        goto cleanup;
    }
    for (element_index = 0; element_index < context.element_count;
         ++element_index) {
        if (model->elements[element_index].removed) {
            continue;
        }
        status = nl_build_element_cache(model, (ccx_int)element_index,
                                        &context.caches[element_index],
                                        error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        context.caches[element_index].small_strain =
            spec->nlgeom ? 0 : 1;
    }
    status = penalty_prepare(&context, &vol_step, &critical, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    result->dynamic_critical_time_step = critical;
    for (g = 0; g < model->node_count; ++g) {
        double maximum = 0.0;
        int c;

        for (c = 0; c < 3; ++c) {
            ccx_int idx = system->free_index[g * 6 + (size_t)c];

            if (idx != CCX_INDEX_NONE &&
                context.mass_diag[idx] > maximum) {
                maximum = context.mass_diag[idx];
            }
        }
        context.node_max_mass[g] = maximum;
    }
    status = ccx_contact_workspace_build(&context.contact, model,
                                         spec->nlgeom ? 1 : 0, 1.0, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    context.contact.explicit_penalty = 1;
    status = ccx_contact_workspace_init_stiffness_scales(&context.contact,
                                                         error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    penalty_import_contact_state(&context, initial_contact_result);
    if (context.contact.pair_count > 0) {
        status = penalty_update_contact_scales(&context, u_free, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        ccx_contact_commit(&context.contact);
        context.contact.freeze_slave_areas = 1;
    }
    step = penalty_select_step(&context, vol_step, spec);
    f_ext_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_ext_new));
    f_int_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_int_new));
    f_int_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                  sizeof(*f_int_pred));
    u_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*u_pred));
    v_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*v_pred));
    a_new = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                             sizeof(*a_new));
    rhs = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                           sizeof(*rhs));
    cv_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                              sizeof(*cv_old));
    cv_pred = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                               sizeof(*cv_pred));
    f_ext_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_ext_old));
    f_int_old = (double *)calloc((size_t)(free_count > 0 ? free_count : 1),
                                 sizeof(*f_int_old));
    ext_global = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1),
        sizeof(*ext_global));
    u_global = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1), sizeof(*u_global));
    v_global = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1), sizeof(*v_global));
    a_global = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1), sizeof(*a_global));
    reactions_global = (double *)calloc(
        (size_t)(global_count > 0 ? global_count : 1),
        sizeof(*reactions_global));
    element_internal = (double *)calloc(
        context.element_count > 0 ? context.element_count : 1,
        sizeof(*element_internal));
    element_kinetic = (double *)calloc(
        context.element_count > 0 ? context.element_count : 1,
        sizeof(*element_kinetic));
    if (f_ext_new == NULL || f_int_new == NULL || f_int_pred == NULL ||
        u_pred == NULL || v_pred == NULL || a_new == NULL || rhs == NULL ||
        cv_old == NULL || cv_pred == NULL || f_ext_old == NULL ||
        f_int_old == NULL || ext_global == NULL || u_global == NULL ||
        v_global == NULL || a_global == NULL ||
        reactions_global == NULL || element_internal == NULL ||
        element_kinetic == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配显式罚接触时间步数组失败");
        status = error->code;
        goto cleanup;
    }
    /* 初始加速度：旧程序在 t=0 仅由外力减内力求解质量方程，不含阻尼项。 */
    status = penalty_external_force(&context, u_free, 0.0, f_ext_old, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = penalty_internal_force(&context, u_free, f_int_old, 0.0, 0,
                                    error);
    if (status != CCX_OK) {
        goto cleanup;
    }

    for (i = 0; i < free_count; ++i) {
        rhs[i] = f_ext_old[i] - f_int_old[i];
    }

    status = penalty_solve_mass(&context, rhs, a_free, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    while (time < time_period - 1.0e-12 * time_period) {
        double h;
        double remaining;
        double time_new;
        double beta = context.beta_newmark;
        double gamma = context.gamma_newmark;
        double alpha = context.alpha_hht;
        int active_count;

        if (context.contact.pair_count > 0) {
            active_count = penalty_active_contact_count(&context);
            if (!context.contact_initialized ||
                active_count != context.contact_element_count) {
                context.contact.freeze_slave_areas = 0;
                status = penalty_update_contact_scales(&context, u_free,
                                                       error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                ccx_contact_commit(&context.contact);
                step = penalty_select_step(&context, vol_step, spec);
            }
            /* 旧程序在每个增量起始按当前位移生成接触单元并冻结面积。 */
            status = ccx_contact_workspace_refresh_areas(
                &context.contact, context.global_u, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            context.contact.freeze_slave_areas = 1;
        }
        h = step;
        remaining = time_period - time;
        if (h > remaining) {
            h = remaining;
        }
        if (!(h > 0.0)) {
            break;
        }
        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "显式罚接触达到 *STEP,INC 增量上限");
            status = error->code;
            goto cleanup;
        }
        time_new = time + h;
        if (h < min_time_step || increment == 0) {
            min_time_step = h;
        }
        if (h > max_time_step) {
            max_time_step = h;
        }
        for (i = 0; i < free_count; ++i) {
            u_pred[i] = u_free[i] + h * v_free[i] +
                        0.5 * (1.0 - 2.0 * beta) * h * h * a_free[i];
            v_pred[i] = v_free[i] + (1.0 - gamma) * h * a_free[i];
        }
        status = penalty_external_force(&context, u_pred, time_new,
                                        f_ext_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = penalty_internal_force(&context, u_pred, f_int_pred,
                                        time_new, 1, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (alpha_damp != 0.0) {
            for (i = 0; i < free_count; ++i) {
                cv_pred[i] = alpha_damp * context.mass_diag[i] * v_pred[i];
            }
        } else {
            memset(cv_pred, 0,
                   (size_t)free_count * sizeof(*cv_pred));
        }
        for (i = 0; i < free_count; ++i) {
            double value =
                (1.0 + alpha) * (f_ext_new[i] - f_int_pred[i]) -
                alpha * (f_ext_old[i] - f_int_old[i]);

            if (alpha_damp != 0.0) {
                value -= (1.0 + alpha) * cv_pred[i] - alpha * cv_old[i];
            }
            rhs[i] = value;
        }
        status = penalty_solve_mass(&context, rhs, a_new, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < free_count; ++i) {
            u_free[i] = u_pred[i] + beta * h * h * a_new[i];
            v_free[i] = v_pred[i] + gamma * h * a_new[i];
            a_free[i] = a_new[i];
        }
        memcpy(f_ext_old, f_ext_new,
               (size_t)free_count * sizeof(*f_ext_old));
        memcpy(cv_old, cv_pred, (size_t)free_count * sizeof(*cv_old));
        status = penalty_internal_force(&context, u_free, f_int_new,
                                        time_new, 1, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        memcpy(f_int_old, f_int_new,
               (size_t)free_count * sizeof(*f_int_old));
        if (context.contact.pair_count > 0) {
            ccx_contact_commit(&context.contact);
        }
        time = time_new;
        if (remaining <= h) {
            time = time_period;
        }
        ++increment;
        if ((stride > 0 && (increment % stride) == 0) ||
            time >= time_period - 1.0e-12 * time_period) {
            dyn_expand_free_vector(system, u_free, u_global);
            dyn_expand_free_vector(system, v_free, v_global);
            dyn_expand_free_vector(system, a_free, a_global);
            dyn_evaluate_load_vector(model, &system->loads, time,
                                     free_count, global_count, NULL,
                                     ext_global);
            for (g = 0; g < global_count; ++g) {
                reactions_global[g] = context.global_f[g];
            }
            (void)ext_global;
            status = penalty_element_energies(&context, u_global, v_global,
                                              element_internal,
                                              element_kinetic, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (initial_contact_result != NULL &&
                initial_contact_result->element_internal_energy != NULL) {
                for (element_index = 0;
                     element_index < context.element_count;
                     ++element_index) {
                    element_internal[element_index] +=
                        initial_contact_result->element_internal_energy[
                            element_index];
                }
            }
            status = dyn_store_snapshot_custom(
                model, system, result, u_global, v_global, a_global,
                reactions_global, element_internal, element_kinetic,
                time, increment, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (context.contact.pair_count > 0) {
        ccx_int si;
        status = ccx_contact_fill_result(&context.contact, result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        /* 旧程序接触弹簧能量包含法向与切向弹性滑移能量。 */
        for (si = 0; si < result->contact_status_count; ++si) {
            CcxContactStatus *status_item = &result->contact_statuses[si];
            const CcxContactPairCache *cache;
            double kt;

            if (status_item->pair_index < 0 ||
                status_item->pair_index >= context.contact.pair_count) {
                continue;
            }
            cache = &context.contact.pairs[status_item->pair_index];
            if (!cache->friction_enabled ||
                !(cache->friction_stiffness > 0.0)) {
                continue;
            }
            kt = cache->friction_stiffness;
            {
                double t2 = status_item->traction[0] *
                                status_item->traction[0] +
                            status_item->traction[1] *
                                status_item->traction[1] +
                            status_item->traction[2] *
                                status_item->traction[2];
                status_item->contact_energy +=
                    0.5 * status_item->slave_area * t2 / kt;
            }
        }
    }
    result->dynamic_increment_count = increment;
    result->dynamic_min_time_step = min_time_step;
    result->dynamic_max_time_step = max_time_step;
    status = CCX_OK;

cleanup:
    if (context.caches != NULL) {
        for (element_index = 0; element_index < context.element_count;
             ++element_index) {
            free(context.caches[element_index].local_stiffness);
        }
        free(context.caches);
    }
    free(context.node_max_mass);
    free(context.element_lump);
    free(context.element_consistent);
    free(context.mass_diag);
    free(context.mass_entries);
    free(context.global_u);
    free(context.global_f);
    free(context.local_u);
    free(context.local_f);
    free(context.global_dof);
    free(context.contact_global_force);
    ccx_contact_workspace_free(&context.contact);
    free(f_ext_new);
    free(f_int_new);
    free(f_int_pred);
    free(u_pred);
    free(v_pred);
    free(a_new);
    free(rhs);
    free(cv_old);
    free(cv_pred);
    free(f_ext_old);
    free(f_int_old);
    free(ext_global);
    free(u_global);
    free(v_global);
    free(a_global);
    free(reactions_global);
    free(element_internal);
    free(element_kinetic);
    (void)store_energy;
    return status;
}
