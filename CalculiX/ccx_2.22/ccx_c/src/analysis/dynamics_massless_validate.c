/*
 * 显式动力学质量less接触（*CONTACT PAIR,TYPE=MASSLESS）解析后模型与
 * 分析组合校验模块。
 */

#include "dynamics_internal.h"

/*
 * 判断实体单元类型是否在显式质量less接触支持范围内。
 * type：单元类型。返回值：支持返回 1，否则返回 0。
 */
static int massless_solid_type_supported(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
        return 1;
    default:
        return 0;
    }
}

/*
 * 校验显式动力质量less接触的模型与分析组合边界。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：合法返回 CCX_OK；非显式、非 HARD、其他接触类型、非三维实体、
 * 缺失密度、阻尼、MPC、预载或非面压力 DLOAD 等返回相应错误。
 */
int dyn_massless_contact_validate(const CcxModel *model,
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
                      "*CONTACT PAIR,TYPE=MASSLESS 仅支持 *DYNAMIC,EXPLICIT "
                      "显式动力学分析步");
        return error->code;
    }
    if ((spec->has_preload || spec->step_count > 1) &&
        !spec->static_explicit_two_step) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式质量less接触仅支持单分析步或静力预载+显式两步混合"
                      "序列");
        return error->code;
    }
    if (spec->dynamic_direct) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式质量less接触暂不支持 *DYNAMIC,EXPLICIT,DIRECT");
        return error->code;
    }
    if (spec->dynamic_min_increment > 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式质量less接触暂不支持选择性质量缩放目标时间步");
        return error->code;
    }
    if (spec->rayleigh_alpha != 0.0 || spec->rayleigh_beta != 0.0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式质量less接触暂不支持 Rayleigh 阻尼");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        if (model->contact_pairs[pair_index].type != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式动力学接触仅支持 TYPE=MASSLESS 接触对");
            return error->code;
        }
    }
    if (model->tie_count > 0 || model->mpc_definition_count > 0 ||
        model->equation_count > 0 || model->rigid_body_count > 0 ||
        model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->pretension.defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式质量less接触不支持 *TIE、*MPC、*EQUATION、"
                      "*RIGID BODY、*COUPLING 或预紧组合");
        return error->code;
    }
    for (pair_index = 0; pair_index < model->contact_pair_count;
         ++pair_index) {
        const CcxContactPair *pair = &model->contact_pairs[pair_index];
        const CcxSurface *slave;
        const CcxSurface *master;
        ccx_int interaction_index;
        const CcxSurfaceInteraction *interaction;

        if (pair->type != 3) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式动力学接触仅支持 TYPE=MASSLESS 接触对");
            return error->code;
        }
        if (pair->slave_surface < 0 || pair->slave_surface >=
                model->surface_count || pair->master_surface < 0 ||
            pair->master_surface >= model->surface_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式质量less接触对引用了不存在的面");
            return error->code;
        }
        slave = &model->surfaces[pair->slave_surface];
        master = &model->surfaces[pair->master_surface];
        if (slave->type != CCX_SURFACE_ELEMENT ||
            master->type != CCX_SURFACE_ELEMENT) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触只支持 TYPE=ELEMENT 单元面");
            return error->code;
        }
        if (slave->node_count <= 0 || master->node_count <= 0 ||
            master->face_count <= 0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式质量less接触从面或主面没有有效节点/单元面");
            return error->code;
        }
        if (pair->clearance_defined || pair->adjust_mode != 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触暂不支持 *CLEARANCE 或 ADJUST");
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
            !(interaction->behavior_hard ||
              (spec->static_explicit_two_step &&
               interaction->behavior_linear)) ||
            interaction->behavior_tied ||
            interaction->behavior_exponential ||
            interaction->behavior_tabular) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触仅支持 "
                          "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD"
                          "（静力预载两步混合允许 LINEAR）：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->contact_damping_defined ||
            interaction->gap_conductance_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触不支持接触阻尼或间隙导热：%s",
                          pair->interaction);
            return error->code;
        }
        if (interaction->friction_defined &&
            (!isfinite(interaction->friction_coefficient) ||
             interaction->friction_coefficient < 0.0)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "显式质量less接触摩擦系数无效：%s",
                          pair->interaction);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 || !massless_solid_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触仅支持三维实体单元 "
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
                          "显式质量less接触仅支持常值各向同性线弹性材料：%s",
                          material->name);
            return error->code;
        }
        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "显式质量less接触需要正的 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        if (!(material->young > 0.0) || !isfinite(material->young) ||
            !isfinite(material->poisson)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式质量less接触弹性常数无效：%s", material->name);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];

        if (dload->kind != CCX_DLOAD_PRESSURE ||
            dload->pressure_node_index >= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "显式质量less接触仅支持 *DLOAD 实体面压力");
            return error->code;
        }
    }
    if (model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "显式质量less接触模型没有三维实体单元");
        return error->code;
    }
    return CCX_OK;
}
