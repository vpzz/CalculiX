/*
 * 结构动力学：dynamics_newton 源文件。
 * 实现 *DLOAD,NEWTON 单元间牛顿引力体力的实体几何质量/质心缓存、
 * 目标单元引力加速度求和、位移构型载荷向量与等效节点力组装辅助。
 */

#include "dynamics_internal.h"

/*
 * 构造三维实体单元的几何对象（仅节点坐标，不含材料方向）。
 * model：模型；element：实体单元；displacement：可选的 6 自由度整体位移向量，
 * NULL 表示参考构型；geometry：输出几何对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int newton_solid_geometry(const CcxModel *model,
                                 const CcxElement *element,
                                 const double *displacement,
                                 CcxSolidGeometry *geometry,
                                 CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    int i;
    int axis;

    for (i = 0; i < element->node_count; ++i) {
        const CcxNode *node = &model->nodes[element->node_index[i]];

        for (axis = 0; axis < 3; ++axis) {
            coordinates[i][axis] = node->xyz[axis];
            if (displacement != NULL) {
                coordinates[i][axis] +=
                    displacement[(size_t)element->node_index[i] * 6 +
                                 (size_t)axis];
            }
        }
    }
    return ccx_solid_geometry_init(element->type,
                                   (const double (*)[3])coordinates,
                                   element->node_count, 1.0, geometry, error);
}

/*
 * 释放 NEWTON 引力源缓存。
 * cache：待释放缓存；调用后计数和指针清零。
 */
void dyn_newton_cache_free(CcxNewtonCache *cache)
{
    if (cache == NULL) {
        return;
    }
    free(cache->bodies);
    memset(cache, 0, sizeof(*cache));
}

/*
 * 按给定位移构型构造模型中活动三维实体单元的引力源缓存。
 * model：模型；displacement：可选整体位移向量（NULL 为参考构型）；
 * cache：输出缓存；error：错误对象。
 * 返回值：成功返回 CCX_OK；引力常数缺失/非正、C3D8I、缺少截面或材料、
 * 温度相关密度、几何体积/质心无效或内存不足返回相应错误码。
 * 每个活动三维实体记录单位体积质量 m=rho*V 与质心；*DENSITY 缺失或
 * 非正的实体质量记为零（仍保留几何记录但不贡献引力）；非实体单元跳过。
 */
int dyn_newton_cache_build(const CcxModel *model,
                           const double *displacement,
                           CcxNewtonCache *cache, CcxError *error)
{
    size_t i;

    if (model == NULL || cache == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "NEWTON 引力源缓存参数为空");
        return error->code;
    }
    memset(cache, 0, sizeof(*cache));
    if (!model->newton_gravity_defined ||
        !isfinite(model->newton_gravity) ||
        !(model->newton_gravity > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "NEWTON 引力源需要正的 *PHYSICAL CONSTANTS,NEWTON GRAVITY");
        return error->code;
    }
    cache->gravity = model->newton_gravity;
    if (model->element_count > 0) {
        cache->bodies = (CcxNewtonBody *)calloc(
            (size_t)model->element_count, sizeof(*cache->bodies));
        if (cache->bodies == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 NEWTON 引力源缓存失败");
            return error->code;
        }
        cache->capacity = (size_t)model->element_count;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;
        const CcxSection *section;
        const CcxMaterial *material;
        CcxSolidGeometry geometry;
        CcxNewtonBody *body;
        double volume = 0.0;
        double centroid[3] = {0.0, 0.0, 0.0};
        int status;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            continue;
        }
        if (element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 引力源暂不支持 C3D8I 不协调模式实体单元");
            return error->code;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源单元缺少截面：%" PRId64,
                          element->id);
            return error->code;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源单元截面引用了不存在的材料");
            return error->code;
        }
        material = &model->materials[section->material_index];
        if (material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 引力源暂不支持温度相关 *DENSITY：%s",
                          material->name);
            return error->code;
        }
        status = newton_solid_geometry(model, element, displacement,
                                       &geometry, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_solid_volume_centroid(&geometry, &volume, centroid,
                                           error);
        if (status != CCX_OK) {
            return status;
        }
        body = &cache->bodies[cache->count++];
        body->element_index = (ccx_int)i;
        body->centroid[0] = centroid[0];
        body->centroid[1] = centroid[1];
        body->centroid[2] = centroid[2];
        if (material->density_defined && isfinite(material->density) &&
            material->density > 0.0) {
            body->mass = material->density * volume;
        } else {
            body->mass = 0.0;
        }
        if (!isfinite(body->mass)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源单元质量非有限：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}


/*
 * 判断模型是否包含 *DLOAD,NEWTON 载荷记录。
 * model：模型。返回值：包含返回 1，否则返回 0。
 */
int dyn_model_has_newton(const CcxModel *model)
{
    size_t i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].kind == CCX_DLOAD_NEWTON) {
            return 1;
        }
    }
    return 0;
}

/*
 * 在给定整体位移状态下组装全部 NEWTON 单元间引力体力向量。
 * model：模型；system：自由度映射；displacement：长度 6*node_count 的整体
 * 位移向量，NULL 表示零位移（参考构型）；free_vector：输出自由方程载荷向量，
 * 调用方提供长度 system->free_count；global_vector：可选整体自由度载荷输出，
 * 允许为 NULL；error：错误对象。
 * 返回值：成功返回 CCX_OK；引力源/目标几何或加速度无效、内存不足返回
 * 相应错误码。引力源质量与质心按 reference+displacement 的当前构型计算，
 * 目标单元体力按参考构型形函数积分，与旧程序 newton.f 一致。
 */
int dyn_newton_load_vector(const CcxModel *model,
                           const CcxDynamicSystem *system,
                           const double *displacement,
                           double *free_vector, double *global_vector,
                           CcxError *error)
{
    CcxNewtonCache cache;
    size_t i;
    int status = CCX_OK;

    if (model == NULL || system == NULL || free_vector == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "NEWTON 载荷向量参数为空");
        return error->code;
    }
    memset(free_vector, 0,
           (size_t)system->free_count * sizeof(*free_vector));
    if (global_vector != NULL) {
        memset(global_vector, 0,
               (size_t)system->global_dof_count * sizeof(*global_vector));
    }
    if (!dyn_model_has_newton(model)) {
        return CCX_OK;
    }
    memset(&cache, 0, sizeof(cache));
    status = dyn_newton_cache_build(model, displacement, &cache, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxElement *element;
        const CcxElementTypeInfo *info;
        const CcxSection *section;
        const CcxMaterial *material;
        CcxSolidGeometry geometry;
        double local_load[CCX_MAX_ELEMENT_DOFS];
        ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
        int local_count;
        int p;
        int q;

        if (dload->kind != CCX_DLOAD_NEWTON) {
            continue;
        }
        if (dload->element_index < 0 ||
            dload->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 载荷目标单元索引无效");
            status = error->code;
            goto cleanup;
        }
        element = &model->elements[dload->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 || element->type == CCX_ELEMENT_C3D8I ||
            element->section_index < 0 ||
            element->section_index >= model->section_count) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 载荷目标必须为有效三维实体单元");
            status = error->code;
            goto cleanup;
        }
        section = &model->sections[element->section_index];
        if (section->material_index < 0 ||
            section->material_index >= model->material_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 目标单元截面引用了不存在的材料");
            status = error->code;
            goto cleanup;
        }
        material = &model->materials[section->material_index];
        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "NEWTON 目标单元需要材料定义正的 *DENSITY：%s",
                          material->name);
            status = error->code;
            goto cleanup;
        }
        status = newton_solid_geometry(model, element, NULL, &geometry,
                                       error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        local_count = element->node_count * info->dof_per_node;
        status = dyn_newton_local_load(model, &cache, element, &geometry,
                                       material->density, local_load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        for (p = 0; p < local_count; ++p) {
            ccx_int global = global_dof[p];
            double value = local_load[p];

            if (value == 0.0) {
                continue;
            }
            if (global_vector != NULL) {
                global_vector[global] += value;
            }
            if (system->free_index[global] != CCX_INDEX_NONE) {
                free_vector[system->free_index[global]] += value;
            } else if (system->expansions[global].count > 0) {
                for (q = 0; q < system->expansions[global].count; ++q) {
                    free_vector[system->expansions[global].terms[q].index] +=
                        system->expansions[global].terms[q].coefficient *
                        value;
                }
            }
        }
    }

cleanup:
    dyn_newton_cache_free(&cache);
    return status;
}

/*
 * 计算指定目标单元所受的牛顿引力加速度。
 * model：模型；cache：引力源缓存；target_element_index：目标单元数组索引；
 * acceleration：输出加速度向量；error：错误对象。
 * 返回值：成功返回 CCX_OK；目标不在缓存的实体源中、引力源与目标质心
 * 距离为零或非有限、结果非有限返回相应错误码。
 * a = sum_{j != target} G*m_j*(r_j-r_target)/|r_j-r_target|^3；
 * 质量为零的源跳过，目标自身不产生自引力。
 */
int dyn_newton_acceleration(const CcxModel *model,
                            const CcxNewtonCache *cache,
                            ccx_int target_element_index,
                            double acceleration[3], CcxError *error)
{
    const CcxNewtonBody *target = NULL;
    ccx_int i;
    int axis;

    if (model == NULL || cache == NULL || acceleration == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "NEWTON 加速度计算参数为空");
        return error->code;
    }
    for (axis = 0; axis < 3; ++axis) {
        acceleration[axis] = 0.0;
    }
    for (i = 0; i < cache->count; ++i) {
        if (cache->bodies[i].element_index == target_element_index) {
            target = &cache->bodies[i];
            break;
        }
    }
    if (target == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NEWTON 目标单元不是活动的三维实体单元");
        return error->code;
    }
    for (i = 0; i < cache->count; ++i) {
        const CcxNewtonBody *body = &cache->bodies[i];
        double delta[3];
        double distance_squared;
        double factor;

        if (body->element_index == target_element_index) {
            continue;
        }
        if (!(body->mass > 0.0) || !isfinite(body->mass)) {
            continue;
        }
        distance_squared = 0.0;
        for (axis = 0; axis < 3; ++axis) {
            delta[axis] = body->centroid[axis] - target->centroid[axis];
            distance_squared += delta[axis] * delta[axis];
        }
        if (!isfinite(distance_squared) || !(distance_squared > 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力源与目标单元 %" PRId64
                          " 质心重合或距离非有限",
                          model->elements[target_element_index].id);
            return error->code;
        }
        factor = cache->gravity * body->mass /
                 (distance_squared * sqrt(distance_squared));
        if (!isfinite(factor)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力加速度系数非有限");
            return error->code;
        }
        for (axis = 0; axis < 3; ++axis) {
            acceleration[axis] += factor * delta[axis];
        }
    }
    for (axis = 0; axis < 3; ++axis) {
        if (!isfinite(acceleration[axis])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 引力加速度结果非有限");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 计算单个 NEWTON 目标单元的局部等效节点载荷。
 * model：模型；cache：引力源缓存；element：目标单元；geometry：单元几何；
 * density：目标材料密度；local_load：输出局部载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，引力加速度或实体体力组装失败返回相应错误码。
 * 先求目标加速度，再以密度乘加速度作为均匀体力调用实体体力载荷组装。
 */
int dyn_newton_local_load(const CcxModel *model,
                          const CcxNewtonCache *cache,
                          const CcxElement *element,
                          const CcxSolidGeometry *geometry, double density,
                          double *local_load, CcxError *error)
{
    double acceleration[3];
    ccx_int element_index;
    int status;

    if (model == NULL || cache == NULL || element == NULL ||
        geometry == NULL || local_load == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "NEWTON 局部载荷参数无效");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    status = dyn_newton_acceleration(model, cache, element_index,
                                     acceleration, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_solid_body_load(geometry, density, acceleration, local_load,
                               error);
}
