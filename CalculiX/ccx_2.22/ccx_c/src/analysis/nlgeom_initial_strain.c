/*
 * 几何非线性静力分析：跨分析步应力-free 初始应变映射源文件。
 * 支持模型变更重新激活单元时按当前构型计算并保存各积分点 Green-Lagrange
 * 初始应变，使激活瞬间应力为零；后续增量在扣除该初始应变后产生应力。
 */

#include "nlgeom_internal.h"

/*
 * 为模型全部单元建立初始应变映射并分配零初始应变数组。
 * model：模型；map：待初始化的映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int nl_initial_strain_map_init(const CcxModel *model,
                               NlInitialStrainMap *map, CcxError *error)
{
    ccx_int total = 0;
    ccx_int i;

    if (model == NULL || map == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "初始应变映射初始化参数为空");
        return error->code;
    }
    memset(map, 0, sizeof(*map));
    map->model = model;
    map->element_count = model->element_count;
    map->offsets = (ccx_int *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*map->offsets));
    map->counts = (int *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*map->counts));
    if (map->offsets == NULL || map->counts == NULL) {
        nl_initial_strain_map_free(map);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配初始应变映射索引失败");
        return error->code;
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);
        int count = 0;

        if (info != NULL && info->category == CCX_CATEGORY_SOLID) {
            const CcxQuadratureRule *rule =
                ccx_solid_quadrature(model->elements[i].type);

            count = (rule != NULL) ? rule->point_count : 0;
        }
        map->offsets[i] = total;
        map->counts[i] = count;
        total += count;
    }
    map->total_points = total;
    map->values = (double *)calloc(
        (total > 0 ? (size_t)total : 1) * 6, sizeof(*map->values));
    if (map->values == NULL) {
        nl_initial_strain_map_free(map);
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配初始应变映射数组失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 释放初始应变映射拥有的索引与数值数组并清零。
 * map：待释放的映射，允许为 NULL。
 */
void nl_initial_strain_map_free(NlInitialStrainMap *map)
{
    if (map == NULL) {
        return;
    }
    free(map->offsets);
    free(map->counts);
    free(map->values);
    memset(map, 0, sizeof(*map));
}

/*
 * 把映射中当前活动单元的初始应变复制到求解工作区积分点数组。
 * workspace：求解工作区；map：初始应变映射。
 * 返回值：无。函数只修改工作区已分配数组。
 */
void nl_initial_strain_sync_workspace(CcxNlWorkspace *workspace,
                                      const NlInitialStrainMap *map)
{
    ccx_int i;

    if (workspace == NULL || map == NULL || workspace->initial_strain == NULL ||
        workspace->elements == NULL) {
        return;
    }
    for (i = 0; i < workspace->element_count; ++i) {
        CcxNlElementCache *cache = &workspace->elements[i];
        int count = (int)map->counts[i];
        size_t bytes;

        if (cache->info == NULL ||
            cache->info->category != CCX_CATEGORY_SOLID ||
            cache->integration_point_count <= 0 || count <= 0 ||
            cache->state_offset < 0) {
            continue;
        }
        if (count != cache->integration_point_count) {
            count = cache->integration_point_count;
        }
        bytes = (size_t)count * 6 * sizeof(double);
        memcpy(workspace->initial_strain +
                   (size_t)cache->state_offset * 6,
               map->values + (size_t)map->offsets[i] * 6, bytes);
    }
}

/*
 * 按当前分析步元素模型变更更新初始应变映射与工作区：应力-free ADD 按
 * 当前总位移计算当前 Green-Lagrange 应变并保存为初始应变，
 * ADD=WITH STRAIN 清除该单元原有初始应变。
 * workspace：已按当前步模型初始化的求解工作区；map：跨步初始应变映射；
 * prev_u：本步起始整体位移向量，长度 6*node_count；changes：本步元素
 * 模型变更数组；change_count：变更数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元类型不支持或应变求值失败返回相应错误码。
 */
int nl_initial_strain_apply_changes(CcxNlWorkspace *workspace,
                                    NlInitialStrainMap *map,
                                    const double *prev_u,
                                    const CcxElementChange *changes,
                                    ccx_int change_count,
                                    CcxError *error)
{
    ccx_int i;

    if (workspace == NULL || map == NULL ||
        (change_count > 0 && changes == NULL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "初始应变模型变更应用参数为空");
        return error->code;
    }
    for (i = 0; i < change_count; ++i) {
        ccx_int element_index = changes[i].element_index;
        CcxNlElementCache *cache;
        int count;
        double *map_slice;
        double *workspace_slice;

        if (element_index < 0 ||
            element_index >= workspace->element_count ||
            element_index >= map->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "初始应变模型变更单元索引无效");
            return error->code;
        }
        if (changes[i].action != CCX_ELEMENT_CHANGE_ADD &&
            changes[i].action != CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN &&
            changes[i].action != CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL) {
            continue;
        }
        cache = &workspace->elements[element_index];
        if (cache->info == NULL ||
            cache->info->category != CCX_CATEGORY_SOLID ||
            cache->integration_point_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始应变仅支持三维实体单元");
            return error->code;
        }
        count = cache->integration_point_count;
        if (map->counts[element_index] != count || cache->state_offset < 0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "初始应变积分点数量与单元类型不一致");
            return error->code;
        }
        map_slice = map->values + (size_t)map->offsets[element_index] * 6;
        workspace_slice = workspace->initial_strain +
                          (size_t)cache->state_offset * 6;
        if (changes[i].action == CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN) {
            memset(map_slice, 0, (size_t)count * 6 * sizeof(double));
            memset(workspace_slice, 0, (size_t)count * 6 * sizeof(double));
            continue;
        }
        {
            ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
            double local_u[CCX_MAX_ELEMENT_DOFS];
            double *computed;
            int point_count = 0;
            int a;
            int status;

            nl_element_global_dofs(cache->element, global_dof);
            for (a = 0; a < cache->local_dof_count; ++a) {
                local_u[a] = prev_u[global_dof[a]];
            }
            computed = (double *)calloc((size_t)count * 6,
                                        sizeof(*computed));
            if (computed == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配应力-free 激活初始应变失败");
                return error->code;
            }
            status = nl_solid_green_strain(cache, local_u, computed,
                                           &point_count, error);
            if (status != CCX_OK || point_count != count) {
                free(computed);
                if (status == CCX_OK) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "应力-free 激活应变的积分点数量不一致");
                }
                return error->code;
            }
            memcpy(map_slice, computed,
                   (size_t)count * 6 * sizeof(double));
            memcpy(workspace_slice, computed,
                   (size_t)count * 6 * sizeof(double));
            free(computed);
        }
    }
    return CCX_OK;
}
