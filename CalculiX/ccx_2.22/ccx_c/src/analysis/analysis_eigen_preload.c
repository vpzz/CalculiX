/*
 * 模态分析中的 NLGEOM 预载切线刚度计算辅助。
 * 该模块复用几何非线性单元内力/切线接口，在预载静力位移处计算
 * 材料与几何（预载）切线刚度，供预载后特征值求解装配使用。
 */

#include "analysis_internal.h"
#include "nlgeom_internal.h"

/*
 * 在 NLGEOM 静力预载位移处计算指定单元的整体坐标切线刚度矩阵。
 * model：已解析模型；element_index：单元在模型中的数组索引；spec：分析请求，
 * 提供预载步时间；pre_result：第一步 NLGEOM 静力结果，提供节点位移与转角；
 * temperature_total：长度 model->node_count 的节点总温度数组，传 NULL 表示
 * 使用节点初始温度；stiffness：输出 dof_count*dof_count 行主序切线矩阵，
 * 调用方需按单元自由度数量分配；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元缓存、温度材料或切线计算失败返回相应错误码。
 * 本函数只读取模型、预载结果和温度场，不修改材料历史或模型数据；对梁壳数值
 * 切线启用对称化，保证特征值求解使用对称切线矩阵。
 */
int ccx_eigen_preload_nlgeom_tangent(const CcxModel *model,
                                     ccx_int element_index,
                                     const CcxAnalysisSpec *spec,
                                     const CcxStaticResult *pre_result,
                                     const double *temperature_total,
                                     double *stiffness, CcxError *error)
{
    CcxNlElementCache cache;
    double local_u[CCX_MAX_ELEMENT_DOFS];
    double local_f[CCX_MAX_ELEMENT_DOFS];
    double local_k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double local_change[CCX_MAX_ELEMENT_NODES];
    double local_total[CCX_MAX_ELEMENT_NODES];
    double step_time = (spec != NULL) ? spec->preload_print.step_time : 0.0;
    const CcxElement *element;
    const CcxElementTypeInfo *info;
    int dof_count;
    int dof_per_node;
    int node_count;
    int a;
    int d;
    int status;

    if (model == NULL || stiffness == NULL || element_index < 0 ||
        (size_t)element_index >= (size_t)model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NLGEOM 预载切线单元索引或输入无效");
        return error->code;
    }
    element = &model->elements[element_index];
    status = nl_build_element_cache(model, element_index, &cache, error);
    if (status != CCX_OK) {
        return status;
    }
    cache.small_strain = 0;
    cache.symmetrize_tangent = 1;
    info = cache.info;
    if (info == NULL) {
        free(cache.local_stiffness);
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NLGEOM 预载切线单元类型无效：%" PRId64,
                      element->id);
        return error->code;
    }
    if (info->category == CCX_CATEGORY_TRUSS ||
        info->category == CCX_CATEGORY_BEAM ||
        info->category == CCX_CATEGORY_SHELL ||
        info->category == CCX_CATEGORY_MEMBRANE) {
        status = nl_update_element_temperature_material(
            &cache, temperature_total, error);
        if (status != CCX_OK) {
            free(cache.local_stiffness);
            return status;
        }
    }
    node_count = cache.node_count;
    dof_per_node = info->dof_per_node;
    dof_count = cache.local_dof_count;
    if (node_count <= 0 || node_count > CCX_MAX_ELEMENT_NODES ||
        dof_count <= 0 || dof_count > CCX_MAX_ELEMENT_DOFS) {
        free(cache.local_stiffness);
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NLGEOM 预载切线单元自由度无效：%" PRId64,
                      element->id);
        return error->code;
    }
    memset(local_u, 0, (size_t)dof_count * sizeof(*local_u));
    memset(local_f, 0, (size_t)dof_count * sizeof(*local_f));
    memset(local_k, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*local_k));
    for (a = 0; a < node_count; ++a) {
        ccx_int node_index = element->node_index[a];
        double initial_temperature;
        double total_temperature;

        if (node_index < 0 || (size_t)node_index >= (size_t)model->node_count) {
            free(cache.local_stiffness);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NLGEOM 预载切线引用了无效节点：%" PRId64,
                          element->id);
            return error->code;
        }
        initial_temperature =
            model->nodes[node_index].initial_temperature;
        total_temperature = (temperature_total != NULL)
                                ? temperature_total[node_index]
                                : initial_temperature;
        local_total[a] = total_temperature;
        local_change[a] = total_temperature - initial_temperature;
        for (d = 0; d < dof_per_node && d < 6; ++d) {
            double value = 0.0;
            size_t offset = (size_t)node_index * 3;

            if (d < 3) {
                if (pre_result != NULL &&
                    pre_result->displacements != NULL) {
                    value = pre_result->displacements[offset + (size_t)d];
                }
            } else if (pre_result != NULL &&
                       pre_result->rotations != NULL) {
                value = pre_result->rotations[offset + (size_t)(d - 3)];
            }
            local_u[a * dof_per_node + d] = value;
        }
    }
    status = nl_element_internal(&cache, local_u, local_f, local_k, NULL,
                                 NULL, local_change, local_total, 0.0,
                                 step_time, error);
    free(cache.local_stiffness);
    if (status != CCX_OK) {
        return status;
    }
    memcpy(stiffness, local_k,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    return CCX_OK;
}
