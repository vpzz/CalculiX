/*
 * 分布耦合分析请求校验源文件。
 */

#include "analysis_internal.h"

/*
 * 校验分析请求中的温度、初始条件、预载与指定位移覆盖没有作用在
 * 分布耦合参考节点上。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则返回明确错误码。
 */
int analysis_validate_distributing_spec(const CcxModel *model,
                                        const CcxAnalysisSpec *spec,
                                        CcxError *error)
{
    size_t i;

    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, model->nodes[node].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->preload_temperature_count; ++i) {
        ccx_int node = spec->preload_temperatures[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*TEMPERATURE 不能作用于分布耦合参考节点：节点 %"
                          PRId64, model->nodes[node].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->initial_displacement_count; ++i) {
        ccx_int node = spec->initial_displacements[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始位移不能作用于分布耦合参考节点：节点 %" PRId64,
                          model->nodes[node].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->initial_velocity_count; ++i) {
        ccx_int node = spec->initial_velocities[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "初始速度不能作用于分布耦合参考节点：节点 %" PRId64,
                          model->nodes[node].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->preload_load_count; ++i) {
        ccx_int node = spec->preload_loads[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布耦合参考节点上存在未转换的预载集中载荷：节点 %"
                          PRId64, model->nodes[node].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)spec->steady_boundary_override_count; ++i) {
        ccx_int node = spec->steady_boundary_overrides[i].node_index;
        if (ccx_model_find_distributing_coupling_by_ref(model, node) !=
            CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "步内指定位移覆盖不能作用于分布耦合参考节点：节点 %"
                          PRId64, model->nodes[node].id);
            return error->code;
        }
    }
    return CCX_OK;
}
