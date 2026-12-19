/*
 * 模型数据：model_gap_conductance 源文件。
 * 保存 *GAP CONDUCTANCE 的压力-导热系数表并在给定压力下插值。
 */

#include "model_internal.h"

/*
 * 向相互作用的间隙导热表追加一个数据点。
 * model：模型；interaction_index：相互作用数组索引；conductance：间隙导热
 * 系数（正有限）；pressure：接触压力（有限）；temperature：数据点温度
 * （有限）。同一温度组内压力必须严格递增；当前实现仅支持单一温度组，
 * 出现不同温度时明确报温度相关表尚未支持。
 * 返回值：成功返回 CCX_OK，参数、重复温度或内存错误返回相应错误码。
 * 成功时修改相互作用的间隙导热温度组及数据点数组。
 */
int ccx_model_add_gap_conductance_point(CcxModel *model,
                                        ccx_int interaction_index,
                                        double conductance, double pressure,
                                        double temperature, CcxError *error)
{
    CcxSurfaceInteraction *interaction;
    CcxGapConductanceGroup *group;
    CcxGapConductancePoint *point;
    int status;

    if (model == NULL || interaction_index < 0 ||
        interaction_index >= model->interaction_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热数据引用了不存在的相互作用");
        return error->code;
    }
    if (!isfinite(conductance) || !(conductance > 0.0) ||
        !isfinite(pressure) || !isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*GAP CONDUCTANCE 导热系数必须为正有限数，压力与温度"
                      "必须为有限数");
        return error->code;
    }
    interaction = &model->interactions[interaction_index];
    if (interaction->gap_conductance_group_count == 0) {
        status = reserve_array(
            (void **)&interaction->gap_conductance_groups,
            &interaction->gap_conductance_group_capacity,
            interaction->gap_conductance_group_count + 1,
            sizeof(*interaction->gap_conductance_groups),
            "间隙导热温度组", error);
        if (status != CCX_OK) {
            return status;
        }
        group = &interaction->gap_conductance_groups[0];
        memset(group, 0, sizeof(*group));
        group->temperature = temperature;
        ++interaction->gap_conductance_group_count;
    } else {
        group = &interaction->gap_conductance_groups[
            interaction->gap_conductance_group_count - 1];
        if (group->temperature != temperature) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "温度相关 *GAP CONDUCTANCE 表尚未支持：同一表仅"
                          "允许一个温度");
            return error->code;
        }
    }
    if (group->count > 0) {
        const CcxGapConductancePoint *previous =
            &group->points[group->count - 1];

        if (!(pressure > previous->pressure + 1.0e-10)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*GAP CONDUCTANCE 压力表必须严格递增");
            return error->code;
        }
    }
    status = reserve_array((void **)&group->points, &group->capacity,
                           group->count + 1, sizeof(*group->points),
                           "间隙导热数据点", error);
    if (status != CCX_OK) {
        return status;
    }
    point = &group->points[group->count++];
    point->pressure = pressure;
    point->conductance = conductance;
    return CCX_OK;
}

/*
 * 在给定接触压力下按 *GAP CONDUCTANCE 压力表线性插值导热系数。
 * interaction：相互作用定义；pressure：接触压力；temperature：平均温度
 * （当前仅单温度组，不参与插值）；error：错误对象。
 * 返回值：导热系数；表缺失、温度组数量非法或数据无效时写入错误并返回 0。
 * 区间外按旧程序 ident 语义保持首点或末点常值。
 */
double ccx_model_eval_gap_conductance(
    const CcxSurfaceInteraction *interaction, double pressure,
    double temperature, CcxError *error)
{
    const CcxGapConductanceGroup *group;
    size_t low;
    size_t high;

    (void)temperature;
    if (interaction == NULL || interaction->gap_conductance_group_count != 1 ||
        interaction->gap_conductance_groups == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "间隙导热表缺失或包含尚未支持的温度数据");
        return 0.0;
    }
    group = &interaction->gap_conductance_groups[0];
    if (group->count == 0 || group->points == NULL || !isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "间隙导热表为空或压力无效");
        return 0.0;
    }
    if (group->count == 1 || pressure <= group->points[0].pressure) {
        return group->points[0].conductance;
    }
    if (pressure >= group->points[group->count - 1].pressure) {
        return group->points[group->count - 1].conductance;
    }
    low = 0;
    high = group->count - 1;
    while (high - low > 1) {
        size_t middle = low + (high - low) / 2;

        if (pressure >= group->points[middle].pressure) {
            low = middle;
        } else {
            high = middle;
        }
    }
    {
        const CcxGapConductancePoint *left = &group->points[low];
        const CcxGapConductancePoint *right = &group->points[high];
        double ratio;

        if (!(right->pressure > left->pressure)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "间隙导热压力表数据顺序无效");
            return 0.0;
        }
        ratio = (pressure - left->pressure) /
                (right->pressure - left->pressure);
        return left->conductance +
               ratio * (right->conductance - left->conductance);
    }
}
