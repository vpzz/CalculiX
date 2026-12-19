/*
 * 分析求解准备：按分析步构造接触相互作用参数副本源文件。
 * 在解析得到的模型相互作用基础上，按分析步顺序重放跨步
 * *CHANGE SURFACE BEHAVIOR 与 *CHANGE FRICTION 记录，得到当前分析步及
 * 后续分析步生效的相互作用参数；不修改模型原始定义。
 */

#include "analysis.h"
#include <stdlib.h>
#include <string.h>

/*
 * 深拷贝一个相互作用记录的压力-过盈表格点数组。
 * source：源相互作用；target：已浅拷贝字段的目标相互作用；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int contact_interaction_copy_tabular(
    const CcxSurfaceInteraction *source, CcxSurfaceInteraction *target,
    CcxError *error)
{
    target->tabular_points = NULL;
    target->tabular_capacity = 0;
    if (source->tabular_count <= 0) {
        target->tabular_count = 0;
        return CCX_OK;
    }
    if (source->tabular_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触相互作用表格点数组为空");
        return error->code;
    }
    target->tabular_points = (CcxContactTabularPoint *)malloc(
        (size_t)source->tabular_count * sizeof(*target->tabular_points));
    if (target->tabular_points == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配接触相互作用表格点副本失败");
        return error->code;
    }
    memcpy(target->tabular_points, source->tabular_points,
           (size_t)source->tabular_count * sizeof(*target->tabular_points));
    target->tabular_count = source->tabular_count;
    target->tabular_capacity = (size_t)source->tabular_count;
    return CCX_OK;
}

/*
 * 释放按分析步构造的相互作用数组及各自表格点。
 * interactions：相互作用数组，允许为 NULL；interaction_count：数组长度。
 */
void ccx_analysis_free_step_interactions(
    CcxSurfaceInteraction *interactions, ccx_int interaction_count)
{
    ccx_int i;

    if (interactions == NULL) {
        return;
    }
    for (i = 0; i < interaction_count; ++i) {
        free(interactions[i].tabular_points);
    }
    free(interactions);
}

/*
 * 按指定分析步构造相互作用参数副本：先深拷贝模型初始相互作用，再按顺序
 * 应用 step_number 不大于当前步的接触行为/摩擦变更记录。
 * model：模型；spec：分析请求；step_number：1 基分析步号；
 * interactions：输出相互作用数组地址，由调用方用
 * ccx_analysis_free_step_interactions 释放；interaction_count：输出数组长度；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足或变更记录无效返回相应错误码。
 */
int ccx_analysis_build_step_interactions(
    const CcxModel *model, const CcxAnalysisSpec *spec, int step_number,
    CcxSurfaceInteraction **interactions, ccx_int *interaction_count,
    CcxError *error)
{
    CcxSurfaceInteraction *copy = NULL;
    ccx_int i;
    int status;

    if (model == NULL || spec == NULL || interactions == NULL ||
        interaction_count == NULL || error == NULL || step_number < 1) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "构造分析步相互作用参数参数无效");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    *interactions = NULL;
    *interaction_count = 0;
    if (model->interaction_count > 0) {
        copy = (CcxSurfaceInteraction *)calloc(
            (size_t)model->interaction_count, sizeof(*copy));
        if (copy == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配分析步相互作用数组失败");
            return error->code;
        }
        for (i = 0; i < model->interaction_count; ++i) {
            copy[i] = model->interactions[i];
            status = contact_interaction_copy_tabular(
                &model->interactions[i], &copy[i], error);
            if (status != CCX_OK) {
                ccx_analysis_free_step_interactions(copy,
                                                    model->interaction_count);
                return status;
            }
        }
    }
    for (i = 0; i < spec->contact_behavior_change_count; ++i) {
        const CcxContactBehaviorChange *change =
            &spec->contact_behavior_changes[i];
        CcxSurfaceInteraction *target;

        if (change->step_number > step_number) {
            continue;
        }
        if (change->interaction_index < 0 ||
            change->interaction_index >= model->interaction_count ||
            copy == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触行为变更引用了不存在的相互作用索引");
            ccx_analysis_free_step_interactions(copy,
                                                model->interaction_count);
            return error->code;
        }
        target = &copy[change->interaction_index];
        if (change->kind == CCX_CONTACT_CHANGE_BEHAVIOR) {
            free(target->tabular_points);
            target->tabular_points = NULL;
            target->tabular_count = 0;
            target->tabular_capacity = 0;
            target->behavior_defined = change->behavior_defined;
            target->behavior_linear = change->behavior_linear;
            target->behavior_hard = change->behavior_hard;
            target->behavior_exponential = change->behavior_exponential;
            target->behavior_tied = change->behavior_tied;
            target->behavior_tabular = change->behavior_tabular;
            target->normal_stiffness = change->normal_stiffness;
            target->linear_tension = change->linear_tension;
            target->linear_c0 = change->linear_c0;
            target->linear_extended = change->linear_extended;
            target->exponential_c0 = change->exponential_c0;
            target->exponential_p0 = change->exponential_p0;
            if (change->tabular_count > 0) {
                if (change->tabular_points == NULL) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "接触行为变更表格点数组为空");
                    ccx_analysis_free_step_interactions(
                        copy, model->interaction_count);
                    return error->code;
                }
                target->tabular_points = (CcxContactTabularPoint *)malloc(
                    (size_t)change->tabular_count *
                    sizeof(*target->tabular_points));
                if (target->tabular_points == NULL) {
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配接触行为变更表格点单元格失败");
                    ccx_analysis_free_step_interactions(
                        copy, model->interaction_count);
                    return error->code;
                }
                memcpy(target->tabular_points, change->tabular_points,
                       (size_t)change->tabular_count *
                           sizeof(*target->tabular_points));
                target->tabular_count = change->tabular_count;
                target->tabular_capacity = (size_t)change->tabular_count;
            }
        } else if (change->kind == CCX_CONTACT_CHANGE_FRICTION) {
            target->friction_defined = change->friction_defined;
            target->friction_coefficient = change->friction_coefficient;
            target->friction_stiffness = change->friction_stiffness;
        } else {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触行为变更类型无效");
            ccx_analysis_free_step_interactions(copy,
                                                model->interaction_count);
            return error->code;
        }
    }
    *interactions = copy;
    *interaction_count = model->interaction_count;
    return CCX_OK;
}
