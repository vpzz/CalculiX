/*
 * 材料非线性：J2 塑性 + Norton 时间硬化蠕变组合黏塑性更新源文件。
 * 按旧程序增量黏塑性一致性方程把总应变分解为弹性与不可压缩黏塑性应变，
 * 在屈服面与 Norton 过应力蠕变律共同约束下隐式求解等效黏塑性应变增量。
 */

#include "material_nl.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 求组合黏塑性材料当前增量使用的 Norton 蠕变增量系数。
 * material：含 *CREEP 的材料（温度相关参数要求已按温度解析）；
 * time_increment：当前时间增量；analysis_time：增量结束时的分析步时间；
 * coefficient：输出等效蠕变增量系数 A*t^m*dt（下限按旧程序取 1e-20*dt）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，温度未解析、*CREEP 参数缺失或系数非有限返回错误码。
 * 时间增量为零或负时 coefficient 置零，用于结果重构等无流动路径。
 */
static int viscoplastic_creep_coefficient(
    const CcxMaterial *material, double time_increment,
    double analysis_time, double *coefficient, CcxError *error)
{
    double creep_a;
    double creep_n;
    double creep_m;
    double time_factor;
    double value;
    int status;

    *coefficient = 0.0;
    if (!(time_increment > 0.0) || !isfinite(time_increment)) {
        return CCX_OK;
    }
    if (material->creep_temperature_dependent) {
        if (!material->temperature_resolved) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关 *CREEP 数据需要先按温度解析材料");
            return error->code;
        }
        status = ccx_material_creep_properties(
            material, material->resolved_temperature, &creep_a, &creep_n,
            &creep_m, error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        creep_a = material->creep_a;
        creep_n = material->creep_n;
        creep_m = material->creep_m;
    }
    (void)creep_n;
    if (!(creep_a > 0.0) || !(creep_n > 0.0) || !(creep_m >= 0.0) ||
        !isfinite(creep_a) || !isfinite(creep_n) || !isfinite(creep_m)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Norton 蠕变参数无效：%s", material->name);
        return error->code;
    }
    if (analysis_time > 0.0) {
        time_factor = pow(analysis_time, creep_m);
    } else {
        time_factor = (creep_m == 0.0) ? 1.0 : 0.0;
    }
    value = creep_a * time_factor;
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Norton 蠕变系数出现非有限数：%s", material->name);
        return error->code;
    }
    if (value < 1.0e-20) {
        value = 1.0e-20;
    }
    *coefficient = value * time_increment;
    if (!isfinite(*coefficient) || !(*coefficient > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Norton 蠕变增量系数无效：%s", material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算组合黏塑性材料在给定等效黏塑性应变增量下的有效过应力残差。
 * material：材料对象；isotropic：非零表示各向同性硬化；ep_old：增量开始
 * 等效塑性应变；q_trial：试探相对等效应力；shear_modulus：剪切模量；
 * h2_old：*PLASTIC 曲线在 ep_old 处取值；h2_zero：*PLASTIC 曲线零应变值；
 * delta：当前等效黏塑性应变增量；residual：输出残差
 * q_trial-3G*delta-硬化项；h2_new：输出更新点 *PLASTIC 曲线值（各向同性
 * 时为屈服应力）；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线求值失败返回相应错误码。
 * 各向同性残差为 q_trial-3G*delta-Y(ep_old+delta)；随动/混合残差为
 * q_trial-3G*delta-(h2(ep_new)-h2(ep_old))-R(ep_new)，其中 KINEMATIC 的
 * 屈服半径取 h2(0)，COMBINED 取 *CYCLIC HARDENING 曲线。
 */
static int viscoplastic_residual(
    const CcxMaterial *material, int isotropic, double ep_old,
    double q_trial, double shear_modulus, double h2_old, double h2_zero,
    double delta, double *residual, double *h2_new, CcxError *error)
{
    double value;
    double slope;
    double radius;
    int status;

    if (isotropic) {
        status = ccx_material_yield_stress(material, ep_old + delta,
                                           &value, &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        *h2_new = value;
        *residual = q_trial - 3.0 * shear_modulus * delta - value;
    } else {
        status = ccx_material_hardening_curve_value(
            material, 0, ep_old + delta, &value, &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        if (material->plastic_hardening == CCX_PLASTIC_HARDENING_COMBINED) {
            double cyclic_value;

            status = ccx_material_hardening_curve_value(
                material, 1, ep_old + delta, &cyclic_value, &slope, error);
            if (status != CCX_OK) {
                return status;
            }
            radius = cyclic_value;
        } else {
            radius = h2_zero;
        }
        *h2_new = value;
        *residual = q_trial - 3.0 * shear_modulus * delta -
                    (value - h2_old) - radius;
    }
    if (!isfinite(*residual)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "黏塑性返回映射残差非有限：%s", material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算单点组合黏塑性应力、历史变量和流动标志（不生成切线）。
 * material：同时定义 *PLASTIC 与 *CREEP 的各向同性线弹性材料；
 * strain：总应变工程六分量；old_history：增量开始历史变量；
 * time_increment：时间增量；analysis_time：增量结束时分析步时间；
 * stress：输出更新应力六分量；new_history：输出更新历史；
 * flowed：输出本次增量是否发生黏塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料参数或迭代失败返回相应错误码。
 * 先由历史总黏塑性应变求弹性试探应力与等效应力，再对等效黏塑性应变增量
 * 求解旧程序一致方程 delta=A*(ttime+time)^m*dt*max(q_eff,0)^n；总黏塑性
 * 应变张量按径向流动方向更新，剪切分量按工程应变保存。PEEQ 按旧程序口径
 * 包含塑性/蠕变组合的等效黏塑性应变，蠕变历史同步记录同一黏塑性应变与
 * 等效应变以便提交/回滚和输出检查。
 */
static int viscoplastic_evaluate(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, double stress[6],
    CcxMaterialHistory *new_history, int *flowed, CcxError *error)
{
    double d_matrix[36];
    double elastic_strain[6];
    double trial_stress[6];
    double deviator[6];
    double relative[6];
    double normal[6];
    double d_normal[6];
    double mean;
    double q_trial;
    double shear_modulus;
    double creep_coefficient;
    double creep_n;
    double ep_old;
    double h2_old = 0.0;
    double h2_zero = 0.0;
    double h2_new;
    double residual0;
    double residual_hi;
    double residual;
    double slope;
    double lo;
    double hi;
    double mid;
    double term;
    double delta;
    double delta_backstress;
    int isotropic;
    int i;
    int j;
    int k;
    int status;

    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    ep_old = old_history->equivalent_plastic_strain;
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = strain[i] - old_history->plastic_strain[i];
    }
    for (i = 0; i < 6; ++i) {
        trial_stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            trial_stress[i] += d_matrix[i * 6 + j] * elastic_strain[j];
        }
    }
    memcpy(stress, trial_stress, sizeof(trial_stress));
    *new_history = *old_history;
    *flowed = 0;
    if (material->plastic_hardening == CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Johnson-Cook 塑性不能与蠕变组合：%s", material->name);
        return error->code;
    }
    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_ISOTROPIC &&
        material->plastic_hardening != CCX_PLASTIC_HARDENING_KINEMATIC &&
        material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "组合黏塑性不支持该塑性硬化类型：%s", material->name);
        return error->code;
    }
    isotropic =
        (material->plastic_hardening == CCX_PLASTIC_HARDENING_ISOTROPIC);
    mean = (trial_stress[0] + trial_stress[1] + trial_stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        deviator[i] = trial_stress[i] - mean;
    }
    for (i = 3; i < 6; ++i) {
        deviator[i] = trial_stress[i];
    }
    for (i = 0; i < 6; ++i) {
        relative[i] = isotropic ? deviator[i]
                                : deviator[i] - old_history->back_stress[i];
    }
    q_trial = sqrt(1.5 * (relative[0] * relative[0] +
                          relative[1] * relative[1] +
                          relative[2] * relative[2] +
                          2.0 * (relative[3] * relative[3] +
                                 relative[4] * relative[4] +
                                 relative[5] * relative[5])));
    if (!isfinite(q_trial)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "组合黏塑性等效应力非有限：%s", material->name);
        return error->code;
    }
    status = viscoplastic_creep_coefficient(
        material, time_increment, analysis_time, &creep_coefficient, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!(creep_coefficient > 0.0) || !(q_trial > 1.0e-30)) {
        return CCX_OK;
    }
    if (material->creep_temperature_dependent) {
        double creep_a_dummy;
        double creep_m_dummy;

        status = ccx_material_creep_properties(
            material, material->resolved_temperature, &creep_a_dummy,
            &creep_n, &creep_m_dummy, error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        creep_n = material->creep_n;
    }
    if (!(creep_n > 0.0) || !isfinite(creep_n)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Norton 应力指数无效：%s", material->name);
        return error->code;
    }
    if (!isotropic) {
        status = ccx_material_hardening_curve_value(
            material, 0, ep_old, &h2_old, &slope, error);
        if (status == CCX_OK) {
            status = ccx_material_hardening_curve_value(
                material, 0, 0.0, &h2_zero, &slope, error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    status = viscoplastic_residual(material, isotropic, ep_old, q_trial,
                                   material->young /
                                       (2.0 * (1.0 + material->poisson)),
                                   h2_old, h2_zero, 0.0, &residual0,
                                   &h2_new, error);
    if (status != CCX_OK) {
        return status;
    }
    if (residual0 <= 1.0e-12 * fmax(1.0, fabs(q_trial))) {
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    hi = q_trial / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "黏塑性一致性参数上界无效：%s", material->name);
        return error->code;
    }
    status = viscoplastic_residual(
        material, isotropic, ep_old, q_trial, shear_modulus, h2_old, h2_zero,
        hi, &residual_hi, &h2_new, error);
    if (status != CCX_OK) {
        return status;
    }
    for (k = 0; k < 64; ++k) {
        term = (residual_hi > 0.0)
                   ? creep_coefficient * pow(residual_hi, creep_n)
                   : 0.0;
        if (residual_hi <= 0.0 || !isfinite(term) || term <= hi) {
            break;
        }
        hi *= 2.0;
        if (!isfinite(hi)) {
            break;
        }
        status = viscoplastic_residual(
            material, isotropic, ep_old, q_trial, shear_modulus, h2_old,
            h2_zero, hi, &residual_hi, &h2_new, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (!isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "黏塑性一致性参数区间无效：%s", material->name);
        return error->code;
    }
    lo = 0.0;
    for (k = 0; k < 140; ++k) {
        mid = 0.5 * (lo + hi);
        status = viscoplastic_residual(
            material, isotropic, ep_old, q_trial, shear_modulus, h2_old,
            h2_zero, mid, &residual, &h2_new, error);
        if (status != CCX_OK) {
            return status;
        }
        if (residual > 0.0) {
            term = creep_coefficient * pow(residual, creep_n);
            if (!isfinite(term)) {
                term = HUGE_VAL;
            }
        } else {
            term = 0.0;
        }
        if (mid - term > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
        if (hi - lo <= 1.0e-15 * fmax(1.0, hi)) {
            break;
        }
    }
    delta = 0.5 * (lo + hi);
    status = viscoplastic_residual(
        material, isotropic, ep_old, q_trial, shear_modulus, h2_old, h2_zero,
        delta, &residual, &h2_new, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!(delta > 0.0) || !isfinite(delta)) {
        return CCX_OK;
    }
    for (i = 0; i < 3; ++i) {
        normal[i] = 1.5 * relative[i] / q_trial;
    }
    for (i = 3; i < 6; ++i) {
        normal[i] = 3.0 * relative[i] / q_trial;
    }
    for (i = 0; i < 6; ++i) {
        d_normal[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            d_normal[i] += d_matrix[i * 6 + j] * normal[j];
        }
        stress[i] = trial_stress[i] - delta * d_normal[i];
        if (!isfinite(stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "组合黏塑性应力更新出现非有限数：%s",
                          material->name);
            return error->code;
        }
    }
    delta_backstress = isotropic ? 0.0 : (h2_new - h2_old);
    for (i = 0; i < 6; ++i) {
        new_history->plastic_strain[i] =
            old_history->plastic_strain[i] + delta * normal[i];
        new_history->creep_strain[i] =
            old_history->creep_strain[i] + delta * normal[i];
        if (!isotropic) {
            new_history->back_stress[i] =
                old_history->back_stress[i] +
                (delta_backstress / q_trial) * relative[i];
        }
    }
    new_history->equivalent_plastic_strain =
        old_history->equivalent_plastic_strain + delta;
    new_history->equivalent_creep_strain =
        old_history->equivalent_creep_strain + delta;
    new_history->plastic_strain_rate =
        (time_increment > 0.0) ? delta / time_increment : 0.0;
    *flowed = 1;
    return CCX_OK;
}

/*
 * 完成组合黏塑性材料点更新并生成一致切线。
 * material：同时定义 *PLASTIC 与 *CREEP 的材料；strain：总应变工程六分量；
 * old_history：增量开始历史；time_increment：时间增量；analysis_time：
 * 增量结束时分析步时间；result：输出应力、切线、试验历史和流动标志；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料参数或迭代失败返回相应错误码。
 * 未发生黏塑性流动时使用线弹性矩阵；反之切线由应力对总应变中心差分并
 * 对称化得到，保证与组合本构更新一致。
 */
int ccx_material_viscoplastic_update(const CcxMaterial *material,
                                     const double strain[6],
                                     const CcxMaterialHistory *old_history,
                                     double time_increment,
                                     double analysis_time,
                                     CcxMaterialPointResult *result,
                                     CcxError *error)
{
    double d_matrix[36];
    double plus_strain[6];
    double minus_strain[6];
    double plus_stress[6];
    double minus_stress[6];
    CcxMaterialHistory plus_history;
    CcxMaterialHistory minus_history;
    int plus_flowed;
    int minus_flowed;
    double scale = 1.0;
    double step;
    double value;
    int i;
    int j;
    int status;

    if (material == NULL || strain == NULL || old_history == NULL ||
        result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "组合黏塑性材料更新参数为空");
        return error->code;
    }
    status = viscoplastic_evaluate(
        material, strain, old_history, time_increment, analysis_time,
        result->stress, &result->history, &result->plastic, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!result->plastic) {
        status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        memcpy(result->tangent, d_matrix, sizeof(result->tangent));
        return CCX_OK;
    }
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(strain[i]));
    }
    step = 1.0e-7 * scale;
    for (j = 0; j < 6; ++j) {
        memcpy(plus_strain, strain, sizeof(plus_strain));
        memcpy(minus_strain, strain, sizeof(minus_strain));
        plus_strain[j] += step;
        minus_strain[j] -= step;
        status = viscoplastic_evaluate(
            material, plus_strain, old_history, time_increment, analysis_time,
            plus_stress, &plus_history, &plus_flowed, error);
        if (status == CCX_OK) {
            status = viscoplastic_evaluate(
                material, minus_strain, old_history, time_increment,
                analysis_time, minus_stress, &minus_history, &minus_flowed,
                error);
        }
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 6; ++i) {
            result->tangent[i * 6 + j] =
                (plus_stress[i] - minus_stress[i]) / (2.0 * step);
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            value = 0.5 * (result->tangent[i * 6 + j] +
                           result->tangent[j * 6 + i]);
            result->tangent[i * 6 + j] = value;
            result->tangent[j * 6 + i] = value;
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (!isfinite(result->tangent[i * 6 + j])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "组合黏塑性材料切线包含非有限数：%s",
                              material->name);
                return error->code;
            }
        }
    }
    return CCX_OK;
}
