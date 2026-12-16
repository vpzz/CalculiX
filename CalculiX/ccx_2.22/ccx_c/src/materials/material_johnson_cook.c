/*
 * 材料非线性：三维实体小应变 Johnson-Cook 率相关塑性材料更新源文件。
 */

#include "material_nl.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 判断材料是否使用 Johnson-Cook 硬化与率相关塑性模型。
 * material：材料对象。
 * 返回值：已定义 Johnson-Cook *PLASTIC 且硬化类型为 JOHNSON_COOK 返回 1，
 * 否则返回 0。不修改任何状态。
 */
int ccx_material_is_johnson_cook(const CcxMaterial *material)
{
    return material != NULL && material->plastic_defined &&
           material->johnson_cook_defined &&
           material->plastic_hardening ==
               CCX_PLASTIC_HARDENING_JOHNSON_COOK;
}

/*
 * 计算 Johnson-Cook 温度软化因子。
 * material：含 Johnson-Cook 参数的材料；temperature：积分点总温度；
 * factor：输出温度软化因子；error：错误对象。
 * 返回值：成功返回 CCX_OK，温度或结果非有限返回相应错误码。
 * 未给出热参数、Tmelt<=Ttransition 或 T<Ttransition 时因子为 1；否则
 * T<Tmelt 时因子为 1-((T-Ttransition)/(Tmelt-Ttransition))^m，T>=Tmelt 时为 0。
 */
static int material_jc_temperature_factor(const CcxMaterial *material,
                                          double temperature, double *factor,
                                          CcxError *error)
{
    double ratio;

    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 温度必须为有限数：%s", material->name);
        return error->code;
    }
    if (!material->johnson_cook_thermal_defined ||
        material->johnson_cook_tmelt <=
            material->johnson_cook_ttransition ||
        temperature < material->johnson_cook_ttransition) {
        *factor = 1.0;
    } else if (temperature < material->johnson_cook_tmelt) {
        ratio = (temperature - material->johnson_cook_ttransition) /
                (material->johnson_cook_tmelt -
                 material->johnson_cook_ttransition);
        *factor = 1.0 - pow(ratio, material->johnson_cook_m);
    } else {
        *factor = 0.0;
    }
    if (!isfinite(*factor)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 温度因子非有限：%s", material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 在给定等效塑性应变、增量塑性应变和温度因子下求 Johnson-Cook 屈服应力
 * 及其对增量等效塑性应变的总导数（含率项）。
 * material：含 Johnson-Cook 参数与 *RATE DEPENDENT 参数的材料；ep：更新后的
 * 等效塑性应变；dep：本增量等效塑性应变增量；dt：时间增量；factor：温度
 * 软化因子；yield：输出屈服应力；hard：输出 d屈服应力/ddep；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数/时间增量/结果非有限或屈服应力非正返回错误码。
 * ep<=1e-4 时对 xstrain 采用割线线性化 dxstrain=B*delta^(n-1)；
 * epsdot=dep/(dt*epsdot0)，epsdot>=1 用 1+C*ln(epsdot)，否则用
 * 1+C*(epsdot-1)；总导数包含率项对 dep 的导数与 xstrain 对 dep 的导数。
 */
static int material_jc_yield(const CcxMaterial *material, double ep,
                             double dep, double dt, double factor,
                             double *yield, double *hard, CcxError *error)
{
    const double delta = 1.0e-4;
    double epsdot;
    double xstrain;
    double dxstrain;
    double strain_slope;
    double xrate;
    double rate_term;

    if (!(dt > 0.0) || !isfinite(dt)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 需要正的有限时间增量：%s",
                      material->name);
        return error->code;
    }
    if (ep < 0.0) {
        ep = 0.0;
    }
    epsdot = dep / (dt * material->johnson_cook_epsdot0);
    if (!isfinite(epsdot) || epsdot < 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 应变率无效：%s", material->name);
        return error->code;
    }
    if (ep <= delta) {
        dxstrain = material->johnson_cook_b *
                   pow(delta, material->johnson_cook_n - 1.0);
        xstrain = material->johnson_cook_a + ep * dxstrain;
        strain_slope = dxstrain;
    } else {
        dxstrain = material->johnson_cook_b *
                   pow(ep, material->johnson_cook_n - 1.0);
        xstrain = material->johnson_cook_a + dxstrain * ep;
        strain_slope = material->johnson_cook_n * dxstrain;
    }
    if (epsdot >= 1.0) {
        xrate = 1.0 + material->johnson_cook_c * log(epsdot);
        rate_term = xstrain * material->johnson_cook_c /
                    (epsdot * dt * material->johnson_cook_epsdot0);
    } else {
        xrate = 1.0 + material->johnson_cook_c * (epsdot - 1.0);
        rate_term = xstrain * material->johnson_cook_c /
                    (material->johnson_cook_epsdot0 * dt);
    }
    *yield = xstrain * xrate * factor;
    *hard = factor * (rate_term + xrate * strain_slope);
    if (!isfinite(*yield) || !isfinite(*hard) || !(*yield > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 屈服应力必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 执行小应变 J2 Johnson-Cook 率相关塑性材料点更新。
 * material：含各向同性 *ELASTIC、Johnson-Cook *PLASTIC 与 *RATE DEPENDENT 的
 * 材料（若已按温度解析则使用解析副本的弹性常数和总温度）；strain：总应变
 * 工程六分量；old_history：增量开始时的历史变量；time_increment：正的
 * 时间增量；result：输出应力、一致切线、更新后历史和是否塑性流动；error：
 * 错误对象。
 * 返回值：成功返回 CCX_OK，参数、迭代或结果非有限/非正返回相应错误码。
 * 先用弹性试探应力与 Y(ep_old,dep=0,T) 判定弹性；塑性时以带区间保护的
 * Newton 求解 svm-3G*dep-Y(ep_old+dep,dep/dt,T)=0，应力按静水压力加
 * 偏量 flow*Y 更新，塑性应变按工程剪应变约定更新，切线复用 J2 径向回映
 * 一致切线形式（含率相关总硬化导数 hard）。
 */
int ccx_material_johnson_cook_update(const CcxMaterial *material,
                                        const double strain[6],
                                        const CcxMaterialHistory *old_history,
                                        double time_increment,
                                        CcxMaterialPointResult *result,
                                        CcxError *error)
{
    double d_matrix[36];
    double elastic_strain[6];
    double trial_stress[6];
    double deviator[6];
    double flow[6];
    double normal[6];
    double d_normal[6];
    double mean;
    double q_trial;
    double shear_modulus;
    double temperature;
    double factor = 1.0;
    double yield0;
    double hard0;
    double yield = 0.0;
    double hard = 0.0;
    double ep_old;
    double dep;
    double lo;
    double hi;
    double rhs;
    double tolerance;
    double denominator;
    double next;
    double flow_scale;
    double normal_scale;
    double column_sum;
    double base;
    double value;
    double q_new;
    int i;
    int j;
    int k;
    int status;
    int converged = 0;

    if (!(time_increment > 0.0) || !isfinite(time_increment)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 塑性需要正的有限时间增量：%s",
                      material->name);
        return error->code;
    }
    temperature = material->temperature_resolved
                      ? material->resolved_temperature
                      : 0.0;
    status = material_jc_temperature_factor(material, temperature, &factor,
                                            error);
    if (status != CCX_OK) {
        return status;
    }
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
        if (!isfinite(trial_stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 试探应力非有限：%s", material->name);
            return error->code;
        }
    }
    mean = (trial_stress[0] + trial_stress[1] + trial_stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        deviator[i] = trial_stress[i] - mean;
    }
    for (i = 3; i < 6; ++i) {
        deviator[i] = trial_stress[i];
    }
    q_trial = sqrt(1.5 * (deviator[0] * deviator[0] +
                          deviator[1] * deviator[1] +
                          deviator[2] * deviator[2] +
                          2.0 * (deviator[3] * deviator[3] +
                                 deviator[4] * deviator[4] +
                                 deviator[5] * deviator[5])));
    if (!isfinite(q_trial)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 等效应力非有限：%s", material->name);
        return error->code;
    }
    status = material_jc_yield(material, ep_old, 0.0, time_increment, factor,
                               &yield0, &hard0, error);
    if (status != CCX_OK) {
        return status;
    }
    if (q_trial <= yield0) {
        memcpy(result->stress, trial_stress, sizeof(result->stress));
        memcpy(result->tangent, d_matrix, sizeof(result->tangent));
        result->history = *old_history;
        result->history.plastic_strain_rate = 0.0;
        result->plastic = 0;
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    if (!(shear_modulus > 0.0) || !isfinite(shear_modulus)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 剪切模量无效：%s", material->name);
        return error->code;
    }
    lo = 0.0;
    hi = q_trial / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 塑性增量上界无效：%s", material->name);
        return error->code;
    }
    dep = (q_trial - yield0) / (3.0 * shear_modulus + hard0);
    if (!isfinite(dep) || !(dep > lo) || !(dep < hi)) {
        dep = 0.5 * (lo + hi);
    }
    for (k = 0; k < 40; ++k) {
        status = material_jc_yield(material, ep_old + dep, dep,
                                   time_increment, factor, &yield, &hard,
                                   error);
        if (status != CCX_OK) {
            return status;
        }
        rhs = q_trial - 3.0 * shear_modulus * dep - yield;
        tolerance =
            1.0e-10 * fmax(1.0, fmax(fabs(yield), fabs(q_trial)));
        if (fabs(rhs) <= tolerance) {
            converged = 1;
            break;
        }
        if (rhs > 0.0) {
            lo = dep;
        } else {
            hi = dep;
        }
        denominator = 3.0 * shear_modulus + hard;
        if (!(denominator > 0.0) || !isfinite(denominator)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 切线硬化分母无效：%s",
                          material->name);
            return error->code;
        }
        next = dep + rhs / denominator;
        if (!isfinite(next) || !(next > lo) || !(next < hi)) {
            next = 0.5 * (lo + hi);
        }
        if (hi - lo <= 1.0e-15 * fmax(1.0, hi)) {
            dep = 0.5 * (lo + hi);
            status = material_jc_yield(material, ep_old + dep, dep,
                                       time_increment, factor, &yield, &hard,
                                       error);
            if (status != CCX_OK) {
                return status;
            }
            rhs = q_trial - 3.0 * shear_modulus * dep - yield;
            if (fabs(rhs) <= 100.0 * tolerance) {
                converged = 1;
            }
            break;
        }
        dep = next;
        if (!(dep > 0.0) || !isfinite(dep)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 塑性增量非正或非有限：%s",
                          material->name);
            return error->code;
        }
    }
    if (!converged) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 塑性回映超过 40 次迭代未收敛：%s",
                      material->name);
        return error->code;
    }
    if (!(dep > 0.0) || !isfinite(dep)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 塑性增量必须为正的有限数：%s",
                      material->name);
        return error->code;
    }
    status = material_jc_yield(material, ep_old + dep, dep, time_increment,
                               factor, &yield, &hard, error);
    if (status != CCX_OK) {
        return status;
    }
    q_new = q_trial - 3.0 * shear_modulus * dep;
    if (!(q_new > 0.0) || !isfinite(q_new)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 回映后的等效应力无效：%s",
                      material->name);
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        flow[i] = deviator[i] / q_trial;
        result->stress[i] = (i < 3 ? mean : 0.0) + flow[i] * yield;
        if (!isfinite(result->stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 应力更新非有限：%s",
                          material->name);
            return error->code;
        }
    }
    for (i = 0; i < 3; ++i) {
        normal[i] = 1.5 * deviator[i] / q_trial;
    }
    for (i = 3; i < 6; ++i) {
        normal[i] = 3.0 * deviator[i] / q_trial;
    }
    for (i = 0; i < 6; ++i) {
        d_normal[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            d_normal[i] += d_matrix[i * 6 + j] * normal[j];
        }
    }
    flow_scale = 3.0 * shear_modulus * dep / q_trial;
    normal_scale = 2.0 * shear_modulus * dep / q_trial -
                   2.0 * shear_modulus /
                       (3.0 * shear_modulus + hard);
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            column_sum =
                d_matrix[j] + d_matrix[6 + j] + d_matrix[12 + j];
            base = d_matrix[i * 6 + j];
            if (i < 3) {
                base -= flow_scale *
                        (d_matrix[i * 6 + j] - column_sum / 3.0);
                result->tangent[i * 6 + j] =
                    base + normal_scale * normal[i] * d_normal[j];
            } else {
                base -= flow_scale * d_matrix[i * 6 + j];
                result->tangent[i * 6 + j] =
                    base + 0.5 * normal_scale * normal[i] * d_normal[j];
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            value = 0.5 * (result->tangent[i * 6 + j] +
                           result->tangent[j * 6 + i]);
            result->tangent[i * 6 + j] = value;
            result->tangent[j * 6 + i] = value;
        }
        for (j = 0; j < 6; ++j) {
            if (!isfinite(result->tangent[i * 6 + j])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Johnson-Cook 切线包含非有限数：%s",
                              material->name);
                return error->code;
            }
        }
    }
    result->history = *old_history;
    for (i = 0; i < 3; ++i) {
        result->history.plastic_strain[i] =
            old_history->plastic_strain[i] + 1.5 * flow[i] * dep;
    }
    for (i = 3; i < 6; ++i) {
        result->history.plastic_strain[i] =
            old_history->plastic_strain[i] + 3.0 * flow[i] * dep;
    }
    result->history.equivalent_plastic_strain = ep_old + dep;
    result->history.plastic_strain_rate = dep / time_increment;
    result->plastic = 1;
    return CCX_OK;
}

/*
 * 按已提交塑性应变恢复 Johnson-Cook 材料点的弹性应力、切线和历史。
 * material：材料对象；strain：总应变工程六分量；old_history：已提交历史；
 * result：输出应力、弹性切线、历史副本和 plastic=0；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数或结果非有限返回相应错误码。
 * 仅用于非线性静力收敛后的结果重构和初始刚度估算；不进行塑性流动，
 * 也不接受不合法时间增量，因为本函数不使用时间增量。
 */
int ccx_material_johnson_cook_recover(const CcxMaterial *material,
                                      const double strain[6],
                                      const CcxMaterialHistory *old_history,
                                      CcxMaterialPointResult *result,
                                      CcxError *error)
{
    CcxMaterialHistory zero_history;
    const CcxMaterialHistory *history;
    double d_matrix[36];
    double elastic_strain[6];
    int i;
    int j;
    int status;

    if (material == NULL || strain == NULL || result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Johnson-Cook 状态恢复参数为空");
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    history = (old_history != NULL) ? old_history : &zero_history;
    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = strain[i] - history->plastic_strain[i];
    }
    for (i = 0; i < 6; ++i) {
        result->stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            result->stress[i] += d_matrix[i * 6 + j] * elastic_strain[j];
        }
        if (!isfinite(result->stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 状态恢复应力非有限：%s",
                          material->name);
            return error->code;
        }
    }
    memcpy(result->tangent, d_matrix, sizeof(result->tangent));
    result->history = *history;
    result->plastic = 0;
    return CCX_OK;
}
