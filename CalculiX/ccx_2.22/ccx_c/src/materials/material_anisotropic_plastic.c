/*
 * 材料非线性：各向异性/正交各向异性/工程常数线弹性与 J2 塑性组合
 * （三维实体小应变静力）材料点更新源文件。
 * 以各向异性弹性刚度矩阵 D 做弹性预测，按 J2 屈服函数与关联流动
 * 在偏应力空间求解一致性参数，支持各向同性、随动、混合硬化、软化及
 * 温度相关曲线；一致切线由总应变中心差分并对称化得到。
 */

#include "material_nl.h"

#include "material.h"

#include <math.h>
#include <string.h>

#define CCX_AP_DIM 5

/*
 * 各向异性 J2 硬化曲线求值上下文。
 * material：温度已解析的材料对象；ep_old：增量开始时的等效塑性应变；
 * h2_old：*PLASTIC 曲线在 ep_old 处的值（随动/混合硬化使用）；
 * h2_zero：*PLASTIC 曲线在零应变处的屈服应力（随动硬化半径）；
 * isotropic：非零表示 *PLASTIC 各向同性硬化路径。
 */
typedef struct CcxAnisoPlasticHardening {
    const CcxMaterial *material;
    double ep_old;
    double h2_old;
    double h2_zero;
    int isotropic;
} CcxAnisoPlasticHardening;

/*
 * 各向异性 J2 硬化求值结果。
 * target：有效屈服等效应力 R(ep_new)+Δh2（随动/混合）或 Y(ep_new)；
 * slope：target 对等效塑性应变增量的导数；
 * h2_new：*PLASTIC 曲线在更新点处的值（随动/混合背应力更新使用）。
 */
typedef struct CcxAnisoPlasticHardeningEval {
    double target;
    double slope;
    double h2_new;
} CcxAnisoPlasticHardeningEval;

/*
 * 构造偏应力五维正交基到六维张量应力和工程塑性应变方向的变换矩阵。
 * T：输出 6x5 矩阵，偏应力张量六分量（xx,yy,zz,xy,xz,yz）对五维单位
 * 方向 v 的映射，满足 T^T J T = I（J 对剪分量乘 2）；
 * N：输出 6x5 矩阵，工程塑性应变流动方向对 v 的映射；
 * TJ：输出 5x6 矩阵，将六维偏应力张量投影为五维坐标（T^T J）。
 */
static void ap_flow_basis(double T[6][CCX_AP_DIM],
                          double N[6][CCX_AP_DIM],
                          double TJ[CCX_AP_DIM][6])
{
    const double inv_sqrt2 = 1.0 / sqrt(2.0);
    const double inv_sqrt6 = 1.0 / sqrt(6.0);
    const double sqrt_three_half = sqrt(1.5);
    int i;
    int j;

    for (i = 0; i < 6; ++i) {
        for (j = 0; j < CCX_AP_DIM; ++j) {
            T[i][j] = 0.0;
        }
    }
    T[0][0] = inv_sqrt2;
    T[1][0] = -inv_sqrt2;
    T[0][1] = inv_sqrt6;
    T[1][1] = inv_sqrt6;
    T[2][1] = -2.0 * inv_sqrt6;
    T[3][2] = inv_sqrt2;
    T[4][3] = inv_sqrt2;
    T[5][4] = inv_sqrt2;
    for (i = 0; i < 6; ++i) {
        double scale = (i < 3) ? 1.0 : 2.0;

        for (j = 0; j < CCX_AP_DIM; ++j) {
            N[i][j] = sqrt_three_half * scale * T[i][j];
            TJ[j][i] = scale * T[i][j];
        }
    }
}

/*
 * 按硬化类型初始化各向异性塑性求值上下文。
 * material：含 *PLASTIC 的各向异性线弹性材料；ep_old：增量开始时的等效
 * 塑性应变；hard：输出上下文；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线求值失败返回相应错误码。
 */
static int ap_hardening_init(const CcxMaterial *material, double ep_old,
                             CcxAnisoPlasticHardening *hard,
                             CcxError *error)
{
    double slope;
    int status;

    hard->material = material;
    hard->ep_old = ep_old;
    hard->h2_old = 0.0;
    hard->h2_zero = 0.0;
    hard->isotropic =
        (material->plastic_hardening == CCX_PLASTIC_HARDENING_ISOTROPIC);
    if (hard->isotropic) {
        return CCX_OK;
    }
    status = ccx_material_yield_stress(material, ep_old, &hard->h2_old,
                                       &slope, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_material_yield_stress(material, 0.0, &hard->h2_zero,
                                       &slope, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 在给定等效塑性应变增量下求有效屈服应力和斜率。
 * hard：硬化上下文；delta：等效塑性应变增量；eval：输出求值结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线求值或温度解析失败返回相应错误码。
 * 各向同性硬化使用 *PLASTIC 曲线当前值；随动硬化有效目标为
 * h2(0)+h2(ep_old+delta)-h2(ep_old)；混合硬化为
 * *CYCLIC HARDENING(ep_old+delta)+h2(ep_old+delta)-h2(ep_old)。
 */
static int ap_hardening_evaluate(const CcxAnisoPlasticHardening *hard,
                                 double delta,
                                 CcxAnisoPlasticHardeningEval *eval,
                                 CcxError *error)
{
    double value;
    double slope;
    int status;

    if (hard->isotropic) {
        status = ccx_material_yield_stress(hard->material,
                                           hard->ep_old + delta, &value,
                                           &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        eval->target = value;
        eval->slope = slope;
        eval->h2_new = 0.0;
        return CCX_OK;
    }
    status = ccx_material_yield_stress(hard->material,
                                       hard->ep_old + delta, &value, &slope,
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    eval->h2_new = value;
    if (hard->material->plastic_hardening ==
        CCX_PLASTIC_HARDENING_COMBINED) {
        double cyclic;
        double cyclic_slope;

        status = ccx_material_hardening_curve_value(
            hard->material, 1, hard->ep_old + delta, &cyclic,
            &cyclic_slope, error);
        if (status != CCX_OK) {
            return status;
        }
        eval->target = cyclic + (value - hard->h2_old);
        eval->slope = cyclic_slope + slope;
    } else {
        eval->target = hard->h2_zero + (value - hard->h2_old);
        eval->slope = slope;
    }
    return CCX_OK;
}

/*
 * 用 Cholesky 分解求解五维对称正定线性方程组 M*x=rhs。
 * M：5x5 对称正定矩阵；rhs：右端五维向量；x：输出解向量。
 * 返回值：成功返回 1，矩阵非正定或含非有限数返回 0。
 */
static int ap_cholesky_solve(double M[CCX_AP_DIM][CCX_AP_DIM],
                             double rhs[CCX_AP_DIM],
                             double x[CCX_AP_DIM])
{
    double L[CCX_AP_DIM][CCX_AP_DIM];
    double y[CCX_AP_DIM];
    double sum;
    int i;
    int j;
    int k;

    memset(L, 0, sizeof(L));
    for (i = 0; i < CCX_AP_DIM; ++i) {
        for (j = 0; j <= i; ++j) {
            sum = M[i][j];
            for (k = 0; k < j; ++k) {
                sum -= L[i][k] * L[j][k];
            }
            if (i == j) {
                if (!(sum > 0.0) || !isfinite(sum)) {
                    return 0;
                }
                L[i][i] = sqrt(sum);
            } else {
                if (!(L[j][j] > 0.0) || !isfinite(L[j][j])) {
                    return 0;
                }
                L[i][j] = sum / L[j][j];
            }
        }
    }
    for (i = 0; i < CCX_AP_DIM; ++i) {
        sum = rhs[i];
        for (k = 0; k < i; ++k) {
            sum -= L[i][k] * y[k];
        }
        y[i] = sum / L[i][i];
        if (!isfinite(y[i])) {
            return 0;
        }
    }
    for (i = CCX_AP_DIM - 1; i >= 0; --i) {
        sum = y[i];
        for (k = i + 1; k < CCX_AP_DIM; ++k) {
            sum -= L[k][i] * x[k];
        }
        x[i] = sum / L[i][i];
        if (!isfinite(x[i])) {
            return 0;
        }
    }
    return 1;
}

/*
 * 计算给定一致性参数下的方向范数残差 ||M(delta)^(-1) w0||-1。
 * hard：硬化上下文；B：5x5 各向异性弹性矩阵；w0：试探相对偏应力五维
 * 坐标；delta：待求等效塑性应变增量；residual：输出残差；error：错误对象。
 * 返回值：1 表示残差有效；0 表示有效屈服目标非正（不视为数值错误）；
 * -1 表示曲线求值或线性求解失败并已写入 error。
 * 其中 M(delta)=sqrt(2/3)*target(delta)*I + delta*B。
 */
static int ap_try_residual(const CcxAnisoPlasticHardening *hard,
                           double B[CCX_AP_DIM][CCX_AP_DIM],
                           double w0[CCX_AP_DIM], double delta,
                           double *residual, CcxError *error)
{
    CcxAnisoPlasticHardeningEval eval;
    double M[CCX_AP_DIM][CCX_AP_DIM];
    double v[CCX_AP_DIM];
    double seff;
    double norm2 = 0.0;
    int i;
    int j;
    int status;

    status = ap_hardening_evaluate(hard, delta, &eval, error);
    if (status != CCX_OK) {
        return -1;
    }
    if (!(eval.target > 0.0) || !isfinite(eval.target)) {
        return 0;
    }
    seff = sqrt(2.0 / 3.0) * eval.target;
    for (i = 0; i < CCX_AP_DIM; ++i) {
        for (j = 0; j < CCX_AP_DIM; ++j) {
            M[i][j] = delta * B[i][j];
            if (i == j) {
                M[i][j] += seff;
            }
        }
    }
    if (!ap_cholesky_solve(M, w0, v)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性方向线性方程组奇异：%s",
                      hard->material->name);
        return -1;
    }
    for (i = 0; i < CCX_AP_DIM; ++i) {
        norm2 += v[i] * v[i];
    }
    *residual = sqrt(norm2) - 1.0;
    if (!isfinite(*residual)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性一致性残差非有限：%s",
                      hard->material->name);
        return -1;
    }
    return 1;
}

/*
 * 求解各向异性 J2 塑性一致性参数 delta。
 * hard：硬化上下文；B：5x5 各向异性弹性矩阵；w0：试探相对偏应力五维
 * 坐标；rho_norm：w0 的欧氏范数；delta_out：输出一致性参数（等效塑性
 * 应变增量）；error：错误对象。
 * 返回值：成功返回 CCX_OK，残差无有限根或曲线求值失败返回相应错误码。
 * 残差 f(delta)=||M(delta)^(-1) w0||-1 在 delta=0 时为正，通过倍增搜索
 * 定界并在有效屈服目标区间内二分至机器精度。
 */
static int ap_solve_delta(const CcxAnisoPlasticHardening *hard,
                          double B[CCX_AP_DIM][CCX_AP_DIM],
                          double w0[CCX_AP_DIM], double rho_norm,
                          double *delta_out, CcxError *error)
{
    double scale = 0.0;
    double lo = 0.0;
    double hi;
    double mid;
    double residual;
    int found = 0;
    int i;
    int k;
    int result;

    for (i = 0; i < CCX_AP_DIM; ++i) {
        if (B[i][i] > scale) {
            scale = B[i][i];
        }
    }
    if (!(scale > 0.0) || !isfinite(scale)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性切线刚度尺度无效：%s",
                      hard->material->name);
        return error->code;
    }
    hi = 0.5 * rho_norm / scale;
    if (!(hi > 1.0e-16) || !isfinite(hi)) {
        hi = 1.0e-16;
    }
    for (k = 0; k < 200; ++k) {
        result = ap_try_residual(hard, B, w0, hi, &residual, error);
        if (result < 0) {
            return error->code;
        }
        if (result == 0) {
            double shrunk = 0.5 * (lo + hi);

            if (!(shrunk > lo) ||
                hi - lo <= 1.0e-15 * fmax(1.0, hi)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "各向异性塑性有效屈服半径非正，无法定界：%s",
                              hard->material->name);
                return error->code;
            }
            hi = shrunk;
            continue;
        }
        if (residual <= 0.0) {
            found = 1;
            break;
        }
        lo = hi;
        hi *= 2.0;
        if (!isfinite(hi)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性塑性一致性参数上界溢出：%s",
                          hard->material->name);
            return error->code;
        }
    }
    if (!found) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性一致性方程未找到有效区间：%s",
                      hard->material->name);
        return error->code;
    }
    for (k = 0; k < 160; ++k) {
        mid = 0.5 * (lo + hi);
        if (!(mid > lo) || !(mid < hi)) {
            break;
        }
        result = ap_try_residual(hard, B, w0, mid, &residual, error);
        if (result < 0) {
            return error->code;
        }
        if (result == 0) {
            hi = mid;
            continue;
        }
        if (residual > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
        if (hi - lo <= 1.0e-14 * fmax(1.0e-30, fabs(mid))) {
            break;
        }
    }
    *delta_out = 0.5 * (lo + hi);
    result = ap_try_residual(hard, B, w0, *delta_out, &residual, error);
    if (result < 0) {
        return error->code;
    }
    if (result == 0 || fabs(residual) > 1.0e-7) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性一致性方程未收敛：%s",
                      hard->material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算单个材料点的各向异性弹性-J2 塑性更新（不含切线）。
 * material：各向异性线弹性 + *PLASTIC 材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；result：输出应力、试验历史和是否
 * 发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料、曲线或一致性求解失败返回相应错误码。
 * 弹性试探应力按 σ_trial=D:(ε-εp_old) 计算；塑性更新满足
 * w0=[sqrt(2/3)*target(delta)*I+delta*B]v、||v||=1，
 * σ=σ_trial-delta*D*n_eng、Δεp=delta*n_eng、背应力按
 * ΔX=Δh2*sqrt(2/3)*u 更新（u 为偏应力单位方向）。
 */
static int ap_update_core(const CcxMaterial *material,
                          const double strain[6],
                          const CcxMaterialHistory *old_history,
                          CcxMaterialPointResult *result, CcxError *error)
{
    double D[36];
    double elastic_strain[6];
    double trial_stress[6];
    double rho0[6];
    double T[6][CCX_AP_DIM];
    double N[6][CCX_AP_DIM];
    double TJ[CCX_AP_DIM][6];
    double B[CCX_AP_DIM][CCX_AP_DIM];
    double w0[CCX_AP_DIM];
    double v[CCX_AP_DIM];
    double M[CCX_AP_DIM][CCX_AP_DIM];
    double n_eng[6];
    double u_tensor[6];
    double stress[6];
    double rho_norm;
    double mean;
    double q_trial;
    double target0;
    double delta = 0.0;
    double seff;
    double value;
    double hardening_delta;
    CcxAnisoPlasticHardening hard;
    CcxAnisoPlasticHardeningEval eval;
    CcxMaterialHistory new_history;
    int i;
    int j;
    int p;
    int status;

    status = ccx_elastic_solid_matrix(material, 3, 1, D, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = strain[i] - old_history->plastic_strain[i];
    }
    for (i = 0; i < 6; ++i) {
        trial_stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            trial_stress[i] += D[i * 6 + j] * elastic_strain[j];
        }
        if (!isfinite(trial_stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性塑性弹性试探应力非有限：%s",
                          material->name);
            return error->code;
        }
    }
    mean = (trial_stress[0] + trial_stress[1] + trial_stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        rho0[i] = trial_stress[i] - mean - old_history->back_stress[i];
    }
    for (i = 3; i < 6; ++i) {
        rho0[i] = trial_stress[i] - old_history->back_stress[i];
    }
    ap_flow_basis(T, N, TJ);
    for (p = 0; p < CCX_AP_DIM; ++p) {
        w0[p] = 0.0;
        for (i = 0; i < 6; ++i) {
            w0[p] += TJ[p][i] * rho0[i];
        }
    }
    rho_norm = sqrt(w0[0] * w0[0] + w0[1] * w0[1] +
                    w0[2] * w0[2] + w0[3] * w0[3] +
                    w0[4] * w0[4]);
    q_trial = sqrt(1.5) * rho_norm;
    status = ap_hardening_init(material,
                               old_history->equivalent_plastic_strain,
                               &hard, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ap_hardening_evaluate(&hard, 0.0, &eval, error);
    if (status != CCX_OK) {
        return status;
    }
    target0 = eval.target;
    result->plastic = 0;
    result->history = *old_history;
    if (!(q_trial >
          target0 + 1.0e-12 * fmax(1.0, fabs(target0)))) {
        memcpy(result->stress, trial_stress, sizeof(trial_stress));
        memcpy(result->tangent, D, sizeof(result->tangent));
        return CCX_OK;
    }
    if (!(target0 > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性初始屈服应力非正：%s",
                      material->name);
        return error->code;
    }
    for (p = 0; p < CCX_AP_DIM; ++p) {
        for (i = 0; i < 6; ++i) {
            double sum = 0.0;

            for (j = 0; j < 6; ++j) {
                sum += D[i * 6 + j] * N[j][p];
            }
            u_tensor[i] = sum;
        }
        for (j = 0; j < CCX_AP_DIM; ++j) {
            double sum = 0.0;

            for (i = 0; i < 6; ++i) {
                sum += TJ[j][i] * u_tensor[i];
            }
            B[j][p] = sum;
        }
    }
    for (i = 0; i < CCX_AP_DIM; ++i) {
        for (j = i + 1; j < CCX_AP_DIM; ++j) {
            double average = 0.5 * (B[i][j] + B[j][i]);

            B[i][j] = average;
            B[j][i] = average;
        }
        if (!(B[i][i] > 0.0) || !isfinite(B[i][i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性塑性有效刚度非正：%s", material->name);
            return error->code;
        }
    }
    status = ap_solve_delta(&hard, B, w0, rho_norm, &delta, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ap_hardening_evaluate(&hard, delta, &eval, error);
    if (status != CCX_OK) {
        return status;
    }
    seff = sqrt(2.0 / 3.0) * eval.target;
    for (i = 0; i < CCX_AP_DIM; ++i) {
        for (j = 0; j < CCX_AP_DIM; ++j) {
            M[i][j] = delta * B[i][j];
            if (i == j) {
                M[i][j] += seff;
            }
        }
    }
    if (!ap_cholesky_solve(M, w0, v)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性更新方向求解失败：%s",
                      material->name);
        return error->code;
    }
    for (i = 0; i < 6; ++i) {
        n_eng[i] = 0.0;
        for (p = 0; p < CCX_AP_DIM; ++p) {
            n_eng[i] += N[i][p] * v[p];
        }
        u_tensor[i] = 0.0;
        for (p = 0; p < CCX_AP_DIM; ++p) {
            u_tensor[i] += T[i][p] * v[p];
        }
    }
    for (i = 0; i < 6; ++i) {
        value = 0.0;
        for (j = 0; j < 6; ++j) {
            value += D[i * 6 + j] * n_eng[j];
        }
        stress[i] = trial_stress[i] - delta * value;
        if (!isfinite(stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "各向异性塑性应力更新出现非有限数：%s",
                          material->name);
            return error->code;
        }
    }
    new_history = *old_history;
    for (i = 0; i < 6; ++i) {
        new_history.plastic_strain[i] =
            old_history->plastic_strain[i] + delta * n_eng[i];
    }
    new_history.equivalent_plastic_strain =
        old_history->equivalent_plastic_strain + delta;
    if (!hard.isotropic) {
        hardening_delta = eval.h2_new - hard.h2_old;
        for (i = 0; i < 6; ++i) {
            new_history.back_stress[i] =
                old_history->back_stress[i] +
                hardening_delta * sqrt(2.0 / 3.0) * u_tensor[i];
        }
    }
    memcpy(result->stress, stress, sizeof(stress));
    result->history = new_history;
    result->plastic = 1;
    return CCX_OK;
}

/*
 * 完成各向异性弹性-J2 塑性材料点更新并生成一致切线。
 * material：各向异性线弹性 + *PLASTIC 材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；result：输出应力、一致切线、试验
 * 历史及是否发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料更新或切线求值失败返回相应错误码。
 * 弹性状态直接返回各向异性线弹性矩阵；塑性状态切线由应力对总应变
 * 中心差分并对称化得到，保证与材料更新一致。
 */
int ccx_material_anisotropic_plastic_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, CcxMaterialPointResult *result,
    CcxError *error)
{
    double plus_strain[6];
    double minus_strain[6];
    double plus_stress[6];
    double minus_stress[6];
    CcxMaterialPointResult plus_result;
    CcxMaterialPointResult minus_result;
    double scale = 1.0;
    double step;
    double value;
    int i;
    int j;
    int status;

    if (material == NULL || strain == NULL || old_history == NULL ||
        result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "各向异性塑性材料更新参数为空");
        return error->code;
    }
    status = ap_update_core(material, strain, old_history, result, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!result->plastic) {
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
        status = ap_update_core(material, plus_strain, old_history,
                                &plus_result, error);
        if (status == CCX_OK) {
            status = ap_update_core(material, minus_strain, old_history,
                                    &minus_result, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        memcpy(plus_stress, plus_result.stress, sizeof(plus_stress));
        memcpy(minus_stress, minus_result.stress, sizeof(minus_stress));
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
                              "各向异性塑性材料切线包含非有限数：%s",
                              material->name);
                return error->code;
            }
        }
    }
    return CCX_OK;
}
