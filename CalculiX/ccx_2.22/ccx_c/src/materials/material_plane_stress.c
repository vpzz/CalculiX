/*
 * 材料非线性：平面应力小应变 J2、Norton 蠕变与 Johnson-Cook 材料更新源文件。
 */

#include "material_nl.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 在给定机械面外应变下计算平面应力材料点的三维应力、切线和历史。
 * material：材料对象；in_plane_strain：机械平面内应变，顺序为 xx、yy、工程
 * 剪应变 xy；out_of_plane_strain：机械面外正应变 zz；old_history：增量开始时
 * 的历史变量；time_increment：时间增量；analysis_time：增量结束时的分析步
 * 时间；result：输出完整材料点结果（6x6 切线）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料更新失败返回相应错误码。
 * 面外剪切应变固定为零，材料更新返回完整六分量应力与切线，供外层标量求解
 * 使用。Johnson-Cook 材料在时间增量为零时仅按已提交历史做弹性状态恢复，
 * 用于初始刚度估算和收敛后结果重构；正时间增量走完整率相关塑性更新。
 */
static int material_plane_stress_evaluate(
    const CcxMaterial *material, const double in_plane_strain[3],
    double out_of_plane_strain, const CcxMaterialHistory *old_history,
    double time_increment, double analysis_time,
    CcxMaterialPointResult *result, CcxError *error)
{
    double strain[6];

    memset(strain, 0, sizeof(strain));
    strain[0] = in_plane_strain[0];
    strain[1] = in_plane_strain[1];
    strain[2] = out_of_plane_strain;
    strain[3] = in_plane_strain[2];
    if (ccx_material_is_johnson_cook(material) && time_increment == 0.0) {
        return ccx_material_johnson_cook_recover(
            material, strain, old_history, result, error);
    }
    return ccx_material_solid_update_step(material, strain, old_history,
                                          time_increment, analysis_time,
                                          result, error);
}

/*
 * 求解满足面外正应力为零的机械面外应变。
 * material：材料对象；in_plane_strain：机械平面内应变；old_history：增量开始
 * 时的历史变量；time_increment、analysis_time：时间增量与分析步时间；
 * initial_guess：面外应变初值；out_of_plane_strain：输出求解得到的机械面外
 * 应变；result：输出根处完整材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料更新失败或区间内无根返回相应错误码。
 * 先以切线的 zz-zz 分量做带步长限制的 Newton 迭代，若迭代失败则在对称区间
 * 上寻找符号变化并用二分法收敛；全程不修改已提交历史。
 */
static int material_plane_stress_root(
    const CcxMaterial *material, const double in_plane_strain[3],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, double initial_guess,
    double *out_of_plane_strain, CcxMaterialPointResult *result,
    CcxError *error)
{
    CcxMaterialPointResult candidate;
    double scale = 1.0;
    double tolerance;
    double derivative;
    double delta;
    double bound;
    double lo;
    double hi;
    double f_lo;
    double f_hi;
    double tolerance_factor;
    double f_mid;
    double mid;
    int i;
    int status;

    for (i = 0; i < 3; ++i) {
        scale = fmax(scale, fabs(in_plane_strain[i]));
    }
    tolerance_factor =
        ccx_material_is_johnson_cook(material) ? 1.0e-9 : 1.0e-15;
    *out_of_plane_strain = initial_guess;
    for (i = 0; i < 50; ++i) {
        status = material_plane_stress_evaluate(
            material, in_plane_strain, *out_of_plane_strain, old_history,
            time_increment, analysis_time, &candidate, error);
        if (status != CCX_OK) {
            return status;
        }
        tolerance = tolerance_factor *
                    fmax(1.0, fmax(fabs(candidate.stress[0]),
                                   fabs(candidate.stress[1])));
        if (fabs(candidate.stress[2]) <= tolerance) {
            *result = candidate;
            return CCX_OK;
        }
        derivative = candidate.tangent[2 * 6 + 2];
        if (!isfinite(derivative) ||
            !(fabs(derivative) > 1.0e-12 * fmax(1.0, material->young))) {
            break;
        }
        delta = candidate.stress[2] / derivative;
        if (fabs(delta) > 0.5 * (1.0 + scale)) {
            delta = copysign(0.5 * (1.0 + scale), delta);
        }
        if (delta == 0.0 || *out_of_plane_strain - delta ==
                                 *out_of_plane_strain) {
            *result = candidate;
            return CCX_OK;
        }
        *out_of_plane_strain -= delta;
        if (!isfinite(*out_of_plane_strain)) {
            break;
        }
    }
    bound = 2.0 * (1.0 + scale);
    for (i = 0; i < 40; ++i) {
        status = material_plane_stress_evaluate(
            material, in_plane_strain, -bound, old_history, time_increment,
            analysis_time, &candidate, error);
        if (status != CCX_OK) {
            return status;
        }
        f_lo = candidate.stress[2];
        status = material_plane_stress_evaluate(
            material, in_plane_strain, bound, old_history, time_increment,
            analysis_time, &candidate, error);
        if (status != CCX_OK) {
            return status;
        }
        f_hi = candidate.stress[2];
        if ((f_lo > 0.0) != (f_hi > 0.0) || f_lo == 0.0 || f_hi == 0.0) {
            break;
        }
        bound *= 2.0;
        if (!isfinite(bound)) {
            break;
        }
    }
    if (!isfinite(bound) ||
        ((f_lo > 0.0) == (f_hi > 0.0) && f_lo != 0.0 && f_hi != 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力面外应变求解未找到符号区间：%s",
                      material->name);
        return error->code;
    }
    lo = -bound;
    hi = bound;
    for (i = 0; i < 200; ++i) {
        mid = 0.5 * (lo + hi);
        status = material_plane_stress_evaluate(
            material, in_plane_strain, mid, old_history, time_increment,
            analysis_time, &candidate, error);
        if (status != CCX_OK) {
            return status;
        }
        f_mid = candidate.stress[2];
        tolerance = tolerance_factor *
                    fmax(1.0, fmax(fabs(candidate.stress[0]),
                                   fabs(candidate.stress[1])));
        if (fabs(f_mid) <= tolerance || mid <= lo || mid >= hi ||
            hi - lo <= 1.0e-15 * (1.0 + fabs(mid))) {
            *out_of_plane_strain = mid;
            *result = candidate;
            return CCX_OK;
        }
        if ((f_mid > 0.0) == (f_lo > 0.0)) {
            lo = mid;
            f_lo = f_mid;
        } else {
            hi = mid;
            f_hi = f_mid;
        }
    }
    ccx_error_set(error, CCX_ERR_MODEL, 0,
                  "平面应力面外应变求解未收敛：%s", material->name);
    return error->code;
}

/*
 * 执行平面应力条件下的材料点更新并返回缩聚后的 3x3 面内切线。
 * material：材料对象；in_plane_strain：总机械平面内应变 [εxx,εyy,γxy]；
 * old_history：增量开始时的历史变量，允许为 NULL 表示零历史；
 * time_increment、analysis_time：时间增量与分析步时间；
 * out_of_plane_strain：输出满足 σzz=0 的机械面外正应变 εzz；
 * result：输出材料点结果，其中 stress 的 zz、xz、yz 分量置零，tangent 仅保留
 * 与 xx、yy、xy 对应的缩聚 3x3 平面内切线（其余条目为零）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型不支持、更新失败或无根返回相应错误码。
 * 先求解 σzz(εzz)=0，再由完整 6x6 切线按 D_ij - D_i2*D_2j/D_22 缩聚为面内
 * 一致切线并对称化；当 D_22 过小时改用面内应变中心差分计算同一缩聚切线。
 * *CREEP 材料在嵌套求解中把时间增量和分析步时间传入三维 Norton 更新，满足
 * σzz=0 的机械面外应变与蠕变历史同时收敛。Johnson-Cook 材料在正时间增量
 * 下同样嵌套调用三维率相关塑性更新，面外应变与热软化/率相关应力同时满足
 * σzz=0；零时间增量下使用弹性状态恢复。
 */
int ccx_material_plane_stress_update(
    const CcxMaterial *material, const double in_plane_strain[3],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, double *out_of_plane_strain,
    CcxMaterialPointResult *result, CcxError *error)
{
    static const int in_plane_index[3] = {0, 1, 3};
    CcxMaterialPointResult raw;
    CcxMaterialPointResult plus_result;
    CcxMaterialPointResult minus_result;
    CcxMaterialHistory zero_history;
    const CcxMaterialHistory *history;
    double strain_scale = 1.0;
    double initial_guess = 0.0;
    double zz = 0.0;
    double d22;
    double tangent_scale = 1.0;
    double step;
    double value;
    double plus_strain[3];
    double minus_strain[3];
    double perturbed_zz = 0.0;
    int a;
    int b;
    int i;
    int j;
    int k;
    int status;

    if (material == NULL || in_plane_strain == NULL ||
        out_of_plane_strain == NULL || result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力材料更新参数为空");
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "平面应力材料更新暂不支持 *HYPERELASTIC/*HYPERFOAM：%s",
                      material->name);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        (material->plastic_defined || material->creep_defined)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "二维平面应力不支持各向异性/正交各向异性/工程常数线"
                      "弹性与 *PLASTIC 或 *CREEP 组合：%s", material->name);
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    history = (old_history != NULL) ? old_history : &zero_history;
    if (material->elastic_defined &&
        material->poisson > -1.0 && material->poisson < 0.5) {
        initial_guess = -material->poisson /
                        (1.0 - material->poisson) *
                        (in_plane_strain[0] + in_plane_strain[1]);
    }
    status = material_plane_stress_root(
        material, in_plane_strain, history, time_increment, analysis_time,
        initial_guess, &zz, &raw, error);
    if (status != CCX_OK) {
        return status;
    }
    *out_of_plane_strain = zz;
    memset(result, 0, sizeof(*result));
    memcpy(result->stress, raw.stress, sizeof(result->stress));
    result->history = raw.history;
    result->plastic = raw.plastic;
    result->stress[2] = 0.0;
    result->stress[4] = 0.0;
    result->stress[5] = 0.0;
    for (a = 0; a < 36; ++a) {
        tangent_scale = fmax(tangent_scale, fabs(raw.tangent[a]));
    }
    d22 = raw.tangent[2 * 6 + 2];
    if (isfinite(d22) && fabs(d22) > 1.0e-14 * tangent_scale) {
        for (a = 0; a < 3; ++a) {
            i = in_plane_index[a];
            for (b = 0; b < 3; ++b) {
                j = in_plane_index[b];
                result->tangent[i * 6 + j] =
                    raw.tangent[i * 6 + j] -
                    raw.tangent[i * 6 + 2] * raw.tangent[2 * 6 + j] / d22;
            }
        }
    } else {
        for (i = 0; i < 3; ++i) {
            strain_scale = fmax(strain_scale, fabs(in_plane_strain[i]));
        }
        step = 1.0e-7 * strain_scale;
        for (k = 0; k < 3; ++k) {
            memcpy(plus_strain, in_plane_strain, sizeof(plus_strain));
            memcpy(minus_strain, in_plane_strain, sizeof(minus_strain));
            plus_strain[k] += step;
            minus_strain[k] -= step;
            status = material_plane_stress_root(
                material, plus_strain, history, time_increment,
                analysis_time, zz, &perturbed_zz, &plus_result, error);
            if (status == CCX_OK) {
                status = material_plane_stress_root(
                    material, minus_strain, history, time_increment,
                    analysis_time, zz, &perturbed_zz, &minus_result, error);
            }
            if (status != CCX_OK) {
                return status;
            }
            for (a = 0; a < 3; ++a) {
                i = in_plane_index[a];
                j = in_plane_index[k];
                result->tangent[i * 6 + j] =
                    (plus_result.stress[i] - minus_result.stress[i]) /
                    (2.0 * step);
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        for (b = a + 1; b < 3; ++b) {
            i = in_plane_index[a];
            j = in_plane_index[b];
            value = 0.5 * (result->tangent[i * 6 + j] +
                           result->tangent[j * 6 + i]);
            result->tangent[i * 6 + j] = value;
            result->tangent[j * 6 + i] = value;
        }
    }
    for (a = 0; a < 36; ++a) {
        if (!isfinite(result->tangent[a])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "平面应力材料切线包含非有限数：%s",
                          material->name);
            return error->code;
        }
    }
    return CCX_OK;
}
