#include "material_nl.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 把材料历史变量清零。
 * history：待初始化的历史变量。
 */
void ccx_material_history_init(CcxMaterialHistory *history)
{
    if (history != NULL) {
        memset(history, 0, sizeof(*history));
    }
}

/*
 * 判断材料是否定义了材料非线性模型。
 * material：材料对象。
 * 返回值：定义 *PLASTIC 或 *HYPERELASTIC 返回 1，否则返回 0。
 */
int ccx_material_is_nonlinear(const CcxMaterial *material)
{
    return material != NULL &&
           (material->plastic_defined || material->hyperelastic_defined);
}

/*
 * 判断模型中是否有材料使用了材料非线性模型。
 * model：模型对象。
 * 返回值：存在返回 1，否则返回 0。
 */
int ccx_model_has_material_nonlinearity(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->material_count; ++i) {
        if (ccx_material_is_nonlinear(&model->materials[i])) {
            return 1;
        }
    }
    return 0;
}

/*
 * 按分段线性硬化曲线计算给定等效塑性应变处的屈服应力和硬化斜率。
 * material：材料对象；equivalent_plastic_strain：等效塑性应变；
 * yield_stress：输出屈服应力；hardening_slope：输出 d屈服应力/d塑性应变；
 * error：错误对象。返回值：成功返回 CCX_OK，缺少曲线返回 CCX_ERR_MODEL。
 * 超过最后一个数据点后按最后一段斜率线性外推。
 */
int ccx_material_yield_stress(const CcxMaterial *material,
                              double equivalent_plastic_strain,
                              double *yield_stress, double *hardening_slope,
                              CcxError *error)
{
    ccx_int i;
    ccx_int segment_count;
    const CcxPlasticPoint *left;
    const CcxPlasticPoint *right;
    double x;

    if (material == NULL || !material->plastic_defined ||
        material->plastic_point_count <= 0 ||
        material->plastic_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少塑性硬化曲线");
        return error->code;
    }
    x = equivalent_plastic_strain;
    if (x < 0.0) {
        x = 0.0;
    }
    if (material->plastic_point_count == 1) {
        *yield_stress = material->plastic_points[0].yield_stress;
        *hardening_slope = 0.0;
        return CCX_OK;
    }
    segment_count = material->plastic_point_count - 1;
    for (i = 0; i < segment_count; ++i) {
        left = &material->plastic_points[i];
        right = &material->plastic_points[i + 1];
        if (i == segment_count - 1 || x <= right->plastic_strain) {
            double dx = right->plastic_strain - left->plastic_strain;
            double slope = (right->yield_stress - left->yield_stress) / dx;
            *yield_stress =
                left->yield_stress + slope * (x - left->plastic_strain);
            *hardening_slope = slope;
            return CCX_OK;
        }
    }
    ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性硬化曲线插值失败");
    return error->code;
}

/*
 * 用径向回映和一致切线完成 J2 各向同性硬化塑性更新。
 * material：含 *ELASTIC 与 *PLASTIC 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；result：输出应力、切线、试验历史和
 * 是否发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或迭代无效返回相应错误码。
 */
static int material_j2_update(const CcxMaterial *material,
                              const double strain[6],
                              const CcxMaterialHistory *old_history,
                              CcxMaterialPointResult *result,
                              CcxError *error)
{
    double d_matrix[36];
    double elastic_strain[6];
    double trial_stress[6];
    double deviator[6];
    double mean;
    double q_trial;
    double yield_old;
    double slope_old;
    double yield_new;
    double slope_new;
    double shear_modulus;
    double flow_start;
    double lo;
    double hi;
    double mid;
    double f;
    double delta;
    double q_new;
    double alpha;
    double normal[6];
    double d_normal[6];
    double flow_scale;
    double normal_scale;
    double column_sum;
    double base;
    int i;
    int j;
    int k;
    int status;

    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = strain[i] - old_history->plastic_strain[i];
    }
    for (i = 0; i < 6; ++i) {
        trial_stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            trial_stress[i] += d_matrix[i * 6 + j] * elastic_strain[j];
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
    status = ccx_material_yield_stress(
        material, old_history->equivalent_plastic_strain, &yield_old,
        &slope_old, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)slope_old;
    result->history = *old_history;
    result->plastic = 0;
    flow_start = q_trial - yield_old;
    if (flow_start <= 1.0e-12 * fmax(1.0, yield_old)) {
        memcpy(result->stress, trial_stress, sizeof(result->stress));
        memcpy(result->tangent, d_matrix, sizeof(result->tangent));
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    lo = 0.0;
    hi = flow_start / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性一致性参数初值无效");
        return error->code;
    }
    for (k = 0; k < 100; ++k) {
        mid = 0.5 * (lo + hi);
        status = ccx_material_yield_stress(
            material,
            old_history->equivalent_plastic_strain + mid, &yield_new,
            &slope_new, error);
        if (status != CCX_OK) {
            return status;
        }
        (void)slope_new;
        f = q_trial - 3.0 * shear_modulus * mid - yield_new;
        if (f > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
        if (hi - lo <= 1.0e-15 * fmax(1.0, hi)) {
            break;
        }
    }
    delta = 0.5 * (lo + hi);
    status = ccx_material_yield_stress(
        material, old_history->equivalent_plastic_strain + delta,
        &yield_new, &slope_new, error);
    if (status != CCX_OK) {
        return status;
    }
    q_new = q_trial - 3.0 * shear_modulus * delta;
    if (!(q_new > 0.0) || !isfinite(q_new)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性回映后的等效应力无效");
        return error->code;
    }
    alpha = q_new / q_trial;
    memcpy(result->stress, deviator, sizeof(deviator));
    for (i = 0; i < 3; ++i) {
        result->stress[i] = deviator[i] * alpha + mean;
        normal[i] = 1.5 * (deviator[i] * alpha) / q_new;
    }
    for (i = 3; i < 6; ++i) {
        result->stress[i] = deviator[i] * alpha;
        normal[i] = 3.0 * (deviator[i] * alpha) / q_new;
    }
    result->history = *old_history;
    for (i = 0; i < 6; ++i) {
        result->history.plastic_strain[i] =
            old_history->plastic_strain[i] + delta * normal[i];
    }
    result->history.equivalent_plastic_strain =
        old_history->equivalent_plastic_strain + delta;
    for (i = 0; i < 6; ++i) {
        d_normal[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            d_normal[i] += d_matrix[i * 6 + j] * normal[j];
        }
    }
    flow_scale = 3.0 * shear_modulus * delta / q_trial;
    normal_scale = 2.0 * shear_modulus * delta / q_trial -
                   2.0 * shear_modulus /
                       (3.0 * shear_modulus + slope_new);
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            column_sum = d_matrix[j] + d_matrix[6 + j] + d_matrix[12 + j];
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
    result->plastic = 1;
    return CCX_OK;
}

/*
 * 更新单个三维实体积分点的弹性或 J2 塑性材料状态。
 * material：材料对象；strain：总应变工程六分量；old_history：增量开始时的
 * 塑性历史，允许为 NULL 表示零历史；result：输出试验应力和材料更新结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型或性能数据无效返回相应错误码。
 * 超弹性材料需要使用变形梯度，由独立函数处理。
 */
int ccx_material_solid_update(const CcxMaterial *material,
                              const double strain[6],
                              const CcxMaterialHistory *old_history,
                              CcxMaterialPointResult *result,
                              CcxError *error)
{
    CcxMaterialHistory zero_history;
    const CcxMaterialHistory *history;
    double d_matrix[36];
    int i;
    int j;
    int status;

    if (material == NULL || result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料更新参数为空");
        return error->code;
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "超弹性材料需要按变形梯度更新：%s", material->name);
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    history = (old_history != NULL) ? old_history : &zero_history;
    if (material->plastic_defined) {
        return material_j2_update(material, strain, history, result, error);
    }
    if (!material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义：%s",
                      material->name);
        return error->code;
    }
    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        result->stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            result->stress[i] += d_matrix[i * 6 + j] * strain[j];
        }
    }
    memcpy(result->tangent, d_matrix, sizeof(result->tangent));
    result->history = *history;
    result->plastic = 0;
    return CCX_OK;
}

/*
 * 由右 Cauchy-Green 张量计算可压缩 Neo-Hooke 的第二 Piola-Kirchhoff 应力。
 * material：含 Neo-Hooke 参数的材料；right_cauchy：对称右 Cauchy-Green 张量；
 * stress：输出 xx、yy、zz、xy、xz、yz 六分量第二 Piola-Kirchhoff 应力；
 * error：错误对象。返回值：成功返回 CCX_OK，参数或张量无效返回相应错误码。
 */
static int neo_hooke_stress_from_c(const CcxMaterial *material,
                                   double right_cauchy[3][3],
                                   double stress[6], CcxError *error)
{
    double c00 = right_cauchy[0][0];
    double c01 = right_cauchy[0][1];
    double c02 = right_cauchy[0][2];
    double c11 = right_cauchy[1][1];
    double c12 = right_cauchy[1][2];
    double c22 = right_cauchy[2][2];
    double det;
    double inverse[3][3];
    double jacobian;
    double trace;
    double iso_factor;
    double vol_factor;
    double tensor[3][3];
    int i;
    int j;

    if (material == NULL || !material->hyperelastic_defined ||
        material->hyperelastic_model != 1 ||
        !(material->hyperelastic_c10 > 0.0) ||
        !(material->hyperelastic_d1 > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "Neo-Hooke 材料参数无效");
        return error->code;
    }
    det = c00 * (c11 * c22 - c12 * c12) -
          c01 * (c01 * c22 - c12 * c02) +
          c02 * (c01 * c12 - c11 * c02);
    if (!(det > 1.0e-14) || !isfinite(det)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Neo-Hooke 右 Cauchy-Green 张量行列式非正");
        return error->code;
    }
    inverse[0][0] = (c11 * c22 - c12 * c12) / det;
    inverse[0][1] = (c02 * c12 - c01 * c22) / det;
    inverse[0][2] = (c01 * c12 - c02 * c11) / det;
    inverse[1][0] = inverse[0][1];
    inverse[1][1] = (c00 * c22 - c02 * c02) / det;
    inverse[1][2] = (c01 * c02 - c00 * c12) / det;
    inverse[2][0] = inverse[0][2];
    inverse[2][1] = inverse[1][2];
    inverse[2][2] = (c00 * c11 - c01 * c01) / det;
    jacobian = sqrt(det);
    trace = c00 + c11 + c22;
    iso_factor = 2.0 * material->hyperelastic_c10 *
                 pow(jacobian, -2.0 / 3.0);
    vol_factor = 2.0 * jacobian * (jacobian - 1.0) /
                 material->hyperelastic_d1;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            tensor[i][j] = iso_factor *
                               (((i == j) ? 1.0 : 0.0) -
                                (trace / 3.0) * inverse[i][j]) +
                           vol_factor * inverse[i][j];
        }
    }
    stress[0] = tensor[0][0];
    stress[1] = tensor[1][1];
    stress[2] = tensor[2][2];
    stress[3] = tensor[0][1];
    stress[4] = tensor[0][2];
    stress[5] = tensor[1][2];
    return CCX_OK;
}

/*
 * 计算可压缩 Neo-Hooke 材料在当前变形梯度下的第二 Piola-Kirchhoff 应力
 * 和关于 Green-Lagrange 工程应变的一致材料切线。
 * material：材料对象；deformation：变形梯度 F，行 i 列 j 表示 dx_i/dX_j；
 * stress：输出六分量第二 Piola-Kirchhoff 应力；tangent：输出 6x6 材料切线，
 * 采用中心差分并对称化；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或变形梯度无效返回相应错误码。
 */
int ccx_neo_hooke_stress_tangent(const CcxMaterial *material,
                                 double deformation[3][3],
                                 double stress[6], double tangent[36],
                                 CcxError *error)
{
    double right_cauchy[3][3];
    double plus[3][3];
    double minus[3][3];
    double stress_plus[6];
    double stress_minus[6];
    double scale;
    double step;
    double value;
    int i;
    int j;
    int k;
    int a;
    int b;
    int status;

    memset(right_cauchy, 0, sizeof(right_cauchy));
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                right_cauchy[i][j] += deformation[k][i] *
                                      deformation[k][j];
            }
        }
    }
    status = neo_hooke_stress_from_c(material, right_cauchy, stress, error);
    if (status != CCX_OK) {
        return status;
    }
    scale = fmax(1.0, sqrt(fabs(right_cauchy[0][0]) +
                           fabs(right_cauchy[1][1]) +
                           fabs(right_cauchy[2][2]) +
                           2.0 * (fabs(right_cauchy[0][1]) +
                                  fabs(right_cauchy[0][2]) +
                                  fabs(right_cauchy[1][2]))));
    step = 1.0e-7 * scale;
    for (j = 0; j < 6; ++j) {
        memcpy(plus, right_cauchy, sizeof(plus));
        memcpy(minus, right_cauchy, sizeof(minus));
        if (j < 3) {
            plus[j][j] += 2.0 * step;
            minus[j][j] -= 2.0 * step;
        } else if (j == 3) {
            plus[0][1] += step;
            plus[1][0] += step;
            minus[0][1] -= step;
            minus[1][0] -= step;
        } else if (j == 4) {
            plus[0][2] += step;
            plus[2][0] += step;
            minus[0][2] -= step;
            minus[2][0] -= step;
        } else {
            plus[1][2] += step;
            plus[2][1] += step;
            minus[1][2] -= step;
            minus[2][1] -= step;
        }
        status = neo_hooke_stress_from_c(material, plus, stress_plus, error);
        if (status == CCX_OK) {
            status = neo_hooke_stress_from_c(material, minus, stress_minus,
                                             error);
        }
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 6; ++i) {
            tangent[i * 6 + j] =
                (stress_plus[i] - stress_minus[i]) / (2.0 * step);
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            value = 0.5 * (tangent[i * 6 + j] + tangent[j * 6 + i]);
            tangent[i * 6 + j] = value;
            tangent[j * 6 + i] = value;
        }
    }
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            if (!isfinite(tangent[a * 6 + b])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Neo-Hooke 材料切线包含非有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}
