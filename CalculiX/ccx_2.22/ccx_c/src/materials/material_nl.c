#include "material_nl.h"

#include "hyperelastic.h"
#include "material.h"

#include <math.h>
#include <string.h>

static int material_curve_value_temperature(const CcxPlasticPoint *points,
                                            ccx_int count,
                                            int temperature_dependent,
                                            double temperature,
                                            const char *name, double x,
                                            double *value, double *slope,
                                            CcxError *error);
static int material_hardening_value(const CcxMaterial *material, int cyclic,
                                    double x, double *value, double *slope,
                                    CcxError *error);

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
 * 返回值：定义 *PLASTIC、*HYPERELASTIC 或 *CREEP 返回 1，否则返回 0。
 */
int ccx_material_is_nonlinear(const CcxMaterial *material)
{
    return material != NULL &&
           (material->plastic_defined || material->hyperelastic_defined ||
            material->hyperfoam_defined || material->creep_defined ||
            material->mohr_coulomb_defined);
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
 * 温度相关曲线按材料副本记录的解析温度在各温度段之间线性插值；
 * 超过最后一个数据点后按最后一段斜率线性外推。
 */
int ccx_material_yield_stress(const CcxMaterial *material,
                              double equivalent_plastic_strain,
                              double *yield_stress, double *hardening_slope,
                              CcxError *error)
{
    double x;
    double temperature = 0.0;
    int status;

    if (material == NULL || !material->plastic_defined ||
        material->plastic_point_count <= 0 ||
        material->plastic_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少塑性硬化曲线");
        return error->code;
    }
    if (material->plastic_temperature_dependent) {
        if (!material->temperature_resolved) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关 *PLASTIC 曲线需要先按温度解析材料");
            return error->code;
        }
        temperature = material->resolved_temperature;
    }
    x = equivalent_plastic_strain;
    if (x < 0.0) {
        x = 0.0;
    }
    status = material_curve_value_temperature(
        material->plastic_points, material->plastic_point_count,
        material->plastic_temperature_dependent, temperature, "*PLASTIC", x,
        yield_stress, hardening_slope, error);
    return status;
}


/*
 * 求解 J2 各向同性硬化塑性在给定总应变下的应力、试验历史和切线辅助量。
 * material：含 *ELASTIC 与 *PLASTIC 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；stress：输出应力六分量；
 * new_history：输出试验历史；plastic：输出是否发生塑性流动；
 * delta_out：输出等效塑性应变增量；q_trial_out：输出弹性试探等效应力；
 * normal：输出当前塑性流动方向六分量；slope_out：输出屈服曲线在更新点的
 * 斜率（允许负值）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或迭代无效返回相应错误码。
 * 屈服曲线允许负斜率软化：一致性方程在区间 [0, q_trial/(3G)] 上二分求解，
 * 左端残差为 q_trial-Y(ep_old)>0，右端残差为 -Y(ep_old+hi)<0，不依赖
 * Newton 分母，因此负硬化斜率不会导致发散或越界。
 */
static int material_j2_isotropic_evaluate(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double stress[6],
    CcxMaterialHistory *new_history, int *plastic, double *delta_out,
    double *q_trial_out, double normal[6], double *slope_out,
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
    double yield_hi;
    double slope_hi;
    double shear_modulus;
    double flow_start;
    double lo;
    double hi;
    double mid;
    double f;
    double delta;
    double q_new;
    double alpha;
    int i;
    int j;
    int k;
    int status;

    memset(normal, 0, 6 * sizeof(*normal));
    *delta_out = 0.0;
    *slope_out = 0.0;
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
    *q_trial_out = q_trial;
    *slope_out = slope_old;
    *new_history = *old_history;
    *plastic = 0;
    flow_start = q_trial - yield_old;
    if (flow_start <= 1.0e-12 * fmax(1.0, yield_old)) {
        memcpy(stress, trial_stress, sizeof(trial_stress));
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    lo = 0.0;
    hi = flow_start / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性一致性参数初值无效");
        return error->code;
    }
    status = ccx_material_yield_stress(
        material, old_history->equivalent_plastic_strain + hi, &yield_hi,
        &slope_hi, error);
    if (status != CCX_OK) {
        return status;
    }
    if (q_trial - 3.0 * shear_modulus * hi - yield_hi > 0.0) {
        hi = q_trial / (3.0 * shear_modulus);
        if (!(hi > 0.0) || !isfinite(hi)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "塑性一致性参数上界无效");
            return error->code;
        }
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
    memcpy(stress, deviator, sizeof(deviator));
    for (i = 0; i < 3; ++i) {
        stress[i] = deviator[i] * alpha + mean;
        normal[i] = 1.5 * (deviator[i] * alpha) / q_new;
    }
    for (i = 3; i < 6; ++i) {
        stress[i] = deviator[i] * alpha;
        normal[i] = 3.0 * (deviator[i] * alpha) / q_new;
    }
    *new_history = *old_history;
    for (i = 0; i < 6; ++i) {
        new_history->plastic_strain[i] =
            old_history->plastic_strain[i] + delta * normal[i];
    }
    new_history->equivalent_plastic_strain =
        old_history->equivalent_plastic_strain + delta;
    *delta_out = delta;
    *slope_out = slope_new;
    *plastic = 1;
    return CCX_OK;
}

/*
 * 用径向回映和一致切线完成 J2 各向同性硬化塑性更新。
 * material：含 *ELASTIC 与 *PLASTIC 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；result：输出应力、切线、试验历史和
 * 是否发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或迭代无效返回相应错误码。
 * 屈服曲线允许负斜率软化；一致切线优先采用解析公式，当 3G+H 非正或接近
 * 零导致分母失效时改用面内/全分量应力中心差分，保证切线与材料更新一致。
 */
static int material_j2_update_isotropic(const CcxMaterial *material,
                                        const double strain[6],
                                        const CcxMaterialHistory *old_history,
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
    double normal[6];
    double d_normal[6];
    double delta;
    double q_trial;
    double slope_new;
    double shear_modulus;
    double denominator;
    double flow_scale;
    double normal_scale;
    double column_sum;
    double base;
    double scale = 1.0;
    double step;
    double value;
    int plus_plastic;
    int minus_plastic;
    int i;
    int j;
    int k;
    int status;

    status = material_j2_isotropic_evaluate(
        material, strain, old_history, result->stress, &result->history,
        &result->plastic, &delta, &q_trial, normal, &slope_new, error);
    if (status != CCX_OK) {
        return status;
    }
    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!result->plastic) {
        memcpy(result->tangent, d_matrix, sizeof(result->tangent));
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    denominator = 3.0 * shear_modulus + slope_new;
    if (isfinite(denominator) &&
        denominator > 1.0e-12 * fmax(3.0 * shear_modulus,
                                      fabs(slope_new))) {
        for (i = 0; i < 6; ++i) {
            d_normal[i] = 0.0;
            for (j = 0; j < 6; ++j) {
                d_normal[i] += d_matrix[i * 6 + j] * normal[j];
            }
        }
        flow_scale = 3.0 * shear_modulus * delta / q_trial;
        normal_scale = 2.0 * shear_modulus * delta / q_trial -
                       2.0 * shear_modulus / denominator;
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
    } else {
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(strain[i]));
        }
        step = 1.0e-7 * scale;
        for (j = 0; j < 6; ++j) {
            memcpy(plus_strain, strain, sizeof(plus_strain));
            memcpy(minus_strain, strain, sizeof(minus_strain));
            plus_strain[j] += step;
            minus_strain[j] -= step;
            status = material_j2_isotropic_evaluate(
                material, plus_strain, old_history, plus_stress,
                &plus_history, &plus_plastic, &delta, &q_trial, normal,
                &slope_new, error);
            if (status == CCX_OK) {
                status = material_j2_isotropic_evaluate(
                    material, minus_strain, old_history, minus_stress,
                    &minus_history, &minus_plastic, &delta, &q_trial, normal,
                    &slope_new, error);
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
    }
    for (i = 0; i < 6; ++i) {
        for (k = 0; k < 6; ++k) {
            if (!isfinite(result->tangent[i * 6 + k])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "各向同性硬化材料切线包含非有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 在单个温度段的分段线性硬化曲线上插值屈服应力与斜率。
 * points：硬化曲线数据点数组；start、end：该温度段的起止索引，end 为开区间；
 * name：用于错误信息的曲线名；x：等效塑性应变，负值按 0 处理；
 * value：输出插值得到的应力；slope：输出当前段斜率；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线缺失或插值失败返回 CCX_ERR_MODEL。
 * 超过最后一点后按最后一段斜率线性外推。
 */
static int material_curve_block_value(const CcxPlasticPoint *points,
                                      ccx_int start, ccx_int end,
                                      const char *name, double x,
                                      double *value, double *slope,
                                      CcxError *error)
{
    ccx_int count = end - start;
    ccx_int i;
    const CcxPlasticPoint *left;
    const CcxPlasticPoint *right;

    if (points == NULL || start < 0 || count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少%s硬化曲线", name);
        return error->code;
    }
    if (x < 0.0) {
        x = 0.0;
    }
    if (count == 1) {
        *value = points[start].yield_stress;
        *slope = 0.0;
        if (!isfinite(*value) || !(*value >= 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "%s硬化曲线屈服应力必须为非负的有限数", name);
            return error->code;
        }
        return CCX_OK;
    }
    for (i = start; i + 1 < end; ++i) {
        left = &points[i];
        right = &points[i + 1];
        if (i + 2 == end || x <= right->plastic_strain) {
            double dx = right->plastic_strain - left->plastic_strain;
            double local_slope =
                (right->yield_stress - left->yield_stress) / dx;
            *value = left->yield_stress +
                     local_slope * (x - left->plastic_strain);
            *slope = local_slope;
            if (!isfinite(*value) || !isfinite(*slope) ||
                !(*value >= 0.0)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "%s硬化曲线插值/外推得到负或非有限屈服应力",
                              name);
                return error->code;
            }
            return CCX_OK;
        }
    }
    ccx_error_set(error, CCX_ERR_MODEL, 0, "%s硬化曲线插值失败", name);
    return error->code;
}

/*
 * 求完整硬化曲线（含温度分段）在给定应变和温度处的屈服应力与斜率。
 * points：数据点数组，按温度严格递增分段，每段首点应变为 0；
 * count：数据点总数；temperature_dependent：非零表示按温度分段插值；
 * temperature：查询温度；name：曲线名；x：等效塑性应变；
 * value：输出应力；slope：输出斜率；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线缺失、温度无效或数据顺序错误返回相应错误码。
 * 单温度段时直接在该段内插值；多温度段时在查询温度两侧温度段分别求值后
 * 按温度线性插值，查询温度低于首段或高于末段时取端点段值。
 */
static int material_curve_value_temperature(const CcxPlasticPoint *points,
                                            ccx_int count,
                                            int temperature_dependent,
                                            double temperature,
                                            const char *name, double x,
                                            double *value, double *slope,
                                            CcxError *error)
{
    ccx_int prev_start;
    ccx_int prev_end;
    ccx_int block_start;
    ccx_int block_end;
    double prev_temperature;
    double block_temperature;
    double left_value;
    double left_slope;
    double right_value;
    double right_slope;
    double ratio;
    int status;

    if (points == NULL || count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少%s硬化曲线", name);
        return error->code;
    }
    if (!temperature_dependent) {
        return material_curve_block_value(points, 0, count, name, x, value,
                                          slope, error);
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "%s温度无效", name);
        return error->code;
    }
    prev_start = 0;
    prev_end = 1;
    while (prev_end < count &&
           points[prev_end].temperature == points[prev_start].temperature) {
        ++prev_end;
    }
    prev_temperature = points[prev_start].temperature;
    if (temperature <= prev_temperature) {
        return material_curve_block_value(points, prev_start, prev_end, name,
                                          x, value, slope, error);
    }
    block_start = prev_end;
    while (block_start < count) {
        block_end = block_start + 1;
        while (block_end < count &&
               points[block_end].temperature ==
                   points[block_start].temperature) {
            ++block_end;
        }
        block_temperature = points[block_start].temperature;
        if (!(block_temperature > prev_temperature)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "%s数据温度必须严格递增", name);
            return error->code;
        }
        if (temperature <= block_temperature) {
            status = material_curve_block_value(
                points, prev_start, prev_end, name, x, &left_value,
                &left_slope, error);
            if (status != CCX_OK) {
                return status;
            }
            status = material_curve_block_value(
                points, block_start, block_end, name, x, &right_value,
                &right_slope, error);
            if (status != CCX_OK) {
                return status;
            }
            ratio = (temperature - prev_temperature) /
                    (block_temperature - prev_temperature);
            *value = left_value + (right_value - left_value) * ratio;
            *slope = left_slope + (right_slope - left_slope) * ratio;
            return CCX_OK;
        }
        prev_start = block_start;
        prev_end = block_end;
        prev_temperature = block_temperature;
        block_start = block_end;
    }
    return material_curve_block_value(points, prev_start, prev_end, name, x,
                                      value, slope, error);
}

/*
 * 按材料当前解析温度求 *PLASTIC 或 *CYCLIC HARDENING 曲线值。
 * material：已按温度解析的材料（或其副本）；cyclic：非零表示查询
 * *CYCLIC HARDENING 曲线，0 表示查询 *PLASTIC 曲线；x：等效塑性应变；
 * value：输出屈服应力；slope：输出硬化斜率；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线缺失、未按温度解析或数据无效返回相应错误码。
 */
static int material_hardening_value(const CcxMaterial *material, int cyclic,
                                    double x, double *value, double *slope,
                                    CcxError *error)
{
    const CcxPlasticPoint *points;
    ccx_int count;
    int temperature_dependent;
    const char *name;
    double temperature = 0.0;

    if (material == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料为空");
        return error->code;
    }
    if (cyclic) {
        points = material->cyclic_points;
        count = material->cyclic_point_count;
        temperature_dependent = material->cyclic_temperature_dependent;
        name = "*CYCLIC HARDENING";
    } else {
        points = material->plastic_points;
        count = material->plastic_point_count;
        temperature_dependent = material->plastic_temperature_dependent;
        name = "*PLASTIC";
    }
    if (points == NULL || count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少%s硬化曲线", name);
        return error->code;
    }
    if (temperature_dependent) {
        if (!material->temperature_resolved) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关%s曲线需要先按温度解析材料", name);
            return error->code;
        }
        temperature = material->resolved_temperature;
    }
    return material_curve_value_temperature(points, count,
                                            temperature_dependent,
                                            temperature, name, x, value,
                                            slope, error);
}

/*
 * 按材料当前解析温度查询 *PLASTIC（cyclic=0）或 *CYCLIC HARDENING
 * （cyclic=1）的屈服应力与硬化斜率，供组合黏塑性材料更新源文件使用。
 * material：材料对象；cyclic：非零表示查询循环硬化曲线；x：等效塑性应变；
 * value：输出屈服应力；slope：输出硬化斜率；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线缺失、温度未解析或数据无效返回相应错误码。
 */
int ccx_material_hardening_curve_value(const CcxMaterial *material,
                                       int cyclic, double x,
                                       double *value, double *slope,
                                       CcxError *error)
{
    return material_hardening_value(material, cyclic, x, value, slope, error);
}

/*
 * 计算 J2 随动/混合硬化软化曲线在给定一致性参数下的返回映射残差。
 * material：含 *PLASTIC（及 *CYCLIC HARDENING）的材料；
 * ep_new：更新后的等效塑性应变；h2_old：增量开始时的 *PLASTIC 曲线值；
 * h2_zero：*PLASTIC 曲线在零应变处的值；q_trial：弹性试探相对等效应力；
 * shear_modulus：剪切模量；delta：等效塑性应变增量；
 * h2_new：输出更新点 *PLASTIC 曲线值；radius_new：输出更新点屈服半径；
 * residual：输出残差 q_trial-3G*delta-(h2_new-h2_old)-radius_new；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线求值失败返回相应错误码。
 * 残差对负硬化斜率仍按同一表达式计算，供区间二分与无根判定使用。
 */
static int material_j2_hardening_residual(
    const CcxMaterial *material, double ep_new, double h2_old,
    double h2_zero, double q_trial, double shear_modulus, double delta,
    double *h2_new, double *radius_new, double *residual, CcxError *error)
{
    double h1_new;
    double slope;
    double radius;
    int status;

    status = material_hardening_value(material, 0, ep_new, h2_new, &slope,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    if (material->plastic_hardening == CCX_PLASTIC_HARDENING_COMBINED) {
        status = material_hardening_value(material, 1, ep_new, &h1_new,
                                          &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        radius = h1_new;
    } else {
        radius = h2_zero;
    }
    *radius_new = radius;
    *residual = q_trial - 3.0 * shear_modulus * delta -
                (*h2_new - h2_old) - radius;
    if (!isfinite(*residual)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "塑性返回映射残差非有限：%s", material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算单个材料点的 J2 随动或混合硬化弹塑性应力与历史更新结果。
 * material：含 *ELASTIC 与 *PLASTIC 的材料，硬化类型为 KINEMATIC 或 COMBINED；
 * strain：总应变工程六分量；old_history：增量开始时的历史变量；
 * stress：输出更新后的应力六分量；new_history：输出试验历史；
 * plastic：输出本次是否发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或曲线无效返回相应错误码。
 * 屈服条件为 q(dev(σ)-X)=R(εp)，背应力增量满足
 * ΔX=(2/3)(h2(εp_new)-h2(εp_old))n，其中 KINEMATIC 的 R 为 h2(0)，
 * COMBINED 的 R 取 *CYCLIC HARDENING 曲线，等效塑性应变以径向回映求解。
 */
static int material_j2_evaluate_hardening(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double stress[6],
    CcxMaterialHistory *new_history, int *plastic, CcxError *error)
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
    double h2_zero;
    double h2_old;
    double h2_new;
    double h2_mid;
    double h1_old = 0.0;
    double radius_old;
    double radius_new;
    double radius_mid;
    double delta_backstress;
    double shear_modulus;
    double lo = 0.0;
    double hi;
    double mid;
    double delta;
    double residual;
    double residual_hi;
    double residual_trial;
    double h2_hi;
    double radius_hi;
    double right;
    double left;
    int bracket_found;
    double slope;
    double ep_old;
    int i;
    int j;
    int k;
    int status;

    if (material->plastic_hardening != CCX_PLASTIC_HARDENING_KINEMATIC &&
        material->plastic_hardening != CCX_PLASTIC_HARDENING_COMBINED) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料不是随动或混合硬化类型：%s", material->name);
        return error->code;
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
    }
    mean = (trial_stress[0] + trial_stress[1] + trial_stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        deviator[i] = trial_stress[i] - mean;
    }
    for (i = 3; i < 6; ++i) {
        deviator[i] = trial_stress[i];
    }
    for (i = 0; i < 6; ++i) {
        relative[i] = deviator[i] - old_history->back_stress[i];
    }
    q_trial = sqrt(1.5 * (relative[0] * relative[0] +
                          relative[1] * relative[1] +
                          relative[2] * relative[2] +
                          2.0 * (relative[3] * relative[3] +
                                 relative[4] * relative[4] +
                                 relative[5] * relative[5])));
    status = material_hardening_value(material, 0, 0.0, &h2_zero, &slope,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    status = material_hardening_value(material, 0, ep_old, &h2_old, &slope,
                                      error);
    if (status != CCX_OK) {
        return status;
    }
    if (material->plastic_hardening == CCX_PLASTIC_HARDENING_COMBINED) {
        status = material_hardening_value(material, 1, ep_old, &h1_old,
                                          &slope, error);
        if (status != CCX_OK) {
            return status;
        }
        radius_old = h1_old;
    } else {
        radius_old = h2_zero;
    }
    if (!isfinite(q_trial) || !isfinite(radius_old)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性等效应力计算出现非有限数");
        return error->code;
    }
    if (!(q_trial > radius_old +
                      1.0e-12 * fmax(1.0, fabs(radius_old)))) {
        memcpy(stress, trial_stress, sizeof(trial_stress));
        *new_history = *old_history;
        *plastic = 0;
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    hi = q_trial / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "塑性一致性参数上界无效");
        return error->code;
    }
    status = material_j2_hardening_residual(
        material, ep_old + hi, h2_old, h2_zero, q_trial, shear_modulus, hi,
        &h2_hi, &radius_hi, &residual_hi, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!(residual_hi <= 0.0)) {
        bracket_found = 0;
        left = 0.0;
        right = hi;
        for (k = 1; k <= 64; ++k) {
            right = hi * (double)k / 64.0;
            status = material_j2_hardening_residual(
                material, ep_old + right, h2_old, h2_zero, q_trial,
                shear_modulus, right, &h2_hi, &radius_hi, &residual_trial,
                error);
            if (status != CCX_OK) {
                return status;
            }
            if (residual_trial <= 0.0) {
                bracket_found = 1;
                break;
            }
            left = right;
        }
        if (!bracket_found) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "软化塑性返回映射在 [0, q/(3G)] 内无根或未收敛：%s",
                          material->name);
            return error->code;
        }
        lo = left;
        hi = right;
    }
    for (k = 0; k < 100; ++k) {
        mid = 0.5 * (lo + hi);
        status = material_j2_hardening_residual(
            material, ep_old + mid, h2_old, h2_zero, q_trial, shear_modulus,
            mid, &h2_mid, &radius_mid, &residual, error);
        if (status != CCX_OK) {
            return status;
        }
        if (residual > 0.0) {
            lo = mid;
        } else {
            hi = mid;
        }
        if (hi - lo <= 1.0e-16 * fmax(1.0, hi)) {
            break;
        }
    }
    delta = 0.5 * (lo + hi);
    status = material_j2_hardening_residual(
        material, ep_old + delta, h2_old, h2_zero, q_trial, shear_modulus,
        delta, &h2_new, &radius_new, &residual, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)radius_new;
    delta_backstress = h2_new - h2_old;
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
                          "随动硬化应力更新出现非有限数");
            return error->code;
        }
    }
    *new_history = *old_history;
    for (i = 0; i < 6; ++i) {
        new_history->plastic_strain[i] =
            old_history->plastic_strain[i] + delta * normal[i];
        new_history->back_stress[i] =
            old_history->back_stress[i] +
            (delta_backstress / q_trial) * relative[i];
    }
    new_history->equivalent_plastic_strain =
        old_history->equivalent_plastic_strain + delta;
    *plastic = 1;
    return CCX_OK;
}

/*
 * 完成 J2 随动或混合硬化材料点更新并生成一致切线。
 * material：含 *ELASTIC 与 *PLASTIC 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；result：输出应力、切线、试验历史及
 * 是否发生塑性流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或曲线无效返回相应错误码。
 * 弹性状态直接使用线弹性矩阵；塑性状态的切线由应力对总应变中心差分得到
 * 并对称化。
 */
static int material_j2_update_hardening(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, CcxMaterialPointResult *result,
    CcxError *error)
{
    double d_matrix[36];
    double plus_strain[6];
    double minus_strain[6];
    double plus_stress[6];
    double minus_stress[6];
    CcxMaterialHistory plus_history;
    CcxMaterialHistory minus_history;
    int plus_plastic;
    int minus_plastic;
    double scale = 1.0;
    double step;
    double value;
    int i;
    int j;
    int status;

    status = material_j2_evaluate_hardening(
        material, strain, old_history, result->stress, &result->history,
        &result->plastic, error);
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
        status = material_j2_evaluate_hardening(
            material, plus_strain, old_history, plus_stress, &plus_history,
            &plus_plastic, error);
        if (status == CCX_OK) {
            status = material_j2_evaluate_hardening(
                material, minus_strain, old_history, minus_stress,
                &minus_history, &minus_plastic, error);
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
                              "随动硬化材料切线包含非有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算 Norton 时间硬化蠕变在给定总应变、时间增量和分析步时间下的材料响应。
 * material：含 *ELASTIC 与 *CREEP 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；time_increment：时间增量；
 * analysis_time：增量结束时的分析步时间（时间硬化律中的 t）；
 * stress：输出更新后的应力六分量；new_history：输出试验历史；
 * crept：输出本增量是否发生蠕变流动；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料参数或回映失败返回相应错误码。
 * 采用向后欧拉径向回映：Δλ = A*q_new^n*t^m*dt，q_new=q_trial-3GΔλ，
 * 流动方向与偏应力同向，蠕变应变为偏量且体积不变。
 */
static int material_norton_creep_evaluate(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, double stress[6],
    CcxMaterialHistory *new_history, int *crept, CcxError *error)
{
    double d_matrix[36];
    double elastic_strain[6];
    double trial_stress[6];
    double deviator[6];
    double normal[6];
    double d_normal[6];
    double mean;
    double q_trial;
    double q_new;
    double shear_modulus;
    double time_factor;
    double creep_coefficient;
    double lo;
    double hi;
    double mid;
    double residual;
    double delta;
    double creep_a;
    double creep_n;
    double creep_m;
    int i;
    int j;
    int k;
    int status;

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
    status = ccx_elastic_solid_matrix(material, 3, 1, d_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = strain[i] - old_history->creep_strain[i];
    }
    for (i = 0; i < 6; ++i) {
        trial_stress[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            trial_stress[i] += d_matrix[i * 6 + j] * elastic_strain[j];
        }
    }
    *new_history = *old_history;
    *crept = 0;
    memcpy(stress, trial_stress, sizeof(trial_stress));
    if (!(time_increment > 0.0) || !isfinite(time_increment)) {
        return CCX_OK;
    }
    if (analysis_time > 0.0) {
        time_factor = pow(analysis_time, creep_m);
    } else if (creep_m == 0.0) {
        time_factor = 1.0;
    } else {
        time_factor = 0.0;
    }
    if (!(time_factor > 0.0) || !isfinite(time_factor)) {
        return CCX_OK;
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
    if (!(q_trial > 1.0e-30) || !isfinite(q_trial)) {
        return CCX_OK;
    }
    creep_coefficient =
        creep_a * time_factor * time_increment;
    if (!(creep_coefficient > 0.0) || !isfinite(creep_coefficient)) {
        return CCX_OK;
    }
    shear_modulus = material->young / (2.0 * (1.0 + material->poisson));
    lo = 0.0;
    hi = q_trial / (3.0 * shear_modulus);
    if (!(hi > 0.0) || !isfinite(hi)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变一致性参数上界无效");
        return error->code;
    }
    for (k = 0; k < 200; ++k) {
        mid = 0.5 * (lo + hi);
        q_new = q_trial - 3.0 * shear_modulus * mid;
        if (q_new < 0.0) {
            q_new = 0.0;
        }
        residual = mid - creep_coefficient * pow(q_new, creep_n);
        if (residual > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
        if (hi - lo <= 1.0e-15 * fmax(1.0, hi)) {
            break;
        }
    }
    delta = 0.5 * (lo + hi);
    q_new = q_trial - 3.0 * shear_modulus * delta;
    if (!(q_new >= 0.0) || !isfinite(q_new)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "蠕变回映后的等效应力无效");
        return error->code;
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
        stress[i] = trial_stress[i] - delta * d_normal[i];
        if (!isfinite(stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "蠕变应力更新出现非有限数");
            return error->code;
        }
    }
    for (i = 0; i < 6; ++i) {
        new_history->creep_strain[i] =
            old_history->creep_strain[i] + delta * normal[i];
    }
    new_history->equivalent_creep_strain =
        old_history->equivalent_creep_strain + delta;
    new_history->plastic_strain_rate =
        (time_increment > 0.0) ? delta / time_increment : 0.0;
    *crept = (delta > 0.0) ? 1 : 0;
    return CCX_OK;
}

/*
 * 完成 Norton 蠕变材料点更新并生成一致切线。
 * material：含 *ELASTIC 与 *CREEP 的材料；strain：总应变工程六分量；
 * old_history：增量开始时的历史变量；time_increment：时间增量；
 * analysis_time：增量结束时的分析步时间；result：输出应力、切线、试验历史
 * 和是否发生蠕变；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料参数或回映失败返回相应错误码。
 * 未发生蠕变时直接使用线弹性矩阵；发生蠕变时切线由应力对总应变中心差分
 * 并对称化得到。
 */
static int material_norton_creep_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, CcxMaterialPointResult *result, CcxError *error)
{
    double d_matrix[36];
    double plus_strain[6];
    double minus_strain[6];
    double plus_stress[6];
    double minus_stress[6];
    CcxMaterialHistory plus_history;
    CcxMaterialHistory minus_history;
    int plus_crept;
    int minus_crept;
    double scale = 1.0;
    double step;
    double value;
    int i;
    int j;
    int status;

    status = material_norton_creep_evaluate(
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
        status = material_norton_creep_evaluate(
            material, plus_strain, old_history, time_increment,
            analysis_time, plus_stress, &plus_history, &plus_crept, error);
        if (status == CCX_OK) {
            status = material_norton_creep_evaluate(
                material, minus_strain, old_history, time_increment,
                analysis_time, minus_stress, &minus_history, &minus_crept,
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
                              "蠕变材料切线包含非有限数");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 更新单个三维实体积分点的弹性、J2 塑性或蠕变材料状态。
 * material：材料对象；strain：总应变工程六分量；old_history：增量开始时的
 * 材料历史，允许为 NULL 表示零历史；result：输出试验应力和材料更新结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型或性能数据无效返回相应错误码。
 * 超弹性材料需要使用变形梯度，由独立函数处理；蠕变材料在此按零时间增量
 * 更新，需要时间增量的路径应调用 ccx_material_solid_update_step。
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
    if (material->mohr_coulomb_defined) {
        return ccx_material_mohr_coulomb_update(material, strain, history,
                                                result, error);
    }
    if (ccx_material_is_anisotropic_elastic(material)) {
        if (material->hyperelastic_defined || material->hyperfoam_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性/正交各向异性/工程常数线弹性不支持与"
                          "超弹性组合：%s", material->name);
            return error->code;
        }
        if (material->creep_defined) {
            if (material->plastic_defined &&
                material->plastic_hardening ==
                    CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性不支持 "
                              "Johnson-Cook *PLASTIC：%s", material->name);
                return error->code;
            }
            return ccx_material_anisotropic_creep_update(
                material, strain, history, 0.0, 0.0, result, error);
        }
        if (material->plastic_defined) {
            if (material->plastic_hardening ==
                CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性不支持 "
                              "Johnson-Cook *PLASTIC：%s", material->name);
                return error->code;
            }
            return ccx_material_anisotropic_plastic_update(
                material, strain, history, result, error);
        }
    }
    if (material->creep_defined && material->plastic_defined) {
        if (material->plastic_hardening ==
            CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "Johnson-Cook 塑性不能与蠕变组合：%s",
                          material->name);
            return error->code;
        }
        if (material->hyperelastic_defined || material->hyperfoam_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "蠕变与塑性组合不能与超弹性同时定义：%s",
                          material->name);
            return error->code;
        }
        return ccx_material_viscoplastic_update(
            material, strain, history, 0.0, 0.0, result, error);
    }
    if (material->creep_defined) {
        if (material->hyperelastic_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "蠕变材料不能与超弹性组合：%s",
                          material->name);
            return error->code;
        }
        return material_norton_creep_update(material, strain, history, 0.0,
                                            0.0, result, error);
    }
    if (material->plastic_defined) {
        if (material->plastic_hardening ==
            CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 塑性需要正时间增量，请使用 "
                          "ccx_material_solid_update_step：%s",
                          material->name);
            return error->code;
        }
        if (material->plastic_hardening == CCX_PLASTIC_HARDENING_ISOTROPIC) {
            return material_j2_update_isotropic(material, strain, history,
                                                result, error);
        }
        return material_j2_update_hardening(material, strain, history, result,
                                            error);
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
 * 在给定时间增量下更新单个三维实体积分点的材料状态。
 * material：材料对象；strain：总应变工程六分量；old_history：增量开始时的
 * 历史变量，允许为 NULL 表示零历史；time_increment：时间增量；
 * analysis_time：增量结束时的分析步时间；result：输出试验应力和材料更新结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料类型或参数无效返回相应错误码。
 * 对 *CREEP 材料执行 Norton 时间硬化蠕变更新并使用时间增量；其他材料与
 * ccx_material_solid_update 完全一致，忽略时间参数。
 */
int ccx_material_solid_update_step(const CcxMaterial *material,
                                   const double strain[6],
                                   const CcxMaterialHistory *old_history,
                                   double time_increment,
                                   double analysis_time,
                                   CcxMaterialPointResult *result,
                                   CcxError *error)
{
    CcxMaterialHistory zero_history;
    const CcxMaterialHistory *history;

    if (material == NULL || result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料更新参数为空");
        return error->code;
    }
    if (material->mohr_coulomb_defined) {
        ccx_material_history_init(&zero_history);
        history = (old_history != NULL) ? old_history : &zero_history;
        return ccx_material_mohr_coulomb_update(material, strain, history,
                                                result, error);
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        (material->hyperelastic_defined || material->hyperfoam_defined)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持与超弹性"
                      "组合：%s", material->name);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        material->plastic_defined &&
        material->plastic_hardening == CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "各向异性/正交各向异性/工程常数线弹性不支持 "
                          "Johnson-Cook *PLASTIC：%s", material->name);
        return error->code;
    }
    if (ccx_material_is_anisotropic_elastic(material) &&
        material->creep_defined) {
        if (material->plastic_defined &&
            material->plastic_hardening !=
                CCX_PLASTIC_HARDENING_ISOTROPIC) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性/正交各向异性/工程常数线弹性与 "
                          "*PLASTIC 非各向同性硬化和 *CREEP 组合不支持：%s",
                          material->name);
            return error->code;
        }
        ccx_material_history_init(&zero_history);
        history = (old_history != NULL) ? old_history : &zero_history;
        return ccx_material_anisotropic_creep_update(
            material, strain, history, time_increment, analysis_time,
            result, error);
    }
    if (material->plastic_defined &&
        material->plastic_hardening == CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
        if (material->creep_defined || material->hyperelastic_defined ||
            material->hyperfoam_defined) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 塑性不能与蠕变或超弹性组合：%s",
                          material->name);
            return error->code;
        }
        if (!(time_increment > 0.0) || !isfinite(time_increment)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Johnson-Cook 塑性需要正的有限时间增量：%s",
                          material->name);
            return error->code;
        }
        ccx_material_history_init(&zero_history);
        history = (old_history != NULL) ? old_history : &zero_history;
        return ccx_material_johnson_cook_update(material, strain, history,
                                            time_increment, result, error);
    }
    if (!material->creep_defined) {
        return ccx_material_solid_update(material, strain, old_history,
                                         result, error);
    }
    if (material->plastic_defined) {
        if (material->hyperelastic_defined || material->hyperfoam_defined) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "蠕变与塑性组合不能与超弹性同时定义：%s",
                          material->name);
            return error->code;
        }
        ccx_material_history_init(&zero_history);
        history = (old_history != NULL) ? old_history : &zero_history;
        return ccx_material_viscoplastic_update(
            material, strain, history, time_increment, analysis_time,
            result, error);
    }
    if (material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "蠕变材料不能与超弹性组合：%s", material->name);
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    history = (old_history != NULL) ? old_history : &zero_history;
    return material_norton_creep_update(material, strain, history,
                                        time_increment, analysis_time,
                                        result, error);
}

/*
 * 由材料记录提取通用超弹性模型参数。
 * material：含 *HYPERELASTIC 定义的材料；
 * parameters：输出通用超弹性参数；error：错误对象。
 * 返回值：成功返回 CCX_OK，模型或参数无效返回相应错误码。
 */
static int material_hyperelastic_parameters(
    const CcxMaterial *material, CcxHyperelasticParameters *parameters,
    CcxError *error)
{
    if (material == NULL || !material->hyperelastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少超弹性定义");
        return error->code;
    }
    memset(parameters, 0, sizeof(*parameters));
    switch (material->hyperelastic_model) {
    case 1:
        parameters->model = CCX_HYPERELASTIC_NEO_HOOKE;
        parameters->c10 = material->hyperelastic_c10;
        parameters->d1 = material->hyperelastic_d1;
        break;
    case 2:
        parameters->model = CCX_HYPERELASTIC_MOONEY_RIVLIN;
        parameters->c10 = material->hyperelastic_c10;
        parameters->c01 = material->hyperelastic_c01;
        parameters->d1 = material->hyperelastic_d1;
        break;
    case 3:
        parameters->model = CCX_HYPERELASTIC_YEOH;
        parameters->c10 = material->hyperelastic_c10;
        parameters->c20 = material->hyperelastic_c20;
        parameters->c30 = material->hyperelastic_c30;
        parameters->d1 = material->hyperelastic_d1;
        parameters->d2 = material->hyperelastic_d2;
        parameters->d3 = material->hyperelastic_d3;
        break;
    case 4:
        parameters->model = CCX_HYPERELASTIC_ARRUDA_BOYCE;
        parameters->mu = material->hyperelastic_mu;
        parameters->lambda_m = material->hyperelastic_lambda_m;
        parameters->d1 = material->hyperelastic_d1;
        break;
    case 5: {
        int k;

        parameters->model = CCX_HYPERELASTIC_OGDEN;
        parameters->order = material->hyperelastic_order;
        for (k = 0; k < 3; ++k) {
            parameters->ogden_mu[k] = material->hyperelastic_ogden_mu[k];
            parameters->ogden_alpha[k] =
                material->hyperelastic_ogden_alpha[k];
            parameters->d[k] = material->hyperelastic_d[k];
        }
        break;
    }
    case 6:
    case 7: {
        int k;

        parameters->model = (material->hyperelastic_model == 6)
                                ? CCX_HYPERELASTIC_POLYNOMIAL
                                : CCX_HYPERELASTIC_REDUCED_POLYNOMIAL;
        parameters->order = material->hyperelastic_order;
        for (k = 0; k < 9; ++k) {
            parameters->poly_c[k] = material->hyperelastic_poly_c[k];
        }
        for (k = 0; k < 3; ++k) {
            parameters->d[k] = material->hyperelastic_d[k];
        }
        break;
    }
    case 8: {
        int k;

        parameters->model = CCX_HYPERELASTIC_HYPERFOAM;
        parameters->order = material->hyperfoam_order;
        for (k = 0; k < 3; ++k) {
            parameters->foam_mu[k] = material->hyperfoam_mu[k];
            parameters->foam_alpha[k] = material->hyperfoam_alpha[k];
            parameters->foam_nu[k] = material->hyperfoam_nu[k];
        }
        break;
    }
    default:
        ccx_error_set(error, CCX_ERR_MODEL, 0, "超弹性模型编号无效：%s",
                      material->name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算超弹性材料在当前变形梯度下的第二 Piola-Kirchhoff 应力。
 * material：含 *HYPERELASTIC 定义的材料；
 * deformation：变形梯度 F，行 i 列 j 表示 dx_i/dX_j；
 * stress：输出 xx、yy、zz、xy、xz、yz 六分量第二 Piola-Kirchhoff 应力；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料缺少超弹性定义、参数或变形梯度无效时
 * 返回相应错误码。
 * 本函数只做应力求值，不形成切线，供平面应力面外伸长标量求解等需要
 * 多次重复应力求值的路径使用；模型参数提取和应力公式与
 * ccx_neo_hooke_stress_tangent 完全一致。
 */
int ccx_material_hyperelastic_stress(const CcxMaterial *material,
                                     const double deformation[3][3],
                                     double stress[6], CcxError *error)
{
    CcxHyperelasticParameters parameters;
    double right_cauchy[3][3];
    double value;
    int i;
    int j;
    int k;
    int status;

    if (deformation == NULL || stress == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "超弹性应力输入或输出指针为空");
        return error->code;
    }
    status = material_hyperelastic_parameters(material, &parameters, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            value = 0.0;
            for (k = 0; k < 3; ++k) {
                value += deformation[k][i] * deformation[k][j];
            }
            right_cauchy[i][j] = value;
        }
    }
    return ccx_hyperelastic_stress(
        &parameters, (const double (*)[3])right_cauchy, stress, error);
}

/*
 * 计算超弹性材料在当前变形梯度下的第二 Piola-Kirchhoff 应力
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
    CcxHyperelasticParameters parameters;
    int status;

    status = material_hyperelastic_parameters(material, &parameters, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_hyperelastic_stress_tangent(&parameters, deformation, stress,
                                           tangent, error);
}
