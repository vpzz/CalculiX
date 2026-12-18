/*
 * 静力能量输出共享辅助：能量密度口径、单元类别判定与壳积分权重。
 */

#include "static_energy.h"

#include <math.h>

/*
 * 判断单元类别是否支持静力积分点能量和参考体积输出。
 * category：单元类别。返回值：支持返回 1，否则返回 0。
 */
int ccx_static_energy_category_supported(CcxElementCategory category)
{
    switch (category) {
    case CCX_CATEGORY_SOLID:
    case CCX_CATEGORY_SHELL:
    case CCX_CATEGORY_MEMBRANE:
    case CCX_CATEGORY_BEAM:
    case CCX_CATEGORY_TRUSS:
        return 1;
    default:
        return 0;
    }
}

/*
 * 按旧程序 resultsmech 的 0.5*法向 + 剪切公式计算积分点机械能量密度。
 * category：单元类别；stress：六分量应力；mechanical_strain：六分量机械应变。
 * 返回值：能量密度。实体/壳/薄膜的剪应变为工程剪应变，统一取 0.5*Σσiεi；
 * 梁/桁架结果按张量剪应变分量存储，取 0.5*法向 + 剪切乘积。
 */
double ccx_static_energy_density_value(CcxElementCategory category,
                                       const double stress[6],
                                       const double mechanical_strain[6])
{
    double normal;
    double shear;

    if (category == CCX_CATEGORY_BEAM ||
        category == CCX_CATEGORY_TRUSS) {
        normal = 0.5 * (stress[0] * mechanical_strain[0] +
                        stress[1] * mechanical_strain[1] +
                        stress[2] * mechanical_strain[2]);
        shear = stress[3] * mechanical_strain[3] +
                stress[4] * mechanical_strain[4] +
                stress[5] * mechanical_strain[5];
        return normal + shear;
    }
    return 0.5 * (stress[0] * mechanical_strain[0] +
                  stress[1] * mechanical_strain[1] +
                  stress[2] * mechanical_strain[2] +
                  stress[3] * mechanical_strain[3] +
                  stress[4] * mechanical_strain[4] +
                  stress[5] * mechanical_strain[5]);
}

/*
 * 计算壳单元各积分点的参考体积权重（面积权重乘厚度测度）。
 * geometry：壳几何；points：壳积分点结果（weight 为面积权重，natural 为面内
 * 自然坐标；复合壳逐层点的 layer_thickness 为正时取该层厚度的一半作为
 * 该厚度 Gauss 点的测度）；point_count：积分点数量；weights：输出各点体积
 * 权重；volume：输出单元总体积；error：错误对象。
 * 返回值：成功返回 CCX_OK，厚度或权重无效返回相应错误码。
 */
int ccx_static_shell_point_weights(const CcxShellGeometry *geometry,
                                   const CcxSolidPointResult *points,
                                   int point_count, double *weights,
                                   double *volume, CcxError *error)
{
    int p;

    if (geometry == NULL || points == NULL || weights == NULL ||
        volume == NULL || point_count < 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳静力能量权重输入为空");
        return error->code;
    }
    *volume = 0.0;
    for (p = 0; p < point_count; ++p) {
        double measure = 0.0;
        int status;

        if (!(points[p].weight >= 0.0) || !isfinite(points[p].weight)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "壳积分点面积权重无效");
            return error->code;
        }
        if (points[p].layer_thickness > 0.0) {
            if (!isfinite(points[p].layer_thickness)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳层厚度无效");
                return error->code;
            }
            measure = 0.5 * points[p].layer_thickness;
        } else {
            status = ccx_shell_thickness_at(geometry, points[p].natural[0],
                                            points[p].natural[1], &measure,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
        }
        weights[p] = points[p].weight * measure;
        *volume += weights[p];
    }
    if (!(*volume > 0.0) || !isfinite(*volume)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳单元参考体积无效");
        return error->code;
    }
    return CCX_OK;
}
