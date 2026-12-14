#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 计算线弹性材料的一维轴向应力与切线模量。
 * material：材料对象，必须已定义弹性模量；strain：轴向应变；
 * stress：输出轴向应力；tangent：输出轴向切线模量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_elastic_axial(const CcxMaterial *material, double strain, double *stress,
                      double *tangent, CcxError *error)
{
    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (!(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料弹性模量无效：%s",
                      material->name);
        return error->code;
    }
    *stress = material->young * strain;
    *tangent = material->young;
    return CCX_OK;
}

/*
 * 形成各向同性线弹性 6x6 材料矩阵。
 * material：材料对象，必须已定义 E 和泊松比；dimension：2 或 3；
 * plane_strain：二维时 1 表示平面应变，0 表示平面应力；
 * stiffness：输出 36 个 double 的扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效返回相应错误码。
 */
int ccx_elastic_solid_matrix(const CcxMaterial *material, int dimension,
                             int plane_strain, double stiffness[36],
                             CcxError *error)
{
    double young;
    double poisson;
    double lambda;
    double shear;
    double factor;

    if (material == NULL || !material->elastic_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料缺少线弹性定义");
        return error->code;
    }
    if (dimension != 2 && dimension != 3) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料矩阵维数无效");
        return error->code;
    }
    young = material->young;
    poisson = material->poisson;
    memset(stiffness, 0, 36 * sizeof(*stiffness));
    if (dimension == 2 && !plane_strain) {
        factor = young / (1.0 - poisson * poisson);
        stiffness[0] = factor;
        stiffness[1] = factor * poisson;
        stiffness[6] = factor * poisson;
        stiffness[7] = factor;
        stiffness[21] = factor * (1.0 - poisson) * 0.5;
        return CCX_OK;
    }
    lambda = young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    shear = young / (2.0 * (1.0 + poisson));
    stiffness[0] = lambda + 2.0 * shear;
    stiffness[1] = lambda;
    stiffness[2] = lambda;
    stiffness[6] = lambda;
    stiffness[7] = lambda + 2.0 * shear;
    stiffness[8] = lambda;
    stiffness[12] = lambda;
    stiffness[13] = lambda;
    stiffness[14] = lambda + 2.0 * shear;
    stiffness[21] = shear;
    stiffness[28] = shear;
    stiffness[35] = shear;
    return CCX_OK;
}

/*
 * 计算各向同性常热膨胀系数下的六个热应变分量。
 * material：材料对象；temperature_change：当前温度减初始温度；
 * strain：输出 xx、yy、zz、xy、xz、yz 热应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少膨胀系数且温差非零时返回 CCX_ERR_MODEL。
 */
int ccx_elastic_thermal_strain(const CcxMaterial *material,
                               double temperature_change, double strain[6],
                               CcxError *error)
{
    memset(strain, 0, 6 * sizeof(*strain));
    if (!material->expansion_defined) {
        if (temperature_change != 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度载荷需要材料定义 *EXPANSION：%s",
                          material->name);
            return error->code;
        }
        return CCX_OK;
    }
    strain[0] = material->expansion * temperature_change;
    strain[1] = strain[0];
    strain[2] = strain[0];
    return CCX_OK;
}
