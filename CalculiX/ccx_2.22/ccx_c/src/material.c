#include "material.h"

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
