/*
 * 壳单元：shell_orientation 源文件，壳材料方向局部基与热应变旋转辅助。
 */

#include "shell_internal.h"

/*
 * 设置壳几何的材料局部基旋转矩阵。
 * geometry：壳几何；axes：行主序 3x3 旋转矩阵，元素 axes[a*3+j] 为材料
 * 局部轴 j 在壳局部坐标 a 方向的方向余弦；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、含非有限数、不正交或非右手旋转返回
 * 相应错误码。成功时保存 material_axes 并置 has_material_axes=1。
 */
int ccx_shell_geometry_set_material_axes(CcxShellGeometry *geometry,
                                         const double axes[9],
                                         CcxError *error)
{
    double det;
    int a;
    int j;
    int k;

    if (geometry == NULL || axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳材料方向输入为空");
        return error->code;
    }
    for (k = 0; k < 9; ++k) {
        if (!isfinite(axes[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳材料方向矩阵包含非有限数");
            return error->code;
        }
    }
    for (j = 0; j < 3; ++j) {
        for (k = 0; k < 3; ++k) {
            double dot = 0.0;
            double expected = (j == k) ? 1.0 : 0.0;

            for (a = 0; a < 3; ++a) {
                dot += axes[a * 3 + j] * axes[a * 3 + k];
            }
            if (fabs(dot - expected) > 1.0e-9) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "壳材料方向矩阵必须正交");
                return error->code;
            }
        }
    }
    det = axes[0] * (axes[4] * axes[8] - axes[5] * axes[7]) -
          axes[1] * (axes[3] * axes[8] - axes[5] * axes[6]) +
          axes[2] * (axes[3] * axes[7] - axes[4] * axes[6]);
    if (!(det > 0.0) || fabs(det - 1.0) > 1.0e-8) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳材料方向矩阵必须为右手旋转");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            geometry->material_axes[a][j] = axes[a * 3 + j];
        }
    }
    geometry->has_material_axes = 1;
    return CCX_OK;
}

/*
 * 由模型材料方向定义的整体正交基构造壳局部坐标下的材料旋转矩阵。
 * geometry：壳几何；orientation_axes：行主序 3x3 方向余弦，
 * orientation_axes[i*3+j] 为材料局部轴 j 在整体坐标 i 方向的分量（与模型
 * 方向接口输出一致）；error：错误对象。
 * rotation[a][j] = Σ_i geometry->axes[a][i] * orientation_axes[i*3+j]，
 * 即材料局部轴 j 在壳局部坐标 a 方向的分量；再保存到几何。
 * 返回值：成功返回 CCX_OK，方向矩阵或几何无效返回相应错误码。
 */
int ccx_shell_geometry_set_orientation(CcxShellGeometry *geometry,
                                       const double orientation_axes[9],
                                       CcxError *error)
{
    double rotation[9];
    int a;
    int j;
    int i;

    if (geometry == NULL || orientation_axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳材料方向设置输入为空");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            double value = 0.0;

            for (i = 0; i < 3; ++i) {
                value += geometry->axes[a][i] *
                         orientation_axes[i * 3 + j];
            }
            rotation[a * 3 + j] = value;
        }
    }
    return ccx_shell_geometry_set_material_axes(geometry, rotation, error);
}

/*
 * 按壳截面材料方向索引设置壳几何材料局部基。
 * model：模型；element：壳单元；section：壳截面；geometry：壳几何；
 * error：错误对象。返回值：成功返回 CCX_OK；截面无方向时保持单位阵并
 * 返回 CCX_OK；方向查询失败、圆柱方向或无效方向返回相应错误码。
 * 矩形常量方向和 *DISTRIBUTION 分布方向按单元查询有效方向，圆柱坐标系
 * 方向明确拒绝。
 */
int ccx_shell_geometry_apply_section_orientation(
    const CcxModel *model, const CcxElement *element,
    const CcxSection *section, CcxShellGeometry *geometry, CcxError *error)
{
    double axes[9];
    double axis_origin[3];
    double axis_direction[3];
    int system = 1;
    int status;

    if (geometry == NULL || section == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳截面方向构造输入为空");
        return error->code;
    }
    if (section->orientation_index == CCX_INDEX_NONE) {
        return CCX_OK;
    }
    if (model == NULL || element == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "壳截面方向构造缺少模型或单元");
        return error->code;
    }
    status = ccx_model_orientation_definition_for_element(
        model, section->orientation_index, element->id, &system, axes,
        axis_origin, axis_direction, error);
    if (status != CCX_OK) {
        return status;
    }
    if (system != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳单元不支持圆柱坐标系材料方向");
        return error->code;
    }
    return ccx_shell_geometry_set_orientation(geometry, axes, error);
}

/*
 * 查询壳几何当前的材料旋转矩阵 Q。
 * geometry：壳几何；rotation：输出行主序 3x3 矩阵，rotation[a*3+j] 为材料
 * 局部轴 j 在壳局部坐标 a 方向的分量；无方向或 geometry 为空时输出单位阵。
 * 该矩阵可直接传给弹性矩阵旋转与热应变旋转接口，把材料坐标分量变换到
 * 壳局部坐标分量。
 */
void ccx_shell_geometry_material_rotation(const CcxShellGeometry *geometry,
                                          double rotation[9])
{
    int a;
    int j;

    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            if (geometry != NULL && geometry->has_material_axes) {
                rotation[a * 3 + j] = geometry->material_axes[a][j];
            } else {
                rotation[a * 3 + j] = (a == j) ? 1.0 : 0.0;
            }
        }
    }
}

/*
 * 计算壳局部坐标下的六分量热应变。
 * geometry：壳几何；material：含 *EXPANSION 的材料；delta_temperature：
 * 温差；strain：输出壳局部坐标六分量热应变（Voigt xx,yy,zz,xy,xz,yz，
 * 剪应变为工程剪应变）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或旋转失败返回相应错误码。
 * 各向同性膨胀或截面无材料方向时直接使用材料轴热应变（与材料轴即壳局部
 * 轴一致）；ORTHO/ANISO 膨胀且截面有材料方向时用与刚度旋转相同的矩阵 Q
 * 把材料轴热应变经张量旋转变换到壳局部坐标。
 */
int shell_thermal_strain(const CcxShellGeometry *geometry,
                         const CcxMaterial *material,
                         double delta_temperature, double strain[6],
                         CcxError *error)
{
    double raw[6];
    int status;

    if (geometry == NULL || material == NULL || strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳热应变输入为空");
        return error->code;
    }
    status = ccx_elastic_thermal_strain(material, delta_temperature, raw,
                                        error);
    if (status != CCX_OK) {
        return status;
    }
    if (geometry->has_material_axes &&
        !ccx_material_expansion_is_isotropic(material)) {
        double rotation[9];
        double rotated[6];

        ccx_shell_geometry_material_rotation(geometry, rotation);
        status = ccx_elastic_thermal_strain_rotate(raw, rotation, rotated,
                                                   error);
        if (status != CCX_OK) {
            return status;
        }
        memcpy(strain, rotated, sizeof(rotated));
        return CCX_OK;
    }
    memcpy(strain, raw, sizeof(raw));
    return CCX_OK;
}
