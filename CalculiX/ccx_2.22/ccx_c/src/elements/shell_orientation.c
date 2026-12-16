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
 * 为壳几何设置圆柱坐标系材料方向轴定义。
 * geometry：壳几何；axis_origin：圆柱轴线上一点（整体坐标）；
 * axis_direction：圆柱轴向向量，函数内归一化；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、数据非有限、方向退化或已设置其他
 * 材料方向返回相应错误码。
 * 函数保存归一化轴向并置位圆柱方向标记，不设置常量 material_axes；各积分点
 * 的径向、环向和轴向由 ccx_shell_geometry_material_rotation_at 按该点整体
 * 坐标计算。
 */
int ccx_shell_geometry_set_cylindrical_orientation(
    CcxShellGeometry *geometry, const double axis_origin[3],
    const double axis_direction[3], CcxError *error)
{
    double length;
    int i;

    if (geometry == NULL || axis_origin == NULL || axis_direction == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳圆柱材料方向输入为空");
        return error->code;
    }
    if (geometry->has_material_axes ||
        geometry->material_cylindrical_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "壳材料方向已经定义，不能重复设置");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis_origin[i]) || !isfinite(axis_direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳圆柱材料方向轴数据必须为有限数");
            return error->code;
        }
    }
    length = sqrt(axis_direction[0] * axis_direction[0] +
                  axis_direction[1] * axis_direction[1] +
                  axis_direction[2] * axis_direction[2]);
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳圆柱材料方向轴向退化或长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        geometry->material_axis_origin[i] = axis_origin[i];
        geometry->material_axis_direction[i] = axis_direction[i] / length;
    }
    geometry->material_cylindrical_defined = 1;
    return CCX_OK;
}

/*
 * 按壳截面材料方向索引设置壳几何材料局部基。
 * model：模型；element：壳单元；section：壳截面；geometry：壳几何；
 * error：错误对象。返回值：成功返回 CCX_OK；截面无方向时保持单位阵并
 * 返回 CCX_OK；方向查询失败或无效方向返回相应错误码。
 * 矩形常量方向和 *DISTRIBUTION 分布方向按单元查询有效方向，圆柱坐标系
 * 方向保存轴定义供逐积分点计算局部基。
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
    if (system == 2) {
        return ccx_shell_geometry_set_cylindrical_orientation(
            geometry, axis_origin, axis_direction, error);
    }
    if (system != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳单元材料方向坐标系类型不支持：%d", system);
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
 * 查询壳几何在给定整体坐标点处的材料旋转矩阵 Q。
 * geometry：壳几何；point_global：壳积分点整体坐标（仅圆柱方向使用）；
 * rotation：输出行主序 3x3 矩阵，rotation[a*3+j] 为材料局部轴 j 在壳局部
 * 坐标 a 方向的分量；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、圆柱方向缺少点坐标、点坐标非有限或
 * 径向基退化返回相应错误码。
 * 无方向与矩形/分布方向直接返回 geometry->material_axes（无方向为单位阵）；
 * 圆柱方向按点坐标构造整体材料轴 M：局部 1=径向、2=环向、3=轴向，径向取
 * 点到轴原点向量去除轴向分量后归一化，离轴长度小于 1e-10 时按旧程序选
 * 任意垂直单位向量作为局部 1 轴，局部 2 轴由轴向叉乘径向得到；再以壳几何
 * 局部轴与 M 构造 Q，即 Q[a][j] 为材料轴 j 在壳局部坐标 a 方向的余弦。
 */
int ccx_shell_geometry_material_rotation_at(
    const CcxShellGeometry *geometry, const double point_global[3],
    double rotation[9], CcxError *error)
{
    double e1[3];
    double e2[3];
    double e3[3];
    double offset[3];
    double axes[9];
    double dot;
    double length;
    int a;
    int j;
    int i;

    if (geometry == NULL || rotation == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳材料方向按点查询输入为空");
        return error->code;
    }
    if (!geometry->material_cylindrical_defined) {
        ccx_shell_geometry_material_rotation(geometry, rotation);
        return CCX_OK;
    }
    if (point_global == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "壳圆柱材料方向查询缺少积分点坐标");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        if (!isfinite(point_global[j])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳圆柱材料方向查询点坐标必须为有限数");
            return error->code;
        }
        e3[j] = geometry->material_axis_direction[j];
        offset[j] = point_global[j] - geometry->material_axis_origin[j];
    }
    dot = offset[0] * e3[0] + offset[1] * e3[1] + offset[2] * e3[2];
    for (j = 0; j < 3; ++j) {
        e1[j] = offset[j] - dot * e3[j];
    }
    length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    if (length < 1.0e-10) {
        if (fabs(e3[0]) > 1.0e-10) {
            e1[0] = -e3[1] / e3[0];
            e1[1] = 1.0;
            e1[2] = 0.0;
        } else if (fabs(e3[1]) > 1.0e-10) {
            e1[0] = 0.0;
            e1[1] = -e3[2] / e3[1];
            e1[2] = 1.0;
        } else {
            e1[0] = 1.0;
            e1[1] = 0.0;
            e1[2] = -e3[0] / e3[2];
        }
        length = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    }
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "壳圆柱材料方向径向基退化");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        e1[j] /= length;
    }
    e2[0] = e3[1] * e1[2] - e1[1] * e3[2];
    e2[1] = e3[2] * e1[0] - e1[2] * e3[0];
    e2[2] = e3[0] * e1[1] - e1[0] * e3[1];
    for (j = 0; j < 3; ++j) {
        axes[j * 3 + 0] = e1[j];
        axes[j * 3 + 1] = e2[j];
        axes[j * 3 + 2] = e3[j];
    }
    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            double value = 0.0;

            for (i = 0; i < 3; ++i) {
                value += geometry->axes[a][i] * axes[i * 3 + j];
            }
            rotation[a * 3 + j] = value;
        }
    }
    return CCX_OK;
}

/*
 * 计算壳局部坐标下的六分量热应变。
 * geometry：壳几何；material：含 *EXPANSION 的材料；delta_temperature：
 * 温差；point_global：积分点整体坐标（仅圆柱方向使用）；strain：输出壳
 * 局部坐标六分量热应变（Voigt xx,yy,zz,xy,xz,yz，剪应变为工程剪应变）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或旋转失败返回相应错误码。
 * 各向同性膨胀或截面无材料方向时直接使用材料轴热应变（与材料轴即壳局部
 * 轴一致）；ORTHO/ANISO 膨胀且截面有方向时用与刚度旋转相同的矩阵 Q 把
 * 材料轴热应变经张量旋转变换到壳局部坐标。
 */
int shell_thermal_strain(const CcxShellGeometry *geometry,
                         const CcxMaterial *material,
                         const double *point_global,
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
    if ((geometry->has_material_axes ||
         geometry->material_cylindrical_defined) &&
        !ccx_material_expansion_is_isotropic(material)) {
        double rotation[9];
        double rotated[6];

        status = ccx_shell_geometry_material_rotation_at(
            geometry, point_global, rotation, error);
        if (status != CCX_OK) {
            return status;
        }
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
