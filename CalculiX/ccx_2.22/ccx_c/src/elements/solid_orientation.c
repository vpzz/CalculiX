/*
 * 实体单元：solid_orientation 源文件，负责材料方向设置、方向兼容校验、
 * 按点方向基计算与完整 6x6 材料矩阵旋转。
 */

#include "solid_internal.h"

/*
 * 判断行主序 3x3 方向余弦是否满足二维平面实体的兼容约束。
 * axes：行主序方向余弦，第 j 列为局部轴 j 在整体坐标中的单位向量。
 * 返回值：局部 1、2 轴位于整体 x-y 平面内且局部 3 轴沿整体 z 轴
 * （允许正负方向）返回 1，否则返回 0。
 */
static int solid_orientation_axes_in_plane(const double axes[9])
{
    int j;

    for (j = 0; j < 9; ++j) {
        if (!isfinite(axes[j])) {
            return 0;
        }
    }
    if (fabs(axes[2]) > CCX_SOLID_ORIENTATION_TOL ||
        fabs(axes[5]) > CCX_SOLID_ORIENTATION_TOL ||
        fabs(axes[6]) > CCX_SOLID_ORIENTATION_TOL ||
        fabs(axes[7]) > CCX_SOLID_ORIENTATION_TOL ||
        fabs(fabs(axes[8]) - 1.0) > CCX_SOLID_ORIENTATION_TOL) {
        return 0;
    }
    return 1;
}

/*
 * 为实体单元几何设置材料方向变换矩阵。
 * geometry：实体单元几何；axes：行主序 3x3 方向余弦，第 j 列为局部轴 j 在
 * 整体坐标中的单位向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、方向余弦非有限、二维平面方向偏离
 * x-y 平面或轴对称实体使用非圆柱方向返回相应错误码。
 * 函数复制方向余弦并置位材料方向标记；各向同性材料不使用该方向，各向异性
 * 和正交各向异性材料在形成整体刚度矩阵时按该方向旋转局部矩阵。二维平面
 * 实体要求局部 1、2 轴在整体 x-y 平面内且局部 3 轴沿整体 z；轴对称实体
 * 不支持矩形/分布方向。
 */
int ccx_solid_geometry_set_orientation(CcxSolidGeometry *geometry,
                                       const double axes[9],
                                       CcxError *error)
{
    int i;

    if (geometry == NULL || axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料方向输入为空");
        return error->code;
    }
    for (i = 0; i < 9; ++i) {
        if (!isfinite(axes[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "实体材料方向余弦必须为有限数");
            return error->code;
        }
    }
    if (geometry->dimension == 2) {
        if (ccx_element_type_is_axisymmetric(geometry->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "轴对称实体只支持圆柱坐标系材料方向，不支持矩形或"
                          "分布方向");
            return error->code;
        }
        if (!solid_orientation_axes_in_plane(axes)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维平面实体的材料方向必须使局部 1、2 轴位于整体 "
                          "x-y 平面内且局部 3 轴沿整体 z 轴");
            return error->code;
        }
    }
    for (i = 0; i < 9; ++i) {
        geometry->material_rotation[i] = axes[i];
    }
    geometry->material_rotation_defined = 1;
    return CCX_OK;
}

/*
 * 为实体单元几何设置圆柱坐标系材料方向轴定义。
 * geometry：实体单元几何；axis_origin：圆柱轴线上一点（整体坐标）；
 * axis_direction：圆柱轴向向量，函数内归一化；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、数据非有限、方向退化、已设置其他
 * 材料方向，或二维/轴对称方向轴与整体轴约束不符返回相应错误码。
 * 二维平面实体的圆柱轴必须平行整体 z 轴；轴对称实体的圆柱轴必须平行
 * 整体 y 轴且轴原点位于整体 y 轴上。函数保存归一化轴向并置位圆柱方向
 * 标记；各积分点的局部径向、环向和轴向由 ccx_solid_orientation_axes_at
 * 按该点整体坐标计算。
 */
int ccx_solid_geometry_set_cylindrical_orientation(
    CcxSolidGeometry *geometry, const double axis_origin[3],
    const double axis_direction[3], CcxError *error)
{
    double normalized[3];
    double length;
    int i;

    if (geometry == NULL || axis_origin == NULL || axis_direction == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "圆柱材料方向输入为空");
        return error->code;
    }
    if (geometry->material_rotation_defined ||
        geometry->material_cylindrical_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "实体材料方向已经定义，不能重复设置");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis_origin[i]) || !isfinite(axis_direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "圆柱材料方向轴数据必须为有限数");
            return error->code;
        }
    }
    length = sqrt(axis_direction[0] * axis_direction[0] +
                  axis_direction[1] * axis_direction[1] +
                  axis_direction[2] * axis_direction[2]);
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "圆柱材料方向轴向退化或长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis_direction[i] / length;
    }
    if (geometry->dimension == 2) {
        if (ccx_element_type_is_axisymmetric(geometry->type)) {
            if (fabs(normalized[0]) > CCX_SOLID_ORIENTATION_TOL ||
                fabs(normalized[2]) > CCX_SOLID_ORIENTATION_TOL ||
                fabs(fabs(normalized[1]) - 1.0) >
                    CCX_SOLID_ORIENTATION_TOL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "轴对称实体的圆柱材料方向轴必须平行整体 y 轴"
                              "（对称轴）");
                return error->code;
            }
            if (fabs(axis_origin[0]) > CCX_SOLID_ORIENTATION_TOL ||
                fabs(axis_origin[2]) > CCX_SOLID_ORIENTATION_TOL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "轴对称实体的圆柱材料方向轴原点必须位于整体 "
                              "y 轴（对称轴）上");
                return error->code;
            }
        } else if (fabs(normalized[0]) > CCX_SOLID_ORIENTATION_TOL ||
                   fabs(normalized[1]) > CCX_SOLID_ORIENTATION_TOL ||
                   fabs(fabs(normalized[2]) - 1.0) >
                       CCX_SOLID_ORIENTATION_TOL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维平面实体的圆柱材料方向轴必须平行整体 z 轴");
            return error->code;
        }
    }
    for (i = 0; i < 3; ++i) {
        geometry->material_axis_origin[i] = axis_origin[i];
        geometry->material_axis_direction[i] = normalized[i];
    }
    geometry->material_cylindrical_defined = 1;
    return CCX_OK;
}

/*
 * 计算给定整体坐标点处的材料方向正交基。
 * geometry：实体单元几何；point：整体坐标；axes：输出行主序 3x3 方向余弦，
 * 第 j 列为局部轴 j 在整体坐标中的单位向量；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空或非有限、圆柱方向缺少坐标返回相应
 * 错误码；点在圆柱轴上或离轴不足 1e-10 时按旧程序选取与轴向垂直的任意
 * 单位向量作为局部 1 轴，局部 2 轴由 e3 叉乘 e1 得到。
 * 矩形方向直接返回 geometry->material_rotation；圆柱方向的局部 1、2、3 轴
 * 依次为径向、环向、轴向，径向取从轴上原点指向该点的向量在垂直于轴向
 * 平面上的投影并归一化，轴向由轴定义归一化得到。
 */
int ccx_solid_orientation_axes_at(const CcxSolidGeometry *geometry,
                                  const double point[3], double axes[9],
                                  CcxError *error)
{
    double e1[3];
    double e2[3];
    double e3[3];
    double offset[3];
    double dot;
    double length;
    int j;

    if (geometry == NULL || point == NULL || axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料方向按点查询输入为空");
        return error->code;
    }
    if (!geometry->material_cylindrical_defined) {
        for (j = 0; j < 9; ++j) {
            axes[j] = geometry->material_rotation[j];
        }
        return CCX_OK;
    }
    for (j = 0; j < 3; ++j) {
        if (!isfinite(point[j])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "圆柱材料方向查询点坐标必须为有限数");
            return error->code;
        }
        e3[j] = geometry->material_axis_direction[j];
        offset[j] = point[j] - geometry->material_axis_origin[j];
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
                      "圆柱材料方向径向基退化");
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
    return CCX_OK;
}

/*
 * 按温度求各向异性材料局部刚度并旋转到整体坐标系。
 * geometry：实体几何（提供矩形方向矩阵或圆柱轴定义）；material：各向异性
 * 弹性材料；temperature：积分点温度；point_coordinates：积分点整体坐标，
 * 圆柱方向必需；full_matrix：输出整体坐标 6x6 矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，温度插值/方向旋转失败或圆柱方向缺少坐标返回
 * 相应错误码。温度相关材料先按温度取完整局部矩阵再旋转；无材料方向时
 * 直接返回局部矩阵。
 */
int solid_material_full_matrix(const CcxSolidGeometry *geometry,
                               const CcxMaterial *material,
                               double temperature,
                               const double point_coordinates[3],
                               double full_matrix[36], CcxError *error)
{
    double local_matrix[36];
    double axes[9];
    int status;

    if (geometry == NULL || material == NULL || full_matrix == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料矩阵方向旋转输入为空");
        return error->code;
    }
    status = ccx_material_elastic_matrix_temperature(
        material, temperature, local_matrix, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!geometry->material_cylindrical_defined &&
        !geometry->material_rotation_defined) {
        memcpy(full_matrix, local_matrix, sizeof(local_matrix));
        return CCX_OK;
    }
    if (geometry->material_cylindrical_defined) {
        if (point_coordinates == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "圆柱材料方向需要积分点整体坐标");
            return error->code;
        }
        status = ccx_solid_orientation_axes_at(
            geometry, point_coordinates, axes, error);
        if (status != CCX_OK) {
            return status;
        }
        return ccx_elastic_matrix_rotate(local_matrix, axes, full_matrix,
                                         error);
    }
    return ccx_elastic_matrix_rotate(local_matrix,
                                     geometry->material_rotation,
                                     full_matrix, error);
}
