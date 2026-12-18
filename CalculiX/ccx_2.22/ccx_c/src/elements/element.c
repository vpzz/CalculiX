#include "element.h"

#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 计算两节点桁架单元的几何量：长度和由节点 1 指向节点 2 的单位方向。
 * node1、node2：两端节点坐标；geometry：输出几何量；error：错误对象。
 * 返回值：成功返回 CCX_OK，零长度或非有限几何返回 CCX_ERR_INPUT。
 */
int ccx_truss_geometry(const double node1[3], const double node2[3],
                       CcxTrussGeometry *geometry, CcxError *error)
{
    double delta[3];
    double length;

    delta[0] = node2[0] - node1[0];
    delta[1] = node2[1] - node1[1];
    delta[2] = node2[2] - node1[2];
    length = sqrt(delta[0] * delta[0] + delta[1] * delta[1] +
                  delta[2] * delta[2]);
    if (!(length > 0.0) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "桁架单元长度无效");
        return error->code;
    }
    geometry->length = length;
    geometry->direction[0] = delta[0] / length;
    geometry->direction[1] = delta[1] / length;
    geometry->direction[2] = delta[2] / length;
    return CCX_OK;
}

/*
 * 计算二维桁架单元在 x-y 平面内的几何量。
 * node1、node2：两端节点坐标，z 坐标必须为零；geometry：输出长度和
 * x-y 平面单位方向（direction[2] 置零）；error：错误对象。
 * 返回值：成功返回 CCX_OK；节点 z 坐标非零、长度为零或非有限返回
 * CCX_ERR_INPUT。
 */
int ccx_truss_2d_geometry(const double node1[3], const double node2[3],
                          CcxTrussGeometry *geometry, CcxError *error)
{
    double delta[2];
    double length;

    if (fabs(node1[2]) > 1.0e-9 || fabs(node2[2]) > 1.0e-9) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "T2D2 为 x-y 平面二维桁架，节点 z 坐标必须为零");
        return error->code;
    }
    delta[0] = node2[0] - node1[0];
    delta[1] = node2[1] - node1[1];
    length = sqrt(delta[0] * delta[0] + delta[1] * delta[1]);
    if (!(length > 0.0) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "二维桁架单元长度无效");
        return error->code;
    }
    geometry->length = length;
    geometry->direction[0] = delta[0] / length;
    geometry->direction[1] = delta[1] / length;
    geometry->direction[2] = 0.0;
    return CCX_OK;
}

/*
 * 计算二维桁架单元 4x4 整体刚度矩阵，自由度为两端节点的 x、y 位移。
 * geometry：x-y 平面桁架几何；material：线弹性材料；area：截面面积；
 * stiffness：输出按行存放的 4x4 刚度矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK；几何、材料或面积无效返回相应错误码。
 */
int ccx_truss_2d_stiffness(const CcxTrussGeometry *geometry,
                           const CcxMaterial *material, double area,
                           double stiffness[16], CcxError *error)
{
    double local[4];
    double k;
    int i;
    int j;
    int status;

    status = ccx_truss_local_stiffness(geometry, material, area, local, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(stiffness, 0, 16 * sizeof(*stiffness));
    k = local[0];
    for (i = 0; i < 2; ++i) {
        for (j = 0; j < 2; ++j) {
            double value = k * geometry->direction[i] * geometry->direction[j];

            stiffness[i * 4 + j] = value;
            stiffness[i * 4 + (2 + j)] = -value;
            stiffness[(2 + i) * 4 + j] = -value;
            stiffness[(2 + i) * 4 + (2 + j)] = value;
        }
    }
    return CCX_OK;
}

/*
 * 计算桁架单元 2x2 局部轴向刚度矩阵。
 * geometry：单元几何量；material：线弹性材料；area：截面面积；
 * stiffness：输出按行存放的 2x2 刚度矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_truss_local_stiffness(const CcxTrussGeometry *geometry,
                              const CcxMaterial *material, double area,
                              double stiffness[4], CcxError *error)
{
    double k;

    if (geometry == NULL || !(geometry->length > 0.0) ||
        !isfinite(geometry->length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架几何长度无效");
        return error->code;
    }
    if (material == NULL || !material->elastic_defined ||
        !(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架材料缺少线弹性定义");
        return error->code;
    }
    if (!(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架截面面积无效");
        return error->code;
    }
    if (material->expansion_defined &&
        material->expansion_type != CCX_EXPANSION_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "桁架单元不支持各向异性热膨胀");
        return error->code;
    }
    k = material->young * area / geometry->length;
    stiffness[0] = k;
    stiffness[1] = -k;
    stiffness[2] = -k;
    stiffness[3] = k;
    return CCX_OK;
}

/*
 * 计算桁架单元 6x6 整体坐标刚度矩阵，自由度为两端节点的 x、y、z 位移。
 * geometry：单元几何量；material：线弹性材料；area：截面面积；
 * stiffness：输出按行存放的 6x6 刚度矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_truss_stiffness(const CcxTrussGeometry *geometry,
                        const CcxMaterial *material, double area,
                        double stiffness[36], CcxError *error)
{
    double local[4];
    double k;
    int i;
    int j;
    int status;

    status = ccx_truss_local_stiffness(geometry, material, area, local, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(stiffness, 0, 36 * sizeof(*stiffness));
    k = local[0];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            stiffness[i * 6 + j] =
                k * geometry->direction[i] * geometry->direction[j];
            stiffness[i * 6 + (3 + j)] =
                -stiffness[i * 6 + j];
            stiffness[(3 + i) * 6 + j] =
                -stiffness[i * 6 + j];
            stiffness[(3 + i) * 6 + (3 + j)] =
                stiffness[i * 6 + j];
        }
    }
    return CCX_OK;
}

/*
 * 计算两节点桁架的一致质量矩阵，包含三个平移方向。
 * geometry：桁架几何；material：含密度的材料；area：截面面积；
 * mass：输出 6x6 整体质量矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少密度或输入无效返回相应错误码。
 */
int ccx_truss_mass(const CcxTrussGeometry *geometry, const CcxMaterial *material,
                   double area, double mass[36], CcxError *error)
{
    double factor;
    int i;

    if (geometry == NULL || material == NULL || mass == NULL ||
        !(geometry->length > 0.0) || !(area > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架质量矩阵输入无效");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "质量矩阵需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    memset(mass, 0, 36 * sizeof(*mass));
    factor = material->density * area * geometry->length / 6.0;
    for (i = 0; i < 3; ++i) {
        mass[i * 6 + i] = 2.0 * factor;
        mass[i * 6 + (3 + i)] = factor;
        mass[(3 + i) * 6 + i] = factor;
        mass[(3 + i) * 6 + (3 + i)] = 2.0 * factor;
    }
    return CCX_OK;
}

/*
 * 计算桁架单元由轴力产生的几何刚度矩阵。
 * geometry：桁架几何；axial_force：轴向力，拉为正、压为负；
 * stiffness：输出 6x6 整体几何刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_truss_geometric_stiffness(const CcxTrussGeometry *geometry,
                                  double axial_force, double stiffness[36],
                                  CcxError *error)
{
    double factor;
    double projector[3][3];
    int i;
    int j;

    if (geometry == NULL || stiffness == NULL ||
        !(geometry->length > 0.0) || !isfinite(axial_force)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架几何刚度输入无效");
        return error->code;
    }
    factor = axial_force / geometry->length;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            projector[i][j] = (i == j ? 1.0 : 0.0) -
                              geometry->direction[i] *
                                  geometry->direction[j];
        }
    }
    memset(stiffness, 0, 36 * sizeof(*stiffness));
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double value = factor * projector[i][j];
            stiffness[i * 6 + j] += value;
            stiffness[i * 6 + (3 + j)] -= value;
            stiffness[(3 + i) * 6 + j] -= value;
            stiffness[(3 + i) * 6 + (3 + j)] += value;
        }
    }
    return CCX_OK;
}

/*
 * 由轴向应变计算桁架轴向应力和整体坐标下的对称应力张量。
 * geometry：单元几何量；material：线弹性材料；axial_strain：轴向应变；
 * stress：输出六个分量，顺序为 xx、yy、zz、xy、xz、yz；
 * axial_stress：输出轴向应力；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_truss_stress(const CcxTrussGeometry *geometry, const CcxMaterial *material,
                     double axial_strain, double stress[6], double *axial_stress,
                     CcxError *error)
{
    double tangent;
    double axial;
    double n0;
    double n1;
    double n2;
    int status;

    if (geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架几何为空");
        return error->code;
    }
    status = ccx_elastic_axial(material, axial_strain, &axial, &tangent, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)tangent;
    n0 = geometry->direction[0];
    n1 = geometry->direction[1];
    n2 = geometry->direction[2];
    stress[0] = axial * n0 * n0;
    stress[1] = axial * n1 * n1;
    stress[2] = axial * n2 * n2;
    stress[3] = axial * n0 * n1;
    stress[4] = axial * n0 * n2;
    stress[5] = axial * n1 * n2;
    if (axial_stress != NULL) {
        *axial_stress = axial;
    }
    return CCX_OK;
}

/*
 * 计算两节点桁架由节点温度变化产生的等效节点热载荷。
 * geometry：桁架几何；material：含热膨胀系数的材料；area：截面积；
 * nodal_temperature_change：两个节点的温差；load：输出 6 分量整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，材料或温度无效返回错误码。
 */
int ccx_truss_thermal_load(const CcxTrussGeometry *geometry,
                           const CcxMaterial *material, double area,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error)
{
    double delta_temperature;
    double thermal_strain[6];
    double axial_force;
    int i;
    int status;

    if (geometry == NULL || material == NULL ||
        nodal_temperature_change == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架温度载荷输入为空");
        return error->code;
    }
    if (!(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架截面面积无效");
        return error->code;
    }
    delta_temperature = 0.5 * (nodal_temperature_change[0] +
                               nodal_temperature_change[1]);
    status = ccx_elastic_thermal_strain(material, delta_temperature,
                                        thermal_strain, error);
    if (status != CCX_OK) {
        return status;
    }
    axial_force = material->young * area * thermal_strain[0];
    memset(load, 0, 6 * sizeof(*load));
    for (i = 0; i < 3; ++i) {
        load[i] = -axial_force * geometry->direction[i];
        load[3 + i] = axial_force * geometry->direction[i];
    }
    return CCX_OK;
}

/*
 * 计算两节点桁架单元离心体力对应的整体一致等效节点力。
 * node_coordinates：两个节点的整体参考坐标；geometry：桁架几何；
 * material：含正密度的材料；area：截面面积；omega_squared：角速度平方 ω²；
 * center：旋转轴上参考点；axis：旋转轴方向向量，函数内部归一化；
 * load：输出长度 6 的整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、密度、面积、ω² 或轴向无效返回相应错误码。
 * 沿桁架轴线按 2 点高斯积分 ∫ N_i ρ A ω² r_perp ds，r_perp 为当前点到旋转轴
 * 的垂直向量；两节点载荷覆盖三个平移方向，不产生转角自由度载荷。
 */
int ccx_truss_centrifugal_load(const double node_coordinates[2][3],
                               const CcxTrussGeometry *geometry,
                               const CcxMaterial *material, double area,
                               double omega_squared, const double center[3],
                               const double axis[3], double *load,
                               CcxError *error)
{
    static const double gauss[2] = {-0.57735026918962576451,
                                    0.57735026918962576451};
    double normalized[3];
    double norm;
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    double shape[2];
    double jacobian;
    int g;
    int node;
    int a;
    int i;

    if (geometry == NULL || material == NULL || node_coordinates == NULL ||
        center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架离心载荷输入为空");
        return error->code;
    }
    if (!(geometry->length > 0.0) || !isfinite(geometry->length) ||
        !(area > 0.0) || !isfinite(area)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架离心载荷几何或面积无效");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "桁架离心载荷需要材料定义正的 *DENSITY");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "桁架离心载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i]) || !isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "桁架离心载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "桁架离心载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    memset(load, 0, 6 * sizeof(*load));
    jacobian = 0.5 * geometry->length;
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        shape[0] = 0.5 * (1.0 - xi);
        shape[1] = 0.5 * (1.0 + xi);
        for (a = 0; a < 3; ++a) {
            point[a] = shape[0] * node_coordinates[0][a] +
                       shape[1] * node_coordinates[1][a];
        }
        projection = 0.0;
        for (a = 0; a < 3; ++a) {
            relative[a] = point[a] - center[a];
            projection += relative[a] * normalized[a];
        }
        for (a = 0; a < 3; ++a) {
            body_force[a] = material->density * omega_squared *
                            (relative[a] - projection * normalized[a]);
        }
        for (node = 0; node < 2; ++node) {
            for (a = 0; a < 3; ++a) {
                load[node * 3 + a] +=
                    shape[node] * body_force[a] * area * jacobian;
            }
        }
    }
    return CCX_OK;
}
