/*
 * 梁单元：beam_loads 源文件。
 */

#include "beam_internal.h"

/*
 * 计算梁单元重心轴上沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面，可为 NULL 表示
 * 零偏移；local_axis：1 或 2，表示局部 n1 或 n2 方向；magnitude：单位长度载荷，
 * 正号沿该局部轴正方向；load：输出整体节点载荷（累加），长度 6*node_count；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 载荷施加在重心轴后经 T^T 变换到参考轴自由度，产生附加节点力矩。
 */
static int beam_distributed_load_internal(CcxElementType type,
                                          const CcxBeamGeometry *geometry,
                                          const CcxSection *section,
                                          int local_axis, double magnitude,
                                          double *load, CcxError *error)
{
    double local[18];
    double global[18];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    int n = geometry->node_count;
    int g;
    int i;
    int slot;
    int status;

    (void)type;
    if (local_axis != 1 && local_axis != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷方向必须为 1 或 2");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷必须为有限数");
        return error->code;
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (i = 0; i < n; ++i) {
            slot = i * 6 + (local_axis == 1 ? 1 : 2);
            local[slot] += shape[i] * magnitude * jacobian;
        }
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算零偏移梁单元沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32；geometry：梁几何；local_axis：1 或 2，表示局部 n1 或 n2 方向；
 * magnitude：单位长度载荷；load：输出整体节点载荷（累加）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_distributed_load(CcxElementType type,
                              const CcxBeamGeometry *geometry, int local_axis,
                              double magnitude, double *load, CcxError *error)
{
    return beam_distributed_load_internal(type, geometry, NULL, local_axis,
                                          magnitude, load, error);
}

/*
 * 计算给定梁截面（含重心偏移）沿局部 1 或 2 方向的均布载荷等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * local_axis：1 或 2，表示局部 n1 或 n2 方向；magnitude：单位长度载荷；
 * load：输出整体节点载荷（累加）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_distributed_load_section(CcxElementType type,
                                      const CcxBeamGeometry *geometry,
                                      const CcxSection *section,
                                      int local_axis, double magnitude,
                                      double *load, CcxError *error)
{
    return beam_distributed_load_internal(type, geometry, section, local_axis,
                                          magnitude, load, error);
}

/*
 * 计算梁单元重力体力等效节点力。
 * type：B31/B32；geometry：梁几何；section：梁截面；density：材料密度；
 * acceleration：整体坐标加速度向量（已含幅值和方向）；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_beam_gravity_load(CcxElementType type, const CcxBeamGeometry *geometry,
                          const CcxSection *section, double density,
                          const double acceleration[3], double *load,
                          CcxError *error)
{
    double local_acceleration[3] = {0.0, 0.0, 0.0};
    double line_force[3] = {0.0, 0.0, 0.0};
    double local[18];
    double global[18];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    double area = section->area;
    int n = geometry->node_count;
    int g;
    int i;
    int k;

    (void)type;
    if (!(area > 0.0) || !(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁重力需要有效的截面面积和密度");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        local_acceleration[k] =
            geometry->axes[k][0] * acceleration[0] +
            geometry->axes[k][1] * acceleration[1] +
            geometry->axes[k][2] * acceleration[2];
        line_force[k] = density * area * local_acceleration[k];
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] += shape[i] * line_force[k] * jacobian;
            }
        }
    }
    {
        int status = beam_apply_offset_load(section, n, local, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算梁单元离心体力对应的整体一致等效节点力。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * node_coordinates：梁节点整体参考坐标；density：材料密度；
 * omega_squared：角速度平方 ω²；center：旋转轴上参考点；
 * axis：旋转轴方向向量，函数内部归一化；load：输出整体节点载荷（累加）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、面积、密度、ω² 或轴向无效返回错误码。
 * 沿梁重心轴按与既有分布载荷/重力相同的形函数和两点高斯积分得到一致节点力
 * ∫ N_i (ρ A ω² r_perp) ds；积分点位置计入重心相对参考轴的偏移向量，
 * 再经 T^T 变换为参考轴自由度载荷；零偏移时退化为只装配平移自由度载荷。
 */
int ccx_beam_centrifugal_load(CcxElementType type,
                              const CcxBeamGeometry *geometry,
                              const CcxSection *section,
                              const double node_coordinates[][3],
                              double density, double omega_squared,
                              const double center[3], const double axis[3],
                              double *load, CcxError *error)
{
    double local[18];
    double global[18];
    double normalized[3];
    double shape[3];
    double gauss[2] = {-CCX_BEAM_GAUSS_POINT, CCX_BEAM_GAUSS_POINT};
    double area;
    double norm;
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    double local_force[3];
    double r1 = 0.0;
    double r2 = 0.0;
    double centroid_shift[3] = {0.0, 0.0, 0.0};
    int n;
    int g;
    int i;
    int k;
    int status;

    (void)type;
    if (geometry == NULL || section == NULL || node_coordinates == NULL ||
        center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁离心载荷输入为空");
        return error->code;
    }
    area = section->area;
    if (!(area > 0.0) || !isfinite(area) ||
        !(geometry->length > 0.0) || !isfinite(geometry->length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁离心载荷需要有效的截面面积和梁长度");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "梁离心载荷需要正的材料密度");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁离心载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i]) || !isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "梁离心载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁离心载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    n = geometry->node_count;
    if (n != 2 && n != 3) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁节点数量无效");
        return error->code;
    }
    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }
    for (k = 0; k < 3; ++k) {
        centroid_shift[k] = r1 * geometry->axes[1][k] +
                            r2 * geometry->axes[2][k];
    }
    memset(local, 0, sizeof(local));
    for (g = 0; g < 2; ++g) {
        double xi = gauss[g];
        double jacobian = 0.5 * geometry->length;
        if (n == 2) {
            shape[0] = 0.5 * (1.0 - xi);
            shape[1] = 0.5 * (1.0 + xi);
        } else {
            shape[0] = 0.5 * xi * (xi - 1.0);
            shape[1] = 1.0 - xi * xi;
            shape[2] = 0.5 * xi * (xi + 1.0);
        }
        for (k = 0; k < 3; ++k) {
            point[k] = 0.0;
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                point[k] += shape[i] * node_coordinates[i][k];
            }
        }
        for (k = 0; k < 3; ++k) {
            point[k] += centroid_shift[k];
        }
        projection = 0.0;
        for (k = 0; k < 3; ++k) {
            relative[k] = point[k] - center[k];
            projection += relative[k] * normalized[k];
        }
        for (k = 0; k < 3; ++k) {
            body_force[k] = density * area * omega_squared *
                            (relative[k] - projection * normalized[k]);
        }
        for (k = 0; k < 3; ++k) {
            local_force[k] = geometry->axes[k][0] * body_force[0] +
                             geometry->axes[k][1] * body_force[1] +
                             geometry->axes[k][2] * body_force[2];
        }
        for (i = 0; i < n; ++i) {
            for (k = 0; k < 3; ++k) {
                local[i * 6 + k] +=
                    shape[i] * local_force[k] * jacobian;
            }
        }
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, global);
    for (i = 0; i < n * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算梁单元由节点温度变化产生的等效轴向热载荷。
 * type：B31/B32/B31R/B32R；geometry：梁几何；section：梁截面；
 * material：含热膨胀系数的材料；nodal_temperature_change：节点温差；
 * load：输出整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入或材料无效返回相应错误码。
 * 温度沿单元按形函数加权平均；只有轴向热膨胀产生等效节点力。
 */
int ccx_beam_thermal_load(CcxElementType type,
                          const CcxBeamGeometry *geometry,
                          const CcxSection *section,
                          const CcxMaterial *material,
                          const double nodal_temperature_change[],
                          double *load, CcxError *error)
{
    double delta_temperature;
    double thermal_strain[6];
    double local[18];
    double area = 0.0;
    double inertia1 = 0.0;
    double inertia2 = 0.0;
    double torsion = 0.0;
    double shear_area = 0.0;
    double axial_force;
    int n;
    int status;

    (void)type;
    if (geometry == NULL || section == NULL || material == NULL ||
        nodal_temperature_change == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁温度载荷输入为空");
        return error->code;
    }
    if (material->expansion_defined &&
        material->expansion_type != CCX_EXPANSION_ISOTROPIC) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁单元不支持各向异性热膨胀");
        return error->code;
    }
    status = beam_section_properties(section, material, &area, &inertia1,
                                     &inertia2, &torsion, &shear_area, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)inertia1;
    (void)inertia2;
    (void)torsion;
    (void)shear_area;
    n = geometry->node_count;
    if (n == 2) {
        delta_temperature = 0.5 * (nodal_temperature_change[0] +
                                   nodal_temperature_change[1]);
    } else {
        delta_temperature = (nodal_temperature_change[0] +
                             4.0 * nodal_temperature_change[1] +
                             nodal_temperature_change[2]) / 6.0;
    }
    status = ccx_elastic_thermal_strain(material, delta_temperature,
                                        thermal_strain, error);
    if (status != CCX_OK) {
        return status;
    }
    axial_force = material->young * area * thermal_strain[0];
    memset(local, 0, sizeof(local));
    if (n == 2) {
        local[0] = -axial_force;
        local[6] = axial_force;
    } else {
        local[0] = -axial_force;
        local[6] = 0.0;
        local[12] = axial_force;
    }
    status = beam_apply_offset_load(section, n, local, error);
    if (status != CCX_OK) {
        return status;
    }
    ccx_beam_local_to_global(geometry, local, load);
    return CCX_OK;
}
