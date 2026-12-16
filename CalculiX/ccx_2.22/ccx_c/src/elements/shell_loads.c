/*
 * 壳单元：shell_loads 源文件。
 */

#include "shell_internal.h"

/*
 * 计算壳单元法向均布压力的等效节点力。
 * geometry：壳几何；pressure：压力，正号沿壳法向反方向；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_pressure_load(const CcxShellGeometry *geometry, double pressure,
                            double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int count = 0;
    int p;
    int i;
    int status;

    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳压力必须为有限数");
        return error->code;
    }
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < geometry->node_count; ++i) {
            local[i * 6 + 2] += -pressure * shape[i] *
                                points[p].weight * jacobian;
        }
    }
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元在变形后中面上的随动压力等效节点力及一致载荷切线。
 * geometry：壳参考几何（局部基、原点、节点面内坐标与单元类型）；
 * nodal_displacement：当前节点局部位移数组，长度 node_count*6，平移分量
 * 决定当前中面节点位置，转动分量不改变中面位置，传 NULL 表示零位移；
 * pressure：压力值，正号沿变形后壳法向反方向，与参考构型壳压力符号一致；
 * load：输出整体节点力，长度 node_count*6；
 * stiffness：可选输出切线矩阵，行主序 node_count*6 阶，等于 -df_ext/du；
 * symmetrize_stiffness：非零时把切线对称化为 (K+K^T)/2；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入为空、压力非有限、单元类型不支持或几何
 * 坐标非有限返回相应错误码。
 * 当前面微元由变形后节点坐标的等参切向量叉积 a1×a2 表示，节点力为
 * -p ∫ N_i (a1×a2) dξdη；载荷切线由叉积对节点坐标的导数解析求得。
 * 压力只作用在中面平移自由度，不产生转角自由度载荷，厚度、偏移和复合
 * 层数据不影响压强积分与当前中面几何。
 */
int ccx_shell_pressure_load_follower(
    const CcxShellGeometry *geometry, const double *nodal_displacement,
    double pressure, double *load, double *stiffness,
    int symmetrize_stiffness, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double current[CCX_MAX_ELEMENT_NODES][3];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dnatural[CCX_MAX_ELEMENT_NODES][2];
    double reference[3];
    double first[3];
    double second[3];
    double area_normal[3];
    double cross1[3];
    double cross2[3];
    double weight;
    double factor;
    double base;
    double derivative;
    double average;
    double r;
    double s;
    int node_count;
    int dof_count;
    int count = 0;
    int p;
    int i;
    int j;
    int m;
    int a;

    if (geometry == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳随动压力载荷输入为空");
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳随动压力必须为有限数");
        return error->code;
    }
    node_count = geometry->node_count;
    dof_count = node_count * 6;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    if (stiffness != NULL) {
        memset(stiffness, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    }
    for (i = 0; i < node_count; ++i) {
        for (a = 0; a < 3; ++a) {
            reference[a] =
                geometry->origin[a] +
                geometry->node_xy[i][0] * geometry->axes[0][a] +
                geometry->node_xy[i][1] * geometry->axes[1][a];
            current[i][a] = reference[a];
            if (nodal_displacement != NULL) {
                current[i][a] += nodal_displacement[i * 6 + a];
            }
            if (!isfinite(current[i][a])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳随动压力当前节点坐标包含非有限数");
                return error->code;
            }
        }
    }
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        r = points[p].natural[0];
        s = points[p].natural[1];
        shell_shape_natural(geometry, r, s, shape, dnatural);
        for (a = 0; a < 3; ++a) {
            first[a] = 0.0;
            second[a] = 0.0;
        }
        for (i = 0; i < node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                first[a] += dnatural[i][0] * current[i][a];
                second[a] += dnatural[i][1] * current[i][a];
            }
        }
        area_normal[0] =
            first[1] * second[2] - first[2] * second[1];
        area_normal[1] =
            first[2] * second[0] - first[0] * second[2];
        area_normal[2] =
            first[0] * second[1] - first[1] * second[0];
        for (a = 0; a < 3; ++a) {
            if (!isfinite(area_normal[a])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳随动压力当前面法向包含非有限数");
                return error->code;
            }
        }
        weight = points[p].weight;
        for (i = 0; i < node_count; ++i) {
            factor = -pressure * shape[i] * weight;
            load[i * 6 + 0] += factor * area_normal[0];
            load[i * 6 + 1] += factor * area_normal[1];
            load[i * 6 + 2] += factor * area_normal[2];
        }
        if (stiffness == NULL) {
            continue;
        }
        for (m = 0; m < 3; ++m) {
            if (m == 0) {
                cross1[0] = 0.0;
                cross1[1] = -second[2];
                cross1[2] = second[1];
                cross2[0] = 0.0;
                cross2[1] = first[2];
                cross2[2] = -first[1];
            } else if (m == 1) {
                cross1[0] = second[2];
                cross1[1] = 0.0;
                cross1[2] = -second[0];
                cross2[0] = -first[2];
                cross2[1] = 0.0;
                cross2[2] = first[0];
            } else {
                cross1[0] = -second[1];
                cross1[1] = second[0];
                cross1[2] = 0.0;
                cross2[0] = first[1];
                cross2[1] = -first[0];
                cross2[2] = 0.0;
            }
            for (i = 0; i < node_count; ++i) {
                base = pressure * shape[i] * weight;
                for (j = 0; j < node_count; ++j) {
                    for (a = 0; a < 3; ++a) {
                        derivative = dnatural[j][0] * cross1[a] +
                                     dnatural[j][1] * cross2[a];
                        stiffness[((size_t)i * 6 + (size_t)a) *
                                      (size_t)dof_count +
                                  (size_t)j * 6 + (size_t)m] +=
                            base * derivative;
                    }
                }
            }
        }
    }
    if (stiffness != NULL && symmetrize_stiffness) {
        for (i = 0; i < dof_count; ++i) {
            for (j = i + 1; j < dof_count; ++j) {
                average =
                    0.5 * (stiffness[(size_t)i * (size_t)dof_count +
                                     (size_t)j] +
                           stiffness[(size_t)j * (size_t)dof_count +
                                     (size_t)i]);
                stiffness[(size_t)i * (size_t)dof_count + (size_t)j] =
                    average;
                stiffness[(size_t)j * (size_t)dof_count + (size_t)i] =
                    average;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算壳单元重力等效节点力。
 * geometry：壳几何；density：材料密度；acceleration：整体加速度向量（含幅值）；
 * load：输出整体节点载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_shell_gravity_load(const CcxShellGeometry *geometry, double density,
                           const double acceleration[3], double *load,
                           CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double local_acceleration[3] = {0.0, 0.0, 0.0};
    double area_density = 0.0;
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double jacobian;
    int count = 0;
    int p;
    int i;
    int k;
    int status;

    if (!geometry->composite) {
        if (!(density > 0.0) || !isfinite(density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "壳重力需要正的有限密度");
            return error->code;
        }
    } else if (shell_composite_area_density(geometry, &area_density, error) !=
               CCX_OK) {
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        local_acceleration[k] =
            geometry->axes[k][0] * acceleration[0] +
            geometry->axes[k][1] * acceleration[1] +
            geometry->axes[k][2] * acceleration[2];
    }
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double point_thickness;
        double point_offset;
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        point_offset = geometry->offset * point_thickness;
        if (!geometry->composite) {
            area_density = density * point_thickness;
        }
        for (i = 0; i < geometry->node_count; ++i) {
            double factor = area_density * shape[i] *
                            points[p].weight * jacobian;

            local[i * 6 + 0] += factor * local_acceleration[0];
            local[i * 6 + 1] += factor * local_acceleration[1];
            local[i * 6 + 2] += factor * local_acceleration[2];
            local[i * 6 + 3] -=
                point_offset * factor * local_acceleration[1];
            local[i * 6 + 4] +=
                point_offset * factor * local_acceleration[0];
        }
    }
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元离心体力对应的整体一致等效节点力。
 * geometry：平壳几何（含中面局部原点、局部轴和节点面内坐标）；
 * density：材料密度；omega_squared：角速度平方 ω²；center：旋转轴上参考点；
 * axis：旋转轴方向向量，函数内部归一化；load：输出整体节点载荷（累加）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、密度、ω² 或轴向无效返回相应错误码。
 * 在中面上按既有重力载荷的积分点规则计算 ∫ N_i ρ h ω² r_perp dA，并把体力
 * 投影到壳局部平移自由度后变换到整体坐标；不产生转角自由度载荷。
 */
int ccx_shell_centrifugal_load(const CcxShellGeometry *geometry,
                               double density, double omega_squared,
                               const double center[3], const double axis[3],
                               double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double normalized[3];
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    double local_force[3];
    double area_density = 0.0;
    double norm;
    double jacobian;
    double weight;
    double local_x;
    double local_y;
    int count = 0;
    int p;
    int i;
    int k;
    int status;

    if (geometry == NULL || center == NULL || axis == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳离心载荷输入为空");
        return error->code;
    }
    if (!geometry->composite) {
        if (!(density > 0.0) || !isfinite(density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳离心载荷需要正的有限密度");
            return error->code;
        }
    } else if (shell_composite_area_density(geometry, &area_density, error) !=
               CCX_OK) {
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳离心载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        if (!isfinite(center[k]) || !isfinite(axis[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳离心载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳离心载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (k = 0; k < 3; ++k) {
        normalized[k] = axis[k] / norm;
    }
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double point_thickness;
        double point_offset;
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        point_thickness = shell_shape_thickness(geometry, shape);
        point_offset = geometry->offset * point_thickness;
        if (!geometry->composite) {
            area_density = density * point_thickness;
        }
        local_x = 0.0;
        local_y = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            local_x += shape[i] * geometry->node_xy[i][0];
            local_y += shape[i] * geometry->node_xy[i][1];
        }
        for (k = 0; k < 3; ++k) {
            point[k] = geometry->origin[k] +
                       local_x * geometry->axes[0][k] +
                       local_y * geometry->axes[1][k] +
                       point_offset * geometry->axes[2][k];
        }
        projection = 0.0;
        for (k = 0; k < 3; ++k) {
            relative[k] = point[k] - center[k];
            projection += relative[k] * normalized[k];
        }
        for (k = 0; k < 3; ++k) {
            body_force[k] = area_density * omega_squared *
                            (relative[k] - projection * normalized[k]);
        }
        for (k = 0; k < 3; ++k) {
            local_force[k] = geometry->axes[k][0] * body_force[0] +
                             geometry->axes[k][1] * body_force[1] +
                             geometry->axes[k][2] * body_force[2];
        }
        weight = points[p].weight * jacobian;
        for (i = 0; i < geometry->node_count; ++i) {
            double factor = shape[i] * weight;

            local[i * 6 + 0] += factor * local_force[0];
            local[i * 6 + 1] += factor * local_force[1];
            local[i * 6 + 2] += factor * local_force[2];
            local[i * 6 + 3] -= point_offset * factor * local_force[1];
            local[i * 6 + 4] += point_offset * factor * local_force[0];
        }
    }
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < geometry->node_count * 6; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算壳单元由节点温度变化产生的等效膜热载荷。
 * geometry：壳几何；material：含热膨胀系数的材料；
 * nodal_temperature_change：各节点温差；load：输出整体节点载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，输入或材料无效返回错误码。
 * 热应变作用于面内膜分量 (εxx,εyy,γxy)，取局部热应变分量
 * [strain[0],strain[1],strain[3]]（strain[3] 为工程剪应变），等效载荷为
 * 积分点膜矩阵转置乘热应力再乘厚度；材料方向按该积分点整体坐标求取（矩形
 * 常量或圆柱逐点径向/环向/轴向），热应变按同一点旋转矩阵变换到壳局部坐标。
 */
int ccx_shell_thermal_load(const CcxShellGeometry *geometry,
                           const CcxMaterial *material,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double dm[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double thermal_strain[6];
    double thermal_membrane[3];
    double thermal_stress[3] = {0.0, 0.0, 0.0};
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double delta_temperature;
    double jacobian;
    int dof_count;
    int count = 0;
    int p;
    int i;
    int j;
    int status;

    if (geometry == NULL || nodal_temperature_change == NULL ||
        load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳温度载荷输入为空");
        return error->code;
    }
    if (geometry->composite) {
        return shell_composite_thermal_load(geometry,
                                            nodal_temperature_change, load,
                                            error);
    }
    if (material == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳温度载荷输入为空");
        return error->code;
    }
    if (material->expansion_defined &&
        material->expansion_temperature_dependent &&
        !material->temperature_resolved) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "温度相关热膨胀壳材料需先按单元温度解析：%s",
                      material->name);
        return error->code;
    }
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        double weight;
        double jacobian_check = 0.0;
        double point_global[3];

        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian_check, error);
        if (status != CCX_OK) {
            return status;
        }
        (void)jacobian_check;
        shell_shape_global_point(geometry, shape, point_global);
        status = shell_plane_stress_matrix(
            geometry, material, point_global, dm, error);
        if (status != CCX_OK) {
            return status;
        }
        delta_temperature = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            delta_temperature += shape[i] * nodal_temperature_change[i];
        }
        status = shell_thermal_strain(
            geometry, material, point_global, delta_temperature,
            thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        thermal_membrane[0] = thermal_strain[0];
        thermal_membrane[1] = thermal_strain[1];
        thermal_membrane[2] = thermal_strain[3];
        thermal_stress[0] = 0.0;
        thermal_stress[1] = 0.0;
        thermal_stress[2] = 0.0;
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                thermal_stress[i] += dm[i][j] * thermal_membrane[j];
            }
        }
        weight = points[p].weight * jacobian *
                 shell_shape_thickness(geometry, shape);
        for (j = 0; j < dof_count; ++j) {
            for (i = 0; i < 3; ++i) {
                local[j] += bm[i][j] * thermal_stress[i] * weight;
            }
        }
    }
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < dof_count; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}
