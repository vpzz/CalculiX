#include "test_structures_common.h"

/*
 * 检查全部壳类型的偏移刚度/质量变换等价性、刚体零力、质量惯量、体力/温度/
 * 离心/压力载荷变换和偏移积分点膜结果。
 */
void test_shell_offset_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    double offsets[2] = {0.25, -0.3};
    CcxError error;
    CcxMaterial material;
    int type_index;
    int offset_index;

    init_test_material(&material, 1000.0, 0.3);
    material.density_defined = 1;
    material.density = 2.0;
    material.expansion_defined = 1;
    material.expansion = 1.0e-5;
    {
        CcxShellGeometry bad_geometry;
        double nodal_thickness[4] = {0.2, 0.2, 0.2, 0.2};
        double square[4][3] = {
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
            {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}
        };
        int bad_status;

        ccx_error_init(&error);
        bad_status = ccx_shell_geometry_init_offset(
            CCX_ELEMENT_S4, (const double (*)[3])square, 4, 0.2, NAN,
            &bad_geometry, &error);
        STRUCT_CHECK(bad_status != CCX_OK &&
                         strstr(error.message, "有限") != NULL,
                     "壳几何非有限偏移应明确报错");
        ccx_error_init(&error);
        bad_status = ccx_shell_geometry_init_nodal_offset(
            CCX_ELEMENT_S4, (const double (*)[3])square, 4, 0.2,
            nodal_thickness, 0.2, &bad_geometry, &error);
        STRUCT_CHECK(bad_status == CCX_OK &&
                         fabs(bad_geometry.offset - 0.2) < 1.0e-14 &&
                         bad_geometry.variable_thickness == 0 &&
                         fabs(bad_geometry.thickness - 0.2) < 1.0e-14,
                     "壳几何偏移与均匀节点厚度组合应成功并退化为等厚偏移");
    }
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3];
        double coords[8][3];
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        double area;
        double centroid_x;
        double centroid_y;
        int i;
        int j;

        source = (info->family == CCX_SHAPE_TRI3 ||
                  info->family == CCX_SHAPE_TRI6) ? tri_unit_coords
                                                   : quad_unit_coords;
        if (info->family == CCX_SHAPE_TRI3 ||
            info->family == CCX_SHAPE_TRI6) {
            area = 0.5;
            centroid_x = 1.0 / 3.0;
            centroid_y = 1.0 / 3.0;
        } else {
            area = 1.0;
            centroid_x = 0.5;
            centroid_y = 0.5;
        }
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = source[i][0];
            coords[i][1] = source[i][1];
            coords[i][2] = source[i][2];
        }
        for (offset_index = 0; offset_index < 2; ++offset_index) {
            double offset = offsets[offset_index];
            double thickness = 0.2;
            double e = offset * thickness;
            CcxShellGeometry geometry;
            CcxShellGeometry geometry_zero;
            double *K0 = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                          sizeof(*K0));
            double *Ke = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                          sizeof(*Ke));
            double *M0 = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                          sizeof(*M0));
            double *Me = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                          sizeof(*Me));
            double *G = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                         sizeof(*G));
            double *expected = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*expected));
            double zero_load[CCX_MAX_ELEMENT_DOFS];
            double offset_load[CCX_MAX_ELEMENT_DOFS];
            double transformed[CCX_MAX_ELEMENT_DOFS];
            double vector[CCX_MAX_ELEMENT_DOFS];
            double displacement[CCX_MAX_ELEMENT_DOFS];
            double rigid[CCX_MAX_ELEMENT_DOFS];
            int status;
            int n2 = dof_count * dof_count;
            double scale;
            double max_diff;

            STRUCT_REQUIRE(K0 != NULL && Ke != NULL && M0 != NULL &&
                               Me != NULL && G != NULL && expected != NULL,
                           "分配壳偏移模块测试数组失败");
            status = ccx_shell_geometry_init(
                type, (const double (*)[3])coords, node_count, thickness,
                &geometry_zero, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_offset(
                type, (const double (*)[3])coords, node_count, thickness,
                offset, &geometry, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(fabs(geometry.offset - offset) < 1.0e-14,
                         "壳几何应保存偏移比例");
            STRUCT_CHECK(fabs(geometry.offset * geometry.thickness - e) <
                             1.0e-14,
                         "壳几何偏移距离应为 offset*thickness");
            STRUCT_CHECK(geometry_zero.offset == 0.0,
                         "默认壳几何偏移应为零");

            memset(K0, 0, (size_t)n2 * sizeof(*K0));
            memset(Ke, 0, (size_t)n2 * sizeof(*Ke));
            memset(M0, 0, (size_t)n2 * sizeof(*M0));
            memset(Me, 0, (size_t)n2 * sizeof(*Me));
            status = ccx_shell_stiffness(&geometry_zero, &material, K0,
                                         &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_stiffness(&geometry, &material, Ke, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_global_transform(&geometry, G);
            shell_offset_similarity(G, K0, expected, dof_count);
            scale = shell_offset_max_abs(K0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                double diff = fabs(Ke[i] - expected[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            STRUCT_CHECK(max_diff < 1.0e-8 * scale,
                         "偏移壳刚度应等于 G^T*K0*G");
            max_diff = 0.0;
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    double diff = fabs(Ke[i * dof_count + j] -
                                       Ke[j * dof_count + i]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
            }
            STRUCT_CHECK(max_diff < 1.0e-9 * scale,
                         "偏移壳刚度矩阵应保持对称");
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                double diff = fabs(Ke[i] - K0[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            STRUCT_CHECK(max_diff > 1.0e-6 * scale,
                         "非零偏移壳刚度应不同于零偏移刚度");

            for (j = 0; j < 3; ++j) {
                double translation[3] = {0.0, 0.0, 0.0};
                memset(rigid, 0, sizeof(rigid));
                translation[j] = 1.0;
                for (i = 0; i < node_count; ++i) {
                    for (int c = 0; c < 3; ++c) {
                        rigid[i * 6 + c] = translation[c];
                    }
                }
                for (i = 0; i < dof_count; ++i) {
                    double product = 0.0;
                    for (int k = 0; k < dof_count; ++k) {
                        product += Ke[i * dof_count + k] * rigid[k];
                    }
                    if (fabs(product) > 1.0e-9 * scale) {
                        break;
                    }
                }
                STRUCT_CHECK(i == dof_count,
                             "偏移壳刚体平移应产生零内力");
            }
            {
                double axes[3][3] = {
                    {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
                };
                int center_index;
                for (center_index = 0; center_index < 2; ++center_index) {
                    double center[3] = {0.0, 0.0, 0.0};
                    if (center_index == 1) {
                        center[0] = geometry.origin[0] +
                                    e * geometry.axes[2][0];
                        center[1] = geometry.origin[1] +
                                    e * geometry.axes[2][1];
                        center[2] = geometry.origin[2] +
                                    e * geometry.axes[2][2];
                    }
                    for (j = 0; j < 3; ++j) {
                        double omega[3] = {axes[j][0], axes[j][1],
                                           axes[j][2]};
                        memset(rigid, 0, sizeof(rigid));
                        for (i = 0; i < node_count; ++i) {
                            double r[3];
                            r[0] = coords[i][0] - center[0];
                            r[1] = coords[i][1] - center[1];
                            r[2] = coords[i][2] - center[2];
                            rigid[i * 6 + 0] =
                                omega[1] * r[2] - omega[2] * r[1];
                            rigid[i * 6 + 1] =
                                omega[2] * r[0] - omega[0] * r[2];
                            rigid[i * 6 + 2] =
                                omega[0] * r[1] - omega[1] * r[0];
                            rigid[i * 6 + 3] = omega[0];
                            rigid[i * 6 + 4] = omega[1];
                            rigid[i * 6 + 5] = omega[2];
                        }
                        for (i = 0; i < dof_count; ++i) {
                            double product = 0.0;
                            for (int k = 0; k < dof_count; ++k) {
                                product +=
                                    Ke[i * dof_count + k] * rigid[k];
                            }
                            if (fabs(product) > 1.0e-9 * scale) {
                                break;
                            }
                        }
                        STRUCT_CHECK(i == dof_count,
                                     "偏移壳刚体转动应产生零内力");
                    }
                }
            }
            memset(displacement, 0, sizeof(displacement));
            for (i = 0; i < node_count; ++i) {
                displacement[i * 6 + 0] = 0.001 * coords[i][0];
            }
            STRUCT_CHECK(shell_offset_quadratic(Ke, displacement, dof_count) >
                             0.0,
                         "偏移壳非刚体位移应变能应为正");

            memset(M0, 0, (size_t)n2 * sizeof(*M0));
            memset(Me, 0, (size_t)n2 * sizeof(*Me));
            status = ccx_shell_mass(&geometry_zero, &material, M0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&geometry, &material, Me, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_similarity(G, M0, expected, dof_count);
            scale = shell_offset_max_abs(M0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                double diff = fabs(Me[i] - expected[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            STRUCT_CHECK(max_diff < 1.0e-9 * scale,
                         "偏移壳质量矩阵应等于 G^T*M0*G");
            {
                double total_mass = 0.0;
                double expected_mass = 2.0 * thickness * area;
                for (i = 0; i < node_count; ++i) {
                    for (j = 0; j < node_count; ++j) {
                        total_mass +=
                            Me[(i * 6 + 0) * dof_count + (j * 6 + 0)];
                    }
                }
                STRUCT_CHECK(fabs(total_mass - expected_mass) <
                                 1.0e-10 * expected_mass,
                             "偏移壳总质量应保持不变");
            }
            {
                double omega = 0.7;
                double expected_mid = (2.0 * thickness *
                                       thickness * thickness / 12.0) *
                                      area * omega * omega;
                double expected_ref =
                    (2.0 * (thickness * e * e +
                            thickness * thickness * thickness / 12.0)) *
                    area * omega * omega;
                int node;
                memset(vector, 0, sizeof(vector));
                for (node = 0; node < node_count; ++node) {
                    int base = node * 6;
                    vector[base + 4] = omega;
                    vector[base + 0] =
                        -(e * geometry.axes[2][2] * omega);
                }
                STRUCT_CHECK(fabs(shell_offset_quadratic(Me, vector,
                                                         dof_count) -
                                  expected_mid) < 1.0e-9 * expected_mid,
                             "绕中面转动动能应等于中面转动惯量");
                memset(vector, 0, sizeof(vector));
                for (node = 0; node < node_count; ++node) {
                    vector[node * 6 + 4] = omega;
                }
                STRUCT_CHECK(fabs(shell_offset_quadratic(Me, vector,
                                                         dof_count) -
                                  expected_ref) < 1.0e-9 * expected_ref,
                             "绕参考面转动动能应包含平行轴项");
            }

            memset(zero_load, 0, sizeof(zero_load));
            memset(offset_load, 0, sizeof(offset_load));
            {
                double acceleration[3] = {9.81, 0.0, 0.0};
                double total_force = 0.0;
                double total_moment_y = 0.0;
                status = ccx_shell_gravity_load(&geometry_zero, 2.0,
                                                acceleration, zero_load,
                                                &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                status = ccx_shell_gravity_load(&geometry, 2.0,
                                                acceleration, offset_load,
                                                &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                shell_offset_transpose_vector(G, zero_load, transformed,
                                              dof_count);
                max_diff = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    double diff = fabs(offset_load[i] - transformed[i]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
                scale = shell_offset_max_abs(zero_load, dof_count);
                STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                             "偏移壳重力载荷应等于 G^T 乘中面载荷");
                for (i = 0; i < node_count; ++i) {
                    total_force += offset_load[i * 6 + 0];
                    total_moment_y += offset_load[i * 6 + 4];
                }
                STRUCT_CHECK(fabs(total_force -
                                  2.0 * thickness * area * acceleration[0]) <
                                 1.0e-9,
                             "偏移壳重力合力应等于密度乘体积乘加速度");
                STRUCT_CHECK(fabs(total_moment_y - e * total_force) <
                                 1.0e-9 * fmax(fabs(total_force), 1.0),
                             "偏移壳重力转角载荷应等于偏移乘合力");
                for (i = 0; i < node_count; ++i) {
                    STRUCT_CHECK(fabs(zero_load[i * 6 + 3]) < 1.0e-12 &&
                                     fabs(zero_load[i * 6 + 4]) < 1.0e-12,
                                 "零偏移重力载荷不应产生节点力矩");
                }
            }
            memset(zero_load, 0, sizeof(zero_load));
            memset(offset_load, 0, sizeof(offset_load));
            {
                double center[3] = {0.0, 0.0, 0.0};
                double axis[3] = {0.0, 0.0, 1.0};
                double force[3] = {0.0, 0.0, 0.0};
                double moment[3] = {0.0, 0.0, 0.0};
                double expected_fx;
                double expected_fy;
                status = ccx_shell_centrifugal_load(
                    &geometry_zero, 2.0, 3.0, center, axis, zero_load,
                    &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                status = ccx_shell_centrifugal_load(
                    &geometry, 2.0, 3.0, center, axis, offset_load, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                shell_offset_transpose_vector(G, zero_load, transformed,
                                              dof_count);
                max_diff = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    double diff = fabs(offset_load[i] - transformed[i]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
                scale = shell_offset_max_abs(zero_load, dof_count);
                STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                             "绕法向轴离心力偏移载荷应等于 G^T 乘中面载荷");
                for (i = 0; i < node_count; ++i) {
                    double f[3];
                    int c;
                    for (c = 0; c < 3; ++c) {
                        f[c] = offset_load[i * 6 + c];
                        force[c] += f[c];
                    }
                    moment[0] += coords[i][1] * f[2] -
                                 coords[i][2] * f[1] +
                                 offset_load[i * 6 + 3];
                    moment[1] += coords[i][2] * f[0] -
                                 coords[i][0] * f[2] +
                                 offset_load[i * 6 + 4];
                    moment[2] += coords[i][0] * f[1] -
                                 coords[i][1] * f[0] +
                                 offset_load[i * 6 + 5];
                }
                expected_fx = 2.0 * thickness * 3.0 * area * centroid_x;
                expected_fy = 2.0 * thickness * 3.0 * area * centroid_y;
                STRUCT_CHECK(fabs(force[0] - expected_fx) <
                                 1.0e-9 * fmax(expected_fx, 1.0),
                             "离心合力 x 分量应与解析值一致");
                STRUCT_CHECK(fabs(force[1] - expected_fy) <
                                 1.0e-9 * fmax(expected_fy, 1.0),
                             "离心合力 y 分量应与解析值一致");
                STRUCT_CHECK(fabs(moment[0] + e * force[1]) <
                                 1.0e-9 * fmax(fabs(force[1]), 1.0),
                             "离心力矩 x 分量应等于偏移叉乘合力");
                STRUCT_CHECK(fabs(moment[1] - e * force[0]) <
                                 1.0e-9 * fmax(fabs(force[0]), 1.0),
                             "离心力矩 y 分量应等于偏移叉乘合力");
                STRUCT_CHECK(fabs(moment[2]) <
                                 1.0e-9 * fmax(fabs(force[0]), 1.0),
                             "绕法向轴离心力矩 z 分量应为零");
            }
            memset(zero_load, 0, sizeof(zero_load));
            memset(offset_load, 0, sizeof(offset_load));
            {
                double nodal_change[CCX_MAX_ELEMENT_NODES];
                for (i = 0; i < node_count; ++i) {
                    nodal_change[i] = 100.0;
                }
                status = ccx_shell_thermal_load(
                    &geometry_zero, &material, nodal_change, zero_load,
                    &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                status = ccx_shell_thermal_load(
                    &geometry, &material, nodal_change, offset_load, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                shell_offset_transpose_vector(G, zero_load, transformed,
                                              dof_count);
                max_diff = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    double diff = fabs(offset_load[i] - transformed[i]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
                scale = shell_offset_max_abs(zero_load, dof_count);
                STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                             "偏移壳热载荷应等于 G^T 乘中面热载荷");
                {
                    double total_fx = 0.0;
                    double total_fy = 0.0;
                    double total_mx = 0.0;
                    double total_my = 0.0;
                    for (i = 0; i < node_count; ++i) {
                        total_fx += offset_load[i * 6 + 0];
                        total_fy += offset_load[i * 6 + 1];
                        total_mx += offset_load[i * 6 + 3];
                        total_my += offset_load[i * 6 + 4];
                    }
                    STRUCT_CHECK(fabs(total_fx) < 1.0e-8 &&
                                     fabs(total_fy) < 1.0e-8 &&
                                     fabs(total_mx) < 1.0e-8 &&
                                     fabs(total_my) < 1.0e-8,
                                 "均匀温差热载荷合力与合力矩应为零");
                }
            }
            memset(zero_load, 0, sizeof(zero_load));
            memset(offset_load, 0, sizeof(offset_load));
            {
                status = ccx_shell_pressure_load(&geometry_zero, 1.5,
                                                 zero_load, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                status = ccx_shell_pressure_load(&geometry, 1.5,
                                                 offset_load, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                shell_offset_transpose_vector(G, zero_load, transformed,
                                              dof_count);
                max_diff = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    double diff = fabs(offset_load[i] - transformed[i]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
                scale = shell_offset_max_abs(zero_load, dof_count);
                STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                             "偏移壳压力载荷应等于 G^T 乘中面载荷");
                {
                    double total_z = 0.0;
                    for (i = 0; i < node_count; ++i) {
                        total_z += offset_load[i * 6 + 2];
                    }
                    STRUCT_CHECK(fabs(total_z + 1.5 * area) < 1.0e-9,
                                 "偏移壳压力合力应等于压力乘面积");
                }
            }
            {
                double local_displacement[CCX_MAX_ELEMENT_DOFS];
                CcxSolidPointResult points[27];
                int point_count = 0;
                double kappa = 0.01;
                memset(local_displacement, 0,
                       sizeof(local_displacement));
                for (i = 0; i < node_count; ++i) {
                    double theta_y = kappa * geometry.node_xy[i][0];
                    local_displacement[i * 6 + 0] = -e * theta_y;
                    local_displacement[i * 6 + 4] = theta_y;
                }
                status = ccx_shell_integration_results(
                    &geometry, &material, local_displacement, NULL, points, 27,
                    &point_count, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                max_diff = 0.0;
                {
                    double stress_max = 0.0;
                    for (i = 0; i < point_count; ++i) {
                        for (j = 0; j < 6; ++j) {
                            if (fabs(points[i].strain[j]) > max_diff) {
                                max_diff = fabs(points[i].strain[j]);
                            }
                        }
                        for (j = 0; j < 3; ++j) {
                            if (fabs(points[i].stress[j]) > stress_max) {
                                stress_max =
                                    fabs(points[i].stress[j]);
                            }
                        }
                    }
                    STRUCT_CHECK(stress_max < 1.0e-7,
                                 "偏移壳纯弯曲中面膜应力应为零");
                }
                STRUCT_CHECK(max_diff < 1.0e-8,
                             "偏移壳纯弯曲中面膜应变应为零");
                memset(local_displacement, 0,
                       sizeof(local_displacement));
                for (i = 0; i < node_count; ++i) {
                    local_displacement[i * 6 + 4] =
                        kappa * geometry.node_xy[i][0];
                }
                status = ccx_shell_integration_results(
                    &geometry, &material, local_displacement, NULL, points, 27,
                    &point_count, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                max_diff = 0.0;
                for (i = 0; i < point_count; ++i) {
                    double diff = fabs(points[i].strain[0] - e * kappa);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                }
                STRUCT_CHECK(max_diff < 1.0e-9,
                             "参考面转动引起的偏移中面膜应变应为 e*曲率");
            }
            free(K0);
            free(Ke);
            free(M0);
            free(Me);
            free(G);
            free(expected);
        }
    }
}

/*
 * 检查壳非零偏移与节点厚度组合的模块级行为：全部六种壳型的均匀节点厚度
 * 偏移与阶段23等厚偏移一致、变厚度偏移几何字段、刚度对称/正性、刚体平移与
 * 绕法向轴转动零力、含 de/dx 项的膜应变解析能量与结果、纯弯扭转零膜应变、
 * 质量总质量/平行轴惯量、重力/离心/热载荷力与力矩、压力不依赖厚度。
 */
void test_shell_variable_offset_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    double offsets[2] = {0.25, -0.3};
    CcxError error;
    CcxMaterial material;
    int type_index;
    int offset_index;

    init_test_material(&material, 1000.0, 0.3);
    material.density_defined = 1;
    material.density = 2.0;
    material.expansion_defined = 1;
    material.expansion = 1.0e-5;
    {
        double square[4][3] = {
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
            {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}
        };
        double uniform[4] = {0.1, 0.1, 0.1, 0.1};
        double zero_thickness[4] = {0.1, 0.1, 0.0, 0.1};
        double nan_thickness[4] = {0.1, 0.1, NAN, 0.1};
        CcxShellGeometry geometry;
        int status;

        ccx_error_init(&error);
        status = ccx_shell_geometry_init_nodal_offset(
            CCX_ELEMENT_S4, (const double (*)[3])square, 4, 0.5, uniform,
            NAN, &geometry, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "有限") != NULL,
                     "节点厚度壳的非有限偏移应明确报错");
        ccx_error_init(&error);
        status = ccx_shell_geometry_init_nodal_offset(
            CCX_ELEMENT_S4, (const double (*)[3])square, 4, 0.5,
            zero_thickness, 0.2, &geometry, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "正") != NULL,
                     "带偏移壳的非正节点厚度应明确报错");
        ccx_error_init(&error);
        status = ccx_shell_geometry_init_nodal_offset(
            CCX_ELEMENT_S4, (const double (*)[3])square, 4, 0.5,
            nan_thickness, 0.2, &geometry, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "有限") != NULL,
                     "带偏移壳的非有限节点厚度应明确报错");
    }
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3];
        double coords[8][3];
        double uniform_thickness[8];
        double variable_thickness[8];
        double area;
        double centroid_x;
        double second_moment;
        double integral_t;
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        int n2 = dof_count * dof_count;
        int i;
        int j;

        source = (info->family == CCX_SHAPE_TRI3 ||
                  info->family == CCX_SHAPE_TRI6) ? tri_unit_coords
                                                   : quad_unit_coords;
        if (info->family == CCX_SHAPE_TRI3 ||
            info->family == CCX_SHAPE_TRI6) {
            area = 0.5;
            centroid_x = 1.0 / 3.0;
            second_moment = 1.0 / 12.0;
        } else {
            area = 1.0;
            centroid_x = 0.5;
            second_moment = 1.0 / 3.0;
        }
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = source[i][0];
            coords[i][1] = source[i][1];
            coords[i][2] = source[i][2];
            uniform_thickness[i] = 0.1;
            variable_thickness[i] = 0.1 + 0.2 * source[i][0];
        }
        integral_t = area * (0.1 + 0.2 * centroid_x);
        for (offset_index = 0; offset_index < 2; ++offset_index) {
            double offset = offsets[offset_index];
            CcxShellGeometry uniform_ref;
            CcxShellGeometry nodal_uniform;
            CcxShellGeometry variable;
            double K0[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
            double K[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
            double M0[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
            double M[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
            double gravity0[CCX_MAX_ELEMENT_DOFS];
            double gravity1[CCX_MAX_ELEMENT_DOFS];
            double cent0[CCX_MAX_ELEMENT_DOFS];
            double cent1[CCX_MAX_ELEMENT_DOFS];
            double thermal0[CCX_MAX_ELEMENT_DOFS];
            double thermal1[CCX_MAX_ELEMENT_DOFS];
            double pressure0[CCX_MAX_ELEMENT_DOFS];
            double pressure1[CCX_MAX_ELEMENT_DOFS];
            double displacement[CCX_MAX_ELEMENT_DOFS];
            double temperature_change[CCX_MAX_ELEMENT_NODES];
            CcxSolidPointResult points0[27];
            CcxSolidPointResult points1[27];
            double d00 = material.young /
                         (1.0 - material.poisson * material.poisson);
            int point_count0 = 0;
            int point_count1 = 0;
            double scale;
            double energy;
            int status;

            ccx_error_init(&error);
            status = ccx_shell_geometry_init_offset(
                type, (const double (*)[3])coords, node_count, 0.1, offset,
                &uniform_ref, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal_offset(
                type, (const double (*)[3])coords, node_count, 0.5,
                uniform_thickness, offset, &nodal_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(nodal_uniform.variable_thickness == 0 &&
                             fabs(nodal_uniform.thickness - 0.1) < 1.0e-14 &&
                             fabs(nodal_uniform.offset - offset) < 1.0e-14,
                         "均匀节点厚度加偏移应退化为等厚偏移几何");

            memset(K0, 0, sizeof(K0));
            memset(K, 0, sizeof(K));
            memset(M0, 0, sizeof(M0));
            memset(M, 0, sizeof(M));
            memset(gravity0, 0, sizeof(gravity0));
            memset(gravity1, 0, sizeof(gravity1));
            memset(cent0, 0, sizeof(cent0));
            memset(cent1, 0, sizeof(cent1));
            memset(thermal0, 0, sizeof(thermal0));
            memset(thermal1, 0, sizeof(thermal1));
            memset(pressure0, 0, sizeof(pressure0));
            memset(pressure1, 0, sizeof(pressure1));
            status = ccx_shell_stiffness(&uniform_ref, &material, K0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_stiffness(&nodal_uniform, &material, K, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(K0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            STRUCT_CHECK(max_array_difference(K0, K, n2) < 1.0e-11 * scale,
                         "均匀节点厚度偏移刚度应与阶段23等厚偏移一致");
            status = ccx_shell_mass(&uniform_ref, &material, M0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&nodal_uniform, &material, M, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(M0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            STRUCT_CHECK(max_array_difference(M0, M, n2) < 1.0e-11 * scale,
                         "均匀节点厚度偏移质量应与阶段23等厚偏移一致");
            for (i = 0; i < node_count; ++i) {
                temperature_change[i] = 10.0;
            }
            status = ccx_shell_gravity_load(
                &uniform_ref, 2.0, (const double[3]){10.0, 0.0, 0.0},
                gravity0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_gravity_load(
                &nodal_uniform, 2.0, (const double[3]){10.0, 0.0, 0.0},
                gravity1, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(gravity0, dof_count);
            STRUCT_CHECK(max_array_difference(gravity0, gravity1, dof_count) <
                             1.0e-11 * fmax(scale, 1.0e-12),
                         "均匀节点厚度偏移重力载荷应与阶段23一致");
            status = ccx_shell_centrifugal_load(
                &uniform_ref, 2.0, 3.0, (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, cent0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_centrifugal_load(
                &nodal_uniform, 2.0, 3.0, (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, cent1, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(cent0, dof_count);
            STRUCT_CHECK(max_array_difference(cent0, cent1, dof_count) <
                             1.0e-11 * fmax(scale, 1.0e-12),
                         "均匀节点厚度偏移离心载荷应与阶段23一致");
            status = ccx_shell_thermal_load(
                &uniform_ref, &material, temperature_change, thermal0,
                &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_thermal_load(
                &nodal_uniform, &material, temperature_change, thermal1,
                &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(thermal0, dof_count);
            STRUCT_CHECK(max_array_difference(thermal0, thermal1,
                                              dof_count) <
                             1.0e-11 * fmax(scale, 1.0e-12),
                         "均匀节点厚度偏移热载荷应与阶段23一致");
            status = ccx_shell_pressure_load(&uniform_ref, 1.5, pressure0,
                                             &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_pressure_load(&nodal_uniform, 1.5, pressure1,
                                             &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(pressure0, dof_count);
            STRUCT_CHECK(max_array_difference(pressure0, pressure1,
                                              dof_count) <
                             1.0e-11 * fmax(scale, 1.0e-12),
                         "均匀节点厚度偏移压力载荷应与阶段23一致");
            memset(displacement, 0, sizeof(displacement));
            for (i = 0; i < node_count; ++i) {
                displacement[i * 6 + 0] = 0.001 * source[i][0];
                displacement[i * 6 + 1] = 0.0005 * source[i][1];
                displacement[i * 6 + 2] =
                    0.0002 * source[i][0] * source[i][1];
                displacement[i * 6 + 3] = 0.001 * source[i][1];
                displacement[i * 6 + 4] = 0.001 * source[i][0];
                displacement[i * 6 + 5] = 0.0005;
            }
            status = ccx_shell_integration_results(
                &uniform_ref, &material, displacement, temperature_change,
                points0, 27, &point_count0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_integration_results(
                &nodal_uniform, &material, displacement, temperature_change,
                points1, 27, &point_count1, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(point_count0 == point_count1 &&
                             point_count0 == info->integration_point_count,
                         "均匀节点厚度偏移结果积分点数应保持不变");
            for (i = 0; i < point_count0; ++i) {
                STRUCT_CHECK(max_array_difference(points0[i].strain,
                                                  points1[i].strain, 6) <
                                 1.0e-10 &&
                                 max_array_difference(points0[i].stress,
                                                      points1[i].stress,
                                                      6) < 1.0e-9,
                             "均匀节点厚度偏移膜结果应与阶段23一致");
            }

            ccx_error_init(&error);
            status = ccx_shell_geometry_init_nodal_offset(
                type, (const double (*)[3])coords, node_count, 0.5,
                variable_thickness, offset, &variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(variable.variable_thickness == 1 &&
                             fabs(variable.thickness - 0.5) < 1.0e-14 &&
                             fabs(variable.offset - offset) < 1.0e-14,
                         "变厚度偏移壳应保存名义厚度、插值标志与偏移");

            memset(K, 0, sizeof(K));
            memset(M, 0, sizeof(M));
            status = ccx_shell_stiffness(&variable, &material, K, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&variable, &material, M, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(K, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            {
                double max_asymmetry = 0.0;
                int diagonal_positive = 1;
                for (i = 0; i < dof_count; ++i) {
                    if (!(K[i * dof_count + i] > 0.0)) {
                        diagonal_positive = 0;
                    }
                    for (j = 0; j < dof_count; ++j) {
                        double diff = fabs(K[i * dof_count + j] -
                                           K[j * dof_count + i]);
                        if (diff > max_asymmetry) {
                            max_asymmetry = diff;
                        }
                    }
                }
                STRUCT_CHECK(max_asymmetry < 1.0e-8 * scale &&
                                 diagonal_positive,
                             "变厚度偏移壳刚度应保持对称且对角为正");
                max_asymmetry = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    for (j = 0; j < dof_count; ++j) {
                        double diff = fabs(M[i * dof_count + j] -
                                           M[j * dof_count + i]);
                        if (diff > max_asymmetry) {
                            max_asymmetry = diff;
                        }
                    }
                }
                scale = shell_offset_max_abs(M, n2);
                if (scale < 1.0) {
                    scale = 1.0;
                }
                STRUCT_CHECK(max_asymmetry < 1.0e-9 * scale,
                             "变厚度偏移壳质量矩阵应保持对称");
            }
            memset(displacement, 0, sizeof(displacement));
            for (i = 0; i < node_count; ++i) {
                displacement[i * 6 + 0] = 0.001 * source[i][0];
                displacement[i * 6 + 1] = 0.0005 * source[i][1];
            }
            energy = shell_offset_quadratic(K, displacement, dof_count);
            STRUCT_CHECK(energy > 0.0,
                         "变厚度偏移壳非刚体位移应变能应为正");
            for (j = 0; j < 3; ++j) {
                double max_force = 0.0;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    displacement[i * 6 + j] = 1.0;
                }
                for (i = 0; i < dof_count; ++i) {
                    double product = 0.0;
                    int k;
                    for (k = 0; k < dof_count; ++k) {
                        product += K[i * dof_count + k] *
                                   displacement[k];
                    }
                    if (fabs(product) > max_force) {
                        max_force = fabs(product);
                    }
                }
                STRUCT_CHECK(max_force < 1.0e-9 * scale,
                             "变厚度偏移壳刚体平移应产生零内力");
            }
            {
                double max_force = 0.0;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    double x = variable.node_xy[i][0];
                    double y = variable.node_xy[i][1];
                    displacement[i * 6 + 0] = -y;
                    displacement[i * 6 + 1] = x;
                    displacement[i * 6 + 5] = 1.0;
                }
                for (i = 0; i < dof_count; ++i) {
                    double product = 0.0;
                    int k;
                    for (k = 0; k < dof_count; ++k) {
                        product += K[i * dof_count + k] *
                                   displacement[k];
                    }
                    if (fabs(product) > max_force) {
                        max_force = fabs(product);
                    }
                }
                STRUCT_CHECK(max_force < 1.0e-8 * scale,
                             "变厚度偏移壳绕法向轴刚体转动应产生零内力");
            }
            {
                double omega = 1.0;
                double expected;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    displacement[i * 6 + 2] =
                        -omega * variable.node_xy[i][0];
                    displacement[i * 6 + 4] = omega;
                }
                energy = shell_offset_quadratic(K, displacement, dof_count);
                expected = d00 * (offset * 0.2 * omega) *
                           (offset * 0.2 * omega) * integral_t;
                STRUCT_CHECK(fabs(energy - expected) <
                                 1.0e-9 * fmax(expected, 1.0e-12),
                             "变厚度偏移壳刚度应包含 e 的 de/dx 乘积项");
            }
            {
                double omega = 1.0;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    displacement[i * 6 + 2] =
                        -omega * variable.node_xy[i][0];
                    displacement[i * 6 + 4] = omega;
                }
                status = ccx_shell_integration_results(
                    &variable, &material, displacement, NULL, points1, 27,
                    &point_count1, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                for (i = 0; i < point_count1; ++i) {
                    STRUCT_CHECK(fabs(points1[i].strain[0] -
                                      offset * 0.2 * omega) < 1.0e-9 &&
                                     fabs(points1[i].strain[1]) < 1.0e-9 &&
                                     fabs(points1[i].strain[3]) < 1.0e-9,
                                 "变厚度偏移壳膜应变结果应包含 de/dx 项");
                }
            }
            if (type != CCX_ELEMENT_S3) {
                double kappa = 0.01;
                double max_result = 0.0;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    double y = variable.node_xy[i][1];
                    double theta = kappa * y;
                    double ei = offset * variable_thickness[i];
                    displacement[i * 6 + 0] = -ei * theta;
                    displacement[i * 6 + 4] = theta;
                }
                status = ccx_shell_integration_results(
                    &variable, &material, displacement, NULL, points1, 27,
                    &point_count1, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                for (i = 0; i < point_count1; ++i) {
                    int c;
                    for (c = 0; c < 6; ++c) {
                        max_result = fmax(max_result,
                                          fabs(points1[i].strain[c]) *
                                              1000.0);
                        max_result = fmax(max_result,
                                          fabs(points1[i].stress[c]));
                    }
                }
                STRUCT_CHECK(max_result < 1.0e-8,
                             "变厚度偏移壳双线性纯弯扭转中面膜应变应为零");
                energy = shell_offset_quadratic(K, displacement, dof_count);
                STRUCT_CHECK(energy > 0.0,
                             "变厚度偏移壳纯弯扭转模态应具有非零弯曲能");
            }
            {
                double omega = 0.7;
                double e_i[CCX_MAX_ELEMENT_NODES];
                double q_mid;
                double q_ref;
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    e_i[i] = offset * variable_thickness[i];
                    displacement[i * 6 + 0] = -e_i[i] * omega;
                    displacement[i * 6 + 4] = omega;
                }
                q_mid = shell_offset_quadratic(M, displacement, dof_count);
                memset(displacement, 0, sizeof(displacement));
                for (i = 0; i < node_count; ++i) {
                    displacement[i * 6 + 4] = omega;
                }
                q_ref = shell_offset_quadratic(M, displacement, dof_count);
                STRUCT_CHECK(q_mid > 0.0 &&
                                 fabs(q_ref - (1.0 + 12.0 * offset * offset) *
                                                  q_mid) <
                                     1.0e-9 * fmax(fabs(q_ref), 1.0e-12),
                             "变厚度偏移壳质量应包含局部 t³ 转动惯量与平行轴项");
                {
                    double total_mass = 0.0;
                    double expected_mass =
                        material.density * integral_t;
                    for (i = 0; i < node_count; ++i) {
                        for (j = 0; j < node_count; ++j) {
                            total_mass +=
                                M[(i * 6 + 0) * dof_count + (j * 6 + 0)];
                        }
                    }
                    STRUCT_CHECK(fabs(total_mass - expected_mass) <
                                     1.0e-9 * expected_mass,
                                 "变厚度偏移壳总质量应等于密度乘厚度面积分");
                }
            }
            {
                double sum_fx = 0.0;
                double sum_my = 0.0;
                double expected_t2;
                double t_centroid = 0.1 + 0.2 * centroid_x;
                expected_t2 = (type == CCX_ELEMENT_S3)
                                  ? area * t_centroid * t_centroid
                                  : 0.01 * area +
                                        2.0 * 0.1 * 0.2 * area * centroid_x +
                                        0.04 * second_moment;
                memset(gravity1, 0, sizeof(gravity1));
                status = ccx_shell_gravity_load(
                    &variable, 2.0, (const double[3]){10.0, 0.0, 0.0},
                    gravity1, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                for (i = 0; i < node_count; ++i) {
                    sum_fx += gravity1[i * 6 + 0];
                    sum_my += gravity1[i * 6 + 4];
                }
                STRUCT_CHECK(fabs(sum_fx - 2.0 * 10.0 * integral_t) <
                                 1.0e-8,
                             "变厚度偏移壳重力x合力应与密度乘厚度面积分一致");
                STRUCT_CHECK(fabs(sum_my - 2.0 * 10.0 * offset *
                                              expected_t2) < 1.0e-8,
                             "变厚度偏移壳重力偏移力矩应等于偏移乘t²积分");
            }
            {
                double sum_fx = 0.0;
                double sum_fy = 0.0;
                double sum_mx = 0.0;
                double sum_my = 0.0;
                double expected_fx;
                double expected_fy;
                double t_centroid = 0.1 + 0.2 * centroid_x;
                double cross_moment = (info->family == CCX_SHAPE_TRI3 ||
                                       info->family == CCX_SHAPE_TRI6)
                                          ? 1.0 / 24.0
                                          : 0.25;
                if (type == CCX_ELEMENT_S3) {
                    expected_fx = 2.0 * 3.0 * area * t_centroid *
                                  centroid_x;
                    expected_fy = expected_fx;
                } else {
                    expected_fx = 2.0 * 3.0 *
                                  (0.1 * area * centroid_x +
                                   0.2 * second_moment);
                    expected_fy = 2.0 * 3.0 *
                                  (0.1 * area * centroid_x +
                                   0.2 * cross_moment);
                }
                memset(cent1, 0, sizeof(cent1));
                status = ccx_shell_centrifugal_load(
                    &variable, 2.0, 3.0,
                    (const double[3]){0.0, 0.0, 0.0},
                    (const double[3]){0.0, 0.0, 1.0}, cent1, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                for (i = 0; i < node_count; ++i) {
                    sum_fx += cent1[i * 6 + 0];
                    sum_fy += cent1[i * 6 + 1];
                    sum_mx += cent1[i * 6 + 3];
                    sum_my += cent1[i * 6 + 4];
                }
                STRUCT_CHECK(fabs(sum_fx - expected_fx) < 1.0e-8 &&
                                 fabs(sum_fy - expected_fy) < 1.0e-8,
                             "变厚度偏移壳离心体力合力应与解析积分一致");
                if (type == CCX_ELEMENT_S4 ||
                    type == CCX_ELEMENT_S4R ||
                    type == CCX_ELEMENT_S8 ||
                    type == CCX_ELEMENT_S8R) {
                    double third_moment = 0.25;
                    double int_t2_x = 0.01 * area * centroid_x +
                                      0.04 * second_moment +
                                      0.04 * third_moment;
                    double int_t2_y = 0.01 * area * centroid_x +
                                      0.04 * (area * centroid_x *
                                              centroid_x) +
                                      0.04 * (second_moment * centroid_x);
                    STRUCT_CHECK(fabs(sum_my - 2.0 * 3.0 * offset *
                                                  int_t2_x) < 1.0e-8 &&
                                     fabs(sum_mx + 2.0 * 3.0 * offset *
                                                      int_t2_y) < 1.0e-8,
                                 "变厚度偏移壳离心偏移力矩应等于偏移乘t²坐标积分");
                }
            }
            {
                double sum_fx = 0.0;
                double sum_fy = 0.0;
                memset(thermal1, 0, sizeof(thermal1));
                status = ccx_shell_thermal_load(
                    &variable, &material, temperature_change, thermal1,
                    &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                for (i = 0; i < node_count; ++i) {
                    sum_fx += thermal1[i * 6 + 0];
                    sum_fy += thermal1[i * 6 + 1];
                }
                STRUCT_CHECK(fabs(sum_fx) < 1.0e-8 &&
                                 fabs(sum_fy) < 1.0e-8,
                             "变厚度偏移壳均匀升温热载荷平移合力应为零");
            }
            memset(pressure1, 0, sizeof(pressure1));
            status = ccx_shell_pressure_load(&variable, 1.5, pressure1,
                                             &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            scale = shell_offset_max_abs(pressure0, dof_count);
            STRUCT_CHECK(max_array_difference(pressure0, pressure1,
                                              dof_count) <
                             1.0e-11 * fmax(scale, 1.0e-12),
                         "变厚度偏移壳压力载荷应与等厚偏移一致");
        }
    }
}

