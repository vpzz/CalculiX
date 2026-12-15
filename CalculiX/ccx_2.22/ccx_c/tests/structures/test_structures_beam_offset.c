#include "test_structures_common.h"

/*
 * 检查全部梁类型的偏移刚度、质量、几何刚度、刚体运动、平行轴惯量、
 * 分布/重力/离心/温度载荷变换以及重心轴向结果。
 */
void test_beam_offset_modules(void)
{
    CcxElementType types[4] = {
        CCX_ELEMENT_B31, CCX_ELEMENT_B32,
        CCX_ELEMENT_B31R, CCX_ELEMENT_B32R
    };
    struct BeamOffsetCase {
        int shape;
        double parameters[6];
        double offset_dim1;
        double offset_dim2;
        double offset1;
        double offset2;
    };
    struct BeamOffsetCase cases[4] = {
        {1, {0.1, 0.2, 0.0, 0.0, 0.0, 0.0}, 0.1, 0.2, 0.25, -0.3},
        {2, {0.1, 0.1, 0.0, 0.0, 0.0, 0.0}, 0.1, 0.1, 0.2, -0.15},
        {3, {0.05, 0.01, 0.0, 0.0, 0.0, 0.0}, 0.1, 0.1, 0.18, -0.22},
        {4, {0.1, 0.08, 0.01, 0.012, 0.009, 0.011}, 0.1, 0.08, -0.16,
         0.24}
    };
    CcxError error;
    CcxMaterial material;
    int type_index;
    int case_index;

    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    material.expansion = 1.0e-5;
    material.expansion_defined = 1;
    for (type_index = 0; type_index < 4; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        int n2 = dof_count * dof_count;
        int case_dummy;
        (void)case_dummy;
        for (case_index = 0; case_index < 4; ++case_index) {
            struct BeamOffsetCase *c = &cases[case_index];
            double parameters[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
            double coords[3][3] = {
                {0.0, 0.0, 0.0}, {0.0, 0.0, 0.5}, {0.0, 0.0, 1.0}
            };
            CcxBeamSectionProperties props;
            CcxSection section_zero;
            CcxSection section_offset;
            CcxBeamGeometry geometry;
            double K0[18 * 18];
            double Ke[18 * 18];
            double M0[18 * 18];
            double Me[18 * 18];
            double Kg0[18 * 18];
            double Kge[18 * 18];
            double G[18 * 18];
            double expected[18 * 18];
            double rigid[18];
            double vector[18];
            double load_zero[18];
            double load_offset[18];
            double load_old[18];
            double transformed[18];
            double local_u[18];
            double stress[6];
            double strain[6];
            double force[3];
            double moment[3];
            double force_zero[3];
            double moment_zero[3];
            double r_global[3];
            double fact;
            double scale;
            double max_diff;
            double total_mass;
            double expected_mass;
            double omega = 0.7;
            double polar;
            double expected_centroid;
            double expected_parallel;
            double value;
            double axial_stress[6] = {0.0, 0.0, 100.0, 0.0, 0.0, 0.0};
            double node_coords[3][3];
            double acceleration[3] = {9.81, 0.0, 0.0};
            double temp_change[3] = {100.0, 100.0, 100.0};
            double r1 = -c->offset1 * c->offset_dim1;
            double r2 = -c->offset2 * c->offset_dim2;
            int status;
            int i;
            int j;
            int k;
            int node;
            int plane;

            if (node_count == 2) {
                memset(coords, 0, sizeof(coords));
                coords[0][2] = 0.0;
                coords[1][2] = 1.0;
            }
            for (node = 0; node < node_count; ++node) {
                for (k = 0; k < 3; ++k) {
                    node_coords[node][k] = coords[node][k];
                }
            }
            for (k = 0; k < 6; ++k) {
                parameters[k] = c->parameters[k];
            }
            status = ccx_beam_section_properties((CcxBeamSectionShape)c->shape,
                                                 parameters, &props, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            memset(&section_zero, 0, sizeof(section_zero));
            memset(&section_offset, 0, sizeof(section_offset));
            section_zero.kind = CCX_SECTION_BEAM;
            section_zero.beam_shape = c->shape;
            section_zero.beam_dim1 = c->parameters[0];
            section_zero.beam_dim2 = c->parameters[1];
            section_zero.beam_axis[0] = 1.0;
            section_zero.beam_axis[1] = 0.0;
            section_zero.beam_axis[2] = 0.0;
            section_zero.area = props.area;
            for (k = 0; k < 6; ++k) {
                section_zero.beam_params[k] = c->parameters[k];
            }
            section_offset = section_zero;
            section_offset.beam_offset1 = c->offset1;
            section_offset.beam_offset2 = c->offset2;
            status = ccx_beam_geometry(type,
                                       (const double (*)[3])coords, node_count,
                                       section_zero.beam_axis, &geometry,
                                       &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = beam_offset_global_transform(&geometry, &section_offset,
                                                  G, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (k = 0; k < 3; ++k) {
                r_global[k] = r1 * geometry.axes[1][k] +
                              r2 * geometry.axes[2][k];
            }

            memset(K0, 0, sizeof(K0));
            memset(Ke, 0, sizeof(Ke));
            status = ccx_beam_stiffness(type, &geometry, &section_zero,
                                        &material, K0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_stiffness(type, &geometry, &section_offset,
                                        &material, Ke, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_similarity(G, K0, expected, dof_count);
            scale = shell_offset_max_abs(K0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                max_diff = fmax(max_diff, fabs(Ke[i] - expected[i]));
            }
            STRUCT_CHECK(max_diff < 1.0e-8 * scale,
                         "偏移梁刚度应等于 G^T*K0*G");
            max_diff = 0.0;
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    max_diff = fmax(max_diff,
                                    fabs(Ke[i * dof_count + j] -
                                         Ke[j * dof_count + i]));
                }
            }
            STRUCT_CHECK(max_diff < 1.0e-9 * scale,
                         "偏移梁刚度矩阵应保持对称");
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                max_diff = fmax(max_diff, fabs(Ke[i] - K0[i]));
            }
            STRUCT_CHECK(max_diff > 1.0e-6 * scale,
                         "非零偏移梁刚度应不同于零偏移刚度");
            for (j = 0; j < 3; ++j) {
                double max_force = 0.0;
                memset(rigid, 0, sizeof(rigid));
                for (node = 0; node < node_count; ++node) {
                    rigid[node * 6 + j] = 1.0;
                }
                for (i = 0; i < dof_count; ++i) {
                    double product = 0.0;
                    for (k = 0; k < dof_count; ++k) {
                        product += Ke[i * dof_count + k] * rigid[k];
                    }
                    max_force = fmax(max_force, fabs(product));
                }
                STRUCT_CHECK(max_force < 1.0e-9 * scale,
                             "偏移梁刚体平移应产生零内力");
            }
            for (j = 0; j < 3; ++j) {
                int center_index;
                for (center_index = 0; center_index < 2; ++center_index) {
                    double center[3] = {0.0, 0.0, 0.0};
                    double omega_vec[3] = {0.0, 0.0, 0.0};
                    double max_force = 0.0;
                    if (center_index == 1) {
                        for (k = 0; k < 3; ++k) {
                            center[k] = r_global[k];
                        }
                    }
                    omega_vec[j] = 1.0;
                    memset(rigid, 0, sizeof(rigid));
                    for (node = 0; node < node_count; ++node) {
                        double rel[3];
                        double disp[3];
                        for (k = 0; k < 3; ++k) {
                            rel[k] = coords[node][k] - center[k];
                        }
                        beam_offset_cross(omega_vec, rel, disp);
                        for (k = 0; k < 3; ++k) {
                            rigid[node * 6 + k] = disp[k];
                            rigid[node * 6 + 3 + k] = omega_vec[k];
                        }
                    }
                    for (i = 0; i < dof_count; ++i) {
                        double product = 0.0;
                        for (k = 0; k < dof_count; ++k) {
                            product += Ke[i * dof_count + k] * rigid[k];
                        }
                        max_force = fmax(max_force, fabs(product));
                    }
                    STRUCT_CHECK(max_force < 1.0e-9 * scale,
                                 "偏移梁刚体转动应产生零内力");
                }
            }

            memset(M0, 0, sizeof(M0));
            memset(Me, 0, sizeof(Me));
            status = ccx_beam_mass(type, &geometry, &section_zero, &material,
                                   M0, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_mass(type, &geometry, &section_offset, &material,
                                   Me, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_similarity(G, M0, expected, dof_count);
            scale = shell_offset_max_abs(M0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                max_diff = fmax(max_diff, fabs(Me[i] - expected[i]));
            }
            STRUCT_CHECK(max_diff < 1.0e-9 * scale,
                         "偏移梁质量矩阵应等于 G^T*M0*G");
            total_mass = 0.0;
            for (i = 0; i < node_count; ++i) {
                for (j = 0; j < node_count; ++j) {
                    total_mass +=
                        Me[(i * 6 + 0) * dof_count + (j * 6 + 0)];
                }
            }
            expected_mass = material.density * props.area * geometry.length;
            STRUCT_CHECK(fabs(total_mass - expected_mass) <
                             1.0e-10 * fmax(expected_mass, 1.0),
                         "偏移梁总质量应保持不变");
            {
                double theta_vec[3] = {0.0, 0.0, 0.0};
                for (k = 0; k < 3; ++k) {
                    theta_vec[k] = omega * geometry.axes[0][k];
                }
                polar = props.inertia1 + props.inertia2;
                expected_centroid =
                    material.density * polar * geometry.length * omega * omega;
                expected_parallel =
                    expected_centroid +
                    material.density * props.area * geometry.length *
                        omega * omega * (r_global[0] * r_global[0] +
                                         r_global[1] * r_global[1] +
                                         r_global[2] * r_global[2]);
                memset(vector, 0, sizeof(vector));
                for (node = 0; node < node_count; ++node) {
                    double cross[3];
                    beam_offset_cross(theta_vec, r_global, cross);
                    for (k = 0; k < 3; ++k) {
                        vector[node * 6 + k] = -cross[k];
                        vector[node * 6 + 3 + k] = theta_vec[k];
                    }
                }
                value = shell_offset_quadratic(Me, vector, dof_count);
                STRUCT_CHECK(fabs(value - expected_centroid) <
                                 1.0e-8 * fmax(fabs(expected_centroid),
                                               1.0e-12),
                             "绕重心轴转动动能应等于重心转动惯量");
                memset(vector, 0, sizeof(vector));
                for (node = 0; node < node_count; ++node) {
                    for (k = 0; k < 3; ++k) {
                        vector[node * 6 + 3 + k] = theta_vec[k];
                    }
                }
                value = shell_offset_quadratic(Me, vector, dof_count);
                STRUCT_CHECK(fabs(value - expected_parallel) <
                                 1.0e-8 * fmax(fabs(expected_parallel),
                                               1.0e-12),
                             "绕参考轴转动动能应包含平行轴项");
            }

            memset(Kg0, 0, sizeof(Kg0));
            memset(Kge, 0, sizeof(Kge));
            status = ccx_beam_geometric_stiffness(
                type, &geometry, &section_zero, &material, axial_stress, Kg0,
                &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_geometric_stiffness(
                type, &geometry, &section_offset, &material, axial_stress, Kge,
                &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_similarity(G, Kg0, expected, dof_count);
            scale = shell_offset_max_abs(Kg0, n2);
            if (scale < 1.0) {
                scale = 1.0;
            }
            max_diff = 0.0;
            for (i = 0; i < n2; ++i) {
                max_diff = fmax(max_diff, fabs(Kge[i] - expected[i]));
            }
            STRUCT_CHECK(max_diff < 1.0e-8 * scale,
                         "偏移梁几何刚度应等于 G^T*Kg0*G");

            for (j = 1; j <= 2; ++j) {
                memset(load_zero, 0, sizeof(load_zero));
                memset(load_offset, 0, sizeof(load_offset));
                status = ccx_beam_distributed_load_section(
                    type, &geometry, &section_zero, j, 2.5, load_zero, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                status = ccx_beam_distributed_load_section(
                    type, &geometry, &section_offset, j, 2.5, load_offset,
                    &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                shell_offset_transpose_vector(G, load_zero, transformed,
                                              dof_count);
                max_diff = 0.0;
                for (i = 0; i < dof_count; ++i) {
                    max_diff = fmax(max_diff,
                                    fabs(load_offset[i] - transformed[i]));
                }
                scale = shell_offset_max_abs(load_zero, dof_count);
                STRUCT_CHECK(max_diff <
                                 1.0e-9 * fmax(scale, 1.0e-12),
                             "偏移梁分布载荷应等于 G^T 乘重心轴载荷");
                beam_offset_resultants(node_coords, node_count, load_offset,
                                       force, moment);
                for (k = 0; k < 3; ++k) {
                    fact = 2.5 * geometry.length * geometry.axes[j][k];
                    STRUCT_CHECK(fabs(force[k] - fact) <
                                     1.0e-9 * fmax(fabs(fact), 1.0),
                                 "偏移梁分布载荷合力应与载荷乘长度一致");
                }
            }
            memset(load_zero, 0, sizeof(load_zero));
            memset(load_old, 0, sizeof(load_old));
            status = ccx_beam_distributed_load_section(
                type, &geometry, &section_zero, 1, 2.5, load_zero, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_distributed_load(type, &geometry, 1, 2.5,
                                               load_old, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            max_diff = 0.0;
            for (i = 0; i < dof_count; ++i) {
                max_diff = fmax(max_diff, fabs(load_old[i] - load_zero[i]));
            }
            STRUCT_CHECK(max_diff < 1.0e-12,
                         "零偏移分布载荷旧接口应与新接口一致");

            memset(load_zero, 0, sizeof(load_zero));
            memset(load_offset, 0, sizeof(load_offset));
            status = ccx_beam_gravity_load(type, &geometry, &section_zero,
                                           2.0, acceleration, load_zero,
                                           &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_gravity_load(type, &geometry, &section_offset,
                                           2.0, acceleration, load_offset,
                                           &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_transpose_vector(G, load_zero, transformed, dof_count);
            max_diff = 0.0;
            for (i = 0; i < dof_count; ++i) {
                max_diff = fmax(max_diff,
                                fabs(load_offset[i] - transformed[i]));
            }
            scale = shell_offset_max_abs(load_zero, dof_count);
            STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                         "偏移梁重力载荷应等于 G^T 乘重心轴载荷");
            beam_offset_resultants(node_coords, node_count, load_zero,
                                   force_zero, moment_zero);
            beam_offset_resultants(node_coords, node_count, load_offset,
                                   force, moment);
            for (k = 0; k < 3; ++k) {
                fact = 2.0 * props.area * geometry.length * acceleration[k];
                STRUCT_CHECK(fabs(force[k] - fact) <
                                 1.0e-9 * fmax(fabs(fact), 1.0),
                             "偏移梁重力合力应等于密度乘面积乘长度乘加速度");
            }
            {
                double cross[3];
                beam_offset_cross(r_global, force, cross);
                max_diff = 0.0;
                for (k = 0; k < 3; ++k) {
                    max_diff = fmax(max_diff,
                                    fabs((moment[k] - moment_zero[k]) -
                                         cross[k]));
                }
                scale = shell_offset_max_abs(force, 3);
                STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0),
                             "偏移梁重力合力矩应叠加偏移叉乘合力");
            }

            memset(load_zero, 0, sizeof(load_zero));
            memset(load_offset, 0, sizeof(load_offset));
            status = ccx_beam_centrifugal_load(
                type, &geometry, &section_zero,
                (const double (*)[3])node_coords, 2.0, 3.0,
                (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, load_zero, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            max_diff = shell_offset_max_abs(load_zero, dof_count);
            STRUCT_CHECK(max_diff < 1.0e-12,
                         "绕梁轴且零偏移的离心载荷应为零");
            status = ccx_beam_centrifugal_load(
                type, &geometry, &section_offset,
                (const double (*)[3])node_coords, 2.0, 3.0,
                (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, load_offset, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            beam_offset_resultants(node_coords, node_count, load_offset,
                                   force, moment);
            for (k = 0; k < 3; ++k) {
                fact = 2.0 * props.area * 3.0 * geometry.length *
                       r_global[k];
                STRUCT_CHECK(fabs(force[k] - fact) <
                                 1.0e-8 * fmax(fabs(fact), 1.0),
                             "偏移梁离心合力应等于密度乘面积乘 ω² 乘重心半径");
            }
            {
                double ref_mid[3] = {0.0, 0.0, 0.5};
                double cross[3];
                beam_offset_cross(ref_mid, force, cross);
                max_diff = 0.0;
                for (k = 0; k < 3; ++k) {
                    max_diff = fmax(max_diff, fabs(moment[k] - cross[k]));
                }
                scale = shell_offset_max_abs(moment, 3);
                STRUCT_CHECK(max_diff < 1.0e-8 * fmax(scale, 1.0),
                             "偏移梁离心合力矩应与重心轴位置一致");
            }

            memset(load_zero, 0, sizeof(load_zero));
            memset(load_offset, 0, sizeof(load_offset));
            status = ccx_beam_thermal_load(type, &geometry, &section_zero,
                                           &material, temp_change, load_zero,
                                           &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_beam_thermal_load(type, &geometry, &section_offset,
                                           &material, temp_change, load_offset,
                                           &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            shell_offset_transpose_vector(G, load_zero, transformed, dof_count);
            max_diff = 0.0;
            for (i = 0; i < dof_count; ++i) {
                max_diff = fmax(max_diff,
                                fabs(load_offset[i] - transformed[i]));
            }
            scale = shell_offset_max_abs(load_zero, dof_count);
            STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                         "偏移梁温度载荷应等于 G^T 乘重心轴热载荷");
            beam_offset_resultants(node_coords, node_count, load_offset,
                                   force, moment);
            scale = shell_offset_max_abs(load_zero, dof_count);
            max_diff = 0.0;
            for (k = 0; k < 3; ++k) {
                max_diff = fmax(max_diff, fabs(force[k]));
                max_diff = fmax(max_diff, fabs(moment[k]));
            }
            STRUCT_CHECK(max_diff < 1.0e-9 * fmax(scale, 1.0e-12),
                         "均匀温差偏移梁热载荷合力与合力矩应为零");

            for (plane = 0; plane < 2; ++plane) {
                double kappa = 0.01;
                memset(local_u, 0, sizeof(local_u));
                for (node = 0; node < node_count; ++node) {
                    double s = coords[node][2] / geometry.length;
                    double theta = kappa * s;
                    if (plane == 0) {
                        local_u[node * 6 + 4] = theta;
                        local_u[node * 6 + 0] = -r2 * theta;
                    } else {
                        local_u[node * 6 + 5] = theta;
                        local_u[node * 6 + 0] = r1 * theta;
                    }
                }
                status = ccx_beam_axial_results(
                    type, &geometry, &section_offset, &material, local_u, 0.0,
                    stress, strain, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                max_diff = 0.0;
                for (i = 0; i < 6; ++i) {
                    max_diff = fmax(max_diff, fabs(stress[i]));
                    max_diff = fmax(max_diff, fabs(strain[i]));
                }
                STRUCT_CHECK(max_diff < 1.0e-9,
                             "偏移梁纯弯曲重心轴向应变与应力应为零");
            }
            {
                double eps = 1.0e-3;
                memset(local_u, 0, sizeof(local_u));
                for (node = 0; node < node_count; ++node) {
                    double s = coords[node][2] / geometry.length;
                    local_u[node * 6 + 0] = eps * s;
                }
                status = ccx_beam_axial_results(
                    type, &geometry, &section_offset, &material, local_u, 0.0,
                    stress, strain, &error);
                STRUCT_REQUIRE(status == CCX_OK, error.message);
                STRUCT_CHECK(fabs(strain[2] - eps) < 1.0e-12 &&
                                 fabs(stress[2] - 1000.0 * eps) < 1.0e-9,
                             "偏移梁重心均匀轴向应变与应力应与解析值一致");
            }
        }
    }
}

/*
 * 检查梁截面偏移的整体静力行为：偏心轴载弯曲解析、正负偏移对称性与比例、
 * 横向分布载荷重心等价、自由热膨胀零应力、重力与离心平衡。
 */
void test_beam_offset_overall(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double offsets[4] = {0.0, 0.2, -0.2, 0.4};
    double inertia2 = 0.05 * 0.1 * 0.1 * 0.1 / 12.0;
    int status;
    int type_case;
    int i;
    int j;

    for (type_case = 0; type_case < 2; ++type_case) {
        double tip_x[4] = {0.0, 0.0, 0.0, 0.0};
        for (i = 0; i < 4; ++i) {
            double r1 = -offsets[i] * 0.1;
            double expected = r1 * 1.0 / (2.0 * 1000.0 * inertia2);
            size_t used = 0;
            STRUCT_REQUIRE(build_beam_offset_case(
                               text, sizeof(text), type_case, offsets[i], 0.0,
                               ""),
                           "构造梁偏移偏心轴载输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                               "%d,3,1.\n*END STEP\n",
                               type_case ? 3 : 2),
                           "追加梁偏移轴载分析步失败");
            status = run_structure_case("beam_offset_axial.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            tip_x[i] = result.displacements[
                (type_case ? 2 : 1) * 3 + 0];
            STRUCT_CHECK(fabs(tip_x[i] - expected) <
                             1.0e-8 * fmax(fabs(expected), 1.0e-9),
                         "偏心轴载下偏移梁端部横向位移应与解析解一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(tip_x[0]) < 1.0e-12,
                     "零偏移梁在轴载下不应产生横向弯曲");
        STRUCT_CHECK(tip_x[1] < 0.0 && tip_x[2] > 0.0 &&
                         fabs(tip_x[1] + tip_x[2]) <
                             1.0e-9 * fabs(tip_x[1]),
                     "正负偏移梁应产生符号相反、幅值相同的横向弯曲");
        STRUCT_CHECK(fabs(tip_x[3] - 2.0 * tip_x[1]) <
                         1.0e-8 * fabs(tip_x[1]),
                     "梁横向弯曲应与偏移比例成正比");
    }

    {
        double transverse_x[2] = {0.0, 0.0};
        double transverse_ry[2] = {0.0, 0.0};
        double centroid_axial[2] = {0.0, 0.0};
        double offsets_l[2] = {0.0, 0.25};
        for (i = 0; i < 2; ++i) {
            double r1 = -offsets_l[i] * 0.1;
            size_t used = 0;
            STRUCT_REQUIRE(build_beam_offset_case(
                               text, sizeof(text), 0, offsets_l[i], 0.0, ""),
                           "构造梁偏移横向分布载荷输入失败");
            /*
             * build_beam_offset_case 中 extra 已写入，这里以直接追加方式补充
             * 分析步；为避免长度丢失，重新拼接到显示长度之后。
             */
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                               "EALL,P1,2.\n*END STEP\n"),
                           "追加梁偏移横向分布载荷失败");
            status = run_structure_case("beam_offset_transverse.inp", text,
                                        &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            transverse_x[i] = result.displacements[1 * 3 + 0];
            transverse_ry[i] = result.rotations[1 * 3 + 1];
            centroid_axial[i] = result.displacements[1 * 3 + 2] -
                                r1 * result.rotations[1 * 3 + 1];
            for (j = 0;
                 j < (int)result.element_ip_offset[model.element_count] * 6;
                 ++j) {
                if (fabs(result.element_stress[(size_t)j]) > 1.0e-8) {
                    break;
                }
            }
            STRUCT_CHECK(j ==
                             (int)result.element_ip_offset[model.element_count] *
                                 6,
                         "偏移梁横向分布载荷下重心轴向应力应为零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(transverse_x[0]) > 1.0e-8,
                     "梁横向分布载荷应产生非零横向位移");
        STRUCT_CHECK(fabs(transverse_x[1] - transverse_x[0]) <
                         1.0e-10 * fabs(transverse_x[0]),
                     "同一重心横向载荷下偏移梁横向位移应与零偏移一致");
        STRUCT_CHECK(fabs(transverse_ry[1] - transverse_ry[0]) <
                         1.0e-10 * fmax(fabs(transverse_ry[0]), 1.0e-12),
                     "同一重心横向载荷下偏移梁转角应与零偏移一致");
        STRUCT_CHECK(fabs(centroid_axial[1]) <
                         1.0e-9 * fmax(fabs(transverse_x[1]), 1.0),
                     "偏移梁横向载荷下重心轴向位移应为零");
    }

    {
        size_t used = 0;
        double expected_tip = 1.0e-3;
        STRUCT_REQUIRE(build_beam_offset_case(
                           text, sizeof(text), 0, 0.25, -0.3,
                           "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"),
                       "构造梁偏移热膨胀输入失败");
        used = strlen(text);
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
                           "*TEMPERATURE\nNALL,100.\n*END STEP\n"),
                       "追加梁偏移热膨胀分析步失败");
        status = run_structure_case("beam_offset_thermal.inp", text, &model,
                                    &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2] - expected_tip) <
                         1.0e-12,
                     "偏移梁自由热膨胀端部位移应为 alpha*T*L");
        for (j = 0;
             j < (int)result.element_ip_offset[model.element_count] * 6;
             ++j) {
            if (fabs(result.element_stress[(size_t)j]) > 1.0e-8) {
                break;
            }
        }
        STRUCT_CHECK(j ==
                         (int)result.element_ip_offset[model.element_count] * 6,
                     "偏移梁自由热膨胀应力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double offsets_g[2] = {0.0, 0.25};
        double force_total;
        double reaction_sum;
        double reaction_moment;
        for (i = 0; i < 2; ++i) {
            size_t used = 0;
            double r1 = -offsets_g[i] * 0.1;
            double r2 = 0.2 * 0.05;
            double rglobal[3] = {r1, r2, 0.0};
            double fvec[3] = {2.0 * 0.005 * 1.0 * 9.81, 0.0, 0.0};
            double cross[3];
            STRUCT_REQUIRE(build_beam_offset_case(
                               text, sizeof(text), 0, offsets_g[i], -0.2, ""),
                           "构造梁偏移重力输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,GRAV,9.81,1.,0.,0.\n*END STEP\n"),
                           "追加梁偏移重力分析步失败");
            status = run_structure_case("beam_offset_gravity.inp", text,
                                        &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            reaction_sum = 0.0;
            reaction_moment = 0.0;
            for (j = 0; j < model.node_count; ++j) {
                reaction_sum += result.reactions[j * 3 + 0];
                reaction_moment += result.reaction_moments[j * 3 + 2];
            }
            force_total = fvec[0];
            beam_offset_cross(rglobal, fvec, cross);
            STRUCT_CHECK(fabs(reaction_sum + force_total) < 1.0e-8,
                         "偏移梁重力总反力应等于体重力合力");
            STRUCT_CHECK(fabs(reaction_moment + cross[2]) < 1.0e-8,
                         "偏移梁重力反力矩应等于偏移叉乘合力");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        double offsets_c1[2] = {0.0, 0.25};
        double offsets_c2[2] = {0.0, -0.2};
        double rx[2] = {0.0, 0.0};
        double ry[2] = {0.0, 0.0};
        for (i = 0; i < 2; ++i) {
            size_t used = 0;
            double r1 = -offsets_c1[i] * 0.1;
            double r2 = -offsets_c2[i] * 0.05;
            double rglobal[3] = {r1, r2, 0.0};
            double expected_x = -2.0 * 0.005 * 3.0 * 1.0 * rglobal[0];
            double expected_y = -2.0 * 0.005 * 3.0 * 1.0 * rglobal[1];
            double sum_x = 0.0;
            double sum_y = 0.0;
            STRUCT_REQUIRE(build_beam_offset_case(
                               text, sizeof(text), 0, offsets_c1[i],
                               offsets_c2[i], ""),
                           "构造梁偏移离心输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\n"
                               "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                           "追加梁偏移离心分析步失败");
            status = run_structure_case("beam_offset_centrif.inp", text,
                                        &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_x - expected_x) <
                             1.0e-8 * fmax(fabs(expected_x), 1.0) &&
                             fabs(sum_y - expected_y) <
                                 1.0e-8 * fmax(fabs(expected_y), 1.0),
                         "偏移梁离心总反力应与重心半径体力平衡");
            rx[i] = sum_x;
            ry[i] = sum_y;
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(rx[0]) < 1.0e-12 && fabs(ry[0]) < 1.0e-12,
                     "零偏移绕梁轴离心反力应为零");
        STRUCT_CHECK(fabs(rx[1]) > 1.0e-8,
                     "非零偏移绕梁轴离心应产生非零反力");
    }
}

/*
 * 检查 PIPE/BOX 非零偏移梁的整体静力行为：偏心轴载弯曲解析、正负偏移对称
 * 与比例、自由热膨胀零应力，以及重力和离心反力平衡。
 */
void test_beam_pipe_box_offset_overall(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double offsets[4] = {0.0, 0.2, -0.2, 0.4};
    int box;
    int status;
    int i;
    int j;

    for (box = 0; box < 2; ++box) {
        double parameters[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double offset_dim1;
        double offset_dim2;
        double tip_x[4] = {0.0, 0.0, 0.0, 0.0};
        CcxBeamSectionProperties props;

        if (box == 0) {
            parameters[0] = 0.05;
            parameters[1] = 0.01;
            offset_dim1 = 0.1;
            offset_dim2 = 0.1;
        } else {
            parameters[0] = 0.1;
            parameters[1] = 0.08;
            parameters[2] = 0.01;
            parameters[3] = 0.012;
            parameters[4] = 0.009;
            parameters[5] = 0.011;
            offset_dim1 = 0.1;
            offset_dim2 = 0.08;
        }
        status = ccx_beam_section_properties(
            box ? CCX_BEAM_SECTION_BOX : CCX_BEAM_SECTION_PIPE, parameters,
            &props, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 4; ++i) {
            double r1 = -offsets[i] * offset_dim1;
            double expected = r1 * 1.0 / (2.0 * 1000.0 * props.inertia2);
            size_t used;

            STRUCT_REQUIRE(build_beam_pipe_box_offset_case(
                               text, sizeof(text), box, offsets[i], 0.0, ""),
                           "构造 PIPE/BOX 偏移轴载输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                               "2,3,1.\n*END STEP\n"),
                           "追加 PIPE/BOX 偏移轴载分析步失败");
            status = run_structure_case("beam_pipe_box_offset_axial.inp", text,
                                        &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            tip_x[i] = result.displacements[1 * 3 + 0];
            STRUCT_CHECK(fabs(tip_x[i] - expected) <
                             1.0e-8 * fmax(fabs(expected), 1.0e-9),
                         "PIPE/BOX 偏心轴载下偏移梁端部横向位移应与解析解一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(tip_x[0]) < 1.0e-12,
                     "PIPE/BOX 零偏移梁在轴载下不应产生横向弯曲");
        STRUCT_CHECK(tip_x[1] < 0.0 && tip_x[2] > 0.0 &&
                         fabs(tip_x[1] + tip_x[2]) <
                             1.0e-9 * fabs(tip_x[1]),
                     "PIPE/BOX 正负偏移梁应产生符号相反、幅值相同的横向弯曲");
        STRUCT_CHECK(fabs(tip_x[3] - 2.0 * tip_x[1]) <
                         1.0e-8 * fabs(tip_x[1]),
                     "PIPE/BOX 梁横向弯曲应与偏移比例成正比");

        {
            size_t used;
            STRUCT_REQUIRE(build_beam_pipe_box_offset_case(
                               text, sizeof(text), box, 0.25, -0.2,
                               "*INITIAL CONDITIONS,TYPE=TEMPERATURE\n"
                               "NALL,0.\n"),
                           "构造 PIPE/BOX 偏移热膨胀输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
                               "*TEMPERATURE\nNALL,100.\n*END STEP\n"),
                           "追加 PIPE/BOX 偏移热膨胀分析步失败");
            status = run_structure_case("beam_pipe_box_offset_thermal.inp",
                                        text, &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2] - 1.0e-3) <
                             1.0e-12,
                         "PIPE/BOX 偏移梁自由热膨胀端部位移应为 alpha*T*L");
            for (j = 0;
                 j < (int)result.element_ip_offset[model.element_count] * 6;
                 ++j) {
                if (fabs(result.element_stress[(size_t)j]) > 1.0e-8) {
                    break;
                }
            }
            STRUCT_CHECK(j ==
                             (int)result.element_ip_offset[model.element_count] *
                                 6,
                         "PIPE/BOX 偏移梁自由热膨胀应力应为零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        {
            size_t used;
            double expected_force = 2.0 * props.area * 1.0 * 9.81;
            double sum_fx = 0.0;
            STRUCT_REQUIRE(build_beam_pipe_box_offset_case(
                               text, sizeof(text), box, 0.25, -0.2, ""),
                           "构造 PIPE/BOX 偏移重力输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,GRAV,9.81,1.,0.,0.\n*END STEP\n"),
                           "追加 PIPE/BOX 偏移重力分析步失败");
            status = run_structure_case("beam_pipe_box_offset_gravity.inp",
                                        text, &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_fx += result.reactions[j * 3 + 0];
            }
            STRUCT_CHECK(fabs(sum_fx + expected_force) < 1.0e-8,
                         "PIPE/BOX 偏移梁重力总反力应等于体力合力");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        {
            size_t used;
            double r1 = -0.25 * offset_dim1;
            double r2 = 0.2 * offset_dim2;
            double expected_x = -2.0 * props.area * 3.0 * 1.0 * r1;
            double expected_y = -2.0 * props.area * 3.0 * 1.0 * r2;
            double sum_x = 0.0;
            double sum_y = 0.0;
            STRUCT_REQUIRE(build_beam_pipe_box_offset_case(
                               text, sizeof(text), box, 0.25, -0.2, ""),
                           "构造 PIPE/BOX 偏移离心输入失败");
            used = strlen(text);
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\n"
                               "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                           "追加 PIPE/BOX 偏移离心分析步失败");
            status = run_structure_case("beam_pipe_box_offset_centrif.inp",
                                        text, &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_x - expected_x) <
                             1.0e-8 * fmax(fabs(expected_x), 1.0) &&
                             fabs(sum_y - expected_y) <
                                 1.0e-8 * fmax(fabs(expected_y), 1.0),
                         "PIPE/BOX 偏移梁离心总反力应与重心半径体力平衡");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

