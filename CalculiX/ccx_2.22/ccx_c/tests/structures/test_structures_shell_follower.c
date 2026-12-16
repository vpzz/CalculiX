#include "test_structures_common.h"

/*
 * 计算壳几何中某节点的参考中面整体坐标。
 * geometry：壳几何；node：节点序号；point：输出整体坐标。
 */
static void shell_follower_reference_point(const CcxShellGeometry *geometry,
                                           int node, double point[3])
{
    int a;

    for (a = 0; a < 3; ++a) {
        point[a] = geometry->origin[a] +
                   geometry->node_xy[node][0] * geometry->axes[0][a] +
                   geometry->node_xy[node][1] * geometry->axes[1][a];
    }
}

/*
 * 计算两个等长数组对应元素最大绝对差。
 * first、second：输入数组；count：元素数量。返回值：最大绝对差。
 */
static double shell_follower_max_difference(const double *first,
                                            const double *second, int count)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        double difference = fabs(first[i] - second[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    return maximum;
}

/*
 * 测试壳随动压力直接接口：零位移与参考壳压力等价、当前面积与法向随动、
 * 刚体转动下压力方向旋转、解析载荷切线与中心差分一致，以及偏移、节点
 * 厚度、复合层和材料方向几何下中面压力语义不变。
 * 无参数、无返回值；检查计数累计到 structures 测试计数。
 */
void test_shell_follower_pressure_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    CcxMaterial material;
    CcxError error;
    int type_index;

    init_test_material(&material, 1000.0, 0.3);
    ccx_error_init(&error);
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxShellGeometry geometry;
        const double (*source)[3];
        double coordinates[8][3];
        double zero[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double reference_load[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double follower_load[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double current_load[CCX_MAX_ELEMENT_DOFS];
        double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double symmetric[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double plus[CCX_MAX_ELEMENT_DOFS];
        double minus[CCX_MAX_ELEMENT_DOFS];
        double perturbed_plus[CCX_MAX_ELEMENT_DOFS];
        double perturbed_minus[CCX_MAX_ELEMENT_DOFS];
        double expected[3];
        double total[3];
        double rotated[3];
        double maximum_error = 0.0;
        double maximum_stiffness = 0.0;
        double maximum_symmetry_error = 0.0;
        double sx = 1.2;
        double sy = 0.8;
        double angle = 0.7;
        double cosine = cos(angle);
        double sine = sin(angle);
        double step = 1.0e-7;
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        int i;
        int j;
        int a;
        int status;

        source = (info->family == CCX_SHAPE_TRI3 ||
                  info->family == CCX_SHAPE_TRI6) ? tri_unit_coords
                                                   : quad_unit_coords;
        for (i = 0; i < node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                coordinates[i][a] = source[i][a];
            }
        }
        status = ccx_shell_geometry_init(type,
                                         (const double (*)[3])coordinates,
                                         node_count, 0.1, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load(&geometry, 2.0, reference_load,
                                         &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load_follower(
            &geometry, zero, 2.0, follower_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(shell_follower_max_difference(
                         reference_load, follower_load, dof_count) < 1.0e-12,
                     "零位移壳随动压力应与参考壳压力逐自由度一致");
        maximum_error = 0.0;
        for (i = 0; i < node_count; ++i) {
            for (a = 3; a < 6; ++a) {
                maximum_error =
                    fmax(maximum_error, fabs(follower_load[i * 6 + a]));
            }
        }
        STRUCT_CHECK(maximum_error == 0.0,
                     "壳随动压力不产生转角自由度载荷");
        maximum_error = 0.0;
        for (i = 0; i < node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                displacement[i * 6 + a] =
                    (sx - 1.0) * geometry.node_xy[i][0] *
                        geometry.axes[0][a] +
                    (sy - 1.0) * geometry.node_xy[i][1] *
                        geometry.axes[1][a];
            }
        }
        status = ccx_shell_pressure_load_follower(
            &geometry, displacement, 2.0, current_load, stiffness, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (a = 0; a < 3; ++a) {
            expected[a] = 0.0;
            total[a] = 0.0;
        }
        for (i = 0; i < node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                expected[a] += reference_load[i * 6 + a];
                total[a] += current_load[i * 6 + a];
            }
        }
        for (a = 0; a < 3; ++a) {
            expected[a] *= sx * sy;
        }
        STRUCT_CHECK(shell_follower_max_difference(expected, total, 3) <
                         1.0e-10,
                     "面内均匀伸缩后壳压力总力应按当前面积缩放");
        for (j = 0; j < dof_count && status == CCX_OK; ++j) {
            memcpy(perturbed_plus, displacement,
                   (size_t)dof_count * sizeof(*displacement));
            memcpy(perturbed_minus, displacement,
                   (size_t)dof_count * sizeof(*displacement));
            perturbed_plus[j] += step;
            perturbed_minus[j] -= step;
            status = ccx_shell_pressure_load_follower(
                &geometry, perturbed_plus, 2.0, plus, NULL, 0, &error);
            if (status == CCX_OK) {
                status = ccx_shell_pressure_load_follower(
                    &geometry, perturbed_minus, 2.0, minus, NULL, 0, &error);
            }
            if (status != CCX_OK) {
                break;
            }
            for (i = 0; i < dof_count; ++i) {
                double finite_difference =
                    -(plus[i] - minus[i]) / (2.0 * step);
                double analytic = stiffness[i * dof_count + j];
                double difference = fabs(finite_difference - analytic);
                if (difference > maximum_error) {
                    maximum_error = difference;
                }
                if (fabs(analytic) > maximum_stiffness) {
                    maximum_stiffness = fabs(analytic);
                }
            }
        }
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(maximum_error <
                         1.0e-5 * fmax(1.0, maximum_stiffness),
                     "壳随动压力解析切线与载荷中心差分一致");
        status = ccx_shell_pressure_load_follower(
            &geometry, displacement, 2.0, current_load, symmetric, 1,
            &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double average =
                    0.5 * (stiffness[i * dof_count + j] +
                           stiffness[j * dof_count + i]);
                double difference =
                    fabs(symmetric[i * dof_count + j] - average);
                if (difference > maximum_symmetry_error) {
                    maximum_symmetry_error = difference;
                }
            }
        }
        STRUCT_CHECK(maximum_symmetry_error < 1.0e-12,
                     "壳随动压力对称化切线应为 (K+K^T)/2");
        for (i = 0; i < node_count; ++i) {
            double point[3];

            shell_follower_reference_point(&geometry, i, point);
            for (a = 0; a < 3; ++a) {
                displacement[i * 6 + a] = 0.0;
            }
            displacement[i * 6 + 1] = (cosine - 1.0) * point[1];
            displacement[i * 6 + 2] = sine * point[1];
        }
        status = ccx_shell_pressure_load_follower(
            &geometry, displacement, 2.0, current_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (a = 0; a < 3; ++a) {
            expected[a] = 0.0;
            total[a] = 0.0;
            rotated[a] = 0.0;
        }
        for (i = 0; i < node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                expected[a] += reference_load[i * 6 + a];
                total[a] += current_load[i * 6 + a];
            }
        }
        rotated[1] = -sine * expected[2];
        rotated[2] = cosine * expected[2];
        STRUCT_CHECK(shell_follower_max_difference(rotated, total, 3) <
                         1.0e-9,
                     "刚体转动后壳压力总力方向应随当前壳法向旋转");
    }
    {
        CcxShellGeometry base;
        CcxShellGeometry offset_geometry;
        CcxShellGeometry nodal_geometry;
        CcxShellGeometry composite_geometry;
        CcxShellGeometry oriented_geometry;
        const CcxMaterial *layers[2];
        CcxMaterial layer_materials[2];
        double thicknesses[2] = {0.05, 0.05};
        int integration_points[2] = {0, 0};
        double nodal_thickness[4] = {0.05, 0.1, 0.15, 0.2};
        double zero[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double reference_load[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double follower_load[CCX_MAX_ELEMENT_DOFS];
        double axes[9];
        double cosine = cos(0.4);
        double sine = sin(0.4);
        int status;

        init_test_material(&layer_materials[0], 1000.0, 0.3);
        init_test_material(&layer_materials[1], 2000.0, 0.25);
        layers[0] = &layer_materials[0];
        layers[1] = &layer_materials[1];
        status = ccx_shell_geometry_init(
            CCX_ELEMENT_S4, (const double (*)[3])quad_unit_coords, 4, 0.1,
            &base, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load(&base, 1.5, reference_load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_geometry_init_offset(
            CCX_ELEMENT_S4, (const double (*)[3])quad_unit_coords, 4, 0.1,
            0.25, &offset_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load_follower(
            &offset_geometry, zero, 1.5, follower_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(shell_follower_max_difference(
                         reference_load, follower_load, 24) < 1.0e-12,
                     "壳偏移几何中面随动压力应与参考压力一致");
        status = ccx_shell_geometry_init_nodal(
            CCX_ELEMENT_S4, (const double (*)[3])quad_unit_coords, 4, 0.1,
            nodal_thickness, &nodal_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load_follower(
            &nodal_geometry, zero, 1.5, follower_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(shell_follower_max_difference(
                         reference_load, follower_load, 24) < 1.0e-12,
                     "壳节点厚度几何随动压力应与参考压力一致");
        status = ccx_shell_geometry_init_composite(
            CCX_ELEMENT_S4, (const double (*)[3])quad_unit_coords, 4,
            layers, thicknesses, integration_points, 2,
            &composite_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load_follower(
            &composite_geometry, zero, 1.5, follower_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(shell_follower_max_difference(
                         reference_load, follower_load, 24) < 1.0e-12,
                     "复合壳中面随动压力应与参考压力一致");
        axes[0] = cosine; axes[1] = -sine; axes[2] = 0.0;
        axes[3] = sine;   axes[4] = cosine; axes[5] = 0.0;
        axes[6] = 0.0;    axes[7] = 0.0;    axes[8] = 1.0;
        status = ccx_shell_geometry_init(
            CCX_ELEMENT_S4, (const double (*)[3])quad_unit_coords, 4, 0.1,
            &oriented_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_geometry_set_material_axes(&oriented_geometry,
                                                      axes, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_pressure_load_follower(
            &oriented_geometry, zero, 1.5, follower_load, NULL, 0, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(shell_follower_max_difference(
                         reference_load, follower_load, 24) < 1.0e-12,
                     "壳材料方向不改变中面随动压力载荷");
    }
}
