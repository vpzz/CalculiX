#include "test_solids_common.h"

/*
 * 按单元类型构造随动压力测试几何：二维轴对称使用径向偏移 1 的几何，
 * C3D6/C3D15 使用楔形单位坐标，其余使用单位几何。
 * type：单元类型；geometry：输出几何。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_follower_geometry(CcxElementType type,
                                   CcxSolidGeometry *geometry)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    CcxError error;
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    const double *source;
    int i;

    if (info == NULL) {
        return CCX_ERR_MODEL;
    }
    if (ccx_element_type_is_axisymmetric(type)) {
        return create_axisym_geometry(type, 1.0, 1.0, geometry);
    }
    if (type == CCX_ELEMENT_C3D6 || type == CCX_ELEMENT_C3D15) {
        source = (type == CCX_ELEMENT_C3D6) ? &wedge6_coords[0][0]
                                            : &wedge15_coords[0][0];
        for (i = 0; i < info->node_count; ++i) {
            coordinates[i][0] = source[i * 3];
            coordinates[i][1] = source[i * 3 + 1];
            coordinates[i][2] = source[i * 3 + 2];
        }
        ccx_error_init(&error);
        return ccx_solid_geometry_init(
            type, (const double (*)[3])coordinates, info->node_count, 1.0,
            geometry, &error);
    }
    return create_unit_geometry(type, 1.0, geometry);
}

/*
 * 检查全部实体类型在零位移下随动压力退化为参考构型压力，代表类型的
 * 一致载荷切线中心差分正确，以及三维/二维/轴对称当前面积与法向解析。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_solid_follower_pressure(void)
{
    static const CcxElementType all_types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R,
        CCX_ELEMENT_CPS3, CCX_ELEMENT_CPE3, CCX_ELEMENT_CPS4,
        CCX_ELEMENT_CPE4, CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R,
        CCX_ELEMENT_CPS6, CCX_ELEMENT_CPE6, CCX_ELEMENT_CPS8,
        CCX_ELEMENT_CPE8, CCX_ELEMENT_CPS8R, CCX_ELEMENT_CPE8R,
        CCX_ELEMENT_CAX3, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX4R,
        CCX_ELEMENT_CAX6, CCX_ELEMENT_CAX8, CCX_ELEMENT_CAX8R
    };
    static const CcxElementType tangent_types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20R, CCX_ELEMENT_CPS4, CCX_ELEMENT_CAX4,
        CCX_ELEMENT_CAX8R
    };
    CcxSolidGeometry geometry;
    CcxError error;
    double u[CCX_MAX_ELEMENT_DOFS];
    double load_reference[CCX_MAX_ELEMENT_DOFS];
    double load_follower[CCX_MAX_ELEMENT_DOFS];
    double load_plus[CCX_MAX_ELEMENT_DOFS];
    double load_minus[CCX_MAX_ELEMENT_DOFS];
    double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double stiffness_sym[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double pressure = 2.5;
    size_t type_index;
    int status;

    for (type_index = 0;
         type_index < sizeof(all_types) / sizeof(all_types[0]);
         ++type_index) {
        int count;
        double maximum = 0.0;
        double scale = 0.0;
        int i;

        ccx_error_init(&error);
        SOLID_REQUIRE(build_follower_geometry(all_types[type_index],
                                              &geometry) == CCX_OK,
                      "随动压力测试几何构造失败");
        count = geometry.node_count * geometry.dof_per_node;
        memset(u, 0, sizeof(u));
        status = ccx_solid_pressure_load(&geometry, 1, pressure,
                                         load_reference, &error);
        {
            int follower_status = (status == CCX_OK)
                ? ccx_solid_pressure_load_follower(
                      &geometry, u, 1, pressure, load_follower, NULL, 0,
                      &error)
                : status;
            SOLID_REQUIRE(status == CCX_OK && follower_status == CCX_OK,
                          error.message);
        }
        for (i = 0; i < count; ++i) {
            double difference =
                fabs(load_follower[i] - load_reference[i]);
            if (difference > maximum) {
                maximum = difference;
            }
            if (fabs(load_reference[i]) > scale) {
                scale = fabs(load_reference[i]);
            }
        }
        SOLID_CHECK(maximum <= 1.0e-12 * (1.0 + scale),
                    "零位移随动压力应与参考构型压力完全一致");
    }

    for (type_index = 0;
         type_index < sizeof(tangent_types) / sizeof(tangent_types[0]);
         ++type_index) {
        int count;
        int row;
        int column;
        double maximum_stiffness = 0.0;
        double maximum_difference = 0.0;
        double step = 1.0e-7;
        int failed = 0;

        ccx_error_init(&error);
        SOLID_REQUIRE(build_follower_geometry(tangent_types[type_index],
                                              &geometry) == CCX_OK,
                      "随动压力切线几何构造失败");
        count = geometry.node_count * geometry.dof_per_node;
        for (row = 0; row < count; ++row) {
            u[row] = 0.04 * sin(0.7 * (double)(row + 1));
        }
        status = ccx_solid_pressure_load_follower(
            &geometry, u, 1, 1.7, load_follower, stiffness, 0, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (row = 0; row < count * count; ++row) {
            double magnitude = fabs(stiffness[row]);
            if (magnitude > maximum_stiffness) {
                maximum_stiffness = magnitude;
            }
        }
        for (column = 0; column < count && !failed; ++column) {
            u[column] += step;
            status = ccx_solid_pressure_load_follower(
                &geometry, u, 1, 1.7, load_plus, NULL, 0, &error);
            if (status != CCX_OK) {
                failed = 1;
                break;
            }
            u[column] -= 2.0 * step;
            status = ccx_solid_pressure_load_follower(
                &geometry, u, 1, 1.7, load_minus, NULL, 0, &error);
            if (status != CCX_OK) {
                failed = 1;
                break;
            }
            u[column] += step;
            for (row = 0; row < count; ++row) {
                double numeric =
                    -(load_plus[row] - load_minus[row]) / (2.0 * step);
                double difference =
                    fabs(numeric - stiffness[(size_t)row * (size_t)count +
                                             (size_t)column]);
                if (difference > maximum_difference) {
                    maximum_difference = difference;
                }
            }
        }
        SOLID_REQUIRE(!failed, error.message);
        SOLID_CHECK(maximum_difference <=
                        1.0e-6 * (1.0 + maximum_stiffness),
                    "随动压力一致载荷切线应与载荷中心差分一致");
        if (tangent_types[type_index] == CCX_ELEMENT_C3D8) {
            double symmetry_difference = 0.0;

            status = ccx_solid_pressure_load_follower(
                &geometry, u, 1, 1.7, load_follower, stiffness_sym, 1,
                &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            for (row = 0; row < count; ++row) {
                for (column = 0; column < count; ++column) {
                    double average =
                        0.5 * (stiffness[(size_t)row * (size_t)count +
                                         (size_t)column] +
                               stiffness[(size_t)column * (size_t)count +
                                         (size_t)row]);
                    double difference =
                        fabs(stiffness_sym[(size_t)row * (size_t)count +
                                           (size_t)column] - average);
                    if (difference > symmetry_difference) {
                        symmetry_difference = difference;
                    }
                }
            }
            SOLID_CHECK(symmetry_difference <=
                            1.0e-12 * (1.0 + maximum_stiffness),
                        "随动压力切线对称化应与 (K+K^T)/2 一致");
        }
    }

    {
        double F[3][3] = {
            {1.2, 0.3, 0.1}, {0.0, 0.9, 0.2}, {0.1, -0.1, 1.1}
        };
        double column1[3] = {F[0][0], F[1][0], F[2][0]};
        double column2[3] = {F[0][1], F[1][1], F[2][1]};
        double expected_area[3];
        double total[3] = {0.0, 0.0, 0.0};
        int node;
        int i;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0,
                                           &geometry) == CCX_OK,
                      "三维随动压力几何构造失败");
        memset(u, 0, sizeof(u));
        for (node = 0; node < geometry.node_count; ++node) {
            for (i = 0; i < 3; ++i) {
                double current = 0.0;
                int j;
                for (j = 0; j < 3; ++j) {
                    current += F[i][j] *
                               geometry.node_coordinates[node][j];
                }
                u[node * 3 + i] =
                    current - geometry.node_coordinates[node][i];
            }
        }
        status = ccx_solid_pressure_load_follower(
            &geometry, u, 2, pressure, load_follower, NULL, 0, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < geometry.node_count; ++node) {
            for (i = 0; i < 3; ++i) {
                total[i] += load_follower[node * 3 + i];
            }
        }
        expected_area[0] = column1[1] * column2[2] -
                           column1[2] * column2[1];
        expected_area[1] = column1[2] * column2[0] -
                           column1[0] * column2[2];
        expected_area[2] = column1[0] * column2[1] -
                           column1[1] * column2[0];
        for (i = 0; i < 3; ++i) {
            SOLID_CHECK(fabs(total[i] + pressure * expected_area[i]) <
                            1.0e-12 * (1.0 + fabs(pressure * expected_area[i])),
                        "三维随动压力合力应沿变形后当前面积法向");
        }
    }
    {
        double F[2][2] = {{1.1, 0.2}, {0.3, 0.9}};
        double expected[2];
        double total[2] = {0.0, 0.0};
        double thickness = 2.0;
        int node;
        int i;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_CPS4, thickness,
                                           &geometry) == CCX_OK,
                      "二维随动压力几何构造失败");
        memset(u, 0, sizeof(u));
        for (node = 0; node < geometry.node_count; ++node) {
            for (i = 0; i < 2; ++i) {
                double current = F[i][0] *
                                     geometry.node_coordinates[node][0] +
                                 F[i][1] *
                                     geometry.node_coordinates[node][1];
                u[node * 2 + i] =
                    current - geometry.node_coordinates[node][i];
            }
        }
        status = ccx_solid_pressure_load_follower(
            &geometry, u, 1, pressure, load_follower, NULL, 0, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < geometry.node_count; ++node) {
            total[0] += load_follower[node * 2];
            total[1] += load_follower[node * 2 + 1];
        }
        expected[0] = -pressure * F[1][0] * thickness;
        expected[1] = pressure * F[0][0] * thickness;
        SOLID_CHECK(fabs(total[0] - expected[0]) < 1.0e-12 &&
                        fabs(total[1] - expected[1]) < 1.0e-12,
                    "二维随动压力合力应按当前边长与法向缩放");
    }
    {
        double stretch = 1.25;
        double pi = 3.14159265358979323846;
        double total_x = 0.0;
        double total_y = 0.0;
        double expected_x;
        int node;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0,
                                             &geometry) == CCX_OK,
                      "轴对称随动压力几何构造失败");
        memset(u, 0, sizeof(u));
        for (node = 0; node < geometry.node_count; ++node) {
            u[node * 2] = (stretch - 1.0) *
                          geometry.node_coordinates[node][0];
        }
        status = ccx_solid_pressure_load_follower(
            &geometry, u, 4, pressure, load_follower, NULL, 0, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < geometry.node_count; ++node) {
            total_x += load_follower[node * 2];
            total_y += load_follower[node * 2 + 1];
        }
        expected_x = pressure * 2.0 * pi * stretch;
        SOLID_CHECK(fabs(total_x - expected_x) < 1.0e-12 &&
                        fabs(total_y) < 1.0e-12,
                    "轴对称随动压力应按当前半径 2*pi*r 缩放");
    }
}
