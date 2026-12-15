#include "test_solids_common.h"

/*
 * 检查轴对称单元类型信息、积分规则、形状函数单位分解和雅可比。
 */
void test_axisym_types_and_shape(void)
{
    static const int expected_nodes[6] = {3, 4, 6, 8, 4, 8};
    static const int expected_points[6] = {3, 4, 3, 9, 1, 4};
    size_t type_index;
    CcxElementType parsed;
    CcxSolidGeometry geometry;
    CcxSolidShape shape;
    CcxError error;
    const CcxElementTypeInfo *info;
    const CcxQuadratureRule *rule;
    double sum;
    double derivative_sum[3];
    double point_radius;
    int i;
    int axis;
    int node;
    int status;

    SOLID_CHECK(ccx_element_type_is_axisymmetric(CCX_ELEMENT_CPS4) == 0 &&
                    ccx_element_type_is_axisymmetric(CCX_ELEMENT_CPE4) == 0 &&
                    ccx_element_type_is_axisymmetric(CCX_ELEMENT_C3D8) == 0 &&
                    ccx_element_type_is_axisymmetric(CCX_ELEMENT_CPS4R) == 0,
                "非轴对称实体类型不应被识别为轴对称");
    for (type_index = 0;
         type_index < sizeof(axisym_test_types) / sizeof(axisym_test_types[0]);
         ++type_index) {
        CcxElementType type = axisym_test_types[type_index];
        info = ccx_element_type_info(type);
        SOLID_REQUIRE(info != NULL, "轴对称单元类型信息缺失");
        SOLID_CHECK(info->dimension == 2 && info->dof_per_node == 2 &&
                        info->category == CCX_CATEGORY_SOLID,
                    "轴对称单元维数、自由度或类别错误");
        SOLID_CHECK(info->node_count == expected_nodes[type_index],
                    "轴对称单元节点数错误");
        SOLID_CHECK(info->integration_point_count ==
                        expected_points[type_index],
                    "轴对称单元积分点数错误");
        SOLID_CHECK(ccx_element_type_is_axisymmetric(type) == 1,
                    "轴对称单元类型识别错误");
        SOLID_CHECK(ccx_element_type_from_name(info->name, &parsed) == 1 &&
                        parsed == type,
                    "轴对称单元名称解析错误");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL, "轴对称单元积分规则缺失");
        SOLID_CHECK(rule->point_count == expected_points[type_index],
                    "轴对称单元积分规则点数错误");
        sum = 0.0;
        for (i = 0; i < rule->point_count; ++i) {
            sum += rule->points[i].weight;
        }
        SOLID_CHECK(fabs(sum -
                         ((info->family == CCX_SHAPE_TRI3 ||
                           info->family == CCX_SHAPE_TRI6)
                              ? 0.5
                              : 4.0)) < 1.0e-12,
                    "轴对称单元参考积分权重和错误");
        ccx_error_init(&error);
        SOLID_REQUIRE(create_axisym_geometry(type, 1.0, 1.0, &geometry) ==
                          CCX_OK,
                      "轴对称单元几何创建失败");
        for (i = 0; i < rule->point_count; ++i) {
            status = ccx_solid_shape_evaluate(&geometry, &rule->points[i],
                                              &shape, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            sum = 0.0;
            derivative_sum[0] = 0.0;
            derivative_sum[1] = 0.0;
            derivative_sum[2] = 0.0;
            point_radius = 0.0;
            for (node = 0; node < geometry.node_count; ++node) {
                sum += shape.shape[node];
                point_radius += shape.shape[node] *
                                geometry.node_coordinates[node][0];
                for (axis = 0; axis < 3; ++axis) {
                    derivative_sum[axis] +=
                        shape.derivative_global[node][axis];
                }
            }
            SOLID_CHECK(fabs(sum - 1.0) < 1.0e-12,
                        "轴对称单元形状函数单位分解错误");
            SOLID_CHECK(fabs(derivative_sum[0]) < 1.0e-10 &&
                            fabs(derivative_sum[1]) < 1.0e-10,
                        "轴对称单元形状函数导数零和性质错误");
            SOLID_CHECK(shape.jacobian_det > 0.0 && point_radius > 1.0,
                        "轴对称单元雅可比或积分点半径错误");
        }
    }
}

/*
 * 检查轴对称单元的刚度、常应变、热、体力、质量、压力和几何刚度。
 * 覆盖 CAX3、CAX4、CAX6、CAX8 四种类型，几何范围为 r∈[1,2]、z∈[0,1]。
 */
void test_axisym_patch_and_stiffness(void)
{
    static const double axial_strain = -5.0e-4;
    static const double radial_strain = 1.0e-3;
    static const double shear_strain = 2.0e-4;
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    const CcxQuadratureRule *rule;
    CcxSolidPointResult points[27];
    double d_matrix[36];
    double *stiffness;
    double *mass;
    double displacement[CCX_MAX_ELEMENT_DOFS];
    double internal[CCX_MAX_ELEMENT_DOFS];
    double load[CCX_MAX_ELEMENT_DOFS];
    double thermal_load[CCX_MAX_ELEMENT_DOFS];
    double point_stresses[27 * 6];
    double geo_stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double static_strain[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    double expected_stress[6];
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    double energy;
    double energy_density;
    double expected_energy;
    double volume;
    double int_r;
    double rad;
    double zed;
    double max_value;
    double max_diff;
    double residual;
    double scale;
    double sum_x;
    double sum_y;
    double sum_r;
    double sum_z;
    double pressure = 5.0;
    double alpha_temperature;
    double density = 2.5;
    double acceleration[3] = {3.0, 4.0, 0.0};
    double temperature_change = 50.0;
    double expansion = 2.0e-5;
    int dof_count;
    int point_count = 0;
    int inner_face;
    int node;
    int point;
    int i;
    int j;
    int status;

    static_strain[0] = radial_strain;
    static_strain[1] = axial_strain;
    static_strain[2] = radial_strain;
    static_strain[3] = shear_strain;
    for (type_index = 0;
         type_index < sizeof(axisym_test_types) / sizeof(axisym_test_types[0]);
         ++type_index) {
        CcxElementType type = axisym_test_types[type_index];
        memset(&material, 0, sizeof(material));
        snprintf(material.name, sizeof(material.name), "EL");
        material.young = 1000.0;
        material.poisson = 0.3;
        material.elastic_defined = 1;
        material.density = density;
        material.density_defined = 1;
        material.expansion = expansion;
        material.expansion_defined = 1;
        ccx_error_init(&error);
        SOLID_REQUIRE(create_axisym_geometry(type, 1.0, 1.0, &geometry) ==
                          CCX_OK,
                      "轴对称单元几何创建失败");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL, "轴对称单元积分规则缺失");
        dof_count = geometry.node_count * 2;
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        mass = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(*mass));
        SOLID_REQUIRE(stiffness != NULL && mass != NULL,
                      "分配轴对称单元矩阵失败");
        status = ccx_elastic_solid_matrix(&material, 3, 0, d_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_value = 0.0;
        max_diff = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = stiffness[i * dof_count + j];
                if (fabs(value) > max_value) {
                    max_value = fabs(value);
                }
                if (fabs(value - stiffness[j * dof_count + i]) > max_diff) {
                    max_diff = fabs(value - stiffness[j * dof_count + i]);
                }
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-10 * max_value + 1.0e-14,
                    "轴对称单元刚度不对称");

        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            displacement[node * 2 + 1] = 0.3;
        }
        residual = max_matrix_vector_product(stiffness, displacement, dof_count);
        SOLID_CHECK(residual < 1.0e-8,
                    "轴对称轴向刚体平移产生非零节点力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            displacement[node * 2] = 0.3;
        }
        residual = max_matrix_vector_product(stiffness, displacement, dof_count);
        SOLID_CHECK(residual > 1.0e-3,
                    "轴对称径向平移应产生环向应变刚度");

        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            rad = geometry.node_coordinates[node][0];
            zed = geometry.node_coordinates[node][1];
            displacement[node * 2] = radial_strain * rad;
            displacement[node * 2 + 1] =
                shear_strain * rad + axial_strain * zed;
        }
        for (i = 0; i < 6; ++i) {
            expected_stress[i] = 0.0;
            for (j = 0; j < 6; ++j) {
                expected_stress[i] +=
                    d_matrix[i * 6 + j] * static_strain[j];
            }
        }
        energy = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                energy += displacement[i] * stiffness[i * dof_count + j] *
                          displacement[j];
            }
        }
        energy *= 0.5;
        energy_density = 0.0;
        for (i = 0; i < 6; ++i) {
            energy_density += 0.5 * static_strain[i] * expected_stress[i];
        }
        int_r = (geometry.info->family == CCX_SHAPE_TRI3 ||
                 geometry.info->family == CCX_SHAPE_TRI6)
                    ? 2.0 / 3.0
                    : 1.5;
        volume = 2.0 * solid_test_pi * int_r;
        expected_energy = energy_density * volume;
        SOLID_CHECK(fabs(energy - expected_energy) <=
                        1.0e-9 * (1.0 + fabs(expected_energy)),
                    "轴对称常应变场应变能错误");

        status = ccx_solid_integration_results(
            &geometry, &material, displacement, NULL, points, 27, &point_count,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (point = 0; point < point_count; ++point) {
            for (i = 0; i < 6; ++i) {
                SOLID_CHECK(fabs(points[point].strain[i] -
                                 static_strain[i]) < 1.0e-12,
                            "轴对称常应变场总应变错误");
                SOLID_CHECK(fabs(points[point].stress[i] -
                                 expected_stress[i]) < 1.0e-8,
                            "轴对称常应变场应力错误");
            }
        }

        alpha_temperature = expansion * temperature_change;
        for (node = 0; node < geometry.node_count; ++node) {
            nodal_temperature[node] = temperature_change;
            rad = geometry.node_coordinates[node][0];
            zed = geometry.node_coordinates[node][1];
            displacement[node * 2] = alpha_temperature * rad;
            displacement[node * 2 + 1] = alpha_temperature * zed;
        }
        status = ccx_solid_integration_results(
            &geometry, &material, displacement, nodal_temperature, points, 27,
            &point_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (point = 0; point < point_count; ++point) {
            for (i = 0; i < 6; ++i) {
                SOLID_CHECK(fabs(points[point].stress[i]) < 1.0e-8,
                            "轴对称自由热膨胀应力应接近零");
                SOLID_CHECK(fabs(points[point].strain[i] -
                                 ((i < 3) ? alpha_temperature : 0.0)) <
                                1.0e-12,
                            "轴对称自由热膨胀应变错误");
            }
        }
        status = ccx_solid_thermal_load(&geometry, &material, nodal_temperature,
                                        thermal_load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(internal, 0, sizeof(internal));
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                internal[i] += stiffness[i * dof_count + j] * displacement[j];
            }
        }
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count; ++i) {
            if (fabs(internal[i] - thermal_load[i]) > max_diff) {
                max_diff = fabs(internal[i] - thermal_load[i]);
            }
            if (fabs(thermal_load[i]) > max_value) {
                max_value = fabs(thermal_load[i]);
            }
        }
        SOLID_CHECK(max_value > 1.0e-6,
                    "轴对称热载荷不应为零");
        SOLID_CHECK(max_diff <= 1.0e-8 * (1.0 + max_value),
                    "轴对称刚度自由热膨胀与热载荷不平衡");

        status = ccx_solid_body_load(&geometry, density, acceleration, load,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum_x = 0.0;
        sum_y = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            sum_x += load[node * 2];
            sum_y += load[node * 2 + 1];
        }
        SOLID_CHECK(fabs(sum_x -
                         2.0 * solid_test_pi * density * acceleration[0] *
                             int_r) < 1.0e-9,
                    "轴对称径向体力合力错误");
        SOLID_CHECK(fabs(sum_y -
                         2.0 * solid_test_pi * density * acceleration[1] *
                             int_r) < 1.0e-9,
                    "轴对称轴向体力合力错误");

        status = ccx_solid_mass(&geometry, &material, mass, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum_r = 0.0;
        sum_z = 0.0;
        for (i = 0; i < geometry.node_count; ++i) {
            for (j = 0; j < geometry.node_count; ++j) {
                sum_r += mass[(i * 2) * dof_count + (j * 2)];
                sum_z += mass[(i * 2 + 1) * dof_count + (j * 2 + 1)];
            }
        }
        scale = density * 2.0 * solid_test_pi * int_r;
        SOLID_CHECK(fabs(sum_r - scale) < 1.0e-9 &&
                        fabs(sum_z - scale) < 1.0e-9,
                    "轴对称一致质量总量错误");

        status = ccx_solid_pressure_load(&geometry, 1, pressure, load,
                                         &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum_x = 0.0;
        sum_y = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            sum_x += load[node * 2];
            sum_y += load[node * 2 + 1];
        }
        SOLID_CHECK(fabs(sum_x) < 1.0e-9 &&
                        fabs(sum_y -
                             pressure * 2.0 * solid_test_pi * 1.5) < 1.0e-9,
                    "轴对称底边压力合力错误");
        inner_face = (geometry.info->family == CCX_SHAPE_TRI3 ||
                      geometry.info->family == CCX_SHAPE_TRI6)
                         ? 3
                         : 4;
        status = ccx_solid_pressure_load(&geometry, inner_face, pressure,
                                         load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum_x = 0.0;
        sum_y = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            sum_x += load[node * 2];
            sum_y += load[node * 2 + 1];
        }
        SOLID_CHECK(fabs(sum_x -
                         pressure * 2.0 * solid_test_pi * 1.0) < 1.0e-9 &&
                        fabs(sum_y) < 1.0e-9,
                    "轴对称内边压力合力错误");

        memset(point_stresses, 0, sizeof(point_stresses));
        for (point = 0; point < rule->point_count; ++point) {
            point_stresses[point * 6 + 2] = 100.0;
        }
        status = ccx_solid_geometric_stiffness(
            &geometry, point_stresses, rule->point_count, geo_stiffness,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                if (fabs(geo_stiffness[i * dof_count + j] -
                         geo_stiffness[j * dof_count + i]) > max_diff) {
                    max_diff = fabs(geo_stiffness[i * dof_count + j] -
                                    geo_stiffness[j * dof_count + i]);
                }
                if (fabs(geo_stiffness[i * dof_count + j]) > max_value) {
                    max_value = fabs(geo_stiffness[i * dof_count + j]);
                }
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-10 * max_value + 1.0e-14,
                    "轴对称环向应力几何刚度不对称");
        for (i = 0; i < geometry.node_count; ++i) {
            SOLID_CHECK(geo_stiffness[(i * 2) * dof_count + i * 2] > 0.0,
                        "轴对称环向应力应产生正的径向几何刚度");
            for (j = 0; j < dof_count; ++j) {
                if ((j % 2) == 1) {
                    SOLID_CHECK(fabs(geo_stiffness[(i * 2 + 1) * dof_count +
                                                   j]) < 1.0e-10,
                                "轴对称环向应力不应产生轴向几何刚度");
                }
            }
        }

        memset(point_stresses, 0, sizeof(point_stresses));
        for (point = 0; point < rule->point_count; ++point) {
            point_stresses[point * 6 + 1] = 50.0;
        }
        status = ccx_solid_geometric_stiffness(
            &geometry, point_stresses, rule->point_count, geo_stiffness,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < geometry.node_count; ++i) {
            for (j = 0; j < geometry.node_count; ++j) {
                double radial_block =
                    geo_stiffness[(i * 2) * dof_count + j * 2];
                double axial_block =
                    geo_stiffness[(i * 2 + 1) * dof_count + j * 2 + 1];
                if (fabs(radial_block - axial_block) > max_diff) {
                    max_diff = fabs(radial_block - axial_block);
                }
                if (fabs(axial_block) > max_value) {
                    max_value = fabs(axial_block);
                }
            }
        }
        SOLID_CHECK(max_value > 1.0e-6,
                    "轴对称轴向应力应产生非零几何刚度");
        SOLID_CHECK(max_diff <= 1.0e-9 * max_value + 1.0e-14,
                    "轴对称轴向应力径向与轴向几何刚度应相等");
        free(stiffness);
        free(mass);
    }
}

/*
 * 检查 CAX3、CAX4、CAX6 和 CAX8 的自由热膨胀整体输入求解。
 */
void test_axisym_thermal_static_inputs(void)
{
    size_t type_index;

    for (type_index = 0;
         type_index < sizeof(axisym_test_types) / sizeof(axisym_test_types[0]);
         ++type_index) {
        CcxElementType type = axisym_test_types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        char name[64];

        SOLID_REQUIRE(info != NULL, "轴对称单元类型信息缺失");
        snprintf(name, sizeof(name), "axisym_%s_thermal.inp", info->name);
        run_axisym_thermal_case(name, type);
    }
}

/*
 * 检查 CAX4 与 CAX8 厚壁圆筒内压整体算例。
 */
void test_axisym_pressure_static_inputs(void)
{
    static const char *const cax4_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.25,0,0\n3,1.5,0,0\n4,1.75,0,0\n5,2,0,0\n"
        "6,1,1,0\n7,1.25,1,0\n8,1.5,1,0\n9,1.75,1,0\n10,2,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n"
        "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
        "*NSET,NSET=NBOT\n1,2,3,4,5\n"
        "*ELSET,ELSET=EINNER\n1\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNBOT,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEINNER,P4,1.0\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const cax8_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.5,0,0\n3,1.5,1,0\n4,1,1,0\n5,1.25,0,0\n"
        "6,1.5,0.5,0\n7,1.25,1,0\n8,1,0.5,0\n9,2,0,0\n10,2,1,0\n"
        "11,1.75,0,0\n12,2,0.5,0\n13,1.75,1,0\n"
        "*ELEMENT,TYPE=CAX8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
        "*NSET,NSET=NBOT\n1,2,5,9,11\n"
        "*ELSET,ELSET=EINNER\n1\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNBOT,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEINNER,P4,1.0\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const cax4r_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.25,0,0\n3,1.5,0,0\n4,1.75,0,0\n5,2,0,0\n"
        "6,1,1,0\n7,1.25,1,0\n8,1.5,1,0\n9,1.75,1,0\n10,2,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=EALL\n"
        "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
        "*NSET,NSET=NBOT\n1,2,3,4,5\n"
        "*ELSET,ELSET=EINNER\n1\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNBOT,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEINNER,P4,1.0\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const cax8r_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.5,0,0\n3,1.5,1,0\n4,1,1,0\n5,1.25,0,0\n"
        "6,1.5,0.5,0\n7,1.25,1,0\n8,1,0.5,0\n9,2,0,0\n10,2,1,0\n"
        "11,1.75,0,0\n12,2,0.5,0\n13,1.75,1,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
        "*NSET,NSET=NBOT\n1,2,5,9,11\n"
        "*ELSET,ELSET=EINNER\n1\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNBOT,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEINNER,P4,1.0\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";

    run_axisym_cylinder_case("cax4_cylinder.inp", cax4_input, 10, 2.0e-2);
    run_axisym_cylinder_case("cax8_cylinder.inp", cax8_input, 13, 5.0e-3);
    run_axisym_cylinder_case("cax4r_cylinder.inp", cax4r_input, 10, 2.0e-2);
    run_axisym_cylinder_case("cax8r_cylinder.inp", cax8r_input, 13, 5.0e-3);
}

/*
 * 检查平面应力和平面应变旋转直杆整体解析解。
 */
void test_centrifugal_plane_bar(void)
{
    run_centrifugal_plane_bar("centrif_cps4_bar.inp", "CPS4", 0);
    run_centrifugal_plane_bar("centrif_cpe4_bar.inp", "CPE4", 1);
}

/*
 * 检查 CAX4 与 CAX8 旋转厚壁圆筒平面应变解析解。
 */
void test_centrifugal_axisym_cylinder(void)
{
    static const char *const cax4_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.25,0,0\n3,1.5,0,0\n4,1.75,0,0\n5,2,0,0\n"
        "6,1,1,0\n7,1.25,1,0\n8,1.5,1,0\n9,1.75,1,0\n10,2,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n"
        "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const cax8_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.5,0,0\n3,1.5,1,0\n4,1,1,0\n5,1.25,0,0\n"
        "6,1.5,0.5,0\n7,1.25,1,0\n8,1,0.5,0\n9,2,0,0\n10,2,1,0\n"
        "11,1.75,0,0\n12,2,0.5,0\n13,1.75,1,0\n"
        "*ELEMENT,TYPE=CAX8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const cax4r_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.25,0,0\n3,1.5,0,0\n4,1.75,0,0\n5,2,0,0\n"
        "6,1,1,0\n7,1.25,1,0\n8,1.5,1,0\n9,1.75,1,0\n10,2,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=EALL\n"
        "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const cax8r_input =
        "*NODE,NSET=NALL\n"
        "1,1,0,0\n2,1.5,0,0\n3,1.5,1,0\n4,1,1,0\n5,1.25,0,0\n"
        "6,1.5,0.5,0\n7,1.25,1,0\n8,1,0.5,0\n9,2,0,0\n10,2,1,0\n"
        "11,1.75,0,0\n12,2,0.5,0\n13,1.75,1,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.0\n"
        "*BOUNDARY\nNALL,2,2\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";

    run_centrifugal_axisym_case("centrif_cax4_cylinder.inp", cax4_input, 10,
                                2.0e-2);
    run_centrifugal_axisym_case("centrif_cax8_cylinder.inp", cax8_input, 13,
                                5.0e-3);
    run_centrifugal_axisym_case("centrif_cax4r_cylinder.inp", cax4r_input, 10,
                                2.0e-2);
    run_centrifugal_axisym_case("centrif_cax8r_cylinder.inp", cax8r_input, 13,
                                5.0e-3);
}

/*
 * 检查未支持轴对称类型、负半径和非正积分半径的错误输入。
 */
void test_axisym_errors(void)
{
    static const char *const unsupported_input =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4I,ELSET=EALL\n1,1,2,3,4\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxSolidGeometry geometry;
    CcxMaterial material;
    double stiffness[16 * 16];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("cax4i_unsupported.inp", unsupported_input,
                              &model, &spec, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "不支持") != NULL,
                "未实现的轴对称单元类型应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    memset(&material, 0, sizeof(material));
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    ccx_error_init(&error);
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4, -2.0, 1.0,
                                         &geometry) == CCX_OK,
                  "负半径轴对称几何创建失败");
    status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
    SOLID_CHECK(status == CCX_ERR_MODEL &&
                    strstr(error.message, "半径") != NULL,
                "轴对称负积分半径应明确报错");
}

