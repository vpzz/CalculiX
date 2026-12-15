#include "test_solids_common.h"

/*
 * 检查全部实体单元的形状函数单位分解和自然坐标导数零和性质。
 */
void test_shape_partition(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxSolidShape shape;
    CcxError error;
    const CcxQuadratureRule *rule;
    double sum;
    double derivative_sum[3];
    int i;
    int axis;
    int status;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK,
                      "单位几何创建失败");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL && rule->point_count > 0,
                      "积分规则缺失");
        SOLID_REQUIRE(rule->point_count ==
                          geometry.info->integration_point_count,
                      "积分点数量与类型信息不一致");
        for (i = 0; i < rule->point_count; ++i) {
            status = ccx_solid_shape_evaluate(&geometry, &rule->points[i],
                                              &shape, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            sum = 0.0;
            derivative_sum[0] = 0.0;
            derivative_sum[1] = 0.0;
            derivative_sum[2] = 0.0;
            for (int node = 0; node < geometry.node_count; ++node) {
                sum += shape.shape[node];
                for (axis = 0; axis < 3; ++axis) {
                    derivative_sum[axis] +=
                        shape.derivative_global[node][axis];
                }
            }
            SOLID_CHECK(fabs(sum - 1.0) < 1.0e-12,
                        "形状函数单位分解不成立");
            for (axis = 0; axis < 3; ++axis) {
                SOLID_CHECK(fabs(derivative_sum[axis]) < 1.0e-10,
                            "形状函数导数零和性质不成立");
            }
            SOLID_CHECK(shape.jacobian_det > 0.0,
                        "标准单元雅可比行列式应为正");
        }
    }
}

/*
 * 检查全部实体单元在刚体平移和刚体小转动下不产生节点内力。
 */
void test_rigid_body_modes(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxError error;
    double *stiffness;
    double displacement[CCX_MAX_ELEMENT_DOFS];
    double translation[3] = {0.3, -0.2, 0.1};
    double rotation[3] = {0.1, -0.15, 0.2};
    int dof_count;
    int node;
    int axis;
    int status;
    double residual;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 1.5, &geometry) == CCX_OK,
                      "单位几何创建失败");
        dof_count = geometry.node_count * geometry.dof_per_node;
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        SOLID_REQUIRE(stiffness != NULL, "分配刚度矩阵失败");
        status = ccx_solid_stiffness(&geometry, NULL, stiffness, &error);
        if (status == CCX_OK) {
            SOLID_CHECK(0, "空材料应被刚度计算拒绝");
            free(stiffness);
            continue;
        }
        {
            CcxMaterial material;
            memset(&material, 0, sizeof(material));
            material.young = 1000.0;
            material.poisson = 0.3;
            material.elastic_defined = 1;
            status = ccx_solid_stiffness(&geometry, &material, stiffness,
                                         &error);
        }
        SOLID_REQUIRE(status == CCX_OK, error.message);

        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            for (axis = 0; axis < geometry.dof_per_node; ++axis) {
                displacement[node * geometry.dof_per_node + axis] =
                    translation[axis];
            }
        }
        residual = max_matrix_vector_product(stiffness, displacement, dof_count);
        SOLID_CHECK(residual < 1.0e-8,
                    "刚体平移产生非零单元节点力");

        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            const double *x = geometry.node_coordinates[node];
            if (geometry.dimension == 2) {
                displacement[node * 2] = -rotation[2] * x[1];
                displacement[node * 2 + 1] = rotation[2] * x[0];
            } else {
                displacement[node * 3] =
                    rotation[1] * x[2] - rotation[2] * x[1];
                displacement[node * 3 + 1] =
                    rotation[2] * x[0] - rotation[0] * x[2];
                displacement[node * 3 + 2] =
                    rotation[0] * x[1] - rotation[1] * x[0];
            }
        }
        residual = max_matrix_vector_product(stiffness, displacement, dof_count);
        SOLID_CHECK(residual < 1.0e-8,
                    "刚体小转动产生非零单元节点力");
        free(stiffness);
    }
}

/*
 * 检查全部实体单元在线性位移场下给出常应变和对应常应力。
 */
void test_constant_strain_patch(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    CcxSolidPointResult points[27];
    double strain[6] = {0.001, -0.0005, 0.0002, 0.0006, -0.0003, 0.0004};
    double effective_strain[6];
    double d_matrix[36];
    double expected_stress[6];
    double expected_ezz;
    int point_count = 0;
    int plane_strain;
    int status;
    int node;
    int point;
    int component;
    double displacement_value[CCX_MAX_ELEMENT_DOFS];
    double gamma_xy;
    double gamma_xz;
    double gamma_yz;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 2.0, &geometry) == CCX_OK,
                      "单位几何创建失败");
        SOLID_REQUIRE(geometry.dimension == 2 || geometry.dimension == 3,
                      "实体单元维数错误");
        plane_strain = solid_test_is_plane_strain(type);
        status = ccx_elastic_solid_matrix(&material, geometry.dimension,
                                          plane_strain, d_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        gamma_xy = strain[3];
        gamma_xz = geometry.dimension == 3 ? strain[4] : 0.0;
        gamma_yz = geometry.dimension == 3 ? strain[5] : 0.0;
        memset(effective_strain, 0, sizeof(effective_strain));
        effective_strain[0] = strain[0];
        effective_strain[1] = strain[1];
        effective_strain[3] = strain[3];
        if (geometry.dimension == 3) {
            effective_strain[2] = strain[2];
            effective_strain[4] = strain[4];
            effective_strain[5] = strain[5];
        }
        memset(displacement_value, 0, sizeof(displacement_value));
        for (node = 0; node < geometry.node_count; ++node) {
            double x = geometry.node_coordinates[node][0];
            double y = geometry.node_coordinates[node][1];
            double z = geometry.node_coordinates[node][2];
            if (geometry.dimension == 2) {
                displacement_value[node * 2] =
                    strain[0] * x + 0.5 * gamma_xy * y;
                displacement_value[node * 2 + 1] =
                    strain[1] * y + 0.5 * gamma_xy * x;
            } else {
                displacement_value[node * 3] =
                    strain[0] * x + 0.5 * gamma_xy * y +
                    0.5 * gamma_xz * z;
                displacement_value[node * 3 + 1] =
                    strain[1] * y + 0.5 * gamma_xy * x +
                    0.5 * gamma_yz * z;
                displacement_value[node * 3 + 2] =
                    strain[2] * z + 0.5 * gamma_xz * x +
                    0.5 * gamma_yz * y;
            }
        }
        status = ccx_solid_integration_results(
            &geometry, &material, displacement_value, NULL, points, 27,
            &point_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(point_count == geometry.info->integration_point_count,
                    "积分结果数量错误");
        if (geometry.dimension == 2) {
            expected_ezz = plane_strain
                               ? 0.0
                               : -material.poisson / (1.0 - material.poisson) *
                                     (strain[0] + strain[1]);
        } else {
            expected_ezz = strain[2];
        }
        for (point = 0; point < point_count; ++point) {
            for (component = 0; component < 6; ++component) {
                SOLID_CHECK(fabs(points[point].strain[component] -
                                 (component == 2 ? expected_ezz
                                                 : (geometry.dimension == 2 &&
                                                            component >= 4
                                                        ? 0.0
                                                        : strain[component]))) <
                                1.0e-10,
                            "常应变场总应变结果错误");
            }
            for (component = 0; component < 6; ++component) {
                expected_stress[component] = 0.0;
                for (int k = 0; k < 6; ++k) {
                    expected_stress[component] +=
                        d_matrix[component * 6 + k] * effective_strain[k];
                }
                SOLID_CHECK(fabs(points[point].stress[component] -
                                 expected_stress[component]) < 1.0e-8,
                            "常应变场应力结果错误");
            }
        }
    }
}

/*
 * 检查二维边压力和三维面压力等效节点力的合力大小与方向。
 */
void test_pressure_resultants(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxError error;
    double load[CCX_MAX_ELEMENT_DOFS];
    double sum[3];
    double expected[3];
    double pressure = 5.0;
    double thickness = 2.0;
    int node;
    int dof;
    int status;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, thickness, &geometry) == CCX_OK,
                      "单位几何创建失败");
        memset(load, 0, sizeof(load));
        status = ccx_solid_pressure_load(&geometry, 1, pressure, load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum[0] = 0.0;
        sum[1] = 0.0;
        sum[2] = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            for (dof = 0; dof < geometry.dof_per_node; ++dof) {
                sum[dof] += load[node * geometry.dof_per_node + dof];
            }
        }
        expected[0] = 0.0;
        expected[1] = 0.0;
        expected[2] = 0.0;
        if (geometry.dimension == 2) {
            expected[1] = pressure * 1.0 * thickness;
        } else if (geometry.info->family == CCX_SHAPE_TET4 ||
                   geometry.info->family == CCX_SHAPE_TET10) {
            expected[2] = pressure * 0.5;
        } else {
            expected[2] = pressure * 1.0;
        }
        for (dof = 0; dof < geometry.dof_per_node; ++dof) {
            SOLID_CHECK(fabs(sum[dof] - expected[dof]) < 1.0e-10,
                        "压力载荷面 1 合力错误");
        }
        if (geometry.dimension == 3 &&
            (geometry.info->family == CCX_SHAPE_HEX8 ||
             geometry.info->family == CCX_SHAPE_HEX20)) {
            memset(load, 0, sizeof(load));
            status = ccx_solid_pressure_load(&geometry, 2, pressure, load,
                                             &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            sum[0] = 0.0;
            sum[1] = 0.0;
            sum[2] = 0.0;
            for (node = 0; node < geometry.node_count; ++node) {
                for (dof = 0; dof < 3; ++dof) {
                    sum[dof] += load[node * 3 + dof];
                }
            }
            SOLID_CHECK(fabs(sum[0]) < 1.0e-10 &&
                            fabs(sum[1]) < 1.0e-10 &&
                            fabs(sum[2] + pressure) < 1.0e-10,
                        "六面体顶面压力合力错误");
        }
    }
}

/*
 * 检查二维面积分和三维体积分的体力合力与体积分结果一致。
 */
void test_body_load_resultants(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxError error;
    double load[CCX_MAX_ELEMENT_DOFS];
    double sum[3];
    double density = 2.5;
    double acceleration[3] = {3.0, 4.0, 5.0};
    double volume;
    int node;
    int dof;
    int status;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 2.0, &geometry) == CCX_OK,
                      "单位几何创建失败");
        memset(load, 0, sizeof(load));
        status = ccx_solid_body_load(&geometry, density, acceleration, load,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum[0] = 0.0;
        sum[1] = 0.0;
        sum[2] = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            for (dof = 0; dof < geometry.dof_per_node; ++dof) {
                sum[dof] += load[node * geometry.dof_per_node + dof];
            }
        }
        if (geometry.dimension == 2) {
            volume = ((geometry.info->family == CCX_SHAPE_TRI3 ||
                       geometry.info->family == CCX_SHAPE_TRI6)
                          ? 0.5
                          : 1.0) *
                     2.0;
            SOLID_CHECK(fabs(sum[0] - density * acceleration[0] * volume) <
                            1.0e-10 &&
                            fabs(sum[1] - density * acceleration[1] * volume) <
                                1.0e-10,
                        "二维体力合力错误");
        } else {
            volume = (geometry.info->family == CCX_SHAPE_TET4 ||
                      geometry.info->family == CCX_SHAPE_TET10)
                         ? 1.0 / 6.0
                         : 1.0;
            for (dof = 0; dof < 3; ++dof) {
                SOLID_CHECK(fabs(sum[dof] -
                                 density * acceleration[dof] * volume) <
                                1.0e-10,
                            "三维体力合力错误");
            }
        }
    }
}

/*
 * 检查各类实体单元离心体力合力的解析值、绕轴力矩对称性和轴限制错误。
 */
void test_centrifugal_solid_modules(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxError error;
    double load[CCX_MAX_ELEMENT_DOFS];
    double sum[3];
    double shear_axis[3] = {0.0, 0.0, 1.0};
    double radial_axis[3] = {0.0, 1.0, 0.0};
    double center[3] = {0.0, 0.0, 0.0};
    double density = 2.0;
    double omega_squared = 3.0;
    double expected_x;
    double expected_y;
    double expected_radial;
    double volume;
    double centroid_x;
    double centroid_y;
    double torque;
    double radial_integral;
    int node;
    int dof;
    int status;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 2.0, &geometry) == CCX_OK,
                      "离心体力单位几何创建失败");
        memset(load, 0, sizeof(load));
        status = ccx_solid_centrifugal_load(
            &geometry, density, omega_squared, center, shear_axis, load,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (dof = 0; dof < 3; ++dof) {
            sum[dof] = 0.0;
        }
        for (node = 0; node < geometry.node_count; ++node) {
            for (dof = 0; dof < geometry.dof_per_node; ++dof) {
                sum[dof] += load[node * geometry.dof_per_node + dof];
            }
        }
        if (info->family == CCX_SHAPE_TRI3 ||
            info->family == CCX_SHAPE_TRI6) {
            volume = 0.5 * 2.0;
            centroid_x = 1.0 / 3.0;
            centroid_y = 1.0 / 3.0;
        } else if (info->family == CCX_SHAPE_QUAD4 ||
                   info->family == CCX_SHAPE_QUAD8) {
            volume = 1.0 * 2.0;
            centroid_x = 0.5;
            centroid_y = 0.5;
        } else if (info->family == CCX_SHAPE_TET4 ||
                   info->family == CCX_SHAPE_TET10) {
            volume = 1.0 / 6.0;
            centroid_x = 0.25;
            centroid_y = 0.25;
        } else {
            volume = 1.0;
            centroid_x = 0.5;
            centroid_y = 0.5;
        }
        expected_x = density * omega_squared * volume * centroid_x;
        expected_y = density * omega_squared * volume * centroid_y;
        SOLID_CHECK(fabs(sum[0] - expected_x) < 1.0e-10 &&
                        fabs(sum[1] - expected_y) < 1.0e-10,
                    "实体离心体力 x/y 合力与体积分解析值不一致");
        if (geometry.dimension == 3) {
            SOLID_CHECK(fabs(sum[2]) < 1.0e-10,
                        "绕 z 轴旋转的实体离心体力 z 合力应为零");
        }
        torque = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            double fx = load[node * geometry.dof_per_node];
            double fy = load[node * geometry.dof_per_node + 1];
            torque += geometry.node_coordinates[node][0] * fy -
                      geometry.node_coordinates[node][1] * fx;
        }
        SOLID_CHECK(fabs(torque) < 1.0e-10,
                    "径向离心体力应产生零绕轴力矩");
    }

    for (type_index = 0;
         type_index < sizeof(axisym_test_types) / sizeof(axisym_test_types[0]);
         ++type_index) {
        CcxElementType type = axisym_test_types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);

        ccx_error_init(&error);
        SOLID_REQUIRE(create_axisym_geometry(type, 1.0, 1.0, &geometry) ==
                          CCX_OK,
                      "轴对称离心体力几何创建失败");
        memset(load, 0, sizeof(load));
        status = ccx_solid_centrifugal_load(
            &geometry, density, omega_squared, center, radial_axis, load,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        sum[0] = 0.0;
        sum[1] = 0.0;
        for (node = 0; node < geometry.node_count; ++node) {
            sum[0] += load[node * 2];
            sum[1] += load[node * 2 + 1];
        }
        if (info->family == CCX_SHAPE_TRI3 ||
            info->family == CCX_SHAPE_TRI6) {
            radial_integral = 11.0 / 12.0;
        } else {
            radial_integral = 7.0 / 3.0;
        }
        expected_radial = 2.0 * solid_test_pi * density * omega_squared *
                          radial_integral;
        SOLID_CHECK(fabs(sum[0] - expected_radial) < 1.0e-10,
                    "轴对称离心体力径向合力与 2*pi*r 体积分不一致");
        SOLID_CHECK(fabs(sum[1]) < 1.0e-10,
                    "轴对称离心体力不应产生轴向节点力");
    }

    ccx_error_init(&error);
    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_CPS4, 2.0, &geometry) ==
                      CCX_OK,
                  "平面离心错误测试几何创建失败");
    memset(load, 0, sizeof(load));
    status = ccx_solid_centrifugal_load(
        &geometry, density, omega_squared, center,
        (const double[3]){1.0, 0.0, 0.0}, load, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "平面") != NULL,
                "平面离心载荷不平行 z 轴的旋转轴应明确报错");

    ccx_error_init(&error);
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0, &geometry) ==
                      CCX_OK,
                  "轴对称离心错误测试几何创建失败");
    memset(load, 0, sizeof(load));
    status = ccx_solid_centrifugal_load(
        &geometry, density, omega_squared, center, shear_axis, load, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "y 轴") != NULL,
                "轴对称离心载荷不平行 y 轴的旋转轴应明确报错");
    ccx_error_init(&error);
    status = ccx_solid_centrifugal_load(
        &geometry, density, omega_squared,
        (const double[3]){0.5, 0.0, 0.0}, radial_axis, load, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "r=0") != NULL,
                "轴对称离心载荷轴上点 x 非零应明确报错");
    ccx_error_init(&error);
    status = ccx_solid_centrifugal_load(
        &geometry, 0.0, omega_squared, center, radial_axis, load, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "密度") != NULL,
                "实体离心载荷缺少正密度应明确报错");
    ccx_error_init(&error);
    status = ccx_solid_centrifugal_load(
        &geometry, density, 0.0, center, radial_axis, load, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "ω²") != NULL,
                "实体离心载荷非正 ω² 应明确报错");
}

/*
 * 检查常热膨胀下的自由热应变、热应力和热载荷自平衡。
 */
void test_thermal_expansion_patch(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    CcxSolidPointResult points[27];
    double d_matrix[36];
    double expansion_strain[6];
    double expected_stress[6];
    double mechanical_strain[6];
    double displacement[CCX_MAX_ELEMENT_DOFS];
    double thermal_load[CCX_MAX_ELEMENT_DOFS];
    double load_sum;
    double temperature_change = 50.0;
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    int point_count;
    int plane_strain;
    int status;
    int node;
    int point;
    int component;
    int dof;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    material.expansion = 2.0e-5;
    material.expansion_defined = 1;
    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK,
                      "单位几何创建失败");
        plane_strain = solid_test_is_plane_strain(type);
        status = ccx_elastic_solid_matrix(&material, geometry.dimension,
                                          plane_strain, d_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            nodal_temperature[node] = temperature_change;
        }
        for (node = 0; node < geometry.node_count; ++node) {
            for (dof = 0; dof < geometry.dof_per_node; ++dof) {
                displacement[node * geometry.dof_per_node + dof] =
                    material.expansion * temperature_change *
                    geometry.node_coordinates[node][dof];
            }
        }
        status = ccx_solid_integration_results(
            &geometry, &material, displacement, nodal_temperature, points, 27,
            &point_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_elastic_thermal_strain(
            &material, temperature_change, expansion_strain, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (point = 0; point < point_count; ++point) {
            for (component = 0; component < 6; ++component) {
                if (geometry.dimension == 2) {
                    mechanical_strain[component] =
                        (component >= 2 && plane_strain)
                            ? -expansion_strain[component]
                            : 0.0;
                } else {
                    mechanical_strain[component] = 0.0;
                }
            }
            for (component = 0; component < 6; ++component) {
                expected_stress[component] = 0.0;
                for (int k = 0; k < 6; ++k) {
                    expected_stress[component] +=
                        d_matrix[component * 6 + k] * mechanical_strain[k];
                }
                SOLID_CHECK(fabs(points[point].stress[component] -
                                 expected_stress[component]) < 1.0e-8,
                            "自由热膨胀应力结果错误");
            }
        }
        memset(thermal_load, 0, sizeof(thermal_load));
        status = ccx_solid_thermal_load(&geometry, &material,
                                        nodal_temperature, thermal_load,
                                        &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        load_sum = 0.0;
        for (node = 0; node < geometry.node_count * geometry.dof_per_node;
             ++node) {
            load_sum += thermal_load[node];
        }
        SOLID_CHECK(fabs(load_sum) < 1.0e-9, "常温差热载荷总和应为零");
    }
}

/*
 * 检查全部实体单元把常数积分点结果外推到节点时保持常值。
 */
void test_node_extrapolation_constant(void)
{
    size_t type_index;
    CcxSolidGeometry geometry;
    CcxError error;
    double point_values[27 * 6];
    double nodal_values[CCX_MAX_ELEMENT_NODES * 6];
    const double expected[6] = {1.0, -2.0, 3.0, 0.5, -0.25, 4.0};
    const CcxQuadratureRule *rule;
    int i;
    int j;
    int node;
    int status;

    for (type_index = 0;
         type_index < sizeof(solid_test_types) / sizeof(solid_test_types[0]);
         ++type_index) {
        CcxElementType type = solid_test_types[type_index];
        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK,
                      "单位几何创建失败");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL, "积分规则缺失");
        for (i = 0; i < rule->point_count; ++i) {
            for (j = 0; j < 6; ++j) {
                point_values[i * 6 + j] = expected[j];
            }
        }
        status = ccx_solid_extrapolate_to_nodes(
            &geometry, point_values, rule->point_count, nodal_values, 6,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < geometry.node_count; ++node) {
            for (j = 0; j < 6; ++j) {
                SOLID_CHECK(fabs(nodal_values[node * 6 + j] - expected[j]) <
                                1.0e-9,
                            "常数积分点结果外推后未保持常值");
            }
        }
    }
}

/*
 * 检查 C3D20R 的 8 点减缩积分、刚体位移、常应变、能量与单轴拉伸合力。
 * 使用单位立方体，比较解析应变能、应力积分结果和顶底面轴力合力。
 */
void test_c3d20r_reduced_integration(void)
{
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    const CcxElementTypeInfo *info;
    const CcxQuadratureRule *rule;
    CcxSolidPointResult points[8];
    double stiffness[60 * 60];
    double displacement[60];
    double internal[60];
    double strain[6] = {0.001, -0.0005, 0.0002, 0.0006, -0.0003, 0.0004};
    double energy;
    double analytic_energy;
    double top_force;
    double bottom_force;
    double lateral_force[2];
    double young = 1000.0;
    double poisson = 0.3;
    double stress_zz = 100.0;
    double axial_strain;
    double lateral_strain;
    int point_count = 0;
    int node;
    int point;
    int component;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    info = ccx_element_type_info(CCX_ELEMENT_C3D20R);
    SOLID_REQUIRE(info != NULL, "C3D20R 类型信息缺失");
    SOLID_CHECK(strcmp(info->name, "C3D20R") == 0 &&
                    info->family == CCX_SHAPE_HEX20 &&
                    info->category == CCX_CATEGORY_SOLID &&
                    info->dimension == 3 && info->node_count == 20 &&
                    info->dof_per_node == 3 &&
                    info->integration_point_count == 8 &&
                    info->face_count == 6 && info->face_node_count == 8,
                "C3D20R 类型表项字段错误");
    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D20R, 1.0, &geometry) ==
                      CCX_OK,
                  "C3D20R 单位几何创建失败");
    rule = ccx_solid_quadrature(CCX_ELEMENT_C3D20R);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 8,
                  "C3D20R 应使用 8 个减缩积分点");
    for (i = 0; i < rule->point_count; ++i) {
        SOLID_CHECK(fabs(rule->points[i].weight - 1.0) < 1.0e-14,
                    "C3D20R 高斯积分权重应为 1");
        for (j = 0; j < 3; ++j) {
            SOLID_CHECK(fabs(fabs(rule->points[i].natural[j]) - 1.0 / sqrt(3.0)) <
                            1.0e-14,
                        "C3D20R 积分点坐标应为 ±1/sqrt(3)");
        }
    }

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = young;
    material.poisson = poisson;
    material.elastic_defined = 1;

    /* 单轴拉伸：u_x = -nu*sigma/E*x，u_y = -nu*sigma/E*y，u_z = sigma/E*z。 */
    axial_strain = stress_zz / young;
    lateral_strain = -poisson * stress_zz / young;
    memset(displacement, 0, sizeof(displacement));
    for (node = 0; node < geometry.node_count; ++node) {
        displacement[node * 3] =
            lateral_strain * geometry.node_coordinates[node][0];
        displacement[node * 3 + 1] =
            lateral_strain * geometry.node_coordinates[node][1];
        displacement[node * 3 + 2] =
            axial_strain * geometry.node_coordinates[node][2];
    }
    status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 60; ++i) {
        internal[i] = 0.0;
        for (j = 0; j < 60; ++j) {
            internal[i] += stiffness[i * 60 + j] * displacement[j];
        }
    }
    energy = 0.0;
    for (i = 0; i < 60; ++i) {
        energy += 0.5 * displacement[i] * internal[i];
    }
    analytic_energy = 0.5 * stress_zz * axial_strain * 1.0;
    SOLID_CHECK(fabs(energy - analytic_energy) < 1.0e-9,
                "C3D20R 单轴拉伸应变能与解析值不符");
    top_force = 0.0;
    bottom_force = 0.0;
    lateral_force[0] = 0.0;
    lateral_force[1] = 0.0;
    for (node = 0; node < geometry.node_count; ++node) {
        if (geometry.node_coordinates[node][2] > 0.75) {
            top_force += internal[node * 3 + 2];
        } else if (geometry.node_coordinates[node][2] < 0.25) {
            bottom_force += internal[node * 3 + 2];
        }
        lateral_force[0] += internal[node * 3];
        lateral_force[1] += internal[node * 3 + 1];
    }
    SOLID_CHECK(fabs(top_force - stress_zz) < 1.0e-8,
                "C3D20R 单轴拉伸顶面轴力合力错误");
    SOLID_CHECK(fabs(bottom_force + stress_zz) < 1.0e-8,
                "C3D20R 单轴拉伸底面轴力合力错误");
    SOLID_CHECK(fabs(lateral_force[0]) < 1.0e-8 &&
                    fabs(lateral_force[1]) < 1.0e-8,
                "C3D20R 单轴拉伸横向合力应为零");

    /* 混合常应变位移场在全部 8 个积分点上应精确再现。 */
    memset(displacement, 0, sizeof(displacement));
    for (node = 0; node < geometry.node_count; ++node) {
        double x = geometry.node_coordinates[node][0];
        double y = geometry.node_coordinates[node][1];
        double z = geometry.node_coordinates[node][2];
        displacement[node * 3] =
            strain[0] * x + 0.5 * strain[3] * y + 0.5 * strain[4] * z;
        displacement[node * 3 + 1] =
            strain[1] * y + 0.5 * strain[3] * x + 0.5 * strain[5] * z;
        displacement[node * 3 + 2] =
            strain[2] * z + 0.5 * strain[4] * x + 0.5 * strain[5] * y;
    }
    status = ccx_solid_integration_results(
        &geometry, &material, displacement, NULL, points, 8, &point_count,
        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(point_count == 8, "C3D20R 积分结果数量应为 8");
    for (point = 0; point < point_count; ++point) {
        for (component = 0; component < 6; ++component) {
            SOLID_CHECK(fabs(points[point].strain[component] -
                             strain[component]) < 1.0e-10,
                        "C3D20R 常应变场积分结果错误");
        }
    }
}

/*
 * 检查 C3D20R 使用三线性基把积分点结果外推到 HEX20 顺序的 20 个节点。
 * 积分点值取完整三线性场，节点外推结果应与该场在节点自然坐标处的值一致。
 */
void test_c3d20r_extrapolation_field(void)
{
    CcxSolidGeometry geometry;
    CcxError error;
    const CcxQuadratureRule *rule;
    double point_values[8];
    double nodal_values[20];
    double r;
    double s;
    double t;
    int point;
    int node;
    int status;

    ccx_error_init(&error);
    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D20R, 1.0, &geometry) ==
                      CCX_OK,
                  "C3D20R 单位几何创建失败");
    rule = ccx_solid_quadrature(CCX_ELEMENT_C3D20R);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 8,
                  "C3D20R 积分规则缺失");
    for (point = 0; point < rule->point_count; ++point) {
        r = rule->points[point].natural[0];
        s = rule->points[point].natural[1];
        t = rule->points[point].natural[2];
        point_values[point] =
            2.0 + 3.0 * r - 4.0 * s + 5.0 * t + 6.0 * r * s - 7.0 * s * t +
            8.0 * r * t + 9.0 * r * s * t;
    }
    status = ccx_solid_extrapolate_to_nodes(
        &geometry, point_values, rule->point_count, nodal_values, 1, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < geometry.node_count; ++node) {
        r = c3d20r_node_natural[node][0];
        s = c3d20r_node_natural[node][1];
        t = c3d20r_node_natural[node][2];
        SOLID_CHECK(fabs(nodal_values[node] -
                         (2.0 + 3.0 * r - 4.0 * s + 5.0 * t + 6.0 * r * s -
                          7.0 * s * t + 8.0 * r * t + 9.0 * r * s * t)) <
                        1.0e-9,
                    "C3D20R 三线性场节点外推结果错误");
    }
}

