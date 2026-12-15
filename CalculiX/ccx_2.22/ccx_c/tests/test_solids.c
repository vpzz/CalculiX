#include "analysis.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数，用于汇总测试结果。 */
static int g_solid_checks = 0;
static int g_solid_failures = 0;

/* 测试工作目录，默认使用当前目录。 */
static const char *g_solid_workdir = ".";

static double geometry_component(const CcxModel *model, int node, int axis);
static double max_matrix_vector_product(const double *matrix,
                                        const double *vector, int n);
static int parse_solid_case(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxError *error);

/* 轴对称实体单元测试使用的类型，含完全积分和减缩积分类型。 */
static const CcxElementType axisym_test_types[6] = {
    CCX_ELEMENT_CAX3, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX6,
    CCX_ELEMENT_CAX8, CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
};

/* 测试中使用的圆周率常数。 */
static const double solid_test_pi = 3.14159265358979323846;

#define SOLID_REQUIRE(condition, message)                                     \
    do {                                                                      \
        ++g_solid_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_solid_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define SOLID_CHECK(condition, message)                                       \
    do {                                                                      \
        ++g_solid_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_solid_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 单元测试覆盖的全部实体类型。 */
static const CcxElementType solid_test_types[] = {
    CCX_ELEMENT_CPS3, CCX_ELEMENT_CPE3, CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4,
    CCX_ELEMENT_CPS6, CCX_ELEMENT_CPE6, CCX_ELEMENT_CPS8, CCX_ELEMENT_CPE8,
    CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D8, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D20,
    CCX_ELEMENT_C3D20R, CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_C3D8R
};

/*
 * 判断二维实体类型是否为平面应变。
 * type：单元类型。返回值：平面应变返回 1，否则返回 0。
 */
static int solid_test_is_plane_strain(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPE6 ||
           type == CCX_ELEMENT_CPE8;
}

/* 标准单位三角形、四边形、四面体和六面体节点坐标表。 */
static const double tri_unit_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};
static const double quad_unit_coords[8][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0}
};
static const double tet_unit_coords[10][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.0, 0.0, 0.5}, {0.5, 0.0, 0.5}, {0.0, 0.5, 0.5}
};
static const double hex_unit_coords[20][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0},
    {0.5, 0.0, 1.0}, {1.0, 0.5, 1.0}, {0.5, 1.0, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {1.0, 1.0, 0.5}, {0.0, 1.0, 0.5}
};
/* C3D6/C3D15 楔形单元节点坐标表，与单元类型节点顺序一致。 */
static const double wedge6_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}
};
static const double wedge15_coords[15][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.5, 0.0, 1.0}, {0.5, 0.5, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {0.0, 1.0, 0.5}
};
/* C3D20R 外推检查使用的 20 节点自然坐标表，与 HEX20 节点顺序一致。 */
static const double c3d20r_node_natural[20][3] = {
    {-1.0, -1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, -1.0}, {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0}, {1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {-1.0, 1.0, 1.0},
    {0.0, -1.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0}, {-1.0, 0.0, -1.0},
    {0.0, -1.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}, {-1.0, 0.0, 1.0},
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0}
};

/*
 * 按单元类型填充标准单位几何并初始化几何对象。
 * type：单元类型；geometry：输出几何。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int create_unit_geometry(CcxElementType type, double thickness,
                                CcxSolidGeometry *geometry)
{
    CcxError error;
    const CcxElementTypeInfo *info;
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    const double *source = NULL;
    int i;

    ccx_error_init(&error);
    info = ccx_element_type_info(type);
    if (info == NULL) {
        return CCX_ERR_MODEL;
    }
    switch (info->family) {
    case CCX_SHAPE_TRI3:
    case CCX_SHAPE_TRI6:
        source = &tri_unit_coords[0][0];
        break;
    case CCX_SHAPE_QUAD4:
    case CCX_SHAPE_QUAD8:
        source = &quad_unit_coords[0][0];
        break;
    case CCX_SHAPE_TET4:
    case CCX_SHAPE_TET10:
        source = &tet_unit_coords[0][0];
        break;
    case CCX_SHAPE_HEX8:
    case CCX_SHAPE_HEX20:
        source = &hex_unit_coords[0][0];
        break;
    default:
        return CCX_ERR_UNSUPPORTED;
    }
    for (i = 0; i < info->node_count; ++i) {
        coordinates[i][0] = source[i * 3];
        coordinates[i][1] = source[i * 3 + 1];
        coordinates[i][2] = source[i * 3 + 2];
    }
    return ccx_solid_geometry_init(type, (const double (*)[3])coordinates,
                                   info->node_count, thickness, geometry,
                                   &error);
}

/*
 * 构造 r 方向平移后的轴对称单元几何，径向坐标范围为 [1,2]。
 * type：轴对称单元类型；radial_offset：单位几何径向坐标的平移量；
 * thickness：截面厚度占位值；geometry：输出几何对象。
 * 返回值为 ccx_solid_geometry_init 的错误码。
 */
static int create_axisym_geometry(CcxElementType type, double radial_offset,
                                  double thickness,
                                  CcxSolidGeometry *geometry)
{
    CcxError error;
    const CcxElementTypeInfo *info;
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    const double *source = NULL;
    int i;

    ccx_error_init(&error);
    info = ccx_element_type_info(type);
    if (info == NULL) {
        return CCX_ERR_MODEL;
    }
    switch (info->family) {
    case CCX_SHAPE_TRI3:
    case CCX_SHAPE_TRI6:
        source = &tri_unit_coords[0][0];
        break;
    case CCX_SHAPE_QUAD4:
    case CCX_SHAPE_QUAD8:
        source = &quad_unit_coords[0][0];
        break;
    default:
        return CCX_ERR_UNSUPPORTED;
    }
    for (i = 0; i < info->node_count; ++i) {
        coordinates[i][0] = source[i * 3] + radial_offset;
        coordinates[i][1] = source[i * 3 + 1];
        coordinates[i][2] = source[i * 3 + 2];
    }
    return ccx_solid_geometry_init(type, (const double (*)[3])coordinates,
                                   info->node_count, thickness, geometry,
                                   &error);
}

/*
 * 检查轴对称单元类型信息、积分规则、形状函数单位分解和雅可比。
 */
static void test_axisym_types_and_shape(void)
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
static void test_axisym_patch_and_stiffness(void)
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
 * 用单元素自由热膨胀整体算例检查一种轴对称单元的输入、求解和结果。
 * case_name：测试输入文件名；type：轴对称单元类型。
 * 模型径向坐标为 [1,2]，轴向坐标为 [0,1]，底边固定轴向位移，升温 100。
 */
static void run_axisym_thermal_case(const char *case_name,
                                    CcxElementType type)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    const double *source;
    char text[4096];
    char bottom[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected_u;
    double expected_v;
    double thermal_strain = 1.0e-3;
    size_t position = 0;
    size_t bottom_position = 0;
    int first_bottom = 1;
    int node_count;
    int i;
    int status;

    SOLID_REQUIRE(info != NULL, "轴对称单元类型信息缺失");
    source = (info->family == CCX_SHAPE_TRI3 ||
              info->family == CCX_SHAPE_TRI6)
                 ? &tri_unit_coords[0][0]
                 : &quad_unit_coords[0][0];
    node_count = info->node_count;
    position += (size_t)snprintf(text + position, sizeof(text) - position,
                                 "*NODE,NSET=NALL\n");
    for (i = 0; i < node_count; ++i) {
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "%d, %.17g, %.17g, 0.0\n", i + 1,
            1.0 + source[i * 3], source[i * 3 + 1]);
        if (source[i * 3 + 1] == 0.0) {
            bottom_position += (size_t)snprintf(
                bottom + bottom_position, sizeof(bottom) - bottom_position,
                "%s%d", first_bottom ? "" : ", ", i + 1);
            first_bottom = 0;
        }
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1", info->name);
    for (i = 0; i < node_count; ++i) {
        position += (size_t)snprintf(text + position, sizeof(text) - position,
                                     ", %d", i + 1);
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "\n*NSET,NSET=NBOT\n%s\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n*EXPANSION\n1e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nNBOT,2,2\n*STEP\n*STATIC\n*TEMPERATURE\nNALL,100\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
        bottom);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(case_name, text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        expected_u = thermal_strain * model.nodes[i].xyz[0];
        expected_v = thermal_strain * model.nodes[i].xyz[1];
        SOLID_CHECK(fabs(result.displacements[i * 3] - expected_u) < 1.0e-11,
                    "轴对称热膨胀径向位移错误");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1] - expected_v) <
                        1.0e-11,
                    "轴对称热膨胀轴向位移错误");
    }
    for (i = 0; i < info->integration_point_count * 6; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                    "轴对称自由热膨胀应力应接近零");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-9,
                "轴对称自由热膨胀残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 CAX3、CAX4、CAX6 和 CAX8 的自由热膨胀整体输入求解。
 */
static void test_axisym_thermal_static_inputs(void)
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
 * 检查厚壁圆筒轴对称压力整体算例的位移与 Lamé 平面应力解析解。
 * case_name：输入文件名；input：输入文本；node_count：期望节点数；
 * tolerance：径向位移相对容差。
 */
static void run_axisym_cylinder_case(const char *case_name,
                                     const char *input, int node_count,
                                     double tolerance)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double a = 1.0;
    double b = 2.0;
    double pressure = 1.0;
    double E = 210000.0;
    double nu = 0.3;
    double A = pressure * a * a / (b * b - a * a);
    double B = pressure * a * a * b * b / (b * b - a * a);
    double radius;
    double expected;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(case_name, input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(model.node_count == node_count, "圆筒输入节点数量错误");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        radius = model.nodes[i].xyz[0];
        expected = ((1.0 - nu) * A * radius + (1.0 + nu) * B / radius) / E;
        SOLID_CHECK(fabs(result.displacements[i * 3] - expected) <=
                        tolerance * fabs(expected),
                    "轴对称圆筒径向位移与 Lamé 解不一致");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "轴对称圆筒自由残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 CAX4 与 CAX8 厚壁圆筒内压整体算例。
 */
static void test_axisym_pressure_static_inputs(void)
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
 * 运行平面应力或平面应变旋转直杆整体算例并与解析解比较。
 * case_name：输入文件名；type_name：单元类型名；plane_strain：1 表示平面应变，
 * 0 表示平面应力。横向 y 位移全部约束以隔离一维轴向响应。
 */
static void run_centrifugal_plane_bar(const char *case_name,
                                      const char *type_name,
                                      int plane_strain)
{
    const int element_count = 8;
    const double length = 2.0;
    const double height = 0.5;
    const double thickness = 1.0;
    const double density = 2.0;
    const double omega_squared = 3.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    char text[8192];
    char name[64];
    size_t position = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double effective_modulus;
    double reaction_sum = 0.0;
    double expected_reaction;
    double expected_displacement;
    double expected_stress;
    int i;
    int j;
    int point;
    int status;

    effective_modulus =
        plane_strain
            ? young * (1.0 - poisson) /
                  ((1.0 + poisson) * (1.0 - 2.0 * poisson))
            : young / (1.0 - poisson * poisson);
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "*NODE,NSET=NALL\n");
    for (i = 0; i <= element_count; ++i) {
        for (j = 0; j < 2; ++j) {
            position += (size_t)snprintf(
                text + position, sizeof(text) - position,
                "%d,%.17g,%.17g,0.0\n", i * 2 + j + 1,
                length * (double)i / (double)element_count,
                height * (double)j);
        }
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "*ELEMENT,TYPE=%s,ELSET=EALL\n", type_name);
    for (i = 0; i < element_count; ++i) {
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "%d,%d,%d,%d,%d\n", i + 1, i * 2 + 1, (i + 1) * 2 + 1,
            (i + 1) * 2 + 2, i * 2 + 2);
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "*NSET,NSET=X0\n1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n%.17g,%.17g\n*DENSITY\n%.17g\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n%.17g\n"
        "*BOUNDARY\nNALL,2,2\nX0,1,1\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,%.17g,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n",
        young, poisson, density, thickness, omega_squared);
    SOLID_REQUIRE(position < sizeof(text), "平面离心杆输入过长");
    snprintf(name, sizeof(name), "%s", case_name);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(name, text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i <= element_count; ++i) {
        double x = length * (double)i / (double)element_count;
        expected_displacement =
            density * omega_squared / effective_modulus *
            (length * length * x / 2.0 - x * x * x / 6.0);
        for (j = 0; j < 2; ++j) {
            int node_index = i * 2 + j;
            SOLID_CHECK(fabs(result.displacements[node_index * 3] -
                             expected_displacement) < 1.0e-9,
                        "平面旋转直杆节点 x 位移与解析解不一致");
            SOLID_CHECK(fabs(result.displacements[node_index * 3 + 1]) <
                            1.0e-12,
                        "横向约束的平面旋转直杆 y 位移应为零");
        }
    }
    for (i = 0; i < element_count; ++i) {
        double left = length * (double)i / (double)element_count;
        double right = length * (double)(i + 1) / (double)element_count;
        expected_stress =
            0.5 * density * omega_squared *
            (length * length -
             (left * left + left * right + right * right) / 3.0);
        for (point = 0; point < result.element_ip_count[i]; ++point) {
            ccx_int offset = result.element_ip_offset[i];
            SOLID_CHECK(fabs(result.element_stress[
                                 ((size_t)offset + (size_t)point) * 6] -
                             expected_stress) < 1.0e-8,
                        "平面旋转直杆 σxx 与解析单元平均值不一致");
        }
    }
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    expected_reaction = -density * omega_squared * thickness * height *
                        length * length / 2.0;
    SOLID_CHECK(fabs(reaction_sum - expected_reaction) < 1.0e-8,
                "平面旋转直杆固定端总反力应与体力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "平面旋转直杆自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查平面应力和平面应变旋转直杆整体解析解。
 */
static void test_centrifugal_plane_bar(void)
{
    run_centrifugal_plane_bar("centrif_cps4_bar.inp", "CPS4", 0);
    run_centrifugal_plane_bar("centrif_cpe4_bar.inp", "CPE4", 1);
}

/*
 * 运行轴对称旋转厚壁圆筒整体算例并与平面应变解析解比较。
 * case_name：输入文件名；input：输入文本；node_count：期望节点数；
 * tolerance：径向位移相对容差。
 */
static void run_centrifugal_axisym_case(const char *case_name,
                                        const char *input, int node_count,
                                        double tolerance)
{
    const double inner = 1.0;
    const double outer = 2.0;
    const double density = 2.0;
    const double omega_squared = 3.0;
    const double young = 210000.0;
    const double poisson = 0.3;
    double modulus = young * (1.0 - poisson) /
                     ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    double lambda = young * poisson /
                    ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    double k = density * omega_squared / (8.0 * modulus);
    double c1 = (3.0 * modulus + lambda) * k *
                (inner * inner + outer * outer) / (modulus + lambda);
    double c2 = (3.0 * modulus + lambda) * k * inner * inner * outer * outer /
                (modulus - lambda);
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double radius;
    double expected;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(case_name, input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(model.node_count == node_count, "旋转圆筒输入节点数量错误");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        radius = model.nodes[i].xyz[0];
        expected = c1 * radius + c2 / radius - k * radius * radius * radius;
        SOLID_CHECK(fabs(result.displacements[i * 3] - expected) <=
                        tolerance * fabs(expected),
                    "轴对称旋转圆筒径向位移与平面应变解析解不一致");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1]) < 1.0e-12,
                    "轴向全约束的旋转圆筒轴向位移应为零");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "轴对称旋转圆筒自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 CAX4 与 CAX8 旋转厚壁圆筒平面应变解析解。
 */
static void test_centrifugal_axisym_cylinder(void)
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
static void test_axisym_errors(void)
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

/*
 * 计算矩阵与向量乘积并返回指定方程的最大绝对值。
 * matrix：n x n 矩阵；vector：长度 n 的向量；n：阶数。
 * 返回值：乘积向量的最大绝对值。
 */
static double max_matrix_vector_product(const double *matrix,
                                        const double *vector, int n)
{
    double maximum = 0.0;
    double value;
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        value = 0.0;
        for (j = 0; j < n; ++j) {
            value += matrix[i * n + j] * vector[j];
        }
        if (fabs(value) > maximum) {
            maximum = fabs(value);
        }
    }
    return maximum;
}

/*
 * 检查全部实体单元的形状函数单位分解和自然坐标导数零和性质。
 */
static void test_shape_partition(void)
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
static void test_rigid_body_modes(void)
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
static void test_constant_strain_patch(void)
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
static void test_pressure_resultants(void)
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
static void test_body_load_resultants(void)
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
static void test_centrifugal_solid_modules(void)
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
static void test_thermal_expansion_patch(void)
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
static void test_node_extrapolation_constant(void)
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
static void test_c3d20r_reduced_integration(void)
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
static void test_c3d20r_extrapolation_field(void)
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

/*
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_solid_case(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_solid_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 检查 C3D8 顶面压力输入的位移、应力、反力与静力平衡。
 */
static void test_c3d8_pressure_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_pressure.inp", input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8 压力输入顶面 z 位移错误");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8 压力输入 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D8 单向压力下 σxx 应为零");
    }
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8 压力输入总反力应与压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8 压力输入自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DSLOAD 表面压力在 C3D8 和 C3D20R 实体上的展开、解析结果一致性。
 */
static void test_dsload_solid_inputs(void)
{
    static const char *const c3d8_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,10.\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const c3d8_dload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10.\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const c3d20r_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"
        "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"
        "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
        "*NSET,NSET=X0\n1,4,5,8,12,16,17,20\n"
        "*NSET,NSET=Y0\n1,2,5,6,9,13,17,18\n"
        "*NSET,NSET=Z0\n1,2,3,4,9,10,11,12\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double reaction_sum;
    double max_disp_diff = 0.0;
    double max_react_diff = 0.0;
    double max_stress_diff = 0.0;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("dsload_c3d8.inp", c3d8_dsload, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8 DSLOAD 顶面 z 位移错误");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8 DSLOAD 顶面压力 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D8 DSLOAD 单向压力下 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8 DSLOAD 总反力应与表面压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8 DSLOAD 自由节点残差过大");

    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("dload_c3d8_equiv.inp", c3d8_dload,
                              &reference_model, &reference_spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&reference_model, &reference_spec,
                                &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        double diff_r = fabs(result.reactions[i] - reference.reactions[i]);
        if (diff > max_disp_diff) {
            max_disp_diff = diff;
        }
        if (diff_r > max_react_diff) {
            max_react_diff = diff_r;
        }
    }
    for (i = 0; i < 48; ++i) {
        double diff = fabs(result.element_stress[i] -
                           reference.element_stress[i]);
        if (diff > max_stress_diff) {
            max_stress_diff = diff;
        }
    }
    SOLID_CHECK(max_disp_diff < 1.0e-12 && max_react_diff < 1.0e-9 &&
                    max_stress_diff < 1.0e-9,
                "DSLOAD 与等价 DLOAD 压力结果应一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("dsload_c3d20r.inp", c3d20r_dsload, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        if ((i >= 4 && i <= 7) || (i >= 12 && i <= 15)) {
            SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) <
                            1.0e-10,
                        "C3D20R DSLOAD 顶面 z 位移错误");
        }
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] + 10.0) <
                        1.0e-8,
                    "C3D20R DSLOAD 顶面压力 σzz 应为 -10");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8,
                    "C3D20R DSLOAD 单向压力下 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D20R DSLOAD 总反力应与表面压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D20R DSLOAD 自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8 重力体力输入的等效总载荷和底面反力平衡。
 */
static void test_c3d8_gravity_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOTTOM\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0\n*DENSITY\n2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOTTOM,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEALL,GRAV,10,0,0,-1\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum[3] = {0.0, 0.0, 0.0};
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_gravity.inp", input, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum[0] += result.reactions[i * 3];
        reaction_sum[1] += result.reactions[i * 3 + 1];
        reaction_sum[2] += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(reaction_sum[0]) < 1.0e-8 &&
                    fabs(reaction_sum[1]) < 1.0e-8,
                "重力体力不应产生横向总反力");
    SOLID_CHECK(fabs(reaction_sum[2] - 20.0) < 1.0e-7,
                "重力体力总反力应等于密度乘体积乘重力");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "重力体力自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8 升温自由膨胀输入的位移、零应力和零反力。
 */
static void test_c3d8_temperature_input(void)
{
    static const char *const input =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISO\n1000,0.3\n"
        "*EXPANSION,TYPE=ISO,ZERO=0.\n1E-5\n"
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8_temperature.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] -
                         geometry_component(&model, i, 0)) < 1.0e-11,
                    "温度输入 x 位移错误");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1] -
                         geometry_component(&model, i, 1)) < 1.0e-11,
                    "温度输入 y 位移错误");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         geometry_component(&model, i, 2)) < 1.0e-11,
                    "温度输入 z 位移错误");
    }
    for (i = 0; i < 48; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                    "自由热膨胀应力应接近零");
    }
    for (i = 0; i < model.node_count; ++i) {
        reaction = fabs(result.reactions[i * 3]) +
                   fabs(result.reactions[i * 3 + 1]) +
                   fabs(result.reactions[i * 3 + 2]);
        SOLID_CHECK(reaction < 1.0e-7, "自由热膨胀反力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查单点减缩积分类型信息、积分点、沙漏刚度对称性、正交性和材料缩放。
 */
static void test_reduced_hourglass_stiffness(void)
{
    static const CcxElementType types[3] = {
        CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R, CCX_ELEMENT_C3D8R
    };
    static const char *const names[3] = {"CPS4R", "CPE4R", "C3D8R"};
    static const double weights[3] = {4.0, 4.0, 8.0};
    static const double distorted_quad[4][3] = {
        {0.0, 0.0, 0.0}, {1.25, 0.1, 0.0},
        {1.05, 1.15, 0.0}, {-0.15, 0.95, 0.0}
    };
    static const double distorted_hex[8][3] = {
        {0.0, 0.0, 0.0}, {1.12, 0.06, -0.03},
        {1.06, 1.1, 0.02}, {-0.04, 1.04, 0.03},
        {0.03, -0.02, 1.07}, {1.14, 0.04, 1.12},
        {1.03, 1.11, 1.04}, {-0.06, 0.96, 1.09}
    };
    CcxMaterial material;
    size_t type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    for (type_index = 0; type_index < 3; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxSolidGeometry geometry;
        CcxSolidGeometry distorted;
        CcxError error;
        const CcxQuadratureRule *rule;
        double *stiffness;
        double *scaled;
        double *linear;
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double residual;
        double energy;
        double scaled_energy;
        double max_entry = 0.0;
        double max_asymmetry = 0.0;
        double max_residual = 0.0;
        double coordinate[CCX_MAX_ELEMENT_NODES][3];
        int dof_count;
        int node;
        int axis;
        int i;
        int j;
        int status;
        const double (*distorted_source)[3] =
            (type == CCX_ELEMENT_C3D8R) ? distorted_hex : distorted_quad;

        ccx_error_init(&error);
        SOLID_REQUIRE(info != NULL && strcmp(info->name, names[type_index]) == 0,
                      "减缩单元类型名称错误");
        SOLID_CHECK(info->integration_point_count == 1,
                    "减缩单元积分点数应为 1");
        SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK,
                      "减缩单元单位几何创建失败");
        rule = ccx_solid_quadrature(type);
        SOLID_REQUIRE(rule != NULL && rule->point_count == 1,
                      "减缩单元积分规则缺失");
        SOLID_CHECK(fabs(rule->points[0].natural[0]) < 1.0e-14 &&
                        fabs(rule->points[0].natural[1]) < 1.0e-14 &&
                        fabs(rule->points[0].natural[2]) < 1.0e-14,
                    "减缩积分点应位于自然坐标原点");
        SOLID_CHECK(fabs(rule->points[0].weight - weights[type_index]) <
                        1.0e-14,
                    "减缩积分点权重错误");
        dof_count = geometry.node_count * geometry.dof_per_node;
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        scaled = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                  sizeof(*scaled));
        linear = (double *)calloc((size_t)dof_count, sizeof(*linear));
        SOLID_REQUIRE(stiffness != NULL && scaled != NULL && linear != NULL,
                      "分配沙漏测试数组失败");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = stiffness[i * dof_count + j];
                double asym = fabs(value - stiffness[j * dof_count + i]);
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (asym > max_asymmetry) {
                    max_asymmetry = asym;
                }
            }
        }
        SOLID_CHECK(max_entry > 1.0e-8, "减缩单元沙漏刚度应为非零");
        SOLID_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                    "沙漏刚度应保持对称");
        for (node = 0; node < geometry.node_count; ++node) {
            const double *x = geometry.node_coordinates[node];
            if (geometry.dimension == 2) {
                linear[node * 2] = 0.002 * x[0] + 0.0004 * x[1];
                linear[node * 2 + 1] = -0.0005 * x[0] + 0.001 * x[1];
            } else {
                linear[node * 3] =
                    0.002 * x[0] + 0.0007 * x[1] - 0.0003 * x[2];
                linear[node * 3 + 1] =
                    -0.0005 * x[0] + 0.001 * x[1] + 0.0004 * x[2];
                linear[node * 3 + 2] =
                    0.0002 * x[0] - 0.0006 * x[1] + 0.0015 * x[2];
            }
        }
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * linear[j];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        SOLID_CHECK(max_residual <= 1.0e-10 * max_entry,
                    "沙漏刚度不应对线性位移场产生节点力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < geometry.node_count; ++node) {
            displacement[node * geometry.dof_per_node] =
                (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * displacement[j];
            }
            energy += displacement[i] * residual;
        }
        SOLID_CHECK(energy > 1.0e-8, "沙漏模态应具有正稳定能量");
        {
            CcxMaterial doubled = material;
            doubled.young = 2000.0;
            status = ccx_solid_hourglass_stiffness(&geometry, &doubled,
                                                   scaled, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            scaled_energy = 0.0;
            for (i = 0; i < dof_count; ++i) {
                residual = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    residual += scaled[i * dof_count + j] * displacement[j];
                }
                scaled_energy += displacement[i] * residual;
            }
            SOLID_CHECK(fabs(scaled_energy - 2.0 * energy) <=
                            1.0e-8 * fabs(scaled_energy + energy) + 1.0e-12,
                        "沙漏刚度应与剪切模量成正比");
        }
        for (node = 0; node < geometry.node_count; ++node) {
            for (axis = 0; axis < 3; ++axis) {
                coordinate[node][axis] = distorted_source[node][axis];
            }
        }
        status = ccx_solid_geometry_init(type,
                                         (const double (*)[3])coordinate,
                                         geometry.node_count, 1.0, &distorted,
                                         &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(stiffness, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
        status = ccx_solid_hourglass_stiffness(&distorted, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_entry = 0.0;
        max_asymmetry = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = stiffness[i * dof_count + j];
                double asym = fabs(value - stiffness[j * dof_count + i]);
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (asym > max_asymmetry) {
                    max_asymmetry = asym;
                }
            }
        }
        SOLID_CHECK(max_entry > 1.0e-8, "畸变单元沙漏刚度应为非零");
        SOLID_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                    "畸变单元沙漏刚度应保持对称");
        for (node = 0; node < distorted.node_count; ++node) {
            const double *x = distorted.node_coordinates[node];
            if (distorted.dimension == 2) {
                linear[node * 2] = 0.002 * x[0] + 0.0007 * x[1];
                linear[node * 2 + 1] = -0.0005 * x[0] + 0.001 * x[1];
            } else {
                linear[node * 3] =
                    0.002 * x[0] + 0.0007 * x[1] - 0.0003 * x[2];
                linear[node * 3 + 1] =
                    -0.0005 * x[0] + 0.001 * x[1] + 0.0004 * x[2];
                linear[node * 3 + 2] =
                    0.0002 * x[0] - 0.0006 * x[1] + 0.0015 * x[2];
            }
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += stiffness[i * dof_count + j] * linear[j];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        SOLID_CHECK(max_residual <= 1.0e-10 * max_entry,
                    "畸变单元沙漏刚度不应对线性位移场产力");
        free(stiffness);
        free(scaled);
        free(linear);
    }
    {
        CcxSolidGeometry geometry;
        CcxError error;
        double stiffness[24 * 24];
        int status;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry) ==
                          CCX_OK,
                      "C3D8 单位几何创建失败");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        {
            int i;
            double maximum = 0.0;
            for (i = 0; i < 24 * 24; ++i) {
                if (fabs(stiffness[i]) > maximum) {
                    maximum = fabs(stiffness[i]);
                }
            }
            SOLID_CHECK(maximum == 0.0,
                        "完全积分单元不应对应沙漏稳定刚度");
        }
    }
    {
        CcxSolidGeometry geometry;
        CcxMaterial hyperelastic;
        CcxError error;
        double stiffness[24 * 24];
        double maximum = 0.0;
        int i;
        int status;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8R, 1.0, &geometry) ==
                          CCX_OK,
                      "C3D8R 单位几何创建失败");
        memset(&hyperelastic, 0, sizeof(hyperelastic));
        snprintf(hyperelastic.name, sizeof(hyperelastic.name), "HY");
        hyperelastic.hyperelastic_defined = 1;
        hyperelastic.hyperelastic_model = 1;
        hyperelastic.hyperelastic_c10 = 50.0;
        hyperelastic.hyperelastic_d1 = 0.001;
        status = ccx_solid_hourglass_stiffness(&geometry, &hyperelastic,
                                               stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 24 * 24; ++i) {
            if (fabs(stiffness[i]) > maximum) {
                maximum = fabs(stiffness[i]);
            }
        }
        SOLID_CHECK(maximum > 1.0e-8,
                    "超弹性材料减缩单元应具有沙漏刚度");
    }
}

/*
 * 检查 C3D8R 压力、CPS4R 平面应力和 CPE4R 平面应变单轴输入的解。
 */
static void test_reduced_static_inputs(void)
{
    static const char *const c3d8r_pressure =
        "*NODE,NSET=NALL\n"
        "1\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ISOTROPIC\n1000,0\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,10\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const cps4r_tension =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,500.\n3,1,500.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const cpe4r_tension =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,500.\n3,1,500.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("c3d8r_pressure.inp", c3d8r_pressure, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] + 0.01) < 1.0e-10,
                    "C3D8R 压力输入顶面 z 位移错误");
    }
    SOLID_CHECK(fabs(result.element_stress[2] + 10.0) < 1.0e-8,
                "C3D8R 压力输入 σzz 应为 -10");
    SOLID_CHECK(fabs(result.element_stress[0]) < 1.0e-8,
                "C3D8R 单向压力下 σxx 应为零");
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.nodal_stress[i * 6 + 2] + 10.0) < 1.0e-8,
                    "C3D8R 压力输入节点 σzz 应为 -10");
        SOLID_CHECK(fabs(result.nodal_stress[i * 6]) < 1.0e-8,
                    "C3D8R 压力输入节点 σxx 应为零");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    SOLID_CHECK(fabs(reaction_sum - 10.0) < 1.0e-7,
                "C3D8R 压力输入总反力应与压力合力平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "C3D8R 压力输入自由节点残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cps4r_tension.inp", cps4r_tension, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[1 * 3] - 1.0) < 1.0e-9,
                "CPS4R 单轴节点 2 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[1 * 3 + 1]) < 1.0e-9,
                "CPS4R 单轴节点 2 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3] - 1.0) < 1.0e-9,
                "CPS4R 单轴节点 3 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3 + 1] + 0.3) < 1.0e-9,
                "CPS4R 单轴节点 3 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] + 0.3) < 1.0e-9,
                "CPS4R 单轴节点 4 y 位移错误");
    SOLID_CHECK(fabs(result.element_stress[0] - 1000.0) < 1.0e-7,
                "CPS4R 单轴 σxx 错误");
    SOLID_CHECK(fabs(result.element_stress[1]) < 1.0e-7 &&
                    fabs(result.element_stress[2]) < 1.0e-7 &&
                    fabs(result.element_stress[3]) < 1.0e-7,
                "CPS4R 单轴其余应力应为零");
    SOLID_CHECK(fabs(result.element_strain[0] - 1.0) < 1.0e-9 &&
                    fabs(result.element_strain[1] + 0.3) < 1.0e-9,
                "CPS4R 单轴应变错误");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "CPS4R 单轴残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("cpe4r_tension.inp", cpe4r_tension, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[1 * 3] - 0.91) < 1.0e-9,
                "CPE4R 单轴节点 2 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3] - 0.91) < 1.0e-9,
                "CPE4R 单轴节点 3 x 位移错误");
    SOLID_CHECK(fabs(result.displacements[2 * 3 + 1] + 0.39) < 1.0e-9,
                "CPE4R 单轴节点 3 y 位移错误");
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] + 0.39) < 1.0e-9,
                "CPE4R 单轴节点 4 y 位移错误");
    SOLID_CHECK(fabs(result.element_stress[0] - 1000.0) < 1.0e-7,
                "CPE4R 单轴 σxx 错误");
    SOLID_CHECK(fabs(result.element_stress[1]) < 1.0e-7,
                "CPE4R 单轴 σyy 应为零");
    SOLID_CHECK(fabs(result.element_stress[2] - 300.0) < 1.0e-7,
                "CPE4R 单轴 σzz 应为 300");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "CPE4R 单轴残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 读取模型节点某个坐标分量并乘以热膨胀应变 1e-3，用于温度输入位移检查。
 * model：模型；node：节点索引；axis：坐标轴 0、1、2。
 * 返回值：该节点自由热膨胀位移分量。
 */
static double geometry_component(const CcxModel *model, int node, int axis)
{
    return model->nodes[node].xyz[axis] * 1.0e-3;
}

/*
 * 解析一个由材料块片段组成的完整输入，用于检查温度相关材料输入边界。
 * name：输入文件名；material_block：材料定义文本片段。
 * 返回值：解析成功返回 CCX_OK，失败返回错误码；内部释放临时模型和请求。
 */
static int solid_parse_material_block(const char *name,
                                      const char *material_block)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int length;
    int status;

    length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        material_block);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        return CCX_ERR_IO;
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case(name, text, &model, &spec, &error);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/*
 * 检查温度相关 *ELASTIC 与 *EXPANSION 的解析、插值和错误边界。
 */
static void test_temperature_dependent_parser(void)
{
    static const char *const valid_block =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC,TYPE=ISO\n"
        "1000.,0.3,0.\n"
        "500.,0.25,200.\n"
        "*EXPANSION,TYPE=ISO,ZERO=20.\n"
        "1.e-5,0.\n"
        "2.e-5,200.\n";
    static const char *const bad_blocks[] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,0.,1.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,100.\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,200.\n500.,0.3,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*ELASTIC\n500.,0.3\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n0.,0.3,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.6,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3,abc\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5\n1.e-5,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,100.\n2.e-5,100.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,100.\n0.5e-5,50.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5\n*EXPANSION\n2.e-5\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n"
        "1.e-5,0.,1.\n"
    };
    char text[4096];
    char name[64];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterial constant_material;
    CcxMaterial resolved;
    double young;
    double poisson;
    double expansion;
    double strain[6];
    size_t i;
    int status;

    SOLID_REQUIRE(solid_parse_material_block("temp_material_valid.inp",
                                             valid_block) == CCX_OK,
                  "温度相关材料输入应解析成功");
    SOLID_REQUIRE(snprintf(
                      text, sizeof(text),
                      "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
                      "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
                      "%s"
                      "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                      "*STEP\n*STATIC\n*END STEP\n",
                      valid_block) < (int)sizeof(text),
                  "构造温度相关材料输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("temp_material_read.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    material = &model.materials[0];
    SOLID_CHECK(material->elastic_temperature_dependent == 1 &&
                    material->elastic_point_count == 2,
                "温度相关弹性标志与数据点数量错误");
    SOLID_CHECK(fabs(material->elastic_points[0].temperature) < 1.0e-14 &&
                    fabs(material->elastic_points[0].young - 1000.0) <
                        1.0e-12 &&
                    fabs(material->elastic_points[1].temperature - 200.0) <
                        1.0e-12 &&
                    fabs(material->elastic_points[1].poisson - 0.25) <
                        1.0e-12,
                "温度相关弹性数据点保存错误");
    SOLID_CHECK(material->expansion_temperature_dependent == 1 &&
                    material->expansion_point_count == 2 &&
                    fabs(material->expansion_zero - 20.0) < 1.0e-12,
                "温度相关膨胀标志、数据点或 ZERO 保存错误");
    status = ccx_material_elastic_properties(material, -50.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 1000.0) < 1.0e-10 &&
                    fabs(poisson - 0.3) < 1.0e-12,
                "低于首点温度应取首点弹性常数");
    status = ccx_material_elastic_properties(material, 100.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 750.0) < 1.0e-10 &&
                    fabs(poisson - 0.275) < 1.0e-12,
                "弹性常数温度线性插值错误");
    status = ccx_material_elastic_properties(material, 500.0, &young,
                                             &poisson, &error);
    SOLID_CHECK(status == CCX_OK && fabs(young - 500.0) < 1.0e-10 &&
                    fabs(poisson - 0.25) < 1.0e-12,
                "高于末点温度应取末点弹性常数");
    status = ccx_material_expansion_coefficient(material, 100.0, &expansion,
                                                &error);
    SOLID_CHECK(status == CCX_OK && fabs(expansion - 1.5e-5) < 1.0e-16,
                "膨胀系数温度线性插值错误");
    status = ccx_material_expansion_coefficient(material, -10.0, &expansion,
                                                &error);
    SOLID_CHECK(status == CCX_OK && fabs(expansion - 1.0e-5) < 1.0e-16,
                "低温端膨胀系数应取首点值");
    status = ccx_material_resolve_temperature(material, 100.0, &resolved,
                                              &error);
    SOLID_CHECK(status == CCX_OK && fabs(resolved.young - 750.0) < 1.0e-10 &&
                    fabs(resolved.poisson - 0.275) < 1.0e-12 &&
                    fabs(resolved.expansion - 1.5e-5) < 1.0e-16,
                "材料温度解析副本字段错误");
    status = ccx_elastic_thermal_strain_temperature(
        material, 100.0, 20.0, strain, &error);
    SOLID_CHECK(status == CCX_OK &&
                    fabs(strain[0] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[1] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[2] - 1.2e-3) < 1.0e-15 &&
                    fabs(strain[3]) < 1.0e-18 &&
                    fabs(strain[4]) < 1.0e-18 &&
                    fabs(strain[5]) < 1.0e-18,
                "温度相关热应变 secant 公式错误");
    memset(&constant_material, 0, sizeof(constant_material));
    snprintf(constant_material.name, sizeof(constant_material.name), "C");
    constant_material.elastic_defined = 1;
    constant_material.young = 1000.0;
    constant_material.poisson = 0.3;
    constant_material.expansion_defined = 1;
    constant_material.expansion = 3.0e-5;
    constant_material.expansion_zero = 20.0;
    status = ccx_elastic_thermal_strain_temperature(
        &constant_material, 60.0, 40.0, strain, &error);
    SOLID_CHECK(status == CCX_OK && fabs(strain[0] - 6.0e-4) < 1.0e-16,
                "常膨胀系数热应变应与 ZERO 无关");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(bad_blocks) / sizeof(bad_blocks[0]); ++i) {
        snprintf(name, sizeof(name), "temp_material_bad_%zu.inp", i);
        SOLID_CHECK(solid_parse_material_block(name, bad_blocks[i]) != CCX_OK,
                    "非法温度相关材料输入应报错");
    }
}

/*
 * 检查实体单元按节点温度求刚度、热载荷和积分点结果的一致性。
 */
static void test_solid_temperature_properties(void)
{
    CcxElasticPoint elastic_points[2] = {
        {0.0, 1000.0, 0.3},
        {100.0, 500.0, 0.25}
    };
    CcxExpansionPoint expansion_points[2] = {
        {0.0, 1.0e-5},
        {100.0, 2.0e-5}
    };
    CcxMaterial variable_material;
    CcxMaterial constant_material;
    CcxSolidGeometry geometry;
    CcxSolidGeometry no_temperature;
    CcxSolidPointResult points[8];
    CcxError error;
    double stiffness_variable[24 * 24];
    double stiffness_constant[24 * 24];
    double load_variable[24];
    double load_constant[24];
    double nodal_temperature[8];
    double temperature_change[8];
    double displacement[24];
    double thermal_strain = 2.0e-3;
    double max_difference = 0.0;
    int point_count = 0;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    memset(&variable_material, 0, sizeof(variable_material));
    memset(&constant_material, 0, sizeof(constant_material));
    snprintf(variable_material.name, sizeof(variable_material.name), "TEMP");
    variable_material.elastic_defined = 1;
    variable_material.elastic_temperature_dependent = 1;
    variable_material.elastic_points = elastic_points;
    variable_material.elastic_point_count = 2;
    variable_material.young = 1000.0;
    variable_material.poisson = 0.3;
    variable_material.expansion_defined = 1;
    variable_material.expansion_temperature_dependent = 1;
    variable_material.expansion_points = expansion_points;
    variable_material.expansion_point_count = 2;
    variable_material.expansion_zero = 0.0;
    variable_material.expansion = 1.0e-5;
    snprintf(constant_material.name, sizeof(constant_material.name), "CONST");
    constant_material.elastic_defined = 1;
    constant_material.young = 500.0;
    constant_material.poisson = 0.25;
    constant_material.expansion_defined = 1;
    constant_material.expansion = 2.0e-5;
    constant_material.expansion_zero = 0.0;

    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_C3D8, 1.0, &geometry) ==
                      CCX_OK,
                  "构造温度实体测试几何失败");
    for (i = 0; i < 8; ++i) {
        nodal_temperature[i] = 100.0;
        temperature_change[i] = 100.0;
    }
    status = ccx_solid_geometry_set_temperature(&geometry, nodal_temperature,
                                                8, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(geometry.temperature_defined == 1 &&
                    fabs(geometry.node_temperature[7] - 100.0) < 1.0e-12,
                "实体几何节点温度保存错误");
    no_temperature = geometry;
    nodal_temperature[0] = NAN;
    status = ccx_solid_geometry_set_temperature(&no_temperature,
                                                nodal_temperature, 8, &error);
    SOLID_CHECK(status != CCX_OK, "非有限节点温度应报错");
    status = ccx_solid_geometry_set_temperature(&no_temperature,
                                                nodal_temperature, 4, &error);
    SOLID_CHECK(status != CCX_OK, "节点温度数量不符应报错");
    status = ccx_solid_geometry_set_temperature(NULL, nodal_temperature, 8,
                                                &error);
    SOLID_CHECK(status != CCX_OK, "空几何温度设置应报错");

    status = ccx_solid_stiffness(&geometry, &variable_material,
                                 stiffness_variable, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness(&geometry, &constant_material,
                                 stiffness_constant, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 24 * 24; ++i) {
        double difference = fabs(stiffness_variable[i] -
                                 stiffness_constant[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    SOLID_CHECK(max_difference < 1.0e-9,
                "100 度时温度相关刚度应等于 E=500、nu=0.25 常值刚度");

    status = ccx_solid_thermal_load(&geometry, &variable_material,
                                    temperature_change, load_variable, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_thermal_load(&geometry, &constant_material,
                                    temperature_change, load_constant, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_difference = 0.0;
    for (i = 0; i < 24; ++i) {
        double difference = fabs(load_variable[i] - load_constant[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    SOLID_CHECK(max_difference < 1.0e-10,
                "100 度时温度相关热载荷应等于常值等效热载荷");

    for (i = 0; i < 8; ++i) {
        displacement[i * 3] = thermal_strain *
                              geometry.node_coordinates[i][0];
        displacement[i * 3 + 1] = thermal_strain *
                                  geometry.node_coordinates[i][1];
        displacement[i * 3 + 2] = thermal_strain *
                                  geometry.node_coordinates[i][2];
    }
    status = ccx_solid_integration_results(
        &geometry, &variable_material, displacement, temperature_change,
        points, 8, &point_count, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(point_count == 8, "C3D8 积分点结果数量错误");
    for (i = 0; i < point_count; ++i) {
        for (j = 0; j < 6; ++j) {
            SOLID_CHECK(fabs(points[i].stress[j]) < 1.0e-7,
                        "温度相关自由热膨胀积分点应力应接近零");
        }
        SOLID_CHECK(fabs(points[i].strain[0] - thermal_strain) < 1.0e-10 &&
                        fabs(points[i].strain[1] - thermal_strain) < 1.0e-10 &&
                        fabs(points[i].strain[2] - thermal_strain) < 1.0e-10,
                    "温度相关自由热膨胀总应变应等于热应变");
    }
}

/*
 * 检查线性静力中温度相关材料和 ZERO 参考温度的整体输入结果。
 */
static void test_temperature_dependent_static_inputs(void)
{
    static const char *const free_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=20.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const constrained_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\nNALL,1,1\n1,2,3\n4,3,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain;
    double reaction_sum;
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("temp_static_free.inp", free_input, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    thermal_strain = 2.0e-5 * (100.0 - 20.0);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] -
                         thermal_strain * model.nodes[i].xyz[0]) < 1.0e-11 &&
                        fabs(result.displacements[i * 3 + 1] -
                             thermal_strain * model.nodes[i].xyz[1]) <
                            1.0e-11 &&
                        fabs(result.displacements[i * 3 + 2] -
                             thermal_strain * model.nodes[i].xyz[2]) <
                            1.0e-11,
                    "温度相关自由热膨胀位移错误");
    }
    for (i = 0; i < 48; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                    "温度相关自由热膨胀应力应接近零");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "温度相关自由热膨胀残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("temp_static_constrained.inp", constrained_input,
                              &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    thermal_strain = 2.0e-5 * 100.0;
    for (i = 0; i < 8 * 6; ++i) {
        if (i % 6 == 0) {
            SOLID_CHECK(fabs(result.element_stress[i] + 1.0) < 1.0e-7,
                        "约束热膨胀 σxx 应为 -E(T)*eps_th");
        } else {
            SOLID_CHECK(fabs(result.element_stress[i]) < 1.0e-7,
                        "约束热膨胀横向应力应接近零");
        }
    }
    SOLID_CHECK(fabs(result.displacements[3 * 3 + 1] -
                     1.3 * thermal_strain) < 1.0e-10 &&
                    fabs(result.displacements[4 * 3 + 2] -
                         1.3 * thermal_strain) < 1.0e-10,
                "约束热膨胀横向总应变应为 (1+nu)*eps_th");
    reaction_sum = 0.0;
    for (i = 0; i < 8; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    SOLID_CHECK(fabs(reaction_sum) < 1.0e-7,
                "全节点 x 约束的总反力应平衡");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "约束热膨胀残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查轴对称减缩积分单元的沙漏刚度、环向沙漏项和节点外推。
 * 覆盖 CAX4R 的单点积分沙漏稳定（含环向 u_r/r 项和 2*pi*r 测度）、
 * CAX8R 不设置沙漏项以及 CAX8R 的四点双线性外推和 CAX4R 常值外推。
 */
static void test_axisym_reduced_hourglass_and_extrapolation(void)
{
    static const double distorted_quad[4][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0},
        {2.05, 1.15, 0.0}, {0.85, 0.95, 0.0}
    };
    static const double quad8_natural[8][3] = {
        {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0},
        {-1.0, 1.0, 0.0}, {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}
    };
    CcxMaterial material;
    CcxSolidGeometry geometry;
    CcxSolidGeometry distorted;
    CcxError error;
    const CcxQuadratureRule *rule;
    double h[16 * 16];
    double h2[16 * 16];
    double disp[16];
    double energy_radial;
    double energy_axial;
    double energy_scaled;
    double residual;
    double max_entry;
    double max_asym;
    double point_values[4 * 2];
    double nodal_values[8 * 2];
    int dof_count;
    int node;
    int i;
    int j;
    int status;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    ccx_error_init(&error);

    /* CAX4R 沙漏刚度对称、非零，并对物理线性场和刚体平移无作用。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX4R 轴对称几何创建失败");
    dof_count = geometry.node_count * geometry.dof_per_node;
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&geometry, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    max_asym = 0.0;
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = h[i * dof_count + j];
            if (fabs(value) > max_entry) {
                max_entry = fabs(value);
            }
            if (fabs(value - h[j * dof_count + i]) > max_asym) {
                max_asym = fabs(value - h[j * dof_count + i]);
            }
        }
    }
    SOLID_CHECK(max_entry > 1.0e-8, "CAX4R 沙漏刚度应为非零");
    SOLID_CHECK(max_asym <= 1.0e-12 * max_entry,
                "CAX4R 沙漏刚度应保持对称");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        double r = geometry.node_coordinates[node][0];
        double z = geometry.node_coordinates[node][1];
        disp[node * 2] = 0.002 * r + 0.0004 * z;
        disp[node * 2 + 1] = -0.0005 * r + 0.001 * z;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对常应变线性场产生节点力");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2] = 1.0;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对常径向位移产生节点力");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2 + 1] = 1.0;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "CAX4R 沙漏刚度不应对轴向刚体平移产生节点力");

    /* 交替沙漏位移：径向能量必须大于轴向能量，以确认环向 u_r/r 项参与。 */
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_radial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        residual = 0.0;
        for (j = 0; j < dof_count; ++j) {
            residual += h[i * dof_count + j] * disp[j];
        }
        energy_radial += disp[i] * residual;
    }
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < geometry.node_count; ++node) {
        disp[node * 2 + 1] = (node % 2 == 0) ? 1.0 : -1.0;
    }
    energy_axial = 0.0;
    for (i = 0; i < dof_count; ++i) {
        residual = 0.0;
        for (j = 0; j < dof_count; ++j) {
            residual += h[i * dof_count + j] * disp[j];
        }
        energy_axial += disp[i] * residual;
    }
    SOLID_CHECK(energy_radial > 0.0 && energy_axial > 0.0,
                "CAX4R 径向和轴向沙漏模态应具有正稳定能量");
    SOLID_CHECK(energy_radial > energy_axial,
                "CAX4R 径向沙漏能量应包含环向 u_r/r 贡献");

    /* 沙漏刚度随剪切模量线性缩放。 */
    {
        CcxMaterial doubled = material;
        doubled.young = 2000.0;
        status = ccx_solid_hourglass_stiffness(&geometry, &doubled, h2,
                                               &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(disp, 0, sizeof(disp));
        for (node = 0; node < geometry.node_count; ++node) {
            disp[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_scaled = 0.0;
        for (i = 0; i < dof_count; ++i) {
            residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += h2[i * dof_count + j] * disp[j];
            }
            energy_scaled += disp[i] * residual;
        }
        SOLID_CHECK(fabs(energy_scaled - 2.0 * energy_radial) <=
                        1.0e-10 * fabs(energy_scaled),
                    "CAX4R 沙漏刚度应随剪切模量成比例缩放");
    }

    /* 畸变轴对称几何上的沙漏刚度仍对称并对线性场无作用。 */
    status = ccx_solid_geometry_init(
        CCX_ELEMENT_CAX4R, (const double (*)[3])distorted_quad, 4, 1.0,
        &distorted, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&distorted, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    max_asym = 0.0;
    for (i = 0; i < dof_count; ++i) {
        for (j = 0; j < dof_count; ++j) {
            double value = h[i * dof_count + j];
            if (fabs(value) > max_entry) {
                max_entry = fabs(value);
            }
            if (fabs(value - h[j * dof_count + i]) > max_asym) {
                max_asym = fabs(value - h[j * dof_count + i]);
            }
        }
    }
    SOLID_CHECK(max_entry > 1.0e-8, "畸变 CAX4R 沙漏刚度应为非零");
    SOLID_CHECK(max_asym <= 1.0e-12 * max_entry,
                "畸变 CAX4R 沙漏刚度应保持对称");
    memset(disp, 0, sizeof(disp));
    for (node = 0; node < distorted.node_count; ++node) {
        double r = distorted.node_coordinates[node][0];
        double z = distorted.node_coordinates[node][1];
        disp[node * 2] = 0.002 * r + 0.0007 * z;
        disp[node * 2 + 1] = -0.0005 * r + 0.001 * z;
    }
    residual = max_matrix_vector_product(h, disp, dof_count);
    SOLID_CHECK(residual <= 1.0e-10 * max_entry,
                "畸变 CAX4R 沙漏刚度不应对线性场产生节点力");

    /* CAX8R 不设置沙漏刚度。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX8R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX8R 轴对称几何创建失败");
    dof_count = geometry.node_count * geometry.dof_per_node;
    memset(h, 0, sizeof(h));
    status = ccx_solid_hourglass_stiffness(&geometry, &material, h, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_entry = 0.0;
    for (i = 0; i < dof_count * dof_count; ++i) {
        if (fabs(h[i]) > max_entry) {
            max_entry = fabs(h[i]);
        }
    }
    SOLID_CHECK(max_entry == 0.0, "CAX8R 不应设置沙漏稳定刚度");

    /* CAX8R 的 4 个 2x2 积分点结果用双线性基外推到 8 个节点。 */
    rule = ccx_solid_quadrature(CCX_ELEMENT_CAX8R);
    SOLID_REQUIRE(rule != NULL && rule->point_count == 4,
                  "CAX8R 应使用 4 个减缩积分点");
    for (i = 0; i < 4; ++i) {
        double r = rule->points[i].natural[0];
        double s = rule->points[i].natural[1];
        point_values[i * 2] = 2.0 + 3.0 * r - 1.5 * s;
        point_values[i * 2 + 1] = -1.0 + 0.5 * r + 2.0 * s;
    }
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 4,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        double r = quad8_natural[node][0];
        double s = quad8_natural[node][1];
        SOLID_CHECK(fabs(nodal_values[node * 2] -
                         (2.0 + 3.0 * r - 1.5 * s)) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] -
                             (-1.0 + 0.5 * r + 2.0 * s)) < 1.0e-12,
                    "CAX8R 双线性场节点外推结果错误");
    }
    for (i = 0; i < 4; ++i) {
        point_values[i * 2] = 5.0;
        point_values[i * 2 + 1] = -3.0;
    }
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 4,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        SOLID_CHECK(fabs(nodal_values[node * 2] - 5.0) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] + 3.0) < 1.0e-12,
                    "CAX8R 常数场节点外推结果错误");
    }

    /* CAX4R 单点积分结果常值外推到节点。 */
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4R, 1.0, 1.0,
                                         &geometry) == CCX_OK,
                  "CAX4R 轴对称几何创建失败");
    point_values[0] = 7.5;
    point_values[1] = -2.5;
    memset(nodal_values, 0, sizeof(nodal_values));
    status = ccx_solid_extrapolate_to_nodes(&geometry, point_values, 1,
                                            nodal_values, 2, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 4; ++node) {
        SOLID_CHECK(fabs(nodal_values[node * 2] - 7.5) < 1.0e-12 &&
                        fabs(nodal_values[node * 2 + 1] + 2.5) < 1.0e-12,
                    "CAX4R 单点常值外推结果错误");
    }
}

/*
 * 解析一个带指定 *SOLID SECTION 数据行的轴对称单元输入并检查结果。
 * case_name：输入文件名；type：轴对称单元类型；data_lines：截面关键字后的
 * 数据行文本（空字符串表示省略厚度行）；expect_success：1 表示应解析成功，
 * 0 表示应明确报错。
 */
static void check_axisym_section_input(const char *case_name,
                                       CcxElementType type,
                                       const char *data_lines,
                                       int expect_success)
{
    const CcxElementTypeInfo *info = ccx_element_type_info(type);
    char text[4096];
    size_t position = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    position += (size_t)snprintf(text + position, sizeof(text) - position,
                                 "*NODE\n");
    for (i = 0; i < info->node_count; ++i) {
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "%d,%.17g,%.17g,0.0\n", i + 1,
            1.0 + quad_unit_coords[i][0], quad_unit_coords[i][1]);
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1", info->name);
    for (i = 0; i < info->node_count; ++i) {
        position += (size_t)snprintf(text + position, sizeof(text) - position,
                                     ",%d", i + 1);
    }
    position += (size_t)snprintf(
        text + position, sizeof(text) - position,
        "\n*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n%s"
        "*BOUNDARY\n1,1,1\n*STEP\n*STATIC\n*END STEP\n",
        data_lines);
    status = parse_solid_case(case_name, text, &model, &spec, &error);
    if (expect_success) {
        SOLID_CHECK(status == CCX_OK,
                    "轴对称截面厚度行应被接受");
    } else {
        SOLID_CHECK(status != CCX_OK,
                    "非法轴对称截面厚度行应明确报错");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 CAX4R/CAX8R 的截面厚度行规则、非零指定位移和位移/应力解析结果。
 * 几何为 r∈[1,2]、z∈[0,1]，径向全约束，底边轴向固定，顶边轴向指定 0.01。
 * 均匀轴向应变下方应力为 σ_rr=σ_θθ=λ*ε、σ_zz=(λ+2μ)*ε。
 */
static void test_axisym_section_and_prescribed_displacement(void)
{
    static const CcxElementType types[2] = {
        CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
    };
    size_t type_index;
    CcxMaterial material;
    double lambda;
    double mu;

    memset(&material, 0, sizeof(material));
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    lambda = material.young * material.poisson /
             ((1.0 + material.poisson) * (1.0 - 2.0 * material.poisson));
    mu = material.young / (2.0 * (1.0 + material.poisson));

    check_axisym_section_input("cax4r_section_none.inp", CCX_ELEMENT_CAX4R,
                               "", 1);
    check_axisym_section_input("cax4r_section_one.inp", CCX_ELEMENT_CAX4R,
                               "1.57d0\n", 1);
    check_axisym_section_input("cax8r_section_none.inp", CCX_ELEMENT_CAX8R,
                               "", 1);
    check_axisym_section_input("cax8r_section_one.inp", CCX_ELEMENT_CAX8R,
                               "1.57d0\n", 1);
    check_axisym_section_input("cax4r_section_two.inp", CCX_ELEMENT_CAX4R,
                               "1.0\n2.0\n", 0);
    check_axisym_section_input("cax4r_section_negative.inp",
                               CCX_ELEMENT_CAX4R, "-1.0\n", 0);
    check_axisym_section_input("cax8r_section_zero.inp", CCX_ELEMENT_CAX8R,
                               "0.0\n", 0);

    for (type_index = 0; type_index < 2; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        char text[4096];
        char bottom[128];
        char top[128];
        size_t position = 0;
        size_t bottom_position = 0;
        size_t top_position = 0;
        int first_bottom = 1;
        int first_top = 1;
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double strain = 0.01;
        double expected_stress[6];
        int node;
        int point;
        int component;
        int status;

        expected_stress[0] = lambda * strain;
        expected_stress[1] = (lambda + 2.0 * mu) * strain;
        expected_stress[2] = lambda * strain;
        expected_stress[3] = 0.0;
        expected_stress[4] = 0.0;
        expected_stress[5] = 0.0;
        position += (size_t)snprintf(text + position,
                                     sizeof(text) - position,
                                     "*NODE,NSET=NALL\n");
        for (node = 0; node < info->node_count; ++node) {
            double r = 1.0 + quad_unit_coords[node][0];
            double z = quad_unit_coords[node][1];
            position += (size_t)snprintf(
                text + position, sizeof(text) - position,
                "%d,%.17g,%.17g,0.0\n", node + 1, r, z);
            if (z == 0.0) {
                bottom_position += (size_t)snprintf(
                    bottom + bottom_position,
                    sizeof(bottom) - bottom_position, "%s%d",
                    first_bottom ? "" : ",", node + 1);
                first_bottom = 0;
            } else if (z == 1.0) {
                top_position += (size_t)snprintf(
                    top + top_position, sizeof(top) - top_position, "%s%d",
                    first_top ? "" : ",", node + 1);
                first_top = 0;
            }
        }
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "*ELEMENT,TYPE=%s,ELSET=EALL\n1", info->name);
        for (node = 0; node < info->node_count; ++node) {
            position += (size_t)snprintf(
                text + position, sizeof(text) - position, ",%d", node + 1);
        }
        position += (size_t)snprintf(
            text + position, sizeof(text) - position,
            "\n*NSET,NSET=NBOT\n%s\n*NSET,NSET=NTOP\n%s\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*BOUNDARY\nNALL,1,1\nNBOT,2,2\nNTOP,2,2,0.01\n"
            "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nU\n"
            "*EL PRINT,ELSET=EALL\nS\n*END STEP\n",
            bottom, top);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_solid_case(type == CCX_ELEMENT_CAX4R
                                      ? "cax4r_prescribed.inp"
                                      : "cax8r_prescribed.inp",
                                  text, &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < model.node_count; ++node) {
            SOLID_CHECK(fabs(result.displacements[node * 3]) < 1.0e-12,
                        "轴对称径向全约束位移应为零");
            SOLID_CHECK(fabs(result.displacements[node * 3 + 1] -
                             strain * model.nodes[node].xyz[1]) < 1.0e-11,
                        "轴对称非零指定位移下轴向位移应为线性场");
        }
        for (point = 0; point < info->integration_point_count; ++point) {
            ccx_int offset = result.element_ip_offset[0];
            for (component = 0; component < 6; ++component) {
                SOLID_CHECK(
                    fabs(result.element_stress[
                             ((size_t)offset + (size_t)point) * 6 +
                             (size_t)component] -
                         expected_stress[component]) < 1.0e-7,
                    "轴对称非零指定位移下单元应力错误");
            }
        }
        SOLID_CHECK(result.max_free_residual < 1.0e-8,
                    "轴对称非零指定位移自由残差过大");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查轴对称减缩单元的质量、体力和热载荷积分规则。
 * 畸变几何上 CAX4R 的质量/体力须使用 2x2 完全积分，CAX8R 须使用 3x3
 * 完全积分；热载荷须与减缩刚度使用相同积分规则并满足自由热膨胀平衡。
 */
static void test_axisym_reduced_load_quadrature(void)
{
    static const double distorted_quad4[4][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0},
        {2.05, 1.15, 0.0}, {0.85, 0.95, 0.0}
    };
    static const double distorted_quad8[8][3] = {
        {1.0, 0.0, 0.0}, {2.25, 0.1, 0.0}, {2.05, 1.15, 0.0},
        {0.85, 0.95, 0.0}, {1.645, 0.02, 0.0}, {2.19, 0.645, 0.0},
        {1.44, 1.08, 0.0}, {0.895, 0.465, 0.0}
    };
    static const double gauss1 = 0.57735026918962576451;
    static const double gauss3 = 0.77459666924148337704;
    static const double weight3[3] = {
        5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0
    };
    CcxElementType types[2] = {
        CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
    };
    const double (*coords[2])[3] = {
        distorted_quad4, distorted_quad8
    };
    CcxMaterial material;
    size_t type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    material.density = 2.5;
    material.density_defined = 1;
    material.expansion = 2.0e-5;
    material.expansion_defined = 1;

    for (type_index = 0; type_index < 2; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxSolidGeometry geometry;
        CcxSolidShape shape;
        CcxError error;
        double *mass;
        double *stiffness;
        double load[CCX_MAX_ELEMENT_DOFS];
        double thermal[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double internal[CCX_MAX_ELEMENT_DOFS];
        double nodal_temperature[CCX_MAX_ELEMENT_NODES];
        double volume = 0.0;
        double radial_moment = 0.0;
        double mass_sum = 0.0;
        double body_sum;
        double centrif_sum;
        double max_diff = 0.0;
        double max_value = 0.0;
        double expected;
        double point_radius;
        double weight;
        double natural_r;
        double natural_s;
        double rule_weight;
        double acceleration[3] = {1.0, 0.0, 0.0};
        double center[3] = {0.0, 0.0, 0.0};
        double axis[3] = {0.0, 1.0, 0.0};
        double density = material.density;
        double omega_squared = 3.0;
        double temperature_change = 10.0;
        double alpha = material.expansion;
        int dof_count;
        int grid_count;
        int grid_i;
        int grid_j;
        int node;
        int i;
        int j;
        int status;

        ccx_error_init(&error);
        status = ccx_solid_geometry_init(
            type, coords[type_index], info->node_count, 1.0, &geometry,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = info->node_count * 2;
        grid_count = (type == CCX_ELEMENT_CAX4R) ? 2 : 3;
        for (grid_i = 0; grid_i < grid_count; ++grid_i) {
            for (grid_j = 0; grid_j < grid_count; ++grid_j) {
                if (grid_count == 2) {
                    natural_r = (grid_i == 0) ? -gauss1 : gauss1;
                    natural_s = (grid_j == 0) ? -gauss1 : gauss1;
                    rule_weight = 1.0;
                } else {
                    static const double location[3] = {
                        -gauss3, 0.0, gauss3
                    };
                    natural_r = location[grid_i];
                    natural_s = location[grid_j];
                    rule_weight = weight3[grid_i] * weight3[grid_j];
                }
                {
                    CcxQuadraturePoint point;
                    point.natural[0] = natural_r;
                    point.natural[1] = natural_s;
                    point.natural[2] = 0.0;
                    point.weight = rule_weight;
                    status = ccx_solid_shape_evaluate(&geometry, &point,
                                                      &shape, &error);
                    SOLID_REQUIRE(status == CCX_OK, error.message);
                }
                point_radius = 0.0;
                for (node = 0; node < info->node_count; ++node) {
                    point_radius += shape.shape[node] *
                                    geometry.node_coordinates[node][0];
                }
                weight = rule_weight * shape.jacobian_det * 2.0 *
                         solid_test_pi * point_radius;
                volume += weight;
                radial_moment += weight * point_radius;
            }
        }
        mass = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(*mass));
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        SOLID_REQUIRE(mass != NULL && stiffness != NULL,
                      "分配轴对称减缩载荷测试矩阵失败");
        status = ccx_solid_mass(&geometry, &material, mass, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < info->node_count; ++i) {
            for (j = 0; j < info->node_count; ++j) {
                mass_sum += mass[(i * 2) * dof_count + (j * 2)];
            }
        }
        expected = density * volume;
        SOLID_CHECK(fabs(mass_sum - expected) <= 1.0e-11 * fabs(expected),
                    "轴对称减缩单元质量总量未按完全积分规则计算");

        status = ccx_solid_body_load(&geometry, density, acceleration, load,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        body_sum = 0.0;
        for (node = 0; node < info->node_count; ++node) {
            body_sum += load[node * 2];
        }
        expected = density * volume * acceleration[0];
        SOLID_CHECK(fabs(body_sum - expected) <= 1.0e-11 * fabs(expected),
                    "轴对称减缩单元重力体力未按完全积分规则计算");

        status = ccx_solid_centrifugal_load(
            &geometry, density, omega_squared, center, axis, load, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        centrif_sum = 0.0;
        for (node = 0; node < info->node_count; ++node) {
            centrif_sum += load[node * 2];
        }
        expected = density * omega_squared * radial_moment;
        SOLID_CHECK(fabs(centrif_sum - expected) <=
                        1.0e-11 * fabs(expected),
                    "轴对称减缩单元离心体力未按完全积分规则计算");

        /* 自由热膨胀线性位移场下内部力应等于热载荷，确认积分规则一致。 */
        for (node = 0; node < info->node_count; ++node) {
            nodal_temperature[node] = temperature_change;
            displacement[node * 2] =
                alpha * temperature_change *
                geometry.node_coordinates[node][0];
            displacement[node * 2 + 1] =
                alpha * temperature_change *
                geometry.node_coordinates[node][1];
        }
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_thermal_load(&geometry, &material,
                                        nodal_temperature, thermal, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            internal[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                internal[i] += stiffness[i * dof_count + j] *
                               displacement[j];
            }
        }
        for (i = 0; i < dof_count; ++i) {
            if (fabs(internal[i] - thermal[i]) > max_diff) {
                max_diff = fabs(internal[i] - thermal[i]);
            }
            if (fabs(thermal[i]) > max_value) {
                max_value = fabs(thermal[i]);
            }
        }
        SOLID_CHECK(max_value > 1.0e-8,
                    "轴对称减缩单元热载荷不应为零");
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "轴对称减缩单元热载荷未与减缩刚度积分规则一致");
        free(mass);
        free(stiffness);
    }
}

/*
 * 运行全部实体单元与载荷测试并汇总结果。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在失败返回 1。
 */
/*
 * 检查 C3D8 实体与 MASS 点质量单元组合的重力载荷、反力平衡和积分点布局。
 */
static void test_mass_solid_input(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EC\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,7\n"
        "*ELSET,ELSET=EALL\n1,2\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10,1,0,0\n"
        "*EL PRINT,ELSET=EALL\nS\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum[3] = {0.0, 0.0, 0.0};
    int i;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("mass_solid_gravity.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum[0] += result.reactions[i * 3];
        reaction_sum[1] += result.reactions[i * 3 + 1];
        reaction_sum[2] += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(reaction_sum[0] + 20.0) < 1.0e-7 &&
                    fabs(reaction_sum[1]) < 1.0e-8 &&
                    fabs(reaction_sum[2]) < 1.0e-8,
                "实体上的 MASS 重力总反力应等于 -m*g");
    SOLID_CHECK(result.displacements[6 * 3] > 0.0,
                "MASS 节点应沿重力方向平动");
    SOLID_CHECK(result.element_ip_count[0] == 8 &&
                    result.element_ip_count[1] == 0 &&
                    result.element_ip_offset[0] == 0 &&
                    result.element_ip_offset[1] == 8 &&
                    result.element_ip_offset[2] == 8,
                "MASS 单元不应占用积分点结果块");
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "实体与 MASS 组合自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造测试用三维实体几何：楔形使用专有坐标，其余使用标准单位几何。
 * type：单元类型；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int create_anisotropic_test_geometry(CcxElementType type,
                                            CcxSolidGeometry *geometry,
                                            CcxError *error)
{
    if (type == CCX_ELEMENT_C3D6) {
        return ccx_solid_geometry_init(
            type, (const double (*)[3])wedge6_coords, 6, 1.0, geometry,
            error);
    }
    if (type == CCX_ELEMENT_C3D15) {
        return ccx_solid_geometry_init(
            type, (const double (*)[3])wedge15_coords, 15, 1.0, geometry,
            error);
    }
    return create_unit_geometry(type, 1.0, geometry);
}

/*
 * 检查所有三维实体单元的各向异性/正交各向异性刚度与各向同性退化一致性，
 * 以及 C3D8R 各向异性等效剪切模量沙漏刚度。
 */
static void test_anisotropic_elastic_elements(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxMaterial aniso_shear;
    CcxError error;
    double dmat[36];
    int t;
    int i;
    int j;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    aniso_shear = aniso;
    aniso_shear.elastic_matrix[21] = 800.0;
    aniso_shear.elastic_matrix[28] = 800.0;
    aniso_shear.elastic_matrix[35] = 800.0;

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        int dof_count;
        double *k_iso;
        double *k_aniso;
        double max_entry = 0.0;
        double max_diff = 0.0;
        double translation_max = 0.0;
        double *translation;

        status = create_anisotropic_test_geometry(types[t], &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_iso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_iso));
        k_aniso = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*k_aniso));
        translation = (double *)calloc((size_t)dof_count, sizeof(*translation));
        SOLID_REQUIRE(k_iso != NULL && k_aniso != NULL &&
                          translation != NULL,
                      "分配各向异性单元刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &iso, k_iso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &aniso, k_aniso, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = k_aniso[i * dof_count + j];
                if (fabs(k_iso[i * dof_count + j]) > max_entry) {
                    max_entry = fabs(k_iso[i * dof_count + j]);
                }
                if (fabs(value - k_iso[i * dof_count + j]) > max_diff) {
                    max_diff = fabs(value - k_iso[i * dof_count + j]);
                }
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-10 * max_entry + 1.0e-14,
                    "各向异性各向同性退化单元刚度应与各向同性一致");
        for (i = 0; i < geometry.node_count; ++i) {
            translation[i * 3] = 1.0;
        }
        for (i = 0; i < dof_count; ++i) {
            double residual = 0.0;
            for (j = 0; j < dof_count; ++j) {
                residual += k_aniso[i * dof_count + j] * translation[j];
            }
            if (fabs(residual) > translation_max) {
                translation_max = fabs(residual);
            }
        }
        SOLID_CHECK(translation_max <= 1.0e-9 * max_entry + 1.0e-12,
                    "各向异性单元刚度对刚体平移应无节点力");
        if (types[t] == CCX_ELEMENT_C3D8R) {
            double *h_iso = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_iso));
            double *h_aniso = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_aniso));
            double *h_shear = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_shear));
            double hourglass_diff = 0.0;
            double hourglass_scale_diff = 0.0;
            SOLID_REQUIRE(h_iso != NULL && h_aniso != NULL && h_shear != NULL,
                          "分配各向异性沙漏刚度数组失败");
            status = ccx_solid_hourglass_stiffness(&geometry, &iso, h_iso,
                                                   &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(&geometry, &aniso,
                                                   h_aniso, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(&geometry, &aniso_shear,
                                                   h_shear, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < dof_count * dof_count; ++i) {
                if (fabs(h_aniso[i] - h_iso[i]) > hourglass_diff) {
                    hourglass_diff = fabs(h_aniso[i] - h_iso[i]);
                }
                if (fabs(h_shear[i] - 2.0 * h_iso[i]) >
                    hourglass_scale_diff) {
                    hourglass_scale_diff =
                        fabs(h_shear[i] - 2.0 * h_iso[i]);
                }
            }
            SOLID_CHECK(hourglass_diff <= 1.0e-10 * max_entry + 1.0e-14,
                        "各向同性退化各向异性 C3D8R 沙漏刚度应一致");
            SOLID_CHECK(hourglass_scale_diff <=
                            1.0e-10 * max_entry + 1.0e-14,
                        "C3D8R 沙漏刚度应随等效剪切对角均值缩放");
            free(h_iso);
            free(h_aniso);
            free(h_shear);
        }
        free(k_iso);
        free(k_aniso);
        free(translation);
    }
}

/*
 * 检查各向异性耦合矩阵下全部三维实体类型的常应变积分点结果与直接矩阵乘积一致。
 */
static void test_anisotropic_element_results(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double strain[6] = {
        0.001, -0.0004, 0.0002, 0.002, -0.0006, 0.001
    };
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxError error;
    double dmat[36];
    double expected_stress[6];
    double max_stress = 0.0;
    int t;
    int i;
    int j;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    dmat[0 * 6 + 3] = 100.0;
    dmat[3 * 6 + 0] = 100.0;
    dmat[1 * 6 + 4] = -50.0;
    dmat[4 * 6 + 1] = -50.0;
    dmat[2 * 6 + 5] = 70.0;
    dmat[5 * 6 + 2] = 70.0;
    status = ccx_elastic_matrix_validate(dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    memset(expected_stress, 0, sizeof(expected_stress));
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            expected_stress[i] += dmat[i * 6 + j] * strain[j];
        }
        if (fabs(expected_stress[i]) > max_stress) {
            max_stress = fabs(expected_stress[i]);
        }
    }

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidPointResult points[64];
        double *displacement;
        int dof_count;
        int point_count = 0;
        double strain_error = 0.0;
        double stress_error = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        displacement = (double *)calloc((size_t)dof_count,
                                        sizeof(*displacement));
        SOLID_REQUIRE(displacement != NULL, "分配各向异性结果测试位移失败");
        for (i = 0; i < geometry.node_count; ++i) {
            double x = geometry.node_coordinates[i][0];
            double y = geometry.node_coordinates[i][1];
            double z = geometry.node_coordinates[i][2];
            displacement[i * 3] =
                strain[0] * x + 0.5 * strain[3] * y + 0.5 * strain[4] * z;
            displacement[i * 3 + 1] =
                strain[1] * y + 0.5 * strain[3] * x + 0.5 * strain[5] * z;
            displacement[i * 3 + 2] =
                strain[2] * z + 0.5 * strain[4] * x + 0.5 * strain[5] * y;
        }
        status = ccx_solid_integration_results(
            &geometry, &aniso, displacement, NULL, points, 64, &point_count,
            &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(point_count == geometry.info->integration_point_count,
                    "各向异性积分点结果数量应与单元类型一致");
        for (i = 0; i < point_count; ++i) {
            for (j = 0; j < 6; ++j) {
                double sd = fabs(points[i].strain[j] - strain[j]);
                double td = fabs(points[i].stress[j] - expected_stress[j]);
                if (sd > strain_error) {
                    strain_error = sd;
                }
                if (td > stress_error) {
                    stress_error = td;
                }
            }
        }
        SOLID_CHECK(strain_error <= 1.0e-10,
                    "各向异性单元线性应变场应精确重现");
        SOLID_CHECK(stress_error <= 1.0e-8 * (max_stress + 1.0),
                    "各向异性单元常应变应力应与直接矩阵乘积一致");
        free(displacement);
    }
}

/*
 * 检查各向异性实体的质量、重力、离心载荷路径和温度/二维/轴对称明确拒绝。
 */
static void test_anisotropic_solid_loads_and_rejections(void)
{
    CcxMaterial iso;
    CcxMaterial aniso;
    CcxSolidGeometry geometry;
    CcxSolidGeometry plane_geometry;
    CcxSolidGeometry axisym_geometry;
    CcxError error;
    double dmat[36];
    double mass[24 * 24];
    double load[24];
    double acceleration[3] = {0.0, 0.0, -10.0};
    double center[3] = {0.0, 0.0, 0.0};
    double axis[3] = {0.0, 0.0, 1.0};
    double temperature_change[8];
    double sum_mass = 0.0;
    double sum[3] = {0.0, 0.0, 0.0};
    int i;
    int status;

    memset(&iso, 0, sizeof(iso));
    snprintf(iso.name, sizeof(iso.name), "ISO");
    iso.young = 1000.0;
    iso.poisson = 0.25;
    iso.elastic_defined = 1;
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&iso, 3, 0, dmat, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    aniso = iso;
    aniso.elastic_type = CCX_ELASTIC_ANISOTROPIC;
    memcpy(aniso.elastic_matrix, dmat, sizeof(aniso.elastic_matrix));
    aniso.young = 0.0;
    aniso.poisson = 0.0;
    aniso.density = 2.0;
    aniso.density_defined = 1;
    status = ccx_solid_geometry_init(
        CCX_ELEMENT_C3D8, (const double (*)[3])hex_unit_coords, 8, 1.0,
        &geometry, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(mass, 0, sizeof(mass));
    status = ccx_solid_mass(&geometry, &aniso, mass, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        int j;
        for (j = 0; j < 8; ++j) {
            sum_mass += mass[(i * 3) * 24 + (j * 3)];
        }
    }
    SOLID_CHECK(fabs(sum_mass - 2.0) < 1.0e-10,
                "各向异性材料一致质量总质量应为密度乘体积");
    memset(load, 0, sizeof(load));
    status = ccx_solid_body_load(&geometry, aniso.density, acceleration,
                                 load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 8; ++i) {
        sum[0] += load[i * 3];
        sum[1] += load[i * 3 + 1];
        sum[2] += load[i * 3 + 2];
    }
    SOLID_CHECK(fabs(sum[0]) < 1.0e-10 && fabs(sum[1]) < 1.0e-10 &&
                    fabs(sum[2] + 20.0) < 1.0e-10,
                "各向异性材料重力载荷合力应为密度乘体积乘重力");
    memset(load, 0, sizeof(load));
    status = ccx_solid_centrifugal_load(&geometry, aniso.density, 1.0,
                                        center, axis, load, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 8; ++i) {
        sum[0] += load[i * 3];
        sum[1] += load[i * 3 + 1];
        sum[2] += load[i * 3 + 2];
    }
    SOLID_CHECK(fabs(sum[0] - 1.0) < 1.0e-10 &&
                    fabs(sum[1] - 1.0) < 1.0e-10 &&
                    fabs(sum[2]) < 1.0e-10,
                "各向异性材料离心载荷合力应与密度、ω² 和体积一致");
    for (i = 0; i < 8; ++i) {
        temperature_change[i] = 1.0;
    }
    memset(load, 0, sizeof(load));
    status = ccx_solid_thermal_load(&geometry, &aniso, temperature_change,
                                    load, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "热膨胀") != NULL,
                "各向异性实体热载荷路径应明确拒绝");
    ccx_error_init(&error);
    for (i = 0; i < 8; ++i) {
        temperature_change[i] = 0.0;
    }
    status = ccx_solid_thermal_load(&geometry, &aniso, temperature_change,
                                    load, &error);
    SOLID_CHECK(status == CCX_OK, "各向异性实体零温差热载荷应返回零");

    status = create_unit_geometry(CCX_ELEMENT_CPE4, 1.0, &plane_geometry);
    SOLID_REQUIRE(status == CCX_OK, "构造平面应变几何失败");
    memset(load, 0, sizeof(load));
    status = ccx_solid_stiffness(&plane_geometry, &aniso, mass, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "三维实体") != NULL,
                "各向异性材料用于二维实体刚度应明确拒绝");
    ccx_error_init(&error);
    status = create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0,
                                    &axisym_geometry);
    SOLID_REQUIRE(status == CCX_OK, "构造轴对称几何失败");
    status = ccx_solid_stiffness(&axisym_geometry, &aniso, mass, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "三维实体") != NULL,
                "各向异性材料用于轴对称实体刚度应明确拒绝");
}

/*
 * 检查各向异性/正交各向异性三维实体线性静力输入的单轴、剪切结果和 NLGEOM 拒绝。
 */
static void test_anisotropic_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const aniso_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const ortho_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500\n600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const aniso_shear =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,3\n5,2,3\n6,2,3\n7,2,3\n8,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,1,0.75\n6,1,0.75\n7,1,0.75\n8,1,0.75\n*END STEP\n";
    static const char *const aniso_nlgeom =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,2000,0,0,3000,0,0,0,400,0,0,0,0,500,0,0,0,0,0,600\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    /* 各向异性对角刚度单轴拉伸：εzz = σzz / D3333。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_uniaxial.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12,
                    "各向异性对角刚度单轴拉伸不应产生横向位移");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         (i >= 4 ? 0.001 : 0.0)) < 1.0e-10,
                    "各向异性单轴拉伸 z 位移应为 σzz/D3333");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6] ) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 4]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "各向异性单轴拉伸横向和剪应力应为零");
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "各向异性单轴拉伸 σzz 应等于 3");
    }
    {
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rx += result.reactions[i * 3];
            ry += result.reactions[i * 3 + 1];
            rz += result.reactions[i * 3 + 2];
        }
        SOLID_CHECK(fabs(rx) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                        fabs(rz + 3.0) < 1.0e-7,
                    "各向异性单轴拉伸总反力应平衡外力");
    }
    SOLID_CHECK(result.max_free_residual < 1.0e-8,
                "各向异性单轴拉伸自由残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 正交各向异性 9 常数同一单轴问题应与各向异性对角矩阵结果一致。 */
    snprintf(text, sizeof(text), "%s%s", prefix, ortho_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("ortho_uniaxial.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.001) <
                        1.0e-10,
                    "正交各向异性单轴拉伸 z 位移应为 σzz/D3333");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "正交各向异性单轴拉伸 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性简单剪切：顶面 x 载荷，σxz = D1313 * γxz。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_shear);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_shear.inp", text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] - 0.006) < 1.0e-9,
                    "各向异性简单剪切顶面 x 位移应为 τ/D1313");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2]) < 1.0e-12,
                    "各向异性简单剪切顶面 z 位移应为零");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 4] - 3.0) < 1.0e-7,
                    "各向异性简单剪切 σxz 应等于 3");
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "各向异性简单剪切其他应力分量应为零");
    }
    {
        double rx = 0.0;
        double ry = 0.0;
        double rz = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            rx += result.reactions[i * 3];
            ry += result.reactions[i * 3 + 1];
            rz += result.reactions[i * 3 + 2];
        }
        SOLID_CHECK(fabs(rx + 3.0) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                        fabs(rz) < 1.0e-7,
                    "各向异性简单剪切总反力应平衡外力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向异性与 NLGEOM 组合在分析入口明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s", prefix, aniso_nlgeom);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("aniso_nlgeom.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "非线性") != NULL,
                "各向异性线弹性与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 用给定正交各向异性常数构造常值材料样本。
 * material：输出材料；constants：9 个正交常数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_orientation_probe_material(CcxMaterial *material,
                                            const double constants[9],
                                            CcxError *error)
{
    CcxModel model;
    int status;

    ccx_model_init(&model);
    status = ccx_model_add_material(&model, "PROBE", error);
    if (status != CCX_OK) {
        ccx_model_free(&model);
        return status;
    }
    status = ccx_model_set_elastic_orthotropic(&model, 0, constants, error);
    if (status == CCX_OK) {
        *material = model.materials[0];
    }
    ccx_model_free(&model);
    return status;
}

/*
 * 检查实体单元材料方向变换：正交各向异性 90 度旋转与性质交换材料一致、
 * 任意方向与直接旋转材料矩阵一致、各向同性旋转不变、温度相关矩阵与
 * 方向组合一致（含 C3D8R 沙漏剪切模量）。
 */
static void test_orientation_solid_elements(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D8, CCX_ELEMENT_C3D8R,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double ortho_constants[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double swapped_constants[9] = {
        2000.0, 300.0, 1000.0, 250.0, 200.0, 3000.0,
        400.0, 600.0, 500.0
    };
    static const double ortho_constants2[9] = {
        2000.0, 600.0, 4000.0, 400.0, 500.0, 6000.0,
        800.0, 1000.0, 1200.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    static const double arbitrary_axes[9] = {
        1.0 / 3.0, 2.0 / 3.0, -2.0 / 3.0,
        2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0,
        2.0 / 3.0, -2.0 / 3.0, -1.0 / 3.0
    };
    CcxMaterial ortho_material;
    CcxMaterial swapped_material;
    CcxMaterial rotated_material;
    CcxMaterial iso_material;
    CcxError error;
    int t;
    int status;

    ccx_error_init(&error);
    status = build_orientation_probe_material(&ortho_material,
                                              ortho_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&swapped_material,
                                              swapped_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    memset(&iso_material, 0, sizeof(iso_material));
    snprintf(iso_material.name, sizeof(iso_material.name), "ISO");
    iso_material.young = 1000.0;
    iso_material.poisson = 0.25;
    iso_material.elastic_defined = 1;
    iso_material.elastic_type = CCX_ELASTIC_ISOTROPIC;

    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_ref;
        double *k_rotated;
        double *k_swapped;
        double *k_global;
        int dof_count;
        double max_value = 0.0;
        double max_diff = 0.0;
        int i;
        int j;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_ref = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                 sizeof(*k_ref));
        k_rotated = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*k_rotated));
        k_swapped = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*k_swapped));
        k_global = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                    sizeof(*k_global));
        SOLID_REQUIRE(k_ref != NULL && k_rotated != NULL &&
                          k_swapped != NULL && k_global != NULL,
                      "分配材料方向实体刚度数组失败");

        status = ccx_solid_stiffness(&geometry, &ortho_material, k_ref,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &swapped_material, k_swapped,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_swapped[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "90 度方向旋转单元刚度应与交换 x/y 性质的材料一致");

        /* 任意方向变换应与把旋转后矩阵直接作为材料矩阵的刚度一致。 */
        rotated_material = ortho_material;
        rotated_material.elastic_type = CCX_ELASTIC_ANISOTROPIC;
        status = ccx_elastic_matrix_rotate(
            ortho_material.elastic_matrix, arbitrary_axes,
            rotated_material.elastic_matrix, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, arbitrary_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &rotated_material, k_global,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_global[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_global[i]) > max_value) {
                max_value = fabs(k_global[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "任意方向材料方向变换应与直接旋转刚度矩阵一致");

        /* 各向同性材料施加方向不应改变单元刚度。 */
        status = ccx_solid_stiffness(&geometry, &iso_material, k_ref, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, arbitrary_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &iso_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        max_diff = 0.0;
        max_value = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_ref[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ref[i]) > max_value) {
                max_value = fabs(k_ref[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "各向同性材料方向变换不应改变单元刚度");
        (void)j;
        free(k_ref);
        free(k_rotated);
        free(k_swapped);
        free(k_global);
    }

    /* 温度相关正交各向异性与方向组合：200 度中点矩阵再旋转。 */
    {
        CcxModel temperature_model;
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        CcxSolidGeometry constant_geometry;
        CcxMaterial constant_material;
        double temperatures[CCX_MAX_ELEMENT_NODES];
        double midpoint[36];
        double rotated_midpoint[36];
        double *k_temperature;
        double *k_constant;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        ccx_error_init(&error);
        ccx_model_init(&temperature_model);
        SOLID_REQUIRE(ccx_model_add_material(&temperature_model, "TEMP",
                                             &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, ortho_constants, 100.0,
                          &error) == CCX_OK,
                      error.message);
        SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                          &temperature_model, 0, ortho_constants2, 300.0,
                          &error) == CCX_OK,
                      error.message);
        status = create_anisotropic_test_geometry(CCX_ELEMENT_C3D8R,
                                                  &geometry, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        for (i = 0; i < geometry.node_count; ++i) {
            temperatures[i] = 200.0;
        }
        status = ccx_solid_geometry_set_temperature(
            &geometry, temperatures, geometry.node_count, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        k_temperature = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_temperature));
        k_constant = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_constant));
        SOLID_REQUIRE(k_temperature != NULL && k_constant != NULL,
                      "分配温度方向实体刚度数组失败");
        status = ccx_solid_stiffness(
            &rotated_geometry, &temperature_model.materials[0],
            k_temperature, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memset(&constant_material, 0, sizeof(constant_material));
        snprintf(constant_material.name, sizeof(constant_material.name),
                 "MID");
        constant_material.elastic_type = CCX_ELASTIC_ANISOTROPIC;
        constant_material.elastic_defined = 1;
        for (i = 0; i < 36; ++i) {
            midpoint[i] = 0.5 *
                          (temperature_model.materials[0]
                               .elastic_matrix_points[0]
                               .matrix[i] +
                           temperature_model.materials[0]
                               .elastic_matrix_points[1]
                               .matrix[i]);
        }
        status = ccx_elastic_matrix_rotate(
            midpoint, swap_xy_axes, rotated_midpoint, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        memcpy(constant_material.elastic_matrix, rotated_midpoint,
               sizeof(rotated_midpoint));
        constant_geometry = geometry;
        constant_geometry.material_rotation_defined = 0;
        status = ccx_solid_stiffness(&constant_geometry, &constant_material,
                                     k_constant, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_temperature[i] - k_constant[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_constant[i]) > max_value) {
                max_value = fabs(k_constant[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "温度相关各向异性方向变换应与中点旋转矩阵一致");
        free(k_temperature);
        free(k_constant);
        ccx_model_free(&temperature_model);
    }
}

/*
 * 检查线性静力输入路径中材料方向对正交各向异性单轴拉伸的影响、各向同性
 * 方向不变性以及温度相关各向异性初始温度矩阵求值。
 */
static void test_orientation_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const oriented_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600\n"
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const temperature_uniaxial =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600,100.\n"
        "2000,0,4000,0,0,6000,800,1000,1200,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const isotropic_reference =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const isotropic_oriented =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*ORIENTATION,NAME=OR\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    static const char *const temperature_field_rejected =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,2000,0,0,3000,400,500,600,100.\n"
        "2000,0,4000,0,0,6000,800,1000,1200,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,3,3\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,250.\n"
        "*CLOAD\n5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    int i;
    int status;
    double max_diff;

    /* 方向使全局 z 对应局部 1 方向，单轴 z 位移应为 σzz/D1111。 */
    snprintf(text, sizeof(text), "%s%s", prefix, oriented_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_uniaxial.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.orientation_count == 1 &&
                    model.sections[0].orientation_index == 0,
                "静力输入应保存材料方向");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.003) <
                        1.0e-10,
                    "方向旋转后单轴 z 位移应为 σzz/D1111");
        SOLID_CHECK(fabs(result.displacements[i * 3]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12,
                    "方向旋转单轴拉伸不应产生横向位移");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) <
                        1.0e-7,
                    "方向旋转单轴拉伸整体 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关正交各向异性使用初始温度 200 度的中点矩阵。 */
    snprintf(text, sizeof(text), "%s%s", prefix, temperature_uniaxial);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_temperature_uniaxial.inp",
                              text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] -
                         3.0 / 4500.0) < 1.0e-11,
                    "初始温度处温度相关各向异性单轴位移应使用插值刚度");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 2] - 3.0) <
                        1.0e-7,
                    "温度相关各向异性单轴拉伸 σzz 应等于 3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性材料带方向与不带方向结果一致。 */
    snprintf(text, sizeof(text), "%s%s", prefix, isotropic_reference);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("orientation_iso_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", prefix, isotropic_oriented);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("orientation_iso_or.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.displacements[i] -
                           reference.displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    SOLID_CHECK(max_diff < 1.0e-14,
                "各向同性材料施加方向不应改变静力位移");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关各向异性仍明确拒绝温度载荷。 */
    snprintf(text, sizeof(text), "%s%s", prefix, temperature_field_rejected);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("orientation_temperature_rejected.inp",
                              text, &model, &spec, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "温度载荷") != NULL,
                "温度相关各向异性应明确拒绝温度载荷");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 计算两个静力结果位移、转角、反力、单元积分点应力和应变、节点平均应力
 * 的最大绝对差。
 * model：模型；left、right：待比较结果。
 * 返回值：最大绝对差；结果数组缺失或长度无法确定时返回 NAN。
 */
static double distribution_result_difference(const CcxModel *model,
                                             const CcxStaticResult *left,
                                             const CcxStaticResult *right)
{
    double max_diff = 0.0;
    size_t i;
    size_t count;
    size_t point_count = 0;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        size_t end = (size_t)left->element_ip_offset[i] +
                     (size_t)left->element_ip_count[i];
        if (end > point_count) {
            point_count = end;
        }
    }
    count = (size_t)model->node_count * 3;
    for (i = 0; i < count; ++i) {
        double diff = fabs(left->displacements[i] - right->displacements[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        diff = fabs(left->rotations[i] - right->rotations[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        diff = fabs(left->reactions[i] - right->reactions[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    for (i = 0; i < count; ++i) {
        double diff =
            fabs(left->nodal_stress[i] - right->nodal_stress[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    for (i = 0; i < point_count * 6; ++i) {
        double diff =
            fabs(left->element_stress[i] - right->element_stress[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
        diff = fabs(left->element_strain[i] - right->element_strain[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    return max_diff;
}

/*
 * 检查分布方向逐单元选择在线性静力、重叠单元集优先级、额外旋转和温度
 * 相关材料场景下与直接 *ORIENTATION 截面模型一致。
 */
static void test_distribution_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*NSET,NSET=TOP\n9,10,11,12\n"
        "*ELSET,ELSET=EALL\n1,2\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n";
    static const char *const boundary_load =
        "*BOUNDARY\nBOT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "9,3,0.25\n10,3,0.25\n11,3,0.25\n12,3,0.25\n*END STEP\n";
    static const char *const direct_sections =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR2\n";
    static const char *const distribution_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E2,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const direct_sections_swapped =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR2\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR1\n";
    static const char *const uniform_direct =
        "*ORIENTATION,NAME=OR\n"
        "0.,0.,1.,1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const uniform_distribution =
        "*DISTRIBUTION,NAME=DI\n"
        ",0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_direct_identity =
        "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_last_wins =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E1,0.,0.,1.,1.,0.,0.\n"
        "EALL,1.,0.,0.,0.,1.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const overlap_reverse_last_wins =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,1.,0.,0.,0.,1.,0.\n"
        "E1,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const rotated_direct =
        "*ORIENTATION,NAME=OR1\n1.,0.,0.,0.,1.,0.\n3,90.\n"
        "*ORIENTATION,NAME=OR2\n0.,0.,1.,1.,0.,0.\n3,90.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR1\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR2\n";
    static const char *const rotated_distribution =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "E2,0.,0.,1.,1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n3,90.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600,100.\n"
        "2000,600,4000,400,500,6000,800,1000,1200,300.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double max_diff;
    int status;

    /* 单截面分布方向逐单元覆盖与两个直接方向截面的结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             direct_sections, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_direct_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             distribution_section, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_static.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.distribution_count == 1 &&
                    model.distributions[0].entry_count == 1 &&
                    model.orientation_count == 1 &&
                    model.orientations[0].distribution_index == 0,
                "静力输入应保存分布方向和逐单元覆盖");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "分布方向逐单元覆盖静力结果应与直接方向截面一致");
    SOLID_CHECK(fabs(result.displacements[8 * 3 + 2] -
                     reference.displacements[8 * 3 + 2]) < 1.0e-12,
                "分布方向顶部 z 位移应与直接方向参考一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 均匀分布方向与直接方向结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             uniform_direct, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_uniform_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             uniform_distribution, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_uniform.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "均匀分布方向静力结果应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多个覆盖单元集命中同一单元时按输入顺序后出现者优先。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_direct_identity, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_overlap_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_last_wins, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_overlap.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "重叠覆盖单元集应以后输入的覆盖行为准");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 反向覆盖顺序：E1 先被 EALL 覆盖，再被后出现的 E1 覆盖回 OR2 方向。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             direct_sections_swapped, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_overlap2_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             overlap_reverse_last_wins, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_overlap2.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "覆盖顺序中后出现的 E1 应覆盖先出现的 EALL");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 分布引用方向带额外旋转时与各截面的直接旋转方向一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rotated_direct, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_rot_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material,
             rotated_distribution, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_rot.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "分布引用方向额外旋转静力结果应与直接旋转方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 温度相关矩阵与分布方向组合。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             direct_sections, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("distribution_temp_ref.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             distribution_section, boundary_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("distribution_temp.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "温度相关矩阵与分布方向组合应与直接方向截面一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查分布方向覆盖行给出的正交基用于全部三维实体类型时，与直接方向定义
 * 得到的 90 度旋转正交各向异性刚度一致。
 */
static void test_distribution_all_solid_types(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double ortho_constants[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double swapped_constants[9] = {
        2000.0, 300.0, 1000.0, 250.0, 200.0, 3000.0,
        400.0, 600.0, 500.0
    };
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial ortho_material;
    CcxMaterial swapped_material;
    CcxError error;
    double axes[9];
    int t;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("distribution_types.inp", input, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_orientation_axes_for_element(
        &model, model.sections[0].orientation_index, 1, axes, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(axes[3] - 1.0) < 1.0e-12 &&
                    fabs(axes[1] + 1.0) < 1.0e-12 &&
                    fabs(axes[8] - 1.0) < 1.0e-12,
                "分布覆盖方向应对全部实体类型返回统一旋转正交基");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = build_orientation_probe_material(&ortho_material,
                                              ortho_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&swapped_material,
                                              swapped_constants, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_reference;
        double *k_rotated;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_reference = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_reference));
        k_rotated = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_rotated));
        SOLID_REQUIRE(k_reference != NULL && k_rotated != NULL,
                      "分配分布方向全类型刚度数组失败");
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry, &ortho_material,
                                     k_rotated, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &swapped_material,
                                     k_reference, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_reference[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_reference[i]) > max_value) {
                max_value = fabs(k_reference[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "分布方向正交基应使全部三维实体类型刚度与直接旋转材料一致");
        free(k_reference);
        free(k_rotated);
    }
}

/*
 * 用给定工程常数构造常值材料样本，供工程常数实体单元测试使用。
 * material：输出材料；constants：9 个工程常数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int build_engineering_probe_material(CcxMaterial *material,
                                            const double constants[9],
                                            CcxError *error)
{
    CcxModel model;
    int status;

    ccx_model_init(&model);
    status = ccx_model_add_material(&model, "ENGPROBE", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic_engineering(&model, 0, constants,
                                                   error);
    }
    if (status == CCX_OK) {
        *material = model.materials[0];
    }
    ccx_model_free(&model);
    return status;
}

/*
 * 检查工程常数线弹性在线性静力与温度相关路径中的解析单轴/剪切响应：
 * 单轴应力下应变按工程常数柔度给出、简单剪切按 G13、初始温度插值缩放
 * 刚度、分布方向与直接方向一致、打印请求可被接受，以及 NLGEOM 组合拒绝。
 */
static void test_engineering_static_inputs(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*NSET,NSET=TOP\n5,6,7,8\n";
    static const char *const engineering_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    static const char *const engineering_material_only =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.\n";
    static const char *const uniaxial_constraints =
        "*BOUNDARY\n"
        "1,1,3\n2,2,3\n3,3,3\n4,3,3\n";
    static const char *const uniaxial_load =
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const shear_constraints =
        "*BOUNDARY\n"
        "BOT,1,3\n5,2,3\n6,2,3\n7,2,3\n8,2,3\n";
    static const char *const shear_load =
        "*STEP\n*STATIC\n*CLOAD\n"
        "5,1,0.75\n6,1,0.75\n7,1,0.75\n8,1,0.75\n*END STEP\n";
    static const char *const temperature_material =
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,200.\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n"
        "600.,100.\n"
        "2000.,4000.,6000.,0.2,0.1,0.15,800.,1000.\n"
        "1200.,300.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n";
    static const char *const direct_orientation =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const distribution_orientation =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n";
    static const char *const nlgeom_load =
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n"
        "5,3,0.75\n6,3,0.75\n7,3,0.75\n8,3,0.75\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double rx;
    double ry;
    double rz;
    int i;
    int status;
    double max_diff;

    /* 单轴拉伸：εxx=-ν13/E1*σzz、εyy=-ν23/E2*σzz、εzz=σzz/E3。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_uniaxial.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
                    spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.node_print_u == 1 && spec.node_print_rf == 1,
                "工程常数输入应解析并接受应力、应变和位移打印请求");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        double x = (i == 1 || i == 2 || i == 5 || i == 6) ? 1.0 : 0.0;
        double y = (i == 2 || i == 3 || i == 6 || i == 7) ? 1.0 : 0.0;
        double z = (i >= 4) ? 1.0 : 0.0;
        SOLID_CHECK(fabs(result.displacements[i * 3] + 0.0003 * x) <
                        1.0e-10,
                    "工程常数单轴拉伸 x 位移应为 -nu13/E1*sigma*x");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 1] + 0.000225 * y) <
                        1.0e-10,
                    "工程常数单轴拉伸 y 位移应为 -nu23/E2*sigma*y");
        SOLID_CHECK(fabs(result.displacements[i * 3 + 2] - 0.001 * z) <
                        1.0e-10,
                    "工程常数单轴拉伸 z 位移应为 sigma/E3*z");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 4]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2] - 3.0) < 1.0e-7,
                    "工程常数单轴拉伸应力应为仅 sigma_zz=3");
        SOLID_CHECK(fabs(result.element_strain[i * 6] + 0.0003) < 1.0e-9 &&
                        fabs(result.element_strain[i * 6 + 1] + 0.000225) <
                            1.0e-9 &&
                        fabs(result.element_strain[i * 6 + 2] - 0.001) < 1.0e-9,
                    "工程常数单轴拉伸应变应等于工程常数柔度乘应力");
    }
    rx = 0.0;
    ry = 0.0;
    rz = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        rx += result.reactions[i * 3];
        ry += result.reactions[i * 3 + 1];
        rz += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(rx) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                    fabs(rz + 3.0) < 1.0e-7 &&
                    result.max_free_residual < 1.0e-8,
                "工程常数单轴拉伸总反力应平衡外力且自由残差为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 简单剪切：顶面 x 载荷，γxz=τ/G13=3/500=0.006，无其他应力。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             shear_constraints, shear_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_shear.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (i = 4; i < 8; ++i) {
        SOLID_CHECK(fabs(result.displacements[i * 3] - 0.006) < 1.0e-9 &&
                        fabs(result.displacements[i * 3 + 1]) < 1.0e-12 &&
                        fabs(result.displacements[i * 3 + 2]) < 1.0e-12,
                    "工程常数简单剪切顶面 x 位移应为 tau/G13");
    }
    for (i = 0; i < 8; ++i) {
        SOLID_CHECK(fabs(result.element_stress[i * 6 + 4] - 3.0) < 1.0e-7 &&
                        fabs(result.element_stress[i * 6]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 1]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 2]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 3]) < 1.0e-8 &&
                        fabs(result.element_stress[i * 6 + 5]) < 1.0e-8,
                    "工程常数简单剪切仅应产生 sigma_xz=3");
    }
    rx = 0.0;
    ry = 0.0;
    rz = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        rx += result.reactions[i * 3];
        ry += result.reactions[i * 3 + 1];
        rz += result.reactions[i * 3 + 2];
    }
    SOLID_CHECK(fabs(rx + 3.0) < 1.0e-7 && fabs(ry) < 1.0e-7 &&
                    fabs(rz) < 1.0e-7,
                "工程常数简单剪切总反力应平衡外力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 初始温度 200 时两温度点线性插值使刚度放大 1.5 倍。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, temperature_material,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_temperature.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[4 * 3 + 2] - 0.0006666666666666666) <
                    1.0e-10,
                "工程常数温度插值刚度放大 1.5 倍时 z 位移应缩小为 2/3");
    SOLID_CHECK(fabs(result.element_stress[2] - 3.0) < 1.0e-7,
                "工程常数温度插值单轴应力应保持 3");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 工程常数与分布方向组合应与直接方向截面结果一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s%s", prefix,
             engineering_material_only, direct_orientation,
             uniaxial_constraints, uniaxial_load);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = parse_solid_case("engineering_orient_ref.inp", text,
                              &reference_model, &reference_spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&reference_model, &reference_spec,
                                &reference, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s%s%s", prefix,
             engineering_material_only, distribution_orientation,
             uniaxial_constraints);
    {
        size_t used = strlen(text);
        snprintf(text + used, sizeof(text) - used, "%s", uniaxial_load);
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_dist.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    max_diff = distribution_result_difference(&model, &result, &reference);
    SOLID_CHECK(max_diff < 1.0e-10,
                "工程常数与分布方向组合静力结果应与直接方向一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    /* 工程常数与 NLGEOM 组合仍应在分析入口明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, engineering_material,
             uniaxial_constraints, nlgeom_load);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case("engineering_nlgeom.inp", text, &model, &spec,
                              &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "非线性") != NULL,
                "工程常数线弹性与 NLGEOM 组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查工程常数材料用于全部三维实体类型时的刚度矩阵与等价正交各向异性
 * 材料一致（含 C3D8R 沙漏刚度），并验证带方向旋转的一致性。
 */
static void test_engineering_all_solid_types(void)
{
    static const CcxElementType types[] = {
        CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D8,
        CCX_ELEMENT_C3D8R, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D15,
        CCX_ELEMENT_C3D20, CCX_ELEMENT_C3D20R
    };
    static const double engineering[9] = {
        1000.0, 2000.0, 3000.0, 0.2, 0.1, 0.15, 400.0, 500.0, 600.0
    };
    static const double equivalent_ortho[9] = {
        1152.6990754548165, 530.8678795108858, 2314.345362362064,
        465.2549955263943, 679.9880703847302, 3292.5738144944826,
        400.0, 500.0, 600.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    CcxMaterial engineering_material;
    CcxMaterial ortho_material;
    CcxError error;
    int t;
    int status;

    ccx_error_init(&error);
    status = build_engineering_probe_material(&engineering_material,
                                              engineering, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = build_orientation_probe_material(&ortho_material,
                                              equivalent_ortho, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (t = 0; t < (int)(sizeof(types) / sizeof(types[0])); ++t) {
        CcxSolidGeometry geometry;
        CcxSolidGeometry rotated_geometry;
        double *k_engineering;
        double *k_ortho;
        double *k_rotated;
        int dof_count;
        int i;
        double max_diff = 0.0;
        double max_value = 0.0;

        status = create_anisotropic_test_geometry(types[t], &geometry,
                                                  &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        k_engineering = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_engineering));
        k_ortho = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_ortho));
        k_rotated = (double *)calloc(
            (size_t)dof_count * (size_t)dof_count, sizeof(*k_rotated));
        SOLID_REQUIRE(k_engineering != NULL && k_ortho != NULL &&
                          k_rotated != NULL,
                      "分配工程常数实体刚度数组失败");
        status = ccx_solid_stiffness(&geometry, &engineering_material,
                                     k_engineering, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&geometry, &ortho_material, k_ortho,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        rotated_geometry = geometry;
        status = ccx_solid_geometry_set_orientation(
            &rotated_geometry, swap_xy_axes, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_stiffness(&rotated_geometry,
                                     &engineering_material, k_rotated,
                                     &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_engineering[i] - k_ortho[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
            if (fabs(k_ortho[i]) > max_value) {
                max_value = fabs(k_ortho[i]);
            }
        }
        SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                    "全部三维实体类型的工程常数刚度应与等价正交各向异性一致");
        max_diff = 0.0;
        for (i = 0; i < dof_count * dof_count; ++i) {
            double diff = fabs(k_rotated[i] - k_engineering[i]);
            if (diff > max_diff) {
                max_diff = diff;
            }
        }
        SOLID_CHECK(max_diff > 1.0e-6 * (1.0 + max_value),
                    "工程常数方向旋转应改变各向异性实体刚度");
        if (types[t] == CCX_ELEMENT_C3D8R) {
            double *h_engineering = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count,
                sizeof(*h_engineering));
            double *h_ortho = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*h_ortho));
            SOLID_REQUIRE(h_engineering != NULL && h_ortho != NULL,
                          "分配工程常数沙漏刚度数组失败");
            status = ccx_solid_hourglass_stiffness(
                &geometry, &engineering_material, h_engineering, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_hourglass_stiffness(
                &geometry, &ortho_material, h_ortho, &error);
            SOLID_REQUIRE(status == CCX_OK, error.message);
            max_diff = 0.0;
            for (i = 0; i < dof_count * dof_count; ++i) {
                double diff = fabs(h_engineering[i] - h_ortho[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            SOLID_CHECK(max_diff <= 1.0e-9 * (1.0 + max_value),
                        "C3D8R 工程常数沙漏刚度应与等价正交各向异性一致");
            free(h_engineering);
            free(h_ortho);
        }
        free(k_engineering);
        free(k_ortho);
        free(k_rotated);
    }
}

int main(int argc, char **argv)
{
    if (argc > 1) {
        g_solid_workdir = argv[1];
    }
    test_shape_partition();
    test_rigid_body_modes();
    test_constant_strain_patch();
    test_pressure_resultants();
    test_body_load_resultants();
    test_centrifugal_solid_modules();
    test_thermal_expansion_patch();
    test_node_extrapolation_constant();
    test_c3d20r_reduced_integration();
    test_c3d20r_extrapolation_field();
    test_c3d8_pressure_input();
    test_dsload_solid_inputs();
    test_c3d8_gravity_input();
    test_c3d8_temperature_input();
    test_reduced_hourglass_stiffness();
    test_reduced_static_inputs();
    test_axisym_types_and_shape();
    test_axisym_patch_and_stiffness();
    test_axisym_thermal_static_inputs();
    test_axisym_pressure_static_inputs();
    test_centrifugal_plane_bar();
    test_centrifugal_axisym_cylinder();
    test_axisym_errors();
    test_temperature_dependent_parser();
    test_solid_temperature_properties();
    test_temperature_dependent_static_inputs();
    test_axisym_reduced_hourglass_and_extrapolation();
    test_axisym_section_and_prescribed_displacement();
    test_axisym_reduced_load_quadrature();
    test_mass_solid_input();
    test_anisotropic_elastic_elements();
    test_anisotropic_element_results();
    test_anisotropic_solid_loads_and_rejections();
    test_anisotropic_static_inputs();
    test_orientation_solid_elements();
    test_orientation_static_inputs();
    test_distribution_static_inputs();
    test_distribution_all_solid_types();
    test_engineering_static_inputs();
    test_engineering_all_solid_types();
    if (g_solid_failures != 0) {
        fprintf(stderr, "实体测试失败：%d/%d 项检查未通过\n",
                g_solid_failures, g_solid_checks);
        return 1;
    }
    printf("实体测试通过：%d 项检查\n", g_solid_checks);
    return 0;
}
