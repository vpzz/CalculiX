#include "test_solids_common.h"

/* 当前测试累计检查数和失败数，用于汇总测试结果。 */
int g_solid_checks = 0;

int g_solid_failures = 0;

/* 测试工作目录，默认使用当前目录。 */
const char *g_solid_workdir = ".";

/* 轴对称实体单元测试使用的类型，含完全积分和减缩积分类型。 */
const CcxElementType axisym_test_types[6] = {
    CCX_ELEMENT_CAX3, CCX_ELEMENT_CAX4, CCX_ELEMENT_CAX6,
    CCX_ELEMENT_CAX8, CCX_ELEMENT_CAX4R, CCX_ELEMENT_CAX8R
};

/* 测试中使用的圆周率常数。 */
const double solid_test_pi = 3.14159265358979323846;

/* 单元测试覆盖的全部实体类型。 */
const CcxElementType solid_test_types[] = {
    CCX_ELEMENT_CPS3, CCX_ELEMENT_CPE3, CCX_ELEMENT_CPS4, CCX_ELEMENT_CPE4,
    CCX_ELEMENT_CPS6, CCX_ELEMENT_CPE6, CCX_ELEMENT_CPS8, CCX_ELEMENT_CPE8,
    CCX_ELEMENT_C3D4, CCX_ELEMENT_C3D8, CCX_ELEMENT_C3D10, CCX_ELEMENT_C3D20,
    CCX_ELEMENT_C3D20R, CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_C3D8R, CCX_ELEMENT_CPS8R, CCX_ELEMENT_CPE8R
};

/*
 * 判断二维实体类型是否为平面应变。
 * type：单元类型。返回值：平面应变返回 1，否则返回 0。
 */
int solid_test_is_plane_strain(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPE6 ||
           type == CCX_ELEMENT_CPE8 || type == CCX_ELEMENT_CPE8R;
}

/* 标准单位三角形、四边形、四面体和六面体节点坐标表。 */
const double tri_unit_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};

const double quad_unit_coords[8][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0}
};

const double tet_unit_coords[10][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.0, 0.0, 0.5}, {0.5, 0.0, 0.5}, {0.0, 0.5, 0.5}
};

const double hex_unit_coords[20][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0},
    {0.5, 0.0, 1.0}, {1.0, 0.5, 1.0}, {0.5, 1.0, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {1.0, 1.0, 0.5}, {0.0, 1.0, 0.5}
};

/* C3D6/C3D15 楔形单元节点坐标表，与单元类型节点顺序一致。 */
const double wedge6_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}
};

const double wedge15_coords[15][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.5, 0.0, 1.0}, {0.5, 0.5, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.5}, {1.0, 0.0, 0.5}, {0.0, 1.0, 0.5}
};

/* C3D20R 外推检查使用的 20 节点自然坐标表，与 HEX20 节点顺序一致。 */
const double c3d20r_node_natural[20][3] = {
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
int create_unit_geometry(CcxElementType type, double thickness,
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
int create_axisym_geometry(CcxElementType type, double radial_offset,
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
 * 用单元素自由热膨胀整体算例检查一种轴对称单元的输入、求解和结果。
 * case_name：测试输入文件名；type：轴对称单元类型。
 * 模型径向坐标为 [1,2]，轴向坐标为 [0,1]，底边固定轴向位移，升温 100。
 */
void run_axisym_thermal_case(const char *case_name,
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
 * 检查厚壁圆筒轴对称压力整体算例的位移与 Lamé 平面应力解析解。
 * case_name：输入文件名；input：输入文本；node_count：期望节点数；
 * tolerance：径向位移相对容差。
 */
void run_axisym_cylinder_case(const char *case_name,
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
 * 运行平面应力或平面应变旋转直杆整体算例并与解析解比较。
 * case_name：输入文件名；type_name：单元类型名；plane_strain：1 表示平面应变，
 * 0 表示平面应力。横向 y 位移全部约束以隔离一维轴向响应。
 */
void run_centrifugal_plane_bar(const char *case_name,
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
 * 运行轴对称旋转厚壁圆筒整体算例并与平面应变解析解比较。
 * case_name：输入文件名；input：输入文本；node_count：期望节点数；
 * tolerance：径向位移相对容差。
 */
void run_centrifugal_axisym_case(const char *case_name,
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
 * 计算矩阵与向量乘积并返回指定方程的最大绝对值。
 * matrix：n x n 矩阵；vector：长度 n 的向量；n：阶数。
 * 返回值：乘积向量的最大绝对值。
 */
double max_matrix_vector_product(const double *matrix,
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
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int parse_solid_case(const char *name, const char *text,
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
 * 读取模型节点某个坐标分量并乘以热膨胀应变 1e-3，用于温度输入位移检查。
 * model：模型；node：节点索引；axis：坐标轴 0、1、2。
 * 返回值：该节点自由热膨胀位移分量。
 */
double geometry_component(const CcxModel *model, int node, int axis)
{
    return model->nodes[node].xyz[axis] * 1.0e-3;
}

/*
 * 解析一个由材料块片段组成的完整输入，用于检查温度相关材料输入边界。
 * name：输入文件名；material_block：材料定义文本片段。
 * 返回值：解析成功返回 CCX_OK，失败返回错误码；内部释放临时模型和请求。
 */
int solid_parse_material_block(const char *name,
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
 * 解析一个带指定 *SOLID SECTION 数据行的轴对称单元输入并检查结果。
 * case_name：输入文件名；type：轴对称单元类型；data_lines：截面关键字后的
 * 数据行文本（空字符串表示省略厚度行）；expect_success：1 表示应解析成功，
 * 0 表示应明确报错。
 */
void check_axisym_section_input(const char *case_name,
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
 * 构造测试用三维实体几何：楔形使用专有坐标，其余使用标准单位几何。
 * type：单元类型；geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int create_anisotropic_test_geometry(CcxElementType type,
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
 * 用给定正交各向异性常数构造常值材料样本。
 * material：输出材料；constants：9 个正交常数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int build_orientation_probe_material(CcxMaterial *material,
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
 * 计算两个静力结果位移、转角、反力、单元积分点应力和应变、节点平均应力
 * 的最大绝对差。
 * model：模型；left、right：待比较结果。
 * 返回值：最大绝对差；结果数组缺失或长度无法确定时返回 NAN。
 */
double distribution_result_difference(const CcxModel *model,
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
 * 用给定工程常数构造常值材料样本，供工程常数实体单元测试使用。
 * material：输出材料；constants：9 个工程常数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int build_engineering_probe_material(CcxMaterial *material,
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
