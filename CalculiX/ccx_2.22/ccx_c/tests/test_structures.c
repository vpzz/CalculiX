#include "analysis.h"
#include "beam.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include "shell.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_struct_checks = 0;
static int g_struct_failures = 0;
static const char *g_struct_workdir = ".";

#define STRUCT_REQUIRE(condition, message)                                    \
    do {                                                                      \
        ++g_struct_checks;                                                    \
        if (!(condition)) {                                                   \
            ++g_struct_failures;                                              \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define STRUCT_CHECK(condition, message)                                      \
    do {                                                                      \
        ++g_struct_checks;                                                    \
        if (!(condition)) {                                                   \
            ++g_struct_failures;                                              \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 标准楔形单元、壳单元节点坐标表。 */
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
static const double tri_unit_coords[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};
static const double quad_unit_coords[8][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {1.0, 0.5, 0.0}, {0.5, 1.0, 0.0}, {0.0, 0.5, 0.0}
};

/*
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_structure_case(const char *name, const char *text,
                                CcxModel *model, CcxAnalysisSpec *spec,
                                CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_struct_workdir, name);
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
 * 初始化并运行一个完整输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_structure_case(const char *name, const char *text,
                              CcxModel *model, CcxAnalysisSpec *spec,
                              CcxStaticResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_structure_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 初始化一个各向同性线弹性测试材料。
 * material：输出材料；young：弹性模量；poisson：泊松比。
 */
static void init_test_material(CcxMaterial *material, double young,
                               double poisson)
{
    memset(material, 0, sizeof(*material));
    material->young = young;
    material->poisson = poisson;
    material->elastic_defined = 1;
}

/*
 * 检查 C3D6/C3D15 楔形单元的形状函数、积分规则、压力、体力和热载荷。
 */
static void test_wedge_modules(void)
{
    CcxElementType types[2] = {CCX_ELEMENT_C3D6, CCX_ELEMENT_C3D15};
    const double (*coord_sets[2])[3] = {wedge6_coords, wedge15_coords};
    CcxMaterial material;
    CcxError error;
    int set_index;
    int i;

    for (set_index = 0; set_index < 2; ++set_index) {
        CcxSolidGeometry geometry;
        CcxSolidShape shape;
        const CcxQuadratureRule *rule;
        int node_count = types[set_index] == CCX_ELEMENT_C3D6 ? 6 : 15;
        double load[15 * 3];
        double sum[3] = {0.0, 0.0, 0.0};
        double density = 2.0;
        double acceleration[3] = {0.0, 0.0, -10.0};
        double temperature[15];
        int status;

        ccx_error_init(&error);
        init_test_material(&material, 1000.0, 0.0);
        material.expansion = 1.0e-5;
        material.expansion_defined = 1;
        material.density = 2.0;
        material.density_defined = 1;
        status = ccx_solid_geometry_init(types[set_index],
                                         (const double (*)[3])coord_sets[set_index],
                                         node_count, 1.0, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        rule = ccx_solid_quadrature(types[set_index]);
        STRUCT_REQUIRE(rule != NULL, "楔形积分规则缺失");
        STRUCT_CHECK(rule->point_count == geometry.info->integration_point_count,
                     "楔形积分点数量与类型表不一致");
        for (i = 0; i < rule->point_count; ++i) {
            double sum_shape = 0.0;
            int node;
            int axis;
            status = ccx_solid_shape_evaluate(&geometry, &rule->points[i],
                                              &shape, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < node_count; ++node) {
                sum_shape += shape.shape[node];
            }
            STRUCT_CHECK(fabs(sum_shape - 1.0) < 1.0e-12,
                         "楔形形状函数单位分解不成立");
            for (axis = 0; axis < 3; ++axis) {
                double derivative_sum = 0.0;
                for (node = 0; node < node_count; ++node) {
                    derivative_sum += shape.derivative_global[node][axis];
                }
                STRUCT_CHECK(fabs(derivative_sum) < 1.0e-10,
                             "楔形形状函数导数零和不成立");
            }
            STRUCT_CHECK(shape.jacobian_det > 0.0, "楔形雅可比行列式应为正");
        }
        memset(load, 0, sizeof(load));
        status = ccx_solid_pressure_load(&geometry, 2, 100.0, load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < node_count; ++i) {
            sum[0] += load[i * 3];
            sum[1] += load[i * 3 + 1];
            sum[2] += load[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(sum[0]) < 1.0e-10 && fabs(sum[1]) < 1.0e-10 &&
                         fabs(sum[2] + 50.0) < 1.0e-10,
                     "楔形顶面压力合力应等于压力乘面积");
        memset(load, 0, sizeof(load));
        status = ccx_solid_body_load(&geometry, density, acceleration, load,
                                     &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        sum[0] = sum[1] = sum[2] = 0.0;
        for (i = 0; i < node_count; ++i) {
            sum[0] += load[i * 3];
            sum[1] += load[i * 3 + 1];
            sum[2] += load[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(sum[0]) < 1.0e-10 && fabs(sum[1]) < 1.0e-10 &&
                         fabs(sum[2] + 10.0) < 1.0e-10,
                     "楔形重力合力应等于密度乘体积乘加速度");
        for (i = 0; i < node_count; ++i) {
            temperature[i] = 100.0;
        }
        memset(load, 0, sizeof(load));
        status = ccx_solid_thermal_load(&geometry, &material, temperature,
                                        load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        sum[0] = sum[1] = sum[2] = 0.0;
        for (i = 0; i < node_count; ++i) {
            sum[0] += load[i * 3];
            sum[1] += load[i * 3 + 1];
            sum[2] += load[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(sum[0]) < 1.0e-8 && fabs(sum[1]) < 1.0e-8 &&
                         fabs(sum[2]) < 1.0e-8,
                     "楔形常热应变等效载荷合力应为零");
        memset(load, 0, sizeof(load));
        status = ccx_solid_centrifugal_load(
            &geometry, density, 3.0, (const double[3]){0.0, 0.0, 0.0},
            (const double[3]){0.0, 0.0, 1.0}, load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        sum[0] = sum[1] = sum[2] = 0.0;
        for (i = 0; i < node_count; ++i) {
            sum[0] += load[i * 3];
            sum[1] += load[i * 3 + 1];
            sum[2] += load[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(sum[0] - 1.0) < 1.0e-10 &&
                         fabs(sum[1] - 1.0) < 1.0e-10 &&
                         fabs(sum[2]) < 1.0e-10,
                     "楔形离心体力合力应等于密度乘 ω² 乘体积分");
    }
}

/*
 * 检查 B31/B32 梁单元刚度对称性和刚体平移、转动零内力性质。
 */
static void test_beam_modules(void)
{
    CcxElementType types[2] = {CCX_ELEMENT_B31, CCX_ELEMENT_B32};
    int set_index;
    CcxError error;
    CcxMaterial material;
    CcxSection section;

    init_test_material(&material, 1000.0, 0.3);
    memset(&section, 0, sizeof(section));
    section.kind = CCX_SECTION_BEAM;
    section.beam_shape = 1;
    section.beam_dim1 = 0.1;
    section.beam_dim2 = 0.2;
    section.beam_axis[0] = 1.0;
    section.beam_axis[1] = 0.0;
    section.beam_axis[2] = 0.0;
    section.area = 0.02;
    for (set_index = 0; set_index < 2; ++set_index) {
        double coords[3][3] = {
            {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {0.0, 0.0, 2.0}
        };
        CcxBeamGeometry geometry;
        int node_count = types[set_index] == CCX_ELEMENT_B31 ? 2 : 3;
        int dof_count = node_count * 6;
        double *stiffness;
        double displacement[18];
        double product;
        double maximum = 0.0;
        double translation[3] = {0.1, -0.2, 0.3};
        double rotation[3] = {0.05, -0.07, 0.09};
        int i;
        int j;
        int node;
        int axis;
        int status;

        ccx_error_init(&error);
        status = ccx_beam_geometry(types[set_index],
                                   (const double (*)[3])coords, node_count,
                                   section.beam_axis, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(geometry.length - (node_count == 2 ? 1.0 : 2.0)) <
                         1.0e-12,
                     "梁长度计算错误");
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        STRUCT_REQUIRE(stiffness != NULL, "分配梁刚度失败");
        status = ccx_beam_stiffness(types[set_index], &geometry, &section,
                                    &material, stiffness, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                STRUCT_CHECK(fabs(stiffness[i * dof_count + j] -
                                  stiffness[j * dof_count + i]) < 1.0e-9,
                             "梁刚度矩阵应保持对称");
            }
        }
        for (node = 0; node < node_count; ++node) {
            double point[3] = {coords[node][0], coords[node][1], coords[node][2]};
            displacement[node * 6 + 0] =
                translation[0] + rotation[1] * point[2] -
                rotation[2] * point[1];
            displacement[node * 6 + 1] =
                translation[1] + rotation[2] * point[0] -
                rotation[0] * point[2];
            displacement[node * 6 + 2] =
                translation[2] + rotation[0] * point[1] -
                rotation[1] * point[0];
            for (axis = 0; axis < 3; ++axis) {
                displacement[node * 6 + 3 + axis] = rotation[axis];
            }
        }
        for (i = 0; i < dof_count; ++i) {
            product = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product += stiffness[i * dof_count + j] * displacement[j];
            }
            if (fabs(product) > maximum) {
                maximum = fabs(product);
            }
        }
        STRUCT_CHECK(maximum < 1.0e-8, "梁刚体运动应产生零节点内力");
        free(stiffness);
    }
}

/*
 * 检查全部壳单元类型的刚度对称性、刚体运动零内力和常膜应变合力。
 */
static void test_shell_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    int type_index;
    CcxError error;
    CcxMaterial material;

    init_test_material(&material, 1000.0, 0.0);
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        CcxShellGeometry geometry;
        const double (*source)[3];
        double coords[8][3];
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        double *stiffness;
        double displacement[48];
        double product;
        double maximum = 0.0;
        double energy;
        double expected_energy;
        double area;
        double translation[3] = {0.1, -0.2, 0.3};
        double rotation[3] = {0.05, -0.07, 0.09};
        int i;
        int j;
        int node;
        int status;

        ccx_error_init(&error);
        source = (info->family == CCX_SHAPE_TRI3 ||
                  info->family == CCX_SHAPE_TRI6) ? tri_unit_coords
                                                   : quad_unit_coords;
        area = (info->family == CCX_SHAPE_TRI3 ||
                info->family == CCX_SHAPE_TRI6) ? 0.5 : 1.0;
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = source[i][0];
            coords[i][1] = source[i][1];
            coords[i][2] = source[i][2];
        }
        status = ccx_shell_geometry_init(type,
                                         (const double (*)[3])coords,
                                         node_count, 0.1, &geometry,
                                         &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        stiffness = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                     sizeof(*stiffness));
        STRUCT_REQUIRE(stiffness != NULL, "分配壳刚度失败");
        status = ccx_shell_stiffness(&geometry, &material, stiffness, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                STRUCT_CHECK(fabs(stiffness[i * dof_count + j] -
                                  stiffness[j * dof_count + i]) < 1.0e-9,
                             "壳刚度矩阵应保持对称");
            }
        }
        for (node = 0; node < node_count; ++node) {
            double point[3] = {coords[node][0], coords[node][1], coords[node][2]};
            displacement[node * 6 + 0] =
                translation[0] + rotation[1] * point[2] -
                rotation[2] * point[1];
            displacement[node * 6 + 1] =
                translation[1] + rotation[2] * point[0] -
                rotation[0] * point[2];
            displacement[node * 6 + 2] =
                translation[2] + rotation[0] * point[1] -
                rotation[1] * point[0];
            displacement[node * 6 + 3] = rotation[0];
            displacement[node * 6 + 4] = rotation[1];
            displacement[node * 6 + 5] = rotation[2];
        }
        for (i = 0; i < dof_count; ++i) {
            product = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product += stiffness[i * dof_count + j] * displacement[j];
            }
            if (fabs(product) > maximum) {
                maximum = fabs(product);
            }
        }
        STRUCT_CHECK(maximum < 1.0e-8, "壳刚体运动应产生零节点内力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < node_count; ++node) {
            displacement[node * 6 + 0] = 0.001 * coords[node][0];
        }
        energy = 0.0;
        for (i = 0; i < dof_count; ++i) {
            product = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product += stiffness[i * dof_count + j] * displacement[j];
            }
            energy += 0.5 * displacement[i] * product;
        }
        expected_energy = 0.5 * 1000.0 * 0.001 * 0.001 * 0.1 * area;
        STRUCT_CHECK(fabs(energy - expected_energy) < 1.0e-12,
                     "壳常膜应变应变能应与解析值一致");
        free(stiffness);
    }
}

/*
 * 检查 B31 轴向、弯曲、扭转以及 B32 弯曲整体求解结果。
 */
static void test_beam_solver(void)
{
    static const char *const b31_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n0.1,0.05\n0.,0.,-1.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const b31_bend =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const b31_torsion =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=CIRC\n0.1,0.1\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n2,1,3\n2,4,5\n*STEP\n*STATIC\n*CLOAD\n2,6,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const b32_bend =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n3,0,0,2\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n0.1,0.2\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n3,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const b31_distributed =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*DLOAD\n1,P1,2.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double inertia;
    double shear_modulus;
    double shear_area;
    double expected;
    double reaction_sum = 0.0;
    int i;
    int status;

    status = run_structure_case("s3_b31_axial.inp", b31_axial, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.2) < 1.0e-10,
                 "B31 轴向位移应为 PL/(EA)");
    STRUCT_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8,
                 "B31 轴向固定端反力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_b31_bend.inp", b31_bend, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    inertia = 0.05 * 0.1 * 0.1 * 0.1 / 12.0;
    shear_modulus = 1000.0 / (2.0 * 1.3);
    shear_area = (5.0 / 6.0) * 0.1 * 0.05;
    expected = 1.0 / (3.0 * 1000.0 * inertia) +
               1.0 / (shear_modulus * shear_area);
    STRUCT_CHECK(fabs(result.displacements[3] - expected) <
                     1.0e-8 * expected,
                 "B31 悬臂弯曲位移应等于 Timoshenko 解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_b31_torsion.inp", b31_torsion, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 1.0 / (400.0 * 3.14159265358979323846 * 0.1 * 0.1 * 0.1 * 0.1 /
                      32.0);
    STRUCT_CHECK(fabs(result.rotations[1 * 3 + 2] - expected) <
                     1.0e-7 * expected,
                 "B31 圆截面扭转角应为 TL/(GJ)");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_b32_bend.inp", b32_bend, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 8.0 / (3.0 * 210000.0 * (0.2 * 0.1 * 0.1 * 0.1 / 12.0));
    STRUCT_CHECK(fabs(result.displacements[6] - expected) <
                     0.01 * expected,
                 "B32 悬臂弯曲位移应接近 Euler 梁解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_b31_distributed.inp", b31_distributed,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum + 2.0) < 1.0e-8,
                 "梁分布载荷总反力应与总载荷平衡");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "梁分布载荷自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 SPRINGA、SPRING1、SPRING2 和阻尼器静态行为。
 */
static void test_connection_solver(void)
{
    static const char *const spring_a =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n*SPRING,ELSET=EALL\n10.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*NODE PRINT,NSET=NALL\nU\n"
        "*END STEP\n";
    static const char *const spring_one =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n2,2,3\n*SPRING,ELSET=EALL\n1\n10.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*NODE PRINT,NSET=NALL\nU\n"
        "*END STEP\n";
    static const char *const spring_two =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n*SPRING,ELSET=EALL\n1,1\n10.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*NODE PRINT,NSET=NALL\nU\n"
        "*END STEP\n";
    static const char *const dashpot =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n2,1,2\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n*SPRING,ELSET=ES\n10.\n"
        "*DASHPOT,ELSET=ED\n0.5\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    const char *inputs[4] = {spring_a, spring_one, spring_two, dashpot};
    const char *names[4] = {"s3_spring_a.inp", "s3_spring_one.inp",
                            "s3_spring_two.inp", "s3_dashpot.inp"};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 4; ++i) {
        status = run_structure_case(names[i], inputs[i], &model, &spec,
                                    &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[3] - 0.1) < 1.0e-12,
                     "连接单元位移应为 F/k");
        STRUCT_CHECK(result.free_dof_count == 1,
                     "连接单元模型应只有一个自由方程");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查多点约束方程消元和运动耦合刚体关系。
 */
static void test_constraints_solver(void)
{
    static const char *const equation =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n3,2,3\n*STEP\n*STATIC\n*CLOAD\n2,1,5.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const coupling =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,1,0.5,0.5\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=SLEFT,TYPE=ELEMENT\n1,S6\n"
        "*SURFACE,NAME=SRIGHT,TYPE=ELEMENT\n1,S4\n"
        "*BOUNDARY\nLEFT,1,3\n"
        "*COUPLING,REF NODE=9,SURFACE=SRIGHT,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,3\n*STEP\n*STATIC\n*CLOAD\n9,3,-10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double theta[3];
    int surface_nodes[4] = {1, 2, 5, 6};
    int i;
    int axis;
    int status;

    status = run_structure_case("s3_equation.inp", equation, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 1,
                 "多点约束消元后应只剩一个自由方程");
    STRUCT_CHECK(fabs(result.displacements[3] - 0.05) < 1.0e-12 &&
                     fabs(result.displacements[6] - 0.05) < 1.0e-12,
                 "多点约束应使依赖自由度与主自由度相等");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_coupling.inp", coupling, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (axis = 0; axis < 3; ++axis) {
        theta[axis] = result.rotations[8 * 3 + axis];
    }
    for (i = 0; i < 4; ++i) {
        int node = surface_nodes[i];
        double r[3];
        double expected[3];
        for (axis = 0; axis < 3; ++axis) {
            r[axis] = model.nodes[node].xyz[axis] - model.nodes[8].xyz[axis];
        }
        expected[0] = result.displacements[8 * 3 + 0] +
                      theta[1] * r[2] - theta[2] * r[1];
        expected[1] = result.displacements[8 * 3 + 1] +
                      theta[2] * r[0] - theta[0] * r[2];
        expected[2] = result.displacements[8 * 3 + 2] +
                      theta[0] * r[1] - theta[1] * r[0];
        for (axis = 0; axis < 3; ++axis) {
            STRUCT_CHECK(fabs(result.displacements[node * 3 + axis] -
                              expected[axis]) < 1.0e-12,
                         "运动耦合表面节点应满足刚体运动关系");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查壳膜拉伸、壳压力反力和壳弯曲旧程序基线。
 */
static void test_shell_solver(void)
{
    static const char *const membrane =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const pressure =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n1,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const bending =
        "*NODE,NSET=NALL\n"
        "1,0.0,0.0,0\n"
        "2,0.0,0.5,0\n"
        "3,0.0,1.0,0\n"
        "4,1.0,0.0,0\n"
        "5,1.0,0.5,0\n"
        "6,1.0,1.0,0\n"
        "7,2.0,0.0,0\n"
        "8,2.0,0.5,0\n"
        "9,2.0,1.0,0\n"
        "10,3.0,0.0,0\n"
        "11,3.0,0.5,0\n"
        "12,3.0,1.0,0\n"
        "13,4.0,0.0,0\n"
        "14,4.0,0.5,0\n"
        "15,4.0,1.0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n"
        "1,1,4,5,2\n"
        "2,2,5,6,3\n"
        "3,4,7,8,5\n"
        "4,5,8,9,6\n"
        "5,7,10,11,8\n"
        "6,8,11,12,9\n"
        "7,10,13,14,11\n"
        "8,11,14,15,12\n"
        "*NSET,NSET=LEFT\n"
        "1,2,3\n"
        "*NSET,NSET=LOAD\n"
        "13,14,15\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n"
        "1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n"
        "0.1\n"
        "*BOUNDARY\n"
        "LEFT,1,6\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "13,3,0.333333333333\n"
        "14,3,0.333333333333\n"
        "15,3,0.333333333333\n"
        "*NODE PRINT,NSET=NALL\n"
        "U,RF\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    int i;
    int status;

    status = run_structure_case("s3_shell_membrane.inp", membrane, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.1) < 1.0e-10 &&
                     fabs(result.displacements[6] - 0.1) < 1.0e-10,
                 "壳膜拉伸位移应为 FL/(EAt)");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_pressure.inp", pressure, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 1.0) < 1.0e-9,
                 "壳压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_bending.inp", bending, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[14 * 3 + 2] - 239.3256) <
                     0.05 * 239.3256,
                 "壳悬臂弯曲端部位移应在旧程序基线的 5% 内");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查楔形压力求解以及阶段3错误输入的显式拒绝。
 */
static void test_wedge_solver_and_errors(void)
{
    static const char *const wedge15 =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n5,1,0,1\n6,0,1,1\n"
        "7,0.5,0,0\n8,0.5,0.5,0\n9,0,0.5,0\n"
        "10,0.5,0,1\n11,0.5,0.5,1\n12,0,0.5,1\n"
        "13,0,0,0.5\n14,1,0,0.5\n15,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D15,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nNALL,1,2\n1,3,3\n2,3,3\n3,3,3\n7,3,3\n8,3,3\n9,3,3\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,200.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const bad_section =
        "*NODE\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE\n0.1,0.2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_coupling =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=S1,TYPE=ELEMENT\n1,S4\n"
        "*COUPLING,REF NODE=1,SURFACE=S1,CONSTRAINT NAME=C1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonplanar =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0.1\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_spring =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const beam_temperature =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*END STEP\n";
    static const char *const nonzero_boundary =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP\n*STATIC\n*BOUNDARY\n1,1,1,0.5\n1,2,3\n2,2,3\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    status = run_structure_case("s3_wedge15_pressure.inp", wedge15, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 15; ++i) {
        double expected = 0.0;
        if ((i >= 3 && i <= 5) || (i >= 9 && i <= 11)) {
            expected = -0.2;
        } else if (i >= 12) {
            expected = -0.1;
        }
        STRUCT_CHECK(fabs(result.displacements[i * 3 + 2] - expected) <
                         1.0e-10,
                     "C3D15 均布压力位移场错误");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_section.inp", bad_section, &model,
                                &spec, &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "壁厚") != NULL,
                 "非法 PIPE 梁截面尺寸应被显式拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_coupling.inp", bad_coupling, &model,
                                &spec, &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "KINEMATIC") != NULL,
                 "缺少 *KINEMATIC 的耦合应被拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_nonplanar.inp", nonplanar, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "平面壳") != NULL,
                 "非平面壳应被显式拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_missing_spring.inp", missing_spring,
                                &model, &spec, &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "SPRING") != NULL,
                 "缺少 *SPRING 定义应被拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam_temperature.inp", beam_temperature,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - 0.001) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "梁温度载荷应产生自由热膨胀位移且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_nonzero_boundary.inp", nonzero_boundary,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[0] - 0.5) < 1.0e-10 &&
                     fabs(result.displacements[3] - 0.5) < 1.0e-10,
                 "非零指定位移应带动自由节点并求解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 PIPE/BOX 梁截面以及 B31R/B32R 单元别名。
 */
static void test_beam_section_extended(void)
{
    static const char *const pipe_b31 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1.e7,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE\n"
        "0.11,0.01\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const pipe_b31r =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31R,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1.e7,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE\n"
        "0.11,0.01\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const pipe_b32r =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32R,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1.e7,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE\n"
        "0.11,0.01\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n3,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const box_b31 =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1.e7,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=BOX\n"
        "0.2,0.1,0.01,0.02,0.015,0.008\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const box_bad =
        "*NODE\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1.e7,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=BOX\n"
        "0.2,0.1,0.1,0.02,0.15,0.008\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double young = 1.0e7;
    double shear_modulus = young / (2.0 * 1.3);
    double pipe_outer = 0.11;
    double pipe_inner = 0.10;
    double pipe_area = pi * (pipe_outer * pipe_outer -
                             pipe_inner * pipe_inner);
    double pipe_inertia = pi *
                          (pow(pipe_outer, 4.0) - pow(pipe_inner, 4.0)) / 4.0;
    double expected_pipe = 1.0 / (3.0 * young * pipe_inertia) +
                           1.0 / (shear_modulus * 0.5 * pipe_area);
    double a = 0.2;
    double b = 0.1;
    double t1 = 0.01;
    double t2 = 0.02;
    double t3 = 0.015;
    double t4 = 0.008;
    double inner_a = a - t1 - t3;
    double inner_b = b - t2 - t4;
    double box_area = a * b - inner_a * inner_b;
    double box_inertia2 = b * a * a * a / 12.0 -
                          inner_b * inner_a * inner_a * inner_a / 12.0;
    double expected_box = 1.0 / (3.0 * young * box_inertia2) +
                          1.0 / (shear_modulus * 0.5 * box_area);
    int status;

    status = run_structure_case("s3_pipe_b31.inp", pipe_b31, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - expected_pipe) <
                     1.0e-8 * expected_pipe,
                 "PIPE 截面 B31 弯曲位移应等于 Timoshenko 解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_pipe_b31r.inp", pipe_b31r, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - expected_pipe) <
                     1.0e-8 * expected_pipe,
                 "B31R 别名应与 B31 给出一致的 PIPE 梁位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_pipe_b32r.inp", pipe_b32r, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[6] - expected_pipe) <
                     1.0e-8 * expected_pipe,
                 "B32R 别名应与 PIPE 梁解析解一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_box_b31.inp", box_b31, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - expected_box) <
                     1.0e-8 * expected_box,
                 "BOX 截面 B31 弯曲位移应等于薄壁截面 Timoshenko 解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_box_bad.inp", box_bad, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "壁厚") != NULL,
                 "退化的 BOX 截面壁厚应被显式拒绝");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试桁架、梁和壳在均匀温度变化下的自由热膨胀解析解。
 */
static void test_thermal_extended(void)
{
    static const char *const truss_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam31_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam32_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n3,0,0,1\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n*STEP\n*STATIC\n"
        "*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const shell_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain = 1.0e-5 * 100.0;
    int status;
    int i;

    status = run_structure_case("s3_truss_thermal.inp", truss_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "桁架自由热膨胀位移应等于 alpha*T*L 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam31_thermal.inp", beam31_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "B31 轴向自由热膨胀位移应等于 alpha*T*L 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam32_thermal.inp", beam32_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[8] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[5] -
                          0.5 * thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "B32 自由热膨胀位移应为线性分布且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_thermal.inp", shell_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[0]) < 1.0e-12 &&
                     fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[6] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[7] - thermal_strain) < 1.0e-12 &&
                     fabs(result.displacements[10] - thermal_strain) < 1.0e-12,
                 "S4 壳自由热膨胀位移应为均匀面内膨胀");
    for (i = 0; i < 4 * 6; ++i) {
        STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-10,
                     "S4 壳自由热膨胀应力应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查桁架、梁和壳在线性静力中的温度相关材料参数和 *HEADING/GENERATE 输入。
 */
static void test_temperature_dependent_structures(void)
{
    static const char *const truss_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const truss_load_initial_temperature =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const beam_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const beam_load_initial_temperature =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "1.,1.\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,3,1.\n*END STEP\n";
    static const char *const shell_membrane =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.,0.\n500.,0.,100.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n*END STEP\n";
    static const char *const shell_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*EXPANSION,ZERO=0.\n1.e-5,0.\n2.e-5,100.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n";
    static const char *const heading_generate =
        "*HEADING\nTemperature material and set generate check\n"
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=FIX,GENERATE\n1,1\n"
        "*ELSET,ELSET=RODS,GENERATE\n1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=RODS,MATERIAL=EL\n1.\n"
        "*BOUNDARY\nFIX,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n*END STEP\n";
    static const char *const bad_generate_range =
        "*NODE\n1,0,0,0\n*NSET,NSET=A,GENERATE\n2,1\n*END STEP\n";
    static const char *const bad_generate_step =
        "*NODE\n1,0,0,0\n*ELSET,ELSET=A,GENERATE\n1,2,0\n*END STEP\n";
    static const char *const bad_heading_after_step =
        "*NODE\n1,0,0,0\n*STEP\n*HEADING\nTitle\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double thermal_strain = 2.0e-5 * 100.0;
    int status;

    status = run_structure_case("s3_truss_temp_thermal.inp", truss_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "桁架温度相关自由热膨胀位移或应力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_truss_temp_load.inp",
                                truss_load_initial_temperature, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0 / 500.0) < 1.0e-12,
                 "桁架初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam_temp_thermal.inp", beam_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - thermal_strain) < 1.0e-12 &&
                     fabs(result.element_stress[0]) < 1.0e-10,
                 "梁温度相关自由热膨胀位移或应力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_beam_temp_load.inp",
                                beam_load_initial_temperature, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[5] - 1.0 / 500.0) < 1.0e-12,
                 "梁初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_temp_membrane.inp", shell_membrane,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.2) < 1.0e-10 &&
                     fabs(result.displacements[6] - 0.2) < 1.0e-10,
                 "壳初始温度处弹性模量应取 E(100)=500");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_shell_temp_thermal.inp", shell_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[0]) < 1.0e-12 &&
                     fabs(result.displacements[3] - thermal_strain) <
                         1.0e-12 &&
                     fabs(result.displacements[7] - thermal_strain) <
                         1.0e-12,
                 "壳温度相关自由热膨胀位移错误");
    {
        int i;
        for (i = 0; i < 4 * 6; ++i) {
            STRUCT_CHECK(fabs(result.element_stress[i]) < 1.0e-10,
                         "壳温度相关自由热膨胀应力应接近零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_heading_generate.inp", heading_generate,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.element_set_count == 2 &&
                     model.node_set_count == 2 &&
                     fabs(result.displacements[6] - 0.002) < 1.0e-11,
                 "*HEADING 与 NSET/ELSET GENERATE 输入结果错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_generate_range.inp",
                                bad_generate_range, &model, &spec, &result,
                                &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "GENERATE") != NULL,
                 "非法 GENERATE 范围应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_generate_step.inp",
                                bad_generate_step, &model, &spec, &result,
                                &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "GENERATE") != NULL,
                 "零增量 GENERATE 应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("s3_bad_heading_step.inp",
                                bad_heading_after_step, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "HEADING") != NULL,
                 "*HEADING 位于 *STEP 之后应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查桁架、梁和壳离心体力模块合力以及整体旋转杆解析/平衡算例。
 */
static void test_centrifugal_structures(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.5\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const b31_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.2\n0.,0.,-1.\n*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    static const char *const b32_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.2\n0.,0.,-1.\n*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const shell_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,0.5,0\n3,0.5,0,0\n4,0.5,0.5,0\n"
        "5,1,0,0\n6,1,0.5,0\n7,1.5,0,0\n8,1.5,0.5,0\n"
        "9,2,0,0\n10,2,0.5,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n"
        "1,1,3,4,2\n2,3,5,6,4\n3,5,7,8,6\n4,7,9,10,8\n"
        "*NSET,NSET=X0\n1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,2,2\nNALL,3,6\nX0,1,1\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial material;
    CcxSection section;
    CcxTrussGeometry truss_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxElementType shell_types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    double truss_coords[2][3] = {{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}};
    double beam_coords[3][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}
    };
    double load[CCX_MAX_ELEMENT_DOFS];
    double sum[3];
    double reaction_sum;
    double torque;
    int i;
    int type_index;
    int status;

    ccx_error_init(&error);
    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    memset(&section, 0, sizeof(section));
    section.kind = CCX_SECTION_BEAM;
    section.beam_shape = 1;
    section.beam_dim1 = 0.1;
    section.beam_dim2 = 0.2;
    section.area = 0.02;
    section.beam_axis[0] = 0.0;
    section.beam_axis[1] = 0.0;
    section.beam_axis[2] = -1.0;
    status = ccx_truss_geometry(truss_coords[0], truss_coords[1],
                                &truss_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_truss_centrifugal_load(
        (const double (*)[3])truss_coords, &truss_geometry, &material, 0.5,
        3.0, (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(load[0] - 2.0) < 1.0e-10 &&
                     fabs(load[3] - 4.0) < 1.0e-10,
                 "桁架离心体力一致节点力应等于形函数积分值");
    STRUCT_CHECK(fabs(load[1]) < 1.0e-10 && fabs(load[2]) < 1.0e-10 &&
                     fabs(load[4]) < 1.0e-10 &&
                     fabs(load[5]) < 1.0e-10,
                 "桁架轴向离心载荷不应产生横向节点力");

    memset(&beam_geometry, 0, sizeof(beam_geometry));
    status = ccx_beam_geometry(CCX_ELEMENT_B31, (const double (*)[3])beam_coords,
                               2, section.beam_axis, &beam_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_beam_centrifugal_load(
        CCX_ELEMENT_B31, &beam_geometry, &section,
        (const double (*)[3])beam_coords, 2.0, 3.0,
        (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 2 * 6; ++i) {
        if (i % 6 < 3) {
            sum[i % 6] += load[i];
        }
    }
    STRUCT_CHECK(fabs(sum[0] - 0.06) < 1.0e-10 &&
                     fabs(sum[1]) < 1.0e-10 &&
                     fabs(sum[2]) < 1.0e-10,
                 "B31 离心体力合力应等于密度乘面积乘 ω² 乘轴线积分");
    memset(&beam_geometry, 0, sizeof(beam_geometry));
    status = ccx_beam_geometry(CCX_ELEMENT_B32, (const double (*)[3])beam_coords,
                               3, section.beam_axis, &beam_geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(load, 0, sizeof(load));
    status = ccx_beam_centrifugal_load(
        CCX_ELEMENT_B32, &beam_geometry, &section,
        (const double (*)[3])beam_coords, 2.0, 3.0,
        (const double[3]){0.0, 0.0, 0.0},
        (const double[3]){0.0, 0.0, 1.0}, load, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    sum[0] = sum[1] = sum[2] = 0.0;
    for (i = 0; i < 3 * 6; ++i) {
        if (i % 6 < 3) {
            sum[i % 6] += load[i];
        }
    }
    STRUCT_CHECK(fabs(sum[0] - 0.24) < 1.0e-10 &&
                     fabs(sum[1]) < 1.0e-10 &&
                     fabs(sum[2]) < 1.0e-10,
                 "B32 离心体力合力应等于密度乘面积乘 ω² 乘轴线积分");

    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = shell_types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3] =
            (info->family == CCX_SHAPE_TRI3 ||
             info->family == CCX_SHAPE_TRI6)
                ? tri_unit_coords
                : quad_unit_coords;
        double area = (info->family == CCX_SHAPE_TRI3 ||
                       info->family == CCX_SHAPE_TRI6)
                          ? 0.5
                          : 1.0;
        double centroid = (info->family == CCX_SHAPE_TRI3 ||
                           info->family == CCX_SHAPE_TRI6)
                              ? 1.0 / 3.0
                              : 0.5;

        status = ccx_shell_geometry_init(type,
                                         (const double (*)[3])source,
                                         info->node_count, 0.1,
                                         &shell_geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        memset(load, 0, sizeof(load));
        status = ccx_shell_centrifugal_load(
            &shell_geometry, 2.0, 3.0,
            (const double[3]){0.0, 0.0, 0.0},
            (const double[3]){0.0, 0.0, 1.0}, load, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        sum[0] = sum[1] = sum[2] = 0.0;
        torque = 0.0;
        for (i = 0; i < info->node_count; ++i) {
            sum[0] += load[i * 6];
            sum[1] += load[i * 6 + 1];
            sum[2] += load[i * 6 + 2];
            torque += source[i][0] * load[i * 6 + 1] -
                      source[i][1] * load[i * 6];
        }
        STRUCT_CHECK(fabs(sum[0] - 2.0 * 0.1 * 3.0 * area * centroid) <
                         1.0e-10 &&
                         fabs(sum[1] - 2.0 * 0.1 * 3.0 * area * centroid) <
                             1.0e-10 &&
                         fabs(sum[2]) < 1.0e-10,
                     "壳离心体力合力应等于密度乘厚度乘 ω² 乘面积分");
        STRUCT_CHECK(fabs(torque) < 1.0e-10,
                     "壳径向离心体力应产生零绕轴力矩");
    }

    status = run_structure_case("centrif_truss_bar.inp", truss_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.016) < 1.0e-10 &&
                     fabs(result.displacements[4]) < 1.0e-12 &&
                     fabs(result.displacements[5]) < 1.0e-12,
                 "旋转桁架端部位移应为 ρω²L³/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 6.0) < 1.0e-8,
                 "旋转桁架固定端总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转桁架自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_b31_bar.inp", b31_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 0.016) < 1.0e-10,
                 "旋转 B31 悬臂梁端部轴向位移应为 ρω²L³/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.24) < 1.0e-8,
                 "旋转 B31 悬臂梁固定端总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 B31 悬臂梁自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_b32_bar.inp", b32_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.24) < 1.0e-6,
                 "旋转 B32 悬臂梁固定端总反力应与体力合力平衡");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 B32 悬臂梁自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("centrif_s4_strip.inp", shell_input, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[8 * 3] - 0.01456) < 1.0e-9,
                 "旋转 S4 条带端部膜位移应为 ρω²L³(1-ν²)/(3E)");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 0.6) < 1.0e-8,
                 "旋转 S4 条带固定边总反力应等于体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "旋转 S4 条带自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段3结构单元和整体算例测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_struct_workdir = argv[1];
    }
    test_wedge_modules();
    test_beam_modules();
    test_shell_modules();
    test_beam_solver();
    test_connection_solver();
    test_constraints_solver();
    test_shell_solver();
    test_wedge_solver_and_errors();
    test_beam_section_extended();
    test_thermal_extended();
    test_temperature_dependent_structures();
    test_centrifugal_structures();
    if (g_struct_failures == 0) {
        printf("结构单元测试通过：%d 项检查\n", g_struct_checks);
    } else {
        printf("结构单元测试失败：%d/%d 项检查未通过\n",
               g_struct_failures, g_struct_checks);
    }
    return g_struct_failures == 0 ? 0 : 1;
}
