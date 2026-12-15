#include "analysis.h"
#include "beam.h"
#include "beam_section.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include "shell.h"

#include <math.h>
#include <stdarg.h>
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
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足返回 0。
 */
static int struct_append(char *buffer, size_t size, size_t *used,
                         const char *format, ...)
{
    va_list args;
    int written;

    if (*used >= size) {
        return 0;
    }
    va_start(args, format);
    written = vsnprintf(buffer + *used, size - *used, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= size - *used) {
        return 0;
    }
    *used += (size_t)written;
    return 1;
}

/*
 * 生成沿 x 方向厚度线性变化的 S4 壳条带输入前缀。
 * buffer、size、used：输出文本缓冲区及其大小和已用长度；elements：沿 x 的
 * 单元数；length、width：条带长度和宽度；t0、t1：两端节点厚度；nominal：
 * 截面名义厚度；offset：壳截面偏移分数；use_nodal：非零表示使用
 * *NODAL THICKNESS；young、poisson：弹性常数；density：正数时写入 *DENSITY；
 * expansion：正数时写入 *EXPANSION。
 * 节点编号为每截面 1 底、2 顶；返回成功 1，空间不足返回 0。
 */
static int build_shell_strip_offset(char *buffer, size_t size, size_t *used,
                                    int elements, double length, double width,
                                    double t0, double t1, double nominal,
                                    double offset, int use_nodal, double young,
                                    double poisson, double density,
                                    double expansion)
{
    int i;

    if (!struct_append(buffer, size, used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i <= elements; ++i) {
        double x = length * (double)i / (double)elements;
        if (!struct_append(buffer, size, used,
                           "%d,%.17g,0,0\n%d,%.17g,%.17g,0\n",
                           2 * i + 1, x, 2 * i + 2, x, width)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < elements; ++i) {
        if (!struct_append(buffer, size, used, "%d,%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 3, 2 * i + 4, 2 * i + 2)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*NSET,NSET=LEFT\n1,2\n*NSET,NSET=RIGHT\n%d,%d\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n%.17g,%.17g\n",
                       2 * elements + 1, 2 * elements + 2, young, poisson)) {
        return 0;
    }
    if (density > 0.0 &&
        !struct_append(buffer, size, used, "*DENSITY\n%.17g\n", density)) {
        return 0;
    }
    if (expansion > 0.0 &&
        !struct_append(buffer, size, used, "*EXPANSION\n%.17g\n",
                       expansion)) {
        return 0;
    }
    if (use_nodal) {
        if (!struct_append(buffer, size, used,
                           "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,"
                           "OFFSET=%.17g,NODAL THICKNESS\n%.17g\n"
                           "*NODAL THICKNESS\n", offset, nominal)) {
            return 0;
        }
        for (i = 0; i <= elements; ++i) {
            double x = length * (double)i / (double)elements;
            double thickness = t0 + (t1 - t0) * x / length;
            if (!struct_append(buffer, size, used, "%d,%.17g\n",
                               2 * i + 1, thickness) ||
                !struct_append(buffer, size, used, "%d,%.17g\n",
                               2 * i + 2, thickness)) {
                return 0;
            }
        }
    } else if (!struct_append(buffer, size, used,
                              "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,"
                              "OFFSET=%.17g\n%.17g\n", offset, nominal)) {
        return 0;
    }
    return 1;
}

/*
 * 生成零偏移的沿 x 方向变厚度 S4 壳条带输入前缀，参数含义与
 * build_shell_strip_offset 相同但省略偏移参数。
 */
static int build_shell_strip(char *buffer, size_t size, size_t *used,
                             int elements, double length, double width,
                             double t0, double t1, double nominal,
                             int use_nodal, double young, double poisson,
                             double density, double expansion)
{
    return build_shell_strip_offset(buffer, size, used, elements, length,
                                    width, t0, t1, nominal, 0.0, use_nodal,
                                    young, poisson, density, expansion);
}

/*
 * 返回两个同长度数组的最大绝对差。
 * first、second：数组；count：元素数量。返回值：最大绝对差。
 */
static double max_array_difference(const double *first, const double *second,
                                   int count)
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
 * 计算给定壳几何和材料在位移向量下的应变能 0.5*u^T*K*u。
 * geometry、material：壳几何和材料；displacement：自由度位移；
 * energy：输出应变能；error：错误对象。返回值：成功返回 CCX_OK。
 */
static int shell_quadratic_energy(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *displacement, double *energy,
                                  CcxError *error)
{
    int dof_count = geometry->node_count * 6;
    double *stiffness = (double *)calloc(
        (size_t)dof_count * (size_t)dof_count, sizeof(*stiffness));
    double value = 0.0;
    int status;
    int i;
    int j;

    if (stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配壳测试刚度失败");
        return error->code;
    }
    status = ccx_shell_stiffness(geometry, material, stiffness, error);
    if (status != CCX_OK) {
        free(stiffness);
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double product = 0.0;
        for (j = 0; j < dof_count; ++j) {
            product += stiffness[i * dof_count + j] * displacement[j];
        }
        value += 0.5 * displacement[i] * product;
    }
    free(stiffness);
    *energy = value;
    return CCX_OK;
}

/*
 * 检查全部壳单元类型的等厚节点厚度等价性和变厚度插值、质量、载荷、
 * 几何刚度、压力与结果行为。
 */
static void test_nodal_thickness_shell_modules(void)
{
    CcxElementType types[6] = {
        CCX_ELEMENT_S3, CCX_ELEMENT_S4, CCX_ELEMENT_S4R,
        CCX_ELEMENT_S6, CCX_ELEMENT_S8, CCX_ELEMENT_S8R
    };
    int type_index;
    CcxError error;
    CcxMaterial material;

    memset(&material, 0, sizeof(material));
    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    material.expansion = 1.0e-5;
    material.expansion_defined = 1;
    for (type_index = 0; type_index < 6; ++type_index) {
        CcxElementType type = types[type_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(type);
        const double (*source)[3] =
            (info->family == CCX_SHAPE_TRI3 ||
             info->family == CCX_SHAPE_TRI6)
                ? tri_unit_coords
                : quad_unit_coords;
        int node_count = info->node_count;
        int dof_count = node_count * 6;
        double coords[8][3];
        double uniform_thickness[CCX_MAX_ELEMENT_NODES];
        double variable_thickness[CCX_MAX_ELEMENT_NODES];
        double pressure_uniform[CCX_MAX_ELEMENT_DOFS];
        double pressure_variable[CCX_MAX_ELEMENT_DOFS];
        double geometric_uniform[CCX_MAX_ELEMENT_DOFS *
                                  CCX_MAX_ELEMENT_DOFS];
        double geometric_variable[CCX_MAX_ELEMENT_DOFS *
                                   CCX_MAX_ELEMENT_DOFS];
        double point_stresses[27 * 6];
        double gravity[CCX_MAX_ELEMENT_DOFS];
        double centrifugal[CCX_MAX_ELEMENT_DOFS];
        double thermal[CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double mass[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double stiffness_uniform[CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS];
        double mass_uniform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double thickness;
        double energy = 0.0;
        double expected_mass;
        double expected_gravity;
        double expected_centrif_x;
        double expected_centrif_y;
        double sum_x = 0.0;
        double sum_y = 0.0;
        double centroid_x;
        double second_moment;
        double area = (info->family == CCX_SHAPE_TRI3 ||
                       info->family == CCX_SHAPE_TRI6)
                          ? 0.5
                          : 1.0;
        int status;
        int i;
        int j;

        ccx_error_init(&error);
        for (i = 0; i < node_count; ++i) {
            coords[i][0] = source[i][0];
            coords[i][1] = source[i][1];
            coords[i][2] = source[i][2];
            uniform_thickness[i] = 0.1;
            variable_thickness[i] = 0.1 + 0.2 * source[i][0];
            for (j = 0; j < 6; ++j) {
                point_stresses[i * 6 + j] = 0.0;
            }
            point_stresses[i * 6] = 1.0;
        }
        {
            CcxShellGeometry uniform;
            CcxShellGeometry nodal_uniform;
            CcxShellGeometry nominal;
            CcxShellGeometry variable;
            double pressure[CCX_MAX_ELEMENT_DOFS] = {0.0};
            double temperature_change[CCX_MAX_ELEMENT_NODES];
            int geometry_stress_count = info->integration_point_count;

            status = ccx_shell_geometry_init(
                type, (const double (*)[3])coords, node_count, 0.1,
                &uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                type, (const double (*)[3])coords, node_count, 0.5,
                uniform_thickness, &nodal_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(nodal_uniform.variable_thickness == 0 &&
                             fabs(nodal_uniform.thickness - 0.1) < 1.0e-14,
                         "均匀节点厚度应退化为统一厚度");
            for (i = 0; i < node_count; ++i) {
                temperature_change[i] = 10.0;
            }
            status = ccx_shell_geometry_init(
                type, (const double (*)[3])coords, node_count, 0.5,
                &nominal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometry_init_nodal(
                type, (const double (*)[3])coords, node_count, 0.5,
                variable_thickness, &variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(variable.variable_thickness == 1 &&
                             fabs(variable.thickness - 0.5) < 1.0e-14,
                         "非均匀节点厚度应保留名义厚度并启用插值");
            status = ccx_shell_thickness_at(
                &variable, 0.2, 0.3, &thickness, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            {
                double physical_x = (info->family == CCX_SHAPE_TRI3 ||
                                     info->family == CCX_SHAPE_TRI6)
                                        ? 0.2
                                        : 0.6;
                STRUCT_CHECK(fabs(thickness - (0.1 + 0.2 * physical_x)) <
                                 1.0e-12,
                             "变厚度壳自然坐标厚度插值应准确");
            }
            {
                double corner_r = (info->family == CCX_SHAPE_TRI3 ||
                                   info->family == CCX_SHAPE_TRI6)
                                      ? 0.0
                                      : -1.0;
                double corner_s = corner_r;
                status = ccx_shell_thickness_at(
                    &variable, corner_r, corner_s, &thickness, &error);
            }
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(fabs(thickness - (0.1 + 0.2 * source[0][0])) <
                             1.0e-12,
                         "壳节点角点厚度应等于节点定义值");

            memset(stiffness, 0, sizeof(stiffness));
            memset(stiffness_uniform, 0, sizeof(stiffness_uniform));
            memset(mass, 0, sizeof(mass));
            memset(mass_uniform, 0, sizeof(mass_uniform));
            memset(gravity, 0, sizeof(gravity));
            memset(centrifugal, 0, sizeof(centrifugal));
            memset(thermal, 0, sizeof(thermal));
            memset(pressure_uniform, 0, sizeof(pressure_uniform));
            memset(pressure_variable, 0, sizeof(pressure_variable));
            memset(displacement, 0, sizeof(displacement));
            status = ccx_shell_stiffness(&uniform, &material,
                                         stiffness_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_stiffness(&nodal_uniform, &material,
                                         stiffness, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             stiffness, stiffness_uniform,
                             dof_count * dof_count) < 1.0e-14,
                         "均匀节点厚度刚度应与等厚壳一致");
            memset(stiffness, 0, sizeof(stiffness));
            status = ccx_shell_stiffness(&variable, &material, stiffness,
                                         &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             stiffness, stiffness_uniform,
                             dof_count * dof_count) > 1.0e-6,
                         "变厚度壳刚度应与名义厚度等厚壳不同");
            {
                int symmetric = 1;
                int diagonal_positive = 1;
                for (i = 0; i < dof_count; ++i) {
                    if (!(stiffness[i * dof_count + i] > 0.0)) {
                        diagonal_positive = 0;
                    }
                    for (j = 0; j < dof_count; ++j) {
                        if (fabs(stiffness[i * dof_count + j] -
                                 stiffness[j * dof_count + i]) >
                            1.0e-9) {
                            symmetric = 0;
                        }
                    }
                }
                STRUCT_CHECK(symmetric, "变厚度壳刚度应保持对称");
                STRUCT_CHECK(diagonal_positive, "变厚度壳刚度对角分量应为正");
            }
            for (i = 0; i < node_count; ++i) {
                displacement[i * 6 + 0] = 0.001 * source[i][0];
                displacement[i * 6 + 1] = 0.0005 * source[i][1];
            }
            status = ccx_shell_stiffness(&variable, &material, stiffness,
                                         &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            energy = 0.0;
            for (i = 0; i < dof_count; ++i) {
                double product = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product += stiffness[i * dof_count + j] *
                               displacement[j];
                }
                energy += 0.5 * displacement[i] * product;
            }
            STRUCT_CHECK(energy > 0.0, "变厚度壳非刚体位移应变能应为正");

            status = ccx_shell_mass(&uniform, &material, mass_uniform,
                                    &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_mass(&nodal_uniform, &material, mass, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             mass, mass_uniform,
                             dof_count * dof_count) < 1.0e-14,
                         "均匀节点厚度质量应与等厚壳一致");
            memset(mass, 0, sizeof(mass));
            status = ccx_shell_mass(&variable, &material, mass, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            centroid_x = (info->family == CCX_SHAPE_TRI3 ||
                          info->family == CCX_SHAPE_TRI6)
                             ? 1.0 / 3.0
                             : 0.5;
            expected_mass = material.density * area *
                            (0.1 + 0.2 * centroid_x);
            sum_x = 0.0;
            for (i = 0; i < node_count; ++i) {
                for (j = 0; j < node_count; ++j) {
                    sum_x += mass[(i * 6) * dof_count + (j * 6)];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_mass) < 1.0e-10,
                         "线性变厚度壳总质量应等于密度乘厚度面积分");

            status = ccx_shell_gravity_load(
                &variable, material.density,
                (const double[3]){10.0, 0.0, 0.0}, gravity, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            expected_gravity = material.density * area *
                               (0.1 + 0.2 * centroid_x) * 10.0;
            sum_x = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += gravity[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_gravity) < 1.0e-10,
                         "变厚度壳重力合力应等于密度乘厚度面积分");

            status = ccx_shell_centrifugal_load(
                &variable, material.density, 3.0,
                (const double[3]){0.0, 0.0, 0.0},
                (const double[3]){0.0, 0.0, 1.0}, centrifugal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            second_moment = (info->family == CCX_SHAPE_TRI3 ||
                             info->family == CCX_SHAPE_TRI6)
                                ? 1.0 / 12.0
                                : 1.0 / 3.0;
            if (type == CCX_ELEMENT_S3) {
                /* S3 使用单点质心规则，二次被积函数按规则值比较。 */
                double t_centroid = 0.1 + 0.2 * centroid_x;
                expected_centrif_x = material.density * 3.0 * area *
                                     t_centroid * centroid_x;
                expected_centrif_y = expected_centrif_x;
            } else {
                expected_centrif_x = material.density * 3.0 *
                                     (0.1 * area * centroid_x +
                                      0.2 * second_moment);
                {
                    double cross_moment =
                        (info->family == CCX_SHAPE_TRI3 ||
                         info->family == CCX_SHAPE_TRI6)
                            ? 1.0 / 24.0
                            : 1.0 / 4.0;
                    expected_centrif_y = material.density * 3.0 *
                                         (0.1 * area * centroid_x +
                                          0.2 * cross_moment);
                }
            }
            sum_x = 0.0;
            sum_y = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += centrifugal[i];
                } else if (i % 6 == 1) {
                    sum_y += centrifugal[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x - expected_centrif_x) < 1.0e-10 &&
                             fabs(sum_y - expected_centrif_y) < 1.0e-10,
                         "变厚度壳离心体力合力应等于解析积分");

            status = ccx_shell_thermal_load(
                &variable, &material, temperature_change, thermal, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            sum_x = 0.0;
            sum_y = 0.0;
            for (i = 0; i < node_count * 6; ++i) {
                if (i % 6 == 0) {
                    sum_x += thermal[i];
                } else if (i % 6 == 1) {
                    sum_y += thermal[i];
                }
            }
            STRUCT_CHECK(fabs(sum_x) < 1.0e-9 && fabs(sum_y) < 1.0e-9,
                         "变厚度壳均匀升温热载荷合力应为零");

            status = ccx_shell_pressure_load(&variable, 0.7, pressure,
                                             &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_pressure_load(&uniform, 0.7,
                                             pressure_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_pressure_load(&variable, 0.7,
                                             pressure_variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             pressure_uniform, pressure_variable,
                             dof_count) < 1.0e-14,
                         "壳压力载荷不应依赖厚度");

            memset(geometric_uniform, 0, sizeof(geometric_uniform));
            memset(geometric_variable, 0, sizeof(geometric_variable));
            status = ccx_shell_geometric_stiffness(
                &nominal, &material, point_stresses,
                geometry_stress_count, geometric_uniform, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_shell_geometric_stiffness(
                &variable, &material, point_stresses,
                geometry_stress_count, geometric_variable, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            STRUCT_CHECK(max_array_difference(
                             geometric_uniform, geometric_variable,
                             dof_count * dof_count) > 1.0e-6,
                         "变厚度壳几何刚度应使用局部厚度");
        }
    }
}

/*
 * 检查 S8/S8R 变厚度壳的膜、弯曲和横向剪切应变能解析值。
 */
static void test_nodal_thickness_analytic_quad(void)
{
    CcxElementType types[2] = {CCX_ELEMENT_S8, CCX_ELEMENT_S8R};
    int type_index;
    CcxError error;
    CcxMaterial material;
    double thickness_values[8];
    int i;

    memset(&material, 0, sizeof(material));
    init_test_material(&material, 1000.0, 0.3);
    for (i = 0; i < 8; ++i) {
        thickness_values[i] = 0.1 + 0.2 * quad_unit_coords[i][0];
    }
    for (type_index = 0; type_index < 2; ++type_index) {
        CcxShellGeometry geometry;
        double displacement[48];
        double energy = 0.0;
        double d00 = material.young /
                     (1.0 - material.poisson * material.poisson);
        double shear_modulus = material.young /
                               (2.0 * (1.0 + material.poisson));
        double integral_t = 0.2;
        double integral_t3 = 0.01;
        double epsilon_membrane = 0.001;
        double curvature = 0.01;
        double gamma = 0.001;
        int status;

        ccx_error_init(&error);
        status = ccx_shell_geometry_init_nodal(
            types[type_index], (const double (*)[3])quad_unit_coords, 8,
            0.5, thickness_values, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(geometry.variable_thickness == 1,
                     "S8/S8R 变厚度几何应启用厚度插值");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            displacement[i * 6 + 0] = epsilon_membrane * quad_unit_coords[i][0];
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * d00 * epsilon_membrane *
                                      epsilon_membrane * integral_t) <
                         1.0e-12,
                     "变厚度壳膜应变能应与解析膜刚度一致");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            double x = quad_unit_coords[i][0];
            displacement[i * 6 + 2] = -0.5 * curvature * x * x;
            displacement[i * 6 + 4] = curvature * x;
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * d00 * curvature * curvature *
                                      integral_t3 / 12.0) <
                         1.0e-12,
                     "变厚度壳弯曲应变能应与解析弯曲刚度一致");

        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 8; ++i) {
            displacement[i * 6 + 4] = gamma;
        }
        status = shell_quadratic_energy(&geometry, &material, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - 0.5 * (5.0 / 6.0) * shear_modulus *
                                      gamma * gamma * integral_t) <
                         1.0e-12,
                     "变厚度壳横向剪切应变能应与解析剪切刚度一致");
    }
}

/*
 * 检查变厚度壳整体算例：膜条带解析位移、均匀厚度等价性、自由热膨胀、
 * 离心/压力平衡、非线性几何一致性和均匀厚度缩放。
 */
static void test_nodal_thickness_overall(void)
{
    char text[65536];
    char ngeom[65536];
    size_t used = 0;
    size_t used_nl = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected_discrete;
    double expected_continuous;
    double uniform_displacement;
    double nl_displacement;
    double reaction_sum;
    int elements = 16;
    int i;
    int status;

    ccx_error_init(&error);
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, elements, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 1, 1000.0, 0.0,
                                     0.0, 0.0),
                   "构造变厚度膜条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "%d,1,0.5\n%d,1,0.5\n*END STEP\n",
                       2 * elements + 1, 2 * elements + 2),
                   "追加膜条带边界和载荷失败");
    status = run_structure_case("nodal_strip_membrane.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected_discrete = 0.0;
    for (i = 0; i < elements; ++i) {
        double t_mid = 0.1 + 0.05 * (2.0 * i + 1.0) / (double)elements;
        expected_discrete += (2.0 / (double)elements) / (1000.0 * t_mid);
    }
    expected_continuous = 2.0 / (1000.0 * 0.1) * log(0.2 / 0.1);
    STRUCT_CHECK(fabs(result.displacements[(2 * elements) * 3] -
                      expected_discrete) < 1.0e-9,
                 "变厚度膜条带端部位移应与离散解析值一致");
    STRUCT_CHECK(fabs(result.displacements[(2 * elements) * 3] /
                          expected_continuous - 1.0) < 1.0e-3,
                 "变厚度膜条带端部位移应收敛于连续解析值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, elements, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 0, 1000.0, 0.0,
                                     0.0, 0.0),
                   "构造名义厚度膜条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "%d,1,0.5\n%d,1,0.5\n*END STEP\n",
                       2 * elements + 1, 2 * elements + 2),
                   "追加名义厚度条带载荷失败");
    status = run_structure_case("nominal_strip_membrane.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    uniform_displacement = result.displacements[(2 * elements) * 3];
    STRUCT_CHECK(fabs(uniform_displacement -
                      result.displacements[(2 * elements + 1) * 3]) <
                     1.0e-12,
                 "等厚条带两节点位移应相同");
    STRUCT_CHECK(fabs(uniform_displacement -
                      expected_discrete) > 0.5 * expected_discrete,
                 "变厚度结果不应静默使用截面名义厚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 2; ++i) {
        char name[64];
        int use_nodal = (i == 0);
        double section_thickness = use_nodal ? 0.5 : 0.2;
        double target_thickness = use_nodal ? 0.2 : 0.2;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip(
                           text, sizeof(text), &used, 4, 2.0, 1.0,
                           target_thickness, target_thickness,
                           section_thickness, use_nodal, 1000.0, 0.0, 0.0,
                           0.0),
                       "构造均匀厚度等价性输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "9,1,0.5\n10,1,0.5\n*END STEP\n"),
                       "追加均匀厚度等价性载荷失败");
        snprintf(name, sizeof(name), "nodal_uniform_%d.inp", i);
        status = run_structure_case(name, text, &model, &spec, &result,
                                    &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        if (i == 0) {
            nl_displacement = result.displacements[8 * 3];
            STRUCT_CHECK(fabs(result.element_stress[0] - 5.0) < 1.0e-6,
                         "均匀节点厚度应力应与解析值一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            STRUCT_CHECK(fabs(result.displacements[8 * 3] -
                              nl_displacement) < 1.0e-10,
                         "均匀节点厚度与等厚截面位移应一致");
            STRUCT_CHECK(result.element_stress != NULL &&
                             fabs(result.element_stress[0] - 5.0) < 1.0e-6,
                         "等厚截面应力应与解析值一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 1, 1.0, 0.5,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 0.0,
                                     1.0e-5),
                   "构造变厚度热膨胀输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                       "*BOUNDARY\n1,1,2\n2,1,1\n3,2,2\nNALL,3,6\n"
                       "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                       "*END STEP\n"),
                   "追加热膨胀边界和温度失败");
    status = run_structure_case("nodal_shell_thermal.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[2 * 3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[3 * 3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[3 * 3 + 1] - 5.0e-4) <
                         1.0e-12 &&
                     fabs(result.displacements[1 * 3 + 1] - 5.0e-4) <
                         1.0e-12,
                 "变厚度壳自由热膨胀位移应为 alpha*T*x/y");
    for (i = 0; i < 24; ++i) {
        if (fabs(result.element_stress[i]) > 1.0e-9) {
            break;
        }
    }
    STRUCT_CHECK(i == 24, "变厚度壳自由热膨胀应力应接近零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 4, 2.0, 0.5,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 2.0,
                                     0.0),
                   "构造变厚度离心条带输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nNALL,2,2\nNALL,3,6\nLEFT,1,1\n"
                       "*STEP\n*STATIC\n*DLOAD\n"
                       "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                   "追加离心条带边界和载荷失败");
    status = run_structure_case("nodal_shell_centrif.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3];
    }
    STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-8,
                 "变厚度壳离心总反力应等于解析体力合力");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "变厚度壳离心自由方程残差过大");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 1, 1.0, 1.0,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.3, 0.0,
                                     0.0),
                   "构造变厚度压力方块输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                       "1,P,1.\n*END STEP\n"),
                   "追加压力方块边界和载荷失败");
    status = run_structure_case("nodal_shell_pressure.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 1.0) < 1.0e-9,
                 "变厚度壳压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    used = 0;
    STRUCT_REQUIRE(build_shell_strip(text, sizeof(text), &used, 2, 2.0, 1.0,
                                     0.1, 0.2, 0.5, 1, 1000.0, 0.0, 0.0,
                                     0.0),
                   "构造变厚度非线性壳输入失败");
    STRUCT_REQUIRE(struct_append(
                       text, sizeof(text), &used,
                       "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                       "5,1,0.005\n6,1,0.005\n*END STEP\n"),
                   "追加线性壳载荷失败");
    status = run_structure_case("nodal_shell_linear.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    nl_displacement = result.displacements[4 * 3];
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    used_nl = 0;
    STRUCT_REQUIRE(build_shell_strip(ngeom, sizeof(ngeom), &used_nl, 2, 2.0,
                                     1.0, 0.1, 0.2, 0.5, 1, 1000.0, 0.0, 0.0,
                                     0.0),
                   "构造变厚度非线性壳输入失败");
    STRUCT_REQUIRE(struct_append(
                       ngeom, sizeof(ngeom), &used_nl,
                       "*BOUNDARY\nLEFT,1,6\n*STEP,NLGEOM\n*STATIC\n"
                       "*CLOAD\n5,1,0.005\n6,1,0.005\n*END STEP\n"),
                   "追加非线性壳载荷失败");
    status = run_structure_case("nodal_shell_nlgeom.inp", ngeom, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[4 * 3] - nl_displacement) <
                     1.0e-3 * fabs(nl_displacement),
                 "小载荷下变厚度壳几何非线性结果应与线性一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DSLOAD 表面压力在楔形实体和 S4/S8 壳上的映射与 DLOAD 等价性。
 */
static void test_dsload_structures(void)
{
    static const char *const wedge_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n5,1,0,1\n6,0,1,1\n"
        "7,0.5,0,0\n8,0.5,0.5,0\n9,0,0.5,0\n"
        "10,0.5,0,1\n11,0.5,0.5,1\n12,0,0.5,1\n"
        "13,0,0,0.5\n14,1,0,0.5\n15,0,1,0.5\n"
        "*ELEMENT,TYPE=C3D15,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOPS\n1,S2\n"
        "*BOUNDARY\nNALL,1,2\n1,3,3\n2,3,3\n3,3,3\n7,3,3\n8,3,3\n9,3,3\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOPS,P,200.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const s4_dsload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\n1,S1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nTOP,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s4_dload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n1,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s4_bottom =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=BOT\n1,S2\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nBOT,P,1.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const s8_dsload =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=S8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\n1,S1\n"
        "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DSLOAD\nTOP,P,2.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    CcxModel model;
    CcxModel reference_model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec reference_spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    double reaction_sum;
    double max_diff;
    int i;
    int status;

    status = run_structure_case("dsload_wedge15.inp", wedge_dsload, &model,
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
                     "C3D15 DSLOAD 均布压力位移场错误");
    }
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    STRUCT_CHECK(fabs(reaction_sum - 100.0) < 1.0e-7,
                 "C3D15 DSLOAD 竖向反力应等于压力乘顶面面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_structure_case("dsload_s4_top.inp", s4_dsload, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    ccx_model_init(&reference_model);
    ccx_analysis_spec_init(&reference_spec);
    ccx_static_result_init(&reference);
    status = run_structure_case("dload_s4_top.inp", s4_dload,
                                &reference_model, &reference_spec, &reference,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        double diff = fabs(result.reactions[i] - reference.reactions[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    STRUCT_CHECK(max_diff < 1.0e-12,
                 "S4 壳面 S1 压力反力应与等价 DLOAD P 一致");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 1.0) < 1.0e-9,
                 "S4 壳面 S1 压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_analysis_spec_free(&reference_spec);
    ccx_model_free(&model);
    ccx_model_free(&reference_model);

    status = run_structure_case("dsload_s4_bottom.inp", s4_bottom, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-9,
                 "S4 壳面 S2 压力方向应与 S1 相反");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("dsload_s8_top.inp", s8_dsload, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum - 2.0) < 1.0e-9,
                 "S8 壳面压力总反力应等于压力乘面积");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 形成壳参考面整体自由度到中面整体自由度的线性变换矩阵 G。
 * geometry：壳几何；G：输出 6*node_count 阶扁平矩阵。
 * G 为单位矩阵并在每节点平移行、转角列加入偏移耦合块 B，
 * 满足中面平移 = 参考面平移 + B*参考面转角。
 */
static void shell_offset_global_transform(const CcxShellGeometry *geometry,
                                          double *G)
{
    int n = geometry->node_count * 6;
    double e = geometry->offset * geometry->thickness;
    int node;
    int row;
    int col;
    int i;

    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        for (row = 0; row < 3; ++row) {
            for (col = 0; col < 3; ++col) {
                double value =
                    e * (geometry->axes[0][row] *
                             geometry->axes[1][col] -
                         geometry->axes[1][row] *
                             geometry->axes[0][col]);
                G[(base + row) * n + base + 3 + col] = value;
            }
        }
    }
}

/*
 * 计算矩阵相似变换 G^T*A*G。
 * G、A：n 阶扁平矩阵；out：输出 n 阶扁平矩阵；n：阶数。
 */
static void shell_offset_similarity(const double *G, const double *A,
                                    double *out, int n)
{
    double *middle = (double *)calloc((size_t)n * (size_t)n,
                                      sizeof(*middle));
    int i;
    int j;
    int k;

    if (middle == NULL) {
        memset(out, 0, (size_t)n * (size_t)n * sizeof(*out));
        return;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double value = 0.0;
            for (k = 0; k < n; ++k) {
                value += A[i * n + k] * G[k * n + j];
            }
            middle[i * n + j] = value;
        }
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double value = 0.0;
            for (k = 0; k < n; ++k) {
                value += G[k * n + i] * middle[k * n + j];
            }
            out[i * n + j] = value;
        }
    }
    free(middle);
}

/*
 * 计算变换向量 G^T*v。
 * G：n 阶扁平矩阵；v：长度 n 向量；out：输出长度 n 向量；n：阶数。
 */
static void shell_offset_transpose_vector(const double *G, const double *v,
                                          double *out, int n)
{
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        double value = 0.0;
        for (j = 0; j < n; ++j) {
            value += G[j * n + i] * v[j];
        }
        out[i] = value;
    }
}

/*
 * 返回数组元素的最大绝对值。
 * values：数组；count：元素数量。返回值：最大绝对值，空数组返回 0。
 */
static double shell_offset_max_abs(const double *values, int count)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        if (fabs(values[i]) > maximum) {
            maximum = fabs(values[i]);
        }
    }
    return maximum;
}

/*
 * 计算二次型 v^T*A*v。
 * A：n 阶扁平矩阵；v：长度 n 向量；n：阶数。返回值：二次型数值。
 */
static double shell_offset_quadratic(const double *A, const double *v, int n)
{
    double value = 0.0;
    int i;
    int j;

    for (i = 0; i < n; ++i) {
        double product = 0.0;
        for (j = 0; j < n; ++j) {
            product += A[i * n + j] * v[j];
        }
        value += v[i] * product;
    }
    return value;
}

/*
 * 检查全部壳类型的偏移刚度/质量变换等价性、刚体零力、质量惯量、体力/温度/
 * 离心/压力载荷变换和偏移积分点膜结果。
 */
static void test_shell_offset_modules(void)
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
 * 生成带指定壳截面偏移的 S4 条带输入前缀。
 * buffer、size、used：输出文本缓冲区及其大小和已用长度；elements：沿 x 的
 * 单元数；length、width：条带长度和宽度；thickness：壳厚度；offset：壳截面
 * 偏移比例；young、poisson：弹性常数；density：正数时写入 *DENSITY；
 * expansion：正数时写入 *EXPANSION。
 * 节点编号为每截面 1 底、2 顶；返回成功 1，空间不足返回 0。
 */
static int build_shell_offset_strip(char *buffer, size_t size, size_t *used,
                                    int elements, double length, double width,
                                    double thickness, double offset,
                                    double young, double poisson,
                                    double density, double expansion)
{
    int i;

    if (!struct_append(buffer, size, used, "*NODE,NSET=NALL\n")) {
        return 0;
    }
    for (i = 0; i <= elements; ++i) {
        double x = length * (double)i / (double)elements;
        if (!struct_append(buffer, size, used,
                           "%d,%.17g,0,0\n%d,%.17g,%.17g,0\n",
                           2 * i + 1, x, 2 * i + 2, x, width)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*ELEMENT,TYPE=S4,ELSET=EALL\n")) {
        return 0;
    }
    for (i = 0; i < elements; ++i) {
        if (!struct_append(buffer, size, used, "%d,%d,%d,%d,%d\n", i + 1,
                           2 * i + 1, 2 * i + 3, 2 * i + 4, 2 * i + 2)) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, used,
                       "*NSET,NSET=LEFT\n1,2\n*NSET,NSET=RIGHT\n%d,%d\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n%.17g,%.17g\n",
                       2 * elements + 1, 2 * elements + 2, young, poisson)) {
        return 0;
    }
    if (density > 0.0 &&
        !struct_append(buffer, size, used, "*DENSITY\n%.17g\n", density)) {
        return 0;
    }
    if (expansion > 0.0 &&
        !struct_append(buffer, size, used, "*EXPANSION\n%.17g\n",
                       expansion)) {
        return 0;
    }
    if (!struct_append(buffer, size, used,
                       "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=%.17g\n"
                       "%.17g\n",
                       offset, thickness)) {
        return 0;
    }
    return 1;
}

/*
 * 检查壳截面偏移的整体静力行为：偏心轴载弯曲解析对比、偏移符号与比例、
 * 横向载荷中面位移等价、自由热膨胀零应力、压力与离心平衡、DSLOAD 等价性
 * 以及几何非线性组合拒绝。
 */
static void test_shell_offset_overall(void)
{
    char text[65536];
    size_t used = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int elements = 4;
    double length = 1.0;
    double width = 1.0;
    double thickness = 0.1;
    double offset_values[4] = {0.0, 0.25, -0.25, 0.5};
    double tip_w[4] = {0.0, 0.0, 0.0, 0.0};
    double force_total = 0.01;
    double bending_stiffness =
        1000.0 * thickness * thickness * thickness / 12.0;
    int status;
    int i;
    int j;

    ccx_error_init(&error);
    for (i = 0; i < 4; ++i) {
        double e = offset_values[i] * thickness;
        double expected = e * force_total * length * length /
                          (2.0 * bending_stiffness);
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, elements, length, width,
                           thickness, offset_values[i], 1000.0, 0.0, 0.0,
                           0.0),
                       "构造偏移弯曲条带输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "%d,1,%.17g\n%d,1,%.17g\n*END STEP\n",
                           2 * elements + 1, 0.5 * force_total,
                           2 * elements + 2, 0.5 * force_total),
                       "追加偏移弯曲载荷失败");
        status = run_structure_case("offset_bending.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip_w[i] = result.displacements[(2 * elements) * 3 + 2];
        STRUCT_CHECK(fabs(tip_w[i] - expected) <
                         1.0e-6 * fmax(fabs(expected), 1.0e-9),
                     "偏心轴载下偏移壳端部位移应与解析弯曲解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    STRUCT_CHECK(fabs(tip_w[0]) < 1.0e-12,
                 "零偏移壳在参考面轴载下不应产生横向弯曲");
    STRUCT_CHECK(tip_w[1] > 0.0 && tip_w[2] < 0.0 &&
                     fabs(tip_w[1] + tip_w[2]) < 1.0e-9 * fabs(tip_w[1]),
                 "正负偏移应产生符号相反、幅值相同的横向弯曲");
    STRUCT_CHECK(fabs(tip_w[3] - 2.0 * tip_w[1]) <
                     1.0e-9 * fabs(tip_w[1]),
                 "横向弯曲应与偏移比例成正比");

    {
        double transverse_w[2] = {0.0, 0.0};
        double transverse_theta[2] = {0.0, 0.0};
        double offsets[2] = {0.0, 0.25};
        for (i = 0; i < 2; ++i) {
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, elements, length,
                               width, thickness, offsets[i], 1000.0, 0.0, 0.0,
                               0.0),
                           "构造偏移横向载荷条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n"
                               "*CLOAD\n%d,3,0.005\n%d,3,0.005\n"
                               "*END STEP\n",
                               2 * elements + 1, 2 * elements + 2),
                           "追加偏移横向载荷失败");
            status = run_structure_case("offset_transverse.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            transverse_w[i] = result.displacements[(2 * elements) * 3 + 2];
            transverse_theta[i] =
                result.rotations[(2 * elements) * 3 + 1];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(transverse_w[0]) > 1.0e-8,
                     "横向载荷条带应产生非零弯曲位移");
        STRUCT_CHECK(fabs(transverse_w[1] - transverse_w[0]) <
                         1.0e-10 * fabs(transverse_w[0]),
                     "同一横向中面载荷下偏移壳中面位移应与无偏移一致");
        STRUCT_CHECK(fabs(transverse_theta[1] - transverse_theta[0]) <
                         1.0e-10 * fmax(fabs(transverse_theta[0]), 1.0e-12),
                     "同一横向载荷下偏移壳转角应与无偏移一致");
    }

    {
        size_t total_ip;
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, 2, 1.0, 1.0, 0.1, 0.25,
                           1000.0, 0.3, 0.0, 1.0e-5),
                       "构造偏移热膨胀输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                           "*BOUNDARY\n1,1,2\n2,1,1\nNALL,3,6\n"
                           "*STEP\n*STATIC\n"
                           "*TEMPERATURE\nNALL,100.\n*END STEP\n"),
                       "追加偏移热膨胀边界失败");
        status = run_structure_case("offset_thermal.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 0] - 1.0e-3) <
                         1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 0] - 1.0e-3) <
                             1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 1] - 1.0e-3) <
                             1.0e-12,
                     "偏移壳自由热膨胀位移应为 alpha*T*坐标");
        total_ip = (size_t)result.element_ip_offset[model.element_count];
        for (j = 0; (size_t)j < total_ip * 6; ++j) {
            if (fabs(result.element_stress[j]) > 1.0e-8) {
                break;
            }
        }
        STRUCT_CHECK((size_t)j == total_ip * 6,
                     "偏移壳自由热膨胀应力应接近零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double offsets[3] = {0.0, 0.25, -0.25};
        double reactions[3] = {0.0, 0.0, 0.0};
        for (i = 0; i < 3; ++i) {
            double sum_x = 0.0;
            double sum_y = 0.0;
            double sum_z = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 2, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 0.0, 0.0),
                           "构造偏移压力条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,P,1.5\n*END STEP\n"),
                           "追加偏移压力载荷失败");
            status = run_structure_case("offset_pressure.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
                sum_z += result.reactions[j * 3 + 2];
            }
            STRUCT_CHECK(fabs(sum_x) < 1.0e-9 && fabs(sum_y) < 1.0e-9 &&
                             fabs(sum_z - 1.5) < 1.0e-9,
                         "偏移壳压力总反力应等于压力乘面积");
            reactions[i] = sum_z;
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reactions[1] - reactions[0]) < 1.0e-10 &&
                         fabs(reactions[2] - reactions[0]) < 1.0e-10,
                     "偏移不应改变壳压力总反力");
    }

    {
        static const char *const shell_prefix =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25\n0.1\n";
        static const char *const dsload =
            "*SURFACE,NAME=TOP\n1,S1\n"
            "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
            "*DSLOAD\nTOP,P,1.5\n*END STEP\n";
        static const char *const dload =
            "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
            "*DLOAD\n1,P,1.5\n*END STEP\n";
        double reaction_sum[2] = {0.0, 0.0};
        for (i = 0; i < 2; ++i) {
            used = 0;
            STRUCT_REQUIRE(struct_append(text, sizeof(text), &used, "%s%s",
                                         shell_prefix,
                                         (i == 0) ? dsload : dload),
                           "构造偏移 DSLOAD 输入失败");
            status = run_structure_case(
                (i == 0) ? "offset_dsload.inp" : "offset_dload.inp", text,
                &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                reaction_sum[i] += result.reactions[j * 3 + 2];
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reaction_sum[0] - 1.5) < 1.0e-9 &&
                         fabs(reaction_sum[1] - 1.5) < 1.0e-9 &&
                         fabs(reaction_sum[0] - reaction_sum[1]) < 1.0e-12,
                     "偏移壳 DSLOAD 压力应与 DLOAD 等价");
    }

    {
        double offsets[2] = {0.0, 0.25};
        double total_force = 2.0 * 0.1 * 1.0 * 1.0 * 9.81;
        for (i = 0; i < 2; ++i) {
            double e = offsets[i] * 0.1;
            double sum_fx = 0.0;
            double sum_my = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 2, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 2.0, 0.0),
                           "构造偏移重力条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n"
                               "*DLOAD\nEALL,GRAV,9.81,1.,0.,0.\n"
                               "*END STEP\n"),
                           "追加偏移重力载荷失败");
            status = run_structure_case("offset_gravity.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_fx += result.reactions[j * 3 + 0];
                sum_my += result.reaction_moments[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_fx + total_force) < 1.0e-8,
                         "偏移壳重力总反力应等于体力合力");
            STRUCT_CHECK(fabs(sum_my + e * total_force) < 1.0e-8,
                         "偏移壳重力反力矩应等于偏移叉乘合力");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        double offsets[2] = {0.0, 0.25};
        double reaction_x[2] = {0.0, 0.0};
        double reaction_y[2] = {0.0, 0.0};
        for (i = 0; i < 2; ++i) {
            double sum_x = 0.0;
            double sum_y = 0.0;
            used = 0;
            STRUCT_REQUIRE(build_shell_offset_strip(
                               text, sizeof(text), &used, 4, 1.0, 1.0, 0.1,
                               offsets[i], 1000.0, 0.3, 2.0, 0.0),
                           "构造偏移离心条带输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,2,2\nNALL,3,6\nLEFT,1,1\n"
                               "*STEP\n*STATIC\n*DLOAD\n"
                               "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
                               "*END STEP\n"),
                           "追加偏移离心载荷失败");
            status = run_structure_case("offset_centrif.inp", text, &model,
                                        &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < model.node_count; ++j) {
                sum_x += result.reactions[j * 3 + 0];
                sum_y += result.reactions[j * 3 + 1];
            }
            STRUCT_CHECK(fabs(sum_x + 0.3) < 1.0e-8 &&
                             fabs(sum_y + 0.3) < 1.0e-8,
                         "偏移壳离心总反力应与解析体力合力平衡");
            STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                         "偏移壳离心自由方程残差过大");
            reaction_x[i] = sum_x;
            reaction_y[i] = sum_y;
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(reaction_x[1] - reaction_x[0]) < 1.0e-9 &&
                         fabs(reaction_y[1] - reaction_y[0]) < 1.0e-9,
                     "绕法向轴离心反力应与偏移无关");
    }

    {
        used = 0;
        STRUCT_REQUIRE(build_shell_offset_strip(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.25,
                           1000.0, 0.3, 0.0, 0.0),
                       "构造偏移非线性拒绝输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP,NLGEOM\n*STATIC\n"
                           "*CLOAD\n3,1,0.001\n4,1,0.001\n*END STEP\n"),
                       "追加偏移非线性分析步失败");
        status = run_structure_case("offset_nlgeom.inp", text, &model, &spec,
                                    &result, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "OFFSET") != NULL,
                     "几何非线性与壳偏移组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查壳非零偏移与节点厚度组合的模块级行为：全部六种壳型的均匀节点厚度
 * 偏移与阶段23等厚偏移一致、变厚度偏移几何字段、刚度对称/正性、刚体平移与
 * 绕法向轴转动零力、含 de/dx 项的膜应变解析能量与结果、纯弯扭转零膜应变、
 * 质量总质量/平行轴惯量、重力/离心/热载荷力与力矩、压力不依赖厚度。
 */
static void test_shell_variable_offset_modules(void)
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

/*
 * 构造梁截面重心偏移在整体自由度下的线性变换矩阵 G，使整体重心自由度
 * q_c = G*q_ref。
 * geometry：梁几何；section：含 OFFSET1/OFFSET2 的梁截面；G：输出
 * 6*node_count 阶整体矩阵。
 */
static int beam_offset_global_transform(const CcxBeamGeometry *geometry,
                                        const CcxSection *section, double *G,
                                        CcxError *error)
{
    double r1 = 0.0;
    double r2 = 0.0;
    double r[3];
    int n = geometry->node_count * 6;
    int node;
    int k;
    int i;
    int status;

    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }

    for (k = 0; k < 3; ++k) {
        r[k] = r1 * geometry->axes[1][k] + r2 * geometry->axes[2][k];
    }
    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        G[(base + 0) * n + base + 3 + 1] = r[2];
        G[(base + 0) * n + base + 3 + 2] = -r[1];
        G[(base + 1) * n + base + 3 + 0] = -r[2];
        G[(base + 1) * n + base + 3 + 2] = r[0];
        G[(base + 2) * n + base + 3 + 0] = r[1];
        G[(base + 2) * n + base + 3 + 1] = -r[0];
    }
    return CCX_OK;
}

/*
 * 计算三维向量叉乘 a×b。
 * a、b：输入向量；out：输出叉乘向量。
 */
static void beam_offset_cross(const double a[3], const double b[3],
                              double out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算整体节点载荷向量的合力与关于整体原点的合力矩。
 * coords：节点整体坐标；node_count：节点数；global_load：长度 6*node_count
 * 的整体节点载荷（每节点平移 3 分量后接转动 3 分量）；force、moment：输出
 * 合力与合力矩。
 */
static void beam_offset_resultants(double coords[][3], int node_count,
                                   const double *global_load, double force[3],
                                   double moment[3])
{
    int node;
    int k;

    for (k = 0; k < 3; ++k) {
        force[k] = 0.0;
        moment[k] = 0.0;
    }
    for (node = 0; node < node_count; ++node) {
        double f[3];
        double m[3];
        double cross[3];

        for (k = 0; k < 3; ++k) {
            f[k] = global_load[node * 6 + k];
            m[k] = global_load[node * 6 + 3 + k];
        }
        beam_offset_cross(coords[node], f, cross);
        for (k = 0; k < 3; ++k) {
            force[k] += f[k];
            moment[k] += cross[k] + m[k];
        }
    }
}

/*
 * 检查全部梁类型的偏移刚度、质量、几何刚度、刚体运动、平行轴惯量、
 * 分布/重力/离心/温度载荷变换以及重心轴向结果。
 */
static void test_beam_offset_modules(void)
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
 * 构造 B31 或 B32 梁偏心轴载、横向分布载荷与热膨胀输入。
 * buffer：输出文本；size：缓冲区大小；b32：非零表示 B32，否则 B31；
 * offset1、offset2：梁截面偏移比例；extra：追加到截面前的分析步文本。
 * 返回值：成功返回 1，空间不足返回 0。
 */
static int build_beam_offset_case(char *buffer, size_t size, int b32,
                                  double offset1, double offset2,
                                  const char *extra)
{
    size_t used = 0;

    if (b32) {
        if (!struct_append(buffer, size, &used,
                           "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.5\n"
                           "3,0,0,1\n"
                           "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n")) {
            return 0;
        }
    } else {
        if (!struct_append(buffer, size, &used,
                           "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
                           "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n")) {
            return 0;
        }
    }
    if (!struct_append(buffer, size, &used,
                       "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                       "*DENSITY\n2.\n*EXPANSION\n1.e-5\n"
                       "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
                       "OFFSET1=%.17g,OFFSET2=%.17g\n"
                       "0.1,0.05\n1.,0.,0.\n%s",
                       offset1, offset2, extra)) {
        return 0;
    }
    return 1;
}

/*
 * 检查梁截面偏移的整体静力行为：偏心轴载弯曲解析、正负偏移对称性与比例、
 * 横向分布载荷重心等价、自由热膨胀零应力、重力与离心平衡。
 */
static void test_beam_offset_overall(void)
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
 * 构造 PIPE 或 BOX 截面 B31 悬臂梁测试输入前缀，含指定 OFFSET1/OFFSET2、
 * 密度、热膨胀系数和追加文本。
 * buffer、size：输出缓冲区及大小；box：非零表示 BOX，否则 PIPE；offset1、
 * offset2：梁截面偏移比例；extra：追加在截面定义后的文本。
 * 返回值：成功返回 1，空间不足返回 0。
 */
static int build_beam_pipe_box_offset_case(char *buffer, size_t size, int box,
                                           double offset1, double offset2,
                                           const char *extra)
{
    size_t used = 0;

    if (!struct_append(buffer, size, &used,
                       "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
                       "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
                       "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                       "*DENSITY\n2.\n*EXPANSION\n1.e-5\n")) {
        return 0;
    }
    if (!box) {
        if (!struct_append(buffer, size, &used,
                           "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,"
                           "SECTION=PIPE,OFFSET1=%.17g,OFFSET2=%.17g\n"
                           "0.05,0.01\n1.,0.,0.\n%s",
                           offset1, offset2, extra)) {
            return 0;
        }
    } else if (!struct_append(buffer, size, &used,
                              "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,"
                              "SECTION=BOX,OFFSET1=%.17g,OFFSET2=%.17g\n"
                              "0.1,0.08,0.01,0.012,0.009,0.011\n"
                              "1.,0.,0.\n%s",
                              offset1, offset2, extra)) {
        return 0;
    }
    return 1;
}

/*
 * 检查 PIPE/BOX 非零偏移梁的整体静力行为：偏心轴载弯曲解析、正负偏移对称
 * 与比例、自由热膨胀零应力，以及重力和离心反力平衡。
 */
static void test_beam_pipe_box_offset_overall(void)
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

/*
 * 检查壳非零偏移与节点厚度组合的整体静力行为：均匀节点厚度偏移与阶段23
 * 等厚偏移解析一致、变厚度偏移自由热膨胀零应力、重力/离心偏移力矩解析、
 * 压力及 DSLOAD 与 DLOAD 等价。
 */
static void test_shell_variable_offset_overall(void)
{
    char text[65536];
    size_t used;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int elements = 4;
    double length = 1.0;
    double width = 1.0;
    double thickness = 0.1;
    double offset = 0.25;
    double force_total = 0.01;
    int status;
    int i;
    int variant;
    double tip_w[2] = {0.0, 0.0};
    double tip_theta[2] = {0.0, 0.0};

    for (variant = 0; variant < 2; ++variant) {
        double e = offset * thickness;
        double bending_stiffness =
            1000.0 * thickness * thickness * thickness / 12.0;
        double expected = e * force_total * length * length /
                          (2.0 * bending_stiffness);

        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, elements, length, width,
                           thickness, thickness, thickness, offset,
                           (variant != 0), 1000.0, 0.0, 0.0, 0.0),
                       "构造均匀节点厚度偏移条带输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nLEFT,1,6\n*STEP\n*STATIC\n*CLOAD\n"
                           "%d,1,%.17g\n%d,1,%.17g\n*END STEP\n",
                           2 * elements + 1, 0.5 * force_total,
                           2 * elements + 2, 0.5 * force_total),
                       "追加均匀节点厚度偏移弯曲载荷失败");
        status = run_structure_case("shell_offset_nodal_bending.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip_w[variant] = result.displacements[(2 * elements) * 3 + 2];
        tip_theta[variant] = result.rotations[(2 * elements) * 3 + 1];
        STRUCT_CHECK(fabs(tip_w[variant] - expected) <
                         1.0e-6 * fmax(fabs(expected), 1.0e-9),
                     "均匀节点厚度偏移壳偏心轴载端部位移应与阶段23解析解一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    STRUCT_CHECK(fabs(tip_w[0] - tip_w[1]) <
                     1.0e-10 * fmax(fabs(tip_w[0]), 1.0e-12) &&
                     fabs(tip_theta[0] - tip_theta[1]) <
                         1.0e-10 * fmax(fabs(tip_theta[0]), 1.0e-12),
                 "均匀节点厚度偏移与阶段23等厚偏移整体结果应一致");

    {
        size_t total_ip;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 2, 2.0, 1.0, 0.1, 0.2,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 1.0e-5),
                       "构造变厚度偏移热膨胀输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
                           "*BOUNDARY\n1,1,2\n2,1,1\nNALL,3,6\n"
                           "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
                           "*END STEP\n"),
                       "追加变厚度偏移热膨胀边界失败");
        status = run_structure_case("shell_variable_offset_thermal.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 0] - 2.0e-3) <
                         1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 0] - 2.0e-3) <
                             1.0e-12 &&
                         fabs(result.displacements[5 * 3 + 1] - 1.0e-3) <
                             1.0e-12,
                     "变厚度偏移壳自由热膨胀位移应为 alpha*T*坐标");
        total_ip = (size_t)result.element_ip_offset[model.element_count];
        for (i = 0; (size_t)i < total_ip * 6; ++i) {
            if (fabs(result.element_stress[i]) > 1.0e-8) {
                break;
            }
        }
        STRUCT_CHECK((size_t)i == total_ip * 6,
                     "变厚度偏移壳自由热膨胀应力应接近零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double total_force = 2.0 * 9.81 * (0.1 + 0.2 * 0.5);
        double moment_y = 2.0 * 9.81 * 0.25 *
                          (0.01 + 0.02 + 0.04 / 3.0);
        double sum_fx = 0.0;
        double sum_my = 0.0;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.3,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 0.0),
                       "构造变厚度偏移重力方块输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                           "EALL,GRAV,9.81,1.,0.,0.\n*END STEP\n"),
                       "追加变厚度偏移重力分析步失败");
        status = run_structure_case("shell_variable_offset_gravity.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            sum_fx += result.reactions[i * 3 + 0];
            sum_my += result.reaction_moments[i * 3 + 1];
        }
        STRUCT_CHECK(fabs(sum_fx + total_force) < 1.0e-8,
                     "变厚度偏移壳重力总反力应等于密度乘厚度积分乘加速度");
        STRUCT_CHECK(fabs(sum_my + moment_y) < 1.0e-8,
                     "变厚度偏移壳重力反力矩应等于偏移乘t²积分乘加速度");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double expected_fx = -2.0 * 3.0 *
                             (0.1 * 0.5 + 0.2 * (1.0 / 3.0));
        double expected_fy = -2.0 * 3.0 *
                             (0.1 * 0.5 + 0.2 * 0.25);
        double expected_my = -2.0 * 3.0 * 0.25 *
                             (0.01 * 0.5 + 0.04 * (1.0 / 3.0) +
                              0.04 * 0.25);
        double expected_mx = 2.0 * 3.0 * 0.25 *
                             (0.01 * 0.5 + 0.04 * 0.25 +
                              0.04 * (1.0 / 6.0));
        double sum_fx = 0.0;
        double sum_fy = 0.0;
        double sum_mx = 0.0;
        double sum_my = 0.0;
        used = 0;
        STRUCT_REQUIRE(build_shell_strip_offset(
                           text, sizeof(text), &used, 1, 1.0, 1.0, 0.1, 0.3,
                           0.5, 0.25, 1, 1000.0, 0.3, 2.0, 0.0),
                       "构造变厚度偏移离心方块输入失败");
        STRUCT_REQUIRE(struct_append(
                           text, sizeof(text), &used,
                           "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n*DLOAD\n"
                           "EALL,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n*END STEP\n"),
                       "追加变厚度偏移离心分析步失败");
        status = run_structure_case("shell_variable_offset_centrif.inp", text,
                                    &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < model.node_count; ++i) {
            sum_fx += result.reactions[i * 3 + 0];
            sum_fy += result.reactions[i * 3 + 1];
            sum_mx += result.reaction_moments[i * 3 + 0];
            sum_my += result.reaction_moments[i * 3 + 1];
        }
        STRUCT_CHECK(fabs(sum_fx - expected_fx) < 1.0e-8 &&
                         fabs(sum_fy - expected_fy) < 1.0e-8,
                     "变厚度偏移壳离心总反力应与解析体力积分平衡");
        STRUCT_CHECK(fabs(sum_mx - expected_mx) < 1.0e-8 &&
                         fabs(sum_my - expected_my) < 1.0e-8,
                     "变厚度偏移壳离心反力矩应与偏移乘t²坐标积分平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        double reaction_dload = 0.0;
        double reaction_dsload = 0.0;
        double sum[2] = {0.0, 0.0};
        for (variant = 0; variant < 2; ++variant) {
            used = 0;
            STRUCT_REQUIRE(build_shell_strip_offset(
                               text, sizeof(text), &used, 1, 1.0, 1.0, 0.1,
                               0.3, 0.5, 0.25, 1, 1000.0, 0.3, 0.0, 0.0),
                           "构造变厚度偏移压力方块输入失败");
            if (variant == 1 &&
                !struct_append(text, sizeof(text), &used,
                               "*SURFACE,NAME=TOPS\n1,S1\n")) {
                STRUCT_REQUIRE(0, "追加压力表面失败");
            }
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\nNALL,1,6\n*STEP\n*STATIC\n%s\n"
                               "*END STEP\n",
                               variant == 0 ? "*DLOAD\n1,P,1.5"
                                            : "*DSLOAD\nTOPS,P,1.5"),
                           "追加重力载荷分析步失败");
            status = run_structure_case(
                variant == 0 ? "shell_variable_offset_dload.inp"
                             : "shell_variable_offset_dsload.inp",
                text, &model, &spec, &result, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < model.node_count; ++i) {
                sum[variant] += result.reactions[i * 3 + 2];
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        reaction_dload = sum[0];
        reaction_dsload = sum[1];
        STRUCT_CHECK(fabs(reaction_dload - 1.5) < 1.0e-9 &&
                         fabs(reaction_dsload - 1.5) < 1.0e-9 &&
                         fabs(reaction_dload - reaction_dsload) < 1.0e-12,
                     "变厚度偏移壳压力与 DSLOAD 总反力应一致且等于压力乘面积");
    }
}

/*
 * 组装刚性体立方体测试输入。
 * buffer、size：输出缓冲区及大小；material_extra：*ELASTIC 之后的材料属性行；
 * pre_rigid：*SOLID SECTION 之后的附加关键字；rigid_lines：*RIGID BODY 行；
 * step_header：*STEP 及分析类型和载荷行；step_body：分析步结束行。
 * 返回值：成功返回 1，空间不足返回 0。
 */
static int build_rigid_cube(char *buffer, size_t size,
                            const char *material_extra,
                            const char *pre_rigid,
                            const char *rigid_lines,
                            const char *step_header,
                            const char *step_body)
{
    size_t used = 0;

    return struct_append(
        buffer, size, &used,
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0.5,0.5,1\n10,0,0,0\n11,0.5,0.5,0\n12,2,2,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=TOP\n5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n%s%s%s%s",
        material_extra, pre_rigid, rigid_lines, step_header, step_body);
}

/*
 * 解析预期失败的输入并检查错误码或错误消息片段。
 * name：临时输入文件名；text：输入文本；expected_code：期望错误码，0 表示只要求
 * 失败；needle：期望出现在错误消息中的片段，NULL 表示不检查。
 * 返回值：解析失败且满足错误码和消息条件返回 1，否则返回 0。
 */
static int rigid_parse_expect_error(const char *name, const char *text,
                                    int expected_code, const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int matched;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case(name, text, &model, &spec, &error);
    matched = (status != CCX_OK);
    if (matched && expected_code != 0 && status != expected_code) {
        matched = 0;
    }
    if (matched && needle != NULL && strstr(error.message, needle) == NULL) {
        matched = 0;
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return matched;
}

/*
 * 在多点约束方程中查找指定节点、自由度和系数的项。
 * equation：方程；node：节点数组索引；dof：整体自由度；coefficient：期望系数。
 * 返回值：找到且系数在容差内返回 1，否则返回 0。
 */
static int rigid_equation_has_term(const CcxMpcEquation *equation,
                                   ccx_int node, int dof, double coefficient)
{
    int i;

    for (i = 0; i < equation->term_count; ++i) {
        if (equation->terms[i].node_index == node &&
            equation->terms[i].dof == dof &&
            fabs(equation->terms[i].coefficient - coefficient) < 1.0e-12) {
            return 1;
        }
    }
    return 0;
}

/*
 * 计算全部刚性体方程在给定整体位移向量下的最大残差绝对值。
 * model：模型；disp：长度 6*node_count 的整体位移向量。
 * 返回值：所有方程残差绝对值的最大值。
 */
static double rigid_equation_residual(const CcxModel *model,
                                      const double *disp)
{
    double maximum = 0.0;
    size_t i;
    int t;

    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        double residual = 0.0;
        for (t = 0; t < equation->term_count; ++t) {
            const CcxMpcTerm *term = &equation->terms[t];
            residual += term->coefficient *
                        disp[term->node_index * 6 + term->dof - 1];
        }
        if (fabs(residual) > maximum) {
            maximum = fabs(residual);
        }
    }
    return maximum;
}

/*
 * 在多点约束方程中查找以指定节点、自由度为首项（依赖自由度）的方程。
 * model：模型；node：节点数组索引；dof：整体自由度编号 1 到 6。
 * 返回值：找到返回方程指针，找不到返回 NULL。
 */
static const CcxMpcEquation *rigid_equation_for_dof(const CcxModel *model,
                                                    ccx_int node, int dof)
{
    size_t i;

    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        if (equation->term_count > 0 &&
            equation->terms[0].node_index == node &&
            equation->terms[0].dof == dof) {
            return equation;
        }
    }
    return NULL;
}

/*
 * 检查结果中全部单元的积分点应力和应变是否均为零。
 * result：静力结果。
 * 返回值：全部为零返回 1，否则返回 0。
 */
static int rigid_result_zero_stress(const CcxModel *model,
                                  const CcxStaticResult *result)
{
    ccx_int e;
    int ip;
    int c;

    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL) {
        return 1;
    }
    for (e = 0; e < model->element_count; ++e) {
        ccx_int offset = result->element_ip_offset[e];
        int count = result->element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            for (c = 0; c < 6; ++c) {
                double stress = result->element_stress[(offset + ip) * 6 + c];
                double strain = result->element_strain[(offset + ip) * 6 + c];
                if (fabs(stress) > 1.0e-10 || fabs(strain) > 1.0e-10) {
                    return 0;
                }
            }
        }
    }
    return 1;
}

/*
 * 组装两根竖向桁架连接刚性体的解析测试输入。
 * buffer、size：输出缓冲区及大小；material_extra：*ELASTIC 之后材料属性行；
 * pre_rigid：*BOUNDARY 之后和 *RIGID BODY 之前的关键字；post_rigid：
 * *RIGID BODY 之后的关键字；step_keyword：*STATIC 之后的分析步关键字；
 * load_lines：载荷行。返回值：成功返回 1，空间不足返回 0。
 */
static int build_two_bar_rigid(char *buffer, size_t size,
                               const char *material_extra,
                               const char *pre_rigid,
                               const char *post_rigid,
                               const char *step_keyword,
                               const char *load_lines)
{
    size_t used = 0;

    return struct_append(
        buffer, size, &used,
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,1\n"
        "6,10,20,30\n7,0,0,0.5\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n*NSET,NSET=ALLN\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,1\n6,3,3\n%s"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n%s"
        "*STEP\n*STATIC\n%s%s*END STEP\n",
        material_extra, pre_rigid, post_rigid, step_keyword, load_lines);
}

/*
 * 检查刚性体解析、错误边界以及线性 MPC 方程系数和刚体位移场。
 */
static void test_rigid_body_input_and_equations(void)
{
    static const char *const rigid_ok =
        "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n";
    static const char *const step_static = "*STEP\n*STATIC\n";
    static const char *const end_step = "*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    /* 单块刚性体定义：节点集展开、方程数量和记录保存。 */
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, step_static, end_step),
                   "构造刚性体正例输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_positive.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 4 &&
                     model.equation_count == 12,
                 "单个刚性体应保存一条记录并生成 3*4 个方程");
    STRUCT_CHECK(model.rigid_bodies[0].ref_node_index ==
                     ccx_model_find_node(&model, 9) &&
                     model.rigid_bodies[0].rot_node_index ==
                         ccx_model_find_node(&model, 10),
                 "刚性体应保存 REF NODE 与 ROT NODE 索引");
    STRUCT_CHECK(model.equations[0].term_count == 3 &&
                     model.equations[0].terms[0].node_index ==
                         ccx_model_find_node(&model, 5) &&
                     model.equations[0].terms[0].dof == 1,
                 "刚性体方程首项应为从节点平移自由度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多块刚性体、节点集包含 REF/ROT 节点时跳过。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=BOT\n1,2,3,4\n"
                       "*NSET,NSET=TOPRB\n5,6,7,8,9,10\n"
                       "*NSET,NSET=BOTRB\n1,2,3,4,11,12\n",
                       "*RIGID BODY,NSET=TOPRB,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,NSET=BOTRB,REF NODE=11,ROT NODE=12\n",
                       step_static, end_step),
                   "构造多块刚性体输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_multi.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 2 && model.equation_count == 24,
                 "两个刚性体块应保存两条记录并生成 24 个方程");
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 4 &&
                     model.rigid_bodies[1].node_count == 4,
                 "节点集内的 REF/ROT 节点应按旧语义跳过");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* REF NODE 与 ROT NODE 相同节点时按旧语义允许。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=9\n",
                       step_static, end_step),
                   "构造 REF/ROT 同节点输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_same_node.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     model.equation_count == 12 &&
                     model.rigid_bodies[0].ref_node_index ==
                         model.rigid_bodies[0].rot_node_index,
                 "REF NODE 与 ROT NODE 为同一节点时应按旧语义生成方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,REF NODE=9,ROT NODE=10\n",
                                    step_static, end_step),
                   "构造缺少 NSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_nset.inp", text, 0,
                                          "NSET"),
                 "缺少 NSET 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,NSET=TOP,ROT NODE=10\n",
                                    step_static, end_step),
                   "构造缺少 REF NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_ref.inp", text, 0,
                                          "REF NODE"),
                 "缺少 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,NSET=TOP,REF NODE=9\n",
                                    step_static, end_step),
                   "构造缺少 ROT NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_rot.inp", text, 0,
                                          "ROT NODE"),
                 "缺少 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=NOPE,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知节点集输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_nset.inp", text, 0,
                                          "节点集合"),
                 "未知节点集应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=999,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知参考节点输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_ref.inp", text, 0,
                                          "参考节点"),
                 "未知 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=999\n",
                       step_static, end_step),
                   "构造未知转动节点输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_rot.inp", text, 0,
                                          "转动节点"),
                 "未知 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=abc,ROT NODE=10\n",
                       step_static, end_step),
                   "构造非整数 REF NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_ref_text.inp", text, 0,
                                          "REF NODE"),
                 "非整数 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=1.5\n",
                       step_static, end_step),
                   "构造非整数 ROT NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_rot_text.inp", text, 0,
                                          "ROT NODE"),
                 "非整数 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10,FOO=1\n",
                       step_static, end_step),
                   "构造未知选项输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_option.inp", text,
                                          CCX_ERR_UNSUPPORTED, "FOO"),
                 "未知选项应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=TOP,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_unknown.inp", text, 0,
                                          "单元集合"),
                 "ELSET 引用不存在的单元集合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", "",
                       "*STEP\n*STATIC\n"
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       end_step),
                   "构造步内刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_in_step.inp", text, 0,
                                          "*STEP"),
                 "步内 *RIGID BODY 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造重复刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_duplicate.inp", text, 0,
                                          "依赖自由度"),
                 "同一从节点自由度重复定义应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=ONLY\n9,10\n",
                       "*RIGID BODY,NSET=ONLY,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造仅含 REF/ROT 节点集输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_only_ref_rot.inp", text, 0,
                                          "REF NODE 与 ROT NODE"),
                 "节点集除 REF/ROT 外为空应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP,NLGEOM\n*STATIC\n",
                                    end_step),
                   "构造 NLGEOM 组合输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_nlgeom.inp", text,
                                          CCX_ERR_UNSUPPORTED, "几何非线性"),
                 "刚性体与 NLGEOM 组合仍应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "*PLASTIC\n100.,0.\n",
                                    "", rigid_ok, step_static, end_step),
                   "构造塑性组合输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_plastic.inp", text,
                                          CCX_ERR_UNSUPPORTED, "材料非线性"),
                 "刚性体与材料非线性组合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*SURFACE,NAME=S1,TYPE=ELEMENT\n1,S1\n"
                       "*SURFACE,NAME=S2,TYPE=ELEMENT\n1,S2\n"
                       "*TIE,NAME=T1\nS1,S2\n",
                       rigid_ok, step_static, end_step),
                   "构造绑定组合输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_tie.inp", text,
                                          CCX_ERR_UNSUPPORTED, "接触/绑定"),
                 "刚性体与接触/绑定组合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP\n*DYNAMIC\n1.,1.\n",
                                    end_step),
                   "构造动力步输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_dynamic.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     spec.has_dynamic == 1,
                 "刚性体动力步应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP\n*FREQUENCY\n1\n",
                                    end_step),
                   "构造频率步输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_frequency.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     spec.has_frequency == 1,
                 "刚性体模态步应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", rigid_ok,
                       "*STEP\n*STATIC\n*END STEP\n*STEP\n*FREQUENCY\n1\n",
                       end_step),
                   "构造预载后模态输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_preload_frequency.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status == CCX_OK && spec.has_preload == 1 &&
                     spec.has_frequency == 1 &&
                     model.rigid_body_count == 1,
                 "刚性体线性静力预载后接模态应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", rigid_ok,
                       "*STEP\n*STATIC\n*END STEP\n*STEP\n*DYNAMIC\n1.,1.\n",
                       end_step),
                   "构造预载后动力输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_preload_dynamic.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status == CCX_OK && spec.has_preload == 1 &&
                     spec.has_dynamic == 1 &&
                     model.rigid_body_count == 1,
                 "刚性体线性静力预载后接动力应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n5,1,1.,4,1,-1.\n*RIGID BODY,NSET=TOP,"
                       "REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造方程冲突输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_equation_conflict.inp", text,
                                          0, "依赖自由度"),
                 "刚性体从节点已被 *EQUATION 约束时应明确报错");

    /* 梁节点和二维实体节点不支持刚性体从节点。 */
    {
        const char *beam_text =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n"
            "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
            "*NSET,NSET=TOP\n2\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
            "0.1,0.1\n0.,1.,0.\n"
            "*RIGID BODY,NSET=TOP,REF NODE=3,ROT NODE=4\n"
            "*STEP\n*STATIC\n*END STEP\n";
        const char *plane_text =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,2\n6,0,3\n"
            "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=TOP\n3\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,NSET=TOP,REF NODE=5,ROT NODE=6\n"
            "*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_beam_node.inp", beam_text, &model,
                                      &spec, &error);
        STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                         model.equation_count == 6,
                     "梁节点作为刚性体从节点应生成平移和转动共 6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        STRUCT_CHECK(rigid_parse_expect_error("rb_plane_node.inp",
                                              plane_text,
                                              CCX_ERR_UNSUPPORTED,
                                              "二维实体"),
                     "二维实体节点作为刚性体从节点应明确报错");
    }

    /* 直接模型接口检查方程系数、刚体位移场、旋转中心和冲突处理。 */
    {
        static const double coords[4][3] = {
            {1.0, 2.0, 3.0}, {10.0, 20.0, 30.0},
            {1.5, 1.0, 5.0}, {-1.0, 5.0, -1.0}
        };
        ccx_int node_list[2] = {2, 3};
        double t[3] = {0.1, -0.2, 0.3};
        double rotations[4][3] = {
            {0.0, 0.0, 0.0}, {0.01, 0.0, 0.0},
            {0.0, -0.02, 0.0}, {0.0, 0.0, 0.03}
        };
        double disp[24];
        int axis;
        int n;

        ccx_model_init(&model);
        ccx_error_init(&error);
        for (i = 0; i < 4; ++i) {
            STRUCT_REQUIRE(ccx_model_add_node(
                               &model, i + 1, coords[i], &error) == CCX_OK,
                           error.message);
        }
        status = ccx_model_add_rigid_body(&model, "R", 0, 1, node_list, 2,
                                          &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.rigid_body_count == 1 &&
                         model.rigid_bodies[0].node_count == 2 &&
                         model.equation_count == 6,
                     "直接接口应保存刚性体记录并生成 6 个方程");
        STRUCT_CHECK(model.equations[0].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[0], 2, 1,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[0], 0, 1,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[0], 1, 2,
                                                 -2.0) &&
                         rigid_equation_has_term(&model.equations[0], 1, 3,
                                                 -1.0),
                     "x 向方程系数应符合 u_x(node)-u_x(ref)-r_z*q_y+r_y*q_z=0");
        STRUCT_CHECK(model.equations[1].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[1], 2, 2,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[1], 0, 2,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[1], 1, 1,
                                                 2.0) &&
                         rigid_equation_has_term(&model.equations[1], 1, 3,
                                                 -0.5),
                     "y 向方程系数应符合 -r_z 系数与叉乘约定");
        STRUCT_CHECK(model.equations[2].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[2], 2, 3,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[2], 0, 3,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[2], 1, 1,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[2], 1, 2,
                                                 0.5),
                     "z 向方程系数应符合 r_y 与 -r_x 约定");
        for (n = 0; n < 4; ++n) {
            double theta[3];
            memset(disp, 0, sizeof(disp));
            for (axis = 0; axis < 3; ++axis) {
                theta[axis] = rotations[n][axis];
                disp[0 * 6 + axis] = t[axis];
                disp[1 * 6 + axis] = theta[axis];
            }
            for (i = 2; i < 4; ++i) {
                double r[3];
                for (axis = 0; axis < 3; ++axis) {
                    r[axis] = coords[i][axis] - coords[0][axis];
                }
                disp[i * 6 + 0] = t[0] + theta[1] * r[2] -
                                  theta[2] * r[1];
                disp[i * 6 + 1] = t[1] + theta[2] * r[0] -
                                  theta[0] * r[2];
                disp[i * 6 + 2] = t[2] + theta[0] * r[1] -
                                  theta[1] * r[0];
            }
            STRUCT_CHECK(rigid_equation_residual(&model, disp) < 1.0e-13,
                         "刚体平移和小转动位移场应精确满足刚性体方程");
        }
        status = ccx_model_add_rigid_body(&model, "R", 0, 1, node_list, 2,
                                          &error);
        STRUCT_CHECK(status != CCX_OK && model.rigid_body_count == 1 &&
                         model.equation_count == 6,
                     "重复刚性体依赖自由度应报错且不追加方程");
        status = ccx_model_add_rigid_body(&model, "EMPTY", 0, 1, NULL, 0,
                                          &error);
        STRUCT_CHECK(status != CCX_OK, "空节点列表应明确报错");
        ccx_model_free(&model);

        ccx_model_init(&model);
        ccx_error_init(&error);
        for (i = 0; i < 3; ++i) {
            STRUCT_REQUIRE(ccx_model_add_node(
                               &model, i + 1, coords[i], &error) == CCX_OK,
                           error.message);
        }
        {
            CcxMpcTerm terms[2];
            ccx_int single_node[1] = {2};
            terms[0].node_index = 2;
            terms[0].dof = 1;
            terms[0].coefficient = 1.0;
            terms[1].node_index = 0;
            terms[1].dof = 1;
            terms[1].coefficient = -1.0;
            STRUCT_REQUIRE(ccx_model_add_equation(&model, terms, 2,
                                                  &error) == CCX_OK,
                           error.message);
            status = ccx_model_add_rigid_body(&model, "R", 0, 1,
                                              single_node, 1, &error);
            STRUCT_CHECK(status != CCX_OK && model.rigid_body_count == 0 &&
                             model.equation_count == 1,
                         "已作为 *EQUATION 依赖自由度的节点不能再加入刚性体");
        }
        ccx_model_free(&model);
    }
}

/*
 * 检查 *RIGID BODY 的 ELSET 形式：三维实体单元节点展开、去重、跳过 REF/ROT、
 * 多块 ELSET 定义及错误边界，并比较 ELSET 与等价 NSET 的整体静力结果。
 */
static void test_rigid_body_elset(void)
{
    static const char *const step_static = "*STEP\n*STATIC\n";
    static const char *const end_step = "*END STEP\n";
    static const char *const two_cube_mesh =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "13,0.5,0.5,2\n14,0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=TOPALL\n5,6,7,8,9,10,11,12\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n";
    static const char *const two_tet_mesh =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n"
        "5,2,0,0\n6,3,0,0\n7,2,1,0\n8,2,0,1\n"
        "9,0.2,0.2,0.2\n10,5,5,5\n"
        "11,2.2,0.2,0.2\n12,6,6,6\n"
        "*ELEMENT,TYPE=C3D4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=C3D4,ELSET=E2\n2,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    ccx_int i;
    int j;

    /* 立方体单元集合展开为 8 个从节点并生成 24 个方程。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造 ELSET 立方体输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_cube.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 8 &&
                     model.equation_count == 24,
                 "ELSET 应把三维实体单元全部节点展开为从节点并生成方程");
    STRUCT_CHECK(strcmp(model.rigid_bodies[0].nset, "EALL") == 0,
                 "刚性体记录应保存 ELSET 名称");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        ccx_int node = model.rigid_bodies[0].node_indices[i];
        STRUCT_CHECK(node >= 0 && model.nodes[node].id >= 1 &&
                         model.nodes[node].id <= 8,
                     "ELSET 展开的从节点应来自单元节点");
        for (j = 0; j < i; ++j) {
            STRUCT_CHECK(model.rigid_bodies[0].node_indices[j] != node,
                         "ELSET 展开的从节点不应重复");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* ELSET 包含 REF NODE 时跳过该节点。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=8,ROT NODE=9\n",
                       step_static, end_step),
                   "构造 ELSET 含 REF 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_ref.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 7 &&
                     model.equation_count == 21,
                 "ELSET 中的 REF NODE 应被跳过");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        STRUCT_CHECK(model.rigid_bodies[0].node_indices[i] !=
                         model.rigid_bodies[0].ref_node_index &&
                         model.rigid_bodies[0].node_indices[i] !=
                             model.rigid_bodies[0].rot_node_index,
                     "ELSET 展开数组不应包含 REF/ROT 节点");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个共享节点的 C3D8 单元按节点去重为 12 个从节点。 */
    snprintf(text, sizeof(text),
             "%s*ELSET,ELSET=EBOTH\n1,2\n"
             "*RIGID BODY,ELSET=EBOTH,REF NODE=13,ROT NODE=14\n"
             "%s%s",
             two_cube_mesh, step_static, end_step);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_shared.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 12 &&
                     model.equation_count == 36,
                 "共享节点的多个单元应展开并去重为 12 个从节点");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        for (j = 0; j < (int)i; ++j) {
            STRUCT_CHECK(model.rigid_bodies[0].node_indices[j] !=
                             model.rigid_bodies[0].node_indices[i],
                         "多个单元的共享节点应只保留一次");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个不相交 ELSET 的多个刚性体块应共存。 */
    snprintf(text, sizeof(text),
             "%s"
             "*RIGID BODY,ELSET=E1,REF NODE=9,ROT NODE=10\n"
             "*RIGID BODY,ELSET=E2,REF NODE=11,ROT NODE=12\n"
             "%s%s",
             two_tet_mesh, step_static, end_step);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_multi.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 2 &&
                     model.rigid_bodies[0].node_count == 4 &&
                     model.rigid_bodies[1].node_count == 4 &&
                     model.equation_count == 24,
                 "两个不相交 ELSET 刚性体块应各自展开 4 个从节点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 重复同一 ELSET 的第二个刚性体应因依赖自由度冲突报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,ELSET=EALL,REF NODE=11,ROT NODE=12\n",
                       step_static, end_step),
                   "构造重复 ELSET 刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_overlap.inp", text, 0,
                                          "依赖自由度"),
                 "两个刚性体块共享从节点自由度时应明确报错");

    /* NSET 与 ELSET 同时给出应报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,ELSET=EALL,REF NODE=9,"
                       "ROT NODE=10\n",
                       step_static, end_step),
                   "构造 NSET 与 ELSET 同给输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_nset_elset.inp", text,
                                          CCX_ERR_INPUT, "不能同时"),
                 "NSET 与 ELSET 不能同时给出");

    /* ELSET 含桁架或二维实体单元时应明确拒绝。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*ELEMENT,TYPE=T3D2,ELSET=TRUSS\n2,9,11\n"
                       "*ELSET,ELSET=EBAD\n1,2\n",
                       "*RIGID BODY,ELSET=EBAD,REF NODE=10,ROT NODE=12\n",
                       step_static, end_step),
                   "构造含桁架的 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_truss.inp", text,
                                          CCX_ERR_UNSUPPORTED, "三维实体"),
                 "ELSET 含桁架单元应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*ELEMENT,TYPE=CPS4,ELSET=PLANE\n2,1,2,3,4\n"
                       "*ELSET,ELSET=EBAD\n1,2\n",
                       "*RIGID BODY,ELSET=EBAD,REF NODE=10,ROT NODE=12\n",
                       step_static, end_step),
                   "构造含二维实体的 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_plane.inp", text,
                                          CCX_ERR_UNSUPPORTED, "三维实体"),
                 "ELSET 含二维实体单元应明确报错");

    /* ELSET 从节点已被 *EQUATION 作为依赖自由度时应报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*EQUATION\n2\n5,1,1.,4,1,-1.\n",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造 ELSET 与方程冲突输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_equation.inp", text, 0,
                                          "依赖自由度"),
                 "ELSET 从节点与已有 *EQUATION 依赖冲突时应明确报错");

    /* ELSET 与等价 NSET 的整体静力结果应一致。 */
    {
        const char *rigid_lines[2] = {
            "*RIGID BODY,ELSET=E2,REF NODE=13,ROT NODE=14\n",
            "*RIGID BODY,NSET=TOPALL,REF NODE=13,ROT NODE=14\n"
        };
        double center_disp[2] = {0.0, 0.0};
        double reaction_sum[2] = {0.0, 0.0};
        int k;

        for (k = 0; k < 2; ++k) {
            size_t used = 0;
            STRUCT_REQUIRE(struct_append(text, sizeof(text), &used,
                                         "%s%s", two_cube_mesh,
                                         rigid_lines[k]),
                           "构造 ELSET/NSET 等价静力输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
                               "*STEP\n*STATIC\n*CLOAD\n13,3,-1.\n"
                               "*END STEP\n"),
                           "追加 ELSET/NSET 等价静力载荷失败");
            status = run_structure_case(k == 0 ? "rb_elset_static.inp"
                                               : "rb_nset_static.inp",
                                        text, &model, &spec, &result,
                                        &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            {
                ccx_int center = ccx_model_find_node(&model, 13);
                center_disp[k] = result.displacements[center * 3 + 2];
                for (i = 1; i <= 4; ++i) {
                    ccx_int node = ccx_model_find_node(&model, i);
                    reaction_sum[k] += result.reactions[node * 3 + 2];
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(center_disp[0] - center_disp[1]) < 1.0e-12 &&
                         fabs(center_disp[0]) > 1.0e-9,
                     "ELSET 刚性体与等价 NSET 刚性体中心位移应一致");
        STRUCT_CHECK(fabs(reaction_sum[0] - reaction_sum[1]) < 1.0e-10 &&
                         fabs(reaction_sum[0] - 1.0) < 1.0e-9,
                     "ELSET 与等价 NSET 刚性体总反力应一致并平衡外载");
    }
}

/*
 * 检查刚性体与桁架、实体、温度载荷、*EQUATION 链和错误组合的整体行为。
 */
static void test_rigid_body_overall(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;
    int axis;
    const char *end_step = "*END STEP\n";

    /* 两根竖向桁架：ROT NODE 广义力矩解析解。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "", "", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体双桁架力矩输入失败");
    status = run_structure_case("rb_two_bar_moment.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 5);
        ccx_int rot = ccx_model_find_node(&model, 6);
        double q = result.displacements[rot * 3 + 1];
        double u_ref[3];
        double theta[3];
        double r_data[2][3] = {{-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
        double my = 0.0;
        double force_sum = 0.0;

        STRUCT_CHECK(result.free_dof_count == 2,
                     "双桁架刚性体模型应只有 REF_z 与 ROT_y 两个自由方程");
        STRUCT_CHECK(fabs(q - 0.005) < 1.0e-12,
                     "ROT NODE y 广义转动应等于 2*M/(k*a^2)");
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.005) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] + 0.005) <
                             1.0e-12,
                     "刚性体端节点 z 位移应符合绕 REF 中心的小转动场");
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[2 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 1]) < 1.0e-12,
                     "绕 y 轴小转动不产生端节点 x、y 平移");
        STRUCT_CHECK(fabs(result.displacements[ref * 3 + 2]) < 1.0e-12,
                     "纯力矩下 REF 节点平移应为零");
        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        for (i = 0; i < 2; ++i) {
            int node_index = i == 0 ? 2 : 3;
            double expected[3];
            expected[0] = u_ref[0] + theta[1] * r_data[i][2] -
                          theta[2] * r_data[i][1];
            expected[1] = u_ref[1] + theta[2] * r_data[i][0] -
                          theta[0] * r_data[i][2];
            expected[2] = u_ref[2] + theta[0] * r_data[i][1] -
                          theta[1] * r_data[i][0];
            STRUCT_CHECK(fabs(result.displacements[node_index * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node_index * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node_index * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "刚性体从节点位移应精确满足 u=u_ref+theta×r");
        }
        for (i = 0; i < 2; ++i) {
            double x = model.nodes[i].xyz[0];
            double z = model.nodes[i].xyz[2];
            double fx = result.reactions[i * 3 + 0];
            double fz = result.reactions[i * 3 + 2];
            my += z * fx - x * fz;
        }
        for (i = 0; i < 4; ++i) {
            force_sum += result.reactions[i * 3 + 0] +
                         result.reactions[i * 3 + 1] +
                         result.reactions[i * 3 + 2];
        }
        STRUCT_CHECK(fabs(my + 1.0) < 1.0e-10,
                     "固定端反力矩应平衡 ROT NODE 的广义力矩");
        STRUCT_CHECK(fabs(force_sum) < 1.0e-10,
                     "全部结构节点反力合力应为零");
        STRUCT_CHECK(fabs(result.reactions[rot * 3 + 1] + 1.0) < 1.0e-10,
                     "ROT NODE 广义自由度反力应等于外加力矩的负值");
        STRUCT_CHECK(fabs(result.reactions[2 * 3 + 2] - 0.5) < 1.0e-10 &&
                         fabs(result.reactions[3 * 3 + 2] + 0.5) < 1.0e-10,
                     "刚性体从节点反力应等于杆端约束力");
        STRUCT_CHECK(result.max_free_residual < 1.0e-10,
                     "刚性体力矩算例自由方程残差过大");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两根竖向桁架：REF NODE 集中力解析解。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "", "", "",
                       "*CLOAD\n5,3,2.\n"),
                   "构造刚性体双桁架集中力输入失败");
    status = run_structure_case("rb_two_bar_force.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int rot = ccx_model_find_node(&model, 6);
        double ground_fz = result.reactions[0 * 3 + 2] +
                           result.reactions[1 * 3 + 2];
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.01) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] - 0.01) <
                             1.0e-12,
                     "REF 节点竖向集中力应使两端节点产生 P/(2*k) 平移");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 1]) < 1.0e-12,
                     "对称平移载荷下 ROT NODE 广义转动应为零");
        STRUCT_CHECK(fabs(ground_fz + 2.0) < 1.0e-10,
                     "固定端总反力应平衡 REF NODE 集中力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两根竖向桁架：温度载荷与刚性体组合。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "*EXPANSION\n1.e-5\n", "", "", "",
                       ""),
                   "构造刚性体双桁架温度输入失败");
    /* 在分析步内追加温度载荷。 */
    {
        size_t used = strlen(text);
        char *end_marker;

        end_marker = strstr(text, "*END STEP");
        STRUCT_REQUIRE(end_marker != NULL, "缺少分析步结束标记");
        *end_marker = '\0';
        used = strlen(text);
        STRUCT_REQUIRE(struct_append(text, sizeof(text), &used,
                                     "*TEMPERATURE\nALLN,100.\n"
                                     "*END STEP\n"),
                       "追加刚性体温度载荷失败");
    }
    status = run_structure_case("rb_two_bar_thermal.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        STRUCT_CHECK(fabs(result.displacements[2 * 3 + 2] - 0.001) < 1.0e-12 &&
                         fabs(result.displacements[3 * 3 + 2] - 0.001) <
                             1.0e-12,
                     "刚性体两端节点自由热膨胀应为 alpha*dT*L");
        STRUCT_CHECK(fabs(result.displacements[4 * 3 + 2] - 0.001) < 1.0e-12,
                     "REF 节点应随刚性体自由热膨胀平移");
        STRUCT_CHECK(fabs(result.element_stress[0]) < 1.0e-10 &&
                         fabs(result.element_stress[1]) < 1.0e-10,
                     "刚性体自由热膨胀杆应力应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* *EQUATION 链式依赖：附加节点依赖刚性体从节点。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n7,3,1.,3,3,-1.\n", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体链式方程输入失败");
    status = run_structure_case("rb_equation_chain.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int node7 = ccx_model_find_node(&model, 7);
        STRUCT_CHECK(node7 != CCX_INDEX_NONE &&
                         fabs(result.displacements[node7 * 3 + 2] -
                              result.displacements[2 * 3 + 2]) < 1.0e-12,
                     "链式 *EQUATION 应从刚性体从节点位移正确展开");
        STRUCT_CHECK(result.free_dof_count == 2,
                     "链式方程不应增加自由方程数");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 非零指定位移与刚性体按既有规则拒绝。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "",
                       "*BOUNDARY\n5,3,3,0.01\n", "", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造非零边界组合输入失败");
    status = run_structure_case("rb_nonzero_boundary.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "非零指定位移") !=
                                         NULL,
                 "刚性体与非零指定位移组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 刚性体之后追加的同依赖自由度 *EQUATION 应在求解前明确报错。 */
    STRUCT_REQUIRE(build_two_bar_rigid(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n3,3,1.,5,3,-1.\n", "",
                       "*CLOAD\n6,2,1.\n"),
                   "构造刚性体后方程冲突输入失败");
    status = run_structure_case("rb_equation_after.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "依赖自由度") !=
                                         NULL,
                 "刚性体后的重复依赖自由度应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8 立方体：顶面刚性体承受绕 y 轴力矩。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=BOT\n1,2,3,4\n*BOUNDARY\nBOT,1,3\n",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       "*STEP\n*STATIC\n*CLOAD\n10,2,1.\n", end_step),
                   "构造立方体刚性体力矩输入失败");
    status = run_structure_case("rb_cube_moment.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 9);
        ccx_int rot = ccx_model_find_node(&model, 10);
        double u_ref[3];
        double theta[3];
        double my = 0.0;
        double fy = 0.0;
        double fz = 0.0;

        STRUCT_CHECK(result.free_dof_count == 6,
                     "立方体刚性体顶面应保留 6 个刚性主自由度");
        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        STRUCT_CHECK(fabs(theta[1]) > 1.0e-6,
                     "绕 y 轴力矩应产生非零 y 向小转动");
        for (i = 5; i <= 8; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double r[3];
            double expected[3];
            for (axis = 0; axis < 3; ++axis) {
                r[axis] = model.nodes[node].xyz[axis] -
                          model.nodes[ref].xyz[axis];
            }
            expected[0] = u_ref[0] + theta[1] * r[2] -
                          theta[2] * r[1];
            expected[1] = u_ref[1] + theta[2] * r[0] -
                          theta[0] * r[2];
            expected[2] = u_ref[2] + theta[0] * r[1] -
                          theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "立方体顶面节点应满足刚性小转动位移场");
        }
        for (i = 1; i <= 4; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double x = model.nodes[node].xyz[0];
            double z = model.nodes[node].xyz[2];
            double fx = result.reactions[node * 3 + 0];
            double fzv = result.reactions[node * 3 + 2];
            my += z * fx - x * fzv;
            fy += result.reactions[node * 3 + 1];
            fz += fzv;
        }
        STRUCT_CHECK(fabs(my + 1.0) < 1.0e-9,
                     "立方体固定底面反力矩应平衡顶面刚性体力矩");
        STRUCT_CHECK(fabs(fy) < 1.0e-9 && fabs(fz) < 1.0e-9,
                     "立方体固定底面反力合力应为零");
        STRUCT_CHECK(fabs(result.reactions[rot * 3 + 1] + 1.0) < 1.0e-9,
                     "立方体 ROT NODE 广义反力应等于外加力矩负值");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* C3D8 立方体：重力体力与顶面刚性体组合。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "*DENSITY\n1.\n",
                       "*NSET,NSET=BOT\n1,2,3,4\n*BOUNDARY\nBOT,1,3\n",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       "*STEP\n*STATIC\n*DLOAD\n"
                       "EALL,GRAV,9.81,0.,0.,-1.\n", end_step),
                   "构造立方体刚性体重力输入失败");
    status = run_structure_case("rb_cube_gravity.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int ref = ccx_model_find_node(&model, 9);
        ccx_int rot = ccx_model_find_node(&model, 10);
        double u_ref[3];
        double theta[3];
        double fz = 0.0;

        for (axis = 0; axis < 3; ++axis) {
            u_ref[axis] = result.displacements[ref * 3 + axis];
            theta[axis] = result.displacements[rot * 3 + axis];
        }
        for (i = 1; i <= 4; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            fz += result.reactions[node * 3 + 2];
        }
        STRUCT_CHECK(fabs(fz - 9.81) < 1.0e-8,
                     "固定底面竖向反力总和应等于立方体重量");
        for (i = 5; i <= 8; ++i) {
            ccx_int node = ccx_model_find_node(&model, i);
            double r[3];
            double expected[3];
            for (axis = 0; axis < 3; ++axis) {
                r[axis] = model.nodes[node].xyz[axis] -
                          model.nodes[ref].xyz[axis];
            }
            expected[0] = u_ref[0] + theta[1] * r[2] -
                          theta[2] * r[1];
            expected[1] = u_ref[1] + theta[2] * r[0] -
                          theta[0] * r[2];
            expected[2] = u_ref[2] + theta[0] * r[1] -
                          theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node * 3 + 0] -
                              expected[0]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 1] -
                                  expected[1]) < 1.0e-12 &&
                             fabs(result.displacements[node * 3 + 2] -
                                  expected[2]) < 1.0e-12,
                         "重力作用下顶面节点仍应满足刚性体位移关系");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 检查梁/壳等带转动自由度节点的 *RIGID BODY 解析、方程系数、ELSET 展开、
 * 混合实体+梁/壳及错误边界。
 */
static void test_rigid_body_rotational_input(void)
{
    static const char *const beam_types[3] = {"B31R", "B32", "B32R"};
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int node2;
    ccx_int ref3;
    ccx_int rot4;
    int status;
    int k;
    size_t i;

    /* B31 单节点：平移 3 个方程加转动 3 个方程，系数与 r 一致。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_b31_node.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref3 = ccx_model_find_node(&model, 3);
    rot4 = ccx_model_find_node(&model, 4);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 1 &&
                     model.equation_count == 6,
                 "梁节点刚性体应生成 3 个平移和 3 个转动方程");
    {
        const CcxMpcEquation *eq;

        eq = rigid_equation_for_dof(&model, node2, 1);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 1, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 1, -1.0),
                     "梁节点 x 平移方程应只含从节点与 REF 平移项");
        eq = rigid_equation_for_dof(&model, node2, 2);
        STRUCT_CHECK(eq != NULL && eq->term_count == 3 &&
                         rigid_equation_has_term(eq, node2, 2, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 2, -1.0) &&
                         rigid_equation_has_term(eq, rot4, 3, 1.0),
                     "梁节点 y 平移方程应含 ROT 广义转角 q_z 项");
        eq = rigid_equation_for_dof(&model, node2, 3);
        STRUCT_CHECK(eq != NULL && eq->term_count == 3 &&
                         rigid_equation_has_term(eq, node2, 3, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 3, -1.0) &&
                         rigid_equation_has_term(eq, rot4, 2, -1.0),
                     "梁节点 z 平移方程应含 ROT 广义转角 -q_y 项");
        eq = rigid_equation_for_dof(&model, node2, 4);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 4, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 1, -1.0),
                     "梁节点转角自由度 4 应约束为 ROT 自由度 1");
        eq = rigid_equation_for_dof(&model, node2, 5);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 5, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 2, -1.0),
                     "梁节点转角自由度 5 应约束为 ROT 自由度 2");
        eq = rigid_equation_for_dof(&model, node2, 6);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 6, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 3, -1.0),
                     "梁节点转角自由度 6 应约束为 ROT 自由度 3");
    }
    {
        double disp[24];
        double q[3] = {0.01, -0.02, 0.03};
        double r[3] = {-1.0, 0.0, 0.0};
        int axis;

        memset(disp, 0, sizeof(disp));
        for (axis = 0; axis < 3; ++axis) {
            disp[rot4 * 6 + axis] = q[axis];
            disp[node2 * 6 + 3 + axis] = q[axis];
        }
        disp[node2 * 6 + 0] = q[1] * r[2] - q[2] * r[1];
        disp[node2 * 6 + 1] = q[2] * r[0] - q[0] * r[2];
        disp[node2 * 6 + 2] = q[0] * r[1] - q[1] * r[0];
        STRUCT_CHECK(rigid_equation_residual(&model, disp) < 1.0e-13,
                     "梁节点平移与转动场应精确满足刚性体方程");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31R、B32、B32R 节点同样生成 6 个方程。 */
    for (k = 0; k < 3; ++k) {
        int is_b32 = (k >= 1);
        ccx_int tip;

        snprintf(text, sizeof(text),
                 "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,3,0,0\n"
                 "5,10,20,30\n"
                 "*ELEMENT,TYPE=%s,ELSET=E1\n1,%s\n"
                 "*NSET,NSET=TIP\n%d\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                 "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
                 "0.1,0.1\n0.,1.,0.\n"
                 "*RIGID BODY,NSET=TIP,REF NODE=4,ROT NODE=5\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 beam_types[k], is_b32 ? "1,2,3" : "1,2",
                 is_b32 ? 3 : 2);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_beam_type.inp", text, &model,
                                      &spec, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip = ccx_model_find_node(&model, is_b32 ? 3 : 2);
        STRUCT_CHECK(model.equation_count == 6 &&
                         rigid_equation_for_dof(&model, tip, 4) != NULL &&
                         rigid_equation_for_dof(&model, tip, 5) != NULL &&
                         rigid_equation_for_dof(&model, tip, 6) != NULL,
                     "B31R/B32/B32R 梁节点应生成平移和转动共 6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 梁 ELSET 展开、按节点去重并跳过集合内 REF/ROT 节点。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*ELEMENT,TYPE=B31,ELSET=E2\n2,2,3\n"
             "*ELSET,ELSET=EB\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,ELSET=EB,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_beam_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 2 &&
                     model.equation_count == 12,
                 "梁 ELSET 应展开节点并跳过 REF NODE，生成 2*6 个方程");
    for (i = 0; i < (size_t)model.rigid_bodies[0].node_count; ++i) {
        STRUCT_CHECK(model.rigid_bodies[0].node_indices[i] !=
                         model.rigid_bodies[0].ref_node_index &&
                         model.rigid_bodies[0].node_indices[i] !=
                             model.rigid_bodies[0].rot_node_index,
                     "梁 ELSET 展开数组不应包含 REF/ROT 节点");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳 NSET：4 个节点共 24 个方程，转动方程与 ROT 自由度对应。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_s4_nset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 4 &&
                     model.equation_count == 24,
                 "S4 壳节点刚性体应生成 4*6 个方程");
    {
        const CcxMpcEquation *eq =
            rigid_equation_for_dof(&model, node2, 4);

        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 4, 1.0) &&
                         rigid_equation_has_term(
                             eq, model.rigid_bodies[0].rot_node_index,
                             1, -1.0),
                     "S4 壳节点转角自由度 4 应约束为 ROT 自由度 1 且方程仅含两项");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S8R 壳 ELSET：8 个节点共 48 个方程。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
             "9,2,0,0\n10,10,20,30\n"
             "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,ELSET=E1,REF NODE=9,ROT NODE=10\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_s8r_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 8 &&
                     model.equation_count == 48,
                 "S8R 壳 ELSET 应展开 8 个节点生成 48 个方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合 ELSET：C3D8 节点只生成平移方程，B31/S4 节点再生成转动方程。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "9,2,0,0\n10,3,0,0\n"
             "11,2,2,0\n12,3,2,0\n13,3,3,0\n14,2,3,0\n"
             "15,4,0,0\n16,20,30,40\n"
             "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n2,9,10\n"
             "*ELEMENT,TYPE=S4,ELSET=ESH\n3,11,12,13,14\n"
             "*ELSET,ELSET=EMIX\n1,2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SHELL SECTION,ELSET=ESH,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,ELSET=EMIX,REF NODE=15,ROT NODE=16\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_mixed_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 14 &&
                     model.equation_count == 60,
                 "混合 ELSET 应生成实体 8*3 加梁/壳 6*6 共 60 个方程");
    {
        ccx_int counts[14];
        size_t e;

        memset(counts, 0, sizeof(counts));
        for (e = 0; e < (size_t)model.equation_count; ++e) {
            ccx_int node = model.equations[e].terms[0].node_index;
            if (node >= 0 && node < 14) {
                ++counts[node];
            }
        }
        for (e = 0; e < 8; ++e) {
            STRUCT_CHECK(counts[e] == 3,
                         "混合 ELSET 中三维实体节点应只生成 3 个平移方程");
        }
        for (e = 8; e < 14; ++e) {
            STRUCT_CHECK(counts[e] == 6,
                         "混合 ELSET 中梁/壳节点应生成 6 个平移和转动方程");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合 NSET：实体节点 3 个方程，壳节点 6 个方程。 */
    {
        static const char *const prefix =
            "*NODE\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,2,0,0\n10,3,0,0\n"
            "11,2,2,0\n12,3,2,0\n13,3,3,0\n14,2,3,0\n"
            "20,4,0,0\n21,20,30,40\n"
            "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=S4,ELSET=ESH\n2,11,12,13,14\n"
            "*NSET,NSET=NMIX\n1,11\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
            "*SHELL SECTION,ELSET=ESH,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,NSET=NMIX,REF NODE=20,ROT NODE=21\n"
            "*STEP\n*STATIC\n*END STEP\n";

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_mixed_nset.inp", prefix, &model,
                                      &spec, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.rigid_bodies[0].node_count == 2 &&
                         model.equation_count == 9,
                     "混合 NSET 应按节点实际自由度生成 3+6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 带转动自由度的弹簧节点作为从节点应明确拒绝。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,2\n"
             "*SPRING,ELSET=ES\n4\n10.\n"
             "*NSET,NSET=TOP\n2\n"
             "*RIGID BODY,NSET=TOP,REF NODE=1,ROT NODE=3\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_spring_rot.inp", text,
                                          CCX_ERR_UNSUPPORTED,
                                          "弹簧/阻尼器"),
                 "只连接带转动自由度弹簧的节点应明确报错");

    /* 壳节点转动自由度与已有 *EQUATION 依赖冲突应报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*EQUATION\n2\n2,6,1.,1,6,-1.\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_shell_eq_rot.inp", text, 0,
                                          "依赖自由度"),
                 "壳节点转角自由度已被 *EQUATION 约束时应明确报错");

    /* 两个刚性体块共享壳节点转动自由度应报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_shell_overlap.inp", text, 0,
                                          "依赖自由度"),
                 "两个刚性体块共享壳节点转动自由度时应明确报错");

    /* 刚性体之后定义的 *EQUATION 重复依赖自由度由消元阶段明确报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*EQUATION\n2\n2,5,1.,1,5,-1.\n"
             "*STEP\n*STATIC\n*END STEP\n");
    status = run_structure_case("rb_beam_eq_after.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "重复") != NULL,
                 "刚性体之后重复依赖自由度的 *EQUATION 应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个刚性体互为 REF NODE 形成循环依赖应明确报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=N1,REF NODE=2,ROT NODE=3\n"
             "*RIGID BODY,NSET=N2,REF NODE=1,ROT NODE=3\n"
             "*STEP\n*STATIC\n*END STEP\n");
    status = run_structure_case("rb_cycle.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "循环") != NULL,
                 "刚性体互为主从形成循环依赖应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查梁/壳节点刚性体的静力解析行为：梁端部解析位移/转角/反力/力矩、
 * 纯刚体转动零应变/零内力、壳膜解析、混合实体+梁刚体纯转动。
 */
static void test_rigid_body_rotational_overall(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    ccx_int node1;
    ccx_int node2;
    ccx_int node3;
    ccx_int ref;
    ccx_int rot;

    /* B31 悬臂端部刚性体 + REF 集中力 + ROT 广义力矩解析解。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,0,0,1\n3,0,0,1\n4,10,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.05\n1.,0.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*CLOAD\n3,1,1.\n4,2,0.5\n*END STEP\n");
    status = run_structure_case("rb_b31_bend.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 4);
    {
        double inertia = 0.05 * 0.1 * 0.1 * 0.1 / 12.0;
        double shear_modulus = 1000.0 / (2.0 * 1.3);
        double shear_area = (5.0 / 6.0) * 0.1 * 0.05;
        double length = 1.0;
        double force = 1.0;
        double moment = 0.5;
        double expected_u = force * length * length * length /
                                (3.0 * 1000.0 * inertia) +
                            force * length / (shear_modulus * shear_area) +
                            moment * length * length /
                                (2.0 * 1000.0 * inertia);
        double expected_theta = force * length * length /
                                    (2.0 * 1000.0 * inertia) +
                                moment * length / (1000.0 * inertia);

        STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 0] - expected_u) <
                         1.0e-8 * expected_u,
                     "梁端刚性体位移应等于 Timoshenko 梁端部位移解析解");
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 1] - expected_theta) <
                         1.0e-8 * expected_theta,
                     "梁端刚性体转角应等于梁端部转角解析解");
        STRUCT_CHECK(fabs(result.displacements[ref * 3 + 0] - expected_u) <
                         1.0e-8 * expected_u &&
                         fabs(result.displacements[rot * 3 + 1] -
                              expected_theta) <
                             1.0e-8 * expected_theta,
                     "REF 平移与 ROT 广义转角应分别等于梁端部位移和转角");
        STRUCT_CHECK(fabs(result.reactions[node1 * 3 + 0] + force) < 1.0e-8 &&
                         fabs(result.reaction_moments[node1 * 3 + 1] +
                              (length * force + moment)) < 1.0e-8,
                     "梁端刚性体固定端反力和反力矩应平衡外载");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 0]) < 1.0e-10 &&
                         fabs(result.displacements[rot * 3 + 2]) < 1.0e-10,
                     "仅施加绕 y 弯矩时其余广义转角应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B32 悬臂端部节点刚性体应给出与直接端载一致的弯曲位移。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,0,0,1\n3,0,0,2\n4,0,0,2\n5,10,20,30\n"
             "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
             "*NSET,NSET=TIP\n3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.2\n1.,0.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=4,ROT NODE=5\n"
             "*STEP\n*STATIC\n*CLOAD\n4,1,1.\n*END STEP\n");
    status = run_structure_case("rb_b32_bend.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 4);
    {
        double expected = 8.0 /
                          (3.0 * 210000.0 * (0.2 * 0.1 * 0.1 * 0.1 / 12.0));

        STRUCT_CHECK(fabs(result.displacements[node3 * 3 + 0] - expected) <
                         0.01 * expected &&
                         fabs(result.displacements[ref * 3 + 0] - expected) <
                         0.01 * expected,
                     "B32 端部刚性体位移应接近 Euler 梁解析解");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 纯刚体转动：梁全部节点从属刚性体，弹簧提供转动刚度，零应变零内力。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,0,0,0\n4,0,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,4\n"
             "*NSET,NSET=TIP\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n3\n100.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*BOUNDARY\n3,1,3\n4,1,2\n"
             "*STEP\n*STATIC\n*CLOAD\n4,3,2.\n*END STEP\n");
    status = run_structure_case("rb_b31_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 4);
    {
        double q = 2.0 / 100.0;

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 1] - q) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 1] -
                              2.0 * q) < 1.0e-12,
                     "梁纯刚体转动节点位移应等于 q×r");
        STRUCT_CHECK(fabs(result.rotations[node1 * 3 + 2] - q) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 2] - q) < 1.0e-12,
                     "梁纯刚体转动节点转角应等于广义转角 q");
        STRUCT_CHECK(fabs(result.displacements[rot * 3 + 2] - q) < 1.0e-12 &&
                         rigid_result_zero_stress(&model, &result),
                     "梁纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳膜解析：左边界固定，右边界刚性体平动，σyy=νσxx。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,1,0.5,0\n6,10,10,10\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=RIGHT\n2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n5,2,3\n6,1,3\n"
             "*RIGID BODY,NSET=RIGHT,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*CLOAD\n5,1,1.\n*END STEP\n");
    status = run_structure_case("rb_s4_membrane.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 5);
    rot = ccx_model_find_node(&model, 6);
    {
        double expected = (1.0 - 0.09) / (1000.0 * 0.1);
        double reaction_sum = 0.0;
        ccx_int left1 = ccx_model_find_node(&model, 1);
        ccx_int left4 = ccx_model_find_node(&model, 4);

        reaction_sum = result.reactions[left1 * 3 + 0] +
                       result.reactions[left4 * 3 + 0];
        STRUCT_CHECK(fabs(result.displacements[node2 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[node3 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[ref * 3] - expected) <
                         1.0e-9,
                     "S4 刚体边膜拉伸位移应为 FL(1-ν²)/(EtW)");
        STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3]) < 1.0e-12 &&
                         fabs(result.displacements[rot * 3]) < 1.0e-12,
                     "S4 刚体边应保持零横向位移和零广义转角");
        STRUCT_CHECK(fabs(reaction_sum + 1.0) < 1.0e-9,
                     "S4 壳固定边总反力应平衡外载");
        STRUCT_CHECK(fabs(result.nodal_stress[node2 * 6 + 0] - 10.0) < 1.0e-7 &&
                         fabs(result.nodal_stress[node2 * 6 + 1] - 3.0) <
                             1.0e-7,
                     "S4 壳膜应力应为 σxx=10、σyy=3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S8R 壳膜解析：右边界刚性体平动，解析应力与位移一致。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
             "9,1,0.5,0\n10,10,10,10\n"
             "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
             "*NSET,NSET=RIGHT\n2,3,6\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n5,2,2\n7,2,2\n"
             "9,2,3\n10,1,3\n"
             "*RIGID BODY,NSET=RIGHT,REF NODE=9,ROT NODE=10\n"
             "*STEP\n*STATIC\n*CLOAD\n9,1,1.\n*END STEP\n");
    status = run_structure_case("rb_s8r_membrane.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    ref = ccx_model_find_node(&model, 9);
    {
        double expected = (1.0 - 0.09) / (1000.0 * 0.1);

        STRUCT_CHECK(fabs(result.displacements[node2 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[node3 * 3] - expected) <
                         1.0e-9 &&
                         fabs(result.displacements[ref * 3] - expected) <
                         1.0e-9,
                     "S8R 刚体边膜拉伸位移应为 FL(1-ν²)/(EtW)");
        STRUCT_CHECK(fabs(result.nodal_stress[node2 * 6 + 0] - 10.0) < 1.0e-7 &&
                         fabs(result.nodal_stress[node2 * 6 + 1] - 3.0) <
                             1.0e-7,
                     "S8R 壳膜应力应为 σxx=10、σyy=3");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳纯刚体转动：全部节点从属刚性体，弹簧提供转动刚度。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
             "5,0,0,0\n6,0,0,0\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*SPRING,ELSET=ES\n1\n50.\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*BOUNDARY\n5,1,3\n6,2,3\n"
             "*STEP\n*STATIC\n*CLOAD\n6,1,3.\n*END STEP\n");
    status = run_structure_case("rb_s4_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node3 = ccx_model_find_node(&model, 3);
    rot = ccx_model_find_node(&model, 6);
    {
        double q = 3.0 / 50.0;

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 2]) < 1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 2] - q) <
                             1.0e-12,
                     "S4 纯刚体转动节点位移应等于 q×(x,y,0)");
        STRUCT_CHECK(fabs(result.rotations[node1 * 3] - q) < 1.0e-12 &&
                         fabs(result.rotations[node3 * 3] - q) < 1.0e-12,
                     "S4 纯刚体转动节点转角应等于广义转角 q");
        STRUCT_CHECK(fabs(result.displacements[rot * 3] - q) < 1.0e-12 &&
                         rigid_result_zero_stress(&model, &result),
                     "S4 纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合实体+梁 ELSET 纯刚体转动：实体节点与梁节点运动一致且零内力。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "9,2,0,0\n10,3,0,0\n11,0,0,0\n12,0,0,0\n"
             "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n2,9,10\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n3,12\n"
             "*ELSET,ELSET=EMIX\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n3\n100.\n"
             "*RIGID BODY,ELSET=EMIX,REF NODE=11,ROT NODE=12\n"
             "*BOUNDARY\n11,1,3\n12,1,2\n"
             "*STEP\n*STATIC\n*CLOAD\n12,3,1.\n*END STEP\n");
    status = run_structure_case("rb_mixed_rigid_rotation.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    {
        double q = 1.0 / 100.0;
        ccx_int beam_node = ccx_model_find_node(&model, 9);
        ccx_int node4 = ccx_model_find_node(&model, 4);

        STRUCT_CHECK(fabs(result.displacements[node1 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[node1 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.displacements[node2 * 3 + 1] - q) <
                             1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 0] + q) <
                             1.0e-12 &&
                         fabs(result.displacements[node3 * 3 + 1] - q) <
                             1.0e-12 &&
                         fabs(result.displacements[node4 * 3 + 0] + q) <
                             1.0e-12 &&
                         fabs(result.displacements[node4 * 3 + 1]) < 1.0e-12 &&
                         fabs(result.displacements[beam_node * 3 + 1] -
                              2.0 * q) < 1.0e-12,
                     "混合实体+梁刚体转动节点位移应等于 q×r");
        STRUCT_CHECK(fabs(result.rotations[node3 * 3 + 2]) < 1.0e-12 &&
                         fabs(result.rotations[beam_node * 3 + 2] - q) <
                             1.0e-12,
                     "混合模型实体无物理转角、梁节点转角应等于广义转角 q");
        STRUCT_CHECK(rigid_result_zero_stress(&model, &result),
                     "混合实体+梁纯刚体转动应无应变和无内力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *KINEMATIC 转动自由度 4～6 在梁/壳节点上的方程生成与错误边界。
 */
static void test_kinematic_rotational_input_and_equations(void)
{
    static const char *const type_names[10] = {
        "B31", "B31R", "B32", "B32R", "S3", "S4", "S4R", "S6", "S8", "S8R"
    };
    static const char *const connectivities[10] = {
        "1,2", "1,2", "1,2,3", "1,2,3", "1,2,3", "1,2,3,4",
        "1,2,3,4", "1,2,3,4,5,6", "1,2,3,4,5,6,7,8", "1,2,3,4,5,6,7,8"
    };
    static const char *const beam_section =
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n";
    static const char *const shell_section =
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n";
    static const char *const nodes =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "20,2,0,0\n";
    static const char *const b31_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[4096];
    int i;
    int status;

    for (i = 0; i < 10; ++i) {
        int is_beam = (i < 4);
        snprintf(text, sizeof(text),
                 "%s*ELEMENT,TYPE=%s,ELSET=E1\n1,%s\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n%s"
                 "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
                 "*COUPLING,REF NODE=20,SURFACE=TIP,CONSTRAINT NAME=C1\n"
                 "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
                 nodes, type_names[i], connectivities[i],
                 is_beam ? beam_section : shell_section);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_structure_case("kin_rot_type.inp", text, &model, &spec,
                                      &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.equation_count == 3 &&
                         model.equations[0].terms[0].node_index == 1 &&
                         model.equations[0].terms[0].dof == 4 &&
                         model.equations[1].terms[0].dof == 5 &&
                         model.equations[2].terms[0].dof == 6,
                     "梁/壳节点转动耦合应生成 3 个整体转动方程");
        STRUCT_CHECK(model.equations[2].terms[1].node_index == 8 &&
                         model.equations[2].terms[1].dof == 6 &&
                         fabs(model.equations[2].terms[1].coefficient + 1.0) <
                             1.0e-12,
                     "转动方程应把表面节点自由度约束到参考节点同向自由度");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 参考节点位于节点面中时跳过参考节点自身，只约束其余表面节点。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n3\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n");
    status = parse_structure_case("kin_rot_ref_in_surface.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.equation_count == 3,
                 "含参考节点的节点面应只对其余节点生成转动方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 表面节点转动自由度固定与耦合方程冲突。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*BOUNDARY\n2,4,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_fixed_dep.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "固定") != NULL,
                 "耦合依赖转动自由度同时被固定边界约束应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 与 *EQUATION 形成循环依赖。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*EQUATION\n2\n3,4,1.,2,4,-1.\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_cycle.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "循环") != NULL,
                 "耦合转动方程与 *EQUATION 形成循环依赖应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个相同耦合块产生重复依赖自由度。 */
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C2\n"
             "*KINEMATIC\n4,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             b31_prefix);
    status = run_structure_case("kin_rot_duplicate.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "重复") != NULL,
                 "重复运动耦合依赖自由度应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 耦合转动从节点与 *RIGID BODY 从节点冲突。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*NSET,NSET=TIP\n2\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("kin_rot_rigid_conflict.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status != CCX_OK &&
                     strstr(error.message, "依赖自由度") != NULL,
                 "耦合转动依赖自由度与刚性体冲突应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 比较两个静力结果在指定节点范围内的位移、转角和单元应力最大绝对差。
 * 依赖自由度上的反力/反力矩属于 MPC 投影后的内部量，不与直接模型逐项比较，
 * 固支节点反力由各算例单独检查。
 * a、b：待比较结果；node_count：比较前 node_count 个节点；element_count：
 * 比较前 element_count 个单元积分点，0 表示不比较单元应力。
 * 返回值：最大绝对差。
 */
static double kinematic_result_max_difference(const CcxStaticResult *a,
                                              const CcxStaticResult *b,
                                              ccx_int node_count,
                                              ccx_int element_count)
{
    double maximum = 0.0;
    ccx_int i;
    ccx_int e;

    for (i = 0; i < node_count * 3; ++i) {
        double difference;

        difference = fabs(a->displacements[i] - b->displacements[i]);
        if (difference > maximum) {
            maximum = difference;
        }
        difference = fabs(a->rotations[i] - b->rotations[i]);
        if (difference > maximum) {
            maximum = difference;
        }
    }
    for (e = 0; e < element_count; ++e) {
        ccx_int offset = a->element_ip_offset[e];
        ccx_int offset_b = b->element_ip_offset[e];
        int ip;

        for (ip = 0; ip < a->element_ip_count[e]; ++ip) {
            int component;

            for (component = 0; component < 6; ++component) {
                double difference =
                    fabs(a->element_stress[(offset + ip) * 6 + component] -
                         b->element_stress[(offset_b + ip) * 6 + component]);
                if (difference > maximum) {
                    maximum = difference;
                }
            }
        }
    }
    return maximum;
}

/*
 * 检查 *KINEMATIC 转动耦合的整体静力解析、直接载荷等价、刚体零应变、
 * 反应力矩和组合平移-转动参考点位置项。
 */
static void test_kinematic_rotational_overall(void)
{
    static const char *const beam31_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const beam32_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n3\n"
        "*COUPLING,REF NODE=4,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const shell4_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=5,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const shell8r_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n9,2,0,0\n"
        "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=9,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const beam31_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const beam32_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n4,2,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=E1\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const shell4_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n";
    static const char *const shell8r_plain =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n9,2,0,0\n"
        "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n1,1,6\n4,1,6\n8,1,6\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult reference;
    CcxError error;
    char text[4096];
    ccx_int node2;
    ccx_int ref_node;
    int axis;
    int status;

    /* B31 纯转动耦合扭转与直接端部力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,4,1.\n*END STEP\n",
             beam31_plain);
    status = run_structure_case("kin_b31_torsion_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam31_prefix);
    status = run_structure_case("kin_b31_torsion_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "B31 耦合表面节点转动应与参考节点转动相同");
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0]) > 1.0 &&
                     fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 2]) < 1.0e-10,
                 "B31 纯扭转耦合应只产生绕梁轴的转角");
    STRUCT_CHECK(fabs(result.displacements[node2 * 3 + 0]) < 1.0e-12 &&
                     fabs(result.displacements[node2 * 3 + 1]) < 1.0e-12 &&
                     fabs(result.displacements[node2 * 3 + 2]) < 1.0e-12,
                 "B31 纯转动耦合不应产生平移位移");
    STRUCT_CHECK(fabs(result.reaction_moments[0 * 3 + 0] + 1.0) < 1.0e-8,
                 "B31 固支端扭转反力矩应平衡外加力矩");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "B31 耦合扭转自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 2, 1) <
                     1.0e-9,
                 "B31 转动耦合扭转结果应与直接端部力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 扭转解析值：矩形截面闭式扭转常数下的 TL/(GJ)。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam31_prefix);
    status = run_structure_case("kin_b31_torsion_analytic.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double j = 0.1406 * 0.1 * 0.1 * 0.1 * 0.1;
        double g = 1000.0 / (2.0 * (1.0 + 0.3));
        double expected = 1.0 / (g * j);
        node2 = ccx_model_find_node(&model, 2);
        ref_node = ccx_model_find_node(&model, 3);
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0]) > 0.0 &&
                         fabs(result.rotations[ref_node * 3 + 0] -
                              result.rotations[node2 * 3 + 0]) < 1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 0] - expected) /
                                 expected < 0.02,
                     "B31 矩形截面耦合扭转角应接近 TL/(GJ)");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B32 纯转动耦合扭转与直接端部力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.\n*END STEP\n",
             beam32_plain);
    status = run_structure_case("kin_b32_torsion_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n4,4,1.\n*END STEP\n",
             beam32_prefix);
    status = run_structure_case("kin_b32_torsion.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 3);
    ref_node = ccx_model_find_node(&model, 4);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 0]) > 1.0 &&
                     fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10,
                 "B32 耦合表面节点转角应等于参考节点扭转角");
    STRUCT_CHECK(fabs(result.reaction_moments[0 * 3 + 0] + 1.0) < 1.0e-8,
                 "B32 固支端扭转反力矩应平衡外加力矩");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 3, 1) <
                     1.0e-9,
                 "B32 转动耦合扭转结果应与直接端部力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳单节点转动耦合与直接节点力矩等价。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,5,1.\n*END STEP\n",
             shell4_plain);
    status = run_structure_case("kin_s4_rot_direct.inp", text, &model, &spec,
                                &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n5,5,1.\n*END STEP\n",
             shell4_prefix);
    status = run_structure_case("kin_s4_rot_coupled.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 5);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "S4 壳表面节点三个转动自由度应等于参考节点转动");
    STRUCT_CHECK(result.max_free_residual < 1.0e-8,
                 "S4 壳转动耦合自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 4, 1) <
                     1.0e-9,
                 "S4 转动耦合结果应与直接节点力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 组合平移+转动耦合参考点偏移的载荷等效与位置项。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,3,2.\n2,5,-2.\n*END STEP\n",
             beam31_plain);
    status = run_structure_case("kin_b31_offset_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*BOUNDARY\n1,1,6\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,3,2.\n*END STEP\n");
    status = run_structure_case("kin_b31_offset_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    {
        double r[3] = {model.nodes[node2].xyz[0] -
                           model.nodes[ref_node].xyz[0],
                       model.nodes[node2].xyz[1] -
                           model.nodes[ref_node].xyz[1],
                       model.nodes[node2].xyz[2] -
                           model.nodes[ref_node].xyz[2]};
        double theta[3] = {result.rotations[ref_node * 3 + 0],
                           result.rotations[ref_node * 3 + 1],
                           result.rotations[ref_node * 3 + 2]};
        STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] - theta[0]) <
                         1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 1] - theta[1]) <
                             1.0e-12 &&
                         fabs(result.rotations[node2 * 3 + 2] - theta[2]) <
                             1.0e-12,
                     "组合耦合表面节点转动应等于参考节点转动");
        for (axis = 0; axis < 3; ++axis) {
            double cross[3];
            cross[0] = theta[1] * r[2] - theta[2] * r[1];
            cross[1] = theta[2] * r[0] - theta[0] * r[2];
            cross[2] = theta[0] * r[1] - theta[1] * r[0];
            STRUCT_CHECK(fabs(result.displacements[node2 * 3 + axis] -
                              (result.displacements[ref_node * 3 + axis] +
                               cross[axis])) < 1.0e-10,
                         "组合耦合位移应满足 u_node=u_ref+theta×r");
        }
        STRUCT_CHECK(fabs(r[0]) > 0.5 &&
                         fabs(result.rotations[ref_node * 3 + 1]) > 1.0 &&
                         fabs(result.displacements[ref_node * 3 + 2]) > 1.0,
                     "参考点偏移应通过位置项产生非零参考位移");
        STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 2,
                                                     1) < 1.0e-8,
                     "组合耦合结果应与参考点等效直接载荷模型一致");
        ccx_static_result_free(&result);
        ccx_static_result_free(&reference);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* S8R 壳转动耦合与直接节点力矩等价比较。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,5,1.\n*END STEP\n",
             shell8r_plain);
    status = run_structure_case("kin_s8r_rot_direct.inp", text, &model,
                                &spec, &reference, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n9,5,1.\n*END STEP\n",
             shell8r_prefix);
    status = run_structure_case("kin_s8r_rot_coupled.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 9);
    STRUCT_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                      result.rotations[ref_node * 3 + 0]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 1] -
                          result.rotations[ref_node * 3 + 1]) < 1.0e-12 &&
                     fabs(result.rotations[node2 * 3 + 2] -
                          result.rotations[ref_node * 3 + 2]) < 1.0e-12,
                 "S8R 壳表面节点三个转动自由度应等于参考节点转动");
    STRUCT_CHECK(result.max_free_residual < 1.0e-7,
                 "S8R 壳转动耦合自由方程残差应接近零");
    STRUCT_CHECK(kinematic_result_max_difference(&result, &reference, 8, 1) <
                     1.0e-8,
                 "S8R 转动耦合结果应与直接节点力矩模型一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 全节点刚体转动：参考点弹簧提供转动刚度，梁应零应变零内力。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,0,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SPRING,ELSET=ES\n5\n100.\n"
             "*SURFACE,TYPE=NODE,NAME=ALLB\n1\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=ALLB,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n"
             "*BOUNDARY\n3,1,3\n3,4,4\n3,6,6\n"
             "*STEP\n*STATIC\n*CLOAD\n3,5,2.\n*END STEP\n");
    status = run_structure_case("kin_rigid_rotation.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 1);
    ref_node = ccx_model_find_node(&model, 2);
    {
        ccx_int n1 = ccx_model_find_node(&model, 1);
        ccx_int n2 = ccx_model_find_node(&model, 2);
        ccx_int n3 = ccx_model_find_node(&model, 3);
        double theta = 2.0 / 100.0;
        STRUCT_CHECK(result.free_dof_count == 1 &&
                         fabs(result.rotations[n1 * 3 + 1] - theta) <
                             1.0e-12 &&
                         fabs(result.rotations[n2 * 3 + 1] - theta) <
                             1.0e-12 &&
                         fabs(result.rotations[n3 * 3 + 1] - theta) <
                             1.0e-12,
                     "全节点转动耦合应使梁节点与参考节点转角等于 M/k");
        STRUCT_CHECK(fabs(result.displacements[n1 * 3 + 2] + theta) <
                         1.0e-12 &&
                         fabs(result.displacements[n2 * 3 + 2] + 2.0 * theta) <
                             1.0e-12 &&
                         fabs(result.displacements[n3 * 3 + 2]) < 1.0e-12,
                     "绕参考点刚体转动应满足 u=theta×r");
        STRUCT_CHECK(rigid_result_zero_stress(&model, &result),
                     "全节点绕参考点刚体转动应无应变和无内力");
        (void)node2;
        (void)ref_node;
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/*
 * 运行全部阶段3结构单元和整体算例测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
/*
 * 检查 MASS 点质量单元的线性静力行为：弹簧-质量解析解、重力与离心载荷、
 * 二维/轴对称节点活动自由度、多点约束质量投影和无积分点结果布局。
 */
static void test_mass_static_overall(void)
{
    static const char *const spring_gravity =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,1.,0.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring_centrifugal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n3.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,5.,0.,0.,0.,0.,0.,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const plane_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n1.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*BOUNDARY\nLEFT,1,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const plane_mass_cload =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n1.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*NSET,NSET=LEFT\n1,4\n"
        "*BOUNDARY\nLEFT,1,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const axisym_mass =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n4.\n"
        "*BOUNDARY\n1,1,2\n4,1,2\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,3.,0.,0.,0.,0.,1.,0.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const axisym_mass_cload =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
        "*MASS,ELSET=EM\n4.\n"
        "*BOUNDARY\n1,1,2\n4,1,2\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,24.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const equation_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM\n1.5\n"
        "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*STATIC\n*DLOAD\nEM,GRAV,10.,1.,0.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult cload_result;
    CcxError error;
    unsigned char *active = NULL;
    double cload_displacements[32];
    double reaction_sum;
    int status;
    int i;

    /* 弹簧+质量重力：u=F/k，固定端反力平衡，MASS 无积分点。 */
    status = run_structure_case("mass_spring_gravity.inp", spring_gravity,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.2) < 1.0e-12,
                 "MASS 重力位移应为 m*g/k");
    STRUCT_CHECK(fabs(result.reactions[0] + 20.0) < 1.0e-10,
                 "MASS 重力固定端反力应平衡总载荷");
    STRUCT_CHECK(result.free_dof_count == 1,
                 "弹簧+MASS 模型应只有一个自由方程");
    STRUCT_CHECK(result.element_ip_count[1] == 0 &&
                     result.element_ip_offset[1] ==
                         result.element_ip_offset[0] &&
                     result.element_ip_offset[2] ==
                         result.element_ip_offset[1] &&
                     fabs(result.element_axial_force[1]) < 1.0e-30,
                 "MASS 单元不应产生积分点或内力结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 弹簧+质量离心：u=m*omega^2*r/k。 */
    status = run_structure_case("mass_spring_centrif.inp",
                                spring_centrifugal, &model, &spec, &result,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.3) < 1.0e-12,
                 "MASS 离心位移应为 m*omega^2*r/k");
    STRUCT_CHECK(fabs(result.reactions[0] + 30.0) < 1.0e-10,
                 "MASS 离心固定端反力应平衡总载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体节点上的 MASS 只激活面内平移自由度，重力与等效集中力一致。 */
    status = run_structure_case("mass_plane.inp", plane_mass, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 4,
                 "平面实体节点上的 MASS 不应增加面外自由度");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(active[1 * 6] && active[1 * 6 + 1] &&
                     !active[1 * 6 + 2] && !active[1 * 6 + 3],
                 "平面节点 MASS 只应激活两个面内平移自由度");
    free(active);
    active = NULL;
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        reaction_sum += result.reactions[i];
    }
    STRUCT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-9,
                 "平面 MASS 重力总反力应为 -m*g");
    STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2]) < 1.0e-30 &&
                     fabs(result.reactions[1 * 3 + 2]) < 1.0e-30,
                 "平面 MASS 重力不应产生面外位移或反力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("mass_plane_cload.inp", plane_mass_cload,
                                &model, &spec, &cload_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        cload_displacements[i] = cload_result.displacements[i];
    }
    ccx_static_result_free(&cload_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    /* 重新求解重力算例以逐节点比较位移。 */
    status = run_structure_case("mass_plane_compare.inp", plane_mass,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        STRUCT_CHECK(fabs(result.displacements[i] -
                          cload_displacements[i]) <
                         1.0e-12 * (1.0 + fabs(cload_displacements[i])),
                     "MASS 重力应与等效节点集中力位移一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 轴对称节点上的 MASS 离心载荷与等效径向集中力一致。 */
    status = run_structure_case("mass_axisym.inp", axisym_mass, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.displacements[1 * 3] > 0.0,
                 "轴对称 MASS 离心应产生正向径向位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("mass_axisym_cload.inp", axisym_mass_cload,
                                &model, &spec, &cload_result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        cload_displacements[i] = cload_result.displacements[i];
    }
    ccx_static_result_free(&cload_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    status = run_structure_case("mass_axisym_compare.inp", axisym_mass,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        STRUCT_CHECK(fabs(result.displacements[i] -
                          cload_displacements[i]) <
                         1.0e-12 * (1.0 + fabs(cload_displacements[i])),
                     "MASS 离心应与等效径向集中力位移一致");
    }
    STRUCT_CHECK(fabs(result.displacements[1 * 3 + 2]) < 1.0e-30,
                 "轴对称 MASS 不应产生活动平面外的位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 轴对称 MASS 的离心轴必须平行全局 y 轴。 */
    {
        static const char *const wrong_axis =
            "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
            "*ELEMENT,TYPE=CAX4,ELSET=EC\n1,1,2,3,4\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
            "*SOLID SECTION,ELSET=EC,MATERIAL=EL\n"
            "*MASS,ELSET=EM\n4.\n"
            "*BOUNDARY\n1,1,2\n4,1,2\n"
            "*STEP\n*STATIC\n*DLOAD\nEM,CENTRIF,3.,0.,0.,0.,0.,0.,1.\n"
            "*END STEP\n";
        status = run_structure_case("mass_axisym_bad_axis.inp", wrong_axis,
                                    &model, &spec, &result, &error);
        STRUCT_CHECK(status != CCX_OK && strstr(error.message, "y 轴") != NULL,
                     "轴对称节点 MASS 离心轴不平行 y 轴时应拒绝");
        if (status == CCX_OK) {
            ccx_static_result_free(&result);
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* *EQUATION 连接的 MASS 质量与载荷参与 MPC 投影。 */
    status = run_structure_case("mass_equation.inp", equation_mass, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 1,
                 "MASS 与 *EQUATION 组合应只有一个自由方程");
    STRUCT_CHECK(fabs(result.displacements[0] - 0.3) < 1.0e-12 &&
                     fabs(result.displacements[1 * 3] - 0.3) < 1.0e-12,
                 "MPC 连接的 MASS 总质量与重力应投影到同一自由方程");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 几何非线性静力明确拒绝 MASS，不静默忽略点质量。 */
    {
        static const char *const nlgeom_mass =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
            "*SPRING,ELSET=ES\n100.\n"
            "*MASS,ELSET=EM\n2.\n"
            "*BOUNDARY\n1,1,6\n2,2,3\n"
            "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,10.\n*END STEP\n";
        status = run_structure_case("mass_nlgeom.inp", nlgeom_mass, &model,
                                    &spec, &result, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "MASS") != NULL,
                     "几何非线性静力应明确拒绝 MASS 点质量单元");
        if (status == CCX_OK) {
            ccx_static_result_free(&result);
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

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
    test_dsload_structures();
    test_wedge_solver_and_errors();
    test_beam_section_extended();
    test_thermal_extended();
    test_temperature_dependent_structures();
    test_centrifugal_structures();
    test_nodal_thickness_shell_modules();
    test_nodal_thickness_analytic_quad();
    test_nodal_thickness_overall();
    test_shell_offset_modules();
    test_shell_offset_overall();
    test_shell_variable_offset_modules();
    test_shell_variable_offset_overall();
    test_beam_offset_modules();
    test_beam_offset_overall();
    test_beam_pipe_box_offset_overall();
    test_rigid_body_input_and_equations();
    test_rigid_body_elset();
    test_rigid_body_overall();
    test_rigid_body_rotational_input();
    test_rigid_body_rotational_overall();
    test_kinematic_rotational_input_and_equations();
    test_kinematic_rotational_overall();
    test_mass_static_overall();
    if (g_struct_failures == 0) {
        printf("结构单元测试通过：%d 项检查\n", g_struct_checks);
    } else {
        printf("结构单元测试失败：%d/%d 项检查未通过\n",
               g_struct_failures, g_struct_checks);
    }
    return g_struct_failures == 0 ? 0 : 1;
}
