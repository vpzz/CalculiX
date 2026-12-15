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
 * 截面名义厚度；use_nodal：非零表示使用 *NODAL THICKNESS；young、poisson：
 * 弹性常数；density：正数时写入 *DENSITY；expansion：正数时写入 *EXPANSION。
 * 节点编号为每截面 1 底、2 顶；返回成功 1，空间不足返回 0。
 */
static int build_shell_strip(char *buffer, size_t size, size_t *used,
                             int elements, double length, double width,
                             double t0, double t1, double nominal,
                             int use_nodal, double young, double poisson,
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
    if (use_nodal) {
        if (!struct_append(buffer, size, used,
                           "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,"
                           "OFFSET=0.,NODAL THICKNESS\n%.17g\n"
                           "*NODAL THICKNESS\n", nominal)) {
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
                              "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n"
                              "%.17g\n", nominal)) {
        return 0;
    }
    return 1;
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
        STRUCT_CHECK(bad_status != CCX_OK &&
                         strstr(error.message, "OFFSET") != NULL,
                     "壳几何偏移与节点厚度组合应明确报错");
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
 * 构造梁截面重心偏移在整体自由度下的线性变换矩阵 G，使整体重心自由度
 * q_c = G*q_ref。
 * geometry：梁几何；section：含 OFFSET1/OFFSET2 的梁截面；G：输出
 * 6*node_count 阶整体矩阵。
 */
static void beam_offset_global_transform(const CcxBeamGeometry *geometry,
                                         const CcxSection *section, double *G)
{
    double r1 = -section->beam_offset1 * section->beam_dim1;
    double r2 = -section->beam_offset2 * section->beam_dim2;
    double r[3];
    int n = geometry->node_count * 6;
    int node;
    int k;
    int i;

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
        double d1;
        double d2;
        double offset1;
        double offset2;
    };
    struct BeamOffsetCase cases[2] = {
        {1, 0.1, 0.2, 0.25, -0.3},
        {2, 0.1, 0.1, 0.2, -0.15}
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
        for (case_index = 0; case_index < 2; ++case_index) {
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
            double r1 = -c->offset1 * c->d1;
            double r2 = -c->offset2 * c->d2;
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
            parameters[0] = c->d1;
            parameters[1] = c->d2;
            status = ccx_beam_section_properties((CcxBeamSectionShape)c->shape,
                                                 parameters, &props, &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            memset(&section_zero, 0, sizeof(section_zero));
            memset(&section_offset, 0, sizeof(section_offset));
            section_zero.kind = CCX_SECTION_BEAM;
            section_zero.beam_shape = c->shape;
            section_zero.beam_dim1 = c->d1;
            section_zero.beam_dim2 = c->d2;
            section_zero.beam_axis[0] = 1.0;
            section_zero.beam_axis[1] = 0.0;
            section_zero.beam_axis[2] = 0.0;
            section_zero.area = props.area;
            section_zero.beam_params[0] = c->d1;
            section_zero.beam_params[1] = c->d2;
            section_offset = section_zero;
            section_offset.beam_offset1 = c->offset1;
            section_offset.beam_offset2 = c->offset2;
            status = ccx_beam_geometry(type,
                                       (const double (*)[3])coords, node_count,
                                       section_zero.beam_axis, &geometry,
                                       &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            beam_offset_global_transform(&geometry, &section_offset, G);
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
    test_beam_offset_modules();
    test_beam_offset_overall();
    if (g_struct_failures == 0) {
        printf("结构单元测试通过：%d 项检查\n", g_struct_checks);
    } else {
        printf("结构单元测试失败：%d/%d 项检查未通过\n",
               g_struct_failures, g_struct_checks);
    }
    return g_struct_failures == 0 ? 0 : 1;
}
