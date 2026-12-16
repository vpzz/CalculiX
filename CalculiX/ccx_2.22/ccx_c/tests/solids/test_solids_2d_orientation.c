#include "test_solids_common.h"
/* 构造正交各向异性材料探针；constants 为 9 个常数，输出材料副本。 */
static void make_ortho(const double constants[9], CcxMaterial *material, CcxError *error)
{
    CcxModel model;
    ccx_error_init(error);
    ccx_model_init(&model);
    SOLID_REQUIRE(ccx_model_add_material(&model, "M", error) == CCX_OK, error->message);
    SOLID_REQUIRE(ccx_model_set_elastic_orthotropic(&model, 0, constants, error) == CCX_OK,
                  error->message);
    *material = model.materials[0];
    ccx_model_free(&model);
}
/* 计算指定几何、材料与节点位移的积分点结果；返回接口状态码。 */
static int point_results(const CcxSolidGeometry *geometry, const CcxMaterial *material,
                         const double *displacement, CcxSolidPointResult *points,
                         int *point_count, CcxError *error)
{
    ccx_error_init(error);
    return ccx_solid_integration_results(geometry, material, displacement, NULL,
                                         points, 27, point_count, error);
}
/* 构造指定二维单元并设置方向（axes 为 NULL 表示无方向），返回积分点结果。 */
static void oriented_points(CcxElementType type, const double *axes,
                            const CcxMaterial *material, const double *displacement,
                            CcxSolidPointResult *points, const char *message)
{
    CcxSolidGeometry geometry;
    CcxError error;
    int count = 0;
    int status;
    SOLID_REQUIRE(create_unit_geometry(type, 1.0, &geometry) == CCX_OK, message);
    if (axes != NULL) {
        SOLID_REQUIRE(ccx_solid_geometry_set_orientation(&geometry, axes, &error) == CCX_OK,
                      error.message);
    }
    status = point_results(&geometry, material, displacement, points, &count, &error);
    SOLID_REQUIRE(status == CCX_OK && count > 0, error.message);
}
/* 检查二维各向异性方向旋转：CPE/CPS 90 度交换、45 度耦合、平面应力 εzz
 * 使用旋转后完整矩阵、剪切分量与温度相关矩阵旋转。 */
void test_2d_orientation_matrices(void)
{
    static const double c90[9] = {1000, 100, 2000, 100, 100, 3000, 300, 400, 500};
    static const double c45[9] = {1000, 200, 2000, 0, 0, 3000, 300, 400, 500};
    static const double axes90[9] = {0, -1, 0, 1, 0, 0, 0, 0, 1};
    static const double axes45[9] = {0.7071067811865476, -0.7071067811865476, 0,
                                     0.7071067811865476, 0.7071067811865476, 0, 0, 0, 1};
    static const double axial[8] = {0, 0, 1e-3, 0, 1e-3, 0, 0, 0};
    static const double shear[8] = {0, 0, 0, 0, 1e-3, 0, 1e-3, 0};
    double doubled[9];
    CcxMaterial mat90, mat45;
    CcxSolidGeometry geometry;
    CcxSolidPointResult points[27];
    CcxModel model;
    CcxError error;
    int count = 0;
    int i, status;
    make_ortho(c90, &mat90, &error);
    make_ortho(c45, &mat45, &error);
    oriented_points(CCX_ELEMENT_CPE4, axes90, &mat90, axial, points, "构造 CPE4 几何失败");
    SOLID_CHECK(fabs(points[0].stress[0] - 2.0) < 1e-9 &&
                    fabs(points[0].stress[1] - 0.1) < 1e-9 &&
                    fabs(points[0].stress[2] - 0.1) < 1e-9,
                "CPE4 90 度正交方向应力应按旋转后矩阵计算");
    oriented_points(CCX_ELEMENT_CPE4, axes90, &mat90, shear, points,
                    "构造 CPE4 剪切几何失败");
    SOLID_CHECK(fabs(points[0].stress[3] - 0.3) < 1e-9,
                "CPE4 90 度面内剪切应力应保持 D1212");
    oriented_points(CCX_ELEMENT_CPS4, axes90, &mat90, axial, points,
                    "构造 CPS4 90 度几何失败");
    SOLID_CHECK(fabs(points[0].stress[0] - (2000.0 - 100.0 * 100.0 / 3000.0) * 1e-3) < 1e-9 &&
                    fabs(points[0].stress[2]) < 1e-12 &&
                    fabs(points[0].strain[2] + 100.0 / 3000.0 * 1e-3) < 1e-12,
                "CPS4 90 度缩聚与 εzz 应使用旋转后完整矩阵");
    oriented_points(CCX_ELEMENT_CPS4, axes45, &mat45, axial, points,
                    "构造 CPS4 45 度几何失败");
    SOLID_CHECK(fabs(points[0].stress[0] - 1.15) < 1e-9 &&
                    fabs(points[0].stress[1] - 0.55) < 1e-9 &&
                    fabs(points[0].stress[3] + 0.25) < 1e-9,
                "CPS4 45 度方向面内耦合应力应为解析值");
    for (i = 0; i < 9; ++i) { doubled[i] = 2.0 * c90[i]; }
    ccx_error_init(&error);
    ccx_model_init(&model);
    SOLID_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK, error.message);
    SOLID_REQUIRE(ccx_model_add_elastic_orthotropic_point(&model, 0, c90, 100.0, &error) ==
                      CCX_OK && ccx_model_add_elastic_orthotropic_point(&model, 0, doubled,
                                                                       200.0, &error) == CCX_OK,
                  error.message);
    SOLID_REQUIRE(create_unit_geometry(CCX_ELEMENT_CPE4, 1.0, &geometry) == CCX_OK,
                  "构造温度相关几何失败");
    {
        const double temperature[4] = {150, 150, 150, 150};
        SOLID_REQUIRE(ccx_solid_geometry_set_temperature(&geometry, temperature, 4, &error) ==
                          CCX_OK,
                      error.message);
    }
    SOLID_REQUIRE(ccx_solid_geometry_set_orientation(&geometry, axes90, &error) == CCX_OK,
                  error.message);
    status = point_results(&geometry, &model.materials[0], axial, points, &count, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(points[0].stress[0] - 3.0) < 1e-9 &&
                    fabs(points[0].stress[2] - 0.15) < 1e-9,
                "温度相关正交材料应在插值后旋转到整体坐标");
    ccx_model_free(&model);
}
/* 运行 CPS4 自由热膨胀并检查解析位移、零应力、εzz 与残差。 */
static void run_cps4_thermal(const char *name, const char *material,
                             const char *orientation, double node2_y,
                             double ux3, double uy3, double ezz)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_stress = 0.0;
    int length, status, i, c;
    length = snprintf(text, sizeof(text),
                      "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                      "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n%s%s"
                      "*SOLID SECTION,ELSET=EALL,MATERIAL=M,ORIENTATION=OR\n1.\n"
                      "*BOUNDARY\n1,1,2\n2,2,2,%.17g\n"
                      "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
                      material, orientation, node2_y);
    SOLID_REQUIRE(length > 0 && (size_t)length < sizeof(text), "构造二维方向热膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(name, text, &model, &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.displacements[2 * 3] - ux3) < 1e-10 &&
                    fabs(result.displacements[2 * 3 + 1] - uy3) < 1e-10,
                "二维材料方向自由热膨胀位移应与解析值一致");
    for (i = 0; i < result.element_ip_count[0]; ++i) {
        for (c = 0; c < 6; ++c) {
            max_stress = fmax(max_stress, fabs(result.element_stress[i * 6 + c]));
        }
    }
    SOLID_CHECK(max_stress < 1e-6 && fabs(result.element_strain[2] - ezz) < 1e-9 &&
                    result.max_free_residual < 1e-8,
                "二维材料方向自由热膨胀应力/εzz/残差错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 计算指定方向的二维减缩单元沙漏刚度并检查相对未方向化的最大幅值比。 */
static void hourglass_ratio(CcxElementType type, int mode, const CcxMaterial *material,
                            double expected, const char *message)
{
    const double origin[3] = {0, 0, 0}, axis_y[3] = {0, 1, 0}, axis_z[3] = {0, 0, 1};
    const double axes45[9] = {0.7071067811865476, -0.7071067811865476, 0,
                              0.7071067811865476, 0.7071067811865476, 0, 0, 0, 1};
    CcxSolidGeometry geometry;
    CcxError error;
    double base[64], rotated[64], base_max = 0.0, rotated_max = 0.0;
    int i, status;
    ccx_error_init(&error);
    status = (mode == 2) ? create_axisym_geometry(type, 1.0, 1.0, &geometry)
                         : create_unit_geometry(type, 1.0, &geometry);
    SOLID_REQUIRE(status == CCX_OK, message);
    SOLID_REQUIRE(ccx_solid_hourglass_stiffness(&geometry, material, base, &error) == CCX_OK,
                  error.message);
    if (mode == 0) {
        SOLID_REQUIRE(ccx_solid_geometry_set_orientation(&geometry, axes45, &error) == CCX_OK,
                      error.message);
    } else {
        SOLID_REQUIRE(ccx_solid_geometry_set_cylindrical_orientation(
                          &geometry, origin, mode == 2 ? axis_y : axis_z, &error) == CCX_OK,
                      error.message);
    }
    SOLID_REQUIRE(ccx_solid_hourglass_stiffness(&geometry, material, rotated, &error) == CCX_OK,
                  error.message);
    for (i = 0; i < 64; ++i) {
        base_max = fmax(base_max, fabs(base[i]));
        rotated_max = fmax(rotated_max, fabs(rotated[i]));
    }
    SOLID_CHECK(base_max > 0.0 && fabs(rotated_max / base_max - expected) < 1e-10, message);
}
/* 检查热膨胀方向（ORTHO 90/45、ANISO 90）与减缩沙漏中心点旋转。 */
void test_2d_orientation_thermal_and_hourglass(void)
{
    static const char *const ortho = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                                     "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    static const char *const aniso = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                                     "*EXPANSION,TYPE=ANISO,ZERO=0.\n1e-5,2e-5,3e-5,4e-6,0.,0.\n";
    static const char *const or90 = "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n";
    static const char *const or45 = "*ORIENTATION,NAME=OR\n1.,1.,0.,-1.,1.,0.\n";
    static const double constants[9] = {1000, 0, 2000, 0, 0, 3000, 300, 400, 500};
    CcxMaterial material;
    CcxError error;
    run_cps4_thermal("orientation2d_cps_ortho90.inp", ortho, or90, 0.0, 0.002, 0.001, 0.003);
    run_cps4_thermal("orientation2d_cps_ortho45.inp", ortho, or45, -0.0005, 0.001, 0.001,
                     0.003);
    run_cps4_thermal("orientation2d_cps_aniso90.inp", aniso, or90, -0.0002, 0.0018, 0.0008,
                     0.003);
    make_ortho(constants, &material, &error);
    hourglass_ratio(CCX_ELEMENT_CPE4R, 0, &material, 2.5,
                    "CPE4R 45 度方向沙漏剪切应按中心点旋转矩阵缩放");
    hourglass_ratio(CCX_ELEMENT_CPS4R, 1, &material, 2.5,
                    "CPS4R 圆柱方向沙漏剪切应按中心点旋转矩阵缩放");
    hourglass_ratio(CCX_ELEMENT_CAX4R, 2, &material, 400.0 / 300.0,
                    "CAX4R 圆柱方向沙漏剪切应按中心点旋转矩阵缩放");
}
/* 检查 CAX 圆柱方向与交换材料轴后的参考刚度等价。 */
void test_2d_orientation_cax_equivalence(void)
{
    static const double c_a[9] = {1000, 0, 2000, 0, 0, 3000, 300, 400, 500};
    static const double c_b[9] = {1000, 0, 3000, 0, 0, 2000, 400, 300, 500};
    const double origin[3] = {0, 0, 0}, axis_y[3] = {0, 1, 0};
    CcxMaterial mat_a, mat_b;
    CcxSolidGeometry cyl, ref;
    CcxError error;
    double ka[64], kb[64], max_diff = 0.0;
    int i;
    make_ortho(c_a, &mat_a, &error);
    make_ortho(c_b, &mat_b, &error);
    SOLID_REQUIRE(create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0, &cyl) == CCX_OK &&
                      create_axisym_geometry(CCX_ELEMENT_CAX4, 1.0, 1.0, &ref) == CCX_OK,
                  "构造 CAX 几何失败");
    SOLID_REQUIRE(ccx_solid_geometry_set_cylindrical_orientation(&cyl, origin, axis_y,
                                                                 &error) == CCX_OK,
                  error.message);
    SOLID_REQUIRE(ccx_solid_stiffness(&cyl, &mat_a, ka, &error) == CCX_OK &&
                      ccx_solid_stiffness(&ref, &mat_b, kb, &error) == CCX_OK,
                  error.message);
    for (i = 0; i < 64; ++i) { max_diff = fmax(max_diff, fabs(ka[i] - kb[i])); }
    SOLID_CHECK(max_diff < 1e-10, "CAX 圆柱方向刚度应与交换材料轴后的参考刚度一致");
}
