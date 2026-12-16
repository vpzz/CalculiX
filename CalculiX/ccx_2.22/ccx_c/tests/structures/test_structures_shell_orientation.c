#include "test_structures_common.h"

/*
 * 壳截面材料方向 *SHELL SECTION,ORIENTATION 的解析、旋转本构、分布方向、
 * 各向异性热膨胀和模态/静力短回归测试。
 */

static const char *const orientation_shell_mesh =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n";

/* 正交各向异性常数：0 度 C00=1940、C01=350；90 度 C00=958.3333、C01=350。 */
static const char *const orientation_ortho_material =
    "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
    "2000.,400.,1000.,300.,250.,1500.,300.,250.,350.\n";

static const char *const orientation_iso_material =
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";

/* 局部 1 轴=整体 y、局部 2 轴=-整体 x、局部 3 轴=整体 z 的矩形方向。 */
static const char *const orientation_90_block =
    "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n";

/*
 * 检查输入解析失败且错误信息包含指定子串。
 * name：输入文件名；text：输入文本；needle：期望错误子串。
 * 返回值：符合预期返回 1，否则返回 0。
 */
static int expect_orientation_parse_failure(const char *name,
                                            const char *text,
                                            const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case(name, text, &model, &spec, &error);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status != CCX_OK && strstr(error.message, needle) != NULL;
}

/*
 * 解析只含给定材料块和单位 S4 壳的输入并返回材料副本。
 * material_text：材料块；material：输出材料副本；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_orientation_material(const char *material_text,
                                      CcxMaterial *material, CcxError *error)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    int status;

    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
             "*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, material_text);
    ccx_error_init(error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_orientation_material.inp", text,
                                  &model, &spec, error);
    if (status == CCX_OK && model.material_count > 0) {
        *material = model.materials[0];
    } else if (status == CCX_OK) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料解析结果为空");
        status = error->code;
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return status;
}

/*
 * 测试 *SHELL SECTION,ORIENTATION 解析正例、选项组合和错误边界。
 */
void test_shell_orientation_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    int status;

    snprintf(text, sizeof(text),
             "%s%s%s"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.,"
             "ORIENTATION=or\n0.1\n*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material,
             "*ORIENTATION,NAME=OR\n1.,0.,0.,0.,1.,0.\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_orientation_ok.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.section_count == 1 &&
                     model.sections[0].orientation_index == 0 &&
                     fabs(model.sections[0].offset) < 1.0e-14,
                 "壳截面应保存 ORIENTATION 方向索引并可与其他选项组合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=NOPE\n"
             "0.1\n*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material);
    STRUCT_CHECK(expect_orientation_parse_failure(
                     "shell_orientation_unknown.inp", text,
                     "不存在的材料方向"),
                 "壳截面引用未定义方向应明确报错");

    snprintf(text, sizeof(text),
             "%s%s"
             "*ORIENTATION,NAME=CY,SYSTEM=CYLINDRICAL\n0.,0.,0.,0.,0.,2.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CY\n"
             "0.1\n*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_structure_case("shell_orientation_cyl.inp", text, &model,
                                  &spec, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.orientation_count == 1 &&
                     model.orientations[0].system == 2 &&
                     fabs(model.orientations[0].cylindrical_axis[2] - 1.0) <
                         1.0e-12 &&
                     model.section_count == 1 &&
                     model.sections[0].orientation_index == 0,
                 "壳截面应接受圆柱方向并保存轴定义与方向索引");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s%s"
             "*ORIENTATION,NAME=CY,SYSTEM=CYLINDRICAL\n0.,0.,0.,0.,0.,0.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CY\n"
             "0.1\n*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material);
    STRUCT_CHECK(expect_orientation_parse_failure(
                     "shell_orientation_cyl_degenerate.inp", text, "退化"),
                 "圆柱方向退化轴应继续明确报错");

    snprintf(text, sizeof(text),
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL,COMPOSITE\n"
             "0.1,EL,0.\n*STEP\n*STATIC\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material);
    STRUCT_CHECK(expect_orientation_parse_failure(
                     "shell_orientation_composite.inp", text, "互斥"),
                 "壳 COMPOSITE 与 MATERIAL 互斥应明确报错");
}

/*
 * 测试 90 度方向壳静力解析、30 度方向能量旋转、横向剪切等效模量、
 * 各向同性方向不变和模态短回归。
 */
void test_shell_orientation_analytic(void)
{
    static const char *const aniso_inplane =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1346.1538461538462,576.9230769230769,1346.1538461538462,"
        "0.,0.,1000.,100.,100.,0.,384.6153846153846,"
        "0.,0.,0.,0.,384.6153846153846,"
        "0.,0.,0.,0.,0.,384.6153846153846\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial ortho;
    CcxMaterial aniso;
    CcxShellGeometry geometry;
    char text[4096];
    double expected_u = 100.0 / (1000.0 - 250.0 * 250.0 / 1500.0);
    int status;
    int i;

    /* 90 度正交各向异性壳膜拉伸解析：u=100/958.3333，σyy=350*u。 */
    snprintf(text, sizeof(text),
             "%s%s%s"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
             "0.1\n*BOUNDARY\n1,1,6\n4,1,6\n2,2,6\n3,2,6\n"
             "*EQUATION\n2\n2,1,1.,3,1,-1.\n"
             "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n3,1,5.\n*END STEP\n",
             orientation_shell_mesh, orientation_ortho_material,
             orientation_90_block);
    status = run_structure_case("shell_orientation_90.inp", text, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - expected_u) < 1.0e-9 &&
                     fabs(result.displacements[6] - expected_u) < 1.0e-9 &&
                     fabs(result.displacements[7]) < 1.0e-12,
                 "90 度方向壳膜位移应等于 100/C00 且横向应变为零");
    STRUCT_CHECK(fabs(result.element_stress[0] - 100.0) < 1.0e-8 &&
                     fabs(result.element_stress[1] - 350.0 * expected_u) <
                         1.0e-8 &&
                     fabs(result.element_stress[3]) < 1.0e-9,
                 "90 度方向壳应力应等于旋转后缩聚矩阵手算值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = parse_orientation_material(orientation_ortho_material, &ortho,
                                        &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = parse_orientation_material(aniso_inplane, &aniso, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);

    /* 90 度方向横向剪切能使用旋转后 D_xz/D_yz 平均模量 300。 */
    status = ccx_shell_geometry_init(CCX_ELEMENT_S4, quad_unit_coords, 4, 0.1,
                                     &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double orientation_axes[9] = {0., -1., 0., 1., 0., 0., 0., 0., 1.};
        double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double energy = 0.0;
        double expected = 0.5 * (5.0 / 6.0) * 300.0 * 0.1 * 0.01 * 0.01;

        status = ccx_shell_geometry_set_orientation(&geometry,
                                                    orientation_axes, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 4; ++i) {
            displacement[i * 6 + 2] = quad_unit_coords[i][1] * 0.01;
        }
        status = shell_quadratic_energy(&geometry, &ortho, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - expected) < 1.0e-10,
                     "90 度方向壳横向剪切能应使用旋转后的等效剪切模量 300");
    }

    /* 恰向 30 度面内各向异性：能量与手算材料坐标应变一致。 */
    status = ccx_shell_geometry_init(CCX_ELEMENT_S4, quad_unit_coords, 4, 0.1,
                                     &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        const double pi = 3.14159265358979323846;
        double angle = 30.0 * pi / 180.0;
        double c = cos(angle);
        double s = sin(angle);
        double orientation_axes[9] = {c, -s, 0.0, s, c, 0.0,
                                      0.0, 0.0, 1.0};
        double exy = 0.00025;
        double e[3];
        double energy = 0.0;
        double expected = 0.0;
        double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
        double c33[3][3] = {{1346.1538461538462, 576.9230769230769, 100.0},
                            {576.9230769230769, 1346.1538461538462, 100.0},
                            {100.0, 100.0, 384.6153846153846}};
        int a;
        int b;

        status = ccx_shell_geometry_set_orientation(&geometry,
                                                    orientation_axes, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 4; ++i) {
            double x = quad_unit_coords[i][0];
            double y = quad_unit_coords[i][1];

            displacement[i * 6 + 0] = 0.002 * x + 0.25e-3 * y;
            displacement[i * 6 + 1] = -0.001 * y + 0.25e-3 * x;
        }
        status = shell_quadratic_energy(&geometry, &aniso, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        /* 手工按 Q^T*eps_shell*Q 展开材料坐标面内应变。 */
        e[0] = c * c * 0.002 + 2.0 * c * s * exy - s * s * 0.001;
        e[1] = s * s * 0.002 - 2.0 * c * s * exy - c * c * 0.001;
        e[2] = 2.0 * (-c * s * 0.002 + (c * c - s * s) * exy -
                      s * c * 0.001);
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                expected += e[a] * c33[a][b] * e[b];
            }
        }
        expected *= 0.5 * 0.1;
        STRUCT_CHECK(fabs(energy - expected) < 1.0e-9,
                     "30 度方向面内各向异性壳能量应与材料轴应变手算值一致");
    }
}

/*
 * 测试分布方向逐单元不同材料轴、壳各向异性热膨胀方向旋转与模态回归。
 */
void test_shell_orientation_distribution_thermal_modal(void)
{
    static const char *const distribution_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n6,2,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=S4,ELSET=E2\n2,2,5,6,3\n"
        "*DISTRIBUTION,NAME=DI\n1.,0.,0.,0.,1.,0.\nE2,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "2000.,400.,1000.,300.,250.,1500.,300.,250.,350.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
        "*SHELL SECTION,ELSET=E2,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
        "*BOUNDARY\n1,1,1\n4,1,1\nNALL,2,2\nNALL,3,6\n"
        "*EQUATION\n2\n2,1,1.,3,1,-1.\n"
        "*EQUATION\n2\n5,1,1.,6,1,-1.\n"
        "*STEP\n*STATIC\n*CLOAD\n5,1,5.\n6,1,5.\n*END STEP\n";
    static const char *const thermal_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "2000.,400.,1000.,300.,250.,1500.,300.,250.,350.\n"
        "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult eigen;
    CcxError error;
    char text[4096];
    double eps_a = 100.0 / (2000.0 - 300.0 * 300.0 / 1500.0);
    double eps_b = 100.0 / (1000.0 - 250.0 * 250.0 / 1500.0);
    int status;
    int i;
    int zero_stress;

    /* 分布方向：E1 材料轴与壳局部轴一致，E2 旋转 90 度。 */
    status = run_structure_case("shell_orientation_dist.inp",
                                distribution_input, &model, &spec, &result,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - eps_a) < 1.0e-9 &&
                     fabs(result.displacements[6] - eps_a) < 1.0e-9 &&
                     fabs(result.displacements[12] - (eps_a + eps_b)) <
                         1.0e-9 &&
                     fabs(result.displacements[15] - (eps_a + eps_b)) <
                         1.0e-9,
                 "分布方向应逐单元使用不同材料轴刚度");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 正交各向异性热膨胀带 90 度方向：自由膨胀位移按旋转后的 alpha。 */
    snprintf(text, sizeof(text),
             "%s%s%s"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             orientation_shell_mesh, thermal_material,
             orientation_90_block);
    status = run_structure_case("shell_orientation_thermal_free.inp", text,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    zero_stress = 1;
    for (i = 0; i < 24; ++i) {
        if (fabs(result.element_stress[i]) >= 1.0e-9) {
            zero_stress = 0;
        }
    }
    STRUCT_CHECK(fabs(result.displacements[3] - 2.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[10] - 1.0e-3) < 1.0e-12 &&
                     zero_stress,
                 "带方向的正交自由热膨胀应交换 alpha1/alpha2 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 全约束热应力：σxx=-2.266666667、σyy=-2.64。 */
    snprintf(text, sizeof(text),
             "%s%s%s"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\nNALL,1,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             orientation_shell_mesh, thermal_material,
             orientation_90_block);
    status = run_structure_case("shell_orientation_thermal_fixed.inp", text,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.element_stress[0] + 2.266666666666667) <
                     1.0e-8 &&
                     fabs(result.element_stress[1] + 2.64) < 1.0e-8 &&
                     fabs(result.element_stress[3]) < 1.0e-9,
                 "带方向的正交热膨胀约束热应力应与旋转后手算值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 各向同性膨胀带方向保持不变。 */
    snprintf(text, sizeof(text),
             "%s%s*EXPANSION\n1e-5\n%s"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             orientation_shell_mesh, orientation_iso_material,
             orientation_90_block);
    status = run_structure_case("shell_orientation_iso_thermal.inp", text,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[3] - 1.0e-3) < 1.0e-12 &&
                     fabs(result.displacements[10] - 1.0e-3) < 1.0e-12,
                 "各向同性膨胀带 ORIENTATION 应保持均匀自由膨胀");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 模态短回归：各向同性材料带方向与无方向特征值一致。 */
    {
        CcxModel plain_model;
        CcxAnalysisSpec plain_spec;
        CcxEigenResult plain_eigen;

        snprintf(text, sizeof(text),
                 "%s%s*DENSITY\n1.0\n%s"
                 "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
                 "0.1\n*BOUNDARY\n1,1,6\n4,1,6\n"
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n",
                 orientation_shell_mesh, orientation_iso_material,
                 orientation_90_block);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen);
        status = parse_structure_case("shell_orientation_eigen.inp", text,
                                      &model, &spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
        }
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        snprintf(text, sizeof(text),
                 "%s%s*DENSITY\n1.0\n"
                 "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                 "*BOUNDARY\n1,1,6\n4,1,6\n"
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n",
                 orientation_shell_mesh, orientation_iso_material);
        ccx_error_init(&error);
        ccx_model_init(&plain_model);
        ccx_analysis_spec_init(&plain_spec);
        ccx_eigen_result_init(&plain_eigen);
        status = parse_structure_case("shell_orientation_eigen_plain.inp",
                                      text, &plain_model, &plain_spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&plain_model, &plain_spec, &plain_eigen,
                                       &error);
        }
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(eigen.mode_count == plain_eigen.mode_count &&
                         eigen.mode_count >= 1 &&
                         fabs(eigen.eigenvalues[0] -
                              plain_eigen.eigenvalues[0]) /
                                 fabs(plain_eigen.eigenvalues[0]) <
                             1.0e-10,
                     "各向同性壳带 ORIENTATION 应保持模态特征值不变");
        ccx_eigen_result_free(&eigen);
        ccx_eigen_result_free(&plain_eigen);
        ccx_analysis_spec_free(&spec);
        ccx_analysis_spec_free(&plain_spec);
        ccx_model_free(&model);
        ccx_model_free(&plain_model);
    }
}

/*
 * 测试壳截面圆柱材料方向：轴定义与逐点旋转矩阵、单积分点刚度与结果、
 * 多点变化方向积分点应力、各向异性热膨胀自由膨胀与各向同性静力/模态回归。
 */
void test_shell_orientation_cylindrical(void)
{
    static const double triangle_coords[3][3] = {
        {-1.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 3.0, 0.0}
    };
    const double root3 = 1.7320508075688772935;
    const double rectangle_coords[4][3] = {
        {-1.7320508075688772935, 0.0, 0.0},
        {1.7320508075688772935, 0.0, 0.0},
        {1.7320508075688772935, 1.7320508075688772935, 0.0},
        {-1.7320508075688772935, 1.7320508075688772935, 0.0}
    };
    double axis_origin[3] = {0.0, 0.0, 0.0};
    double axis_direction[3] = {0.0, 0.0, 1.0};
    double rotation[9];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial ortho;
    CcxShellGeometry geometry;
    char text[4096];
    double dxx0 = 2000.0 - 300.0 * 300.0 / 1500.0;
    double dxy0 = 400.0 - 300.0 * 250.0 / 1500.0;
    double dyy0 = 1000.0 - 250.0 * 250.0 / 1500.0;
    double dxx45 = (dxx0 + dyy0 + 2.0 * dxy0 + 4.0 * 300.0) / 4.0;
    double dyy45 = (2.0 * dxy0 + dxx0 + dyy0 - 4.0 * 300.0) / 4.0;
    double dxy45 = (dxx0 - dyy0) / 4.0;
    double displacement[CCX_MAX_ELEMENT_DOFS] = {0.0};
    CcxSolidPointResult points[9];
    int point_count = 0;
    int status;
    int i;

    status = parse_orientation_material(orientation_ortho_material, &ortho,
                                        &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);

    /* 三角形质心 (0,1) 处圆柱径向=+y、环向=-x，壳局部旋转 Q 为 90 度。 */
    status = ccx_shell_geometry_init(CCX_ELEMENT_S3, triangle_coords, 3, 0.1,
                                     &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_geometry_set_cylindrical_orientation(
        &geometry, axis_origin, axis_direction, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        double point_axis[3] = {0.0, 1.0, 0.0};
        double expected_axis[9] = {0.0, -1.0, 0.0, 1.0, 0.0, 0.0,
                                   0.0, 0.0, 1.0};
        double point_diag[3] = {1.0, 1.0, 0.0};
        double c = 0.70710678118654752440;
        double expected_diag[9] = {c, -c, 0.0, c, c, 0.0, 0.0, 0.0, 1.0};
        double point_on_axis[3] = {0.0, 0.0, 0.0};
        double expected_identity[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
                                       0.0, 0.0, 1.0};

        status = ccx_shell_geometry_material_rotation_at(
            &geometry, point_axis, rotation, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(max_array_difference(rotation, expected_axis, 9) <
                         1.0e-12,
                     "圆柱方向 (0,1) 点旋转矩阵应为 90 度径向/环向基");
        status = ccx_shell_geometry_material_rotation_at(
            &geometry, point_diag, rotation, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(max_array_difference(rotation, expected_diag, 9) <
                         1.0e-12,
                     "圆柱方向 (1,1) 点旋转矩阵应为 45 度径向/环向基");
        status = ccx_shell_geometry_material_rotation_at(
            &geometry, point_on_axis, rotation, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(max_array_difference(rotation, expected_identity, 9) <
                         1.0e-12,
                     "轴上点应按旧程序回退选择任意垂直径向基");
        status = ccx_shell_geometry_material_rotation_at(
            &geometry, NULL, rotation, &error);
        STRUCT_CHECK(status != CCX_OK,
                     "圆柱方向缺少点坐标应明确报错");
    }

    /* 单积分点 S3 均匀应变：Q 为 90 度时刚度与积分点应力手算解析。 */
    {
        double e = 0.01;
        double energy = 0.0;
        double expected_energy = 0.5 * 3.0 * 0.1 * e * e * dyy0;

        for (i = 0; i < 3; ++i) {
            displacement[i * 6] = e * triangle_coords[i][0];
        }
        status = shell_quadratic_energy(&geometry, &ortho, displacement,
                                        &energy, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(fabs(energy - expected_energy) < 1.0e-10,
                     "圆柱 90 度壳膜应变能应使用旋转后 D_yy 模量");
        status = ccx_shell_integration_results(
            &geometry, &ortho, displacement, NULL, points, 9, &point_count,
            &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(point_count == 1 &&
                         fabs(points[0].stress[0] - dyy0 * e) < 1.0e-9 &&
                         fabs(points[0].stress[1] - dxy0 * e) < 1.0e-9 &&
                         fabs(points[0].stress[3]) < 1.0e-10,
                     "圆柱方向积分点应力应等于逐点旋转后平面应力结果");
    }

    /* S4 四个高斯点方向不同：下排径向沿 ±x，上排分别为 45/135 度。 */
    {
        double e = 0.001;
        double origin_low[3] = {0.0, 0.5 * root3 - 0.5, 0.0};

        status = ccx_shell_geometry_init(CCX_ELEMENT_S4, rectangle_coords, 4,
                                         0.1, &geometry, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_shell_geometry_set_cylindrical_orientation(
            &geometry, origin_low, axis_direction, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        memset(displacement, 0, sizeof(displacement));
        for (i = 0; i < 4; ++i) {
            displacement[i * 6] = e * rectangle_coords[i][0];
        }
        status = ccx_shell_integration_results(
            &geometry, &ortho, displacement, NULL, points, 9, &point_count,
            &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(point_count == 4 &&
                         fabs(points[0].stress[0] - dxx0 * e) < 1.0e-9 &&
                         fabs(points[0].stress[1] - dxy0 * e) < 1.0e-9 &&
                         fabs(points[1].stress[0] - dxx0 * e) < 1.0e-9 &&
                         fabs(points[0].stress[3]) < 1.0e-10 &&
                         fabs(points[1].stress[3]) < 1.0e-10,
                     "圆柱方向下排高斯点应保持 0/180 度正交材料应力");
        STRUCT_CHECK(
            fabs(points[2].stress[0] - dxx45 * e) < 1.0e-9 &&
                fabs(points[2].stress[1] - dyy45 * e) < 1.0e-9 &&
                fabs(points[2].stress[3] - dxy45 * e) < 1.0e-9 &&
                fabs(points[3].stress[0] - dxx45 * e) < 1.0e-9 &&
                fabs(points[3].stress[1] - dyy45 * e) < 1.0e-9 &&
                fabs(points[3].stress[3] + dxy45 * e) < 1.0e-9,
            "圆柱方向上排高斯点应力应等于 45/135 度手算旋转矩阵结果");
    }

    /* 三角形壳圆柱方向正交热膨胀：自由膨胀位移 4e-3/2e-3/3e-3 且零应力。 */
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,-1.,0.,0.\n2,1.,0.,0.\n3,0.,3.,0.\n"
             "*ELEMENT,TYPE=S3,ELSET=EALL\n1,1,2,3\n"
             "*ORIENTATION,NAME=CY,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,1.\n"
             "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
             "2000.,400.,1000.,300.,250.,1500.,300.,250.,350.\n"
             "*EXPANSION,TYPE=ORTHO,ZERO=0.\n1e-5,2e-5,3e-5\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CY\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\n1,1,2\n2,2,2\nNALL,3,6\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n");
    status = run_structure_case("shell_orientation_cyl_thermal.inp", text,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    {
        int zero_stress = 1;

        for (i = 0; i < 6; ++i) {
            if (fabs(result.element_stress[i]) >= 1.0e-9) {
                zero_stress = 0;
            }
        }
        STRUCT_CHECK(fabs(result.displacements[3] - 4.0e-3) < 1.0e-12 &&
                         fabs(result.displacements[6] - 2.0e-3) < 1.0e-12 &&
                         fabs(result.displacements[7] - 3.0e-3) < 1.0e-12 &&
                         zero_stress,
                     "圆柱方向正交热膨胀应交换 alpha1/alpha2 且自由膨胀零应力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 模态回归：各向同性圆柱方向与无方向特征值一致。 */
    {
        CcxEigenResult eigen;
        CcxEigenResult plain_eigen;
        CcxModel plain_model;
        CcxAnalysisSpec plain_spec;

        snprintf(text, sizeof(text),
                 "%s%s*DENSITY\n1.0\n"
                 "*ORIENTATION,NAME=CY,SYSTEM=CYLINDRICAL\n"
                 "0.,0.,0.,0.,0.,1.\n"
                 "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=CY\n"
                 "0.1\n*BOUNDARY\n1,1,6\n4,1,6\n"
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n",
                 orientation_shell_mesh, orientation_iso_material);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen);
        status = parse_structure_case("shell_cyl_iso_eigen.inp", text,
                                      &model, &spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
        }
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        snprintf(text, sizeof(text),
                 "%s%s*DENSITY\n1.0\n"
                 "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
                 "*BOUNDARY\n1,1,6\n4,1,6\n"
                 "*STEP\n*FREQUENCY\n2\n*END STEP\n",
                 orientation_shell_mesh, orientation_iso_material);
        ccx_error_init(&error);
        ccx_model_init(&plain_model);
        ccx_analysis_spec_init(&plain_spec);
        ccx_eigen_result_init(&plain_eigen);
        status = parse_structure_case("shell_cyl_iso_eigen_plain.inp", text,
                                      &plain_model, &plain_spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&plain_model, &plain_spec,
                                       &plain_eigen, &error);
        }
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(eigen.mode_count == plain_eigen.mode_count &&
                         eigen.mode_count >= 1 &&
                         fabs(eigen.eigenvalues[0] -
                              plain_eigen.eigenvalues[0]) /
                                 fabs(plain_eigen.eigenvalues[0]) <
                             1.0e-10,
                     "各向同性壳圆柱方向应保持模态特征值不变");
        ccx_eigen_result_free(&eigen);
        ccx_eigen_result_free(&plain_eigen);
        ccx_analysis_spec_free(&spec);
        ccx_analysis_spec_free(&plain_spec);
        ccx_model_free(&model);
        ccx_model_free(&plain_model);
    }
}
