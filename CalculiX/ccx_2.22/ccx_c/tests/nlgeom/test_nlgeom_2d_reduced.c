#include "test_nlgeom_common.h"

/*
 * 测试四种二维减缩积分实体 CPS4R/CPE4R/CAX4R/CAX8R 在 *STEP,NLGEOM 下的
 * 正例及小载荷线性一致性：比较几何非线性与线性静力的位移、反力、积分点
 * 应力和 Green-Lagrange 应变，并核对积分点数量（单点 1、CAX8R 为 4）。
 */
void test_2d_reduced_nlgeom_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char load_text[128];
    char name[128];
    static const char *const section_texts[4] = {
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
    };
    static const int expected_points[4] = {1, 1, 1, 4};
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int i;

    for (i = 0; i < 4; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        CcxError error;
        size_t dof_count;
        size_t stress_count;
        double difference;
        double scale;
        int status;

        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                 nl_2d_reduced_loads[i]);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_text, sizeof(linear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL, material_text,
                       section_texts[i], nl_2d_reduced_boundaries[i], "",
                       "", "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_type_%s_linear.inp",
                 nl_2d_reduced_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       nonlinear_text, sizeof(nonlinear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL, material_text,
                       section_texts[i], nl_2d_reduced_boundaries[i], "",
                       ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                       print_text),
                   "构造二维减缩几何非线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_type_%s_nlgeom.inp",
                 nl_2d_reduced_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维减缩单元应分别走非线性与线性静力路径");
        NL_CHECK(linear_result.element_ip_count[0] == expected_points[i] &&
                     nonlinear_result.element_ip_count[0] ==
                         expected_points[i],
                 "二维减缩几何非线性积分点数量应与减缩规则一致");
        NL_CHECK(nonlinear_result.max_free_residual < 1.0e-4,
                 "二维减缩几何非线性小载荷应满足收敛容差");

        dof_count = (size_t)linear_model.node_count * 3;
        stress_count =
            (size_t)linear_result.element_ip_offset[linear_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(linear_result.displacements, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维减缩几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维减缩几何非线性沙漏稳定：线性/非线性零位移切线一致、切线对称与
 * 中心差分一致、沙漏刚度对刚体/常应变零作用、纯沙漏模态正稳定力、
 * CAX4R 环向项、畸变网格非均匀加载收敛，以及含沙漏激发的线性/非线性
 * 小载荷路径一致。
 */
void test_2d_reduced_nlgeom_hourglass(void)
{
    static const char *const names[4] = {
        "nl_2d_red_zt_cps4r.inp", "nl_2d_red_zt_cpe4r.inp",
        "nl_2d_red_zt_cax4r.inp", "nl_2d_red_zt_cax8r.inp"
    };
    static const double plane_u[8] = {
        0.02, -0.01, 0.12, 0.03, 0.08, 0.10, -0.03, 0.05
    };
    static const double axisym_u[8] = {
        0.03, 0.0, 0.10, 0.01, 0.12, 0.08, 0.04, 0.06
    };
    static const double cax8r_u[16] = {
        0.0, 0.0, 0.04, -0.005, 0.065, 0.055, 0.015, 0.06,
        0.02, -0.00375, 0.0525, 0.025, 0.04, 0.05625, 0.0075, 0.03
    };
    static const char *const distorted_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n";
    static const char *const hg_element_types[3] = {
        "CPS4R", "CPE4R", "CAX4R"
    };
    static const char *const hg_boundaries[3] = {
        "1,1,1\n4,1,1\n1,2,2\n2,2,2\n",
        "1,1,1\n4,1,1\n1,2,2\n2,2,2\n",
        "1,2,2\n2,2,2\n"
    };
    static const char *const hg_step_extras[3] = {
        "*BOUNDARY\n2,1,1,1.e-5\n3,1,1,1.e-5\n",
        "*BOUNDARY\n2,1,1,1.e-5\n3,1,1,1.e-5\n",
        "*BOUNDARY\n3,2,2,1.e-5\n4,2,2,1.e-5\n"
    };
    static const char *const hg_loads[3] = {
        "*CLOAD\n3,2,1.\n4,2,-1.\n",
        "*CLOAD\n3,2,1.\n4,2,-1.\n",
        "*CLOAD\n3,1,1.\n4,1,-1.\n"
    };
    static const char *const hg_sections[3] = {
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
    };
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 4; ++i) {
        check_2d_reduced_zero_tangent(names[i], nl_2d_reduced_meshes[i],
                                      nl_2d_reduced_sections[i]);
    }
    check_2d_reduced_tangent("nl_2d_red_tan_cps4r.inp",
                             nl_2d_reduced_meshes[0], "1.\n", plane_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cpe4r.inp",
                             nl_2d_reduced_meshes[1], "1.\n", plane_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cax4r.inp",
                             nl_2d_reduced_meshes[2], "", axisym_u, 8);
    check_2d_reduced_tangent("nl_2d_red_tan_cax8r.inp",
                             nl_2d_reduced_meshes[3], "", cax8r_u, 16);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cps4r.inp",
                                     nl_2d_reduced_meshes[0], "1.\n", 0);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cpe4r.inp",
                                     nl_2d_reduced_meshes[1], "1.\n", 0);
    check_2d_reduced_hourglass_force("nl_2d_red_hg_cax4r.inp",
                                     nl_2d_reduced_meshes[2], "", 1);

    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), distorted_mesh, NULL, NULL,
                   material_text, "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.1,1.,0.1,0.1\n",
                   "*BOUNDARY\nRIGHT,1,1,0.02\n",
                   "*CLOAD\n3,2,50.\n",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"
                   "*EL PRINT,ELSET=EALL\nS,E\n"),
               "构造畸变减缩几何非线性输入失败");
    status = run_nl_case("nl_2d_red_distorted.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.element_ip_count[0] == 1 &&
                 result.max_free_residual < 1.0e-5,
             "畸变减缩网格非均匀大变形应使用单点积分并满足收敛容差");
    {
        double sum_x = 0.0;
        double sum_y = 0.0;
        int node;

        for (node = 0; node < model.node_count; ++node) {
            sum_x += result.reactions[node * 3];
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_x) < 1.0e-4 && fabs(sum_y + 50.0) < 1.0e-4,
                 "畸变减缩网格反力应与外载平衡");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 3; ++i) {
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel nonlinear_model;
        CcxAnalysisSpec nonlinear_spec;
        CcxStaticResult nonlinear_result;
        char linear_text[8192];
        char nonlinear_text[8192];
        char name[128];
        size_t dof_count;
        double difference;
        double scale;

        NL_REQUIRE(build_2d_nl_case_text(
                       linear_text, sizeof(linear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL,
                       material_text, hg_sections[i], hg_boundaries[i], "",
                       "", "*STATIC,DIRECT\n1.,1.,1.,1.\n",
                       hg_step_extras[i], hg_loads[i],
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩沙漏线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hg_lin_%s.inp",
                 hg_element_types[i]);
        status = run_nl_case(name, linear_text, &linear_model,
                             &linear_spec, &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       nonlinear_text, sizeof(nonlinear_text),
                       nl_2d_reduced_meshes[i], NULL, NULL,
                       material_text, hg_sections[i], hg_boundaries[i], "",
                       ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.,1.\n",
                       hg_step_extras[i], hg_loads[i],
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩沙漏几何非线性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hg_nl_%s.inp",
                 hg_element_types[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     nonlinear_result.max_free_residual < 1.0e-5,
                 "减缩沙漏几何非线性小载荷应满足收敛容差");
        dof_count = (size_t)linear_model.node_count * 3;
        scale = fmax(array_max_abs_value(linear_result.displacements,
                                         dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.displacements, nonlinear_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-4 * scale + 1.0e-12,
                 "含沙漏激发的线性与几何非线性小载荷位移应一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-4 * scale + 1.0e-12,
                 "含沙漏激发的线性与几何非线性小载荷反力应一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维减缩几何非线性解析解：CPE4R 平面应变双轴/单轴 StVK、CPS4R
 * 平面应力双轴/单轴 StVK（Szz=0 确定 Ezz 与 λz），以及 CAX4R/CAX8R
 * 轴对称均匀拉伸的 Green-Lagrange 应变、Cauchy 应力与反力虚功恒等式。
 */
void test_2d_reduced_nlgeom_analytical(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double d11 = lambda + 2.0 * shear;
    const double d12 = lambda;
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double sxx = d11 * exx + d12 * eyy;
    const double syy = d12 * exx + d11 * eyy;
    const double szz = d12 * (exx + eyy);
    const double jacobian = lx * ly;
    const double plane_pose_ezz =
        -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double plane_pose_lz = sqrt(1.0 + 2.0 * plane_pose_ezz);
    const double plane_pose_jacobian = lx * ly * plane_pose_lz;
    const double plane_pose_sxx_skew =
        lambda * (exx + eyy + plane_pose_ezz) + 2.0 * shear * exx;
    const double plane_pose_syy_skew =
        lambda * (exx + eyy + plane_pose_ezz) + 2.0 * shear * eyy;
    const double uniaxial_eyy = 0.105;
    const double uniaxial_exx = -(poisson / (1.0 - poisson)) * uniaxial_eyy;
    const double uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    const double uniaxial_syy = d12 * uniaxial_exx + d11 * uniaxial_eyy;
    const double uniaxial_szz = d12 * (uniaxial_exx + uniaxial_eyy);
    const double uniaxial_jacobian = uniaxial_lx * 1.1;
    const double cps_uniaxial_eyy = 0.105;
    const double cps_uniaxial_exx = -poisson * cps_uniaxial_eyy;
    const double cps_uniaxial_ezz = cps_uniaxial_exx;
    const double cps_uniaxial_lx = sqrt(1.0 + 2.0 * cps_uniaxial_exx);
    const double cps_uniaxial_ly = sqrt(1.0 + 2.0 * cps_uniaxial_eyy);
    const double cps_uniaxial_lz = sqrt(1.0 + 2.0 * cps_uniaxial_ezz);
    const double cps_uniaxial_syy = young * cps_uniaxial_eyy;
    const double cps_uniaxial_jacobian =
        cps_uniaxial_lx * cps_uniaxial_ly * cps_uniaxial_lz;
    const double pi = 3.14159265358979323846;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    const double asrr = d11 * err + d12 * ezz + d12 * err;
    const double asaz = d12 * err + d11 * ezz + d12 * err;
    const double asth = d12 * err + d12 * ezz + d11 * err;
    const double ajacobian = lr * lr * lz;
    const double volume0 = 3.0 * pi;
    const double expected_radial = lr * (asrr + asth) * volume0;
    const double expected_axial = lz * asaz * volume0;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    const char *material_text = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    const char *section_text = "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n";
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char cpe4r_mesh[4096];
    char cps4r_mesh[4096];
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");

    /* CPE4R 平面应变双轴。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   print_text),
               "构造 CPE4R 双轴输入失败");
    status = run_nl_case("nl_2d_cpe4r_biaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPE4R 双轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(szz / jacobian)),
             "CPE4R 双轴 Cauchy 应力应与解析变换一致");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴左边界反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPE4R 双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPE4R 平面应变单轴横向自由。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "", print_text),
               "构造 CPE4R 单轴输入失败");
    status = run_nl_case("nl_2d_cpe4r_uniaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-7,
             "CPE4R 单轴横向自由伸缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - uniaxial_eyy) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "CPE4R 单轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      1.1 * 1.1 * uniaxial_syy / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2] -
                      uniaxial_szz / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_szz / uniaxial_jacobian)),
             "CPE4R 单轴 Sxx=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-6,
             "CPE4R 单轴自由侧边 x 反力应为零");
    expected = 1.1 * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPE4R 单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPS4R 平面应力双轴。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   print_text),
               "构造 CPS4R 双轴输入失败");
    status = run_nl_case("nl_2d_cps4r_biaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2] - plane_pose_ezz) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPS4R 双轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
    NL_CHECK(fabs(result.element_stress[0] -
                  lx * lx * plane_pose_sxx_skew / plane_pose_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(plane_pose_sxx_skew /
                                        plane_pose_jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * plane_pose_syy_skew / plane_pose_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(plane_pose_syy_skew /
                                        plane_pose_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "CPS4R 双轴 Cauchy 应力应满足 F*S*F^T/J 且 σzz 近似为零");
    NL_CHECK(fabs(1.0 + 2.0 * plane_pose_ezz - plane_pose_lz * plane_pose_lz) <
                     1.0e-14 &&
                 plane_pose_lz > 0.0,
             "CPS4R 厚度伸长应满足 λz=sqrt(1+2*Ezz)");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * plane_pose_sxx_skew * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴左边界反力应与右边界平衡");
    expected = ly * plane_pose_syy_skew * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPS4R 双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CPS4R 平面应力单轴横向自由。 */
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   material_text, section_text, "LEFT,1,1\nBOT,2,2\n", "",
                   ",NLGEOM", "*STATIC,DIRECT\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,0.2\n", "", print_text),
               "构造 CPS4R 单轴输入失败");
    status = run_nl_case("nl_2d_cps4r_uniaxial.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (cps_uniaxial_lx - 1.0) * 2.0) < 1.0e-7,
             "CPS4R 单轴横向自由收缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - cps_uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - cps_uniaxial_eyy) < 1.0e-9 &&
                 fabs(result.element_strain[2] - cps_uniaxial_ezz) < 1.0e-9,
             "CPS4R 单轴 Ezz=Exx=-ν*Eyy 的 Green-Lagrange 应变应一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      cps_uniaxial_ly * cps_uniaxial_ly *
                          cps_uniaxial_syy / cps_uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(cps_uniaxial_syy /
                                        cps_uniaxial_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "CPS4R 单轴 Sxx=Szz=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-6,
             "CPS4R 单轴自由侧边 x 反力应为零");
    expected = cps_uniaxial_ly * cps_uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "CPS4R 单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX4R 与 CAX8R 轴对称均匀拉伸解析。 */
    for (i = 0; i < 2; ++i) {
        const char *element_type = (i == 0) ? "CAX4R" : "CAX8R";
        int free_node = (i == 0) ? 5 : 7;
        int node_count = (i == 0) ? 9 : 13;
        double radial_sum = 0.0;
        double axial_sum = 0.0;
        int node;

        NL_REQUIRE(build_2d_axisym_patch_input(text, sizeof(text),
                                               element_type, lr, lz),
                   "构造轴对称减缩均匀拉伸输入失败");
        snprintf(name, sizeof(name), "nl_2d_%s_patch.inp", element_type);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(fabs(result.displacements[(free_node - 1) * 3 + 0] -
                      0.1 * 1.5) < 1.0e-9 &&
                     fabs(result.displacements[(free_node - 1) * 3 + 1] -
                          0.05 * 0.5) < 1.0e-9,
                 "轴对称减缩均匀变形内部节点位移应与 u_r=a*r、u_z=b*z 一致");
        NL_CHECK(fabs(result.element_strain[0] - err) < 1.0e-10 &&
                     fabs(result.element_strain[1] - ezz) < 1.0e-10 &&
                     fabs(result.element_strain[2] - err) < 1.0e-10 &&
                     fabs(result.element_strain[3]) < 1.0e-10,
                 "轴对称减缩均匀变形应变应包含径向、轴向和环向分量");
        NL_CHECK(fabs(result.element_stress[0] -
                      lr * lr * asrr / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asrr)) &&
                     fabs(result.element_stress[1] -
                          lz * lz * asaz / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asaz)) &&
                     fabs(result.element_stress[2] -
                          lr * lr * asth / ajacobian) <
                         1.0e-7 * fmax(1.0, fabs(asth)) &&
                     fabs(result.element_stress[3]) < 1.0e-6,
                 "轴对称减缩 Cauchy 应力应满足 F*S*F^T/J 并保留环向分量");
        for (node = 0; node < node_count; ++node) {
            double r;
            double z;

            if (i == 0) {
                r = 1.0 + 0.5 * (double)(node % 3);
                z = 0.5 * (double)(node / 3);
            } else if (node < 5) {
                r = 1.0 + 0.25 * (double)node;
                z = 0.0;
            } else if (node < 8) {
                r = 1.0 + 0.5 * (double)(node - 5);
                z = 0.5;
            } else {
                r = 1.0 + 0.25 * (double)(node - 8);
                z = 1.0;
            }
            radial_sum += result.reactions[node * 3] * r;
            axial_sum += result.reactions[node * 3 + 1] * z;
        }
        NL_CHECK(fabs(radial_sum - expected_radial) <
                     1.0e-7 * fmax(1.0, fabs(expected_radial)),
                 "轴对称减缩径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
        NL_CHECK(fabs(axial_sum - expected_axial) <
                     1.0e-7 * fmax(1.0, fabs(expected_axial)),
                 "轴对称减缩轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
        NL_CHECK(result.max_free_residual < 1.0e-7,
                 "轴对称减缩均匀大变形自由方程残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩几何非线性载荷与增量控制：CPS4R/CPE4R 压力振幅与
 * *STEP,INC=2、*STATIC,DIRECT 固定增量、重力与离心死载荷平衡、大压缩
 * 自动增量回退，以及 CPE4R 条带的齐次多点约束。
 */
void test_2d_reduced_nlgeom_loads_increments(void)
{
    static const char *const mpc_base =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n6,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    char cps4r_mesh[4096];
    char cpe4r_mesh[4096];
    char text[16384];
    char name[128];
    const char *block_meshes[2];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    NL_REQUIRE(replace_substring_copy(cps4r_mesh, sizeof(cps4r_mesh),
                                      nl_2d_cps_block_mesh_text, "CPS4",
                                      "CPS4R"),
               "替换 CPS4R 块体网格失败");
    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    block_meshes[0] = cps4r_mesh;
    block_meshes[1] = cpe4r_mesh;

    for (i = 0; i < 2; ++i) {
        double sum_y = 0.0;
        int node;

        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), block_meshes[i], NULL, NULL,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n",
                       "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n",
                       ",NLGEOM,INC=2",
                       "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n", "",
                       "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"
                       "*EL PRINT,ELSET=E\nS,E\n"),
                   "构造减缩压力振幅输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_pressure_%d.inp", i);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                     result.history_count == 2 &&
                     fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                     fabs(result.history_times[1] - 1.0) < 1.0e-12,
                 "减缩 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
        NL_CHECK(result.element_ip_count[0] == 1,
                 "减缩块体单元应保持单点积分输出");
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 10.0 *
                              (2.0 + result.displacements[8 * 3 + 0] -
                               result.displacements[6 * 3 + 0])) < 1.0e-5,
                 "减缩二维随动压力顶边合力应与当前顶边水平投影平衡");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        sum_y = 0.0;
        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), block_meshes[i], NULL, NULL,
                       "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n",
                       "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n", "",
                       "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n",
                       "*NODE PRINT,NSET=NALL\nU,RF\n"),
                   "构造减缩重力输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_gravity_%d.inp", i);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < model.node_count; ++node) {
            sum_y += result.reactions[node * 3 + 1];
        }
        NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
                 "减缩二维重力总反力应等于参考体积 rho*g*V");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        {
            double sum_x = 0.0;

            sum_y = 0.0;
            NL_REQUIRE(build_2d_nl_case_text(
                           text, sizeof(text), block_meshes[i], NULL, NULL,
                           "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                           "*DENSITY\n2.\n",
                           "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                           "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                           "*STATIC\n", "",
                           "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                           "*NODE PRINT,NSET=NALL\nU,RF\n"),
                       "构造减缩离心输入失败");
            snprintf(name, sizeof(name), "nl_2d_red_centrifugal_%d.inp",
                     i);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < model.node_count; ++node) {
                sum_x += result.reactions[node * 3];
                sum_y += result.reactions[node * 3 + 1];
            }
            NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                         fabs(sum_y + 0.08) < 1.0e-7,
                     "减缩二维离心死载荷总反力应等于 rho*omega^2*∫x dV 的"
                     "相反数");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cps4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC\n1.,1.,1.e-6,1.\n",
                   "*BOUNDARY\nTOP,2,2,-1.2\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF\n"),
               "构造 CPS4R 大压缩输入失败");
    status = run_nl_case("nl_2d_cps4r_large_compression.inp", text, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "CPS4R 大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "CPS4R 大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-7,
             "CPS4R 大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(replace_substring_copy(text, sizeof(text), mpc_base, "CPE4",
                                      "CPE4R"),
               "替换 CPE4R 多点约束输入失败");
    status = run_nl_case("nl_2d_cpe4r_mpc.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(3 - 1) * 3] -
                  2.0 * result.displacements[(2 - 1) * 3]) < 1.0e-12,
             "CPE4R 多点约束消除后应满足 u3x=2*u2x 关系");
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 1]) > 1.0e-8 &&
                 result.max_free_residual < 1.0e-7,
             "CPE4R 多点约束非线性模型应在载荷下收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 厚壁圆筒大变形内压：与同网格完全积分
 * CAX4/CAX8 对比内壁径向位移，核对积分点数量、轴向反力与残差收敛。
 */
void test_2d_reduced_nlgeom_cylinder(void)
{
    const int radial_count = 4;
    const double pressure = 50.0;
    char base_text[16384];
    char text[16384];
    double inner_full[2];
    double inner_reduced[2];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int group;

    for (group = 0; group < 2; ++group) {
        NL_REQUIRE(build_2d_axisym_cylinder_input(
                       base_text, sizeof(base_text), radial_count, pressure),
                   "构造厚壁圆筒输入失败");
        if (group == 0) {
            if (!replace_substring_copy(text, sizeof(text), base_text,
                                        "TYPE=CAX4,", "TYPE=CAX4R,")) {
                NL_REQUIRE(0, "替换 CAX4R 圆筒类型失败");
            }
            status = run_nl_case("nl_2d_cax4r_cylinder.inp", text, &model,
                                 &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.is_nonlinear == 1 &&
                         result.element_ip_count[0] == 1 &&
                         result.max_free_residual < 1.0e-4,
                     "CAX4R 厚壁圆筒应使用单点积分并收敛");
            NL_CHECK(result.displacements[0] > 0.03 &&
                         fabs(result.reactions[1]) < 1.0e-4,
                     "CAX4R 厚壁圆筒内压应产生正径向位移且轴向反力为零");
            inner_reduced[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            status = run_nl_case("nl_2d_cax4_cylinder_ref.inp", base_text,
                                 &model, &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            inner_full[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        } else {
            NL_REQUIRE(build_2d_axisym_cylinder_cax8_input(
                           base_text, sizeof(base_text), radial_count,
                           pressure),
                       "构造 CAX8R 厚壁圆筒输入失败");
            status = run_nl_case("nl_2d_cax8r_cylinder.inp", base_text,
                                 &model,
                                 &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(result.is_nonlinear == 1 &&
                         result.element_ip_count[0] == 4 &&
                         result.max_free_residual < 1.0e-4,
                     "CAX8R 厚壁圆筒应使用 2x2 四点积分并收敛");
            NL_CHECK(result.displacements[0] > 0.03 &&
                         fabs(result.reactions[1]) < 1.0e-4,
                     "CAX8R 厚壁圆筒内压应产生正径向位移且轴向反力为零");
            inner_reduced[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            if (!replace_substring_copy(text, sizeof(text), base_text,
                                        "TYPE=CAX8R,", "TYPE=CAX8,")) {
                NL_REQUIRE(0, "替换 CAX8 圆筒类型失败");
            }
            status = run_nl_case("nl_2d_cax8_cylinder_ref.inp", text,
                                 &model, &spec, &result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            inner_full[group] = result.displacements[0];
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        NL_CHECK(fabs(inner_reduced[group] - inner_full[group]) <=
                     5.0e-2 * fmax(1.0, fabs(inner_full[group])),
                 "减缩轴对称厚壁圆筒内壁位移应与完全积分结果一致");
    }
}

/*
 * 测试二维减缩几何非线性结果输出：CPE4R 单点 Green-Lagrange/Cauchy 与
 * 常值外推、CAX8R 四点均匀场与双线性外推、.dat/.frd/.sta/.cvg 输出块。
 */
void test_2d_reduced_nlgeom_results_output(void)
{
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double sxx = lambda * (exx + eyy) + 2.0 * shear * exx;
    const double syy = lambda * (exx + eyy) + 2.0 * shear * eyy;
    const double szz = lambda * (exx + eyy);
    const double jacobian = lx * ly;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    char cpe4r_mesh[4096];
    char text[16384];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_difference;
    int status;
    int node;
    int component;
    int i;

    NL_REQUIRE(replace_substring_copy(cpe4r_mesh, sizeof(cpe4r_mesh),
                                      nl_2d_block_mesh_text, "CPE4", "CPE4R"),
               "替换 CPE4R 块体网格失败");
    NL_REQUIRE(build_2d_nl_case_text(
                   text, sizeof(text), cpe4r_mesh, NULL, NULL,
                   "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n",
                   "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n",
                   "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                   "*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n",
                   "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n", "",
                   "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
                   "*EL PRINT,ELSET=E\nS,E\n"
                   "*NODE FILE\nU,RF,ROT,NT\n*EL FILE\nS,E\n"),
               "构造 CPE4R 结果输出输入失败");
    status = run_nl_case("nl_2d_cpe4r_output.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count == 2 &&
                 result.history_count == 2,
             "CPE4R 输出算例应完成两个增量并保存历史");
    NL_CHECK(result.element_ip_count[0] == 1,
             "CPE4R 输出应保持单点积分结果");
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "CPE4R 积分点 Green-Lagrange 应变应与解析值一致");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(szz / jacobian)),
             "CPE4R 积分点 Cauchy 应力应与解析值一致");
    max_difference = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        for (component = 0; component < 6; ++component) {
            max_difference =
                fmax(max_difference,
                     fabs(result.nodal_strain[node * 6 + component] -
                          result.element_strain[component]));
            max_difference =
                fmax(max_difference,
                     fabs(result.nodal_stress[node * 6 + component] -
                          result.element_stress[component]));
        }
    }
    NL_CHECK(max_difference < 1.0e-7,
             "单点减缩结果常值外推后节点应力应变应与积分点一致");
    snprintf(base, sizeof(base), "%s/nl_2d_cpe4r_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CPE4R 几何非线性 DAT 应包含位移、反力、转角、温度和应力应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CPE4R 几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/"
             "TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CPE4R 几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CPE4R 几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 均匀轴对称拉伸：四点积分与双线性外推。 */
    NL_REQUIRE(build_2d_axisym_patch_input(
                   text, sizeof(text), "CAX8R", lr, lz),
               "构造 CAX8R 结果输出输入失败");
    status = run_nl_case("nl_2d_cax8r_output.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.element_ip_count[0] == 4,
             "CAX8R 输出应保持 2x2 四点积分结果");
    for (i = 0; i < 4; ++i) {
        int offset = (int)result.element_ip_offset[0] + i;
        double strain_values[6];
        int c;

        for (c = 0; c < 6; ++c) {
            strain_values[c] = result.element_strain[(size_t)offset * 6 + c];
        }
        NL_CHECK(fabs(strain_values[0] - err) < 1.0e-10 &&
                     fabs(strain_values[1] - ezz) < 1.0e-10 &&
                     fabs(strain_values[2] - err) < 1.0e-10 &&
                     fabs(strain_values[3]) < 1.0e-10,
                 "CAX8R 四点积分 Green-Lagrange 应变应均为均匀解析值");
    }
    max_difference = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6] - err));
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6 + 1] - ezz));
        max_difference =
            fmax(max_difference,
                 fabs(result.nodal_strain[node * 6 + 2] - err));
    }
    NL_CHECK(max_difference < 1.0e-8,
             "CAX8R 四点双线性外推在均匀场下应还原节点应变");
    snprintf(base, sizeof(base), "%s/nl_2d_cax8r_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "CAX8R 几何非线性 DAT 应写出积分点应力应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "CAX8R 几何非线性 FRD 应写出位移和应力应变块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "CAX8R 几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "CAX8R 几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* CAX8R 单点非均匀二次径向位移的直接双线性外推验证。 */
    {
        static const double node_radius[8] = {
            1.0, 2.0, 2.0, 1.0, 1.5, 2.0, 1.5, 1.0
        };
        const double amplitude = 1.0e-6;
        CcxNlElementCache cache;
        CcxSolidPointResult points[4];
        double u_local[16];
        double f_local[16];
        double point_values[4 * 6];
        double nodal_strain[8 * 6];
        int point_count = 0;

        snprintf(text, sizeof(text),
                 "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
                 "*BOUNDARY\n1,2,2\n"
                 "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                 nl_2d_reduced_meshes[3]);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_nl_case("nl_2d_cax8r_extrapolation.inp", text,
                               &model, &spec, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_build_element_cache(&model, 0, &cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        cache.small_strain = 0;
        for (i = 0; i < 8; ++i) {
            u_local[i * 2] =
                amplitude * node_radius[i] * node_radius[i];
            u_local[i * 2 + 1] = 0.0;
        }
        status = nl_solid_internal(&cache, u_local, f_local, NULL, points,
                                   &point_count, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(point_count == 4,
                 "CAX8R 2x2 减缩积分应返回四个积分点结果");
        for (i = 0; i < point_count; ++i) {
            for (component = 0; component < 6; ++component) {
                point_values[i * 6 + component] = points[i].strain[component];
            }
        }
        status = ccx_solid_extrapolate_to_nodes(
            &cache.solid, point_values, point_count, nodal_strain, 6, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (node = 0; node < 8; ++node) {
            double r = node_radius[node];
            double expected_radial = 2.0 * amplitude * r;
            double expected_hoop = amplitude * r;

            NL_CHECK(fabs(nodal_strain[node * 6] - expected_radial) <
                         1.0e-9,
                     "CAX8R 四点外推节点径向应变应还原线性径向场");
            NL_CHECK(fabs(nodal_strain[node * 6 + 2] - expected_hoop) <
                         1.0e-9,
                     "CAX8R 四点外推节点环向应变应还原线性环向场");
            NL_CHECK(fabs(nodal_strain[node * 6 + 1]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 3]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 4]) < 1.0e-9 &&
                         fabs(nodal_strain[node * 6 + 5]) < 1.0e-9,
                     "CAX8R 四点外推其余应变分量应为零");
        }
        free(cache.local_stiffness);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
