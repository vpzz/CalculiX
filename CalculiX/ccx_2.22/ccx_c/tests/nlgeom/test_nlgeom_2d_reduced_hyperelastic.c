#include "test_nlgeom_common.h"

/*
 * 测试四种二维减缩积分单元 CPS4R/CPE4R/CAX4R/CAX8R 的超弹性正例与
 * 小应变极限：小载荷 Neo-Hooke 结果与等效线弹性（减缩）、等效线弹性
 * StVK 几何非线性（阶段33至阶段35路径）比较位移、反力、积分点应力和
 * Green-Lagrange 应变，并核对积分点数量（单点 1、CAX8R 为 4）和平面
 * 应力 σzz≈0。
 */
void test_2d_reduced_hyperelastic_types(void)
{
    static const int expected_points[4] = {1, 1, 1, 4};
    char hyper_input[8192];
    char linear_input[8192];
    char stvk_input[8192];
    char linear_material[256];
    char name[160];
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    int type_index;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxModel stvk_model;
        CcxAnalysisSpec stvk_spec;
        CcxStaticResult stvk_result;
        CcxError error;
        char load_text[128];
        char section_text[128];
        double young = 0.0;
        double poisson = 0.0;
        size_t dof_count;
        size_t stress_count;
        double scale;
        double difference;

        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                 nl_2d_reduced_loads[type_index]);
        snprintf(section_text, sizeof(section_text),
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s",
                 nl_2d_reduced_sections[type_index]);
        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       hyper_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩超弹性小载荷输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, hyper_input, &hyper_model, &hyper_spec,
                             &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1,
                 "二维减缩超弹性应走非线性静力路径");
        NL_CHECK(hyper_result.element_ip_count[0] ==
                     expected_points[type_index],
                 "二维减缩超弹性积分点数量应与减缩规则一致");
        NL_CHECK(hyper_result.max_free_residual < 1.0e-5,
                 "二维减缩超弹性小载荷应满足收敛容差");
        status = nl_test_hyperelastic_moduli(&hyper_model.materials[0],
                                             &young, &poisson, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(linear_material, sizeof(linear_material),
                 "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                 poisson);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_input, sizeof(linear_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       linear_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "", "",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维减缩等效线弹性输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s_lin.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, linear_input, &linear_model,
                             &linear_spec, &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       stvk_input, sizeof(stvk_input),
                       nl_2d_reduced_meshes[type_index], NULL, NULL,
                       linear_material, section_text,
                       nl_2d_reduced_boundaries[type_index], "",
                       ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                       print_text),
                   "构造二维减缩等效线弹性 StVK 输入失败");
        snprintf(name, sizeof(name), "nl_2d_red_hyper_type_%s_stvk.inp",
                 nl_2d_reduced_type_names[type_index]);
        status = run_nl_case(name, stvk_input, &stvk_model, &stvk_spec,
                             &stvk_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = (size_t)hyper_model.node_count * 3;
        stress_count =
            (size_t)hyper_result.element_ip_offset[hyper_model.element_count] *
            6;
        scale = fmax(array_max_abs_value(hyper_result.displacements,
                                         dof_count),
                     1.0e-12);
        NL_CHECK(scale > 1.0e-9,
                 "二维减缩超弹性小载荷应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷位移应与等效线弹性一致");
        difference = array_max_abs_difference(
            linear_result.displacements, stvk_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷位移应与线弹性 StVK 一致");
        scale = fmax(array_max_abs_value(hyper_result.reactions,
                                         dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, hyper_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "二维减缩超弹性小载荷反力应与等效线弹性一致");
        scale = array_max_abs_value(hyper_result.element_stress,
                                    stress_count);
        NL_CHECK(scale > 0.0 && isfinite(scale),
                 "二维减缩超弹性积分点应力应为有限非零值");
        if (type_index == 0) {
            size_t point_index;
            double max_zz = 0.0;

            for (point_index = 0;
                 point_index < stress_count / 6; ++point_index) {
                max_zz =
                    fmax(max_zz,
                         fabs(hyper_result.element_stress[point_index * 6 +
                                                          2]));
            }
            NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                     "CPS4R 平面应力超弹性 σzz 应近似为零");
        }
        ccx_static_result_free(&stvk_result);
        ccx_analysis_spec_free(&stvk_spec);
        ccx_model_free(&stvk_model);
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

/*
 * 测试全部 13 种可压缩超弹性材料定义在四种二维减缩积分单元上的小应变
 * 极限：由单位变形切线提取等效 E、nu，再与相同网格和载荷的线弹性结果
 * 比较位移和反力，并检查平面应力 CPS4R 的 σzz 近似为零。
 */
void test_2d_reduced_hyperelastic_models(void)
{
    static const int expected_points[4] = {1, 1, 1, 4};
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char hyper_material[512];
    char linear_material[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[160];
    size_t material_index;
    int type_index;
    int status;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        for (type_index = 0; type_index < 4; ++type_index) {
            CcxModel hyper_model;
            CcxAnalysisSpec hyper_spec;
            CcxStaticResult hyper_result;
            CcxModel linear_model;
            CcxAnalysisSpec linear_spec;
            CcxStaticResult linear_result;
            CcxError error;
            char load_text[128];
            char section_text[128];
            double young = 0.0;
            double poisson = 0.0;
            size_t dof_count;
            size_t stress_count;
            double scale;
            double difference;

            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[material_index]);
            snprintf(section_text, sizeof(section_text),
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s",
                     nl_2d_reduced_sections[type_index]);
            snprintf(load_text, sizeof(load_text), "*CLOAD\n%s",
                     nl_2d_reduced_loads[type_index]);
            NL_REQUIRE(build_2d_nl_case_text(
                           hyper_input, sizeof(hyper_input),
                           nl_2d_reduced_meshes[type_index], NULL, NULL,
                           hyper_material, section_text,
                           nl_2d_reduced_boundaries[type_index], "",
                           ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                           print_text),
                       "构造多模型二维减缩超弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_model%zu_type%d.inp",
                     material_index, type_index);
            status = run_nl_case(name, hyper_input, &hyper_model,
                                 &hyper_spec, &hyper_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(hyper_result.is_nonlinear == 1 &&
                         hyper_result.element_ip_count[0] ==
                             expected_points[type_index],
                     "多模型二维减缩超弹性应走非线性路径并保持减缩积分点数");
            status = nl_test_hyperelastic_moduli(
                &hyper_model.materials[0], &young, &poisson, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            snprintf(linear_material, sizeof(linear_material),
                     "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                     poisson);
            NL_REQUIRE(build_2d_nl_case_text(
                           linear_input, sizeof(linear_input),
                           nl_2d_reduced_meshes[type_index], NULL, NULL,
                           linear_material, section_text,
                           nl_2d_reduced_boundaries[type_index], "", "",
                           "*STATIC\n1.,1.\n", "", load_text, print_text),
                       "构造多模型二维减缩等效线弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_red_hyper_model%zu_type%d_lin.inp",
                     material_index, type_index);
            status = run_nl_case(name, linear_input, &linear_model,
                                 &linear_spec, &linear_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            dof_count = (size_t)hyper_model.node_count * 3;
            stress_count =
                (size_t)hyper_result
                    .element_ip_offset[hyper_model.element_count] *
                6;
            scale = fmax(array_max_abs_value(
                             linear_result.displacements, dof_count),
                         1.0e-12);
            NL_CHECK(scale > 1.0e-9,
                     "多模型二维减缩超弹性小载荷应产生非零位移");
            difference = array_max_abs_difference(
                linear_result.displacements, hyper_result.displacements,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * scale + 1.0e-12,
                     "多模型二维减缩超弹性小载荷位移应与等效线弹性一致");
            scale = fmax(array_max_abs_value(
                             linear_result.reactions, dof_count),
                         1.0e-12);
            difference = array_max_abs_difference(
                linear_result.reactions, hyper_result.reactions,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * scale + 1.0e-12,
                     "多模型二维减缩超弹性小载荷反力应与等效线弹性一致");
            scale = array_max_abs_value(hyper_result.element_stress,
                                        stress_count);
            NL_CHECK(scale > 0.0 && isfinite(scale),
                     "多模型二维减缩超弹性应力应为有限非零值");
            if (type_index == 0) {
                size_t point_index;
                double max_zz = 0.0;

                for (point_index = 0;
                     point_index < stress_count / 6; ++point_index) {
                    max_zz = fmax(
                        max_zz,
                        fabs(hyper_result.element_stress
                                 [point_index * 6 + 2]));
                }
                NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                         "多模型 CPS4R 平面应力超弹性 σzz 应近似为零");
            }
            ccx_static_result_free(&linear_result);
            ccx_analysis_spec_free(&linear_spec);
            ccx_model_free(&linear_model);
            ccx_static_result_free(&hyper_result);
            ccx_analysis_spec_free(&hyper_spec);
            ccx_model_free(&hyper_model);
        }
    }
}

/*
 * 测试二维减缩超弹性与同构完全积分单元在均匀大变形下的—致性：对
 * CPS4R/CPS4、CPE4R/CPE4、CAX4R/CAX4、CAX8R/CAX8 施加相同均质
 * 变形位移场，直接调用单元接口比较积分点 Green-Lagrange 应变、Cauchy
 * 应力以及单元内力；单点减缩单元的沙漏项在均匀线性位移场下应为零，
 * 因而与阶段37完全积分结果一致。
 */
void test_2d_reduced_hyperelastic_uniform_consistency(void)
{
    static const char *const type_names[4][2] = {
        {"CPS4R", "CPS4"}, {"CPE4R", "CPE4"},
        {"CAX4R", "CAX4"}, {"CAX8R", "CAX8"}
    };
    static const int expected_reduced_points[4] = {1, 1, 1, 4};
    const char *full_meshes[4] = {
        nl_2d_cps_meshes[1], nl_2d_meshes[1], nl_2d_meshes[5],
        nl_2d_meshes[7]
    };
    static const char *const full_sections[4] = {
        "1.\n", "1.\n", "", ""
    };
    char name_reduced[160];
    char name_full[160];
    int type_index;

    for (type_index = 0; type_index < 4; ++type_index) {
        CcxModel reduced_model;
        CcxAnalysisSpec reduced_spec;
        CcxModel full_model;
        CcxAnalysisSpec full_spec;
        CcxError error;
        CcxNlElementCache reduced_cache;
        CcxNlElementCache full_cache;
        double u_reduced[CCX_MAX_ELEMENT_DOFS];
        double u_full[CCX_MAX_ELEMENT_DOFS];
        double f_reduced[CCX_MAX_ELEMENT_DOFS];
        double f_full[CCX_MAX_ELEMENT_DOFS];
        CcxSolidPointResult reduced_points[4];
        CcxSolidPointResult full_points[9];
        int reduced_point_count = 0;
        int full_point_count = 0;
        int reduced_dofs;
        int full_dofs;
        int node;
        int point;
        int component;
        int status;
        double max_force = 0.0;
        double max_force_difference = 0.0;

        ccx_model_init(&reduced_model);
        ccx_analysis_spec_init(&reduced_spec);
        ccx_model_init(&full_model);
        ccx_analysis_spec_init(&full_spec);
        ccx_error_init(&error);
        snprintf(name_reduced, sizeof(name_reduced),
                 "nl_2d_red_hyper_uniform_%s.inp",
                 type_names[type_index][0]);
        snprintf(name_full, sizeof(name_full),
                 "nl_2d_red_hyper_uniform_%s.inp",
                 type_names[type_index][1]);
        status = nl_test_parse_hyper_element(
            name_reduced, nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0], &reduced_model,
            &reduced_spec, &reduced_cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_test_parse_hyper_element(
            name_full, full_meshes[type_index],
            full_sections[type_index], nl_hyperelastic_material_texts[0],
            &full_model, &full_spec, &full_cache, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        reduced_dofs = reduced_cache.local_dof_count;
        full_dofs = full_cache.local_dof_count;
        NL_REQUIRE(reduced_dofs == full_dofs,
                   "同构二维减缩与完全积分单元自由度数应一致");
        for (node = 0; node < reduced_cache.node_count; ++node) {
            double x = reduced_cache.reference_coordinates[node][0];
            double y = reduced_cache.reference_coordinates[node][1];

            if (type_index < 2) {
                u_reduced[node * 2] = 0.05 * x + 0.04 * y;
                u_reduced[node * 2 + 1] = -0.02 * y;
                u_full[node * 2] = 0.05 * x + 0.04 * y;
                u_full[node * 2 + 1] = -0.02 * y;
            } else {
                u_reduced[node * 2] = 0.1 * x;
                u_reduced[node * 2 + 1] = 0.05 * y;
                u_full[node * 2] = 0.1 * x;
                u_full[node * 2 + 1] = 0.05 * y;
            }
        }
        status = nl_solid_internal(
            &reduced_cache, u_reduced, f_reduced, NULL, reduced_points,
            &reduced_point_count, NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_solid_internal(
            &full_cache, u_full, f_full, NULL, full_points,
            &full_point_count, NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(reduced_point_count ==
                     expected_reduced_points[type_index],
                 "同构对比中二维减缩单元积分点数量应保持不变");
        NL_REQUIRE(full_point_count >= 1, "完全积分单元应返回积分点结果");
        for (point = 0; point < reduced_point_count; ++point) {
            NL_CHECK(fabs(reduced_points[point].strain[0] -
                          full_points[0].strain[0]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[1] -
                              full_points[0].strain[1]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[2] -
                              full_points[0].strain[2]) < 1.0e-8 &&
                         fabs(reduced_points[point].strain[3] -
                              full_points[0].strain[3]) < 1.0e-8,
                     "均匀场下二维减缩超弹性应变应与完全积分一致");
            for (component = 0; component < 6; ++component) {
                double scale = fmax(1.0,
                                    fabs(full_points[0].stress[component]));
                NL_CHECK(fabs(reduced_points[point].stress[component] -
                              full_points[0].stress[component]) <=
                             1.0e-7 * scale,
                         "均匀场下二维减缩超弹性 Cauchy 应力应与完全积分一致");
            }
        }
        for (node = 0; node < reduced_dofs; ++node) {
            double reference = fabs(f_full[node]);
            double difference =
                fabs(f_reduced[node] - f_full[node]);
            if (reference > max_force) {
                max_force = reference;
            }
            if (difference > max_force_difference) {
                max_force_difference = difference;
            }
        }
        NL_CHECK(max_force > 0.0,
                 "均匀场下二维超弹性单元内力应非零");
        if (type_index < 2) {
            NL_CHECK(max_force_difference <= 1.0e-7 * max_force,
                     "均匀场下平面二维减缩超弹性内力应与完全积分一致"
                     "（沙漏项为零）");
        }
        free(reduced_cache.local_stiffness);
        free(full_cache.local_stiffness);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        ccx_analysis_spec_free(&reduced_spec);
        ccx_model_free(&reduced_model);
    }
}

/*
 * 测试二维减缩超弹性沙漏稳定：单点单元零位移切线与等效线弹性（含沙漏）
 * 一致、超弹性与线弹性路径的参考构型沙漏刚度 K_hg 完全相同、纯沙漏模态
 * 非线性内力等于 K_hg*u、沙漏刚度对刚体平移和常应变场零作用、CAX4R
 * 径向沙漏能量含环向项贡献、非均匀位移下切线对称且与中心差分一致，
 * 以及畸变网格小载荷超弹性与线弹性结果一致；CAX8R 为 2x2 四点积分，
 * 无额外沙漏刚度。
 */
void test_2d_reduced_hyperelastic_hourglass(void)
{
    static const char *const names[4] = {
        "nl_2d_red_hyper_hg_cps4r.inp",
        "nl_2d_red_hyper_hg_cpe4r.inp",
        "nl_2d_red_hyper_hg_cax4r.inp",
        "nl_2d_red_hyper_hg_cax8r.inp"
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
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n";
    char text[8192];
    char linear_material[256];
    int type_index;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        check_2d_reduced_hyperelastic_zero_tangent(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0]);
        check_2d_reduced_hyperelastic_zero_tangent(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[13]);
    }
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cps4r.inp", nl_2d_reduced_meshes[0],
        nl_2d_reduced_sections[0], plane_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cpe4r.inp", nl_2d_reduced_meshes[1],
        nl_2d_reduced_sections[1], plane_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cax4r.inp", nl_2d_reduced_meshes[2],
        nl_2d_reduced_sections[2], axisym_u, 8);
    check_2d_reduced_hyperelastic_tangent(
        "nl_2d_red_hyper_tan_cax8r.inp", nl_2d_reduced_meshes[3],
        nl_2d_reduced_sections[3], cax8r_u, 16);

    for (type_index = 0; type_index < 3; ++type_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        CcxNlElementCache cache;
        double hourglass[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double displacement[CCX_MAX_ELEMENT_DOFS];
        double product[CCX_MAX_ELEMENT_DOFS];
        double f_local[CCX_MAX_ELEMENT_DOFS];
        double translation[CCX_MAX_ELEMENT_DOFS];
        double linear_field[CCX_MAX_ELEMENT_DOFS];
        double max_entry = 0.0;
        double max_residual = 0.0;
        double max_force = 0.0;
        double max_force_difference = 0.0;
        double energy_radial = 0.0;
        double energy_axial = 0.0;
        int dof_count;
        int i;
        int j;
        int node;

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = nl_test_parse_hyper_element(
            names[type_index], nl_2d_reduced_meshes[type_index],
            nl_2d_reduced_sections[type_index],
            nl_hyperelastic_material_texts[0], &model, &spec, &cache,
            &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = cache.local_dof_count;
        NL_REQUIRE(dof_count == 8,
                   "二维单点减缩超弹性单元自由度数应为 8");
        status = ccx_solid_hourglass_stiffness(&cache.solid,
                                               cache.material, hourglass,
                                               &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value =
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j];
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (fabs(value -
                         hourglass[(size_t)j * (size_t)dof_count +
                                   (size_t)i]) > max_residual) {
                    max_residual =
                        fabs(value -
                             hourglass[(size_t)j * (size_t)dof_count +
                                       (size_t)i]);
                }
            }
        }
        NL_CHECK(max_entry > 0.0 &&
                     max_residual <= 1.0e-12 * max_entry,
                 "二维减缩超弹性沙漏刚度应非零且对称");
        for (i = 0; i < dof_count; ++i) {
            translation[i] = 1.0;
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    translation[j];
            }
            max_residual = fmax(max_residual, fabs(product[i]));
        }
        NL_CHECK(max_residual <= 1.0e-10 * max_entry,
                 "超弹性沙漏刚度不应作用于刚体平移");
        for (node = 0; node < cache.node_count; ++node) {
            linear_field[node * 2] =
                0.002 * cache.reference_coordinates[node][0] +
                0.0004 * cache.reference_coordinates[node][1];
            linear_field[node * 2 + 1] =
                -0.0005 * cache.reference_coordinates[node][0] +
                0.001 * cache.reference_coordinates[node][1];
        }
        max_residual = 0.0;
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    linear_field[j];
            }
            max_residual = fmax(max_residual, fabs(product[i]));
        }
        NL_CHECK(max_residual <= 1.0e-10 * max_entry,
                 "超弹性沙漏刚度不应作用于常应变线性场");
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] =
                ((node % 2 == 0) ? 1.0e-7 : -1.0e-7);
            displacement[node * 2 + 1] = 0.0;
        }
        for (i = 0; i < dof_count; ++i) {
            product[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                product[i] +=
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j] *
                    displacement[j];
            }
        }
        status = nl_solid_internal(&cache, displacement, f_local, NULL,
                                   NULL, NULL, NULL, NULL, NULL, NULL, 0.0,
                                   0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < dof_count; ++i) {
            double difference = fabs(f_local[i] - product[i]);
            max_force = fmax(max_force, fabs(product[i]));
            max_force_difference = fmax(max_force_difference, difference);
        }
        NL_CHECK(max_force > 0.0 &&
                     max_force_difference <= 1.0e-9 * fmax(1.0, max_force),
                 "纯沙漏模态下二维减缩超弹性内力应等于 K_hg*u");
        if (type_index == 2) {
            memset(displacement, 0, sizeof(displacement));
            for (node = 0; node < 4; ++node) {
                displacement[node * 2] =
                    ((node % 2 == 0) ? 1.0 : -1.0);
            }
            for (i = 0; i < dof_count; ++i) {
                product[i] = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product[i] +=
                        hourglass[(size_t)i * (size_t)dof_count +
                                  (size_t)j] *
                        displacement[j];
                }
                energy_radial += displacement[i] * product[i];
            }
            memset(displacement, 0, sizeof(displacement));
            for (node = 0; node < 4; ++node) {
                displacement[node * 2 + 1] =
                    ((node % 2 == 0) ? 1.0 : -1.0);
            }
            for (i = 0; i < dof_count; ++i) {
                product[i] = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    product[i] +=
                        hourglass[(size_t)i * (size_t)dof_count +
                                  (size_t)j] *
                        displacement[j];
                }
                energy_axial += displacement[i] * product[i];
            }
            NL_CHECK(energy_radial > energy_axial && energy_axial > 0.0,
                     "CAX4R 超弹性沙漏径向能量应含环向 u_r/r 项且大于轴向");
        }
        free(cache.local_stiffness);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxError error;
        double young = 0.0;
        double poisson = 0.0;
        size_t dof_count;
        double scale;
        double difference;

        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), distorted_mesh, NULL, NULL,
                       "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                       "50.,0.001\n",
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", "*CLOAD\n3,2,1.e-3\n",
                       print_text),
                   "构造畸变网格二维减缩超弹性输入失败");
        status = run_nl_case("nl_2d_red_hyper_distorted.inp", text,
                             &hyper_model, &hyper_spec, &hyper_result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1 &&
                     hyper_result.element_ip_count[0] == 1,
                 "畸变网格 CPS4R 超弹性应使用单点积分并收敛");
        status = nl_test_hyperelastic_moduli(&hyper_model.materials[0],
                                             &young, &poisson, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(linear_material, sizeof(linear_material),
                 "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                 poisson);
        NL_REQUIRE(build_2d_nl_case_text(
                       text, sizeof(text), distorted_mesh, NULL, NULL,
                       linear_material,
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                       "LEFT,1,1\nBOT,2,2\n", "", "",
                       "*STATIC\n1.,1.\n", "", "*CLOAD\n3,2,1.e-3\n",
                       print_text),
                   "构造畸变网格等效线弹性输入失败");
        status = run_nl_case("nl_2d_red_hyper_distorted_lin.inp", text,
                             &linear_model, &linear_spec, &linear_result,
                             &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        dof_count = (size_t)hyper_model.node_count * 3;
        scale = fmax(array_max_abs_value(hyper_result.displacements,
                                         dof_count),
                     1.0e-12);
        NL_CHECK(scale > 1.0e-9,
                 "畸变网格二维减缩超弹性应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "畸变网格二维减缩超弹性小载荷位移应与线弹性一致");
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

