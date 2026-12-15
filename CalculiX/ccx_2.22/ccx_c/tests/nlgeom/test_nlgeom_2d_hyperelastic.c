#include "test_nlgeom_common.h"

/*
 * 测试十二种二维完全积分实体在 *STEP,NLGEOM 下的 Neo-Hooke 超弹性正例
 * 和小应变极限：每种单元分别运行超弹性小载荷与等效线弹性静力，比较位移
 * 和反力，检查平面应力单元 σzz 近似为零。
 */
void test_2d_hyperelastic_element_types(void)
{
    static const char *const names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    const char *hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    const double young = 295.08196721311475;
    const double poisson = 0.47540983606557374;
    char linear_material[256];
    char section_text[256];
    char load_text[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[128];
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    int type_index;
    int status;

    snprintf(linear_material, sizeof(linear_material),
             "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young, poisson);
    for (type_index = 0; type_index < 12; ++type_index) {
        CcxModel hyper_model;
        CcxAnalysisSpec hyper_spec;
        CcxStaticResult hyper_result;
        CcxModel linear_model;
        CcxAnalysisSpec linear_spec;
        CcxStaticResult linear_result;
        CcxError error;
        const char *mesh;
        const char *section;
        const char *boundary;
        const char *load;
        size_t dof_count;
        size_t stress_count;
        double scale;
        double difference;
        size_t i;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
            boundary = nl_2d_boundaries[type_index];
            load = nl_2d_loads[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
            load = nl_2d_loads[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
            load = nl_2d_loads[index];
        }
        snprintf(load_text, sizeof(load_text), "*CLOAD\n%s", load);
        snprintf(section_text, sizeof(section_text),
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s", section);
        NL_REQUIRE(build_2d_nl_case_text(
                       hyper_input, sizeof(hyper_input), mesh, NULL, NULL,
                       hyper_material, section_text, boundary, "", ",NLGEOM",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维超弹性单元输入失败");
        snprintf(name, sizeof(name), "nl_2d_hyper_type_%s.inp",
                 names[type_index]);
        status = run_nl_case(name, hyper_input, &hyper_model, &hyper_spec,
                             &hyper_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(build_2d_nl_case_text(
                       linear_input, sizeof(linear_input), mesh, NULL, NULL,
                       linear_material, section_text, boundary, "", "",
                       "*STATIC\n1.,1.\n", "", load_text, print_text),
                   "构造二维等效线弹性单元输入失败");
        snprintf(name, sizeof(name), "nl_2d_hyper_type_%s_linear.inp",
                 names[type_index]);
        status = run_nl_case(name, linear_input, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(hyper_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维超弹性单元应走非线性静力路径");
        dof_count = (size_t)hyper_model.node_count * 3;
        stress_count =
            (size_t)hyper_result.element_ip_offset[hyper_model.element_count] *
            6;
        scale = array_max_abs_value(linear_result.displacements, dof_count);
        NL_CHECK(scale > 0.0, "二维超弹性小载荷应产生非零位移");
        difference = array_max_abs_difference(
            linear_result.displacements, hyper_result.displacements,
            dof_count);
        NL_CHECK(difference <= 1.0e-3 * fmax(scale, 1.0e-12) + 1.0e-12,
                 "二维超弹性小载荷位移应与等效线弹性一致");
        scale = array_max_abs_value(linear_result.reactions, dof_count);
        difference = array_max_abs_difference(
            linear_result.reactions, hyper_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * fmax(scale, 1.0e-12) + 1.0e-12,
                 "二维超弹性小载荷反力应与等效线弹性一致");
        scale = array_max_abs_value(hyper_result.element_stress,
                                    stress_count);
        NL_CHECK(scale > 0.0 && isfinite(scale),
                 "二维超弹性积分点应力应为有限非零值");
        if (type_index >= 4 && type_index < 8) {
            double max_zz = 0.0;

            for (i = 0; i < stress_count / 6; ++i) {
                max_zz = fmax(max_zz,
                              fabs(hyper_result.element_stress[i * 6 + 2]));
            }
            NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                     "平面应力超弹性积分点 σzz 应近似为零");
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&hyper_result);
        ccx_analysis_spec_free(&hyper_spec);
        ccx_model_free(&hyper_model);
    }
}

/*
 * 测试全部现有可压缩超弹性模型及 N 取值在 CPE4、CPS4、CAX4 上的小应变
 * 极限：由单位变形处切线提取等效 E、nu，再运行相同网格和载荷的线弹性
 * 对照，比较位移和反力；同时检查平面应力 σzz 近似为零。
 */
void test_2d_hyperelastic_models(void)
{
    const char *print_text =
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n";
    char hyper_material[512];
    char linear_material[256];
    char section_text[256];
    char load_text[256];
    char hyper_input[8192];
    char linear_input[8192];
    char name[128];
    size_t material_index;
    int model_type;
    int status;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        for (model_type = 0; model_type < 3; ++model_type) {
            CcxModel hyper_model;
            CcxAnalysisSpec hyper_spec;
            CcxStaticResult hyper_result;
            CcxModel linear_model;
            CcxAnalysisSpec linear_spec;
            CcxStaticResult linear_result;
            CcxError error;
            const char *mesh;
            const char *section;
            const char *boundary;
            const char *load;
            double young = 0.0;
            double poisson = 0.0;
            size_t dof_count;
            size_t stress_count;
            double scale;
            double difference;
            size_t i;

            if (model_type == 0) {
                mesh = nl_2d_meshes[1];
                section = "1.\n";
                boundary = nl_2d_boundaries[1];
                load = nl_2d_loads[1];
            } else if (model_type == 1) {
                mesh = nl_2d_cps_meshes[1];
                section = "1.\n";
                boundary = nl_2d_boundaries[1];
                load = nl_2d_loads[1];
            } else {
                mesh = nl_2d_meshes[5];
                section = "";
                boundary = nl_2d_boundaries[5];
                load = nl_2d_loads[5];
            }
            snprintf(hyper_material, sizeof(hyper_material),
                     "*MATERIAL,NAME=M\n%s",
                     nl_hyperelastic_material_texts[material_index]);
            snprintf(section_text, sizeof(section_text),
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s", section);
            snprintf(load_text, sizeof(load_text), "*CLOAD\n%s", load);
            NL_REQUIRE(build_2d_nl_case_text(
                           hyper_input, sizeof(hyper_input), mesh, NULL,
                           NULL, hyper_material, section_text, boundary, "",
                           ",NLGEOM", "*STATIC\n1.,1.\n", "", load_text,
                           print_text),
                       "构造多模型二维超弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_model%zu_type%d.inp", material_index,
                     model_type);
            status = run_nl_case(name, hyper_input, &hyper_model,
                                 &hyper_spec, &hyper_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            status = nl_test_hyperelastic_moduli(
                &hyper_model.materials[0], &young, &poisson, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            snprintf(linear_material, sizeof(linear_material),
                     "*MATERIAL,NAME=M\n*ELASTIC\n%.17g,%.17g\n", young,
                     poisson);
            NL_REQUIRE(build_2d_nl_case_text(
                           linear_input, sizeof(linear_input), mesh, NULL,
                           NULL, linear_material, section_text, boundary,
                           "", "",
                           "*STATIC\n1.,1.\n", "", load_text, print_text),
                       "构造多模型等效线弹性输入失败");
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_model%zu_type%d_linear.inp",
                     material_index, model_type);
            status = run_nl_case(name, linear_input, &linear_model,
                                 &linear_spec, &linear_result, &error);
            NL_REQUIRE(status == CCX_OK, error.message);
            NL_CHECK(hyper_result.is_nonlinear == 1 &&
                         linear_result.is_nonlinear == 0,
                     "多模型二维超弹性应走非线性静力路径");
            dof_count = (size_t)hyper_model.node_count * 3;
            stress_count =
                (size_t)hyper_result
                    .element_ip_offset[hyper_model.element_count] *
                6;
            scale = array_max_abs_value(linear_result.displacements,
                                        dof_count);
            NL_CHECK(scale > 0.0,
                     "多模型二维超弹性小载荷应产生非零位移");
            difference = array_max_abs_difference(
                linear_result.displacements, hyper_result.displacements,
                dof_count);
            NL_CHECK(difference <= 2.0e-3 * fmax(scale, 1.0e-12) +
                                       1.0e-12,
                     "多模型二维超弹性小载荷位移应与等效线弹性一致");
            scale = array_max_abs_value(linear_result.reactions, dof_count);
            difference = array_max_abs_difference(
                linear_result.reactions, hyper_result.reactions, dof_count);
            NL_CHECK(difference <= 2.0e-3 * fmax(scale, 1.0e-12) +
                                       1.0e-12,
                     "多模型二维超弹性小载荷反力应与等效线弹性一致");
            scale = array_max_abs_value(hyper_result.element_stress,
                                        stress_count);
            NL_CHECK(scale > 0.0 && isfinite(scale),
                     "多模型二维超弹性应力应为有限非零值");
            if (model_type == 1) {
                double max_zz = 0.0;

                for (i = 0; i < stress_count / 6; ++i) {
                    max_zz = fmax(
                        max_zz,
                        fabs(hyper_result.element_stress[i * 6 + 2]));
                }
                NL_CHECK(max_zz <= 1.0e-6 * fmax(1.0, scale),
                         "多模型平面应力超弹性 σzz 应近似为零");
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
 * 测试 CPE4 平面应变超弹性单元与同构 C3D8 三维单元在相同均质变形下
 *的一致性和能量共轭：比较积分点 Green-Lagrange 应变/Cauchy 应力、平面内
 * 节点力、切线子块和 f·u 与参考材料应力虚功。覆盖全部现有超弹性模型。
 */
void test_2d_hyperelastic_3d_consistency(void)
{
    static const char *const cube_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E\n1,1,2,3,4,5,6,7,8\n";
    const double f11 = 1.12;
    const double f12 = 0.08;
    const double f21 = -0.03;
    const double f22 = 1.06;
    size_t material_index;

    for (material_index = 0;
         material_index <
         sizeof(nl_hyperelastic_material_texts) /
             sizeof(nl_hyperelastic_material_texts[0]);
         ++material_index) {
        CcxModel model2;
        CcxAnalysisSpec spec2;
        CcxNlElementCache cache2;
        CcxModel model3;
        CcxAnalysisSpec spec3;
        CcxNlElementCache cache3;
        CcxError error;
        CcxSolidPointResult points2[27];
        CcxSolidPointResult points3[27];
        double u2[CCX_MAX_ELEMENT_DOFS];
        double u3[CCX_MAX_ELEMENT_DOFS];
        double f2[CCX_MAX_ELEMENT_DOFS];
        double f3[CCX_MAX_ELEMENT_DOFS];
        double k2[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double k3[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double deformation[3][3];
        double reference_stress[6];
        double reference_tangent[36];
        double h[3][3];
        double dc[3][3];
        double de[6];
        double f_dot_u = 0.0;
        double energy_derivative = 0.0;
        double scale;
        double max_difference;
        int point_count2 = 0;
        int point_count3 = 0;
        int node;
        int i;
        int j;
        int k;
        int status;

        status = nl_test_parse_hyper_element(
            "nl_2d_hyper_3d2.inp", nl_2d_meshes[1], "1.\n",
            nl_hyperelastic_material_texts[material_index], &model2, &spec2,
            &cache2, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(cache2.solid.dimension == 2 &&
                       cache2.node_count == 4,
                   "二维超弹性对照单元缓存无效");
        status = nl_test_parse_hyper_element(
            "nl_2d_hyper_3d3.inp", cube_mesh, "",
            nl_hyperelastic_material_texts[material_index], &model3, &spec3,
            &cache3, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_REQUIRE(cache3.solid.dimension == 3 &&
                       cache3.node_count == 8,
                   "三维超弹性对照单元缓存无效");
        memset(u2, 0, sizeof(u2));
        memset(u3, 0, sizeof(u3));
        for (node = 0; node < 4; ++node) {
            double x = cache2.reference_coordinates[node][0];
            double y = cache2.reference_coordinates[node][1];
            double ux = (f11 - 1.0) * x + f12 * y;
            double uy = f21 * x + (f22 - 1.0) * y;

            u2[node * 2] = ux;
            u2[node * 2 + 1] = uy;
            u3[node * 3] = ux;
            u3[node * 3 + 1] = uy;
            u3[(node + 4) * 3] = ux;
            u3[(node + 4) * 3 + 1] = uy;
        }
        status = nl_solid_internal(&cache2, u2, f2, k2, points2,
                                   &point_count2, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        status = nl_solid_internal(&cache3, u3, f3, k3, points3,
                                   &point_count3, NULL, NULL, NULL, NULL,
                                   0.0, 0.0, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(point_count2 == 4 && point_count3 == 8,
                 "CPE4 与 C3D8 积分点数量应符合积分规则");
        max_difference = 0.0;
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(points2[0].strain[i]));
            scale = fmax(scale, fabs(points2[0].stress[i]));
        }
        for (i = 0; i < point_count2; ++i) {
            for (j = 0; j < 6; ++j) {
                max_difference = fmax(
                    max_difference,
                    fabs(points2[i].strain[j] - points2[0].strain[j]));
                max_difference = fmax(
                    max_difference,
                    fabs(points2[i].stress[j] - points2[0].stress[j]));
            }
        }
        for (i = 0; i < point_count3; ++i) {
            for (j = 0; j < 6; ++j) {
                max_difference = fmax(
                    max_difference,
                    fabs(points3[i].strain[j] - points2[0].strain[j]));
                max_difference = fmax(
                    max_difference,
                    fabs(points3[i].stress[j] - points2[0].stress[j]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-8 * scale,
                 "二维与三维同构变形的应变和 Cauchy 应力应一致");
        max_difference = 0.0;
        scale = 0.0;
        for (node = 0; node < 4; ++node) {
            for (i = 0; i < 2; ++i) {
                double combined = f3[node * 3 + i] +
                                  f3[(node + 4) * 3 + i];

                scale = fmax(scale, fabs(f2[node * 2 + i]));
                max_difference = fmax(
                    max_difference,
                    fabs(combined - f2[node * 2 + i]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-7 * fmax(1.0, scale),
                 "二维平面应变节点力应与三维同构路径叠加结果一致");
        max_difference = 0.0;
        scale = 0.0;
        for (i = 0; i < 8; ++i) {
            int node_i = i / 2;
            int direction_i = i % 2;
            int dof_i0 = node_i * 3 + direction_i;
            int dof_i1 = (node_i + 4) * 3 + direction_i;

            for (j = 0; j < 8; ++j) {
                int node_j = j / 2;
                int direction_j = j % 2;
                int dof_j0 = node_j * 3 + direction_j;
                int dof_j1 = (node_j + 4) * 3 + direction_j;
                double candidate =
                    k3[(size_t)dof_i0 * 24 + (size_t)dof_j0] +
                    k3[(size_t)dof_i0 * 24 + (size_t)dof_j1] +
                    k3[(size_t)dof_i1 * 24 + (size_t)dof_j0] +
                    k3[(size_t)dof_i1 * 24 + (size_t)dof_j1];

                scale = fmax(scale,
                             fabs(k2[(size_t)i * 8 + (size_t)j]));
                max_difference = fmax(
                    max_difference,
                    fabs(candidate -
                         k2[(size_t)i * 8 + (size_t)j]));
            }
        }
        NL_CHECK(max_difference <= 1.0e-7 * fmax(1.0, scale),
                 "二维平面应变切线应与三维同构路径子块一致");
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                deformation[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        deformation[0][0] = f11;
        deformation[0][1] = f12;
        deformation[1][0] = f21;
        deformation[1][1] = f22;
        status = ccx_neo_hooke_stress_tangent(cache2.material, deformation,
                                              reference_stress,
                                              reference_tangent, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                h[i][j] = deformation[i][j] - ((i == j) ? 1.0 : 0.0);
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                dc[i][j] = 0.0;
                for (k = 0; k < 3; ++k) {
                    dc[i][j] += h[k][i] * deformation[k][j] +
                                deformation[k][i] * h[k][j];
                }
            }
        }
        de[0] = 0.5 * dc[0][0];
        de[1] = 0.5 * dc[1][1];
        de[2] = 0.5 * dc[2][2];
        de[3] = dc[0][1];
        de[4] = dc[0][2];
        de[5] = dc[1][2];
        for (i = 0; i < 8; ++i) {
            f_dot_u += f2[i] * u2[i];
        }
        for (i = 0; i < 6; ++i) {
            energy_derivative += reference_stress[i] * de[i];
        }
        NL_CHECK(fabs(f_dot_u - energy_derivative) <=
                     1.0e-7 * fmax(1.0, fabs(energy_derivative)),
                 "二维超弹性内力虚功 f·u 应等于材料应力能量导数");
        free(cache2.local_stiffness);
        free(cache3.local_stiffness);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);
        ccx_analysis_spec_free(&spec3);
        ccx_model_free(&model3);
    }
}

/*
 * 测试平面应变 CPE4 块体 Neo-Hooke 超弹性大变形解析解：双轴规定位移、
 * 单轴横向自由伸缩和简单剪切三种工况，检查 Green-Lagrange 应变、
 * Cauchy 应力、反力虚功和自由方程残差；横向伸长由测试内独立解析公式求得。
 */
void test_2d_hyperelastic_plane_strain_analytical(void)
{
    const double c10 = 50.0;
    const double d1 = 0.001;
    char input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double scale;
    double lambda_x;
    double lambda_y;
    double lateral;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    int status;
    int i;

    lambda_x = 1.075;
    lambda_y = 0.95;
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_plane_biaxial.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_x;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_x * lambda_x - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-9 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应变超弹性双轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "平面应变超弹性双轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lambda_x * second_piola[0] * 2.0;
    NL_CHECK(fabs(sum_right - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴右边界反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴左右边界反力应平衡");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性双轴顶边反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变超弹性双轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    lambda_y = 1.1;
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_plane_uniaxial.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 1);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = 1.0;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (lateral - 1.0) * 2.0) < 1.0e-9,
             "平面应变超弹性单轴横向自由伸缩位移应与解析横向伸长一致");
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "平面应变超弹性单轴 Green-Lagrange 应变应与解析解一致");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "平面应变超弹性单轴 Cauchy 应力应与解析解一致");
    }
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应变超弹性单轴自由侧边 x 反力应为零");
    expected = lambda_y * second_piola[1] * 2.0;
    NL_CHECK(fabs(sum_top - expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变超弹性单轴顶边反力应与解析解一致");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变超弹性单轴自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        char shear_input[16384];
        size_t used = 0;
        const double gamma = 0.2;
        int node;
        int i;
        int j;

        append_format(shear_input, sizeof(shear_input), &used, "%s",
                      nl_2d_block_mesh_text);
        append_format(shear_input, sizeof(shear_input), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double ux = gamma * (double)j;

                node = j * 3 + i + 1;
                if (node == 5) {
                    continue;
                }
                append_format(shear_input, sizeof(shear_input), &used,
                              "%d,1,1,%.12f\n%d,2,2,0.\n", node, ux, node);
            }
        }
        append_format(shear_input, sizeof(shear_input), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        status = run_nl_case("nl_2d_hyper_plane_shear.inp", shear_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = 1.0;
        deformation[0][1] = gamma;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0]) < 1.0e-10 &&
                     fabs(result.element_strain[1] -
                          0.5 * gamma * gamma) < 1.0e-10 &&
                     fabs(result.element_strain[2]) < 1.0e-12 &&
                     fabs(result.element_strain[3] - gamma) < 1.0e-10 &&
                     fabs(result.element_strain[4]) < 1.0e-12 &&
                     fabs(result.element_strain[5]) < 1.0e-12,
                 "平面应变超弹性简单剪切 Green-Lagrange 应变应与解析解一致");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-7 * scale,
                     "平面应变超弹性简单剪切 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "平面应变超弹性简单剪切残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试平面应力 CPS4 块体 Neo-Hooke 超弹性单轴有限变形：对多个轴向伸长
 * 求解满足 Szz=0 的厚度伸长，检查 λz、Ezz、厚度收缩、Cauchy 应力
 * σzz=0、侧向自由位移和反力平衡；参考解由测试内独立解析公式二分求得。
 */
void test_2d_hyperelastic_plane_stress_analytical(void)
{
    static const double stretches[3] = {0.9, 1.1, 1.3};
    const double c10 = 50.0;
    const double d1 = 0.001;
    char input[8192];
    char name[128];
    const int right_nodes[3] = {3, 6, 9};
    const int top_nodes[3] = {7, 8, 9};
    int level;

    for (level = 0; level < 3; ++level) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double lambda_y = stretches[level];
        double lateral;
        double deformation[3][3];
        double second_piola[6];
        double cauchy[6];
        double sum_right;
        double sum_top;
        double expected;
        double scale;
        int i;
        int status;

        snprintf(input, sizeof(input),
                 "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                 "50.,0.001\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
                 "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                 "*BOUNDARY\nTOP,2,2,%.17g\n"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_block_mesh_text, (lambda_y - 1.0) * 2.0);
        snprintf(name, sizeof(name),
                 "nl_2d_hyper_plane_stress_%d.inp", level);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        lateral = nl_test_neohooke_lateral_stretch(c10, d1, lambda_y, 0);
        memset(deformation, 0, sizeof(deformation));
        deformation[0][0] = lateral;
        deformation[1][1] = lambda_y;
        deformation[2][2] = lateral;
        nl_test_neohooke_reference(c10, d1,
                                   (const double (*)[3])deformation,
                                   second_piola, cauchy);
        NL_CHECK(fabs(result.element_strain[0] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[1] -
                          0.5 * (lambda_y * lambda_y - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[2] -
                          0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                     fabs(result.element_strain[3]) < 1.0e-9,
                 "平面应力超弹性单轴 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
        scale = 1.0;
        for (i = 0; i < 6; ++i) {
            scale = fmax(scale, fabs(cauchy[i]));
        }
        for (i = 0; i < 6; ++i) {
            NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                         1.0e-6 * scale,
                     "平面应力超弹性 Cauchy 应力应与解析解一致");
        }
        NL_CHECK(fabs(result.element_stress[2]) <= 1.0e-6 * scale,
                 "平面应力超弹性 Cauchy σzz 应约为零");
        NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                      (lateral - 1.0) * 2.0) < 1.0e-8,
                 "平面应力超弹性单轴横向厚度收缩位移应与解析 λz 一致");
        NL_CHECK(fabs(1.0 + 2.0 * result.element_strain[2] -
                      lateral * lateral) < 1.0e-9 &&
                     lateral > 0.0,
                 "平面应力超弹性厚度伸长应满足 λz=sqrt(1+2*Ezz)");
        sum_right = 0.0;
        sum_top = 0.0;
        for (i = 0; i < 3; ++i) {
            sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
            sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
        }
        NL_CHECK(fabs(sum_right) < 1.0e-7,
                 "平面应力超弹性单轴侧边自由反力应为零");
        expected = lambda_y * second_piola[1] * 2.0;
        NL_CHECK(fabs(sum_top - expected) <
                     1.0e-7 * fmax(1.0, fabs(expected)),
                 "平面应力超弹性单轴顶边反力应与解析解一致");
        NL_CHECK(result.max_free_residual < 1.0e-8,
                 "平面应力超弹性单轴自由方程残差应收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试轴对称 CAX4 均质大变形 Neo-Hooke 超弹性解析解：u_r=a*r、u_z=b*z
 * 对应 F=diag(λr,λ轴向,λθ=λr)，检查 Green-Lagrange 应变、Cauchy 应力
 * （含环向分量）和径向/轴向反力虚功恒等式，参考应力由独立解析公式计算。
 */
void test_2d_hyperelastic_axisymmetric_analytical(void)
{
    static const char *const homogeneous_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.1\n2,1,1,0.15\n3,1,1,0.2\n4,1,1,0.1\n"
        "6,1,1,0.2\n7,1,1,0.1\n8,1,1,0.15\n9,1,1,0.2\n"
        "1,2,2,0.\n2,2,2,0.\n3,2,2,0.\n4,2,2,0.025\n"
        "6,2,2,0.025\n7,2,2,0.05\n8,2,2,0.05\n9,2,2,0.05\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    const double c10 = 50.0;
    const double d1 = 0.001;
    const double lambda_r = 1.1;
    const double lambda_axial = 1.05;
    const double volume0 = 3.0 * pi;
    const double node_radius[9] = {1.0, 1.5, 2.0, 1.0, 1.5, 2.0,
                                   1.0, 1.5, 2.0};
    const double node_z[9] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                              1.0, 1.0, 1.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    double radial_sum = 0.0;
    double axial_sum = 0.0;
    double expected_radial;
    double expected_axial;
    double scale;
    int status;
    int i;

    status = run_nl_case("nl_2d_hyper_axisym_homogeneous.inp",
                         homogeneous_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lambda_r;
    deformation[1][1] = lambda_axial;
    deformation[2][2] = lambda_r;
    nl_test_neohooke_reference(c10, d1,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lambda_r * lambda_r - 1.0)) < 1.0e-10 &&
                 fabs(result.element_strain[1] -
                      0.5 * (lambda_axial * lambda_axial - 1.0)) <
                     1.0e-10 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lambda_r * lambda_r - 1.0)) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "轴对称超弹性均匀变形应变应含径向、轴向和环向分量");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-7 * scale,
                 "轴对称超弹性 Cauchy 应力应与解析解一致");
    }
    for (i = 0; i < 9; ++i) {
        radial_sum += result.reactions[i * 3 + 0] * node_radius[i];
        axial_sum += result.reactions[i * 3 + 1] * node_z[i];
    }
    expected_radial =
        lambda_r * (second_piola[0] + second_piola[2]) * volume0;
    NL_CHECK(fabs(radial_sum - expected_radial) <
                 1.0e-7 * fmax(1.0, fabs(expected_radial)),
             "轴对称超弹性径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
    expected_axial = lambda_axial * second_piola[1] * volume0;
    NL_CHECK(fabs(axial_sum - expected_axial) <
                 1.0e-7 * fmax(1.0, fabs(expected_axial)),
             "轴对称超弹性轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "轴对称超弹性均匀大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应变 CPE4 与平面应力 CPS4 块体在 Neo-Hooke 超弹性下的有限刚体
 * 转动客观性：绕原点转动 0.5 弧度并约束除中心节点外的全部节点，检查位移
 * 等于 (R-I)X、Green-Lagrange 应变、Cauchy 应力和反力均为零。
 */
void test_2d_hyperelastic_objectivity(void)
{
    const double angle = 0.5;
    const double cosine = cos(angle);
    const double sine = sin(angle);
    const char *meshes[2] = {
        nl_2d_block_mesh_text, nl_2d_cps_block_mesh_text
    };
    const char *names[2] = {"CPE4", "CPS4"};
    char text[16384];
    char name[128];
    int mesh_index;

    for (mesh_index = 0; mesh_index < 2; ++mesh_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        size_t used = 0;
        double max_displacement_error = 0.0;
        int node;
        int i;
        int j;
        int status;

        append_format(text, sizeof(text), &used, "%s", meshes[mesh_index]);
        append_format(text, sizeof(text), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double ux =
                    (cosine - 1.0) * node_x - sine * node_y;
                double uy =
                    sine * node_x + (cosine - 1.0) * node_y;

                node = j * 3 + i + 1;
                if (node == 5) {
                    continue;
                }
                append_format(text, sizeof(text), &used,
                              "%d,1,1,%.12f\n%d,2,2,%.12f\n", node, ux,
                              node, uy);
            }
        }
        append_format(text, sizeof(text), &used,
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n");
        snprintf(name, sizeof(name), "nl_2d_hyper_rotation_%s.inp",
                 names[mesh_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double expected_x =
                    (cosine - 1.0) * node_x - sine * node_y;
                double expected_y =
                    sine * node_x + (cosine - 1.0) * node_y;
                double error_x;
                double error_y;

                node = j * 3 + i + 1;
                error_x = fabs(result.displacements[(node - 1) * 3 + 0] -
                               expected_x);
                error_y = fabs(result.displacements[(node - 1) * 3 + 1] -
                               expected_y);
                max_displacement_error =
                    fmax(max_displacement_error, fmax(error_x, error_y));
            }
        }
        NL_CHECK(max_displacement_error < 1.0e-10,
                 "超弹性有限刚体转动下节点位移应等于 (R-I)X");
        NL_CHECK(array_max_abs_value(
                     result.element_strain,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-10,
                 "超弹性有限刚体转动下 Green-Lagrange 应变应为零");
        NL_CHECK(array_max_abs_value(
                     result.element_stress,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-6 &&
                     array_max_abs_value(
                         result.reactions, (size_t)model.node_count * 3) <
                         1.0e-6,
                 "超弹性有限刚体转动下应力和反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维超弹性切线对称、中心差分一致和能量共轭：平面应变 CPE4、
 * 平面应力 CPS4 和轴对称 CAX4 均取均质有限变形，分别覆盖 Neo-Hooke
 * 及 Ogden N=3 材料。
 */
void test_2d_hyperelastic_tangent_energy(void)
{
    const double plane_deformation[3][3] = {
        {1.12, 0.06, 0.0}, {-0.02, 0.97, 0.0}, {0.0, 0.0, 1.0}
    };
    const double axisym_deformation[3][3] = {
        {1.1, 0.0, 0.0}, {0.0, 1.05, 0.0}, {0.0, 0.0, 1.1}
    };
    const double pi = 3.14159265358979323846;
    const char *neo = nl_hyperelastic_material_texts[0];
    const char *ogden3 = nl_hyperelastic_material_texts[6];

    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cpe4.inp", nl_2d_meshes[1], "1.\n", neo, 0, 0,
        1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cps4.inp", nl_2d_cps_meshes[1], "1.\n", neo, 1,
        0, 1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_cax4.inp", nl_2d_meshes[5], "", neo, 0, 1,
        3.0 * pi, axisym_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_ogden_cpe4.inp", nl_2d_meshes[1], "1.\n", ogden3,
        0, 0, 1.0, plane_deformation);
    check_2d_hyperelastic_tangent_energy(
        "nl_2d_hyper_tan_ogden_cps4.inp", nl_2d_cps_meshes[1], "1.\n",
        ogden3, 1, 0, 1.0, plane_deformation);
}

