#include "test_nlgeom_common.h"

/*
 * 测试八种二维完全积分实体在 *STEP,NLGEOM 下的正例及小载荷线性一致性。
 * 对 CPE3/CPE4/CPE6/CPE8 和 CAX3/CAX4/CAX6/CAX8 单单元施加小幅集中力，
 * 比较几何非线性与线性静力位移、反力、积分点应力和 Green-Lagrange 应变
 * 在小载荷下的一致性。
 */
void test_2d_nlgeom_element_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char name[128];
    int i;

    for (i = 0; i < 8; ++i) {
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

        snprintf(linear_text, sizeof(linear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(nonlinear_text, sizeof(nonlinear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(name, sizeof(name), "nl_2d_type_%s_linear.inp",
                 nl_2d_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(name, sizeof(name), "nl_2d_type_%s_nlgeom.inp",
                 nl_2d_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "二维完全积分单元应分别走非线性与线性静力路径");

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
                 "小载荷下二维几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下二维几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试四种平面应力完全积分实体在 *STEP,NLGEOM 下的正例及小载荷线性一致性。
 * 对 CPS3/CPS4/CPS6/CPS8 单单元施加小幅集中力，比较几何非线性与线性静力
 * 位移、反力、积分点应力和 Green-Lagrange 应变在小载荷下的一致性。
 */
void test_2d_nlgeom_plane_stress_types(void)
{
    char linear_text[8192];
    char nonlinear_text[8192];
    char name[128];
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

        snprintf(linear_text, sizeof(linear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(nonlinear_text, sizeof(nonlinear_text),
                 "%s"
                 "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                 "*BOUNDARY\n%s"
                 "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CLOAD\n%s"
                 "*NODE PRINT,NSET=NALL\nU,RF\n"
                 "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                 nl_2d_cps_meshes[i], nl_2d_sections[i],
                 nl_2d_boundaries[i], nl_2d_loads[i]);
        snprintf(name, sizeof(name), "nl_2d_cps_type_%s_linear.inp",
                 nl_2d_cps_type_names[i]);
        status = run_nl_case(name, linear_text, &linear_model, &linear_spec,
                             &linear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        snprintf(name, sizeof(name), "nl_2d_cps_type_%s_nlgeom.inp",
                 nl_2d_cps_type_names[i]);
        status = run_nl_case(name, nonlinear_text, &nonlinear_model,
                             &nonlinear_spec, &nonlinear_result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(nonlinear_result.is_nonlinear == 1 &&
                     linear_result.is_nonlinear == 0,
                 "平面应力完全积分单元应分别走非线性与线性静力路径");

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
                 "小载荷下平面应力几何非线性位移应与线性静力一致");
        scale = fmax(array_max_abs_value(linear_result.reactions, dof_count),
                     1.0e-12);
        difference = array_max_abs_difference(
            linear_result.reactions, nonlinear_result.reactions, dof_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性反力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_stress, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_stress, nonlinear_result.element_stress,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性应力应与线性静力一致");
        scale = fmax(
            array_max_abs_value(linear_result.element_strain, stress_count),
            1.0e-12);
        difference = array_max_abs_difference(
            linear_result.element_strain, nonlinear_result.element_strain,
            stress_count);
        NL_CHECK(difference <= 1.0e-3 * scale + 1.0e-12,
                 "小载荷下平面应力几何非线性应变应与线性静力一致");

        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);
        ccx_static_result_free(&nonlinear_result);
        ccx_analysis_spec_free(&nonlinear_spec);
        ccx_model_free(&nonlinear_model);
    }
}

/*
 * 测试二维几何非线性的组合限制：二维几何非线性与塑性/蠕变/超弹性/温度/
 * 接触/绑定组合均应明确报错，其中材料、温度和接触组合同时覆盖平面应变、
 * 平面应力与二维减缩单元。
 */
void test_2d_nlgeom_rejections(void)
{
    static const char *const plastic_material =
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n";
    static const char *const creep_material =
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n";
    static const char *const hyper_temp_material =
        "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n*EXPANSION\n1.e-5\n";
    static const char *const elastic_material =
        "*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n";
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const contact_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    /* 二维减缩单元几何非线性与塑性、蠕变及温度组合应明确拒绝。 */
    {
        const char *material_texts[2] = {
            plastic_material, creep_material
        };
        const char *material_tokens[2] = {
            "塑性或蠕变", "塑性或蠕变"
        };
        for (i = 0; i < 4; ++i) {
            int material_index;

            for (material_index = 0; material_index < 2; ++material_index) {
                snprintf(text, sizeof(text),
                         "%s*MATERIAL,NAME=M\n%s"
                         "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                         "*BOUNDARY\n%s"
                         "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s*END STEP\n",
                         nl_2d_reduced_meshes[i],
                         material_texts[material_index],
                         nl_2d_reduced_sections[i],
                         nl_2d_reduced_boundaries[i],
                         nl_2d_reduced_loads[i]);
                snprintf(name, sizeof(name),
                         "nl_2d_reject_red_%s_mat%d.inp",
                         nl_2d_reduced_type_names[i], material_index);
                status = run_nl_case(name, text, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message,
                                    material_tokens[material_index]) != NULL,
                         "二维减缩单元几何非线性与材料非线性组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                     "*EXPANSION\n1.e-5\n"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s"
                     "*TEMPERATURE\nNALL,100.\n*END STEP\n",
                     nl_2d_reduced_meshes[i], nl_2d_reduced_sections[i],
                     nl_2d_reduced_boundaries[i],
                     nl_2d_reduced_loads[i]);
            snprintf(name, sizeof(name), "nl_2d_reject_red_%s_temp.inp",
                     nl_2d_reduced_type_names[i]);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "温度载荷") != NULL,
                     "二维减缩单元几何非线性与温度载荷组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* 二维几何非线性与塑性、蠕变、超弹性温度及接触/绑定组合应拒绝。 */
    {
        const char *material_texts[4] = {
            plastic_material, creep_material, hyper_temp_material,
            elastic_material
        };
        const char *mesh_texts[4] = {
            nl_2d_meshes[1], nl_2d_meshes[5], nl_2d_meshes[1],
            nl_2d_meshes[1]
        };
        const char *boundary_texts[4] = {
            nl_2d_boundaries[1], nl_2d_boundaries[5],
            nl_2d_boundaries[1], nl_2d_boundaries[1]
        };
        const char *load_texts[4] = {
            nl_2d_loads[1], nl_2d_loads[5], nl_2d_loads[1],
            nl_2d_loads[1]
        };
        const char *extras[4] = {
            "", "", "*TEMPERATURE\nNALL,100.\n",
            "*TEMPERATURE\nNALL,100.\n"
        };
        const char *tokens[4] = {
            "塑性或蠕变", "塑性或蠕变", "温度载荷", "温度载荷"
        };
        for (i = 0; i < 4; ++i) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s%s*END STEP\n",
                     mesh_texts[i], material_texts[i],
                     (i == 1) ? "" : "1.\n", boundary_texts[i],
                     load_texts[i], extras[i]);
            snprintf(name, sizeof(name), "nl_2d_reject_material_%d.inp", i);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[i]) != NULL,
                     "二维几何非线性与材料/温度组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        const char *material_texts[4] = {
            plastic_material, creep_material, hyper_temp_material,
            elastic_material
        };
        const char *extras[4] = {
            "", "", "*TEMPERATURE\nNALL,100.\n",
            "*TEMPERATURE\nNALL,100.\n"
        };
        const char *tokens[4] = {
            "塑性或蠕变", "塑性或蠕变", "温度载荷", "温度载荷"
        };

        /* 平面应力 CPS4 与塑性、蠕变、超弹性、温度组合也应拒绝。 */
        for (i = 0; i < 4; ++i) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                     "*BOUNDARY\n%s"
                     "*STEP,NLGEOM\n*STATIC\n*CLOAD\n%s%s*END STEP\n",
                     nl_2d_cps_meshes[1], material_texts[i],
                     nl_2d_boundaries[1], nl_2d_loads[1], extras[i]);
            snprintf(name, sizeof(name),
                     "nl_2d_reject_plane_material_%d.inp", i);
            status = run_nl_case(name, text, &model, &spec, &result, &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[i]) != NULL,
                     "平面应力几何非线性与材料/温度组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const element_types[4] = {
            "CPE4", "CPS4", "CPE4R", "CPS4R"
        };
        const char *templates[2] = {tie_input, contact_input};
        char input[8192];
        int template_index;
        int type_index;

        for (template_index = 0; template_index < 2; ++template_index) {
            for (type_index = 0; type_index < 4; ++type_index) {
                if (!replace_substring_copy(
                        input, sizeof(input), templates[template_index],
                        "CPE4", element_types[type_index])) {
                    NL_CHECK(0, "二维接触拒绝输入类型替换失败");
                    continue;
                }
                snprintf(name, sizeof(name),
                         "nl_2d_reject_contact_%d_%d.inp", template_index,
                         type_index);
                status = run_nl_case(name, input, &model, &spec, &result,
                                     &error);
                NL_CHECK(status != CCX_OK &&
                             strstr(error.message, "接触或绑定") != NULL,
                         "二维几何非线性（含平面应力和减缩单元）与接触/绑定"
                         "组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试平面应变 CPE4 均质大变形 StVK 解析解：双轴规定位移和单轴横向自由
 * 伸缩两种工况，检查 Green-Lagrange 应变、第二 Piola-Kirchhoff 应力转换的
 * Cauchy 应力、反力以及小载荷/大变形一致性。
 */
void test_2d_nlgeom_plane_strain_analytical(void)
{
    static const char *const biaxial_input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "7,0,2\n8,1,2\n9,2,2\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*NSET,NSET=LEFT\n1,4,7\n*NSET,NSET=RIGHT\n3,6,9\n"
        "*NSET,NSET=BOT\n1,2,3\n*NSET,NSET=TOP\n7,8,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    static const char *const uniaxial_input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "7,0,2\n8,1,2\n9,2,2\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*NSET,NSET=LEFT\n1,4,7\n*NSET,NSET=RIGHT\n3,6,9\n"
        "*NSET,NSET=BOT\n1,2,3\n*NSET,NSET=TOP\n7,8,9\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*BOUNDARY\nTOP,2,2,0.2\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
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
    double uniaxial_lx;
    double uniaxial_exx;
    double uniaxial_syy;
    double uniaxial_szz;
    double uniaxial_jacobian;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_right;
    double sum_left;
    double sum_top;
    double expected;
    double tolerance;
    int status;
    int i;

    status = run_nl_case("nl_2d_plane_biaxial.inp", biaxial_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2]) < 1.0e-12 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应变双轴变形 Green-Lagrange 应变应与解析解一致");
    tolerance = 1.0e-8;
    NL_CHECK(fabs(result.element_stress[0] -
                      lx * lx * sxx / jacobian) <
                     tolerance * fmax(1.0, fabs(lx * lx * sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     tolerance * fmax(1.0, fabs(ly * ly * syy / jacobian)) &&
                 fabs(result.element_stress[2] - szz / jacobian) <
                     tolerance * fmax(1.0, fabs(szz / jacobian)) &&
                 fabs(result.element_stress[3]) < 1.0e-8,
             "平面应变 Cauchy 应力应与 F*S*F^T/J 解析变换一致");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变右边界 x 反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变左边界 x 反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变顶边 y 反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    uniaxial_exx = -(poisson / (1.0 - poisson)) * 0.105;
    uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    uniaxial_syy = d12 * uniaxial_exx + d11 * 0.105;
    uniaxial_szz = d12 * (uniaxial_exx + 0.105);
    uniaxial_jacobian = uniaxial_lx * 1.1;
    status = run_nl_case("nl_2d_plane_uniaxial.inp", uniaxial_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-8,
             "平面应变单轴横向自由伸缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-9 &&
                 fabs(result.element_strain[2]) < 1.0e-12,
             "平面应变单轴 Green-Lagrange 应变应与解析解一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-7 &&
                 fabs(result.element_stress[1] -
                      1.1 * 1.1 * uniaxial_syy / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2] -
                      uniaxial_szz / uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_szz / uniaxial_jacobian)),
             "平面应变单轴 Sxx=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应变单轴自由侧边 x 反力应为零");
    expected = 1.1 * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应变单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 均质大变形 StVK 解析解：双轴规定位移和单轴横向自由
 * 伸缩两种工况，检查面外条件 Szz=0 确定的 Ezz 与厚度伸长、面内
 * Green-Lagrange 应变、Cauchy 应力、反力平衡以及自由方程残差。
 */
void test_2d_nlgeom_plane_stress_analytical(void)
{
    char biaxial_input[8192];
    char uniaxial_input[8192];
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double ezz = -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double lz = sqrt(1.0 + 2.0 * ezz);
    const double sxx = lambda * (exx + eyy + ezz) + 2.0 * shear * exx;
    const double syy = lambda * (exx + eyy + ezz) + 2.0 * shear * eyy;
    const double szz = lambda * (exx + eyy + ezz) + 2.0 * shear * ezz;
    const double jacobian = lx * ly * lz;
    double uniaxial_eyy = 0.105;
    double uniaxial_exx = -poisson * uniaxial_eyy;
    double uniaxial_ezz = uniaxial_exx;
    double uniaxial_lx = sqrt(1.0 + 2.0 * uniaxial_exx);
    double uniaxial_ly = sqrt(1.0 + 2.0 * uniaxial_eyy);
    double uniaxial_lz = sqrt(1.0 + 2.0 * uniaxial_ezz);
    double uniaxial_syy = young * uniaxial_eyy;
    double uniaxial_jacobian =
        uniaxial_lx * uniaxial_ly * uniaxial_lz;
    const int right_nodes[3] = {3, 6, 9};
    const int left_nodes[3] = {1, 4, 7};
    const int top_nodes[3] = {7, 8, 9};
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

    snprintf(biaxial_input, sizeof(biaxial_input),
             "%s"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_plane_stress_biaxial.inp", biaxial_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.element_strain[0] - exx) < 1.0e-10 &&
                 fabs(result.element_strain[1] - eyy) < 1.0e-10 &&
                 fabs(result.element_strain[2] - ezz) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "平面应力双轴变形 Green-Lagrange 应变应含 Szz=0 确定的 Ezz");
    NL_CHECK(fabs(result.element_stress[0] - lx * lx * sxx / jacobian) <
                     1.0e-8 * fmax(1.0, fabs(lx * lx * sxx / jacobian)) &&
                 fabs(result.element_stress[1] -
                      ly * ly * syy / jacobian) <
                     1.0e-8 * fmax(1.0, fabs(ly * ly * syy / jacobian)) &&
                 fabs(result.element_stress[2] -
                      lz * lz * szz / jacobian) < 1.0e-8 &&
                 fabs(result.element_stress[3]) < 1.0e-8,
             "平面应力 Cauchy 应力应满足 F*S*F^T/J 且 σzz 近似为零");
    NL_CHECK(fabs(1.0 + 2.0 * ezz - lz * lz) < 1.0e-14 &&
                 lz > 0.0,
             "平面应力厚度伸长应满足 λz=sqrt(1+2*Ezz)");
    sum_right = 0.0;
    sum_left = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_left += result.reactions[(left_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    expected = lx * sxx * 2.0;
    NL_CHECK(fabs(sum_right - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力右边界 x 反力应等于 λx*Sxx*H*t");
    NL_CHECK(fabs(sum_left + expected) <
                 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力左边界 x 反力应与右边界平衡");
    expected = ly * syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力顶边 y 反力应等于 λy*Syy*W*t");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应力双轴大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(uniaxial_input, sizeof(uniaxial_input),
             "%s"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_plane_stress_uniaxial.inp", uniaxial_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 0] -
                  (uniaxial_lx - 1.0) * 2.0) < 1.0e-8,
             "平面应力单轴横向自由收缩位移应与解析 λx 一致");
    NL_CHECK(fabs(result.element_strain[0] - uniaxial_exx) < 1.0e-9 &&
                 fabs(result.element_strain[1] - uniaxial_eyy) <
                     1.0e-9 &&
                 fabs(result.element_strain[2] - uniaxial_ezz) <
                     1.0e-9 &&
                 fabs(result.element_strain[3]) < 1.0e-10,
             "平面应力单轴 Ezz=Exx=-ν*Eyy 的 Green-Lagrange 应变应一致");
    NL_CHECK(fabs(result.element_stress[0]) < 1.0e-6 &&
                 fabs(result.element_stress[1] -
                      uniaxial_ly * uniaxial_ly * uniaxial_syy /
                          uniaxial_jacobian) <
                     1.0e-7 *
                         fmax(1.0, fabs(uniaxial_syy / uniaxial_jacobian)) &&
                 fabs(result.element_stress[2]) < 1.0e-6,
             "平面应力单轴 Sxx=Szz=0 与 Cauchy 应力应满足解析变换");
    sum_right = 0.0;
    sum_top = 0.0;
    for (i = 0; i < 3; ++i) {
        sum_right += result.reactions[(right_nodes[i] - 1) * 3 + 0];
        sum_top += result.reactions[(top_nodes[i] - 1) * 3 + 1];
    }
    NL_CHECK(fabs(sum_right) < 1.0e-7,
             "平面应力单轴自由侧边 x 反力应为零");
    expected = uniaxial_ly * uniaxial_syy * 2.0;
    NL_CHECK(fabs(sum_top - expected) < 1.0e-7 * fmax(1.0, fabs(expected)),
             "平面应力单轴顶边反力应等于 λy*Syy*W*t");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称 CAX4 均质大变形 StVK 解析解：u_r=a*r、u_z=b*z 时
 * λr=λθ=1+a、λz=1+b，检查 Green-Lagrange 应变、Cauchy 应力以及
 * 径向/轴向反力虚功恒等式，并验证均匀轴向刚体平移零应力。
 */
void test_2d_nlgeom_axisymmetric_analytical(void)
{
    static const char *const homogeneous_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.1\n2,1,1,0.15\n3,1,1,0.2\n4,1,1,0.1\n"
        "6,1,1,0.2\n7,1,1,0.1\n8,1,1,0.15\n9,1,1,0.2\n"
        "1,2,2,0.\n2,2,2,0.\n3,2,2,0.\n4,2,2,0.025\n"
        "6,2,2,0.025\n7,2,2,0.05\n8,2,2,0.05\n9,2,2,0.05\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    static const char *const translation_input =
        "*NODE,NSET=NALL\n"
        "1,1,0\n2,1.5,0\n3,2,0\n"
        "4,1,0.5\n5,1.5,0.5\n6,2,0.5\n"
        "7,1,1\n8,1.5,1\n9,2,1\n"
        "*ELEMENT,TYPE=CAX4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1,0.\n2,1,1,0.\n3,1,1,0.\n4,1,1,0.\n"
        "6,1,1,0.\n7,1,1,0.\n8,1,1,0.\n9,1,1,0.\n"
        "1,2,2,0.3\n2,2,2,0.3\n3,2,2,0.3\n4,2,2,0.3\n"
        "6,2,2,0.3\n7,2,2,0.3\n8,2,2,0.3\n9,2,2,0.3\n"
        "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT,ELSET=E\nS,E\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double d11 = lambda + 2.0 * shear;
    const double d12 = lambda;
    const double lr = 1.1;
    const double lz = 1.05;
    const double err = 0.5 * (lr * lr - 1.0);
    const double ezz = 0.5 * (lz * lz - 1.0);
    const double srr = d11 * err + d12 * ezz + d12 * err;
    const double saz = d12 * err + d11 * ezz + d12 * err;
    const double sth = d12 * err + d12 * ezz + d11 * err;
    const double jacobian = lr * lr * lz;
    const double volume0 = 3.0 * pi;
    const double expected_radial = lr * (srr + sth) * volume0;
    const double expected_axial = lz * saz * volume0;
    const double node_radius[9] = {1.0, 1.5, 2.0, 1.0, 1.5, 2.0,
                                   1.0, 1.5, 2.0};
    const double node_z[9] = {0.0, 0.0, 0.0, 0.5, 0.5, 0.5,
                              1.0, 1.0, 1.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double radial_sum = 0.0;
    double axial_sum = 0.0;
    int status;
    int i;

    status = run_nl_case("nl_2d_axisym_homogeneous.inp", homogeneous_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(5 - 1) * 3 + 0] - 0.15) < 1.0e-10 &&
                 fabs(result.displacements[(5 - 1) * 3 + 1] - 0.025) <
                     1.0e-10,
             "轴对称均匀变形自由内节点位移应与 u_r=a*r、u_z=b*z 一致");
    NL_CHECK(fabs(result.element_strain[0] - err) < 1.0e-10 &&
                 fabs(result.element_strain[1] - ezz) < 1.0e-10 &&
                 fabs(result.element_strain[2] - err) < 1.0e-10 &&
                 fabs(result.element_strain[3]) < 1.0e-10 &&
                 fabs(result.element_strain[4]) < 1.0e-12 &&
                 fabs(result.element_strain[5]) < 1.0e-12,
             "轴对称均匀变形应变应包含径向、轴向和环向 Green-Lagrange 分量");
    NL_CHECK(fabs(result.element_stress[0] -
                      lr * lr * srr / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(srr)) &&
                 fabs(result.element_stress[1] -
                      lz * lz * saz / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(saz)) &&
                 fabs(result.element_stress[2] -
                      lr * lr * sth / jacobian) <
                     1.0e-7 * fmax(1.0, fabs(sth)) &&
                 fabs(result.element_stress[3]) < 1.0e-7,
             "轴对称 Cauchy 应力应满足 F*S*F^T/J 并保留环向分量");
    for (i = 0; i < 9; ++i) {
        radial_sum += result.reactions[i * 3 + 0] * node_radius[i];
        axial_sum += result.reactions[i * 3 + 1] * node_z[i];
    }
    NL_CHECK(fabs(radial_sum - expected_radial) <
                 1.0e-7 * fmax(1.0, fabs(expected_radial)),
             "轴对称径向反力应满足 ΣR_r*r=λr(Srr+Sθθ)V0 虚功恒等式");
    NL_CHECK(fabs(axial_sum - expected_axial) <
                 1.0e-7 * fmax(1.0, fabs(expected_axial)),
             "轴对称轴向反力应满足 ΣR_z*z=λz*Szz*V0 虚功恒等式");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "轴对称均匀大变形自由方程残差应收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_2d_axisym_translation.inp", translation_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(5 - 1) * 3 + 0]) < 1.0e-12 &&
                 fabs(result.displacements[(5 - 1) * 3 + 1] - 0.3) <
                     1.0e-12,
             "轴对称均匀轴向刚体平移时自由节点应随刚体平移");
    NL_CHECK(array_max_abs_value(result.element_stress,
                                 6 * result.element_ip_offset[model.element_count]) <
                 1.0e-6 &&
                 array_max_abs_value(result.reactions,
                                     (size_t)model.node_count * 3) < 1.0e-6,
             "轴对称均匀轴向刚体平移应产生零应变、零应力与零反力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性客观性：平面应变 CPE4 和平面应力 CPS4 块绕 z 轴
 * 有限刚体转动应产生零 Green-Lagrange 应变、零 Cauchy 应力与零反力。
 */
void test_2d_nlgeom_objectivity(void)
{
    const double angle = 0.5;
    const double cosine = cos(angle);
    const double sine = sin(angle);
    static const char *const element_types[4] = {
        "CPE4", "CPS4", "CPE4R", "CPS4R"
    };
    char text[16384];
    char name[128];
    size_t used;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_displacement_error;
    int type_index;
    int node;
    int i;
    int j;
    int status;

    for (type_index = 0; type_index < 4; ++type_index) {
        used = 0;
        max_displacement_error = 0.0;
        append_format(text, sizeof(text), &used, "*NODE,NSET=NALL\n");
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                node = j * 3 + i + 1;
                append_format(text, sizeof(text), &used, "%d,%d,%d\n", node,
                              i, j);
            }
        }
        append_format(text, sizeof(text), &used,
                      "*ELEMENT,TYPE=%s,ELSET=E\n"
                      "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n"
                      "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                      "*STEP,NLGEOM\n*STATIC,DIRECT\n1.,1.,1.e-6,1.\n"
                      "*BOUNDARY\n",
                      element_types[type_index]);
        for (j = 0; j < 3; ++j) {
            for (i = 0; i < 3; ++i) {
                double node_x = (double)i;
                double node_y = (double)j;
                double ux = (cosine - 1.0) * node_x - sine * node_y;
                double uy = sine * node_x + (cosine - 1.0) * node_y;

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
        snprintf(name, sizeof(name), "nl_2d_rotation_%s.inp",
                 element_types[type_index]);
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
                if (error_x > max_displacement_error) {
                    max_displacement_error = error_x;
                }
                if (error_y > max_displacement_error) {
                    max_displacement_error = error_y;
                }
            }
        }
        NL_CHECK(max_displacement_error < 1.0e-10,
                 "有限刚体转动下全部节点位移应等于 (R-I)X");
        NL_CHECK(array_max_abs_value(
                     result.element_strain,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-10,
                 "有限刚体转动下 Green-Lagrange 应变应为零");
        NL_CHECK(array_max_abs_value(
                     result.element_stress,
                     6 * result.element_ip_offset[model.element_count]) <
                     1.0e-6 &&
                     array_max_abs_value(
                         result.reactions, (size_t)model.node_count * 3) <
                         1.0e-6,
                 "有限刚体转动下应力和反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

