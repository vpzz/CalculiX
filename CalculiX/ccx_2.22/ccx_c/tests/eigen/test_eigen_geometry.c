#include "test_eigen_common.h"

/*
 * 检查 CAX4R 与 CAX8R 的单自由度轴向模态频率与单元刚度/质量一致性。
 * 矩形轴对称单元 r∈[1,2]、z∈[0,1] 全部径向约束、除节点 3 轴向自由度外
 * 其余轴向自由度全部固定，特征值应等于 K_ii/M_ii。
 */
void test_axisym_reduced_frequency(void)
{
    static const char *const cax4r_input =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4R,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "*BOUNDARY\n1,1,2\n2,1,2\n4,1,2\n3,1,1\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const cax8r_input =
        "*NODE\n"
        "1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,1.5,0,0\n6,2,0.5,0\n7,1.5,1,0\n8,1,0.5,0\n"
        "*ELEMENT,TYPE=CAX8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "*BOUNDARY\n1,1,2\n2,1,2\n4,1,2\n5,1,2\n6,1,2\n7,1,2\n"
        "8,1,2\n3,1,1\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const double quad_coords[8][3] = {
        {1.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 1.0, 0.0},
        {1.0, 1.0, 0.0}, {1.5, 0.0, 0.0}, {2.0, 0.5, 0.0},
        {1.5, 1.0, 0.0}, {1.0, 0.5, 0.0}
    };
    struct {
        const char *name;
        const char *input;
        CcxElementType type;
    } cases[2] = {
        {"eigen_cax4r.inp", cax4r_input, CCX_ELEMENT_CAX4R},
        {"eigen_cax8r.inp", cax8r_input, CCX_ELEMENT_CAX8R}
    };
    size_t case_index;

    for (case_index = 0; case_index < 2; ++case_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        CcxSolidGeometry geometry;
        CcxMaterial material;
        const CcxElementTypeInfo *info;
        double stiffness[16 * 16];
        double mass[16 * 16];
        double expected_eigenvalue;
        int dof_count;
        int index;
        int status;

        status = run_eigen_case(cases[case_index].name,
                                cases[case_index].input, &model, &spec,
                                &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count == 1,
                      "轴对称减缩单元单自由度模型应返回一个模态");
        info = ccx_element_type_info(cases[case_index].type);
        EIGEN_REQUIRE(info != NULL, "轴对称减缩单元类型信息缺失");
        ccx_error_init(&error);
        status = ccx_solid_geometry_init(
            cases[case_index].type, (const double (*)[3])quad_coords,
            info->node_count, 1.0, &geometry, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        memset(&material, 0, sizeof(material));
        snprintf(material.name, sizeof(material.name), "MAT");
        material.young = 1000.0;
        material.poisson = 0.3;
        material.elastic_defined = 1;
        material.density = 2.0;
        material.density_defined = 1;
        dof_count = info->node_count * 2;
        memset(stiffness, 0, sizeof(stiffness));
        memset(mass, 0, sizeof(mass));
        status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_solid_mass(&geometry, &material, mass, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        index = 2 * 2 + 1;
        expected_eigenvalue = stiffness[index * dof_count + index] /
                              mass[index * dof_count + index];
        EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_eigenvalue) <=
                        1.0e-8 * fabs(expected_eigenvalue),
                    "CAX4R/CAX8R 单自由度模态特征值应与 K_ii/M_ii 一致");
        EIGEN_CHECK(fabs(result.omegas[0] -
                         sqrt(expected_eigenvalue)) <=
                        1.0e-8 * sqrt(expected_eigenvalue),
                    "CAX4R/CAX8R 单自由度角频率应与 K_ii/M_ii 一致");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查壳节点厚度的模态一致性：均匀节点厚度与等厚截面一致，
 * 变厚度模态特征值等于直接装配刚度/质量矩阵的 Rayleigh 商。
 */
void test_nodal_thickness_eigen(void)
{
    static const char *const variable =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.2\n4,0.2\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const uniform_nodal =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.1\n4,0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const uniform_section =
        "*NODE\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,1,6\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double variable_value;
    double uniform_value;
    double section_value;
    double stiffness[24 * 24];
    double mass[24 * 24];
    double nodal_thickness[4];
    double coordinates[4][3];
    double vector[24];
    double quot_num = 0.0;
    double quot_den = 0.0;
    const CcxSection *section;
    const CcxElement *element;
    const CcxMaterial *material;
    CcxShellGeometry geometry;
    int status;
    int i;
    int j;

    status = run_eigen_case("eigen_shell_nodal_variable.inp", variable,
                            &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count >= 1, "变厚度壳应返回至少一阶模态");
    variable_value = result.eigenvalues[0];
    section = &model.sections[0];
    element = &model.elements[0];
    material = &model.materials[section->material_index];
    for (i = 0; i < 4; ++i) {
        ccx_int node_index = element->node_index[i];
        coordinates[i][0] = model.nodes[node_index].xyz[0];
        coordinates[i][1] = model.nodes[node_index].xyz[1];
        coordinates[i][2] = model.nodes[node_index].xyz[2];
    }
    status = ccx_model_element_nodal_thickness(&model, element,
                                               nodal_thickness, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_geometry_init_nodal(
        element->type, (const double (*)[3])coordinates, 4, section->area,
        nodal_thickness, &geometry, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    memset(stiffness, 0, sizeof(stiffness));
    memset(mass, 0, sizeof(mass));
    status = ccx_shell_stiffness(&geometry, material, stiffness, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_mass(&geometry, material, mass, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 4; ++i) {
        ccx_int node_index = element->node_index[i];
        for (j = 0; j < 6; ++j) {
            vector[i * 6 + j] = result.mode_shapes[node_index * 6 + j];
        }
    }
    for (i = 0; i < 24; ++i) {
        double k_product = 0.0;
        double m_product = 0.0;
        for (j = 0; j < 24; ++j) {
            k_product += stiffness[i * 24 + j] * vector[j];
            m_product += mass[i * 24 + j] * vector[j];
        }
        quot_num += vector[i] * k_product;
        quot_den += vector[i] * m_product;
    }
    EIGEN_CHECK(quot_den > 0.0 &&
                    fabs(quot_num / quot_den - variable_value) <=
                        1.0e-8 * fabs(variable_value),
                "变厚度壳模态特征值应与直接刚度/质量 Rayleigh 商一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_shell_nodal_uniform.inp", uniform_nodal,
                            &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count >= 1, "均匀节点厚度壳应返回模态");
    uniform_value = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_shell_section_uniform.inp",
                            uniform_section, &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count >= 1, "等厚截面壳应返回模态");
    section_value = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_CHECK(fabs(uniform_value - section_value) <=
                    1.0e-9 * fabs(section_value),
                "均匀节点厚度模态应与等厚截面一致");
    EIGEN_CHECK(fabs(variable_value - section_value) >
                    1.0e-4 * fabs(section_value),
                "变厚度壳模态应不同于名义厚度等厚壳");
}

/*
 * 检查壳截面偏移在模态与屈曲路径中的一致性：全固定左边界时偏移壳的
 * 广义特征值与零偏移壳一致，屈曲因子与零偏移壳一致且为正。
 */
void test_shell_offset_eigen(void)
{
    static const char *const frequency_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "5,2,0,0\n6,2,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n2,3,5,6,4\n"
        "*NSET,NSET=LEFT\n1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n0.1\n"
        "*BOUNDARY\nLEFT,1,6\n"
        "*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const buckle_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "5,2,0,0\n6,2,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n2,3,5,6,4\n"
        "*NSET,NSET=LEFT\n1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=%.17g\n0.1\n"
        "*BOUNDARY\nLEFT,1,6\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n5,1,-0.05\n6,1,-0.05\n"
        "*END STEP\n";
    double offsets[3] = {0.0, 0.3, -0.3};
    double baseline_modes[3] = {0.0, 0.0, 0.0};
    double baseline_buckle = 0.0;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        char text[8192];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text), frequency_format, offsets[i]);
        status = run_eigen_case("eigen_offset_shell.inp", text, &model, &spec,
                                &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 3,
                      "偏移壳频率分析应返回至少三阶模态");
        for (j = 0; j < 3; ++j) {
            if (i == 0) {
                baseline_modes[j] = result.eigenvalues[j];
            } else {
                EIGEN_CHECK(fabs(result.eigenvalues[j] -
                                 baseline_modes[j]) <=
                                1.0e-8 * fabs(baseline_modes[j]),
                            "偏移壳频率特征值应与零偏移一致");
            }
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&result);
        snprintf(text, sizeof(text), buckle_format, offsets[i]);
        status = parse_eigen_case("buckle_offset_shell.inp", text, &model,
                                  &spec, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_eigen(&model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 1 && result.is_buckling,
                      "偏移壳屈曲分析应返回屈曲模态");
        EIGEN_CHECK(isfinite(result.eigenvalues[0]) &&
                        result.eigenvalues[0] > 0.0,
                    "偏移壳屈曲因子应为正的有限数");
        if (i == 0) {
            baseline_buckle = result.eigenvalues[0];
        } else {
            EIGEN_CHECK(fabs(result.eigenvalues[0] - baseline_buckle) <=
                            1.0e-8 * fabs(baseline_buckle),
                        "偏移壳屈曲因子应与零偏移一致");
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查壳非零偏移与节点厚度组合在模态和屈曲路径中的一致性：
 * 均匀节点厚度偏移与阶段23等厚偏移频率/屈曲因子一致，变厚度偏移得到
 * 有限正频率/屈曲因子且不同于等厚结果。
 */
void test_shell_variable_offset_eigen(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n"
        "5,2,0,0\n6,2,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,3,4,2\n2,3,5,6,4\n"
        "*NSET,NSET=LEFT\n1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n";
    static const char *const sections[3] = {
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.3\n0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.3,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.1\n4,0.1\n5,0.1\n6,0.1\n",
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M,OFFSET=0.3,"
        "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\n"
        "1,0.1\n2,0.1\n3,0.15\n4,0.15\n5,0.2\n6,0.2\n"
    };
    static const char *const frequency_step =
        "*BOUNDARY\nLEFT,1,6\n*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const buckle_step =
        "*BOUNDARY\nLEFT,1,6\n*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n"
        "5,1,-0.05\n6,1,-0.05\n*END STEP\n";
    double frequencies[3][3];
    double buckle_factors[3] = {0.0, 0.0, 0.0};
    const char *const names[3] = {"equal", "nodal_uniform", "nodal_variable"};
    int s;
    int j;

    for (s = 0; s < 3; ++s) {
        char text[8192];
        char name[128];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text), "%s%s%s", prefix, sections[s],
                 frequency_step);
        snprintf(name, sizeof(name), "eigen_shell_variable_offset_%s.inp",
                 names[s]);
        status = run_eigen_case(name, text, &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 3,
                      "壳偏移与节点厚度组合频率分析应返回至少三阶模态");
        for (j = 0; j < 3; ++j) {
            frequencies[s][j] = result.eigenvalues[j];
            EIGEN_CHECK(isfinite(frequencies[s][j]) &&
                            frequencies[s][j] > 0.0,
                        "壳偏移与节点厚度组合频率应为正的有限数");
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(text, sizeof(text), "%s%s%s", prefix, sections[s],
                 buckle_step);
        snprintf(name, sizeof(name), "buckle_shell_variable_offset_%s.inp",
                 names[s]);
        status = run_eigen_case(name, text, &model, &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 1 && result.is_buckling,
                      "壳偏移与节点厚度组合屈曲分析应返回屈曲模态");
        buckle_factors[s] = result.eigenvalues[0];
        EIGEN_CHECK(isfinite(buckle_factors[s]) &&
                        buckle_factors[s] > 0.0,
                    "壳偏移与节点厚度组合屈曲因子应为正的有限数");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (j = 0; j < 3; ++j) {
        EIGEN_CHECK(fabs(frequencies[1][j] - frequencies[0][j]) <=
                        1.0e-8 * fabs(frequencies[0][j]),
                    "均匀节点厚度偏移壳频率应与阶段23等厚偏移一致");
        EIGEN_CHECK(fabs(frequencies[2][j] - frequencies[0][j]) >
                        1.0e-4 * fabs(frequencies[0][j]),
                    "变厚度偏移壳频率应不同于等厚偏移结果");
    }
    EIGEN_CHECK(fabs(buckle_factors[1] - buckle_factors[0]) <=
                    1.0e-8 * fabs(buckle_factors[0]),
                "均匀节点厚度偏移壳屈曲因子应与阶段23等厚偏移一致");
    EIGEN_CHECK(fabs(buckle_factors[2] - buckle_factors[0]) >
                    1.0e-4 * fabs(buckle_factors[0]),
                "变厚度偏移壳屈曲因子应不同于等厚偏移结果");
}

/*
 * 检查梁截面偏移在模态、屈曲和静力预载模态路径中的一致性。
 * 全固定根部时偏移梁与零偏移梁广义特征值一致；将参考轴载荷连同等价端弯矩
 * 施加为重心轴轴力时，偏移梁屈曲因子与预载模态应与零偏移梁一致。
 */
void test_beam_offset_eigen(void)
{
    static const char *const frequency_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,"
        "OFFSET1=%.17g,OFFSET2=%.17g\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const multi_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.25\n3,0,0,0.5\n"
        "4,0,0,0.75\n5,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n4,4,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,"
        "OFFSET1=%.17g,OFFSET2=%.17g\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n%s";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n5,3,-0.05\n5,5,%.17g\n"
        "*END STEP\n";
    static const char *const preload_step =
        "*STEP\n*STATIC\n*CLOAD\n5,3,0.01\n5,5,%.17g\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    double offset_pairs[4][2] = {
        {0.0, 0.0}, {0.3, 0.0}, {0.0, 0.3}, {-0.3, -0.2}
    };
    double baseline_modes[3] = {0.0, 0.0, 0.0};
    double baseline_buckle = 0.0;
    double baseline_preload = 0.0;
    int i;
    int j;

    for (i = 0; i < 4; ++i) {
        char text[8192];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        int status;

        snprintf(text, sizeof(text), frequency_format, offset_pairs[i][0],
                 offset_pairs[i][1]);
        status = run_eigen_case("eigen_offset_beam.inp", text, &model, &spec,
                                &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 3,
                      "偏移梁频率分析应返回至少三阶模态");
        for (j = 0; j < 3; ++j) {
            if (i == 0) {
                baseline_modes[j] = result.eigenvalues[j];
            } else {
                EIGEN_CHECK(fabs(result.eigenvalues[j] -
                                 baseline_modes[j]) <=
                                1.0e-8 * fabs(baseline_modes[j]),
                            "偏移梁频率特征值应与零偏移一致");
            }
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    for (i = 0; i < 3; ++i) {
        double offset1 = (i == 0) ? 0.0 : ((i == 1) ? 0.3 : -0.3);
        double offset2 = 0.0;
        double r1 = -offset1 * 0.1;
        double moment = -r1 * (-0.05);
        char step[1024];
        char text[8192];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        int status;

        snprintf(step, sizeof(step), buckle_step, moment);
        snprintf(text, sizeof(text), multi_format, offset1, offset2, step);
        status = run_eigen_case("buckle_offset_beam.inp", text, &model, &spec,
                                &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 1 && result.is_buckling,
                      "偏移梁屈曲分析应返回屈曲模态");
        EIGEN_CHECK(isfinite(result.eigenvalues[0]) &&
                        result.eigenvalues[0] > 0.0,
                    "偏移梁屈曲因子应为正的有限数");
        if (i == 0) {
            baseline_buckle = result.eigenvalues[0];
        } else {
            EIGEN_CHECK(fabs(result.eigenvalues[0] - baseline_buckle) <=
                            1.0e-8 * fabs(baseline_buckle),
                        "重心轴载荷下偏移梁屈曲因子应与零偏移一致");
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    for (i = 0; i < 3; ++i) {
        double offset1 = (i == 0) ? 0.0 : ((i == 1) ? 0.3 : -0.3);
        double r1 = -offset1 * 0.1;
        double moment = -r1 * 0.01;
        char step[1024];
        char text[8192];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult result;
        CcxError error;
        int status;

        snprintf(step, sizeof(step), preload_step, moment);
        snprintf(text, sizeof(text), multi_format, offset1, 0.0, step);
        status = run_eigen_case("eigen_offset_beam_preload.inp", text, &model,
                                &spec, &result, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(result.mode_count >= 1,
                      "偏移梁静力预载模态分析应返回模态");
        if (i == 0) {
            baseline_preload = result.eigenvalues[0];
        } else {
            EIGEN_CHECK(fabs(result.eigenvalues[0] - baseline_preload) <=
                            1.0e-8 * fabs(baseline_preload),
                        "重心轴预载下偏移梁模态特征值应与零偏移一致");
        }
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 PIPE/BOX 梁截面非零偏移在模态与屈曲路径中的变换一致性：
 * 全固定根部时偏移梁的频率特征值和屈曲因子应与同截面零偏移一致。
 */
void test_beam_pipe_box_offset_eigen(void)
{
    static const char *const frequency_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.25\n3,0,0,0.5\n"
        "4,0,0,0.75\n5,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n4,4,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,%s"
        "*BOUNDARY\n1,1,6\n*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const buckle_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,0.25\n3,0,0,0.5\n"
        "4,0,0,0.75\n5,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n4,4,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,%s"
        "*BOUNDARY\n1,1,6\n*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n"
        "5,3,-0.05\n*END STEP\n";
    static const char *const sections[4] = {
        "SECTION=PIPE,OFFSET1=0.,OFFSET2=0.\n0.05,0.01\n1.,0.,0.\n",
        "SECTION=PIPE,OFFSET1=0.2,OFFSET2=-0.1\n0.05,0.01\n"
        "1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=0.,OFFSET2=0.\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n",
        "SECTION=BOX,OFFSET1=-0.15,OFFSET2=0.2\n"
        "0.1,0.08,0.01,0.012,0.009,0.011\n1.,0.,0.\n"
    };
    int section_index;
    int variant;
    int j;

    for (section_index = 0; section_index < 2; ++section_index) {
        double baseline_modes[3] = {0.0, 0.0, 0.0};
        double baseline_buckle = 0.0;

        for (variant = 0; variant < 2; ++variant) {
            const char *section =
                sections[section_index * 2 + variant];
            char text[8192];
            CcxModel model;
            CcxAnalysisSpec spec;
            CcxEigenResult result;
            CcxError error;
            int status;

            snprintf(text, sizeof(text), frequency_format, section);
            status = run_eigen_case("eigen_pipe_box_offset.inp", text,
                                    &model, &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count >= 3,
                          "PIPE/BOX 偏移梁频率分析应返回至少三阶模态");
            for (j = 0; j < 3; ++j) {
                EIGEN_CHECK(isfinite(result.eigenvalues[j]) &&
                                result.eigenvalues[j] > 0.0,
                            "PIPE/BOX 偏移梁频率应为正的有限数");
                if (variant == 0) {
                    baseline_modes[j] = result.eigenvalues[j];
                } else {
                    EIGEN_CHECK(fabs(result.eigenvalues[j] -
                                     baseline_modes[j]) <=
                                    1.0e-8 * fabs(baseline_modes[j]),
                                "PIPE/BOX 偏移梁频率应与零偏移一致");
                }
            }
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            snprintf(text, sizeof(text), buckle_format, section);
            status = run_eigen_case("buckle_pipe_box_offset.inp", text,
                                    &model, &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count >= 1 && result.is_buckling,
                          "PIPE/BOX 偏移梁屈曲分析应返回屈曲模态");
            EIGEN_CHECK(isfinite(result.eigenvalues[0]) &&
                            result.eigenvalues[0] > 0.0,
                        "PIPE/BOX 偏移梁屈曲因子应为正的有限数");
            if (variant == 0) {
                baseline_buckle = result.eigenvalues[0];
            } else {
                EIGEN_CHECK(fabs(result.eigenvalues[0] - baseline_buckle) <=
                                1.0e-8 * fabs(baseline_buckle),
                            "PIPE/BOX 偏移梁屈曲因子应与零偏移一致");
            }
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 运行阶段4全部单元和整体算例测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
/*
 * 检查 MASS 点质量单元的模态行为：单自由度弹簧-质量、双自由度弹簧-质量链、
 * B31 梁端集中质量解析特征值及无刚度模型错误。
 */
void test_mass_eigen(void)
{
    static const char *const sdof =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,2,3\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const two_dof =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,3,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EG\n1,1\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n2,1,2\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EG3\n3,3\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM3\n6,3\n"
        "*SPRING,ELSET=EG\n1\n1.\n"
        "*SPRING,ELSET=ES\n2.\n"
        "*SPRING,ELSET=EG3\n1\n1000.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n2.\n"
        "*MASS,ELSET=EM3\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n3,2,3\n"
        "*STEP\n*FREQUENCY\n2\n*END STEP\n";
    static const char *const beam_with_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=MAT,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*MASS,ELSET=EM\n0.1\n"
        "*BOUNDARY\n1,1,6\n2,2,6\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const beam_no_mass =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=MAT,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n2,2,6\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const mass_only =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n1,1\n"
        "*MASS,ELSET=EM\n1.\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double expected_high;
    double expected_low;
    double expected_mass;
    int status;

    /* 单自由度弹簧-质量：omega^2 = k/m。 */
    status = run_eigen_case("mass_eigen_sdof.inp", sdof, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "单自由度弹簧-质量应返回一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 50.0) < 1.0e-8,
                "单自由度弹簧-质量特征值应为 k/m=50");
    EIGEN_CHECK(fabs(result.omegas[0] - sqrt(50.0)) < 1.0e-10,
                "单自由度弹簧-质量角频率错误");
    EIGEN_CHECK(fabs(result.mode_shapes[0]) > 1.0e-6,
                "MASS 节点振型应非零");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 双自由度弹簧-质量链：特征值为 2±sqrt(3)；第三自由度刚度 1000。 */
    expected_low = 2.0 - sqrt(3.0);
    expected_high = 2.0 + sqrt(3.0);
    status = run_eigen_case("mass_eigen_two.inp", two_dof, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2,
                  "三自由方程应返回两个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_low) <
                    1.0e-8 * expected_low,
                "双自由度弹簧-质量链低阶特征值应为 2-sqrt(3)");
    EIGEN_CHECK(fabs(result.eigenvalues[1] - expected_high) <
                    1.0e-8 * expected_high,
                "双自由度弹簧-质量链高阶特征值应为 2+sqrt(3)");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 梁端集中质量：轴向刚度 EA/L，自由端一致质量 rho*A*L/3。 */
    expected_mass = 10.0 / (0.01 / 3.0 + 0.1);
    status = run_eigen_case("mass_eigen_beam.inp", beam_with_mass, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "B31 端部集中质量应返回一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_mass) <
                    1.0e-6 * expected_mass,
                "B31 端部集中质量特征值应包含梁一致质量与点质量");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("mass_eigen_beam_nomass.inp", beam_no_mass,
                            &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 3000.0) < 1.0e-6,
                "无点质量 B31 轴向特征值应为 3000");
    EIGEN_CHECK(result.eigenvalues[0] > expected_mass,
                "点质量应降低 B31 频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_CHECK(eigen_expect_error("mass_eigen_no_stiffness.inp", mass_only,
                                   "刚度矩阵为空"),
                "仅有 MASS 的模型应因刚度矩阵为空而报错");
}

/*
 * 检查分布方向覆盖单元集在模态和静力预载后模态路径中的逐单元方向选择，
 * 与直接方向定义结果一致。
 */
void test_distribution_eigen(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n";
    static const char *const direct =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    int status;

    /* 自由振动模态。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             step_frequency);
    status = run_eigen_case("distribution_eigen_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "分布方向参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             step_frequency);
    status = run_eigen_case("distribution_eigen.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "分布方向模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-9 * fabs(reference.omegas[0]),
                "分布方向覆盖元模态频率应与直接方向一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);

    /* 静力预载后模态。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, direct,
             step_preload);
    status = run_eigen_case("distribution_preload_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "分布方向预载参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, material, distributed,
             step_preload);
    status = run_eigen_case("distribution_preload.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "分布方向预载模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-8 * fabs(reference.omegas[0]),
                "分布方向覆盖元预载后模态频率应与直接方向一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);
}

/*
 * 检查工程常数各向异性线弹性的模态、预载后模态和屈曲路径：各向同性等效
 * 工程常数与 E、nu 各向同性结果一致，预载改变模态频率，屈曲因子一致，
 * 以及工程常数与直接方向和分布方向组合的模态频率一致。
 */
void test_engineering_eigen(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_iso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,1000.,1000.,0.,0.,0.,500.,500.\n500.\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const eng_material_only =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ENGINEERING CONSTANTS\n"
        "1000.,2000.,3000.,0.2,0.1,0.15,400.,500.\n600.\n"
        "*DENSITY\n1.\n";
    static const char *const direct_section =
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const distributed_section =
        "*DISTRIBUTION,NAME=DI\n"
        ",1.,0.,0.,0.,1.,0.\n"
        "EALL,0.,1.,0.,-1.,0.,0.\n"
        "*ORIENTATION,NAME=OR\nDI\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_buckle =
        "*STEP\n*BUCKLE\n1,1.e-8\n*DLOAD\n1,P2,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    char text[4096];
    double omega_iso;
    double omega_eng;
    double omega_eng_unloaded;
    double lambda_iso;
    double lambda_eng;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_frequency);
    status = run_eigen_case("eng_eigen_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性参考应返回一个模态");
    omega_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             step_frequency);
    status = run_eigen_case("eng_eigen_iso_equiv.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "工程常数等效材料应返回一个模态");
    omega_eng = result.omegas[0];
    omega_eng_unloaded = omega_eng;
    EIGEN_CHECK(fabs(omega_eng - omega_iso) <=
                    1.0e-8 * fabs(omega_iso),
                "各向同性等效工程常数模态频率应与 E、nu 各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_preload);
    status = run_eigen_case("eng_eigen_pre_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性预载模态应返回一个模态");
    omega_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             step_preload);
    status = run_eigen_case("eng_eigen_pre_eng.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "工程常数预载模态应返回一个模态");
    omega_eng = result.omegas[0];
    EIGEN_CHECK(fabs(omega_eng - omega_iso) <=
                    1.0e-7 * fabs(omega_iso),
                "各向同性等效工程常数预载模态频率应与各向同性一致");
    EIGEN_CHECK(fabs(omega_eng - omega_eng_unloaded) >
                    1.0e-4 * fabs(omega_eng_unloaded),
                "工程常数预载模态频率应被静力预载改变");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_buckle);
    status = run_eigen_case("eng_buckle_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "各向同性屈曲应返回一个屈曲因子");
    lambda_iso = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, eng_iso_material,
             step_buckle);
    status = run_eigen_case("eng_buckle_eng.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "工程常数屈曲应返回一个屈曲因子");
    lambda_eng = result.eigenvalues[0];
    EIGEN_CHECK(fabs(lambda_eng - lambda_iso) <=
                    1.0e-7 * fabs(lambda_iso),
                "各向同性等效工程常数屈曲因子应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 工程常数与直接方向和分布方向组合的模态频率一致。 */
    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             direct_section, step_frequency);
    status = run_eigen_case("eng_direct_eigen.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "工程常数直接方向模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", prefix, eng_material_only,
             distributed_section, step_frequency);
    status = run_eigen_case("eng_distributed_eigen.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "工程常数分布方向模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-9 * fabs(reference.omegas[0]),
                "工程常数分布方向模态频率应与直接方向一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);
}

