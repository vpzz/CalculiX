#include "test_eigen_common.h"

/*
 * 检查桁架、实体和壳的一致质量矩阵总量及桁架几何刚度。
 */
void test_element_matrices(void)
{
    CcxMaterial material;
    CcxTrussGeometry truss;
    CcxSolidGeometry solid;
    CcxShellGeometry shell;
    CcxError error;
    double node1[3] = {0.0, 0.0, 0.0};
    double node2[3] = {2.0, 0.0, 0.0};
    double solid_coords[8][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}
    };
    double shell_coords[4][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, {0.0, 1.0, 0.0}
    };
    double mass[36];
    double geometric[36];
    double solid_mass[24 * 24];
    double solid_geometric[24 * 24];
    double solid_stress[8 * 6];
    double shell_mass[24 * 24];
    double shell_geometric[24 * 24];
    double shell_stress[4 * 6];
    double sum;
    double trace;
    int i;
    int j;
    int status;

    memset(&material, 0, sizeof(material));
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    material.density = 2.0;
    material.density_defined = 1;
    ccx_error_init(&error);
    status = ccx_truss_geometry(node1, node2, &truss, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_truss_mass(&truss, &material, 1.0, mass, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(mass[0] - 4.0 / 3.0) < 1.0e-12,
                "桁架质量矩阵对角项错误");
    EIGEN_CHECK(fabs(mass[0] + mass[3] - 2.0) < 1.0e-12,
                "桁架质量矩阵行和应等于总质量一半");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            EIGEN_CHECK(fabs(mass[i * 6 + j] - mass[j * 6 + i]) < 1.0e-12,
                        "桁架质量矩阵不对称");
        }
    }
    status = ccx_truss_geometric_stiffness(&truss, 2.0, geometric, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(geometric[0]) < 1.0e-14,
                "桁架轴力不产生轴向几何刚度");
    EIGEN_CHECK(fabs(geometric[1 * 6 + 1] - 1.0) < 1.0e-12 &&
                    fabs(geometric[1 * 6 + 4] + 1.0) < 1.0e-12,
                "桁架横向几何刚度符号或数值错误");

    status = ccx_solid_geometry_init(
        CCX_ELEMENT_C3D8, (const double (*)[3])solid_coords, 8, 1.0,
        &solid, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_mass(&solid, &material, solid_mass, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 24 * 24; ++i) {
        sum += solid_mass[i];
    }
    EIGEN_CHECK(fabs(sum / 3.0 - 2.0) < 1.0e-10,
                "C3D8 一致质量矩阵总质量应为密度乘体积");
    for (i = 0; i < 8; ++i) {
        memset(&solid_stress[i * 6], 0, 6 * sizeof(*solid_stress));
        solid_stress[i * 6] = -1.0;
    }
    status = ccx_solid_geometric_stiffness(&solid, solid_stress, 8,
                                           solid_geometric, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    trace = 0.0;
    for (i = 0; i < 24; ++i) {
        trace += solid_geometric[i * 24 + i];
        for (j = 0; j < 24; ++j) {
            EIGEN_CHECK(
                fabs(solid_geometric[i * 24 + j] -
                     solid_geometric[j * 24 + i]) < 1.0e-10,
                "C3D8 几何刚度矩阵不对称");
        }
    }
    EIGEN_CHECK(trace < 0.0, "C3D8 压应力应产生负的几何刚度贡献");

    status = ccx_shell_geometry_init(
        CCX_ELEMENT_S4, (const double (*)[3])shell_coords, 4, 0.1,
        &shell, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_mass(&shell, &material, shell_mass, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    sum = 0.0;
    for (i = 0; i < 4; ++i) {
        for (j = 0; j < 4; ++j) {
            int component;
            for (component = 0; component < 3; ++component) {
                sum += shell_mass[(i * 6 + component) * 24 +
                                  (j * 6 + component)];
            }
        }
    }
    EIGEN_CHECK(fabs(sum - 0.6) < 1.0e-12,
                "S4 平动一致质量总量应为三倍密度乘面积乘厚度");
    for (i = 0; i < 4; ++i) {
        memset(&shell_stress[i * 6], 0, 6 * sizeof(*shell_stress));
        shell_stress[i * 6] = -1.0;
    }
    status = ccx_shell_geometric_stiffness(&shell, &material, shell_stress, 4,
                                           shell_geometric, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    trace = 0.0;
    for (i = 0; i < 24; ++i) {
        for (j = 0; j < 24; ++j) {
            EIGEN_CHECK(
                fabs(shell_geometric[i * 24 + j] -
                     shell_geometric[j * 24 + i]) < 1.0e-10,
                "S4 几何刚度矩阵不对称");
        }
    }
    for (i = 0; i < 4; ++i) {
        trace += shell_geometric[(i * 6 + 2) * 24 + (i * 6 + 2)];
    }
    EIGEN_CHECK(trace < 0.0, "S4 面内压应力应产生负的横向几何刚度");
}

/*
 * 检查一自由度解析频率、四节点桁架链两阶模态以及 .dat 结果文件。
 */
void test_truss_frequency(void)
{
    static const char *const single =
        "*NODE\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const chain =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,3,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n4,2,3\n"
        "*STEP\n*FREQUENCY\n2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char line[256];
    FILE *file;
    int found_table = 0;
    int status;

    status = run_eigen_case("eigen_truss.inp", single, &model, &spec, &result,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "单自由度桁架应返回一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 750.0) < 1.0e-8,
                "单杆固定-自由端一致质量特征值应为 750");
    EIGEN_CHECK(fabs(result.omegas[0] - sqrt(750.0)) < 1.0e-8,
                "单杆角频率错误");
    EIGEN_CHECK(fabs(result.mode_shapes[6]) > 1.0e-6 &&
                    fabs(result.mode_shapes[0]) < 1.0e-14,
                "模态振型应满足固定端约束");
    snprintf(base, sizeof(base), "%s/eigen_truss_output", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    file = fopen(dat_path, "r");
    EIGEN_REQUIRE(file != NULL, "模态 .dat 文件未生成");
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "E I G E N V A L U E") != NULL) {
            found_table = 1;
        }
    }
    fclose(file);
    EIGEN_CHECK(found_table, "模态 .dat 缺少特征值输出表");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_truss_chain.inp", chain, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2, "三自由度桁架链应返回两个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 280.47468673233993) <
                    1.0e-6 * 280.47468673233993,
                "桁架链第一阶特征值错误");
    EIGEN_CHECK(fabs(result.eigenvalues[1] - 3000.0) < 1.0e-6,
                "桁架链第二阶特征值错误");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态分析按节点初始温度解析温度相关弹性模量。
 */
void test_temperature_dependent_eigen(void)
{
    static const char *const temp_truss =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n"
        "*ELASTIC\n1000.,0.3,0.\n500.,0.3,100.\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;

    status = run_eigen_case("eigen_temp_truss.inp", temp_truss, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "温度相关桁架应返回一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 375.0) < 1.0e-8,
                "初始温度 100 时模态特征值应使用 E(100)=500");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 B31 悬臂模态、屈曲因子、静力预载效应及 .dat 表格。
 */
void test_beam_eigen(void)
{
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const preload_buckle =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, -0.01\n*END STEP\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const preload_frequency =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, 100.0\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const preload_centrifugal_frequency =
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,1.0,0.,0.,0.,0.,0.,1.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char line[256];
    FILE *file;
    int found_table = 0;
    double no_preload_omega;
    double single_factor;
    double expected_frequency;
    double expected_buckling;
    int status;

    expected_frequency = 3.2096681251501926;
    expected_buckling = 0.020561675835602835 / 0.05;
    status = run_beam_case("eigen_beam_freq.inp", frequency_step, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "B31 模态数量错误");
    EIGEN_CHECK(fabs(result.omegas[0] - expected_frequency) /
                    expected_frequency < 0.01,
                "B31 悬臂一阶角频率应接近 Euler-Bernoulli 解析解");
    no_preload_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("buckle_beam.inp", buckle_step, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "B31 屈曲结果标志或数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_buckling) /
                    expected_buckling < 0.01,
                "B31 悬臂屈曲因子应接近 Euler 压杆解析解");
    single_factor = result.eigenvalues[0];
    snprintf(base, sizeof(base), "%s/buckle_beam_output", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    file = fopen(dat_path, "r");
    EIGEN_REQUIRE(file != NULL, "屈曲 .dat 文件未生成");
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "B U C K L I N G   F A C T O R") != NULL) {
            found_table = 1;
        }
    }
    fclose(file);
    EIGEN_CHECK(found_table, "屈曲 .dat 缺少屈曲因子输出表");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("buckle_beam_preload.inp", preload_buckle, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "预载屈曲数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - (single_factor - 0.2)) <
                    1.0e-6,
                "预载为参考载荷 20% 时增量屈曲因子应减少 0.2");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("eigen_beam_preload.inp", preload_frequency, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "预载模态数量错误");
    EIGEN_CHECK(result.omegas[0] > 2.0 * no_preload_omega,
                "轴向拉伸预载应提高横向模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("eigen_beam_preload_centrif.inp",
                           preload_centrifugal_frequency, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "离心预载模态数量错误");
    EIGEN_CHECK(result.omegas[0] > no_preload_omega * 1.000001,
                "离心轴向拉伸预载应提高横向模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DSLOAD 表面压力作为静力预载和屈曲参考载荷时与等价 *DLOAD 一致。
 */
void test_dsload_eigen(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*SURFACE,NAME=TOP\n1,S2\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const no_preload =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const preload_dsload =
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const preload_dload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_dsload =
        "*STEP\n*BUCKLE\n1,1.e-8\n*DSLOAD\nTOP,P,1.\n*END STEP\n";
    static const char *const buckle_dload =
        "*STEP\n*BUCKLE\n1,1.e-8\n*DLOAD\n1,P2,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double no_preload_omega;
    double dsload_omega;
    double dsload_buckle;
    int status;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                           no_preload) < (int)sizeof(text),
                  "构造无预载模态输入失败");
    status = run_eigen_case("dsload_eigen_nopre.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "无预载立方体应返回一个模态");
    no_preload_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                           preload_dsload) < (int)sizeof(text),
                  "构造 DSLOAD 预载模态输入失败");
    status = run_eigen_case("dsload_eigen_preload.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "DSLOAD 预载应返回一个模态");
    dsload_omega = result.omegas[0];
    EIGEN_CHECK(dsload_omega < 0.9 * no_preload_omega,
                "轴向压缩 DSLOAD 预载应降低立方体模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                           preload_dload) < (int)sizeof(text),
                  "构造 DLOAD 预载模态输入失败");
    status = run_eigen_case("dload_eigen_preload.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(result.omegas[0] - dsload_omega) <=
                    1.0e-10 * fabs(dsload_omega),
                "DSLOAD 预载模态应与等价 DLOAD 预载一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                           buckle_dsload) < (int)sizeof(text),
                  "构造 DSLOAD 屈曲输入失败");
    status = run_eigen_case("dsload_buckle.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "DSLOAD 屈曲应返回一个正屈曲因子");
    dsload_buckle = result.eigenvalues[0];
    EIGEN_CHECK(dsload_buckle > 0.0,
                "DSLOAD 屈曲参考载荷应给出正屈曲因子");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", prefix,
                           buckle_dload) < (int)sizeof(text),
                  "构造 DLOAD 屈曲输入失败");
    status = run_eigen_case("dload_buckle.inp", text, &model, &spec, &result,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(fabs(result.eigenvalues[0] - dsload_buckle) <=
                    1.0e-10 * fabs(dsload_buckle),
                "DSLOAD 屈曲参考载荷应与等价 DLOAD 一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查阶段4错误输入：缺少密度、屈曲无载荷、频率步载荷和未支持选项。
 */
void test_eigen_errors(void)
{
    static const char *const missing_density =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_no_load =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*BUCKLE\n1\n*END STEP\n";
    static const char *const frequency_load =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*FREQUENCY\n1\n"
        "*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const unsupported_option =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n"
        "*FREQUENCY,FOO=YES\n1\n*END STEP\n";
    static const char *const frequency_inc =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP,INC=2\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_inc =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP,INC=2\n*BUCKLE\n1\n"
        "*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const huge_request =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*FREQUENCY\n"
        "9223372036854775807\n*END STEP\n";
    static const char *const output_base =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*FREQUENCY\n1\n";
    static const char *const buckle_output =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*BUCKLE\n1\n"
        "*CLOAD\n2,1,1.\n*NODE FILE\nNT\n*END STEP\n";
    static const char *const output_blocks[6] = {
        "*NODE PRINT\nNT\n",
        "*EL PRINT,ELSET=EALL\nPEEQ\n",
        "*EL PRINT,ELSET=EALL\nCENT\n",
        "*EL FILE\nPEEQ\n",
        "*NODE FILE\nNT\n",
        "*NODE FILE\nRF\n"
    };
    char text[4096];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;
    size_t i;

    status = run_eigen_case("eigen_missing_density.inp", missing_density,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "DENSITY") != NULL,
                "频率分析缺少密度应明确报错");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_buckle_no_load.inp", buckle_no_load,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "参考载荷") != NULL,
                "无载荷屈曲应明确报错");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_frequency_load.inp", frequency_load,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "CLOAD") != NULL,
                "频率步中的 *CLOAD 应显式拒绝");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_unsupported_option.inp", unsupported_option,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "不支持") != NULL,
                "*FREQUENCY 未支持选项应显式拒绝");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_frequency_inc.inp", frequency_inc,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status == CCX_OK && spec.step_max_increments == 2 &&
                    result.mode_count == 1,
                "模态步 *STEP,INC 应被接受且不影响特征值求解");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_buckle_inc.inp", buckle_inc,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
                "屈曲步使用 *STEP,INC 应明确拒绝");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("eigen_huge_request.inp", huge_request,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status == CCX_OK && result.mode_count == 1,
                "超大模态请求数量应按实际自由方程数限制后求得单阶模态");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(output_blocks) / sizeof(output_blocks[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s*END STEP\n", output_base,
                 output_blocks[i]);
        snprintf(name, sizeof(name), "eigen_output_reject_%zu.inp", i);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&result);
        status = parse_eigen_case(name, text, &model, &spec, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&model, &spec, &result, &error);
        }
        EIGEN_CHECK(status != CCX_OK && strstr(error.message, "模态") != NULL,
                    "模态步不支持的 NT/PEEQ/CENT/FILE RF 输出应明确拒绝");
        ccx_eigen_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_eigen_case("eigen_buckle_node_file_nt.inp", buckle_output,
                            &model, &spec, &result, &error);
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "模态") != NULL,
                "屈曲步 *NODE FILE,NT 应明确拒绝");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *RIGID BODY 在模态和屈曲分析中的解析频率、振型、屈曲因子与预载效应。
 * 两根竖向 T3D2 桁架连接刚性体顶部的模型具有解析等效质量和刚度；
 * 六自由度弹簧稳定模型具有解析屈曲因子。
 */
void test_rigid_body_eigen(void)
{
    static const char *const two_bar_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,2\n6,1,1\n6,3,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    static const char *const spring_base =
        "*NODE\n"
        "1,0,0,0\n2,2,0,0\n3,0,0,1\n4,2,0,1\n5,1,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,3\n2,2,4\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n3,5\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n4,5\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES3\n5,6\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES4\n6,6\n"
        "*NSET,NSET=RIGID\n3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n100.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*SPRING,ELSET=ES1\n1\n50.\n"
        "*SPRING,ELSET=ES2\n2\n60.\n"
        "*SPRING,ELSET=ES3\n1\n70.\n"
        "*SPRING,ELSET=ES4\n3\n80.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n"
        "*RIGID BODY,NSET=RIGID,REF NODE=5,ROT NODE=6\n";
    static const char *const two_cube_base =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "13,0.5,0.5,2\n14,0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=TOPALL\n5,6,7,8,9,10,11,12\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n";
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n1\n*NODE FILE\nU\n*END STEP\n";
    static const char *const preload_frequency_step =
        "*STEP\n*STATIC\n*CLOAD\n5,3,-20.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1\n*CLOAD\n5,3,-20.\n*END STEP\n";
    static const char *const preload_buckle_step =
        "*STEP\n*STATIC\n*CLOAD\n5,3,10.\n*END STEP\n"
        "*STEP\n*BUCKLE\n1\n*CLOAD\n5,3,-20.\n*END STEP\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char line[256];
    FILE *file;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double expected;
    double max_residual;
    int found;
    size_t i;
    int t;
    int status;

    snprintf(text, sizeof(text), "%s%s", two_bar_base, frequency_step);
    status = run_eigen_case("rb_rigid_frequency.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "刚性体双桁架应返回 1 个模态");
    EIGEN_CHECK(result.free_dof_count == 2,
                "刚性体双桁架应保留 REF_z 与 ROT_y 两个自由方程");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 150.0) < 1.0e-8 * 150.0,
                "刚性体双桁架一阶特征值应为等效质量 4/3 与刚度 200 的比值 150");
    EIGEN_CHECK(fabs(result.omegas[0] - sqrt(150.0)) < 1.0e-8,
                "刚性体双桁架角频率错误");
    {
        double refz = result.mode_shapes[4 * 6 + 2];
        double qy = result.mode_shapes[5 * 6 + 1];
        double scale = fabs(refz) + fabs(qy);
        double tolerance;

        EIGEN_CHECK(scale > 1.0e-12, "刚性体双桁架模态振型不应全为零");
        tolerance = 1.0e-8 * (scale > 1.0 ? scale : 1.0);
        EIGEN_CHECK(fabs(result.mode_shapes[2 * 6 + 0] - qy) < tolerance &&
                        fabs(result.mode_shapes[2 * 6 + 2] -
                             (refz + qy)) < tolerance &&
                        fabs(result.mode_shapes[3 * 6 + 0] - qy) < tolerance &&
                        fabs(result.mode_shapes[3 * 6 + 2] -
                             (refz - qy)) < tolerance,
                    "刚性体从节点振型应满足 u=u_ref+theta×r");
        max_residual = 0.0;
        for (i = 0; i < (size_t)model.equation_count; ++i) {
            const CcxMpcEquation *equation = &model.equations[i];
            double residual = 0.0;

            for (t = 0; t < equation->term_count; ++t) {
                const CcxMpcTerm *term = &equation->terms[t];
                residual += term->coefficient *
                            result.mode_shapes[term->node_index * 6 +
                                               term->dof - 1];
            }
            if (fabs(residual) > max_residual) {
                max_residual = fabs(residual);
            }
        }
        EIGEN_CHECK(max_residual < tolerance,
                    "刚性体模态振型应精确满足全部刚性体方程");
    }
    snprintf(base, sizeof(base), "%s/rb_rigid_frequency_output",
             g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    file = fopen(dat_path, "r");
    EIGEN_REQUIRE(file != NULL, "刚性体模态 .dat 文件未生成");
    found = 0;
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "E I G E N V A L U E") != NULL) {
            found = 1;
        }
    }
    fclose(file);
    EIGEN_CHECK(found, "刚性体模态 .dat 缺少特征值输出表");
    file = fopen(frd_path, "r");
    EIGEN_REQUIRE(file != NULL, "刚性体模态 .frd 文件未生成");
    found = 0;
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "DISP") != NULL) {
            found = 1;
        }
    }
    fclose(file);
    EIGEN_CHECK(found, "刚性体模态 .frd 缺少位移振型块");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", two_bar_base,
             preload_frequency_step);
    status = run_eigen_case("rb_rigid_preload_frequency.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "刚性体预载模态应返回 1 个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 135.0) < 1.0e-8 * 135.0,
                "刚性体静力预载 20 后一阶特征值应从 150 降至 135");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1\n*CLOAD\n5,3,-20.\n*END STEP\n",
             two_bar_base);
    status = run_eigen_case("rb_rigid_two_bar_buckle.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "刚性体双桁架应返回 1 个屈曲因子");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 10.0) < 1.0e-8 * 10.0,
                "刚性体双桁架屈曲因子应为 200/20=10");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", spring_base, buckle_step);
    status = run_eigen_case("rb_rigid_buckle.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "刚性体弹簧模型应返回 1 个屈曲因子");
    expected = 4200.0 / 2600.0;
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected) <
                    1.0e-8 * expected,
                "刚性体弹簧模型屈曲因子应为 21/13");
    snprintf(base, sizeof(base), "%s/rb_rigid_buckle_output", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    file = fopen(dat_path, "r");
    EIGEN_REQUIRE(file != NULL, "刚性体屈曲 .dat 文件未生成");
    found = 0;
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "B U C K L I N G   F A C T O R") != NULL) {
            found = 1;
        }
    }
    fclose(file);
    EIGEN_CHECK(found, "刚性体屈曲 .dat 缺少屈曲因子输出表");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", spring_base, preload_buckle_step);
    status = run_eigen_case("rb_rigid_preload_buckle.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "刚性体预载屈曲应返回 1 个屈曲因子");
    expected = 5500.0 / 2600.0;
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected) <
                    1.0e-8 * expected,
                "刚性体预载拉应力后屈曲因子应为 5500/2600");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* ELSET 与等价 NSET 的模态特征值应一致。 */
    {
        const char *rigid_elset =
            "*RIGID BODY,ELSET=E2,REF NODE=13,ROT NODE=14\n";
        const char *rigid_nset =
            "*RIGID BODY,NSET=TOPALL,REF NODE=13,ROT NODE=14\n";
        double eigenvalue[2] = {0.0, 0.0};
        int k;

        for (k = 0; k < 2; ++k) {
            snprintf(text, sizeof(text), "%s%s%s", two_cube_base,
                     k == 0 ? rigid_elset : rigid_nset, frequency_step);
            status = run_eigen_case(k == 0 ? "rb_elset_frequency.inp"
                                           : "rb_nset_frequency.inp",
                                    text, &model, &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count == 1,
                          "刚性体实体立方体应返回 1 个模态");
            eigenvalue[k] = result.eigenvalues[0];
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        EIGEN_CHECK(fabs(eigenvalue[0] - eigenvalue[1]) <
                        1.0e-9 * fabs(eigenvalue[1]) &&
                        eigenvalue[0] > 0.0,
                    "ELSET 刚性体与等价 NSET 刚性体的模态特征值应一致");
    }
}

