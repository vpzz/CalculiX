#include "analysis.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include "output.h"
#include "shell.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前阶段4测试累计检查数和失败数。 */
static int g_eigen_checks = 0;
static int g_eigen_failures = 0;
static const char *g_eigen_workdir = ".";

#define EIGEN_REQUIRE(condition, message)                                    \
    do {                                                                      \
        ++g_eigen_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_eigen_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define EIGEN_CHECK(condition, message)                                      \
    do {                                                                      \
        ++g_eigen_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_eigen_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 在测试工作目录写入输入文本并解析。
 * name：文件名；text：输入文本；model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_eigen_case(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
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
 * 初始化并运行一个完整模态或屈曲输入文本算例。
 * name：文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_eigen_case(const char *name, const char *text,
                          CcxModel *model, CcxAnalysisSpec *spec,
                          CcxEigenResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_eigen_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}

/*
 * 写出 B31 悬臂梁输入文件，包含 8 个等长单元和给定分析步文本。
 * name：文件名；step_block：分析步文本；model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_beam_case(const char *name, const char *step_block,
                           CcxModel *model, CcxAnalysisSpec *spec,
                           CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;
    int i;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入文件写入失败");
        return error->code;
    }
    fprintf(file, "*NODE\n");
    for (i = 0; i < 9; ++i) {
        fprintf(file, "%d, %.10f, 0.0, 0.0\n", i + 1, i * 0.125);
    }
    fprintf(file, "*ELEMENT, TYPE=B31, ELSET=EALL\n");
    for (i = 0; i < 8; ++i) {
        fprintf(file, "%d, %d, %d\n", i + 1, i + 1, i + 2);
    }
    fprintf(file,
            "*MATERIAL, NAME=MAT\n*ELASTIC\n1000.0, 0.3\n"
            "*DENSITY\n1.0\n"
            "*BEAM SECTION, ELSET=EALL, MATERIAL=MAT, SECTION=RECT\n"
            "0.1, 0.1\n0.0, 1.0, 0.0\n"
            "*BOUNDARY\n1, 1, 6\n%s",
            step_block);
    if (ferror(file) || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个 B31 悬臂梁模态或屈曲算例。
 * name：文件名；step_block：分析步文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_beam_case(const char *name, const char *step_block,
                         CcxModel *model, CcxAnalysisSpec *spec,
                         CcxEigenResult *result, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_beam_case(name, step_block, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}

/*
 * 检查桁架、实体和壳的一致质量矩阵总量及桁架几何刚度。
 */
static void test_element_matrices(void)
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
static void test_truss_frequency(void)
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
static void test_temperature_dependent_eigen(void)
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
static void test_beam_eigen(void)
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
static void test_dsload_eigen(void)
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
static void test_eigen_errors(void)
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
        "*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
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
        "*NODE PRINT\nROT\n",
        "*NODE PRINT\nNT\n",
        "*EL PRINT,ELSET=EALL\nPEEQ\n",
        "*EL FILE\nPEEQ\n",
        "*NODE FILE\nROT\n",
        "*NODE FILE\nNT\n"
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
    EIGEN_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
                "模态步使用 *STEP,INC 应明确拒绝");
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
                    "模态步新增 ROT/NT/PEEQ 输出应明确拒绝");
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
static void test_rigid_body_eigen(void)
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

/*
 * 检查 CAX4R 与 CAX8R 的单自由度轴向模态频率与单元刚度/质量一致性。
 * 矩形轴对称单元 r∈[1,2]、z∈[0,1] 全部径向约束、除节点 3 轴向自由度外
 * 其余轴向自由度全部固定，特征值应等于 K_ii/M_ii。
 */
static void test_axisym_reduced_frequency(void)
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
static void test_nodal_thickness_eigen(void)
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
static void test_shell_offset_eigen(void)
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
static void test_shell_variable_offset_eigen(void)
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
static void test_beam_offset_eigen(void)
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
static void test_beam_pipe_box_offset_eigen(void)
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
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_eigen_workdir = argv[1];
    }
    test_element_matrices();
    test_truss_frequency();
    test_temperature_dependent_eigen();
    test_beam_eigen();
    test_dsload_eigen();
    test_eigen_errors();
    test_axisym_reduced_frequency();
    test_nodal_thickness_eigen();
    test_shell_offset_eigen();
    test_shell_variable_offset_eigen();
    test_beam_offset_eigen();
    test_beam_pipe_box_offset_eigen();
    test_rigid_body_eigen();
    if (g_eigen_failures == 0) {
        printf("模态与屈曲测试通过：%d 项检查\n", g_eigen_checks);
    } else {
        printf("模态与屈曲测试失败：%d/%d 项检查未通过\n",
               g_eigen_failures, g_eigen_checks);
    }
    return g_eigen_failures == 0 ? 0 : 1;
}
