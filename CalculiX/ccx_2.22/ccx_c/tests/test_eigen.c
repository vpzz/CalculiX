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
 * 读取整个文本文件到以 0 结尾的缓冲区；失败返回 NULL，调用者释放。
 * path：文件路径。
 * 返回值：成功返回缓冲区指针，打开、定位或读取失败返回 NULL。
 */
static char *eigen_read_text(const char *path)
{
    FILE *file;
    long size;
    char *buffer;
    size_t read_count;

    file = fopen(path, "rb");
    if (file == NULL) {
        return NULL;
    }
    if (fseek(file, 0, SEEK_END) != 0) {
        fclose(file);
        return NULL;
    }
    size = ftell(file);
    if (size < 0) {
        fclose(file);
        return NULL;
    }
    rewind(file);
    buffer = (char *)malloc((size_t)size + 1);
    if (buffer == NULL) {
        fclose(file);
        return NULL;
    }
    read_count = fread(buffer, 1, (size_t)size, file);
    fclose(file);
    if (read_count != (size_t)size) {
        free(buffer);
        return NULL;
    }
    buffer[size] = '\0';
    return buffer;
}

/*
 * 统计文本中子串出现次数。
 * text：以 0 结尾的文本；needle：非空子串；needle 为空返回 0。
 */
static int eigen_count_text(const char *text, const char *needle)
{
    const char *cursor = text;
    size_t length = strlen(needle);
    int count = 0;

    if (length == 0) {
        return 0;
    }
    while ((cursor = strstr(cursor, needle)) != NULL) {
        ++count;
        cursor += length;
    }
    return count;
}

/*
 * 判断两个实数在给定相对容差（量级小于 1 时用绝对容差）内是否一致。
 */
static int eigen_close(double first, double second, double relative_tolerance)
{
    double scale = fmax(fabs(first), fabs(second));

    if (scale < 1.0) {
        scale = 1.0;
    }
    return fabs(first - second) <= relative_tolerance * scale;
}

/*
 * 返回 .dat 文本中标题含 header 的块第一条数据行起点；跳过标题行、空行和
 * 非数字起始的列标题行，无数据返回 NULL。
 */
static const char *eigen_dat_rows_start(const char *text,
                                        const char *header)
{
    const char *cursor = strstr(text, header);
    const char *line_end;
    const char *probe;

    if (cursor == NULL) {
        return NULL;
    }
    line_end = strchr(cursor, '\n');
    if (line_end == NULL) {
        return NULL;
    }
    cursor = line_end + 1;
    while (*cursor == '\n') {
        ++cursor;
    }
    probe = cursor;
    while (*probe == ' ') {
        ++probe;
    }
    if (*probe != '\0' && (*probe < '0' || *probe > '9') && *probe != '-') {
        probe = strchr(cursor, '\n');
        if (probe == NULL) {
            return NULL;
        }
        cursor = probe + 1;
    }
    if (*cursor == '\0' || *cursor == '\n') {
        return NULL;
    }
    return cursor;
}

/*
 * 返回 .dat 指定块第 row 条（从 0 开始）数据行的起点，超出返回 NULL。
 */
static const char *eigen_dat_row_pointer(const char *text, const char *header,
                                         int row)
{
    const char *cursor = eigen_dat_rows_start(text, header);
    int i;

    if (cursor == NULL || row < 0) {
        return NULL;
    }
    for (i = 0; i < row; ++i) {
        cursor = strchr(cursor, '\n');
        if (cursor == NULL) {
            return NULL;
        }
        ++cursor;
        if (*cursor == '\0' || *cursor == '\n') {
            return NULL;
        }
    }
    return cursor;
}

/*
 * 统计 .dat 指定标题块的数据行数（到空行或文件尾结束）。
 */
static int eigen_dat_block_rows(const char *text, const char *header)
{
    const char *cursor = eigen_dat_rows_start(text, header);
    int rows = 0;

    if (cursor == NULL) {
        return 0;
    }
    while (*cursor != '\0' && *cursor != '\n') {
        const char *line_end = strchr(cursor, '\n');

        ++rows;
        if (line_end == NULL) {
            break;
        }
        cursor = line_end + 1;
    }
    return rows;
}

/*
 * 解析 .dat 节点三分量块第 row 行：节点号与三个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
static int eigen_dat_node_row(const char *text, const char *header, int row,
                              ccx_int *node_id, double values[3])
{
    const char *cursor = eigen_dat_row_pointer(text, header, row);

    if (cursor == NULL) {
        return 0;
    }
    return sscanf(cursor, "%" SCNd64 " %lf %lf %lf", node_id, &values[0],
                  &values[1], &values[2]) == 4;
}

/*
 * 解析 .dat 单元积分点块第 row 行：单元号、积分点号和六个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
static int eigen_dat_element_row(const char *text, const char *header, int row,
                                 ccx_int *element_id, ccx_int *point,
                                 double values[6])
{
    const char *cursor = eigen_dat_row_pointer(text, header, row);

    if (cursor == NULL) {
        return 0;
    }
    return sscanf(cursor, "%" SCNd64 " %" SCNd64 " %lf %lf %lf %lf %lf %lf",
                  element_id, point, &values[0], &values[1], &values[2],
                  &values[3], &values[4], &values[5]) == 8;
}

/*
 * 返回 FRD 指定块标题后第 row 条（从 0 开始）" -1" 数据行的起点；
 * 遇到 " -3" 块结束标记或文件尾返回 NULL。
 */
static const char *eigen_frd_row_pointer(const char *text,
                                         const char *header, int row)
{
    const char *cursor = strstr(text, header);
    int seen = 0;

    if (cursor == NULL) {
        return NULL;
    }
    cursor = strchr(cursor, '\n');
    if (cursor == NULL) {
        return NULL;
    }
    ++cursor;
    while (*cursor != '\0') {
        if (cursor[0] == ' ' && cursor[1] == '-' && cursor[2] == '1') {
            if (seen == row) {
                return cursor;
            }
            ++seen;
        } else if (cursor[0] == ' ' && cursor[1] == '-' &&
                   cursor[2] == '3') {
            break;
        }
        cursor = strchr(cursor, '\n');
        if (cursor == NULL) {
            return NULL;
        }
        ++cursor;
    }
    return NULL;
}

/*
 * 解析 FRD 指定块第 row 行的节点号和 nvalues 个分量。
 * 返回值：成功解析返回 1，行不存在或格式错误返回 0。
 */
static int eigen_frd_node_row(const char *text, const char *header, int row,
                              ccx_int *node_id, double *values, int nvalues)
{
    const char *cursor = eigen_frd_row_pointer(text, header, row);
    const char *number_start;
    int consumed = 0;
    int i;

    if (cursor == NULL || nvalues < 1) {
        return 0;
    }
    if (sscanf(cursor, " -1%" SCNd64 "%n", node_id, &consumed) != 1) {
        return 0;
    }
    number_start = cursor + consumed;
    for (i = 0; i < nvalues; ++i) {
        char *end = NULL;

        values[i] = strtod(number_start, &end);
        if (end == number_start) {
            return 0;
        }
        number_start = end;
    }
    return 1;
}

/*
 * 读取 FRD 文本中全部 "    1PMODE" 行的模态号，最多 max 个。
 * 返回值：实际读取的模态号数量。
 */
static int eigen_frd_mode_numbers(const char *text, ccx_int *modes, int max)
{
    const char *cursor = text;
    int count = 0;

    while (cursor != NULL && *cursor != '\0') {
        if (strncmp(cursor, "    1PMODE", 10) == 0 && count < max) {
            ccx_int value = 0;

            if (sscanf(cursor, "    1PMODE %" SCNd64, &value) == 1) {
                modes[count] = value;
                ++count;
            }
        }
        cursor = strchr(cursor, '\n');
        if (cursor != NULL) {
            ++cursor;
        }
    }
    return count;
}

/*
 * 解析并运行一个应失败的模态或屈曲输入，检查错误消息包含指定子串。
 * name：输入文件名；text：输入文本；needle：期望错误消息子串。
 * 返回值：按预期报错且消息匹配返回 1，否则 0。
 */
static int eigen_expect_error(const char *name, const char *text,
                              const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int matched = 0;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case(name, text, &model, &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(&model, &spec, &result, &error);
    }
    if (status != CCX_OK && strstr(error.message, needle) != NULL) {
        matched = 1;
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    return matched;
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
    static const char *const output_blocks[7] = {
        "*NODE PRINT\nNT\n",
        "*NODE PRINT\nRF\n",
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
                    "模态步不支持的 NT/RF/PEEQ/CENT 输出应明确拒绝");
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
 * 检查阶段43：模态与屈曲步 `*NODE PRINT`/`*NODE FILE`/`*EL PRINT`/
 * `*EL FILE` 的 U/ROT 与 S/E 分量解析、FREQUENCY/NSET/ELSET 保存、
 * 空块关闭和第二分析步输出请求复位，以及未支持分量/集合/频率的错误边界。
 */
static void test_eigen_output_parser(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=N2\n2\n"
        "*ELSET,ELSET=ESET\n1\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const modal_step =
        "*STEP\n*FREQUENCY\n2\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=2\nU,ROT\n"
        "*NODE FILE,OUTPUT=3D,FREQUENCY=3\nU,ROT\n"
        "*EL PRINT,ELSET=ESET,FREQUENCY=4\nS,E\n"
        "*EL FILE,FREQUENCY=5,OUTPUT=3D\nS,E,NOE\n"
        "*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n2,1.e-8\n*CLOAD\n2,1,-1.\n"
        "*NODE PRINT\nU,ROT\n"
        "*NODE FILE\nROT\n"
        "*EL PRINT\nS,E\n"
        "*EL FILE\nS,E,NOE\n"
        "*END STEP\n";
    static const char *const zero_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,FREQUENCY=0\n"
        "*EL PRINT,FREQUENCY=0\n"
        "*END STEP\n";
    static const char *const preload_reset =
        "*STEP\n*STATIC\n*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const error_blocks[10] = {
        "*NODE PRINT\nFOO\n",
        "*EL PRINT\nSDV\n",
        "*NODE FILE\nFOO\n",
        "*EL FILE\nSDV\n",
        "*EL FILE\nENER\n",
        "*NODE PRINT\nV\n",
        "*NODE PRINT,FREQUENCY=-1\nU\n",
        "*NODE PRINT,NSET=NOPE\nU\n",
        "*EL PRINT,ELSET=NOPE\nS\n",
        "*NODE PRINT\nU\n*NODE PRINT\nROT\n"
    };
    static const char *const error_messages[10] = {
        "不支持", "不支持", "不支持", "不支持", "DYNAMIC", "DYNAMIC",
        "FREQUENCY", "节点集合", "单元集合", "重复"
    };
    char text[4096];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;
    int i;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           modal_step) < (int)sizeof(text),
                  "构造模态输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_modal.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 1 && spec.node_print_rot == 1 &&
                    spec.node_print_nt == 0 && spec.node_print_rf == 0,
                "模态步 *NODE PRINT 应保存 U/ROT 请求");
    EIGEN_CHECK(spec.node_print_frequency == 2.0 &&
                    strcmp(spec.node_print_nset, "N2") == 0,
                "模态步 *NODE PRINT 应保存 NSET 与 FREQUENCY");
    EIGEN_CHECK(spec.node_file_u == 1 && spec.node_file_rot == 1 &&
                    spec.node_file_frequency == 3,
                "模态步 *NODE FILE 应保存 U/ROT 与 FREQUENCY");
    EIGEN_CHECK(spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.el_print_frequency == 4.0 &&
                    spec.el_print_peeq == 0 && spec.el_print_cent == 0,
                "模态步 *EL PRINT 应保存 S/E 与 FREQUENCY");
    EIGEN_CHECK(strcmp(spec.el_print_elset, "ESET") == 0,
                "模态步 *EL PRINT 应保存 ELSET");
    EIGEN_CHECK(spec.el_file_s == 1 && spec.el_file_e == 1 &&
                    spec.el_file_noe == 1 && spec.el_file_frequency == 5 &&
                    spec.el_file_peeq == 0,
                "模态步 *EL FILE 应保存 S/E/NOE 与 FREQUENCY");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           buckle_step) < (int)sizeof(text),
                  "构造屈曲输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_buckle.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.has_buckle == 1 && spec.eigen_count == 2,
                "屈曲步应保存 *BUCKLE 模态数");
    EIGEN_CHECK(spec.node_print_u == 1 && spec.node_print_rot == 1 &&
                    spec.node_file_rot == 1 && spec.node_file_u == 0,
                "屈曲步应保存节点 U/ROT 输出请求");
    EIGEN_CHECK(spec.el_print_s == 1 && spec.el_print_e == 1 &&
                    spec.el_file_s == 1 && spec.el_file_e == 1 &&
                    spec.el_file_noe == 1,
                "屈曲步应保存单元 S/E 输出请求");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           zero_step) < (int)sizeof(text),
                  "构造 FREQUENCY=0 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_zero.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 0 && spec.node_print_rot == 0 &&
                    spec.el_print_s == 0 && spec.el_print_e == 0 &&
                    spec.node_file_u == 0 && spec.el_file_s == 0,
                "FREQUENCY=0 空块应允许并关闭输出分量");
    EIGEN_CHECK(spec.node_print_frequency == 0.0 &&
                    spec.el_print_frequency == 0.0 &&
                    spec.node_file_frequency == 1 &&
                    spec.el_file_frequency == 1,
                "FREQUENCY=0 应保存零打印频率并保持文件输出默认频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           preload_reset) < (int)sizeof(text),
                  "构造预载后频率步复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&result);
    status = parse_eigen_case("eigen_output_parser_reset.inp", text, &model,
                              &spec, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.has_frequency == 1 && spec.has_static == 0,
                "第二分析步应切换为频率分析");
    EIGEN_CHECK(spec.node_print_u == 0 && spec.node_print_rot == 0 &&
                    spec.node_file_u == 0 && spec.node_file_rot == 0 &&
                    spec.el_print_s == 0 && spec.el_print_e == 0 &&
                    spec.el_file_s == 0 && spec.el_file_e == 0,
                "第二分析步开始应复位全部输出分量请求");
    EIGEN_CHECK(spec.node_print_frequency == 1.0 &&
                    spec.el_print_frequency == 1.0 &&
                    spec.node_file_frequency == 1 &&
                    spec.el_file_frequency == 1 &&
                    spec.node_print_nset[0] == '\0' &&
                    spec.el_print_elset[0] == '\0',
                "第二分析步开始应复位输出频率与集合过滤");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < (int)(sizeof(error_blocks) / sizeof(error_blocks[0]));
         ++i) {
        EIGEN_CHECK(snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n%s"
                             "*END STEP\n",
                             truss_base, error_blocks[i]) <
                        (int)sizeof(text),
                    "构造模态输出错误输入失败");
        snprintf(name, sizeof(name), "eigen_output_parser_err_%d.inp", i);
        EIGEN_CHECK(eigen_expect_error(name, text, error_messages[i]),
                    "模态输出未支持分量/选项/集合/频率应明确报错");
    }
}

/*
 * 检查阶段43：模态与屈曲振型的 U/ROT/S/E 数值输出。覆盖单自由度桁架解析
 * 应力/应变、多模态输出数量与 FREQUENCY 过滤、NSET/ELSET 过滤、屈曲模态
 * U/S/E、S/E 与同一振型向量作静力位移时的线性单元结果一致性，以及
 * FREQUENCY=0 关闭逐模态输出。
 */
static void test_eigen_output_numerical(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*NSET,NSET=N2\n2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const truss_full_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=N2\nU,ROT\n"
        "*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n"
        "*EL FILE\nS,E\n"
        "*END STEP\n";
    static const char *const beam_filter_step =
        "*STEP\n*FREQUENCY\n4\n"
        "*NODE PRINT,FREQUENCY=2\nU\n"
        "*EL PRINT,FREQUENCY=3\nS\n"
        "*END STEP\n";
    static const char *const chain_base =
        "*NODE\n1,0,0,0\n2,1.2,0,0\n3,2.7,0,0\n4,3.5,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n3,3,4\n"
        "*ELSET,ELSET=E1\n1\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n4,2,3\n"
        "*STEP\n*FREQUENCY\n2\n"
        "*EL PRINT,ELSET=E1\nS\n"
        "*NODE PRINT\nU\n"
        "*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n"
        "*END STEP\n";
    static const char *const zero_print_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,FREQUENCY=0\nU\n"
        "*EL PRINT,FREQUENCY=0\nS\n"
        "*NODE FILE,FREQUENCY=0\nU\n"
        "*EL FILE,FREQUENCY=0\nS\n"
        "*END STEP\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    CcxStaticResult reference;
    char *dat;
    char *frd;
    int status;

    /* 单自由度桁架模态：U、ROT、积分点 S/E 与节点平均结果。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           truss_full_step) < (int)sizeof(text),
                  "构造桁架模态输出输入失败");
    status = run_eigen_case("eigen_output_truss.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "桁架模态数量错误");
    EIGEN_REQUIRE(result.mode_results != NULL,
                  "请求 S/E 输出后应计算模态单元结果");
    {
        double displacement = result.mode_shapes[1 * 6];
        double strain = 0.5 * displacement;
        double stress = 1000.0 * strain;
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        ccx_int modes[4];
        double values[3];
        double comps[6];
        size_t total_ip;
        size_t k;
        int identical = 1;

        EIGEN_REQUIRE(result.mode_results[0].element_ip_count[0] == 1,
                      "桁架单元应有 1 个积分点结果");
        EIGEN_CHECK(eigen_close(result.mode_results[0].element_strain[0],
                                strain, 1.0e-12) &&
                        eigen_close(result.mode_results[0].element_stress[0],
                                    stress, 1.0e-12),
                    "模态积分点应变/应力应等于振型轴向应变与 E*应变");
        EIGEN_CHECK(eigen_close(result.mode_results[0].nodal_stress[0],
                                stress, 1.0e-12) &&
                        eigen_close(result.mode_results[0].nodal_stress[6],
                                    stress, 1.0e-12),
                    "模态节点平均应力应等于单元轴向应力");
        EIGEN_CHECK(eigen_close(result.mode_results[0].element_axial_stress[0],
                                stress, 1.0e-12) &&
                        eigen_close(result.mode_results[0].element_axial_force[0],
                                    stress, 1.0e-12),
                    "模态桁架轴向应力与轴力应等于 E*应变与应力*面积");

        ccx_static_result_init(&reference);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, result.mode_shapes, &reference, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        total_ip = (size_t)reference.element_ip_offset[model.element_count];
        for (k = 0; k < total_ip * 6; ++k) {
            if (!eigen_close(reference.element_stress[k],
                             result.mode_results[0].element_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.element_strain[k],
                             result.mode_results[0].element_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        for (k = 0; k < (size_t)model.node_count * 6; ++k) {
            if (!eigen_close(reference.nodal_stress[k],
                             result.mode_results[0].nodal_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.nodal_strain[k],
                             result.mode_results[0].nodal_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        ccx_static_result_free(&reference);
        EIGEN_CHECK(identical,
                    "模态 S/E 应与同一振型向量作静力位移时完全一致");

        snprintf(base, sizeof(base), "%s/eigen_output_truss", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "模态输出 .frd 读取失败");

        EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                        strstr(dat, "      1   7.5000000E+02") != NULL,
                    "既有特征值输出表格式与第一阶特征值应保持不变");
        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1, "
                        "eigenvalue") == 1,
                    "DAT 位移块标题应含 NSET、模态号与特征值");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1",
                        0, &node_id, values) &&
                        node_id == 2 &&
                        eigen_close(values[0], displacement, 1.0e-5) &&
                        fabs(values[1]) < 1.0e-6 &&
                        fabs(values[2]) < 1.0e-6,
                    "DAT 位移块数值应等于振型平移分量并仅输出 NSET 节点");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set N2 and mode 1") ==
                        1,
                    "DAT 位移块应按 NSET 仅输出 1 个节点");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "rotations (rotx,roty,rotz) for set N2 and mode 1",
                        0, &node_id, values) &&
                        node_id == 2 && fabs(values[0]) < 1.0e-6 &&
                        fabs(values[1]) < 1.0e-6 &&
                        fabs(values[2]) < 1.0e-6,
                    "桁架振型 DAT 转角块应为零");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1") == 1,
                    "桁架应变块应仅有 1 行积分点结果");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0], strain, 1.0e-5) &&
                        fabs(comps[1]) < 1.0e-6,
                    "DAT 应变块 exx 应等于振型轴向应变");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0], stress, 1.0e-5) &&
                        fabs(comps[1]) < 1.0e-6,
                    "DAT 应力块 sxx 应等于 E*轴向应变");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 1 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 1 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 1,
                    "FRD 应含按请求的 DISP/ROT/STRESS/TOSTRAIN 各 1 个块");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_frd_mode_numbers(frd, modes, 4) == 1 &&
                        modes[0] == 1,
                    "FRD 模态步长头应含 MODAL 标识与模态 1");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  DISP        4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2 &&
                        eigen_close(values[0], displacement, 1.0e-4),
                    "FRD 位移振型数值应与既有模态输出一致");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  ROT         4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2 && fabs(values[0]) < 1.0e-6,
                    "FRD 转角振型块对桁架应为零");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  STRESS      6    1", 0,
                                       &node_id, comps, 6) &&
                        node_id == 1 &&
                        eigen_close(comps[0], stress, 1.0e-4) &&
                        fabs(comps[1]) < 1.0e-6,
                    "FRD 应力块应输出节点平均应力");
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  TOSTRAIN    6    1", 1,
                                       &node_id, comps, 6) &&
                        node_id == 2 &&
                        eigen_close(comps[0], strain, 1.0e-4),
                    "FRD 应变块应输出节点平均总应变");
        free(dat);
        free(frd);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 四阶悬臂梁模态：NODE PRINT/EL PRINT 的 FREQUENCY 过滤与模态块数量。 */
    status = run_beam_case("eigen_output_beam_filter.inp", beam_filter_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 4 && result.mode_results != NULL,
                  "悬臂梁模态结果或单元结果缺失");
    {
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        double values[3];
        double comps[6];

        snprintf(base, sizeof(base), "%s/eigen_output_beam_filter",
                 g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "梁模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "梁模态输出 .frd 读取失败");

        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode ") ==
                        2,
                    "NODE PRINT,FREQUENCY=2 应输出第 1、3 阶模态位移块");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 2,
                    "EL PRINT,FREQUENCY=3 应输出第 1、4 阶模态应力块");
        EIGEN_CHECK(strstr(dat, "and mode 1, eigenvalue") != NULL &&
                        strstr(dat, "and mode 3, eigenvalue") != NULL &&
                        strstr(dat, "and mode 4, eigenvalue") != NULL &&
                        strstr(dat, "and mode 2, eigenvalue") == NULL,
                    "模态块标题应按输出频率仅标识被选中的模态");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 1, "
                        "eigenvalue") == 9,
                    "梁模态位移块应输出全部 9 个节点");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 1, "
                        "eigenvalue",
                        8, &node_id, values) &&
                        node_id == 9 &&
                        eigen_close(values[0], result.mode_shapes[8 * 6],
                                    1.0e-5),
                    "梁模态位移块应输出节点 9 的振型平移分量");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_stress[0],
                                    1.0e-5),
                    "梁模态应力块应写出来自振型的单元应力");
        EIGEN_CHECK(strstr(frd, "1PMODE") == NULL,
                    "未请求 *NODE FILE/*EL FILE 时 FRD 不应写模态结果头");
        free(dat);
        free(frd);
        (void)status;
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两单元桁架链：EL PRINT,ELSET 过滤仅输出指定单元。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s", chain_base) <
                      (int)sizeof(text),
                  "构造多单元桁架输出输入失败");
    status = run_eigen_case("eigen_output_chain.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2 && result.mode_results != NULL,
                  "多单元桁架模态数量错误");
    {
        ccx_int element_id;
        ccx_int point;
        double comps[6];

        snprintf(base, sizeof(base), "%s/eigen_output_chain", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "桁架链模态输出 .dat 读取失败");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 2,
                    "两阶模态应各输出 1 个应力块");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set E1 and mode 1, eigenvalue") == 1,
                    "EL PRINT,ELSET=E1 应仅输出集合内单元 1 的积分点");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set E1 and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1,
                    "ELSEL 过滤后的应力块应只包含单元 1");
        EIGEN_CHECK(eigen_count_text(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode ") ==
                        2,
                    "两阶模态应各输出 1 个位移块");
        EIGEN_CHECK(eigen_dat_block_rows(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 2, "
                        "eigenvalue") == 4,
                    "未设置 NSET 时位移块应输出全部 4 个节点");
        free(dat);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31 悬臂屈曲模态：U/S/E 输出与屈曲因子块标题。 */
    status = run_beam_case("eigen_output_buckle.inp", buckle_step, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.is_buckling && result.mode_count == 1 &&
                      result.mode_results != NULL,
                  "屈曲模态结果或单元结果缺失");
    {
        ccx_int node_id;
        ccx_int modes[4];
        double values[3];
        size_t k;
        int identical = 1;

        ccx_static_result_init(&reference);
        status = ccx_analysis_evaluate_linear_results(
            &model, &spec, result.mode_shapes, &reference, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        for (k = 0; k < (size_t)reference.element_ip_offset[model.element_count]
                                * 6;
             ++k) {
            if (!eigen_close(reference.element_stress[k],
                             result.mode_results[0].element_stress[k],
                             1.0e-14) ||
                !eigen_close(reference.element_strain[k],
                             result.mode_results[0].element_strain[k],
                             1.0e-14)) {
                identical = 0;
            }
        }
        ccx_static_result_free(&reference);
        EIGEN_CHECK(identical,
                    "屈曲模态 S/E 应与同一振型向量作静力位移时一致");

        snprintf(base, sizeof(base), "%s/eigen_output_buckle", g_eigen_workdir);
        status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                                &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        dat = eigen_read_text(dat_path);
        EIGEN_REQUIRE(dat != NULL, "屈曲模态输出 .dat 读取失败");
        frd = eigen_read_text(frd_path);
        EIGEN_REQUIRE(frd != NULL, "屈曲模态输出 .frd 读取失败");
        EIGEN_CHECK(strstr(dat,
                           "B U C K L I N G   F A C T O R   O U T P U T") !=
                        NULL,
                    "既有屈曲因子输出表应保持不变");
        EIGEN_CHECK(strstr(dat, "BUCKLING FACTOR") != NULL &&
                        strstr(dat, "and mode 1, buckling factor") != NULL,
                    "屈曲模态块标题应含屈曲因子");
        EIGEN_CHECK(eigen_dat_node_row(
                        dat, "displacements (vx,vy,vz) for set ALL and mode 1",
                        8, &node_id, values) &&
                        node_id == 9 &&
                        eigen_close(values[0], result.mode_shapes[8 * 6],
                                    1.0e-5),
                    "屈曲模态位移块应输出振型平移分量");
        EIGEN_CHECK(eigen_count_text(dat, "stresses (elem") == 1 &&
                        eigen_count_text(dat, "strains (elem") == 1,
                    "屈曲模态应各输出 1 个应力/应变块");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_frd_mode_numbers(frd, modes, 4) == 1 &&
                        modes[0] == 1,
                    "屈曲模态 FRD 头应标注 MODAL 与模态 1");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 1 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 1 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 0,
                    "屈曲 FRD 应含 DISP/STRESS/TOSTRAIN 且未请求 ROT 时不写 ROT");
        free(dat);
        free(frd);
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* FREQUENCY=0 的非空打印块按约定关闭逐模态输出，且不计算 S/E 数组。 */
    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                           zero_print_step) < (int)sizeof(text),
                  "构造 FREQUENCY=0 模态输出输入失败");
    status = run_eigen_case("eigen_output_zero_print.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_u == 1 && spec.el_print_s == 1 &&
                    spec.node_file_u == 1 && spec.el_file_s == 1 &&
                    spec.node_print_frequency == 0.0 &&
                    spec.el_print_frequency == 0.0 &&
                    spec.node_file_frequency == 0 &&
                    spec.el_file_frequency == 0,
                "FREQUENCY=0 应保存分量请求与零输出频率");
    EIGEN_CHECK(result.mode_results == NULL,
                "输出频率为零时不应计算模态单元结果数组");
    snprintf(base, sizeof(base), "%s/eigen_output_zero_print",
             g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "FREQUENCY=0 模态输出 .dat 读取失败");
    EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                    strstr(dat, "displacements (vx,vy,vz)") == NULL &&
                    strstr(dat, "stresses (elem") == NULL,
                "FREQUENCY=0 时应保留特征值表但不写 U/S 模态块");
    free(dat);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "FREQUENCY=0 模态输出 .frd 读取失败");
    EIGEN_CHECK(strstr(frd, "1PMODE") == NULL &&
                    strstr(frd, " -4  DISP") == NULL,
                "FREQUENCY=0 时 FRD 不应写模态步头与振型块");
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查阶段43：多模态 .dat/.frd 的模态块顺序、数量与数值。悬臂梁两阶模态
 * 同时请求 U/ROT/S/E，检查每模态标题和 U、ROT、E、S 块顺序，FRD 每模态
 * DISP、ROT、STRESS、TOSTRAIN 顺序与第二阶振型数值。
 */
static void test_eigen_output_blocks(void)
{
    static const char *const block_step =
        "*STEP\n*FREQUENCY\n2\n"
        "*NODE PRINT\nU,ROT\n"
        "*EL PRINT\nS,E\n"
        "*NODE FILE\nU,ROT\n"
        "*EL FILE\nS,E\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char *dat;
    char *frd;
    const char *p_u;
    const char *p_r;
    const char *p_e;
    const char *p_s;
    const char *p_u2;
    int status;

    status = run_beam_case("eigen_output_blocks.inp", block_step, &model,
                           &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2 && result.mode_results != NULL,
                  "两阶悬臂梁模态或单元结果缺失");
    snprintf(base, sizeof(base), "%s/eigen_output_blocks", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "模态块测试 .dat 读取失败");
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "模态块测试 .frd 读取失败");

    EIGEN_CHECK(eigen_count_text(dat, "M O D E") == 2,
                "DAT 应每个模态输出 1 个模态标题");
    p_u = strstr(dat, "displacements (vx,vy,vz) for set ALL and mode 1, "
                      "eigenvalue");
    p_r = strstr(dat, "rotations (rotx,roty,rotz) for set ALL and mode 1, "
                      "eigenvalue");
    p_e = strstr(dat, "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                      "for set ALL and mode 1, eigenvalue");
    p_s = strstr(dat, "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                      "for set ALL and mode 1, eigenvalue");
    p_u2 = strstr(dat, "displacements (vx,vy,vz) for set ALL and mode 2, "
                       "eigenvalue");
    EIGEN_CHECK(p_u != NULL && p_r != NULL && p_e != NULL && p_s != NULL &&
                    p_u2 != NULL && p_u < p_r && p_r < p_e && p_e < p_s &&
                    p_s < p_u2,
                "DAT 模态 1 块顺序应为 U、ROT、E、S 且随后为模态 2");
    EIGEN_CHECK(eigen_dat_block_rows(
                    dat, "displacements (vx,vy,vz) for set ALL and mode 1, "
                         "eigenvalue") == 9 &&
                    eigen_dat_block_rows(
                        dat, "rotations (rotx,roty,rotz) for set ALL and "
                             "mode 1, eigenvalue") == 9 &&
                    eigen_dat_block_rows(
                        dat, "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,"
                             "eyz) for set ALL and mode 1, eigenvalue") == 8 &&
                    eigen_dat_block_rows(
                        dat, "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,"
                             "syz) for set ALL and mode 1, eigenvalue") == 8,
                "DAT 位移/转角块应含 9 个节点，应变/应力块应含 8 个单元积分点");
    {
        ccx_int node_id;
        ccx_int element_id;
        ccx_int point;
        double values[3];
        double comps[6];
        size_t global_dof_count = (size_t)model.node_count * 6;

        EIGEN_CHECK(eigen_dat_node_row(
                        dat,
                        "displacements (vx,vy,vz) for set ALL and mode 2, "
                        "eigenvalue",
                        1, &node_id, values) &&
                        node_id == 2 &&
                        eigen_close(
                            values[0],
                            result.mode_shapes[global_dof_count + 1 * 6],
                            1.0e-5) &&
                        eigen_close(
                            values[1],
                            result.mode_shapes[global_dof_count + 1 * 6 + 1],
                            1.0e-5),
                    "DAT 模态 2 位移块应等于第二阶振型");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_strain[0],
                                    1.0e-5),
                    "DAT 应变块应等于振型对应的单元应变");
        EIGEN_CHECK(eigen_dat_element_row(
                        dat,
                        "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz) "
                        "for set ALL and mode 1, eigenvalue",
                        0, &element_id, &point, comps) &&
                        element_id == 1 && point == 1 &&
                        eigen_close(comps[0],
                                    result.mode_results[0].element_stress[0],
                                    1.0e-5),
                    "DAT 应力块应等于振型对应的单元应力");
        EIGEN_CHECK(eigen_count_text(frd, " -4  DISP        4    1") == 2 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 2 &&
                        eigen_count_text(frd, " -4  STRESS      6    1") == 2 &&
                        eigen_count_text(frd, " -4  TOSTRAIN    6    1") == 2,
                    "FRD 应每个模态各写出 DISP/ROT/STRESS/TOSTRAIN");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 2 &&
                        eigen_frd_mode_numbers(frd, (ccx_int[4]){0, 0, 0, 0},
                                               4) == 2,
                    "FRD 应有两个模态步长头");
        {
            ccx_int modes[4] = {0, 0, 0, 0};

            eigen_frd_mode_numbers(frd, modes, 4);
            EIGEN_CHECK(modes[0] == 1 && modes[1] == 2,
                        "FRD 1PMODE 应依次标识模态 1 和模态 2");
        }
        {
            const char *first_disp = strstr(frd, " -4  DISP        4    1");
            const char *first_rot = strstr(frd, " -4  ROT         4    1");
            const char *first_stress = strstr(frd, " -4  STRESS      6    1");
            const char *first_strain = strstr(frd, " -4  TOSTRAIN    6    1");
            const char *second_disp;

            second_disp = (first_disp != NULL)
                              ? strstr(first_disp + 1, " -4  DISP        4    1")
                              : NULL;
            EIGEN_CHECK(first_disp != NULL && first_rot != NULL &&
                            first_stress != NULL && first_strain != NULL &&
                            second_disp != NULL && first_disp < first_rot &&
                            first_rot < first_stress &&
                            first_stress < first_strain &&
                            first_strain < second_disp,
                        "FRD 模态 1 块顺序应为 DISP、ROT、STRESS、TOSTRAIN 且随后为模态 2");
        }
        EIGEN_CHECK(eigen_frd_node_row(frd, " -4  DISP        4    1", 1,
                                       &node_id, values, 3) &&
                        node_id == 2,
                    "FRD 第一阶模态位移块应含节点 2");
        /* 第二阶模态的 DISP 块为文件中第二个 DISP 标题之后的数据。 */
        {
            const char *first_disp = strstr(frd, " -4  DISP        4    1");
            const char *second_disp =
                (first_disp != NULL)
                    ? strstr(first_disp + 1, " -4  DISP        4    1")
                    : NULL;
            const char *cursor;
            int found = 0;

            if (second_disp != NULL) {
                cursor = strchr(second_disp, '\n');
                while (cursor != NULL && *cursor != '\0') {
                    if (cursor[0] == ' ' && cursor[1] == '-' &&
                        cursor[2] == '1') {
                        double row[3];
                        ccx_int row_node = 0;
                        int consumed = 0;

                        if (sscanf(cursor, " -1%" SCNd64 "%n", &row_node,
                                   &consumed) == 1 && row_node == 9) {
                            const char *number = cursor + consumed;
                            int k;

                            for (k = 0; k < 3; ++k) {
                                char *end = NULL;
                                row[k] = strtod(number, &end);
                                number = end;
                            }
                            found = eigen_close(
                                row[0],
                                result.mode_shapes[global_dof_count + 8 * 6],
                                1.0e-4);
                            break;
                        }
                    }
                    if (cursor[0] == ' ' && cursor[1] == '-' &&
                        cursor[2] == '3') {
                        break;
                    }
                    cursor = strchr(cursor, '\n');
                    if (cursor != NULL) {
                        ++cursor;
                    }
                }
            }
            EIGEN_CHECK(found,
                        "FRD 第二阶模态位移块数值应等于第二阶振型");
        }
    }
    free(dat);
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}


/*
 * 写出带端部刚性体的 8 单元 B31 悬臂梁输入文件并解析。
 * name：文件名；step_block：分析步文本；ref_x：REF NODE 的 x 坐标；
 * model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或解析失败返回相应错误码。
 */
static int parse_beam_rigid_case(const char *name, const char *step_block,
                                 double ref_x, CcxModel *model,
                                 CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;
    int i;

    length = snprintf(path, sizeof(path), "%s/%s", g_eigen_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入文件写入失败");
        return error->code;
    }
    fprintf(file, "*NODE\n");
    for (i = 0; i < 9; ++i) {
        fprintf(file, "%d, %.10f, 0.0, 0.0\n", i + 1, i * 0.125);
    }
    fprintf(file, "10, %.10f, 0.0, 0.0\n11, 10.0, 20.0, 30.0\n", ref_x);
    fprintf(file, "*ELEMENT, TYPE=B31, ELSET=EALL\n");
    for (i = 0; i < 8; ++i) {
        fprintf(file, "%d, %d, %d\n", i + 1, i + 1, i + 2);
    }
    fprintf(file,
            "*NSET,NSET=TIP\n9\n"
            "*MATERIAL, NAME=MAT\n*ELASTIC\n1000.0, 0.3\n"
            "*DENSITY\n1.0\n"
            "*BEAM SECTION, ELSET=EALL, MATERIAL=MAT, SECTION=RECT\n"
            "0.1, 0.1\n0.0, 1.0, 0.0\n"
            "*BOUNDARY\n1, 1, 6\n"
            "*RIGID BODY,NSET=TIP,REF NODE=10,ROT NODE=11\n%s",
            step_block);
    if (ferror(file) || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "梁刚性体测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个带端部刚性体的 B31 悬臂梁模态或屈曲算例。
 * name：文件名；step_block：分析步文本；ref_x：REF NODE 的 x 坐标；
 * model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_beam_rigid_case(const char *name, const char *step_block,
                               double ref_x, CcxModel *model,
                               CcxAnalysisSpec *spec, CcxEigenResult *result,
                               CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_eigen_result_init(result);
    status = parse_beam_rigid_case(name, step_block, ref_x, model, spec,
                                   error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(model, spec, result, error);
    }
    return status;
}

/*
 * 检查带转动自由度从节点的 *RIGID BODY 模态、屈曲、预载和壳纯刚体转动
 * 解析频率、预载等价性与振型方程。
 */
static void test_rigid_body_rotational_eigen(void)
{
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n10, 1, -0.05\n*END STEP\n";
    static const char *const preload_frequency_step =
        "*STEP\n*STATIC\n*CLOAD\n10, 1, 100.0\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const preload_buckle_step =
        "*STEP\n*STATIC\n*CLOAD\n10, 1, -0.01\n*END STEP\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n10, 1, -0.05\n*END STEP\n";
    static const char *const plain_buckle_step =
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const plain_preload_frequency_step =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, 100.0\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plain_preload_buckle_step =
        "*STEP\n*STATIC\n*CLOAD\n9, 1, -0.01\n*END STEP\n"
        "*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n9, 1, -0.05\n*END STEP\n";
    static const char *const shell_rotation_modal =
        "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "5,0,0,0\n6,0,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n2,6\n"
        "*NSET,NSET=ALLS\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
        "*BOUNDARY\n5,1,3\n6,2,3\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double base_omega;
    double base_buckle;
    double base_preload_omega;
    double base_preload_buckle;
    double expected_frequency = 3.2096681251501926;
    double expected_buckling = 0.020561675835602835 / 0.05;
    double max_residual;
    ccx_int tip;
    ccx_int rot;
    ccx_int ref;
    int status;
    size_t i;
    int t;

    /* 普通 B31 悬臂基线。 */
    status = run_beam_case("rb_rot_plain_freq.inp", frequency_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "普通梁模态数量错误");
    base_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_buckle.inp", plain_buckle_step,
                           &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "普通梁屈曲结果数量错误");
    base_buckle = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_preload_freq.inp",
                           plain_preload_frequency_step, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    base_preload_omega = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_beam_case("rb_rot_plain_preload_buckle.inp",
                           plain_preload_buckle_step, &model, &spec,
                           &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    base_preload_buckle = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 端部梁节点刚性体（REF 位于端部 r=0）：频率与普通梁一致且满足方程。 */
    status = run_beam_rigid_case("rb_rot_beam_freq.inp", frequency_step,
                                 1.0, &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体模态数量错误");
    EIGEN_CHECK(result.free_dof_count == 48,
                "梁端单节点刚性体应保持 48 个自由方程");
    EIGEN_CHECK(fabs(result.omegas[0] - base_omega) <
                    1.0e-8 * base_omega,
                "梁端刚性体频率应与普通梁一致");
    EIGEN_CHECK(fabs(result.omegas[0] - expected_frequency) /
                    expected_frequency < 0.01,
                "梁端刚性体一阶角频率应接近 Euler 梁解析解");
    tip = ccx_model_find_node(&model, 9);
    ref = ccx_model_find_node(&model, 10);
    rot = ccx_model_find_node(&model, 11);
    {
        double scale = 0.0;

        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            if (fabs(result.mode_shapes[i]) > scale) {
                scale = fabs(result.mode_shapes[i]);
            }
        }
        EIGEN_CHECK(scale > 1.0e-12, "梁端刚性体模态振型不应为零");
        for (i = 0; i < 3; ++i) {
            EIGEN_CHECK(fabs(result.mode_shapes[tip * 6 + 3 + i] -
                             result.mode_shapes[rot * 6 + i]) <
                            1.0e-8 * (scale > 1.0 ? scale : 1.0),
                        "梁端节点转角振型应等于 ROT 广义转角");
            EIGEN_CHECK(fabs(result.mode_shapes[tip * 6 + i] -
                             result.mode_shapes[ref * 6 + i]) <
                            1.0e-8 * (scale > 1.0 ? scale : 1.0),
                        "r=0 时梁端节点平移振型应等于 REF 平移");
        }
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
        EIGEN_CHECK(max_residual < 1.0e-8 * (scale > 1.0 ? scale : 1.0),
                    "梁刚性体模态振型应精确满足平移与转动约束方程");
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* REF 位于原点（r=(1,0,0)）：特征值不变且振型满足方程。 */
    status = run_beam_rigid_case("rb_rot_beam_offset_ref.inp",
                                 frequency_step, 0.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "偏移 REF 梁刚性体模态数量错误");
    EIGEN_CHECK(fabs(result.omegas[0] - base_omega) <
                    1.0e-8 * base_omega,
                "REF 偏移不改变梁刚性体模态频率");
    {
        double scale = 0.0;

        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            if (fabs(result.mode_shapes[i]) > scale) {
                scale = fabs(result.mode_shapes[i]);
            }
        }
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
        EIGEN_CHECK(max_residual < 1.0e-8 * (scale > 1.0 ? scale : 1.0),
                    "偏移 REF 梁刚性体振型仍应满足全部约束方程");
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体屈曲因子应与普通梁一致并接近 Euler 解析值。 */
    status = run_beam_rigid_case("rb_rot_beam_buckle.inp", buckle_step, 1.0,
                                 &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "梁端刚性体屈曲结果数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - base_buckle) <
                    1.0e-7 * base_buckle,
                "梁端刚性体屈曲因子应与普通梁一致");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_buckling) /
                    expected_buckling < 0.01,
                "梁端刚性体屈曲因子应接近 Euler 压杆解析解");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体静力预载后模态频率应与普通梁预载一致。 */
    status = run_beam_rigid_case("rb_rot_beam_preload_freq.inp",
                                 preload_frequency_step, 1.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体预载模态数量错误");
    EIGEN_CHECK(fabs(result.omegas[0] - base_preload_omega) <
                    1.0e-7 * base_preload_omega,
                "梁端刚性体预载模态频率应与普通梁预载一致");
    EIGEN_CHECK(result.omegas[0] > 2.0 * base_omega,
                "梁端刚性体轴向拉伸预载应提高模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 梁端刚性体预载后屈曲因子应与普通梁预载屈曲一致。 */
    status = run_beam_rigid_case("rb_rot_beam_preload_buckle.inp",
                                 preload_buckle_step, 1.0, &model, &spec,
                                 &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "梁端刚性体预载屈曲数量错误");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - base_preload_buckle) <
                    1.0e-6 * fabs(base_preload_buckle),
                "梁端刚性体预载屈曲因子应与普通梁一致");
    EIGEN_CHECK(fabs(result.eigenvalues[0] -
                     (base_buckle - 0.2)) < 1.0e-6,
                "梁端刚性体预载为参考载荷 20% 时屈曲因子应减少 0.2");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳全节点刚体转动解析模态：ω²=k/(ρt∫y²dA+ρt³A/12)。 */
    status = run_eigen_case("rb_rot_shell_modal.inp", shell_rotation_modal,
                            &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "壳刚体转动模态数量错误");
    EIGEN_CHECK(result.free_dof_count == 1,
                "壳纯刚体转动模型应只有一个自由转动方程");
    {
        double mass = 2.0 * 0.1 / 3.0 + 2.0 * 0.001 / 12.0;
        double expected = 100.0 / mass;

        EIGEN_CHECK(fabs(result.eigenvalues[0] - expected) <
                        1.0e-6 * expected,
                    "壳刚体转动特征值应等于弹簧刚度除以平动与转动惯量");
        rot = ccx_model_find_node(&model, 6);
        {
            double q = result.mode_shapes[rot * 6 + 0];
            ccx_int node1 = ccx_model_find_node(&model, 1);
            ccx_int node3 = ccx_model_find_node(&model, 3);
            ccx_int node4 = ccx_model_find_node(&model, 4);

            EIGEN_CHECK(fabs(result.mode_shapes[node1 * 6 + 2]) < 1.0e-12 &&
                            fabs(result.mode_shapes[node3 * 6 + 2] - q) <
                                1.0e-12 &&
                            fabs(result.mode_shapes[node4 * 6 + 2] - q) <
                                1.0e-12,
                        "壳刚体转动振型位移应等于 q×r");
            EIGEN_CHECK(fabs(result.mode_shapes[node3 * 6 + 3] - q) <
                                1.0e-12 &&
                            fabs(result.mode_shapes[node4 * 6 + 4]) <
                                1.0e-12,
                        "壳刚体转动振型转角应等于广义转角 q");
        }
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);


    /* 壳单角节点刚性体与等价无刚性体模型的模态、屈曲和预载频率一致。 */
    {
        static const char *const plain_prefix =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
            "*BOUNDARY\n1,1,6\n4,1,6\n";
        static const char *const rigid_prefix =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,1,1,0\n6,10,20,30\n"
            "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
            "*NSET,NSET=ONE\n3\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
            "*BOUNDARY\n1,1,6\n4,1,6\n"
            "*RIGID BODY,NSET=ONE,REF NODE=5,ROT NODE=6\n";
        static const char *const shell_frequency_step =
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const shell_plain_preload_step =
            "*STEP\n*STATIC\n*CLOAD\n3,1,20.\n*END STEP\n"
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        static const char *const shell_rigid_preload_step =
            "*STEP\n*STATIC\n*CLOAD\n5,1,20.\n*END STEP\n"
            "*STEP\n*FREQUENCY\n1\n*END STEP\n";
        double plain_value[2] = {0.0, 0.0};
        double rigid_value[2] = {0.0, 0.0};
        const char *plain_steps[2] = {
            shell_frequency_step, shell_plain_preload_step
        };
        const char *rigid_steps[2] = {
            shell_frequency_step, shell_rigid_preload_step
        };
        int which;

        for (which = 0; which < 2; ++which) {
            snprintf(text, sizeof(text), "%s%s", plain_prefix,
                     plain_steps[which]);
            status = run_eigen_case("rb_rot_shell_plain.inp", text, &model,
                                    &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count == 1,
                          "普通壳等价模型应返回 1 个结果");
            plain_value[which] = (which == 0)
                                     ? result.omegas[0]
                                     : result.eigenvalues[0];
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);

            snprintf(text, sizeof(text), "%s%s", rigid_prefix,
                     rigid_steps[which]);
            status = run_eigen_case("rb_rot_shell_rigid.inp", text, &model,
                                    &spec, &result, &error);
            EIGEN_REQUIRE(status == CCX_OK, error.message);
            EIGEN_REQUIRE(result.mode_count == 1,
                          "壳单角刚性体模型应返回 1 个结果");
            rigid_value[which] = (which == 0)
                                     ? result.omegas[0]
                                     : result.eigenvalues[0];
            ccx_eigen_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        EIGEN_CHECK(fabs(rigid_value[0] - plain_value[0]) <
                        1.0e-8 * fabs(plain_value[0]) &&
                        fabs(plain_value[0]) > 0.0,
                    "壳单角刚性体模态频率应与等价无刚性体模型一致");
        EIGEN_CHECK(fabs(rigid_value[1] - plain_value[1]) <
                        1.0e-7 * fabs(plain_value[1]) &&
                        fabs(plain_value[1]) > 0.0,
                    "壳单角刚性体预载模态频率应与等价无刚性体模型一致");
    }
}

/*
 * 检查 *KINEMATIC 转动/组合耦合在模态、屈曲振型和模态 ROT 输出中的行为。
 */
static void test_kinematic_rotational_eigen(void)
{
    static const char *const b31_rot_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    static const char *const b31_rot_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const b31_combined_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n";
    static const char *const b31_combined_plain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const frequency_step =
        "*STEP\n*FREQUENCY\n3\n*END STEP\n";
    static const char *const frequency_one_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const output_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=NALL\nROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    char text[4096];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char *dat;
    char *frd;
    double scale;
    int mode;
    int axis;
    int status;

    /* 纯转动耦合 B31 模态自由度、特征值及振型耦合关系。 */
    snprintf(text, sizeof(text), "%s%s", b31_rot_plain, frequency_step);
    status = run_eigen_case("kin_rot_eigen_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 3, "直接 B31 模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_rot_prefix, frequency_step);
    status = run_eigen_case("kin_rot_eigen.inp", text, &model, &spec, &result,
                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 3, "耦合 B31 模态数量错误");
    EIGEN_CHECK(result.free_dof_count == reference.free_dof_count &&
                    result.free_dof_count == 6,
                "纯转动耦合应激活参考节点 3 个转动自由度并保持 6 个自由方程");
    for (mode = 0; mode < 3; ++mode) {
        EIGEN_CHECK(fabs(result.eigenvalues[mode] -
                          reference.eigenvalues[mode]) <=
                        1.0e-8 * fmax(fabs(reference.eigenvalues[mode]), 1.0),
                    "转动耦合 B31 特征值应与直接模型一致");
    }
    for (mode = 0; mode < result.mode_count; ++mode) {
        const double *shape =
            &result.mode_shapes[(size_t)mode * (size_t)model.node_count * 6];
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 3; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "每阶转动耦合振型应满足表面节点转角等于参考节点转角");
    }
    ccx_eigen_result_free(&reference);
    /* 模态 ROT 输出：DAT 与 FRD 都应按模态写出耦合节点与参考节点转角。 */
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_rot_prefix, output_step);
    status = run_eigen_case("kin_rot_eigen_output.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "耦合模态输出模型应返回 1 阶");
    snprintf(base, sizeof(base), "%s/kin_rot_eigen_output", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "耦合模态 .dat 读取失败");
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(frd != NULL, "耦合模态 .frd 读取失败");
    {
        static const char *const dat_header =
            "rotations (rotx,roty,rotz) for set NALL and mode 1, eigenvalue";
        ccx_int node_id;
        double values[3];
        double ref_values[3];
        double frd_values[3];
        double frd_ref_values[3];

        EIGEN_CHECK(eigen_count_text(dat, "M O D E") == 1 &&
                        eigen_dat_node_row(dat, dat_header, 1, &node_id,
                                           values) &&
                        node_id == 2 &&
                        eigen_dat_node_row(dat, dat_header, 2, &node_id,
                                           ref_values) &&
                        node_id == 3 &&
                        eigen_close(values[0], ref_values[0], 1.0e-10) &&
                        eigen_close(values[1], ref_values[1], 1.0e-10) &&
                        eigen_close(values[2], ref_values[2], 1.0e-10) &&
                        fabs(values[1]) > 1.0e-12,
                    "耦合模态 DAT ROT 块应写出相等且非零的表面/参考节点转角");
        EIGEN_CHECK(eigen_count_text(frd, "MODAL") == 1 &&
                        eigen_count_text(frd, " -4  ROT         4    1") == 1 &&
                        eigen_frd_node_row(frd, " -4  ROT         4    1", 1,
                                           &node_id, frd_values, 3) &&
                        node_id == 2 &&
                        eigen_frd_node_row(frd, " -4  ROT         4    1", 2,
                                           &node_id, frd_ref_values, 3) &&
                        node_id == 3 &&
                        eigen_close(frd_values[0], frd_ref_values[0], 1.0e-8) &&
                        eigen_close(frd_values[1], frd_ref_values[1], 1.0e-8) &&
                        eigen_close(frd_values[2], frd_ref_values[2], 1.0e-8),
                    "耦合模态 FRD ROT 块应写出相等且非零的表面/参考节点转角");
    }
    free(dat);
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 组合 1～6 耦合模态频率与屈曲因子应与直接模型一致。 */
    snprintf(text, sizeof(text), "%s%s", b31_combined_plain,
             frequency_one_step);
    status = run_eigen_case("kin_comb_eigen_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1, "直接组合模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", b31_combined_prefix,
             frequency_one_step);
    status = run_eigen_case("kin_comb_eigen.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "组合耦合模态数量错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    eigen_close(result.omegas[0], reference.omegas[0], 1.0e-8),
                "组合平移+转动耦合模态频率应与直接模型一致");
    {
        const double *shape = result.mode_shapes;
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 0; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "组合耦合模态振型应满足表面节点平移与转动等于参考节点");
    }
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 组合耦合屈曲因子与屈曲模态。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n2,1,-0.05\n*END STEP\n",
             b31_combined_plain);
    status = run_eigen_case("kin_comb_buckle_direct.inp", text, &model, &spec,
                            &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.is_buckling && reference.mode_count == 1,
                  "直接组合屈曲结果数量或标志错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1,1.e-8\n*CLOAD\n3,1,-0.05\n*END STEP\n",
             b31_combined_prefix);
    status = run_eigen_case("kin_comb_buckle.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.is_buckling && result.mode_count == 1,
                  "组合耦合屈曲结果数量或标志错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    result.eigenvalues[0] > 0.0,
                "组合耦合屈曲因子应与直接模型一致且为正");
    {
        const double *shape = result.mode_shapes;
        double difference = 0.0;

        scale = 0.0;
        for (axis = 0; axis < model.node_count * 6; ++axis) {
            if (fabs(shape[axis]) > scale) {
                scale = fabs(shape[axis]);
            }
        }
        for (axis = 0; axis < 6; ++axis) {
            double d = fabs(shape[1 * 6 + axis] - shape[2 * 6 + axis]);
            if (d > difference) {
                difference = d;
            }
        }
        EIGEN_CHECK(scale > 1.0e-12 && difference <= 1.0e-8 * scale,
                    "组合耦合屈曲振型应满足表面节点平移与转动等于参考节点");
    }
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 线性静力预载后接模态：转动/组合耦合与直接模型一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n2,1,-0.05\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n",
             b31_combined_plain);
    status = run_eigen_case("kin_comb_preload_direct.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1, "直接预载模态数量错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,1,-0.05\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n",
             b31_combined_prefix);
    status = run_eigen_case("kin_comb_preload.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "组合耦合预载模态数量错误");
    EIGEN_CHECK(eigen_close(result.eigenvalues[0], reference.eigenvalues[0],
                            1.0e-8) &&
                    result.eigenvalues[0] > 0.0,
                "线性静力预载后组合耦合模态应与直接模型一致");
    ccx_eigen_result_free(&result);
    ccx_eigen_result_free(&reference);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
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
static void test_mass_eigen(void)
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
 * 检查各向异性/正交各向异性三维实体模态、预载模态和屈曲路径使用对应刚度矩阵。
 */
static void test_anisotropic_eigen(void)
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
    static const char *const aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "1000,0,1000,0,0,1000,0,0,0,500,0,0,0,0,500,0,0,0,0,0,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const stiff_aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
        "2000,0,2000,0,0,2000,0,0,0,1000,0,0,0,0,1000,0,0,0,0,0,1000\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,0,1000,0,0,1000,500,500,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n*BOUNDARY\nBOT,1,6\n";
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
    CcxError error;
    char text[4096];
    double omega_iso;
    double omega_aniso;
    double omega_pre_iso;
    double omega_pre_aniso;
    double lambda_aniso;
    double lambda_buckle_iso;
    double lambda_buckle_aniso;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性参考应返回一个模态");
    omega_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向异性立方体应返回一个模态");
    omega_aniso = result.omegas[0];
    lambda_aniso = result.eigenvalues[0];
    EIGEN_CHECK(fabs(omega_aniso - omega_iso) <=
                    1.0e-8 * fabs(omega_iso),
                "各向异性各向同性退化模态频率应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, ortho_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_ortho.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "正交各向异性立方体应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - omega_iso) <=
                    1.0e-8 * fabs(omega_iso),
                "正交各向异性退化模态频率应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, stiff_aniso_material,
             step_frequency);
    status = run_eigen_case("aniso_eigen_stiff.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "刚度加倍各向异性立方体应返回模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 2.0 * lambda_aniso) <=
                    1.0e-6 * fabs(2.0 * lambda_aniso),
                "各向异性刚度加倍应使特征值加倍");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material,
             step_preload);
    status = run_eigen_case("aniso_eigen_pre_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向同性预载模态应返回一个模态");
    omega_pre_iso = result.omegas[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_preload);
    status = run_eigen_case("aniso_eigen_pre_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "各向异性预载模态应返回一个模态");
    omega_pre_aniso = result.omegas[0];
    EIGEN_CHECK(fabs(omega_pre_aniso - omega_pre_iso) <=
                    1.0e-7 * fabs(omega_pre_iso),
                "各向异性退化预载模态频率应与各向同性一致");
    EIGEN_CHECK(fabs(omega_pre_aniso - omega_aniso) >
                    1.0e-4 * omega_aniso,
                "静力预载应改变各向异性立方体模态频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, iso_material, step_buckle);
    status = run_eigen_case("aniso_buckle_iso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "各向同性屈曲应返回一个正屈曲因子");
    lambda_buckle_iso = result.eigenvalues[0];
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, aniso_material,
             step_buckle);
    status = run_eigen_case("aniso_buckle_aniso.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.is_buckling,
                  "各向异性屈曲应返回一个正屈曲因子");
    lambda_buckle_aniso = result.eigenvalues[0];
    EIGEN_CHECK(fabs(lambda_buckle_aniso - lambda_buckle_iso) <=
                    1.0e-7 * fabs(lambda_buckle_iso),
                "各向异性各向同性退化屈曲因子应与各向同性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态和预载后模态路径中各向异性材料方向变换：带 90 度方向旋转的
 * 正交各向异性材料应与交换 x、y 性质的无方向材料频率一致。
 */
static void test_orientation_anisotropic_eigen(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n";
    static const char *const oriented_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1000,300,2000,200,250,3000,400,500,600\n"
        "*DENSITY\n1.\n"
        "*ORIENTATION,NAME=OR\n0.,1.,0.,-1.,0.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=OR\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const swapped_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "2000,300,1000,250,200,3000,400,600,500\n"
        "*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,6\n";
    static const char *const step_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const step_preload =
        "*STEP\n*STATIC\n*DLOAD\n1,P2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxEigenResult reference;
    CcxError error;
    char text[4096];
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             step_frequency);
    status = run_eigen_case("orientation_eigen_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "交换性质参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             step_frequency);
    status = run_eigen_case("orientation_eigen_or.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "带方向模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-8 * fabs(reference.omegas[0]),
                "方向旋转正交各向异性模态频率应与交换性质材料一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);

    snprintf(text, sizeof(text), "%s%s%s", prefix, swapped_material,
             step_preload);
    status = run_eigen_case("orientation_preload_ref.inp", text, &model,
                            &spec, &reference, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(reference.mode_count == 1,
                  "交换性质预载参考模态应返回一个模态");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, oriented_material,
             step_preload);
    status = run_eigen_case("orientation_preload_or.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "带方向预载模态应返回一个模态");
    EIGEN_CHECK(fabs(result.omegas[0] - reference.omegas[0]) <=
                    1.0e-7 * fabs(reference.omegas[0]),
                "方向旋转正交各向异性预载后模态频率应与交换性质材料一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_eigen_result_free(&reference);
}

/*
 * 检查分布方向覆盖单元集在模态和静力预载后模态路径中的逐单元方向选择，
 * 与直接方向定义结果一致。
 */
static void test_distribution_eigen(void)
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
static void test_engineering_eigen(void)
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
    test_eigen_output_parser();
    test_eigen_output_numerical();
    test_eigen_output_blocks();
    test_axisym_reduced_frequency();
    test_nodal_thickness_eigen();
    test_shell_offset_eigen();
    test_shell_variable_offset_eigen();
    test_beam_offset_eigen();
    test_beam_pipe_box_offset_eigen();
    test_rigid_body_eigen();
    test_rigid_body_rotational_eigen();
    test_kinematic_rotational_eigen();
    test_mass_eigen();
    test_anisotropic_eigen();
    test_orientation_anisotropic_eigen();
    test_distribution_eigen();
    test_engineering_eigen();
    if (g_eigen_failures == 0) {
        printf("模态与屈曲测试通过：%d 项检查\n", g_eigen_checks);
    } else {
        printf("模态与屈曲测试失败：%d/%d 项检查未通过\n",
               g_eigen_failures, g_eigen_checks);
    }
    return g_eigen_failures == 0 ? 0 : 1;
}
