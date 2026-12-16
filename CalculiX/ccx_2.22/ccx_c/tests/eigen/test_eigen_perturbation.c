#include "test_eigen_common.h"

/*
 * 构造两节点斜桁架输入：节点 1 固定，节点 2 仅保留 y 平移自由度；
 * 斜桁架受 y 向预载 F，其轴向力产生与轴力线性相关的横向几何刚度。
 * name：输入文件名；load：x 向载荷文本；step_header：第二分析步头部。
 * 返回值：成功返回 CCX_OK，解析或写入失败返回相应错误码。
 */
static int run_diagonal_truss(const char *name, const char *load,
                              const char *step_header, CcxModel *model,
                              CcxAnalysisSpec *spec, CcxEigenResult *result,
                              CcxError *error)
{
    char text[4096];
    int length = snprintf(
        text, sizeof(text),
        "*NODE\n1,0,0,0\n2,1,1,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,1\n2,3,3\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,%s\n*END STEP\n"
        "*STEP%s\n*FREQUENCY\n1\n*END STEP\n",
        load, step_header);

    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "扰动桁架输入过长");
        return error->code;
    }
    return run_eigen_case(name, text, model, spec, result, error);
}

/*
 * 检查静力预载后 *STEP,PERTURBATION 桁架频率与轴力线性解析关系，
 * 并核对与既有不带 PERTURBATION 预载频率路径一致。
 */
void test_perturbation_truss_analytic(void)
{
    static const char *const no_perturbation = "";
    static const char *const perturbation = ",PERTURBATION";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double length = sqrt(2.0);
    double ny = 1.0 / length;
    double mass = length / 3.0;
    double elastic = 1000.0 / length * ny * ny;
    double omega_one;
    double omega_two;
    double omega_plain;
    int status;

    status = run_diagonal_truss("perturb_truss_1.inp", "100.",
                                perturbation, &model, &spec, &result,
                                &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "扰动桁架应返回一个模态");
    omega_one = result.eigenvalues[0];
    EIGEN_CHECK(fabs(omega_one - (elastic + 50.0) / mass) <
                    1.0e-8 * fabs((elastic + 50.0) / mass),
                "预载 100 时扰动桁架频率平方应符合解析几何刚度");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_diagonal_truss("perturb_truss_2.inp", "200.",
                                perturbation, &model, &spec, &result,
                                &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "扰动桁架应返回一个模态");
    omega_two = result.eigenvalues[0];
    EIGEN_CHECK(fabs((omega_two - omega_one) - 50.0 / mass) <
                    1.0e-8 * fabs(50.0 / mass),
                "频率平方增量应与轴力增量线性一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_diagonal_truss("perturb_truss_plain.inp", "100.",
                                no_perturbation, &model, &spec, &result,
                                &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "既有预载路径应返回一个模态");
    omega_plain = result.eigenvalues[0];
    EIGEN_CHECK(fabs(omega_plain - omega_one) <= 1.0e-12 * fabs(omega_one),
                "桁架 PERTURBATION 与既有预载路径特征值应一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
