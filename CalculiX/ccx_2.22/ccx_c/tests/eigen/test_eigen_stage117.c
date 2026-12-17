#include "test_eigen_common.h"

/*
 * 构造单自由度轴向桁架输入：节点 1 固定、节点 2 仅保留 x 平移，
 * 可选给定密度和 NLGEOM 预载力。name：文件名；density：密度文本；
 * load：预载力文本；text：输出输入文本；size：缓冲区大小；
 * 返回值：写入成功返回 1，缓冲区不足返回 0。
 */
static int stage117_truss_text(const char *density, const char *load,
                               char *text, size_t size)
{
    int length = snprintf(
        text, size,
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n%s\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,0.5\n*CLOAD\n2,1,%s\n*END STEP\n"
        "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n",
        density, load);
    return length >= 0 && (size_t)length < size;
}

/*
 * 检查 NLGEOM 预载后桁架扰动频率与总拉格朗日切线解析关系：
 * 拉伸和压缩分别提高/降低频率，质量加倍使特征值减半，且预载结果
 * 确为非线性静力结果并携带非零位移。
 */
void test_stage117_truss_nlgeom_tangent(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double expected_spring[3];
    double expected_mass;
    double lambda;
    double u;
    int status;

    EIGEN_REQUIRE(stage117_truss_text("3.", "10.", text, sizeof(text)),
                  "构造拉伸桁架输入失败");
    status = run_eigen_case("stage117_truss_tension.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.has_preload_result &&
                      result.preload_result.displacements != NULL &&
                      result.preload_result.is_nonlinear == 1,
                  "NLGEOM 预载频率应返回非线性预载结果与一个模态");
    u = result.preload_result.displacements[1 * 3];
    lambda = 1.0 + u;
    expected_spring[0] =
        1000.0 * (1.5 * lambda * lambda - 0.5) / 1.0;
    expected_mass = 1.0;
    EIGEN_CHECK(fabs(u - 10.0 / 1000.0) < 2.0e-4 &&
                    fabs(result.eigenvalues[0] -
                         expected_spring[0] / expected_mass) <
                        1.0e-7 * expected_spring[0],
                "拉伸预载桁架频率应等于变形后总拉格朗日切线/mass");
    EIGEN_CHECK(result.eigenvalues[0] > 1000.0,
                "受拉预载应提高桁架横向几何刚度频率");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(stage117_truss_text("3.", "-5.", text, sizeof(text)),
                  "构造压缩桁架输入失败");
    status = run_eigen_case("stage117_truss_compression.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    u = result.preload_result.displacements[3];
    lambda = 1.0 + u;
    expected_spring[1] =
        1000.0 * (1.5 * lambda * lambda - 0.5);
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_spring[1]) <
                    1.0e-7 * expected_spring[1] &&
                    result.eigenvalues[0] < 1000.0 &&
                    result.eigenvalues[0] < 1020.0,
                "受压预载应降低频率并符合变形后切线解析值");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(stage117_truss_text("6.", "10.", text, sizeof(text)),
                  "构造质量加倍桁架输入失败");
    status = run_eigen_case("stage117_truss_mass.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    u = result.preload_result.displacements[3];
    lambda = 1.0 + u;
    expected_spring[2] =
        1000.0 * (1.5 * lambda * lambda - 0.5) / 2.0;
    EIGEN_CHECK(fabs(result.eigenvalues[0] - expected_spring[2]) <
                    1.0e-7 * expected_spring[2],
                "密度加倍后特征值应减半且保持变形后切线关系");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 SPRINGA 与桁架质量组合的 NLGEOM 预载频率：弹簧沿预载方向
 * 切线保持刚度 1000，桁架质量与横向几何项按预载位移解析计算。
 */
void test_stage117_spring_nlgeom_tangent(void)
{
    static const char *const text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ESP\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EM\n2,2,3\n"
        "*SPRING,ELSET=ESP\n1000.\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=EM,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,1,3\n"
        "*STEP,NLGEOM\n*STATIC\n0.5,0.5\n*CLOAD\n2,1,10.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double u;
    double spring_tangent;
    double truss_tangent;
    double mass;
    double expected;
    int status;

    status = run_eigen_case("stage117_spring_mass.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1 && result.has_preload_result,
                  "弹簧-桁架质量预载频率应返回一个模态");
    u = result.preload_result.displacements[3];
    spring_tangent = 1000.0;
    truss_tangent = 1000.0 * 0.5 * u * u + 1000.0 * u * u;
    mass = 1.0;
    expected = (spring_tangent + truss_tangent) / mass;
    EIGEN_CHECK(fabs(u - 0.01) < 1.0e-5 &&
                    fabs(result.eigenvalues[0] - expected) <
                        1.0e-6 * expected,
                "SPRINGA 预载轴向切线应为原刚度且频率符合解析值");
    EIGEN_CHECK(result.eigenvalues[0] < 1001.0,
                "拉伸 SPRINGA 不应错误加入额外横向刚度");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
