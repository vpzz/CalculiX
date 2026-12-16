#include "test_eigen_common.h"

/* 构造两弹簧-质量模型并解析/求解含 remove_block 的第二频率分析步。 */
static int run_equation_remove_case(const char *name,
                                    const char *remove_block,
                                    CcxModel *model, CcxAnalysisSpec *spec,
                                    CcxEigenResult *result, CcxError *error)
{
    char text[4096];
    int length = snprintf(
        text, sizeof(text),
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n*ELEMENT,TYPE=SPRINGA,"
        "ELSET=ES2\n2,1,3\n*ELEMENT,TYPE=MASS,ELSET=M1\n3,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=M2\n4,3\n*SPRING,ELSET=ES1\n100.\n"
        "*SPRING,ELSET=ES2\n400.\n*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
        "*EQUATION\n2\n3,2,1.,2,2,-1.\n"
        "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n"
        "*STEP\n*STATIC\n*CLOAD\n3,2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n2\n%s*END STEP\n",
        remove_block);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "方程移除模态测试输入过长");
        return error->code;
    }
    return run_eigen_case(name, text, model, spec, result, error);
}

/* 检查预载频率步 REMOVE/REMOVE ALL：预载使用移除前方程，频率按移除后方程。 */
void test_equation_remove_eigen(void)
{
    static const char *const none = "";
    static const char *const remove_node = "*EQUATION,REMOVE\n3,2\n";
    static const char *const remove_all = "*EQUATION,removeall\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    int status;

    status = run_equation_remove_case("eqrem_control.inp", none, &model,
                                      &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "保留方程时应只有一个自由模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 250.0) < 1.0e-9 &&
                    result.has_preload_result &&
                    fabs(result.preload_result.displacements[4] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.displacements[7] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.reactions[1] + 100.0) <
                        1.0e-9,
                "保留方程时预载位移应为 0.2、反力 -100、特征值 250");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_equation_remove_case("eqrem_freq.inp", remove_node, &model,
                                      &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2,
                  "移除方程后应有两个独立平移模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 100.0) < 1.0e-8 &&
                    fabs(result.eigenvalues[1] - 400.0) < 1.0e-8,
                "移除方程后特征值应为两独立弹簧-质量值 100 与 400");
    EIGEN_CHECK(spec.preload_equation_count == 1 &&
                    model.equation_count == 0 &&
                    result.has_preload_result &&
                    fabs(result.preload_result.displacements[4] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.displacements[7] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.reactions[1] + 100.0) <
                        1.0e-9,
                "预载静力步应使用移除前方程快照并与含方程解析解一致");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_equation_remove_case("eqrem_freq_all.inp", remove_all,
                                      &model, &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 2,
                  "REMOVE ALL 后应有两个独立平移模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 100.0) < 1.0e-8 &&
                    fabs(result.eigenvalues[1] - 400.0) < 1.0e-8 &&
                    fabs(result.preload_result.displacements[4] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.displacements[7] - 0.2) <
                        1.0e-12,
                "REMOVE ALL 应使用移除后独立方程并保持预载方程快照");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
