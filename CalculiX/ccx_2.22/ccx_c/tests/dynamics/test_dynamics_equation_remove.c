#include "test_dynamics_common.h"

/* 构造两弹簧-质量模型并运行含 remove_block 的预载后动力分析。 */
static int run_dynamic_equation_remove(const char *name,
                                       const char *remove_block,
                                       CcxModel *model,
                                       CcxAnalysisSpec *spec,
                                       CcxStaticResult *result,
                                       CcxError *error)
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
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n%s"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
        remove_block);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "方程移除动力测试输入过长");
        return error->code;
    }
    return run_dyn_case(name, text, model, spec, result, error);
}

/* 检查预载快照位移与动力步移除方程后的无方程解析自由振动。 */
void test_equation_remove_dynamics(void)
{
    static const char *const remove_blocks[] = {
        "*EQUATION,REMOVE\n3,2\n",
        "*EQUATION,REMOVE ALL\n"
    };
    char name[64];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double time = 0.05;
    double expected_u2;
    double expected_u3;
    size_t i;
    int status;

    expected_u2 = 0.2 * cos(10.0 * time);
    expected_u3 = 0.2 * cos(20.0 * time);
    for (i = 0; i < sizeof(remove_blocks) / sizeof(remove_blocks[0]); ++i) {
        snprintf(name, sizeof(name), "eqrem_dyn_%zu.inp", i);
        status = run_dynamic_equation_remove(name, remove_blocks[i], &model,
                                             &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.dynamic_output_count > 1 &&
                      fabs(result.dynamic_displacements[7] - 0.2) < 1.0e-4 &&
                      fabs(result.dynamic_displacements[13] - 0.2) < 1.0e-4,
                  "动力首快照应从含方程预载快照位移 0.2 开始");
        DYN_CHECK(fabs(result.displacements[4] - expected_u2) <=
                      2.0e-3 * fabs(expected_u2) &&
                      fabs(result.displacements[7] - expected_u3) <=
                          2.0e-3 * fabs(expected_u3),
                  "移除方程后末态自由振动应与无方程解析解一致");
        DYN_CHECK(spec.preload_equation_count == 1 &&
                      model.equation_count == 0,
                  "动力预载步应保留原方程快照而当前模型方程已移除");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
