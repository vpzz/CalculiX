#include "test_dynamics_common.h"

/*
 * 测试隐式和显式动力学对 *SPRING,NONLINEAR 的明确拒绝。
 * 非线性弹簧不得在动力路径按线性刚度使用。
 */
void test_spring_nonlinear_dynamics(void)
{
    static const char *const implicit_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const explicit_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1\n0.,0.\n10.,1.\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n0.1,1.\n*END STEP\n";
    const char *inputs[2] = {implicit_input, explicit_input};
    const char *names[2] = {"dyn_nl_spring_implicit.inp",
                            "dyn_nl_spring_explicit.inp"};
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        status = run_dyn_case(names[i], inputs[i], &model, &spec, &result,
                              &error);
        DYN_CHECK(status != CCX_OK &&
                      strstr(error.message, "非线性弹簧") != NULL,
                  "动力学分析遇到非线性弹簧应明确拒绝");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
