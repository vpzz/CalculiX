#include "test_structures_common.h"

/*
 * 测试非线性弹簧在线性静力路径中的明确拒绝。
 * 几何/材料/接触非线性静力分支之外不得把 *SPRING,NONLINEAR 当作线性刚度
 * 计算；SPRINGA、SPRING1、SPRING2 三种类型均检查报错信息。
 */
void test_spring_nonlinear_static_rejection(void)
{
    static const char *const springa =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n";
    static const char *const spring1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1\n0.,0.\n10.,1.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n";
    static const char *const spring2 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1,1\n0.,0.\n10.,1.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n*END STEP\n";
    const char *inputs[3] = {springa, spring1, spring2};
    const char *names[3] = {"spring_nl_linear_static_a.inp",
                            "spring_nl_linear_static_1.inp",
                            "spring_nl_linear_static_2.inp"};
    int i;

    for (i = 0; i < 3; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;

        status = run_structure_case(names[i], inputs[i], &model, &spec,
                                    &result, &error);
        STRUCT_CHECK(status != CCX_OK &&
                         strstr(error.message, "非线性弹簧") != NULL &&
                         strstr(error.message, "线性静力") != NULL,
                     "线性静力遇到非线性弹簧应明确拒绝");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
