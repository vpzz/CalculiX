#include "test_eigen_common.h"

/*
 * 测试模态和屈曲分析对 *SPRING,NONLINEAR 的明确拒绝。
 * 非线性弹簧不得在模态/屈曲路径按线性刚度使用。
 */
void test_spring_nonlinear_eigen(void)
{
    static const char *const frequency_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n0.,0.\n10.,1.\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_input =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1,1\n0.,0.\n10.,1.\n"
        "*STEP\n*BUCKLE\n1\n*END STEP\n";

    EIGEN_CHECK(eigen_expect_error("eigen_nl_spring_freq.inp",
                                   frequency_input, "非线性弹簧"),
                "模态分析遇到非线性弹簧应明确拒绝");
    EIGEN_CHECK(eigen_expect_error("eigen_nl_spring_buckle.inp",
                                   buckle_input, "非线性弹簧"),
                "屈曲分析遇到非线性弹簧应明确拒绝");
}
