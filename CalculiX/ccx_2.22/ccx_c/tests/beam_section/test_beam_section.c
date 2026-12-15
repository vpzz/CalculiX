#include "beam_section.h"

#include <math.h>
#include <stdio.h>

/* 当前测试累计检查数和失败数。 */
static int g_checks = 0;
static int g_failures = 0;

#define CHECK(condition, message)                                            \
    do {                                                                     \
        ++g_checks;                                                          \
        if (!(condition)) {                                                  \
            ++g_failures;                                                    \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                    \
    } while (0)

/*
 * 清空错误对象，便于逐个检查失败调用的错误码和消息。
 * error：待初始化的错误对象。
 */
static void reset_error(CcxError *error)
{
    error->code = CCX_OK;
    error->line = 0;
    error->message[0] = '\0';
}

/*
 * 按相对误差比较两个实数。
 * actual：实际值；expected：期望值；tolerance：相对容差，期望值为 0 时按绝对容差。
 * 返回值：满足容差返回 1，否则返回 0。
 */
static int close_rel(double actual, double expected, double tolerance)
{
    double scale;

    if (!isfinite(actual) || !isfinite(expected)) {
        return 0;
    }
    scale = fabs(expected);
    if (scale == 0.0) {
        return fabs(actual) <= tolerance;
    }
    return fabs(actual - expected) <= tolerance * scale;
}

/*
 * 测试矩形截面：期望值取 d1=0.2、d2=0.1 的手算结果，
 * 与 beam.c 现有梁矩形公式一致（A=d1*d2，I1=d1*d2^3/12，I2=d2*d1^3/12，
 * J 使用长边 a、短边 b 的级数公式，剪切修正系数 5/6）。
 */
static void test_rect(void)
{
    CcxError error;
    CcxBeamSectionProperties p;
    double parameters[6] = {0.2, 0.1, 0.0, 0.0, 0.0, 0.0};
    int status;

    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_RECT, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "RECT 应计算成功");
    CHECK(error.code == CCX_OK, "RECT 成功时不应设置错误");
    CHECK(close_rel(p.area, 0.02, 1e-12), "RECT 面积应为 0.02");
    CHECK(close_rel(p.inertia1, 1.666666666666667e-5, 1e-12),
          "RECT I1 应为 d1*d2^3/12");
    CHECK(close_rel(p.inertia2, 6.666666666666668e-5, 1e-12),
          "RECT I2 应为 d2*d1^3/12");
    CHECK(close_rel(p.torsion, 4.577604166666668e-5, 1e-12),
          "RECT J 应与 beam.c 级数公式一致");
    CHECK(close_rel(p.shear_area, 0.01666666666666667, 1e-12),
          "RECT 有效剪切面积应为 5/6*A");

    /* 交换 d1、d2 后 I1 与 I2 互换，面积、J 和剪切面积不变。 */
    parameters[0] = 0.1;
    parameters[1] = 0.2;
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_RECT, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "交换尺寸后的 RECT 应计算成功");
    CHECK(close_rel(p.area, 0.02, 1e-12), "交换尺寸后 RECT 面积不变");
    CHECK(close_rel(p.inertia1, 6.666666666666668e-5, 1e-12),
          "交换尺寸后 RECT I1 与 I2 互换");
    CHECK(close_rel(p.inertia2, 1.666666666666667e-5, 1e-12),
          "交换尺寸后 RECT I2 与 I1 互换");
    CHECK(close_rel(p.torsion, 4.577604166666668e-5, 1e-12),
          "交换尺寸后 RECT J 不变");
    CHECK(close_rel(p.shear_area, 0.01666666666666667, 1e-12),
          "交换尺寸后 RECT 有效剪切面积不变");
}

/*
 * 测试圆形与椭圆形截面：期望值取圆形 d=0.1 和椭圆 d1=0.2、d2=0.1
 * 的手算结果，均沿用 beam.c 现有公式
 * A=pi*d1*d2/4，I1=pi*d1^3*d2/64，I2=pi*d2^3*d1/64，J=I1+I2，剪切修正系数 0.9。
 */
static void test_circ(void)
{
    CcxError error;
    CcxBeamSectionProperties p;
    double parameters[6] = {0.1, 0.1, 0.0, 0.0, 0.0, 0.0};
    int status;

    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_CIRC, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "圆形截面应计算成功");
    CHECK(close_rel(p.area, 0.007853981633974483, 1e-12),
          "圆形截面面积应为 pi*d^2/4");
    CHECK(close_rel(p.inertia1, 4.9087385212340526e-6, 1e-12),
          "圆形截面 I1 应为 pi*d^4/64");
    CHECK(close_rel(p.inertia2, 4.9087385212340526e-6, 1e-12),
          "圆形截面 I2 应为 pi*d^4/64");
    CHECK(close_rel(p.torsion, 9.817477042468105e-6, 1e-12),
          "圆形截面 J 应为 I1+I2");
    CHECK(close_rel(p.shear_area, 0.0070685834705770355, 1e-12),
          "圆形截面有效剪切面积应为 0.9*A");

    /* 椭圆截面 d1=0.2、d2=0.1，验证两个方向惯性矩不同。 */
    parameters[0] = 0.2;
    parameters[1] = 0.1;
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_CIRC, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "椭圆截面应计算成功");
    CHECK(close_rel(p.area, 0.015707963267948967, 1e-12),
          "椭圆截面面积应为 pi*d1*d2/4");
    CHECK(close_rel(p.inertia1, 3.926990816987243e-5, 1e-12),
          "椭圆截面 I1 应为 pi*d1^3*d2/64");
    CHECK(close_rel(p.inertia2, 9.817477042468107e-6, 1e-12),
          "椭圆截面 I2 应为 pi*d2^3*d1/64");
    CHECK(close_rel(p.torsion, 4.9087385212340534e-5, 1e-12),
          "椭圆截面 J 应为 I1+I2");
    CHECK(close_rel(p.shear_area, 0.014137166941154071, 1e-12),
          "椭圆截面有效剪切面积应为 0.9*A");
}

/*
 * 测试圆管截面：R=0.11、t=0.01，内半径 0.10，
 * 与解析值 A=pi*(R^2-ri^2)、I1=I2=pi*(R^4-ri^4)/4、
 * J=pi*(R^4-ri^4)/2、剪切面积 0.5*A 比较。
 */
static void test_pipe(void)
{
    CcxError error;
    CcxBeamSectionProperties p;
    double parameters[6] = {0.11, 0.01, 0.0, 0.0, 0.0, 0.0};
    int status;

    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_PIPE, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "圆管截面应计算成功");
    CHECK(close_rel(p.area, 0.006597344572538558, 1e-12),
          "圆管面积应为 pi*(R^2-ri^2)");
    CHECK(close_rel(p.inertia1, 3.645032876327556e-5, 1e-12),
          "圆管 I1 应为 pi*(R^4-ri^4)/4");
    CHECK(close_rel(p.inertia2, 3.645032876327556e-5, 1e-12),
          "圆管 I2 应等于 I1");
    CHECK(close_rel(p.torsion, 7.290065752655112e-5, 1e-12),
          "圆管 J 应为 pi*(R^4-ri^4)/2");
    CHECK(close_rel(p.shear_area, 0.003298672286269279, 1e-12),
          "圆管有效剪切面积应为 0.5*A");
}

/*
 * 测试箱形截面的非对称壁厚。
 * a=0.2、b=0.1、t1=0.01、t2=0.02、t3=0.015、t4=0.008，
 * 其中 t1 对应局部 1 正方向、t2 对应局部 2 负方向、
 * t3 对应局部 1 负方向、t4 对应局部 2 正方向。
 * 本模块采用同心薄壁近似，不处理质心偏移，因此交换 t1 与 t3 不改变
 * 内尺寸、惯性矩和 J；交换局部 1 与局部 2 方向的壁厚则会改变内尺寸。
 */
static void test_box(void)
{
    CcxError error;
    CcxBeamSectionProperties p;
    CcxBeamSectionProperties swapped;
    double parameters[6] = {0.2, 0.1, 0.01, 0.02, 0.015, 0.008};
    double expected_area = 0.02 - 0.175 * 0.072;
    double expected_inertia1 =
        0.2 * 0.1 * 0.1 * 0.1 / 12.0 -
        0.175 * 0.072 * 0.072 * 0.072 / 12.0;
    double expected_inertia2 =
        0.1 * 0.2 * 0.2 * 0.2 / 12.0 -
        0.072 * 0.175 * 0.175 * 0.175 / 12.0;
    double center_a = 0.2 - 0.5 * (0.01 + 0.015);
    double center_b = 0.1 - 0.5 * (0.02 + 0.008);
    double expected_torsion =
        4.0 * (center_a * center_b) * (center_a * center_b) /
        (center_b / 0.01 + center_a / 0.02 +
         center_b / 0.015 + center_a / 0.008);
    int status;

    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_BOX, parameters,
                                         &p, &error);
    CHECK(status == CCX_OK, "箱形截面应计算成功");
    CHECK(close_rel(p.area, expected_area, 1e-12),
          "箱形截面面积应为 a*b-a_i*b_i");
    CHECK(close_rel(p.inertia1, expected_inertia1, 1e-12),
          "箱形截面 I1 应为 a*b^3/12-a_i*b_i^3/12");
    CHECK(close_rel(p.inertia2, expected_inertia2, 1e-12),
          "箱形截面 I2 应为 b*a^3/12-b_i*a_i^3/12");
    CHECK(close_rel(p.torsion, expected_torsion, 1e-12),
          "箱形截面 J 应与闭口薄壁公式一致");
    CHECK(close_rel(p.shear_area, 0.5 * expected_area, 1e-12),
          "箱形截面有效剪切面积应为 0.5*A");
    CHECK(close_rel(p.area, 0.0074, 1e-12),
          "箱形截面面积手算值应为 0.0074");
    CHECK(close_rel(p.inertia1, 1.1223466666666668e-5, 1e-12),
          "箱形截面 I1 手算值");
    CHECK(close_rel(p.inertia2, 3.451041666666669e-5, 1e-12),
          "箱形截面 I2 手算值");
    CHECK(close_rel(p.torsion, 2.2060539107379583e-5, 1e-12),
          "箱形截面 J 手算值");

    /* 交换局部 1 方向两个壁厚 t1 与 t3：a_i 不变，所有截面量不变。 */
    parameters[2] = 0.015;
    parameters[4] = 0.01;
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_BOX, parameters,
                                         &swapped, &error);
    CHECK(status == CCX_OK, "交换 t1 与 t3 后箱形截面应计算成功");
    CHECK(close_rel(swapped.area, p.area, 1e-12),
          "交换 t1 与 t3 后箱形截面积不变");
    CHECK(close_rel(swapped.inertia1, p.inertia1, 1e-12),
          "交换 t1 与 t3 后箱形截面 I1 不变");
    CHECK(close_rel(swapped.inertia2, p.inertia2, 1e-12),
          "交换 t1 与 t3 后箱形截面 I2 不变");
    CHECK(close_rel(swapped.torsion, p.torsion, 1e-12),
          "交换 t1 与 t3 后箱形截面 J 不变");

    /* 按 t1=0.02、t2=0.01、t3=0.015、t4=0.008 计算，内尺寸为 0.165、0.082。 */
    parameters[2] = 0.02;
    parameters[3] = 0.01;
    parameters[4] = 0.015;
    parameters[5] = 0.008;
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_BOX, parameters,
                                         &swapped, &error);
    CHECK(status == CCX_OK, "交换 t1 与 t2 后箱形截面应计算成功");
    CHECK(close_rel(swapped.area, 0.006469999999999998, 1e-12),
          "交换 t1 与 t2 会改变箱形截面积");
    CHECK(close_rel(swapped.inertia1, 9.085356666666665e-6, 1e-12),
          "交换 t1 与 t2 会改变箱形截面 I1");
    CHECK(close_rel(swapped.inertia2, 3.5970479166666655e-5, 1e-12),
          "交换 t1 与 t2 会改变箱形截面 I2");
    CHECK(close_rel(swapped.torsion, 2.1347794404579537e-5, 1e-12),
          "交换 t1 与 t2 会改变箱形截面 J");
    CHECK(!close_rel(swapped.torsion, p.torsion, 1e-6),
          "非对称壁厚顺序必须影响箱形截面 J");
}

/*
 * 检查一次失败调用是否返回预期错误码并设置非空中文错误消息。
 * parameters：传给截面函数的参数；shape：截面形状；
 * expected_code：预期错误码；label：测试项名称。
 */
static void expect_error(CcxBeamSectionShape shape, const double parameters[6],
                         int expected_code, const char *label)
{
    CcxError error;
    CcxBeamSectionProperties p;
    int status;

    reset_error(&error);
    status = ccx_beam_section_properties(shape, parameters, &p, &error);
    ++g_checks;
    if (status != expected_code || error.code != expected_code ||
        error.message[0] == '\0') {
        ++g_failures;
        fprintf(stderr, "FAIL %s: 错误码或错误消息不符合预期 (%s)\n",
                label, error.message);
    }
}

/*
 * 测试非法输入：未知形状、零尺寸、非有限尺寸、圆管壁厚不小于外半径、
 * 箱形截面壁厚超限以及空指针。
 */
static void test_errors(void)
{
    CcxBeamSectionProperties p;
    CcxError error;
    double valid[6] = {0.2, 0.1, 0.2, 0.1, 0.05, 0.05};
    double bad[6];
    int status;

    /* 未知形状。 */
    expect_error((CcxBeamSectionShape)0, valid, CCX_ERR_UNSUPPORTED,
                 "形状 0 不支持");
    expect_error((CcxBeamSectionShape)99, valid, CCX_ERR_UNSUPPORTED,
                 "形状 99 不支持");

    /* 矩形和圆形：零、负、NaN、无穷。 */
    bad[0] = 0.0; bad[1] = 0.1;
    expect_error(CCX_BEAM_SECTION_RECT, bad, CCX_ERR_INPUT, "矩形零尺寸");
    bad[0] = -0.2;
    expect_error(CCX_BEAM_SECTION_RECT, bad, CCX_ERR_INPUT, "矩形负尺寸");
    bad[0] = NAN;
    expect_error(CCX_BEAM_SECTION_RECT, bad, CCX_ERR_INPUT, "矩形 NaN 尺寸");
    bad[0] = INFINITY;
    expect_error(CCX_BEAM_SECTION_RECT, bad, CCX_ERR_INPUT,
                 "矩形无穷尺寸");
    bad[0] = 0.2; bad[1] = 0.0;
    expect_error(CCX_BEAM_SECTION_CIRC, bad, CCX_ERR_INPUT, "圆形零直径");
    bad[1] = -0.1;
    expect_error(CCX_BEAM_SECTION_CIRC, bad, CCX_ERR_INPUT, "圆形负直径");
    bad[1] = NAN;
    expect_error(CCX_BEAM_SECTION_CIRC, bad, CCX_ERR_INPUT, "圆形 NaN 直径");

    /* 圆管：壁厚不小于外半径、零壁厚、零外半径等。 */
    bad[0] = 0.1; bad[1] = 0.1;
    expect_error(CCX_BEAM_SECTION_PIPE, bad, CCX_ERR_INPUT,
                 "圆管壁厚等于外半径");
    bad[1] = 0.11;
    expect_error(CCX_BEAM_SECTION_PIPE, bad, CCX_ERR_INPUT,
                 "圆管壁厚大于外半径");
    bad[1] = 0.0;
    expect_error(CCX_BEAM_SECTION_PIPE, bad, CCX_ERR_INPUT, "圆管零壁厚");
    bad[0] = 0.0; bad[1] = 0.01;
    expect_error(CCX_BEAM_SECTION_PIPE, bad, CCX_ERR_INPUT, "圆管零外半径");
    bad[0] = 0.1; bad[1] = NAN;
    expect_error(CCX_BEAM_SECTION_PIPE, bad, CCX_ERR_INPUT,
                 "圆管 NaN 壁厚");

    /* 箱形：壁厚和等于或超过外尺寸、零壁厚、负尺寸。 */
    bad[0] = 0.2; bad[1] = 0.1;
    bad[2] = 0.1; bad[3] = 0.02; bad[4] = 0.1; bad[5] = 0.008;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT,
                 "箱形 t1+t3 等于 a");
    bad[2] = 0.12; bad[4] = 0.09;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT,
                 "箱形 t1+t3 大于 a");
    bad[2] = 0.01; bad[4] = 0.015; bad[3] = 0.05; bad[5] = 0.05;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT,
                 "箱形 t2+t4 等于 b");
    bad[3] = 0.06; bad[5] = 0.05;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT,
                 "箱形 t2+t4 大于 b");
    bad[3] = 0.02; bad[5] = 0.0;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT, "箱形零壁厚");
    bad[5] = -0.001;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT, "箱形负壁厚");
    bad[5] = NAN;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT, "箱形 NaN 壁厚");
    bad[5] = 0.008; bad[0] = 0.0;
    expect_error(CCX_BEAM_SECTION_BOX, bad, CCX_ERR_INPUT, "箱形零外尺寸");

    /* 空参数或空输出指针按输入错误处理；空错误对象不导致崩溃。 */
    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_RECT, NULL, &p,
                                         &error);
    CHECK(status == CCX_ERR_INPUT && error.code == CCX_ERR_INPUT,
          "空参数数组应返回输入错误");
    reset_error(&error);
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_RECT, valid, NULL,
                                         &error);
    CHECK(status == CCX_ERR_INPUT && error.code == CCX_ERR_INPUT,
          "空输出指针应返回输入错误");
    status = ccx_beam_section_properties(CCX_BEAM_SECTION_RECT, valid, &p,
                                         NULL);
    CHECK(status == CCX_OK, "错误对象为空时成功调用仍应返回 CCX_OK");
    status = ccx_beam_section_properties((CcxBeamSectionShape)7, valid, &p,
                                         NULL);
    CHECK(status == CCX_ERR_UNSUPPORTED,
          "错误对象为空时未知形状仍应返回不支持");
}

/*
 * 测试入口：依次运行各截面和错误输入测试，输出统计和结果。
 */
int main(void)
{
    test_rect();
    test_circ();
    test_pipe();
    test_box();
    test_errors();

    printf("beam_section: %d checks, %d failures\n", g_checks, g_failures);
    if (g_failures != 0) {
        return 1;
    }
    return 0;
}
