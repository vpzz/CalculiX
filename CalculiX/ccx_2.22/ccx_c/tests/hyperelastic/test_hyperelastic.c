#include "hyperelastic.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/*
 * 超弹性模块独立测试：
 * 1. 应变能中心差分检验应力；
 * 2. 小应变剪切模量检验；
 * 3. 刚体转动客观性与 C 对称性检验；
 * 4. 纯体积变形下静水应力与能量导数一致性；
 * 5. 切线对称性、有限差分一致性及非法参数报错。
 */

static int g_checks = 0;
static int g_failures = 0;

#define HYPER_CHECK(condition, message)                                    \
    do {                                                                   \
        ++g_checks;                                                        \
        if (!(condition)) {                                                \
            ++g_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__,        \
                    message);                                              \
        }                                                                  \
    } while (0)

/* 把可写二维数组显式转换为只读指针，避免 C11 下的限定符转换告警。 */
#define HYPER_CONST_C(matrix) ((const double (*)[3])(matrix))

/*
 * 初始化测试用错误对象，使测试不依赖公共错误模块的链接。
 * error：待初始化的错误对象。
 */
static void test_error_init(CcxError *error)
{
    error->code = CCX_OK;
    error->line = 0;
    error->message[0] = '\0';
}

typedef struct ModelCase {
    const char *name;                       /* 模型名称，用于测试输出。 */
    CcxHyperelasticParameters parameters;   /* 该模型的测试参数。 */
} ModelCase;

static const ModelCase g_cases[] = {
    {"NEO HOOKE",
     {.model = CCX_HYPERELASTIC_NEO_HOOKE, .c10 = 0.5, .d1 = 0.02}},
    {"MOONEY-RIVLIN",
     {.model = CCX_HYPERELASTIC_MOONEY_RIVLIN,
      .c10 = 0.4,
      .c01 = 0.1,
      .d1 = 0.02}},
    {"YEOH",
     {.model = CCX_HYPERELASTIC_YEOH,
      .c10 = 0.5,
      .c20 = -0.05,
      .c30 = 0.01,
      .d1 = 0.02,
      .d2 = 0.05,
      .d3 = 0.1}},
    {"ARRUDA-BOYCE",
     {.model = CCX_HYPERELASTIC_ARRUDA_BOYCE,
      .mu = 1.0,
      .lambda_m = 5.0,
      .d1 = 0.02}},
    {"OGDEN N=1",
     {.model = CCX_HYPERELASTIC_OGDEN,
      .order = 1,
      .ogden_mu = {1.0, 0.0, 0.0},
      .ogden_alpha = {2.0, 0.0, 0.0},
      .d = {0.02, 0.0, 0.0}}},
    {"OGDEN N=2",
     {.model = CCX_HYPERELASTIC_OGDEN,
      .order = 2,
      .ogden_mu = {0.8, -0.2, 0.0},
      .ogden_alpha = {2.5, 1.5, 0.0},
      .d = {0.03, 0.05, 0.0}}},
    {"OGDEN N=3",
     {.model = CCX_HYPERELASTIC_OGDEN,
      .order = 3,
      .ogden_mu = {0.7, 0.1, -0.1},
      .ogden_alpha = {2.0, 4.0, 1.0},
      .d = {0.02, 0.04, 0.06}}},
    {"POLYNOMIAL N=2",
     {.model = CCX_HYPERELASTIC_POLYNOMIAL,
      .order = 2,
      .poly_c = {0.4, 0.1, -0.02, 0.03, 0.01, 0.0, 0.0, 0.0, 0.0},
      .d = {0.02, 0.05, 0.0}}},
    {"POLYNOMIAL N=3",
     {.model = CCX_HYPERELASTIC_POLYNOMIAL,
      .order = 3,
      .poly_c = {0.4, 0.1, -0.02, 0.03, 0.01, 0.005, -0.002, 0.001,
                 -0.0005},
      .d = {0.02, 0.05, 0.1}}},
    {"REDUCED POLYNOMIAL N=2",
     {.model = CCX_HYPERELASTIC_REDUCED_POLYNOMIAL,
      .order = 2,
      .poly_c = {0.5, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
      .d = {0.02, 0.05, 0.0}}},
    {"HYPERFOAM N=1",
     {.model = CCX_HYPERELASTIC_HYPERFOAM,
      .order = 1,
      .foam_mu = {0.5, 0.0, 0.0},
      .foam_alpha = {2.0, 0.0, 0.0},
      .foam_nu = {0.2, 0.0, 0.0}}},
    {"HYPERFOAM N=2",
     {.model = CCX_HYPERELASTIC_HYPERFOAM,
      .order = 2,
      .foam_mu = {0.164861, 2.302e-5, 0.0},
      .foam_alpha = {8.88413, -4.81798, 0.0},
      .foam_nu = {0.0, 0.0, 0.0}}},
    {"HYPERFOAM N=3",
     {.model = CCX_HYPERELASTIC_HYPERFOAM,
      .order = 3,
      .foam_mu = {0.5, -0.1, 0.05},
      .foam_alpha = {2.0, 1.0, 4.0},
      .foam_nu = {0.1, 0.2, 0.0}}}};

/*
 * 声明后文定义的相对误差检查函数。
 * name：检查项名称；actual：实际值；expected：参考值；tolerance：相对容差；
 * floor：分母下限。
 */
static void check_relative(const char *name, double actual, double expected,
                           double tolerance, double floor);

/*
 * 比较两个模型在给定张量处的应变能和应力是否一致。
 * left、right：待比较的模型参数；right_cauchy：输入右 Cauchy-Green 张量；
 * label：测试项名称。容差按相对 1e-10 检查能量和六个应力分量。
 */
static void check_models_equal(const CcxHyperelasticParameters *left,
                               const CcxHyperelasticParameters *right,
                               const double right_cauchy[3][3],
                               const char *label)
{
    double left_energy;
    double right_energy;
    double left_stress[6];
    double right_stress[6];
    CcxError error;
    int status;
    int i;
    char name[160];

    test_error_init(&error);
    status = ccx_hyperelastic_energy(left, right_cauchy, &left_energy,
                                     &error);
    if (status == CCX_OK) {
        status = ccx_hyperelastic_energy(right, right_cauchy, &right_energy,
                                         &error);
    }
    HYPER_CHECK(status == CCX_OK, "equivalent model energy evaluation failed");
    snprintf(name, sizeof(name), "%s energy equivalence", label);
    check_relative(name, left_energy, right_energy, 1.0e-10, 1.0e-10);
    test_error_init(&error);
    status = ccx_hyperelastic_stress(left, right_cauchy, left_stress,
                                     &error);
    if (status == CCX_OK) {
        status = ccx_hyperelastic_stress(right, right_cauchy, right_stress,
                                         &error);
    }
    HYPER_CHECK(status == CCX_OK, "equivalent model stress evaluation failed");
    for (i = 0; i < 6; ++i) {
        snprintf(name, sizeof(name), "%s stress[%d] equivalence", label, i);
        check_relative(name, left_stress[i], right_stress[i], 1.0e-10,
                       1.0e-10);
    }
}

/*
 * 检验 Ogden 和高阶多项式模型与已知等价模型的对应关系。
 */
static void test_model_equivalences(void)
{
    const double right_cauchy[3][3] = {
        {1.18, 0.04, 0.02}, {0.04, 1.05, 0.03}, {0.02, 0.03, 0.92}};
    CcxHyperelasticParameters ogden;
    CcxHyperelasticParameters polynomial;
    CcxHyperelasticParameters reduced;
    CcxHyperelasticParameters plain;
    CcxHyperelasticParameters neo;

    memset(&ogden, 0, sizeof(ogden));
    memset(&polynomial, 0, sizeof(polynomial));
    memset(&reduced, 0, sizeof(reduced));
    memset(&plain, 0, sizeof(plain));
    memset(&neo, 0, sizeof(neo));
    ogden.model = CCX_HYPERELASTIC_OGDEN;
    ogden.order = 1;
    ogden.ogden_mu[0] = 1.0;
    ogden.ogden_alpha[0] = 2.0;
    ogden.d[0] = 0.02;
    neo.model = CCX_HYPERELASTIC_NEO_HOOKE;
    neo.c10 = 0.5;
    neo.d1 = 0.02;
    check_models_equal(&ogden, &neo,
                       (const double (*)[3])right_cauchy,
                       "Ogden N=1 alpha=2 vs Neo-Hooke");

    polynomial.model = CCX_HYPERELASTIC_POLYNOMIAL;
    polynomial.order = 2;
    polynomial.poly_c[0] = 0.4;
    polynomial.poly_c[1] = 0.1;
    polynomial.d[0] = 0.02;
    polynomial.d[1] = 0.05;
    /* 二阶系数全零时退化为 Mooney-Rivlin，但体积项为两项多项式。 */
    plain.model = CCX_HYPERELASTIC_MOONEY_RIVLIN;
    plain.c10 = 0.4;
    plain.c01 = 0.1;
    plain.d1 = 0.02;
    polynomial.poly_c[2] = 0.0;
    polynomial.poly_c[3] = 0.0;
    polynomial.poly_c[4] = 0.0;
    polynomial.d[1] = 0.0;
    polynomial.order = 1;
    check_models_equal(&polynomial, &plain,
                       (const double (*)[3])right_cauchy,
                       "Polynomial N=1 vs Mooney-Rivlin");

    reduced.model = CCX_HYPERELASTIC_REDUCED_POLYNOMIAL;
    reduced.order = 1;
    reduced.poly_c[0] = 0.5;
    reduced.poly_c[2] = 0.0;
    reduced.d[0] = 0.02;
    reduced.d[1] = 0.0;
    check_models_equal(&reduced, &neo,
                       (const double (*)[3])right_cauchy,
                       "Reduced polynomial N=1 vs Neo-Hooke");
}

/*
 * 记录相对误差检查结果。
 * name：检查项名称；actual：实际值；expected：参考值；tolerance：相对容差；
 * floor：分母下限，避免参考值接近零时相对误差失真。
 */
static void check_relative(const char *name, double actual, double expected,
                           double tolerance, double floor)
{
    double denominator = fmax(fabs(expected), floor);
    double relative = fabs(actual - expected) / denominator;

    ++g_checks;
    if (!(relative <= tolerance)) {
        ++g_failures;
        fprintf(stderr,
                "FAIL %s: actual=%.12e expected=%.12e rel=%.3e tol=%.1e\n",
                name, actual, expected, relative, tolerance);
    }
}

/*
 * 记录绝对误差检查结果。
 * name：检查项名称；actual：实际值；tolerance：绝对容差。
 */
static void check_absolute(const char *name, double actual, double tolerance)
{
    ++g_checks;
    if (!(fabs(actual) <= tolerance)) {
        ++g_failures;
        fprintf(stderr, "FAIL %s: actual=%.12e abs_tol=%.1e\n", name,
                actual, tolerance);
    }
}

/*
 * 由变形梯度计算右 Cauchy-Green 张量 C=F^T F。
 * deformation：变形梯度 F；right_cauchy：输出 3x3 对称右 Cauchy-Green 张量。
 */
static void right_cauchy_from_deformation(const double deformation[3][3],
                                          double right_cauchy[3][3])
{
    int i;
    int j;
    int k;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            right_cauchy[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                right_cauchy[i][j] +=
                    deformation[k][i] * deformation[k][j];
            }
        }
    }
}

/*
 * 按 Rodrigues 公式构造绕给定轴的刚体转动矩阵。
 * axis_x、axis_y、axis_z：转动轴分量，内部归一化；angle：转角（弧度）；
 * rotation：输出 3x3 正交转动矩阵 Q。
 */
static void rotation_matrix(double axis_x, double axis_y, double axis_z,
                            double angle, double rotation[3][3])
{
    double norm = sqrt(axis_x * axis_x + axis_y * axis_y +
                       axis_z * axis_z);
    double ux = axis_x / norm;
    double uy = axis_y / norm;
    double uz = axis_z / norm;
    double c = cos(angle);
    double s = sin(angle);
    double t = 1.0 - c;

    rotation[0][0] = t * ux * ux + c;
    rotation[0][1] = t * ux * uy - s * uz;
    rotation[0][2] = t * ux * uz + s * uy;
    rotation[1][0] = t * uy * ux + s * uz;
    rotation[1][1] = t * uy * uy + c;
    rotation[1][2] = t * uy * uz - s * ux;
    rotation[2][0] = t * uz * ux - s * uy;
    rotation[2][1] = t * uz * uy + s * ux;
    rotation[2][2] = t * uz * uz + c;
}

/*
 * 计算两个 3x3 矩阵的乘积。
 * left、right：输入矩阵；product：输出 left*right。
 */
static void matrix_multiply(const double left[3][3],
                            const double right[3][3],
                            double product[3][3])
{
    int i;
    int j;
    int k;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            product[i][j] = 0.0;
            for (k = 0; k < 3; ++k) {
                product[i][j] += left[i][k] * right[k][j];
            }
        }
    }
}

/*
 * 用应变能中心差分检验解析应力是否需要满足 S=2 dU/dC。
 * 参数化与 material_nl.c 一致：对角线 C_jj 扰动 2h 对应 E_jj 扰动 h，
 * 剪切 C_ij 扰动 h 对应工程剪应变扰动 h。
 */
static void test_stress_energy_consistency(void)
{
    static const double states[3][3][3] = {
        {{1.12, 0.03, 0.02}, {0.03, 1.05, 0.025}, {0.02, 0.025, 0.94}},
        {{1.60, 0.10, 0.05}, {0.10, 1.20, 0.08}, {0.05, 0.08, 0.85}},
        {{0.96, 0.04, -0.02}, {0.04, 1.08, 0.03}, {-0.02, 0.03, 1.01}}};
    const double h = 1.0e-6;
    size_t m;
    size_t s;
    int component;

    for (m = 0; m < sizeof(g_cases) / sizeof(g_cases[0]); ++m) {
        for (s = 0; s < sizeof(states) / sizeof(states[0]); ++s) {
            double plus[3][3];
            double minus[3][3];
            double stress[6];
            double energy_plus;
            double energy_minus;
            double energy;
            CcxError error;
            int status;

            test_error_init(&error);
            status = ccx_hyperelastic_stress(&g_cases[m].parameters,
                                             states[s], stress, &error);
            ++g_checks;
            if (status != CCX_OK) {
                ++g_failures;
                fprintf(stderr, "FAIL %s state %zu: stress status=%d %s\n",
                        g_cases[m].name, s, status, error.message);
                continue;
            }
            test_error_init(&error);
            status = ccx_hyperelastic_energy(&g_cases[m].parameters, states[s],
                                             &energy, &error);
            HYPER_CHECK(status == CCX_OK && isfinite(energy),
                        "strain energy evaluation failed");
            for (component = 0; component < 6; ++component) {
                double fd;
                char label[160];

                memcpy(plus, states[s], sizeof(plus));
                memcpy(minus, states[s], sizeof(minus));
                if (component < 3) {
                    plus[component][component] += 2.0 * h;
                    minus[component][component] -= 2.0 * h;
                } else if (component == 3) {
                    plus[0][1] += h;
                    plus[1][0] += h;
                    minus[0][1] -= h;
                    minus[1][0] -= h;
                } else if (component == 4) {
                    plus[0][2] += h;
                    plus[2][0] += h;
                    minus[0][2] -= h;
                    minus[2][0] -= h;
                } else {
                    plus[1][2] += h;
                    plus[2][1] += h;
                    minus[1][2] -= h;
                    minus[2][1] -= h;
                }
                test_error_init(&error);
                status = ccx_hyperelastic_energy(
                    &g_cases[m].parameters, HYPER_CONST_C(plus),
                    &energy_plus, &error);
                if (status == CCX_OK) {
                    status = ccx_hyperelastic_energy(
                        &g_cases[m].parameters, HYPER_CONST_C(minus),
                        &energy_minus, &error);
                }
                HYPER_CHECK(status == CCX_OK,
                            "perturbed strain energy evaluation failed");
                fd = (energy_plus - energy_minus) / (2.0 * h);
                snprintf(label, sizeof(label),
                         "%s state %zu stress-energy component %d",
                         g_cases[m].name, s, component);
                check_relative(label, stress[component], fd, 1.0e-5, 1.0e-8);
            }
        }
    }
}

/*
 * 在小应变纯剪状态下检验初始剪切模量。
 * 取 E_xy=eps，即 C_xy=2*eps，验证 S_xy ≈ 2*mu0*E_xy。
 * 各模型理论值：Neo-Hooke 与 Yeoh 为 2*C10，Mooney-Rivlin 为
 * 2*(C10+C01)，Arruda-Boyce 在 λm 与 D 足够大时为 μ。
 */
static void test_small_strain_shear_modulus(void)
{
    static const CcxHyperelasticParameters neo = {
        .model = CCX_HYPERELASTIC_NEO_HOOKE, .c10 = 0.7, .d1 = 0.05};
    static const CcxHyperelasticParameters mooney = {
        .model = CCX_HYPERELASTIC_MOONEY_RIVLIN,
        .c10 = 0.5, .c01 = 0.2, .d1 = 0.05};
    static const CcxHyperelasticParameters yeoh = {
        .model = CCX_HYPERELASTIC_YEOH,
        .c10 = 0.6, .c20 = -0.05, .c30 = 0.01,
        .d1 = 0.05, .d2 = 0.05, .d3 = 0.05};
    static const CcxHyperelasticParameters arruda = {
        .model = CCX_HYPERELASTIC_ARRUDA_BOYCE,
        .mu = 1.3, .lambda_m = 1000.0, .d1 = 1000.0};
    static const CcxHyperelasticParameters ogden = {
        .model = CCX_HYPERELASTIC_OGDEN,
        .order = 2,
        .ogden_mu = {1.2, -0.2, 0.0},
        .ogden_alpha = {2.0, 1.0, 0.0},
        .d = {0.05, 0.05, 0.0}};
    static const CcxHyperelasticParameters polynomial = {
        .model = CCX_HYPERELASTIC_POLYNOMIAL,
        .order = 2,
        .poly_c = {0.4, 0.1, 0.02, -0.01, 0.005, 0.0, 0.0, 0.0, 0.0},
        .d = {0.05, 0.05, 0.0}};
    static const CcxHyperelasticParameters reduced = {
        .model = CCX_HYPERELASTIC_REDUCED_POLYNOMIAL,
        .order = 2,
        .poly_c = {0.5, 0.0, 0.02, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        .d = {0.05, 0.05, 0.0}};
    static const CcxHyperelasticParameters foam1 = {
        .model = CCX_HYPERELASTIC_HYPERFOAM,
        .order = 1,
        .foam_mu = {0.8, 0.0, 0.0},
        .foam_alpha = {2.5, 0.0, 0.0},
        .foam_nu = {0.2, 0.0, 0.0}};
    static const CcxHyperelasticParameters foam2 = {
        .model = CCX_HYPERELASTIC_HYPERFOAM,
        .order = 2,
        .foam_mu = {0.6, 0.2, 0.0},
        .foam_alpha = {2.0, 1.5, 0.0},
        .foam_nu = {0.2, 0.1, 0.0}};
    const struct {
        const char *name;
        const CcxHyperelasticParameters *parameters;
        double mu0;
    } cases[] = {
        {"NEO HOOKE", &neo, 2.0 * 0.7},
        {"MOONEY-RIVLIN", &mooney, 2.0 * (0.5 + 0.2)},
        {"YEOH", &yeoh, 2.0 * 0.6},
        {"ARRUDA-BOYCE", &arruda, 1.3},
        {"OGDEN", &ogden, 1.2 - 0.2},
        {"POLYNOMIAL", &polynomial, 2.0 * (0.4 + 0.1)},
        {"REDUCED POLY", &reduced, 2.0 * 0.5},
        {"HYPERFOAM 1", &foam1, 0.8},
        {"HYPERFOAM 2", &foam2, 0.8}};
    const double eps = 1.0e-6;
    const double tolerance = 1.0e-5;
    size_t index;

    for (index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        double right_cauchy[3][3] = {
            {1.0, 2.0 * eps, 0.0},
            {2.0 * eps, 1.0, 0.0},
            {0.0, 0.0, 1.0}};
        double stress[6];
        double measured_mu0;
        double relative;
        CcxError error;
        int status;

        test_error_init(&error);
        status = ccx_hyperelastic_stress(
            cases[index].parameters, HYPER_CONST_C(right_cauchy), stress,
            &error);
        HYPER_CHECK(status == CCX_OK,
                    "small-strain shear stress evaluation failed");
        measured_mu0 = stress[3] / (2.0 * eps);
        relative = fabs(measured_mu0 - cases[index].mu0) /
                   fmax(fabs(cases[index].mu0), 1.0e-10);
        printf("small-strain shear %-12s: mu0 measured=%.10e "
               "expected=%.10e rel=%.3e tol=%.1e\n",
               cases[index].name, measured_mu0, cases[index].mu0, relative,
               tolerance);
        check_relative(cases[index].name, measured_mu0, cases[index].mu0,
                       tolerance, 1.0e-10);
    }
}

/*
 * 检验刚体转动客观性、C 的对称性以及应力只依赖 C 的对称部分。
 * 对每个模型，比较 F 与 Q F 得到的 C、应变能和应力；
 * 另外扰动 C_01 与 C_10 的反对称部分，确认应力结果不变。
 */
static void test_rotation_objectivity(void)
{
    const double deformation[3][3] = {
        {1.08, 0.02, 0.01}, {-0.01, 1.02, 0.03}, {0.02, -0.01, 0.97}};
    double rotation[3][3];
    double rotated[3][3];
    double right_cauchy[3][3];
    double rotated_cauchy[3][3];
    double unsymmetric[3][3];
    size_t m;
    int i;
    int j;

    rotation_matrix(1.0, 2.0, 3.0, 0.7, rotation);
    matrix_multiply(HYPER_CONST_C(rotation), HYPER_CONST_C(deformation),
                    rotated);
    right_cauchy_from_deformation(HYPER_CONST_C(deformation), right_cauchy);
    right_cauchy_from_deformation(HYPER_CONST_C(rotated), rotated_cauchy);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            char label[160];

            snprintf(label, sizeof(label),
                     "right Cauchy symmetry C[%d][%d]", i, j);
            check_absolute(label,
                           right_cauchy[i][j] - right_cauchy[j][i], 1.0e-15);
            snprintf(label, sizeof(label),
                     "rotation invariance C[%d][%d]", i, j);
            check_relative(label, rotated_cauchy[i][j], right_cauchy[i][j],
                           1.0e-10, 1.0e-8);
        }
    }
    memcpy(unsymmetric, right_cauchy, sizeof(unsymmetric));
    unsymmetric[0][1] += 0.02;
    unsymmetric[1][0] -= 0.02;
    for (m = 0; m < sizeof(g_cases) / sizeof(g_cases[0]); ++m) {
        double stress[6];
        double rotated_stress[6];
        double unsymmetric_stress[6];
        double energy;
        double rotated_energy;
        CcxError error;
        int status;
        int c;

        test_error_init(&error);
        status = ccx_hyperelastic_stress(
            &g_cases[m].parameters, HYPER_CONST_C(right_cauchy), stress,
            &error);
        HYPER_CHECK(status == CCX_OK, "reference stress evaluation failed");
        test_error_init(&error);
        status = ccx_hyperelastic_stress(
            &g_cases[m].parameters, HYPER_CONST_C(rotated_cauchy),
            rotated_stress, &error);
        HYPER_CHECK(status == CCX_OK, "rotated stress evaluation failed");
        test_error_init(&error);
        status = ccx_hyperelastic_stress(
            &g_cases[m].parameters, HYPER_CONST_C(unsymmetric),
            unsymmetric_stress, &error);
        HYPER_CHECK(status == CCX_OK,
                    "unsymmetric-C stress evaluation failed");
        test_error_init(&error);
        status = ccx_hyperelastic_energy(
            &g_cases[m].parameters, HYPER_CONST_C(right_cauchy), &energy,
            &error);
        HYPER_CHECK(status == CCX_OK, "reference energy evaluation failed");
        test_error_init(&error);
        status = ccx_hyperelastic_energy(
            &g_cases[m].parameters, HYPER_CONST_C(rotated_cauchy),
            &rotated_energy, &error);
        HYPER_CHECK(status == CCX_OK, "rotated energy evaluation failed");
        {
            char label[160];

            snprintf(label, sizeof(label), "%s rotation energy",
                     g_cases[m].name);
            check_relative(label, rotated_energy, energy, 1.0e-10, 1.0e-8);
        }
        for (c = 0; c < 6; ++c) {
            char label[160];

            snprintf(label, sizeof(label), "%s rotation stress[%d]",
                     g_cases[m].name, c);
            check_relative(label, rotated_stress[c], stress[c], 1.0e-10,
                           1.0e-8);
            snprintf(label, sizeof(label), "%s symmetric-part stress[%d]",
                     g_cases[m].name, c);
            check_relative(label, unsymmetric_stress[c], stress[c], 1.0e-10,
                           1.0e-8);
        }
    }
}

/*
 * 检验纯体积变形 C=J^(2/3) I 下的静水应力和能量导数。
 * 此时等容不变量均为 3，静水应力 S_ii 应等于 J^(1/3) dU/dJ。
 */
static void test_volumetric_response(void)
{
    static const double volume_ratios[] = {0.88, 1.25, 1.50};
    size_t m;
    size_t v;

    for (m = 0; m < sizeof(g_cases) / sizeof(g_cases[0]); ++m) {
        for (v = 0; v < sizeof(volume_ratios) /
                            sizeof(volume_ratios[0]); ++v) {
            double jacobian = volume_ratios[v];
            double scale = pow(jacobian, 2.0 / 3.0);
            double right_cauchy[3][3] = {{0.0}};
            double plus[3][3] = {{0.0}};
            double minus[3][3] = {{0.0}};
            double stress[6];
            double energy_plus;
            double energy_minus;
            double energy;
            double h = 1.0e-6 * fmax(1.0, jacobian);
            double derivative;
            double expected;
            double scale_plus;
            double scale_minus;
            CcxError error;
            int status;
            int i;
            char label[160];

            for (i = 0; i < 3; ++i) {
                right_cauchy[i][i] = scale;
            }
            test_error_init(&error);
            status = ccx_hyperelastic_stress(
                &g_cases[m].parameters, HYPER_CONST_C(right_cauchy), stress,
                &error);
            HYPER_CHECK(status == CCX_OK,
                        "volumetric stress evaluation failed");
            test_error_init(&error);
            status = ccx_hyperelastic_energy(
                &g_cases[m].parameters, HYPER_CONST_C(right_cauchy),
                &energy, &error);
            HYPER_CHECK(status == CCX_OK,
                        "volumetric energy evaluation failed");
            scale_plus = pow(jacobian + h, 2.0 / 3.0);
            scale_minus = pow(jacobian - h, 2.0 / 3.0);
            for (i = 0; i < 3; ++i) {
                plus[i][i] = scale_plus;
                minus[i][i] = scale_minus;
            }
            test_error_init(&error);
            status = ccx_hyperelastic_energy(
                &g_cases[m].parameters, HYPER_CONST_C(plus), &energy_plus,
                &error);
            if (status == CCX_OK) {
                status = ccx_hyperelastic_energy(
                    &g_cases[m].parameters, HYPER_CONST_C(minus),
                    &energy_minus, &error);
            }
            HYPER_CHECK(status == CCX_OK,
                        "perturbed volumetric energy evaluation failed");
            derivative = (energy_plus - energy_minus) / (2.0 * h);
            expected = pow(jacobian, 1.0 / 3.0) * derivative;
            for (i = 0; i < 3; ++i) {
                snprintf(label, sizeof(label),
                         "%s J=%.2f hydrostatic stress[%d]", g_cases[m].name,
                         jacobian, i);
                check_relative(label, stress[i], expected, 1.0e-5, 1.0e-8);
            }
            for (i = 3; i < 6; ++i) {
                snprintf(label, sizeof(label),
                         "%s J=%.2f shear stress[%d]", g_cases[m].name,
                         jacobian, i);
                check_absolute(label, stress[i], 1.0e-12);
            }
        }
    }
}

/*
 * 检验材料切线的对称性及其与独立应力中心差分的一致性。
 * 独立差分采用与切线内部相同的工程应变参数化，步长取 1e-6*scale。
 */
static void test_tangent(void)
{
    double deformation[3][3] = {
        {1.05, 0.02, 0.01}, {0.0, 1.03, 0.015}, {0.01, 0.0, 0.97}};
    double right_cauchy[3][3];
    double scale;
    double h;
    size_t m;
    int i;
    int j;

    right_cauchy_from_deformation(HYPER_CONST_C(deformation), right_cauchy);
    scale = fmax(1.0, sqrt(fabs(right_cauchy[0][0]) +
                           fabs(right_cauchy[1][1]) +
                           fabs(right_cauchy[2][2]) +
                           2.0 * (fabs(right_cauchy[0][1]) +
                                  fabs(right_cauchy[0][2]) +
                                  fabs(right_cauchy[1][2]))));
    h = 1.0e-6 * scale;
    for (m = 0; m < sizeof(g_cases) / sizeof(g_cases[0]); ++m) {
        double stress[6];
        double tangent[36];
        CcxError error;
        int status;

        test_error_init(&error);
        status = ccx_hyperelastic_stress_tangent(
            &g_cases[m].parameters, deformation, stress, tangent, &error);
        HYPER_CHECK(status == CCX_OK,
                    "material tangent evaluation failed");
        for (i = 0; i < 6; ++i) {
            for (j = i + 1; j < 6; ++j) {
                char label[160];

                snprintf(label, sizeof(label), "%s tangent symmetry [%d][%d]",
                         g_cases[m].name, i, j);
                check_relative(label, tangent[i * 6 + j],
                               tangent[j * 6 + i], 1.0e-10, 1.0e-6);
            }
        }
        for (j = 0; j < 6; ++j) {
            double plus[3][3];
            double minus[3][3];
            double stress_plus[6];
            double stress_minus[6];

            memcpy(plus, right_cauchy, sizeof(plus));
            memcpy(minus, right_cauchy, sizeof(minus));
            if (j < 3) {
                plus[j][j] += 2.0 * h;
                minus[j][j] -= 2.0 * h;
            } else if (j == 3) {
                plus[0][1] += h;
                plus[1][0] += h;
                minus[0][1] -= h;
                minus[1][0] -= h;
            } else if (j == 4) {
                plus[0][2] += h;
                plus[2][0] += h;
                minus[0][2] -= h;
                minus[2][0] -= h;
            } else {
                plus[1][2] += h;
                plus[2][1] += h;
                minus[1][2] -= h;
                minus[2][1] -= h;
            }
            test_error_init(&error);
            status = ccx_hyperelastic_stress(
                &g_cases[m].parameters, HYPER_CONST_C(plus), stress_plus,
                &error);
            if (status == CCX_OK) {
                status = ccx_hyperelastic_stress(
                    &g_cases[m].parameters, HYPER_CONST_C(minus),
                    stress_minus, &error);
            }
            HYPER_CHECK(status == CCX_OK,
                        "tangent finite-difference stress failed");
            for (i = 0; i < 6; ++i) {
                double fd = (stress_plus[i] - stress_minus[i]) / (2.0 * h);
                char label[160];

                snprintf(label, sizeof(label),
                         "%s tangent FD [%d][%d]", g_cases[m].name, i, j);
                check_relative(label, tangent[i * 6 + j], fd, 1.0e-5, 0.01);
            }
        }
    }
}

/*
 * 检验指定非法参数在能量、应力和切线函数中均返回 CCX_ERR_MODEL。
 * parameters：非法参数指针（可为 NULL）；label：测试项名称。
 */
static void check_invalid_parameters(
    const CcxHyperelasticParameters *parameters, const char *label)
{
    const double right_cauchy[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double deformation[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double energy;
    double stress[6];
    double tangent[36];
    CcxError error;
    int status;

    test_error_init(&error);
    status = ccx_hyperelastic_energy(parameters, right_cauchy, &energy,
                                     &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL &&
                    error.message[0] != '\0',
                label);
    test_error_init(&error);
    status = ccx_hyperelastic_stress(parameters, right_cauchy, stress,
                                     &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL &&
                    error.message[0] != '\0',
                label);
    test_error_init(&error);
    status = ccx_hyperelastic_stress_tangent(parameters, deformation, stress,
                                             tangent, &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL &&
                    error.message[0] != '\0',
                label);
}

/*
 * 汇总非法模型参数、非正张量行列式和非有限张量的报错检查。
 */
static void test_invalid_parameters(void)
{
    CcxHyperelasticParameters parameters;
    const double identity[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    const double singular[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}};
    double nan_cauchy[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    double zero_deformation[3][3] = {{0.0}};
    double stress[6];
    double tangent[36];
    double energy;
    CcxError error;
    int status;

    check_invalid_parameters(NULL, "NULL parameters rejection");
    test_error_init(&error);
    status = ccx_hyperelastic_stress(NULL, identity, stress, &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL &&
                    error.message[0] != '\0',
                "NULL parameters with NULL error auxiliary check");

    parameters = g_cases[0].parameters;
    parameters.model = (CcxHyperelasticModel)99;
    check_invalid_parameters(&parameters, "invalid model rejection");

    parameters = g_cases[0].parameters;
    parameters.c10 = 0.0;
    check_invalid_parameters(&parameters, "Neo-Hooke C10<=0 rejection");
    parameters = g_cases[0].parameters;
    parameters.c10 = NAN;
    check_invalid_parameters(&parameters, "Neo-Hooke non-finite C10 rejection");
    parameters = g_cases[0].parameters;
    parameters.d1 = 0.0;
    check_invalid_parameters(&parameters, "Neo-Hooke D1<=0 rejection");
    parameters = g_cases[0].parameters;
    parameters.d1 = -0.01;
    check_invalid_parameters(&parameters, "Neo-Hooke negative D1 rejection");
    parameters = g_cases[0].parameters;
    parameters.d1 = INFINITY;
    check_invalid_parameters(&parameters, "Neo-Hooke non-finite D1 rejection");

    parameters = g_cases[1].parameters;
    parameters.c01 = -parameters.c10;
    check_invalid_parameters(&parameters, "Mooney-Rivlin C10+C01<=0 rejection");
    parameters = g_cases[1].parameters;
    parameters.c01 = -0.5;
    check_invalid_parameters(&parameters,
                             "Mooney-Rivlin negative shear modulus rejection");
    parameters = g_cases[1].parameters;
    parameters.d1 = 0.0;
    check_invalid_parameters(&parameters, "Mooney-Rivlin D1<=0 rejection");

    parameters = g_cases[2].parameters;
    parameters.c10 = -0.1;
    check_invalid_parameters(&parameters, "Yeoh C10<=0 rejection");
    parameters = g_cases[2].parameters;
    parameters.c20 = NAN;
    check_invalid_parameters(&parameters, "Yeoh non-finite C20 rejection");
    parameters = g_cases[2].parameters;
    parameters.d2 = 0.0;
    check_invalid_parameters(&parameters, "Yeoh D2<=0 rejection");
    parameters = g_cases[2].parameters;
    parameters.d3 = -1.0;
    check_invalid_parameters(&parameters, "Yeoh negative D3 rejection");

    parameters = g_cases[3].parameters;
    parameters.mu = 0.0;
    check_invalid_parameters(&parameters, "Arruda-Boyce mu<=0 rejection");
    parameters = g_cases[3].parameters;
    parameters.lambda_m = 0.0;
    check_invalid_parameters(&parameters,
                             "Arruda-Boyce lambda_m<=0 rejection");
    parameters = g_cases[3].parameters;
    parameters.lambda_m = -2.0;
    check_invalid_parameters(&parameters,
                             "Arruda-Boyce negative lambda_m rejection");
    parameters = g_cases[3].parameters;
    parameters.d1 = 0.0;
    check_invalid_parameters(&parameters, "Arruda-Boyce D<=0 rejection");

    parameters = g_cases[4].parameters;
    parameters.order = 0;
    check_invalid_parameters(&parameters, "Ogden order<=0 rejection");
    parameters = g_cases[4].parameters;
    parameters.order = 4;
    check_invalid_parameters(&parameters, "Ogden order>3 rejection");
    parameters = g_cases[4].parameters;
    parameters.ogden_alpha[0] = 0.0;
    check_invalid_parameters(&parameters, "Ogden alpha=0 rejection");
    parameters = g_cases[4].parameters;
    parameters.ogden_mu[0] = -1.0;
    parameters.ogden_mu[1] = 0.1;
    check_invalid_parameters(&parameters, "Ogden negative shear modulus rejection");
    parameters = g_cases[4].parameters;
    parameters.d[0] = 0.0;
    check_invalid_parameters(&parameters, "Ogden D1<=0 rejection");
    parameters = g_cases[5].parameters;
    parameters.d[1] = NAN;
    check_invalid_parameters(&parameters, "Ogden non-finite D2 rejection");

    parameters = g_cases[7].parameters;
    parameters.order = 4;
    check_invalid_parameters(&parameters, "Polynomial order>3 rejection");
    parameters = g_cases[7].parameters;
    parameters.poly_c[3] = NAN;
    check_invalid_parameters(&parameters, "Polynomial non-finite coefficient rejection");
    parameters = g_cases[7].parameters;
    parameters.poly_c[0] = -0.1;
    check_invalid_parameters(&parameters, "Polynomial C10+C01<=0 rejection");
    parameters = g_cases[7].parameters;
    parameters.d[1] = 0.0;
    check_invalid_parameters(&parameters, "Polynomial D2<=0 rejection");

    parameters = g_cases[9].parameters;
    parameters.poly_c[0] = 0.0;
    check_invalid_parameters(&parameters, "Reduced polynomial C10<=0 rejection");
    parameters = g_cases[9].parameters;
    parameters.d[1] = -1.0;
    check_invalid_parameters(&parameters, "Reduced polynomial D2<=0 rejection");

    parameters = g_cases[10].parameters;
    parameters.order = 0;
    check_invalid_parameters(&parameters, "Hyperfoam order<=0 rejection");
    parameters = g_cases[10].parameters;
    parameters.order = 4;
    check_invalid_parameters(&parameters, "Hyperfoam order>3 rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_alpha[0] = 0.0;
    check_invalid_parameters(&parameters, "Hyperfoam alpha=0 rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_mu[0] = 0.0;
    check_invalid_parameters(&parameters,
                             "Hyperfoam non-positive shear modulus rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_nu[0] = 0.5;
    check_invalid_parameters(&parameters, "Hyperfoam nu=0.5 rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_nu[0] = -1.0;
    check_invalid_parameters(&parameters, "Hyperfoam nu=-1 rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_nu[0] = 1.0;
    check_invalid_parameters(&parameters, "Hyperfoam nu>0.5 rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_mu[0] = NAN;
    check_invalid_parameters(&parameters, "Hyperfoam non-finite mu rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_alpha[0] = INFINITY;
    check_invalid_parameters(&parameters,
                             "Hyperfoam non-finite alpha rejection");
    parameters = g_cases[10].parameters;
    parameters.foam_nu[0] = NAN;
    check_invalid_parameters(&parameters, "Hyperfoam non-finite nu rejection");
    parameters = g_cases[11].parameters;
    parameters.foam_mu[0] = -0.3;
    parameters.foam_mu[1] = 0.1;
    check_invalid_parameters(&parameters,
                             "Hyperfoam negative total shear modulus rejection");
    parameters = g_cases[12].parameters;
    parameters.foam_mu[0] = 10.0;
    parameters.foam_nu[0] = -0.9;
    parameters.foam_mu[1] = -9.0;
    parameters.foam_nu[1] = 0.4;
    check_invalid_parameters(&parameters,
                             "Hyperfoam non-positive bulk modulus rejection");

    test_error_init(&error);
    status = ccx_hyperelastic_stress(&g_cases[0].parameters, singular, stress,
                                     &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL &&
                    error.message[0] != '\0',
                "singular right Cauchy-Green tensor rejection");
    test_error_init(&error);
    status = ccx_hyperelastic_energy(&g_cases[0].parameters, singular, &energy,
                                     &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL,
                "singular energy rejection");
    nan_cauchy[0][0] = NAN;
    test_error_init(&error);
    status = ccx_hyperelastic_stress(
        &g_cases[0].parameters, HYPER_CONST_C(nan_cauchy), stress, &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL,
                "non-finite right Cauchy-Green tensor rejection");
    test_error_init(&error);
    status = ccx_hyperelastic_stress_tangent(&g_cases[0].parameters,
                                             zero_deformation, stress,
                                             tangent, &error);
    HYPER_CHECK(status == CCX_ERR_MODEL && error.code == CCX_ERR_MODEL,
                "singular deformation gradient rejection");
}

/*
 * 按手册公式独立计算主伸长对角状态下的泡沫超弹性应变能和主应力。
 * parameters：泡沫超弹性参数；stretch：三个主伸长 λ_i；
 * energy：输出应变能；stress：输出 C 的主方向对角应力 S_ii。
 * 返回值：无。β_i=0 时体积项按极限 -α_i ln J 计算。
 */
static void hyperfoam_diagonal_reference(
    const CcxHyperelasticParameters *parameters, const double stretch[3],
    double *energy, double stress[3])
{
    double jacobian = stretch[0] * stretch[1] * stretch[2];
    double total = 0.0;
    double beta;
    double alpha;
    double mu;
    double volume;
    double jfactor;
    int i;
    int k;

    stress[0] = 0.0;
    stress[1] = 0.0;
    stress[2] = 0.0;
    for (k = 0; k < parameters->order; ++k) {
        mu = parameters->foam_mu[k];
        alpha = parameters->foam_alpha[k];
        beta = parameters->foam_nu[k] /
               (1.0 - 2.0 * parameters->foam_nu[k]);
        if (beta == 0.0) {
            volume = -alpha * log(jacobian);
            jfactor = 1.0;
        } else {
            volume = expm1(-alpha * beta * log(jacobian)) / beta;
            jfactor = exp(-alpha * beta * log(jacobian));
        }
        total += 2.0 * mu / (alpha * alpha) *
                 (pow(stretch[0], alpha) + pow(stretch[1], alpha) +
                      pow(stretch[2], alpha) - 3.0 + volume);
        for (i = 0; i < 3; ++i) {
            stress[i] += 2.0 * mu / alpha *
                         (pow(stretch[i], alpha - 2.0) -
                          jfactor / (stretch[i] * stretch[i]));
        }
    }
    *energy = total;
}

/*
 * 检验泡沫超弹性 N=1..3 的手册公式能量/应力、初始模量和压缩稳定性。
 * 对主伸长对角状态与独立公式比较能量和应力；在单位变形处由切线检查
 * μ0=Σμ_i、λ0=2Σμ_iβ_i 和 K0=λ0+2μ0/3；最后检查压缩大变形有限性。
 */
static void test_hyperfoam_reference_and_moduli(void)
{
    static const double stretches[2][3] = {
        {1.3, 0.9, 1.05}, {0.6, 0.8, 1.2}};
    double identity[3][3] = {
        {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    int case_index;
    int state;
    int i;

    for (case_index = 10; case_index <= 12; ++case_index) {
        const CcxHyperelasticParameters *parameters =
            &g_cases[case_index].parameters;
        double mu0 = 0.0;
        double lambda0 = 0.0;
        double bulk0;
        double stress[6];
        double tangent[36];
        CcxError error;
        int status;

        for (i = 0; i < parameters->order; ++i) {
            double beta = parameters->foam_nu[i] /
                          (1.0 - 2.0 * parameters->foam_nu[i]);
            mu0 += parameters->foam_mu[i];
            lambda0 += 2.0 * parameters->foam_mu[i] * beta;
        }
        bulk0 = lambda0 + (2.0 / 3.0) * mu0;
        test_error_init(&error);
        status = ccx_hyperelastic_stress_tangent(
            parameters, identity, stress, tangent, &error);
        HYPER_CHECK(status == CCX_OK, "hyperfoam identity tangent failed");
        for (i = 0; i < 6; ++i) {
            check_absolute("hyperfoam zero stress at identity", stress[i],
                           1.0e-10);
        }
        check_relative("hyperfoam initial shear modulus", tangent[3 * 6 + 3],
                       mu0, 2.0e-5, 1.0e-8);
        check_relative("hyperfoam initial Lame lambda", tangent[0 * 6 + 1],
                       lambda0, 2.0e-5, 1.0e-8);
        check_relative("hyperfoam initial bulk modulus",
                       tangent[0 * 6 + 0] + 2.0 * tangent[0 * 6 + 1],
                       3.0 * bulk0, 2.0e-5, 1.0e-8);
        for (i = 0; i < 6; ++i) {
            int j;

            for (j = 0; j < 6; ++j) {
                double expected;
                char label[160];

                if (i < 3 && j < 3) {
                    expected = (i == j) ? lambda0 + 2.0 * mu0 : lambda0;
                } else if (i >= 3 && j >= 3) {
                    expected = (i == j) ? mu0 : 0.0;
                } else {
                    expected = 0.0;
                }
                snprintf(label, sizeof(label),
                         "%s identity tangent[%d][%d]",
                         g_cases[case_index].name, i, j);
                if (expected == 0.0) {
                    check_absolute(label, tangent[i * 6 + j], 1.0e-8);
                } else {
                    check_relative(label, tangent[i * 6 + j], expected,
                                   2.0e-5, 1.0e-8);
                }
            }
        }

        for (state = 0; state < 2; ++state) {
            double right_cauchy[3][3] = {{0.0}};
            double reference_energy;
            double reference_stress[3];
            double energy;
            double h_tangent[36];
            double diagonal_deformation[3][3] = {{0.0}};
            char label[160];

            for (i = 0; i < 3; ++i) {
                right_cauchy[i][i] =
                    stretches[state][i] * stretches[state][i];
                diagonal_deformation[i][i] = stretches[state][i];
            }
            hyperfoam_diagonal_reference(parameters, stretches[state],
                                         &reference_energy,
                                         reference_stress);
            test_error_init(&error);
            status = ccx_hyperelastic_energy(
                parameters, HYPER_CONST_C(right_cauchy), &energy, &error);
            HYPER_CHECK(status == CCX_OK, "hyperfoam diagonal energy failed");
            snprintf(label, sizeof(label),
                     "%s diagonal energy state %d", g_cases[case_index].name,
                     state);
            check_relative(label, energy, reference_energy, 1.0e-10, 1.0e-10);
            test_error_init(&error);
            status = ccx_hyperelastic_stress(
                parameters, HYPER_CONST_C(right_cauchy), stress, &error);
            HYPER_CHECK(status == CCX_OK, "hyperfoam diagonal stress failed");
            for (i = 0; i < 3; ++i) {
                snprintf(label, sizeof(label),
                         "%s diagonal stress[%d] state %d",
                         g_cases[case_index].name, i, state);
                check_relative(label, stress[i], reference_stress[i],
                               1.0e-10, 1.0e-8);
            }
            test_error_init(&error);
            status = ccx_hyperelastic_stress_tangent(
                parameters, diagonal_deformation, stress, h_tangent, &error);
            HYPER_CHECK(status == CCX_OK,
                        "hyperfoam compressed tangent failed");
            for (i = 0; i < 6; ++i) {
                HYPER_CHECK(isfinite(stress[i]),
                            "hyperfoam compressed stress must be finite");
            }
            for (i = 0; i < 36; ++i) {
                HYPER_CHECK(isfinite(h_tangent[i]),
                            "hyperfoam compressed tangent must be finite");
            }
        }
    }
}

/*
 * 运行全部超弹性/泡沫材料测试并汇总检查数量和失败数量。
 * 无参数；检查结果打印到标准输出，返回值：全部通过返回 0，否则返回 1。
 */
int main(void)
{
    test_stress_energy_consistency();
    test_small_strain_shear_modulus();
    test_rotation_objectivity();
    test_volumetric_response();
    test_tangent();
    test_invalid_parameters();
    test_model_equivalences();
    test_hyperfoam_reference_and_moduli();
    printf("hyperelastic tests: %d checks, %d failures\n", g_checks,
           g_failures);
    return (g_failures == 0) ? 0 : 1;
}
