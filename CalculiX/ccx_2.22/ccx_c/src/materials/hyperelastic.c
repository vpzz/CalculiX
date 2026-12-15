#include "hyperelastic.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

/*
 * 计算可压缩超弹性材料的应变能、应力和材料切线。
 * 应变能采用等容不变量 I1_bar、I2_bar 与体积比 J 的形式：
 *   J = sqrt(det C)，I1_bar = J^(-2/3) I1，I2_bar = J^(-4/3) I2，
 *   I1 = tr(C)，I2 = 0.5 ((tr C)^2 - tr(C^2))。
 * 第二 Piola-Kirchhoff 应力由 S = 2 dU/dC 解析计算。
 */

/*
 * 设置错误对象并返回错误码。
 * error：错误对象，可为 NULL；code：错误码；format：中文错误格式串；
 * 后续参数：格式参数。返回值：始终返回 code。
 * 已有错误不会被覆盖，行为与公共错误设置函数一致。
 */
static int hyperelastic_fail(CcxError *error, int code, const char *format, ...)
{
    va_list args;

    if (error != NULL && error->code == CCX_OK) {
        error->code = code;
        error->line = 0;
        va_start(args, format);
        vsnprintf(error->message, sizeof(error->message), format, args);
        va_end(args);
    }
    return code;
}

/*
 * 检查一个可压缩参数是否为有限正数。
 * name：参数名称；value：参数值；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则写入错误并返回 CCX_ERR_MODEL。
 */
static int hyperelastic_check_positive(const char *name, double value,
                                       CcxError *error)
{
    if (!isfinite(value) || !(value > 0.0)) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性参数 %s 必须为有限正数", name);
    }
    return CCX_OK;
}

/*
 * 校验超弹性模型参数。
 * parameters：待校验的模型参数；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则写入中文错误并返回 CCX_ERR_MODEL。
 * D 类参数必须为有限正数；Neo-Hooke 与 Yeoh 要求 C10>0，
 * Mooney-Rivlin 要求 C10+C01>0，Arruda-Boyce 要求 μ>0 且 λm>0。
 */
static int hyperelastic_validate_parameters(
    const CcxHyperelasticParameters *parameters, CcxError *error)
{
    double shear_modulus;
    int k;
    int status;

    if (parameters == NULL) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性参数指针为空");
    }
    switch (parameters->model) {
    case CCX_HYPERELASTIC_NEO_HOOKE:
        if (!isfinite(parameters->c10) || !(parameters->c10 > 0.0)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Neo-Hooke 参数无效：C10 必须为有限正数");
        }
        return hyperelastic_check_positive("D1", parameters->d1, error);
    case CCX_HYPERELASTIC_MOONEY_RIVLIN:
        if (!isfinite(parameters->c10) || !isfinite(parameters->c01) ||
            !isfinite(parameters->c10 + parameters->c01) ||
            !(parameters->c10 + parameters->c01 > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "Mooney-Rivlin 参数无效：C10 与 C01 必须有限且 C10+C01 大于 0");
        }
        return hyperelastic_check_positive("D1", parameters->d1, error);
    case CCX_HYPERELASTIC_YEOH:
        if (!isfinite(parameters->c10) || !(parameters->c10 > 0.0)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Yeoh 参数无效：C10 必须为有限正数");
        }
        if (!isfinite(parameters->c20) || !isfinite(parameters->c30)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Yeoh 参数无效：C20 与 C30 必须有限");
        }
        status = hyperelastic_check_positive("D1", parameters->d1, error);
        if (status != CCX_OK) {
            return status;
        }
        status = hyperelastic_check_positive("D2", parameters->d2, error);
        if (status != CCX_OK) {
            return status;
        }
        return hyperelastic_check_positive("D3", parameters->d3, error);
    case CCX_HYPERELASTIC_ARRUDA_BOYCE:
        if (!isfinite(parameters->mu) || !(parameters->mu > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "Arruda-Boyce 参数无效：μ 必须为有限正数");
        }
        if (!isfinite(parameters->lambda_m) ||
            !(parameters->lambda_m > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "Arruda-Boyce 参数无效：λm 必须为有限正数");
        }
        return hyperelastic_check_positive("D", parameters->d1, error);
    case CCX_HYPERELASTIC_OGDEN:
        if (parameters->order < 1 || parameters->order > 3) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Ogden 阶数必须为 1 到 3");
        }
        shear_modulus = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            if (!isfinite(parameters->ogden_mu[k]) ||
                !isfinite(parameters->ogden_alpha[k]) ||
                parameters->ogden_alpha[k] == 0.0) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "Ogden 参数无效：μ 与 α 必须有限且 α 非零");
            }
            if (!isfinite(parameters->d[k]) ||
                !(parameters->d[k] > 0.0)) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "Ogden 参数无效：D_%d 必须为正", k + 1);
            }
            shear_modulus += parameters->ogden_mu[k];
        }
        if (!isfinite(shear_modulus) || !(shear_modulus > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "Ogden 参数无效：初始剪切模量必须为正");
        }
        return CCX_OK;
    case CCX_HYPERELASTIC_POLYNOMIAL:
        if (parameters->order < 1 || parameters->order > 3) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "多项式超弹性阶数必须为 1 到 3");
        }
        for (k = 0; k < 9; ++k) {
            if (!isfinite(parameters->poly_c[k])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "多项式超弹性系数必须为有限数");
            }
        }
        if (!(parameters->poly_c[0] + parameters->poly_c[1] > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "多项式超弹性参数无效：C10+C01 必须大于 0");
        }
        for (k = 0; k < parameters->order; ++k) {
            if (!isfinite(parameters->d[k]) ||
                !(parameters->d[k] > 0.0)) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "多项式超弹性参数无效：D_%d 必须为正", k + 1);
            }
        }
        return CCX_OK;
    case CCX_HYPERELASTIC_REDUCED_POLYNOMIAL:
        if (parameters->order < 1 || parameters->order > 3) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "减缩多项式超弹性阶数必须为 1 到 3");
        }
        for (k = 0; k < 9; ++k) {
            if (!isfinite(parameters->poly_c[k])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "减缩多项式超弹性系数必须为有限数");
            }
        }
        if (!(parameters->poly_c[0] > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "减缩多项式超弹性参数无效：C10 必须大于 0");
        }
        for (k = 0; k < parameters->order; ++k) {
            if (!isfinite(parameters->d[k]) ||
                !(parameters->d[k] > 0.0)) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "减缩多项式超弹性参数无效：D_%d 必须为正", k + 1);
            }
        }
        return CCX_OK;
    case CCX_HYPERELASTIC_HYPERFOAM: {
        double shear_modulus = 0.0;
        double bulk_modulus = 0.0;
        double beta;

        if (parameters->order < 1 || parameters->order > 3) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "泡沫超弹性阶数必须为 1 到 3");
        }
        for (k = 0; k < parameters->order; ++k) {
            if (!isfinite(parameters->foam_mu[k]) ||
                !isfinite(parameters->foam_alpha[k]) ||
                !isfinite(parameters->foam_nu[k])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "泡沫超弹性参数 μ、α、ν 必须为有限数");
            }
            if (parameters->foam_alpha[k] == 0.0) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "泡沫超弹性指数 α_%d 不能为 0", k + 1);
            }
            if (!(parameters->foam_nu[k] > -1.0) ||
                !(parameters->foam_nu[k] < 0.5)) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "泡沫超弹性 ν_%d 必须在 (-1, 0.5) 内", k + 1);
            }
            beta = parameters->foam_nu[k] /
                   (1.0 - 2.0 * parameters->foam_nu[k]);
            if (!isfinite(beta)) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "泡沫超弹性 β_%d 必须为有限数", k + 1);
            }
            shear_modulus += parameters->foam_mu[k];
            bulk_modulus +=
                2.0 * parameters->foam_mu[k] * (1.0 / 3.0 + beta);
        }
        if (!isfinite(shear_modulus) || !(shear_modulus > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "泡沫超弹性初始剪切模量必须为正");
        }
        if (!isfinite(bulk_modulus) || !(bulk_modulus > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "泡沫超弹性初始体积模量必须为正");
        }
        return CCX_OK;
    }
    default:
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "未知的超弹性模型编号：%d",
                                 (int)parameters->model);
    }
}

/*
 * 由右 Cauchy-Green 张量计算对称部分、逆张量和不变量。
 * right_cauchy：输入右 Cauchy-Green 张量，内部取其对称部分；
 * symmetric：输出对称化后的 C；inverse：输出 C 的逆张量；
 * i1：输出第一不变量 I1；i2：输出第二不变量 I2；
 * jacobian：输出体积比 J=sqrt(det C)；error：错误对象。
 * 返回值：成功返回 CCX_OK，张量非有限或行列式非正返回 CCX_ERR_MODEL。
 */
static int hyperelastic_invariants(const double right_cauchy[3][3],
                                   double symmetric[3][3],
                                   double inverse[3][3],
                                   double *i1, double *i2,
                                   double *jacobian, CcxError *error)
{
    double c00;
    double c01;
    double c02;
    double c11;
    double c12;
    double c22;
    double det;
    double trace;
    double trace_square;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            if (!isfinite(right_cauchy[i][j])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "超弹性右 Cauchy-Green 张量包含非有限数");
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            symmetric[i][j] =
                0.5 * (right_cauchy[i][j] + right_cauchy[j][i]);
        }
    }
    c00 = symmetric[0][0];
    c01 = symmetric[0][1];
    c02 = symmetric[0][2];
    c11 = symmetric[1][1];
    c12 = symmetric[1][2];
    c22 = symmetric[2][2];
    det = c00 * (c11 * c22 - c12 * c12) -
          c01 * (c01 * c22 - c12 * c02) +
          c02 * (c01 * c12 - c11 * c02);
    if (!isfinite(det) || !(det > 1.0e-14)) {
        return hyperelastic_fail(
            error, CCX_ERR_MODEL,
            "超弹性右 Cauchy-Green 张量行列式非正");
    }
    inverse[0][0] = (c11 * c22 - c12 * c12) / det;
    inverse[0][1] = (c02 * c12 - c01 * c22) / det;
    inverse[0][2] = (c01 * c12 - c02 * c11) / det;
    inverse[1][0] = inverse[0][1];
    inverse[1][1] = (c00 * c22 - c02 * c02) / det;
    inverse[1][2] = (c01 * c02 - c00 * c12) / det;
    inverse[2][0] = inverse[0][2];
    inverse[2][1] = inverse[1][2];
    inverse[2][2] = (c00 * c11 - c01 * c01) / det;
    trace = c00 + c11 + c22;
    trace_square = 0.0;
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            trace_square += symmetric[i][j] * symmetric[i][j];
        }
    }
    *i1 = trace;
    *i2 = 0.5 * (trace * trace - trace_square);
    *jacobian = sqrt(det);
    if (!isfinite(*i1) || !isfinite(*i2) || !isfinite(*jacobian)) {
        return hyperelastic_fail(
            error, CCX_ERR_MODEL,
            "超弹性不变量计算出现非有限数");
    }
    return CCX_OK;
}

/* 多项式系数的 (i,j) 指数表，与 C10,C01,C20,C11,C02,C30,C21,C12,C03 对应。 */
static const int hyperelastic_poly_i[9] = {1, 0, 2, 1, 0, 3, 2, 1, 0};
static const int hyperelastic_poly_j[9] = {0, 1, 0, 1, 2, 0, 1, 2, 3};

/*
 * 计算非负整数次幂，约定 0 的 0 次幂为 1。
 * base：底数；exponent：非负整数指数。返回值：base 的 exponent 次幂。
 */
static double hyperelastic_int_pow(double base, int exponent)
{
    double result = 1.0;
    int i;

    for (i = 0; i < exponent; ++i) {
        result *= base;
    }
    return result;
}

/*
 * 计算多项式或减缩多项式应变能对等容不变量的偏导数。
 * parameters：已校验的模型参数；i1_bar：第一等容不变量；
 * i2_bar：第二等容不变量；w1：输出 dU_iso/dI1_bar；
 * w2：输出 dU_iso/dI2_bar。
 */
static void hyperelastic_poly_derivatives(
    const CcxHyperelasticParameters *parameters, double i1_bar,
    double i2_bar, double *w1, double *w2)
{
    double x = i1_bar - 3.0;
    double y = i2_bar - 3.0;
    double d1 = 0.0;
    double d2 = 0.0;
    int k;

    for (k = 0; k < 9; ++k) {
        int i = hyperelastic_poly_i[k];
        int j = hyperelastic_poly_j[k];
        double c = parameters->poly_c[k];

        if (i + j > parameters->order || c == 0.0) {
            continue;
        }
        if (i > 0) {
            d1 += c * (double)i * hyperelastic_int_pow(x, i - 1) *
                  hyperelastic_int_pow(y, j);
        }
        if (j > 0) {
            d2 += c * (double)j * hyperelastic_int_pow(x, i) *
                  hyperelastic_int_pow(y, j - 1);
        }
    }
    *w1 = d1;
    *w2 = d2;
}

/*
 * 计算等容应变能对两个等容不变量的偏导数。
 * parameters：已校验的模型参数；i1_bar：第一等容不变量 I1_bar；
 * i2_bar：第二等容不变量 I2_bar；w1：输出 dU_iso/dI1_bar；
 * w2：输出 dU_iso/dI2_bar。Ogden 模型不使用此函数。
 */
static void hyperelastic_iso_derivatives(
    const CcxHyperelasticParameters *parameters, double i1_bar,
    double i2_bar, double *w1, double *w2)
{
    double x;
    double inv_lambda;
    double q;
    double q2;
    double q3;
    double q4;

    *w1 = 0.0;
    *w2 = 0.0;
    switch (parameters->model) {
    case CCX_HYPERELASTIC_NEO_HOOKE:
        *w1 = parameters->c10;
        break;
    case CCX_HYPERELASTIC_MOONEY_RIVLIN:
        *w1 = parameters->c10;
        *w2 = parameters->c01;
        break;
    case CCX_HYPERELASTIC_YEOH:
        x = i1_bar - 3.0;
        *w1 = parameters->c10 + 2.0 * parameters->c20 * x +
              3.0 * parameters->c30 * x * x;
        break;
    case CCX_HYPERELASTIC_ARRUDA_BOYCE:
        inv_lambda = 1.0 / parameters->lambda_m;
        q = inv_lambda * inv_lambda;
        q2 = q * q;
        q3 = q2 * q;
        q4 = q2 * q2;
        *w1 = parameters->mu *
              (0.5 + (q / 10.0) * i1_bar +
               (11.0 / 350.0) * q2 * i1_bar * i1_bar +
               (19.0 / 1750.0) * q3 * i1_bar * i1_bar * i1_bar +
               (519.0 / 134750.0) * q4 * i1_bar * i1_bar * i1_bar *
                   i1_bar);
        break;
    case CCX_HYPERELASTIC_POLYNOMIAL:
    case CCX_HYPERELASTIC_REDUCED_POLYNOMIAL:
        hyperelastic_poly_derivatives(parameters, i1_bar, i2_bar, w1, w2);
        break;
    default:
        break;
    }
}

/*
 * 计算体积应变能对体积比 J 的偏导数 dU_vol/dJ。
 * parameters：已校验的模型参数；j：体积比 J。
 * 返回值：偏导数值；模型未知时返回 0。
 */
static double hyperelastic_vol_d_j(
    const CcxHyperelasticParameters *parameters, double j)
{
    double jm1;
    double jm1_2;
    double sum;
    int k;

    switch (parameters->model) {
    case CCX_HYPERELASTIC_NEO_HOOKE:
    case CCX_HYPERELASTIC_MOONEY_RIVLIN:
        jm1 = j - 1.0;
        return 2.0 * jm1 / parameters->d1;
    case CCX_HYPERELASTIC_YEOH:
        jm1 = j - 1.0;
        jm1_2 = jm1 * jm1;
        return 2.0 * jm1 / parameters->d1 +
               4.0 * jm1 * jm1_2 / parameters->d2 +
               6.0 * jm1 * jm1_2 * jm1_2 / parameters->d3;
    case CCX_HYPERELASTIC_ARRUDA_BOYCE:
        return (j - 1.0 / j) / parameters->d1;
    case CCX_HYPERELASTIC_OGDEN:
    case CCX_HYPERELASTIC_POLYNOMIAL:
    case CCX_HYPERELASTIC_REDUCED_POLYNOMIAL:
        jm1 = j - 1.0;
        sum = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            sum += (double)(2 * (k + 1)) / parameters->d[k] *
                   hyperelastic_int_pow(jm1, 2 * k + 1);
        }
        return sum;
    default:
        return 0.0;
    }
}

/*
 * 对 3x3 对称矩阵做循环 Jacobi 特征分解。
 * matrix：输入对称矩阵，内部采用其对称部分；
 * eigenvalues：输出 3 个特征值，按升序排列；
 * eigenvectors：输出 3x3 特征向量矩阵，第 i 列对应 eigenvalues[i]；
 * error：错误对象。返回值：成功返回 CCX_OK，矩阵非对称有限或迭代失败返回错误码。
 */
static int hyperelastic_eigen_symmetric(const double matrix[3][3],
                                        double eigenvalues[3],
                                        double eigenvectors[3][3],
                                        CcxError *error)
{
    double a[3][3];
    double scale = 0.0;
    double max_off;
    double theta;
    double t;
    double c;
    double s;
    double tau;
    double shift;
    double g;
    double h;
    int p;
    int q;
    int i;
    int j;
    int iteration;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double value = 0.5 * (matrix[i][j] + matrix[j][i]);
            if (!isfinite(value)) {
                return hyperelastic_fail(error, CCX_ERR_MODEL,
                                         "超弹性张量包含非有限数");
            }
            a[i][j] = value;
            eigenvectors[i][j] = (i == j) ? 1.0 : 0.0;
            scale = fmax(scale, fabs(value));
        }
    }
    if (!(scale > 0.0)) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性右 Cauchy-Green 张量为零");
    }
    for (iteration = 0; iteration < 100; ++iteration) {
        p = 0;
        q = 1;
        max_off = fabs(a[0][1]);
        if (fabs(a[0][2]) > max_off) {
            p = 0;
            q = 2;
            max_off = fabs(a[0][2]);
        }
        if (fabs(a[1][2]) > max_off) {
            p = 1;
            q = 2;
            max_off = fabs(a[1][2]);
        }
        if (max_off <= 1.0e-15 * scale) {
            break;
        }
        theta = 0.5 * (a[q][q] - a[p][p]) / a[p][q];
        t = ((theta >= 0.0) ? 1.0 : -1.0) /
            (fabs(theta) + sqrt(theta * theta + 1.0));
        c = 1.0 / sqrt(t * t + 1.0);
        s = t * c;
        tau = s / (1.0 + c);
        shift = t * a[p][q];
        a[p][p] -= shift;
        a[q][q] += shift;
        a[p][q] = 0.0;
        a[q][p] = 0.0;
        for (i = 0; i < 3; ++i) {
            if (i != p && i != q) {
                g = a[i][p];
                h = a[i][q];
                a[i][p] = g - s * (h + g * tau);
                a[p][i] = a[i][p];
                a[i][q] = h + s * (g - h * tau);
                a[q][i] = a[i][q];
            }
        }
        for (i = 0; i < 3; ++i) {
            g = eigenvectors[i][p];
            h = eigenvectors[i][q];
            eigenvectors[i][p] = g - s * (h + g * tau);
            eigenvectors[i][q] = h + s * (g - h * tau);
        }
    }
    max_off = fabs(a[0][1]);
    max_off = fmax(max_off, fabs(a[0][2]));
    max_off = fmax(max_off, fabs(a[1][2]));
    if (max_off > 1.0e-12 * scale) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性特征值分解未收敛");
    }
    for (i = 0; i < 3; ++i) {
        eigenvalues[i] = a[i][i];
    }
    for (i = 0; i < 2; ++i) {
        for (j = i + 1; j < 3; ++j) {
            if (eigenvalues[j] < eigenvalues[i]) {
                double temporary_value = eigenvalues[i];
                int row;

                eigenvalues[i] = eigenvalues[j];
                eigenvalues[j] = temporary_value;
                for (row = 0; row < 3; ++row) {
                    double temporary_vector = eigenvectors[row][i];
                    eigenvectors[row][i] = eigenvectors[row][j];
                    eigenvectors[row][j] = temporary_vector;
                }
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(eigenvalues[i]) || !(eigenvalues[i] > 0.0)) {
            return hyperelastic_fail(
                error, CCX_ERR_MODEL,
                "超弹性右 Cauchy-Green 张量特征值非正");
        }
    }
    return CCX_OK;
}

/*
 * 计算泡沫超弹性参数 β=ν/(1-2ν)。
 * nu：泡沫超弹性 Poisson 参数 ν_i。
 * 返回值：β_i；ν_i=0 时返回 0。参数合法性由调用前校验保证。
 */
static double hyperelastic_foam_beta(double nu)
{
    return nu / (1.0 - 2.0 * nu);
}

/*
 * 计算泡沫超弹性体积项 (J^{-αβ}-1)/β，β=0 时取极限 -α ln J。
 * alpha：指数 α_i；beta：参数 β_i；jacobian：体积比 J。
 * 返回值：体积项数值；小 β 时使用 expm1 避免相消误差。
 */
static double hyperelastic_foam_volume_term(double alpha, double beta,
                                            double jacobian)
{
    double exponent;

    if (beta == 0.0) {
        return -alpha * log(jacobian);
    }
    exponent = -alpha * beta * log(jacobian);
    return expm1(exponent) / beta;
}

/*
 * 计算泡沫超弹性体积派生因子 J^{-αβ}。
 * alpha：指数 α_i；beta：参数 β_i；jacobian：体积比 J。
 * 返回值：J^{-αβ}；使用 exp 形式保证 β=0 时严格等于 1。
 */
static double hyperelastic_foam_j_factor(double alpha, double beta,
                                         double jacobian)
{
    return exp(-alpha * beta * log(jacobian));
}

/*
 * 计算泡沫超弹性模型的主伸长和特征向量。
 * symmetric：对称右 Cauchy-Green 张量 C；
 * eigenvalues：输出 C 的特征值；stretch：输出主伸长 λ_i；
 * vectors：输出特征向量矩阵，第 i 列对应 eigenvalues[i]；
 * error：错误对象。返回值：成功返回 CCX_OK，分解失败返回错误码。
 */
static int hyperelastic_foam_kinematics(const double symmetric[3][3],
                                        double eigenvalues[3],
                                        double stretch[3],
                                        double vectors[3][3],
                                        CcxError *error)
{
    int i;
    int status;

    status = hyperelastic_eigen_symmetric(symmetric, eigenvalues, vectors,
                                          error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        stretch[i] = sqrt(eigenvalues[i]);
        if (!isfinite(stretch[i]) || !(stretch[i] > 0.0)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "泡沫超弹性主伸长计算出现无效值");
        }
    }
    return CCX_OK;
}

/*
 * 计算泡沫超弹性应变能密度。
 * parameters：已校验的泡沫超弹性参数；symmetric：对称右 Cauchy-Green 张量；
 * jacobian：体积比 J；energy：输出应变能密度；error：错误对象。
 * 返回值：成功返回 CCX_OK，特征分解或数值无效返回错误码。
 * 应变能为 Σ (2μ_i/α_i²)[Σ λ_j^{α_i}-3+(J^{-α_i β_i}-1)/β_i]，
 * β_i=0 时体积项按极限 -α_i ln J 计算。
 */
static int hyperelastic_foam_energy(
    const CcxHyperelasticParameters *parameters,
    const double symmetric[3][3], double jacobian, double *energy,
    CcxError *error)
{
    double eigenvalues[3];
    double stretch[3];
    double vectors[3][3];
    double total = 0.0;
    double beta;
    double sum;
    int i;
    int k;
    int status;

    status = hyperelastic_foam_kinematics(symmetric, eigenvalues, stretch,
                                          vectors, error);
    if (status != CCX_OK) {
        return status;
    }
    for (k = 0; k < parameters->order; ++k) {
        sum = 0.0;
        for (i = 0; i < 3; ++i) {
            sum += pow(stretch[i], parameters->foam_alpha[k]);
        }
        sum -= 3.0;
        beta = hyperelastic_foam_beta(parameters->foam_nu[k]);
        sum += hyperelastic_foam_volume_term(
            parameters->foam_alpha[k], beta, jacobian);
        total += 2.0 * parameters->foam_mu[k] /
                 (parameters->foam_alpha[k] *
                  parameters->foam_alpha[k]) *
                 sum;
    }
    if (!isfinite(total)) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "泡沫超弹性应变能计算出现非有限数");
    }
    *energy = total;
    return CCX_OK;
}

/*
 * 计算泡沫超弹性第二 Piola-Kirchhoff 应力。
 * parameters：已校验的泡沫超弹性参数；symmetric：对称右 Cauchy-Green 张量；
 * inverse：C 的逆张量；jacobian：体积比 J；stress：输出六分量应力；
 * error：错误对象。返回值：成功返回 CCX_OK，数值无效返回错误码。
 * 应力公式为 S=Σ (2μ_i/α_i)[Σ λ_j^{α_i-2} n_j n_j^T - J^{-α_i β_i} C^{-1}]。
 */
static int hyperelastic_foam_stress(
    const CcxHyperelasticParameters *parameters,
    const double symmetric[3][3], const double inverse[3][3],
    double jacobian, double stress[6], CcxError *error)
{
    double eigenvalues[3];
    double stretch[3];
    double vectors[3][3];
    double principal[3] = {0.0, 0.0, 0.0};
    double tensor[3][3];
    double factor;
    double beta;
    double value;
    int i;
    int j;
    int k;
    int status;

    status = hyperelastic_foam_kinematics(symmetric, eigenvalues, stretch,
                                          vectors, error);
    if (status != CCX_OK) {
        return status;
    }
    value = 0.0;
    for (k = 0; k < parameters->order; ++k) {
        beta = hyperelastic_foam_beta(parameters->foam_nu[k]);
        factor = 2.0 * parameters->foam_mu[k] /
                 parameters->foam_alpha[k];
        for (i = 0; i < 3; ++i) {
            principal[i] += factor *
                            pow(stretch[i],
                                parameters->foam_alpha[k] - 2.0);
        }
        value -= factor * hyperelastic_foam_j_factor(
                              parameters->foam_alpha[k], beta, jacobian);
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            tensor[i][j] = value * inverse[i][j];
            for (k = 0; k < 3; ++k) {
                tensor[i][j] +=
                    principal[k] * vectors[i][k] * vectors[j][k];
            }
            if (!isfinite(tensor[i][j])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "泡沫超弹性应力计算出现非有限数");
            }
        }
    }
    stress[0] = tensor[0][0];
    stress[1] = tensor[1][1];
    stress[2] = tensor[2][2];
    stress[3] = tensor[0][1];
    stress[4] = tensor[0][2];
    stress[5] = tensor[1][2];
    return CCX_OK;
}

/*
 * 计算 Ogden 模型的主伸长及等容主伸长。
 * symmetric：对称右 Cauchy-Green 张量 C；jacobian：体积比 J；
 * eigenvalues：输出 C 的主值 λ_i^2；stretch：输出主伸长 λ_i；
 * stretch_bar：输出等容主伸长 λ̄_i；vectors：输出主方向特征向量矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，分解失败返回相应错误码。
 */
static int hyperelastic_ogden_kinematics(
    const double symmetric[3][3], double jacobian,
    double eigenvalues[3], double stretch[3], double stretch_bar[3],
    double vectors[3][3], CcxError *error)
{
    double factor = pow(jacobian, -1.0 / 3.0);
    int i;
    int status;

    status = hyperelastic_eigen_symmetric(symmetric, eigenvalues, vectors,
                                          error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 3; ++i) {
        stretch[i] = sqrt(eigenvalues[i]);
        stretch_bar[i] = stretch[i] * factor;
        if (!isfinite(stretch[i]) || !isfinite(stretch_bar[i]) ||
            !(stretch_bar[i] > 0.0)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Ogden 主伸长计算出现无效值");
        }
    }
    return CCX_OK;
}

/*
 * 计算 Ogden 模型的第二 Piola-Kirchhoff 应力。
 * parameters：已校验的 Ogden 参数；symmetric：对称右 Cauchy-Green 张量；
 * jacobian：体积比 J；stress：输出六分量应力；error：错误对象。
 * 返回值：成功返回 CCX_OK，运动学或数值无效返回相应错误码。
 */
static int hyperelastic_ogden_stress(
    const CcxHyperelasticParameters *parameters,
    const double symmetric[3][3], double jacobian, double stress[6],
    CcxError *error)
{
    double eigenvalues[3];
    double stretch[3];
    double stretch_bar[3];
    double vectors[3][3];
    double tensor[3][3] = {{0.0}};
    double jm23;
    double common = 0.0;
    double first;
    double principal;
    double volumetric;
    int i;
    int j;
    int k;
    int status;

    status = hyperelastic_ogden_kinematics(symmetric, jacobian, eigenvalues,
                                           stretch, stretch_bar, vectors,
                                           error);
    if (status != CCX_OK) {
        return status;
    }
    jm23 = pow(jacobian, -2.0 / 3.0);
    for (k = 0; k < parameters->order; ++k) {
        common += (2.0 * parameters->ogden_mu[k] /
                   parameters->ogden_alpha[k]) *
                  (pow(stretch_bar[0], parameters->ogden_alpha[k]) +
                   pow(stretch_bar[1], parameters->ogden_alpha[k]) +
                   pow(stretch_bar[2], parameters->ogden_alpha[k]));
    }
    volumetric = jacobian * hyperelastic_vol_d_j(parameters, jacobian);
    for (i = 0; i < 3; ++i) {
        first = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            first += (2.0 * parameters->ogden_mu[k] /
                      parameters->ogden_alpha[k]) *
                     pow(stretch_bar[i],
                         parameters->ogden_alpha[k] - 2.0);
        }
        principal = jm23 *
                        (first - common /
                                     (3.0 * stretch_bar[i] * stretch_bar[i])) +
                    volumetric / eigenvalues[i];
        if (!isfinite(principal)) {
            return hyperelastic_fail(error, CCX_ERR_MODEL,
                                     "Ogden 应力计算出现非有限数");
        }
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                tensor[j][k] += principal * vectors[j][i] * vectors[k][i];
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            if (!isfinite(tensor[i][j])) {
                return hyperelastic_fail(error, CCX_ERR_MODEL,
                                         "Ogden 应力计算出现非有限数");
            }
        }
    }
    stress[0] = tensor[0][0];
    stress[1] = tensor[1][1];
    stress[2] = tensor[2][2];
    stress[3] = tensor[0][1];
    stress[4] = tensor[0][2];
    stress[5] = tensor[1][2];
    return CCX_OK;
}

/*
 * 计算超弹性应变能密度 U(C)。
 * parameters：模型参数；right_cauchy：对称右 Cauchy-Green 张量 C；
 * energy：输出应变能密度；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数、张量或输出指针无效返回 CCX_ERR_MODEL。
 */
int ccx_hyperelastic_energy(const CcxHyperelasticParameters *parameters,
                            const double right_cauchy[3][3],
                            double *energy, CcxError *error)
{
    double symmetric[3][3];
    double inverse[3][3];
    double i1;
    double i2;
    double jacobian;
    double i1_bar;
    double i2_bar;
    double jm23;
    double jm43;
    double value;
    double iso;
    double vol;
    double x;
    double inv_lambda;
    double q;
    double q2;
    double q3;
    double q4;
    double eigenvalues[3];
    double stretch[3];
    double stretch_bar[3];
    double vectors[3][3];
    double poly_x;
    double poly_y;
    double sum;
    int k;
    int term_i;
    int term_j;
    int status;

    if (parameters == NULL || right_cauchy == NULL || energy == NULL) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性应变能输入或输出指针为空");
    }
    status = hyperelastic_validate_parameters(parameters, error);
    if (status != CCX_OK) {
        return status;
    }
    status = hyperelastic_invariants(right_cauchy, symmetric, inverse, &i1,
                                     &i2, &jacobian, error);
    if (status != CCX_OK) {
        return status;
    }
    jm23 = pow(jacobian, -2.0 / 3.0);
    jm43 = jm23 * jm23;
    i1_bar = jm23 * i1;
    i2_bar = jm43 * i2;
    switch (parameters->model) {
    case CCX_HYPERELASTIC_NEO_HOOKE:
        iso = parameters->c10 * (i1_bar - 3.0);
        vol = (jacobian - 1.0) * (jacobian - 1.0) / parameters->d1;
        break;
    case CCX_HYPERELASTIC_MOONEY_RIVLIN:
        iso = parameters->c10 * (i1_bar - 3.0) +
              parameters->c01 * (i2_bar - 3.0);
        vol = (jacobian - 1.0) * (jacobian - 1.0) / parameters->d1;
        break;
    case CCX_HYPERELASTIC_YEOH:
        x = i1_bar - 3.0;
        iso = parameters->c10 * x + parameters->c20 * x * x +
              parameters->c30 * x * x * x;
        value = jacobian - 1.0;
        q = value * value;
        vol = q / parameters->d1 + q * q / parameters->d2 +
              q * q * q / parameters->d3;
        break;
    case CCX_HYPERELASTIC_ARRUDA_BOYCE:
        inv_lambda = 1.0 / parameters->lambda_m;
        q = inv_lambda * inv_lambda;
        q2 = q * q;
        q3 = q2 * q;
        q4 = q2 * q2;
        iso = parameters->mu *
              (0.5 * (i1_bar - 3.0) +
               (q / 20.0) * (i1_bar * i1_bar - 9.0) +
               (11.0 / 1050.0) * q2 *
                   (i1_bar * i1_bar * i1_bar - 27.0) +
               (19.0 / 7000.0) * q3 *
                   (i1_bar * i1_bar * i1_bar * i1_bar - 81.0) +
               (519.0 / 673750.0) * q4 *
                   (i1_bar * i1_bar * i1_bar * i1_bar * i1_bar - 243.0));
        vol = ((jacobian * jacobian - 1.0) * 0.5 - log(jacobian)) /
              parameters->d1;
        break;
    case CCX_HYPERELASTIC_OGDEN:
        status = hyperelastic_ogden_kinematics(
                                               (const double (*)[3])symmetric,
                                               jacobian,
                                               eigenvalues, stretch,
                                               stretch_bar, vectors, error);
        if (status != CCX_OK) {
            return status;
        }
        iso = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            sum = 0.0;
            for (term_i = 0; term_i < 3; ++term_i) {
                sum += pow(stretch_bar[term_i],
                           parameters->ogden_alpha[k]);
            }
            iso += 2.0 * parameters->ogden_mu[k] /
                   (parameters->ogden_alpha[k] *
                    parameters->ogden_alpha[k]) *
                   (sum - 3.0);
        }
        value = jacobian - 1.0;
        vol = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            vol += hyperelastic_int_pow(value, 2 * (k + 1)) /
                   parameters->d[k];
        }
        break;
    case CCX_HYPERELASTIC_POLYNOMIAL:
    case CCX_HYPERELASTIC_REDUCED_POLYNOMIAL:
        poly_x = i1_bar - 3.0;
        poly_y = i2_bar - 3.0;
        iso = 0.0;
        for (k = 0; k < 9; ++k) {
            term_i = hyperelastic_poly_i[k];
            term_j = hyperelastic_poly_j[k];
            if (term_i + term_j > parameters->order) {
                continue;
            }
            iso += parameters->poly_c[k] *
                   hyperelastic_int_pow(poly_x, term_i) *
                   hyperelastic_int_pow(poly_y, term_j);
        }
        value = jacobian - 1.0;
        vol = 0.0;
        for (k = 0; k < parameters->order; ++k) {
            vol += hyperelastic_int_pow(value, 2 * (k + 1)) /
                   parameters->d[k];
        }
        break;
    case CCX_HYPERELASTIC_HYPERFOAM:
        status = hyperelastic_foam_energy(
            parameters, (const double (*)[3])symmetric, jacobian, &iso,
            error);
        if (status != CCX_OK) {
            return status;
        }
        vol = 0.0;
        break;
    default:
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "未知的超弹性模型编号：%d",
                                 (int)parameters->model);
    }
    value = iso + vol;
    if (!isfinite(value)) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性应变能计算出现非有限数");
    }
    *energy = value;
    return CCX_OK;
}

/*
 * 由右 Cauchy-Green 张量计算第二 Piola-Kirchhoff 应力 S=2 dU/dC。
 * parameters：模型参数；right_cauchy：对称右 Cauchy-Green 张量 C；
 * stress：输出 xx、yy、zz、xy、xz、yz 六分量应力；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，参数、张量或输出指针无效返回 CCX_ERR_MODEL。
 * 应力按 S = a I + b C + c C^(-1) 组装，其中等容部分由解析导数给出，
 * 体积部分为 J (dU_vol/dJ) C^(-1)。
 */
int ccx_hyperelastic_stress(const CcxHyperelasticParameters *parameters,
                            const double right_cauchy[3][3],
                            double stress[6], CcxError *error)
{
    double symmetric[3][3];
    double inverse[3][3];
    double i1;
    double i2;
    double jacobian;
    double i1_bar;
    double jm23;
    double jm43;
    double w1;
    double w2;
    double a;
    double b;
    double c;
    double tensor[3][3];
    int i;
    int j;
    int status;

    if (parameters == NULL || right_cauchy == NULL || stress == NULL) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性应力输入或输出指针为空");
    }
    status = hyperelastic_validate_parameters(parameters, error);
    if (status != CCX_OK) {
        return status;
    }
    status = hyperelastic_invariants(right_cauchy, symmetric, inverse, &i1,
                                     &i2, &jacobian, error);
    if (status != CCX_OK) {
        return status;
    }
    if (parameters->model == CCX_HYPERELASTIC_OGDEN) {
        return hyperelastic_ogden_stress(
            parameters, (const double (*)[3])symmetric, jacobian, stress,
            error);
    }
    if (parameters->model == CCX_HYPERELASTIC_HYPERFOAM) {
        return hyperelastic_foam_stress(
            parameters, (const double (*)[3])symmetric,
            (const double (*)[3])inverse, jacobian, stress, error);
    }
    jm23 = pow(jacobian, -2.0 / 3.0);
    jm43 = jm23 * jm23;
    i1_bar = jm23 * i1;
    hyperelastic_iso_derivatives(parameters, i1_bar, jm43 * i2, &w1, &w2);
    /*
     * 等容项：
     * d(I1_bar)/dC = J^(-2/3) (I - (I1/3) C^(-1))
     * d(I2_bar)/dC = J^(-4/3) (I1 I - C - (2/3) I2 C^(-1))
     */
    a = 2.0 * w1 * jm23;
    b = 0.0;
    c = -(2.0 / 3.0) * w1 * jm23 * i1;
    if (w2 != 0.0) {
        a += 2.0 * w2 * jm43 * i1;
        b += -2.0 * w2 * jm43;
        c += -(4.0 / 3.0) * w2 * jm43 * i2;
    }
    c += jacobian * hyperelastic_vol_d_j(parameters, jacobian);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            tensor[i][j] = a * ((i == j) ? 1.0 : 0.0) +
                           b * symmetric[i][j] + c * inverse[i][j];
            if (!isfinite(tensor[i][j])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "超弹性应力计算出现非有限数");
            }
        }
    }
    stress[0] = tensor[0][0];
    stress[1] = tensor[1][1];
    stress[2] = tensor[2][2];
    stress[3] = tensor[0][1];
    stress[4] = tensor[0][2];
    stress[5] = tensor[1][2];
    return CCX_OK;
}

/*
 * 由变形梯度计算第二 Piola-Kirchhoff 应力和材料切线。
 * parameters：模型参数；deformation：变形梯度 F（行 i 列 j 为 dx_i/dX_j）；
 * stress：输出六分量第二 Piola-Kirchhoff 应力；
 * tangent：输出 6x6 材料切线（行主序），对应 Green-Lagrange 工程应变；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，参数、变形梯度或指针无效返回 CCX_ERR_MODEL。
 * 切线对工程应变分量做中心差分：对角线扰动 dC_jj=2h 对应 dE_jj=h，
 * 剪切扰动 dC_ij=h 对应工程剪应变增量 h；结果按 6x6 对称化。
 */
int ccx_hyperelastic_stress_tangent(const CcxHyperelasticParameters *parameters,
                                    double deformation[3][3],
                                    double stress[6], double tangent[36],
                                    CcxError *error)
{
    double right_cauchy[3][3];
    double plus[3][3];
    double minus[3][3];
    double stress_plus[6];
    double stress_minus[6];
    double scale;
    double step;
    double value;
    int i;
    int j;
    int k;
    int a;
    int b;
    int status;

    if (parameters == NULL || deformation == NULL || stress == NULL ||
        tangent == NULL) {
        return hyperelastic_fail(error, CCX_ERR_MODEL,
                                 "超弹性切线输入或输出指针为空");
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            right_cauchy[i][j] = 0.0;
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            for (k = 0; k < 3; ++k) {
                right_cauchy[i][j] +=
                    deformation[k][i] * deformation[k][j];
            }
        }
    }
    status = ccx_hyperelastic_stress(
        parameters, (const double (*)[3])right_cauchy, stress, error);
    if (status != CCX_OK) {
        return status;
    }
    scale = fmax(1.0, sqrt(fabs(right_cauchy[0][0]) +
                           fabs(right_cauchy[1][1]) +
                           fabs(right_cauchy[2][2]) +
                           2.0 * (fabs(right_cauchy[0][1]) +
                                  fabs(right_cauchy[0][2]) +
                                  fabs(right_cauchy[1][2]))));
    step = 1.0e-7 * scale;
    for (j = 0; j < 6; ++j) {
        for (i = 0; i < 3; ++i) {
            for (k = 0; k < 3; ++k) {
                plus[i][k] = right_cauchy[i][k];
                minus[i][k] = right_cauchy[i][k];
            }
        }
        if (j < 3) {
            plus[j][j] += 2.0 * step;
            minus[j][j] -= 2.0 * step;
        } else if (j == 3) {
            plus[0][1] += step;
            plus[1][0] += step;
            minus[0][1] -= step;
            minus[1][0] -= step;
        } else if (j == 4) {
            plus[0][2] += step;
            plus[2][0] += step;
            minus[0][2] -= step;
            minus[2][0] -= step;
        } else {
            plus[1][2] += step;
            plus[2][1] += step;
            minus[1][2] -= step;
            minus[2][1] -= step;
        }
        status = ccx_hyperelastic_stress(
            parameters, (const double (*)[3])plus, stress_plus, error);
        if (status == CCX_OK) {
            status = ccx_hyperelastic_stress(
                parameters, (const double (*)[3])minus, stress_minus,
                error);
        }
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 6; ++i) {
            tangent[i * 6 + j] =
                (stress_plus[i] - stress_minus[i]) / (2.0 * step);
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            value = 0.5 * (tangent[i * 6 + j] + tangent[j * 6 + i]);
            tangent[i * 6 + j] = value;
            tangent[j * 6 + i] = value;
        }
    }
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            if (!isfinite(tangent[a * 6 + b])) {
                return hyperelastic_fail(
                    error, CCX_ERR_MODEL,
                    "超弹性材料切线包含非有限数");
            }
        }
    }
    return CCX_OK;
}
