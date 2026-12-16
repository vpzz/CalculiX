#include "test_dynamics_common.h"

/*
 * 单自由度弹簧-质量基础输入：SPRING1 接地刚度 1000、MASS 质量 1。
 */
static const char *const dashpot_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 单自由度频率存储分析步文本。
 */
static const char *const dashpot_sdof_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 双自由度频率存储分析步文本，保存两阶模态。
 */
static const char *const dashpot_two_mode_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";

/*
 * 求解稠密复数线性方程组 (A_re+iA_im)x=b_re+ib_im，使用部分主元高斯消元。
 * n：维数；a_re、a_im、b_re、b_im：输入矩阵和右端（内部复制不修改输入）；
 * x_re、x_im：输出解。返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int dashpot_complex_solve(int n, const double *a_re,
                                 const double *a_im, const double *b_re,
                                 const double *b_im, double *x_re,
                                 double *x_im)
{
    size_t count = (size_t)n * (size_t)n;
    double *mr = (double *)malloc(count * sizeof(*mr));
    double *mi = (double *)malloc(count * sizeof(*mi));
    double *br = (double *)malloc((size_t)n * sizeof(*br));
    double *bi = (double *)malloc((size_t)n * sizeof(*bi));
    int col;
    int row;
    int j;
    int ok = 0;

    if (mr == NULL || mi == NULL || br == NULL || bi == NULL) {
        goto cleanup;
    }
    memcpy(mr, a_re, count * sizeof(*mr));
    memcpy(mi, a_im, count * sizeof(*mi));
    memcpy(br, b_re, (size_t)n * sizeof(*br));
    memcpy(bi, b_im, (size_t)n * sizeof(*bi));
    for (col = 0; col < n; ++col) {
        int pivot = col;
        double best = hypot(mr[(size_t)col * n + col],
                            mi[(size_t)col * n + col]);

        for (row = col + 1; row < n; ++row) {
            double magnitude = hypot(mr[(size_t)row * n + col],
                                     mi[(size_t)row * n + col]);
            if (magnitude > best) {
                best = magnitude;
                pivot = row;
            }
        }
        if (!(best > 1.0e-300)) {
            goto cleanup;
        }
        if (pivot != col) {
            for (j = 0; j < n; ++j) {
                double tr = mr[(size_t)col * n + j];
                double ti = mi[(size_t)col * n + j];
                mr[(size_t)col * n + j] = mr[(size_t)pivot * n + j];
                mi[(size_t)col * n + j] = mi[(size_t)pivot * n + j];
                mr[(size_t)pivot * n + j] = tr;
                mi[(size_t)pivot * n + j] = ti;
            }
            {
                double tr = br[col];
                double ti = bi[col];
                br[col] = br[pivot];
                bi[col] = bi[pivot];
                br[pivot] = tr;
                bi[pivot] = ti;
            }
        }
        {
            double pr = mr[(size_t)col * n + col];
            double pi = mi[(size_t)col * n + col];
            double denom = pr * pr + pi * pi;

            for (row = col + 1; row < n; ++row) {
                double ar = mr[(size_t)row * n + col];
                double ai = mi[(size_t)row * n + col];
                double fr = (ar * pr + ai * pi) / denom;
                double fi = (ai * pr - ar * pi) / denom;

                for (j = col; j < n; ++j) {
                    double cr = mr[(size_t)col * n + j];
                    double ci = mi[(size_t)col * n + j];
                    mr[(size_t)row * n + j] -= fr * cr - fi * ci;
                    mi[(size_t)row * n + j] -= fr * ci + fi * cr;
                }
                {
                    double cr = br[col];
                    double ci = bi[col];
                    br[row] -= fr * cr - fi * ci;
                    bi[row] -= fr * ci + fi * cr;
                }
            }
        }
    }
    for (row = n - 1; row >= 0; --row) {
        double sr = br[row];
        double si = bi[row];
        double pr;
        double pi;
        double denom;

        for (j = row + 1; j < n; ++j) {
            double ar = mr[(size_t)row * n + j];
            double ai = mi[(size_t)row * n + j];
            sr -= ar * x_re[j] - ai * x_im[j];
            si -= ar * x_im[j] + ai * x_re[j];
        }
        pr = mr[(size_t)row * n + row];
        pi = mi[(size_t)row * n + row];
        denom = pr * pr + pi * pi;
        if (!(denom > 1.0e-300)) {
            goto cleanup;
        }
        x_re[row] = (sr * pr + si * pi) / denom;
        x_im[row] = (si * pr - sr * pi) / denom;
    }
    ok = 1;

cleanup:
    free(bi);
    free(br);
    free(mi);
    free(mr);
    return ok;
}

/*
 * 直接求解含物理阻尼矩阵 C、Rayleigh 阻尼和结构阻尼的复频响方程
 * ((1+i*eta)K - omega^2 M + i*omega*(C + alpha*M + beta*K))u=F。
 * n：自由度数；k、m、c：行主序 n×n 刚度/质量/阻尼矩阵；omega：角频率；
 * alpha、beta：Rayleigh 系数；eta：结构阻尼损耗因子；force：实载荷向量；
 * u_re、u_im：输出复位移。返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int dashpot_direct_response(int n, const double *k, const double *m,
                                   const double *c, double omega,
                                   double alpha, double beta, double eta,
                                   const double *force, double *u_re,
                                   double *u_im)
{
    size_t size = (size_t)n * (size_t)n;
    double *ar = (double *)malloc(size * sizeof(*ar));
    double *ai = (double *)malloc(size * sizeof(*ai));
    double *br = (double *)calloc((size_t)n, sizeof(*br));
    double *bi = (double *)calloc((size_t)n, sizeof(*bi));
    double omega2 = omega * omega;
    int i;
    int j;
    int ok = 0;

    if (ar == NULL || ai == NULL || br == NULL || bi == NULL) {
        goto cleanup;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            size_t index = (size_t)i * n + j;
            ar[index] = k[index] - omega2 * m[index];
            ai[index] = eta * k[index] +
                        omega * (c[index] + alpha * m[index] +
                                 beta * k[index]);
        }
        br[i] = force[i];
    }
    ok = dashpot_complex_solve(n, ar, ai, br, bi, u_re, u_im);

cleanup:
    free(bi);
    free(br);
    free(ai);
    free(ar);
    return ok;
}

/*
 * 检查常值 DASHPOT1 在单自由度稳态频响中的解析响应：非共振点与直接复
 * 公式一致、共振点由阻尼器提供有限响应、复模态坐标与复反力正确。
 */
void test_steady_state_dashpot_sdof_constant(void)
{
    static const char *const dashpot_element =
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*DASHPOT,ELSET=ED\n1\n2.\n";
    const double pi = 3.14159265358979323846;
    double lambda = 1000.0;
    double c = 2.0;
    double force = 1.5;
    double omega = 2.0 * pi * 10.0;
    double x = lambda - omega * omega;
    double y = c * omega;
    double denom = x * x + y * y;
    double expected_real = force * x / denom;
    double expected_imag = -force * y / denom;
    double mode_frequency = sqrt(lambda) / (2.0 * pi);
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                         "10.,10.\n*CLOAD\n1,1,%.15g\n*END STEP\n",
                         dashpot_sdof_base, dashpot_element,
                         dashpot_sdof_freq, force) < (int)sizeof(text),
                "构造常值阻尼器单自由度稳态输入失败");
    status = run_steady_case("steady_dashpot_sdof_const.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.frequency_count == 1 && result.mode_count == 1 &&
                  modes.mode_count == 1,
              "常值阻尼器单自由度应产生一个频率点和一个模态");
    DYN_CHECK(steady_close(result.displacements_real[0], expected_real,
                           1.0e-8, 1.0e-9) &&
                  steady_close(result.displacements_imag[0], expected_imag,
                               1.0e-8, 1.0e-9) &&
                  steady_close(result.modal_factor_real[0], expected_real,
                               1.0e-8, 1.0e-9) &&
                  steady_close(result.modal_factor_imag[0], expected_imag,
                               1.0e-8, 1.0e-9),
              "常值阻尼器响应应与 F/(k-mω²+iωc) 一致");
    DYN_CHECK(steady_close(result.reactions_real[0],
                           lambda * expected_real - force, 1.0e-8, 1.0e-8) &&
                  steady_close(result.reactions_imag[0],
                               lambda * expected_imag, 1.0e-8, 1.0e-8),
              "常值阻尼器复反力应为弹性内力减外载");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                         "%.15g,%.15g\n*CLOAD\n1,1,%.15g\n*END STEP\n",
                         dashpot_sdof_base, dashpot_element,
                         dashpot_sdof_freq, mode_frequency, mode_frequency,
                         force) < (int)sizeof(text),
                "构造常值阻尼器共振点稳态输入失败");
    status = run_steady_case("steady_dashpot_sdof_resonance.inp", text,
                             &model, &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        double omega_r = result.omegas[0];
        double xr = lambda - omega_r * omega_r;
        double yr = c * omega_r;
        double dr = xr * xr + yr * yr;

        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * xr / dr, 1.0e-7, 1.0e-8) &&
                      steady_close(result.displacements_imag[0],
                                   -force * yr / dr, 1.0e-7, 1.0e-8) &&
                      isfinite(result.displacements_imag[0]) &&
                      fabs(result.displacements_imag[0]) > 1.0e-3,
                  "无全局阻尼时阻尼器应在特征频率处给出有限响应");
    }
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查频率相关阻尼表在单自由度稳态频响中的插值响应：表内、断点与
 * 端点外推频率点分别按插值系数计算解析位移/反力。
 */
void test_steady_state_dashpot_table_sdof(void)
{
    static const char *const table_element =
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*DASHPOT,ELSET=ED\n1\n"
        "1.,10.\n3.,30.\n5.,50.\n";
    const double pi = 3.14159265358979323846;
    double lambda = 1000.0;
    double force = 1.25;
    double frequencies[5] = {5.0, 20.0, 30.0, 40.0, 60.0};
    double coefficients[5] = {1.0, 2.0, 3.0, 4.0, 5.0};
    char text[4096];
    char name[128];
    int index;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    for (index = 0; index < 5; ++index) {
        double omega = 2.0 * pi * frequencies[index];
        double x = lambda - omega * omega;
        double y = coefficients[index] * omega;
        double denom = x * x + y * y;
        double expected_real = force * x / denom;
        double expected_imag = -force * y / denom;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "%.15g,%.15g\n*CLOAD\n1,1,%.15g\n*END STEP\n",
                             dashpot_sdof_base, table_element,
                             dashpot_sdof_freq, frequencies[index],
                             frequencies[index], force) < (int)sizeof(text),
                    "构造频率表单自由度稳态输入失败");
        snprintf(name, sizeof(name), "steady_dashpot_table_%d.inp", index);
        status = run_steady_case(name, text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], expected_real,
                               1.0e-8, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   expected_imag, 1.0e-8, 1.0e-9) &&
                      steady_close(result.reactions_real[0],
                                   lambda * expected_real - force, 1.0e-8,
                                   1.0e-8) &&
                      steady_close(result.reactions_imag[0],
                                   lambda * expected_imag, 1.0e-8, 1.0e-8),
                  "频率表插值/端点系数应与解析复频响一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查阻尼器与全局 Rayleigh/结构阻尼叠加，以及 *MODAL DAMPING 覆盖全局
 * 阻尼但阻尼器物理阻尼仍参与：用单自由度解析虚部系数验证优先级。
 */
void test_steady_state_dashpot_damping_priority(void)
{
    static const char *const dashpot_element =
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*DASHPOT,ELSET=ED\n1\n2.\n";
    const double pi = 3.14159265358979323846;
    double lambda = 1000.0;
    double omega_mode = sqrt(lambda);
    double c = 2.0;
    double omega = 2.0 * pi * 10.0;
    double force = 1.0;
    double x = lambda - omega * omega;
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    {
        double eta = 0.03;
        double alpha = 2.0;
        double beta = 0.001;
        double y = eta * lambda + (alpha + beta * lambda) * omega +
                   c * omega;
        double denom = x * x + y * y;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,ALPHA=%.15g,BETA=%.15g,"
                             "STRUCTURAL=%.15g\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n*END STEP\n",
                             dashpot_sdof_base, dashpot_element, alpha, beta,
                             eta, dashpot_sdof_freq, force) <
                        (int)sizeof(text),
                "构造阻尼器与全局阻尼叠加输入失败");
        status = run_steady_case("steady_dashpot_global_damp.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * x / denom, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   -force * y / denom, 1.0e-9, 1.0e-9),
                  "结构阻尼、Rayleigh 与阻尼器虚部应线性叠加");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double alpha = 2.0;
        double beta = 0.001;
        double y = (alpha + beta * lambda) * omega + c * omega;
        double denom = x * x + y * y;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,ALPHA=100.,BETA=0.,"
                             "STRUCTURAL=0.5\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             dashpot_sdof_base, dashpot_element,
                             dashpot_sdof_freq, force, alpha, beta) <
                        (int)sizeof(text),
                "构造模态阻尼覆盖全局阻尼输入失败");
        status = run_steady_case("steady_dashpot_modal_override.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * x / denom, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   -force * y / denom, 1.0e-9, 1.0e-9),
                  "*MODAL DAMPING 应覆盖全局阻尼而保留阻尼器贡献");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double zeta = 0.02;
        double fric = 2.0 * omega_mode * zeta;
        double y = fric * omega + c * omega;
        double denom = x * x + y * y;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,STRUCTURAL=0.5\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*MODAL DAMPING\n1,%.15g\n*END STEP\n",
                             dashpot_sdof_base, dashpot_element,
                             dashpot_sdof_freq, force, zeta) <
                        (int)sizeof(text),
                "构造直接模态阻尼叠加阻尼器输入失败");
        status = run_steady_case("steady_dashpot_direct_damp.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * x / denom, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   -force * y / denom, 1.0e-9, 1.0e-9),
                  "直接模态阻尼应覆盖全局阻尼并与阻尼器阻尼叠加");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查双自由度阻尼器模态阻尼矩阵非对角情形：DASHPOT2、DASHPOTA 与
 * DASHPOT1 及频率表阻尼器在全局/结构阻尼叠加下与直接复系数线性方程一致。
 */
void test_steady_state_dashpot_multidof_direct(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES12\n3,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,2\n"
        "*SPRING,ELSET=ES1\n1\n100.\n"
        "*SPRING,ELSET=ES2\n1\n150.\n"
        "*SPRING,ELSET=ES12\n1,1\n100.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n2.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n";
    static const char *const dashpot2 =
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
        "*DASHPOT,ELSET=ED\n1,1\n3.\n";
    static const char *const dashpota =
        "*ELEMENT,TYPE=DASHPOTA,ELSET=ED\n6,1,2\n"
        "*DASHPOT,ELSET=ED\n3.\n";
    static const char *const dashpot1 =
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n6,1\n"
        "*DASHPOT,ELSET=ED\n1\n4.\n";
    static const char *const dashpot2_table =
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
        "*DASHPOT,ELSET=ED\n1,1\n2.,0.\n4.,2.6\n";
    const char *blocks[4] = {dashpot2, dashpota, dashpot1, dashpot2_table};
    double c_values[4][4] = {
        {3.0, -3.0, -3.0, 3.0},
        {3.0, -3.0, -3.0, 3.0},
        {4.0, 0.0, 0.0, 0.0},
        {3.0, -3.0, -3.0, 3.0}};
    double k[4] = {200.0, -100.0, -100.0, 250.0};
    double m[4] = {1.0, 0.0, 0.0, 2.0};
    double force[2] = {1.0, 0.5};
    double omega = 2.0 * 3.14159265358979323846 * 1.3;
    double alpha = 0.1;
    double beta = 0.002;
    double eta = 0.01;
    double u_re[2];
    double u_im[2];
    char text[4096];
    char name[128];
    int index;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    for (index = 0; index < 4; ++index) {
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,ALPHA=%.15g,BETA=%.15g,"
                             "STRUCTURAL=%.15g\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n1.3,1.3\n"
                             "*CLOAD\n1,1,%.15g\n2,1,%.15g\n*END STEP\n",
                             base, blocks[index], alpha, beta, eta,
                             dashpot_two_mode_freq, force[0], force[1]) <
                        (int)sizeof(text),
                "构造双自由度阻尼器稳态输入失败");
        snprintf(name, sizeof(name), "steady_dashpot_2dof_%d.inp", index);
        status = run_steady_case(name, text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 1,
                    "双自由度稳态应保存两阶模态和一个频率点");
        DYN_REQUIRE(dashpot_direct_response(
                        2, k, m, c_values[index], omega, alpha, beta, eta,
                        force, u_re, u_im),
                    "双自由度直接复系数方程求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0],
                               1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_real[6], u_re[1],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[1],
                                   1.0e-6, 1.0e-8),
                  "多自由度阻尼器模态投影应与直接复系数方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 约束下阻尼器模态投影：依赖节点上的 DASHPOT1 应等价于
 * 广义单自由度阻尼系数并给出解析复位移。
 */
void test_steady_state_dashpot_equation_projection(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,2\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n4,2\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n3.\n"
        "*DASHPOT,ELSET=ED\n1\n2.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    double pi = 3.14159265358979323846;
    double omega = 2.0 * pi;
    double real_denom = 100.0 - 5.0 * omega * omega;
    double imag_denom = (2.0 * 5.0 + 0.001 * 100.0 + 2.0) * omega;
    double denom = real_denom * real_denom + imag_denom * imag_denom;
    double u_real = real_denom / denom;
    double u_imag = -imag_denom / denom;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    status = run_steady_case("steady_dashpot_equation.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.mode_count == 1 &&
                  steady_close(result.displacements_real[0], u_real,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_imag[0], u_imag,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_real[6], u_real,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_imag,
                               1.0e-6, 1.0e-8),
              "*EQUATION 下依赖节点阻尼器投影应等价于广义阻尼系数");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响阻尼器的多频率扫描与多 *NODE PRINT 块 DAT 输出：
 * 第一个块打印 N1 位移、第二个块打印 N2 反力，验证实部/虚部块顺序、
 * 块数量与数值和结果数组一致。
 */
void test_steady_state_dashpot_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*NSET,NSET=N1\n1\n"
        "*NSET,NSET=N2\n2\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES12\n3,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,2\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
        "*SPRING,ELSET=ES1\n1\n100.\n"
        "*SPRING,ELSET=ES2\n1\n150.\n"
        "*SPRING,ELSET=ES12\n1,1\n100.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n2.\n"
        "*DASHPOT,ELSET=ED\n1,1\n3.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,2.,3\n"
        "*CLOAD\n1,1,1.\n2,1,0.5\n"
        "*MODAL DAMPING,RAYLEIGH\n,,0.5,0.001\n"
        "*NODE PRINT,NSET=N1\nU\n"
        "*NODE PRINT,NSET=N2\nRF\n"
        "*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double values[3];
    int status;
    int freq_count;
    ccx_int l;

    status = run_steady_case("steady_dashpot_output.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count >= 2,
                "阻尼器扫频测试应产生至少两个频率点");
    freq_count = (int)result.frequency_count;
    snprintf(base, sizeof(base), "%s/steady_dashpot_output", g_dyn_workdir);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    DYN_CHECK(spec.steady_node_print_count == 2 &&
                  strcmp(spec.steady_node_prints[0].nset, "N1") == 0 &&
                  spec.steady_node_prints[0].u == 1 &&
                  strcmp(spec.steady_node_prints[1].nset, "N2") == 0 &&
                  spec.steady_node_prints[1].rf == 1,
              "两个 *NODE PRINT 块应分别保存 N1/U 与 N2/RF");
    DYN_CHECK(count_lines_with(dat_path,
                               "displacements (vx,vy,vz) for set N1") ==
                  2 * freq_count &&
                  count_lines_with(dat_path,
                                   "forces (fx,fy,fz) for set N2") ==
                      2 * freq_count &&
                  count_lines_with(
                      dat_path,
                      "P A R T I C I P A T I O N   F A C T O R S   F O R   "
                      "F R E Q U E N C Y") == freq_count,
              "每个频率点应写出 N1 位移与 N2 反力的实部/虚部块");
    DYN_REQUIRE(steady_read_nodal_block(dat_path,
                                        "displacements (vx,vy,vz)", 1, 1,
                                        values),
                "读取首频率点 N1 实部位移块失败");
    DYN_CHECK(steady_close(values[0], result.displacements_real[0],
                           1.0e-5, 1.0e-9),
              "首频率点 N1 实部位移应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(dat_path,
                                        "displacements (vx,vy,vz)", 2, 1,
                                        values),
                "读取首频率点 N1 虚部位移块失败");
    DYN_CHECK(steady_close(values[0], result.displacements_imag[0],
                           1.0e-5, 1.0e-9),
              "首频率点 N1 虚部位移应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(dat_path,
                                        "forces (fx,fy,fz)", 1, 2,
                                        values),
                "读取首频率点 N2 实部反力矩块失败");
    DYN_CHECK(steady_close(values[0], result.reactions_real[6],
                           1.0e-5, 1.0e-8),
              "首频率点 N2 实部反力应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(dat_path,
                                        "forces (fx,fy,fz)", 2, 2,
                                        values),
                "读取首频率点 N2 虚部反力块失败");
    DYN_CHECK(steady_close(values[0], result.reactions_imag[6],
                           1.0e-5, 1.0e-8),
              "首频率点 N2 虚部反力应与结果数组一致");
    for (l = 0; l < result.frequency_count; ++l) {
        DYN_CHECK(result.frequencies[l] > 0.0 &&
                      isfinite(result.displacements_real[(size_t)l * 6]) &&
                      isfinite(result.displacements_imag[(size_t)l * 6]),
                  "扫频各频率点的复位移应为有限数");
    }
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查阻尼器稳态频响错误边界：零系数频率表在无阻尼共振处仍报奇异；
 * 多模态中阻尼器仅作用于另一模态时共振行无阻尼应报奇异。
 */
void test_steady_state_dashpot_errors(void)
{
    static const char *const zero_table =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*DASHPOT,ELSET=ED\n1\n0.,0.\n0.,100.\n"
        "*BOUNDARY\n1,2,3\n";
    static const char *const two_modes_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,2\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n5,1\n"
        "*SPRING,ELSET=ES1\n1\n100.\n"
        "*SPRING,ELSET=ES2\n1\n400.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n1.\n"
        "*DASHPOT,ELSET=ED\n1\n2.\n"
        "*BOUNDARY\nNALL,2,3\n";
    const double pi = 3.14159265358979323846;
    double mode_frequency = sqrt(1000.0) / (2.0 * pi);
    double second_frequency = sqrt(400.0) / (2.0 * pi);
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                         "%.15g,%.15g\n*CLOAD\n1,1,1.\n*END STEP\n",
                         zero_table, dashpot_sdof_freq, mode_frequency,
                         mode_frequency) < (int)sizeof(text),
                "构造零系数表共振输入失败");
    status = run_steady_case("steady_dashpot_zero_table_res.inp", text,
                             &model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "全零频率表且无全局阻尼在特征频率处应报无阻尼奇异");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
                         "*STEP\n*STEADY STATE DYNAMICS\n%.15g,%.15g\n"
                         "*CLOAD\n2,1,1.\n*END STEP\n",
                         two_modes_base, second_frequency,
                         second_frequency) < (int)sizeof(text),
                "构造第二模态无阻尼共振输入失败");
    status = run_steady_case("steady_dashpot_other_mode_row.inp", text,
                             &model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "阻尼器只作用于另一模态时无阻尼共振行应报奇异");
    free_steady_case(&model, &spec, &result, &modes);
}
