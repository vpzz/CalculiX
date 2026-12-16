#include "test_dynamics_common.h"

/*
 * 单自由度稳态频响指定位移基础模型：节点 1 与节点 2 的 1 自由度由
 * SPRING2 连接（k=1000），节点 2 带 MASS m=1；节点 1 的 1 自由度在
 * 稳态步内由 *BOUNDARY 指定非零简谐幅值。节点 2/3 与节点 1 的 2/3
 * 自由度预先固定。
 */
static const char *const steady_bdy_sdof_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*NSET,NSET=N1\n1\n"
    "*NSET,NSET=N2\n2\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n2,2,3\n";

/*
 * 单自由度频率存储分析步文本。
 */
static const char *const steady_bdy_sdof_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 计算复数除法 (ar+i ai)/(br+i bi)。
 * ar、ai：分子实部/虚部；br、bi：分母实部/虚部；qr、qi：输出实部/虚部。
 */
static void steady_bdy_complex_div(double ar, double ai, double br,
                                   double bi, double *qr, double *qi)
{
    double denom = br * br + bi * bi;

    *qr = (ar * br + ai * bi) / denom;
    *qi = (ai * br - ar * bi) / denom;
}

/*
 * 解二维复系数线性方程组 A x = b，A 为 2x2 行主序复数矩阵。
 * a_re、a_im：2x2 实部/虚部矩阵；b_re、b_im：右端实部/虚部；
 * x_re、x_im：输出解实部/虚部。返回值：行列式非零返回 1，否则返回 0。
 */
static int steady_bdy_solve_2x2(const double a_re[4], const double a_im[4],
                                const double b_re[2], const double b_im[2],
                                double *x_re, double *x_im)
{
    double det_re = a_re[0] * a_re[3] - a_im[0] * a_im[3] -
                    (a_re[1] * a_re[2] - a_im[1] * a_im[2]);
    double det_im = a_re[0] * a_im[3] + a_im[0] * a_re[3] -
                    (a_re[1] * a_im[2] + a_im[1] * a_re[2]);
    double r0_re = b_re[0] * a_re[3] - b_im[0] * a_im[3] -
                   (a_re[1] * b_re[1] - a_im[1] * b_im[1]);
    double r0_im = b_re[0] * a_im[3] + b_im[0] * a_re[3] -
                   (a_re[1] * b_im[1] + a_im[1] * b_re[1]);
    double r1_re = a_re[0] * b_re[1] - a_im[0] * b_im[1] -
                   (b_re[0] * a_re[2] - b_im[0] * a_im[2]);
    double r1_im = a_re[0] * b_im[1] + a_im[0] * b_re[1] -
                   (b_re[0] * a_im[2] + b_im[0] * a_re[2]);

    if (det_re * det_re + det_im * det_im == 0.0) {
        return 0;
    }
    steady_bdy_complex_div(r0_re, r0_im, det_re, det_im, &x_re[0],
                           &x_im[0]);
    steady_bdy_complex_div(r1_re, r1_im, det_re, det_im, &x_re[1],
                           &x_im[1]);
    return 1;
}

/*
 * 按直接复系数方程
 * [(1+i eta+i omega beta) Kff - omega^2 Mff + i omega (alpha Mff + Cff)] uf
 * = -[(1+i eta+i omega beta) Kfb - omega^2 Mfb
 *     + i omega (alpha Mfb + Cfb)] ub
 * 求解两自由度自由位移。
 * kff、mff、cff：2x2 自由块；kfb、mfb、cfb：2x1 边界耦合列；
 * omega：角频率；alpha、beta、eta：Rayleigh 与结构阻尼参数；
 * ub：指定位移实幅值；fre、fim：自由块外载实/虚部；
 * u_re、u_im：输出自由位移实/虚部。返回值：成功返回 1，奇异返回 0。
 */
static int steady_bdy_direct_2dof(const double kff[4], const double mff[4],
                                  const double cff[4], const double kfb[2],
                                  const double mfb[2], const double cfb[2],
                                  double omega, double alpha, double beta,
                                  double eta, double ub, const double fre[2],
                                  const double fim[2], double u_re[2],
                                  double u_im[2])
{
    double a_re[4];
    double a_im[4];
    double b_re[2];
    double b_im[2];
    double omega2 = omega * omega;
    double ks_im = eta + omega * beta;
    int i;
    int j;

    for (i = 0; i < 2; ++i) {
        for (j = 0; j < 2; ++j) {
            int index = i * 2 + j;
            double stiffness = kff[index];
            double mass = mff[index];
            double damping = cff[index];

            a_re[index] = stiffness - omega2 * mass;
            a_im[index] = ks_im * stiffness +
                          omega * (alpha * mass + damping);
        }
        b_re[i] = fre[i] - (kfb[i] - omega2 * mfb[i]) * ub;
        b_im[i] = fim[i] -
                  (ks_im * kfb[i] + omega * (alpha * mfb[i] + cfb[i])) * ub;
    }
    return steady_bdy_solve_2x2(a_re, a_im, b_re, b_im, u_re, u_im);
}

/*
 * 检查无阻尼单自由度简谐振动向指定位移响应：自由质量位移、边界自由度
 * 位移输出、模态坐标与固定/自由节点反力均与解析解一致，且复位移虚部为零。
 */
void test_steady_prescribed_sdof_undamped(void)
{
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.2\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 2.0;
    double lambda = 1000.0;
    double x = lambda - omega * omega;
    double ub = 1.2;
    double u2 = lambda * ub / x;
    double reaction1 = 1000.0 * (ub - u2);
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_bdy_sdof_base,
                         steady_bdy_sdof_freq, step) < (int)sizeof(text),
                "构造单自由度无阻尼指定位移输入失败");
    status = run_steady_case("steady_bdy_sdof_undamped.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 1 && result.mode_count == 1 &&
                    modes.mode_count == 1,
                "单自由度指定位移应产生一个频率点和一个模态");
    DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-10,
                           1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-12,
              "边界固定自由度实部位移应等于指定位移且虚部为零");
    DYN_CHECK(steady_close(result.displacements_real[6], u2, 1.0e-10,
                           1.0e-9) &&
                  fabs(result.displacements_imag[6]) < 1.0e-12,
              "自由质量位移应与解析解 k*Ub/(k-omega^2*m) 一致");
    DYN_CHECK(steady_close(result.modal_factor_real[0],
                           omega * omega * ub / x, 1.0e-10, 1.0e-9) &&
                  fabs(result.modal_factor_imag[0]) < 1.0e-12,
              "指定位移模态坐标应等于 omega^2*A/(lambda-omega^2)");
    DYN_CHECK(steady_close(result.reactions_real[0], reaction1, 1.0e-9,
                           1.0e-8) &&
                  steady_close(result.reactions_real[6], -reaction1, 1.0e-9,
                               1.0e-8) &&
                  fabs(result.reactions_imag[0]) < 1.0e-12,
              "固定节点与自由节点实部反力应满足弹簧内力且虚部为零");
    DYN_CHECK(fabs(result.displacements_real[1]) < 1.0e-15 &&
                  fabs(result.displacements_real[2]) < 1.0e-15,
              "边界节点非活跃平动自由度位移应为零");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查指定位移与实部/虚部外载叠加：单自由度响应、模态坐标、固定节点
 * 位移以及反力均按线性叠加与解析复频响方程一致。
 */
void test_steady_prescribed_sdof_loads(void)
{
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.\n"
        "*CLOAD\n"
        "2,1,3.\n"
        "*CLOAD,LOAD CASE=2\n"
        "2,1,-2.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 2.0;
    double lambda = 1000.0;
    double x = lambda - omega * omega;
    double u_real = (lambda + 3.0) / x;
    double u_imag = -2.0 / x;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_bdy_sdof_base,
                         steady_bdy_sdof_freq, step) < (int)sizeof(text),
                "构造指定位移与外载叠加输入失败");
    status = run_steady_case("steady_bdy_sdof_loads.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], 1.0, 1.0e-10,
                           1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-12,
              "指定位移边界自由度虚部仍应为零");
    DYN_CHECK(steady_close(result.displacements_real[6], u_real, 1.0e-9,
                           1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_imag, 1.0e-9,
                               1.0e-8),
              "指定位移与实/虚部外载叠加位移应与解析解一致");
    DYN_CHECK(steady_close(result.reactions_real[0],
                           1000.0 * (1.0 - u_real), 1.0e-9, 1.0e-8) &&
                  steady_close(result.reactions_imag[0],
                               -1000.0 * u_imag, 1.0e-9, 1.0e-8),
              "边界节点复反力应为 K*u 减去外载");
    DYN_CHECK(steady_close(result.reactions_real[6],
                           1000.0 * (u_real - 1.0) - 3.0, 1.0e-9, 1.0e-8) &&
                  steady_close(result.reactions_imag[6],
                               1000.0 * u_imag + 2.0, 1.0e-9, 1.0e-8),
              "自由节点复反力应扣除实部和虚部外载");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查单自由度指定位移与各类阻尼组合：结构阻尼、模态 Rayleigh 阻尼、
 * 全局 Rayleigh 阻尼、直接模态阻尼以及阻尼器+结构阻尼+Rayleigh 组合，
 * 响应均与对应复频响解析解/direct 复系数方程一致。
 */
void test_steady_prescribed_sdof_damping(void)
{
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.5\n"
        "*END STEP\n";
    static const char *const dashpot_def =
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n"
        "3,1,2\n"
        "*DASHPOT,ELSET=ED\n"
        "1,1\n"
        "20.\n";
    static const char *const step_modal_rayleigh =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.5\n"
        "*MODAL DAMPING,RAYLEIGH\n"
        ",,2.,0.001\n"
        "*END STEP\n";
    static const char *const step_modal_direct =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.5\n"
        "*MODAL DAMPING\n"
        "1,0.4\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 2.0;
    double lambda = 1000.0;
    double omega2 = omega * omega;
    double x = lambda - omega2;
    double ub = 1.5;
    double exp_re;
    double exp_im;
    int status;

    /* 纯结构阻尼：u = Ub*lambda*(1+i eta)/(lambda*(1+i eta)-omega^2)。 */
    {
        double eta = 0.05;
        char damping[128];

        snprintf(damping, sizeof(damping), "*DAMPING,STRUCTURAL=%.15g\n", eta);
        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                             steady_bdy_sdof_base, damping,
                             steady_bdy_sdof_freq, step) < (int)sizeof(text),
                    "构造结构阻尼指定位移输入失败");
        status = run_steady_case("steady_bdy_sdof_struct.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_bdy_complex_div(ub * lambda, ub * lambda * eta, x,
                               eta * lambda, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-9,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "结构阻尼指定位移自由节点位移应与解析解一致");
        DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-10,
                               1.0e-9),
                  "结构阻尼下边界节点实部位移仍应等于指定位移");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 模态 Rayleigh 阻尼：RHS 仅含质量比例项，分母含 alpha+beta*lambda。 */
    {
        double alpha = 2.0;
        double beta = 0.001;
        double fric = alpha + beta * lambda;

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s",
                             steady_bdy_sdof_base, steady_bdy_sdof_freq,
                             step_modal_rayleigh) < (int)sizeof(text),
                    "构造模态 Rayleigh 阻尼指定位移输入失败");
        status = run_steady_case("steady_bdy_sdof_modal_rayleigh.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_bdy_complex_div(ub * lambda,
                               ub * lambda * omega * beta, x,
                               fric * omega, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-9,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "模态 Rayleigh 指定位移位移应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 全局 Rayleigh 阻尼与模态 Rayleigh 阻尼结果一致。 */
    {
        double alpha = 2.0;
        double beta = 0.001;
        double fric = alpha + beta * lambda;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s*DAMPING,ALPHA=%.15g,BETA=%.15g\n%s%s",
                             steady_bdy_sdof_base, alpha, beta,
                             steady_bdy_sdof_freq, step) <
                        (int)sizeof(text),
                    "构造全局 Rayleigh 阻尼指定位移输入失败");
        status = run_steady_case("steady_bdy_sdof_global_rayleigh.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_bdy_complex_div(ub * lambda,
                               ub * lambda * omega * beta, x,
                               fric * omega, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-9,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "全局 Rayleigh 阻尼指定位移应与模态 Rayleigh 结果一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 直接模态阻尼：u = Ub*lambda/(lambda-omega^2+i*omega*2*zeta*sqrt(lambda))。 */
    {
        double zeta = 0.4;
        double fric = 2.0 * zeta * sqrt(lambda);

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s",
                             steady_bdy_sdof_base, steady_bdy_sdof_freq,
                             step_modal_direct) < (int)sizeof(text),
                    "构造直接模态阻尼指定位移输入失败");
        status = run_steady_case("steady_bdy_sdof_modal_direct.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_bdy_complex_div(ub * lambda, 0.0, x, fric * omega, &exp_re,
                               &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-9,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "直接模态阻尼指定位移应等于旧程序约定解析解");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 阻尼器 + 结构阻尼 + 全局 Rayleigh 组合（模态矩阵路径）。 */
    {
        double alpha = 1.0;
        double beta = 0.001;
        double eta = 0.03;
        double c = 20.0;
        char damping[160];

        snprintf(damping, sizeof(damping),
                 "*DAMPING,ALPHA=%.15g,BETA=%.15g,STRUCTURAL=%.15g\n",
                 alpha, beta, eta);
        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s%s",
                             steady_bdy_sdof_base, dashpot_def, damping,
                             steady_bdy_sdof_freq, step) <
                        (int)sizeof(text),
                    "构造阻尼器组合指定位移输入失败");
        status = run_steady_case("steady_bdy_sdof_dashpot.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        steady_bdy_complex_div(
            ub * lambda, ub * (eta * lambda + omega * (beta * lambda + c)),
            x, eta * lambda + omega * (alpha + beta * lambda + c),
            &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-8,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-8, 1.0e-8),
                  "阻尼器与结构/Rayleigh 阻尼组合指定位移应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查双自由度弹簧-质量-阻尼器体系在固定边界自由度指定位移下与直接复
 * 系数方程一致，并验证阻尼器静力耦合项、边界反力与固定自由度输出。
 */
void test_steady_prescribed_multidof_direct(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES12\n1,1,2\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES23\n3,2,3\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,3\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
        "*SPRING,ELSET=ES12\n1,1\n100.\n"
        "*SPRING,ELSET=ES2\n1\n50.\n"
        "*SPRING,ELSET=ES23\n1,1\n80.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n1.5\n"
        "*DASHPOT,ELSET=ED\n1,1\n10.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n3,2,3\n"
        "*DAMPING,ALPHA=1.,BETA=0.001,STRUCTURAL=0.02\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.2,1.2\n"
        "*BOUNDARY\n1,1,1,0.8\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 1.2;
    double kff[4] = {230.0, -80.0, -80.0, 80.0};
    double mff[4] = {2.0, 0.0, 0.0, 1.5};
    double cff[4] = {10.0, 0.0, 0.0, 0.0};
    double kfb[2] = {-100.0, 0.0};
    double mfb[2] = {0.0, 0.0};
    double cfb[2] = {-10.0, 0.0};
    double fre[2] = {0.0, 0.0};
    double fim[2] = {0.0, 0.0};
    double u_re[2];
    double u_im[2];
    double ub = 0.8;
    int status;

    status = run_steady_case("steady_bdy_multidof.inp", input, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 1,
                "双自由度指定位移模型应保存两阶模态");
    DYN_REQUIRE(steady_bdy_direct_2dof(kff, mff, cff, kfb, mfb, cfb, omega,
                                       1.0, 0.001, 0.02, ub, fre, fim,
                                       u_re, u_im),
                "双自由度直接复系数方程求解失败");
    DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                           1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-12,
              "双自由度模型边界自由度位移应等于指定位移");
    DYN_CHECK(steady_close(result.displacements_real[6], u_re[0], 1.0e-6,
                           1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_im[0],
                               1.0e-6, 1.0e-8),
              "自由节点 2 位移应与直接复系数方程一致");
    DYN_CHECK(steady_close(result.displacements_real[12], u_re[1], 1.0e-6,
                           1.0e-8) &&
                  steady_close(result.displacements_imag[12], u_im[1],
                               1.0e-6, 1.0e-8),
              "自由节点 3 位移应与直接复系数方程一致");
    DYN_CHECK(steady_close(result.reactions_real[0],
                           100.0 * (ub - u_re[0]), 1.0e-6, 1.0e-8) &&
                  steady_close(result.reactions_imag[0],
                               -100.0 * u_im[0], 1.0e-6, 1.0e-8),
              "边界节点复反力应等于弹簧内力减外载");
    free_steady_case(&model, &spec, &result, &modes);
    {
        static const char *const table_input =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
            "*ELEMENT,TYPE=SPRING2,ELSET=ES12\n1,1,2\n"
            "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
            "*ELEMENT,TYPE=SPRING2,ELSET=ES23\n3,2,3\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,2\n"
            "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,3\n"
            "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
            "*SPRING,ELSET=ES12\n1,1\n100.\n"
            "*SPRING,ELSET=ES2\n1\n50.\n"
            "*SPRING,ELSET=ES23\n1,1\n80.\n"
            "*MASS,ELSET=EM1\n2.\n"
            "*MASS,ELSET=EM2\n1.5\n"
            "*DASHPOT,ELSET=ED\n1,1\n2.,0.\n18.,2.4\n"
            "*BOUNDARY\n1,2,3\n2,2,3\n3,2,3\n"
            "*DAMPING,ALPHA=1.,BETA=0.001,STRUCTURAL=0.02\n"
            "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
            "*STEP\n*STEADY STATE DYNAMICS\n1.2,1.2\n"
            "*BOUNDARY\n1,1,1,0.8\n"
            "*END STEP\n";

        status = run_steady_case("steady_bdy_multidof_table.inp",
                                 table_input, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[6], u_re[0],
                               1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[0],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_real[12], u_re[1],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[12], u_im[1],
                                   1.0e-6, 1.0e-8),
                  "频率表阻尼器在目标频率等效系数下应与常值阻尼结果一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查桁架与梁单元在指定位移下的稳态频响与直接复系数方程一致：
 * 采用极小密度加集中 MASS 使边界一致质量耦合可忽略，比较轴向自由节点
 * 复位移及边界节点指定位移，并验证结构阻尼与 Rayleigh 阻尼组合。
 */
void test_steady_prescribed_truss_beam_direct(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.e-9\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*DAMPING,ALPHA=0.5,BETA=0.002,STRUCTURAL=0.01\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BOUNDARY\n1,1,1,0.7\n"
        "*END STEP\n";
    static const char *const beam_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.e-9\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,6\n2,2,6\n"
        "*DAMPING,ALPHA=0.5,BETA=0.002,STRUCTURAL=0.01\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BOUNDARY\n1,1,1,0.7\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 0.4;
    double omega2 = omega * omega;
    double alpha = 0.5;
    double beta = 0.002;
    double eta = 0.01;
    double ub = 0.7;
    double stiffness[2] = {1000.0, 10.0};
    const char *names[2] = {"steady_bdy_truss.inp", "steady_bdy_beam.inp"};
    const char *inputs[2] = {truss_input, beam_input};
    int index;
    int status;

    for (index = 0; index < 2; ++index) {
        double k = stiffness[index];
        double ks_im = eta + omega * beta;
        double exp_re;
        double exp_im;

        status = run_steady_case(names[index], inputs[index], &model, &spec,
                                 &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count >= 1 && result.frequency_count == 1,
                    "桁架/梁指定位移应至少产生一阶模态");
        steady_bdy_complex_div(k * ub, k * ub * ks_im, k - omega2, 
                               k * ks_im + omega * alpha,
                               &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                               1.0e-9),
                  "桁架/梁边界节点位移应等于指定位移");
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re, 1.0e-4,
                               1.0e-6) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-4, 1.0e-6),
                  "桁架/梁指定位移自由节点复位移应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 多点约束与稳态指定位移：依赖节点自由度等于自由节点
 * 加指定位移偏移时的位移、质量耦合与边界反力与解析解一致。
 */
void test_steady_prescribed_equation_mpc(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES2\n2,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,3\n"
        "*SPRING,ELSET=ES1\n1\n100.\n"
        "*SPRING,ELSET=ES2\n1,1\n50.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n3.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n3\n3,1,1.,2,1,-1.,1,1,-1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BOUNDARY\n1,1,1,1.\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 0.4;
    double omega2 = omega * omega;
    double ub = 1.0;
    double u2 = (50.0 + 3.0 * omega2) * ub / (150.0 - 5.0 * omega2);
    double u3 = u2 + ub;
    int status;

    status = run_steady_case("steady_bdy_equation_mpc.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                           1.0e-9),
              "多点约束模型边界自由度位移应等于指定位移");
    DYN_CHECK(steady_close(result.displacements_real[6], u2, 1.0e-7,
                           1.0e-8) &&
                  steady_close(result.displacements_real[12], u3, 1.0e-7,
                               1.0e-8),
              "多点约束依赖节点位移应满足 u3=u2+u1 且与解析解一致");
    DYN_CHECK(steady_close(result.reactions_real[0],
                           50.0 * (ub - u2), 1.0e-7, 1.0e-8),
              "多点约束模型边界节点反力应为弹簧内力");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态指定位移的输出与错误边界：多个 *NODE PRINT 块的实部/虚部 U/RF
 * 数值、DAT 块顺序、零指定位移与未指定边界结果一致、无阻尼共振奇异、
 * 全局非零约束与频率存储步非零边界拒绝，以及稳态振幅/重复冲突报错。
 */
void test_steady_prescribed_output_and_errors(void)
{
    static const char *const output_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,1.2\n"
        "*NODE PRINT,NSET=N1\n"
        "U,RF\n"
        "*NODE PRINT,NSET=N2\n"
        "U,RF\n"
        "*END STEP\n";
    static const char *const zero_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BOUNDARY\n"
        "1,1,1,0.\n"
        "*CLOAD\n2,1,1.5\n"
        "*END STEP\n";
    static const char *const plain_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*CLOAD\n2,1,1.5\n"
        "*END STEP\n";
    static const char *const fixed_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const resonance_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,10.,3\n"
        "*BOUNDARY\n1,1,1,1.\n"
        "*END STEP\n";
    static const char *const global_nonzero_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1,1,0.5\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n*END STEP\n";
    static const char *const step1_nonzero_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*BOUNDARY\n1,1,1,0.5\n"
        "*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n*END STEP\n";
    static const char *const amplitude_def =
        "*AMPLITUDE,NAME=AMP\n0.,0.,1.,0.\n";
    static const char *const amplitude_step =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BOUNDARY,AMPLITUDE=AMP\n1,1,1,1.\n"
        "*END STEP\n";
    static const char *const conflict_input =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BOUNDARY\n1,1,1,1.\n"
        "*BOUNDARY\n1,1,1,2.\n"
        "*END STEP\n";
    char text[4096];
    char base_path[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double values[3];
    double reference_real[7];
    double reference_imag[7];
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_bdy_sdof_base,
                         steady_bdy_sdof_freq, output_step) <
                    (int)sizeof(text),
                "构造指定位移输出输入失败");
    status = run_steady_case("steady_bdy_output.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base_path, sizeof(base_path), "%s/steady_bdy_output",
             g_dyn_workdir);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base_path, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_path);
    DYN_CHECK(count_lines_with(dat_path, "displacements (vx,vy,vz)") == 4 &&
                  count_lines_with(dat_path, "forces (fx,fy,fz)") == 4,
              "两个 *NODE PRINT 块应在实部/虚部各写出两套 U/RF 块");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      1, 1, values) &&
                  steady_close(values[0], 1.2, 1.0e-6, 1.0e-8),
              "首块实部位移应写出边界节点指定位移");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      2, 2, values) &&
                  steady_close(values[0], 1000.0 * 1.2 /
                                              (1000.0 -
                                               4.0 * 3.14159265358979323846 *
                                                   3.14159265358979323846 *
                                                   4.0),
                               1.0e-5, 1.0e-8),
              "第二块实部位移应写出自由质量节点位移");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      3, 1, values) &&
                  fabs(values[0]) < 1.0e-12 &&
                  steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                          4, 2, values) &&
                  fabs(values[0]) < 1.0e-12,
              "虚部位移块在无虚部载荷时为零");
    DYN_CHECK(steady_read_nodal_block(dat_path, "forces (fx,fy,fz)", 1, 1,
                                      values) &&
                  steady_read_nodal_block(dat_path, "forces (fx,fy,fz)", 3, 1,
                                          values) &&
                  fabs(values[0]) < 1.0e-12,
              "实部/虚部反力块应按请求写出且虚部为零");
    free_steady_case(&model, &spec, &result, &modes);

    /* 模型已预先固定节点 1 的 1 自由度时，稳态步零幅值覆盖与无覆盖一致。 */
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", fixed_base,
                         steady_bdy_sdof_freq, zero_step) <
                    (int)sizeof(text),
                "构造零幅值覆盖回归输入失败");
    status = run_steady_case("steady_bdy_zero_override.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    reference_real[0] = result.displacements_real[0];
    reference_imag[0] = result.displacements_imag[0];
    reference_real[1] = result.displacements_real[6];
    reference_imag[1] = result.displacements_imag[6];
    reference_real[2] = result.reactions_real[0];
    reference_imag[2] = result.reactions_imag[0];
    free_steady_case(&model, &spec, &result, &modes);
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", fixed_base,
                         steady_bdy_sdof_freq, plain_step) <
                    (int)sizeof(text),
                "构造无覆盖回归输入失败");
    status = run_steady_case("steady_bdy_plain_regression.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.steady_boundary_override_count == 0 &&
                  steady_close(result.displacements_real[6], reference_real[1],
                               1.0e-10, 1.0e-9) &&
                  steady_close(result.displacements_imag[6], reference_imag[1],
                               1.0e-10, 1.0e-9) &&
                  steady_close(result.reactions_real[0], reference_real[2],
                               1.0e-10, 1.0e-9),
              "稳态零幅值覆盖与无 *BOUNDARY 覆盖结果应完全一致");
    free_steady_case(&model, &spec, &result, &modes);

    status = run_steady_case("steady_bdy_resonance.inp", resonance_input,
                             &model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "指定位移无阻尼在模态频率处应报奇异错误");
    free_steady_case(&model, &spec, &result, &modes);

    status = run_steady_case("steady_bdy_global_nonzero.inp",
                             global_nonzero_input, &model, &spec, &result,
                             &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "模型全局非零") != NULL,
              "模型全局非零约束在稳态频响应明确拒绝");
    free_steady_case(&model, &spec, &result, &modes);

    status = run_steady_case("steady_bdy_step1_nonzero.inp",
                             step1_nonzero_input, &model, &spec, &result,
                             &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "模型全局非零") != NULL,
              "频率存储步非零边界不得被当作稳态覆盖而应被拒绝");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         steady_bdy_sdof_base, amplitude_def,
                         steady_bdy_sdof_freq, amplitude_step) <
                    (int)sizeof(text),
                "构造振幅边界错误输入失败");
    status = run_steady_case("steady_bdy_amp_err.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "不支持振幅") != NULL,
              "稳态 *BOUNDARY,AMPLITUDE 应明确报错");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s",
                         steady_bdy_sdof_base, steady_bdy_sdof_freq,
                         conflict_input) < (int)sizeof(text),
                "构造冲突边界错误输入失败");
    status = run_steady_case("steady_bdy_conflict_err.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "重复定义冲突") != NULL,
              "稳态步重复冲突指定位移应明确报错");
    free_steady_case(&model, &spec, &result, &modes);
}
