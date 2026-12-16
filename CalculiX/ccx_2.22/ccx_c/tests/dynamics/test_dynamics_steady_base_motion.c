#include "test_dynamics_common.h"

/*
 * 单自由度稳态基础运动基础模型：SPRING2（k=1000）连接节点 1、2 的
 * 1 自由度，节点 2 带质量 m=1；节点 1 的 1～3 自由度与节点 2 的
 * 2～3 自由度预先固定为零位移，节点 1 的 1 自由度可作为基础运动方向。
 */
static const char *const base_motion_sdof =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 频率存储第一分析步文本。
 */
static const char *const base_motion_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 线性随频率变化振幅曲线：A(f)=0.1*f（f 单位 cycles/time）。
 */
static const char *const base_motion_linear_amp =
    "*AMPLITUDE,NAME=ALIN\n0.,0.,100.,10.\n";

/*
 * 常数幅值 1.5 与 1.2 的振幅曲线定义。
 */
static const char *const base_motion_const_amp =
    "*AMPLITUDE,NAME=A1\n0.,1.5,100.,1.5\n";
static const char *const base_motion_const_12_amp =
    "*AMPLITUDE,NAME=A1\n0.,1.2,100.,1.2\n";

/*
 * 计算复数除法 (ar+i ai)/(br+i bi)。
 * ar、ai：分子实部/虚部；br、bi：分母实部/虚部；qr、qi：输出实部/虚部。
 */
static void bm_complex_div(double ar, double ai, double br, double bi,
                           double *qr, double *qi)
{
    double denom = br * br + bi * bi;

    *qr = (ar * br + ai * bi) / denom;
    *qi = (ai * br - ar * bi) / denom;
}

/*
 * 求解 2x2 复系数线性方程组 A x = b（A 行主序实部/虚部矩阵）。
 * a_re、a_im：2x2 实部/虚部矩阵；b_re、b_im：右端实部/虚部；
 * x_re、x_im：输出解实部/虚部。返回值：行列式非零返回 1，否则返回 0。
 */
static int bm_solve_2x2(const double a_re[4], const double a_im[4],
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
    bm_complex_div(r0_re, r0_im, det_re, det_im, &x_re[0], &x_im[0]);
    bm_complex_div(r1_re, r1_im, det_re, det_im, &x_re[1], &x_im[1]);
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
static int bm_direct_2dof(const double kff[4], const double mff[4],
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

            a_re[index] = kff[index] - omega2 * mff[index];
            a_im[index] = ks_im * kff[index] +
                          omega * (alpha * mff[index] + cff[index]);
        }
        b_re[i] = fre[i] - (kfb[i] - omega2 * mfb[i]) * ub;
        b_im[i] = fim[i] -
                  (ks_im * kfb[i] + omega * (alpha * mfb[i] + cfb[i])) * ub;
    }
    return bm_solve_2x2(a_re, a_im, b_re, b_im, u_re, u_im);
}

/*
 * 检查单自由度 DISPLACEMENT 基础运动：幅值曲线随频率变化，多个频率点
 * 的固定边界位移、自由质量位移、模态坐标、反力及虚部零值应与解析解
 * u2 = Ub(f)*k/(k-omega^2*m) 一致。
 */
void test_steady_base_motion_sdof_displacement(void)
{
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,4.,3\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=ALIN,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    ccx_int l;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_linear_amp,
                         base_motion_freq, step) < (int)sizeof(text),
                "构造单自由度位移基础运动输入失败");
    status = run_steady_case("steady_base_sdof_disp.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 3 && result.mode_count == 1 &&
                    spec.steady_base_motion_count == 1 &&
                    spec.steady_base_motions[0].acceleration == 0,
                "位移基础运动应产生三个频率点并保存请求");
    for (l = 0; l < result.frequency_count; ++l) {
        double frequency = result.frequencies[l];
        double omega = result.omegas[l];
        double ub = 0.1 * frequency;
        double denominator = 1000.0 - omega * omega;
        double u2 = ub * 1000.0 / denominator;
        double q = omega * omega * ub / denominator;
        size_t base = (size_t)l * (size_t)model.node_count * 6;
        double reaction = 1000.0 * (ub - u2);

        DYN_CHECK(steady_close(result.displacements_real[base], ub,
                               1.0e-10, 1.0e-9) &&
                      steady_close(result.displacements_real[base + 6], u2,
                                   1.0e-9, 1.0e-8),
                  "位移基础运动边界与自由质量实部位移应与解析解一致");
        DYN_CHECK(fabs(result.displacements_imag[base]) < 1.0e-12 &&
                      fabs(result.displacements_imag[base + 6]) < 1.0e-12,
                  "无阻尼基座位移激励虚部位移应为零");
        DYN_CHECK(steady_close(result.modal_factor_real[l], q, 1.0e-9,
                               1.0e-8) &&
                      steady_close(result.reactions_real[base], reaction,
                                   1.0e-9, 1.0e-8) &&
                      steady_close(result.reactions_real[base + 6],
                                   -reaction, 1.0e-9, 1.0e-8),
                  "位移基础运动模态坐标与复反力应与解析解一致");
        DYN_CHECK(fabs(result.displacements_real[base + 1]) < 1.0e-15 &&
                      fabs(result.displacements_real[base + 2]) < 1.0e-15,
                  "边界节点非基础运动方向位移应为零");
    }
    DYN_CHECK(fabs(result.frequencies[0] - 2.0) < 1.0e-10 &&
                  fabs(result.frequencies[1] - 3.0) < 1.0e-10 &&
                  fabs(result.frequencies[2] - 4.0) < 1.0e-10,
              "稳态频响应保留三个不同频率点");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查单自由度 ACCELERATION 基础运动：幅值按 -A(f)/omega^2 转换为边界
 * 位移幅值，多点频率下振幅曲线变化、符号、自由质量位移、反力及缺省
 * TYPE 等价于显式 ACCELERATION 均与解析解一致。
 */
void test_steady_base_motion_sdof_acceleration(void)
{
    static const char *const step_sweep =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "1.,3.,3\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=ALIN,TYPE=ACCELERATION\n"
        "*END STEP\n";
    static const char *const step_default =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1\n"
        "*END STEP\n";
    static const char *const step_explicit =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    ccx_int l;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_linear_amp,
                         base_motion_freq, step_sweep) < (int)sizeof(text),
                "构造单自由度加速度基础运动输入失败");
    status = run_steady_case("steady_base_sdof_accel.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 3 &&
                    spec.steady_base_motions[0].acceleration == 1,
                "加速度基础运动应保存 ACCELERATION 类型");
    for (l = 0; l < result.frequency_count; ++l) {
        double frequency = result.frequencies[l];
        double omega = result.omegas[l];
        double amplitude = 0.1 * frequency;
        double ub = amplitude / (-omega * omega);
        double u2 = ub * 1000.0 / (1000.0 - omega * omega);
        double reaction = 1000.0 * (ub - u2);
        size_t base = (size_t)l * (size_t)model.node_count * 6;

        DYN_CHECK(ub < 0.0 &&
                      steady_close(result.displacements_real[base], ub,
                                   1.0e-9, 1.0e-10) &&
                      steady_close(result.displacements_real[base + 6], u2,
                                   1.0e-8, 1.0e-9),
                  "加速度基础运动位移幅值应按 -A/omega^2 转换且符号正确");
        DYN_CHECK(fabs(result.displacements_imag[base]) < 1.0e-15 &&
                      fabs(result.displacements_imag[base + 6]) < 1.0e-15,
                  "加速度基础运动无阻尼虚部位移应为零");
        DYN_CHECK(steady_close(result.reactions_real[base], reaction,
                               1.0e-8, 1.0e-9) &&
                      steady_close(result.reactions_real[base + 6],
                                   -reaction, 1.0e-8, 1.0e-9),
                  "加速度基础运动复反力应与弹簧内力一致");
    }
    free_steady_case(&model, &spec, &result, &modes);

    {
        double default_disp;
        double explicit_disp;

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             base_motion_freq, step_default) <
                        (int)sizeof(text),
                    "构造缺省 TYPE 加速度基础运动输入失败");
        status = run_steady_case("steady_base_sdof_default.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        default_disp = result.displacements_real[0];
        DYN_CHECK(spec.steady_base_motions[0].acceleration == 1 &&
                      steady_close(default_disp,
                                   1.5 / (-(2.0 * 3.14159265358979323846 *
                                            2.0) *
                                          (2.0 * 3.14159265358979323846 *
                                           2.0)),
                                   1.0e-9, 1.0e-10),
                  "缺省 TYPE 应等价于 ACCELERATION 与 -A/omega^2 转换");
        free_steady_case(&model, &spec, &result, &modes);

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             base_motion_freq, step_explicit) <
                        (int)sizeof(text),
                    "构造显式 ACCELERATION 基础运动输入失败");
        status = run_steady_case("steady_base_sdof_explicit.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        explicit_disp = result.displacements_real[0];
        DYN_CHECK(default_disp == explicit_disp,
                  "缺省与显式 TYPE=ACCELERATION 结果应完全一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查基础运动与阻尼组合：结构阻尼、模态 Rayleigh 阻尼、直接模态阻尼
 * 以及阻尼器+结构阻尼+全局 Rayleigh 组合下的单自由度复位移、虚部边界
 * 位移零值与复反力均与解析公式一致（边界位移幅值可为位移或加速度形式）。
 */
void test_steady_base_motion_sdof_damping(void)
{
    static const char *const step_disp =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    static const char *const modal_rayleigh =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n*END STEP\n";
    static const char *const modal_direct =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*MODAL DAMPING\n1,0.4\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n*END STEP\n";
    static const char *const dashpot_def =
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n3,1,2\n"
        "*DASHPOT,ELSET=ED\n1,1\n20.\n";
    static const char *const step_dashpot =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 2.0;
    double omega2 = omega * omega;
    double lambda = 1000.0;
    double x = lambda - omega2;
    double amplitude = 1.5;
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    /* 结构阻尼 + DISPLACEMENT 基础运动。 */
    {
        double eta = 0.05;
        double exp_re;
        double exp_im;
        char damping[128];

        snprintf(damping, sizeof(damping), "*DAMPING,STRUCTURAL=%.15g\n",
                 eta);
        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             damping, base_motion_freq, step_disp) <
                        (int)sizeof(text),
                    "构造结构阻尼基础运动输入失败");
        status = run_steady_case("steady_base_sdof_struct.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        bm_complex_div(amplitude * lambda, amplitude * lambda * eta, x,
                       eta * lambda, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re,
                               1.0e-9, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "结构阻尼基础运动自由质量位移应与解析解一致");
        DYN_CHECK(steady_close(result.displacements_real[0], amplitude,
                               1.0e-10, 1.0e-9) &&
                      fabs(result.displacements_imag[0]) < 1.0e-12 &&
                      steady_close(result.reactions_real[0],
                                   1000.0 * (amplitude -
                                             result.displacements_real[6]),
                                   1.0e-8, 1.0e-8) &&
                      steady_close(result.reactions_imag[0],
                                   -1000.0 * result.displacements_imag[6],
                                   1.0e-8, 1.0e-8),
                  "结构阻尼基础运动边界位移与复反力应一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 模态 Rayleigh 阻尼 + ACCELERATION 基础运动。 */
    {
        double alpha = 2.0;
        double beta = 0.001;
        double fric = alpha + beta * lambda;
        double ub = amplitude / (-omega2);
        double exp_re;
        double exp_im;

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             base_motion_freq, modal_rayleigh) <
                        (int)sizeof(text),
                    "构造模态 Rayleigh 基础运动输入失败");
        status = run_steady_case("steady_base_sdof_modal_rayleigh.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        bm_complex_div(ub * lambda, ub * lambda * omega * beta, x,
                       fric * omega, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re,
                               1.0e-9, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8) &&
                      steady_close(result.displacements_real[0], ub,
                                   1.0e-10, 1.0e-9),
                  "模态 Rayleigh 加速度基础运动位移应与解析解一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 直接模态阻尼 + ACCELERATION 基础运动。 */
    {
        double zeta = 0.4;
        double fric = 2.0 * zeta * sqrt(lambda);
        double ub = amplitude / (-omega2);
        double exp_re;
        double exp_im;

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             base_motion_freq, modal_direct) <
                        (int)sizeof(text),
                    "构造直接模态阻尼基础运动输入失败");
        status = run_steady_case("steady_base_sdof_modal_direct.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        bm_complex_div(ub * lambda, 0.0, x, fric * omega, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re,
                               1.0e-9, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-9, 1.0e-8),
                  "直接模态阻尼基础运动位移应按旧程序约定解析解一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    /* 阻尼器 + 结构阻尼 + 全局 Rayleigh 组合 + DISPLACEMENT 基础运动。 */
    {
        double alpha = 1.0;
        double beta = 0.001;
        double eta = 0.03;
        double c = 20.0;
        double exp_re;
        double exp_im;
        char damping[160];

        snprintf(damping, sizeof(damping),
                 "*DAMPING,ALPHA=%.15g,BETA=%.15g,STRUCTURAL=%.15g\n",
                 alpha, beta, eta);
        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s%s%s",
                             base_motion_sdof, base_motion_const_amp,
                             dashpot_def, damping, base_motion_freq,
                             step_dashpot) < (int)sizeof(text),
                    "构造阻尼器组合基础运动输入失败");
        status = run_steady_case("steady_base_sdof_dashpot.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        bm_complex_div(
            amplitude * lambda,
            amplitude * (eta * lambda + omega * (beta * lambda + c)), x,
            eta * lambda + omega * (alpha + beta * lambda + c), &exp_re,
            &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re,
                               1.0e-8, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-8, 1.0e-8),
                  "阻尼器与结构/Rayleigh 组合基础运动应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查基础运动与双自由度弹簧-质量-阻尼器体系：自由位移与直接复系数
 * 方程一致，边界位移、复反力正确，频率表阻尼器等效系数结果与常值
 * 阻尼器一致。
 */
void test_steady_base_motion_multidof_direct(void)
{
    static const char *const base =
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
        "*AMPLITUDE,NAME=A1\n0.,0.8,100.,0.8\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*DAMPING,ALPHA=1.,BETA=0.001,STRUCTURAL=0.02\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.2,1.2\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    static const char *const dashpot_const = "*DASHPOT,ELSET=ED\n1,1\n10.\n";
    static const char *const dashpot_table =
        "*DASHPOT,ELSET=ED\n1,1\n2.,0.\n18.,2.4\n";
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

    {
        char input[8192];
        const char *amp_pos = strstr(base, "*AMPLITUDE");
        size_t prefix_len;

        DYN_REQUIRE(amp_pos != NULL, "定位基础模型振幅位置失败");
        prefix_len = (size_t)(amp_pos - base);
        DYN_REQUIRE(snprintf(input, sizeof(input), "%.*s%s%s",
                             (int)prefix_len, base, dashpot_const,
                             amp_pos) < (int)sizeof(input),
                    "构造双自由度基础运动输入失败");
        status = run_steady_case("steady_base_multidof.inp", input, &model,
                                 &spec, &result, &modes, &error);
    }
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 1,
                "双自由度基础运动应保存两阶模态");
    DYN_REQUIRE(bm_direct_2dof(kff, mff, cff, kfb, mfb, cfb, omega, 1.0,
                               0.001, 0.02, ub, fre, fim, u_re, u_im),
                "双自由度直接复系数方程求解失败");
    DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                           1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-12,
              "双自由度基础运动边界实部位移应等于指定位移");
    DYN_CHECK(steady_close(result.displacements_real[6], u_re[0], 1.0e-6,
                           1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_im[0],
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_real[12], u_re[1],
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_imag[12], u_im[1],
                               1.0e-6, 1.0e-8),
              "双自由度基础运动自由节点位移应与直接复方程一致");
    DYN_CHECK(steady_close(result.reactions_real[0],
                           100.0 * (ub - u_re[0]), 1.0e-6, 1.0e-8) &&
                  steady_close(result.reactions_imag[0],
                               -100.0 * u_im[0], 1.0e-6, 1.0e-8),
              "双自由度基础运动边界复反力应等于弹簧内力");
    free_steady_case(&model, &spec, &result, &modes);

    {
        char input[8192];
        const char *amp_pos = strstr(base, "*AMPLITUDE");
        size_t prefix_len = (size_t)(amp_pos - base);

        DYN_REQUIRE(snprintf(input, sizeof(input), "%.*s%s%s",
                             (int)prefix_len, base, dashpot_table,
                             amp_pos) < (int)sizeof(input),
                    "构造频率表阻尼器基础运动输入失败");
        status = run_steady_case("steady_base_multidof_table.inp", input,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[6], u_re[0],
                               1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[0],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_real[12], u_re[1],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[12], u_im[1],
                                   1.0e-6, 1.0e-8),
                  "频率表阻尼器在目标频率等效系数下应与常值结果一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查桁架与梁单元在 ACCELERATION 基础运动下的稳态频响与直接复方程
 * 一致：采用极小密度加集中质量，比较边界位移与自由节点复位移。
 */
void test_steady_base_motion_truss_beam_direct(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.e-9\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MASS,ELSET=EM\n1.\n"
        "*AMPLITUDE,NAME=A1\n0.,0.7,100.,0.7\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*DAMPING,ALPHA=0.5,BETA=0.002,STRUCTURAL=0.01\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*END STEP\n";
    static const char *const beam_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.e-9\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*MASS,ELSET=EM\n1.\n"
        "*AMPLITUDE,NAME=A1\n0.,0.7,100.,0.7\n"
        "*BOUNDARY\n1,1,6\n2,2,6\n"
        "*DAMPING,ALPHA=0.5,BETA=0.002,STRUCTURAL=0.01\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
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
    double ub = 0.7 / (-omega2);
    double stiffness[2] = {1000.0, 10.0};
    const char *names[2] = {"steady_base_truss.inp", "steady_base_beam.inp"};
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
                    "桁架/梁基础运动应至少产生一阶模态");
        bm_complex_div(k * ub, k * ub * ks_im, k - omega2,
                       k * ks_im + omega * alpha, &exp_re, &exp_im);
        DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                               1.0e-9) &&
                      fabs(result.displacements_imag[0]) < 1.0e-12,
                  "桁架/梁基础运动边界位移应等于加速度转换位移");
        DYN_CHECK(steady_close(result.displacements_real[6], exp_re,
                               1.0e-4, 1.0e-6) &&
                      steady_close(result.displacements_imag[6], exp_im,
                                   1.0e-4, 1.0e-6),
                  "桁架/梁基础运动自由节点复位移应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查多个 DOF 基础运动叠加及与阶段65常值指定位移覆盖的线性组合：
 * 两个正交方向分别施加 DISPLACEMENT 与 ACCELERATION 基础运动，方向 1
 * 再叠加步内常量指定位移覆盖，节点自由位移与解析线性叠加一致。
 */
void test_steady_base_motion_multiple_dofs_and_override(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=E2\n2,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
        "*SPRING,ELSET=E1\n1,1\n1000.\n"
        "*SPRING,ELSET=E2\n2,2\n2000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*AMPLITUDE,NAME=A2\n0.,0.5,10.,0.5\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,1.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A2,TYPE=ACCELERATION\n"
        "*BOUNDARY\n1,1,1,0.25\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 1.0;
    double omega2 = omega * omega;
    double ub1 = 0.25 + 1.0;
    double ub2 = 0.5 / (-omega2);
    double u2_dof1 = ub1 * 1000.0 / (1000.0 - omega2);
    double u2_dof2 = ub2 * 2000.0 / (2000.0 - omega2);
    int status;

    status = run_steady_case("steady_base_multi_override.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 1 &&
                    spec.steady_base_motion_count == 2 &&
                    spec.steady_boundary_override_count == 1,
                "多方向基础运动与步内覆盖应同时生效");
    DYN_CHECK(steady_close(result.displacements_real[0], ub1, 1.0e-9,
                           1.0e-9) &&
                  steady_close(result.displacements_real[1], ub2, 1.0e-9,
                               1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-12 &&
                  fabs(result.displacements_imag[1]) < 1.0e-12,
              "多方向基础运动与常量覆盖应在固定自由度线性叠加");
    DYN_CHECK(steady_close(result.displacements_real[6], u2_dof1, 1.0e-8,
                           1.0e-8) &&
                  steady_close(result.displacements_real[7], u2_dof2,
                               1.0e-8, 1.0e-8) &&
                  fabs(result.displacements_imag[6]) < 1.0e-12 &&
                  fabs(result.displacements_imag[7]) < 1.0e-12,
              "多方向基础运动自由节点位移应与方向解析解一致");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查基础运动与 *EQUATION 多点约束依赖偏移：依赖节点位移等于自由节点
 * 加基础运动偏移，质量耦合与边界反力与解析解一致。
 */
void test_steady_base_motion_equation_mpc(void)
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
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n3\n3,1,1.,2,1,-1.,1,1,-1.\n"
        "*AMPLITUDE,NAME=A1\n0.,1.,10.,1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n0.4,0.4\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 0.4;
    double omega2 = omega * omega;
    double ub = 1.0 / (-omega2);
    double u2 = (50.0 + 3.0 * omega2) * ub / (150.0 - 5.0 * omega2);
    double u3 = u2 + ub;
    int status;

    status = run_steady_case("steady_base_equation_mpc.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], ub, 1.0e-9,
                           1.0e-10),
              "多点约束基础运动边界位移应等于加速度转换位移");
    DYN_CHECK(steady_close(result.displacements_real[6], u2, 1.0e-7,
                           1.0e-8) &&
                  steady_close(result.displacements_real[12], u3, 1.0e-7,
                               1.0e-8),
              "多点约束依赖节点位移应满足 u3=u2+ub 且与解析解一致");
    DYN_CHECK(steady_close(result.reactions_real[0], 50.0 * (ub - u2),
                           1.0e-7, 1.0e-8),
              "多点约束基础运动边界节点反力应为弹簧内力");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查基础运动结果输出：多个 *NODE PRINT 块的实部/虚部 U/ROT/RF 块
 * 数量与数值，以及 *NODE FILE 请求 U/ROT/RF/PU 时 FRD 位移实部块、
 * 幅值相位块与既有输出共存。
 */
void test_steady_base_motion_output_and_frd(void)
{
    static const char *const step =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=N1\nU,ROT,RF\n"
        "*NODE PRINT,NSET=N2\nU\n"
        "*NODE FILE\nU,ROT,RF,PU\n"
        "*END STEP\n";
    char text[4096];
    char base_path[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double values[3];
    double frd_values[6];
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi * 2.0;
    double ub = 1.2;
    double u2 = ub * 1000.0 / (1000.0 - omega * omega);
    double reaction = 1000.0 * (ub - u2);
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_const_12_amp,
                         base_motion_freq, step) < (int)sizeof(text),
                "构造基础运动输出输入失败");
    status = run_steady_case("steady_base_output.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base_path, sizeof(base_path), "%s/steady_base_output",
             g_dyn_workdir);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base_path, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_path);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base_path);
    DYN_CHECK(count_lines_with(dat_path, "displacements (vx,vy,vz)") == 4 &&
                  count_lines_with(dat_path, "forces (fx,fy,fz)") == 2 &&
                  count_lines_with(dat_path,
                                   "rotations (rotx,roty,rotz)") == 2,
              "基础运动应写出实部/虚部 U/ROT/RF DAT 块");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      1, 1, values) &&
                  steady_close(values[0], ub, 1.0e-6, 1.0e-8),
              "首块实部位移应写出边界基础位移");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      2, 2, values) &&
                  steady_close(values[0], u2, 1.0e-5, 1.0e-8),
              "第二块实部位移应写出自由质量节点位移");
    DYN_CHECK(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                      3, 1, values) &&
                  fabs(values[0]) < 1.0e-12 &&
                  steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                          4, 2, values) &&
                  fabs(values[0]) < 1.0e-12,
              "虚部位移块在实基础运动下应为零");
    DYN_CHECK(steady_read_nodal_block(dat_path, "forces (fx,fy,fz)", 1, 1,
                                      values) &&
                  steady_close(values[0], reaction, 1.0e-5, 1.0e-8) &&
                  steady_read_nodal_block(dat_path, "forces (fx,fy,fz)", 2, 1,
                                          values) &&
                  fabs(values[0]) < 1.0e-12,
              "基础运动实部/虚部反力块应正确写出");
    DYN_CHECK(file_contains(frd_path, " -4  DISP") &&
                  file_contains(frd_path, " -4  DISPI") &&
                  file_contains(frd_path, " -4  ROT") &&
                  file_contains(frd_path, " -4  ROTI") &&
                  file_contains(frd_path, " -4  FORC") &&
                  file_contains(frd_path, " -4  FORCI") &&
                  file_contains(frd_path, " -4  PDISP"),
              "基础运动 FRD 应包含 U/ROT/RF 实虚部与 PDISP 块");
    DYN_CHECK(read_frd_last_block(frd_path, "DISP", &model, 3,
                                  frd_values) &&
                  steady_close(frd_values[0], ub, 1.0e-6, 1.0e-8) &&
                  steady_close(frd_values[3], u2, 1.0e-5, 1.0e-8),
              "基础运动 FRD DISP 实部位移应与解析解一致");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查基础运动回归与错误边界：零幅值基础运动与无基础运动加外载结果
 * 一致、无固定自由度方向无响应、无阻尼共振奇异、振幅索引越界与振幅
 * 非有限报错、模型全局非零约束拒绝以及非稳态分析入口拒绝请求。
 */
void test_steady_base_motion_regression_and_errors(void)
{
    static const char *const zero_amp =
        "*AMPLITUDE,NAME=AZ\n0.,0.,100.,0.\n";
    static const char *const base_step_zero =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=AZ,TYPE=DISPLACEMENT\n"
        "*CLOAD\n2,1,3.\n*END STEP\n";
    static const char *const plain_step =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*CLOAD\n2,1,3.\n*END STEP\n";
    static const char *const cross_step =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*CLOAD\n2,1,3.\n*END STEP\n";
    static const char *const resonance_step =
        "*STEP\n*STEADY STATE DYNAMICS\n1.,10.,3\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    static const char *const valid_step =
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n*END STEP\n";
    static const char *const nonzero_fixed_model =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1,1,0.5\n1,2,3\n2,2,3\n"
        "*AMPLITUDE,NAME=A1\n0.,1.,10.,1.\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double ref_disp[2];
    double ref_imag[2];
    double ref_react[2];
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, zero_amp, base_motion_freq,
                         base_step_zero) < (int)sizeof(text),
                "构造零幅值基础运动回归输入失败");
    status = run_steady_case("steady_base_zero.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    ref_disp[0] = result.displacements_real[0];
    ref_imag[0] = result.displacements_imag[0];
    ref_disp[1] = result.displacements_real[6];
    ref_imag[1] = result.displacements_imag[6];
    ref_react[0] = result.reactions_real[0];
    ref_react[1] = result.reactions_imag[0];
    free_steady_case(&model, &spec, &result, &modes);
    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", base_motion_sdof,
                         base_motion_freq, plain_step) < (int)sizeof(text),
                "构造无基础运动回归输入失败");
    status = run_steady_case("steady_base_plain.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[6], ref_disp[1],
                           1.0e-10, 1.0e-9) &&
                  steady_close(result.displacements_imag[6], ref_imag[1],
                               1.0e-10, 1.0e-9) &&
                  steady_close(result.reactions_real[0], ref_react[0],
                               1.0e-10, 1.0e-9) &&
                  steady_close(result.reactions_imag[0], ref_react[1],
                               1.0e-10, 1.0e-9),
              "零幅值基础运动应与无基础运动结果完全一致");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s",
                         base_motion_sdof, base_motion_const_amp,
                         base_motion_freq) <
                    (int)sizeof(text),
                "构造正交方向基础运动回归前缀失败");
    {
        char plain[4096];
        DYN_REQUIRE(snprintf(plain, sizeof(plain),
                             "%s*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
                             "*CLOAD\n2,1,3.\n*END STEP\n",
                             text) < (int)sizeof(plain),
                    "构造无固定方向回归输入失败");
        status = run_steady_case("steady_base_no_fixed_plain.inp", plain,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        ref_disp[0] = result.displacements_real[6];
        ref_imag[0] = result.displacements_imag[6];
        free_steady_case(&model, &spec, &result, &modes);
        DYN_REQUIRE(snprintf(plain, sizeof(plain), "%s%s", text,
                             cross_step) < (int)sizeof(plain),
                    "构造正交方向基础运动回归输入失败");
        status = run_steady_case("steady_base_cross.inp", plain,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[6], ref_disp[0],
                               1.0e-10, 1.0e-9) &&
                      steady_close(result.displacements_imag[6], ref_imag[0],
                                   1.0e-10, 1.0e-9),
                  "无刚度耦合方向的基础运动不应改变另一方向自由响应");
        free_steady_case(&model, &spec, &result, &modes);
    }

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_const_amp,
                         base_motion_freq, resonance_step) <
                    (int)sizeof(text),
                "构造基础运动共振输入失败");
    status = run_steady_case("steady_base_resonance.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "无阻尼基础运动在模态频率处应报奇异错误");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_const_amp,
                         base_motion_freq, valid_step) < (int)sizeof(text),
                "构造振幅索引错误输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_steady_state_result_init(&result);
    ccx_eigen_result_init(&modes);
    status = parse_dyn_case("steady_base_bad_amp.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.steady_base_motions[0].amplitude_index = 99;
    status = ccx_analyze_steady_state(&model, &spec, &result, &modes,
                                      &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "振幅") != NULL,
              "基础运动振幅索引越界应在分析入口明确报错");
    free_steady_case(&model, &spec, &result, &modes);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_steady_state_result_init(&result);
    ccx_eigen_result_init(&modes);
    status = parse_dyn_case("steady_base_nan_amp.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int p;
        for (p = 0; p < model.amplitudes[0].point_count; ++p) {
            model.amplitudes[0].points[p].value = NAN;
        }
    }
    status = ccx_analyze_steady_state(&model, &spec, &result, &modes,
                                      &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "非有限") != NULL,
              "基础运动振幅值非有限应明确报错");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         base_motion_sdof, base_motion_const_amp,
                         base_motion_freq, valid_step) < (int)sizeof(text),
                "构造非稳态验证输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("steady_base_validate.inp", text, &model,
                            &spec, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    spec.has_steady_state = 0;
    spec.has_static = 1;
    status = ccx_analysis_validate_model(&model, &spec, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "*BASE MOTION") != NULL,
              "非稳态分析入口应拒绝 *BASE MOTION 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         nonzero_fixed_model, base_motion_freq, valid_step,
                         "") < (int)sizeof(text),
                "构造全局非零约束基础运动输入失败");
    status = run_steady_case("steady_base_global_nonzero.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "模型全局非零") != NULL,
              "基础运动与模型全局非零约束组合应明确拒绝");
    free_steady_case(&model, &spec, &result, &modes);
}
