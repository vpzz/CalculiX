#include "test_dynamics_common.h"

/*
 * 单自由度模态动力基础运动模型：节点 1 为固定基础节点（1～3 自由度固定），
 * 节点 2 由 SPRING2 连接节点 1 的 1 自由度并带点质量 1，仅自由方程
 * u2_x 参与振动，ω^2=1000。
 */
static const char *const modal_base_sdof_model =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n"
    "1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n"
    "2,2\n"
    "*SPRING,ELSET=ES\n"
    "1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n"
    "1,1,3\n2,2,3\n";

/*
 * 解析并运行模态动力输入。
 * name：测试文件名；text：输入文本；model、spec、result、modes：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int run_modal_base_case(const char *name, const char *text,
                               CcxModel *model, CcxAnalysisSpec *spec,
                               CcxStaticResult *result, CcxEigenResult *modes,
                               CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    ccx_eigen_result_init(modes);
    status = parse_dyn_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_modal_dynamic(model, spec, result, modes,
                                           error);
    }
    return status;
}

/*
 * 释放模态动力测试对象。
 * model、spec、result、modes：待释放对象。
 */
static void free_modal_base_case(CcxModel *model, CcxAnalysisSpec *spec,
                                 CcxStaticResult *result, CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 比较两个标量是否在绝对/相对混合容差内一致。
 * actual、expected：比较值；tolerance：相对容差；scale：绝对尺度下限。
 * 返回值：一致返回 1，否则返回 0。
 */
static int modal_base_close(double actual, double expected, double tolerance,
                            double scale)
{
    return fabs(actual - expected) <=
           tolerance * (scale + fabs(expected));
}

/*
 * 追加一条 B(t)=0.5*accel*t^2 的时间振幅曲线。
 * buffer：输出缓冲区；size：缓冲区大小；used：已用长度；name：振幅名；
 * accel：二阶导数；step：时间点间隔；point_count：数据点数量。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int append_quadratic_amplitude(char *buffer, size_t size, size_t *used,
                                      const char *name, double accel,
                                      double step, int point_count)
{
    int i;

    if (!append_format(buffer, size, used, "*AMPLITUDE,NAME=%s\n", name)) {
        return 0;
    }
    for (i = 0; i < point_count; ++i) {
        double time = (double)i * step;
        double value = 0.5 * accel * time * time;

        if (!append_format(buffer, size, used, "%.17g,%.17g\n", time,
                           value)) {
            return 0;
        }
    }
    return 1;
}

/*
 * 追加一条 B(t)=slope*t 的线性时间振幅曲线。
 * buffer：输出缓冲区；size：缓冲区大小；used：已用长度；name：振幅名；
 * slope：斜率；step：时间点间隔；point_count：数据点数量。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int append_linear_amplitude(char *buffer, size_t size, size_t *used,
                                   const char *name, double slope,
                                   double step, int point_count)
{
    int i;

    if (!append_format(buffer, size, used, "*AMPLITUDE,NAME=%s\n", name)) {
        return 0;
    }
    for (i = 0; i < point_count; ++i) {
        double time = (double)i * step;
        double value = slope * time;

        if (!append_format(buffer, size, used, "%.17g,%.17g\n", time,
                           value)) {
            return 0;
        }
    }
    return 1;
}

/*
 * 追加以中心差分节点值 B''(t_n) 为幅值的外部等效载荷振幅曲线：
 * 初始点取 B(step)/step^2（旧程序初始特殊差分），其余时间点取 accel，
 * 对应 B(t)=0.5*accel*t^2 时后续中心差分二阶导数为 accel。
 * buffer：输出缓冲区；size：缓冲区大小；used：已用长度；name：振幅名；
 * accel：二阶导数；step：时间间隔；point_count：数据点数量。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int append_equivalent_force_amplitude(char *buffer, size_t size,
                                             size_t *used, const char *name,
                                             double accel, double step,
                                             int point_count)
{
    int i;

    if (!append_format(buffer, size, used, "*AMPLITUDE,NAME=%s\n", name)) {
        return 0;
    }
    for (i = 0; i < point_count; ++i) {
        double time = (double)i * step;
        double value = (i == 0) ? 0.5 * accel : accel;

        if (!append_format(buffer, size, used, "%.17g,%.17g\n", time,
                           value)) {
            return 0;
        }
    }
    return 1;
}

/*
 * 计算单自由度基础位移 B(t)=0.5*accel*t^2 时的相对位移与相对速度解析解。
 * 初始时刻基础力节点值对应 B''_eff(0)=0.5*accel，其后各节点
 * B''_eff=accel，因此首步为线性变化力、后续为常力；
 * ω：固有角频率；accel：二阶导数；step：时间步长；time：目标时刻；
 * r、v：输出相对位移与相对速度。
 */
static void expected_quadratic_relative(double omega, double accel,
                                        double step, double time,
                                        double *r, double *v)
{
    double omega2 = omega * omega;
    double f0 = -0.5 * accel;
    double f1 = -accel;
    double b = (f1 - f0) / step;
    double ca = -f0 / omega2;
    double cb = (-b / omega2) / omega;
    double c = cos(omega * step);
    double s = sin(omega * step);
    double q1 = f1 / omega2 + ca * c + cb * s;
    double v1 = b / omega2 + omega * (-ca * s + cb * c);
    double dt;
    double q;

    if (time <= step + 1.0e-14) {
        *r = q1;
        *v = v1;
        return;
    }
    dt = time - step;
    q = f1 / omega2 +
        (q1 - f1 / omega2) * cos(omega * dt) +
        (v1 / omega) * sin(omega * dt);
    *v = -(q1 - f1 / omega2) * omega * sin(omega * dt) +
         v1 * cos(omega * dt);
    *r = q;
}

/*
 * 计算线性斜坡基础位移 B(t)=slope*t 在欠阻尼单自由度体系中的相对位移、
 * 相对速度和相对加速度解析解。初始特殊差分给出首步线性变化基础力，
 * 后续时间节点基础力为常值 -(2*zeta*omega)*slope。
 * omega：固有角频率；zeta：模态阻尼比；slope：基础速度斜率；step：时间步长；
 * time：目标时刻；q、v、a：输出相对位移、速度、加速度。
 */
static void expected_damped_linear_relative(double omega, double zeta,
                                            double slope, double step,
                                            double time, double *q,
                                            double *v, double *a)
{
    double omega2 = omega * omega;
    double damping = zeta * omega;
    double omega_d = omega * sqrt(1.0 - zeta * zeta);
    double c = 2.0 * damping;
    double f0 = -(slope / step + 0.5 * c * slope);
    double f1 = -c * slope;
    double b = (f1 - f0) / step;
    double particular_a = f0 / omega2 - 2.0 * zeta * b / (omega2 * omega);
    double particular_b = b / omega2;
    double ca = -particular_a;
    double cb = (-particular_b + damping * ca) / omega_d;
    double ch = cos(omega_d * step);
    double sh = sin(omega_d * step);
    double decay = exp(-damping * step);
    double q1 = particular_a + particular_b * step +
                decay * (ca * ch + cb * sh);
    double v1 = particular_b +
                decay * ((-damping * ca + omega_d * cb) * ch +
                         (-damping * cb - omega_d * ca) * sh);
    double tau = time - step;
    double qpart = f1 / omega2;
    double amp_a = q1 - qpart;
    double amp_b = (v1 + damping * amp_a) / omega_d;
    double e = exp(-damping * tau);
    double ct = cos(omega_d * tau);
    double st = sin(omega_d * tau);

    *q = qpart + e * (amp_a * ct + amp_b * st);
    *v = e * ((-damping * amp_a + omega_d * amp_b) * ct +
              (-damping * amp_b - omega_d * amp_a) * st);
    *a = f1 - c * (*v) - omega2 * (*q);
}

/*
 * 检查单自由度无阻尼基础运动：B(t)=0.5*t^2、ω^2=1000、温度无关弹簧质量
 * 模型，核对固定与自由节点绝对位移/速度/加速度、相对位移解析解、反力、
 * 自由残差和单元应变能，并覆盖 *NODE PRINT 与 *EL FILE ENER 输出请求。
 */
void test_modal_base_motion_sdof_undamped(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V,RF\n"
        "*EL FILE,FREQUENCY=5\n"
        "ENER\n*END STEP\n";
    char text[16384];
    size_t used = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    ccx_int s;
    int status;

    if (!append_format(text, sizeof(text), &used, "%s",
                       modal_base_sdof_model) ||
        !append_quadratic_amplitude(text, sizeof(text), &used, "A1", 1.0,
                                    0.001, 24) ||
        !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                       modal_step)) {
        DYN_REQUIRE(0, "构造单自由度无阻尼基础运动输入失败");
    }
    status = run_modal_base_case("modal_base_sdof_undamped.inp", text,
                                 &model, &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 20 &&
                    result.dynamic_output_count == 4 &&
                    modes.mode_count == 1,
                "单自由度基础运动快照数量或模态数错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        double base = 0.5 * time * time;
        double base_v = time;
        double r;
        double vrel;
        size_t off = (size_t)s * 12;
        double energy;

        expected_quadratic_relative(omega, 1.0, 0.001, time, &r, &vrel);
        DYN_CHECK(result.dynamic_increments[s] == (s + 1) * 5 &&
                      fabs(time - (double)(s + 1) * 0.005) < 1.0e-12,
                  "单自由度基础运动快照时间与增量序号错误");
        DYN_CHECK(modal_base_close(result.dynamic_displacements[off],
                                   base, 1.0e-10, 1.0e-6) &&
                      modal_base_close(result.dynamic_displacements[off + 6],
                                       base + r, 1.0e-8, 1.0e-5),
                  "固定/自由节点绝对位移应等于基础位移与相对位移分解");
        DYN_CHECK(modal_base_close(result.dynamic_velocities[off],
                                   base_v, 1.0e-10, 1.0e-5) &&
                      modal_base_close(result.dynamic_velocities[off + 6],
                                       base_v + vrel, 1.0e-7, 1.0e-4),
                  "固定/自由节点速度应等于基础速度与相对速度分解");
        DYN_CHECK(modal_base_close(result.dynamic_accelerations[off],
                                   1.0, 1.0e-10, 1.0) &&
                      modal_base_close(result.dynamic_accelerations[off + 6],
                                       -omega * omega * r, 1.0e-7, 1.0e-2),
                  "固定/自由节点加速度应等于基础加速度与相对加速度分解");
        DYN_CHECK(modal_base_close(result.dynamic_reactions[off],
                                   -1000.0 * r, 1.0e-7, 1.0e-4) &&
                      modal_base_close(result.dynamic_reactions[off + 6],
                                       0.0, 1.0e-8, 1.0e-6),
                  "基础运动反力应为弹簧相对内力且自由节点残差为零");
        DYN_REQUIRE(result.dynamic_energies != NULL,
                    "应保存基础运动能量快照");
        energy = result.dynamic_energies[(size_t)s * 2] +
                 result.dynamic_energies[(size_t)s * 2 + 1];
        DYN_CHECK(modal_base_close(energy, 0.5 * 1000.0 * r * r,
                                   1.0e-7, 1.0e-10),
                  "基础运动单元应变能应等于 0.5*k*r^2");
    }
    free_modal_base_case(&model, &spec, &result, &modes);
}

/*
 * 检查单自由度 Rayleigh 阻尼基础运动：线性斜坡 B(t)=0.01*t，
 * 全局 *DAMPING,ALPHA=2.,BETA=0.001 使 2*zeta*omega=3，核对相对位移/
 * 速度/加速度与闭式解、固定基础速度和加速度以及基础阻尼力耦合。
 */
void test_modal_base_motion_sdof_damped(void)
{
    static const char *const damp_pre =
        "*DAMPING,ALPHA=2.,BETA=0.001\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    char text[16384];
    size_t used = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    double c = 3.0;
    double zeta = c / (2.0 * omega);
    double slope = 0.01;
    ccx_int s;
    int status;
    char direct_step[512];

    if (!append_format(text, sizeof(text), &used, "%s%s",
                       modal_base_sdof_model, damp_pre) ||
        !append_linear_amplitude(text, sizeof(text), &used, "A1", slope,
                                 0.001, 24) ||
        !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                       modal_step)) {
        DYN_REQUIRE(0, "构造单自由度阻尼基础运动输入失败");
    }
    status = run_modal_base_case("modal_base_sdof_damped.inp", text, &model,
                                 &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 20 &&
                    result.dynamic_output_count == 4,
                "阻尼基础运动快照数量错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        double base = slope * time;
        double q;
        double v;
        double a;
        size_t off = (size_t)s * 12;

        expected_damped_linear_relative(omega, zeta, slope, 0.001, time, &q,
                                        &v, &a);
        DYN_CHECK(modal_base_close(result.dynamic_displacements[off], base,
                                   1.0e-10, 1.0e-6) &&
                      modal_base_close(result.dynamic_displacements[off + 6],
                                       base + q, 1.0e-7, 1.0e-5),
                  "阻尼基础运动绝对位移分解应与闭式解一致");
        DYN_CHECK(modal_base_close(result.dynamic_velocities[off], slope,
                                   1.0e-10, 1.0e-5) &&
                      modal_base_close(result.dynamic_velocities[off + 6],
                                       slope + v, 1.0e-6, 1.0e-4),
                  "阻尼基础运动绝对速度分解应与闭式解一致");
        DYN_CHECK(modal_base_close(result.dynamic_accelerations[off], 0.0,
                                   1.0e-10, 1.0) &&
                      modal_base_close(result.dynamic_accelerations[off + 6],
                                       a, 1.0e-6, 1.0e-2),
                  "阻尼基础运动绝对加速度分解应与闭式解一致");
    }
    free_modal_base_case(&model, &spec, &result, &modes);

    snprintf(direct_step, sizeof(direct_step),
             "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
             "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
             "*MODAL DAMPING\n1,%.17g\n"
             "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
             "U,V\n*END STEP\n",
             zeta);
    used = 0;
    if (!append_format(text, sizeof(text), &used, "%s",
                       modal_base_sdof_model) ||
        !append_linear_amplitude(text, sizeof(text), &used, "A1", slope,
                                 0.001, 24) ||
        !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                       direct_step)) {
        DYN_REQUIRE(0, "构造直接模态阻尼基础运动输入失败");
    }
    status = run_modal_base_case("modal_base_sdof_direct_damp.inp", text,
                                 &model, &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 4,
                "直接模态阻尼基础运动快照数量错误");
    {
        ccx_int last = result.dynamic_output_count - 1;
        double time = result.dynamic_times[last];
        size_t off = (size_t)last * 12;
        double q;
        double v;
        double a;
        double base = slope * time;

        expected_damped_linear_relative(omega, zeta, slope, 0.001, time, &q,
                                        &v, &a);
        DYN_CHECK(modal_base_close(result.dynamic_displacements[off + 6],
                                   base + q, 1.0e-7, 1.0e-5) &&
                      modal_base_close(result.dynamic_velocities[off + 6],
                                       slope + v, 1.0e-6, 1.0e-4) &&
                      modal_base_close(result.dynamic_accelerations[off + 6],
                                       a, 1.0e-6, 1.0e-2),
                  "直接模态阻尼基础运动末态应与同阻尼比闭式解一致");
    }
    free_modal_base_case(&model, &spec, &result, &modes);
    (void)c;
}

/*
 * 检查两自由度弹簧-质量链无阻尼基础运动与等效集中力的模态响应一致：
 * 两质量 m=1、弹簧 k1=600/k2=400，基础第二节点固定；等价载荷
 * F_i=-m_i*B''(t) 通过 *CLOAD,AMPLITUDE 施加在自由节点上，基础运动自由
 * 节点位移减基础位移、速度减基础速度、加速度减基础加速度应与等价载荷
 * 模态动力结果一致，固定节点绝对位移为 B(t)。
 */
void test_modal_base_motion_multidof_equivalent_load(void)
{
    static const char *const model =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES1\n1,1,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES2\n2,2,3\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,3\n"
        "*SPRING,ELSET=ES1\n1,1\n600.\n"
        "*SPRING,ELSET=ES2\n1,1\n400.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";
    static const char *const base_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    static const char *const load_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*CLOAD,AMPLITUDE=AF\n2,1,-1.\n3,1,-1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    char base_text[16384];
    char load_text[16384];
    size_t used_base = 0;
    size_t used_load = 0;
    CcxModel base_model;
    CcxModel load_model;
    CcxAnalysisSpec base_spec;
    CcxAnalysisSpec load_spec;
    CcxStaticResult base_result;
    CcxStaticResult load_result;
    CcxEigenResult base_modes;
    CcxEigenResult load_modes;
    CcxError error;
    ccx_int s;
    int status;

    if (!append_format(base_text, sizeof(base_text), &used_base, "%s",
                       model) ||
        !append_quadratic_amplitude(base_text, sizeof(base_text), &used_base,
                                    "A1", 1.0, 0.001, 24) ||
        !append_format(base_text, sizeof(base_text), &used_base, "%s%s",
                       freq_step, base_step)) {
        DYN_REQUIRE(0, "构造两自由度基础运动输入失败");
    }
    if (!append_format(load_text, sizeof(load_text), &used_load, "%s", model) ||
        !append_equivalent_force_amplitude(load_text, sizeof(load_text),
                                           &used_load, "AF", 1.0, 0.001,
                                           24) ||
        !append_format(load_text, sizeof(load_text), &used_load, "%s%s",
                       freq_step, load_step)) {
        DYN_REQUIRE(0, "构造两自由度等效载荷输入失败");
    }
    status = run_modal_base_case("modal_base_chain.inp", base_text,
                                 &base_model, &base_spec, &base_result,
                                 &base_modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = run_modal_base_case("modal_base_chain_load.inp", load_text,
                                 &load_model, &load_spec, &load_result,
                                 &load_modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(base_result.dynamic_output_count == 4 &&
                    load_result.dynamic_output_count == 4,
                "两自由度基础运动与等价载荷快照数量错误");
    for (s = 0; s < base_result.dynamic_output_count; ++s) {
        double time = base_result.dynamic_times[s];
        double base = 0.5 * time * time;
        double base_v = time;
        size_t off = (size_t)s * 18;
        size_t node;

        for (node = 1; node < (size_t)base_model.node_count; ++node) {
            size_t bdof = node * 6;
            size_t ldof = node * 6;

            DYN_CHECK(modal_base_close(
                          base_result.dynamic_displacements[off + bdof] - base,
                          load_result.dynamic_displacements[off + ldof],
                          1.0e-7, 1.0e-7),
                      "两自由度基础运动相对位移应等于等效集中力响应");
            DYN_CHECK(modal_base_close(
                          base_result.dynamic_velocities[off + bdof] - base_v,
                          load_result.dynamic_velocities[off + ldof],
                          1.0e-6, 1.0e-6),
                      "两自由度基础运动相对速度应等于等效集中力响应");
            DYN_CHECK(modal_base_close(
                          base_result.dynamic_accelerations[off + bdof] - 1.0,
                          load_result.dynamic_accelerations[off + ldof],
                          1.0e-6, 1.0e-4),
                      "两自由度基础运动相对加速度应等于等效集中力响应");
        }
        DYN_CHECK(modal_base_close(
                      base_result.dynamic_displacements[off], base,
                      1.0e-10, 1.0e-6) &&
                      modal_base_close(
                          load_result.dynamic_displacements[off], 0.0,
                          1.0e-10, 1.0e-6),
                  "基础模型固定节点应输出基础位移，等价载荷模型固定节点保持零");
    }
    free_modal_base_case(&base_model, &base_spec, &base_result, &base_modes);
    free_modal_base_case(&load_model, &load_spec, &load_result, &load_modes);
}

/*
 * 检查双方向独立单自由度体系的多 DOF 基础运动线性叠加及同 DOF 后定义
 * 覆盖：节点 1-2 构成 x 向 ω^2=1000 体系，节点 3-4 构成 y 向 ω^2=400
 * 体系；A1 的 B''=1、A2 的 B''=0.5。第一算例 DOF=1 用 A1、DOF=2 用 A2；
 * 第二算例先 DOF=1 用 A1 再 DOF=1 用 A2 覆盖并保留 DOF=2 用 A2，两方向
 * 响应均应切换到 A2 的解。
 */
void test_modal_base_motion_multiple_directions_override(void)
{
    static const char *const model =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES1\n1,1,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES2\n2,3,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,4\n"
        "*SPRING,ELSET=ES1\n1,1\n1000.\n"
        "*SPRING,ELSET=ES2\n2,2\n400.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,1,3\n4,1,1\n4,3,3\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";
    static const char *const step_multi =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    static const char *const step_override =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A2,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    char text[16384];
    size_t used;
    CcxModel model_out;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega1 = sqrt(1000.0);
    double omega2 = sqrt(400.0);
    ccx_int s;
    int case_index;
    int status;
    const char *const steps[2] = {step_multi, step_override};

    for (case_index = 0; case_index < 2; ++case_index) {
        double accel1 = (case_index == 0) ? 1.0 : 0.5;
        size_t node2_off;
        size_t node1_off;
        size_t node4_off;
        size_t node3_off;

        used = 0;
        if (!append_format(text, sizeof(text), &used, "%s", model) ||
            !append_quadratic_amplitude(text, sizeof(text), &used, "A1", 1.0,
                                        0.001, 24) ||
            !append_quadratic_amplitude(text, sizeof(text), &used, "A2", 0.5,
                                        0.001, 24) ||
            !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                           steps[case_index])) {
            DYN_REQUIRE(0, "构造多方向基础运动输入失败");
        }
        status = run_modal_base_case("modal_base_multi_dir.inp", text,
                                     &model_out, &spec, &result, &modes,
                                     &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.dynamic_output_count == 4 &&
                        spec.steady_base_motion_count == 2,
                    "多方向基础运动快照数量或覆盖后请求数量错误");
        for (s = 0; s < result.dynamic_output_count; ++s) {
            double time = result.dynamic_times[s];
            double b1 = 0.5 * accel1 * time * time;
            double b2 = 0.5 * 0.5 * time * time;
            double r1;
            double v1;
            double r2;
            double v2;
            size_t off = (size_t)s * 24;

            expected_quadratic_relative(omega1, accel1, 0.001, time, &r1,
                                        &v1);
            expected_quadratic_relative(omega2, 0.5, 0.001, time, &r2, &v2);
            node1_off = 0;
            node2_off = 6;
            node3_off = 12;
            node4_off = 18;
            DYN_CHECK(modal_base_close(result.dynamic_displacements[off + node1_off],
                                       b1, 1.0e-10, 1.0e-6) &&
                          modal_base_close(
                              result.dynamic_displacements[off + node2_off],
                              b1 + r1, 1.0e-7, 1.0e-5) &&
                          modal_base_close(
                              result.dynamic_displacements[off + node2_off + 1],
                              b2, 1.0e-10, 1.0e-6),
                      "x 向体系位移应由 DOF=1 基础运动决定且与 y 向解耦");
            DYN_CHECK(modal_base_close(
                          result.dynamic_displacements[off + node3_off],
                          b1, 1.0e-10, 1.0e-6),
                      "y 向体系固定基础节点 x 位移应随 DOF=1 基础运动");
            DYN_CHECK(modal_base_close(result.dynamic_displacements[off + node3_off + 1],
                                       b2, 1.0e-10, 1.0e-6) &&
                          modal_base_close(
                              result.dynamic_displacements[off + node4_off + 1],
                              b2 + r2, 1.0e-7, 1.0e-5) &&
                          modal_base_close(
                              result.dynamic_displacements[off + node4_off],
                              b1, 1.0e-10, 1.0e-6),
                      "y 向体系位移应由 DOF=2 基础运动决定且与 x 向解耦");
            DYN_CHECK(modal_base_close(result.dynamic_velocities[off + node2_off],
                                       accel1 * time + v1, 1.0e-6, 1.0e-4) &&
                          modal_base_close(
                              result.dynamic_velocities[off + node4_off + 1],
                              0.5 * time + v2, 1.0e-6, 1.0e-4),
                      "多方向基础运动速度分解应与各自解析解一致");
        }
        free_modal_base_case(&model_out, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 依赖自由度下基础运动：两质量 m=1 由方程 u3=u2 绑定，
 * 节点 2 经 k=100 弹簧连接固定基础节点 1，等效单自由度 ω^2=50；
 * 核对节点 2、3 绝对位移等于 B+r、固定节点为 B、总质量投影与解析相对解一致。
 */
void test_modal_base_motion_mpc_equation(void)
{
    static const char *const model =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,3\n"
        "*SPRING,ELSET=ES\n1,1\n100.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*EQUATION\n2\n3,1,1.,2,1,-1.\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n*END STEP\n";
    char text[16384];
    size_t used = 0;
    CcxModel model_out;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(50.0);
    ccx_int s;
    int status;

    if (!append_format(text, sizeof(text), &used, "%s", model) ||
        !append_quadratic_amplitude(text, sizeof(text), &used, "A1", 1.0,
                                    0.001, 24) ||
        !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                       modal_step)) {
        DYN_REQUIRE(0, "构造 MPC 基础运动输入失败");
    }
    status = run_modal_base_case("modal_base_mpc.inp", text, &model_out,
                                 &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 4 && modes.mode_count == 1 &&
                    fabs(modes.eigenvalues[0] - 50.0) < 1.0e-6,
                "MPC 基础运动模态或快照数量错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        double base = 0.5 * time * time;
        double base_v = time;
        double r;
        double vrel;
        size_t off = (size_t)s * 18;

        expected_quadratic_relative(omega, 1.0, 0.001, time, &r, &vrel);
        DYN_CHECK(modal_base_close(result.dynamic_displacements[off], base,
                                   1.0e-10, 1.0e-6) &&
                      modal_base_close(result.dynamic_displacements[off + 6],
                                       base + r, 1.0e-7, 1.0e-5) &&
                      modal_base_close(result.dynamic_displacements[off + 12],
                                       base + r, 1.0e-7, 1.0e-5),
                  "MPC 依赖自由度基础位移应与独立自由度一致");
        DYN_CHECK(modal_base_close(result.dynamic_velocities[off], base_v,
                                   1.0e-10, 1.0e-5) &&
                      modal_base_close(result.dynamic_velocities[off + 6],
                                       base_v + vrel, 1.0e-6, 1.0e-4) &&
                      modal_base_close(result.dynamic_velocities[off + 12],
                                       base_v + vrel, 1.0e-6, 1.0e-4),
                  "MPC 依赖自由度基础速度应与独立自由度一致");
        DYN_CHECK(modal_base_close(result.dynamic_reactions[off],
                                   -100.0 * r, 1.0e-6, 1.0e-4),
                  "MPC 基础运动固定节点反力应由弹簧相对位移决定");
    }
    free_modal_base_case(&model_out, &spec, &result, &modes);
}

/*
 * 检查基础运动与初始位移条件组合以及 DAT/FRD 绝对位移/速度输出：
 * 初始位移 u0=0.002 应叠加自由振动 u0*cos(ωt)；输出文件末快照应包含
 * 固定节点基础位移与自由节点绝对位移，且与结果数组一致。
 */
void test_modal_base_motion_initial_conditions_output(void)
{
    static const char *const init_pre =
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n2,1,0.002\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V\n"
        "*NODE FILE,FREQUENCY=5\n"
        "U\n*END STEP\n";
    char text[16384];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    size_t used = 0;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    ccx_int s;
    int status;
    double frd_u[6];
    size_t last;
    double time;
    size_t off;
    double base_final;
    double r_final;
    double v_unused;

    if (!append_format(text, sizeof(text), &used, "%s%s",
                       modal_base_sdof_model, init_pre) ||
        !append_quadratic_amplitude(text, sizeof(text), &used, "A1", 1.0,
                                    0.001, 24) ||
        !append_format(text, sizeof(text), &used, "%s%s", freq_step,
                       modal_step)) {
        DYN_REQUIRE(0, "构造基础运动初始条件与输出输入失败");
    }
    status = run_modal_base_case("modal_base_init.inp", text, &model, &spec,
                                 &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 4,
                "基础运动初始条件测试快照数量错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double sample_time = result.dynamic_times[s];
        double base = 0.5 * sample_time * sample_time;
        double r;
        double vrel;
        double r_total;
        double v_total;
        size_t sample_off = (size_t)s * 12;

        expected_quadratic_relative(omega, 1.0, 0.001, sample_time, &r,
                                    &vrel);
        r_total = r + 0.002 * cos(omega * sample_time);
        v_total = vrel - 0.002 * omega * sin(omega * sample_time);
        DYN_CHECK(modal_base_close(
                      result.dynamic_displacements[sample_off + 6],
                      base + r_total, 1.0e-7, 1.0e-5) &&
                      modal_base_close(
                          result.dynamic_velocities[sample_off + 6],
                          sample_time + v_total, 1.0e-6, 1.0e-4),
                  "基础运动与初始位移应线性叠加为解析响应");
    }
    snprintf(base, sizeof(base), "%s/modal_base_output", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(&model, &spec, &result,
                                                    &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_REQUIRE(read_frd_last_block(frd_path, "DISP", &model, 3, frd_u),
                "读取基础运动 FRD 末态位移块失败");
    last = (size_t)(result.dynamic_output_count - 1);
    time = result.dynamic_times[last];
    off = last * 12;
    base_final = 0.5 * time * time;
    expected_quadratic_relative(omega, 1.0, 0.001, time, &r_final,
                                &v_unused);
    r_final += 0.002 * cos(omega * time);
    {
        double dat_disp[6];
        double dat_vel[6];

        DYN_REQUIRE(read_dat_last_nodal_block(
                        dat_path, "displacements (vx,vy,vz)", &model, 3,
                        dat_disp) &&
                        read_dat_last_nodal_block(
                            dat_path, "velocities (vx,vy,vz)", &model, 3,
                            dat_vel),
                    "读取基础运动 DAT 节点位移/速度失败");
        DYN_CHECK(modal_base_close(dat_disp[0], base_final, 1.0e-5, 1.0e-5) &&
                      modal_base_close(dat_disp[3], base_final + r_final,
                                       1.0e-5, 1.0e-5) &&
                      modal_base_close(dat_vel[0], time, 1.0e-5, 1.0e-5),
                  "DAT 末态位移/速度应包含固定节点基础运动与自由节点绝对结果");
        DYN_CHECK(modal_base_close(frd_u[0], result.dynamic_displacements[off],
                                   1.0e-4, 1.0e-5) &&
                      modal_base_close(
                          frd_u[3],
                          result.dynamic_displacements[off + 6],
                          1.0e-4, 1.0e-5),
                  "FRD 末态 DISP 应等于结果快照绝对位移");
    }
    free_modal_base_case(&model, &spec, &result, &modes);
}

/*
 * 检查模态动力基础运动错误边界：目标方向无固定自由度、模态动力步内
 * 非零 *BOUNDARY 既有拒绝规则保持、基础运动与 ACCELERATION 组合拒绝、
 * 振幅数据非有限拒绝。
 */
void test_modal_base_motion_errors(void)
{
    static const char *const no_fixed_model =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES3\n3,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n4,1\n"
        "*SPRING,ELSET=ES1\n1\n1000.\n"
        "*SPRING,ELSET=ES2\n2\n2000.\n"
        "*SPRING,ELSET=ES3\n3\n3000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1\n";
    static const char *const amp_pre =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.02,1.\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const no_fixed_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=2,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    static const char *const nonzero_boundary_model =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n2,1,1,0.5\n";
    static const char *const bad_amp_pre =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.01,nan\n";
    static const char *const base_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*END STEP\n";
    static const char *const accel_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=ACCELERATION\n"
        "*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s%s%s", no_fixed_model, amp_pre,
             freq_step, no_fixed_step);
    status = run_modal_base_case("modal_base_no_fixed.inp", text, &model,
                                 &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "没有对应的固定自由度") != NULL,
              "目标方向无固定自由度时基础运动应明确报错");
    free_modal_base_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", nonzero_boundary_model, amp_pre,
             freq_step, base_step);
    status = run_modal_base_case("modal_base_nonzero_boundary.inp", text,
                                 &model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "非零指定位移") != NULL,
              "模态动力基础运动步内既有非零边界仍应明确拒绝");
    free_modal_base_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_base_sdof_model, amp_pre,
             freq_step, accel_step);
    status = run_modal_base_case("modal_base_accel.inp", text, &model, &spec,
                                 &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "TYPE=ACCELERATION") != NULL,
              "模态动力基础运动显式 ACCELERATION 应明确拒绝");
    free_modal_base_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_base_sdof_model,
             bad_amp_pre, freq_step, base_step);
    status = run_modal_base_case("modal_base_bad_amp.inp", text, &model,
                                 &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "有限数") != NULL,
              "非有限振幅值应明确拒绝");
    free_modal_base_case(&model, &spec, &result, &modes);
}

/*
 * 运行模态动力基础运动新增测试。
 */
void test_modal_base_motion(void)
{
    test_modal_base_motion_sdof_undamped();
    test_modal_base_motion_sdof_damped();
    test_modal_base_motion_multidof_equivalent_load();
    test_modal_base_motion_multiple_directions_override();
    test_modal_base_motion_mpc_equation();
    test_modal_base_motion_initial_conditions_output();
    test_modal_base_motion_errors();
}

/*
 * 检查模态动力步内 *BOUNDARY,AMPLITUDE 指定位移覆盖的单自由度数值等价性：
 * 与同振幅 *BASE MOTION 绝对位移/速度/加速度/反力一致，固定自由度位移
 * 等于 value*amplitude(t)，且与同自由度 *BASE MOTION 组合时按线性叠加
 * 加倍；同时核对无边界覆盖路径结果不变。
 */
void test_modal_boundary_override_sdof(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const base_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V,RF\n*END STEP\n";
    static const char *const boundary_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BOUNDARY,AMPLITUDE=A1\n1,1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V,RF\n*END STEP\n";
    static const char *const combined_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n"
        "*BOUNDARY,AMPLITUDE=A1\n1,1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=5\n"
        "U,V,RF\n*END STEP\n";
    char base_text[16384];
    char other_text[16384];
    size_t used;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxModel model2;
    CcxAnalysisSpec spec2;
    CcxStaticResult result2;
    CcxEigenResult modes2;
    CcxError error;
    size_t count;
    size_t k;
    int status;

    used = 0;
    if (!append_format(base_text, sizeof(base_text), &used, "%s",
                       modal_base_sdof_model) ||
        !append_quadratic_amplitude(base_text, sizeof(base_text), &used,
                                    "A1", 1.0, 0.001, 24) ||
        !append_format(base_text, sizeof(base_text), &used, "%s%s", freq_step,
                       base_step)) {
        DYN_REQUIRE(0, "构造单自由度基础运动基准输入失败");
    }
    status = run_modal_base_case("modal_bdy_base.inp", base_text, &model,
                                 &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);

    used = 0;
    if (!append_format(other_text, sizeof(other_text), &used, "%s",
                       modal_base_sdof_model) ||
        !append_quadratic_amplitude(other_text, sizeof(other_text), &used,
                                    "A1", 1.0, 0.001, 24) ||
        !append_format(other_text, sizeof(other_text), &used, "%s%s",
                       freq_step, boundary_step)) {
        DYN_REQUIRE(0, "构造模态动力指定位移输入失败");
    }
    status = run_modal_base_case("modal_bdy_override.inp", other_text,
                                 &model2, &spec2, &result2, &modes2, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 4 &&
                    result2.dynamic_output_count == 4 &&
                    result.dynamic_increment_count == 20 &&
                    result2.dynamic_increment_count == 20,
                "指定位移覆盖应与基础运动产生相同的快照和增量数量");
    count = (size_t)result.dynamic_output_count * 12;
    for (k = 0; k < count; ++k) {
        DYN_CHECK(modal_base_close(result2.dynamic_displacements[k],
                                   result.dynamic_displacements[k],
                                   1.0e-10, 1.0e-12) &&
                      modal_base_close(result2.dynamic_velocities[k],
                                       result.dynamic_velocities[k],
                                       1.0e-9, 1.0e-10) &&
                      modal_base_close(result2.dynamic_accelerations[k],
                                       result.dynamic_accelerations[k],
                                       1.0e-8, 1.0e-8) &&
                      modal_base_close(result2.dynamic_reactions[k],
                                       result.dynamic_reactions[k],
                                       1.0e-8, 1.0e-8),
                  "模态动力指定位移覆盖应与同振幅基础运动绝对状态一致");
    }
    for (k = 0; k < (size_t)result2.dynamic_output_count; ++k) {
        double time = result2.dynamic_times[k];
        size_t off = k * 12;

        DYN_CHECK(modal_base_close(result2.dynamic_displacements[off],
                                   0.5 * time * time, 1.0e-10, 1.0e-8),
                  "固定自由度位移应等于 value*amplitude(t)");
    }
    free_modal_base_case(&model2, &spec2, &result2, &modes2);

    used = 0;
    if (!append_format(other_text, sizeof(other_text), &used, "%s",
                       modal_base_sdof_model) ||
        !append_quadratic_amplitude(other_text, sizeof(other_text), &used,
                                    "A1", 1.0, 0.001, 24) ||
        !append_format(other_text, sizeof(other_text), &used, "%s%s",
                       freq_step, combined_step)) {
        DYN_REQUIRE(0, "构造模态动力指定位移与基础运动组合输入失败");
    }
    status = run_modal_base_case("modal_bdy_combined.inp", other_text,
                                 &model2, &spec2, &result2, &modes2, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result2.dynamic_output_count == result.dynamic_output_count,
                "组合边界激励应保持快照数量");
    for (k = 0; k < count; ++k) {
        DYN_CHECK(modal_base_close(result2.dynamic_displacements[k],
                                   2.0 * result.dynamic_displacements[k],
                                   1.0e-10, 1.0e-10) &&
                      modal_base_close(result2.dynamic_reactions[k],
                                       2.0 * result.dynamic_reactions[k],
                                       1.0e-8, 1.0e-8),
                  "指定位移覆盖与同自由度基础运动应按线性叠加加倍");
    }
    free_modal_base_case(&model2, &spec2, &result2, &modes2);
    free_modal_base_case(&model, &spec, &result, &modes);
}
