#include "test_dynamics_common.h"

/*
 * 单自由度弹簧-质量基础输入：SPRING1 接地刚度 1000、MASS 质量 1，
 * 节点 1 仅保留 x 平动自由度为自由方程。
 */
static const char *const modal_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 解析并运行模态动力输入文本。
 * name：测试文件名；text：输入文本；model、spec、result、modes：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_modal_case(const char *name, const char *text, CcxModel *model,
                          CcxAnalysisSpec *spec, CcxStaticResult *result,
                          CcxEigenResult *modes, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    ccx_eigen_result_init(modes);
    status = parse_dyn_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_modal_dynamic(model, spec, result, modes, error);
    }
    return status;
}

/*
 * 释放模态动力测试对象。
 * model、spec、result、modes：待释放对象。
 */
static void free_modal_case(CcxModel *model, CcxAnalysisSpec *spec,
                            CcxStaticResult *result, CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 比较两个标量是否在绝对/相对混合容差内一致。
 * actual、expected：比较值；tolerance：容差；scale：绝对尺度下限。
 * 返回值：一致返回 1，否则返回 0。
 */
static int modal_close(double actual, double expected, double tolerance,
                       double scale)
{
    return fabs(actual - expected) <=
           tolerance * (scale + fabs(expected));
}

/*
 * 检查单自由度阶跃、斜坡、初始位移自由振动和初始速度自由振动的解析精度。
 * 阶跃/斜坡载荷采用固定步长精确模态积分，初始位移/速度按零载荷自由振动
 * 解析式 cos(omega*t) 与 sin(omega*t)/omega 比较全部保存快照。
 */
void test_modal_dynamic_sdof_analytical(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const step_load_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const ramp_pre =
        "*AMPLITUDE,NAME=RAMP\n0.,0.,0.1,1.\n";
    static const char *const ramp_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD,AMPLITUDE=RAMP\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const init_u_pre =
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n1,1,0.002\n";
    static const char *const init_v_pre =
        "*INITIAL CONDITIONS,TYPE=VELOCITY\n1,1,0.05\n";
    static const char *const free_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    ccx_int s;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             step_load_step);
    status = run_modal_case("modal_sdof_step.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && result.is_modal_dynamic &&
                    result.dynamic_step_number == 2 &&
                    result.dynamic_increment_count == 100 &&
                    result.dynamic_output_count == 100 &&
                    modes.mode_count == 1 &&
                    fabs(modes.eigenvalues[0] - 1000.0) < 1.0e-6,
                "单自由度阶跃模态动力元数据或特征值错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        size_t base = (size_t)s * 6;
        double u_exact = (1.0 - cos(omega * time)) / 1000.0;
        double v_exact = omega * sin(omega * time) / 1000.0;
        double a_exact = cos(omega * time);
        double scale = 1.0e-3;

        DYN_CHECK(result.dynamic_increments[s] == s + 1 &&
                      fabs(time - (double)(s + 1) * 0.001) < 1.0e-12,
                  "阶跃模态动力快照时间与增量序号错误");
        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-9, scale) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, scale * omega) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-8, 1.0),
                  "阶跃载荷模态位移/速度/加速度应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, ramp_pre,
             freq_step, ramp_step);
    status = run_modal_case("modal_sdof_ramp.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 100,
                "斜坡载荷模态动力快照数量错误");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        size_t base = (size_t)s * 6;
        double slope = 10.0;
        double u_exact =
            (slope / 1000.0) * (time - sin(omega * time) / omega);
        double v_exact = (slope / 1000.0) * (1.0 - cos(omega * time));
        double a_exact = slope * sin(omega * time) / omega;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-9, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-8, 1.0),
                  "斜坡载荷模态响应应与线性力精确解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, init_u_pre,
             freq_step, free_step);
    status = run_modal_case("modal_sdof_init_u.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        size_t base = (size_t)s * 6;
        double u_exact = 0.002 * cos(omega * time);
        double v_exact = -0.002 * omega * sin(omega * time);
        double a_exact = -0.002 * omega * omega * cos(omega * time);

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-9, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-8, 10.0),
                  "初始位移自由振动应与余弦解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, init_v_pre,
             freq_step, free_step);
    status = run_modal_case("modal_sdof_init_v.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (s = 0; s < result.dynamic_output_count; ++s) {
        double time = result.dynamic_times[s];
        size_t base = (size_t)s * 6;
        double u_exact = 0.05 * sin(omega * time) / omega;
        double v_exact = 0.05 * cos(omega * time);
        double a_exact = -0.05 * omega * sin(omega * time);

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-9, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 0.05) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-8, 2.0),
                  "初始速度自由振动应与正弦解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);
}

/*
 * 检查简谐振幅载荷、TIME=TOTAL TIME 振幅等价性和 *DLOAD GRAV 质量载荷投影。
 * 简谐载荷由逐增量线性振幅逼近，与连续简谐解析解比较；GRAV 产生与等值
 * 集中力相同的模态广义力。
 */
void test_modal_dynamic_harmonic_and_amplitude(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const grav_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*DLOAD\nEM,GRAV,1.,1.,0.,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const cload_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const amp_step_pre =
        "*AMPLITUDE,NAME=AT,TIME=STEP TIME\n0.,0.,0.1,1.\n";
    static const char *const amp_total_pre =
        "*AMPLITUDE,NAME=AT,TIME=TOTAL TIME\n0.,0.,0.1,1.\n";
    static const char *const amp_cload =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD,AMPLITUDE=AT\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    char text[32768];
    char lines[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    double forcing = 20.0;
    double period = 2.0 * 3.14159265358979323846 / forcing;
    ccx_int steps = 200;
    ccx_int i;
    double h = period / (double)steps;
    size_t used = 0;
    int status;
    double harmonic_u;
    double harmonic_v;

    if (!append_format(
            lines, sizeof(lines), &used,
            "%s*AMPLITUDE,NAME=H,TIME=STEP TIME\n", modal_sdof_base)) {
        DYN_REQUIRE(0, "构造简谐振幅输入前缀失败");
    }
    for (i = 0; i <= steps; ++i) {
        double t = period * (double)i / (double)steps;
        if (!append_format(lines, sizeof(lines), &used, "%.12g,%.12g\n", t,
                           sin(forcing * t))) {
            DYN_REQUIRE(0, "构造简谐振幅数据行失败");
        }
    }
    if (!append_format(lines, sizeof(lines), &used,
                       "%s*STEP\n*MODAL DYNAMIC\n%.15g,%.15g\n"
                       "*CLOAD,AMPLITUDE=H\n1,1,1.\n"
                       "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
                       freq_step, h, period)) {
        DYN_REQUIRE(0, "构造简谐模态动力分析步失败");
    }
    snprintf(text, sizeof(text), "%s", lines);
    status = run_modal_case("modal_sdof_harmonic.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == steps &&
                    result.dynamic_output_count == steps,
                "简谐载荷模态动力增量或快照数量错误");
    harmonic_u = (sin(forcing * period) -
                  (forcing / omega) * sin(omega * period)) /
                 (1000.0 - forcing * forcing);
    harmonic_v = (forcing / (1000.0 - forcing * forcing)) *
                 (cos(forcing * period) - cos(omega * period));
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double actual_u = result.dynamic_displacements[base];
        double actual_v = result.dynamic_velocities[base];

        DYN_CHECK(modal_close(actual_u, harmonic_u, 5.0e-4, 1.0e-3) &&
                      modal_close(actual_v, harmonic_v, 5.0e-4, 1.0e-2),
                  "简谐载荷模态响应应与连续简谐解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, amp_step_pre,
             freq_step, amp_cload);
    status = run_modal_case("modal_sdof_amp_step.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        double step_time_u = result.dynamic_displacements[
            (size_t)(result.dynamic_output_count - 1) * 6];

        free_modal_case(&model, &spec, &result, &modes);
        snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base,
                 amp_total_pre, freq_step, amp_cload);
        status = run_modal_case("modal_sdof_amp_total.inp", text, &model,
                                &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(fabs(result.dynamic_displacements[
                           (size_t)(result.dynamic_output_count - 1) * 6] -
                       step_time_u) < 1.0e-12,
                  "TIME=TOTAL TIME 与 STEP TIME 振幅在频率步无时长时响应一致");
        free_modal_case(&model, &spec, &result, &modes);
    }

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             cload_step);
    status = run_modal_case("modal_sdof_cload.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        double cload_u = result.displacements[0];
        double cload_last_time_u = result.dynamic_displacements[
            (size_t)(result.dynamic_output_count - 1) * 6];

        free_modal_case(&model, &spec, &result, &modes);
        snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
                 grav_step);
        status = run_modal_case("modal_sdof_grav.inp", text, &model, &spec,
                                &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(modal_close(result.displacements[0], cload_u, 1.0e-12,
                              1.0e-3) &&
                      modal_close(result.dynamic_displacements[
                                      (size_t)(result.dynamic_output_count -
                                               1) *
                                      6],
                                  cload_last_time_u, 1.0e-12, 1.0e-3),
                  "MASS 点质量 GRAV 载荷应等效于等值集中力模态投影");
        free_modal_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 耦合自由度下的模态投影：两质量 2、接地刚度 100 的体系
 * 由方程 u2=u1 约束，集中力施加在独立节点或依赖节点上都应得到总质量
 * 2、刚度 100 的单自由度解析位移 F/k*(1-cos(omega*t))。
 */
void test_modal_dynamic_equation_projection(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n3,2\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*EQUATION\n2\n2,1,1.,1,1,-1.\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const load_dependent =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const load_independent =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(50.0);
    double final_time = 0.1;
    double expected = 0.01 * (1.0 - cos(omega * final_time));
    int status;

    snprintf(text, sizeof(text), "%s%s%s", base, freq_step, load_dependent);
    status = run_modal_case("modal_equation_dep.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(modal_close(result.displacements[0], expected, 1.0e-9, 1.0e-3) &&
                  modal_close(result.displacements[3], expected, 1.0e-9,
                              1.0e-3),
              "依赖节点集中力在方程约束下应按总质量解析响应");
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", base, freq_step, load_independent);
    status = run_modal_case("modal_equation_indep.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(modal_close(result.displacements[0], expected, 1.0e-9, 1.0e-3) &&
                  modal_close(result.displacements[3], expected, 1.0e-9,
                              1.0e-3),
              "独立节点集中力应得到与依赖节点载荷相同的模态响应");
    free_modal_case(&model, &spec, &result, &modes);
}

/*
 * 检查全局 Rayleigh 阻尼欠阻尼精确解、阻尼器拒绝、*STEP,INC 增量上限
 * 和固定自由度非零初始条件错误。
 */
void test_modal_dynamic_damping_and_errors(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const damp_pre =
        "*DAMPING,ALPHA=2.,BETA=0.001\n";
    static const char *const load_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const dashpot_base =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*DASHPOT,ELSET=ED\n1\n0.5,1.\n1.0,10.\n"
        "*BOUNDARY\n1,2,3\n";
    static const char *const inc_limit_step =
        "*STEP,INC=3\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const fixed_init_pre =
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n1,2,0.01\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    double zeta = 3.0 / (2.0 * omega);
    double omega_d = omega * sqrt(1.0 - zeta * zeta);
    double damping = zeta * omega;
    double ratio = zeta / sqrt(1.0 - zeta * zeta);
    double final_time = 0.1;
    double envelope = exp(-damping * final_time);
    double u_exact =
        (1.0 / 1000.0) *
        (1.0 - envelope * (cos(omega_d * final_time) +
                           ratio * sin(omega_d * final_time)));
    double v_exact =
        (1.0 / 1000.0) * (omega / sqrt(1.0 - zeta * zeta)) * envelope *
        sin(omega_d * final_time);
    double a_exact =
        envelope * (cos(omega_d * final_time) -
                    ratio * sin(omega_d * final_time));
    int status;

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, damp_pre,
             freq_step, load_step);
    status = run_modal_case("modal_sdof_damped.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-9, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-8, 1.0),
                  "Rayleigh 欠阻尼模态响应应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", dashpot_base, freq_step,
             load_step);
    status = run_modal_case("modal_sdof_dashpot.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "频率相关阻尼器表") != NULL,
              "模态动力应明确拒绝频率相关阻尼器表");
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             inc_limit_step);
    status = run_modal_case("modal_sdof_inc_limit.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "增量上限") != NULL,
              "模态动力应执行 *STEP,INC 增量上限");
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, fixed_init_pre,
             freq_step, load_step);
    status = run_modal_case("modal_sdof_fixed_init.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "固定自由度") != NULL,
              "固定自由度非零初始条件应明确报错");
    free_modal_case(&model, &spec, &result, &modes);
}

/*
 * 检查 *MODAL DYNAMIC 中 *MODAL DAMPING 的临界阻尼、过阻尼、直接模态
 * 阻尼区间、未覆盖模态零阻尼以及覆盖全局 *DAMPING 的行为，并与解析解比较。
 */
void test_modal_dynamic_modal_damping(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const load_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const critical_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,%.17g,0.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const direct_critical_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*MODAL DAMPING\n1,1.0\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const direct_over_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*MODAL DAMPING,MODAL=DIRECT\n1,1.5\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const two_dof_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n3,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n4,2\n"
        "*SPRING,ELSET=ES1\n1\n400.\n"
        "*SPRING,ELSET=ES2\n1\n300.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n3.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n";
    static const char *const global_rayleigh =
        "*DAMPING,ALPHA=1000.\n";
    static const char *const two_dof_freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";
    static const char *const two_dof_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n2,1,1.\n"
        "*MODAL DAMPING\n1,0.3\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const range_error_step =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*MODAL DAMPING\n2,0.1\n*END STEP\n";
    char text[4096];
    char step_text[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    double t = 0.1;
    int status;

    snprintf(step_text, sizeof(step_text), critical_step, 2.0 * omega);
    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             step_text);
    status = run_modal_case("modal_critical_rayleigh.inp", text, &model,
                            &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double decay = exp(-omega * t);
        double u_exact = (1.0 / 1000.0) * (1.0 - (1.0 + omega * t) * decay);
        double v_exact = (1.0 / 1000.0) * omega * omega * t * decay;
        double a_exact = 1.0 - 2.0 * omega * v_exact - 1000.0 * u_exact;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-7, 1.0),
                  "Rayleigh 临界阻尼模态响应应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             direct_critical_step);
    status = run_modal_case("modal_critical_direct.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double decay = exp(-omega * t);
        double u_exact = (1.0 / 1000.0) * (1.0 - (1.0 + omega * t) * decay);
        double v_exact = (1.0 / 1000.0) * omega * omega * t * decay;
        double a_exact = 1.0 - 2.0 * omega * v_exact - 1000.0 * u_exact;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-8, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-7, 1.0),
                  "直接模态阻尼临界模态响应应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             direct_over_step);
    status = run_modal_case("modal_overdamped_direct.inp", text, &model,
                            &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double zeta = 1.5;
        double damping = zeta * omega;
        double beta = omega * sqrt(zeta * zeta - 1.0);
        double r2 = -damping - beta;
        double r1 = 1000.0 / r2;
        double a_p = 1.0 / 1000.0;
        double c1 = r2 * a_p / (2.0 * beta);
        double c2 = -a_p - c1;
        double e1 = exp(r1 * t);
        double e2 = exp(r2 * t);
        double u_exact = a_p + c1 * e1 + c2 * e2;
        double v_exact = r1 * c1 * e1 + r2 * c2 * e2;
        double a_exact = 1.0 - 2.0 * damping * v_exact - 1000.0 * u_exact;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-7, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-6, 1.0),
                  "直接模态阻尼过阻尼模态响应应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, global_rayleigh,
             freq_step, load_step);
    status = run_modal_case("modal_global_overdamped.inp", text, &model,
                            &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double zeta = 1000.0 / (2.0 * omega);
        double damping = zeta * omega;
        double beta = omega * sqrt(zeta * zeta - 1.0);
        double r2 = -damping - beta;
        double r1 = 1000.0 / r2;
        double a_p = 1.0 / 1000.0;
        double c1 = r2 * a_p / (2.0 * beta);
        double c2 = -a_p - c1;
        double e1 = exp(r1 * t);
        double e2 = exp(r2 * t);
        double u_exact = a_p + c1 * e1 + c2 * e2;
        double v_exact = r1 * c1 * e1 + r2 * c2 * e2;
        double a_exact = 1.0 - 2.0 * damping * v_exact - 1000.0 * u_exact;

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-7, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-6, 1.0),
                  "全局 Rayleigh 过阻尼模态响应应与解析解一致");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", modal_sdof_base, global_rayleigh,
             freq_step,
             "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
             "*CLOAD\n1,1,1.\n"
             "*MODAL DAMPING,RAYLEIGH\n,,0.,0.\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n");
    status = run_modal_case("modal_damping_override_rayleigh.inp", text,
                            &model, &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 6;
        double u_exact = (1.0 - cos(omega * t)) / 1000.0;
        double v_exact = omega * sin(omega * t) / 1000.0;
        double a_exact = cos(omega * t);

        DYN_CHECK(modal_close(result.dynamic_displacements[base], u_exact,
                              1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_velocities[base], v_exact,
                                  1.0e-7, 1.0e-2) &&
                      modal_close(result.dynamic_accelerations[base],
                                  a_exact, 1.0e-6, 1.0),
                  "*MODAL DAMPING,RAYLEIGH 应覆盖全局 *DAMPING");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", two_dof_base, global_rayleigh,
             two_dof_freq, two_dof_step);
    status = run_modal_case("modal_direct_partial_range.inp", text, &model,
                            &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        ccx_int last = result.dynamic_output_count - 1;
        size_t base = (size_t)last * 12;
        double omega1 = 10.0;
        double zeta1 = 0.3;
        double omega_d = omega1 * sqrt(1.0 - zeta1 * zeta1);
        double decay = exp(-zeta1 * omega1 * t);
        double g1 = 1.0 - decay * (cos(omega_d * t) +
                                   zeta1 / sqrt(1.0 - zeta1 * zeta1) *
                                       sin(omega_d * t));
        double u_node2 = (1.0 / 300.0) * g1;
        double omega2 = sqrt(200.0);
        double u_node1 = (1.0 - cos(omega2 * t)) / 400.0;

        DYN_CHECK(modal_close(result.dynamic_displacements[base + 0], u_node1,
                              1.0e-8, 1.0e-4) &&
                      modal_close(result.dynamic_displacements[base + 6],
                                  u_node2, 1.0e-8, 1.0e-4),
                  "直接模态阻尼区间应只作用于覆盖模态，未覆盖模态保持零阻尼");
    }
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", modal_sdof_base, freq_step,
             range_error_step);
    status = run_modal_case("modal_damping_range_error.inp", text, &model,
                            &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "超过存储模态数量") != NULL,
              "*MODAL DAMPING 模态号超过存储模态数应明确报错");
    free_modal_case(&model, &spec, &result, &modes);
}

/*
 * 检查双自由度弹簧质量、桁架链和 B31 悬臂梁的模态叠加与直接隐式动力
 * （*DYNAMIC,ALPHA=0 小步长 Newmark）末态位移一致性。
 */
void test_modal_dynamic_superposition_consistency(void)
{
    static const char *const two_dof_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES2\n2,2\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES12\n3,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n4,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n5,2\n"
        "*SPRING,ELSET=ES1\n1\n100.\n"
        "*SPRING,ELSET=ES2\n1\n100.\n"
        "*SPRING,ELSET=ES12\n1,1\n100.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n1.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n";
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n";
    static const char *const beam_base =
        "*NODE\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n0.1,0.1\n"
        "0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n";
    static const char *const modal_prefix =
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";
    static const char *const beam_modal_prefix =
        "*STEP\n*FREQUENCY,STORAGE=YES\n12\n*END STEP\n";
    static const char *const two_dof_modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.0005,0.05\n"
        "*CLOAD\n1,1,1.\n*END STEP\n";
    static const char *const two_dof_direct_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n"
        "*CLOAD\n1,1,1.\n*END STEP\n";
    static const char *const truss_modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.0005,0.05\n"
        "*CLOAD\n3,1,1.\n*END STEP\n";
    static const char *const truss_direct_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n"
        "*CLOAD\n3,1,1.\n*END STEP\n";
    static const char *const beam_modal_step =
        "*STEP\n*MODAL DYNAMIC\n0.002,0.5\n"
        "*CLOAD\n3,2,1.\n*END STEP\n";
    static const char *const beam_direct_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.002,0.5\n"
        "*CLOAD\n3,2,1.\n*END STEP\n";
    char text[8192];
    CcxModel modal_model;
    CcxModel direct_model;
    CcxAnalysisSpec modal_spec;
    CcxAnalysisSpec direct_spec;
    CcxStaticResult modal_result;
    CcxStaticResult direct_result;
    CcxEigenResult modes;
    CcxError error;
    int status;
    size_t i;

    snprintf(text, sizeof(text), "%s%s%s", two_dof_base, modal_prefix,
             two_dof_modal_step);
    status = run_modal_case("modal_consistency_2dof_modal.inp", text,
                            &modal_model, &modal_spec, &modal_result, &modes,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s", two_dof_base, two_dof_direct_step);
    status = run_dyn_case("modal_consistency_2dof_direct.inp", text,
                          &direct_model, &direct_spec, &direct_result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(fabs(modal_result.displacements[0] -
                   direct_result.displacements[0]) <=
                  2.0e-3 * (1.0e-3 + fabs(direct_result.displacements[0])) &&
                  fabs(modal_result.displacements[3] -
                       direct_result.displacements[3]) <=
                  2.0e-3 * (1.0e-3 + fabs(direct_result.displacements[3])),
              "双自由度模态叠加与直接动力末态位移应一致");
    free_modal_case(&modal_model, &modal_spec, &modal_result, &modes);
    ccx_static_result_free(&direct_result);
    ccx_analysis_spec_free(&direct_spec);
    ccx_model_free(&direct_model);

    snprintf(text, sizeof(text), "%s%s%s", truss_base, modal_prefix,
             truss_modal_step);
    status = run_modal_case("modal_consistency_truss_modal.inp", text,
                            &modal_model, &modal_spec, &modal_result, &modes,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s", truss_base, truss_direct_step);
    status = run_dyn_case("modal_consistency_truss_direct.inp", text,
                          &direct_model, &direct_spec, &direct_result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < (size_t)modal_model.node_count * 3; ++i) {
        DYN_CHECK(fabs(modal_result.displacements[i] -
                       direct_result.displacements[i]) <=
                      2.0e-3 * (1.0e-5 + fabs(direct_result.displacements[i])),
                  "桁架链模态叠加与直接动力末态位移应一致");
    }
    free_modal_case(&modal_model, &modal_spec, &modal_result, &modes);
    ccx_static_result_free(&direct_result);
    ccx_analysis_spec_free(&direct_spec);
    ccx_model_free(&direct_model);

    snprintf(text, sizeof(text), "%s%s%s", beam_base, beam_modal_prefix,
             beam_modal_step);
    status = run_modal_case("modal_consistency_beam_modal.inp", text,
                            &modal_model, &modal_spec, &modal_result, &modes,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s", beam_base, beam_direct_step);
    status = run_dyn_case("modal_consistency_beam_direct.inp", text,
                          &direct_model, &direct_spec, &direct_result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < (size_t)modal_model.node_count * 3; ++i) {
        DYN_CHECK(fabs(modal_result.displacements[i] -
                       direct_result.displacements[i]) <=
                      5.0e-3 * (1.0e-4 + fabs(direct_result.displacements[i])),
                  "B31 悬臂梁模态叠加与直接动力末态位移应一致");
    }
    free_modal_case(&modal_model, &modal_spec, &modal_result, &modes);
    ccx_static_result_free(&direct_result);
    ccx_analysis_spec_free(&direct_spec);
    ccx_model_free(&direct_model);
}

/*
 * 检查模态动力结果文件：.dat 的 STEP 1 特征值表与 STEP 2 U/V/RF 块，
 * .frd 的 DISP/VELO/FORC/ENER 块，.sta 快照摘要与 .cvg 表头。
 */
void test_modal_dynamic_output(void)
{
    static const char *const step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP,INC=10\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU,V,RF\n"
        "*NODE FILE,FREQUENCY=1\nU,V,RF\n"
        "*EL FILE,FREQUENCY=1\nENER\n"
        "*END STEP\n";
    char text[4096];
    char name[256];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char sta_path[1100];
    char cvg_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double dat_u[3];
    double dat_v[3];
    double dat_rf[3];
    double frd_u[3];
    double frd_v[3];
    double frd_rf[3];
    double frd_energy[1];
    ccx_int last;
    size_t base_index;
    int status;

    snprintf(text, sizeof(text), "%s%s", modal_sdof_base, step);
    status = run_modal_case("modal_output.inp", text, &model, &spec, &result,
                            &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 10 &&
                    result.dynamic_output_count == 10,
                "模态动力输出测试增量数错误");
    snprintf(base, sizeof(base), "%s/modal_output", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(&model, &spec, &result,
                                                    &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    snprintf(sta_path, sizeof(sta_path), "%s.sta", base);
    snprintf(cvg_path, sizeof(cvg_path), "%s.cvg", base);
    DYN_CHECK(file_contains(dat_path, "E I G E N V A L U E   O U T P U T") &&
                  file_contains(dat_path, "S T E P       2") &&
                  file_contains(dat_path, "INCREMENT 10") &&
                  file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)"),
              "模态动力 DAT 应含特征值表和 U/V/RF 快照块");
    DYN_CHECK(file_contains(frd_path, " -4  DISP") &&
                  file_contains(frd_path, " -4  VELO") &&
                  file_contains(frd_path, " -4  FORC") &&
                  file_contains(frd_path, " -4  ENER"),
              "模态动力 FRD 应含 DISP/VELO/FORC/ENER 块");
    DYN_CHECK(file_contains(sta_path, "SUMMARY OF JOB INFORMATION") &&
                  count_lines_with(sta_path, "     2") >= 10,
              "模态动力 STA 应按 STEP 2 写出快照摘要");
    DYN_CHECK(file_contains(cvg_path,
                            "SUMMARY OF C0NVERGENCE INFORMATION"),
              "模态动力 CVG 应写出收敛摘要表头");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "displacements (vx,vy,vz)", &model, 3, dat_u),
                "读取模态动力 DAT 位移失败");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "velocities (vx,vy,vz)", &model, 3, dat_v),
                "读取模态动力 DAT 速度失败");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "forces (fx,fy,fz)", &model, 3, dat_rf),
                "读取模态动力 DAT 反力失败");
    DYN_CHECK(read_frd_last_block(frd_path, "DISP", &model, 3, frd_u) &&
                  read_frd_last_block(frd_path, "VELO", &model, 3, frd_v) &&
                  read_frd_last_block(frd_path, "FORC", &model, 3, frd_rf) &&
                  read_frd_last_block(frd_path, "ENER", &model, 1,
                                      frd_energy),
              "读取模态动力 FRD 结果块失败");
    last = result.dynamic_output_count - 1;
    base_index = (size_t)last * 6;
    DYN_CHECK(modal_close(dat_u[0], result.dynamic_displacements[base_index],
                          1.0e-6, 1.0e-3) &&
                  modal_close(dat_v[0], result.dynamic_velocities[base_index],
                              1.0e-6, 1.0e-2) &&
                  modal_close(dat_rf[0], result.dynamic_reactions[base_index],
                              1.0e-6, 1.0e-2),
              "模态动力 DAT U/V/RF 末态数值应与结果快照一致");
    DYN_CHECK(modal_close(frd_u[0], result.dynamic_displacements[base_index],
                          1.0e-4, 1.0e-3) &&
                  modal_close(frd_v[0], result.dynamic_velocities[base_index],
                              1.0e-4, 1.0e-2) &&
                  modal_close(frd_rf[0], result.dynamic_reactions[base_index],
                              1.0e-4, 1.0e-2) &&
                  frd_energy[0] > 0.0,
              "模态动力 FRD 末态数值与能量应正确");
    (void)name;
    free_modal_case(&model, &spec, &result, &modes);
}

/*
 * 检查模态动力 *EL PRINT,TOTALS=ONLY 的 ELSE/ELKE/EVOL 总量输出：
 * 单自由度弹簧-质量总内能与总动能解析值、DAT 总量块格式、
 * 非三维实体 EVOL 明确报错，以及两个 C3D8 单元模型总体积与 ELSET 子集选择。
 */
void test_modal_dynamic_energy_totals(void)
{
    static const char *const sdof_totals =
        "*ELSET,ELSET=EALL\n1,2\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*EL PRINT,ELSET=EALL,TOTALS=ONLY\n"
        "ELSE,ELKE\n*END STEP\n";
    static const char *const sdof_evol =
        "*ELSET,ELSET=EALL\n1,2\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*EL PRINT,ELSET=EALL,TOTALS=ONLY\n"
        "EVOL\n*END STEP\n";
    static const char *const solid_base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "4,0,1,0\n5,1,1,0\n6,2,1,0\n"
        "7,0,0,1\n8,1,0,1\n9,2,0,1\n"
        "10,0,1,1\n11,1,1,1\n12,2,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,5,4,7,8,11,10\n"
        "2,2,3,6,5,8,9,12,11\n"
        "*ELSET,ELSET=ELEFT\n1\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n5,1,3\n6,1,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,MATERIAL=M,ELSET=EALL\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.01,0.01\n"
        "*CLOAD\n11,1,1.\n"
        "*EL PRINT,ELSET=%s,TOTALS=ONLY\n"
        "ELSE,ELKE,EVOL\n*END STEP\n";
    char text[4096];
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    ccx_int s;
    int status;

    snprintf(text, sizeof(text), "%s%s", modal_sdof_base, sdof_totals);
    status = run_modal_case("modal_totals_sdof.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_total_internal_energy != NULL &&
                    result.dynamic_total_kinetic_energy != NULL &&
                    result.dynamic_total_volume == NULL &&
                    result.dynamic_output_count == 100,
                "模态动力应保存 ELSE/ELKE 总能量数组");
    for (s = 0; s < result.dynamic_output_count; ++s) {
        size_t index = (size_t)s * 6;
        double u = result.dynamic_displacements[index];
        double v = result.dynamic_velocities[index];
        double expected_internal = 0.5 * 1000.0 * u * u;
        double expected_kinetic = 0.5 * 1.0 * v * v;

        DYN_CHECK(modal_close(result.dynamic_total_internal_energy[s],
                              expected_internal, 1.0e-8, 1.0e-3) &&
                      modal_close(result.dynamic_total_kinetic_energy[s],
                                  expected_kinetic, 1.0e-8, 1.0e-3),
                  "单自由度总内能/总动能应与 0.5*k*u^2 和 0.5*m*v^2 一致");
    }
    snprintf(base, sizeof(base), "%s/modal_totals_sdof", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(&model, &spec, &result,
                                                    &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    DYN_CHECK(count_lines_with(
                  dat_path, "total internal energy for set EALL and time") ==
                  100 &&
                  count_lines_with(
                      dat_path, "total kinetic energy for set EALL and time") ==
                      100 &&
                  count_lines_with(dat_path, "total volume") == 0,
              "模态动力 DAT 应逐快照写出 ELSE/ELKE 总量块且不写体积块");
    free_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s", modal_sdof_base, sdof_evol);
    status = run_modal_case("modal_totals_evol.inp", text, &model, &spec,
                            &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "三维实体") != NULL,
              "非三维实体模型的 EVOL 应明确报错");
    free_modal_case(&model, &spec, &result, &modes);

    {
        static const char *const sets[2] = {"EALL", "ELEFT"};
        static const double expected_volume[2] = {2.0, 1.0};
        size_t i;

        for (i = 0; i < 2; ++i) {
            char filled[4096];

            snprintf(filled, sizeof(filled), solid_base, sets[i]);
            status = run_modal_case("modal_totals_solid.inp", filled,
                                    &model, &spec, &result, &modes,
                                    &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.dynamic_output_count == 1 &&
                            result.dynamic_total_internal_energy != NULL &&
                            result.dynamic_total_kinetic_energy != NULL &&
                            result.dynamic_total_volume != NULL,
                        "三维实体模态动力应保存 ELSE/ELKE/EVOL 总量数组");
            DYN_CHECK(modal_close(result.dynamic_total_volume[0],
                                  expected_volume[i], 1.0e-10, 1.0) &&
                          result.dynamic_total_internal_energy[0] > 0.0 &&
                          result.dynamic_total_kinetic_energy[0] >= 0.0,
                      "三维实体总体积应等于 ELSET 所选单元体积和");
            snprintf(base, sizeof(base), "%s/modal_totals_%s",
                     g_dyn_workdir, sets[i]);
            status = ccx_output_write_modal_dynamic_results(
                &model, &spec, &result, &modes, base, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
            DYN_CHECK(file_contains(dat_path, "total volume for set") &&
                          (file_contains(dat_path, sets[i])),
                      "三维实体 DAT 应写出所请求 ELSET 的总体积块");
            free_modal_case(&model, &spec, &result, &modes);
        }
    }

    {
        static const char *const solid_yes_base =
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,2,0,0\n"
            "4,0,1,0\n5,1,1,0\n6,2,1,0\n"
            "7,0,0,1\n8,1,0,1\n9,2,0,1\n"
            "10,0,1,1\n11,1,1,1\n12,2,1,1\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
            "1,1,2,5,4,7,8,11,10\n"
            "2,2,3,6,5,8,9,12,11\n"
            "*ELSET,ELSET=ELEFT\n1\n"
            "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n5,1,3\n6,1,3\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SOLID SECTION,MATERIAL=M,ELSET=EALL\n"
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.01,0.01\n"
            "*CLOAD\n11,1,1.\n"
            "*EL PRINT,ELSET=%s,TOTALS=YES\n"
            "%s\n*END STEP\n";
        static const char *const sets[2] = {"EALL", "ELEFT"};
        static const double expected_volume[2] = {2.0, 1.0};
        char filled[4096];
        size_t i;

        for (i = 0; i < 2; ++i) {
            snprintf(filled, sizeof(filled), solid_yes_base, sets[i],
                     "ELSE,ELKE,EVOL");
            status = run_modal_case("modal_totals_yes_solid.inp", filled,
                                    &model, &spec, &result, &modes,
                                    &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_REQUIRE(result.dynamic_output_count == 1 &&
                            result.dynamic_total_internal_energy != NULL &&
                            result.dynamic_total_kinetic_energy != NULL &&
                            result.dynamic_total_volume != NULL &&
                            result.dynamic_element_internal_energy != NULL &&
                            result.dynamic_element_kinetic_energy != NULL &&
                            result.dynamic_element_volume != NULL,
                        "TOTALS=YES 应保存逐单元与总量数组");
            DYN_CHECK(
                modal_close(result.dynamic_element_volume[0], 1.0, 1.0e-10,
                            1.0) &&
                    modal_close(result.dynamic_element_volume[1],
                                (i == 0) ? 1.0 : 0.0, 1.0e-10, 1.0) &&
                    modal_close(result.dynamic_total_volume[0],
                                expected_volume[i], 1.0e-10, 1.0),
                "逐单元体积应与总量体积一致且未选单元为 0");
            DYN_CHECK(
                modal_close(result.dynamic_element_internal_energy[0] +
                                result.dynamic_element_internal_energy[1],
                            result.dynamic_total_internal_energy[0],
                            1.0e-10, 1.0) &&
                    modal_close(result.dynamic_element_kinetic_energy[0] +
                                    result.dynamic_element_kinetic_energy[1],
                                result.dynamic_total_kinetic_energy[0],
                                1.0e-10, 1.0) &&
                    result.dynamic_element_internal_energy[0] > 0.0,
                "逐单元内能/动能之和应等于总量");
            if (i == 1) {
                DYN_CHECK(result.dynamic_element_internal_energy[1] == 0.0 &&
                              result.dynamic_element_kinetic_energy[1] == 0.0,
                          "未选中单元的能量数组值应为 0");
            }
            snprintf(base, sizeof(base), "%s/modal_totals_yes_%s",
                     g_dyn_workdir, sets[i]);
            status = ccx_output_write_modal_dynamic_results(
                &model, &spec, &result, &modes, base, &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
            DYN_CHECK(
                count_lines_with(
                    dat_path,
                    "internal energy (element, energy) for set") == 1 &&
                    count_lines_with(
                        dat_path,
                        "kinetic energy (elem, energy) for set") == 1 &&
                    count_lines_with(
                        dat_path, "volume (element, volume) for set") == 1 &&
                    count_lines_with(
                        dat_path, "total internal energy for set") == 1 &&
                    count_lines_with(
                        dat_path, "total kinetic energy for set") == 1 &&
                    count_lines_with(
                        dat_path, "total volume for set") == 1,
                "TOTALS=YES DAT 应写逐单元块与总量块");
            DYN_CHECK(
                file_contains(dat_path, "         1  1.000000E+00") &&
                    ((i == 0)
                         ? file_contains(dat_path,
                                         "         2  1.000000E+00")
                         : !file_contains(dat_path,
                                          "         2  1.000000E+00")),
                "逐单元行格式与选中单元输出应正确");
            free_modal_case(&model, &spec, &result, &modes);
        }

        snprintf(filled, sizeof(filled), solid_yes_base, "EALL", "ELSE");
        status = run_modal_case("modal_totals_yes_else_only.inp", filled,
                                &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.dynamic_element_internal_energy != NULL &&
                      result.dynamic_element_kinetic_energy == NULL &&
                      result.dynamic_element_volume == NULL &&
                      result.dynamic_total_internal_energy != NULL &&
                      result.dynamic_total_kinetic_energy == NULL &&
                      result.dynamic_total_volume == NULL,
                  "TOTALS=YES 仅请求 ELSE 时不分配其他能量数组");
        free_modal_case(&model, &spec, &result, &modes);
    }
}

/*
 * 运行模态动力新增测试。
 */
void test_modal_dynamic(void)
{
    test_modal_dynamic_sdof_analytical();
    test_modal_dynamic_harmonic_and_amplitude();
    test_modal_dynamic_equation_projection();
    test_modal_dynamic_damping_and_errors();
    test_modal_dynamic_modal_damping();
    test_modal_dynamic_superposition_consistency();
    test_modal_dynamic_output();
    test_modal_dynamic_energy_totals();
}
