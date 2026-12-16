#include "test_dynamics_common.h"

/*
 * 单自由度弹簧-质量基础输入：节点 1 仅 x 平动自由。
 */
static const char *const adaptive_sdof_base =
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
static int run_adaptive_case(const char *name, const char *text,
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
static void free_adaptive_case(CcxModel *model, CcxAnalysisSpec *spec,
                               CcxStaticResult *result, CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 比较实际值与期望值是否在绝对/相对混合容差内一致。
 * actual、expected：比较值；tolerance：容差；scale：绝对尺度下限。
 * 返回值：一致返回 1，否则返回 0。
 */
static int adaptive_close(double actual, double expected, double tolerance,
                          double scale)
{
    return fabs(actual - expected) <=
           tolerance * (scale + fabs(expected));
}

/*
 * 检查 DIRECT=NO 的自适应步长：无载荷时步长按 1.5 倍增长并在步末截断，
 * 线性斜坡载荷下 DELTMX 按力增量限幅，以及模态位移解析响应。
 */
void test_modal_dynamic_adaptive_sdof(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const growth_step =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const ramp_pre =
        "*AMPLITUDE,NAME=R\n0.,0.,1.,2.\n";
    static const char *const ramp_step =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO,DELTMX=0.5\n0.01,1.\n"
        "*CLOAD,AMPLITUDE=R\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double expected_times[5];
    ccx_int i;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", adaptive_sdof_base, freq_step,
             growth_step);
    status = run_adaptive_case("modal_adaptive_growth.inp", text, &model,
                               &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 5 &&
                    result.dynamic_output_count == 5,
                "自适应增长算例增量或快照数错误");
    expected_times[0] = 1.0e-5;
    expected_times[1] = 2.5e-5;
    expected_times[2] = 4.75e-5;
    expected_times[3] = 8.125e-5;
    expected_times[4] = 1.0e-4;
    for (i = 0; i < 5; ++i) {
        DYN_CHECK(result.dynamic_increments[i] == i + 1 &&
                      fabs(result.dynamic_times[i] - expected_times[i]) <
                          1.0e-15,
                  "无载荷自适应步长应按 1.5 倍增长并在步末截断");
    }
    free_adaptive_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s%s", adaptive_sdof_base, ramp_pre,
             freq_step, ramp_step);
    status = run_adaptive_case("modal_adaptive_deltmx.inp", text, &model,
                               &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 11 &&
                    result.dynamic_output_count == 11,
                "DELTMX 限幅算例增量或快照数错误");
    for (i = 0; i < 8; ++i) {
        double expected_time = 0.0;
        int k;

        for (k = 0; k <= i; ++k) {
            expected_time += 0.01 * pow(1.5, (double)k);
        }
        DYN_CHECK(result.dynamic_increments[i] == i + 1 &&
                      adaptive_close(result.dynamic_times[i], expected_time,
                                     1.0e-12, 1.0e-12),
                  "力限幅前步长应按 1.5 倍增长");
    }
    DYN_CHECK(fabs(result.dynamic_times[8] - 0.742578125) < 1.0e-12 &&
                  fabs(result.dynamic_times[9] - 0.992578125) < 1.0e-12 &&
                  fabs(result.dynamic_times[10] - 1.0) < 1.0e-12,
              "DELTMX 限幅后步长应保持常数并在步末截断");
    {
        double omega = sqrt(1000.0);
        double time = result.dynamic_times[10];
        size_t base = (size_t)10 * 6;
        double u_exact = (2.0 / 1000.0) * (time - sin(omega * time) / omega);
        double v_exact = (2.0 / 1000.0) * (1.0 - cos(omega * time));

        DYN_CHECK(adaptive_close(result.dynamic_displacements[base], u_exact,
                                 1.0e-9, 1.0e-3) &&
                      adaptive_close(result.dynamic_velocities[base],
                                     v_exact, 1.0e-9, 1.0e-2),
                  "自适应积分位移/速度应与线性斜坡精确解一致");
    }
    free_adaptive_case(&model, &spec, &result, &modes);
}

/*
 * 检查 TIME POINTS 强制落点：时间步缩短至指定时间点并仅在该点与步末
 * 保存快照，增量编号保留真实积分次数，快照位移满足解析解。
 */
void test_modal_dynamic_timepoints_sdof(void)
{
    static const char *const tp_pre =
        "*TIME POINTS,NAME=TP\n2.e-5,7.e-5\n";
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const tp_step =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=TP\nU\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = sqrt(1000.0);
    double expected_times[3] = {2.0e-5, 7.0e-5, 1.0e-4};
    ccx_int expected_increments[3] = {2, 4, 5};
    ccx_int s;
    int status;

    snprintf(text, sizeof(text), "%s%s%s%s", adaptive_sdof_base, tp_pre,
             freq_step, tp_step);
    status = run_adaptive_case("modal_timepoints_sdof.inp", text, &model,
                               &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count == 5 &&
                    result.dynamic_output_count == 3,
                "TIME POINTS 应仅保存落点与步末快照");
    for (s = 0; s < 3; ++s) {
        double time;
        size_t base = (size_t)s * 6;
        double u_exact;

        DYN_CHECK(result.dynamic_increments[s] == expected_increments[s] &&
                      fabs(result.dynamic_times[s] - expected_times[s]) <
                          1.0e-15,
                  "TIME POINTS 快照增量编号或时间错误");
        time = result.dynamic_times[s];
        u_exact = (1.0 - cos(omega * time)) / 1000.0;
        DYN_CHECK(adaptive_close(result.dynamic_displacements[base], u_exact,
                                 1.0e-9, 1.0e-3),
                  "TIME POINTS 快照位移应与常数载荷解析解一致");
    }
    free_adaptive_case(&model, &spec, &result, &modes);
}

/*
 * 检查 STEADY STATE：阻尼单自由度受常力响应按相对变化提前终止，零位移
 * 收敛安全处理，以及增量上限错误。
 */
void test_modal_dynamic_steady_state_sdof(void)
{
    static const char *const freq_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const steady_damped =
        "*STEP,INC=5000\n*MODAL DYNAMIC,STEADY STATE\n1.e-2,1.e-3\n"
        "*MODAL DAMPING\n1,0.2\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const steady_zero =
        "*STEP,INC=50\n*MODAL DYNAMIC,STEADY STATE\n1.e-2,1.e-3\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const limit_step =
        "*STEP,INC=2\n*MODAL DYNAMIC,DIRECT=NO\n0.01,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    ccx_int last;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", adaptive_sdof_base, freq_step,
             steady_damped);
    status = run_adaptive_case("modal_steady_damped.inp", text, &model,
                               &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_increment_count > 1 &&
                    result.dynamic_increment_count < 1000 &&
                    result.dynamic_output_count ==
                        result.dynamic_increment_count,
                "稳态阻尼算例应提前收敛并保存每个增量快照");
    last = result.dynamic_output_count - 1;
    {
        double omega = sqrt(1000.0);
        double zeta = 0.2;
        double omega_d = omega * sqrt(1.0 - zeta * zeta);
        double time = result.dynamic_times[last];
        double decay = exp(-zeta * omega * time);
        double u_exact =
            (1.0 / 1000.0) *
            (1.0 - decay * (cos(omega_d * time) +
                            zeta / sqrt(1.0 - zeta * zeta) *
                                sin(omega_d * time)));

        DYN_CHECK(adaptive_close(result.dynamic_displacements[(size_t)last * 6],
                                 u_exact, 1.0e-9, 1.0e-3),
                  "稳态终止时刻位移应与阻尼解析解一致");
    }
    DYN_CHECK(fabs(result.dynamic_times[last] -
                   (double)result.dynamic_increments[last] * 1.0e-2) <
                  1.0e-9,
              "固定步长稳态时间应为增量乘以初始步长");
    free_adaptive_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", adaptive_sdof_base, freq_step,
             steady_zero);
    status = run_adaptive_case("modal_steady_zero.inp", text, &model, &spec,
                               &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 1 &&
                  result.dynamic_output_count == 1 &&
                  fabs(result.dynamic_displacements[0]) < 1.0e-15,
              "零位移稳态应安全地在一个增量后收敛");
    free_adaptive_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", adaptive_sdof_base, freq_step,
             limit_step);
    status = run_adaptive_case("modal_adaptive_limit.inp", text, &model,
                               &spec, &result, &modes, &error);
    DYN_CHECK(status == CCX_ERR_SOLVER &&
                  strstr(error.message, "增量上限") != NULL,
              "自适应步数超过 *STEP,INC 应明确报错");
    free_adaptive_case(&model, &spec, &result, &modes);
}
