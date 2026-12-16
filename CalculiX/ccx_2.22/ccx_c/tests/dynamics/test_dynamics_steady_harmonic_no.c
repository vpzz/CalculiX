#include "test_dynamics_common.h"

/*
 * 单自由度 HARMONIC=NO 基础模型：节点 1 与节点 2 的 1 自由度由 SPRING2
 * 连接（k=1000），节点 2 带 MASS m=1；节点 1 的 1 自由度在稳态步内由
 * 时间周期 *BOUNDARY,AMPLITUDE 指定。节点 1/2 的 2/3 自由度固定。
 */
static const char *const harmonic_no_bdy_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*NSET,NSET=N1\n2\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n2,2,3\n";

/*
 * 单自由度 HARMONIC=NO 集中力基础模型：节点 1 的 1 自由度由接地 SPRING1
 * 支承并带 MASS m=1，2/3 自由度固定。
 */
static const char *const harmonic_no_load_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 四采样点余弦时间振幅表（周期 1）。
 */
static const char *const harmonic_no_amplitude =
    "*AMPLITUDE,NAME=A1\n"
    "0.,1.,0.25,0.,0.5,-1.,0.75,0.,1.,1.\n";

/*
 * 频率存储分析步文本。
 */
static const char *const harmonic_no_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查无阻尼单自由度时间周期指定位移响应：输出时间点、边界位移、
 * 自由质量位移与支反力均与解析解 k/(k-m*omega^2)*cos(omega*t) 一致。
 * 该测试同时覆盖 HARMONIC=NO 时间采样、实数 DFT 归一化与相位重构。
 */
void test_steady_harmonic_no_periodic_boundary(void)
{
    static const char *const step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n"
        "*BOUNDARY,AMPLITUDE=A1\n"
        "1,1,1,1.\n"
        "*NODE PRINT,NSET=NALL\n"
        "U\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi;
    double lambda = 1000.0;
    double factor = lambda / (lambda - omega * omega);
    double reaction = 1000.0 * (1.0 - factor);
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         harmonic_no_bdy_base, harmonic_no_amplitude,
                         harmonic_no_freq, step) < (int)sizeof(text),
                "构造 HARMONIC=NO 指定位移输入失败");
    status = run_steady_case("steady_hno_bdy_sdof.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_nonharmonic == 1 && result.frequency_count == 4 &&
                    result.mode_count == 1,
                "HARMONIC=NO 应产生一个基础频率的四个时间块");
    DYN_CHECK(steady_close(result.frequencies[0], 0.0, 1.0e-12, 1.0e-12) &&
                  steady_close(result.frequencies[1], 0.25, 1.0e-12,
                               1.0e-12) &&
                  steady_close(result.frequencies[2], 0.5, 1.0e-12,
                               1.0e-12) &&
                  steady_close(result.frequencies[3], 0.75, 1.0e-12,
                               1.0e-12),
              "输出时间点应按 2*pi/freqnh 周期均匀分布");
    DYN_CHECK(steady_close(result.displacements_real[0], 1.0, 1.0e-10,
                           1.0e-9) &&
                  fabs(result.displacements_real[1 * 12 + 0]) < 1.0e-10 &&
                  steady_close(result.displacements_real[2 * 12 + 0], -1.0,
                               1.0e-10, 1.0e-9) &&
                  fabs(result.displacements_real[3 * 12 + 0]) < 1.0e-10,
              "边界节点时间位移应重构为余弦采样");
    DYN_CHECK(steady_close(result.displacements_real[0 * 12 + 6], factor,
                           1.0e-10, 1.0e-9) &&
                  fabs(result.displacements_real[1 * 12 + 6]) < 1.0e-10 &&
                  steady_close(result.displacements_real[2 * 12 + 6],
                               -factor, 1.0e-10, 1.0e-9) &&
                  fabs(result.displacements_real[3 * 12 + 6]) < 1.0e-10,
              "自由质量时间位移应与解析传递函数一致");
    DYN_CHECK(steady_close(result.reactions_real[0], reaction, 1.0e-8,
                           1.0e-8) &&
                  steady_close(result.reactions_real[2 * 12 + 0],
                               -reaction, 1.0e-8, 1.0e-8),
              "固定节点时间反力应与弹簧内力一致");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查 HARMONIC=NO 时间周期集中力响应与无阻尼共振奇异错误边界。
 * 集中力单自由度响应 u=F/(k-m*omega^2)，共振频率处应明确报奇异。
 */
void test_steady_harmonic_no_cload_and_errors(void)
{
    static const char *const load_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "1.,1.,1,1.,4,0.,1.\n"
        "*CLOAD,AMPLITUDE=A1\n"
        "1,1,1.\n"
        "*END STEP\n";
    static const char *const resonance_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "5.032921210448704,5.032921210448704,1,1.,4,0.,1.\n"
        "*BOUNDARY,AMPLITUDE=A1\n"
        "1,1,1,1.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    const double pi = 3.14159265358979323846;
    double omega = 2.0 * pi;
    double expected = 1.0 / (1000.0 - omega * omega);
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         harmonic_no_load_base, harmonic_no_amplitude,
                         harmonic_no_freq, load_step) < (int)sizeof(text),
                "构造 HARMONIC=NO 集中力输入失败");
    status = run_steady_case("steady_hno_cload_sdof.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_nonharmonic == 1 && result.frequency_count == 4 &&
                  steady_close(result.displacements_real[0], expected,
                               1.0e-10, 1.0e-12) &&
                  fabs(result.displacements_real[1 * 6 + 0]) < 1.0e-12 &&
                  steady_close(result.displacements_real[2 * 6 + 0],
                               -expected, 1.0e-10, 1.0e-12) &&
                  fabs(result.displacements_real[3 * 6 + 0]) < 1.0e-12,
              "时间周期集中力响应应与 F/(k-m*omega^2) 余弦采样一致");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                         harmonic_no_bdy_base, harmonic_no_amplitude,
                         harmonic_no_freq, resonance_step) <
                    (int)sizeof(text),
                "构造 HARMONIC=NO 无阻尼共振输入失败");
    status = run_steady_case("steady_hno_resonance.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "HARMONIC=NO 无阻尼共振频率处应明确报奇异错误");
    free_steady_case(&model, &spec, &result, &modes);
}
