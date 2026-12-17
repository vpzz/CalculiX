#include "test_dynamics_common.h"

/* 阶段121单自由度模型：k=4、m=1、接地 DASHPOT1 系数由参数给定。 */
static const char *const s121_sdof_fmt =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
    "*SPRING,ELSET=ES\n1\n4.\n*MASS,ELSET=EM\n1.\n"
    "*DASHPOT,ELSET=ED\n1\n%.17g\n*BOUNDARY\n1,2,3\n";

/* 解析并运行模态动力阻尼器算例；返回状态并输出模型/请求/结果/模态。 */
static int s121_run(const char *name, const char *text, CcxModel *model,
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

/* 释放模态动力阻尼器测试对象。 */
static void s121_free(CcxModel *model, CcxAnalysisSpec *spec,
                      CcxStaticResult *result, CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/* 判断 actual 与 expected 是否在 tolerance*(scale+|expected|) 内一致。 */
static int s121_close(double actual, double expected, double tolerance,
                      double scale)
{
    return fabs(actual - expected) <= tolerance * (scale + fabs(expected));
}

/* 构造单自由度模型加前置/模态步文本；成功返回1，缓冲不足返回0。 */
static int s121_build(char *text, size_t size, double c,
                      const char *pre_step, const char *modal_step)
{
    int length = snprintf(text, size, s121_sdof_fmt, c);

    if (length < 0 || (size_t)length >= size) {
        return 0;
    }
    return snprintf(text + (size_t)length, size - (size_t)length, "%s%s",
                    pre_step, modal_step) >= 0;
}

/* 计算 omega=2、u_inf=0.25、衰减率 a 的欠阻尼阶跃响应位移与速度。 */
static void s121_under_step(double t, double a, double *u, double *v)
{
    double wd = sqrt(4.0 - a * a);
    double decay = exp(-a * t);

    *u = 0.25 * (1.0 - decay * (cos(wd * t) + a / wd * sin(wd * t)));
    *v = 0.25 * decay * (4.0 / wd) * sin(wd * t);
}

/* 检查单自由度欠阻尼/初始速度/临界/过阻尼解析解与 DAT/FRD 输出。 */
void test_stage121_modal_dashpot_sdof(void)
{
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const under =
        "*STEP\n*MODAL DYNAMIC\n0.001,1.\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU,V,RF\n"
        "*NODE FILE,FREQUENCY=100\nU,V,RF\n"
        "*EL FILE,FREQUENCY=100\nENER\n*END STEP\n";
    static const char *const free_step =
        "*STEP\n*MODAL DYNAMIC\n0.005,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU,V\n*END STEP\n";
    static const char *const loaded =
        "*STEP\n*MODAL DYNAMIC\n0.005,1.\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU,V\n*END STEP\n";
    static const char *const init_v =
        "*INITIAL CONDITIONS,TYPE=VELOCITY\n1,1,0.05\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    char text[8192], base[1024], dat_path[1100], frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double u, v, a, dat_u[3], frd_u[3];
    double coefficients[2] = {4.0, 6.0};
    size_t index;
    int k, status;

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, freq, under),
                "构造欠阻尼模态动力输入失败");
    status = s121_run("s121_under.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 10 &&
                    fabs(result.dynamic_times[9] - 1.0) < 1.0e-12,
                "欠阻尼快照时间与数量错误");
    index = 9 * (size_t)model.node_count * 6;
    s121_under_step(1.0, 1.0, &u, &v);
    a = 1.0 - 2.0 * v - 4.0 * u;
    DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                         1.0e-3) &&
                  s121_close(result.dynamic_velocities[index], v, 1.0e-8,
                             1.0e-2) &&
                  s121_close(result.dynamic_accelerations[index], a, 1.0e-7,
                             1.0),
              "单自由度欠阻尼模态响应应与解析解一致");
    snprintf(base, sizeof(base), "%s/s121_under", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(&model, &spec, &result,
                                                    &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  file_contains(dat_path, "forces (fx,fy,fz)") &&
                  file_contains(frd_path, " -4  DISP") &&
                  file_contains(frd_path, " -4  ENER"),
              "阻尼器模态动力 DAT/FRD 应输出 U/V/RF 与能量块");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "displacements (vx,vy,vz)", &model, 3, dat_u) &&
                    read_frd_last_block(frd_path, "DISP", &model, 3, frd_u),
                "读取阻尼器 DAT/FRD 位移失败");
    DYN_CHECK(s121_close(dat_u[0], result.dynamic_displacements[index], 1.0e-6,
                         1.0e-3) &&
                  s121_close(frd_u[0], result.dynamic_displacements[index],
                             1.0e-4, 1.0e-3),
              "DAT/FRD 末态位移应与结果快照一致");
    s121_free(&model, &spec, &result, &modes);

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, init_v, free_step),
                "构造初始速度输入失败");
    status = s121_run("s121_init_v.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    index = (size_t)(result.dynamic_output_count - 1) *
            (size_t)model.node_count * 6;
    {
        double wd = sqrt(3.0), decay = exp(-1.0);

        u = 0.05 / wd * decay * sin(wd);
        v = 0.05 * decay * (cos(wd) - 1.0 / wd * sin(wd));
    }
    DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                         1.0e-3) &&
                  s121_close(result.dynamic_velocities[index], v, 1.0e-8,
                             1.0e-2),
              "阻尼器初始速度自由振动应与解析解一致");
    s121_free(&model, &spec, &result, &modes);

    for (k = 0; k < 2; ++k) {
        double c = coefficients[k], ar = c / 2.0;
        double wd = sqrt(fabs(ar * ar - 4.0));

        DYN_REQUIRE(s121_build(text, sizeof(text), c, freq, loaded),
                    "构造临界/过阻尼输入失败");
        status = s121_run(k == 0 ? "s121_critical.inp" : "s121_over.inp",
                          text, &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        index = (size_t)(result.dynamic_output_count - 1) *
                (size_t)model.node_count * 6;
        if (k == 0) {
            u = 0.25 * (1.0 - 3.0 * exp(-2.0));
            v = 0.25 * 4.0 * exp(-2.0);
        } else {
            double r1 = -ar - wd, r2 = -ar + wd;
            double c1 = -0.25 * r2 / (r2 - r1), c2 = 0.25 * r1 / (r2 - r1);

            u = 0.25 + c1 * exp(r1) + c2 * exp(r2);
            v = r1 * c1 * exp(r1) + r2 * c2 * exp(r2);
        }
        DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                             1.0e-3) &&
                      s121_close(result.dynamic_velocities[index], v, 1.0e-7,
                                 1.0e-2),
                  k == 0 ? "阻尼器临界阻尼响应应与解析解一致"
                         : "阻尼器过阻尼响应应与解析解一致");
        s121_free(&model, &spec, &result, &modes);
    }
}

/* 两自由度物理方程右端项：state=[u1,u2,v1,v2]，刚度 diag(200,100)、c=5。 */
static void s121_two_dof_rhs(const double state[4], double deriv[4])
{
    deriv[0] = state[2];
    deriv[1] = state[3];
    deriv[2] = 1.0 - 200.0 * state[0] - 5.0 * (state[2] - state[3]);
    deriv[3] = -100.0 * state[1] - 5.0 * (state[3] - state[2]);
}

/* 检查非对角阻尼模态矩阵/独立 RK4 参考及 *MODAL DAMPING 覆盖与叠加。 */
void test_stage121_modal_dashpot_coupled_damping(void)
{
    static const char *const two_dof =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=E1\n1,1\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=E2\n2,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=M1\n3,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=M2\n4,2\n"
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n5,1,2\n"
        "*SPRING,ELSET=E1\n1\n200.\n*SPRING,ELSET=E2\n1\n100.\n"
        "*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
        "*DASHPOT,ELSET=ED\n1,1\n5.\n*BOUNDARY\n1,2,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.002,1.\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU,V\n*END STEP\n";
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double state[4] = {0.0, 0.0, 0.0, 0.0};
    double u, v, h = 5.0e-4;
    size_t index;
    int step, i, status;

    status = s121_run("s121_two_dof.inp", two_dof, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(modes.mode_count == 2 &&
                    result.dynamic_output_count == 5,
                "两自由度模态数或快照数错误");
    for (step = 0; step < 2000; ++step) {
        double k1[4], k2[4], k3[4], k4[4], temp[4];

        s121_two_dof_rhs(state, k1);
        for (i = 0; i < 4; ++i) temp[i] = state[i] + 0.5 * h * k1[i];
        s121_two_dof_rhs(temp, k2);
        for (i = 0; i < 4; ++i) temp[i] = state[i] + 0.5 * h * k2[i];
        s121_two_dof_rhs(temp, k3);
        for (i = 0; i < 4; ++i) temp[i] = state[i] + h * k3[i];
        s121_two_dof_rhs(temp, k4);
        for (i = 0; i < 4; ++i) {
            state[i] += h / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] +
                                   k4[i]);
        }
    }
    index = (size_t)(result.dynamic_output_count - 1) * 12;
    DYN_CHECK(s121_close(result.dynamic_displacements[index], state[0],
                         1.0e-5, 1.0e-4) &&
                  s121_close(result.dynamic_displacements[index + 6],
                             state[1], 1.0e-5, 1.0e-4) &&
                  s121_close(result.dynamic_velocities[index], state[2],
                             1.0e-5, 1.0e-3) &&
                  s121_close(result.dynamic_velocities[index + 6], state[3],
                             1.0e-5, 1.0e-3) &&
                  fabs(state[0]) > 1.0e-3 && fabs(state[1]) > 1.0e-3,
              "非对角阻尼两自由度响应应与独立 RK4 解一致");
    s121_free(&model, &spec, &result, &modes);

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0,
                           "*DAMPING,ALPHA=1000.,BETA=0.\n"
                           "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n",
                           "*STEP\n*MODAL DYNAMIC\n0.005,1.\n"
                           "*MODAL DAMPING,RAYLEIGH\n,,0.,0.\n"
                           "*CLOAD\n1,1,1.\n"
                           "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU\n"
                           "*END STEP\n"),
                "构造模态 Rayleigh 覆盖输入失败");
    status = s121_run("s121_override.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    index = (size_t)(result.dynamic_output_count - 1) *
            (size_t)model.node_count * 6;
    s121_under_step(1.0, 1.0, &u, &v);
    DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                         1.0e-3),
              "*MODAL DAMPING 应覆盖全局 Rayleigh 且保留物理阻尼器");
    s121_free(&model, &spec, &result, &modes);

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, freq,
                           "*STEP\n*MODAL DYNAMIC\n0.005,1.\n"
                           "*MODAL DAMPING\n1,0.1\n*CLOAD\n1,1,1.\n"
                           "*NODE PRINT,NSET=NALL,FREQUENCY=100\nU\n"
                           "*END STEP\n"),
                "构造直接模态阻尼叠加输入失败");
    status = s121_run("s121_direct.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    index = (size_t)(result.dynamic_output_count - 1) *
            (size_t)model.node_count * 6;
    s121_under_step(1.0, 1.2, &u, &v);
    DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                         1.0e-3),
              "直接模态阻尼应与物理阻尼器叠加");
    s121_free(&model, &spec, &result, &modes);
}

/* 检查阻尼器 DIRECT=NO/TIMEPOINTS、多步延续与错误边界。 */
void test_stage121_modal_dashpot_adaptive_and_errors(void)
{
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const adaptive_pre =
        "*TIME POINTS,NAME=A\n0.05\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const adaptive =
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n0.01,0.1\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=A\nU,V\n*END STEP\n";
    static const char *const step1 =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.5\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=50\nU,V\n*END STEP\n";
    static const char *const step2 =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.5\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=50\nU,V\n*END STEP\n";
    static const char *const single =
        "*STEP\n*MODAL DYNAMIC\n0.01,1.\n*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=50\nU,V\n*END STEP\n";
    static const char *const missing_def =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*SPRING,ELSET=ES\n1\n4.\n*MASS,ELSET=EM\n1.\n"
        "*BOUNDARY\n1,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const base_motion =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,2\n"
        "*SPRING,ELSET=ES\n1,1\n1000.\n*MASS,ELSET=EM\n1.\n"
        "*DASHPOT,ELSET=ED\n1\n1.\n*BOUNDARY\n1,1,3\n2,2,3\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.02\n"
        "*BASE MOTION,DOF=1,AMPLITUDE=A1,TYPE=DISPLACEMENT\n*END STEP\n";
    char text[16384];
    CcxModel model, single_model;
    CcxAnalysisSpec spec, single_spec;
    CcxStaticResult result, single_result;
    CcxEigenResult modes, single_modes;
    CcxError error;
    double u, v;
    size_t index;
    int status;

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, adaptive_pre, adaptive),
                "构造阻尼器自适应模态输入失败");
    status = s121_run("s121_adaptive.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count >= 2,
                "阻尼器 DIRECT=NO 时点输出快照不足");
    index = (size_t)(result.dynamic_output_count - 1) *
            (size_t)model.node_count * 6;
    s121_under_step(0.1, 1.0, &u, &v);
    DYN_CHECK(s121_close(result.dynamic_displacements[index], u, 1.0e-8,
                         1.0e-3) &&
                  s121_close(result.dynamic_velocities[index], v, 1.0e-8,
                             1.0e-2),
              "阻尼器 DIRECT=NO 时点/步末响应应与解析解一致");
    s121_free(&model, &spec, &result, &modes);

    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, freq, step1) &&
                    snprintf(text + strlen(text),
                             sizeof(text) - strlen(text), "%s", step2) >= 0,
                "构造多步阻尼器模态输入失败");
    status = s121_run("s121_multistep.inp", text, &model, &spec, &result,
                      &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(s121_build(text, sizeof(text), 2.0, freq, single),
                "构造单步对照输入失败");
    status = s121_run("s121_single.inp", text, &single_model, &single_spec,
                      &single_result, &single_modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 2 &&
                    single_result.dynamic_output_count == 2,
                "多步/单步阻尼器模态快照数量错误");
    DYN_CHECK(fabs(result.dynamic_displacements[0] -
                   single_result.dynamic_displacements[0]) < 1.0e-10 &&
                  fabs(result.dynamic_displacements[6] -
                       single_result.dynamic_displacements[6]) < 1.0e-10 &&
                  fabs(result.dynamic_velocities[6] -
                       single_result.dynamic_velocities[6]) < 1.0e-8,
              "多步阻尼器模态响应应与单步长总时间一致");
    s121_free(&single_model, &single_spec, &single_result, &single_modes);
    s121_free(&model, &spec, &result, &modes);

    status = s121_run("s121_missing_def.inp", missing_def, &model, &spec,
                      &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "DASHPOT") != NULL,
              "缺少 *DASHPOT 定义应明确报错");
    s121_free(&model, &spec, &result, &modes);
    status = s121_run("s121_base_motion.inp", base_motion, &model, &spec,
                      &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "BASE MOTION") != NULL,
              "阻尼器与基础运动组合应明确拒绝");
    s121_free(&model, &spec, &result, &modes);
}
