#include "test_dynamics_common.h"

/*
 * 单自由度弹簧-质量基础输入：kx=1000、质量 1，节点 1 仅 x 平动自由。
 */
static const char *const multistep_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*NSET,NSET=N1\n1\n"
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
static int run_multistep_case(const char *name, const char *text,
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
        status = ccx_analyze_modal_dynamic(model, spec, result, modes, error);
    }
    return status;
}

/*
 * 释放多步模态动力测试对象。
 * model、spec、result、modes：待释放对象。
 */
static void free_multistep_case(CcxModel *model, CcxAnalysisSpec *spec,
                                CcxStaticResult *result, CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 判断两个标量是否在绝对/相对混合容差内一致。
 * actual、expected：比较值；tolerance：容差；scale：绝对尺度下限。
 * 返回值：一致返回 1，否则返回 0。
 */
static int multistep_close(double actual, double expected, double tolerance,
                           double scale)
{
    return fabs(actual - expected) <=
           tolerance * (scale + fabs(expected));
}

/*
 * 检查频率存储后连续两个模态动力步：同载荷同步长两步与单步长总时间
 * 结果一致、步号/增量重启/累计时间、各步输出请求独立以及步末状态延续
 * 到不同时长与自由振动的解析响应。
 */
void test_modal_dynamic_multistep(void)
{
    static const char *const freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const two_part =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=1\nU\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU,V\n*END STEP\n";
    static const char *const single_long =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.2\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU,V\n*END STEP\n";
    static const char *const load_then_free =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.0005,0.05\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU,V\n*END STEP\n";
    static const char *const damped_then_free =
        "*STEP\n*MODAL DYNAMIC\n0.001,0.1\n"
        "*MODAL DAMPING\n1,0.5\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.05\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=1\nU\n*END STEP\n";
    char text[8192];
    char path[1024];
    char base[512];
    CcxModel model_two;
    CcxAnalysisSpec spec_two;
    CcxStaticResult result_two;
    CcxEigenResult modes_two;
    CcxModel model_single;
    CcxAnalysisSpec spec_single;
    CcxStaticResult result_single;
    CcxEigenResult modes_single;
    CcxModel model_free;
    CcxAnalysisSpec spec_free;
    CcxStaticResult result_free;
    CcxEigenResult modes_free;
    CcxError error;
    double omega = sqrt(1000.0);
    ccx_int i;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", multistep_sdof_base, freq,
             two_part);
    status = run_multistep_case("multistep_two.inp", text, &model_two,
                                &spec_two, &result_two, &modes_two, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s%s", multistep_sdof_base, freq,
             single_long);
    status = run_multistep_case("multistep_single.inp", text, &model_single,
                                &spec_single, &result_single, &modes_single,
                                &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result_two.dynamic_output_count == 200 &&
                    result_single.dynamic_output_count == 200 &&
                    result_two.dynamic_increment_count == 200 &&
                    result_two.dynamic_step_number == 3 &&
                    result_two.dynamic_step_numbers != NULL &&
                    modes_two.mode_count == 1,
                "两步模态动力结果元数据错误");
    for (i = 0; i < 200; ++i) {
        int step = (i < 100) ? 2 : 3;
        ccx_int increment = (i < 100) ? i + 1 : i - 99;
        double time = (double)(i + 1) * 0.001;
        size_t offset = (size_t)i * 6;

        DYN_CHECK(result_two.dynamic_step_numbers[i] == step &&
                      result_two.dynamic_increments[i] == increment &&
                      fabs(result_two.dynamic_times[i] - time) < 1.0e-12,
                  "两步模态动力步号/增量重启/累计时间错误");
        DYN_CHECK(fabs(result_two.dynamic_displacements[offset] -
                       result_single.dynamic_displacements[offset]) <
                      1.0e-10 &&
                      fabs(result_two.dynamic_velocities[offset] -
                           result_single.dynamic_velocities[offset]) <
                          1.0e-8,
                  "连续两步与单步长总时间响应应一致");
    }
    snprintf(base, sizeof(base), "%s/multistep_output", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(
        &model_two, &spec_two, &result_two, &modes_two, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    DYN_CHECK(file_contains(path, "S T E P       3") &&
                  file_contains(path, "1.0000000E-03") &&
                  file_contains(path, "1.0100000E-01") &&
                  count_lines_with(path, "INCREMENT") == 200 &&
                  count_lines_with(path, "for set N1") == 100 &&
                  count_lines_with(path, "for set NALL") == 200 &&
                  count_lines_with(path, "velocities") == 100 &&
                  count_lines_with(path, "displacements") == 200,
              "多步模态动力 DAT 分块/步号/时间/各步输出请求错误");
    free_multistep_case(&model_two, &spec_two, &result_two, &modes_two);
    free_multistep_case(&model_single, &spec_single, &result_single,
                        &modes_single);

    snprintf(text, sizeof(text), "%s%s%s", multistep_sdof_base, freq,
             load_then_free);
    status = run_multistep_case("multistep_free.inp", text, &model_free,
                                &spec_free, &result_free, &modes_free,
                                &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        double u0 = (1.0 - cos(omega * 0.1)) / 1000.0;
        double v0 = omega * sin(omega * 0.1) / 1000.0;

        DYN_REQUIRE(result_free.dynamic_output_count == 200 &&
                        result_free.dynamic_increments[100] == 1 &&
                        result_free.dynamic_step_numbers[199] == 3,
                    "不同时长第二步模态动力快照编号错误");
        for (i = 0; i < 100; ++i) {
            double tau = (double)(i + 1) * 0.0005;
            double time = 0.1 + tau;
            double u_exact =
                u0 * cos(omega * tau) + v0 / omega * sin(omega * tau);
            double v_exact =
                -u0 * omega * sin(omega * tau) + v0 * cos(omega * tau);
            size_t offset = (size_t)(100 + i) * 6;

            DYN_CHECK(fabs(result_free.dynamic_times[100 + i] - time) <
                          1.0e-12 &&
                          multistep_close(
                              result_free.dynamic_displacements[offset],
                              u_exact, 1.0e-8, 1.0e-3) &&
                          multistep_close(
                              result_free.dynamic_velocities[offset],
                              v_exact, 1.0e-7, 3.0e-2),
                      "第二步自由振动应从第一步末模态状态与累计时间延续");
        }
    }
    free_multistep_case(&model_free, &spec_free, &result_free, &modes_free);

    snprintf(text, sizeof(text), "%s%s%s", multistep_sdof_base, freq,
             damped_then_free);
    status = run_multistep_case("multistep_damped.inp", text, &model_free,
                                &spec_free, &result_free, &modes_free,
                                &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    {
        double zeta = 0.5;
        double damp = zeta * omega;
        double omega_d = omega * sqrt(1.0 - zeta * zeta);
        double coefficient = zeta / sqrt(1.0 - zeta * zeta);
        double decay = exp(-damp * 0.1);
        double u0 = (1.0 - decay * (cos(omega_d * 0.1) +
                                    coefficient * sin(omega_d * 0.1))) /
                    1000.0;
        double v0 = decay * sin(omega_d * 0.1) / omega_d;

        DYN_REQUIRE(result_free.dynamic_output_count == 150 &&
                        result_free.dynamic_step_numbers[149] == 3,
                    "阻尼两模态动力步快照数量错误");
        for (i = 0; i < 50; ++i) {
            double tau = (double)(i + 1) * 0.001;
            double u_exact =
                u0 * cos(omega * tau) + v0 / omega * sin(omega * tau);
            size_t offset = (size_t)(100 + i) * 6;

            DYN_CHECK(multistep_close(result_free.dynamic_displacements[offset],
                                      u_exact, 1.0e-8, 1.0e-3),
                      "第二步模态阻尼独立配置不应延续到第三步");
        }
    }
    free_multistep_case(&model_free, &spec_free, &result_free, &modes_free);
}
