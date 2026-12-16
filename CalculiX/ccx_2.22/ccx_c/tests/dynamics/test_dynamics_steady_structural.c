#include "test_dynamics_common.h"

/*
 * 单自由度弹簧-质量基础输入：SPRING1 接地刚度 1000、MASS 质量 1。
 */
static const char *const steady_struct_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 单自由度频率存储分析步文本。
 */
static const char *const steady_struct_sdof_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查稳态频响结构阻尼：单自由度解析解与复反力、与 Rayleigh 叠加、
 * *MODAL DAMPING 覆盖全局结构阻尼、消除无阻尼共振奇异、零结构阻尼边界、
 * 双自由度与桁架及梁直接复方程一致、频率扫描与输出块数值，以及
 * *DYNAMIC 与 *MODAL DYNAMIC 组合拒绝。
 */
void test_steady_state_structural_damping(void)
{
    static const char *const two_dof_struct =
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
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.03\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.5,1.5\n"
        "*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const truss_struct =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.03\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,3.,3,1.\n"
        "*CLOAD\n3,1,1.\n*END STEP\n";
    const double pi = 3.14159265358979323846;
    char text[4096];
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double lambda = 1000.0;
    double omega_mode = sqrt(lambda);
    double freq_mode = omega_mode / (2.0 * pi);
    double omega = 2.0 * pi * 10.0;
    double eta = 0.03;
    double force = 1.5;
    double x = lambda - omega * omega;
    double y = eta * lambda;
    double denom = x * x + y * y;
    double u_real = force * x / denom;
    double u_imag = -force * y / denom;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=%.15g\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n"
                     "*NODE PRINT,NSET=NALL\nU,RF,ROT\n"
                     "*END STEP\n",
                     steady_struct_sdof_base, eta, steady_struct_sdof_freq, force) <
                    (int)sizeof(text),
            "构造单自由度结构阻尼稳态输入失败");
    status = run_steady_case("steady_sdof_struct.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 1 && result.mode_count == 1 &&
                    modes.mode_count == 1,
            "单自由度结构阻尼稳态频响应返回一个频率点和一个模态");
    DYN_CHECK(spec.structural_damping_defined == 1 &&
                  !spec.rayleigh_damping_defined &&
                  steady_close(spec.structural_damping, eta, 1.0e-12, 1.0e-9),
              "*DAMPING,STRUCTURAL 应保存到分析请求");
    DYN_CHECK(steady_close(result.frequencies[0], 10.0, 1.0e-12, 1.0) &&
                  steady_close(result.omegas[0], omega, 1.0e-12, 1.0),
              "结构阻尼稳态频率点与 rad/time 换算应正确");
    DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-9,
                           1.0e-9) &&
                  steady_close(result.displacements_imag[0], u_imag, 1.0e-9,
                               1.0e-9) &&
                  steady_close(result.modal_factor_real[0], u_real, 1.0e-9,
                               1.0e-9) &&
                  steady_close(result.modal_factor_imag[0], u_imag, 1.0e-9,
                               1.0e-9),
              "单自由度结构阻尼实部/虚部应与解析解 F/(k(1+iη)-mω²) 一致");
    {
        double amplitude = hypot(result.displacements_real[0],
                                 result.displacements_imag[0]);
        double phase = atan2(result.displacements_imag[0],
                             result.displacements_real[0]);
        double expected_amplitude = hypot(u_real, u_imag);
        double expected_phase = atan2(u_imag, u_real);

        DYN_CHECK(steady_close(amplitude, expected_amplitude, 1.0e-9,
                               1.0e-9) &&
                      steady_close(phase, expected_phase, 1.0e-9, 1.0e-6) &&
                      fabs(result.displacements_real[1]) < 1.0e-15 &&
                      fabs(result.displacements_imag[1]) < 1.0e-15,
                  "结构阻尼幅值/相位应与解析解一致且非活跃自由度为零");
    }
    DYN_CHECK(steady_close(result.reactions_real[0], lambda * u_real - force,
                           1.0e-9, 1.0e-8) &&
                  steady_close(result.reactions_imag[0], lambda * u_imag,
                               1.0e-9, 1.0e-8),
              "结构阻尼复反力应为弹性内力减外载");
    free_steady_case(&model, &spec, &result, &modes);

    {
        double alpha = 2.0;
        double beta = 0.001;
        double y_combined =
            eta * lambda + (alpha + beta * lambda) * omega;
        double denom_combined = x * x + y_combined * y_combined;
        double expected_real = force * x / denom_combined;
        double expected_imag = -force * y_combined / denom_combined;
        double k1[1] = {1000.0};
        double m1[1] = {1.0};
        double f1[1] = {force};
        double direct_real[1];
        double direct_imag[1];

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*DAMPING,ALPHA=%.15g,BETA=%.15g,STRUCTURAL=%.15g\n"
                         "%s*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                         "*CLOAD\n1,1,%.15g\n*END STEP\n",
                         steady_struct_sdof_base, alpha, beta, eta,
                         steady_struct_sdof_freq, force) < (int)sizeof(text),
                "构造结构阻尼与 Rayleigh 组合稳态输入失败");
        status = run_steady_case("steady_sdof_struct_rayleigh.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(steady_direct_response_structural(
                        1, k1, m1, omega, alpha, beta, eta, f1,
                        direct_real, direct_imag),
                    "单自由度结构阻尼直接复系数求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], expected_real,
                               1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   expected_imag, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_real[0],
                                   direct_real[0], 1.0e-10, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   direct_imag[0], 1.0e-10, 1.0e-9),
                  "结构阻尼与 Rayleigh 虚部应线性叠加并与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double y_modal = (2.0 + 0.001 * lambda) * omega;
        double denom_modal = x * x + y_modal * y_modal;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*DAMPING,ALPHA=100.,BETA=0.,STRUCTURAL=0.5\n%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                         "*CLOAD\n1,1,%.15g\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
                         "*END STEP\n",
                         steady_struct_sdof_base, steady_struct_sdof_freq, force) <
                    (int)sizeof(text),
                "构造模态 Rayleigh 覆盖结构阻尼输入失败");
        status = run_steady_case("steady_sdof_struct_override_rayleigh.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * x / denom_modal, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   -force * y_modal / denom_modal, 1.0e-9,
                                   1.0e-9),
                  "*MODAL DAMPING,RAYLEIGH 应完全覆盖全局结构阻尼");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double fric = 2.0 * 0.02 * omega_mode;
        double y_direct = fric * omega;
        double denom_direct = x * x + y_direct * y_direct;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*DAMPING,STRUCTURAL=0.5\n%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                         "*CLOAD\n1,1,%.15g\n"
                         "*MODAL DAMPING\n1,0.02\n*END STEP\n",
                         steady_struct_sdof_base, steady_struct_sdof_freq, force) <
                    (int)sizeof(text),
                "构造直接模态阻尼覆盖结构阻尼输入失败");
        status = run_steady_case("steady_sdof_struct_override_direct.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               force * x / denom_direct, 1.0e-9, 1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   -force * y_direct / denom_direct, 1.0e-9,
                                   1.0e-9),
                  "*MODAL DAMPING 直接模态阻尼应完全覆盖全局结构阻尼");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double xr;
        double yr = eta * lambda;
        double dr;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*DAMPING,STRUCTURAL=%.15g\n%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n%.15g,%.15g\n"
                         "*CLOAD\n1,1,1.\n*END STEP\n",
                         steady_struct_sdof_base, eta, steady_struct_sdof_freq, freq_mode,
                         freq_mode) < (int)sizeof(text),
                "构造结构阻尼共振点输入失败");
        status = run_steady_case("steady_sdof_struct_resonance.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        xr = lambda - result.omegas[0] * result.omegas[0];
        dr = xr * xr + yr * yr;
        DYN_CHECK(steady_close(result.omegas[0], omega_mode, 1.0e-10,
                               1.0e-9) &&
                      steady_close(result.displacements_real[0],
                                   xr / dr, 1.0e-8, 1.0e-8) &&
                      steady_close(result.displacements_imag[0], -yr / dr,
                                   1.0e-8, 1.0e-8) &&
                      fabs(result.displacements_real[0]) < 1.0e-8 &&
                      hypot(result.displacements_real[0],
                            result.displacements_imag[0]) > 0.0,
                  "非零结构阻尼在特征频率处应返回有限响应 1/(iηk)");
        free_steady_case(&model, &spec, &result, &modes);
    }

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n%.15g,%.15g\n"
                     "*CLOAD\n1,1,1.\n*END STEP\n",
                     steady_struct_sdof_base, steady_struct_sdof_freq, freq_mode,
                     freq_mode) < (int)sizeof(text),
            "构造零结构阻尼共振点输入失败");
    status = run_steady_case("steady_sdof_struct_zero_resonance.inp", text,
                             &model, &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
              "结构阻尼为零时在特征频率处仍应报无阻尼共振奇异");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n*END STEP\n",
                     steady_struct_sdof_base, steady_struct_sdof_freq, force) <
                (int)sizeof(text),
            "构造零结构阻尼非共振点输入失败");
    status = run_steady_case("steady_sdof_struct_zero.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], force / x, 1.0e-10,
                           1.0e-9) &&
                  fabs(result.displacements_imag[0]) < 1.0e-15,
              "零结构阻尼非共振响应应退化为无阻尼实数响应");
    free_steady_case(&model, &spec, &result, &modes);

    {
        double k[4] = {200.0, -100.0, -100.0, 250.0};
        double m[4] = {1.0, 0.0, 0.0, 2.0};
        double f[2] = {0.0, 1.0};
        double u_re[2];
        double u_im[2];
        double omega_case = 2.0 * pi * 1.5;

        status = run_steady_case("steady_two_dof_struct.inp", two_dof_struct,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 &&
                        steady_direct_response_structural(
                            2, k, m, omega_case, 2.0, 0.001, eta, f, u_re,
                            u_im),
                    "双自由度结构阻尼直接复系数求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0], 1.0e-5,
                               1.0e-8) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_real[6], u_re[1],
                                   1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[1],
                                   1.0e-5, 1.0e-8),
                  "双自由度结构阻尼与 Rayleigh 叠加应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double k[4] = {2000.0, -1000.0, -1000.0, 1000.0};
        double m[4] = {4.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0, 2.0 / 6.0};
        double f[2] = {0.0, 1.0};
        double u_re[2];
        double u_im[2];
        ccx_int l;

        status = run_steady_case("steady_truss_struct.inp", truss_struct,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 3,
                    "结构阻尼桁架应返回两个模态和三个频率点");
        for (l = 0; l < result.frequency_count; ++l) {
            size_t offset = (size_t)l * 6 * (size_t)model.node_count;

            if (!steady_direct_response_structural(
                    2, k, m, result.omegas[l], 2.0, 0.001, eta, f, u_re,
                    u_im)) {
                DYN_REQUIRE(0, "桁架结构阻尼直接复系数求解失败");
            }
            DYN_CHECK(steady_close(result.displacements_real[offset + 6],
                                   u_re[0], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_imag[offset + 6],
                                       u_im[0], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_real[offset + 12],
                                       u_re[1], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_imag[offset + 12],
                                       u_im[1], 1.0e-5, 1.0e-8),
                      "桁架链结构阻尼多模态应与直接复方程一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double expected_freq[5];
        double values_real[3];
        double values_imag[3];
        ccx_int l;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s*DAMPING,STRUCTURAL=%.15g\n%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n4.,6.,3,1.\n"
                         "*CLOAD\n1,1,1.\n"
                         "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
                         steady_struct_sdof_base, eta, steady_struct_sdof_freq) <
                    (int)sizeof(text),
                "构造结构阻尼频率扫描输入失败");
        status = run_steady_case("steady_sdof_struct_sweep.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.frequency_count == 5,
                    "结构阻尼扫频应产生五个频率点");
        expected_freq[0] = 4.0;
        expected_freq[1] = 0.5 * (4.0 + freq_mode);
        expected_freq[2] = freq_mode;
        expected_freq[3] = 0.5 * (freq_mode + 6.0);
        expected_freq[4] = 6.0;
        for (l = 0; l < result.frequency_count; ++l) {
            double omega_l = 2.0 * pi * expected_freq[l];
            double x_l = lambda - omega_l * omega_l;
            double y_l = eta * lambda;
            double d_l = x_l * x_l + y_l * y_l;
            size_t offset = (size_t)l * 6;

            DYN_CHECK(steady_close(result.frequencies[l], expected_freq[l],
                                   1.0e-6, 1.0e-6) &&
                          steady_close(result.displacements_real[offset],
                                       x_l / d_l, 1.0e-7, 1.0e-8) &&
                          steady_close(result.displacements_imag[offset],
                                       -y_l / d_l, 1.0e-7, 1.0e-8),
                      "结构阻尼扫频点位移应与逐点解析解一致");
        }
        snprintf(base, sizeof(base), "%s/steady_struct_sweep", g_dyn_workdir);
        status = ccx_output_write_steady_state_results(&model, &spec,
                                                       &result, &modes, base,
                                                       &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        DYN_REQUIRE(steady_read_nodal_block(
                        dat_path, "displacements (vx,vy,vz)", 1, 1,
                        values_real) &&
                        steady_read_nodal_block(
                            dat_path, "displacements (vx,vy,vz)", 2, 1,
                            values_imag),
                    "读取结构阻尼稳态 DAT 位移块失败");
        DYN_CHECK(steady_close(values_real[0], result.displacements_real[0],
                               1.0e-5, 1.0e-9) &&
                      steady_close(values_imag[0],
                                   result.displacements_imag[0], 1.0e-5,
                                   1.0e-9),
                  "结构阻尼稳态 DAT 实部/虚部块数值应与结果数组一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.02\n"
                     "*STEP\n*DYNAMIC\n0.01,0.1\n*END STEP\n",
                     steady_struct_sdof_base) < (int)sizeof(text),
            "构造结构阻尼动力拒绝输入失败");
    expect_parse_error("steady_struct_reject_dynamic.inp", text,
                       "STRUCTURAL",
                       "结构阻尼与 *DYNAMIC 组合应明确报错");
    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,STRUCTURAL=0.02\n%s"
                     "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n*END STEP\n",
                     steady_struct_sdof_base, steady_struct_sdof_freq) < (int)sizeof(text),
            "构造结构阻尼模态动力拒绝输入失败");
    expect_parse_error("steady_struct_reject_modal.inp", text,
                       "STRUCTURAL",
                       "结构阻尼与 *MODAL DYNAMIC 组合应明确报错");
}

