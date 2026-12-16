#include "test_dynamics_common.h"
#include "beam.h"

/*
 * 单自由度弹簧-质量基础输入：SPRING1 接地刚度 1000、MASS 质量 1。
 */
static const char *const steady_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 单自由度频率存储分析步文本。
 */
static const char *const steady_sdof_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 解析并运行稳态频响输入文本。
 * name：测试文件名；text：输入文本；model、spec、result、modes：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int run_steady_case(const char *name, const char *text,
                           CcxModel *model, CcxAnalysisSpec *spec,
                           CcxSteadyStateResult *result,
                           CcxEigenResult *modes, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_steady_state_result_init(result);
    ccx_eigen_result_init(modes);
    status = parse_dyn_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_steady_state(model, spec, result, modes, error);
    }
    return status;
}

/*
 * 释放稳态频响测试对象。
 * model、spec、result、modes：待释放对象。
 */
void free_steady_case(CcxModel *model, CcxAnalysisSpec *spec,
                             CcxSteadyStateResult *result,
                             CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_steady_state_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 按绝对/相对混合容差比较两个标量。
 * actual、expected：比较值；tolerance：容差；scale：绝对尺度下限。
 * 返回值：一致返回 1，否则返回 0。
 */
int steady_close(double actual, double expected, double tolerance,
                        double scale)
{
    return fabs(actual - expected) <=
           tolerance * (scale + fabs(expected));
}

/*
 * 求解复系数稠密线性方程组 (A_r + i A_i) x = b_r（b_i 为零）。
 * n：方程数；a_re、a_im：行主序 n×n 矩阵实部/虚部；b_re：右端实部；
 * x_re、x_im：输出解实部/虚部。返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int steady_complex_solve(int n, const double *a_re,
                                const double *a_im, const double *b_re,
                                double *x_re, double *x_im)
{
    size_t count = (size_t)n * (size_t)n;
    size_t rhs_count = (size_t)n;
    double *mr = NULL;
    double *mi = NULL;
    double *br = NULL;
    double *bi = NULL;
    int col;
    int row;
    int j;
    int ok = 0;

    mr = (double *)malloc(count * sizeof(*mr));
    mi = (double *)malloc(count * sizeof(*mi));
    br = (double *)calloc(rhs_count, sizeof(*br));
    bi = (double *)calloc(rhs_count, sizeof(*bi));
    if (mr == NULL || mi == NULL || br == NULL || bi == NULL) {
        goto cleanup;
    }
    memcpy(mr, a_re, count * sizeof(*mr));
    memcpy(mi, a_im, count * sizeof(*mi));
    memcpy(br, b_re, rhs_count * sizeof(*br));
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
                double tmp_r = mr[(size_t)col * n + j];
                double tmp_i = mi[(size_t)col * n + j];

                mr[(size_t)col * n + j] = mr[(size_t)pivot * n + j];
                mi[(size_t)col * n + j] = mi[(size_t)pivot * n + j];
                mr[(size_t)pivot * n + j] = tmp_r;
                mi[(size_t)pivot * n + j] = tmp_i;
            }
            {
                double tmp_r = br[col];
                double tmp_i = bi[col];

                br[col] = br[pivot];
                bi[col] = bi[pivot];
                br[pivot] = tmp_r;
                bi[pivot] = tmp_i;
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
 * 直接求解含结构阻尼的复频响方程
 * ((1+iη)K - ω²M + iω(αM + βK)) u = F。
 * n：自由度数；k、m：行主序 n×n 刚度/质量矩阵；omega：角频率；
 * alpha、beta：Rayleigh 系数；eta：结构阻尼损耗因子；force：载荷实向量；
 * u_re、u_im：输出复位移。
 * 返回值：成功返回 1，奇异或内存不足返回 0。
 */
int steady_direct_response_structural(int n, const double *k,
                                             const double *m, double omega,
                                             double alpha, double beta,
                                             double eta, const double *force,
                                             double *u_re, double *u_im)
{
    size_t size = (size_t)n * (size_t)n;
    double *ar = (double *)malloc(size * sizeof(*ar));
    double *ai = (double *)malloc(size * sizeof(*ai));
    double omega2 = omega * omega;
    int i;
    int j;
    int ok;

    if (ar == NULL || ai == NULL) {
        free(ar);
        free(ai);
        return 0;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            double stiffness = k[(size_t)i * n + j];
            double mass = m[(size_t)i * n + j];

            ar[(size_t)i * n + j] = stiffness - omega2 * mass;
            ai[(size_t)i * n + j] =
                eta * stiffness +
                omega * (alpha * mass + beta * stiffness);
        }
    }
    ok = steady_complex_solve(n, ar, ai, force, u_re, u_im);
    free(ai);
    free(ar);
    return ok;
}

/*
 * 直接求解复频响方程 (K - ω²M + iω(αM + βK)) u = F。
 * n：自由度数；k、m：行主序 n×n 刚度/质量矩阵；omega：角频率；
 * alpha、beta：Rayleigh 系数；force：载荷实向量；u_re、u_im：输出复位移。
 * 返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int steady_direct_response(int n, const double *k, const double *m,
                                  double omega, double alpha, double beta,
                                  const double *force, double *u_re,
                                  double *u_im)
{
    return steady_direct_response_structural(n, k, m, omega, alpha, beta, 0.0,
                                             force, u_re, u_im);
}

/*
 * 从 DAT 文件读取稳态频响第 occurrence 次出现的节点块中指定节点的三分量。
 * path：文件路径；needle：块标题片段；occurrence：从 1 开始的块序号；
 * node_id：节点号；values：输出三分量。返回值：成功返回 1，否则 0。
 */
int steady_read_nodal_block(const char *path, const char *needle,
                                   int occurrence, int node_id,
                                   double values[3])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int seen = 0;
    int in_block = 0;
    int found = 0;
    int row_seen = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            ++seen;
            in_block = (seen == occurrence);
            row_seen = 0;
            continue;
        }
        if (!in_block) {
            continue;
        }
        if (strstr(line, " for set ") != NULL ||
            strstr(line, " S T E P") != NULL) {
            in_block = 0;
            continue;
        }
        {
            const char *cursor = line;

            while (*cursor != '\0' &&
                   (*cursor == ' ' || *cursor == '\t' ||
                    *cursor == '\r' || *cursor == '\n')) {
                ++cursor;
            }
            if (*cursor == '\0') {
                if (row_seen) {
                    in_block = 0;
                }
                continue;
            }
        }
        {
            long long id;
            double data[3];

            if (sscanf(line, "%lld %lf %lf %lf", &id, &data[0], &data[1],
                       &data[2]) == 4 &&
                id == (long long)node_id) {
                values[0] = data[0];
                values[1] = data[1];
                values[2] = data[2];
                found = 1;
            }
            if (sscanf(line, "%lld %lf %lf %lf", &id, &data[0], &data[1],
                       &data[2]) == 4) {
                row_seen = 1;
            } else if (strstr(line, "node") == NULL && row_seen) {
                in_block = 0;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 检查单自由度弹簧-质量体系的稳态谐响应解析解：幅值/相位、Rayleigh 与
 * 直接模态阻尼等价、共振处阻尼衰减、零阻尼极限、扫频点/上下界/bias、
 * 载荷缩放及频率振幅曲线，以及奇异无阻尼共振和模态号越界错误。
 */
void test_steady_state_sdof_analytical(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double lambda = 1000.0;
    double omega_mode = sqrt(lambda);
    double freq_mode = omega_mode / (2.0 * 3.14159265358979323846);
    double omega = 2.0 * 3.14159265358979323846 * 10.0;
    double alpha = 2.0;
    double beta = 0.001;
    double force = 1.5;
    double x = lambda - omega * omega;
    double y = (alpha + beta * lambda) * omega;
    double denom = x * x + y * y;
    double u_real = force * x / denom;
    double u_imag = -force * y / denom;
    double zeta = (alpha + beta * lambda) / (2.0 * omega_mode);
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n"
                     "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                     "*NODE PRINT,NSET=NALL\nU,RF,ROT\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq, force, alpha,
                     beta) < (int)sizeof(text),
            "构造单自由度 Rayleigh 稳态输入失败");
    status = run_steady_case("steady_sdof_rayleigh.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 1 && result.mode_count == 1 &&
                modes.mode_count == 1,
            "单自由度稳态频响应返回一个频率点和一个模态");
    DYN_CHECK(fabs(result.frequencies[0] - 10.0) < 1.0e-12 &&
              fabs(result.omegas[0] - omega) < 1.0e-10,
          "稳态频响频率点与 cycles/rad 换算应正确");
    DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-10, 1.0e-9) &&
              steady_close(result.displacements_imag[0], u_imag, 1.0e-10,
                           1.0e-9) &&
              steady_close(result.modal_factor_real[0], u_real, 1.0e-10,
                           1.0e-9) &&
              steady_close(result.modal_factor_imag[0], u_imag, 1.0e-10,
                           1.0e-9),
          "单自由度实部/虚部与模态坐标应与解析解一致");
    {
        double amplitude = hypot(result.displacements_real[0],
                                 result.displacements_imag[0]);
        double phase = atan2(result.displacements_imag[0],
                             result.displacements_real[0]);
        double expected_amplitude = hypot(u_real, u_imag);
        double expected_phase = atan2(u_imag, u_real);

        DYN_CHECK(steady_close(amplitude, expected_amplitude, 1.0e-9, 1.0e-9) &&
                  steady_close(phase, expected_phase, 1.0e-9, 1.0e-6),
              "幅值和相位应与解析解一致");
        DYN_CHECK(fabs(result.displacements_real[1]) < 1.0e-15 &&
                  fabs(result.displacements_imag[1]) < 1.0e-15,
              "非活跃自由度响应应为零");
    }
    DYN_CHECK(steady_close(result.reactions_real[0],
                       lambda * u_real - force, 1.0e-9, 1.0e-8) &&
              steady_close(result.reactions_imag[0], lambda * u_imag,
                           1.0e-9, 1.0e-8),
          "单自由度复反力应为弹性内力减外载");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,ALPHA=%.15g,BETA=%.15g\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n"
                     "*END STEP\n",
                     steady_sdof_base, alpha, beta, steady_sdof_freq,
                     force) < (int)sizeof(text),
            "构造全局 Rayleigh 阻尼稳态输入失败");
    status = run_steady_case("steady_sdof_global_damping.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-9,
                           1.0e-9) &&
                  steady_close(result.displacements_imag[0], u_imag, 1.0e-9,
                               1.0e-9),
              "无 *MODAL DAMPING 时应回退使用全局 *DAMPING Rayleigh 阻尼");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s*DAMPING,ALPHA=100.,BETA=0.\n%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n"
                     "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq, force, alpha,
                     beta) < (int)sizeof(text),
            "构造模态阻尼覆盖全局阻尼输入失败");
    status = run_steady_case("steady_sdof_damping_override.inp", text,
                             &model, &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-9,
                           1.0e-9) &&
                  steady_close(result.displacements_imag[0], u_imag, 1.0e-9,
                               1.0e-9),
              "*MODAL DAMPING,RAYLEIGH 应优先于全局 *DAMPING");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "10.,10.\n"
                     "*DLOAD\n2,GRAV,3.,1.,0.,0.\n"
                     "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq, alpha,
                     beta) < (int)sizeof(text),
            "构造质量单元 GRAV 稳态输入失败");
    status = run_steady_case("steady_sdof_grav.inp", text, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0],
                           3.0 * x / denom, 1.0e-9, 1.0e-9) &&
                  steady_close(result.displacements_imag[0],
                               -3.0 * y / denom, 1.0e-9, 1.0e-9),
              "稳态频响 *DLOAD GRAV 质量载荷应等效于对应集中力");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "10.,10.\n"
                     "*CLOAD\n1,1,%.15g\n"
                     "*MODAL DAMPING\n1,%.15g\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq, force,
                     zeta) < (int)sizeof(text),
            "构造单自由度直接模态阻尼稳态输入失败");
    status = run_steady_case("steady_sdof_modal_damping.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-9, 1.0e-9) &&
              steady_close(result.displacements_imag[0], u_imag, 1.0e-9,
                           1.0e-9),
          "直接模态阻尼比与等价 Rayleigh 阻尼结果应一致");
    free_steady_case(&model, &spec, &result, &modes);

    {
        double f_low = 5.0;
        double omega_low = 2.0 * 3.14159265358979323846 * f_low;
        double expected = 2.0 / (lambda - omega_low * omega_low);

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "%.15g,%.15g\n"
                         "*CLOAD\n1,1,2.\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq, f_low,
                         f_low) < (int)sizeof(text),
                "构造零阻尼稳态输入失败");
        status = run_steady_case("steady_sdof_zero_damping.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], expected, 1.0e-10,
                           1.0e-8) &&
                  fabs(result.displacements_imag[0]) < 1.0e-15,
              "零阻尼极限响应应为实数且与静态刚度解析一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double amplitude50;
        double amplitude100;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "%.15g,%.15g\n"
                         "*CLOAD\n1,1,1.\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,50.,0.\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq, freq_mode,
                         freq_mode) < (int)sizeof(text),
                "构造共振点 Rayleigh 稳态输入失败");
        status = run_steady_case("steady_sdof_resonance50.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        amplitude50 = hypot(result.displacements_real[0],
                            result.displacements_imag[0]);
        DYN_CHECK(steady_close(amplitude50, 1.0 / (50.0 * omega_mode), 1.0e-4,
                           1.0e-6),
              "共振点 Rayleigh 阻尼响应幅值应约为 F/(alpha*omega)");
        free_steady_case(&model, &spec, &result, &modes);

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "%.15g,%.15g\n"
                         "*CLOAD\n1,1,1.\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,100.,0.\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq, freq_mode,
                         freq_mode) < (int)sizeof(text),
                "构造共振点双倍阻尼稳态输入失败");
        status = run_steady_case("steady_sdof_resonance100.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        amplitude100 = hypot(result.displacements_real[0],
                             result.displacements_imag[0]);
        DYN_CHECK(steady_close(amplitude100, 0.5 * amplitude50, 1.0e-5, 1.0e-8),
              "双倍 Rayleigh 阻尼应使共振幅值减半");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "4.,6.,3,1.\n"
                         "*CLOAD\n1,1,1.\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,2.,0.\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq) <
                    (int)sizeof(text),
                "构造含特征频率扫频输入失败");
        status = run_steady_case("steady_sdof_sweep.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.frequency_count == 5,
              "单特征频率、n=3 的扫频应产生 5 个频率点");
        DYN_CHECK(steady_close(result.frequencies[0], 4.0, 1.0e-12, 1.0) &&
                  steady_close(result.frequencies[4], 6.0, 1.0e-12, 1.0) &&
                  steady_close(result.frequencies[2], freq_mode, 1.0e-6,
                               1.0e-6) &&
                  steady_close(result.frequencies[1],
                               0.5 * (4.0 + freq_mode), 1.0e-6, 1.0e-6) &&
                  steady_close(result.frequencies[3],
                               0.5 * (freq_mode + 6.0), 1.0e-6, 1.0e-6),
              "扫频点应包含上下界和特征频率，bias=1 时应等距插值");
        free_steady_case(&model, &spec, &result, &modes);

        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "1.,2.,4,1.\n"
                         "*CLOAD\n1,1,1.\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,2.,0.\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq) <
                    (int)sizeof(text),
                "构造无特征频率扫频输入失败");
        status = run_steady_case("steady_sdof_no_eigen_sweep.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.frequency_count == 4 &&
                  steady_close(result.frequencies[1], 1.0 + 1.0 / 3.0, 1.0e-12,
                               1.0) &&
                  steady_close(result.frequencies[2], 2.0 - 1.0 / 3.0, 1.0e-12,
                               1.0),
              "无特征频率时 bias=1 应在上下界之间等距取点");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s"
                         "*AMPLITUDE,NAME=A1\n0.,1.,20.,2.\n"
                         "%s"
                         "*STEP\n*STEADY STATE DYNAMICS\n"
                         "10.,10.\n"
                         "*CLOAD,AMPLITUDE=A1\n1,1,1.\n"
                         "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
                         "*END STEP\n",
                         steady_sdof_base, steady_sdof_freq) <
                    (int)sizeof(text),
                "构造频率振幅稳态输入失败");
        status = run_steady_case("steady_sdof_amplitude.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_real, 1.0e-9,
                           1.0e-9) &&
                  steady_close(result.displacements_imag[0], u_imag, 1.0e-9,
                               1.0e-9),
              "*AMPLITUDE 应按频率（cycles/time）缩放谐波载荷");
        free_steady_case(&model, &spec, &result, &modes);
    }

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n"
                     "4.,6.,3,1.\n"
                     "*CLOAD\n1,1,1.\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq) <
                    (int)sizeof(text),
            "构造无阻尼共振错误输入失败");
    status = run_steady_case("steady_sdof_singular.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
          "无阻尼在模态频率处应明确报奇异错误");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                     "%s%s"
                     "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                     "*CLOAD\n1,1,1.\n"
                     "*MODAL DAMPING\n2,0.02\n"
                     "*END STEP\n",
                     steady_sdof_base, steady_sdof_freq) < (int)sizeof(text),
            "构造模态号越界错误输入失败");
    status = run_steady_case("steady_sdof_mode_range.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
              strstr(error.message, "超过存储模态数量") != NULL,
          "模态阻尼范围超过存储模态数应明确报错");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查双自由度弹簧-质量、两点桁架和两单元 B31 悬臂梁的稳态频响与直接
 * 复系数线性方程解一致，覆盖多模态叠加。
 */
void test_steady_state_multidof_direct(void)
{
    static const char *const two_dof_base =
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
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.5,1.5\n"
        "*CLOAD\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,3.,3,1.\n"
        "*CLOAD\n3,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    static const char *const beam_base =
        "*NODE\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n12\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*CLOAD\n3,2,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    static const char *const beam_struct_input =
        "*NODE\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.03\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n12\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,2.\n"
        "*CLOAD\n3,2,1.\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    {
        double k[4] = {200.0, -100.0, -100.0, 250.0};
        double m[4] = {1.0, 0.0, 0.0, 2.0};
        double force[2] = {0.0, 1.0};
        double u_re[2];
        double u_im[2];
        double omega = 2.0 * 3.14159265358979323846 * 1.5;

        status = run_steady_case("steady_two_dof.inp", two_dof_base, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2,
                "双自由度稳态频响应使用两个存储模态");
        DYN_REQUIRE(steady_direct_response(2, k, m, omega, 2.0, 0.001, force,
                                       u_re, u_im),
                "双自由度直接复系数求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0], 1.0e-5,
                           1.0e-8) &&
                  steady_close(result.displacements_imag[0], u_im[0], 1.0e-5,
                               1.0e-8) &&
                  steady_close(result.displacements_real[6], u_re[1], 1.0e-5,
                               1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_im[1], 1.0e-5,
                               1.0e-8),
              "双自由度模态叠加应与直接复频响方程解一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double k[4] = {2000.0, -1000.0, -1000.0, 1000.0};
        double m[4] = {4.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0, 2.0 / 6.0};
        double force[2] = {0.0, 1.0};
        double u_re[2];
        double u_im[2];
        ccx_int l;

        status = run_steady_case("steady_truss.inp", truss_base, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 3,
                "两点桁架应返回两个模态和三个频率点");
        for (l = 0; l < result.frequency_count; ++l) {
            size_t base = (size_t)l * 6 * (size_t)model.node_count;

            if (!steady_direct_response(2, k, m, result.omegas[l], 2.0,
                                        0.001, force, u_re, u_im)) {
                DYN_REQUIRE(0, "桁架直接复系数求解失败");
            }
            DYN_CHECK(steady_close(result.displacements_real[base + 6],
                               u_re[0], 1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_imag[base + 6],
                                   u_im[0], 1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_real[base + 12],
                                   u_re[1], 1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_imag[base + 12],
                                   u_im[1], 1.0e-5, 1.0e-8),
                  "桁架链多模态叠加应与直接复频响方程解一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        CcxModel parsed;
        CcxAnalysisSpec parsed_spec;
        CcxError parse_error;
        int node_count;
        int free_count = 0;
        int *map = NULL;
        double *k_full = NULL;
        double *m_full = NULL;
        double *force = NULL;
        double *u_re = NULL;
        double *u_im = NULL;
        size_t i;
        int e;
        int a;
        int b;
        ccx_int l;

        ccx_error_init(&parse_error);
        ccx_model_init(&parsed);
        ccx_analysis_spec_init(&parsed_spec);
        status = parse_dyn_case("steady_beam_parse.inp", beam_base, &parsed,
                                &parsed_spec, &parse_error);
        DYN_REQUIRE(status == CCX_OK, parse_error.message);
        status = run_steady_case("steady_beam.inp", beam_base, &model, &spec,
                                 &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        node_count = (int)parsed.node_count;
        map = (int *)malloc((size_t)node_count * 6 * sizeof(*map));
        DYN_REQUIRE(map != NULL, "分配梁自由度映射失败");
        for (i = 0; i < (size_t)node_count * 6; ++i) {
            map[i] = -1;
        }
        {
            unsigned char fixed[6 * 32] = {0};

            for (i = 0; i < (size_t)parsed.constraint_count; ++i) {
                ccx_int node = parsed.constraints[i].node_index;
                for (a = 0; a < 6; ++a) {
                    if ((parsed.constraints[i].dof_mask &
                         (1U << (unsigned int)a)) != 0) {
                        fixed[(size_t)node * 6 + (size_t)a] = 1;
                    }
                }
            }
            for (i = 0; i < (size_t)node_count * 6; ++i) {
                if (!fixed[i]) {
                    map[i] = free_count++;
                }
            }
        }
        DYN_REQUIRE(free_count == 12, "两单元 B31 悬臂梁应有 12 个自由自由度");
        k_full = (double *)calloc((size_t)free_count * (size_t)free_count,
                                  sizeof(*k_full));
        m_full = (double *)calloc((size_t)free_count * (size_t)free_count,
                                  sizeof(*m_full));
        force = (double *)calloc((size_t)free_count, sizeof(*force));
        u_re = (double *)calloc((size_t)free_count, sizeof(*u_re));
        u_im = (double *)calloc((size_t)free_count, sizeof(*u_im));
        DYN_REQUIRE(k_full != NULL && m_full != NULL && force != NULL &&
                    u_re != NULL && u_im != NULL,
                "分配梁直接求解数组失败");
        for (e = 0; e < (int)parsed.element_count; ++e) {
            const CcxElement *element = &parsed.elements[e];
            const CcxSection *section =
                &parsed.sections[element->section_index];
            const CcxMaterial *material =
                &parsed.materials[section->material_index];
            double coords[2][3];
            double local_k[144];
            double local_m[144];
            CcxBeamGeometry geometry;

            for (a = 0; a < 2; ++a) {
                ccx_int ni = element->node_index[a];
                coords[a][0] = parsed.nodes[ni].xyz[0];
                coords[a][1] = parsed.nodes[ni].xyz[1];
                coords[a][2] = parsed.nodes[ni].xyz[2];
            }
            status = ccx_beam_geometry(CCX_ELEMENT_B31,
                                       (const double (*)[3])coords, 2,
                                       section->beam_axis, &geometry,
                                       &parse_error);
            DYN_REQUIRE(status == CCX_OK, parse_error.message);
            status = ccx_beam_stiffness(CCX_ELEMENT_B31, &geometry, section,
                                        material, local_k, &parse_error);
            DYN_REQUIRE(status == CCX_OK, parse_error.message);
            status = ccx_beam_mass(CCX_ELEMENT_B31, &geometry, section,
                                   material, local_m, &parse_error);
            DYN_REQUIRE(status == CCX_OK, parse_error.message);
            for (a = 0; a < 12; ++a) {
                int global_a =
                    (int)element->node_index[a / 6] * 6 + (a % 6);
                int ma = map[global_a];

                if (ma < 0) {
                    continue;
                }
                for (b = 0; b < 12; ++b) {
                    int global_b =
                        (int)element->node_index[b / 6] * 6 + (b % 6);
                    int mb = map[global_b];

                    if (mb < 0) {
                        continue;
                    }
                    k_full[(size_t)ma * (size_t)free_count + (size_t)mb] +=
                        local_k[(size_t)a * 12 + (size_t)b];
                    m_full[(size_t)ma * (size_t)free_count + (size_t)mb] +=
                        local_m[(size_t)a * 12 + (size_t)b];
                }
            }
        }
        for (i = 0; i < (size_t)parsed.load_count; ++i) {
            int global_dof =
                (int)parsed.loads[i].node_index * 6 +
                (parsed.loads[i].dof - 1);
            int index = map[global_dof];

            if (index >= 0) {
                force[index] += parsed.loads[i].value;
            }
        }
        DYN_REQUIRE(result.mode_count == 12,
                "十二自由度悬臂梁稳态频响应使用全部模态");
        l = 0;
        DYN_REQUIRE(steady_direct_response(free_count, k_full, m_full,
                                       result.omegas[l], 2.0, 0.001, force,
                                       u_re, u_im),
                "梁直接复系数求解失败");
        for (i = 0; i < (size_t)node_count * 6; ++i) {
            int index = map[i];

            if (index < 0) {
                continue;
            }
            DYN_CHECK(steady_close(result.displacements_real[i],
                               u_re[index], 1.0e-4, 1.0e-7) &&
                      steady_close(result.displacements_imag[i],
                                   u_im[index], 1.0e-4, 1.0e-7),
                  "B31 梁多模态叠加应与直接复频响方程解一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
        status = run_steady_case("steady_beam_struct.inp", beam_struct_input,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 12,
                    "结构阻尼十二自由度悬臂梁稳态频响应使用全部模态");
        l = 0;
        DYN_REQUIRE(steady_direct_response_structural(
                        free_count, k_full, m_full, result.omegas[l], 2.0,
                        0.001, 0.03, force, u_re, u_im),
                    "梁结构阻尼直接复系数求解失败");
        for (i = 0; i < (size_t)node_count * 6; ++i) {
            int index = map[i];

            if (index < 0) {
                continue;
            }
            DYN_CHECK(steady_close(result.displacements_real[i],
                                   u_re[index], 1.0e-4, 1.0e-7) &&
                      steady_close(result.displacements_imag[i],
                                   u_im[index], 1.0e-4, 1.0e-7),
                      "B31 梁多模态结构阻尼应与直接复频响方程解一致");
        }
        free(u_im);
        free(u_re);
        free(force);
        free(m_full);
        free(k_full);
        free(map);
        ccx_analysis_spec_free(&parsed_spec);
        ccx_model_free(&parsed);
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 约束下的载荷投影：节点 2 自由度 1 依赖节点 1 自由度 1，
 * 总质量 5、刚度 100，集中力加在依赖节点上应得到等价单自由度稳态响应。
 */
void test_steady_state_equation_projection(void)
{
    static const char *const equation_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,2\n"
        "*SPRING,ELSET=ES\n1\n100.\n"
        "*MASS,ELSET=EM1\n2.\n"
        "*MASS,ELSET=EM2\n3.\n"
        "*BOUNDARY\n1,2,3\n2,2,3\n"
        "*EQUATION\n2\n2,1,1.,1,1,-1.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double omega = 2.0 * 3.14159265358979323846;
    double real_denom = 100.0 - 5.0 * omega * omega;
    double imag_denom = (2.0 * 5.0 + 0.001 * 100.0) * omega;
    double denom = real_denom * real_denom + imag_denom * imag_denom;
    double u_real = real_denom / denom;
    double u_imag = -imag_denom / denom;
    int status;

    status = run_steady_case("steady_equation.inp", equation_input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.mode_count == 1 &&
              steady_close(result.displacements_real[0], u_real, 1.0e-6,
                           1.0e-8) &&
              steady_close(result.displacements_imag[0], u_imag, 1.0e-6,
                           1.0e-8) &&
              steady_close(result.displacements_real[6], u_real, 1.0e-6,
                           1.0e-8) &&
              steady_close(result.displacements_imag[6], u_imag, 1.0e-6,
                           1.0e-8),
          "方程约束下依赖节点载荷投影应得到等价单自由度响应");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响输出文件：多频率点 DAT 模态参与坐标与实部/虚部块、
 * U/ROT/RF/S/E 块数量与数值、STA/CVG 表头和 FRD 结束标记。
 */
void test_steady_state_output(void)
{
    static const char *const truss_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n2.,4.,3,1.\n"
        "*CLOAD\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*NODE PRINT,NSET=NALL\nU,ROT,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char sta_path[1100];
    char cvg_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double real_values[3];
    double imag_values[3];
    int status;

    status = run_steady_case("steady_output.inp", truss_input, &model, &spec,
                             &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 3,
            "输出测试应产生三个频率点");
    snprintf(base, sizeof(base), "%s/steady_output", g_dyn_workdir);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    snprintf(sta_path, sizeof(sta_path), "%s.sta", base);
    snprintf(cvg_path, sizeof(cvg_path), "%s.cvg", base);
    DYN_CHECK(file_contains(dat_path, "E I G E N V A L U E   O U T P U T") &&
              file_contains(dat_path, "S T E P       2") &&
              file_contains(dat_path,
                            "P A R T I C I P A T I O N   F A C T O R S") &&
              count_lines_with(dat_path,
                               "P A R T I C I P A T I O N   F A C T O R S") ==
                  4,
          "稳态频响 DAT 应含特征值表、模态质量表、STEP 2 和每个频率点的"
          "参与坐标表");
    DYN_CHECK(count_lines_with(dat_path, "displacements (vx,vy,vz)") == 6 &&
              count_lines_with(dat_path, "rotations (rotx,roty,rotz)") == 6 &&
              count_lines_with(dat_path, "forces (fx,fy,fz)") == 6 &&
              count_lines_with(dat_path, "stresses (elem") == 6 &&
              count_lines_with(dat_path, "strains (elem") == 6,
          "每个频率点应写出实部和虚部 U/ROT/RF/S/E 块");
    DYN_CHECK(file_contains(frd_path, " 9999") &&
              file_contains(sta_path, "SUMMARY OF JOB INFORMATION") &&
              file_contains(cvg_path,
                            "SUMMARY OF C0NVERGENCE INFORMATION"),
          "稳态频响应写出 FRD 网格结束标记以及 STA/CVG 摘要");
    DYN_REQUIRE(steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)", 1,
                                    2, real_values) &&
                steady_read_nodal_block(dat_path, "displacements (vx,vy,vz)",
                                        2, 2, imag_values),
            "读取稳态频响首频率点实部/虚部位移块失败");
    DYN_CHECK(steady_close(real_values[0], result.displacements_real[6],
                       1.0e-5, 1.0e-9) &&
              steady_close(imag_values[0], result.displacements_imag[6],
                           1.0e-5, 1.0e-9),
          "首频率点 DAT 实部/虚部位移应与结果数组一致");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查稳态频响分析错误边界：模态阻尼超过模态数、阻尼器单元、离心载荷、
 * 无阻尼共振奇异以及文件输出拒绝。
 */
void test_steady_state_analysis_errors(void)
{
    static const char *const damping_range =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*CLOAD\n1,1,1.\n"
        "*MODAL DAMPING\n2,0.02\n*END STEP\n";
    static const char *const dashpot_base =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n"
        "*DASHPOT,ELSET=ED\n1\n0.5\n"
        "*BOUNDARY\n1,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*CLOAD\n1,1,1.\n*END STEP\n";
    static const char *const centrif_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*DLOAD\nEALL,CENTRIF,1.,0.,0.,0.,0.,0.,1.\n"
        "*END STEP\n";
    static const char *const node_file_input =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*NODE FILE\nU\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;
    struct {
        const char *name;
        const char *body;
        const char *needle;
        int prepend;
    } cases[] = {
        {"steady_err_mode_range.inp", damping_range,
         "超过存储模态数量", 1},
        {"steady_err_dashpot.inp", dashpot_base, "阻尼器", 0},
        {"steady_err_centrif.inp", centrif_base, "离心", 0},
        {"steady_err_node_file.inp", node_file_input, "NODE FILE", 1}
    };
    int i;

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        if (cases[i].prepend) {
            DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_sdof_base,
                             cases[i].body) < (int)sizeof(text),
                    "构造稳态频响错误输入失败");
        } else {
            DYN_REQUIRE(snprintf(text, sizeof(text), "%s", cases[i].body) <
                        (int)sizeof(text),
                    "构造稳态频响错误输入失败");
        }
        status = run_steady_case(cases[i].name, text, &model, &spec, &result,
                                 &modes, &error);
        if (strcmp(cases[i].name, "steady_err_node_file.inp") == 0) {
            DYN_CHECK(status != CCX_OK && strstr(error.message, cases[i].needle),
                  "稳态频响应明确拒绝 *NODE FILE 输出");
        } else {
            DYN_CHECK(status != CCX_OK && strstr(error.message, cases[i].needle),
                  "稳态频响错误输入应明确报错");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 运行全部稳态谐响应新增测试。
 */
void test_steady_state_dynamics(void)
{
    test_steady_state_sdof_analytical();
    test_steady_state_multidof_direct();
    test_steady_state_equation_projection();
    test_steady_state_output();
    test_steady_state_analysis_errors();
    test_steady_state_structural_damping();
}
