#include "test_dynamics_common.h"
#include "beam.h"

/*
 * 单自由度弹簧-质量基础输入：SPRING1 接地刚度 1000、MASS 质量 1。
 */
static const char *const complex_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 单自由度频率存储分析步文本。
 */
static const char *const complex_sdof_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 双自由度弹簧-质量基础输入：k1=100、k2=150、k12=100，m1=1、m2=2。
 */
static const char *const complex_two_dof_base =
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
    "*BOUNDARY\n1,2,3\n2,2,3\n";

/*
 * 双自由度频率存储分析步文本，保存两阶模态。
 */
static const char *const complex_two_mode_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n";

/*
 * 求解稠密复数线性方程组 (A_re+iA_im)x=b_re+ib_im，部分主元高斯消元。
 * n：方程数；a_re、a_im、b_re、b_im：输入矩阵和右端（内部复制）；
 * x_re、x_im：输出复数解。返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int complex_dense_solve(int n, const double *a_re,
                               const double *a_im, const double *b_re,
                               const double *b_im, double *x_re,
                               double *x_im)
{
    size_t count = (size_t)n * (size_t)n;
    double *mr = (double *)malloc(count * sizeof(*mr));
    double *mi = (double *)malloc(count * sizeof(*mi));
    double *br = (double *)malloc((size_t)n * sizeof(*br));
    double *bi = (double *)malloc((size_t)n * sizeof(*bi));
    int col;
    int row;
    int j;
    int ok = 0;

    if (mr == NULL || mi == NULL || br == NULL || bi == NULL) {
        goto cleanup;
    }
    memcpy(mr, a_re, count * sizeof(*mr));
    memcpy(mi, a_im, count * sizeof(*mi));
    memcpy(br, b_re, (size_t)n * sizeof(*br));
    memcpy(bi, b_im, (size_t)n * sizeof(*bi));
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
                double tr = mr[(size_t)col * n + j];
                double ti = mi[(size_t)col * n + j];
                mr[(size_t)col * n + j] = mr[(size_t)pivot * n + j];
                mi[(size_t)col * n + j] = mi[(size_t)pivot * n + j];
                mr[(size_t)pivot * n + j] = tr;
                mi[(size_t)pivot * n + j] = ti;
            }
            {
                double tr = br[col];
                double ti = bi[col];
                br[col] = br[pivot];
                bi[col] = bi[pivot];
                br[pivot] = tr;
                bi[pivot] = ti;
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
 * 直接求解含物理阻尼矩阵 C、Rayleigh 阻尼与结构阻尼的复频响方程
 * ((1+i*eta)K - omega^2 M + i*omega*(C+alpha*M+beta*K))u=F_re+i*F_im。
 * n：自由度数；k、m、c：行主序 n×n 矩阵，c 可为 NULL；
 * omega：角频率；alpha、beta：Rayleigh 系数；eta：结构阻尼；
 * f_re、f_im：复载荷实部/虚部；u_re、u_im：输出复位移。
 * 返回值：成功返回 1，奇异或内存不足返回 0。
 */
static int complex_direct_response(int n, const double *k, const double *m,
                                   const double *c, double omega,
                                   double alpha, double beta, double eta,
                                   const double *f_re, const double *f_im,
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
            size_t index = (size_t)i * n + j;
            ar[index] = k[index] - omega2 * m[index];
            ai[index] = eta * k[index] +
                        omega * ((c != NULL ? c[index] : 0.0) +
                                 alpha * m[index] + beta * k[index]);
        }
    }
    ok = complex_dense_solve(n, ar, ai, f_re, f_im, u_re, u_im);
    free(ai);
    free(ar);
    return ok;
}

/*
 * 读取 DAT 文件中第 frequency_occurrence 个频率点的参与坐标表中指定模态行。
 * path：DAT 路径；frequency_occurrence：从 1 开始；mode_number：模态号；
 * values：输出实部与虚部。返回值：成功返回 1，否则返回 0。
 */
static int complex_read_participation(const char *path,
                                      int frequency_occurrence,
                                      int mode_number, double values[2])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int seen = 0;
    int in_table = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, "P A R T I C I P A T I O N   F A C T O R S   "
                         "F O R   F R E Q U E N C Y") != NULL) {
            ++seen;
            in_table = (seen == frequency_occurrence);
            continue;
        }
        if (!in_table) {
            continue;
        }
        if (strstr(line, " for set ") != NULL ||
            strstr(line, " S T E P") != NULL) {
            in_table = 0;
            continue;
        }
        {
            long long mode;
            double frequency;
            double real_part;
            double imag_part;

            if (sscanf(line, "%lld %lf %lf %lf", &mode, &frequency,
                       &real_part, &imag_part) == 4 &&
                mode == (long long)mode_number) {
                values[0] = real_part;
                values[1] = imag_part;
                found = 1;
            }
        }
    }
    fclose(file);
    return found;
}

/*
 * 读取 DAT 文件中指定单元打印块第 occurrence 次出现时指定单元/积分点行。
 * path：DAT 路径；needle：块标题片段（"stresses (elem" 或 "strains (elem"）；
 * occurrence：从 1 开始；element_id：单元号；point：积分点号从 1 开始；
 * values：输出六分量。返回值：成功返回 1，否则返回 0。
 */
static int complex_read_element_occurrence(const char *path,
                                            const char *needle,
                                            int occurrence,
                                            int element_id, int point,
                                            double values[6])
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int seen = 0;
    int current = 0;
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            ++seen;
            in_block = (seen == occurrence);
            current = 0;
            continue;
        }
        if (!in_block) {
            continue;
        }
        if (strstr(line, " for set ") != NULL ||
            strstr(line, " S T E P") != NULL ||
            strstr(line, "stresses (elem") != NULL ||
            strstr(line, "strains (elem") != NULL) {
            in_block = 0;
            continue;
        }
        {
            long long element;
            int pnt;
            double data[6];

            if (sscanf(line, "%lld %d %lf %lf %lf %lf %lf %lf", &element,
                       &pnt, &data[0], &data[1], &data[2], &data[3],
                       &data[4], &data[5]) == 8 &&
                element == (long long)element_id && pnt == point) {
                int c;

                for (c = 0; c < 6; ++c) {
                    values[c] = data[c];
                }
                current = 1;
                found = 1;
            }
        }
    }
    fclose(file);
    (void)current;
    return found;
}

/*
 * 为单 B31 单元悬臂模型装配固定根节点后的自由方程刚度/质量矩阵。
 * model：已解析模型；k、m：输出 6x6 行主序矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int complex_beam_matrices(const CcxModel *model, double *k,
                                 double *m, CcxError *error)
{
    const CcxElement *element = &model->elements[0];
    const CcxSection *section = &model->sections[element->section_index];
    const CcxMaterial *material = &model->materials[section->material_index];
    double coords[2][3];
    double local_k[144];
    double local_m[144];
    CcxBeamGeometry geometry;
    int a;
    int b;
    int status;

    for (a = 0; a < 2; ++a) {
        const CcxNode *node = &model->nodes[element->node_index[a]];

        coords[a][0] = node->xyz[0];
        coords[a][1] = node->xyz[1];
        coords[a][2] = node->xyz[2];
    }
    status = ccx_beam_geometry(CCX_ELEMENT_B31, (const double (*)[3])coords,
                               2, section->beam_axis, &geometry, error);
    if (status == CCX_OK) {
        status = ccx_beam_stiffness(CCX_ELEMENT_B31, &geometry, section,
                                    material, local_k, error);
    }
    if (status == CCX_OK) {
        status = ccx_beam_mass(CCX_ELEMENT_B31, &geometry, section, material,
                               local_m, error);
    }
    if (status != CCX_OK) {
        return status;
    }
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            k[(size_t)a * 6 + (size_t)b] =
                local_k[(size_t)(a + 6) * 12 + (size_t)(b + 6)];
            m[(size_t)a * 6 + (size_t)b] =
                local_m[(size_t)(a + 6) * 12 + (size_t)(b + 6)];
        }
    }
    return CCX_OK;
}

/*
 * 检查单自由度复载荷解析响应：仅虚部载荷、实部+虚部组合、复反力、
 * 幅值/相位、频率振幅缩放、显式 LOAD CASE=1 与默认一致、直接模态阻尼
 * 以及无阻尼共振奇异。
 */
void test_steady_complex_load_sdof(void)
{
    const double pi = 3.14159265358979323846;
    double lambda = 1000.0;
    double omega_mode = sqrt(lambda);
    double freq_mode = omega_mode / (2.0 * pi);
    double omega = 2.0 * pi * 10.0;
    double x = lambda - omega * omega;
    double alpha = 2.0;
    double beta = 0.001;
    double y = (alpha + beta * lambda) * omega;
    double denom = x * x + y * y;
    char text[4096];
    char text2[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;
    double f_re;
    double f_im;
    double u_re;
    double u_im;

    {
        f_re = 0.0;
        f_im = 2.0;
        u_re = (f_re * x + f_im * y) / denom;
        u_im = (f_im * x - f_re * y) / denom;
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "10.,10.\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, f_im,
                             alpha, beta) < (int)sizeof(text),
                    "构造仅虚部载荷单自由度输入失败");
        status = run_steady_case("steady_complex_sdof_imag.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_re, 1.0e-9,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im,
                                   1.0e-9, 1.0e-9) &&
                      steady_close(result.reactions_real[0],
                                   lambda * u_re - f_re, 1.0e-8, 1.0e-8) &&
                      steady_close(result.reactions_imag[0],
                                   lambda * u_im - f_im, 1.0e-8, 1.0e-8),
                  "仅虚部载荷复响应和复反力应与解析公式一致");
        DYN_CHECK(fabs(result.displacements_real[1]) < 1.0e-15 &&
                      fabs(result.displacements_imag[1]) < 1.0e-15,
                  "固定自由度位移应为零");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        f_re = 1.5;
        f_im = 2.0;
        u_re = (f_re * x + f_im * y) / denom;
        u_im = (f_im * x - f_re * y) / denom;
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, f_re,
                             f_im, alpha, beta) < (int)sizeof(text),
                    "构造实部+虚部载荷单自由度输入失败");
        status = run_steady_case("steady_complex_sdof_both.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_re, 1.0e-9,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im,
                                   1.0e-9, 1.0e-9) &&
                      steady_close(result.modal_factor_real[0], u_re,
                                   1.0e-9, 1.0e-9) &&
                      steady_close(result.modal_factor_imag[0], u_im,
                                   1.0e-9, 1.0e-9) &&
                      steady_close(result.reactions_real[0],
                                   lambda * u_re - f_re, 1.0e-8, 1.0e-8) &&
                      steady_close(result.reactions_imag[0],
                                   lambda * u_im - f_im, 1.0e-8, 1.0e-8),
                  "实部+虚部载荷复响应、模态坐标与复反力应与解析解一致");
        {
            double amplitude = hypot(u_re, u_im);
            double expected_amplitude =
                hypot(f_re, f_im) / hypot(x, y);
            double angle_actual = atan2(u_im, u_re);
            double angle_expected =
                atan2(f_im, f_re) - atan2(y, x);
            double delta = angle_actual - angle_expected;

            DYN_CHECK(steady_close(amplitude, expected_amplitude, 1.0e-9,
                                   1.0e-9) &&
                          fabs(sin(delta)) < 1.0e-8 &&
                          cos(delta) > 0.0,
                      "复载荷响应的幅值和相位关系应与解析式一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double factor = 1.5;

        f_re = 1.0 * factor;
        f_im = 2.0 * factor;
        u_re = (f_re * x + f_im * y) / denom;
        u_im = (f_im * x - f_re * y) / denom;
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s*AMPLITUDE,NAME=A1\n0.,1.,20.,2.\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD,AMPLITUDE=A1\n1,1,1.\n"
                             "*CLOAD,AMPLITUDE=A1,LOAD CASE=2\n"
                             "1,1,2.\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, alpha,
                             beta) < (int)sizeof(text),
                    "构造复载荷频率振幅输入失败");
        status = run_steady_case("steady_complex_sdof_amplitude.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_re, 1.0e-9,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im,
                                   1.0e-9, 1.0e-9),
                  "*AMPLITUDE 应按频率缩放实部与虚部载荷");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        f_re = 1.5;
        u_re = f_re * x / denom;
        u_im = -f_re * y / denom;
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "10.,10.\n*CLOAD\n1,1,%.15g\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, f_re,
                             alpha, beta) < (int)sizeof(text),
                    "构造缺省实部载荷输入失败");
        DYN_REQUIRE(snprintf(text2, sizeof(text2),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "10.,10.\n*CLOAD,LOAD CASE=1\n1,1,%.15g\n"
                             "*MODAL DAMPING,RAYLEIGH\n,,%.15g,%.15g\n"
                             "*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, f_re,
                             alpha, beta) < (int)sizeof(text2),
                    "构造显式实部载荷输入失败");
        status = run_steady_case("steady_complex_sdof_default.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_re, 1.0e-9,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im,
                                   1.0e-9, 1.0e-9),
                  "缺省实部载荷应保持既有复响应");
        {
            double real_default = result.displacements_real[0];
            double imag_default = result.displacements_imag[0];

            free_steady_case(&model, &spec, &result, &modes);
            status = run_steady_case("steady_complex_sdof_case1.inp", text2,
                                     &model, &spec, &result, &modes,
                                     &error);
            DYN_REQUIRE(status == CCX_OK, error.message);
            DYN_CHECK(steady_close(result.displacements_real[0],
                                   real_default, 1.0e-12, 1.0e-12) &&
                          steady_close(result.displacements_imag[0],
                                       imag_default, 1.0e-12, 1.0e-12),
                      "显式 LOAD CASE=1 应与缺省实部结果一致");
            free_steady_case(&model, &spec, &result, &modes);
        }
    }

    {
        double zeta = 0.02;
        double y_direct = 2.0 * zeta * omega_mode * omega;
        double denom_direct = x * x + y_direct * y_direct;

        f_re = 1.5;
        f_im = 2.0;
        u_re = (f_re * x + f_im * y_direct) / denom_direct;
        u_im = (f_im * x - f_re * y_direct) / denom_direct;
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "10.,10.\n*CLOAD\n1,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n"
                             "*MODAL DAMPING\n1,%.15g\n*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, f_re,
                             f_im, zeta) < (int)sizeof(text),
                    "构造直接模态阻尼复载荷输入失败");
        status = run_steady_case("steady_complex_sdof_directdamp.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0], u_re, 1.0e-9,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im,
                                   1.0e-9, 1.0e-9),
                  "直接模态阻尼复载荷响应应与解析公式一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "%.15g,%.15g\n*CLOAD,LOAD CASE=2\n"
                             "1,1,1.\n*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, freq_mode,
                             freq_mode) < (int)sizeof(text),
                "构造仅虚部载荷无阻尼共振输入失败");
        status = run_steady_case("steady_complex_sdof_resonance_imag.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
                  "仅虚部载荷在无阻尼共振频率处仍应报奇异");
        free_steady_case(&model, &spec, &result, &modes);

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                             "%.15g,%.15g\n*CLOAD\n1,1,1.\n"
                             "*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n",
                             complex_sdof_base, complex_sdof_freq, freq_mode,
                             freq_mode) < (int)sizeof(text),
                "构造实部+虚部载荷无阻尼共振输入失败");
        status = run_steady_case("steady_complex_sdof_resonance_both.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_CHECK(status != CCX_OK && strstr(error.message, "奇异") != NULL,
                  "实部与虚部载荷共存时无阻尼共振仍应报奇异");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查结构阻尼/Rayleigh/模态阻尼/阻尼器矩阵路径下复载荷与直接复数线性
 * 方程一致，包括 DASHPOT2 产生的非对角模态阻尼矩阵情形。
 */
void test_steady_complex_load_matrix_paths(void)
{
    static const char *const dashpot_sdof =
        "*ELEMENT,TYPE=DASHPOT1,ELSET=ED\n3,1\n"
        "*DASHPOT,ELSET=ED\n1\n3.\n";
    static const char *const two_dof_dashpot2 =
        "*ELEMENT,TYPE=DASHPOT2,ELSET=ED\n6,1,2\n"
        "*DASHPOT,ELSET=ED\n1,1\n3.\n";
    const double pi = 3.14159265358979323846;
    double lambda = 1000.0;
    double omega_mode = sqrt(lambda);
    double omega = 2.0 * pi * 10.0;
    double f_re_sdof[1] = {1.5};
    double f_im_sdof[1] = {2.0};
    double k_sdof[1] = {1000.0};
    double m_sdof[1] = {1.0};
    double c_sdof[1] = {3.0};
    double u_re[2];
    double u_im[2];
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    {
        double alpha = 2.0;
        double beta = 0.001;
        double eta = 0.03;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,ALPHA=%.15g,BETA=%.15g,"
                             "STRUCTURAL=%.15g\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n*END STEP\n",
                             complex_sdof_base, dashpot_sdof, alpha, beta,
                             eta, complex_sdof_freq, f_re_sdof[0],
                             f_im_sdof[0]) < (int)sizeof(text),
                "构造阻尼器矩阵路径复载荷输入失败");
        status = run_steady_case("steady_complex_dashpot_matrix.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(complex_direct_response(
                        1, k_sdof, m_sdof, c_sdof, omega, alpha, beta, eta,
                        f_re_sdof, f_im_sdof, u_re, u_im),
                    "单自由度阻尼器复系数方程求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0],
                               1.0e-8, 1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-8, 1.0e-9) &&
                      steady_close(result.reactions_real[0],
                                   lambda * u_re[0] - f_re_sdof[0], 1.0e-8,
                                   1.0e-8) &&
                      steady_close(result.reactions_imag[0],
                                   lambda * u_im[0] - f_im_sdof[0], 1.0e-8,
                                   1.0e-8),
                  "阻尼器矩阵路径复载荷响应应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double alpha = 2.0;
        double beta = 0.001;
        double eta = 0.03;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s*DAMPING,ALPHA=%.15g,BETA=%.15g,"
                             "STRUCTURAL=%.15g\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n*END STEP\n",
                             complex_sdof_base, alpha, beta, eta,
                             complex_sdof_freq, f_re_sdof[0],
                             f_im_sdof[0]) < (int)sizeof(text),
                "构造结构阻尼标量路径复载荷输入失败");
        status = run_steady_case("steady_complex_structural_scalar.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(complex_direct_response(
                        1, k_sdof, m_sdof, NULL, omega, alpha, beta, eta,
                        f_re_sdof, f_im_sdof, u_re, u_im),
                    "单自由度结构阻尼复系数方程求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0],
                               1.0e-8, 1.0e-9) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-8, 1.0e-9),
                  "结构阻尼标量路径复载荷响应应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double zeta = 0.02;
        double f_re = 1.5;
        double f_im = 2.0;
        double x = lambda - omega * omega;
        double y = (2.0 * zeta * omega_mode + 3.0) * omega;
        double denom = x * x + y * y;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
                             "*CLOAD\n1,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n"
                             "*MODAL DAMPING\n1,%.15g\n*END STEP\n",
                             complex_sdof_base, dashpot_sdof,
                             complex_sdof_freq, f_re, f_im, zeta) <
                    (int)sizeof(text),
                "构造直接模态阻尼与阻尼器复载荷输入失败");
        status = run_steady_case("steady_complex_modal_dashpot.inp", text,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(steady_close(result.displacements_real[0],
                               (f_re * x + f_im * y) / denom, 1.0e-8,
                               1.0e-9) &&
                      steady_close(result.displacements_imag[0],
                                   (f_im * x - f_re * y) / denom, 1.0e-8,
                                   1.0e-9),
                  "*MODAL DAMPING 直接阻尼与阻尼器叠加复载荷响应应正确");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double k[4] = {200.0, -100.0, -100.0, 250.0};
        double m[4] = {1.0, 0.0, 0.0, 2.0};
        double c[4] = {3.0, -3.0, -3.0, 3.0};
        double f_re[2] = {1.0, 0.5};
        double f_im[2] = {-0.3, 0.8};
        double omega_case = 2.0 * pi * 1.3;
        double alpha = 0.1;
        double beta = 0.002;
        double eta = 0.01;

        DYN_REQUIRE(snprintf(text, sizeof(text),
                             "%s%s*DAMPING,ALPHA=%.15g,BETA=%.15g,"
                             "STRUCTURAL=%.15g\n%s"
                             "*STEP\n*STEADY STATE DYNAMICS\n1.3,1.3\n"
                             "*CLOAD\n1,1,%.15g\n2,1,%.15g\n"
                             "*CLOAD,LOAD CASE=2\n1,1,%.15g\n"
                             "2,1,%.15g\n*END STEP\n",
                             complex_two_dof_base, two_dof_dashpot2, alpha,
                             beta, eta, complex_two_mode_freq, f_re[0],
                             f_re[1], f_im[0], f_im[1]) < (int)sizeof(text),
                "构造双自由度非对角阻尼器复载荷输入失败");
        status = run_steady_case("steady_complex_dashpot2_two_dof.inp",
                                 text, &model, &spec, &result, &modes,
                                 &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 1,
                    "双自由度复载荷稳态应保存两阶模态和一个频率点");
        DYN_REQUIRE(complex_direct_response(
                        2, k, m, c, omega_case, alpha, beta, eta, f_re,
                        f_im, u_re, u_im),
                    "双自由度非对角阻尼器复系数方程求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0],
                               1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_real[6], u_re[1],
                                   1.0e-6, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[1],
                                   1.0e-6, 1.0e-8),
                  "非对角 C_modal 阻尼器矩阵路径应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查多自由度弹簧-质量、桁架链和单 B31 梁在复载荷下与直接复系数
 * 方程 A(omega) q = f_re + i f_im 一致。
 */
void test_steady_complex_load_multidof(void)
{
    static const char *const two_dof_step =
        "*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.03\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.5,1.5\n"
        "*CLOAD\n1,1,1.\n2,1,0.5\n"
        "*CLOAD,LOAD CASE=2\n1,1,-0.25\n2,1,0.75\n"
        "*END STEP\n";
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n";
    static const char *const truss_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n2\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,3.,3,1.\n"
        "*CLOAD\n3,1,1.\n"
        "*CLOAD,LOAD CASE=2\n2,1,-0.5\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    static const char *const beam_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*DAMPING,ALPHA=2.,BETA=0.001,STRUCTURAL=0.03\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n6\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n5.,5.\n"
        "*CLOAD\n2,2,2.\n"
        "*CLOAD,LOAD CASE=2\n2,1,-1.5\n2,3,0.8\n"
        "*END STEP\n";
    const double pi = 3.14159265358979323846;
    double k2[4] = {200.0, -100.0, -100.0, 250.0};
    double m2[4] = {1.0, 0.0, 0.0, 2.0};
    double f_re2[2] = {1.0 + 0.0, 0.5};
    double f_im2[2] = {-0.25, 0.75};
    double omega2 = 2.0 * pi * 1.5;
    double u_re[2];
    double u_im[2];
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    {
        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s",
                             complex_two_dof_base, two_dof_step) <
                        (int)sizeof(text),
                "构造双自由度复载荷输入失败");
        status = run_steady_case("steady_complex_two_dof.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 &&
                        complex_direct_response(
                            2, k2, m2, NULL, omega2, 2.0, 0.001, 0.03,
                            f_re2, f_im2, u_re, u_im),
                    "双自由度复载荷直接复系数方程求解失败");
        DYN_CHECK(steady_close(result.displacements_real[0], u_re[0],
                               1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_imag[0], u_im[0],
                                   1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_real[6], u_re[1],
                                   1.0e-5, 1.0e-8) &&
                      steady_close(result.displacements_imag[6], u_im[1],
                                   1.0e-5, 1.0e-8),
                  "双自由度复载荷模态叠加应与直接复方程一致");
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double k[4] = {2000.0, -1000.0, -1000.0, 1000.0};
        double m[4] = {4.0 / 6.0, 1.0 / 6.0, 1.0 / 6.0, 2.0 / 6.0};
        double f_re[2] = {0.0, 1.0};
        double f_im[2] = {-0.5, 0.0};
        ccx_int l;

        DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", truss_base,
                             truss_step) < (int)sizeof(text),
                "构造桁架复载荷输入失败");
        status = run_steady_case("steady_complex_truss.inp", text, &model,
                                 &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 2 && result.frequency_count == 3,
                    "桁架复载荷应返回两阶模态和三个频率点");
        for (l = 0; l < result.frequency_count; ++l) {
            size_t offset = (size_t)l * 6 * (size_t)model.node_count;

            DYN_REQUIRE(complex_direct_response(
                            2, k, m, NULL, result.omegas[l], 2.0, 0.001,
                            0.0, f_re, f_im, u_re, u_im),
                        "桁架复系数方程求解失败");
            DYN_CHECK(steady_close(result.displacements_real[offset + 6],
                                   u_re[0], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_imag[offset + 6],
                                       u_im[0], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_real[offset + 12],
                                       u_re[1], 1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_imag[offset + 12],
                                       u_im[1], 1.0e-5, 1.0e-8),
                      "桁架复载荷各频率点应与直接复方程一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }

    {
        double k[36];
        double m[36];
        double f_re[6] = {0.0, 2.0, 0.0, 0.0, 0.0, 0.0};
        double f_im[6] = {-1.5, 0.0, 0.8, 0.0, 0.0, 0.0};
        double ur[6];
        double ui[6];
        double omega_beam = 2.0 * pi * 5.0;
        int a;

        status = run_steady_case("steady_complex_beam.inp", beam_input,
                                 &model, &spec, &result, &modes, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.mode_count == 6 && result.frequency_count == 1,
                    "单 B31 悬臂梁复载荷应返回六个模态和一个频率点");
        status = complex_beam_matrices(&model, k, m, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(complex_direct_response(
                        6, k, m, NULL, omega_beam, 2.0, 0.001, 0.03, f_re,
                        f_im, ur, ui),
                    "单 B31 梁复系数方程求解失败");
        for (a = 0; a < 6; ++a) {
            DYN_CHECK(steady_close(result.displacements_real[6 + a], ur[a],
                                   1.0e-5, 1.0e-8) &&
                          steady_close(result.displacements_imag[6 + a],
                                       ui[a], 1.0e-5, 1.0e-8),
                      "B31 梁复载荷模态叠加应与直接复方程一致");
        }
        free_steady_case(&model, &spec, &result, &modes);
    }
}

/*
 * 检查 *EQUATION 依赖自由度上的虚部载荷投影：节点 2 自由度 1 依赖节点 1，
 * 总质量 5、刚度 100，节点 1 实部载荷 0.5 与依赖节点虚部载荷 1.0 应给出
 * 单自由度复频响解析解且两节点位移相等。
 */
void test_steady_complex_load_equation_projection(void)
{
    static const char *const input =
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
        "*CLOAD\n1,1,0.5\n"
        "*CLOAD,LOAD CASE=2\n2,1,1.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*END STEP\n";
    double pi = 3.14159265358979323846;
    double omega = 2.0 * pi;
    double x = 100.0 - 5.0 * omega * omega;
    double y = (2.0 * 5.0 + 0.001 * 100.0) * omega;
    double denom = x * x + y * y;
    double u_real = (0.5 * x + 1.0 * y) / denom;
    double u_imag = (1.0 * x - 0.5 * y) / denom;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    status = run_steady_case("steady_complex_equation.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.mode_count == 1 &&
                  steady_close(result.displacements_real[0], u_real,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_imag[0], u_imag,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_real[6], u_real,
                               1.0e-6, 1.0e-8) &&
                  steady_close(result.displacements_imag[6], u_imag,
                               1.0e-6, 1.0e-8),
              "*EQUATION 依赖节点虚部载荷投影应给出解析复频响且节点位移相等");
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查复载荷稳态频响输出：多 *NODE PRINT 块（N1 U 与 N2 U/RF）、*EL PRINT
 * S/E 实部/虚部块数量与数值、参与坐标表数值以及节点位移/反力块数值。
 */
void test_steady_complex_load_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*NSET,NSET=N1\n1\n"
        "*NSET,NSET=N2\n2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n1.,1.\n"
        "*CLOAD\n2,1,1.5\n"
        "*CLOAD,LOAD CASE=2\n2,1,-2.\n"
        "*MODAL DAMPING,RAYLEIGH\n,,2.,0.001\n"
        "*NODE PRINT,NSET=N1\nU\n"
        "*NODE PRINT,NSET=N2\nU,RF\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxEigenResult modes;
    CcxError error;
    double values[3];
    double factor[2];
    double stress[6];
    double strain[6];
    CcxStaticResult linear_result;
    int status;

    status = run_steady_case("steady_complex_output.inp", input, &model,
                             &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.frequency_count == 1 && result.mode_count == 1,
                "输出测试应产生一个频率点和一个模态");
    snprintf(base, sizeof(base), "%s/steady_complex_output", g_dyn_workdir);
    status = ccx_output_write_steady_state_results(&model, &spec, &result,
                                                   &modes, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    DYN_CHECK(spec.steady_node_print_count == 2 &&
                  strcmp(spec.steady_node_prints[0].nset, "N1") == 0 &&
                  spec.steady_node_prints[0].u == 1 &&
                  strcmp(spec.steady_node_prints[1].nset, "N2") == 0 &&
                  spec.steady_node_prints[1].u == 1 &&
                  spec.steady_node_prints[1].rf == 1,
              "两个 *NODE PRINT 块应保存 N1/U 与 N2/U,RF");
    DYN_CHECK(count_lines_with(dat_path,
                               "displacements (vx,vy,vz) for set N1") ==
                  2 &&
                  count_lines_with(dat_path,
                                   "displacements (vx,vy,vz) for set N2") ==
                      2 &&
                  count_lines_with(dat_path,
                                   "forces (fx,fy,fz) for set N2") == 2 &&
                  count_lines_with(dat_path, "strains (elem") == 2 &&
                  count_lines_with(dat_path, "stresses (elem") == 2 &&
                  count_lines_with(
                      dat_path,
                      "P A R T I C I P A T I O N   F A C T O R S   F O R   "
                      "F R E Q U E N C Y") == 1,
              "复载荷稳态输出应写出实部/虚部 U/RF/S/E 块和参与坐标表");
    DYN_REQUIRE(steady_read_nodal_block(
                    dat_path, "displacements (vx,vy,vz) for set N2", 1, 2,
                    values),
                "读取 N2 实部位移块失败");
    DYN_CHECK(steady_close(values[0], result.displacements_real[6],
                           1.0e-5, 1.0e-9),
              "实部 N2 位移块应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(
                    dat_path, "displacements (vx,vy,vz) for set N2", 2, 2,
                    values),
                "读取 N2 虚部位移块失败");
    DYN_CHECK(steady_close(values[0], result.displacements_imag[6],
                           1.0e-5, 1.0e-9),
              "虚部 N2 位移块应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(
                    dat_path, "forces (fx,fy,fz) for set N2", 1, 2, values),
                "读取 N2 实部反力块失败");
    DYN_CHECK(steady_close(values[0], result.reactions_real[6], 1.0e-5,
                           1.0e-8),
              "实部 N2 反力块应与结果数组一致");
    DYN_REQUIRE(steady_read_nodal_block(
                    dat_path, "forces (fx,fy,fz) for set N2", 2, 2, values),
                "读取 N2 虚部反力块失败");
    DYN_CHECK(steady_close(values[0], result.reactions_imag[6], 1.0e-5,
                           1.0e-8),
              "虚部 N2 反力块应与结果数组一致");
    DYN_REQUIRE(complex_read_participation(dat_path, 1, 1, factor),
                "读取参与坐标表失败");
    DYN_CHECK(steady_close(factor[0], result.modal_factor_real[0], 1.0e-5,
                           1.0e-9) &&
                  steady_close(factor[1], result.modal_factor_imag[0], 1.0e-5,
                               1.0e-9),
              "参与坐标表实部/虚部应与结果数组一致");

    ccx_static_result_init(&linear_result);
    status = ccx_analysis_evaluate_linear_results(
        &model, &spec, result.displacements_real, &linear_result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(complex_read_element_occurrence(
                    dat_path, "stresses (elem", 1, 1, 1, stress) &&
                complex_read_element_occurrence(
                    dat_path, "strains (elem", 1, 1, 1, strain),
                "读取实部应力/应变块失败");
    {
        size_t offset = (size_t)linear_result.element_ip_offset[0];
        int c;

        for (c = 0; c < 6; ++c) {
            DYN_CHECK(steady_close(
                          stress[c],
                          linear_result.element_stress[offset * 6 + (size_t)c],
                          1.0e-5, 1.0e-8) &&
                          steady_close(
                              strain[c],
                              linear_result.element_strain[offset * 6 +
                                                            (size_t)c],
                              1.0e-5, 1.0e-8),
                      "实部 DAT 应力/应变块应与线性结果一致");
        }
    }
    ccx_static_result_free(&linear_result);
    ccx_static_result_init(&linear_result);
    status = ccx_analysis_evaluate_linear_results(
        &model, &spec, result.displacements_imag, &linear_result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(complex_read_element_occurrence(
                    dat_path, "stresses (elem", 2, 1, 1, stress) &&
                complex_read_element_occurrence(
                    dat_path, "strains (elem", 2, 1, 1, strain),
                "读取虚部应力/应变块失败");
    {
        size_t offset = (size_t)linear_result.element_ip_offset[0];
        int c;

        for (c = 0; c < 6; ++c) {
            DYN_CHECK(steady_close(
                          stress[c],
                          linear_result.element_stress[offset * 6 + (size_t)c],
                          1.0e-5, 1.0e-8) &&
                          steady_close(
                              strain[c],
                              linear_result.element_strain[offset * 6 +
                                                            (size_t)c],
                              1.0e-5, 1.0e-8),
                      "虚部 DAT 应力/应变块应与线性结果一致");
        }
    }
    ccx_static_result_free(&linear_result);
    free_steady_case(&model, &spec, &result, &modes);
}

/*
 * 检查复载荷稳态频响错误边界：程序化构造的虚部载荷在静力/动力入口被
 * 分析校验拒绝，以及带 LOAD CASE=2 的离心载荷在稳态入口仍被拒绝。
 */
void test_steady_complex_load_errors(void)
{
    static const char *const steady_input =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n";
    static const char *const centrif_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const centrif_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*DLOAD,LOAD CASE=2\n"
        "EALL,CENTRIF,1.,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxSteadyStateResult result;
    CcxStaticResult static_result;
    CcxEigenResult modes;
    CcxError error;
    int status;

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s%s", complex_sdof_base,
                     complex_sdof_freq, steady_input) < (int)sizeof(text),
            "构造稳态虚部载荷错误边界输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_dyn_case("steady_complex_reject_base.inp", text, &model,
                            &spec, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(model.load_count == 1 &&
                    model.loads[0].load_case == 2,
                "解析后的模型应包含虚部载荷记录");
    spec.has_steady_state = 0;
    spec.previous_frequency_storage = 0;
    spec.frequency_storage = 0;
    spec.has_frequency = 0;
    spec.has_static = 1;
    ccx_static_result_init(&static_result);
    ccx_error_init(&error);
    status = ccx_analyze_static(&model, &spec, &static_result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "LOAD CASE=2") != NULL,
              "静力分析入口应明确拒绝模型中的虚部载荷");
    ccx_static_result_free(&static_result);
    spec.has_static = 0;
    spec.has_dynamic = 1;
    spec.dynamic_alpha = -0.05;
    spec.dynamic_initial_increment = 0.01;
    spec.dynamic_time_period = 0.1;
    spec.dynamic_min_increment = 1.0e-10;
    spec.dynamic_max_increment = 0.1;
    ccx_static_result_init(&static_result);
    ccx_error_init(&error);
    status = ccx_analyze_dynamic(&model, &spec, &static_result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "LOAD CASE=2") != NULL,
              "动力分析入口应明确拒绝模型中的虚部载荷");
    ccx_static_result_free(&static_result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(snprintf(text, sizeof(text), "%s%s", centrif_base,
                     centrif_step) < (int)sizeof(text),
            "构造稳态虚部离心载荷输入失败");
    status = run_steady_case("steady_complex_centrif.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "离心") != NULL,
              "稳态频响仍应拒绝带 LOAD CASE=2 的离心载荷");
    free_steady_case(&model, &spec, &result, &modes);

    DYN_REQUIRE(snprintf(text, sizeof(text),
                         "%s%s*STEP\n*STEADY STATE DYNAMICS\n"
                         "10.,10.\n*CLOAD,LOAD CASE=2\n1,1,1e999\n"
                         "*END STEP\n",
                         complex_sdof_base, complex_sdof_freq) <
                    (int)sizeof(text),
                "构造非有限虚部载荷输入失败");
    status = run_steady_case("steady_complex_nonfinite.inp", text, &model,
                             &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, "集中力值") != NULL,
              "虚部载荷非有限值应明确报错");
    free_steady_case(&model, &spec, &result, &modes);
}
