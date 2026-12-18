#include "test_structures_common.h"

/*
 * 计算对称矩阵特征值（循环 Jacobi 旋转，仅用于秩/正定性检查）：
 * matrix 为输入矩阵且不被修改；n 为阶数；eigenvalues 输出 n 个特征值。
 */
static void stage125_eigenvalues(const double *matrix, int n,
                                 double *eigenvalues)
{
    double *a = (double *)malloc((size_t)n * (size_t)n * sizeof(*a));
    int i, j, iter;

    if (a == NULL) {
        return;
    }
    memcpy(a, matrix, (size_t)n * (size_t)n * sizeof(*a));
    for (iter = 0; iter < 100 * n * n; ++iter) {
        double maximum = 0.0;
        int p = 0, q = 1;

        for (i = 0; i < n; ++i) {
            for (j = i + 1; j < n; ++j) {
                double value = fabs(a[i * n + j]);
                if (value > maximum) {
                    maximum = value;
                    p = i;
                    q = j;
                }
            }
        }
        if (maximum < 1.0e-14) {
            break;
        }
        {
            double app = a[p * n + p], aqq = a[q * n + q];
            double apq = a[p * n + q];
            double phi = 0.5 * atan2(2.0 * apq, aqq - app);
            double c = cos(phi), s = sin(phi);

            for (i = 0; i < n; ++i) {
                double aip = a[i * n + p], aiq = a[i * n + q];
                a[i * n + p] = c * aip - s * aiq;
                a[i * n + q] = s * aip + c * aiq;
            }
            for (j = 0; j < n; ++j) {
                double apj = a[p * n + j], aqj = a[q * n + j];
                a[p * n + j] = c * apj - s * aqj;
                a[q * n + j] = s * apj + c * aqj;
            }
        }
    }
    for (i = 0; i < n; ++i) {
        eigenvalues[i] = a[i * n + i];
    }
    free(a);
}

/*
 * 统计对称矩阵绝对值不超过 relative*最大绝对值特征值的特征值数：
 * matrix、n 为矩阵和阶数；relative 为相对阈值；返回小特征值数（分配失败 -1）。
 */
static int stage125_small_count(const double *matrix, int n, double relative)
{
    double *values = (double *)malloc((size_t)n * sizeof(*values));
    double scale = 0.0;
    int count = 0, i;

    if (values == NULL) {
        return -1;
    }
    stage125_eigenvalues(matrix, n, values);
    for (i = 0; i < n; ++i) {
        if (fabs(values[i]) > scale) {
            scale = fabs(values[i]);
        }
    }
    for (i = 0; i < n; ++i) {
        if (fabs(values[i]) <= relative * scale) {
            ++count;
        }
    }
    free(values);
    return count;
}

/*
 * 检查 S6 单层/复合壳刚度秩 30、质量矩阵满秩、刚体零能和膜/弯/剪/钻孔
 * 解析能量；无参数、无返回值，结果计入 structures 检查计数。
 */
static void stage125_s6_rank_and_patch(void)
{
    static const double coords[6][3] = {
        {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0.5, 0, 0}, {0.5, 0.5, 0}, {0, 0.5, 0}
    };
    static const double layer_t[2] = {0.05, 0.05};
    CcxMaterial material;
    const CcxMaterial *layers[2] = {&material, &material};
    CcxShellGeometry geometry, composite;
    CcxError error;
    double k[36 * 36], kc[36 * 36], m[36 * 36], u[36];
    double scale = 0.0, asymmetry = 0.0, energy = 0.0, expected, max_residual = 0.0;
    double g = 1000.0 / 2.5, d11 = 1000.0 / 0.9375, d12 = 0.25 * d11;
    int i, j, mode, status;

    ccx_error_init(&error);
    init_test_material(&material, 1000.0, 0.25);
    material.density = 2.0;
    material.density_defined = 1;
    status = ccx_shell_geometry_init(CCX_ELEMENT_S6, coords, 6, 0.1,
                                     &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_stiffness(&geometry, &material, k, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_mass(&geometry, &material, m, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 36; ++i) {
        for (j = 0; j < 36; ++j) {
            double value = fabs(k[i * 36 + j]);
            if (value > scale) {
                scale = value;
            }
            if (fabs(k[i * 36 + j] - k[j * 36 + i]) > asymmetry) {
                asymmetry = fabs(k[i * 36 + j] - k[j * 36 + i]);
            }
        }
    }
    STRUCT_CHECK(asymmetry < 1.0e-9 * fmax(scale, 1.0),
                 "S6 刚度矩阵应保持对称");
    STRUCT_CHECK(stage125_small_count(k, 36, 1.0e-8) == 6,
                 "S6 单层刚度应为 36 自由度秩 30 且仅 6 个刚体零能模式");
    STRUCT_CHECK(stage125_small_count(m, 36, 1.0e-10) == 0,
                 "S6 一致质量矩阵应满秩");
    for (mode = 0; mode < 6; ++mode) {
        memset(u, 0, sizeof(u));
        for (i = 0; i < 6; ++i) {
            double x = coords[i][0], y = coords[i][1];
            if (mode < 3) {
                u[i * 6 + mode] = 1.0;
            } else if (mode == 3) {
                u[i * 6 + 2] = y; u[i * 6 + 3] = 1.0;
            } else if (mode == 4) {
                u[i * 6 + 2] = -x; u[i * 6 + 4] = 1.0;
            } else {
                u[i * 6 + 0] = -y; u[i * 6 + 1] = x; u[i * 6 + 5] = 1.0;
            }
        }
        for (i = 0; i < 36; ++i) {
            double product = 0.0;
            for (j = 0; j < 36; ++j) {
                product += k[i * 36 + j] * u[j];
            }
            if (fabs(product) > max_residual) {
                max_residual = fabs(product);
            }
        }
    }
    STRUCT_CHECK(max_residual < 1.0e-9 * fmax(scale, 1.0),
                 "S6 六个刚体平移/转动模态应产生零内力");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        u[i * 6 + 0] = 0.01 * coords[i][0];
        u[i * 6 + 1] = 0.01 * coords[i][1];
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = (d11 + d12) * 1.0e-4 * 0.05;
    STRUCT_CHECK(fabs(energy - expected) < 1.0e-10 * expected,
                 "S6 常膜双轴应变能应与解析值一致");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        u[i * 6 + 0] = 0.01 * coords[i][1];
        u[i * 6 + 5] = -0.005;
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 0.5 * g * 1.0e-4 * 0.05;
    STRUCT_CHECK(fabs(energy - expected) < 1.0e-10 * expected,
                 "S6 常膜剪应变能应与解析值一致");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        double x = coords[i][0];
        u[i * 6 + 2] = -0.5 * 0.02 * x * x;
        u[i * 6 + 4] = 0.02 * x;
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 0.5 * (d11 * 1.0e-3 / 12.0) * 4.0e-4 * 0.5;
    STRUCT_CHECK(fabs(energy - expected) < 1.0e-10 * expected,
                 "S6 纯弯曲二次转角/挠度场应变能应与解析值一致");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        u[i * 6 + 2] = 0.01 * coords[i][0];
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 0.5 * (5.0 / 6.0) * g * 0.1 * 1.0e-4 * 0.5;
    STRUCT_CHECK(fabs(energy - expected) < 1.0e-10 * expected,
                 "S6 纯横向剪应变能应与解析值一致");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        u[i * 6 + 5] = 0.1;
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 0.5 * 1.0e-3 * g * 0.1 * 0.01 * 0.5;
    STRUCT_CHECK(fabs(energy - expected) < 1.0e-10 * expected,
                 "S6 常钻孔度量应变能应与解析稳定刚度一致");
    memset(u, 0, sizeof(u));
    for (i = 0; i < 6; ++i) {
        u[i * 6 + 0] = -0.1 * coords[i][1];
        u[i * 6 + 1] = 0.1 * coords[i][0];
        u[i * 6 + 5] = 0.1;
    }
    status = shell_quadratic_energy(&geometry, &material, u, &energy, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(energy) < 1.0e-8, "S6 面内刚体转动应为零能模式");
    status = ccx_shell_geometry_init_composite(
        CCX_ELEMENT_S6, coords, 6, layers, layer_t, NULL, 2, &composite,
        &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_stiffness(&composite, &material, kc, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage125_small_count(kc, 36, 1.0e-8) == 6 &&
                 max_array_difference(k, kc, 36 * 36) < 1.0e-9 * scale,
                 "S6 复合壳刚度应秩 30 且与同厚度均质单层壳一致");
    status = ccx_shell_mass(&composite, &material, m, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage125_small_count(m, 36, 1.0e-10) == 0,
                 "S6 复合壳质量矩阵应满秩");
}

/*
 * 运行 S6 两层复合壳均匀膜应变静力算例并核对逐层结果、能量、体积与节点平均。
 * 无参数、无返回值，结果计入 structures 检查计数。
 */
static void stage125_s6_composite_static(void)
{
    static const char *const text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
        "4,0.5,0,0\n5,0.5,0.5,0\n6,0,0.5,0\n"
        "*ELEMENT,TYPE=S6,ELSET=EALL\n1,1,2,3,4,5,6\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.\n"
        "*MATERIAL,NAME=M2\n*ELASTIC\n2000.,0.\n"
        "*SHELL SECTION,ELSET=EALL,COMPOSITE\n0.05,,M1\n0.05,,M2\n"
        "*BOUNDARY\nNALL,2,6\n1,1,1,0.\n3,1,1,0.\n6,1,1,0.\n"
        "2,1,1,0.01\n4,1,1,0.005\n5,1,1,0.005\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_structure_case("stage125_s6_comp.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_REQUIRE(result.element_ip_count != NULL &&
                       result.element_ip_count[0] == 12,
                   "S6 两层复合壳应输出 3*2*2=12 个逐层结果点");
    STRUCT_CHECK(result.element_ip_layer != NULL &&
                     result.element_ip_layer[0] == 0 &&
                     result.element_ip_layer[5] == 0 &&
                     result.element_ip_layer[6] == 1 &&
                     result.element_ip_layer[11] == 1,
                 "S6 复合壳层索引应按层顺序排列");
    STRUCT_CHECK(result.element_ip_z != NULL &&
                     result.element_ip_z[0] < result.element_ip_z[3] &&
                     result.element_ip_z[3] < 0.0 &&
                     result.element_ip_z[6] > 0.0 &&
                     result.element_ip_z[9] > result.element_ip_z[6],
                 "S6 复合壳逐层厚度坐标应自底向上分布");
    STRUCT_CHECK(result.element_stress != NULL &&
                     fabs(result.element_stress[0] - 10.0) < 1.0e-8 &&
                     fabs(result.element_stress[6 * 6] - 20.0) < 1.0e-8 &&
                     fabs(result.element_stress[2]) < 1.0e-10 &&
                     fabs(result.element_stress[4]) < 1.0e-10,
                 "S6 复合壳层应力应等于 E*epsilon 且横向分量为零");
    STRUCT_CHECK(fabs(result.element_volume[0] - 0.05) < 1.0e-12 &&
                     fabs(result.element_energy_density[0] - 0.05) < 1.0e-9 &&
                     fabs(result.element_energy_density[6] - 0.1) < 1.0e-9 &&
                     fabs(result.element_internal_energy[0] - 0.00375) <
                         1.0e-9,
                 "S6 复合壳体积、逐层能量密度与层厚加权总内能应正确");
    STRUCT_CHECK(result.nodal_energy_density != NULL &&
                     fabs(result.nodal_energy_density[0] - 0.075) < 1.0e-9 &&
                     result.nodal_stress != NULL &&
                     fabs(result.nodal_stress[0] - 15.0) < 1.0e-8,
                 "S6 复合壳节点平均应力和能量应按层厚加权平均");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行 S6 单层温度自由膨胀、单自由度模态、NLGEOM 预载扰动频率和单自由度
 * 隐式动力代表算例；无参数、无返回值，结果计入 structures 检查计数。
 */
static void stage125_s6_paths(void)
{
    static const char *const mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
        "4,0.5,0,0\n5,0.5,0.5,0\n6,0,0.5,0\n"
        "*ELEMENT,TYPE=S6,ELSET=EALL\n1,1,2,3,4,5,6\n";
    static const char *const sdof =
        "*BOUNDARY\n1,1,6\n2,1,6\n3,1,6\n4,1,6\n6,1,6\n5,2,6\n";
    static const double coords[6][3] = {
        {0, 0, 0}, {1, 0, 0}, {0, 1, 0}, {0.5, 0, 0}, {0.5, 0.5, 0}, {0, 0.5, 0}
    };
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult eigen;
    CcxError error;
    CcxShellGeometry geometry;
    CcxMaterial material;
    double k[36 * 36], m[36 * 36], omega2, dt, final_time, expected;
    char text[2048];
    int status;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.25\n*EXPANSION\n1.e-5\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
             "*BOUNDARY\nNALL,3,6\n1,1,2\n2,2,2\n3,1,1\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n", mesh);
    status = run_structure_case("stage125_s6_temp.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.001) < 1.0e-9 &&
                     fabs(result.displacements[2 * 3 + 1] - 0.001) < 1.0e-9 &&
                     fabs(result.element_stress[0]) < 1.0e-8,
                 "S6 自由热膨胀位移应等于 alpha*dT*x 且应力为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    init_test_material(&material, 1000.0, 0.3);
    material.density = 2.0;
    material.density_defined = 1;
    status = ccx_shell_geometry_init(CCX_ELEMENT_S6, coords, 6, 0.1,
                                     &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_stiffness(&geometry, &material, k, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_shell_mass(&geometry, &material, m, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    omega2 = k[24 * 36 + 24] / m[24 * 36 + 24];
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n%s"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n", mesh, sdof);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&eigen);
    status = parse_structure_case("stage125_s6_freq.inp", text, &model,
                                  &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
    }
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(eigen.mode_count == 1 &&
                     fabs(eigen.eigenvalues[0] - omega2) < 1.0e-8 * omega2,
                 "S6 单自由度模态特征值应等于直接刚度/质量比");
    ccx_eigen_result_free(&eigen);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n%s"
             "*STEP,NLGEOM\n*STATIC\n0.5,0.5\n*CLOAD\n5,1,0.01\n*END STEP\n"
             "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n", mesh, sdof);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_eigen_result_init(&eigen);
    status = parse_structure_case("stage125_s6_preload.inp", text, &model,
                                  &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
    }
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(eigen.mode_count == 1 && eigen.has_preload_result &&
                     eigen.preload_result.is_nonlinear == 1 &&
                     eigen.eigenvalues[0] > 0.0 &&
                     fabs(eigen.eigenvalues[0] - omega2) < 1.0e-2 * omega2,
                 "S6 NLGEOM 预载后扰动频率应正常收敛且接近小载荷基准");
    ccx_eigen_result_free(&eigen);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    dt = (2.0 * 3.14159265358979323846 / sqrt(omega2)) / 1000.0;
    final_time = 250.0 * dt;
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n%s"
             "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n%.17g,%.17g\n"
             "*CLOAD\n5,1,1.\n*END STEP\n", mesh, sdof, dt, final_time);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_structure_case("stage125_s6_dyn.inp", text, &model,
                                  &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    expected = 1.0 / k[24 * 36 + 24];
    STRUCT_CHECK(result.is_dynamic && result.free_dof_count == 1 &&
                     fabs(result.displacements[4 * 3] - expected) <
                         5.0e-3 * expected,
                 "S6 单自由度隐式动力阶跃响应应接近解析幅值");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段125 S6 壳单元秩缺陷修复及路径回归测试；无参数、无返回值。
 */
void test_stage125_s6_shell(void)
{
    stage125_s6_rank_and_patch();
    stage125_s6_composite_static();
    stage125_s6_paths();
}
