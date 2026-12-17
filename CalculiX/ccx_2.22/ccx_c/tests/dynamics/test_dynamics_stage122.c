#include "test_dynamics_common.h"

/* 单位立方体 [0,1]^3 的 C3D20R 二十节点坐标（HEX20 节点顺序）。 */
static const double s122_hex20_coords[20][3] = {
    {0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0},
    {0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1},
    {0.5, 0, 0}, {1, 0.5, 0}, {0.5, 1, 0}, {0, 0.5, 0},
    {0.5, 0, 1}, {1, 0.5, 1}, {0.5, 1, 1}, {0, 0.5, 1},
    {0, 0, 0.5}, {1, 0, 0.5}, {1, 1, 0.5}, {0, 1, 0.5}
};

/* 构造 C3D20R 单位立方体几何与线弹性材料；geometry/material 输出，失败返回错误码。 */
static int s122_setup_cube(CcxSolidGeometry *geometry, CcxMaterial *material,
                           CcxError *error)
{
    int status;

    ccx_error_init(error);
    status = ccx_solid_geometry_init(CCX_ELEMENT_C3D20R, s122_hex20_coords,
                                     20, 1.0, geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(material, 0, sizeof(*material));
    snprintf(material->name, sizeof(material->name), "EL");
    material->young = 1000.0;
    material->poisson = 0.3;
    material->elastic_defined = 1;
    material->density = 1.0;
    material->density_defined = 1;
    return CCX_OK;
}

/* 计算 60x60 矩阵与长度 60 向量的二次型 q^T M q；matrix/q 输入，返回标量。 */
static double s122_quadratic_form(const double *matrix, const double *q)
{
    double value = 0.0;
    int i, j;

    for (i = 0; i < 60; ++i) {
        for (j = 0; j < 60; ++j) {
            value += q[i] * matrix[i * 60 + j] * q[j];
        }
    }
    return value;
}

/* 构造仅节点 20 y 平动自由的 C3D20R 单自由度输入；dt/total/阻尼系数输入，1 成功。 */
static int s122_build_sdof_c3d20r(char *buffer, size_t size, double dt,
                                  double total, double alpha_damp,
                                  double beta_damp)
{
    size_t used = 0;
    int id, ok;

    ok = append_format(buffer, size, &used, "*NODE,NSET=NALL\n");
    for (id = 0; id < 20 && ok; ++id) {
        ok = append_format(buffer, size, &used, "%d,%.17g,%.17g,%.17g\n",
                           id + 1, s122_hex20_coords[id][0],
                           s122_hex20_coords[id][1],
                           s122_hex20_coords[id][2]);
    }
    ok = ok && append_format(buffer, size, &used,
                             "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
                             "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,"
                             "16,17,18,19,20\n"
                             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                             "*DENSITY\n1.\n"
                             "*DAMPING,ALPHA=%.17g,BETA=%.17g\n"
                             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                             "*BOUNDARY\n", alpha_damp, beta_damp);
    for (id = 1; id <= 20 && ok; ++id) {
        ok = (id == 20) ? append_format(buffer, size, &used,
                                        "20,1,1\n20,3,3\n")
                        : append_format(buffer, size, &used, "%d,1,3\n", id);
    }
    ok = ok && append_format(buffer, size, &used,
                             "*STEP\n*DYNAMIC,DIRECT,ALPHA=0.\n"
                             "%.17g,%.17g\n*CLOAD\n20,2,1.\n*END STEP\n",
                             dt, total);
    return ok ? 1 : 0;
}

/* 旧程序隐式 HHT 标量递推参考；m/k/c/dt/steps/alpha 输入，u/v/a 输出末态。 */
static void s122_scalar_hht(double m, double k_reduced, double k_full,
                            double c, double dt, int steps, double alpha,
                            double *u_out, double *v_out, double *a_out)
{
    double beta = 0.25 * (1.0 - alpha) * (1.0 - alpha);
    double gamma = 0.5 - alpha;
    double scal1 = beta * (dt / 10.0) * (dt / 10.0) * (1.0 + alpha);
    double cm = 1.0 / (beta * dt * dt);
    double cc = (1.0 + alpha) * gamma / (beta * dt);
    double gbh = gamma / (beta * dt);
    double u = 0.0, v = 0.0, a = 1.0 / (m + scal1 * k_full);
    int step;

    for (step = 0; step < steps; ++step) {
        double u_pred = u + dt * v + dt * dt * (0.5 - beta) * a;
        double v_pred = v + dt * (1.0 - gamma) * a;
        double temp =
            (1.0 + alpha) * (gbh * u_pred - v_pred) + alpha * v;
        double lhs = cm * m + cc * c + (1.0 + alpha) * k_reduced;
        double rhs = 1.0 + cm * m * u_pred + c * temp +
                     alpha * k_reduced * u - alpha;
        double u_new = rhs / lhs;
        double a_new = (u_new - u_pred) / (beta * dt * dt);

        v = v_pred + gamma * dt * a_new;
        u = u_new;
        a = a_new;
    }
    *u_out = u;
    *v_out = v;
    *a_out = a;
}

/* 检查 C3D20R 隐式动力完全积分质量：总质量守恒、x^2 场积分精度及与减缩质量差异。 */
void test_stage122_c3d20r_implicit_mass(void)
{
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    double mass_reduced[3600], mass_full[3600], q[60];
    double block_full = 0.0, block_reduced = 0.0, symmetry = 0.0;
    double full_mode, reduced_mode;
    int i, j, status, positive = 1;

    DYN_REQUIRE(s122_setup_cube(&geometry, &material, &error) == CCX_OK,
                error.message);
    status = ccx_solid_mass(&geometry, &material, mass_reduced, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_mass_implicit(&geometry, &material, mass_full, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    memset(q, 0, sizeof(q));
    for (i = 0; i < 20; ++i) {
        q[i * 3] = s122_hex20_coords[i][0] * s122_hex20_coords[i][0];
    }
    for (i = 0; i < 60; ++i) {
        if (!(mass_full[i * 60 + i] > 0.0)) {
            positive = 0;
        }
        for (j = 0; j < 60; ++j) {
            double diff = fabs(mass_full[i * 60 + j] -
                               mass_full[j * 60 + i]);

            if (diff > symmetry) {
                symmetry = diff;
            }
            block_full += mass_full[i * 60 + j];
            block_reduced += mass_reduced[i * 60 + j];
        }
    }
    DYN_CHECK(positive, "C3D20R 完全积分质量对角元应为正");
    DYN_CHECK(fabs(block_full - 3.0) < 1.0e-9 &&
                  fabs(block_reduced - 3.0) < 1.0e-9,
              "C3D20R 完全/减缩质量总质量应等于 3*rho*V");
    DYN_CHECK(symmetry < 1.0e-12, "C3D20R 隐式完全积分质量矩阵应对称");
    full_mode = s122_quadratic_form(mass_full, q);
    reduced_mode = s122_quadratic_form(mass_reduced, q);
    DYN_CHECK(fabs(full_mode - 0.2) < 1.0e-10 &&
                  fabs(full_mode - reduced_mode) > 1.0e-3,
              "C3D20R 完全积分质量对 x^2 场应得 1/5 且不同于减缩质量");
}

/* 检查 C3D20R 单自由度受迫/阻尼隐式动力、旧程序初始加速度及减缩质量差异。 */
void test_stage122_c3d20r_implicit_dynamic(void)
{
    CcxSolidGeometry geometry;
    CcxMaterial material;
    CcxError error;
    double stiffness_reduced[3600], stiffness_full[3600];
    double mass_reduced[3600], mass_full[3600];
    double alpha_damp = 2.0, beta_damp = 0.0005;
    double dt = 1.0e-4, total = 1.0e-3;
    int steps = 10, index = 58, global_index = 115, status;
    double m_full, m_reduced, k_reduced, k_full, c_full, c_reduced;
    double u_ref, v_ref, a_ref, u_alt, v_alt, a_alt;
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    size_t last, offset;

    DYN_REQUIRE(s122_setup_cube(&geometry, &material, &error) == CCX_OK,
                error.message);
    status = ccx_solid_stiffness(&geometry, &material, stiffness_reduced,
                                 &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_stiffness_implicit(&geometry, &material,
                                          stiffness_full, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_mass(&geometry, &material, mass_reduced, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_solid_mass_implicit(&geometry, &material, mass_full, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    m_full = mass_full[index * 60 + index];
    m_reduced = mass_reduced[index * 60 + index];
    k_reduced = stiffness_reduced[index * 60 + index];
    k_full = stiffness_full[index * 60 + index];
    c_full = alpha_damp * m_full + beta_damp * k_reduced;
    c_reduced = alpha_damp * m_reduced + beta_damp * k_reduced;
    DYN_CHECK(fabs(k_full - k_reduced) > 1.0e-9,
              "C3D20R 完全/减缩刚度对角元应存在差异");
    DYN_REQUIRE(s122_build_sdof_c3d20r(text, sizeof(text), dt, total,
                                       alpha_damp, beta_damp),
                "构造 C3D20R 隐式动力单自由度输入失败");
    status = run_dyn_case("s122_c3d20r_sdof.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.is_dynamic && !result.is_explicit &&
                    result.free_dof_count == 1 &&
                    result.dynamic_increment_count == steps,
                "C3D20R 单自由度隐式动力自由度数或增量数错误");
    last = (size_t)(result.dynamic_output_count - 1);
    offset = last * (size_t)model.node_count * 6 + (size_t)global_index;
    s122_scalar_hht(m_full, k_reduced, k_full, c_full, dt, steps, 0.0,
                    &u_ref, &v_ref, &a_ref);
    s122_scalar_hht(m_reduced, k_reduced, k_full, c_reduced, dt, steps, 0.0,
                    &u_alt, &v_alt, &a_alt);
    DYN_CHECK(fabs(result.dynamic_displacements[offset] - u_ref) <=
                  1.0e-9 * (1.0 + fabs(u_ref)) &&
                  fabs(result.dynamic_velocities[offset] - v_ref) <=
                      1.0e-7 * (1.0 + fabs(v_ref)) &&
                  fabs(result.dynamic_accelerations[offset] - a_ref) <=
                      1.0e-2 * (1.0 + fabs(a_ref)),
              "C3D20R 隐式动力应匹配完全质量/阻尼 HHT 递推");
    DYN_CHECK(fabs(result.dynamic_displacements[offset] - u_alt) >
                  1.0e-7 * (1.0 + fabs(u_alt)),
              "C3D20R 隐式动力不应等同减缩质量递推结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    (void)v_alt;
    (void)a_alt;
}

/* 检查 DIRECT/DIRECT=NO/YES 解析、自适应步长序列、直接步长及组合阻尼解析解。 */
void test_stage122_adaptive_and_rayleigh(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega = sqrt(1000.0);
    double analytic_u, analytic_v, zeta, wd;
    size_t last;
    int status;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,DIRECT=NO\n0.001,0.01\n"
                    "*CLOAD\n2,1,1.\n*END STEP\n"),
                "构造自适应步长输入失败");
    status = run_dyn_case("s122_adaptive_sdof.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 6 &&
                  fabs(result.dynamic_min_time_step - 0.000875) < 1.0e-12 &&
                  fabs(result.dynamic_max_time_step - 0.003375) < 1.0e-12 &&
                  fabs(result.dynamic_times[result.dynamic_output_count - 1] -
                       0.01) < 1.0e-12,
              "DIRECT=NO 步长应按 1.5 倍增长并在步末截断");
    analytic_u = (1.0 - cos(omega * 0.01)) / 1000.0;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  2.0e-3 * fabs(analytic_u),
              "自适应步长隐式响应应接近解析阶跃解");
    DYN_CHECK(!spec.dynamic_direct &&
                  fabs(spec.dynamic_min_increment - 1.0e-12) < 1.0e-20,
              "DIRECT=NO 应解析为非固定步长并使用默认最小增量");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    DYN_REQUIRE(build_parser_text(
                    text, sizeof(text),
                    "*STEP\n*DYNAMIC,DIRECT=YES\n0.001,0.01\n*END STEP\n"),
                "构造 DIRECT=YES 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("s122_direct_yes.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "*DYNAMIC,DIRECT=YES 应解析成功");
    DYN_CHECK(spec.dynamic_direct &&
                  fabs(spec.dynamic_max_increment - 0.001) < 1.0e-14,
              "DIRECT=YES 应固定为初始增量");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    expect_parse_error("s122_direct_bad.inp",
                       "*STEP\n*DYNAMIC,DIRECT=MAYBE\n0.001,0.01\n"
                       "*END STEP\n", "DIRECT",
                       "*DYNAMIC,DIRECT 非法取值应明确报错");
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,DIRECT,ALPHA=0.\n0.001,0.01\n"
                    "*CLOAD\n2,1,1.\n*END STEP\n"),
                "构造 DIRECT 固定步长输入失败");
    status = run_dyn_case("s122_direct_sdof.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 10 &&
                  fabs(result.displacements[3] - analytic_u) <=
                      5.0e-4 * fabs(analytic_u),
              "DIRECT 步长应保持固定 10 个增量并匹配解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*DAMPING,ALPHA=2.,BETA=0.001\n"
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n",
                    "*STEP\n*DYNAMIC,DIRECT,ALPHA=0.\n0.001,0.05\n"
                    "*END STEP\n"),
                "构造 Rayleigh 组合阻尼输入失败");
    status = run_dyn_case("s122_rayleigh_combined.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    zeta = (2.0 + 0.001 * 1000.0) / (2.0 * sqrt(1000.0));
    wd = omega * sqrt(1.0 - zeta * zeta);
    analytic_u = exp(-zeta * omega * 0.05) * sin(wd * 0.05) / wd;
    analytic_v = exp(-zeta * omega * 0.05) *
                 (cos(wd * 0.05) - zeta * omega / wd * sin(wd * 0.05));
    last = (size_t)(result.dynamic_output_count - 1);
    DYN_CHECK(result.dynamic_increment_count == 50 &&
                  fabs(result.displacements[3] - analytic_u) <=
                      2.0e-3 * fabs(analytic_u) &&
                  fabs(result.dynamic_velocities[
                          last * (size_t)model.node_count * 6 + 6] -
                       analytic_v) <= 5.0e-3 * fabs(analytic_v),
              "Rayleigh alpha+beta 组合自由振动应匹配解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
