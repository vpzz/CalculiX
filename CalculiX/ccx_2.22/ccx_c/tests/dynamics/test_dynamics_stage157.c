#include "test_dynamics_common.h"

/* 阶段157：显式三维实体几何非线性动力、质量缩放与输出回归测试。 */
#define S157_CUBE                                                              \
    "*NODE,NSET=NALL\n"                                                        \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                    \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.8E-9\n"            \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S157_FIXED_BOTTOM                                                      \
    "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
#define S157_TOP_XLOAD                                                         \
    "*CLOAD\n5,1,1.E-3\n6,1,1.E-3\n7,1,1.E-3\n8,1,1.E-3\n"
#define S157_C3D20_COORDS                                                      \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                    \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                    \
    "9,0.5,0,0\n10,1,0.5,0\n11,0.5,1,0\n12,0,0.5,0\n"                         \
    "13,0.5,0,1\n14,1,0.5,1\n15,0.5,1,1\n16,0,0.5,1\n"                        \
    "17,0,0,0.5\n18,1,0,0.5\n19,1,1,0.5\n20,0,1,0.5\n"

/* 计算旧程序显式 Courant 稳定时间步公式参考值。 */
static double s157_courant_step(double young, double poisson, double rho,
                                double hmin, double elemfac)
{
    double alpha = -0.05;
    double aa = 1.0 - alpha * (1.0 + alpha * (2.0 + alpha));
    double critom = 0.98 * sqrt(-aa * (-4.0)) / aa;
    double wave = sqrt(young * (1.0 - poisson) /
                       ((1.0 + poisson) * (1.0 - 2.0 * poisson) * rho));

    return critom * hmin * elemfac / (2.0 * wave) * (0.8 / 1.3);
}

/* 检查无外载刚体平移与大转动不产生虚假内力与位移漂移。 */
void test_stage157_rigid_motion(void)
{
    static const char *const translation =
        S157_CUBE
        "*INITIAL CONDITIONS,TYPE=VELOCITY\nNALL,1,1.\n"
        "*STEP,INC=100000,NLGEOM\n*DYNAMIC,EXPLICIT\n"
        "1.E-8,1.E-5\n*END STEP\n";
    char rotation[4096];
    size_t used = 0;
    double theta = 0.4;
    double c = cos(theta);
    double s = sin(theta);
    int node;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_dyn_case("stage157_rigid_trans.inp", translation, &model,
                          &spec, &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && result.is_explicit &&
                  result.is_nonlinear && result.dynamic_increment_count > 1,
              "刚体平移应完成显式 NLGEOM 时间积分");
    for (node = 0; node < model.node_count; ++node) {
        DYN_CHECK(fabs(result.displacements[node * 3] - 1.0e-5) < 1.0e-10 &&
                      fabs(result.displacements[node * 3 + 1]) < 1.0e-10 &&
                      fabs(result.displacements[node * 3 + 2]) < 1.0e-10,
                  "刚体平移位移应保持线性且横向位移为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(rotation, sizeof(rotation), "%s", S157_CUBE);
    snprintf(rotation + strlen(rotation), sizeof(rotation) - strlen(rotation),
             "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n");
    for (node = 0; node < 8; ++node) {
        double x = (double)(node % 4 == 1 || node % 4 == 2);
        double y = (double)(node % 4 >= 2);
        double ux = c * x - s * y - x;
        double uy = s * x + c * y - y;

        snprintf(rotation + strlen(rotation),
                 sizeof(rotation) - strlen(rotation),
                 "%d,1,%.17g\n%d,2,%.17g\n", node + 1, ux, node + 1, uy);
    }
    snprintf(rotation + strlen(rotation), sizeof(rotation) - strlen(rotation),
             "*STEP,INC=100000,NLGEOM\n*DYNAMIC,EXPLICIT\n"
             "1.E-8,1.E-5\n*END STEP\n");
    (void)used;
    status = run_dyn_case("stage157_rigid_rot.inp", rotation, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && result.is_explicit &&
                  result.is_nonlinear,
              "大转动应完成显式 NLGEOM 时间积分");
    for (node = 0; node < 8; ++node) {
        double x = (double)(node % 4 == 1 || node % 4 == 2);
        double y = (double)(node % 4 >= 2);
        double ux = c * x - s * y - x;
        double uy = s * x + c * y - y;

        DYN_CHECK(fabs(result.displacements[node * 3] - ux) < 1.0e-9 &&
                      fabs(result.displacements[node * 3 + 1] - uy) < 1.0e-9 &&
                      fabs(result.displacements[node * 3 + 2]) < 1.0e-9,
                  "刚体大转动下 Green-Lagrange 应变为零且位移不漂移");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查小变形单步弹性解析对照、质量缩放、最大增量与输出频率。 */
void test_stage157_elastic_and_time_controls(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double mass_node = 7.8e-9 / 8.0;
    double expected_u = 0.5 * 1.0e-18 * 1.0e-3 / mass_node;
    double expected_step = s157_courant_step(210000.0, 0.3, 7.8e-9,
                                             1.0, 0.9);
    int status;

    snprintf(text, sizeof(text),
             "%s%s*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
             "1.E-9,1.E-9\n%s*END STEP\n",
             S157_CUBE, S157_FIXED_BOTTOM, S157_TOP_XLOAD);
    status = run_dyn_case("stage157_small_elastic.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && result.is_nonlinear &&
                  result.dynamic_increment_count == 1 &&
                  fabs(result.displacements[4 * 3] - expected_u) <=
                      1.0e-4 * fabs(expected_u),
              "小变形显式 NLGEOM 首步应接近 0.5*h^2*F/m");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
             "1.E-8,1.E-6,1.E-7\n*END STEP\n", S157_CUBE);
    status = run_dyn_case("stage157_mass_scale.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 10 &&
                  fabs(result.dynamic_max_time_step - 1.0e-7) < 1.0e-18 &&
                  fabs(result.dynamic_critical_time_step - expected_step) <=
                      1.0e-8 * expected_step,
              "质量缩放目标时间步应使显式步长等于目标并保持参考稳定步");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*NSET,NSET=N1\n1\n*STEP,INC=100,NLGEOM\n"
             "*DYNAMIC,EXPLICIT\n1.E-8,1.E-6,0.,5.E-8\n"
             "*NODE PRINT,NSET=N1,FREQUENCY=2\nU\n*END STEP\n",
             S157_CUBE);
    status = run_dyn_case("stage157_max_inc_output.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.dynamic_increment_count == 20 &&
                  fabs(result.dynamic_max_time_step - 5.0e-8) < 1.0e-18 &&
                  result.dynamic_output_count == 10 &&
                  result.dynamic_increments[0] == 2 &&
                  result.dynamic_increments[9] == 20 &&
                  fabs(result.dynamic_times[9] - 1.0e-6) < 1.0e-15,
              "最大增量上限与 NODE PRINT FREQUENCY=2 输出序列应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 C3D20R、正交各向异性材料与 DAT/FRD 能量输出。 */
void test_stage157_c3d20r_ortho_and_output(void)
{
    char text[8192];
    char base[1024];
    char dat_path[1200];
    char frd_path[1200];
    double expected_iso = s157_courant_step(210000.0, 0.3, 7.8e-9,
                                            1.0, 0.9);
    double expected_20r = s157_courant_step(210000.0, 0.3, 7.8e-9,
                                            1.0, 0.3);
    double expected_ortho = s157_courant_step(500000.0, 0.0, 7.8e-9,
                                              1.0, 0.9);
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double aa = 1.0 - (-0.05) * (1.0 + (-0.05) * (1.95));
    double critom = 0.98 * 2.0 / sqrt(aa);
    int status;

    (void)expected_iso;
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n%s*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"
             "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.8E-9\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n9,1,3\n10,1,3\n"
             "11,1,3\n12,1,3\n"
             "*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
             "1.E-8,1.E-7\n*END STEP\n", S157_C3D20_COORDS);
    status = run_dyn_case("stage157_c3d20r.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && result.is_nonlinear &&
                  fabs(result.dynamic_critical_time_step - expected_20r) <=
                      1.0e-8 * expected_20r,
              "C3D20R 显式 NLGEOM 稳定步应使用 0.3 单元折减因子");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    {
        double wave = sqrt(500000.0 / 7.8e-9);
        double expected = critom * 0.9 / (2.0 * wave) * (0.8 / 1.3);

        (void)expected_ortho;
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                 "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                 "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHOTROPIC\n"
                 "500000.,157200.,500000.,157200.,157200.,500000.,"
                 "126200.,126200.,126200.\n*DENSITY\n7.8E-9\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
                 "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
                 "*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
                 "1.E-9,1.E-9\n*END STEP\n");
        status = run_dyn_case("stage157_ortho.inp", text, &model, &spec,
                              &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_CHECK(result.is_explicit && result.is_nonlinear &&
                      fabs(result.dynamic_critical_time_step - expected) <=
                          1.0e-4 * expected,
                  "正交各向异性材料最大声学波速应给出参考稳定步");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    snprintf(text, sizeof(text),
             "%s%s*NSET,NSET=TOPO\n5,6\n*NSET,NSET=N1\n5\n"
             "*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-7\n"
             "%s*NODE PRINT,NSET=TOPO,FREQUENCY=1\nU\n"
             "*EL FILE,NSET=N1,FREQUENCY=1\nENER\n*END STEP\n",
             S157_CUBE, S157_FIXED_BOTTOM, S157_TOP_XLOAD);
    status = run_dyn_case("stage157_output.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_nonlinear && result.dynamic_output_count >= 2,
              "显式 NLGEOM 输出算例应生成多个时间快照");
    snprintf(base, sizeof(base), "%s/stage157_output", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path,
                            "displacements (vx,vy,vz) for set TOPO and time"),
              "显式 NLGEOM DAT 应输出所选 NSET 位移块");
    DYN_CHECK(file_contains(frd_path, " -4  ENER") &&
                  file_contains(frd_path, " -1         5"),
              "显式 NLGEOM FRD 应输出所选节点的 ENER 块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    (void)expected_iso;
}

/* 检查无 NLGEOM 的既有线性显式中心差分路径保持回归。 */
void test_stage157_linear_explicit_regression(void)
{
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    snprintf(text, sizeof(text),
             "%s%s*STEP,INC=100\n*DYNAMIC,EXPLICIT\n"
             "1.E-9,1.E-9\n%s*END STEP\n",
             S157_CUBE, S157_FIXED_BOTTOM, S157_TOP_XLOAD);
    status = run_dyn_case("stage157_linear_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_explicit && !result.is_nonlinear &&
                  result.dynamic_increment_count == 1 &&
                  fabs(result.displacements[4 * 3]) > 1.0e-15,
              "无 NLGEOM 线性显式路径应保持解析位移响应");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
