#include "test_nlgeom_common.h"

/*
 * 测试二维几何非线性单元切线对称、数值切线一致和能量共轭：平面应变
 * CPE4、平面应力 CPS4 与轴对称 CAX4 各取一个含剪切的均质大变形。
 */
void test_2d_nlgeom_tangent_energy(void)
{
    static const double plane_u[8] = {
        0.0, 0.0, 0.2, 0.0, 0.5, -0.1, 0.3, -0.1
    };
    static const double plane_strain[6] = {
        0.22, -0.05, 0.0, 0.36, 0.0, 0.0
    };
    static const double axisym_u[8] = {
        0.15, 0.1, 0.3, 0.2, 0.3, 0.15, 0.15, 0.05
    };
    static const double axisym_strain[6] = {
        0.16625, -0.04875, 0.16125, 0.095, 0.0, 0.0
    };
    static const double plane_deformation[3][3] = {
        {1.2, 0.3, 0.0}, {0.0, 0.9, 0.0}, {0.0, 0.0, 1.0}
    };
    const double lambda =
        1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 2.0 * 0.3));
    const double shear = 1000.0 / (2.0 * 1.3);
    const double plane_stress_ezz =
        -(lambda / (lambda + 2.0 * shear)) * (0.22 - 0.05);
    const double plane_stress_lz = sqrt(1.0 + 2.0 * plane_stress_ezz);
    const double plane_stress_strain[6] = {
        0.22, -0.05, plane_stress_ezz, 0.36, 0.0, 0.0
    };
    const double plane_stress_deformation[3][3] = {
        {1.2, 0.3, 0.0}, {0.0, 0.9, 0.0}, {0.0, 0.0, plane_stress_lz}
    };
    static const double axisym_deformation[3][3] = {
        {1.15, 0.0, 0.0}, {0.1, 0.95, 0.0}, {0.0, 0.0, 1.15}
    };
    const double pi = 3.14159265358979323846;

    check_2d_nlgeom_internal_tangent("nl_2d_tangent_plane.inp",
                                     nl_2d_meshes[1], "1.\n", plane_u,
                                     plane_strain, plane_deformation, 1.0);
    check_2d_nlgeom_internal_tangent("nl_2d_tangent_cps.inp",
                                     nl_2d_cps_meshes[1], "1.\n", plane_u,
                                     plane_stress_strain,
                                     plane_stress_deformation, 1.0);
    check_2d_nlgeom_internal_tangent("nl_2d_tangent_axisym.inp",
                                     nl_2d_meshes[5], "", axisym_u,
                                     axisym_strain, axisym_deformation,
                                     3.0 * pi);
}

/*
 * 测试二维几何非线性参考构型死载荷与增量控制：压力振幅与 *STEP,INC 联动、
 * *STATIC,DIRECT 固定增量历史，重力与离心体力合力平衡。
 */
void test_2d_nlgeom_loads_and_increments(void)
{
    char pressure_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    snprintf(pressure_input, sizeof(pressure_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_pressure_inc.inp", pressure_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "*STEP,INC=2 与 *STATIC,DIRECT 应恰好完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 10.0 * (2.0 + result.displacements[8 * 3 + 0] -
                                  result.displacements[6 * 3 + 0])) < 1.0e-5,
             "二维随动压力顶边合力应与当前顶边水平投影平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_gravity.inp", gravity_input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "二维重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_centrifugal.inp", centrifugal_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_x = 0.0;
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_x += result.reactions[i * 3 + 0];
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                 fabs(sum_y + 0.08) < 1.0e-7,
             "二维离心死载荷总反力应等于 rho*omega^2*∫x dV 的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 参考构型死载荷与增量控制：压力振幅与 *STEP,INC 联动、
 * *STATIC,DIRECT 固定增量历史、重力与离心体力合力平衡，以及大压缩下自动
 * 增量回退与线搜索收敛。
 */
void test_2d_nlgeom_plane_stress_loads_and_increments(void)
{
    char pressure_input[8192];
    char gravity_input[8192];
    char centrifugal_input[8192];
    char compression_input[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    snprintf(pressure_input, sizeof(pressure_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_pressure_inc.inp", pressure_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "平面应力 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 10.0 * (2.0 + result.displacements[8 * 3 + 0] -
                                  result.displacements[6 * 3 + 0])) < 1.0e-5,
             "平面应力随动压力顶边合力应与当前顶边水平投影平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_gravity.inp", gravity_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "平面应力重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_centrifugal.inp", centrifugal_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_x = 0.0;
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_x += result.reactions[i * 3 + 0];
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_x + 0.08) < 1.0e-7 &&
                 fabs(sum_y + 0.08) < 1.0e-7,
             "平面应力离心死载荷总反力应等于 rho*omega^2*∫x dV 的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(compression_input, sizeof(compression_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_large_compression.inp",
                         compression_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "平面应力大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "平面应力大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应力大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性结果输出：积分点 Cauchy 应力/Green-Lagrange 应变、
 * 节点外推平均、.dat/.frd 的 U/RF/ROT/NT/S/E 以及 .sta/.cvg 逐增量历史。
 */
void test_2d_nlgeom_results_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_output.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "二维几何非线性输出算例应完成两个增量并保存历史");
    snprintf(base, sizeof(base), "%s/nl_2d_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "二维几何非线性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "二维几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "二维几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "二维几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应力 CPS4 几何非线性结果输出：积分点 Green-Lagrange 应变含 Ezz、
 * Cauchy 应力 σzz 近似为零、节点外推平均与解析值一致，以及
 * .dat/.frd/.sta/.cvg 的位移、反力、应力、应变和增量历史块。
 */
void test_2d_nlgeom_plane_stress_results_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    const double young = 1000.0;
    const double poisson = 0.3;
    const double lambda =
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson));
    const double shear = young / (2.0 * (1.0 + poisson));
    const double lx = 1.075;
    const double ly = 0.95;
    const double exx = 0.5 * (lx * lx - 1.0);
    const double eyy = 0.5 * (ly * ly - 1.0);
    const double ezz = -(lambda / (lambda + 2.0 * shear)) * (exx + eyy);
    const double lz = sqrt(1.0 + 2.0 * ezz);
    const double sxx = lambda * (exx + eyy + ezz) + 2.0 * shear * exx;
    const double jacobian = lx * ly * lz;
    const double cauchy_xx = lx * lx * sxx / jacobian;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_error = 0.0;
    int node;
    int status;

    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nRIGHT,1,1,0.15\nTOP,2,2,-0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_cps_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "平面应力几何非线性输出算例应完成两个增量并保存历史");
    NL_CHECK(fabs(result.element_strain[2] - ezz) < 1.0e-10 &&
                 fabs(result.element_stress[2]) < 1.0e-7,
             "平面应力积分点应变应含解析 Ezz 且 Cauchy σzz 近似为零");
    NL_CHECK(fabs(result.element_stress[0] - cauchy_xx) <
                 1.0e-7 * fmax(1.0, fabs(cauchy_xx)),
             "平面应力积分点 Cauchy 应力应与解析值一致");
    for (node = 0; node < model.node_count; ++node) {
        double difference =
            fabs(result.nodal_strain[node * 6 + 2] - ezz);
        double stress_difference =
            fabs(result.nodal_stress[node * 6 + 2]);

        if (difference > nodal_error) {
            nodal_error = difference;
        }
        if (stress_difference > nodal_error) {
            nodal_error = stress_difference;
        }
        stress_difference =
            fabs(result.nodal_stress[node * 6 + 0] - cauchy_xx);
        if (stress_difference > 1.0e-6 * fmax(1.0, fabs(cauchy_xx))) {
            nodal_error = stress_difference;
        }
    }
    NL_CHECK(nodal_error < 1.0e-7,
             "平面应力节点外推平均的应变与 Cauchy 应力应与解析值一致");
    snprintf(base, sizeof(base), "%s/nl_2d_cps_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path, "forces (fx,fy,fz) for set NALL") &&
                 file_contains(path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "平面应力几何非线性 DAT 应包含位移、反力、应力、应变等块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "平面应力几何非线性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "平面应力几何非线性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "平面应力几何非线性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称厚壁圆筒内压大变形网格收敛与轴向反力平衡，并测试平面应变
 * 大压缩下自动增量回退/线搜索路径的收敛性。
 */
void test_2d_nlgeom_thick_cylinder_and_cutback(void)
{
    static const int radial_counts[3] = {2, 4, 8};
    char text[16384];
    double inner_displacement[3];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < 3; ++i) {
        NL_REQUIRE(build_2d_axisym_cylinder_input(
                       text, sizeof(text), radial_counts[i], 50.0),
                   "构造厚壁圆筒几何非线性输入失败");
        status = run_nl_case("nl_2d_cylinder.inp", text, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        inner_displacement[i] = result.displacements[0];
        NL_CHECK(inner_displacement[i] > 0.03,
                 "厚壁圆筒大变形内压应使内壁产生正径向位移");
        NL_CHECK(fabs(result.reactions[1]) < 1.0e-6,
                 "厚壁圆筒无轴向载荷时固定轴向自由度反力应为零");
        NL_CHECK(result.max_free_residual < 1.0e-4,
                 "厚壁圆筒大变形非线性应满足自由方程残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    NL_CHECK(inner_displacement[2] > inner_displacement[1] &&
                 inner_displacement[1] > inner_displacement[0],
             "厚壁圆筒网格加密后内壁径向位移应收敛上升");
    NL_CHECK(fabs(inner_displacement[2] - inner_displacement[1]) <
                 fabs(inner_displacement[1] - inner_displacement[0]),
             "厚壁圆筒网格加密位移差应逐渐减小");

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_large_compression.inp", text, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "平面应变大压缩未在单个增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "平面应变大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "平面应变大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性齐次多点约束：CPE4 条带在 *EQUATION 消元下应满足
 * 线性位移关系并正常收敛；非零指定位移与多点约束组合应明确报错。
 */
void test_2d_nlgeom_mpc(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*CLOAD\n6,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const rejected =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E\n"
        "1,1,2,5,4\n2,2,3,6,5\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*EQUATION\n2\n3,1,1.,2,1,-2.\n"
        "*STEP,NLGEOM\n*STATIC\n"
        "*BOUNDARY\n6,2,2,0.01\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_nl_case("nl_2d_mpc.inp", input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[(3 - 1) * 3 + 0] -
                  2.0 * result.displacements[(2 - 1) * 3 + 0]) <
                 1.0e-12,
             "二维多点约束消除后应满足 u3x=2*u2x 关系");
    NL_CHECK(fabs(result.displacements[(6 - 1) * 3 + 1]) > 1.0e-8 &&
                 result.max_free_residual < 1.0e-8,
             "二维多点约束非线性模型应在载荷下收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_2d_mpc_reject.inp", rejected, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK &&
                 strstr(error.message, "多点约束") != NULL,
             "二维非零指定位移与多点约束组合应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维几何非线性轴对称当前半径非正和平面应变变形梯度行列式非正时
 * 通过内部实体接口明确报错。
 */
void test_2d_nlgeom_geometry_errors(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxNlElementCache cache;
    double u_local[CCX_MAX_ELEMENT_DOFS];
    double f_local[CCX_MAX_ELEMENT_DOFS];
    int a;
    int status;

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_meshes[5]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_radius.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    for (a = 0; a < cache.node_count; ++a) {
        u_local[a * 2] = -2.0;
    }
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "当前半径") != NULL,
             "轴对称几何非线性当前半径非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_det.inp", text, &model, &spec, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = -1.0;
    u_local[2 * 2] = -1.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "行列式") != NULL,
             "二维几何非线性变形梯度行列式非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_cps_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_cps_ezz.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = 1.0;
    u_local[2 * 2] = 1.0;
    u_local[2 * 2 + 1] = 1.0;
    u_local[3 * 2 + 1] = 1.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "面外伸长") != NULL,
             "平面应力 StVK 面外伸长非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
             nl_2d_cps_meshes[1]);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_nl_case("nl_2d_geom_cps_det.inp", text, &model, &spec,
                           &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    status = nl_build_element_cache(&model, 0, &cache, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    cache.small_strain = 0;
    memset(u_local, 0, sizeof(u_local));
    u_local[1 * 2] = -2.0;
    u_local[2 * 2] = -2.0;
    status = nl_solid_internal(&cache, u_local, f_local, NULL, NULL, NULL,
                               NULL, NULL, NULL, NULL, 0.0, 0.0, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "行列式") != NULL,
             "平面应力 StVK 变形梯度行列式非正应明确报错");
    free(cache.local_stiffness);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
