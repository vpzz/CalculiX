#include "test_nlgeom_common.h"

/*
 * 测试十二种二维完全积分实体在 Neo-Hooke 超弹性下的大变形规定位移：
 * 在各自自由自由度边界上增加一个非零指定位移，检查计算收敛、位移达到
 * 规定值、积分点 Green-Lagrange 应变/Cauchy 应力有限非零、平面应力
 * σzz≈0 和反力非零。
 */
void test_2d_hyperelastic_large_deformation_types(void)
{
    static const char *const names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    static const int prescribed_nodes[12] = {
        3, 3, 3, 3, 3, 3, 3, 3, 2, 3, 5, 3
    };
    static const int prescribed_dofs[12] = {
        2, 2, 2, 2, 2, 2, 2, 2, 1, 1, 1, 1
    };
    static const double prescribed_values[12] = {
        0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2, 0.2,
        0.1, 0.1, 0.1, 0.1
    };
    char text[16384];
    char name[128];
    int type_index;

    for (type_index = 0; type_index < 12; ++type_index) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        const char *mesh;
        const char *section;
        const char *boundary;
        size_t used = 0;
        size_t stress_count;
        double max_stress = 0.0;
        double max_displacement;
        size_t entry;
        int status;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
            boundary = nl_2d_boundaries[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
            boundary = nl_2d_boundaries[index];
        }
        append_format(text, sizeof(text), &used, "%s", mesh);
        append_format(text, sizeof(text), &used,
                      "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                      "50.,0.001\n"
                      "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                      "*BOUNDARY\n%s"
                      "*STEP,NLGEOM\n*STATIC\n"
                      "*BOUNDARY\n"
                      "%d,%d,%d,%.17g\n"
                      "*NODE PRINT,NSET=NALL\nU,RF\n"
                      "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
                      section, boundary, prescribed_nodes[type_index],
                      prescribed_dofs[type_index],
                      prescribed_dofs[type_index],
                      prescribed_values[type_index]);
        snprintf(name, sizeof(name), "nl_2d_hyper_large_%s.inp",
                 names[type_index]);
        status = run_nl_case(name, text, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1,
                 "二维超弹性大变形应走非线性静力路径");
        max_displacement = array_max_abs_value(
            result.displacements, (size_t)model.node_count * 3);
        NL_CHECK(max_displacement >=
                     0.9 * fabs(prescribed_values[type_index]),
                 "二维超弹性大变形应达到规定位移并产生明显变形");
        NL_CHECK(result.max_free_residual < 1.0e-6,
                 "二维超弹性大变形自由方程残差应收敛");
        stress_count =
            (size_t)result.element_ip_offset[model.element_count] * 6;
        max_stress = array_max_abs_value(result.element_stress,
                                         stress_count);
        NL_CHECK(max_stress > 0.0 && isfinite(max_stress),
                 "二维超弹性大变形积分点应力应为有限非零值");
        for (entry = 0; entry < stress_count; ++entry) {
            NL_CHECK(isfinite(result.element_strain[entry]) &&
                         isfinite(result.element_stress[entry]),
                     "二维超弹性大变形应变和应力应为有限数");
        }
        if (type_index >= 4 && type_index < 8) {
            NL_CHECK(array_max_abs_value(
                         result.element_strain,
                         (size_t)result.element_ip_offset
                                 [model.element_count] *
                             6) > 0.0 &&
                         fabs(result.element_stress[2]) <=
                             1.0e-6 * fmax(1.0, max_stress),
                     "平面应力超弹性大变形应产生面外应变且 σzz≈0");
        }
        NL_CHECK(array_max_abs_value(result.reactions,
                                     (size_t)model.node_count * 3) > 0.0,
                 "二维超弹性大变形应产生非零反力");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维超弹性参考构型死载荷、增量控制和回退：压力振幅与
 * *STEP,INC=2 与 *STATIC,DIRECT 联动、INC 上限拒绝、重力与离心合力平衡，
 * 以及大压缩下自动增量回退和线搜索收敛。
 */
void test_2d_hyperelastic_loads_increments(void)
{
    char pressure_input[8192];
    char limited_input[8192];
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
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,0.5,1.,1.,1.\n"
             "*STEP,NLGEOM,INC=2\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*DLOAD,AMPLITUDE=A1\nTOPEL,P3,10.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n"
             "*EL PRINT,ELSET=E\nS,E\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_pressure_inc.inp", pressure_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "超弹性 *STEP,INC=2 与 *STATIC,DIRECT 应完成两个固定增量");
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 10.0 * (2.0 + result.displacements[8 * 3 + 0] -
                                  result.displacements[6 * 3 + 0])) < 1.0e-5,
             "超弹性随动压力顶边合力应与当前顶边水平投影平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(replace_substring_copy(limited_input,
                                      sizeof(limited_input),
                                      pressure_input,
                                      "*STEP,NLGEOM,INC=2",
                                      "*STEP,NLGEOM,INC=1"),
               "构造超弹性 INC 上限输入失败");
    status = run_nl_case("nl_2d_hyper_inc_limit.inp", limited_input,
                         &model, &spec, &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "INC") != NULL,
             "二维超弹性应遵守 *STEP,INC 增量上限并明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(gravity_input, sizeof(gravity_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,GRAV,9.81,0.,-1.,0.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_gravity.inp", gravity_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    sum_y = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        sum_y += result.reactions[i * 3 + 1];
    }
    NL_CHECK(fabs(sum_y - 78.48) < 1.0e-5,
             "二维超弹性重力总反力应等于参考体积 rho*g*V");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(centrifugal_input, sizeof(centrifugal_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n*DENSITY\n2.\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\nE,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_centrifugal.inp", centrifugal_input,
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
             "二维超弹性离心死载荷总反力应等于参考体力积分的相反数");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(compression_input, sizeof(compression_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC\n1.,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,-1.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             nl_2d_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_large_compression.inp",
                         compression_input, &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count >= 2,
             "二维超弹性大压缩未单增量收敛时应自动回退增量");
    NL_CHECK(fabs(result.displacements[(9 - 1) * 3 + 1] + 1.2) < 1.0e-8,
             "二维超弹性大压缩最终顶边位移应达到规定值");
    NL_CHECK(result.max_free_residual < 1.0e-8,
             "二维超弹性大压缩回退收敛后残差应满足容差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维平面应力超弹性结果输出：积分点 Green-Lagrange 应变含 Ezz、
 * Cauchy 应力 σzz≈0、节点外推平均与解析值一致，以及 .dat/.frd/.sta/.cvg
 * 的位移、反力、应力、应变和增量历史块。
 */
void test_2d_hyperelastic_output(void)
{
    char input[8192];
    char base[1024];
    char path[1100];
    const double lambda_y = 1.1;
    const double lateral =
        nl_test_neohooke_lateral_stretch(50.0, 0.001, lambda_y, 0);
    double deformation[3][3];
    double second_piola[6];
    double cauchy[6];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_error = 0.0;
    double scale;
    int node;
    int i;
    int status;

    memset(deformation, 0, sizeof(deformation));
    deformation[0][0] = lateral;
    deformation[1][1] = lambda_y;
    deformation[2][2] = lateral;
    nl_test_neohooke_reference(50.0, 0.001,
                               (const double (*)[3])deformation,
                               second_piola, cauchy);
    snprintf(input, sizeof(input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "50.,0.001\n"
             "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
             "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
             "*STEP,NLGEOM\n*STATIC,DIRECT\n0.5,1.,1.e-6,1.\n"
             "*BOUNDARY\nTOP,2,2,0.2\n"
             "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
             "*EL PRINT,ELSET=E\nS,E\n"
             "*NODE FILE\nU,RF,ROT,NT\n"
             "*EL FILE\nS,E\n*END STEP\n",
             nl_2d_cps_block_mesh_text);
    status = run_nl_case("nl_2d_hyper_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 result.is_nonlinear == 1,
             "二维超弹性输出算例应完成两个增量并保存历史");
    scale = 1.0;
    for (i = 0; i < 6; ++i) {
        scale = fmax(scale, fabs(cauchy[i]));
    }
    NL_CHECK(fabs(result.element_strain[0] -
                  0.5 * (lateral * lateral - 1.0)) < 1.0e-8 &&
                 fabs(result.element_strain[1] - 0.105) < 1.0e-8 &&
                 fabs(result.element_strain[2] -
                      0.5 * (lateral * lateral - 1.0)) < 1.0e-8,
             "二维平面应力超弹性积分点应变应与解析解一致");
    for (i = 0; i < 6; ++i) {
        NL_CHECK(fabs(result.element_stress[i] - cauchy[i]) <=
                     1.0e-6 * scale,
                 "二维平面应力超弹性积分点 Cauchy 应力应与解析解一致");
    }
    for (node = 0; node < model.node_count; ++node) {
        double difference =
            fabs(result.nodal_strain[node * 6 + 2] -
                 0.5 * (lateral * lateral - 1.0));
        double stress_difference =
            fabs(result.nodal_stress[node * 6 + 2]);

        nodal_error = fmax(nodal_error, difference);
        nodal_error = fmax(nodal_error, stress_difference);
        stress_difference =
            fabs(result.nodal_stress[node * 6 + 1] - cauchy[1]);
        nodal_error =
            fmax(nodal_error, stress_difference / fmax(1.0, scale));
    }
    NL_CHECK(nodal_error < 1.0e-6,
             "二维超弹性节点外推应变和 Cauchy 应力应与解析值一致");
    snprintf(base, sizeof(base), "%s/nl_2d_hyper_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "二维超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "二维超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "二维超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "二维超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维完全积分超弹性错误边界：二维超弹性与塑性/蠕变材料共存、
 * 温度场、接触/绑定组合明确报错；减缩积分二维超弹性拒绝；未启用
 * NLGEOM、D_i=0、温度相关超弹性数据和 N>3 等既有拒绝保持。
 */
void test_2d_hyperelastic_rejections(void)
{
    static const char *const extra_materials[2] = {
        "*ELASTIC\n1000.,0.3\n*PLASTIC\n10.,0.\n20.,0.1\n",
        "*ELASTIC\n1000.,0.3\n*CREEP,LAW=NORTON\n1.e-5,1.,0.\n"
    };
    static const char *const type_names[12] = {
        "CPE3", "CPE4", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX6", "CAX8"
    };
    static const char *const tie_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
        "*NSET,NSET=NSLAV\n5,6,7,8\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n"
        "*MATERIAL,NAME=M3\n*ELASTIC\n1000.,0.3\n"
        "*MATERIAL,NAME=H2\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M3\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=H2\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n4,1,1\n9,1,2\n12,1,1\n"
        "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int material_index;
    int status;

    for (type_index = 0; type_index < 12; ++type_index) {
        const char *mesh;
        const char *section;

        if (type_index < 4) {
            mesh = nl_2d_meshes[type_index];
            section = nl_2d_sections[type_index];
        } else if (type_index < 8) {
            int index = type_index - 4;

            mesh = nl_2d_cps_meshes[index];
            section = nl_2d_sections[index];
        } else {
            int index = type_index - 4;

            mesh = nl_2d_meshes[index];
            section = nl_2d_sections[index];
        }
        for (material_index = 0; material_index < 2; ++material_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                     "50.,0.001\n"
                     "*MATERIAL,NAME=P\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n%s"
                     "*BOUNDARY\n1,2,2\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     mesh, extra_materials[material_index], section);
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_reject_%s_mat%d.inp",
                     type_names[type_index], material_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, "塑性或蠕变") != NULL,
                     "二维超弹性与塑性或蠕变材料组合应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    {
        static const char *const temperature_input =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
            "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
            "50.,0.001\n*EXPANSION\n1.e-5\n"
            "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
            "*STEP,NLGEOM\n*STATIC\n"
            "*TEMPERATURE\nNALL,100.\n*END STEP\n";

        status = run_nl_case("nl_2d_hyper_reject_temperature.inp",
                             temperature_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "温度载荷") != NULL,
                 "二维超弹性与温度场组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        status = run_nl_case("nl_2d_hyper_reject_tie.inp", tie_input,
                             &model, &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "接触或绑定") != NULL,
                 "二维超弹性与接触/绑定组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        static const char *const invalid_materials[4] = {
            "*HYPERELASTIC,NEO HOOKE\n50.,-0.1\n",
            "*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n",
            "*HYPERELASTIC,OGDEN,N=4\n"
            "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n",
            "*HYPERELASTIC,POLYNOMIAL,N=2\n"
            "30.,20.,1.,1.,1.,0.001,0.002,300.\n"
        };
        const char *tokens[4] = {"D1", "温度", "N 必须", "温度"};
        int invalid_index;

        for (invalid_index = 0; invalid_index < 4; ++invalid_index) {
            snprintf(text, sizeof(text),
                     "%s*MATERIAL,NAME=M\n%s"
                     "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
                     "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
                     "*STEP,NLGEOM\n*STATIC\n*END STEP\n",
                     nl_2d_meshes[1], invalid_materials[invalid_index]);
            snprintf(name, sizeof(name),
                     "nl_2d_hyper_reject_material%d.inp", invalid_index);
            status = run_nl_case(name, text, &model, &spec, &result,
                                 &error);
            NL_CHECK(status != CCX_OK &&
                         strstr(error.message, tokens[invalid_index]) !=
                             NULL,
                     "二维超弹性应按既有规则拒绝无效参数/温度/N>3");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const no_nlgeom_input =
            "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n"
            "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
            "*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
            "*STEP\n*STATIC\n*END STEP\n";

        status = run_nl_case("nl_2d_hyper_reject_no_nlgeom.inp",
                             no_nlgeom_input, &model, &spec, &result,
                             &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "NLGEOM") != NULL,
                 "二维超弹性未启用 *STEP,NLGEOM 应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 *HYPERFOAM 在三维实体上的大变形、载荷类型、增量控制和结果输出。
 * 覆盖 C3D8/C3D8R/C3D20R 单轴拉伸与压缩、*DSLOAD 压力、重力和离心体力、
 * 振幅缩放、*STATIC,DIRECT 固定增量、*STEP,INC 增量历史、线搜索/回退收敛
 * 以及 .dat/.frd/.sta/.cvg 结果块。
 */
void test_hyperfoam_solid_overall(void)
{
    static const char *const foam_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.5,2.0,0.2,1.5,0.2,0.1\n";
    static const char *const foam_density_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.5,2.0,0.2,1.5,0.2,0.1\n*DENSITY\n2.\n";
    static const char *const surface_text =
        "*SURFACE,NAME=RIGHT\n1,S4\n";
    static const char *const output_text =
        "*NODE PRINT,NSET=NALL\nU,RF,ROT,NT\n"
        "*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE FILE\nU,RF,ROT,NT\n"
        "*EL FILE\nS,E\n";
    static const char *const types[3] = {"C3D8", "C3D8R", "C3D20R"};
    char input[16384];
    char base[1024];
    char path[1100];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int type_index;
    int status;
    int i;

    for (type_index = 0; type_index < 3; ++type_index) {
        double reaction_sum;
        double ux;
        double uy;
        int ip_count;
        double max_axial;
        double max_lateral;

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), types[type_index], foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,-0.3\n", output_text),
                   "构造泡沫超弹性拉伸输入失败");
        snprintf(name, sizeof(name), "nl_hyperfoam_tension_%s.inp",
                 types[type_index]);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                     result.increment_count >= 2 &&
                     result.max_free_residual < 1.0e-5,
                 "泡沫超弹性拉伸应增量收敛到满载荷");
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 0];
        }
        {
            double area_ratio =
                (1.0 + result.displacements[6 * 3 + 1]) *
                (1.0 + result.displacements[6 * 3 + 2]);
            NL_CHECK(fabs(reaction_sum + 0.3 * area_ratio) < 1.0e-5,
                     "泡沫超弹性拉伸 x 向反力总和应平衡右端当前面积拉力");
        }
        ux = result.displacements[6 * 3 + 0];
        uy = result.displacements[6 * 3 + 1];
        NL_CHECK(ux > 0.005 && uy < -0.001,
                 "泡沫超弹性拉伸应出现轴向伸长和横向收缩");
        ip_count = (int)result.element_ip_offset[model.element_count];
        max_axial = 0.0;
        max_lateral = 0.0;
        for (i = 0; i < ip_count; ++i) {
            max_axial = fmax(max_axial,
                             fabs(result.element_stress[i * 6 + 0]));
            max_lateral = fmax(
                max_lateral,
                fmax(fabs(result.element_stress[i * 6 + 1]),
                     fabs(result.element_stress[i * 6 + 2])));
            NL_CHECK(result.element_stress[i * 6 + 0] > 0.0,
                     "泡沫超弹性拉伸轴向 Cauchy 应力应为正");
        }
        NL_CHECK(max_axial > 0.0 &&
                     max_lateral <= 1.0e-4 * max_axial + 1.0e-8,
                 "泡沫超弹性单轴拉伸横向应力应近似为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), types[type_index], foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,0.3\n", output_text),
                   "构造泡沫超弹性压缩输入失败");
        snprintf(name, sizeof(name), "nl_hyperfoam_compression_%s.inp",
                 types[type_index]);
        status = run_nl_case(name, input, &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                     result.increment_count >= 2 &&
                     result.max_free_residual < 1.0e-5,
                 "泡沫超弹性压缩应增量收敛到满载荷");
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 0];
        }
        {
            double area_ratio =
                (1.0 + result.displacements[6 * 3 + 1]) *
                (1.0 + result.displacements[6 * 3 + 2]);
            NL_CHECK(fabs(reaction_sum - 0.3 * area_ratio) < 1.0e-5,
                     "泡沫超弹性压缩 x 向反力总和应平衡右端当前面积压力");
        }
        ux = result.displacements[6 * 3 + 0];
        uy = result.displacements[6 * 3 + 1];
        NL_CHECK(ux < -0.005 && uy > 0.001,
                 "泡沫超弹性压缩应出现轴向收缩和横向膨胀");
        ip_count = (int)result.element_ip_offset[model.element_count];
        for (i = 0; i < ip_count; ++i) {
            NL_CHECK(result.element_stress[i * 6 + 0] < 0.0,
                     "泡沫超弹性压缩轴向 Cauchy 应力应为负");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   ",NLGEOM,INC=3",
                   "*STATIC,DIRECT\n0.5,1.,1e-6,0.5\n",
                   "*DSLOAD\nRIGHT,P,-0.15\n", output_text),
               "构造泡沫超弹性固定增量输出输入失败");
    status = run_nl_case("nl_hyperfoam_output.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.increment_count == 2 && result.history_count == 2 &&
                 fabs(result.history_times[0] - 0.5) < 1.0e-12 &&
                 fabs(result.history_times[1] - 1.0) < 1.0e-12,
             "泡沫超弹性 *STATIC,DIRECT 与 INC 应恰好完成两个增量");
    for (i = 0; i < (int)result.element_ip_offset[model.element_count]; ++i) {
        NL_CHECK(fabs(result.element_equivalent_plastic_strain[i]) < 1.0e-14,
                 "泡沫超弹性积分点等效塑性应变应保持零");
    }
    snprintf(base, sizeof(base), "%s/nl_hyperfoam_output", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path,
                           "displacements (vx,vy,vz) for set NALL") &&
                 file_contains(path,
                               "forces (fx,fy,fz) for set NALL") &&
                 file_contains(
                     path, "rotations (rotx,roty,rotz) for set NALL") &&
                 file_contains(path, "temperatures for set NALL") &&
                 file_contains(path, "stresses (elem, integ.pnt.") &&
                 file_contains(path, "strains (elem, integ.pnt."),
             "泡沫超弹性 DAT 应包含位移、反力、转角、温度、应力和应变块");
    snprintf(path, sizeof(path), "%s.frd", base);
    NL_CHECK(file_contains(path, " -4  DISP        4    1") &&
                 file_contains(path, " -4  FORC        4    1") &&
                 file_contains(path, " -4  ROT         4    1") &&
                 file_contains(path, " -4  NDTEMP      1    1") &&
                 file_contains(path, " -4  STRESS      6    1") &&
                 file_contains(path, " -4  TOSTRAIN    6    1"),
             "泡沫超弹性 FRD 应包含 DISP/FORC/ROT/NDTEMP/STRESS/TOSTRAIN 块");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "SUMMARY OF JOB INFORMATION"),
             "泡沫超弹性应写出 .sta 增量摘要");
    snprintf(path, sizeof(path), "%s.cvg", base);
    NL_CHECK(file_contains(path, "SUMMARY OF C0NVERGENCE INFORMATION"),
             "泡沫超弹性应写出 .cvg 收敛摘要");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        double baseline_ux;
        double amplitude_ux;
        double reaction_sum;
        char amplitude_extra[512];

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_material,
                       surface_text, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD\nRIGHT,P,-0.15\n", output_text),
                   "构造泡沫超弹性恒幅值基准输入失败");
        status = run_nl_case("nl_hyperfoam_amp_base.inp", input, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        baseline_ux = result.displacements[6 * 3 + 0];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(amplitude_extra, sizeof(amplitude_extra),
                 "*SURFACE,NAME=RIGHT\n1,S4\n"
                 "*AMPLITUDE,NAME=A1\n0.,0.,1.,0.5\n");
        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_material,
                       amplitude_extra, ",NLGEOM",
                       "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DSLOAD,AMPLITUDE=A1\nRIGHT,P,-0.3\n", output_text),
                   "构造泡沫超弹性振幅输入失败");
        status = run_nl_case("nl_hyperfoam_amp.inp", input, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        amplitude_ux = result.displacements[6 * 3 + 0];
        NL_CHECK(fabs(amplitude_ux - baseline_ux) <=
                     1.0e-4 * fmax(1.0e-12, fabs(baseline_ux)),
                 "泡沫超弹性振幅末值 0.5 应与半载荷基准结果一致");
        NL_CHECK(result.increment_count >= 1 && result.history_count >= 1 &&
                     result.final_load_factor == 1.0,
                 "泡沫超弹性振幅算例应完成增量并达到步末时间");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_density_material,
                       "", ",NLGEOM", "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DLOAD\nEALL,GRAV,9.81,0.,-1.,0.\n", output_text),
                   "构造泡沫超弹性重力输入失败");
        status = run_nl_case("nl_hyperfoam_gravity.inp", input, &model, &spec,
                             &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        reaction_sum = 0.0;
        for (i = 0; i < model.node_count; ++i) {
            reaction_sum += result.reactions[i * 3 + 1];
        }
        NL_CHECK(fabs(reaction_sum - 19.62) < 1.0e-4,
                 "泡沫超弹性重力总反力应等于参考体积 rho*g*V");
        NL_CHECK(result.displacements[6 * 3 + 1] < 0.0,
                 "泡沫超弹性重力作用应产生向下位移");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        NL_REQUIRE(build_hyperfoam_cube_input(
                       input, sizeof(input), "C3D8", foam_density_material,
                       "", ",NLGEOM", "*STATIC\n0.25,1.,1e-6,0.25\n",
                       "*DLOAD\nEALL,CENTRIF,0.01,0.,0.,0.,0.,0.,1.\n",
                       output_text),
                   "构造泡沫超弹性离心输入失败");
        status = run_nl_case("nl_hyperfoam_centrifugal.inp", input, &model,
                             &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        {
            double rx = 0.0;
            double ry = 0.0;

            for (i = 0; i < model.node_count; ++i) {
                rx += result.reactions[i * 3 + 0];
                ry += result.reactions[i * 3 + 1];
            }
            NL_CHECK(fabs(rx + 0.01) < 1.0e-5 &&
                         fabs(ry + 0.01) < 1.0e-5,
                     "泡沫超弹性离心总反力应平衡 rho*omega^2*∫x dV");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   ",NLGEOM,INC=100",
                   "*STATIC\n0.5,1.,1e-6,0.5\n",
                   "*DSLOAD\nRIGHT,P,0.8\n", output_text),
               "构造泡沫超弹性大压缩输入失败");
    status = run_nl_case("nl_hyperfoam_large_compression.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.final_load_factor == 1.0 &&
                 result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-5,
             "泡沫超弹性大压缩应经增量/回退收敛到满载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    NL_REQUIRE(build_hyperfoam_cube_input(
                   input, sizeof(input), "C3D8", foam_material, surface_text,
                   "", "*STATIC\n1.,1.\n",
                   "*DSLOAD\nRIGHT,P,-0.1\n", output_text),
               "构造泡沫超弹性未启用 NLGEOM 输入失败");
    status = run_nl_case("nl_hyperfoam_no_nlgeom.inp", input, &model, &spec,
                         &result, &error);
    NL_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
             "泡沫超弹性未启用 NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const truss_input =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
            "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
            "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
            "0.5,2.0,0.2,1.5,0.2,0.1\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,3\n2,2,3\n"
            "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";

        status = run_nl_case("nl_hyperfoam_truss.inp", truss_input, &model,
                             &spec, &result, &error);
        NL_CHECK(status != CCX_OK &&
                     strstr(error.message, "三维实体") != NULL,
                 "泡沫超弹性用于非实体单元应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 *KINEMATIC 转动/组合耦合在几何非线性齐次 MPC 路径中的小载荷
 * 线性一致性、参考节点转动自由度激活和方程关系。
 */
void test_kinematic_rotational_nonlinear(void)
{
    static const char *const combined_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n1,6\n";
    static const char *const rotation_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxStaticResult linear;
    CcxError error;
    char text[4096];
    double difference;
    double scale;
    ccx_int node2;
    ccx_int ref_node;
    int axis;
    int status;

    /* 组合 1～6 耦合小载荷几何非线性应与线性静力和方程关系一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,3,1.e-6\n*END STEP\n",
             combined_prefix);
    status = run_nl_case("nl_kin_combined_linear.inp", text, &model, &spec,
                         &linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(linear.is_nonlinear == 0,
             "线性静力对照结果不应标记为非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,3,1.e-6\n*END STEP\n",
             combined_prefix);
    status = run_nl_case("nl_kin_combined.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear != 0,
             "几何非线性耦合结果应标记为非线性");
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    {
        double r[3] = {model.nodes[node2].xyz[0] -
                           model.nodes[ref_node].xyz[0],
                       model.nodes[node2].xyz[1] -
                           model.nodes[ref_node].xyz[1],
                       model.nodes[node2].xyz[2] -
                           model.nodes[ref_node].xyz[2]};
        double theta[3] = {result.rotations[ref_node * 3 + 0],
                           result.rotations[ref_node * 3 + 1],
                           result.rotations[ref_node * 3 + 2]};

        NL_CHECK(fabs(result.rotations[node2 * 3 + 0] - theta[0]) <
                     1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 1] - theta[1]) <
                         1.0e-10 &&
                     fabs(result.rotations[node2 * 3 + 2] - theta[2]) <
                         1.0e-10,
                 "非线性组合耦合表面节点转动应等于参考节点转动");
        for (axis = 0; axis < 3; ++axis) {
            double cross[3];
            cross[0] = theta[1] * r[2] - theta[2] * r[1];
            cross[1] = theta[2] * r[0] - theta[0] * r[2];
            cross[2] = theta[0] * r[1] - theta[1] * r[0];
            NL_CHECK(fabs(result.displacements[node2 * 3 + axis] -
                          (result.displacements[ref_node * 3 + axis] +
                           cross[axis])) < 1.0e-10,
                     "非线性组合耦合位移应满足 u_node=u_ref+theta×r");
        }
        NL_CHECK(fabs(theta[1]) > 1.0e-8 &&
                     fabs(result.max_free_residual) < 1.0e-8,
                 "非线性耦合参考节点转动应非零且残差收敛");
    }
    difference = nl_kinematic_result_difference(&result, &linear,
                                                model.node_count,
                                                model.element_count);
    scale = nl_kinematic_result_scale(&linear, model.node_count);
    NL_CHECK(difference <= 1.0e-4 * (scale > 1.0 ? scale : 1.0),
             "小载荷非线性组合耦合结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&linear);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 纯转动耦合小载荷几何非线性应与线性静力一致。 */
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n3,4,1.e-6\n*END STEP\n",
             rotation_prefix);
    status = run_nl_case("nl_kin_rotation_linear.inp", text, &model, &spec,
                         &linear, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n*CLOAD\n3,4,1.e-6\n*END STEP\n",
             rotation_prefix);
    status = run_nl_case("nl_kin_rotation.inp", text, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref_node = ccx_model_find_node(&model, 3);
    NL_CHECK(fabs(result.rotations[node2 * 3 + 0] -
                  result.rotations[ref_node * 3 + 0]) < 1.0e-10 &&
                 fabs(result.rotations[node2 * 3 + 1]) < 1.0e-10 &&
                 fabs(result.rotations[node2 * 3 + 2]) < 1.0e-10,
             "非线性纯转动耦合表面节点应只产生与参考节点相同的绕轴转角");
    NL_CHECK(fabs(result.displacements[node2 * 3 + 0]) < 1.0e-10 &&
                 fabs(result.displacements[node2 * 3 + 1]) < 1.0e-10 &&
                 fabs(result.displacements[node2 * 3 + 2]) < 1.0e-10,
             "非线性纯转动耦合不应产生平移位移");
    difference = nl_kinematic_result_difference(&result, &linear,
                                                model.node_count,
                                                model.element_count);
    scale = nl_kinematic_result_scale(&linear, model.node_count);
    NL_CHECK(difference <= 1.0e-4 * (scale > 1.0 ? scale : 1.0),
             "小载荷非线性纯转动耦合结果应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_static_result_free(&linear);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
