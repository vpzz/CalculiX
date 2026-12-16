#include "test_nlgeom_common.h"

/*
 * 对单壳单元小载荷压力算例分别运行线性静力和 NLGEOM 非线性静力，
 * 比较两者全部平移和转角自由度，并检查非线性增量收敛。
 * name：算例名；mesh：节点和单元文本；section_text：材料与截面文本；
 * boundary_text：边界约束数据行；pressure：压力值；无返回值，检查结果
 * 计入 nlgeom 测试计数。
 */
static void run_shell_pressure_consistency(const char *name, const char *mesh,
                                           const char *section_text,
                                           const char *boundary_text,
                                           double pressure)
{
    char linear_input[4096];
    char nonlinear_input[4096];
    char filename[256];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_disp[CCX_MAX_ELEMENT_NODES * 3];
    double linear_rot[CCX_MAX_ELEMENT_NODES * 3];
    double linear_stress[128];
    double max_scale = 0.0;
    double max_difference = 0.0;
    double max_stress_scale = 0.0;
    double max_stress_difference = 0.0;
    int stress_count;
    int i;
    int status;

    snprintf(linear_input, sizeof(linear_input),
             "%s%s*BOUNDARY\n%s*STEP\n*STATIC\n"
             "*DLOAD\n1,P,%.17g\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
             mesh, section_text, boundary_text, pressure);
    snprintf(filename, sizeof(filename), "%s_lin.inp", name);
    status = run_nl_case(filename, linear_input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_REQUIRE(model.node_count <= CCX_MAX_ELEMENT_NODES,
               "单壳单元节点数超过测试缓冲区");
    for (i = 0; i < model.node_count * 3; ++i) {
        linear_disp[i] = result.displacements[i];
        linear_rot[i] = result.rotations[i];
    }
    stress_count = result.element_ip_count[0] * 6;
    NL_REQUIRE(stress_count > 0 && stress_count <= 128,
               "单壳单元积分点应力数量超出测试缓冲区");
    for (i = 0; i < stress_count; ++i) {
        linear_stress[i] = result.element_stress[i];
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(nonlinear_input, sizeof(nonlinear_input),
             "%s%s*BOUNDARY\n%s*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\n1,P,%.17g\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
             mesh, section_text, boundary_text, pressure);
    snprintf(filename, sizeof(filename), "%s_nl.inp", name);
    status = run_nl_case(filename, nonlinear_input, &model, &spec, &result,
                         &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 1 &&
                 result.max_free_residual < 1.0e-7,
             "小载荷壳压力 NLGEOM 应正常增量收敛");
    for (i = 0; i < model.node_count * 3; ++i) {
        double difference;
        if (fabs(linear_disp[i]) > max_scale) {
            max_scale = fabs(linear_disp[i]);
        }
        if (fabs(linear_rot[i]) > max_scale) {
            max_scale = fabs(linear_rot[i]);
        }
        difference = fabs(result.displacements[i] - linear_disp[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
        difference = fabs(result.rotations[i] - linear_rot[i]);
        if (difference > max_difference) {
            max_difference = difference;
        }
    }
    NL_CHECK(max_difference <= 1.0e-4 * fmax(max_scale, 1.0e-12) + 1.0e-12,
             "小载荷壳压力 NLGEOM 位移和转角应与线性静力一致");
    for (i = 0; i < stress_count; ++i) {
        double difference =
            fabs(result.element_stress[i] - linear_stress[i]);
        if (fabs(linear_stress[i]) > max_stress_scale) {
            max_stress_scale = fabs(linear_stress[i]);
        }
        if (difference > max_stress_difference) {
            max_stress_difference = difference;
        }
    }
    NL_CHECK(max_stress_difference <=
                 1.0e-3 * fmax(max_stress_scale, pressure) + 1.0e-12,
             "小载荷壳压力 NLGEOM 应力应与线性静力一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 NLGEOM 壳随动压力小变形一致性、DSLOAD 与 DLOAD 及 P?NP 等价性以及
 * 大弯折后压力方向随变形壳法向旋转和当前投影面积变化。
 * 无参数、无返回值；检查结果计入 nlgeom 测试计数。
 */
void test_nlgeom_shell_follower(void)
{
    static const char *const meshes[4] = {
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
        "*ELEMENT,TYPE=S3,ELSET=EALL\n1,1,2,3\n",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
        "4,0.5,0,0\n5,0.5,0.5,0\n6,0,0.5,0\n"
        "*ELEMENT,TYPE=S6,ELSET=EALL\n1,1,2,3,4,5,6\n",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=S8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    };
    static const char *const names[4] = {
        "nl_shell_follow_s3", "nl_shell_follow_s4",
        "nl_shell_follow_s6", "nl_shell_follow_s8"
    };
    static const char *const plain_section =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n";
    static const char *const nodal_section =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.1\n"
        "*NODAL THICKNESS\n1,0.05\n2,0.1\n3,0.12\n4,0.08\n";
    static const char *const orientation_section =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*ORIENTATION,NAME=O1\n1.,0.,0.,0.,1.,0.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=O1\n0.1\n";
    static const char *const s4_mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const s4_node9_mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n9,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n";
    static const char *const large_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,0,1,0\n3,1,0,0\n4,1,1,0\n5,2,0,0\n6,2,1,0\n"
        "7,3,0,0\n8,3,1,0\n9,4,0,0\n10,4,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n"
        "1,1,3,4,2\n2,3,5,6,4\n3,5,7,8,6\n4,7,9,10,8\n"
        "*NSET,NSET=LEFT\n1,2\n*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nLEFT,1,6\n*STEP,NLGEOM\n*STATIC\n0.1,1.,1e-6,0.1\n"
        "*DLOAD\nEALL,P,0.005\n*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    char dsload_input[2048];
    char dload_input[2048];
    char pnp_input[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reference_disp[4 * 3];
    double reference_rot[4 * 3];
    double reaction_x;
    double reaction_z;
    double maximum_difference = 0.0;
    int i;
    int status;

    for (i = 0; i < 4; ++i) {
        const char *boundary = (i == 2) ? "1,1,6\n2,1,6\n3,1,6\n4,1,6\n"
                                         "6,1,6\n"
                                       : "1,1,6\n2,1,6\n";
        run_shell_pressure_consistency(names[i], meshes[i], plain_section,
                                       boundary, 1.0e-5);
    }
    run_shell_pressure_consistency("nl_shell_follow_nodal", s4_mesh,
                                   nodal_section, "1,1,6\n2,1,6\n", 1.0e-5);
    run_shell_pressure_consistency("nl_shell_follow_orientation", s4_mesh,
                                   orientation_section, "1,1,6\n2,1,6\n",
                                   1.0e-5);

    snprintf(dload_input, sizeof(dload_input),
             "%s%s*BOUNDARY\n1,1,6\n2,1,6\n*STEP,NLGEOM\n*STATIC\n"
             "*DLOAD\n1,P,1.e-3\n*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
             s4_mesh, plain_section);
    status = run_nl_case("nl_shell_follow_dload.inp", dload_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < model.node_count * 3; ++i) {
        reference_disp[i] = result.displacements[i];
        reference_rot[i] = result.rotations[i];
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(dsload_input, sizeof(dsload_input),
             "%s%s*SURFACE,NAME=TOP\n1,S1\n*BOUNDARY\n1,1,6\n2,1,6\n"
             "*STEP,NLGEOM\n*STATIC\n*DSLOAD\nTOP,P,1.e-3\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
             s4_mesh, plain_section);
    status = run_nl_case("nl_shell_follow_dsload.inp", dsload_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    maximum_difference = 0.0;
    for (i = 0; i < model.node_count * 3; ++i) {
        double difference =
            fabs(result.displacements[i] - reference_disp[i]);
        if (difference > maximum_difference) {
            maximum_difference = difference;
        }
        difference = fabs(result.rotations[i] - reference_rot[i]);
        if (difference > maximum_difference) {
            maximum_difference = difference;
        }
    }
    NL_CHECK(maximum_difference < 1.0e-10,
             "NLGEOM 下壳 DSLOAD 压力应与等价 DLOAD P 一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(pnp_input, sizeof(pnp_input),
             "%s%s*BOUNDARY\n1,1,6\n2,1,6\n9,2,2,-1.e-3\n"
             "*STEP,NLGEOM\n*STATIC\n*DLOAD\n1,P1NP,9\n"
             "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
             s4_node9_mesh, plain_section);
    status = run_nl_case("nl_shell_follow_p1np.inp", pnp_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    {
        double node_disp[4 * 3];
        double node_rot[4 * 3];

        for (i = 0; i < 4 * 3; ++i) {
            node_disp[i] = result.displacements[i];
            node_rot[i] = result.rotations[i];
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        snprintf(dload_input, sizeof(dload_input),
                 "%s%s*BOUNDARY\n1,1,6\n2,1,6\n"
                 "*STEP,NLGEOM\n*STATIC\n*DLOAD\n1,P,-1.e-3\n"
                 "*NODE PRINT,NSET=NALL\nU\n*END STEP\n",
                 s4_mesh, plain_section);
        status = run_nl_case("nl_shell_follow_p_equiv.inp", dload_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        maximum_difference = 0.0;
        for (i = 0; i < 4 * 3; ++i) {
            double difference = fabs(result.displacements[i] - node_disp[i]);
            if (difference > maximum_difference) {
                maximum_difference = difference;
            }
            difference = fabs(result.rotations[i] - node_rot[i]);
            if (difference > maximum_difference) {
                maximum_difference = difference;
            }
        }
        NL_CHECK(maximum_difference < 1.0e-10,
                 "NLGEOM 下壳 P1NP 节点驱动压力应与等价 P 压力一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("nl_shell_follow_large.inp", large_input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-4,
             "大弯折壳随动压力应增量收敛");
    NL_CHECK(result.displacements[8 * 3 + 2] < -1.0 &&
                 result.displacements[8 * 3 + 0] < -0.2,
             "大弯折壳随动压力应产生明显面内回缩和法向位移");
    reaction_x = result.reactions[0] + result.reactions[3];
    reaction_z = result.reactions[2] + result.reactions[5];
    NL_CHECK(reaction_x > 0.1 * 0.005 * 4.0 &&
                 fabs(reaction_z) < 0.95 * 0.005 * 4.0 &&
                 fabs(reaction_x) * fabs(reaction_x) +
                         reaction_z * reaction_z <
                     (0.005 * 4.0) * (0.005 * 4.0),
             "变形壳压力总反力应随当前法向偏转且竖向投影减小");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
