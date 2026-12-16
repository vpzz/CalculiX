#include "test_nlgeom_common.h"

/*
 * 检查几何非线性静力随动压力：立方体超弹性压缩下反力应等于压力乘当前
 * 顶面面积并区别于死载荷；*DLOAD P2NP 节点驱动压力在 NLGEOM 下应与等效
 * P2 压力给出一致的大变形解。
 * 无参数、无返回值；检查结果计入 nlgeom 测试计数。
 */
void test_nlgeom_follower_pressure(void)
{
    static const char *const cube_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n";
    static const char *const cube_mesh_node9 =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=Y0\n1,2,5,6\n"
        "*NSET,NSET=Z0\n1,2,3,4\n";
    char follower_input[4096];
    char node_input[4096];
    char direct_input[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    double area_ratio;
    double max_difference = 0.0;
    int i;
    int status;

    snprintf(follower_input, sizeof(follower_input),
             "%s*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
             "10.,0.01\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
             "*SURFACE,NAME=TOP\n1,S2\n"
             "*STEP,NLGEOM\n*STATIC\n0.25,1.,1.e-6,0.25\n"
             "*DSLOAD\nTOP,P,1.0\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n", cube_mesh);
    status = run_nl_case("nl_follower_pressure_cube.inp", follower_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.is_nonlinear == 1 && result.increment_count >= 2 &&
                 result.max_free_residual < 1.0e-5,
             "随动压力超弹性压缩应增量收敛");
    reaction_sum = 0.0;
    for (i = 0; i < model.node_count; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    area_ratio = (1.0 + result.displacements[6 * 3 + 0]) *
                 (1.0 + result.displacements[6 * 3 + 1]);
    NL_CHECK(area_ratio > 1.01 &&
                 result.displacements[6 * 3 + 2] < 0.0,
             "随动压力压缩应使顶面下移并因横向膨胀增大当前面积");
    NL_CHECK(fabs(reaction_sum - 1.0 * area_ratio) < 1.0e-5,
             "随动压力反力应等于压力乘当前顶面面积");
    NL_CHECK(fabs(reaction_sum - 1.0) > 1.0e-3,
             "随动压力结果应区别于按参考面积的死载荷结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(node_input, sizeof(node_input),
             "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
             "*STEP,NLGEOM\n*STATIC\n0.5,1.,1.e-6,0.5\n"
             "*DLOAD\n1,P2NP,9\n*BOUNDARY\n9,2,2,-1.\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
             cube_mesh_node9);
    status = run_nl_case("nl_follower_pressure_p2np.inp", node_input,
                         &model, &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(fabs(result.displacements[8 * 3 + 1] + 1.0) < 1.0e-12,
             "NLGEOM P2NP 引用节点应保持指定位移 -1");
    {
        double node_displacements[8 * 3];

        for (i = 0; i < 8 * 3; ++i) {
            node_displacements[i] = result.displacements[i];
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(direct_input, sizeof(direct_input),
                 "%s*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                 "*BOUNDARY\nX0,1,1\nY0,2,2\nZ0,3,3\n"
                 "*STEP,NLGEOM\n*STATIC\n0.5,1.,1.e-6,0.5\n"
                 "*DLOAD\n1,P2,-1.\n"
                 "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n",
                 cube_mesh_node9);
        status = run_nl_case("nl_follower_pressure_p2.inp", direct_input,
                             &model, &spec, &result, &error);
        NL_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 8 * 3; ++i) {
            double difference =
                fabs(result.displacements[i] - node_displacements[i]);
            if (difference > max_difference) {
                max_difference = difference;
            }
        }
        NL_CHECK(max_difference < 1.0e-10,
                 "NLGEOM P2NP 节点驱动压力应与等效 P2 压力位移一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
