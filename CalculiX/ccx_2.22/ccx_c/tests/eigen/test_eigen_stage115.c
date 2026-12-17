#include "test_eigen_common.h"

/* 检查 C3D8I 一致质量模态频率与 Euler-Bernoulli 解析值及模态 RF 数组。 */
void test_stage115_c3d8i_frequency(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,4,0\n2,0,0,0\n3,5,0,0\n4,5,4,0\n"
        "5,0,4,1\n6,0,0,1\n7,5,0,1\n8,5,4,1\n"
        "9,10,0,0\n10,10,4,0\n11,10,0,1\n12,10,4,1\n"
        "13,15,0,0\n14,15,4,0\n15,15,0,1\n16,15,4,1\n"
        "17,20,0,0\n18,20,4,0\n19,20,0,1\n20,20,4,1\n"
        "*NSET,NSET=LEFT\n1,2,5,6\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,4,3,9,10,8,7,11,12\n"
        "3,10,9,13,14,12,11,15,16\n4,14,13,17,18,16,15,19,20\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nLEFT,1,3\n*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=LEFT\nRF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double expected = 3.516015266 / (2.0 * 3.14159265358979323846) *
                      sqrt(1000.0 * (4.0 / 12.0) /
                           (1.0 * 4.0 * 20.0 * 20.0 * 20.0 * 20.0));
    double reaction = 0.0;
    int status;
    int i;
    int has_internal = 0;

    status = run_eigen_case("stage115_c3d8i_freq.inp", input, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1, "单模态请求应返回一个 C3D8I 模态");
    EIGEN_CHECK(fabs(result.frequencies[0] - expected) < 0.08 * expected,
                "C3D8I 悬臂板首阶频率应与 Euler-Bernoulli 解析值接近");
    EIGEN_CHECK(model.node_count == 32 &&
                    ccx_model_output_node_count(&model) == 20 &&
                    result.mode_results != NULL &&
                    result.mode_results[0].internal_forces != NULL &&
                    result.mode_results[0].reactions != NULL,
                "C3D8I 频率模型内部节点/输出计数或模态 RF 数组错误");
    for (i = 0; i < model.node_count; ++i) {
        if (model.nodes[i].internal &&
            fabs(result.mode_shapes[i * 6]) +
                    fabs(result.mode_shapes[i * 6 + 1]) +
                    fabs(result.mode_shapes[i * 6 + 2]) > 1.0e-12) {
            has_internal = 1;
        }
    }
    EIGEN_CHECK(has_internal, "C3D8I 模态振型应包含内部不协调模式分量");
    for (i = 0; i < 4; ++i) {
        int node = (int[]){0, 1, 4, 5}[i];
        reaction += fabs(result.mode_results[0].internal_forces[node * 3]) +
                    fabs(result.mode_results[0].internal_forces[node * 3 + 1]) +
                    fabs(result.mode_results[0].internal_forces[node * 3 + 2]);
    }
    EIGEN_CHECK(reaction > 1.0e-8,
                "模态 RF 数组应在约束节点包含非零反力");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
