#include "test_eigen_common.h"

/* 两弹簧对地串联节点与两集中质量模型，用于预载边界替换模态测试。 */
static const char *const bop_eigen_model =
    "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n"
    "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n"
    "*ELEMENT,TYPE=SPRINGA,ELSET=ES2\n2,1,3\n"
    "*ELEMENT,TYPE=MASS,ELSET=M1\n3,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=M2\n4,3\n"
    "*SPRING,ELSET=ES1\n100.\n*SPRING,ELSET=ES2\n400.\n"
    "*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
    "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n";

/*
 * 检查预载后第二频率分析步 *BOUNDARY,OP=NEW：预载解仍使用原约束快照，
 * 频率使用清除重设后的约束；并验证与 *EQUATION,REMOVE 组合时方程和
 * 约束快照均独立。
 */
void test_boundary_op_eigen(void)
{
    static const char *const basic_text =
        "*STEP\n*STATIC\n*BOUNDARY\n3,2,2\n*CLOAD\n2,2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n"
        "*BOUNDARY,OP=NEW\n1,1,6\n2,1,1\n2,2,2\n2,3,3\n3,1,1\n3,3,3\n"
        "*END STEP\n";
    static const char *const remove_text =
        "*EQUATION\n2\n3,2,1.,2,2,-1.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,2,100.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n"
        "*EQUATION,REMOVE\n3,2\n"
        "*BOUNDARY,OP=NEW\n1,1,6\n2,1,1\n2,2,2\n2,3,3\n3,1,1\n3,3,3\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    size_t i;
    int status;

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", bop_eigen_model,
                           basic_text) < (int)sizeof(text),
                  "构造边界替换模态输入失败");
    status = run_eigen_case("bop_eigen_basic.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "OP=NEW 固定节点 2 后应仅剩节点 3 一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 400.0) < 1.0e-8,
                "第二分析步频率应按 OP=NEW 后仅节点 3 自由的约束计算");
    EIGEN_CHECK(result.has_preload_result &&
                    fabs(result.preload_result.displacements[4] - 1.0) <
                        1.0e-12 &&
                    fabs(result.preload_result.reactions[1] + 100.0) <
                        1.0e-9,
                "预载解应仍使用 OP=NEW 前固定节点 3 的原始约束快照");
    EIGEN_CHECK(spec.preload_constraint_count == 3 &&
                    spec.preload_constraints != NULL &&
                    model.constraint_count == 3 &&
                    model.constraints[2].node_index == 2 &&
                    (model.constraints[2].dof_mask & 0x2U) == 0 &&
                    (model.constraints[1].dof_mask & 0x2U) != 0,
                "模型约束应替换为 OP=NEW 后集合而快照保留原约束");
    for (i = 0; i < (size_t)spec.preload_constraint_count; ++i) {
        if (spec.preload_constraints[i].node_index == 2) {
            EIGEN_CHECK((spec.preload_constraints[i].dof_mask & 0x2U) != 0,
                        "预载约束快照应包含节点 3 原 y 向固定");
        }
    }
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    EIGEN_REQUIRE(snprintf(text, sizeof(text), "%s%s", bop_eigen_model,
                           remove_text) < (int)sizeof(text),
                  "构造方程移除与边界替换模态输入失败");
    status = run_eigen_case("bop_eigen_remove.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(result.mode_count == 1,
                  "移除方程并 OP=NEW 后应仅剩节点 3 一个模态");
    EIGEN_CHECK(fabs(result.eigenvalues[0] - 400.0) < 1.0e-8 &&
                    model.equation_count == 0 &&
                    spec.preload_equation_count == 1,
                "第二分析步应使用移除方程后的约束与自由方程");
    EIGEN_CHECK(result.has_preload_result &&
                    fabs(result.preload_result.displacements[4] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.displacements[7] - 0.2) <
                        1.0e-12 &&
                    fabs(result.preload_result.reactions[1] + 100.0) <
                        1.0e-9,
                "预载结果应保持原方程与原约束快照的解析解");
    EIGEN_CHECK(spec.preload_constraint_count == 3 &&
                    (spec.preload_constraints[1].node_index == 1) &&
                    (spec.preload_constraints[1].dof_mask & 0x2U) == 0 &&
                    (model.constraints[1].dof_mask & 0x2U) != 0,
                "方程移除与 OP=NEW 组合时约束快照应与当前模型独立");
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
