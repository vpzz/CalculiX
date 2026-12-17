#include "test_dynamics_common.h"

/*
 * 检查预载后第二动力分析步 *BOUNDARY,OP=NEW：预载静力步使用原约束快照，
 * OP=NEW 释放预载指定位移自由度后动力初态取预载位移并按新约束自由振动。
 */
void test_boundary_op_dynamics(void)
{
    static const char *const text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES2\n2,1,3\n"
        "*ELEMENT,TYPE=MASS,ELSET=M1\n3,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=M2\n4,3\n"
        "*SPRING,ELSET=ES1\n100.\n*SPRING,ELSET=ES2\n400.\n"
        "*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
        "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n"
        "*STEP\n*STATIC\n*BOUNDARY\n3,2,2,-0.5\n*END STEP\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.05\n"
        "*BOUNDARY,OP=NEW\n1,1,6\n2,1,1\n2,2,2\n2,3,3\n3,1,1\n3,3,3\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected;
    double tolerance;
    int status;

    status = run_dyn_case("bop_dynamics.inp", text, &model, &spec, &result,
                          &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    expected = -0.5 * cos(20.0 * 0.05);
    tolerance = 2.0e-3 * fabs(expected);
    DYN_REQUIRE(result.dynamic_output_count > 1,
                "动力结果应包含多个输出快照");
    DYN_CHECK(fabs(result.dynamic_displacements[13] + 0.5) < 1.0e-4,
              "动力首快照应接近预载快照指定位移 -0.5");
    DYN_CHECK(fabs(result.displacements[7] - expected) <= tolerance,
              "OP=NEW 释放自由度后末态响应应为 -0.5*cos(20*0.05)");
    DYN_CHECK(spec.preload_constraint_count == 3 &&
                  spec.preload_constraints != NULL &&
                  spec.preload_constraints[2].node_index == 2 &&
                  (spec.preload_constraints[2].dof_mask & 0x2U) != 0 &&
                  spec.preload_constraints[2].prescribed[1] == -0.5 &&
                  model.constraint_count == 3 &&
                  model.constraints[2].node_index == 2 &&
                  (model.constraints[2].dof_mask & 0x2U) == 0 &&
                  (model.constraints[1].dof_mask & 0x2U) != 0,
              "预载约束快照应保留节点 3 原指定位移而模型已替换为 OP=NEW 约束");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
