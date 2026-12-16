#include "test_structures_common.h"

/*
 * 检查线性静力全固定零自由方程模型的位移、反力与求解安全性。
 * 覆盖 SPRING2/SPRINGA/SPRING1 全部活动自由度固定并施加非零指定位移、
 * 固定自由度上的集中载荷反力，以及全固定 C3D8 实体单轴应变解析解。
 */
void test_zero_free_linear_static(void)
{
    static const char *const spring2 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n"
        "*SPRING,ELSET=EALL\n1,1\n10.\n"
        "*STEP\n*STATIC\n*BOUNDARY\n2,1,1,2.\n2,2,2,3.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring2_load =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n"
        "*SPRING,ELSET=EALL\n1,1\n10.\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,5.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const springa =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP\n*STATIC\n*BOUNDARY\n2,1,1,2.\n2,2,2,3.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const spring1 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n2,2,3\n"
        "*SPRING,ELSET=EALL\n1\n10.\n"
        "*STEP\n*STATIC\n*BOUNDARY\n2,1,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const solid =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=X1\n2,3,6,7\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\nX0,1,3\nX1,2,3\n"
        "*STEP\n*STATIC\n*BOUNDARY\nX1,1,1,0.1\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n"
        "*EL PRINT\nS,E\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double lambda;
    double mu;
    double sigma_xx;
    double sigma_yy;
    double face_force;
    ccx_int left_nodes[4] = {0, 3, 4, 7};
    ccx_int right_nodes[4] = {1, 2, 5, 6};
    int i;
    int status;

    status = run_structure_case("zero_free_spring2.inp", spring2, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 0,
                 "SPRING2 全固定模型自由方程数应为 0");
    STRUCT_CHECK(fabs(result.displacements[3] - 2.0) < 1.0e-12 &&
                     fabs(result.displacements[4] - 3.0) < 1.0e-12 &&
                     fabs(result.displacements[5]) < 1.0e-14,
                 "SPRING2 指定位移应写入节点 2 位移且其余分量为零");
    STRUCT_CHECK(fabs(result.reactions[0] + 20.0) < 1.0e-10 &&
                     fabs(result.reactions[3] - 20.0) < 1.0e-10 &&
                     fabs(result.reactions[4]) < 1.0e-12 &&
                     fabs(result.reactions[5]) < 1.0e-12,
                 "SPRING2 全固定反力应为节点 1 fx=-20、节点 2 fx=20");
    STRUCT_CHECK(result.max_free_residual == 0.0 &&
                     result.increment_count == 1,
                 "零自由方程线性静力应直接完成单增量且残差为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("zero_free_spring2_load.inp", spring2_load,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 0 &&
                     fabs(result.displacements[3]) < 1.0e-14 &&
                     fabs(result.reactions[3] + 5.0) < 1.0e-10 &&
                     fabs(result.reactions[0]) < 1.0e-12,
                 "全固定弹簧上集中载荷应由固定节点反力平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("zero_free_springa.inp", springa, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 0 &&
                     fabs(result.reactions[0] + 20.0) < 1.0e-10 &&
                     fabs(result.reactions[3] - 20.0) < 1.0e-10 &&
                     fabs(result.reactions[4]) < 1.0e-10 &&
                     fabs(result.reactions[5]) < 1.0e-10,
                 "SPRINGA 全固定非零边界反力应满足 ±20 平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("zero_free_spring1.inp", spring1, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(result.free_dof_count == 0 &&
                     fabs(result.displacements[3] - 1.0) < 1.0e-12 &&
                     fabs(result.reactions[3] - 10.0) < 1.0e-10,
                 "SPRING1 全固定非零指定位移应给出 k*u=10 反力");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("zero_free_solid.inp", solid, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 0.6));
    mu = 1000.0 / (2.0 * 1.3);
    sigma_xx = (lambda + 2.0 * mu) * 0.1;
    sigma_yy = lambda * 0.1;
    face_force = sigma_xx * 0.25;
    STRUCT_CHECK(result.free_dof_count == 0,
                 "全固定 C3D8 实体自由方程数应为 0");
    STRUCT_CHECK(fabs(result.displacements[1 * 3] - 0.1) < 1.0e-12 &&
                     fabs(result.displacements[0]) < 1.0e-14 &&
                     fabs(result.displacements[2 * 3 + 1]) < 1.0e-14,
                 "全固定实体位移应为指定 x 节点 0.1、其余节点与分量零");
    STRUCT_CHECK(fabs(result.element_stress[0] - sigma_xx) < 1.0e-8 &&
                     fabs(result.element_stress[1] - sigma_yy) < 1.0e-8 &&
                     fabs(result.element_stress[2] - sigma_yy) < 1.0e-8 &&
                     fabs(result.element_strain[0] - 0.1) < 1.0e-12 &&
                     fabs(result.element_strain[1]) < 1.0e-12,
                 "全固定实体积分点应力应变应等于单轴应变解析值");
    for (i = 0; i < 4; ++i) {
        STRUCT_CHECK(fabs(result.reactions[left_nodes[i] * 3] +
                          face_force) < 1.0e-7 &&
                         fabs(result.reactions[right_nodes[i] * 3] -
                              face_force) < 1.0e-7,
                     "全固定实体两侧节点 x 反力应为 ±σxx*A/4");
        STRUCT_CHECK(fabs(fabs(result.reactions[right_nodes[i] * 3 + 1]) -
                          sigma_yy * 0.25) < 1.0e-7,
                     "全固定实体 y 反力幅值应等于约束泊松应力合力/4");
    }
    STRUCT_CHECK(fabs(result.reactions[0] + result.reactions[1 * 3]) <
                     1.0e-7 &&
                     fabs(result.reactions[0] + face_force) < 1.0e-7,
                 "全固定实体节点 1 反力应为 -σxx*A/4");
    STRUCT_CHECK(result.max_free_residual == 0.0,
                 "全固定实体线性静力残差应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
