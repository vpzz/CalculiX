#include "test_nlgeom_common.h"

/*
 * 检查零自由方程非线性静力 SPRING2/SPRING1 全固定模型。
 * SPRING2 覆盖官方 spring7 构型：所有活动自由度被固定/指定，自由方程数为 0，
 * 指定非零位移写入节点位移，弹簧内力与节点反力满足 ±20 平衡，输出 DAT 反力块；
 * SPRING1 非线性曲线覆盖全固定零自由方程下的曲线求值、历史与反力提交。
 */
void test_nlgeom_zero_free_spring(void)
{
    static const char *const spring7 =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING2,ELSET=EALL\n1,1,2\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n"
        "*SPRING,ELSET=EALL\n1,1\n10.\n"
        "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n2,1,1,2.\n2,2,2,3.\n"
        "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n";
    static const char *const spring1_nl =
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=EALL\n1,2\n"
        "*BOUNDARY\n2,2,3\n"
        "*SPRING,ELSET=EALL,NONLINEAR\n1\n0.,0.\n10.,1.\n100.,20.\n"
        "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\n2,1,1,0.5\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char path[1100];
    int status;

    status = run_nl_case("stage56_spring7.inp", spring7, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 0 && result.is_nonlinear == 1,
             "spring7 全固定非线性静力自由方程数应为 0");
    NL_CHECK(result.increment_count == 1 && result.iteration_count == 0 &&
                 result.max_free_residual == 0.0,
             "零自由方程非线性静力应单增量直接完成且残差为零");
    NL_CHECK(result.history_count == 1 &&
                 result.history_increments[0] == 1 &&
                 fabs(result.history_times[0] - 1.0) < 1.0e-12 &&
                 result.history_iterations[0] == 1 &&
                 result.history_residuals[0] == 0.0,
             "零自由方程非线性静力应记录单增量历史");
    NL_CHECK(fabs(result.displacements[1 * 3] - 2.0) < 1.0e-12 &&
                 fabs(result.displacements[1 * 3 + 1] - 3.0) < 1.0e-12 &&
                 fabs(result.displacements[1 * 3 + 2]) < 1.0e-14 &&
                 fabs(result.displacements[0]) < 1.0e-14,
             "SPRING2 指定位移应写入节点位移并保持其余分量为零");
    NL_CHECK(fabs(result.reactions[0] + 20.0) < 1.0e-10 &&
                 fabs(result.reactions[3] - 20.0) < 1.0e-10 &&
                 fabs(result.reactions[1]) < 1.0e-12 &&
                 fabs(result.reactions[4]) < 1.0e-12 &&
                 fabs(result.reactions[2]) < 1.0e-12 &&
                 fabs(result.reactions[5]) < 1.0e-12,
             "SPRING2 全固定反力应为节点 1 fx=-20、节点 2 fx=20 且其余为零");
    NL_CHECK(result.free_dof_count == 0 && result.element_ip_offset != NULL &&
                 result.element_ip_count[0] == 0,
             "弹簧单元不应产生积分点结果数组");
    snprintf(base, sizeof(base), "%s/stage56_spring7", g_nl_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    NL_CHECK(file_contains(path, "forces (fx,fy,fz) for set NALL and time"),
             "全固定非线性静力 DAT 应写出反力块标题");
    NL_CHECK(file_contains(path, "1 -2.000000E+01") &&
                 file_contains(path, "2  2.000000E+01"),
             "全固定非线性静力 DAT 反力块应输出 ±20");
    snprintf(path, sizeof(path), "%s.sta", base);
    NL_CHECK(file_contains(path, "STEP") && file_contains(path, "1.000000E+00"),
             "全固定非线性静力 STA 应记录完成增量时间");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_nl_case("stage56_spring1_nl.inp", spring1_nl, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 0 &&
                 fabs(result.displacements[1 * 3] - 0.5) < 1.0e-12 &&
                 fabs(result.reactions[1 * 3] - 5.0) < 1.0e-9,
             "全固定非线性 SPRING1 应按曲线给出位移 0.5 与反力 5");
    NL_CHECK(result.increment_count == 1 && result.max_free_residual == 0.0 &&
                 result.history_count == 1,
             "全固定非线性弹簧应直接单增量完成并记录历史");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查全固定零自由方程实体的几何非线与材料非线性静力解析结果。
 * 几何非线性覆盖 C3D8 全约束单轴应变 StVK 解析反力；
 * 材料非线性覆盖高屈服 J2 模型与线性静力结果一致且自由方程数为 0。
 */
void test_nlgeom_zero_free_solid_and_material(void)
{
    static const char *const solid_base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*NSET,NSET=X0\n1,4,5,8\n"
        "*NSET,NSET=X1\n2,3,6,7\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
    char input[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double lambda = 1000.0 * 0.3 / ((1.0 + 0.3) * (1.0 - 0.6));
    double mu = 1000.0 / (2.0 * 1.3);
    double green_strain = 0.5 * (1.1 * 1.1 - 1.0);
    double second_pk = (lambda + 2.0 * mu) * green_strain;
    double nl_face_force = second_pk * 1.1 * 0.25;
    double nl_side_force = lambda * green_strain * 0.25;
    double linear_face_force = (lambda + 2.0 * mu) * 0.1 * 0.25;
    int i;
    int status;

    snprintf(input, sizeof(input), "%s%s", solid_base,
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*BOUNDARY\nX0,1,3\nX1,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\nX1,1,1,0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n");
    status = run_nl_case("stage56_solid_nl.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 0 && result.is_nonlinear == 1 &&
                 result.increment_count == 1 && result.iteration_count == 0 &&
                 result.max_free_residual == 0.0,
             "全固定几何非线性实体应零自由方程单增量直接完成");
    NL_CHECK(fabs(result.displacements[1 * 3] - 0.1) < 1.0e-12 &&
                 fabs(result.displacements[0]) < 1.0e-14 &&
                 fabs(result.displacements[2 * 3 + 1]) < 1.0e-14,
             "全固定几何非线性实体应保持指定位移场");
    for (i = 0; i < 4; ++i) {
        ccx_int left = (i == 0) ? 0 : (i == 1) ? 3 : (i == 2) ? 4 : 7;
        ccx_int right = (i == 0) ? 1 : (i == 1) ? 2 : (i == 2) ? 5 : 6;

        NL_CHECK(fabs(result.reactions[left * 3] + nl_face_force) <
                     1.0e-6 &&
                     fabs(result.reactions[right * 3] - nl_face_force) <
                         1.0e-6,
                 "全固定 StVK 实体 x 反力应等于 F*S*A/4 解析值");
        NL_CHECK(fabs(fabs(result.reactions[right * 3 + 1]) -
                      nl_side_force) < 1.0e-6 &&
                     fabs(fabs(result.reactions[right * 3 + 2]) -
                          nl_side_force) < 1.0e-6,
                 "全固定 StVK 实体侧向反力应等于 λ*Exx*A/4 解析值");
    }
    NL_CHECK(fabs(result.reactions[0] + result.reactions[1 * 3]) < 1.0e-7,
             "全固定 StVK 实体两端反力应等值反向");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(input, sizeof(input),
             "%s*PLASTIC\n1.e9,0.\n%s", solid_base,
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*BOUNDARY\nX0,1,3\nX1,2,3\n"
             "*STEP\n*STATIC\n*BOUNDARY\nX1,1,1,0.1\n"
             "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n");
    status = run_nl_case("stage56_solid_plastic.inp", input, &model, &spec,
                         &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 0 && result.is_material_nonlinear == 1 &&
                 result.is_nonlinear == 1 &&
                 result.increment_count == 1 && result.max_free_residual == 0.0,
             "全固定材料非线性实体应零自由方程单增量直接完成");
    NL_CHECK(fabs(result.displacements[1 * 3] - 0.1) < 1.0e-12 &&
                 fabs(result.reactions[0] + linear_face_force) < 1.0e-6 &&
                 fabs(result.reactions[1 * 3] - linear_face_force) < 1.0e-6,
             "高屈服全固定材料非线性实体应等同线弹性解析反力");
    NL_CHECK(result.history_count == 1 && result.history_iterations[0] == 1 &&
                 result.history_residuals[0] == 0.0,
             "全固定材料非线性应记录单增量历史和零残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查全固定零自由方程接触非线性静力模型。
 * 全部节点自由度固定，从节点在分析步内指定向主面压入 1e-4；
 * 线性罚接触应激活、间隙 -1e-4、压力 100，且不因零自由方程越界或奇异。
 */
void test_nlgeom_zero_free_contact(void)
{
    static const char *const input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*NSET,NSET=NSIDE\n5,6,7,8,9,10,11,12,13,14,15,16\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n"
        "2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*BOUNDARY\n"
        "1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "5,3,3\n6,3,3\n7,3,3\n8,3,3\n"
        "5,1,2\n6,1,2\n7,1,2\n8,1,2\n"
        "9,1,2\n10,1,2\n11,1,2\n12,1,2\n"
        "13,1,3\n14,1,3\n15,1,3\n16,1,3\n"
        "*STEP\n*STATIC\n"
        "*BOUNDARY\n"
        "9,3,3,-1.e-4\n10,3,3,-1.e-4\n"
        "11,3,3,-1.e-4\n12,3,3,-1.e-4\n"
        "*NODE PRINT,NSET=NSLAV\nU\n"
        "*CONTACT PRINT\nCSTR\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int i;
    int status;

    status = run_nl_case("stage56_contact_zero_free.inp", input, &model,
                         &spec, &result, &error);
    NL_REQUIRE(status == CCX_OK, error.message);
    NL_CHECK(result.free_dof_count == 0 && result.is_nonlinear == 1 &&
                 result.is_contact_nonlinear == 1 &&
                 result.increment_count == 1 && result.max_free_residual == 0.0,
             "全固定接触模型应零自由方程单增量直接完成");
    NL_CHECK(result.contact_status_count == 4,
             "全固定接触模型应写出四条从节点接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *contact = &result.contact_statuses[i];

        NL_CHECK(contact->active == 1 && contact->stick == 1 &&
                     fabs(contact->gap + 1.0e-4) < 1.0e-9 &&
                     fabs(contact->pressure - 100.0) < 1.0e-6,
                 "全固定接触从节点应激活且间隙 -1e-4、压力 100");
    }
    for (i = 0; i < 4; ++i) {
        NL_CHECK(fabs(result.displacements[(9 + i - 1) * 3 + 2] + 1.0e-4) <
                     1.0e-10,
                 "全固定接触从节点竖向位移应等于指定位移 -1e-4");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
