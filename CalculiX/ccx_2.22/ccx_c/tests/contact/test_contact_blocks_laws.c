#include "test_contact_common.h"

/*
 * 测试无摩擦双立方体压缩接触的位移、间隙、压力和反力。
 */
void test_contact_normal_block(void)
{
    char text[16384];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    double expected_pressure = 10.0 / CT_STACK_TOTAL_AREA;
    double expected_overclosure = expected_pressure / 1000000.0;
    double compression = 10.0 / CT_STACK_EFF_MODULUS;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造法向接触块输入失败");
    status = run_contact_case("ct_normal_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "法向接触块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.is_material_nonlinear == 0,
             "法向接触结果应标记接触非线性");
    CT_CHECK(result.contact_status_count == 4,
             "四个从节点应写出四条接触状态");
    check_all_contact_active(&result, "全部从节点应保持激活接触");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->gap + expected_overclosure) < 1.0e-9 &&
                     fabs(state->pressure - expected_pressure) < 1.0e-6 &&
                     fabs(state->slave_area - CT_STACK_NODE_AREA) < 1.0e-12,
                 "节点从面代表面积 0.75 下间隙/压力应满足 10/(3k) 和 10/3");
        CT_CHECK(vector_length(state->traction) < 1.0e-8,
                 "无摩擦接触切向应力应为零");
        CT_CHECK(state->stick == 1 && state->slip == 0.0,
                 "无摩擦接触应标记粘着且无滑移");
    }
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + compression +
                  expected_overclosure) < 1.0e-7,
             "从节点竖向位移应为单块压缩加接触过盈");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 2.0 * compression +
                  expected_overclosure) < 1.0e-7,
             "顶部节点竖向位移应为两块压缩加接触过盈");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5,
             "底部固定面竖向反力总和应为 10");
    CT_CHECK(result.max_free_residual < 1.0e-6 &&
                 result.increment_count >= 10 && result.iteration_count > 0,
             "接触增量求解应满足残差并完成多个增量");
    CT_CHECK(fabs(result.reactions[4 * 3 + 2]) < 1.0e-7,
             "无摩擦接触主面自由节点的竖向反力应为零");
    snprintf(path, sizeof(path), "%s/ct_normal_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_CHECK(status == CCX_OK, "接触结果文件应能写出");
    snprintf(path, sizeof(path), "%s/ct_normal_out.dat", g_ct_workdir);
    CT_CHECK(file_contains(path, "contact status") &&
                 file_contains(path, "pressure"),
             "接触 DAT 应包含接触状态表");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 HARD 压力-过盈行为按默认 50 倍弹性模量罚刚度求解。
 */
void test_contact_hard_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n";
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 HARD 接触块输入失败");
    status = run_contact_case("ct_hard_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "HARD 接触应写出四条从节点状态");
    check_all_contact_active(&result, "HARD 接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - 10.0 / CT_STACK_TOTAL_AREA) < 1.0e-6 &&
                     fabs(state->gap + 10.0 /
                                      (CT_STACK_TOTAL_AREA * 50000.0)) <
                         1.0e-8,
                 "HARD 接触应以 50E 罚刚度给出压力 10/3 与间隙");
    }
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "HARD 接触反力应平衡且满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试指数压力-过盈接触关系 p = p0*exp(-beta*g)，beta = ln(100)/c0。
 */
void test_contact_exponential_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
        "1.e-4,0.01\n";
    double beta = log(100.0) / 1.0e-4;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造指数接触块输入失败");
    status = run_contact_case("ct_exponential_block.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4,
             "指数接触应写出四条从节点状态");
    check_all_contact_active(&result, "指数接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double expected_pressure = 10.0 / CT_STACK_TOTAL_AREA;
        double expected_gap = -log(expected_pressure / 0.01) / beta;
        CT_CHECK(fabs(state->pressure - expected_pressure) < 1.0e-6 &&
                     fabs(state->gap - expected_gap) < 1.0e-8,
                 "指数接触压力和间隙应满足压力 10/3 与压力-过盈曲线");
        CT_CHECK(fabs(state->pressure -
                      0.01 * exp(-beta * state->gap)) < 1.0e-6,
                 "指数接触压力应等于 p0*exp(-beta*g)");
    }
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "指数接触反力应平衡且满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试粘着摩擦接触块的压力分布、切向应力和整体反力。
 */
void test_contact_friction_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *boundary =
        "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
        "*FRICTION\n0.5,10000.\n";
    double pressure_sum = 0.0;
    double traction_sum = 0.0;
    double reaction_x = 0.0;
    double reaction_z = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    {
        char custom[16384];
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        CT_REQUIRE(strlen(custom) < sizeof(text), "摩擦接触输入过长");
        memcpy(text, custom, strlen(custom) + 1);
    }
    status = run_contact_case("ct_friction_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "粘着摩擦接触块应求解成功");
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "摩擦接触应产生四条状态");
    check_all_contact_active(&result, "摩擦接触从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(state->stick == 1 && fabs(state->slip) < 1.0e-12,
                 "未超过摩擦容量时应粘着且滑移为零");
        CT_CHECK(state->pressure > 0.0 &&
                     fabs(state->pressure + state->gap * 100000.0) < 1.0e-6 &&
                     fabs(state->slave_area - CT_STACK_NODE_AREA) < 1.0e-12,
                 "接触压力应满足线性压力-过盈关系并保留节点面积 0.75");
        pressure_sum += state->pressure * CT_STACK_NODE_AREA;
        traction_sum += state->traction[0] * CT_STACK_NODE_AREA;
    }
    CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-5,
             "四个从节点压力合力应为 10");
    CT_CHECK(fabs(traction_sum + 1.0) < 1.0e-5,
             "物理切向接触应力合力应平衡 1 的水平载荷");
    for (i = 0; i < 8; ++i) {
        reaction_x += result.reactions[i * 3 + 0];
        reaction_z += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-5 &&
                 fabs(reaction_z - 10.0) < 1.0e-5,
             "固定底面反力应平衡水平和竖向载荷");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "摩擦接触求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试绑定双立方体压缩的位移连续性和反力平衡。
 */
void test_tie_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *tie =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tie, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造绑定块输入失败");
    status = run_contact_case("ct_tie_block.inp", text, &model, &spec, &result,
                              &error);
    CT_REQUIRE(status == CCX_OK, "绑定双立方体应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 0,
             "绑定结果应标记接触非线性且没有接触对状态");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007428571) < 1.0e-5,
             "绑定从节点竖向位移应接近整体压缩解析值");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.014857142) < 1.0e-5,
             "绑定顶部节点位移应接近总高度压缩解析值");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] -
                  result.displacements[4 * 3 + 2]) < 1.0e-5,
             "绑定从节点与主面节点竖向位移应连续");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-5,
             "绑定块反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *TIE,ADJUST=YES：初始有间隙的从面在零外载下被拉到主面投影位置。
 */
void test_tie_adjust_block(void)
{
    const char *input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,1.02\n10,1,0,1.02\n11,1,1,1.02\n12,0,1,1.02\n"
        "13,0,0,2.02\n14,1,0,2.02\n15,1,1,2.02\n16,0,1,2.02\n"
        "*NSET,NSET=NSLAV\n9,10,11,12\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.05,ADJUST=YES\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_tie_adjust.inp", input, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.tie_count == 1 && model.ties[0].adjust == 1,
             "*TIE,ADJUST=YES 应正确解析");
    for (i = 0; i < 4; ++i) {
        CT_CHECK(fabs(result.displacements[(8 + i) * 3 + 2] + 0.02) <
                     1.0e-6,
                 "ADJUST=YES 应从节点拉向主面投影点");
        CT_CHECK(fabs(result.displacements[(12 + i) * 3 + 2] + 0.02) <
                     1.0e-6,
                 "ADJUST=YES 时从面整体随绑定移动");
    }
    CT_CHECK(result.max_free_residual < 1.0e-6,
             "ADJUST=YES 绑定解应满足平衡残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试接触与几何非线性组合的大变形压缩。
 */
void test_contact_nlgeom_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_top = -2.0 * 100.0 / 1346.153846153846 - 1.0e-4;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, ",NLGEOM",
                                "0.05,1.,1e-6,0.05\n", "NTOP,3,-25.\n"),
               "构造几何非线性接触输入失败");
    status = run_contact_case("ct_nlgeom_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "几何非线性接触块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.increment_count >= 20,
             "几何非线性接触应完成多个增量");
    CT_CHECK(result.contact_status_count == 4,
             "几何非线性接触应有四条状态");
    check_all_contact_active(&result, "大变形压缩下接触应保持激活");
    {
        double height = 1.0 + result.displacements[12 * 3 + 2] -
                        result.displacements[8 * 3 + 2];
        double expected_area = (1.0 + 2.0 * height) / 4.0;
        double expected_pressure = 100.0 / (4.0 * expected_area);
        double expected_gap = -expected_pressure / 1.0e6;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->slave_area - expected_area) < 1.0e-7 &&
                         fabs(state->pressure - expected_pressure) < 1.0e-3 &&
                         fabs(state->gap - expected_gap) < 1.0e-7,
                     "大变形接触当前从节点面积、压力和过盈应满足线性罚关系");
        }
    }
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.08479220) < 1.0e-5,
             "大变形接触从节点位移应与当前面积试算基线一致");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] - linear_top) >
                 0.05 * fabs(linear_top),
             "大变形接触顶部位移应明显偏离小变形线性解");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.1695491) < 1.0e-5,
             "大变形接触顶部节点位移应与当前面积试算基线一致");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "大变形接触求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试接触与几何非线性、J2 塑性材料组合的压缩。
 */
void test_contact_plastic_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *elements =
        "*ELEMENT,TYPE=C3D8,ELSET=EBOT\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=ETOP\n2,9,10,11,12,13,14,15,16\n";
    const char *properties =
        "*MATERIAL,NAME=ELASTIC\n*ELASTIC\n200000.,0.3\n"
        "*MATERIAL,NAME=PLASTIC\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EBOT,MATERIAL=ELASTIC\n"
        "*SOLID SECTION,ELSET=ETOP,MATERIAL=PLASTIC\n";
    double reaction_sum = 0.0;
    double pressure_sum = 0.0;
    double area_sum = 0.0;
    double expected_pressure;
    double maximum_plastic = 0.0;
    ccx_int ip;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), elements,
                                CT_BOUNDARY_STACK, properties,
                                CT_CONTACT_NORMAL, ",NLGEOM",
                                "0.05,1.,1e-6,0.05\n", "NTOP,3,-125.0\n"),
               "构造接触塑性组合输入失败");
    status = run_contact_case("ct_plastic_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, "接触塑性组合块应求解成功");
    CT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                 result.is_contact_nonlinear == 1,
             "组合算例应同时标记材料、几何和接触非线性");
    CT_CHECK(result.contact_status_count == 4,
             "组合算例应有四条接触状态");
    check_all_contact_active(&result, "组合算例接触应保持激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        area_sum += result.contact_statuses[i].slave_area;
    }
    expected_pressure = 500.0 / area_sum;
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - expected_pressure) < 1.0e-3 &&
                     fabs(state->pressure + state->gap * 1.0e6) < 1.0e-3,
                 "组合算例接触压力应由当前从节点总面积和线性罚关系确定");
        pressure_sum += state->pressure * state->slave_area;
    }
    CT_CHECK(fabs(pressure_sum - 500.0) < 1.0e-3,
             "组合算例接触压力合力应为 500");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 500.0) < 1.0e-4,
             "组合算例底面反力总和应为 500");
    for (ip = result.element_ip_offset[1];
         ip < result.element_ip_offset[1] + result.element_ip_count[1]; ++ip) {
        if (result.element_equivalent_plastic_strain[ip] > maximum_plastic) {
            maximum_plastic = result.element_equivalent_plastic_strain[ip];
        }
    }
    CT_CHECK(maximum_plastic > 1.0e-5,
             "顶部塑性单元应产生非零等效塑性应变");
    CT_CHECK(result.max_free_residual < 1.0e-5,
             "接触塑性组合求解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *CLEARANCE 在位移控制压缩中把初始间隙目标设为指定值。
 */
void test_contact_clearance_block(void)
{
    const char *contact_clearance =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
    const char *clearance =
        "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.1\n";
    char text[16384];
    char contact[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double pressure_sum = 0.0;
    double reaction_sum = 0.0;
    double overclosure = (0.15 - 0.1) /
                         (1.0 + 2.0 * CT_STACK_TOTAL_AREA * 1000000.0 /
                                    CT_STACK_EFF_MODULUS);
    double expected_pressure = 1000000.0 * overclosure;
    double expected_force = CT_STACK_TOTAL_AREA * expected_pressure;
    double expected_displacement =
        -0.15 + expected_force / CT_STACK_EFF_MODULUS;
    ccx_int i;
    int status;

    snprintf(contact, sizeof(contact), "%s%s", contact_clearance, clearance);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
                        "*BOUNDARY\nNTOP,3,3,-0.15\n"
                        "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造 CLEARANCE 位移控制输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_clearance_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 4,
             "CLEARANCE 接触应写出四条从节点状态");
    check_all_contact_active(&result, "CLEARANCE 接触闭合后从节点应激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure - expected_pressure) < 1.0e-3 &&
                     fabs(state->gap + state->pressure / 1.0e6) < 1.0e-9,
                 "CLEARANCE 闭合后压力应满足线性罚关系和总面积解析值");
        pressure_sum += state->pressure * CT_STACK_NODE_AREA;
    }
    CT_CHECK(fabs(pressure_sum - expected_force) < 1.0e-3,
             "CLEARANCE 接触压力合力应符合两立方体串联解析值");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] - expected_displacement) <
                 1.0e-5,
             "0.1 初始间隙下界面节点位移应满足串联压缩解析值");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - expected_force) < 1.0e-3 &&
                 result.max_free_residual < 1.0e-6,
             "CLEARANCE 接触底面反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 PRESSURE-OVERCLOSURE=TIED 接触对按绑定罚函数约束两侧位移。
 */
void test_contact_tied_block(void)
{
    const char *tied =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tied, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TIED 接触块输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct_tied_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 0,
             "TIED 接触应标记接触非线性且不产生普通接触状态");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.007429635) < 1.0e-7 &&
                 fabs(result.displacements[4 * 3 + 2] + 0.007428571) < 1.0e-7,
             "TIED 接触两侧节点竖向位移应符合绑定罚函数解");
    CT_CHECK(fabs(result.displacements[8 * 3 + 2] -
                  result.displacements[4 * 3 + 2]) < 2.0e-6,
             "TIED 接触两侧节点竖向位移应连续");
    CT_CHECK(fabs(result.displacements[12 * 3 + 2] + 0.014857142) < 1.0e-5,
             "TIED 接触顶部节点位移应接近整体压缩解析值");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-5,
             "TIED 接触反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 TABULAR 单节点压力插值、端点外推、激活阈值和切线装配。
 */
void test_contact_tabular_law(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n"
        "10.,0.01\n"
        "40.,0.03\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force;
    double *tangent;
    ccx_int dof_count;
    ccx_int node;
    ccx_int diag_dof;
    double area;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TABULAR 规律测试输入失败");
    status = ct_build_contact_workspace("ct_tabular_law.inp", text, &model,
                                        &spec, &workspace, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    dof_count = (ccx_int)model.node_count * 6;
    force = (double *)calloc((size_t)dof_count, sizeof(*force));
    tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                               sizeof(*tangent));
    CT_REQUIRE(force != NULL && tangent != NULL, "分配接触法规测试数组失败");
    node = workspace.pairs[0].slave_nodes[0];
    diag_dof = node * 6 + 2;
    area = workspace.pairs[0].slave_areas[0];

    status = ct_assemble_at_gap(&workspace, 0, -0.02, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].gap + 0.02) < 1.0e-10 &&
                 fabs(workspace.pairs[0].trial[0].pressure - 25.0) < 1.0e-8,
             "TABULAR 中点过盈 0.02 应插值压力 25");
    CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                          (size_t)diag_dof] -
                  area * 1500.0) < 1.0e-6,
             "TABULAR 中点切线应为面积乘第二段斜率 1500");
    CT_CHECK(fabs(force[diag_dof] + area * 25.0) < 1.0e-9,
             "TABULAR 从节点法向力应为负压力乘面积");

    status = ct_assemble_at_gap(&workspace, 0, -1.0e-5, force, tangent,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - 0.01) < 1.0e-10 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * 1000.0) < 1.0e-6,
             "TABULAR 第一段压力 0.01 和切线 1000 应正确");

    status = ct_assemble_at_gap(&workspace, 0, -0.04, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].pressure - 40.0) < 1.0e-9 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof]) < 1.0e-10,
             "TABULAR 上端点外侧压力应保持常值且切线为零");

    status = ct_assemble_at_gap(&workspace, 0, 0.0002, force, tangent,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                 fabs(workspace.pairs[0].trial[0].gap - 0.0002) < 1.0e-10 &&
                 fabs(workspace.pairs[0].trial[0].pressure) < 1.0e-12 &&
                 fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof]) < 1.0e-10,
             "TABULAR 阈值内负过盈外推压力应保持端点常值 0");
    CT_CHECK(fabs(force[diag_dof]) < 1.0e-12,
             "TABULAR 端点外推零压力不产生法向力");

    status = ct_assemble_at_gap(&workspace, 0, 0.001, force, tangent, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                 workspace.pairs[0].trial[0].pressure == 0.0 &&
                 fabs(force[diag_dof]) < 1.0e-12,
             "TABULAR 超过 c0*sqrt(area) 阈值后应失活且无接触力");

    free(force);
    free(tangent);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 LINEAR 第二、第三字段的单节点压力、切线和激活阈值。
 */
void test_contact_linear_fields_law(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "1000000.,1.0,0.01\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force;
    double *tangent;
    ccx_int dof_count;
    ccx_int node;
    ccx_int diag_dof;
    double area;
    double pi = 3.14159265358979323846;
    double stiffness = 1000000.0;
    double tension = 1.0;
    double epsilon = tension * pi / stiffness;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 LINEAR 字段规律测试输入失败");
    status = ct_build_contact_workspace("ct_linear_fields_law.inp", text,
                                        &model, &spec, &workspace, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    dof_count = (ccx_int)model.node_count * 6;
    force = (double *)calloc((size_t)dof_count, sizeof(*force));
    tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                               sizeof(*tangent));
    CT_REQUIRE(force != NULL && tangent != NULL, "分配线性字段测试数组失败");
    node = workspace.pairs[0].slave_nodes[0];
    diag_dof = node * 6 + 2;
    area = workspace.pairs[0].slave_areas[0];
    {
        double overclosure = 1.0e-5;
        double ratio = overclosure / epsilon;
        double factor = 0.5 + atan(ratio) / pi;
        double expected_pressure = stiffness * overclosure * factor;
        double expected_tangent =
            stiffness * (factor + ratio / (pi * (1.0 + ratio * ratio)));
        status = ct_assemble_at_gap(&workspace, 0, -overclosure, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     fabs(workspace.pairs[0].trial[0].pressure -
                          expected_pressure) < 1.0e-8,
                 "LINEAR 压缩侧压力应符合 arctan 张拉截断公式");
        CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * expected_tangent) < 1.0e-5,
                 "LINEAR 压缩侧切线应符合解析导数并乘面积");
        CT_CHECK(fabs(force[diag_dof] + area * expected_pressure) < 1.0e-8,
                 "LINEAR 从节点法向力应符合面积加权压力");
    }
    {
        double overclosure = -1.0e-5;
        double ratio = overclosure / epsilon;
        double factor = 0.5 + atan(ratio) / pi;
        double expected_pressure = stiffness * overclosure * factor;
        double expected_tangent =
            stiffness * (factor + ratio / (pi * (1.0 + ratio * ratio)));
        status = ct_assemble_at_gap(&workspace, 0, -overclosure, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     expected_pressure < 0.0 &&
                     fabs(workspace.pairs[0].trial[0].pressure -
                          expected_pressure) < 1.0e-8,
                 "LINEAR 张拉侧应产生负压力和有限张拉力");
        CT_CHECK(fabs(tangent[(size_t)diag_dof * (size_t)dof_count +
                              (size_t)diag_dof] -
                      area * expected_tangent) < 1.0e-5,
                 "LINEAR 张拉侧切线应符合解析导数");
    }
    {
        double threshold = 0.01 * sqrt(area);
        status = ct_assemble_at_gap(&workspace, 0, 0.5 * threshold, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                     workspace.pairs[0].trial[0].pressure < 0.0 &&
                     workspace.pairs[0].trial[0].pressure > -tension,
                 "LINEAR 显式 c0 阈值 c0*sqrt(area) 内正间隙保持张拉激活");
        status = ct_assemble_at_gap(&workspace, 0, 1.2 * threshold, force,
                                    tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(workspace.pairs[0].trial[0].active == 0 &&
                     workspace.pairs[0].trial[0].pressure == 0.0,
                 "LINEAR 超过 c0*sqrt(area) 阈值后应失活");
    }

    free(force);
    free(tangent);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *two_fields =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000000.,1.0\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    two_fields, "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造两字段 LINEAR 规律测试输入失败");
        status = ct_build_contact_workspace("ct_linear_default_c0.inp", text,
                                            &model, &spec, &workspace,
                                            &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        dof_count = (ccx_int)model.node_count * 6;
        force = (double *)calloc((size_t)dof_count, sizeof(*force));
        tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                   sizeof(*tangent));
        CT_REQUIRE(force != NULL && tangent != NULL,
                   "分配默认 c0 测试数组失败");
        area = workspace.pairs[0].slave_areas[0];
        {
            double threshold = 1.0e-3 * sqrt(area);
            status = ct_assemble_at_gap(&workspace, 0, 0.5 * threshold,
                                        force, tangent, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].trial[0].active == 1 &&
                         workspace.pairs[0].trial[0].pressure < 0.0,
                     "两字段 LINEAR 默认 c0=1e-3 阈值 c0*sqrt(area) 内激活");
            status = ct_assemble_at_gap(&workspace, 0, 1.2 * threshold,
                                        force, tangent, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].trial[0].active == 0,
                     "两字段 LINEAR 默认 c0 阈值外应失活");
        }
        free(force);
        free(tangent);
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 TABULAR 接触双立方体整分析：非线性表、线性等效表、摩擦、CLEARANCE
 * 和几何非线性路径。
 */
void test_contact_tabular_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *prefix =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n";
    double reaction_sum;
    double pressure_sum;
    double traction_sum;
    double reaction_x;
    double reaction_z;
    double expected_pressure = 11.215432435030603;
    double expected_force =
        CT_STACK_TOTAL_AREA * expected_pressure;
    double expected_displacement =
        -0.15 + expected_force / CT_STACK_EFF_MODULUS;
    ccx_int i;
    int status;

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n20.,0.01\n60.,0.03\n",
                 prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造非线性 TABULAR 块输入失败");
        status = run_contact_case("ct_tabular_block.inp", text, &model, &spec,
                                  &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 4 &&
                     result.is_contact_nonlinear == 1,
                 "TABULAR 块应写出四条接触状态");
        check_all_contact_active(&result, "非线性 TABULAR 从节点应全部激活");
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->pressure - 10.0 / CT_STACK_TOTAL_AREA) <
                         1.0e-5 &&
                         fabs(state->gap +
                              (10.0 / CT_STACK_TOTAL_AREA) / 2000.0) < 1.0e-8,
                     "TABULAR 非线性段应给出压力 10/3 和间隙 -1/600");
        }
        reaction_sum = 0.0;
        for (i = 0; i < 4; ++i) {
            reaction_sum += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR 非线性块反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n40000.,0.04\n", prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造线性等效 TABULAR 块输入失败");
        status = run_contact_case("ct_tabular_linear_equiv.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(fabs(state->pressure - 10.0 / CT_STACK_TOTAL_AREA) <
                         1.0e-5 &&
                         fabs(state->gap + 10.0 /
                                          (CT_STACK_TOTAL_AREA * 1000000.0)) <
                             1.0e-8,
                     "线性等效 TABULAR 应重现 LINEAR 压力 10/3 和间隙");
        }
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] +
                      (10.0 / CT_STACK_EFF_MODULUS +
                       10.0 / (CT_STACK_TOTAL_AREA * 1000000.0))) < 1.0e-7 &&
                     fabs(result.displacements[12 * 3 + 2] +
                          (20.0 / CT_STACK_EFF_MODULUS +
                           10.0 / (CT_STACK_TOTAL_AREA * 1000000.0))) <
                         1.0e-7,
                 "线性等效 TABULAR 位移应与既有 LINEAR 双立方体一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        char custom[16384];
        const char *boundary =
            "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
        snprintf(contact, sizeof(contact),
                 "%s0.,0.\n10000.,0.1\n*FRICTION\n0.5\n", prefix);
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct_tabular_friction.inp", custom, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        traction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 && state->stick == 1 &&
                         state->pressure > 0.0 &&
                         fabs(state->pressure + 100000.0 * state->gap) <
                             1.0e-4,
                     "TABULAR 摩擦应保持激活粘着并满足线性表压力关系");
            pressure_sum += state->pressure * CT_STACK_NODE_AREA;
            traction_sum += state->traction[0] * CT_STACK_NODE_AREA;
        }
        reaction_x = 0.0;
        reaction_z = 0.0;
        for (i = 0; i < 8; ++i) {
            reaction_x += result.reactions[i * 3 + 0];
            reaction_z += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-5 &&
                     fabs(traction_sum + 1.0) < 1.0e-5,
                 "TABULAR 摩擦法向与切向合力应平衡外载");
        CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-5 &&
                     fabs(reaction_z - 10.0) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR 摩擦反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        const char *clearance =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.1\n";
        snprintf(contact, sizeof(contact), "%s0.,0.\n100000.,0.1\n%s",
                 prefix, clearance);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(snprintf(text, sizeof(text),
                            "%s%s%s%s%s"
                            "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
                            "*BOUNDARY\nNTOP,3,3,-0.15\n"
                            "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                            CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                            CT_PROPERTIES, contact) < (int)sizeof(text),
                   "构造 TABULAR CLEARANCE 输入失败");
        status = run_contact_case("ct_tabular_clearance.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        reaction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 &&
                         fabs(state->pressure - expected_pressure) < 1.0e-3 &&
                         fabs(state->gap + state->pressure / 1.0e6) <
                             1.0e-9,
                     "TABULAR CLEARANCE 闭合后应与等效线性律一致");
            pressure_sum += state->pressure * CT_STACK_NODE_AREA;
        }
        for (i = 0; i < 4; ++i) {
            reaction_sum += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - expected_force) < 1.0e-3 &&
                     fabs(reaction_sum - expected_force) < 1.0e-3,
                 "TABULAR CLEARANCE 压力与反力应平衡");
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] -
                      expected_displacement) < 1.0e-5 &&
                     result.max_free_residual < 1.0e-6,
                 "TABULAR CLEARANCE 位移和残差应与等效线性律一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s0.,0.\n20000.,0.02\n", prefix);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    ",NLGEOM", "0.05,1.,1e-6,0.05\n",
                                    "NTOP,3,-25.\n"),
                   "构造 TABULAR NLGEOM 块输入失败");
        status = run_contact_case("ct_tabular_nlgeom.inp", text, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        {
            double height = 1.0 + result.displacements[12 * 3 + 2] -
                            result.displacements[8 * 3 + 2];
            double expected_area = (1.0 + 2.0 * height) / 4.0;
            double expected_nl_pressure = 100.0 / (4.0 * expected_area);
            double expected_nl_gap = -expected_nl_pressure / 1.0e6;
            for (i = 0; i < result.contact_status_count; ++i) {
                const CcxContactStatus *state = &result.contact_statuses[i];
                CT_CHECK(state->active == 1 &&
                             fabs(state->slave_area - expected_area) < 1.0e-7 &&
                             fabs(state->pressure - expected_nl_pressure) <
                                 1.0e-3 &&
                             fabs(state->gap - expected_nl_gap) < 1.0e-7,
                         "TABULAR NLGEOM 应重现当前面积等效线性压力与过盈");
            }
        }
        CT_CHECK(fabs(result.displacements[8 * 3 + 2] + 0.08479220) <
                         1.0e-5 &&
                     fabs(result.displacements[12 * 3 + 2] + 0.1695491) <
                         1.0e-5 &&
                     result.max_free_residual < 1.0e-5,
                 "TABULAR NLGEOM 位移和残差应与既有接触一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 LINEAR 第二、第三字段双立方体整分析：压缩、张拉和摩擦组合。
 */
void test_contact_linear_fields_block(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    const char *prefix =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "1000000.,1.0,0.01\n";
    const double pi = 3.14159265358979323846;
    const double stiffness = 1000000.0;
    const double epsilon = 1.0 * pi / stiffness;
    double reaction_sum;
    double pressure_sum;
    double traction_sum;
    double reaction_x;
    double reaction_z;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, prefix, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 LINEAR 字段压缩块输入失败");
    status = run_contact_case("ct_linear_fields_block.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "LINEAR 字段压缩应写出四条接触状态");
    check_all_contact_active(&result, "LINEAR 字段压缩从节点应全部激活");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double overclosure = -state->gap;
        double ratio = overclosure / epsilon;
        double expected =
            stiffness * overclosure * (0.5 + atan(ratio) / pi);
        CT_CHECK(fabs(state->pressure - expected) < 1.0e-6 &&
                     fabs(state->pressure - 10.0 / CT_STACK_TOTAL_AREA) <
                         1.0e-4,
                 "LINEAR 字段压缩压力应满足扩展公式且合力平衡外载");
    }
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum - 10.0) < 1.0e-5 &&
                 result.max_free_residual < 1.0e-6,
             "LINEAR 字段压缩反力应平衡且残差收敛");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, prefix, "",
                                "0.05,1.,1e-7,0.05\n", "NTOP,3,0.125\n"),
               "构造 LINEAR 字段张拉块输入失败");
    status = run_contact_case("ct_linear_fields_tension.inp", text, &model,
                              &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    pressure_sum = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        double overclosure = -state->gap;
        double ratio = overclosure / epsilon;
        double expected =
            stiffness * overclosure * (0.5 + atan(ratio) / pi);
        CT_CHECK(state->active == 1 && state->gap > 0.0 &&
                     state->pressure < 0.0 &&
                     fabs(state->pressure - expected) < 1.0e-6,
                 "LINEAR 字段张拉状态应满足扩展公式并产生负压力");
        pressure_sum += state->pressure * CT_STACK_NODE_AREA;
    }
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(pressure_sum + 0.5) < 1.0e-4 &&
                 fabs(reaction_sum + 0.5) < 1.0e-4 &&
                 result.max_free_residual < 1.0e-5,
             "LINEAR 字段张拉接触合力应平衡上拉载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        char custom[16384];
        const char *boundary =
            "*BOUNDARY\nNBOTALL,1,3\nNYFIX,2,2\n";
        const char *contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,1.0,0.01\n"
            "*FRICTION\n0.5,10000.\n";
        snprintf(custom, sizeof(custom),
                 "%s%s*NSET,NSET=NYFIX\n9,10,11,12,13,14,15,16\n%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\nNTOP,1,0.25\n"
                 "*NODE PRINT,NSET=NSLAV\nU\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, boundary, CT_PROPERTIES,
                 contact);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct_linear_fields_friction.inp", custom,
                                  &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        pressure_sum = 0.0;
        traction_sum = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            {
                double overclosure = -state->gap;
                double ratio = overclosure / (3.14159265358979323846 / 100000.0);
                double expected =
                    100000.0 * overclosure * (0.5 + atan(ratio) /
                                                       3.14159265358979323846);
                CT_CHECK(state->active == 1 && state->stick == 1 &&
                             state->pressure > 0.0 &&
                             fabs(state->pressure - expected) < 1.0e-4,
                         "LINEAR 字段摩擦应保持激活粘着并满足扩展压力公式");
            }
            pressure_sum += state->pressure * CT_STACK_NODE_AREA;
            traction_sum += state->traction[0] * CT_STACK_NODE_AREA;
        }
        reaction_x = 0.0;
        reaction_z = 0.0;
        for (i = 0; i < 8; ++i) {
            reaction_x += result.reactions[i * 3 + 0];
            reaction_z += result.reactions[i * 3 + 2];
        }
        CT_CHECK(fabs(pressure_sum - 10.0) < 1.0e-4 &&
                     fabs(traction_sum + 1.0) < 1.0e-4,
                 "LINEAR 字段摩擦法向与切向合力应平衡外载");
        CT_CHECK(fabs(reaction_x + 1.0) < 1.0e-4 &&
                     fabs(reaction_z - 10.0) < 1.0e-4 &&
                     result.max_free_residual < 1.0e-5,
                 "LINEAR 字段摩擦反力应平衡且残差收敛");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试 TABULAR 接触在三角振幅加载-卸载路径后的状态与位移回归。
 */
void test_contact_tabular_unloading(void)
{
    const char *contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
        "0.,0.\n20.,0.01\n60.,0.03\n"
        "*AMPLITUDE,NAME=UNLOAD\n0.,0.,1.,1.,2.,0.\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    CT_REQUIRE(snprintf(text, sizeof(text),
                        "%s%s%s%s%s"
                        "*STEP\n*STATIC\n0.1,2.,1e-6,0.1\n"
                        "*CLOAD,AMPLITUDE=UNLOAD\nNTOP,3,-2.5\n"
                        "*NODE PRINT,NSET=NSLAV\nU,RF\n*END STEP\n",
                        CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                        CT_PROPERTIES, contact) < (int)sizeof(text),
               "构造 TABULAR 加载卸载输入失败");
    status = run_contact_case("ct_tabular_unloading.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.contact_status_count == 4 &&
                 result.is_contact_nonlinear == 1,
             "TABULAR 加载卸载应写出四条接触状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(fabs(state->pressure) < 1.0e-5 &&
                     fabs(state->gap) < 1.0e-7,
                 "TABULAR 卸载到零载荷后压力和间隙应回到零");
    }
    for (i = 0; i < 8; ++i) {
        reaction_sum += result.reactions[i * 3 + 2];
    }
    CT_CHECK(fabs(reaction_sum) < 1.0e-5 &&
                 fabs(result.displacements[12 * 3 + 2]) < 1.0e-7 &&
                 result.max_free_residual < 1.0e-5,
             "TABULAR 卸载后位移和反力应回到零并满足残差");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

