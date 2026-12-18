#include "test_contact_common.h"

/*
 * 测试接触、绑定关键字解析以及未支持选项错误。
 */
void test_contact_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int interaction;
    ccx_int smast;
    ccx_int sslav;
    ccx_int sslavelem;
    int status;
    const char *valid_contact =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE,NAME=SSLAVELEM\n2,S6\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
        "100000.\n"
        "*FRICTION\n0.5,10000.\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\nSSLAV,SMAST\n";

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                valid_contact, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造接触解析输入失败");
    status = parse_contact_case("ct_parser_valid.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "有效接触和绑定输入应解析成功");
    CT_CHECK(model.surface_count == 3 && model.contact_pair_count == 1 &&
                 model.tie_count == 1 && model.interaction_count == 1,
             "接触和绑定模型对象数量应正确");
    smast = ccx_model_find_surface(&model, "SMAST");
    sslav = ccx_model_find_surface(&model, "SSLAV");
    sslavelem = ccx_model_find_surface(&model, "SSLAVELEM");
    CT_CHECK(smast != CCX_INDEX_NONE && sslav != CCX_INDEX_NONE &&
                 sslavelem != CCX_INDEX_NONE,
             "应按名称找到三个面");
    if (smast != CCX_INDEX_NONE && sslav != CCX_INDEX_NONE &&
        sslavelem != CCX_INDEX_NONE) {
        CT_CHECK(model.surfaces[smast].type == CCX_SURFACE_ELEMENT &&
                     model.surfaces[smast].face_count == 1 &&
                     model.surfaces[smast].faces[0].node_count == 4,
                 "主单元面应保存一个四节点面记录");
        CT_CHECK(model.surfaces[sslav].type == CCX_SURFACE_NODE &&
                     model.surfaces[sslav].node_count == 4 &&
                     model.surfaces[sslav].face_count == 0,
                 "节点从面应保存四个节点且无单元面");
        CT_CHECK(model.surfaces[sslavelem].type == CCX_SURFACE_ELEMENT &&
                     model.surfaces[sslavelem].face_count == 1 &&
                     model.surfaces[sslavelem].faces[0].node_count == 4,
                 "单元从面应保存面记录");
    }
    interaction = ccx_model_find_interaction(&model, "SI1");
    CT_CHECK(interaction != CCX_INDEX_NONE &&
                 model.interactions[interaction].behavior_defined == 1 &&
                 model.interactions[interaction].behavior_linear == 1 &&
                 fabs(model.interactions[interaction].normal_stiffness -
                      100000.0) < 1.0e-9,
             "线性接触相互作用法向刚度应正确");
    CT_CHECK(interaction != CCX_INDEX_NONE &&
                 model.interactions[interaction].friction_defined == 1 &&
                 fabs(model.interactions[interaction].friction_coefficient -
                      0.5) < 1.0e-12 &&
                 fabs(model.interactions[interaction].friction_stiffness -
                      10000.0) < 1.0e-9,
             "摩擦系数和切向罚刚度应正确");
    CT_CHECK(fabs(model.ties[0].position_tolerance - 0.01) < 1.0e-12 &&
                 model.ties[0].adjust == 0,
             "绑定位置容差和 ADJUST=NO 应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV,S2\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点面错误输入失败");
        expect_parse_error("ct_err_node_fields.inp", text, "节点面",
                           "节点面每行应只接受一个节点号或节点集合名");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=FOO\n1,S2\n";
        CT_REQUIRE(build_stack_case(
                       text, sizeof(text),
                       CT_ELEMENTS, CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                       "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造未知面类型输入失败");
        expect_parse_error(
            "ct_err_surface_type.inp", text, "TYPE=ELEMENT",
            "未知 *SURFACE TYPE 应明确报错");
    }
    {
        const char *bad = "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺少相互作用行为输入失败");
        expect_parse_error("ct_err_behavior_no_interaction.inp", text,
                           "SURFACE INTERACTION",
                           "未定义相互作用时 *SURFACE BEHAVIOR 应报错");
    }
    {
        const char *hard =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, hard, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造 HARD 接触行为输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_contact_case("ct_hard.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, "HARD 接触行为应解析成功");
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_defined == 1 &&
                     model.interactions[interaction].behavior_hard == 1 &&
                     model.interactions[interaction].behavior_linear == 0,
                 "HARD 行为标志应正确保存");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造带数据行的 HARD 接触行为输入失败");
        expect_parse_error("ct_err_hard_data.inp", text, "不接受数据行",
                           "HARD 压力-过盈关系不应接受数据行");
    }
    {
        const char *exponential =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,0.01\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    exponential, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造指数接触行为输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_contact_case("ct_exponential.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, "指数接触行为应解析成功");
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_exponential == 1 &&
                     fabs(model.interactions[interaction].exponential_c0 -
                          1.0e-4) < 1.0e-12 &&
                     fabs(model.interactions[interaction].exponential_p0 -
                          0.01) < 1.0e-12,
                 "指数接触参数应正确保存");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n"
            "1.e-4,-0.1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造非正指数接触参数输入失败");
        expect_parse_error("ct_err_exponential.inp", text, "c0",
                           "非正指数接触参数应明确报错");
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,0.1,0.001,2.0\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造多余线性行为字段输入失败");
        expect_parse_error("ct_err_behavior_fields.inp", text, "正法向刚度",
                           "线性行为超过三个字段应明确报错");
    }
    {
        const char *bad =
            "*SURFACE INTERACTION,NAME=SI1\n*FRICTION\n0.,0.1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造零摩擦系数输入失败");
        expect_parse_error("ct_err_friction_zero.inp", text, "摩擦系数",
                           "非正摩擦系数应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造面面接触输入失败");
        expect_parse_error(
            "ct_err_surface_to_surface.inp", text, "SURFACE TO SURFACE",
            "SURFACE TO SURFACE 节点从面应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点主面输入失败");
        expect_parse_error("ct_err_master_node.inp", text, "主面",
                           "节点面作为接触主面应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=MISSING,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺失相互作用输入失败");
        expect_parse_error("ct_err_missing_interaction.inp", text, "相互作用",
                           "接触对引用未定义相互作用应报错");
    }
    {
        const char *bad = "*TIE,NAME=T1,ADJUST=MAYBE\nNSLAV,SMAST\n";
        const char *surfaces = "*SURFACE,NAME=SMAST\n1,S2\n";
        char combined[1024];
        snprintf(combined, sizeof(combined), "%s%s", surfaces, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, combined,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造绑定 ADJUST 输入失败");
        expect_parse_error("ct_err_tie_adjust.inp", text, "ADJUST",
                           "*TIE 的无效 ADJUST 取值应明确报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST,TYPE=NODE\nNSLAV\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造节点主面绑定输入失败");
        expect_parse_error("ct_err_tie_master_node.inp", text, "主面",
                           "*TIE 使用节点面作为主面应报错");
    }
    {
        char custom[8192];
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "%s*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 CT_PROPERTIES, CT_CONTACT_NORMAL);
        expect_parse_error("ct_err_surface_after_step.inp", custom, "STEP 之前",
                           "*STEP 之后定义接触面应报错");
    }
    {
        char custom[8192];
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s%s"
                 "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
                 "*CLOAD\nNTOP,3,-2.5\n*END STEP\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 CT_PROPERTIES, CT_CONTACT_NORMAL);
        expect_parse_error("ct_err_second_step.inp", custom, "第二个分析步",
                           "接触静力步后第二分析步应报错");
    }
    {
        const char *bad_surfaces =
            "*SURFACE,NAME=SMAST\n1,S1\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
            "SSLAV,SMAST\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    bad_surfaces, "",
                                    "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造超容差绑定输入失败");
        expect_analysis_error("ct_err_tie_tolerance.inp", text, "位置容差",
                              "绑定从节点超出位置容差应报错");
    }
    {
        const char *bad =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, bad, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造缺少接触行为输入失败");
        /* 当前输入无行为定义但语法有效，求解前应明确拒绝。 */
        {
            CcxStaticResult result;
            CcxError local_error;
            int local_status;
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            ccx_error_init(&local_error);
            local_status = run_contact_case(
                "ct_err_missing_behavior.inp", text, &model, &spec, &result,
                &local_error);
            CT_CHECK(local_status != CCX_OK &&
                         strstr(local_error.message, "SURFACE BEHAVIOR") !=
                             NULL,
                     "接触相互作用缺少线性行为应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        char custom[8192];
        CcxEigenResult eigen_result;
        static const char *const props_density =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
        snprintf(custom, sizeof(custom),
                 "%s%s%s%s%s"
                 "*STEP\n*FREQUENCY\n1\n*END STEP\n",
                 CT_STACK_PREFIX, CT_ELEMENTS, CT_BOUNDARY_STACK,
                 props_density, CT_CONTACT_NORMAL);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen_result);
        ccx_error_init(&error);
        status = parse_contact_case("ct_err_eigen_contact.inp", custom, &model,
                                    &spec, &error);
        CT_CHECK(status == CCX_OK, "带接触的频率输入应能解析");
        if (status == CCX_OK) {
            status = ccx_analyze_eigen(&model, &spec, &eigen_result, &error);
            CT_CHECK(status == CCX_OK && eigen_result.mode_count == 1,
                     "非扰动频率步应按旧程序语义忽略接触刚度并求解");
        }
        ccx_eigen_result_free(&eigen_result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试主面投影、法向间隙、面积加权罚接触和摩擦增量状态。
 */
void test_contact_projection_and_friction(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxSurface *master;
    ccx_int slave_node;
    double *u_global;
    CcxContactProjection projection;
    double point[3];
    double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
    double tangent[CCX_CONTACT_LOCAL_DOFS][CCX_CONTACT_LOCAL_DOFS];
    ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
    ccx_int local_count;
    CcxContactNodeState committed;
    CcxContactNodeState trial;
    ccx_int i;
    int a;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES,
                                CT_CONTACT_NORMAL, "", "0.1,1.,1e-6,0.1\n",
                                "NTOP,3,-2.5\n"),
               "构造投影测试输入失败");
    status = parse_contact_case("ct_projection.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "投影测试模型应解析成功");
    master = &model.surfaces[ccx_model_find_surface(&model, "SMAST")];
    slave_node = ccx_model_find_node(&model, 9);
    CT_REQUIRE(slave_node != CCX_INDEX_NONE && master->face_count == 1,
               "应找到主面和从节点");
    u_global = (double *)calloc((size_t)model.node_count * 6,
                                sizeof(*u_global));
    CT_REQUIRE(u_global != NULL, "分配投影位移数组失败");

    point[0] = 0.25;
    point[1] = 0.75;
    point[2] = 1.5;
    status = ccx_contact_project_point(master, &model, u_global, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK, "面上方点投影应成功");
    CT_CHECK(fabs(projection.distance - 0.5) < 1.0e-10,
             "面上方 0.5 距离投影距离应为 0.5");
    CT_CHECK(fabs(projection.point[0] - 0.25) < 1.0e-10 &&
                 fabs(projection.point[1] - 0.75) < 1.0e-10 &&
                 fabs(projection.point[2] - 1.0) < 1.0e-10,
             "投影点应落在主面内部");
    CT_CHECK(fabs(projection.normal[0]) < 1.0e-12 &&
                 fabs(projection.normal[1]) < 1.0e-12 &&
                 fabs(projection.normal[2] - 1.0) < 1.0e-12,
             "主面朝外法向应为 +z");
    CT_CHECK(fabs(vector_length(projection.tangent1) - 1.0) < 1.0e-12 &&
                 fabs(vector_length(projection.tangent2) - 1.0) < 1.0e-12 &&
                 fabs(projection.tangent1[0] * projection.tangent2[0] +
                      projection.tangent1[1] * projection.tangent2[1] +
                      projection.tangent1[2] * projection.tangent2[2]) <
                     1.0e-12,
             "投影点局部切向基应为单位正交向量");
    CT_CHECK(fabs(projection.tangent1[0] * projection.normal[0] +
                  projection.tangent1[1] * projection.normal[1] +
                  projection.tangent1[2] * projection.normal[2]) < 1.0e-12 &&
                 fabs(projection.tangent2[0] * projection.normal[0] +
                      projection.tangent2[1] * projection.normal[1] +
                      projection.tangent2[2] * projection.normal[2]) <
                     1.0e-12,
             "局部切向基应与主面法向正交");
    CT_CHECK(fabs(projection.xi + 0.5) < 1.0e-8 &&
                 fabs(projection.eta - 0.5) < 1.0e-8,
             "面自然坐标应为 (-0.5,0.5)");
    {
        double weight_sum = 0.0;
        for (i = 0; i < projection.master_node_count; ++i) {
            weight_sum += projection.weights[i];
        }
        CT_CHECK(fabs(weight_sum - 1.0) < 1.0e-12,
                 "主面形函数权重和应为 1");
    }

    point[0] = 1.5;
    point[1] = 0.5;
    point[2] = 1.25;
    status = ccx_contact_project_point(master, &model, u_global, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK && fabs(projection.point[0] - 1.0) < 1.0e-8 &&
                 fabs(projection.point[1] - 0.5) < 1.0e-8 &&
                 fabs(projection.distance - sqrt(0.3125)) < 1.0e-8,
             "面外点应投影到主面边界");
    point[0] = 0.5;
    point[1] = 0.5;
    point[2] = 0.9;
    status = ccx_contact_project_point(master, &model, NULL, point,
                                       &projection, &error);
    CT_CHECK(status == CCX_OK && fabs(projection.distance - 0.1) < 1.0e-10 &&
                 fabs(projection.normal[2] - 1.0) < 1.0e-12,
             "参考构型投影应给出正确法向和距离");

    memset(&committed, 0, sizeof(committed));
    committed.face_index = CCX_INDEX_NONE;
    for (a = 0; a < 3; ++a) {
        u_global[slave_node * 6 + a] = 0.0;
    }
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && local_count == 5,
             "法向过盈应从节点接触激活");
    CT_CHECK(fabs(trial.gap + 0.01) < 1.0e-12 &&
                 fabs(trial.pressure - 1000.0) < 1.0e-8,
             "法向间隙 -0.01 应对应 1000 压力");
    CT_CHECK(fabs(force[0][2] + 250.0) < 1.0e-8 &&
                 fabs(force[0][0]) < 1.0e-10,
             "面积 0.25 的从节点法向残差力应为 -250");
    CT_CHECK(fabs(tangent[2][2] - 25000.0) < 1.0e-6 &&
                 fabs(tangent[0][0] - 2500.0) < 1.0e-6,
             "法向和粘着切向局部切线应按面积加权");
    {
        double sum[3] = {0.0, 0.0, 0.0};
        for (i = 0; i < local_count; ++i) {
            for (a = 0; a < 3; ++a) {
                sum[a] += force[i][a];
            }
        }
        CT_CHECK(vector_length(sum) < 1.0e-8,
                 "接触局部节点残差力合力应为零");
    }
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.002;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && trial.stick == 1 &&
                 trial.slip == 0.0,
             "切向位移 0.002 时应保持粘着");
    CT_CHECK(fabs(trial.traction[0] + 20.0) < 1.0e-8 &&
                 fabs(force[0][0] - 5.0) < 1.0e-8 &&
                 fabs(trial.pressure - 1000.0) < 1.0e-8,
             "粘着切向应力 -20 对应从节点残差力 +5");
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.2;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 1 && trial.stick == 0,
             "超过摩擦容量后应进入滑动状态");
    CT_CHECK(fabs(trial.traction[0] + 500.0) < 1.0e-8 &&
                 fabs(force[0][0] - 125.0) < 1.0e-8,
             "滑动切向应力应限制为 -mu*p=-500");
    CT_CHECK(fabs(trial.slip - 0.15) < 1.0e-9,
             "滑动累计滑移量应为 0.15");
    {
        double expected1 =
            trial.traction[0] * trial.tangent1[0] +
            trial.traction[1] * trial.tangent1[1] +
            trial.traction[2] * trial.tangent1[2];
        double expected2 =
            trial.traction[0] * trial.tangent2[0] +
            trial.traction[1] * trial.tangent2[1] +
            trial.traction[2] * trial.tangent2[2];
        CT_CHECK(fabs(trial.local_traction[0] - expected1) < 1.0e-8 &&
                     fabs(trial.local_traction[1] - expected2) < 1.0e-8,
                 "局部切向接触应力应为物理切向应力在局部基上的投影");
        CT_CHECK(fabs(fabs(trial.local_relative[0]) - 0.2) < 1.0e-10 &&
                     fabs(trial.local_relative[1]) < 1.0e-10,
                 "局部切向相对位移应只含切向滑动分量");
    }
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.195;
    u_global[slave_node * 6 + 2] = -0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.stick == 1 &&
                 fabs(trial.slip - 0.15) < 1.0e-9,
             "反向小幅卸载应回到粘着且滑移不变");
    CT_CHECK(fabs(trial.traction[0] + 450.0) < 1.0e-8 &&
                 fabs(force[0][0] - 112.5) < 1.0e-8,
             "反向卸载后切向应力应为 -450");
    committed = trial;

    u_global[slave_node * 6 + 0] = 0.195;
    u_global[slave_node * 6 + 2] = 0.01;
    status = ccx_contact_evaluate_node(
        &model, master, slave_node, u_global, &committed, 0, 0.25, 100000.0,
        1, 0.5, 10000.0, 0, &trial, &local_count, local_nodes, force, tangent,
        &error);
    CT_CHECK(status == CCX_OK && trial.active == 0 && local_count == 0 &&
                 trial.pressure == 0.0 && trial.traction[0] == 0.0,
             "间隙为正时应分离并清除接触力");
    CT_CHECK(fabs(trial.slip - 0.15) < 1.0e-9,
             "分离后累计滑移历史应保留");
    CT_CHECK(trial.local_traction[0] == 0.0 &&
                 trial.local_traction[1] == 0.0,
             "分离状态局部切向接触应力应为零");
    CT_CHECK(fabs(fabs(trial.local_relative[0]) - 0.195) < 1.0e-10,
             "分离状态仍应按当前投影记录局部相对位移");

    free(u_global);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED 与 *CLEARANCE 的解析、
 * 模型字段保存、错误输入和不允许的组合。
 */
void test_contact_clearance_and_tied_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const char *tied =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n";
    const char *linear =
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
        "SSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n";
    const char *clearance =
        "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=-0.02\n";
    int status;

    CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                CT_BOUNDARY_STACK, CT_PROPERTIES, tied, "",
                                "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
               "构造 TIED 接触输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct_tied_parse.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, "TIED 接触输入应解析成功");
    CT_CHECK(model.interaction_count == 1 &&
                 model.interactions[0].behavior_defined == 1 &&
                 model.interactions[0].behavior_tied == 1 &&
                 model.interactions[0].behavior_linear == 0 &&
                 model.interactions[0].behavior_hard == 0,
             "TIED 行为标志应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, clearance);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造 CLEARANCE 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_clear_parse.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, "*CLEARANCE 输入应解析成功");
        CT_CHECK(model.contact_pair_count == 1 &&
                     model.contact_pairs[0].clearance_defined == 1 &&
                     fabs(model.contact_pairs[0].clearance + 0.02) < 1.0e-12,
                 "*CLEARANCE 值应保存到对应接触对");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }

    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s0.1\n", tied, "");
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造带数据行 TIED 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_tied_data.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, "带数据行 TIED 应解析成功");
        CT_CHECK(model.interaction_count == 1 &&
                     model.interactions[0].behavior_tied == 1 &&
                     fabs(model.interactions[0].normal_stiffness - 0.1) <
                         1.0e-12,
                 "TIED 数据行法向刚度应保存");
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造缺少 VALUE 的 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_missing.inp", text,
                           "MASTER、SLAVE 和 VALUE",
                           "*CLEARANCE 缺少选项应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=abc\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造非法 CLEARANCE 值输入失败");
        expect_parse_error("ct_err_clearance_value.inp", text, "有限数",
                           "非数值 *CLEARANCE 值应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=NOPE,SLAVE=SSLAV,VALUE=0.01\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造未知面 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_surface.inp", text, "不存在的面",
                           "*CLEARANCE 引用未知面应明确报错");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SSLAV,SLAVE=SMAST,VALUE=0.01\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造反向面 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_pair.inp", text,
                           "没有匹配的接触对",
                           "*CLEARANCE 主从面交换后应找不到接触对");
    }
    {
        const char *bad =
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.01\n"
            "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=0.02\n";
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", linear, bad);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造重复 CLEARANCE 输入失败");
        expect_parse_error("ct_err_clearance_dup.inp", text, "重复",
                           "同一接触对重复 *CLEARANCE 应明确报错");
    }
    {
        const char *tied_friction =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n"
            "*FRICTION\n0.2\n";
        CcxStaticResult result;
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    tied_friction, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造 TIED 加摩擦输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct_tied_friction.inp", text, &model,
                                  &spec, &result, &error);
        CT_CHECK(status == CCX_OK && result.is_contact_nonlinear == 1,
                 "TIED 接触对接受摩擦参数并保持绑定罚函数求解");
        ccx_static_result_free(&result);
        ccx_model_free(&model);
        ccx_analysis_spec_free(&spec);
    }
    {
        char contact[1024];
        snprintf(contact, sizeof(contact), "%s%s", tied, clearance);
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造 TIED 加 CLEARANCE 输入失败");
        expect_analysis_error("ct_err_tied_clearance.inp", text, "CLEARANCE",
                              "TIED 接触与 *CLEARANCE 组合应明确报错");
    }
}

/*
 * 测试 LINEAR 第二、第三字段和 TABULAR 数据行的解析正例与错误边界。
 */
void test_contact_behavior_fields_parser(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int interaction;
    int status;

    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,0.5\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造两字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_two_fields.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_linear == 1 &&
                     model.interactions[interaction].linear_extended == 1 &&
                     fabs(model.interactions[interaction].normal_stiffness -
                          100000.0) < 1.0e-9 &&
                     fabs(model.interactions[interaction].linear_tension -
                          0.5) < 1.0e-12 &&
                     fabs(model.interactions[interaction].linear_c0 -
                          1.0e-3) < 1.0e-14,
                 "两字段 LINEAR 应保存刚度、张拉值和默认 c0");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "100000.,0.5,0.02\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造三字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_three_fields.inp", text,
                                    &model, &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].linear_extended == 1 &&
                     fabs(model.interactions[interaction].linear_tension -
                          0.5) < 1.0e-12 &&
                     fabs(model.interactions[interaction].linear_c0 - 0.02) <
                         1.0e-14,
                 "三字段 LINEAR 应保存张拉值和显式 c0");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES,
                                    CT_CONTACT_NORMAL, "",
                                    "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n"),
                   "构造单字段 LINEAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_linear_one_field.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_linear == 1 &&
                     model.interactions[interaction].linear_extended == 0 &&
                     model.interactions[interaction].linear_tension == 0.0 &&
                     model.interactions[interaction].linear_c0 == 0.0,
                 "单字段 LINEAR 应保持既有扩展未启用标志");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *contact =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "-2.,-0.01\n"
            "0.,0.\n"
            "5.,0.02\n";
        CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                    CT_BOUNDARY_STACK, CT_PROPERTIES, contact,
                                    "", "0.1,1.,1e-6,0.1\n",
                                    "NTOP,3,-2.5\n"),
                   "构造三点 TABULAR 输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_contact_case("ct_tabular_parser.inp", text, &model,
                                    &spec, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        interaction = ccx_model_find_interaction(&model, "SI1");
        CT_CHECK(interaction != CCX_INDEX_NONE &&
                     model.interactions[interaction].behavior_defined == 1 &&
                     model.interactions[interaction].behavior_tabular == 1 &&
                     model.interactions[interaction].behavior_linear == 0 &&
                     model.interactions[interaction].behavior_hard == 0 &&
                     model.interactions[interaction].behavior_exponential ==
                         0 &&
                     model.interactions[interaction].behavior_tied == 0 &&
                     model.interactions[interaction].tabular_count == 3,
                 "TABULAR 行为标志和点数应正确");
        if (interaction != CCX_INDEX_NONE) {
            const CcxContactTabularPoint *points =
                model.interactions[interaction].tabular_points;
            CT_CHECK(points != NULL &&
                         fabs(points[0].pressure + 2.0) < 1.0e-12 &&
                         fabs(points[0].overclosure + 0.01) < 1.0e-12 &&
                         fabs(points[1].pressure) < 1.0e-12 &&
                         fabs(points[1].overclosure) < 1.0e-12 &&
                         fabs(points[2].pressure - 5.0) < 1.0e-12 &&
                         fabs(points[2].overclosure - 0.02) < 1.0e-12,
                     "TABULAR 数据应按压力和过盈量顺序保存");
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        const char *one_point =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n0.,0.\n";
        expect_behavior_error("ct_err_tabular_one_point.inp", one_point,
                              "至少需要两个数据点",
                              "TABULAR 少于两个数据点应报错");
        const char *duplicate_x =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n10.,0.\n";
        expect_behavior_error("ct_err_tabular_duplicate_x.inp", duplicate_x,
                              "严格递增",
                              "TABULAR 过盈量重复应报错");
        const char *decreasing_x =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.02\n10.,0.01\n";
        expect_behavior_error("ct_err_tabular_decreasing.inp", decreasing_x,
                              "严格递增",
                              "TABULAR 过盈量递减应报错");
        const char *bad_count =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.,1.\n1.,0.01\n";
        expect_behavior_error("ct_err_tabular_field_count.inp", bad_count,
                              "两个有限数",
                              "TABULAR 行字段数量错误应报错");
        const char *nonfinite =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "nan,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_tabular_nonfinite.inp", nonfinite,
                              "两个有限数",
                              "TABULAR 非有限数应报错");
    }
    {
        const char *bad_tension =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,-1.\n";
        expect_behavior_error("ct_err_linear_tension.inp", bad_tension,
                              "张拉值",
                              "LINEAR 第二字段非正应报错");
        const char *bad_c0 =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,1.,0.\n";
        expect_behavior_error("ct_err_linear_c0.inp", bad_c0, "c0",
                              "LINEAR 第三字段非正应报错");
        const char *nonfinite_tension =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
            "1000.,1e999\n";
        expect_behavior_error("ct_err_linear_tension_nonfinite.inp",
                              nonfinite_tension, "张拉值",
                              "LINEAR 第二字段非有限应报错");
        const char *no_data =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n";
        expect_behavior_error("ct_err_linear_no_data.inp", no_data,
                              "只能有一行数据",
                              "LINEAR 缺少数据行应报错");
    }
    {
        const char *tied_data =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1000.\n";
        CcxModel local_model;
        CcxAnalysisSpec local_spec;
        CcxError local_error;

        ccx_model_init(&local_model);
        ccx_analysis_spec_init(&local_spec);
        ccx_error_init(&local_error);
        snprintf(text, sizeof(text), "%s%s%s", CT_STACK_PREFIX, CT_ELEMENTS,
                 CT_PROPERTIES);
        /* 在完整模型前缀后追加相互作用定义，确认 TIED 数据行法向刚度保存。 */
        {
            size_t length = strlen(text);
            snprintf(text + length, sizeof(text) - length, "%s", tied_data);
        }
        {
            size_t length = strlen(text);
            snprintf(text + length, sizeof(text) - length,
                     "*STEP\n*STATIC\n*END STEP\n");
        }
        status = parse_contact_case("ct_tied_data_behavior.inp", text,
                                    &local_model, &local_spec, &local_error);
        CT_CHECK(status == CCX_OK && local_model.interaction_count == 1 &&
                     local_model.interactions[0].behavior_tied == 1 &&
                     fabs(local_model.interactions[0].normal_stiffness -
                          1000.0) < 1.0e-12,
                 "TIED 行为数据行应保存法向刚度");
        ccx_model_free(&local_model);
        ccx_analysis_spec_free(&local_spec);
        const char *duplicate_behavior =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n"
            "0.,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_duplicate_behavior.inp",
                              duplicate_behavior, "重复定义",
                              "TIED 与 TABULAR 重复定义应报错");
        const char *unknown_option =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR,FOO=1\n"
            "0.,0.\n1.,0.01\n";
        expect_behavior_error("ct_err_behavior_option.inp", unknown_option,
                              "不支持选项",
                              "SURFACE BEHAVIOR 未知选项应报错");
        const char *unknown_value =
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=MORTAR\n0.,0.\n";
        expect_behavior_error("ct_err_behavior_value.inp", unknown_value,
                              "只支持",
                              "SURFACE BEHAVIOR 未知压力-过盈值应报错");
    }
}
