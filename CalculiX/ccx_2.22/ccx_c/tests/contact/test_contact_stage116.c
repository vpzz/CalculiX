#include "test_contact_common.h"
#define CT116_PI 3.14159265358979323846
#define CT116_CONTACT_HDR \
    "*SURFACE,NAME=SMAST\n1,S2\n" \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n" \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n" \
    "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE="

/*
 * 建立 CT 双立方体接触工作区并分配力/切线测试数组。
 * contact：接触定义文本；name：输入文件名；model、spec、workspace：
 * 输出对象；force、tangent：输出分配的数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int ct116_law_workspace(const char *name, const char *contact,
                               CcxModel *model, CcxAnalysisSpec *spec,
                               CcxContactWorkspace *workspace,
                               double **force, double **tangent,
                               CcxError *error)
{
    char text[16384];
    ccx_int dof_count;
    int status;
    if (!build_stack_case(text, sizeof(text), CT_ELEMENTS,
                          CT_BOUNDARY_STACK, CT_PROPERTIES, contact, "",
                          "0.1,1.,1e-6,0.1\n", "NTOP,3,-2.5\n")) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "构造阶段116接触输入失败");
        return error->code;
    }
    status = ct_build_contact_workspace(name, text, model, spec, workspace,
                                        error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = (ccx_int)model->node_count * 6;
    *force = (double *)calloc((size_t)dof_count, sizeof(**force));
    *tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                                sizeof(**tangent));
    if (*force == NULL || *tangent == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配阶段116接触数组失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 测试三维从节点代表面积的旧程序约定：节点从面相邻外部面求和、
 * 内部共享面消去、单元从面线性与二次面节点权重、三元/四元主面
 * 局部 Jacobian 回退、以及小应变参考面积与 NLGEOM 当前面积更新。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_stage116_area_semantics(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    int status;
    ccx_int dof_count;
    ccx_int i;

    /* 节点从面（0.75）与线性四边形单元从面（0.25）面积对比。 */
    {
        const char *element_contact =
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV\n2,S1\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
        const char *contacts[2] = { CT_CONTACT_NORMAL, element_contact };
        const double expected[2] = { 0.75, 0.25 };
        int kind;
        for (kind = 0; kind < 2; ++kind) {
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_error_init(&error);
            CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                                        contacts[kind], "",
                                        "0.1,1.,1e-6,0.1\n",
                                        "NTOP,3,-2.5\n"),
                       "构造面积语义输入失败");
            status = ct_build_contact_workspace(
                kind == 0 ? "ct116_node_area.inp" : "ct116_elem_area.inp",
                text, &model, &spec, &workspace, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].slave_count == 4,
                     "从面应包含四个节点");
            for (i = 0; i < workspace.pairs[0].slave_count; ++i) {
                CT_CHECK(fabs(workspace.pairs[0].slave_areas[i] -
                              expected[kind]) < 1.0e-12,
                         kind == 0 ?
                             "节点从面应累加相邻外部面得到 0.75" :
                             "线性四边形单元从面节点面积应为 0.25");
            }
            ccx_contact_workspace_free(&workspace);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* 两单元共享内部面：只累计四个外部面，节点 2 面积 = 4×1/4 = 1。 */
    {
        const char *input =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,2,0,0\n10,2,1,0\n11,2,1,1\n12,2,0,1\n"
            "*NSET,NSET=NSLAV\n2\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
            "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,12,11,7\n"
            CT_PROPERTIES
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = ct_build_contact_workspace("ct116_external.inp", input,
                                            &model, &spec, &workspace, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].slave_areas[0] - 1.0) < 1.0e-12,
                 "共享内部面应消去，仅累计四个外部面");
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* C3D20 二次四边形单元从面：角点 1/100、中节点 24/100。 */
    {
        const char *input =
            "*NODE\n1,0,0,1\n2,1,0,1\n3,1,1,1\n4,0,1,1\n5,0,0,2\n6,1,0,2\n7,1,1,2\n8,0,1,2\n"
            "9,0.5,0,1\n10,1,0.5,1\n11,0.5,1,1\n12,0,0.5,1\n13,0.5,0,2\n14,1,0.5,2\n"
            "15,0.5,1,2\n16,0,0.5,2\n17,0,0,1.5\n18,1,0,1.5\n19,1,1,1.5\n20,0,1,1.5\n"
            "21,0,0,0\n22,1,0,0\n23,1,1,0\n24,0,1,0\n25,0,0,0.5\n26,1,0,0.5\n27,1,1,0.5\n28,0,1,0.5\n"
            "*ELEMENT,TYPE=C3D20,ELSET=EALL\n"
            "1,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20\n"
            "*ELEMENT,TYPE=C3D8,ELSET=E2\n"
            "2,21,22,23,24,25,26,27,28\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
            "*SOLID SECTION,ELSET=E2,MATERIAL=M\n"
            "*SURFACE,NAME=SMAST\n2,S2\n"
            "*SURFACE,NAME=SSLAV\n1,S1\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = ct_build_contact_workspace("ct116_quad20.inp", input,
                                            &model, &spec, &workspace, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < workspace.pairs[0].slave_count; ++i) {
            double expected = (workspace.pairs[0].slave_nodes[i] < 4) ?
                              0.01 : 0.24;
            CT_CHECK(fabs(workspace.pairs[0].slave_areas[i] - expected) <
                         1.0e-12,
                     "二次四边形从面角点 0.01、中节点 0.24 权重应正确");
        }
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 无相邻面的从节点：四边形主面回退 dm*4=1，三角形 dm/2=0.5。 */
    {
        const char *quad =
            CT_STACK_PREFIX "*NODE\n17,0.5,0.5,1\n"
            "*NSET,NSET=NSLAV17\n17\n"
            CT_ELEMENTS CT_PROPERTIES
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV17\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        const char *tri =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n5,0.25,0.25,0\n"
            "*NSET,NSET=NSLAV\n5\n"
            "*ELEMENT,TYPE=C3D4,ELSET=EALL\n1,1,2,3,4\n"
            CT_PROPERTIES
            "*SURFACE,NAME=SMAST\n1,S1\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        const char *inputs[2] = { quad, tri };
        const ccx_int slave_nodes[2] = { 16, 4 };
        const double expected[2] = { 1.0, 0.5 };
        double u_global[17 * 6];
        CcxContactNodeState committed;
        CcxContactNodeState trial;
        double force[CCX_CONTACT_MAX_LOCAL_NODES][3];
        double tangent[CCX_CONTACT_LOCAL_DOFS][CCX_CONTACT_LOCAL_DOFS];
        ccx_int local_count;
        ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES];
        int kind;
        for (kind = 0; kind < 2; ++kind) {
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_error_init(&error);
            status = ct_build_contact_workspace(
                kind == 0 ? "ct116_fbq.inp" : "ct116_fbt.inp",
                inputs[kind], &model, &spec, &workspace, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(workspace.pairs[0].slave_areas[0] == 0.0,
                     "无相邻面从节点原始面积应为零");
            memset(&committed, 0, sizeof(committed));
            memset(u_global, 0, sizeof(u_global));
            status = ccx_contact_evaluate_node(
                &model, workspace.pairs[0].master_surface, slave_nodes[kind],
                u_global, &committed, 0, 0.0, 100000.0, 0, 0.0, 0.0, 1,
                &trial, &local_count, local_nodes, force, tangent, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(fabs(trial.slave_area - expected[kind]) < 1.0e-12,
                     kind == 0 ?
                         "四边形主面回退面积应为 dm*4=1" :
                         "3 节点三角形主面回退面积应为 dm/2=0.5");
            if (kind == 0) {
                double normal_z = trial.normal[2];
                u_global[16 * 6 + 2] = (normal_z > 0.0) ? -1.0e-5 : 1.0e-5;
                status = ccx_contact_evaluate_node(
                    &model, workspace.pairs[0].master_surface, 16, u_global,
                    &committed, 0, 0.0, 100000.0, 0, 0.0, 0.0, 1, &trial,
                    &local_count, local_nodes, force, tangent, &error);
                CT_REQUIRE(status == CCX_OK, error.message);
                CT_CHECK(fabs(trial.pressure - 1.0) < 1.0e-8 &&
                             fabs(trial.contact_energy - 5.0e-6) < 1.0e-12 &&
                             fabs(force[0][2] + 1.0) < 1.0e-8 &&
                             fabs(tangent[2][2] - 100000.0) < 1.0e-6,
                         "回退面积 1 应一致用于压力/能量/节点力/切线");
            }
            ccx_contact_workspace_free(&workspace);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }

    /* NLGEOM 当前构型刷新侧面积至 0.8，小应变保持参考面积 0.75。 */
    {
        double u_global[16 * 6];
        double *force;
        double *tangent;
        CtLawSink sink;
        int sliding;
        for (sliding = 0; sliding <= 1; ++sliding) {
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_error_init(&error);
            CT_REQUIRE(build_stack_case(text, sizeof(text), CT_ELEMENTS,
                                        CT_BOUNDARY_STACK, CT_PROPERTIES,
                                        CT_CONTACT_NORMAL, "",
                                        "0.1,1.,1e-6,0.1\n",
                                        "NTOP,3,-2.5\n"),
                       "构造 NLGEOM 面积刷新输入失败");
            status = parse_contact_case(
                sliding ? "ct116_area_nl.inp" : "ct116_area_small.inp",
                text, &model, &spec, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            memset(&workspace, 0, sizeof(workspace));
            status = ccx_contact_workspace_build(&workspace, &model, sliding,
                                                 1.0, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            dof_count = (ccx_int)model.node_count * 6;
            force = (double *)calloc((size_t)dof_count, sizeof(*force));
            tangent = (double *)calloc(
                (size_t)dof_count * (size_t)dof_count, sizeof(*tangent));
            CT_REQUIRE(force != NULL && tangent != NULL,
                       "分配面积刷新数组失败");
            memset(u_global, 0, sizeof(u_global));
            for (i = 8; i <= 11; ++i) {
                u_global[i * 6 + 2] = -0.1;
            }
            memset(&sink, 0, sizeof(sink));
            sink.dof_count = dof_count;
            sink.force = force;
            sink.tangent = tangent;
            status = ccx_contact_assemble(&workspace, u_global, 1,
                                          ct_law_force_sink, ct_law_entry_sink,
                                          &sink, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < workspace.pairs[0].slave_count; ++i) {
                double expected = sliding ? 0.8 : 0.75;
                CT_CHECK(fabs(workspace.pairs[0].trial[i].slave_area -
                              expected) < 1.0e-12,
                         sliding ? "NLGEOM 应按当前几何刷新侧面积至 0.8" :
                                   "小应变应保持参考面积 0.75");
            }
            free(force);
            free(tangent);
            ccx_contact_workspace_free(&workspace);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试修正面积下接触律压力、弹簧力与能量的一致缩放，覆盖指数律和
 * 线性扩展初始过盈代表。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_stage116_area_laws(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    double *force = NULL;
    double *tangent = NULL;
    double area;
    ccx_int node;
    int status;
    {
        const char *contact = CT116_CONTACT_HDR "EXPONENTIAL\n1.e-4,0.01\n";
        double beta = log(100.0) / 1.0e-4;
        double d = 2.0e-5;
        double expected = 0.01 * exp(beta * d);
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        status = ct116_law_workspace("ct116_law_exp.inp", contact, &model,
                                     &spec, &workspace, &force, &tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        area = workspace.pairs[0].slave_areas[0];
        node = workspace.pairs[0].slave_nodes[0];
        status = ct_assemble_at_gap(&workspace, 0, -d, force, tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - expected) < 1.0e-8 &&
                     fabs(workspace.pairs[0].trial[0].contact_energy -
                          area * (expected - 0.01) / beta) < 1.0e-14 &&
                     fabs(force[node * 6 + 2] + area * expected) < 1.0e-8,
                 "指数律压力、能量和节点力应按 0.75 面积与 p0*exp(beta*d) 一致");
        free(force); free(tangent); ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }

    {
        const char *contact = CT116_CONTACT_HDR "LINEAR\n1.e7,3.\n";
        const double stiffness = 1.0e7;
        const double d = 0.02;
        const double epsilon = 3.0 * CT116_PI / stiffness;
        double ratio = d / epsilon;
        double factor = 0.5 + atan(ratio) / CT116_PI;
        double expected_pressure = stiffness * d * factor;
        double density = stiffness *
            (0.25 * d * d +
             (0.5 * (d * d + epsilon * epsilon) * atan(ratio) -
              0.5 * epsilon * d) / CT116_PI);
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        status = ct116_law_workspace("ct116_law_lin_ext.inp", contact, &model,
                                     &spec, &workspace, &force, &tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        area = workspace.pairs[0].slave_areas[0];
        node = workspace.pairs[0].slave_nodes[0];
        status = ct_assemble_at_gap(&workspace, 0, -d, force, tangent, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].trial[0].pressure - expected_pressure) <
                     1.0e-4 &&
                     fabs(workspace.pairs[0].trial[0].contact_energy -
                          area * density) < 1.0e-10 &&
                     fabs(force[node * 6 + 2] + area * expected_pressure) < 1.0e-4,
                 "线性扩展初始过盈压力、能量和节点力应按 0.75 面积一致");
        free(force); free(tangent); ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
}
