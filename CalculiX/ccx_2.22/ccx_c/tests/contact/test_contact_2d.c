#include "test_contact_common.h"

#define CT2D_PI 3.14159265358979323846
#define CT2D_NODES_PLANE \
    "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n" \
    "5,0,1\n6,1,1\n7,1,2\n8,0,2\n" \
    "*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n"
#define CT2D_XFIX \
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n" \
    "5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
#define CT2D_MAT \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
#define CT2D_CONTACT_LINEAR \
    "*SURFACE,NAME=SMAST\n1,S3\n" \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n" \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
#define CT2D_CONTACT_HARD \
    "*SURFACE,NAME=SMAST\n1,S3\n" \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n" \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n"
#define CT2D_CONTACT_FRICTION \
    CT2D_CONTACT_LINEAR "*FRICTION\n0.5,100000.\n"

/*
 * 构造两个叠放四节点二维实体块的完整接触输入。
 * buffer、size：输出缓冲区及大小；element：单元类型名；material：材料块；
 * section：截面块；contact：表面与接触定义；boundary：边界块；
 * step_options：*STEP 选项；step_extra：步内载荷、边界、输出块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_2d_block_case(char *buffer, size_t size, const char *element,
                               const char *material, const char *section,
                               const char *contact, const char *boundary,
                               const char *step_options,
                               const char *step_extra)
{
    int length = snprintf(
        buffer, size,
        "%s*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "%s%s%s%s*STEP%s\n*STATIC\n0.05,1.,1e-6,0.1\n%s*END STEP\n",
        CT2D_NODES_PLANE, element, material, section, contact, boundary,
        step_options, step_extra);
    return length >= 0 && (size_t)length < size;
}

/*
 * 测试二维接触解析正例与从节点面积/接触测度（厚度、节点厚度、3 节点线边）。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_2d_parser_and_areas(void)
{
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxError error;
    int status;

    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n",
                                   CT2D_CONTACT_LINEAR, CT2D_XFIX, "", ""),
               "构造二维平面应变接触解析输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_contact_case("ct2d_parse_pe.inp", text, &model, &spec,
                                &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(model.surface_count == 2 && model.contact_pair_count == 1 &&
                 model.surfaces[0].faces[0].node_count == 2,
             "二维线边主面与节点从面接触对应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 平面节点厚度：从节点面积按节点厚度加权 0.5*0.2 与 0.5*0.8。 */
    {
        const char *input =
            CT2D_NODES_PLANE
            "*ELEMENT,TYPE=CPS4,ELSET=E1\n1,1,2,3,4\n"
            "*ELEMENT,TYPE=CPS4,ELSET=E2\n2,5,6,7,8\n"
            CT2D_MAT
            "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
            "*SOLID SECTION,ELSET=E2,MATERIAL=M,NODAL THICKNESS\n"
            "*NODAL THICKNESS\n5,0.2\n6,0.8\n7,0.8\n8,0.2\n"
            CT2D_CONTACT_LINEAR "*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = ct_build_contact_workspace("ct2d_area_nodal.inp", input,
                                            &model, &spec, &workspace,
                                            &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(workspace.pairs[0].slave_areas[0] - 0.1) < 1.0e-12 &&
                     fabs(workspace.pairs[0].slave_areas[1] - 0.4) < 1.0e-12,
                 "节点厚度应逐从节点加权 tributary 面积");
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* CPS8R 元素从面（3 节点线边）：总代表面积 = 边长*厚度 = 0.4。 */
    {
        const char *input =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n"
            "9,0,1\n10,1,1\n11,1,2\n12,0,2\n13,0.5,1\n14,1,1.5\n15,0.5,2\n16,0,1.5\n"
            "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "2,9,10,11,12,13,14,15,16\n"
            CT2D_MAT "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.4\n"
            "*SURFACE,NAME=SMAST\n1,S3\n"
            "*SURFACE,NAME=SSLAV\n2,S1\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            "*STEP\n*STATIC\n*END STEP\n";
        double sum;
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = ct_build_contact_workspace("ct2d_area_cps8r.inp", input,
                                            &model, &spec, &workspace,
                                            &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        sum = workspace.pairs[0].slave_areas[0] +
              workspace.pairs[0].slave_areas[1] +
              workspace.pairs[0].slave_areas[2];
        CT_CHECK(workspace.pairs[0].slave_count == 3 &&
                     model.surfaces[0].faces[0].node_count == 3 &&
                     fabs(sum - 0.4) < 1.0e-12 &&
                     fabs(workspace.pairs[0].slave_areas[0] - 0.4 / 3.0) <
                         1.0e-12,
                 "CPS8R 三节点线边从面总面积应等于边长乘厚度");
        ccx_contact_workspace_free(&workspace);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维接触不支持组合的明确拒绝：绑定（含 NLGEOM）、材料非线性、温度、
 * 混合二维/三维单元和无效面标签。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_2d_rejections(void)
{
    char text[16384];
    const char *tie =
        "*SURFACE,NAME=SMAST\n1,S3\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
    const char *plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    const char *thermal =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n";
    const char *sections = "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";

    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections, tie, CT2D_XFIX, "", ""),
               "构造二维绑定拒绝输入失败");
    expect_analysis_error("ct2d_reject_tie.inp", text, "绑定",
                          "二维实体绑定应明确拒绝");
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections, tie, CT2D_XFIX,
                                   ",NLGEOM", ""),
               "构造二维 NLGEOM 绑定拒绝输入失败");
    expect_analysis_error("ct2d_reject_nlgeom_tie.inp", text, "绑定",
                          "二维 NLGEOM 与绑定组合应明确拒绝");
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", plastic,
                                   sections, CT2D_CONTACT_LINEAR, CT2D_XFIX,
                                   ",NLGEOM", ""),
               "构造二维 NLGEOM 塑性接触拒绝输入失败");
    expect_analysis_error("ct2d_reject_nlgeom_plastic.inp", text, "塑性",
                          "二维 NLGEOM 与材料非线性接触组合应明确拒绝");
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", thermal,
                                   sections, CT2D_CONTACT_LINEAR, CT2D_XFIX,
                                   "", "*TEMPERATURE\nNALL,10.\n"),
               "构造二维温度接触拒绝输入失败");
    expect_analysis_error("ct2d_reject_temp.inp", text, "温度",
                          "二维温度载荷与接触组合应明确拒绝");
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections,
                                   "*SURFACE,NAME=SMAST\n1,S9\n"
                                   "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
                                   "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
                                   "SSLAV,SMAST\n*SURFACE INTERACTION,NAME=SI1\n"
                                   "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
                                   "1000000.\n",
                                   CT2D_XFIX, "", ""),
               "构造无效二维面标签输入失败");
    expect_parse_error("ct2d_reject_face.inp", text, "面编号",
                       "无效二维实体面标签应明确报错");

    {
        const char *mixed =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
            "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=CPE4,ELSET=E2\n2,9,10,11,12\n"
            "*NSET,NSET=NSLAV\n5,6,7,8\n"
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            CT2D_MAT
            "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
            "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
            "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
            "9,1,2\n12,1,2\n"
            "*STEP\n*STATIC\n*END STEP\n";
        expect_analysis_error("ct2d_reject_mixed.inp", mixed, "混合",
                              "二维与三维混合接触模型应明确拒绝");
    }
}

/*
 * 测试二维平面应变/平面应力/轴对称接触端到端求解、HARD 律与摩擦状态。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_2d_blocks(void)
{
    static const char *const sections =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";
    static const char *const load_plane =
        "*CLOAD\n7,2,-0.5\n8,2,-0.5\n";
    double eeff = 1000.0 * 0.7 / (1.3 * 0.4);
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction;
    ccx_int i;
    int status;

    /* 平面应变线弹性：K=1e6，压力 1，两节点面积 0.5。 */
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections, CT2D_CONTACT_LINEAR, CT2D_XFIX,
                                   "", load_plane),
               "构造平面应变接触块失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_pe_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 2, "应写出两条从节点状态");
    reaction = 0.0;
    for (i = 0; i < 2; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(state->active == 1 && state->stick == 1 &&
                     fabs(state->pressure - 1.0) < 1.0e-6 &&
                     fabs(state->gap + 1.0e-6) < 1.0e-9 &&
                     fabs(state->slave_area - 0.5) < 1.0e-12 &&
                     state->normal[0] == 0.0 &&
                     fabs(state->normal[1] - 1.0) < 1.0e-12 &&
                     state->normal[2] == 0.0 &&
                     state->traction[0] == 0.0 &&
                     state->local_traction[1] == 0.0,
                 "平面应变接触压力/间隙/面积/面内法向应正确");
    }
    CT_CHECK(fabs(result.displacements[4 * 3 + 1] +
                  (1.0 / eeff + 1.0e-6)) < 2.0e-7,
             "平面应变从节点位移应符合两串联块与罚弹簧解析");
    for (i = 0; i < 2; ++i) {
        reaction += result.reactions[i * 3 + 1];
    }
    CT_CHECK(fabs(reaction - 1.0) < 1.0e-5 &&
                 result.reactions[3 * 0 + 2] == 0.0 &&
                 result.reactions[4 * 3 + 2] == 0.0 &&
                 result.max_free_residual < 1.0e-6 &&
                 result.increment_count >= 1,
             "平面应变接触反力应平衡且 z 向自由度保持零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* HARD 接触律：默认法向刚度 50*E，压力 1 对应间隙 -2e-5。 */
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections, CT2D_CONTACT_HARD, CT2D_XFIX,
                                   "", load_plane),
               "构造 HARD 接触块失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_hard_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 2, "HARD 应写出两条状态");
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(state->active == 1 &&
                     fabs(state->pressure - 1.0) < 1.0e-6 &&
                     fabs(state->gap + 2.0e-5) < 1.0e-8,
                 "HARD 接触应满足默认 50E 罚刚度");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 平面应力厚度 0.5：面积 0.5，压力 2，间隙 -2e-6。 */
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPS4", CT2D_MAT,
                                   "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.5\n",
                                   CT2D_CONTACT_LINEAR, CT2D_XFIX, "",
                                   load_plane),
               "构造平面应力接触块失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_ps_block.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 2,
               "平面应力应写出两条状态");
    reaction = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        const CcxContactStatus *state = &result.contact_statuses[i];
        CT_CHECK(state->active == 1 &&
                     fabs(state->pressure - 2.0) < 1.0e-6 &&
                     fabs(state->gap + 2.0e-6) < 1.0e-9 &&
                     fabs(state->slave_area - 0.25) < 1.0e-12,
                 "平面应力接触面积应含截面厚度");
    }
    for (i = 0; i < 2; ++i) {
        reaction += result.reactions[i * 3 + 1];
    }
    CT_CHECK(fabs(reaction - 1.0) < 1.0e-5,
             "平面应力接触反力应平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 轴对称 CAX4：2*pi*r 面积 π 与 2π，压力 4/3 与 5/6。 */
    {
        const char *axisym =
            "*NODE\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n5,1,1\n6,2,1\n7,2,2\n8,1,2\n"
            "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
            "*NSET,NSET=NSLAV\n5,6\n"
            CT2D_MAT
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
            CT2D_CONTACT_LINEAR
            "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n"
            "5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
            "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
            "*CLOAD\n7,2,-5.235987755982989\n8,2,-4.188790204786390\n"
            "*CONTACT PRINT\nCDIS,CSTR,CELS,CF\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct2d_cax_block.inp", axisym, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_REQUIRE(result.contact_status_count == 2,
                   "轴对称接触应写出两条状态");
        CT_CHECK(fabs(result.contact_statuses[0].slave_area - CT2D_PI) <
                     1.0e-10 &&
                     fabs(result.contact_statuses[1].slave_area -
                          2.0 * CT2D_PI) < 1.0e-10 &&
                     fabs(result.contact_statuses[0].pressure - 4.0 / 3.0) <
                         1.0e-3 &&
                     fabs(result.contact_statuses[1].pressure - 5.0 / 6.0) <
                         1.0e-3 &&
                     fabs((CT2D_PI * result.contact_statuses[0].pressure +
                           2.0 * CT2D_PI *
                               result.contact_statuses[1].pressure) /
                              (3.0 * CT2D_PI) -
                          1.0) < 1.0e-6 &&
                     fabs(result.contact_statuses[0].gap +
                          result.contact_statuses[0].pressure / 1.0e6) <
                         1.0e-9,
                 "轴对称从节点面积应为 2*pi*r 加权且压力符合等效节点力");
        reaction = 0.0;
        for (i = 0; i < 2; ++i) {
            reaction += result.reactions[i * 3 + 1];
        }
        CT_CHECK(fabs(reaction - 3.0 * CT2D_PI) < 1.0e-4,
                 "轴对称接触总反力应等于 2*pi*r 面积上的总压力");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 摩擦粘着：水平载荷 0.1 小于容量，切向接触力与之平衡。 */
    CT_REQUIRE(build_2d_block_case(
                   text, sizeof(text), "CPE4", CT2D_MAT, sections,
                   CT2D_CONTACT_FRICTION,
                   "*BOUNDARY\n1,1,2\n2,1,2\n", "",
                   "*CLOAD\n7,2,-0.5\n8,2,-0.5\n7,1,0.05\n8,1,0.05\n"),
               "构造二维粘着摩擦块失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_friction_stick.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        double tangential = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *state = &result.contact_statuses[i];
            CT_CHECK(state->active == 1 && state->stick == 1 &&
                         vector_length(state->traction) <
                             0.5 * state->pressure + 1.0e-8 &&
                         state->traction[2] == 0.0 &&
                         state->local_traction[1] == 0.0,
                     "未超过摩擦容量时应粘着且面外分量为零");
            tangential += state->slave_area * state->traction[0];
        }
        CT_CHECK(fabs(tangential + 0.1) < 1.0e-4,
                 "粘着切向接触力合力应平衡水平载荷");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维接触滑动/粘着阈值、历史工作区、接触输出与初始间隙分离/闭合。
 * 无参数、无返回值；检查结果计入接触测试计数。
 */
void test_contact_2d_sliding_gap_output(void)
{
    static const char *const sections =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace workspace;
    CcxStaticResult result;
    CcxError error;
    double *u_global = NULL;
    double *force = NULL;
    double *tangent = NULL;
    CtLawSink sink;
    ccx_int dof_count;
    int status;
    int i;

    /* 工作区滑动与粘着：法向过盈 1e-4，切向 0.01 超过阈值，1e-4 未超过。 */
    CT_REQUIRE(build_2d_block_case(text, sizeof(text), "CPE4", CT2D_MAT,
                                   sections, CT2D_CONTACT_FRICTION, CT2D_XFIX,
                                   "", ""),
               "构造二维滑动摩擦工作区输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = ct_build_contact_workspace("ct2d_friction_ws.inp", text, &model,
                                        &spec, &workspace, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    dof_count = (ccx_int)model.node_count * 6;
    u_global = (double *)calloc((size_t)dof_count, sizeof(*u_global));
    force = (double *)calloc((size_t)dof_count, sizeof(*force));
    tangent = (double *)calloc((size_t)dof_count * (size_t)dof_count,
                               sizeof(*tangent));
    CT_REQUIRE(u_global != NULL && force != NULL && tangent != NULL,
               "分配摩擦工作区数组失败");
    sink.dof_count = dof_count;
    sink.force = force;
    sink.tangent = tangent;
    for (i = 0; i < 2; ++i) {
        ccx_int node = workspace.pairs[0].slave_nodes[i];
        u_global[node * 6 + 1] = -1.0e-4;
        u_global[node * 6 + 0] = 0.01;
    }
    memset(force, 0, (size_t)dof_count * sizeof(*force));
    memset(tangent, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*tangent));
    status = ccx_contact_assemble(&workspace, u_global, 1,
                                  ct_law_force_sink, ct_law_entry_sink, &sink,
                                  &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        const CcxContactNodeState *state = &workspace.pairs[0].trial[0];
        CT_CHECK(state->active == 1 && state->stick == 0 &&
                     fabs(state->pressure - 100.0) < 1.0e-6 &&
                     fabs(vector_length(state->traction) - 50.0) < 1.0e-5 &&
                     fabs(state->local_traction[0]) < 50.0 + 1.0e-5 &&
                     fabs(state->local_traction[0]) > 50.0 - 1.0e-5 &&
                     state->slip > 0.0,
                 "超过库仑容量时二维接触应滑动且切向应力等于 mu*p");
    }
    {
        int zero_ok = 1;
        ccx_int a;
        for (a = 0; a < dof_count; ++a) {
            if (a % 6 == 2 && force[a] != 0.0) {
                zero_ok = 0;
            }
        }
        for (a = 0; a < dof_count * dof_count; ++a) {
            ccx_int row = a / dof_count;
            ccx_int col = a % dof_count;
            if ((row % 6 == 2 || col % 6 == 2) && tangent[a] != 0.0) {
                zero_ok = 0;
            }
        }
        CT_CHECK(zero_ok,
                 "二维接触力和切线只装配到全局 x/y 自由度，z 分量零");
    }
    for (i = 0; i < 2; ++i) {
        ccx_int node = workspace.pairs[0].slave_nodes[i];
        u_global[node * 6 + 0] = 1.0e-4;
    }
    memset(force, 0, (size_t)dof_count * sizeof(*force));
    memset(tangent, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*tangent));
    status = ccx_contact_assemble(&workspace, u_global, 0,
                                  ct_law_force_sink, NULL, &sink, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        const CcxContactNodeState *state = &workspace.pairs[0].trial[0];
        CT_CHECK(state->active == 1 && state->stick == 1 &&
                     fabs(fabs(state->local_traction[0]) - 10.0) < 1.0e-4,
                 "小于摩擦刚度阈值时应粘着且切向应力等于 Kt*位移");
    }
    free(u_global);
    free(force);
    free(tangent);
    ccx_contact_workspace_free(&workspace);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 接触输出：DAT 块标题/数值与 FRD 六分量块面外零分量。 */
    CT_REQUIRE(build_2d_block_case(
                   text, sizeof(text), "CPE4", CT2D_MAT, sections,
                   CT2D_CONTACT_LINEAR, CT2D_XFIX, "",
                   "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"
                   "*CONTACT PRINT\nCDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                   "*CONTACT FILE,FREQUENCY=1\nCDISP,CSTRESS\n"),
               "构造二维接触输出输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2d_output.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        const char *prefix = "ct2d_output_out";
        char path[1200];
        char dat_path[1300];
        char frd_path[1300];
        double dat_values[3];
        double frd_values[6];
        snprintf(path, sizeof(path), "%s/%s", g_ct_workdir, prefix);
        status = ccx_output_write_results(&model, &spec, &result, path,
                                          &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", path);
        CT_CHECK(dat_contact_lookup(dat_path,
                                    "relative contact displacement", 5,
                                    dat_values, 1) &&
                     fabs(dat_values[0] + 1.0e-6) < 1.0e-9 &&
                     fabs(dat_values[1]) < 1.0e-12 &&
                     fabs(dat_values[2]) < 1.0e-12 &&
                     dat_contact_lookup(dat_path, "contact stress", 5,
                                        dat_values, 1) &&
                     fabs(dat_values[0] - 1.0) < 1.0e-6 &&
                     fabs(dat_values[1]) < 1.0e-12 &&
                     fabs(dat_values[2]) < 1.0e-12,
                 "二维接触 DAT 位移与应力块应正确输出");
        CT_CHECK(file_contains(dat_path, "contact spring energy") &&
                     file_contains(dat_path, "2.500000E-07") &&
                     file_contains(dat_path, "total surface force"),
                     "二维接触 DAT 能量/力/数量块应正确输出");
        CT_CHECK(frd_contact_row(frd_path, 5, frd_values) &&
                     fabs(frd_values[0] + 1.0e-6) < 1.0e-9 &&
                     fabs(frd_values[1]) < 1.0e-12 &&
                     fabs(frd_values[2]) < 1.0e-12 &&
                     fabs(frd_values[3] - 1.0) < 1.0e-6 &&
                     fabs(frd_values[4]) < 1.0e-12 &&
                     fabs(frd_values[5]) < 1.0e-12,
                 "二维接触 FRD 六分量块面外分量应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 初始间隙 0.01：小幅下移保持分离，大幅下移闭合接触并满足解析。 */
    for (i = 0; i < 2; ++i) {
        double displacement = (i == 0) ? -0.005 : -0.02;
        double pressure = (i == 0)
                              ? 0.0
                              : 0.01 / (2.0 / (1000.0 * 0.7 / (1.3 * 0.4)) +
                                        1.0 / 1000.0);
        const char *gap_input =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
            "5,0,1.01\n6,1,1.01\n7,1,2.01\n8,0,2.01\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
            "*NSET,NSET=NSLAV\n5,6\n"
            CT2D_MAT
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
            "*SURFACE,NAME=SMAST\n1,S3\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
            CT2D_XFIX
            "*STEP\n*STATIC\n0.05,1.,1e-8,0.1\n"
            "*BOUNDARY\n7,2,2,%.6f\n8,2,2,%.6f\n*END STEP\n";
        char gap_text[16384];
        CT_REQUIRE(snprintf(gap_text, sizeof(gap_text), gap_input,
                            displacement, displacement) <
                       (int)sizeof(gap_text),
                   "构造二维初始间隙输入失败");
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        ccx_error_init(&error);
        status = run_contact_case("ct2d_gap.inp", gap_text, &model, &spec,
                                  &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        if (i == 0) {
            CT_CHECK(result.contact_status_count == 2 &&
                         result.contact_statuses[0].active == 0 &&
                         result.contact_statuses[0].pressure == 0.0 &&
                         fabs(result.contact_statuses[0].gap - 0.005) <
                             1.0e-8 &&
                         fabs(result.contact_statuses[1].gap - 0.005) <
                             1.0e-8,
                     "初始间隙未闭合时接触应失活且间隙保持正值");
        } else {
            CT_CHECK(result.contact_status_count == 2 &&
                         result.contact_statuses[0].active == 1 &&
                         result.contact_statuses[1].active == 1 &&
                         fabs(result.contact_statuses[0].pressure - pressure) <
                             1.0e-5 &&
                         fabs(result.contact_statuses[0].gap +
                              pressure / 1000.0) < 1.0e-8,
                     "初始间隙闭合后接触应激活并满足两串联块解析");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
