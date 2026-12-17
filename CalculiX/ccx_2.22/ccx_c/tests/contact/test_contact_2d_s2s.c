#include "test_contact_common.h"
#define PI2 3.14159265358979323846
static const char *const QNODES =
    "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
    "*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NTOP\n7,8\n*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n";
static const char *const ANODES =
    "*NODE\n1,1,0\n2,2,0\n3,2,1\n4,1,1\n5,1,1\n6,2,1\n7,2,2\n8,1,2\n"
    "*NSET,NSET=NSLAV\n5,6\n*NSET,NSET=NTOP\n7,8\n*NSET,NSET=NALL\n1,2,3,4,5,6,7,8\n";
static const char *const QELEMS =
    "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n";
static const char *const XFIX =
    "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n7,1,1\n8,1,1\n";
static const char *const MAT = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n";
static const char *const SEC = "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";
static const char *const LIN =
    "*SURFACE INTERACTION,NAME=SI1\n"
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n";
/*
 * 构造二维两叠块面面接触输入。
 * buffer、size：输出缓冲区与容量；nodes、elements、material、section、
 * pair_extra、interaction、boundary、step_options、increment、step_extra
 * 依次为节点、单元、材料、截面、接触对追加选项、相互作用、边界、*STEP
 * 选项、*STATIC 数据行和步内附加块。返回值：成功返回 1，容量不足返回 0。
 */
static int build_case(char *buffer, size_t size, const char *nodes,
                      const char *elements, const char *material,
                      const char *section, const char *pair_extra,
                      const char *interaction, const char *boundary,
                      const char *step_options, const char *increment,
                      const char *step_extra)
{
    int n = snprintf(buffer, size,
        "%s%s%s%s*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE%s\n"
        "SSLAV,SMAST\n%s%s*STEP%s\n*STATIC\n%s%s*END STEP\n",
        nodes, elements, material, section, pair_extra, interaction,
        boundary, step_options, increment, step_extra);
    return n >= 0 && (size_t)n < size;
}
/*
 * 初始化对象并运行二维面面静力输入。
 * name、text：输入名与文本；model、spec、result、error：输出对象。
 * 返回值：解析或求解状态码。
 */
static int run_case(const char *name, const char *text, CcxModel *model,
                    CcxAnalysisSpec *spec, CcxStaticResult *result,
                    CcxError *error)
{
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    ccx_error_init(error);
    return run_contact_case(name, text, model, spec, result, error);
}
/*
 * 测试二维 CPE/CPS/CAX 面面解析正例与节点从面、MORTAR、未知类型、非法面、
 * SMALL SLIDING 节点面及平面/轴对称混合拒绝。
 * 无参数、无返回值；结果计入接触测试计数。
 */
void test_contact_2d_s2s_parser_validation(void)
{
    static const char *const types[3] = {"CPE4", "CPS4", "CAX4"};
    static const char *const nodes[3] = {QNODES, QNODES, ANODES};
    static const char *const tokens[5] = {"SURFACE TO SURFACE", "MORTAR",
                                          "只支持 TYPE", "面编号", ""};
    char text[16384], elems[256];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status, k;
    for (k = 0; k < 3; ++k) {
        snprintf(elems, sizeof(elems),
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n",
                 types[k]);
        CT_REQUIRE(build_case(text, sizeof(text), nodes[k], elems, MAT, SEC,
                              "", LIN, XFIX, "", "", ""),
                   "构造二维面面解析正例失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        status = parse_contact_case("ct2ds2s_parse.inp", text, &model, &spec,
                                    &error);
        CT_CHECK(status == CCX_OK && model.contact_pair_count == 1 &&
                     model.contact_pairs[0].type == 2 &&
                     model.surfaces[0].faces[0].node_count == 2,
                 "二维 CPE/CPS/CAX 面面接触应正确解析");
        ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT, SEC,
                          ",SMALL SLIDING", LIN, XFIX, "", "", ""),
               "构造 SMALL SLIDING 面面解析输入失败");
    ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
    status = parse_contact_case("ct2ds2s_small.inp", text, &model, &spec,
                                &error);
    CT_CHECK(status == CCX_OK && model.contact_pairs[0].type == 2,
             "面面接触 SMALL SLIDING 应按旧程序规则接受");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    for (k = 0; k < 5; ++k) {
        const char *slave = (k == 0 || k == 4)
            ? "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            : "*SURFACE,NAME=SSLAV\n2,S1\n";
        const char *face = (k == 4) ? "1,S9\n" : "1,S3\n";
        const char *pair = (k == 3)
            ? "*CONTACT PAIR,INTERACTION=SI1,SMALL SLIDING,TYPE=NODE TO SURFACE\n"
              "SSLAV,SMAST\n"
            : "";
        if (k == 3) {
            snprintf(text, sizeof(text),
                     "%s%s%s%s*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV,"
                     "TYPE=NODE\nNSLAV\n%s*STEP\n*STATIC\n*END STEP\n",
                     QNODES, QELEMS, MAT, SEC, pair);
            expect_parse_error("ct2ds2s_n2s_small.inp", text, "SMALL SLIDING",
                               "节点从面 SMALL SLIDING 应明确拒绝");
            continue;
        }
        snprintf(text, sizeof(text),
                 "%s%s%s%s*SURFACE,NAME=SMAST\n%s%s"
                 "*CONTACT PAIR,INTERACTION=SI1,TYPE=%s\nSSLAV,SMAST\n"
                 "*STEP\n*STATIC\n*END STEP\n", QNODES, QELEMS, MAT, SEC,
                 face, slave,
                 k == 0 ? "SURFACE TO SURFACE" :
                 (k == 1 ? "MORTAR" : (k == 2 ? "UNKNOWN" : "SURFACE TO SURFACE")));
        expect_parse_error(k == 0 ? "ct2ds2s_node_slave.inp" :
                           (k == 1 ? "ct2ds2s_mortar.inp" :
                            (k == 2 ? "ct2ds2s_unknown.inp" : "ct2ds2s_badface.inp")),
                           text, tokens[k], "二维面面非法定义应明确拒绝");
    }
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
             "*ELEMENT,TYPE=CAX4,ELSET=EALL\n2,5,6,7,8\n%s%s"
             "*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
             "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
             "SSLAV,SMAST\n%s*STEP\n*STATIC\n*END STEP\n",
             QNODES, MAT, SEC, LIN);
    expect_analysis_error("ct2ds2s_mixed.inp", text, "不能混合平面和轴对称",
                          "二维面面平面与轴对称混合应明确拒绝");
}
/*
 * 测试二维平面应变/平面应力面面 LINEAR/HARD/EXPONENTIAL/TABULAR 解析平衡、
 * 摩擦粘着/滑动、CLEARANCE/ADJUST 与接触 DAT/FRD 输出。
 * 无参数、无返回值；结果计入接触测试计数。
 */
void test_contact_2d_s2s_plane_laws_and_output(void)
{
    char text[16384], inter[512], path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxContactWorkspace ws;
    CcxStaticResult result;
    CcxError error;
    double eeff = 1000.0 * 0.7 / (1.3 * 0.4), reaction;
    ccx_int i;
    int status;
    CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT, SEC, "",
                          LIN, XFIX, "", "0.05,1.,1e-6,0.1\n",
                          "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"
                          "*CONTACT PRINT\nCDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
                          "*CONTACT FILE\nCDIS,CSTR\n"),
               "构造平面应变二维面面 LINEAR 输入失败");
    status = run_case("ct2ds2s_pe.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_REQUIRE(result.contact_status_count == 2, "应有两个线边积分片");
    reaction = 0.0;
    for (i = 0; i < 2; ++i) {
        const CcxContactStatus *s = &result.contact_statuses[i];
        CT_CHECK(s->surface_to_surface == 1 && s->active == 1 &&
                 s->slave_element_index == 1 && s->slave_face == 1 &&
                 s->slave_face_node_count == 2 &&
                 fabs(s->slave_area - 0.5) < 1e-12 &&
                 fabs(s->pressure - 1.0) < 1e-6 &&
                 fabs(s->gap + 1e-6) < 1e-9 &&
                 fabs(s->normal[1] - 1.0) < 1e-12 && s->normal[2] == 0.0 &&
                 s->traction[2] == 0.0 && s->local_traction[1] == 0.0 &&
                 s->local_relative[1] == 0.0,
                 "二维面面 LINEAR 面积/压力/间隙与面外零分量应正确");
    }
    for (i = 0; i < 8; ++i) { reaction += result.reactions[i * 3 + 1]; }
    CT_CHECK(fabs(result.displacements[4 * 3 + 1] +
                  (1.0 / eeff + 1.0e-6)) < 2e-7 &&
             fabs(reaction - 1.0) < 1e-5 && result.reactions[4 * 3 + 2] == 0.0 &&
             result.max_free_residual < 1e-6,
             "平面应变面面接触位移/反力应与解析及 z 零约束一致");
    snprintf(path, sizeof(path), "%s/ct2ds2s_pe_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s/ct2ds2s_pe_out.dat", g_ct_workdir);
    CT_CHECK(file_contains(path, "relative contact displacement (slave element+face") &&
             file_contains(path, "contact stress (slave element+face") &&
             file_contains(path, "contact spring energy (slave element+face") &&
             file_contains(path, "total number of contact elements") &&
             file_contains(path, "total surface force"),
             "二维面面 DAT 应写出面面格式接触输出块");
    snprintf(path, sizeof(path), "%s/ct2ds2s_pe_out.frd", g_ct_workdir);
    {
        double r5[6], r6[6];
        CT_CHECK(file_contains(path, " -4  CONTACT     6    1") &&
                 count_frd_contact_rows(path) == 2 &&
                 frd_contact_row(path, 5, r5) && frd_contact_row(path, 6, r6) &&
                 fabs(r5[0] + 1e-6) < 1e-9 && fabs(r5[3] - 1.0) < 1e-6 &&
                 r5[3] > 0.0 && fabs(r5[2]) < 1e-12 && fabs(r5[5]) < 1e-12 &&
                 fabs(r6[0] + 1e-6) < 1e-9,
                 "二维面面 FRD 应输出两从节点及面外零剪切/滑移");
    }
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    {
        const char *elems = "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n";
        const char *sec = "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.5\n";
        CT_REQUIRE(build_case(text, sizeof(text), QNODES, elems, MAT, sec, "",
                              LIN, XFIX, "", "0.05,1.,1e-6,0.1\n",
                              "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"),
                   "构造平面应力二维面面输入失败");
        status = run_case("ct2ds2s_ps.inp", text, &model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        reaction = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *s = &result.contact_statuses[i];
            reaction += s->pressure * s->slave_area;
            CT_CHECK(fabs(s->slave_area - 0.25) < 1e-12 &&
                     fabs(s->pressure - 2.0) < 1e-6 &&
                     fabs(s->gap + 2e-6) < 1e-9,
                     "平面应力面面接触面积应含厚度且压力为力/面积");
        }
        CT_CHECK(fabs(reaction - 1.0) < 1e-5 &&
                 fabs(result.displacements[4 * 3 + 1] +
                      (1.0 / (1000.0 / 0.91 * 0.5) + 2e-6)) < 5e-6,
                 "平面应力面面接触位移与反力应满足两串联块解析");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        static const char *const laws[3] = {
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n",
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n1.e-3,2.\n",
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n0.,0.\n100.,1.e-2\n"};
        const double gap_exp[3] = { -2e-5, -log(0.5) * 1e-3 / log(100.0), -1e-4 };
        int k;
        for (k = 0; k < 3; ++k) {
            CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT,
                                  SEC, "", laws[k], XFIX, "",
                                  "0.05,1.,1e-6,0.1\n",
                                  "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"),
                       "构造二维面面接触律输入失败");
            status = run_case("ct2ds2s_law.inp", text, &model, &spec,
                              &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            CT_CHECK(result.contact_status_count == 2 &&
                     fabs(result.contact_statuses[0].pressure - 1.0) < 1e-4 &&
                     fabs(result.contact_statuses[0].gap - gap_exp[k]) <
                         1e-6 * fmax(1.0, fabs(gap_exp[k])),
                     "二维面面 HARD/EXPONENTIAL/TABULAR 应满足接触律");
            ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
        }
    }
    {
        const char *clear = "*CLEARANCE,MASTER=SMAST,SLAVE=SSLAV,VALUE=-0.001\n";
        double *uz, *fo, *ta;
        CtLawSink sink;
        ccx_int nd;
        snprintf(text, sizeof(text),
                 "%s%s%s%s*SURFACE,NAME=SMAST\n1,S3\n*SURFACE,NAME=SSLAV\n2,S1\n"
                 "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
                 "SSLAV,SMAST\n%s%s%s*STEP\n*STATIC\n0.05,1.,1e-6,0.1\n"
                 "*END STEP\n", QNODES, QELEMS, MAT, SEC, LIN, clear, XFIX);
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        status = parse_contact_case("ct2ds2s_clear.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 4; i < 8; ++i) { model.nodes[i].xyz[1] += 0.002; }
        memset(&ws, 0, sizeof(ws));
        status = ccx_contact_workspace_build(&ws, &model, 0, 1.0, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        nd = (ccx_int)model.node_count * 6;
        uz = (double *)calloc((size_t)nd, sizeof(*uz));
        fo = (double *)calloc((size_t)nd, sizeof(*fo));
        ta = (double *)calloc((size_t)nd * (size_t)nd, sizeof(*ta));
        CT_REQUIRE(uz != NULL && fo != NULL && ta != NULL,
                   "分配二维面面 CLEARANCE 数组失败");
        sink.dof_count = nd; sink.force = fo; sink.tangent = ta;
        status = ccx_contact_assemble(&ws, uz, 1, ct_law_force_sink,
                                      ct_law_entry_sink, &sink, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(fabs(ws.pairs[0].patches[0].trial.gap + 0.001) < 1e-10 &&
                 fabs(ws.pairs[0].patches[0].trial.pressure - 1000.0) < 1e-3,
                 "二维面面 CLEARANCE 应平移为目标间隙");
        free(uz); free(fo); free(ta);
        ccx_contact_workspace_free(&ws);
        ccx_analysis_spec_free(&spec); ccx_model_free(&model);
        CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT, SEC,
                              ",ADJUST=0.005", LIN, XFIX, "",
                              "0.05,1.,1e-6,0.1\n",
                              "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"),
                   "构造二维 ADJUST 输入失败");
        ccx_model_init(&model); ccx_analysis_spec_init(&spec); ccx_error_init(&error);
        status = parse_contact_case("ct2ds2s_adjust.inp", text, &model, &spec,
                                    &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        for (i = 4; i < 8; ++i) { model.nodes[i].xyz[1] += 0.002; }
        ccx_static_result_init(&result);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.contact_status_count == 2 &&
                 result.contact_statuses[0].active == 1 &&
                 fabs(result.contact_statuses[0].pressure - 1.0) < 1e-4 &&
                 fabs(result.contact_statuses[0].gap + 1e-6) < 1e-7,
                 "二维面面 ADJUST 应移除初始间隙");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        const double mus[2] = {5.0, 0.05};
        const char *bcs[2] = {
            "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
            "7,1,1,0.01\n8,1,1,0.01\n7,2,2,-0.05\n8,2,2,-0.05\n",
            "*BOUNDARY\n1,1,2\n2,1,2\n3,1,2\n4,1,2\n"
            "7,1,1,0.1\n8,1,1,0.1\n7,2,2,-0.05\n8,2,2,-0.05\n"};
        int k;
        for (k = 0; k < 2; ++k) {
            int sliding = 0;
            snprintf(inter, sizeof(inter),
                     "*SURFACE INTERACTION,NAME=SI1\n"
                     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n"
                     "1000000.\n*FRICTION\n%.3g,100000.\n", mus[k]);
            CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT,
                                  SEC, "", inter, bcs[k], ",NLGEOM",
                                  "0.05,1.,1e-6,0.1\n", ""),
                       "构造二维面面摩擦输入失败");
            status = run_case(k == 0 ? "ct2ds2s_stick.inp" : "ct2ds2s_slip.inp",
                              text, &model, &spec, &result, &error);
            CT_REQUIRE(status == CCX_OK, error.message);
            for (i = 0; i < result.contact_status_count; ++i) {
                const CcxContactStatus *s = &result.contact_statuses[i];
                if (s->stick == 0 && s->slip > 0.0) { ++sliding; }
                if (k == 0 && (s->stick != 1 || fabs(s->slip) >= 1e-12)) {
                    sliding = -1;
                }
                if (k == 1 && (vector_length(s->traction) >
                               mus[k] * s->pressure * 1.0001 + 1e-6 ||
                               s->local_traction[1] != 0.0)) {
                    sliding = -1;
                }
            }
            CT_CHECK(k == 0 ? sliding == 0 : sliding > 0,
                     "二维面面摩擦粘着/滑动状态应符合库仑条件");
            ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
        }
    }
}
/*
 * 测试 CPS8R 三节点线边、轴对称 2*pi*r 测度、NLGEOM 有限滑动倾斜压缩
 * 及小应变 J2 塑性组合。
 * 无参数、无返回值；结果计入接触测试计数。
 */
void test_contact_2d_s2s_cps8r_axisym_nlgeom(void)
{
    const char *cps_nodes =
        "*NODE,NSET=NALL\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0.5,0\n6,1,0.5\n"
        "7,0.5,1\n8,0,0.5\n9,0,1\n10,1,1\n11,1,2\n12,0,2\n13,0.5,1\n"
        "14,1,1.5\n15,0.5,2\n16,0,1.5\n";
    const char *cps_elems =
        "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "2,9,10,11,12,13,14,15,16\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double area, force, eeff = 1000.0 * 0.7 / (1.3 * 0.4);
    ccx_int i;
    int status;
    CT_REQUIRE(build_case(text, sizeof(text), cps_nodes, cps_elems, MAT,
                          "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.4\n", "",
                          LIN, "*BOUNDARY\nNALL,1,1\n1,2,2\n2,2,2\n5,2,2\n",
                          "", "0.1,1.,1e-6,0.1\n",
                          "*CLOAD\n11,2,-0.0666666666667\n12,2,-0.0666666666667\n"
                          "15,2,-0.2666666666667\n"),
               "构造 CPS8R 面面输入失败");
    status = run_case("ct2ds2s_cps8r.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    area = 0.0; force = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        area += result.contact_statuses[i].slave_area;
        force += result.contact_statuses[i].slave_area *
                 result.contact_statuses[i].pressure;
    }
    CT_CHECK(result.contact_status_count == 3 && fabs(area - 0.4) < 1e-12 &&
             fabs(force - 0.4) < 1e-5 &&
             result.contact_statuses[0].slave_face_node_count == 3 &&
             fabs(result.contact_statuses[0].pressure - 1.0) < 1e-4,
             "CPS8R 三节点线边面面接触面积/压力应满足解析");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    CT_REQUIRE(build_case(text, sizeof(text), ANODES,
                          "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n",
                          MAT, "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n", "",
                          LIN, XFIX, "", "0.1,1.,1e-6,0.1\n",
                          "*CLOAD\n7,2,-5.235987755982989\n"
                          "8,2,-4.188790204786390\n*CONTACT PRINT\nCF\n"),
               "构造 CAX 面面输入失败");
    status = run_case("ct2ds2s_cax.inp", text, &model, &spec, &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    area = 0.0; force = 0.0;
    for (i = 0; i < result.contact_status_count; ++i) {
        area += result.contact_statuses[i].slave_area;
        force += result.contact_statuses[i].slave_area *
                 result.contact_statuses[i].pressure;
    }
    CT_CHECK(result.contact_status_count == 2 &&
             fabs(area - 3.0 * PI2) < 1e-9 &&
             fabs(force - 3.0 * PI2) < 1e-4 &&
             fabs(result.reactions[1] + result.reactions[4] - 3.0 * PI2) < 1e-4,
             "轴对称面面 2*pi*r 测度/压力/反力应满足解析");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    {
        const char *bc =
            "*BOUNDARY\n1,1,2\n2,1,2\n4,1,2\n3,1,1,0.1\n3,2,2,0.15\n"
            "7,1,1\n8,1,1\n7,2,2,-0.2\n8,2,2,-0.2\n";
        double len = sqrt(1.1 * 1.1 + 0.15 * 0.15), nx = -0.15 / len,
               ny = 1.1 / len, slen;
        CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, MAT, SEC,
                              "", LIN, bc, ",NLGEOM", "0.05,1.,1e-6,0.1\n", ""),
                   "构造二维面面倾斜 NLGEOM 输入失败");
        status = run_case("ct2ds2s_tilt.inp", text, &model, &spec, &result,
                          &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        slen = sqrt((1.0 + result.displacements[5 * 3] -
                     result.displacements[4 * 3]) *
                    (1.0 + result.displacements[5 * 3] -
                     result.displacements[4 * 3]) +
                    (result.displacements[5 * 3 + 1] -
                     result.displacements[4 * 3 + 1]) *
                    (result.displacements[5 * 3 + 1] -
                     result.displacements[4 * 3 + 1]));
        area = 0.0;
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *s = &result.contact_statuses[i];
            area += s->slave_area;
            CT_CHECK(s->active == 1 && fabs(s->normal[0] - nx) < 1e-6 &&
                     fabs(s->normal[1] - ny) < 1e-6 && fabs(s->normal[2]) < 1e-12 &&
                     fabs(s->pressure + 1.0e6 * s->gap) <
                         1e-3 * fmax(1.0, s->pressure),
                     "二维面面 NLGEOM 法向应随主面转动并满足线性律");
        }
        CT_CHECK(result.contact_status_count == 2 &&
                 fabs(area - slen) < 1e-6 && result.increment_count >= 5 &&
                 result.max_free_residual < 1e-5,
                 "二维面面 NLGEOM 当前面积/多增量收敛应正确");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
    {
        const char *plastic = "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                              "*PLASTIC\n0.2,0.\n1.,0.1\n";
        CT_REQUIRE(build_case(text, sizeof(text), QNODES, QELEMS, plastic,
                              SEC, "", LIN, XFIX, "", "0.05,1.,1e-6,0.1\n",
                              "*CLOAD\n7,2,-0.5\n8,2,-0.5\n"),
                   "构造二维面面 J2 输入失败");
        status = run_case("ct2ds2s_j2.inp", text, &model, &spec, &result,
                          &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        CT_CHECK(result.is_material_nonlinear == 1 &&
                 result.contact_status_count == 2 &&
                 fabs(result.contact_statuses[0].pressure - 1.0) < 1e-4 &&
                 result.element_equivalent_plastic_strain != NULL &&
                 result.element_equivalent_plastic_strain[0] > 0.0 &&
                 result.displacements[4 * 3 + 1] < -1.0 / eeff,
                 "二维面面 J2 组合应平衡载荷并产生塑性应变");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    }
}
