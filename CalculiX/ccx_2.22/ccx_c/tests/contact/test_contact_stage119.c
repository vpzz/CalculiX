#include "test_contact_common.h"

#define S119_EEFF (1000.0 * 0.7 / (1.3 * 0.4))
#define S119_K 1.0e6
#define S119_U0 0.001
#define S119_FORCE (S119_U0 / (2.0 / S119_EEFF + 1.0 / S119_K))
#define S119_PI 3.14159265358979323846
#define S119_CAX_AREA (S119_PI * 0.75)
#define S119_N2D "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,1,0,0\n6,2,0,0\n7,2,1,0\n8,1,1,0\n9,3,0,0\n*NSET,NSET=ORIG\n1,4\n*NSET,NSET=RIGHT\n6,7\n*NSET,NSET=LAT\n1,2,3,4,5,6,7,8\n"
#define S119_N3D "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,1,0,0\n10,2,0,0\n11,2,1,0\n12,1,1,0\n13,1,0,1\n14,2,0,1\n15,2,1,1\n16,1,1,1\n17,3,0,0\n*NSET,NSET=ORIG\n1,4,5,8\n*NSET,NSET=RIGHT\n10,11,14,15\n*NSET,NSET=LAT\n1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16\n"
#define S119_NCAX "*NODE,NSET=NALL\n1,0.5,0,0\n2,1,0,0\n3,1,1,0\n4,0.5,1,0\n5,0.5,1,0\n6,1,1,0\n7,1,2,0\n8,0.5,2,0\n9,2,0,0\n*NSET,NSET=ORIG\n1,2\n*NSET,NSET=RIGHT\n7,8\n*NSET,NSET=RAD\n1,2,3,4,5,6,7,8\n"
#define S119_MAT "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
#define S119_E2D "*ELEMENT,TYPE=CPE4,ELSET=EA\n1,1,2,3,4\n*ELEMENT,TYPE=CPE4,ELSET=EB\n2,5,6,7,8\n" S119_MAT "*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n"
#define S119_E3D "*ELEMENT,TYPE=C3D8,ELSET=EA\n1,1,2,3,4,5,6,7,8\n*ELEMENT,TYPE=C3D8,ELSET=EB\n2,9,10,11,12,13,14,15,16\n" S119_MAT "*SOLID SECTION,ELSET=EA,MATERIAL=M\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n"
#define S119_ECAX "*ELEMENT,TYPE=CAX4,ELSET=EA\n1,1,2,3,4\n*ELEMENT,TYPE=CAX4,ELSET=EB\n2,5,6,7,8\n" S119_MAT "*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n"
#define S119_LIN "*SURFACE INTERACTION,NAME=CI\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
#define S119_TIE "*TIE,NAME=TI,ADJUST=YES\nSA,SB\n"

typedef struct {
    const char *nodes; const char *elems; const char *surfaces;
    const char *interaction; const char *normal; const char *boundary;
    int ref; int component; int c3d; int cax; int tie;
    double elem_area; double contact_area;
} S119Case;

static void s119_contact_totals(const CcxStaticResult *result,
                                double *area, double *force)
{
    ccx_int i;
    *area = 0.0;
    *force = 0.0;
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *s = &result->contact_statuses[i];
        if (s->active) {
            *area += s->slave_area;
            *force += s->slave_area * s->pressure;
        }
    }
}

/* 运行预紧+接触/绑定代表算例并核对解析力、位移、反力、应力和连续性。 */
static void s119_run_case(const S119Case *tc)
{
    char text[16384];
    CcxModel model; CcxAnalysisSpec spec; CcxStaticResult result; CcxError error;
    double area = 0.0, force = 0.0, expected, expected_stress, reaction = 0.0;
    ccx_int copy, i;
    int status;

    snprintf(text, sizeof(text),
             "%s%s%s%s*PRE-TENSION SECTION,SURFACE=SP,NODE=%d\n%s"
             "*STEP\n*STATIC\n1.,1.\n*BOUNDARY\n%s*END STEP\n",
             tc->nodes, tc->elems, tc->surfaces, tc->interaction,
             tc->ref + 1,
             tc->normal, tc->boundary);
    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result); ccx_error_init(&error);
    status = run_contact_case("ct119_solid.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    expected = tc->tie ? S119_FORCE :
        S119_U0 / (2.0 / (S119_EEFF * tc->elem_area) +
                   1.0 / (S119_K * tc->contact_area));
    expected_stress = expected / tc->elem_area;
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.max_free_residual < 1.0e-8,
             "预紧组合应按小应变非线性静力路径收敛");
    copy = ccx_model_pretension_copy_node(
        &model, ccx_model_find_node(&model, 1));
    CT_CHECK(copy != CCX_INDEX_NONE &&
                 fabs(result.displacements[copy * 3 + tc->component] -
                      S119_U0) < 1.0e-8,
             "预紧复制节点应继承参考节点指定位移");
    if (!tc->tie) {
        s119_contact_totals(&result, &area, &force);
        CT_CHECK(result.contact_status_count > 0 &&
                     fabs(area - tc->contact_area) < 1.0e-9 &&
                     fabs(force - expected) < 1.0e-5 * expected,
                 "预紧接触总力/面积应与串联弹性与接触解析解一致");
        for (i = 0; i < result.contact_status_count; ++i) {
            const CcxContactStatus *s = &result.contact_statuses[i];
            CT_CHECK(s->active == 1 &&
                         fabs(s->pressure + S119_K * s->gap) <
                             1.0e-5 * fmax(1.0, fabs(s->pressure)),
                     "预紧接触压力与间隙应满足线性接触律");
        }
    } else {
        CT_CHECK(result.contact_status_count == 0,
                 "预紧+TIE 不应生成普通接触状态");
        if (tc->c3d) {
            CT_CHECK(fabs(result.displacements[1 * 3] - result.displacements[8 * 3]) < 1.0e-6 &&
                     fabs(result.displacements[2 * 3] - result.displacements[11 * 3]) < 1.0e-6 &&
                     fabs(result.displacements[5 * 3] - result.displacements[12 * 3]) < 1.0e-6 &&
                     fabs(result.displacements[6 * 3] - result.displacements[15 * 3]) < 1.0e-6,
                     "三维预紧+TIE 界面两侧位移应连续");
        } else {
            CT_CHECK(fabs(result.displacements[1 * 3] - result.displacements[4 * 3]) < 1.0e-6 &&
                     fabs(result.displacements[2 * 3] - result.displacements[7 * 3]) < 1.0e-6,
                     "二维预紧+TIE 界面两侧位移应连续");
        }
    }
    if (tc->cax) {
        reaction = result.reactions[6 * 3 + 1] + result.reactions[7 * 3 + 1];
    } else if (tc->c3d) {
        reaction = result.reactions[9 * 3] + result.reactions[10 * 3] +
                   result.reactions[13 * 3] + result.reactions[14 * 3];
    } else {
        reaction = result.reactions[5 * 3] + result.reactions[6 * 3];
    }
    i = tc->cax ? 1 : 0;
    CT_CHECK(fabs(fabs(reaction) - expected) <
                 (tc->tie ? 2.0e-3 : 1.0e-5) * expected &&
                 isfinite(result.internal_forces[tc->ref * 3]) &&
                 fabs(result.internal_forces[tc->ref * 3]) > 1.0e-6,
             "固定端反力应与接触/预紧解析力平衡并记录预紧参考节点内力");
    CT_CHECK(isfinite(result.element_stress[(size_t)i]) &&
                 fabs(fabs(result.element_stress[(size_t)i]) -
                      expected_stress) <
                     (tc->tie ? 2.0e-3 : 1.0e-4) * expected_stress,
             "预紧组合单元应力应与等效约束解析值一致");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 测试预紧与二维/三维节点面/面面接触及 CAX、TIE 代表算例。 */
void test_contact_stage119_pretension_solid(void)
{
    static const S119Case cases[7] = {
        {S119_N2D, S119_E2D, "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n", S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n", "1.,0.,0.\n", "ORIG,1,2\nRIGHT,1,1\nLAT,2,2\n9,1,1,0.001\n", 8, 0, 0, 0, 0, 1.0, 1.0},
        {S119_N2D, S119_E2D, "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA,TYPE=NODE\n2\n3\n*SURFACE,NAME=SB\n2,S4\n", S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=NODE TO SURFACE\nSA,SB\n", "1.,0.,0.\n", "ORIG,1,2\nRIGHT,1,1\nLAT,2,2\n9,1,1,0.001\n", 8, 0, 0, 0, 0, 1.0, 1.0},
        {S119_N3D, S119_E3D, "*SURFACE,NAME=SP\n1,S6\n*SURFACE,NAME=SA\n1,S4\n*SURFACE,NAME=SB\n2,S6\n", S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n", "1.,0.,0.\n", "ORIG,1,3\nRIGHT,1,1\nLAT,2,2\nLAT,3,3\n17,1,1,0.001\n", 16, 0, 1, 0, 0, 1.0, 1.0},
        {S119_N3D, S119_E3D, "*SURFACE,NAME=SP\n1,S6\n*SURFACE,NAME=SA,TYPE=NODE\n2\n3\n6\n7\n*SURFACE,NAME=SB\n2,S6\n", S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=NODE TO SURFACE\nSA,SB\n", "1.,0.,0.\n", "ORIG,1,3\nRIGHT,1,1\nLAT,2,2\nLAT,3,3\n17,1,1,0.001\n", 16, 0, 1, 0, 0, 1.0, 3.0},
        {S119_NCAX, S119_ECAX, "*SURFACE,NAME=SP\n1,S1\n*SURFACE,NAME=SA\n1,S3\n*SURFACE,NAME=SB\n2,S1\n", S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n", "0.,1.,0.\n", "ORIG,1,2\nRIGHT,2,2\nRAD,1,1\n9,1,1,0.001\n", 8, 1, 0, 1, 0, S119_CAX_AREA, S119_CAX_AREA},
        {S119_N2D, S119_E2D, "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n", S119_TIE, "1.,0.,0.\n", "ORIG,1,2\nRIGHT,1,1\nLAT,2,2\n9,1,1,0.001\n", 8, 0, 0, 0, 1, 1.0, 1.0},
        {S119_N3D, S119_E3D, "*SURFACE,NAME=SP\n1,S6\n*SURFACE,NAME=SA\n1,S4\n*SURFACE,NAME=SB\n2,S6\n", S119_TIE, "1.,0.,0.\n", "ORIG,1,3\nRIGHT,1,1\nLAT,2,2\nLAT,3,3\n17,1,1,0.001\n", 16, 0, 1, 0, 1, 1.0, 1.0}
    };
    int i;
    for (i = 0; i < 7; ++i) {
        s119_run_case(&cases[i]);
    }
}

/* 测试预紧参考节点力控、多增量历史、接触/反力输出与温度/梁预紧组合。 */
void test_contact_stage119_force_and_reject(void)
{
    static const char *const base =
        S119_N2D S119_E2D "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA,TYPE=NODE\n2\n3\n"
        "*SURFACE,NAME=SB\n2,S4\n" S119_LIN
        "*CONTACT PAIR,INTERACTION=CI,TYPE=NODE TO SURFACE\nSA,SB\n"
        "*PRE-TENSION SECTION,SURFACE=SP,NODE=9\n1.,0.,0.\n";
    char text[16384], path[1200], dat_path[1300];
    CcxModel model; CcxAnalysisSpec spec; CcxStaticResult result; CcxError error;
    double area = 0.0, force = 0.0, values[3];
    double applied = 0.5, expected_u = applied * S119_U0 / S119_FORCE;
    int status;

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n0.25,1.\n*BOUNDARY\nORIG,1,2\nRIGHT,1,1\n"
             "LAT,2,2\n*CLOAD\n9,1,0.5\n"
             "*CONTACT PRINT,SET=NALL,FREQUENCY=10\nCDIS,CSTR,CF\n"
             "*NODE PRINT,NSET=NALL\nRF\n*END STEP\n", base);
    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result); ccx_error_init(&error);
    status = run_contact_case("ct119_force.inp", text, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    s119_contact_totals(&result, &area, &force);
    CT_CHECK(result.increment_count >= 3 &&
                 result.history_count == result.increment_count &&
                 result.iteration_count > 0 &&
                 result.max_free_residual < 1.0e-8 &&
                 fabs(force - applied) < 1.0e-8 &&
                 fabs(result.reactions[8 * 3] + applied) < 1.0e-8 &&
                 fabs(result.displacements[8 * 3] - expected_u) < 1.0e-8 &&
                 fabs(area - 1.0) < 1.0e-8,
             "预紧参考节点 CLOAD 力控、多增量历史与反力平衡错误");
    snprintf(path, sizeof(path), "%s/ct119_force_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", path);
    CT_CHECK(dat_contact_lookup(dat_path, "relative contact displacement", 2,
                                values, 1) &&
                 fabs(values[0] + applied / S119_K) < 1.0e-9 &&
                 fabs(values[1]) < 1.0e-12 &&
                 dat_contact_lookup(dat_path, "contact stress", 2, values, 1) &&
                 fabs(values[0] - applied) < 1.0e-6 &&
                 file_contains(dat_path, "total surface force") &&
                 file_contains(dat_path, "forces (fx,fy,fz)"),
             "预紧接触 DAT 位移/应力/力统计与节点反力块应一致输出");
    ccx_static_result_free(&result); ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const mesh =
            S119_N2D "*ELEMENT,TYPE=CPE4,ELSET=EA\n1,1,2,3,4\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EB\n2,5,6,7,8\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
            "*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n"
            "*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n*SURFACE,NAME=SP\n1,S4\n";
        static const char *const blocks[2] = {
            "*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n" S119_LIN
            "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n"
            "*PRE-TENSION SECTION,SURFACE=SP,NODE=9\n1.,0.,0.\n"
            "*STEP\n*STATIC\n*TEMPERATURE\nNALL,10.\n*END STEP\n",
            "*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n" S119_TIE
            "*PRE-TENSION SECTION,SURFACE=SP,NODE=9\n1.,0.,0.\n"
            "*STEP\n*STATIC\n*TEMPERATURE\nNALL,10.\n*END STEP\n"
        };
        char reject[16384];
        int i;
        for (i = 0; i < 2; ++i) {
            snprintf(reject, sizeof(reject), "%s%s", mesh, blocks[i]);
            expect_analysis_error("ct119_temp.inp", reject, "温度载荷",
                                  "二维预紧+接触/绑定与温度载荷应明确拒绝");
        }
    }
    {
        static const char *const beam =
            S119_N2D "*ELEMENT,TYPE=CPE4,ELSET=EA\n1,1,2,3,4\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EB\n2,5,6,7,8\n"
            "*ELEMENT,TYPE=B31,ELSET=EBEAM\n10,5,8\n" S119_MAT
            "*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n"
            "*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n"
            "*BEAM SECTION,ELSET=EBEAM,MATERIAL=M,SECTION=RECT\n0.01,0.01\n"
            "0.,0.,1.\n*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n"
            S119_LIN "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n"
            "*PRE-TENSION SECTION,ELEMENT=10,NODE=9\n1.,0.,0.\n"
            "*STEP\n*STATIC\n1.,1.\n*BOUNDARY\nORIG,2,2\n"
            "1,1,1,0.001\n4,1,1,0.001\nRIGHT,1,1\nLAT,2,2\n"
            "9,1,1,0.0\n*END STEP\n";
        ccx_model_init(&model); ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result); ccx_error_init(&error);
        status = run_contact_case("ct119_beam_contact.inp", beam, &model,
                                  &spec, &result, &error);
        CT_REQUIRE(status == CCX_OK, error.message);
        s119_contact_totals(&result, &area, &force);
        CT_CHECK(model.pretension.is_beam && model.elements[2].removed == 1 &&
                     result.element_ip_count[2] == 0 &&
                     fabs(force - S119_FORCE) < 1.0e-5 * S119_FORCE &&
                     result.max_free_residual < 1.0e-8,
                 "梁预紧移除单元应与接触组合正确求解且不重复计入");
        ccx_static_result_free(&result); ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
