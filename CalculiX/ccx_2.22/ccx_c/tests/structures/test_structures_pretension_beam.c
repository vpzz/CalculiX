#include "test_structures_common.h"
#include "output.h"

/*
 * 生成梁预紧解析模型：梁单元 1 连接节点 1、2（沿 y），桁架单元 2 提供
 * 轴向刚度 k=EA/L，参考节点 3 施加预紧。
 * beam_type：B31 或 B31R；normal：可选法向数据行文本（含换行）；tail：边界、
 * 加载和打印文本。
 */
static void beam_pret_case(char *text, size_t size, const char *beam_type,
                           const char *normal, const char *tail)
{
    snprintf(text, size,
             "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n"
             "*ELEMENT,TYPE=%s,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ET\n2,1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n"
             "0.01,0.01\n0.,0.,1.\n"
             "*SOLID SECTION,ELSET=ET,MATERIAL=M\n0.5\n"
             "*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n%s"
             "*BOUNDARY\n1,1,3\n2,1,1\n2,3,3\n%s",
             beam_type, normal, tail);
}

/*
 * 检查梁预紧的单元移除与自由度行为：梁单元不产生积分点结果，梁节点
 * 转动自由度不因已移除梁单元被激活，参考节点仅预紧自由度激活。
 */
static int beam_pret_removed_state(const CcxModel *model,
                                   const CcxStaticResult *result)
{
    unsigned char *active = NULL;
    CcxError error;
    ccx_int node1 = ccx_model_find_node(model, 1);
    ccx_int node2 = ccx_model_find_node(model, 2);
    ccx_int ref = ccx_model_find_node(model, 3);
    int ok;

    ccx_error_init(&error);
    if (ccx_analysis_build_active_mask(model, &active, &error) != CCX_OK) {
        return 0;
    }
    ok = model->elements[0].removed && result->element_ip_count[0] == 0 &&
         active[node1 * 6 + 3] == 0 && active[node2 * 6 + 3] == 0 &&
         active[ref * 6] == 1 && active[ref * 6 + 1] == 0;
    free(active);
    return ok;
}

/*
 * 检查力控制、位移控制、倾斜法向、B31/B31R 预紧梁解析结果，以及
 * pret3 风格 DCOUP3D+*EQUATION+*NODE PRINT,TOTALS 组合。
 */
void test_pretension_beam_structures_analytic(void)
{
    char text[6144];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int node2;
    ccx_int ref;
    ccx_int node5;
    ccx_int node6;
    double expected;
    int status;
    static const char *const force_tail =
        "*STEP\n*STATIC\n*CLOAD\n3,1,10.\n*END STEP\n";
    static const char *const disp_tail =
        "*STEP\n*STATIC\n*BOUNDARY\n3,1,1,0.03\n*END STEP\n";

    beam_pret_case(text, sizeof(text), "B31", "", force_tail);
    status = run_structure_case("pbeam_force.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    STRUCT_CHECK(fabs(result.displacements[ref * 3] - 0.02) < 1.0e-9 &&
                     fabs(result.displacements[node2 * 3 + 1] + 0.02) <
                         1.0e-9 &&
                     fabs(result.element_axial_stress[1] + 20.0) < 1.0e-9 &&
                     fabs(result.element_axial_force[1] + 10.0) < 1.0e-9 &&
                     fabs(result.internal_forces[ref * 3] - 10.0) < 1.0e-8 &&
                     result.max_free_residual < 1.0e-8,
                 "梁力控制预紧位移、轴向力或参考节点内力错误");
    STRUCT_CHECK(beam_pret_removed_state(&model, &result),
                 "梁预紧移除单元结果或活动自由度行为错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    beam_pret_case(text, sizeof(text), "B31", "", disp_tail);
    status = run_structure_case("pbeam_disp.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    STRUCT_CHECK(fabs(result.displacements[ref * 3] - 0.03) < 1.0e-12 &&
                     fabs(result.displacements[node2 * 3 + 1] + 0.03) <
                         1.0e-9 &&
                     fabs(result.element_axial_stress[1] + 30.0) < 1.0e-9 &&
                     fabs(result.element_axial_force[1] + 15.0) < 1.0e-9,
                 "梁位移控制预紧解析结果错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n4,1,1,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ET\n2,1,2\n3,2,4\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n"
             "0.01,0.01\n0.,0.,1.\n"
             "*SOLID SECTION,ELSET=ET,MATERIAL=M\n0.5\n"
             "*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n1.,1.,0.\n"
             "*BOUNDARY\n1,1,3\n4,1,3\n2,3,3\n"
             "*STEP\n*STATIC\n*CLOAD\n3,1,10.\n*END STEP\n");
    status = run_structure_case("pbeam_tilt.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    expected = -0.02 / sqrt(2.0);
    STRUCT_CHECK(fabs(model.pretension.normal[0] - sqrt(0.5)) < 1.0e-12 &&
                     fabs(model.pretension.normal[1] - sqrt(0.5)) < 1.0e-12 &&
                     fabs(result.displacements[ref * 3] - 0.02) < 1.0e-9 &&
                     fabs(result.displacements[node2 * 3] - expected) <
                         1.0e-9 &&
                     fabs(result.displacements[node2 * 3 + 1] - expected) <
                         1.0e-9 &&
                     fabs(result.element_axial_stress[1] -
                          expected * 1000.0) < 1.0e-9 &&
                     fabs(result.element_axial_stress[2] +
                          expected * 1000.0) < 1.0e-9,
                 "倾斜法向梁预紧方程分量或解析结果错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    beam_pret_case(text, sizeof(text), "B31R", "", force_tail);
    status = run_structure_case("pbeam_b31r.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 3);
    STRUCT_CHECK(model.pretension.is_beam &&
                     fabs(result.displacements[ref * 3] - 0.02) < 1.0e-9,
                 "B31R 梁预紧解析结果错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n"
             "5,1,0,0\n6,1,1,0\n10,2,0,0\n11,2,1,0\n"
             "*NSET,NSET=NC1\n5\n*NSET,NSET=NC2\n6\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ET\n20,5,6\n"
             "*ELEMENT,TYPE=DCOUP3D,ELSET=EC1\n30,10\n"
             "*ELEMENT,TYPE=DCOUP3D,ELSET=EC2\n31,11\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n"
             "0.01,0.01\n0.,0.,1.\n"
             "*SOLID SECTION,ELSET=ET,MATERIAL=M\n0.5\n"
             "*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n"
             "*DISTRIBUTING COUPLING,ELSET=EC1\nNC1,1.\n"
             "*DISTRIBUTING COUPLING,ELSET=EC2\nNC2,1.\n"
             "*EQUATION\n2\n10,1,1.,1,1,-1.\n2\n10,2,1.,1,2,-1.\n"
             "2\n10,3,1.,1,3,-1.\n2\n11,1,1.,2,1,-1.\n"
             "2\n11,2,1.,2,2,-1.\n2\n11,3,1.,2,3,-1.\n"
             "*BOUNDARY\n1,1,3\n2,1,1\n2,3,3\n"
             "*STEP\n*STATIC\n*CLOAD\n3,1,10.\n"
             "*NODE PRINT,NSET=NC1,TOTALS=YES\nRF\n"
             "*NODE PRINT,NSET=NC2,TOTALS=YES\nRF\n*END STEP\n");
    status = run_structure_case("pbeam_dcoup.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 3);
    node5 = ccx_model_find_node(&model, 5);
    node6 = ccx_model_find_node(&model, 6);
    STRUCT_CHECK(fabs(result.displacements[ref * 3] - 0.02) < 1.0e-9 &&
                     fabs(result.internal_forces[node5 * 3 + 1] - 10.0) <
                         1.0e-8 &&
                     fabs(result.internal_forces[node6 * 3 + 1] + 10.0) <
                         1.0e-8 &&
                     spec.node_print_request_count == 2 &&
                     spec.node_print_requests[0].rf &&
                     spec.node_print_requests[0].totals == 1 &&
                     spec.node_print_requests[1].rf &&
                     spec.node_print_requests[1].totals == 1,
                 "DCOUP3D+EQUATION+RF TOTALS 梁预紧组合解析或请求记录错误");
    {
        char base[1024];

        snprintf(base, sizeof(base), "%s/pbeam_dcoup", g_struct_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        STRUCT_CHECK(status == CCX_OK, error.message);
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
