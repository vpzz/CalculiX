#include "test_contact_common.h"

/*
 * 测试二维 NLGEOM 热弹性与面面/节点面接触组合的代表算例。
 * 包括内环加热并通过 SURFACE TO SURFACE LINEAR 接触推压外环的 CAX4 双环，
 * 验证接触激活、压力为正、内环环向受压与外环环向受拉；以及左侧 CPS4 块
 * 加热经节点从面接触推压右侧受限块的解析平衡与接触输出。第二次运行还
 * 检查 *CONTACT PRINT 的 DAT 输出块。
 */
void test_contact_2d_thermal_nlgeom(void)
{
    static const char *const ring_input =
        "*NODE,NSET=NALL\n"
        "1,1.0,0\n2,1.1,0\n3,1.1,0.1\n4,1.0,0.1\n"
        "5,1.1,0\n6,1.2,0\n7,1.2,0.1\n8,1.1,0.1\n"
        "*NSET,NSET=NLEFT\n1,2,3,4\n*NSET,NSET=NRIGHT\n5,6,7,8\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n*EXPANSION\n12.e-6\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=MAST\n1,S2\n*SURFACE,NAME=SLAV\n2,S4\n"
        "*CONTACT PAIR,INTERACTION=I1,TYPE=SURFACE TO SURFACE\nSLAV,MAST\n"
        "*SURFACE INTERACTION,NAME=I1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,3.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,273.\n"
        "*BOUNDARY\n1,2,2\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n0.1,1.,1e-6,0.1\n"
        "*TEMPERATURE\nNLEFT,1000.\nNRIGHT,273.\n"
        "*CONTACT PRINT\nCDIS,CSTR,CNUM\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const block_input =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
        "5,1,0\n6,2,0\n7,2,1\n8,1,1\n"
        "*NSET,NSET=NLEFT\n1,2,3,4\n*NSET,NSET=NRIGHT\n5,6,7,8\n"
        "*NSET,NSET=NSLAV\n5,8\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=MAST\n1,S2\n"
        "*SURFACE,NAME=SLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=I1,TYPE=NODE TO SURFACE\nSLAV,MAST\n"
        "*SURFACE INTERACTION,NAME=I1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e6\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n6,1,1\n7,1,1\n1,2,2\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n0.2,1.,1e-6,0.2\n"
        "*TEMPERATURE\nNLEFT,100.\nNRIGHT,0.\n"
        "*CONTACT PRINT\nCDIS,CSTR,CNUM,CF\n*END STEP\n";
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double hoop[2] = {0.0, 0.0};
    double sum_reaction = 0.0;
    ccx_int i;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2dt_ring.inp", ring_input, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 2 &&
                 result.contact_statuses[0].active == 1 &&
                 result.contact_statuses[0].pressure > 0.0 &&
                 result.contact_statuses[0].normal[0] > 0.9 &&
                 result.max_free_residual < 1.0e-5,
             "CAX4 热膨胀面面接触应激活、压力为正且法向沿径向");
    for (i = 0; i < result.contact_status_count; ++i) {
        CT_CHECK(result.contact_statuses[i].slave_area > 0.0 &&
                     fabs(result.contact_statuses[i].normal[1]) < 1.0e-2 &&
                     result.contact_statuses[i].normal[2] == 0.0,
                 "轴对称面面接触片面积应为正且面外法向为零");
    }
    for (i = 0; i < result.element_ip_offset[model.element_count]; ++i) {
        ccx_int element = (i < result.element_ip_offset[1]) ? 0 : 1;
        hoop[element] += result.element_stress[i * 6 + 2];
    }
    hoop[0] /= (double)(result.element_ip_offset[1] - 0);
    hoop[1] /= (double)(result.element_ip_offset[2] -
                         result.element_ip_offset[1]);
    CT_CHECK(hoop[0] < -1.0 && hoop[1] > 1.0 &&
                 result.displacements[0] > 0.0,
             "内环加热受外环约束应环向受压、外环环向受拉且内环向外膨胀");
    snprintf(path, sizeof(path), "%s/ct2dt_ring_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        size_t used = strlen(path);
        snprintf(path + used, sizeof(path) - used, ".dat");
    }
    CT_CHECK(file_contains(path, "contact stress (slave element+face") &&
                 file_contains(path, "total number of contact elements"),
             "二维热弹性面面接触 DAT 应写接触输出块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_error_init(&error);
    status = run_contact_case("ct2dt_block.inp", block_input, &model, &spec,
                              &result, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    CT_CHECK(result.is_nonlinear == 1 && result.is_contact_nonlinear == 1 &&
                 result.contact_status_count == 2 &&
                 result.contact_statuses[0].active == 1 &&
                 result.contact_statuses[0].pressure > 0.0,
             "CPS4 加热块节点面接触应激活并产生正接触压力");
    for (i = 0; i < result.contact_status_count; ++i) {
        CT_CHECK(result.contact_statuses[i].gap < 0.0,
                 "加热块与受限块接触片应保持过盈");
    }
    for (i = 0; i < 4; ++i) {
        const ccx_int nodes[4] = {0, 3, 5, 6};

        sum_reaction += result.reactions[nodes[i] * 3];
    }
    CT_CHECK(fabs(result.displacements[4 * 3] - 0.0005) < 1.0e-5 &&
                 fabs(result.displacements[7 * 3] - 0.0005) < 1.0e-5 &&
                 fabs(sum_reaction) < 1.0e-4 &&
                 result.max_free_residual < 1.0e-5,
             "加热块接触位移应接近对称热膨胀解析值且两侧反力平衡");
    snprintf(path, sizeof(path), "%s/ct2dt_block_out", g_ct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, path, &error);
    CT_REQUIRE(status == CCX_OK, error.message);
    {
        size_t used = strlen(path);
        snprintf(path + used, sizeof(path) - used, ".dat");
    }
    CT_CHECK(file_contains(path, "total surface force") ||
                 file_contains(path, "contact stress"),
             "二维热弹性节点面接触 DAT 应写接触输出块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
