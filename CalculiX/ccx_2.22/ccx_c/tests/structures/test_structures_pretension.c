#include "test_structures_common.h"

/*
 * 返回指定单元第一个积分点的应力分量。
 * result：静力结果；element_index：单元数组索引；component：0..5 应力分量。
 * 返回值：对应积分点应力分量。
 */
static double pret_ip_stress(const CcxStaticResult *result,
                             ccx_int element_index, int component)
{
    size_t offset = (size_t)result->element_ip_offset[element_index];

    return result->element_stress[offset * 6 + (size_t)component];
}

/*
 * 检查三维单轴预紧块、参考节点指定位移与内力、二维 CPE/CPS、CAX 轴对称
 * 测度、倾斜法向切向同步以及热膨胀预紧解析结果。
 */
void test_pretension_structures_analytic(void)
{
    static const char *const bar3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,2,0,0\n10,2,1,0\n11,2,1,1\n12,2,0,1\n13,3,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,12,11,7\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=RIGHT\n9,10,11,12\n"
        "*NSET,NSET=Y0\n1,2,5,6,9,12\n*NSET,NSET=Z0\n1,2,3,4,9,10\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S4\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=13\n1.,0.,0.\n";
    static const char *const bar_step =
        "*STEP\n*STATIC\n*BOUNDARY\nLEFT,1,1\nRIGHT,1,1\n"
        "Y0,2,2\nZ0,3,3\n13,1,1,0.01\n*END STEP\n";
    static const char *const tilted_mesh =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,2,0,0\n10,2,1,0\n11,2,1,1\n12,2,0,1\n13,3,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,12,11,7\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=RIGHT\n9,10,11,12\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S4\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=13\n1.,1.,0.\n"
        "*STEP\n*STATIC\n*BOUNDARY\nLEFT,1,3\nRIGHT,1,3\n"
        "13,1,1,0.01\n*END STEP\n";
    static const char *const plane_mesh_tail =
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n.1\n"
        "*SURFACE,NAME=S1\n1,S2\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*BOUNDARY\nLEFT,1,1\nRIGHT,1,1\n"
        "Y0,2,2\n7,1,1,0.01\n*END STEP\n";
    static const char *const cax =
        "*NODE,NSET=NALL\n"
        "1,0.5,0,0\n2,1,0,0\n3,1,1,0\n4,0.5,1,0\n"
        "5,0.5,2,0\n6,1,2,0\n7,0,0,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n2,4,3,6,5\n"
        "*NSET,NSET=YENDS\n1,2,5,6\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=S1\n1,S3\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
        "*STEP\n*STATIC\n*BOUNDARY\nYENDS,2,2\n7,1,1,0.01\n*END STEP\n";
    static const char *const thermal =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,2,0,0\n10,2,1,0\n11,2,1,1\n12,2,0,1\n13,3,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,6,12,11,7\n"
        "*NSET,NSET=LEFT\n1,4,5,8\n*NSET,NSET=RIGHT\n9,10,11,12\n"
        "*NSET,NSET=Y0\n1,2,5,6,9,12\n*NSET,NSET=Z0\n1,2,3,4,9,10\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S4\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=13\n1.,0.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,273.\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,473.\n*BOUNDARY\n"
        "LEFT,1,1\nRIGHT,1,1\nY0,2,2\nZ0,3,3\n13,1,1,0.01\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int node2;
    ccx_int copy2;
    ccx_int node3;
    ccx_int copy3;
    ccx_int ref;
    double expected;
    double expected_stress;
    double diff[3];
    int c;
    int status;
    int plane_case;
    static const char *const type_names[2] = {"CPE4", "CPS4"};
    static const double stress_xx_expected[2] = {
        210000.0 * 0.005 / (1.0 - 0.3 * 0.3), 210000.0 * 0.005
    };

    snprintf(text, sizeof(text), "%s%s", bar3d, bar_step);
    status = run_structure_case("pret_bar3d.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    copy2 = ccx_model_pretension_copy_node(&model, node2);
    ref = ccx_model_find_node(&model, 13);
    STRUCT_CHECK(copy2 != CCX_INDEX_NONE &&
                     fabs(result.displacements[node2 * 3] + 0.005) < 1.0e-9 &&
                     fabs(result.displacements[copy2 * 3] - 0.005) < 1.0e-9 &&
                     fabs(result.displacements[ref * 3] - 0.01) < 1.0e-12,
                 "三维单轴预紧相对位移或参考节点位移错误");
    STRUCT_CHECK(fabs(pret_ip_stress(&result, 0, 0) - 1050.0) < 1.0e-6 &&
                     fabs(pret_ip_stress(&result, 1, 0) - 1050.0) < 1.0e-6 &&
                     fabs(pret_ip_stress(&result, 0, 1)) < 1.0e-6 &&
                     fabs(pret_ip_stress(&result, 0, 3)) < 1.0e-6 &&
                     fabs(result.internal_forces[ref * 3] - 262.5) < 1.0e-6 &&
                     result.max_free_residual < 1.0e-8,
                 "三维单轴预紧解析应力、参考节点内力或残差错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("pret_tilt3d.inp", tilted_mesh, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 13);
    node2 = ccx_model_find_node(&model, 2);
    node3 = ccx_model_find_node(&model, 3);
    copy2 = ccx_model_pretension_copy_node(&model, node2);
    copy3 = ccx_model_pretension_copy_node(&model, node3);
    expected = 0.01 / sqrt(2.0);
    for (c = 0; c < 3; ++c) {
        diff[c] = result.displacements[copy2 * 3 + c] -
                  result.displacements[node2 * 3 + c];
    }
    STRUCT_CHECK(fabs(model.pretension.normal[0] - 1.0 / sqrt(2.0)) <
                     1.0e-12 &&
                     fabs(model.pretension.normal[1] - 1.0 / sqrt(2.0)) <
                     1.0e-12 &&
                     fabs(diff[0] - expected) < 1.0e-9 &&
                     fabs(diff[1] - expected) < 1.0e-9 &&
                     fabs(diff[2]) < 1.0e-9 &&
                     result.max_free_residual < 1.0e-8,
                 "倾斜法向预紧相对位移与切向同步错误");
    for (c = 0; c < 3; ++c) {
        diff[c] = result.displacements[copy3 * 3 + c] -
                  result.displacements[node3 * 3 + c];
    }
    STRUCT_CHECK(fabs(diff[0] - expected) < 1.0e-9 &&
                     fabs(diff[1] - expected) < 1.0e-9 &&
                     fabs(diff[2]) < 1.0e-9,
                 "多节点倾斜法向平行预紧约束错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (plane_case = 0; plane_case < 2; ++plane_case) {
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n"
                 "1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n5,1,1,0\n"
                 "6,2,1,0\n7,3,0,0\n"
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,5,4\n2,2,3,6,5\n"
                 "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=RIGHT\n3,6\n"
                 "*NSET,NSET=Y0\n1,2,3\n%s",
                 type_names[plane_case], plane_mesh_tail);
        status = run_structure_case(plane_case == 0 ? "pret_cpe4.inp" :
                                               "pret_cps4.inp",
                                    text, &model, &spec, &result, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        node2 = ccx_model_find_node(&model, 2);
        copy2 = ccx_model_pretension_copy_node(&model, node2);
        expected_stress = stress_xx_expected[plane_case];
        STRUCT_CHECK(fabs(pret_ip_stress(&result, 0, 0) - expected_stress) <
                         1.0e-6 &&
                         fabs(pret_ip_stress(&result, 1, 0) - expected_stress) <
                         1.0e-6 &&
                         fabs(result.displacements[node2 * 3] + 0.005) < 1.0e-9 &&
                         fabs(result.displacements[copy2 * 3] - 0.005) < 1.0e-9 &&
                         result.max_free_residual < 1.0e-8,
                     "二维 CPE/CPS 预紧解析应力或相对位移错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_structure_case("pret_cax4.inp", cax, &model, &spec, &result,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node3 = ccx_model_find_node(&model, 3);
    copy3 = ccx_model_pretension_copy_node(&model, node3);
    STRUCT_CHECK(fabs(model.pretension.area -
                      3.14159265358979323846 * (1.0 - 0.25)) < 1.0e-12 &&
                     fabs(pret_ip_stress(&result, 0, 1) - 1050.0) < 1.0e-6 &&
                     fabs(pret_ip_stress(&result, 1, 1) - 1050.0) < 1.0e-6 &&
                     fabs(result.displacements[copy3 * 3] + 0.0015) < 1.0e-9,
                 "轴对称预紧 2*pi*r 面积测度或解析应力/径向位移错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("pret_thermal3d.inp", thermal, &model, &spec,
                                &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    copy2 = ccx_model_pretension_copy_node(&model, node2);
    ref = ccx_model_find_node(&model, 13);
    STRUCT_CHECK(fabs(pret_ip_stress(&result, 0, 0) - 630.0) < 1.0e-6 &&
                     fabs(pret_ip_stress(&result, 1, 0) - 630.0) < 1.0e-6 &&
                     fabs(result.displacements[copy2 * 3] -
                          result.displacements[node2 * 3] - 0.01) < 1.0e-9 &&
                     fabs(model.nodes[copy2].initial_temperature - 273.0) <
                         1.0e-12 &&
                     fabs(result.internal_forces[ref * 3] - 157.5) < 1.0e-6,
                 "热膨胀预紧温度复制、耦合应力或参考节点内力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
