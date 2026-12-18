#include "test_core_common.h"

/*
 * 阶段142：T2D2 二维桁架与 T3D3 三节点二次桁架解析及错误边界测试。
 */
#define S142_T2D2_MESH                                                         \
    "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"                                     \
    "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1,2\n"                                    \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n0.5\n"
#define S142_T3D3_MESH                                                         \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"                           \
    "*ELEMENT,TYPE=T3D3,ELSET=ET\n1,1,2,3\n"                                  \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n0.0625\n"
#define S142_STEP "*STEP\n*STATIC\n*BOUNDARY\n1,1,3\n*END STEP\n"

/*
 * 检查 T2D2/T3D3 类型信息与正例输入解析：节点数、自由度、截面面积保持、
 * 混合二维模型以及 T3D3 的 SECTION FORCES 与 TIME INCREMENTATION 解析。
 */
void test_stage142_truss_parser_positive(void)
{
    static const char *const mixed =
        "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n3,2,1,0\n4,0,1,0\n5,3,0,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EP\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=T2D2,ELSET=ET\n2,2,5\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EP,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n2.0\n"
        "*BOUNDARY\n1,1,2\n4,1,2\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const truss3_step =
        S142_T3D3_MESH
        "*STEP,NLGEOM\n*STATIC\n*CONTROLS,PARAMETERS=TIME INCREMENTATION\n"
        "30,30,9,100,30,10,,5,,,\n.25,.5,.75,.85,,,1.5,,\n"
        "*DLOAD\nET,GRAV,1.0,0.,0.,-1.\n"
        "*NODE FILE,OUTPUT=2D\nU\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n"
        "*BOUNDARY\n1,1,3\n3,2,3\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    ccx_int section_index;
    int status;

    info = ccx_element_type_info(CCX_ELEMENT_T2D2);
    REQUIRE(info != NULL, "T2D2 类型信息缺失");
    CHECK(info->dimension == 2 && info->node_count == 2 &&
              info->dof_per_node == 2 && info->category == CCX_CATEGORY_TRUSS,
          "T2D2 类型信息应为二维二节点二自由度桁架");
    info = ccx_element_type_info(CCX_ELEMENT_T3D3);
    REQUIRE(info != NULL, "T3D3 类型信息缺失");
    CHECK(info->dimension == 3 && info->node_count == 3 &&
              info->dof_per_node == 3 && info->integration_point_count == 3 &&
              info->category == CCX_CATEGORY_TRUSS,
          "T3D3 类型信息应为三维三节点三自由度三积分点桁架");

    snprintf(text, sizeof(text), "%s%s", S142_T2D2_MESH, S142_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage142_t2d2.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    element_index = ccx_model_find_element(&model, 1);
    REQUIRE(element_index != CCX_INDEX_NONE, "T2D2 单元未加入模型");
    section_index = model.elements[element_index].section_index;
    CHECK(model.elements[element_index].type == CCX_ELEMENT_T2D2 &&
              model.elements[element_index].node_count == 2 &&
              section_index >= 0 &&
              fabs(model.sections[section_index].area - 0.5) < 1.0e-14 &&
              model.sections[section_index].dimension == 2,
          "T2D2 解析结果或截面面积/维数错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", S142_T3D3_MESH, S142_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage142_t3d3.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    element_index = ccx_model_find_element(&model, 1);
    REQUIRE(element_index != CCX_INDEX_NONE, "T3D3 单元未加入模型");
    section_index = model.elements[element_index].section_index;
    CHECK(model.elements[element_index].type == CCX_ELEMENT_T3D3 &&
              model.elements[element_index].node_count == 3 &&
              section_index >= 0 &&
              fabs(model.sections[section_index].area - 0.0625) < 1.0e-14 &&
              model.sections[section_index].dimension == 3,
          "T3D3 解析结果或三维截面面积保持错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage142_mixed.inp", mixed, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.element_count == 2 &&
              model.elements[0].type == CCX_ELEMENT_CPE4 &&
              model.elements[1].type == CCX_ELEMENT_T2D2 &&
              fabs(model.sections[model.elements[1].section_index].area -
                   2.0) < 1.0e-14,
          "CPE4 与 T2D2 混合解析或面积错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage142_t3d3_nl.inp", truss3_step, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 1 && spec.el_file_section_forces == 1 &&
              spec.el_file_s == 1 && spec.controls_i0 == 30 &&
              model.dload_count == 1 &&
              model.dloads[0].kind == CCX_DLOAD_GRAVITY,
          "T3D3 NLGEOM GRAV/SECTION FORCES/CONTROLS 解析状态错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 T2D2/T3D3 输入错误：连接节点缺失、节点数不符、未知节点、
 * 未知单元类型、缺少或非法截面面积。
 */
void test_stage142_truss_parser_errors(void)
{
    static const char *const t2d2_incomplete =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const t2d2_unknown_node =
        "*NODE\n1,0,0,0\n"
        "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const t3d3_short =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D3,ELSET=ET\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const t2d2_no_area =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const t3d3_no_area =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D3,ELSET=ET\n1,1,2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const t2d2_bad_area =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n-1.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_type =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T2D3,ELSET=ET\n1,1,2\n*STEP\n*STATIC\n*END STEP\n";

    expect_parse_failure("stage142_t2d2_incomplete.inp", t2d2_incomplete,
                         "不完整");
    expect_parse_failure("stage142_t2d2_unknown_node.inp",
                         t2d2_unknown_node, "不存在");
    expect_parse_failure("stage142_t3d3_short.inp", t3d3_short, "不完整");
    expect_parse_failure("stage142_t2d2_no_area.inp", t2d2_no_area,
                         "数据行");
    expect_parse_failure("stage142_t3d3_no_area.inp", t3d3_no_area,
                         "数据行");
    expect_parse_failure("stage142_t2d2_bad_area.inp", t2d2_bad_area,
                         "正的截面面积");
    expect_parse_failure("stage142_unknown_type.inp", unknown_type, "不支持");
}
