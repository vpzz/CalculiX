#include "test_core_common.h"

/* 检查 C3D8I 解析、3 个内部节点生成、11 节点拓扑、集合/输出规则及错误输入。 */
void test_stage115_c3d8i_parser(void)
{
    static const char *const mesh =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n";
    static const char *const tail =
        "*NSET,NSET=USER\n1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=USER\nU\n*END STEP\n";
    static const char *const elem_i =
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8,9,10,\n";
    static const char *const elem_8 =
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxElementType parsed_type;
    char text[2048];
    int status;
    int i;

    snprintf(text, sizeof(text), "%s%s%s", mesh, elem_i, tail);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage115_c3d8i.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.node_count == 11 && model.element_count == 1 &&
                model.elements[0].type == CCX_ELEMENT_C3D8I &&
                model.elements[0].node_count == 11,
            "C3D8I 应生成 3 个内部节点并展开为 11 节点拓扑");
    CHECK(ccx_element_type_from_name("C3D8I", &parsed_type) &&
              parsed_type == CCX_ELEMENT_C3D8I &&
              ccx_element_total_node_count(CCX_ELEMENT_C3D8I) == 11,
          "C3D8I 类型表与总节点数查询错误");
    for (i = 0; i < 8; ++i) {
        CHECK(!model.nodes[i].internal &&
                  model.elements[0].node_index[i] == (ccx_int)i,
              "C3D8I 前 8 个单元节点应为用户角节点");
    }
    for (i = 8; i < 11; ++i) {
        const CcxNode *node = &model.nodes[i];
        CHECK(model.elements[0].node_index[i] == (ccx_int)i &&
                  node->internal && node->id == i + 1 &&
                  fabs(node->xyz[0] - 0.5) < 1.0e-12 &&
                  fabs(node->xyz[1] - 0.5) < 1.0e-12 &&
                  fabs(node->xyz[2] - 0.5) < 1.0e-12,
              "C3D8I 内部节点编号/索引/标记/中心坐标错误");
    }
    CHECK(model.node_sets[0].count == 8 && model.node_sets[1].count == 8 &&
              ccx_model_output_node_count(&model) == 8,
          "内部节点不应自动加入用户节点集合或输出节点集合");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", mesh, elem_8, tail);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage115_c3d8_ref.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.node_count == 8 && model.elements[0].node_count == 8 &&
              ccx_model_output_node_count(&model) == 8,
          "既有 C3D8 解析回归不应生成内部节点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
             "1,1,2,3,4,5,6,7\n%s", mesh, tail);
    expect_parse_failure("stage115_short.inp", text, "不完整");
    snprintf(text, sizeof(text), "%s*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
             "1,1,2,3,4,5,6,7,7\n%s", mesh, tail);
    expect_parse_failure("stage115_dup.inp", text, "重复");
    snprintf(text, sizeof(text), "%s*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
             "1,1,2,3,4,5,6,7,99\n%s", mesh, tail);
    expect_parse_failure("stage115_missing.inp", text, "不存在");
    snprintf(text, sizeof(text), "%s*ELEMENT,TYPE=C3D8I,ELSET=EALL\n"
             "1,1,2,3,4,5,6,7,8,9,foo\n%s", mesh, tail);
    expect_parse_failure("stage115_bad_extra.inp", text, "无效整数");

    {
        static const char *const dynamic_tail =
            "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
            "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
            "*STEP\n*DYNAMIC\n0.1,1.0\n*CLOAD\n5,3,-0.1\n*END STEP\n";
        CcxStaticResult result;

        snprintf(text, sizeof(text), "%s%s%s", mesh, elem_i, dynamic_tail);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_text_case("stage115_dynamic.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        CHECK(status != CCX_OK && strstr(error.message, "C3D8I") != NULL &&
                  strstr(error.message, "动力") != NULL,
              "C3D8I 动力分析应明确拒绝");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
