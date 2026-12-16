#include "test_core_common.h"

/*
 * 检查二维实体 *SOLID SECTION,NODAL THICKNESS + *NODAL THICKNESS 的解析、
 * 模型字段保存、正反例（缺失/非正/未知/重复节点厚度、CAX/三维/桁架拒绝、
 * 带值选项与数据行拒绝）以及既有常厚度截面回归。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage96_nodal_thickness_parser(void)
{
    static const char *const types[4] = {
        "CPS4", "CPE4", "CPS8R", "CPE8R"
    };
    static const char *const four_nodes =
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n";
    static const char *const eight_nodes =
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n";
    char text[2048];
    int i;

    for (i = 0; i < 4; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int eight = (i >= 2);
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n%s"
                 "*ELEMENT,TYPE=%s,ELSET=EALL\n1,%s\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
                 "%s"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
                 "%s"
                 "*STEP\n*STATIC\n*END STEP\n",
                 eight ? eight_nodes : four_nodes, types[i],
                 eight ? "1,2,3,4,5,6,7,8" : "1,2,3,4",
                 (i % 2 == 0) ? "" : "*NODAL THICKNESS\nNALL,0.2\n",
                 (i % 2 == 0) ? "*NODAL THICKNESS\nNALL,0.2\n" : "");
        status = parse_text_case("stage96_nodal_positive.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        REQUIRE(model.section_count == 1, "二维实体节点厚度截面数量错误");
        CHECK(model.sections[0].nodal_thickness == 1 &&
                  fabs(model.sections[0].area - 1.0) < 1.0e-14,
              "二维实体截面应保存 NODAL THICKNESS 标志和名义占位面积");
        CHECK(model.node_count == (eight ? 8 : 4) &&
                  model.nodes[0].nodal_thickness_defined &&
                  fabs(model.nodes[0].nodal_thickness - 0.2) < 1.0e-14,
              "工程节点应保存 *NODAL THICKNESS 厚度");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        snprintf(text, sizeof(text),
                 "*NODE,NSET=NALL\n%s"
                 "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
                 "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.25\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 four_nodes);
        status = parse_text_case("stage96_constant_section.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.sections[0].nodal_thickness == 0 &&
                  fabs(model.sections[0].area - 0.25) < 1.0e-14,
              "常厚度二维实体截面回归应保持名义厚度且不启用节点厚度");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    expect_parse_failure(
        "stage96_missing_node.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\n1,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "缺少节点");
    expect_parse_failure(
        "stage96_nonpositive.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\nNALL,0.2\n1,0.\n",
        "正");
    expect_parse_failure(
        "stage96_unknown_node.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\n9,0.1\n",
        "不存在");
    expect_parse_failure(
        "stage96_duplicate.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\nNALL,0.2\n1,0.1\n",
        "重复");
    expect_parse_failure(
        "stage96_cax.inp",
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\nNALL,0.2\n",
        "仅支持二维平面");
    expect_parse_failure(
        "stage96_3d.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\nNALL,0.2\n",
        "仅支持二维平面");
    expect_parse_failure(
        "stage96_truss.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "*NODAL THICKNESS\nNALL,0.2\n",
        "仅支持二维平面");
    expect_parse_failure(
        "stage96_value.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS=1\n"
        "*NODAL THICKNESS\nNALL,0.2\n",
        "无值");
    expect_parse_failure(
        "stage96_data_line.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n"
        "0.2\n*NODAL THICKNESS\nNALL,0.2\n",
        "不接受");
}
