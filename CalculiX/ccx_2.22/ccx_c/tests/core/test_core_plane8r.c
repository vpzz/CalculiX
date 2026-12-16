#include "test_core_common.h"

/*
 * 检查 CPS8R/CPE8R 类型解析、类型表、边界面压力/表面解析和代表错误边界。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_plane8r_type_and_parser(void)
{
    static const char *const names[2] = {"CPS8R", "CPE8R"};
    static const CcxElementType types[2] = {
        CCX_ELEMENT_CPS8R, CCX_ELEMENT_CPE8R
    };
    static const char *const template =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.02\n"
        "*SURFACE,NAME=SIDE\n1,S2\n"
        "*BOUNDARY\n1,1,2\n4,1,1\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P2,-100.\n"
        "*DSLOAD\nSIDE,P,50.\n"
        "*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxElementType type;
    const CcxElementTypeInfo *info;
    char text[2048];
    int length;
    int i;

    REQUIRE(ccx_element_type_from_name("cps8r", &type) &&
                type == CCX_ELEMENT_CPS8R,
            "CPS8R 类型名解析应大小写不敏感");
    REQUIRE(ccx_element_type_from_name("CPE8R", &type) &&
                type == CCX_ELEMENT_CPE8R,
            "CPE8R 类型名解析失败");
    info = ccx_element_type_info(CCX_ELEMENT_CPS8R);
    REQUIRE(info != NULL, "CPS8R 类型表项缺失");
    CHECK(strcmp(info->name, "CPS8R") == 0 &&
              info->family == CCX_SHAPE_QUAD8 &&
              info->category == CCX_CATEGORY_SOLID && info->dimension == 2 &&
              info->node_count == 8 && info->dof_per_node == 2 &&
              info->integration_point_count == 4 && info->face_count == 4 &&
              info->face_node_count == 3,
          "CPS8R 类型表项字段错误");
    info = ccx_element_type_info(CCX_ELEMENT_CPE8R);
    REQUIRE(info != NULL, "CPE8R 类型表项缺失");
    CHECK(strcmp(info->name, "CPE8R") == 0 &&
              info->family == CCX_SHAPE_QUAD8 &&
              info->category == CCX_CATEGORY_SOLID && info->dimension == 2 &&
              info->node_count == 8 && info->dof_per_node == 2 &&
              info->integration_point_count == 4 && info->face_count == 4 &&
              info->face_node_count == 3,
          "CPE8R 类型表项字段错误");
    REQUIRE(!ccx_element_type_from_name("CPS8X", &type),
            "未知二维减缩单元类型应被拒绝");

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int status;

        length = snprintf(text, sizeof(text), template, names[i]);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造二维八节点减缩单元输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("plane8r_parser.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.element_count == 1 &&
                  model.elements[0].type == types[i] &&
                  model.section_count == 1 &&
                  fabs(model.sections[0].area - 0.02) < 1.0e-14,
              "二维八节点减缩单元或截面厚度解析错误");
        CHECK(model.dload_count == 2 &&
                  model.dloads[0].kind == CCX_DLOAD_PRESSURE &&
                  model.dloads[0].face == 2 &&
                  fabs(model.dloads[0].magnitude + 100.0) < 1.0e-12 &&
                  fabs(model.dloads[1].magnitude - 50.0) < 1.0e-12,
              "实体边压力与线边表面 DSLOAD 展开错误");
        CHECK(model.surface_count == 1 &&
                  model.surfaces[0].face_count == 1 &&
                  model.surfaces[0].faces[0].node_count == 3 &&
                  model.surfaces[0].faces[0].orientation == 1,
              "二维实体线边 *SURFACE 面记录或外法向错误");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    expect_parse_failure(
        "plane8r_bad_type.inp",
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS8X,ELSET=EALL\n1,1,2,3,4\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "不支持单元类型");
    expect_parse_failure(
        "plane8r_nodes.inp",
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "单元连接不完整");
    {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case(
            "plane8r_thickness_default.inp",
            "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
            "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*STEP\n*STATIC\n*END STEP\n",
            &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.section_count == 1 &&
                  fabs(model.sections[0].area - 1.0) < 1.0e-14,
              "二维平面实体省略厚度数据行时应采用默认厚度 1.0");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    expect_parse_failure(
        "plane8r_face.inp",
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=CPE8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*SURFACE,NAME=S\n1,S5\n*STEP\n*STATIC\n*END STEP\n",
        "面编号");
    expect_parse_failure(
        "plane8r_section_print.inp",
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*ELEMENT,TYPE=CPS8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*SURFACE,NAME=S\n1,S2\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n"
        "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S,NAME=SP\nSOF\n"
        "*END STEP\n",
        "三维实体");
}
