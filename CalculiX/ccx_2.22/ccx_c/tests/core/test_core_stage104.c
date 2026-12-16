#include "test_core_common.h"

/*
 * 检查阶段104实体截面解析：三维 *SOLID SECTION 材料/单元集前向引用、
 * 不存在材料拒绝、二维平面实体省略厚度默认 1.0 与多行厚度拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage104_section_defaults(void)
{
    static const char *const forward =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*SOLID SECTION,ELSET=ELATE,MATERIAL=LATE\n"
        "*MATERIAL,NAME=LATE\n*ELASTIC\n1000.,0.3\n"
        "*ELEMENT,TYPE=C3D8,ELSET=ELATE\n1,1,2,3,4,5,6,7,8\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const plane_omitted =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage104_forward_section.inp", forward,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              model.sections[0].material_index != CCX_INDEX_NONE &&
              model.materials[model.sections[0].material_index]
                  .elastic_defined,
          "三维实体截面的材料与单元集前向引用应在输入末尾解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure(
        "stage104_missing_material.inp",
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=ELATE\n1,1,2,3,4,5,6,7,8\n"
        "*SOLID SECTION,ELSET=ELATE,MATERIAL=NOPE\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "不存在的材料");

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage104_plane_default.inp", plane_omitted,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.section_count == 1 &&
              fabs(model.sections[0].area - 1.0) < 1.0e-14,
          "二维平面应变实体省略厚度数据行时应采用默认厚度 1.0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure(
        "stage104_frequency_tmin.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n*STEP\n*FREQUENCY\n10,,,3.e-8\n"
        "*END STEP\n",
        "尚未实现");

    expect_parse_failure(
        "stage104_plane_two_rows.inp",
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n2.\n"
        "*STEP\n*STATIC\n*END STEP\n",
        "重复定义");
}
