#include "test_core_common.h"

/*
 * 检查薄膜单元类型表、*MEMBRANE SECTION 解析正反例、*CONTROLS 兼容解析
 * 以及薄膜单元与压力/非静态步/非平面几何组合的拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage101_membrane_parser(void)
{
    static const char *const meshes[3] = {
        "*ELEMENT,TYPE=M3D3,ELSET=EALL\n1,1,2,3\n",
        "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n",
        "*ELEMENT,TYPE=M3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    };
    static const char *const nodes =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const tail =
        "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.\n"
        "0.02\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const base_quad =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";
    static const char *const mesh_error_cases[] = {
        "*ELEMENT,TYPE=M3D6,ELSET=EALL\n1,1,2,3,4,5,6\n",
        "*ELEMENT,TYPE=M3D4R,ELSET=EALL\n1,1,2,3,4\n",
        "*ELEMENT,TYPE=M3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    };
    static const char *const mesh_error_needles[] = {
        "M3D6", "M3D4R", "M3D8R"
    };
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char text[4096];
    int status;
    int i;

    for (i = 0; i < 3; ++i) {
        static const CcxElementType types[3] = {
            CCX_ELEMENT_M3D3, CCX_ELEMENT_M3D4, CCX_ELEMENT_M3D8
        };
        static const int counts[3] = {3, 4, 8};
        static const int ips[3] = {1, 4, 9};
        const CcxElementTypeInfo *info = ccx_element_type_info(types[i]);
        CHECK(info != NULL && info->category == CCX_CATEGORY_MEMBRANE &&
                  info->node_count == counts[i] && info->dof_per_node == 3 &&
                  info->integration_point_count == ips[i],
              "M3D3/M3D4/M3D8 类型表节点数/3 平移自由度/积分点数应正确");
        snprintf(text, sizeof(text), "%s%s%s", nodes, meshes[i], tail);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("stage101_membrane_positive.inp", text,
                                 &model, &spec, &error);
        CHECK(status == CCX_OK, "薄膜单元与 *MEMBRANE SECTION 正例应解析成功");
        CHECK(model.section_count == 1 &&
                  model.sections[0].kind == CCX_SECTION_MEMBRANE &&
                  model.sections[0].area == 0.02 &&
                  model.sections[0].offset == 0.0 &&
                  model.elements[0].section_index == 0,
              "薄膜截面应保存厚度、kind 为零偏移并绑定单元");
        CHECK(spec.has_static && spec.controls_i0 == 0,
              "薄膜静力步应解析且无 *CONTROLS 时 i0 保持缺省");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    snprintf(text, sizeof(text), "%s%s%s",
             nodes, meshes[1],
             "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.02\n"
             "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=TIME INCREMENTATION\n"
             "30,30,9,100,30,4,,5,,,\n0.25,0.5,0.75,0.85,,,1.5,,\n"
             "*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage101_membrane_controls.inp", text,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.controls_time_incrementation == 1 && spec.controls_i0 == 30 &&
              spec.controls_integer[3] == 100 &&
              fabs(spec.controls_real[0] - 0.25) < 1.0e-12 &&
              fabs(spec.controls_real[4] - 1.5) < 1.0e-12,
          "步内 *CONTROLS,TIME INCREMENTATION 两行参数应被解析保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=NOPE,"
             "MATERIAL=EL\n0.01\n*STEP\n*STATIC\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_unknown_elset.inp", text, "单元集合");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=NOPE\n0.01\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_unknown_material.inp", text,
                         "不存在的材料");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_zero_thickness.inp", text,
                         "正的有限厚度");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n-0.01\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_negative_thickness.inp", text,
                         "正的有限厚度");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL,OFFSET=0.1\n0.01\n*STEP\n*STATIC\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_offset.inp", text, "OFFSET=0");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL,ORIENTATION=O\n0.01\n*STEP\n*STATIC\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL\n"
             "0.01\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_missing_material.inp", text,
                         "ELSET 和 MATERIAL");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n0.02\n*STEP\n*STATIC\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_extra_data.inp", text, "截面");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n*MEMBRANE SECTION,"
             "ELSET=EALL,MATERIAL=EL\n0.01\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_after_step.inp", text, "*STEP 之前");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_missing_thickness.inp", text,
                         "厚度数据");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n*STEP\n*STATIC\n*DLOAD\nEALL,P,1.\n"
             "*END STEP\n", base_quad);
    expect_parse_failure("stage101_pressure.inp", text, "薄膜单元不支持压力");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n*STEP\n*FREQUENCY\n1\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_frequency.inp", text, "仅支持静力");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n*STEP\n*BUCKLE\n1\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_buckle.inp", text, "仅支持静力");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
             base_quad);
    expect_parse_failure("stage101_dynamic.inp", text, "仅支持静力");
    snprintf(text, sizeof(text), "%s*MEMBRANE SECTION,ELSET=EALL,"
             "MATERIAL=EL\n0.01\n*RIGID BODY,ELSET=EALL,REF NODE=1,"
             "ROT NODE=2\n*STEP\n*STATIC\n*END STEP\n", base_quad);
    expect_parse_failure("stage101_rigid.inp", text, "RIGID BODY");
    for (i = 0; i < 3; ++i) {
        snprintf(text, sizeof(text), "%s%s*MEMBRANE SECTION,ELSET=EALL,"
                 "MATERIAL=EL\n0.01\n*STEP\n*STATIC\n*END STEP\n",
                 nodes, mesh_error_cases[i]);
        expect_parse_failure("stage101_unsupported_membrane_type.inp", text,
                             mesh_error_needles[i]);
    }
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0.01\n4,0,1,0\n"
             "*ELEMENT,TYPE=M3D4,ELSET=EALL\n1,1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*MEMBRANE SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
             "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
             "*STEP\n*STATIC\n*END STEP\n");
    status = run_static_text_case("stage101_warped.inp", text, &model, &spec,
                                  &result, &error);
    CHECK(status != CCX_OK && strstr(error.message, "初始平面") != NULL,
          "非平面薄膜单元应在分析校验中明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
