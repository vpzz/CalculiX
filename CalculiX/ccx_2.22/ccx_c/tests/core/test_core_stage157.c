#include "test_core_common.h"
#include "material.h"

/* 阶段157：重复单元集合幂等语义与显式 NLGEOM 三维实体解析/校验测试。 */
#define S157_MESH                                                              \
    "*NODE,NSET=NALL\n"                                                        \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                    \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.8E-9\n"            \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"

/*
 * 解析并运行动力学输入，断言求解失败且错误消息包含指定文本。
 * name：测试输入文件名；text：输入文本；needle：错误消息片段；
 * description：断言说明。
 */
static void s157_expect_analysis_failure(const char *name, const char *text,
                                         const char *needle,
                                         const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case(name, text, &model, &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
          description);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查重复 ELSET 成员按幂等语义合并，并保留其余集合错误校验。 */
void test_stage157_elset_duplicate_semantics(void)
{
    static const char *const valid =
        S157_MESH
        "*NSET,NSET=NS1,GENERATE\n1,8\n"
        "*ELSET,ELSET=EALL,GENERATE\n1,1\n"
        "*ELSET,ELSET=E2\n1,1\n"
        "*ELSET,ELSET=E3\nEALL,E2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad_range =
        S157_MESH "*ELSET,ELSET=EALL,GENERATE\n2,1\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing =
        S157_MESH "*ELSET,ELSET=E2\n1,2\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const self_ref =
        S157_MESH "*ELSET,ELSET=E2\nE2\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_set =
        S157_MESH "*ELSET,ELSET=E2\nNOPE\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_element =
        S157_MESH "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int set_index;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage157_elset_dup.inp", valid, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    set_index = ccx_model_find_element_set(&model, "EALL");
    CHECK(set_index != CCX_INDEX_NONE &&
              model.element_sets[set_index].count == 1 &&
              model.element_sets[set_index].ids[0] == 1,
          "重复添加已存在单元成员应保持集合成员不变");
    set_index = ccx_model_find_element_set(&model, "E3");
    CHECK(set_index != CCX_INDEX_NONE &&
              model.element_sets[set_index].count == 1,
          "引用其他集合复制重复成员也应按幂等语义合并");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure("stage157_elset_range.inp", bad_range, "GENERATE");
    expect_parse_failure("stage157_elset_missing.inp", missing, "不存在");
    expect_parse_failure("stage157_elset_self.inp", self_ref, "不能引用自身");
    expect_parse_failure("stage157_elset_unknown.inp", unknown_set,
                         "不存在的单元集合");
    expect_parse_failure("stage157_elem_dup.inp", duplicate_element,
                         "单元重复定义");
}

/* 检查显式 NLGEOM 时间行、正交材料解析与不支持组合的明确报错。 */
void test_stage157_explicit_nlgeom_parser(void)
{
    static const char *const valid =
        S157_MESH
        "*NSET,NSET=N1\n5\n"
        "*DAMPING,ALPHA=2.,BETA=0.\n"
        "*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
        "1.E-8,5.E-6,5.E-7\n*DLOAD\n1,P1,-100.\n"
        "*NODE PRINT,NSET=N1\nU\n*EL FILE,NSET=N1\nENER\n*END STEP\n";
    static const char *const ortho =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHOTROPIC\n"
        "500000.,157200.,500000.,157200.,157200.,500000.,126200.,"
        "126200.,126200.\n*DENSITY\n7.8E-9\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP,INC=10,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-6\n*END STEP\n";
    static const char *const implicit_nl =
        S157_MESH "*STEP,NLGEOM\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const c3d8i =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.8E-9\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-6\n*END STEP\n";
    static const char *const shell =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.3\n*DENSITY\n7.8E-9\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-6\n*END STEP\n";
    static const char *const beta_damp =
        S157_MESH "*DAMPING,ALPHA=1.,BETA=0.001\n"
        "*STEP,NLGEOM\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-6\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage157_dyn_valid.inp", valid, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 1 && spec.has_dynamic == 1 &&
              spec.dynamic_explicit == 1 &&
              fabs(spec.dynamic_initial_increment - 1.0e-8) < 1.0e-20 &&
              fabs(spec.dynamic_time_period - 5.0e-6) < 1.0e-18 &&
              fabs(spec.dynamic_min_increment - 5.0e-7) < 1.0e-19 &&
              spec.step_max_increments == 100 &&
              spec.node_print_u && spec.el_file_ener,
          "显式 NLGEOM 时间行与输出请求应正确解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage157_dyn_ortho.inp", ortho, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 1 && spec.dynamic_explicit == 1 &&
              ccx_material_is_anisotropic_elastic(&model.materials[0]),
          "正交各向异性显式 NLGEOM 材料应解析并保留各向异性标记");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    s157_expect_analysis_failure("stage157_implicit_nl.inp", implicit_nl,
                                 "隐式动力学暂不支持 NLGEOM",
                                 "隐式动力 NLGEOM 应明确拒绝");
    s157_expect_analysis_failure("stage157_c3d8i_nl.inp", c3d8i, "C3D8I",
                                 "C3D8I 显式 NLGEOM 应明确拒绝");
    s157_expect_analysis_failure("stage157_shell_nl.inp", shell,
                                 "仅支持三维实体单元",
                                 "壳单元显式 NLGEOM 应明确拒绝");
    s157_expect_analysis_failure("stage157_beta_nl.inp", beta_damp,
                                 "BETA=0",
                                 "显式 NLGEOM 刚度比例阻尼应明确拒绝");
}
