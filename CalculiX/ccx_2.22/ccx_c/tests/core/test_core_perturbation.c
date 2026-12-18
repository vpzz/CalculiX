#include "test_core_common.h"

/*
 * 检查 *STEP,PERTURBATION 的解析、第二静力预载步后频率步的正例以及
 * 首步、前步非静力、错误分析类型、带值/重复/未知选项和频率存储组合的错误。
 */
void test_perturbation_parser(void)
{
    static const char *const prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,3\n";
    static const char *const preload =
        "*STEP\n*STATIC\n*CLOAD\n5,1,10.\n*END STEP\n";
    static const char *const perturbation_step =
        "*STEP,perturbation\n*FREQUENCY\n10,0.01\n*END STEP\n";
    static const char *const normal_step =
        "*STEP\n*FREQUENCY\n2\n*END STEP\n";
    static const char *const first_step =
        "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const wrong_static =
        "*STEP,PERTURBATION\n*STATIC\n*END STEP\n";
    static const char *const wrong_dynamic =
        "*STEP,PERTURBATION\n*DYNAMIC\n*END STEP\n";
    static const char *const wrong_buckle =
        "*STEP,PERTURBATION\n*BUCKLE\n1\n*END STEP\n";
    static const char *const storage_step =
        "*STEP,PERTURBATION\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const frequency_storage_previous =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const with_value =
        "*STEP,PERTURBATION=YES\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const duplicate =
        "*STEP,PERTURBATION,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const unknown =
        "*STEP,PERTURBATION,FOO\n*FREQUENCY\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", prefix, preload,
             perturbation_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("perturbation_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.perturbation == 1 && spec.step_count == 2 &&
              spec.has_preload == 1 && spec.has_frequency == 1,
          "*STEP,PERTURBATION 应作为第二静力预载步后的扰动频率步保存");
    CHECK(spec.eigen_count == 10 &&
              fabs(spec.frequency_lower - 0.01) < 1.0e-14,
          "*FREQUENCY 数据行第二字段应按频率下界保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, normal_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("perturbation_absent.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.perturbation == 0 && spec.has_preload == 1 &&
              spec.eigen_count == 2,
          "未带 PERTURBATION 的既有静力预载频率路径应保持可用且标志为 0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", prefix, first_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("perturbation_first.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.perturbation == 1 && spec.frequency_perturbation == 1 &&
              spec.has_frequency == 1 && spec.step_count == 1 &&
              spec.has_preload == 0,
          "*STEP,PERTURBATION 首步 *FREQUENCY 应作为参考状态扰动频率步接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, wrong_static);
    expect_parse_failure("perturbation_static.inp", text,
                         "分析步只支持 *FREQUENCY");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, wrong_dynamic);
    expect_parse_failure("perturbation_dynamic.inp", text,
                         "分析步只支持 *FREQUENCY");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, wrong_buckle);
    expect_parse_failure("perturbation_buckle.inp", text,
                         "分析步只支持 *FREQUENCY");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, storage_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("perturbation_storage.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.perturbation == 1 && spec.frequency_storage == 1 &&
              spec.has_preload == 1 && spec.has_frequency == 1,
          "*STEP,PERTURBATION 应允许 *FREQUENCY,STORAGE=YES 扰动频率存储");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    expect_parse_failure("perturbation_previous_nonstatic.inp",
                         frequency_storage_previous, "线性静力预载步");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, with_value);
    expect_parse_failure("perturbation_value.inp", text, "不接受取值");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, duplicate);
    expect_parse_failure("perturbation_duplicate.inp", text, "选项重复");
    snprintf(text, sizeof(text), "%s%s%s", prefix, preload, unknown);
    expect_parse_failure("perturbation_unknown.inp", text, "不支持选项");
}
