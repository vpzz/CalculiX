#include "test_core_common.h"

/*
 * 检查阶段117 NLGEOM 静力预载后扰动频率/模态动力的分析步序列解析：
 * 正例覆盖无存储与存储频率、扰动模态动力和普通预载频率；反例覆盖
 * 不支持的第二分析步、材料非线性/非线性弹簧预载、扰动标记不匹配、
 * 非扰动预载模态动力和缺少频率存储步。
 */
void test_stage117_preload_perturbation_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const nlgeom_preload =
        "*STEP,NLGEOM\n*STATIC\n1.,0.5\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const frequency_no_storage =
        "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const frequency_storage =
        "*STEP,PERTURBATION\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const modal_step =
        "*STEP,PERTURBATION\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const plain_modal =
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n*END STEP\n";
    static const char *const plain_frequency =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plain_frequency_storage =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
    static const char *const linear_preload =
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const nonlinear_spring_preload =
        "*ELEMENT,TYPE=SPRINGA,ELSET=ESP\n2,1,2\n"
        "*SPRING,ELSET=ESP,NONLINEAR\n0.,0.\n20.,2.\n";
    static const char *const plastic_base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n3.\n"
        "*PLASTIC,HARDENING=ISOTROPIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s%s", base, nlgeom_preload,
             frequency_no_storage);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage117_nlgeom_freq.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload == 1 && spec.preload_nlgeom == 1 &&
              spec.perturbation == 1 && spec.frequency_perturbation == 1 &&
              spec.has_frequency == 1 && spec.step_count == 2 &&
              fabs(spec.preload_static_time_period - 0.5) < 1.0e-14 &&
              fabs(spec.preload_print.step_time - 0.5) < 1.0e-14,
          "NLGEOM 预载后扰动频率应保存预载非线性/扰动/时间快照");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s%s", base, nlgeom_preload,
             frequency_storage, modal_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage117_nlgeom_freq_modal.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 3 && spec.has_modal_dynamic == 1 &&
              spec.perturbation == 1 && spec.previous_frequency_storage == 1 &&
              spec.previous_frequency_perturbation == 1 &&
              spec.has_previous_modal_dynamic == 0 &&
              spec.preload_nlgeom == 1 && spec.has_preload == 1,
          "NLGEOM 预载→扰动存储频率→扰动模态动力三步序列应被接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", base, nlgeom_preload,
             plain_frequency);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage117_nlgeom_plain_freq.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload == 1 && spec.preload_nlgeom == 1 &&
              spec.perturbation == 0 && spec.frequency_perturbation == 0 &&
              spec.has_frequency == 1,
          "NLGEOM 预载后普通频率步应保持兼容且不置扰动标记");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s*STEP\n*STATIC\n*END STEP\n", base,
             nlgeom_preload);
    expect_parse_failure("stage117_second_static.inp", text,
                         "第二分析步不支持再次定义 *STATIC");
    snprintf(text, sizeof(text), "%s%s*STEP\n*DYNAMIC\n0.01,0.1\n*END STEP\n",
             base, nlgeom_preload);
    expect_parse_failure("stage117_nlgeom_dynamic.inp", text,
                         "NLGEOM 静力预载步后仅支持 *FREQUENCY");

    snprintf(text, sizeof(text), "%s%s%s%s", base, nlgeom_preload,
             plain_frequency_storage, plain_modal);
    expect_parse_failure("stage117_plain_modal.inp", text,
                         "静力预载步后的 *MODAL DYNAMIC 仅支持 "
                         "*STEP,PERTURBATION");
    snprintf(text, sizeof(text),
             "%s%s*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
             "*STEP,PERTURBATION\n*MODAL DYNAMIC\n0.01,0.1\n*END STEP\n",
             base, linear_preload);
    expect_parse_failure("stage117_modal_mismatch.inp", text,
                         "PERTURBATION 标记必须与前一");
    snprintf(text, sizeof(text), "%s%s%s", plastic_base, nlgeom_preload,
             frequency_no_storage);
    expect_parse_failure("stage117_plastic_preload.inp", text,
                         "材料非线性静力步后");
    snprintf(text, sizeof(text), "%s%s%s%s", base, nonlinear_spring_preload,
             nlgeom_preload, frequency_no_storage);
    expect_parse_failure("stage117_nonlinear_spring_preload.inp", text,
                         "非线性弹簧静力步后");
}
