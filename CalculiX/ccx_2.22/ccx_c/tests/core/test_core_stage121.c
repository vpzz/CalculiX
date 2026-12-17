#include "test_core_common.h"

/*
 * 阶段121解析测试基础模型：固定节点 1、节点 2 带质量，提供
 * DASHPOTA/DASHPOT1/DASHPOT2 三种阻尼器单元集合。
 */
static const char *const s121_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*ELEMENT,TYPE=DASHPOTA,ELSET=EDA\n3,1,2\n"
    "*ELEMENT,TYPE=DASHPOT1,ELSET=ED1\n4,2\n"
    "*ELEMENT,TYPE=DASHPOT2,ELSET=ED2\n5,1,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 检查 *MODAL DYNAMIC 与常值 DASHPOTA/DASHPOT1/DASHPOT2、全局
 * *DAMPING 及 *MODAL DAMPING 共存的解析正例。
 */
void test_stage121_dashpot_modal_parser(void)
{
    static const char *const positive =
        "*DAMPING,ALPHA=2.,BETA=0.001\n"
        "*DASHPOT,ELSET=EDA\n2.\n"
        "*DASHPOT,ELSET=ED1\n1\n3.\n"
        "*DASHPOT,ELSET=ED2\n1,2\n4.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n"
        "*MODAL DAMPING\n1,0.1\n"
        "*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const table =
        "*DASHPOT,ELSET=EDA\n1.,1.\n2.,10.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const bad_dof1 =
        "*DASHPOT,ELSET=ED1\n7\n3.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const bad_dof2 =
        "*DASHPOT,ELSET=ED2\n1\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    static const char *const wrong_elset =
        "*DASHPOT,ELSET=ES\n2.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.001,0.01\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s", s121_base, positive);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s121_modal_dashpot.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.elements[2].dashpot_defined &&
              model.elements[2].dashpot_table_index == CCX_INDEX_NONE &&
              model.elements[2].dashpot_dof1 == 0 &&
              fabs(model.elements[2].dashpot_coefficient - 2.0) < 1.0e-12 &&
              model.elements[3].dashpot_defined &&
              model.elements[3].dashpot_dof1 == 1 &&
              model.elements[3].dashpot_dof2 == 0 &&
              fabs(model.elements[3].dashpot_coefficient - 3.0) < 1.0e-12 &&
              model.elements[4].dashpot_defined &&
              model.elements[4].dashpot_dof1 == 1 &&
              model.elements[4].dashpot_dof2 == 2 &&
              fabs(model.elements[4].dashpot_coefficient - 4.0) < 1.0e-12,
          "常值 DASHPOTA/DASHPOT1/DASHPOT2 应保存系数与方向自由度");
    CHECK(spec.has_modal_dynamic && spec.modal_damping_defined &&
              !spec.modal_damping_rayleigh &&
              fabs(spec.rayleigh_alpha - 2.0) < 1.0e-12 &&
              model.load_count == 1,
          "模态动力应接受阻尼器与全局 *DAMPING、直接 *MODAL DAMPING 共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", s121_base, table);
    expect_parse_failure("s121_modal_dashpot_table.inp", text,
                         "频率相关阻尼器表");
    snprintf(text, sizeof(text), "%s%s", s121_base, bad_dof1);
    expect_parse_failure("s121_modal_dashpot_dof1.inp", text,
                         "自由度行无效");
    snprintf(text, sizeof(text), "%s%s", s121_base, bad_dof2);
    expect_parse_failure("s121_modal_dashpot_dof2.inp", text,
                         "需要两个 1 到 6 的自由度");
    snprintf(text, sizeof(text), "%s%s", s121_base, wrong_elset);
    expect_parse_failure("s121_modal_dashpot_elset.inp", text,
                         "只能赋予阻尼器单元");
}
