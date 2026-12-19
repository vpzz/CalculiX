#include "test_core_common.h"

/*
 * 阶段153：纯热传导 *GAP CONDUCTANCE 解析正例、表格数据与接触对校验错误。
 */
#define S153_MESH                                                             \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                     \
    "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NSLAV\n3,4\n"                    \
    "*SURFACE,NAME=SMAST\n1,S5\n"                                            \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                 \
    "*SURFACE,NAME=SELAV\n1,S6\n"
#define S153_MECH "*BOUNDARY\nNLEFT,1,3\n"
#define S153_MAT                                                              \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.E-5\n"            \
    "*CONDUCTIVITY\n50.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S153_PAIR                                                             \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"      \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSELAV,SMAST\n"
#define S153_IFACE                                                            \
    "*SURFACE INTERACTION,NAME=SI1\n"                                        \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7,3.\n"
#define S153_STEP                                                             \
    "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"                             \
    "*BOUNDARY\nNLEFT,11,11,0.\n2,11,11,100.\n*END STEP\n"
#define S153_BASE S153_MESH S153_MECH S153_MAT S153_PAIR S153_IFACE

/* 检查 *GAP CONDUCTANCE 常值/压力表解析、*SURFACE BEHAVIOR 前置与机械约束忽略。 */
void test_stage153_gap_conductance_parser_positive(void)
{
    static const char *const constant_text =
        S153_BASE "*GAP CONDUCTANCE\n1.\n" S153_STEP;
    static const char *const table_text =
        S153_BASE "*GAP CONDUCTANCE\n1.,0.\n2.,100.\n" S153_STEP;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int interaction_index;
    double value;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage153_const.inp", constant_text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    interaction_index = ccx_model_find_interaction(&model, "SI1");
    REQUIRE(interaction_index != CCX_INDEX_NONE, "相互作用 SI1 应存在");
    CHECK(model.interactions[interaction_index].gap_conductance_defined == 1 &&
              model.interactions[interaction_index]
                      .gap_conductance_group_count == 1 &&
              model.interactions[interaction_index]
                      .gap_conductance_groups[0].count == 1 &&
              fabs(model.interactions[interaction_index]
                           .gap_conductance_groups[0]
                           .points[0]
                           .conductance - 1.0) < 1e-12 &&
              fabs(model.interactions[interaction_index]
                           .gap_conductance_groups[0]
                           .points[0]
                           .pressure) < 1e-12,
          "*GAP CONDUCTANCE 1. 应保存为压力 0、导热系数 1 的常值表");
    CHECK(model.contact_pair_count == 2 && model.constraint_count == 4 &&
              model.materials[0].elastic_defined == 1 &&
              spec.thermal_boundary_count == 5,
          "纯热步应允许节点-面/面-面 gap 接触对、机械约束与 ELASTIC/EXPANSION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage153_table.inp", table_text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    interaction_index = ccx_model_find_interaction(&model, "SI1");
    REQUIRE(interaction_index != CCX_INDEX_NONE, "相互作用 SI1 应存在");
    value = ccx_model_eval_gap_conductance(
        &model.interactions[interaction_index], 50.0, 0.0, &error);
    CHECK(model.interactions[interaction_index]
                  .gap_conductance_groups[0].count == 2 &&
              value == 1.5,
          "压力-导热系数表应按压力线性插值并在端点外保持常值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 *GAP CONDUCTANCE 与纯热接触对校验的明确错误边界。 */
void test_stage153_gap_conductance_errors(void)
{
    typedef struct S153ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S153ErrorCase;
    static const S153ErrorCase cases[] = {
        {"s153_no_interaction.inp",
         S153_MESH S153_MAT "*GAP CONDUCTANCE\n1.\n" S153_STEP,
         "前缺少 *SURFACE INTERACTION"},
        {"s153_no_behavior.inp",
         S153_MESH S153_MAT "*SURFACE INTERACTION,NAME=SI1\n"
         "*GAP CONDUCTANCE\n1.\n" S153_STEP, "*SURFACE BEHAVIOR"},
        {"s153_duplicate.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.\n*GAP CONDUCTANCE\n1.\n" S153_STEP,
         "重复定义"},
        {"s153_user.inp",
         S153_BASE "*GAP CONDUCTANCE,USER\n1.\n" S153_STEP, "USER"},
        {"s153_option.inp",
         S153_BASE "*GAP CONDUCTANCE,FOO\n1.\n" S153_STEP, "不支持选项"},
        {"s153_no_data.inp",
         S153_BASE "*GAP CONDUCTANCE\n" S153_STEP, "缺少数据行"},
        {"s153_zero.inp",
         S153_BASE "*GAP CONDUCTANCE\n0.\n" S153_STEP, "正的有限数"},
        {"s153_text.inp",
         S153_BASE "*GAP CONDUCTANCE\nabc\n" S153_STEP, "正的有限数"},
        {"s153_pressure_text.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.,inf\n" S153_STEP,
         "压力必须为有限数"},
        {"s153_pressure_order.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.,100.\n2.,100.\n" S153_STEP,
         "严格递增"},
        {"s153_temperature.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.,0.,20.\n2.,0.,100.\n" S153_STEP,
         "温度相关"},
        {"s153_after_step.inp",
         S153_MESH S153_MAT S153_PAIR S153_IFACE
         "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
         "*GAP CONDUCTANCE\n1.\n"
         "*BOUNDARY\nNLEFT,11,11,0.\n*END STEP\n",
         "必须位于所有 *STEP 之前"},
        {"s153_missing_gap.inp",
         S153_MESH S153_MAT S153_PAIR S153_IFACE S153_STEP,
         "缺少 *GAP CONDUCTANCE"},
        {"s153_unknown_interaction.inp",
         S153_MESH S153_MAT "*CONTACT PAIR,INTERACTION=SI2\nSSLAV,SMAST\n"
         S153_IFACE "*GAP CONDUCTANCE\n1.\n" S153_STEP,
         "未定义的相互作用"},
        {"s153_tie.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.\n*TIE,NAME=T1\nSSLAV,SMAST\n"
         S153_STEP, "绑定"},
        {"s153_friction.inp",
         S153_BASE "*GAP CONDUCTANCE\n1.\n*FRICTION\n0.2\n" S153_STEP,
         "FRICTION"},
        {"s153_tied_behavior.inp",
         S153_MESH S153_MAT S153_PAIR
         "*SURFACE INTERACTION,NAME=SI1\n"
         "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n1.E7\n"
         "*GAP CONDUCTANCE\n1.\n" S153_STEP, "TIED"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text,
                             cases[i].token);
    }
}
