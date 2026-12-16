#include "test_core_common.h"

/* 单自由度弹簧-质量基础模型，用于 *BOUNDARY,OP 解析正反例。 */
static const char *const bop_model =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING2,ELSET=ES\n1,1,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
    "*SPRING,ELSET=ES\n1,1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n";

/*
 * 检查 *BOUNDARY,OP=NEW/OP=MOD 解析正例：大小写与无空格写法、与 AMPLITUDE
 * 组合、多个 OP=NEW 块、步外 OP=NEW、以及 OP=MOD 对预载约束快照的独立性。
 */
void test_stage94_boundary_op_parser_positive(void)
{
    static const char *const new_spellings[] = {
        "OP=NEW", "op=new", "OPNEW", "opnew"
    };
    static const char *const mod_spellings[] = {
        "OP=MOD", "op=mod", "OPMOD", "opmod"
    };
    static const char *const combined_step =
        "*BOUNDARY\n1,1,3\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
        "*STEP\n*STATIC\n"
        "*BOUNDARY,OP=NEW\n1,1,3\n2,2,3\n"
        "*BOUNDARY,op=mod,AMPLITUDE=a1\n2,1,1,0.5\n*END STEP\n";
    static const char *const multi_new =
        "*STEP\n*STATIC\n*BOUNDARY,OP=NEW\n1,1,3\n"
        "*BOUNDARY,OP=NEW\n2,2,3\n*END STEP\n";
    static const char *const outside_new =
        "*BOUNDARY\n1,1,3\n*BOUNDARY,OP=NEW\n2,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const preload_mod =
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n"
        "*STEP\n*DYNAMIC\n0.01,0.1\n"
        "*BOUNDARY,OP=MOD\n2,1,1\n*END STEP\n";
    char text[4096];
    char name[64];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t i;
    int status;

    snprintf(text, sizeof(text), "%s%s", bop_model, combined_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("bop_combined.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.constraint_count == 2 &&
              model.constraints[0].node_index == 0 &&
              model.constraints[0].dof_mask == 0x7U &&
              model.constraints[1].node_index == 1 &&
              model.constraints[1].dof_mask == 0x7U &&
              model.constraints[1].prescribed[0] == 0.5 &&
              model.constraints[1].amplitude_index[0] == 0,
          "OP=NEW 应清除旧约束，OP=MOD 应与 AMPLITUDE 组合累积修改");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(new_spellings) / sizeof(new_spellings[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s",
                 bop_model,
                 "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n");
        snprintf(text + strlen(text), sizeof(text) - strlen(text),
                 "*BOUNDARY,%s\n1,1,3\n*END STEP\n",
                 new_spellings[i]);
        snprintf(name, sizeof(name), "bop_new_%zu.inp", i);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case(name, text, &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.constraint_count == 1 &&
                  model.constraints[0].node_index == 0,
              "OP=NEW 大小写及紧凑写法应清除此前全部位移约束");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < sizeof(mod_spellings) / sizeof(mod_spellings[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s",
                 bop_model,
                 "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n");
        snprintf(text + strlen(text), sizeof(text) - strlen(text),
                 "*BOUNDARY,%s\n2,1,1\n*END STEP\n",
                 mod_spellings[i]);
        snprintf(name, sizeof(name), "bop_mod_%zu.inp", i);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case(name, text, &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.constraint_count == 2 &&
                  model.constraints[1].node_index == 1 &&
                  model.constraints[1].dof_mask == 0x7U,
              "OP=MOD 大小写及紧凑写法应保持原有约束并合并新增自由度");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    snprintf(text, sizeof(text), "%s%s", bop_model, multi_new);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("bop_multi.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.constraint_count == 1 &&
              model.constraints[0].node_index == 1 &&
              model.constraints[0].dof_mask == 0x6U,
          "多个 OP=NEW 块应每次清除后再施加当前块约束");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", bop_model, outside_new);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("bop_outside.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.constraint_count == 1 &&
              model.constraints[0].node_index == 1,
          "步外 OP=NEW 应清除模型全局约束");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", bop_model, preload_mod);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("bop_preload_mod.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.preload_constraint_count == 2 &&
              spec.preload_constraints[1].node_index == 1 &&
              spec.preload_constraints[1].dof_mask == 0x6U &&
              model.constraint_count == 2 &&
              model.constraints[1].dof_mask == 0x7U,
          "OP=MOD 修改当前约束时预载约束快照应保持原值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *BOUNDARY,OP 反例：非法/空/重复选项、空块、未知节点/集合/自由度、
 * 未知振幅、稳态频响与模态动力拒绝、步后拒绝以及 *CLOAD、*DLOAD、*DSLOAD
 * 的 OP 选项明确未支持。
 */
void test_stage94_boundary_op_parser_errors(void)
{
    static const char *const boundary_cases[][2] = {
        {"*BOUNDARY,OP=FOO\n1,1,3\n", "只支持 NEW 或 MOD"},
        {"*BOUNDARY,OPNEW=YES\n1,1,3\n", "不接受取值"},
        {"*BOUNDARY,OP=NEW,OPNEW\n1,1,3\n", "OP 选项重复给出"},
        {"*BOUNDARY,OP=NEW,OP=MOD\n1,1,3\n", "关键字选项重复"},
        {"*BOUNDARY,OP=NEW\n", "缺少数据行"},
        {"*BOUNDARY,OP=NEW\n9,1,1\n", "不存在的节点"},
        {"*BOUNDARY,OP=NEW\nNOPE,1,1\n", "不存在的节点集合"},
        {"*BOUNDARY,OP=NEW\n2,7,7\n", "自由度范围"},
        {"*BOUNDARY,OP=NEW,AMPLITUDE=NOPE\n1,1,3\n", "不存在的振幅"}
    };
    static const char *const load_cases[][2] = {
        {"*CLOAD,OP=NEW\n2,1,1.\n", "*CLOAD 的 OP=NEW/OP=MOD"},
        {"*DLOAD,OP=NEW\nES,P,1.\n", "*DLOAD 的 OP=NEW/OP=MOD"},
        {"*DSLOAD,OP=NEW\nS,P,1.\n", "*DSLOAD 的 OP=NEW/OP=MOD"}
    };
    static const char *const steady_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY,OP=NEW\n1,1,3\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
        "*BOUNDARY,OP=NEW\n1,1,3\n*END STEP\n";
    char text[4096];
    char name[64];
    size_t i;

    for (i = 0; i < sizeof(boundary_cases) / sizeof(boundary_cases[0]); ++i) {
        snprintf(text, sizeof(text), "%s%s*STEP\n*STATIC\n*END STEP\n",
                 bop_model, boundary_cases[i][0]);
        snprintf(name, sizeof(name), "bop_err_%zu.inp", i);
        expect_parse_failure(name, text, boundary_cases[i][1]);
    }
    expect_parse_failure("bop_op_empty.inp",
                         "*NODE,NSET=NALL\n1,0,0,0\n"
                         "*BOUNDARY,OP=\n1,1,1\n"
                         "*STEP\n*STATIC\n*END STEP\n", "关键字选项");
    for (i = 0; i < sizeof(load_cases) / sizeof(load_cases[0]); ++i) {
        snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n%s*END STEP\n",
                 bop_model, load_cases[i][0]);
        snprintf(name, sizeof(name), "bop_load_err_%zu.inp", i);
        expect_parse_failure(name, text, load_cases[i][1]);
    }
    snprintf(text, sizeof(text), "%s%s", bop_model, steady_step);
    expect_parse_failure("bop_steady_err.inp", text, "稳态频响");
    snprintf(text, sizeof(text), "%s%s", bop_model, modal_step);
    expect_parse_failure("bop_modal_err.inp", text, "模态动力");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*END STEP\n*BOUNDARY,OP=NEW\n1,1,3\n",
             bop_model);
    expect_parse_failure("bop_after_err.inp", text, "分析步结束后");
}
