#include "test_core_common.h"

/*
 * 阶段141：*MPC 平均转动约束 MEANROT 与 *CONTROLS,PARAMETERS=FIELD
 * 解析及错误边界测试。
 */
#define S141_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,1\n10,0,0,0\n11,0.5,0,0.5\n"                                      \
    "*NSET,NSET=BOT\n1,2,3,4\n"                                              \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S141_MEANROT \
    "*MPC\nMEANROT,5,5,5,6,6,6,7,7,7,8,8,8,9\n"
#define S141_STEP \
    "*STEP\n*STATIC\n*BOUNDARY\nBOT,1,3\n9,1,1,0.01\n*END STEP\n"
#define S141_NL_STEP \
    "*STEP,NLGEOM\n*STATIC\n*BOUNDARY\nBOT,1,3\n9,1,1,0.01\n*END STEP\n"
#define S141_CPS_MESH                                                          \
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0,0,1\n"                 \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"                             \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
#define S141_PLASTIC_MESH                                                      \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "9,0,0,1\n"                                                               \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"            \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"

/*
 * 检查 MEANROT 解析正例：节点云三重复模式、转轴、线性化系数、NSET
 * 展开、线性/显式 NLGEOM 标志以及与 BEAM 自动 NLGEOM 的区别。
 */
void test_stage141_meanrot_parser_positive(void)
{
    static const char *const base = S141_MESH S141_MEANROT;
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int dep;
    ccx_int axis;
    int status;
    int t;
    int found_axis = 0;

    snprintf(text, sizeof(text), "%s%s", base, S141_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage141_meanrot_linear.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    dep = ccx_model_find_node(&model, 5);
    axis = ccx_model_find_node(&model, 9);
    CHECK(model.mpc_definition_count == 1 && model.equation_count == 1 &&
              model.mpc_definitions[0].kind ==
                  CCX_MPC_CONSTRAINT_MEANROT &&
              model.mpc_definitions[0].node_count == 4 &&
              model.mpc_definitions[0].axis_node_index == axis,
          "MEANROT 定义应保存 4 节点云、转轴节点和 MEANROT 类型");
    CHECK(model.equations[0].mpc_kind == CCX_MPC_CONSTRAINT_MEANROT &&
              model.equations[0].terms[0].node_index == dep &&
              model.equations[0].terms[0].dof == 1 &&
              fabs(model.equations[0].terms[0].coefficient - 1.0) < 1.0e-12,
          "MEANROT 依赖自由度应取节点云首个最大系数平移项（节点 5 x）");
    for (t = 0; t < model.equations[0].term_count; ++t) {
        const CcxMpcTerm *term = &model.equations[0].terms[t];

        if (term->node_index == axis && term->dof == 1) {
            found_axis = 1;
            CHECK(fabs(term->coefficient + 4.0) < 1.0e-12,
                  "MEANROT 转轴节点自由度 1 系数应为 -nkn=-4");
        }
    }
    CHECK(found_axis == 1 && model.equations[0].term_count == 9,
          "MEANROT 线性方程应含 8 个节点云非零项与转轴项");
    CHECK(spec.has_static == 1 && spec.nlgeom == 0 && spec.step_count == 1,
          "无显式 NLGEOM 的 MEANROT 不应自动启用几何非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, S141_NL_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage141_meanrot_nl.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 1 && spec.has_static == 1,
          "显式 *STEP,NLGEOM 的 MEANROT 应启用几何非线性");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*NSET,NSET=N5\n5\n*NSET,NSET=N6\n6\n"
             "*NSET,NSET=N7\n7\n*NSET,NSET=N8\n8\n*NSET,NSET=NAX\n9\n"
             "*MPC\nMEANROT,N5,N5,N5,N6,N6,N6,N7,N7,N7,N8,N8,N8,NAX\n"
             "%s", S141_MESH, S141_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage141_meanrot_nset.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.mpc_definition_count == 1 &&
              model.mpc_definitions[0].node_count == 4 &&
              model.equation_count == 1,
          "MEANROT 应支持 NSET 按展开顺序构造三重复节点云与转轴");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*MPC\nbeam,5,6\n%s", S141_MESH,
             S141_STEP);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage141_beam_auto.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom == 1 && model.mpc_definitions[0].kind ==
                                  CCX_MPC_CONSTRAINT_BEAM,
          "既有 BEAM *MPC 仍应自动启用 NLGEOM");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *CONTROLS,PARAMETERS=FIELD 正例、空字段默认值保持及非法参数拒绝。
 */
void test_stage141_controls_field_parser(void)
{
    static const char *const base = S141_MESH;
    static const char *const step_ok =
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\n"
        "0.25,0.25,0.01,,0.02,1.E-5,1.E-3,1.E-8\n*END STEP\n";
    static const char *const bad_cases[] = {
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FOO\n0.1\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\nabc\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\n-0.1\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\n"
        "1,1,1,1,1,1,1,1,1\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\n0.1\n0.2\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTROLS,PARAMETERS=FIELD,FOO\n0.1\n*END STEP\n"
    };
    static const char *const needles[] = {
        "不支持", "有限实数", "非负", "1 到 8", "最多一行", "缺少控制数据行",
        "不支持选项"
    };
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t i;
    int status;

    snprintf(text, sizeof(text), "%s%s", base, step_ok);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage141_controls_field.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.controls_field_defined == 1 &&
              fabs(spec.controls_field[0] - 0.25) < 1.0e-12 &&
              fabs(spec.controls_field[1] - 0.25) < 1.0e-12 &&
              fabs(spec.controls_field[2] - 0.01) < 1.0e-12 &&
              spec.controls_field[3] == 0.0 &&
              fabs(spec.controls_field[4] - 0.02) < 1.0e-12 &&
              fabs(spec.controls_field[5] - 1.0e-5) < 1.0e-12 &&
              fabs(spec.controls_field[6] - 1.0e-3) < 1.0e-12 &&
              fabs(spec.controls_field[7] - 1.0e-8) < 1.0e-12,
          "FIELD 模式应保存八个参数且空字段保留默认 0");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(bad_cases) / sizeof(bad_cases[0]); ++i) {
        char name[64];

        snprintf(name, sizeof(name), "stage141_controls_bad%zu.inp", i);
        snprintf(text, sizeof(text), "%s%s", base, bad_cases[i]);
        expect_parse_failure(name, text, needles[i]);
    }
}

/*
 * 检查 MEANROT 数据模式、重复/转轴、位置/选项、分析类型、材料/单元及
 * 与其他约束组合的错误边界。
 */
void test_stage141_meanrot_parser_errors(void)
{
    static const struct S141ErrorCase {
        const char *name;
        const char *text;
        const char *needle;
    } cases[] = {
        {"s141_count.inp",
         S141_MESH "*MPC\nMEANROT,5,5,5,6,6\n" S141_STEP, "节点数量"},
        {"s141_pattern.inp",
         S141_MESH "*MPC\nMEANROT,5,5,6,6,6,6,7,7,7,8,8,8,9\n" S141_STEP,
         "连续重复"},
        {"s141_dup.inp",
         S141_MESH "*MPC\nMEANROT,5,5,5,5,5,5,7,7,7,8,8,8,9\n" S141_STEP,
         "重复节点"},
        {"s141_axis_cloud.inp",
         S141_MESH "*MPC\nMEANROT,5,5,5,6,6,6,7,7,7,8,8,8,5\n" S141_STEP,
         "转轴节点"},
        {"s141_zero_axis.inp",
         S141_MESH "*MPC\nMEANROT,5,5,5,6,6,6,7,7,7,8,8,8,10\n" S141_STEP,
         "转轴向量长度为零"},
        {"s141_unknown.inp",
         S141_MESH "*MPC\nMEANROT,5,5,5,6,6,6,7,7,7,8,8,8,99\n" S141_STEP,
         "不存在的节点"},
        {"s141_set.inp",
         S141_MESH "*MPC\nMEANROT,NOPE\n" S141_STEP,
         "不存在的节点集合"},
        {"s141_in_step.inp",
         S141_MESH "*STEP\n*STATIC\n*MPC\n"
         "MEANROT,5,5,5,6,6,6,7,7,7,8,8,8,9\n*END STEP\n", "之前"},
        {"s141_option.inp",
         S141_MESH "*MPC,FOO\nMEANROT,5,5,5,6,6,6,7,7,7,8,8,8,9\n"
         S141_STEP, "选项"},
        {"s141_perturb.inp",
         S141_MESH S141_MEANROT
         "*STEP,PERTURBATION\n*FREQUENCY\n1\n*END STEP\n", "PERTURBATION"},
        {"s141_mixed.inp",
         S141_MESH S141_MEANROT "*MPC\nBEAM,1,5\n" S141_STEP, "组合"},
        {"s141_two.inp",
         S141_MESH S141_MEANROT S141_MEANROT S141_STEP, "仅支持单一定义"},
        {"s141_fixed.inp",
         S141_MESH "*BOUNDARY\n5,1,3\n6,1,3\n7,1,3\n8,1,3\n"
         S141_MEANROT S141_STEP, "依赖自由度"},
        {"s141_2d.inp",
         S141_CPS_MESH "*MPC\nMEANROT,1,1,1,2,2,2,3,3,3,4,4,4,5\n"
         "*STEP\n*STATIC\n*END STEP\n", "三维实体"},
        {"s141_plastic.inp",
         S141_PLASTIC_MESH S141_MEANROT
         "*STEP\n*STATIC\n*BOUNDARY\n1,1,3\n9,1,1,0.01\n*END STEP\n",
         "常值各向同性线弹性"},
        {"s141_dynamic.inp",
         S141_MESH S141_MEANROT "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n",
         "仅支持单分析步静态"},
        {"s141_amplitude.inp",
         S141_MESH "*AMPLITUDE,NAME=A\n0.,0.,1.,1.\n" S141_MEANROT S141_STEP,
         "AMPLITUDE"},
        {"s141_multistep.inp",
         S141_MESH S141_MEANROT
         "*STEP\n*STATIC\n*END STEP\n*STEP\n*STATIC\n*END STEP\n",
         "多分析步"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].needle);
    }
}
