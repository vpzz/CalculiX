#include "test_core_common.h"

/*
 * 稳态频响指定位移解析测试基础模型：两个节点、接地弹簧与两个点质量，
 * 节点 1 全部平移固定、节点 2 的 2/3 自由度固定。
 */
static const char *const steady_boundary_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,2\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM1\n1.\n"
    "*MASS,ELSET=EM2\n2.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 频率存储分析步文本。
 */
static const char *const steady_boundary_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
/*
 * 未预先固定节点 1 平移自由度的基础模型，用于验证稳态步补充零固定、
 * 全局非零边界与频率存储步/静力步边界回归。
 */
static const char *const steady_boundary_open_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,2\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM1\n1.\n"
    "*MASS,ELSET=EM2\n2.\n";


/*
 * 在模型中查找指定节点自由度的约束信息。
 * model：模型；node_index：节点索引；dof：1 到 6 自由度；
 * covered：输出是否存在该自由度约束位；prescribed：输出指定位移值；
 * amplitude：输出振幅索引。
 * 返回值：找到包含该节点的约束记录返回 1，否则返回 0。
 */
static int find_boundary_constraint(const CcxModel *model, ccx_int node_index,
                                    int dof, int *covered, double *prescribed,
                                    ccx_int *amplitude)
{
    size_t i;

    *covered = 0;
    *prescribed = 0.0;
    *amplitude = -1;
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];

        if (constraint->node_index != node_index) {
            continue;
        }
        if ((constraint->dof_mask &
             (1U << (unsigned int)(dof - 1))) != 0) {
            *covered = 1;
            *prescribed = constraint->prescribed[dof - 1];
            *amplitude = constraint->amplitude_index[dof - 1];
        }
        return 1;
    }
    return 0;
}

/*
 * 解析稳态步内 *BOUNDARY 指定位移覆盖的正例：已有零约束覆盖、同值幂等、
 * 未约束自由度补零固定、节点集与自由度范围展开、零幅值、覆盖列表独立
 * 保存以及模型全局约束保持为零。
 */
void test_steady_boundary_parser_positive(void)
{
    static const char *const step_override =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "10.,20.\n"
        "*BOUNDARY\n"
        "1,1,1,0.5\n"
        "1,1,1,0.5\n"
        "*END STEP\n";
    static const char *const step_range =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "10.,20.\n"
        "*BOUNDARY\n"
        "NALL,1,2,0.25\n"
        "*END STEP\n";
    static const char *const base_open =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM1\n2,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM2\n3,2\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM1\n1.\n"
        "*MASS,ELSET=EM2\n2.\n"
        "*BOUNDARY\n2,2,3\n";
    static const char *const step_unconstrained =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "10.,20.\n"
        "*BOUNDARY\n"
        "1,1,1,0.4\n"
        "*END STEP\n";
    static const char *const step_zero =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n"
        "10.,20.\n"
        "*BOUNDARY\n"
        "1,1,1,0.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int covered;
    double prescribed;
    ccx_int amplitude;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_boundary_base,
                     steady_boundary_freq, step_override) <
                (int)sizeof(text),
            "构造稳态步覆盖已有零约束输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_override.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 2 && spec.has_steady_state == 1 &&
              spec.previous_frequency_storage == 1,
          "第二分析步应识别为稳态频响且前步为频率存储");
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].node_index == 0 &&
              spec.steady_boundary_overrides[0].dof == 1 &&
              fabs(spec.steady_boundary_overrides[0].value - 0.5) < 1.0e-12,
          "同值重复 *BOUNDARY 应幂等并保存一条稳态指定位移覆盖");
    CHECK(ccx_model_has_nonzero_constraint(&model) == 0,
          "稳态覆盖不应修改模型全局约束为非零值");
    CHECK(find_boundary_constraint(&model, 0, 1, &covered, &prescribed,
                                   &amplitude) &&
              covered && prescribed == 0.0 && amplitude == -1,
          "模型全局约束在频率步仍应为零固定且无振幅");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_boundary_base,
                     steady_boundary_freq, step_range) < (int)sizeof(text),
            "构造稳态节点集与自由度范围输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_range.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 4,
          "节点集两个节点与自由度范围 1..2 应展开为四条覆盖");
    {
        int count_node1 = 0;
        int count_node2 = 0;
        ccx_int i;

        for (i = 0; i < spec.steady_boundary_override_count; ++i) {
            const CcxSteadyBoundaryOverride *entry =
                &spec.steady_boundary_overrides[i];

            if (entry->node_index == 0 && entry->dof == 1) {
                ++count_node1;
            }
            if (entry->node_index == 0 && entry->dof == 2) {
                ++count_node1;
            }
            if (entry->node_index == 1 && entry->dof == 1) {
                ++count_node2;
            }
            if (entry->node_index == 1 && entry->dof == 2) {
                ++count_node2;
            }
            CHECK(fabs(entry->value - 0.25) < 1.0e-12,
                  "节点集展开的每个自由度幅值应相同");
        }
        CHECK(count_node1 == 2 && count_node2 == 2,
              "节点集应展开到两个节点各自的自由度 1 和 2");
    }
    CHECK(ccx_model_has_nonzero_constraint(&model) == 0,
          "节点集覆盖后模型全局约束仍为零");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", base_open,
                     steady_boundary_freq, step_unconstrained) <
                (int)sizeof(text),
            "构造未约束自由度稳态指定位移输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_unconstrained.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].node_index == 0 &&
              spec.steady_boundary_overrides[0].dof == 1 &&
              fabs(spec.steady_boundary_overrides[0].value - 0.4) < 1.0e-12,
          "未约束自由度应在稳态步记录指定位移覆盖");
    CHECK(find_boundary_constraint(&model, 0, 1, &covered, &prescribed,
                                   &amplitude) &&
              covered && prescribed == 0.0 && amplitude == -1,
          "未约束自由度应在模型中补充零值固定约束");
    CHECK(ccx_model_has_nonzero_constraint(&model) == 0,
          "补充的固定约束数值应为零");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_boundary_base,
                     steady_boundary_freq, step_zero) < (int)sizeof(text),
            "构造稳态零幅值边界输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_zero.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].value == 0.0,
          "稳态步 *BOUNDARY 零数值应记为零幅值覆盖且不报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查分析请求稳态指定位移覆盖接口的追加、同值幂等、重复冲突、非法参数、
 * 清空与释放语义。
 */
void test_steady_boundary_spec_api(void)
{
    CcxAnalysisSpec spec;
    CcxError error;

    ccx_error_init(&error);
    ccx_analysis_spec_init(&spec);
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 2, 1, 0.5, &error) == CCX_OK,
          "追加稳态指定位移覆盖应成功");
    CHECK(spec.steady_boundary_override_count == 1 &&
              spec.steady_boundary_overrides[0].node_index == 2 &&
              spec.steady_boundary_overrides[0].dof == 1 &&
              spec.steady_boundary_overrides[0].value == 0.5,
          "覆盖记录应保存节点、自由度与幅值");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 2, 1, 0.5, &error) == CCX_OK &&
              spec.steady_boundary_override_count == 1,
          "同一自由度同值重复追加应幂等");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 2, 1, 0.75, &error) != CCX_OK &&
              strstr(error.message, "重复定义冲突") != NULL,
          "同一自由度冲突数值应明确报错");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, -1, 1, 0.5, &error) != CCX_OK,
          "负节点索引应报错");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 1, 0, 0.5, &error) != CCX_OK,
          "自由度 0 应报错");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 1, 7, 0.5, &error) != CCX_OK,
          "自由度 7 应报错");
    CHECK(ccx_analysis_spec_add_steady_boundary_override(
              &spec, 1, 2, NAN, &error) != CCX_OK,
          "非有限幅值应报错");
    ccx_analysis_spec_clear_steady_boundaries(&spec);
    CHECK(spec.steady_boundary_override_count == 0 &&
              spec.steady_boundary_overrides == NULL,
          "清空覆盖记录应复位数量并释放数组");
    ccx_analysis_spec_free(&spec);
}

/*
 * 检查稳态步内 *BOUNDARY 指定位移的错误边界：数值非有限/非数值、
 * 重复冲突、未知节点/集合、自由度范围、字段数、振幅选项、全局非零约束
 * 冲突、频率存储步不误用覆盖以及非稳态非零边界行为不变。
 */
void test_steady_boundary_parser_errors(void)
{
    static const char *const step_conflict =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,0.5\n1,1,1,1.0\n*END STEP\n";
    static const char *const step_conflict_range =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,2,0.5\n1,2,2,1.0\n*END STEP\n";
    static const char *const step_nan =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,nan\n*END STEP\n";
    static const char *const step_inf =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,inf\n*END STEP\n";
    static const char *const step_nonnumeric =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,abc\n*END STEP\n";
    static const char *const step_unknown_node =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n99,1,1,1.\n*END STEP\n";
    static const char *const step_unknown_set =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\nNOPE,1,1,1.\n*END STEP\n";
    static const char *const step_bad_dof =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,0,1,1.\n*END STEP\n";
    static const char *const step_bad_range =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,4,3,1.\n*END STEP\n";
    static const char *const step_too_many =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,1.,2.\n*END STEP\n";
    static const char *const step_amplitude =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY,AMPLITUDE=AMP\n1,1,1,1.\n*END STEP\n";
    static const char *const step_amplitude_unknown =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY,AMPLITUDE=MISSING\n1,1,1,1.\n*END STEP\n";
    static const char *const amplitude_def =
        "*AMPLITUDE,NAME=AMP\n0.,0.,1.,0.\n";
    static const char *const global_nonzero_before =
        "*BOUNDARY\n1,1,1,0.5\n";
    static const char *const step_global_conflict =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*BOUNDARY\n1,1,1,1.\n*END STEP\n";
    static const char *const step_step1_nonzero =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*BOUNDARY\n1,1,1,0.5\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    static const char *const step_static_nonzero =
        "*BOUNDARY\n2,2,3\n"
        "*STEP\n*STATIC\n1.,1.\n"
        "*BOUNDARY\n1,1,1,0.25\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int covered;
    double prescribed;
    ccx_int amplitude;
    int status;
    int i;
    struct {
        const char *name;
        const char *step;
        const char *needle;
    } cases[] = {
        {"steady_bdy_conflict.inp", step_conflict, "重复定义冲突"},
        {"steady_bdy_conflict_range.inp", step_conflict_range,
         "重复定义冲突"},
        {"steady_bdy_nan.inp", step_nan, "数值无效"},
        {"steady_bdy_inf.inp", step_inf, "数值无效"},
        {"steady_bdy_nonnumeric.inp", step_nonnumeric, "数值无效"},
        {"steady_bdy_unknown_node.inp", step_unknown_node, "不存在的节点"},
        {"steady_bdy_unknown_set.inp", step_unknown_set, "不存在的节点集合"},
        {"steady_bdy_bad_dof.inp", step_bad_dof, "自由度范围"},
        {"steady_bdy_bad_range.inp", step_bad_range, "自由度范围"},
        {"steady_bdy_too_many.inp", step_too_many, "数据行需要"}
    };

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_boundary_base,
                         steady_boundary_freq, cases[i].step) <
                    (int)sizeof(text),
                "构造稳态指定位移错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }


    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", steady_boundary_base,
                     amplitude_def, steady_boundary_freq, step_amplitude) <
                (int)sizeof(text),
            "构造稳态振幅边界输入失败");
    expect_parse_failure("steady_bdy_amplitude.inp", text, "不支持振幅");
    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", steady_boundary_base,
                     amplitude_def, steady_boundary_freq,
                     step_amplitude_unknown) < (int)sizeof(text),
            "构造稳态未知振幅边界输入失败");
    expect_parse_failure("steady_bdy_amplitude_unknown.inp", text,
                         "不支持振幅");

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s",
                     steady_boundary_open_base, global_nonzero_before,
                     steady_boundary_freq, step_global_conflict) <
                (int)sizeof(text),
            "构造全局非零约束冲突输入失败");
    expect_parse_failure("steady_bdy_global_conflict.inp", text,
                         "模型全局非零指定位移");

    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_boundary_open_base,
                     step_step1_nonzero) < (int)sizeof(text),
            "构造频率存储步非零边界输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_step1_nonzero.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 0,
          "频率存储分析步内 *BOUNDARY 不应记录稳态覆盖");
    CHECK(ccx_model_has_nonzero_constraint(&model) == 1 &&
              find_boundary_constraint(&model, 0, 1, &covered, &prescribed,
                                       &amplitude) &&
              covered && fabs(prescribed - 0.5) < 1.0e-12,
          "频率存储步内非零 *BOUNDARY 仍按全局非零约束保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_boundary_open_base,
                     step_static_nonzero) < (int)sizeof(text),
            "构造静力步非零边界回归输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_bdy_static_nonzero.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.steady_boundary_override_count == 0 &&
              ccx_model_has_nonzero_constraint(&model) == 1 &&
              find_boundary_constraint(&model, 0, 1, &covered, &prescribed,
                                       &amplitude) &&
              covered && fabs(prescribed - 0.25) < 1.0e-12,
          "静力步内非零指定位移应保持原有全局非零约束行为");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
