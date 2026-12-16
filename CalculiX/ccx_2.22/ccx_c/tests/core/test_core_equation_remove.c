#include "test_core_common.h"

/* 两弹簧-质量模型：节点 1 固定，节点 2/3 仅保留 y 平移；含一个依赖方程。 */
static const char *const eqr_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n"
    "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n*ELEMENT,TYPE=SPRINGA,"
    "ELSET=ES2\n2,1,3\n*ELEMENT,TYPE=MASS,ELSET=M1\n3,2\n"
    "*ELEMENT,TYPE=MASS,ELSET=M2\n4,3\n*SPRING,ELSET=ES1\n100.\n"
    "*SPRING,ELSET=ES2\n400.\n*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
    "*EQUATION\n2\n3,2,1.,2,2,-1.\n"
    "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n";
static const char *const eqr_preload =
    "*STEP\n*STATIC\n*CLOAD\n3,2,100.\n*END STEP\n";
static const char *const eqr_two_equation =
    "*EQUATION\n2\n2,2,1.,1,2,-1.\n";
static const char *const eqr_third_dof =
    "*EQUATION\n2\n3,3,1.,2,3,-1.\n";

/*
 * 在基础模型和静力预载后追加给定第二分析步文本并解析。
 * name：输入文件名；extra：基础模型后的额外模型卡片；step：第二分析步文本；
 * model、spec：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int decode_remove_case(const char *name, const char *extra,
                              const char *step, CcxModel *model,
                              CcxAnalysisSpec *spec, CcxError *error)
{
    char text[4096];
    int length = snprintf(text, sizeof(text), "%s%s%s%s", eqr_base, extra,
                          eqr_preload, step);
    if (length < 0 || (size_t)length >= sizeof(text)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "方程移除测试输入过长");
        return error->code;
    }
    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    return parse_text_case(name, text, model, spec, error);
}

/*
 * 断言给定第二分析步文本解析失败且错误信息包含指定文字并释放资源。
 * name：输入文件名；extra：额外模型卡片；step：第二分析步文本；
 * needle：错误信息关键字。
 */
static void expect_remove_failure(const char *name, const char *extra,
                                  const char *step, const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status = decode_remove_case(name, extra, step, &model, &spec, &error);

    CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
          "错误输入应被解析器按预期拒绝");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EQUATION,REMOVE/REMOVE ALL 正例：节点/集合/自由度范围、多行多块、
 * 大小写空白及紧凑拼写，以及第二分析步屈曲路径。
 */
void test_stage92_equation_remove_parser_positive(void)
{
    static const char *const all_spellings[] = {
        "*EQUATION,REMOVE ALL\n", "*EQUATION,removeall\n",
        "*EQUATION,Remove   All\n"
    };
    static const char *const nset_step =
        "*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\nTOPS,2\n*END STEP\n";
    static const char *const blocks_step =
        "*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,2\n"
        "*EQUATION,REMOVE\n2,2\n*END STEP\n";
    static const char *const range_step =
        "*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,2,3\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char name[64];
    size_t i;
    int status;

    status = decode_remove_case(
        "eqrem_node.inp", "",
        "*STEP\n*FREQUENCY\n2\n*EQUATION,REMOVE\n3,2\n*END STEP\n",
        &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload && spec.preload_equation_count == 1 &&
              spec.preload_equations != NULL &&
              spec.preload_equations[0].term_count == 2 &&
              spec.preload_equations[0].terms[0].node_index == 2 &&
              spec.preload_equations[0].terms[0].dof == 2 &&
              model.equation_count == 0,
          "按节点自由度 REMOVE 应删除方程并保留原始方程快照");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = decode_remove_case("eqrem_nset.inp", "*NSET,NSET=TOPS\n3\n",
                                nset_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 0 && spec.preload_equation_count == 1,
          "按节点集 REMOVE 应删除集合内依赖方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = decode_remove_case("eqrem_blocks.inp", eqr_two_equation,
                                blocks_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 0 && spec.preload_equation_count == 2,
          "多个 REMOVE 块应按顺序依次删除方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = decode_remove_case("eqrem_range.inp", eqr_third_dof,
                                range_step, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 0 && spec.preload_equation_count == 2,
          "自由度范围 REMOVE 应逐自由度删除匹配方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < sizeof(all_spellings) / sizeof(all_spellings[0]); ++i) {
        char step[256];

        snprintf(step, sizeof(step), "*STEP\n*FREQUENCY\n1\n%s*END STEP\n",
                 all_spellings[i]);
        snprintf(name, sizeof(name), "eqrem_all_%zu.inp", i);
        status = decode_remove_case(name, "", step, &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.equation_count == 0 && spec.preload_equation_count == 1,
              "REMOVE ALL 及拼写变体应清空全部方程并保留快照");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = decode_remove_case(
        "eqrem_buckle.inp", "",
        "*STEP\n*BUCKLE\n1\n*EQUATION,REMOVE ALL\n"
        "*CLOAD\n3,2,1.\n*END STEP\n", &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_buckle && model.equation_count == 0,
          "第二分析步屈曲路径应接受 REMOVE ALL");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EQUATION,REMOVE/REMOVE ALL 反例：位置、选项、数据格式、集合/节点/
 * 自由度错误、空块、REMOVE ALL 数据行及普通 *EQUATION 位置规则。
 */
void test_stage92_equation_remove_parser_errors(void)
{
    static const struct {
        const char *step;
        const char *needle;
    } data_cases[] = {
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\nNOPE,2\n*END STEP\n",
         "不存在的节点集合"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,x\n*END STEP\n",
         "自由度必须为整数"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,3,2\n*END STEP\n",
         "自由度范围"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3\n*END STEP\n",
         "数据行需要"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,3\n*END STEP\n",
         "未找到与节点 3 自由度 3 对应的多点约束方程"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n*END STEP\n",
         "缺少数据行"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE ALL\n3,2\n*END STEP\n",
         "不接受数据行"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE,REMOVEALL\n*END STEP\n",
         "重复的 REMOVE 选项"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE=ALL\n*END STEP\n",
         "不接受取值"},
        {"*STEP\n*FREQUENCY\n1\n*EQUATION,FOO\n*END STEP\n",
         "不支持选项"}
    };
    char text[4096];
    char name[64];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int set_index;
    size_t i;
    int status;

    snprintf(text, sizeof(text), "%s*EQUATION,REMOVE\n3,2\n", eqr_base);
    expect_parse_failure("eqrem_prestep.inp", text,
                         "仅允许位于线性静力预载步之后");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*EQUATION,REMOVE\n3,2\n*END STEP\n",
             eqr_base);
    expect_parse_failure("eqrem_first.inp", text,
                         "仅允许位于线性静力预载步之后");
    snprintf(text, sizeof(text), "%s%s*STEP\n*FREQUENCY\n1\n*END STEP\n"
             "*EQUATION,REMOVE ALL\n", eqr_base, eqr_preload);
    expect_parse_failure("eqrem_after.inp", text, "分析步结束后");
    snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
             "*END STEP\n*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
             "*EQUATION,REMOVE ALL\n*END STEP\n", eqr_base);
    expect_parse_failure("eqrem_storage.inp", text,
                         "仅允许位于线性静力预载步之后");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*EQUATION\n2\n3,2,1.,2,2,-1.\n*END STEP\n",
             eqr_base);
    expect_parse_failure("eqrem_normal_step.inp", text,
                         "*EQUATION 必须位于 *STEP 之前");
    for (i = 0; i < sizeof(data_cases) / sizeof(data_cases[0]); ++i) {
        snprintf(name, sizeof(name), "eqrem_bad_%zu.inp", i);
        expect_remove_failure(name, "", data_cases[i].step,
                              data_cases[i].needle);
    }

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = ccx_model_add_node_set(&model, "EMPTY", &set_index, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(text, sizeof(text), "%s%s*STEP\n*FREQUENCY\n1\n"
             "*EQUATION,REMOVE\nEMPTY,2\n*END STEP\n", eqr_base,
             eqr_preload);
    status = parse_text_case("eqrem_empty_nset.inp", text, &model, &spec,
                             &error);
    CHECK(status != CCX_OK && strstr(error.message, "节点集合为空") != NULL,
          "空节点集应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查方程移除模型接口、深拷贝快照、链式方程级联移除及移除后静力解析。
 */
void test_stage92_equation_remove_model_api(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n*ELEMENT,TYPE=SPRINGA,"
        "ELSET=ES2\n2,1,3\n"
        "*SPRING,ELSET=ES1\n100.\n*SPRING,ELSET=ES2\n400.\n"
        "*EQUATION\n2\n3,2,1.,2,2,-1.\n"
        "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n"
        "*STEP\n*STATIC\n*CLOAD\n3,2,100.\n*END STEP\n";
    static const char *const chain =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0,2,0\n4,0,3,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES1\n1,1,2\n*ELEMENT,TYPE=SPRINGA,"
        "ELSET=ES2\n2,1,3\n*ELEMENT,TYPE=SPRINGA,ELSET=ES3\n3,1,4\n"
        "*ELEMENT,TYPE=MASS,ELSET=M1\n4,2\n*ELEMENT,TYPE=MASS,ELSET=M2\n"
        "5,3\n*ELEMENT,TYPE=MASS,ELSET=M3\n6,4\n"
        "*SPRING,ELSET=ES1\n100.\n*SPRING,ELSET=ES2\n400.\n"
        "*SPRING,ELSET=ES3\n900.\n*MASS,ELSET=M1\n1.\n*MASS,ELSET=M2\n1.\n"
        "*MASS,ELSET=M3\n1.\n"
        "*EQUATION\n2\n3,2,1.,2,2,-1.\n"
        "*EQUATION\n2\n4,2,1.,3,2,-1.\n"
        "*BOUNDARY\n1,1,6\n2,1,1\n2,3,3\n3,1,1\n3,3,3\n4,1,1\n4,3,3\n"
        "*STEP\n*STATIC\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*EQUATION,REMOVE\n3,2\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxAnalysisSpec static_spec;
    CcxStaticResult result;
    CcxError error;
    CcxMpcEquation *snapshot = NULL;
    ccx_int snapshot_count = 0;
    ccx_int node3;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("eqrem_api_static.inp", base, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_copy_equations(&model, &snapshot, &snapshot_count,
                                      &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(snapshot_count == 1 && snapshot != NULL &&
              snapshot[0].term_count == 2 &&
              snapshot[0].terms[0].node_index == 2,
          "模型方程快照应深拷贝方程项");
    ccx_model_remove_all_equations(&model);
    CHECK(model.equation_count == 0 && snapshot_count == 1 &&
              snapshot[0].terms[0].dof == 2,
          "清空模型方程不应破坏独立快照");
    ccx_model_free_equation_snapshot(snapshot, snapshot_count);
    ccx_static_result_init(&result);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(result.displacements[4]) < 1.0e-12 &&
              fabs(result.displacements[7] - 0.25) < 1.0e-12 &&
              fabs(result.reactions[1] + 100.0) < 1.0e-10,
          "REMOVE ALL 后静力响应应等于无方程解析解");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("eqrem_api_single.inp", base, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    node3 = ccx_model_find_node(&model, 3);
    status = ccx_model_remove_equation_dof(&model, node3, 2, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 0, "按节点自由度移除应压缩方程数组");
    status = ccx_model_remove_equation_dof(&model, node3, 2, &error);
    CHECK(status != CCX_OK && strstr(error.message, "未找到") != NULL,
          "重复移除不存在的方程应明确报错");
    ccx_static_result_init(&result);
    status = ccx_analyze_static(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(result.displacements[4]) < 1.0e-12 &&
              fabs(result.displacements[7] - 0.25) < 1.0e-12,
          "按节点自由度移除后依赖自由度应恢复独立");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s", chain);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("eqrem_chain.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 1 &&
              model.equations[0].terms[0].node_index == 3 &&
              model.equations[0].terms[1].node_index == 2 &&
              spec.preload_equation_count == 2,
          "链式方程移除中间依赖方程后应保留级联方程与原快照");
    node3 = ccx_model_find_node(&model, 3);
    status = ccx_model_add_load(&model, node3, 2, 100.0, &error);
    REQUIRE(status == CCX_OK, error.message);
    ccx_analysis_spec_init(&static_spec);
    static_spec.has_static = 1;
    ccx_static_result_init(&result);
    status = ccx_analyze_static(&model, &static_spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(result.displacements[4]) < 1.0e-12 &&
              fabs(result.displacements[7] - 100.0 / 1300.0) < 1.0e-12 &&
              fabs(result.displacements[10] - 100.0 / 1300.0) < 1.0e-12,
          "中间依赖自由度应恢复独立而末端方程继续生效");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&static_spec);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
