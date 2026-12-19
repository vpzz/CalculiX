#include "test_core_common.h"

/* 阶段158：显式动力 MASSLESS 接触解析、校验与 NODE FILE NSET 测试。 */
#define S158_TWO_CUBES                                                        \
    "*NODE,NSET=NALL\n"                                                        \
    "1,1,1,0\n2,1,0,0\n3,1,0,1\n4,1,1,1\n"                                    \
    "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"                                    \
    "9,0.75,0.75,1\n10,0.75,0.25,1\n11,0.75,0.25,1.5\n12,0.75,0.75,1.5\n"    \
    "13,0.25,0.75,1\n14,0.25,0.25,1\n15,0.25,0.25,1.5\n16,0.25,0.75,1.5\n"    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "2,9,10,11,12,13,14,15,16\n"                                              \
    "*SURFACE,NAME=SSL\n2,S3\n*SURFACE,NAME=SMAST\n1,S5\n"
#define S158_MATERIAL                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.\n*DENSITY\n7.8E-9\n"             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S158_CONTACT                                                          \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=MASSLESS\nSSL,SMAST\n"               \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n"
#define S158_FIX                                                              \
    "*BOUNDARY\n1,1,3\n2,1,3\n5,1,3\n6,1,3\n"
#define S158_STEP_LINE                                                        \
    "*STEP,INC=200\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7,,2.5E-8\n"

/*
 * 解析带 MASSLESS 接触与 NODE FILE NSET 的显式线性输入并检查解析结果。
 * 输入：测试文件；error：错误对象。
 * 返回值：成功返回解析后的模型状态通过断言记录，无返回值。
 */
void test_stage158_massless_parser_positive(void)
{
    static const char *const text =
        S158_TWO_CUBES S158_CONTACT "*FRICTION\n0.2\n" S158_MATERIAL
        "*AMPLITUDE,NAME=A1\n0.,0.,2.5E-7,1.\n"
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n"
        "1.E-8,2.5E-7,,2.5E-8\n"
        "*DLOAD\n2,P5,100.\n*CLOAD,AMPLITUDE=A1\n11,1,1.\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=1\nU\n"
        "*EL FILE,NSET=N1\nENER\n"
        "*NODE FILE,NSET=N1,FREQUENCY=1\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage158_pos.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.contact_pair_count == 1 &&
              model.contact_pairs[0].type == 3,
          "TYPE=MASSLESS 应解析为接触对类型 3");
    CHECK(spec.dynamic_explicit && !spec.nlgeom &&
              fabs(spec.dynamic_min_increment) < 1.0e-30 &&
              fabs(spec.dynamic_max_increment - 2.5e-8) < 1.0e-20,
          "显式时间行第三字段空缺应按 0 保留且第四字段为最大增量");
    CHECK(spec.node_print_u && spec.el_file_ener &&
              spec.node_file_u &&
              strcmp(spec.node_file_nset, "N1") == 0 &&
              spec.node_file_frequency == 1,
          "*NODE FILE,NSET/FREQUENCY 与 NODE PRINT/EL FILE 请求应保留");
    CHECK(model.interactions[0].behavior_hard &&
              model.interactions[0].friction_defined &&
              fabs(model.interactions[0].friction_coefficient - 0.2) <
                  1.0e-12,
          "HARD 行为与摩擦系数应解析保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage158_nl.inp",
                             S158_TWO_CUBES S158_CONTACT S158_MATERIAL S158_FIX
                             "*STEP,INC=100,NLGEOM\n*DYNAMIC,EXPLICIT\n"
                             "1.E-8,2.5E-7,,2.5E-8\n*END STEP\n",
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.nlgeom && spec.dynamic_explicit &&
              model.contact_pairs[0].type == 3,
          "显式 NLGEOM 质量less 接触应解析成功");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 解析并尝试运行质量less接触错误组合，断言错误消息包含指定片段。
 * 输入：name 文件名；text 输入文本；needle 错误片段；description 说明。
 */
static void s158_expect_failure(const char *name, const char *text,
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

/*
 * 检查质量less接触的隐式步、其他接触类型、非 HARD、阻尼、密度与集合错误。
 */
void test_stage158_massless_errors(void)
{
    static const char *const implicit =
        S158_TWO_CUBES S158_CONTACT S158_MATERIAL S158_FIX
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    static const char *const node_to_surface =
        S158_TWO_CUBES
        "*CONTACT PAIR,INTERACTION=SI1\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n"
        S158_MATERIAL S158_FIX
        "*STEP\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n*END STEP\n";
    static const char *const linear_law =
        S158_TWO_CUBES
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=MASSLESS\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E5\n"
        S158_MATERIAL S158_FIX "*STEP\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n*END STEP\n";
    static const char *const damped =
        S158_TWO_CUBES "*DAMPING,ALPHA=1.\n" S158_CONTACT S158_MATERIAL
        S158_FIX
        "*STEP\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n*END STEP\n";
    static const char *const no_density =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*DYNAMIC,EXPLICIT\n1.E-8,1.E-7\n*END STEP\n";
    static const char *const bad_node_file =
        S158_TWO_CUBES S158_CONTACT S158_MATERIAL S158_FIX
        "*STEP\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n"
        "*NODE FILE,NSET=NOPE\nU\n*END STEP\n";

    s158_expect_failure("stage158_implicit.inp", implicit,
                        "仅支持 *DYNAMIC,EXPLICIT",
                        "隐式动力中的 MASSLESS 接触应明确拒绝");
    s158_expect_failure("stage158_n2s.inp", node_to_surface,
                        "LINEAR",
                        "显式动力节点面罚接触应要求 LINEAR 压力-过闭关系");
    s158_expect_failure("stage158_linear.inp", linear_law,
                        "PRESSURE-OVERCLOSURE=HARD",
                        "质量less 接触非 HARD 行为应明确拒绝");
    s158_expect_failure("stage158_damped.inp", damped, "Rayleigh 阻尼",
                        "质量less 接触 Rayleigh 阻尼应明确拒绝");
    s158_expect_failure("stage158_nodensity.inp", no_density, "DENSITY",
                        "显式动力缺失密度应明确报错");
    s158_expect_failure("stage158_badnfile.inp", bad_node_file,
                        "不存在的节点集合",
                        "*NODE FILE,NSET 引用不存在集合应报错");
}

/*
 * 检查质量less 接触固定自由度冲突与 NODE FILE NSET 写出过滤。
 */
void test_stage158_massless_fixed_and_output(void)
{
    static const char *const fixed_slave =
        S158_TWO_CUBES S158_CONTACT S158_MATERIAL
        "*BOUNDARY\n1,1,3\n2,1,3\n5,1,3\n6,1,3\n9,3,3\n"
        "*STEP,INC=10\n*DYNAMIC,EXPLICIT\n1.E-8,2.5E-7\n*END STEP\n";
    static const char *const valid =
        S158_TWO_CUBES S158_CONTACT S158_MATERIAL S158_FIX
        "*NSET,NSET=N1\n11\n"
        "*STEP,INC=5\n*DYNAMIC,EXPLICIT\n1.E-8,1.0E-7,,2.5E-8\n"
        "*DLOAD\n2,P5,100.\n"
        "*NODE FILE,NSET=N1,FREQUENCY=1\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    s158_expect_failure("stage158_fixedslave.inp", fixed_slave,
                        "固定或约束自由度",
                        "质量less 接触从节点固定自由度应明确拒绝");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("stage158_out.inp", valid, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(result.dynamic_output_count == 4 &&
              result.dynamic_increment_count == 4 &&
              result.is_explicit && result.is_dynamic,
          "质量less 接触显式步应按 FREQUENCY=1 输出 4 个快照");
    CHECK(result.dynamic_displacements != NULL &&
              fabs(result.dynamic_displacements[10 * 6 + 2]) > 1.0e-6,
          "质量less 接触 NODE FILE 过滤算例应产生非零节点 11 位移");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
