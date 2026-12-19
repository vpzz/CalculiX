#include "test_core_common.h"

/*
 * 稳态频响 *EL FILE,PHS 解析测试使用的基础模型：两节点桁架与边界。
 */
static const char *const steady_phs_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 稳态频响步前的频率存储步文本。
 */
static const char *const steady_phs_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查稳态频响 *EL FILE,PHS 的解析正例：大小写不敏感、与 S/E/NOE 组合、
 * 仅 PHS、与 *NODE FILE、*NODE PRINT、*EL PRINT 共存以及缺省输出频率。
 */
void test_steady_phs_parser_positive(void)
{
    static const char *const combined_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE FILE,OUTPUT=3D\n"
        "U,ROT,RF,PU\n"
        "*EL FILE,OUTPUT=3D\n"
        "S,E,NOE,phs\n"
        "*NODE PRINT,NSET=NALL\n"
        "U,ROT,RF\n"
        "*EL PRINT,ELSET=EALL\n"
        "S,E\n"
        "*END STEP\n";
    static const char *const only_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\n"
        "PHS\n"
        "*END STEP\n";
    static const char *const mixed_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\n"
        "E,PhS\n"
        "*END STEP\n";
    static const char *const noe_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\n"
        "NOE,PHS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     steady_phs_freq, combined_step) < (int)sizeof(text),
            "构造稳态 PHS 解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_combined.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_phs && spec.el_file_s && spec.el_file_e &&
              spec.el_file_noe,
          "稳态 *EL FILE 应同时接受 PHS 与 S、E、NOE");
    CHECK(spec.el_file_frequency == 1,
          "稳态 *EL FILE,PHS 缺省输出频率应保持为 1");
    CHECK(spec.node_file_u && spec.node_file_rot && spec.node_file_rf &&
              spec.node_file_pu,
          "稳态 PHS 请求不应影响 *NODE FILE 分量解析");
    CHECK(spec.node_print_u && spec.node_print_rot && spec.node_print_rf &&
              spec.el_print_s && spec.el_print_e &&
              spec.steady_node_print_count == 1,
          "稳态 PHS 请求应与 *NODE PRINT 和 *EL PRINT 共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     steady_phs_freq, only_step) < (int)sizeof(text),
            "构造仅 PHS 解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_only.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_phs && !spec.el_file_s && !spec.el_file_e &&
              !spec.el_file_noe && !spec.el_file_peeq,
          "仅 PHS 的稳态 *EL FILE 应被接受且不设置 S/E/NOE/PEEQ");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     steady_phs_freq, mixed_step) < (int)sizeof(text),
            "构造大小写混合 PHS 解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_case.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_phs && spec.el_file_e && !spec.el_file_s,
          "PHS 大小写应不敏感并与 E 组合解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     steady_phs_freq, noe_step) < (int)sizeof(text),
            "构造 NOE 与 PHS 组合解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_noe.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_phs && spec.el_file_noe && !spec.el_file_s &&
              !spec.el_file_e,
          "NOE 与 PHS 组合应被接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EL FILE,PHS 的解析错误边界：非稳态分析步、模态动力步、*EL PRINT、
 * 空块、仅 NOE 的完整性校验、未知分量、FREQUENCY 选项、非 3D 输出与重复定义。
 */
void test_steady_phs_parser_errors(void)
{
    static const char *const static_phs =
        "*STEP\n*STATIC\n1.,1.\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const dynamic_phs =
        "*STEP\n*DYNAMIC\n0.1,1.\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const frequency_phs =
        "*STEP\n*FREQUENCY\n1\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const buckle_phs =
        "*STEP\n*BUCKLE\n1\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const modal_dynamic_phs =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC\n0.1,1.\n*EL FILE\nPHS\n*END STEP\n";
    static const char *const el_print_phs =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL PRINT\nPHS\n*END STEP\n";
    static const char *const el_empty =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\n*END STEP\n";
    static const char *const el_noe_only =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nNOE\n*END STEP\n";
    static const char *const el_unknown =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nPHS,BOGUS\n*END STEP\n";
    static const char *const el_steady_freq =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,FREQUENCY=-1\nPHS\n*END STEP\n";
    static const char *const el_output =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,OUTPUT=2D\nPHS\n*END STEP\n";
    static const char *const el_duplicate =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nPHS\n*EL FILE\nS\n*END STEP\n";
    static const char *const el_nset =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,NSET=NALL\nPHS\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;
    struct {
        const char *name;
        const char *step;
        const char *needle;
    } cases[] = {
        {"steady_phs_static.inp", static_phs, "PHS"},
        {"steady_phs_dynamic.inp", dynamic_phs, "PHS"},
        {"steady_phs_frequency.inp", frequency_phs, "PHS"},
        {"steady_phs_buckle.inp", buckle_phs, "PHS"},
        {"steady_phs_modal_dynamic.inp", modal_dynamic_phs, "PHS"},
        {"steady_phs_el_print.inp", el_print_phs, "PHS"},
        {"steady_phs_el_noe_only.inp", el_noe_only, "输出项"},
        {"steady_phs_el_unknown.inp", el_unknown, "BOGUS"},
        {"steady_phs_el_frequency.inp", el_steady_freq, "FREQUENCY"},
        {"steady_phs_el_output.inp", el_output, "OUTPUT=3D"},
        {"steady_phs_el_duplicate.inp", el_duplicate, "重复定义"},
        {"steady_phs_el_nset.inp", el_nset, "选项"}
    };

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_phs_base,
                         cases[i].step) < (int)sizeof(text),
                "构造稳态 PHS 解析错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_phs_base,
                     el_empty) < (int)sizeof(text),
            "构造稳态空 EL FILE 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_el_empty.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_phs && !spec.el_file_s && !spec.el_file_e &&
              !spec.el_file_ener,
          "稳态空 *EL FILE 应作为无分量文件请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 PHS 在第二分析步/频率存储步过渡时的输出请求复位，以及非稳态
 * 分析请求通过模型校验时的明确拒绝和稳态请求的放行。
 */
void test_steady_phs_reset_and_validation(void)
{
    static const char *const first_freq_step =
        "*STEP\n"
        "*FREQUENCY,STORAGE=YES\n"
        "1\n"
        "*NODE FILE\nU\n"
        "*EL FILE\nS,E\n"
        "*END STEP\n";
    static const char *const second_phs_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nPHS\n"
        "*END STEP\n";
    static const char *const second_s_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nS\n"
        "*END STEP\n";
    static const char *const static_preload =
        "*STEP\n*STATIC\n1.,1.\n*EL FILE\nS\n*END STEP\n";
    static const char *const modal_step =
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const plain_static =
        "*STEP\n*STATIC\n1.,1.\n*END STEP\n";
    static const char *const plain_steady =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     first_freq_step, second_phs_step) < (int)sizeof(text),
            "构造 PHS 第二分析步复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_second.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_phs && !spec.el_file_s && !spec.el_file_e &&
              !spec.node_file_u && spec.el_file_frequency == 1,
          "第二分析步应清空第一步文件分量并仅保留本步 PHS");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     first_freq_step, second_s_step) < (int)sizeof(text),
            "构造无 PHS 第二分析步复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_second_s.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_phs && spec.el_file_s && !spec.el_file_e,
          "第二分析步未请求 PHS 时标志应为零");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_phs_base,
                     static_preload, modal_step) < (int)sizeof(text),
            "构造预载后模态步复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_preload_reset.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_s && !spec.el_file_phs && !spec.el_file_e,
          "预载静力步后的第二分析步应清空文件输出请求且不保留 PHS");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_phs_base,
                     plain_static) < (int)sizeof(text),
            "构造非稳态 PHS 模型校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_validate_static.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    spec.el_file_phs = 1;
    status = ccx_analysis_validate_model(&model, &spec, &error);
    CHECK(status != CCX_OK && strstr(error.message, "PHS") != NULL,
          "模型校验应明确拒绝非稳态 *EL FILE PHS 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_phs_base,
                     plain_steady) < (int)sizeof(text),
            "构造稳态 PHS 模型校验输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_phs_validate_steady.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    spec.el_file_phs = 1;
    status = ccx_analysis_validate_model(&model, &spec, &error);
    CHECK(status == CCX_OK,
          "模型校验应放行稳态 *STEADY STATE DYNAMICS 的 PHS 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
