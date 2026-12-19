#include "test_core_common.h"

/*
 * 稳态频响文件输出解析测试使用的基础模型：两节点桁架与频率存储步。
 */
static const char *const steady_file_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 稳态频响步前的频率存储步文本。
 */
static const char *const steady_file_freq =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 检查稳态频响步 *NODE FILE 的 U/ROT/RF/PU 与 *EL FILE 的 E/S/NOE
 * 解析正例、默认输出频率、与 *NODE PRINT 和 *EL PRINT 共存以及分步复位。
 */
void test_steady_file_parser_positive(void)
{
    static const char *const steady_step =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE FILE,OUTPUT=3D\n"
        "U,ROT,RF,PU\n"
        "*EL FILE,OUTPUT=3D\n"
        "E,S,NOE\n"
        "*NODE PRINT,NSET=NALL\n"
        "U,ROT,RF\n"
        "*EL PRINT,ELSET=EALL\n"
        "S,E\n"
        "*END STEP\n";
    static const char *const first_step_files =
        "*STEP\n"
        "*FREQUENCY,STORAGE=YES\n1\n"
        "*NODE FILE,FREQUENCY=4\nU\n"
        "*EL FILE,FREQUENCY=5\nS\n"
        "*END STEP\n";
    static const char *const second_step_files =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nPU\n"
        "*EL FILE\nE\n"
        "*END STEP\n";
    static const char *const filtered_steady =
        "*STEP\n"
        "*STEADY STATE DYNAMICS\n10.,20.\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE FILE,nset=nAll,frequency=2\n"
        "U,PU\n"
        "*EL FILE,ELSET=EALL,FREQUENCY=3\n"
        "E,S,PHS\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_file_base,
                     steady_file_freq, steady_step) < (int)sizeof(text),
            "构造稳态文件输出解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_file_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_file_u && spec.node_file_rot && spec.node_file_rf &&
              spec.node_file_pu,
          "稳态 *NODE FILE 应接受 U、ROT、RF、PU 分量");
    CHECK(!spec.node_file_nt && !spec.node_file_v &&
              spec.el_file_e && spec.el_file_s && spec.el_file_noe,
          "稳态 *EL FILE 应接受 E、S、NOE 且不设置 NT/V 分量");
    CHECK(spec.node_file_frequency == 1 && spec.el_file_frequency == 1,
          "稳态文件输出缺省频率应保持为 1");
    CHECK(spec.node_print_u && spec.node_print_rot && spec.node_print_rf &&
              spec.el_print_s && spec.el_print_e &&
              spec.steady_node_print_count == 1,
          "稳态 *NODE FILE/*EL FILE 应与 *NODE PRINT/*EL PRINT 共存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_file_base,
                     first_step_files, second_step_files) < (int)sizeof(text),
            "构造稳态文件输出复位输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_file_reset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.node_file_u && !spec.node_file_rot && !spec.node_file_rf &&
              !spec.node_file_nt && !spec.node_file_v &&
              spec.node_file_pu && spec.node_file_frequency == 1 &&
              spec.node_file_nset[0] == '\0',
          "第二分析步应清空第一分析步节点文件请求、过滤集合与频率并仅保留本步 PU");
    CHECK(!spec.el_file_s && !spec.el_file_noe && !spec.el_file_peeq &&
              spec.el_file_e && spec.el_file_frequency == 1 &&
              spec.el_file_elset[0] == '\0',
          "第二分析步应清空第一分析步单元文件请求、过滤集合与频率并仅保留本步 E");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s", steady_file_base,
                     steady_file_freq, filtered_steady) < (int)sizeof(text),
            "构造稳态文件输出过滤解析正例失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_file_filters.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(strcmp(spec.node_file_nset, "nAll") == 0 &&
              spec.node_file_frequency == 2,
          "稳态 *NODE FILE 应保存 NSET 名与 FREQUENCY 间隔（大小写不敏感）");
    CHECK(strcmp(spec.el_file_elset, "EALL") == 0 &&
              spec.el_file_frequency == 3,
          "稳态 *EL FILE 应保存 ELSET 名与 FREQUENCY 间隔");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查稳态频响文件输出相关解析错误边界：非稳态 PU、稳态未支持分量、
 * 空块、未知分量、FREQUENCY 选项、非 3D 输出和重复定义。
 */
void test_steady_file_parser_errors(void)
{
    static const char *const static_pu =
        "*STEP\n*STATIC\n*NODE FILE\nPU\n*END STEP\n";
    static const char *const dynamic_pu =
        "*STEP\n*DYNAMIC\n0.1,1.\n*NODE FILE\nPU\n*END STEP\n";
    static const char *const frequency_pu =
        "*STEP\n*FREQUENCY\n1\n*NODE FILE\nPU\n*END STEP\n";
    static const char *const steady_nt =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nNT\n*END STEP\n";
    static const char *const steady_v =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nV\n*END STEP\n";
    static const char *const steady_node_empty =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\n*END STEP\n";
    static const char *const steady_node_unknown =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nBOGUS\n*END STEP\n";
    static const char *const steady_node_bad_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE,FREQUENCY=-1\nU\n*END STEP\n";
    static const char *const steady_node_unknown_nset =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE,NSET=NO_SUCH\nU\n*END STEP\n";
    static const char *const steady_node_output =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE,OUTPUT=2D\nU\n*END STEP\n";
    static const char *const steady_node_duplicate =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*NODE FILE\nU\n*NODE FILE\nPU\n*END STEP\n";
    static const char *const steady_pee =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nPEEQ\n*END STEP\n";
    static const char *const steady_ener =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nENER\n*END STEP\n";
    static const char *const steady_cent =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nCENT\n*END STEP\n";
    static const char *const steady_el_empty =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\n*END STEP\n";
    static const char *const steady_sdv =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE\nSDV\n*END STEP\n";
    static const char *const steady_el_bad_frequency =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,FREQUENCY=abc\nS\n*END STEP\n";
    static const char *const steady_el_unknown_elset =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,ELSET=NO_SUCH\nS\n*END STEP\n";
    static const char *const steady_harmonic_no =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS,HARMONIC=NO\n"
        "0.5,1.,5,1.,10,0.,1.\n"
        "*NODE FILE,NSET=NALL\nU\n*END STEP\n";
    static const char *const steady_el_output =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,20.\n"
        "*EL FILE,OUTPUT=2D\nE\n*END STEP\n";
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
        {"steady_file_static_pu.inp", static_pu, "PU"},
        {"steady_file_dynamic_pu.inp", dynamic_pu, "PU"},
        {"steady_file_frequency_pu.inp", frequency_pu, "PU"},
        {"steady_file_nt.inp", steady_nt, "NT"},
        {"steady_file_v.inp", steady_v, "V"},
        {"steady_file_node_empty.inp", steady_node_empty, "数据行"},
        {"steady_file_node_unknown.inp", steady_node_unknown, "BOGUS"},
        {"steady_file_node_bad_frequency.inp", steady_node_bad_frequency,
         "FREQUENCY"},
        {"steady_file_node_unknown_nset.inp", steady_node_unknown_nset,
         "NO_SUCH"},
        {"steady_file_node_output.inp", steady_node_output, "OUTPUT=3D"},
        {"steady_file_node_duplicate.inp", steady_node_duplicate,
         "重复定义"},
        {"steady_file_peeq.inp", steady_pee, "PEEQ"},
        {"steady_file_ener.inp", steady_ener, "ENER"},
        {"steady_file_cent.inp", steady_cent, "CENT"},
        {"steady_file_sdv.inp", steady_sdv, "SDV"},
        {"steady_file_el_bad_frequency.inp", steady_el_bad_frequency,
         "FREQUENCY"},
        {"steady_file_el_unknown_elset.inp", steady_el_unknown_elset,
         "NO_SUCH"},
        {"steady_file_harmonic_no.inp", steady_harmonic_no, "HARMONIC=NO"},
        {"steady_file_el_output.inp", steady_el_output, "OUTPUT=3D"}
    };

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_file_base,
                         cases[i].step) < (int)sizeof(text),
                "构造稳态文件输出解析错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
    REQUIRE(snprintf(text, sizeof(text), "%s%s", steady_file_base,
                     steady_el_empty) < (int)sizeof(text),
            "构造稳态空 EL FILE 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("steady_file_el_empty.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(!spec.el_file_s && !spec.el_file_e && !spec.el_file_phs &&
              !spec.el_file_ener,
          "稳态空 *EL FILE 应作为无分量文件请求接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
