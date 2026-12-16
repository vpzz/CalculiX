#include "test_core_common.h"

/*
 * 单自由度弹簧-质量基础模型：节点 1 的平动自由度 1 由 SPRING1 接地，
 * 并附带 MASS 点质量；用于稳态频响载荷工况解析测试。
 */
static const char *const load_case_sdof_base =
    "*NODE,NSET=NALL\n1,0,0,0\n"
    "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
    "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
    "*SPRING,ELSET=ES\n1\n1000.\n"
    "*MASS,ELSET=EM\n1.\n"
    "*BOUNDARY\n1,2,3\n";

/*
 * 单自由度模型的频率存储分析步文本。
 */
static const char *const load_case_freq_step =
    "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";

/*
 * 带实体 C3D8、密度和顶面表面的基础模型文本，用于 *DLOAD 和 *DSLOAD
 * 载荷工况解析测试。
 */
static const char *const load_case_solid_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
    "*SURFACE,NAME=TOP\n1,S2\n";

/*
 * 带壳 S4、密度和面 S1 的基础模型文本，用于壳压力载荷工况解析测试。
 */
static const char *const load_case_shell_base =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
    "*SURFACE,NAME=SS\n1,S1\n";

/*
 * 带梁 B31 的基础模型文本，用于梁分布载荷工况解析测试。
 */
static const char *const load_case_beam_base =
    "*NODE\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
    "0.1,0.1\n0.,1.,0.\n";

/*
 * 检查 *CLOAD 的 LOAD CASE 正例解析、模型记录保存、默认实部、
 * 无空格/大小写兼容、节点集合展开、振幅组合、重复相同值以及模型接口。
 */
void test_load_case_cload_parser(void)
{
    static const char *const pre =
        "*AMPLITUDE,NAME=A1\n0.,1.,10.,2.\n"
        "*NSET,NSET=LOADN\n1\n";
    static const char *const step =
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*CLOAD\n1,1,1.\n"
        "*CLOAD,LOAD CASE=1\n1,1,2.\n"
        "*CLOAD,LOAD CASE=2\n1,1,3.\n"
        "*CLOAD,AMPLITUDE=A1,LOAD CASE=2\n1,1,4.\n"
        "*CLOAD,LOADCASE=2,AMPLITUDE=A1\n1,1,5.\n"
        "*CLOAD,LOAD CASE=2,LOADCASE=2\n1,1,6.\n"
        "*CLOAD,load case = 2\n1,1,7.\n"
        "*CLOAD,LOAD CASE=2\nLOADN,1,8.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s%s%s", load_case_sdof_base,
                     pre, load_case_freq_step, step) < (int)sizeof(text),
            "构造 CLOAD 载荷工况解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("load_case_cload_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.load_count == 8, "八条 *CLOAD 记录应全部保存");
    CHECK(model.loads[0].load_case == 1 &&
              fabs(model.loads[0].value - 1.0) < 1.0e-12 &&
              model.loads[0].amplitude_index == -1,
          "无 LOAD CASE 选项的 *CLOAD 应默认为实部工况 1");
    CHECK(model.loads[1].load_case == 1 &&
              fabs(model.loads[1].value - 2.0) < 1.0e-12,
          "LOAD CASE=1 应保存为实部工况 1");
    CHECK(model.loads[2].load_case == 2 &&
              fabs(model.loads[2].value - 3.0) < 1.0e-12,
          "LOAD CASE=2 应保存为虚部工况 2");
    CHECK(model.loads[3].load_case == 2 &&
              model.loads[3].amplitude_index == 0 &&
              fabs(model.loads[3].value - 4.0) < 1.0e-12,
          "AMPLITUDE 与 LOAD CASE=2 应同时保存");
    CHECK(model.loads[4].load_case == 2 &&
              model.loads[4].amplitude_index == 0 &&
              fabs(model.loads[4].value - 5.0) < 1.0e-12,
          "选项顺序 LOADCASE 在前时应同样保存振幅和虚部工况");
    CHECK(model.loads[5].load_case == 2 &&
              fabs(model.loads[5].value - 6.0) < 1.0e-12,
          "LOAD CASE 与 LOADCASE 给出相同值时兼容接受");
    CHECK(model.loads[6].load_case == 2 &&
              fabs(model.loads[6].value - 7.0) < 1.0e-12,
          "小写及等号两侧空格写法应兼容");
    CHECK(model.loads[7].load_case == 2 &&
              fabs(model.loads[7].value - 8.0) < 1.0e-12,
          "节点集合展开后的集中力记录应携带虚部工况");

    ccx_error_init(&error);
    status = ccx_model_add_load_case(&model, 0, 1, 9.0, 2, &error);
    CHECK(status == CCX_OK &&
              model.loads[model.load_count - 1].load_case == 2 &&
              fabs(model.loads[model.load_count - 1].value - 9.0) <
                  1.0e-12,
          "模型接口应接收并保存 load_case=2");
    status = ccx_model_add_load_case(&model, 0, 1, 10.0, 0, &error);
    CHECK(status == CCX_OK &&
              model.loads[model.load_count - 1].load_case == 0,
          "模型接口应接受 0 作为缺省实部载荷工况");
    status = ccx_model_add_load(&model, 0, 1, 11.0, &error);
    CHECK(status == CCX_OK &&
              model.loads[model.load_count - 1].load_case == 0,
          "旧集中力接口应保存缺省零载荷工况");
    ccx_error_init(&error);
    status = ccx_model_add_load_case(&model, 0, 1, 12.0, 3, &error);
    CHECK(status != CCX_OK && strstr(error.message, "LOAD CASE") != NULL,
          "模型接口应拒绝非法载荷工况 3");
    ccx_error_init(&error);
    status = ccx_model_add_load_case(&model, 0, 1, 12.0, -1, &error);
    CHECK(status != CCX_OK && strstr(error.message, "LOAD CASE") != NULL,
          "模型接口应拒绝非法载荷工况 -1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查频率存储步全零占位 *CLOAD 清除逻辑与 LOAD CASE 的组合规则：
 * 无 LOAD CASE 的零占位被接受并在第二分析步前清除，稳态步虚部载荷保留；
 * 带 LOAD CASE 的零占位因非稳态步明确报错。
 */
void test_load_case_frequency_storage_rules(void)
{
    static const char *const accepted =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD\n1,1,0.\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*CLOAD,LOAD CASE=1\n1,1,1.\n"
        "*CLOAD,LOAD CASE=2\n1,1,2.\n"
        "*END STEP\n";
    static const char *const zero_case_one =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD,LOAD CASE=1\n1,1,0.\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n*END STEP\n";
    static const char *const zero_case_two =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD,LOAD CASE=2\n1,1,0.\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n*END STEP\n";
    static const char *const nonzero_case_two =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
        "*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_sdof_base,
                     accepted) < (int)sizeof(text),
            "构造频率存储步零占位与稳态虚部载荷输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("load_case_freq_storage_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.load_count == 2 &&
              model.loads[0].load_case == 1 &&
              fabs(model.loads[0].value - 1.0) < 1.0e-12 &&
              model.loads[1].load_case == 2 &&
              fabs(model.loads[1].value - 2.0) < 1.0e-12,
          "频率存储步零值占位应被清除，仅保留稳态步实部和虚部载荷");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_sdof_base,
                     zero_case_one) < (int)sizeof(text),
            "构造频率存储步 LOAD CASE=1 零占位错误输入失败");
    expect_parse_failure("load_case_freq_storage_case1.inp", text,
                         "LOAD CASE");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_sdof_base,
                     zero_case_two) < (int)sizeof(text),
            "构造频率存储步 LOAD CASE=2 零占位错误输入失败");
    expect_parse_failure("load_case_freq_storage_case2.inp", text,
                         "LOAD CASE");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_sdof_base,
                     nonzero_case_two) < (int)sizeof(text),
            "构造频率存储步非零 LOAD CASE=2 错误输入失败");
    expect_parse_failure("load_case_freq_storage_nonzero.inp", text,
                         "LOAD CASE");
}

/*
 * 检查 *DLOAD 和 *DSLOAD 的 LOAD CASE 解析与记录保存：实体压力、重力、
 * 离心力、壳压力、梁 P1/P2、表面压力展开、振幅组合及缺省实部工况。
 */
void test_load_case_distributed_parser(void)
{
    static const char *const solid_step =
        "*AMPLITUDE,NAME=A1\n0.,1.,10.,2.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*DLOAD,LOAD CASE=2\n1,P2,7.\n"
        "*DLOAD,LOAD CASE=1\n1,GRAV,9.81,0.,0.,-1.\n"
        "*DLOAD,LOAD CASE=2\n1,CENTRIF,4.,0.,0.,0.,0.,0.,1.\n"
        "*DSLOAD,LOAD CASE=2,AMPLITUDE=A1\nTOP,P,-3.\n"
        "*DLOAD,LOADCASE=2\n1,P1,5.\n"
        "*END STEP\n";
    static const char *const shell_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*DLOAD,LOAD CASE=2\n1,P,4.\n"
        "*DSLOAD,LOAD CASE=2\nSS,P,2.5\n"
        "*END STEP\n";
    static const char *const beam_step =
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
        "*DLOAD,LOAD CASE=2\n1,P1,5.\n1,P2,3.\n"
        "*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_solid_base,
                     solid_step) < (int)sizeof(text),
            "构造实体载荷工况解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("load_case_solid_dload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 5, "实体 DLOAD/DSLOAD 应生成五条记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_PRESSURE &&
              model.dloads[0].face == 2 &&
              fabs(model.dloads[0].magnitude - 7.0) < 1.0e-12 &&
              model.dloads[0].load_case == 2,
          "实体压力记录应携带 LOAD CASE=2");
    CHECK(model.dloads[1].kind == CCX_DLOAD_GRAVITY &&
              fabs(model.dloads[1].magnitude - 9.81) < 1.0e-12 &&
              fabs(model.dloads[1].direction[2] + 1.0) < 1.0e-12 &&
              model.dloads[1].load_case == 1,
          "重力记录应携带 LOAD CASE=1");
    CHECK(model.dloads[2].kind == CCX_DLOAD_CENTRIF &&
              fabs(model.dloads[2].omega_squared - 4.0) < 1.0e-12 &&
              fabs(model.dloads[2].axis[2] - 1.0) < 1.0e-12 &&
              model.dloads[2].load_case == 2,
          "离心记录应携带 LOAD CASE=2");
    CHECK(model.dloads[3].kind == CCX_DLOAD_PRESSURE &&
              model.dloads[3].face == 2 &&
              fabs(model.dloads[3].magnitude + 3.0) < 1.0e-12 &&
              model.dloads[3].amplitude_index == 0 &&
              model.dloads[3].load_case == 2,
          "DSLOAD 表面展开记录应携带 LOAD CASE=2 和振幅");
    CHECK(model.dloads[4].kind == CCX_DLOAD_PRESSURE &&
              model.dloads[4].face == 1 &&
              fabs(model.dloads[4].magnitude - 5.0) < 1.0e-12 &&
              model.dloads[4].load_case == 2,
          "无空格 LOADCASE=2 应兼容解析");
    ccx_error_init(&error);
    status = ccx_model_add_surface_pressure_case(&model, 0, 1.5, -1, 2,
                                                 &error);
    CHECK(status == CCX_OK &&
              model.dloads[model.dload_count - 1].load_case == 2 &&
              fabs(model.dloads[model.dload_count - 1].magnitude - 1.5) <
                  1.0e-12,
          "表面压力模型接口应保存虚部载荷工况");
    status = ccx_model_add_surface_pressure(&model, 0, 2.5, -1, &error);
    CHECK(status == CCX_OK &&
              model.dloads[model.dload_count - 1].load_case == 0,
          "旧表面压力接口应保存缺省零载荷工况");
    ccx_error_init(&error);
    status = ccx_model_add_surface_pressure_case(&model, 0, 1.0, -1, 4,
                                                 &error);
    CHECK(status != CCX_OK && strstr(error.message, "LOAD CASE") != NULL,
          "表面压力模型接口应拒绝非法载荷工况");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_shell_base,
                     shell_step) < (int)sizeof(text),
            "构造壳载荷工况解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("load_case_shell_dload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 2, "壳 DLOAD/DSLOAD 应生成两条记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_SHELL_PRESSURE &&
              fabs(model.dloads[0].magnitude - 4.0) < 1.0e-12 &&
              model.dloads[0].load_case == 2,
          "壳压力 *DLOAD 记录应携带 LOAD CASE=2");
    CHECK(model.dloads[1].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[1].face == 1 &&
              fabs(model.dloads[1].magnitude - 2.5) < 1.0e-12 &&
              model.dloads[1].load_case == 2,
          "壳面 *DSLOAD 记录应携带 LOAD CASE=2");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_beam_base,
                     beam_step) < (int)sizeof(text),
            "构造梁载荷工况解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("load_case_beam_dload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 2, "梁 P1/P2 应生成两条记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_BEAM_PRESSURE &&
              model.dloads[0].face == 1 &&
              fabs(model.dloads[0].magnitude - 5.0) < 1.0e-12 &&
              model.dloads[0].load_case == 2 &&
              model.dloads[1].kind == CCX_DLOAD_BEAM_PRESSURE &&
              model.dloads[1].face == 2 &&
              fabs(model.dloads[1].magnitude - 3.0) < 1.0e-12 &&
              model.dloads[1].load_case == 2,
          "梁分布载荷记录应携带 LOAD CASE=2");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const default_step =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n"
            "*DLOAD\n1,P1,2.\n*DSLOAD\nTOP,P,-1.\n*END STEP\n";

        REQUIRE(snprintf(text, sizeof(text), "%s%s", load_case_solid_base,
                         default_step) < (int)sizeof(text),
                "构造缺省载荷工况解析输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("load_case_default.inp", text, &model,
                                 &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(model.dload_count == 2 &&
                  model.dloads[0].load_case == 1 &&
                  model.dloads[1].load_case == 1,
              "缺省 *DLOAD 和 *DSLOAD 应按实部工况 1 保存");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 LOAD CASE 选项的取值、重复冲突、未知选项以及非稳态分析步拒绝边界。
 */
void test_load_case_parser_errors(void)
{
    static const char *const steady_prefix =
        "*AMPLITUDE,NAME=A1\n0.,1.,10.,2.\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n";
    static const struct {
        const char *body;
        const char *needle;
    } variants[] = {
        {"*CLOAD,LOAD CASE=2.0\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=abc\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=0\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=-1\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=3\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=\n1,1,1.\n", "名称=值"},
        {"*CLOAD,LOAD CASE\n1,1,1.\n", "LOAD CASE"},
        {"*CLOAD,LOAD CASE=2,FOO=1\n1,1,1.\n", "FOO"},
        {"*CLOAD,LOAD CASE=1,LOADCASE=2\n1,1,1.\n", "冲突"},
        {"*DLOAD,LOAD CASE=1.5\n1,P1,1.\n", "LOAD CASE"},
        {"*DLOAD,LOAD CASE=0\n1,P1,1.\n", "LOAD CASE"},
        {"*DLOAD,LOAD CASE=2,BAR=1\n1,P1,1.\n", "BAR"},
        {"*DSLOAD,LOAD CASE=3\nTOP,P,1.\n", "LOAD CASE"},
        {"*DSLOAD,LOAD CASE=1,LOADCASE=2\nTOP,P,1.\n", "冲突"},
        {"*DSLOAD,LOAD CASE=abc\nTOP,P,1.\n", "LOAD CASE"}
    };
    char text[4096];
    size_t i;

    for (i = 0; i < sizeof(variants) / sizeof(variants[0]); ++i) {
        char name[128];

        snprintf(name, sizeof(name), "load_case_bad_value_%zu.inp", i);
        if (strstr(variants[i].body, "*DLOAD") != NULL ||
            strstr(variants[i].body, "*DSLOAD") != NULL) {
            REQUIRE(snprintf(text, sizeof(text), "%s%s",
                             load_case_solid_base,
                             "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
                             "*STEP\n*STEADY STATE DYNAMICS\n10.,10.\n") <
                        (int)sizeof(text),
                    "构造分布载荷载荷工况错误前缀失败");
            if (strlen(text) + strlen(variants[i].body) + 16 >=
                sizeof(text)) {
                REQUIRE(0, "载荷工况错误输入文本过长");
            }
            strcat(text, variants[i].body);
            strcat(text, "*END STEP\n");
        } else {
            REQUIRE(snprintf(text, sizeof(text), "%s%s%s*END STEP\n",
                             load_case_sdof_base, steady_prefix,
                             variants[i].body) < (int)sizeof(text),
                    "构造集中力载荷工况错误输入失败");
        }
        expect_parse_failure(name, text, variants[i].needle);
    }

    {
        struct {
            const char *name;
            const char *step;
            const char *needle;
        } cases[] = {
            {"load_case_static1.inp",
             "*STEP\n*STATIC\n*CLOAD,LOAD CASE=1\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_static2.inp",
             "*STEP\n*STATIC\n*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_dynamic1.inp",
             "*STEP\n*DYNAMIC\n0.01,0.1\n*CLOAD,LOAD CASE=1\n"
             "1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_dynamic2.inp",
             "*STEP\n*DYNAMIC\n0.01,0.1\n*CLOAD,LOAD CASE=2\n"
             "1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_freq_only1.inp",
             "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
             "*CLOAD,LOAD CASE=1\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_freq_only2.inp",
             "*STEP\n*FREQUENCY,STORAGE=YES\n1\n"
             "*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_buckle1.inp",
             "*STEP\n*BUCKLE\n1\n*CLOAD,LOAD CASE=1\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_buckle2.inp",
             "*STEP\n*BUCKLE\n1\n*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_modal_dynamic.inp",
             "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
             "*STEP\n*MODAL DYNAMIC\n0.01,0.1\n"
             "*CLOAD,LOAD CASE=2\n1,1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_dload_static.inp",
             "*STEP\n*STATIC\n*DLOAD,LOAD CASE=1\n1,P1,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_dsload_static.inp",
             "*STEP\n*STATIC\n*DSLOAD,LOAD CASE=2\nTOP,P,1.\n*END STEP\n",
             "LOAD CASE"},
            {"load_case_solid_dynamic.inp",
             "*STEP\n*DYNAMIC\n0.01,0.1\n*DLOAD,LOAD CASE=2\n"
             "1,P1,1.\n*END STEP\n",
             "LOAD CASE"}
        };
        size_t k;

        for (k = 0; k < sizeof(cases) / sizeof(cases[0]); ++k) {
            const char *base =
                (strstr(cases[k].name, "dload") != NULL ||
                 strstr(cases[k].name, "dsload") != NULL ||
                 strstr(cases[k].name, "solid") != NULL)
                    ? load_case_solid_base
                    : load_case_sdof_base;

            REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                             cases[k].step) < (int)sizeof(text),
                    "构造非稳态载荷工况错误输入失败");
            expect_parse_failure(cases[k].name, text, cases[k].needle);
        }
    }
}
