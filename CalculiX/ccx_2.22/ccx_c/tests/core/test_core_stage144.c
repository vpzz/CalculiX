#include "test_core_common.h"
/* 阶段144：*STEP,THERMAL NETWORK 与 *FILM,F#FC 强制对流解析测试。 */
#define S144_MESH \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,3,3,3\n" \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=FIX\n1,4,5,8\n"
#define S144_MAT \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n*DENSITY\n7.8\n" \
    "*SPECIFIC HEAT\n446.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S144_INIT "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,5.\n"
#define S144_BASE S144_MESH S144_MAT S144_INIT
#define S144_FIX "*BOUNDARY\nFIX,11,11,5.\n9,11,11,-12.\n"
#define S144_STEADY "*STEP,THERMAL NETWORK\n*HEAT TRANSFER,STEADY STATE\n" \
    "1.,1.\n"
#define S144_STATIC_MESH \
    S144_MESH "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n" S144_INIT
#define S144_CAX \
    "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n" \
    "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n" \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n" \
    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,5.\n"

/* 检查 THERMAL NETWORK 与强制对流 *FILM 正例解析、大小写及混合叠加。 */
void test_stage144_parser_positive(void)
{
    static const char *const steady =
        S144_BASE S144_STEADY S144_FIX "*FILM\n1,f1Fc,9,10.\n*END STEP\n";
    static const char *const mixed =
        S144_BASE "*STEP,INC=100,AMPLITUDE=RAMP,THERMAL NETWORK\n"
        "*HEAT TRANSFER\n.01,1000.\n" S144_FIX
        "*FILM\n1,F1FC,9,10.\nEALL,F2FC,9,0.\n1,F3,-12.,10.\n"
        "*END STEP\n";
    static const char *const alt =
        S144_BASE "*STEP,THERMALNETWORK\n*HEAT TRANSFER,STEADY STATE\n"
        "1.,1.\n" S144_FIX "*FILM\n1,F6FC,9,1.e3\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s144_steady.inp", steady, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_heat == 1 && spec.heat_steady_state == 1 &&
              spec.thermal_network == 1 && spec.step_count == 1,
          "稳态热步应接受 *STEP,THERMAL NETWORK 并记录标记");
    CHECK(spec.thermal_film_count == 1 &&
              spec.thermal_films[0].forced == 1 &&
              spec.thermal_films[0].face == 1 &&
              spec.thermal_films[0].ambient_node_index == 8 &&
              fabs(spec.thermal_films[0].coefficient - 10.0) < 1e-12,
          "F1FC 应保存单元面、环境节点索引与膜系数（标签大小写不敏感）");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s144_mixed.inp", mixed, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.thermal_network == 1 && spec.step_amplitude == 1 &&
              spec.thermal_film_count == 3 &&
              spec.thermal_films[0].forced == 1 &&
              spec.thermal_films[1].forced == 1 &&
              spec.thermal_films[1].face == 2 &&
              spec.thermal_films[1].ambient_node_index == 8 &&
              fabs(spec.thermal_films[1].coefficient) < 1e-12 &&
              spec.thermal_films[2].forced == 0 &&
              spec.thermal_films[2].face == 3 &&
              fabs(spec.thermal_films[2].sink_temperature + 12.0) < 1e-12,
          "强制对流 ELSET 展开、零膜系数及与普通 FILM 叠加应保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s144_alt.inp", alt, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.thermal_network == 1 && spec.thermal_film_count == 1 &&
              spec.thermal_films[0].face == 6 &&
              fabs(spec.thermal_films[0].coefficient - 1000.0) < 1e-9,
          "THERMALNETWORK 写法与 F6FC 应被接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 检查 THERMAL NETWORK 选项错误与非热分析组合拒绝。 */
void test_stage144_network_errors(void)
{
    static const char *const value =
        S144_BASE "*STEP,THERMAL NETWORK=YES\n*HEAT TRANSFER,STEADY STATE\n"
        "1.,1.\n" S144_FIX "*END STEP\n";
    static const char *const dup =
        S144_BASE "*STEP,THERMAL NETWORK,THERMALNETWORK\n"
        "*HEAT TRANSFER,STEADY STATE\n1.,1.\n" S144_FIX "*END STEP\n";
    static const char *const unknown =
        S144_BASE "*STEP,THERMAL NETWORKX\n*HEAT TRANSFER,STEADY STATE\n"
        "1.,1.\n" S144_FIX "*END STEP\n";
    static const char *const static_step =
        S144_STATIC_MESH "*STEP,THERMAL NETWORK\n*STATIC\n"
        "*BOUNDARY\nFIX,1,3,0.\n*END STEP\n";
    static const char *const dynamic_step =
        S144_STATIC_MESH "*STEP,THERMAL NETWORK\n*DYNAMIC\n.1,1.\n"
        "*END STEP\n";
    static const char *const freq_step =
        S144_STATIC_MESH "*STEP,THERMAL NETWORK\n*FREQUENCY\n2\n*END STEP\n";
    expect_parse_failure("s144_net_value.inp", value, "不接受取值");
    expect_parse_failure("s144_net_dup.inp", dup, "重复");
    expect_parse_failure("s144_net_unknown.inp", unknown, "不支持选项");
    expect_parse_failure("s144_net_static.inp", static_step,
                         "仅支持 *HEAT TRANSFER");
    expect_parse_failure("s144_net_dynamic.inp", dynamic_step,
                         "仅支持 *HEAT TRANSFER");
    expect_parse_failure("s144_net_freq.inp", freq_step,
                         "仅支持 *HEAT TRANSFER");
}
/* 检查强制对流 *FILM 数据、目标、环境节点和位置错误边界。 */
void test_stage144_film_errors(void)
{
    static const char *const prefix =
        S144_BASE S144_STEADY S144_FIX "*FILM\n";
    static const char *const suffix = "*END STEP\n";
    typedef struct S144Case {
        const char *name;
        const char *text;
        const char *needle;
    } S144Case;
    static const S144Case cases[] = {
        {"s144_unknown_node.inp", "1,F1FC,99,10.\n", "不存在的环境节点"},
        {"s144_float_node.inp", "1,F1FC,-12.,10.\n", "整数环境节点号"},
        {"s144_face.inp", "1,F0FC,9,10.\n", "F1..F9"},
        {"s144_short.inp", "1,F1FC,9\n", "四个字段"},
        {"s144_negcoef.inp", "1,F1FC,9,-1.\n", "非负有限数"},
        {"s144_freeamb.inp", "1,F1FC,9,10.\n", "环境节点必须通过"}
    };
    char text[4096];
    size_t i;
    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        if (strcmp(cases[i].name, "s144_freeamb.inp") == 0) {
            snprintf(text, sizeof(text),
                     S144_BASE "*STEP,THERMAL NETWORK\n"
                     "*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
                     "*BOUNDARY\nFIX,11,11,5.\n*FILM\n%s*END STEP\n",
                     cases[i].text);
        } else {
            snprintf(text, sizeof(text), "%s%s%s", prefix, cases[i].text,
                     suffix);
        }
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
    {
        static const char *const amp =
            S144_BASE S144_STEADY S144_FIX "*FILM,AMPLITUDE=A1\n"
            "1,F1FC,9,10.\n*END STEP\n";
        static const char *const outside =
            S144_BASE "*FILM\n1,F1FC,9,10.\n";
        static const char *const static_film =
            S144_STATIC_MESH "*STEP\n*STATIC\n*FILM\n1,F1FC,9,10.\n"
            "*END STEP\n";
        static const char *const cax =
            S144_CAX "*STEP\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
            "*BOUNDARY\n1,11,11,0.\n*FILM\n1,F1FC,1,10.\n*END STEP\n";
        expect_parse_failure("s144_film_amp.inp", amp, "振幅");
        expect_parse_failure("s144_film_out.inp", outside,
                             "只能在未结束的 *HEAT TRANSFER");
        expect_parse_failure("s144_film_static.inp", static_film,
                             "只能在未结束的 *HEAT TRANSFER");
        expect_parse_failure("s144_film_cax.inp", cax,
                             "仅支持三维实体单元");
    }
}
