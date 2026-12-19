#include "test_core_common.h"

/*
 * 阶段154：多步接触静力 *NSET,FREQUENCY、*STATIC,SOLVER、*AMPLITUDE
 * 多步载荷快照与 *CONTACT PRINT,NSET/FREQUENCY 解析正反例。
 */
#define S154_NODES                                                            \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                 \
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"                              \
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n"
#define S154_MODEL                                                            \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"                                         \
    "1,1,2,3,4,5,6,7,8\n2,9,10,11,12,13,14,15,16\n"                         \
    "*NSET,NSET=NBASE\n1,2,3,4\n"                                             \
    "*NSET,NSET=NSLAV,FREQUENCY=100\n9,10,11,12\n"                           \
    "*NSET,NSET=NTOP\n13,14,15,16\n"                                          \
    "*MATERIAL,NAME=EL\n*ELASTIC\n1.E5,0.3\n"                               \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"                                 \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"                                  \
    "*SURFACE,NAME=SMAST\n1,S2\n"                                             \
    "*SURFACE INTERACTION,NAME=SI1\n"                                         \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E7\n"                 \
    "*FRICTION\n0.2,80.\n"                                                    \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"      \
    "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n"                                      \
    "*BOUNDARY\nNBASE,1,3\n"
#define S154_STEP1                                                            \
    "*STEP,NLGEOM\n*STATIC,SOLVER=ITERATIVE SCALING\n0.5,1.\n"               \
    "*DLOAD,AMPLITUDE=A1\n2,P2,10.\n"                                        \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"
#define S154_STEP2                                                            \
    "*STEP\n*STATIC,SOLVER=SPOOLES\n0.5,1.\n"                                \
    "*BOUNDARY,OP=NEW\nNBASE,1,3\nNTOP,1,1,0.01\n"                           \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"
#define S154_STEP3                                                            \
    "*STEP\n*STATIC,SOLVER=ITERATIVE SCALING\n0.5,1.\n"                      \
    "*CHANGE FRICTION,INTERACTION=SI1\n*FRICTION\n0.1,80.\n"                 \
    "*BOUNDARY,OP=NEW\nNBASE,1,3\nNTOP,1,1,-0.01\n"                          \
    "*CONTACT PRINT,NSET=NSLAV,FREQUENCY=100\nCDISP,CSTRESS\n*END STEP\n"
#define S154_TRUSS                                                            \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"                                   \
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"                                 \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"                             \
    "*BOUNDARY\n1,1,3\n2,2,2\n"                                               \
    "*STEP\n*STATIC,SOLVER=%s\n1.,1.\n*CLOAD\n2,1,1.\n*END STEP\n"

/* 检查 *NSET,FREQUENCY 正例、忽略成员语义与非法选项错误。 */
void test_stage154_nset_frequency_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int set_index;
    int status;
    ccx_int i;
    int members_ok;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage154_nset_freq.inp",
                             S154_NODES S154_MODEL S154_STEP1,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    set_index = ccx_model_find_node_set(&model, "NSLAV");
    REQUIRE(set_index != CCX_INDEX_NONE && model.node_sets[set_index].count == 4,
            "NSET,FREQUENCY 不应改变节点集成员数量");
    members_ok = 1;
    for (i = 0; i < 4; ++i) {
        if (model.node_sets[set_index].ids[i] != 9 + i) {
            members_ok = 0;
        }
    }
    CHECK(members_ok, "NSET,FREQUENCY 后的 NSLAV 成员应保持为 9,10,11,12");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure(
        "stage154_nset_freq_bad.inp",
        S154_NODES "*NSET,NSET=NBAD,FREQUENCY=ABC\n1,2\n", "FREQUENCY");
    expect_parse_failure(
        "stage154_nset_freq_neg.inp",
        S154_NODES "*NSET,NSET=NBAD,FREQUENCY=-1\n1,2\n", "FREQUENCY");
    expect_parse_failure(
        "stage154_nset_unknown.inp",
        S154_NODES "*NSET,NSET=NBAD,FOO=1\n1,2\n", "不支持选项");
}

/* 检查 *STATIC,SOLVER 正例、规范化保存与非法/重复/空值错误。 */
void test_stage154_static_solver_parser(void)
{
    static const struct {
        const char *option;
        const char *expected;
    } cases[] = {
        {"SPOOLES", "SPOOLES"},
        {"ITERATIVE SCALING", "ITERATIVE SCALING"},
        {"ITERATIVECHOLESKY", "ITERATIVE CHOLESKY"},
    };
    char text[2048];
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxError error;
        int status;

        REQUIRE(snprintf(text, sizeof(text), S154_TRUSS,
                         cases[i].option) < (int)sizeof(text),
                "构造 SOLVER 正例输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("stage154_solver.inp", text, &model, &spec,
                                 &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(strcmp(spec.static_solver, cases[i].expected) == 0,
              "*STATIC,SOLVER 应保存规范化求解器名称");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    expect_parse_failure(
        "stage154_solver_bad.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n"
        "*STEP\n*STATIC,SOLVER=BOGUS\n1.,1.\n*CLOAD\n2,1,1.\n*END STEP\n",
        "SOLVER 选项不支持");
    expect_parse_failure(
        "stage154_solver_empty.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n"
        "*STEP\n*STATIC,SOLVER=\n1.,1.\n*CLOAD\n2,1,1.\n*END STEP\n",
        "名称=值");
    expect_parse_failure(
        "stage154_solver_dup.inp",
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,2\n"
        "*STEP\n*STATIC,SOLVER=SPOOLES,SOLVER=SPOOLES\n1.,1.\n"
        "*CLOAD\n2,1,1.\n*END STEP\n",
        "重复");
}

/* 检查多步 NLGEOM 接触振幅/打印快照、NSET 别名与 NLGEOM 非接触拒绝。 */
void test_stage154_multistep_amplitude_contact_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage154_multistep.inp",
                             S154_NODES S154_MODEL S154_STEP1 S154_STEP2
                             S154_STEP3,
                             &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.step_count == 3 && spec.static_three_step_nlgeom == 1 &&
              strcmp(spec.static_solver, "ITERATIVE SCALING") == 0,
          "三步 NLGEOM 接触序列与末步 SOLVER 应正确解析");
    CHECK(model.amplitude_count == 1 &&
              model.amplitudes[0].point_count == 2 &&
              fabs(model.amplitudes[0].points[1].value - 1.0) < 1e-12,
          "常量振幅 A1 应保存为两个时间点且比例恒为 1");
    CHECK(spec.preload_dload_count == 1 &&
              spec.preload_dloads[0].amplitude_index == 0 &&
              spec.second_dload_count == 1 &&
              spec.second_dloads[0].amplitude_index == 0 &&
              model.dload_count == 1 &&
              model.dloads[0].amplitude_index == 0,
          "多步 DLOAD 快照与当前步应保留 amplitude_index");
    CHECK(spec.preload_print.contact_print_cdis == 1 &&
              spec.preload_print.contact_print_cstr == 1 &&
              fabs(spec.preload_print.contact_print_frequency - 100.0) <
                  1e-12 &&
              strcmp(spec.preload_print.contact_print_nset, "NSLAV") == 0 &&
              spec.second_print.contact_print_cdis == 1 &&
              strcmp(spec.second_print.contact_print_nset, "NSLAV") == 0 &&
              spec.contact_print_cdis == 1 &&
              fabs(spec.contact_print_frequency - 100.0) < 1e-12 &&
              strcmp(spec.contact_print_nset, "NSLAV") == 0,
          "各步 *CONTACT PRINT,NSET/FREQUENCY 快照应独立保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure(
        "stage154_cp_set_nset.inp",
        S154_NODES S154_MODEL
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CONTACT PRINT,NSET=NSLAV,"
        "SET=NSLAV,FREQUENCY=1\nCDISP,CSTRESS\n*END STEP\n",
        "不能同时给出");
    expect_parse_failure(
        "stage154_cp_missing_nset.inp",
        S154_NODES S154_MODEL
        "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CONTACT PRINT,NSET=NOPE,"
        "FREQUENCY=1\nCDISP,CSTRESS\n*END STEP\n",
        "不存在的节点集");
    {
        static const char *const no_contact =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*NSET,NSET=NBASE\n1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1.E5,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n"
            "*BOUNDARY\nNBASE,1,3\n"
            "*STEP,NLGEOM\n*STATIC\n1.,1.\n*CLOAD\n5,3,-1.\n*END STEP\n"
            "*STEP\n*STATIC\n1.,1.\n*END STEP\n";

        expect_parse_failure("stage154_noncontact_amp.inp", no_contact,
                             "AMPLITUDE");
    }
}
