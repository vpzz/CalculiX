#include "test_core_common.h"

/*
 * 接触输出解析测试使用的单立方体基础模型，包含主面和节点从面。
 */
static const char *const contact_print_base =
    "*NODE\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*NSET,NSET=NSLAV\n5,6,7,8\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
    "*SURFACE,NAME=SMAST\n1,S2\n"
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
    "SSLAV,SMAST\n"
    "*SURFACE INTERACTION,NAME=SI1\n"
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n";

/*
 * 预载快照测试使用的两节点桁架模型。
 */
static const char *const contact_print_truss =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 检查 *CONTACT PRINT 新分量 CELS/CELST/CNUM/CF/CFN/CFS 的解析正例、
 * 与 CDIS/CSTR 混合、SLAVE/MASTER/FREQUENCY 组合、零频率关闭行为及
 * 请求标志设置。
 */
void test_contact_print_parser_positive(void)
{
    static const char *const mixed =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,FREQUENCY=3,SLAVE=SSLAV,MASTER=SMAST\n"
        "CDIS,CSTR,CELS,CELST,CNUM,CF,CFN,CFS\n"
        "*END STEP\n";
    static const char *const subset =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,SLAVE=SSLAV\n"
        "CELS,CFN\n"
        "*END STEP\n";
    static const char *const zero_freq =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,FREQUENCY=0\n"
        "*END STEP\n";
    static const char *const zero_freq_data =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,FREQUENCY=0\n"
        "CNUM,CFS\n"
        "*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                     mixed) < (int)sizeof(text),
            "构造接触打印混合分量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_print_mixed.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_print_cdis == 1 && spec.contact_print_cstr == 1 &&
              spec.contact_print_cels == 1 &&
              spec.contact_print_cnum == 1 &&
              spec.contact_print_cf == 1 &&
              spec.contact_print_cfn == 1 &&
              spec.contact_print_cfs == 1,
          "混合 *CONTACT PRINT 应保存全部七个分量标志");
    CHECK(fabs(spec.contact_print_frequency - 3.0) < 1.0e-12 &&
              strcmp(spec.contact_print_slave, "SSLAV") == 0 &&
              strcmp(spec.contact_print_master, "SMAST") == 0,
          "*CONTACT PRINT 的频率与主从面过滤应正确保存");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                     subset) < (int)sizeof(text),
            "构造接触打印部分分量输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_print_subset.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_print_cels == 1 && spec.contact_print_cfn == 1 &&
              spec.contact_print_cdis == 0 &&
              spec.contact_print_cstr == 0 &&
              spec.contact_print_cnum == 0 &&
              spec.contact_print_cf == 0 &&
              spec.contact_print_cfs == 0 &&
              fabs(spec.contact_print_frequency - 1.0) < 1.0e-12,
          "部分分量应仅设置对应标志且缺省频率保持为 1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                     zero_freq) < (int)sizeof(text),
            "构造零频率无数据行接触打印输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_print_zero.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_print_frequency == 0.0 &&
              !spec.contact_print_cels && !spec.contact_print_cnum &&
              !spec.contact_print_cf && !spec.contact_print_cfn &&
              !spec.contact_print_cfs,
          "FREQUENCY=0 应允许省略分量行并关闭接触打印");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                     zero_freq_data) < (int)sizeof(text),
            "构造零频率带数据行接触打印输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_print_zero_data.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_print_frequency == 0.0 &&
              spec.contact_print_cnum == 1 &&
              spec.contact_print_cfs == 1 &&
              spec.contact_print_cels == 0,
          "FREQUENCY=0 时数据行分量标志仍可解析但不输出");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *CONTACT PRINT 新分量的解析错误边界：空块、未知分量/选项、
 * 未知主从面、重复定义、步外与非静力分析拒绝、无接触对拒绝以及
 * *CONTACT FILE 的接触力/数量分量仍明确报未实现。
 */
void test_contact_print_parser_errors(void)
{
    struct {
        const char *name;
        const char *step;
        const char *needle;
    } cases[] = {
        {"contact_print_empty.inp", "*STEP\n*STATIC\n*CONTACT PRINT\n"
         "*END STEP\n", "缺少输出分量行"},
        {"contact_print_unknown.inp", "*STEP\n*STATIC\n*CONTACT PRINT\n"
         "BOGUS\n*END STEP\n", "BOGUS"},
        {"contact_print_option.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "GLOBAL=YES\nCELS\n*END STEP\n", "不支持选项"},
        {"contact_print_slave.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "SLAVE=NOPE\nCELS\n*END STEP\n", "不存在的从面"},
        {"contact_print_master.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "MASTER=NOPE\nCF\n*END STEP\n", "不存在的主面"},
        {"contact_print_dup.inp", "*STEP\n*STATIC\n*CONTACT PRINT\nCELS\n"
         "*CONTACT PRINT\nCNUM\n*END STEP\n", "重复定义"},
        {"contact_print_dynamic.inp", "*STEP\n*DYNAMIC\n0.1,1.\n"
         "*CONTACT PRINT\nCELS\n*END STEP\n", "静力分析步"},
        {"contact_print_frequency.inp", "*STEP\n*FREQUENCY\n1\n"
         "*CONTACT PRINT\nCNUM\n*END STEP\n", "静力分析步"},
        {"contact_print_buckle.inp", "*STEP\n*BUCKLE\n1\n"
         "*CONTACT PRINT\nCF\n*END STEP\n", "静力分析步"},
        {"contact_print_file_cnum.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "CNUM\n*END STEP\n", "CNUM"},
        {"contact_print_file_cf.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "CF\n*END STEP\n", "CF"},
        {"contact_print_file_cfn.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "CFN\n*END STEP\n", "CFN"},
        {"contact_print_file_cfs.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "CFS\n*END STEP\n", "CFS"}
    };
    int i;
    char text[8192];

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                         cases[i].step) < (int)sizeof(text),
                "构造接触打印错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
    {
        static const char *const modal =
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
            "*STEP\n*MODAL DYNAMIC\n0.1,1.\n"
            "*CONTACT PRINT\nCFN\n*END STEP\n";
        REQUIRE(snprintf(text, sizeof(text), "%s%s",
                         contact_print_truss, modal) < (int)sizeof(text),
                "构造模态动力接触打印输入失败");
        expect_parse_failure("contact_print_modal.inp", text,
                             "静力分析步");
    }
    {
        static const char *const outside =
            "*CONTACT PRINT\nCELS\n"
            "*STEP\n*STATIC\n*END STEP\n";
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_base,
                         outside) < (int)sizeof(text),
                "构造步外接触打印输入失败");
        expect_parse_failure("contact_print_outside.inp", text,
                             "静力分析步");
    }
    {
        static const char *const no_pair =
            "*STEP\n*STATIC\n*CONTACT PRINT\nCELS,CNUM,CF,CFN,CFS\n"
            "*END STEP\n";
        char no_pair_text[8192];
        const char *cut = strstr(contact_print_base, "*CONTACT PAIR");
        size_t prefix;
        REQUIRE(cut != NULL, "基础模型应包含接触对定义");
        prefix = (size_t)(cut - contact_print_base);
        REQUIRE(snprintf(no_pair_text, sizeof(no_pair_text), "%.*s%s",
                         (int)prefix, contact_print_base,
                         no_pair) < (int)sizeof(no_pair_text),
                "构造无接触对接触打印输入失败");
        expect_parse_failure("contact_print_no_pair.inp", no_pair_text,
                             "需要定义 *CONTACT PAIR");
    }
}

/*
 * 检查新 *CONTACT PRINT 分量的预载快照复制与第二分析步请求复位。
 */
void test_contact_print_preload_snapshot(void)
{
    static const char *const input =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,FREQUENCY=0,TOTALS=ONLY\n"
        "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n"
        "*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_print_truss,
                     input) < (int)sizeof(text),
            "构造接触打印预载快照输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_print_preload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.preload_print.contact_print_cdis == 1 &&
              spec.preload_print.contact_print_cstr == 1 &&
              spec.preload_print.contact_print_cels == 1 &&
              spec.preload_print.contact_print_cnum == 1 &&
              spec.preload_print.contact_print_cf == 1 &&
              spec.preload_print.contact_print_cfn == 1 &&
              spec.preload_print.contact_print_cfs == 1 &&
              spec.preload_print.contact_print_totals == 2 &&
              spec.preload_print.contact_print_frequency == 0.0,
          "预载快照应完整复制新旧接触打印请求、TOTALS 模式与频率");
    CHECK(spec.contact_print_cdis == 0 && spec.contact_print_cstr == 0 &&
              spec.contact_print_cels == 0 &&
              spec.contact_print_cnum == 0 &&
              spec.contact_print_cf == 0 &&
              spec.contact_print_cfn == 0 &&
              spec.contact_print_cfs == 0 &&
              spec.contact_print_totals == 0 &&
              spec.contact_print_frequency == 1.0,
          "第二分析步开始时应复位全部接触打印分量标志、TOTALS 模式与频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
