#include "test_core_common.h"

/*
 * 阶段71接触输出解析测试使用的基础模型：单立方体主面和四个从节点，
 * 含一个普通接触对，供 *CONTACT PRINT 与 *CONTACT FILE 解析正反例使用。
 */
static const char *const contact_totals_base =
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
 * 预载快照与第二分析步复位测试使用的两节点桁架模型。
 */
static const char *const contact_totals_truss =
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
    "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
    "*BOUNDARY\n1,1,3\n2,2,3\n";

/*
 * 检查 *CONTACT PRINT,TOTALS=YES/ONLY 的大小写不敏感解析、缺省模式、
 * 与 FREQUENCY/SLAVE/MASTER 和全部接触打印分量的组合，以及 TOTALS
 * 模式字段的保存值。
 */
void test_contact_totals_parser_positive(void)
{
    static const char *const steps[] = {
        "*STEP\n*STATIC\n*CONTACT PRINT\nCELS\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=YES\nCELS\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=ONLY\nCELS\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTACT PRINT,totals=only,frequency=4\n"
        "cels,cnum,cf\n*END STEP\n",
        "*STEP\n*STATIC\n*CONTACT PRINT,Totals=YeS,FREQUENCY=2,"
        "SLAVE=SSLAV,MASTER=SMAST\n"
        "CDIS,CSTR,CELS,CNUM,CF,CFN,CFS\n*END STEP\n"
    };
    static const int expected[] = {0, 1, 2, 2, 1};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < (int)(sizeof(steps) / sizeof(steps[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_totals_base,
                         steps[i]) < (int)sizeof(text),
                "构造 TOTALS 解析正例失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("contact_totals_positive.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.contact_print_totals == expected[i],
              "*CONTACT PRINT 的 TOTALS 模式应按 YES=1、ONLY=2、缺省=0 保存");
        if (i == 3) {
            CHECK(spec.contact_print_cels == 1 &&
                      spec.contact_print_cnum == 1 &&
                      spec.contact_print_cf == 1 &&
                      spec.contact_print_cdis == 0 &&
                      fabs(spec.contact_print_frequency - 4.0) < 1.0e-12,
                  "小写 totals/frequency/分量应正确解析");
        }
        if (i == 4) {
            CHECK(spec.contact_print_cdis == 1 &&
                      spec.contact_print_cstr == 1 &&
                      spec.contact_print_cels == 1 &&
                      spec.contact_print_cnum == 1 &&
                      spec.contact_print_cf == 1 &&
                      spec.contact_print_cfn == 1 &&
                      spec.contact_print_cfs == 1 &&
                      fabs(spec.contact_print_frequency - 2.0) < 1.0e-12 &&
                      strcmp(spec.contact_print_slave, "SSLAV") == 0 &&
                      strcmp(spec.contact_print_master, "SMAST") == 0,
                  "TOTALS=YES 应与频率、主从面过滤和全部分量组合保存");
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 *CONTACT PRINT 的 TOTALS 错误边界：非法取值、空值、重复选项与
 * 冲突值、缺少分量行、步外/非静力分析拒绝以及无接触对拒绝。
 */
void test_contact_totals_parser_errors(void)
{
    static const struct {
        const char *name;
        const char *step;
        const char *needle;
    } cases[] = {
        {"ct_totals_no.inp", "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=NO\n"
         "CELS\n*END STEP\n", "TOTALS"},
        {"ct_totals_maybe.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "TOTALS=MAYBE\nCELS\n*END STEP\n", "TOTALS"},
        {"ct_totals_empty.inp", "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=\n"
         "CELS\n*END STEP\n", "名称=值"},
        {"ct_totals_conflict.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "TOTALS=YES,TOTALS=ONLY\nCELS\n*END STEP\n", "重复"},
        {"ct_totals_dup.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "TOTALS=ONLY,TOTALS=ONLY\nCELS\n*END STEP\n", "重复"},
        {"ct_totals_case_dup.inp", "*STEP\n*STATIC\n*CONTACT PRINT,"
         "totals=yes,TOTALS=only\nCELS\n*END STEP\n", "重复"},
        {"ct_totals_dynamic.inp", "*STEP\n*DYNAMIC\n0.1,1.\n"
         "*CONTACT PRINT,TOTALS=YES\nCELS\n*END STEP\n", "静力分析步"},
        {"ct_totals_frequency.inp", "*STEP\n*FREQUENCY\n1\n"
         "*CONTACT PRINT,TOTALS=ONLY\nCELS\n*END STEP\n", "静力分析步"},
        {"ct_totals_buckle.inp", "*STEP\n*BUCKLE\n1\n"
         "*CONTACT PRINT,TOTALS=YES\nCELS\n*END STEP\n", "静力分析步"},
        {"ct_totals_missing_label.inp", "*STEP\n*STATIC\n"
         "*CONTACT PRINT,TOTALS=ONLY\n*END STEP\n", "缺少输出分量行"},
        {"ct_totals_outside.inp", "*CONTACT PRINT,TOTALS=YES\nCELS\n"
         "*STEP\n*STATIC\n*END STEP\n", "静力分析步"}
    };
    char text[8192];
    int i;

    for (i = 0; i < (int)(sizeof(cases) / sizeof(cases[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_totals_base,
                         cases[i].step) < (int)sizeof(text),
                "构造 TOTALS 错误输入失败");
        expect_parse_failure(cases[i].name, text, cases[i].needle);
    }
    {
        static const char *const no_pair =
            "*STEP\n*STATIC\n*CONTACT PRINT,TOTALS=YES\nCELS\n*END STEP\n";
        char no_pair_text[8192];
        const char *cut = strstr(contact_totals_base, "*CONTACT PAIR");
        size_t prefix;

        REQUIRE(cut != NULL, "基础模型应包含接触对定义");
        prefix = (size_t)(cut - contact_totals_base);
        REQUIRE(snprintf(no_pair_text, sizeof(no_pair_text), "%.*s%s",
                         (int)prefix, contact_totals_base,
                         no_pair) < (int)sizeof(no_pair_text),
                "构造无接触对 TOTALS 输入失败");
        expect_parse_failure("ct_totals_no_pair.inp", no_pair_text,
                             "需要定义 *CONTACT PAIR");
    }
}

/*
 * 检查 *CONTACT FILE,CELS 的解析正例（单独、与 CDISP/CSTRESS 组合、
 * 大小写不敏感、频率与 NSET 过滤）及错误边界（未知分量、仍不支持的
 * 接触力/数量分量、非静力步、步外、空数据行、重复定义、未知 NSET、
 * 无接触对）。
 */
void test_contact_file_cels_parser(void)
{
    static const struct {
        const char *step;
        int cdisp;
        int cstress;
        int cels;
    } positive[] = {
        {"*STEP\n*STATIC\n*CONTACT FILE\nCELS\n*END STEP\n", 0, 0, 1},
        {"*STEP\n*STATIC\n*CONTACT FILE\nCDISP,CELS\n*END STEP\n",
         1, 0, 1},
        {"*STEP\n*STATIC\n*CONTACT FILE\nCSTRESS,CELS\n*END STEP\n",
         0, 1, 1},
        {"*STEP\n*STATIC\n*CONTACT FILE\nCDIS,CSTR,cels\n*END STEP\n",
         1, 1, 1},
        {"*STEP\n*STATIC\n*CONTACT FILE,FREQUENCY=2,OUTPUT=3D,NSET=NSLAV\n"
         "CELS,CDISP,CSTRESS\n*END STEP\n", 1, 1, 1}
    };
    static const struct {
        const char *name;
        const char *step;
        const char *needle;
    } errors[] = {
        {"ct_file_cels_bogus.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "CELS,BOGUS\n*END STEP\n", "BOGUS"},
        {"ct_file_cnum.inp", "*STEP\n*STATIC\n*CONTACT FILE\nCNUM\n"
         "*END STEP\n", "CNUM"},
        {"ct_file_cf.inp", "*STEP\n*STATIC\n*CONTACT FILE\nCF\n"
         "*END STEP\n", "CF"},
        {"ct_file_cfn.inp", "*STEP\n*STATIC\n*CONTACT FILE\nCFN\n"
         "*END STEP\n", "CFN"},
        {"ct_file_cfs.inp", "*STEP\n*STATIC\n*CONTACT FILE\nCFS\n"
         "*END STEP\n", "CFS"},
        {"ct_file_cels_dynamic.inp", "*STEP\n*DYNAMIC\n0.1,1.\n"
         "*CONTACT FILE\nCELS\n*END STEP\n", "静力分析步"},
        {"ct_file_cels_frequency.inp", "*STEP\n*FREQUENCY\n1\n"
         "*CONTACT FILE\nCELS\n*END STEP\n", "静力分析步"},
        {"ct_file_cels_empty.inp", "*STEP\n*STATIC\n*CONTACT FILE\n"
         "*END STEP\n", "缺少输出分量行"},
        {"ct_file_cels_dup.inp", "*STEP\n*STATIC\n*CONTACT FILE\nCELS\n"
         "*CONTACT FILE\nCDISP\n*END STEP\n", "重复定义"},
        {"ct_file_cels_nset.inp", "*STEP\n*STATIC\n*CONTACT FILE,"
         "NSET=NOPE\nCELS\n*END STEP\n", "不存在的节点集合"},
        {"ct_file_cels_output.inp", "*STEP\n*STATIC\n*CONTACT FILE,"
         "OUTPUT=2D\nCELS\n*END STEP\n", "OUTPUT=3D"},
        {"ct_file_cels_outside.inp", "*CONTACT FILE\nCELS\n"
         "*STEP\n*STATIC\n*END STEP\n", "静力分析步"}
    };
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int i;
    int status;

    for (i = 0; i < (int)(sizeof(positive) / sizeof(positive[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_totals_base,
                         positive[i].step) < (int)sizeof(text),
                "构造 CONTACT FILE CELS 正例失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("contact_file_cels_positive.inp", text,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.contact_file_cdisp == positive[i].cdisp &&
                  spec.contact_file_cstress == positive[i].cstress &&
                  spec.contact_file_cels == positive[i].cels,
              "*CONTACT FILE 的 CELS 标志应与 CDISP/CSTRESS 组合正确保存");
        if (i == 4) {
            CHECK(fabs(spec.contact_file_frequency - 2.0) < 1.0e-12 &&
                      strcmp(spec.contact_file_nset, "NSLAV") == 0,
                  "*CONTACT FILE 的频率和 NSET 过滤应与 CELS 组合保存");
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < (int)(sizeof(errors) / sizeof(errors[0])); ++i) {
        REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_totals_base,
                         errors[i].step) < (int)sizeof(text),
                "构造 CONTACT FILE CELS 错误输入失败");
        expect_parse_failure(errors[i].name, text, errors[i].needle);
    }
    {
        static const char *const no_pair =
            "*STEP\n*STATIC\n*CONTACT FILE\nCELS\n*END STEP\n";
        char no_pair_text[8192];
        const char *cut = strstr(contact_totals_base, "*CONTACT PAIR");
        size_t prefix;

        REQUIRE(cut != NULL, "基础模型应包含接触对定义");
        prefix = (size_t)(cut - contact_totals_base);
        REQUIRE(snprintf(no_pair_text, sizeof(no_pair_text), "%.*s%s",
                         (int)prefix, contact_totals_base,
                         no_pair) < (int)sizeof(no_pair_text),
                "构造无接触对 CONTACT FILE CELS 输入失败");
        expect_parse_failure("ct_file_cels_no_pair.inp", no_pair_text,
                             "需要定义 *CONTACT PAIR");
    }
}

/*
 * 检查接触打印 TOTALS 模式与 *CONTACT FILE,CELS 在预载快照和第二分析步
 * 复位中的生命周期：预载打印快照保存 TOTALS 模式，第二分析步开始时
 * TOTALS 模式与接触文件 CELS 请求均复位。
 */
void test_contact_totals_lifecycle(void)
{
    static const char *const input =
        "*STEP\n*STATIC\n"
        "*CONTACT PRINT,FREQUENCY=0,TOTALS=ONLY\n"
        "CELS,CNUM,CF\n"
        "*CONTACT FILE,FREQUENCY=0\n"
        "CELS\n"
        "*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", contact_totals_truss,
                     input) < (int)sizeof(text),
            "构造 TOTALS 生命周期输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("contact_totals_lifecycle.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.preload_print.contact_print_cels == 1 &&
              spec.preload_print.contact_print_cnum == 1 &&
              spec.preload_print.contact_print_cf == 1 &&
              spec.preload_print.contact_print_totals == 2 &&
              spec.preload_print.contact_print_frequency == 0.0,
          "预载快照应复制 TOTALS 模式及阶段69接触打印标志");
    CHECK(spec.contact_print_totals == 0 &&
              spec.contact_file_cels == 0 &&
              spec.contact_print_cels == 0 &&
              spec.contact_print_frequency == 1.0 &&
              spec.contact_file_frequency == 1.0,
          "第二分析步开始时应复位 TOTALS 模式与接触文件 CELS 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
