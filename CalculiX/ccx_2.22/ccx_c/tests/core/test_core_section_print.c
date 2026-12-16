#include "test_core_common.h"

/*
 * *SECTION PRINT 解析测试使用的基础模型：单个 C3D8 立方体及顶/底两个
 * 单元面表面 S1（顶面 S2）和 S2（底面 S1）。
 */
static const char *const section_print_base =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
    "*SURFACE,NAME=S1\nEALL,S2\n"
    "*SURFACE,NAME=S2\nEALL,S1\n";

/*
 * 解析一个由基础模型与附加文本拼接得到的输入，并检查是否成功。
 * name：测试文件名；extra：*STEP 前附加文本，可为空；step：分析步文本；
 * expect_success：1 表示应解析成功，0 表示应失败；
 * needle：失败时错误信息需包含的文本，成功时忽略；
 * spec_out：成功时输出解析后的分析请求，失败时忽略；model_out、error_out
 * 必须由调用方初始化和释放。
 * 返回值：无；通过断言记录检查结果。
 */
static void check_section_print_parse(const char *name, const char *extra,
                                      const char *step, int expect_success,
                                      const char *needle,
                                      CcxModel *model_out,
                                      CcxAnalysisSpec *spec_out,
                                      CcxError *error_out)
{
    char text[8192];
    int length;
    int status;

    length = snprintf(text, sizeof(text), "%s%s%s", section_print_base,
                      extra, step);
    REQUIRE(length > 0 && (size_t)length < sizeof(text),
            "构造 *SECTION PRINT 测试输入失败");
    ccx_error_init(error_out);
    ccx_model_init(model_out);
    ccx_analysis_spec_init(spec_out);
    status = parse_text_case(name, text, model_out, spec_out, error_out);
    if (expect_success) {
        REQUIRE(status == CCX_OK, error_out->message);
        CHECK(1, "*SECTION PRINT 正例解析成功");
    } else {
        CHECK(status != CCX_OK, "*SECTION PRINT 错误输入应被拒绝");
        if (status != CCX_OK && needle != NULL) {
            CHECK(strstr(error_out->message, needle) != NULL,
                  "*SECTION PRINT 错误信息应指出具体问题");
        }
    }
}

/*
 * 检查 *SECTION PRINT 的正例解析：必填选项、大小写不敏感、SOF/SOM/
 * SOAREA 标签映射、多请求按出现顺序保存、别名以及与节点/单元输出共存。
 */
void test_section_print_parser_positive(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int surface_s1;
    ccx_int surface_s2;
    const char *steps[6];
    int i;
    int status;

    check_section_print_parse(
        "section_positive_basic.inp", "",
        "*STEP\n*STATIC\n"
        "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF,SOM\n"
        "*END STEP\n", 1, NULL, &model, &spec, &error);
    surface_s1 = ccx_model_find_surface(&model, "S1");
    CHECK(spec.section_print_count == 1, "应登记一条 *SECTION PRINT 请求");
    if (spec.section_print_count == 1) {
        CHECK(strcmp(spec.section_prints[0].name, "SP1") == 0,
              "应保存 NAME 输出名");
        CHECK(strcmp(spec.section_prints[0].surface, "S1") == 0,
              "应保存 SURFACE 表面名");
        CHECK(spec.section_prints[0].surface_index == surface_s1,
              "应保存解析得到的表面索引");
        CHECK(spec.section_prints[0].sof == 1 &&
                  spec.section_prints[0].som == 1,
              "SOF 与 SOM 标志应同时保存");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    steps[0] = "*STEP\n*STATIC\n"
               "*section print,surface=s1,name=sp1\nsof,som\n*END STEP\n";
    steps[1] = "*STEP\n*STATIC\n"
               "*SECTION PRINT,SURFACE=S1,NAME=SPAREA\nSOAREA\n*END STEP\n";
    steps[2] = "*STEP\n*STATIC\n"
               "*SECTION PRINT,SURFACE=S1,NAME=SPSOM\nSOM\n*END STEP\n";
    steps[3] = "*STEP\n*STATIC\n"
               "*SECTION PRINT,SURFACE=S1,NAME=SPSOF\nSOF\n*END STEP\n";
    steps[4] = "*STEP\n*STATIC\n"
               "*SECTIONPRINT,SURFACE=S1,NAME=SPALIAS\nSOF\n*END STEP\n";
    steps[5] = "*STEP\n*STATIC\n"
               "*NODE PRINT,NSET=NALL\nU\n"
               "*EL PRINT,ELSET=EALL\nS\n"
               "*NODE FILE\nU\n"
               "*SECTION PRINT,SURFACE=S2,NAME=SP2\nSOF,SOM\n"
               "*END STEP\n";
    for (i = 0; i < 6; ++i) {
        char name[64];

        snprintf(name, sizeof(name), "section_positive_%d.inp", i);
        check_section_print_parse(name, "", steps[i], 1, NULL, &model,
                                  &spec, &error);
        if (i == 0) {
            CHECK(spec.section_print_count == 1 &&
                      strcmp(spec.section_prints[0].name, "sp1") == 0 &&
                      spec.section_prints[0].sof == 1 &&
                      spec.section_prints[0].som == 1,
                  "小写关键字/选项/标签应大小写不敏感解析");
        } else if (i == 1) {
            CHECK(spec.section_print_count == 1 &&
                      spec.section_prints[0].sof == 1 &&
                      spec.section_prints[0].som == 0,
                  "SOAREA 应按旧程序映射为 SOF 统计输出");
        } else if (i == 2) {
            CHECK(spec.section_print_count == 1 &&
                      spec.section_prints[0].sof == 0 &&
                      spec.section_prints[0].som == 1,
                  "SOM 单独请求应设置 som 标志");
        } else if (i == 3) {
            CHECK(spec.section_print_count == 1 &&
                      spec.section_prints[0].sof == 1 &&
                      spec.section_prints[0].som == 0,
                  "SOF 单独请求应设置 sof 标志");
        } else if (i == 4) {
            CHECK(spec.section_print_count == 1 &&
                      strcmp(spec.section_prints[0].name, "SPALIAS") == 0,
                  "无空格别名 *SECTIONPRINT 应被接受");
        } else if (i == 5) {
            CHECK(spec.section_print_count == 1 &&
                      spec.node_print_u == 1 && spec.el_print_s == 1 &&
                      spec.node_file_u == 1,
                  "*SECTION PRINT 应与节点/单元打印与文件请求共存");
        }
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 多请求按出现顺序保存。 */
    check_section_print_parse(
        "section_positive_multi.inp", "",
        "*STEP\n*STATIC\n"
        "*SECTION PRINT,SURFACE=S2,NAME=SECOND_FIRST\nSOF\n"
        "*SECTION PRINT,SURFACE=S1,NAME=SECOND_SECOND\nSOM\n"
        "*END STEP\n", 1, NULL, &model, &spec, &error);
    surface_s1 = ccx_model_find_surface(&model, "S1");
    surface_s2 = ccx_model_find_surface(&model, "S2");
    CHECK(spec.section_print_count == 2,
          "同一分析步应允许两个不同 NAME/SURFACE 的 *SECTION PRINT");
    if (spec.section_print_count == 2) {
        CHECK(strcmp(spec.section_prints[0].name, "SECOND_FIRST") == 0 &&
                  spec.section_prints[0].surface_index == surface_s2 &&
                  spec.section_prints[0].sof == 1 &&
                  spec.section_prints[0].som == 0,
              "第一请求的名称、表面和标签应保持");
        CHECK(strcmp(spec.section_prints[1].name, "SECOND_SECOND") == 0 &&
                  spec.section_prints[1].surface_index == surface_s1 &&
                  spec.section_prints[1].sof == 0 &&
                  spec.section_prints[1].som == 1,
              "第二请求应按出现顺序保存");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 复用接触表面并与其他结果输出请求共存。 */
    {
        static const char *const contact_base =
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "*NSET,NSET=NSLAV\n5,6,7,8\n"
            "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
            "*SURFACE,NAME=S1\nEALL,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
            "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
            "SSLAV,S1\n"
            "*SURFACE INTERACTION,NAME=SI1\n"
            "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
            "*STEP\n*STATIC\n"
            "*CONTACT FILE\nCDISP\n"
            "*CONTACT PRINT\nCDIS\n"
            "*EL PRINT\nS\n"
            "*EL FILE\nS\n"
            "*SECTION PRINT,SURFACE=S1,NAME=SP_CONTACT\nSOF,SOM\n"
            "*END STEP\n";
        char text[8192];

        REQUIRE(snprintf(text, sizeof(text), "%s", contact_base) <
                    (int)sizeof(text),
                "构造接触表面共存输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("sp_contact_coexist.inp", text, &model,
                                 &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(spec.section_print_count == 1 &&
                  spec.contact_file_cdisp == 1 &&
                  spec.contact_print_cdis == 1 &&
                  spec.el_print_s == 1 && spec.el_file_s == 1,
              "*SECTION PRINT 应复用接触面并与接触/单元输出请求共存");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 *SECTION PRINT 的错误边界：选项缺失/未知/重复、空数据行与未知
 * 标签、步外与非静力分析拒绝、表面不存在/非单元面/非三维实体、无效面
 * 编号以及含 *SECTION PRINT 的预载步拒绝。
 */
void test_section_print_parser_errors(void)
{
    static const struct {
        const char *name;
        const char *extra;
        const char *step;
        const char *needle;
    } cases[] = {
        {"sp_missing_name.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1\nSOF\n*END STEP\n",
         "NAME"},
        {"sp_missing_surface.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,NAME=SP1\nSOF\n*END STEP\n",
         "SURFACE"},
        {"sp_empty_name.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=\nSOF\n"
         "*END STEP\n", "名称=值"},
        {"sp_empty_surface.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=,NAME=SP1\nSOF\n"
         "*END STEP\n", "名称=值"},
        {"sp_unknown_option.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1,TOTALS=YES\nSOF\n"
         "*END STEP\n", "不支持选项"},
        {"sp_frequency_option.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1,FREQUENCY=2\nSOF\n"
         "*END STEP\n", "不支持选项"},
        {"sp_timepoints_option.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1,TIME POINTS=TP\nSOF\n"
         "*END STEP\n", "不支持选项"},
        {"sp_dup_option.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,SURFACE=S1,NAME=SP1\nSOF\n"
         "*END STEP\n", "重复"},
        {"sp_dup_name.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n"
         "*SECTION PRINT,SURFACE=S2,NAME=SP1\nSOM\n"
         "*END STEP\n", "NAME 重复"},
        {"sp_dup_surface.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP2\nSOM\n"
         "*END STEP\n", "SURFACE 重复"},
        {"sp_missing_data.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n"
         "*END STEP\n", "缺少输出分量行"},
        {"sp_unknown_label.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n"
         "SOF,FOO\n*END STEP\n", "不支持输出标签"},
        {"sp_drag_label.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n"
         "DRAG\n*END STEP\n", "DRAG"},
        {"sp_flux_label.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n"
         "FLUX\n*END STEP\n", "FLUX"},
        {"sp_outside_step.inp", "",
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n"
         "*STEP\n*STATIC\n*END STEP\n", "静力分析步"},
        {"sp_dynamic.inp", "",
         "*STEP\n*DYNAMIC\n0.1,1.\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n*END STEP\n",
         "静力分析步"},
        {"sp_frequency.inp", "",
         "*STEP\n*FREQUENCY\n1\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n*END STEP\n",
         "静力分析步"},
        {"sp_buckle.inp", "",
         "*STEP\n*BUCKLE\n1\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n*END STEP\n",
         "静力分析步"},
        {"sp_steady.inp", "",
         "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
         "*STEP\n*STEADY STATE DYNAMICS\n1.,2.,2\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n*END STEP\n",
         "静力分析步"},
        {"sp_missing_surface_ref.inp", "",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=NOPE,NAME=SP1\n"
         "SOF\n*END STEP\n", "不存在"},
        {"sp_node_surface.inp",
         "*SURFACE,NAME=NS,TYPE=NODE\n1\n",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=NS,NAME=SP1\n"
         "SOF\n*END STEP\n", "ELEMENT"},
        {"sp_shell_surface.inp",
         "*ELEMENT,TYPE=S4,ELSET=SHEL\n2,1,2,3,4\n"
         "*SURFACE,NAME=SS\nSHEL,S1\n",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=SS,NAME=SP1\n"
         "SOF\n*END STEP\n", "三维实体"},
        {"sp_2d_surface.inp",
         "*ELEMENT,TYPE=CPS4,ELSET=QUAD2\n2,1,2,3,4\n"
         "*SURFACE,NAME=QS\nQUAD2,S2\n",
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=QS,NAME=SP1\n"
         "SOF\n*END STEP\n", "三维实体"},
        {"sp_invalid_face.inp", "",
         "*SURFACE,NAME=BAD\nEALL,S7\n"
         "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=BAD,NAME=SP1\n"
         "SOF\n*END STEP\n", "面编号"},
        {"sp_preload.inp", "",
         "*STEP\n*STATIC\n"
         "*SECTION PRINT,SURFACE=S1,NAME=SP1\nSOF\n*END STEP\n"
         "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n", "SECTION PRINT"}
    };
    size_t i;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        check_section_print_parse(cases[i].name, cases[i].extra,
                                  cases[i].step, 0, cases[i].needle,
                                  &model, &spec, &error);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    /* 仅含空分隔符的数据行应报空数据行错误。 */
    check_section_print_parse(
        "sp_empty_row.inp", "",
        "*STEP\n*STATIC\n*SECTION PRINT,SURFACE=S1,NAME=SP1\n,\n"
        "*END STEP\n", 0, "数据行为空", &model, &spec, &error);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *SECTION PRINT 请求数组的接口生命周期、重复定义错误、释放以及
 * 新分析步开始时对请求的清空复位。
 */
void test_section_print_lifecycle(void)
{
    CcxAnalysisSpec spec;
    CcxError error;
    CcxModel model;
    int status;

    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP1", "S1", 0, 1, 0, &error);
    CHECK(status == CCX_OK && spec.section_print_count == 1,
          "分析请求接口应追加截面打印请求");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP1", "S2", 1, 1, 0, &error);
    CHECK(status != CCX_OK && strstr(error.message, "NAME 重复") != NULL,
          "重复 NAME 应明确报错");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP2", "S1", 0, 0, 1, &error);
    CHECK(status != CCX_OK && strstr(error.message, "SURFACE 重复") != NULL,
          "重复 SURFACE 应明确报错");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "", "S1", 0, 1, 0, &error);
    CHECK(status != CCX_OK, "空 NAME 应被接口拒绝");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP3", "S1", -1, 1, 0, &error);
    CHECK(status != CCX_OK, "负表面索引应被接口拒绝");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP2", "S2", 1, 0, 1, &error);
    CHECK(status == CCX_OK && spec.section_print_count == 2,
          "不同 NAME/SURFACE 的请求应追加成功");
    ccx_analysis_spec_clear_section_prints(&spec);
    CHECK(spec.section_print_count == 0 && spec.section_prints == NULL &&
              spec.section_print_capacity == 0,
          "清空接口应复位全部截面打印请求字段");
    ccx_error_init(&error);
    status = ccx_analysis_spec_add_section_print(
        &spec, "SP2", "S2", 1, 0, 1, &error);
    CHECK(status == CCX_OK && spec.section_print_count == 1,
          "清空后应可重新追加截面打印请求");
    ccx_analysis_spec_free(&spec);
    CHECK(spec.section_print_count == 0 && spec.section_prints == NULL,
          "释放分析请求应清空截面打印请求数组");

    /* 预载快照不含截面打印请求时，静力步后接第二分析步仍被明确拒绝。 */
    {
        static const char *const preload_reject =
            "*STEP\n*STATIC\n"
            "*SECTION PRINT,SURFACE=S1,NAME=SP_PRE\nSOM\n*END STEP\n"
            "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n";
        char text[8192];
        int length;

        length = snprintf(text, sizeof(text), "%s%s", section_print_base,
                          preload_reject);
        REQUIRE(length > 0 && (size_t)length < sizeof(text),
                "构造预载拒绝输入失败");
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        status = parse_text_case("sp_preload.inp", text, &model, &spec,
                                 &error);
        CHECK(status != CCX_OK && strstr(error.message, "SECTION PRINT") != NULL,
              "含 *SECTION PRINT 的预载步接续第二分析步应明确拒绝");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
