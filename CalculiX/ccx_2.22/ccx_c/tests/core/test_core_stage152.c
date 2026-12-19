#include "test_core_common.h"

/*
 * 阶段152：空 *EL FILE 兼容、*DYNAMIC 最小/最大增量 0 默认语义与
 * *NODE FILE,GLOBAL=YES,OUTPUT=2D 解析正例。
 */
void test_stage152_output_compat_positive(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const boxprofile_like =
        "*STEP\n*STATIC\n*EL FILE\nS\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*NODE FILE\nU\n*EL FILE\n*END STEP\n";
    static const char *const dynamic_zero =
        "*STEP\n*DYNAMIC\n0.01,0.1,0,0\n"
        "*NODE FILE,GLOBAL=YES,OUTPUT=2D,FREQUENCY=10\nU,V\n*END STEP\n";
    char text[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                     boxprofile_like) < (int)sizeof(text),
            "构造频率步空 EL FILE 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage152_freq_empty_el.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_frequency && spec.node_file_u && !spec.el_file_s &&
              !spec.el_file_e && !spec.el_file_me && spec.el_file_frequency == 1,
          "频率步空 *EL FILE 应接受且不残留上一分析步分量标志");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, dynamic_zero) <
                (int)sizeof(text),
            "构造动力零增量与 NODE FILE GLOBAL 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage152_dynamic_zero.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(spec.dynamic_initial_increment - 0.01) < 1.0e-14 &&
              fabs(spec.dynamic_min_increment - 1.0e-11) < 1.0e-20 &&
              fabs(spec.dynamic_max_increment - 0.1) < 1.0e-14 &&
              spec.node_file_u && spec.node_file_v &&
              spec.node_file_frequency == 10,
          "DYNAMIC 最小/最大增量 0 应按旧程序取默认且 NODE FILE GLOBAL=YES 接受");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 阶段152反例：仅 NOE 的 EL FILE 仍需分量；EL FILE GLOBAL 仍拒绝；
 * NODE FILE GLOBAL=NO/非法值/空值拒绝；DYNAMIC 负增量与逆序拒绝。
 */
void test_stage152_output_compat_errors(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const el_noe =
        "*STEP\n*STATIC\n*EL FILE\nNOE\n*END STEP\n";
    static const char *const el_global =
        "*STEP\n*STATIC\n*EL FILE,GLOBAL=YES\nS\n*END STEP\n";
    static const char *const node_global_no =
        "*STEP\n*STATIC\n*NODE FILE,GLOBAL=NO\nU\n*END STEP\n";
    static const char *const node_global_bad =
        "*STEP\n*STATIC\n*NODE FILE,GLOBAL=MAYBE\nU\n*END STEP\n";
    static const char *const node_global_empty =
        "*STEP\n*STATIC\n*NODE FILE,GLOBAL=\nU\n*END STEP\n";
    static const char *const dynamic_neg_min =
        "*STEP\n*DYNAMIC\n0.1,1.,-0.1,1.\n*END STEP\n";
    static const char *const dynamic_neg_max =
        "*STEP\n*DYNAMIC\n0.1,1.,0.1,-1.\n*END STEP\n";
    static const char *const dynamic_reverse =
        "*STEP\n*DYNAMIC\n0.1,1.,0.5,0.2\n*END STEP\n";
    char text[2048];

    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, el_noe) <
                (int)sizeof(text),
            "构造仅 NOE 的 EL FILE 输入失败");
    expect_parse_failure("stage152_el_noe.inp", text, "输出项");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, el_global) <
                (int)sizeof(text),
            "构造 EL FILE GLOBAL 输入失败");
    expect_parse_failure("stage152_el_global.inp", text, "不支持选项 GLOBAL");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, node_global_no) <
                (int)sizeof(text),
            "构造 NODE FILE GLOBAL=NO 输入失败");
    expect_parse_failure("stage152_node_global_no.inp", text, "暂未实现");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base, node_global_bad) <
                (int)sizeof(text),
            "构造 NODE FILE GLOBAL 非法值输入失败");
    expect_parse_failure("stage152_node_global_bad.inp", text,
                         "仅支持 YES 或 NO");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                     node_global_empty) < (int)sizeof(text),
            "构造 NODE FILE GLOBAL 空值输入失败");
    expect_parse_failure("stage152_node_global_empty.inp", text, "名称=值");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                     dynamic_neg_min) < (int)sizeof(text),
            "构造 DYNAMIC 负最小增量输入失败");
    expect_parse_failure("stage152_dyn_neg_min.inp", text, "非负");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                     dynamic_neg_max) < (int)sizeof(text),
            "构造 DYNAMIC 负最大增量输入失败");
    expect_parse_failure("stage152_dyn_neg_max.inp", text, "非负");
    REQUIRE(snprintf(text, sizeof(text), "%s%s", base,
                     dynamic_reverse) < (int)sizeof(text),
            "构造 DYNAMIC 逆序增量输入失败");
    expect_parse_failure("stage152_dyn_reverse.inp", text, "不能大于");
}
