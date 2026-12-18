#include "test_core_common.h"

/*
 * 阶段137 *INITIAL CONDITIONS,TYPE=PLASTIC STRAIN 与
 * *INITIAL STRAIN INCREASE 解析及错误边界测试。
 */
#define S137_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n2,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n"
#define S137_MAT                                                              \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"                               \
    "*MATERIAL,NAME=M2\n*ELASTIC\n500.,0.3\n"                                \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S137_STEP1 "*STEP\n*STATIC\n*CLOAD\nNLEFT,1,0.\n*END STEP\n"
#define S137_STEP2 "*STEP\n*STATIC\n"

/* 检查两种 TYPE 写法、多行多积分点/多单元、重复覆盖与两步增量解析。 */
void test_stage137_initial_strain_parser_positive(void)
{
    static const char *const text =
        S137_MESH S137_MAT
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,0.01,0.02,0.03,0.04,0.05,0.06\n"
        "1,1,0.1,0.2,0.3,0.4,0.5,0.6\n"
        "1,8,0,0,0,0,0,0\n"
        "2,1,0.2,0.3,0.4,0.5,0.6,0.7\n"
        "*INITIAL CONDITIONS,TYPE=PLASTICSTRAIN\n"
        "1,2,0,0,0,0,0,0\n"
        S137_STEP1 S137_STEP2
        "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n"
        "*INITIAL STRAIN INCREASE\n"
        "1,1,0.001,0.002,0.003,0.004,0.005,0.006\n"
        "1,1,-0.0005,0,0,0,0,0\n"
        "2,8,0.01,0,0,0,0,0\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    double values[6];
    double dense[8 * 6];
    int nonzero = -1;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage137_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.initial_plastic_strain_defined == 1 &&
              model.initial_plastic_strain_count == 4,
          "重复定义覆盖后应保存 4 条初始塑性应变记录");
    CHECK(ccx_model_get_initial_plastic_strain(&model, 0, 0, values) == 1 &&
              fabs(values[0] - 0.1) < 1e-15 &&
              fabs(values[5] - 0.6) < 1e-15,
          "同一单元/积分点后定义应覆盖前定义");
    CHECK(ccx_model_get_initial_plastic_strain(&model, 1, 0, values) == 1 &&
              fabs(values[0] - 0.2) < 1e-15,
          "多单元初始塑性应变应按单元分别保存");
    CHECK(ccx_model_get_initial_plastic_strain(&model, 0, 3, values) == 0,
          "未定义积分点应视为零");
    CHECK(ccx_model_element_initial_plastic_strain(
              &model, 0, 8, dense, &nonzero) == CCX_OK && nonzero == 1 &&
              fabs(dense[0] - 0.1) < 1e-15 &&
              fabs(dense[4] - 0.5 * 2.0) < 1e-15,
          "稠密提取应保留张量剪应变到工程剪应变的 2 倍换算");
    CHECK(spec.initial_strain_increase_count == 3 &&
              spec.initial_strain_increases[0].element_index == 0 &&
              spec.initial_strain_increases[0].integration_point == 0 &&
              fabs(spec.initial_strain_increases[1].values[0] + 0.0005) <
                  1e-15,
          "第二线性静力步增量记录应按输入行保存");
    CHECK(spec.static_two_step == 1 && spec.solid_section_change_count == 1,
          "初始应变增量与 *CHANGE SOLID SECTION 应可同时解析");
    CHECK(ccx_model_get_initial_plastic_strain(&model, 0, 0, values) == 1 &&
              fabs(values[0] - 0.1) < 1e-15,
          "解析增量不应修改模型原始初始塑性应变");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查初始塑性应变和增量的位置、选项、字段、单元和积分点错误边界。 */
void test_stage137_initial_strain_parser_errors(void)
{
    typedef struct S137ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S137ErrorCase;
    static const S137ErrorCase cases[] = {
        {"stage137_ic_in_step.inp",
         S137_MESH S137_MAT "*STEP\n*STATIC\n"
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n*END STEP\n",
         "必须位于 *STEP 之前"},
        {"stage137_ic_option.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN,FOO=1\n"
         "1,1,0,0,0,0,0,0\n" S137_STEP1, "不支持选项"},
        {"stage137_ic_fields.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "1,1,0,0,0,0,0\n" S137_STEP1, "六个应变分量"},
        {"stage137_ic_nonfinite.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "1,1,nan,0,0,0,0,0\n" S137_STEP1, "有限数"},
        {"stage137_ic_unknown_element.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "99,1,0,0,0,0,0,0\n" S137_STEP1, "不存在的单元"},
        {"stage137_ic_ip_zero.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "1,0,0,0,0,0,0,0\n" S137_STEP1, "积分点号必须"},
        {"stage137_ic_ip_high.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "1,9,0,0,0,0,0,0\n" S137_STEP1, "积分点号超出"},
        {"stage137_ic_missing_data.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n" S137_STEP1,
         "缺少数据行"},
        {"stage137_ic_shell.inp",
         S137_MESH S137_MAT
         "*ELEMENT,TYPE=S8R,ELSET=ES\n3,1,2,3,4,5,6,7,8\n"
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "3,1,0,0,0,0,0,0\n" S137_STEP1, "三维实体"},
        {"stage137_ic_c3d8i.inp",
         S137_MESH S137_MAT
         "*ELEMENT,TYPE=C3D8I,ELSET=EI\n3,1,2,3,4,5,6,7,8\n"
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
         "3,1,0,0,0,0,0,0\n" S137_STEP1, "C3D8I"},
        {"stage137_inc_outside_step.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         "*INITIAL STRAIN INCREASE\n1,1,0,0,0,0,0,0\n" S137_STEP1,
         "必须位于未结束的 *STEP 内"},
        {"stage137_inc_first_step.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         "*STEP\n*STATIC\n*INITIAL STRAIN INCREASE\n"
         "1,1,0,0,0,0,0,0\n*END STEP\n", "第二线性静力分析步"},
        {"stage137_inc_no_initial.inp",
         S137_MESH S137_MAT S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n1,1,0,0,0,0,0,0\n*END STEP\n",
         "需要前置"},
        {"stage137_inc_option.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE,FOO=1\n1,1,0,0,0,0,0,0\n*END STEP\n",
         "不支持选项"},
        {"stage137_inc_fields.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n1,1,0,0,0,0,0\n*END STEP\n",
         "六个应变分量"},
        {"stage137_inc_unknown_element.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n99,1,0,0,0,0,0,0\n*END STEP\n",
         "不存在的单元"},
        {"stage137_inc_ip_high.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n1,9,0,0,0,0,0,0\n*END STEP\n",
         "积分点号超出"},
        {"stage137_inc_nonfinite.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n1,1,inf,0,0,0,0,0\n*END STEP\n",
         "有限数"},
        {"stage137_inc_missing_data.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         S137_STEP1 S137_STEP2
         "*INITIAL STRAIN INCREASE\n*END STEP\n", "缺少数据行"},
        {"stage137_inc_dynamic.inp",
         S137_MESH S137_MAT
         "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n1,1,0,0,0,0,0,0\n"
         "*STEP\n*DYNAMIC\n1.,1.\n*INITIAL STRAIN INCREASE\n"
         "1,1,0,0,0,0,0,0\n*END STEP\n", "第二线性静力分析步"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
