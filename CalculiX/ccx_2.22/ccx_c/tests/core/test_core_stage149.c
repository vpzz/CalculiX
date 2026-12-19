#include "test_core_common.h"

/*
 * 阶段149 *INITIAL CONDITIONS,TYPE=STRESS 初始残余应力解析与错误边界测试。
 */
#define S149_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n2,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n"
#define S149_MAT                                                              \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"                               \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S149_STEP "*STEP\n*STATIC\n*END STEP\n"

/*
 * 检查大小写、多行多单元多积分点、重复覆盖、零/负值和稠密提取。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage149_initial_stress_parser_positive(void)
{
    static const char *const text =
        S149_MESH S149_MAT
        "*INITIAL CONDITIONS,TYPE=STRESS\n"
        "1,1,-100.,-50.,-25.,10.,5.,2.\n"
        "1,1,-200.,-60.,-30.,11.,6.,3.\n"
        "1,8,0,0,0,0,0,0\n"
        "2,1,12.5,-7.5,0,0,0,0\n"
        "*initial conditions,type=stress\n"
        "1,2,1,2,3,4,5,6\n"
        S149_STEP;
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
    status = parse_text_case("stage149_positive.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.initial_stress_defined == 1 &&
              model.initial_stress_count == 4,
          "重复覆盖后应保存 4 条初始应力记录");
    CHECK(model.initial_plastic_strain_defined == 0 &&
              model.initial_plastic_strain_count == 0,
          "初始应力解析不应设置初始塑性应变标志");
    CHECK(ccx_model_get_initial_stress(&model, 0, 0, values) == 1 &&
              fabs(values[0] + 200.0) < 1e-15 &&
              fabs(values[3] - 11.0) < 1e-15 &&
              fabs(values[5] - 3.0) < 1e-15,
          "同一单元/积分点后定义应覆盖前定义");
    CHECK(ccx_model_get_initial_stress(&model, 1, 0, values) == 1 &&
              fabs(values[0] - 12.5) < 1e-15 &&
              fabs(values[1] + 7.5) < 1e-15,
          "多单元初始应力应按单元分别保存");
    CHECK(ccx_model_get_initial_stress(&model, 0, 3, values) == 0,
          "未定义积分点应视为零");
    CHECK(ccx_model_element_initial_stress(&model, 0, 8, dense, &nonzero) ==
              CCX_OK &&
              nonzero == 1 && fabs(dense[0] + 200.0) < 1e-15 &&
              fabs(dense[4] - 6.0) < 1e-15 &&
              fabs(dense[7 * 6]) < 1e-15 &&
              fabs(dense[1 * 6 + 5] - 6.0) < 1e-15,
          "稠密提取应保留各分量且不缩放剪应力");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查初始应力与初始塑性应变共存时解析成功但分析校验明确拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage149_initial_stress_plastic_conflict(void)
{
    static const char *const text =
        S149_MESH S149_MAT
        "*INITIAL CONDITIONS,TYPE=STRESS\n1,1,-100.,0,0,0,0,0\n"
        "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,0.01,0,0,0,0,0\n"
        S149_STEP;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage149_conflict.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.initial_stress_count == 1 &&
              model.initial_plastic_strain_count == 1,
          "初始应力与初始塑性应变应分别保存");
    status = ccx_analysis_validate_initial_stress(&model, &spec, &error);
    CHECK(status != CCX_OK && strstr(error.message, "初始应力") != NULL &&
              strstr(error.message, "初始塑性应变") != NULL,
          "初始应力与初始塑性应变共存应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查初始应力的位置、选项、字段、单元、积分点与数值错误边界。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
void test_stage149_initial_stress_parser_errors(void)
{
    typedef struct S149ErrorCase {
        const char *name;
        const char *text;
        const char *token;
    } S149ErrorCase;
    static const S149ErrorCase cases[] = {
        {"stage149_in_step.inp",
         S149_MESH S149_MAT "*STEP\n*STATIC\n"
         "*INITIAL CONDITIONS,TYPE=STRESS\n1,1,0,0,0,0,0,0\n*END STEP\n",
         "必须位于 *STEP 之前"},
        {"stage149_user.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS,USER\n" S149_STEP, "尚未支持"},
        {"stage149_option.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS,FOO=1\n"
         "1,1,0,0,0,0,0,0\n" S149_STEP, "不支持选项"},
        {"stage149_fields.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "1,1,0,0,0,0,0\n" S149_STEP, "六个应力分量"},
        {"stage149_nonfinite.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "1,1,nan,0,0,0,0,0\n" S149_STEP, "有限数"},
        {"stage149_unknown_element.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "99,1,0,0,0,0,0,0\n" S149_STEP, "不存在的单元"},
        {"stage149_ip_zero.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "1,0,0,0,0,0,0,0\n" S149_STEP, "积分点号必须"},
        {"stage149_ip_high.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "1,9,0,0,0,0,0,0\n" S149_STEP, "积分点号超出"},
        {"stage149_missing_data.inp",
         S149_MESH S149_MAT
         "*INITIAL CONDITIONS,TYPE=STRESS\n" S149_STEP,
         "缺少数据行"},
        {"stage149_shell.inp",
         S149_MESH S149_MAT
         "*ELEMENT,TYPE=S8R,ELSET=ES\n3,1,2,3,4,5,6,7,8\n"
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "3,1,0,0,0,0,0,0\n" S149_STEP, "三维实体"},
        {"stage149_c3d8i.inp",
         S149_MESH S149_MAT
         "*ELEMENT,TYPE=C3D8I,ELSET=EI\n3,1,2,3,4,5,6,7,8\n"
         "*INITIAL CONDITIONS,TYPE=STRESS\n"
         "3,1,0,0,0,0,0,0\n" S149_STEP, "C3D8I"}
    };
    size_t i;

    for (i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        expect_parse_failure(cases[i].name, cases[i].text, cases[i].token);
    }
}
