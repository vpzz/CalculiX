#include "test_core_common.h"

/*
 * 构造阶段114 *VISCO 解析测试输入文本。
 * text、size：输出缓冲区与大小；material：材料块；step：分析步与结束文本。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int s114_build(char *text, size_t size, const char *material,
                      const char *step)
{
    int used = snprintf(
        text, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "%s"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,3\n4,2,2\n",
        material);
    int length;

    if (used < 0 || (size_t)used >= size) {
        return 0;
    }
    length = snprintf(text + used, size - (size_t)used, "%s", step);
    return length >= 0 && (size_t)length < size - (size_t)used;
}

/*
 * 测试 *VISCO 关键字解析、选项校验、组合材料解析和 PE 输出别名。
 * 覆盖 CETOL/DIRECT/SOLVER 正例、无数据行默认值、非法选项与数值、步外位置、
 * 与 *STATIC 冲突、*PLASTIC+*CREEP 共存、Johnson-Cook/超弹性组合拒绝及
 * 纯塑性零屈服继续拒绝；检查解析后的分析请求字段与材料标记。
 */
void test_stage114_visco_parser(void)
{
    static const char *const combo =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n5.,0.\n6.,0.1\n*CREEP\n1.e-3,1.\n";
    static const char *const zero_yield =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n0.,0.\n*CREEP\n1.e-3,1.\n";
    static const char *const zero_plastic =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*PLASTIC\n0.,0.\n";
    static const char *const jc_creep =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC,HARDENING=JOHNSON COOK\n200.,300.,0.5,1.\n"
        "*CREEP\n1.e-3,1.\n";
    static const char *const hyper_creep =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*CREEP\n1.e-3,1.\n";
    static const char *const visco_ok =
        "*STEP,INC=100,NLGEOM\n"
        "*VISCO,CETOL=8.e-4,DIRECT=NO,SOLVER=SPOOLES\n"
        "0.001,0.001\n"
        "*EL PRINT,ELSET=EALL\nS,PE\n"
        "*END STEP\n";
    static const char *const visco_default =
        "*STEP\n*VISCO,CETOL=1.,DIRECT\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    REQUIRE(s114_build(text, sizeof(text), combo, visco_ok),
            "构造 *VISCO 正例输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s114_visco_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_visco == 1 && spec.has_static == 1 &&
              fabs(spec.visco_cetol - 8.0e-4) < 1.0e-15 &&
              spec.static_direct == 0 &&
              strcmp(spec.visco_solver, "SPOOLES") == 0 &&
              fabs(spec.static_initial_increment - 0.001) < 1.0e-15 &&
              fabs(spec.static_time_period - 0.001) < 1.0e-15 &&
              fabs(spec.step_time - 0.001) < 1.0e-15 &&
              spec.el_print_peeq == 1 && spec.el_print_s == 1 &&
              model.materials[0].plastic_defined == 1 &&
              model.materials[0].creep_defined == 1,
          "*VISCO 选项、时间字段、PE 别名与组合材料应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    REQUIRE(s114_build(text, sizeof(text), combo, visco_default),
            "构造无数据行 *VISCO 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s114_visco_default.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_visco == 1 && spec.static_direct == 1 &&
              fabs(spec.static_initial_increment - 1.0) < 1.0e-15 &&
              fabs(spec.static_time_period - 1.0) < 1.0e-15 &&
              fabs(spec.static_min_increment - 1.0e-5) < 1.0e-18,
          "无数据行 *VISCO 应采用旧程序默认时间步并保存 DIRECT");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    REQUIRE(s114_build(text, sizeof(text), zero_yield, visco_default),
            "构造零屈服 *PLASTIC+*CREEP 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s114_zero_yield_creep.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].plastic_defined == 1 &&
              model.materials[0].creep_defined == 1,
          "零屈服 *PLASTIC 与 *CREEP 共存应允许解析");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*VISCO,CETOL=1.\n0.1,1.\n"),
            "构造步外 *VISCO 输入失败");
    expect_parse_failure("s114_visco_outside.inp", text, "STEP 内");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,DIRECT\n0.1,1.\n*END STEP\n"),
            "构造缺 CETOL 输入失败");
    expect_parse_failure("s114_visco_no_cetol.inp", text, "CETOL");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,CETOL=0.\n0.1,1.\n*END STEP\n"),
            "构造零 CETOL 输入失败");
    expect_parse_failure("s114_visco_zero_cetol.inp", text, "CETOL");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,CETOL=1.,DIRECT=MAYBE\n*END STEP\n"),
            "构造非法 DIRECT 输入失败");
    expect_parse_failure("s114_visco_direct.inp", text, "DIRECT");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,CETOL=1.,FOO=1\n*END STEP\n"),
            "构造未知选项输入失败");
    expect_parse_failure("s114_visco_option.inp", text, "选项");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,CETOL=1.,SOLVER=BAD\n*END STEP\n"),
            "构造非法 SOLVER 输入失败");
    expect_parse_failure("s114_visco_solver.inp", text, "SOLVER");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*VISCO,CETOL=1.\n0.1,0.05\n*END STEP\n"),
            "构造初始增量超总时间输入失败");
    expect_parse_failure("s114_visco_period.inp", text, "不能大于");
    REQUIRE(s114_build(text, sizeof(text), combo,
                       "*STEP\n*STATIC\n*VISCO,CETOL=1.\n*END STEP\n"),
            "构造 STATIC+VISCO 冲突输入失败");
    expect_parse_failure("s114_visco_static.inp", text, "重复定义");

    REQUIRE(s114_build(text, sizeof(text), jc_creep, visco_default),
            "构造 JC+CREEP 输入失败");
    expect_parse_failure("s114_jc_creep.inp", text, "Johnson-Cook");
    REQUIRE(s114_build(text, sizeof(text), hyper_creep, visco_default),
            "构造超弹性+CREEP 输入失败");
    expect_parse_failure("s114_hyper_creep.inp", text, "HYPERELASTIC");
    REQUIRE(s114_build(text, sizeof(text), zero_plastic, visco_default),
            "构造纯塑性零屈服输入失败");
    expect_parse_failure("s114_zero_plastic.inp", text, "有限正值");
}
