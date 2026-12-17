#include "test_core_common.h"

/* 单个 C3D8 立方体、顶面 S1、参考节点 9 的基础网格。 */
static const char *const stage110_base =
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,2,2\n"
    "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=E1,MATERIAL=M\n"
    "*SURFACE,NAME=S1\n1,S2\n";

/*
 * 在模型中按依赖节点与依赖自由度查找方向运动耦合方程。
 * model：模型；node_index：依赖节点索引；dof：依赖自由度 1..3。
 * 返回值：找到返回方程指针，否则返回 NULL。
 */
static const CcxMpcEquation *kin_orientation_equation(
    const CcxModel *model, ccx_int node_index, int dof)
{
    ccx_int i;

    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        if (equation->terms[0].node_index == node_index &&
            equation->terms[0].dof == dof) {
            return equation;
        }
    }
    return NULL;
}

/*
 * 查找方程中指定节点与自由度的项系数。
 * equation：方程；node_index：节点索引；dof：自由度 1..6；
 * found：输出是否找到；coefficient：输出系数。
 */
static void kin_orientation_term(const CcxMpcEquation *equation,
                                 ccx_int node_index, int dof, int *found,
                                 double *coefficient)
{
    int t;

    *found = 0;
    *coefficient = 0.0;
    if (equation == NULL) {
        return;
    }
    for (t = 0; t < equation->term_count; ++t) {
        if (equation->terms[t].node_index == node_index &&
            equation->terms[t].dof == dof) {
            *found = 1;
            *coefficient = equation->terms[t].coefficient;
            return;
        }
    }
}

/*
 * 检查 *COUPLING,*KINEMATIC,ORIENTATION= 的解析正例、方向基系数、
 * 参考节点在表面跳过规则、多自由度范围和错误边界。
 */
void test_kinematic_orientation_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    const CcxMpcEquation *equation;
    ccx_int node5;
    ccx_int node6;
    ccx_int node7;
    ccx_int node8;
    int found;
    double coefficient;
    int i;
    int status;

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kinorient_rect.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    node5 = ccx_model_find_node(&model, 5);
    node6 = ccx_model_find_node(&model, 6);
    node7 = ccx_model_find_node(&model, 7);
    node8 = ccx_model_find_node(&model, 8);
    CHECK(model.equation_count == 4,
          "矩形方向单自由度耦合应为每个表面节点生成一条方程");
    equation = kin_orientation_equation(&model, node5, 1);
    REQUIRE(equation != NULL, "节点 5 应有 x 依赖方程");
    kin_orientation_term(equation, node5, 1, &found, &coefficient);
    CHECK(found && fabs(coefficient + 1.0) < 1.0e-12,
          "90 度方向局部 2 轴 -x 的节点依赖项系数应为 -1");
    kin_orientation_term(equation, 8, 1, &found, &coefficient);
    CHECK(found && fabs(coefficient - 1.0) < 1.0e-12,
          "参考节点 x 平移项系数应为 +1");
    kin_orientation_term(equation, 8, 5, &found, &coefficient);
    CHECK(found && fabs(coefficient + 1.0) < 1.0e-12,
          "参考节点绕 y 转动项系数应为 -1");
    kin_orientation_term(equation, 8, 6, &found, &coefficient);
    CHECK(found && fabs(coefficient - 2.0) < 1.0e-12,
          "参考节点绕 z 转动项系数应为 +2");
    equation = kin_orientation_equation(&model, node7, 1);
    kin_orientation_term(equation, 8, 6, &found, &coefficient);
    CHECK(found && fabs(coefficient - 1.0) < 1.0e-12,
          "不同 y 坐标节点的转动交叉项系数应随 r 变化");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OC,SYSTEM=CYLINDRICAL\n"
             "0.,0.,0.,0.,0.,1.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OC,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n2\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kinorient_cyl.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    node5 = ccx_model_find_node(&model, 5);
    node6 = ccx_model_find_node(&model, 6);
    node7 = ccx_model_find_node(&model, 7);
    node8 = ccx_model_find_node(&model, 8);
    CHECK(model.equation_count == 4,
          "圆柱方向耦合应逐节点生成方程");
    equation = kin_orientation_equation(&model, node6, 2);
    REQUIRE(equation != NULL, "节点 6 环向方向在小半径处应为 y");
    kin_orientation_term(equation, node6, 2, &found, &coefficient);
    CHECK(found && fabs(coefficient - 1.0) < 1.0e-12,
          "节点 6 的环向依赖分量应为 y");
    equation = kin_orientation_equation(&model, node8, 1);
    REQUIRE(equation != NULL, "节点 8 环向方向在小半径处应为 -x");
    kin_orientation_term(equation, node8, 1, &found, &coefficient);
    CHECK(found && fabs(coefficient + 1.0) < 1.0e-12,
          "节点 8 的环向依赖分量应为 -x");
    equation = kin_orientation_equation(&model, node5, 2);
    CHECK(equation != NULL, "轴上节点应使用回退局部基且生成有限方程");
    equation = kin_orientation_equation(&model, node7, 1);
    REQUIRE(equation != NULL, "节点 7 应对角线方向生成方程");
    kin_orientation_term(equation, node7, 1, &found, &coefficient);
    CHECK(found && fabs(coefficient + sqrt(0.5)) < 1.0e-12,
          "节点 7 环向 x 分量应为 -sqrt(1/2)");
    kin_orientation_term(equation, node7, 2, &found, &coefficient);
    CHECK(found && fabs(coefficient - sqrt(0.5)) < 1.0e-12,
          "节点 7 环向 y 分量应为 sqrt(1/2)");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n1,3\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kinorient_range.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    node5 = ccx_model_find_node(&model, 5);
    CHECK(model.equation_count == 12,
          "局部 1～3 全平动选择应为每个表面节点生成 3 条方程");
    for (i = 1; i <= 3; ++i) {
        CHECK(kin_orientation_equation(&model, node5, i) != NULL,
              "三方向选择应生成互不重复的依赖自由度方程");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=8,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n1\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kinorient_ref_surface.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node8 = ccx_model_find_node(&model, 8);
    CHECK(model.equation_count == 3, "参考节点在表面时应跳过自身");
    for (i = 0; i < model.equation_count; ++i) {
        CHECK(model.equations[i].terms[0].node_index != node8,
              "参考节点自身不应作为依赖自由度");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n3,4\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    expect_parse_failure("kinorient_rotation.inp", text, "平动");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OX,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n1\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    expect_parse_failure("kinorient_unknown.inp", text, "不存在的方向");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTION,NAME=D1\n0.,1.,0.,-1.,0.,0.\n"
             "*ORIENTATION,NAME=OD\nD1\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OD,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n1\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    expect_parse_failure("kinorient_distribution.inp", text, "DISTRIBUTION");
    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,ORIENTATION=OR1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n"
             "*STEP\n*STATIC\n*END STEP\n", stage110_base);
    expect_parse_failure("kinorient_missing_data.inp", text, "缺少数据行");
}
