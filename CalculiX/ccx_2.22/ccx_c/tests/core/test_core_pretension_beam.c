#include "test_core_common.h"

/*
 * 在预紧梁模型方程中查找指定节点自由度项的系数。
 * model：模型；node：节点索引；dof：自由度 1..6；found：输出是否找到；
 * coefficient：输出该项系数。
 */
static void beam_pret_term(const CcxModel *model, ccx_int node, int dof,
                           int *found, double *coefficient)
{
    ccx_int i;
    int t;

    *found = 0;
    *coefficient = 0.0;
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        for (t = 0; t < equation->term_count; ++t) {
            if (equation->terms[t].node_index == node &&
                equation->terms[t].dof == dof) {
                *found = 1;
                *coefficient = equation->terms[t].coefficient;
                return;
            }
        }
    }
}

/*
 * 检查 Q4 单元表面预紧解析回归，确认阶段108表面预紧路径未被梁分支破坏。
 */
static void beam_pret_surface_regression(void)
{
    static const char *const text =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n5,1,1,0\n6,2,1,0\n"
        "7,3,0,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,5,4\n2,2,3,6,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n.1\n*SURFACE,NAME=S1\n1,S2\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("pret_beam_surface_reg.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.pretension.defined && !model.pretension.is_beam &&
              model.pretension.copy_count == 2 &&
              model.equation_count == 4 && model.pretension.area > 0.999 &&
              model.pretension.area < 1.001,
          "表面预紧解析回归失败");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *PRE-TENSION SECTION,ELEMENT= 梁预紧解析正反例、默认/显式法向、
 * B31/B31R、单元移除状态与方程项，以及非梁/未知单元/缺 NODE/互斥/
 * 非法法向/重复/节点冲突/组合拒绝。
 */
void test_pretension_beam_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n0.01,0.01\n0.,0.,1.\n";
    static const char *const step = "*STEP\n*STATIC\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int node1;
    ccx_int node2;
    ccx_int ref;
    int found;
    double coeff;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n%s",
             base, step);
    status = parse_text_case("pbeam_default.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    ref = ccx_model_find_node(&model, 3);
    CHECK(model.pretension.defined && model.pretension.is_beam &&
              model.elements[0].removed && model.equation_count == 1 &&
              fabs(model.pretension.normal[0]) < 1.0e-12 &&
              fabs(model.pretension.normal[1] - 1.0) < 1.0e-12 &&
              fabs(model.pretension.normal[2]) < 1.0e-12 &&
              model.pretension.copy_count == 0,
          "梁预紧默认法向或单元移除记录错误");
    beam_pret_term(&model, node2, 2, &found, &coeff);
    CHECK(found && fabs(coeff - 1.0) < 1.0e-12,
          "梁预紧依赖项系数应为 1");
    beam_pret_term(&model, node1, 2, &found, &coeff);
    CHECK(found && fabs(coeff + 1.0) < 1.0e-12,
          "梁预紧独立节点项系数应为 -1");
    beam_pret_term(&model, ref, 1, &found, &coeff);
    CHECK(found && fabs(coeff - 1.0) < 1.0e-12,
          "梁预紧参考节点自由度 1 系数应为 1 且不乘面积");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n1.,1.,0.\n%s",
             base, step);
    status = parse_text_case("pbeam_tilted.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node1 = ccx_model_find_node(&model, 1);
    node2 = ccx_model_find_node(&model, 2);
    beam_pret_term(&model, node2, 1, &found, &coeff);
    CHECK(found && fabs(coeff - sqrt(0.5)) < 1.0e-12,
          "倾斜法向 x 分量方程系数错误");
    beam_pret_term(&model, node1, 2, &found, &coeff);
    CHECK(found && fabs(coeff + sqrt(0.5)) < 1.0e-12,
          "倾斜法向 y 分量方程系数错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n"
             "*ELEMENT,TYPE=B31R,ELSET=EB\n1,1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n0.01,0.01\n"
             "0.,0.,1.\n*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n%s", step);
    status = parse_text_case("pbeam_b31r.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.pretension.is_beam && model.elements[0].removed,
          "B31R 预紧梁单元应被接受并移除");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    beam_pret_surface_regression();

    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=99,NODE=3\n%s", base, step);
    expect_parse_failure("pbeam_unknown.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1\n%s", base, step);
    expect_parse_failure("pbeam_no_node.inp", text, "NODE");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,NODE=3\n%s", base, step);
    expect_parse_failure("pbeam_no_element.inp", text, "SURFACE");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,SURFACE=S1,NODE=3\n%s",
             base, step);
    expect_parse_failure("pbeam_mutual.inp", text, "互斥");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n1.,0.\n%s",
             base, step);
    expect_parse_failure("pbeam_bad_normal.inp", text, "三个实数");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n0.,0.,0.\n%s",
             base, step);
    expect_parse_failure("pbeam_zero_normal.inp", text, "不能为零");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=1\n%s", base, step);
    expect_parse_failure("pbeam_ref_conflict.inp", text, "重合");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n"
             "*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n%s", base, step);
    expect_parse_failure("pbeam_duplicate.inp", text, "只支持一个");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", base);
    expect_parse_failure("pbeam_nlgeom.inp", text, "线性静力");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n%s", base, step);
    {
        static const char *const nonbeam =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n5,1,1,0\n6,2,1,0\n"
            "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,5,4\n2,2,3,6,5\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n.1\n"
            "*PRE-TENSION SECTION,ELEMENT=1,NODE=7\n"
            "*STEP\n*STATIC\n*END STEP\n";

        expect_parse_failure("pbeam_nonbeam.inp", nonbeam, "线性梁单元");
    }
    {
        static const char *const plastic =
            "*NODE\n1,0,0,0\n2,0,1,0\n3,0.5,0,0\n"
            "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
            "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n*PLASTIC\n300.,0.\n"
            "*BEAM SECTION,ELSET=EB,MATERIAL=M,SECTION=RECT\n0.01,0.01\n"
            "0.,0.,1.\n*PRE-TENSION SECTION,ELEMENT=1,NODE=3\n"
            "*STEP\n*STATIC\n*END STEP\n";

        expect_parse_failure("pbeam_plastic2.inp", plastic, "线弹性材料");
    }
}
