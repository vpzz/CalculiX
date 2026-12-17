#include "test_core_common.h"

/*
 * 在模型方程中查找指定依赖自由度方程，返回首项系数和参考项系数。
 * model：模型；dep_node、dep_dof：依赖节点索引与自由度；term_node、
 * term_dof：待查项节点与自由度；found：输出是否找到；term_coef：输出该项系数。
 * 返回值：找到依赖方程返回 1，否则返回 0。
 */
static int pret_find_equation_term(const CcxModel *model, ccx_int dep_node,
                                   int dep_dof, ccx_int term_node,
                                   int term_dof, double *term_coef,
                                   int *found)
{
    ccx_int i;
    int t;

    *found = 0;
    *term_coef = 0.0;
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *eq = &model->equations[i];

        if (eq->terms[0].node_index != dep_node ||
            eq->terms[0].dof != dep_dof) {
            continue;
        }
        for (t = 0; t < eq->term_count; ++t) {
            if (eq->terms[t].node_index == term_node &&
                eq->terms[t].dof == term_dof) {
                *found = 1;
                *term_coef = eq->terms[t].coefficient;
            }
        }
        return 1;
    }
    return 0;
}

/*
 * 检查 *PRE-TENSION SECTION 二维/三维解析正例、复制节点连接与温度映射，
 * 以及错误位置、选项、表面、节点和非法法向等负例。
 */
void test_pretension_section_parser(void)
{
    static const char *const mesh2d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n5,1,1,0\n6,2,1,0\n7,3,0,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,5,4\n2,2,3,6,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n.1\n"
        "*SURFACE,NAME=S1\n1,S2\n";
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S2\n";
    static const char *const mesh2d_plastic =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,2,0,0\n4,0,1,0\n5,1,1,0\n6,2,1,0\n7,3,0,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,5,4\n2,2,3,6,5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n*PLASTIC\n300.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n.1\n"
        "*SURFACE,NAME=S1\n1,S2\n";
    static const char *const step = "*STEP\n*STATIC\n*END STEP\n";
    static const char *const shell =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n210000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n.1\n"
        "*SURFACE,NAME=S1\n1,S1\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    ccx_int copy2;
    ccx_int copy5;
    ccx_int node2;
    ccx_int node5;
    ccx_int ref;
    double coeff = 0.0;
    int found = 0;
    int status;
    size_t i;
    int copy_temp_found = 0;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
             "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,273.\n"
             "*NSET,NSET=N1\n7\n*STEP\n*STATIC\n*TEMPERATURE\nNALL,473.\n"
             "*BOUNDARY\n7,1,1,0.01\n*NODE PRINT,NSET=N1\nU\n*END STEP\n",
             mesh2d);
    status = parse_text_case("pret2d_parse.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    node5 = ccx_model_find_node(&model, 5);
    ref = ccx_model_find_node(&model, 7);
    copy2 = ccx_model_pretension_copy_node(&model, node2);
    copy5 = ccx_model_pretension_copy_node(&model, node5);
    CHECK(model.pretension.defined && model.pretension.copy_count == 2 &&
              model.node_count == 9 && model.pretension.area > 0.999 &&
              model.pretension.area < 1.001 &&
              fabs(model.pretension.normal[0] - 1.0) < 1.0e-12 &&
              fabs(model.pretension.normal[1]) < 1.0e-12,
          "二维预紧表面法向、面积和复制节点数量错误");
    CHECK(node2 != CCX_INDEX_NONE && node5 != CCX_INDEX_NONE &&
              ref != CCX_INDEX_NONE && copy2 != CCX_INDEX_NONE &&
              copy5 != CCX_INDEX_NONE &&
              model.nodes[copy2].id == 8 && model.nodes[copy5].id == 9 &&
              model.elements[0].node_index[1] == copy2 &&
              model.elements[0].node_index[2] == copy5 &&
              model.elements[1].node_index[0] == node2 &&
              model.elements[1].node_index[3] == node5,
          "二维预紧节点复制和单元面连接替换错误");
    CHECK(model.equation_count == 4 &&
              model.nodes[copy2].initial_temperature == 273.0 &&
              model.nodes[copy2].initial_temperature_defined,
          "二维预紧方程数量或初始温度复制错误");
    for (i = 0; i < (size_t)spec.temperature_count; ++i) {
        if (spec.temperatures[i].node_index == copy2 &&
            spec.temperatures[i].value == 473.0) {
            copy_temp_found = 1;
        }
    }
    CHECK(copy_temp_found, "预紧复制节点未同步分析步温度");
    CHECK(pret_find_equation_term(&model, copy2, 1, ref, 1, &coeff,
                                  &found) && found &&
              fabs(coeff - model.pretension.area) < 1.0e-12,
          "预紧控制方程参考节点自由度与面积系数错误");
    CHECK(pret_find_equation_term(&model, copy2, 2, node2, 2, &coeff,
                                  &found) && found && fabs(coeff - 1.0) < 1.0e-12,
          "二维切向同步 MPC 系数错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=9\n%s",
             mesh3d, step);
    status = parse_text_case("pret3d_parse.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    ref = ccx_model_find_node(&model, 9);
    node2 = ccx_model_find_node(&model, 2);
    CHECK(model.pretension.defined && model.pretension.copy_count == 4 &&
              model.node_count == 13 && model.equation_count == 12 &&
              fabs(model.pretension.normal[2] - 1.0) < 1.0e-12 &&
              fabs(model.pretension.normal[0]) < 1.0e-12 &&
              fabs(model.pretension.area - 1.0) < 1.0e-12 &&
              model.elements[0].node_index[0] ==
                  ccx_model_find_node(&model, 1) &&
              model.elements[0].node_index[4] !=
                  ccx_model_find_node(&model, 5),
          "三维预紧默认法向、面积、复制连接或 MPC 数量错误");
    CHECK(pret_find_equation_term(&model, model.pretension.first_copy_node_index,
                                  3, ref, 1, &coeff, &found) &&
              found && fabs(coeff - model.pretension.area) < 1.0e-12,
          "三维预紧控制方程参考项系数错误");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,NODE=7\n%s",
             mesh2d, step);
    expect_parse_failure("pret_no_surface.inp", text, "SURFACE");
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,SURFACE=S1\n%s",
             mesh2d, step);
    expect_parse_failure("pret_no_node.inp", text, "NODE");
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,ELEMENT=1,NODE=7\n%s",
             mesh2d, step);
    expect_parse_failure("pret_beam_element.inp", text, "ELEMENT");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,ELEMENT=1,NODE=7\n%s",
             mesh2d, step);
    expect_parse_failure("pret_mutual.inp", text, "互斥");
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,SURFACE=NOPE,NODE=7\n%s",
             mesh2d, step);
    expect_parse_failure("pret_unknown_surface.inp", text, "不存在");
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=99\n%s",
             mesh2d, step);
    expect_parse_failure("pret_unknown_node.inp", text, "不存在");
    snprintf(text, sizeof(text), "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=2\n%s",
             mesh2d, step);
    expect_parse_failure("pret_ref_on_surface.inp", text, "参考节点");
    snprintf(text, sizeof(text),
             "%s*SURFACE,TYPE=NODE,NAME=SN\n2\n"
             "*PRE-TENSION SECTION,SURFACE=SN,NODE=7\n%s", mesh2d, step);
    expect_parse_failure("pret_node_surface.inp", text, "不是单元面");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
             "*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n%s", mesh2d, step);
    expect_parse_failure("pret_duplicate.inp", text, "只支持一个");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n1.,0.\n%s",
             mesh2d, step);
    expect_parse_failure("pret_bad_normal.inp", text, "三个实数");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n0.,0.,0.\n%s",
             mesh2d, step);
    expect_parse_failure("pret_zero_normal.inp", text, "不能为零");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
             "*END STEP\n", mesh2d);
    expect_parse_failure("pret_after_step.inp", text, "之前");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n1.,0.,0.5\n%s",
             mesh2d, step);
    expect_parse_failure("pret_2d_out_of_plane.inp", text, "平面内");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
             "*STEP,NLGEOM\n*STATIC\n*END STEP\n", mesh2d);
    expect_parse_failure("pret_nlgeom.inp", text, "线性静力");
    snprintf(text, sizeof(text),
             "%s*PRE-TENSION SECTION,SURFACE=S1,NODE=7\n"
             "*STEP\n*STATIC\n*END STEP\n", mesh2d_plastic);
    expect_parse_failure("pret_plastic.inp", text, "线弹性材料");
    snprintf(text, sizeof(text), "%s*PRE-TENSION\n%s", mesh2d, step);
    expect_parse_failure("pret_old_keyword.inp", text, "*PRE-TENSION SECTION");
    expect_parse_failure("pret_shell_surface.inp", shell, "实体单元面");
}
