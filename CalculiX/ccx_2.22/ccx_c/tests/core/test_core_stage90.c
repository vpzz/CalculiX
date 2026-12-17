#include "test_core_common.h"

/* 单个 C3D8 立方体网格、顶面 S1、参考节点 9 和固定底面 FIX 的基础输入。 */
static const char *const stage90_base =
    "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,2,2\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n"
    "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
    "*SURFACE,NAME=S1\n1,S2\n"
    "*NSET,NSET=FIX\n1,2,3,4\n"
    "*BOUNDARY\nFIX,1,3\n";

/*
 * 检查 *COUPLING,ORIENTATION 的解析正例和方向/组合错误。
 */
void test_stage90_coupling_orientation_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    const CcxDistributingCoupling *coupling;
    double force_sum[3] = {0.0, 0.0, 0.0};
    double moment_sum[3] = {0.0, 0.0, 0.0};
    ccx_int i;
    int status;

    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1,"
             "ORIENTATION=OR1\n*DISTRIBUTING\n4,4\n*STEP\n*STATIC\n"
             "*CLOAD\n9,1,4.\n9,4,6.\n*END STEP\n", stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_orient_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.distributing_coupling_count == 1,
            "应解析出分布耦合");
    coupling = &model.distributing_couplings[0];
    CHECK(coupling->orientation_index == 0, "耦合应保存方向索引");
    CHECK(model.load_count == 24, "两个参考载荷应各分配到 4 节点");
    for (i = 0; i < model.load_count; ++i) {
        const CcxLoad *load = &model.loads[i];
        const double *xyz = model.nodes[load->node_index].xyz;
        int d = load->dof - 1;

        force_sum[d] += load->value;
        moment_sum[0] += xyz[1] * (d == 2 ? load->value : 0.0) -
                         xyz[2] * (d == 1 ? load->value : 0.0);
        moment_sum[1] += xyz[2] * (d == 0 ? load->value : 0.0) -
                         xyz[0] * (d == 2 ? load->value : 0.0);
        moment_sum[2] += xyz[0] * (d == 1 ? load->value : 0.0) -
                         xyz[1] * (d == 0 ? load->value : 0.0);
    }
    CHECK(fabs(force_sum[0]) < 1.0e-10 && fabs(force_sum[1] - 4.0) < 1.0e-9 &&
              fabs(force_sum[2]) < 1.0e-10,
          "90 度方向自由度 1 载荷应转换为整体 y 向合力 4");
    CHECK(fabs(moment_sum[0] + 8.0) < 1.0e-8 &&
              fabs(moment_sum[1] - 6.0) < 1.0e-8 &&
              fabs(moment_sum[2] - 8.0) < 1.0e-8,
          "方向力矩载荷与参考点平移合力应产生正确总力矩");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1,"
             "ORIENTATION=O2\n*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_orient_unknown.inp", text, "不存在的方向");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1,"
             "ORIENTATION=\n*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_orient_empty.inp", text, "名称=值");
    snprintf(text, sizeof(text),
             "%s*ORIENTATION,NAME=OR1\n0.,1.,0.,-1.,0.,0.\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1,"
             "ORIENTATION=OR1\n*KINEMATIC\n4,4\n*STEP\n*STATIC\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_orient_kinematic.inp", text, "平动");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTION,NAME=D1\n0.,1.,0.,-1.,0.,0.\n"
             "*ORIENTATION,NAME=OD\nD1\n"
             "*COUPLING,REF NODE=9,SURFACE=S1,CONSTRAINT NAME=C1,"
             "ORIENTATION=OD\n*DISTRIBUTING\n*STEP\n*STATIC\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_orient_distribution.inp", text, "DISTRIBUTION");
}

/*
 * 检查独立 *DISTRIBUTING COUPLING、DCOUP3D 前向节点定义和方程生成。
 */
void test_stage90_distributing_coupling_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[6144];
    ccx_int element_index;
    int status;

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\nTOP,1.\n"
             "*NSET,NSET=TOP\n5,6,7,8\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=MAT\n*STEP\n*STATIC\n"
             "*CLOAD\n262,3,1.\n*NODE PRINT,NSET=FIX,TOTALS=only\nRF\n"
             "*END STEP\n", stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_dcoup_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    element_index = ccx_model_find_element(&model, 33);
    REQUIRE(element_index != CCX_INDEX_NONE, "前向节点 DCOUP3D 单元应建立");
    CHECK(model.elements[element_index].type == CCX_ELEMENT_DCOUP3D &&
              model.elements[element_index].node_count == 1 &&
              model.elements[element_index].node_index[0] ==
                  ccx_model_find_node(&model, 262),
          "DCOUP3D 单元应连接前向定义的参考节点");
    REQUIRE(model.equation_count == 3, "应为 3 个平移自由度生成 3 条方程");
    CHECK(model.equations[0].term_count == 5,
          "4 节点加参考节点应形成 5 项方程");
    CHECK(model.equations[0].terms[0].node_index ==
                  ccx_model_find_node(&model, 5) &&
              fabs(model.equations[0].terms[0].coefficient - 1.0) < 1.0e-12 &&
              model.equations[0].terms[4].node_index ==
                  ccx_model_find_node(&model, 262) &&
              fabs(model.equations[0].terms[4].coefficient + 4.0) < 1.0e-12,
          "首个节点为依赖项且参考节点系数为负总权重");
    CHECK(spec.node_print_totals == 2, "TOTALS=only 应记录仅总计模式");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\n5,2.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_dcoup_single.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 3 && model.equations[0].term_count == 2 &&
              fabs(model.equations[0].terms[0].coefficient - 2.0) < 1.0e-12 &&
              fabs(model.equations[0].terms[1].coefficient + 2.0) < 1.0e-12,
          "单节点权重 2 应生成节点-参考节点两项方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING\n5,1.\n*STEP\n*STATIC\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_no_elset.inp", text, "ELSET");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTING COUPLING,ELSET=NOPE\n5,1.\n*STEP\n*STATIC\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_unknown_elset.inp", text,
                         "不存在的单元集合");
    snprintf(text, sizeof(text),
             "%s*DISTRIBUTING COUPLING,ELSET=EALL\n5,1.\n*STEP\n*STATIC\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_not_dcoup.inp", text, "DCOUP3D");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n"
             "*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n34,263\n*NODE\n"
             "262,2.,2.,2.\n263,2.,3.,2.\n"
             "*DISTRIBUTING COUPLING,ELSET=E1\n5,1.\n*STEP\n*STATIC\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_multi.inp", text, "恰好包含一个");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\n999,1.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_unknown_node.inp", text, "不存在的节点");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\nNS,1.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_unknown_nset.inp", text,
                         "不存在的节点集合");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*NSET,NSET=TOP\n5,6,7,8\n"
             "*DISTRIBUTING COUPLING,ELSET=E1\nTOP,1.\n5,1.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_dup_node.inp", text, "节点重复");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*DISTRIBUTING COUPLING,ELSET=E1\n5,0.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_zero_weight.inp", text, "总权重为零");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n"
             "*ELEMENT,TYPE=DCOUP3D,ELSET=E2\n34,263\n*NODE\n"
             "262,2.,2.,2.\n263,2.,3.,2.\n"
             "*NSET,NSET=TOP\n5,6,7,8\n"
             "*DISTRIBUTING COUPLING,ELSET=E1\nTOP,1.\n"
             "*DISTRIBUTING COUPLING,ELSET=E2\nTOP,1.\n"
             "*STEP\n*STATIC\n*END STEP\n", stage90_base);
    expect_parse_failure("s90_dcoup_dup_dep.inp", text,
                         "依赖自由度重复定义");
    snprintf(text, sizeof(text),
             "%s*ELEMENT,TYPE=DCOUP3D,ELSET=E1\n33,262\n*NODE\n"
             "262,2.,2.,2.\n*STEP\n*STATIC\n"
             "*DISTRIBUTING COUPLING,ELSET=E1\n5,1.\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_dcoup_in_step.inp", text, "*STEP 之前");
}

/*
 * 检查 *NODE PRINT,TOTALS 选项的正反例。
 */
void test_stage90_node_print_totals_parser(void)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    int status;

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n5,3,10.\n"
             "*NODE PRINT,NSET=FIX,totals=yes\nRF\n*END STEP\n",
             stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_totals_yes.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_totals == 1 && spec.node_print_rf == 1,
          "TOTALS=yes 应记录 YES 模式与 RF 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*CLOAD\n5,3,10.\n"
             "*NODE PRINT,NSET=FIX,TOTALS=ONLY\nRF\n*END STEP\n",
             stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_totals_only.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_totals == 2, "TOTALS=ONLY 应记录仅总计模式");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*NODE PRINT,NSET=FIX,TOTALS=NO\nRF\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_totals_no.inp", text, "仅支持 YES 或 ONLY");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*NODE PRINT,NSET=FIX,TOTALS=\nRF\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_totals_empty.inp", text, "名称=值");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*NODE PRINT,NSET=FIX,TOTALS=MAYBE\nRF\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_totals_invalid.inp", text, "仅支持 YES 或 ONLY");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*NODE PRINT,NSET=FIX,TOTALS=YES\nU\n"
             "*END STEP\n", stage90_base);
    expect_parse_failure("s90_totals_u_only.inp", text, "RF 分量总计");
    snprintf(text, sizeof(text),
             "%s*STEP,NLGEOM\n*STATIC\n"
             "*NODE PRINT,NSET=FIX,TOTALS=YES\nRF\n*END STEP\n",
             stage90_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("s90_totals_nlgeom.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.node_print_totals == 1 && spec.node_print_rf == 1 &&
              spec.nlgeom == 1,
          "几何非线性静力步应允许 *NODE PRINT,TOTALS=YES RF");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*NODE PRINT,NSET=FIX,TOTALS=YES\nRF\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_totals_dynamic.inp", text,
                         "静力分析步");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n"
             "*NODE PRINT,NSET=FIX,TOTALS=YES,TOTALS=ONLY\nRF\n*END STEP\n",
             stage90_base);
    expect_parse_failure("s90_totals_dup.inp", text, "重复");
}
