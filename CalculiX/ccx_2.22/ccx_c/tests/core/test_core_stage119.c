#include "test_core_common.h"

#define C119_ELEM2D "*ELEMENT,TYPE=CPE4,ELSET=E\n1,1,2,3,4\n*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*SOLID SECTION,ELSET=E,MATERIAL=M\n1.\n"
#define C119_NODES2D "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n6,2,1,0\n"

/* 测试 *BOUNDARY 空字段/默认终止自由度/零数值解析正例与错误边界。 */
void test_stage119_boundary_empty_fields(void)
{
    static const char *const ok =
        C119_NODES2D C119_ELEM2D "*BOUNDARY\n1,2,,0.0\n2,1, ,0.0\n"
        "3,2,2,\n4,1,,0.25\n5,1,1,\n5,3,,\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const bad[] = {
        "1,, ,0.0", "1,2,abc,0.0", "1,2,,abc", "1,2,3,0.0,5", ",2,,0.0"
    };
    static const char *const token[] = {
        "自由度编号无效", "自由度编号无效", "指定位移数值无效",
        "数据行需要", "节点或集合不能为空"
    };
    CcxModel model; CcxAnalysisSpec spec; CcxError error;
    ccx_int n1, n4, n5;
    double value = 0.0;
    int status, i;
    char bad_text[4096];

    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("s119_bdy_empty.inp", ok, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    n1 = ccx_model_find_node(&model, 1);
    n4 = ccx_model_find_node(&model, 4);
    n5 = ccx_model_find_node(&model, 5);
    CHECK(ccx_model_constraint_value(&model, n1, 2, &value, NULL) &&
              fabs(value) < 1.0e-15 &&
              ccx_model_constraint_value(&model, n4, 1, &value, NULL) &&
              fabs(value - 0.25) < 1.0e-15 &&
              ccx_model_constraint_value(&model, n5, 1, &value, NULL) &&
              fabs(value) < 1.0e-15 &&
              ccx_model_constraint_value(&model, n5, 3, &value, NULL) &&
              fabs(value) < 1.0e-15 &&
              ccx_model_has_nonzero_constraint(&model) == 1,
          "*BOUNDARY 空字段行应按起始自由度、零数值或给定第四字段解析");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    for (i = 0; i < 5; ++i) {
        snprintf(bad_text, sizeof(bad_text), "%s%s*BOUNDARY\n%s\n"
                 "*STEP\n*STATIC\n*END STEP\n", C119_NODES2D, C119_ELEM2D,
                 bad[i]);
        expect_parse_failure("s119_bdy_bad.inp", bad_text, token[i]);
    }
}

/* 测试预紧+接触/绑定解析正反例、预解面刷新与 CONTACT PRINT SET 选项。 */
void test_stage119_pretension_combinations(void)
{
    static const char *const n3d =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,1,0,0\n10,2,0,0\n11,2,1,0\n12,1,1,0\n13,1,0,1\n14,2,0,1\n15,2,1,1\n16,1,1,1\n17,3,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EA\n1,1,2,3,4,5,6,7,8\n*ELEMENT,TYPE=C3D8,ELSET=EB\n2,9,10,11,12,13,14,15,16\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*SOLID SECTION,ELSET=EA,MATERIAL=M\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n"
        "*SURFACE,NAME=SP\n1,S6\n*SURFACE,NAME=SX\n1,S6\n"
        "*PRE-TENSION SECTION,SURFACE=SP,NODE=17\n1.,0.,0.\n";
    static const char *const contact3d =
        "*SURFACE,NAME=SA\n1,S4\n*SURFACE,NAME=SB\n2,S6\n"
        "*SURFACE INTERACTION,NAME=CI\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
        "*CONTACT PAIR,INTERACTION=CI,TYPE=SURFACE TO SURFACE\nSA,SB\n";
    static const char *const n2d =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,1,0,0\n6,2,0,0\n7,2,1,0\n8,1,1,0\n9,3,0,0\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EA\n1,1,2,3,4\n*ELEMENT,TYPE=CPE4,ELSET=EB\n2,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n"
        "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n";
    char text[8192];
    CcxModel model; CcxAnalysisSpec spec; CcxError error;
    ccx_int surface_index, contact_surface, node1, copy1, k;
    int sx_has_copy = 0, sp_has_copy = 0, has_orig = 0, status;

    snprintf(text, sizeof(text), "%s%s*STEP\n*STATIC\n*END STEP\n", n3d,
             contact3d);
    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("s119_pret_contact3d.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    surface_index = ccx_model_find_surface(&model, "SX");
    contact_surface = ccx_model_find_surface(&model, "SP");
    node1 = ccx_model_find_node(&model, 1);
    copy1 = ccx_model_pretension_copy_node(&model, node1);
    if (surface_index != CCX_INDEX_NONE && contact_surface != CCX_INDEX_NONE &&
        copy1 != CCX_INDEX_NONE) {
        for (k = 0; k < model.surfaces[surface_index].node_count; ++k) {
            if (model.surfaces[surface_index].node_indices[k] == copy1) sx_has_copy = 1;
            if (model.surfaces[surface_index].node_indices[k] == node1) has_orig = 1;
        }
        for (k = 0; k < model.surfaces[contact_surface].node_count; ++k) {
            if (model.surfaces[contact_surface].node_indices[k] == copy1) sp_has_copy = 1;
        }
    }
    CHECK(model.pretension.defined && model.contact_pair_count == 1 &&
              surface_index != CCX_INDEX_NONE && contact_surface != CCX_INDEX_NONE &&
              copy1 != CCX_INDEX_NONE && sx_has_copy && !has_orig && sp_has_copy,
          "三维预紧+面面接触解析或预解面复制节点刷新错误");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s*TIE,NAME=TI,ADJUST=YES\nSA,SB\n"
             "*PRE-TENSION SECTION,SURFACE=SP,NODE=9\n1.,0.,0.\n"
             "*STEP\n*STATIC\n*END STEP\n", n2d);
    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("s119_pret_tie2d.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.pretension.defined && model.tie_count == 1 &&
              model.contact_pair_count == 0,
          "二维预紧+TIE 解析应成功且不生成普通接触对");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    /* n3d 已含预紧；NLGEOM 与第二分析步应在解析末拒绝。 */
    {
        char nltext[8192], second[8192];
        snprintf(nltext, sizeof(nltext), "%s%s*STEP,NLGEOM\n*STATIC\n*END STEP\n", n3d, contact3d);
        expect_parse_failure("s119_pret_contact_nlgeom.inp", nltext, "线性静力");
        snprintf(second, sizeof(second), "%s%s*STEP\n*STATIC\n*END STEP\n"
                 "*STEP\n*STATIC\n*END STEP\n", n3d, contact3d);
        expect_parse_failure("s119_pret_contact_second.inp", second, "第二个分析步");
    }
    snprintf(text, sizeof(text), "%s"
             "*SURFACE INTERACTION,NAME=CI\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
             "*CONTACT PAIR,INTERACTION=CI\nSA,SB\n"
             "*PRE-TENSION SECTION,SURFACE=SP,NODE=9\n1.,0.,0.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,1,0,0\n6,2,0,0\n7,2,1,0\n8,1,1,0\n9,3,0,0\n"
             "*ELEMENT,TYPE=CPE4,ELSET=EA\n1,1,2,3,4\n*ELEMENT,TYPE=CPE4,ELSET=EB\n2,5,6,7,8\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*PLASTIC\n300.,0.\n"
             "*SOLID SECTION,ELSET=EA,MATERIAL=M\n1.\n*SOLID SECTION,ELSET=EB,MATERIAL=M\n1.\n"
             "*SURFACE,NAME=SP\n1,S4\n*SURFACE,NAME=SA\n1,S2\n*SURFACE,NAME=SB\n2,S4\n");
    expect_parse_failure("s119_pret_contact_plastic.inp", text, "线弹性材料");
    snprintf(text, sizeof(text), "%s"
             "*SURFACE INTERACTION,NAME=CI\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
             "*CONTACT PAIR,INTERACTION=CI\nSA,SB\n*STEP\n*STATIC\n"
             "*CONTACT PRINT,SET=NALL,FREQUENCY=10\nCDIS,CSTR\n*END STEP\n", n2d);
    ccx_model_init(&model); ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("s119_cprint_set.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.contact_print_cdis && spec.contact_print_cstr &&
              strcmp(spec.contact_print_nset, "NALL") == 0,
          "*CONTACT PRINT,SET= 应保存节点集过滤名与分量请求");
    ccx_analysis_spec_free(&spec); ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s"
             "*SURFACE INTERACTION,NAME=CI\n*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.E6\n"
             "*CONTACT PAIR,INTERACTION=CI\nSA,SB\n*STEP\n*STATIC\n"
             "*CONTACT PRINT,SET=NOPE\nCDIS\n*END STEP\n", n2d);
    expect_parse_failure("s119_cprint_badset.inp", text, "不存在的节点集");
}
