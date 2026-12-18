#include "test_structures_common.h"

/*
 * 检查刚性体解析、错误边界以及线性 MPC 方程系数和刚体位移场。
 */
void test_rigid_body_input_and_equations(void)
{
    static const char *const rigid_ok =
        "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n";
    static const char *const step_static = "*STEP\n*STATIC\n";
    static const char *const end_step = "*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    /* 单块刚性体定义：节点集展开、方程数量和记录保存。 */
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, step_static, end_step),
                   "构造刚性体正例输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_positive.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 4 &&
                     model.equation_count == 12,
                 "单个刚性体应保存一条记录并生成 3*4 个方程");
    STRUCT_CHECK(model.rigid_bodies[0].ref_node_index ==
                     ccx_model_find_node(&model, 9) &&
                     model.rigid_bodies[0].rot_node_index ==
                         ccx_model_find_node(&model, 10),
                 "刚性体应保存 REF NODE 与 ROT NODE 索引");
    STRUCT_CHECK(model.equations[0].term_count == 3 &&
                     model.equations[0].terms[0].node_index ==
                         ccx_model_find_node(&model, 5) &&
                     model.equations[0].terms[0].dof == 1,
                 "刚性体方程首项应为从节点平移自由度");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 多块刚性体、节点集包含 REF/ROT 节点时跳过。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=BOT\n1,2,3,4\n"
                       "*NSET,NSET=TOPRB\n5,6,7,8,9,10\n"
                       "*NSET,NSET=BOTRB\n1,2,3,4,11,12\n",
                       "*RIGID BODY,NSET=TOPRB,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,NSET=BOTRB,REF NODE=11,ROT NODE=12\n",
                       step_static, end_step),
                   "构造多块刚性体输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_multi.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 2 && model.equation_count == 24,
                 "两个刚性体块应保存两条记录并生成 24 个方程");
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 4 &&
                     model.rigid_bodies[1].node_count == 4,
                 "节点集内的 REF/ROT 节点应按旧语义跳过");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* REF NODE 与 ROT NODE 相同节点时按旧语义允许。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=9\n",
                       step_static, end_step),
                   "构造 REF/ROT 同节点输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_same_node.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     model.equation_count == 12 &&
                     model.rigid_bodies[0].ref_node_index ==
                         model.rigid_bodies[0].rot_node_index,
                 "REF NODE 与 ROT NODE 为同一节点时应按旧语义生成方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,REF NODE=9,ROT NODE=10\n",
                                    step_static, end_step),
                   "构造缺少 NSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_nset.inp", text, 0,
                                          "NSET"),
                 "缺少 NSET 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,NSET=TOP,ROT NODE=10\n",
                                    step_static, end_step),
                   "构造缺少 REF NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_ref.inp", text, 0,
                                          "REF NODE"),
                 "缺少 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    "*RIGID BODY,NSET=TOP,REF NODE=9\n",
                                    step_static, end_step),
                   "构造缺少 ROT NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_missing_rot.inp", text, 0,
                                          "ROT NODE"),
                 "缺少 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=NOPE,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知节点集输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_nset.inp", text, 0,
                                          "节点集合"),
                 "未知节点集应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=999,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知参考节点输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_ref.inp", text, 0,
                                          "参考节点"),
                 "未知 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=999\n",
                       step_static, end_step),
                   "构造未知转动节点输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_rot.inp", text, 0,
                                          "转动节点"),
                 "未知 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=abc,ROT NODE=10\n",
                       step_static, end_step),
                   "构造非整数 REF NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_ref_text.inp", text, 0,
                                          "REF NODE"),
                 "非整数 REF NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=1.5\n",
                       step_static, end_step),
                   "构造非整数 ROT NODE 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_rot_text.inp", text, 0,
                                          "ROT NODE"),
                 "非整数 ROT NODE 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10,FOO=1\n",
                       step_static, end_step),
                   "构造未知选项输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_bad_option.inp", text,
                                          CCX_ERR_UNSUPPORTED, "FOO"),
                 "未知选项应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=TOP,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造未知 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_unknown.inp", text, 0,
                                          "单元集合"),
                 "ELSET 引用不存在的单元集合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", "",
                       "*STEP\n*STATIC\n"
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       end_step),
                   "构造步内刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_in_step.inp", text, 0,
                                          "*STEP"),
                 "步内 *RIGID BODY 应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,NSET=TOP,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造重复刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_duplicate.inp", text, 0,
                                          "依赖自由度"),
                 "同一从节点自由度重复定义应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*NSET,NSET=ONLY\n9,10\n",
                       "*RIGID BODY,NSET=ONLY,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造仅含 REF/ROT 节点集输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_only_ref_rot.inp", text, 0,
                                          "REF NODE 与 ROT NODE"),
                 "节点集除 REF/ROT 外为空应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP,NLGEOM\n*STATIC\n",
                                    end_step),
                   "构造 NLGEOM 组合输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_nlgeom.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     spec.nlgeom == 1,
                 "三维实体刚性体与 NLGEOM 组合应支持解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "*PLASTIC\n100.,0.\n",
                                    "", rigid_ok, step_static, end_step),
                   "构造塑性组合输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_plastic.inp", text,
                                          CCX_ERR_UNSUPPORTED, "材料非线性"),
                 "刚性体与材料非线性组合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*SURFACE,NAME=S1,TYPE=ELEMENT\n1,S1\n"
                       "*SURFACE,NAME=S2,TYPE=ELEMENT\n1,S2\n"
                       "*TIE,NAME=T1\nS1,S2\n",
                       rigid_ok, step_static, end_step),
                   "构造绑定组合输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_tie.inp", text,
                                          CCX_ERR_UNSUPPORTED, "接触/绑定"),
                 "刚性体与接触/绑定组合应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP\n*DYNAMIC\n1.,1.\n",
                                    end_step),
                   "构造动力步输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_dynamic.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     spec.has_dynamic == 1,
                 "刚性体动力步应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(text, sizeof(text), "", "",
                                    rigid_ok, "*STEP\n*FREQUENCY\n1\n",
                                    end_step),
                   "构造频率步输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_frequency.inp", text, &model, &spec,
                                  &error);
    STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                     spec.has_frequency == 1,
                 "刚性体模态步应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", rigid_ok,
                       "*STEP\n*STATIC\n*END STEP\n*STEP\n*FREQUENCY\n1\n",
                       end_step),
                   "构造预载后模态输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_preload_frequency.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status == CCX_OK && spec.has_preload == 1 &&
                     spec.has_frequency == 1 &&
                     model.rigid_body_count == 1,
                 "刚性体线性静力预载后接模态应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "", rigid_ok,
                       "*STEP\n*STATIC\n*END STEP\n*STEP\n*DYNAMIC\n1.,1.\n",
                       end_step),
                   "构造预载后动力输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_preload_dynamic.inp", text, &model,
                                  &spec, &error);
    STRUCT_CHECK(status == CCX_OK && spec.has_preload == 1 &&
                     spec.has_dynamic == 1 &&
                     model.rigid_body_count == 1,
                 "刚性体线性静力预载后接动力应能解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*EQUATION\n2\n5,1,1.,4,1,-1.\n*RIGID BODY,NSET=TOP,"
                       "REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造方程冲突输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_equation_conflict.inp", text,
                                          0, "依赖自由度"),
                 "刚性体从节点已被 *EQUATION 约束时应明确报错");

    /* 梁节点和二维实体节点不支持刚性体从节点。 */
    {
        const char *beam_text =
            "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n"
            "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
            "*NSET,NSET=TOP\n2\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
            "0.1,0.1\n0.,1.,0.\n"
            "*RIGID BODY,NSET=TOP,REF NODE=3,ROT NODE=4\n"
            "*STEP\n*STATIC\n*END STEP\n";
        const char *plane_text =
            "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,2\n6,0,3\n"
            "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
            "*NSET,NSET=TOP\n3\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,NSET=TOP,REF NODE=5,ROT NODE=6\n"
            "*STEP\n*STATIC\n*END STEP\n";
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_beam_node.inp", beam_text, &model,
                                      &spec, &error);
        STRUCT_CHECK(status == CCX_OK && model.rigid_body_count == 1 &&
                         model.equation_count == 6,
                     "梁节点作为刚性体从节点应生成平移和转动共 6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        STRUCT_CHECK(rigid_parse_expect_error("rb_plane_node.inp",
                                              plane_text,
                                              CCX_ERR_UNSUPPORTED,
                                              "二维实体"),
                     "二维实体节点作为刚性体从节点应明确报错");
    }

    /* 直接模型接口检查方程系数、刚体位移场、旋转中心和冲突处理。 */
    {
        static const double coords[4][3] = {
            {1.0, 2.0, 3.0}, {10.0, 20.0, 30.0},
            {1.5, 1.0, 5.0}, {-1.0, 5.0, -1.0}
        };
        ccx_int node_list[2] = {2, 3};
        double t[3] = {0.1, -0.2, 0.3};
        double rotations[4][3] = {
            {0.0, 0.0, 0.0}, {0.01, 0.0, 0.0},
            {0.0, -0.02, 0.0}, {0.0, 0.0, 0.03}
        };
        double disp[24];
        int axis;
        int n;

        ccx_model_init(&model);
        ccx_error_init(&error);
        for (i = 0; i < 4; ++i) {
            STRUCT_REQUIRE(ccx_model_add_node(
                               &model, i + 1, coords[i], &error) == CCX_OK,
                           error.message);
        }
        status = ccx_model_add_rigid_body(&model, "R", 0, 1, node_list, 2,
                                          &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.rigid_body_count == 1 &&
                         model.rigid_bodies[0].node_count == 2 &&
                         model.equation_count == 6,
                     "直接接口应保存刚性体记录并生成 6 个方程");
        STRUCT_CHECK(model.equations[0].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[0], 2, 1,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[0], 0, 1,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[0], 1, 2,
                                                 -2.0) &&
                         rigid_equation_has_term(&model.equations[0], 1, 3,
                                                 -1.0),
                     "x 向方程系数应符合 u_x(node)-u_x(ref)-r_z*q_y+r_y*q_z=0");
        STRUCT_CHECK(model.equations[1].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[1], 2, 2,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[1], 0, 2,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[1], 1, 1,
                                                 2.0) &&
                         rigid_equation_has_term(&model.equations[1], 1, 3,
                                                 -0.5),
                     "y 向方程系数应符合 -r_z 系数与叉乘约定");
        STRUCT_CHECK(model.equations[2].term_count == 4 &&
                         rigid_equation_has_term(&model.equations[2], 2, 3,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[2], 0, 3,
                                                 -1.0) &&
                         rigid_equation_has_term(&model.equations[2], 1, 1,
                                                 1.0) &&
                         rigid_equation_has_term(&model.equations[2], 1, 2,
                                                 0.5),
                     "z 向方程系数应符合 r_y 与 -r_x 约定");
        for (n = 0; n < 4; ++n) {
            double theta[3];
            memset(disp, 0, sizeof(disp));
            for (axis = 0; axis < 3; ++axis) {
                theta[axis] = rotations[n][axis];
                disp[0 * 6 + axis] = t[axis];
                disp[1 * 6 + axis] = theta[axis];
            }
            for (i = 2; i < 4; ++i) {
                double r[3];
                for (axis = 0; axis < 3; ++axis) {
                    r[axis] = coords[i][axis] - coords[0][axis];
                }
                disp[i * 6 + 0] = t[0] + theta[1] * r[2] -
                                  theta[2] * r[1];
                disp[i * 6 + 1] = t[1] + theta[2] * r[0] -
                                  theta[0] * r[2];
                disp[i * 6 + 2] = t[2] + theta[0] * r[1] -
                                  theta[1] * r[0];
            }
            STRUCT_CHECK(rigid_equation_residual(&model, disp) < 1.0e-13,
                         "刚体平移和小转动位移场应精确满足刚性体方程");
        }
        status = ccx_model_add_rigid_body(&model, "R", 0, 1, node_list, 2,
                                          &error);
        STRUCT_CHECK(status != CCX_OK && model.rigid_body_count == 1 &&
                         model.equation_count == 6,
                     "重复刚性体依赖自由度应报错且不追加方程");
        status = ccx_model_add_rigid_body(&model, "EMPTY", 0, 1, NULL, 0,
                                          &error);
        STRUCT_CHECK(status != CCX_OK, "空节点列表应明确报错");
        ccx_model_free(&model);

        ccx_model_init(&model);
        ccx_error_init(&error);
        for (i = 0; i < 3; ++i) {
            STRUCT_REQUIRE(ccx_model_add_node(
                               &model, i + 1, coords[i], &error) == CCX_OK,
                           error.message);
        }
        {
            CcxMpcTerm terms[2];
            ccx_int single_node[1] = {2};
            terms[0].node_index = 2;
            terms[0].dof = 1;
            terms[0].coefficient = 1.0;
            terms[1].node_index = 0;
            terms[1].dof = 1;
            terms[1].coefficient = -1.0;
            STRUCT_REQUIRE(ccx_model_add_equation(&model, terms, 2,
                                                  &error) == CCX_OK,
                           error.message);
            status = ccx_model_add_rigid_body(&model, "R", 0, 1,
                                              single_node, 1, &error);
            STRUCT_CHECK(status != CCX_OK && model.rigid_body_count == 0 &&
                             model.equation_count == 1,
                         "已作为 *EQUATION 依赖自由度的节点不能再加入刚性体");
        }
        ccx_model_free(&model);
    }
}

/*
 * 检查 *RIGID BODY 的 ELSET 形式：三维实体单元节点展开、去重、跳过 REF/ROT、
 * 多块 ELSET 定义及错误边界，并比较 ELSET 与等价 NSET 的整体静力结果。
 */
void test_rigid_body_elset(void)
{
    static const char *const step_static = "*STEP\n*STATIC\n";
    static const char *const end_step = "*END STEP\n";
    static const char *const two_cube_mesh =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,0,0,2\n10,1,0,2\n11,1,1,2\n12,0,1,2\n"
        "13,0.5,0.5,2\n14,0,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E2\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=TOPALL\n5,6,7,8,9,10,11,12\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n";
    static const char *const two_tet_mesh =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,0,1,0\n4,0,0,1\n"
        "5,2,0,0\n6,3,0,0\n7,2,1,0\n8,2,0,1\n"
        "9,0.2,0.2,0.2\n10,5,5,5\n"
        "11,2.2,0.2,0.2\n12,6,6,6\n"
        "*ELEMENT,TYPE=C3D4,ELSET=E1\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=C3D4,ELSET=E2\n2,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n";
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    ccx_int i;
    int j;

    /* 立方体单元集合展开为 8 个从节点并生成 24 个方程。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造 ELSET 立方体输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_cube.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 8 &&
                     model.equation_count == 24,
                 "ELSET 应把三维实体单元全部节点展开为从节点并生成方程");
    STRUCT_CHECK(strcmp(model.rigid_bodies[0].nset, "EALL") == 0,
                 "刚性体记录应保存 ELSET 名称");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        ccx_int node = model.rigid_bodies[0].node_indices[i];
        STRUCT_CHECK(node >= 0 && model.nodes[node].id >= 1 &&
                         model.nodes[node].id <= 8,
                     "ELSET 展开的从节点应来自单元节点");
        for (j = 0; j < i; ++j) {
            STRUCT_CHECK(model.rigid_bodies[0].node_indices[j] != node,
                         "ELSET 展开的从节点不应重复");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* ELSET 包含 REF NODE 时跳过该节点。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=8,ROT NODE=9\n",
                       step_static, end_step),
                   "构造 ELSET 含 REF 输入失败");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_ref.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 7 &&
                     model.equation_count == 21,
                 "ELSET 中的 REF NODE 应被跳过");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        STRUCT_CHECK(model.rigid_bodies[0].node_indices[i] !=
                         model.rigid_bodies[0].ref_node_index &&
                         model.rigid_bodies[0].node_indices[i] !=
                             model.rigid_bodies[0].rot_node_index,
                     "ELSET 展开数组不应包含 REF/ROT 节点");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个共享节点的 C3D8 单元按节点去重为 12 个从节点。 */
    snprintf(text, sizeof(text),
             "%s*ELSET,ELSET=EBOTH\n1,2\n"
             "*RIGID BODY,ELSET=EBOTH,REF NODE=13,ROT NODE=14\n"
             "%s%s",
             two_cube_mesh, step_static, end_step);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_shared.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 12 &&
                     model.equation_count == 36,
                 "共享节点的多个单元应展开并去重为 12 个从节点");
    for (i = 0; i < model.rigid_bodies[0].node_count; ++i) {
        for (j = 0; j < (int)i; ++j) {
            STRUCT_CHECK(model.rigid_bodies[0].node_indices[j] !=
                             model.rigid_bodies[0].node_indices[i],
                         "多个单元的共享节点应只保留一次");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个不相交 ELSET 的多个刚性体块应共存。 */
    snprintf(text, sizeof(text),
             "%s"
             "*RIGID BODY,ELSET=E1,REF NODE=9,ROT NODE=10\n"
             "*RIGID BODY,ELSET=E2,REF NODE=11,ROT NODE=12\n"
             "%s%s",
             two_tet_mesh, step_static, end_step);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_elset_multi.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 2 &&
                     model.rigid_bodies[0].node_count == 4 &&
                     model.rigid_bodies[1].node_count == 4 &&
                     model.equation_count == 24,
                 "两个不相交 ELSET 刚性体块应各自展开 4 个从节点");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 重复同一 ELSET 的第二个刚性体应因依赖自由度冲突报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n"
                       "*RIGID BODY,ELSET=EALL,REF NODE=11,ROT NODE=12\n",
                       step_static, end_step),
                   "构造重复 ELSET 刚性体输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_overlap.inp", text, 0,
                                          "依赖自由度"),
                 "两个刚性体块共享从节点自由度时应明确报错");

    /* NSET 与 ELSET 同时给出应报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "", "",
                       "*RIGID BODY,NSET=TOP,ELSET=EALL,REF NODE=9,"
                       "ROT NODE=10\n",
                       step_static, end_step),
                   "构造 NSET 与 ELSET 同给输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_nset_elset.inp", text,
                                          CCX_ERR_INPUT, "不能同时"),
                 "NSET 与 ELSET 不能同时给出");

    /* ELSET 含桁架或二维实体单元时应明确拒绝。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*ELEMENT,TYPE=T3D2,ELSET=TRUSS\n2,9,11\n"
                       "*ELSET,ELSET=EBAD\n1,2\n",
                       "*RIGID BODY,ELSET=EBAD,REF NODE=10,ROT NODE=12\n",
                       step_static, end_step),
                   "构造含桁架的 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_truss.inp", text,
                                          CCX_ERR_UNSUPPORTED, "三维实体"),
                 "ELSET 含桁架单元应明确报错");
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*ELEMENT,TYPE=CPS4,ELSET=PLANE\n2,1,2,3,4\n"
                       "*ELSET,ELSET=EBAD\n1,2\n",
                       "*RIGID BODY,ELSET=EBAD,REF NODE=10,ROT NODE=12\n",
                       step_static, end_step),
                   "构造含二维实体的 ELSET 输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_plane.inp", text,
                                          CCX_ERR_UNSUPPORTED, "三维实体"),
                 "ELSET 含二维实体单元应明确报错");

    /* ELSET 从节点已被 *EQUATION 作为依赖自由度时应报错。 */
    STRUCT_REQUIRE(build_rigid_cube(
                       text, sizeof(text), "",
                       "*EQUATION\n2\n5,1,1.,4,1,-1.\n",
                       "*RIGID BODY,ELSET=EALL,REF NODE=9,ROT NODE=10\n",
                       step_static, end_step),
                   "构造 ELSET 与方程冲突输入失败");
    STRUCT_CHECK(rigid_parse_expect_error("rb_elset_equation.inp", text, 0,
                                          "依赖自由度"),
                 "ELSET 从节点与已有 *EQUATION 依赖冲突时应明确报错");

    /* ELSET 与等价 NSET 的整体静力结果应一致。 */
    {
        const char *rigid_lines[2] = {
            "*RIGID BODY,ELSET=E2,REF NODE=13,ROT NODE=14\n",
            "*RIGID BODY,NSET=TOPALL,REF NODE=13,ROT NODE=14\n"
        };
        double center_disp[2] = {0.0, 0.0};
        double reaction_sum[2] = {0.0, 0.0};
        int k;

        for (k = 0; k < 2; ++k) {
            size_t used = 0;
            STRUCT_REQUIRE(struct_append(text, sizeof(text), &used,
                                         "%s%s", two_cube_mesh,
                                         rigid_lines[k]),
                           "构造 ELSET/NSET 等价静力输入失败");
            STRUCT_REQUIRE(struct_append(
                               text, sizeof(text), &used,
                               "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n"
                               "*STEP\n*STATIC\n*CLOAD\n13,3,-1.\n"
                               "*END STEP\n"),
                           "追加 ELSET/NSET 等价静力载荷失败");
            status = run_structure_case(k == 0 ? "rb_elset_static.inp"
                                               : "rb_nset_static.inp",
                                        text, &model, &spec, &result,
                                        &error);
            STRUCT_REQUIRE(status == CCX_OK, error.message);
            {
                ccx_int center = ccx_model_find_node(&model, 13);
                center_disp[k] = result.displacements[center * 3 + 2];
                for (i = 1; i <= 4; ++i) {
                    ccx_int node = ccx_model_find_node(&model, i);
                    reaction_sum[k] += result.reactions[node * 3 + 2];
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        STRUCT_CHECK(fabs(center_disp[0] - center_disp[1]) < 1.0e-12 &&
                         fabs(center_disp[0]) > 1.0e-9,
                     "ELSET 刚性体与等价 NSET 刚性体中心位移应一致");
        STRUCT_CHECK(fabs(reaction_sum[0] - reaction_sum[1]) < 1.0e-10 &&
                         fabs(reaction_sum[0] - 1.0) < 1.0e-9,
                     "ELSET 与等价 NSET 刚性体总反力应一致并平衡外载");
    }
}

/*
 * 检查梁/壳等带转动自由度节点的 *RIGID BODY 解析、方程系数、ELSET 展开、
 * 混合实体+梁/壳及错误边界。
 */
void test_rigid_body_rotational_input(void)
{
    static const char *const beam_types[3] = {"B31R", "B32", "B32R"};
    char text[16384];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    ccx_int node2;
    ccx_int ref3;
    ccx_int rot4;
    int status;
    int k;
    size_t i;

    /* B31 单节点：平移 3 个方程加转动 3 个方程，系数与 r 一致。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_b31_node.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    ref3 = ccx_model_find_node(&model, 3);
    rot4 = ccx_model_find_node(&model, 4);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 1 &&
                     model.equation_count == 6,
                 "梁节点刚性体应生成 3 个平移和 3 个转动方程");
    {
        const CcxMpcEquation *eq;

        eq = rigid_equation_for_dof(&model, node2, 1);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 1, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 1, -1.0),
                     "梁节点 x 平移方程应只含从节点与 REF 平移项");
        eq = rigid_equation_for_dof(&model, node2, 2);
        STRUCT_CHECK(eq != NULL && eq->term_count == 3 &&
                         rigid_equation_has_term(eq, node2, 2, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 2, -1.0) &&
                         rigid_equation_has_term(eq, rot4, 3, 1.0),
                     "梁节点 y 平移方程应含 ROT 广义转角 q_z 项");
        eq = rigid_equation_for_dof(&model, node2, 3);
        STRUCT_CHECK(eq != NULL && eq->term_count == 3 &&
                         rigid_equation_has_term(eq, node2, 3, 1.0) &&
                         rigid_equation_has_term(eq, ref3, 3, -1.0) &&
                         rigid_equation_has_term(eq, rot4, 2, -1.0),
                     "梁节点 z 平移方程应含 ROT 广义转角 -q_y 项");
        eq = rigid_equation_for_dof(&model, node2, 4);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 4, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 1, -1.0),
                     "梁节点转角自由度 4 应约束为 ROT 自由度 1");
        eq = rigid_equation_for_dof(&model, node2, 5);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 5, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 2, -1.0),
                     "梁节点转角自由度 5 应约束为 ROT 自由度 2");
        eq = rigid_equation_for_dof(&model, node2, 6);
        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 6, 1.0) &&
                         rigid_equation_has_term(eq, rot4, 3, -1.0),
                     "梁节点转角自由度 6 应约束为 ROT 自由度 3");
    }
    {
        double disp[24];
        double q[3] = {0.01, -0.02, 0.03};
        double r[3] = {-1.0, 0.0, 0.0};
        int axis;

        memset(disp, 0, sizeof(disp));
        for (axis = 0; axis < 3; ++axis) {
            disp[rot4 * 6 + axis] = q[axis];
            disp[node2 * 6 + 3 + axis] = q[axis];
        }
        disp[node2 * 6 + 0] = q[1] * r[2] - q[2] * r[1];
        disp[node2 * 6 + 1] = q[2] * r[0] - q[0] * r[2];
        disp[node2 * 6 + 2] = q[0] * r[1] - q[1] * r[0];
        STRUCT_CHECK(rigid_equation_residual(&model, disp) < 1.0e-13,
                     "梁节点平移与转动场应精确满足刚性体方程");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* B31R、B32、B32R 节点同样生成 6 个方程。 */
    for (k = 0; k < 3; ++k) {
        int is_b32 = (k >= 1);
        ccx_int tip;

        snprintf(text, sizeof(text),
                 "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,3,0,0\n"
                 "5,10,20,30\n"
                 "*ELEMENT,TYPE=%s,ELSET=E1\n1,%s\n"
                 "*NSET,NSET=TIP\n%d\n"
                 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
                 "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
                 "0.1,0.1\n0.,1.,0.\n"
                 "*RIGID BODY,NSET=TIP,REF NODE=4,ROT NODE=5\n"
                 "*STEP\n*STATIC\n*END STEP\n",
                 beam_types[k], is_b32 ? "1,2,3" : "1,2",
                 is_b32 ? 3 : 2);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_beam_type.inp", text, &model,
                                      &spec, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        tip = ccx_model_find_node(&model, is_b32 ? 3 : 2);
        STRUCT_CHECK(model.equation_count == 6 &&
                         rigid_equation_for_dof(&model, tip, 4) != NULL &&
                         rigid_equation_for_dof(&model, tip, 5) != NULL &&
                         rigid_equation_for_dof(&model, tip, 6) != NULL,
                     "B31R/B32/B32R 梁节点应生成平移和转动共 6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 梁 ELSET 展开、按节点去重并跳过集合内 REF/ROT 节点。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*ELEMENT,TYPE=B31,ELSET=E2\n2,2,3\n"
             "*ELSET,ELSET=EB\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,ELSET=EB,REF NODE=3,ROT NODE=4\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_beam_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_body_count == 1 &&
                     model.rigid_bodies[0].node_count == 2 &&
                     model.equation_count == 12,
                 "梁 ELSET 应展开节点并跳过 REF NODE，生成 2*6 个方程");
    for (i = 0; i < (size_t)model.rigid_bodies[0].node_count; ++i) {
        STRUCT_CHECK(model.rigid_bodies[0].node_indices[i] !=
                         model.rigid_bodies[0].ref_node_index &&
                         model.rigid_bodies[0].node_indices[i] !=
                             model.rigid_bodies[0].rot_node_index,
                     "梁 ELSET 展开数组不应包含 REF/ROT 节点");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S4 壳 NSET：4 个节点共 24 个方程，转动方程与 ROT 自由度对应。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_s4_nset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    node2 = ccx_model_find_node(&model, 2);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 4 &&
                     model.equation_count == 24,
                 "S4 壳节点刚性体应生成 4*6 个方程");
    {
        const CcxMpcEquation *eq =
            rigid_equation_for_dof(&model, node2, 4);

        STRUCT_CHECK(eq != NULL && eq->term_count == 2 &&
                         rigid_equation_has_term(eq, node2, 4, 1.0) &&
                         rigid_equation_has_term(
                             eq, model.rigid_bodies[0].rot_node_index,
                             1, -1.0),
                     "S4 壳节点转角自由度 4 应约束为 ROT 自由度 1 且方程仅含两项");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* S8R 壳 ELSET：8 个节点共 48 个方程。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
             "9,2,0,0\n10,10,20,30\n"
             "*ELEMENT,TYPE=S8R,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,ELSET=E1,REF NODE=9,ROT NODE=10\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_s8r_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 8 &&
                     model.equation_count == 48,
                 "S8R 壳 ELSET 应展开 8 个节点生成 48 个方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合 ELSET：C3D8 节点只生成平移方程，B31/S4 节点再生成转动方程。 */
    snprintf(text, sizeof(text),
             "*NODE\n"
             "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "9,2,0,0\n10,3,0,0\n"
             "11,2,2,0\n12,3,2,0\n13,3,3,0\n14,2,3,0\n"
             "15,4,0,0\n16,20,30,40\n"
             "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=B31,ELSET=EB\n2,9,10\n"
             "*ELEMENT,TYPE=S4,ELSET=ESH\n3,11,12,13,14\n"
             "*ELSET,ELSET=EMIX\n1,2,3\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
             "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SHELL SECTION,ELSET=ESH,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,ELSET=EMIX,REF NODE=15,ROT NODE=16\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_structure_case("rb_mixed_elset.inp", text, &model, &spec,
                                  &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(model.rigid_bodies[0].node_count == 14 &&
                     model.equation_count == 60,
                 "混合 ELSET 应生成实体 8*3 加梁/壳 6*6 共 60 个方程");
    {
        ccx_int counts[14];
        size_t e;

        memset(counts, 0, sizeof(counts));
        for (e = 0; e < (size_t)model.equation_count; ++e) {
            ccx_int node = model.equations[e].terms[0].node_index;
            if (node >= 0 && node < 14) {
                ++counts[node];
            }
        }
        for (e = 0; e < 8; ++e) {
            STRUCT_CHECK(counts[e] == 3,
                         "混合 ELSET 中三维实体节点应只生成 3 个平移方程");
        }
        for (e = 8; e < 14; ++e) {
            STRUCT_CHECK(counts[e] == 6,
                         "混合 ELSET 中梁/壳节点应生成 6 个平移和转动方程");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 混合 NSET：实体节点 3 个方程，壳节点 6 个方程。 */
    {
        static const char *const prefix =
            "*NODE\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,2,0,0\n10,3,0,0\n"
            "11,2,2,0\n12,3,2,0\n13,3,3,0\n14,2,3,0\n"
            "20,4,0,0\n21,20,30,40\n"
            "*ELEMENT,TYPE=C3D8,ELSET=ESOL\n1,1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=S4,ELSET=ESH\n2,11,12,13,14\n"
            "*NSET,NSET=NMIX\n1,11\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
            "*SOLID SECTION,ELSET=ESOL,MATERIAL=EL\n"
            "*SHELL SECTION,ELSET=ESH,MATERIAL=EL\n0.1\n"
            "*RIGID BODY,NSET=NMIX,REF NODE=20,ROT NODE=21\n"
            "*STEP\n*STATIC\n*END STEP\n";

        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_error_init(&error);
        status = parse_structure_case("rb_mixed_nset.inp", prefix, &model,
                                      &spec, &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(model.rigid_bodies[0].node_count == 2 &&
                         model.equation_count == 9,
                     "混合 NSET 应按节点实际自由度生成 3+6 个方程");
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    /* 带转动自由度的弹簧节点作为从节点应明确拒绝。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n"
             "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,2\n"
             "*SPRING,ELSET=ES\n4\n10.\n"
             "*NSET,NSET=TOP\n2\n"
             "*RIGID BODY,NSET=TOP,REF NODE=1,ROT NODE=3\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_spring_rot.inp", text,
                                          CCX_ERR_UNSUPPORTED,
                                          "弹簧/阻尼器"),
                 "只连接带转动自由度弹簧的节点应明确报错");

    /* 壳节点转动自由度与已有 *EQUATION 依赖冲突应报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*EQUATION\n2\n2,6,1.,1,6,-1.\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_shell_eq_rot.inp", text, 0,
                                          "依赖自由度"),
                 "壳节点转角自由度已被 *EQUATION 约束时应明确报错");

    /* 两个刚性体块共享壳节点转动自由度应报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,2,0,0\n6,10,20,30\n"
             "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
             "*NSET,NSET=ALLS\n1,2,3,4\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*RIGID BODY,NSET=ALLS,REF NODE=5,ROT NODE=6\n"
             "*STEP\n*STATIC\n*END STEP\n");
    STRUCT_CHECK(rigid_parse_expect_error("rb_shell_overlap.inp", text, 0,
                                          "依赖自由度"),
                 "两个刚性体块共享壳节点转动自由度时应明确报错");

    /* 刚性体之后定义的 *EQUATION 重复依赖自由度由消元阶段明确报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=TIP\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
             "*EQUATION\n2\n2,5,1.,1,5,-1.\n"
             "*STEP\n*STATIC\n*END STEP\n");
    status = run_structure_case("rb_beam_eq_after.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "重复") != NULL,
                 "刚性体之后重复依赖自由度的 *EQUATION 应报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 两个刚性体互为 REF NODE 形成循环依赖应明确报错。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
             "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
             "*RIGID BODY,NSET=N1,REF NODE=2,ROT NODE=3\n"
             "*RIGID BODY,NSET=N2,REF NODE=1,ROT NODE=3\n"
             "*STEP\n*STATIC\n*END STEP\n");
    status = run_structure_case("rb_cycle.inp", text, &model, &spec,
                                &result, &error);
    STRUCT_CHECK(status != CCX_OK && strstr(error.message, "循环") != NULL,
                 "刚性体互为主从形成循环依赖应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
