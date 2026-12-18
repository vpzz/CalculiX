#include "test_core_common.h"

/*
 * 检查 *BEAM SECTION 的 OFFSET1/OFFSET2 解析、字段保存、正负零值、非法值、
 * PIPE/BOX 非零偏移解析与字段保存、非有限与未知选项错误、节点厚度拒绝以及接触/绑定组合拒绝。
 */
void test_beam_offset_parser(void)
{
    static const char *const format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT%s\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const pipe_zero_format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=%s%s\n"
        "%s\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonnumeric =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=abc\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_nan =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=nan\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_inf =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET2=inf\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSETX=0.1\n"
        "0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const pipe_nonfinite =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=PIPE,OFFSET1=nan\n"
        "0.05,0.01\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const box_unknown =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=BOX,OFFSETX=0.1\n"
        "0.1,0.1,0.01,0.01,0.01,0.01\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nodal_thickness =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET1=0.2,"
        "NODAL THICKNESS\n0.1,0.05\n1.,0.,0.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=RECT,OFFSET1=0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=RECT,OFFSET2=-0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_pipe_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=PIPE,OFFSET1=0.2\n"
        "0.05,0.01\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_box_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,0,0,2\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=ESHELL\n1,1,2,3,4\n"
        "*ELEMENT,TYPE=B31,ELSET=EBEAM\n2,5,6\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=ESHELL,MATERIAL=EL\n0.5\n"
        "*BEAM SECTION,ELSET=EBEAM,MATERIAL=EL,SECTION=BOX,OFFSET2=-0.1\n"
        "0.1,0.1,0.01,0.01,0.01,0.01\n1.,0.,0.\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[2048];
    int status;
    int i;

    {
        static const char *const options[6] = {
            "", ",OFFSET1=0.25", ",OFFSET1=-0.3", ",OFFSET2=0.2",
            ",OFFSET1=0.1,OFFSET2=-0.4", ",OFFSET1=0.,OFFSET2=0."
        };
        static const double expected1[6] = {0.0, 0.25, -0.3, 0.0, 0.1, 0.0};
        static const double expected2[6] = {0.0, 0.0, 0.0, 0.2, -0.4, 0.0};

        for (i = 0; i < 6; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), format, options[i]);
            status = parse_text_case("beam_offset_valid.inp", text, &model,
                                     &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1,
                  "带 OFFSET1/OFFSET2 的梁截面应已建立");
            CHECK(fabs(model.sections[0].beam_offset1 - expected1[i]) <
                      1.0e-14 &&
                      fabs(model.sections[0].beam_offset2 - expected2[i]) <
                          1.0e-14,
                  "梁截面应保存解析得到的 OFFSET1 和 OFFSET2 数值");
            CHECK(model.sections[0].offset == 0.0,
                  "梁截面不应修改壳/实体共用的 offset 字段");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const sections[2] = {"PIPE", "BOX"};
        static const char *const data[2] = {
            "0.05,0.01", "0.1,0.1,0.01,0.01,0.01,0.01"
        };
        static const char *const options[3] = {
            ",OFFSET1=0.,OFFSET2=0.",
            ",OFFSET1=0.2",
            ",OFFSET1=-0.1,OFFSET2=0.25"
        };
        static const double expected1[3] = {0.0, 0.2, -0.1};
        static const double expected2[3] = {0.0, 0.0, 0.25};
        int s;
        int o;

        for (s = 0; s < 2; ++s) {
            for (o = 0; o < 3; ++o) {
                ccx_error_init(&error);
                ccx_model_init(&model);
                ccx_analysis_spec_init(&spec);
                snprintf(text, sizeof(text), pipe_zero_format, sections[s],
                         options[o], data[s]);
                status = parse_text_case("beam_offset_pipe_box.inp", text,
                                         &model, &spec, &error);
                REQUIRE(status == CCX_OK, error.message);
                CHECK(model.sections[0].beam_offset1 ==
                          expected1[o] &&
                          model.sections[0].beam_offset2 == expected2[o],
                      "PIPE/BOX 应保存解析得到的 OFFSET1 和 OFFSET2");
                CHECK(model.sections[0].beam_shape == (s == 0 ? 3 : 4) &&
                          model.sections[0].beam_dim1 ==
                              model.sections[0].beam_params[0],
                      "PIPE/BOX 偏移截面应保留形状与尺寸参数");
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
    expect_parse_failure("beam_offset_nonnumeric.inp", nonnumeric,
                         "有限数值");
    expect_parse_failure("beam_offset_nan.inp", nonfinite_nan, "有限数值");
    expect_parse_failure("beam_offset_inf.inp", nonfinite_inf, "有限数值");
    expect_parse_failure("beam_offset_unknown.inp", unknown_option, "不支持");
    expect_parse_failure("beam_offset_pipe_nan.inp", pipe_nonfinite,
                         "有限数值");
    expect_parse_failure("beam_offset_box_unknown.inp", box_unknown,
                         "不支持");
    expect_parse_failure("beam_offset_nodal_thickness.inp", nodal_thickness,
                         "NODAL THICKNESS");
    expect_parse_failure("beam_offset_contact.inp", contact_beam_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_tie.inp", tie_beam_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_pipe_contact.inp", contact_pipe_offset,
                         "接触或绑定");
    expect_parse_failure("beam_offset_box_tie.inp", tie_box_offset,
                         "接触或绑定");
}

/*
 * 检查带转动自由度梁/壳节点的 *RIGID BODY 关键字解析和方程数量。
 */
void test_rigid_body_rotational_parser(void)
{
    static const char *const beam_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,10,20,30\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*NSET,NSET=TIP\n2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*RIGID BODY,NSET=TIP,REF NODE=3,ROT NODE=4\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const shell_case =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,2,0,0\n6,10,20,30\n"
        "*ELEMENT,TYPE=S4,ELSET=E1\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=E1,MATERIAL=EL\n0.1\n"
        "*RIGID BODY,ELSET=E1,REF NODE=5,ROT NODE=6\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("rb_rot_beam_parser.inp", beam_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.rigid_body_count == 1 &&
              model.rigid_bodies[0].node_count == 1 &&
              model.equation_count == 6,
          "梁节点刚性体应解析并生成 6 个自由度方程");
    CHECK(model.equations[3].term_count == 2 &&
              model.equations[3].terms[0].dof == 4 &&
              model.equations[3].terms[1].dof == 1 &&
              fabs(model.equations[3].terms[1].coefficient + 1.0) <
                  1.0e-12,
          "梁节点首个转动方程应把自由度 4 约束为 ROT 自由度 1");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_error_init(&error);
    status = parse_text_case("rb_rot_shell_parser.inp", shell_case, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.rigid_body_count == 1 &&
              model.rigid_bodies[0].node_count == 4 &&
              model.equation_count == 24,
          "S4 壳 ELSET 刚性体应解析并生成 4*6 个方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *KINEMATIC 转动自由度 4～6 的解析、方程生成、错误边界和
 * 耦合转角结果输出。
 */
void test_kinematic_rotational_parser(void)
{
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n";
    static const char *const solid_prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=E1\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=EL\n"
        "*SURFACE,TYPE=NODE,NAME=S\n2\n";
    static const char *const mixed_prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,0,1,0\n4,1,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EB\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ET\n2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EB,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.\n"
        "*SURFACE,TYPE=NODE,NAME=S\n2\n4\n";
    static const char *const torsion_output =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n3,0,0,2\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=CIRC\n"
        "0.1,0.1\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
        "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
        "*KINEMATIC\n4,6\n"
        "*STEP\n*STATIC\n*CLOAD\n3,6,1.\n"
        "*NODE PRINT,NSET=NALL\nROT\n*NODE FILE\nROT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[4096];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    double expected;
    double values[3];
    double frd_value = 0.0;
    int i;
    int status;

    /* 仅转动自由度 4～6：每个表面节点生成 3 个转动方程，参考节点转动被激活。 */
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("kin_rot_only.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 3, "仅转动耦合应生成 3 个方程");
    for (i = 0; i < 3; ++i) {
        CHECK(model.equations[i].term_count == 2 &&
                  model.equations[i].terms[0].node_index == 1 &&
                  model.equations[i].terms[0].dof == i + 4 &&
                  fabs(model.equations[i].terms[0].coefficient - 1.0) <
                      1.0e-12 &&
                  model.equations[i].terms[1].node_index == 2 &&
                  model.equations[i].terms[1].dof == i + 4 &&
                  fabs(model.equations[i].terms[1].coefficient + 1.0) <
                      1.0e-12,
              "转动耦合方程应为 theta_node - theta_ref = 0");
    }
    {
        unsigned char *active = NULL;
        status = ccx_analysis_build_active_mask(&model, &active, &error);
        REQUIRE(status == CCX_OK, error.message);
        CHECK(active[1 * 6 + 3] && active[1 * 6 + 4] && active[1 * 6 + 5] &&
                  active[2 * 6 + 3] && active[2 * 6 + 4] &&
                  active[2 * 6 + 5],
              "表面节点与无单元连接的参考节点转动自由度应为活动");
        free(active);
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单自由度范围只生成对应方程；1～6 范围同时生成平移方程和转动方程。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n5\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    status = parse_text_case("kin_rot_single.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 1 &&
              model.equations[0].terms[0].dof == 5 &&
              model.equations[0].terms[1].dof == 5,
          "单个转动自由度应只生成对应方程");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,3\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    status = parse_text_case("kin_all_dofs.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 6, "1～6 自由度应生成 6 个方程");
    CHECK(model.equations[0].term_count == 2 &&
              model.equations[0].terms[0].dof == 1 &&
              model.equations[0].terms[1].dof == 1,
          "r=(-1,0,0) 时 x 方向平移方程只含节点与参考节点同向项");
    CHECK(model.equations[1].term_count == 3 &&
              model.equations[1].terms[0].dof == 2 &&
              model.equations[1].terms[2].node_index == 2 &&
              model.equations[1].terms[2].dof == 6 &&
              fabs(model.equations[1].terms[2].coefficient - 1.0) <
                  1.0e-12,
          "平移-转动交叉项系数应符合 r 的刚体运动符号");
    CHECK(model.equations[3].terms[0].dof == 4 &&
              model.equations[4].terms[0].dof == 5 &&
              model.equations[5].terms[0].dof == 6,
          "后三个方程应为转动自由度 4～6");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 参考节点与表面节点重合（r=0）时平移方程不含交叉项且仍生成转动方程。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text),
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=E1\n1,1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*BEAM SECTION,ELSET=E1,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n"
             "*SURFACE,TYPE=NODE,NAME=TIP\n2\n"
             "*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n1,6\n*STEP\n*STATIC\n*END STEP\n");
    status = parse_text_case("kin_zero_offset.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.equation_count == 6 &&
              model.equations[0].term_count == 2 &&
              model.equations[1].term_count == 2 &&
              model.equations[2].term_count == 2 &&
              model.equations[3].term_count == 2,
          "r=0 时平移和转动方程都只含节点与参考节点两项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n0\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_zero.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,7\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_seven.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n6,4\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_reverse.inp", text, "1 到 6");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\nA\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_text.inp", text, "起始自由度");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_missing.inp", text, "缺少数据行");
    snprintf(text, sizeof(text),
             "%s*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_without_coupling.inp", text, "紧跟");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_missing_kinematic.inp", text, "KINEMATIC");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC,FOO=1\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,ORIENTATION=O1,"
             "CONSTRAINT NAME=C1\n*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_orientation.inp", text, "不存在的方向");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=3,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n5,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("kin_dof_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=99,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_bad_ref.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=0,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_zero_ref.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*COUPLING,SURFACE=TIP,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             beam_prefix);
    expect_parse_failure("coupling_missing_ref.inp", text, "REF NODE");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=9,SURFACE=S,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             solid_prefix);
    expect_parse_failure("kin_rotation_on_solid.inp", text, "转动自由度");
    snprintf(text, sizeof(text),
             "%s*COUPLING,REF NODE=5,SURFACE=S,CONSTRAINT NAME=C1\n"
             "*KINEMATIC\n4,6\n*STEP\n*STATIC\n*END STEP\n",
             mixed_prefix);
    expect_parse_failure("kin_rotation_mixed.inp", text, "转动自由度");

    /* 参考节点转动自由度无单元连接时，耦合转角结果及 DAT/FRD ROT 输出。 */
    {
        CcxStaticResult result;
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_text_case("kin_rot_torsion.inp", torsion_output,
                                 &model, &spec, &error);
        REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&model, &spec, &result, &error);
        REQUIRE(status == CCX_OK, error.message);
        expected = 1.0 / (400.0 * 3.14159265358979323846 *
                          0.1 * 0.1 * 0.1 * 0.1 / 32.0);
        CHECK(fabs(result.rotations[1 * 3 + 2] - expected) <
                  1.0e-7 * expected &&
                  fabs(result.rotations[2 * 3 + 2] - expected) <
                      1.0e-7 * expected,
              "耦合表面节点与参考节点转角应等于圆截面扭角 TL/(GJ)");
        CHECK(fabs(result.displacements[1 * 3 + 0]) < 1.0e-12 &&
                  fabs(result.displacements[1 * 3 + 1]) < 1.0e-12,
              "纯转动耦合不应产生平动位移");
        snprintf(base, sizeof(base), "%s/kin_rot_torsion", g_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        REQUIRE(status == CCX_OK, error.message);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz) for set"),
              "耦合算例 DAT 应写出节点转角块");
        REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                          values),
                "耦合算例 DAT 转角块应包含表面节点 2");
        CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
              "耦合算例 DAT 表面节点转角应与解析值一致");
        REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 3, 3,
                                          values),
                "耦合算例 DAT 转角块应包含参考节点 3");
        CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
              "耦合算例 DAT 参考节点转角应与解析值一致");
        CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 2, &frd_value) &&
                  fabs(frd_value - expected) < 1.0e-4 * expected,
              "耦合算例 FRD 表面节点 ROT 转角应与解析值一致");
        CHECK(read_frd_last_node_value(frd_path, "ROT", 3, 2, &frd_value) &&
                  fabs(frd_value - expected) < 1.0e-4 * expected,
              "耦合算例 FRD 参考节点 ROT 转角应与解析值一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
    }
    ccx_model_free(&model);
}

/*
 * 检查 MASS 点质量单元与 *MASS 关键字的解析、类型属性、活动自由度和错误边界。
 */
void test_mass_parser(void)
{
    static const char *const prefix =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n1,1\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    CcxElementType type = CCX_ELEMENT_T3D2;
    const CcxElementTypeInfo *info;
    unsigned char *active = NULL;
    ccx_int set_index;
    char text[4096];
    int status;

    CHECK(ccx_element_type_from_name("MASS", &type) &&
              type == CCX_ELEMENT_MASS,
          "MASS 单元类型名称应不区分大小写解析");
    CHECK(ccx_element_type_from_name("mass", &type) &&
              type == CCX_ELEMENT_MASS,
          "小写 mass 单元类型名称应解析");
    info = ccx_element_type_info(CCX_ELEMENT_MASS);
    REQUIRE(info != NULL, "MASS 单元类型信息应存在");
    CHECK(info->category == CCX_CATEGORY_MASS && info->node_count == 1 &&
              info->dof_per_node == 3 && info->integration_point_count == 0 &&
              info->face_count == 0,
          "MASS 单元应为单节点、3 平移自由度、无积分点和载荷面");

    /* 基本正例：单节点 MASS、ELSET、质量值、活动自由度。 */
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n2.5\n*STEP\n*STATIC\n*END STEP\n", prefix);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_basic.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.element_count == 1, "应解析一个 MASS 单元");
    CHECK(model.elements[0].type == CCX_ELEMENT_MASS &&
              model.elements[0].node_count == 1 &&
              model.elements[0].node_index[0] == 0,
          "MASS 单元应保存单个节点索引");
    CHECK(model.elements[0].mass_defined == 1 &&
              fabs(model.elements[0].mass_value - 2.5) < 1.0e-14,
          "MASS 单元应保存 *MASS 质量值");
    set_index = ccx_model_find_element_set(&model, "EM");
    CHECK(set_index != CCX_INDEX_NONE &&
              model.element_sets[set_index].count == 1,
          "*ELEMENT ELSET 应包含 MASS 单元");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0] && active[1] && active[2] && !active[3] &&
              !active[4] && !active[5],
          "仅连接 MASS 的节点应激活 3 个平移自由度");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 一个 *ELSET 汇总多个 MASS 单元，共用同一质量值。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=MASS\n1,1\n2,2\n"
             "*ELSET,ELSET=EM\n1\n"
             "*ELSET,ELSET=EM\n2\n"
             "*MASS,ELSET=EM\n3.5\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_multi.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.element_count == 2 &&
              model.elements[0].mass_defined &&
              model.elements[1].mass_defined &&
              fabs(model.elements[0].mass_value - 3.5) < 1.0e-14 &&
              fabs(model.elements[1].mass_value - 3.5) < 1.0e-14,
          "同一点质量集合的多个 MASS 单元应共用质量值");
    status = ccx_analysis_build_active_mask(&model, &active, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(active[0 * 6] && active[0 * 6 + 1] && active[0 * 6 + 2] &&
              active[1 * 6] && active[1 * 6 + 1] && active[1 * 6 + 2],
          "多个 MASS 节点应激活各自平移自由度");
    free(active);
    active = NULL;
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 不同 ELSET 的 MASS 块可赋予不同质量值。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=MASS,ELSET=E1\n1,1\n"
             "*ELEMENT,TYPE=MASS,ELSET=E2\n2,2\n"
             "*MASS,ELSET=E1\n1.0\n"
             "*MASS,ELSET=E2\n2.0\n"
             "*STEP\n*STATIC\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("mass_two_sets.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(fabs(model.elements[0].mass_value - 1.0) < 1.0e-14 &&
              fabs(model.elements[1].mass_value - 2.0) < 1.0e-14,
          "不同 ELSET 块应保存各自质量值");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 解析错误边界。 */
    snprintf(text, sizeof(text),
             "%s*MASS\n2.5\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_missing_elset.inp", text, "缺少 ELSET");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_missing_data.inp", text, "缺少完整");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n,\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_empty_data.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\nabc\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_text_data.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n0.0\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_zero.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n-1.0\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_negative.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\nnan\n*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_nan.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0e999\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_inf.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0,2.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_two_fields.inp", text, "正有限");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n2.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_two_rows.inp", text, "只能有一行");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=NO_SUCH\n1.0\n*STEP\n*STATIC\n*END STEP\n",
             prefix);
    expect_parse_failure("mass_unknown_set.inp", text, "不存在");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM,TEMPERATURE\n1.0\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_unknown_option.inp", text, "不支持选项");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n*MASS,ELSET=EM\n2.0\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_duplicate.inp", text, "重复");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=ET\n1,1,2\n"
             "*ELEMENT,TYPE=MASS,ELSET=EM\n2,3\n"
             "*MASS,ELSET=ET\n1.0\n*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("mass_wrong_set.inp", text, "只能赋予 MASS");
    snprintf(text, sizeof(text),
             "%s*MASS,ELSET=EM\n1.0\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EM,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_solid_section.inp", text, "点质量");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EC\n1,1,2,3,4,5,6,7,8\n"
             "*ELEMENT,TYPE=MASS,ELSET=EM\n2,8\n"
             "*ELSET,ELSET=MIX\n1,2\n"
             "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=MIX,MATERIAL=EL\n"
             "*MASS,ELSET=EM\n1.0\n*STEP\n*STATIC\n*END STEP\n");
    expect_parse_failure("mass_mixed_solid_section.inp", text, "点质量");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*MASS,ELSET=EM\n1.0\n*END STEP\n", prefix);
    expect_parse_failure("mass_inside_step.inp", text, "*STEP 之前");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*END STEP\n", prefix);
    expect_parse_failure("mass_undefined.inp", text, "缺少 *MASS 定义");
    expect_parse_failure("mass_extra_node.inp",
                         "*NODE\n1,0,0,0\n2,1,0,0\n"
                         "*ELEMENT,TYPE=MASS\n1,1,2\n"
                         "*STEP\n*STATIC\n*END STEP\n", "字段过多");
    expect_parse_failure("mass_unknown_node.inp",
                         "*NODE\n1,0,0,0\n"
                         "*ELEMENT,TYPE=MASS\n1,9\n"
                         "*STEP\n*STATIC\n*END STEP\n", "不存在的节点");
}

/*
 * 检查 *ELASTIC 的各向异性与正交各向异性解析、常数顺序、字段校验和组合拒绝。
 */
void test_anisotropic_elastic_parser(void)
{
    static const char *const mesh3d =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n";
    static const char *const aniso_constants =
        "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
        "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
        "260000.,270000.,280000.,290000.,500000.\n";
    static const char *const aniso_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n";
    static const char *const section_step =
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const diag21 =
        "1000.,0.,2000.,0.,0.,3000.,0.,0.,0.,400.,0.,0.,0.,0.,500.,"
        "0.,0.,0.,0.,0.,600.\n";
    static const char *const nonpd21 =
        "1000.,1500.,1000.,0.,0.,1000.,0.,0.,0.,500.,0.,0.,0.,400.,0.,"
        "0.,0.,0.,0.,0.,300.\n";
    static const char *const ortho_material =
        "*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ORTHO\n"
        "1200,400,1200,400,400,1200,400,400\n400\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;
    int j;

    /* 官方顺序 21 常数分三行累计：检查全部关键映射和对称性。 */
    snprintf(text, sizeof(text), "%s%s%s%s", mesh3d, aniso_material,
             aniso_constants, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_basic.inp", text, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.material_count == 1, "应解析一个材料");
    CHECK(model.materials[0].elastic_defined &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性材料应标记 ANISOTROPIC 类型");
    CHECK(model.materials[0].young == 0.0 &&
              model.materials[0].poisson == 0.0,
          "各向异性材料不应使用各向同性 E、nu 字段");
    CHECK(fabs(model.materials[0].elastic_matrix[0] - 300000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[1] - 110000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[2] - 130000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[3] - 160000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[4] - 200000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[5] - 250000.0) < 1.0e-6,
          "各向异性正应力-剪应力耦合常数映射错误");
    CHECK(fabs(model.materials[0].elastic_matrix[7] - 320000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[8] - 140000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[9] - 170000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[10] - 210000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[11] - 260000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[14] - 350000.0) < 1.0e-6,
          "各向异性 yy、zz 刚度和耦合常数映射错误");
    CHECK(fabs(model.materials[0].elastic_matrix[21] - 390000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[23] - 280000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[28] - 440000.0) < 1.0e-6 &&
              fabs(model.materials[0].elastic_matrix[35] - 500000.0) < 1.0e-6,
          "各向异性剪切刚度映射错误");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            CHECK(fabs(model.materials[0].elastic_matrix[i * 6 + j] -
                       model.materials[0].elastic_matrix[j * 6 + i]) < 1.0e-9,
                  "各向异性刚度矩阵应保持对称");
        }
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 单行 21 常数对角矩阵：验证单行累计和零耦合项。 */
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, diag21,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_single_line.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              fabs(model.materials[0].elastic_matrix[0] - 1000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[7] - 2000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[14] - 3000.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 500.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 600.0) < 1.0e-12 &&
              model.materials[0].elastic_matrix[1] == 0.0,
          "单行各向异性对角常数应正确映射");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 旧格式两行 ORTHO：8+1 个常数，正应力与剪应力无耦合。 */
    snprintf(text, sizeof(text), "%s%s%s", mesh3d, ortho_material,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("ortho_two_lines.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
              fabs(model.materials[0].elastic_matrix[0] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[1] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[2] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[7] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[8] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[14] - 1200.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[21] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[28] - 400.0) < 1.0e-12 &&
              fabs(model.materials[0].elastic_matrix[35] - 400.0) < 1.0e-12 &&
              model.materials[0].elastic_matrix[3] == 0.0,
          "正交各向异性 9 常数应正确填充对角与剪切项");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* ORTHOTROPIC 别名与单行 9 常数。 */
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHOTROPIC\n"
             "1200,400,1200,400,400,1200,400,400,400\n%s",
             mesh3d, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("orthotropic_alias.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
              fabs(model.materials[0].elastic_matrix[35] - 400.0) < 1.0e-12,
          "TYPE=ORTHOTROPIC 应按正交各向异性解析");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 字段不足、多余/温度列、非数值和非有限值。 */
    snprintf(text, sizeof(text),
             "%s*MATERIAL,NAME=EL\n*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,110000.,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "%s", mesh3d, section_step);
    expect_parse_failure("aniso_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s%s%s1.0\n%s", mesh3d, aniso_material,
             aniso_constants, section_step);
    expect_parse_failure("aniso_extra.inp", text, "只接受 21");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,abc,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.\n%s",
             mesh3d, section_step);
    expect_parse_failure("aniso_non_numeric.inp", text, "有限数");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n"
             "300000.,1e999,320000.,130000.,140000.,350000.,160000.,170000.,\n"
             "180000.,390000.,200000.,210000.,220000.,230000.,440000.,250000.,\n"
             "260000.,270000.,280000.,290000.,500000.\n%s",
             mesh3d, section_step);
    expect_parse_failure("aniso_non_finite.inp", text, "有限数");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, nonpd21,
             section_step);
    expect_parse_failure("aniso_non_pd.inp", text, "正定");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHO\n"
             "1200,400,1200,400,400,1200,400,400,400,400,1.\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_extra.inp", text, "只接受 9");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=ORTHO\n1200,400,1200,400,400,1200,400,400\n%s",
             mesh3d, section_step);
    expect_parse_failure("ortho_missing.inp", text, "数据不完整");
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n"
             "*ELASTIC,TYPE=UNKNOWN\n1000.,0.3\n%s", mesh3d, section_step);
    expect_parse_failure("elastic_unknown_type.inp", text, "不支持");

    /* 与塑性、蠕变、超弹性、热膨胀组合和重复定义均拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s*PLASTIC\n300.,0.\n%s", mesh3d,
             aniso_material, aniso_constants, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_plastic_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              model.materials[0].plastic_defined == 1,
          "三维实体各向异性线弹性应接受 *PLASTIC");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s*CREEP,LAW=NORTON\n1.,2.\n%s",
             mesh3d, aniso_material, aniso_constants, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_creep_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC &&
              model.materials[0].creep_defined == 1 &&
              fabs(model.materials[0].creep_a - 1.0) < 1.0e-15 &&
              fabs(model.materials[0].creep_n - 2.0) < 1.0e-15,
          "三维实体各向异性线弹性应接受 *CREEP 并保存 Norton 参数");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s*EXPANSION\n1e-5\n%s", mesh3d,
             aniso_material, aniso_constants, section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_expansion_ok.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_defined == 1 &&
              model.materials[0].expansion_type ==
                  CCX_EXPANSION_ISOTROPIC,
          "各向异性线弹性实体应接受常值 *EXPANSION");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s*MATERIAL,NAME=EL\n*EXPANSION\n1e-5\n"
             "*ELASTIC,TYPE=ANISOTROPIC\n%s%s", mesh3d, aniso_constants,
             section_step);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_expansion_first_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].expansion_defined == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "*EXPANSION 先于各向异性弹性定义应允许");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s%s%s*HYPERELASTIC,NEO HOOKE\n0.5,0.01\n%s",
             mesh3d, aniso_material, aniso_constants, section_step);
    expect_parse_failure("aniso_hyperelastic.inp", text, "HYPERELASTIC");
    snprintf(text, sizeof(text), "%s%s%s*ELASTIC,TYPE=ANISOTROPIC\n%s%s",
             mesh3d, aniso_material, aniso_constants, aniso_constants,
             section_step);
    expect_parse_failure("aniso_duplicate.inp", text, "重复定义");

    /* 各向异性弹性实体接受温度载荷输入；非零初始温度仍允许。 */
    snprintf(text, sizeof(text),
             "%s%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n*END STEP\n",
             mesh3d, aniso_material, aniso_constants);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_temperature_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.temperature_count == model.node_count &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性弹性实体应接受温度载荷输入");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 二维实体、轴对称与壳使用各向异性材料允许；桁架、梁明确拒绝。 */
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_plane_stress.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.material_count == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性材料应允许用于平面应力实体单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "*NODE\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
             "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_axisym.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.material_count == 1 &&
              model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性材料应允许用于轴对称实体单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_truss.inp", text, "只支持实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
             "%s%s*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
             "0.1,0.1\n0.,1.,0.\n*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    expect_parse_failure("aniso_beam.inp", text, "只支持实体单元");
    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
             "%s%s*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
             "*STEP\n*STATIC\n*END STEP\n",
             aniso_material, aniso_constants);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("aniso_shell.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ANISOTROPIC,
          "各向异性材料应允许用于平面壳单元");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    /* 接触/绑定与各向异性材料组合明确拒绝。 */
    snprintf(text, sizeof(text), "%s%s%s*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
             "*SURFACE,NAME=SSLAV,TYPE=NODE\nNALL\n"
             "*SURFACE,NAME=SMAST\n1,S1\n"
             "*TIE,NAME=T1\nSSLAV,SMAST\n"
             "*STEP\n*STATIC\n*END STEP\n",
             mesh3d, aniso_material, aniso_constants);
    expect_parse_failure("aniso_tie.inp", text, "接触或绑定");
}
