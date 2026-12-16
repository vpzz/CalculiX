#include "test_core_common.h"

/*
 * 检查模块级桁架几何、局部刚度、整体刚度、刚体平移和轴向变形关系。
 */
void test_truss_stiffness(void)
{
    CcxMaterial material;
    CcxTrussGeometry geometry;
    CcxError error;
    double node1[3] = {0.0, 0.0, 0.0};
    double node2[3] = {2.0, 0.0, 0.0};
    double local[4];
    double global[36];
    double rigid[6] = {0.1, -0.2, 0.3, 0.1, -0.2, 0.3};
    double extension[6] = {0.0, 0.0, 0.0, 0.001, 0.0, 0.0};
    double expected[6] = {-1.0, 0.0, 0.0, 1.0, 0.0, 0.0};
    double force[6];
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "TEST");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;

    status = ccx_truss_geometry(node1, node2, &geometry, &error);
    REQUIRE(status == CCX_OK, "桁架几何计算失败");
    CHECK(fabs(geometry.length - 2.0) < 1.0e-12, "桁架长度应为 2");
    CHECK(fabs(geometry.direction[0] - 1.0) < 1.0e-12, "方向应沿 x 轴");
    CHECK(fabs(geometry.direction[1]) < 1.0e-12, "方向 y 分量应为零");
    CHECK(fabs(geometry.direction[2]) < 1.0e-12, "方向 z 分量应为零");

    status = ccx_truss_local_stiffness(&geometry, &material, 2.0, local,
                                       &error);
    REQUIRE(status == CCX_OK, "局部刚度计算失败");
    CHECK(fabs(local[0] - 1000.0) < 1.0e-12, "局部刚度 K11 错误");
    CHECK(fabs(local[1] + 1000.0) < 1.0e-12, "局部刚度 K12 错误");
    CHECK(fabs(local[2] + 1000.0) < 1.0e-12, "局部刚度 K21 错误");
    CHECK(fabs(local[3] - 1000.0) < 1.0e-12, "局部刚度 K22 错误");

    status = ccx_truss_stiffness(&geometry, &material, 2.0, global, &error);
    REQUIRE(status == CCX_OK, "整体刚度计算失败");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            CHECK(fabs(global[i * 6 + j] - global[j * 6 + i]) < 1.0e-12,
                  "整体刚度矩阵应对称");
        }
    }
    for (i = 0; i < 6; ++i) {
        force[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            force[i] += global[i * 6 + j] * rigid[j];
        }
        CHECK(fabs(force[i]) < 1.0e-10, "刚体平移应产生零节点力");
    }
    for (i = 0; i < 6; ++i) {
        force[i] = 0.0;
        for (j = 0; j < 6; ++j) {
            force[i] += global[i * 6 + j] * extension[j];
        }
        CHECK(fabs(force[i] - expected[i]) < 1.0e-10,
              "轴向变形对应的单元端力错误");
    }
}

/*
 * 解析并求解单杆轴向拉伸输入，检查位移、应力、杆力、反力和节点平衡。
 */
void test_single_bar(void)
{
    static const char *const input =
        "*NODE\n"
        "1,0,0,0\n"
        "2,2,0,0\n"
        "*ELEMENT,TYPE=T3D2\n"
        "1,1,2\n"
        "*NSET,NSET=ALL\n"
        "1,2\n"
        "*NSET,NSET=FIXED\n"
        "1\n"
        "*ELSET,ELSET=ROD\n"
        "1\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "200E9,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1E-4\n"
        "*BOUNDARY\n"
        "FIXED,1,3\n"
        "2,2,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1000\n"
        "*EL PRINT,ELSET=ROD,FREQUENCY=1\n"
        "S\n"
        "*NODE PRINT,NSET=ALL,FREQUENCY=1\n"
        "U,RF\n"
        "*NODE FILE,OUTPUT=3D\n"
        "U,RF\n"
        "*EL FILE,OUTPUT=3D\n"
        "S,NOE\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char output_base[512];
    char path[1024];
    int length;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("single_bar.inp", input, &model, &spec, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    status = ccx_analyze_static(&model, &spec, &result, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    CHECK(result.free_dof_count == 1, "单杆应只有一个自由方程");
    CHECK(fabs(result.displacements[3] - 1.0e-4) < 1.0e-12,
          "杆端轴向位移应为 FL/(EA)");
    CHECK(fabs(result.displacements[0]) < 1.0e-15, "固定端位移应为零");
    CHECK(fabs(result.element_axial_stress[0] - 1.0e7) < 1.0e-3,
          "杆轴向应力应为 F/A");
    CHECK(fabs(result.element_axial_force[0] - 1000.0) < 1.0e-6,
          "杆轴向力应为 1000");
    CHECK(fabs(result.reactions[0] + 1000.0) < 1.0e-6,
          "固定端 x 反力应为 -1000");
    CHECK(fabs(result.reactions[1]) < 1.0e-9, "固定端 y 反力应为零");
    CHECK(fabs(result.reactions[2]) < 1.0e-9, "固定端 z 反力应为零");
    CHECK(fabs(result.reactions[3]) < 1.0e-8, "自由端 x 平衡残差应为零");
    CHECK(result.max_free_residual < 1.0e-8, "自由节点平衡残差过大");
    CHECK(fabs(result.reactions[0] + result.reactions[3] + 1000.0) < 1.0e-6,
          "外载与支反力总和应为零");

    length = snprintf(output_base, sizeof(output_base), "%s/single_bar", g_workdir);
    REQUIRE(length >= 0 && (size_t)length < sizeof(output_base),
            "单杆输出路径过长");
    status = ccx_output_write_results(&model, &spec, &result, output_base,
                                      &error);
    REQUIRE(status == CCX_OK, "单杆结果文件写出失败");
    snprintf(path, sizeof(path), "%s.dat", output_base);
    CHECK(file_contains(path, "displacements"), ".dat 缺少节点位移块");
    CHECK(file_contains(path, "forces"), ".dat 缺少节点反力块");
    CHECK(file_contains(path, "stresses"), ".dat 缺少单元应力块");
    CHECK(file_contains(path, "1.000000E-04"), ".dat 位移数值错误");
    snprintf(path, sizeof(path), "%s.frd", output_base);
    CHECK(file_contains(path, "-4  DISP"), ".frd 缺少位移块");
    CHECK(file_contains(path, "-4  FORC"), ".frd 缺少反力块");
    CHECK(file_contains(path, "-4  STRESS"), ".frd 缺少应力块");
    CHECK(file_contains(path, " 9999"), ".frd 缺少结束标记");

cleanup:
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 解析并求解两杆平面桁架，检查非对角刚度耦合、双自由方程和杆力分配。
 */
void test_two_bar_truss(void)
{
    static const char *const input =
        "*NODE,NSET=ALL\n"
        "1,0,0,0\n"
        "2,2,0,0\n"
        "3,0,2,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=BARS\n"
        "1,1,2\n"
        "2,3,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=BARS,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "3,1,3\n"
        "2,3,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
        "*NODE PRINT,NSET=ALL\n"
        "U,RF\n"
        "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("two_bar_truss.inp", input, &model, &spec, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    status = ccx_analyze_static(&model, &spec, &result, &error);
    if (status != CCX_OK) {
        CHECK(0, error.message);
        goto cleanup;
    }
    CHECK(result.free_dof_count == 2, "两杆桁架应有两个自由方程");
    CHECK(fabs(result.displacements[3] - 2.0e-3) < 1.0e-12,
          "两杆桁架节点 2 的 x 位移错误");
    CHECK(fabs(result.displacements[4] - 2.0e-3) < 1.0e-12,
          "非对角刚度耦合对应的 y 位移错误");
    CHECK(fabs(result.displacements[5]) < 1.0e-15,
          "受约束的 z 位移应为零");
    CHECK(fabs(result.element_axial_stress[0] - 1.0) < 1.0e-10,
          "第一根杆的轴向应力应为 1");
    CHECK(fabs(result.element_axial_stress[1]) < 1.0e-10,
          "第二根杆的轴向应力应为零");
    CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-8,
          "固定节点 1 的 x 反力应为 -1");
    CHECK(result.max_free_residual < 1.0e-8,
          "两杆桁架自由节点平衡残差过大");

cleanup:
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *NODAL THICKNESS 与 *SHELL SECTION,NODAL THICKNESS 的解析、字段保存
 * 和错误边界。
 */
void test_nodal_thickness_parser(void)
{
    static const char *const valid =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=NS1\n2,3\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.,NODAL THICKNESS\n"
        "0.5\n"
        "*NODAL THICKNESS\n"
        "1,0.1\nNS1,0.2\n4,0.4\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_node =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n2,0.1\n3,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\n1,0.1\n1,0.2\n2,0.1\n3,0.1\n4,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonpositive =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,nan\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_node =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n9,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_set =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\nMISSING,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const empty_data =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const inside_step =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*STEP\n*STATIC\n*NODAL THICKNESS\n1,0.1\n*END STEP\n";
    static const char *const beam_multi_value =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1,0.1,0.2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const beam_section_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,"
        "NODAL THICKNESS\n0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonzero_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.1,"
        "NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const option_with_value =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS=1\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS,FOO=1\n1,0.1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_thickness =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*NODAL THICKNESS\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const section_before_nodal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_nodal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,NODAL THICKNESS\n0.5\n"
        "*NODAL THICKNESS\nNALL,0.2\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("nodal_thickness_valid.inp", valid, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.section_count == 1, "壳截面应已建立");
    CHECK(model.sections[0].nodal_thickness == 1,
          "壳截面应保存 NODAL THICKNESS 标志");
    CHECK(fabs(model.sections[0].area - 0.5) < 1.0e-14,
          "壳截面名义厚度应保留");
    CHECK(ccx_model_get_nodal_thickness(&model, 0, NULL) == 1 &&
              fabs(model.nodes[0].nodal_thickness - 0.1) < 1.0e-14,
          "节点 1 厚度应为 0.1");
    for (i = 1; i <= 2; ++i) {
        CHECK(model.nodes[i].nodal_thickness_defined &&
                  fabs(model.nodes[i].nodal_thickness - 0.2) < 1.0e-14,
              "节点集展开后的节点厚度应为 0.2");
    }
    CHECK(model.nodes[3].nodal_thickness_defined &&
              fabs(model.nodes[3].nodal_thickness - 0.4) < 1.0e-14,
          "节点 4 厚度应为 0.4");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = parse_text_case("nodal_thickness_before_section.inp",
                             section_before_nodal, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.sections[0].nodal_thickness == 1,
          "节点厚度置于截面之前也应解析成功");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("shell_section_nodal_offset_ok.inp",
                             nonzero_offset, &model, &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.sections[0].nodal_thickness == 1 &&
              fabs(model.sections[0].offset - 0.1) < 1.0e-14,
          "壳截面 OFFSET 与 NODAL THICKNESS 组合应解析成功并保存字段");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    expect_parse_failure("nodal_thickness_missing_node.inp", missing_node,
                         "缺少节点");
    expect_parse_failure("nodal_thickness_duplicate.inp", duplicate, "重复");
    expect_parse_failure("nodal_thickness_nonpositive.inp", nonpositive, "正");
    expect_parse_failure("nodal_thickness_nonfinite.inp", nonfinite, "有限");
    expect_parse_failure("nodal_thickness_unknown_node.inp", unknown_node,
                         "不存在");
    expect_parse_failure("nodal_thickness_unknown_set.inp", unknown_set,
                         "不存在");
    expect_parse_failure("nodal_thickness_empty.inp", empty_data, "缺少数据");
    expect_parse_failure("nodal_thickness_inside_step.inp", inside_step,
                         "*STEP 之前");
    expect_parse_failure("nodal_thickness_beam_multi.inp", beam_multi_value,
                         "未支持");
    expect_parse_failure("beam_section_nodal_thickness.inp",
                         beam_section_option, "未支持");
    expect_parse_failure("shell_section_nodal_value.inp", option_with_value,
                         "无值选项");
    expect_parse_failure("nodal_thickness_option.inp", unknown_option,
                         "不支持");
    expect_parse_failure("nodal_thickness_missing_value.inp", missing_thickness,
                         "需要");
    expect_parse_failure("nodal_thickness_contact.inp", contact_nodal,
                         "接触或绑定");
}

/*
 * 检查 *SHELL SECTION 的 OFFSET 解析、字段保存及与节点厚度、实体和梁截面的
 * 组合限制。
 */
void test_shell_offset_parser(void)
{
    static const char *const format =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL%s\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonnumeric =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=abc\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_nan =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=nan\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const nonfinite_inf =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=inf\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unknown_option =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSETX=0.1\n0.5\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const solid_nonzero_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n"
        "1.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const beam_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT,OFFSET=0.2\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const contact_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n0.5\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const tie_offset =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0.5,0.1\n"
        "*NSET,NSET=NSLAV\n5\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.2\n0.5\n"
        "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*TIE,NAME=T1,POSITION TOLERANCE=0.01,ADJUST=NO\n"
        "SSLAV,SMAST\n"
        "*STEP\n*STATIC\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    char text[1024];
    int status;

    {
        static const char *const options[4] = {
            ",OFFSET=0.25", ",OFFSET=-0.3", ",OFFSET=0.", ""
        };
        static const double expected[4] = {0.25, -0.3, 0.0, 0.0};
        int i;

        for (i = 0; i < 4; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), format, options[i]);
            status = parse_text_case("shell_offset_valid.inp", text, &model,
                                     &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1,
                  "带 OFFSET 的壳截面应已建立");
            CHECK(fabs(model.sections[0].offset - expected[i]) < 1.0e-14,
                  "壳截面应保存解析得到的 OFFSET 数值");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const combined[2] = {
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=-0.2,"
            "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n",
            "*SHELL SECTION,ELSET=EALL,MATERIAL=EL,OFFSET=0.25,"
            "NODAL THICKNESS\n0.5\n*NODAL THICKNESS\nNALL,0.1\n"
        };
        static const double expected_combined[2] = {-0.2, 0.25};
        int i;
        static const char *const prefix =
            "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
            "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n";

        for (i = 0; i < 2; ++i) {
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            snprintf(text, sizeof(text), "%s%s*STEP\n*STATIC\n*END STEP\n",
                     prefix, combined[i]);
            status = parse_text_case("shell_offset_nodal_combined.inp", text,
                                     &model, &spec, &error);
            REQUIRE(status == CCX_OK, error.message);
            CHECK(model.section_count == 1 &&
                      fabs(model.sections[0].offset -
                           expected_combined[i]) < 1.0e-14 &&
                      model.sections[0].nodal_thickness == 1,
                  "壳截面 OFFSET 与 NODAL THICKNESS 组合应解析并保存两项字段");
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    expect_parse_failure("shell_offset_nonnumeric.inp", nonnumeric,
                         "有限数值");
    expect_parse_failure("shell_offset_nan.inp", nonfinite_nan, "有限数值");
    expect_parse_failure("shell_offset_inf.inp", nonfinite_inf, "有限数值");
    expect_parse_failure("shell_offset_unknown.inp", unknown_option, "不支持");
    expect_parse_failure("solid_section_offset_nonzero.inp",
                         solid_nonzero_offset, "OFFSET");
    expect_parse_failure("beam_section_offset.inp", beam_offset, "不支持");
    expect_parse_failure("contact_shell_offset.inp", contact_offset,
                         "接触或绑定");
    expect_parse_failure("tie_shell_offset.inp", tie_offset, "接触或绑定");
}

/*
 * 检查 *DSLOAD 的解析、表面展开、振幅关联、壳面 1/2 约定和错误边界。
 */
void test_dsload_parser(void)
{
    static const char *const solid_input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,1.\n"
        "*SURFACE,NAME=S_TOP\n1,S2\n"
        "*SURFACE,NAME=S_SET\nEALL,S1\n"
        "*SURFACE,NAME=S_MULTI\n1,S2\n1,S6\n"
        "*STEP\n*STATIC\n"
        "*DSLOAD,AMPLITUDE=A1\n"
        "S_TOP,P,-1.\n"
        "S_SET,p,2.0\n"
        "*DSLOAD\n"
        "S_MULTI,P,3.5\n"
        "*END STEP\n";
    static const char *const shell_input =
        "*NODE\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n"
        "*SURFACE,NAME=S1F\n1,S1\n"
        "*SURFACE,NAME=S2F\n1,S2\n"
        "*STEP\n*STATIC\n*DSLOAD\n"
        "S1F,P,2.5\nS2F,P,2.5\n"
        "*END STEP\n";
    static const char *const cube_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*SURFACE,NAME=S1\n1,S2\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dsload_solid.inp", solid_input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 4, "DSLOAD 应展开为 4 条压力记录");
    {
        static const int faces[4] = {2, 1, 2, 6};
        static const double magnitudes[4] = {-1.0, 2.0, 3.5, 3.5};
        static const ccx_int amplitudes[4] = {0, 0, -1, -1};
        int i;

        for (i = 0; i < 4; ++i) {
            CHECK(model.dloads[i].kind == CCX_DLOAD_PRESSURE,
                  "实体表面应生成实体面压力记录");
            CHECK(model.dloads[i].element_index == 0,
                  "表面应展开到所属实体单元");
            CHECK(model.dloads[i].face == faces[i],
                  "表面面编号应正确展开");
            CHECK(fabs(model.dloads[i].magnitude - magnitudes[i]) <
                      1.0e-14,
                  "表面压力值应保持原值");
            CHECK(model.dloads[i].amplitude_index == amplitudes[i],
                  "DSLOAD 振幅应只在带 AMPLITUDE 的块关联");
        }
    }
    CHECK(model.surfaces[0].face_count == 1 &&
              model.surfaces[1].face_count == 1 &&
              model.surfaces[2].face_count == 2,
          "三个表面的面记录数量应正确");
    {
        double pressure = 1.0;
        ccx_int amplitude = -1;
        model.elements[0].type = CCX_ELEMENT_T3D2;
        ccx_error_init(&error);
        status = ccx_model_add_surface_pressure(&model, 0, pressure,
                                                amplitude, &error);
        CHECK(status != CCX_OK &&
                  strstr(error.message, "只支持实体和壳") != NULL,
              "不支持的面单元类别应明确报错");
        model.elements[0].type = CCX_ELEMENT_C3D8;
        model.surfaces[0].face_count = 0;
        ccx_error_init(&error);
        status = ccx_model_add_surface_pressure(&model, 0, pressure,
                                                amplitude, &error);
        CHECK(status != CCX_OK &&
                  strstr(error.message, "没有单元面") != NULL,
              "面列表为空的表面应明确报错");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("dsload_shell.inp", shell_input, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(model.dload_count == 2, "壳表面应展开为 2 条壳压力记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[0].face == 1 &&
              fabs(model.dloads[0].magnitude - 2.5) < 1.0e-14 &&
              model.dloads[0].amplitude_index == -1,
          "壳面 S1 压力应沿用既有壳压力方向");
    CHECK(model.dloads[1].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[1].face == 2 &&
              fabs(model.dloads[1].magnitude + 2.5) < 1.0e-14,
          "壳面 S2 压力方向应相对 S1 取反");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n%s*END STEP\n",
             cube_prefix, "*DSLOAD\nS1,P1,1.\n");
    status = parse_text_case("dsload_bad_label.inp", text, &model, &spec,
                             &error);
    CHECK(status != CCX_OK && strstr(error.message, "不支持") != NULL,
          "DSLOAD 非 P 标签应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    {
        static const char *const blocks[] = {
            "*DSLOAD\nS1,P\n",
            "*DSLOAD\nS1,P,1.,2.\n",
            "*DSLOAD\nS1,P,nan\n",
            "*DSLOAD\nMISSING,P,1.\n",
            "*DSLOAD\nS1,GRAV,1.\n",
            "*DSLOAD,FOO=1\nS1,P,1.\n",
            "*DSLOAD,AMPLITUDE=NOPE\nS1,P,1.\n"
        };
        static const char *const needles[] = {
            "3 个字段", "3 个字段", "有限", "不存在", "不支持", "不支持",
            "不存在"
        };
        size_t i;

        for (i = 0; i < sizeof(blocks) / sizeof(blocks[0]); ++i) {
            char name[64];

            snprintf(text, sizeof(text),
                     "%s*STEP\n*STATIC\n%s*END STEP\n", cube_prefix,
                     blocks[i]);
            snprintf(name, sizeof(name), "dsload_error_%d.inp", (int)i);
            expect_parse_failure(name, text, needles[i]);
        }
    }

    snprintf(text, sizeof(text),
             "%s*SURFACE,NAME=SN,TYPE=NODE\n1\n"
             "*STEP\n*STATIC\n*DSLOAD\nSN,P,1.\n*END STEP\n",
             cube_prefix);
    expect_parse_failure("dsload_node_surface.inp", text, "单元面");

    snprintf(text, sizeof(text),
             "%s*DSLOAD\nS1,P,1.\n*STEP\n*STATIC\n*END STEP\n",
             cube_prefix);
    expect_parse_failure("dsload_outside_step.inp", text, "必须位于");
}

/*
 * 检查缺失材料、非法截面、缺失弹性常数、重复定义和未支持关键字或选项。
 */
void test_input_errors(void)
{
    static const char *const missing_material =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=MISSING\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const illegal_section =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n0\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const missing_elastic =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_node =
        "*NODE\n1,0,0,0\n1,1,0,0\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_element =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n1,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_material =
        "*NODE\n1,0,0,0\n"
        "*MATERIAL,NAME=STEEL\n*MATERIAL,NAME=STEEL\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_section =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const duplicate_boundary =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*BOUNDARY\n1,1,2\n1,2,3\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unsupported_card =
        "*NODE,NSET=ALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n1,1,2\n"
        "*MATERIAL,NAME=STEEL\n*ELASTIC\n1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n1\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*MODAL DAMPING\n*END STEP\n";
    static const char *const unsupported_element =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=C3D8I,ELSET=SOLID\n1,1,2\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const unsupported_option =
        "*NODE,NSET=ALL,FOO=1\n1,0,0,0\n"
        "*STEP\n*STATIC\n*END STEP\n";

    expect_parse_failure("missing_material.inp", missing_material, "材料");
    expect_parse_failure("illegal_section.inp", illegal_section, "截面");
    expect_parse_failure("missing_elastic.inp", missing_elastic, "ELASTIC");
    expect_parse_failure("duplicate_node.inp", duplicate_node, "重复");
    expect_parse_failure("duplicate_element.inp", duplicate_element, "重复");
    expect_parse_failure("duplicate_material.inp", duplicate_material, "重复");
    expect_parse_failure("duplicate_section.inp", duplicate_section, "重复");
    expect_parse_failure("duplicate_boundary.inp", duplicate_boundary, "重复");
    expect_parse_failure("unsupported_card.inp", unsupported_card, "未支持");
    expect_parse_failure("unsupported_element.inp", unsupported_element, "不支持");
    expect_parse_failure("unsupported_option.inp", unsupported_option, "不支持");
}

