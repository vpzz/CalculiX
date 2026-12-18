#include "test_core_common.h"

/*
 * 检查 *DLOAD CENTRIF 的解析、错误边界和 *EL PRINT,CENT 请求。
 */
void test_centrifugal_parser(void)
{
    static const char *const amplitude_block =
        "*DLOAD,AMPLITUDE=A1\n"
        "EALL,CENTRIF,2.5,0.1,0.2,0.3,0.,0.,2.\n";
    static const char *const element_block =
        "*DLOAD\n"
        "1,CENTRIF,2.5,0.1,0.2,0.3,0.,0.,2.\n";
    static const char *const print_block =
        "*EL PRINT,ELSET=EALL\nS,CENT\n";
    static const char *const pre_step =
        "*AMPLITUDE,NAME=A1\n0.,0.\n1.,1.\n";
    static const char *const density = "*DENSITY\n2.\n";
    static const char *const plane_bad_axis =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,1.,0.,0.\n*END STEP\n";
    static const char *const cax_bad_axis =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const cax_bad_center =
        "*NODE,NSET=NALL\n1,1,0,0\n2,2,0,0\n3,2,1,0\n4,1,1,0\n"
        "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.5,0.,0.,0.,1.,0.\n*END STEP\n";
    static const char *const spring_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=EALL\n1,1,2\n"
        "*SPRING,ELSET=EALL\n10.\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    static const char *const dashpot_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=DASHPOTA,ELSET=EALL\n1,1,2\n"
        "*DASHPOT,ELSET=EALL\n0.5\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    REQUIRE(build_centrifugal_cube(text, sizeof(text), pre_step, density,
                                   amplitude_block, print_block),
            "构造离心载荷集合输入失败");
    status = parse_text_case("centrif_set.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK, "集合形式 CENTRIF 应解析成功");
    if (status == CCX_OK) {
        CHECK(model.dload_count == 1 &&
                  model.dloads[0].kind == CCX_DLOAD_CENTRIF,
              "应生成一个 CENTRIF 分布载荷记录");
        CHECK(model.dloads[0].element_index == 0,
              "CENTRIF 应展开到集合内单元");
        CHECK(fabs(model.dloads[0].omega_squared - 2.5) < 1.0e-14,
              "CENTRIF 应保存 ω²");
        CHECK(fabs(model.dloads[0].center[0] - 0.1) < 1.0e-14 &&
                  fabs(model.dloads[0].center[1] - 0.2) < 1.0e-14 &&
                  fabs(model.dloads[0].center[2] - 0.3) < 1.0e-14,
              "CENTRIF 应保存轴上参考点");
        CHECK(fabs(model.dloads[0].axis[0]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[1]) < 1.0e-14 &&
                  fabs(model.dloads[0].axis[2] - 1.0) < 1.0e-14,
              "CENTRIF 轴向应内部归一化");
        CHECK(model.dloads[0].amplitude_index == 0,
              "CENTRIF 应关联 *DLOAD,AMPLITUDE 曲线");
        CHECK(spec.el_print_cent == 1 && spec.el_print_s == 1,
              "*EL PRINT 应同时登记 S 和 CENT 请求");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   element_block, print_block),
            "构造离心载荷单元输入失败");
    status = parse_text_case("centrif_element.inp", text, &model, &spec,
                             &error);
    CHECK(status == CCX_OK && model.dload_count == 1 &&
              fabs(model.dloads[0].omega_squared - 2.5) < 1.0e-14,
          "单元号形式 CENTRIF 应解析成功并保存 ω²");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,0.,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造 ω² 为零输入失败");
    expect_parse_failure("centrif_zero_omega.inp", text, "ω²");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,-2.,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造负 ω² 输入失败");
    expect_parse_failure("centrif_negative_omega.inp", text, "ω²");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,inf,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造非有限 ω² 输入失败");
    expect_parse_failure("centrif_inf_omega.inp", text, "CENTRIF");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,0.\n",
                                   print_block),
            "构造零轴向输入失败");
    expect_parse_failure("centrif_zero_axis.inp", text, "轴向");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.\n",
                                   print_block),
            "构造缺字段输入失败");
    expect_parse_failure("centrif_missing_fields.inp", text, "9");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.,7.\n",
                                   print_block),
            "构造多字段输入失败");
    expect_parse_failure("centrif_extra_fields.inp", text, "9");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "99,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造未知单元输入失败");
    expect_parse_failure("centrif_unknown_element.inp", text, "不存在");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "NOSET,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造未知集合输入失败");
    expect_parse_failure("centrif_unknown_set.inp", text, "不存在");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", "",
                                   element_block, print_block),
            "构造缺密度输入失败");
    expect_parse_failure("centrif_no_density.inp", text, "DENSITY");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   "*DLOAD\n"
                                   "EALL,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n"
                                   "EALL,CENTRIF,3.5,0.,0.,0.,0.,0.,1.\n",
                                   print_block),
            "构造重复 CENTRIF 输入失败");
    expect_parse_failure("centrif_duplicate.inp", text, "多个");
    REQUIRE(build_centrifugal_cube(text, sizeof(text), "", density,
                                   element_block,
                                   "*EL FILE\nCENT\n"),
            "构造 EL FILE CENT 输入失败");
    expect_parse_failure("centrif_el_file_cent.inp", text, "CENT");

    expect_parse_failure("centrif_plane_bad_axis.inp", plane_bad_axis,
                         "平面");
    expect_parse_failure("centrif_cax_bad_axis.inp", cax_bad_axis, "y 轴");
    expect_parse_failure("centrif_cax_bad_center.inp", cax_bad_center, "r=0");
    expect_parse_failure("centrif_spring.inp", spring_input, "只作用于");
    expect_parse_failure("centrif_dashpot.inp", dashpot_input, "只作用于");
}

/*
 * 检查 .dat 中离心力块内容、未加载单元零值以及位于应力块之后。
 */
void test_centrifugal_dat_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,0.5\n6,1,0,0.5\n7,1,1,0.5\n8,0,1,0.5\n"
        "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,5,6,7,8,9,10,11,12\n"
        "*NSET,NSET=BOTTOM\n1,2,3,4\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        "*BOUNDARY\nBOTTOM,1,3\n"
        "*STEP\n*STATIC\n*DLOAD\n"
        "1,CENTRIF,2.5,0.,0.,0.,0.,0.,1.\n"
        "*EL PRINT,ELSET=EALL\nS,CENT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int stress_line;
    int centrif_line;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_text_case("centrif_output.inp", input, &model, &spec,
                             &error);
    CHECK(status == CCX_OK, "离心输出测试输入应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.el_print_s == 1 && spec.el_print_cent == 1,
              "应同时请求 S 和 CENT 输出");
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status == CCX_OK, "离心输出测试应求解成功");
    }
    if (status == CCX_OK) {
        snprintf(base, sizeof(base), "%s/centrif_output", g_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        CHECK(status == CCX_OK, "离心输出测试结果文件应写出");
    }
    if (status == CCX_OK) {
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        CHECK(file_contains(dat_path, "stresses (elem, integ.pnt."),
              ".dat 应包含应力块");
        CHECK(file_contains(dat_path,
                            "centrifugal force(element,omega square) for set EALL"),
              ".dat 应包含离心力块");
        CHECK(file_contains(dat_path, "         1  2.500000E+00"),
              "离心力块元素 1 应输出 ω²=2.5");
        CHECK(file_contains(dat_path, "         2  0.000000E+00"),
              "无离心载荷元素应输出 0");
        stress_line = file_line_with(dat_path, "stresses (");
        centrif_line = file_line_with(dat_path, "centrifugal force");
        CHECK(stress_line > 0 && centrif_line > stress_line,
              "离心力块应位于应力块之后");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查自由悬空自由度在求解前被模型检查明确拒绝。
 */
void test_dangling_dof(void)
{
    static const char *const input =
        "*NODE,NSET=ALL\n"
        "1,0,0,0\n"
        "2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n"
        "1,1,2\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "2,1,1\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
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
    status = parse_text_case("dangling_dof.inp", input, &model, &spec, &error);
    CHECK(status == CCX_OK, "悬空自由度测试输入应能完成解析");
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status != CCX_OK, "悬空自由度应在求解前被拒绝");
        if (status != CCX_OK) {
            if (strstr(error.message, "悬空") == NULL) {
                fprintf(stderr, "  悬空自由度错误信息不符合预期：%s\n",
                        error.message);
            }
            CHECK(strstr(error.message, "悬空") != NULL,
                  "错误信息应明确指出悬空自由度");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查总刚含未约束刚体位移分量时，SPOOLES 分解失败会被转换为明确错误。
 */
void test_singular_system(void)
{
    static const char *const input =
        "*NODE\n"
        "1,0,0,0\n"
        "2,1,0,0\n"
        "3,10,0,0\n"
        "4,11,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=ROD\n"
        "1,1,2\n"
        "2,3,4\n"
        "*MATERIAL,NAME=STEEL\n"
        "*ELASTIC\n"
        "1000,0.3\n"
        "*SOLID SECTION,ELSET=ROD,MATERIAL=STEEL\n"
        "1\n"
        "*BOUNDARY\n"
        "1,1,3\n"
        "2,2,3\n"
        "3,2,3\n"
        "4,2,3\n"
        "*STEP\n"
        "*STATIC\n"
        "*CLOAD\n"
        "2,1,1\n"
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
    status = parse_text_case("singular_system.inp", input, &model, &spec, &error);
    CHECK(status == CCX_OK, "奇异系统测试输入应能完成解析");
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
        CHECK(status != CCX_OK, "含刚体位移分量的总刚应被求解器拒绝");
        if (status != CCX_OK) {
            if (strstr(error.message, "SPOOLES") == NULL &&
                strstr(error.message, "奇异") == NULL) {
                fprintf(stderr, "  奇异系统错误信息不符合预期：%s\n",
                        error.message);
            }
            CHECK(strstr(error.message, "SPOOLES") != NULL ||
                  strstr(error.message, "奇异") != NULL,
                  "错误信息应指出求解器分解失败或矩阵奇异");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 ROT、NT、PEEQ 输出分量解析、非法分量和 *STEP 标志复位。
 */
void test_output_component_parser(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n*STEP\n*STATIC\n";
    static const char *const blocks =
        "*NODE PRINT,NSET=NALL\nU,ROT,NT,RF\n"
        "*NODE FILE\nU,ROT,NT\n"
        "*EL FILE\nS,E,PEEQ\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const reset_blocks =
        "*NODE PRINT,NSET=NALL\nU,ROT,NT,RF\n"
        "*NODE FILE\nU,ROT,NT\n"
        "*EL FILE\nS,E,PEEQ\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n"
        "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s%s*END STEP\n", base, blocks);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("output_components.inp", text, &model, &spec,
                             &error);
    CHECK(status == CCX_OK, "ROT/NT/PEEQ 输出分量应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.node_print_rot && spec.node_print_nt &&
                  spec.node_print_u && spec.node_print_rf,
              "应登记节点位移、转角、温度和反力打印");
        CHECK(spec.node_file_rot && spec.node_file_u && spec.node_file_nt,
              "应登记节点位移、转角和温度文件输出");
        CHECK(spec.el_file_s && spec.el_file_e && spec.el_file_peeq,
              "应登记单元应力、应变和等效塑性应变文件输出");
        CHECK(spec.el_print_s && spec.el_print_e && spec.el_print_peeq,
              "应登记单元应力、应变和等效塑性应变打印");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s", base, reset_blocks);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("output_reset.inp", text, &model, &spec, &error);
    CHECK(status == CCX_OK, "两分析步输出复位输入应解析成功");
    if (status == CCX_OK) {
        CHECK(spec.has_dynamic && !spec.node_print_u &&
                  !spec.node_print_rot && !spec.node_print_nt &&
                  !spec.node_file_rot && !spec.node_file_nt &&
                  !spec.el_file_s &&
                  !spec.el_file_peeq && !spec.el_print_s &&
                  !spec.el_print_peeq,
              "新分析步应复位全部节点和单元输出标志");
    }
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*NODE PRINT,NSET=NALL\nBOGUS\n*END STEP\n",
             base);
    expect_parse_failure("output_bad_node_print.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s*NODE FILE\nBOGUS\n*END STEP\n", base);
    expect_parse_failure("output_node_file_bogus.inp", text, "不支持");
    snprintf(text, sizeof(text), "%s*EL FILE\nSDV\n*END STEP\n", base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("output_el_file_sdv_ok.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_file_sdv == 1, "静力 *EL FILE,SDV 应登记状态变量输出");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    snprintf(text, sizeof(text), "%s*EL PRINT,ELSET=EALL\nSDV\n*END STEP\n",
             base);
    expect_parse_failure("output_el_print_sdv.inp", text, "SDV");
}

/*
 * 检查 B31 扭转和悬臂弯曲转角、S4 壳刚体转角的 DAT/FRD 输出解析值。
 */
void test_rotation_output(void)
{
    static const char *const torsion =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.25\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=CIRC\n"
        "0.1,0.1\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n2,1,3\n2,4,5\n"
        "*STEP\n*STATIC\n*CLOAD\n2,6,1.\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    static const char *const bending =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=EL,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=NALL\nU,ROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    static const char *const shell_rotation =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\n"
        "1,1,3,0.\n1,4,4,0.01\n1,5,6,0.\n"
        "2,1,3,0.\n2,4,4,0.01\n2,5,6,0.\n"
        "3,1,2,0.\n3,3,3,0.01\n3,4,4,0.01\n3,5,6,0.\n"
        "4,1,2,0.\n4,3,3,0.01\n4,4,4,0.01\n4,5,6,0.\n"
        "*STEP\n*STATIC\n"
        "*NODE PRINT,NSET=NALL\nROT\n"
        "*NODE FILE\nROT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected;
    double values[3];
    double frd_value = 0.0;
    int status;

    status = run_static_text_case("rot_b31_torsion.inp", torsion, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "B31 扭转转角测试应求解成功");
    expected = 1.0 / (400.0 * 3.14159265358979323846 * 0.1 * 0.1 * 0.1 *
                      0.1 / 32.0);
    CHECK(fabs(result.rotations[1 * 3 + 2] - expected) <
              1.0e-7 * expected,
          "B31 圆截面扭转角应为 TL/(GJ)");
    snprintf(base, sizeof(base), "%s/rot_b31_torsion", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "B31 扭转结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(dat_path,
                        "rotations (rotx,roty,rotz) for set NALL and time"),
          "DAT 应包含官方格式节点转角块标题");
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                      values),
            "DAT 转角块应包含节点 2");
    CHECK(fabs(values[2] - expected) < 1.0e-5 * expected,
          "DAT 输出扭转角应与解析值一致");
    CHECK(file_contains(frd_path, " -4  ROT         4    1") &&
              file_contains(frd_path, " -5  ROTX        1    2    1    0") &&
              file_contains(frd_path, " -5  ROTY        1    2    2    0") &&
              file_contains(frd_path, " -5  ROTZ        1    2    3    0"),
          "FRD 应包含 ROT/ROTX/ROTY/ROTZ 块定义");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 2, &frd_value),
          "FRD 转角块应包含节点 2");
    CHECK(fabs(frd_value - expected) < 1.0e-4 * expected,
          "FRD 输出扭转角应与解析值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("rot_b31_bending.inp", bending, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "B31 悬臂弯曲转角测试应求解成功");
    expected = 1.0 / (2.0 * 1000.0 * (0.05 * 0.1 * 0.1 * 0.1 / 12.0));
    CHECK(fabs(result.rotations[1 * 3 + 1] - expected) <
              1.0e-7 * expected,
          "B31 悬臂端转角应为 FL^2/(2EI)");
    snprintf(base, sizeof(base), "%s/rot_b31_bending", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "B31 弯曲结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 2, 3,
                                      values),
            "DAT 弯曲转角块应包含节点 2");
    CHECK(fabs(values[1] - expected) < 1.0e-5 * expected,
          "DAT 悬臂端转角应与解析值一致");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 2, 1, &frd_value),
          "FRD 弯曲转角块应包含节点 2");
    CHECK(fabs(frd_value - expected) < 1.0e-4 * expected,
          "FRD 悬臂端转角应与解析值一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("rot_s4_rigid.inp", shell_rotation, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, "S4 刚体转动测试应求解成功");
    CHECK(fabs(result.rotations[2 * 3 + 0] - 0.01) < 1.0e-10 &&
              fabs(result.rotations[0] - 0.01) < 1.0e-10,
          "S4 壳节点转角应等于指定位移解析转角");
    snprintf(base, sizeof(base), "%s/rot_s4_rigid", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "S4 刚体转动结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    REQUIRE(read_dat_last_node_values(dat_path, "rotations (rotx", 3, 3,
                                      values),
            "DAT 壳转角块应包含节点 3");
    CHECK(fabs(values[0] - 0.01) < 1.0e-6,
          "DAT 壳节点转角应与解析转角一致");
    CHECK(read_frd_last_node_value(frd_path, "ROT", 3, 0, &frd_value),
          "FRD 壳转角块应包含节点 3");
    CHECK(fabs(frd_value - 0.01) < 1.0e-6,
          "FRD 壳节点转角应与解析转角一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查初始温度和 *TEMPERATURE 覆盖下的节点温度 DAT 输出、NSET 过滤和集合展开。
 */
void test_temperature_output(void)
{
    static const char *const input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=HOT,GENERATE\n2,3,1\n"
        "*NSET,NSET=PART\n1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nHOT,100.\n"
        "*NODE PRINT,NSET=PART\nNT\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    int status;

    status = run_static_text_case("temp_node_print.inp", input, &model, &spec,
                                  &result, &error);
    REQUIRE(status == CCX_OK, "节点温度输出测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_print", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "节点温度结果文件应写出");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    CHECK(file_contains(dat_path,
                        "temperatures for set PART and time"),
          "DAT 应包含官方格式节点温度块标题");
    REQUIRE(read_dat_last_node_values(dat_path, "temperatures for set", 1, 1,
                                      &value),
            "DAT 温度块应包含节点 1");
    CHECK(fabs(value - 20.0) < 1.0e-6,
          "未覆盖节点应输出初始温度 20");
    REQUIRE(read_dat_last_node_values(dat_path, "temperatures for set", 2, 1,
                                      &value),
            "DAT 温度块应包含节点 2");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "集合展开后的节点应输出 *TEMPERATURE 覆盖值 100");
    CHECK(!file_contains(dat_path, "         3  1.000000E+02"),
          "NSET 过滤外的节点 3 不应写入温度块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *NODE FILE,NT 的 FRD NDTEMP 标量块：初始温度与 *TEMPERATURE 覆盖值、
 * 无温度场默认零值、与节点位移块共存以及块头和步长记录头格式。
 */
void test_node_file_temperature_output(void)
{
    static const char *const override_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n2,2,3\n"
        "*NSET,NSET=HOT,GENERATE\n2,3,1\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nHOT,100.\n"
        "*NODE FILE\nU,NT\n*END STEP\n";
    static const char *const zero_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n*NODE FILE\nNT\n*END STEP\n";
    char base[1024];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    int status;

    status = run_static_text_case("temp_node_file_override.inp",
                                  override_input, &model, &spec, &result,
                                  &error);
    REQUIRE(status == CCX_OK, "节点温度文件输出覆盖测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_file_override", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "节点温度文件结果应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  NDTEMP      1    1") &&
              file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
          "FRD 应包含官方命名 NDTEMP 温度块头");
    CHECK(file_contains(frd_path, " -4  DISP"),
          "NDTEMP 块应与节点位移块共存");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 1, 0, &value),
            "FRD NDTEMP 块应包含节点 1");
    CHECK(fabs(value - 20.0) < 1.0e-6,
          "未覆盖节点应输出初始温度 20");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 2, 0, &value),
            "FRD NDTEMP 块应包含节点 2");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "集合展开后的节点应输出 *TEMPERATURE 覆盖值 100");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 3, 0, &value),
            "FRD NDTEMP 块应包含节点 3");
    CHECK(fabs(value - 100.0) < 1.0e-6,
          "覆盖集合内末节点应输出 *TEMPERATURE 目标值 100");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_static_text_case("temp_node_file_zero.inp", zero_input,
                                  &model, &spec, &result, &error);
    REQUIRE(status == CCX_OK, "无温度场节点温度文件测试应求解成功");
    snprintf(base, sizeof(base), "%s/temp_node_file_zero", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, "无温度场节点温度文件应写出");
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    CHECK(file_contains(frd_path, " -4  NDTEMP      1    1") &&
              file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
          "无温度场时仍应写出 NDTEMP 块");
    CHECK(file_contains(frd_path, " 1PSTEP"),
          "仅请求 NT 时应写出 FRD 步长记录头");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 1, 0, &value),
            "无温度场 NDTEMP 块应包含节点 1");
    CHECK(fabs(value) < 1.0e-12, "无温度场节点 1 温度应为零");
    REQUIRE(read_frd_last_node_value(frd_path, "NDTEMP", 2, 0, &value),
            "无温度场 NDTEMP 块应包含节点 2");
    CHECK(fabs(value) < 1.0e-12, "无温度场节点 2 温度应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

