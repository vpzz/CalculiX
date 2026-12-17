#include "test_core_common.h"

/*
 * 检查静力 *EL PRINT 的 ENER/ELSE/EVOL 解析、组合、ELSET/FREQUENCY、
 * 第二分析步复位、预载快照保存和非法分析步/分量拒绝。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage98_energy_print_parser(void)
{
    static const char *const truss_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const cube_base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=BOT\n1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*BOUNDARY\nBOT,1,3\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL,FREQUENCY=2\n"
             "S,E,ME,PEEQ,ENER,ELSE,EVOL\n*END STEP\n", truss_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_energy_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_s && spec.el_print_e && spec.el_print_me &&
              spec.el_print_peeq && spec.el_print_ener &&
              spec.el_print_else && spec.el_print_evol &&
              spec.el_print_totals == 0 &&
              strcmp(spec.el_print_elset, "EALL") == 0 &&
              spec.el_print_frequency == 2.0,
          "静力能量分量应与 S/E/ME/PEEQ 共存并保存集合与频率");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n"
             "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n", truss_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_energy_reset.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_dynamic && !spec.el_print_ener && !spec.el_print_else &&
              !spec.el_print_evol,
          "第二分析步应复位静力 ENER/ELSE/EVOL 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nENER,ELSE,EVOL\n*END STEP\n"
             "*STEP\n*FREQUENCY\n1\n*END STEP\n", cube_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_energy_preload.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.has_preload && spec.preload_print.el_print_ener &&
              spec.preload_print.el_print_else &&
              spec.preload_print.el_print_evol && !spec.el_print_ener &&
              !spec.el_print_else && !spec.el_print_evol,
          "预载步能量输出应写入快照且第二分析步复位");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*EL PRINT,ELSET=EALL\nENER\n*END STEP\n", truss_base);
    expect_parse_failure("stage98_energy_dynamic.inp", text, "仅支持静力");
    snprintf(text, sizeof(text), "%s*STEP\n*DYNAMIC\n0.1,1.\n"
             "*EL PRINT,ELSET=EALL\nELSE\n*END STEP\n", truss_base);
    expect_parse_failure("stage98_else_dynamic.inp", text, "*STATIC");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL\nELKE\n*END STEP\n", truss_base);
    expect_parse_failure("stage98_elke_static.inp", text, "ELKE");
    snprintf(text, sizeof(text), "%s*STEP\n*STATIC\n"
             "*EL PRINT,ELSET=EALL,TOTALS=YES\nELSE\n*END STEP\n",
             truss_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_totals_static.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(spec.el_print_totals == 1 && spec.el_print_else,
          "静力 *EL PRINT,TOTALS=YES ELSE 应解析成功");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *DLOAD P?NP 压力边界解析正例（实体/壳/梁）、字段保存与错误边界。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage98_pressure_node_parser(void)
{
    static const char *const cube_base =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
    static const char *const shell_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n";
    static const char *const beam_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n";
    static const char *const plane_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n5,2,0,0\n"
        "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n0.5\n";
    char text[4096];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;
    ccx_int node_index;

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\nEALL,P2NP,9\n"
             "*BOUNDARY\n1,1,3\n2,1,3\n3,1,3\n4,1,3\n9,2,2,-1.\n"
             "*END STEP\n", cube_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_p2np_positive.inp", text, &model,
                             &spec, &error);
    REQUIRE(status == CCX_OK, error.message);
    node_index = ccx_model_find_node(&model, 9);
    REQUIRE(model.dload_count == 1, "P2NP 应生成一条分布载荷记录");
    CHECK(model.dloads[0].kind == CCX_DLOAD_PRESSURE &&
              model.dloads[0].face == 2 &&
              model.dloads[0].pressure_node_index == node_index &&
              model.dloads[0].magnitude == 0.0,
          "P2NP 记录应保存面号与引用节点索引");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\nEALL,P1NP,5\n"
             "*BOUNDARY\n5,2,2,-1.\n*END STEP\n", shell_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_p2np_shell.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.dload_count == 1 &&
              model.dloads[0].kind == CCX_DLOAD_SHELL_PRESSURE &&
              model.dloads[0].pressure_node_index ==
                  ccx_model_find_node(&model, 5),
          "壳单元 P1NP 应生成引用节点的壳压力记录");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\nEALL,P2NP,3\n"
             "*BOUNDARY\n3,2,2,-1.\n*END STEP\n", beam_base);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_text_case("stage98_p2np_beam.inp", text, &model, &spec,
                             &error);
    REQUIRE(status == CCX_OK, error.message);
    CHECK(model.dload_count == 1 &&
              model.dloads[0].kind == CCX_DLOAD_BEAM_PRESSURE &&
              model.dloads[0].face == 2 &&
              model.dloads[0].pressure_node_index ==
                  ccx_model_find_node(&model, 3),
          "梁单元 P2NP 应生成引用节点的梁分布载荷记录");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,abc\n"
             "*BOUNDARY\n9,2,2,-1.\n*END STEP\n", cube_base);
    expect_parse_failure("stage98_p2np_nonint.inp", text, "整数节点号");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,99\n"
             "*BOUNDARY\n99,2,2,-1.\n*END STEP\n", cube_base);
    expect_parse_failure("stage98_p2np_unknown.inp", text, "不存在的节点");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,5\n*END STEP\n", cube_base);
    expect_parse_failure("stage98_p2np_nobound.inp", text,
                         "缺少第 2 自由度");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,9,0.\n"
             "*BOUNDARY\n9,2,2,-1.\n*END STEP\n", cube_base);
    expect_parse_failure("stage98_p2np_extra.inp", text, "节点号");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P5NP,5\n"
             "*BOUNDARY\n5,2,2,-1.\n*END STEP\n", plane_base);
    expect_parse_failure("stage98_p2np_face.inp", text, "超出范围");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DLOAD\n1,P2NP,3\n"
             "*BOUNDARY\n3,2,2,-1.\n*END STEP\n",
             "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n");
    expect_parse_failure("stage98_p2np_truss.inp", text, "不支持");
    snprintf(text, sizeof(text),
             "%s*STEP\n*STATIC\n*DSLOAD\nEALL,P2NP,9\n"
             "*BOUNDARY\n9,2,2,-1.\n*END STEP\n", cube_base);
    expect_parse_failure("stage98_p2np_dsload.inp", text, "只支持 P");
}

/*
 * 检查单轴实体静力 ENER/ELSE/EVOL 的计算值以及 DAT 输出块标题和顺序。
 * 无参数、无返回值；检查结果计入 core 测试计数。
 */
static void test_stage98_energy_output_blocks(void)
{
    static const char *const uniaxial =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n"
        "1,1,1\n4,1,1\n5,1,1\n8,1,1\n"
        "2,1,1,0.01\n3,1,1,0.01\n6,1,1,0.01\n7,1,1,0.01\n"
        "1,2,2\n2,2,2\n5,2,2\n6,2,2\n"
        "1,3,3\n2,3,3\n3,3,3\n4,3,3\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nU\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=1\nS,ENER,ELSE,EVOL\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double max_diff = 0.0;
    int status;
    size_t i;

    status = run_static_text_case("stage98_uniaxial.inp", uniaxial, &model,
                                  &spec, &result, &error);
    REQUIRE(status == CCX_OK, error.message);
    REQUIRE(result.element_energy_density != NULL &&
                result.element_internal_energy != NULL &&
                result.element_volume != NULL,
            "静力结果应包含能量密度、单元内能与体积数组");
    CHECK(fabs(result.element_volume[0] - 1.0) < 1.0e-12,
          "单位立方体体积应为 1");
    CHECK(fabs(result.element_internal_energy[0] - 0.05) < 1.0e-12,
          "单轴单元内能应为 0.5*sigma*epsilon*V=0.05");
    for (i = 0; i < (size_t)result.element_ip_count[0]; ++i) {
        double diff = fabs(result.element_energy_density[i] - 0.05);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    CHECK(max_diff < 1.0e-12, "各积分点能量密度应为 0.05");
    snprintf(base, sizeof(base), "%s/stage98_uniaxial", g_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    CHECK(file_contains(dat_path,
                        "internal energy density (elem, integ.pnt.,energy) "
                        "for set EALL and time"),
          "DAT 应写出 ENER 块标题");
    CHECK(file_contains(dat_path,
                        "internal energy (element, energy) for set EALL "
                        "and time"),
          "DAT 应写出 ELSE 块标题");
    CHECK(file_contains(dat_path,
                        "volume (element, volume) for set EALL and time"),
          "DAT 应写出 EVOL 块标题");
    {
        int s_line = file_line_with(dat_path, "stresses (elem, integ.pnt.,");
        int ener_line = file_line_with(dat_path,
                                       "internal energy density (elem");
        int else_line = file_line_with(dat_path,
                                       "internal energy (element, energy)");
        int evol_line = file_line_with(dat_path,
                                       "volume (element, volume)");
        CHECK(s_line > 0 && ener_line > s_line && else_line > ener_line &&
                  evol_line > else_line,
              "DAT 块顺序应为 S、ENER、ELSE、EVOL");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行阶段98静力能量输出与 P?NP 解析测试。
 * 无参数、无返回值。
 */
void test_stage98_energy_boundary(void)
{
    test_stage98_energy_print_parser();
    test_stage98_pressure_node_parser();
    test_stage98_energy_output_blocks();
}
