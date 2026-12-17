#include "test_dynamics_common.h"

/*
 * 检查动力分析中新增输出分量的解析、动态限制和非法分量拒绝。
 */
void test_dynamic_output_parser_errors(void)
{
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.\n"
                    "0.001,0.05\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE\n"
                    "U,ROT,NT,V\n"
                    "*EL FILE\n"
                    "S,E,PEEQ\n"
                    "*NODE PRINT\n"
                    "U,ROT,NT,V\n"
                    "*EL PRINT\n"
                    "S,E,PEEQ\n"
                    "*END STEP\n"),
                "构造动力 S/E/ROT/NT/PEEQ 输出解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_output_valid.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "动力 S/E/ROT/NT/PEEQ 输出应解析成功");
    DYN_CHECK(spec.node_file_rot && spec.node_print_rot &&
                  spec.el_file_s && spec.el_file_e && spec.el_print_s &&
                  spec.el_print_e && spec.node_file_nt && spec.node_print_nt &&
                  spec.el_file_peeq && spec.el_print_peeq,
              "应登记动力 ROT、NT、S、E、PEEQ 输出请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL FILE\nSDV\n*END STEP\n"),
                "构造动力 EL FILE SDV 拒绝输入失败");
    expect_parse_error("dyn_err_el_file_sdv.inp", text, "SDV",
                       "*EL FILE SDV 应明确报错");

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL FILE\nCENT\n*END STEP\n"),
                "构造动力 EL FILE CENT 拒绝输入失败");
    expect_parse_error("dyn_err_el_file_cent.inp", text, "CENT",
                       "*EL FILE CENT 应明确报错");

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.05\n"
                    "*EL PRINT\nCENT\n*END STEP\n"),
                "构造动力 EL PRINT CENT 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    DYN_REQUIRE(parse_dyn_case("dyn_el_print_cent.inp", text, &model, &spec,
                               &error) == CCX_OK,
                "动力步 *EL PRINT,CENT 应解析成功");
    DYN_CHECK(spec.el_print_cent == 1,
              "动力步应登记 *EL PRINT,CENT 请求");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查单自由度桁架隐式和显式动力算例的 S/E 输出解析值。
 */
void test_dynamic_sdof_element_output(void)
{
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double omega;
    double time = 0.05;
    double analytic_u;
    double analytic_stress;
    double analytic_strain;
    double dat_values[6];
    double frd_stress[12];
    double frd_strain[12];
    double frd_rot[6];
    double dat_rot[6];
    int status;
    int c;
    int i;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text), "",
                    "*STEP\n"
                    "*DYNAMIC,ALPHA=0.,DIRECT\n"
                    "0.001,0.05\n"
                    "*CLOAD\n"
                    "2,1,1.\n"
                    "*NODE FILE\n"
                    "U,ROT\n"
                    "*EL FILE\n"
                    "S,E\n"
                    "*NODE PRINT\n"
                    "U,ROT\n"
                    "*EL PRINT\n"
                    "S,E\n"
                    "*END STEP\n"),
                "构造隐式桁架 S/E 输出输入失败");
    status = run_dyn_case("dyn_sdof_se_implicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    omega = sqrt(1000.0);
    analytic_u = (1.0 - cos(omega * time)) / 1000.0;
    analytic_strain = analytic_u;
    analytic_stress = 1000.0 * analytic_u;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  5.0e-4 * fabs(analytic_u),
              "隐式桁架末态位移应与解析解一致");
    snprintf(base, sizeof(base), "%s/dyn_sdof_se_implicit", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path, "rotations (rotx,roty,rotz)"),
              "动力 DAT 应包含节点转角块");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "动力 DAT 应包含单元应力块");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 DAT 应力应与解析应力一致");
    for (c = 1; c < 6; ++c) {
        DYN_CHECK(fabs(dat_values[c]) < 1.0e-6,
                  "动力 DAT 桁架应力非轴向分量应为零");
    }
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "动力 DAT 应包含单元应变块");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 DAT 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "STRESS", &model, 6,
                                    frd_stress),
                "动力 FRD 应包含应力块");
    DYN_CHECK(fabs(frd_stress[1 * 6 + 0] - analytic_stress) <=
                  5.0e-4 * fabs(analytic_stress),
              "动力 FRD 应力应与解析应力一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "TOSTRAIN", &model, 6,
                                    frd_strain),
                "动力 FRD 应包含应变块");
    DYN_CHECK(fabs(frd_strain[1 * 6 + 0] - analytic_strain) <=
                  5.0e-4 * fabs(analytic_strain),
              "动力 FRD 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ROT", &model, 3, frd_rot),
                "动力 FRD 应包含转角块");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "rotations (rotx",
                                          &model, 3, dat_rot),
                "动力 DAT 应包含转角数据块");
    for (i = 0; i < model.node_count; ++i) {
        for (c = 0; c < 3; ++c) {
            DYN_CHECK(fabs(frd_rot[i * 3 + c]) < 1.0e-6 &&
                          fabs(dat_rot[i * 3 + c]) < 1.0e-6,
                      "桁架动力转角应为零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*INITIAL CONDITIONS,TYPE=VELOCITY\n2,1,1.\n",
                    "*STEP,INC=100\n"
                    "*DYNAMIC,EXPLICIT\n"
                    "0.0025,0.05\n"
                    "*NODE PRINT\n"
                    "U,ROT\n"
                    "*EL PRINT\n"
                    "S,E\n"
                    "*NODE FILE\n"
                    "U,ROT\n"
                    "*EL FILE\n"
                    "S,E\n"
                    "*END STEP\n"),
                "构造显式桁架 S/E 输出输入失败");
    status = run_dyn_case("dyn_sdof_se_explicit.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    omega = sqrt(1000.0 / 1.5);
    analytic_u = sin(omega * time) / omega;
    analytic_strain = analytic_u;
    analytic_stress = 1000.0 * analytic_u;
    DYN_CHECK(fabs(result.displacements[3] - analytic_u) <=
                  3.0e-3 * fabs(analytic_u),
              "显式桁架末态位移应与解析解一致");
    snprintf(base, sizeof(base), "%s/dyn_sdof_se_explicit", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, dat_values),
                "显式动力 DAT 应包含应力块");
    DYN_CHECK(fabs(dat_values[0] - analytic_stress) <=
                  3.0e-3 * fabs(analytic_stress),
              "显式动力 DAT 应力应与解析应力一致");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "strains (elem", 1, 1, 6,
                                          dat_values),
                "显式动力 DAT 应包含应变块");
    DYN_CHECK(fabs(dat_values[0] - analytic_strain) <=
                  3.0e-3 * fabs(analytic_strain),
              "显式动力 DAT 应变应与解析应变一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "STRESS", &model, 6,
                                    frd_stress),
                "显式动力 FRD 应包含应力块");
    DYN_CHECK(fabs(frd_stress[1 * 6 + 0] - analytic_stress) <=
                  3.0e-3 * fabs(analytic_stress),
              "显式动力 FRD 应力应与解析应力一致");
    DYN_REQUIRE(read_frd_last_block(frd_path, "TOSTRAIN", &model, 6,
                                    frd_strain),
                "显式动力 FRD 应包含应变块");
    DYN_CHECK(fabs(frd_strain[1 * 6 + 0] - analytic_strain) <=
                  3.0e-3 * fabs(analytic_strain),
              "显式动力 FRD 应变应与解析应变一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力 *EL PRINT 的 ELSET 过滤和块标题集合名。
 */
void test_dynamic_element_print_filter(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.005\n"
        "*CLOAD\n3,1,1.\n"
        "*EL PRINT,ELSET=E1\nS,E\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double values[6];
    int status;

    status = run_dyn_case("dyn_el_print_elset.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/dyn_el_print_elset", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    DYN_CHECK(file_contains(dat_path,
                            "stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
                            " for set E1 and time"),
              "动力单元应力块标题应使用 ELSET 名称");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "stresses (elem", 1, 1,
                                          6, values),
                "动力 DAT 应包含集合内单元应力行");
    DYN_CHECK(fabs(values[0]) > 1.0e-8,
              "动力集合内单元应力应非零");
    DYN_CHECK(!read_dat_last_element_row(dat_path, "stresses (elem", 2, 1,
                                         6, values),
              "动力 DAT 不应包含 ELSET 外的单元应力行");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查实体、梁和壳动力快照的 S/E 与 ROT 输出和相同位移静力结果一致。
 */
void test_dynamic_element_output_consistency(void)
{
    static const int solid_dofs[3] = {1, 2, 3};
    static const int six_dofs[6] = {1, 2, 3, 4, 5, 6};
    static const char *const solid_prefix =
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";
    static const char *const solid_fixed =
        "*BOUNDARY\n1,1,3\n4,1,3\n5,1,3\n8,1,3\n";
    static const char *const solid_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n"
        "2,1,0.25\n3,1,0.25\n6,1,0.25\n7,1,0.25\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    static const char *const beam_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0,0,1\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n1.,0.,0.\n";
    static const char *const beam_fixed = "*BOUNDARY\n1,1,6\n";
    static const char *const beam_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n2,3,1.\n2,5,0.5\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    static const char *const shell_prefix =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=M\n0.1\n";
    static const char *const shell_fixed =
        "*BOUNDARY\n1,1,6\n4,1,6\n";
    static const char *const shell_step =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n3,1,1.\n2,3,0.5\n3,3,0.5\n"
        "*NODE PRINT\nU,ROT\n*NODE FILE\nU,ROT\n"
        "*EL PRINT\nS,E\n*EL FILE\nS,E\n*END STEP\n";
    struct ElementCase {
        const char *name;
        const char *prefix;
        const char *fixed_boundary;
        const char *step;
        const int *active_dofs;
        int active_count;
    };
    static const struct ElementCase cases[3] = {
        {"dyn_solid_se", solid_prefix, solid_fixed, solid_step,
         solid_dofs, 3},
        {"dyn_beam_se", beam_prefix, beam_fixed, beam_step,
         six_dofs, 6},
        {"dyn_shell_se", shell_prefix, shell_fixed, shell_step,
         six_dofs, 6}
    };
    static const int frd_order[6] = {0, 1, 2, 3, 5, 4};
    size_t case_index;

    for (case_index = 0; case_index < 3; ++case_index) {
        const struct ElementCase *item = &cases[case_index];
        char dyn_text[16384];
        char static_text[16384];
        char dyn_name[128];
        char static_name[128];
        char dyn_base[1024];
        char static_base[1024];
        char dyn_dat[1100];
        char dyn_frd[1100];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxModel static_model;
        CcxAnalysisSpec static_spec;
        CcxStaticResult static_result;
        CcxStaticResult eval_result;
        CcxError error;
        ccx_int last;
        const double *u;
        double max_stress = 0.0;
        double max_eval_stress_diff = 0.0;
        double max_eval_strain_diff = 0.0;
        double max_eval_nodal_stress_diff = 0.0;
        double max_eval_nodal_strain_diff = 0.0;
        double max_dat_stress_diff = 0.0;
        double max_dat_strain_diff = 0.0;
        double max_frd_stress_diff = 0.0;
        double max_frd_strain_diff = 0.0;
        double max_dat_rot_diff = 0.0;
        double max_frd_rot_diff = 0.0;
        double scale = 1.0;
        double frd_stress[8 * 6];
        double frd_strain[8 * 6];
        double frd_rot[8 * 3];
        double dat_rot[8 * 3];
        double data[6];
        size_t i;
        int point;
        int c;
        int k;
        int status;

        snprintf(dyn_text, sizeof(dyn_text), "%s%s%s", item->prefix,
                 item->fixed_boundary, item->step);
        snprintf(dyn_name, sizeof(dyn_name), "%s.inp", item->name);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = parse_dyn_case(dyn_name, dyn_text, &model, &spec, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        DYN_REQUIRE(result.dynamic_output_count > 0,
                    "动力算例应生成输出快照");
        snprintf(dyn_base, sizeof(dyn_base), "%s/%s", g_dyn_workdir,
                 item->name);
        status = ccx_output_write_results(&model, &spec, &result, dyn_base,
                                          &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        snprintf(dyn_dat, sizeof(dyn_dat), "%s.dat", dyn_base);
        snprintf(dyn_frd, sizeof(dyn_frd), "%s.frd", dyn_base);
        last = result.dynamic_output_count - 1;
        u = &result.dynamic_displacements[
            (size_t)last * (size_t)model.node_count * 6];
        snprintf(static_name, sizeof(static_name), "%s_static.inp",
                 item->name);
        DYN_REQUIRE(build_prescribed_static_text(
                        static_text, sizeof(static_text), item->prefix, &model,
                        u, item->active_dofs, item->active_count),
                    "构造全约束静力输入失败");
        ccx_error_init(&error);
        ccx_model_init(&static_model);
        ccx_analysis_spec_init(&static_spec);
        ccx_static_result_init(&static_result);
        status = parse_dyn_case(static_name, static_text, &static_model,
                                &static_spec, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static(&static_model, &static_spec,
                                    &static_result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        static_spec.el_file_s = 1;
        static_spec.el_file_e = 1;
        static_spec.el_print_s = 1;
        static_spec.el_print_e = 1;
        static_spec.el_file_frequency = 1;
        static_spec.el_print_frequency = 1.0;
        snprintf(static_base, sizeof(static_base), "%s/%s_static",
                 g_dyn_workdir, item->name);
        status = ccx_output_write_results(&static_model, &static_spec,
                                          &static_result, static_base, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);

        ccx_static_result_init(&eval_result);
        status = ccx_analysis_evaluate_linear_results(&model, &spec, u,
                                                      &eval_result, &error);
        DYN_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < (size_t)model.element_count; ++i) {
            ccx_int offset = static_result.element_ip_offset[i];
            DYN_CHECK(eval_result.element_ip_count[i] ==
                          static_result.element_ip_count[i],
                      "动力快照与静力结果的积分点数应一致");
            for (point = 0; point < static_result.element_ip_count[i];
                 ++point) {
                for (c = 0; c < 6; ++c) {
                    double s_val = static_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double e_val = static_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff_s = fabs(eval_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c] -
                        s_val);
                    double diff_e = fabs(eval_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c] -
                        e_val);
                    if (diff_s > max_eval_stress_diff) {
                        max_eval_stress_diff = diff_s;
                    }
                    if (diff_e > max_eval_strain_diff) {
                        max_eval_strain_diff = diff_e;
                    }
                    if (fabs(s_val) > max_stress) {
                        max_stress = fabs(s_val);
                    }
                    if (fabs(e_val) > scale) {
                        scale = fabs(e_val);
                    }
                    if (fabs(s_val) > scale) {
                        scale = fabs(s_val);
                    }
                }
            }
        }
        for (i = 0; i < (size_t)model.node_count * 6; ++i) {
            double s_val = static_result.nodal_stress[i];
            double e_val = static_result.nodal_strain[i];
            double diff_s = fabs(eval_result.nodal_stress[i] - s_val);
            double diff_e = fabs(eval_result.nodal_strain[i] - e_val);
            if (diff_s > max_eval_nodal_stress_diff) {
                max_eval_nodal_stress_diff = diff_s;
            }
            if (diff_e > max_eval_nodal_strain_diff) {
                max_eval_nodal_strain_diff = diff_e;
            }
        }
        DYN_CHECK(max_stress > 1.0e-8,
                  "动力实体/梁/壳快照应输出非零应力");
        DYN_CHECK(max_eval_stress_diff <= 1.0e-9 * scale &&
                      max_eval_strain_diff <= 1.0e-9 * scale,
                  "动力快照积分点应力/应变应与同位移静力结果一致");
        DYN_CHECK(max_eval_nodal_stress_diff <= 1.0e-9 * scale &&
                      max_eval_nodal_strain_diff <= 1.0e-9 * scale,
                  "动力快照节点平均应力/应变应与同位移静力结果一致");

        for (i = 0; i < (size_t)model.element_count; ++i) {
            ccx_int offset = static_result.element_ip_offset[i];
            for (point = 0; point < static_result.element_ip_count[i];
                 ++point) {
                DYN_REQUIRE(read_dat_last_element_row(
                                dyn_dat, "stresses (elem",
                                (int)model.elements[i].id, point + 1, 6, data),
                            "动力 DAT 应包含快照应力行");
                for (c = 0; c < 6; ++c) {
                    double ref = static_result.element_stress[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff = fabs(data[c] - ref);
                    if (diff > max_dat_stress_diff) {
                        max_dat_stress_diff = diff;
                    }
                }
                DYN_REQUIRE(read_dat_last_element_row(
                                dyn_dat, "strains (elem",
                                (int)model.elements[i].id, point + 1, 6, data),
                            "动力 DAT 应包含快照应变行");
                for (c = 0; c < 6; ++c) {
                    double ref = static_result.element_strain[
                        ((size_t)offset + (size_t)point) * 6 + (size_t)c];
                    double diff = fabs(data[c] - ref);
                    if (diff > max_dat_strain_diff) {
                        max_dat_strain_diff = diff;
                    }
                }
            }
        }
        DYN_CHECK(max_dat_stress_diff <= 1.0e-4 * scale &&
                      max_dat_strain_diff <= 1.0e-4 * scale,
                  "动力 DAT 积分点 S/E 应与同位移静力结果一致");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "STRESS", &model, 6,
                                        frd_stress),
                    "动力 FRD 应包含应力块");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "TOSTRAIN", &model, 6,
                                        frd_strain),
                    "动力 FRD 应包含应变块");
        for (i = 0; i < (size_t)model.node_count; ++i) {
            for (c = 0; c < 6; ++c) {
                double ref_s = static_result.nodal_stress[
                    i * 6 + (size_t)frd_order[c]];
                double ref_e = static_result.nodal_strain[
                    i * 6 + (size_t)frd_order[c]];
                double diff_s = fabs(frd_stress[i * 6 + (size_t)c] - ref_s);
                double diff_e = fabs(frd_strain[i * 6 + (size_t)c] - ref_e);
                if (diff_s > max_frd_stress_diff) {
                    max_frd_stress_diff = diff_s;
                }
                if (diff_e > max_frd_strain_diff) {
                    max_frd_strain_diff = diff_e;
                }
            }
        }
        DYN_CHECK(max_frd_stress_diff <= 1.0e-4 * scale &&
                      max_frd_strain_diff <= 1.0e-4 * scale,
                  "动力 FRD 节点 S/E 应与同位移静力结果一致");
        DYN_REQUIRE(read_dat_last_nodal_block(dyn_dat, "rotations (rotx",
                                              &model, 3, dat_rot),
                    "动力 DAT 应包含转角块");
        DYN_REQUIRE(read_frd_last_block(dyn_frd, "ROT", &model, 3, frd_rot),
                    "动力 FRD 应包含转角块");
        for (i = 0; i < (size_t)model.node_count; ++i) {
            for (k = 0; k < 3; ++k) {
                double ref = u[i * 6 + 3 + (size_t)k];
                double diff_dat = fabs(dat_rot[i * 3 + (size_t)k] - ref);
                double diff_frd = fabs(frd_rot[i * 3 + (size_t)k] - ref);
                if (diff_dat > max_dat_rot_diff) {
                    max_dat_rot_diff = diff_dat;
                }
                if (diff_frd > max_frd_rot_diff) {
                    max_frd_rot_diff = diff_frd;
                }
            }
        }
        DYN_CHECK(max_dat_rot_diff <= 1.0e-4 &&
                      max_frd_rot_diff <= 1.0e-4,
                  "动力 DAT/FRD 转角应与快照转角自由度一致");

        ccx_static_result_free(&eval_result);
        ccx_static_result_free(&static_result);
        ccx_analysis_spec_free(&static_spec);
        ccx_model_free(&static_model);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查隐式和显式动力步 *NODE PRINT 与 *NODE FILE NT 温度块与值：按节点打印/文件频率
 * 输出快照，值取模型节点初始温度（未设置节点为零），并检查显式步零 PEEQ 输出。
 */
void test_dynamic_temperature_output(void)
{
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double dat_temp[2];
    double frd_temp[2];
    double pe_value = 0.0;
    ccx_int snapshot;
    ccx_int final_increment;
    int expected_blocks = 0;
    int status;
    size_t i;

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*NSET,NSET=HOT\n2\n"
                    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nHOT,40.\n",
                    "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.005\n"
                    "*NODE PRINT,NSET=HOT,FREQUENCY=2\nNT\n"
                    "*NODE FILE,FREQUENCY=2\nNT\n*END STEP\n"),
                "构造隐式动力温度输出输入失败");
    status = run_dyn_case("dyn_implicit_nt.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.node_print_nt && spec.node_file_nt,
              "隐式动力应登记节点温度和文件温度输出");
    final_increment = result.dynamic_increment_count;
    for (snapshot = 0; snapshot < result.dynamic_output_count; ++snapshot) {
        ccx_int increment = result.dynamic_increments[snapshot];
        if (increment == final_increment || (increment % 2) == 0) {
            ++expected_blocks;
        }
    }
    DYN_CHECK(expected_blocks >= 2,
              "隐式动力 NT 应按频率保存多个输出快照");
    snprintf(base, sizeof(base), "%s/dyn_implicit_nt", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path,
                            "temperatures for set HOT and time"),
              "隐式动力 DAT 应包含使用 NSET 名称的节点温度块标题");
    DYN_CHECK(count_lines_with(dat_path,
                               "temperatures for set HOT and time") ==
                  expected_blocks,
              "隐式动力 DAT 温度块数量应匹配输出快照数");
    DYN_CHECK(!file_contains(dat_path, "         1  0.000000E+00"),
              "隐式动力 DAT 温度块应按 NSET 过滤节点");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "隐式动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[0]) < 1.0e-12 &&
                  fabs(dat_temp[1] - 40.0) < 1.0e-6,
              "隐式动力 DAT 温度应为节点初始温度 0 和 40");
    DYN_CHECK(count_lines_with(frd_path, " -4  NDTEMP      1    1") ==
                  expected_blocks,
              "隐式动力 FRD 应按快照写出 NDTEMP 块");
    DYN_CHECK(file_contains(frd_path, " -5  NDTEMP      1    1    0    0"),
              "隐式动力 FRD 应包含 NDTEMP 分量行");
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "隐式动力 FRD 应包含 NDTEMP 块");
    DYN_CHECK(fabs(frd_temp[0]) < 1.0e-12 &&
                  fabs(frd_temp[1] - 40.0) < 1.0e-6,
              "隐式动力 FRD 温度应为节点初始温度 0 和 40");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(
                    text, sizeof(text),
                    "*NSET,NSET=HOT\n2\n"
                    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nHOT,40.\n",
                    "*STEP,INC=100\n*DYNAMIC,EXPLICIT\n0.0025,0.01\n"
                    "*NODE PRINT\nNT\n*NODE FILE\nNT\n"
                    "*EL PRINT\nPEEQ\n*EL FILE\nPEEQ\n*END STEP\n"),
                "构造显式动力温度/PEEQ 输出输入失败");
    status = run_dyn_case("dyn_explicit_nt_peeq.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && result.is_explicit,
              "显式动力温度/PEEQ 结果应标记为显式动力");
    snprintf(base, sizeof(base), "%s/dyn_explicit_nt_peeq", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(dat_path,
                            "temperatures for set ALL and time"),
              "显式动力 DAT 应包含节点温度块标题");
    DYN_REQUIRE(read_dat_last_nodal_block(dat_path, "temperatures for set",
                                          &model, 1, dat_temp),
                "显式动力 DAT 应包含节点温度数据");
    DYN_CHECK(fabs(dat_temp[0]) < 1.0e-12 &&
                  fabs(dat_temp[1] - 40.0) < 1.0e-6,
              "显式动力 DAT 温度应为节点初始温度 0 和 40");
    DYN_CHECK(file_contains(frd_path, " -4  NDTEMP      1    1"),
              "显式动力 FRD 应包含 NDTEMP 块");
    DYN_REQUIRE(read_frd_last_block(frd_path, "NDTEMP", &model, 1, frd_temp),
                "显式动力 FRD 应包含 NDTEMP 数据");
    DYN_CHECK(fabs(frd_temp[0]) < 1.0e-12 &&
                  fabs(frd_temp[1] - 40.0) < 1.0e-6,
              "显式动力 FRD 温度应为节点初始温度 0 和 40");
    DYN_REQUIRE(read_dat_last_element_row(dat_path, "equivalent plastic strain",
                                          1, 1, 1, &pe_value),
                "显式动力 DAT 应包含 PEEQ 零块");
    DYN_CHECK(fabs(pe_value) < 1.0e-12,
              "显式动力 DAT PEEQ 应为零");
    DYN_CHECK(file_contains(frd_path, " -4  PE          1    1"),
              "显式动力 FRD 应包含 PEEQ 零块");
    {
        double pe_values[2];
        DYN_REQUIRE(read_frd_last_block(frd_path, "PE", &model, 1,
                                        pe_values),
                    "显式动力 FRD 应包含 PE 数据");
        for (i = 0; i < 2; ++i) {
            DYN_CHECK(fabs(pe_values[i]) < 1.0e-12,
                      "显式动力 FRD PEEQ 节点值应为零");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查隐式动力多快照 *EL PRINT 与 *EL FILE PEEQ 零块、ELSET 过滤和频率控制。
 */
void test_dynamic_peeq_output(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.005\n"
        "*CLOAD\n3,1,1.\n"
        "*EL PRINT,ELSET=E1,FREQUENCY=2\nPEEQ\n"
        "*EL FILE,FREQUENCY=2\nPEEQ\n*END STEP\n";
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double value = 0.0;
    double pe_values[3];
    ccx_int snapshot;
    ccx_int final_increment;
    int expected_blocks = 0;
    int status;
    size_t i;

    status = run_dyn_case("dyn_el_peeq_multi.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.el_print_peeq && spec.el_file_peeq,
              "动力应登记 PEEQ 打印和文件输出");
    final_increment = result.dynamic_increment_count;
    for (snapshot = 0; snapshot < result.dynamic_output_count; ++snapshot) {
        ccx_int increment = result.dynamic_increments[snapshot];
        if (increment == final_increment || (increment % 2) == 0) {
            ++expected_blocks;
        }
    }
    DYN_CHECK(expected_blocks >= 2,
              "动力 PEEQ 应按频率保存多个输出快照");
    snprintf(base, sizeof(base), "%s/dyn_el_peeq_multi", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(file_contains(
                  dat_path,
                  "equivalent plastic strain (elem, integ.pnt.,peeq)"
                  " for set E1 and time"),
              "动力 DAT PEEQ 块标题应使用 ELSET 名称");
    DYN_CHECK(count_lines_with(
                  dat_path,
                  "equivalent plastic strain (elem, integ.pnt.,peeq)") ==
                  expected_blocks,
              "动力 DAT PEEQ 块数量应匹配输出快照数");
    DYN_REQUIRE(read_dat_last_element_row(dat_path,
                                          "equivalent plastic strain",
                                          1, 1, 1, &value),
                "动力 DAT PEEQ 块应包含 ELSET 内单元 1");
    DYN_CHECK(fabs(value) < 1.0e-12,
              "动力 DAT PEEQ 零块应输出零值");
    DYN_CHECK(!read_dat_last_element_row(dat_path,
                                         "equivalent plastic strain",
                                         2, 1, 1, &value),
              "动力 DAT PEEQ 块不应包含 ELSET 外单元 2");
    DYN_CHECK(count_lines_with(frd_path, " -4  PE          1    1") ==
                  expected_blocks,
              "动力 FRD 应按快照写出 PE 零块");
    DYN_CHECK(file_contains(frd_path, " -5  PE          1    1    0    0"),
              "动力 FRD 应包含 PE 分量行");
    DYN_REQUIRE(read_frd_last_block(frd_path, "PE", &model, 1, pe_values),
                "动力 FRD 应包含 PE 数据块");
    for (i = 0; i < 3; ++i) {
        DYN_CHECK(fabs(pe_values[i]) < 1.0e-12,
                  "动力 FRD PE 节点值应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

