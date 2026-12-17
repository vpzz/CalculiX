#include "test_dynamics_common.h"

/*
 * 返回文本文件中最后一次包含 needle 的行号（从 1 开始），未找到返回 0。
 * path：文件路径；needle：子串。返回值：行号或 0。
 */
static int last_line_with(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int number = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        ++number;
        if (strstr(line, needle) != NULL) {
            found = number;
        }
    }
    fclose(file);
    return found;
}

/*
 * 统计 FRD 文件中最后一个指定结果块（如 ENER/STRESS/TOSTRAIN）的节点行数。
 * path：文件路径；block：块名。返回值：该块 -1 节点行数，未找到返回 -1。
 */
static int last_frd_block_rows(const char *path, const char *block)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int active = 0;
    int found = 0;
    int rows = 0;
    int last_rows = -1;

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];

            if (active) {
                last_rows = rows;
                active = 0;
            }
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                active = 1;
                found = 1;
                rows = 0;
            }
            continue;
        }
        if (active && strncmp(line, " -1", 3) == 0) {
            ++rows;
        } else if (active && strncmp(line, " -3", 3) == 0) {
            last_rows = rows;
            active = 0;
        }
    }
    if (active) {
        last_rows = rows;
    }
    fclose(file);
    return found ? last_rows : -1;
}

/*
 * 运行单自由度 T3D2 动力算例并写出 DAT/FRD，检查多 NODE PRINT 块顺序、
 * 独立频率/集合与 NSET 过滤后的 FRD 数值及与未过滤结果的一致性。
 */
void test_stage120_dynamic_multiblock_output(void)
{
    static const char *const prefix =
        "*NSET,NSET=N1\n1\n*NSET,NSET=N2\n2\n";
    static const char *const filtered =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=N1,FREQUENCY=2\nU\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=1\nU,V\n"
        "*EL FILE,NSET=N2,FREQUENCY=1\nENER,S,E\n*END STEP\n";
    static const char *const plain =
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.001,0.01\n"
        "*CLOAD\n2,1,1.\n"
        "*NODE PRINT,NSET=N2,FREQUENCY=1\nU\n"
        "*EL FILE,FREQUENCY=1\nENER,S,E\n*END STEP\n";
    char text[8192];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char base_plain[1024];
    char frd_plain[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double u_vals[6];
    double v_vals[6];
    double ener_filtered[2], stress_filtered[12], strain_filtered[12];
    double ener_plain[2], stress_plain[12], strain_plain[12];
    double omega = sqrt(1000.0);
    double time = 0.01;
    double u_exact = (1.0 - cos(omega * time)) / 1000.0;
    double v_exact = omega * sin(omega * time) / 1000.0;
    int status;

    DYN_REQUIRE(build_sdof_text(text, sizeof(text), prefix, filtered),
                "构造阶段120动力多块输入失败");
    status = run_dyn_case("stage120_dyn_multi.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(spec.node_print_request_count == 2 &&
                  spec.el_file_nset[0] != '\0' && spec.el_file_frequency == 1 &&
                  result.dynamic_increment_count == 10,
              "动力多块与 NSET 过滤元数据错误");
    snprintf(base, sizeof(base), "%s/stage120_dyn_multi", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(count_lines_with(dat_path,
                               "displacements (vx,vy,vz) for set N1 and time") ==
                  5 &&
                  count_lines_with(dat_path,
                                   "displacements (vx,vy,vz) for set N2 and time") ==
                      10 &&
                  count_lines_with(dat_path,
                                   "velocities (vx,vy,vz) for set N2 and time") ==
                      10,
              "各 NODE PRINT 块应按自身频率分别输出");
    DYN_CHECK(last_line_with(dat_path,
                             "displacements (vx,vy,vz) for set N1 and time") <
                  last_line_with(dat_path,
                                 "displacements (vx,vy,vz) for set N2 and time"),
              "同一时刻多个 NODE PRINT 块应按输入顺序写出");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "displacements (vx,vy,vz) for set N1", &model,
                    3, u_vals),
                "应读取 N1 位移块");
    DYN_CHECK(fabs(u_vals[0]) < 1.0e-14 && fabs(u_vals[1]) < 1.0e-14 &&
                  fabs(u_vals[2]) < 1.0e-14,
              "N1 块只含固定节点 1 且位移为零");
    DYN_REQUIRE(read_dat_last_nodal_block(
                    dat_path, "displacements (vx,vy,vz) for set N2", &model,
                    3, u_vals) &&
                    read_dat_last_nodal_block(
                        dat_path, "velocities (vx,vy,vz) for set N2", &model,
                        3, v_vals),
                "应读取 N2 位移与速度块");
    DYN_CHECK(fabs(u_vals[3] - u_exact) <= 5.0e-4 * fabs(u_exact) &&
                  fabs(v_vals[3] - v_exact) <= 5.0e-4 * fabs(v_exact) &&
                  fabs(u_vals[0]) < 1.0e-14,
              "N2 块节点 2 位移/速度应与解析解一致且不含节点 1");
    DYN_CHECK(last_frd_block_rows(frd_path, "ENER") == 1 &&
                  last_frd_block_rows(frd_path, "STRESS") == 1 &&
                  last_frd_block_rows(frd_path, "TOSTRAIN") == 1,
              "EL FILE,NSET=N2 结果块应只写出选中节点");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ENER", &model, 1,
                                    ener_filtered) &&
                    read_frd_last_block(frd_path, "STRESS", &model, 6,
                                        stress_filtered) &&
                    read_frd_last_block(frd_path, "TOSTRAIN", &model, 6,
                                        strain_filtered),
                "应读取过滤后的 ENER/STRESS/TOSTRAIN 块");
    DYN_CHECK(fabs(ener_filtered[0]) < 1.0e-14 &&
                  fabs(stress_filtered[0]) < 1.0e-10 &&
                  fabs(strain_filtered[0]) < 1.0e-12 &&
                  fabs(ener_filtered[1]) > 0.0 &&
                  fabs(stress_filtered[6]) > 0.0,
              "NSET 外节点应被跳过且选中节点结果非零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    DYN_REQUIRE(build_sdof_text(text, sizeof(text), prefix, plain),
                "构造阶段120未过滤对照输入失败");
    status = run_dyn_case("stage120_dyn_plain.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base_plain, sizeof(base_plain), "%s/stage120_dyn_plain",
             g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base_plain,
                                      &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_plain, sizeof(frd_plain), "%s.frd", base_plain);
    DYN_CHECK(last_frd_block_rows(frd_plain, "ENER") == 2 &&
                  last_frd_block_rows(frd_plain, "STRESS") == 2 &&
                  last_frd_block_rows(frd_plain, "TOSTRAIN") == 2,
              "未过滤 EL FILE 应写出全部节点");
    DYN_REQUIRE(read_frd_last_block(frd_plain, "ENER", &model, 1,
                                    ener_plain) &&
                    read_frd_last_block(frd_plain, "STRESS", &model, 6,
                                        stress_plain) &&
                    read_frd_last_block(frd_plain, "TOSTRAIN", &model, 6,
                                        strain_plain),
                "应读取未过滤对照块");
    DYN_CHECK(fabs(stress_plain[0]) > 0.0 &&
                  fabs(ener_plain[1] - ener_filtered[1]) <=
                      1.0e-12 * fmax(1.0, fabs(ener_plain[1])) &&
                  fabs(stress_plain[6] - stress_filtered[6]) <=
                      1.0e-12 * fmax(1.0, fabs(stress_plain[6])) &&
                  fabs(strain_plain[6] - strain_filtered[6]) <=
                      1.0e-12 * fmax(1.0, fabs(strain_plain[6])),
              "过滤前后选中节点能量/应力/应变数值应一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查动力 EL FILE,ELSET 按所选单元节点并集过滤输出节点。
 */
void test_stage120_dynamic_elset_filter(void)
{
    static const char *const input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.\n*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n"
        "*STEP\n*DYNAMIC,ALPHA=0.,DIRECT\n0.0005,0.002\n*CLOAD\n3,1,1.\n"
        "*EL FILE,ELSET=E1,FREQUENCY=1\nENER,S,E\n*END STEP\n";
    char base[1024];
    char frd_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[18];
    double ener[3];
    int status;

    status = run_dyn_case("stage120_elset.inp", input, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/stage120_elset", g_dyn_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    DYN_CHECK(last_frd_block_rows(frd_path, "ENER") == 2 &&
                  last_frd_block_rows(frd_path, "STRESS") == 2 &&
                  last_frd_block_rows(frd_path, "TOSTRAIN") == 2,
              "EL FILE,ELSET 应只写出所选单元节点并集");
    DYN_REQUIRE(read_frd_last_block(frd_path, "ENER", &model, 1, ener) &&
                    read_frd_last_block(frd_path, "STRESS", &model, 6,
                                        stress),
                "应读取 ELSET 过滤结果块");
    DYN_CHECK(fabs(ener[2]) < 1.0e-14 && fabs(stress[2 * 6]) < 1.0e-10 &&
                  fabs(ener[0]) > 0.0 && fabs(ener[1]) > 0.0 &&
                  fabs(stress[0]) > 0.0 && fabs(stress[6]) > 0.0,
              "ELSET 外节点 3 应被过滤且单元节点 1/2 保留");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查模态动力多个 TIMEPOINTS 块合并落点与逐块时点过滤输出。
 */
void test_stage120_modal_timepoints_blocks(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n"
        "*ELEMENT,TYPE=SPRING1,ELSET=ES\n1,1\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,1\n"
        "*SPRING,ELSET=ES\n1\n1000.\n"
        "*MASS,ELSET=EM\n1.\n*BOUNDARY\n1,2,3\n";
    static const char *const step =
        "*TIME POINTS,NAME=A\n2.e-5,7.e-5\n"
        "*TIME POINTS,NAME=B\n4.e-5\n"
        "*STEP\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP\n*MODAL DYNAMIC,DIRECT=NO\n1.e-5,1.e-4\n"
        "*CLOAD\n1,1,1.\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=A\nU\n"
        "*NODE PRINT,NSET=NALL,TIMEPOINTS=B\nV\n*END STEP\n";
    char text[8192];
    char base_path[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double times[4] = {2.0e-5, 4.0e-5, 7.0e-5, 1.0e-4};
    int status;
    ccx_int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    ccx_eigen_result_init(&modes);
    snprintf(text, sizeof(text), "%s%s", base, step);
    status = parse_dyn_case("stage120_modal_tp.inp", text, &model, &spec,
                            &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_modal_dynamic(&model, &spec, &result, &modes,
                                       &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 4,
                "多 TIMEPOINTS 块应保存并集落点与步末快照");
    for (i = 0; i < 4; ++i) {
        DYN_CHECK(fabs(result.dynamic_times[i] - times[i]) < 1.0e-15,
                  "多 TIMEPOINTS 块合并快照时间错误");
    }
    snprintf(base_path, sizeof(base_path), "%s/stage120_modal_tp",
             g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(
        &model, &spec, &result, &modes, base_path, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_path);
    DYN_CHECK(count_lines_with(
                  dat_path,
                  "displacements (vx,vy,vz) for set NALL and time") == 3 &&
                  count_lines_with(
                      dat_path,
                      "velocities (vx,vy,vz) for set NALL and time") == 2,
              "多 TIMEPOINTS 块应仅在各块时点及步末输出自身分量");
    ccx_eigen_result_free(&modes);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
