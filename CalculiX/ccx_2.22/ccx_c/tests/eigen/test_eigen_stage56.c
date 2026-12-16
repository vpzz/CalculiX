#include "test_eigen_common.h"

/*
 * 检查模态/屈曲空打印块的运行与输出语义以及零自由方程模态/屈曲拒绝。
 * 覆盖：空 *NODE PRINT 与 *EL PRINT 在模态与屈曲步关闭逐模态输出且仍输出
 * 特征值/屈曲因子表；全固定零自由方程模态和屈曲步明确报错。
 */
void test_eigen_empty_print_and_zero_free(void)
{
    static const char *const modal_base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n";
    static const char *const modal_empty_step =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=NALL\n"
        "*EL PRINT\n"
        "*END STEP\n";
    static const char *const beam_buckle =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*BUCKLE\n1\n*CLOAD\n2,1,-1.\n"
        "*NODE PRINT\n"
        "*EL PRINT\n"
        "*END STEP\n";
    static const char *const clamped_truss =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,1,3\n";
    char text[4096];
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char *dat;
    char *frd;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    double expected_omega = sqrt(50.0);
    double expected_cycles = sqrt(50.0) / (2.0 * 3.14159265358979323846);
    int status;

    snprintf(text, sizeof(text), "%s%s", modal_base, modal_empty_step);
    status = run_eigen_case("stage56_modal_empty.inp", text, &model, &spec,
                            &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(spec.node_print_frequency == 0.0 &&
                    spec.el_print_frequency == 0.0 &&
                    !spec.node_print_u && !spec.el_print_s,
                "模态空打印块应在分析请求中保持关闭状态");
    EIGEN_CHECK(result.mode_count == 1 && result.mode_results == NULL &&
                    eigen_close(result.eigenvalues[0], 50.0, 1.0e-10) &&
                    eigen_close(result.omegas[0], expected_omega,
                                1.0e-10) &&
                    eigen_close(result.frequencies[0], expected_cycles,
                                1.0e-10),
                "空打印块不应阻止模态特征值求解");
    snprintf(base, sizeof(base), "%s/stage56_modal_empty", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    dat = eigen_read_text(dat_path);
    frd = eigen_read_text(frd_path);
    EIGEN_REQUIRE(dat != NULL && frd != NULL, "模态空打印输出读取失败");
    EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                    strstr(dat, "      1   5.0000000E+01") != NULL,
                "模态空打印 DAT 仍应输出特征值表");
    EIGEN_CHECK(strstr(dat, "displacements (vx,vy,vz)") == NULL &&
                    strstr(dat, "stresses (elem") == NULL &&
                    strstr(dat, "and mode") == NULL,
                "模态空打印 DAT 不应输出逐模态位移/应力块");
    EIGEN_CHECK(strstr(frd, "1PMODE") == NULL &&
                    strstr(frd, " -4  DISP") == NULL,
                "模态空打印 FRD 不应输出逐模态结果块");
    free(dat);
    free(frd);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_eigen_case("stage56_buckle_empty.inp", beam_buckle, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(result.is_buckling && result.mode_count == 1 &&
                    result.mode_results == NULL &&
                    result.eigenvalues[0] > 0.0 &&
                    fabs(result.eigenvalues[0] - 0.020596766) < 1.0e-6,
                "屈曲步空打印块应正常求得官方梁屈曲因子");
    snprintf(base, sizeof(base), "%s/stage56_buckle_empty", g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result, base,
                                            &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "屈曲空打印输出读取失败");
    EIGEN_CHECK(strstr(dat, "B U C K L I N G   F A C T O R   O U T P U T") !=
                    NULL &&
                    strstr(dat, "M O D E") == NULL,
                "屈曲空打印 DAT 应只输出屈曲因子表");
    free(dat);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s*STEP\n*FREQUENCY\n1\n*END STEP\n",
             clamped_truss);
    EIGEN_CHECK(eigen_expect_error("stage56_zero_free_modal.inp", text,
                                   "没有自由自由度"),
                "零自由方程模态步应明确报错");
    snprintf(text, sizeof(text),
             "%s*STEP\n*BUCKLE\n1\n*CLOAD\n2,1,-1.\n*END STEP\n",
             clamped_truss);
    EIGEN_CHECK(eigen_expect_error("stage56_zero_free_buckle.inp", text,
                                   "没有自由自由度"),
                "零自由方程屈曲步应明确报错");
}

/*
 * 检查静力预载步后的模态输出保留预载步 DAT 打印块及步骤编号。
 * 模型为 SPRINGA+MASS：预载步 CLOAD 产生位移 0.1 并打印 U；第二频率步
 * 空 *NODE PRINT 作为无打印请求关闭逐模态输出。验证结果结构保留预载结果、
 * DAT 同时包含 STEP 1 位移块与 STEP 2 特征值表，以及第二频率步带 U 打印时
 * 模态块标题步骤号为 2。
 */
void test_eigen_preload_print_output(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ES\n1,1,2\n"
        "*ELEMENT,TYPE=MASS,ELSET=EM\n2,2\n"
        "*SPRING,ELSET=ES\n100.\n"
        "*MASS,ELSET=EM\n2.\n"
        "*BOUNDARY\n1,1,6\n2,2,3\n";
    static const char *const preload_step =
        "*STEP\n*STATIC\n*CLOAD\n2,1,10.\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    static const char *const empty_frequency =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=NALL\n*END STEP\n";
    static const char *const print_frequency =
        "*STEP\n*FREQUENCY\n1\n"
        "*NODE PRINT,NSET=NALL\nU\n*END STEP\n";
    char text[4096];
    char base_name[1024];
    char dat_path[1100];
    char *dat;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxEigenResult result;
    CcxError error;
    ccx_int node_id;
    double values[3];
    int status;

    snprintf(text, sizeof(text), "%s%s%s", base, preload_step,
             empty_frequency);
    status = run_eigen_case("stage56_preload_empty_freq.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_CHECK(result.has_preload_result == 1 &&
                    result.preload_result.displacements != NULL &&
                    fabs(result.preload_result.displacements[1 * 3] - 0.1) <
                        1.0e-12,
                "预载模态结果应保留静力预载位移 0.1");
    EIGEN_CHECK(result.mode_count == 1 && result.mode_results == NULL &&
                    spec.node_print_frequency == 0.0 &&
                    !spec.node_print_u,
                "第二频率步空打印块应关闭逐模态输出但保留模态频率");
    snprintf(base_name, sizeof(base_name), "%s/stage56_preload_empty_freq",
             g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result,
                                            base_name, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "预载模态 DAT 读取失败");
    EIGEN_CHECK(eigen_count_text(dat, "S T E P       1") == 1 &&
                    eigen_count_text(dat, "S T E P       2") == 1,
                "预载模态 DAT 应分别写出 STEP 1 与 STEP 2 步骤头");
    EIGEN_CHECK(eigen_dat_node_row(
                    dat, "displacements (vx,vy,vz) for set NALL and time", 1,
                    &node_id, values) &&
                    node_id == 2 && fabs(values[0] - 0.1) < 1.0e-6,
                "预载模态 DAT 应包含 STEP 1 节点 2 位移 0.1");
    EIGEN_CHECK(strstr(dat, "E I G E N V A L U E   O U T P U T") != NULL &&
                    strstr(dat, "displacements (vx,vy,vz) for set NALL and "
                                "mode") == NULL,
                "预载后频率步空打印不应写出模态位移块");
    free(dat);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text), "%s%s%s", base, preload_step,
             print_frequency);
    status = run_eigen_case("stage56_preload_print_freq.inp", text, &model,
                            &spec, &result, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(base_name, sizeof(base_name), "%s/stage56_preload_print_freq",
             g_eigen_workdir);
    status = ccx_output_write_eigen_results(&model, &spec, &result,
                                            base_name, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_name);
    dat = eigen_read_text(dat_path);
    EIGEN_REQUIRE(dat != NULL, "预载模态打印 DAT 读取失败");
    EIGEN_CHECK(strstr(dat, "displacements (vx,vy,vz) for set NALL and mode 1, "
                            "eigenvalue") != NULL,
                "预载后频率步 U 请求应写出模态位移块");
    EIGEN_CHECK(eigen_count_text(dat, "S T E P       2") >= 2,
                "预载后频率步特征值表与模态块步骤号都应为 2");
    free(dat);
    ccx_eigen_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
