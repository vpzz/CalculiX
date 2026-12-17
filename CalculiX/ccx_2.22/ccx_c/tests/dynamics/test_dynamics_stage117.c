#include "test_dynamics_common.h"

/*
 * 解析并运行第一阶段 NLGEOM 预载后的扰动频率存储与模态动力算例。
 * name：文件名；text：输入文本；model、spec、result、modes：输出对象；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int run_stage117_modal_case(const char *name, const char *text,
                                   CcxModel *model, CcxAnalysisSpec *spec,
                                   CcxStaticResult *result,
                                   CcxEigenResult *modes, CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    ccx_eigen_result_init(modes);
    status = parse_dyn_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_modal_dynamic(model, spec, result, modes,
                                           error);
    }
    return status;
}

/*
 * 释放阶段117模态动力测试对象。
 * model、spec、result、modes：待释放对象。
 */
static void free_stage117_modal_case(CcxModel *model, CcxAnalysisSpec *spec,
                                     CcxStaticResult *result,
                                     CcxEigenResult *modes)
{
    ccx_eigen_result_free(modes);
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 检查 NLGEOM 静力预载→扰动频率存储→扰动模态动力：
 * 特征值采用预载后切线、初始扰动位移/速度为零、输出时间叠加预载时间、
 * 步号/增量正确，并检查 DAT 的 STEP 2/3 与 STEP 3 输出块。
 */
void test_stage117_preloaded_perturbation_modal(void)
{
    static const char *const base =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*DENSITY\n3.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n1.\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n";
    static const char *const steps =
        "*STEP,NLGEOM\n*STATIC\n0.5,0.5\n*CLOAD\n2,1,10.\n*END STEP\n"
        "*STEP,PERTURBATION\n*FREQUENCY,STORAGE=YES\n1\n*END STEP\n"
        "*STEP,PERTURBATION\n*MODAL DYNAMIC\n0.001,0.01\n"
        "*MODAL DAMPING\n1,0.02\n"
        "*NODE PRINT,NSET=NALL\nU,V\n*END STEP\n";
    static const char *const init_pre =
        "*INITIAL CONDITIONS,TYPE=DISPLACEMENT\n2,1,0.001\n";
    char text[8192];
    char base_path[1024];
    char dat_path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxEigenResult modes;
    CcxError error;
    double u;
    double lambda;
    double expected;
    ccx_int i;
    int status;

    snprintf(text, sizeof(text), "%s%s", base, steps);
    status = run_stage117_modal_case("stage117_modal.inp", text, &model,
                                     &spec, &result, &modes, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_REQUIRE(result.dynamic_output_count == 10 &&
                    result.dynamic_step_number == 3 &&
                    result.dynamic_step_numbers != NULL &&
                    modes.mode_count == 1 && modes.has_preload_result &&
                    modes.preload_result.displacements != NULL,
                "预载扰动模态动力结果元数据错误");
    u = modes.preload_result.displacements[3];
    lambda = 1.0 + u;
    expected = 1000.0 * (1.5 * lambda * lambda - 0.5);
    DYN_CHECK(fabs(modes.eigenvalues[0] - expected) <
                  1.0e-7 * expected,
              "模态动力存储特征值应采用 NLGEOM 预载切线");
    for (i = 0; i < result.dynamic_output_count; ++i) {
        size_t offset = (size_t)i * (size_t)model.node_count * 6;
        double time = 0.5 + (double)(i + 1) * 0.001;

        DYN_CHECK(result.dynamic_step_numbers[i] == 3 &&
                      result.dynamic_increments[i] == i + 1 &&
                      fabs(result.dynamic_times[i] - time) < 1.0e-12,
                  "扰动模态动力步号/增量/累计时间错误");
        DYN_CHECK(fabs(result.dynamic_displacements[offset]) < 1.0e-14 &&
                      fabs(result.dynamic_velocities[offset]) < 1.0e-14 &&
                      fabs(result.dynamic_displacements[offset + 3]) <
                          1.0e-14,
                  "扰动模态动力初始扰动应为零且保持零响应");
    }
    snprintf(base_path, sizeof(base_path), "%s/stage117_modal", g_dyn_workdir);
    status = ccx_output_write_modal_dynamic_results(
        &model, &spec, &result, &modes, base_path, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base_path);
    DYN_CHECK(file_contains(dat_path, "S T E P       2") &&
                  file_contains(dat_path, "S T E P       3") &&
                  file_contains(dat_path, "5.0100000E-01") &&
                  file_contains(dat_path, "displacements (vx,vy,vz)") &&
                  file_contains(dat_path, "velocities (vx,vy,vz)") &&
                  count_lines_with(dat_path, "INCREMENT") == 10,
              "预载扰动模态动力 DAT 应写出 STEP 2 特征值表与 STEP 3 零扰动块");
    free_stage117_modal_case(&model, &spec, &result, &modes);

    snprintf(text, sizeof(text), "%s%s%s", base, init_pre, steps);
    status = run_stage117_modal_case("stage117_modal_init.inp", text, &model,
                                     &spec, &result, &modes, &error);
    DYN_CHECK(status != CCX_OK &&
                  strstr(error.message, "INITIAL CONDITIONS") != NULL,
              "扰动模态动力应拒绝非零 *INITIAL CONDITIONS 位移/速度");
    free_stage117_modal_case(&model, &spec, &result, &modes);
}
