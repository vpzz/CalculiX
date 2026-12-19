#include "test_dynamics_common.h"
#include "dynamics.h"

/* 阶段159：显式罚接触、静力→显式两步与接触类型切换求解测试。 */
#define S159_MESH                                                             \
    "*NODE,NSET=NALL\n"                                                        \
    "1,1,1,0\n2,1,0,0\n3,1,0,1\n4,1,1,1\n"                                    \
    "5,0,1,0\n6,0,0,0\n7,0,0,1\n8,0,1,1\n"                                    \
    "9,0.75,0.75,1\n10,0.75,0.25,1\n11,0.75,0.25,1.5\n12,0.75,0.75,1.5\n"    \
    "13,0.25,0.75,1\n14,0.25,0.25,1\n15,0.25,0.25,1.5\n16,0.25,0.75,1.5\n"    \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                       \
    "2,9,10,11,12,13,14,15,16\n"                                              \
    "*SURFACE,NAME=SSL\n2,S3\n*SURFACE,NAME=SMAST\n1,S5\n"
#define S159_MATERIAL                                                         \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,0.\n*DENSITY\n7.8E-9\n"             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S159_FIX                                                              \
    "*NSET,NSET=NTOP\n11,12,15,16\n*BOUNDARY\n1,1,3\n2,1,3\n5,1,3\n"          \
    "6,1,3\nNTOP,1,2\n"
#define S159_STATIC                                                           \
    "*STEP,NLGEOM\n*STATIC\n1.e-20,1.e-20\n*DLOAD\n2,P5,100.\n"               \
    "*NODE FILE\nU,RF\n*EL FILE\nS,ENER\n*CONTACT FILE\nCSTRESS\n*END STEP\n"

/*
 * 解析全部位移/反力并构造二维重启动辅助：返回节点 11 的 z 位移。
 * result：结果结构；node_count：节点数。返回值：节点 11（索引 10）
 * z 位移。
 */
static double s159_node_z11(const CcxStaticResult *result, ccx_int node_count)
{
    if (result == NULL || result->displacements == NULL ||
        node_count < 11) {
        return 0.0;
    }
    return result->displacements[10 * 3 + 2];
}

/*
 * 运行静力预载+显式两步混合算例并返回两步结果。
 * name：用例名；text：输入文本；model/spec/static_result/dyn_result/error：
 * 由调用方初始化并在成功时拥有结果。
 * 返回值：CCX_OK 或错误码。
 */
static int s159_run_hybrid(const char *name, const char *text,
                           CcxModel *model, CcxAnalysisSpec *spec,
                           CcxStaticResult *static_result,
                           CcxStaticResult *dyn_result, CcxError *error)
{
    int status = parse_dyn_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_static_explicit_two_step(
            model, spec, static_result, dyn_result, error);
    }
    return status;
}

/*
 * 检查 N2S 静力预载→显式罚接触两步：预载位移/接触状态保留、显式步
 * 增量/时间继承、接触状态最终存在及输出文件写入。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_hybrid_penalty_n2s(void)
{
    static const char *const text =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,0.1\n"
        "*FRICTION\n1.e10,1.e5\n"
        S159_MATERIAL S159_FIX S159_STATIC
        "*STEP,NLGEOM,INC=1000\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=1000\nELSE,ELKE,ENER\n"
        "*CONTACT PRINT,FREQUENCY=1000\nCELS\n"
        "*CLOAD\n13,1,1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    char base[1024];
    char frd[1200];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = s159_run_hybrid("stage159_hyb_n2s.inp", text, &model, &spec,
                             &first, &second, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(first.increment_count == 1 &&
                  first.displacements != NULL &&
                  s159_node_z11(&first, model.node_count) < -1.0e-6,
              "第一静力预载步应完成 1 个增量并产生压缩位移");
    DYN_CHECK(first.contact_status_count == 4 &&
                  !first.contact_statuses[0].surface_to_surface,
              "第一静力 N2S 步应产生 4 个节点面接触状态");
    DYN_CHECK(second.is_dynamic && second.is_explicit &&
                  second.dynamic_increment_count >= 2 &&
                  second.dynamic_step_number == 2 &&
                  fabs(second.dynamic_times[second.dynamic_output_count - 1] -
                       2.0e-8) < 1.0e-15,
              "第二显式步应继承时间步并完成至总时间 2e-8");
    DYN_CHECK(second.contact_status_count == 4 &&
                  second.dynamic_energies == NULL,
              "显式罚接触结果应保存 4 个从节点接触状态");
    DYN_CHECK(second.dynamic_element_internal_energy != NULL &&
                  second.dynamic_element_kinetic_energy != NULL &&
                  second.dynamic_element_kinetic_energy[1] > 0.0,
              "显式罚接触应保存逐单元内能/动能供 ELSE/ELKE 输出");
    snprintf(base, sizeof(base), "%s/stage159_hyb_n2s_out",
             g_dyn_workdir != NULL ? g_dyn_workdir : ".");
    status = ccx_output_write_static_explicit_results(
        &model, &spec, &first, &second, base, &error);
    DYN_CHECK(status == CCX_OK, error.message);
    snprintf(frd, sizeof(frd), "%s.frd", base);
    DYN_CHECK(file_contains(frd, "1PSTEP") &&
                  count_lines_with(frd, "100CL") >= 4,
              "混合输出 FRD 应包含静力步与显式步记录头");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 S2S 静力预载→显式步 *CHANGE CONTACT TYPE,TO NODE TO SURFACE：
 * 第一静力步保持 S2S 接触状态，第二显式步切换为 N2S 并求解。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_change_to_n2s(void)
{
    static const char *const text =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,3.\n"
        "*FRICTION\n0.2,1.e5\n"
        S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*STATIC\n1.e-20,1.e-20\n*DLOAD\n2,P5,100.\n"
        "*NODE FILE\nU\n*END STEP\n"
        "*STEP,NLGEOM,INC=1000\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*CHANGE CONTACT TYPE,TO NODE TO SURFACE\n"
        "*CLOAD\n11,3,-1.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;
    int i;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = s159_run_hybrid("stage159_change_n2s.inp", text, &model,
                             &spec, &first, &second, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(first.contact_status_count > 0 &&
                  first.contact_statuses[0].surface_to_surface,
              "第一静力步应保持原始 SURFACE TO SURFACE 接触状态");
    DYN_CHECK(second.is_explicit && second.dynamic_increment_count >= 2 &&
                  second.contact_status_count == 4,
              "第二显式步切换为 NODE TO SURFACE 后应产生 4 个节点接触状态");
    for (i = 0; i < second.contact_status_count; ++i) {
        DYN_CHECK(!second.contact_statuses[i].surface_to_surface,
                  "切换后接触状态应全部为 NODE TO SURFACE");
    }
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 S2S 静力预载→显式 *CHANGE CONTACT TYPE,TO MASSLESS：第二显式步
 * 应走质量less路径并完成时间积分，位移继承静力预载。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_change_to_massless(void)
{
    static const char *const text =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,3.\n"
        "*FRICTION\n0.2,1.e5\n"
        S159_MATERIAL S159_FIX
        "*STEP,NLGEOM\n*STATIC\n1.e-20,1.e-20\n*DLOAD\n2,P5,100.\n"
        "*NODE FILE\nU\n*END STEP\n"
        "*STEP,NLGEOM,INC=1000\n*DYNAMIC,EXPLICIT\n,4.e-8\n"
        "*CHANGE CONTACT TYPE,TO MASSLESS\n"
        "*CLOAD\n11,3,-2.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    double z0;
    double z1;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = s159_run_hybrid("stage159_change_ml.inp", text, &model, &spec,
                             &first, &second, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    z0 = s159_node_z11(&first, model.node_count);
    z1 = s159_node_z11(&second, model.node_count);
    DYN_CHECK(second.is_explicit && second.dynamic_increment_count >= 1 &&
                  fabs(second.dynamic_times[
                           second.dynamic_output_count - 1] - 4.0e-8) <
                      1.0e-15,
              "切换 TO MASSLESS 后显式步应完成至总时间 4e-8");
    DYN_CHECK(isfinite(z0) && isfinite(z1) &&
                  fabs(z1 - z0) > 1.0e-7,
              "质量less 显式步应在静力预载位移基础上继续变形");
    DYN_CHECK(second.dynamic_min_time_step > 0.0 &&
                  second.dynamic_min_time_step <= 4.0e-8 * (1.0 + 1.0e-12),
              "质量less 显式步应记录不超过分析步总时间的稳定时间步");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查单分析步显式 S2S/N2S 罚接触求解与能量/时间步输出。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_explicit_penalty_single_step(void)
{
    static const char *const text =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7\n"
        "*FRICTION\n0.2,1.e5\n"
        S159_MATERIAL S159_FIX
        "*STEP,NLGEOM,INC=100\n*DYNAMIC,EXPLICIT\n1.e-8,2.e-8,,2.e-8\n"
        "*DLOAD\n2,P5,100.\n*NODE PRINT,NSET=NTOP,FREQUENCY=1\nU\n"
        "*CONTACT PRINT,FREQUENCY=1\nCELS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_dyn_case("stage159_single_s2s.inp", text, &model, &spec,
                          &result, &error);
    DYN_REQUIRE(status == CCX_OK, error.message);
    DYN_CHECK(result.is_dynamic && result.is_explicit &&
                  result.dynamic_increment_count >= 1 &&
                  result.dynamic_times[result.dynamic_output_count - 1] >
                      0.0,
              "单分析步显式 S2S 罚接触应完成时间积分");
    DYN_CHECK(result.contact_status_count > 0 &&
                  result.contact_statuses[0].surface_to_surface,
              "显式 S2S 罚接触应保存面面接触状态");
    DYN_CHECK(result.dynamic_critical_time_step > 0.0 &&
                  result.dynamic_min_time_step > 0.0,
              "显式 S2S 罚接触应记录稳定时间步");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查显式罚接触/混合序列不支持组合的运行时明确报错。
 * 无入参；通过断言记录检查结果。
 */
void test_stage159_hybrid_errors(void)
{
    static const char *const hard_contact =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=HARD\n"
        S159_MATERIAL S159_FIX
        "*STEP,NLGEOM,INC=100\n*DYNAMIC,EXPLICIT\n,2.e-8\n"
        "*DLOAD\n2,P5,100.\n*END STEP\n";
    static const char *const direct_contact =
        S159_MESH
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSL,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e7,0.1\n"
        S159_MATERIAL S159_FIX
        "*STEP,NLGEOM,INC=100\n*DYNAMIC,EXPLICIT,DIRECT\n2.e-8,2.e-8\n"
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
    status = parse_dyn_case("stage159_hard.inp", hard_contact, &model, &spec,
                            &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    DYN_CHECK(status != CCX_OK && strstr(error.message, "LINEAR") != NULL,
              "显式罚接触应明确拒绝 HARD 压力-过闭关系");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_dyn_case("stage159_direct.inp", direct_contact, &model,
                            &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
    }
    DYN_CHECK(status != CCX_OK && strstr(error.message, "DIRECT") != NULL,
              "显式罚接触应明确拒绝 DIRECT 固定增量");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
