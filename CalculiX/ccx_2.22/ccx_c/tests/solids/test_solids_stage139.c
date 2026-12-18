#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段139 稳态热传导扩展数值测试：三维 *RADIATE Newton 解析解、
 * 二维/轴对称 CPE/CPS/CAX 热传导解析解与错误边界。
 */
#define S139_RAD_MESH                                                         \
    "*NODE,NSET=NALL\n"                                                       \
    "1,1.,1.,0.\n2,1.,0.,0.\n3,1.,0.,1.\n4,1.,1.,1.\n"                       \
    "5,0.,1.,0.\n6,0.,0.,0.\n7,0.,0.,1.\n8,0.,1.,1.\n"                       \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=FIX\n5,6,7,8\n"                                               \
    "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"                         \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.,0.\n"                              \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S139_RAD_PHYS                                                         \
    "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,STEFAN BOLTZMANN=5.669E-8\n"
#define S139_RAD_STEP                                                         \
    "*STEP,INC=100\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"                     \
    "*BOUNDARY\nFIX,11,11,0.\n"
#define S139_RAD_END                                                          \
    "*NODE PRINT,NSET=NALL\nNT,RFL\n*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n"
#define S139_SQ_MESH                                                          \
    "*NODE,NSET=NALL\n1,0.,0.\n2,1.,0.\n3,1.,1.\n4,0.,1.\n"                   \
    "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=RIGHT\n2,3\n"
#define S139_PLANE_MAT                                                        \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n"
#define S139_PLANE_STEP                                                       \
    "*STEP\n*HEAT TRANSFER,STEADY STATE\n"                                    \
    "*BOUNDARY\nLEFT,11,11,0.\nRIGHT,11,11,2.\n"                              \
    "*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n"
#define S139_CAX4_HEAD                                                        \
    "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n"                   \
    "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"                              \
    "*NSET,NSET=N1\n1,4\n*NSET,NSET=N2\n2,3\n"                               \
    "*MATERIAL,NAME=EL\n*DENSITY\n7800.\n*CONDUCTIVITY\n50.\n"               \
    "*SPECIFIC HEAT\n446.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"

/* 解析并求解一个稳态热传导文本，返回状态并填充模型、请求与结果。 */
static int s139_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxHeatResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_heat(model, spec, result, error);
    }
    return status;
}

/* 检查全部单元积分点热流分量与期望值在容差内一致。 */
static int s139_flux_all(const CcxHeatResult *result, double qx, double qy,
                         double qz, double tolerance)
{
    ccx_int e;

    for (e = 0; e < result->element_count; ++e) {
        int p;

        for (p = 0; p < result->element_ip_count[e]; ++p) {
            size_t base = (size_t)(result->element_ip_offset[e] + p) * 3;

            if (fabs(result->element_fluxes[base] - qx) > tolerance ||
                fabs(result->element_fluxes[base + 1] - qy) > tolerance ||
                fabs(result->element_fluxes[base + 2] - qz) > tolerance) {
                return 0;
            }
        }
    }
    return 1;
}

/* 累加全部节点热生成值，返回总和。 */
static double s139_hgen_sum(const CcxHeatResult *result)
{
    double sum = 0.0;
    ccx_int i;

    for (i = 0; i < result->node_count; ++i) {
        sum += result->heat_generation[i];
    }
    return sum;
}

/* 检查三维 C3D8 辐射官方解析解及与 FILM 叠加、发射率变化。 */
void test_stage139_radiation_analytic(void)
{
    static const char *const rad_text =
        S139_RAD_MESH S139_RAD_PHYS S139_RAD_STEP
        "*RADIATE\n1,R1,-12.,1.\n" S139_RAD_END;
    static const char *const film_text =
        S139_RAD_MESH S139_RAD_PHYS S139_RAD_STEP
        "*RADIATE\n1,R1,-12.,0.\n*FILM\n1,F1,-12.,10.\n" S139_RAD_END;
    static const char *const combo_text =
        S139_RAD_MESH S139_RAD_PHYS S139_RAD_STEP
        "*RADIATE\n1,R1,-12.,0.3\n*FILM\n1,F1,-12.,10.\n" S139_RAD_END;
    static const char *const eps_half_text =
        S139_RAD_MESH S139_RAD_PHYS S139_RAD_STEP
        "*RADIATE\n1,R1,-12.,0.5\n" S139_RAD_END;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    double t_face;
    double sigma = 5.669e-8;
    double residual;
    int status;
    int node;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_oneel8ra.inp", rad_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 4; ++node) {
        SOLID_CHECK(fabs(result.temperatures[node] + 0.9507386) < 1.0e-6,
                    "辐射单元自由面温度应为 -0.9507386");
        SOLID_CHECK(fabs(result.heat_generation[node] + 11.88423) < 2.0e-4,
                    "辐射单元自由面节点热生成应为 -11.88423");
    }
    for (node = 4; node < 8; ++node) {
        SOLID_CHECK(fabs(result.temperatures[node]) < 1.0e-12 &&
                        fabs(result.heat_generation[node] - 11.88423) <
                            2.0e-4,
                    "固定面温度 0、节点热生成应为 +11.88423");
    }
    SOLID_CHECK(s139_flux_all(&result, 47.53693, 0.0, 0.0, 2.0e-4),
                "辐射单元 HFL qx 应为 47.53693");
    SOLID_CHECK(fabs(result.time - 1.0) < 1e-12 &&
                    result.element_ip_count[0] == 8 &&
                    result.max_free_residual < 1.0e-6,
                "辐射结果时间/积分点数/残差应合理");
    t_face = result.temperatures[0];
    residual = 50.0 * t_face + sigma *
               (pow(t_face + 273.15, 4.0) - pow(261.15, 4.0));
    SOLID_CHECK(fabs(residual) < 1.0e-6 &&
                    fabs(result.element_fluxes[0] + 50.0 * t_face) < 1e-6,
                "辐射面能量平衡 k*T+eps*sigma*(T_abs^4-Tsink_abs^4)=0");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_radeps0.inp", film_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] + 2.0) < 1.0e-9 &&
                    s139_flux_all(&result, 100.0, 0.0, 0.0, 1.0e-7),
                "发射率为 0 时 RADIATE 不贡献，结果应与 FILM 解 -2 一致");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_radfilm.inp", combo_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    t_face = result.temperatures[1];
    residual = 50.0 * t_face + 10.0 * (t_face + 12.0) + 0.3 * sigma *
               (pow(t_face + 273.15, 4.0) - pow(261.15, 4.0));
    SOLID_CHECK(fabs(residual) < 1.0e-6,
                "RADIATE 与 FILM 叠加应满足传导+对流+辐射平衡");
    SOLID_CHECK(fabs(result.element_fluxes[0] + 50.0 * t_face) < 1.0e-6 &&
                    fabs(result.temperatures[0] - t_face) < 1.0e-10,
                "叠加辐射/对流面温度均匀且 HFL=-k*dT/dx");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_radhalf.inp", eps_half_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    t_face = result.temperatures[0];
    residual = 50.0 * t_face + 0.5 * sigma *
               (pow(t_face + 273.15, 4.0) - pow(261.15, 4.0));
    SOLID_CHECK(fabs(residual) < 1.0e-6 &&
                    fabs(t_face) < 0.9507386,
                "发射率 0.5 应得到满足平衡的不同温度解");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查辐射缺失物理常数、非法绝对零度与二维载荷拒绝边界。 */
void test_stage139_radiation_errors(void)
{
    static const char *const no_phys =
        S139_RAD_MESH S139_RAD_STEP "*RADIATE\n1,R1,-12.,1.\n" S139_RAD_END;
    static const char *const bad_abs =
        S139_RAD_MESH
        "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=300.,STEFAN BOLTZMANN=5.669E-8\n"
        S139_RAD_STEP "*RADIATE\n1,R1,-12.,1.\n" S139_RAD_END;
    static const char *const shell_text =
        "*NODE,NSET=NALL\n1,0.,0.\n2,1.,0.\n3,1.,1.\n4,0.,1.\n"
        "*ELEMENT,TYPE=S4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n"
        "*SHELL SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\n1,11,11,0.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_solid_case("stage139_nophys.inp", no_phys, &model, &spec,
                              &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "PHYSICAL CONSTANTS") != NULL,
                "RADIATE 缺少物理常数应明确报错");
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_badabs.inp", bad_abs, &model, &spec,
                        &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    (strstr(error.message, "绝对温度") != NULL ||
                     strstr(error.message, "ABSOLUTE ZERO") != NULL),
                "非法绝对零度导致绝对温度非正应明确报错");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_shell.inp", shell_text, &model, &spec,
                        &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "仅支持三维实体") != NULL,
                "壳单元进入稳态热分析应明确拒绝");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 CPE/CPS 平面与 CAX 轴对称稳态导热解析解、厚度与重量权重。 */
void test_stage139_plane_cax_conduction(void)
{
    static const char *const cpe4_text =
        S139_SQ_MESH "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        S139_PLANE_MAT "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        S139_PLANE_STEP;
    static const char *const cpe4_thick_text =
        S139_SQ_MESH "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
        S139_PLANE_MAT "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n2.\n"
        S139_PLANE_STEP;
    static const char *const cps4_text =
        S139_SQ_MESH "*ELEMENT,TYPE=CPS4,ELSET=EALL\n1,1,2,3,4\n"
        "*MATERIAL,NAME=EL\n*DENSITY\n7800.\n*CONDUCTIVITY\n50.\n"
        "*SPECIFIC HEAT\n446.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*STEP,NLGEOM\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\nLEFT,11,11,0.\nRIGHT,11,11,2.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n";
    static const char *const cax4_text =
        S139_CAX4_HEAD "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\nN1,11,11,0.\nN2,11,11,1.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n";
    static const char *const cax6_text =
        "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,1.,1.\n"
        "4,1.5,0.\n5,1.5,0.5\n6,1.,0.5\n"
        "*ELEMENT,TYPE=CAX6,ELSET=EALL\n1,1,2,3,4,5,6\n"
        "*NSET,NSET=BOT\n1,2,4\n*NSET,NSET=TOP\n3\n"
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
        "*STEP\n*HEAT TRANSFER,STEADY STATE\n"
        "*BOUNDARY\nBOT,11,11,0.\nTOP,11,11,1.\n"
        "5,11,11,0.5\n6,11,11,0.5\n"
        "*EL PRINT,ELSET=EALL\nHFL\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    double sum;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_cpe4.inp", cpe4_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] - 2.0) < 1.0e-10 &&
                    fabs(result.temperatures[3]) < 1.0e-10 &&
                    s139_flux_all(&result, -100.0, 0.0, 0.0, 1.0e-7),
                "CPE4 线性温度场应得到 T=2x 与 qx=-100");
    SOLID_CHECK(fabs(result.heat_generation[0] + 50.0) < 1e-6 &&
                    fabs(result.heat_generation[1] - 50.0) < 1e-6 &&
                    fabs(result.heat_generation[2] - 50.0) < 1e-6 &&
                    fabs(result.heat_generation[3] + 50.0) < 1e-6 &&
                    result.element_ip_count[0] == 4,
                "CPE4 厚度 1 时节点热生成左右各 ±50");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_cpe4t2.inp", cpe4_thick_text, &model,
                        &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s139_flux_all(&result, -100.0, 0.0, 0.0, 1.0e-7) &&
                    fabs(result.heat_generation[0] + 100.0) < 1e-6 &&
                    fabs(result.heat_generation[1] - 100.0) < 1e-6,
                "二维平面厚度 2 应使热流不变、节点热生成加倍");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_cps4.inp", cps4_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] - 2.0) < 1.0e-10 &&
                    s139_flux_all(&result, -100.0, 0.0, 0.0, 1.0e-7) &&
                    fabs(result.heat_generation[0] + 50.0) < 1e-6,
                "CPS4 含 *DENSITY/*SPECIFIC HEAT 与 *STEP,NLGEOM 应得同一解");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_cax4.inp", cax4_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] - 1.0) < 1.0e-10 &&
                    s139_flux_all(&result, -50.0, 0.0, 0.0, 1.0e-7),
                "CAX4 径向线性温度应得到 qx=-50、qz=0");
    sum = s139_hgen_sum(&result);
    SOLID_CHECK(fabs(sum) < 1.0e-6 &&
                    fabs(result.heat_generation[0] +
                         75.0 * 3.14159265358979323846) < 1.0e-6 &&
                    fabs(result.heat_generation[1] -
                         75.0 * 3.14159265358979323846) < 1.0e-6 &&
                    fabs(result.heat_generation[3] +
                         75.0 * 3.14159265358979323846) < 1.0e-6,
                "CAX4 节点热生成应为 ±75*pi 且总和为零");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s139_solve("stage139_cax6.inp", cax6_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.element_ip_count[0] == 3 &&
                    fabs(result.temperatures[2] - 1.0) < 1.0e-10 &&
                    s139_flux_all(&result, 0.0, -50.0, 0.0, 1.0e-7),
                "CAX6 轴向线性场应得到 3 积分点 qy=-50 与 qz=0");
    sum = s139_hgen_sum(&result);
    SOLID_CHECK(fabs(sum) < 1.0e-6 &&
                    fabs(result.heat_generation[0] + 52.35987756) < 1e-5 &&
                    fabs(result.heat_generation[2] - 52.35987756) < 1e-5 &&
                    fabs(result.heat_generation[3] + 314.15926536) < 1e-5 &&
                    fabs(result.heat_generation[4] - 314.15926536) < 1e-5,
                "CAX6 节点热生成应与 2*pi*r 权重解析值一致");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
