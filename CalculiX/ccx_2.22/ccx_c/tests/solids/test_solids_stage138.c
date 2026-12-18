#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段138 三维实体稳态热传导解析、载荷、输出与错误测试。
 */
#define S138_C3D8_MESH                                                        \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n2,3,6,7\n"
#define S138_C3D8_MAT                                                         \
    "*MATERIAL,NAME=MAT\n*CONDUCTIVITY\n50.,0.\n"                             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
#define S138_C3D8_STEP "*STEP,INC=100\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
#define S138_C3D8_END "*END STEP\n"
#define S138_C3D8_BASE S138_C3D8_MESH S138_C3D8_MAT
#define S138_OFFICIAL_MESH                                                    \
    "*NODE,NSET=NALL\n"                                                       \
    "1,1.,1.,0.\n2,1.,0.,0.\n3,1.,0.,1.\n4,1.,1.,1.\n"                       \
    "5,0.,1.,0.\n6,0.,0.,0.\n7,0.,0.,1.\n8,0.,1.,1.\n"                       \
    "9,1.,.5,0.\n10,1.,0.,.5\n11,1.,.5,1.\n12,1.,1.,.5\n"                    \
    "13,.5,1.,0.\n14,.5,0.,0.\n15,.5,0.,1.\n16,.5,1.,1.\n"                   \
    "17,0.,.5,0.\n18,0.,0.,.5\n19,0.,.5,1.\n20,0.,1.,.5\n"                   \
    "*ELEMENT,TYPE=C3D20R,ELSET=EALL\n"                                       \
    "1,1,2,3,4,5,6,7,8,9,10,11,12,17,18,19,20,13,14,15,16\n"                 \
    "*NSET,NSET=FIX\n5,6,7,8,17,18,19,20\n"                                  \
    "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n50.,0.\n"                             \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"

/* 统计文本文件中指定子串出现次数，文件不存在返回 -1。 */
static int s138_count_text(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[2048];
    int count = 0;
    size_t length = strlen(needle);

    if (file == NULL) {
        return -1;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        char *cursor = line;

        while ((cursor = strstr(cursor, needle)) != NULL) {
            ++count;
            cursor += length;
        }
    }
    fclose(file);
    return count;
}

/* 解析并求解给定热传导输入，返回状态并填充模型、请求和结果。 */
static int s138_parse_solve(const char *name, const char *text,
                            CcxModel *model, CcxAnalysisSpec *spec,
                            CcxHeatResult *result, CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);

    if (status == CCX_OK) {
        status = ccx_analyze_heat(model, spec, result, error);
    }
    return status;
}

/* 检查所有积分点热流 qx/qy/qz 与给定解析值一致。 */
static int s138_flux_matches(const CcxHeatResult *result,
                             const CcxModel *model, double qx, double qy,
                             double qz)
{
    ccx_int e;

    for (e = 0; e < result->element_count; ++e) {
        int p;

        for (p = 0; p < result->element_ip_count[e]; ++p) {
            size_t base =
                (size_t)(result->element_ip_offset[e] + p) * 3;

            if (fabs(result->element_fluxes[base] - qx) > 1e-7 ||
                fabs(result->element_fluxes[base + 1] - qy) > 1e-7 ||
                fabs(result->element_fluxes[base + 2] - qz) > 1e-7) {
                return 0;
            }
        }
    }
    (void)model;
    return 1;
}

/* 检查 C3D8 两端固定、DFLUX、表面 DFLUX、CFLUX 累加与 FILM 解析解。 */
void test_stage138_conduction_loads(void)
{
    static const char *const fixed_text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n2,3,6,7\n"
        "*MATERIAL,NAME=MAT\n*ELASTIC\n1000.,0.3\n*CONDUCTIVITY\n50.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\nNRIGHT,11,11,2.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n" S138_C3D8_END;
    static const char *const dflux_text =
        S138_C3D8_BASE S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*DFLUX\n1,S4,-100.\n"
        "*NODE PRINT,NSET=NALL\nRFL\n*EL PRINT,ELSET=EALL\nHFL\n"
        S138_C3D8_END;
    static const char *const surface_text =
        S138_C3D8_MESH "*SURFACE,NAME=SUR1\n1,S4\n" S138_C3D8_MAT
        S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*DFLUX\nSUR1,S,-100.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n" S138_C3D8_END;
    static const char *const cflux_text =
        S138_C3D8_BASE S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*CFLUX\nNRIGHT,0,-10.\nNRIGHT,11,-15.\n"
        "*NODE PRINT,NSET=NALL\nRFL\n*EL PRINT,ELSET=EALL\nHFL\n"
        S138_C3D8_END;
    static const char *const film_text =
        S138_C3D8_BASE S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*FILM\n1,F4,-12.,10.\n"
        "*NODE PRINT,NSET=NALL\nRFL\n*EL PRINT,ELSET=EALL\nHFL\n"
        S138_C3D8_END;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    int status;
    int node;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_fixed.inp", fixed_text, &model, &spec,
                              &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[0]) < 1e-10 &&
                    fabs(result.temperatures[1] - 2.0) < 1e-10 &&
                    fabs(result.temperatures[2] - 2.0) < 1e-10,
                "两端固定温度应得到线性温度场 T=2x");
    SOLID_CHECK(s138_flux_matches(&result, &model, -100.0, 0.0, 0.0),
                "线性场热流应为 qx=-k*dT/dx=-100");
    SOLID_CHECK(fabs(result.heat_generation[0] + 25.0) < 1e-7 &&
                    fabs(result.heat_generation[1] - 25.0) < 1e-7,
                "两端固定时节点热生成左侧 -25、右侧 +25");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_dflux.inp", dflux_text, &model, &spec,
                              &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    for (node = 0; node < 8; ++node) {
        double expected = model.nodes[node].xyz[0] < 0.5 ? 0.0 : -2.0;

        SOLID_CHECK(fabs(result.temperatures[node] - expected) < 1e-9,
                    "DFLUX -100 应得到右侧温度 -2");
    }
    SOLID_CHECK(s138_flux_matches(&result, &model, 100.0, 0.0, 0.0) &&
                    fabs(result.heat_generation[1] + 25.0) < 1e-7 &&
                    fabs(result.heat_generation[0] - 25.0) < 1e-7,
                "DFLUX 结果热流 qx=100 且节点热生成 ±25");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_surface.inp", surface_text, &model,
                              &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] + 2.0) < 1e-9 &&
                    s138_flux_matches(&result, &model, 100.0, 0.0, 0.0),
                "表面标签 S 的 DFLUX 应与单元面 S4 等价");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_cflux.inp", cflux_text, &model, &spec,
                              &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] + 2.0) < 1e-9 &&
                    fabs(result.temperatures[2] + 2.0) < 1e-9 &&
                    fabs(result.heat_generation[1] + 25.0) < 1e-7,
                "CFLUX 集合目标与多行累加应得到等效集中热流解");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_film.inp", film_text, &model, &spec,
                              &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] + 2.0) < 1e-9 &&
                    s138_flux_matches(&result, &model, 100.0, 0.0, 0.0),
                "FILM 对流边界 T_surf=h*T_sink/(k/L+h)=-2 且热流 qx=100");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查 C3D20R 官方模型解析解、HFL 输出格式与 C3D8R 全固定支持。 */
void test_stage138_c3d20r_output_and_reduced(void)
{
    static const char *const official_text =
        S138_OFFICIAL_MESH
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*PHYSICAL CONSTANTS,ABSOLUTE ZERO=-273.15,STEFAN BOLTZMANN=5.669E-8\n"
        "*STEP,INC=100\n*HEAT TRANSFER,STEADY STATE\n1.,1.\n"
        "*BOUNDARY\nFIX,11,11,0.\n*DFLUX\n1,S1,-100.\n"
        "*NODE PRINT,NSET=NALL\nNT,RFL\n*EL PRINT,ELSET=EALL\nHFL\n"
        "*END STEP\n";
    static const char *const reduced_text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n2,3,6,7\n"
        "*MATERIAL,NAME=MAT\n*CONDUCTIVITY\n50.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\nNRIGHT,11,11,2.\n"
        "*EL PRINT,ELSET=EALL\nHFL\n" S138_C3D8_END;
    static const char *const singular_text =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*NSET,NSET=NLEFT\n1,4,5,8\n"
        "*MATERIAL,NAME=MAT\n*CONDUCTIVITY\n50.,0.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=MAT\n"
        S138_C3D8_STEP
        "*BOUNDARY\nNLEFT,11,11,0.\n*DFLUX\n1,S4,-100.\n"
        "*NODE PRINT,NSET=NALL\nNT\n" S138_C3D8_END;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    char base[1024];
    char dat_path[1050];
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_official.inp", official_text, &model,
                              &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[0] + 2.0) < 1e-9 &&
                    fabs(result.temperatures[8] + 2.0) < 1e-9 &&
                    fabs(result.temperatures[12] + 1.0) < 1e-9 &&
                    fabs(result.temperatures[4]) < 1e-9,
                "C3D20R 单单元应得到 T=-2x 解析温度场");
    SOLID_CHECK(result.element_ip_count[0] == 8 &&
                    s138_flux_matches(&result, &model, 100.0, 0.0, 0.0),
                "C3D20R 8 个积分点热流应为 qx=100");
    SOLID_CHECK(fabs(result.heat_generation[0] - 25.0 / 3.0) < 1e-6 &&
                    fabs(result.heat_generation[8] + 100.0 / 3.0) < 1e-5 &&
                    fabs(result.heat_generation[4] + 25.0 / 3.0) < 1e-6 &&
                    fabs(result.heat_generation[16] - 100.0 / 3.0) < 1e-5 &&
                    fabs(result.heat_generation[12]) < 1e-8,
                "C3D20R 节点热生成应与官方参考节点值一致");
    SOLID_REQUIRE(snprintf(base, sizeof(base), "%s/stage138_heatout",
                           g_solid_workdir) < (int)sizeof(base) &&
                      base[0] != '\0',
                  "构造热输出路径失败");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    status = ccx_output_write_heat_results(&model, &spec, &result, base,
                                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s138_count_text(
                    dat_path,
                    "temperatures for set NALL and time  0.1000000E+01") == 1 &&
                    s138_count_text(
                        dat_path,
                        "heat generation for set NALL and time"
                        "  0.1000000E+01") == 1 &&
                    s138_count_text(
                        dat_path,
                        "heat flux (elem, integ.pnt.,qx,qy,qz) for setEALL "
                        "and time  0.1000000E+01") == 1,
                "热 DAT 三块标题与官方参考空格/时间格式一致");
    SOLID_CHECK(s138_count_text(dat_path, "         1   1  1.000000E+02") >= 1,
                "HFL 块应按单元/积分点格式写出 qx=100");
    SOLID_CHECK(s138_count_text(dat_path, "        20  3.333333E+01") == 1,
                "RFL 块应写出节点 20 热生成 3.333333E+01");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s138_parse_solve("stage138_reduced.inp", reduced_text, &model,
                              &spec, &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(result.temperatures[1] - 2.0) < 1e-10 &&
                    s138_flux_matches(&result, &model, -100.0, 0.0, 0.0),
                "C3D8R 全固定时单点积分应得到线性场热流");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = parse_solid_case("stage138_singular.inp", singular_text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_analyze_heat(&model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK &&
                    (strstr(error.message, "奇异") != NULL ||
                     strstr(error.message, "无解") != NULL),
                "未连接自由节点导致奇异应明确报告奇异或无解");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
