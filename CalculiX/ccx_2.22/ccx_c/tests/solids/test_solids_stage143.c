#include "test_solids_common.h"
#include "output.h"
/* 阶段143 瞬态热传导数值测试：一致热容、隐式积分、RAMP、轴对称与错误边界。 */
#define S143_CUBE "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n" "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
#define S143_CUBE9 "*NODE,NSET=NALL2\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,3.,3.,3.\n" "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
#define S143_CAX "*NODE,NSET=NALL\n1,1.,0.\n2,2.,0.\n3,2.,1.\n4,1.,1.\n" "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
#define S143_MAT3 "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n1.\n" "*SPECIFIC HEAT\n6.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_MAT_FILM "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n2.\n" "*SPECIFIC HEAT\n3.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_NOCP_MAT "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n1.\n" "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_NORHO_MAT "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*SPECIFIC HEAT\n6.\n" "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
#define S143_INIT0 "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
#define S143_STEP05 "*STEP\n*HEAT TRANSFER\n.5,1.,.5,.5\n" "*BOUNDARY\n1,11,11,0.\n*END STEP\n"
/* 统计文本文件中子串出现次数，文件不存在返回 -1。 */
static int s143_count_text(const char *path, const char *needle)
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
/* 解析并求解瞬态热传导输入，返回状态。 */
static int s143_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxHeatResult *result,
                      CcxError *error)
{
    int status = parse_solid_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_heat(model, spec, result, error);
    }
    return status;
}
/* 断言热传导输入在解析或求解阶段失败且错误信息包含指定子串。 */
static void s143_expect_failure(const char *name, const char *text,
                                const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s143_solve(name, text, &model, &spec, &result, &error);
    SOLID_CHECK(status != CCX_OK, "错误瞬态热输入应被拒绝");
    if (status != CCX_OK) {
        if (strstr(error.message, needle) == NULL) {
            fprintf(stderr, "  %s 错误信息不符：%s\n", name, error.message);
        }
        SOLID_CHECK(strstr(error.message, needle) != NULL,
                    "错误信息应指出预期问题");
    }
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 单自由节点一致热容：C22=ρcp/27=2/9、K22=k/3=1，每步衰减 4/13。 */
void test_stage143_transient_consistent_capacity(void)
{
    static const char *const text =
        S143_CUBE "*NSET,NSET=FIX\n1,3,4,5,6,7,8\n" S143_MAT3
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\n2,100.\n"
        "*STEP,AMPLITUDE=STEP\n*HEAT TRANSFER\n.5,1.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,0.\n*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    double first = 100.0 * 4.0 / 13.0;
    double second = first * 4.0 / 13.0;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s143_solve("stage143_capacity.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.transient == 1 && result.increment_count == 2 &&
                    fabs(result.increment_times[0] - 0.5) < 1e-12 &&
                    fabs(result.increment_times[1] - 1.0) < 1e-12,
                "固定步长 0.5/周期 1 应产生 2 个增量时间 0.5、1.0");
    SOLID_CHECK(fabs(result.increment_temperatures[1] - first) < 1e-9 &&
                    fabs(result.increment_temperatures[9] - second) < 1e-9 &&
                    fabs(result.temperatures[1] - second) < 1e-9,
                "一致热容矩阵单自由节点应逐步衰减 4/13");
    SOLID_CHECK(fabs(result.increment_temperatures[0]) < 1e-12 &&
                    fabs(result.increment_temperatures[8]) < 1e-12 &&
                    result.max_free_residual < 1e-9,
                "固定节点应保持 0 且自由方程残差接近零");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 六面薄膜均匀隐式衰减与 *CFLUX,RAMP 均匀升温解析。 */
void test_stage143_transient_film_and_ramp(void)
{
    static const char *const film_text =
        S143_CUBE S143_MAT_FILM
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,20.\n"
        "*STEP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*FILM\n1,F1,10.,4.\n1,F2,10.,4.\n1,F3,10.,4.\n"
        "1,F4,10.,4.\n1,F5,10.,4.\n1,F6,10.,4.\n"
        "*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    static const char *const ramp_text =
        S143_CUBE S143_MAT_FILM S143_INIT0
        "*STEP,AMPLITUDE=RAMP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*CFLUX\nNALL,0,1.\n*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    double t = 20.0;
    double expected_film[4];
    double expected_ramp[4] = {1.0 / 6.0, 0.5, 1.0, 5.0 / 3.0};
    int i;
    int status;
    for (i = 0; i < 4; ++i) {
        t = (12.0 * t + 240.0) / 36.0;
        expected_film[i] = t;
    }
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s143_solve("stage143_film_uniform.inp", film_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.increment_count == 4,
                "六面薄膜固定步长算例应有 4 个增量");
    for (i = 0; i < 4; ++i) {
        SOLID_CHECK(fabs(result.increment_temperatures[i * 8] -
                         expected_film[i]) < 1e-9,
                    "六面薄膜均匀温度应按 backward Euler 解析衰减");
    }
    SOLID_CHECK(fabs(result.increment_temperatures[3 * 8 + 7] -
                     expected_film[3]) < 1e-9,
                "六面薄膜末增量全部节点温度应一致");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s143_solve("stage143_ramp_cflux.inp", ramp_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.increment_count == 4 &&
                    fabs(result.increment_times[3] - 2.0) < 1e-12,
                "RAMP 集中热流算例应有 4 个增量且末时间 2.0");
    for (i = 0; i < 4; ++i) {
        SOLID_CHECK(fabs(result.increment_temperatures[i * 8] -
                         expected_ramp[i]) < 1e-9,
                    "RAMP 集中热流应按 reltime 线性加载并显式积分");
    }
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 轴对称 CAX4 单自由节点瞬态衰减 20/53（C22=5π/3、K22=11π/2）与稳态回归。 */
void test_stage143_transient_cax(void)
{
    static const char *const cax_text =
        S143_CAX "*NSET,NSET=FIX\n2,3,4\n"
        "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n2.\n"
        "*SPECIFIC HEAT\n3.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.01\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\n1,100.\n"
        "*STEP\n*HEAT TRANSFER\n.5,1.,.5,.5\n"
        "*BOUNDARY\nFIX,11,11,0.\n*NODE PRINT,NSET=NALL\nNT\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxHeatResult result;
    CcxError error;
    double first = 100.0 * 20.0 / 53.0;
    double second = first * 20.0 / 53.0;
    int i;
    int status;
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_heat_result_init(&result);
    status = s143_solve("stage143_cax4.inp", cax_text, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.increment_count == 2 &&
                    fabs(result.increment_times[1] - 1.0) < 1e-12 &&
                    fabs(result.increment_temperatures[0] - first) < 1e-9 &&
                    fabs(result.increment_temperatures[4] - second) < 1e-9,
                "CAX4 单自由节点应按 2*pi*r 热容/导热逐步衰减 20/53");
    for (i = 1; i < 4; ++i) {
        SOLID_CHECK(fabs(result.increment_temperatures[4 + i]) < 1e-12,
                    "CAX4 固定节点温度应保持 0");
    }
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 瞬态多增量 DAT 输出、FREQUENCY=2 输出频率与温度/时间格式。 */
void test_stage143_transient_output(void)
{
    static const char *const text =
        S143_CUBE S143_MAT_FILM S143_INIT0
        "*STEP,AMPLITUDE=RAMP\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*CFLUX\nNALL,0,1.\n"
        "*NODE PRINT,NSET=NALL,FREQUENCY=2\nNT\n"
        "*EL PRINT,ELSET=EALL,FREQUENCY=2\nHFL\n*END STEP\n";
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
    status = s143_solve("stage143_output.inp", text, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(snprintf(base, sizeof(base), "%s/stage143_transient_out",
                           g_solid_workdir) < (int)sizeof(base) &&
                      base[0] != '\0',
                  "构造瞬态热输出路径失败");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    status = ccx_output_write_heat_results(&model, &spec, &result, base,
                                           &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s143_count_text(dat_path, "INCREMENT") == 2 &&
                    s143_count_text(dat_path, "S T E P") == 1,
                "FREQUENCY=2 应仅输出第 2、4 增量的单个 STEP 块");
    SOLID_CHECK(s143_count_text(dat_path,
                                "temperatures for set NALL and time"
                                "  0.1000000E+01") == 1 &&
                    s143_count_text(dat_path,
                                    "temperatures for set NALL and time"
                                    "  0.2000000E+01") == 1,
                "瞬态 DAT 应写出第 2、4 增量的时间标题");
    SOLID_CHECK(s143_count_text(dat_path, " 5.000000E-01") == 8 &&
                    s143_count_text(dat_path, " 1.666667E+00") == 8,
                "瞬态 DAT 应写出各输出增量的节点温度历史");
    SOLID_CHECK(s143_count_text(dat_path, "heat flux") == 2,
                "EL PRINT HFL 应按每个输出增量写块");
    ccx_heat_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
/* 瞬态热传导错误边界：缺属性/初温、奇异、二维载荷与步长/增量上限错误。 */
void test_stage143_transient_errors(void)
{
    static const char *const no_cp =
        S143_CUBE S143_NOCP_MAT S143_INIT0 S143_STEP05;
    static const char *const no_rho =
        S143_CUBE S143_NORHO_MAT S143_INIT0 S143_STEP05;
    static const char *const no_init = S143_CUBE S143_MAT3 S143_STEP05;
    static const char *const singular =
        S143_CUBE9 "*MATERIAL,NAME=EL\n*CONDUCTIVITY\n3.\n*DENSITY\n1.\n"
        "*SPECIFIC HEAT\n6.\n*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL2,0.\n"
        "*STEP\n*HEAT TRANSFER\n.5,1.\n*BOUNDARY\n1,11,11,0.\n*END STEP\n";
    static const char *const small_dt =
        S143_CUBE S143_MAT3 S143_INIT0
        "*STEP\n*HEAT TRANSFER\n.5,2.,1.,1.\n"
        "*BOUNDARY\n1,11,11,0.\n*END STEP\n";
    static const char *const few_inc =
        S143_CUBE S143_MAT3 S143_INIT0
        "*STEP,INC=1\n*HEAT TRANSFER\n.5,2.,.5,.5\n"
        "*BOUNDARY\n1,11,11,0.\n*END STEP\n";
    s143_expect_failure("stage143_nocp.inp", no_cp, "SPECIFIC HEAT");
    s143_expect_failure("stage143_norho.inp", no_rho, "DENSITY");
    s143_expect_failure("stage143_noinit.inp", no_init, "初始温度");
    s143_expect_failure("stage143_singular.inp", singular, "奇异");
    s143_expect_failure("stage143_smalldt.inp", small_dt, "最小增量");
    s143_expect_failure("stage143_fewinc.inp", few_inc, "最大增量数");
}
