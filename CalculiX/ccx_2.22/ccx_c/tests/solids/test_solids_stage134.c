#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段134 两步线性静力求解、*CHANGE SOLID SECTION 材料切换与两步输出测试。
 */
#define S134_S_MESH                                                           \
    "*NODE,NSET=NALL\n"                                                       \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                                   \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                   \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"                      \
    "*NSET,NSET=NLEFT\n1,4,5,8\n*NSET,NSET=NRIGHT\n2,3,6,7\n"
#define S134_S_MATERIALS                                                      \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.\n"                                \
    "*MATERIAL,NAME=M2\n*ELASTIC\n500.,0.\n"                                 \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"

/*
 * 在测试工作目录中构造输出基础路径。
 * name：文件名主体；base：输出缓冲区；size：缓冲区大小。
 * 返回值：成功返回 1，截断失败返回 0。
 */
static int s134_output_base(const char *name, char *base, size_t size)
{
    int length = snprintf(base, size, "%s/%s", g_solid_workdir, name);

    return (length >= 0 && (size_t)length < size) ? 1 : 0;
}

/*
 * 统计文本文件中指定子串出现的次数。
 * path：文件路径；needle：目标子串。
 * 返回值：出现次数；文件无法打开返回 -1。
 */
static int s134_count_text(const char *path, const char *needle)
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

/*
 * 解析并执行两步线性静力求解。
 * name：测试输入文件名；text：输入文本；model、spec：输出解析对象；
 * first、second：输出两步结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int s134_run_two_step(const char *name, const char *text,
                             CcxModel *model, CcxAnalysisSpec *spec,
                             CcxStaticResult *first, CcxStaticResult *second,
                             CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(first);
    ccx_static_result_init(second);
    status = parse_solid_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_static_two_step(model, spec, first, second, error);
}

/* 检查 *CHANGE SOLID SECTION 使第二静力步改用新材料且第一步结果保留。 */
void test_stage134_solid_section_change_solve(void)
{
    static const char *const text =
        S134_S_MESH S134_S_MATERIALS
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n*END STEP\n"
        "*STEP\n*STATIC\n"
        "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;

    status = s134_run_two_step("stage134_change_solve.inp", text, &model,
                               &spec, &first, &second, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(spec.static_two_step == 1 &&
                    spec.solid_section_change_count == 1,
                "两步静力应解析出材料修改请求");
    SOLID_CHECK(first.displacements != NULL &&
                    second.displacements != NULL &&
                    first.displacements != second.displacements,
                "两步结果应拥有独立位移数组");
    SOLID_CHECK(fabs(first.displacements[1 * 3] - 0.1) < 1.0e-9,
                "第一步应使用原始材料 E1=1000 得到 u=0.1");
    SOLID_CHECK(fabs(second.displacements[1 * 3] - 0.2) < 1.0e-9,
                "第二步应使用新材料 E2=500 并按持久载荷得到 u=0.2");
    SOLID_CHECK(fabs(first.displacements[1 * 3] - 0.1) < 1.0e-9,
                "第一步结果不应被第二静力步覆盖");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查第一静力步载荷在第二步持续存在并与新增集中载荷叠加。 */
void test_stage134_load_persistence_and_addition(void)
{
    static const char *const text =
        S134_S_MESH S134_S_MATERIALS
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n*END STEP\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,-12.5\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;

    status = s134_run_two_step("stage134_load_add.inp", text, &model, &spec,
                               &first, &second, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(model.load_count == 8,
                "第二静力步模型应含第一步恢复载荷与新增载荷共 8 条");
    SOLID_CHECK(fabs(first.displacements[1 * 3] - 0.1) < 1.0e-9,
                "第一步载荷 100 应得到 u=0.1");
    SOLID_CHECK(fabs(second.displacements[1 * 3] - 0.05) < 1.0e-9,
                "第二步新增 -50 与持久 100 叠加应得到 u=0.05");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查第二步 *BOUNDARY,OP=NEW 清除原约束并替换为固定另一侧面。 */
void test_stage134_boundary_op_new_solve(void)
{
    static const char *const text =
        S134_S_MESH S134_S_MATERIALS
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n*END STEP\n"
        "*STEP\n*STATIC\n*BOUNDARY,OP=NEW\nNRIGHT,1,3\n"
        "*CLOAD\nNLEFT,1,-25.\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    int status;

    status = s134_run_two_step("stage134_boundary_new.inp", text, &model,
                               &spec, &first, &second, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(first.displacements[1 * 3] - 0.1) < 1.0e-9,
                "第一步左端固定时应得到 u=0.1");
    SOLID_CHECK(fabs(second.displacements[0] - (-0.1)) < 1.0e-9 &&
                    fabs(second.displacements[1 * 3]) < 1.0e-9,
                "第二步 OP=NEW 释放左端并固定右端后左端位移应为 -0.1");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查两步 DAT/FRD/STA 输出步号、时间、单次网格与独立输出请求。 */
void test_stage134_two_step_output(void)
{
    static const char *const text =
        S134_S_MESH S134_S_MATERIALS
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,-12.5\n"
        "*NODE PRINT,NSET=NALL\nRF\n*NODE FILE\nU\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    char sta_path[1100];
    int status;

    status = s134_run_two_step("stage134_output.inp", text, &model, &spec,
                               &first, &second, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_REQUIRE(s134_output_base("stage134_out", base, sizeof(base)),
                  "构造输出路径失败");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    snprintf(sta_path, sizeof(sta_path), "%s.sta", base);
    status = ccx_output_write_two_static_results(&model, &spec, &first,
                                                  &second, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s134_count_text(dat_path, "S T E P       1") == 1 &&
                    s134_count_text(dat_path, "S T E P       2") == 1,
                "DAT 应各写一次第一、第二步标题");
    SOLID_CHECK(s134_count_text(dat_path, "time  1.0000000E+00") == 2 &&
                    s134_count_text(dat_path, "time  2.0000000E+00") == 1,
                "DAT 第一步块时间为 1、第二步块时间为 2");
    SOLID_CHECK(s134_count_text(dat_path, "displacements (") == 1 &&
                    s134_count_text(dat_path, "stresses (") == 1 &&
                    s134_count_text(dat_path, "forces (") == 1,
                "DAT 两步打印请求应分别写出位移、应力和反力块");
    SOLID_CHECK(s134_count_text(frd_path, "    2C") == 1 &&
                    s134_count_text(frd_path, "    1PSTEP") == 2,
                "FRD 网格只写一次并写出两个步长头");
    SOLID_CHECK(s134_count_text(frd_path,
                                "  100CL  101 1.000000000") == 1 &&
                    s134_count_text(frd_path,
                                    "  100CL  102 2.000000000") == 1,
                "FRD 两步步长头应使用步号 1/2 与时间 1/2");
    SOLID_CHECK(s134_count_text(frd_path, " -4  DISP") == 2 &&
                    s134_count_text(frd_path, " -4  STRESS") == 1,
                "FRD 应按两步各自文件请求写 DISP 与 STRESS 块");
    SOLID_CHECK(s134_count_text(sta_path,
                                "     1          1     1     1") == 1 &&
                    s134_count_text(sta_path,
                                    "     2          1     1     1") == 1,
                "STA 应写出两步增量记录");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 检查两步求解阶段对空集合和不存在材料的修改请求拒绝。 */
void test_stage134_solver_change_errors(void)
{
    static const char *const text =
        S134_S_MESH S134_S_MATERIALS
        "*BOUNDARY\nNLEFT,1,3\n"
        "*STEP\n*STATIC\n*CLOAD\nNRIGHT,1,25.\n*END STEP\n"
        "*STEP\n*STATIC\n"
        "*CHANGE SOLID SECTION,ELSET=EALL,MATERIAL=M2\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult first;
    CcxStaticResult second;
    CcxError error;
    ccx_int set_index;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = parse_solid_case("stage134_solver_empty.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    status = ccx_model_add_element_set(&model, "EMPTY", &set_index, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(spec.solid_section_changes[0].elset,
             sizeof(spec.solid_section_changes[0].elset), "EMPTY");
    status = ccx_analyze_static_two_step(&model, &spec, &first, &second,
                                         &error);
    SOLID_CHECK(status != CCX_OK && strstr(error.message, "为空") != NULL,
                "两步求解应拒绝空单元集合的材料修改");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&first);
    ccx_static_result_init(&second);
    status = parse_solid_case("stage134_solver_material.inp", text, &model,
                              &spec, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(spec.solid_section_changes[0].material,
             sizeof(spec.solid_section_changes[0].material), "NOPE");
    status = ccx_analyze_static_two_step(&model, &spec, &first, &second,
                                         &error);
    SOLID_CHECK(status != CCX_OK &&
                    strstr(error.message, "不存在的材料") != NULL,
                "两步求解应拒绝不存在的目标材料");
    ccx_static_result_free(&second);
    ccx_static_result_free(&first);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}
