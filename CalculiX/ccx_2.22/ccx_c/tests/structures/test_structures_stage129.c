#include "test_structures_common.h"
#include "output.h"

/*
 * 阶段129：梁 *EL FILE,SECTION FORCES 截面力计算与 FRD 输出测试。
 */

/*
 * 读取 FRD STRESS 块中指定节点的指定分量。
 * path：FRD 文件路径；node_id：节点号；component：从 0 开始的 FRD 分量号；
 * value：输出数值。返回值：找到返回 1，否则返回 0。
 */
static int stage129_frd_stress_value(const char *path, int node_id,
                                     int component, double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_stress = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];

            in_stress = (sscanf(line + 3, "%31s", name) == 1 &&
                         strcmp(name, "STRESS") == 0);
            continue;
        }
        if (in_stress && strncmp(line, " -3", 3) == 0) {
            in_stress = 0;
            continue;
        }
        if (in_stress && strncmp(line, " -1", 3) == 0 &&
            (long)strtol(line + 3, NULL, 10) == (long)node_id) {
            char field[16];

            memcpy(field, line + 13 + 12 * component, 12);
            field[12] = '\0';
            *value = strtod(field, NULL);
            found = 1;
        }
    }
    fclose(file);
    return found;
}

/*
 * 检查文本文件是否包含指定子串。
 * path：文件路径；needle：待查找文本。返回值：包含返回 1，否则返回 0。
 */
static int stage129_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strstr(line, needle) != NULL) {
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/*
 * 检查节点截面向量六个分量是否与期望值一致。
 * result：静力结果；node：节点索引；expected：旧内部顺序期望值；
 * message：失败说明。返回值：通过返回 1，否则返回 0。
 */
static int stage129_check_section_node(const CcxStaticResult *result,
                                       ccx_int node,
                                       const double expected[6],
                                       const char *message)
{
    int component;

    for (component = 0; component < 6; ++component) {
        double actual = result->nodal_section_forces[node * 6 + component];

        if (fabs(actual - expected[component]) > 1.0e-8) {
            fprintf(stderr, "FAIL %s：节点 %" PRId64 " 分量 %d 实际 %.9g "
                            "期望 %.9g\n", message, node, component, actual,
                    expected[component]);
            return 0;
        }
    }
    return 1;
}

/*
 * 检查 B31/B32 单单元悬臂组合载荷下的节点截面力、反力平衡和 FRD 块。
 * 无参数、无返回值；检查结果计入 structures 测试计数。
 */
static void test_section_forces_b31_b32_combined(void)
{
    static const char *const b31_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.2,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n2,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "1,1,10.\n1,2,3.\n1,3,-5.\n1,4,7.\n1,5,11.\n1,6,13.\n"
        "*EL FILE,SECTION FORCES\nS,E,NOE\n*END STEP\n";
    static const char *const b32_input =
        "*NODE,NSET=NALL\n1,0,0,0\n2,0.5,0,0\n3,1,0,0\n"
        "*ELEMENT,TYPE=B32,ELSET=EALL\n1,1,2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.2,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n3,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "1,1,10.\n1,2,3.\n1,3,-5.\n1,4,7.\n1,5,11.\n1,6,13.\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    const double free_expected[6] = {-3.0, 5.0, -10.0, -7.0, -13.0, -11.0};
    const double fixed_expected[6] = {-3.0, 5.0, -10.0, -7.0, -10.0, -6.0};
    const double middle_expected[6] = {-3.0, 5.0, -10.0, -7.0, -11.5, -8.5};
    const double frd_free[6] = {-3.0, 5.0, -10.0, -7.0, -11.0, -13.0};
    const double frd_middle[6] = {-3.0, 5.0, -10.0, -7.0, -8.5, -11.5};
    const double frd_fixed[6] = {-3.0, 5.0, -10.0, -7.0, -6.0, -10.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char path[1100];
    int status;
    int c;

    status = run_structure_case("stage129_b31_combined.inp", b31_input,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, free_expected,
                                      "B31 自由端截面力"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, fixed_expected,
                                      "B31 固定端截面力"), "梁截面力检查");
    STRUCT_CHECK(fabs(result.reactions[1 * 3 + 0] + 10.0) < 1.0e-8 &&
              fabs(result.reactions[1 * 3 + 1] + 3.0) < 1.0e-8 &&
              fabs(result.reactions[1 * 3 + 2] - 5.0) < 1.0e-8 &&
              fabs(result.reaction_moments[1 * 3 + 0] + 7.0) < 1.0e-8 &&
              fabs(result.reaction_moments[1 * 3 + 1] + 6.0) < 1.0e-8 &&
              fabs(result.reaction_moments[1 * 3 + 2] + 10.0) < 1.0e-8,
          "B31 固定端反力应与组合载荷平衡");
    snprintf(base, sizeof(base), "%s/stage129_b31", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    STRUCT_CHECK(stage129_file_contains(path, " -4  STRESS      6    1") &&
              stage129_file_contains(path, " -4  TOSTRAIN    6    1"),
          "B31 SECTION FORCES 与 E 应分别写出 STRESS 和 TOSTRAIN 块");
    for (c = 0; c < 6; ++c) {
        double value = 0.0;

        STRUCT_CHECK(stage129_frd_stress_value(path, 1, c, &value) &&
                  fabs(value - frd_free[c]) < 1.0e-5,
              "B31 FRD STRESS 分量顺序/数值应为截面力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("stage129_b32_combined.inp", b32_input,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, free_expected,
                                      "B32 首端截面力"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, middle_expected,
                                      "B32 中间节点截面力取两端平均"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 2, fixed_expected,
                                      "B32 末端截面力"), "梁截面力检查");
    snprintf(base, sizeof(base), "%s/stage129_b32", g_struct_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    for (c = 0; c < 6; ++c) {
        double free_value = 0.0;
        double middle_value = 0.0;
        double fixed_value = 0.0;

        STRUCT_CHECK(stage129_frd_stress_value(path, 1, c, &free_value) &&
                  stage129_frd_stress_value(path, 2, c, &middle_value) &&
                  stage129_frd_stress_value(path, 3, c, &fixed_value) &&
                  fabs(free_value - frd_free[c]) < 1.0e-5 &&
                  fabs(middle_value - frd_middle[c]) < 1.0e-5 &&
                  fabs(fixed_value - frd_fixed[c]) < 1.0e-5,
              "B32 FRD STRESS 节点顺序、中间节点平均值与分量映射");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 B31R/B32R 与 CIRC/PIPE/BOX 截面的纯剪截面力。
 * 无参数、无返回值；检查结果计入 structures 测试计数。
 */
static void test_section_forces_types_and_sections(void)
{
    static const struct {
        const char *type;
        int nodes;
        const char *section_name;
        const char *section_line;
        const char *section_dir;
    } cases[] = {
        {"B31R", 2, "CIRC", "0.2,0.1", "0.,1.,0."},
        {"B31R", 2, "BOX", "0.2,0.1,0.01,0.01,0.01,0.01", "0.,1.,0."},
        {"B32R", 3, "PIPE", "0.11,0.01", "0.,1.,0."},
        {"B32", 3, "BOX", "0.2,0.1,0.01,0.01,0.01,0.01", "0.,1.,0."}
    };
    size_t index;

    for (index = 0; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        char input[2048];
        char name[64];
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        int status;
        int b32 = (cases[index].nodes == 3);
        ccx_int fixed_node = (ccx_int)cases[index].nodes;
        const double force = 2.0;
        const double length = 2.0;
        double free_expected[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double fixed_expected[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
        double middle_expected[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        free_expected[0] = -force;
        fixed_expected[0] = -force;
        fixed_expected[4] = force * length;
        middle_expected[0] = -force;
        middle_expected[4] = 0.5 * force * length;
        if (b32) {
            snprintf(input, sizeof(input),
                     "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
                     "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3\n"
                     "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                     "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=%s\n"
                     "%s\n%s\n*BOUNDARY\n3,1,6\n"
                     "*STEP\n*STATIC\n*CLOAD\n1,2,2.\n"
                     "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n",
                     cases[index].type, cases[index].section_name,
                     cases[index].section_line, cases[index].section_dir);
        } else {
            snprintf(input, sizeof(input),
                     "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
                     "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2\n"
                     "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
                     "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=%s\n"
                     "%s\n%s\n*BOUNDARY\n2,1,6\n"
                     "*STEP\n*STATIC\n*CLOAD\n1,2,2.\n"
                     "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n",
                     cases[index].type, cases[index].section_name,
                     cases[index].section_line, cases[index].section_dir);
        }
        snprintf(name, sizeof(name), "stage129_type_%zu.inp", index);
        status = run_structure_case(name, input, &model, &spec, &result,
                                    &error);
        STRUCT_REQUIRE(status == CCX_OK, error.message);
        STRUCT_CHECK(stage129_check_section_node(&result, 0, free_expected,
                                          "梁截面力自由端纯剪"), "梁截面力检查");
        STRUCT_CHECK(stage129_check_section_node(&result, fixed_node - 1,
                                          fixed_expected,
                                          "梁截面力固定端纯剪与弯矩"), "梁截面力检查");
        if (b32) {
            STRUCT_CHECK(stage129_check_section_node(&result, 1, middle_expected,
                                              "梁截面力中间节点平均"), "梁截面力检查");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查温度、重力、截面偏移下的梁截面力。
 * 无参数、无返回值；检查结果计入 structures 测试计数。
 */
static void test_section_forces_thermal_gravity_offset(void)
{
    static const char *const constrained_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n2,1,1\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    static const char *const free_thermal =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n"
        "*BOUNDARY\n1,1,6\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    static const char *const offset_axial =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT,OFFSET1=0.5\n"
        "0.2,0.1\n0.,1.,0.\n"
        "*BOUNDARY\n2,1,6\n"
        "*STEP\n*STATIC\n*CLOAD\n1,1,10.\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    static const char *const gravity_beam =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=B31,ELSET=EALL\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*BEAM SECTION,ELSET=EALL,MATERIAL=M,SECTION=RECT\n"
        "0.1,0.05\n0.,1.,0.\n"
        "*BOUNDARY\n2,1,6\n"
        "*STEP\n*STATIC\n*DLOAD\nEALL,GRAV,10.,0.,-1.,0.\n"
        "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    const double thermal_expected[6] = {0.0, 0.0, -0.005, 0.0, 0.0, 0.0};
    const double zero_expected[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double offset_expected[6] = {0.0, 0.0, -10.0, 0.0, 1.0, 0.0};
    const double gravity_free[6] = {0.05, 0.0, 0.0, 0.0, 0.0, 0.0};
    const double gravity_fixed[6] = {0.05, 0.0, 0.0, 0.0, -0.05, 0.0};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_structure_case("stage129_thermal_fixed.inp",
                                constrained_thermal, &model, &spec, &result,
                                &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, thermal_expected,
                                      "约束热膨胀首端轴力"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, thermal_expected,
                                      "约束热膨胀末端轴力"), "梁截面力检查");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("stage129_thermal_free.inp", free_thermal,
                                &model, &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, zero_expected,
                                      "自由热膨胀首端截面力应为零"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, zero_expected,
                                      "自由热膨胀末端截面力应为零"), "梁截面力检查");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("stage129_offset.inp", offset_axial, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, offset_expected,
                                      "截面偏移首端轴力与偏心弯矩"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, offset_expected,
                                      "截面偏移末端轴力与偏心弯矩"), "梁截面力检查");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_structure_case("stage129_gravity.inp", gravity_beam, &model,
                                &spec, &result, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    STRUCT_CHECK(stage129_check_section_node(&result, 0, gravity_free,
                                      "重力载荷首端截面剪力"), "梁截面力检查");
    STRUCT_CHECK(stage129_check_section_node(&result, 1, gravity_fixed,
                                      "重力载荷末端截面剪力"), "梁截面力检查");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 运行阶段129梁截面力测试。 */
void test_stage129_section_forces_structures(void)
{
    test_section_forces_b31_b32_combined();
    test_section_forces_types_and_sections();
    test_section_forces_thermal_gravity_offset();
}
