#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段142 桁架扩展数值测试：T2D2 二维桁架与 T3D3 三节点二次桁架
 * 的线性静力解析、NLGEOM、GRAV 体力、SECTION FORCES 输出及拒绝边界。
 */

#define S142_MAT "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
#define S142_MAT_D "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.\n"
#define S142_N2 "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n"
#define S142_N3 "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,2,0,0\n"
#define S142_E2 "*ELEMENT,TYPE=T2D2,ELSET=ET\n1,1,2\n"
#define S142_E3 "*ELEMENT,TYPE=T3D3,ELSET=ET\n1,1,2,3\n"
#define S142_SEC2 "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n"
#define S142_SEC3 "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n"

/* 检查文件是否包含指定文本子串。 */
static int s142_file_contains(const char *path, const char *needle)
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

/* 读取 FRD 指定结果块中某节点某分量的数值。 */
static int s142_read_frd_component(const char *path, const char *block,
                                   long node_id, int component, double *value)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;

    if (file == NULL) {
        return 0;
    }
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];

            in_block = sscanf(line + 3, "%31s", name) == 1 &&
                       strcmp(name, block) == 0;
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long id = strtol(line + 3, NULL, 10);
            char field[16];

            if (id != node_id) {
                continue;
            }
            memcpy(field, line + 13 + 12 * component, 12);
            field[12] = '\0';
            *value = strtod(field, NULL);
            found = 1;
            break;
        }
    }
    fclose(file);
    return found;
}

/* 解析并运行输入；期望失败且错误信息包含指定关键字。 */
static void s142_expect_failure(const char *name, const char *text,
                                const char *needle)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_solid_case(name, text, &model, &spec, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model, &spec, &result, &error);
    }
    SOLID_CHECK(status != CCX_OK, "错误或不支持的桁架输入应被拒绝");
    if (status != CCX_OK) {
        SOLID_CHECK(strstr(error.message, needle) != NULL, "错误信息未指出预期问题");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* 初始化、解析并运行静力输入。 */
static int s142_solve(const char *name, const char *text, CcxModel *model,
                      CcxAnalysisSpec *spec, CcxStaticResult *result,
                      CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_solid_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/* T2D2 单杆轴向、斜杆方向、CPE4 混合与 FRD/DAT 输出。 */
void test_stage142_t2d2_analytic(void)
{
    static const char *const axial = S142_N2 S142_E2 S142_MAT S142_SEC2 "0.5\n" "*BOUNDARY\n1,1,2\n2,2,2\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n" "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=ET\nS\n" "*NODE FILE,OUTPUT=2D\nU,RF\n*EL FILE\nS,NOE\n*END STEP\n";
    static const char *const angled = "*NODE,NSET=NALL\n1,0,0,0\n2,1,1,0\n" S142_E2 S142_MAT S142_SEC2 "1.0\n*BOUNDARY\n1,1,2\n2,2,2\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n" "*EL PRINT,ELSET=ET\nS\n*END STEP\n";
    static const char *const mixed = "*NODE,NSET=NALL\n1,0,0,0\n2,2,0,0\n3,2,1,0\n4,0,1,0\n" "*ELEMENT,TYPE=CPE4,ELSET=EP\n1,1,2,3,4\n" "*ELEMENT,TYPE=T2D2,ELSET=ET\n2,1,2\n" S142_MAT "*SOLID SECTION,ELSET=EP,MATERIAL=EL\n" S142_SEC2 "1.0\n" "*BOUNDARY\n1,1,2\n4,1,2\n2,2,2\n3,2,2\n2,1,1,0.01\n3,1,1,0.01\n" "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[512];
    char path[1024];
    double expected_mixed = 11.73076923076923;
    int status;

    status = s142_solve("stage142_t2d2_axial.inp", axial, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.free_dof_count == 1, "T2D2 单杆自由方程数应为 1");
    SOLID_CHECK(fabs(result.displacements[3] - 0.004) < 1.0e-12, "T2D2 轴向位移应为 FL/(EA)");
    SOLID_CHECK(fabs(result.element_axial_stress[0] - 2.0) < 1.0e-10, "T2D2 轴向应力错误");
    SOLID_CHECK(fabs(result.element_axial_force[0] - 1.0) < 1.0e-10, "T2D2 轴向力错误");
    SOLID_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-9 && fabs(result.reactions[3]) < 1.0e-9, "T2D2 反力应与外载平衡");
    SOLID_CHECK(result.element_ip_count[0] == 1 && fabs(result.element_stress[0] - 2.0) < 1.0e-10, "T2D2 结果点布局或应力张量错误");
    SOLID_CHECK(result.max_free_residual < 1.0e-9, "T2D2 自由残差过大");
    snprintf(base, sizeof(base), "%s/stage142_t2d2", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    SOLID_CHECK(s142_file_contains(path, "   11    0    1"), "T2D2 FRD 单元类型码应为 11");
    SOLID_CHECK(s142_file_contains(path, " -4  DISP") && s142_file_contains(path, " -4  STRESS"), "T2D2 FRD 缺少 DISP 或 STRESS 块");
    snprintf(path, sizeof(path), "%s.dat", base);
    SOLID_CHECK(s142_file_contains(path, "stresses"), "T2D2 DAT 缺少应力块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s142_solve("stage142_t2d2_angled.inp", angled, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.free_dof_count == 1, "T2D2 斜杆自由方程数应为 1");
    SOLID_CHECK(fabs(result.displacements[3] - 0.002828427124746) < 1.0e-12 && fabs(result.displacements[4]) < 1.0e-12, "T2D2 斜杆位移分量错误");
    SOLID_CHECK(fabs(result.element_axial_stress[0] - sqrt(2.0)) < 1.0e-9 && fabs(result.element_axial_force[0] - sqrt(2.0)) < 1.0e-9, "T2D2 斜杆应力/轴力错误");
    SOLID_CHECK(fabs(result.element_stress[0] - sqrt(2.0) / 2.0) < 1.0e-9 && fabs(result.element_stress[3] - sqrt(2.0) / 2.0) < 1.0e-9, "T2D2 斜杆应力张量方向错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s142_solve("stage142_t2d2_mixed.inp", mixed, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.free_dof_count == 0 && fabs(result.displacements[3] - 0.01) < 1.0e-12 && fabs(result.displacements[6] - 0.01) < 1.0e-12, "T2D2 与 CPE4 混合模型位移或自由度数错误");
    SOLID_CHECK(model.elements[1].type == CCX_ELEMENT_T2D2 && fabs(result.element_axial_stress[1] - 5.0) < 1.0e-9 && fabs(result.element_axial_force[1] - 5.0) < 1.0e-9, "混合模型中 T2D2 轴力/应力错误");
    SOLID_CHECK(fabs((result.reactions[3] + result.reactions[6]) - expected_mixed) < 1.0e-8 && fabs((result.reactions[0] + result.reactions[9]) + expected_mixed) < 1.0e-8, "混合模型 CPE4+T2D2 总体刚度错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* T2D2 错误与不支持路径。 */
void test_stage142_t2d2_errors(void)
{
    static const char *const z_text = "*NODE,NSET=NALL\n1,0,0,0.1\n2,1,0,0\n" S142_E2 S142_MAT S142_SEC2 "1.0\n*BOUNDARY\n1,1,2\n2,2,2\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const nl_text = "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n" S142_E2 S142_MAT S142_SEC2 "1.0\n*BOUNDARY\n1,1,2\n2,2,2\n*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const grav_text = "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n" S142_E2 S142_MAT_D S142_SEC2 "1.0\n*BOUNDARY\n1,1,2\n2,2,2\n" "*STEP\n*STATIC\n*DLOAD\nET,GRAV,1.,0.,0.,-1.\n*END STEP\n";
    static const char *const mixed3 = S142_N3 "*ELEMENT,TYPE=T2D2,ELSET=E2\n1,1,2\n" "*ELEMENT,TYPE=T3D3,ELSET=E3\n2,1,2,3\n" S142_MAT "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n1.0\n" "*SOLID SECTION,ELSET=E3,MATERIAL=EL\n1.0\n" "*BOUNDARY\n1,1,2\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const section_forces = "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n" S142_E2 S142_MAT S142_SEC2 "1.0\n*BOUNDARY\n1,1,2\n2,2,2\n*STEP\n*STATIC\n" "*NODE FILE\nU\n*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";

    s142_expect_failure("stage142_t2d2_z.inp", z_text, "z 坐标");
    s142_expect_failure("stage142_t2d2_nl.inp", nl_text,
                        "不支持几何非线性");
    s142_expect_failure("stage142_t2d2_grav.inp", grav_text, "GRAV");
    s142_expect_failure("stage142_t2d2_mixed3.inp", mixed3,
                        "不能在同一模型");
    s142_expect_failure("stage142_t2d2_sf.inp", section_forces,
                        "SECTION FORCES");
}

/* T3D3 线性静力单杆端载/中载解析与输出。 */
void test_stage142_t3d3_linear(void)
{
    static const char *const end_load = S142_N3 S142_E3 S142_MAT S142_SEC3 "0.0625\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n*STEP\n*STATIC\n*CLOAD\n3,1,1.\n" "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=ET\nS\n" "*NODE FILE\nU\n*EL FILE\nS,NOE\n*END STEP\n";
    static const char *const mid_load = S142_N3 S142_E3 S142_MAT S142_SEC3 "0.0625\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,1,3\n*STEP\n*STATIC\n*CLOAD\n2,1,1.\n" "*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[512];
    char path[1024];
    int status;
    int point;

    status = s142_solve("stage142_t3d3_end.inp", end_load, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.free_dof_count == 2, "T3D3 端载自由方程数应为 2");
    SOLID_CHECK(fabs(result.displacements[3] - 0.016) < 1.0e-12 && fabs(result.displacements[6] - 0.032) < 1.0e-12, "T3D3 位移应为线性分布 u2=L/2、u3=L");
    SOLID_CHECK(fabs(result.element_axial_stress[0] - 16.0) < 1.0e-9 && fabs(result.element_axial_force[0] - 1.0) < 1.0e-9, "T3D3 应力/轴力错误");
    SOLID_CHECK(fabs(result.reactions[0] + 1.0) < 1.0e-9 && fabs(result.reactions[6]) < 1.0e-9 && fabs(result.internal_forces[6] - 1.0) < 1.0e-9, "T3D3 端载反力错误");
    SOLID_CHECK(result.element_ip_count[0] == 3 && fabs(result.element_volume[0] - 0.125) < 1.0e-14 && fabs(result.element_internal_energy[0] - 0.016) < 1.0e-10, "T3D3 积分点布局、体积或内能错误");
    for (point = 0; point < 3; ++point) {
        SOLID_CHECK(fabs(result.element_stress[(size_t)point * 6] - 16.0) < 1.0e-9 && fabs(result.element_stress[(size_t)point * 6 + 1]) < 1.0e-12, "T3D3 各积分点轴向应力错误");
    }
    snprintf(base, sizeof(base), "%s/stage142_t3d3", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    SOLID_CHECK(s142_file_contains(path, "   12    0    1"), "T3D3 FRD 单元类型码应为 12");
    SOLID_CHECK(s142_file_contains(path, "         1         3         2"), "T3D3 FRD 连接序错误");
    {
        double value = 0.0;

        SOLID_CHECK(s142_read_frd_component(path, "DISP", 3, 0, &value) && fabs(value - 0.032) < 1.0e-6, "T3D3 FRD 位移错误");
        SOLID_CHECK(s142_read_frd_component(path, "STRESS", 3, 2, &value) && fabs(value) < 1.0e-10, "T3D3 FRD 无 SECTION FORCES 时应力分量错误");
    }
    snprintf(path, sizeof(path), "%s.dat", base);
    SOLID_CHECK(s142_file_contains(path, "stresses") && s142_file_contains(path, "1.600000E+01"), "T3D3 DAT 应力输出错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s142_solve("stage142_t3d3_mid.inp", mid_load, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.free_dof_count == 1 && fabs(result.displacements[3] - 0.006) < 1.0e-12, "T3D3 中节点载荷位移错误");
    SOLID_CHECK(fabs(result.reactions[0] + 0.5) < 1.0e-9 && fabs(result.reactions[6] + 0.5) < 1.0e-9 && fabs(result.reactions[3]) < 1.0e-9, "T3D3 中节点载荷端反力错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* T3D3 NLGEOM 大变形、GRAV 体力、悬挂链与 SECTION FORCES 输出。 */
void test_stage142_t3d3_nlgeom(void)
{
    static const char *const nl_extension = S142_N3 S142_E3 S142_MAT "*SOLID SECTION,ELSET=ET,MATERIAL=EL\n1.0\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n3,1,1,1.0\n" "*STEP,NLGEOM\n*STATIC\n*NODE PRINT,NSET=NALL\nU,RF\n" "*EL PRINT,ELSET=ET\nS\n*END STEP\n";
    static const char *const chain = "*NODE,NSET=Nall\n1,0,0,0\n2,1,0,0\n3,2,0,0\n4,3,0,0\n5,4,0,0\n" "*ELEMENT,TYPE=T3D3,ELSET=Eall\n1,1,2,3\n2,3,4,5\n" "*BOUNDARY\n1,1,3\n5,1,3\nNall,2,2\n" S142_MAT_D "*SOLID SECTION,ELSET=Eall,MATERIAL=EL\n1.0\n" "*STEP,NLGEOM\n*STATIC\n*DLOAD\nEall,GRAV,1.e-3,0.,0.,-1.\n" "*NODE FILE\nU\n*EL PRINT,ELSET=Eall\nS\n" "*EL FILE,SECTION FORCES\nS,NOE\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double body[9];
    double nodes[3][3] = {{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0},
                          {2.0, 0.0, 0.0}};
    double acceleration[3] = {0.0, 0.0, -1.0};
    double reaction_sum;
    double value = 0.0;
    char base[512];
    char path[1024];
    int status;
    int i;

    ccx_error_init(&error);
    status = ccx_truss_3d_body_load((const double (*)[3])nodes, 1.0,
                                    acceleration, 1.0, body, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(fabs(body[2] + 1.0 / 3.0) < 1.0e-14 && fabs(body[5] + 4.0 / 3.0) < 1.0e-14 && fabs(body[8] + 1.0 / 3.0) < 1.0e-14, "T3D3 重力一致节点载荷错误");
    for (i = 0; i < 9; ++i) {
        if (i != 2 && i != 5 && i != 8) {
            SOLID_CHECK(fabs(body[i]) < 1.0e-15, "T3D3 重力载荷非 z 分量应为零");
        }
    }

    status = s142_solve("stage142_t3d3_nl.inp", nl_extension, &model, &spec,
                        &result, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(result.is_nonlinear == 1 && fabs(result.displacements[3] - 0.5) < 1.0e-9 && fabs(result.displacements[6] - 1.0) < 1.0e-9, "T3D3 大变形均匀伸长位移错误");
    SOLID_CHECK(fabs(result.element_axial_stress[0] - 937.5) < 1.0e-7 && fabs(result.element_axial_force[0] - 937.5) < 1.0e-7, "T3D3 大变形 Green 应变应力/轴力错误");
    SOLID_CHECK(fabs(result.reactions[0] + 937.5) < 1.0e-6 && fabs(result.reactions[6] - 937.5) < 1.0e-6, "T3D3 大变形反力错误");
    SOLID_CHECK(fabs(result.element_stress[0] - 937.5) < 1.0e-7, "T3D3 大变形结果应力分量错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = s142_solve("stage142_chain.inp", chain, &model, &spec, &result,
                        &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(spec.el_file_section_forces == 1 && result.free_dof_count == 6, "T3D3 悬挂链 SECTION FORCES 请求或自由方程数错误");
    SOLID_CHECK(fabs(result.displacements[5] - result.displacements[11]) < 1.0e-8 && result.displacements[8] < -0.02 && fabs(result.displacements[6]) < 1.0e-4, "T3D3 悬挂链位移对称性或垂度错误");
    reaction_sum = 0.0;
    for (i = 0; i < 5; ++i) {
        reaction_sum += result.reactions[(size_t)i * 3 + 2];
    }
    SOLID_CHECK(fabs(reaction_sum - 0.004) < 1.0e-7, "T3D3 悬挂链竖向反力总和应等于总重量");
    SOLID_CHECK(fabs(result.element_axial_force[0] - result.element_axial_force[1]) < 1.0e-7 && fabs(result.element_axial_force[0] - 0.08546) < 5.0e-4, "T3D3 悬挂链轴向力错误");
    SOLID_CHECK(result.max_free_residual < 1.0e-8, "T3D3 悬挂链自由残差过大");
    snprintf(base, sizeof(base), "%s/stage142_chain", g_solid_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    SOLID_CHECK(s142_read_frd_component(path, "STRESS", 3, 2, &value) && fabs(value - result.element_axial_force[0]) < 1.0e-4 && value > 0.08, "T3D3 SECTION FORCES FRD SZZ 应为轴向力");
    SOLID_CHECK(s142_read_frd_component(path, "STRESS", 3, 0, &value) && fabs(value) < 1.0e-10, "T3D3 SECTION FORCES SXX 应为零");
    SOLID_CHECK(s142_read_frd_component(path, "DISP", 3, 2, &value) && value < -0.02, "T3D3 悬挂链 FRD 位移错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/* T3D3 不支持路径：混合、材料非线性、温度载荷、动力分析。 */
void test_stage142_t3d3_errors(void)
{
    static const char *const mixed = S142_N3 "*ELEMENT,TYPE=T3D3,ELSET=E3\n1,1,2,3\n" "*ELEMENT,TYPE=T3D2,ELSET=E2\n2,1,2\n" S142_MAT "*SOLID SECTION,ELSET=E3,MATERIAL=EL\n1.0\n" "*SOLID SECTION,ELSET=E2,MATERIAL=EL\n1.0\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const plastic = S142_N3 S142_E3 "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n" "*PLASTIC\n200.,0.\n" S142_SEC3 "1.0\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const temperature = S142_N3 S142_E3 S142_MAT S142_SEC3 "1.0\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n" "*STEP\n*STATIC\n*TEMPERATURE\nNALL,10.\n*END STEP\n";
    static const char *const dynamic = S142_N3 S142_E3 S142_MAT_D S142_SEC3 "1.0\n" "*BOUNDARY\n1,1,3\n2,2,3\n3,2,3\n" "*STEP\n*DYNAMIC\n0.1,1.\n*END STEP\n";

    s142_expect_failure("stage142_t3d3_mixed.inp", mixed, "纯 T3D3");
    s142_expect_failure("stage142_t3d3_plastic.inp", plastic,
                        "常值各向同性线弹性材料");
    s142_expect_failure("stage142_t3d3_temp.inp", temperature, "温度载荷");
    s142_expect_failure("stage142_t3d3_dyn.inp", dynamic,
                        "仅支持单分析步静力");
}
