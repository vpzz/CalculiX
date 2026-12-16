#include "test_solids_common.h"
#include "output.h"

/*
 * 拼接两单元八节点四边形条带网格与后续材料/边界/分析步文本。
 * buffer、size：输出缓冲区与容量；type：CPS8R 或 CPE8R；tail：网格之后的
 * 输入文本。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int plane8r_build_strip(char *buffer, size_t size, const char *type,
                               const char *tail)
{
    int length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n"
        "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0.5,0,0\n6,1,0.5,0\n7,0.5,1,0\n8,0,0.5,0\n"
        "9,2,0,0\n10,2,1,0\n11,1.5,0,0\n12,2,0.5,0\n13,1.5,1,0\n"
        "*ELEMENT,TYPE=%s,ELSET=EALL\n"
        "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n%s",
        type, tail);
    return length > 0 && (size_t)length < size;
}

/*
 * 写出并解析条带算例，再调用线性静力求解。
 * name：测试输入名；type：单元类型名；tail：网格后的输入文本；
 * model、spec、result：调用前已初始化；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入构造、解析或求解失败返回相应错误码。
 */
static int plane8r_run_static(const char *name, const char *type,
                              const char *tail, CcxModel *model,
                              CcxAnalysisSpec *spec, CcxStaticResult *result,
                              CcxError *error)
{
    char text[4096];
    int status;

    if (!plane8r_build_strip(text, sizeof(text), type, tail)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "构造二维八节点减缩单元输入失败");
        return error->code;
    }
    status = parse_solid_case(name, text, model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_analyze_static(model, spec, result, error);
}

/*
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：待查找子串。返回值：包含返回 1，否则返回 0。
 */
static int plane8r_file_contains(const char *path, const char *needle)
{
    FILE *file = fopen(path, "r");
    char line[512];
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
 * 检查 CPS8R/CPE8R 单轴拉伸解析解、4 积分点结果、反力平衡和 DAT/FRD 输出。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_plane8r_uniaxial_and_outputs(void)
{
    static const char *const names[2] = {"CPS8R", "CPE8R"};
    static const char *const tail =
        "*NSET,NSET=LEFT\n1,4,8\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n2.\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "9,1,33.333333333333336\n10,1,33.333333333333336\n"
        "12,1,133.33333333333331\n"
        "*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS,E\n"
        "*NODE FILE\nU\n*EL FILE\nS,E\n*END STEP\n";
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        char base[512];
        char dat_path[544];
        char frd_path[544];
        double eps = (i == 1) ? 100.0 / (1000.0 / 0.91) : 0.1;
        double lat = (i == 1) ? -0.3 / 0.7 * eps : -0.3 * eps;
        double szz = (i == 1) ? 30.0 : 0.0;
        double reaction_sum = 0.0;
        int element;
        int point;
        int node;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = plane8r_run_static("plane8r_uniaxial.inp", names[i], tail,
                                    &model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(result.element_ip_count[0] == 4 &&
                        result.element_ip_count[1] == 4 &&
                        result.element_ip_offset[2] == 8,
                    "CPS8R/CPE8R 应为 2x2 四点减缩积分");
        for (node = 8; node <= 11; ++node) {
            if (node == 10) {
                continue;
            }
            SOLID_CHECK(fabs(result.displacements[node * 3] -
                             eps * 2.0) < 1.0e-8,
                        "单轴右端 x 位移与解析应变不一致");
        }
        SOLID_CHECK(fabs(result.displacements[2 * 3 + 1] - lat) < 1.0e-8 &&
                        fabs(result.displacements[12 * 3 + 1] - lat) < 1.0e-8,
                    "单轴横向收缩位移与解析解不一致");
        for (element = 0; element < 2; ++element) {
            for (point = 0; point < 4; ++point) {
                int ip = (int)result.element_ip_offset[element] + point;
                const double *stress = &result.element_stress[(size_t)ip * 6];

                SOLID_CHECK(fabs(stress[0] - 100.0) < 1.0e-6 &&
                                fabs(stress[1]) < 1.0e-6 &&
                                fabs(stress[2] - szz) < 1.0e-6 &&
                                fabs(stress[3]) < 1.0e-6,
                            "单轴积分点应力与解析解不一致");
            }
        }
        for (node = 0; node < model.node_count; ++node) {
            reaction_sum += result.reactions[node * 3];
        }
        SOLID_CHECK(fabs(reaction_sum + 200.0) < 1.0e-6 &&
                        result.max_free_residual < 1.0e-8,
                    "单轴反力平衡或自由方程残差错误");
        snprintf(base, sizeof(base), "%s/plane8r_%s", g_solid_workdir,
                 names[i]);
        snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
        snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(plane8r_file_contains(dat_path, "displacements") &&
                        plane8r_file_contains(dat_path, "stresses") &&
                        plane8r_file_contains(dat_path, "strains") &&
                        plane8r_file_contains(frd_path, "DISP") &&
                        plane8r_file_contains(frd_path, "STRESS") &&
                        plane8r_file_contains(frd_path, "TOSTRAIN"),
                    "二维减缩单元 DAT/FRD 结果块缺失");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 CPS8R/CPE8R 顶边压力、线边 *SURFACE 与 *DSLOAD 展开及与 CPS8/CPE8
 * 完全积分结果的一致性。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_plane8r_pressure_surface_and_compare(void)
{
    static const char *const reduced_names[2] = {"CPS8R", "CPE8R"};
    static const char *const full_names[2] = {"CPS8", "CPE8"};
    static const char *const dload_tail =
        "*NSET,NSET=BOT\n1,5,2,11,9\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nBOT,1,2\n"
        "*STEP\n*STATIC\n*DLOAD\n1,P3,-10.\n2,P3,-10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    static const char *const dsload_tail =
        "*NSET,NSET=BOT\n1,5,2,11,9\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*SURFACE,NAME=TOP\nEALL,S3\n"
        "*BOUNDARY\nBOT,1,2\n"
        "*STEP\n*STATIC\n*DSLOAD\nTOP,P,-10.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*END STEP\n";
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxModel ds_model;
        CcxModel full_model;
        CcxAnalysisSpec spec;
        CcxAnalysisSpec ds_spec;
        CcxAnalysisSpec full_spec;
        CcxStaticResult result;
        CcxStaticResult ds_result;
        CcxStaticResult full_result;
        CcxError error;
        double max_disp = 0.0;
        double diff_full = 0.0;
        double diff_ds = 0.0;
        double reaction_sum = 0.0;
        double ds_reaction_sum = 0.0;
        size_t n;
        int node;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_model_init(&ds_model);
        ccx_model_init(&full_model);
        ccx_analysis_spec_init(&spec);
        ccx_analysis_spec_init(&ds_spec);
        ccx_analysis_spec_init(&full_spec);
        ccx_static_result_init(&result);
        ccx_static_result_init(&ds_result);
        ccx_static_result_init(&full_result);
        status = plane8r_run_static("plane8r_pressure.inp",
                                    reduced_names[i], dload_tail, &model,
                                    &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = plane8r_run_static("plane8r_dsload.inp",
                                    reduced_names[i], dsload_tail, &ds_model,
                                    &ds_spec, &ds_result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = plane8r_run_static("plane8r_full.inp", full_names[i],
                                    dload_tail, &full_model, &full_spec,
                                    &full_result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (n = 0; n < (size_t)model.node_count * 3; ++n) {
            double scale = fmax(fabs(full_result.displacements[n]), 1.0e-12);
            double d = fabs(result.displacements[n] -
                            full_result.displacements[n]);
            double ds = fabs(result.displacements[n] -
                             ds_result.displacements[n]);

            max_disp = fmax(max_disp, scale);
            diff_full = fmax(diff_full, d);
            diff_ds = fmax(diff_ds, ds);
        }
        SOLID_CHECK(diff_full <= 5.0e-2 * max_disp,
                    "CPS8R/CPE8R 压力板位移应与 CPS8/CPE8 接近");
        SOLID_CHECK(diff_ds < 1.0e-9 &&
                        result.element_ip_count[0] == 4,
                    "*SURFACE 线边 DSLOAD 应与 *DLOAD 压力一致");
        for (node = 0; node < model.node_count; ++node) {
            reaction_sum += result.reactions[node * 3 + 1];
            ds_reaction_sum += ds_result.reactions[node * 3 + 1];
        }
        SOLID_CHECK(fabs(reaction_sum + 2.0) < 1.0e-7 &&
                        fabs(ds_reaction_sum + 2.0) < 1.0e-7,
                    "压力板顶边压力合力应与底边反力平衡");
        ccx_static_result_free(&full_result);
        ccx_static_result_free(&ds_result);
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&full_spec);
        ccx_analysis_spec_free(&ds_spec);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&full_model);
        ccx_model_free(&ds_model);
        ccx_model_free(&model);
    }
}

/*
 * 检查 CPS8R/CPE8R 2x2 积分点结果到八节点的双线性外推。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_plane8r_extrapolation(void)
{
    static const CcxElementType types[2] = {
        CCX_ELEMENT_CPS8R, CCX_ELEMENT_CPE8R
    };
    static const double node_nat[8][2] = {
        {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0},
        {0.0, -1.0}, {1.0, 0.0}, {0.0, 1.0}, {-1.0, 0.0}
    };
    int t;

    for (t = 0; t < 2; ++t) {
        CcxSolidGeometry geometry;
        CcxError error;
        const CcxQuadratureRule *rule;
        double point_values[4 * 2];
        double nodal_values[8 * 2];
        int i;
        int p;
        int status;

        ccx_error_init(&error);
        SOLID_REQUIRE(create_unit_geometry(types[t], 1.0, &geometry) ==
                          CCX_OK,
                      "二维八节点减缩单位几何创建失败");
        rule = ccx_solid_quadrature(types[t]);
        SOLID_REQUIRE(rule != NULL && rule->point_count == 4,
                      "CPS8R/CPE8R 应有 4 个积分点");
        for (i = 0; i < 4; ++i) {
            double r = rule->points[i].natural[0];
            double s = rule->points[i].natural[1];

            point_values[i * 2] = 1.0 + 2.0 * r - 3.0 * s + 4.0 * r * s;
            point_values[i * 2 + 1] =
                -2.0 + 0.5 * r + 1.5 * s - 0.25 * r * s;
        }
        status = ccx_solid_extrapolate_to_nodes(
            &geometry, point_values, 4, nodal_values, 2, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 8; ++i) {
            double r = node_nat[i][0];
            double s = node_nat[i][1];
            double expected0 = 1.0 + 2.0 * r - 3.0 * s + 4.0 * r * s;
            double expected1 = -2.0 + 0.5 * r + 1.5 * s - 0.25 * r * s;

            for (p = 0; p < 2; ++p) {
                double expected = p == 0 ? expected0 : expected1;
                SOLID_CHECK(fabs(nodal_values[i * 2 + p] - expected) <
                                1.0e-10,
                            "CPS8R/CPE8R 双线性外推节点值错误");
            }
        }
    }
}

/*
 * 检查 CPS8R/CPE8R 温度载荷自由热膨胀与二维正交各向异性材料方向静力。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_plane8r_thermal_and_anisotropic(void)
{
    static const char *const names[2] = {"CPS8R", "CPE8R"};
    static const char *const thermal_tail =
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*EXPANSION\n1.e-5\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n1.\n"
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n"
        "*STEP\n*STATIC\n*TEMPERATURE\nNALL,100.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    static const char *const aniso_tail =
        "*NSET,NSET=LEFT\n1,4,8\n"
        "*ORIENTATION,NAME=O90\n0.,1.,0.,-1.,0.,0.\n"
        "*MATERIAL,NAME=EL\n"
        "*ELASTIC,TYPE=ORTHO\n1000.,0.,2000.,0.,0.,1000.,500.,500.,500.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL,ORIENTATION=O90\n0.1\n"
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n"
        "*STEP\n*STATIC\n*CLOAD\n"
        "9,1,1.6666666666666667\n10,1,1.6666666666666667\n"
        "12,1,6.666666666666667\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E\n"
        "*END STEP\n";
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;
        double factor = (i == 1) ? 1.3e-3 : 1.0e-3;
        double expected_szz = (i == 1) ? -1.0 : 0.0;
        int point;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = plane8r_run_static("plane8r_thermal.inp", names[i],
                                    thermal_tail, &model, &spec, &result,
                                    &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(fabs(result.displacements[9 * 3] - factor * 2.0) <
                            1.0e-9 &&
                        fabs(result.displacements[9 * 3 + 1] - factor) <
                            1.0e-9,
                    "温度载荷自由膨胀位移与解析解不一致");
        for (point = 0; point < 8; ++point) {
            const double *stress = &result.element_stress[(size_t)point * 6];
            SOLID_CHECK(fabs(stress[0]) < 1.0e-8 &&
                            fabs(stress[1]) < 1.0e-8 &&
                            fabs(stress[2] - expected_szz) < 1.0e-8,
                        "二维减缩单元热膨胀应力与解析解不一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = plane8r_run_static("plane8r_ortho.inp", names[i],
                                    aniso_tail, &model, &spec, &result,
                                    &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(fabs(result.displacements[9 * 3] - 0.1) < 1.0e-8 &&
                        fabs(result.displacements[9 * 3 + 1]) < 1.0e-9 &&
                        fabs(result.element_stress[0] - 100.0) < 1.0e-6,
                    "二维正交材料方向单轴解析错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查 CPS8R/CPE8R 模态（含静力预载）、屈曲、隐式动力和显式动力路径。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_plane8r_modal_dynamic_buckling(void)
{
    static const char *const names[2] = {"CPS8R", "CPE8R"};
    static const char *const base_tail =
        "*NSET,NSET=BOT\n1,5,2,11,9\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n1000.,0.3\n*DENSITY\n2.\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=EL\n0.1\n"
        "*BOUNDARY\nBOT,1,2\n";
    static const char *const preload_step =
        "*STEP\n*STATIC\n*CLOAD\n4,2,-1.\n*END STEP\n"
        "*STEP\n*FREQUENCY\n1\n*END STEP\n";
    static const char *const buckle_step =
        "*STEP\n*BUCKLE\n1\n*CLOAD\n4,2,-1.\n*END STEP\n";
    static const char *const implicit_step =
        "*STEP\n*DYNAMIC,ALPHA=0.\n0.001,0.01\n*CLOAD\n4,2,-1.\n*END STEP\n";
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n0.0005,0.001\n*CLOAD\n4,2,-1.\n*END STEP\n";
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxEigenResult eigen;
        CcxStaticResult result;
        CcxError error;
        char text[4096];
        char tail[512];
        int status;

        snprintf(tail, sizeof(tail), "%s%s", base_tail, preload_step);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen);
        SOLID_REQUIRE(plane8r_build_strip(text, sizeof(text), names[i],
                                          tail) &&
                          parse_solid_case("plane8r_preload_freq.inp", text,
                                           &model, &spec, &error) == CCX_OK,
                      error.message);
        status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(eigen.mode_count == 1 && !eigen.is_buckling &&
                        eigen.frequencies[0] > 0.0 &&
                        isfinite(eigen.frequencies[0]),
                    "CPS8R/CPE8R 静力预载模态频率错误");
        ccx_eigen_result_free(&eigen);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(tail, sizeof(tail), "%s%s", base_tail, buckle_step);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_eigen_result_init(&eigen);
        SOLID_REQUIRE(plane8r_build_strip(text, sizeof(text), names[i],
                                          tail) &&
                          parse_solid_case("plane8r_buckle.inp", text,
                                           &model, &spec, &error) == CCX_OK,
                      error.message);
        status = ccx_analyze_eigen(&model, &spec, &eigen, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(eigen.mode_count == 1 && eigen.is_buckling &&
                        eigen.eigenvalues[0] > 0.0 &&
                        isfinite(eigen.eigenvalues[0]),
                    "CPS8R/CPE8R 屈曲因子错误");
        ccx_eigen_result_free(&eigen);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(tail, sizeof(tail), "%s%s", base_tail, implicit_step);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        SOLID_REQUIRE(plane8r_build_strip(text, sizeof(text), names[i],
                                          tail) &&
                          parse_solid_case("plane8r_implicit.inp", text,
                                           &model, &spec, &error) == CCX_OK,
                      error.message);
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(result.is_dynamic && !result.is_explicit &&
                        result.dynamic_output_count > 0 &&
                        isfinite(result.displacements[3 * 3 + 1]) &&
                        fabs(result.displacements[3 * 3 + 1]) > 0.0,
                    "CPS8R/CPE8R 隐式动力结果错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        snprintf(tail, sizeof(tail), "%s%s", base_tail, explicit_step);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        SOLID_REQUIRE(plane8r_build_strip(text, sizeof(text), names[i],
                                          tail) &&
                          parse_solid_case("plane8r_explicit.inp", text,
                                           &model, &spec, &error) == CCX_OK,
                      error.message);
        status = ccx_analyze_dynamic(&model, &spec, &result, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        SOLID_CHECK(result.is_dynamic && result.is_explicit &&
                        result.dynamic_output_count > 0 &&
                        isfinite(result.displacements[3 * 3 + 1]),
                    "CPS8R/CPE8R 显式动力结果错误");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}
