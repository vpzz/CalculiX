#include "test_solids_common.h"
#include "output.h"

/*
 * 阶段149 三维实体线弹性静力显式初始残余应力（TYPE=STRESS）测试。
 */
#define S149S_MESH                                                            \
    "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"                 \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"                                  \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n*NSET,NSET=NLEFT\n"   \
    "1,4,5,8\n"
#define S149S_MAT                                                             \
    "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"                               \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n"
#define S149S_LINES(vals)                                                     \
    "1,1," vals "\n1,2," vals "\n1,3," vals "\n1,4," vals "\n"               \
    "1,5," vals "\n1,6," vals "\n1,7," vals "\n1,8," vals "\n"
#define S149S_UNIAX "-100.,0.,0.,0.,0.,0."
#define S149S_INIT "*INITIAL CONDITIONS,TYPE=STRESS\n" S149S_LINES(S149S_UNIAX)
#define S149S_BASE S149S_MESH S149S_MAT S149S_INIT
#define S149S_FREE_BC "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
#define S149S_ZERO "0,0,0,0,0,0"

/*
 * 统计文本文件中指定子串的出现次数。
 * path：文件路径；needle：待查子串；返回值：出现次数，失败返回 -1。
 */
static int s149s_count_text(const char *path, const char *needle)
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
 * 解析并求解单步线性静力输入。
 * name：输入文件名；text：输入文本；model、spec、result：输出对象；
 * error：错误对象；返回值：成功返回 CCX_OK，否则返回错误码。
 */
static int s149s_run(const char *name, const char *text, CcxModel *model,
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

/*
 * 释放一次求解的模型、分析请求和结果。
 * model、spec、result：待释放对象。
 */
static void s149s_release(CcxModel *model, CcxAnalysisSpec *spec,
                          CcxStaticResult *result)
{
    ccx_static_result_free(result);
    ccx_analysis_spec_free(spec);
    ccx_model_free(model);
}

/*
 * 计算自由膨胀位移与预期仿射场的最大绝对偏差。
 * model：模型；result：静力结果；strain：三个正应变分量；
 * 返回值：全部节点和分量的最大绝对偏差。
 */
static double s149s_free_error(const CcxModel *model,
                               const CcxStaticResult *result,
                               const double strain[3])
{
    double maximum = 0.0;
    int node;
    int c;

    for (node = 0; node < 8; ++node) {
        for (c = 0; c < 3; ++c) {
            double diff = fabs(result->displacements[node * 3 + c] -
                               strain[c] * model->nodes[node].xyz[c]);

            if (diff > maximum) {
                maximum = diff;
            }
        }
    }
    return maximum;
}

/*
 * 计算数组元素的最大绝对值。
 * values：数组；count：元素数量；返回值：最大绝对值。
 */
static double s149s_max_abs(const double *values, int count)
{
    double maximum = 0.0;
    int i;

    for (i = 0; i < count; ++i) {
        if (fabs(values[i]) > maximum) {
            maximum = fabs(values[i]);
        }
    }
    return maximum;
}

/*
 * 检查静水/单轴初始压应力自由膨胀解析位移与零总应力。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_stage149_free_analytic(void)
{
    static const char *const hydro =
        S149S_MESH S149S_MAT "*BOUNDARY\n1,1,3\n2,2,3\n4,3,3\n"
        "*INITIAL CONDITIONS,TYPE=STRESS\n"
        "1,1,-100.,-100.,-100.,0.,0.,0.\n1,2,-100.,-100.,-100.,0.,0.,0.\n"
        "1,3,-100.,-100.,-100.,0.,0.,0.\n1,4,-100.,-100.,-100.,0.,0.,0.\n"
        "1,5,-100.,-100.,-100.,0.,0.,0.\n1,6,-100.,-100.,-100.,0.,0.,0.\n"
        "1,7,-100.,-100.,-100.,0.,0.,0.\n1,8,-100.,-100.,-100.,0.,0.,0.\n"
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const uniax =
        S149S_BASE S149S_FREE_BC "*STEP\n*STATIC\n*END STEP\n";
    const char *const texts[2] = {hydro, uniax};
    const char *const names[2] = {"stage149_hydro.inp",
                                  "stage149_uniax.inp"};
    double expected[2][3] = {
        {100.0 * 0.4 / 1000.0, 100.0 * 0.4 / 1000.0,
         100.0 * 0.4 / 1000.0},
        {100.0 / 1000.0, -0.3 * 100.0 / 1000.0, -0.3 * 100.0 / 1000.0}};
    int i;

    for (i = 0; i < 2; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;

        SOLID_REQUIRE(s149s_run(names[i], texts[i], &model, &spec, &result,
                                &error) == CCX_OK, error.message);
        SOLID_CHECK(s149s_free_error(&model, &result, expected[i]) < 1e-9,
                    "初始压应力自由体位移应等于解析仿射膨胀场");
        SOLID_CHECK(s149s_max_abs(result.element_stress, 8 * 6) < 1e-9,
                    "初始压应力自由体总应力应近零");
        SOLID_CHECK(s149s_max_abs(result.reactions, 8 * 3) < 1e-9,
                    "初始压应力自由体约束反力应近零");
        SOLID_CHECK(result.max_free_residual < 1e-9,
                    "初始应力等效载荷自由残差应近零");
        s149s_release(&model, &spec, &result);
    }
}

/*
 * 检查全固定边界应力输出 σ=C:ε+σ0 六分量、节点平均以及 DAT/FRD 输出。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_stage149_fixed_stress_and_output(void)
{
    static const char *const text =
        S149S_MESH S149S_MAT "*BOUNDARY\nNALL,1,3\n"
        "*INITIAL CONDITIONS,TYPE=STRESS\n"
        "1,1,-100.,-50.,-25.,10.,5.,2.\n1,2,-100.,-50.,-25.,10.,5.,2.\n"
        "1,3,-100.,-50.,-25.,10.,5.,2.\n1,4,-100.,-50.,-25.,10.,5.,2.\n"
        "1,5,-100.,-50.,-25.,10.,5.,2.\n1,6,-100.,-50.,-25.,10.,5.,2.\n"
        "1,7,-100.,-50.,-25.,10.,5.,2.\n1,8,-100.,-50.,-25.,10.,5.,2.\n"
        "*STEP\n*STATIC\n*NODE PRINT,NSET=NALL\nU\n*EL PRINT,ELSET=EALL\nS\n"
        "*NODE FILE\nU\n*EL FILE\nS\n*END STEP\n";
    static const double expected[6] = {-100., -50., -25., 10., 5., 2.};
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    char base[1024];
    char dat_path[1100];
    char frd_path[1100];
    double max_s = 0.0;
    double max_n = 0.0;
    int i;
    int c;
    int status;

    SOLID_REQUIRE(s149s_run("stage149_fixed.inp", text, &model, &spec,
                            &result, &error) == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        for (c = 0; c < 6; ++c) {
            double ds = fabs(result.element_stress[i * 6 + c] - expected[c]);
            double dn = fabs(result.nodal_stress[i * 6 + c] - expected[c]);

            max_s = ds > max_s ? ds : max_s;
            max_n = dn > max_n ? dn : max_n;
        }
    }
    SOLID_CHECK(max_s < 1e-9, "全固定边界初始应力应原样保留 σ=σ0");
    SOLID_CHECK(s149s_max_abs(result.element_mechanical_strain, 48) < 1e-12,
                "全固定边界机械应变应为零");
    SOLID_CHECK(s149s_max_abs(result.element_energy_density, 8) < 1e-12,
                "全固定边界初始应力能量密度应为零");
    SOLID_CHECK(max_n < 1e-9, "单元素节点平均应力应等于 σ0");
    SOLID_REQUIRE(snprintf(base, sizeof(base), "%s/stage149_fixed",
                           g_solid_workdir) < (int)sizeof(base),
                  "构造输出路径失败");
    snprintf(dat_path, sizeof(dat_path), "%s.dat", base);
    snprintf(frd_path, sizeof(frd_path), "%s.frd", base);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    SOLID_REQUIRE(status == CCX_OK, error.message);
    SOLID_CHECK(s149s_count_text(dat_path, "stresses (") == 1 &&
                    s149s_count_text(dat_path, "-1.000000E+02") > 0,
                "初始应力结果应写入 DAT 应力块");
    SOLID_CHECK(s149s_count_text(frd_path, "STRESS") > 0,
                "初始应力结果应写入 FRD 应力块");
    s149s_release(&model, &spec, &result);
}

/*
 * 检查多单元/多积分点非均匀初始应力输出及全零初始应力回归一致。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_stage149_nonuniform_and_zero_regression(void)
{
    static const char *const nonuniform =
        S149S_MESH
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n2,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n*BOUNDARY\nNALL,1,3\n"
        "*INITIAL CONDITIONS,TYPE=STRESS\n"
        "1,1,-10.,0,0,0,0,0\n1,2,-20.,0,0,0,0,0\n1,8,-80.,0,0,0,0,0\n"
        "2,1,1.,2.,3.,4.,5.,6.\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const zero_text =
        S149S_BASE "*BOUNDARY\nNALL,1,3\n"
        "*INITIAL CONDITIONS,TYPE=STRESS\n"
        "1,1,0,0,0,0,0,0\n1,2,0,0,0,0,0,0\n1,3,0,0,0,0,0,0\n"
        "1,4,0,0,0,0,0,0\n1,5,0,0,0,0,0,0\n1,6,0,0,0,0,0,0\n"
        "1,7,0,0,0,0,0,0\n1,8,0,0,0,0,0,0\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    static const char *const plain =
        S149S_MESH S149S_MAT "*BOUNDARY\nNALL,1,3\n"
        "*STEP\n*STATIC\n*EL PRINT,ELSET=EALL\nS\n*END STEP\n";
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel model_zero;
    CcxAnalysisSpec spec_zero;
    CcxStaticResult result_zero;
    CcxModel model_plain;
    CcxAnalysisSpec spec_plain;
    CcxStaticResult result_plain;
    CcxError error;
    int equal = 1;
    int index;

    SOLID_REQUIRE(s149s_run("stage149_nonuniform.inp", nonuniform, &model,
                            &spec, &result, &error) == CCX_OK,
                  error.message);
    SOLID_CHECK(result.element_ip_offset[0] == 0 &&
                    result.element_ip_offset[1] == 8,
                "两单元积分点偏移应为 0 和 8");
    SOLID_CHECK(fabs(result.element_stress[0] + 10.0) < 1e-9 &&
                    fabs(result.element_stress[1 * 6] + 20.0) < 1e-9 &&
                    fabs(result.element_stress[7 * 6] + 80.0) < 1e-9 &&
                    fabs(result.element_stress[2 * 6]) < 1e-9,
                "单元1各积分点初始应力应逐点保留");
    SOLID_CHECK(fabs(result.element_stress[8 * 6] - 1.0) < 1e-9 &&
                    fabs(result.element_stress[8 * 6 + 5] - 6.0) < 1e-9 &&
                    fabs(result.element_stress[9 * 6]) < 1e-9,
                "单元2初始应力应与单元1独立");
    s149s_release(&model, &spec, &result);

    SOLID_REQUIRE(s149s_run("stage149_zero.inp", zero_text, &model_zero,
                            &spec_zero, &result_zero, &error) == CCX_OK,
                  error.message);
    SOLID_REQUIRE(s149s_run("stage149_plain.inp", plain, &model_plain,
                            &spec_plain, &result_plain, &error) == CCX_OK,
                  error.message);
    for (index = 0; index < 24; ++index) {
        if (result_zero.displacements[index] !=
            result_plain.displacements[index]) {
            equal = 0;
        }
    }
    SOLID_CHECK(equal, "全零初始应力位移应与无关键字结果完全一致");
    equal = 1;
    for (index = 0; index < 48; ++index) {
        if (result_zero.element_stress[index] !=
            result_plain.element_stress[index]) {
            equal = 0;
        }
    }
    SOLID_CHECK(equal, "全零初始应力应力应与无关键字结果完全一致");
    s149s_release(&model_plain, &spec_plain, &result_plain);
    s149s_release(&model_zero, &spec_zero, &result_zero);
}

/*
 * 检查初始应力与 NLGEOM、材料非线性、接触、振幅、温度、预紧、初始塑性
 * 应变和两步线性静力组合的明确拒绝。
 * 无参数、无返回值；检查结果计入 solids 测试计数。
 */
void test_stage149_unsupported_combinations(void)
{
    static const char *const nlgeom =
        S149S_BASE "*STEP,NLGEOM\n*STATIC\n*END STEP\n";
    static const char *const plastic =
        S149S_MESH "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n*PLASTIC\n"
        "200.,0.\n*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n" S149S_INIT
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const amplitude =
        S149S_BASE "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n*STEP\n*STATIC\n"
        "*END STEP\n";
    static const char *const temperature =
        S149S_BASE "*STEP\n*STATIC\n*TEMPERATURE\nNALL,20.\n*END STEP\n";
    static const char *const contact =
        S149S_MESH S149S_MAT "*SURFACE,NAME=SMAST\n1,S2\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNLEFT\n*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000.\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        S149S_INIT "*STEP\n*STATIC\n*END STEP\n";
    static const char *const pretension =
        "*NODE,NSET=NALL\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n9,2,0,0\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M1\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M1\n*SURFACE,NAME=S1\n1,S2\n"
        "*PRE-TENSION SECTION,SURFACE=S1,NODE=9\n" S149S_INIT
        "*STEP\n*STATIC\n*END STEP\n";
    static const char *const plastic_strain =
        S149S_BASE "*INITIAL CONDITIONS,TYPE=PLASTIC STRAIN\n"
        "1,1,0.01,0,0,0,0,0\n*STEP\n*STATIC\n*END STEP\n";
    static const char *const two_step =
        S149S_BASE "*STEP\n*STATIC\n*END STEP\n*STEP\n*STATIC\n*END STEP\n";
    const char *const texts[8] = {
        nlgeom, plastic, amplitude, temperature, contact, pretension,
        plastic_strain, two_step};
    const char *const names[8] = {
        "stage149_nlgeom.inp", "stage149_plastic.inp",
        "stage149_amplitude.inp", "stage149_temperature.inp",
        "stage149_contact.inp", "stage149_pretension.inp",
        "stage149_plastic_strain.inp", "stage149_two_step.inp"};
    size_t i;

    for (i = 0; i < 8; ++i) {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult result;
        CcxError error;

        SOLID_CHECK(s149s_run(names[i], texts[i], &model, &spec, &result,
                              &error) != CCX_OK &&
                        strstr(error.message, "初始应力") != NULL,
                    "初始应力与不支持分析或组合应明确报错");
        s149s_release(&model, &spec, &result);
    }
    {
        CcxModel model;
        CcxAnalysisSpec spec;
        CcxStaticResult first;
        CcxStaticResult second;
        CcxError error;
        int status;

        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&first);
        ccx_static_result_init(&second);
        status = parse_solid_case("stage149_two_step_sequence.inp", two_step,
                                  &model, &spec, &error);
        SOLID_REQUIRE(status == CCX_OK, error.message);
        status = ccx_analyze_static_two_step(&model, &spec, &first, &second,
                                             &error);
        SOLID_CHECK(status != CCX_OK &&
                        strstr(error.message, "初始应力") != NULL,
                    "两步线性静力序列应明确拒绝初始应力");
        ccx_static_result_free(&second);
        s149s_release(&model, &spec, &first);
    }
}
