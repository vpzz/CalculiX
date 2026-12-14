#include "analysis.h"
#include "input.h"
#include "material_nl.h"
#include "model.h"
#include "output.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* 当前测试累计检查数和失败数。 */
static int g_mat_checks = 0;
static int g_mat_failures = 0;
static const char *g_mat_workdir = ".";

#define MAT_REQUIRE(condition, message)                                      \
    do {                                                                      \
        ++g_mat_checks;                                                       \
        if (!(condition)) {                                                   \
            ++g_mat_failures;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)

#define MAT_CHECK(condition, message)                                        \
    do {                                                                      \
        ++g_mat_checks;                                                       \
        if (!(condition)) {                                                   \
            ++g_mat_failures;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 向文本缓冲区追加格式化内容。
 * buffer：目标缓冲区；size：缓冲区大小；used：已用长度地址；format：格式串；
 * 后续参数：格式参数。返回值：成功返回 1，空间不足或格式错误返回 0。
 */
static int append_format(char *buffer, size_t size, size_t *used,
                         const char *format, ...)
{
    va_list args;
    int written;

    if (*used >= size) {
        return 0;
    }
    va_start(args, format);
    written = vsnprintf(buffer + *used, size - *used, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= size - *used) {
        return 0;
    }
    *used += (size_t)written;
    return 1;
}

/*
 * 判断文本文件是否包含指定子串。
 * path：文件路径；needle：目标子串。返回值：包含返回 1，否则返回 0。
 */
static int file_contains(const char *path, const char *needle)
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
 * 在测试工作目录写出输入文本并解析为模型和分析请求。
 * name：测试文件名；text：输入文本；model：输出模型；spec：输出分析请求；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int parse_mat_case(const char *name, const char *text, CcxModel *model,
                          CcxAnalysisSpec *spec, CcxError *error)
{
    char path[1024];
    FILE *file;
    int length;

    length = snprintf(path, sizeof(path), "%s/%s", g_mat_workdir, name);
    if (length < 0 || (size_t)length >= sizeof(path)) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入路径过长");
        return error->code;
    }
    file = fopen(path, "w");
    if (file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    if (fputs(text, file) == EOF || fclose(file) != 0) {
        ccx_error_set(error, CCX_ERR_IO, 0, "测试输入文件写入失败");
        return error->code;
    }
    return ccx_input_parse_file(path, model, spec, error);
}

/*
 * 初始化并运行一个完整材料非线性输入文本算例。
 * name：测试文件名；text：输入文本；model、spec、result：输出对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int run_mat_case(const char *name, const char *text, CcxModel *model,
                        CcxAnalysisSpec *spec, CcxStaticResult *result,
                        CcxError *error)
{
    int status;

    ccx_error_init(error);
    ccx_model_init(model);
    ccx_analysis_spec_init(spec);
    ccx_static_result_init(result);
    status = parse_mat_case(name, text, model, spec, error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(model, spec, result, error);
    }
    return status;
}

/*
 * 构造带约束和集中载荷的单 C3D8 立方体输入文本。
 * buffer：输出文本；size：缓冲区大小；material_block：材料定义文本；
 * amplitude_block：振幅定义文本，可为空串；step_options：*STEP 选项；
 * static_line：*STATIC 数据行；cload_options：*CLOAD 选项；
 * total_load：总 x 向拉力，四个节点均分。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_cube_case(char *buffer, size_t size,
                           const char *material_block,
                           const char *amplitude_block,
                           const char *step_options,
                           const char *static_line,
                           const char *cload_options, double total_load)
{
    size_t used = 0;
    double nodal = total_load / 4.0;

    if (!append_format(buffer, size, &used,
                       "*NODE,NSET=NALL\n"
                       "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
                       "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
                       "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
                       "1,1,2,3,4,5,6,7,8\n"
                       "*NSET,NSET=X0\n1,4,5,8\n")) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", material_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                       "%s"
                       "*BOUNDARY\n"
                       "X0,1,1\n1,2,3\n4,3,3\n5,2,2\n",
                       amplitude_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "*STEP%s\n*STATIC\n%s\n*CLOAD%s\n",
                       step_options, static_line, cload_options)) {
        return 0;
    }
    if (!append_format(buffer, size, &used,
                       "2,1,%.17g\n3,1,%.17g\n6,1,%.17g\n7,1,%.17g\n",
                       nodal, nodal, nodal, nodal)) {
        return 0;
    }
    return append_format(buffer, size, &used,
                         "*NODE PRINT,NSET=NALL\nU,RF\n"
                         "*NODE FILE\nU\n"
                         "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n");
}

/*
 * 按一维单轴应力关系构造与给定轴向总应变相容的塑性应变和应力。
 * material：J2 材料；total_axial_strain：轴向总应变；young：弹性模量；
 * plastic_strain：输出轴向等效塑性应变；stress：输出轴向应力。
 * 返回值：成功求解返回 1，区间无效返回 0。
 */
static int uniaxial_plastic_state(const CcxMaterial *material,
                                  double total_axial_strain, double young,
                                  double *plastic_strain, double *stress)
{
    CcxError error;
    double lo = 0.0;
    double hi = fmax(1.0e-12, total_axial_strain);
    double mid;
    double yield;
    double slope;
    int i;

    ccx_error_init(&error);
    for (i = 0; i < 100; ++i) {
        mid = 0.5 * (lo + hi);
        if (ccx_material_yield_stress(material, mid, &yield, &slope,
                                      &error) != CCX_OK) {
            return 0;
        }
        if (yield + young * mid > young * total_axial_strain) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *plastic_strain = 0.5 * (lo + hi);
    if (ccx_material_yield_stress(material, *plastic_strain, &yield, &slope,
                                  &error) != CCX_OK) {
        return 0;
    }
    *stress = yield;
    return 1;
}

/*
 * 填充单轴应力状态对应的总应变向量。
 * total_axial_strain：轴向总应变；plastic_strain：轴向塑性应变；
 * stress：轴向应力；young、poisson：弹性常数；strain：输出六分量总应变。
 * 横向总应变包含弹性泊松收缩和不可压缩塑性横向应变。
 */
static void fill_uniaxial_strain(double total_axial_strain,
                                 double plastic_strain, double stress,
                                 double young, double poisson,
                                 double strain[6])
{
    double lateral = -poisson * stress / young - 0.5 * plastic_strain;
    memset(strain, 0, 6 * sizeof(*strain));
    strain[0] = total_axial_strain;
    strain[1] = lateral;
    strain[2] = lateral;
}

/*
 * 测试 J2 硬化曲线插值、单轴加载-卸载-再加载和一致切线。
 */
static void test_material_point_j2(void)
{
    CcxModel model;
    CcxModel perfect_model;
    CcxError error;
    const CcxMaterial *material;
    const CcxMaterial *perfect;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double strain[6];
    double perturbed[6];
    double yield;
    double slope;
    double ep1;
    double ep2;
    double ep3;
    double sigma1;
    double sigma2;
    double sigma3;
    double elastic_stress;
    double h;
    double derivative;
    double tolerance;
    int i;
    int j;
    int status;
    double shear_strain[6] = {0.02, -0.005, -0.005, 0.015, 0.003, -0.002};
    CcxMaterialPointResult shear_result;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建塑性材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 200000.0, 0.3, &error) ==
                    CCX_OK,
                "应能定义塑性材料弹性常数");
    MAT_REQUIRE(ccx_model_add_plastic_point(&model, 0, 200.0, 0.0, &error) ==
                    CCX_OK,
                "应能定义塑性曲线首点");
    MAT_REQUIRE(ccx_model_add_plastic_point(&model, 0, 300.0, 0.1, &error) ==
                    CCX_OK,
                "应能定义塑性曲线第二点");
    material = &model.materials[0];
    MAT_CHECK(material->plastic_defined == 1 &&
                  material->plastic_point_count == 2,
              "塑性材料应保存硬化曲线");
    MAT_REQUIRE(ccx_material_yield_stress(material, 0.05, &yield, &slope,
                                         &error) == CCX_OK,
                "硬化曲线插值应成功");
    MAT_CHECK(fabs(yield - 250.0) < 1.0e-10 &&
                  fabs(slope - 1000.0) < 1.0e-10,
              "硬化曲线中点插值应为 250，斜率应为 1000");
    MAT_REQUIRE(ccx_material_yield_stress(material, 0.2, &yield, &slope,
                                         &error) == CCX_OK,
                "硬化曲线外推应成功");
    MAT_CHECK(fabs(yield - 400.0) < 1.0e-10 &&
                  fabs(slope - 1000.0) < 1.0e-10,
              "超过末点后应按最后一段斜率线性外推");
    ccx_error_init(&error);
    ccx_model_init(&perfect_model);
    MAT_REQUIRE(ccx_model_add_material(&perfect_model, "P", &error) == CCX_OK &&
                    ccx_model_set_elastic(&perfect_model, 0, 100000.0, 0.3,
                                          &error) == CCX_OK &&
                    ccx_model_add_plastic_point(&perfect_model, 0, 150.0, 0.0,
                                                &error) == CCX_OK,
                "应能建立单点理想塑性材料");
    perfect = &perfect_model.materials[0];
    MAT_REQUIRE(ccx_material_yield_stress(perfect, 50.0, &yield, &slope,
                                          &error) == CCX_OK,
                "单点理想塑性曲线应可查询");
    MAT_CHECK(fabs(yield - 150.0) < 1.0e-12 && slope == 0.0,
              "单点硬化曲线应给出常屈服应力和零硬化斜率");

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.04, 200000.0, &ep1,
                                       &sigma1),
                "应能求轴向应变 0.04 对应的塑性状态");
    MAT_CHECK(fabs(ep1 - (0.04 - 0.001) / 1.005) < 1.0e-12 &&
                  fabs(sigma1 - (200.0 + 1000.0 * ep1)) < 1.0e-9,
              "轴向应变 0.04 的解析塑性应变和应力应正确");
    ccx_material_history_init(&zero_history);
    fill_uniaxial_strain(0.04, ep1, sigma1, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &zero_history,
                                       &result, &error);
    MAT_REQUIRE(status == CCX_OK, "首次塑性加载更新应成功");
    MAT_CHECK(result.plastic == 1 &&
                  fabs(result.stress[0] - sigma1) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-7 &&
                  fabs(result.stress[2]) < 1.0e-7,
              "首次加载应得到单轴屈服应力和零横向应力");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[0] - ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[1] + 0.5 * ep1) < 1.0e-10 &&
                  fabs(result.history.plastic_strain[2] + 0.5 * ep1) < 1.0e-10,
              "首次加载的等效塑性应变和不可压缩塑性应变应正确");
    history = result.history;

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.06, 200000.0, &ep2,
                                       &sigma2),
                "应能求轴向应变 0.06 对应的塑性状态");
    fill_uniaxial_strain(0.06, ep2, sigma2, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "继续塑性加载更新应成功");
    MAT_CHECK(result.plastic == 1 && ep2 > ep1 &&
                  fabs(result.stress[0] - sigma2) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-10,
              "继续加载应增加塑性应变并保持单轴屈服");
    history = result.history;

    elastic_stress = 200000.0 * 0.0005;
    fill_uniaxial_strain(ep2 + 0.0005, ep2, elastic_stress, 200000.0, 0.3,
                         strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "塑性后弹性卸载更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - elastic_stress) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-7 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "弹性卸载应保持塑性历史并得到线弹性应力");
    MAT_CHECK(memcmp(result.history.plastic_strain,
                     history.plastic_strain,
                     sizeof(result.history.plastic_strain)) == 0,
              "弹性卸载不应改变塑性应变张量");

    fill_uniaxial_strain(ep2, ep2, 0.0, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "卸载到零应力更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0]) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "卸载到零应力后应力和塑性应变应满足解析关系");
    MAT_CHECK(fabs(strain[0] - ep2) < 1.0e-14 &&
                  fabs(strain[1] + 0.5 * ep2) < 1.0e-14,
              "零应力状态应保留轴向塑性伸长和横向塑性收缩");

    fill_uniaxial_strain(0.059, ep2, 200000.0 * (0.059 - ep2), 200000.0, 0.3,
                         strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "再加载弹性段更新应成功");
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - 200000.0 * (0.059 - ep2)) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep2) < 1.0e-12,
              "再加载未超过历史峰值时应保持弹性并恢复应力");

    MAT_REQUIRE(uniaxial_plastic_state(material, 0.07, 200000.0, &ep3,
                                       &sigma3),
                "应能求再加载超过峰值后的塑性状态");
    fill_uniaxial_strain(0.07, ep3, sigma3, 200000.0, 0.3, strain);
    status = ccx_material_solid_update(material, strain, &history, &result,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, "再加载塑性段更新应成功");
    MAT_CHECK(result.plastic == 1 && ep3 > ep2 &&
                  fabs(result.stress[0] - sigma3) < 1.0e-8 &&
                  fabs(result.history.equivalent_plastic_strain - ep3) < 1.0e-10,
              "再加载超过峰值后应重新屈服并增加塑性应变");

    status = ccx_material_solid_update(material, shear_strain, &zero_history,
                                       &shear_result, &error);
    MAT_REQUIRE(status == CCX_OK, "非比例塑性状态更新应成功");
    MAT_REQUIRE(shear_result.plastic == 1, "所选非比例应变应进入塑性");
    h = 1.0e-7;
    for (j = 0; j < 6; ++j) {
        memcpy(perturbed, shear_strain, sizeof(perturbed));
        perturbed[j] += h;
        status = ccx_material_solid_update(material, perturbed, &zero_history,
                                           &plus, &error);
        MAT_REQUIRE(status == CCX_OK, "切线正向扰动更新应成功");
        memcpy(perturbed, shear_strain, sizeof(perturbed));
        perturbed[j] -= h;
        status = ccx_material_solid_update(material, perturbed, &zero_history,
                                           &minus, &error);
        MAT_REQUIRE(status == CCX_OK, "切线反向扰动更新应成功");
        for (i = 0; i < 6; ++i) {
            derivative = (plus.stress[i] - minus.stress[i]) / (2.0 * h);
            tolerance = 1.0e-5 *
                            fmax(1.0, fabs(shear_result.tangent[i * 6 + j])) +
                        1.0e-6;
            MAT_CHECK(fabs(derivative - shear_result.tangent[i * 6 + j]) <
                          tolerance,
                      "J2 一致切线应与应力中心差分一致");
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(shear_result.tangent[i * 6 + j] -
                           shear_result.tangent[j * 6 + i]) <
                          1.0e-6 *
                              fmax(1.0, fabs(shear_result.tangent[i * 6 + j])),
                      "J2 一致切线应对称");
        }
    }
    ccx_model_free(&perfect_model);
    ccx_model_free(&model);
}

/*
 * 测试 Neo-Hooke 超弹性小应变切线极限、应力对称性和有限变形计算。
 */
static void test_material_point_neo_hooke(void)
{
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    double deformation[3][3] = {{1.0, 0.0, 0.0},
                                {0.0, 1.0, 0.0},
                                {0.0, 0.0, 1.0}};
    double stress[6];
    double tangent[36];
    double shear = 100.0;
    double bulk = 2000.0;
    double lambda = bulk - (2.0 / 3.0) * shear;
    double expected;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "H", &error) == CCX_OK,
                "应能创建超弹性材料");
    MAT_REQUIRE(ccx_model_set_hyperelastic_neo_hooke(&model, 0, 50.0, 0.001,
                                                     &error) == CCX_OK,
                "应能定义 Neo-Hooke 参数");
    material = &model.materials[0];
    MAT_CHECK(material->hyperelastic_defined == 1 &&
                  material->elastic_defined == 0 &&
                  material->hyperelastic_model == 1,
              "Neo-Hooke 材料标志应正确");
    status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                          tangent, &error);
    MAT_REQUIRE(status == CCX_OK, "单位变形下 Neo-Hooke 更新应成功");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(stress[i]) < 1.0e-10,
                  "单位变形下 Neo-Hooke 应力应为零");
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (i < 3 && j < 3) {
                expected = (i == j) ? lambda + 2.0 * shear : lambda;
            } else if (i >= 3 && j >= 3) {
                expected = (i == j) ? shear : 0.0;
            } else {
                expected = 0.0;
            }
            MAT_CHECK(fabs(tangent[i * 6 + j] - expected) <
                          1.0e-5 * fmax(1.0, fabs(expected)),
                      "单位变形下 Neo-Hooke 切线应等于小应变各向同性弹性矩阵");
        }
    }
    deformation[0][0] = 1.05;
    deformation[1][1] = 0.98;
    deformation[2][2] = 1.01;
    deformation[0][1] = 0.01;
    status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                          tangent, &error);
    MAT_REQUIRE(status == CCX_OK, "有限变形下 Neo-Hooke 更新应成功");
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(isfinite(stress[i]), "有限变形 Neo-Hooke 应力应为有限数");
    }
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(tangent[i * 6 + j] - tangent[j * 6 + i]) <
                          1.0e-6 * fmax(1.0, fabs(tangent[i * 6 + j])),
                      "Neo-Hooke 材料切线应对称");
        }
    }
    ccx_model_free(&model);
}

/*
 * 解析一个预期失败的输入文本并检查错误信息包含指定关键字。
 * name：测试文件名；text：输入文本；needle：错误信息应包含的子串；
 * description：断言说明。
 */
static void expect_parse_error(const char *name, const char *text,
                               const char *needle, const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case(name, text, &model, &spec, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
              description);
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);
}

/*
 * 测试 *PLASTIC、*HYPERELASTIC、*AMPLITUDE 的解析与输入错误。
 */
static void test_material_parser(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=ISOTROPIC\n200.,0.\n300.,0.1\n";
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1,TIME=STEP TIME\n0.,0.,0.4,1.\n0.7,0.,1.,1.\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, amplitude,
                                "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1",
                                260.0),
                "构造塑性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_valid.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "合法的塑性、振幅和载荷输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_defined == 1 &&
                  model.materials[0].plastic_point_count == 2 &&
                  fabs(model.materials[0].plastic_points[0].yield_stress -
                       200.0) < 1.0e-12 &&
                  fabs(model.materials[0].plastic_points[1].plastic_strain -
                       0.1) < 1.0e-12,
              "*PLASTIC 数据点应正确保存");
    MAT_CHECK(model.amplitude_count == 1 &&
                  model.amplitudes[0].point_count == 4,
              "*AMPLITUDE 数据点应正确保存");
    MAT_CHECK(model.load_count == 4 &&
                  model.loads[0].amplitude_index == 0,
              "*CLOAD,AMPLITUDE 应关联振幅曲线");
    MAT_CHECK(fabs(ccx_model_amplitude_value(&model, 0, 0.2) - 0.5) < 1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 0.55) - 0.5) <
                      1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 0.85) - 0.5) <
                      1.0e-12 &&
                  fabs(ccx_model_amplitude_value(&model, 0, 2.0) - 1.0) <
                      1.0e-12,
              "振幅曲线应在数据点间线性插值并保持端点值");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,MODEL=NEO HOOKE\n"
                                "50.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造超弹性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_hyper.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Neo-Hooke 超弹性输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_defined == 1 &&
                  model.materials[0].elastic_defined == 0 &&
                  fabs(model.materials[0].hyperelastic_c10 - 50.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.001) < 1.0e-15,
              "Neo-Hooke 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(
                    text, sizeof(text), j2_material,
                    "*AMPLITUDE,NAME=AT,TIME=TOTAL TIME\n0.,0.,1.,1.\n",
                    "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=AT", 260.0),
                "构造 TOTAL TIME 振幅输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_amp_total.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "TIME=TOTAL TIME 振幅应解析成功");
    MAT_CHECK(model.amplitude_count == 1 &&
                  model.amplitudes[0].point_count == 2 &&
                  model.loads[0].amplitude_index == 0,
              "TOTAL TIME 振幅应正确保存并关联载荷");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
             "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
             "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.\n300.,0.1\n"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
             "*AMPLITUDE,NAME=A1\n0.,0.,1.,1.\n"
             "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n"
             "1,2,3\n4,3,3\n5,2,2\n"
             "*STEP\n*STATIC\n0.05,1.,1e-6,0.05\n"
             "*DLOAD,AMPLITUDE=A1\n1,P2,10.\n*END STEP\n");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_dload_amp.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "*DLOAD,AMPLITUDE 应解析成功");
    MAT_CHECK(model.dload_count == 1 &&
                  model.dloads[0].amplitude_index == 0,
              "*DLOAD 应正确关联振幅曲线");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*PLASTIC\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造无弹性塑性输入失败");
    expect_parse_error("mat_err_plastic_no_elastic.inp", text, "*ELASTIC",
                       "缺少 *ELASTIC 的 *PLASTIC 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造随动硬化输入失败");
    expect_parse_error("mat_err_kinematic.inp", text, "ISOTROPIC",
                       "未支持的塑性硬化类型应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,300.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度塑性输入失败");
    expect_parse_error("mat_err_plastic_temp.inp", text, "温度",
                       "温度相关塑性数据应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.01\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造非零初始塑性应变输入失败");
    expect_parse_error("mat_err_plastic_first_strain.inp", text, "第一个",
                       "塑性曲线首点应变非零应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.\n300.,0.05\n310.,0.05\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造非递增塑性应变输入失败");
    expect_parse_error("mat_err_plastic_order.inp", text, "递增",
                       "塑性应变非严格递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n300.,0.\n200.,0.05\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造软化塑性输入失败");
    expect_parse_error("mat_err_plastic_softening.inp", text, "软化",
                       "软化塑性曲线应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n3.4,2.1,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造 Ogden 超弹性输入失败");
    expect_parse_error("mat_err_ogden.inp", text, "NEO HOOKE",
                       "未支持的超弹性模型应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造零 D1 超弹性输入失败");
    expect_parse_error("mat_err_bad_d1.inp", text, "D1",
                       "非正 D1 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造混合弹性超弹性输入失败");
    expect_parse_error("mat_err_elastic_hyper.inp", text, "HYPERELASTIC",
                       "同一材料混合 *ELASTIC 与 *HYPERELASTIC 应报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001,300.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造温度超弹性输入失败");
    expect_parse_error("mat_err_hyper_temp.inp", text, "温度",
                       "温度相关超弹性数据应明确报错");

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material,
                                "*AMPLITUDE,NAME=A1\n0.,0.,0.,1.\n", "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1", 260.0),
                "构造非递增振幅输入失败");
    expect_parse_error("mat_err_amp_order.inp", text, "递增",
                       "振幅时间非严格递增应明确报错");

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material, "",
                                "", "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1",
                                260.0),
                "构造未知振幅引用输入失败");
    expect_parse_error("mat_err_amp_missing.inp", text, "振幅",
                       "引用未定义振幅应明确报错");

    /* 将振幅加到纯弹性模型后运行线性静力。 */
    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material,
                                amplitude, "", "0.05,1.,1e-6,0.05",
                                ",AMPLITUDE=A1", 260.0),
                "构造纯弹性振幅输入失败");
    status = run_mat_case("mat_err_amp_elastic.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "AMPLITUDE") != NULL,
              "线弹性静力遇到 *AMPLITUDE 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n"
                                "50.,0.001\n",
                                "", "", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造未启用 NLGEOM 的超弹性输入失败");
    status = run_mat_case("mat_err_hyper_no_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "NLGEOM") != NULL,
              "*HYPERELASTIC 未启用 NLGEOM 应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0,0\n2,1,0,0\n"
             "*ELEMENT,TYPE=T3D2,ELSET=EALL\n1,1,2\n"
             "%s"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,3\n2,2,3\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n",
             j2_material);
    status = run_mat_case("mat_err_plastic_truss.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "三维实体") != NULL,
              "塑性材料用于桁架应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    snprintf(text, sizeof(text),
             "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
             "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n"
             "%s"
             "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
             "*BOUNDARY\n1,1,2\n4,1,1\n"
             "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n",
             j2_material);
    status = run_mat_case("mat_err_plastic_plane.inp", text, &model, &spec,
                          &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "二维实体") != NULL,
              "材料非线性用于二维实体应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

}

/*
 * 检查单立方体 J2 塑性单调加载结果的位移、反力、应力和塑性状态。
 * result：已收敛结果。
 */
static void check_plastic_cube_peak(const CcxStaticResult *result)
{
    double reaction_sum = 0.0;
    double expected_ep = 0.06;
    double expected_sigma = 260.0;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int ip;
    int c;
    int i;

    MAT_CHECK(result->is_nonlinear == 1 &&
                  result->is_material_nonlinear == 1,
              "塑性立方体应标记材料非线性");
    MAT_CHECK(fabs(result->displacements[3] - 0.0613) < 1.0e-8,
              "峰值轴向位移应为 0.0613");
    MAT_CHECK(fabs(result->displacements[7] + 0.03039) < 1.0e-8 &&
                  fabs(result->displacements[14] + 0.03039) < 1.0e-8,
              "峰值横向位移应为 -0.03039");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result->reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "固定面 x 向反力总和应平衡 260 的拉力");
    MAT_CHECK(result->element_ip_count[0] == 8,
              "C3D8 应有 8 个积分点");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result->element_stress[ip * 6] - expected_sigma) <
                      1.0e-5,
                  "每个积分点轴向应力应为 260");
        MAT_CHECK(fabs(result->element_stress[ip * 6 + 1]) < 1.0e-5 &&
                      fabs(result->element_stress[ip * 6 + 2]) < 1.0e-5,
                  "单轴应力状态横向应力应为零");
        MAT_CHECK(fabs(result->element_equivalent_plastic_strain[ip] -
                       expected_ep) < 1.0e-7,
                  "每个积分点等效塑性应变应与解析值一致");
        MAT_CHECK(fabs(result->element_plastic_strain[ip * 6] - expected_ep) <
                      1.0e-7 &&
                      fabs(result->element_plastic_strain[ip * 6 + 1] +
                           0.5 * expected_ep) < 1.0e-7 &&
                      fabs(result->element_plastic_strain[ip * 6 + 2] +
                           0.5 * expected_ep) < 1.0e-7,
                  "每个积分点塑性应变张量应满足不可压缩单轴塑性");
        for (c = 3; c < 6; ++c) {
            MAT_CHECK(fabs(result->element_plastic_strain[ip * 6 + c]) <
                          1.0e-8,
                      "单轴塑性状态的剪切塑性应变应为零");
        }
    }
}

/*
 * 测试小应变 J2 塑性立方体的单调加载、卸载和再加载以及结果文件输出。
 */
static void test_plastic_cube_cycle(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const unload_amplitude =
        "*AMPLITUDE,NAME=A2\n0.,0.,0.4,1.\n0.7,0.,1.,0.\n";
    static const char *const cycle_amplitude =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.\n0.7,0.,1.,1.\n";
    char text[8192];
    char base[1024];
    char path[1200];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double expected_ep = 0.06;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造单调塑性立方体输入失败");
    status = run_mat_case("mat_plastic_monotonic.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "单调塑性立方体应求解成功");
    check_plastic_cube_peak(&result);
    MAT_CHECK(result.increment_count >= 10 &&
                  result.iteration_count > 0 &&
                  result.max_free_residual < 1.0e-6,
              "单调塑性求解应完成多个增量并满足残差要求");
    snprintf(base, sizeof(base), "%s/mat_plastic_out", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_CHECK(status == CCX_OK, "材料非线性结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements"),
              "材料非线性 DAT 应包含位移表");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, "DISP"),
              "材料非线性 FRD 应包含位移结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material,
                                unload_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A2", 260.0),
                "构造卸载塑性立方体输入失败");
    status = run_mat_case("mat_plastic_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "塑性立方体卸载应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.06) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.03) < 1.0e-7,
              "卸载到零载荷后应保留轴向 0.06 和横向 -0.03 的残余变形");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum) < 1.0e-5,
              "卸载后固定面反力总和应为零");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6]) < 1.0e-5 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           expected_ep) < 1.0e-7,
                  "卸载后应力应接近零且塑性应变保持峰值");
    }
    MAT_CHECK(result.increment_count >= 14 &&
                  result.max_free_residual < 1.0e-6,
              "振幅转折点不应被跳过且卸载解应满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material,
                                cycle_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=A1", 260.0),
                "构造加载-卸载-再加载塑性输入失败");
    status = run_mat_case("mat_plastic_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "塑性立方体加载-卸载-再加载应求解成功");
    check_plastic_cube_peak(&result);
    MAT_CHECK(result.increment_count >= 14 &&
                  result.max_free_residual < 1.0e-6,
              "循环载荷求解应经过全部振幅转折点并满足残差要求");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试启用 NLGEOM 时总拉格朗日 J2 塑性立方体的收敛和结果。
 */
static void test_plastic_cube_nlgeom(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum = 0.0;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", ",NLGEOM",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造大变形塑性立方体输入失败");
    status = run_mat_case("mat_plastic_cube_nlgeom.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "大变形塑性立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "大变形塑性结果应标记非线性并满足残差要求");
    MAT_CHECK(fabs(result.displacements[3] - 0.04814002) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.02470652) < 1.0e-6,
              "大变形塑性位移应与试算基线一致");
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "大变形塑性固定面反力总和应平衡 260 的拉力");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(result.element_stress[ip * 6] > 260.0 &&
                      fabs(result.element_stress[ip * 6 + 1]) < 1.0e-5 &&
                      result.element_equivalent_plastic_strain[ip] > 0.04,
                  "大变形塑性积分点应给出正塑性应变和单轴 Cauchy 应力");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 Neo-Hooke 超弹性立方体的小变形线弹性极限和有限变形结果。
 */
static void test_hyperelastic_cube(void)
{
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double shear = 100.0;
    double bulk = 2000.0;
    double young = 9.0 * bulk * shear / (3.0 * bulk + shear);
    double poisson = (3.0 * bulk - 2.0 * shear) /
                     (2.0 * (3.0 * bulk + shear));
    double small_load = 0.001;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", small_load),
                "构造小载荷超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_small.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "小载荷 Neo-Hooke 立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - small_load / young) <=
                  1.0e-5 * (small_load / young),
              "小载荷 Neo-Hooke 轴向位移应与等效线弹性一致");
    MAT_CHECK(fabs(result.displacements[7] + poisson * small_load / young) <=
                  1.0e-5 * (poisson * small_load / young),
              "小载荷 Neo-Hooke 横向位移应与等效线弹性泊松收缩一致");
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-14,
              "超弹性结果应标记材料非线性且无塑性应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造有限变形超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_large.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "有限变形 Neo-Hooke 立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.07266893) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.03274844) < 1.0e-6,
              "有限变形 Neo-Hooke 位移应与试算基线一致");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 20.0) < 1.0e-5 &&
                  result.max_free_residual < 1.0e-6,
              "有限变形超弹性反力应平衡外载荷并满足残差要求");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] - 21.37721) < 1.0e-4 &&
                      fabs(result.element_stress[ip * 6 + 1]) < 1.0e-5,
                  "有限变形超弹性积分点 Cauchy 应力应与试算基线一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 运行全部阶段6材料非线性测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_mat_workdir = argv[1];
    }
    test_material_point_j2();
    test_material_point_neo_hooke();
    test_material_parser();
    test_plastic_cube_cycle();
    test_plastic_cube_nlgeom();
    test_hyperelastic_cube();
    if (g_mat_failures == 0) {
        printf("材料非线性测试通过：%d 项检查\n", g_mat_checks);
    } else {
        printf("材料非线性测试失败：%d/%d 项检查未通过\n",
               g_mat_failures, g_mat_checks);
    }
    return g_mat_failures == 0 ? 0 : 1;
}
