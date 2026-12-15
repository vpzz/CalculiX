#include "analysis.h"
#include "input.h"
#include "material.h"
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
 * 读取 FRD 文件中最后一次出现的标量节点结果块。
 * path：文件路径；block：块名；model：模型；values：输出 node_count 数组。
 * 返回值：找到并读取成功返回 1，否则返回 0。
 */
static int read_frd_last_scalar_block(const char *path, const char *block,
                                      const CcxModel *model, double *values)
{
    FILE *file = fopen(path, "r");
    char line[1024];
    int in_block = 0;
    int found = 0;
    size_t i;

    if (file == NULL) {
        return 0;
    }
    memset(values, 0, (size_t)model->node_count * sizeof(*values));
    while (fgets(line, sizeof(line), file) != NULL) {
        if (strncmp(line, " -4", 3) == 0) {
            char name[32];
            if (sscanf(line + 3, "%31s", name) == 1 &&
                strcmp(name, block) == 0) {
                in_block = 1;
                found = 1;
            } else {
                in_block = 0;
            }
            continue;
        }
        if (in_block && strncmp(line, " -3", 3) == 0) {
            in_block = 0;
            continue;
        }
        if (in_block && strncmp(line, " -1", 3) == 0) {
            long node_id = strtol(line + 3, NULL, 10);
            char field[16];
            double value;
            memcpy(field, line + 13, 12);
            field[12] = '\0';
            value = strtod(field, NULL);
            for (i = 0; i < (size_t)model->node_count; ++i) {
                if (model->nodes[i].id == (ccx_int)node_id) {
                    values[i] = value;
                    break;
                }
            }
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
 * 把已构造的 C3D8 立方体输入中的单元类型改为 C3D8R。
 * text：输入文本；size：缓冲区大小。
 * 返回值：成功替换返回 1，找不到单元行或空间不足返回 0。
 */
static int switch_cube_to_c3d8r(char *text, size_t size)
{
    const char *old_text = "*ELEMENT,TYPE=C3D8,ELSET=EALL\n";
    const char *new_text = "*ELEMENT,TYPE=C3D8R,ELSET=EALL\n";
    char *position = strstr(text, old_text);
    size_t old_length = strlen(old_text);
    size_t new_length = strlen(new_text);
    size_t tail_length;

    if (position == NULL || new_length <= old_length) {
        return 0;
    }
    tail_length = strlen(position + old_length) + 1;
    if ((size_t)(position - text) + new_length + tail_length > size) {
        return 0;
    }
    memmove(position + new_length, position + old_length, tail_length);
    memcpy(position, new_text, new_length);
    return 1;
}

/*
 * 把立方体输入中的 *STATIC 关键字替换为 *STATIC,DIRECT。
 * text：输入文本；size：缓冲区大小。
 * 返回值：成功替换返回 1，找不到关键字或空间不足返回 0。
 */
static int switch_cube_static_direct(char *text, size_t size)
{
    const char *old_text = "*STATIC\n";
    const char *new_text = "*STATIC,DIRECT\n";
    char *position = strstr(text, old_text);
    size_t old_length = strlen(old_text);
    size_t new_length = strlen(new_text);
    size_t tail_length;

    if (position == NULL || new_length <= old_length) {
        return 0;
    }
    tail_length = strlen(position + old_length) + 1;
    if ((size_t)(position - text) + new_length + tail_length > size) {
        return 0;
    }
    memmove(position + new_length, position + old_length, tail_length);
    memcpy(position, new_text, new_length);
    return 1;
}

/*
 * 在立方体输入的 *NODE PRINT 之前插入一段分析步内关键字文本。
 * text：输入文本；size：缓冲区大小；block：待插入的关键字和结尾换行文本。
 * 返回值：成功插入返回 1，找不到插入点或空间不足返回 0。
 */
static int insert_cube_step_block(char *text, size_t size,
                                  const char *block)
{
    const char *needle = "*NODE PRINT,NSET=NALL\n";
    char *position = strstr(text, needle);
    size_t block_length = strlen(block);
    size_t text_length = strlen(text);

    if (position == NULL || text_length + block_length >= size) {
        return 0;
    }
    memmove(position + block_length, position,
            text_length - (size_t)(position - text) + 1);
    memcpy(position, block, block_length);
    return 1;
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
 * 测试 Mooney-Rivlin、Yeoh 和 Arruda-Boyce 材料在单位变形处的线弹性切线和
 * 有限变形应力计算。
 */
static void test_material_point_hyperelastic_models(void)
{
    struct HyperCase {
        int model;
        double parameters[6];
        int count;
        const char *name;
    };
    static const struct HyperCase cases[] = {
        {1, {50.0, 0.001, 0.0, 0.0, 0.0, 0.0}, 2, "Neo-Hooke"},
        {2, {30.0, 20.0, 0.001, 0.0, 0.0, 0.0}, 3, "Mooney-Rivlin"},
        {3, {50.0, 10.0, 5.0, 0.001, 0.002, 0.003}, 6, "Yeoh"},
        {4, {100.0, 1000.0, 0.001, 0.0, 0.0, 0.0}, 3, "Arruda-Boyce"}
    };
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    double deformation[3][3] = {{1.0, 0.0, 0.0},
                                {0.0, 1.0, 0.0},
                                {0.0, 0.0, 1.0}};
    double shear = 100.0;
    double bulk = 2000.0;
    double lambda = bulk - (2.0 / 3.0) * shear;
    double stress[6];
    double tangent[36];
    double expected;
    size_t c;
    int i;
    int j;
    int status;

    for (c = 0; c < sizeof(cases) / sizeof(cases[0]); ++c) {
        ccx_error_init(&error);
        ccx_model_init(&model);
        MAT_REQUIRE(ccx_model_add_material(&model, "H", &error) == CCX_OK,
                    "应能创建超弹性材料");
        status = ccx_model_set_hyperelastic(&model, 0, cases[c].model,
                                            cases[c].parameters,
                                            cases[c].count, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        material = &model.materials[0];
        status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                              tangent, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 6; ++i) {
            MAT_CHECK(fabs(stress[i]) < 1.0e-10,
                      "单位变形下超弹性应力应为零");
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
                              5.0e-5 * fmax(1.0, fabs(expected)),
                          "单位变形切线应等于初始线弹性矩阵");
            }
        }
        deformation[0][0] = 1.05;
        deformation[1][1] = 0.98;
        deformation[2][2] = 1.01;
        deformation[0][1] = 0.01;
        deformation[1][0] = 0.01;
        status = ccx_neo_hooke_stress_tangent(material, deformation, stress,
                                              tangent, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (i = 0; i < 6; ++i) {
            MAT_CHECK(isfinite(stress[i]),
                      "有限变形超弹性应力应为有限数");
        }
        for (i = 0; i < 6; ++i) {
            for (j = i + 1; j < 6; ++j) {
                MAT_CHECK(fabs(tangent[i * 6 + j] - tangent[j * 6 + i]) <
                              1.0e-6 *
                                  fmax(1.0, fabs(tangent[i * 6 + j])),
                          "超弹性材料切线应对称");
            }
        }
        deformation[0][0] = 1.0;
        deformation[1][1] = 1.0;
        deformation[2][2] = 1.0;
        deformation[0][1] = 0.0;
        deformation[1][0] = 0.0;
        ccx_model_free(&model);
    }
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

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,MOONEY-RIVLIN\n"
                                "30.,20.,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Mooney-Rivlin 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_mooney.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Mooney-Rivlin 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 2 &&
                  fabs(model.materials[0].hyperelastic_c10 - 30.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_c01 - 20.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.002) < 1.0e-15,
              "Mooney-Rivlin 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,YEOH\n"
                                "50.,10.,5.,0.001,0.002,0.003\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Yeoh 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_yeoh.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Yeoh 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 3 &&
                  fabs(model.materials[0].hyperelastic_c20 - 10.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_c30 - 5.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d3 - 0.003) < 1.0e-15,
              "Yeoh 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,ARRUDA-BOYCE\n"
                                "100.,1000.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 Arruda-Boyce 解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_arruda.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Arruda-Boyce 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 4 &&
                  fabs(model.materials[0].hyperelastic_mu - 100.0) < 1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_lambda_m - 1000.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d1 - 0.001) < 1.0e-15,
              "Arruda-Boyce 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=1\n"
                                "30.,20.,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造一阶多项式超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_poly1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "一阶 POLYNOMIAL 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 2,
              "一阶 POLYNOMIAL 应等价于 Mooney-Rivlin");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
                                "30.,20.,1.,1.,1.,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶多项式超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_poly2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 POLYNOMIAL 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 6 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_poly_c[0] - 30.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[1] - 20.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[2] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[3] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[4] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[0] - 0.001) <
                      1.0e-15 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 POLYNOMIAL 系数和 D 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
                                "3.4,2.1,0.001\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造一阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "一阶 OGDEN 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 1 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[0] - 3.4) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[0] - 2.1) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[0] - 0.001) <
                      1.0e-15,
              "一阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=2\n"
                                "3.4,2.1,0.5,3.0,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 OGDEN 输入应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[1] - 0.5) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[1] - 3.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=3\n"
                                "3.4,2.1,0.5,3.0,0.2,4.0,0.001,0.002\n"
                                "0.003\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造三阶 Ogden 超弹性输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_ogden3.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "三阶 OGDEN 两行数据应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 5 &&
                  model.materials[0].hyperelastic_order == 3 &&
                  fabs(model.materials[0].hyperelastic_ogden_mu[2] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_ogden_alpha[2] - 4.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[2] - 0.003) <
                      1.0e-15,
              "三阶 OGDEN 参数应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                "*MATERIAL,NAME=M\n"
                                "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
                                "30.,1.,0.001,0.002\n",
                                "", ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造二阶减缩多项式输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_reduced2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "二阶 REDUCED POLYNOMIAL 应解析成功");
    MAT_CHECK(model.materials[0].hyperelastic_model == 7 &&
                  model.materials[0].hyperelastic_order == 2 &&
                  fabs(model.materials[0].hyperelastic_poly_c[0] - 30.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_poly_c[2] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperelastic_d[1] - 0.002) <
                      1.0e-15,
              "二阶 REDUCED POLYNOMIAL 系数应正确保存");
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
             "*PLASTIC,HARDENING=USER\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造 USER 硬化输入失败");
    expect_parse_error("mat_err_user_hardening.inp", text, "不支持",
                       "未支持的 USER 塑性硬化应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n"
             "150.,0.,-10.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度顺序错误的塑性输入失败");
    expect_parse_error("mat_err_plastic_temp.inp", text, "温度",
                       "温度相关塑性数据温度非递增应明确报错");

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
                "构造零 D1 Ogden 超弹性输入失败");
    expect_parse_error("mat_err_ogden_d.inp", text, "Ogden",
                       "零 D1 的 Ogden 模型应明确报错");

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

    {
        static const char *const other_materials[] = {
            "*MATERIAL,NAME=M\n*HYPERELASTIC,MOONEY-RIVLIN\n"
            "30.,20.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,YEOH\n"
            "50.,10.,5.,0.001,0.002,0.003\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,ARRUDA-BOYCE\n"
            "100.,1000.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
            "100.,2.,0.001\n",
            "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
            "30.,20.,0.,0.,0.,0.001,0.002\n",
            "*MATERIAL,NAME=M\n"
            "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
            "50.,0.,0.001,0.002\n"
        };
        size_t m;

        for (m = 0; m < sizeof(other_materials) /
                            sizeof(other_materials[0]); ++m) {
            MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                        other_materials[m], "",
                                        ",NLGEOM", "0.1,1.,1e-6,0.1", "",
                                        small_load),
                        "构造扩展超弹性小载荷输入失败");
            status = run_mat_case("mat_hyper_other_small.inp", text, &model,
                                  &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK,
                        "扩展超弹性小载荷立方体应求解成功");
            MAT_CHECK(fabs(result.displacements[3] - small_load / young) <=
                          2.0e-5 * (small_load / young),
                      "扩展超弹性小载荷位移应与等效线弹性一致");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 构造随动或混合硬化的材料记录并校验硬化曲线数据。
 * model：输出模型；combined：非零表示混合硬化（使用 200→400 随动曲线和
 * 200→300 各向同性曲线），零表示随动硬化（200→300 曲线）；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int build_hardening_material(CcxModel *model, int combined,
                                    CcxError *error)
{
    int status;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic(model, 0, 200000.0, 0.3, error);
    }
    if (status == CCX_OK) {
        status = ccx_model_set_plastic_hardening(
            model, 0,
            combined ? CCX_PLASTIC_HARDENING_COMBINED
                     : CCX_PLASTIC_HARDENING_KINEMATIC,
            error);
    }
    if (status == CCX_OK) {
        status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0, error);
    }
    if (status == CCX_OK) {
        if (combined) {
            status = ccx_model_add_plastic_point(model, 0, 400.0, 0.1,
                                                error);
        } else {
            status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                error);
        }
    }
    if (status == CCX_OK && combined) {
        status = ccx_model_add_cyclic_point(model, 0, 200.0, 0.0, error);
    }
    if (status == CCX_OK && combined) {
        status = ccx_model_add_cyclic_point(model, 0, 300.0, 0.1, error);
    }
    return status;
}

/*
 * 测试 J2 随动和混合硬化材料点的单轴循环加载解析解、背应力和切线。
 * 随动硬化使用 R=200、H=1000；混合硬化使用随动斜率 2000 和各向同性
 * 斜率 1000；两者均与分段解析状态逐步比较。
 */
static void test_material_point_kinematic_combined(void)
{
    static const double kinematic_stresses[] = {
        0.0, 100.0, 190.0, 210.0, 260.0, 250.0, 200.0,
        -100.0, -160.0, -260.0, 0.0};
    static const double combined_stresses[] = {
        0.0, 100.0, 190.0, 210.0, 260.0, 250.0, 0.0,
        -100.0, -170.0, -190.0, -220.0, -260.0, 0.0};
    CcxModel model;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    double strain[6];
    double p = 0.0;
    double ep = 0.0;
    double back = 0.0;
    double radius;
    double relative;
    double increment;
    double h;
    double perturbed[6];
    CcxMaterialPointResult plus_result;
    CcxMaterialPointResult minus_result;
    double derivative;
    int combined;
    int case_index;
    size_t index;
    size_t count;
    int i;
    int j;
    int status;

    for (case_index = 0; case_index < 2; ++case_index) {
        const double *stresses;

        combined = case_index;
        if (combined) {
            stresses = combined_stresses;
            count = sizeof(combined_stresses) /
                    sizeof(combined_stresses[0]);
        } else {
            stresses = kinematic_stresses;
            count = sizeof(kinematic_stresses) /
                    sizeof(kinematic_stresses[0]);
        }
        ccx_error_init(&error);
        MAT_REQUIRE(build_hardening_material(&model, combined, &error) ==
                        CCX_OK,
                    "构造随动或混合硬化材料失败");
        material = &model.materials[0];
        MAT_CHECK(material->plastic_hardening ==
                      (combined ? CCX_PLASTIC_HARDENING_COMBINED
                                : CCX_PLASTIC_HARDENING_KINEMATIC),
                  "材料应保存正确的硬化类型标志");
        ccx_material_history_init(&zero_history);
        history = zero_history;
        p = 0.0;
        ep = 0.0;
        back = 0.0;
        for (index = 0; index < count; ++index) {
            double sigma = stresses[index];
            double expected_ep = ep;
            double expected_p = p;
            double expected_back = back;
            int expected_plastic = 0;

            if (combined) {
                radius = 200.0 + 1000.0 * ep;
                relative = sigma - back;
                if (fabs(relative) > radius + 1.0e-12) {
                    if (relative > 0.0) {
                        increment = (sigma - back - radius) / 3000.0;
                        p += increment;
                        ep += increment;
                        back += 2000.0 * increment;
                    } else {
                        increment = (sigma - back + radius) / 3000.0;
                        p += increment;
                        ep -= increment;
                        back += 2000.0 * increment;
                    }
                    expected_plastic = 1;
                }
            } else {
                radius = 200.0;
                relative = sigma - back;
                if (fabs(relative) > radius + 1.0e-12) {
                    if (relative > 0.0) {
                        increment = (sigma - back - radius) / 1000.0;
                        p += increment;
                        ep += increment;
                        back += 1000.0 * increment;
                    } else {
                        increment = (sigma - back + radius) / 1000.0;
                        p += increment;
                        ep -= increment;
                        back += 1000.0 * increment;
                    }
                    expected_plastic = 1;
                }
            }
            expected_ep = ep;
            expected_p = p;
            expected_back = back;
            memset(strain, 0, sizeof(strain));
            strain[0] = sigma / 200000.0 + p;
            strain[1] = -0.3 * sigma / 200000.0 - 0.5 * p;
            strain[2] = strain[1];
            status = ccx_material_solid_update(material, strain, &history,
                                               &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.plastic == expected_plastic,
                      "随动/混合硬化的塑性标志应与解析状态一致");
            MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-7 &&
                          fabs(result.stress[1]) < 1.0e-6 &&
                          fabs(result.stress[2]) < 1.0e-6,
                      "随动/混合硬化的单轴应力应与解析解一致");
            MAT_CHECK(fabs(result.history.plastic_strain[0] - expected_p) <
                          1.0e-8 &&
                          fabs(result.history.plastic_strain[1] +
                               0.5 * expected_p) < 1.0e-8 &&
                          fabs(result.history.equivalent_plastic_strain -
                               expected_ep) < 1.0e-8,
                      "随动/混合硬化的塑性应变和累积塑性应变应与解析解一致");
            MAT_CHECK(fabs(result.history.back_stress[0] -
                           (2.0 / 3.0) * expected_back) < 1.0e-6 &&
                          fabs(result.history.back_stress[1] +
                               (1.0 / 3.0) * expected_back) < 1.0e-6 &&
                          fabs(result.history.back_stress[2] +
                               (1.0 / 3.0) * expected_back) < 1.0e-6,
                      "随动/混合硬化的背应力张量应与解析轴向背应力一致");
            if (expected_plastic) {
                for (i = 0; i < 6; ++i) {
                    for (j = i + 1; j < 6; ++j) {
                        MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                                       result.tangent[j * 6 + i]) <
                                      1.0e-4 *
                                          fmax(1.0,
                                               fabs(result.tangent[i * 6 + j])),
                                  "随动/混合硬化切线应对称");
                    }
                }
            }
            if (expected_plastic && index == 4) {
                h = 1.0e-6;
                for (j = 0; j < 6; ++j) {
                    memcpy(perturbed, strain, sizeof(perturbed));
                    perturbed[j] += h;
                    status = ccx_material_solid_update(
                        material, perturbed, &history, &plus_result,
                        &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    memcpy(perturbed, strain, sizeof(perturbed));
                    perturbed[j] -= h;
                    status = ccx_material_solid_update(
                        material, perturbed, &history, &minus_result,
                        &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    for (i = 0; i < 6; ++i) {
                        derivative =
                            (plus_result.stress[i] -
                             minus_result.stress[i]) /
                            (2.0 * h);
                        MAT_CHECK(fabs(derivative -
                                       result.tangent[i * 6 + j]) <
                                      1.0e-3 *
                                          fmax(1.0,
                                               fabs(result.tangent[i * 6 + j])),
                                  "随动/混合硬化切线应与应力中心差分一致");
                    }
                }
            }
            history = result.history;
        }
        ccx_model_free(&model);
    }
}

/*
 * 测试随动和混合硬化关键字解析、合法曲线保存及错误输入拒绝。
 */
static void test_hardening_parser_extensions(void)
{
    static const char *const kinematic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
        "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), kinematic_material, "",
                                "", "0.05,1.,1e-6,0.05", "", 260.0),
                "构造随动硬化输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_kinematic_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "随动硬化输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_hardening ==
                  CCX_PLASTIC_HARDENING_KINEMATIC &&
                  model.materials[0].plastic_point_count == 2 &&
                  model.materials[0].cyclic_point_count == 0,
              "随动硬化类型和曲线数据应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "",
                                "", "0.05,1.,1e-6,0.05", "", 260.0),
                "构造混合硬化输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_combined_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "混合硬化输入应解析成功");
    MAT_CHECK(model.materials[0].plastic_hardening ==
                  CCX_PLASTIC_HARDENING_COMBINED &&
                  model.materials[0].plastic_point_count == 2 &&
                  model.materials[0].cyclic_point_count == 2 &&
                  fabs(model.materials[0].cyclic_points[1].yield_stress -
                       300.0) < 1.0e-12 &&
                  fabs(model.materials[0].cyclic_points[1].plastic_strain -
                       0.1) < 1.0e-12,
              "混合硬化的随动和各向同性曲线应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=JOHNSON COOK\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造 Johnson-Cook 硬化输入失败");
    expect_parse_error("mat_err_johnson_cook.inp", text, "不支持",
                       "Johnson-Cook 硬化应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造缺少循环曲线的混合硬化输入失败");
    expect_parse_error("mat_err_combined_no_cyclic.inp", text,
                       "CYCLIC HARDENING",
                       "混合硬化缺少 *CYCLIC HARDENING 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=ISOTROPIC\n200.,0.\n"
             "*CYCLIC HARDENING\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造各向同性硬化附循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_iso.inp", text, "CYCLIC HARDENING",
                       "*CYCLIC HARDENING 用于各向同性硬化应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1,0.\n"
             "200.,0.,-10.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度顺序错误的循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_temp.inp", text, "温度",
                       "温度相关 *CYCLIC HARDENING 温度非递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n300.,0.\n200.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造软化循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_softening.inp", text, "软化",
                       "软化 *CYCLIC HARDENING 曲线应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.\n"
             "*CYCLIC HARDENING\n200.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造重复循环曲线输入失败");
    expect_parse_error("mat_err_cyclic_dup.inp", text, "重复",
                       "重复 *CYCLIC HARDENING 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=4\n"
             "1.,2.,1.,2.,1.,2.,0.001,0.002,0.003\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造四阶 Ogden 输入失败");
    expect_parse_error("mat_err_ogden_n4.inp", text, "N 必须",
                       "超过三阶的 Ogden 模型应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,OGDEN,N=1\n"
             "3.0,0.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造零指数 Ogden 输入失败");
    expect_parse_error("mat_err_ogden_alpha.inp", text, "α",
                       "Ogden 零指数应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
             "30.,20.,1.,1.,1.,0.001,0.002,300.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造温度相关多项式输入失败");
    expect_parse_error("mat_err_poly_temp.inp", text, "温度",
                       "温度相关二阶多项式数据应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,POLYNOMIAL,N=2\n"
             "30.,20.,1.,1.,1.,0.001\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造数据不足的二阶多项式输入失败");
    expect_parse_error("mat_err_poly_short.inp", text, "数据",
                       "二阶多项式数据不足应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n"
             "*HYPERELASTIC,REDUCED POLYNOMIAL,N=2\n"
             "30.,1.,0.001,-0.002\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", ",NLGEOM",
                                "", "", 20.0),
                "构造负 D2 减缩多项式输入失败");
    expect_parse_error("mat_err_reduced_d2.inp", text, "D_2",
                       "非正减缩多项式 D2 应明确报错");
}

/*
 * 测试随动和混合硬化立方体的整体非线性静力求解与结果。
 */
static void test_plastic_cube_hardening(void)
{
    static const char *const kinematic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
        "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
    static const char *const reverse_amplitude =
        "*AMPLITUDE,NAME=AK\n0.,0.,0.4,1.,0.6,0.,0.8,-1.,1.,-1.\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int ip;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), kinematic_material,
                                reverse_amplitude, "",
                                "0.05,1.,1e-6,0.05", ",AMPLITUDE=AK", 260.0),
                "构造随动硬化循环立方体输入失败");
    status = run_mat_case("mat_kinematic_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.displacements[3] + 0.0613) < 1.0e-6 &&
                  fabs(result.displacements[7] - 0.03039) < 1.0e-6,
              "随动硬化反向加载后的位移应符合解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum - 260.0) < 1.0e-4 &&
                  result.max_free_residual < 1.0e-6,
              "随动硬化反向加载反力应平衡 -260 载荷并满足残差");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] + 260.0) < 1.0e-4 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           0.18) < 1.0e-5 &&
                      fabs(result.element_plastic_strain[ip * 6] + 0.06) <
                          1.0e-5,
                  "随动硬化积分点应给出反向应力和累积塑性应变 0.18");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造混合硬化单调立方体输入失败");
    status = run_mat_case("mat_combined_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  fabs(result.displacements[3] - 0.0213) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.01039) < 1.0e-6,
              "混合硬化单调加载位移应符合解析解");
    for (ip = 0; ip < 8; ++ip) {
        MAT_CHECK(fabs(result.element_stress[ip * 6] - 260.0) < 1.0e-4 &&
                      fabs(result.element_equivalent_plastic_strain[ip] -
                           0.02) < 1.0e-5,
                  "混合硬化积分点应给出应力 260 和塑性应变 0.02");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *EL PRINT 的 PEEQ 输出请求及 .dat 等效塑性应变块。
 */
static void test_peeq_print(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const old_block =
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const new_block =
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n";
    char text[8192];
    char base[1024];
    char path[1200];
    char *position;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造 PEEQ 输出输入失败");
    position = strstr(text, old_block);
    MAT_REQUIRE(position != NULL, "应能找到原 EL PRINT 块");
    memmove(position + strlen(new_block),
            position + strlen(old_block),
            strlen(position + strlen(old_block)) + 1);
    memcpy(position, new_block, strlen(new_block));
    status = run_mat_case("mat_peeq_print.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "PEEQ 打印算例应求解成功");
    MAT_CHECK(spec.el_print_peeq == 1, "应解析 *EL PRINT 的 PEEQ 请求");
    snprintf(base, sizeof(base), "%s/mat_peeq_out", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, "PEEQ 结果文件应能写出");
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "DAT 应包含等效塑性应变块");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 *EL FILE,PEEQ 的 FRD 标量块：塑性立方体节点值与结果数组一致，
 * 线性弹性立方体输出零。
 */
static void test_peeq_file_output(void)
{
    static const char *const plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const old_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E\n*END STEP\n";
    static const char *const plastic_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*EL FILE\nS,E,PEEQ\n*END STEP\n";
    static const char *const linear_tail =
        "*NODE PRINT,NSET=NALL\nU,RF\n*NODE FILE\nU\n"
        "*EL FILE\nPEEQ\n*END STEP\n";
    char text[8192];
    char base[1024];
    char path[1100];
    char *position;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double values[8];
    size_t i;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造塑性 PEEQ 文件输出输入失败");
    position = strstr(text, old_tail);
    MAT_REQUIRE(position != NULL, "应能找到塑性立方体输出块");
    snprintf(position, sizeof(text) - (size_t)(position - text), "%s",
             plastic_tail);
    status = run_mat_case("mat_peeq_file_plastic.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(result.nodal_equivalent_plastic_strain != NULL,
                "非线性结果应包含节点等效塑性应变数组");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] - 0.06) <
                      1.0e-6,
                  "塑性立方体节点等效塑性应变应为 0.06");
    }
    for (i = 0; i < (size_t)result.element_ip_offset[model.element_count];
         ++i) {
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[i] - 0.06) <
                      1.0e-6,
                  "塑性立方体积分点等效塑性应变应为 0.06");
    }
    snprintf(base, sizeof(base), "%s/mat_peeq_file_plastic", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  PE          1    1") &&
                  file_contains(path, " -5  PE          1    1    0    0"),
              "FRD 应包含官方命名的 PE 标量块定义");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, values),
                "FRD 应包含 PE 节点数据块");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(values[i] - result.nodal_equivalent_plastic_strain[i]) <
                      1.0e-5,
                  "FRD PE 节点值应与结果数组一致");
        MAT_CHECK(values[i] > 0.05, "塑性 FRD PE 节点值应非零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), elastic_material, "", "",
                                "0.5,1.,1e-6,0.5", "", 100.0),
                "构造线性 PEEQ 文件输出输入失败");
    position = strstr(text, old_tail);
    MAT_REQUIRE(position != NULL, "应能找到线性立方体输出块");
    snprintf(position, sizeof(text) - (size_t)(position - text), "%s",
             linear_tail);
    status = run_mat_case("mat_peeq_file_linear.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(base, sizeof(base), "%s/mat_peeq_file_linear", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, values),
                "线性 FRD 应包含 PE 零值块");
    for (i = 0; i < (size_t)model.node_count; ++i) {
        MAT_CHECK(fabs(values[i]) < 1.0e-12,
                  "线性弹性 FRD PE 节点值应为零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 检查 C3D8R 单轴立方体在 J2 塑性和 Neo-Hooke 超弹性下的解。
 * 均匀单轴变形不激发沙漏模态，结果应与 C3D8 解析基线一致，同时验证
 * 减缩积分单积分点历史、沙漏刚度分支和超弹性剪切模量回退路径。
 */
static void test_reduced_material_cube(void)
{
    static const char *const j2_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n";
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), j2_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0) &&
                    switch_cube_to_c3d8r(text, sizeof(text)),
                "构造 C3D8R 塑性立方体输入失败");
    status = run_mat_case("mat_plastic_cube_r.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "C3D8R 塑性立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1,
              "C3D8R 塑性立方体应标记材料非线性");
    MAT_CHECK(fabs(result.displacements[3] - 0.0613) < 1.0e-8 &&
                  fabs(result.displacements[7] + 0.03039) < 1.0e-8,
              "C3D8R 塑性立方体位移应与解析基线一致");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-5,
              "C3D8R 塑性立方体反力应平衡外载荷");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-5 &&
                  fabs(result.element_stress[1]) < 1.0e-5 &&
                  fabs(result.element_equivalent_plastic_strain[0] - 0.06) <
                      1.0e-7,
              "C3D8R 塑性立方体单积分点应力与塑性应变错误");
    MAT_CHECK(fabs(result.element_plastic_strain[1] + 0.03) < 1.0e-7 &&
                  fabs(result.element_plastic_strain[2] + 0.03) < 1.0e-7,
              "C3D8R 塑性立方体单积分点横向塑性应变错误");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), hyper_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0) &&
                    switch_cube_to_c3d8r(text, sizeof(text)),
                "构造 C3D8R 超弹性立方体输入失败");
    status = run_mat_case("mat_hyper_cube_r.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "C3D8R 超弹性立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.07266893) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.03274844) < 1.0e-6,
              "C3D8R 超弹性立方体位移应与基线一致");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  fabs(result.element_stress[0] - 21.37721) < 1.0e-4 &&
                  fabs(result.element_stress[1]) < 1.0e-5,
              "C3D8R 超弹性单积分点 Cauchy 应力错误");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 20.0) < 1.0e-5 &&
                  result.max_free_residual < 1.0e-6,
              "C3D8R 超弹性反力应与外载荷平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试 *CREEP 关键字解析、Norton 参数保存和错误输入边界。
 */
static void test_creep_parser_and_errors(void)
{
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,2.,0.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char material[1024];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), creep_material, amplitude,
                                "", "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0),
                "构造蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_creep.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, "Norton 蠕变输入应解析成功");
    MAT_CHECK(model.materials[0].creep_defined == 1 &&
                  fabs(model.materials[0].creep_a - 1.0e-3) < 1.0e-15 &&
                  fabs(model.materials[0].creep_n - 2.0) < 1.0e-15 &&
                  fabs(model.materials[0].creep_m) < 1.0e-15,
              "蠕变参数 A、n、m 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP,LAW=NORTON\n1e-3,2.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造省略 m 的蠕变输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_parser_creep_default.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "省略 m 的蠕变输入应解析成功");
    MAT_CHECK(model.materials[0].creep_defined == 1 &&
                  fabs(model.materials[0].creep_m) < 1.0e-15,
              "省略 m 时应默认为 0");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP,LAW=USER\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造 LAW=USER 蠕变输入失败");
    expect_parse_error("mat_err_creep_law.inp", text, "NORTON",
                       "未支持的蠕变 LAW 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*CREEP\n1e-3,1.\n*ELASTIC\n1000.,0.3\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造无弹性蠕变输入失败");
    expect_parse_error("mat_err_creep_no_elastic.inp", text, "*ELASTIC",
                       "缺少 *ELASTIC 的 *CREEP 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*PLASTIC\n200.,0.\n"
             "*CREEP\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造塑性加蠕变输入失败");
    expect_parse_error("mat_err_creep_plastic.inp", text, "不支持",
                       "*CREEP 与 *PLASTIC 组合应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
             "*CREEP\n1e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造超弹性加蠕变输入失败");
    expect_parse_error("mat_err_creep_hyper.inp", text, "HYPERELASTIC",
                       "*CREEP 与 *HYPERELASTIC 组合应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,100.\n2e-3,1.,0.,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度顺序错误的蠕变输入失败");
    expect_parse_error("mat_err_creep_temp.inp", text, "温度",
                       "温度相关蠕变数据温度非递增应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n0.,1.,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造非正 A 蠕变输入失败");
    expect_parse_error("mat_err_creep_a.inp", text, "A",
                       "非正蠕变系数 A 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,0.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造非正 n 蠕变输入失败");
    expect_parse_error("mat_err_creep_n.inp", text, "n",
                       "非正蠕变指数 n 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,-1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造负 m 蠕变输入失败");
    expect_parse_error("mat_err_creep_m.inp", text, "m",
                       "负时间指数 m 应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.\n2e-3,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造多行蠕变输入失败");
    expect_parse_error("mat_err_creep_lines.inp", text, "温度",
                       "多行无温度蠕变数据应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造缺少数据蠕变输入失败");
    expect_parse_error("mat_err_creep_missing.inp", text, "数据",
                       "缺少数据行的 *CREEP 应明确报错");
}

/*
 * 测试 Norton 蠕变材料点在常应力单轴状态下的应力、蠕变应变和切线。
 */
static void test_creep_material_point(void)
{
    CcxModel model;
    CcxModel second_model;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterialHistory history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    double strain[6];
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double a = 1.0e-4;
    const double n = 2.0;
    const double dt = 0.1;
    const double lateral_elastic = -poisson * sigma / young;
    double lambda;
    double time;
    double scale;
    int step;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建蠕变材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义蠕变材料弹性常数");
    MAT_REQUIRE(ccx_model_set_creep(&model, 0, a, n, 0.0, &error) == CCX_OK,
                "应能定义 Norton 蠕变参数");
    material = &model.materials[0];
    MAT_CHECK(material->creep_defined == 1 &&
                  fabs(material->creep_n - n) < 1.0e-15,
              "材料应保存蠕变参数");
    ccx_material_history_init(&history);
    for (step = 1; step <= 10; ++step) {
        time = (double)step * dt;
        lambda = a * pow(sigma, n) * time;
        memset(strain, 0, sizeof(strain));
        strain[0] = sigma / young + lambda;
        strain[1] = lateral_elastic - 0.5 * lambda;
        strain[2] = strain[1];
        status = ccx_material_solid_update_step(
            material, strain, &history, dt, time, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma,
                  "m=0 常应力蠕变更新应保持轴向应力");
        for (i = 1; i < 6; ++i) {
            MAT_CHECK(fabs(result.stress[i]) < 1.0e-8,
                      "m=0 常应力蠕变更新横向和剪切应力应为零");
        }
        MAT_CHECK(fabs(result.history.creep_strain[0] - lambda) < 1.0e-10 &&
                      fabs(result.history.creep_strain[1] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[2] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "m=0 蠕变应变应为偏量且等效蠕变应变符合 A*sigma^n*t");
        MAT_CHECK(result.plastic == 1, "发生蠕变的材料点应标记非弹性流动");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.01) < 1.0e-10,
              "总时间 1 的等效蠕变应变应为 0.01");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(isfinite(result.tangent[i * 6 + j]),
                      "蠕变材料切线应为有限数");
        }
        for (j = i + 1; j < 6; ++j) {
            scale = fmax(1.0, fabs(result.tangent[i * 6 + j]));
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <= 1.0e-10 * scale,
                      "蠕变材料切线应对称");
        }
    }
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&second_model);
    MAT_REQUIRE(ccx_model_add_material(&second_model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&second_model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&second_model, 0, a, n, 1.0,
                                        &error) == CCX_OK,
                "应能创建 m=1 蠕变材料");
    material = &second_model.materials[0];
    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step = 1; step <= 10; ++step) {
        time = (double)step * dt;
        lambda += a * pow(sigma, n) * pow(time, 1.0) * dt;
        memset(strain, 0, sizeof(strain));
        strain[0] = sigma / young + lambda;
        strain[1] = lateral_elastic - 0.5 * lambda;
        strain[2] = strain[1];
        status = ccx_material_solid_update_step(
            material, strain, &history, dt, time, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "m=1 向后欧拉时间硬化蠕变应变应符合递推式");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.0055) < 1.0e-10,
              "m=1 固定步长总等效蠕变应变应为 0.0055");
    ccx_material_history_init(&zero_history);
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young;
    strain[1] = lateral_elastic;
    strain[2] = lateral_elastic;
    status = ccx_material_solid_update_step(
        material, strain, &zero_history, 0.0, 1.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "零时间增量时蠕变材料应只产生弹性响应");
    ccx_model_free(&second_model);
}

/*
 * 测试单轴立方体在 Norton 蠕变下的整体位移、反力和积分点应力。
 */
static void test_creep_cube(void)
{
    static const char *const linear_creep =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const nonlinear_creep =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    static const char *const truss_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n"
        "*ELEMENT,TYPE=T3D2,ELSET=E1\n1,1,2\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.\n"
        "*SOLID SECTION,ELSET=E1,MATERIAL=M\n1.0\n"
        "*BOUNDARY\n1,1,3\n2,2,3\n"
        "*STEP\n*STATIC\n0.5,1.\n*CLOAD\n2,1,1.\n*END STEP\n";
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), linear_creep, amplitude,
                                "", "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造线性蠕变立方体输入失败");
    status = run_mat_case("mat_creep_cube.inp", text, &model, &spec, &result,
                          &error);
    MAT_REQUIRE(status == CCX_OK, "线性蠕变立方体应求解成功");
    MAT_CHECK(result.is_nonlinear == 1 && result.is_material_nonlinear == 1 &&
                  result.increment_count == 20,
              "蠕变立方体应走材料非线性增量路径并完成 20 个固定增量");
    MAT_CHECK(fabs(result.displacements[3] - 0.02) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.008) < 1.0e-7,
              "线性蠕变立方体轴向和横向位移应符合 A*sigma*t 解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5,
              "线性蠕变立方体反力应与外载荷平衡");
    MAT_CHECK(fabs(result.element_stress[0] - 10.0) < 1.0e-5 &&
                  fabs(result.element_strain[0] - 0.02) < 1.0e-7,
              "线性蠕变立方体积分点应力和总应变应符合解析值");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-12 &&
                  fabs(result.element_plastic_strain[0]) < 1.0e-12,
              "蠕变不应写入塑性应变输出数组");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), nonlinear_creep,
                                amplitude, "", "0.05,1.,0.05,0.05",
                                ",AMPLITUDE=A1", 10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造非线性蠕变立方体输入失败");
    status = run_mat_case("mat_creep_cube_nl.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, "非线性蠕变立方体应求解成功");
    MAT_CHECK(fabs(result.displacements[3] - 0.01525) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.005625) < 1.0e-7,
              "n=2、m=1 蠕变立方体位移应符合向后欧拉时间硬化解析值");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5 &&
                  fabs(result.element_stress[0] - 10.0) < 1.0e-5,
              "非线性蠕变立方体反力和应力应保持平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = parse_mat_case("mat_creep_truss.inp", truss_input, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, "桁架蠕变输入应解析成功");
    status = ccx_analyze_static(&model, &spec, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "三维实体") != NULL,
              "蠕变材料用于非三维实体应明确报错");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试温度相关 *PLASTIC、*CYCLIC HARDENING 和 *CREEP 的解析、插值与错误边界。
 */
static void test_temperature_dependent_curve_parser(void)
{
    static const char *const plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.05,100.\n300.,0.2,100.\n";
    static const char *const combined_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC,HARDENING=COMBINED\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.1,100.\n"
        "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1,0.\n"
        "100.,0.,100.\n200.,0.1,100.\n";
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-4,2.,0.,0.\n3e-4,4.,1.,100.\n";
    static const char *const creep_single_temperature =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-3,2.,0.,100.\n";
    char text[8192];
    char material[2048];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxMaterial resolved;
    CcxError error;
    double yield;
    double slope;
    double a;
    double n;
    double m;
    double expected_100;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关塑性解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_plastic_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].plastic_temperature_dependent == 1 &&
                  model.materials[0].plastic_point_count == 5 &&
                  fabs(model.materials[0].plastic_points[2].temperature -
                       100.0) < 1.0e-12 &&
                  fabs(model.materials[0].plastic_points[3].plastic_strain -
                       0.05) < 1.0e-12,
              "温度相关 *PLASTIC 应保存分段温度和应变数据");
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(resolved.temperature_resolved == 1 &&
                  fabs(resolved.resolved_temperature - 50.0) < 1.0e-12,
              "材料温度解析副本应记录解析温度和标志");
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 187.5) < 1.0e-9 &&
                  fabs(slope - 1500.0) < 1.0e-9,
              "50 度时屈服应力和斜率应在两温度段间线性插值");
    expected_100 = 200.0 + (100.0 / 0.15) * 0.05;
    status = ccx_material_yield_stress(&resolved, 0.1, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 0.5 * (300.0 + expected_100)) < 1.0e-9 &&
                  fabs(slope - 0.5 * (1000.0 + 100.0 / 0.15)) < 1.0e-9,
              "温度段应变点不同时应分别插值后再按温度线性插值");
    status = ccx_material_resolve_temperature(&model.materials[0], -10.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 225.0) < 1.0e-9 &&
                  fabs(slope - 1000.0) < 1.0e-9,
              "低于最低温度时应取最低温度曲线");
    status = ccx_material_resolve_temperature(&model.materials[0], 200.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_material_yield_stress(&resolved, 0.025, &yield, &slope,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(yield - 150.0) < 1.0e-9 &&
                  fabs(slope - 2000.0) < 1.0e-9,
              "高于最高温度时应取最高温度曲线");
    ccx_error_init(&error);
    status = ccx_material_yield_stress(&model.materials[0], 0.0, &yield,
                                       &slope, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未按温度解析的温度相关塑性材料求值应明确报错");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), combined_material, "",
                                "", "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关混合硬化解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_combined_parse.inp", text, &model,
                            &spec, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].plastic_temperature_dependent == 1 &&
                  model.materials[0].cyclic_temperature_dependent == 1 &&
                  model.materials[0].plastic_point_count == 4 &&
                  model.materials[0].cyclic_point_count == 4 &&
                  fabs(model.materials[0].cyclic_points[2].temperature -
                       100.0) < 1.0e-12,
              "温度相关 *CYCLIC HARDENING 应保存分段温度数据");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), creep_material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度相关蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_creep_parse.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].creep_temperature_dependent == 1 &&
                  model.materials[0].creep_point_count == 2 &&
                  fabs(model.materials[0].creep_a - 1.0e-4) < 1.0e-15 &&
                  fabs(model.materials[0].creep_points[1].m - 1.0) <
                      1.0e-15,
              "温度相关 *CREEP 应保存多行参数和温度");
    status = ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 2.0e-4) < 1.0e-15 &&
                  fabs(resolved.creep_n - 3.0) < 1.0e-12 &&
                  fabs(resolved.creep_m - 0.5) < 1.0e-12,
              "蠕变参数副本应对 A、n、m 分别按温度线性插值");
    status = ccx_material_creep_properties(&model.materials[0], -5.0, &a,
                                           &n, &m, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(a - 1.0e-4) < 1.0e-15 && fabs(n - 2.0) < 1.0e-12 &&
                  fabs(m) < 1.0e-15,
              "低于最低温度时应取首个蠕变温度点");
    status = ccx_material_creep_properties(&model.materials[0], 200.0, &a,
                                           &n, &m, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(a - 3.0e-4) < 1.0e-15 && fabs(n - 4.0) < 1.0e-12 &&
                  fabs(m - 1.0) < 1.0e-12,
              "高于最高温度时应取末个蠕变温度点");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                creep_single_temperature, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造单温度点蠕变解析输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_temp_creep_one.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].creep_temperature_dependent == 1 &&
                  model.materials[0].creep_point_count == 1,
              "带温度列的单行 *CREEP 应作为单点温度数据保存");
    status = ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                               &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 1.0e-3) < 1.0e-15 &&
                  fabs(resolved.creep_n - 2.0) < 1.0e-12 &&
                  fabs(resolved.creep_m) < 1.0e-15,
              "单点温度蠕变数据在任意温度下应保持该点参数");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造混用塑性温度列输入失败");
    expect_parse_error("mat_err_plastic_mix.inp", text, "混用",
                       "*PLASTIC 常值和温度相关行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n150.,0.05,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度段首点应变非零输入失败");
    expect_parse_error("mat_err_plastic_temp_first.inp", text, "第一个",
                       "每个温度段首点应变非零应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC\n200.,0.,0.,1.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造四字段塑性输入失败");
    expect_parse_error("mat_err_plastic_fields.inp", text, "温度",
                       "*PLASTIC 超过三字段应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,0.\n300.,0.1\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造混用循环温度列输入失败");
    expect_parse_error("mat_err_cyclic_mix.inp", text, "混用",
                       "*CYCLIC HARDENING 常值和温度相关行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
             "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
             "*CYCLIC HARDENING\n200.,0.,100.\n300.,0.1,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "", "", "",
                                260.0),
                "构造温度递减循环输入失败");
    expect_parse_error("mat_err_cyclic_order.inp", text, "递增",
                       "温度相关 *CYCLIC HARDENING 温度递减应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.\n2e-3,1.,0.,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造混用蠕变温度列输入失败");
    expect_parse_error("mat_err_creep_mix.inp", text, "混用",
                       "*CREEP 带温度和无温度行混用应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,0.\n0.,1.,0.,100.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造第二温度点非正 A 输入失败");
    expect_parse_error("mat_err_creep_second_a.inp", text, "A",
                       "温度相关 *CREEP 任一点 A 非正应明确报错");

    snprintf(material, sizeof(material),
             "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
             "*CREEP\n1e-3,1.,0.,0.\n2e-3,1.,0.,100.\n3e-3,1.,0.,50.\n");
    MAT_REQUIRE(build_cube_case(text, sizeof(text), material, "", "",
                                "0.05,1.,0.05,0.05", "", 10.0),
                "构造温度乱序蠕变输入失败");
    expect_parse_error("mat_err_creep_order.inp", text, "递增",
                       "温度相关 *CREEP 温度乱序应明确报错");
}

/*
 * 测试温度相关塑性、循环硬化和蠕变材料点在单轴状态下的更新结果。
 */
static void test_temperature_dependent_material_points(void)
{
    CcxModel model;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxError error;
    double strain[6];
    const double young = 200000.0;
    const double poisson = 0.3;
    const double ep = 0.005;
    double sigma;
    double lateral;
    int i;
    int j;
    int status;

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建温度相关塑性材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义塑性材料弹性常数");
    MAT_REQUIRE(ccx_model_set_plastic_hardening(
                    &model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, &error) ==
                    CCX_OK,
                "应能设置各向同性硬化");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入两温度段塑性硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    sigma = 150.0 + 1000.0 * ep;
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young + ep;
    lateral = -poisson * sigma / young - 0.5 * ep;
    strain[1] = lateral;
    strain[2] = lateral;
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                            0.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-6 &&
                  fabs(result.stress[1]) < 1.0e-6 &&
                  fabs(result.stress[2]) < 1.0e-6,
              "50 度时各向同性塑性单轴应力应等于插值屈服应力");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-8 &&
                  fabs(result.history.plastic_strain[0] - ep) < 1.0e-8 &&
                  fabs(result.history.plastic_strain[1] + 0.5 * ep) <
                      1.0e-8,
              "50 度时塑性应变历史应满足单轴不可压缩解析值");
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <
                          1.0e-6 *
                              fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "温度相关塑性切线应对称");
        }
    }
    ccx_error_init(&error);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.0, 0.0, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未解析温度的材料点塑性更新应明确报错");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_plastic_hardening(
                        &model, 0, CCX_PLASTIC_HARDENING_COMBINED, &error) ==
                        CCX_OK,
                "应能创建温度相关混合硬化材料");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_cyclic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入温度相关随动和循环硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    sigma = 150.0 + 2000.0 * ep;
    memset(strain, 0, sizeof(strain));
    strain[0] = sigma / young + ep;
    lateral = -poisson * sigma / young - 0.5 * ep;
    strain[1] = lateral;
    strain[2] = lateral;
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                            0.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-6 &&
                  fabs(result.stress[1]) < 1.0e-6,
              "50 度时混合硬化单轴应力应等于插值循环与随动曲线之和");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep) <
                      1.0e-8 &&
                  fabs(result.history.back_stress[0] - 1000.0 * ep * 2.0 /
                                                           3.0) <
                      1.0e-5 &&
                  fabs(result.history.back_stress[1] +
                           1000.0 * ep / 3.0) < 1.0e-5,
              "温度相关混合硬化背应力应符合两段曲线插值结果");
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, 1000.0, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_add_creep_point(&model, 0, 1.0e-4, 2.0, 0.0,
                                              0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_creep_point(&model, 0, 3.0e-4, 4.0, 1.0,
                                              100.0, 1, &error) == CCX_OK,
                "应能创建温度相关蠕变材料");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 50.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    memset(strain, 0, sizeof(strain));
    sigma = 10.0;
    strain[0] = sigma / 1000.0 + 0.02;
    strain[1] = -poisson * sigma / 1000.0 - 0.01;
    strain[2] = strain[1];
    ccx_material_history_init(&history);
    status = ccx_material_solid_update_step(&resolved, strain, &history, 0.1,
                                            1.0, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0] - 10.0) < 1.0e-8 &&
                  fabs(result.stress[1]) < 1.0e-8 &&
                  fabs(result.history.equivalent_creep_strain - 0.02) <
                      1.0e-9 &&
                  fabs(result.history.creep_strain[0] - 0.02) < 1.0e-9 &&
                  fabs(result.history.creep_strain[1] + 0.01) < 1.0e-9,
              "50 度插值蠕变参数应给出解析蠕变应变增量");
    ccx_error_init(&error);
    status = ccx_material_solid_update_step(
        &model.materials[0], strain, &history, 0.1, 1.0, &result, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "解析") != NULL,
              "未解析温度的温度相关蠕变材料更新应明确报错");
    ccx_model_free(&model);
}

/*
 * 测试温度相关塑性、蠕变和温度载荷路径的单轴立方体整体解。
 */
static void test_temperature_dependent_cubes(void)
{
    static const char *const plastic_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const plastic_ramp_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n0.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const creep_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-3,1.,0.,0.\n3e-3,1.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    static const int fixed_nodes[4] = {0, 3, 4, 7};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double reaction_sum;
    int status;
    int i;

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                plastic_temperature_material, "", "",
                                "0.05,1.,1e-6,0.05", "", 260.0),
                "构造初始温度塑性立方体输入失败");
    status = run_mat_case("mat_temp_plastic_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.1613) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.08039) < 1.0e-6,
              "初始温度 100 时塑性立方体位移应符合 100 度屈服曲线解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 260.0) < 1.0e-4 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-4 &&
                  fabs(result.element_equivalent_plastic_strain[0] - 0.16) <
                      1.0e-6,
              "初始温度 100 时塑性立方体反力、应力和等效塑性应变应正确");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), plastic_ramp_material,
                                "", "", "0.5,1.,0.5,0.5", "", 260.0) &&
                    insert_cube_step_block(text, sizeof(text),
                                           "*TEMPERATURE\nNALL,100.\n") &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造温度加载塑性立方体输入失败");
    status = run_mat_case("mat_temp_plastic_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.1613) < 1.0e-6 &&
                  fabs(result.displacements[7] + 0.08039) < 1.0e-6 &&
                  fabs(result.element_stress[0] - 260.0) < 1.0e-4,
              "非线性温度加载到 100 度时塑性立方体应与 100 度曲线解析解一致");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] - 0.16) <
                  1.0e-6,
              "温度加载路径的等效塑性应变应与 100 度屈服曲线一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                creep_temperature_material, amplitude, "",
                                "0.05,1.,0.05,0.05", ",AMPLITUDE=A1",
                                10.0) &&
                    switch_cube_static_direct(text, sizeof(text)),
                "构造温度相关蠕变立方体输入失败");
    status = run_mat_case("mat_temp_creep_cube.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.displacements[3] - 0.04) < 1.0e-7 &&
                  fabs(result.displacements[7] + 0.018) < 1.0e-7,
              "初始温度 100 时蠕变立方体位移应符合插值 A 参数解析解");
    reaction_sum = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_sum += result.reactions[fixed_nodes[i] * 3];
    }
    MAT_CHECK(fabs(reaction_sum + 10.0) < 1.0e-5 &&
                  fabs(result.element_stress[0] - 10.0) < 1.0e-5 &&
                  fabs(result.element_strain[0] - 0.04) < 1.0e-7,
              "初始温度 100 时蠕变立方体反力、应力和总应变应符合解析值");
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
    test_material_point_kinematic_combined();
    test_material_point_neo_hooke();
    test_material_point_hyperelastic_models();
    test_material_parser();
    test_hardening_parser_extensions();
    test_plastic_cube_cycle();
    test_plastic_cube_nlgeom();
    test_plastic_cube_hardening();
    test_hyperelastic_cube();
    test_peeq_print();
    test_peeq_file_output();
    test_reduced_material_cube();
    test_creep_parser_and_errors();
    test_creep_material_point();
    test_creep_cube();
    test_temperature_dependent_curve_parser();
    test_temperature_dependent_material_points();
    test_temperature_dependent_cubes();
    if (g_mat_failures == 0) {
        printf("材料非线性测试通过：%d 项检查\n", g_mat_checks);
    } else {
        printf("材料非线性测试失败：%d/%d 项检查未通过\n",
               g_mat_failures, g_mat_checks);
    }
    return g_mat_failures == 0 ? 0 : 1;
}
