#include "analysis.h"
#include "element.h"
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
 * 二维（平面应变与轴对称）小应变 J2 塑性测试共用的材料与网格文本。
 */
static const char *const material_2d_j2_isotropic =
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
    "*PLASTIC\n200.,0.\n300.,0.1\n";
static const char *const material_2d_j2_kinematic =
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
    "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n";
static const char *const material_2d_j2_combined =
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
    "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n"
    "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n";
static const char *const material_2d_elastic =
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";

/*
 * 二维塑性测试默认的节点/单元打印块：全部节点位移和反力、全部单元应力
 * 应变和等效塑性应变。
 */
static const char *const print_block_2d_default =
    "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";

/*
 * 两单元平面应变条带网格：长度 2、高度 1、厚度 1，节点集 LEFT 和 RIGHT。
 * NALL 为全部 6 个节点，用于整体约束和输出。
 */
static const char *const plane_strip_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
    "*ELEMENT,TYPE=CPE4,ELSET=EALL\n"
    "1,1,2,5,4\n2,2,3,6,5\n"
    "*NSET,NSET=LEFT\n1,4\n"
    "*NSET,NSET=RIGHT\n3,6\n";
static const char *const plane_strip_section_2d =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n";

/*
 * 两单元平面应力 CPS4 条带网格：与平面应变条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
static const char *const plane_stress_strip_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n"
    "1,1,2,5,4\n2,2,3,6,5\n"
    "*NSET,NSET=LEFT\n1,4\n"
    "*NSET,NSET=RIGHT\n3,6\n";

/*
 * 两单元平面应力 CPS4R 条带网格：与平面应力条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
static const char *const plane_stress_cps4r_strip_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
    "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n"
    "1,1,2,5,4\n2,2,3,6,5\n"
    "*NSET,NSET=LEFT\n1,4\n"
    "*NSET,NSET=RIGHT\n3,6\n";

/*
 * 两单元平面应变 CPE4R 条带网格：与平面应变条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
static const char *const plane_strain_cpe4r_strip_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n"
    "*ELEMENT,TYPE=CPE4R,ELSET=EALL\n"
    "1,1,2,5,4\n2,2,3,6,5\n"
    "*NSET,NSET=LEFT\n1,4\n"
    "*NSET,NSET=RIGHT\n3,6\n";

/*
 * 单 CPS4 平面应力单元网格：单位正方形，节点集 LEFT、BOT 和 RIGHT，
 * 用于自由热膨胀等需要最小约束的算例。
 */
static const char *const plane_stress_quad_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n"
    "1,1,2,3,4\n"
    "*NSET,NSET=LEFT\n1,4\n"
    "*NSET,NSET=BOT\n1,2\n"
    "*NSET,NSET=RIGHT\n2,3\n";

/*
 * 单 CPS8 平面应力单元网格：单位正方形，边中点按 CPS8 顺序编号，节点集
 * LEFT、BOT 和 RIGHT。
 */
static const char *const plane_stress_cps8_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
    "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n"
    "*ELEMENT,TYPE=CPS8,ELSET=EALL\n"
    "1,1,2,3,4,5,6,7,8\n"
    "*NSET,NSET=LEFT\n1,4,8\n"
    "*NSET,NSET=BOT\n1,2,5\n"
    "*NSET,NSET=RIGHT\n2,3,6\n";

/*
 * 两单元三维立方体条带网格：与平面应变条带同构，沿 x 长 2、y 和 z 各 1，
 * 节点集 LEFT 和 RIGHT，用于与平面应变同应变路径比较。
 */
static const char *const solid_strip_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,0,0,0\n2,0,0,1\n3,0,1,0\n4,0,1,1\n"
    "5,1,0,0\n6,1,0,1\n7,1,1,0\n8,1,1,1\n"
    "9,2,0,0\n10,2,0,1\n11,2,1,0\n12,2,1,1\n"
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n"
    "1,1,3,4,2,5,7,8,6\n"
    "2,5,7,8,6,9,11,12,10\n"
    "*NSET,NSET=LEFT\n1,2,3,4\n"
    "*NSET,NSET=RIGHT\n9,10,11,12\n";
static const char *const solid_strip_section_2d =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";

/*
 * 单 CAX4 轴对称网格：半径 1 到 2、轴向长度 1，节点集 BOT 和 TOP。
 */
static const char *const axisym_quad_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n"
    "*NSET,NSET=BOT\n1,2\n"
    "*NSET,NSET=TOP\n3,4\n";
static const char *const axisym_quad_section_2d =
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n";

/*
 * 单 CAX4R 轴对称网格：半径 1 到 2、轴向长度 1，节点集 BOT 和 TOP。
 */
static const char *const axisym_cax4r_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "*ELEMENT,TYPE=CAX4R,ELSET=EALL\n1,1,2,3,4\n"
    "*NSET,NSET=BOT\n1,2\n"
    "*NSET,NSET=TOP\n3,4\n";

/*
 * 单 CAX8R 轴对称网格：半径 1 到 2、轴向长度 1，边中点按 CAX8 顺序编号，
 * 节点集 BOT 和 TOP。
 */
static const char *const axisym_cax8r_mesh_2d =
    "*NODE,NSET=NALL\n"
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
    "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n"
    "*ELEMENT,TYPE=CAX8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
    "*NSET,NSET=BOT\n1,2,5\n"
    "*NSET,NSET=TOP\n3,4,7\n";

/*
 * 构造完整的二维实体非线性输入文本。
 * buffer、size：输出缓冲区及其字节数；mesh_block：节点、单元和节点集文本；
 * material_block：材料文本（可含初始条件）；section_block：截面文本；
 * boundary_block：完整 *BOUNDARY 文本（可含振幅选项）；amplitude_block：
 * 完整 *AMPLITUDE 文本或空串；step_options：追加到 *STEP 的选项（如 ",NLGEOM"）；
 * step_keyword：静力关键字（"*STATIC" 或 "*STATIC,DIRECT"）；static_line：
 * *STATIC 数据行；cload_block：完整 *CLOAD 文本或空串；step_extra_block：
 * 分析步内附加文本（如 *TEMPERATURE）或空串；print_block：节点/单元打印文本；
 * file_block：节点/单元文件输出文本或空串。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int build_2d_case(char *buffer, size_t size,
                         const char *mesh_block,
                         const char *material_block,
                         const char *section_block,
                         const char *boundary_block,
                         const char *amplitude_block,
                         const char *step_options,
                         const char *step_keyword,
                         const char *static_line,
                         const char *cload_block,
                         const char *step_extra_block,
                         const char *print_block,
                         const char *file_block)
{
    size_t used = 0;

    if (!append_format(buffer, size, &used, "%s%s%s%s%s", mesh_block,
                       material_block, section_block, amplitude_block,
                       boundary_block)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "*STEP%s\n%s\n%s\n%s%s%s%s"
                       "*END STEP\n",
                       step_options, step_keyword, static_line, cload_block,
                       step_extra_block, print_block, file_block)) {
        return 0;
    }
    return 1;
}

/*
 * 按单元类型构造一个覆盖全部二维实体类型的正例/错误输入。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；material_block：
 * 材料文本；step_options：*STEP 附加选项。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 平面应变类型采用左端固定 x、底边固定 y、右端指定位移 0.01 的单轴应力条带；
 * 轴对称类型采用底边固定轴向、顶边指定轴向位移 0.01、径向自由的单轴应力状态。
 * 三角形和四边形分别使用一行两单元或一行一单元网格，节点编号统一。
 */
static int build_2d_type_case(char *buffer, size_t size,
                              const char *element_type,
                              const char *material_block,
                              const char *step_options)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    const char *nodes;
    const char *elements;
    const char *left;
    const char *bottom;
    const char *right;
    const char *bottom_axisym;
    const char *top_axisym;
    const char *section;
    char mesh[2048];
    char boundary[512];
    size_t used = 0;
    int axisymmetric;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        left = "1,4";
        bottom = "1,2";
        right = "2,3";
        bottom_axisym = "1,2";
        top_axisym = "3,4";
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                      "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n9,1.5,0.5\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                      "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.5,0.5\n";
        elements = (info->family == CCX_SHAPE_TRI6)
                       ? "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n"
                       : "1,1,2,3,4,5,6,7,8\n";
        left = "1,4,8";
        bottom = "1,2,5";
        right = "2,3,6";
        bottom_axisym = "1,2,5";
        top_axisym = "3,4,7";
    } else {
        return 0;
    }
    if (axisymmetric) {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=TOP\n%s\n",
                           nodes, element_type, elements, bottom_axisym,
                           top_axisym)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n");
        section = axisym_quad_section_2d;
    } else {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=LEFT\n%s\n"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=RIGHT\n%s\n",
                           nodes, element_type, elements, left, bottom,
                           right)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n");
        section = plane_strip_section_2d;
    }
    return build_2d_case(buffer, size, mesh, material_block, section,
                         boundary, "", step_options, "*STATIC,DIRECT",
                         "1.,1.,1.,1.", "", "", print_block_2d_default, "");
}

/*
 * 构造二维单点减缩实体带沙漏激发载荷的输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CPS4R、CPE4R 或 CAX4R；
 * material_block：材料文本；linear：非零时构造线弹性 *STATIC 单增量输入，
 * 否则构造 *STATIC,DIRECT 多增量输入。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 平面单元采用单位正方形、左端约束 x、底边约束 y、右端指定位移 0.01 并叠加
 * 顶面反对称 y 向节点力 ±100；轴对称单元采用 r=1..2、z=0..1 单 CAX4R 单元、
 * 底边约束两个自由度、顶边指定轴向位移 0.01 并叠加顶面反对称径向节点力 ±100。
 * 该载荷在单点常应变之外激发沙漏模态，用于核对非线性路径沙漏内力/切线与
 * 线性沙漏刚度一致。
 */
static int build_2d_reduced_hourglass_case(char *buffer, size_t size,
                                           const char *element_type,
                                           const char *material_block,
                                           int linear)
{
    CcxElementType type;
    char text[8192];
    size_t used = 0;
    int axisymmetric;
    int status;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (axisymmetric) {
        if (!append_format(
                text, sizeof(text), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
                "*NSET,NSET=BOT\n1,2\n*NSET,NSET=TOP\n3,4\n"
                "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
                "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n"
                "*STEP\n%s\n%s\n"
                "*CLOAD\n3,1,100.\n4,1,-100.\n"
                "*NODE PRINT,NSET=NALL\nU,RF\n"
                "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n",
                element_type, material_block,
                linear ? "*STATIC" : "*STATIC,DIRECT",
                linear ? "1.,1." : "0.1,1.,0.1,0.1")) {
            return 0;
        }
    } else {
        if (!append_format(
                text, sizeof(text), &used,
                "*NODE,NSET=NALL\n"
                "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n1,1,2,3,4\n"
                "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
                "*NSET,NSET=RIGHT\n2,3\n"
                "%s*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
                "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.01\n"
                "*STEP\n%s\n%s\n"
                "*CLOAD\n3,2,100.\n4,2,-100.\n"
                "*NODE PRINT,NSET=NALL\nU,RF\n"
                "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n*END STEP\n",
                element_type, material_block,
                linear ? "*STATIC" : "*STATIC,DIRECT",
                linear ? "1.,1." : "0.1,1.,0.1,0.1")) {
            return 0;
        }
    }
    status = snprintf(buffer, size, "%s", text);
    if (status < 0 || (size_t)status >= size) {
        return 0;
    }
    return 1;
}

/*
 * 用给定温度解析材料并对一组六分量总应变（零历史）执行材料点更新。
 * model：模型，使用第一个材料；temperature：解析温度；strain：总应变六分量；
 * result：输出材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int evaluate_material_point(const CcxModel *model, double temperature,
                                   const double strain[6],
                                   CcxMaterialPointResult *result,
                                   CcxError *error)
{
    CcxMaterial resolved;
    CcxMaterialHistory history;
    int status;

    ccx_material_history_init(&history);
    status = ccx_material_resolve_temperature(&model->materials[0], temperature,
                                              &resolved, error);
    if (status != CCX_OK) {
        return status;
    }
    return ccx_material_solid_update_step(&resolved, strain, &history, 0.0,
                                          0.0, result, error);
}

/*
 * 沿结果记录的非线性增量历史重放平面应变轴向总应变路径的材料点更新。
 * model：模型，使用第一个材料；result：包含 history_times 的非线性结果；
 * peak_strain：分析步结束时的轴向总应变；use_amplitude：非零时按第一个振幅
 * 曲线缩放应变，否则按分析步时间线性缩放；initial_temperature：初始温度；
 * temperature_change：分析步结束时的温度增量（按时间线性 ramp）；
 * final_result：输出最后增量结束时的材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料解析或更新失败返回相应错误码。
 * 总应变只有 xx 分量非零，其余分量为零；每个增量按当前增量结束时间的总温度
 * 解析材料并扣除当前热应变后调用 J2 更新，历史在增量间依次提交。
 */
static int replay_2d_axial_strain(const CcxModel *model,
                                   const CcxStaticResult *result,
                                   double peak_strain, int use_amplitude,
                                   double initial_temperature,
                                   double temperature_change,
                                   CcxMaterialPointResult *final_result,
                                   CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult step_result;
    CcxMaterial resolved;
    double thermal[6];
    double total[6];
    double mechanical[6];
    double time;
    double factor;
    double temperature;
    double previous_time = 0.0;
    int i;
    int j;
    int status;

    ccx_material_history_init(&history);
    memset(&step_result, 0, sizeof(step_result));
    for (i = 0; i < result->history_count; ++i) {
        time = result->history_times[i];
        if (use_amplitude) {
            factor = ccx_model_amplitude_value(model, 0, time);
        } else {
            factor = time;
        }
        temperature = initial_temperature + temperature_change * time;
        memset(total, 0, sizeof(total));
        total[0] = peak_strain * factor;
        status = ccx_material_resolve_temperature(
            &model->materials[0], temperature, &resolved, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_elastic_thermal_strain_temperature(
            &model->materials[0], temperature, initial_temperature, thermal,
            error);
        if (status != CCX_OK) {
            return status;
        }
        for (j = 0; j < 6; ++j) {
            mechanical[j] = total[j] - thermal[j];
        }
        status = ccx_material_solid_update_step(
            &resolved, mechanical, &history, time - previous_time, time,
            &step_result, error);
        if (status != CCX_OK) {
            return status;
        }
        history = step_result.history;
        previous_time = time;
    }
    *final_result = step_result;
    return CCX_OK;
}

/*
 * 在给定轴向应变下求轴对称单轴应力状态的径向/环向应变。
 * material：已按当前温度解析的 J2 材料；axial_strain：轴向总应变；
 * radial_strain：输出满足 σ_rr=0 的径向（等于环向）总应变；result：输出该
 * 应变对应的材料点结果；error：错误对象。
 * 返回值：成功返回 1，材料更新失败返回 0。
 * 采用二分法在 [-0.2,0.2] 内求解径向应力为零的应变，零历史单点更新。
 */
static int solve_axisym_radial_strain(const CcxMaterial *material,
                                       double axial_strain,
                                       double *radial_strain,
                                       CcxMaterialPointResult *result,
                                       CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult point;
    double strain[6];
    double lo = -0.2;
    double hi = 0.2;
    double mid;
    int i;
    int status;

    ccx_material_history_init(&history);
    for (i = 0; i < 100; ++i) {
        mid = 0.5 * (lo + hi);
        memset(strain, 0, sizeof(strain));
        strain[0] = mid;
        strain[1] = axial_strain;
        strain[2] = mid;
        status = ccx_material_solid_update_step(material, strain, &history,
                                                0.0, 0.0, &point, error);
        if (status != CCX_OK) {
            return 0;
        }
        if (point.stress[0] > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *radial_strain = 0.5 * (lo + hi);
    memset(strain, 0, sizeof(strain));
    strain[0] = *radial_strain;
    strain[1] = axial_strain;
    strain[2] = *radial_strain;
    status = ccx_material_solid_update_step(material, strain, &history, 0.0,
                                            0.0, result, error);
    return status == CCX_OK;
}

/*
 * 在给定轴向应变下求平面应力单轴拉伸/压缩状态的横向应变。
 * material：已按当前温度解析的材料；old_history：增量开始时的历史变量；
 * axial_strain：轴向总应变；time_increment、analysis_time：时间增量与分析步
 * 时间；lateral_strain：输出满足 σyy=0 的横向总应变（等于面外总应变）；
 * out_of_plane_strain：输出求解得到的机械面外应变；result：输出最终材料点
 * 结果；error：错误对象。
 * 返回值：成功返回 1，材料更新失败返回 0。
 * 外层用二分法在横向应变上求解 σyy=0，内层由
 * ccx_material_plane_stress_update 求解 σzz=0。
 */
static int solve_plane_stress_uniaxial(
    const CcxMaterial *material, const CcxMaterialHistory *old_history,
    double axial_strain, double time_increment, double analysis_time,
    double *lateral_strain, double *out_of_plane_strain,
    CcxMaterialPointResult *result, CcxError *error)
{
    CcxMaterialPointResult point;
    double in_plane[3];
    double lo = -1.0;
    double hi = 1.0;
    double mid;
    double zz = 0.0;
    int i;
    int status;

    for (i = 0; i < 120; ++i) {
        mid = 0.5 * (lo + hi);
        in_plane[0] = axial_strain;
        in_plane[1] = mid;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, old_history, time_increment, analysis_time,
            &zz, &point, error);
        if (status != CCX_OK) {
            return 0;
        }
        if (point.stress[1] > 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    *lateral_strain = 0.5 * (lo + hi);
    in_plane[0] = axial_strain;
    in_plane[1] = *lateral_strain;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        material, in_plane, old_history, time_increment, analysis_time,
        out_of_plane_strain, result, error);
    return status == CCX_OK;
}

/*
 * 按非线性结果的增量历史重放平面应力固定横向应变的轴向应变和温度斜坡。
 * model：模型，使用第一个材料；result：包含 history_times 的非线性结果；
 * peak_strain：分析步结束时的轴向总应变；initial_temperature：初始温度；
 * temperature_change：分析步结束时的温度增量；final_out_of_plane_total：输出
 * 最后增量结束时的总面外应变（机械加学热）；final_result：输出最后增量的
 * 材料点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料解析或更新失败返回相应错误码。
 * 每个增量总应变只有 xx 分量非零（yy 固定为零，zz 由平面应力条件求解），
 * 按当前总温度解析材料并扣除当前热应变后调用平面应力材料更新。
 */
static int replay_plane_stress_axial_fixed_y(
    const CcxModel *model, const CcxStaticResult *result, double peak_strain,
    double initial_temperature, double temperature_change,
    double *final_out_of_plane_total, CcxMaterialPointResult *final_result,
    CcxError *error)
{
    CcxMaterialHistory history;
    CcxMaterialPointResult step_result;
    CcxMaterial resolved;
    double thermal[6];
    double in_plane[3];
    double time;
    double temperature;
    double previous_time = 0.0;
    double out_of_plane = 0.0;
    double total_zz = 0.0;
    int i;
    int status;

    ccx_material_history_init(&history);
    memset(&step_result, 0, sizeof(step_result));
    for (i = 0; i < result->history_count; ++i) {
        time = result->history_times[i];
        temperature = initial_temperature + temperature_change * time;
        status = ccx_material_resolve_temperature(
            &model->materials[0], temperature, &resolved, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_elastic_thermal_strain_temperature(
            &model->materials[0], temperature, initial_temperature, thermal,
            error);
        if (status != CCX_OK) {
            return status;
        }
        in_plane[0] = peak_strain * time - thermal[0];
        in_plane[1] = -thermal[1];
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            &resolved, in_plane, &history, time - previous_time, time,
            &out_of_plane, &step_result, error);
        if (status != CCX_OK) {
            return status;
        }
        total_zz = out_of_plane + thermal[2];
        history = step_result.history;
        previous_time = time;
    }
    *final_out_of_plane_total = total_zz;
    *final_result = step_result;
    return CCX_OK;
}

/*
 * 计算平面应力材料点应力相对背应力的 J2 等效应力。
 * stress：六分量应力；back_stress：六分量背应力（偏量形式）；返回值：相对
 * 等效应力。
 */
static double plane_stress_relative_mises(const double stress[6],
                                          const double back_stress[6])
{
    double relative[6];
    double mean;
    int i;

    mean = (stress[0] + stress[1] + stress[2]) / 3.0;
    for (i = 0; i < 3; ++i) {
        relative[i] = stress[i] - mean - back_stress[i];
    }
    for (i = 3; i < 6; ++i) {
        relative[i] = stress[i] - back_stress[i];
    }
    return sqrt(1.5 * (relative[0] * relative[0] +
                       relative[1] * relative[1] +
                       relative[2] * relative[2] +
                       2.0 * (relative[3] * relative[3] +
                              relative[4] * relative[4] +
                              relative[5] * relative[5])));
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
 * 测试 *HYPERFOAM 的解析正例、参数保存及错误边界。
 * 覆盖 N 缺省/1/2/3、N=3 两行数据、温度依赖和字段数错误、N 选项错误、
 * 重复定义、与 *ELASTIC、*HYPERELASTIC、*PLASTIC、*CREEP 组合、位置错误、
 * 缺少 *MATERIAL、α=0、ν 越界以及初始剪切/体积模量非正等情形。
 */
static void test_hyperfoam_parser_and_combinations(void)
{
    static const char *const foam1_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n";
    static const char *const foam2_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
        "0.164861,8.88413,2.302e-5,-4.81798,0.,0.\n";
    static const char *const foam3_material =
        "*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
        "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n0.0\n";
    static const char *const step_position_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*HYPERFOAM\n0.5,2.0,0.2\n*END STEP\n";
    static const char *const no_material_input =
        "*NODE\n1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
        "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n"
        "*HYPERFOAM\n0.5,2.0,0.2\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"
        "*BOUNDARY\n1,1,1\n4,1,1\n5,1,1\n8,1,1\n1,2,3\n4,3,3\n5,2,2\n"
        "*STEP,NLGEOM\n*STATIC\n*CLOAD\n2,1,1.\n*END STEP\n";
    static const char *const parser_errors[][3] = {
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0\n",
         "需要", "N=1 缺少 ν1 字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2,300.\n",
         "温度", "N=1 温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n0.5,2.0,0.1\n1.0,0.1,0.1\n",
         "需要", "N=2 分行数据应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n0.5,2.0,0.1,1.0,0.1,0.1,300.\n",
         "温度", "N=2 温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1\n0.0\n",
         "第一行", "N=3 第一行字段不足应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n0.0,300.\n",
         "温度", "N=3 第二行温度字段应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=3\n"
         "0.5,2.0,-0.1,1.0,0.05,4.0,0.1,0.2\n",
         "不完整", "N=3 缺少第二行应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=0\n0.5,2.0,0.2\n",
         "N", "N=0 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=4\n0.5,2.0,0.2\n",
         "N", "N=4 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=1.5\n0.5,2.0,0.2\n",
         "N", "非整数 N 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,TYPE=ISO\n0.5,2.0,0.2\n",
         "不支持", "未知选项应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=1,N=2\n0.5,2.0,0.2\n",
         "重复", "重复 N 选项应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "重复", "重复 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "同时定义", "*ELASTIC 后定义 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
         "*HYPERFOAM\n0.5,2.0,0.2\n",
         "同时定义", "*HYPERELASTIC 后定义 *HYPERFOAM 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*HYPERELASTIC,NEO HOOKE\n50.,0.001\n",
         "同时定义", "*HYPERFOAM 后定义 *HYPERELASTIC 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n"
         "*PLASTIC\n200.,0.\n",
         "同时定义", "*HYPERFOAM 与 *PLASTIC 组合应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.2\n*CREEP\n1.,1.,0.\n",
         "同时定义", "*HYPERFOAM 与 *CREEP 组合应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,0.,0.2\n",
         "α", "α=0 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,0.5\n",
         "ν", "ν=0.5 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\n0.5,2.0,-1.0\n",
         "ν", "ν=-1 应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
         "-0.5,2.0,0.1,1.0,0.0,0.0\n",
         "初始剪切模量", "初始剪切模量非正应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
         "10.,2.0,-9.,2.0,-0.9,0.4\n",
         "初始体积模量", "初始体积模量非正应报错"},
        {"*MATERIAL,NAME=M\n*HYPERFOAM\nNAN,2.0,0.2\n",
         "有限数", "非有限参数应报错"}};
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxError error;
    size_t index;
    int status;

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam1_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=1 默认输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n1.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_defined == 1 &&
                  model.materials[0].hyperelastic_defined == 1 &&
                  model.materials[0].hyperelastic_model == 8 &&
                  model.materials[0].elastic_defined == 0,
              "N 缺省时 *HYPERFOAM 应按 N=1 保存并标记超弹性材料");
    MAT_CHECK(model.materials[0].hyperfoam_order == 1 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.5) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 2.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_beta[0] - 1.0 / 3.0) <
                      1.0e-12,
              "N=1 的 μ1、α1、ν1 和 β1 应正确保存");
    MAT_CHECK(fabs(model.materials[0].hyperfoam_mu[1]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_mu[2]) < 1.0e-15,
              "未使用的高阶泡沫参数应清零");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam2_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=2 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n2.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_order == 2 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.164861) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 8.88413) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[1] - 2.302e-5) <
                      1.0e-16 &&
                  fabs(model.materials[0].hyperfoam_alpha[1] + 4.81798) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_nu[1]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_beta[0]) < 1.0e-15,
              "N=2 的 μ/α/ν 顺序和 β=0 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    MAT_REQUIRE(build_cube_case(text, sizeof(text), foam3_material, "",
                                ",NLGEOM", "0.1,1.,1e-6,0.1", "", 20.0),
                "构造 *HYPERFOAM N=3 两行输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    status = parse_mat_case("mat_hyperfoam_n3.inp", text, &model, &spec,
                            &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].hyperfoam_order == 3 &&
                  fabs(model.materials[0].hyperfoam_mu[0] - 0.5) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[0] - 2.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[1] + 0.1) < 1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[1] - 1.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_mu[2] - 0.05) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_alpha[2] - 4.0) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[0] - 0.1) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[1] - 0.2) <
                      1.0e-12 &&
                  fabs(model.materials[0].hyperfoam_nu[2]) < 1.0e-15 &&
                  fabs(model.materials[0].hyperfoam_beta[2]) < 1.0e-15,
              "N=3 两行数据的 μ/α/ν 和 β 应正确保存");
    ccx_model_free(&model);
    ccx_analysis_spec_free(&spec);

    for (index = 0; index < sizeof(parser_errors) /
                                sizeof(parser_errors[0]);
         ++index) {
        MAT_REQUIRE(build_cube_case(text, sizeof(text),
                                    parser_errors[index][0], "", ",NLGEOM",
                                    "0.1,1.,1e-6,0.1", "", 20.0),
                    "构造 *HYPERFOAM 错误输入失败");
        expect_parse_error("mat_err_hyperfoam.inp", text,
                           parser_errors[index][1],
                           parser_errors[index][2]);
    }

    expect_parse_error("mat_err_hyperfoam_step.inp", step_position_input,
                       "STEP", "步内出现 *HYPERFOAM 应报错");
    expect_parse_error("mat_err_hyperfoam_no_material.inp",
                       no_material_input, "材料",
                       "缺少 *MATERIAL 的 *HYPERFOAM 应报错");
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
            "50.,0.,0.001,0.002\n",
            "*MATERIAL,NAME=M\n*HYPERFOAM,N=2\n"
            "60.,2.,40.,2.,0.47540983606557374,0.47540983606557374\n"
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
 * 构造同时包含三维实体和二维实体并带绑定或接触的混合模型输入。
 * buffer、size：输出缓冲区及字节数；contact_pair：0 使用 *TIE 绑定，非 0 使用
 * *CONTACT PAIR 节点面接触；element_type：二维实体类型名。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 * 该模型用于检查二维实体与接触/绑定组合在非线性入口被明确拒绝，不进入求解。
 */
static int build_2d_contact_case_text(char *buffer, size_t size,
                                      int contact_pair,
                                      const char *element_type)
{
    const char *coupling =
        contact_pair
            ? "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\n"
              "SSLAV,SMAST\n"
              "*SURFACE INTERACTION,NAME=SI1\n"
              "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
            : "*TIE,NAME=T1,ADJUST=NO\nSSLAV,SMAST\n";
    size_t used = 0;

    if (!append_format(
            buffer, size, &used,
            "*NODE,NSET=NALL\n"
            "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n"
            "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n"
            "9,5,0,0\n10,6,0,0\n11,6,1,0\n12,5,1,0\n"
            "*ELEMENT,TYPE=C3D8,ELSET=E3\n1,1,2,3,4,5,6,7,8\n"
            "*ELEMENT,TYPE=%s,ELSET=E2\n2,9,10,11,12\n"
            "*NSET,NSET=NSLAV\n5,6,7,8\n"
            "*SURFACE,NAME=SMAST\n1,S2\n"
            "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n",
            element_type)) {
        return 0;
    }
    if (!append_format(buffer, size, &used, "%s", coupling)) {
        return 0;
    }
    return append_format(
        buffer, size, &used,
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=E3,MATERIAL=M\n"
        "*SOLID SECTION,ELSET=E2,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,3\n2,3,3\n3,3,3\n4,1,1\n"
        "5,1,1\n6,1,1\n7,1,1\n8,1,1\n"
        "*BOUNDARY\n9,1,2\n12,1,1\n"
        "*STEP\n*STATIC\n0.1,1.,1e-6,0.1\n"
        "*CLOAD\n10,1,100.\n11,1,100.\n*END STEP\n");
}

/*
 * 测试二维平面应变和轴对称完全积分实体的 J2 塑性正例。
 * 覆盖 CPE3/CPE4/CPE6/CPE8 和 CAX3/CAX4/CAX6/CAX8 的应力、塑性应变、
 * 等效塑性应变、积分点数量和与材料点一致性；平面应变检查横向应力为零，
 * 轴对称单轴应力检查解析等效塑性应变和轴向应力。
 */
static void test_2d_plastic_element_types(void)
{
    static const char *const plane_types[4] = {"CPE3", "CPE4", "CPE6",
                                               "CPE8"};
    static const char *const axisym_types[4] = {"CAX3", "CAX4", "CAX6",
                                                "CAX8"};
    const double expected_peeq = 1800.0 / 201000.0;
    const double expected_stress = 200.0 + 1000.0 * expected_peeq;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double peeq_ref;
    double sxx;
    double syy;
    double szz;
    int status;
    int i;
    int e;
    int ip;
    int j;

    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), plane_types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造平面应变塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_2d_type_%s.inp", plane_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应变塑性算例应标记材料非线性且残差满足要求");
        peeq_ref = result.element_equivalent_plastic_strain[
            result.element_ip_offset[0]];
        MAT_CHECK(peeq_ref > 0.0, "平面应变塑性应产生正等效塑性应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "平面应变单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                status = evaluate_material_point(&model, 0.0, strain,
                                                 &point, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_stress[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.stress[j]) <=
                                  1.0e-5 * fmax(1.0, fabs(fe)),
                              "平面应变积分点应力应与材料点更新一致");
                }
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] -
                               point.history.equivalent_plastic_strain) <=
                              1.0e-6,
                          "平面应变等效塑性应变应与材料点更新一致");
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_plastic_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.history.plastic_strain[j]) <=
                                  1.0e-5,
                              "平面应变塑性应变分量应与材料点更新一致");
                }
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] - peeq_ref) <
                              1.0e-10,
                          "平面应变各积分点等效塑性应变应一致");
            }
        }
        sxx = result.element_stress[0];
        syy = result.element_stress[1];
        szz = result.element_stress[2];
        MAT_CHECK(fabs(syy) < 1.0e-6 && sxx > 200.0 && szz > 0.0,
                  "平面应变单轴应力应为 σyy≈0 且 σxx 超过屈服");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), axisym_types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造轴对称塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_2d_type_%s.inp", axisym_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "轴对称塑性算例应标记材料非线性且残差满足要求");
        peeq_ref = result.element_equivalent_plastic_strain[
            result.element_ip_offset[0]];
        MAT_CHECK(peeq_ref > 0.0, "轴对称塑性应产生正等效塑性应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "轴对称单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                double fe_peeq = result.element_equivalent_plastic_strain[
                    (size_t)offset + (size_t)ip];
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                status = evaluate_material_point(&model, 0.0, strain,
                                                 &point, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_stress[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.stress[j]) <=
                                  1.0e-5 * fmax(1.0, fabs(fe)),
                              "轴对称积分点应力应与材料点更新一致");
                }
                MAT_CHECK(fabs(fe_peeq -
                               point.history.equivalent_plastic_strain) <=
                              1.0e-6,
                          "轴对称等效塑性应变应与材料点更新一致");
                for (j = 0; j < 6; ++j) {
                    double fe = result.element_plastic_strain[
                        ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    MAT_CHECK(fabs(fe - point.history.plastic_strain[j]) <=
                                  1.0e-5,
                              "轴对称塑性应变分量应与材料点更新一致");
                }
                MAT_CHECK(fabs(fe_peeq - peeq_ref) < 1.0e-10,
                          "轴对称各积分点等效塑性应变应一致");
            }
        }
        sxx = result.element_stress[0];
        syy = result.element_stress[1];
        szz = result.element_stress[2];
        MAT_CHECK(fabs(sxx) < 1.0e-5 && fabs(szz) < 1.0e-5,
                  "轴对称单轴应力径向和环向应力应为零");
        MAT_CHECK(fabs(syy - expected_stress) < 1.0e-5 &&
                      fabs(peeq_ref - expected_peeq) < 1.0e-8,
                  "轴对称单轴应力应满足解析应力和等效塑性应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试两单元平面应变带自由横向收缩条带的加载-卸载-再加载、卸载残余、
 * 一致切线以及 DAT/FRD 输出与节点外推。
 * 左端固定 x、节点 1 固定 y，右端节点受总轴向力 260；通过振幅实现加载-卸载-
 * 再加载，并与同载荷的加载后保持算例比较，确认卸载阶段为弹性且再加载恢复原状态。
 */
static void test_plane_strain_plastic_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const cload_cycle =
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n";
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult perturbed;
    double perturbed_strain[6];
    double strain[6];
    double nodal_peeq[64];
    double cycle_stress[6];
    double cycle_plastic[6];
    double ref_stress[6];
    double ref_plastic[6];
    double cycle_peeq;
    double ref_peeq;
    double cycle_u_right;
    double cycle_u_mid;
    double cycle_v_top;
    double reaction_left;
    double reaction_right;
    double delta;
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_cycle, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, file_block),
                "构造平面应变循环塑性输入失败");
    status = run_mat_case("mat_2d_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应变循环塑性应标记材料非线性并满足残差");
    MAT_CHECK(result.history_count > 0, "平面应变循环应记录增量历史");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
        cycle_stress[j] = result.element_stress[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u_right = result.displacements[2 * 3];
    cycle_u_mid = result.displacements[1 * 3];
    cycle_v_top = result.displacements[3 * 3 + 1];
    MAT_CHECK(fabs(cycle_stress[0] - 260.0) < 1.0e-5 &&
                  fabs(cycle_stress[1]) < 1.0e-6 && cycle_stress[2] > 0.0,
              "平面应变自由横向条带应得到 σxx=260、σyy≈0 和平面应变 σzz");
    MAT_CHECK(cycle_peeq > 0.02,
              "平面应变自由横向循环应产生显著等效塑性应变");
    for (i = 0; i < 8; ++i) {
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-10,
                  "平面应变条带各积分点塑性历史应一致");
    }
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left + 260.0) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "平面应变循环固定端反力应平衡 260 轴向载荷");
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(point.tangent[i * 6 + j] -
                           point.tangent[j * 6 + i]) <=
                          1.0e-6 * fmax(1.0, fabs(point.tangent[i * 6 + j])),
                      "平面应变塑性材料切线应对称");
        }
    }
    memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
    perturbed_strain[0] += 1.0e-7;
    status = evaluate_material_point(&model, 0.0, perturbed_strain,
                                     &perturbed, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        delta = (perturbed.stress[i] - point.stress[i]) / 1.0e-7;
        MAT_CHECK(fabs(delta - point.tangent[i * 6]) <=
                      1.0e-3 * fmax(1.0, fabs(point.tangent[i * 6])),
                  "平面应变塑性切线应与应力差分一致");
    }
    snprintf(base, sizeof(base), "%s/mat_2d_strip_cycle", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements") &&
                  file_contains(path, "stresses") &&
                  file_contains(path, "strains") &&
                  file_contains(path, "equivalent plastic strain"),
              "二维塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "二维塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                  "二维塑性 FRD 节点 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-6,
                  "二维塑性节点平均 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] - cycle_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[0])),
                  "二维塑性节点平均应力应与积分点一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_hold, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, ""),
                "构造平面应变加载保持参考输入失败");
    status = run_mat_case("mat_2d_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        ref_stress[j] = result.element_stress[j];
        ref_plastic[j] = result.element_plastic_strain[j];
    }
    ref_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(cycle_peeq - ref_peeq) < 1.0e-7,
              "弹性卸载再加载后的 PEEQ 应与加载保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(cycle_stress[j] - ref_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(ref_stress[j])),
                  "弹性卸载再加载后的应力应与加载保持参考一致");
        MAT_CHECK(fabs(cycle_plastic[j] - ref_plastic[j]) <= 1.0e-6,
                  "弹性卸载再加载后的塑性应变应与加载保持参考一致");
    }
    MAT_CHECK(fabs(cycle_u_right - result.displacements[2 * 3]) < 1.0e-8 &&
                  fabs(cycle_u_mid - result.displacements[1 * 3]) < 1.0e-8 &&
                  fabs(cycle_v_top - result.displacements[3 * 3 + 1]) <
                      1.0e-8,
              "弹性卸载再加载后的位移应与加载保持参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_j2_isotropic,
                              plane_strip_section_2d, boundary_free,
                              amplitude_unload, "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", cload_cycle, "",
                              print_block_2d_default, ""),
                "构造平面应变卸载塑性输入失败");
    status = run_mat_case("mat_2d_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "卸载塑性应满足残差");
    MAT_CHECK(fabs(result.element_stress[0]) < 1.0e-5 &&
                  fabs(result.element_stress[1]) < 1.0e-5,
              "卸载到零轴向外载后 σxx 和 σyy 应回到零");
    MAT_CHECK(result.element_stress[2] > 0.0 &&
                  result.element_stress[2] < 200.0,
              "卸载后平面应变约束应保留低于屈服的 σzz 残余应力");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "弹性卸载后等效塑性应变应保持峰值");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       cycle_plastic[j]) <= 1.0e-6,
                  "弹性卸载后塑性应变分量应保持峰值");
    }
    MAT_CHECK(result.displacements[2 * 3] > 0.04 &&
                  result.displacements[3 * 3 + 1] < -0.02,
              "卸载后应保留轴向和横向残余变形");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "卸载到零外载后两端 x 向反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试平面应变与三维实体在相同单轴应变循环路径下的一致性和随动/混合硬化历史。
 * 两单元平面应变条带和同构两单元 C3D8 条带均在 y 和 z 约束下沿 x 施加反转
 * 循环指定位移，比较最终应力、塑性应变、等效塑性应变、位移和材料点重放。
 */
static void test_plane_strain_vs_3d_cyclic(void)
{
    const char *material_blocks[2];
    static const char *const amplitude =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.6,0.,0.8,-1.,1.,-1.\n";
    static const char *const boundary_2d =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_3d =
        "*BOUNDARY\nNALL,2,3\nLEFT,1,1\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.01\n";
    const double peak_strain = 0.005;
    char text[8192];
    char name[128];
    CcxModel model2;
    CcxAnalysisSpec spec2;
    CcxStaticResult result2;
    CcxError error;
    CcxMaterialPointResult replay;
    double stress2[6];
    double plastic2[6];
    double peeq2;
    double u_right2;
    double u_mid2;
    double stress3[6];
    double plastic3[6];
    double peeq3;
    double u_right3;
    int status;
    int material_index;
    int i;
    int j;

    material_blocks[0] = material_2d_j2_kinematic;
    material_blocks[1] = material_2d_j2_combined;
    for (material_index = 0; material_index < 2; ++material_index) {
        MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                                  material_blocks[material_index],
                                  plane_strip_section_2d, boundary_2d,
                                  amplitude, "", "*STATIC",
                                  "0.05,1.,1e-6,0.05", "", "",
                                  print_block_2d_default, ""),
                    "构造平面应变循环对比输入失败");
        snprintf(name, sizeof(name), "mat_2d_vs_3d_cycle_%d_2d.inp",
                 material_index);
        status = run_mat_case(name, text, &model2, &spec2, &result2, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result2.max_free_residual < 1.0e-6,
                  "平面应变循环对比应满足残差");
        stress2[0] = result2.element_stress[0];
        for (j = 0; j < 6; ++j) {
            stress2[j] = result2.element_stress[j];
            plastic2[j] = result2.element_plastic_strain[j];
        }
        peeq2 = result2.element_equivalent_plastic_strain[0];
        u_right2 = result2.displacements[2 * 3];
        u_mid2 = result2.displacements[1 * 3];
        MAT_CHECK(fabs(u_right2 + 0.01) < 1.0e-8 &&
                      fabs(u_mid2 + 0.005) < 1.0e-8,
                  "平面应变循环终态位移应与反转振幅一致");
        for (i = 0; i < 8; ++i) {
            MAT_CHECK(fabs(result2.element_equivalent_plastic_strain[i] -
                           peeq2) < 1.0e-9,
                      "平面应变循环各积分点历史应一致");
        }
        MAT_REQUIRE(replay_2d_axial_strain(&model2, &result2, peak_strain, 1,
                                           0.0, 0.0, &replay,
                                           &error) == CCX_OK,
                    error.message);
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(stress2[j] - replay.stress[j]) <=
                          1.0e-5 * fmax(1.0, fabs(replay.stress[j])) &&
                          fabs(plastic2[j] - replay.history.plastic_strain[j]) <=
                              1.0e-5,
                      "随动/混合硬化循环应力应与材料点重放一致");
        }
        MAT_CHECK(fabs(peeq2 - replay.history.equivalent_plastic_strain) <
                      1.0e-7,
                  "随动/混合硬化循环 PEEQ 应与材料点重放一致");
        ccx_static_result_free(&result2);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), solid_strip_mesh_2d,
                                  material_blocks[material_index],
                                  solid_strip_section_2d, boundary_3d,
                                  amplitude, "", "*STATIC",
                                  "0.05,1.,1e-6,0.05", "", "",
                                  print_block_2d_default, ""),
                    "构造三维循环对比输入失败");
        snprintf(name, sizeof(name), "mat_2d_vs_3d_cycle_%d_3d.inp",
                 material_index);
        status = run_mat_case(name, text, &model2, &spec2, &result2, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result2.max_free_residual < 1.0e-6,
                  "三维循环对比应满足残差");
        for (j = 0; j < 6; ++j) {
            stress3[j] = result2.element_stress[j];
            plastic3[j] = result2.element_plastic_strain[j];
        }
        peeq3 = result2.element_equivalent_plastic_strain[0];
        u_right3 = result2.displacements[8 * 3];
        MAT_CHECK(fabs(u_right3 + 0.01) < 1.0e-8,
                  "三维循环终态位移应与平面应变一致");
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(stress3[j] - stress2[j]) <=
                          1.0e-5 * fmax(1.0, fabs(stress2[j])),
                      "三维与平面应变循环应力应一致");
            MAT_CHECK(fabs(plastic3[j] - plastic2[j]) <= 1.0e-5,
                      "三维与平面应变循环塑性应变应一致");
        }
        MAT_CHECK(fabs(peeq3 - peeq2) < 1.0e-7,
                  "三维与平面应变循环 PEEQ 应一致");
        ccx_static_result_free(&result2);
        ccx_analysis_spec_free(&spec2);
        ccx_model_free(&model2);
    }
}

/*
 * 测试轴对称圆柱单轴拉伸、压缩和径向约束 J2 塑性。
 * 自由径向单轴应力与解析材料点逐点比较并检查径向位移线性、端面反力；
 * 径向约束状态检查环向应力对径向节点反力的 2*pi*r 积分贡献。
 */
static void test_axisymmetric_plastic_uniaxial_and_hoop(void)
{
    static const char *const boundary_tension =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n";
    static const char *const boundary_compression =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,-0.01\n";
    static const char *const boundary_constrained =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cload_constrained =
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n";
    const double pi = 3.14159265358979323846;
    char text[8192];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialPointResult point;
    double strain[6];
    double radial_strain;
    double reaction_top;
    double reaction_bottom;
    double reaction_radial;
    double area;
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_tension, "",
                              "", "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                              print_block_2d_default, ""),
                "构造轴对称拉伸塑性输入失败");
    status = run_mat_case("mat_2d_cax4_tension.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "轴对称拉伸应来自材料非线性并满足残差");
    ccx_error_init(&error);
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_axisym_radial_strain(&resolved, 0.01, &radial_strain,
                                            &point, &error),
                error.message);
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - radial_strain) < 1.0e-8 &&
                  fabs(strain[1] - 0.01) < 1.0e-10 &&
                  fabs(strain[2] - radial_strain) < 1.0e-8 &&
                  fabs(strain[3]) < 1.0e-10 &&
                  fabs(strain[4]) < 1.0e-10 &&
                  fabs(strain[5]) < 1.0e-10,
              "轴对称单轴应力应变应满足径向等于环向应变");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称自由径向应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7 &&
                  point.stress[0] < 1.0e-5 && point.stress[2] < 1.0e-5,
              "轴对称自由径向应力和 PEEQ 应与材料点一致");
    MAT_CHECK(fabs(result.displacements[0] - radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[1 * 3] -
                       2.0 * radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[2 * 3] -
                       2.0 * radial_strain) < 1.0e-8 &&
                  fabs(result.displacements[3 * 3] - radial_strain) <
                      1.0e-8,
              "轴对称径向位移应与半径成线性比例");
    area = 3.0 * pi;
    reaction_top = result.reactions[2 * 3 + 1] + result.reactions[3 * 3 + 1];
    MAT_CHECK(fabs(reaction_top - point.stress[1] * area) <=
                  1.0e-5 * fmax(1.0, fabs(point.stress[1] * area)),
              "轴对称拉伸顶面反力应等于轴向应力乘面积");
    reaction_radial = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_radial += result.reactions[i * 3];
    }
    MAT_CHECK(fabs(reaction_radial) < 1.0e-6,
              "轴对称自由径向节点反力总和应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_compression, "",
                              "", "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                              print_block_2d_default, ""),
                "构造轴对称压缩塑性输入失败");
    status = run_mat_case("mat_2d_cax4_compression.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_error_init(&error);
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_axisym_radial_strain(&resolved, -0.01, &radial_strain,
                                            &point, &error),
                error.message);
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[1] + 0.01) < 1.0e-10 &&
                  fabs(strain[0] - radial_strain) < 1.0e-8 &&
                  strain[0] > 0.0,
              "轴对称压缩应产生径向膨胀");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称压缩应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7 &&
                  point.stress[1] < -200.0,
              "轴对称压缩 PEEQ 和轴向压应力应符合解析状态");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_j2_isotropic,
                              axisym_quad_section_2d, boundary_constrained, "",
                              "", "*STATIC,DIRECT", "0.1,1.,0.1,0.1",
                              cload_constrained, "", print_block_2d_default,
                              ""),
                "构造轴对称径向约束塑性输入失败");
    status = run_mat_case("mat_2d_cax4_hoop.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "轴对称径向约束塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "轴对称径向约束应力应与材料点一致");
    }
    MAT_CHECK(fabs(result.element_stress[0] - result.element_stress[2]) <
                      1.0e-6 &&
                  result.element_stress[1] > result.element_stress[0] &&
                  result.element_equivalent_plastic_strain[0] > 0.0,
              "轴对称径向约束径向与环向应力应相等且轴向应力更大");
    reaction_radial = 0.0;
    for (i = 0; i < 4; ++i) {
        reaction_radial += result.reactions[i * 3];
    }
    MAT_CHECK(fabs(reaction_radial -
                   2.0 * pi * result.element_stress[2]) <=
                  1.0e-5 * fmax(1.0, fabs(2.0 * pi *
                                         result.element_stress[2])),
              "轴对称环向应力对径向反力的贡献应满足 2*pi*sigma_theta");
    reaction_bottom = result.reactions[0 * 3 + 1] + result.reactions[1 * 3 + 1];
    reaction_top = result.reactions[2 * 3 + 1] + result.reactions[3 * 3 + 1];
    MAT_CHECK(fabs(reaction_bottom + 5000.0) < 1.0e-4 &&
                  fabs(reaction_top) < 1.0e-4,
              "轴对称径向约束底面反力应平衡 5000 轴向载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维平面应变塑性在初始温度和温度 ramp 下的行为及结果输出。
 * 初始温度 100 算例与 100 度温度相关塑性材料点比较；0 到 100 度温度 ramp
 * 算例按增量历史重放材料点，并检查 NT/ROT/PEEQ 的 DAT/FRD 输出和节点外推。
 */
static void test_2d_plastic_temperature(void)
{
    static const char *const initial_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n200000.,0.3,0.\n100000.,0.3,100.\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const boundary_initial =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_ramp =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step =
        "*TEMPERATURE\nNALL,100.\n";
    static const char *const print_block =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const file_block =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult replay;
    double strain[6];
    double nodal_peeq[64];
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              initial_temperature_material,
                              plane_strip_section_2d, boundary_initial,
                              "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", "",
                              print_block_2d_default, ""),
                "构造初始温度二维塑性输入失败");
    status = run_mat_case("mat_2d_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "初始温度二维塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 100.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "初始温度二维塑性应力应与 100 度材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7,
              "初始温度二维塑性 PEEQ 应与材料点一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              boundary_ramp, "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", temperature_step,
                              print_block, file_block),
                "构造温度 ramp 二维塑性输入失败");
    status = run_mat_case("mat_2d_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "温度 ramp 二维塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10 &&
                  fabs(strain[2]) < 1.0e-10,
              "温度 ramp 二维塑性总应变应符合指定位移");
    MAT_REQUIRE(replay_2d_axial_strain(&model, &result, 0.01, 0, 0.0, 100.0,
                                       &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "温度 ramp 二维塑性应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "温度 ramp 二维塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "温度 ramp 二维塑性 PEEQ 应与增量历史重放一致");
    snprintf(base, sizeof(base), "%s/mat_2d_temp_ramp", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time"),
              "二维塑性 DAT 应包含节点温度块");
    MAT_CHECK(file_contains(path, "         1  1.000000E+02"),
              "二维塑性 DAT 节点总温度应为 100");
    MAT_CHECK(file_contains(path, "rotations (rotx,roty,rotz)"),
              "二维塑性 DAT 应包含节点转角块");
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "二维塑性 DAT 应包含 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "二维塑性 FRD 应包含位移、转角、温度、应力和应变块");
    MAT_CHECK(file_contains(path, " -1         1 1.00000E+02"),
              "二维塑性 FRD 节点温度应为 100");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "二维塑性温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "二维塑性温度算例节点应力外推应一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维实体材料非线性的错误边界：超弹性、几何非线性以及接触/绑定组合
 * 均应明确报错；二维 Norton 蠕变正例由阶段32测试覆盖。
 */
static void test_2d_plastic_rejections(void)
{
    static const char *const hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n";
    static const char *const name_prefix = "mat_2d_reject_";
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    {
        static const char *const types[10] = {
            "CPE4", "CAX4", "CPS3", "CPS4", "CPS6",
            "CPS8", "CPE4R", "CPS4R", "CAX4R", "CAX8R"
        };
        for (i = 0; i < 10; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           hyper_material, ""),
                        "构造二维超弹性拒绝算例失败");
            snprintf(name, sizeof(name), "%shyper_%s.inp", name_prefix,
                     types[i]);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_CHECK(status != CCX_OK &&
                          strstr(error.message, "HYPERELASTIC") != NULL,
                      "二维实体超弹性应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           material_2d_j2_isotropic,
                                           ",NLGEOM"),
                        "构造二维 NLGEOM 拒绝算例失败");
            snprintf(name, sizeof(name), "%snlgeom_%s.inp", name_prefix,
                     types[i]);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_CHECK(status != CCX_OK &&
                          strstr(error.message, "二维实体") != NULL,
                      "二维实体几何非线性应明确报错");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    {
        static const char *const types[4] = {"CPE4", "CPS4", "CPE4R",
                                             "CPS4R"};
        int j;
        for (i = 0; i < 4; ++i) {
            for (j = 0; j < 2; ++j) {
                MAT_REQUIRE(build_2d_contact_case_text(text, sizeof(text), j,
                                                       types[i]),
                            "构造二维接触/绑定拒绝算例失败");
                snprintf(name, sizeof(name), "%scontact_%s_%d.inp",
                         name_prefix, types[i], j);
                status = run_mat_case(name, text, &model, &spec, &result,
                                      &error);
                MAT_CHECK(status != CCX_OK &&
                              strstr(error.message, "接触或绑定") != NULL,
                          "二维实体与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试二维线弹性与含未屈服塑性材料的小应变非线性路径结果一致。
 * 覆盖平面应变条带和轴对称径向约束载荷两种路径，确认既有线性二维结果不变。
 */
static void test_2d_plastic_linear_regression(void)
{
    static const char *const high_yield_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e12,0.\n2.e12,0.1\n";
    static const char *const boundary_plane =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_axisym =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cload_axisym =
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n";
    char text[8192];
    CcxModel model_linear;
    CcxAnalysisSpec spec_linear;
    CcxStaticResult result_linear;
    CcxModel model_nonlinear;
    CcxAnalysisSpec spec_nonlinear;
    CcxStaticResult result_nonlinear;
    CcxError error;
    int status;
    int i;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              material_2d_elastic, plane_strip_section_2d,
                              boundary_plane, "", "", "*STATIC", "1.,1.",
                              "", "", print_block_2d_default, ""),
                "构造平面应变线性回归输入失败");
    status = run_mat_case("mat_2d_linear_plane.inp", text, &model_linear,
                          &spec_linear, &result_linear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              high_yield_material, plane_strip_section_2d,
                              boundary_plane, "", "", "*STATIC,DIRECT",
                              "1.,1.,1.,1.", "", "", print_block_2d_default,
                              ""),
                "构造平面应变高屈服非线性回归输入失败");
    status = run_mat_case("mat_2d_nonlinear_plane.inp", text,
                          &model_nonlinear, &spec_nonlinear,
                          &result_nonlinear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6 * 3; ++i) {
        MAT_CHECK(fabs(result_linear.displacements[i] -
                       result_nonlinear.displacements[i]) < 1.0e-8,
                  "平面应变线性和未屈服非线性位移应一致");
    }
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(result_linear.element_stress[i] -
                       result_nonlinear.element_stress[i]) <
                      1.0e-5 * fmax(1.0,
                                    fabs(result_linear.element_stress[i])),
                  "平面应变线性和未屈服非线性应力应一致");
    }
    MAT_CHECK(result_nonlinear.element_equivalent_plastic_strain[0] < 1.0e-12,
              "未屈服非线性路径不应产生塑性应变");
    ccx_static_result_free(&result_linear);
    ccx_analysis_spec_free(&spec_linear);
    ccx_model_free(&model_linear);
    ccx_static_result_free(&result_nonlinear);
    ccx_analysis_spec_free(&spec_nonlinear);
    ccx_model_free(&model_nonlinear);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              material_2d_elastic, axisym_quad_section_2d,
                              boundary_axisym, "", "", "*STATIC", "1.,1.",
                              cload_axisym, "", print_block_2d_default, ""),
                "构造轴对称线性回归输入失败");
    status = run_mat_case("mat_2d_linear_cax.inp", text, &model_linear,
                          &spec_linear, &result_linear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_REQUIRE(build_2d_case(text, sizeof(text), axisym_quad_mesh_2d,
                              high_yield_material, axisym_quad_section_2d,
                              boundary_axisym, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", cload_axisym, "",
                              print_block_2d_default, ""),
                "构造轴对称高屈服非线性回归输入失败");
    status = run_mat_case("mat_2d_nonlinear_cax.inp", text,
                          &model_nonlinear, &spec_nonlinear,
                          &result_nonlinear, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 4 * 3; ++i) {
        MAT_CHECK(fabs(result_linear.displacements[i] -
                       result_nonlinear.displacements[i]) < 1.0e-8,
                  "轴对称线性和未屈服非线性位移应一致");
    }
    for (i = 0; i < 6; ++i) {
        MAT_CHECK(fabs(result_linear.element_stress[i] -
                       result_nonlinear.element_stress[i]) <
                      1.0e-5 * fmax(1.0,
                                    fabs(result_linear.element_stress[i])),
                  "轴对称线性和未屈服非线性应力应一致");
    }
    ccx_static_result_free(&result_linear);
    ccx_analysis_spec_free(&spec_linear);
    ccx_model_free(&model_linear);
    ccx_static_result_free(&result_nonlinear);
    ccx_analysis_spec_free(&spec_nonlinear);
    ccx_model_free(&model_nonlinear);
}


/*
 * 测试全部平面应力完全积分实体 CPS3/CPS4/CPS6/CPS8 的 J2 塑性正例。
 * 覆盖各向同性、随动、混合硬化和循环硬化材料在单轴应力条带下的应力、
 * 应变、塑性应变、等效塑性应变、面外应力和面外应变解析值。
 */
static void test_plane_stress_element_types(void)
{
    static const char *const types[4] = {"CPS3", "CPS4", "CPS6", "CPS8"};
    const double young = 200000.0;
    const double poisson = 0.3;
    const double yield0 = 200.0;
    const double slope = 1000.0;
    const double axial = 0.01;
    const double ep_iso = (young * axial - yield0) / (young + slope);
    const double sigma_iso = yield0 + slope * ep_iso;
    const double lat_iso = -poisson * sigma_iso / young - 0.5 * ep_iso;
    const double ep_comb = (young * axial - yield0) / (young + 3.0 * slope);
    const double sigma_comb = yield0 + 3.0 * slope * ep_comb;
    const double lat_comb = -poisson * sigma_comb / young - 0.5 * ep_comb;
    const char *material_blocks[2];
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double ep;
    double sigma;
    double lateral;
    size_t base;
    int status;
    int i;
    int e;
    int ip;
    int m;

    material_blocks[0] = material_2d_j2_kinematic;
    material_blocks[1] = material_2d_j2_combined;
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       material_2d_j2_isotropic, ""),
                    "构造 CPS 各向同性塑性类型算例失败");
        snprintf(name, sizeof(name), "mat_cps_type_%s.inp", types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应力塑性算例应标记材料非线性且残差满足要求");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            MAT_CHECK(count > 0, "平面应力单元应记录积分点结果");
            for (ip = 0; ip < count; ++ip) {
                base = ((size_t)offset + (size_t)ip) * 6;
                MAT_CHECK(fabs(result.element_stress[base] - sigma_iso) <=
                              1.0e-5 * sigma_iso,
                          "平面应力 σxx 应等于单轴解析应力");
                MAT_CHECK(fabs(result.element_stress[base + 1]) < 1.0e-6 &&
                              fabs(result.element_stress[base + 2]) < 1.0e-6,
                          "平面应力 σyy 和 σzz 应等于零");
                MAT_CHECK(fabs(result.element_stress[base + 3]) < 1.0e-8 &&
                              fabs(result.element_stress[base + 4]) < 1.0e-8 &&
                              fabs(result.element_stress[base + 5]) < 1.0e-8,
                          "平面应力剪应力分量应等于零");
                MAT_CHECK(fabs(result.element_strain[base] - axial) < 1.0e-10,
                          "平面应力 εxx 应符合指定位移");
                MAT_CHECK(fabs(result.element_strain[base + 1] - lat_iso) <
                              1.0e-7 &&
                              fabs(result.element_strain[base + 2] - lat_iso) <
                                  1.0e-7,
                          "平面应力横向和面外总应变应等于解析值");
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] - ep_iso) <
                              1.0e-7,
                          "平面应力 PEEQ 应等于单轴解析值");
                MAT_CHECK(fabs(result.element_plastic_strain[base] - ep_iso) <
                              1.0e-6 &&
                              fabs(result.element_plastic_strain[base + 1] +
                                   0.5 * ep_iso) < 1.0e-6 &&
                              fabs(result.element_plastic_strain[base + 2] +
                                   0.5 * ep_iso) < 1.0e-6,
                          "平面应力塑性应变应满足不可压缩单轴解析值");
                MAT_CHECK(fabs(result.element_plastic_strain[base + 3]) <
                              1.0e-8 &&
                              fabs(result.element_plastic_strain[base + 4]) <
                                  1.0e-8 &&
                              fabs(result.element_plastic_strain[base + 5]) <
                                  1.0e-8,
                          "平面应力塑性剪应变应等于零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (m = 0; m < 2; ++m) {
        ep = (m == 0) ? ep_iso : ep_comb;
        sigma = (m == 0) ? sigma_iso : sigma_comb;
        lateral = (m == 0) ? lat_iso : lat_comb;
        for (i = 0; i < 4; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           material_blocks[m], ""),
                        "构造 CPS 随动/混合塑性类型算例失败");
            snprintf(name, sizeof(name), "mat_cps_hard_%s_%d.inp", types[i],
                     m);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "平面应力随动/混合塑性应满足残差");
            for (e = 0; e < model.element_count; ++e) {
                int offset = (int)result.element_ip_offset[e];
                int count = result.element_ip_count[e];
                for (ip = 0; ip < count; ++ip) {
                    base = ((size_t)offset + (size_t)ip) * 6;
                    MAT_CHECK(fabs(result.element_stress[base] - sigma) <=
                                  1.0e-5 * sigma,
                              "平面应力随动/混合 σxx 应等于单轴解析应力");
                    MAT_CHECK(fabs(result.element_stress[base + 1]) < 1.0e-6 &&
                                  fabs(result.element_stress[base + 2]) <
                                      1.0e-6,
                              "平面应力随动/混合 σyy 和 σzz 应等于零");
                    MAT_CHECK(fabs(result.element_strain[base + 1] - lateral) <
                                  1.0e-6 &&
                              fabs(result.element_strain[base + 2] - lateral) <
                                  1.0e-6,
                              "平面应力随动/混合横向和面外应变应等于解析值");
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)offset + (size_t)ip] - ep) <
                                  1.0e-6,
                              "平面应力随动/混合 PEEQ 应等于解析值");
                    MAT_CHECK(fabs(result.element_plastic_strain[base] - ep) <
                                  1.0e-5 &&
                              fabs(result.element_plastic_strain[base + 1] +
                                   0.5 * ep) < 1.0e-5 &&
                              fabs(result.element_plastic_strain[base + 2] +
                                   0.5 * ep) < 1.0e-5,
                              "平面应力随动/混合塑性应变应满足解析值");
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}


/*
 * 构造供平面应力材料点测试使用的 J2 塑性模型。
 * model：输出模型；hardening：0 各向同性、1 随动、2 混合；error：错误对象。
 * 返回值：成功返回 1，模型创建或参数设置失败返回 0。
 * 各向同性、随动、混合分别使用与二维条带测试相同的材料参数。
 */
static int build_plane_stress_model(CcxModel *model, int hardening,
                                    CcxError *error)
{
    int status;

    ccx_model_init(model);
    status = ccx_model_add_material(model, "M", error);
    if (status == CCX_OK) {
        status = ccx_model_set_elastic(model, 0, 200000.0, 0.3, error);
    }
    if (status == CCX_OK) {
        if (hardening == 0) {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                     error);
            }
        } else if (hardening == 1) {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_KINEMATIC, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 300.0, 0.1,
                                                     error);
            }
        } else {
            status = ccx_model_set_plastic_hardening(
                model, 0, CCX_PLASTIC_HARDENING_COMBINED, error);
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 200.0, 0.0,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_plastic_point(model, 0, 400.0, 0.1,
                                                     error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_cyclic_point(model, 0, 200.0, 0.0,
                                                    error);
            }
            if (status == CCX_OK) {
                status = ccx_model_add_cyclic_point(model, 0, 300.0, 0.1,
                                                    error);
            }
        }
    }
    return status == CCX_OK;
}

/*
 * 检查平面应力材料点切线的对称性和非面内条目零值。
 * result：材料点结果；返回值：通过返回 1，否则返回 0。
 */
static int plane_stress_tangent_shape_ok(
    const CcxMaterialPointResult *result)
{
    static const int index[3] = {0, 1, 3};
    int a;
    int b;
    int i;
    int j;
    int in_a;

    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            if (fabs(result->tangent[i * 6 + j] -
                     result->tangent[j * 6 + i]) >
                1.0e-8 * fmax(1.0, fabs(result->tangent[i * 6 + j]))) {
                return 0;
            }
        }
    }
    for (i = 0; i < 6; ++i) {
        in_a = 0;
        for (a = 0; a < 3; ++a) {
            if (index[a] == i) {
                in_a = 1;
            }
        }
        if (in_a) {
            continue;
        }
        for (j = 0; j < 6; ++j) {
            if (result->tangent[i * 6 + j] != 0.0 ||
                result->tangent[j * 6 + i] != 0.0) {
                return 0;
            }
        }
    }
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            i = index[a];
            j = index[b];
            if (!isfinite(result->tangent[i * 6 + j])) {
                return 0;
            }
        }
    }
    return 1;
}

/*
 * 测试平面应力材料点的等双轴屈服、多轴剪切返回映射、单轴加载-卸载-
 * 再加载、随动/混合反向循环和温度相关曲线。
 * 覆盖 σzz=0、面外应变求解、平面内缩聚切线对称性及其与面内应变中心差分
 * 的一致性，并与相同应变历史的三维材料点更新对比。
 */
static void test_plane_stress_material_points(void)
{
    CcxModel model;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialHistory zero;
    CcxMaterialHistory history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    CcxMaterialPointResult raw3d;
    CcxMaterialPointResult load_result;
    CcxMaterialPointResult unload_result;
    CcxMaterialPointResult reload_result;
    CcxMaterialPointResult previous;
    double in_plane[3];
    double perturbed[3];
    double strain3d[6];
    double zz;
    double lateral;
    double zz_out;
    double sigma_bi;
    double ep_bi;
    double ezz_bi;
    double sigma_load;
    double ep_load;
    double lateral_load;
    double sigma_unload;
    double lateral_unload;
    double lateral_reload;
    double ep_temp;
    double sigma_temp;
    double lateral_temp;
    double lateral_solved;
    double axial_path[3];
    double peeq_first = 0.0;
    double peeq_last = 0.0;
    double relative_mises;
    double radius;
    int index;
    int i;
    int j;
    int k;
    int step;
    int m;
    int status;

    ccx_error_init(&error);
    ccx_material_history_init(&zero);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力各向同性模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    in_plane[0] = 0.01;
    in_plane[1] = 0.01;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero, 0.0, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    sigma_bi = (0.01 + 0.5 * 200.0 / 1000.0) /
               ((1.0 - 0.3) / 200000.0 + 0.5 / 1000.0);
    ep_bi = (sigma_bi - 200.0) / 1000.0;
    ezz_bi = -2.0 * 0.3 * sigma_bi / 200000.0 - ep_bi;
    MAT_CHECK(fabs(result.stress[0] - sigma_bi) <= 1.0e-5 * sigma_bi &&
                  fabs(result.stress[1] - sigma_bi) <= 1.0e-5 * sigma_bi,
              "平面应力等双轴 σxx 和 σyy 应等于解析等效应力");
    MAT_CHECK(fabs(result.stress[2]) < 1.0e-9 &&
                  fabs(result.stress[3]) < 1.0e-9 &&
                  fabs(result.stress[4]) < 1.0e-9 &&
                  fabs(result.stress[5]) < 1.0e-9,
              "平面应力等双轴面外应力和剪应力应为零");
    MAT_CHECK(fabs(zz - ezz_bi) < 1.0e-7,
              "平面应力等双轴面外应变应等于解析值");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep_bi) <
                  1.0e-7,
              "平面应力等双轴 PEEQ 应等于解析值");
    MAT_CHECK(fabs(result.history.plastic_strain[0] - 0.5 * ep_bi) < 1.0e-6 &&
                  fabs(result.history.plastic_strain[1] - 0.5 * ep_bi) <
                      1.0e-6 &&
                  fabs(result.history.plastic_strain[2] + ep_bi) < 1.0e-6,
              "平面应力等双轴塑性应变应满足不可压缩流动");
    MAT_CHECK(plane_stress_tangent_shape_ok(&result),
              "平面应力等双轴切线应对称且非面内条目为零");
    for (k = 0; k < 3; ++k) {
        memcpy(perturbed, in_plane, sizeof(perturbed));
        perturbed[k] += 1.0e-7;
        status = ccx_material_plane_stress_update(
            &resolved, perturbed, &zero, 0.0, 0.0, &zz, &plus, &error);
        if (status == CCX_OK) {
            perturbed[k] -= 2.0e-7;
            status = ccx_material_plane_stress_update(
                &resolved, perturbed, &zero, 0.0, 0.0, &zz, &minus, &error);
        }
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (index = 0; index < 3; ++index) {
            i = (index == 0) ? 0 : (index == 1 ? 1 : 3);
            j = (k == 0) ? 0 : (k == 1 ? 1 : 3);
            MAT_CHECK(fabs((plus.stress[i] - minus.stress[i]) / 2.0e-7 -
                           result.tangent[i * 6 + j]) <=
                          2.0e-3 * fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "平面应力面内缩聚切线应与应变差分一致");
        }
    }
    ccx_model_free(&model);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力多轴模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    memcpy(in_plane, (const double[3]){0.008, -0.002, 0.006},
           sizeof(in_plane));
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero, 0.0, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[2]) < 1.0e-9 &&
                  fabs(result.stress[4]) < 1.0e-9 &&
                  fabs(result.stress[5]) < 1.0e-9 &&
                  result.history.equivalent_plastic_strain > 0.0,
              "平面应力多轴剪切应满足 σzz=0 并发生塑性流动");
    MAT_CHECK(plane_stress_tangent_shape_ok(&result),
              "平面应力多轴剪切切线应对称且非面内条目为零");
    for (k = 0; k < 3; ++k) {
        memcpy(perturbed, in_plane, sizeof(perturbed));
        perturbed[k] += 1.0e-7;
        status = ccx_material_plane_stress_update(
            &resolved, perturbed, &zero, 0.0, 0.0, &zz, &plus, &error);
        if (status == CCX_OK) {
            perturbed[k] -= 2.0e-7;
            status = ccx_material_plane_stress_update(
                &resolved, perturbed, &zero, 0.0, 0.0, &zz, &minus, &error);
        }
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (index = 0; index < 3; ++index) {
            i = (index == 0) ? 0 : (index == 1 ? 1 : 3);
            j = (k == 0) ? 0 : (k == 1 ? 1 : 3);
            MAT_CHECK(fabs((plus.stress[i] - minus.stress[i]) / 2.0e-7 -
                           result.tangent[i * 6 + j]) <=
                          2.0e-3 * fmax(1.0, fabs(result.tangent[i * 6 + j])),
                      "平面应力多轴缩聚切线应与应变差分一致");
        }
    }
    ccx_model_free(&model);

    MAT_REQUIRE(build_plane_stress_model(&model, 0, &error),
                "构造平面应力单轴模型失败");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &zero, 0.02, 0.05, 0.05, &lateral, &zz_out,
                    &load_result, &error),
                error.message);
    sigma_load = 200.0 + 1000.0 * (200000.0 * 0.02 - 200.0) /
                               (200000.0 + 1000.0);
    ep_load = (sigma_load - 200.0) / 1000.0;
    lateral_load = -0.3 * sigma_load / 200000.0 - 0.5 * ep_load;
    MAT_CHECK(fabs(load_result.stress[0] - sigma_load) <=
                  1.0e-5 * sigma_load &&
                  fabs(load_result.stress[1]) < 1.0e-6 &&
                  fabs(load_result.stress[2]) < 1.0e-9,
              "平面应力单轴加载应力应满足 σxx=σy(εp)、σyy=σzz=0");
    MAT_CHECK(fabs(load_result.history.equivalent_plastic_strain - ep_load) <
                  1.0e-7,
              "平面应力单轴加载 PEEQ 应满足 ε=σ/E+εp");
    MAT_CHECK(fabs(lateral - lateral_load) < 1.0e-7 &&
                  fabs(zz_out - lateral_load) < 1.0e-7,
              "平面应力单轴横向和面外应变应满足 -νσ/E-0.5εp");
    history = load_result.history;
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &history, 0.019, 0.05, 0.1, &lateral, &zz_out,
                    &unload_result, &error),
                error.message);
    sigma_unload = sigma_load + 200000.0 * (0.019 - 0.02);
    lateral_unload = -0.3 * sigma_unload / 200000.0 - 0.5 * ep_load;
    MAT_CHECK(fabs(unload_result.stress[0] - sigma_unload) <=
                  1.0e-4 * sigma_load,
              "平面应力单轴卸载应力应按弹性模量线性回退");
    MAT_CHECK(fabs(unload_result.history.equivalent_plastic_strain - ep_load) <
                  1.0e-8,
              "平面应力单轴弹性卸载 PEEQ 应保持不变");
    MAT_CHECK(fabs(lateral - lateral_unload) < 1.0e-7 &&
                  fabs(zz_out - lateral_unload) < 1.0e-7,
              "平面应力单轴卸载横向应变应包含弹性恢复");
    history = unload_result.history;
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &history, 0.02, 0.05, 0.15, &lateral_reload,
                    &zz_out, &reload_result, &error),
                error.message);
    MAT_CHECK(fabs(reload_result.stress[0] - sigma_load) <=
                  1.0e-5 * sigma_load &&
                  fabs(lateral_reload - lateral_load) < 1.0e-7 &&
                  fabs(reload_result.history.equivalent_plastic_strain -
                       ep_load) < 1.0e-7,
              "平面应力单轴再加载应恢复加载峰值状态");
    ccx_model_free(&model);

    axial_path[0] = 0.02;
    axial_path[1] = -0.01;
    axial_path[2] = 0.02;
    for (m = 1; m <= 2; ++m) {
        MAT_REQUIRE(build_plane_stress_model(&model, m, &error),
                    "构造平面应力随动/混合循环模型失败");
        MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 0.0,
                                                      &resolved, &error) ==
                        CCX_OK,
                    error.message);
        ccx_material_history_init(&history);
        memset(&previous, 0, sizeof(previous));
        peeq_first = 0.0;
        peeq_last = 0.0;
        for (step = 0; step < 3; ++step) {
            MAT_REQUIRE(solve_plane_stress_uniaxial(
                            &resolved, &history, axial_path[step], 0.05,
                            0.05 * (double)(step + 1), &lateral, &zz_out,
                            &result, &error),
                        error.message);
            MAT_CHECK(fabs(result.stress[1]) < 1.0e-6 &&
                          fabs(result.stress[2]) < 1.0e-9 &&
                          fabs(lateral - zz_out) < 1.0e-7,
                      "平面应力随动/混合循环应满足单轴应力条件");
            memset(strain3d, 0, sizeof(strain3d));
            strain3d[0] = axial_path[step];
            strain3d[1] = lateral;
            strain3d[2] = zz_out;
            status = ccx_material_solid_update_step(
                &resolved, strain3d, &history, 0.05,
                0.05 * (double)(step + 1), &raw3d, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < 6; ++j) {
                MAT_CHECK(fabs(result.stress[j] - raw3d.stress[j]) <=
                              1.0e-5 *
                                  fmax(1.0, fabs(raw3d.stress[j])),
                          "平面应力随动/混合应力应与同应变三维更新一致");
                MAT_CHECK(fabs(result.history.plastic_strain[j] -
                               raw3d.history.plastic_strain[j]) < 1.0e-6 &&
                              fabs(result.history.back_stress[j] -
                                   raw3d.history.back_stress[j]) < 1.0e-5,
                          "平面应力随动/混合塑性应变和背应力应与三维更新一致");
            }
            MAT_CHECK(fabs(result.history.equivalent_plastic_strain -
                           raw3d.history.equivalent_plastic_strain) < 1.0e-7,
                      "平面应力随动/混合 PEEQ 应与三维更新一致");
            relative_mises = plane_stress_relative_mises(
                result.stress, result.history.back_stress);
            radius = (m == 1)
                         ? 200.0
                         : 200.0 + 1000.0 *
                                       result.history.equivalent_plastic_strain;
            MAT_CHECK(fabs(relative_mises - radius) <= 1.0e-4 * radius,
                      "平面应力随动/混合返回映射应满足屈服条件");
            MAT_CHECK(plane_stress_tangent_shape_ok(&result),
                      "平面应力随动/混合切线应对称且非面内条目为零");
            if (step == 0) {
                peeq_first = result.history.equivalent_plastic_strain;
            }
            peeq_last = result.history.equivalent_plastic_strain;
            history = result.history;
            previous = result;
        }
        MAT_CHECK(peeq_last > peeq_first,
                  "平面应力随动/混合反向再加载应增加累计塑性应变");
        MAT_CHECK(fabs(previous.stress[0] - result.stress[0]) < 1.0e-10,
                  "平面应力随动/混合末步结果应保留");
        ccx_model_free(&model);
    }

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建温度相关平面应力模型");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, 200000.0, 0.3, &error) ==
                    CCX_OK,
                "应能定义温度相关平面应力弹性常数");
    MAT_REQUIRE(ccx_model_set_plastic_hardening(
                    &model, 0, CCX_PLASTIC_HARDENING_ISOTROPIC, &error) ==
                    CCX_OK,
                "应能设置温度相关平面应力硬化类型");
    MAT_REQUIRE(ccx_model_add_plastic_point_temperature(
                    &model, 0, 200.0, 0.0, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 300.0, 0.1, 0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 100.0, 0.0, 100.0, 1, &error) == CCX_OK &&
                    ccx_model_add_plastic_point_temperature(
                        &model, 0, 200.0, 0.1, 100.0, 1, &error) == CCX_OK,
                "应能加入温度相关塑性硬化数据");
    MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0], 100.0,
                                                  &resolved, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(solve_plane_stress_uniaxial(
                    &resolved, &zero, 0.01, 0.0, 0.0, &lateral_solved,
                    &zz_out, &result, &error),
                error.message);
    ep_temp = (200000.0 * 0.01 - 100.0) / (200000.0 + 1000.0);
    sigma_temp = 100.0 + 1000.0 * ep_temp;
    lateral_temp = -0.3 * sigma_temp / 200000.0 - 0.5 * ep_temp;
    MAT_CHECK(fabs(result.stress[0] - sigma_temp) <= 1.0e-5 * sigma_temp &&
                  fabs(result.stress[1]) < 1.0e-6 &&
                  fabs(result.stress[2]) < 1.0e-9,
              "100 度平面应力单轴应力应符合温度相关曲线");
    MAT_CHECK(fabs(result.history.equivalent_plastic_strain - ep_temp) <
                  1.0e-7 &&
                  fabs(lateral_solved - lateral_temp) < 1.0e-7 &&
                  fabs(lateral_temp - zz_out) < 1.0e-7,
              "100 度平面应力塑性应变和面外应变应符合温度相关解析");
    ccx_model_free(&model);
}


/*
 * 测试 CPS4 两单元条带和 CPS8 单元素的平面应力加载-卸载-再加载循环、
 * 卸载残余、反力、节点外推和 DAT/FRD 输出。
 * 载荷通过振幅从零到峰值再卸载并再加载，峰值应力 260、等效塑性应变 0.06；
 * 检查 σyy=σzz=0、横向和面外应变、塑性应变分量、卸载后应力和残余变形，
 * 并与直接加载保持算例比较弹性卸载再加载后的状态一致性。
 */
static void test_plane_stress_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const meshes[2] = {plane_stress_strip_mesh_2d,
                                          plane_stress_cps8_mesh_2d};
    static const char *const cloads[2] = {
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n",
        "*CLOAD,AMPLITUDE=A1\n2,1,43.3333333333333\n3,1,43.3333333333333\n"
        "6,1,173.3333333333333\n"};
    const double stress_peak = 260.0;
    const double peeq_peak = 0.06;
    const double strain_axial = 260.0 / 200000.0 + 0.06;
    const double strain_lateral = -0.3 * 260.0 / 200000.0 - 0.03;
    const double x_node3[2] = {2.0, 1.0};
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double nodal_peeq[64];
    double cycle_stress[6];
    double cycle_strain[6];
    double cycle_plastic[6];
    double cycle_peeq;
    double cycle_u;
    double reaction_left;
    double residual_peeq;
    double residual_stress[6];
    double residual_strain[6];
    size_t base_index;
    int status;
    int config;
    int e;
    int ip;
    int i;
    int j;

    for (config = 0; config < 2; ++config) {
        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_cycle, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default,
                                  config == 0 ? file_block : ""),
                    "构造平面应力循环塑性输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_cycle.inp"
                                          : "mat_cps8_strip_cycle.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "平面应力循环塑性应标记材料非线性并满足残差");
        MAT_CHECK(result.history_count > 0,
                  "平面应力循环应记录增量历史");
        for (j = 0; j < 6; ++j) {
            cycle_stress[j] = result.element_stress[j];
            cycle_strain[j] = result.element_strain[j];
            cycle_plastic[j] = result.element_plastic_strain[j];
        }
        cycle_peeq = result.element_equivalent_plastic_strain[0];
        cycle_u = result.displacements[2 * 3];
        MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                      fabs(cycle_stress[1]) < 1.0e-5 &&
                      fabs(cycle_stress[2]) < 1.0e-6,
                  "平面应力循环峰值应得到 σxx=260、σyy≈0 和 σzz≈0");
        MAT_CHECK(fabs(cycle_strain[0] - strain_axial) < 1.0e-7 &&
                      fabs(cycle_strain[1] - strain_lateral) < 1.0e-7 &&
                      fabs(cycle_strain[2] - strain_lateral) < 1.0e-7,
                  "平面应力循环应变应满足单轴解析横向和面外收缩");
        MAT_CHECK(fabs(cycle_peeq - peeq_peak) < 1.0e-7,
                  "平面应力循环 PEEQ 应等于单轴解析值");
        MAT_CHECK(fabs(cycle_plastic[0] - peeq_peak) < 1.0e-6 &&
                      fabs(cycle_plastic[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                      fabs(cycle_plastic[2] + 0.5 * peeq_peak) < 1.0e-6,
                  "平面应力循环塑性应变应满足不可压缩单轴解析值");
        MAT_CHECK(fabs(cycle_u - strain_axial * x_node3[config]) < 1.0e-6,
                  "平面应力循环右端位移应符合轴向应变");
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            for (ip = 0; ip < count; ++ip) {
                base_index = ((size_t)offset + (size_t)ip) * 6;
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)offset + (size_t)ip] -
                               peeq_peak) < 1.0e-7,
                          "平面应力循环各积分点 PEEQ 应一致");
                MAT_CHECK(fabs(result.element_stress[base_index] -
                               stress_peak) < 1.0e-4 &&
                              fabs(result.element_stress[base_index + 1]) <
                                  1.0e-5 &&
                              fabs(result.element_stress[base_index + 2]) <
                                  1.0e-6,
                          "平面应力循环各积分点应力应一致且面外为零");
                MAT_CHECK(fabs(result.element_strain[base_index + 2] -
                               strain_lateral) < 1.0e-7,
                          "平面应力循环各积分点面外总应变应一致");
            }
        }
        reaction_left = 0.0;
        if (config == 0) {
            reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
        } else {
            reaction_left = result.reactions[0 * 3] +
                            result.reactions[3 * 3] +
                            result.reactions[7 * 3];
        }
        MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
                  "平面应力循环固定端反力应平衡 260 轴向载荷");
        if (config == 0) {
            snprintf(base, sizeof(base), "%s/mat_cps_strip_cycle",
                     g_mat_workdir);
            status = ccx_output_write_results(&model, &spec, &result, base,
                                              &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            snprintf(path, sizeof(path), "%s.dat", base);
            MAT_CHECK(file_contains(path, "displacements") &&
                          file_contains(path, "stresses") &&
                          file_contains(path, "strains") &&
                          file_contains(path, "equivalent plastic strain"),
                      "平面应力塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
            snprintf(path, sizeof(path), "%s.frd", base);
            MAT_CHECK(file_contains(path, " -4  DISP") &&
                          file_contains(path, " -4  STRESS") &&
                          file_contains(path, " -4  TOSTRAIN") &&
                          file_contains(path, " -4  PE"),
                      "平面应力塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
            MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model,
                                                   nodal_peeq),
                        "应能读取平面应力塑性 FRD 的 PE 标量块");
            for (i = 0; i < model.node_count; ++i) {
                MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                          "平面应力 FRD 节点 PEEQ 应与积分点一致");
                MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                               cycle_peeq) < 1.0e-6,
                          "平面应力节点平均 PEEQ 应与积分点一致");
                MAT_CHECK(fabs(result.nodal_stress[i * 6] - stress_peak) <
                              1.0e-4 * stress_peak,
                          "平面应力节点平均应力应与积分点一致");
                MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5,
                          "平面应力节点外推 σzz 应接近零");
                MAT_CHECK(fabs(result.nodal_strain[i * 6 + 2] -
                               strain_lateral) < 1.0e-6,
                          "平面应力节点外推面外应变应与积分点一致");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_hold, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default, ""),
                    "构造平面应力加载保持输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_hold.inp"
                                          : "mat_cps8_strip_hold.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                       cycle_peeq) < 1.0e-7,
                  "平面应力弹性卸载再加载后的 PEEQ 应与保持参考一致");
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                          1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                          fabs(result.element_plastic_strain[j] -
                               cycle_plastic[j]) <= 1.0e-6 &&
                          fabs(result.element_strain[j] - cycle_strain[j]) <=
                              1.0e-6,
                      "平面应力弹性卸载再加载后的应力和应变应与参考一致");
        }
        MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
                  "平面应力弹性卸载再加载后的位移应与参考一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_case(text, sizeof(text), meshes[config],
                                  material_2d_j2_isotropic,
                                  plane_strip_section_2d, boundary_free,
                                  amplitude_unload, "", "*STATIC,DIRECT",
                                  "0.05,1.,0.05,0.05", cloads[config], "",
                                  print_block_2d_default, ""),
                    "构造平面应力卸载塑性输入失败");
        status = run_mat_case(config == 0 ? "mat_cps4_strip_unload.inp"
                                          : "mat_cps8_strip_unload.inp",
                              text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.max_free_residual < 1.0e-6,
                  "平面应力卸载塑性应满足残差");
        for (j = 0; j < 6; ++j) {
            residual_stress[j] = result.element_stress[j];
            residual_strain[j] = result.element_strain[j];
        }
        residual_peeq = result.element_equivalent_plastic_strain[0];
        MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                      fabs(residual_stress[1]) < 1.0e-5 &&
                      fabs(residual_stress[2]) < 1.0e-6,
                  "平面应力卸载到零外载后应力应回到零");
        MAT_CHECK(fabs(residual_peeq - peeq_peak) < 1.0e-7 &&
                      fabs(residual_strain[0] - peeq_peak) < 1.0e-6 &&
                      fabs(residual_strain[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                      fabs(residual_strain[2] + 0.5 * peeq_peak) < 1.0e-6,
                  "平面应力卸载后应保留塑性应变且无弹性应变");
        MAT_CHECK(fabs(result.displacements[2 * 3] -
                       peeq_peak * x_node3[config]) < 1.0e-6,
                  "平面应力卸载后应保留轴向残余位移");
        reaction_left = 0.0;
        if (config == 0) {
            reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
        } else {
            reaction_left = result.reactions[0 * 3] +
                            result.reactions[3 * 3] +
                            result.reactions[7 * 3];
        }
        MAT_CHECK(fabs(reaction_left) < 1.0e-4,
                  "平面应力卸载到零外载后固定端反力应为零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}


/*
 * 测试平面应力完全积分实体的热膨胀、温度相关塑性和初始温度行为。
 * 自由热膨胀检查 σxx=σyy=σzz=0 和三个方向总应变为 αΔT；固定横向应变的
 * 温度 ramp 算例与平面应力增量历史重放比较应力、塑性应变、PEEQ 和面外
 * 应变，并检查 NT/ROT/PEEQ 的 DAT/FRD 输出和节点外推；初温 100 算例与
 * 100 度温度相关材料点比较。
 */
static void test_plane_stress_temperature(void)
{
    static const char *const free_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e9,0.\n2.e9,0.1\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const initial_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n200000.,0.3,0.\n100000.,0.3,100.\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const free_boundary = "*BOUNDARY\n1,1,2\n2,2,2\n";
    static const char *const boundary_initial =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_ramp =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step = "*TEMPERATURE\nNALL,100.\n";
    static const char *const print_block =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const file_block =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult replay;
    double replay_zz;
    double strain[6];
    double nodal_peeq[64];
    int status;
    int i;
    int j;

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_quad_mesh_2d,
                              free_material, plane_strip_section_2d,
                              free_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              print_block_2d_default, ""),
                "构造平面应力自由热膨胀输入失败");
    status = run_mat_case("mat_cps_free_thermal.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力自由热膨胀应满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.001) < 1.0e-12 &&
                  fabs(strain[1] - 0.001) < 1.0e-12 &&
                  fabs(strain[2] - 0.001) < 1.0e-12 &&
                  fabs(strain[3]) < 1.0e-12 &&
                  fabs(strain[4]) < 1.0e-12 &&
                  fabs(strain[5]) < 1.0e-12,
              "平面应力自由热膨胀总应变应为 αΔT 且无剪切");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j]) < 1.0e-5,
                  "平面应力自由热膨胀应力应为零");
    }
    MAT_CHECK(result.element_equivalent_plastic_strain[0] < 1.0e-12,
              "平面应力自由热膨胀不应产生塑性应变");
    MAT_CHECK(fabs(result.displacements[1 * 3] - 0.001) < 1.0e-10 &&
                  fabs(result.displacements[2 * 3] - 0.001) < 1.0e-10 &&
                  fabs(result.displacements[2 * 3 + 1] - 0.001) < 1.0e-10,
              "平面应力自由热膨胀节点位移应与热应变一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_strip_mesh_2d,
                              initial_temperature_material,
                              plane_strip_section_2d, boundary_initial, "",
                              "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05",
                              "", "", print_block_2d_default, ""),
                "构造平面应力初始温度塑性输入失败");
    status = run_mat_case("mat_cps_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力初始温度塑性应满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.005, 100.0, 0.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "平面应力初始温度应力应与 100 度增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "平面应力初始温度塑性应变应与材料点重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "平面应力初始温度 PEEQ 和面外应变应与材料点重放一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              boundary_ramp, "", "", "*STATIC,DIRECT",
                              "0.05,1.,0.05,0.05", "", temperature_step,
                              print_block, file_block),
                "构造平面应力温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cps_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "平面应力温度 ramp 塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10,
              "平面应力温度 ramp 总应变应符合固定横向边界");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.01, 0.0, 100.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "平面应力温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "平面应力温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "平面应力温度 ramp PEEQ 应与增量历史重放一致");
    MAT_CHECK(fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "平面应力温度 ramp 面外总应变应与增量历史重放一致");
    MAT_CHECK(fabs(result.element_stress[2]) < 1.0e-6,
              "平面应力温度 ramp σzz 应为零");
    snprintf(base, sizeof(base), "%s/mat_cps_temp_ramp", g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time"),
              "平面应力塑性 DAT 应包含节点温度块");
    MAT_CHECK(file_contains(path, "         1  1.000000E+02"),
              "平面应力塑性 DAT 节点总温度应为 100");
    MAT_CHECK(file_contains(path, "rotations (rotx,roty,rotz)"),
              "平面应力塑性 DAT 应包含节点转角块");
    MAT_CHECK(file_contains(path, "equivalent plastic strain"),
              "平面应力塑性 DAT 应包含 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "平面应力塑性 FRD 应包含位移、转角、温度、应力和应变块");
    MAT_CHECK(file_contains(path, " -1         1 1.00000E+02"),
              "平面应力塑性 FRD 节点温度应为 100");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取平面应力塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "平面应力温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "平面应力温度算例节点应力外推应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5,
                  "平面应力温度算例节点外推 σzz 应接近零");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 计算矩阵与向量乘积的最大绝对分量。
 * matrix：count*count 行主序矩阵；vector：count 长度向量；count：矩阵维数。
 * 返回值：各分量绝对值的最大值，用于检查沙漏刚度对刚体和线性场的零作用。
 */
static double max_matrix_vector_residual(const double *matrix,
                                         const double *vector, int count)
{
    double maximum = 0.0;
    int i;
    int j;

    for (i = 0; i < count; ++i) {
        double value = 0.0;
        for (j = 0; j < count; ++j) {
            value += matrix[(size_t)i * (size_t)count + (size_t)j] *
                     vector[j];
        }
        if (fabs(value) > maximum) {
            maximum = fabs(value);
        }
    }
    return maximum;
}

/*
 * 计算向量关于对称矩阵的二次型。
 * matrix：count*count 行主序矩阵；vector：count 长度向量；count：矩阵维数。
 * 返回值：v^T K v，用于核对沙漏模态的稳定能量。
 */
static double matrix_quadratic_form(const double *matrix,
                                    const double *vector, int count)
{
    double energy = 0.0;
    int i;
    int j;

    for (i = 0; i < count; ++i) {
        double value = 0.0;
        for (j = 0; j < count; ++j) {
            value += matrix[(size_t)i * (size_t)count + (size_t)j] *
                     vector[j];
        }
        energy += vector[i] * value;
    }
    return energy;
}

/*
 * 构造轴对称厚壁圆筒内压塑性输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CAX4、CAX4R、CAX8 或
 * CAX8R。返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 圆筒内半径 1、外半径 2、高度 1：四节点类型使用 4 个径向单元，八节点类型
 * 使用 2 个径向单元；底边轴向约束、顶边自由，内表面 EINNER 施加 P4 压力 110；
 * 材料为各向同性 J2 塑性 E=200000、ν=0.3、屈服应力 200+1000*εp；分析步为
 * *STATIC,DIRECT 十增量并写出 S、E、PEEQ 打印和文件输出。
 */
static int build_axisym_cylinder_plastic_case(char *buffer, size_t size,
                                              const char *element_type)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    char mesh[2048];
    size_t used = 0;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL) {
        return 0;
    }
    if (info->family == CCX_SHAPE_QUAD4) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.25,0\n3,1.5,0\n4,1.75,0\n5,2,0\n"
                "6,1,1\n7,1.25,1\n8,1.5,1\n9,1.75,1\n10,2,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
                "*NSET,NSET=NBOT\n1,2,3,4,5\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else if (info->family == CCX_SHAPE_QUAD8) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.5,0\n3,1.5,1\n4,1,1\n5,1.25,0\n"
                "6,1.5,0.5\n7,1.25,1\n8,1,0.5\n9,2,0\n10,2,1\n"
                "11,1.75,0\n12,2,0.5\n13,1.75,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
                "*NSET,NSET=NBOT\n1,2,5,9,11\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else {
        return 0;
    }
    return build_2d_case(
        buffer, size, mesh,
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n",
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.0\n",
        "*BOUNDARY\nNBOT,2,2\n", "", "", "*STATIC,DIRECT",
        "0.05,1.,0.05,0.05", "", "*DLOAD\nEINNER,P4,110.\n",
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n",
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n");
}

/*
 * 测试二维减缩积分实体 CPS4R/CPE4R/CAX4R/CAX8R 的 J2 塑性正例。
 * 覆盖各向同性、随动、混合硬化；检查积分点数量（1/1/1/4）、应力、应变、
 * 塑性应变、PEEQ、平面应力面外应力和应变、平面应变 εzz、轴对称单轴解析、
 * 材料点一致性以及与完全积分单元在均匀应变场下的结果一致性。
 */
static void test_2d_reduced_plastic_element_types(void)
{
    static const char *const types[4] = {"CPS4R", "CPE4R", "CAX4R",
                                         "CAX8R"};
    static const int expected_ip[4] = {1, 1, 1, 4};
    static const char *const materials[3] = {
        material_2d_j2_isotropic, material_2d_j2_kinematic,
        material_2d_j2_combined
    };
    static const char *const pairs[4][2] = {
        {"CPS4R", "CPS4"}, {"CPE4R", "CPE4"},
        {"CAX4R", "CAX4"}, {"CAX8R", "CAX8"}
    };
    const double young = 200000.0;
    const double poisson = 0.3;
    const double yield0 = 200.0;
    const double slope = 1000.0;
    const double axial = 0.01;
    const double ep_iso = (young * axial - yield0) / (young + slope);
    const double sigma_iso = yield0 + slope * ep_iso;
    const double lat_iso = -poisson * sigma_iso / young - 0.5 * ep_iso;
    const double ep_comb = (young * axial - yield0) /
                           (young + 3.0 * slope);
    const double sigma_comb = yield0 + 3.0 * slope * ep_comb;
    const double lat_comb = -poisson * sigma_comb / young -
                            0.5 * ep_comb;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel full_model;
    CcxAnalysisSpec full_spec;
    CcxStaticResult full_result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double stress[6];
    double plastic[6];
    double ep;
    double sigma;
    double lateral;
    int axial_component;
    int lateral_component[2];
    size_t base;
    int status;
    int i;
    int m;
    int ip;
    int j;

    for (m = 0; m < 3; ++m) {
        for (i = 0; i < 4; ++i) {
            MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                           materials[m], ""),
                        "构造二维减缩单元塑性类型算例失败");
            snprintf(name, sizeof(name), "mat_red_type_%s_%d.inp", types[i],
                     m);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "二维减缩单元塑性算例应标记材料非线性并满足残差");
            MAT_CHECK(model.element_count == 1,
                      "二维减缩单元类型算例应只有一个单元");
            MAT_CHECK(result.element_ip_count[0] == expected_ip[i] &&
                          result.element_ip_offset[1] ==
                              (ccx_int)expected_ip[i],
                      "二维减缩单元积分点数量或不变量偏移错误");
            ep = (m == 2) ? ep_comb : ep_iso;
            sigma = (m == 2) ? sigma_comb : sigma_iso;
            lateral = (m == 2) ? lat_comb : lat_iso;
            for (ip = 0; ip < expected_ip[i]; ++ip) {
                base = (size_t)ip * 6;
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[base + (size_t)j];
                    stress[j] = result.element_stress[base + (size_t)j];
                    plastic[j] = result.element_plastic_strain[base +
                                                              (size_t)j];
                }
                if (m == 0) {
                    status = evaluate_material_point(&model, 0.0, strain,
                                                     &point, &error);
                    MAT_REQUIRE(status == CCX_OK, error.message);
                    for (j = 0; j < 6; ++j) {
                        MAT_CHECK(fabs(stress[j] - point.stress[j]) <=
                                      1.0e-5 *
                                          fmax(1.0, fabs(point.stress[j])),
                                  "二维减缩积分点应力应与材料点更新一致");
                        MAT_CHECK(fabs(plastic[j] -
                                       point.history.plastic_strain[j]) <=
                                      1.0e-5,
                                  "二维减缩塑性应变应与材料点更新一致");
                    }
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)ip] -
                                   point.history.equivalent_plastic_strain) <=
                                  1.0e-6,
                              "二维减缩 PEEQ 应与材料点更新一致");
                }
                if (strcmp(types[i], "CPE4R") != 0) {
                    if (strcmp(types[i], "CPS4R") == 0) {
                        axial_component = 0;
                        lateral_component[0] = 1;
                        lateral_component[1] = 2;
                    } else {
                        axial_component = 1;
                        lateral_component[0] = 0;
                        lateral_component[1] = 2;
                    }
                    MAT_CHECK(fabs(stress[axial_component] - sigma) <=
                                  1.0e-5 * fmax(1.0, fabs(sigma)) &&
                                  fabs(stress[lateral_component[0]]) < 1.0e-5 &&
                                  fabs(stress[lateral_component[1]]) < 1.0e-5,
                              "二维减缩单轴应力应满足 σxx=σ(εp)、σyy=σzz=0");
                    MAT_CHECK(fabs(strain[axial_component] - axial) <
                                  1.0e-10 &&
                                  fabs(strain[lateral_component[0]] -
                                       lateral) < 1.0e-6 &&
                                  fabs(strain[lateral_component[1]] -
                                       lateral) < 1.0e-6,
                              "二维减缩单轴横向和面外应变应等于解析值");
                    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                       (size_t)ip] - ep) < 1.0e-6 &&
                                  fabs(plastic[axial_component] - ep) <
                                      1.0e-5 &&
                                  fabs(plastic[lateral_component[0]] +
                                       0.5 * ep) < 1.0e-5 &&
                                  fabs(plastic[lateral_component[1]] +
                                       0.5 * ep) < 1.0e-5,
                              "二维减缩 PEEQ 和塑性应变应满足单轴解析");
                } else {
                    MAT_CHECK(fabs(strain[2]) < 1.0e-10 &&
                                  fabs(stress[1]) < 1.0e-5 &&
                                  stress[0] > 0.0 &&
                                  result.element_equivalent_plastic_strain[
                                      (size_t)ip] > 0.0,
                              "CPE4R 应满足 εzz=0、σyy=0 并发生塑性流动");
                }
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), pairs[i][0],
                                       material_2d_j2_isotropic, ""),
                    "构造二维减缩单元对比算例失败");
        snprintf(name, sizeof(name), "mat_red_pair_%s.inp", pairs[i][0]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), pairs[i][1],
                                       material_2d_j2_isotropic, ""),
                    "构造二维完全积分对比算例失败");
        snprintf(name, sizeof(name), "mat_red_pair_%s.inp", pairs[i][1]);
        status = run_mat_case(name, text, &full_model, &full_spec,
                              &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(model.node_count == full_model.node_count,
                  "减缩与完全积分单元节点数应相同");
        for (j = 0; j < model.node_count * 3; ++j) {
            MAT_CHECK(fabs(result.displacements[j] -
                           full_result.displacements[j]) <=
                          1.0e-8 * fmax(1.0,
                                        fabs(full_result.displacements[j])),
                      "均匀应变场下减缩与完全积分位移应一致");
        }
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(fabs(result.element_stress[j] -
                           full_result.element_stress[j]) <=
                          1.0e-5 * fmax(1.0,
                                        fabs(full_result.element_stress[j])),
                      "均匀应变场下减缩与完全积分应力应一致");
            MAT_CHECK(fabs(result.element_strain[j] -
                           full_result.element_strain[j]) <= 1.0e-7,
                      "均匀应变场下减缩与完全积分应变应一致");
        }
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                       full_result.element_equivalent_plastic_strain[0]) <
                      1.0e-7,
                  "均匀应变场下减缩与完全积分 PEEQ 应一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
    }
}

/*
 * 测试二维单点减缩单元的沙漏稳定性和非线性路径一致性。
 * 覆盖 CPS4R/CPE4R/CAX4R：沙漏刚度对称、非零、对刚体平移和常应变线性场零
 * 作用、对沙漏模态正稳定能量，CAX4R 径向沙漏能量包含环向 u_r/r 贡献；
 * 线性静力与高屈服非线性路径在叠加常应变和沙漏激发载荷时位移和反力一致；
 * 塑性材料在组合载荷下收敛且产生塑性应变；畸变网格非均匀载荷塑性算例收敛并
 * 满足整体平衡。
 */
static void test_2d_reduced_hourglass(void)
{
    static const char *const types[3] = {"CPS4R", "CPE4R", "CAX4R"};
    static const CcxElementType element_types[3] = {
        CCX_ELEMENT_CPS4R, CCX_ELEMENT_CPE4R, CCX_ELEMENT_CAX4R
    };
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const high_yield_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n1.e12,0.\n2.e12,0.1\n";
    static const char *const distorted_case =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n0.1,1.,0.1,0.1\n"
        "*CLOAD\n3,2,50.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n";
    static const char *const step_case =
        "*NODE,NSET=NALL\n"
        "1,0,0\n2,1.2,0.08\n3,0.92,1.12\n4,-0.06,0.9\n"
        "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n1,1,2,3,4\n"
        "*NSET,NSET=LEFT\n1,4\n*NSET,NSET=BOT\n1,2\n"
        "*NSET,NSET=RIGHT\n2,3\n"
        "*AMPLITUDE,NAME=A1\n0.,0.,0.5,0.,0.500001,1.,1.,1.\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.\n300.,0.1\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n"
        "*BOUNDARY,AMPLITUDE=A1\nRIGHT,1,1,0.02\n"
        "*STEP\n*STATIC,DIRECT\n0.05,1.,0.05,0.05\n"
        "*CLOAD\n3,2,50.\n"
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"
        "*END STEP\n";
    CcxMaterial material;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxStaticResult linear_result;
    CcxError error;
    double coordinates[4][3];
    double hourglass[64];
    double displacement[8];
    double linear_saved[12];
    double linear_reaction[12];
    double max_entry;
    double max_asymmetry;
    double energy_radial;
    double energy_axial;
    double max_peeq;
    double reaction_sum_x;
    double reaction_sum_y;
    int status;
    int i;
    int j;
    int node;
    int dof_count;
    int type_index;

    memset(&material, 0, sizeof(material));
    snprintf(material.name, sizeof(material.name), "EL");
    material.young = 1000.0;
    material.poisson = 0.3;
    material.elastic_defined = 1;
    ccx_error_init(&error);
    for (type_index = 0; type_index < 3; ++type_index) {
        CcxSolidGeometry geometry;
        int axisymmetric =
            (element_types[type_index] == CCX_ELEMENT_CAX4R);
        for (node = 0; node < 4; ++node) {
            if (axisymmetric) {
                coordinates[node][0] = (node == 1 || node == 2) ? 2.0 : 1.0;
                coordinates[node][1] = (node == 2 || node == 3) ? 1.0 : 0.0;
            } else {
                coordinates[node][0] = (node == 1 || node == 2) ? 1.0 : 0.0;
                coordinates[node][1] = (node == 2 || node == 3) ? 1.0 : 0.0;
            }
            coordinates[node][2] = 0.0;
        }
        status = ccx_solid_geometry_init(
            element_types[type_index],
            (const double (*)[3])coordinates, 4, 1.0, &geometry, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        dof_count = geometry.node_count * geometry.dof_per_node;
        MAT_REQUIRE(dof_count == 8, "二维减缩单元自由度数应为 8");
        status = ccx_solid_hourglass_stiffness(&geometry, &material,
                                               hourglass, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        max_entry = 0.0;
        max_asymmetry = 0.0;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value =
                    hourglass[(size_t)i * (size_t)dof_count + (size_t)j];
                if (fabs(value) > max_entry) {
                    max_entry = fabs(value);
                }
                if (fabs(value - hourglass[(size_t)j * (size_t)dof_count +
                                           (size_t)i]) > max_asymmetry) {
                    max_asymmetry = fabs(value -
                        hourglass[(size_t)j * (size_t)dof_count +
                                  (size_t)i]);
                }
            }
        }
        MAT_CHECK(max_entry > 1.0e-8, "二维减缩单元沙漏刚度应为非零");
        MAT_CHECK(max_asymmetry <= 1.0e-12 * max_entry,
                  "二维减缩单元沙漏刚度应保持对称");
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] =
                0.002 * geometry.node_coordinates[node][0] +
                0.0004 * geometry.node_coordinates[node][1];
            displacement[node * 2 + 1] =
                -0.0005 * geometry.node_coordinates[node][0] +
                0.001 * geometry.node_coordinates[node][1];
        }
        MAT_CHECK(max_matrix_vector_residual(hourglass, displacement,
                                             dof_count) <=
                      1.0e-10 * max_entry,
                  "沙漏刚度不应对常应变线性场产生节点力");
        for (i = 0; i < dof_count; ++i) {
            displacement[i] = 1.0;
        }
        MAT_CHECK(max_matrix_vector_residual(hourglass, displacement,
                                             dof_count) <=
                      1.0e-10 * max_entry,
                  "沙漏刚度不应对刚体平移产生节点力");
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < 4; ++node) {
            displacement[node * 2] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_radial = matrix_quadratic_form(hourglass, displacement,
                                              dof_count);
        memset(displacement, 0, sizeof(displacement));
        for (node = 0; node < 4; ++node) {
            displacement[node * 2 + 1] = (node % 2 == 0) ? 1.0 : -1.0;
        }
        energy_axial = matrix_quadratic_form(hourglass, displacement,
                                             dof_count);
        MAT_CHECK(energy_radial > 0.0 && energy_axial > 0.0,
                  "沙漏模态应具有正稳定能量");
        if (axisymmetric) {
            MAT_CHECK(energy_radial > energy_axial,
                      "CAX4R 径向沙漏能量应包含环向 u_r/r 项贡献");
        }
    }

    for (type_index = 0; type_index < 3; ++type_index) {
        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        elastic_material, 1),
                    "构造二维减缩线弹性沙漏算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_lin_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &linear_model, &linear_spec,
                              &linear_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(linear_result.is_nonlinear == 0,
                  "线弹性减缩沙漏算例应按线性静力求解");
        for (i = 0; i < 12; ++i) {
            linear_saved[i] = linear_result.displacements[i];
            linear_reaction[i] = linear_result.reactions[i];
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        high_yield_material, 0),
                    "构造二维减缩高屈服沙漏算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_hy_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "高屈服非线性减缩沙漏算例应满足残差");
        for (i = 0; i < 12; ++i) {
            MAT_CHECK(fabs(result.displacements[i] - linear_saved[i]) <=
                          1.0e-8 * fmax(1.0, fabs(linear_saved[i])),
                      "非线性路径位移应与含沙漏线性刚度解一致");
            MAT_CHECK(fabs(result.reactions[i] - linear_reaction[i]) <=
                          1.0e-6 * fmax(1.0, fabs(linear_reaction[i])),
                      "非线性路径反力应与含沙漏线性刚度解一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[type_index],
                        material_2d_j2_isotropic, 0),
                    "构造二维减缩组合载荷塑性算例失败");
        snprintf(name, sizeof(name), "mat_red_hg_pl_%s.inp",
                 types[type_index]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_nonlinear == 1 &&
                      result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-5,
                  "二维减缩组合载荷塑性应满足残差");
        max_peeq = 0.0;
        for (i = 0; i < model.element_count; ++i) {
            int offset = (int)result.element_ip_offset[i];
            for (j = 0; j < result.element_ip_count[i]; ++j) {
                double value = result.element_equivalent_plastic_strain[
                    (size_t)offset + (size_t)j];
                if (value > max_peeq) {
                    max_peeq = value;
                }
            }
        }
        MAT_CHECK(max_peeq > 1.0e-4,
                  "二维减缩组合载荷应产生塑性应变");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    status = run_mat_case("mat_red_hg_distorted.inp", distorted_case,
                          &model, &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "畸变减缩网格非均匀载荷塑性应满足残差");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "畸变减缩单元应使用单点积分并产生塑性应变");
    reaction_sum_x = 0.0;
    reaction_sum_y = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        reaction_sum_x += result.reactions[node * 3];
        reaction_sum_y += result.reactions[node * 3 + 1];
    }
    MAT_CHECK(fabs(reaction_sum_x) < 1.0e-4 &&
                  fabs(reaction_sum_y + 50.0) < 1.0e-4,
              "畸变减缩网格反力应与外载平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    status = run_mat_case("mat_red_hg_step.inp", step_case, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "阶跃位移畸变减缩网格塑性应满足残差");
    MAT_CHECK(result.element_ip_count[0] == 1 &&
                  result.element_equivalent_plastic_strain[0] > 1.0e-4,
              "阶跃位移畸变减缩单元应使用单点积分并产生塑性应变");
    reaction_sum_x = 0.0;
    reaction_sum_y = 0.0;
    for (node = 0; node < model.node_count; ++node) {
        reaction_sum_x += result.reactions[node * 3];
        reaction_sum_y += result.reactions[node * 3 + 1];
    }
    MAT_CHECK(fabs(reaction_sum_x) < 1.0e-4 &&
                  fabs(reaction_sum_y + 50.0) < 1.0e-4,
              "阶跃位移畸变减缩网格反力应与外载平衡");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维减缩单元 CPS4R 与 CPE4R 的循环加载-卸载-再加载、残余、反力、
 * 一致切线和结果输出。
 * CPS4R 两单元条带在平面应力单轴循环下检查 σxx、σyy=σzz=0、横向和面外
 * 应变、PEEQ、塑性应变、加载保持一致性、卸载残余以及 DAT/FRD、节点 PEEQ
 * 和应力外推；CPE4R 两单元条带在平面应变循环下检查 σyy=0、σzz 约束应力、
 * εzz=0、加载保持一致性、卸载残余和反力平衡。
 */
static void test_2d_reduced_cycle_and_output(void)
{
    static const char *const amplitude_cycle =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,1.\n";
    static const char *const amplitude_unload =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,0.7,0.,1.,0.\n";
    static const char *const amplitude_hold =
        "*AMPLITUDE,NAME=A1\n0.,0.,0.4,1.,1.,1.\n";
    static const char *const boundary_free =
        "*BOUNDARY\nLEFT,1,1\n1,2,2\n";
    static const char *const cload =
        "*CLOAD,AMPLITUDE=A1\n3,1,130.\n6,1,130.\n";
    static const char *const file_block =
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n";
    const double stress_peak = 260.0;
    const double peeq_peak = 0.06;
    const double strain_axial = 260.0 / 200000.0 + peeq_peak;
    const double strain_lateral = -0.3 * 260.0 / 200000.0 -
                                  0.5 * peeq_peak;
    char text[8192];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    double strain[6];
    double cycle_stress[6];
    double cycle_strain[6];
    double cycle_plastic[6];
    double cycle_peeq;
    double cycle_u;
    double residual_stress[6];
    double residual_strain[6];
    double residual_peeq;
    double nodal_peeq[64];
    double reaction_left;
    double reaction_right;
    size_t base_index;
    int status;
    int i;
    int j;
    int e;

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_cycle, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, file_block),
                "构造 CPS4R 循环塑性输入失败");
    status = run_mat_case("mat_cps4r_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 循环塑性应标记材料非线性并满足残差");
    MAT_CHECK(result.history_count > 0,
              "CPS4R 循环应记录增量历史");
    for (e = 0; e < model.element_count; ++e) {
        MAT_CHECK(result.element_ip_count[e] == 1,
                  "CPS4R 单元应记录一个积分点结果");
    }
    for (j = 0; j < 6; ++j) {
        cycle_stress[j] = result.element_stress[j];
        cycle_strain[j] = result.element_strain[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u = result.displacements[2 * 3];
    MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                  fabs(cycle_stress[1]) < 1.0e-5 &&
                  fabs(cycle_stress[2]) < 1.0e-6,
              "CPS4R 循环峰值应得到 σxx=260、σyy≈0 和 σzz≈0");
    MAT_CHECK(fabs(cycle_strain[0] - strain_axial) < 1.0e-7 &&
                  fabs(cycle_strain[1] - strain_lateral) < 1.0e-7 &&
                  fabs(cycle_strain[2] - strain_lateral) < 1.0e-7,
              "CPS4R 循环应变应满足单轴解析横向和面外收缩");
    MAT_CHECK(fabs(cycle_peeq - peeq_peak) < 1.0e-7,
              "CPS4R 循环 PEEQ 应等于单轴解析值");
    MAT_CHECK(fabs(cycle_plastic[0] - peeq_peak) < 1.0e-6 &&
                  fabs(cycle_plastic[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                  fabs(cycle_plastic[2] + 0.5 * peeq_peak) < 1.0e-6,
              "CPS4R 循环塑性应变应满足不可压缩单轴解析值");
    MAT_CHECK(fabs(cycle_u - strain_axial * 2.0) < 1.0e-6,
              "CPS4R 循环右端位移应符合轴向应变");
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        base_index = (size_t)offset * 6;
        MAT_CHECK(fabs(result.element_stress[base_index] - stress_peak) <
                      1.0e-4 &&
                      fabs(result.element_stress[base_index + 1]) < 1.0e-5 &&
                      fabs(result.element_stress[base_index + 2]) < 1.0e-6,
                  "CPS4R 各单元积分点应力应一致且面外为零");
        MAT_CHECK(fabs(result.element_strain[base_index + 2] -
                       strain_lateral) < 1.0e-7,
                  "CPS4R 各单元积分点面外总应变应一致");
    }
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
              "CPS4R 循环固定端反力应平衡 260 轴向载荷");
    snprintf(base, sizeof(base), "%s/mat_cps4r_strip_cycle",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "displacements") &&
                  file_contains(path, "stresses") &&
                  file_contains(path, "strains") &&
                  file_contains(path, "equivalent plastic strain"),
              "CPS4R 塑性 DAT 应包含位移、应力、应变和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE"),
              "CPS4R 塑性 FRD 应包含位移、应力、应变和 PEEQ 块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取 CPS4R 塑性 FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] - cycle_peeq) < 1.0e-6,
                  "CPS4R FRD 节点 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i] -
                       cycle_peeq) < 1.0e-6,
                  "CPS4R 节点平均 PEEQ 应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] - stress_peak) <
                      1.0e-4 * stress_peak,
                  "CPS4R 节点平均应力应与积分点一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6 + 2]) < 1.0e-5 &&
                      fabs(result.nodal_strain[i * 6 + 2] -
                           strain_lateral) < 1.0e-6,
                  "CPS4R 节点外推面外应力和应变应一致");
    }
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 0.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 6; ++i) {
        for (j = i + 1; j < 6; ++j) {
            MAT_CHECK(fabs(point.tangent[i * 6 + j] -
                           point.tangent[j * 6 + i]) <=
                          1.0e-6 * fmax(1.0,
                                        fabs(point.tangent[i * 6 + j])),
                      "CPS4R 材料切线应对称");
        }
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_hold, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPS4R 加载保持输入失败");
    status = run_mat_case("mat_cps4r_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "CPS4R 弹性卸载再加载后的 PEEQ 应与保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                      fabs(result.element_plastic_strain[j] -
                           cycle_plastic[j]) <= 1.0e-6 &&
                      fabs(result.element_strain[j] - cycle_strain[j]) <=
                          1.0e-6,
                  "CPS4R 弹性卸载再加载后的应力和应变应与参考一致");
    }
    MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
              "CPS4R 弹性卸载再加载后的位移应与参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_unload, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPS4R 卸载塑性输入失败");
    status = run_mat_case("mat_cps4r_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "CPS4R 卸载塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        residual_stress[j] = result.element_stress[j];
        residual_strain[j] = result.element_strain[j];
    }
    residual_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                  fabs(residual_stress[1]) < 1.0e-5 &&
                  fabs(residual_stress[2]) < 1.0e-6,
              "CPS4R 卸载到零外载后应力应回到零");
    MAT_CHECK(fabs(residual_peeq - peeq_peak) < 1.0e-7 &&
                  fabs(residual_strain[0] - peeq_peak) < 1.0e-6 &&
                  fabs(residual_strain[1] + 0.5 * peeq_peak) < 1.0e-6 &&
                  fabs(residual_strain[2] + 0.5 * peeq_peak) < 1.0e-6,
              "CPS4R 卸载后应保留塑性应变且无弹性应变");
    MAT_CHECK(fabs(result.displacements[2 * 3] -
                   peeq_peak * 2.0) < 1.0e-6,
              "CPS4R 卸载后应保留轴向残余位移");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-4 &&
                  fabs(reaction_right) < 1.0e-4,
              "CPS4R 卸载到零外载后两端反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_cycle, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 循环塑性输入失败");
    status = run_mat_case("mat_cpe4r_strip_cycle.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_nonlinear == 1 &&
                  result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 循环塑性应标记材料非线性并满足残差");
    for (e = 0; e < model.element_count; ++e) {
        MAT_CHECK(result.element_ip_count[e] == 1,
                  "CPE4R 单元应记录一个积分点结果");
    }
    for (j = 0; j < 6; ++j) {
        cycle_stress[j] = result.element_stress[j];
        cycle_strain[j] = result.element_strain[j];
        cycle_plastic[j] = result.element_plastic_strain[j];
    }
    cycle_peeq = result.element_equivalent_plastic_strain[0];
    cycle_u = result.displacements[2 * 3];
    MAT_CHECK(fabs(cycle_stress[0] - stress_peak) < 1.0e-4 &&
                  fabs(cycle_stress[1]) < 1.0e-5 &&
                  cycle_stress[2] > 0.0,
              "CPE4R 循环应得到 σxx=260、σyy≈0 和正的 σzz 约束应力");
    MAT_CHECK(fabs(cycle_strain[2]) < 1.0e-10 &&
                  cycle_strain[0] > 0.0,
              "CPE4R 循环应满足 εzz=0 和正轴向应变");
    MAT_CHECK(cycle_peeq > 0.02,
              "CPE4R 循环应产生显著等效塑性应变");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    MAT_CHECK(fabs(reaction_left + stress_peak) < 1.0e-4,
              "CPE4R 循环固定端反力应平衡 260 轴向载荷");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_hold, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 加载保持输入失败");
    status = run_mat_case("mat_cpe4r_strip_hold.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   cycle_peeq) < 1.0e-7,
              "CPE4R 弹性卸载再加载后的 PEEQ 应与保持参考一致");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - cycle_stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(cycle_stress[j])) &&
                      fabs(result.element_plastic_strain[j] -
                           cycle_plastic[j]) <= 1.0e-6 &&
                      fabs(result.element_strain[j] - cycle_strain[j]) <=
                          1.0e-6,
                  "CPE4R 弹性卸载再加载后的应力和应变应与参考一致");
    }
    MAT_CHECK(fabs(result.displacements[2 * 3] - cycle_u) < 1.0e-8,
              "CPE4R 弹性卸载再加载后的位移应与参考一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    material_2d_j2_isotropic, plane_strip_section_2d,
                    boundary_free, amplitude_unload, "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", cload, "",
                    print_block_2d_default, ""),
                "构造 CPE4R 卸载塑性输入失败");
    status = run_mat_case("mat_cpe4r_strip_unload.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.max_free_residual < 1.0e-6,
              "CPE4R 卸载塑性应满足残差");
    for (j = 0; j < 6; ++j) {
        residual_stress[j] = result.element_stress[j];
    }
    residual_peeq = result.element_equivalent_plastic_strain[0];
    MAT_CHECK(fabs(residual_stress[0]) < 1.0e-5 &&
                  fabs(residual_stress[1]) < 1.0e-5 &&
                  residual_stress[2] > 0.0 &&
                  residual_stress[2] < 200.0,
              "CPE4R 卸载到零外载后 σxx 和 σyy 为零且保留 σzz 残余应力");
    MAT_CHECK(fabs(residual_peeq - cycle_peeq) < 1.0e-7,
              "CPE4R 弹性卸载后 PEEQ 应保持峰值");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       cycle_plastic[j]) <= 1.0e-6,
                  "CPE4R 弹性卸载后塑性应变应保持峰值");
    }
    MAT_CHECK(result.displacements[2 * 3] > 0.04,
              "CPE4R 卸载后应保留轴向残余变形");
    reaction_left = result.reactions[0 * 3] + result.reactions[3 * 3];
    reaction_right = result.reactions[2 * 3] + result.reactions[5 * 3];
    MAT_CHECK(fabs(reaction_left) < 1.0e-5 &&
                  fabs(reaction_right) < 1.0e-5,
              "CPE4R 卸载到零外载后两端 x 向反力应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试轴对称减缩单元 CAX4R/CAX8R 的拉伸、压缩、环向约束和厚壁圆筒塑性。
 * 覆盖单轴应力解析解、环向 N_i/r 项的 2*pi*sigma_theta 径向反力贡献、
 * 内压厚壁圆筒 CAX4R 与 CAX4、CAX8R 与 CAX8 的径向位移一致性、CAX8R 四
 * 积分点双线性外推、DAT/FRD 输出及四点积分点结果。
 */
static void test_2d_reduced_axisym_and_cylinder(void)
{
    static const char *const types[2] = {"CAX4R", "CAX8R"};
    static const int expected_ip[2] = {1, 4};
    static const char *const boundary_tension =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,0.01\n";
    static const char *const boundary_compression =
        "*BOUNDARY\nBOT,2,2\nTOP,2,2,-0.01\n";
    static const char *const boundary_constrained =
        "*BOUNDARY\nNALL,1,1\nBOT,2,2\n";
    static const char *const cloads[2] = {
        "*CLOAD\n3,2,2777.7777777778\n4,2,2222.2222222222\n",
        "*CLOAD\n3,2,1111.1111111111\n4,2,555.5555555556\n"
        "7,2,3333.3333333333\n"
    };
    static const char *const meshes[2] = {axisym_cax4r_mesh_2d,
                                          axisym_cax8r_mesh_2d};
    const double pi = 3.14159265358979323846;
    const double expected_peeq = 1800.0 / 201000.0;
    const double expected_stress = 200.0 + 1000.0 * expected_peeq;
    const double axial_strains[2] = {0.01, -0.01};
    const char *boundaries[2] = {boundary_tension, boundary_compression};
    char text[8192];
    char name[128];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxModel full_model;
    CcxAnalysisSpec full_spec;
    CcxStaticResult full_result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialPointResult point;
    double strain[6];
    double nodal_peeq[64];
    double radial_strain;
    double reaction_sum;
    double reaction_top;
    double reaction_bottom;
    double inner_full;
    double inner_red;
    double max_peeq;
    double accum_stress[64 * 6];
    double accum_peeq[64];
    double weights[64];
    int status;
    int i;
    int j;
    int k;
    int ip;
    int node;
    int e;

    for (i = 0; i < 2; ++i) {
        for (k = 0; k < 2; ++k) {
            MAT_REQUIRE(build_2d_case(
                            text, sizeof(text), meshes[i],
                            material_2d_j2_isotropic,
                            axisym_quad_section_2d, boundaries[k], "", "",
                            "*STATIC,DIRECT", "1.,1.,1.,1.", "", "",
                            print_block_2d_default, ""),
                        "构造轴对称减缩单轴塑性算例失败");
            snprintf(name, sizeof(name), "mat_red_axisym_%s_%d.inp",
                     types[i], k);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            MAT_CHECK(result.is_material_nonlinear == 1 &&
                          result.max_free_residual < 1.0e-6,
                      "轴对称减缩单轴塑性应满足残差");
            MAT_CHECK(result.element_ip_count[0] == expected_ip[i],
                      "轴对称减缩积分点数量错误");
            ccx_error_init(&error);
            MAT_REQUIRE(ccx_material_resolve_temperature(&model.materials[0],
                                                         0.0, &resolved,
                                                         &error) == CCX_OK,
                        error.message);
            MAT_REQUIRE(solve_axisym_radial_strain(
                            &resolved, axial_strains[k], &radial_strain,
                            &point, &error),
                        error.message);
            for (ip = 0; ip < expected_ip[i]; ++ip) {
                size_t base_index = (size_t)ip * 6;
                for (j = 0; j < 6; ++j) {
                    strain[j] = result.element_strain[base_index + (size_t)j];
                    MAT_CHECK(fabs(result.element_stress[base_index +
                                                         (size_t)j] -
                                   point.stress[j]) <=
                                  1.0e-5 *
                                      fmax(1.0, fabs(point.stress[j])),
                              "轴对称减缩积分点应力应与材料点一致");
                }
                MAT_CHECK(fabs(strain[0] - radial_strain) < 1.0e-6 &&
                              fabs(strain[1] - axial_strains[k]) < 1.0e-10 &&
                              fabs(strain[2] - radial_strain) < 1.0e-6,
                          "轴对称减缩单轴应力应变应满足径向等于环向应变");
                MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                                   (size_t)ip] -
                               point.history.equivalent_plastic_strain) <
                              1.0e-6,
                          "轴对称减缩 PEEQ 应与材料点一致");
            }
            for (node = 0; node < model.node_count; ++node) {
                MAT_CHECK(fabs(result.displacements[node * 3] -
                               radial_strain *
                                   model.nodes[node].xyz[0]) < 1.0e-6,
                          "轴对称减缩径向位移应与半径成比例");
            }
            reaction_sum = 0.0;
            reaction_top = 0.0;
            for (node = 0; node < model.node_count; ++node) {
                reaction_sum += result.reactions[node * 3];
                if (fabs(model.nodes[node].xyz[1] - 1.0) < 1.0e-12) {
                    reaction_top += result.reactions[node * 3 + 1];
                }
            }
            MAT_CHECK(fabs(reaction_sum) < 1.0e-5,
                      "轴对称减缩自由径向反力总和应为零");
            MAT_CHECK(fabs(reaction_top - point.stress[1] * 3.0 * pi) <=
                          1.0e-5 *
                              fmax(1.0, fabs(point.stress[1] * 3.0 * pi)),
                      "轴对称减缩顶面反力应等于轴向应力乘面积");
            if (k == 0) {
                MAT_CHECK(fabs(point.stress[1] - expected_stress) < 1.0e-5 &&
                              fabs(point.history.equivalent_plastic_strain -
                                   expected_peeq) < 1.0e-8,
                          "轴对称减缩单轴应力应满足解析应力和 PEEQ");
            } else {
                MAT_CHECK(point.stress[1] < -200.0 && radial_strain > 0.0,
                          "轴对称减缩压缩应产生压力与径向膨胀");
            }
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
        MAT_REQUIRE(build_2d_case(
                        text, sizeof(text), meshes[i],
                        material_2d_j2_isotropic, axisym_quad_section_2d,
                        boundary_constrained, "", "", "*STATIC,DIRECT",
                        "0.1,1.,0.1,0.1", cloads[i], "",
                        print_block_2d_default, ""),
                    "构造轴对称减缩环向约束输入失败");
        snprintf(name, sizeof(name), "mat_red_axisym_hoop_%s.inp", types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.max_free_residual < 1.0e-6 &&
                      result.element_ip_count[0] == expected_ip[i],
                  "轴对称减缩环向约束应满足残差和积分点数量");
        for (ip = 0; ip < expected_ip[i]; ++ip) {
            size_t base_index = (size_t)ip * 6;
            MAT_CHECK(fabs(result.element_stress[base_index] -
                           result.element_stress[base_index + 2]) <
                          1.0e-5 *
                              fmax(1.0,
                                   fabs(result.element_stress[base_index])) &&
                          result.element_stress[base_index + 1] >
                              result.element_stress[base_index] &&
                          result.element_equivalent_plastic_strain[
                              (size_t)ip] > 0.0,
                      "轴对称减缩环向约束径向与环向应力应相等且发生塑性");
            MAT_CHECK(fabs(result.element_strain[base_index]) < 1.0e-10 &&
                          fabs(result.element_strain[base_index + 2]) <
                              1.0e-10 &&
                          result.element_strain[base_index + 1] > 0.0,
                      "轴对称减缩环向约束应满足径向和环向应变为零");
        }
        reaction_sum = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            reaction_sum += result.reactions[node * 3];
        }
        MAT_CHECK(fabs(reaction_sum -
                       2.0 * pi * result.element_stress[2]) <=
                      1.0e-5 * fmax(1.0, fabs(2.0 * pi *
                                             result.element_stress[2])),
                  "轴对称减缩环向应力对径向反力的贡献应满足 2*pi*sigma_theta");
        reaction_bottom = 0.0;
        reaction_top = 0.0;
        for (node = 0; node < model.node_count; ++node) {
            if (fabs(model.nodes[node].xyz[1]) < 1.0e-12) {
                reaction_bottom += result.reactions[node * 3 + 1];
            } else if (fabs(model.nodes[node].xyz[1] - 1.0) < 1.0e-12) {
                reaction_top += result.reactions[node * 3 + 1];
            }
        }
        MAT_CHECK(fabs(reaction_bottom + 5000.0) < 1.0e-4 &&
                      fabs(reaction_top) < 1.0e-4,
                  "轴对称减缩环向约束底面反力应平衡 5000 轴向载荷");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    {
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX4"),
                    "构造 CAX4 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX4.inp", text, &full_model,
                              &full_spec, &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(full_result.is_material_nonlinear == 1 &&
                      full_result.max_free_residual < 1.0e-6,
                  "CAX4 厚壁圆筒塑性应满足残差");
        inner_full = full_result.displacements[0];
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX4R"),
                    "构造 CAX4R 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX4R.inp", text, &model,
                              &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "CAX4R 厚壁圆筒塑性应满足残差");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            MAT_CHECK(result.element_ip_count[e] == 1,
                      "CAX4R 厚壁圆筒单元应记录一个积分点");
            max_peeq = fmax(max_peeq, result.element_equivalent_plastic_strain[
                                          (size_t)result.element_ip_offset[e]]);
        }
        MAT_CHECK(max_peeq > 0.0,
                  "CAX4R 厚壁圆筒应产生塑性应变");
        inner_red = result.displacements[0];
        MAT_CHECK(fabs(inner_red - inner_full) <=
                      1.0e-2 * fabs(inner_full),
                  "CAX4R 厚壁圆筒内壁径向位移应与 CAX4 一致");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX8"),
                    "构造 CAX8 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX8.inp", text, &full_model,
                              &full_spec, &full_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        inner_full = full_result.displacements[0];
        ccx_static_result_free(&full_result);
        ccx_analysis_spec_free(&full_spec);
        ccx_model_free(&full_model);
        MAT_REQUIRE(build_axisym_cylinder_plastic_case(
                        text, sizeof(text), "CAX8R"),
                    "构造 CAX8R 厚壁圆筒塑性输入失败");
        status = run_mat_case("mat_red_cylinder_CAX8R.inp", text, &model,
                              &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6,
                  "CAX8R 厚壁圆筒塑性应满足残差");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            MAT_CHECK(result.element_ip_count[e] == 4,
                      "CAX8R 厚壁圆筒单元应记录四个积分点");
            for (ip = 0; ip < 4; ++ip) {
                max_peeq = fmax(
                    max_peeq,
                    result.element_equivalent_plastic_strain[
                        (size_t)result.element_ip_offset[e] + (size_t)ip]);
            }
        }
        MAT_CHECK(max_peeq > 0.0,
                  "CAX8R 厚壁圆筒应产生塑性应变");
        inner_red = result.displacements[0];
        MAT_CHECK(fabs(inner_red - inner_full) <=
                      1.0e-2 * fabs(inner_full),
                  "CAX8R 厚壁圆筒内壁径向位移应与 CAX8 一致");

        for (node = 0; node < model.node_count; ++node) {
            for (j = 0; j < 6; ++j) {
                accum_stress[node * 6 + (size_t)j] = 0.0;
            }
            accum_peeq[node] = 0.0;
            weights[node] = 0.0;
        }
        for (e = 0; e < model.element_count; ++e) {
            const CcxElement *element = &model.elements[e];
            CcxSolidGeometry geometry;
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            double local_stress[CCX_MAX_ELEMENT_NODES * 6];
            double local_peeq[CCX_MAX_ELEMENT_NODES];
            double point_stress[27 * 6];
            double point_peeq[27];
            int ip_count = result.element_ip_count[e];
            int offset = (int)result.element_ip_offset[e];
            for (node = 0; node < element->node_count; ++node) {
                for (j = 0; j < 3; ++j) {
                    coordinates[node][j] =
                        model.nodes[element->node_index[node]].xyz[j];
                }
            }
            status = ccx_solid_geometry_init(
                element->type, (const double (*)[3])coordinates,
                element->node_count, 1.0, &geometry, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (ip = 0; ip < ip_count; ++ip) {
                for (j = 0; j < 6; ++j) {
                    point_stress[ip * 6 + j] =
                        result.element_stress[
                            ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                }
                point_peeq[ip] =
                    result.element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)ip];
            }
            status = ccx_solid_extrapolate_to_nodes(
                &geometry, point_stress, ip_count, local_stress, 6, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            status = ccx_solid_extrapolate_to_nodes(
                &geometry, point_peeq, ip_count, local_peeq, 1, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (node = 0; node < element->node_count; ++node) {
                int global_node = (int)element->node_index[node];
                for (j = 0; j < 6; ++j) {
                    accum_stress[global_node * 6 + (size_t)j] +=
                        local_stress[node * 6 + (size_t)j];
                }
                accum_peeq[global_node] += local_peeq[node];
                weights[global_node] += 1.0;
            }
        }
        for (node = 0; node < model.node_count; ++node) {
            MAT_CHECK(weights[node] > 0.0,
                      "CAX8R 节点应被至少一个单元覆盖");
            for (j = 0; j < 6; ++j) {
                double expected =
                    accum_stress[node * 6 + (size_t)j] / weights[node];
                MAT_CHECK(fabs(result.nodal_stress[node * 6 + (size_t)j] -
                               expected) <=
                              1.0e-5 * fmax(1.0, fabs(expected)),
                          "CAX8R 节点应力应按双线性外推并平均");
            }
            MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[node] -
                           accum_peeq[node] / weights[node]) < 1.0e-7,
                      "CAX8R 节点 PEEQ 应按双线性外推并平均");
        }
        snprintf(base, sizeof(base), "%s/mat_cax8r_cylinder",
                 g_mat_workdir);
        status = ccx_output_write_results(&model, &spec, &result, base,
                                          &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        snprintf(path, sizeof(path), "%s.dat", base);
        MAT_CHECK(file_contains(path, "displacements") &&
                      file_contains(path, "equivalent plastic strain") &&
                      file_contains(path, "         1   4"),
                  "CAX8R 厚壁圆筒 DAT 应包含位移、PEEQ 和第 4 个积分点行");
        snprintf(path, sizeof(path), "%s.frd", base);
        MAT_CHECK(file_contains(path, " -4  DISP") &&
                      file_contains(path, " -4  STRESS") &&
                      file_contains(path, " -4  TOSTRAIN") &&
                      file_contains(path, " -4  PE"),
                  "CAX8R 厚壁圆筒 FRD 应包含位移、应力、应变和 PEEQ 块");
        MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model,
                                               nodal_peeq),
                    "应能读取 CAX8R 厚壁圆筒 FRD 的 PE 标量块");
        for (node = 0; node < model.node_count; ++node) {
            MAT_CHECK(fabs(nodal_peeq[node] -
                           result.nodal_equivalent_plastic_strain[node]) <=
                          1.0e-3 *
                              fmax(1.0e-8,
                                   fabs(result.nodal_equivalent_plastic_strain[
                                       node])) +
                              1.0e-9,
                      "CAX8R FRD 节点 PEEQ 应与外推平均值一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试二维减缩单元的温度相关塑性和热应变行为。
 * CPE4R 平面应变条带覆盖初始温度 100 和 0 到 100 度温度 ramp（增量历史
 * 重放、NT/ROT/PEEQ 的 DAT/FRD 输出与节点外推）；CPS4R 平面应力条带覆盖
 * 初始温度和温度 ramp 的面外应变与材料点重放；CAX4R/CAX8R 轴对称覆盖初始
 * 温度 100 下与温度相关材料点的一致性和四个积分点数量。
 */
static void test_2d_reduced_temperature(void)
{
    static const char *const initial_temperature_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n200000.,0.3,0.\n100000.,0.3,100.\n"
        "*PLASTIC\n200.,0.,0.\n300.,0.1,0.\n100.,0.,100.\n200.,0.1,100.\n"
        "*EXPANSION\n1.e-5\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const boundary_initial =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.01\n";
    static const char *const boundary_ramp =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step =
        "*TEMPERATURE\nNALL,100.\n";
    static const char *const print_block =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const file_block =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    static const char *const axisym_types[2] = {"CAX4R", "CAX8R"};
    static const int axisym_ip[2] = {1, 4};
    char text[8192];
    char base[1024];
    char path[1100];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterialPointResult point;
    CcxMaterialPointResult replay;
    double strain[6];
    double nodal_peeq[64];
    double replay_zz;
    int status;
    int i;
    int ip;
    int j;

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    initial_temperature_material, plane_strip_section_2d,
                    boundary_initial, "", "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", "", "",
                    print_block_2d_default, ""),
                "构造 CPE4R 初始温度塑性输入失败");
    status = run_mat_case("mat_cpe4r_temp_initial.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 初始温度塑性应满足残差");
    for (i = 0; i < model.element_count; ++i) {
        MAT_CHECK(result.element_ip_count[i] == 1,
                  "CPE4R 单元应记录一个积分点");
    }
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    status = evaluate_material_point(&model, 100.0, strain, &point, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - point.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                  "CPE4R 初始温度应力应与 100 度材料点一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       point.history.plastic_strain[j]) <= 1.0e-5,
                  "CPE4R 初始温度塑性应变应与 100 度材料点一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   point.history.equivalent_plastic_strain) < 1.0e-7,
              "CPE4R 初始温度 PEEQ 应与 100 度材料点一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_strain_cpe4r_strip_mesh_2d,
                    ramp_material, plane_strip_section_2d, boundary_ramp, "",
                    "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05", "",
                    temperature_step, print_block, file_block),
                "构造 CPE4R 温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cpe4r_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "CPE4R 温度 ramp 塑性应完成多增量并满足残差");
    for (j = 0; j < 6; ++j) {
        strain[j] = result.element_strain[j];
    }
    MAT_CHECK(fabs(strain[0] - 0.01) < 1.0e-10 &&
                  fabs(strain[1]) < 1.0e-10 &&
                  fabs(strain[2]) < 1.0e-10,
              "CPE4R 温度 ramp 总应变应符合指定位移");
    MAT_REQUIRE(replay_2d_axial_strain(&model, &result, 0.01, 0, 0.0, 100.0,
                                       &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPE4R 温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPE4R 温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7,
              "CPE4R 温度 ramp PEEQ 应与增量历史重放一致");
    snprintf(base, sizeof(base), "%s/mat_cpe4r_temp_ramp",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time") &&
                  file_contains(path, "         1  1.000000E+02") &&
                  file_contains(path, "rotations (rotx,roty,rotz)") &&
                  file_contains(path, "equivalent plastic strain"),
              "CPE4R 温度 ramp DAT 应包含温度、转角、PEEQ 块和 100 度温度");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE") &&
                  file_contains(path, " -1         1 1.00000E+02"),
              "CPE4R 温度 ramp FRD 应包含位移、转角、温度、应力和应变块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取 CPE4R 温度 ramp FRD 的 PE 标量块");
    for (i = 0; i < model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i] -
                       result.element_equivalent_plastic_strain[0]) <
                      1.0e-6,
                  "CPE4R 温度算例 FRD 节点 PEEQ 应一致");
        MAT_CHECK(fabs(result.nodal_stress[i * 6] -
                       result.element_stress[0]) <
                      1.0e-5 * fmax(1.0, fabs(result.element_stress[0])),
                  "CPE4R 温度算例节点应力外推应一致");
    }
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    initial_temperature_material, plane_strip_section_2d,
                    boundary_initial, "", "", "*STATIC,DIRECT",
                    "0.05,1.,0.05,0.05", "", "",
                    print_block_2d_default, ""),
                "构造 CPS4R 初始温度塑性输入失败");
    status = run_mat_case("mat_cps4r_temp_initial.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 初始温度塑性应满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.005, 100.0, 0.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPS4R 初始温度应力应与 100 度增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPS4R 初始温度塑性应变应与材料点重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7,
              "CPS4R 初始温度 PEEQ 和面外应变应与材料点重放一致");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(
                    text, sizeof(text), plane_stress_cps4r_strip_mesh_2d,
                    ramp_material, plane_strip_section_2d, boundary_ramp, "",
                    "", "*STATIC,DIRECT", "0.05,1.,0.05,0.05", "",
                    temperature_step, print_block_2d_default, ""),
                "构造 CPS4R 温度 ramp 塑性输入失败");
    status = run_mat_case("mat_cps4r_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-6,
              "CPS4R 温度 ramp 塑性应完成多增量并满足残差");
    MAT_REQUIRE(replay_plane_stress_axial_fixed_y(
                    &model, &result, 0.01, 0.0, 100.0, &replay_zz,
                    &replay, &error) == CCX_OK,
                error.message);
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j] - replay.stress[j]) <=
                      1.0e-5 * fmax(1.0, fabs(replay.stress[j])),
                  "CPS4R 温度 ramp 应力应与增量历史重放一致");
        MAT_CHECK(fabs(result.element_plastic_strain[j] -
                       replay.history.plastic_strain[j]) <= 1.0e-5,
                  "CPS4R 温度 ramp 塑性应变应与增量历史重放一致");
    }
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0] -
                   replay.history.equivalent_plastic_strain) < 1.0e-7 &&
                  fabs(result.element_strain[2] - replay_zz) < 1.0e-7 &&
                  fabs(result.element_stress[2]) < 1.0e-6,
              "CPS4R 温度 ramp PEEQ、面外应变和 σzz=0 应符合重放结果");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    for (i = 0; i < 2; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text),
                                       axisym_types[i],
                                       initial_temperature_material, ""),
                    "构造轴对称减缩初始温度塑性输入失败");
        snprintf(name, sizeof(name), "mat_red_axisym_temp_%s.inp",
                 axisym_types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.max_free_residual < 1.0e-6 &&
                      result.element_ip_count[0] == axisym_ip[i],
                  "轴对称减缩初始温度塑性应满足残差和积分点数量");
        for (ip = 0; ip < axisym_ip[i]; ++ip) {
            for (j = 0; j < 6; ++j) {
                strain[j] = result.element_strain[
                    (size_t)ip * 6 + (size_t)j];
            }
            status = evaluate_material_point(&model, 100.0, strain, &point,
                                             &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            for (j = 0; j < 6; ++j) {
                MAT_CHECK(fabs(result.element_stress[
                                   (size_t)ip * 6 + (size_t)j] -
                               point.stress[j]) <=
                              1.0e-5 * fmax(1.0, fabs(point.stress[j])),
                          "轴对称减缩初始温度应力应与 100 度材料点一致");
            }
            MAT_CHECK(fabs(result.element_equivalent_plastic_strain[
                               (size_t)ip] -
                           point.history.equivalent_plastic_strain) < 1.0e-6,
                      "轴对称减缩初始温度 PEEQ 应与 100 度材料点一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 构造二维实体恒定轴力 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；
 * material_block：材料与初始条件文本；total_force：施加的总轴向力（非轴对称
 * 为右边界总 x 力，轴对称为顶边总 y 力）；increments：固定增量数；
 * step_extra_block：分析步内附加文本；print_block、file_block：输出文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 网格和单元连接沿用 build_2d_type_case 的二维单轴网格；非轴对称模型在
 * LEFT 固定 x、BOT 固定 y，右边界按线性或二次边的一致节点力加载；轴对称模型
 * 在 BOT 固定轴向，顶边按 2*pi*r 一致节点力加载。载荷使用常数振幅 A1，
 * 使整个固定增量蠕变过程保持恒定轴力。
 */
static int build_2d_type_creep_load_case(char *buffer, size_t size,
                                         const char *element_type,
                                         const char *material_block,
                                         double total_force, int increments,
                                         const char *step_extra_block,
                                         const char *print_block,
                                         const char *file_block)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    const char *nodes;
    const char *elements;
    const char *left;
    const char *bottom;
    const char *right;
    const char *bottom_axisym;
    const char *top_axisym;
    char mesh[2048];
    char boundary[512];
    char cload[512];
    char static_line[128];
    size_t used = 0;
    size_t cload_used = 0;
    int axisymmetric;
    double dt;
    int quadratic;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2 || increments <= 0) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        left = "1,4";
        bottom = "1,2";
        right = "2,3";
        bottom_axisym = "1,2";
        top_axisym = "3,4";
        quadratic = 0;
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                      "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n9,1.5,0.5\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                      "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.5,0.5\n";
        elements = (info->family == CCX_SHAPE_TRI6)
                       ? "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n"
                       : "1,1,2,3,4,5,6,7,8\n";
        left = "1,4,8";
        bottom = "1,2,5";
        right = "2,3,6";
        bottom_axisym = "1,2,5";
        top_axisym = "3,4,7";
        quadratic = 1;
    } else {
        return 0;
    }
    if (!append_format(cload, sizeof(cload), &cload_used,
                       "*CLOAD,AMPLITUDE=A1\n")) {
        return 0;
    }
    if (axisymmetric) {
        if (!quadratic) {
            if (!append_format(cload, sizeof(cload), &cload_used,
                               "4,2,%.17g\n3,2,%.17g\n",
                               total_force * 4.0 / 9.0,
                               total_force * 5.0 / 9.0)) {
                return 0;
            }
        } else if (!append_format(cload, sizeof(cload), &cload_used,
                                  "4,2,%.17g\n7,2,%.17g\n3,2,%.17g\n",
                                  total_force / 9.0,
                                  total_force * 2.0 / 3.0,
                                  total_force * 2.0 / 9.0)) {
            return 0;
        }
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=TOP\n%s\n",
                           nodes, element_type, elements, bottom_axisym,
                           top_axisym)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary), "*BOUNDARY\nBOT,2,2\n");
    } else {
        if (!quadratic) {
            if (!append_format(cload, sizeof(cload), &cload_used,
                               "2,1,%.17g\n3,1,%.17g\n",
                               total_force * 0.5, total_force * 0.5)) {
                return 0;
            }
        } else if (!append_format(cload, sizeof(cload), &cload_used,
                                  "2,1,%.17g\n6,1,%.17g\n3,1,%.17g\n",
                                  total_force / 6.0,
                                  total_force * 2.0 / 3.0,
                                  total_force / 6.0)) {
            return 0;
        }
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=LEFT\n%s\n"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=RIGHT\n%s\n",
                           nodes, element_type, elements, left, bottom,
                           right)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY\nLEFT,1,1\nBOT,2,2\n");
    }
    dt = 1.0 / (double)increments;
    snprintf(static_line, sizeof(static_line), "%.17g,1.,%.17g,%.17g", dt,
             dt, dt);
    return build_2d_case(
        buffer, size, mesh, material_block,
        axisymmetric ? axisym_quad_section_2d : plane_strip_section_2d,
        boundary, "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "",
        "*STATIC,DIRECT", static_line, cload, step_extra_block,
        print_block, file_block);
}

/*
 * 计算二维实体常轴力 Norton 蠕变在给定固定增量下的解析状态。
 * family：0 表示平面应变 CPE（自由横向、εzz=0），1 表示平面应力 CPS
 * （自由横向），2 表示轴对称 CAX（径向自由、轴向应力单轴），3 表示平面应变
 * CPE 且横向 y 与平面外 z 总应变均固定为零；sigma：恒定轴向应力；young、
 * poisson：弹性常数；a、n、m：Norton 蠕变参数；increments：固定增量数；
 * dt：时间增量；stress、strain：输出最终六分量应力和总应变。
 * family=0 按 σyy=0、εzz=0 的增量关系 Δs=-E*Δλ*n_zz 与
 * q=sqrt(σ²-σs+s²) 逐步二分求解 σzz=s；family=1/2 按单轴应力蠕变 λ 增量
 * 解析累加；family=3 按 Δs=0.5EΔλ/(1-ν) 与 q=σ-s 逐步二分求解横向应力。
 * 无返回值，结果写入 stress 与 strain。
 */
static void creep_reference_state(int family, double sigma, double young,
                                  double poisson, double a, double n,
                                  double m, int increments, double dt,
                                  double stress[6], double strain[6])
{
    double s = (family == 0) ? poisson * sigma : 0.0;
    double lambda = 0.0;
    double c0 = 0.0;
    double c1 = 0.0;
    double c2 = 0.0;
    double time;
    double time_factor;
    double delta;
    double q = 0.0;
    double n0;
    double n1;
    double n2;
    double lo;
    double hi;
    double mid;
    double residual;
    double lateral_factor;
    int step;
    int i;

    lateral_factor = 0.5 * young / (1.0 - poisson);
    if (family == 3) {
        s = poisson / (1.0 - poisson) * sigma;
        q = sigma - s;
    }
    for (step = 1; step <= increments; ++step) {
        time = (double)step * dt;
        if (time > 0.0) {
            time_factor = pow(time, m);
        } else {
            time_factor = (m == 0.0) ? 1.0 : 0.0;
        }
        if (family == 3) {
            lo = 0.0;
            hi = q;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid - q + lateral_factor * a * pow(mid, n) *
                                          time_factor * dt;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            delta = (q - 0.5 * (lo + hi)) / lateral_factor;
            c0 += delta;
            c1 -= 0.5 * delta;
            c2 -= 0.5 * delta;
            lambda += delta;
            q = 0.5 * (lo + hi);
        } else if (family == 0) {
            lo = s;
            hi = 0.5 * sigma;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                q = sqrt(sigma * sigma - sigma * mid + mid * mid);
                n2 = (2.0 * mid - sigma) / (2.0 * q);
                delta = a * pow(q, n) * time_factor * dt;
                residual = mid - s + young * delta * n2;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            s = 0.5 * (lo + hi);
            q = sqrt(sigma * sigma - sigma * s + s * s);
            n0 = (2.0 * sigma - s) / (2.0 * q);
            n1 = -(sigma + s) / (2.0 * q);
            n2 = (2.0 * s - sigma) / (2.0 * q);
            delta = a * pow(q, n) * time_factor * dt;
            lambda += delta;
            c0 += delta * n0;
            c1 += delta * n1;
            c2 += delta * n2;
        } else {
            delta = a * pow(sigma, n) * time_factor * dt;
            lambda += delta;
        }
    }
    memset(stress, 0, 6 * sizeof(*stress));
    memset(strain, 0, 6 * sizeof(*strain));
    if (family == 0) {
        stress[0] = sigma;
        stress[2] = s;
        strain[0] = (sigma - poisson * s) / young + c0;
        strain[1] = (-poisson * (sigma + s)) / young + c1;
        strain[2] = (s - poisson * sigma) / young + c2;
    } else if (family == 1) {
        stress[0] = sigma;
        strain[0] = sigma / young + lambda;
        strain[1] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[1];
    } else if (family == 2) {
        stress[1] = sigma;
        strain[0] = -poisson * sigma / young - 0.5 * lambda;
        strain[1] = sigma / young + lambda;
        strain[2] = strain[0];
    } else {
        s = sigma - q;
        stress[0] = sigma;
        stress[1] = s;
        stress[2] = s;
        strain[0] = (sigma - 2.0 * poisson * s) / young + c0;
        strain[1] = 0.0;
        strain[2] = 0.0;
    }
}

/*
 * 计算二维蠕变结果积分点应力/应变相对解析场的最大归一化误差。
 * result：静力结果；model：模型；stress、strain：解析六分量应力和总应变；
 * stress_error、strain_error：输出最大相对误差。
 * 返回值：无。每个分量以 max(1,|解析值|) 归一化。
 */
static void creep_ip_field_error(const CcxStaticResult *result,
                                 const CcxModel *model,
                                 const double stress[6],
                                 const double strain[6],
                                 double *stress_error, double *strain_error)
{
    double max_stress = 0.0;
    double max_strain = 0.0;
    ccx_int e;
    int ip;
    int j;

    for (e = 0; e < model->element_count; ++e) {
        ccx_int offset = result->element_ip_offset[e];
        int count = result->element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            size_t index = ((size_t)offset + (size_t)ip) * 6;
            for (j = 0; j < 6; ++j) {
                double scale = fmax(1.0, fabs(stress[j]));
                double error =
                    fabs(result->element_stress[index + (size_t)j] -
                         stress[j]) /
                    scale;
                max_stress = fmax(max_stress, error);
                scale = fmax(1.0, fabs(strain[j]));
                error = fabs(result->element_strain[index + (size_t)j] -
                             strain[j]) /
                        scale;
                max_strain = fmax(max_strain, error);
            }
        }
    }
    *stress_error = max_stress;
    *strain_error = max_strain;
}

/*
 * 计算二维蠕变结果节点外推应力/应变相对均匀解析场的最大归一化误差。
 * result：静力结果；model：模型；stress、strain：均匀解析场；stress_error、
 * strain_error：输出最大相对误差。返回值：无。
 */
static void creep_nodal_field_error(const CcxStaticResult *result,
                                    const CcxModel *model,
                                    const double stress[6],
                                    const double strain[6],
                                    double *stress_error,
                                    double *strain_error)
{
    double max_stress = 0.0;
    double max_strain = 0.0;
    ccx_int node;
    int j;

    for (node = 0; node < model->node_count; ++node) {
        ccx_int e;
        int connected = 0;
        for (e = 0; e < model->element_count && !connected; ++e) {
            int k;
            for (k = 0; k < model->elements[e].node_count; ++k) {
                if (model->elements[e].node_index[k] == node) {
                    connected = 1;
                    break;
                }
            }
        }
        if (!connected) {
            continue;
        }
        for (j = 0; j < 6; ++j) {
            double scale = fmax(1.0, fabs(stress[j]));
            double error =
                fabs(result->nodal_stress[(size_t)node * 6 + (size_t)j] -
                     stress[j]) /
                scale;
            max_stress = fmax(max_stress, error);
            scale = fmax(1.0, fabs(strain[j]));
            error = fabs(result->nodal_strain[(size_t)node * 6 + (size_t)j] -
                         strain[j]) /
                    scale;
            max_strain = fmax(max_strain, error);
        }
    }
    *stress_error = max_stress;
    *strain_error = max_strain;
}

/*
 * 计算均匀应变场二维模型节点位移与解析位移的最大绝对误差。
 * model：模型；result：静力结果；strain：均匀总应变（xx 对应水平/径向，
 * yy 对应竖向/轴向）；返回值：最大绝对位移误差。
 * 平面/轴对称均满足 u_x=εxx*x（轴对称为 u_r=εrr*r）与 u_y=εyy*y。
 */
static double creep_displacement_error(const CcxModel *model,
                                       const CcxStaticResult *result,
                                       const double strain[6])
{
    double max_error = 0.0;
    ccx_int node;

    for (node = 0; node < model->node_count; ++node) {
        ccx_int e;
        int connected = 0;
        double ux;
        double uy;
        double expected_x;
        double expected_y;
        for (e = 0; e < model->element_count && !connected; ++e) {
            int k;
            for (k = 0; k < model->elements[e].node_count; ++k) {
                if (model->elements[e].node_index[k] == node) {
                    connected = 1;
                    break;
                }
            }
        }
        if (!connected) {
            continue;
        }
        ux = result->displacements[(size_t)node * 3];
        uy = result->displacements[(size_t)node * 3 + 1];
        expected_x = strain[0] * model->nodes[node].xyz[0];
        expected_y = strain[1] * model->nodes[node].xyz[1];
        max_error = fmax(max_error, fabs(ux - expected_x));
        max_error = fmax(max_error, fabs(uy - expected_y));
    }
    return max_error;
}

/*
 * 累加二维模型所有节点的反力分量。
 * result：静力结果；model：模型；sum_x、sum_y：输出 x、y（轴对称径向、轴向）
 * 反力总和。返回值：无。
 */
static void creep_reaction_sums(const CcxModel *model,
                                const CcxStaticResult *result,
                                double *sum_x, double *sum_y)
{
    double sx = 0.0;
    double sy = 0.0;
    ccx_int node;

    for (node = 0; node < model->node_count; ++node) {
        sx += result->reactions[(size_t)node * 3];
        sy += result->reactions[(size_t)node * 3 + 1];
    }
    *sum_x = sx;
    *sum_y = sy;
}

/*
 * 构造二维实体恒定轴向应变的 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：二维实体类型名；
 * material_block：材料文本；axial_strain：单位长度上的轴向总应变；increments：
 * 固定增量数；fix_lateral：非零时对所有节点固定横向位移（平面应变单轴应变），
 * 仅对 CPE 类型生效；step_extra_block、print_block、file_block：附加文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 非轴对称在 LEFT 固定 x、BOT 固定 y，右边界按常数振幅 A1 施加轴向位移；
 * 轴对称在 BOT 固定轴向，顶边按常数振幅 A1 施加轴向位移，径向自由。
 */
static int build_2d_type_creep_disp_case(char *buffer, size_t size,
                                         const char *element_type,
                                         const char *material_block,
                                         double axial_strain, int increments,
                                         int fix_lateral,
                                         const char *step_extra_block,
                                         const char *print_block,
                                         const char *file_block)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    const char *nodes;
    const char *elements;
    const char *left;
    const char *bottom;
    const char *right;
    const char *bottom_axisym;
    const char *top_axisym;
    char mesh[2048];
    char boundary[512];
    char static_line[128];
    size_t used = 0;
    int axisymmetric;
    double dt;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 2 || increments <= 0) {
        return 0;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(type);
    if (info->family == CCX_SHAPE_TRI3 ||
        info->family == CCX_SHAPE_QUAD4) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n";
        elements = (info->family == CCX_SHAPE_TRI3)
                       ? "1,1,2,3\n2,1,3,4\n"
                       : "1,1,2,3,4\n";
        left = "1,4";
        bottom = "1,2";
        right = "2,3";
        bottom_axisym = "1,2";
        top_axisym = "3,4";
    } else if (info->family == CCX_SHAPE_TRI6 ||
               info->family == CCX_SHAPE_QUAD8) {
        nodes = axisymmetric
                    ? "1,1,0\n2,2,0\n3,2,1\n4,1,1\n"
                      "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n9,1.5,0.5\n"
                    : "1,0,0\n2,1,0\n3,1,1\n4,0,1\n"
                      "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n9,0.5,0.5\n";
        elements = (info->family == CCX_SHAPE_TRI6)
                       ? "1,1,2,3,5,6,9\n2,1,3,4,9,7,8\n"
                       : "1,1,2,3,4,5,6,7,8\n";
        left = "1,4,8";
        bottom = "1,2,5";
        right = "2,3,6";
        bottom_axisym = "1,2,5";
        top_axisym = "3,4,7";
    } else {
        return 0;
    }
    if (axisymmetric) {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=TOP\n%s\n",
                           nodes, element_type, elements, bottom_axisym,
                           top_axisym)) {
            return 0;
        }
        snprintf(boundary, sizeof(boundary),
                 "*BOUNDARY,AMPLITUDE=A1\nBOT,2,2\nTOP,2,2,%.17g\n",
                 axial_strain);
    } else {
        if (!append_format(mesh, sizeof(mesh), &used,
                           "*NODE,NSET=NALL\n%s"
                           "*ELEMENT,TYPE=%s,ELSET=EALL\n%s"
                           "*NSET,NSET=LEFT\n%s\n"
                           "*NSET,NSET=BOT\n%s\n"
                           "*NSET,NSET=RIGHT\n%s\n",
                           nodes, element_type, elements, left, bottom,
                           right)) {
            return 0;
        }
        if (fix_lateral) {
            snprintf(boundary, sizeof(boundary),
                     "*BOUNDARY,AMPLITUDE=A1\nLEFT,1,1\nNALL,2,2\n"
                     "RIGHT,1,1,%.17g\n",
                     axial_strain);
        } else {
            snprintf(boundary, sizeof(boundary),
                     "*BOUNDARY,AMPLITUDE=A1\nLEFT,1,1\nBOT,2,2\n"
                     "RIGHT,1,1,%.17g\n",
                     axial_strain);
        }
    }
    dt = 1.0 / (double)increments;
    snprintf(static_line, sizeof(static_line), "%.17g,1.,%.17g,%.17g", dt,
             dt, dt);
    return build_2d_case(
        buffer, size, mesh, material_block,
        axisymmetric ? axisym_quad_section_2d : plane_strip_section_2d,
        boundary, "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "",
        "*STATIC,DIRECT", static_line, "", step_extra_block, print_block,
        file_block);
}

/*
 * 计算二维实体恒定轴向总应变 Norton 蠕变的解析状态。
 * family：0 表示平面应变 CPE（横向和平面外总应变固定为零），1 表示平面应力
 * CPS（横向自由），2 表示轴对称 CAX（径向自由）；axial_strain：固定的轴向
 * 总应变；young、poisson：弹性常数；a、n、m：Norton 参数；increments、dt：
 * 固定增量数和时间增量；stress、strain：输出最终应力和总应变。
 * 平面应变固定横向按 q_new=q_old-3G*Δλ 与 σ、s 的弹性增量关系递推；平面应力
 * 和轴对称按单轴应力下固定轴向总应变 σ/E+λ=ε0 逐步二分求 σ。无返回值。
 */
static void creep_reference_strain_control(int family, double axial_strain,
                                           double young, double poisson,
                                           double a, double n, double m,
                                           int increments, double dt,
                                           double stress[6], double strain[6])
{
    double shear = young / (2.0 * (1.0 + poisson));
    double sigma = 0.0;
    double s = 0.0;
    double q = 0.0;
    double lambda = 0.0;
    double time;
    double time_factor;
    double delta;
    double lo;
    double hi;
    double mid;
    double residual;
    int step;
    int i;

    if (family == 0) {
        sigma = young * (1.0 - poisson) /
                ((1.0 + poisson) * (1.0 - 2.0 * poisson)) * axial_strain;
        s = poisson / (1.0 - poisson) * sigma;
        q = sigma - s;
    }
    for (step = 1; step <= increments; ++step) {
        time = (double)step * dt;
        if (time > 0.0) {
            time_factor = (m == 0.0) ? 1.0 : pow(time, m);
        } else {
            time_factor = (m == 0.0) ? 1.0 : 0.0;
        }
        if (family == 0) {
            lo = 0.0;
            hi = q;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid - q + 3.0 * shear * a * pow(mid, n) *
                                          time_factor * dt;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            q = 0.5 * (lo + hi);
            delta = (sigma - s - q) / (3.0 * shear);
            sigma -= 2.0 * shear * delta;
            s += shear * delta;
        } else {
            lo = 0.0;
            hi = young * axial_strain;
            for (i = 0; i < 200; ++i) {
                mid = 0.5 * (lo + hi);
                residual = mid / young + lambda +
                           a * pow(mid, n) * time_factor * dt - axial_strain;
                if (residual > 0.0) {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            sigma = 0.5 * (lo + hi);
            lambda += a * pow(sigma, n) * time_factor * dt;
        }
    }
    memset(stress, 0, 6 * sizeof(*stress));
    memset(strain, 0, 6 * sizeof(*strain));
    if (family == 0) {
        stress[0] = sigma;
        stress[2] = s;
        strain[0] = axial_strain;
    } else if (family == 1) {
        stress[0] = sigma;
        strain[0] = axial_strain;
        strain[1] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[1];
    } else {
        stress[1] = sigma;
        strain[1] = axial_strain;
        strain[0] = -poisson * sigma / young - 0.5 * lambda;
        strain[2] = strain[0];
    }
}

/*
 * 测试全部 16 种二维实体类型的常轴力 Norton 蠕变解析响应。
 * 覆盖 CPE3/CPE4/CPE4R/CPE6/CPE8、CPS3/CPS4/CPS4R/CPS6/CPS8 和
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R，分别运行 m=0 线性蠕变和 n=2、m=1
 * 时间硬化蠕变；检查固定增量数、积分点数量、均匀应力/总应变解析场、节点
 * 位移、反力平衡、节点外推以及 PEEQ/塑性应变保持零。
 */
static void test_2d_creep_element_types(void)
{
    static const char *const types[16] = {
        "CPE3", "CPE4", "CPE4R", "CPE6", "CPE8",
        "CPS3", "CPS4", "CPS4R", "CPS6", "CPS8",
        "CAX3", "CAX4", "CAX4R", "CAX6", "CAX8", "CAX8R"
    };
    static const char *const materials[2] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n"
    };
    static const double creep_a[2] = {1.0e-3, 1.0e-4};
    static const double creep_n[2] = {1.0, 2.0};
    static const double creep_m[2] = {0.0, 1.0};
    static const int increments = 10;
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double pi = 3.14159265358979323846;
    const double dt = 1.0 / (double)increments;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double nodal_stress_error;
    double nodal_strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    int pass;
    int i;
    int status;

    for (pass = 0; pass < 2; ++pass) {
        for (i = 0; i < 16; ++i) {
            CcxElementType type;
            const CcxElementTypeInfo *info;
            int axisymmetric;
            int family;
            double total_force;
            ccx_int node;
            int zero_peeq;

            MAT_REQUIRE(ccx_element_type_from_name(types[i], &type),
                        "二维蠕变类型名应有效");
            info = ccx_element_type_info(type);
            MAT_REQUIRE(info != NULL, "二维蠕变类型信息应存在");
            axisymmetric = ccx_element_type_is_axisymmetric(type);
            if (axisymmetric) {
                family = 2;
            } else if (strncmp(types[i], "CPS", 3) == 0) {
                family = 1;
            } else {
                family = 0;
            }
            total_force = sigma * (axisymmetric ? 3.0 * pi : 1.0);
            if (type == CCX_ELEMENT_CAX4R) {
                MAT_REQUIRE(build_2d_type_creep_disp_case(
                                text, sizeof(text), types[i], materials[pass],
                                0.01, increments, 0, "",
                                print_block_2d_default, ""),
                            "构造 CAX4R 均匀位移蠕变算例失败");
            } else {
                MAT_REQUIRE(build_2d_type_creep_load_case(
                                text, sizeof(text), types[i], materials[pass],
                                total_force, increments, "",
                                print_block_2d_default, ""),
                            "构造二维蠕变类型算例失败");
            }
            snprintf(name, sizeof(name), "mat_2d_creep_%s_m%d.inp", types[i],
                     pass);
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            if (type == CCX_ELEMENT_CAX4R) {
                creep_reference_strain_control(family, 0.01, young, poisson,
                                               creep_a[pass], creep_n[pass],
                                               creep_m[pass], increments, dt,
                                               stress, strain);
            } else {
                creep_reference_state(family, sigma, young, poisson,
                                      creep_a[pass], creep_n[pass],
                                      creep_m[pass], increments, dt, stress,
                                      strain);
            }
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.increment_count == increments &&
                          result.max_free_residual < 1.0e-5,
                      "二维蠕变类型算例应完成固定增量并满足残差");
            MAT_CHECK(result.element_ip_count[0] ==
                          info->integration_point_count,
                      "二维蠕变积分点数量应与单元类型一致");
            creep_ip_field_error(&result, &model, stress, strain,
                                 &stress_error, &strain_error);
            MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5, "二维蠕变积分点应力和总应变应符合解析场");
            MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                      "二维蠕变节点位移应符合解析均匀应变场");
            creep_reaction_sums(&model, &result, &sum_x, &sum_y);
            tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
            if (type == CCX_ELEMENT_CAX4R) {
                MAT_CHECK(fabs(sum_y) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "CAX4R 均匀位移蠕变约束合力应自平衡");
            } else if (axisymmetric) {
                MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "轴对称蠕变反力应平衡顶边轴力且径向合力为零");
            } else {
                MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                              fabs(sum_y) < tolerance,
                          "平面蠕变反力应平衡右边轴力且横向合力为零");
            }
            creep_nodal_field_error(&result, &model, stress, strain,
                                    &nodal_stress_error,
                                    &nodal_strain_error);
            MAT_CHECK(nodal_stress_error < 1.0e-5 && nodal_strain_error < 1.0e-5, "均匀蠕变场节点外推应力和应变应等于解析场");
            zero_peeq = 1;
            for (node = 0; node < model.node_count; ++node) {
                if (fabs(result.nodal_equivalent_plastic_strain[node]) >
                        1.0e-12 ||
                    fabs(result.element_equivalent_plastic_strain[0]) >
                        1.0e-12 ||
                    fabs(result.element_plastic_strain[0]) > 1.0e-12) {
                    zero_peeq = 0;
                }
            }
            for (node = 0; node < model.element_count; ++node) {
                if (fabs(result.element_equivalent_plastic_strain[
                             (size_t)node]) > 1.0e-12) {
                    zero_peeq = 0;
                }
            }
            MAT_CHECK(zero_peeq == 1,
                      "二维蠕变 PEEQ 和塑性应变输出应保持零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维实体常轴力 Norton 蠕变的解析响应。
 * 覆盖平面应变 CPE4/CPE4R、平面应力 CPS4/CPS4R 和轴对称 CAX4 的单轴常载荷
 * m=0 与 n=2、m=1 蠕变；检查积分点应力/总应变、横向自由收缩、节点位移、
 * 反力平衡以及 PEEQ 保持零。CAX4R 单点减缩积分的边界一致节点力与单点内力
 * 分布不同会激发沙漏模态，统一实体类型一致性改由位移控制测试覆盖。
 */
static void test_2d_creep_constant_load(void)
{
    static const char *const types[5] = {"CPE4", "CPS4", "CAX4", "CPE4R",
                                         "CPS4R"};
    static const char *const materials[2] = {
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n",
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n"
    };
    static const double creep_a[2] = {1.0e-3, 1.0e-4};
    static const double creep_n[2] = {1.0, 2.0};
    static const double creep_m[2] = {0.0, 1.0};
    static const int increments = 10;
    const double sigma = 10.0;
    const double young = 1000.0;
    const double poisson = 0.3;
    const double pi = 3.14159265358979323846;
    const double dt = 1.0 / (double)increments;
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    int pass;
    int i;
    int status;

    for (pass = 0; pass < 2; ++pass) {
        for (i = 0; i < 5; ++i) {
            CcxElementType type;
            int axisymmetric;
            int family;
            double total_force;

            MAT_REQUIRE(ccx_element_type_from_name(types[i], &type),
                        "常轴力二维蠕变类型名应有效");
            axisymmetric = ccx_element_type_is_axisymmetric(type);
            if (axisymmetric) {
                family = 2;
            } else if (strncmp(types[i], "CPS", 3) == 0) {
                family = 1;
            } else {
                family = 0;
            }
            total_force = sigma * (axisymmetric ? 3.0 * pi : 1.0);
            MAT_REQUIRE(build_2d_type_creep_load_case(
                            text, sizeof(text), types[i], materials[pass],
                            total_force, increments, "",
                            print_block_2d_default, ""),
                        "构造二维常轴力蠕变算例失败");
            snprintf(name, sizeof(name), "mat_2d_creep_load_%s_m%d.inp",
                     types[i], pass);
            ccx_error_init(&error);
            ccx_model_init(&model);
            ccx_analysis_spec_init(&spec);
            ccx_static_result_init(&result);
            status = run_mat_case(name, text, &model, &spec, &result, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            creep_reference_state(family, sigma, young, poisson,
                                  creep_a[pass], creep_n[pass], creep_m[pass],
                                  increments, dt, stress, strain);
            MAT_CHECK(result.is_nonlinear == 1 &&
                          result.is_material_nonlinear == 1 &&
                          result.increment_count == increments &&
                          result.max_free_residual < 1.0e-5,
                      "二维常轴力蠕变应完成固定增量并满足残差");
            creep_ip_field_error(&result, &model, stress, strain,
                                 &stress_error, &strain_error);
            MAT_CHECK(stress_error < 1.0e-5 &&
                          strain_error < 1.0e-5,
                      "二维常轴力蠕变应力和总应变应符合解析值");
            MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                      "二维常轴力蠕变位移应符合解析总应变");
            creep_reaction_sums(&model, &result, &sum_x, &sum_y);
            tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
            if (axisymmetric) {
                MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                              fabs(sum_x) < tolerance,
                          "轴对称常轴力蠕变反力应平衡顶边轴力");
            } else {
                MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                              fabs(sum_y) < tolerance,
                          "平面常轴力蠕变反力应平衡右边轴力");
            }
            MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                              1.0e-12 &&
                          fabs(result.element_plastic_strain[0]) < 1.0e-12,
                      "二维常轴力蠕变 PEEQ 与塑性应变应保持零");
            ccx_static_result_free(&result);
            ccx_analysis_spec_free(&spec);
            ccx_model_free(&model);
        }
    }
}

/*
 * 测试二维实体 Norton 蠕变的组合与几何非线性拒绝边界。
 * 覆盖代表性 2D 类型的蠕变与 *PLASTIC 或 *HYPERELASTIC 组合解析拒绝、蠕变模型
 * 与二维 *STEP,NLGEOM 组合拒绝以及蠕变模型与二维接触/绑定组合拒绝；同时
 * 确认三维蠕变路径仍由阶段14测试回归覆盖。
 */
static void test_2d_creep_rejections(void)
{
    static const char *const types[8] = {
        "CPE4", "CPS4", "CAX4", "CPE4R",
        "CPS4R", "CAX4R", "CAX8R", "CPE8"
    };
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const creep_plastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*PLASTIC\n200.,0.\n*CREEP\n1e-3,1.\n";
    static const char *const creep_hyper_material =
        "*MATERIAL,NAME=M\n*HYPERELASTIC,NEO HOOKE\n50.,0.001\n"
        "*CREEP\n1e-3,1.\n";
    char text[16384];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;
    int i;

    for (i = 0; i < 8; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_material, ",NLGEOM"),
                    "构造二维蠕变 NLGEOM 拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_nlgeom_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "二维实体") != NULL,
                  "二维蠕变几何非线性应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    for (i = 0; i < 3; ++i) {
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_plastic_material, ""),
                    "构造二维蠕变塑性组合拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_plastic_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "不支持") != NULL,
                  "二维蠕变与塑性组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
        MAT_REQUIRE(build_2d_type_case(text, sizeof(text), types[i],
                                       creep_hyper_material, ""),
                    "构造二维蠕变超弹性组合拒绝算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_reject_hyper_%s.inp",
                 types[i]);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "HYPERELASTIC") != NULL,
                  "二维蠕变与超弹性组合应明确报错");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    {
        static const char *const contact_types[2] = {"CPE4", "CPS4"};
        int j;

        for (i = 0; i < 2; ++i) {
            for (j = 0; j < 2; ++j) {
                MAT_REQUIRE(build_2d_contact_case_text(text, sizeof(text), j,
                                                       contact_types[i]),
                            "构造二维蠕变接触拒绝算例失败");
                MAT_REQUIRE(strstr(text, "*PLASTIC\n200.,0.\n300.,0.1\n") !=
                                NULL,
                            "接触拒绝算例应包含塑性材料");
                {
                    char *plastic = strstr(text, "*PLASTIC\n200.,0.\n300.,0.1\n");
                    const char *creep = "*CREEP\n1e-9,1.\n";
                    size_t old_length = strlen("*PLASTIC\n200.,0.\n300.,0.1\n");
                    size_t new_length = strlen(creep);
                    size_t tail = strlen(plastic + old_length) + 1;
                    MAT_REQUIRE(new_length <= old_length,
                                "蠕变替换文本应不长于塑性文本");
                    memmove(plastic + new_length, plastic + old_length,
                            tail);
                    memcpy(plastic, creep, new_length);
                }
                snprintf(name, sizeof(name),
                         "mat_2d_creep_reject_contact_%s_%d.inp",
                         contact_types[i], j);
                status = run_mat_case(name, text, &model, &spec, &result,
                                      &error);
                MAT_CHECK(status != CCX_OK &&
                              strstr(error.message, "接触或绑定") != NULL,
                          "二维蠕变与接触/绑定组合应明确报错");
                ccx_static_result_free(&result);
                ccx_analysis_spec_free(&spec);
                ccx_model_free(&model);
            }
        }
    }
}

/*
 * 测试二维 Norton 蠕变的材料点行为、一致切线和温度相关参数解析。
 * 覆盖平面应力单轴常应力 m=0 与 n=2、m=1 的向后欧拉递推、面外应变与
 * σzz=0、蠕变体积不可压缩、面内缩聚切线的有限性/对称性/中心差分一致性；
 * 零和负时间增量、零应变和 m>0 时分析步时间为零的退化；温度相关 A 的
 * 线性插值在平面应力更新中的生效；以及平面应变和轴对称完整六分量应变
 * 向量的切线有限性、对称性和中心差分一致性。
 */
static void test_2d_creep_material_points(void)
{
    CcxModel model;
    CcxModel second;
    CcxModel thermal;
    CcxError error;
    const CcxMaterial *material;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialHistory old_history;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult result;
    CcxMaterialPointResult plus;
    CcxMaterialPointResult minus;
    double in_plane[3];
    double perturbed[3];
    double zz;
    double zz_perturbed;
    double strain[6];
    double perturbed_strain[6];
    double stress[6];
    double tangent[36];
    double sigma = 10.0;
    double young = 1000.0;
    double poisson = 0.3;
    double dt = 0.1;
    double time;
    double lambda;
    double step;
    double value;
    double scale;
    double expected;
    int step_index;
    int i;
    int j;
    int a;
    int b;
    int status;
    static const int map[3] = {0, 1, 3};
    static const int axisym_map[4] = {0, 1, 2, 3};

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK,
                "应能创建二维蠕变材料");
    MAT_REQUIRE(ccx_model_set_elastic(&model, 0, young, poisson, &error) ==
                    CCX_OK,
                "应能定义二维蠕变材料弹性常数");
    MAT_REQUIRE(ccx_model_set_creep(&model, 0, 1.0e-4, 2.0, 0.0, &error) ==
                    CCX_OK,
                "应能定义二维蠕变材料 Norton 参数");
    material = &model.materials[0];

    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step_index = 1; step_index <= 10; ++step_index) {
        time = (double)step_index * dt;
        lambda = 1.0e-4 * sigma * sigma * time;
        old_history = history;
        in_plane[0] = sigma / young + lambda;
        in_plane[1] = -poisson * sigma / young - 0.5 * lambda;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, &old_history, dt, time, &zz, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10,
                  "平面应力 m=0 蠕变机械面外应变应等于横向自由收缩");
        MAT_CHECK(fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.stress[1]) < 1.0e-8 &&
                      fabs(result.stress[2]) < 1.0e-8 &&
                      fabs(result.stress[3]) < 1.0e-8 &&
                      fabs(result.stress[4]) < 1.0e-8 &&
                      fabs(result.stress[5]) < 1.0e-8,
                  "平面应力 m=0 蠕变应力应保持单轴且 σzz=0");
        MAT_CHECK(fabs(result.history.creep_strain[0] - lambda) < 1.0e-10 &&
                      fabs(result.history.creep_strain[1] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[2] + 0.5 * lambda) <
                          1.0e-10 &&
                      fabs(result.history.creep_strain[0] +
                               result.history.creep_strain[1] +
                               result.history.creep_strain[2]) < 1.0e-12 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "平面应力 m=0 蠕变历史应符合偏量不可压缩和等效蠕变应变");
        MAT_CHECK(result.plastic == 1,
                  "平面应力发生蠕变的材料点应标记非弹性流动");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.01) < 1.0e-10,
              "平面应力 m=0 总等效蠕变应变应为 0.01");
    step = 1.0e-6 * fmax(1.0, fabs(in_plane[0]));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            memcpy(perturbed, in_plane, sizeof(perturbed));
            perturbed[b] += step;
            status = ccx_material_plane_stress_update(
                material, perturbed, &old_history, dt, time, &zz_perturbed,
                &plus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed, in_plane, sizeof(perturbed));
            perturbed[b] -= step;
            status = ccx_material_plane_stress_update(
                material, perturbed, &old_history, dt, time, &zz_perturbed,
                &minus, &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[map[a]] - minus.stress[map[a]]) /
                       (2.0 * step);
            value = result.tangent[map[a] * 6 + map[b]];
            MAT_CHECK(fabs(value - expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "平面应力蠕变缩聚切线应与应力中心差分一致");
        }
    }
    for (a = 0; a < 6; ++a) {
        for (b = 0; b < 6; ++b) {
            MAT_CHECK(isfinite(result.tangent[a * 6 + b]),
                      "平面应力蠕变切线应为有限数");
        }
        for (b = a + 1; b < 6; ++b) {
            scale = fmax(1.0, fabs(result.tangent[a * 6 + b]));
            MAT_CHECK(fabs(result.tangent[a * 6 + b] -
                           result.tangent[b * 6 + a]) <= 1.0e-10 * scale,
                      "平面应力蠕变切线应对称");
        }
    }
    ccx_model_free(&model);

    ccx_error_init(&error);
    ccx_model_init(&second);
    MAT_REQUIRE(ccx_model_add_material(&second, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&second, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&second, 0, 1.0e-4, 2.0, 1.0,
                                        &error) == CCX_OK,
                "应能创建 m=1 平面应力蠕变材料");
    material = &second.materials[0];
    ccx_material_history_init(&history);
    lambda = 0.0;
    for (step_index = 1; step_index <= 10; ++step_index) {
        time = (double)step_index * dt;
        lambda += 1.0e-4 * sigma * sigma * time * dt;
        in_plane[0] = sigma / young + lambda;
        in_plane[1] = -poisson * sigma / young - 0.5 * lambda;
        in_plane[2] = 0.0;
        status = ccx_material_plane_stress_update(
            material, in_plane, &history, dt, time, &zz, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                      fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                      fabs(result.stress[2]) < 1.0e-10 &&
                      fabs(result.history.equivalent_creep_strain - lambda) <
                          1.0e-10,
                  "平面应力 m=1 向后欧拉递推应满足解析蠕变应变");
        history = result.history;
    }
    MAT_CHECK(fabs(history.equivalent_creep_strain - 0.0055) < 1.0e-10,
              "平面应力 m=1 总等效蠕变应变应为 0.0055");

    ccx_material_history_init(&zero_history);
    in_plane[0] = sigma / young;
    in_plane[1] = -poisson * sigma / young;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, 0.0, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 &&
                  result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "平面应力零时间增量应退化为纯弹性响应");
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, -0.1, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "平面应力负时间增量应退化为纯弹性响应");
    memset(in_plane, 0, sizeof(in_plane));
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, dt, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.stress[0]) < 1.0e-12 &&
                  fabs(result.stress[1]) < 1.0e-12 &&
                  fabs(result.stress[2]) < 1.0e-12 &&
                  result.plastic == 0,
              "平面应力零应变不应产生应力和蠕变");
    status = ccx_material_plane_stress_update(
        material, in_plane, &zero_history, dt, 0.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.plastic == 0 &&
                  fabs(result.history.equivalent_creep_strain) < 1.0e-15,
              "m>0 且分析步时间为零时不应发生蠕变");
    ccx_model_free(&second);

    ccx_error_init(&error);
    ccx_model_init(&thermal);
    MAT_REQUIRE(ccx_model_add_material(&thermal, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&thermal, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_add_creep_point(&thermal, 0, 1.0e-4, 2.0, 0.0,
                                              0.0, 1, &error) == CCX_OK &&
                    ccx_model_add_creep_point(&thermal, 0, 3.0e-4, 2.0, 0.0,
                                              100.0, 1, &error) == CCX_OK,
                "应能创建温度相关二维蠕变材料");
    status = ccx_material_resolve_temperature(&thermal.materials[0], 50.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(resolved.creep_a - 2.0e-4) < 1.0e-12,
              "温度相关蠕变 A 应按温度线性插值");
    ccx_material_history_init(&zero_history);
    in_plane[0] = sigma / young + 0.02;
    in_plane[1] = -poisson * sigma / young - 0.01;
    in_plane[2] = 0.0;
    status = ccx_material_plane_stress_update(
        &resolved, in_plane, &zero_history, 1.0, 1.0, &zz, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(zz - in_plane[1]) < 1.0e-10 &&
                  fabs(result.stress[0] - sigma) < 1.0e-8 * sigma &&
                  fabs(result.history.equivalent_creep_strain - 0.02) <
                      1.0e-10,
              "平面应力温度相关蠕变应按插值 A 产生解析蠕变应变");
    ccx_model_free(&thermal);

    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "M", &error) == CCX_OK &&
                    ccx_model_set_elastic(&model, 0, young, poisson,
                                          &error) == CCX_OK &&
                    ccx_model_set_creep(&model, 0, 1.0e-4, 2.0, 1.0,
                                        &error) == CCX_OK,
                "应能创建二维蠕变切线测试材料");
    material = &model.materials[0];
    memset(strain, 0, sizeof(strain));
    strain[0] = 0.01;
    strain[1] = -0.002;
    strain[3] = 0.004;
    ccx_material_history_init(&zero_history);
    status = ccx_material_solid_update_step(material, strain, &zero_history,
                                            dt, 0.5, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.history.creep_strain[0] +
                       result.history.creep_strain[1] +
                       result.history.creep_strain[2]) < 1.0e-12 &&
                  result.history.equivalent_creep_strain > 0.0,
              "平面应变蠕变应变应体积不可压缩且等效蠕变应变为正");
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            MAT_CHECK(isfinite(result.tangent[i * 6 + j]),
                      "平面应变蠕变切线应为有限数");
        }
        for (j = i + 1; j < 6; ++j) {
            scale = fmax(1.0, fabs(result.tangent[i * 6 + j]));
            MAT_CHECK(fabs(result.tangent[i * 6 + j] -
                           result.tangent[j * 6 + i]) <= 1.0e-10 * scale,
                      "平面应变蠕变切线应对称");
        }
    }
    step = 1.0e-6;
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[map[b]] += step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &plus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[map[b]] -= step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &minus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[map[a]] - minus.stress[map[a]]) /
                       (2.0 * step);
            MAT_CHECK(fabs(result.tangent[map[a] * 6 + map[b]] - expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "平面应变蠕变切线应与应力中心差分一致");
        }
    }
    memset(strain, 0, sizeof(strain));
    strain[0] = 0.003;
    strain[1] = 0.01;
    strain[2] = 0.004;
    strain[3] = 0.002;
    status = ccx_material_solid_update_step(material, strain, &zero_history,
                                            dt, 0.5, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(result.history.creep_strain[0] +
                       result.history.creep_strain[1] +
                       result.history.creep_strain[2]) < 1.0e-12,
              "轴对称蠕变应变应体积不可压缩");
    for (a = 0; a < 4; ++a) {
        for (b = 0; b < 4; ++b) {
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[axisym_map[b]] += step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &plus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            memcpy(perturbed_strain, strain, sizeof(perturbed_strain));
            perturbed_strain[axisym_map[b]] -= step;
            status = ccx_material_solid_update_step(
                material, perturbed_strain, &zero_history, dt, 0.5, &minus,
                &error);
            MAT_REQUIRE(status == CCX_OK, error.message);
            expected = (plus.stress[axisym_map[a]] -
                        minus.stress[axisym_map[a]]) /
                       (2.0 * step);
            MAT_CHECK(fabs(result.tangent[axisym_map[a] * 6 +
                                           axisym_map[b]] -
                           expected) <=
                          1.0e-3 * fmax(1.0, fabs(expected)),
                      "轴对称蠕变切线应与应力中心差分一致");
        }
    }
    memset(stress, 0, sizeof(stress));
    memset(tangent, 0, sizeof(tangent));
    ccx_model_free(&model);
}

/*
 * 测试二维蠕变固定增量时间传递、步长依赖与自适应分析步。
 * 对平面应变 CPE4 常轴力 m=0 蠕变分别用 4 和 8 个固定增量求解，确认 m=0
 * 时间硬化结果与步长无关并符合解析解；对平面应力 CPS4 的 n=2、m=1 蠕变
 * 分别用 4 和 8 个增量，确认各步均符合向后欧拉递推且粗步长蠕变更大；另以
 * 常数振幅的 CPE4 常轴力 *STATIC 自适应分析步检查多增量提交时间传递与最终
 * 载荷因子。检查增量数、历史记录数和最终总时间。
 */
static void test_2d_creep_time_increments(void)
{
    static const char *const material_m0 =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-3,1.,0.\n";
    static const char *const material_m1 =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude = "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double dt;
    double saved_ux[2];
    int increments[2] = {4, 8};
    int i;
    int status;

    for (i = 0; i < 2; ++i) {
        dt = 1.0 / (double)increments[i];
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), "CPS4", material_m0, 10.0,
                        increments[i], "", print_block_2d_default, ""),
                    "构造 m=0 不同增量 CPS4 蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_time_cps4_m0_%d.inp",
                 increments[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.increment_count == increments[i] &&
                      result.history_count == increments[i] &&
                      result.final_load_factor == 1.0 &&
                      result.history_times[result.history_count - 1] == 1.0,
                  "m=0 二维蠕变应完成指定固定增量并记录时间历史");
        creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-3, 1.0, 0.0,
                              increments[i], dt, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "m=0 二维蠕变结果应与增量划分无关并符合解析解");
        saved_ux[i] = result.displacements[3];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(fabs(saved_ux[0] - saved_ux[1]) < 1.0e-8,
              "m=0 二维蠕变最终位移应与步长无关");

    for (i = 0; i < 2; ++i) {
        dt = 1.0 / (double)increments[i];
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), "CPS4", material_m1, 10.0,
                        increments[i], "", print_block_2d_default, ""),
                    "构造 m=1 不同增量 CPS4 蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_time_cps4_%d.inp",
                 increments[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.increment_count == increments[i] &&
                      result.history_count == increments[i],
                  "m=1 二维蠕变应完成指定固定增量");
        creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-4, 2.0, 1.0,
                              increments[i], dt, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "m=1 二维蠕变应满足各增量向后欧拉解析递推");
        saved_ux[i] = result.displacements[3];
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(saved_ux[0] > saved_ux[1],
              "m=1 时间硬化粗步长二维蠕变位移应大于细步长");

    MAT_REQUIRE(build_2d_case(text, sizeof(text),
                              plane_stress_strip_mesh_2d, material_m0,
                              plane_strip_section_2d,
                              "*BOUNDARY\nLEFT,1,1\n1,2,2\n2,2,2\n3,2,2\n",
                              amplitude, "", "*STATIC", "0.1,1.,0.01,0.2",
                              "*CLOAD,AMPLITUDE=A1\n3,1,5.\n6,1,5.\n", "",
                              print_block_2d_default, ""),
                "构造二维蠕变自适应分析步输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_time_adaptive.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.increment_count >= 5 &&
                  result.max_free_residual < 1.0e-5 &&
                  result.final_load_factor == 1.0,
              "二维蠕变自适应分析步应完成多增量并收敛");
    creep_reference_state(1, 10.0, 1000.0, 0.3, 1.0e-3, 1.0, 0.0, 10, 0.1,
                          stress, strain);
    creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                         &strain_error);
    MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5,
              "二维蠕变自适应分析步最终状态应与 m=0 解析解一致");
    MAT_CHECK(fabs(result.displacements[2 * 3] - strain[0] * 2.0) < 1.0e-5,
              "二维蠕变自适应分析步最终位移应符合解析总应变");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维 Norton 蠕变的温度相关材料路径与结果输出。
 * 第一部分在初温 100 度下对 CPE4/CPS4/CAX4 施加常轴力，验证按 100 度端点
 * 蠕变曲线 A=3e-4 更新并符合解析状态；第二部分在平面应力 CPS4 自由热膨胀
 * 下施加 0 到 100 度温度 ramp，验证温度相关 *ELASTIC 与 *EXPANSION 的 secant
 * 热应变扣除、零应力和零蠕变；第三部分在平面应变 CPE4 条带上施加固定横向
 * 位移、线性增长轴向位移和 0 到 100 度温度 ramp，按增量历史重放温度相关
 * 材料的机械应变更新并比较最终应力/总应变，同时写出 DAT/FRD 检查 NT、ROT、
 * 应力、应变、PEEQ 保持零和节点外推。
 */
static void test_2d_creep_temperature(void)
{
    static const char *const initial_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n"
        "*CREEP\n1e-4,2.,0.,0.\n3e-4,2.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_material =
        "*MATERIAL,NAME=M\n"
        "*ELASTIC\n1000.,0.3,0.\n2000.,0.3,100.\n"
        "*EXPANSION\n1.e-5,0.\n2.e-5,100.\n"
        "*CREEP\n1.e-4,2.,0.,0.\n5.e-4,2.,0.,100.\n"
        "*INITIAL CONDITIONS,TYPE=TEMPERATURE\nNALL,0.\n";
    static const char *const free_boundary =
        "*BOUNDARY\n1,1,2\n2,2,2\n4,1,1\n";
    static const char *const ramp_boundary =
        "*BOUNDARY\nNALL,2,2\nLEFT,1,1\nRIGHT,1,1,0.02\n";
    static const char *const temperature_step = "*TEMPERATURE\nNALL,100.\n";
    static const char *const ramp_print =
        "*NODE PRINT,NSET=NALL\nU,RF,NT,ROT\n"
        "*EL PRINT,ELSET=EALL\nS,E,PEEQ\n";
    static const char *const ramp_file =
        "*NODE FILE\nU,NT,ROT\n*EL FILE\nS,E,PEEQ\n";
    static const char *const initial_types[3] = {"CPE4", "CPS4", "CAX4"};
    const double pi = 3.14159265358979323846;
    char text[8192];
    char name[128];
    char base[1024];
    char path[1100];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    CcxMaterial resolved;
    CcxMaterialHistory history;
    CcxMaterialPointResult replay;
    CcxMaterialPointResult point_result;
    double stress[6];
    double strain[6];
    double total_strain[6];
    double thermal[6];
    double mechanical[6];
    double stress_error;
    double strain_error;
    double nodal_stress_error;
    double nodal_strain_error;
    double sum_x;
    double sum_y;
    double tolerance;
    double time;
    double previous_time;
    double temperature;
    double nodal_peeq[64];
    int status;
    int i;
    int j;
    int e;
    int ip;
    int zero;

    for (i = 0; i < 3; ++i) {
        CcxElementType type;
        int axisymmetric;
        int family;
        double total_force;

        MAT_REQUIRE(ccx_element_type_from_name(initial_types[i], &type),
                    "初温二维蠕变类型名应有效");
        axisymmetric = ccx_element_type_is_axisymmetric(type);
        family = axisymmetric ? 2 : (strncmp(initial_types[i], "CPS", 3) == 0
                                         ? 1
                                         : 0);
        total_force = 10.0 * (axisymmetric ? 3.0 * pi : 1.0);
        MAT_REQUIRE(build_2d_type_creep_load_case(
                        text, sizeof(text), initial_types[i], initial_material,
                        total_force, 5, "", print_block_2d_default, ""),
                    "构造初温二维蠕变算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_temp_init_%s.inp",
                 initial_types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 5 &&
                      result.max_free_residual < 1.0e-5,
                  "初温二维蠕变应完成固定增量并满足残差");
        creep_reference_state(family, 10.0, 1000.0, 0.3, 3.0e-4, 2.0, 0.0,
                              5, 0.2, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5 &&
                      creep_displacement_error(&model, &result, strain) <
                          1.0e-5,
                  "初温二维蠕变应力和应变应按 100 度蠕变曲线解析");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        tolerance = 1.0e-4 * fmax(1.0, fabs(total_force));
        if (axisymmetric) {
            MAT_CHECK(fabs(sum_y + total_force) < tolerance &&
                          fabs(sum_x) < tolerance,
                      "初温轴对称蠕变反力应平衡轴力");
        } else {
            MAT_CHECK(fabs(sum_x + total_force) < tolerance &&
                          fabs(sum_y) < tolerance,
                      "初温平面蠕变反力应平衡轴力");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_stress_quad_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              free_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              print_block_2d_default, ""),
                "构造二维蠕变自由热膨胀输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_temp_free.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 && result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-5,
              "二维蠕变自由热膨胀应完成多增量并收敛");
    for (j = 0; j < 6; ++j) {
        MAT_CHECK(fabs(result.element_stress[j]) < 1.0e-6,
                  "二维蠕变自由热膨胀应力应为零");
        MAT_CHECK(fabs(result.element_plastic_strain[j]) < 1.0e-12,
                  "二维蠕变自由热膨胀塑性应变应为零");
        stress[j] = 0.0;
        strain[j] = 0.0;
    }
    strain[0] = 0.002;
    strain[1] = 0.002;
    strain[2] = 0.002;
    MAT_CHECK(fabs(result.element_strain[0] - 0.002) < 1.0e-8 &&
                  fabs(result.element_strain[1] - 0.002) < 1.0e-8 &&
                  fabs(result.element_strain[2] - 0.002) < 1.0e-8,
              "二维蠕变自由热膨胀总应变应为温度相关 secant 热应变");
    MAT_CHECK(fabs(result.displacements[2 * 3] - 0.002) < 1.0e-8 &&
                  fabs(result.displacements[2 * 3 + 1] - 0.002) < 1.0e-8,
              "二维蠕变自由热膨胀节点位移应符合热应变");
    MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) < 1.0e-12,
              "二维蠕变自由热膨胀 PEEQ 应为零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);

    MAT_REQUIRE(build_2d_case(text, sizeof(text), plane_strip_mesh_2d,
                              ramp_material, plane_strip_section_2d,
                              ramp_boundary, "", "", "*STATIC,DIRECT",
                              "0.1,1.,0.1,0.1", "", temperature_step,
                              ramp_print, ramp_file),
                "构造二维蠕变温度 ramp 输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_temp_ramp.inp", text, &model, &spec,
                          &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(result.is_material_nonlinear == 1 &&
                  result.history_count >= 10 &&
                  result.max_free_residual < 1.0e-5,
              "二维蠕变温度 ramp 应完成多增量并满足残差");
    ccx_material_history_init(&history);
    memset(&replay, 0, sizeof(replay));
    previous_time = 0.0;
    for (i = 0; i < result.history_count; ++i) {
        time = result.history_times[i];
        temperature = 100.0 * time;
        status = ccx_material_resolve_temperature(
            &model.materials[0], temperature, &resolved, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        status = ccx_elastic_thermal_strain_temperature(
            &model.materials[0], temperature, 0.0, thermal, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        memset(total_strain, 0, sizeof(total_strain));
        total_strain[0] = 0.01 * time;
        for (j = 0; j < 6; ++j) {
            mechanical[j] = total_strain[j] - thermal[j];
        }
        status = ccx_material_solid_update_step(
            &resolved, mechanical, &history, time - previous_time, time,
            &point_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        history = point_result.history;
        replay = point_result;
        previous_time = time;
    }
    MAT_CHECK(fabs(result.history_times[result.history_count - 1] - 1.0) <
                  1.0e-12,
              "二维蠕变温度 ramp 最终分析步时间应为 1");
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        int count = result.element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            for (j = 0; j < 6; ++j) {
                double actual =
                    result.element_stress[((size_t)offset + (size_t)ip) * 6 +
                                          (size_t)j];
                double scale = fmax(1.0, fabs(replay.stress[j]));
                MAT_CHECK(fabs(actual - replay.stress[j]) <= 1.0e-5 * scale,
                          "二维蠕变温度 ramp 应力应与增量历史重放一致");
                MAT_CHECK(fabs(result.element_strain[
                                   ((size_t)offset + (size_t)ip) * 6 +
                                   (size_t)j] -
                               total_strain[j]) < 1.0e-8,
                          "二维蠕变温度 ramp 总应变应符合规定位移");
            }
        }
    }
    stress_error = 0.0;
    for (j = 0; j < 6; ++j) {
        stress[j] = replay.stress[j];
        strain[j] = total_strain[j];
    }
    creep_nodal_field_error(&result, &model, stress, strain,
                            &nodal_stress_error, &nodal_strain_error);
    MAT_CHECK(nodal_stress_error < 1.0e-5 &&
                  nodal_strain_error < 1.0e-5,
              "二维蠕变温度 ramp 节点外推应与解析均匀场一致");
    zero = 1;
    for (e = 0; e < model.element_count; ++e) {
        int offset = (int)result.element_ip_offset[e];
        int count = result.element_ip_count[e];
        for (ip = 0; ip < count; ++ip) {
            if (fabs(result.element_equivalent_plastic_strain[
                         (size_t)offset + (size_t)ip]) > 1.0e-12) {
                zero = 0;
            }
            for (j = 0; j < 6; ++j) {
                if (fabs(result.element_plastic_strain[
                             ((size_t)offset + (size_t)ip) * 6 +
                             (size_t)j]) > 1.0e-12) {
                    zero = 0;
                }
            }
        }
    }
    MAT_CHECK(zero == 1, "二维蠕变温度 ramp PEEQ 与塑性应变应保持零");
    snprintf(base, sizeof(base), "%s/mat_2d_creep_temp_ramp",
             g_mat_workdir);
    status = ccx_output_write_results(&model, &spec, &result, base, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    snprintf(path, sizeof(path), "%s.dat", base);
    MAT_CHECK(file_contains(path, "temperatures for set NALL and time") &&
                  file_contains(path, "         1  1.000000E+02") &&
                  file_contains(path, "rotations (rotx,roty,rotz)") &&
                  file_contains(path, "equivalent plastic strain"),
              "二维蠕变温度 ramp DAT 应包含温度、转角、应力和 PEEQ 块");
    snprintf(path, sizeof(path), "%s.frd", base);
    MAT_CHECK(file_contains(path, " -4  DISP") &&
                  file_contains(path, " -4  ROT") &&
                  file_contains(path, " -4  NDTEMP") &&
                  file_contains(path, " -4  STRESS") &&
                  file_contains(path, " -4  TOSTRAIN") &&
                  file_contains(path, " -4  PE") &&
                  file_contains(path, " -1         1 1.00000E+02"),
              "二维蠕变温度 ramp FRD 应包含位移、转角、温度、应力和应变块");
    MAT_REQUIRE(read_frd_last_scalar_block(path, "PE", &model, nodal_peeq),
                "应能读取二维蠕变温度 ramp FRD 的 PE 标量块");
    for (i = 0; i < (int)model.node_count; ++i) {
        MAT_CHECK(fabs(nodal_peeq[i]) < 1.0e-9,
                  "二维蠕变 FRD 节点 PEEQ 应为零");
        MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[i]) <
                      1.0e-12,
                  "二维蠕变节点平均 PEEQ 应为零");
    }
    MAT_CHECK(fabs(result.nodal_stress[0] - replay.stress[0]) <
                  1.0e-5 * fmax(1.0, fabs(replay.stress[0])),
              "二维蠕变温度 ramp 节点平均应力应与均匀场一致");
    MAT_CHECK(fabs(result.rotations[0]) < 1.0e-12 &&
                  fabs(result.rotations[1]) < 1.0e-12 &&
                  fabs(result.rotations[2]) < 1.0e-12,
              "二维蠕变节点转角应保持零");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造轴对称厚壁圆筒内压 Norton 蠕变输入文本。
 * buffer、size：输出缓冲区及字节数；element_type：CAX4、CAX4R、CAX8 或
 * CAX8R；material_block：蠕变材料文本。
 * 返回值：成功返回 1，类型无效或缓冲区不足返回 0。
 * 圆筒内半径 1、外半径 2、高度 1：四节点类型使用 4 个径向单元，八节点类型
 * 使用 2 个径向单元；底边轴向约束、顶边自由，内表面 EINNER 施加常数振幅
 * 的 P4 压力 110；分析步为 *STATIC,DIRECT 二十固定增量。
 */
static int build_axisym_cylinder_creep_case(char *buffer, size_t size,
                                            const char *element_type,
                                            const char *material_block)
{
    CcxElementType type;
    const CcxElementTypeInfo *info;
    char mesh[2048];
    size_t used = 0;

    if (!ccx_element_type_from_name(element_type, &type)) {
        return 0;
    }
    info = ccx_element_type_info(type);
    if (info == NULL) {
        return 0;
    }
    if (info->family == CCX_SHAPE_QUAD4) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.25,0\n3,1.5,0\n4,1.75,0\n5,2,0\n"
                "6,1,1\n7,1.25,1\n8,1.5,1\n9,1.75,1\n10,2,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,7,6\n2,2,3,8,7\n3,3,4,9,8\n4,4,5,10,9\n"
                "*NSET,NSET=NBOT\n1,2,3,4,5\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else if (info->family == CCX_SHAPE_QUAD8) {
        if (!append_format(
                mesh, sizeof(mesh), &used,
                "*NODE,NSET=NALL\n"
                "1,1,0\n2,1.5,0\n3,1.5,1\n4,1,1\n5,1.25,0\n"
                "6,1.5,0.5\n7,1.25,1\n8,1,0.5\n9,2,0\n10,2,1\n"
                "11,1.75,0\n12,2,0.5\n13,1.75,1\n"
                "*ELEMENT,TYPE=%s,ELSET=EALL\n"
                "1,1,2,3,4,5,6,7,8\n2,2,9,10,3,11,12,13,6\n"
                "*NSET,NSET=NBOT\n1,2,5,9,11\n"
                "*ELSET,ELSET=EINNER\n1\n",
                element_type)) {
            return 0;
        }
    } else {
        return 0;
    }
    return build_2d_case(
        buffer, size, mesh, material_block,
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.0\n",
        "*BOUNDARY\nNBOT,2,2\n",
        "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n", "", "*STATIC,DIRECT",
        "0.05,1.,0.05,0.05", "",
        "*DLOAD,AMPLITUDE=A1\nEINNER,P4,110.\n",
        "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n",
        "*NODE FILE\nU\n*EL FILE\nS,E,PEEQ\n");
}

/*
 * 测试轴对称厚壁圆筒内压 Norton 蠕变下完全积分与减缩积分单元的一致性。
 * 比较 CAX4R 与 CAX4、CAX8R 与 CAX8 的内壁径向位移并检查积分点数量、残差、
 * PEEQ 保持零和 CAX8R 双线性节点外推；同时比较较小蠕变系数算例确认有限
 * 蠕变使内壁径向位移增大、应力重分布仍在合理范围。
 */
static void test_2d_creep_axisym_cylinder(void)
{
    static const char *const types[4] = {"CAX4", "CAX4R", "CAX8", "CAX8R"};
    static const int expected_ip[4] = {4, 1, 9, 4};
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-7,2.,0.\n";
    static const char *const small_creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-30,2.,0.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double inner[4];
    double small_inner;
    double max_peeq;
    int status;
    int i;
    int e;
    int ip;
    int j;
    int node;

    for (i = 0; i < 4; ++i) {
        MAT_REQUIRE(build_axisym_cylinder_creep_case(
                        text, sizeof(text), types[i], creep_material),
                    "构造轴对称圆筒蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_cylinder_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 20 &&
                      result.max_free_residual < 1.0e-5,
                  "轴对称圆筒蠕变应完成二十固定增量并满足残差");
        MAT_CHECK(model.element_count > 0 &&
                      result.element_ip_count[0] == expected_ip[i],
                  "轴对称圆筒蠕变积分点数量应正确");
        max_peeq = 0.0;
        for (e = 0; e < model.element_count; ++e) {
            int offset = (int)result.element_ip_offset[e];
            int count = result.element_ip_count[e];
            for (ip = 0; ip < count; ++ip) {
                max_peeq = fmax(max_peeq,
                                fabs(result.element_equivalent_plastic_strain[
                                    (size_t)offset + (size_t)ip]));
                for (j = 0; j < 6; ++j) {
                    MAT_CHECK(fabs(result.element_plastic_strain[
                                       ((size_t)offset + (size_t)ip) * 6 +
                                       (size_t)j]) < 1.0e-12,
                              "轴对称圆筒蠕变塑性应变输出应保持零");
                }
                MAT_CHECK(isfinite(result.element_stress[
                                       ((size_t)offset + (size_t)ip) * 6]),
                          "轴对称圆筒蠕变积分点应力应为有限数");
            }
        }
        MAT_CHECK(max_peeq < 1.0e-12,
                  "轴对称圆筒蠕变 PEEQ 应保持零");
        inner[i] = result.displacements[0];
        MAT_CHECK(isfinite(inner[i]) && inner[i] > 0.0,
                  "轴对称圆筒蠕变内壁径向位移应为正有限值");
        if (i == 3) {
            double accum_stress[64 * 6];
            double weights[64];
            for (node = 0; node < (int)model.node_count; ++node) {
                for (j = 0; j < 6; ++j) {
                    accum_stress[node * 6 + (size_t)j] = 0.0;
                }
                weights[node] = 0.0;
            }
            for (e = 0; e < (int)model.element_count; ++e) {
                const CcxElement *element = &model.elements[e];
                CcxSolidGeometry geometry;
                double coordinates[CCX_MAX_ELEMENT_NODES][3];
                double local_stress[CCX_MAX_ELEMENT_NODES * 6];
                double point_stress[27 * 6];
                int ip_count = result.element_ip_count[e];
                int offset = (int)result.element_ip_offset[e];
                for (node = 0; node < element->node_count; ++node) {
                    for (j = 0; j < 3; ++j) {
                        coordinates[node][j] =
                            model.nodes[element->node_index[node]].xyz[j];
                    }
                }
                status = ccx_solid_geometry_init(
                    element->type, (const double (*)[3])coordinates,
                    element->node_count, 1.0, &geometry, &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (ip = 0; ip < ip_count; ++ip) {
                    for (j = 0; j < 6; ++j) {
                        point_stress[ip * 6 + j] = result.element_stress[
                            ((size_t)offset + (size_t)ip) * 6 + (size_t)j];
                    }
                }
                status = ccx_solid_extrapolate_to_nodes(
                    &geometry, point_stress, ip_count, local_stress, 6,
                    &error);
                MAT_REQUIRE(status == CCX_OK, error.message);
                for (node = 0; node < element->node_count; ++node) {
                    int global_node = (int)element->node_index[node];
                    for (j = 0; j < 6; ++j) {
                        accum_stress[global_node * 6 + (size_t)j] +=
                            local_stress[node * 6 + (size_t)j];
                    }
                    weights[global_node] += 1.0;
                }
            }
            for (node = 0; node < (int)model.node_count; ++node) {
                for (j = 0; j < 6; ++j) {
                    double expected =
                        accum_stress[node * 6 + (size_t)j] / weights[node];
                    MAT_CHECK(fabs(result.nodal_stress[node * 6 + (size_t)j] -
                                   expected) <=
                                  1.0e-5 * fmax(1.0, fabs(expected)),
                              "CAX8R 蠕变节点应力应按双线性外推并平均");
                }
                MAT_CHECK(fabs(result.nodal_equivalent_plastic_strain[node]) <
                              1.0e-12,
                          "CAX8R 蠕变节点 PEEQ 应保持零");
            }
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
    MAT_CHECK(fabs(inner[1] - inner[0]) <= 1.0e-2 * fabs(inner[0]),
              "CAX4R 厚壁圆筒蠕变内壁位移应与 CAX4 一致");
    MAT_CHECK(fabs(inner[3] - inner[2]) <= 1.0e-2 * fabs(inner[2]),
              "CAX8R 厚壁圆筒蠕变内壁位移应与 CAX8 一致");

    MAT_REQUIRE(build_axisym_cylinder_creep_case(
                    text, sizeof(text), "CAX4", small_creep_material),
                "构造轴对称圆筒极小蠕变参考输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model);
    ccx_analysis_spec_init(&spec);
    ccx_static_result_init(&result);
    status = run_mat_case("mat_2d_creep_cylinder_small.inp", text, &model,
                          &spec, &result, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    small_inner = result.displacements[0];
    MAT_CHECK(inner[0] > small_inner &&
                  fabs(inner[0] - small_inner) > 1.0e-7,
              "有限蠕变应使厚壁圆筒内壁径向位移大于极小蠕变参考");
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 测试二维减缩单元在 Norton 蠕变路径下的沙漏稳定性与均匀场一致性。
 * CPS4R/CPE4R/CAX4R 分别以极小蠕变系数非线性路径与同一弹性沙漏算例比较
 * 位移和反力；再以有限蠕变系数检查收敛、单积分点数量、PEEQ 保持零和反力
 * 平衡，确认单点减缩单元的沙漏稳定项在蠕变材料更新下仍保持有效。
 */
static void test_2d_creep_reduced_hourglass(void)
{
    static const char *const types[3] = {"CPS4R", "CPE4R", "CAX4R"};
    static const char *const elastic_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n";
    static const char *const tiny_creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-20,1.,0.\n";
    static const char *const creep_material =
        "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n*CREEP\n1e-8,1.,0.\n";
    char text[8192];
    char name[128];
    CcxModel linear_model;
    CcxAnalysisSpec linear_spec;
    CcxStaticResult linear_result;
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double linear_displacement[12];
    double linear_reaction[12];
    double sum_x;
    double sum_y;
    int status;
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], elastic_material, 1),
                    "构造减缩蠕变弹性参考沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_el_%s.inp", types[i]);
        ccx_error_init(&error);
        ccx_model_init(&linear_model);
        ccx_analysis_spec_init(&linear_spec);
        ccx_static_result_init(&linear_result);
        status = run_mat_case(name, text, &linear_model, &linear_spec,
                              &linear_result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        for (j = 0; j < 12; ++j) {
            linear_displacement[j] = linear_result.displacements[j];
            linear_reaction[j] = linear_result.reactions[j];
        }
        ccx_static_result_free(&linear_result);
        ccx_analysis_spec_free(&linear_spec);
        ccx_model_free(&linear_model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], tiny_creep_material, 0),
                    "构造减缩极小蠕变沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_tiny_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.element_ip_count[0] == 1 &&
                      result.max_free_residual < 1.0e-5,
                  "减缩单元极小蠕变非线性路径应满足残差和单积分点");
        for (j = 0; j < 12; ++j) {
            MAT_CHECK(fabs(result.displacements[j] - linear_displacement[j]) <=
                          1.0e-7 * fmax(1.0, fabs(linear_displacement[j])),
                      "减缩单元极小蠕变位移应与含沙漏弹性解一致");
            MAT_CHECK(fabs(result.reactions[j] - linear_reaction[j]) <=
                          1.0e-5 * fmax(1.0, fabs(linear_reaction[j])),
                      "减缩单元极小蠕变反力应与含沙漏弹性解一致");
        }
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);

        MAT_REQUIRE(build_2d_reduced_hourglass_case(
                        text, sizeof(text), types[i], creep_material, 0),
                    "构造减缩有限蠕变沙漏算例失败");
        snprintf(name, sizeof(name), "mat_2d_creep_hg_%s.inp", types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.element_ip_count[0] == 1 &&
                      result.increment_count == 10 &&
                      result.max_free_residual < 1.0e-5,
                  "减缩有限蠕变沙漏算例应收敛并保持单积分点");
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                      1.0e-12 &&
                      fabs(result.element_plastic_strain[0]) < 1.0e-12,
                  "减缩蠕变沙漏算例 PEEQ 与塑性应变应保持零");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        if (types[i][0] == 'C') {
            if (types[i][1] == 'A') {
                MAT_CHECK(fabs(sum_x) < 1.0e-4,
                          "CAX4R 蠕变沙漏算例径向自由反力合力应为零");
            } else {
                MAT_CHECK(fabs(sum_y) < 1.0e-4,
                          "平面减缩蠕变沙漏算例横向反力合力应为零");
            }
        }
        MAT_CHECK(isfinite(result.displacements[2]) &&
                      isfinite(result.displacements[3]),
                  "减缩蠕变沙漏算例位移应为有限数");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 测试平面应变固定横向位移常轴力 Norton 蠕变解析响应。
 * 对 CPE4 和 CPE4R 两单元条带固定全部节点 y 位移并施加恒定右端轴力，使平面
 * 应变和横向总应变均为零；检查横向应力按 Δs=0.5EΔλ/(1-ν) 演化、轴向总应变
 * 增大、节点位移、反力平衡、积分点应力和 PEEQ 保持零。材料为 n=2、m=1。
 */
static void test_2d_creep_plane_strain_fixed_lateral(void)
{
    static const char *const meshes[2] = {plane_strip_mesh_2d,
                                          plane_strain_cpe4r_strip_mesh_2d};
    static const char *const types[2] = {"CPE4", "CPE4R"};
    static const char *const material =
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*CREEP\n1e-4,2.,1.\n";
    static const char *const amplitude = "*AMPLITUDE,NAME=A1\n0.,1.,1.,1.\n";
    char text[8192];
    char name[128];
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    double stress[6];
    double strain[6];
    double stress_error;
    double strain_error;
    double sum_x;
    double sum_y;
    int status;
    int i;

    for (i = 0; i < 2; ++i) {
        MAT_REQUIRE(build_2d_case(
                        text, sizeof(text), meshes[i], material,
                        plane_strip_section_2d,
                        "*BOUNDARY\nLEFT,1,1\nNALL,2,2\n", amplitude, "",
                        "*STATIC,DIRECT", "0.1,1.,0.1,0.1",
                        "*CLOAD,AMPLITUDE=A1\n3,1,5.\n6,1,5.\n", "",
                        print_block_2d_default, ""),
                    "构造平面应变固定横向蠕变输入失败");
        snprintf(name, sizeof(name), "mat_2d_creep_fixed_lateral_%s.inp",
                 types[i]);
        ccx_error_init(&error);
        ccx_model_init(&model);
        ccx_analysis_spec_init(&spec);
        ccx_static_result_init(&result);
        status = run_mat_case(name, text, &model, &spec, &result, &error);
        MAT_REQUIRE(status == CCX_OK, error.message);
        MAT_CHECK(result.is_material_nonlinear == 1 &&
                      result.increment_count == 10 &&
                      result.max_free_residual < 1.0e-5,
                  "固定横向平面应变蠕变应完成十增量并满足残差");
        creep_reference_state(3, 10.0, 1000.0, 0.3, 1.0e-4, 2.0, 1.0, 10,
                              0.1, stress, strain);
        creep_ip_field_error(&result, &model, stress, strain, &stress_error,
                             &strain_error);
        MAT_CHECK(stress_error < 1.0e-5 && strain_error < 1.0e-5,
                  "固定横向平面应变蠕变应力和总应变应符合解析值");
        MAT_CHECK(creep_displacement_error(&model, &result, strain) <
                      1.0e-5,
                  "固定横向平面应变蠕变轴向位移应符合解析值");
        MAT_CHECK(fabs(result.element_strain[1]) < 1.0e-10 &&
                      fabs(result.element_strain[2]) < 1.0e-10,
                  "固定横向平面应变蠕变横向和面外总应变应为零");
        MAT_CHECK(result.element_stress[2] > 0.0 &&
                      result.element_stress[2] < 10.0,
                  "固定横向平面应变蠕变面外约束应力应为正且小于轴向应力");
        creep_reaction_sums(&model, &result, &sum_x, &sum_y);
        MAT_CHECK(fabs(sum_x + 10.0) < 1.0e-4 &&
                      fabs(sum_y) < 1.0e-4,
                  "固定横向平面应变蠕变反力应平衡轴力且横向合力为零");
        MAT_CHECK(fabs(result.element_equivalent_plastic_strain[0]) <
                      1.0e-12,
                  "固定横向平面应变蠕变 PEEQ 应保持零");
        ccx_static_result_free(&result);
        ccx_analysis_spec_free(&spec);
        ccx_model_free(&model);
    }
}

/*
 * 检查各向异性/正交各向异性线弹性材料矩阵、各向同性退化、矩阵校验和组合拒绝。
 */
static void test_anisotropic_elastic_materials(void)
{
    static const double aniso_iso_constants[21] = {
        1200.0, 400.0, 1200.0, 400.0, 400.0, 1200.0,
        0.0, 0.0, 0.0, 400.0, 0.0, 0.0, 0.0, 0.0, 400.0,
        0.0, 0.0, 0.0, 0.0, 0.0, 400.0
    };
    static const double ortho_iso_constants[9] = {
        1200.0, 400.0, 1200.0, 400.0, 400.0, 1200.0,
        400.0, 400.0, 400.0
    };
    double bad_constants[21];
    double anisotropic[36];
    double orthotropic[36];
    double isotropic[36];
    double matrix[36];
    double strain[6];
    double young = 0.0;
    double poisson = 0.0;
    CcxModel model;
    CcxModel isotropic_model;
    CcxModel ortho_model;
    CcxModel bad_model;
    CcxModel expansion_model;
    CcxMaterial resolved;
    CcxError error;
    CcxError check_error;
    int status;
    int i;
    double max_diff;

    /* 各向异性 21 常数设置为各向同性等价矩阵时与既有 E、nu 路径一致。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ANISO", &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(
        &model, 0, aniso_iso_constants, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(ccx_material_is_anisotropic_elastic(&model.materials[0]) == 1,
              "各向异性材料应被判定为各向异性弹性");
    ccx_model_init(&isotropic_model);
    MAT_REQUIRE(ccx_model_add_material(&isotropic_model, "ISO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&isotropic_model, 0, 1000.0, 0.25,
                                      &error) == CCX_OK,
                error.message);
    status = ccx_elastic_solid_matrix(&model.materials[0], 3, 0, anisotropic,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_solid_matrix(&isotropic_model.materials[0], 3, 0,
                                      isotropic, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    ccx_model_free(&isotropic_model);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(anisotropic[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-10,
              "各向异性各向同性退化矩阵应与 E、nu 矩阵一致");

    /* 正交各向异性 9 常数退化到相同各向同性矩阵。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_orthotropic(
        &ortho_model, 0, ortho_iso_constants, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(ortho_model.materials[0].elastic_type ==
                      CCX_ELASTIC_ORTHOTROPIC &&
                  ortho_model.materials[0].young == 0.0 &&
                  ortho_model.materials[0].poisson == 0.0,
              "正交各向异性材料应保存类型并清零各向同性参数");
    status = ccx_elastic_solid_matrix(&ortho_model.materials[0], 3, 0,
                                      orthotropic, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(orthotropic[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-10,
              "正交各向异性各向同性退化矩阵应与 E、nu 矩阵一致");
    MAT_CHECK(fabs(orthotropic[3]) < 1.0e-12 &&
                  fabs(orthotropic[5]) < 1.0e-12,
              "正交各向异性不应含正应力-剪应力耦合项");
    ccx_model_free(&ortho_model);

    /* 二维实体、轴对称和各向同性参数接口拒绝各向异性矩阵。 */
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 0, matrix,
                                      &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "三维实体") != NULL,
              "各向异性材料用于二维实体应明确报错");
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 1, matrix,
                                      &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "三维实体") != NULL,
              "各向异性材料用于平面应变应明确报错");
    ccx_error_init(&error);
    status = ccx_material_elastic_properties(&model.materials[0], 0.0, &young,
                                             &poisson, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向同性参数接口") != NULL,
              "各向异性材料不应通过各向同性参数接口查询");

    /* 矩阵校验：对称、正定和有限性。 */
    memcpy(matrix, isotropic, sizeof(matrix));
    status = ccx_elastic_matrix_validate(matrix, &error);
    MAT_CHECK(status == CCX_OK, "各向同性 3D 矩阵应为对称正定");
    memcpy(matrix, isotropic, sizeof(matrix));
    matrix[1] += 1.0;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "对称") != NULL,
              "非对称刚度矩阵应被拒绝");
    memset(matrix, 0, sizeof(matrix));
    matrix[0] = 1.0;
    matrix[7] = 1.0;
    matrix[1] = 2.0;
    matrix[6] = 2.0;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "正定") != NULL,
              "非正定刚度矩阵应被拒绝");
    memcpy(matrix, isotropic, sizeof(matrix));
    matrix[0] = INFINITY;
    ccx_error_init(&check_error);
    status = ccx_elastic_matrix_validate(matrix, &check_error);
    MAT_CHECK(status != CCX_OK && strstr(check_error.message, "有限数") != NULL,
              "含非有限数的刚度矩阵应被拒绝");

    /* 模型设置接口拒绝非正定常数、重复定义和组合冲突。 */
    memset(bad_constants, 0, sizeof(bad_constants));
    bad_constants[0] = 1.0;
    bad_constants[1] = 2.0;
    bad_constants[2] = 1.0;
    bad_constants[5] = 1.0;
    bad_constants[9] = 1.0;
    bad_constants[14] = 1.0;
    bad_constants[20] = 1.0;
    ccx_error_init(&error);
    ccx_model_init(&bad_model);
    MAT_REQUIRE(ccx_model_add_material(&bad_model, "BAD", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(&bad_model, 0,
                                               bad_constants, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "模型设置接口应拒绝非正定各向异性常数");
    ccx_model_free(&bad_model);
    ccx_error_init(&error);
    status = ccx_model_set_elastic_anisotropic(
        &model, 0, aniso_iso_constants, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "各向异性弹性常数重复定义应被拒绝");
    ccx_error_init(&error);
    status = ccx_model_set_plastic_hardening(&model, 0, 0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "PLASTIC") != NULL,
              "各向异性线弹性不应接受 *PLASTIC");
    ccx_error_init(&error);
    status = ccx_model_add_plastic_point_temperature(
        &model, 0, 300.0, 0.0, 0.0, 0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "PLASTIC") != NULL,
              "各向异性线弹性不应接受塑性数据点");
    ccx_error_init(&error);
    status = ccx_model_add_creep_point(&model, 0, 1.0, 2.0, 0.0, 0.0, 0,
                                       &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "CREEP") != NULL,
              "各向异性线弹性不应接受 *CREEP");
    ccx_error_init(&error);
    status = ccx_model_set_expansion(&model, 0, 1.0e-5, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "EXPANSION") != NULL,
              "各向异性线弹性不应接受 *EXPANSION");
    ccx_error_init(&error);
    status = ccx_model_add_expansion_point(&model, 0, 1.0e-5, 20.0, 0.0,
                                           &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "EXPANSION") != NULL,
              "各向异性线弹性不应接受温度相关 *EXPANSION");

    /* 先定义 *EXPANSION 再定义各向异性弹性也应拒绝。 */
    ccx_error_init(&error);
    ccx_model_init(&expansion_model);
    MAT_REQUIRE(ccx_model_add_material(&expansion_model, "EXP", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_expansion(&expansion_model, 0, 1.0e-5, 0.0,
                                        &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_anisotropic(
        &expansion_model, 0, aniso_iso_constants, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "EXPANSION") != NULL,
              "已定义 *EXPANSION 时不应接受各向异性弹性");
    ccx_model_free(&expansion_model);

    /* 密度仍允许；温度解析副本保留各向异性矩阵。 */
    status = ccx_model_set_density(&model, 0, 2.0, &error);
    MAT_CHECK(status == CCX_OK, "各向异性材料应允许定义密度");
    status = ccx_material_resolve_temperature(&model.materials[0], 25.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] -
                           model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(resolved.elastic_type == CCX_ELASTIC_ANISOTROPIC &&
                  max_diff == 0.0,
              "材料温度解析副本应保留各向异性类型和矩阵");

    /* 热应变路径拒绝非零温差；零温差保持零应变。 */
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 1.0, strain,
                                        &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "热膨胀") != NULL,
              "各向异性线弹性应拒绝常热膨胀温度载荷");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 0.0, strain,
                                        &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(strain[0]) + fabs(strain[1]) + fabs(strain[2]) +
                      fabs(strain[3]) + fabs(strain[4]) + fabs(strain[5]) ==
                  0.0,
              "零温差下各向异性热应变应为零");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 25.0, 20.0, strain, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "热膨胀") != NULL,
              "各向异性线弹性应拒绝温度相关热应变路径");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain_temperature(
        &model.materials[0], 20.0, 20.0, strain, &error);
    MAT_CHECK(status == CCX_OK,
              "各向异性线弹性同温度热应变查询应返回零");

    ccx_model_free(&model);
}

/*
 * 检查各向异性/正交各向异性材料方向旋转、各向同性不变性、90 度方向
 * 性质交换以及温度数据点的分量插值、端点截断和解析副本。
 */
static void test_anisotropic_temperature_and_orientation(void)
{
    static const double arbitrary_axes[9] = {
        1.0 / 3.0, 2.0 / 3.0, -2.0 / 3.0,
        2.0 / 3.0, 1.0 / 3.0, 2.0 / 3.0,
        2.0 / 3.0, -2.0 / 3.0, -1.0 / 3.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    static const double ortho_constants1[9] = {
        1000.0, 300.0, 2000.0, 200.0, 250.0, 3000.0,
        400.0, 500.0, 600.0
    };
    static const double ortho_constants2[9] = {
        2000.0, 600.0, 4000.0, 400.0, 500.0, 6000.0,
        800.0, 1000.0, 1200.0
    };
    static const double aniso_constants[21] = {
        300000.0, 110000.0, 320000.0, 130000.0, 140000.0, 350000.0,
        160000.0, 170000.0, 180000.0, 390000.0, 200000.0, 210000.0,
        220000.0, 230000.0, 440000.0, 250000.0, 260000.0, 270000.0,
        280000.0, 290000.0, 500000.0
    };
    double isotropic[36];
    double rotated[36];
    double restored[36];
    double original[36];
    double transposed[9];
    double matrix[36];
    double midpoint[36];
    double expected_swap[36];
    double bad_constants[9];
    double bad_matrix[36];
    CcxModel model;
    CcxModel iso_model;
    CcxMaterial resolved;
    CcxMaterial isolated;
    CcxError error;
    int status;
    int i;
    int j;
    double max_diff;

    /* 各向同性矩阵在任意正交旋转下保持不变。 */
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&iso_model, 0, 1000.0, 0.25, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 3, 0,
                                         isotropic, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(isotropic, arbitrary_axes, rotated,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - isotropic[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9, "各向同性矩阵旋转后应保持不变");
    ccx_model_free(&iso_model);

    /* 正交各向异性绕 z 轴旋转 90 度后 x、y 材料性质交换。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ORTHO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &model, 0, ortho_constants1, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(model.materials[0].elastic_matrix,
                                       swap_xy_axes, rotated, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    memset(expected_swap, 0, sizeof(expected_swap));
    expected_swap[0] = 2000.0;
    expected_swap[1] = 300.0;
    expected_swap[2] = 250.0;
    expected_swap[6] = 300.0;
    expected_swap[7] = 1000.0;
    expected_swap[8] = 200.0;
    expected_swap[12] = 250.0;
    expected_swap[13] = 200.0;
    expected_swap[14] = 3000.0;
    expected_swap[21] = 400.0;
    expected_swap[28] = 600.0;
    expected_swap[35] = 500.0;
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - expected_swap[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "90 度旋转应交换正交各向异性 x、y 性质与 xz、yz 剪切刚度");
    status = ccx_elastic_matrix_validate(rotated, &error);
    MAT_CHECK(status == CCX_OK && fabs(rotated[3]) < 1.0e-12,
              "旋转后正交各向异性矩阵应保持对称正定且无正应力-剪应力耦合");
    ccx_model_free(&model);

    /* 一般各向异性矩阵旋转后反向旋转应还原，并保持对称正定。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ANISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_anisotropic(
                    &model, 0, aniso_constants, &error) == CCX_OK,
                error.message);
    memcpy(original, model.materials[0].elastic_matrix, sizeof(original));
    status = ccx_elastic_matrix_rotate(original, arbitrary_axes, rotated,
                                       &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            transposed[i * 3 + j] = arbitrary_axes[j * 3 + i];
        }
    }
    status = ccx_elastic_matrix_rotate(rotated, transposed, restored, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(restored[i] - original[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-7,
              "各向异性矩阵先旋转再转置旋转应还原局部矩阵");
    status = ccx_elastic_matrix_validate(rotated, &error);
    MAT_CHECK(status == CCX_OK, "旋转后各向异性矩阵应保持对称正定");
    ccx_model_free(&model);
    {
        double invalid[9];
        memcpy(invalid, arbitrary_axes, sizeof(invalid));
        invalid[0] = NAN;
        ccx_error_init(&error);
        status = ccx_elastic_matrix_rotate(isotropic, invalid, rotated,
                                           &error);
        MAT_CHECK(status != CCX_OK &&
                      strstr(error.message, "有限数") != NULL,
                  "方向余弦含非有限数应被拒绝");
    }

    /* 温度相关正交各向异性数据点、插值、端点截断和解析副本。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "TEMP", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                    &model, 0, ortho_constants1, 100.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_orthotropic_point(
                    &model, 0, ortho_constants2, 300.0, &error) == CCX_OK,
                error.message);
    MAT_CHECK(model.materials[0].elastic_temperature_dependent == 1 &&
                  model.materials[0].elastic_matrix_point_count == 2 &&
                  model.materials[0].elastic_type ==
                      CCX_ELASTIC_ORTHOTROPIC,
              "温度相关正交各向异性数据点应正确保存");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 50.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] -
                           model.materials[0].elastic_matrix_points[0]
                               .matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12, "低于首温度应取首温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 400.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] -
                           model.materials[0].elastic_matrix_points[1]
                               .matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12, "高于末温度应取末温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], 200.0, midpoint, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double expected =
            0.5 * (model.materials[0].elastic_matrix_points[0].matrix[i] +
                   model.materials[0].elastic_matrix_points[1].matrix[i]);
        double diff = fabs(midpoint[i] - expected);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12,
              "中间温度矩阵应按分量线性插值");
    status = ccx_elastic_solid_matrix_temperature(
        &model.materials[0], 200.0, 3, 0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12,
              "温度相关各向异性实体矩阵查询应与矩阵插值一致");
    status = ccx_material_resolve_temperature(&model.materials[0], 200.0,
                                              &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-12 &&
                  resolved.elastic_type == CCX_ELASTIC_ORTHOTROPIC &&
                  resolved.young == 0.0 && resolved.poisson == 0.0,
              "材料温度解析副本应更新插值矩阵并保留各向异性类型");
    ccx_error_init(&error);
    status = ccx_material_elastic_matrix_temperature(
        &model.materials[0], NAN, matrix, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "温度") != NULL,
              "温度相关矩阵查询应拒绝非有限温度");

    /* 温度点错误边界：非递增温度、非正定矩阵、不同类型混用。 */
    ccx_error_init(&error);
    status = ccx_model_add_elastic_orthotropic_point(
        &model, 0, ortho_constants1, 300.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "严格递增") != NULL,
              "温度数据点温度必须严格递增");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_anisotropic_point(
        &model, 0, aniso_constants, 400.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不同类型") != NULL,
              "同一材料不能混用不同温度相关弹性类型");
    memset(bad_constants, 0, sizeof(bad_constants));
    bad_constants[0] = 1000.0;
    bad_constants[1] = 2000.0;
    bad_constants[2] = 1000.0;
    bad_constants[5] = 1000.0;
    bad_constants[6] = 400.0;
    bad_constants[7] = 400.0;
    bad_constants[8] = 400.0;
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "BAD", &error) == CCX_OK,
                error.message);
    status = ccx_model_add_elastic_orthotropic_point(
        &iso_model, 0, bad_constants, 100.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "温度点矩阵非正定应被拒绝");
    ccx_model_free(&iso_model);

    /* 温度相关数据缺失时查询应明确报错。 */
    isolated = model.materials[0];
    isolated.elastic_matrix_points = NULL;
    isolated.elastic_matrix_point_count = 0;
    isolated.elastic_matrix_point_capacity = 0;
    isolated.elastic_temperature_dependent = 1;
    ccx_error_init(&error);
    status = ccx_material_elastic_matrix_temperature(
        &isolated, 200.0, bad_matrix, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "缺失") != NULL,
              "温度相关矩阵数据点缺失应明确报错");
    ccx_model_free(&model);
}

/*
 * 检查工程常数各向异性线弹性：柔度求逆得到的刚度矩阵与等价正交各向异性
 * 常数一致、各向同性退化与 E/nu 路径一致、方向旋转、温度点插值与端点
 * 截断、材料解析副本、二维/各向同性接口拒绝以及 E/G/泊松比/组合错误边界。
 */
static void test_engineering_constants_materials(void)
{
    static const double engineering[9] = {
        1000.0, 2000.0, 3000.0, 0.2, 0.1, 0.15, 400.0, 500.0, 600.0
    };
    static const double equivalent_ortho[9] = {
        1152.6990754548165, 530.8678795108858, 2314.345362362064,
        465.2549955263943, 679.9880703847302, 3292.5738144944826,
        400.0, 500.0, 600.0
    };
    static const double engineering_iso[9] = {
        1000.0, 1000.0, 1000.0, 0.3, 0.3, 0.3,
        384.61538461538464, 384.61538461538464, 384.61538461538464
    };
    static const double engineering_high[9] = {
        2000.0, 4000.0, 6000.0, 0.2, 0.1, 0.15, 800.0, 1000.0, 1200.0
    };
    static const double swap_xy_axes[9] = {
        0.0, -1.0, 0.0,
        1.0, 0.0, 0.0,
        0.0, 0.0, 1.0
    };
    double matrix[36];
    double iso_matrix[36];
    double rotated[36];
    double rotated_ortho[36];
    double midpoint[36];
    double strain[6];
    double bad_constants[9];
    double young = 0.0;
    double poisson = 0.0;
    CcxModel model;
    CcxModel ortho_model;
    CcxModel iso_model;
    CcxMaterial resolved;
    CcxError error;
    int status;
    int i;
    double max_diff;

    /* 工程常数应与由柔度矩阵求逆得到的正交各向异性刚度矩阵一致。 */
    ccx_error_init(&error);
    ccx_model_init(&model);
    MAT_REQUIRE(ccx_model_add_material(&model, "ENG", &error) == CCX_OK,
                error.message);
    status = ccx_model_set_elastic_engineering(&model, 0, engineering,
                                               &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(model.materials[0].elastic_type == CCX_ELASTIC_ENGINEERING &&
                  model.materials[0].elastic_defined == 1 &&
                  model.materials[0].young == 0.0 &&
                  model.materials[0].poisson == 0.0,
              "工程常数材料应保存 ENGINEERING 类型并清零各向同性参数");
    MAT_CHECK(ccx_material_is_anisotropic_elastic(&model.materials[0]) == 1,
              "工程常数材料应被判定为各向异性弹性");
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    status = ccx_model_set_elastic_orthotropic(&ortho_model, 0,
                                               equivalent_ortho, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(model.materials[0].elastic_matrix[i] -
                           ortho_model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "工程常数转换矩阵应与等价正交各向异性常数矩阵一致");
    MAT_CHECK(fabs(model.materials[0].elastic_matrix[0] -
                   1152.6990754548165) < 1.0e-9 &&
                  fabs(model.materials[0].elastic_matrix[35] - 600.0) <
                      1.0e-12,
              "工程常数刚度项应与柔度求逆公式一致");
    ccx_model_free(&ortho_model);

    /* 各向同性等效工程常数应与既有 E、nu 矩阵一致。 */
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ISO", &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic(&iso_model, 0, 1000.0, 0.3, &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_elastic_solid_matrix(&iso_model.materials[0], 3, 0,
                                         iso_matrix, &error) == CCX_OK,
                error.message);
    ccx_model_free(&iso_model);
    ccx_error_init(&error);
    ccx_model_init(&iso_model);
    MAT_REQUIRE(ccx_model_add_material(&iso_model, "ENGISO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_engineering(
                    &iso_model, 0, engineering_iso, &error) == CCX_OK,
                error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(iso_model.materials[0].elastic_matrix[i] -
                           iso_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "各向同性等效工程常数矩阵应与 E、nu 矩阵一致");
    ccx_model_free(&iso_model);

    /* 三维实体矩阵查询、二维和等向参数接口拒绝。 */
    status = ccx_elastic_solid_matrix(&model.materials[0], 3, 0, matrix,
                                      &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(matrix[i] - model.materials[0].elastic_matrix[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff == 0.0,
              "工程常数材料三维实体矩阵应直接使用转换后的刚度矩阵");
    ccx_error_init(&error);
    status = ccx_elastic_solid_matrix(&model.materials[0], 2, 0, matrix,
                                      &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "三维实体") != NULL,
              "工程常数材料用于二维实体应明确报错");
    ccx_error_init(&error);
    status = ccx_material_elastic_properties(&model.materials[0], 0.0,
                                             &young, &poisson, &error);
    MAT_CHECK(status != CCX_OK &&
                  strstr(error.message, "各向同性参数接口") != NULL,
              "工程常数材料不应通过各向同性参数接口查询");

    /* 方向旋转：工程常数与等价正交各向异性旋转结果一致。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "ORTHO", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_set_elastic_orthotropic(
                    &ortho_model, 0, equivalent_ortho, &error) == CCX_OK,
                error.message);
    status = ccx_elastic_matrix_rotate(model.materials[0].elastic_matrix,
                                       swap_xy_axes, rotated, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    status = ccx_elastic_matrix_rotate(
        ortho_model.materials[0].elastic_matrix, swap_xy_axes,
        rotated_ortho, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(rotated[i] - rotated_ortho[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9,
              "工程常数矩阵方向旋转结果应与等价正交各向异性一致");
    MAT_CHECK(fabs(rotated[0] - 2314.345362362064) < 1.0e-8 &&
                  fabs(rotated[7] - 1152.6990754548165) < 1.0e-8,
              "绕 z 轴 90 度旋转应交换工程常数 x、y 刚度");
    ccx_model_free(&ortho_model);

    /* 温度相关工程常数点：插值、端点截断、解析副本和类型混用拒绝。 */
    ccx_error_init(&error);
    ccx_model_init(&ortho_model);
    MAT_REQUIRE(ccx_model_add_material(&ortho_model, "TEMP", &error) ==
                    CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_engineering_point(
                    &ortho_model, 0, engineering, 100.0, &error) == CCX_OK,
                error.message);
    MAT_REQUIRE(ccx_model_add_elastic_engineering_point(
                    &ortho_model, 0, engineering_high, 300.0, &error) ==
                    CCX_OK,
                error.message);
    MAT_CHECK(ortho_model.materials[0].elastic_type ==
                      CCX_ELASTIC_ENGINEERING &&
                  ortho_model.materials[0].elastic_temperature_dependent == 1 &&
                  ortho_model.materials[0].elastic_matrix_point_count == 2,
              "温度相关工程常数点应保存类型与两个温度点");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 200.0, midpoint, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double expected =
            0.5 * (ortho_model.materials[0].elastic_matrix_points[0].matrix[i] +
                   ortho_model.materials[0].elastic_matrix_points[1].matrix[i]);
        double diff = fabs(midpoint[i] - expected);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9, "工程常数中间温度矩阵应按分量线性插值");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 50.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(matrix[0] - 1152.6990754548165) < 1.0e-9,
              "工程常数低于首温度应取首温度点矩阵");
    status = ccx_material_elastic_matrix_temperature(
        &ortho_model.materials[0], 500.0, matrix, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    MAT_CHECK(fabs(matrix[0] - 2.0 * 1152.6990754548165) < 1.0e-8,
              "工程常数高于末温度应取末温度点矩阵");
    status = ccx_material_resolve_temperature(&ortho_model.materials[0],
                                              200.0, &resolved, &error);
    MAT_REQUIRE(status == CCX_OK, error.message);
    max_diff = 0.0;
    for (i = 0; i < 36; ++i) {
        double diff = fabs(resolved.elastic_matrix[i] - midpoint[i]);
        if (diff > max_diff) {
            max_diff = diff;
        }
    }
    MAT_CHECK(max_diff < 1.0e-9 &&
                  resolved.elastic_type == CCX_ELASTIC_ENGINEERING &&
                  resolved.young == 0.0 && resolved.poisson == 0.0,
              "工程常数温度解析副本应更新插值矩阵并保留 ENGINEERING 类型");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_engineering_point(
        &ortho_model, 0, engineering, 200.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "严格递增") != NULL,
              "工程常数温度数据点温度必须严格递增");
    ccx_error_init(&error);
    status = ccx_model_add_elastic_orthotropic_point(
        &ortho_model, 0, equivalent_ortho, 400.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "不同类型") != NULL,
              "工程常数与正交各向异性温度数据不能混用");
    ccx_model_free(&ortho_model);

    /* 常值接口错误边界：E/G 非正、非有限、泊松比正定失败、重复和组合。 */
    memset(bad_constants, 0, sizeof(bad_constants));
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[0] = 0.0;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "大于 0") != NULL,
              "工程常数接口应拒绝非正 E");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[7] = -1.0;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "大于 0") != NULL,
              "工程常数接口应拒绝非正 G");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[3] = 1.5;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "正定") != NULL,
              "工程常数接口应拒绝破坏柔度矩阵正定性的泊松比");
    memcpy(bad_constants, engineering, sizeof(bad_constants));
    bad_constants[4] = NAN;
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, bad_constants,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "有限数") != NULL,
              "工程常数接口应拒绝非有限常数");
    ccx_error_init(&error);
    status = ccx_model_set_elastic_engineering(&model, 0, engineering,
                                               &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "重复定义") != NULL,
              "工程常数弹性重复定义应被拒绝");
    ccx_error_init(&error);
    status = ccx_model_set_plastic_hardening(&model, 0, 0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "PLASTIC") != NULL,
              "工程常数线弹性不应接受 *PLASTIC");
    ccx_error_init(&error);
    status = ccx_model_add_creep_point(&model, 0, 1.0, 2.0, 0.0, 0.0, 0,
                                       &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "CREEP") != NULL,
              "工程常数线弹性不应接受 *CREEP");
    ccx_error_init(&error);
    status = ccx_model_set_expansion(&model, 0, 1.0e-5, 0.0, &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "EXPANSION") != NULL,
              "工程常数线弹性不应接受 *EXPANSION");
    ccx_error_init(&error);
    status = ccx_elastic_thermal_strain(&model.materials[0], 1.0, strain,
                                        &error);
    MAT_CHECK(status != CCX_OK && strstr(error.message, "热膨胀") != NULL,
              "工程常数线弹性应拒绝热应变温度载荷");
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
    test_hyperfoam_parser_and_combinations();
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
    test_2d_plastic_element_types();
    test_plane_strain_plastic_cycle_and_output();
    test_plane_strain_vs_3d_cyclic();
    test_axisymmetric_plastic_uniaxial_and_hoop();
    test_2d_plastic_temperature();
    test_2d_plastic_rejections();
    test_2d_creep_rejections();
    test_2d_plastic_linear_regression();
    test_plane_stress_element_types();
    test_plane_stress_material_points();
    test_plane_stress_cycle_and_output();
    test_plane_stress_temperature();
    test_2d_reduced_plastic_element_types();
    test_2d_reduced_hourglass();
    test_2d_reduced_cycle_and_output();
    test_2d_reduced_axisym_and_cylinder();
    test_2d_reduced_temperature();
    test_2d_creep_element_types();
    test_2d_creep_constant_load();
    test_2d_creep_plane_strain_fixed_lateral();
    test_2d_creep_material_points();
    test_2d_creep_time_increments();
    test_2d_creep_temperature();
    test_2d_creep_axisym_cylinder();
    test_2d_creep_reduced_hourglass();
    test_anisotropic_elastic_materials();
    test_anisotropic_temperature_and_orientation();
    test_engineering_constants_materials();
    if (g_mat_failures == 0) {
        printf("材料非线性测试通过：%d 项检查\n", g_mat_checks);
    } else {
        printf("材料非线性测试失败：%d/%d 项检查未通过\n",
               g_mat_failures, g_mat_checks);
    }
    return g_mat_failures == 0 ? 0 : 1;
}
