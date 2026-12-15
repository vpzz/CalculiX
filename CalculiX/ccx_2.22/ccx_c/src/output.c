#include "output.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 在基础路径后追加扩展名并打开输出文件。
 * base：不含扩展名的输出路径；suffix：扩展名，包含点号；file：输出文件指针地址；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，路径分配或打开失败返回 CCX_ERR_IO。
 */
static int open_output_file(const char *base, const char *suffix, FILE **file,
                            CcxError *error)
{
    size_t length = strlen(base) + strlen(suffix) + 1;
    char *path = (char *)malloc(length);

    if (path == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配输出路径失败");
        return error->code;
    }
    snprintf(path, length, "%s%s", base, suffix);
    *file = fopen(path, "w");
    if (*file == NULL) {
        ccx_error_set(error, CCX_ERR_IO, 0, "打开输出文件失败：%s", path);
        free(path);
        return error->code;
    }
    free(path);
    return CCX_OK;
}

/*
 * 检查并关闭输出文件，把写入错误转换为统一错误码。
 * file：待关闭文件；name：输出文件类别；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入或关闭失败返回 CCX_ERR_IO。
 */
static int close_output_file(FILE *file, const char *name, CcxError *error)
{
    int failed = ferror(file);

    if (fclose(file) != 0) {
        failed = 1;
    }
    if (failed) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 %s 文件失败", name);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 输出 ASCII 二进制计算结果文件，检查每一步写入状态以便统一收尾。
 * stream：输出流；format：printf 格式串；后续参数：格式参数。
 * 返回值：成功返回 0；流已出错返回 EOF。
 */
static int write_text(FILE *stream, const char *format, ...)
{
    va_list args;
    int status;

    va_start(args, format);
    status = vfprintf(stream, format, args);
    va_end(args);
    if (status < 0 || ferror(stream)) {
        return EOF;
    }
    return status;
}

/*
 * 写出 FRD 网格节点块、单元块和材料表头。
 * model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
/*
 * 返回单元对应的 FRD 单元类型码；弹簧和阻尼器没有几何单元。
 * type：单元类型。
 * 返回值：FRD 类型码，无几何单元返回 0。
 */
static int frd_element_type(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_T3D2:
    case CCX_ELEMENT_B31:
    case CCX_ELEMENT_B31R:
        return 11;
    case CCX_ELEMENT_B32:
    case CCX_ELEMENT_B32R:
        return 12;
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
    case CCX_ELEMENT_CAX3:
    case CCX_ELEMENT_S3:
        return 8;
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CAX4:
    case CCX_ELEMENT_CAX4R:
    case CCX_ELEMENT_S4:
    case CCX_ELEMENT_S4R:
        return 7;
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CAX6:
    case CCX_ELEMENT_S6:
        return 10;
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CAX8:
    case CCX_ELEMENT_CAX8R:
    case CCX_ELEMENT_S8:
    case CCX_ELEMENT_S8R:
        return 9;
    case CCX_ELEMENT_C3D4:
        return 3;
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
        return 1;
    case CCX_ELEMENT_C3D10:
        return 6;
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        return 4;
    case CCX_ELEMENT_C3D6:
        return 2;
    case CCX_ELEMENT_C3D15:
        return 5;
    default:
        return 0;
    }
}

/*
 * 写出 FRD 网格节点块、单元块和材料表头。
 * model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_mesh(const CcxModel *model, FILE *file, CcxError *error)
{
    size_t i;
    size_t j;
    size_t written_elements = 0;

    if (write_text(file, "    1C\n") == EOF) {
        goto failure;
    }
    if (write_text(file, "    1UPGM               CCX-C\n") == EOF ||
        write_text(file, "    1UVERSION           PHASE 3\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->material_count; ++i) {
        if (write_text(file, "    1UMAT%5zu%-56s\n", i + 1,
                       model->materials[i].name) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, "    2C%30zu%38d\n", (size_t)model->node_count, 1) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, model->nodes[i].xyz[0],
                       model->nodes[i].xyz[1], model->nodes[i].xyz[2]) == EOF) {
            goto failure;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (frd_element_type(model->elements[i].type) != 0) {
            ++written_elements;
        }
    }
    if (write_text(file, " -3\n") == EOF ||
        write_text(file, "    3C%30zu%38d\n", written_elements, 1) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        int frd_type = frd_element_type(element->type);
        if (frd_type == 0) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%5d%5d%5d\n",
                       element->id, frd_type, 0, 1) == EOF) {
            goto failure;
        }
        for (j = 0; j < (size_t)element->node_count; j += 10) {
            size_t k;
            size_t limit = j + 10;
            if (write_text(file, " -2") == EOF) {
                goto failure;
            }
            if (limit > (size_t)element->node_count) {
                limit = (size_t)element->node_count;
            }
            for (k = j; k < limit; ++k) {
                if (write_text(file, "%10" PRId64,
                               model->nodes[element->node_index[k]].id) == EOF) {
                    goto failure;
                }
            }
            if (write_text(file, "\n") == EOF) {
                goto failure;
            }
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 网格失败");
    return error->code;
}

/*
 * 写出 FRD 步长记录头，之后的每个结果块都引用该步。
 * spec：分析请求；model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_step_header(const CcxModel *model,
                                 const CcxAnalysisSpec *spec, FILE *file,
                                 CcxError *error)
{
    if (write_text(file, "    1PSTEP                         1           1"
                         "           1          \n") == EOF ||
        write_text(file, "  100CL  101 %11.9f%12zu                     0"
                         "    1           1\n",
                   spec->step_time, (size_t)model->node_count) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 步长头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 FRD 节点位移结果块。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_displacement(const CcxModel *model,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  DISP        4    1\n"
                         " -5  D1          1    2    1    0\n"
                         " -5  D2          1    2    2    0\n"
                         " -5  D3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, result->displacements[i * 3],
                       result->displacements[i * 3 + 1],
                       result->displacements[i * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 位移结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点转角结果块，按 stride 和 offset 从节点状态数组中读取三个转角。
 * model：模型；values：节点状态数组；stride：每个节点分量数量；offset：转角
 * 分量起始偏移；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_rotation_values(const CcxModel *model,
                                     const double *values, size_t stride,
                                     size_t offset, FILE *file,
                                     CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  ROT         4    1\n"
                         " -5  ROTX        1    2    1    0\n"
                         " -5  ROTY        1    2    2    0\n"
                         " -5  ROTZ        1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        const double *value = &values[i * stride + offset];
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, value[0], value[1], value[2]) ==
            EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 转角结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点反力结果块。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_reaction(const CcxModel *model,
                              const CcxStaticResult *result, FILE *file,
                              CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  FORC        4    1\n"
                         " -5  F1          1    2    1    0\n"
                         " -5  F2          1    2    2    0\n"
                         " -5  F3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, result->reactions[i * 3],
                       result->reactions[i * 3 + 1],
                       result->reactions[i * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 反力结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点应力结果块，内部顺序转换为 SXX、SYY、SZZ、SXY、SYZ、SZX。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_stress(const CcxModel *model, const CcxStaticResult *result,
                            FILE *file, CcxError *error)
{
    size_t i;
    const double *stress;

    if (write_text(file, " -4  STRESS      6    1\n"
                         " -5  SXX         1    4    1    1\n"
                         " -5  SYY         1    4    2    2\n"
                         " -5  SZZ         1    4    3    3\n"
                         " -5  SXY         1    4    1    2\n"
                         " -5  SYZ         1    4    2    3\n"
                         " -5  SZX         1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        stress = &result->nodal_stress[i * 6];
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, stress[0], stress[1], stress[2],
                       stress[3], stress[5], stress[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 应力结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点平均等效塑性应变标量块，未提供节点数组时按零输出。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_pe(const CcxModel *model, const CcxStaticResult *result,
                        FILE *file, CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  PE          1    1\n"
                         " -5  PE          1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        double value = 0.0;
        if (result->nodal_equivalent_plastic_strain != NULL) {
            value = result->nodal_equivalent_plastic_strain[i];
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E\n",
                       model->nodes[i].id, value) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 等效塑性应变结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点总应变结果块，分量顺序转换为 EXX、EYY、EZZ、EXY、EYZ、EZX。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_strain(const CcxModel *model, const CcxStaticResult *result,
                            FILE *file, CcxError *error)
{
    size_t i;
    const double *strain;

    if (write_text(file, " -4  TOSTRAIN    6    1\n"
                         " -5  EXX         1    4    1    1\n"
                         " -5  EYY         1    4    2    2\n"
                         " -5  EZZ         1    4    3    3\n"
                         " -5  EXY         1    4    1    2\n"
                         " -5  EYZ         1    4    2    3\n"
                         " -5  EZX         1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        strain = &result->nodal_strain[i * 6];
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, strain[0], strain[1], strain[2],
                       strain[3], strain[5], strain[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 应变结果失败");
    return error->code;
}

/*
 * 写出完整 FRD 文件：网格、步长记录以及请求的位移、转角、应力、应变、
 * 等效塑性应变和反力块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_frd_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    int status;

    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_rf ||
        spec->el_file_s || spec->el_file_e || spec->el_file_peeq) {
        status = write_frd_step_header(model, spec, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_file_u) {
        status = write_frd_displacement(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_file_rot) {
        status = write_frd_rotation_values(model, result->rotations, 3, 0,
                                           file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_file_s) {
        status = write_frd_stress(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_file_e) {
        status = write_frd_strain(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_file_peeq) {
        status = write_frd_pe(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_file_rf) {
        status = write_frd_reaction(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出动力学时间快照对应的 FRD 步长记录头。
 * model：模型；increment：增量序号；time：分析步时间；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_step_header(const CcxModel *model,
                                         ccx_int increment, double time,
                                         FILE *file, CcxError *error)
{
    if (write_text(file, "    1PSTEP                         1%12" PRId64
                         "           1          \n", increment) == EOF ||
        write_text(file, "  100CL  101 %11.9f%12zu                     1"
                         "%12" PRId64 "           1\n",
                   time, (size_t)model->node_count, increment) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入动力学 FRD 步长头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出动力学快照的平移位移或速度 FRD 结果块。
 * model：模型；values：按 6 自由度连续存放的快照状态；velocity：1 写速度，
 * 0 写位移；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_translation(const CcxModel *model,
                                         const double *values, int velocity,
                                         FILE *file, CcxError *error)
{
    size_t i;
    const char *block = velocity ? "VELO" : "DISP";
    const char *prefix = velocity ? "V" : "D";

    if (write_text(file,
                   " -4  %-8s    4    1\n"
                   " -5  %s1          1    2    1    0\n"
                   " -5  %s2          1    2    2    0\n"
                   " -5  %s3          1    2    3    0\n"
                   " -5  ALL         1    2    0    0    1ALL\n",
                   block, prefix, prefix, prefix) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, values[i * 6],
                       values[i * 6 + 1], values[i * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入动力学 FRD 位移/速度块失败");
    return error->code;
}

/*
 * 写出动力学快照的节点残差力 FRD 结果块。
 * model：模型；reactions：按 6 自由度连续存放的残差；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_reaction(const CcxModel *model,
                                      const double *reactions, FILE *file,
                                      CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  FORC        4    1\n"
                         " -5  F1          1    2    1    0\n"
                         " -5  F2          1    2    2    0\n"
                         " -5  F3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, reactions[i * 6],
                       reactions[i * 6 + 1], reactions[i * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入动力学 FRD 反力块失败");
    return error->code;
}

/*
 * 写出动力学快照的节点分配单元应变能 FRD 结果块。
 * model：模型；energies：每个节点的应变能；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_energy(const CcxModel *model,
                                    const double *energies, FILE *file,
                                    CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  ENER        1    1\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E\n",
                       model->nodes[i].id, energies[i]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入动力学 FRD 能量块失败");
    return error->code;
}

/*
 * 判断某增量是否达到指定输出频率；频率为 0 时只在最终增量输出。
 * increment：当前增量；final_increment：最终增量；frequency：输出频率。
 * 返回值：需要输出返回 1，否则返回 0。
 */
static int dynamic_output_due(ccx_int increment, ccx_int final_increment,
                              int frequency)
{
    if (frequency <= 0) {
        return increment == final_increment;
    }
    return increment == final_increment || (increment % frequency) == 0;
}

/*
 * 写出完整动态 FRD 文件，按输出频率遍历快照和节点/单元输出项。
 * model：模型；spec：分析请求；result：动态结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_file(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    ccx_int final_increment = result->dynamic_increment_count;
    int status;
    int node_file = spec->node_file_u || spec->node_file_rot ||
                    spec->node_file_v ||
                    spec->node_file_rf;
    int el_file = spec->el_file_ener || spec->el_file_s || spec->el_file_e;

    if (spec->el_file_peeq) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "动力分析结果不支持 PEEQ 输出");
        return error->code;
    }

    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        ccx_int increment = result->dynamic_increments[snapshot];
        double time = result->dynamic_times[snapshot];
        size_t base = (size_t)snapshot * (size_t)model->node_count * 6;
        const double *u = &result->dynamic_displacements[base];
        const double *v = &result->dynamic_velocities[base];
        const double *r = &result->dynamic_reactions[base];

        if (node_file && dynamic_output_due(increment, final_increment,
                                            spec->node_file_frequency)) {
            status = write_frd_dynamic_step_header(model, increment, time,
                                                   file, error);
            if (status != CCX_OK) {
                return status;
            }
            if (spec->node_file_u) {
                status = write_frd_dynamic_translation(model, u, 0, file,
                                                       error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (spec->node_file_rot) {
                status = write_frd_rotation_values(model, u, 6, 3, file,
                                                   error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (spec->node_file_v) {
                status = write_frd_dynamic_translation(model, v, 1, file,
                                                       error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (spec->node_file_rf) {
                status = write_frd_dynamic_reaction(model, r, file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
        if (el_file &&
            dynamic_output_due(increment, final_increment,
                               spec->el_file_frequency)) {
            CcxStaticResult snapshot_result;

            status = write_frd_dynamic_step_header(model, increment, time,
                                                   file, error);
            if (status != CCX_OK) {
                return status;
            }
            if (spec->el_file_ener) {
                const double *energies = &result->dynamic_energies[
                    (size_t)snapshot * (size_t)model->node_count];
                status = write_frd_dynamic_energy(model, energies, file, error);
                if (status != CCX_OK) {
                    return status;
                }
            }
            if (spec->el_file_s || spec->el_file_e) {
                ccx_static_result_init(&snapshot_result);
                status = ccx_analysis_evaluate_linear_results(
                    model, spec, u, &snapshot_result, error);
                if (status != CCX_OK) {
                    ccx_static_result_free(&snapshot_result);
                    return status;
                }
                if (spec->el_file_s) {
                    status = write_frd_stress(model, &snapshot_result, file,
                                              error);
                }
                if (status == CCX_OK && spec->el_file_e) {
                    status = write_frd_strain(model, &snapshot_result, file,
                                              error);
                }
                ccx_static_result_free(&snapshot_result);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入动力学 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 遍历节点打印的节点范围，返回指定序号对应的节点索引。
 * model：模型；spec：分析请求；position：范围内序号；node_index：输出节点索引；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效或索引越界返回相应错误码。
 */
static int printed_node_at(const CcxModel *model, const CcxAnalysisSpec *spec,
                           size_t position, ccx_int *node_index,
                           CcxError *error)
{
    ccx_int set_index;
    ccx_int node_id;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        if (position >= (size_t)model->node_sets[set_index].count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合索引越界");
            return error->code;
        }
        node_id = model->node_sets[set_index].ids[position];
        *node_index = ccx_model_find_node(model, node_id);
    } else {
        if (position >= (size_t)model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印索引越界");
            return error->code;
        }
        *node_index = (ccx_int)position;
    }
    if (*node_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印引用了不存在的节点");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 获取节点打印范围内的节点数量。
 * model：模型；spec：分析请求；count：输出节点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
static int printed_node_count(const CcxModel *model,
                              const CcxAnalysisSpec *spec, size_t *count,
                              CcxError *error)
{
    ccx_int set_index;

    if (spec->node_print_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->node_print_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点打印集合不存在");
            return error->code;
        }
        *count = model->node_sets[set_index].count;
    } else {
        *count = model->node_count;
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出节点位移块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_displacement(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n displacements (vx,vy,vz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            vx            vy            vz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       result->displacements[node_index * 3],
                       result->displacements[node_index * 3 + 1],
                       result->displacements[node_index * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 位移块失败");
    return error->code;
}

/*
 * 在 .dat 文件中按给定时间写出节点转角块，按 stride 和 offset 读取三个转角。
 * model：模型；spec：分析请求；values：节点状态数组；stride：每个节点分量
 * 数量；offset：转角起始偏移；time：块标题中的时间；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_rotation_values(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     const double *values, size_t stride,
                                     size_t offset, double time, FILE *file,
                                     CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n rotations (rotx,roty,rotz) for set %s and time"
                         " %14.7E\n\n"
                         "        node           rotx           roty"
                         "           rotz\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        const double *value;
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        value = &values[(size_t)node_index * stride + offset];
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id, value[0], value[1],
                       value[2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 转角块失败");
    return error->code;
}

/*
 * 取指定节点的当前总温度：初始温度加分析步 *TEMPERATURE 覆盖值，重复覆盖时
 * 取数组中的最后一个值。
 * model：模型；spec：分析请求；node_index：节点索引。
 * 返回值：节点当前总温度。
 */
static double node_total_temperature(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     ccx_int node_index)
{
    double temperature = model->nodes[node_index].initial_temperature;
    ccx_int i;

    for (i = 0; i < spec->temperature_count; ++i) {
        if (spec->temperatures[i].node_index == node_index) {
            temperature = spec->temperatures[i].value;
        }
    }
    return temperature;
}

/*
 * 在 .dat 文件中写出节点温度块，标题与官方 temperatures 块一致。
 * model：模型；spec：分析请求；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_temperature(const CcxModel *model,
                                 const CcxAnalysisSpec *spec, FILE *file,
                                 CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n temperatures for set %s and time"
                         " %14.7E\n\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%10" PRId64 "%14.6E\n",
                       model->nodes[node_index].id,
                       node_total_temperature(model, spec, node_index)) ==
            EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 温度块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出节点反力块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_reaction(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              const CcxStaticResult *result, FILE *file,
                              CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset : "ALL";
    if (write_text(file, "\n forces (fx,fy,fz) for set %s and time"
                         " %14.7E\n\n"
                         "        node            fx            fy            fz\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       result->reactions[node_index * 3],
                       result->reactions[node_index * 3 + 1],
                       result->reactions[node_index * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 反力块失败");
    return error->code;
}

/*
 * 判断单元是否属于 .dat 应力打印的筛选集合。
 * model：模型；spec：分析请求；element_index：单元索引；include：输出是否包含；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，集合无效返回相应错误码。
 */
static int element_in_print_set(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                ccx_int element_index, int *include,
                                CcxError *error)
{
    ccx_int set_index;
    size_t i;

    if (spec->el_print_elset[0] == '\0') {
        *include = 1;
        return CCX_OK;
    }
    set_index = ccx_model_find_element_set(model, spec->el_print_elset);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元打印集合不存在");
        return error->code;
    }
    *include = 0;
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        if (model->elements[element_index].id ==
            model->element_sets[set_index].ids[i]) {
            *include = 1;
            break;
        }
    }
    return CCX_OK;
}

/*
 * 在 .dat 文件中写出单元积分点应力块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_stress(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, double time,
                            FILE *file, CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n stresses (elem, integ.pnt.,sxx,syy,szz,sxy,sxz,syz)"
                         " for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value =
                &result->element_stress[((size_t)offset + point) * 6];
            if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                 "%14.6E%14.6E%14.6E\n",
                           model->elements[i].id, point + 1,
                           value[0], value[1], value[2], value[3], value[4],
                           value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应力块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出离心力块，按所选单元逐行输出元素号和 ω²。
 * model：模型；spec：分析请求；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败或单元打印集合无效返回相应错误码。
 * 未施加 CENTRIF 载荷的单元输出 0；输出值为输入的角速度平方，不按分析步时间
 * 或振幅缩放；输出格式与官方 centrifugal force 块兼容。
 */
static int write_dat_centrifugal(const CcxModel *model,
                                 const CcxAnalysisSpec *spec, FILE *file,
                                 CcxError *error)
{
    size_t i;
    ccx_int dload_index;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n centrifugal force(element,omega square) for set %s"
                         " and time %14.7E\n\n",
                   set_name, spec->step_time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        double omega_squared = 0.0;

        status = element_in_print_set(model, spec, (ccx_int)i, &include,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        for (dload_index = 0; dload_index < model->dload_count;
             ++dload_index) {
            const CcxDistributedLoad *load = &model->dloads[dload_index];
            if (load->kind == CCX_DLOAD_CENTRIF &&
                load->element_index == (ccx_int)i) {
                omega_squared = load->omega_squared;
                break;
            }
        }
        if (write_text(file, "%10" PRId64 "%14.6E\n",
                       model->elements[i].id, omega_squared) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 离心力块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出单元积分点总应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_strain(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, double time,
                            FILE *file, CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n strains (elem, integ.pnt.,exx,eyy,ezz,exy,exz,eyz)"
                         " for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            const double *value =
                &result->element_strain[((size_t)offset + point) * 6];
            if (write_text(file, "%10" PRId64 " %3zu%14.6E%14.6E%14.6E"
                                 "%14.6E%14.6E%14.6E\n",
                           model->elements[i].id, point + 1,
                           value[0], value[1], value[2], value[3], value[4],
                           value[5]) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 应变块失败");
    return error->code;
}

/*
 * 在 .dat 文件中写出等效塑性应变块，按单元和积分点逐行输出。
 * model：模型；spec：分析请求；result：静力结果；time：块标题中的时间；
 * file：输出文件；error：错误对象。线性弹性结果的等效塑性应变按零输出。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_peeq(const CcxModel *model,
                          const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, double time,
                          FILE *file, CcxError *error)
{
    size_t i;
    size_t point;
    ccx_int offset;
    int include = 0;
    int status;
    const char *set_name = (spec->el_print_elset[0] != '\0')
                               ? spec->el_print_elset
                               : "ALL";

    if (write_text(file, "\n equivalent plastic strain (elem, integ.pnt.,peeq)"
                         " for set %s and time %14.7E\n\n",
                   set_name, time) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        status = element_in_print_set(model, spec, (ccx_int)i, &include, error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        offset = result->element_ip_offset[i];
        for (point = 0; point < (size_t)result->element_ip_count[i]; ++point) {
            double value = 0.0;
            if (result->element_equivalent_plastic_strain != NULL) {
                value = result->element_equivalent_plastic_strain[
                    (size_t)offset + point];
            }
            if (write_text(file, "%10" PRId64 " %3zu%14.6E\n",
                           model->elements[i].id, point + 1, value) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 等效塑性应变块失败");
    return error->code;
}

/*
 * 把接触从节点最终状态写入 .dat 文件。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 每条记录包含从节点号、激活/粘着标志、间隙、压力、物理切向应力和滑移。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_contact(const CcxModel *model,
                             const CcxStaticResult *result, FILE *file,
                             CcxError *error)
{
    ccx_int i;

    if (write_text(file,
                   "\n contact status (slave node, active, stick, gap, "
                   "pressure, tx, ty, tz, slip)\n"
                   "     slave active stick          gap     pressure"
                   "            tx            ty            tz        slip\n")
        == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入接触状态表失败");
        return error->code;
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];
        ccx_int node_id = model->nodes[status->slave_node_index].id;
        if (write_text(file,
                       "%10" PRId64 " %6d %5d %12.6E %12.6E"
                       " %12.6E %12.6E %12.6E %12.6E\n",
                       node_id, status->active, status->stick,
                       status->gap, status->pressure, status->traction[0],
                       status->traction[1], status->traction[2],
                       status->slip) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入接触状态失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 写出 .dat 文件，按请求包含节点位移、节点转角、节点温度、节点反力、单元
 * 应变、单元应力、离心力和等效塑性应变打印块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_dat_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    int status;

    if (spec->node_print_u || spec->node_print_rot || spec->node_print_nt ||
        spec->node_print_rf || spec->el_print_s || spec->el_print_e ||
        spec->el_print_peeq || spec->el_print_cent) {
        if (write_text(file, "\n                        S T E P       1\n\n\n"
                             "                                INCREMENT     1\n")
                == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 步长头失败");
            return error->code;
        }
    }
    if (spec->node_print_u) {
        status = write_dat_displacement(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_print_rot) {
        status = write_dat_rotation_values(model, spec, result->rotations, 3, 0,
                                           spec->step_time, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_print_rf) {
        status = write_dat_reaction(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->node_print_nt) {
        status = write_dat_temperature(model, spec, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_e) {
        status = write_dat_strain(model, spec, result, spec->step_time, file,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_s) {
        status = write_dat_stress(model, spec, result, spec->step_time, file,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_cent) {
        status = write_dat_centrifugal(model, spec, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->el_print_peeq) {
        status = write_dat_peeq(model, spec, result, spec->step_time, file,
                                error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (result->contact_status_count > 0) {
        status = write_dat_contact(model, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出 .sta 静力步摘要文件；非线性静力按收敛增量逐行记录。
 * spec：分析请求；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_file(const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    double time = spec->step_time;
    ccx_int i;
    double previous_time = 0.0;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
        return error->code;
    }
    if (result != NULL && result->history_count > 0) {
        for (i = 0; i < result->history_count; ++i) {
            double step_time = result->history_times[i];
            double increment_time = step_time - previous_time;
            if (write_text(file,
                           "     1%11" PRId64 "     1%11" PRId64
                           "%14.6E%14.6E%14.6E\n",
                           result->history_increments[i],
                           result->history_iterations[i], step_time,
                           step_time, increment_time) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
                return error->code;
            }
            previous_time = step_time;
        }
        return CCX_OK;
    }
    if (write_text(file,
                   "     1          1     1     1%14.6E%14.6E%14.6E\n",
                   time, time, time) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .sta 文件失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出动态结果中某个时间快照的节点位移、速度或反力 DAT 块。
 * model：模型；spec：分析请求；values：6 自由度连续存放的快照值；
 * time：分析步时间；title：块标题；columns：列标题；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_dynamic_nodal_block(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const double *values, double time,
                                         const char *title,
                                         const char *columns, FILE *file,
                                         CcxError *error)
{
    size_t count = 0;
    size_t i;
    ccx_int node_index;
    const char *set_name;
    int status;

    status = printed_node_count(model, spec, &count, error);
    if (status != CCX_OK) {
        return status;
    }
    set_name = (spec->node_print_nset[0] != '\0') ? spec->node_print_nset
                                                  : "ALL";
    if (write_text(file, "\n %s for set %s and time"
                         " %14.7E\n\n%s\n",
                   title, set_name, time, columns) == EOF) {
        goto failure;
    }
    for (i = 0; i < count; ++i) {
        status = printed_node_at(model, spec, i, &node_index, error);
        if (status != CCX_OK) {
            return status;
        }
        if (write_text(file, "%12" PRId64 "%14.6E%14.6E%14.6E\n",
                       model->nodes[node_index].id,
                       values[(size_t)node_index * 6],
                       values[(size_t)node_index * 6 + 1],
                       values[(size_t)node_index * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .dat 节点结果块失败");
    return error->code;
}

/*
 * 写出动态分析的 DAT 文件，按节点打印频率输出位移、转角和速度块，按单元打印
 * 频率输出各时刻由快照位移计算的积分点应变和应力块。
 * model：模型；spec：分析请求；result：动态结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_dynamic_file(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    ccx_int final_increment = result->dynamic_increment_count;
    int node_frequency = (int)spec->node_print_frequency;
    int el_frequency = (int)spec->el_print_frequency;
    int node_print = spec->node_print_u || spec->node_print_rot ||
                     spec->node_print_v ||
                     spec->node_print_rf;
    int el_print = spec->el_print_e || spec->el_print_s;

    if (spec->node_print_nt) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "动力分析结果不支持 NT 温度输出");
        return error->code;
    }
    if (spec->el_print_peeq || spec->el_print_cent) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "动力分析结果不支持 PEEQ 或 CENT 单元打印");
        return error->code;
    }
    if (!node_print && !el_print) {
        return CCX_OK;
    }
    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        ccx_int increment = result->dynamic_increments[snapshot];
        double time = result->dynamic_times[snapshot];
        size_t base = (size_t)snapshot * (size_t)model->node_count * 6;
        const double *u = &result->dynamic_displacements[base];
        const double *v = &result->dynamic_velocities[base];
        const double *r = &result->dynamic_reactions[base];
        int node_due = node_print &&
                       dynamic_output_due(increment, final_increment,
                                          node_frequency);
        int el_due = el_print &&
                     dynamic_output_due(increment, final_increment,
                                        el_frequency);
        int status;

        if (!node_due && !el_due) {
            continue;
        }
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "                                INCREMENT %" PRId64 "\n",
                       increment) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .dat 步长头失败");
            return error->code;
        }
        if (node_due && spec->node_print_u) {
            status = write_dat_dynamic_nodal_block(
                model, spec, u, time,
                "displacements (vx,vy,vz)",
                "        node            vx            vy            vz",
                file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (node_due && spec->node_print_rot) {
            status = write_dat_rotation_values(model, spec, u, 6, 3, time,
                                               file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (node_due && spec->node_print_v) {
            status = write_dat_dynamic_nodal_block(
                model, spec, v, time,
                "velocities (vx,vy,vz)",
                "        node            vx            vy            vz",
                file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (node_due && spec->node_print_rf) {
            status = write_dat_dynamic_nodal_block(
                model, spec, r, time,
                "forces (fx,fy,fz)",
                "        node            fx            fy            fz",
                file, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (el_due) {
            CcxStaticResult snapshot_result;

            ccx_static_result_init(&snapshot_result);
            status = ccx_analysis_evaluate_linear_results(
                model, spec, u, &snapshot_result, error);
            if (status != CCX_OK) {
                ccx_static_result_free(&snapshot_result);
                return status;
            }
            if (spec->el_print_e) {
                status = write_dat_strain(model, spec, &snapshot_result, time,
                                          file, error);
            }
            if (status == CCX_OK && spec->el_print_s) {
                status = write_dat_stress(model, spec, &snapshot_result, time,
                                          file, error);
            }
            ccx_static_result_free(&snapshot_result);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出动态分析的 STA 摘要文件，每个保存的输出时刻对应一行记录。
 * result：动态结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_sta_dynamic_file(const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    double previous_time = 0.0;

    if (write_text(file, "SUMMARY OF JOB INFORMATION\n"
                         "  STEP      INC     ATT  ITRS     TOT TIME"
                         "     STEP TIME      INC TIME\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
        return error->code;
    }
    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        double time = result->dynamic_times[snapshot];
        double increment_time = time - previous_time;

        if (write_text(file,
                       "     1%11" PRId64 "     1     1%14.6E%14.6E%14.6E\n",
                       result->dynamic_increments[snapshot], time, time,
                       increment_time) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入动态 .sta 文件失败");
            return error->code;
        }
        previous_time = time;
    }
    return CCX_OK;
}

/*
 * 写出 .cvg 收敛摘要表头；非线性静力按收敛增量记录迭代次数和相对残差。
 * result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_cvg_file(const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    ccx_int i;

    if (write_text(file, "SUMMARY OF C0NVERGENCE INFORMATION\n"
                         "  STEP   INC  ATT   ITER     CONT.   RESID."
                         "        CORR.      RESID.      CORR.\n"
                         "                              EL.    FORCE"
                         "         DISP       FLUX        TEMP.\n"
                         "                              (#)     (%%)"
                         "           (%%)        (%%)        (%%)"
                         "         (%%) \n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .cvg 文件失败");
        return error->code;
    }
    if (result == NULL) {
        return CCX_OK;
    }
    for (i = 0; i < result->history_count; ++i) {
        if (write_text(file,
                       "     1%6" PRId64 "%6d%8" PRId64
                       "%14.6E%14.6E%14.6E%14.6E%14.6E\n",
                       result->history_increments[i], 1,
                       result->history_iterations[i], 0.0,
                       100.0 * result->history_residuals[i], 0.0, 0.0,
                       0.0) == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入 .cvg 文件失败");
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 生成阶段1全部结果文件：.dat、.frd、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：静力结果；output_base：不含扩展名的输出路径；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_results(const CcxModel *model, const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result,
                             const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (result->is_dynamic) {
        status = write_dat_dynamic_file(model, spec, result, file, error);
    } else {
        status = write_dat_file(model, spec, result, file, error);
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (result->is_dynamic) {
        status = write_frd_dynamic_file(model, spec, result, file, error);
    } else {
        status = write_frd_file(model, spec, result, file, error);
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (result->is_dynamic) {
        status = write_sta_dynamic_file(result, file, error);
    } else {
        status = write_sta_file(spec, result, file, error);
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_cvg_file(result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}

/*
 * 写出模态特征值或屈曲因子表到 .dat 文件。
 * model：模型；spec：分析请求；result：特征值结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_dat_eigen_file(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxEigenResult *result, FILE *file,
                                CcxError *error)
{
    ccx_int mode;

    (void)model;
    (void)spec;
    if (result->is_buckling) {
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "     B U C K L I N G   F A C T O R   O U T P U T\n\n"
                       " MODE NO       BUCKLING\n"
                       "                FACTOR\n\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file, "%7" PRId64 "   %12.7E\n",
                           mode + 1, result->eigenvalues[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入屈曲因子失败");
                return error->code;
            }
        }
    } else {
        if (write_text(file,
                       "\n                        S T E P       1\n\n\n"
                       "     E I G E N V A L U E   O U T P U T\n\n"
                       " MODE NO    EIGENVALUE                       FREQUENCY\n"
                       "                                     REAL PART"
                       "            IMAGINARY PART\n"
                       "                           (RAD/TIME)      "
                       "(CYCLES/TIME     (RAD/TIME)\n\n") == EOF) {
            ccx_error_set(error, CCX_ERR_IO, 0, "写入模态输出表头失败");
            return error->code;
        }
        for (mode = 0; mode < result->mode_count; ++mode) {
            if (write_text(file,
                           "%7" PRId64 "   %12.7E   %12.7E   %12.7E"
                           "   0.0000000E+00\n",
                           mode + 1, result->eigenvalues[mode],
                           result->omegas[mode],
                           result->frequencies[mode]) == EOF) {
                ccx_error_set(error, CCX_ERR_IO, 0, "写入模态特征值失败");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 写出一个模态振型的 FRD 节点位移块。
 * model：模型；result：特征值结果；mode：模态索引；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_mode_displacement(const CcxModel *model,
                                       const CcxEigenResult *result,
                                       ccx_int mode, FILE *file,
                                       CcxError *error)
{
    size_t i;
    size_t global_dof_count = (size_t)model->node_count * 6;
    const double *mode_shape =
        &result->mode_shapes[(size_t)mode * global_dof_count];

    if (write_text(file, " -4  DISP        4    1\n"
                         " -5  D1          1    2    1    0\n"
                         " -5  D2          1    2    2    0\n"
                         " -5  D3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, mode_shape[i * 6],
                       mode_shape[i * 6 + 1], mode_shape[i * 6 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入模态振型失败");
    return error->code;
}

/*
 * 生成模态或屈曲结果文件：.dat 因子表、.frd 网格与可选振型、.sta 和 .cvg。
 * model：模型；spec：分析请求；result：特征值结果；output_base：不含扩展名的输出路径；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_output_write_eigen_results(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxEigenResult *result,
                                   const char *output_base, CcxError *error)
{
    FILE *file = NULL;
    int status;
    ccx_int mode;

    status = open_output_file(output_base, ".dat", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_dat_eigen_file(model, spec, result, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "dat", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".frd", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_mesh(model, file, error);
    if (status == CCX_OK && spec->node_file_u) {
        for (mode = 0; mode < result->mode_count && status == CCX_OK; ++mode) {
            status = write_frd_step_header(model, spec, file, error);
            if (status == CCX_OK) {
                status = write_frd_mode_displacement(model, result, mode,
                                                     file, error);
            }
        }
    }
    if (status == CCX_OK &&
        write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        status = error->code;
    }
    if (status == CCX_OK) {
        status = close_output_file(file, "frd", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".sta", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_sta_file(spec, NULL, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "sta", error);
    } else {
        fclose(file);
    }
    if (status != CCX_OK) {
        return status;
    }

    status = open_output_file(output_base, ".cvg", &file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_cvg_file(NULL, file, error);
    if (status == CCX_OK) {
        status = close_output_file(file, "cvg", error);
    } else {
        fclose(file);
    }
    return status;
}
