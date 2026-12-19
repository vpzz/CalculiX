/*
 * 结果输出：output_frd 源文件。
 */

#include "output_internal.h"
#include "contact.h"
#include "element.h"
#include <math.h>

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
    case CCX_ELEMENT_T2D2:
    case CCX_ELEMENT_B31:
    case CCX_ELEMENT_B31R:
        return 11;
    case CCX_ELEMENT_B32:
    case CCX_ELEMENT_B32R:
    case CCX_ELEMENT_T3D3:
        return 12;
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
    case CCX_ELEMENT_CAX3:
    case CCX_ELEMENT_S3:
    case CCX_ELEMENT_M3D3:
        return 8;
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CAX4:
    case CCX_ELEMENT_CAX4R:
    case CCX_ELEMENT_S4:
    case CCX_ELEMENT_S4R:
    case CCX_ELEMENT_M3D4:
        return 7;
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CAX6:
    case CCX_ELEMENT_S6:
        return 10;
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CPS8R:
    case CCX_ELEMENT_CPE8R:
    case CCX_ELEMENT_CAX8:
    case CCX_ELEMENT_CAX8R:
    case CCX_ELEMENT_S8:
    case CCX_ELEMENT_S8R:
    case CCX_ELEMENT_M3D8:
        return 9;
    case CCX_ELEMENT_C3D4:
        return 3;
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D8I:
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
    case CCX_ELEMENT_GAPUNI:
        return 11;
    case CCX_ELEMENT_MASS:
        return 0;
    default:
        return 0;
    }
}

/*
 * 写出 FRD 网格节点块、单元块和材料表头。
 * model：模型；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_frd_mesh(const CcxModel *model, FILE *file, CcxError *error)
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
    if (write_text(file, "    2C%30zu%38d\n",
                   (size_t)ccx_model_output_node_count(model), 1) == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].internal) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, model->nodes[i].xyz[0],
                       model->nodes[i].xyz[1], model->nodes[i].xyz[2]) == EOF) {
            goto failure;
        }
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (!model->elements[i].removed &&
            frd_element_type(model->elements[i].type) != 0) {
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
        if (frd_type == 0 || element->removed) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%5d%5d%5d\n",
                       element->id, frd_type, 0, 1) == EOF) {
            goto failure;
        }
        for (j = 0; j < (size_t)(element->type == CCX_ELEMENT_C3D8I
                                     ? 8
                                     : element->node_count);
             j += 10) {
            size_t k;
            size_t limit = j + 10;
            size_t node_count = (size_t)(element->type == CCX_ELEMENT_C3D8I
                                             ? 8
                                             : element->node_count);
            if (write_text(file, " -2") == EOF) {
                goto failure;
            }
            if (limit > node_count) {
                limit = node_count;
            }
            for (k = j; k < limit; ++k) {
                size_t node_position = k;
                /*
                 * 旧程序 FRD 对 20 节点砖单元按
                 * 0..11,16..19,12..15 输出连接关系（见旧 frd.c 的
                 * 20 节点分支），这里保持相同顺序。
                 */
                static const size_t c3d20_order[20] = {
                    0, 1, 2, 3, 4, 5, 6, 7, 8, 9,
                    10, 11, 16, 17, 18, 19, 12, 13, 14, 15
                };

                if (element->type == CCX_ELEMENT_T3D3) {
                    static const size_t truss3_order[3] = {0, 2, 1};

                    node_position = truss3_order[k];
                }
                if (frd_type == 4) {
                    node_position = c3d20_order[k];
                }
                if (write_text(file, "%10" PRId64,
                               model->nodes[element->node_index[
                                   node_position]].id) == EOF) {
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
int write_frd_step_header(const CcxModel *model,
                                 const CcxAnalysisSpec *spec, FILE *file,
                                 CcxError *error)
{
    int step_number =
        (spec->output_step_number > 0) ? spec->output_step_number : 1;

    if (write_text(file, "    1PSTEP%26d           1%12d          \n",
                   step_number, step_number) == EOF ||
        write_text(file, "  100CL  %3d %11.9f%12zu                     0"
                         "    %d           1\n",
                   100 + step_number,
                   spec->step_time,
                   (size_t)ccx_model_output_node_count(model),
                   step_number) == EOF) {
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
                                  const CcxStaticResult *result,
                                  const CcxFrdNodeSelection *selection,
                                  FILE *file, CcxError *error)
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
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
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
                                     size_t offset,
                                     const CcxFrdNodeSelection *selection,
                                     FILE *file, CcxError *error)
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
        if (model->nodes[i].internal) {
            continue;
        }
        if (selection != NULL && selection->mask != NULL &&
            !selection->mask[i]) {
            continue;
        }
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
                              const CcxStaticResult *result,
                              const CcxFrdNodeSelection *selection,
                              FILE *file, CcxError *error)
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
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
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
                            const CcxFrdNodeSelection *selection, FILE *file,
                            CcxError *error)
{
    size_t i;
    const double *stress;
    const double *stress_values;

    if (result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "写入 FRD 应力结果时结果数组为空");
        return error->code;
    }
    stress_values = (result->nodal_section_forces != NULL)
                        ? result->nodal_section_forces
                        : result->nodal_stress;
    if (stress_values == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "写入 FRD 应力结果时节点结果数组为空");
        return error->code;
    }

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
        stress = &stress_values[i * 6];
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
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
 * 写出 FRD 节点平均等效塑性应变标量块，result 为 NULL 或未提供节点数组时
 * 按零输出。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_pe(const CcxModel *model, const CcxStaticResult *result,
                        const CcxFrdNodeSelection *selection, FILE *file,
                        CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  PE          1    1\n"
                         " -5  PE          1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        double value = 0.0;
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
        if (result != NULL &&
            result->nodal_equivalent_plastic_strain != NULL) {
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
 * 写出静力 FRD 节点状态变量 SDV 块（20 分量）。
 * model：模型；result：静力结果（需含 nodal_state_variables 20 分量节点值）；
 * selection：可选的节点选择掩码，传 NULL 表示全部节点；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少结果数组或写入失败返回相应错误码。
 * 分量顺序与旧程序一致：SDV1 等效塑性应变，SDV2..7 塑性应变张量六分量，
 * SDV8 各向同性硬化变量（等于等效塑性应变），SDV9..14 随动硬化应变变量
 * （等于塑性应变张量六分量），SDV15..20 背应力张量六分量的相反数。
 */
static int write_frd_sdv(const CcxModel *model, const CcxStaticResult *result,
                         const CcxFrdNodeSelection *selection, FILE *file,
                         CcxError *error)
{
    size_t i;
    int component;
    int chunk;

    if (result == NULL || result->nodal_state_variables == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "静力 SDV 输出缺少节点状态变量结果（仅支持材料非线性静力）");
        return error->code;
    }
    if (write_text(file, " -4  SDV        20    1\n") == EOF) {
        goto failure;
    }
    for (component = 0; component < 20; ++component) {
        if (write_text(file, " -5  SDV%-9d1    1    0    0\n",
                       component + 1) == EOF) {
            goto failure;
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        const double *values;

        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
        values = &result->nodal_state_variables[i * 20];
        if (write_text(file, " -1%10" PRId64, model->nodes[i].id) == EOF) {
            goto failure;
        }
        for (component = 0; component < 6; ++component) {
            if (write_text(file, "%12.5E", values[component]) == EOF) {
                goto failure;
            }
        }
        if (write_text(file, "\n") == EOF) {
            goto failure;
        }
        for (chunk = 6; chunk < 20; chunk += 6) {
            int end = chunk + 6;

            if (end > 20) {
                end = 20;
            }
            if (write_text(file, " -2          ") == EOF) {
                goto failure;
            }
            for (component = chunk; component < end; ++component) {
                if (write_text(file, "%12.5E", values[component]) == EOF) {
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
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 状态变量结果失败");
    return error->code;
}

/*
 * 写出静力 FRD 节点平均机械能量密度标量块，格式与旧程序 ENER 块一致。
 * model：模型；result：静力结果（需含 nodal_energy_density）；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少结果数组或写入失败返回相应错误码。
 */
static int write_frd_static_energy(const CcxModel *model,
                                   const CcxStaticResult *result,
                                   FILE *file, CcxError *error)
{
    size_t i;

    if (result == NULL || result->nodal_energy_density == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少节点能量密度结果，无法写出 ENER 块");
        return error->code;
    }
    if (write_text(file, " -4  ENER        1    1\n"
                         " -5  ENER        1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].internal) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E\n",
                       model->nodes[i].id,
                       result->nodal_energy_density[i]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入静力 FRD 能量块失败");
    return error->code;
}

/*
 * 写出 FRD 节点温度标量块，块头使用官方 NDTEMP 命名。
 * model：模型；spec：分析请求；initial_only：为 1 时仅取模型节点初始温度，
 * 为 0 时取初始温度加 *TEMPERATURE 覆盖值；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_ndtemperature(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   int initial_only,
                                   const CcxFrdNodeSelection *selection,
                                   FILE *file, CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  NDTEMP      1    1\n"
                         " -5  NDTEMP      1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].internal) {
            continue;
        }
        if (selection != NULL && selection->mask != NULL &&
            !selection->mask[i]) {
            continue;
        }
        double value = initial_only
                           ? model->nodes[i].initial_temperature
                           : output_node_total_temperature(model, spec,
                                                           (ccx_int)i);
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
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 节点温度结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点总应变结果块，分量顺序转换为 EXX、EYY、EZZ、EXY、EYZ、EZX。
 * 内部节点应变以工程剪应变存储，旧程序 FRD 输出按张量剪应变（剪切分量
 * 除以 2，见旧 calctotstrain.f 的 eloc(4..6)=elineng(4..6)/2），此处转换。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_strain(const CcxModel *model, const CcxStaticResult *result,
                            const CcxFrdNodeSelection *selection, FILE *file,
                            CcxError *error)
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
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, strain[0], strain[1], strain[2],
                       0.5 * strain[3], 0.5 * strain[5],
                       0.5 * strain[4]) == EOF) {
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
 * 写出 FRD 节点机械应变结果块，分量顺序为 MEXX、MEYY、MEZZ、MEXY、MEYZ、
 * MEZX；机械应变为总应变扣除热应变后的结果，取自 results 的节点机械应变；
 * 与总应变相同，内部工程剪应变按旧程序 FRD 约定转换为张量剪应变（除以 2）。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少结果数组或写入失败返回相应错误码。
 */
static int write_frd_mechanical_strain(const CcxModel *model,
                                       const CcxStaticResult *result,
                                       FILE *file, CcxError *error)
{
    size_t i;
    const double *strain;

    if (result == NULL || result->nodal_mechanical_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少节点机械应变结果，无法写出 MESTRAIN 块");
        return error->code;
    }
    if (write_text(file, " -4  MESTRAIN    6    1\n"
                         " -5  MEXX        1    4    1    1\n"
                         " -5  MEYY        1    4    2    2\n"
                         " -5  MEZZ        1    4    3    3\n"
                         " -5  MEXY        1    4    1    2\n"
                         " -5  MEYZ        1    4    2    3\n"
                         " -5  MEZX        1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        strain = &result->nodal_mechanical_strain[i * 6];
        if (model->nodes[i].internal) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, strain[0], strain[1], strain[2],
                       0.5 * strain[3], 0.5 * strain[5],
                       0.5 * strain[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 机械应变结果失败");
    return error->code;
}

/*
 * 写出 FRD 节点热应变结果块，分量顺序为 THXX、THYY、THZZ、THXY、THYZ、
 * THZX；节点热应变按总应变减机械应变计算，剪应变分量同样转换为旧程序
 * FRD 张量剪应变约定（除以 2）。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，缺少结果数组或写入失败返回相应错误码。
 */
static int write_frd_thermal_strain(const CcxModel *model,
                                    const CcxStaticResult *result,
                                    FILE *file, CcxError *error)
{
    size_t i;
    const double *total;
    const double *mechanical;
    double thermal[6];

    if (result == NULL || result->nodal_strain == NULL ||
        result->nodal_mechanical_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "缺少节点总应变或机械应变结果，无法写出 THSTRAIN 块");
        return error->code;
    }
    if (write_text(file, " -4  THSTRAIN    6    1\n"
                         " -5  THXX        1    4    1    1\n"
                         " -5  THYY        1    4    2    2\n"
                         " -5  THZZ        1    4    3    3\n"
                         " -5  THXY        1    4    1    2\n"
                         " -5  THYZ        1    4    2    3\n"
                         " -5  THZX        1    4    3    1\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        int c;
        if (model->nodes[i].internal) {
            continue;
        }
        total = &result->nodal_strain[i * 6];
        mechanical = &result->nodal_mechanical_strain[i * 6];
        for (c = 0; c < 6; ++c) {
            thermal[c] = total[c] - mechanical[c];
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, thermal[0], thermal[1], thermal[2],
                       0.5 * thermal[3], 0.5 * thermal[5],
                       0.5 * thermal[4]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 热应变结果失败");
    return error->code;
}

static int frd_contact_any_s2s(const CcxStaticResult *result);
static int frd_write_contact_s2s(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 const CcxStaticResult *result,
                                 ccx_int set_index, FILE *file,
                                 CcxError *error);
static int frd_write_contact_cels_s2s(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const CcxStaticResult *result,
                                      ccx_int set_index, FILE *file,
                                      CcxError *error);

/*
 * 写出 FRD 接触结果块，按从节点输出 COPEN、CSLIP1、CSLIP2、CPRESS、
 * CSHEAR1 和 CSHEAR2 六个分量。COPEN 为当前法向间隙，CSLIP1/CSLIP2 为
 * 相对接触位移在主面投影局部切向基下的分量，CPRESS 为接触压力，
 * CSHEAR1/CSHEAR2 为切向接触应力的局部切向分量。未激活或分离的从节点
 * 仍写出记录，压力与局部切向应力为零；TIED 接触对不产生状态记录。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败或节点过滤集合无效返回相应错误码。
 */
static int write_frd_contact(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result, FILE *file,
                             CcxError *error)
{
    ccx_int set_index = CCX_INDEX_NONE;
    ccx_int i;

    if (spec->contact_file_frequency == 0.0 ||
        (!spec->contact_file_cdisp && !spec->contact_file_cstress)) {
        return CCX_OK;
    }
    if (spec->contact_file_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->contact_file_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触文件输出的节点过滤集合不存在");
            return error->code;
        }
    }
    if (frd_contact_any_s2s(result)) {
        return frd_write_contact_s2s(model, spec, result, set_index, file,
                                     error);
    }
    if (write_text(file, " -4  CONTACT     6    1\n"
                         " -5  COPEN       1    1    0    0\n"
                         " -5  CSLIP1      1    1    0    0\n"
                         " -5  CSLIP2      1    1    0    0\n"
                         " -5  CPRESS      1    1    0    0\n"
                         " -5  CSHEAR1     1    1    0    0\n"
                         " -5  CSHEAR2     1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];
        ccx_int node_id;
        int include = 1;

        if (status->slave_node_index < 0 ||
            status->slave_node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触状态的从节点索引越界");
            return error->code;
        }
        node_id = model->nodes[status->slave_node_index].id;
        if (set_index != CCX_INDEX_NONE) {
            size_t k;
            include = 0;
            for (k = 0; k < (size_t)model->node_sets[set_index].count; ++k) {
                if (model->node_sets[set_index].ids[k] == node_id) {
                    include = 1;
                    break;
                }
            }
        }
        if (!include) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       node_id, status->gap, status->local_relative[0],
                       status->local_relative[1], status->pressure,
                       status->local_traction[0],
                       status->local_traction[1]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触结果失败");
    return error->code;
}

/*
 * 判断单个节点号是否通过 *CONTACT FILE 的 NSET 节点过滤。
 * model：模型；set_index：节点集索引，CCX_INDEX_NONE 表示不过滤；
 * node_id：节点号。
 * 返回值：无需过滤或节点号属于集合返回 1，否则返回 0。
 */
static int frd_contact_node_selected(const CcxModel *model,
                                     ccx_int set_index, ccx_int node_id)
{
    size_t k;

    if (set_index == CCX_INDEX_NONE) {
        return 1;
    }
    for (k = 0; k < (size_t)model->node_sets[set_index].count; ++k) {
        if (model->node_sets[set_index].ids[k] == node_id) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断接触结果中是否包含面面接触积分片记录。
 * result：静力结果。返回值：存在 surface_to_surface 状态返回 1，否则 0。
 */
static int frd_contact_any_s2s(const CcxStaticResult *result)
{
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        if (result->contact_statuses[i].surface_to_surface) {
            return 1;
        }
    }
    return 0;
}

/*
 * 按旧程序面面接触输出约定由主面法向构造局部切向基：
 * 优先取整体 x 轴在切平面上的投影，法向几乎沿 x 轴时改用整体 z 轴投影；
 * t2 = normal × t1。
 * normal：单位主面法向；t1、t2：输出单位正交切向向量。
 */
static void frd_reference_contact_basis(const double normal[3],
                                        double t1[3], double t2[3])
{
    double length;
    int a;

    if (1.0 - fabs(normal[0]) < 1.5231e-6) {
        t1[0] = -normal[2] * normal[0];
        t1[1] = -normal[2] * normal[1];
        t1[2] = 1.0 - normal[2] * normal[2];
    } else {
        t1[0] = 1.0 - normal[0] * normal[0];
        t1[1] = -normal[0] * normal[1];
        t1[2] = -normal[0] * normal[2];
    }
    length = sqrt(t1[0] * t1[0] + t1[1] * t1[1] + t1[2] * t1[2]);
    if (!(length > 1.0e-20)) {
        t1[0] = 0.0;
        t1[1] = 1.0;
        t1[2] = 0.0;
        length = 1.0;
    }
    for (a = 0; a < 3; ++a) {
        t1[a] /= length;
    }
    t2[0] = normal[1] * t1[2] - normal[2] * t1[1];
    t2[1] = normal[2] * t1[0] - normal[0] * t1[2];
    t2[2] = normal[0] * t1[1] - normal[1] * t1[0];
}

/*
 * 把面面接触积分片状态转换为旧程序输出六个分量：
 * COPEN、CSLIP1、CSLIP2、CPRESS、CSHEAR1、CSHEAR2。局部滑移与切向应力
 * 投影到旧程序切向基，切向应力取旧程序从面受力相反号；未激活积分片
 * 全部分量输出零。
 * status：面面积分片接触状态；fields：输出六个分量。
 */
static void frd_s2s_reference_fields(const CcxContactStatus *status,
                                     double fields[6])
{
    double t1[3];
    double t2[3];
    double relative[3] = {0.0, 0.0, 0.0};
    double traction[3] = {0.0, 0.0, 0.0};
    int a;

    if (!status->active) {
        memset(fields, 0, 6 * sizeof(*fields));
        return;
    }
    fields[0] = status->gap;
    fields[3] = status->pressure;
    for (a = 0; a < 3; ++a) {
        relative[a] = status->local_relative[0] * status->tangent1[a] +
                      status->local_relative[1] * status->tangent2[a];
        traction[a] = status->local_traction[0] * status->tangent1[a] +
                      status->local_traction[1] * status->tangent2[a];
    }
    frd_reference_contact_basis(status->normal, t1, t2);
    fields[1] = relative[0] * t1[0] + relative[1] * t1[1] +
                relative[2] * t1[2];
    fields[2] = relative[0] * t2[0] + relative[1] * t2[1] +
                relative[2] * t2[2];
    fields[4] = -(traction[0] * t1[0] + traction[1] * t1[1] +
                  traction[2] * t1[2]);
    fields[5] = -(traction[0] * t2[0] + traction[1] * t2[1] +
                  traction[2] * t2[2]);
}

/*
 * 用带部分主元的高斯消元求解小规模线性方程组 A*X=B。
 * n：节点数（1..8）；aa：n*n 行主序系数矩阵；bb：n*6 行主序右端项；
 * x：输出 n*6 解矩阵。返回值：非奇异返回 1，奇异返回 0。
 */
static int frd_small_linear_solve(int n, const double *aa,
                                  const double *bb, double *x)
{
    double a[CCX_CONTACT_MAX_FACE_NODES][CCX_CONTACT_MAX_FACE_NODES];
    double b[CCX_CONTACT_MAX_FACE_NODES][6];
    int i;
    int j;
    int k;
    int c;

    if (n <= 0 || n > CCX_CONTACT_MAX_FACE_NODES) {
        return 0;
    }
    for (i = 0; i < n; ++i) {
        for (j = 0; j < n; ++j) {
            a[i][j] = aa[i * n + j];
        }
        for (c = 0; c < 6; ++c) {
            b[i][c] = bb[i * 6 + c];
        }
    }
    for (k = 0; k < n; ++k) {
        int pivot = k;
        double maximum = fabs(a[k][k]);

        for (i = k + 1; i < n; ++i) {
            if (fabs(a[i][k]) > maximum) {
                maximum = fabs(a[i][k]);
                pivot = i;
            }
        }
        if (!(maximum > 1.0e-14)) {
            return 0;
        }
        if (pivot != k) {
            for (j = 0; j < n; ++j) {
                double temporary = a[k][j];

                a[k][j] = a[pivot][j];
                a[pivot][j] = temporary;
            }
            for (c = 0; c < 6; ++c) {
                double temporary = b[k][c];

                b[k][c] = b[pivot][c];
                b[pivot][c] = temporary;
            }
        }
        for (i = k + 1; i < n; ++i) {
            double factor = a[i][k] / a[k][k];

            if (factor == 0.0) {
                continue;
            }
            for (j = k; j < n; ++j) {
                a[i][j] -= factor * a[k][j];
            }
            for (c = 0; c < 6; ++c) {
                b[i][c] -= factor * b[k][c];
            }
        }
    }
    for (i = n - 1; i >= 0; --i) {
        for (c = 0; c < 6; ++c) {
            double value = b[i][c];

            for (j = i + 1; j < n; ++j) {
                value -= a[i][j] * x[j * 6 + c];
            }
            x[i * 6 + c] = value / a[i][i];
        }
    }
    return 1;
}

/*
 * 写出包含面面接触积分片记录的 FRD CONTACT 块。
 * model：模型；spec：分析请求；result：静力结果；set_index：NSET 对象索引，
 * CCX_INDEX_NONE 表示不过滤；file：输出文件；error：错误对象。
 * 面面接触积分片值按从面形函数正权重归一化分配到从面节点并与节点面状态
 * 合并，再按节点输出 COPEN/CSLIP1/CSLIP2/CPRESS/CSHEAR1/CSHEAR2。
 * 返回值：成功返回 CCX_OK，写入失败或索引无效返回相应错误码。
 */
static int frd_write_contact_s2s(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 const CcxStaticResult *result,
                                 ccx_int set_index, FILE *file,
                                 CcxError *error)
{
    double *acc = NULL;
    unsigned char *used = NULL;
    unsigned char *grouped = NULL;
    ccx_int i;

    (void)spec;
    if (model->node_count > 0) {
        acc = (double *)calloc((size_t)model->node_count * 7,
                               sizeof(*acc));
        used = (unsigned char *)calloc((size_t)model->node_count,
                                       sizeof(*used));
        if (acc == NULL || used == NULL) {
            free(acc);
            free(used);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 FRD 面面接触节点结果缓冲区失败");
            return error->code;
        }
    }
    if (result->contact_status_count > 0) {
        grouped = (unsigned char *)calloc(
            (size_t)result->contact_status_count, sizeof(*grouped));
        if (grouped == NULL) {
            free(acc);
            free(used);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配面面接触分组数组失败");
            return error->code;
        }
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];

        if (!status->surface_to_surface) {
            ccx_int ni = status->slave_node_index;
            double *row;

            if (ni < 0 || ni >= model->node_count) {
                free(acc);
                free(used);
                free(grouped);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触状态的从节点索引越界");
                return error->code;
            }
            row = &acc[(size_t)ni * 7];
            used[ni] = 1;
            row[0] += 1.0;
            row[1] += status->gap;
            row[2] += status->local_relative[0];
            row[3] += status->local_relative[1];
            row[4] += status->pressure;
            row[5] += status->local_traction[0];
            row[6] += status->local_traction[1];
            continue;
        }
        {
            double aa[CCX_CONTACT_MAX_FACE_NODES *
                      CCX_CONTACT_MAX_FACE_NODES];
            double bb[CCX_CONTACT_MAX_FACE_NODES * 6];
            double solution[CCX_CONTACT_MAX_FACE_NODES * 6];
            double lower[6];
            double upper[6];
            int count;
            int k;
            int c;
            ccx_int j;
            int first = 1;

            if (grouped[i]) {
                continue;
            }
            count = status->slave_face_node_count;
            if (count <= 0 || count > CCX_CONTACT_MAX_FACE_NODES) {
                free(acc);
                free(used);
                free(grouped);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "面面接触状态的从面节点数量无效");
                return error->code;
            }
            memset(aa, 0, sizeof(aa));
            memset(bb, 0, sizeof(bb));
            memset(lower, 0, sizeof(lower));
            memset(upper, 0, sizeof(upper));
            for (j = i; j < result->contact_status_count; ++j) {
                const CcxContactStatus *member =
                    &result->contact_statuses[j];
                double fields[6];

                if (grouped[j] || !member->surface_to_surface ||
                    member->slave_element_index !=
                        status->slave_element_index ||
                    member->slave_face != status->slave_face) {
                    continue;
                }
                if (member->slave_face_node_count != count) {
                    free(acc);
                    free(used);
                    free(grouped);
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "同一从面接触积分片节点数量不一致");
                    return error->code;
                }
                grouped[j] = 1;
                frd_s2s_reference_fields(member, fields);
                if (first) {
                    for (c = 0; c < 6; ++c) {
                        lower[c] = fields[c];
                        upper[c] = fields[c];
                    }
                    first = 0;
                } else {
                    for (c = 0; c < 6; ++c) {
                        if (fields[c] < lower[c]) {
                            lower[c] = fields[c];
                        }
                        if (fields[c] > upper[c]) {
                            upper[c] = fields[c];
                        }
                    }
                }
                for (k = 0; k < count; ++k) {
                    int l;
                    double weight = member->slave_face_weights[k];

                    for (l = 0; l < count; ++l) {
                        aa[k * count + l] +=
                            weight * member->slave_face_weights[l];
                    }
                    for (c = 0; c < 6; ++c) {
                        bb[k * 6 + c] += weight * fields[c];
                    }
                }
            }
            if (!frd_small_linear_solve(count, aa, bb, solution)) {
                double average[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                int members = 0;

                for (j = i; j < result->contact_status_count; ++j) {
                    const CcxContactStatus *member =
                        &result->contact_statuses[j];
                    double fields[6];

                    if (!member->surface_to_surface ||
                        member->slave_element_index !=
                            status->slave_element_index ||
                        member->slave_face != status->slave_face) {
                        continue;
                    }
                    frd_s2s_reference_fields(member, fields);
                    for (c = 0; c < 6; ++c) {
                        average[c] += fields[c];
                    }
                    ++members;
                }
                for (k = 0; k < count; ++k) {
                    for (c = 0; c < 6; ++c) {
                        solution[k * 6 + c] =
                            members > 0 ? average[c] / members : 0.0;
                    }
                }
            }
            for (k = 0; k < count; ++k) {
                ccx_int ni = status->slave_face_nodes[k];
                double *row;

                if (ni < 0 || ni >= model->node_count) {
                    free(acc);
                    free(used);
                    free(grouped);
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "面面接触状态的从面节点索引越界");
                    return error->code;
                }
                row = &acc[(size_t)ni * 7];
                used[ni] = 1;
                row[0] += 1.0;
                for (c = 0; c < 6; ++c) {
                    double value = solution[k * 6 + c];

                    if (value < lower[c]) {
                        value = lower[c];
                    }
                    if (value > upper[c]) {
                        value = upper[c];
                    }
                    row[1 + c] += value;
                }
            }
        }
    }
    if (write_text(file, " -4  CONTACT     6    1\n"
                         " -5  COPEN       1    1    0    0\n"
                         " -5  CSLIP1      1    1    0    0\n"
                         " -5  CSLIP2      1    1    0    0\n"
                         " -5  CPRESS      1    1    0    0\n"
                         " -5  CSHEAR1     1    1    0    0\n"
                         " -5  CSHEAR2     1    1    0    0\n") == EOF) {
        free(acc);
        free(used);
        free(grouped);
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触结果失败");
        return error->code;
    }
    for (i = 0; i < model->node_count; ++i) {
        const double *row;
        double scale;

        if (!used[i] ||
            !frd_contact_node_selected(model, set_index,
                                       model->nodes[i].id)) {
            continue;
        }
        row = &acc[(size_t)i * 7];
        scale = row[0] > 0.0 ? 1.0 / row[0] : 0.0;
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                             "%12.5E%12.5E\n",
                       model->nodes[i].id, row[1] * scale,
                       row[2] * scale, row[3] * scale,
                       row[4] * scale, row[5] * scale,
                       row[6] * scale) == EOF) {
            free(acc);
            free(used);
            free(grouped);
            ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触结果失败");
            return error->code;
        }
    }
    free(acc);
    free(used);
    free(grouped);
    if (write_text(file, " -3\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触结果失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出包含面面接触积分片记录的 FRD CELS 块。
 * model：模型；spec：分析请求；result：静力结果；set_index：NSET 对象索引，
 * CCX_INDEX_NONE 表示不过滤；file：输出文件；error：错误对象。
 * 面面接触积分片能量按从面形函数正权重归一化分配到从面节点并累加，
 * 节点面状态能量直接累加到从节点；最终按节点号顺序输出选中的从面节点。
 * 返回值：成功返回 CCX_OK，写入失败或索引无效返回相应错误码。
 */
static int frd_write_contact_cels_s2s(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const CcxStaticResult *result,
                                      ccx_int set_index, FILE *file,
                                      CcxError *error)
{
    double *energy = NULL;
    unsigned char *used = NULL;
    ccx_int i;

    (void)spec;
    if (model->node_count > 0) {
        energy = (double *)calloc((size_t)model->node_count,
                                  sizeof(*energy));
        used = (unsigned char *)calloc((size_t)model->node_count,
                                       sizeof(*used));
        if (energy == NULL || used == NULL) {
            free(energy);
            free(used);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 FRD 接触弹簧能量输出缓冲区失败");
            return error->code;
        }
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *status = &result->contact_statuses[i];

        if (!status->surface_to_surface) {
            ccx_int ni = status->slave_node_index;

            if (ni < 0 || ni >= model->node_count) {
                free(energy);
                free(used);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触状态的从节点索引越界");
                return error->code;
            }
            used[ni] = 1;
            energy[ni] += status->contact_energy;
            continue;
        }
        {
            double raw[8];
            double total = 0.0;
            int count = status->slave_face_node_count;
            int k;

            if (count <= 0 || count > CCX_CONTACT_MAX_FACE_NODES) {
                free(energy);
                free(used);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "面面接触状态的从面节点数量无效");
                return error->code;
            }
            for (k = 0; k < count; ++k) {
                raw[k] = status->slave_face_weights[k] > 0.0
                             ? status->slave_face_weights[k]
                             : 0.0;
                total += raw[k];
            }
            for (k = 0; k < count; ++k) {
                ccx_int ni = status->slave_face_nodes[k];
                double frac = total > 0.0 ? raw[k] / total
                                          : 1.0 / (double)count;

                if (ni < 0 || ni >= model->node_count) {
                    free(energy);
                    free(used);
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "面面接触状态的从面节点索引越界");
                    return error->code;
                }
                if (frac == 0.0) {
                    continue;
                }
                used[ni] = 1;
                energy[ni] += status->contact_energy * frac;
            }
        }
    }
    if (write_text(file, " -4  CELS        1    1\n"
                         " -5  CELS        1    1    0    0\n") == EOF) {
        free(energy);
        free(used);
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触弹簧能量结果失败");
        return error->code;
    }
    for (i = 0; i < model->node_count; ++i) {
        if (!used[i] ||
            !frd_contact_node_selected(model, set_index,
                                       model->nodes[i].id)) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E\n",
                       model->nodes[i].id, energy[i]) == EOF) {
            free(energy);
            free(used);
            ccx_error_set(error, CCX_ERR_IO, 0,
                          "写入 FRD 接触弹簧能量结果失败");
            return error->code;
        }
    }
    free(energy);
    free(used);
    if (write_text(file, " -3\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触弹簧能量结果失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 FRD 的 CELS 接触弹簧能量标量块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。仅当 contact_file_frequency 非零且请求 contact_file_cels
 * 时写出：块头 ` -4  CELS        1    1`、分量行
 * ` -5  CELS        1    1    0    0`，随后每节点一行（` -1` + 10 宽节点号
 * + `%12.5E`）。节点顺序按旧程序接触单元逆序约定：接触对按索引降序，
 * 同一接触对内从节点按节点号降序；节点值为该节点全部接触状态接触弹簧
 * 能量之和（同一节点多条状态求和），未激活节点能量为零；非从节点不
 * 输出行。NSET 过滤沿用接触文件节点集合规则，仅保留属于集合的从节点；
 * 最后写 ` -3` 块结束标记。
 * 返回值：成功返回 CCX_OK，节点集合或状态无效返回 CCX_ERR_MODEL，
 * 内存不足返回 CCX_ERR_MEMORY，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_contact_cels(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int set_index = CCX_INDEX_NONE;
    size_t status_count = (size_t)result->contact_status_count;
    ccx_int *node_ids = NULL;
    ccx_int *pair_nodes = NULL;
    double *energies = NULL;
    size_t *order = NULL;
    unsigned char *emitted = NULL;
    size_t unique_count = 0;
    size_t order_count = 0;
    size_t i;

    if (spec->contact_file_frequency == 0.0 || !spec->contact_file_cels) {
        return CCX_OK;
    }
    if (spec->contact_file_nset[0] != '\0') {
        set_index = ccx_model_find_node_set(model, spec->contact_file_nset);
        if (set_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触文件输出的节点过滤集合不存在");
            return error->code;
        }
    }
    if (frd_contact_any_s2s(result)) {
        return frd_write_contact_cels_s2s(model, spec, result, set_index,
                                          file, error);
    }
    if (status_count > 0) {
        node_ids = (ccx_int *)malloc(status_count * sizeof(*node_ids));
        pair_nodes = (ccx_int *)malloc(status_count * sizeof(*pair_nodes));
        energies = (double *)malloc(status_count * sizeof(*energies));
        order = (size_t *)malloc(status_count * sizeof(*order));
        emitted = (unsigned char *)calloc(status_count,
                                          sizeof(*emitted));
        if (node_ids == NULL || pair_nodes == NULL || energies == NULL ||
            order == NULL || emitted == NULL) {
            free(node_ids);
            free(pair_nodes);
            free(energies);
            free(order);
            free(emitted);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 FRD 接触弹簧能量输出缓冲区失败");
            return error->code;
        }
        for (i = 0; i < status_count; ++i) {
            const CcxContactStatus *status = &result->contact_statuses[i];
            ccx_int node_id;
            size_t k;

            if (status->slave_node_index < 0 ||
                status->slave_node_index >= model->node_count) {
                free(node_ids);
                free(pair_nodes);
                free(energies);
                free(order);
                free(emitted);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触状态的从节点索引越界");
                return error->code;
            }
            node_id = model->nodes[status->slave_node_index].id;
            if (!frd_contact_node_selected(model, set_index, node_id)) {
                continue;
            }
            for (k = 0; k < unique_count; ++k) {
                if (node_ids[k] == node_id) {
                    break;
                }
            }
            if (k < unique_count) {
                energies[k] += status->contact_energy;
            } else {
                node_ids[unique_count] = node_id;
                energies[unique_count] = status->contact_energy;
                ++unique_count;
            }
        }
        if (unique_count > 0) {
            ccx_int pair;
            ccx_int max_pair = -1;

            for (i = 0; i < status_count; ++i) {
                const CcxContactStatus *status =
                    &result->contact_statuses[i];
                ccx_int node_id =
                    model->nodes[status->slave_node_index].id;
                if (frd_contact_node_selected(model, set_index, node_id) &&
                    status->pair_index > max_pair) {
                    max_pair = status->pair_index;
                }
            }
            for (pair = max_pair; pair >= 0; --pair) {
                size_t pair_node_count = 0;
                size_t a;

                for (i = 0; i < status_count; ++i) {
                    const CcxContactStatus *status =
                        &result->contact_statuses[i];
                    ccx_int node_id =
                        model->nodes[status->slave_node_index].id;
                    size_t k;

                    if (status->pair_index != pair ||
                        !frd_contact_node_selected(model, set_index,
                                                   node_id)) {
                        continue;
                    }
                    for (k = 0; k < pair_node_count; ++k) {
                        if (pair_nodes[k] == node_id) {
                            break;
                        }
                    }
                    if (k == pair_node_count) {
                        pair_nodes[pair_node_count++] = node_id;
                    }
                }
                for (a = 1; a < pair_node_count; ++a) {
                    ccx_int value = pair_nodes[a];
                    size_t b = a;

                    while (b > 0 && pair_nodes[b - 1] < value) {
                        pair_nodes[b] = pair_nodes[b - 1];
                        --b;
                    }
                    pair_nodes[b] = value;
                }
                for (a = 0; a < pair_node_count; ++a) {
                    size_t k;

                    for (k = 0; k < unique_count; ++k) {
                        if (node_ids[k] == pair_nodes[a]) {
                            break;
                        }
                    }
                    if (k < unique_count && !emitted[k]) {
                        emitted[k] = 1;
                        order[order_count++] = k;
                    }
                }
            }
            for (i = 0; i < unique_count; ++i) {
                if (!emitted[i]) {
                    emitted[i] = 1;
                    order[order_count++] = i;
                }
            }
        }
    }
    if (write_text(file, " -4  CELS        1    1\n"
                         " -5  CELS        1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < order_count; ++i) {
        size_t index = order[i];
        if (write_text(file, " -1%10" PRId64 "%12.5E\n", node_ids[index],
                       energies[index]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    free(node_ids);
    free(pair_nodes);
    free(energies);
    free(order);
    free(emitted);
    return CCX_OK;

failure:
    free(node_ids);
    free(pair_nodes);
    free(energies);
    free(order);
    free(emitted);
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 接触弹簧能量结果失败");
    return error->code;
}

/*
 * 校验静态 FRD 输出请求所需结果数组。
 * model：模型；spec：分析请求；result：静力结果；error：错误对象。
 * 返回值：有效返回 CCX_OK，否则返回相应错误码。
 */
static int write_frd_static_checks(const CcxModel *model,
                                   const CcxAnalysisSpec *spec,
                                   const CcxStaticResult *result,
                                   CcxError *error)
{
    size_t element_index;

    if (spec->el_file_ener) {
        if (result == NULL || result->nodal_energy_density == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "静力 ENER 输出缺少节点能量密度结果");
            return error->code;
        }
        for (element_index = 0;
             element_index < (size_t)model->element_count;
             ++element_index) {
            const CcxElementTypeInfo *info = ccx_element_type_info(
                model->elements[element_index].type);

            if (model->elements[element_index].removed) {
                continue;
            }
            if (info == NULL ||
                !ccx_static_energy_category_supported(info->category)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "静力 ENER 输出无法获得单元能量：%" PRId64,
                              model->elements[element_index].id);
                return error->code;
            }
        }
    }
    if (spec->el_file_s && spec->el_file_section_forces &&
        (result == NULL || result->nodal_section_forces == NULL)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "SECTION FORCES 输出缺少梁截面力结果数组");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出静态结果的 FRD 步长头和全部结果块（不含网格与文件结束标记）。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_static_blocks(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, FILE *file,
                            CcxError *error)
{
    int status;
    int contact_file;
    CcxFrdNodeSelection selection;
    const CcxFrdNodeSelection *node_selection = NULL;

    memset(&selection, 0, sizeof(selection));
    if (spec->node_file_nset[0] != '\0') {
        status = ccx_frd_build_selection(model, spec->node_file_nset, NULL,
                                         &selection, error);
        if (status != CCX_OK) {
            return status;
        }
        node_selection = &selection;
    }
    contact_file = (spec->contact_file_frequency != 0.0 &&
                    (spec->contact_file_cdisp ||
                     spec->contact_file_cstress ||
                     spec->contact_file_cels)) ? 1 : 0;
    if (spec->node_file_u || spec->node_file_rot || spec->node_file_nt ||
        spec->node_file_rf || spec->el_file_s || spec->el_file_e ||
        spec->el_file_me || spec->el_file_the || spec->el_file_peeq ||
        spec->el_file_sdv || spec->el_file_ener || contact_file) {
        status = write_frd_step_header(model, spec, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->node_file_u) {
        status = write_frd_displacement(model, result, node_selection, file,
                                        error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->node_file_rot) {
        status = write_frd_rotation_values(model, result->rotations, 3, 0,
                                           node_selection, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->node_file_nt) {
        status = write_frd_ndtemperature(model, spec, 0, node_selection,
                                         file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_s) {
        status = write_frd_stress(model, result, NULL, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_e || spec->el_file_the) {
        status = write_frd_strain(model, result, NULL, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_me || spec->el_file_the) {
        status = write_frd_mechanical_strain(model, result, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_the) {
        status = write_frd_thermal_strain(model, result, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->node_file_rf) {
        status = write_frd_reaction(model, result, node_selection, file,
                                    error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_peeq) {
        status = write_frd_pe(model, result, NULL, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_sdv) {
        status = write_frd_sdv(model, result, NULL, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (spec->el_file_ener) {
        status = write_frd_static_energy(model, result, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    if (contact_file) {
        status = write_frd_contact(model, spec, result, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
        status = write_frd_contact_cels(model, spec, result, file, error);
        if (status != CCX_OK) {
            goto finished;
        }
    }
    status = CCX_OK;
finished:
    ccx_frd_selection_free(&selection);
    return status;
}

/*
 * 写出完整 FRD 文件：网格、步长记录以及请求的位移、转角、应力、总应变、
 * 机械/热应变、等效塑性应变、反力和接触块（含 CELS 标量块）。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_file(const CcxModel *model, const CcxAnalysisSpec *spec,
                          const CcxStaticResult *result, FILE *file,
                          CcxError *error)
{
    int status = write_frd_static_checks(model, spec, result, error);

    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_static_blocks(model, spec, result, file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出两步线性静力 FRD 文件：网格只写一次，随后分别按第一步和第二步的
 * 文件输出请求写出各自步长头与结果块，最后写入文件结束标记。
 * model：模型；first_spec、second_spec：两步分析请求副本（分别带步号与
 * 时间）；first_result、second_result：两步静力结果；file：输出文件；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_two_static_file(const CcxModel *model,
                              const CcxAnalysisSpec *first_spec,
                              const CcxStaticResult *first_result,
                              const CcxAnalysisSpec *second_spec,
                              const CcxStaticResult *second_result,
                              FILE *file, CcxError *error)
{
    int status;

    status = write_frd_static_checks(model, first_spec, first_result, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_static_checks(model, second_spec, second_result, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_static_blocks(model, first_spec, first_result, file,
                                     error);
    if (status != CCX_OK) {
        return status;
    }
    status = write_frd_static_blocks(model, second_spec, second_result, file,
                                     error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出几何非线性静力多分析步 FRD 文件：网格只写一次，随后按每一步的各
 * 收敛增量快照写出带累计时间的步长头与结果块。
 * models：各步输出模型数组；specs：各步分析请求副本数组；results：各步
 * 结果数组；time_offsets：各步起始累计时间数组；step_count：分析步数；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
static int write_frd_nlgeom_steps_file(
    const CcxModel *const *models, const CcxAnalysisSpec *const *specs,
    const CcxStaticResult *const *results, const double *time_offsets,
    int step_count, FILE *file, CcxError *error)
{
    int step_index;
    int status;

    status = write_frd_mesh(models[0], file, error);
    if (status != CCX_OK) {
        return status;
    }
    for (step_index = 0; step_index < step_count; ++step_index) {
        const CcxStaticResult *result = results[step_index];
        double offset = time_offsets[step_index];
        ccx_int count = result->nl_snapshot_count;
        ccx_int k;

        if (count <= 0 || result->nl_snapshots == NULL ||
            result->nl_snapshot_times == NULL) {
            CcxAnalysisSpec local = *specs[step_index];

            local.step_time = offset + local.step_time;
            status = write_frd_static_checks(models[step_index], &local,
                                             result, error);
            if (status == CCX_OK) {
                status = write_frd_static_blocks(models[step_index], &local,
                                                 result, file, error);
            }
            if (status != CCX_OK) {
                return status;
            }
            continue;
        }
        for (k = 0; k < count; ++k) {
            CcxAnalysisSpec local = *specs[step_index];

            local.step_time = offset + result->nl_snapshot_times[k];
            status = write_frd_static_checks(
                models[step_index], &local, &result->nl_snapshots[k], error);
            if (status == CCX_OK) {
                status = write_frd_static_blocks(
                    models[step_index], &local, &result->nl_snapshots[k],
                    file, error);
            }
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出两步几何非线性静力 FRD 文件。
 * first_model、second_model：各步输出模型；first_spec、second_spec：各步
 * 分析请求副本；first_result、second_result：两步结果；first_period：第一
 * 分析步时间周期；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_nlgeom_two_step_file(const CcxModel *first_model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first_result,
                                   const CcxModel *second_model,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second_result,
                                   double first_period, FILE *file,
                                   CcxError *error)
{
    const CcxModel *models[2] = {first_model, second_model};
    const CcxAnalysisSpec *specs[2] = {first_spec, second_spec};
    const CcxStaticResult *results[2] = {first_result, second_result};
    const double offsets[2] = {0.0, first_period};

    return write_frd_nlgeom_steps_file(models, specs, results, offsets, 2,
                                       file, error);
}

/*
 * 写出三步几何非线性静力 FRD 文件。
 * first_model、second_model、third_model：各步输出模型；first_spec、
 * second_spec、third_spec：各步分析请求副本；first_result、second_result、
 * third_result：三步结果；first_period、second_period：前两分析步时间周期；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_nlgeom_three_step_file(
    const CcxModel *first_model, const CcxAnalysisSpec *first_spec,
    const CcxStaticResult *first_result, const CcxModel *second_model,
    const CcxAnalysisSpec *second_spec,
    const CcxStaticResult *second_result, const CcxModel *third_model,
    const CcxAnalysisSpec *third_spec, const CcxStaticResult *third_result,
    double first_period, double second_period, FILE *file, CcxError *error)
{
    const CcxModel *models[3] = {first_model, second_model, third_model};
    const CcxAnalysisSpec *specs[3] = {first_spec, second_spec, third_spec};
    const CcxStaticResult *results[3] = {first_result, second_result,
                                         third_result};
    const double offsets[3] = {0.0, first_period,
                               first_period + second_period};

    return write_frd_nlgeom_steps_file(models, specs, results, offsets, 3,
                                       file, error);
}

/*
 * 写出四步或五步几何非线性静力 FRD 文件：网格只写一次，随后按每一步的
 * 收敛增量快照写出带累计时间的步长头与结果块。
 * models：各步输出模型数组；specs：各步分析请求副本数组；results：各步
 * 结果数组；time_offsets：各步起始累计时间数组；step_count：分析步数；
 * file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_frd_nlgeom_multi_step_file(
    const CcxModel *const *models, const CcxAnalysisSpec *const *specs,
    const CcxStaticResult *const *results, const double *time_offsets,
    int step_count, FILE *file, CcxError *error)
{
    return write_frd_nlgeom_steps_file(models, specs, results,
                                       time_offsets, step_count, file,
                                       error);
}

/*
 * 写出动力学时间快照对应的 FRD 步长记录头。
 * model：模型；increment：增量序号；time：分析步时间；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_dynamic_step_header(const CcxModel *model,
                                         size_t node_count,
                                         ccx_int increment, double time,
                                         FILE *file, CcxError *error)
{
    (void)model;
    if (write_text(file, "    1PSTEP                         1%12" PRId64
                         "           1          \n", increment) == EOF ||
        write_text(file, "  100CL  101 %11.9f%12zu                     1"
                         "%12" PRId64 "           1\n",
                   time, node_count, increment) == EOF) {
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
                                         const CcxFrdNodeSelection *selection,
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
        if (model->nodes[i].internal) {
            continue;
        }
        if (selection != NULL && selection->mask != NULL &&
            !selection->mask[i]) {
            continue;
        }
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
                                      const double *reactions,
                                      const CcxFrdNodeSelection *selection,
                                      FILE *file, CcxError *error)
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
        if (model->nodes[i].internal) {
            continue;
        }
        if (selection != NULL && selection->mask != NULL &&
            !selection->mask[i]) {
            continue;
        }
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
                                    const double *energies,
                                    const CcxFrdNodeSelection *selection,
                                    FILE *file, CcxError *error)
{
    size_t i;

    if (write_text(file, " -4  ENER        1    1\n"
                         " -5  ENER        1    1    0    0\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].internal ||
            !ccx_frd_selection_contains(selection, i)) {
            continue;
        }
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
 * 返回动态 FRD 快照所属分析步号；无逐快照步号数组时退回结果步号。
 * result：动态结果；snapshot：快照索引。
 * 返回值：分析步号，结果步号为 0 时按 1 处理。
 */
static int frd_dynamic_snapshot_step_number(const CcxStaticResult *result,
                                            ccx_int snapshot)
{
    if (result->dynamic_step_numbers != NULL) {
        return result->dynamic_step_numbers[snapshot];
    }
    return (result->dynamic_step_number > 0)
               ? result->dynamic_step_number
               : 1;
}

/*
 * 求指定分析步在动态结果中的最终增量编号，供 FRD 输出频率判定使用。
 * result：动态结果；step_number：分析步号。
 * 返回值：该步快照最大增量编号；未找到时退回结果总增量数。
 */
static ccx_int frd_dynamic_step_final_increment(const CcxStaticResult *result,
                                                int step_number)
{
    ccx_int snapshot;
    ccx_int maximum = 0;

    for (snapshot = 0; snapshot < result->dynamic_output_count; ++snapshot) {
        if (frd_dynamic_snapshot_step_number(result, snapshot) == step_number &&
            result->dynamic_increments[snapshot] > maximum) {
            maximum = result->dynamic_increments[snapshot];
        }
    }
    return (maximum > 0) ? maximum : result->dynamic_increment_count;
}

/*
 * 按快照所属分析步号选择该步有效的 FRD 输出请求配置。
 * spec：完整分析请求；step_number：分析步号；effective：输出副本。
 */
static void frd_dynamic_snapshot_spec(const CcxAnalysisSpec *spec,
                                      int step_number,
                                      CcxAnalysisSpec *effective)
{
    *effective = *spec;
    if (spec->has_previous_modal_dynamic && step_number == 2) {
        ccx_analysis_modal_step_apply(effective,
                                      &spec->previous_modal_dynamic);
    }
}

/*
 * 判断模型是否包含可由线性结果显示路径外推节点能量密度的单元类型。
 * 旧程序动态 FRD ENER 块只外推这些结构单元的能量密度，弹簧/阻尼/质量
 * 节点保持零；仅当模型完全由连接类单元组成时退回既有节点分配应变能。
 * model：模型。返回值：存在可外推结构单元返回 1，否则返回 0。
 */
static int frd_model_has_energy_density_results(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info;

        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SOLID ||
            info->category == CCX_CATEGORY_SHELL ||
            info->category == CCX_CATEGORY_MEMBRANE ||
            info->category == CCX_CATEGORY_BEAM ||
            info->category == CCX_CATEGORY_TRUSS) {
            return 1;
        }
    }
    return 0;
}

/*
 * 写出完整动态 FRD 文件，按输出频率遍历快照和节点/单元输出项。
 * 多步模态动力按快照所属分析步选择输出请求与频率。
 * model：模型；spec：分析请求；result：动态结果；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
int write_frd_dynamic_file(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int snapshot;
    int status;

    if (spec->el_file_the ||
        (spec->has_previous_modal_dynamic &&
         spec->previous_modal_dynamic.el_file_the)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*EL FILE 的 THE 输出仅支持静力路径，不能写入动力 FRD");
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
        int step_number =
            frd_dynamic_snapshot_step_number(result, snapshot);
        ccx_int final_increment =
            frd_dynamic_step_final_increment(result, step_number);
        CcxAnalysisSpec effective;
        int node_file;
        int el_file;

        frd_dynamic_snapshot_spec(spec, step_number, &effective);
        node_file = effective.node_file_u || effective.node_file_rot ||
                    effective.node_file_nt || effective.node_file_v ||
                    effective.node_file_rf;
        el_file = effective.el_file_ener || effective.el_file_s ||
                  effective.el_file_e || effective.el_file_peeq;
        if (node_file && dynamic_output_due(increment, final_increment,
                                            effective.node_file_frequency)) {
            CcxFrdNodeSelection node_selection;
            const CcxFrdNodeSelection *node_filter = NULL;

            memset(&node_selection, 0, sizeof(node_selection));
            if (effective.node_file_nset[0] != '\0') {
                status = ccx_frd_build_selection(
                    model, effective.node_file_nset, NULL,
                    &node_selection, error);
                if (status != CCX_OK) {
                    return status;
                }
                node_filter = &node_selection;
            }
            status = write_frd_dynamic_step_header(
                model, node_filter != NULL
                           ? node_selection.count
                           : (size_t)ccx_model_output_node_count(model),
                increment, time, file, error);
            if (status != CCX_OK) {
                ccx_frd_selection_free(&node_selection);
                return status;
            }
            if (effective.node_file_u) {
                status = write_frd_dynamic_translation(model, u, 0, node_filter,
                                                       file, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&node_selection);
                    return status;
                }
            }
            if (effective.node_file_rot) {
                status = write_frd_rotation_values(model, u, 6, 3, node_filter,
                                                   file, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&node_selection);
                    return status;
                }
            }
            if (effective.node_file_nt) {
                status = write_frd_ndtemperature(model, &effective, 1,
                                                 node_filter, file, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&node_selection);
                    return status;
                }
            }
            if (effective.node_file_v) {
                status = write_frd_dynamic_translation(model, v, 1, node_filter,
                                                       file, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&node_selection);
                    return status;
                }
            }
            if (effective.node_file_rf) {
                status = write_frd_dynamic_reaction(model, r, node_filter,
                                                    file, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&node_selection);
                    return status;
                }
            }
            ccx_frd_selection_free(&node_selection);
        }
        if (el_file &&
            dynamic_output_due(increment, final_increment,
                               effective.el_file_frequency)) {
            CcxStaticResult snapshot_result;
            CcxFrdNodeSelection selection;
            int filtered =
                (effective.el_file_nset[0] != '\0' ||
                 effective.el_file_elset[0] != '\0')
                    ? 1
                    : 0;
            int use_density_energy =
                effective.el_file_ener != 0 &&
                frd_model_has_energy_density_results(model);
            int need_result = effective.el_file_s || effective.el_file_e ||
                              use_density_energy;
            int has_result = 0;

            memset(&selection, 0, sizeof(selection));
            ccx_static_result_init(&snapshot_result);
            status = ccx_frd_build_selection(
                model, effective.el_file_nset, effective.el_file_elset,
                &selection, error);
            if (status != CCX_OK) {
                ccx_frd_selection_free(&selection);
                return status;
            }
            if (need_result) {
                status = ccx_analysis_evaluate_linear_results(
                    model, &effective, u, &snapshot_result, error);
                if (status != CCX_OK) {
                    ccx_frd_selection_free(&selection);
                    ccx_static_result_free(&snapshot_result);
                    return status;
                }
                has_result = 1;
            }
            if (filtered) {
                if (effective.el_file_ener) {
                    const double *energies = use_density_energy
                                                 ? snapshot_result.nodal_energy_density
                                                 : &result->dynamic_energies[
                                                       (size_t)snapshot *
                                                       (size_t)model->node_count];
                    if (energies == NULL) {
                        ccx_frd_selection_free(&selection);
                        if (has_result) {
                            ccx_static_result_free(&snapshot_result);
                        }
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "动力 ENER 输出缺少能量数组");
                        return error->code;
                    }
                    status = write_frd_dynamic_step_header(
                        model, selection.count, increment, time, file, error);
                    if (status == CCX_OK) {
                        status = write_frd_dynamic_energy(
                            model, energies, &selection, file, error);
                    }
                }
                if (status == CCX_OK && effective.el_file_s) {
                    status = write_frd_dynamic_step_header(
                        model, selection.count, increment, time, file, error);
                    if (status == CCX_OK) {
                        status = write_frd_stress(model, &snapshot_result,
                                                  &selection, file, error);
                    }
                }
                if (status == CCX_OK && effective.el_file_e) {
                    status = write_frd_dynamic_step_header(
                        model, selection.count, increment, time, file, error);
                    if (status == CCX_OK) {
                        status = write_frd_strain(model, &snapshot_result,
                                                  &selection, file, error);
                    }
                }
                if (status == CCX_OK && effective.el_file_peeq) {
                    status = write_frd_dynamic_step_header(
                        model, selection.count, increment, time, file, error);
                    if (status == CCX_OK) {
                        status = write_frd_pe(model, NULL, &selection, file,
                                              error);
                    }
                }
            } else {
                status = write_frd_dynamic_step_header(
                    model, (size_t)ccx_model_output_node_count(model),
                    increment, time, file, error);
                if (status == CCX_OK && effective.el_file_ener) {
                    const double *energies = use_density_energy
                                                 ? snapshot_result.nodal_energy_density
                                                 : &result->dynamic_energies[
                                                       (size_t)snapshot *
                                                       (size_t)model->node_count];
                    if (energies == NULL) {
                        ccx_frd_selection_free(&selection);
                        if (has_result) {
                            ccx_static_result_free(&snapshot_result);
                        }
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "动力 ENER 输出缺少能量数组");
                        return error->code;
                    }
                    status = write_frd_dynamic_energy(
                        model, energies, &selection, file, error);
                }
                if (status == CCX_OK && effective.el_file_s) {
                    status = write_frd_stress(model, &snapshot_result,
                                              &selection, file, error);
                }
                if (status == CCX_OK && effective.el_file_e) {
                    status = write_frd_strain(model, &snapshot_result,
                                              &selection, file, error);
                }
                if (status == CCX_OK && effective.el_file_peeq) {
                    status = write_frd_pe(model, NULL, &selection, file,
                                          error);
                }
            }
            if (has_result) {
                ccx_static_result_free(&snapshot_result);
            }
            ccx_frd_selection_free(&selection);
            if (status != CCX_OK) {
                return status;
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
 * 写出模态或屈曲模态的 FRD 步长记录头，含模态号、特征值、模态标志和
 * 用于标识模态的数值（模态分析为频率，屈曲分析为屈曲因子）。
 * model：模型；result：特征值结果；mode：模态索引（从 0 开始）；file：输出
 * 文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_eigen_step_header(const CcxModel *model,
                                       const CcxEigenResult *result,
                                       ccx_int mode, FILE *file,
                                       CcxError *error)
{
    double identifier;

    identifier = result->is_buckling ? result->eigenvalues[mode]
                                     : result->frequencies[mode];
    if (write_text(file,
                   "    1PSTEP                         1%12" PRId64
                   "           1           1          \n"
                   "    1PGM                1.000000E+00"
                   "                                  \n"
                   "    1PGK           %12.6E"
                   "                                  \n"
                   "    1PHID                         -1"
                   "                                  \n"
                   "    1PSUBC                         0"
                   "                                  \n"
                   "    1PMODE%26" PRId64
                   "                                  \n"
                   "  100CL  101 %12.5E%12zu"
                   "                     2    1MODAL      1\n",
                   mode + 1, result->eigenvalues[mode], mode + 1,
                   identifier,
                   (size_t)ccx_model_output_node_count(model)) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入模态 FRD 步长头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出一个模态振型的 FRD 节点位移块（DISP），值取振型向量的三个平移分量。
 * model：模型；result：特征值结果；mode：模态索引；file：输出文件；
 * error：错误对象。返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int write_frd_eigen_displacement(const CcxModel *model,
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
        if (model->nodes[i].internal) {
            continue;
        }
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
 * 写出指定模态或屈曲模态的 FRD 结果块：按 *NODE FILE 请求写出 DISP、ROT，
 * 按 *EL FILE 请求写出 STRESS、TOSTRAIN；模态选择使用节点/单元文件输出的
 * FREQUENCY 选项（每 n 阶输出一次，0 关闭）。STRESS/TOSTRAIN 取自按同一
 * 振型向量由线性静力单元结果逻辑预先计算的 mode_results。
 * model：模型；spec：分析请求；result：特征值结果；mode：模态索引（从 0
 * 开始）；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元结果缺失或写入失败返回相应错误码。
 */
int write_frd_eigen_mode(const CcxModel *model,
                         const CcxAnalysisSpec *spec,
                         const CcxEigenResult *result, ccx_int mode,
                         FILE *file, CcxError *error)
{
    ccx_int mode_number = mode + 1;
    int node_due = eigen_mode_output_due(
        mode_number, (double)spec->node_file_frequency);
    int element_due = eigen_mode_output_due(
        mode_number, (double)spec->el_file_frequency);
    int has_node = node_due && (spec->node_file_u || spec->node_file_rot);
    int has_element = element_due && (spec->el_file_s || spec->el_file_e);
    size_t global_dof_count = (size_t)model->node_count * 6;
    const double *mode_shape;
    int status;

    if (!has_node && !has_element) {
        return CCX_OK;
    }
    if (has_element && result->mode_results == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "模态或屈曲单元结果数组缺失，无法写出 STRESS/TOSTRAIN 块");
        return error->code;
    }
    mode_shape = &result->mode_shapes[(size_t)mode * global_dof_count];
    status = write_frd_eigen_step_header(model, result, mode, file, error);
    if (status != CCX_OK) {
        return status;
    }
    if (has_node && spec->node_file_u) {
        status = write_frd_eigen_displacement(model, result, mode, file,
                                              error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_node && spec->node_file_rot) {
        status = write_frd_rotation_values(model, mode_shape, 6, 3, NULL, file,
                                           error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_element && spec->el_file_s) {
        status = write_frd_stress(model, &result->mode_results[mode], NULL,
                                  file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (has_element && spec->el_file_e) {
        status = write_frd_strain(model, &result->mode_results[mode], NULL,
                                  file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 写出静力预载+显式动力两步混合分析的 FRD 步长/记录头。
 * file：输出文件；block_seq：全局结果块序号；increment：增量号；
 * time：分析步时间；step_number：分析步号；event_seq：时间事件序号；
 * node_count：输出节点数；explicit_flag：0 静力步，1 显式步；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int frd_hybrid_step_header(FILE *file, int block_seq,
                                  ccx_int increment, double time,
                                  int step_number, int event_seq,
                                  size_t node_count, int explicit_flag,
                                  CcxError *error)
{
    int code = 100 + event_seq;

    if (write_text(file, "    1PSTEP%26d%12" PRId64 "%12d          \n",
                   block_seq, increment, step_number) == EOF ||
        write_text(file,
                   "  100CL  %3d %11.5E%12zu%22d%5d%12d\n",
                   code, time, node_count, explicit_flag, event_seq, 1) ==
            EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入混合序列 FRD 记录头失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出静力步内部节点力 FORC 块（旧程序 NODE FILE RF 口径）。
 * model：模型；result：静力结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int frd_hybrid_internal_force(const CcxModel *model,
                                     const CcxStaticResult *result,
                                     FILE *file, CcxError *error)
{
    size_t i;
    const double *forces = (result->internal_forces != NULL)
                               ? result->internal_forces
                               : result->reactions;

    if (write_text(file, " -4  FORC        4    1\n"
                         " -5  F1          1    2    1    0\n"
                         " -5  F2          1    2    2    0\n"
                         " -5  F3          1    2    3    0\n"
                         " -5  ALL         1    2    0    0    1ALL\n") == EOF) {
        goto failure;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (model->nodes[i].internal) {
            continue;
        }
        if (write_text(file, " -1%10" PRId64 "%12.5E%12.5E%12.5E\n",
                       model->nodes[i].id, forces[i * 3],
                       forces[i * 3 + 1], forces[i * 3 + 2]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入静力步内部节点力块失败");
    return error->code;
}

/*
 * 写出混合序列接触 FRD CONTACT 块；节点面接触按旧程序从节点降序输出，
 * 切向应力分量取旧程序符号约定（与当前局部接触应力相反）。
 * model：模型；result：结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int frd_hybrid_contact(const CcxModel *model,
                              const CcxStaticResult *result, FILE *file,
                              CcxError *error)
{
    size_t count;
    size_t i;
    size_t j;
    size_t *order = NULL;

    if (result->contact_status_count <= 0) {
        return CCX_OK;
    }
    if (result->contact_statuses[0].surface_to_surface) {
        return write_frd_contact(model, NULL, result, file, error);
    }
    if (write_text(file, " -4  CONTACT     6    1\n"
                         " -5  COPEN       1    1    0    0\n"
                         " -5  CSLIP1      1    1    0    0\n"
                         " -5  CSLIP2      1    1    0    0\n"
                         " -5  CPRESS      1    1    0    0\n"
                         " -5  CSHEAR1     1    1    0    0\n"
                         " -5  CSHEAR2     1    1    0    0\n") == EOF) {
        goto failure;
    }
    count = (size_t)result->contact_status_count;
    order = (size_t *)malloc(count * sizeof(*order));
    if (order == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配混合接触输出排序数组失败");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        order[i] = i;
    }
    /* 旧程序节点面接触输出按节点号降序。 */
    for (i = 1; i < count; ++i) {
        size_t key = order[i];
        ccx_int key_node =
            model->nodes[result->contact_statuses[key].slave_node_index].id;
        j = i;
        while (j > 0) {
            ccx_int prev_node = model->nodes[
                result->contact_statuses[order[j - 1]].slave_node_index].id;

            if (prev_node >= key_node) {
                break;
            }
            order[j] = order[j - 1];
            --j;
        }
        order[j] = key;
    }
    for (i = 0; i < count; ++i) {
        const CcxContactStatus *status =
            &result->contact_statuses[order[i]];
        ccx_int node_id;

        if (status->slave_node_index < 0 ||
            status->slave_node_index >= model->node_count) {
            free(order);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "混合接触输出从节点索引越界");
            return error->code;
        }
        node_id = model->nodes[status->slave_node_index].id;
        if (write_text(file,
                       " -1%10" PRId64 "%12.5E%12.5E%12.5E%12.5E"
                       "%12.5E%12.5E\n",
                       node_id, status->gap, status->local_relative[0],
                       status->local_relative[1], status->pressure,
                       -status->local_traction[0],
                       -status->local_traction[1]) == EOF) {
            free(order);
            goto failure;
        }
    }
    free(order);
    if (write_text(file, " -3\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    free(order);
    ccx_error_set(error, CCX_ERR_IO, 0, "写入混合接触 FRD 块失败");
    return error->code;
}

/*
 * 写出静力预载+显式动力两步混合结果的完整 FRD 文件：网格只写一次，
 * 第一静力步按预载文件输出请求逐块写出，第二显式步按继承后的文件输出
 * 请求逐快照写出；节点能量包含预载静力步能量，显式步接触块使用旧程序
 * 节点顺序与切向应力符号。
 * model：模型；first_spec、second_spec：两步输出请求副本；first_result、
 * second_result：两步结果；file：输出文件；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int write_frd_static_explicit_file(const CcxModel *model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first_result,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second_result,
                                   FILE *file, CcxError *error)
{
    int block_seq = 0;
    int event_seq = 1;
    size_t node_count = (size_t)ccx_model_output_node_count(model);
    int status;
    ccx_int snapshot;

    status = write_frd_mesh(model, file, error);
    if (status != CCX_OK) {
        return status;
    }
    /* 第一静力步结果块。 */
    if (first_spec->node_file_u) {
        status = frd_hybrid_step_header(file, ++block_seq, 1,
                                        first_spec->step_time, 1, event_seq,
                                        node_count, 0, error);
        if (status == CCX_OK) {
            status = write_frd_displacement(model, first_result, NULL, file,
                                        error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    if (first_spec->el_file_s) {
        status = frd_hybrid_step_header(file, ++block_seq, 1,
                                        first_spec->step_time, 1, event_seq,
                                        node_count, 0, error);
        if (status == CCX_OK) {
            status = write_frd_stress(model, first_result, NULL, file, error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    if (first_spec->node_file_rf) {
        status = frd_hybrid_step_header(file, ++block_seq, 1,
                                        first_spec->step_time, 1, event_seq,
                                        node_count, 0, error);
        if (status == CCX_OK) {
            status = frd_hybrid_internal_force(model, first_result, file,
                                               error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    if (first_spec->el_file_ener) {
        status = frd_hybrid_step_header(file, ++block_seq, 1,
                                        first_spec->step_time, 1, event_seq,
                                        node_count, 0, error);
        if (status == CCX_OK) {
            status = write_frd_static_energy(model, first_result, file,
                                             error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    if (first_spec->contact_file_frequency != 0.0 &&
        (first_spec->contact_file_cdisp ||
         first_spec->contact_file_cstress)) {
        status = frd_hybrid_step_header(file, ++block_seq, 1,
                                        first_spec->step_time, 1, event_seq,
                                        node_count, 0, error);
        if (status == CCX_OK) {
            status = frd_hybrid_contact(model, first_result, file, error);
        }
        if (status != CCX_OK) {
            return status;
        }
    }
    /* 第二显式步逐快照结果块。 */
    for (snapshot = 0; snapshot < second_result->dynamic_output_count;
         ++snapshot) {
        ccx_int increment = second_result->dynamic_increments[snapshot];
        double time = second_result->dynamic_times[snapshot];
        size_t base = (size_t)snapshot * (size_t)model->node_count * 6;
        const double *u = &second_result->dynamic_displacements[base];
        const double *v = &second_result->dynamic_velocities[base];
        const double *r = &second_result->dynamic_reactions[base];
        ccx_int final_increment = second_result->dynamic_increment_count;
        CcxStaticResult snapshot_result;
        CcxFrdNodeSelection selection;
        int has_result = 0;
        int any = 0;
        int node_due = dynamic_output_due(
            increment, final_increment,
            (int)second_spec->node_file_frequency);
        int el_due = dynamic_output_due(
            increment, final_increment,
            (int)second_spec->el_file_frequency);
        int contact_due = (second_spec->contact_file_frequency != 0.0 &&
                           (second_spec->contact_file_cdisp ||
                            second_spec->contact_file_cstress) &&
                           dynamic_output_due(
                               increment, final_increment,
                               (int)second_spec->contact_file_frequency)) ? 1 : 0;

        memset(&selection, 0, sizeof(selection));
        ccx_static_result_init(&snapshot_result);
        if (node_due &&
            (second_spec->node_file_u || second_spec->node_file_rot ||
             second_spec->node_file_nt || second_spec->node_file_v ||
             second_spec->node_file_rf)) {
            any = 1;
        }
        if (el_due &&
            (second_spec->el_file_s || second_spec->el_file_e ||
             second_spec->el_file_ener)) {
            any = 1;
            status = ccx_frd_build_selection(
                model, second_spec->el_file_nset,
                second_spec->el_file_elset, &selection, error);
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
            status = ccx_analysis_evaluate_linear_results(
                model, second_spec, u, &snapshot_result, error);
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
            has_result = 1;
        }
        if (contact_due) {
            any = 1;
        }
        if (!any) {
            goto snapshot_cleanup;
        }
        ++event_seq;
        if (node_due && second_spec->node_file_u) {
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK) {
                status = write_frd_dynamic_translation(model, u, 0, NULL,
                                                       file, error);
            }
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
        if (node_due && second_spec->node_file_v) {
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK) {
                status = write_frd_dynamic_translation(model, v, 1, NULL,
                                                       file, error);
            }
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
        if (el_due && second_spec->el_file_s) {
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK) {
                status = write_frd_stress(model, &snapshot_result, NULL, file,
                                          error);
            }
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
        if (node_due && second_spec->node_file_rf) {
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK) {
                status = write_frd_dynamic_reaction(model, r, NULL, file,
                                                    error);
            }
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
        if (el_due && second_spec->el_file_ener) {
            const double *energies = NULL;
            double *combined = NULL;

            if (has_result && snapshot_result.nodal_energy_density != NULL) {
                energies = snapshot_result.nodal_energy_density;
                if (first_result->nodal_energy_density != NULL) {
                    size_t ni;
                    combined = (double *)malloc(
                        (size_t)model->node_count * sizeof(*combined));
                    if (combined == NULL) {
                        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                      "分配混合能量输出数组失败");
                        goto snapshot_cleanup;
                    }
                    for (ni = 0; ni < (size_t)model->node_count; ++ni) {
                        combined[ni] = energies[ni] +
                                       first_result->nodal_energy_density[ni];
                    }
                    energies = combined;
                }
            } else {
                energies = &second_result->dynamic_energies[
                    (size_t)snapshot * (size_t)model->node_count];
            }
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK && energies != NULL) {
                status = write_frd_dynamic_energy(model, energies, NULL, file,
                                                  error);
            }
            free(combined);
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
        if (contact_due) {
            status = frd_hybrid_step_header(
                file, ++block_seq, increment, time, 2, event_seq, node_count,
                1, error);
            if (status == CCX_OK) {
                status = frd_hybrid_contact(model, second_result, file,
                                            error);
            }
            if (status != CCX_OK) {
                goto snapshot_cleanup;
            }
        }
snapshot_cleanup:
        if (has_result) {
            ccx_static_result_free(&snapshot_result);
        }
        ccx_frd_selection_free(&selection);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (write_text(file, " 9999\n") == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入混合序列 FRD 结束标记失败");
        return error->code;
    }
    return CCX_OK;
}
