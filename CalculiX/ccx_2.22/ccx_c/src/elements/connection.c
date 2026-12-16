#include "connection.h"

#include <math.h>
#include <string.h>

/*
 * 计算弹簧或阻尼器单元的局部整体坐标刚度矩阵。
 * element：弹簧/阻尼器单元；coordinates：节点整体坐标数组；
 * stiffness：输出 6*node_count 阶扁平矩阵，调用方负责清零前的分配；
 * error：错误对象。阻尼器在静态分析中不产生刚度，只输出零矩阵；
 * 非线性弹簧不能由本函数按线性刚度计算，遇到时返回明确错误。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_connection_stiffness(const CcxElement *element,
                             const double coordinates[][3],
                             double *stiffness, CcxError *error)
{
    const CcxElementTypeInfo *info;
    int node_count;
    int dof_count;
    int i;
    int j;
    double direction[3];
    double length;
    double k;

    if (element == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "连接单元刚度输入无效");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || (info->category != CCX_CATEGORY_SPRING &&
                         info->category != CCX_CATEGORY_DASHPOT)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是弹簧或阻尼器单元");
        return error->code;
    }
    node_count = element->node_count;
    dof_count = node_count * 6;
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    if (info->category == CCX_CATEGORY_DASHPOT) {
        if (!element->dashpot_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
            return error->code;
        }
        return CCX_OK;
    }
    if (!element->spring_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹簧单元缺少 *SPRING 定义：%" PRId64, element->id);
        return error->code;
    }
    if (element->spring_nonlinear) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非线性弹簧仅支持非线性静力分析，不能按线性刚度计算：%"
                      PRId64,
                      element->id);
        return error->code;
    }
    k = element->spring_stiffness;
    if (element->type == CCX_ELEMENT_SPRINGA) {
        for (i = 0; i < 3; ++i) {
            direction[i] = coordinates[1][i] - coordinates[0][i];
        }
        length = sqrt(direction[0] * direction[0] +
                      direction[1] * direction[1] +
                      direction[2] * direction[2]);
        if (!(length > 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SPRINGA 弹簧长度必须为正：%" PRId64, element->id);
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            direction[i] /= length;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                double value = k * direction[i] * direction[j];
                stiffness[i * dof_count + j] += value;
                stiffness[(i + 6) * dof_count + (j + 6)] += value;
                stiffness[i * dof_count + (j + 6)] -= value;
                stiffness[(i + 6) * dof_count + j] -= value;
            }
        }
    } else if (element->type == CCX_ELEMENT_SPRING1) {
        if (element->spring_dof1 < 1 || element->spring_dof1 > 6) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRING1 自由度无效");
            return error->code;
        }
        i = element->spring_dof1 - 1;
        stiffness[i * dof_count + i] = k;
    } else if (element->type == CCX_ELEMENT_SPRING2) {
        int slot1;
        int slot2;
        if (element->spring_dof1 < 1 || element->spring_dof1 > 6 ||
            element->spring_dof2 < 1 || element->spring_dof2 > 6) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRING2 自由度无效");
            return error->code;
        }
        slot1 = element->spring_dof1 - 1;
        slot2 = 6 + element->spring_dof2 - 1;
        stiffness[slot1 * dof_count + slot1] = k;
        stiffness[slot2 * dof_count + slot2] = k;
        stiffness[slot1 * dof_count + slot2] = -k;
        stiffness[slot2 * dof_count + slot1] = -k;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "弹簧类型不支持");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算非线性弹簧单元的当前内力和切线刚度。
 * model：模型；element：弹簧单元；coordinates：参考节点坐标数组；
 * u_local：长度 6*node_count 的局部节点位移；f_local：输出局部内力；
 * k_local：输出局部切线刚度，传 NULL 时跳过；error：错误对象。
 * temperature：弹簧局部查询温度（节点总温度按单元约定平均或单节点值）。
 * SPRINGA 按当前长度与参考长度之差查力-位移曲线并包含轴向几何切线；
 * SPRING1/SPRING2 按指定全局自由度相对位移查曲线并保持固定方向。
 * 返回值：成功返回 CCX_OK，长度、自由度或曲线无效返回相应错误码。
 */
int ccx_connection_nonlinear_internal(const CcxModel *model,
                                      const CcxElement *element,
                                      const double coordinates[][3],
                                      const double *u_local,
                                      double temperature,
                                      double *f_local, double *k_local,
                                      CcxError *error)
{
    const CcxElementTypeInfo *info;
    int dof_count;
    int i;
    int j;
    double fk;
    double xk;
    double value;
    int status;

    if (model == NULL || element == NULL || coordinates == NULL ||
        u_local == NULL || f_local == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性弹簧内力计算参数无效");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SPRING) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是弹簧单元");
        return error->code;
    }
    if (!element->spring_defined || !element->spring_nonlinear) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "弹簧单元未定义非线性曲线：%" PRId64, element->id);
        return error->code;
    }
    dof_count = element->node_count * 6;
    memset(f_local, 0, (size_t)dof_count * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    if (element->type == CCX_ELEMENT_SPRINGA) {
        double dx[3];
        double direction[3];
        double length0;
        double length;

        for (i = 0; i < 3; ++i) {
            dx[i] = coordinates[1][i] - coordinates[0][i] +
                    u_local[6 + i] - u_local[i];
        }
        length0 = sqrt(
            (coordinates[1][0] - coordinates[0][0]) *
                (coordinates[1][0] - coordinates[0][0]) +
            (coordinates[1][1] - coordinates[0][1]) *
                (coordinates[1][1] - coordinates[0][1]) +
            (coordinates[1][2] - coordinates[0][2]) *
                (coordinates[1][2] - coordinates[0][2]));
        length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
        if (!(length0 > 0.0) || !(length > 1.0e-14) || !isfinite(length)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SPRINGA 当前或参考长度非正：%" PRId64,
                          element->id);
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            direction[i] = dx[i] / length;
        }
        status = ccx_model_spring_curve_eval_temperature(
            model, element->spring_curve_index, length - length0, temperature,
            &fk, &xk, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            double force = fk * direction[i];
            f_local[i] = -force;
            f_local[6 + i] = force;
        }
        if (k_local != NULL) {
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    double nn = direction[i] * direction[j];
                    double kij = xk * nn;
                    double transverse = fk / length;

                    if (i == j) {
                        kij += transverse * (1.0 - nn);
                    } else {
                        kij -= transverse * nn;
                    }
                    k_local[(size_t)i * (size_t)dof_count + (size_t)j] = kij;
                    k_local[(size_t)i * (size_t)dof_count + (size_t)(6 + j)] =
                        -kij;
                    k_local[(size_t)(6 + i) * (size_t)dof_count + (size_t)j] =
                        -kij;
                    k_local[(size_t)(6 + i) * (size_t)dof_count +
                            (size_t)(6 + j)] = kij;
                }
            }
        }
        return CCX_OK;
    }
    if (element->type == CCX_ELEMENT_SPRING1) {
        int slot;

        if (element->spring_dof1 < 1 || element->spring_dof1 > 6 ||
            element->spring_dof2 != 0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRING1 自由度无效");
            return error->code;
        }
        slot = element->spring_dof1 - 1;
        status = ccx_model_spring_curve_eval_temperature(
            model, element->spring_curve_index, u_local[slot], temperature,
            &fk, &xk, error);
        if (status != CCX_OK) {
            return status;
        }
        f_local[slot] = fk;
        if (k_local != NULL) {
            k_local[(size_t)slot * (size_t)dof_count + (size_t)slot] = xk;
        }
        return CCX_OK;
    }
    if (element->type == CCX_ELEMENT_SPRING2) {
        int slot1;
        int slot2;

        if (element->spring_dof1 < 1 || element->spring_dof1 > 6 ||
            element->spring_dof2 < 1 || element->spring_dof2 > 6) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRING2 自由度无效");
            return error->code;
        }
        slot1 = element->spring_dof1 - 1;
        slot2 = 6 + element->spring_dof2 - 1;
        value = u_local[slot1] - u_local[slot2];
        status = ccx_model_spring_curve_eval_temperature(
            model, element->spring_curve_index, value, temperature, &fk, &xk,
            error);
        if (status != CCX_OK) {
            return status;
        }
        f_local[slot1] = fk;
        f_local[slot2] = -fk;
        if (k_local != NULL) {
            k_local[(size_t)slot1 * (size_t)dof_count + (size_t)slot1] = xk;
            k_local[(size_t)slot2 * (size_t)dof_count + (size_t)slot2] = xk;
            k_local[(size_t)slot1 * (size_t)dof_count + (size_t)slot2] = -xk;
            k_local[(size_t)slot2 * (size_t)dof_count + (size_t)slot1] = -xk;
        }
        return CCX_OK;
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "非线性弹簧类型不支持");
    return error->code;
}

/*
 * 按给定阻尼系数计算阻尼器单元的整体坐标局部阻尼矩阵。
 * element：阻尼器单元；coordinates：节点整体坐标数组；coefficient：
 * 本次求值使用的阻尼系数；damping：输出 6*node_count 阶扁平矩阵；
 * error：错误对象。DASHPOTA 沿节点连线，DASHPOT1 作用于单节点指定自由度，
 * DASHPOT2 连接两节点指定自由度。
 * 返回值：成功返回 CCX_OK，输入或方向无效返回相应错误码。
 */
int ccx_connection_damping_coefficient(const CcxElement *element,
                                       const double coordinates[][3],
                                       double coefficient, double *damping,
                                       CcxError *error)
{
    const CcxElementTypeInfo *info;
    int node_count;
    int dof_count;
    int i;
    int j;
    double direction[3];
    double length;
    double c;

    if (element == NULL || damping == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "阻尼器阻尼矩阵输入无效");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是阻尼器单元");
        return error->code;
    }
    node_count = element->node_count;
    dof_count = node_count * 6;
    memset(damping, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*damping));
    if (!element->dashpot_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
        return error->code;
    }
    c = coefficient;
    if (c < 0.0 || !isfinite(c)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器系数必须为非负有限数：%" PRId64, element->id);
        return error->code;
    }
    if (element->type == CCX_ELEMENT_DASHPOTA) {
        for (i = 0; i < 3; ++i) {
            direction[i] = coordinates[1][i] - coordinates[0][i];
        }
        length = sqrt(direction[0] * direction[0] +
                      direction[1] * direction[1] +
                      direction[2] * direction[2]);
        if (!(length > 0.0)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "DASHPOTA 阻尼器长度必须为正：%" PRId64, element->id);
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            direction[i] /= length;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                double value = c * direction[i] * direction[j];
                damping[i * dof_count + j] += value;
                damping[(i + 6) * dof_count + (j + 6)] += value;
                damping[i * dof_count + (j + 6)] -= value;
                damping[(i + 6) * dof_count + j] -= value;
            }
        }
    } else if (element->type == CCX_ELEMENT_DASHPOT1) {
        if (element->dashpot_dof1 < 1 || element->dashpot_dof1 > 6) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "DASHPOT1 自由度无效");
            return error->code;
        }
        i = element->dashpot_dof1 - 1;
        damping[i * dof_count + i] = c;
    } else if (element->type == CCX_ELEMENT_DASHPOT2) {
        int slot1;
        int slot2;
        if (element->dashpot_dof1 < 1 || element->dashpot_dof1 > 6 ||
            element->dashpot_dof2 < 1 || element->dashpot_dof2 > 6) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "DASHPOT2 自由度无效");
            return error->code;
        }
        slot1 = element->dashpot_dof1 - 1;
        slot2 = 6 + element->dashpot_dof2 - 1;
        damping[slot1 * dof_count + slot1] = c;
        damping[slot2 * dof_count + slot2] = c;
        damping[slot1 * dof_count + slot2] = -c;
        damping[slot2 * dof_count + slot1] = -c;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "阻尼器类型不支持");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算常值阻尼器单元的整体坐标局部阻尼矩阵。
 * element：阻尼器单元；coordinates：节点整体坐标数组；damping：输出
 * 6*node_count 阶扁平矩阵；error：错误对象。使用单元保存的常值阻尼系数；
 * 频率相关阻尼器必须由稳态频响按当前频率查询系数后调用带系数接口。
 * 返回值：成功返回 CCX_OK，输入、方向或频率相关定义无效返回相应错误码。
 */
int ccx_connection_damping(const CcxElement *element,
                           const double coordinates[][3],
                           double *damping, CcxError *error)
{
    const CcxElementTypeInfo *info;

    if (element == NULL || damping == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "阻尼器阻尼矩阵输入无效");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是阻尼器单元");
        return error->code;
    }
    if (!element->dashpot_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器单元缺少 *DASHPOT 定义：%" PRId64, element->id);
        return error->code;
    }
    if (element->dashpot_table_index != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "频率相关阻尼器仅在稳态频响分析中按频率求值：%" PRId64,
                      element->id);
        return error->code;
    }
    return ccx_connection_damping_coefficient(
        element, coordinates, element->dashpot_coefficient, damping, error);
}
