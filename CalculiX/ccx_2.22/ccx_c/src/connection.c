#include "connection.h"

#include <math.h>
#include <string.h>

/*
 * 计算弹簧或阻尼器单元的局部整体坐标刚度矩阵。
 * element：弹簧/阻尼器单元；coordinates：节点整体坐标数组；
 * stiffness：输出 6*node_count 阶扁平矩阵，调用方负责清零前的分配；
 * error：错误对象。阻尼器在静态分析中不产生刚度，只输出零矩阵。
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
