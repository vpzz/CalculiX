#include "nlgeom_internal.h"

/*
 * 用总拉格朗日格式计算三节点二次桁架的当前位置内力和一致切线刚度。
 * cache：单元缓存；u_local：长度 9 的节点位移（端/中/端，每节点 x、y、z）；
 * f_local：输出长度 9 的局部内力；k_local：输出 9x9 局部切线矩阵，传 NULL
 * 时跳过；nodal_temperature_change：三个节点当前温差数组，传 NULL 表示
 * 无温差；error：错误对象。
 * 返回值：成功返回 CCX_OK；非零温差、截面/材料无效或几何退化返回相应
 * 错误码。
 * T3D3 阶段不支持温度载荷；Green-Lagrange 应变、二阶 Piola-Kirchhoff
 * 应力与材料+几何一致切线由 element.c 中的三节点二次桁架求值函数给出。
 */
int nl_truss3_internal(const CcxNlElementCache *cache,
                       const double *u_local, double *f_local,
                       double *k_local,
                       const double *nodal_temperature_change,
                       CcxError *error)
{
    int i;

    if (cache == NULL || cache->element == NULL || cache->section == NULL ||
        cache->material == NULL || u_local == NULL || f_local == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "三节点桁架非线性输入为空");
        return error->code;
    }
    if (cache->element->type != CCX_ELEMENT_T3D3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "三节点桁架非线性分派类型错误");
        return error->code;
    }
    if (nodal_temperature_change != NULL) {
        for (i = 0; i < 3; ++i) {
            if (nodal_temperature_change[i] != 0.0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "T3D3 桁架不支持温度载荷");
                return error->code;
            }
        }
    }
    {
        int status = ccx_truss_3d_internal(
        (const double (*)[3])cache->reference_coordinates, u_local,
        cache->material, cache->section->area, k_local != NULL, f_local,
        k_local, NULL, NULL, NULL, NULL, NULL, error);

        if (status == CCX_OK && k_local != NULL &&
            cache->stabilization_factor > 0.0) {
            status = ccx_truss_3d_stabilization(
                (const double (*)[3])cache->reference_coordinates,
                cache->material, cache->section->area,
                cache->stabilization_factor, k_local,
                error);
        }
        return status;
    }
}
