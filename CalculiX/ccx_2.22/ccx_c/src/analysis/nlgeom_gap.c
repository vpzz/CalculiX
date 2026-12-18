/*
 * 几何非线性静力分析：GAPUNI 间隙单元源文件。
 */

#include "nlgeom_internal.h"

/*
 * 计算 GAPUNI 二节点单轴间隙单元的当前内力和一致切线。
 * cache：单元缓存；u_local：长度 6 的局部位移向量，前 3 项为节点 1 位移，
 * 后 3 项为节点 2 位移；f_local：输出长度 6 的局部内力；k_local：输出行主序
 * 6x6 切线矩阵，传 NULL 时跳过；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元参数无效返回 CCX_ERR_MODEL。
 * 间隙本构使用固定法向 n 与初始间隙 clearance：
 * overclosure = -clearance - n.(u2-u1)，eps = pi*F_inf/k，
 * N = k*overclosure*(0.5+atan(overclosure/eps)/pi)，
 * 节点 1 内力为 +N*n、节点 2 为 -N*n；切线条目为
 * c2 = k*((0.5+atan(overclosure/eps)/pi)
 *         + overclosure/(pi*eps*(1+(overclosure/eps)^2)))，
 * 6x6 块按 [[c2*n⊗n, -c2*n⊗n], [-c2*n⊗n, c2*n⊗n]] 排列。
 * 法向按输入原样使用，不归一化，也不随几何更新。
 */
int nl_gap_internal(const CcxNlElementCache *cache,
                    const double *u_local, double *f_local,
                    double *k_local, CcxError *error)
{
    const CcxElement *element;
    double normal[3];
    double clearance;
    double stiffness;
    double infinity_force;
    double norm_squared;
    double relative;
    double overclosure;
    double epsilon;
    double ratio;
    double phi;
    double force_magnitude;
    double c2;
    double ntn[3][3];
    int i;
    int j;

    if (cache == NULL || cache->element == NULL || u_local == NULL ||
        f_local == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "GAPUNI 单元内力计算参数为空");
        return error->code;
    }
    element = cache->element;
    if (cache->info == NULL ||
        cache->info->category != CCX_CATEGORY_GAP) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "GAPUNI 单元缓存类别无效");
        return error->code;
    }
    clearance = element->gap_clearance;
    stiffness = element->gap_stiffness;
    infinity_force = element->gap_infinity_force;
    norm_squared = 0.0;
    for (i = 0; i < 3; ++i) {
        normal[i] = element->gap_normal[i];
        if (!isfinite(normal[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "GAPUNI 法向分量非有限：%" PRId64, element->id);
            return error->code;
        }
        norm_squared += normal[i] * normal[i];
    }
    if (!(norm_squared > 0.0) || !isfinite(norm_squared)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "GAPUNI 法向向量为零：%" PRId64, element->id);
        return error->code;
    }
    if (!isfinite(clearance) || !isfinite(stiffness) ||
        !(stiffness > 0.0) || !isfinite(infinity_force) ||
        !(infinity_force > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "GAPUNI 间隙参数无效：%" PRId64, element->id);
        return error->code;
    }
    memset(f_local, 0, 6 * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0, 36 * sizeof(*k_local));
    }
    relative = normal[0] * (u_local[3] - u_local[0]) +
               normal[1] * (u_local[4] - u_local[1]) +
               normal[2] * (u_local[5] - u_local[2]);
    overclosure = -clearance - relative;
    epsilon = CCX_NL_PI * infinity_force / stiffness;
    ratio = overclosure / epsilon;
    phi = 0.5 + atan(ratio) / CCX_NL_PI;
    force_magnitude = stiffness * overclosure * phi;
    for (i = 0; i < 3; ++i) {
        f_local[i] = force_magnitude * normal[i];
        f_local[3 + i] = -force_magnitude * normal[i];
    }
    if (k_local == NULL) {
        return CCX_OK;
    }
    c2 = stiffness * phi;
    if (fabs(ratio) < 1.0e100) {
        c2 += stiffness * overclosure /
              (CCX_NL_PI * epsilon * (1.0 + ratio * ratio));
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            ntn[i][j] = c2 * normal[i] * normal[j];
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            k_local[i * 6 + j] = ntn[i][j];
            k_local[i * 6 + (3 + j)] = -ntn[i][j];
            k_local[(3 + i) * 6 + j] = -ntn[i][j];
            k_local[(3 + i) * 6 + (3 + j)] = ntn[i][j];
        }
    }
    return CCX_OK;
}
