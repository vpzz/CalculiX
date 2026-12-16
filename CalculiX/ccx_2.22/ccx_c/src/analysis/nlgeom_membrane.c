/*
 * 几何非线性静力分析：nlgeom_membrane 源文件。
 * 实现平面薄膜 M3D3/M3D4/M3D8 的总拉格朗日 Green-Lagrange 几何非线性
 * 内力、材料与几何切线、热应变以及积分点 Green 应变/二阶 PK 应力结果。
 */

#include "nlgeom_internal.h"

/*
 * 计算平面薄膜单元在当前位移下的局部内力与切线矩阵。
 * cache：单元缓存（含参考薄膜几何与解析后的材料副本）；u_local：长度
 * 3*node_count 的整体平动位移；f_local、k_local：输出整体坐标内力和切线
 * （k_local 为 NULL 时只计算内力）；points、point_count：可选积分点结果输出；
 * nodal_temperature_change：各节点温差；time_increment、step_time：当前增量
 * 时间与步时间（本单元线弹性 StVK 不依赖时间）；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何、材料或积分失败返回相应错误码。
 * 应变按参考局部基 Green-Lagrange 面内分量 E11、E22、γ12=2E12 计算，
 * 二阶 PK 应力按平面应力 StVK 关系 S=D:(E-Eth) 求得；内力为
 * ∫ t B_nl^T S dA0，切线为材料刚度 ∫ t B_nl^T D B_nl dA0 与几何刚度
 * ∫ t G^T S G dA0 之和。局部切线对角线附加 1e-12 倍最大对角值的数值
 * 正则项（仅切线、不进入残差），用于初始平面构型面外刚度为零时启动 Newton。
 */
int nl_membrane_internal(const CcxNlElementCache *cache,
                         const double *u_local, double *f_local,
                         double *k_local, CcxSolidPointResult *points,
                         int *point_count,
                         const double *nodal_temperature_change,
                         double time_increment, double step_time,
                         CcxError *error)
{
    const CcxMembraneGeometry *geometry;
    const CcxQuadraturePoint *rule_points = NULL;
    double dmatrix[3][3];
    double local_u[CCX_MAX_ELEMENT_DOFS];
    double local_f[CCX_MAX_ELEMENT_DOFS];
    double local_k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double global_f[CCX_MAX_ELEMENT_DOFS];
    double global_k[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double bmatrix[3][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double x_local[CCX_MAX_ELEMENT_NODES][3];
    double t1[3];
    double t2[3];
    double strain[3];
    double mechanical[3];
    double thermal[3];
    double stress[3];
    double local_strain[6];
    double local_mechanical[6];
    double local_stress[6];
    double jacobian;
    double measure;
    double max_diagonal;
    double regularization;
    double delta_temperature;
    int rule_count = 0;
    int dof_count;
    int p;
    int i;
    int j;
    int a;
    int b;
    int status;

    if (cache == NULL || cache->info == NULL ||
        cache->info->category != CCX_CATEGORY_MEMBRANE ||
        u_local == NULL || f_local == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性薄膜单元输入无效");
        return error->code;
    }
    geometry = &cache->membrane;
    if (cache->material == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "非线性薄膜材料为空");
        return error->code;
    }
    if (!ccx_membrane_quadrature(geometry->type, &rule_points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "薄膜单元类型不支持");
        return error->code;
    }
    status = ccx_membrane_plane_stress_matrix(cache->material, dmatrix, error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = geometry->node_count * 3;
    memset(local_f, 0, (size_t)dof_count * sizeof(*local_f));
    memset(local_k, 0, (size_t)dof_count * (size_t)dof_count *
           sizeof(*local_k));
    ccx_membrane_global_to_local(geometry, u_local, local_u);
    for (i = 0; i < geometry->node_count; ++i) {
        x_local[i][0] = geometry->node_xy[i][0] + local_u[i * 3 + 0];
        x_local[i][1] = geometry->node_xy[i][1] + local_u[i * 3 + 1];
        x_local[i][2] = local_u[i * 3 + 2];
    }
    for (p = 0; p < rule_count; ++p) {
        status = ccx_membrane_point_basis(
            geometry, rule_points[p].natural[0], rule_points[p].natural[1],
            shape, dshape, &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(t1, 0, sizeof(t1));
        memset(t2, 0, sizeof(t2));
        for (i = 0; i < geometry->node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                t1[a] += dshape[i][0] * x_local[i][a];
                t2[a] += dshape[i][1] * x_local[i][a];
            }
        }
        strain[0] = 0.5 * (t1[0] * t1[0] + t1[1] * t1[1] +
                           t1[2] * t1[2] - 1.0);
        strain[1] = 0.5 * (t2[0] * t2[0] + t2[1] * t2[1] +
                           t2[2] * t2[2] - 1.0);
        strain[2] = t1[0] * t2[0] + t1[1] * t2[1] + t1[2] * t2[2];
        delta_temperature = 0.0;
        if (nodal_temperature_change != NULL) {
            for (i = 0; i < geometry->node_count; ++i) {
                delta_temperature +=
                    shape[i] * nodal_temperature_change[i];
            }
        }
        status = ccx_membrane_thermal_strain(cache->material,
                                             delta_temperature, thermal,
                                             error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < 3; ++i) {
            mechanical[i] = strain[i] - thermal[i];
        }
        for (i = 0; i < 3; ++i) {
            stress[i] = 0.0;
            for (j = 0; j < 3; ++j) {
                stress[i] += dmatrix[i][j] * mechanical[j];
            }
        }
        memset(bmatrix, 0, 3 * (size_t)CCX_MAX_ELEMENT_DOFS * sizeof(**bmatrix));
        for (i = 0; i < geometry->node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                int column = i * 3 + a;
                bmatrix[0][column] = dshape[i][0] * t1[a];
                bmatrix[1][column] = dshape[i][1] * t2[a];
                bmatrix[2][column] = dshape[i][0] * t2[a] +
                                     dshape[i][1] * t1[a];
            }
        }
        measure = rule_points[p].weight * jacobian * geometry->thickness;
        for (j = 0; j < dof_count; ++j) {
            for (i = 0; i < 3; ++i) {
                local_f[j] += bmatrix[i][j] * stress[i] * measure;
            }
        }
        if (k_local != NULL) {
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    double value = 0.0;
                    for (a = 0; a < 3; ++a) {
                        for (b = 0; b < 3; ++b) {
                            value += bmatrix[a][i] * dmatrix[a][b] *
                                     bmatrix[b][j];
                        }
                    }
                    local_k[(size_t)i * (size_t)dof_count + (size_t)j] +=
                        value * measure;
                }
            }
            for (i = 0; i < geometry->node_count; ++i) {
                for (j = 0; j < geometry->node_count; ++j) {
                    double scalar =
                        stress[0] * dshape[i][0] * dshape[j][0] +
                        stress[1] * dshape[i][1] * dshape[j][1] +
                        stress[2] * (dshape[i][0] * dshape[j][1] +
                                     dshape[i][1] * dshape[j][0]);
                    double value = scalar * measure;
                    if (value == 0.0) {
                        continue;
                    }
                    for (a = 0; a < 3; ++a) {
                        local_k[(size_t)(i * 3 + a) * (size_t)dof_count +
                                (size_t)(j * 3 + a)] += value;
                    }
                }
            }
        }
        if (points != NULL) {
            memset(local_strain, 0, sizeof(local_strain));
            memset(local_mechanical, 0, sizeof(local_mechanical));
            memset(local_stress, 0, sizeof(local_stress));
            local_strain[0] = strain[0];
            local_strain[1] = strain[1];
            local_strain[3] = strain[2];
            local_stress[0] = stress[0];
            local_stress[1] = stress[1];
            local_stress[3] = stress[2];
            local_mechanical[0] = mechanical[0];
            local_mechanical[1] = mechanical[1];
            local_mechanical[3] = mechanical[2];
            local_mechanical[2] = -thermal[0];
            memset(&points[p], 0, sizeof(points[p]));
            points[p].natural[0] = rule_points[p].natural[0];
            points[p].natural[1] = rule_points[p].natural[1];
            points[p].weight = measure;
            ccx_membrane_transform_result(geometry->axes, local_strain,
                                          points[p].strain, 1);
            ccx_membrane_transform_result(geometry->axes, local_mechanical,
                                          points[p].mechanical_strain, 1);
            ccx_membrane_transform_result(geometry->axes, local_stress,
                                          points[p].stress, 0);
        }
    }
    if (k_local != NULL) {
        max_diagonal = 0.0;
        for (i = 0; i < dof_count; ++i) {
            double value = fabs(local_k[
                (size_t)i * (size_t)dof_count + (size_t)i]);
            if (value > max_diagonal) {
                max_diagonal = value;
            }
        }
        if (max_diagonal > 0.0 && isfinite(max_diagonal)) {
            regularization = 1.0e-12 * max_diagonal;
            for (i = 0; i < dof_count; ++i) {
                local_k[(size_t)i * (size_t)dof_count + (size_t)i] +=
                    regularization;
            }
        }
    }
    ccx_membrane_local_to_global(geometry, local_f, global_f);
    for (i = 0; i < dof_count; ++i) {
        f_local[i] = global_f[i];
    }
    if (k_local != NULL) {
        /*
         * 局部与整体自由度变换矩阵仅由节点局部坐标轴构成，与薄膜刚度
         * 变换相同，但此处自由度长度为 3*node_count，直接逐块变换。
         */
        double transform[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        double middle[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
        int q;
        int r;
        int s;
        memset(transform, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*transform));
        for (i = 0; i < geometry->node_count; ++i) {
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    transform[(size_t)(i * 3 + a) * (size_t)dof_count +
                              (size_t)(i * 3 + b)] = geometry->axes[a][b];
                }
            }
        }
        memset(middle, 0, sizeof(middle));
        for (q = 0; q < dof_count; ++q) {
            for (r = 0; r < dof_count; ++r) {
                double value = 0.0;
                for (s = 0; s < dof_count; ++s) {
                    value += local_k[(size_t)q * (size_t)dof_count +
                                     (size_t)s] *
                             transform[(size_t)s * (size_t)dof_count +
                                       (size_t)r];
                }
                middle[(size_t)q * (size_t)dof_count + (size_t)r] = value;
            }
        }
        memset(global_k, 0, sizeof(global_k));
        for (q = 0; q < dof_count; ++q) {
            for (r = 0; r < dof_count; ++r) {
                double value = 0.0;
                for (s = 0; s < dof_count; ++s) {
                    value += transform[(size_t)s * (size_t)dof_count +
                                       (size_t)q] *
                             middle[(size_t)s * (size_t)dof_count +
                                    (size_t)r];
                }
                global_k[(size_t)q * (size_t)dof_count + (size_t)r] = value;
            }
        }
        memcpy(k_local, global_k,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    if (points != NULL && point_count != NULL) {
        *point_count = rule_count;
    }
    (void)time_increment;
    (void)step_time;
    return CCX_OK;
}
