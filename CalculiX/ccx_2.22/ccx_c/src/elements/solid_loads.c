/*
 * 实体单元：solid_loads 源文件。
 */

#include "solid_internal.h"

/*
 * 返回指定类型指定面的局部节点索引表。
 * info：单元类型信息；face：从 1 开始的边或面编号；indices：输出节点索引；
 * count：输出节点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，编号无效返回 CCX_ERR_INPUT。
 */
static int face_node_indices(const CcxElementTypeInfo *info, int face,
                             int indices[8], int *count, CcxError *error)
{
    static const int tri3_faces[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    static const int tri6_faces[3][3] = {{0, 1, 3}, {1, 2, 4}, {2, 0, 5}};
    static const int quad4_faces[4][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}};
    static const int quad8_faces[4][3] = {{0, 1, 4}, {1, 2, 5}, {2, 3, 6}, {3, 0, 7}};
    static const int tet4_faces[4][3] = {
        {0, 2, 1}, {0, 1, 3}, {1, 2, 3}, {0, 3, 2}
    };
    static const int tet10_faces[4][6] = {
        {0, 2, 1, 6, 5, 4}, {0, 1, 3, 4, 8, 7},
        {1, 2, 3, 5, 9, 8}, {0, 3, 2, 7, 9, 6}
    };
    static const int hex8_faces[6][4] = {
        {3, 2, 1, 0}, {4, 5, 6, 7}, {0, 1, 5, 4},
        {1, 2, 6, 5}, {2, 3, 7, 6}, {3, 0, 4, 7}
    };
    static const int hex20_faces[6][8] = {
        {3, 2, 1, 0, 10, 9, 8, 11},
        {4, 5, 6, 7, 12, 13, 14, 15},
        {0, 1, 5, 4, 8, 17, 12, 16},
        {1, 2, 6, 5, 9, 18, 13, 17},
        {2, 3, 7, 6, 10, 19, 14, 18},
        {3, 0, 4, 7, 11, 16, 15, 19}
    };
    static const int wedge6_faces[5][4] = {
        {0, 2, 1, -1}, {3, 4, 5, -1}, {0, 1, 4, 3},
        {1, 2, 5, 4}, {2, 0, 3, 5}
    };
    static const int wedge15_faces[5][8] = {
        {0, 2, 1, 8, 7, 6, -1, -1}, {3, 4, 5, 9, 10, 11, -1, -1},
        {0, 1, 4, 3, 6, 13, 9, 12}, {1, 2, 5, 4, 7, 14, 10, 13},
        {2, 0, 3, 5, 8, 12, 11, 14}
    };
    int i;

    if (face < 1 || face > info->face_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "压力面编号无效：%d", face);
        return error->code;
    }
    *count = info->face_node_count;
    switch (info->family) {
    case CCX_SHAPE_TRI3:
        for (i = 0; i < *count; ++i) {
            indices[i] = tri3_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_TRI6:
        for (i = 0; i < *count; ++i) {
            indices[i] = tri6_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_QUAD4:
        for (i = 0; i < *count; ++i) {
            indices[i] = quad4_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_QUAD8:
        for (i = 0; i < *count; ++i) {
            indices[i] = quad8_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_TET4:
        for (i = 0; i < *count; ++i) {
            indices[i] = tet4_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_TET10:
        for (i = 0; i < *count; ++i) {
            indices[i] = tet10_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_HEX8:
        for (i = 0; i < *count; ++i) {
            indices[i] = hex8_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_HEX20:
        for (i = 0; i < *count; ++i) {
            indices[i] = hex20_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_WEDGE6:
        *count = (face <= 2) ? 3 : 4;
        for (i = 0; i < *count; ++i) {
            indices[i] = wedge6_faces[face - 1][i];
        }
        break;
    case CCX_SHAPE_WEDGE15:
        *count = (face <= 2) ? 6 : 8;
        for (i = 0; i < *count; ++i) {
            indices[i] = wedge15_faces[face - 1][i];
        }
        break;
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "该单元类型没有压力面");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 计算边或面压力对应的单元等效节点力，正压力沿外法线反向作用。
 * geometry：实体单元几何；face：边或面编号；pressure：压力值；
 * load：输出节点力数组，二维长度 2*node_count，三维长度 3*node_count；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_pressure_load(const CcxSolidGeometry *geometry, int face,
                            double pressure, double *load, CcxError *error)
{
    CcxQuadraturePoint surface_points[9];
    static const CcxQuadraturePoint tri_surface_points[3] = {
        {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
        {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
        {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
    };
    int face_indices[8];
    int face_count = 0;
    int face_node_count;
    int i;
    int a;
    int node;
    int status;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][3];
    double line_derivative[CCX_MAX_ELEMENT_NODES];
    double tangent[3];
    double second[3];
    double normal[3];
    double weight;
    double point_thickness;
    int surface_point_count;
    int surface_family_node_count;
    CcxShapeFamily surface_family;
    double r;
    double s;
    double point_radius;

    if (geometry == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "压力载荷输入为空");
        return error->code;
    }
    status = face_node_indices(geometry->info, face, face_indices, &face_count,
                               error);
    if (status != CCX_OK) {
        return status;
    }
    face_node_count = face_count;
    if (geometry->dimension == 2) {
        memset(load, 0, (size_t)geometry->node_count * 2 * sizeof(*load));
        if (face_node_count == 2) {
            static const CcxQuadraturePoint line2_points[2] = {
                {{-ccx_inv_sqrt3, 0.0, 0.0}, 1.0},
                {{ccx_inv_sqrt3, 0.0, 0.0}, 1.0}
            };
            surface_points[0] = line2_points[0];
            surface_points[1] = line2_points[1];
            surface_point_count = 2;
        } else {
            static const CcxQuadraturePoint line3_points[3] = {
                {{-ccx_gauss3_point, 0.0, 0.0}, ccx_gauss3_weight_outer},
                {{0.0, 0.0, 0.0}, ccx_gauss3_weight_center},
                {{ccx_gauss3_point, 0.0, 0.0}, ccx_gauss3_weight_outer}
            };
            surface_points[0] = line3_points[0];
            surface_points[1] = line3_points[1];
            surface_points[2] = line3_points[2];
            surface_point_count = 3;
        }
        for (a = 0; a < surface_point_count; ++a) {
            r = surface_points[a].natural[0];
            shape_function_line(face_node_count, r, shape, line_derivative);
            tangent[0] = 0.0;
            tangent[1] = 0.0;
            for (i = 0; i < face_node_count; ++i) {
                node = face_indices[i];
                tangent[0] += line_derivative[i] *
                              geometry->node_coordinates[node][0];
                tangent[1] += line_derivative[i] *
                              geometry->node_coordinates[node][1];
            }
            normal[0] = tangent[1];
            normal[1] = -tangent[0];
            if (ccx_element_type_is_axisymmetric(geometry->type)) {
                point_radius = 0.0;
                for (i = 0; i < face_node_count; ++i) {
                    point_radius +=
                        shape[i] *
                        geometry->node_coordinates[face_indices[i]][0];
                }
                if (!(point_radius > 0.0) || !isfinite(point_radius)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴对称单元压力积分半径必须为正");
                    return error->code;
                }
                weight = surface_points[a].weight * 2.0 * ccx_pi *
                         point_radius;
            } else {
                if (geometry->variable_thickness) {
                    point_thickness = 0.0;
                    for (i = 0; i < face_node_count; ++i) {
                        point_thickness +=
                            shape[i] *
                            geometry->node_thickness[face_indices[i]];
                    }
                    if (!(point_thickness > 0.0) ||
                        !isfinite(point_thickness)) {
                        ccx_error_set(
                            error, CCX_ERR_MODEL, 0,
                            "二维实体压力边积分点插值厚度必须为正的有限数");
                        return error->code;
                    }
                } else {
                    point_thickness = geometry->thickness;
                }
                weight = surface_points[a].weight * point_thickness;
            }
            for (i = 0; i < face_node_count; ++i) {
                node = face_indices[i];
                load[node * 2] -= pressure * shape[i] * normal[0] * weight;
                load[node * 2 + 1] -= pressure * shape[i] * normal[1] * weight;
            }
        }
        return CCX_OK;
    }

    memset(load, 0, (size_t)geometry->node_count * 3 * sizeof(*load));
    switch (face_node_count) {
    case 3:
        surface_family = CCX_SHAPE_TRI3;
        for (a = 0; a < 3; ++a) {
            surface_points[a] = tri_surface_points[a];
        }
        surface_point_count = 3;
        break;
    case 6:
        surface_family = CCX_SHAPE_TRI6;
        for (a = 0; a < 3; ++a) {
            surface_points[a] = tri_surface_points[a];
        }
        surface_point_count = 3;
        break;
    case 4:
        surface_family = CCX_SHAPE_QUAD4;
        for (a = 0; a < 4; ++a) {
            surface_points[a] = quad4_rule_points[a];
        }
        surface_point_count = 4;
        break;
    case 8:
        surface_family = CCX_SHAPE_QUAD8;
        for (a = 0; a < 9; ++a) {
            surface_points[a] = quad8_rule_points[a];
        }
        surface_point_count = 9;
        break;
    default:
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "压力面节点数量无效");
        return error->code;
    }
    surface_family_node_count = face_node_count;
    for (a = 0; a < surface_point_count; ++a) {
        r = surface_points[a].natural[0];
        s = surface_points[a].natural[1];
        shape_function_2d(surface_family, surface_family_node_count, r, s,
                          shape, dshape);
        tangent[0] = 0.0;
        tangent[1] = 0.0;
        tangent[2] = 0.0;
        second[0] = 0.0;
        second[1] = 0.0;
        second[2] = 0.0;
        for (i = 0; i < face_node_count; ++i) {
            node = face_indices[i];
            for (int component = 0; component < 3; ++component) {
                tangent[component] +=
                    dshape[i][0] *
                    geometry->node_coordinates[node][component];
                second[component] +=
                    dshape[i][1] *
                    geometry->node_coordinates[node][component];
            }
        }
        normal[0] = tangent[1] * second[2] - tangent[2] * second[1];
        normal[1] = tangent[2] * second[0] - tangent[0] * second[2];
        normal[2] = tangent[0] * second[1] - tangent[1] * second[0];
        weight = surface_points[a].weight;
        for (i = 0; i < face_node_count; ++i) {
            node = face_indices[i];
            load[node * 3] -= pressure * shape[i] * normal[0] * weight;
            load[node * 3 + 1] -= pressure * shape[i] * normal[1] * weight;
            load[node * 3 + 2] -= pressure * shape[i] * normal[2] * weight;
        }
    }
    return CCX_OK;
}

/*
 * 计算随动压力在变形后表面上的等效节点力及一致载荷切线。
 * geometry：实体单元参考几何；nodal_displacement：当前节点局部位移数组，
 * 长度 node_count*dof_per_node，可为 NULL 表示零位移；face：边或面编号；
 * pressure：压力值（力/当前面积）；load：输出节点力，二维长度
 * 2*node_count，三维长度 3*node_count；stiffness：可选输出切线矩阵，
 * 行主序 local_dof_count x local_dof_count，等于 -df_ext/du 并加入总切线；
 * symmetrize_stiffness：非零时把切线对称化为 (K+K^T)/2；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或输入无效返回相应错误码。
 * 力方向为压力沿变形后外法向反向作用，与参考构型压力符号约定一致；
 * 二维平面应变/应力按参考或节点插值厚度积分，轴对称按当前半径 2*pi*r 积分。
 */
int ccx_solid_pressure_load_follower(
    const CcxSolidGeometry *geometry, const double *nodal_displacement,
    int face, double pressure, double *load, double *stiffness,
    int symmetrize_stiffness, CcxError *error)
{
    CcxQuadraturePoint surface_points[9];
    static const CcxQuadraturePoint tri_surface_points[3] = {
        {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
        {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
        {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
    };
    static const CcxQuadraturePoint line2_points[2] = {
        {{-ccx_inv_sqrt3, 0.0, 0.0}, 1.0},
        {{ccx_inv_sqrt3, 0.0, 0.0}, 1.0}
    };
    static const CcxQuadraturePoint line3_points[3] = {
        {{-ccx_gauss3_point, 0.0, 0.0}, ccx_gauss3_weight_outer},
        {{0.0, 0.0, 0.0}, ccx_gauss3_weight_center},
        {{ccx_gauss3_point, 0.0, 0.0}, ccx_gauss3_weight_outer}
    };
    int face_indices[8];
    int face_count = 0;
    int face_node_count;
    int local_dof_count;
    int surface_point_count = 0;
    int surface_family_node_count;
    CcxShapeFamily surface_family = CCX_SHAPE_TRI3;
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][3];
    double line_derivative[CCX_MAX_ELEMENT_NODES];
    double current[8][3];
    double tangent[3];
    double second[3];
    double normal[3];
    double weight;
    double point_thickness;
    double point_radius;
    double r;
    double s;
    int i;
    int j;
    int m;
    int a;
    int status;

    if (geometry == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "随动压力载荷输入为空");
        return error->code;
    }
    status = face_node_indices(geometry->info, face, face_indices, &face_count,
                               error);
    if (status != CCX_OK) {
        return status;
    }
    face_node_count = face_count;
    local_dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)local_dof_count * sizeof(*load));
    if (stiffness != NULL) {
        memset(stiffness, 0,
               (size_t)local_dof_count * (size_t)local_dof_count *
                   sizeof(*stiffness));
    }
    for (i = 0; i < face_node_count; ++i) {
        int node = face_indices[i];
        for (j = 0; j < geometry->dof_per_node; ++j) {
            current[i][j] = geometry->node_coordinates[node][j];
            if (nodal_displacement != NULL) {
                current[i][j] +=
                    nodal_displacement[(size_t)node *
                                           (size_t)geometry->dof_per_node +
                                       (size_t)j];
            }
        }
    }
    if (geometry->dimension == 2) {
        int axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);

        if (face_node_count == 2) {
            surface_points[0] = line2_points[0];
            surface_points[1] = line2_points[1];
            surface_point_count = 2;
        } else if (face_node_count == 3) {
            surface_points[0] = line3_points[0];
            surface_points[1] = line3_points[1];
            surface_points[2] = line3_points[2];
            surface_point_count = 3;
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维实体压力边节点数量无效");
            return error->code;
        }
        for (a = 0; a < surface_point_count; ++a) {
            double measure;
            double dmeasure = 0.0;
            double normal_component[2];

            r = surface_points[a].natural[0];
            shape_function_line(face_node_count, r, shape, line_derivative);
            tangent[0] = 0.0;
            tangent[1] = 0.0;
            for (i = 0; i < face_node_count; ++i) {
                tangent[0] += line_derivative[i] * current[i][0];
                tangent[1] += line_derivative[i] * current[i][1];
            }
            normal[0] = tangent[1];
            normal[1] = -tangent[0];
            if (axisymmetric) {
                point_radius = 0.0;
                for (i = 0; i < face_node_count; ++i) {
                    point_radius += shape[i] * current[i][0];
                }
                if (!(point_radius > 0.0) || !isfinite(point_radius)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴对称单元随动压力积分半径必须为正");
                    return error->code;
                }
                measure = 2.0 * ccx_pi * point_radius;
            } else {
                if (geometry->variable_thickness) {
                    point_thickness = 0.0;
                    for (i = 0; i < face_node_count; ++i) {
                        point_thickness += shape[i] *
                            geometry->node_thickness[face_indices[i]];
                    }
                    if (!(point_thickness > 0.0) ||
                        !isfinite(point_thickness)) {
                        ccx_error_set(
                            error, CCX_ERR_MODEL, 0,
                            "二维实体压力边积分点插值厚度必须为正的有限数");
                        return error->code;
                    }
                } else {
                    point_thickness = geometry->thickness;
                }
                measure = point_thickness;
            }
            weight = surface_points[a].weight * measure;
            for (i = 0; i < face_node_count; ++i) {
                int node = face_indices[i];
                load[(size_t)node * 2] -=
                    pressure * shape[i] * normal[0] * weight;
                load[(size_t)node * 2 + 1] -=
                    pressure * shape[i] * normal[1] * weight;
            }
            if (stiffness == NULL) {
                continue;
            }
            if (axisymmetric) {
                dmeasure = 2.0 * ccx_pi;
            }
            normal_component[0] = normal[0];
            normal_component[1] = normal[1];
            for (i = 0; i < face_node_count; ++i) {
                int node_a = face_indices[i];
                double base = pressure * shape[i] *
                              surface_points[a].weight;
                for (j = 0; j < face_node_count; ++j) {
                    int node_b = face_indices[j];
                    double dn = line_derivative[j];
                    double dm = axisymmetric ? dmeasure * shape[j] : 0.0;
                    size_t row_x = (size_t)node_a * 2;
                    size_t row_y = row_x + 1;
                    size_t col_x = (size_t)node_b * 2;
                    size_t col_y = col_x + 1;
                    size_t stride = (size_t)local_dof_count;

                    stiffness[row_x * stride + col_x] +=
                        base * (normal_component[0] * dm);
                    stiffness[row_x * stride + col_y] +=
                        base * (dn * measure);
                    stiffness[row_y * stride + col_x] +=
                        base * (-dn * measure + normal_component[1] * dm);
                }
            }
        }
    } else {
        if (face_node_count == 3 || face_node_count == 6) {
            surface_family = (face_node_count == 3) ? CCX_SHAPE_TRI3
                                                    : CCX_SHAPE_TRI6;
            for (a = 0; a < 3; ++a) {
                surface_points[a] = tri_surface_points[a];
            }
            surface_point_count = 3;
        } else if (face_node_count == 4) {
            surface_family = CCX_SHAPE_QUAD4;
            for (a = 0; a < 4; ++a) {
                surface_points[a] = quad4_rule_points[a];
            }
            surface_point_count = 4;
        } else if (face_node_count == 8) {
            surface_family = CCX_SHAPE_QUAD8;
            for (a = 0; a < 9; ++a) {
                surface_points[a] = quad8_rule_points[a];
            }
            surface_point_count = 9;
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "随动压力面节点数量无效");
            return error->code;
        }
        surface_family_node_count = face_node_count;
        for (a = 0; a < surface_point_count; ++a) {
            double cross1[3];
            double cross2[3];

            r = surface_points[a].natural[0];
            s = surface_points[a].natural[1];
            shape_function_2d(surface_family, surface_family_node_count, r, s,
                              shape, dshape);
            tangent[0] = 0.0;
            tangent[1] = 0.0;
            tangent[2] = 0.0;
            second[0] = 0.0;
            second[1] = 0.0;
            second[2] = 0.0;
            for (i = 0; i < face_node_count; ++i) {
                for (j = 0; j < 3; ++j) {
                    tangent[j] += dshape[i][0] * current[i][j];
                    second[j] += dshape[i][1] * current[i][j];
                }
            }
            normal[0] = tangent[1] * second[2] - tangent[2] * second[1];
            normal[1] = tangent[2] * second[0] - tangent[0] * second[2];
            normal[2] = tangent[0] * second[1] - tangent[1] * second[0];
            weight = surface_points[a].weight;
            for (i = 0; i < face_node_count; ++i) {
                int node = face_indices[i];
                load[(size_t)node * 3] -=
                    pressure * shape[i] * normal[0] * weight;
                load[(size_t)node * 3 + 1] -=
                    pressure * shape[i] * normal[1] * weight;
                load[(size_t)node * 3 + 2] -=
                    pressure * shape[i] * normal[2] * weight;
            }
            if (stiffness == NULL) {
                continue;
            }
            for (m = 0; m < 3; ++m) {
                if (m == 0) {
                    cross1[0] = 0.0;
                    cross1[1] = -second[2];
                    cross1[2] = second[1];
                    cross2[0] = 0.0;
                    cross2[1] = tangent[2];
                    cross2[2] = -tangent[1];
                } else if (m == 1) {
                    cross1[0] = second[2];
                    cross1[1] = 0.0;
                    cross1[2] = -second[0];
                    cross2[0] = -tangent[2];
                    cross2[1] = 0.0;
                    cross2[2] = tangent[0];
                } else {
                    cross1[0] = -second[1];
                    cross1[1] = second[0];
                    cross1[2] = 0.0;
                    cross2[0] = tangent[1];
                    cross2[1] = -tangent[0];
                    cross2[2] = 0.0;
                }
                for (i = 0; i < face_node_count; ++i) {
                    int node_a = face_indices[i];
                    double base = pressure * shape[i] * weight;
                    for (j = 0; j < face_node_count; ++j) {
                        int node_b = face_indices[j];
                        double dnr = dshape[j][0];
                        double dns = dshape[j][1];
                        for (int component = 0; component < 3;
                             ++component) {
                            double d_jacobian =
                                dnr * cross1[component] +
                                dns * cross2[component];
                            size_t row =
                                (size_t)node_a * 3 + (size_t)component;
                            size_t col = (size_t)node_b * 3 + (size_t)m;
                            stiffness[row * (size_t)local_dof_count + col] +=
                                base * d_jacobian;
                        }
                    }
                }
            }
        }
    }
    if (stiffness != NULL && symmetrize_stiffness) {
        size_t count = (size_t)local_dof_count;
        size_t row;
        size_t col;

        for (row = 0; row < count; ++row) {
            for (col = row + 1; col < count; ++col) {
                double average =
                    0.5 * (stiffness[row * count + col] +
                           stiffness[col * count + row]);
                stiffness[row * count + col] = average;
                stiffness[col * count + row] = average;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算重力体力对应的单元等效节点力。
 * geometry：实体单元几何；density：质量密度；acceleration：重力加速度向量；
 * load：输出节点力数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_body_load(const CcxSolidGeometry *geometry, double density,
                        const double acceleration[3], double *load,
                        CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double volume_weight;
    int dof_count;
    int point;
    int node;
    int a;
    int status;

    if (geometry == NULL || load == NULL || acceleration == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "体力载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "体力载荷需要正的材料密度");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    rule = solid_load_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        volume_weight *= density;
        for (node = 0; node < geometry->node_count; ++node) {
            if (geometry->dimension == 2) {
                for (a = 0; a < 2; ++a) {
                    load[node * 2 + a] += shape.shape[node] *
                                          acceleration[a] * volume_weight;
                }
            } else {
                for (a = 0; a < 3; ++a) {
                    load[node * 3 + a] += shape.shape[node] *
                                          acceleration[a] * volume_weight;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算离心体力对应的实体单元一致等效节点力。
 * geometry：实体单元几何（参考构型）；density：质量密度；
 * omega_squared：角速度平方 ω²；center：旋转轴上参考点；
 * axis：旋转轴方向向量，函数内部归一化；load：输出节点力数组；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，输入、密度、ω²、轴向或二维轴限制无效返回错误码。
 * 体力密度为 ρ*ω²*r_perp，其中 r_perp=(x-center)-((x-center)·a)a；
 * 积分规则与质量/重力一致，平面单元乘厚度，轴对称单元乘 2*pi*r 且只作用径向
 * 自由度。函数不修改几何对象。
 */
int ccx_solid_centrifugal_load(const CcxSolidGeometry *geometry,
                               double density, double omega_squared,
                               const double center[3], const double axis[3],
                               double *load, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double volume_weight;
    double normalized[3];
    double norm;
    double point[3];
    double relative[3];
    double projection;
    double body_force[3];
    int axisymmetric;
    int dof_count;
    int point_index;
    int node;
    int a;
    int i;
    int status;

    if (geometry == NULL || load == NULL || center == NULL || axis == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "离心体力载荷输入为空");
        return error->code;
    }
    if (!(density > 0.0) || !isfinite(density)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "离心体力载荷需要正的材料密度");
        return error->code;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "离心体力载荷的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i]) || !isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "离心体力载荷的轴上点和轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "离心体力载荷的旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);
    if (geometry->dimension == 2) {
        if (axisymmetric) {
            if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                fabs(normalized[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "轴对称单元离心载荷旋转轴必须平行全局 y 轴");
                return error->code;
            }
            if (fabs(center[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "轴对称单元离心载荷旋转轴必须通过 r=0");
                return error->code;
            }
        } else if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                   fabs(normalized[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "平面单元离心载荷旋转轴必须平行全局 z 轴");
            return error->code;
        }
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    rule = solid_load_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    for (point_index = 0; point_index < rule->point_count; ++point_index) {
        status = ccx_solid_shape_evaluate(geometry,
                                          &rule->points[point_index], &shape,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point_index].weight,
                                           &volume_weight, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            point[a] = 0.0;
        }
        for (node = 0; node < geometry->node_count; ++node) {
            for (a = 0; a < 3; ++a) {
                point[a] += shape.shape[node] *
                            geometry->node_coordinates[node][a];
            }
        }
        projection = 0.0;
        for (a = 0; a < 3; ++a) {
            relative[a] = point[a] - center[a];
            projection += relative[a] * normalized[a];
        }
        for (a = 0; a < 3; ++a) {
            body_force[a] = density * omega_squared *
                            (relative[a] - projection * normalized[a]);
        }
        for (node = 0; node < geometry->node_count; ++node) {
            double shape_value = shape.shape[node];
            if (axisymmetric) {
                load[node * 2] += shape_value * body_force[0] * volume_weight;
            } else if (geometry->dimension == 2) {
                load[node * 2] += shape_value * body_force[0] * volume_weight;
                load[node * 2 + 1] +=
                    shape_value * body_force[1] * volume_weight;
            } else {
                for (a = 0; a < 3; ++a) {
                    load[node * 3 + a] +=
                        shape_value * body_force[a] * volume_weight;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算实体单元积分点的整体坐标热应变向量。
 * geometry：实体几何；material：材料；point_temperature：积分点当前总温度；
 * delta_temperature：积分点当前温度减初始温度；point_coordinates：积分点
 * 整体坐标（圆柱方向旋转与三维材料方向旋转使用）；thermal_strain：输出
 * 六个整体坐标热应变分量；error：错误对象。
 * 返回值：成功返回 CCX_OK；材料缺少膨胀、温度数据无效、二维实体含非零
 * 面外剪热膨胀系数、方向旋转产生非零二维面外剪热应变或方向查询失败返回
 * 相应错误码。
 * 存在矩形、分布或圆柱材料方向且膨胀系数各向异性时把局部材料坐标系
 * 热应变旋转到整体坐标；二维平面/轴对称实体仅允许面内旋转或沿 z/y 轴的
 * 圆柱方向，旋转后仍检查面外剪应变为零；各向同性膨胀不旋转以保持既有
 * 数值不变。
 */
int solid_point_thermal_strain(const CcxSolidGeometry *geometry,
                               const CcxMaterial *material,
                               double point_temperature,
                               double delta_temperature,
                               const double point_coordinates[3],
                               double thermal_strain[6], CcxError *error)
{
    double local_strain[6];
    double axes[9];
    int status;

    if (geometry == NULL || material == NULL || thermal_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体热应变输入为空");
        return error->code;
    }
    status = ccx_elastic_thermal_strain_temperature(
        material, point_temperature, point_temperature - delta_temperature,
        local_strain, error);
    if (status != CCX_OK) {
        return status;
    }
    if (geometry->dimension == 2) {
        if (local_strain[4] != 0.0 || local_strain[5] != 0.0 ||
            ccx_material_expansion_has_out_of_plane_shear(material)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维实体不支持 αxz/αyz 非零的各向异性热膨胀");
            return error->code;
        }
        if (!ccx_material_expansion_is_isotropic(material) &&
            (geometry->material_rotation_defined ||
             geometry->material_cylindrical_defined)) {
            double scale = 1.0;
            int i;

            if (point_coordinates == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "材料方向热应变旋转需要积分点整体坐标");
                return error->code;
            }
            status = ccx_solid_orientation_axes_at(
                geometry, point_coordinates, axes, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_elastic_thermal_strain_rotate(
                local_strain, axes, thermal_strain, error);
            if (status != CCX_OK) {
                return status;
            }
            for (i = 0; i < 6; ++i) {
                if (fabs(thermal_strain[i]) > scale) {
                    scale = fabs(thermal_strain[i]);
                }
            }
            if (fabs(thermal_strain[4]) >
                    1.0e-12 * scale ||
                fabs(thermal_strain[5]) >
                    1.0e-12 * scale) {
                ccx_error_set(
                    error, CCX_ERR_UNSUPPORTED, 0,
                    "二维实体材料方向旋转后的热应变包含非零面外剪切分量");
                return error->code;
            }
            return CCX_OK;
        }
        memcpy(thermal_strain, local_strain, sizeof(local_strain));
        return CCX_OK;
    }
    if (geometry->dimension == 3 &&
        !ccx_material_expansion_is_isotropic(material) &&
        (geometry->material_rotation_defined ||
         geometry->material_cylindrical_defined)) {
        if (point_coordinates == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "材料方向热应变旋转需要积分点整体坐标");
            return error->code;
        }
        status = ccx_solid_orientation_axes_at(geometry, point_coordinates,
                                               axes, error);
        if (status != CCX_OK) {
            return status;
        }
        return ccx_elastic_thermal_strain_rotate(
            local_strain, axes, thermal_strain, error);
    }
    memcpy(thermal_strain, local_strain, sizeof(local_strain));
    return CCX_OK;
}

/*
 * 计算节点温差引起的等效热载荷向量。
 * geometry：实体单元几何；material：含热膨胀系数的材料；
 * nodal_temperature_change：每个节点的当前温度减初始温度数组；
 * load：输出节点力数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_thermal_load(const CcxSolidGeometry *geometry,
                           const CcxMaterial *material,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double d_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double thermal_strain[CCX_SOLID_COMPONENTS];
    double thermal_stress[CCX_SOLID_COMPONENTS];
    double volume_weight;
    double radius = 0.0;
    double point_coordinates[3];
    double delta_temperature;
    int dof_count;
    int point;
    int i;
    int j;
    int k;
    int status;

    if (geometry == NULL || material == NULL || nodal_temperature_change == NULL ||
        load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "温度载荷输入为空");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        delta_temperature = 0.0;
        delta_temperature = solid_point_temperature_values(
            geometry, &shape, point, nodal_temperature_change);
        {
            double point_temperature =
                solid_point_temperature(geometry, &shape, point);
            if (material->expansion_temperature_dependent &&
                !geometry->temperature_defined &&
                delta_temperature != 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "温度相关热膨胀需要设置实体节点温度");
                return error->code;
            }
            solid_point_coordinates(geometry, &shape, point_coordinates);
            status = solid_material_matrix(
                geometry, material, point_temperature, point_coordinates,
                d_matrix, error);
            if (status != CCX_OK) {
                return status;
            }
            status = solid_point_thermal_strain(
                geometry, material, point_temperature, delta_temperature,
                point_coordinates, thermal_strain, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        memset(thermal_stress, 0, sizeof(thermal_stress));
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            for (j = 0; j < CCX_SOLID_COMPONENTS; ++j) {
                thermal_stress[i] +=
                    d_matrix[i * CCX_SOLID_COMPONENTS + j] *
                    thermal_strain[j];
            }
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        build_b_matrix(geometry, &shape, radius, b_matrix);
        for (j = 0; j < dof_count; ++j) {
            for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                load[j] += b_matrix[k][j] * thermal_stress[k] * volume_weight;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算积分点初始塑性应变产生的等效节点载荷 ∫ B^T C ε0 dV。
 * geometry：实体单元几何；material：线弹性材料；point_strain：按积分点
 * 顺序排列的六分量初始塑性应变数组（长度 6*积分点数）；load：输出节点力
 * 数组，函数内先清零；error：错误对象。
 * 返回值：成功返回 CCX_OK；输入无效、单元无积分规则或形状/材料矩阵求值
 * 失败返回相应错误码。
 */
int ccx_solid_initial_strain_load(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *point_strain,
                                  double *load, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double d_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double initial_stress[CCX_SOLID_COMPONENTS];
    double volume_weight;
    double radius = 0.0;
    double point_coordinates[3];
    double point_temperature;
    int dof_count;
    int point;
    int i;
    int j;
    int k;
    int status;

    if (geometry == NULL || material == NULL || point_strain == NULL ||
        load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始塑性应变载荷输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        solid_point_coordinates(geometry, &shape, point_coordinates);
        point_temperature = solid_point_temperature(
            geometry, &shape, point);
        status = solid_material_matrix(geometry, material, point_temperature,
                                       point_coordinates, d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            initial_stress[i] = 0.0;
            for (j = 0; j < CCX_SOLID_COMPONENTS; ++j) {
                initial_stress[i] +=
                    d_matrix[i * CCX_SOLID_COMPONENTS + j] *
                    point_strain[point * CCX_SOLID_COMPONENTS + j];
            }
        }
        build_b_matrix(geometry, &shape, radius, b_matrix);
        for (j = 0; j < dof_count; ++j) {
            for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                load[j] +=
                    b_matrix[k][j] * initial_stress[k] * volume_weight;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算积分点初始残余应力产生的静力右端等效节点载荷
 * -∫ B^T σ0 dV；总应力为 σ = C:ε + σ0，故单元内力为 K u + ∫ B^T σ0 dV，
 * 平衡方程右端需加入负号等效载荷。
 * geometry：三维实体单元几何；point_stress：按积分点顺序排列的六分量初始
 * 应力数组（长度 6*积分点数）；load：输出节点力数组，函数内先清零；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；输入无效、单元无积分规则、非三维几何或形状/
 * 积分测度求值失败返回相应错误码。
 */
int ccx_solid_initial_stress_load(const CcxSolidGeometry *geometry,
                                  const double *point_stress,
                                  double *load, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double volume_weight;
    double radius = 0.0;
    int dof_count;
    int point;
    int j;
    int k;
    int status;

    if (geometry == NULL || point_stress == NULL || load == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始应力载荷输入为空");
        return error->code;
    }
    if (geometry->dimension != 3) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "初始应力载荷仅支持三维实体单元");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(load, 0, (size_t)dof_count * sizeof(*load));
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        build_b_matrix(geometry, &shape, radius, b_matrix);
        for (j = 0; j < dof_count; ++j) {
            for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                load[j] -=
                    b_matrix[k][j] *
                    point_stress[point * CCX_SOLID_COMPONENTS + k] *
                    volume_weight;
            }
        }
    }
    return CCX_OK;
}
