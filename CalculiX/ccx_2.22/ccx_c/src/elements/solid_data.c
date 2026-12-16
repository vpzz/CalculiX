/*
 * 实体单元：模块内部共享常量表。
 */

#include "solid_internal.h"

/*
 * 三类单元完全积分规则。
 * 二维三角形权重对应参考三角形面积 0.5，四边形为 [-1,1]^2；
 * 三维四面体权重对应参考四面体体积 1/6，六面体为 [-1,1]^3。
 */
const CcxQuadraturePoint tri1_rule_points[] = {
    {{1.0 / 3.0, 1.0 / 3.0, 0.0}, 0.5}
};

const CcxQuadraturePoint tri3_rule_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
};

const CcxQuadraturePoint wedge6_rule_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, -0.5773502691896258}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, -0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, -0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 1.0 / 6.0, 0.5773502691896258}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.5773502691896258}, 1.0 / 6.0}
};

const CcxQuadraturePoint wedge15_rule_points[] = {
    {{0.091576213509771, 0.091576213509771, -0.5773502691896258}, 0.054975871827661},
    {{0.816847572980459, 0.091576213509771, -0.5773502691896258}, 0.054975871827661},
    {{0.091576213509771, 0.816847572980459, -0.5773502691896258}, 0.054975871827661},
    {{0.445948490915965, 0.445948490915965, -0.5773502691896258}, 0.111690794839005},
    {{0.108103018168070, 0.445948490915965, -0.5773502691896258}, 0.111690794839005},
    {{0.445948490915965, 0.108103018168070, -0.5773502691896258}, 0.111690794839005},
    {{0.091576213509771, 0.091576213509771, 0.5773502691896258}, 0.054975871827661},
    {{0.816847572980459, 0.091576213509771, 0.5773502691896258}, 0.054975871827661},
    {{0.091576213509771, 0.816847572980459, 0.5773502691896258}, 0.054975871827661},
    {{0.445948490915965, 0.445948490915965, 0.5773502691896258}, 0.111690794839005},
    {{0.108103018168070, 0.445948490915965, 0.5773502691896258}, 0.111690794839005},
    {{0.445948490915965, 0.108103018168070, 0.5773502691896258}, 0.111690794839005}
};

const CcxQuadraturePoint quad4_rule_points[] = {
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, 0.0}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, 0.0}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, 0.0}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, 0.0}, 1.0}
};

/*
 * 四边形单点减缩积分规则和六面体单点减缩积分规则。
 * 二维参考面积为 4，三维参考体积为 8，积分点位于自然坐标原点。
 */
const CcxQuadraturePoint quad1_rule_points[] = {
    {{0.0, 0.0, 0.0}, 4.0}
};

const CcxQuadraturePoint hex1_rule_points[] = {
    {{0.0, 0.0, 0.0}, 8.0}
};

/* 减缩单元用于质量和体力积分的完全积分规则视图。 */
const CcxQuadratureRule quad4_full_rule = {
    (int)(sizeof(quad4_rule_points) / sizeof(quad4_rule_points[0])),
    quad4_rule_points
};

const CcxQuadraturePoint quad8_rule_points[] = {
    {{-ccx_gauss3_point, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer},
    {{0.0, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, 0.0, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center},
    {{0.0, 0.0, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_center},
    {{ccx_gauss3_point, 0.0, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center},
    {{-ccx_gauss3_point, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer},
    {{0.0, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer}
};

/* 八节点四边形（含 CAX8R、CPS8R、CPE8R）质量和体力积分的 3x3 完全积分规则视图。 */
const CcxQuadratureRule quad8_full_rule = {
    (int)(sizeof(quad8_rule_points) / sizeof(quad8_rule_points[0])),
    quad8_rule_points
};

const CcxQuadraturePoint tet1_rule_points[] = {
    {{0.25, 0.25, 0.25}, 1.0 / 6.0}
};

const CcxQuadraturePoint tet4_rule_points[] = {
    {{ccx_tet10_b, ccx_tet10_b, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_a, ccx_tet10_b, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_b, ccx_tet10_a, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_b, ccx_tet10_b, ccx_tet10_a}, 1.0 / 24.0}
};

const CcxQuadraturePoint hex8_rule_points[] = {
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0}
};

const CcxQuadratureRule hex8_full_rule = {
    (int)(sizeof(hex8_rule_points) / sizeof(hex8_rule_points[0])),
    hex8_rule_points
};

const CcxQuadraturePoint hex20_rule_points[] = {
    {{-ccx_gauss3_point, -ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{0.0, -ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, -ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, 0.0, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{0.0, 0.0, -ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, 0.0, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{0.0, ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, ccx_gauss3_point, -ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{0.0, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{ccx_gauss3_point, -ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{-ccx_gauss3_point, 0.0, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_center},
    {{0.0, 0.0, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_center *
         ccx_gauss3_weight_center},
    {{ccx_gauss3_point, 0.0, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_center},
    {{-ccx_gauss3_point, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{0.0, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{ccx_gauss3_point, ccx_gauss3_point, 0.0},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_center},
    {{-ccx_gauss3_point, -ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{0.0, -ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, -ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, 0.0, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{0.0, 0.0, ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, 0.0, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_center *
         ccx_gauss3_weight_outer},
    {{-ccx_gauss3_point, ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{0.0, ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_center * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer},
    {{ccx_gauss3_point, ccx_gauss3_point, ccx_gauss3_point},
     ccx_gauss3_weight_outer * ccx_gauss3_weight_outer *
         ccx_gauss3_weight_outer}
};

/*
 * 二十节点六面体减缩积分规则：2x2x2 高斯积分，共 8 个积分点。
 * 积分点坐标为 ±1/sqrt(3)，权重均为 1，参考六面体体积为 8。
 */
const CcxQuadraturePoint hex20r_rule_points[] = {
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0}
};

/* 二维三角形、四边形和四面体、六面体的节点自然坐标表。 */
const double tri3_node_natural[3][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
};

const double quad4_node_natural[4][3] = {
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0}
};

const double tri6_node_natural[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};

const double quad8_node_natural[8][3] = {
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0},
    {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}
};

const double tet4_node_natural[4][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
};

const double hex8_node_natural[8][3] = {
    {-1.0, -1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, -1.0}, {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0}, {1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {-1.0, 1.0, 1.0}
};

const double tet10_node_natural[10][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.0, 0.0, 0.5}, {0.5, 0.0, 0.5}, {0.0, 0.5, 0.5}
};

const double hex20_node_natural[20][3] = {
    {-1.0, -1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, -1.0}, {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0}, {1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {-1.0, 1.0, 1.0},
    {0.0, -1.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0}, {-1.0, 0.0, -1.0},
    {0.0, -1.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}, {-1.0, 0.0, 1.0},
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0}
};

const double wedge6_node_natural[6][3] = {
    {0.0, 0.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}
};

const double wedge15_node_natural[15][3] = {
    {0.0, 0.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, -1.0}, {0.5, 0.5, -1.0}, {0.0, 0.5, -1.0},
    {0.5, 0.0, 1.0}, {0.5, 0.5, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
};
