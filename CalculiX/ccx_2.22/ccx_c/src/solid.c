#include "element.h"

#include "material.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_MATRIX_SINGULAR_TOL 1.0e-13
/* 单点减缩积分单元的沙漏控制系数，与沙漏梯度积分共同决定稳定刚度。 */
#define CCX_HOURGLASS_COEFFICIENT 0.01
/* 圆周率常数，用于轴对称单元的体积和表面积分。 */
static const double ccx_pi = 3.14159265358979323846;

/* 一维三角形、四边形和四面体常用常数。 */
static const double ccx_inv_sqrt3 = 0.57735026918962576451;
static const double ccx_gauss3_point = 0.77459666924148337704;
static const double ccx_gauss3_weight_outer = 0.55555555555555555556;
static const double ccx_gauss3_weight_center = 0.88888888888888888889;
static const double ccx_tet10_a = 0.58541019662496845446;
static const double ccx_tet10_b = 0.13819660112501051518;

/*
 * 三类单元完全积分规则。
 * 二维三角形权重对应参考三角形面积 0.5，四边形为 [-1,1]^2；
 * 三维四面体权重对应参考四面体体积 1/6，六面体为 [-1,1]^3。
 */
static const CcxQuadraturePoint tri1_rule_points[] = {
    {{1.0 / 3.0, 1.0 / 3.0, 0.0}, 0.5}
};

static const CcxQuadraturePoint tri3_rule_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
};

static const CcxQuadraturePoint wedge6_rule_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, -0.5773502691896258}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, -0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, -0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 1.0 / 6.0, 0.5773502691896258}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.5773502691896258}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.5773502691896258}, 1.0 / 6.0}
};

static const CcxQuadraturePoint wedge15_rule_points[] = {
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

static const CcxQuadraturePoint quad4_rule_points[] = {
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, 0.0}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, 0.0}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, 0.0}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, 0.0}, 1.0}
};

/*
 * 四边形单点减缩积分规则和六面体单点减缩积分规则。
 * 二维参考面积为 4，三维参考体积为 8，积分点位于自然坐标原点。
 */
static const CcxQuadraturePoint quad1_rule_points[] = {
    {{0.0, 0.0, 0.0}, 4.0}
};

static const CcxQuadraturePoint hex1_rule_points[] = {
    {{0.0, 0.0, 0.0}, 8.0}
};

/* 减缩单元用于质量和体力积分的完全积分规则视图。 */
static const CcxQuadratureRule quad4_full_rule = {
    (int)(sizeof(quad4_rule_points) / sizeof(quad4_rule_points[0])),
    quad4_rule_points
};

static const CcxQuadraturePoint quad8_rule_points[] = {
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

/* 八节点四边形（含 CAX8R）用于质量和体力积分的 3x3 完全积分规则视图。 */
static const CcxQuadratureRule quad8_full_rule = {
    (int)(sizeof(quad8_rule_points) / sizeof(quad8_rule_points[0])),
    quad8_rule_points
};

static const CcxQuadraturePoint tet1_rule_points[] = {
    {{0.25, 0.25, 0.25}, 1.0 / 6.0}
};

static const CcxQuadraturePoint tet4_rule_points[] = {
    {{ccx_tet10_b, ccx_tet10_b, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_a, ccx_tet10_b, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_b, ccx_tet10_a, ccx_tet10_b}, 1.0 / 24.0},
    {{ccx_tet10_b, ccx_tet10_b, ccx_tet10_a}, 1.0 / 24.0}
};

static const CcxQuadraturePoint hex8_rule_points[] = {
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, -ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, -ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0},
    {{-ccx_inv_sqrt3, ccx_inv_sqrt3, ccx_inv_sqrt3}, 1.0}
};

static const CcxQuadratureRule hex8_full_rule = {
    (int)(sizeof(hex8_rule_points) / sizeof(hex8_rule_points[0])),
    hex8_rule_points
};

static const CcxQuadraturePoint hex20_rule_points[] = {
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
static const CcxQuadraturePoint hex20r_rule_points[] = {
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
static const double tri3_node_natural[3][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
};
static const double quad4_node_natural[4][3] = {
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0}
};
static const double tri6_node_natural[6][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0}
};
static const double quad8_node_natural[8][3] = {
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0},
    {0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {-1.0, 0.0, 0.0}
};
static const double tet4_node_natural[4][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}
};
static const double hex8_node_natural[8][3] = {
    {-1.0, -1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, -1.0}, {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0}, {1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {-1.0, 1.0, 1.0}
};
static const double tet10_node_natural[10][3] = {
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0},
    {0.5, 0.0, 0.0}, {0.5, 0.5, 0.0}, {0.0, 0.5, 0.0},
    {0.0, 0.0, 0.5}, {0.5, 0.0, 0.5}, {0.0, 0.5, 0.5}
};
static const double hex20_node_natural[20][3] = {
    {-1.0, -1.0, -1.0}, {1.0, -1.0, -1.0}, {1.0, 1.0, -1.0}, {-1.0, 1.0, -1.0},
    {-1.0, -1.0, 1.0}, {1.0, -1.0, 1.0}, {1.0, 1.0, 1.0}, {-1.0, 1.0, 1.0},
    {0.0, -1.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0}, {-1.0, 0.0, -1.0},
    {0.0, -1.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}, {-1.0, 0.0, 1.0},
    {-1.0, -1.0, 0.0}, {1.0, -1.0, 0.0}, {1.0, 1.0, 0.0}, {-1.0, 1.0, 0.0}
};
static const double wedge6_node_natural[6][3] = {
    {0.0, 0.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0}
};
static const double wedge15_node_natural[15][3] = {
    {0.0, 0.0, -1.0}, {1.0, 0.0, -1.0}, {0.0, 1.0, -1.0},
    {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0}, {0.0, 1.0, 1.0},
    {0.5, 0.0, -1.0}, {0.5, 0.5, -1.0}, {0.0, 0.5, -1.0},
    {0.5, 0.0, 1.0}, {0.5, 0.5, 1.0}, {0.0, 0.5, 1.0},
    {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}
};

/*
 * 返回单元类型对应的静态积分规则。
 * type：单元类型。
 * 返回值：支持的实体单元返回规则视图；桁架返回单点规则；无效类型返回 NULL。
 */
const CcxQuadratureRule *ccx_solid_quadrature(CcxElementType type)
{
    static const CcxQuadratureRule truss_rule = {
        1, tri1_rule_points
    };
    static const CcxQuadratureRule tri1_rule = {
        (int)(sizeof(tri1_rule_points) / sizeof(tri1_rule_points[0])),
        tri1_rule_points
    };
    static const CcxQuadratureRule tri3_rule = {
        (int)(sizeof(tri3_rule_points) / sizeof(tri3_rule_points[0])),
        tri3_rule_points
    };
    static const CcxQuadratureRule quad4_rule = {
        (int)(sizeof(quad4_rule_points) / sizeof(quad4_rule_points[0])),
        quad4_rule_points
    };
    static const CcxQuadratureRule quad1_rule = {
        (int)(sizeof(quad1_rule_points) / sizeof(quad1_rule_points[0])),
        quad1_rule_points
    };
    static const CcxQuadratureRule quad8_rule = {
        (int)(sizeof(quad8_rule_points) / sizeof(quad8_rule_points[0])),
        quad8_rule_points
    };
    static const CcxQuadratureRule tet1_rule = {
        (int)(sizeof(tet1_rule_points) / sizeof(tet1_rule_points[0])),
        tet1_rule_points
    };
    static const CcxQuadratureRule tet4_rule = {
        (int)(sizeof(tet4_rule_points) / sizeof(tet4_rule_points[0])),
        tet4_rule_points
    };
    static const CcxQuadratureRule hex8_rule = {
        (int)(sizeof(hex8_rule_points) / sizeof(hex8_rule_points[0])),
        hex8_rule_points
    };
    static const CcxQuadratureRule hex1_rule = {
        (int)(sizeof(hex1_rule_points) / sizeof(hex1_rule_points[0])),
        hex1_rule_points
    };
    static const CcxQuadratureRule hex20_rule = {
        (int)(sizeof(hex20_rule_points) / sizeof(hex20_rule_points[0])),
        hex20_rule_points
    };
    static const CcxQuadratureRule hex20r_rule = {
        (int)(sizeof(hex20r_rule_points) / sizeof(hex20r_rule_points[0])),
        hex20r_rule_points
    };
    static const CcxQuadratureRule wedge6_rule = {
        (int)(sizeof(wedge6_rule_points) / sizeof(wedge6_rule_points[0])),
        wedge6_rule_points
    };
    static const CcxQuadratureRule wedge15_rule = {
        (int)(sizeof(wedge15_rule_points) / sizeof(wedge15_rule_points[0])),
        wedge15_rule_points
    };

    switch (type) {
    case CCX_ELEMENT_T3D2:
        return &truss_rule;
    case CCX_ELEMENT_CPS3:
    case CCX_ELEMENT_CPE3:
        return &tri1_rule;
    case CCX_ELEMENT_CPS6:
    case CCX_ELEMENT_CPE6:
    case CCX_ELEMENT_CAX6:
        return &tri3_rule;
    case CCX_ELEMENT_CAX3:
        return &tri3_rule;
    case CCX_ELEMENT_CPS4:
    case CCX_ELEMENT_CPE4:
    case CCX_ELEMENT_CAX4:
        return &quad4_rule;
    case CCX_ELEMENT_CPS4R:
    case CCX_ELEMENT_CPE4R:
    case CCX_ELEMENT_CAX4R:
        return &quad1_rule;
    case CCX_ELEMENT_CPS8:
    case CCX_ELEMENT_CPE8:
    case CCX_ELEMENT_CAX8:
        return &quad8_rule;
    case CCX_ELEMENT_CAX8R:
        return &quad4_rule;
    case CCX_ELEMENT_C3D4:
        return &tet1_rule;
    case CCX_ELEMENT_C3D10:
        return &tet4_rule;
    case CCX_ELEMENT_C3D8:
        return &hex8_rule;
    case CCX_ELEMENT_C3D8R:
        return &hex1_rule;
    case CCX_ELEMENT_C3D20:
        return &hex20_rule;
    case CCX_ELEMENT_C3D20R:
        return &hex20r_rule;
    case CCX_ELEMENT_C3D6:
        return &wedge6_rule;
    case CCX_ELEMENT_C3D15:
        return &wedge15_rule;
    default:
        return NULL;
    }
}

/*
 * 判断单元类型是否为采用单点减缩积分和沙漏控制的实体单元。
 * type：单元类型。
 * 返回值：是减缩积分实体单元返回 1，否则返回 0。
 */
static int solid_is_reduced_one_point(CcxElementType type)
{
    return type == CCX_ELEMENT_CPS4R || type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_C3D8R || type == CCX_ELEMENT_CAX4R;
}

/*
 * 判断二维实体单元类型是否按平面应变矩阵计算。
 * type：单元类型。
 * 返回值：平面应变类型返回 1，平面应力类型或非二维类型返回 0。
 */
static int solid_plane_strain_type(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R || type == CCX_ELEMENT_CPE6 ||
           type == CCX_ELEMENT_CPE8;
}

/*
 * 返回用于质量矩阵和体力载荷积分的规则。
 * type：单元类型。减缩积分四节点四边形和八节点六面体的质量与体力使用
 * 完全积分，使单元体积、总质量和总重力载荷保持精确；其他类型沿用其标准规则。
 * 轴对称 CAX4R 的质量和体力使用 2x2 完全积分，CAX8R 使用 3x3 完全积分；
 * 返回值：积分规则只读视图，无效类型返回 NULL。
 */
static const CcxQuadratureRule *solid_load_quadrature(CcxElementType type)
{
    if (type == CCX_ELEMENT_CPS4R || type == CCX_ELEMENT_CPE4R ||
        type == CCX_ELEMENT_CAX4R) {
        return &quad4_full_rule;
    }
    if (type == CCX_ELEMENT_CAX8R) {
        return &quad8_full_rule;
    }
    if (type == CCX_ELEMENT_C3D8R) {
        return &hex8_full_rule;
    }
    return ccx_solid_quadrature(type);
}

/*
 * 计算积分点的轴对称半径和体积权重。
 * geometry：实体单元几何；shape：当前积分点形状函数；rule_weight：积分规则
 * 权重；volume_weight：输出体积（二维为面积乘厚度或 2*pi*r）权重；radius：输出
 * 轴对称半径，非轴对称单元或调用方不需要时可为 NULL；error：错误对象。
 * 轴对称单元以节点 x 坐标为径向坐标、y 坐标为轴向坐标，体积权重为
 * rule_weight*jacobian_det*2*pi*r；其他二维单元乘厚度，三维单元不附加因子。
 * 返回值：成功返回 CCX_OK，轴对称半径非正或非有限返回 CCX_ERR_MODEL。
 */
static int solid_integration_measure(const CcxSolidGeometry *geometry,
                                     const CcxSolidShape *shape,
                                     double rule_weight,
                                     double *volume_weight, double *radius,
                                     CcxError *error)
{
    double point_radius = 0.0;
    int i;

    if (ccx_element_type_is_axisymmetric(geometry->type)) {
        for (i = 0; i < geometry->node_count; ++i) {
            point_radius += shape->shape[i] * geometry->node_coordinates[i][0];
        }
        if (!(point_radius > 0.0) || !isfinite(point_radius)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "轴对称单元积分点半径必须为正");
            return error->code;
        }
        *volume_weight = rule_weight * shape->jacobian_det * 2.0 * ccx_pi *
                         point_radius;
    } else {
        *volume_weight = rule_weight * shape->jacobian_det;
        if (geometry->dimension == 2) {
            *volume_weight *= geometry->thickness;
        }
    }
    if (radius != NULL) {
        *radius = point_radius;
    }
    return CCX_OK;
}

/*
 * 按实体单元类型形成线弹性本构矩阵。
 * geometry：实体几何，轴对称单元使用完整三维各向同性矩阵并把 z 分量作为环向；
 * material：线弹性材料；d_matrix：输出 6x6 扁平矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料或维数无效返回相应错误码。
 */
static int solid_material_matrix(const CcxSolidGeometry *geometry,
                                 const CcxMaterial *material,
                                 double temperature,
                                 double d_matrix[36], CcxError *error)
{
    int dimension = ccx_element_type_is_axisymmetric(geometry->type)
                        ? 3
                        : geometry->dimension;

    return ccx_elastic_solid_matrix_temperature(
        material, temperature, dimension,
        solid_plane_strain_type(geometry->type), d_matrix, error);
}

/*
 * 按形函数插值实体单元积分点的总温度。
 * geometry：实体单元几何；shape：当前积分点形状函数。
 * 返回值：几何未设置节点温度时返回 0，否则返回各节点温度的形状函数加权和。
 */
static double solid_point_temperature(const CcxSolidGeometry *geometry,
                                      const CcxSolidShape *shape)
{
    double temperature = 0.0;
    int i;

    if (!geometry->temperature_defined) {
        return 0.0;
    }
    for (i = 0; i < geometry->node_count; ++i) {
        temperature += shape->shape[i] * geometry->node_temperature[i];
    }
    return temperature;
}

/*
 * 计算沙漏稳定刚度所用的剪切模量。
 * material：材料对象；shear：输出剪切模量；error：错误对象。
 * 线弹性材料按 E/(2(1+nu)) 计算；超弹性材料按各模型初始小应变剪切模量计算。
 * 返回值：成功返回 CCX_OK，参数无效返回相应错误码。
 */
static int solid_hourglass_shear_modulus(const CcxMaterial *material,
                                         double *shear, CcxError *error)
{
    double value = 0.0;
    int k;

    if (material == NULL || shear == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏控制输入为空");
        return error->code;
    }
    if (material->elastic_defined) {
        if (!(material->young > 0.0) || !isfinite(material->young) ||
            !(material->poisson > -1.0) || !(material->poisson < 0.5)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "沙漏控制需要有效的弹性模量和泊松比");
            return error->code;
        }
        value = material->young / (2.0 * (1.0 + material->poisson));
    } else if (material->hyperelastic_defined) {
        switch (material->hyperelastic_model) {
        case 1:
        case 3:
            value = 2.0 * material->hyperelastic_c10;
            break;
        case 2:
        case 6:
            value = 2.0 * (material->hyperelastic_c10 +
                           material->hyperelastic_c01);
            break;
        case 4:
            value = material->hyperelastic_mu;
            break;
        case 5:
            for (k = 0; k < material->hyperelastic_order; ++k) {
                value += material->hyperelastic_ogden_mu[k];
            }
            break;
        case 7:
            value = 2.0 * material->hyperelastic_c10;
            break;
        default:
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "超弹性模型没有可用的初始剪切模量");
            return error->code;
        }
    } else {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "沙漏控制需要弹性或超弹性材料");
        return error->code;
    }
    if (!isfinite(value) || !(value > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏控制剪切模量非正");
        return error->code;
    }
    *shear = value;
    return CCX_OK;
}

/*
 * 构造四节点四边形或八节点六面体的正交沙漏模态向量。
 * geometry：实体几何；modes：输出各沙漏模态的节点幅值，行数为模态数；
 * mode_count：输出模态数；error：错误对象。
 * 模态由自然坐标乘积生成，并相对于节点线性物理场 {1,X,Y,Z} 作双遍
 * Gram-Schmidt 正交化，使沙漏刚度不作用于刚体平移、刚体转动和常应变场。
 * 返回值：成功返回 CCX_OK，几何退化或类型不支持返回相应错误码。
 */
static int solid_hourglass_modes(const CcxSolidGeometry *geometry,
                                 double modes[4][CCX_MAX_ELEMENT_NODES],
                                 int *mode_count, CcxError *error)
{
    double basis[4][CCX_MAX_ELEMENT_NODES];
    double base[4][CCX_MAX_ELEMENT_NODES];
    double vector[CCX_MAX_ELEMENT_NODES];
    const double (*natural_table)[3];
    double center[3] = {0.0, 0.0, 0.0};
    int base_count;
    int basis_count;
    int node;
    int axis;
    int mode;
    int pass;
    int b;
    int i;
    double dot;
    double denominator;
    double norm2;

    memset(basis, 0, sizeof(basis));
    memset(base, 0, sizeof(base));
    if (geometry->dimension == 2 &&
        geometry->info->family == CCX_SHAPE_QUAD4) {
        natural_table = quad4_node_natural;
        base_count = 1;
    } else if (geometry->dimension == 3 &&
               geometry->info->family == CCX_SHAPE_HEX8) {
        natural_table = hex8_node_natural;
        base_count = 4;
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "沙漏控制只支持四边形和八节点六面体");
        return error->code;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        for (axis = 0; axis < 3; ++axis) {
            center[axis] += geometry->node_coordinates[node][axis];
        }
    }
    for (axis = 0; axis < 3; ++axis) {
        center[axis] /= (double)geometry->node_count;
    }
    basis_count = 1 + geometry->dimension;
    for (node = 0; node < geometry->node_count; ++node) {
        basis[0][node] = 1.0;
        for (axis = 0; axis < geometry->dimension; ++axis) {
            basis[axis + 1][node] =
                geometry->node_coordinates[node][axis] - center[axis];
        }
    }
    for (b = 0; b < basis_count; ++b) {
        for (pass = 0; pass < 2; ++pass) {
            for (i = 0; i < b; ++i) {
                dot = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += basis[b][node] * basis[i][node];
                }
                for (node = 0; node < geometry->node_count; ++node) {
                    basis[b][node] -= dot * basis[i][node];
                }
            }
        }
        norm2 = 0.0;
        for (node = 0; node < geometry->node_count; ++node) {
            norm2 += basis[b][node] * basis[b][node];
        }
        if (norm2 <= 1.0e-12 * (double)geometry->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元几何退化，线性模态正交化失败");
            return error->code;
        }
        norm2 = sqrt(norm2);
        for (node = 0; node < geometry->node_count; ++node) {
            basis[b][node] /= norm2;
        }
    }
    for (node = 0; node < geometry->node_count; ++node) {
        double r = natural_table[node][0];
        double s = natural_table[node][1];
        double t = natural_table[node][2];

        if (geometry->dimension == 2) {
            base[0][node] = r * s;
        } else {
            base[0][node] = r * s;
            base[1][node] = s * t;
            base[2][node] = t * r;
            base[3][node] = r * s * t;
        }
    }
    *mode_count = 0;
    for (mode = 0; mode < base_count; ++mode) {
        for (node = 0; node < geometry->node_count; ++node) {
            vector[node] = base[mode][node];
        }
        for (pass = 0; pass < 2; ++pass) {
            for (b = 0; b < basis_count; ++b) {
                dot = 0.0;
                denominator = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += vector[node] * basis[b][node];
                    denominator += basis[b][node] * basis[b][node];
                }
                if (denominator > 0.0) {
                    dot /= denominator;
                    for (node = 0; node < geometry->node_count; ++node) {
                        vector[node] -= dot * basis[b][node];
                    }
                }
            }
            for (b = 0; b < *mode_count; ++b) {
                dot = 0.0;
                denominator = 0.0;
                for (node = 0; node < geometry->node_count; ++node) {
                    dot += vector[node] * modes[b][node];
                    denominator += modes[b][node] * modes[b][node];
                }
                if (denominator > 0.0) {
                    dot /= denominator;
                    for (node = 0; node < geometry->node_count; ++node) {
                        vector[node] -= dot * modes[b][node];
                    }
                }
            }
        }
        norm2 = 0.0;
        for (node = 0; node < geometry->node_count; ++node) {
            norm2 += vector[node] * vector[node];
        }
        if (norm2 <= 1.0e-12 * (double)geometry->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "单元几何退化，沙漏模态正交化失败");
            return error->code;
        }
        for (node = 0; node < geometry->node_count; ++node) {
            modes[*mode_count][node] = vector[node];
        }
        ++(*mode_count);
    }
    return CCX_OK;
}

/*
 * 把单点减缩积分单元的沙漏稳定刚度累加到单元刚度矩阵。
 * geometry：实体几何；material：材料对象；stiffness：已按 dof*dof 扁平存储的
 * 单元刚度矩阵，函数在其上累加沙漏贡献；error：错误对象。
 * 沙漏刚度按各正交模态的物理梯度积分计算，每个模态的缩放为
 * kappa*G*integral(|grad(N*gamma)|^2 dV)，其中 kappa 为沙漏控制系数。
 * 轴对称 CAX4R 使用 2*pi*r 体积测度，并在径向自由度分量的梯度积分中
 * 加入环向沙漏应变 u_r/r 的贡献；轴向分量只使用径向和轴向梯度。
 * 返回值：成功返回 CCX_OK，输入无效或积分失败返回相应错误码。
 */
static int solid_hourglass_accumulate(const CcxSolidGeometry *geometry,
                                      const CcxMaterial *material,
                                      double *stiffness, CcxError *error)
{
    const CcxQuadratureRule *fill_rule;
    CcxSolidShape shape;
    double modes[4][CCX_MAX_ELEMENT_NODES];
    double shear = 0.0;
    double average_temperature = 0.0;
    CcxMaterial resolved_material;
    double weight;
    double gradient;
    double hoop_gradient;
    double point_radius = 0.0;
    double integral;
    double hoop_integral;
    double scale;
    double radial_scale;
    double value;
    int mode_count = 0;
    int node_count;
    int dof_count;
    int dof_per_node;
    int dimension;
    int mode;
    int point;
    int node;
    int node_j;
    int axis;
    int component;
    int status;
    int axisymmetric;

    if (geometry == NULL || material == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏刚度输入为空");
        return error->code;
    }
    if (!solid_is_reduced_one_point(geometry->type)) {
        return CCX_OK;
    }
    if (geometry->temperature_defined) {
        for (node = 0; node < geometry->node_count; ++node) {
            average_temperature += geometry->node_temperature[node];
        }
        average_temperature /= (double)geometry->node_count;
    }
    status = ccx_material_resolve_temperature(
        material, average_temperature, &resolved_material, error);
    if (status != CCX_OK) {
        return status;
    }
    status = solid_hourglass_shear_modulus(&resolved_material, &shear, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(modes, 0, sizeof(modes));
    status = solid_hourglass_modes(geometry, modes, &mode_count, error);
    if (status != CCX_OK) {
        return status;
    }
    node_count = geometry->node_count;
    dof_per_node = geometry->dof_per_node;
    dof_count = node_count * dof_per_node;
    dimension = geometry->dimension;
    axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);
    fill_rule = (dimension == 2) ? &quad4_full_rule : &hex8_full_rule;
    for (mode = 0; mode < mode_count; ++mode) {
        integral = 0.0;
        hoop_integral = 0.0;
        for (point = 0; point < fill_rule->point_count; ++point) {
            status = ccx_solid_shape_evaluate(geometry,
                                              &fill_rule->points[point],
                                              &shape, error);
            if (status != CCX_OK) {
                return status;
            }
            weight = fill_rule->points[point].weight * shape.jacobian_det;
            if (axisymmetric) {
                point_radius = 0.0;
                for (node = 0; node < node_count; ++node) {
                    point_radius += shape.shape[node] *
                                    geometry->node_coordinates[node][0];
                }
                if (!(point_radius > 0.0) || !isfinite(point_radius)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "轴对称单元沙漏积分半径必须为正");
                    return error->code;
                }
                weight *= 2.0 * ccx_pi * point_radius;
            } else if (dimension == 2) {
                weight *= geometry->thickness;
            }
            for (axis = 0; axis < dimension; ++axis) {
                gradient = 0.0;
                for (node = 0; node < node_count; ++node) {
                    gradient += modes[mode][node] *
                                shape.derivative_global[node][axis];
                }
                integral += weight * gradient * gradient;
            }
            if (axisymmetric) {
                gradient = 0.0;
                for (node = 0; node < node_count; ++node) {
                    gradient += modes[mode][node] * shape.shape[node];
                }
                hoop_gradient = gradient / point_radius;
                hoop_integral += weight * hoop_gradient * hoop_gradient;
            }
        }
        scale = CCX_HOURGLASS_COEFFICIENT * shear * integral;
        radial_scale = scale;
        if (axisymmetric) {
            radial_scale = CCX_HOURGLASS_COEFFICIENT * shear *
                           (integral + hoop_integral);
        }
        for (node = 0; node < node_count; ++node) {
            for (node_j = 0; node_j < node_count; ++node_j) {
                for (component = 0; component < dof_per_node; ++component) {
                    value = (axisymmetric && component == 0 ? radial_scale
                                                            : scale) *
                            modes[mode][node] * modes[mode][node_j];
                    stiffness[(size_t)(node * dof_per_node + component) *
                                  (size_t)dof_count +
                              (size_t)(node_j * dof_per_node + component)] +=
                        value;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算单点减缩积分单元的沙漏稳定刚度矩阵。
 * geometry：实体几何；material：材料对象；stiffness：输出 dof*dof 扁平矩阵，
 * 非减缩积分单元输出全零矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 */
int ccx_solid_hourglass_stiffness(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  double *stiffness, CcxError *error)
{
    int dof_count;

    if (geometry == NULL || material == NULL || stiffness == NULL ||
        geometry->node_count <= 0 || geometry->dof_per_node <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "沙漏刚度输入无效");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0, (size_t)dof_count * (size_t)dof_count *
                             sizeof(*stiffness));
    return solid_hourglass_accumulate(geometry, material, stiffness, error);
}

/*
 * 计算二维等参形状函数及其对自然坐标的导数。
 * family：TRI3、QUAD4、TRI6 或 QUAD8；node_count：节点数；
 * r、s：自然坐标；shape：输出形状函数；dshape：输出导数，第二维为 r、s、t。
 */
static void shape_function_2d(CcxShapeFamily family, int node_count,
                              double r, double s, double *shape,
                              double dshape[][3])
{
    static const double corner_r[4] = {-1.0, 1.0, 1.0, -1.0};
    static const double corner_s[4] = {-1.0, -1.0, 1.0, 1.0};
    double l1;
    double l2;
    double l3;
    int i;

    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * 3 * sizeof(**dshape));
    if (family == CCX_SHAPE_TRI3) {
        shape[0] = 1.0 - r - s;
        shape[1] = r;
        shape[2] = s;
        dshape[0][0] = -1.0;
        dshape[0][1] = -1.0;
        dshape[1][0] = 1.0;
        dshape[2][1] = 1.0;
    } else if (family == CCX_SHAPE_QUAD4) {
        for (i = 0; i < node_count; ++i) {
            shape[i] = 0.25 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]);
            dshape[i][0] = 0.25 * corner_r[i] * (1.0 + s * corner_s[i]);
            dshape[i][1] = 0.25 * corner_s[i] * (1.0 + r * corner_r[i]);
        }
    } else if (family == CCX_SHAPE_TRI6) {
        l1 = 1.0 - r - s;
        l2 = r;
        l3 = s;
        shape[0] = l1 * (2.0 * l1 - 1.0);
        shape[1] = l2 * (2.0 * l2 - 1.0);
        shape[2] = l3 * (2.0 * l3 - 1.0);
        shape[3] = 4.0 * l1 * l2;
        shape[4] = 4.0 * l2 * l3;
        shape[5] = 4.0 * l3 * l1;
        dshape[0][0] = (4.0 * l1 - 1.0) * -1.0;
        dshape[0][1] = (4.0 * l1 - 1.0) * -1.0;
        dshape[1][0] = 4.0 * l2 - 1.0;
        dshape[2][1] = 4.0 * l3 - 1.0;
        dshape[3][0] = 4.0 * (-l2 + l1);
        dshape[3][1] = -4.0 * l2;
        dshape[4][0] = 4.0 * l3;
        dshape[4][1] = 4.0 * l2;
        dshape[5][0] = -4.0 * l3;
        dshape[5][1] = 4.0 * (l1 - l3);
    } else if (family == CCX_SHAPE_QUAD8) {
        for (i = 0; i < 4; ++i) {
            shape[i] = 0.25 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]) *
                       (r * corner_r[i] + s * corner_s[i] - 1.0);
            dshape[i][0] = 0.25 * corner_r[i] *
                           (1.0 + s * corner_s[i]) *
                           (2.0 * r * corner_r[i] + s * corner_s[i]);
            dshape[i][1] = 0.25 * corner_s[i] *
                           (1.0 + r * corner_r[i]) *
                           (r * corner_r[i] + 2.0 * s * corner_s[i]);
        }
        shape[4] = 0.5 * (1.0 - r * r) * (1.0 - s);
        dshape[4][0] = -r * (1.0 - s);
        dshape[4][1] = -0.5 * (1.0 - r * r);
        shape[5] = 0.5 * (1.0 + r) * (1.0 - s * s);
        dshape[5][0] = 0.5 * (1.0 - s * s);
        dshape[5][1] = -s * (1.0 + r);
        shape[6] = 0.5 * (1.0 - r * r) * (1.0 + s);
        dshape[6][0] = -r * (1.0 + s);
        dshape[6][1] = 0.5 * (1.0 - r * r);
        shape[7] = 0.5 * (1.0 - r) * (1.0 - s * s);
        dshape[7][0] = -0.5 * (1.0 - s * s);
        dshape[7][1] = -s * (1.0 - r);
    }
}

/*
 * 计算三维等参形状函数及其对自然坐标的导数。
 * family：TET4、HEX8、TET10 或 HEX20；node_count：节点数；
 * r、s、t：自然坐标；shape：输出形状函数；dshape：输出导数。
 */
static void shape_function_3d(CcxShapeFamily family, int node_count,
                              double r, double s, double t, double *shape,
                              double dshape[][3])
{
    double coord[3];
    double l[4];
    double value;
    double product;
    int i;
    int axis;
    int zero_axis;
    int nonzero;
    int other[2];
    int k;
    int a;
    static const double corner_r[8] = {-1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0, -1.0};
    static const double corner_s[8] = {-1.0, -1.0, 1.0, 1.0, -1.0, -1.0, 1.0, 1.0};
    static const double corner_t[8] = {-1.0, -1.0, -1.0, -1.0, 1.0, 1.0, 1.0, 1.0};
    static const int tet_edge_start[6] = {0, 1, 2, 0, 1, 2};
    static const int tet_edge_end[6] = {1, 2, 0, 3, 3, 3};

    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * 3 * sizeof(**dshape));
    coord[0] = r;
    coord[1] = s;
    coord[2] = t;
    if (family == CCX_SHAPE_TET4) {
        shape[0] = 1.0 - r - s - t;
        shape[1] = r;
        shape[2] = s;
        shape[3] = t;
        dshape[0][0] = -1.0;
        dshape[0][1] = -1.0;
        dshape[0][2] = -1.0;
        dshape[1][0] = 1.0;
        dshape[2][1] = 1.0;
        dshape[3][2] = 1.0;
    } else if (family == CCX_SHAPE_HEX8) {
        for (i = 0; i < 8; ++i) {
            shape[i] = 0.125 * (1.0 + r * corner_r[i]) *
                       (1.0 + s * corner_s[i]) *
                       (1.0 + t * corner_t[i]);
            dshape[i][0] = 0.125 * corner_r[i] *
                           (1.0 + s * corner_s[i]) *
                           (1.0 + t * corner_t[i]);
            dshape[i][1] = 0.125 * corner_s[i] *
                           (1.0 + r * corner_r[i]) *
                           (1.0 + t * corner_t[i]);
            dshape[i][2] = 0.125 * corner_t[i] *
                           (1.0 + r * corner_r[i]) *
                           (1.0 + s * corner_s[i]);
        }
    } else if (family == CCX_SHAPE_TET10) {
        l[0] = 1.0 - r - s - t;
        l[1] = r;
        l[2] = s;
        l[3] = t;
        for (i = 0; i < 4; ++i) {
            shape[i] = l[i] * (2.0 * l[i] - 1.0);
            dshape[i][0] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 1) ? 1.0 : 0.0));
            dshape[i][1] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 2) ? 1.0 : 0.0));
            dshape[i][2] = (4.0 * l[i] - 1.0) *
                           ((i == 0) ? -1.0 : ((i == 3) ? 1.0 : 0.0));
        }
        for (i = 0; i < 6; ++i) {
            int first = tet_edge_start[i];
            int second = tet_edge_end[i];
            int node = 4 + i;
            shape[node] = 4.0 * l[first] * l[second];
            for (a = 0; a < 3; ++a) {
                double dl_first = (first == 0) ? -1.0 :
                                  ((first == a + 1) ? 1.0 : 0.0);
                double dl_second = (second == 0) ? -1.0 :
                                   ((second == a + 1) ? 1.0 : 0.0);
                dshape[node][a] = 4.0 * (dl_first * l[second] +
                                         l[first] * dl_second);
            }
        }
    } else if (family == CCX_SHAPE_HEX20) {
        for (i = 0; i < node_count; ++i) {
            zero_axis = -1;
            nonzero = 0;
            for (axis = 0; axis < 3; ++axis) {
                if (hex20_node_natural[i][axis] == 0.0) {
                    zero_axis = axis;
                } else {
                    nonzero++;
                }
            }
            if (nonzero == 3) {
                value = 0.125 *
                        (1.0 + r * hex20_node_natural[i][0]) *
                        (1.0 + s * hex20_node_natural[i][1]) *
                        (1.0 + t * hex20_node_natural[i][2]);
                product = r * hex20_node_natural[i][0] +
                          s * hex20_node_natural[i][1] +
                          t * hex20_node_natural[i][2] - 2.0;
                shape[i] = value * product;
                for (axis = 0; axis < 3; ++axis) {
                    product = 1.0;
                    for (k = 0; k < 3; ++k) {
                        if (k != axis) {
                            product *= 1.0 + coord[k] *
                                       hex20_node_natural[i][k];
                        }
                    }
                    dshape[i][axis] = 0.125 *
                                      hex20_node_natural[i][axis] *
                                      product *
                                      (coord[axis] *
                                           hex20_node_natural[i][axis] +
                                       r * hex20_node_natural[i][0] +
                                       s * hex20_node_natural[i][1] +
                                       t * hex20_node_natural[i][2] - 1.0);
                }
            } else if (nonzero == 2 && zero_axis >= 0) {
                other[0] = (zero_axis + 1) % 3;
                other[1] = (zero_axis + 2) % 3;
                shape[i] = 0.25 *
                           (1.0 - coord[zero_axis] * coord[zero_axis]) *
                           (1.0 + coord[other[0]] *
                                      hex20_node_natural[i][other[0]]) *
                           (1.0 + coord[other[1]] *
                                      hex20_node_natural[i][other[1]]);
                dshape[i][zero_axis] =
                    -0.5 * coord[zero_axis] *
                    (1.0 + coord[other[0]] *
                               hex20_node_natural[i][other[0]]) *
                    (1.0 + coord[other[1]] *
                               hex20_node_natural[i][other[1]]);
                dshape[i][other[0]] =
                    0.25 * (1.0 - coord[zero_axis] * coord[zero_axis]) *
                    hex20_node_natural[i][other[0]] *
                    (1.0 + coord[other[1]] *
                               hex20_node_natural[i][other[1]]);
                dshape[i][other[1]] =
                    0.25 * (1.0 - coord[zero_axis] * coord[zero_axis]) *
                    (1.0 + coord[other[0]] *
                               hex20_node_natural[i][other[0]]) *
                    hex20_node_natural[i][other[1]];
            }
        }
    } else if (family == CCX_SHAPE_WEDGE6) {
        double l[3];
        double bottom;
        double top;
        double dl[3][2];
        int j;
        l[0] = 1.0 - r - s;
        l[1] = r;
        l[2] = s;
        dl[0][0] = -1.0; dl[0][1] = -1.0;
        dl[1][0] = 1.0;  dl[1][1] = 0.0;
        dl[2][0] = 0.0;  dl[2][1] = 1.0;
        bottom = 0.5 * (1.0 - t);
        top = 0.5 * (1.0 + t);
        for (i = 0; i < 3; ++i) {
            shape[i] = l[i] * bottom;
            shape[i + 3] = l[i] * top;
            dshape[i][0] = dl[i][0] * bottom;
            dshape[i][1] = dl[i][1] * bottom;
            dshape[i][2] = -0.5 * l[i];
            dshape[i + 3][0] = dl[i][0] * top;
            dshape[i + 3][1] = dl[i][1] * top;
            dshape[i + 3][2] = 0.5 * l[i];
            for (j = 0; j < 2; ++j) {
                dshape[i + 3][j] = dl[i][j] * top;
            }
        }
    } else if (family == CCX_SHAPE_WEDGE15) {
        double l[3];
        double tri[6];
        double dtri[6][2];
        double mb = 0.5 * t * (t - 1.0);
        double mt = 0.5 * t * (t + 1.0);
        double mm = 1.0 - t * t;
        double dmb = t - 0.5;
        double dmt = t + 0.5;
        double dmm = -2.0 * t;
        double nb = 0.5 * (1.0 - t);
        double nt = 0.5 * (1.0 + t);
        int j;
        l[0] = 1.0 - r - s;
        l[1] = r;
        l[2] = s;
        tri[0] = l[0] * (2.0 * l[0] - 1.0);
        tri[1] = l[1] * (2.0 * l[1] - 1.0);
        tri[2] = l[2] * (2.0 * l[2] - 1.0);
        tri[3] = 4.0 * l[0] * l[1];
        tri[4] = 4.0 * l[1] * l[2];
        tri[5] = 4.0 * l[2] * l[0];
        dtri[0][0] = -(4.0 * l[0] - 1.0);
        dtri[0][1] = -(4.0 * l[0] - 1.0);
        dtri[1][0] = 4.0 * l[1] - 1.0;
        dtri[1][1] = 0.0;
        dtri[2][0] = 0.0;
        dtri[2][1] = 4.0 * l[2] - 1.0;
        dtri[3][0] = 4.0 * (l[0] - l[1]);
        dtri[3][1] = -4.0 * l[1];
        dtri[4][0] = 4.0 * l[2];
        dtri[4][1] = 4.0 * l[1];
        dtri[5][0] = -4.0 * l[2];
        dtri[5][1] = 4.0 * (l[0] - l[2]);
        for (i = 0; i < 3; ++i) {
            shape[i] = tri[i] * mb;
            shape[i + 3] = tri[i] * mt;
            dshape[i][0] = dtri[i][0] * mb;
            dshape[i][1] = dtri[i][1] * mb;
            dshape[i][2] = tri[i] * dmb;
            dshape[i + 3][0] = dtri[i][0] * mt;
            dshape[i + 3][1] = dtri[i][1] * mt;
            dshape[i + 3][2] = tri[i] * dmt;
        }
        for (i = 0; i < 3; ++i) {
            shape[i + 6] = tri[i + 3] * nb;
            shape[i + 9] = tri[i + 3] * nt;
            dshape[i + 6][0] = dtri[i + 3][0] * nb;
            dshape[i + 6][1] = dtri[i + 3][1] * nb;
            dshape[i + 6][2] = -0.5 * tri[i + 3];
            dshape[i + 9][0] = dtri[i + 3][0] * nt;
            dshape[i + 9][1] = dtri[i + 3][1] * nt;
            dshape[i + 9][2] = 0.5 * tri[i + 3];
        }
        for (i = 0; i < 3; ++i) {
            shape[i + 12] = tri[i] * mm;
            dshape[i + 12][0] = dtri[i][0] * mm;
            dshape[i + 12][1] = dtri[i][1] * mm;
            dshape[i + 12][2] = tri[i] * dmm;
        }
        (void)j;
    }
}

/*
 * 计算一维线单元形状函数及其导数，用于二维实体边压力积分。
 * node_count：2 或 3；r：[-1,1] 上的自然坐标；shape：输出形状函数；
 * dshape：输出对 r 的导数。
 */
static void shape_function_line(int node_count, double r, double *shape,
                                double *dshape)
{
    memset(shape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*shape));
    memset(dshape, 0, CCX_MAX_ELEMENT_NODES * sizeof(*dshape));
    if (node_count == 2) {
        shape[0] = 0.5 * (1.0 - r);
        shape[1] = 0.5 * (1.0 + r);
        dshape[0] = -0.5;
        dshape[1] = 0.5;
    } else {
        shape[0] = 0.5 * r * (r - 1.0);
        shape[1] = 0.5 * r * (r + 1.0);
        shape[2] = 1.0 - r * r;
        dshape[0] = r - 0.5;
        dshape[1] = r + 0.5;
        dshape[2] = -2.0 * r;
    }
}

/*
 * 计算三维 3x3 矩阵的行列式并求逆，用于等参映射导数变换。
 * matrix：按行存储的 3x3 矩阵；inverse：输出逆矩阵；singular：输出行列式。
 * 返回值：行列式绝对值大于阈值返回 1，否则返回 0。
 */
static int invert_3x3(const double matrix[9], double inverse[9],
                      double *determinant)
{
    double det;
    double inv_det;

    det = matrix[0] * (matrix[4] * matrix[8] - matrix[5] * matrix[7]) -
          matrix[1] * (matrix[3] * matrix[8] - matrix[5] * matrix[6]) +
          matrix[2] * (matrix[3] * matrix[7] - matrix[4] * matrix[6]);
    *determinant = det;
    if (fabs(det) <= CCX_MATRIX_SINGULAR_TOL) {
        return 0;
    }
    inv_det = 1.0 / det;
    inverse[0] = (matrix[4] * matrix[8] - matrix[5] * matrix[7]) * inv_det;
    inverse[1] = (matrix[2] * matrix[7] - matrix[1] * matrix[8]) * inv_det;
    inverse[2] = (matrix[1] * matrix[5] - matrix[2] * matrix[4]) * inv_det;
    inverse[3] = (matrix[5] * matrix[6] - matrix[3] * matrix[8]) * inv_det;
    inverse[4] = (matrix[0] * matrix[8] - matrix[2] * matrix[6]) * inv_det;
    inverse[5] = (matrix[2] * matrix[3] - matrix[0] * matrix[5]) * inv_det;
    inverse[6] = (matrix[3] * matrix[7] - matrix[4] * matrix[6]) * inv_det;
    inverse[7] = (matrix[1] * matrix[6] - matrix[0] * matrix[7]) * inv_det;
    inverse[8] = (matrix[0] * matrix[4] - matrix[1] * matrix[3]) * inv_det;
    return 1;
}

/*
 * 初始化实体单元几何对象并校验类型、节点数量和厚度。
 * type：单元类型；node_coordinates：节点整体坐标数组；node_count：节点数；
 * thickness：二维单元厚度，三维单元忽略；geometry：输出几何对象；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_geometry_init(CcxElementType type,
                            const double node_coordinates[][3], int node_count,
                            double thickness, CcxSolidGeometry *geometry,
                            CcxError *error)
{
    const CcxElementTypeInfo *info;
    int i;

    info = ccx_element_type_info(type);
    if (info == NULL || info->dimension < 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是支持的实体单元类型");
        return error->code;
    }
    if (node_count != info->node_count || node_coordinates == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "实体单元节点数量与类型不符");
        return error->code;
    }
    if (info->dimension == 2 && (!(thickness > 0.0) || !isfinite(thickness))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "二维实体单元厚度必须为正的有限数");
        return error->code;
    }
    memset(geometry, 0, sizeof(*geometry));
    geometry->type = type;
    geometry->info = info;
    geometry->node_count = node_count;
    geometry->dimension = info->dimension;
    geometry->dof_per_node = info->dof_per_node;
    geometry->thickness = (info->dimension == 2) ? thickness : 1.0;
    for (i = 0; i < node_count; ++i) {
        geometry->node_coordinates[i][0] = node_coordinates[i][0];
        geometry->node_coordinates[i][1] = node_coordinates[i][1];
        geometry->node_coordinates[i][2] = node_coordinates[i][2];
    }
    return CCX_OK;
}

/*
 * 为实体单元几何设置各节点总温度，供温度相关材料参数求值使用。
 * geometry：实体单元几何；nodal_temperature：节点温度数组；node_count：温度
 * 数组长度，必须等于几何节点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、长度不符或温度非有限返回相应错误码。
 * 函数复制节点温度并置位温度定义标记，不修改节点坐标。
 */
int ccx_solid_geometry_set_temperature(CcxSolidGeometry *geometry,
                                       const double nodal_temperature[],
                                       int node_count, CcxError *error)
{
    int i;

    if (geometry == NULL || nodal_temperature == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体节点温度输入为空");
        return error->code;
    }
    if (node_count != geometry->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "实体节点温度数量与单元节点数不符");
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        if (!isfinite(nodal_temperature[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "实体节点温度必须为有限数");
            return error->code;
        }
    }
    for (i = 0; i < node_count; ++i) {
        geometry->node_temperature[i] = nodal_temperature[i];
    }
    geometry->temperature_defined = 1;
    return CCX_OK;
}

/*
 * 在指定自然坐标点计算形状函数、自然/整体导数及雅可比行列式。
 * geometry：实体单元几何；point：积分点；shape：输出形状信息；error：错误对象。
 * 返回值：成功返回 CCX_OK，雅可比非正或无效返回 CCX_ERR_MODEL。
 */
int ccx_solid_shape_evaluate(const CcxSolidGeometry *geometry,
                             const CcxQuadraturePoint *point,
                             CcxSolidShape *shape, CcxError *error)
{
    double matrix[9];
    double inverse[9];
    double determinant;
    double r = point->natural[0];
    double s = point->natural[1];
    double t = point->natural[2];
    double a11;
    double a12;
    double a21;
    double a22;
    double inv_det;
    int i;
    int axis;

    memset(shape, 0, sizeof(*shape));
    if (geometry->dimension == 2) {
        if (geometry->info->family == CCX_SHAPE_QUAD4 ||
            geometry->info->family == CCX_SHAPE_QUAD8) {
            shape_function_2d(geometry->info->family, geometry->node_count,
                              r, s, shape->shape, shape->derivative_natural);
        } else {
            shape_function_2d(geometry->info->family, geometry->node_count,
                              r, s, shape->shape, shape->derivative_natural);
        }
        a11 = 0.0;
        a12 = 0.0;
        a21 = 0.0;
        a22 = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            a11 += shape->derivative_natural[i][0] *
                   geometry->node_coordinates[i][0];
            a12 += shape->derivative_natural[i][0] *
                   geometry->node_coordinates[i][1];
            a21 += shape->derivative_natural[i][1] *
                   geometry->node_coordinates[i][0];
            a22 += shape->derivative_natural[i][1] *
                   geometry->node_coordinates[i][1];
        }
        determinant = a11 * a22 - a12 * a21;
        if (!(determinant > CCX_MATRIX_SINGULAR_TOL)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "二维实体单元雅可比行列式非正");
            return error->code;
        }
        inv_det = 1.0 / determinant;
        shape->jacobian_det = determinant;
        for (i = 0; i < geometry->node_count; ++i) {
            shape->derivative_global[i][0] =
                (a22 * shape->derivative_natural[i][0] -
                 a12 * shape->derivative_natural[i][1]) * inv_det;
            shape->derivative_global[i][1] =
                (-a21 * shape->derivative_natural[i][0] +
                 a11 * shape->derivative_natural[i][1]) * inv_det;
        }
    } else if (geometry->dimension == 3) {
        shape_function_3d(geometry->info->family, geometry->node_count,
                          r, s, t, shape->shape, shape->derivative_natural);
        memset(matrix, 0, sizeof(matrix));
        for (i = 0; i < geometry->node_count; ++i) {
            for (axis = 0; axis < 3; ++axis) {
                matrix[axis * 3 + 0] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][0];
                matrix[axis * 3 + 1] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][1];
                matrix[axis * 3 + 2] += shape->derivative_natural[i][axis] *
                                        geometry->node_coordinates[i][2];
            }
        }
        if (!invert_3x3(matrix, inverse, &determinant) || determinant <= 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "三维实体单元雅可比行列式非正");
            return error->code;
        }
        shape->jacobian_det = determinant;
        for (i = 0; i < geometry->node_count; ++i) {
            for (axis = 0; axis < 3; ++axis) {
                shape->derivative_global[i][axis] =
                    inverse[axis * 3 + 0] *
                        shape->derivative_natural[i][0] +
                    inverse[axis * 3 + 1] *
                        shape->derivative_natural[i][1] +
                    inverse[axis * 3 + 2] *
                        shape->derivative_natural[i][2];
            }
        }
    } else {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体形状函数维数无效");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 形成当前积分点的应变-位移矩阵 B，列顺序按节点自由度排列。
 * geometry：实体单元几何；shape：形状函数；radius：当前积分点的轴对称半径，
 * 非轴对称单元不使用；b_matrix：输出 6x60 矩阵。
 * 轴对称单元把 z 分量作为环向应变，B[2][径向自由度] = N/r。
 */
static void build_b_matrix(const CcxSolidGeometry *geometry,
                           const CcxSolidShape *shape,
                           double radius,
                           double b_matrix[CCX_SOLID_COMPONENTS]
                                           [CCX_MAX_ELEMENT_DOFS])
{
    int node;
    int col;
    int axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);

    memset(b_matrix, 0,
           CCX_SOLID_COMPONENTS * CCX_MAX_ELEMENT_DOFS * sizeof(**b_matrix));
    for (node = 0; node < geometry->node_count; ++node) {
        if (geometry->dimension == 2) {
            col = node * 2;
            b_matrix[0][col] = shape->derivative_global[node][0];
            b_matrix[1][col + 1] = shape->derivative_global[node][1];
            b_matrix[3][col] = shape->derivative_global[node][1];
            b_matrix[3][col + 1] = shape->derivative_global[node][0];
            if (axisymmetric) {
                b_matrix[2][col] = shape->shape[node] / radius;
            }
        } else {
            col = node * 3;
            b_matrix[0][col] = shape->derivative_global[node][0];
            b_matrix[1][col + 1] = shape->derivative_global[node][1];
            b_matrix[2][col + 2] = shape->derivative_global[node][2];
            b_matrix[3][col] = shape->derivative_global[node][1];
            b_matrix[3][col + 1] = shape->derivative_global[node][0];
            b_matrix[4][col] = shape->derivative_global[node][2];
            b_matrix[4][col + 2] = shape->derivative_global[node][0];
            b_matrix[5][col + 1] = shape->derivative_global[node][2];
            b_matrix[5][col + 2] = shape->derivative_global[node][1];
        }
    }
}

/*
 * 计算实体单元整体刚度矩阵。
 * geometry：实体单元几何；material：线弹性材料；stiffness：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_stiffness(const CcxSolidGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double d_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double db_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double volume_weight;
    double radius = 0.0;
    double value;
    int dof_count;
    int point;
    int i;
    int j;
    int k;
    int status;

    if (geometry == NULL || material == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体刚度输入为空");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0, (size_t)dof_count * (size_t)dof_count *
                             sizeof(*stiffness));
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
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &volume_weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_material_matrix(
            geometry, material, solid_point_temperature(geometry, &shape),
            d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        build_b_matrix(geometry, &shape, radius, b_matrix);
        memset(db_matrix, 0, sizeof(db_matrix));
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += d_matrix[i * CCX_SOLID_COMPONENTS + k] *
                             b_matrix[k][j];
                }
                db_matrix[i][j] = value;
            }
        }
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += b_matrix[k][i] * db_matrix[k][j];
                }
                stiffness[(size_t)i * (size_t)dof_count + (size_t)j] +=
                    value * volume_weight;
            }
        }
    }
    return solid_hourglass_accumulate(geometry, material, stiffness, error);
}

/*
 * 计算实体单元的一致质量矩阵。
 * geometry：实体几何；material：含密度的材料；mass：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，缺少密度或积分失败返回错误码。
 */
int ccx_solid_mass(const CcxSolidGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double weight;
    int dof_count;
    int point;
    int i;
    int j;
    int component;
    int status;

    if (geometry == NULL || material == NULL || mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体质量矩阵输入为空");
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "质量矩阵需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    rule = solid_load_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(mass, 0, (size_t)dof_count * (size_t)dof_count * sizeof(*mass));
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &weight, NULL, error);
        if (status != CCX_OK) {
            return status;
        }
        weight *= material->density;
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                for (component = 0; component < geometry->dof_per_node;
                     ++component) {
                    mass[(size_t)(i * geometry->dof_per_node + component) *
                             (size_t)dof_count +
                         (size_t)(j * geometry->dof_per_node + component)] +=
                        weight * shape.shape[i] * shape.shape[j];
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算实体单元由当前应力产生的初始应力刚度矩阵。
 * geometry：实体几何；point_stresses：按积分点顺序排列的六分量整体应力；
 * point_count：应力积分点数量；stiffness：输出 dof*dof 扁平矩阵；
 * error：错误对象。返回值：成功返回 CCX_OK，输入或积分失败返回错误码。
 */
int ccx_solid_geometric_stiffness(const CcxSolidGeometry *geometry,
                                  const double *point_stresses,
                                  int point_count, double *stiffness,
                                  CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double stress_matrix[3][3];
    double axisym_stress[3][3];
    double axisym_gradient[CCX_MAX_ELEMENT_NODES][2][3];
    double radius = 0.0;
    double value;
    double weight;
    int dof_count;
    int point;
    int i;
    int j;
    int p;
    int q;
    int a;
    int b;
    int status;
    int component;

    if (geometry == NULL || point_stresses == NULL || stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体几何刚度输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    if (point_count != rule->point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体应力积分点数量与单元不符");
        return error->code;
    }
    dof_count = geometry->node_count * geometry->dof_per_node;
    memset(stiffness, 0,
           (size_t)dof_count * (size_t)dof_count * sizeof(*stiffness));
    for (point = 0; point < point_count; ++point) {
        const double *stress = &point_stresses[(size_t)point * 6];
        status = ccx_solid_shape_evaluate(geometry, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        status = solid_integration_measure(geometry, &shape,
                                           rule->points[point].weight,
                                           &weight, &radius, error);
        if (status != CCX_OK) {
            return status;
        }
        if (ccx_element_type_is_axisymmetric(geometry->type)) {
            memset(axisym_stress, 0, sizeof(axisym_stress));
            axisym_stress[0][0] = stress[0];
            axisym_stress[1][1] = stress[2];
            axisym_stress[2][2] = stress[1];
            axisym_stress[0][2] = stress[3];
            axisym_stress[2][0] = stress[3];
            for (a = 0; a < geometry->node_count; ++a) {
                axisym_gradient[a][0][0] = shape.derivative_global[a][0];
                axisym_gradient[a][0][1] = shape.shape[a] / radius;
                axisym_gradient[a][0][2] = shape.derivative_global[a][1];
                axisym_gradient[a][1][0] = shape.derivative_global[a][0];
                axisym_gradient[a][1][1] = 0.0;
                axisym_gradient[a][1][2] = shape.derivative_global[a][1];
            }
            for (a = 0; a < geometry->node_count; ++a) {
                for (b = 0; b < geometry->node_count; ++b) {
                    for (component = 0; component < 2; ++component) {
                        value = 0.0;
                        for (p = 0; p < 3; ++p) {
                            for (q = 0; q < 3; ++q) {
                                value += axisym_gradient[a][component][p] *
                                         axisym_stress[p][q] *
                                         axisym_gradient[b][component][q];
                            }
                        }
                        stiffness[(size_t)(a * geometry->dof_per_node +
                                          component) *
                                      (size_t)dof_count +
                                  (size_t)(b * geometry->dof_per_node +
                                           component)] += value * weight;
                    }
                }
            }
            continue;
        }
        stress_matrix[0][0] = stress[0];
        stress_matrix[1][1] = stress[1];
        stress_matrix[2][2] = stress[2];
        stress_matrix[0][1] = stress[3];
        stress_matrix[1][0] = stress[3];
        stress_matrix[0][2] = stress[4];
        stress_matrix[2][0] = stress[4];
        stress_matrix[1][2] = stress[5];
        stress_matrix[2][1] = stress[5];
        for (a = 0; a < geometry->node_count; ++a) {
            for (b = 0; b < geometry->node_count; ++b) {
                value = 0.0;
                for (p = 0; p < geometry->dimension; ++p) {
                    for (q = 0; q < geometry->dimension; ++q) {
                        value += shape.derivative_global[a][p] *
                                 stress_matrix[p][q] *
                                 shape.derivative_global[b][q];
                    }
                }
                for (i = 0; i < geometry->dof_per_node; ++i) {
                    for (j = 0; j < geometry->dof_per_node; ++j) {
                        if (i == j) {
                            stiffness[(size_t)(a * geometry->dof_per_node + i) *
                                          (size_t)dof_count +
                                      (size_t)(b * geometry->dof_per_node + j)] +=
                                value * weight;
                        }
                    }
                }
            }
        }
    }
    return CCX_OK;
}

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
                weight = surface_points[a].weight * geometry->thickness;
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
        for (i = 0; i < geometry->node_count; ++i) {
            delta_temperature += shape.shape[i] *
                                 nodal_temperature_change[i];
        }
        {
            double point_temperature =
                solid_point_temperature(geometry, &shape);
            if (material->expansion_temperature_dependent &&
                !geometry->temperature_defined &&
                delta_temperature != 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "温度相关热膨胀需要设置实体节点温度");
                return error->code;
            }
            status = solid_material_matrix(
                geometry, material, point_temperature, d_matrix, error);
            if (status != CCX_OK) {
                return status;
            }
            status = ccx_elastic_thermal_strain_temperature(
                material, point_temperature,
                point_temperature - delta_temperature, thermal_strain,
                error);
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
 * 计算实体单元全部积分点的总应变和应力。
 * geometry：实体单元几何；material：线弹性材料；nodal_displacement：节点位移；
 * nodal_temperature_change：节点温差；points：输出积分点结果数组；
 * point_capacity：输出数组容量；point_count：输出实际积分点数；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_integration_results(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double nodal_displacement[],
                                  const double nodal_temperature_change[],
                                  CcxSolidPointResult *points, int point_capacity,
                                  int *point_count, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    CcxSolidPointResult *result;
    double d_matrix[36];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double thermal_strain[CCX_SOLID_COMPONENTS];
    double mechanical_strain[CCX_SOLID_COMPONENTS];
    double delta_temperature;
    double shape_temperature;
    double point_temperature;
    double point_poisson;
    CcxMaterial resolved_material;
    double volume_weight = 0.0;
    double radius = 0.0;
    int dof_count;
    int point;
    int i;
    int j;
    int status;
    int plane_strain;

    if (geometry == NULL || material == NULL || nodal_displacement == NULL ||
        points == NULL || point_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体积分结果输入为空");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL || rule->point_count > point_capacity) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体积分结果容量不足");
        return error->code;
    }
    plane_strain = solid_plane_strain_type(geometry->type);
    dof_count = geometry->node_count * geometry->dof_per_node;
    for (point = 0; point < rule->point_count; ++point) {
        result = &points[point];
        memset(result, 0, sizeof(*result));
        result->natural[0] = rule->points[point].natural[0];
        result->natural[1] = rule->points[point].natural[1];
        result->natural[2] = rule->points[point].natural[2];
        result->weight = rule->points[point].weight;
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
        point_temperature = solid_point_temperature(geometry, &shape);
        status = solid_material_matrix(geometry, material, point_temperature,
                                       d_matrix, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_material_resolve_temperature(
            material, point_temperature, &resolved_material, error);
        if (status != CCX_OK) {
            return status;
        }
        point_poisson = resolved_material.poisson;
        build_b_matrix(geometry, &shape, radius, b_matrix);
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            result->strain[i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                result->strain[i] += b_matrix[i][j] * nodal_displacement[j];
            }
        }
        delta_temperature = 0.0;
        if (nodal_temperature_change != NULL) {
            for (i = 0; i < geometry->node_count; ++i) {
                delta_temperature += shape.shape[i] *
                                     nodal_temperature_change[i];
            }
        }
        if (material->expansion_temperature_dependent &&
            !geometry->temperature_defined && delta_temperature != 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "温度相关热膨胀需要设置实体节点温度");
            return error->code;
        }
        status = ccx_elastic_thermal_strain_temperature(
            material, point_temperature,
            point_temperature - delta_temperature, thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            mechanical_strain[i] = result->strain[i] - thermal_strain[i];
        }
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            result->stress[i] = 0.0;
            for (j = 0; j < CCX_SOLID_COMPONENTS; ++j) {
                result->stress[i] +=
                    d_matrix[i * CCX_SOLID_COMPONENTS + j] *
                    mechanical_strain[j];
            }
        }
        if (geometry->dimension == 2 && !plane_strain &&
            !ccx_element_type_is_axisymmetric(geometry->type)) {
            shape_temperature = thermal_strain[2];
            result->strain[2] =
                (1.0 + point_poisson) / (1.0 - point_poisson) *
                    shape_temperature -
                point_poisson / (1.0 - point_poisson) *
                    (result->strain[0] + result->strain[1]);
            result->stress[2] = 0.0;
        }
    }
    *point_count = rule->point_count;
    return CCX_OK;
}

/*
 * 返回形状函数族各节点的自然坐标。
 * family：形状函数族；node：节点序号；natural：输出三个自然坐标。
 * 返回值：有效返回 1，无效返回 0。
 */
static int node_natural_coordinates(CcxShapeFamily family, int node,
                                    double natural[3])
{
    const double (*table)[3] = NULL;
    int count = 0;

    switch (family) {
    case CCX_SHAPE_TRI3:
        table = tri3_node_natural;
        count = 3;
        break;
    case CCX_SHAPE_QUAD4:
        table = quad4_node_natural;
        count = 4;
        break;
    case CCX_SHAPE_TRI6:
        table = tri6_node_natural;
        count = 6;
        break;
    case CCX_SHAPE_QUAD8:
        table = quad8_node_natural;
        count = 8;
        break;
    case CCX_SHAPE_TET4:
        table = tet4_node_natural;
        count = 4;
        break;
    case CCX_SHAPE_HEX8:
        table = hex8_node_natural;
        count = 8;
        break;
    case CCX_SHAPE_TET10:
        table = tet10_node_natural;
        count = 10;
        break;
    case CCX_SHAPE_HEX20:
        table = hex20_node_natural;
        count = 20;
        break;
    case CCX_SHAPE_WEDGE6:
        table = wedge6_node_natural;
        count = 6;
        break;
    case CCX_SHAPE_WEDGE15:
        table = wedge15_node_natural;
        count = 15;
        break;
    default:
        return 0;
    }
    if (node < 0 || node >= count) {
        return 0;
    }
    natural[0] = table[node][0];
    natural[1] = table[node][1];
    natural[2] = table[node][2];
    return 1;
}

/*
 * 计算应力/应变外推所用的自然坐标多项式基函数。
 * family：形状函数族；natural：自然坐标；basis：输出基函数值。
 * 返回值：基函数项数；不支持的类型返回 0。
 */
static int polynomial_basis(CcxShapeFamily family, const double natural[3],
                            double basis[27])
{
    double r = natural[0];
    double s = natural[1];
    double t = natural[2];
    int count = 0;
    int a;
    int b;
    int c;

    if (family == CCX_SHAPE_TRI3 || family == CCX_SHAPE_TET4) {
        basis[0] = 1.0;
        return 1;
    }
    if (family == CCX_SHAPE_TRI6) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        return 3;
    }
    if (family == CCX_SHAPE_TET10) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = t;
        return 4;
    }
    if (family == CCX_SHAPE_QUAD4) {
        for (a = 0; a <= 1; ++a) {
            for (b = 0; b <= 1; ++b) {
                basis[count++] = pow(r, (double)a) * pow(s, (double)b);
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_QUAD8) {
        for (a = 0; a <= 2; ++a) {
            for (b = 0; b <= 2; ++b) {
                basis[count++] = pow(r, (double)a) * pow(s, (double)b);
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_HEX8) {
        for (a = 0; a <= 1; ++a) {
            for (b = 0; b <= 1; ++b) {
                for (c = 0; c <= 1; ++c) {
                    basis[count++] = pow(r, (double)a) * pow(s, (double)b) *
                                     pow(t, (double)c);
                }
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_HEX20) {
        for (a = 0; a <= 2; ++a) {
            for (b = 0; b <= 2; ++b) {
                for (c = 0; c <= 2; ++c) {
                    basis[count++] = pow(r, (double)a) * pow(s, (double)b) *
                                     pow(t, (double)c);
                }
            }
        }
        return count;
    }
    if (family == CCX_SHAPE_WEDGE6) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = t;
        return 4;
    }
    if (family == CCX_SHAPE_WEDGE15) {
        basis[0] = 1.0;
        basis[1] = r;
        basis[2] = s;
        basis[3] = r * r;
        basis[4] = s * s;
        basis[5] = r * s;
        basis[6] = t;
        basis[7] = r * t;
        basis[8] = s * t;
        return 9;
    }
    return 0;
}

/*
 * 用高斯-约当消元求小规模方阵逆矩阵。
 * matrix：输入方阵，按行存储；size：矩阵阶数；inverse：输出逆矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，奇异或分配失败返回相应错误码。
 */
static int invert_square(const double *matrix, int size, double *inverse,
                         CcxError *error)
{
    double *augmented;
    double *row_i;
    double *row_pivot;
    double pivot;
    double factor;
    double temp;
    int i;
    int j;
    int k;
    int pivot_row;

    augmented = (double *)calloc((size_t)size * (size_t)(2 * size),
                                 sizeof(*augmented));
    if (augmented == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配外推矩阵失败");
        return error->code;
    }
    for (i = 0; i < size; ++i) {
        for (j = 0; j < size; ++j) {
            augmented[i * (2 * size) + j] = matrix[i * size + j];
        }
        augmented[i * (2 * size) + size + i] = 1.0;
    }
    for (k = 0; k < size; ++k) {
        pivot_row = k;
        for (i = k + 1; i < size; ++i) {
            if (fabs(augmented[i * (2 * size) + k]) >
                fabs(augmented[pivot_row * (2 * size) + k])) {
                pivot_row = i;
            }
        }
        pivot = augmented[pivot_row * (2 * size) + k];
        if (fabs(pivot) <= CCX_MATRIX_SINGULAR_TOL) {
            free(augmented);
            ccx_error_set(error, CCX_ERR_MODEL, 0, "积分点外推矩阵奇异");
            return error->code;
        }
        if (pivot_row != k) {
            for (j = 0; j < 2 * size; ++j) {
                temp = augmented[k * (2 * size) + j];
                augmented[k * (2 * size) + j] =
                    augmented[pivot_row * (2 * size) + j];
                augmented[pivot_row * (2 * size) + j] = temp;
            }
        }
        row_pivot = &augmented[k * (2 * size)];
        for (j = 0; j < 2 * size; ++j) {
            row_pivot[j] /= pivot;
        }
        for (i = 0; i < size; ++i) {
            if (i == k) {
                continue;
            }
            factor = augmented[i * (2 * size) + k];
            if (factor == 0.0) {
                continue;
            }
            row_i = &augmented[i * (2 * size)];
            for (j = 0; j < 2 * size; ++j) {
                row_i[j] -= factor * row_pivot[j];
            }
        }
    }
    for (i = 0; i < size; ++i) {
        for (j = 0; j < size; ++j) {
            inverse[i * size + j] =
                augmented[i * (2 * size) + size + j];
        }
    }
    free(augmented);
    return CCX_OK;
}

/*
 * 选择节点外推所用的多项式基函数族。
 * geometry：实体单元几何。C3D20R 虽使用 20 节点形状函数族，但只有 8 个减缩
 * 积分点，因此外推基函数采用与 HEX8 相同的 8 项三线性基；其他类型沿用形状
 * 函数族。CAX8R 使用 8 节点形状函数族但只有 4 个 2x2 积分点，外推基函数
 * 采用与 QUAD4 相同的 4 项双线性基。返回值：用于多项式基函数的形状函数族。
 */
static CcxShapeFamily extrapolation_basis_family(
    const CcxSolidGeometry *geometry)
{
    if (geometry->type == CCX_ELEMENT_C3D20R) {
        return CCX_SHAPE_HEX8;
    }
    if (geometry->type == CCX_ELEMENT_CAX8R) {
        return CCX_SHAPE_QUAD4;
    }
    return geometry->info->family;
}

/*
 * 把积分点结果按形状函数族外推到单元节点并输出节点值。
 * geometry：实体单元几何；point_values：按积分点连续存放的多分量结果；
 * point_count：积分点数量；nodal_results：输出节点结果；component_count：分量数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_solid_extrapolate_to_nodes(const CcxSolidGeometry *geometry,
                                   const double *point_values, int point_count,
                                   double *nodal_results, int component_count,
                                   CcxError *error)
{
    const CcxQuadratureRule *rule;
    double *vandermonde = NULL;
    double *normal = NULL;
    double *inverse = NULL;
    double *tmp = NULL;
    double *weights = NULL;
    double basis[27];
    double node_basis[27];
    double natural[3];
    int basis_count;
    int i;
    int j;
    int k;
    int l;
    int component;
    int status;
    CcxShapeFamily basis_family;

    if (geometry == NULL || point_values == NULL || nodal_results == NULL ||
        point_count <= 0 || component_count <= 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推输入无效");
        return error->code;
    }
    rule = ccx_solid_quadrature(geometry->type);
    if (rule == NULL || rule->point_count != point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推积分点数量不符");
        return error->code;
    }
    if (point_count == 1) {
        memset(nodal_results, 0,
               (size_t)geometry->node_count * (size_t)component_count *
                   sizeof(*nodal_results));
        for (i = 0; i < geometry->node_count; ++i) {
            for (component = 0; component < component_count; ++component) {
                nodal_results[(size_t)i * (size_t)component_count +
                              (size_t)component] =
                    point_values[component];
            }
        }
        return CCX_OK;
    }
    natural[0] = 0.0;
    natural[1] = 0.0;
    natural[2] = 0.0;
    basis_family = extrapolation_basis_family(geometry);
    basis_count = polynomial_basis(basis_family, natural, basis);
    if (basis_count <= 0 || basis_count > point_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点外推基函数数量不符");
        return error->code;
    }
    vandermonde = (double *)calloc((size_t)point_count * (size_t)basis_count,
                                   sizeof(*vandermonde));
    normal = (double *)calloc((size_t)basis_count * (size_t)basis_count,
                              sizeof(*normal));
    inverse = (double *)calloc((size_t)basis_count * (size_t)basis_count,
                               sizeof(*inverse));
    tmp = (double *)calloc((size_t)basis_count, sizeof(*tmp));
    weights = (double *)calloc((size_t)point_count, sizeof(*weights));
    if (vandermonde == NULL || normal == NULL || inverse == NULL ||
        tmp == NULL || weights == NULL) {
        free(vandermonde);
        free(normal);
        free(inverse);
        free(tmp);
        free(weights);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配节点外推数组失败");
        return error->code;
    }
    for (i = 0; i < point_count; ++i) {
        polynomial_basis(basis_family, rule->points[i].natural, basis);
        for (j = 0; j < basis_count; ++j) {
            vandermonde[i * basis_count + j] = basis[j];
        }
    }
    for (i = 0; i < point_count; ++i) {
        for (j = 0; j < basis_count; ++j) {
            for (k = 0; k < basis_count; ++k) {
                normal[j * basis_count + k] +=
                    vandermonde[i * basis_count + j] *
                    vandermonde[i * basis_count + k];
            }
        }
    }
    status = invert_square(normal, basis_count, inverse, error);
    if (status != CCX_OK) {
        free(vandermonde);
        free(normal);
        free(inverse);
        free(tmp);
        free(weights);
        return status;
    }
    memset(nodal_results, 0,
           (size_t)geometry->node_count * (size_t)component_count *
               sizeof(*nodal_results));
    for (i = 0; i < geometry->node_count; ++i) {
        if (!node_natural_coordinates(geometry->info->family, i, natural)) {
            free(vandermonde);
            free(normal);
            free(inverse);
            free(tmp);
            free(weights);
            ccx_error_set(error, CCX_ERR_MODEL, 0, "节点自然坐标表无效");
            return error->code;
        }
        polynomial_basis(basis_family, natural, node_basis);
        for (l = 0; l < basis_count; ++l) {
            tmp[l] = 0.0;
            for (k = 0; k < basis_count; ++k) {
                tmp[l] += node_basis[k] * inverse[k * basis_count + l];
            }
        }
        for (j = 0; j < point_count; ++j) {
            weights[j] = 0.0;
            for (l = 0; l < basis_count; ++l) {
                weights[j] += tmp[l] * vandermonde[j * basis_count + l];
            }
        }
        for (component = 0; component < component_count; ++component) {
            for (j = 0; j < point_count; ++j) {
                nodal_results[i * component_count + component] +=
                    weights[j] * point_values[j * component_count + component];
            }
        }
    }
    free(vandermonde);
    free(normal);
    free(inverse);
    free(tmp);
    free(weights);
    return CCX_OK;
}
