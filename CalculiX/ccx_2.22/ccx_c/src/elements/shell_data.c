/*
 * 壳单元：模块内部共享常量表。
 */

#include "shell_internal.h"

const CcxQuadraturePoint shell_tri1_points[] = {
    {{1.0 / 3.0, 1.0 / 3.0, 0.0}, 0.5}
};

const CcxQuadraturePoint shell_tri3_points[] = {
    {{1.0 / 6.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{2.0 / 3.0, 1.0 / 6.0, 0.0}, 1.0 / 6.0},
    {{1.0 / 6.0, 2.0 / 3.0, 0.0}, 1.0 / 6.0}
};

/*
 * S6 壳单元六点三角积分规则（四次精确，权重和为参考三角形面积 0.5）。
 * 用于二次三角形自由度下的一致质量积分与钻孔稳定积分，保证 6 节点
 * 形函数矩阵满秩；面内膜/弯结果仍使用三点规则。
 */
const CcxQuadraturePoint shell_tri6_points[] = {
    {{0.091576213509771, 0.091576213509771, 0.0},
     0.054975871827661},
    {{0.816847572980459, 0.091576213509771, 0.0},
     0.054975871827661},
    {{0.091576213509771, 0.816847572980459, 0.0},
     0.054975871827661},
    {{0.445948490915965, 0.445948490915965, 0.0},
     0.1116907948390055},
    {{0.108103018168070, 0.445948490915965, 0.0},
     0.1116907948390055},
    {{0.445948490915965, 0.108103018168070, 0.0},
     0.1116907948390055}
};

const CcxQuadraturePoint shell_quad2_points[] = {
    {{-CCX_SHELL_INV_SQRT3, -CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{CCX_SHELL_INV_SQRT3, -CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{CCX_SHELL_INV_SQRT3, CCX_SHELL_INV_SQRT3, 0.0}, 1.0},
    {{-CCX_SHELL_INV_SQRT3, CCX_SHELL_INV_SQRT3, 0.0}, 1.0}
};

const CcxQuadraturePoint shell_quad_center_points[] = {
    {{0.0, 0.0, 0.0}, 4.0}
};

const CcxQuadraturePoint shell_quad3_points[] = {
    {{-CCX_SHELL_GAUSS3, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{0.0, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_OUTER},
    {{CCX_SHELL_GAUSS3, -CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{-CCX_SHELL_GAUSS3, 0.0, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_CENTER},
    {{0.0, 0.0, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_CENTER},
    {{CCX_SHELL_GAUSS3, 0.0, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_CENTER},
    {{-CCX_SHELL_GAUSS3, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER},
    {{0.0, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_CENTER * CCX_SHELL_W3_OUTER},
    {{CCX_SHELL_GAUSS3, CCX_SHELL_GAUSS3, 0.0},
     CCX_SHELL_W3_OUTER * CCX_SHELL_W3_OUTER}
};
