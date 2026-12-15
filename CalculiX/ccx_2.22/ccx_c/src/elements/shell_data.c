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

