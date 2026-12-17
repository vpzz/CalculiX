/*
 * 实体单元模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef SOLID_INTERNAL_H
#define SOLID_INTERNAL_H

#include "element.h"
#include "material.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_MATRIX_SINGULAR_TOL 1.0e-13
/* 单点减缩积分单元的沙漏控制系数，与沙漏梯度积分共同决定稳定刚度。 */
#define CCX_HOURGLASS_COEFFICIENT 0.01

static const double ccx_pi = 3.14159265358979323846;
static const double ccx_inv_sqrt3 = 0.57735026918962576451;
static const double ccx_gauss3_point = 0.77459666924148337704;
static const double ccx_gauss3_weight_outer = 0.55555555555555555556;
static const double ccx_gauss3_weight_center = 0.88888888888888888889;
static const double ccx_tet10_a = 0.58541019662496845446;
static const double ccx_tet10_b = 0.13819660112501051518;
extern const CcxQuadraturePoint tri1_rule_points[1];
extern const CcxQuadraturePoint tri3_rule_points[3];
extern const CcxQuadraturePoint wedge6_rule_points[6];
extern const CcxQuadraturePoint wedge15_rule_points[12];
/*
 * C3D20 完全积分单元由 20 节点二次温度插值构造三线性近似温度时，
 * 27 个积分点对 20 个节点温度的权重表（按积分点、节点顺序存储）。
 */
extern const double solid_c3d20_temperature_weights[27][20];
extern const CcxQuadraturePoint quad4_rule_points[4];
extern const CcxQuadraturePoint quad1_rule_points[1];
extern const CcxQuadraturePoint hex1_rule_points[1];
extern const CcxQuadratureRule quad4_full_rule;
extern const CcxQuadraturePoint quad8_rule_points[9];
extern const CcxQuadratureRule quad8_full_rule;
extern const CcxQuadraturePoint tet1_rule_points[1];
extern const CcxQuadraturePoint tet4_rule_points[4];
extern const CcxQuadraturePoint hex8_rule_points[8];
extern const CcxQuadratureRule hex8_full_rule;
extern const CcxQuadraturePoint hex20_rule_points[27];
extern const CcxQuadraturePoint hex20r_rule_points[8];
extern const CcxQuadratureRule hex20_full_rule;
extern const CcxQuadratureRule tet4_full_rule;
extern const double tri3_node_natural[3][3];
extern const double quad4_node_natural[4][3];
extern const double tri6_node_natural[6][3];
extern const double quad8_node_natural[8][3];
extern const double tet4_node_natural[4][3];
extern const double hex8_node_natural[8][3];
extern const double tet10_node_natural[10][3];
extern const double hex20_node_natural[20][3];
extern const double wedge6_node_natural[6][3];
extern const double wedge15_node_natural[15][3];

/* 模块内部跨文件函数声明。 */
const CcxQuadratureRule *ccx_solid_quadrature(CcxElementType type);
int solid_plane_strain_type(CcxElementType type);
const CcxQuadratureRule *solid_load_quadrature(CcxElementType type);
const CcxQuadratureRule *solid_implicit_mass_quadrature(CcxElementType type);
int solid_integration_measure(const CcxSolidGeometry *geometry, const CcxSolidShape *shape, double rule_weight, double *volume_weight, double *radius, CcxError *error);
int solid_material_matrix(const CcxSolidGeometry *geometry, const CcxMaterial *material, double temperature, const double point_coordinates[3], double d_matrix[36], CcxError *error);
int solid_material_full_matrix(const CcxSolidGeometry *geometry,
                               const CcxMaterial *material,
                               double temperature,
                               const double point_coordinates[3],
                               double full_matrix[36], CcxError *error);
void solid_point_coordinates(const CcxSolidGeometry *geometry, const CcxSolidShape *shape, double point[3]);
double solid_point_temperature(const CcxSolidGeometry *geometry,
                               const CcxSolidShape *shape, int point_index);
double solid_point_temperature_values(const CcxSolidGeometry *geometry,
                                      const CcxSolidShape *shape,
                                      int point_index, const double values[]);
int solid_point_thermal_strain(const CcxSolidGeometry *geometry,
                               const CcxMaterial *material,
                               double point_temperature,
                               double delta_temperature,
                               const double point_coordinates[3],
                               double thermal_strain[6], CcxError *error);
int solid_hourglass_accumulate(const CcxSolidGeometry *geometry, const CcxMaterial *material, double *stiffness, CcxError *error);
void shape_function_2d(CcxShapeFamily family, int node_count, double r, double s, double *shape, double dshape[][3]);
void shape_function_line(int node_count, double r, double *shape, double *dshape);
int ccx_solid_shape_evaluate(const CcxSolidGeometry *geometry, const CcxQuadraturePoint *point, CcxSolidShape *shape, CcxError *error);
int ccx_solid_mass_shape_evaluate(const CcxSolidGeometry *geometry,
                                  const CcxQuadraturePoint *point,
                                  CcxSolidShape *shape, CcxError *error);
void build_b_matrix(const CcxSolidGeometry *geometry, const CcxSolidShape *shape, double radius, double b_matrix[CCX_SOLID_COMPONENTS] [CCX_MAX_ELEMENT_DOFS]);

#endif /* SOLID_INTERNAL_H */
