/*
 * 壳单元模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef SHELL_INTERNAL_H
#define SHELL_INTERNAL_H

#include "shell.h"
#include "material.h"
#include <math.h>
#include <string.h>

#define CCX_SHELL_INV_SQRT3 0.57735026918962576451
#define CCX_SHELL_GAUSS3 0.77459666924148337704
#define CCX_SHELL_W3_OUTER 0.55555555555555555556
#define CCX_SHELL_W3_CENTER 0.88888888888888888889

extern const CcxQuadraturePoint shell_tri1_points[1];
extern const CcxQuadraturePoint shell_tri3_points[3];
extern const CcxQuadraturePoint shell_tri6_points[6];
extern const CcxQuadraturePoint shell_quad2_points[4];
extern const CcxQuadraturePoint shell_quad_center_points[1];
extern const CcxQuadraturePoint shell_quad3_points[9];

/* 模块内部跨文件函数声明。 */
int shell_rule(CcxElementType type, int shear, const CcxQuadraturePoint **points, int *count);
int shell_drill_rule(CcxElementType type, const CcxQuadraturePoint **points, int *count);
int shell_mass_rule(CcxElementType type, const CcxQuadraturePoint **points, int *count);
double shell_shape_thickness(const CcxShellGeometry *geometry, const double *shape);
int shell_point_basis(const CcxShellGeometry *geometry, double r, double s, double *shape, double dshape[][2], double *jacobian, CcxError *error);
void shell_shape_natural(const CcxShellGeometry *geometry, double r, double s, double *shape, double dnatural[][2]);
void shell_shape_global_point(const CcxShellGeometry *geometry, const double *shape, double point[3]);
void ccx_shell_local_to_global(const CcxShellGeometry *geometry, const double *local_values, double *global_values);
void shell_drill_basis(const CcxShellGeometry *geometry, const double *shape, double dshape[][2], double point_offset, const double offset_gradient[2], double *drill_basis);
int shell_shear_modulus(const CcxShellGeometry *geometry, const CcxMaterial *material, const double *point_global, double *shear, CcxError *error);
int shell_plane_stress_matrix(const CcxShellGeometry *geometry, const CcxMaterial *material, const double *point_global, double matrix[3][3], CcxError *error);
int shell_thermal_strain(const CcxShellGeometry *geometry, const CcxMaterial *material, const double *point_global, double delta_temperature, double strain[6], CcxError *error);
int shell_strain_matrices(const CcxShellGeometry *geometry, double r, double s, double bm[3][CCX_MAX_ELEMENT_DOFS], double bb[3][CCX_MAX_ELEMENT_DOFS], double bs[2][CCX_MAX_ELEMENT_DOFS], double *jacobian, CcxError *error);
void shell_transform_matrix(const CcxShellGeometry *geometry, int dof_count, const double *local, double *global);
void shell_transform_result(const double axes[3][3], const double local[6], double global[6], int is_strain);
int shell_composite_stiffness(const CcxShellGeometry *geometry, double *stiffness, CcxError *error);
int shell_composite_mass(const CcxShellGeometry *geometry, double *mass, CcxError *error);
int shell_composite_thermal_load(const CcxShellGeometry *geometry, const double *nodal_temperature_change, double *load, CcxError *error);
int shell_composite_integration_results(const CcxShellGeometry *geometry, const double *local_displacement, const double *nodal_temperature_change, CcxSolidPointResult *points, int point_capacity, int *point_count, CcxError *error);
int shell_composite_area_density(const CcxShellGeometry *geometry, double *area_density, CcxError *error);

#endif /* SHELL_INTERNAL_H */
