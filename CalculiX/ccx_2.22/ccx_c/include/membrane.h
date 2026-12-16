#ifndef CCX_C_MEMBRANE_H
#define CCX_C_MEMBRANE_H

#include "element.h"
#include "model.h"

/*
 * 三维空间中平面薄膜单元几何。
 * axes 三行为局部坐标轴 x、y、z 在整体坐标中的分量，局部 z 轴为本构
 * 平面法向；origin 为局部原点（第一个节点整体坐标）；node_xy 为各节点
 * 在局部参考平面中的二维坐标；thickness 为截面厚度，由 *MEMBRANE SECTION
 * 厚度数据行给出。
 */
typedef struct CcxMembraneGeometry {
    CcxElementType type;                    /* M3D3、M3D4 或 M3D8。 */
    const CcxElementTypeInfo *info;         /* 单元类型静态信息。 */
    int node_count;                         /* 单元节点数。 */
    double thickness;                       /* 薄膜厚度。 */
    double axes[3][3];                      /* 局部坐标轴在整体坐标中的分量。 */
    double origin[3];                       /* 局部坐标系原点（整体坐标）。 */
    double node_xy[CCX_MAX_ELEMENT_NODES][2]; /* 节点局部参考平面坐标。 */
} CcxMembraneGeometry;

int ccx_membrane_geometry_init(CcxElementType type,
                               const double coordinates[][3], int node_count,
                               double thickness, CcxMembraneGeometry *geometry,
                               CcxError *error);
int ccx_membrane_quadrature(CcxElementType type,
                            const CcxQuadraturePoint **points, int *count);
int ccx_membrane_point_basis(const CcxMembraneGeometry *geometry,
                             double r, double s, double *shape,
                             double dshape[][2], double *jacobian,
                             CcxError *error);
void ccx_membrane_global_to_local(const CcxMembraneGeometry *geometry,
                                  const double *global_values,
                                  double *local_values);
void ccx_membrane_local_to_global(const CcxMembraneGeometry *geometry,
                                  const double *local_values,
                                  double *global_values);
int ccx_membrane_plane_stress_matrix(const CcxMaterial *material,
                                     double matrix[3][3], CcxError *error);
int ccx_membrane_thermal_strain(const CcxMaterial *material,
                                double delta_temperature,
                                double thermal[3], CcxError *error);
void ccx_membrane_transform_result(const double axes[3][3],
                                   const double local[6],
                                   double global[6], int is_strain);
int ccx_membrane_stiffness(const CcxMembraneGeometry *geometry,
                           const CcxMaterial *material, double *stiffness,
                           CcxError *error);
int ccx_membrane_mass(const CcxMembraneGeometry *geometry,
                      const CcxMaterial *material, double *mass,
                      CcxError *error);
int ccx_membrane_gravity_load(const CcxMembraneGeometry *geometry,
                              double density, const double acceleration[3],
                              double *load, CcxError *error);
int ccx_membrane_centrifugal_load(const CcxMembraneGeometry *geometry,
                                  double density, double omega_squared,
                                  const double center[3], const double axis[3],
                                  double *load, CcxError *error);
int ccx_membrane_thermal_load(const CcxMembraneGeometry *geometry,
                              const CcxMaterial *material,
                              const double nodal_temperature_change[],
                              double *load, CcxError *error);
int ccx_membrane_integration_results(
    const CcxMembraneGeometry *geometry, const CcxMaterial *material,
    const double *nodal_displacement,
    const double nodal_temperature_change[], CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error);

#endif /* CCX_C_MEMBRANE_H */
