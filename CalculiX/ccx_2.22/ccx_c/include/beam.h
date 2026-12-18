#ifndef CCX_C_BEAM_H
#define CCX_C_BEAM_H

#include "model.h"

/*
 * 梁单元局部坐标系与长度。
 * axes 的三行依次为轴向 t、截面局部 1 方向 n1、截面局部 2 方向 n2；
 * 局部自由度顺序为节点平移 t、n1、n2，再为绕 t、n1、n2 的转角。
 */
typedef struct CcxBeamGeometry {
    int node_count;                         /* 2 对应 B31，3 对应 B32。 */
    double length;                           /* 梁轴线长度。 */
    double axes[3][3];                       /* 局部坐标轴在整体坐标中的分量。 */
} CcxBeamGeometry;

int ccx_beam_geometry(CcxElementType type, const double coordinates[][3],
                      int node_count, const double axis1[3],
                      CcxBeamGeometry *geometry, CcxError *error);
int ccx_beam_stiffness(CcxElementType type, const CcxBeamGeometry *geometry,
                       const CcxSection *section, const CcxMaterial *material,
                       double *stiffness, CcxError *error);
int ccx_beam_mass(CcxElementType type, const CcxBeamGeometry *geometry,
                  const CcxSection *section, const CcxMaterial *material,
                  double *mass, CcxError *error);
int ccx_beam_geometric_stiffness(CcxElementType type,
                                 const CcxBeamGeometry *geometry,
                                 const CcxSection *section,
                                 const CcxMaterial *material,
                                 const double stress[6], double *stiffness,
                                 CcxError *error);
void ccx_beam_global_to_local(const CcxBeamGeometry *geometry,
                              const double *global_values, double *local_values);
int ccx_beam_distributed_load(CcxElementType type,
                              const CcxBeamGeometry *geometry, int local_axis,
                              double magnitude, double *load, CcxError *error);
int ccx_beam_distributed_load_section(CcxElementType type,
                                      const CcxBeamGeometry *geometry,
                                      const CcxSection *section,
                                      int local_axis, double magnitude,
                                      double *load, CcxError *error);
int ccx_beam_gravity_load(CcxElementType type, const CcxBeamGeometry *geometry,
                          const CcxSection *section, double density,
                          const double acceleration[3], double *load,
                          CcxError *error);
int ccx_beam_centrifugal_load(CcxElementType type,
                              const CcxBeamGeometry *geometry,
                              const CcxSection *section,
                              const double node_coordinates[][3],
                              double density, double omega_squared,
                              const double center[3], const double axis[3],
                              double *load, CcxError *error);
int ccx_beam_thermal_load(CcxElementType type,
                          const CcxBeamGeometry *geometry,
                          const CcxSection *section,
                          const CcxMaterial *material,
                          const double nodal_temperature_change[],
                          double *load, CcxError *error);
int ccx_beam_axial_results(CcxElementType type, const CcxBeamGeometry *geometry,
                           const CcxSection *section,
                           const CcxMaterial *material,
                           const double *local_displacement,
                           double thermal_strain,
                           double stress[6], double strain[6],
                           CcxError *error);
int ccx_beam_section_forces(const CcxBeamGeometry *geometry,
                            const CcxSection *section,
                            const double *global_internal_forces,
                            double *section_forces, CcxError *error);
int beam_centroid_offset(const CcxSection *section, double *r1,
                         double *r2, CcxError *error);

#endif
