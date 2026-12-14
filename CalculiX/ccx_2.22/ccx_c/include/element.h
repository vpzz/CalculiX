#ifndef CCX_C_ELEMENT_H
#define CCX_C_ELEMENT_H

#include "model.h"

typedef struct CcxTrussGeometry {
    double length;
    double direction[3];
} CcxTrussGeometry;

int ccx_truss_geometry(const double node1[3], const double node2[3],
                       CcxTrussGeometry *geometry, CcxError *error);
int ccx_truss_local_stiffness(const CcxTrussGeometry *geometry,
                              const CcxMaterial *material, double area,
                              double stiffness[4], CcxError *error);
int ccx_truss_stiffness(const CcxTrussGeometry *geometry,
                        const CcxMaterial *material, double area,
                        double stiffness[36], CcxError *error);
int ccx_truss_stress(const CcxTrussGeometry *geometry, const CcxMaterial *material,
                     double axial_strain, double stress[6], double *axial_stress,
                     CcxError *error);

#endif
