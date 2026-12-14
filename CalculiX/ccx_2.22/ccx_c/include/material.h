#ifndef CCX_C_MATERIAL_H
#define CCX_C_MATERIAL_H

#include "model.h"

int ccx_elastic_axial(const CcxMaterial *material, double strain, double *stress,
                      double *tangent, CcxError *error);

#endif
