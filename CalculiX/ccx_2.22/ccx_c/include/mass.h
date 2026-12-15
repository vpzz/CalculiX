#ifndef CCX_C_MASS_H
#define CCX_C_MASS_H

#include "model.h"

int ccx_mass_local_mass(const CcxElement *element, double *mass,
                        CcxError *error);
int ccx_mass_gravity_load(const CcxElement *element, double magnitude,
                          const double direction[3], double *load,
                          CcxError *error);
int ccx_mass_centrifugal_load(const CcxElement *element,
                              const double coordinates[][3],
                              double omega_squared, const double center[3],
                              const double axis[3], double *load,
                              CcxError *error);

#endif
