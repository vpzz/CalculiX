#ifndef CCX_C_CONNECTION_H
#define CCX_C_CONNECTION_H

#include "model.h"

int ccx_connection_stiffness(const CcxElement *element,
                             const double coordinates[][3],
                             double *stiffness, CcxError *error);
int ccx_connection_damping(const CcxElement *element,
                           const double coordinates[][3],
                           double *damping, CcxError *error);
int ccx_connection_damping_coefficient(const CcxElement *element,
                                       const double coordinates[][3],
                                       double coefficient, double *damping,
                                       CcxError *error);
int ccx_connection_nonlinear_internal(const CcxModel *model,
                                      const CcxElement *element,
                                      const double coordinates[][3],
                                      const double *u_local,
                                      double temperature,
                                      double *f_local, double *k_local,
                                      CcxError *error);

#endif
