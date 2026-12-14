#ifndef CCX_C_CONNECTION_H
#define CCX_C_CONNECTION_H

#include "model.h"

int ccx_connection_stiffness(const CcxElement *element,
                             const double coordinates[][3],
                             double *stiffness, CcxError *error);
int ccx_connection_damping(const CcxElement *element,
                           const double coordinates[][3],
                           double *damping, CcxError *error);

#endif
