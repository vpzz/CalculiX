/*
 * 静力能量输出共享辅助声明：线性与几何/材料/接触非线性结果路径共用。
 */

#ifndef ANALYSIS_STATIC_ENERGY_H
#define ANALYSIS_STATIC_ENERGY_H

#include "analysis.h"
#include "element.h"
#include "shell.h"

double ccx_static_energy_density_value(CcxElementCategory category,
                                       const double stress[6],
                                       const double mechanical_strain[6]);
int ccx_static_shell_point_weights(const CcxShellGeometry *geometry,
                                   const CcxSolidPointResult *points,
                                   int point_count, double *weights,
                                   double *volume, CcxError *error);

#endif /* ANALYSIS_STATIC_ENERGY_H */
