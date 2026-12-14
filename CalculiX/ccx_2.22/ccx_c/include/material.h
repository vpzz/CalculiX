#ifndef CCX_C_MATERIAL_H
#define CCX_C_MATERIAL_H

#include "model.h"

int ccx_elastic_axial(const CcxMaterial *material, double strain, double *stress,
                      double *tangent, CcxError *error);

/*
 * 形成各向同性线弹性 6x6 材料矩阵，按 xx、yy、zz、xy、xz、yz 分量排列。
 * dimension=2 时 plane_strain 选择平面应变或平面应力；dimension=3 时使用三维矩阵。
 * stiffness 由调用方提供 36 个 double 的存储空间。
 */
int ccx_elastic_solid_matrix(const CcxMaterial *material, int dimension,
                             int plane_strain, double stiffness[36],
                             CcxError *error);

/*
 * 计算常热膨胀系数下的总热应变向量。
 * temperature_change 为当前温度减初始温度；strain 输出六个热应变分量。
 */
int ccx_elastic_thermal_strain(const CcxMaterial *material,
                               double temperature_change, double strain[6],
                               CcxError *error);

#endif
