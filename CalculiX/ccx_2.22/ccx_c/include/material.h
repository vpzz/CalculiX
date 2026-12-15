#ifndef CCX_C_MATERIAL_H
#define CCX_C_MATERIAL_H

#include "model.h"

int ccx_elastic_axial(const CcxMaterial *material, double strain, double *stress,
                      double *tangent, CcxError *error);
int ccx_elastic_axial_temperature(const CcxMaterial *material,
                                  double temperature, double strain,
                                  double *stress, double *tangent,
                                  CcxError *error);

/*
 * 形成各向同性线弹性 6x6 材料矩阵，按 xx、yy、zz、xy、xz、yz 分量排列。
 * dimension=2 时 plane_strain 选择平面应变或平面应力；dimension=3 时使用三维矩阵。
 * stiffness 由调用方提供 36 个 double 的存储空间。
 */
int ccx_elastic_solid_matrix(const CcxMaterial *material, int dimension,
                             int plane_strain, double stiffness[36],
                             CcxError *error);
int ccx_elastic_solid_matrix_temperature(const CcxMaterial *material,
                                         double temperature, int dimension,
                                         int plane_strain,
                                         double stiffness[36],
                                         CcxError *error);

/*
 * 校验 6x6 线弹性刚度矩阵（行主序）为对称正定矩阵。
 * matrix 为 36 个 double 的刚度矩阵；不满足对称或正定条件时返回错误码。
 */
int ccx_elastic_matrix_validate(const double matrix[36], CcxError *error);

/*
 * 判断材料是否定义了各向异性或正交各向异性线弹性。
 * material 为材料对象；是则返回 1，否则返回 0。
 */
int ccx_material_is_anisotropic_elastic(const CcxMaterial *material);

/*
 * 计算常热膨胀系数下的总热应变向量。
 * temperature_change 为当前温度减初始温度；strain 输出六个热应变分量。
 */
int ccx_elastic_thermal_strain(const CcxMaterial *material,
                               double temperature_change, double strain[6],
                               CcxError *error);
int ccx_elastic_thermal_strain_temperature(const CcxMaterial *material,
                                           double current_temperature,
                                           double initial_temperature,
                                           double strain[6], CcxError *error);

int ccx_material_elastic_properties(const CcxMaterial *material,
                                    double temperature, double *young,
                                    double *poisson, CcxError *error);
int ccx_material_expansion_coefficient(const CcxMaterial *material,
                                       double temperature, double *expansion,
                                       CcxError *error);
int ccx_material_creep_properties(const CcxMaterial *material,
                                  double temperature, double *a, double *n,
                                  double *m, CcxError *error);
int ccx_material_resolve_temperature(const CcxMaterial *material,
                                     double temperature,
                                     CcxMaterial *resolved, CcxError *error);

#endif
