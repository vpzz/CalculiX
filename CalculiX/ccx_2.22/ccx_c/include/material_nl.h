#ifndef CCX_C_MATERIAL_NL_H
#define CCX_C_MATERIAL_NL_H

#include "model.h"

/*
 * 积分点材料历史变量。
 * 塑性应变按 xx、yy、zz、xy、xz、yz 顺序保存，其中剪切分量为工程塑性应变；
 * equivalent_plastic_strain 为累积等效塑性应变。
 */
typedef struct CcxMaterialHistory {
    double plastic_strain[6];         /* 工程应变形式的塑性应变。 */
    double equivalent_plastic_strain; /* 累积等效塑性应变。 */
    double back_stress[6];            /* 随动硬化背应力六分量（应力形式，偏量，剪切分量为应力分量）。 */
    double creep_strain[6];           /* 工程应变形式的蠕变应变，体积不可压缩。 */
    double equivalent_creep_strain;   /* 累积等效蠕变应变。 */
    double plastic_strain_rate;       /* 最近一次增量塑性应变率 dep/dt，不输出 SDV。 */
    double mohr_previous_equivalent_plastic_strain; /* Mohr-Coulomb 最近增量开始时的等效塑性应变，用于结果恢复。 */
} CcxMaterialHistory;

/*
 * 单个积分点材料更新的返回数据。
 * stress 与 tangent 对应输入的总应变；history 为更新后的试验历史，
 * 只有增量被接受后才写回已提交历史。
 */
typedef struct CcxMaterialPointResult {
    double stress[6];                 /* 应力六分量。 */
    double tangent[36];               /* 6x6 一致材料切线，行主序。 */
    CcxMaterialHistory history;       /* 更新后的塑性历史。 */
    int plastic;                      /* 本次更新是否发生塑性流动。 */
} CcxMaterialPointResult;

void ccx_material_history_init(CcxMaterialHistory *history);
int ccx_material_is_nonlinear(const CcxMaterial *material);
int ccx_model_has_material_nonlinearity(const CcxModel *model);
int ccx_material_yield_stress(const CcxMaterial *material,
                              double equivalent_plastic_strain,
                              double *yield_stress, double *hardening_slope,
                              CcxError *error);
int ccx_material_hardening_curve_value(const CcxMaterial *material,
                                       int cyclic, double x,
                                       double *value, double *slope,
                                       CcxError *error);
int ccx_material_is_johnson_cook(const CcxMaterial *material);
int ccx_material_solid_update(const CcxMaterial *material,
                              const double strain[6],
                              const CcxMaterialHistory *old_history,
                              CcxMaterialPointResult *result,
                              CcxError *error);
int ccx_material_anisotropic_plastic_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, CcxMaterialPointResult *result,
    CcxError *error);
int ccx_material_mohr_coulomb_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, CcxMaterialPointResult *result,
    CcxError *error);
int ccx_material_mohr_cohesion(const CcxMaterial *material,
                               double equivalent_plastic_strain,
                               double *cohesion, double *slope,
                               CcxError *error);
int ccx_material_anisotropic_creep_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, double time_increment,
    double analysis_time, CcxMaterialPointResult *result,
    CcxError *error);
int ccx_material_solid_update_step(const CcxMaterial *material,
                                   const double strain[6],
                                   const CcxMaterialHistory *old_history,
                                   double time_increment,
                                   double analysis_time,
                                   CcxMaterialPointResult *result,
                                   CcxError *error);
int ccx_material_viscoplastic_update(const CcxMaterial *material,
                                     const double strain[6],
                                     const CcxMaterialHistory *old_history,
                                     double time_increment,
                                     double analysis_time,
                                     CcxMaterialPointResult *result,
                                     CcxError *error);
int ccx_material_plane_stress_update(const CcxMaterial *material,
                                     const double in_plane_strain[3],
                                     const CcxMaterialHistory *old_history,
                                     double time_increment,
                                     double analysis_time,
                                     double *out_of_plane_strain,
                                     CcxMaterialPointResult *result,
                                     CcxError *error);
int ccx_material_johnson_cook_recover(const CcxMaterial *material,
                                      const double strain[6],
                                      const CcxMaterialHistory *old_history,
                                      CcxMaterialPointResult *result,
                                      CcxError *error);
int ccx_material_johnson_cook_update(const CcxMaterial *material,
                                     const double strain[6],
                                     const CcxMaterialHistory *old_history,
                                     double time_increment,
                                     CcxMaterialPointResult *result,
                                     CcxError *error);
int ccx_material_hyperelastic_stress(const CcxMaterial *material,
                                     const double deformation[3][3],
                                     double stress[6], CcxError *error);
int ccx_neo_hooke_stress_tangent(const CcxMaterial *material,
                                 double deformation[3][3],
                                 double stress[6], double tangent[36],
                                 CcxError *error);

#endif
