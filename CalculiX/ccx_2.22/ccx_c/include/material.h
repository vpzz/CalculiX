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
 * 计算各向异性平面应力条件下由面内应变确定的面外正应变 εzz。
 * material：各向异性/正交各向异性/工程常数材料；temperature：查询温度；
 * in_plane_strain：面内工程应变 [εxx,εyy,γxy]；ezz：输出面外正应变；
 * error：错误对象。按完整 6x6 矩阵的 σzz=0 条件
 * εzz=-(D_20*εxx+D_21*εyy+D_23*γxy)/D_22 计算。
 */
int ccx_material_plane_stress_ezz(const CcxMaterial *material,
                                  double temperature,
                                  const double in_plane_strain[3],
                                  double *ezz, CcxError *error);
/*
 * 把完整 6x6 刚度矩阵按 σzz=0 缩聚为面内 3x3 矩阵。
 * full：完整 6x6 矩阵（xx、yy、zz、xy、xz、yz，工程剪应变）；
 * condensed：输出 36 个 double，仅在 xx、yy、xy 位置保存缩聚刚度，
 * 其余分量清零；error：错误对象。返回值：成功返回 CCX_OK，D_22 非正、
 * 缩聚矩阵不对称或非正定返回相应错误码。
 */
int ccx_elastic_matrix_plane_stress_condense(const double full[36],
                                             double condensed[36],
                                             CcxError *error);
/*
 * 由完整 6x6 刚度矩阵和面内机械应变求平面应力面外正应变 εzz。
 * full：完整 6x6 矩阵（可为已旋转到整体坐标的矩阵）；in_plane_strain：
 * 面内工程应变 [εxx,εyy,γxy]；ezz：输出面外正应变；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入为空、D_22 非正或结果非有限返回错误码。
 */
int ccx_elastic_matrix_plane_stress_ezz(const double full[36],
                                        const double in_plane_strain[3],
                                        double *ezz, CcxError *error);

/*
 * 按温度计算各向异性、正交各向异性或工程常数局部 6x6 刚度矩阵。
 * material：各向异性/正交各向异性/工程常数材料；temperature：查询温度，按数据点
 * 分段线性插值并在区间外取端点值；matrix：输出 36 个 double 的局部矩阵；
 * error：错误对象。无温度数据时返回材料常值矩阵；插值后矩阵须对称正定。
 */
int ccx_material_elastic_matrix_temperature(const CcxMaterial *material,
                                            double temperature,
                                            double matrix[36],
                                            CcxError *error);

/*
 * 把局部材料坐标系下的 6x6 刚度矩阵旋转到整体坐标系。
 * local：局部 6x6 矩阵；axes：行主序 3x3 方向余弦，第 j 列为局部轴 j 在
 * 整体坐标中的单位向量；global：输出整体 6x6 矩阵；error：错误对象。
 * 变换按四阶张量 C_global(i,j,k,l)=A(i,a)A(j,b)A(k,c)A(l,d)C_local(a,b,c,d)
 * 计算，剪应变采用工程剪应变，与旧程序 transformatrix 和 4 阶展开约定一致。
 */
int ccx_elastic_matrix_rotate(const double local[36], const double axes[9],
                              double global[36], CcxError *error);

/*
 * 校验 6x6 线弹性刚度矩阵（行主序）为对称正定矩阵。
 * matrix 为 36 个 double 的刚度矩阵；不满足对称或正定条件时返回错误码。
 */
int ccx_elastic_matrix_validate(const double matrix[36], CcxError *error);

/*
 * 判断材料是否定义了各向异性、正交各向异性或工程常数线弹性。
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
/*
 * 按给定温度求材料六分量热膨胀系数向量。
 * material：材料对象；temperature：查询温度；coefficients：输出六个系数，
 * 顺序 xx、yy、zz、xy、xz、yz，后三个为工程剪应变热膨胀系数；
 * error：错误对象。ISO 返回 [a,a,a,0,0,0]，ORTHO 返回
 * [a1,a2,a3,0,0,0]，ANISO 返回六分量。温度相关数据按各分量分段线性插值，
 * 区间外取端点值。返回值：成功返回 CCX_OK，未定义或参数无效返回错误码。
 */
int ccx_material_expansion_coefficients(const CcxMaterial *material,
                                        double temperature,
                                        double coefficients[6],
                                        CcxError *error);
/*
 * 判断材料热膨胀是否按各向同性处理。
 * material：材料对象。返回值：未定义膨胀或类型为各向同性返回 1，
 * 正交各向异性或各向异性膨胀返回 0。
 */
int ccx_material_expansion_is_isotropic(const CcxMaterial *material);
/*
 * 判断材料热膨胀是否包含非零面外剪应变系数（αxz 或 αyz）。
 * material：材料对象。返回值：ANISO 类型且常值或任一温度点的第 5、6 分量
 * 非零返回 1，否则返回 0。
 */
int ccx_material_expansion_has_out_of_plane_shear(const CcxMaterial *material);
/*
 * 把局部材料坐标系下的工程剪应变 Voigt 热应变旋转到整体坐标系。
 * local：局部六分量热应变 xx、yy、zz、xy、xz、yz；axes：行主序 3x3
 * 方向余弦，第 j 列为局部轴 j 在整体坐标中的单位向量，与
 * ccx_elastic_matrix_rotate 约定一致；global：输出整体热应变；error：错误对象。
 * 转换时先把工程剪应变除以 2 得到对称张量，旋转后再把剪分量乘 2。
 * 返回值：成功返回 CCX_OK，输入为空、非有限或结果非有限返回错误码。
 */
int ccx_elastic_thermal_strain_rotate(const double local[6],
                                      const double axes[9],
                                      double global[6], CcxError *error);

int ccx_material_elastic_properties(const CcxMaterial *material,
                                    double temperature, double *young,
                                    double *poisson, CcxError *error);
/*
 * 按给定温度求质量密度。
 * material：材料对象；temperature：查询温度；density：输出密度；
 * error：错误对象。返回值：成功返回 CCX_OK，未定义 *DENSITY、温度无效或
 * 密度非正非有限返回相应错误码。无温度数据时返回常值密度，有温度数据时
 * 按数据点分段线性插值并在区间外取端点值。
 */
int ccx_material_density_temperature(const CcxMaterial *material,
                                     double temperature, double *density,
                                     CcxError *error);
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
