#ifndef CCX_C_SHELL_H
#define CCX_C_SHELL_H

#include "element.h"
#include "model.h"

/*
 * 平壳单元几何。
 * axes 三行为局部 x、y、z 轴在整体坐标中的分量，局部 z 轴为壳法向；
 * node_xy 保存节点在壳中面局部坐标系中的两个平面坐标；
 * node_thickness 保存各节点厚度，variable_thickness 非零表示厚度随面内坐标
 * 按形函数线性插值，否则使用统一的 thickness。
 * offset 保存中面相对参考面的有符号偏移比例（厚度分数），正号沿局部 z 轴
 * （壳正法向）偏移，积分点几何偏移距离为 offset * t(ξ)，等厚时退化为
 * offset * thickness。
 * has_material_axes 非零表示壳截面通过 *SHELL SECTION,ORIENTATION 指定了
 * 材料局部方向；material_axes[a][j] 为材料局部轴 j 在壳局部坐标 a 方向的
 * 方向余弦（第 j 列为材料轴 j 在壳局部坐标系中的单位向量），无方向时为
 * 单位阵。
 * material_cylindrical_defined 非零表示壳截面方向为
 * *ORIENTATION,SYSTEM=CYLINDRICAL；此时不设置常量 material_axes，逐积分点
 * 材料轴由积分点整体坐标按圆柱轴定义计算：material_axis_origin 为轴线上
 * 一点（整体坐标），material_axis_direction 为归一化轴向单位向量。
 */
typedef struct CcxShellGeometry {
    CcxElementType type;                    /* S3、S4、S4R、S6、S8 或 S8R。 */
    const CcxElementTypeInfo *info;         /* 单元类型静态信息。 */
    int node_count;                         /* 壳节点数。 */
    double thickness;                       /* 壳厚度。 */
    double offset;                          /* 中面偏移比例（厚度分数）。 */
    int variable_thickness;                 /* 非零表示使用逐节点插值厚度。 */
    double node_thickness[CCX_MAX_ELEMENT_NODES]; /* 各节点壳厚度。 */
    double axes[3][3];                      /* 局部坐标轴。 */
    double origin[3];                       /* 壳局部坐标原点，即第一个节点的整体坐标。 */
    double node_xy[CCX_MAX_ELEMENT_NODES][2]; /* 节点局部平面坐标。 */
    int has_material_axes;                  /* 非零表示材料轴已由截面方向设置。 */
    double material_axes[3][3];             /* 材料局部轴在壳局部坐标中的方向余弦。 */
    int material_cylindrical_defined;       /* 非零表示使用圆柱坐标系材料方向。 */
    double material_axis_origin[3];         /* 圆柱轴线上一点（整体坐标）。 */
    double material_axis_direction[3];      /* 归一化圆柱轴向单位向量。 */
} CcxShellGeometry;

int ccx_shell_geometry_init(CcxElementType type,
                            const double coordinates[][3], int node_count,
                            double thickness, CcxShellGeometry *geometry,
                            CcxError *error);
int ccx_shell_geometry_init_offset(CcxElementType type,
                                   const double coordinates[][3],
                                   int node_count, double thickness,
                                   double offset, CcxShellGeometry *geometry,
                                   CcxError *error);
int ccx_shell_geometry_init_nodal(CcxElementType type,
                                  const double coordinates[][3],
                                  int node_count, double thickness,
                                  const double *nodal_thickness,
                                  CcxShellGeometry *geometry,
                                  CcxError *error);
int ccx_shell_geometry_init_nodal_offset(CcxElementType type,
                                         const double coordinates[][3],
                                         int node_count, double thickness,
                                         const double *nodal_thickness,
                                         double offset,
                                         CcxShellGeometry *geometry,
                                         CcxError *error);
int ccx_shell_geometry_set_material_axes(CcxShellGeometry *geometry,
                                         const double axes[9],
                                         CcxError *error);
int ccx_shell_geometry_set_orientation(CcxShellGeometry *geometry,
                                       const double orientation_axes[9],
                                       CcxError *error);
int ccx_shell_geometry_set_cylindrical_orientation(
    CcxShellGeometry *geometry, const double axis_origin[3],
    const double axis_direction[3], CcxError *error);
int ccx_shell_geometry_apply_section_orientation(
    const CcxModel *model, const CcxElement *element,
    const CcxSection *section, CcxShellGeometry *geometry,
    CcxError *error);
void ccx_shell_geometry_material_rotation(const CcxShellGeometry *geometry,
                                          double rotation[9]);
int ccx_shell_geometry_material_rotation_at(
    const CcxShellGeometry *geometry, const double point_global[3],
    double rotation[9], CcxError *error);
int ccx_shell_thickness_at(const CcxShellGeometry *geometry,
                           double r, double s, double *thickness,
                           CcxError *error);
int ccx_shell_stiffness(const CcxShellGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error);
int ccx_shell_mass(const CcxShellGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error);
int ccx_shell_geometric_stiffness(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *point_stresses,
                                  int point_count, double *stiffness,
                                  CcxError *error);
int ccx_shell_pressure_load(const CcxShellGeometry *geometry, double pressure,
                            double *load, CcxError *error);
int ccx_shell_gravity_load(const CcxShellGeometry *geometry, double density,
                           const double acceleration[3], double *load,
                           CcxError *error);
int ccx_shell_centrifugal_load(const CcxShellGeometry *geometry,
                               double density, double omega_squared,
                               const double center[3], const double axis[3],
                               double *load, CcxError *error);
int ccx_shell_thermal_load(const CcxShellGeometry *geometry,
                           const CcxMaterial *material,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error);
void ccx_shell_global_to_local(const CcxShellGeometry *geometry,
                               const double *global_values, double *local_values);
int ccx_shell_integration_results(const CcxShellGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *local_displacement,
                                  const double nodal_temperature_change[],
                                  CcxSolidPointResult *points, int point_capacity,
                                  int *point_count, CcxError *error);

#endif
