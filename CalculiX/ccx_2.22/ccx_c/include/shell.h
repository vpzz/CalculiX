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
/*
 * 复合壳单层几何数据。
 * thickness 为层厚度；z_center 为层中心相对壳总厚度中面的坐标（层按输入
 * 顺序自底向上，第一层位于 -t_total/2 一侧）；material 指向该层材料；
 * orientation_index 为层材料方向索引（-1 表示未指定）；integration_points
 * 为输入积分点字段（0 表示未指定）；has_material_axes/material_axes 与
 * material_cylindrical_defined/axis 字段保存该层解析后的材料方向约定，
 * 与单层壳的截面方向字段含义一致。
 */
typedef struct CcxShellCompositeLayer {
    double thickness;                       /* 层厚度。 */
    double z_center;                        /* 层中心相对总厚度中面的 z 坐标。 */
    const CcxMaterial *material;            /* 层材料指针。 */
    ccx_int orientation_index;              /* 层材料方向索引，-1 表示无。 */
    int integration_points;                 /* 输入积分点字段，0 表示未指定。 */
    int has_material_axes;                  /* 非零表示该层有常量材料轴旋转。 */
    double material_axes[3][3];             /* 该层材料轴在壳局部坐标中的方向余弦。 */
    int material_cylindrical_defined;       /* 非零表示该层使用圆柱材料方向。 */
    double material_axis_origin[3];         /* 该层圆柱轴线上一点（整体坐标）。 */
    double material_axis_direction[3];      /* 该层归一化圆柱轴向。 */
} CcxShellCompositeLayer;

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
    int composite;                          /* 非零表示复合层合壳。 */
    int composite_layer_count;              /* 复合壳层数。 */
    CcxShellCompositeLayer composite_layers[CCX_SHELL_MAX_LAYERS]; /* 复合层数据。 */
    double composite_temperature;           /* 复合壳单元平均当前总温度。 */
    double composite_initial_temperature;   /* 复合壳单元平均初始总温度。 */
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
int ccx_shell_pressure_load_follower(const CcxShellGeometry *geometry,
                                     const double *nodal_displacement,
                                     double pressure, double *load,
                                     double *stiffness,
                                     int symmetrize_stiffness,
                                     CcxError *error);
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
int ccx_shell_result_point_count(CcxElementType type,
                                 const CcxSection *section, int *count,
                                 CcxError *error);
int ccx_shell_geometry_init_composite(
    CcxElementType type, const double coordinates[][3], int node_count,
    const CcxMaterial *const *materials, const double *thicknesses,
    const int *integration_points, int layer_count,
    CcxShellGeometry *geometry, CcxError *error);
int ccx_shell_geometry_build(const CcxModel *model, const CcxElement *element,
                             const CcxSection *section,
                             const double *total_temperature,
                             CcxShellGeometry *geometry, CcxError *error);
int ccx_shell_geometry_set_composite_orientation(
    CcxShellGeometry *geometry, int layer, const double orientation_axes[9],
    CcxError *error);
int ccx_shell_geometry_set_composite_cylindrical_orientation(
    CcxShellGeometry *geometry, int layer, const double axis_origin[3],
    const double axis_direction[3], CcxError *error);
int ccx_shell_geometry_set_composite_temperature(
    CcxShellGeometry *geometry, double current_temperature,
    double initial_temperature, CcxError *error);
int ccx_shell_composite_abd(const CcxShellGeometry *geometry,
                            const double *point_global, double A[3][3],
                            double B[3][3], double D[3][3], double *shear,
                            CcxError *error);
int ccx_shell_composite_thermal_resultants(
    const CcxShellGeometry *geometry, const double *point_global,
    double delta_temperature, double N[3], double M[3], CcxError *error);

#endif
