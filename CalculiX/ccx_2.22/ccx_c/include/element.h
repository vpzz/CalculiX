#ifndef CCX_C_ELEMENT_H
#define CCX_C_ELEMENT_H

#include "model.h"

/*
 * 两节点桁架单元几何量。
 * length 为当前长度，direction 为从节点 1 指向节点 2 的单位向量。
 */
typedef struct CcxTrussGeometry {
    double length;                    /* 桁架单元长度。 */
    double direction[3];              /* 轴向单位方向向量。 */
} CcxTrussGeometry;

/*
 * 三节点二次桁架单个高斯积分点的结果。
 * natural 为轴向自然坐标（-1 到 1）；weight 为高斯权重乘参考长度测度
 * |dX/dxi|；strain、stress、mechanical_strain 为整体坐标六分量张量，
 * 分量顺序为 xx、yy、zz、xy、xz、yz；direction 为参考构型切线单位向量。
 */
typedef struct CcxTruss3PointResult {
    double natural;                    /* 轴向自然坐标。 */
    double weight;                     /* 积分权重乘参考长度测度。 */
    double strain[6];                  /* 整体坐标应变分量。 */
    double stress[6];                  /* 整体坐标应力分量。 */
    double mechanical_strain[6];       /* 机械应变分量。 */
    double axial_strain;               /* 轴向应变标量。 */
    double axial_stress;               /* 轴向应力标量。 */
    double direction[3];               /* 参考切线单位向量。 */
} CcxTruss3PointResult;

/*
 * 实体单元数值积分点。
 * natural 为自然坐标，weight 为积分权重（二维含厚度，三维为体积权重）。
 */
typedef struct CcxQuadraturePoint {
    double natural[3];                /* 二维使用前两项，三维使用三项。 */
    double weight;                    /* 积分权重。 */
} CcxQuadraturePoint;

/*
 * 单元类型对应的积分规则只读视图。
 * points 指向静态积分表，调用方不释放。
 */
typedef struct CcxQuadratureRule {
    int point_count;                  /* 积分点数量。 */
    const CcxQuadraturePoint *points; /* 积分点数组。 */
} CcxQuadratureRule;

/*
 * 实体单元几何与截面信息。
 * 仅复制当前单元的节点坐标和厚度，不引用整个模型。
 */
typedef struct CcxSolidGeometry {
    CcxElementType type;                    /* 单元类型。 */
    const CcxElementTypeInfo *info;         /* 单元类型静态信息视图。 */
    int node_count;                         /* 单元节点数。 */
    int dimension;                          /* 单元空间维数。 */
    int dof_per_node;                       /* 每节点自由度数。 */
    double thickness;                       /* 二维常数厚度或名义厚度，三维单元为 1。 */
    int variable_thickness;                 /* 非零表示二维平面实体按节点厚度插值。 */
    double node_thickness[CCX_MAX_ELEMENT_NODES]; /* 各节点厚度。 */
    double node_coordinates[CCX_MAX_ELEMENT_NODES][3]; /* 节点整体坐标。 */
    double node_temperature[CCX_MAX_ELEMENT_NODES]; /* 节点总温度。 */
    int temperature_defined;                /* 是否已设置节点温度。 */
    double material_rotation[9];            /* 行主序材料局部轴在整体坐标中的方向余弦。 */
    int material_rotation_defined;          /* 是否施加 *ORIENTATION 材料方向变换。 */
    int material_cylindrical_defined;       /* 是否使用随空间变化的圆柱材料方向。 */
    double material_axis_origin[3];         /* 圆柱轴线上一点（整体坐标）。 */
    double material_axis_direction[3];      /* 圆柱轴向单位向量。 */
} CcxSolidGeometry;

/*
 * 某一自然坐标点处的等参形状函数及导数。
 * jacobian_det 为自然坐标到整体坐标的雅可比行列式绝对值。
 */
typedef struct CcxSolidShape {
    double shape[CCX_MAX_ELEMENT_NODES];                 /* 节点形状函数值。 */
    double derivative_natural[CCX_MAX_ELEMENT_NODES][3]; /* 对自然坐标的偏导。 */
    double derivative_global[CCX_MAX_ELEMENT_NODES][3];  /* 对整体坐标的偏导。 */
    double jacobian_det;                                  /* 雅可比行列式。 */
} CcxSolidShape;

/*
 * 一个积分点上的应变和应力结果。
 * strain 为总应变，stress 为扣除热应变后的机械应力；
 * 六分量顺序均为 xx、yy、zz、xy、xz、yz。
 */
typedef struct CcxSolidPointResult {
    double natural[3];                /* 该结果对应的自然坐标。 */
    double weight;                    /* 该积分点当前积分权重。 */
    double strain[6];                 /* 总应变分量。 */
    double mechanical_strain[6];      /* 机械应变（总应变减热应变）分量。 */
    double stress[6];                 /* 应力分量。 */
    int layer_index;                  /* 复合壳层索引（0 基），-1 表示非逐层点。 */
    double layer_z;                   /* 复合壳层局部厚度坐标，相对总厚度中面。 */
    double layer_thickness;           /* 所属复合层厚度，非逐层点为 0。 */
    double local_strain[6];           /* 层材料局部坐标总应变，仅复合壳逐层点填充。 */
    double local_mechanical_strain[6]; /* 层材料局部坐标机械应变。 */
    double local_stress[6];           /* 层材料局部坐标应力。 */
} CcxSolidPointResult;

const CcxQuadratureRule *ccx_solid_quadrature(CcxElementType type);
int ccx_solid_geometry_init(CcxElementType type,
                            const double node_coordinates[][3], int node_count,
                            double thickness, CcxSolidGeometry *geometry,
                            CcxError *error);
int ccx_solid_geometry_set_temperature(CcxSolidGeometry *geometry,
                                       const double nodal_temperature[],
                                       int node_count, CcxError *error);
int ccx_solid_geometry_set_nodal_thickness(CcxSolidGeometry *geometry,
                                           const double nodal_thickness[],
                                           int node_count, CcxError *error);
double ccx_solid_shape_thickness(const CcxSolidGeometry *geometry,
                                 const CcxSolidShape *shape);
int ccx_solid_geometry_set_orientation(CcxSolidGeometry *geometry,
                                       const double axes[9],
                                       CcxError *error);
int ccx_solid_geometry_set_cylindrical_orientation(
    CcxSolidGeometry *geometry, const double axis_origin[3],
    const double axis_direction[3], CcxError *error);
int ccx_solid_orientation_axes_at(const CcxSolidGeometry *geometry,
                                  const double point[3], double axes[9],
                                  CcxError *error);
int ccx_solid_shape_evaluate(const CcxSolidGeometry *geometry,
                             const CcxQuadraturePoint *point,
                             CcxSolidShape *shape, CcxError *error);
int ccx_solid_stiffness(const CcxSolidGeometry *geometry,
                        const CcxMaterial *material, double *stiffness,
                        CcxError *error);
int ccx_solid_stiffness_implicit(const CcxSolidGeometry *geometry,
                                 const CcxMaterial *material,
                                 double *stiffness, CcxError *error);
int ccx_solid_mass(const CcxSolidGeometry *geometry,
                   const CcxMaterial *material, double *mass,
                   CcxError *error);
int ccx_solid_mass_implicit(const CcxSolidGeometry *geometry,
                            const CcxMaterial *material, double *mass,
                            CcxError *error);
int ccx_solid_mass_explicit(const CcxSolidGeometry *geometry,
                            const CcxMaterial *material, double *mass,
                            CcxError *error);
int ccx_solid_geometric_stiffness(const CcxSolidGeometry *geometry,
                                  const double *point_stresses,
                                  int point_count, double *stiffness,
                                  CcxError *error);
int ccx_solid_initial_displacement_stiffness(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double *nodal_displacements, double *stiffness, CcxError *error);
int ccx_solid_pressure_load(const CcxSolidGeometry *geometry, int face,
                            double pressure, double *load, CcxError *error);
int ccx_solid_pressure_load_follower(
    const CcxSolidGeometry *geometry, const double *nodal_displacement,
    int face, double pressure, double *load, double *stiffness,
    int symmetrize_stiffness, CcxError *error);
int ccx_solid_body_load(const CcxSolidGeometry *geometry, double density,
                        const double acceleration[3], double *load,
                        CcxError *error);
int ccx_solid_volume_centroid(const CcxSolidGeometry *geometry,
                              double *volume, double centroid[3],
                              CcxError *error);
int ccx_solid_centrifugal_load(const CcxSolidGeometry *geometry,
                               double density, double omega_squared,
                               const double center[3], const double axis[3],
                               double *load, CcxError *error);
int ccx_solid_thermal_load(const CcxSolidGeometry *geometry,
                           const CcxMaterial *material,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error);
int ccx_solid_initial_strain_load(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double *point_strain,
                                  double *load, CcxError *error);
int ccx_solid_initial_stress_load(const CcxSolidGeometry *geometry,
                                  const double *point_stress,
                                  double *load, CcxError *error);
int ccx_solid_integration_results(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  const double nodal_displacement[],
                                  const double nodal_temperature_change[],
                                  CcxSolidPointResult *points, int point_capacity,
                                  int *point_count, CcxError *error);
int ccx_solid_integration_results_initial_strain(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double nodal_displacement[],
    const double nodal_temperature_change[],
    const double *initial_plastic_strain, CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error);
int ccx_solid_integration_results_initial_stress(
    const CcxSolidGeometry *geometry, const CcxMaterial *material,
    const double nodal_displacement[],
    const double nodal_temperature_change[],
    const double *initial_stress, CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error);
int ccx_solid_integration_weights(const CcxSolidGeometry *geometry,
                                  double *weights, int point_capacity,
                                  int *point_count, double *volume,
                                  CcxError *error);
int ccx_solid_extrapolate_to_nodes(const CcxSolidGeometry *geometry,
                                   const double *point_values, int point_count,
                                   double *nodal_results, int component_count,
                                   CcxError *error);
int ccx_solid_hourglass_stiffness(const CcxSolidGeometry *geometry,
                                  const CcxMaterial *material,
                                  double *stiffness, CcxError *error);

int ccx_truss_geometry(const double node1[3], const double node2[3],
                       CcxTrussGeometry *geometry, CcxError *error);
int ccx_truss_local_stiffness(const CcxTrussGeometry *geometry,
                              const CcxMaterial *material, double area,
                              double stiffness[4], CcxError *error);
int ccx_truss_stiffness(const CcxTrussGeometry *geometry,
                        const CcxMaterial *material, double area,
                        double stiffness[36], CcxError *error);
int ccx_truss_mass(const CcxTrussGeometry *geometry, const CcxMaterial *material,
                   double area, double mass[36], CcxError *error);
int ccx_truss_geometric_stiffness(const CcxTrussGeometry *geometry,
                                  double axial_force, double stiffness[36],
                                  CcxError *error);
int ccx_truss_stress(const CcxTrussGeometry *geometry, const CcxMaterial *material,
                     double axial_strain, double stress[6], double *axial_stress,
                     CcxError *error);
int ccx_truss_thermal_load(const CcxTrussGeometry *geometry,
                           const CcxMaterial *material, double area,
                           const double nodal_temperature_change[],
                           double *load, CcxError *error);
int ccx_truss_centrifugal_load(const double node_coordinates[2][3],
                               const CcxTrussGeometry *geometry,
                               const CcxMaterial *material, double area,
                               double omega_squared, const double center[3],
                               const double axis[3], double *load,
                               CcxError *error);
int ccx_truss_2d_geometry(const double node1[3], const double node2[3],
                          CcxTrussGeometry *geometry, CcxError *error);
int ccx_truss_2d_stiffness(const CcxTrussGeometry *geometry,
                           const CcxMaterial *material, double area,
                           double stiffness[16], CcxError *error);
int ccx_truss_3d_reference_length(const double node_coordinates[3][3],
                                  double *length, CcxError *error);
int ccx_truss_3d_stiffness(const double node_coordinates[3][3],
                           const CcxMaterial *material, double area,
                           double stiffness[81], CcxError *error);
int ccx_truss_3d_body_load(const double node_coordinates[3][3],
                           double density, const double acceleration[3],
                           double area, double load[9], CcxError *error);
int ccx_truss_3d_linear_results(const double node_coordinates[3][3],
                                const double displacement[9],
                                const CcxMaterial *material, double area,
                                CcxTruss3PointResult points[3],
                                int *point_count, double *axial_stress,
                                double *axial_force, double *volume,
                                CcxError *error);
int ccx_truss_3d_internal(const double node_coordinates[3][3],
                          const double displacement[9],
                          const CcxMaterial *material, double area,
                          int compute_tangent, double force[9],
                          double stiffness[81], CcxTruss3PointResult points[3],
                          int *point_count, double *axial_stress,
                          double *axial_force, double *volume,
                          CcxError *error);
int ccx_truss_3d_stabilization(const double node_coordinates[3][3],
                               const CcxMaterial *material, double area,
                               double factor, double stiffness[81],
                               CcxError *error);

#endif
