#ifndef CCX_C_ELEMENT_TYPES_H
#define CCX_C_ELEMENT_TYPES_H

#include "ccx_types.h"

/* 阶段3单元允许的最大节点数，仍以 C3D20 的 20 个节点为上限。 */
#define CCX_MAX_ELEMENT_NODES 20
/* 单元最大自由度数，对应 20 节点实体或 20 节点壳单元的 120 个自由度。 */
#define CCX_MAX_ELEMENT_DOFS (CCX_MAX_ELEMENT_NODES * 6)
/* 实体单元应力、应变和材料矩阵的六分量数量。 */
#define CCX_SOLID_COMPONENTS 6

/*
 * 单元类型编号。
 * 保留阶段1、阶段2编号顺序，阶段3在末尾追加梁、壳、楔形、弹簧和阻尼器。
 */
typedef enum CcxElementType {
    CCX_ELEMENT_T3D2 = 0,
    CCX_ELEMENT_CPS3,
    CCX_ELEMENT_CPE3,
    CCX_ELEMENT_CPS4,
    CCX_ELEMENT_CPE4,
    CCX_ELEMENT_CPS6,
    CCX_ELEMENT_CPE6,
    CCX_ELEMENT_CPS8,
    CCX_ELEMENT_CPE8,
    CCX_ELEMENT_C3D4,
    CCX_ELEMENT_C3D8,
    CCX_ELEMENT_C3D10,
    CCX_ELEMENT_C3D20,
    CCX_ELEMENT_C3D6,
    CCX_ELEMENT_C3D15,
    CCX_ELEMENT_B31,
    CCX_ELEMENT_B32,
    CCX_ELEMENT_S3,
    CCX_ELEMENT_S4,
    CCX_ELEMENT_S4R,
    CCX_ELEMENT_S6,
    CCX_ELEMENT_S8,
    CCX_ELEMENT_S8R,
    CCX_ELEMENT_SPRINGA,
    CCX_ELEMENT_SPRING1,
    CCX_ELEMENT_SPRING2,
    CCX_ELEMENT_DASHPOTA,
    CCX_ELEMENT_DASHPOT1,
    CCX_ELEMENT_DASHPOT2,
    CCX_ELEMENT_C3D20R,
    CCX_ELEMENT_B31R,
    CCX_ELEMENT_B32R,
    CCX_ELEMENT_CPS4R,
    CCX_ELEMENT_CPE4R,
    CCX_ELEMENT_C3D8R,
    CCX_ELEMENT_CAX3,
    CCX_ELEMENT_CAX4,
    CCX_ELEMENT_CAX6,
    CCX_ELEMENT_CAX8,
    CCX_ELEMENT_CAX4R,
    CCX_ELEMENT_CAX8R,
    CCX_ELEMENT_MASS,
    CCX_ELEMENT_DCOUP3D,
    CCX_ELEMENT_CPS8R,
    CCX_ELEMENT_CPE8R,
    CCX_ELEMENT_M3D3,
    CCX_ELEMENT_M3D4,
    CCX_ELEMENT_M3D8,
    CCX_ELEMENT_C3D8I,
    CCX_ELEMENT_GAPUNI,
    CCX_ELEMENT_T2D2,
    CCX_ELEMENT_T3D3
} CcxElementType;

/*
 * 形状函数族。
 * 同一族的单元共享自然坐标形函数、积分规则和节点外推规则。
 */
typedef enum CcxShapeFamily {
    CCX_SHAPE_TRUSS = 0,
    CCX_SHAPE_TRI3,
    CCX_SHAPE_QUAD4,
    CCX_SHAPE_TRI6,
    CCX_SHAPE_QUAD8,
    CCX_SHAPE_TET4,
    CCX_SHAPE_HEX8,
    CCX_SHAPE_TET10,
    CCX_SHAPE_HEX20,
    CCX_SHAPE_WEDGE6,
    CCX_SHAPE_WEDGE15
} CcxShapeFamily;

/* 单元类别，用于把装配和结果处理分派到相应模块。 */
typedef enum CcxElementCategory {
    CCX_CATEGORY_SOLID = 0,
    CCX_CATEGORY_TRUSS,
    CCX_CATEGORY_BEAM,
    CCX_CATEGORY_SHELL,
    CCX_CATEGORY_SPRING,
    CCX_CATEGORY_DASHPOT,
    CCX_CATEGORY_MASS,
    CCX_CATEGORY_DCOUP,
    CCX_CATEGORY_MEMBRANE,
    CCX_CATEGORY_GAP
} CcxElementCategory;

/*
 * 单元类型静态描述信息。
 * 该结构为只读视图，由单元类型表拥有，调用方不释放。
 */
typedef struct CcxElementTypeInfo {
    const char *name;              /* 输入关键字中的单元类型名。 */
    CcxElementType type;           /* 单元类型编号。 */
    CcxShapeFamily family;         /* 形状函数族。 */
    CcxElementCategory category;   /* 单元类别。 */
    int dimension;                 /* 几何维数：1 线/梁，2 平面/壳，3 三维实体。 */
    int node_count;                /* 每个单元的节点数。 */
    int dof_per_node;              /* 每个节点的自由度数量。 */
    int integration_point_count;   /* 体积/面积/轴向积分的积分点数量。 */
    int face_count;                /* 可施加压力载荷的边或面数量。 */
    int face_node_count;           /* 每个面上的节点数参考值，楔形按具体面区分。 */
} CcxElementTypeInfo;

const CcxElementTypeInfo *ccx_element_type_info(CcxElementType type);
int ccx_element_type_from_name(const char *name, CcxElementType *type);
int ccx_element_type_is_axisymmetric(CcxElementType type);
int ccx_element_is_c3d8i(CcxElementType type);
int ccx_element_total_node_count(CcxElementType type);

#endif
