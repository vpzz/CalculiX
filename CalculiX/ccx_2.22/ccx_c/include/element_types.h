#ifndef CCX_C_ELEMENT_TYPES_H
#define CCX_C_ELEMENT_TYPES_H

#include "ccx_types.h"

/* 阶段2实体单元允许的最大节点数，C3D20 刚好为 20。 */
#define CCX_MAX_ELEMENT_NODES 20
/* 单元最大自由度数，对应 20 节点三维实体的 60 个位移自由度。 */
#define CCX_MAX_ELEMENT_DOFS (CCX_MAX_ELEMENT_NODES * 3)
/* 实体单元应力、应变和材料矩阵的六分量数量。 */
#define CCX_SOLID_COMPONENTS 6

/*
 * 单元类型编号。
 * T3D2 为阶段1桁架；CPS/CPE 为二维平面应力/平面应变实体；
 * C3D 为三维实体；全部使用等参格式和完全积分。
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
    CCX_ELEMENT_C3D20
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
    CCX_SHAPE_HEX20
} CcxShapeFamily;

/*
 * 单元类型静态描述信息。
 * 该结构为只读视图，由单元类型表拥有，调用方不释放。
 */
typedef struct CcxElementTypeInfo {
    const char *name;              /* 输入关键字中的单元类型名。 */
    CcxElementType type;           /* 单元类型编号。 */
    CcxShapeFamily family;         /* 形状函数族。 */
    int dimension;                 /* 1 为桁架，2 为平面实体，3 为三维实体。 */
    int node_count;                /* 每个单元的节点数。 */
    int dof_per_node;              /* 每个节点的位移自由度数。 */
    int integration_point_count;   /* 体积/面积积分的积分点数量。 */
    int face_count;                /* 可施加载荷的边或面数量，桁架为 0。 */
    int face_node_count;           /* 每个边或面上的节点数。 */
} CcxElementTypeInfo;

const CcxElementTypeInfo *ccx_element_type_info(CcxElementType type);
int ccx_element_type_from_name(const char *name, CcxElementType *type);

#endif
