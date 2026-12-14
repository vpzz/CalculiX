#include "element_types.h"

/*
 * 单元类型静态表。
 * 每个表项给出输入名称、形状函数族、维数、节点数、自由度数、积分点数及载荷面信息。
 */
static const CcxElementTypeInfo element_type_table[] = {
    {"T3D2", CCX_ELEMENT_T3D2, CCX_SHAPE_TRUSS, 1, 2, 3, 1, 0, 0},
    {"CPS3", CCX_ELEMENT_CPS3, CCX_SHAPE_TRI3, 2, 3, 2, 1, 3, 2},
    {"CPE3", CCX_ELEMENT_CPE3, CCX_SHAPE_TRI3, 2, 3, 2, 1, 3, 2},
    {"CPS4", CCX_ELEMENT_CPS4, CCX_SHAPE_QUAD4, 2, 4, 2, 4, 4, 2},
    {"CPE4", CCX_ELEMENT_CPE4, CCX_SHAPE_QUAD4, 2, 4, 2, 4, 4, 2},
    {"CPS6", CCX_ELEMENT_CPS6, CCX_SHAPE_TRI6, 2, 6, 2, 3, 3, 3},
    {"CPE6", CCX_ELEMENT_CPE6, CCX_SHAPE_TRI6, 2, 6, 2, 3, 3, 3},
    {"CPS8", CCX_ELEMENT_CPS8, CCX_SHAPE_QUAD8, 2, 8, 2, 9, 4, 3},
    {"CPE8", CCX_ELEMENT_CPE8, CCX_SHAPE_QUAD8, 2, 8, 2, 9, 4, 3},
    {"C3D4", CCX_ELEMENT_C3D4, CCX_SHAPE_TET4, 3, 4, 3, 1, 4, 3},
    {"C3D8", CCX_ELEMENT_C3D8, CCX_SHAPE_HEX8, 3, 8, 3, 8, 6, 4},
    {"C3D10", CCX_ELEMENT_C3D10, CCX_SHAPE_TET10, 3, 10, 3, 4, 4, 6},
    {"C3D20", CCX_ELEMENT_C3D20, CCX_SHAPE_HEX20, 3, 20, 3, 27, 6, 8}
};

/*
 * 按单元类型编号返回静态描述信息。
 * type：单元类型编号。
 * 返回值：有效类型返回表项指针，无效类型返回 NULL。
 */
const CcxElementTypeInfo *ccx_element_type_info(CcxElementType type)
{
    size_t i;

    for (i = 0; i < sizeof(element_type_table) / sizeof(element_type_table[0]); ++i) {
        if (element_type_table[i].type == type) {
            return &element_type_table[i];
        }
    }
    return NULL;
}

/*
 * 按输入关键字中的单元类型名称查找类型编号，名称比较不区分大小写。
 * name：单元类型名称；type：找到时写入类型编号。
 * 返回值：找到返回 1，未找到返回 0。
 */
int ccx_element_type_from_name(const char *name, CcxElementType *type)
{
    size_t i;

    if (name == NULL || type == NULL) {
        return 0;
    }
    for (i = 0; i < sizeof(element_type_table) / sizeof(element_type_table[0]); ++i) {
        if (ccx_names_equal(element_type_table[i].name, name)) {
            *type = element_type_table[i].type;
            return 1;
        }
    }
    return 0;
}
