#include "element_types.h"

/*
 * 单元类型静态表。
 * 每个表项给出输入名称、形状函数族、类别、维数、节点数、自由度数、
 * 积分点数及载荷面信息。
 */
static const CcxElementTypeInfo element_type_table[] = {
    {"T3D2", CCX_ELEMENT_T3D2, CCX_SHAPE_TRUSS, CCX_CATEGORY_TRUSS, 1, 2, 3, 1, 0, 0},
    {"CPS3", CCX_ELEMENT_CPS3, CCX_SHAPE_TRI3, CCX_CATEGORY_SOLID, 2, 3, 2, 1, 3, 2},
    {"CPE3", CCX_ELEMENT_CPE3, CCX_SHAPE_TRI3, CCX_CATEGORY_SOLID, 2, 3, 2, 1, 3, 2},
    {"CPS4", CCX_ELEMENT_CPS4, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 4, 4, 2},
    {"CPE4", CCX_ELEMENT_CPE4, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 4, 4, 2},
    {"CPS6", CCX_ELEMENT_CPS6, CCX_SHAPE_TRI6, CCX_CATEGORY_SOLID, 2, 6, 2, 3, 3, 3},
    {"CPE6", CCX_ELEMENT_CPE6, CCX_SHAPE_TRI6, CCX_CATEGORY_SOLID, 2, 6, 2, 3, 3, 3},
    {"CPS8", CCX_ELEMENT_CPS8, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 9, 4, 3},
    {"CPE8", CCX_ELEMENT_CPE8, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 9, 4, 3},
    {"C3D4", CCX_ELEMENT_C3D4, CCX_SHAPE_TET4, CCX_CATEGORY_SOLID, 3, 4, 3, 1, 4, 3},
    {"C3D8", CCX_ELEMENT_C3D8, CCX_SHAPE_HEX8, CCX_CATEGORY_SOLID, 3, 8, 3, 8, 6, 4},
    {"C3D10", CCX_ELEMENT_C3D10, CCX_SHAPE_TET10, CCX_CATEGORY_SOLID, 3, 10, 3, 4, 4, 6},
    {"C3D20", CCX_ELEMENT_C3D20, CCX_SHAPE_HEX20, CCX_CATEGORY_SOLID, 3, 20, 3, 27, 6, 8},
    {"C3D6", CCX_ELEMENT_C3D6, CCX_SHAPE_WEDGE6, CCX_CATEGORY_SOLID, 3, 6, 3, 6, 5, 3},
    {"C3D15", CCX_ELEMENT_C3D15, CCX_SHAPE_WEDGE15, CCX_CATEGORY_SOLID, 3, 15, 3, 12, 5, 3},
    {"B31", CCX_ELEMENT_B31, CCX_SHAPE_TRUSS, CCX_CATEGORY_BEAM, 1, 2, 6, 2, 0, 0},
    {"B32", CCX_ELEMENT_B32, CCX_SHAPE_TRUSS, CCX_CATEGORY_BEAM, 1, 3, 6, 2, 0, 0},
    {"S3", CCX_ELEMENT_S3, CCX_SHAPE_TRI3, CCX_CATEGORY_SHELL, 2, 3, 6, 1, 0, 0},
    {"S4", CCX_ELEMENT_S4, CCX_SHAPE_QUAD4, CCX_CATEGORY_SHELL, 2, 4, 6, 4, 0, 0},
    {"S4R", CCX_ELEMENT_S4R, CCX_SHAPE_QUAD4, CCX_CATEGORY_SHELL, 2, 4, 6, 4, 0, 0},
    {"S6", CCX_ELEMENT_S6, CCX_SHAPE_TRI6, CCX_CATEGORY_SHELL, 2, 6, 6, 3, 0, 0},
    {"S8", CCX_ELEMENT_S8, CCX_SHAPE_QUAD8, CCX_CATEGORY_SHELL, 2, 8, 6, 9, 0, 0},
    {"S8R", CCX_ELEMENT_S8R, CCX_SHAPE_QUAD8, CCX_CATEGORY_SHELL, 2, 8, 6, 4, 0, 0},
    {"SPRINGA", CCX_ELEMENT_SPRINGA, CCX_SHAPE_TRUSS, CCX_CATEGORY_SPRING, 1, 2, 6, 1, 0, 0},
    {"SPRING1", CCX_ELEMENT_SPRING1, CCX_SHAPE_TRUSS, CCX_CATEGORY_SPRING, 1, 1, 6, 1, 0, 0},
    {"SPRING2", CCX_ELEMENT_SPRING2, CCX_SHAPE_TRUSS, CCX_CATEGORY_SPRING, 1, 2, 6, 1, 0, 0},
    {"DASHPOTA", CCX_ELEMENT_DASHPOTA, CCX_SHAPE_TRUSS, CCX_CATEGORY_DASHPOT, 1, 2, 6, 1, 0, 0},
    {"DASHPOT1", CCX_ELEMENT_DASHPOT1, CCX_SHAPE_TRUSS, CCX_CATEGORY_DASHPOT, 1, 1, 6, 1, 0, 0},
    {"DASHPOT2", CCX_ELEMENT_DASHPOT2, CCX_SHAPE_TRUSS, CCX_CATEGORY_DASHPOT, 1, 2, 6, 1, 0, 0},
    {"C3D20R", CCX_ELEMENT_C3D20R, CCX_SHAPE_HEX20, CCX_CATEGORY_SOLID, 3, 20, 3, 8, 6, 8},
    {"B31R", CCX_ELEMENT_B31R, CCX_SHAPE_TRUSS, CCX_CATEGORY_BEAM, 1, 2, 6, 2, 0, 0},
    {"B32R", CCX_ELEMENT_B32R, CCX_SHAPE_TRUSS, CCX_CATEGORY_BEAM, 1, 3, 6, 2, 0, 0},
    {"CPS4R", CCX_ELEMENT_CPS4R, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 1, 4, 2},
    {"CPE4R", CCX_ELEMENT_CPE4R, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 1, 4, 2},
    {"C3D8R", CCX_ELEMENT_C3D8R, CCX_SHAPE_HEX8, CCX_CATEGORY_SOLID, 3, 8, 3, 1, 6, 4},
    {"CAX3", CCX_ELEMENT_CAX3, CCX_SHAPE_TRI3, CCX_CATEGORY_SOLID, 2, 3, 2, 3, 3, 2},
    {"CAX4", CCX_ELEMENT_CAX4, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 4, 4, 2},
    {"CAX6", CCX_ELEMENT_CAX6, CCX_SHAPE_TRI6, CCX_CATEGORY_SOLID, 2, 6, 2, 3, 3, 3},
    {"CAX8", CCX_ELEMENT_CAX8, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 9, 4, 3},
    {"CAX4R", CCX_ELEMENT_CAX4R, CCX_SHAPE_QUAD4, CCX_CATEGORY_SOLID, 2, 4, 2, 1, 4, 2},
    {"CAX8R", CCX_ELEMENT_CAX8R, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 4, 4, 3},
    {"CPS8R", CCX_ELEMENT_CPS8R, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 4, 4, 3},
    {"CPE8R", CCX_ELEMENT_CPE8R, CCX_SHAPE_QUAD8, CCX_CATEGORY_SOLID, 2, 8, 2, 4, 4, 3},
    {"MASS", CCX_ELEMENT_MASS, CCX_SHAPE_TRUSS, CCX_CATEGORY_MASS, 3, 1, 3, 0, 0, 0},
    {"DCOUP3D", CCX_ELEMENT_DCOUP3D, CCX_SHAPE_TRUSS, CCX_CATEGORY_DCOUP, 3, 1, 3, 0, 0, 0},
    {"M3D3", CCX_ELEMENT_M3D3, CCX_SHAPE_TRI3, CCX_CATEGORY_MEMBRANE, 2, 3, 3, 1, 0, 0},
    {"M3D4", CCX_ELEMENT_M3D4, CCX_SHAPE_QUAD4, CCX_CATEGORY_MEMBRANE, 2, 4, 3, 4, 0, 0},
    {"M3D8", CCX_ELEMENT_M3D8, CCX_SHAPE_QUAD8, CCX_CATEGORY_MEMBRANE, 2, 8, 3, 9, 0, 0},
    /*
     * C3D8I 输入仍为 8 个角节点；解析完成后为每个单元生成 3 个中心
     * 内部不协调模式节点，因此展开后的单元拓扑为 11 个节点。
     */
    {"C3D8I", CCX_ELEMENT_C3D8I, CCX_SHAPE_HEX8, CCX_CATEGORY_SOLID, 3, 8, 3, 8, 6, 4},
    /*
     * GAPUNI 为二节点单轴间隙单元，无转动、无质量、无积分点和截面；
     * 其参数由 *GAP 卡片定义。
     */
    {"GAPUNI", CCX_ELEMENT_GAPUNI, CCX_SHAPE_TRUSS, CCX_CATEGORY_GAP, 1, 2, 3, 0, 0, 0},
    /*
     * T2D2 为 x-y 平面内二节点桁架（每节点 2 个平移自由度）；
     * T3D3 为三维三节点二次桁架（端节点、中间节点、端节点顺序，
     * 每节点 3 个平移自由度，三高斯点轴向积分）。
     */
    {"T2D2", CCX_ELEMENT_T2D2, CCX_SHAPE_TRUSS, CCX_CATEGORY_TRUSS, 2, 2, 2, 1, 0, 0},
    {"T3D3", CCX_ELEMENT_T3D3, CCX_SHAPE_TRUSS, CCX_CATEGORY_TRUSS, 3, 3, 3, 3, 0, 0}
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

/*
 * 判断单元类型是否为轴对称实体单元。
 * type：单元类型编号。
 * 返回值：CAX3、CAX4、CAX6、CAX8、CAX4R 或 CAX8R 返回 1，其他类型返回 0。
 */
int ccx_element_type_is_axisymmetric(CcxElementType type)
{
    return type == CCX_ELEMENT_CAX3 || type == CCX_ELEMENT_CAX4 ||
           type == CCX_ELEMENT_CAX6 || type == CCX_ELEMENT_CAX8 ||
           type == CCX_ELEMENT_CAX4R || type == CCX_ELEMENT_CAX8R;
}

/*
 * 判断单元类型是否为 C3D8I 不协调模式实体单元。
 * type：单元类型编号。
 * 返回值：C3D8I 返回 1，其他类型返回 0。
 */
int ccx_element_is_c3d8i(CcxElementType type)
{
    return type == CCX_ELEMENT_C3D8I;
}

/*
 * 返回单元在内部节点展开后的总节点数。
 * type：单元类型编号。
 * 返回值：C3D8I 返回 11（8 个角节点加 3 个内部不协调模式节点），
 * 其他类型返回静态类型表中的输入节点数，无效类型返回 0。
 */
int ccx_element_total_node_count(CcxElementType type)
{
    const CcxElementTypeInfo *info;

    if (type == CCX_ELEMENT_C3D8I) {
        return 11;
    }
    info = ccx_element_type_info(type);
    return (info != NULL) ? info->node_count : 0;
}
