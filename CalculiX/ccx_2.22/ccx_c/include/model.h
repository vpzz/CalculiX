#ifndef CCX_C_MODEL_H
#define CCX_C_MODEL_H

#include "ccx_types.h"
#include "element_types.h"

/*
 * 有限元节点。
 * id 为用户节点号；xyz 为整体坐标；initial_temperature 为初始温度。
 */
typedef struct CcxNode {
    ccx_int id;                       /* 用户输入的非零节点号。 */
    double xyz[3];                    /* 整体坐标 x、y、z。 */
    double initial_temperature;       /* 初始温度，未定义时为 0。 */
    int initial_temperature_defined;  /* 是否显式设置了初始温度。 */
} CcxNode;

/*
 * 单元记录。
 * node_index 存放从 0 开始的节点数组索引，按单元类型规定的节点顺序排列。
 */
typedef struct CcxElement {
    ccx_int id;                                   /* 用户输入的单元号。 */
    CcxElementType type;                          /* 单元类型。 */
    int node_count;                               /* 实际使用的节点数量。 */
    ccx_int node_index[CCX_MAX_ELEMENT_NODES];    /* 节点数组索引。 */
    ccx_int section_index;                        /* 截面数组索引，未定义为 -1。 */
    int spring_defined;                           /* 是否已由 *SPRING 定义刚度。 */
    double spring_stiffness;                      /* 线性弹簧刚度。 */
    int spring_dof1;                              /* SPRING1/2 第一节点或方向自由度。 */
    int spring_dof2;                              /* SPRING2 第二节点自由度。 */
    int dashpot_defined;                          /* 是否已由 *DASHPOT 定义系数。 */
    double dashpot_coefficient;                   /* 阻尼系数，静态分析不产生刚度。 */
    int dashpot_dof1;                             /* DASHPOT1/2 第一节点或方向自由度。 */
    int dashpot_dof2;                             /* DASHPOT2 第二节点自由度。 */
} CcxElement;

/*
 * 材料参数。
 * 阶段3保存各向同性线弹性、密度和常热膨胀系数。
 */
typedef struct CcxMaterial {
    ccx_int id;                       /* 材料内部顺序号，从 1 开始。 */
    char name[CCX_NAME_MAX];          /* 材料名称，比较时不区分大小写。 */
    double young;                     /* 弹性模量 E。 */
    double poisson;                   /* 泊松比。 */
    double density;                   /* 质量密度，用于 GRAV 体力。 */
    double expansion;                 /* 常热膨胀系数。 */
    double expansion_zero;            /* *EXPANSION 的 ZERO 参考温度。 */
    int elastic_defined;              /* 是否已定义 *ELASTIC。 */
    int density_defined;              /* 是否已定义 *DENSITY。 */
    int expansion_defined;            /* 是否已定义 *EXPANSION。 */
} CcxMaterial;

/*
 * 截面类别。
 * SOLID 覆盖桁架、平面和三维实体；BEAM 为梁截面；SHELL 为壳截面。
 */
typedef enum CcxSectionKind {
    CCX_SECTION_SOLID = 0,
    CCX_SECTION_BEAM = 1,
    CCX_SECTION_SHELL = 2
} CcxSectionKind;

/*
 * 截面记录。
 * 实体桁架解释 area 为截面积，平面实体解释 area 为厚度，三维实体固定为 1；
 * 壳截面把 area 当作厚度；梁截面保存形状、两个方向尺寸和局部 1 方向。
 */
typedef struct CcxSection {
    ccx_int material_index;           /* 材料数组索引。 */
    CcxSectionKind kind;              /* 截面类别。 */
    int dimension;                    /* 1 为桁架/梁，2 为平面/壳，3 为三维实体。 */
    double area;                      /* 截面积、厚度或三维占位值。 */
    double offset;                    /* 平面/壳截面偏移，只接受 0。 */
    char elset[CCX_NAME_MAX];         /* 所属单元集合名称。 */
    int beam_shape;                   /* 1 为矩形，2 为椭圆/圆形。 */
    double beam_dim1;                 /* 梁局部 1 方向尺寸或椭圆第一直径。 */
    double beam_dim2;                 /* 梁局部 2 方向尺寸或椭圆第二直径。 */
    double beam_axis[3];              /* 梁截面局部 1 方向参考向量。 */
} CcxSection;

/*
 * 节点固定自由度约束。
 * dof_mask 的第 0、1、2 位分别表示 x、y、z 自由度被固定。
 */
typedef struct CcxConstraint {
    ccx_int node_index;               /* 受约束节点的数组索引。 */
    unsigned int dof_mask;            /* 自由度固定位掩码。 */
} CcxConstraint;

/*
 * 节点集中力记录。
 * dof 使用 1 到 3 表示 x、y、z 方向。
 */
typedef struct CcxLoad {
    ccx_int node_index;               /* 受力节点的数组索引。 */
    int dof;                          /* 自由度方向 1、2 或 3。 */
    double value;                     /* 集中力值。 */
} CcxLoad;

/*
 * 分布载荷类型。
 * PRESSURE 为边或面上的压力，GRAVITY 为按密度换算的重力体力。
 */
typedef enum CcxDistributedLoadKind {
    CCX_DLOAD_PRESSURE = 1,
    CCX_DLOAD_GRAVITY = 2,
    CCX_DLOAD_SHELL_PRESSURE = 3,
    CCX_DLOAD_BEAM_PRESSURE = 4
} CcxDistributedLoadKind;

/*
 * 已展开到单个单元的分布载荷记录。
 * 压力使用 face 和 magnitude；重力使用单位方向 direction 和加速度幅值 magnitude。
 */
typedef struct CcxDistributedLoad {
    CcxDistributedLoadKind kind;      /* 载荷类型。 */
    ccx_int element_index;            /* 作用单元的数组索引。 */
    int face;                         /* 压力作用的边或面编号，从 1 开始。 */
    double magnitude;                 /* 压力值或重力加速度幅值。 */
    double direction[3];              /* 重力方向单位向量。 */
} CcxDistributedLoad;

/*
 * 多点约束方程中的一项。
 * node_index 为节点数组索引；dof 为 1 到 6 的全局自由度；coefficient 为系数。
 */
typedef struct CcxMpcTerm {
    ccx_int node_index;               /* 节点数组索引。 */
    int dof;                          /* 全局自由度编号 1 到 6。 */
    double coefficient;               /* 方程系数。 */
} CcxMpcTerm;

/*
 * 齐次线性多点约束方程，第一项为被消去的依赖自由度。
 */
typedef struct CcxMpcEquation {
    int term_count;                   /* 方程项数。 */
    CcxMpcTerm *terms;                /* 方程项数组，由模型拥有。 */
} CcxMpcEquation;

/*
 * 由 *SURFACE 展开得到的节点面。
 * 名称用于 *COUPLING 引用，节点列表包含去重后的节点索引。
 */
typedef struct CcxSurface {
    char name[CCX_NAME_MAX];          /* 面名称。 */
    ccx_int *node_indices;            /* 节点数组索引列表。 */
    ccx_int node_count;               /* 节点数量。 */
    size_t node_capacity;             /* 节点列表容量。 */
} CcxSurface;

/*
 * 编号集合，用于 NSET 和 ELSET。
 * ids 由集合拥有，count 为逻辑元素数量，capacity 为分配容量。
 */
typedef struct CcxIdSet {
    char name[CCX_NAME_MAX];          /* 集合名称。 */
    ccx_int *ids;                     /* 用户节点号或单元号数组。 */
    ccx_int count;                    /* 当前成员数量。 */
    size_t capacity;                  /* 数组已分配的成员容量。 */
} CcxIdSet;

/*
 * 有限元模型。
 * 模型拥有全部网格、材料、截面、约束、载荷和集合内存。
 */
typedef struct CcxModel {
    CcxNode *nodes;                   /* 节点数组。 */
    ccx_int node_count;               /* 节点数量。 */
    size_t node_capacity;             /* 节点数组容量。 */

    CcxElement *elements;             /* 单元数组。 */
    ccx_int element_count;            /* 单元数量。 */
    size_t element_capacity;          /* 单元数组容量。 */

    CcxMaterial *materials;           /* 材料数组。 */
    ccx_int material_count;           /* 材料数量。 */
    size_t material_capacity;         /* 材料数组容量。 */

    CcxSection *sections;             /* 截面数组。 */
    ccx_int section_count;            /* 截面数量。 */
    size_t section_capacity;          /* 截面数组容量。 */

    CcxConstraint *constraints;       /* 固定约束数组。 */
    ccx_int constraint_count;         /* 固定约束节点数量。 */
    size_t constraint_capacity;       /* 约束数组容量。 */

    CcxLoad *loads;                   /* 集中力数组。 */
    ccx_int load_count;               /* 集中力记录数量。 */
    size_t load_capacity;             /* 集中力数组容量。 */

    CcxDistributedLoad *dloads;       /* 分布载荷数组。 */
    ccx_int dload_count;              /* 分布载荷记录数量。 */
    size_t dload_capacity;            /* 分布载荷数组容量。 */

    CcxIdSet *node_sets;              /* 节点集合数组。 */
    ccx_int node_set_count;           /* 节点集合数量。 */
    size_t node_set_capacity;         /* 节点集合数组容量。 */

    CcxIdSet *element_sets;           /* 单元集合数组。 */
    ccx_int element_set_count;        /* 单元集合数量。 */
    size_t element_set_capacity;      /* 单元集合数组容量。 */

    CcxMpcEquation *equations;        /* 多点约束方程数组。 */
    ccx_int equation_count;           /* 方程数量。 */
    size_t equation_capacity;         /* 方程数组容量。 */

    CcxSurface *surfaces;             /* *SURFACE 定义的面数组。 */
    ccx_int surface_count;            /* 面数量。 */
    size_t surface_capacity;          /* 面数组容量。 */
} CcxModel;

void ccx_model_init(CcxModel *model);
void ccx_model_free(CcxModel *model);

int ccx_model_add_node(CcxModel *model, ccx_int id, const double xyz[3], CcxError *error);
int ccx_model_add_element(CcxModel *model, ccx_int id, ccx_int node1_index,
                          ccx_int node2_index, CcxError *error);
int ccx_model_add_element_typed(CcxModel *model, ccx_int id, CcxElementType type,
                                const ccx_int *node_indices, int node_count,
                                CcxError *error);
int ccx_model_add_material(CcxModel *model, const char *name, CcxError *error);
int ccx_model_set_elastic(CcxModel *model, ccx_int material_index, double young,
                          double poisson, CcxError *error);
int ccx_model_set_density(CcxModel *model, ccx_int material_index, double density,
                          CcxError *error);
int ccx_model_set_expansion(CcxModel *model, ccx_int material_index, double expansion,
                            double zero_temperature, CcxError *error);
int ccx_model_add_section(CcxModel *model, const char *elset_name,
                          const char *material_name, double area, CcxError *error);
int ccx_model_add_section_full(CcxModel *model, const char *elset_name,
                               const char *material_name, double area, double offset,
                               CcxError *error);
int ccx_model_add_beam_section(CcxModel *model, const char *elset_name,
                               const char *material_name, int shape,
                               double dim1, double dim2, const double axis[3],
                               CcxError *error);
int ccx_model_add_shell_section(CcxModel *model, const char *elset_name,
                                const char *material_name, double thickness,
                                CcxError *error);
int ccx_model_set_spring(CcxModel *model, const char *elset_name,
                         int dof1, int dof2, double stiffness, CcxError *error);
int ccx_model_set_dashpot(CcxModel *model, const char *elset_name,
                          int dof1, int dof2, double coefficient,
                          CcxError *error);
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, CcxError *error);
int ccx_model_add_load(CcxModel *model, ccx_int node_index, int dof, double value,
                       CcxError *error);
int ccx_model_add_pressure(CcxModel *model, const CcxElement *element,
                           int face, double pressure, CcxError *error);
int ccx_model_add_gravity(CcxModel *model, const CcxElement *element,
                          double magnitude, const double direction[3],
                          CcxError *error);
int ccx_model_add_shell_pressure(CcxModel *model, const CcxElement *element,
                                 double pressure, CcxError *error);
int ccx_model_add_beam_pressure(CcxModel *model, const CcxElement *element,
                                int local_axis, double magnitude,
                                CcxError *error);
int ccx_model_set_initial_temperature(CcxModel *model, ccx_int node_index,
                                      double temperature, CcxError *error);

ccx_int ccx_model_find_node(const CcxModel *model, ccx_int id);
ccx_int ccx_model_find_element(const CcxModel *model, ccx_int id);
ccx_int ccx_model_find_material(const CcxModel *model, const char *name);
ccx_int ccx_model_find_node_set(const CcxModel *model, const char *name);
ccx_int ccx_model_find_element_set(const CcxModel *model, const char *name);

int ccx_model_add_node_set(CcxModel *model, const char *name, ccx_int *set_index,
                           CcxError *error);
int ccx_model_add_element_set(CcxModel *model, const char *name, ccx_int *set_index,
                              CcxError *error);
int ccx_model_add_node_to_set(CcxModel *model, ccx_int set_index, ccx_int node_id,
                              CcxError *error);
int ccx_model_add_element_to_set(CcxModel *model, ccx_int set_index, ccx_int element_id,
                                 CcxError *error);

int ccx_model_add_equation(CcxModel *model, const CcxMpcTerm *terms,
                           int term_count, CcxError *error);
int ccx_model_add_surface(CcxModel *model, const char *name,
                          ccx_int *surface_index, CcxError *error);
int ccx_model_add_surface_node(CcxModel *model, ccx_int surface_index,
                               ccx_int node_index, CcxError *error);
ccx_int ccx_model_find_surface(const CcxModel *model, const char *name);
int ccx_model_element_face_nodes(const CcxModel *model, const CcxElement *element,
                                 int face, ccx_int *node_indices,
                                 int *node_count, CcxError *error);

int ccx_model_constrained(const CcxModel *model, ccx_int node_index, int dof);

#endif
