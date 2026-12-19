/*
 * 输入解析模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef INPUT_INTERNAL_H
#define INPUT_INTERNAL_H

#include "input.h"
#include "material_nl.h"
#include <ctype.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CCX_LINE_MAX 4096
#define CCX_FIELD_MAX 256
#define CCX_OPTION_MAX 16
#define CCX_OPTION_NAME_MAX 64
#define CCX_EQUATION_TERM_MAX 512

/*
 * 一行关键字的解析结果。
 * keyword 为规范化的大写关键字正文，选项按名称和值分别保存。
 */
typedef struct CcxKeyword {
    char keyword[CCX_NAME_MAX];                              /* 关键字正文。 */
    char option_name[CCX_OPTION_MAX][CCX_OPTION_NAME_MAX];   /* 选项名称。 */
    char option_value[CCX_OPTION_MAX][CCX_NAME_MAX];         /* 选项值。 */
    int option_count;                                        /* 实际选项数量。 */
} CcxKeyword;

/*
 * 解析器当前正在读取的数据块类型。
 * 每个需要数据行的关键字对应一个块，用于检查缺行和多行。
 */
typedef enum CcxBlock {
    BLOCK_NONE = 0,
    BLOCK_HEADING,
    BLOCK_NODE,
    BLOCK_ELEMENT,
    BLOCK_NSET,
    BLOCK_ELSET,
    BLOCK_BOUNDARY,
    BLOCK_MATERIAL,
    BLOCK_ELASTIC,
    BLOCK_CONDUCTIVITY,
    BLOCK_SPECIFIC_HEAT,
    BLOCK_ORIENTATION,
    BLOCK_DISTRIBUTION,
    BLOCK_PLASTIC,
    BLOCK_RATE_DEPENDENT,
    BLOCK_CYCLIC_HARDENING,
    BLOCK_HYPERELASTIC,
    BLOCK_HYPERFOAM,
    BLOCK_CREEP,
    BLOCK_MOHR_COULOMB,
    BLOCK_MOHR_COULOMB_HARDENING,
    BLOCK_AMPLITUDE,
    BLOCK_SOLID_SECTION,
    BLOCK_STEP,
    BLOCK_STATIC,
    BLOCK_HEAT_TRANSFER,
    BLOCK_COUPLED_TEMPERATURE_DISPLACEMENT,
    BLOCK_VISCO,
    BLOCK_DYNAMIC,
    BLOCK_FREQUENCY,
    BLOCK_BUCKLE,
    BLOCK_MODAL_DYNAMIC,
    BLOCK_TIME_POINTS,
    BLOCK_STEADY_STATE,
    BLOCK_MODAL_DAMPING,
    BLOCK_BASE_MOTION,
    BLOCK_CLOAD,
    BLOCK_EL_PRINT,
    BLOCK_NODE_PRINT,
    BLOCK_NODE_FILE,
    BLOCK_EL_FILE,
    BLOCK_CONTACT_PRINT,
    BLOCK_CONTACT_FILE,
    BLOCK_SECTION_PRINT,
    BLOCK_DLOAD,
    BLOCK_DSLOAD,
    BLOCK_DFLUX,
    BLOCK_CFLUX,
    BLOCK_FILM,
    BLOCK_RADIATE,
    BLOCK_TEMPERATURE,
    BLOCK_INITIAL_CONDITIONS,
    BLOCK_INITIAL_STRAIN_INCREASE,
    BLOCK_EXPANSION,
    BLOCK_DENSITY,
    BLOCK_BEAM_SECTION,
    BLOCK_SHELL_SECTION,
    BLOCK_NODAL_THICKNESS,
    BLOCK_EQUATION,
    BLOCK_SURFACE,
    BLOCK_SURFACE_INTERACTION,
    BLOCK_SURFACE_BEHAVIOR,
    BLOCK_FRICTION,
    BLOCK_CONTACT_DAMPING,
    BLOCK_MODEL_CHANGE,
    BLOCK_CONTACT_PAIR,
    BLOCK_TIE,
    BLOCK_COUPLING,
    BLOCK_KINEMATIC,
    BLOCK_DISTRIBUTING,
    BLOCK_DISTRIBUTING_COUPLING,
    BLOCK_SPRING,
    BLOCK_DASHPOT,
    BLOCK_MASS,
    BLOCK_MEMBRANE_SECTION,
    BLOCK_CONTROLS,
    BLOCK_PRE_TENSION_SECTION,
    BLOCK_TRANSFORM,
    BLOCK_MPC,
    BLOCK_GAP,
    BLOCK_GAP_CONDUCTANCE
} CcxBlock;

/*
 * 前向引用单元集合的 *SOLID SECTION 延迟记录。
 * elset/material 为截面引用的单元集合和材料名称；offset 为截面偏移；
 * orientation_index 为材料方向索引，无则为 -1；line 为关键字所在行号。
 */
typedef struct CcxPendingSection {
    int kind;                         /* 延迟截面类型：1 实体，2 梁。 */
    char elset[CCX_NAME_MAX];         /* 单元集合名称。 */
    char material[CCX_NAME_MAX];      /* 材料名称。 */
    double offset;                    /* 截面偏移。 */
    ccx_int orientation_index;        /* 材料方向索引。 */
    int nodal_thickness;              /* 1 表示二维平面实体 *NODAL THICKNESS 截面。 */
    int beam_shape;                   /* 梁截面形状。 */
    double beam_params[6];            /* 梁截面参数。 */
    double beam_axis[3];              /* 梁截面方向向量。 */
    double beam_offset1;              /* 梁截面 OFFSET1。 */
    double beam_offset2;              /* 梁截面 OFFSET2。 */
    size_t line;                      /* 关键字所在输入行号。 */
} CcxPendingSection;

/*
 * 前向节点引用的 DCOUP3D 单元延迟记录。
 * id 为单元号；type 为单元类型；node_id 为尚未定义的节点用户号；
 * elset_index 为单元集合索引，无则为 -1；line 为数据行号。
 */
typedef struct CcxPendingElement {
    ccx_int id;                       /* 单元号。 */
    CcxElementType type;              /* 单元类型。 */
    ccx_int node_id;                  /* 前向引用的节点用户号。 */
    ccx_int elset_index;              /* 单元集合索引，无则为 -1。 */
    size_t line;                      /* 数据行号。 */
} CcxPendingElement;

/*
 * *DISTRIBUTING COUPLING 数据项：节点号或节点集合名称及权重。
 * target 保存原始字段文本，解析结束时再解析节点号或展开节点集合。
 */
typedef struct CcxDistributingTermInput {
    char target[CCX_NAME_MAX];        /* 节点号或节点集合名称文本。 */
    double weight;                    /* 权重。 */
} CcxDistributingTermInput;

/*
 * 延迟解析的独立 *DISTRIBUTING COUPLING 定义。
 * elset 为 DCOUP3D 单元集合名称；terms 为数据项数组；count 为项数；
 * line 为关键字行号。
 */
typedef struct CcxPendingDistributingCoupling {
    char elset[CCX_NAME_MAX];         /* 单元集合名称。 */
    CcxDistributingTermInput *terms;  /* 节点/集合与权重数据项。 */
    ccx_int count;                    /* 数据项数量。 */
    size_t line;                      /* 关键字所在输入行号。 */
} CcxPendingDistributingCoupling;

/*
 * 输入文件解析过程中的临时状态。
 * 该结构只保存当前关键字块、活动材料和续行缓存，不拥有模型内存。
 */
typedef struct CcxParserState {
    CcxModel *model;                                      /* 目标模型，不拥有其内存。 */
    CcxAnalysisSpec *spec;                                /* 目标分析请求，不拥有其内存。 */
    CcxError *error;                                      /* 当前错误对象。 */
    size_t line;                                          /* 当前输入行号。 */
    size_t block_line;                                    /* 当前块起始行号。 */
    size_t block_data_count;                              /* 当前块已完成的数据行数。 */
    CcxBlock block;                                       /* 当前块类型。 */
    char last_keyword[CCX_NAME_MAX];                      /* 上一个成功处理的关键字。 */
    ccx_int pretension_surface_index;                     /* 当前 *PRE-TENSION SECTION 表面索引。 */
    ccx_int pretension_element_index;                     /* 当前 *PRE-TENSION SECTION 梁单元索引。 */
    ccx_int pretension_ref_node;                          /* 当前预紧参考节点数组索引。 */
    int pretension_has_normal;                            /* 是否已读取预紧法向数据行。 */
    double pretension_normal[3];                          /* 当前预紧法向向量。 */
    char transform_nset[CCX_NAME_MAX];                    /* 当前 *TRANSFORM 节点集合名称。 */
    int transform_system;                                 /* 当前 *TRANSFORM 坐标系类型：1 矩形，2 圆柱。 */
    ccx_int active_material;                              /* 当前材料索引，无则为 -1。 */
    ccx_int active_node_set;                              /* 当前节点集合索引，无则为 -1。 */
    ccx_int active_element_set;                           /* 当前单元集合索引，无则为 -1。 */
    int set_generate;                                     /* 当前 NSET 或 ELSET 是否使用 GENERATE。 */
    CcxElementType active_element_type;                   /* 当前 *ELEMENT 的单元类型。 */
    int element_pending_count;                            /* 续接单元已缓存字段数。 */
    ccx_int element_pending[CCX_MAX_ELEMENT_NODES + 1];   /* 续接单元字段缓存。 */
    int section_needs_data;                               /* 截面是否需要面积/厚度行。 */
    int section_data_optional;                            /* 轴对称截面厚度行是否可省略。 */
    double section_offset;                                /* 当前 *SOLID SECTION 或 *SHELL SECTION 的 OFFSET。 */
    ccx_int section_orientation_index;                    /* 当前 *SOLID SECTION 的材料方向索引，无则为 -1。 */
    double expansion_zero;                                /* 当前 *EXPANSION 的 ZERO 参考温度。 */
    int expansion_type;                                   /* 当前 *EXPANSION 的类型编号。 */
    char section_elset[CCX_NAME_MAX];                     /* 当前截面单元集合名。 */
    char section_material[CCX_NAME_MAX];                  /* 当前截面材料名。 */
    int section_nodal_thickness;                          /* 当前 *SOLID SECTION 是否带 NODAL THICKNESS。 */
    int node_file_seen;                                   /* 是否已出现 *NODE FILE。 */
    int el_file_seen;                                     /* 是否已出现 *EL FILE。 */
    int node_print_seen;                                  /* 是否已出现 *NODE PRINT。 */
    int el_print_seen;                                    /* 是否已出现 *EL PRINT。 */
    int contact_print_seen;                               /* 是否已出现 *CONTACT PRINT。 */
    int contact_file_seen;                                /* 是否已出现 *CONTACT FILE。 */
    double output_frequency_last;                         /* 最近显式输出 FREQUENCY，模拟旧程序共享 jout。 */
    ccx_int equation_expected;                            /* 当前方程期待的总项数，0 表示等待下一方程。 */
    ccx_int equation_collected;                           /* 当前方程已读取的项数。 */
    CcxMpcTerm equation_terms[CCX_EQUATION_TERM_MAX];     /* 当前方程项缓存。 */
    ccx_int equation_in_block;                            /* 当前 *EQUATION 块完成的方程数。 */
    int equation_mode;                                    /* 当前 *EQUATION 模式：0 普通，1 REMOVE ALL，2 REMOVE。 */
    ccx_int active_surface;                               /* 当前 *SURFACE 索引，无则为 -1。 */
    ccx_int active_interaction;                           /* 当前接触相互作用索引，无则为 -1。 */
    int surface_behavior_mode;                            /* 当前 *SURFACE BEHAVIOR：1 线性，2 HARD，3 指数，4 TIED，5 TABULAR。 */
    int contact_change_kind;                              /* 当前 *CHANGE 接触变更：0 无，1 行为，2 摩擦。 */
    int contact_change_stage;                             /* 接触变更阶段：0 等待数据关键字，1 读取数据块。 */
    ccx_int contact_change_interaction;                   /* 接触变更目标相互作用索引。 */
    int contact_change_step;                              /* 接触变更生效分析步号。 */
    CcxContactBehaviorChange contact_change_scratch;      /* 当前接触变更暂存记录。 */
    size_t contact_change_tabular_capacity;               /* 当前接触变更暂存表格容量。 */
    double contact_damping_tangent_fraction;              /* 当前 *CONTACT DAMPING 的 TANGENTFRACTION 值。 */
    char contact_interaction[CCX_NAME_MAX];                /* 当前接触对引用的相互作用名。 */
    int contact_pair_type;                                 /* 当前接触对类型：1 节点面，2 面面，4 MORTAR。 */
    int model_change_disabled;                             /* 当前 *MODEL CHANGE 动作：1 REMOVE，0 ADD。 */
    int model_change_element;                              /* 当前 *MODEL CHANGE 是否为 TYPE=ELEMENT。 */
    int model_change_action;                               /* 当前元素模型变更动作编号。 */
    int contact_adjust_mode;                               /* 当前接触对 ADJUST 模式：0 无，1 数值，2 节点集。 */
    double contact_adjust_value;                           /* 当前接触对 ADJUST 数值阈值。 */
    char contact_adjust_nset[CCX_NAME_MAX];                /* 当前接触对 ADJUST 节点集名称。 */
    char tie_name[CCX_NAME_MAX];                          /* 当前绑定名称。 */
    double tie_tolerance;                                 /* 当前绑定位置容差，0 表示自动。 */
    int tie_adjust;                                       /* 当前绑定是否调整从节点到主面。 */
    ccx_int coupling_ref_node;                            /* *COUPLING 参考节点索引。 */
    ccx_int coupling_surface;                             /* *COUPLING 引用的面索引。 */
    int coupling_pending;                                 /* 是否等待紧随的 *KINEMATIC。 */
    ccx_int coupling_orientation_index;                   /* *COUPLING 的方向索引，无则为 -1。 */
    int kinematic_dofs[6];                                /* *KINEMATIC 选择的自由度 1 到 6。 */
    int distributing_rotational_mask;                     /* *DISTRIBUTING 选择的转动自由度位掩码。 */
    char coupling_name[CCX_NAME_MAX];                     /* *COUPLING 约束名。 */
    char property_elset[CCX_NAME_MAX];                    /* 当前 SPRING、DASHPOT 或 MASS 属性的单元集合名。 */
    char gap_elset[CCX_NAME_MAX];                         /* 当前 *GAP 引用的单元集合名。 */
    int connection_has_dofs;                              /* SPRING1/2、DASHPOT1/2 是否已读自由度行。 */
    int connection_dof1;                                  /* 当前连接单元第一方向自由度。 */
    int connection_dof2;                                  /* 当前连接单元第二方向自由度。 */
    int connection_completed;                             /* 当前连接属性是否已写入模型。 */
    int connection_nonlinear;                             /* 当前 *SPRING 是否带 NONLINEAR。 */
    CcxSpringCurvePoint *spring_points;                   /* 当前非线性弹簧曲线暂存点。 */
    size_t spring_point_count;                            /* 当前非线性弹簧曲线点数。 */
    size_t spring_point_capacity;                         /* 当前非线性弹簧曲线容量。 */
    int spring_columns;                                   /* 当前非线性弹簧曲线列模式：0 未定，2 两列常值，3 三列温度。 */
    CcxSpringCurveGroup *spring_groups;                   /* 当前温度相关曲线暂存温度组。 */
    size_t spring_group_count;                            /* 当前暂存温度组数量。 */
    size_t spring_group_capacity;                         /* 当前暂存温度组数组容量。 */
    CcxDashpotPoint *dashpot_points;                      /* 当前频率相关阻尼器表暂存点。 */
    size_t dashpot_point_count;                           /* 当前阻尼器表暂存点数。 */
    size_t dashpot_point_capacity;                        /* 当前阻尼器表暂存容量。 */
    int dashpot_mode;                                     /* 当前 *DASHPOT 数据模式：0 未定，1 常值，2 频率表。 */
    int mass_completed;                                   /* 当前 *MASS 质量是否已写入模型。 */
    int beam_dims_read;                                   /* 梁截面尺寸行是否已读。 */
    int beam_shape;                                       /* 当前梁截面形状：1 矩形，2 圆，3 管，4 箱。 */
    double beam_dim1;                                     /* 梁截面局部 1 方向尺寸。 */
    double beam_dim2;                                     /* 梁截面局部 2 方向尺寸。 */
    double beam_offset1;                                  /* 当前梁截面局部 1 方向 OFFSET1。 */
    double beam_offset2;                                  /* 当前梁截面局部 2 方向 OFFSET2。 */
    double beam_params[6];                                /* 当前梁截面参数数组。 */
    double beam_axis[3];                                  /* 梁截面局部 1 方向参考向量。 */
    int shell_nodal_thickness;                            /* 当前 *SHELL SECTION 是否带 NODAL THICKNESS。 */
    int shell_composite;                                  /* 当前 *SHELL SECTION 是否带 COMPOSITE。 */
    CcxShellLayer shell_layers[CCX_SHELL_MAX_LAYERS];     /* 复合壳截面暂存层记录。 */
    int shell_layer_count;                                /* 复合壳暂存层数。 */
    ccx_int active_amplitude;                             /* 当前振幅索引，无则为 -1。 */
    ccx_int active_time_point_set;                        /* 当前 *TIME POINTS 集合索引，无则为 -1。 */
    int time_point_generate;                              /* 当前 *TIME POINTS 是否使用 GENERATE 模式。 */
    ccx_int load_amplitude;                               /* 当前载荷块的振幅索引，无则为 -1。 */
    int load_case;                                        /* 当前载荷块的载荷工况：1 实部（缺省），2 稳态虚部。 */
    int dload_amplitude_given;                            /* 当前 *DLOAD 是否显式给出 AMPLITUDE 选项。 */
    int dload_load_case_given;                            /* 当前 *DLOAD 是否显式给出 LOAD CASE 选项。 */
    ccx_int boundary_amplitude;                           /* 当前 *BOUNDARY 的振幅索引，无则为 -1。 */
    int boundary_op_new;                                  /* 当前 *BOUNDARY 的 OP 模式：1 表示 NEW 清除，0 表示 MOD/缺省。 */
    int boundary_op_defined;                              /* 当前 *BOUNDARY 是否显式给出 OP 选项。 */
    int boundary_fixed;                                   /* 当前 *BOUNDARY 是否带 FIXED 选项（取上一步末位移固定）。 */
    int initial_condition_type;                           /* 0 温度，1 位移，2 速度，3 塑性应变。 */
    int hyperelastic_model;                               /* 当前 *HYPERELASTIC 模型编号。 */
    int hyperelastic_order;                               /* 当前 Ogden 或多项式阶数。 */
    int hyperelastic_required;                            /* 当前 *HYPERELASTIC 需要的总字段数。 */
    int hyperelastic_pending_count;                       /* 已累计的 *HYPERELASTIC 字段数。 */
    double hyperelastic_pending[12];                      /* 跨行累计的 *HYPERELASTIC 字段。 */
    int hyperfoam_order;                                  /* 当前 *HYPERFOAM 阶数 N。 */
    int hyperfoam_required;                               /* 当前 *HYPERFOAM 需要的数据字段总数。 */
    int hyperfoam_pending_count;                          /* 已累计的 *HYPERFOAM 字段数。 */
    double hyperfoam_pending[9];                          /* 跨行累计的 *HYPERFOAM 字段。 */
    int elastic_type;                                     /* 当前 *ELASTIC 类型：0 各向同性，1 各向异性，2 正交各向异性，3 工程常数。 */
    int elastic_required;                                 /* 各向异性/正交各向异性/工程常数所需常数总数，0 表示各向同性。 */
    int elastic_pending_count;                            /* 已累计的各向异性/正交各向异性/工程常数数量。 */
    double elastic_pending[21];                           /* 跨行累计的各向异性/正交各向异性/工程常数。 */
    int elastic_points_completed;                         /* 当前 *ELASTIC 块已完成的常数点数量。 */
    int elastic_temperature_data;                         /* 当前块弹性数据模式：1 温度数据，-1 常值，0 尚无。 */
    char orientation_name[CCX_NAME_MAX];                  /* 当前 *ORIENTATION 名称。 */
    int orientation_system;                               /* 当前 *ORIENTATION 坐标系类型：1 矩形，2 圆柱。 */
    int orientation_has_data;                             /* 当前 *ORIENTATION 是否已读第一行六个数。 */
    int orientation_is_distribution;                      /* 当前 *ORIENTATION 是否引用分布名称。 */
    char orientation_distribution[CCX_NAME_MAX];          /* 当前引用的分布名称。 */
    int orientation_has_rotation;                         /* 当前 *ORIENTATION 是否已读额外旋转行。 */
    int orientation_rotation_axis;                        /* 当前额外旋转轴 0 到 3。 */
    double orientation_rotation_angle;                    /* 当前额外旋转角度（度）。 */
    double orientation_raw[6];                            /* 当前 *ORIENTATION 六个方向数据。 */
    ccx_int active_distribution;                          /* 当前 *DISTRIBUTION 索引，无则为 -1。 */
    int distribution_has_default;                         /* 当前 *DISTRIBUTION 是否已读默认方向行。 */
    int section_pending;                                  /* 当前 *SOLID SECTION 是否延迟到输入结束解析。 */
    CcxPendingSection *pending_sections;                  /* 延迟截面记录数组，由解析器释放。 */
    size_t pending_section_count;                         /* 延迟截面数量。 */
    size_t pending_section_capacity;                      /* 延迟截面数组容量。 */
    CcxPendingElement *pending_elements;                  /* 延迟 DCOUP3D 单元数组。 */
    size_t pending_element_count;                         /* 延迟单元数量。 */
    size_t pending_element_capacity;                      /* 延迟单元数组容量。 */
    char distributing_coupling_elset[CCX_NAME_MAX];       /* 当前 *DISTRIBUTING COUPLING 集合名。 */
    CcxDistributingTermInput *distributing_coupling_terms; /* 当前耦合数据项数组。 */
    ccx_int distributing_coupling_count;                  /* 当前耦合数据项数量。 */
    size_t distributing_coupling_capacity;                /* 当前数组容量。 */
    size_t distributing_coupling_line;                    /* 当前关键字行号。 */
    CcxPendingDistributingCoupling *pending_distributing_couplings; /* 延迟耦合定义数组。 */
    size_t pending_distributing_coupling_count;           /* 延迟耦合定义数量。 */
    size_t pending_distributing_coupling_capacity;        /* 延迟耦合数组容量。 */
    int mpc_has_label;                                    /* 当前 *MPC 是否已读取首行标签。 */
    char mpc_label[CCX_NAME_MAX];                         /* 当前 *MPC 大写标签。 */
    ccx_int *mpc_nodes;                                   /* 当前 *MPC 已展开节点索引数组。 */
    size_t mpc_node_count;                                /* 当前 *MPC 节点数量。 */
    size_t mpc_node_capacity;                             /* 当前 *MPC 节点数组容量。 */
    size_t mpc_line;                                      /* 当前 *MPC 关键字所在行号。 */
} CcxParserState;

/* 模块内部跨文件函数声明。 */
void stamp_error_line(CcxParserState *state);
const char *find_option(const CcxKeyword *keyword, const char *name);
int in_material_context(const CcxParserState *state);
int validate_options(const CcxKeyword *keyword, const char *const allowed[], size_t allowed_count, CcxParserState *state);
void begin_block(CcxParserState *state, CcxBlock block);
const char *input_elastic_type_name(int elastic_type);
int parse_node_data(CcxParserState *state, char *fields[], int count);
int parse_element_data(CcxParserState *state, char *fields[], int count, int trailing_comma);
int parse_nset_data(CcxParserState *state, char *fields[], int count);
int parse_elset_data(CcxParserState *state, char *fields[], int count);
int parse_boundary_data(CcxParserState *state, char *fields[], int count);
int parse_elastic_data(CcxParserState *state, char *fields[], int count);
int parse_orientation_data(CcxParserState *state, char *fields[], int count);
int parse_distribution_data(CcxParserState *state, char *fields[], int count);
int parse_heading_data(CcxParserState *state, char *fields[], int count);
int parse_plastic_data(CcxParserState *state, char *fields[], int count);
int parse_rate_dependent_data(CcxParserState *state, char *fields[], int count);
int parse_cyclic_data(CcxParserState *state, char *fields[], int count);
int parse_creep_data(CcxParserState *state, char *fields[], int count);
int parse_mohr_coulomb_data(CcxParserState *state, char *fields[],
                            int count);
int parse_mohr_hardening_data(CcxParserState *state, char *fields[],
                              int count);
int parse_hyperelastic_data(CcxParserState *state, char *fields[], int count);
int parse_hyperfoam_data(CcxParserState *state, char *fields[], int count);
int parse_amplitude_data(CcxParserState *state, char *fields[], int count);
int parse_section_data(CcxParserState *state, char *fields[], int count);
int parse_cload_data(CcxParserState *state, char *fields[], int count);
int parse_density_data(CcxParserState *state, char *fields[], int count);
int parse_expansion_data(CcxParserState *state, char *fields[], int count);
int parse_temperature_data(CcxParserState *state, char *fields[], int count);
int parse_dload_data(CcxParserState *state, char *fields[], int count);
int parse_dsload_data(CcxParserState *state, char *fields[], int count);
int parse_el_print_data(CcxParserState *state, char *fields[], int count);
int parse_node_print_data(CcxParserState *state, char *fields[], int count);
int parse_node_file_data(CcxParserState *state, char *fields[], int count);
int parse_el_file_data(CcxParserState *state, char *fields[], int count);
int parse_contact_print_data(CcxParserState *state, char *fields[], int count);
int parse_contact_file_data(CcxParserState *state, char *fields[], int count);
int parse_section_print_data(CcxParserState *state, char *fields[], int count);
int handle_section_print(CcxParserState *state, const CcxKeyword *keyword);
int handle_pretension_section(CcxParserState *state,
                              const CcxKeyword *keyword);
int handle_transform(CcxParserState *state, const CcxKeyword *keyword);
int parse_transform_data(CcxParserState *state, char *fields[], int count);
int parse_pretension_section_data(CcxParserState *state, char *fields[],
                                  int count);
int finish_pretension_section_block(CcxParserState *state, size_t line);
int validate_pretension_final(CcxParserState *state);
int finish_section_print_block(CcxParserState *state, size_t line);
int validate_section_print_final(CcxParserState *state);
int parse_beam_section_data(CcxParserState *state, char *fields[], int count);
int parse_shell_section_data(CcxParserState *state, char *fields[], int count);
int parse_shell_composite_data(CcxParserState *state, char *line);
int parse_nodal_thickness_data(CcxParserState *state, char *fields[], int count);
int handle_membrane_section(CcxParserState *state, const CcxKeyword *keyword);
int parse_membrane_section_data(CcxParserState *state, char *fields[], int count);
int handle_controls(CcxParserState *state, const CcxKeyword *keyword);
int parse_controls_data(CcxParserState *state, char *fields[], int count);
int parse_equation_data(CcxParserState *state, char *fields[], int count);
int parse_surface_data(CcxParserState *state, char *fields[], int count);
int parse_surface_behavior_data(CcxParserState *state, char *fields[], int count);
int parse_friction_data(CcxParserState *state, char *fields[], int count);
int parse_contact_damping_data(CcxParserState *state, char *fields[],
                               int count);
int handle_model_change(CcxParserState *state, const CcxKeyword *keyword);
int parse_model_change_data(CcxParserState *state, char *fields[], int count);
int validate_model_change_step(CcxParserState *state);
int parse_contact_pair_data(CcxParserState *state, char *fields[], int count);
int parse_tie_data(CcxParserState *state, char *fields[], int count);
int parse_kinematic_data(CcxParserState *state, char *fields[], int count);
int handle_distributing(CcxParserState *state, const CcxKeyword *keyword);
int parse_distributing_data(CcxParserState *state, char *fields[], int count);
int finish_distributing_block(CcxParserState *state, size_t line);
int validate_distributing_spec_uses(CcxParserState *state);
int parse_spring_data(CcxParserState *state, char *fields[], int count);
int finish_spring_block(CcxParserState *state, size_t line);
void spring_parser_reset(CcxParserState *state);
const CcxElementTypeInfo *property_element_info(CcxParserState *state,
                                                const char *elset_name);
int parse_dashpot_data(CcxParserState *state, char *fields[], int count);
int finish_dashpot_block(CcxParserState *state, size_t line);
void dashpot_parser_reset(CcxParserState *state);
int parse_mass_data(CcxParserState *state, char *fields[], int count);
int parse_gap_data(CcxParserState *state, char *fields[], int count);
int handle_gap(CcxParserState *state, const CcxKeyword *keyword);
int parse_frequency_data(CcxParserState *state, char *fields[], int count);
int parse_buckle_data(CcxParserState *state, char *fields[], int count);
int parse_static_data(CcxParserState *state, char *fields[], int count);
int parse_dynamic_data(CcxParserState *state, char *fields[], int count);
int parse_modal_dynamic_data(CcxParserState *state, char *fields[], int count);
int handle_time_points(CcxParserState *state, const CcxKeyword *keyword);
int parse_time_points_data(CcxParserState *state, char *fields[], int count);
int finish_time_points_block(CcxParserState *state, size_t line);
int parse_steady_state_data(CcxParserState *state, char *fields[], int count);
int parse_modal_damping_data(CcxParserState *state, char *fields[], int count);
int parse_modal_damping_rayleigh_line(CcxParserState *state, char *line);
int handle_steady_state(CcxParserState *state, const CcxKeyword *keyword);
int handle_modal_damping(CcxParserState *state, const CcxKeyword *keyword);
int handle_base_motion(CcxParserState *state, const CcxKeyword *keyword);
int parse_initial_condition_data(CcxParserState *state, char *fields[], int count);
int parse_initial_plastic_strain_data(CcxParserState *state, char *fields[],
                                      int count);
int parse_initial_stress_data(CcxParserState *state, char *fields[],
                              int count);
int parse_initial_strain_increase_data(CcxParserState *state, char *fields[],
                                       int count);
int input_option_matches_compact(const char *value, const char *canonical);
int handle_node(CcxParserState *state, const CcxKeyword *keyword);
int handle_element(CcxParserState *state, const CcxKeyword *keyword);
int handle_nset(CcxParserState *state, const CcxKeyword *keyword);
int handle_elset(CcxParserState *state, const CcxKeyword *keyword);
int handle_boundary(CcxParserState *state, const CcxKeyword *keyword);
int handle_material(CcxParserState *state, const CcxKeyword *keyword);
int handle_elastic(CcxParserState *state, const CcxKeyword *keyword);
int handle_orientation(CcxParserState *state, const CcxKeyword *keyword);
int handle_distribution(CcxParserState *state, const CcxKeyword *keyword);
int resolve_pending_sections(CcxParserState *state);
int append_pending_beam_section(CcxParserState *state, CcxError *error);
int resolve_pending_elements(CcxParserState *state);
int handle_distributing_coupling(CcxParserState *state, const CcxKeyword *keyword);
int parse_distributing_coupling_data(CcxParserState *state, char *fields[], int count);
int finish_distributing_coupling_block(CcxParserState *state, size_t line);
int resolve_pending_distributing_couplings(CcxParserState *state);
int handle_heading(CcxParserState *state, const CcxKeyword *keyword);
int handle_plastic(CcxParserState *state, const CcxKeyword *keyword);
int handle_rate_dependent(CcxParserState *state, const CcxKeyword *keyword);
int handle_creep(CcxParserState *state, const CcxKeyword *keyword);
int handle_mohr_coulomb(CcxParserState *state, const CcxKeyword *keyword);
int handle_mohr_coulomb_hardening(CcxParserState *state,
                                  const CcxKeyword *keyword);
int handle_cyclic_hardening(CcxParserState *state, const CcxKeyword *keyword);
int handle_hyperelastic(CcxParserState *state, const CcxKeyword *keyword);
int handle_hyperfoam(CcxParserState *state, const CcxKeyword *keyword);
int handle_amplitude(CcxParserState *state, const CcxKeyword *keyword);
int handle_density(CcxParserState *state, const CcxKeyword *keyword);
int input_validate_anisotropic_rules(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     size_t line, CcxError *error);
int handle_expansion(CcxParserState *state, const CcxKeyword *keyword);
int handle_initial_conditions(CcxParserState *state, const CcxKeyword *keyword);
int handle_initial_strain_increase(CcxParserState *state,
                                   const CcxKeyword *keyword);
int handle_temperature(CcxParserState *state, const CcxKeyword *keyword);
int handle_physical_constants(CcxParserState *state,
                              const CcxKeyword *keyword);
int handle_conductivity(CcxParserState *state, const CcxKeyword *keyword);
int parse_conductivity_data(CcxParserState *state, char *fields[], int count);
int handle_specific_heat(CcxParserState *state, const CcxKeyword *keyword);
int parse_specific_heat_data(CcxParserState *state, char *fields[], int count);
int handle_heat_transfer(CcxParserState *state, const CcxKeyword *keyword);
int parse_heat_transfer_data(CcxParserState *state, char *fields[], int count);
int handle_coupled_temperature_displacement(CcxParserState *state,
                                            const CcxKeyword *keyword);
int parse_coupled_temperature_displacement_data(CcxParserState *state,
                                                char *fields[], int count);
int handle_dflux(CcxParserState *state, const CcxKeyword *keyword);
int parse_dflux_data(CcxParserState *state, char *fields[], int count);
int handle_cflux(CcxParserState *state, const CcxKeyword *keyword);
int parse_cflux_data(CcxParserState *state, char *fields[], int count);
int handle_film(CcxParserState *state, const CcxKeyword *keyword);
int parse_film_data(CcxParserState *state, char *fields[], int count);
int handle_radiate(CcxParserState *state, const CcxKeyword *keyword);
int parse_radiate_data(CcxParserState *state, char *fields[], int count);
int handle_unsupported_thermal_keyword(CcxParserState *state,
                                       const CcxKeyword *keyword);
int handle_dload(CcxParserState *state, const CcxKeyword *keyword);
int handle_dsload(CcxParserState *state, const CcxKeyword *keyword);
int handle_solid_section(CcxParserState *state, const CcxKeyword *keyword);
int handle_change_solid_section(CcxParserState *state,
                                const CcxKeyword *keyword);
int handle_beam_section(CcxParserState *state, const CcxKeyword *keyword);
int handle_shell_section(CcxParserState *state, const CcxKeyword *keyword);
int handle_nodal_thickness(CcxParserState *state, const CcxKeyword *keyword);
int handle_equation(CcxParserState *state, const CcxKeyword *keyword);
int handle_mpc(CcxParserState *state, const CcxKeyword *keyword);
int parse_mpc_data(CcxParserState *state, char *fields[], int count);
int finish_mpc_block(CcxParserState *state, size_t line);
void mpc_parser_reset(CcxParserState *state);
int handle_surface(CcxParserState *state, const CcxKeyword *keyword);
int handle_surface_interaction(CcxParserState *state, const CcxKeyword *keyword);
int handle_surface_behavior(CcxParserState *state, const CcxKeyword *keyword);
int handle_gap_conductance(CcxParserState *state, const CcxKeyword *keyword);
int parse_gap_conductance_data(CcxParserState *state, char *fields[],
                               int count);
int handle_friction(CcxParserState *state, const CcxKeyword *keyword);
int handle_change_surface_behavior(CcxParserState *state,
                                   const CcxKeyword *keyword);
int handle_change_friction(CcxParserState *state,
                           const CcxKeyword *keyword);
int handle_change_contact_type(CcxParserState *state,
                               const CcxKeyword *keyword);
int finish_contact_behavior_change(CcxParserState *state, size_t line);
void input_contact_change_reset(CcxParserState *state);
int handle_contact_damping(CcxParserState *state, const CcxKeyword *keyword);
int handle_contact_pair(CcxParserState *state, const CcxKeyword *keyword);
int handle_clearance(CcxParserState *state, const CcxKeyword *keyword);
int handle_tie(CcxParserState *state, const CcxKeyword *keyword);
int handle_coupling(CcxParserState *state, const CcxKeyword *keyword);
int handle_kinematic(CcxParserState *state, const CcxKeyword *keyword);
int handle_rigid_body(CcxParserState *state, const CcxKeyword *keyword);
int handle_spring(CcxParserState *state, const CcxKeyword *keyword);
int handle_dashpot(CcxParserState *state, const CcxKeyword *keyword);
int handle_mass(CcxParserState *state, const CcxKeyword *keyword);
int handle_step(CcxParserState *state, const CcxKeyword *keyword);
int handle_static(CcxParserState *state, const CcxKeyword *keyword);
int handle_visco(CcxParserState *state, const CcxKeyword *keyword);
int parse_visco_data(CcxParserState *state, char *fields[], int count);
int handle_dynamic(CcxParserState *state, const CcxKeyword *keyword);
int handle_damping(CcxParserState *state, const CcxKeyword *keyword);
int handle_frequency(CcxParserState *state, const CcxKeyword *keyword);
int handle_buckle(CcxParserState *state, const CcxKeyword *keyword);
int handle_modal_dynamic(CcxParserState *state, const CcxKeyword *keyword);
int handle_cload(CcxParserState *state, const CcxKeyword *keyword);
int parse_frequency_option(const char *text, double *value, CcxParserState *state);
int handle_el_print(CcxParserState *state, const CcxKeyword *keyword);
int handle_node_print(CcxParserState *state, const CcxKeyword *keyword);
int handle_node_file(CcxParserState *state, const CcxKeyword *keyword);
int handle_el_file(CcxParserState *state, const CcxKeyword *keyword);
int handle_contact_print(CcxParserState *state, const CcxKeyword *keyword);
int handle_contact_file(CcxParserState *state, const CcxKeyword *keyword);
int handle_end_step(CcxParserState *state, const CcxKeyword *keyword);

#endif /* INPUT_INTERNAL_H */
