#ifndef CCX_C_ANALYSIS_H
#define CCX_C_ANALYSIS_H

#include "model.h"

/*
 * 分析步中的节点温度记录。
 * node_index 为从 0 开始的节点数组索引，value 为该节点在当前步的温度。
 */
typedef struct CcxTemperatureEntry {
    ccx_int node_index;               /* 节点数组索引。 */
    double value;                     /* 当前分析步温度值。 */
} CcxTemperatureEntry;

/*
 * 稳态热传导步内 *BOUNDARY 自由度 11 指定的节点温度。
 * 独立保存在分析请求中，不写入模型的机械位移约束。
 */
typedef struct CcxThermalBoundary {
    ccx_int node_index;               /* 节点数组索引。 */
    double value;                     /* 指定温度值。 */
} CcxThermalBoundary;

/*
 * 稳态热传导步内展开到单个单元面的 *DFLUX 分布热流。
 * element_index 为单元数组索引；face 为从 1 开始的单元面编号；
 * value 为每单位面积的热流值。
 */
typedef struct CcxThermalDflux {
    ccx_int element_index;            /* 单元数组索引。 */
    int face;                         /* 单元面编号。 */
    double value;                     /* 分布热流值。 */
} CcxThermalDflux;

/*
 * 稳态热传导步内按节点累加的 *CFLUX 集中热流。
 * node_index 为节点数组索引；value 为已累加的集中热流值。
 */
typedef struct CcxThermalCflux {
    ccx_int node_index;               /* 节点数组索引。 */
    double value;                     /* 集中热流值。 */
} CcxThermalCflux;

/*
 * 稳态热传导步内展开到单个单元面的 *FILM 对流边界。
 * element_index 为单元数组索引；face 为从 1 开始的单元面编号；
 * sink_temperature 为环境温度（强制对流时未使用）；coefficient 为膜系数；
 * forced 为 1 表示 F1FC..F9FC 强制对流形式，ambient_node_index 为强制
 * 对流环境节点数组索引（非强制对流时为 -1）。
 */
typedef struct CcxThermalFilm {
    ccx_int element_index;            /* 单元数组索引。 */
    int face;                         /* 单元面编号。 */
    double sink_temperature;          /* 环境温度。 */
    double coefficient;               /* 膜系数。 */
    int forced;                       /* 1 表示强制对流环境节点形式。 */
    ccx_int ambient_node_index;       /* 环境节点数组索引。 */
} CcxThermalFilm;

/*
 * 稳态热传导步内展开到单个单元面的 *RADIATE 非线性辐射边界。
 * element_index 为单元数组索引；face 为从 1 开始的单元面编号；
 * sink_temperature 为环境温度；emissivity 为发射率（非负）。
 */
typedef struct CcxThermalRadiate {
    ccx_int element_index;            /* 单元数组索引。 */
    int face;                         /* 单元面编号。 */
    double sink_temperature;          /* 环境温度。 */
    double emissivity;                /* 发射率。 */
} CcxThermalRadiate;

/*
 * 动力学初始条件中的单个节点自由度记录。
 * node_index 为从 0 开始的节点索引，dof 为 1 到 6 的整体自由度，
 * value 为初始位移或初始速度值。
 */
typedef struct CcxInitialCondition {
    ccx_int node_index;               /* 节点数组索引。 */
    int dof;                          /* 整体自由度 1 到 6。 */
    double value;                     /* 初始位移或初始速度。 */
} CcxInitialCondition;

/*
 * *MODAL DAMPING 直接模态阻尼数据行。
 * low_mode 和 high_mode 为从 1 开始的模态号闭区间，zeta 为该区间内各阶
 * 模态的粘性阻尼比。
 */
typedef struct CcxModalDampingRange {
    ccx_int low_mode;                 /* 区间起始模态号（从 1 开始）。 */
    ccx_int high_mode;                /* 区间终止模态号（含）。 */
    double zeta;                      /* 模态粘性阻尼比。 */
} CcxModalDampingRange;

/*
 * 动力或模态动力步内多个 *NODE PRINT 请求记录，保持输入顺序。
 * nset 为节点集合名称（空串表示全部节点）；u/rot/nt/v/rf 为输出分量；
 * totals 为反力总计模式：0 无、1 TOTALS=YES、2 TOTALS=ONLY；
 * frequency 为打印频率；timepoints 为时间点集名称。
 */
typedef struct CcxNodePrintRequest {
    char nset[CCX_NAME_MAX];
    int u;
    int rot;
    int nt;
    int rfl;
    int v;
    int rf;
    int totals;
    int global;
    double frequency;
    char timepoints[CCX_NAME_MAX];
} CcxNodePrintRequest;

/*
 * 单个 *MODAL DYNAMIC 分析步的配置快照。
 * 在多步模态动力中保存前一模态动力步的时间控制、阻尼、载荷和输出请求，
 * 避免打开下一 *STEP 时单步字段重置导致第一步配置丢失。loads、dloads、
 * modal_damping_ranges 与 node_print_requests 由分析请求拥有并在释放时释放。
 */
typedef struct CcxModalDynamicStep {
    int modal_dynamic_direct;                   /* 是否固定步长。 */
    double modal_dynamic_initial_increment;     /* 初始时间增量。 */
    double modal_dynamic_time_period;           /* 分析步总时间。 */
    double modal_dynamic_min_increment;         /* 最小时间增量。 */
    double modal_dynamic_max_increment;         /* 最大时间增量。 */
    double modal_dynamic_deltmx;                /* DIRECT=NO 的力增量上限。 */
    int modal_dynamic_steady;                   /* 是否 STEADY STATE。 */
    double modal_dynamic_precision;             /* STEADY STATE 相对精度。 */
    ccx_int step_max_increments;                /* 本步 *STEP,INC 增量上限。 */
    int modal_damping_defined;                  /* 本步是否定义 *MODAL DAMPING。 */
    int modal_damping_rayleigh;                 /* 1 为 RAYLEIGH，0 为直接阻尼。 */
    double modal_damping_alpha;                 /* RAYLEIGH 质量比例系数。 */
    double modal_damping_beta;                  /* RAYLEIGH 刚度比例系数。 */
    CcxModalDampingRange *modal_damping_ranges; /* 直接模态阻尼区间数组。 */
    ccx_int modal_damping_range_count;          /* 直接模态阻尼区间数量。 */
    size_t modal_damping_range_capacity;        /* 直接模态阻尼区间容量。 */
    CcxLoad *loads;                             /* 本步集中力快照。 */
    ccx_int load_count;                         /* 集中力快照数量。 */
    CcxDistributedLoad *dloads;                 /* 本步分布载荷快照。 */
    ccx_int dload_count;                        /* 分布载荷快照数量。 */
    ccx_int steady_base_motion_count;           /* 本步基础运动请求数量。 */
    ccx_int steady_boundary_override_count;     /* 本步边界覆盖请求数量。 */
    int node_file_u;                            /* 节点文件位移请求。 */
    int node_file_rot;                          /* 节点文件转角请求。 */
    int node_file_nt;                           /* 节点文件温度请求。 */
    int node_file_rf;                           /* 节点文件反力请求。 */
    int node_file_pu;                           /* 节点文件幅值相位请求。 */
    int node_file_v;                            /* 节点文件速度请求。 */
    int node_file_frequency;                    /* 节点文件输出频率。 */
    char node_file_nset[CCX_NAME_MAX];          /* 节点文件集合过滤。 */
    int el_file_s;                              /* 单元文件应力请求。 */
    int el_file_section_forces;                 /* 单元文件梁截面力请求。 */
    int el_file_e;                              /* 单元文件应变请求。 */
    int el_file_the;                            /* 单元文件热应变请求。 */
    int el_file_me;                             /* 单元文件机械应变请求。 */
    int el_file_phs;                            /* 单元文件幅值相位请求。 */
    int el_file_peeq;                           /* 单元文件等效塑性应变请求。 */
    int el_file_noe;                            /* 单元文件节点外推标记。 */
    int el_file_ener;                           /* 单元文件应变能请求。 */
    int el_file_frequency;                      /* 单元文件输出频率。 */
    char el_file_elset[CCX_NAME_MAX];           /* 单元文件集合过滤。 */
    char el_file_nset[CCX_NAME_MAX];            /* 单元文件节点集合过滤。 */
    int node_print_u;                           /* 节点打印位移请求。 */
    int node_print_rot;                         /* 节点打印转角请求。 */
    int node_print_nt;                          /* 节点打印温度请求。 */
    int node_print_rf;                          /* 节点打印反力请求。 */
    int node_print_totals;                      /* 节点反力总计模式。 */
    int node_print_global;                      /* 节点打印是否输出整体坐标。 */
    int node_print_v;                           /* 节点打印速度请求。 */
    double node_print_frequency;                /* 节点打印频率。 */
    char node_print_nset[CCX_NAME_MAX];         /* 节点打印集合。 */
    char node_print_timepoints[CCX_NAME_MAX];   /* 节点打印时间点集名称。 */
    CcxNodePrintRequest *node_print_requests;   /* 本步多个 *NODE PRINT 请求快照。 */
    ccx_int node_print_request_count;           /* 节点打印请求快照数量。 */
    size_t node_print_request_capacity;         /* 节点打印请求快照容量。 */
    int el_print_s;                             /* 单元打印应力请求。 */
    int el_print_e;                             /* 单元打印应变请求。 */
    int el_print_me;                            /* 单元打印机械应变请求。 */
    int el_print_peeq;                          /* 单元打印塑性应变请求。 */
    int el_print_cent;                          /* 单元打印离心力请求。 */
    int el_print_coord;                         /* 单元打印坐标请求。 */
    int el_print_ener;                          /* 静态单元打印积分点能量密度请求。 */
    int el_print_else;                          /* 单元打印总内能请求。 */
    int el_print_elke;                          /* 单元打印总动能请求。 */
    int el_print_evol;                          /* 单元打印总体积请求。 */
    int el_print_totals;                        /* 单元打印总计模式。 */
    double el_print_frequency;                  /* 单元打印频率。 */
    char el_print_elset[CCX_NAME_MAX];          /* 单元打印集合。 */
    int el_print_global;                        /* 单元打印坐标系：0 未指定，1 YES，2 NO。 */
    int contact_file_cdisp;                     /* 接触文件位移请求。 */
    int contact_file_cstress;                   /* 接触文件应力请求。 */
    int contact_file_cels;                      /* 接触文件弹簧能量请求。 */
    double contact_file_frequency;              /* 接触文件输出频率。 */
    char contact_file_nset[CCX_NAME_MAX];       /* 接触文件集合过滤。 */
    int contact_print_cdis;                     /* 接触打印位移请求。 */
    int contact_print_cstr;                     /* 接触打印应力请求。 */
    int contact_print_cels;                     /* 接触打印弹簧能量请求。 */
    int contact_print_cnum;                     /* 接触打印单元数请求。 */
    int contact_print_cf;                       /* 接触打印总力请求。 */
    int contact_print_cfn;                      /* 接触打印法向力请求。 */
    int contact_print_cfs;                      /* 接触打印切向力请求。 */
    int contact_print_totals;                   /* 接触打印总计模式。 */
    double contact_print_frequency;             /* 接触打印频率。 */
    char contact_print_slave[CCX_NAME_MAX];     /* 接触打印从面过滤。 */
    char contact_print_master[CCX_NAME_MAX];    /* 接触打印主面过滤。 */
    char contact_print_nset[CCX_NAME_MAX];      /* 接触打印节点集过滤。 */
} CcxModalDynamicStep;

/*
 * 稳态频响单个 *NODE PRINT 块的节点集合与输出分量请求。
 * nset 为空串表示全部节点；u、rot、rf 分别表示是否写出位移、转角、反力块。
 * 允许同一稳态分析步内出现多个 *NODE PRINT 块，按出现顺序保存。
 */
typedef struct CcxSteadyNodePrint {
    char nset[CCX_NAME_MAX];          /* 节点打印集合名称，空串表示全部。 */
    int u;                            /* 是否打印位移 U。 */
    int rot;                          /* 是否打印转角 ROT。 */
    int rf;                           /* 是否打印反力 RF。 */
    int global;                       /* 是否以整体坐标打印（GLOBAL=YES）。 */
} CcxSteadyNodePrint;

/*
 * 稳态频响步内 *BOUNDARY 指定的简谐非零指定位移覆盖记录。
 * node_index 为从 0 开始的节点索引，dof 为 1 到 6 的整体自由度，
 * value 为实部位移幅值（零相位）；该记录由分析请求拥有，不修改模型
 * 全局约束的零值，仅用于稳态频响步及其中调用的模态叠加修正。
 */
typedef struct CcxSteadyBoundaryOverride {
    ccx_int node_index;               /* 受约束节点的数组索引。 */
    int dof;                          /* 整体自由度 1 到 6。 */
    double value;                     /* 实部指定位移幅值。 */
    ccx_int amplitude_index;          /* 时间振幅曲线索引，-1 表示无振幅。 */
} CcxSteadyBoundaryOverride;

/*
 * *BASE MOTION 基础运动请求记录（稳态频响与模态动力共用）。
 * dof 为整体平移自由度 1 到 3；amplitude_index 为定义在步前的振幅曲线
 * 索引；acceleration 为 1 表示 TYPE=ACCELERATION（稳态求解按 A/(-omega^2)
 * 转换为边界位移幅值，仅稳态频响支持），0 表示 TYPE=DISPLACEMENT
 * （稳态按频率幅值、模态动力按时间幅值直接作为边界位移）。该记录由分析
 * 请求拥有，新 *STEP 开始时清空，同一自由度重复定义时后定义覆盖前定义。
 */
typedef struct CcxSteadyBaseMotion {
    int dof;                          /* 基础运动方向自由度 1 到 3。 */
    ccx_int amplitude_index;          /* 振幅曲线索引。 */
    int acceleration;                 /* 1 为加速度，0 为位移。 */
} CcxSteadyBaseMotion;

/*
 * *TIME POINTS 命名的输出时间点集合。
 * values 为按升序保存的时间点数组，由分析请求拥有并由输入关键字填充；
 * count 为时间点数量，capacity 为已分配的数组容量。
 */
typedef struct CcxTimePointSet {
    char name[CCX_NAME_MAX];          /* 时间点集合名称。 */
    double *values;                   /* 严格递增的非负时间点数组。 */
    ccx_int count;                    /* 时间点数量。 */
    size_t capacity;                  /* 时间点数组容量。 */
} CcxTimePointSet;

/*
 * 线性静力预载步的 DAT 打印请求快照。
 * 保存第一分析步的节点/单元/接触打印分量、频率、集合过滤与步时间，
 * 供预载后模态或屈曲结果的 .dat 输出重现预载步打印块。
 */
typedef struct CcxPreloadPrintSpec {
    int node_print_u;                           /* 是否打印预载步节点位移。 */
    int node_print_rot;                         /* 是否打印预载步节点转角。 */
    int node_print_nt;                          /* 是否打印预载步节点温度。 */
    int node_print_rf;                          /* 是否打印预载步节点反力。 */
    int node_print_totals;                      /* 预载步节点反力总计模式：0 无、1 YES、2 ONLY。 */
    int node_print_global;                      /* 预载步节点打印是否输出整体坐标。 */
    int node_print_v;                           /* 预载步是否打印节点速度。 */
    int el_print_s;                             /* 是否打印预载步单元应力。 */
    int el_print_e;                             /* 是否打印预载步单元应变。 */
    int el_print_me;                            /* 是否打印预载步单元机械应变。 */
    int el_print_peeq;                          /* 是否打印预载步等效塑性应变。 */
    int el_print_cent;                          /* 是否打印预载步离心力。 */
    int el_print_coord;                         /* 是否打印预载步积分点坐标。 */
    int el_print_ener;                          /* 是否打印预载步能量密度。 */
    int el_print_else;                          /* 是否打印预载步单元内能。 */
    int el_print_evol;                          /* 是否打印预载步单元体积。 */
    int el_print_elke;                          /* 是否打印预载步总动能。 */
    int el_print_global;                        /* 预载步单元打印坐标系：0 未指定，1 YES，2 NO。 */
    int node_file_u;                            /* 预载步 *NODE FILE 位移请求。 */
    int node_file_rot;                          /* 预载步 *NODE FILE 转角请求。 */
    int node_file_nt;                           /* 预载步 *NODE FILE 温度请求。 */
    int node_file_rf;                           /* 预载步 *NODE FILE 反力请求。 */
    int node_file_pu;                           /* 预载步 *NODE FILE 幅值相位请求。 */
    int node_file_v;                            /* 预载步 *NODE FILE 速度请求。 */
    int node_file_frequency;                    /* 预载步 *NODE FILE 输出频率。 */
    int node_file_explicit;                     /* 预载步是否显式出现 *NODE FILE。 */
    char node_file_nset[CCX_NAME_MAX];          /* 预载步 *NODE FILE 节点集合过滤。 */
    int el_file_s;                              /* 预载步 *EL FILE 应力请求。 */
    int el_file_section_forces;                 /* 预载步 *EL FILE 截面力请求。 */
    int el_file_e;                              /* 预载步 *EL FILE 总应变请求。 */
    int el_file_the;                            /* 预载步 *EL FILE 热应变请求。 */
    int el_file_me;                             /* 预载步 *EL FILE 机械应变请求。 */
    int el_file_phs;                            /* 预载步 *EL FILE 幅值相位请求。 */
    int el_file_peeq;                           /* 预载步 *EL FILE 等效塑性应变请求。 */
    int el_file_sdv;                            /* 预载步 *EL FILE 状态变量请求。 */
    int el_file_noe;                            /* 预载步 *EL FILE 节点外推请求。 */
    int el_file_ener;                           /* 预载步 *EL FILE 应变能请求。 */
    int el_file_frequency;                      /* 预载步 *EL FILE 输出频率。 */
    char el_file_elset[CCX_NAME_MAX];           /* 预载步 *EL FILE 单元集合过滤。 */
    char el_file_nset[CCX_NAME_MAX];            /* 预载步 *EL FILE 节点集合过滤。 */
    int contact_file_cdisp;                     /* 预载步 *CONTACT FILE 接触位移请求。 */
    int contact_file_cstress;                   /* 预载步 *CONTACT FILE 接触应力请求。 */
    int contact_file_cels;                      /* 预载步 *CONTACT FILE 接触弹簧能量请求。 */
    double contact_file_frequency;              /* 预载步 *CONTACT FILE 输出频率。 */
    char contact_file_nset[CCX_NAME_MAX];       /* 预载步 *CONTACT FILE 节点集合过滤。 */
    double node_print_frequency;                /* 预载步节点打印频率。 */
    double el_print_frequency;                  /* 预载步单元打印频率。 */
    char node_print_nset[CCX_NAME_MAX];         /* 预载步节点打印集合。 */
    char el_print_elset[CCX_NAME_MAX];          /* 预载步单元打印集合。 */
    int contact_print_cdis;                     /* 预载步接触位移打印请求。 */
    int contact_print_cstr;                     /* 预载步接触应力打印请求。 */
    int contact_print_cels;                     /* 预载步接触弹簧能量打印请求。 */
    int contact_print_cnum;                     /* 预载步接触单元数量打印请求。 */
    int contact_print_cf;                       /* 预载步总接触力统计打印请求。 */
    int contact_print_cfn;                      /* 预载步法向接触力统计打印请求。 */
    int contact_print_cfs;                      /* 预载步切向接触力统计打印请求。 */
    int contact_print_totals;                   /* 预载步接触打印总计模式：0 无、1 YES、2 ONLY。 */
    double contact_print_frequency;             /* 预载步接触打印频率。 */
    char contact_print_slave[CCX_NAME_MAX];     /* 预载步接触从面过滤。 */
    char contact_print_master[CCX_NAME_MAX];    /* 预载步接触主面过滤。 */
    char contact_print_nset[CCX_NAME_MAX];      /* 预载步接触打印节点集过滤。 */
    CcxNodePrintRequest *node_print_requests;   /* 预载步多个 *NODE PRINT 请求深拷贝。 */
    ccx_int node_print_request_count;           /* 预载步节点打印请求数量。 */
    size_t node_print_request_capacity;         /* 预载步节点打印请求容量。 */
    double step_time;                           /* 预载步保存的分析步时间。 */
} CcxPreloadPrintSpec;

/*
 * *CHANGE SOLID SECTION 材料修改请求记录。
 * elset 为被修改材料分配的单元集合名称，material 为新材料名称；多个记录
 * 按输入顺序保存并在第二线性静力分析中顺序生效，后定义覆盖前定义。
 */
typedef struct CcxSolidSectionChange {
    char elset[CCX_NAME_MAX];         /* 单元集合名称。 */
    char material[CCX_NAME_MAX];      /* 新材料名称。 */
} CcxSolidSectionChange;

/*
 * 第二线性静力步 *INITIAL STRAIN INCREASE 记录。
 * element_index 为单元数组索引；integration_point 为从 0 开始的积分点序号；
 * values 为六个初始塑性应变增量，按输入顺序累加到第二静力步模型副本，
 * 不修改第一静力步使用的原始初始塑性应变。
 */
typedef struct CcxInitialStrainIncrease {
    ccx_int element_index;            /* 单元数组索引。 */
    int integration_point;            /* 从 0 开始的积分点序号。 */
    double values[6];                 /* 六分量应变增量。 */
} CcxInitialStrainIncrease;

/*
 * *SECTION PRINT 截面力/力矩统计输出请求。
 * name 为 NAME 选项给出的请求名称（用于标识和重复检查，不直接写入输出标题）；
 * surface 为 SURFACE 选项的表面名称，surface_index 为解析时解析到的模型表面
 * 索引；sof、som 分别表示请求了 SOF（含 SOAREA 映射）或 SOM 数据标签。
 * 旧程序把 SOF、SOM、SOAREA 统一映射为同一完整统计块，本请求中任一标志置位
 * 均输出完整统计块。记录由分析请求拥有，新 *STEP 时清空。
 */
typedef struct CcxSectionPrintRequest {
    char name[CCX_NAME_MAX];          /* NAME 选项输出请求名称。 */
    char surface[CCX_NAME_MAX];       /* SURFACE 选项表面名称。 */
    ccx_int surface_index;            /* 解析时得到的模型表面索引。 */
    int sof;                          /* 是否请求 SOF 或 SOAREA 标签。 */
    int som;                          /* 是否请求 SOM 标签。 */
} CcxSectionPrintRequest;

/*
 * 分析请求和求解控制信息。
 * 包含分析步标记、输出请求、打印频率以及当前步的节点温度覆盖值。
 */
/*
 * 当前分析步的接触对模型变更记录。
 * pair_index 为模型中接触对数组索引；disabled 为 1 表示 REMOVE
 * （禁用接触对），为 0 表示 ADD（启用接触对）。同一接触对多次出现时
 * 按数组顺序最后一条生效。
 */
typedef struct CcxContactPairChange {
    ccx_int pair_index;                 /* 模型接触对数组索引。 */
    int disabled;                       /* 1 表示 REMOVE 禁用，0 表示 ADD 启用。 */
} CcxContactPairChange;

/*
 * 元素模型变更动作编号。
 * REMOVE 把活动单元从当前分析步模型移除；ADD_WITH_STRAIN 重新激活单元并
 * 保留其当前总应变（即不设置应力-free 初始应变）；ADD 表示应力-free
 * 重新激活（旧程序的 ADD 与 ADD=STRAINFREE 等价），激活时保存当前积分点
 * 应变作为初始应变使该瞬间应力为零。MECHSTRAINTORESIDUAL 本实现暂不支持
 * 并明确报错。
 */
typedef enum CcxElementChangeAction {
    CCX_ELEMENT_CHANGE_REMOVE = 0,       /* 单元移除。 */
    CCX_ELEMENT_CHANGE_ADD = 1,          /* 应力-free 重新激活。 */
    CCX_ELEMENT_CHANGE_ADD_WITH_STRAIN = 2, /* 带当前应变重新激活。 */
    CCX_ELEMENT_CHANGE_MECH_TO_RESIDUAL = 3 /* 机械应变转残余应变。 */
} CcxElementChangeAction;

/*
 * 当前分析步的元素模型变更记录。
 * element_index 为模型中单元数组索引；action 为 CcxElementChangeAction
 * 编号。同一分析步内同一单元重复出现视为输入错误。
 */
typedef struct CcxElementChange {
    ccx_int element_index;              /* 模型单元数组索引。 */
    int action;                         /* 变更动作编号。 */
} CcxElementChange;

/*
 * 接触相互作用行为/摩擦跨步变更记录类型编号。
 * 1 表示 *CHANGE SURFACE BEHAVIOR，2 表示 *CHANGE FRICTION。
 */
#define CCX_CONTACT_CHANGE_BEHAVIOR 1
#define CCX_CONTACT_CHANGE_FRICTION 2

/*
 * *CHANGE SURFACE BEHAVIOR / *CHANGE FRICTION 的步内参数变更记录。
 * step_number 为变更生效的 1 基分析步号；interaction_index 指向模型相互
 * 作用数组；kind 为变更类型。behavior 部分保存整组压力-过盈关系参数与
 * 表格点深拷贝，friction 部分保存摩擦系数与切向罚刚度。记录在后续分析步
 * 中持续生效，直到同一类型被再次修改。
 */
typedef struct CcxContactBehaviorChange {
    int kind;                           /* 变更类型：行为 1，摩擦 2。 */
    int step_number;                    /* 生效分析步号（1 基）。 */
    ccx_int interaction_index;          /* 模型相互作用数组索引。 */
    int behavior_defined;               /* 是否定义压力-过盈关系。 */
    int behavior_linear;                /* 1 表示线性关系。 */
    int behavior_hard;                  /* 1 表示 HARD 关系。 */
    int behavior_exponential;           /* 1 表示指数关系。 */
    int behavior_tied;                  /* 1 表示 TIED 关系。 */
    int behavior_tabular;               /* 1 表示表格关系。 */
    double normal_stiffness;            /* 法向罚刚度。 */
    double linear_tension;              /* 线性扩展大间隙张拉值。 */
    double linear_c0;                   /* 线性扩展 c0 系数。 */
    int linear_extended;                /* 1 表示线性扩展字段已给出。 */
    double exponential_c0;              /* 指数关系 c0。 */
    double exponential_p0;              /* 指数关系 p0。 */
    CcxContactTabularPoint *tabular_points; /* 表格点数组深拷贝。 */
    ccx_int tabular_count;              /* 表格点数量。 */
    int friction_defined;               /* 是否定义摩擦。 */
    double friction_coefficient;        /* 摩擦系数。 */
    double friction_stiffness;          /* 切向罚刚度。 */
} CcxContactBehaviorChange;

/*
 * *CHANGE CONTACT TYPE 的接触类型切换记录。
 * step_number 为生效的 1 基分析步号；target_type 为目标接触类型：
 * 1 表示 NODE TO SURFACE，3 表示 MASSLESS。切换记录在对应分析步开始时
 * 对全部接触对生效。
 */
typedef struct CcxContactTypeChange {
    int step_number;                    /* 生效分析步号（1 基）。 */
    int target_type;                    /* 目标接触对类型（1 或 3）。 */
} CcxContactTypeChange;

/*
 * 第四/第五分析步之前的几何非线性静力步快照（第 3、第 4 步）。
 * 保存该步的增量控制参数、载荷/分布载荷/温度、方程与位移约束、输出请求
 * 以及元素模型变更记录，供四步或五步连续 NLGEOM 静力序列逐步恢复。
 */
typedef struct CcxNlgeomStepSnapshot {
    double static_initial_increment;           /* 本步初始增量比例。 */
    double static_time_period;                 /* 本步总时间。 */
    double static_min_increment;               /* 本步最小增量。 */
    double static_max_increment;               /* 本步最大增量。 */
    int static_direct;                         /* 本步是否固定增量。 */
    ccx_int step_max_increments;               /* 本步 *STEP,INC 上限。 */
    CcxLoad *loads;                            /* 本步集中力快照。 */
    ccx_int load_count;                        /* 集中力数量。 */
    size_t load_capacity;                      /* 集中力容量。 */
    CcxDistributedLoad *dloads;                /* 本步分布载荷快照。 */
    ccx_int dload_count;                       /* 分布载荷数量。 */
    size_t dload_capacity;                     /* 分布载荷容量。 */
    CcxTemperatureEntry *temperatures;         /* 本步温度覆盖快照。 */
    ccx_int temperature_count;                 /* 温度记录数量。 */
    size_t temperature_capacity;               /* 温度容量。 */
    CcxMpcEquation *equations;                 /* 本步方程深拷贝快照。 */
    ccx_int equation_count;                    /* 方程数量。 */
    CcxConstraint *constraints;                /* 本步位移约束快照。 */
    ccx_int constraint_count;                  /* 位移约束数量。 */
    size_t constraint_capacity;                /* 位移约束容量。 */
    CcxPreloadPrintSpec print;                 /* 本步 DAT/文件打印请求快照。 */
    CcxElementChange *element_changes;         /* 本步元素模型变更记录。 */
    ccx_int element_change_count;              /* 元素模型变更数量。 */
    CcxContactPairChange *contact_pair_changes; /* 本步接触对模型变更记录。 */
    ccx_int contact_pair_change_count;         /* 本步接触对模型变更数量。 */
} CcxNlgeomStepSnapshot;

typedef struct CcxAnalysisSpec {
    int has_step;                               /* 是否已读取 *STEP。 */
    int has_heat;                               /* 是否已读取 *HEAT TRANSFER。 */
    int has_coupled;                            /* 是否已读取 *COUPLED TEMPERATURE-DISPLACEMENT。 */
    int coupled_steady_state;                   /* 1 表示耦合步 STEADY STATE 选项。 */
    int coupled_direct;                         /* 1 表示耦合步 DIRECT 固定增量。 */
    double coupled_initial_increment;           /* 耦合步初始时间增量。 */
    double coupled_time_period;                 /* 耦合步总时间。 */
    double coupled_min_increment;               /* 耦合步最小时间增量。 */
    double coupled_max_increment;               /* 耦合步最大时间增量。 */
    double coupled_deltmx;                      /* 耦合步 DELTMX 温度增量上限，缺省 1e30。 */
    double coupled_alpha;                       /* 耦合步隐式动力 HHT-α 参数，缺省 -0.05。 */
    char coupled_solver[CCX_NAME_MAX];          /* 耦合步 SOLVER 选项规范化名称。 */
    int heat_steady_state;                      /* 1 表示 STEADY STATE 稳态热传导。 */
    double heat_initial_increment;              /* 热分析初始时间增量。 */
    double heat_time_period;                    /* 热分析步时间周期。 */
    double heat_min_increment;                  /* 热分析最小时间增量。 */
    double heat_max_increment;                  /* 热分析最大时间增量。 */
    int step_amplitude;                         /* *STEP,AMPLITUDE：0 缺省，1 RAMP，2 STEP。 */
    int thermal_network;                        /* *STEP,THERMAL NETWORK 标记。 */
    CcxThermalBoundary *thermal_boundaries;     /* 热温度边界数组。 */
    ccx_int thermal_boundary_count;             /* 热温度边界数量。 */
    size_t thermal_boundary_capacity;           /* 热温度边界数组容量。 */
    CcxThermalDflux *thermal_dfluxes;           /* 展开后的分布热流数组。 */
    ccx_int thermal_dflux_count;                /* 分布热流数量。 */
    size_t thermal_dflux_capacity;              /* 分布热流数组容量。 */
    CcxThermalCflux *thermal_cfluxes;           /* 累加后的集中热流数组。 */
    ccx_int thermal_cflux_count;                /* 集中热流数量。 */
    size_t thermal_cflux_capacity;              /* 集中热流数组容量。 */
    CcxThermalFilm *thermal_films;              /* 展开后的对流边界数组。 */
    ccx_int thermal_film_count;                 /* 对流边界数量。 */
    size_t thermal_film_capacity;               /* 对流边界数组容量。 */
    CcxThermalRadiate *thermal_radiates;        /* 展开后的辐射边界数组。 */
    ccx_int thermal_radiate_count;              /* 辐射边界数量。 */
    size_t thermal_radiate_capacity;            /* 辐射边界数组容量。 */
    int node_print_rfl;                         /* 是否在 DAT 打印热生成 RFL。 */
    int el_print_hfl;                           /* 是否在 DAT 打印积分点热流 HFL。 */
    int has_static;                             /* 是否已读取 *STATIC。 */
    int has_visco;                              /* 是否已读取 *VISCO。 */
    double visco_cetol;                         /* *VISCO 的 CETOL 蠕变收敛容差。 */
    char visco_solver[CCX_NAME_MAX];            /* *VISCO 的 SOLVER 选项（已校验）。 */
    char static_solver[CCX_NAME_MAX];           /* *STATIC 的 SOLVER 选项（已规范化）。 */
    int controls_time_incrementation;           /* 是否读取 *CONTROLS,TIME INCREMENTATION。 */
    int controls_i0;                            /* 控制参数 i0（最大迭代次数），0 表示未给出。 */
    int controls_integer[8];                    /* 第一行时间增量控制整数参数。 */
    double controls_real[8];                    /* 第二行时间增量控制实数参数。 */
    int step_closed;                            /* 是否已读取 *END STEP。 */
    double step_time;                           /* 分析步时间，阶段3固定为 1。 */
    CcxContactPairChange *contact_pair_changes; /* 当前步接触对模型变更记录数组。 */
    ccx_int contact_pair_change_count;          /* 当前步接触对模型变更记录数量。 */
    size_t contact_pair_change_capacity;        /* 接触对模型变更记录数组容量。 */
    CcxContactBehaviorChange *contact_behavior_changes; /* 接触行为/摩擦步变更记录数组。 */
    ccx_int contact_behavior_change_count;      /* 接触行为/摩擦步变更记录数量。 */
    size_t contact_behavior_change_capacity;    /* 接触行为/摩擦变更记录容量。 */
    CcxContactTypeChange *contact_type_changes; /* *CHANGE CONTACT TYPE 步内切换记录数组。 */
    ccx_int contact_type_change_count;          /* 接触类型切换记录数量。 */
    size_t contact_type_change_capacity;        /* 接触类型切换记录容量。 */
    CcxElementChange *element_changes;          /* 当前步元素模型变更记录数组。 */
    ccx_int element_change_count;               /* 当前步元素模型变更记录数量。 */
    size_t element_change_capacity;             /* 当前步元素模型变更记录容量。 */
    CcxElementChange *preload_element_changes;  /* 第一分析步元素模型变更快照。 */
    ccx_int preload_element_change_count;       /* 第一分析步元素模型变更数量。 */
    CcxContactPairChange *preload_contact_pair_changes; /* 第一分析步接触对模型变更快照。 */
    ccx_int preload_contact_pair_change_count;  /* 第一分析步接触对模型变更数量。 */
    CcxContactPairChange *second_contact_pair_changes; /* 第二分析步接触对模型变更快照。 */
    ccx_int second_contact_pair_change_count;   /* 第二分析步接触对模型变更数量。 */

    int node_file_u;                            /* 是否输出节点位移到 FRD。 */
    int node_file_rot;                          /* 是否输出节点转角到 FRD。 */
    int node_file_nt;                           /* 是否输出节点温度到 FRD。 */
    int node_file_rf;                           /* 是否输出节点反力到 FRD。 */
    int node_file_pu;                           /* 是否输出稳态频响节点位移幅值/相位到 FRD。 */
    char node_file_nset[CCX_NAME_MAX];          /* 稳态频响 *NODE FILE 节点过滤集合，空串表示全部。 */
    int el_file_s;                              /* 是否输出节点平均应力到 FRD。 */
    int el_file_section_forces;                 /* *EL FILE,SECTION FORCES 梁截面力输出请求。 */
    int el_file_e;                              /* 是否输出节点平均总应变到 FRD。 */
    int el_file_the;                            /* 是否输出节点平均热应变（同时隐式输出总/机械应变）到 FRD。 */
    int el_file_me;                             /* 是否输出节点平均机械应变到 FRD。 */
    int el_file_phs;                            /* 是否输出稳态频响节点应力幅值/相位到 FRD。 */
    int el_file_peeq;                           /* 是否输出节点平均等效塑性应变到 FRD（动力按零）。 */
    int el_file_sdv;                            /* 是否输出静力节点平均 20 分量状态变量到 FRD。 */
    int el_file_noe;                            /* *EL FILE 是否请求节点外推。 */
    char el_file_elset[CCX_NAME_MAX];           /* *EL FILE 单元过滤集合，空串表示全部。 */
    char el_file_nset[CCX_NAME_MAX];            /* 动力/模态动力 *EL FILE 节点过滤集合，空串表示全部。 */

    int el_print_s;                             /* 是否在 DAT 打印积分点应力。 */
    int el_print_e;                             /* 是否在 DAT 打印积分点总应变。 */
    int el_print_me;                            /* 是否在 DAT 打印积分点机械应变。 */
    int el_print_peeq;                          /* 是否在 DAT 打印等效塑性应变。 */
    int el_print_cent;                          /* 是否在 DAT 打印离心力 ω² 块。 */
    int el_print_coord;                         /* 是否在 DAT 打印积分点整体坐标。 */
    int el_print_ener;                          /* 是否在 DAT 打印积分点能量密度。 */
    int el_print_else;                          /* 是否打印总内能 ELSE 总量块。 */
    int el_print_elke;                          /* 是否打印总动能 ELKE 总量块。 */
    int el_print_evol;                          /* 是否打印总体积 EVOL 总量块。 */
    int el_print_totals;                        /* *EL PRINT 总计模式：0 无、1 YES、2 ONLY。 */
    double el_print_frequency;                  /* 单元打印频率。 */
    char el_print_elset[CCX_NAME_MAX];          /* 单元打印集合，空串表示全部。 */
    int el_print_global;                        /* 单元打印坐标系：0 未指定，1 YES，2 NO。 */

    int node_print_u;                           /* 是否在 DAT 打印节点位移。 */
    int node_print_rot;                         /* 是否在 DAT 打印节点转角。 */
    int node_print_nt;                          /* 是否在 DAT 打印节点温度（静力/动力）。 */
    int node_print_rf;                          /* 是否在 DAT 打印节点反力。 */
    int node_print_totals;                      /* 节点反力总计模式：0 无、1 YES、2 ONLY。 */
    int node_print_global;                      /* 节点打印是否输出整体坐标（缺省局部）。 */
    double node_print_frequency;                /* 节点打印频率。 */
    char node_print_nset[CCX_NAME_MAX];         /* 节点打印集合，空串表示全部。 */
    CcxNodePrintRequest *node_print_requests;   /* 静力/动力多个 *NODE PRINT 请求。 */
    ccx_int node_print_request_count;           /* 节点打印请求数量。 */
    size_t node_print_request_capacity;         /* 节点打印请求数组容量。 */
    CcxSteadyNodePrint *steady_node_prints;     /* 稳态频响多个 *NODE PRINT 块请求。 */
    ccx_int steady_node_print_count;            /* 稳态频响节点打印块数量。 */
    size_t steady_node_print_capacity;          /* 稳态频响节点打印块数组容量。 */
    CcxSteadyBoundaryOverride *steady_boundary_overrides; /* 稳态步内指定位移覆盖数组。 */
    ccx_int steady_boundary_override_count;     /* 稳态步内指定位移覆盖数量。 */
    size_t steady_boundary_override_capacity;   /* 稳态指定位移覆盖数组容量。 */
    CcxSteadyBaseMotion *steady_base_motions;   /* 稳态步内基础运动请求数组。 */
    ccx_int steady_base_motion_count;           /* 稳态步内基础运动请求数量。 */
    size_t steady_base_motion_capacity;         /* 稳态基础运动请求数组容量。 */

    CcxTemperatureEntry *temperatures;          /* 当前分析步的温度覆盖数组。 */
    ccx_int temperature_count;                  /* 温度记录数量。 */
    size_t temperature_capacity;                /* 温度数组容量。 */

    int has_frequency;                          /* 当前步是否读取 *FREQUENCY。 */
    int has_buckle;                             /* 当前步是否读取 *BUCKLE。 */
    int has_dynamic;                            /* 当前步是否读取 *DYNAMIC。 */
    int has_modal_dynamic;                      /* 当前步是否读取 *MODAL DYNAMIC。 */
    int has_steady_state;                       /* 当前步是否读取 *STEADY STATE DYNAMICS。 */
    double steady_state_frequency_lower;        /* 稳态频响频率下界（cycles/time）。 */
    double steady_state_frequency_upper;        /* 稳态频响频率上界（cycles/time）。 */
    ccx_int steady_state_frequency_points;      /* 每个频率区间的数据点数 n。 */
    double steady_state_bias;                   /* 频率点偏向固定端点的 bias。 */
    int steady_state_harmonic;                  /* 1 为 HARMONIC=YES（缺省），0 为 HARMONIC=NO。 */
    ccx_int steady_state_time_points;           /* HARMONIC=NO 每周期时间采样点数 nfour。 */
    double steady_state_tmin;                   /* HARMONIC=NO 周期时间下界。 */
    double steady_state_tmax;                   /* HARMONIC=NO 周期时间上界。 */
    int modal_damping_defined;                  /* 当前步是否读取 *MODAL DAMPING。 */
    int modal_damping_rayleigh;                 /* 1 表示 RAYLEIGH，0 表示直接模态阻尼。 */
    double modal_damping_alpha;                 /* *MODAL DAMPING,RAYLEIGH 的质量比例系数 α。 */
    double modal_damping_beta;                  /* *MODAL DAMPING,RAYLEIGH 的刚度比例系数 β。 */
    CcxModalDampingRange *modal_damping_ranges; /* 直接模态阻尼区间数组，由分析请求拥有。 */
    ccx_int modal_damping_range_count;          /* 直接模态阻尼区间数量。 */
    size_t modal_damping_range_capacity;        /* 直接模态阻尼区间数组容量。 */
    int frequency_storage;                      /* 当前或前一 *FREQUENCY 步是否带 STORAGE=YES。 */
    int previous_frequency_storage;             /* 第二分析步是否接在频率存储步之后。 */
    int frequency_perturbation;                 /* 当前 *FREQUENCY 步是否为 PERTURBATION。 */
    int previous_frequency_perturbation;        /* 前一存储频率步是否为 PERTURBATION。 */
    int has_initial_frequency;                  /* 三步序列第一步是否为频率步。 */
    int initial_frequency_perturbation;         /* 第一步频率步是否为 PERTURBATION。 */
    ccx_int initial_frequency_eigen_count;      /* 第一步频率步请求的模态数。 */
    double initial_frequency_lower;             /* 第一步频率步频率下界。 */
    double initial_frequency_upper;             /* 第一步频率步频率上界。 */
    CcxConstraint *initial_frequency_constraints; /* 第一步频率步的位移约束快照。 */
    ccx_int initial_frequency_constraint_count; /* 第一步频率约束快照数量。 */
    size_t initial_frequency_constraint_capacity; /* 第一步频率约束快照容量。 */
    int controls_line_search_defined;           /* 是否解析了 *CONTROLS,LINE SEARCH。 */
    double controls_line_search[5];             /* 线搜索控制参数 nls/smaxls/sminls/fls/etls。 */
    int controls_field_defined;                 /* 是否解析了 *CONTROLS,PARAMETERS=FIELD。 */
    double controls_field[8];                   /* FIELD 控制参数 ran/can/qa0/qau/rap/ea/cae/ral。 */
    int has_previous_modal_dynamic;             /* 是否存在已保存的前一模态动力步配置。 */
    CcxModalDynamicStep previous_modal_dynamic; /* 前一模态动力步配置快照。 */
    int modal_dynamic_direct;                   /* *MODAL DYNAMIC 是否接受 DIRECT 固定步长标记。 */
    double modal_dynamic_initial_increment;     /* *MODAL DYNAMIC 初始时间增量。 */
    double modal_dynamic_time_period;           /* *MODAL DYNAMIC 分析步总时间。 */
    double modal_dynamic_min_increment;         /* *MODAL DYNAMIC 可选最小时间增量。 */
    double modal_dynamic_max_increment;         /* *MODAL DYNAMIC 可选最大时间增量。 */
    double modal_dynamic_deltmx;                /* *MODAL DYNAMIC,DIRECT=NO 力增量上限，缺省 1e30。 */
    int modal_dynamic_steady;                   /* *MODAL DYNAMIC 是否使用 STEADY STATE 终止判据。 */
    double modal_dynamic_precision;             /* STEADY STATE 数据行相对位移精度。 */
    char node_print_timepoints[CCX_NAME_MAX];   /* *NODE PRINT,TIMEPOINTS 引用的时间点集名称。 */
    CcxTimePointSet *time_point_sets;           /* *TIME POINTS 定义的命名时间点集数组。 */
    ccx_int time_point_set_count;               /* 时间点集数量。 */
    size_t time_point_set_capacity;             /* 时间点集数组容量。 */
    int nlgeom;                                 /* 当前静力步是否启用几何非线性。 */
    int step_nlgeom_requested;                  /* 当前分析步是否显式请求 NLGEOM。 */
    int perturbation;                           /* 当前步是否为 *STEP,PERTURBATION 线性扰动分析步。 */
    double static_initial_increment;            /* *STATIC 初始增量比例。 */
    double static_time_period;                  /* *STATIC 分析步总时间。 */
    double static_min_increment;                /* *STATIC 允许的最小增量。 */
    double static_max_increment;                /* *STATIC 允许的最大增量。 */
    int static_direct;                          /* *STATIC,DIRECT 是否关闭自动增量。 */
    double amplitude_time_offset;               /* 多步 NLGEOM 振幅求值时的累计总时间偏移。 */
    int dynamic_explicit;                       /* 1 表示显式中心差分，0 表示隐式 HHT。 */
    int dynamic_direct;                         /* *DYNAMIC 是否使用 DIRECT 固定步长。 */
    double dynamic_alpha;                       /* 隐式 HHT-α 参数，默认 -0.05。 */
    double dynamic_initial_increment;           /* 初始时间增量。 */
    double dynamic_time_period;                 /* 分析步总时间。 */
    double dynamic_min_increment;               /* 允许的最小时间增量。 */
    double dynamic_max_increment;               /* 允许的最大时间增量。 */
    int rayleigh_damping_defined;               /* 是否读取了全局 Rayleigh *DAMPING。 */
    double rayleigh_alpha;                      /* Rayleigh 质量比例阻尼系数。 */
    double rayleigh_beta;                       /* Rayleigh 刚度比例阻尼系数。 */
    int structural_damping_defined;             /* 是否读取了全局 *DAMPING,STRUCTURAL。 */
    double structural_damping;                  /* 结构阻尼损耗因子 η。 */
    ccx_int step_max_increments;                /* *STEP,INC 的增量上限，0 表示默认。 */
    ccx_int eigen_count;                        /* 请求的模态或屈曲因子数量。 */
    double frequency_lower;                     /* 模态频率下界，单位 cycles/time。 */
    double frequency_upper;                     /* 模态频率上界，0 表示无上界。 */
    double buckle_tolerance;                    /* 屈曲特征值求解容差。 */

    int step_count;                             /* 已开始的 *STEP 数量。 */
    int preload_from_static;                    /* 第一分析步是否为静力步并已保存快照。 */
    int static_two_step;                        /* 当前输入是否为两步线性静力序列。 */
    int static_two_step_nlgeom;                 /* 当前输入是否为两步几何非线性静力序列。 */
    int static_coupled_steady_two_step;         /* 当前输入是否为静力+耦合稳态两步混合序列。 */
    int static_explicit_two_step;               /* 当前输入是否为 NLGEOM 静力+显式动力两步混合序列。 */
    int static_three_step_nlgeom;               /* 当前输入是否为三步几何非线性静力序列。 */
    int static_four_step_nlgeom;                /* 当前输入是否为四步几何非线性静力序列。 */
    int static_five_step_nlgeom;                /* 当前输入是否为五步几何非线性静力序列。 */
    int output_step_number;                     /* 静力输出步号，0 表示默认第 1 步。 */
    CcxInitialStrainIncrease *initial_strain_increases; /* 第二静力步初始塑性应变增量数组。 */
    ccx_int initial_strain_increase_count;      /* 初始塑性应变增量记录数量。 */
    size_t initial_strain_increase_capacity;    /* 初始塑性应变增量数组容量。 */
    CcxSolidSectionChange *solid_section_changes; /* 当前步实体截面材料修改请求数组。 */
    ccx_int solid_section_change_count;         /* 实体截面材料修改请求数量。 */
    size_t solid_section_change_capacity;       /* 实体截面材料修改请求容量。 */
    int has_preload;                            /* 第二分析步前是否保存了静力预载。 */
    int preload_nlgeom;                         /* 预载静力步是否启用 NLGEOM 几何非线性。 */
    double preload_static_initial_increment;    /* 预载静力步初始增量比例。 */
    double preload_static_time_period;          /* 预载静力步总时间。 */
    double preload_static_min_increment;        /* 预载静力步最小增量。 */
    double preload_static_max_increment;        /* 预载静力步最大增量。 */
    int preload_static_direct;                  /* 预载静力步是否固定增量。 */
    ccx_int preload_step_max_increments;        /* 预载静力步 *STEP,INC 增量上限。 */
    CcxLoad *preload_loads;                     /* 预载静力步的集中力。 */
    ccx_int preload_load_count;                 /* 预载集中力数量。 */
    size_t preload_load_capacity;               /* 预载集中力容量。 */
    CcxDistributedLoad *preload_dloads;         /* 预载静力步的分布载荷。 */
    ccx_int preload_dload_count;                /* 预载分布载荷数量。 */
    size_t preload_dload_capacity;              /* 预载分布载荷容量。 */
    CcxTemperatureEntry *preload_temperatures;  /* 预载静力步的温度覆盖。 */
    ccx_int preload_temperature_count;          /* 预载温度记录数量。 */
    size_t preload_temperature_capacity;        /* 预载温度容量。 */
    CcxMpcEquation *preload_equations;          /* 预载静力步打开第二分析步前的原始方程深拷贝。 */
    ccx_int preload_equation_count;             /* 预载方程快照数量。 */
    CcxConstraint *preload_constraints;         /* 预载静力步打开第二分析步前的原始位移约束深拷贝。 */
    ccx_int preload_constraint_count;           /* 预载位移约束快照数量。 */
    size_t preload_constraint_capacity;         /* 预载位移约束快照容量。 */
    CcxPreloadPrintSpec preload_print;          /* 预载静力步 DAT 打印请求快照。 */
    double second_static_initial_increment;     /* 第二几何非线性静力步初始增量比例。 */
    double second_static_time_period;           /* 第二几何非线性静力步总时间。 */
    double second_static_min_increment;         /* 第二几何非线性静力步最小增量。 */
    double second_static_max_increment;         /* 第二几何非线性静力步最大增量。 */
    int second_static_direct;                   /* 第二几何非线性静力步是否固定增量。 */
    ccx_int second_step_max_increments;         /* 第二分析步 *STEP,INC 增量上限。 */
    CcxLoad *second_loads;                      /* 第二分析步集中力快照。 */
    ccx_int second_load_count;                  /* 第二分析步集中力数量。 */
    size_t second_load_capacity;                /* 第二分析步集中力容量。 */
    CcxDistributedLoad *second_dloads;          /* 第二分析步分布载荷快照。 */
    ccx_int second_dload_count;                 /* 第二分析步分布载荷数量。 */
    size_t second_dload_capacity;               /* 第二分析步分布载荷容量。 */
    CcxTemperatureEntry *second_temperatures;   /* 第二分析步温度覆盖快照。 */
    ccx_int second_temperature_count;           /* 第二分析步温度记录数量。 */
    size_t second_temperature_capacity;         /* 第二分析步温度容量。 */
    CcxMpcEquation *second_equations;           /* 第二分析步方程深拷贝快照。 */
    ccx_int second_equation_count;              /* 第二分析步方程快照数量。 */
    CcxConstraint *second_constraints;          /* 第二分析步位移约束快照。 */
    ccx_int second_constraint_count;            /* 第二分析步位移约束快照数量。 */
    size_t second_constraint_capacity;          /* 第二分析步位移约束快照容量。 */
    CcxPreloadPrintSpec second_print;           /* 第二分析步 DAT 打印请求快照。 */
    CcxElementChange *second_element_changes;   /* 第二分析步元素模型变更快照。 */
    ccx_int second_element_change_count;        /* 第二分析步元素模型变更数量。 */
    CcxNlgeomStepSnapshot nlgeom_extra_steps[2]; /* 第 3、第 4 分析步快照（四/五步序列）。 */

    CcxInitialCondition *initial_displacements; /* 动力学初始位移记录。 */
    ccx_int initial_displacement_count;         /* 初始位移记录数量。 */
    size_t initial_displacement_capacity;       /* 初始位移记录容量。 */
    CcxInitialCondition *initial_velocities;    /* 动力学初始速度记录。 */
    ccx_int initial_velocity_count;             /* 初始速度记录数量。 */
    size_t initial_velocity_capacity;           /* 初始速度记录容量。 */

    int node_file_v;                            /* 是否输出节点速度到 FRD。 */
    int node_file_frequency;                    /* 节点文件输出间隔；模态每 n 阶、稳态每 n 个频率点，0 关闭。 */
    int node_file_explicit;                     /* 当前步是否显式出现 *NODE FILE（空块也重置请求）。 */
    int node_print_v;                           /* 是否在 DAT 打印节点速度。 */
    int el_file_ener;                           /* 是否输出单元应变能到 FRD。 */
    int el_file_frequency;                      /* 单元文件输出间隔；模态每 n 阶、稳态每 n 个频率点，0 关闭。 */
    int contact_file_cdisp;                     /* *CONTACT FILE 是否请求接触位移。 */
    int contact_file_cstress;                   /* *CONTACT FILE 是否请求接触应力。 */
    int contact_file_cels;                      /* *CONTACT FILE 是否请求接触弹簧能量。 */
    double contact_file_frequency;              /* *CONTACT FILE 输出频率，0 表示关闭。 */
    char contact_file_nset[CCX_NAME_MAX];       /* *CONTACT FILE 节点过滤集合，空串表示全部。 */
    int contact_print_cdis;                     /* *CONTACT PRINT 是否请求接触位移。 */
    int contact_print_cstr;                     /* *CONTACT PRINT 是否请求接触应力。 */
    int contact_print_cels;                     /* *CONTACT PRINT 是否请求接触弹簧能量。 */
    int contact_print_cnum;                     /* *CONTACT PRINT 是否请求接触单元数量。 */
    int contact_print_cf;                       /* *CONTACT PRINT 是否请求总接触力统计。 */
    int contact_print_cfn;                      /* *CONTACT PRINT 是否请求法向接触力统计。 */
    int contact_print_cfs;                      /* *CONTACT PRINT 是否请求切向接触力统计。 */
    int contact_print_totals;                   /* *CONTACT PRINT 总计模式：0 无、1 TOTALS=YES、2 TOTALS=ONLY。 */
    double contact_print_frequency;             /* *CONTACT PRINT 输出频率，0 表示关闭。 */
    int contact_print_legacy;                   /* 多步输出按旧程序切向基/符号/节点序打印。 */
    char contact_print_slave[CCX_NAME_MAX];     /* *CONTACT PRINT 从面过滤名，空串表示全部。 */
    char contact_print_master[CCX_NAME_MAX];    /* *CONTACT PRINT 主面过滤名，空串表示全部。 */
    char contact_print_nset[CCX_NAME_MAX];      /* *CONTACT PRINT 节点集过滤名，空串表示全部。 */
    CcxSectionPrintRequest *section_prints;     /* *SECTION PRINT 截面统计请求数组。 */
    ccx_int section_print_count;                /* 截面统计请求数量。 */
    size_t section_print_capacity;              /* 截面统计请求数组容量。 */
} CcxAnalysisSpec;

/*
 * 接触从节点的最终状态。
 * gap 为正表示分离、为负表示过盈；traction 为从节点处物理切向接触应力；
 * xi、eta 为从节点在主面单元面上的投影自然坐标。
 */
typedef struct CcxContactStatus {
    ccx_int pair_index;                /* 接触对索引。 */
    ccx_int slave_node_index;          /* 从节点数组索引；面面积分片记录为 -1。 */
    int surface_to_surface;            /* 1 表示面面接触积分片记录。 */
    ccx_int slave_element_index;       /* 面面接触从面单元数组索引。 */
    int slave_face;                    /* 面面接触从面面编号。 */
    int slave_face_node_count;         /* 面面接触从面节点数量。 */
    ccx_int slave_face_nodes[8];       /* 面面接触从面节点数组索引。 */
    double slave_face_weights[8];      /* 面面接触积分点从面形函数值。 */
    int active;                        /* 1 表示接触激活。 */
    int stick;                         /* 1 表示粘着或无摩擦，0 表示滑动。 */
    double gap;                        /* 当前法向间隙。 */
    double tangent1[3];                /* 主面投影点局部切向基第一向量。 */
    double tangent2[3];                /* 主面投影点局部切向基第二向量。 */
    double pressure;                   /* 法向接触压力。 */
    double normal[3];                   /* 主面朝外单位法向。 */
    double traction[3];                /* 从节点处物理切向接触应力向量。 */
    double local_traction[2];          /* 切向接触应力的局部切向基分量。 */
    double local_relative[2];          /* 相对接触位移的局部切向基分量。 */
    double relative_displacement[3];   /* 从节点相对主面插值位移。 */
    double slip;                       /* 累计滑移量。 */
    double slave_area;                 /* 从节点代表面积。 */
    double contact_energy;             /* 从节点接触弹簧能量（面积积分）。 */
    double xi;                         /* 主面投影自然坐标 xi。 */
    double eta;                        /* 主面投影自然坐标 eta。 */
    ccx_int master_face_index;         /* 主面内部单元面记录索引。 */
    int mortar;                         /* 1 表示 MORTAR 接触状态记录。 */
} CcxContactStatus;

/*
 * 静力求解结果。
 * element_ip_offset 长度为 element_count+1，用于定位每个单元的积分点结果；
 * 每个积分点的应力和应变均按 xx、yy、zz、xy、xz、yz 六个分量存储。
 */
typedef struct CcxStaticResult {
    double *displacements;              /* 全部节点平移位移，长度 3*node_count。 */
    double *rotations;                  /* 全部节点转角，长度 3*node_count。 */
    double *reactions;                  /* 全部节点力反力，长度 3*node_count。 */
    double *internal_forces;            /* 旧程序 RF 口径节点内力，长度 3*node_count，可为 NULL。 */
    double *reaction_moments;           /* 全部节点力矩反力，长度 3*node_count。 */
    double *element_stress;             /* 全部积分点应力，长度 6*总积分点数。 */
    double *element_strain;             /* 全部积分点总应变，长度 6*总积分点数。 */
    double *element_mechanical_strain;  /* 全部积分点机械应变，长度 6*总积分点数。 */
    double *element_local_stress;       /* 复合壳层材料局部应力，长度 6*总积分点数，可为 NULL。 */
    double *element_local_strain;       /* 复合壳层材料局部总应变，长度 6*总积分点数，可为 NULL。 */
    double *element_local_mechanical_strain; /* 复合壳层材料局部机械应变，长度 6*总积分点数。 */
    ccx_int *element_ip_layer;          /* 每积分点复合壳层索引，-1 表示非逐层点，可为 NULL。 */
    double *element_ip_z;               /* 每积分点局部厚度坐标 z，可为 NULL。 */
    double *element_energy_density;     /* 全部积分点内能密度，长度总积分点数。 */
    double *element_internal_energy;    /* 每个单元内能积分值，长度 element_count。 */
    double *element_volume;             /* 每个单元参考体积，长度 element_count。 */
    double *element_plastic_strain;     /* 全部积分点工程塑性应变，长度 6*总积分点数。 */
    double *element_equivalent_plastic_strain; /* 每个积分点等效塑性应变，长度总积分点数。 */
    double *element_axial_stress;       /* 桁架轴向应力，长度 element_count。 */
    double *element_axial_force;        /* 桁架轴向力，长度 element_count。 */
    double *nodal_stress;               /* 节点平均应力，长度 6*node_count。 */
    double *nodal_section_forces;       /* 梁截面力节点平均，长度 6*node_count，旧内部顺序 [F1,F2,Fax,Mt,M2,M1]，可为 NULL。 */
    double *nodal_strain;               /* 节点平均总应变，长度 6*node_count。 */
    double *nodal_mechanical_strain;    /* 节点平均机械应变，长度 6*node_count。 */
    double *nodal_energy_density;       /* 节点平均机械能量密度，长度 node_count。 */
    double *nodal_equivalent_plastic_strain; /* 节点平均等效塑性应变，长度 node_count。 */
    double *element_state_variables;    /* 全部积分点 20 分量状态变量，长度 20*总积分点数，可为 NULL。 */
    double *nodal_state_variables;      /* 节点平均 20 分量状态变量，长度 20*node_count，可为 NULL。 */
    CcxContactStatus *contact_statuses; /* 全部接触对从节点最终状态。 */
    ccx_int *element_ip_offset;         /* 每个单元在积分点数组中的起始偏移。 */
    int *element_ip_count;              /* 每个单元的积分点数量。 */
    ccx_int contact_status_count;       /* 接触状态记录数量。 */

    ccx_int free_dof_count;             /* 自由方程数量。 */
    double max_free_residual;           /* 自由自由度最大平衡残差绝对值。 */
    int is_nonlinear;                   /* 是否来自增量非线性静力分析。 */
    int is_material_nonlinear;          /* 模型是否含塑性、超弹性或蠕变材料。 */
    int is_contact_nonlinear;           /* 模型是否含接触对或绑定。 */
    ccx_int increment_count;            /* 几何非线性完成的载荷增量数。 */
    ccx_int iteration_count;            /* 几何非线性累计平衡迭代次数。 */
    double final_load_factor;           /* 最终分析步时间比例，完成整步为 1。 */

    int is_dynamic;                     /* 是否来自结构动力学分析。 */
    int is_explicit;                    /* 动力学是否使用显式中心差分。 */
    int is_modal_dynamic;               /* 是否来自模态叠加动力分析。 */
    int dynamic_step_number;            /* 动力结果所属分析步号，0 按 1 处理。 */
    int *dynamic_step_numbers;          /* 每个快照所属分析步号，长度快照数，可为 NULL。 */
    ccx_int history_count;              /* 非线性静力收敛增量历史记录数量。 */
    ccx_int *history_increments;        /* 每条增量历史的增量序号。 */
    double *history_times;              /* 每条增量历史的分析步时间。 */
    ccx_int *history_iterations;        /* 每条增量历史的迭代次数。 */
    double *history_residuals;          /* 每条增量历史的相对自由方程残差。 */
    ccx_int dynamic_increment_count;    /* 实际完成的时间增量数。 */
    ccx_int dynamic_output_count;       /* 保存的时间结果快照数量。 */
    ccx_int *dynamic_increments;        /* 每个快照对应的增量序号，长度快照数。 */
    double *dynamic_times;              /* 每个快照的分析步时间，长度快照数。 */
    double *dynamic_displacements;      /* 快照位移，每个快照 6*node_count 分量。 */
    double *dynamic_velocities;         /* 快照速度，每个快照 6*node_count 分量。 */
    double *dynamic_accelerations;      /* 快照加速度，每个快照 6*node_count 分量。 */
    double *dynamic_reactions;          /* 快照节点残差力，每个快照 6*node_count 分量。 */
    double *dynamic_energies;           /* 快照节点分配应变能，每个快照 node_count 分量。 */
    double *dynamic_total_internal_energy; /* 每个快照所选单元总内能，长度快照数。 */
    double *dynamic_total_kinetic_energy; /* 每个快照所选单元总动能，长度快照数。 */
    double *dynamic_total_volume;       /* 每个快照所选单元总体积，长度快照数。 */
    double *dynamic_element_internal_energy; /* 逐单元内能，长度单元数×快照数，按快照连续存放。 */
    double *dynamic_element_kinetic_energy; /* 逐单元动能，长度单元数×快照数，按快照连续存放。 */
    double *dynamic_element_volume;     /* 逐单元体积，长度单元数×快照数，按快照连续存放。 */
    double dynamic_critical_time_step;  /* 显式计算稳定临界时间步，0 表示无刚度限制。 */
    double dynamic_min_time_step;       /* 实际使用的最小时间增量。 */
    double dynamic_max_time_step;       /* 实际使用的最大时间增量。 */
    ccx_int nl_snapshot_count;          /* 几何非线性两步分析各收敛增量快照数量。 */
    struct CcxStaticResult *nl_snapshots; /* 每步内各收敛增量的完整结果快照数组。 */
    double *nl_snapshot_times;          /* 各快照的步内局部分析步时间，长度快照数。 */
} CcxStaticResult;

void ccx_analysis_spec_init(CcxAnalysisSpec *spec);
int ccx_static_energy_category_supported(CcxElementCategory category);
void ccx_analysis_spec_free(CcxAnalysisSpec *spec);
void ccx_analysis_spec_clear_contact_changes(CcxAnalysisSpec *spec);
void ccx_analysis_spec_clear_contact_type_changes(CcxAnalysisSpec *spec);
int ccx_analysis_spec_append_contact_type_change(
    CcxAnalysisSpec *spec, int step_number, int target_type,
    CcxError *error);
int ccx_analysis_spec_append_contact_change(CcxAnalysisSpec *spec,
                                            ccx_int pair_index, int disabled,
                                            CcxError *error);
void ccx_analysis_spec_clear_contact_behavior_changes(CcxAnalysisSpec *spec);
int ccx_analysis_spec_append_contact_behavior_change(
    CcxAnalysisSpec *spec, const CcxContactBehaviorChange *change,
    CcxError *error);
int ccx_analysis_build_step_interactions(
    const CcxModel *model, const CcxAnalysisSpec *spec, int step_number,
    CcxSurfaceInteraction **interactions, ccx_int *interaction_count,
    CcxError *error);
void ccx_analysis_free_step_interactions(
    CcxSurfaceInteraction *interactions, ccx_int interaction_count);
void ccx_analysis_spec_clear_element_changes(CcxAnalysisSpec *spec);
int ccx_analysis_spec_append_element_change(CcxAnalysisSpec *spec,
                                            ccx_int element_index,
                                            int action, CcxError *error);
int ccx_analysis_element_change_states(
    const CcxModel *model,
    const CcxElementChange *first_changes, ccx_int first_count,
    const CcxElementChange *second_changes, ccx_int second_count,
    unsigned char **states, CcxError *error);
int ccx_analysis_element_change_states_three(
    const CcxModel *model,
    const CcxElementChange *first_changes, ccx_int first_count,
    const CcxElementChange *second_changes, ccx_int second_count,
    const CcxElementChange *third_changes, ccx_int third_count,
    unsigned char **states, CcxError *error);
int ccx_analysis_element_change_states_multi(
    const CcxModel *model, const CcxElementChange *const *changes,
    const ccx_int *change_counts, int step_count, unsigned char **states,
    CcxError *error);
int ccx_analysis_create_step_model(const CcxModel *model,
                                   const unsigned char *state,
                                   CcxModel *step_model,
                                   CcxElement **elements,
                                   CcxNode **nodes, CcxError *error);
void ccx_analysis_destroy_step_model(CcxModel *step_model,
                                     CcxElement *elements, CcxNode *nodes);
int ccx_analysis_spec_add_temperature(CcxAnalysisSpec *spec, ccx_int node_index,
                                      double value, CcxError *error);
int ccx_analysis_spec_add_initial_displacement(CcxAnalysisSpec *spec,
                                               ccx_int node_index, int dof,
                                               double value, CcxError *error);
int ccx_analysis_spec_add_initial_velocity(CcxAnalysisSpec *spec,
                                           ccx_int node_index, int dof,
                                           double value, CcxError *error);
void ccx_static_result_init(CcxStaticResult *result);
void ccx_static_result_free(CcxStaticResult *result);

/*
 * 由给定整体位移计算线性静力单元应力/应变和节点平均结果。
 * model：模型；spec：分析请求（提供温度覆盖）；global_solution：长度
 * 6*node_count 的整体位移向量；result：调用前已初始化且为空的结果结构，调用后
 * 拥有单元和节点结果数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败释放已分配结果数组并返回相应错误码。
 */
int ccx_analysis_evaluate_linear_results(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const double *global_solution,
                                         CcxStaticResult *result,
                                         CcxError *error);

int ccx_analyze_static(const CcxModel *model, const CcxAnalysisSpec *spec,
                       CcxStaticResult *result, CcxError *error);

/*
 * 求解两步线性静力序列：第一静力步使用预载快照载荷/约束/方程与原始材料，
 * 第二静力步使用合并后的模型状态和按顺序应用的 *CHANGE SOLID SECTION 材料。
 * model：解析后的模型；spec：解析后的两步分析请求；first、second：输出
 * 两步静力结果，调用前已初始化；error：错误对象。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analyze_static_two_step(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxStaticResult *first,
                                CcxStaticResult *second,
                                CcxError *error);

/*
 * 求解两步几何非线性静力序列：仅支持线性弹性三维实体模型，第二分析步
 * 从第一分析步末位移状态继续，并在两个分析步之间独立使用载荷、边界与
 * 输出请求快照。first、second 分别输出两步结果，调用前已初始化。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int ccx_analyze_geometric_static_two_step(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          CcxStaticResult *first,
                                          CcxStaticResult *second,
                                          CcxError *error);
int ccx_analyze_geometric_static_three_step(const CcxModel *model,
                                            const CcxAnalysisSpec *spec,
                                            CcxStaticResult *first,
                                            CcxStaticResult *second,
                                            CcxStaticResult *third,
                                            CcxError *error);
int ccx_analyze_geometric_static_multi_step(const CcxModel *model,
                                            const CcxAnalysisSpec *spec,
                                            CcxStaticResult *const *results,
                                            int step_count,
                                            CcxError *error);

int ccx_analyze_geometric_static(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxStaticResult *result, CcxError *error);

int ccx_analyze_dynamic(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxStaticResult *result, CcxError *error);

int ccx_analysis_validate_model(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error);
int ccx_analysis_validate_initial_plastic_strain(const CcxModel *model,
                                                 const CcxAnalysisSpec *spec,
                                                 CcxError *error);
int ccx_analysis_validate_initial_stress(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         CcxError *error);
int ccx_analysis_validate_rigid_nlgeom(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxError *error);
int ccx_analysis_validate_mpc(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxError *error);
int ccx_analysis_validate_newton(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxError *error);
int ccx_analysis_build_active_mask(const CcxModel *model,
                                   unsigned char **active,
                                   CcxError *error);

/*
 * 模态或屈曲结果。
 * eigenvalues 保存模态分析的特征值（角频率平方）或屈曲因子；
 * mode_shapes 按模态连续存放全部节点的 6 个整体自由度；
 * mode_results 按模态保存用同一振型向量经线性静力单元结果逻辑求得的单元
 * 应力/应变和节点平均结果，仅在请求 S/E 输出时计算，否则为 NULL。
 */
typedef struct CcxEigenResult {
    int is_buckling;                    /* 1 表示屈曲，0 表示模态。 */
    ccx_int mode_count;                 /* 实际返回的模态或屈曲因子数量。 */
    ccx_int free_dof_count;             /* 参与特征值求解的自由方程数。 */
    double *eigenvalues;                /* 特征值或屈曲因子。 */
    double *omegas;                     /* 模态角频率 rad/time。 */
    double *frequencies;                /* 模态频率 cycles/time。 */
    double *mode_shapes;                /* mode_count*6*node_count 整体振型。 */
    CcxStaticResult *mode_results;      /* 每个模态的线性弹性单元结果，可为 NULL。 */
    CcxStaticResult preload_result;     /* 静力预载步结果，仅 has_preload_result 为 1 时有效。 */
    int has_preload_result;             /* 是否存在预载步静力结果。 */
    int step_number;                    /* 输出分析步号，0 表示按是否有预载取默认。 */
    struct CcxEigenResult *prior_frequency; /* 三步序列第一步频率结果，可为 NULL。 */
    int has_prior_frequency;            /* 是否存在第一步频率结果。 */
    double *participation_factors;      /* mode_count*6 各阶模态六分量参与系数。 */
    double *effective_modal_mass;       /* mode_count*6 各阶模态六分量有效模态质量。 */
    double *effective_modal_mass_total; /* 六个分量已输出有效模态质量之和。 */
    double *total_effective_mass;       /* 六个分量系统总有效质量。 */
} CcxEigenResult;

/*
 * 稳态谐响应结果（*STEADY STATE DYNAMICS）。
 * frequencies 与 omegas 长度均为 frequency_count；modal_factor_real/imag
 * 按频率点连续存放，每个频率点 mode_count 个复模态坐标；
 * displacements_real/imag 和 reactions_real/imag 按频率点连续存放，
 * 每个频率点包含全部节点的 6 个整体自由度（平移在前、转动在后）。
 */
typedef struct CcxSteadyStateResult {
    ccx_int frequency_count;            /* 输出频率点数量。 */
    ccx_int mode_count;                 /* 参与叠加的存储模态数量。 */
    ccx_int node_count;                 /* 节点数量。 */
    int is_nonharmonic;                 /* 1 表示 HARMONIC=NO 时间周期响应块。 */
    double *frequencies;                /* 频率点，单位 cycles/time。 */
    double *omegas;                     /* 频率点，单位 rad/time。 */
    double *modal_factor_real;          /* 各频率点各模态实部模态坐标。 */
    double *modal_factor_imag;          /* 各频率点各模态虚部模态坐标。 */
    double *displacements_real;         /* 各频率点节点复位移实部（每节点 6 分量）。 */
    double *displacements_imag;         /* 各频率点节点复位移虚部（每节点 6 分量）。 */
    double *reactions_real;             /* 各频率点节点复反力实部（每节点 6 分量）。 */
    double *reactions_imag;             /* 各频率点节点复反力虚部（每节点 6 分量）。 */
} CcxSteadyStateResult;

/*
 * 热传导结果。
 * temperatures 为长度 node_count 的节点温度（瞬态为最后增量）；heat_generation
 * 为长度 node_count 的节点热生成（导热内节点热流 K*T），用于 RFL 输出；
 * element_fluxes 按积分点连续保存热流三分量 qx、qy、qz；
 * element_ip_offset 长度为 element_count+1，element_ip_count 长度为
 * element_count，用于定位每个单元的积分点结果。瞬态结果另以 transient=1
 * 标志和 increment_* 历史数组保存全部增量的时间、温度、热生成和积分点热流，
 * 历史数组按增量优先连续排列。
 */
typedef struct CcxHeatResult {
    double *temperatures;               /* 全部节点温度。 */
    double *heat_generation;            /* 全部节点热生成值。 */
    double *element_fluxes;             /* 全部积分点热流三分量。 */
    ccx_int *element_ip_offset;         /* 每个单元的积分点起始偏移。 */
    int *element_ip_count;              /* 每个单元的积分点数量。 */
    ccx_int node_count;                 /* 节点数量。 */
    ccx_int element_count;              /* 单元数量。 */
    ccx_int free_dof_count;             /* 自由温度方程数量。 */
    double max_free_residual;           /* 自由温度方程最大平衡残差。 */
    double time;                        /* 结果对应分析步时间。 */
    int transient;                      /* 1 表示瞬态多增量结果。 */
    ccx_int increment_count;            /* 历史增量数量。 */
    double *increment_times;            /* 各增量步时间，长度 increment_count。 */
    double *increment_temperatures;     /* 各增量节点温度，增量优先。 */
    double *increment_heat_generation;  /* 各增量节点热生成，增量优先。 */
    double *increment_element_fluxes;   /* 各增量积分点热流三分量，增量优先。 */
} CcxHeatResult;

/*
 * 耦合瞬态温度-位移结果。
 * 历史数组按增量优先连续存放：increment_temperatures 每增量 node_count 个
 * 节点温度，increment_displacements 每增量 3*node_count 个节点平移位移；
 * contact_offsets 长度 increment_count+1，contact_history 保存每增量全部
 * 从节点接触状态记录（记录数量与最终 contact_statuses 相同）。
 */
typedef struct CcxCoupledResult {
    ccx_int node_count;                 /* 节点数量。 */
    ccx_int element_count;              /* 单元数量。 */
    ccx_int free_dof_count;             /* 自由方程数量。 */
    ccx_int increment_count;            /* 完成的时间增量数量。 */
    double *increment_times;            /* 各增量结束时间，长度 increment_count。 */
    ccx_int *increment_iterations;      /* 各增量迭代次数，长度 increment_count。 */
    double *increment_residuals;        /* 各增量力相对残差，长度 increment_count。 */
    double *increment_flux_residuals;   /* 各增量热流相对残差，长度 increment_count。 */
    double *increment_temperatures;     /* 各增量节点温度，增量优先。 */
    double *increment_displacements;    /* 各增量节点位移，增量优先。 */
    double *increment_velocities;       /* 各增量节点速度，增量优先，可为 NULL。 */
    double *temperatures;               /* 最终节点温度，长度 node_count。 */
    double *displacements;              /* 最终节点位移，长度 3*node_count。 */
    double *velocities;                 /* 最终节点速度，长度 3*node_count。 */
    ccx_int contact_record_count;       /* 每增量接触状态记录数量。 */
    ccx_int *contact_offsets;           /* 历史接触状态偏移，长度 increment_count+1。 */
    CcxContactStatus *contact_history;  /* 各增量全部接触状态，增量优先。 */
    CcxContactStatus *contact_statuses; /* 最终全部接触状态，长度 contact_record_count。 */
    double max_free_residual;           /* 最终增量最大平衡残差。 */
} CcxCoupledResult;

/*
 * 稳态耦合温度-位移结果。
 * increment_results 每个增量保存完整静力结果（位移、应力、热应变等），
 * increment_temperatures 按增量优先保存各节点稳态温度；若输入为静态+
 * 耦合稳态两步混合序列，has_first_step 为 1 且 first_step 保存第一静力步
 * 结果。时间均为本分析步内时间。
 */
typedef struct CcxCoupledSteadyResult {
    ccx_int node_count;                 /* 节点数量。 */
    ccx_int element_count;              /* 单元数量。 */
    ccx_int increment_count;            /* 稳态耦合增量数量。 */
    double *increment_times;            /* 各增量结束的步内时间。 */
    double *increment_temperatures;     /* 各增量节点温度，增量优先。 */
    CcxStaticResult *increment_results; /* 各增量定常热弹性结果。 */
    double max_free_residual;           /* 末增量机械相对残差。 */
    int has_first_step;                 /* 1 表示包含第一线性静力步结果。 */
    CcxStaticResult first_step;         /* 第一线性静力步结果。 */
} CcxCoupledSteadyResult;

void ccx_eigen_result_init(CcxEigenResult *result);
void ccx_eigen_result_free(CcxEigenResult *result);

int ccx_analyze_eigen(const CcxModel *model, const CcxAnalysisSpec *spec,
                      CcxEigenResult *result, CcxError *error);

int ccx_analyze_modal_dynamic(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxStaticResult *result,
                              CcxEigenResult *modes, CcxError *error);

int ccx_analysis_spec_add_modal_damping_range(CcxAnalysisSpec *spec,
                                              ccx_int low_mode,
                                              ccx_int high_mode, double zeta,
                                              CcxError *error);
void ccx_analysis_modal_step_snapshot(CcxModalDynamicStep *step,
                                      const CcxAnalysisSpec *spec);
void ccx_analysis_modal_step_apply(CcxAnalysisSpec *target,
                                   const CcxModalDynamicStep *step);
int ccx_analysis_spec_add_steady_node_print(CcxAnalysisSpec *spec,
                                            const char *nset,
                                            CcxError *error);
int ccx_analysis_spec_add_node_print_request(CcxAnalysisSpec *spec,
                                             CcxError *error);
int ccx_analysis_spec_add_time_point_set(CcxAnalysisSpec *spec,
                                         const char *name, ccx_int *index,
                                         CcxError *error);
int ccx_analysis_spec_add_time_point(CcxAnalysisSpec *spec, ccx_int set_index,
                                     double value, CcxError *error);
ccx_int ccx_analysis_spec_find_time_point_set(const CcxAnalysisSpec *spec,
                                              const char *name);
int ccx_analysis_spec_add_steady_boundary_override(
    CcxAnalysisSpec *spec, ccx_int node_index, int dof, double value,
    CcxError *error);
int ccx_analysis_spec_add_steady_boundary_override_amplitude(
    CcxAnalysisSpec *spec, ccx_int node_index, int dof, double value,
    ccx_int amplitude_index, CcxError *error);
void ccx_analysis_spec_clear_steady_boundaries(CcxAnalysisSpec *spec);
int ccx_analysis_spec_add_steady_base_motion(CcxAnalysisSpec *spec, int dof,
                                             ccx_int amplitude_index,
                                             int acceleration,
                                             CcxError *error);
void ccx_analysis_spec_clear_steady_base_motions(CcxAnalysisSpec *spec);
int ccx_analysis_spec_add_section_print(CcxAnalysisSpec *spec,
                                        const char *name,
                                        const char *surface,
                                        ccx_int surface_index, int sof, int som,
                                        CcxError *error);
void ccx_analysis_spec_clear_section_prints(CcxAnalysisSpec *spec);
int ccx_analysis_spec_add_solid_section_change(CcxAnalysisSpec *spec,
                                              const char *elset,
                                              const char *material,
                                              CcxError *error);
int ccx_analysis_spec_add_initial_strain_increase(
    CcxAnalysisSpec *spec, ccx_int element_index, int integration_point,
    const double values[6], CcxError *error);
void ccx_steady_state_result_init(CcxSteadyStateResult *result);
void ccx_steady_state_result_free(CcxSteadyStateResult *result);

void ccx_heat_result_init(CcxHeatResult *result);
void ccx_heat_result_free(CcxHeatResult *result);
int ccx_analyze_heat(const CcxModel *model, const CcxAnalysisSpec *spec,
                     CcxHeatResult *result, CcxError *error);
void ccx_coupled_result_init(CcxCoupledResult *result);
void ccx_coupled_result_free(CcxCoupledResult *result);
void ccx_coupled_steady_result_init(CcxCoupledSteadyResult *result);
void ccx_coupled_steady_result_free(CcxCoupledSteadyResult *result);
int ccx_analysis_validate_coupled(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  CcxError *error);
int ccx_analyze_coupled(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxCoupledResult *result, CcxError *error);
int ccx_analyze_coupled_steady(const CcxModel *model,
                              const CcxAnalysisSpec *spec,
                              CcxCoupledSteadyResult *result,
                              CcxError *error);
int ccx_analysis_validate_heat(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               CcxError *error);
int ccx_analysis_spec_set_thermal_boundary(CcxAnalysisSpec *spec,
                                           ccx_int node_index, double value,
                                           CcxError *error);
void ccx_analysis_spec_clear_thermal_boundaries(CcxAnalysisSpec *spec);
int ccx_analysis_spec_add_thermal_dflux(CcxAnalysisSpec *spec,
                                        ccx_int element_index, int face,
                                        double value, CcxError *error);
int ccx_analysis_spec_add_thermal_cflux(CcxAnalysisSpec *spec,
                                        ccx_int node_index, double value,
                                        CcxError *error);
int ccx_analysis_spec_add_thermal_film(CcxAnalysisSpec *spec,
                                       ccx_int element_index, int face,
                                       double sink_temperature,
                                       double coefficient, CcxError *error);
int ccx_analysis_spec_add_thermal_film_forced(CcxAnalysisSpec *spec,
                                              ccx_int element_index, int face,
                                              ccx_int ambient_node_index,
                                              double coefficient,
                                              CcxError *error);
int ccx_analysis_spec_add_thermal_radiate(CcxAnalysisSpec *spec,
                                          ccx_int element_index, int face,
                                          double sink_temperature,
                                          double emissivity, CcxError *error);
void ccx_analysis_spec_clear_thermal(CcxAnalysisSpec *spec);

int ccx_analyze_steady_state(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             CcxSteadyStateResult *result,
                             CcxEigenResult *modes, CcxError *error);

#endif
