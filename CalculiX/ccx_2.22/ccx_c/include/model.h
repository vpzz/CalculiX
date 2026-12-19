#ifndef CCX_C_MODEL_H
#define CCX_C_MODEL_H

#include "ccx_types.h"
#include "element_types.h"

/* 离心载荷旋转轴向量长度下限和方向平行判定容差。 */
#define CCX_CENTRIF_AXIS_NORM_TOL 1.0e-14
#define CCX_CENTRIF_AXIS_PARALLEL_TOL 1.0e-12
/* 二维/轴对称实体材料方向与整体轴、圆柱轴平行判定的容差。 */
#define CCX_SOLID_ORIENTATION_TOL 1.0e-10
/* 节点局部坐标变换轴/方向向量最小长度容差。 */
#define CCX_TRANSFORM_AXIS_TOL 1.0e-12
/* 圆柱局部坐标轴上节点回退基判定的轴向分量容差。 */
#define CCX_TRANSFORM_AXIS_COMPONENT_TOL 1.0e-10

/*
 * 节点局部坐标变换定义（*TRANSFORM）。
 * system 为 1 表示矩形局部坐标系，2 表示圆柱局部坐标系；
 * raw 保存输入的两个方向向量或圆柱轴线上两点（x1,y1,z1,x2,y2,z2）。
 */
typedef struct CcxTransform {
    int system;                       /* 坐标系类型：1 矩形，2 圆柱。 */
    double raw[6];                    /* 输入的两点或两个方向向量。 */
} CcxTransform;

/*
 * 有限元节点。
 * id 为用户节点号；xyz 为整体坐标；initial_temperature 为初始温度；
 * transform_index 为该节点引用的 *TRANSFORM 定义索引，-1 表示未变换。
 */
typedef struct CcxNode {
    ccx_int id;                       /* 用户输入的非零节点号。 */
    double xyz[3];                    /* 整体坐标 x、y、z。 */
    double initial_temperature;       /* 初始温度，未定义时为 0。 */
    int initial_temperature_defined;  /* 是否显式设置了初始温度。 */
    double nodal_thickness;           /* *NODAL THICKNESS 给出的节点壳厚度。 */
    int nodal_thickness_defined;      /* 是否显式定义了节点壳厚度。 */
    int internal;                     /* 1 表示 C3D8I 自动生成的内部不协调模式节点。 */
    ccx_int transform_index;          /* 节点局部坐标变换索引，未变换为 -1。 */
} CcxNode;

/*
 * 非线性弹簧曲线数据点。
 * force 为弹簧力，displacement 为对应相对位移或伸长；
 * 输入数据行的列顺序为“力,位移”，曲线按位移严格递增保存。
 */
typedef struct CcxSpringCurvePoint {
    double force;                     /* 弹簧力。 */
    double displacement;              /* 相对位移或伸长。 */
} CcxSpringCurvePoint;

/*
 * 非线性弹簧温度相关曲线的单个温度组。
 * temperature 为该组温度；points 为该温度下按位移严格递增的力-位移数据点；
 * count 为点数，capacity 为点数组容量，points 由曲线拥有。
 */
typedef struct CcxSpringCurveGroup {
    double temperature;               /* 该组温度。 */
    CcxSpringCurvePoint *points;      /* 该温度下的力-位移数据点数组。 */
    size_t count;                     /* 该组数据点数量。 */
    size_t capacity;                  /* 该组点数组容量。 */
} CcxSpringCurveGroup;

/*
 * 非线性弹簧力-位移曲线。
 * 常值曲线使用 points/count/capacity，temperature_dependent 为 0；
 * 温度相关曲线使用 groups/group_count/group_capacity，temperature_dependent
 * 为 1，groups 由曲线拥有，每个温度组包含自己的点数组。
 * 区间内按位移分段线性插值，区间外保持端点力且切线为零；温度相关曲线先在
 * 各温度组内按位移求值和切线，再按温度在相邻温度组间线性插值。
 */
typedef struct CcxSpringCurve {
    CcxSpringCurvePoint *points;      /* 按位移严格递增的数据点数组。 */
    size_t count;                     /* 数据点数量。 */
    size_t capacity;                  /* 数据点数组容量。 */
    int temperature_dependent;        /* 1 表示温度相关曲线，使用 groups。 */
    CcxSpringCurveGroup *groups;      /* 温度组数组，模型拥有。 */
    size_t group_count;               /* 温度组数量。 */
    size_t group_capacity;            /* 温度组数组容量。 */
} CcxSpringCurve;

/*
 * 频率相关阻尼器表数据点。
 * coefficient 为阻尼系数；frequency 为频率（cycles/time）。
 * 输入数据行的列顺序为“系数,频率”，表按频率严格递增保存。
 */
typedef struct CcxDashpotPoint {
    double coefficient;               /* 该频率下的阻尼系数。 */
    double frequency;                 /* 频率（cycles/time）。 */
} CcxDashpotPoint;

/*
 * 频率相关阻尼器表。
 * points 为按频率严格递增的数据点数组，由模型拥有；count 为点数，
 * capacity 为数组容量。区间内按频率分段线性插值，区间外取端点常值。
 */
typedef struct CcxDashpotTable {
    CcxDashpotPoint *points;          /* 频率与阻尼系数数据点数组。 */
    size_t count;                     /* 数据点数量。 */
    size_t capacity;                  /* 数据点数组容量。 */
} CcxDashpotTable;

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
    int spring_nonlinear;                         /* 1 表示使用 *SPRING,NONLINEAR 曲线。 */
    ccx_int spring_curve_index;                   /* 非线性弹簧曲线索引，线性为 -1。 */
    int dashpot_defined;                          /* 是否已由 *DASHPOT 定义系数。 */
    double dashpot_coefficient;                   /* 阻尼系数，静态分析不产生刚度。 */
    ccx_int dashpot_table_index;                  /* 频率相关阻尼器表索引，常值为 -1。 */
    int dashpot_dof1;                             /* DASHPOT1/2 第一节点或方向自由度。 */
    int dashpot_dof2;                             /* DASHPOT2 第二节点自由度。 */
    int mass_defined;                             /* 是否已由 *MASS 定义点质量。 */
    double mass_value;                            /* 点质量值（已按全模型约定保存）。 */
    int gap_defined;                              /* 是否已由 *GAP 定义间隙参数。 */
    double gap_clearance;                         /* 初始间隙 clearance（可正可负）。 */
    double gap_normal[3];                         /* 固定法向向量 nx、ny、nz（按输入使用）。 */
    double gap_stiffness;                         /* 间隙弹簧常数 k。 */
    double gap_infinity_force;                    /* 大间隙/张拉极限力 F_inf。 */
    int removed;                                  /* 1 表示预紧梁单元已从活动模型移除。 */
} CcxElement;

/*
 * 塑性硬化曲线数据点。
 * yield_stress 为 von Mises 屈服应力；plastic_strain 为对应的等效塑性应变；
 * temperature 为数据点所属温度，常值曲线固定为 0。
 */
typedef struct CcxPlasticPoint {
    double yield_stress;              /* 屈服应力。 */
    double plastic_strain;            /* 等效塑性应变。 */
    double temperature;               /* 数据点温度；常值曲线为 0。 */
} CcxPlasticPoint;

/*
 * 温度相关 Norton 蠕变数据点。
 * a、n、m 为 Norton 参数 A、应力指数 n 和时间硬化指数 m；
 * temperature 为该组参数对应的温度。
 */
typedef struct CcxCreepPoint {
    double a;                         /* Norton 系数 A。 */
    double n;                         /* Norton 应力指数 n。 */
    double m;                         /* Norton 时间硬化指数 m。 */
    double temperature;               /* 数据点温度。 */
} CcxCreepPoint;

/*
 * J2 塑性硬化类型编号。
 * ISOTROPIC 只使用 *PLASTIC 屈服曲线作各向同性硬化；
 * KINEMATIC 把 *PLASTIC 曲线作为随动硬化曲线并保持初始屈服半径；
 * COMBINED 把 *PLASTIC 曲线作为随动硬化曲线、*CYCLIC HARDENING 作为
 * 各向同性屈服半径曲线。
 */
typedef enum CcxPlasticHardening {
    CCX_PLASTIC_HARDENING_ISOTROPIC = 0,
    CCX_PLASTIC_HARDENING_KINEMATIC = 1,
    CCX_PLASTIC_HARDENING_COMBINED = 2,
    CCX_PLASTIC_HARDENING_JOHNSON_COOK = 3
} CcxPlasticHardening;

/*
 * 温度相关线弹性数据点。
 * temperature 为温度；young 为该温度下的弹性模量；poisson 为泊松比。
 */
typedef struct CcxElasticPoint {
    double temperature;               /* 数据点温度。 */
    double young;                     /* 弹性模量 E。 */
    double poisson;                   /* 泊松比。 */
} CcxElasticPoint;

/*
 * 温度相关各向异性/正交各向异性/工程常数线弹性数据点。
 * temperature 为温度；matrix 为该温度下局部材料坐标系的 6x6 刚度矩阵
 * （行主序，Voigt 顺序 xx、yy、zz、xy、xz、yz）。
 */
typedef struct CcxElasticMatrixPoint {
    double temperature;               /* 数据点温度。 */
    double matrix[36];                /* 6x6 局部坐标系刚度矩阵。 */
} CcxElasticMatrixPoint;

/*
 * 温度相关热膨胀系数数据点。
 * temperature 为温度；expansion 为该温度下的热膨胀系数。
 */
typedef struct CcxExpansionPoint {
    double temperature;               /* 数据点温度。 */
    double expansion;                 /* 热膨胀系数（第一分量，兼容旧接口）。 */
    double coefficients[6];           /* 六分量热膨胀系数，工程剪应变约定。 */
} CcxExpansionPoint;

/*
 * 温度相关质量密度数据点。
 * temperature 为数据点温度；density 为该温度下的质量密度。
 */
typedef struct CcxDensityPoint {
    double temperature;               /* 数据点温度。 */
    double density;                   /* 质量密度。 */
} CcxDensityPoint;

/*
 * 热膨胀类型。
 * ISOTROPIC 表示各向同性单系数膨胀；ORTHOTROPIC 表示三个正应变方向
 * 独立膨胀；ANISOTROPIC 表示六个 Voigt 分量的各向异性膨胀（后三个为
 * 工程剪应变热膨胀系数）。
 */
typedef enum CcxExpansionType {
    CCX_EXPANSION_ISOTROPIC = 0,      /* 各向同性热膨胀。 */
    CCX_EXPANSION_ORTHOTROPIC = 1,    /* 正交各向异性热膨胀。 */
    CCX_EXPANSION_ANISOTROPIC = 2     /* 一般各向异性热膨胀。 */
} CcxExpansionType;

/*
 * 线弹性材料类型。
 * ISO 为各向同性，ANISOTROPIC 为一般各向异性（21 个独立常数），
 * ORTHOTROPIC 为正交各向异性（9 个刚度常数，无正应力-剪应力耦合），
 * ENGINEERING 为工程常数各向异性（9 个工程常数，由柔度矩阵求逆得到
 * 与 ORTHOTROPIC 相同布局的刚度矩阵）。
 */
typedef enum CcxElasticType {
    CCX_ELASTIC_ISOTROPIC = 0,        /* 各向同性线弹性。 */
    CCX_ELASTIC_ANISOTROPIC = 1,      /* 一般各向异性线弹性。 */
    CCX_ELASTIC_ORTHOTROPIC = 2,      /* 正交各向异性线弹性。 */
    CCX_ELASTIC_ENGINEERING = 3       /* 工程常数各向异性线弹性。 */
} CcxElasticType;

/*
 * 材料参数。
 * 保存各向同性线弹性、密度、常热膨胀系数、J2 塑性硬化曲线、
 * *CYCLIC HARDENING 各向同性曲线、Norton 蠕变参数和可压缩超弹性参数。
 */
typedef struct CcxMaterial {
    ccx_int id;                       /* 材料内部顺序号，从 1 开始。 */
    char name[CCX_NAME_MAX];          /* 材料名称，比较时不区分大小写。 */
    double young;                     /* 弹性模量 E。 */
    double poisson;                   /* 泊松比。 */
    CcxElasticPoint *elastic_points;  /* 温度相关弹性数据点数组，由模型拥有。 */
    ccx_int elastic_point_count;      /* 温度相关弹性数据点数量。 */
    size_t elastic_point_capacity;    /* 温度相关弹性数据点数组容量。 */
    int elastic_temperature_dependent; /* 1 表示 *ELASTIC 含温度数据。 */
    CcxElasticType elastic_type;      /* 线弹性类型：各向同性、各向异性、正交各向异性或工程常数。 */
    double elastic_matrix[36];        /* 各向异性/正交各向异性/工程常数 6x6 Voigt 刚度矩阵，行主序。 */
    CcxElasticMatrixPoint *elastic_matrix_points; /* 温度相关各向异性/正交各向异性/工程常数数据点。 */
    ccx_int elastic_matrix_point_count; /* 温度相关矩阵数据点数量。 */
    size_t elastic_matrix_point_capacity; /* 温度相关矩阵数据点数组容量。 */
    double density;                   /* 质量密度，用于 GRAV 体力。 */
    CcxDensityPoint *density_points;  /* 温度相关密度数据点数组，由模型拥有。 */
    ccx_int density_point_count;      /* 温度相关密度数据点数量。 */
    size_t density_point_capacity;    /* 温度相关密度数据点数组容量。 */
    int density_temperature_dependent; /* 1 表示 *DENSITY 含温度列。 */
    double expansion;                 /* 常热膨胀系数。 */
    double expansion_zero;            /* *EXPANSION 的 ZERO 参考温度。 */
    int expansion_type;               /* 热膨胀类型，零值表示各向同性。 */
    double expansion_vector[6];       /* 常值六分量热膨胀系数，工程剪应变约定。 */
    CcxExpansionPoint *expansion_points; /* 温度相关膨胀数据点数组，由模型拥有。 */
    ccx_int expansion_point_count;    /* 温度相关膨胀数据点数量。 */
    size_t expansion_point_capacity;  /* 温度相关膨胀数据点数组容量。 */
    int expansion_temperature_dependent; /* 1 表示 *EXPANSION 含温度数据。 */
    int elastic_defined;              /* 是否已定义 *ELASTIC。 */
    int conductivity_defined;         /* 是否已定义 *CONDUCTIVITY。 */
    double conductivity;              /* 各向同性常值导热系数。 */
    int specific_heat_defined;        /* 是否已定义 *SPECIFIC HEAT。 */
    double specific_heat;             /* 常值比热容，稳态分析仅解析保存。 */
    int density_defined;              /* 是否已定义 *DENSITY。 */
    int expansion_defined;            /* 是否已定义 *EXPANSION。 */
    int plastic_defined;              /* 是否已定义 *PLASTIC。 */
    CcxPlasticPoint *plastic_points;  /* 屈服应力-等效塑性应变表，由模型拥有。 */
    ccx_int plastic_point_count;      /* 硬化曲线数据点数量。 */
    size_t plastic_point_capacity;    /* 硬化曲线数组容量。 */
    int plastic_hardening;            /* 塑性硬化类型：0 各向同性，1 随动，2 混合，3 Johnson-Cook。 */
    int plastic_temperature_dependent; /* 1 表示 *PLASTIC 含温度列。 */
    int johnson_cook_defined;         /* 1 表示已定义 Johnson-Cook 参数。 */
    double johnson_cook_a;            /* Johnson-Cook 参数 A。 */
    double johnson_cook_b;            /* Johnson-Cook 参数 B。 */
    double johnson_cook_n;            /* Johnson-Cook 硬化指数 n。 */
    double johnson_cook_m;            /* Johnson-Cook 温度软化指数 m。 */
    int johnson_cook_thermal_defined; /* 1 表示给出 Tmelt（5/6 字段数据行）。 */
    double johnson_cook_tmelt;        /* 熔化温度 Tmelt。 */
    double johnson_cook_ttransition;  /* 转变温度 Ttransition，5 字段时缺省 0。 */
    int johnson_cook_rate_defined;    /* 1 表示已定义 *RATE DEPENDENT。 */
    double johnson_cook_c;            /* 应变率系数 C。 */
    double johnson_cook_epsdot0;      /* 参考应变率 epsdot0。 */
    CcxPlasticPoint *cyclic_points;   /* *CYCLIC HARDENING 各向同性曲线，由模型拥有。 */
    ccx_int cyclic_point_count;       /* 各向同性硬化曲线数据点数量。 */
    size_t cyclic_point_capacity;     /* 各向同性硬化曲线数组容量。 */
    int cyclic_temperature_dependent; /* 1 表示 *CYCLIC HARDENING 含温度列。 */
    int creep_defined;                /* 是否已定义 *CREEP。 */
    double creep_a;                   /* Norton 蠕变系数 A。 */
    double creep_n;                   /* Norton 应力指数 n。 */
    double creep_m;                   /* Norton 时间硬化指数 m。 */
    CcxCreepPoint *creep_points;      /* 温度相关 Norton 蠕变数据点，由模型拥有。 */
    ccx_int creep_point_count;        /* 蠕变数据点数量。 */
    size_t creep_point_capacity;      /* 蠕变数据点数组容量。 */
    int creep_temperature_dependent;  /* 1 表示 *CREEP 含温度列。 */
    int temperature_resolved;         /* 1 表示本材料副本已按温度解析常值字段。 */
    double resolved_temperature;      /* 解析副本对应的查询温度。 */
    int hyperelastic_defined;         /* 是否已定义 *HYPERELASTIC 或 *HYPERFOAM。 */
    int hyperelastic_model;           /* 超弹性模型：1 Neo-Hooke，2 Mooney-Rivlin，3 Yeoh，4 Arruda-Boyce，5 Ogden，6 多项式，7 减缩多项式，8 泡沫超弹性。 */
    double hyperelastic_c10;          /* C10 参数。 */
    double hyperelastic_c01;          /* Mooney-Rivlin 的 C01 参数。 */
    double hyperelastic_c20;          /* Yeoh 的 C20 参数。 */
    double hyperelastic_c30;          /* Yeoh 的 C30 参数。 */
    double hyperelastic_d1;           /* D1 参数；Arruda-Boyce 时为 D。 */
    double hyperelastic_d2;           /* Yeoh 的 D2 参数。 */
    double hyperelastic_d3;           /* Yeoh 的 D3 参数。 */
    double hyperelastic_mu;           /* Arruda-Boyce 的 μ 参数。 */
    double hyperelastic_lambda_m;     /* Arruda-Boyce 的 λm 参数。 */
    int hyperelastic_order;           /* Ogden 或多项式的阶数 N，范围 1 到 3。 */
    double hyperelastic_poly_c[9];    /* 多项式系数 C_ij，依次为 C10,C01,C20,C11,C02,C30,C21,C12,C03。 */
    double hyperelastic_ogden_mu[3];  /* Ogden 模型的 μ_i，i 从 0 到阶数减 1。 */
    double hyperelastic_ogden_alpha[3]; /* Ogden 模型的 α_i。 */
    double hyperelastic_d[3];         /* 高阶多项式或 Ogden 的体积参数 D_1 到 D_3。 */
    int hyperfoam_defined;            /* 是否已定义 *HYPERFOAM。 */
    int hyperfoam_order;              /* *HYPERFOAM 的阶数 N，范围 1 到 3。 */
    double hyperfoam_mu[3];           /* 泡沫超弹性参数 μ_i。 */
    double hyperfoam_alpha[3];        /* 泡沫超弹性参数 α_i。 */
    double hyperfoam_nu[3];           /* 泡沫超弹性参数 ν_i。 */
    double hyperfoam_beta[3];         /* 由 ν_i 导出的 β_i=ν_i/(1-2ν_i)。 */
    int mohr_coulomb_defined;         /* 是否已定义 *MOHR COULOMB。 */
    double mohr_coulomb_k;            /* 内摩擦角换算参数 k=(1+sinφ)/(1-sinφ)。 */
    double mohr_coulomb_m;            /* 剪胀角换算参数 m=(1+sinψ)/(1-sinψ)。 */
    int mohr_hardening_defined;       /* 是否已定义 *MOHR COULOMB HARDENING。 */
    CcxPlasticPoint *mohr_points;     /* 粘聚力-等效塑性应变硬化曲线，由模型拥有。 */
    ccx_int mohr_point_count;         /* 粘聚力硬化曲线数据点数量。 */
    size_t mohr_point_capacity;       /* 粘聚力硬化曲线数组容量。 */
} CcxMaterial;

/*
 * 振幅曲线数据点。
 * time 为分析步时间；value 为该时刻的载荷比例因子。
 */
typedef struct CcxAmplitudePoint {
    double time;                      /* 分析步时间。 */
    double value;                     /* 载荷比例因子。 */
} CcxAmplitudePoint;

/*
 * 载荷振幅曲线。
 * 名称用于 *CLOAD 和 *DLOAD 的 AMPLITUDE 选项；数据点按时间递增保存。
 */
typedef struct CcxAmplitude {
    char name[CCX_NAME_MAX];          /* 振幅名称，比较时不区分大小写。 */
    CcxAmplitudePoint *points;        /* 时间-比例数据点数组，由模型拥有。 */
    ccx_int point_count;              /* 数据点数量。 */
    size_t point_capacity;            /* 数据点数组容量。 */
    int total_time;                   /* 1 表示数据时间为总时间，0 表示分析步时间。 */
} CcxAmplitude;

/*
 * 截面类别。
 * SOLID 覆盖桁架、平面和三维实体；BEAM 为梁截面；SHELL 为壳截面。
 */
typedef enum CcxSectionKind {
    CCX_SECTION_SOLID = 0,
    CCX_SECTION_BEAM = 1,
    CCX_SECTION_SHELL = 2,
    CCX_SECTION_MEMBRANE = 3
} CcxSectionKind;

#define CCX_SHELL_MAX_LAYERS 100

/*
 * 复合壳截面单层输入记录。
 * thickness 为层厚度；material_index 为该层材料索引；orientation_index 为
 * 该层材料方向索引，-1 表示使用截面默认方向或壳局部坐标轴；
 * integration_points 为输入积分点字段，0 表示未指定。
 */
typedef struct CcxShellLayer {
    double thickness;                 /* 层厚度。 */
    ccx_int material_index;           /* 层材料数组索引。 */
    ccx_int orientation_index;        /* 层材料方向索引，-1 表示未指定。 */
    int integration_points;           /* 层积分点数，0 表示未指定。 */
} CcxShellLayer;

/*
 * 截面记录。
 * 实体桁架解释 area 为截面积，平面实体解释 area 为厚度，三维实体固定为 1；
 * 壳截面把 area 当作厚度；梁截面保存形状、两个方向尺寸和局部 1 方向。
 * 复合壳截面 composite 非零时 layers 指向 layer_count 个层记录，area 保存
 * 各层厚度之和，material_index 为第一层材料索引，layers 由模型拥有。
 */
typedef struct CcxSection {
    ccx_int material_index;           /* 材料数组索引。 */
    ccx_int orientation_index;        /* 材料方向索引，-1 表示使用整体坐标轴。 */
    CcxSectionKind kind;              /* 截面类别。 */
    int dimension;                    /* 1 为桁架/梁，2 为平面/壳，3 为三维实体。 */
    double area;                      /* 截面积、厚度或三维占位值。 */
    double offset;                    /* 壳截面偏移比例（厚度分数，乘积分点局部厚度）；实体/梁仍只接受 0。 */
    char elset[CCX_NAME_MAX];         /* 所属单元集合名称。 */
    int beam_shape;                   /* 1 矩形，2 圆/椭圆，3 圆管，4 箱形。 */
    double beam_dim1;                 /* 梁局部 1 方向尺寸或椭圆第一直径。 */
    double beam_dim2;                 /* 梁局部 2 方向尺寸或椭圆第二直径。 */
    double beam_offset1;              /* 梁截面局部 1 方向偏移比例（尺寸分数）。 */
    double beam_offset2;              /* 梁截面局部 2 方向偏移比例（尺寸分数）。 */
    double beam_params[6];            /* 截面参数：RECT/CIRC 前两项，PIPE 半径与壁厚，BOX 六项。 */
    double beam_axis[3];              /* 梁截面局部 1 方向参考向量。 */
    int nodal_thickness;              /* 1 表示壳或二维平面实体截面使用 *NODAL THICKNESS。 */
    int composite;                    /* 1 表示复合壳截面（*SHELL SECTION,COMPOSITE）。 */
    ccx_int layer_count;              /* 复合壳层数。 */
    CcxShellLayer *layers;            /* 复合壳层数组，由模型拥有。 */
} CcxSection;

/*
 * 材料方向定义。
 * name 为方向名称；system 为坐标系类型，1 表示矩形，2 表示圆柱；
 * 矩形方向用 axes 保存行主序 3x3 正交基矩阵，第 j 列是局部轴 j 在整体
 * 坐标中的单位向量；圆柱方向用 cylindrical_origin 和 cylindrical_axis
 * 保存轴线上一点和归一化轴向，逐积分点的径向、环向、轴向局部轴按整体
 * 坐标计算。
 */
typedef struct CcxOrientation {
    char name[CCX_NAME_MAX];          /* 方向名称，比较时不区分大小写。 */
    int system;                       /* 坐标系类型：1 矩形，2 圆柱。 */
    ccx_int distribution_index;       /* 分布方向索引，-1 表示普通常量方向。 */
    double raw[6];                    /* 输入的两个方向向量或圆柱轴两点。 */
    int rotation_axis;                /* 额外旋转轴 1 到 3，0 表示无额外旋转。 */
    double rotation_angle;            /* 额外旋转角度，单位为度。 */
    double axes[9];                   /* 行主序局部轴在整体坐标中的方向余弦。 */
    double cylindrical_origin[3];     /* 圆柱轴线上第一点（整体坐标）。 */
    double cylindrical_axis[3];       /* 圆柱轴向单位向量，由第二点减第一点归一化。 */
} CcxOrientation;

/*
 * 分布方向中的单个单元集覆盖方向。
 * elset 为覆盖方向作用的单元集名称；elset_index 在输入结束时解析，
 * -1 表示尚未解析；raw 为两方向向量；axes 为归一化正交基。
 */
typedef struct CcxDistributionEntry {
    char elset[CCX_NAME_MAX];         /* 覆盖方向作用的单元集名称。 */
    ccx_int elset_index;              /* 单元集数组索引，-1 表示尚未解析。 */
    double raw[6];                    /* 输入的两个方向向量。 */
    double axes[9];                   /* 行主序局部轴在整体坐标中的方向余弦。 */
} CcxDistributionEntry;

/*
 * 分布材料方向定义。
 * name 为分布名称；default_raw/default_axes 为默认方向行（无单元集前缀）；
 * entries 为按输入顺序保存的单元集覆盖方向，多个覆盖方向命中同一单元时
 * 后输入者优先。
 */
typedef struct CcxDistribution {
    char name[CCX_NAME_MAX];          /* 分布名称，比较时不区分大小写。 */
    int has_default;                  /* 是否已给出默认方向行。 */
    int referenced;                   /* 是否已被某个 *ORIENTATION 引用。 */
    double default_raw[6];            /* 默认方向的两个方向向量。 */
    double default_axes[9];           /* 默认方向的正交基。 */
    CcxDistributionEntry *entries;    /* 单元集覆盖方向数组，由模型拥有。 */
    ccx_int entry_count;              /* 覆盖方向数量。 */
    size_t entry_capacity;            /* 覆盖方向数组容量。 */
} CcxDistribution;

/*
 * 节点自由度约束。
 * dof_mask 的第 a 位表示整体自由度 a+1 被约束；prescribed 保存该自由度的
 * 指定位移值（0 表示固定零位移），amplitude_index 保存该自由度引用的振幅
 * 曲线索引，-1 表示按分析步时间从 0 线性加载到指定值。
 */
typedef struct CcxConstraint {
    ccx_int node_index;               /* 受约束节点的数组索引。 */
    unsigned int dof_mask;            /* 自由度固定位掩码。 */
    double prescribed[6];             /* 各自由度指定位移值。 */
    ccx_int amplitude_index[6];       /* 各自由度振幅索引，-1 表示无振幅。 */
    unsigned int fixed_mask;          /* *BOUNDARY,FIXED 标志位：该自由度指定位移取自上一分析步末位移。 */
} CcxConstraint;

/*
 * 节点集中力记录。
 * dof 使用 1 到 3 表示 x、y、z 方向。
 */
typedef struct CcxLoad {
    ccx_int node_index;               /* 受力节点的数组索引。 */
    int dof;                          /* 自由度方向 1、2 或 3。 */
    double value;                     /* 集中力值。 */
    ccx_int amplitude_index;          /* 振幅曲线索引，-1 表示线性按步时间加载。 */
    int load_case;                    /* 载荷工况：0 或缺省视为实部 1，2 为稳态虚部。 */
} CcxLoad;

/*
 * 分布载荷类型。
 * PRESSURE 为边或面上的压力，GRAVITY 为按密度换算的重力体力。
 */
typedef enum CcxDistributedLoadKind {
    CCX_DLOAD_PRESSURE = 1,
    CCX_DLOAD_GRAVITY = 2,
    CCX_DLOAD_SHELL_PRESSURE = 3,
    CCX_DLOAD_BEAM_PRESSURE = 4,
    CCX_DLOAD_CENTRIF = 5,
    CCX_DLOAD_NEWTON = 6
} CcxDistributedLoadKind;

/*
 * 已展开到单个单元的分布载荷记录。
 * 压力使用 face 和 magnitude；重力使用单位方向 direction 和加速度幅值 magnitude。
 * 离心载荷使用角速度平方 omega_squared、旋转轴上参考点 center 和归一化轴向 axis。
 */
typedef struct CcxDistributedLoad {
    CcxDistributedLoadKind kind;      /* 载荷类型。 */
    ccx_int element_index;            /* 作用单元的数组索引。 */
    int face;                         /* 压力作用的边或面编号，从 1 开始。 */
    double magnitude;                 /* 压力值或重力加速度幅值。 */
    double direction[3];              /* 重力方向单位向量。 */
    double omega_squared;             /* 离心载荷角速度平方 ω²。 */
    double center[3];                 /* 旋转轴上的参考点 (x0,y0,z0)。 */
    double axis[3];                   /* 归一化旋转轴方向向量。 */
    ccx_int amplitude_index;          /* 振幅曲线索引，-1 表示线性按步时间加载。 */
    int load_case;                    /* 载荷工况：0 或缺省视为实部 1，2 为稳态虚部。 */
    ccx_int pressure_node_index;      /* P?NP 压力引用节点索引，-1 表示普通压力。 */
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
typedef enum CcxMpcConstraintKind {
    CCX_MPC_CONSTRAINT_NONE = 0,      /* 普通线性方程或用户 *EQUATION。 */
    CCX_MPC_CONSTRAINT_BEAM = 1,      /* *MPC,BEAM 两个节点保持初始距离。 */
    CCX_MPC_CONSTRAINT_STRAIGHT = 2,  /* *MPC,STRAIGHT 节点保持在直线上。 */
    CCX_MPC_CONSTRAINT_PLANE = 3,     /* *MPC,PLANE 节点保持在平面上。 */
    CCX_MPC_CONSTRAINT_MEANROT = 4,   /* *MPC,MEANROT 节点云平均转动约束。 */
    CCX_MPC_CONSTRAINT_DIST = 5       /* *MPC,DIST 两节点距离上限单边约束。 */
} CcxMpcConstraintKind;

/*
 * *MPC 几何约束定义。
 * label 为输入标签（已规范为大写）；kind 为约束类型；node_indices 为按输入
 * 顺序展开的去重节点数组索引；reference_length 为 BEAM 初始距离；jmax 为
 * 0 到 2 的主导坐标方向（BEAM 依赖方向、STRAIGHT 直线方向、PLANE 法向
 * 最大分量方向）。
 */
typedef struct CcxMpcDefinition {
    char label[CCX_NAME_MAX];         /* 大写标签名称。 */
    int kind;                         /* CcxMpcConstraintKind 取值。 */
    ccx_int *node_indices;            /* 节点数组索引数组，由模型拥有。 */
    ccx_int node_count;               /* 节点数量。 */
    double reference_length;          /* BEAM 初始距离 L0。 */
    int jmax;                         /* 主导坐标方向索引 0 到 2。 */
    ccx_int axis_node_index;          /* MEANROT 转轴节点数组索引，其他类型 -1。 */
} CcxMpcDefinition;

typedef struct CcxMpcEquation {
    int term_count;                   /* 方程项数。 */
    CcxMpcTerm *terms;                /* 方程项数组，由模型拥有。 */
    int mpc_kind;                     /* CcxMpcConstraintKind；0 为普通方程。 */
    ccx_int mpc_group;                /* 对应 CcxMpcDefinition 索引，-1 表示无。 */
    ccx_int mpc_target_node;          /* 被约束节点索引（BEAM 为节点 a）。 */
} CcxMpcEquation;

/*
 * 线性刚性体约束记录（*RIGID BODY）。
 * nset 为定义所用的节点集合或单元集合名称；ref_node_index 为平移参考节点数组索引，同时提供
 * 转动中心坐标；rot_node_index 为转动广义坐标节点数组索引，其 1 到 3 自由度
 * 分别作为绕整体 x、y、z 轴的小转动分量；node_indices 为被约束的从节点数组
 * 索引（已排除 REF NODE 与 ROT NODE），由模型拥有。
 */
typedef struct CcxRigidBody {
    char nset[CCX_NAME_MAX];          /* 节点集或单元集名称。 */
    ccx_int ref_node_index;           /* REF NODE 的节点数组索引。 */
    ccx_int rot_node_index;           /* ROT NODE 的节点数组索引。 */
    ccx_int *node_indices;            /* 被约束从节点数组索引（含梁/壳转动节点），由模型拥有。 */
    ccx_int node_count;               /* 被约束从节点数量。 */
} CcxRigidBody;

/*
 * 面类型。
 * ELEMENT 面由单元面展开并保留面连接；NODE 面由节点或节点集合展开。
 */
typedef enum CcxSurfaceType {
    CCX_SURFACE_ELEMENT = 0,
    CCX_SURFACE_NODE = 1
} CcxSurfaceType;

/*
 * 单元面记录。
 * 保存面所属单元、面编号、有序面节点和参考构型外法向符号。
 * orientation 为 +1 表示面节点顺序法向朝外，-1 表示需反向。
 */
typedef struct CcxSurfaceFace {
    ccx_int element_index;                          /* 所属单元数组索引。 */
    int face;                                       /* 单元面编号，从 1 开始。 */
    int node_count;                                 /* 面节点数量，2、3、4、6 或 8。 */
    ccx_int node_indices[CCX_MAX_ELEMENT_NODES];    /* 有序面节点数组索引。 */
    int orientation;                                /* 外法向相对面节点顺序的符号。 */
} CcxSurfaceFace;

/*
 * 由 *SURFACE 展开得到的面。
 * 名称用于耦合、接触和绑定引用；节点列表包含去重后的节点索引；
 * 单元面同时保存有序面记录，节点面没有面记录。
 */
typedef struct CcxSurface {
    char name[CCX_NAME_MAX];          /* 面名称。 */
    CcxSurfaceType type;              /* 单元面或节点面。 */
    ccx_int *node_indices;            /* 节点数组索引列表。 */
    ccx_int node_count;               /* 节点数量。 */
    size_t node_capacity;             /* 节点列表容量。 */
    CcxSurfaceFace *faces;            /* 单元面记录数组。 */
    ccx_int face_count;               /* 单元面记录数量。 */
    size_t face_capacity;             /* 单元面记录容量。 */
} CcxSurface;

/*
 * 表格压力-过盈关系的单个数据点。
 * overclosure 为过盈量（压入为正，间隙为负），pressure 为对应接触压力
 * （压缩为正，张拉为负）；数据行按“压力, 过盈”顺序读入。
 */
typedef struct CcxContactTabularPoint {
    double overclosure;               /* 过盈量，按数据行严格递增。 */
    double pressure;                  /* 对应压力，允许为负（张拉）。 */
} CcxContactTabularPoint;

/*
 * 间隙导热压力-导热系数表数据点。
 * conductance 为间隙导热系数；pressure 为对应接触压力。输入数据行按
 * “导热系数,压力,温度”顺序读取，压力在温度组内严格递增。
 */
typedef struct CcxGapConductancePoint {
    double pressure;                  /* 接触压力。 */
    double conductance;               /* 间隙导热系数，正有限。 */
} CcxGapConductancePoint;

/*
 * 间隙导热温度组。
 * temperature 为该组温度；points 为按压力严格递增的数据点数组；
 * count 为点数，capacity 为数组容量，points 由相互作用拥有。
 */
typedef struct CcxGapConductanceGroup {
    double temperature;               /* 该组温度。 */
    CcxGapConductancePoint *points;   /* 压力-导热系数数据点数组。 */
    size_t count;                     /* 数据点数量。 */
    size_t capacity;                  /* 数据点数组容量。 */
} CcxGapConductanceGroup;

/*
 * 接触面相互作用定义。
 * 支持线性（含第二张拉值和第三 c0 字段）、HARD、指数、表格压力-过盈关系
 * 和 TIED；摩擦为可选库仑摩擦。表格数据由模型拥有。
 */
typedef struct CcxSurfaceInteraction {
    char name[CCX_NAME_MAX];          /* 相互作用名称。 */
    int behavior_defined;             /* 是否已定义 *SURFACE BEHAVIOR。 */
    int behavior_linear;              /* 1 表示线性压力-过盈关系。 */
    int behavior_hard;                /* 1 表示 HARD，按默认线性罚刚度近似。 */
    int behavior_exponential;         /* 1 表示指数压力-过盈关系。 */
    int behavior_tied;                /* 1 表示 TIED，接触对按绑定罚函数约束。 */
    int behavior_tabular;             /* 1 表示表格压力-过盈关系。 */
    double normal_stiffness;          /* 法向罚刚度，单位压力/长度。 */
    double linear_tension;            /* 线性关系大间隙张拉值 sigma_inf，0 表示未启用扩展。 */
    double linear_c0;                 /* 线性关系接触弹簧生成阈值系数 c0。 */
    int linear_extended;              /* 1 表示数据行显式给出第二或第三字段。 */
    double exponential_c0;            /* 指数关系 c0，压力降至 1% p0 的距离。 */
    double exponential_p0;            /* 指数关系零间隙压力 p0。 */
    CcxContactTabularPoint *tabular_points; /* 表格点数组，模型拥有。 */
    ccx_int tabular_count;            /* 表格点数量。 */
    size_t tabular_capacity;          /* 表格点数组容量。 */
    int friction_defined;             /* 是否已定义 *FRICTION。 */
    double friction_coefficient;      /* 库仑摩擦系数。 */
    double friction_stiffness;        /* 切向罚刚度，0 表示取法向刚度。 */
    int contact_damping_defined;      /* 是否已定义 *CONTACT DAMPING。 */
    double contact_damping;           /* 法向接触阻尼系数（旧程序 elcon(5,1)）。 */
    double contact_damping_tangent_fraction; /* 切向阻尼相对法向比例 TANGENTFRACTION。 */
    int gap_conductance_defined;      /* 是否已定义 *GAP CONDUCTANCE。 */
    CcxGapConductanceGroup *gap_conductance_groups; /* 间隙导热温度组数组，模型拥有。 */
    size_t gap_conductance_group_count; /* 温度组数量。 */
    size_t gap_conductance_group_capacity; /* 温度组数组容量。 */
} CcxSurfaceInteraction;

/*
 * 接触对。
 * 从面节点投影到主面后施加法向和切向接触贡献。
 */
typedef struct CcxContactPair {
    ccx_int slave_surface;            /* 从面索引。 */
    ccx_int master_surface;           /* 主面索引。 */
    char interaction[CCX_NAME_MAX];   /* 引用的相互作用名称。 */
    int type;                         /* 1 表示 NODE TO SURFACE，2 表示 SURFACE TO SURFACE，3 表示显式 MASSLESS，4 表示 MORTAR。 */
    int clearance_defined;            /* 是否由 *CLEARANCE 指定初始间隙调整。 */
    double clearance;                 /* *CLEARANCE 的 VALUE 目标初始间隙。 */
    int adjust_mode;                  /* ADJUST 模式：0 无，1 数值阈值，2 节点集。 */
    double adjust_value;              /* 数值 ADJUST 阈值。 */
    char adjust_nset[CCX_NAME_MAX];   /* 节点集 ADJUST 引用的节点集名称。 */
} CcxContactPair;

/*
 * 绑定定义。
 * 从面节点与主面初始投影位置建立罚函数绑定，当前支持 ADJUST=NO。
 */
typedef struct CcxTie {
    char name[CCX_NAME_MAX];          /* 绑定名称。 */
    ccx_int slave_surface;            /* 从面索引。 */
    ccx_int master_surface;           /* 主面索引。 */
    double position_tolerance;        /* 允许的初始投影距离，0 表示自动取值。 */
    int adjust;                       /* 1 表示把从节点初始位置调整到主面投影点。 */
} CcxTie;

/*
 * 耦合定义登记记录，用于检查同一模型内参考节点与约束名冲突。
 * name 为约束名（可为空串）；ref_node_index 为参考节点索引；
 * distributing 为 1 表示分布耦合，0 表示运动耦合。
 */
typedef struct CcxCouplingDefinition {
    char name[CCX_NAME_MAX];          /* 约束名称。 */
    ccx_int ref_node_index;           /* 参考节点数组索引。 */
    int distributing;                 /* 1 分布耦合，0 运动耦合。 */
} CcxCouplingDefinition;

/*
 * 分布耦合定义与等效载荷分配系数。
 * name 为约束名；ref_node_index、surface_index 为参考节点与表面索引；
 * rotational_mask 的第 k 位表示参考节点转动自由度 k+4 是否参与耦合；
 * node_indices 为表面去重节点数组；weights 为各节点权重；
 * center 为加权重心；axes[k][g] 为第 k 个局部轴在整体方向 g 的分量；
 * coefficients 按 ((节点*3+整体方向)*6+j) 保存 6 个系数 c0..c2、m0..m2，
 * 上述数组均由模型拥有。
 */
typedef struct CcxDistributingCoupling {
    char name[CCX_NAME_MAX];          /* 约束名称，可为空串。 */
    ccx_int ref_node_index;           /* 参考节点数组索引。 */
    ccx_int surface_index;            /* 耦合表面索引。 */
    int rotational_mask;              /* 转动自由度 4、5、6 选择位掩码。 */
    ccx_int node_count;               /* 表面去重节点数量。 */
    ccx_int *node_indices;            /* 表面节点数组索引，模型拥有。 */
    double *weights;                  /* 各节点面积权重，模型拥有。 */
    double center[3];                 /* 表面加权重心。 */
    double axes[3][3];                /* axes[k][g] 局部轴 k 的整体分量 g。 */
    double *coefficients;             /* 每节点每方向 6 个分配系数，模型拥有。 */
    ccx_int orientation_index;        /* 参考节点方向索引，-1 表示整体坐标轴。 */
} CcxDistributingCoupling;

/*
 * *PRE-TENSION SECTION 预紧截面记录。
 * defined 表示模型已定义预紧截面；surface_index、ref_node_index 为输入表面
 * 与预紧参考节点的数组索引；normal 为归一化预紧法向；area 为表面总测度
 * （三维面面积、二维线边长度或轴对称 2pi*r 线积分）；first_copy_node_index、
 * first_normal_dof、first_normal_component 保存首个复制节点的法向依赖自由度
 * 信息，用于复现旧程序参考节点内力输出；copy_original/copy_nodes 为原节点
 * 与复制节点索引映射数组，由模型拥有，长度 copy_count。
 */
typedef struct CcxPretensionSection {
    int defined;                      /* 是否已定义预紧截面。 */
    int is_beam;                      /* 1 表示 *PRE-TENSION SECTION,ELEMENT= 梁预紧。 */
    ccx_int surface_index;            /* 预紧截面对应的表面索引。 */
    ccx_int beam_element_index;       /* 梁预紧单元索引。 */
    ccx_int beam_node1_index;         /* 梁单元第一节点索引。 */
    ccx_int beam_node2_index;         /* 梁单元第二节点索引。 */
    ccx_int ref_node_index;           /* 预紧参考节点索引。 */
    double normal[3];                 /* 归一化预紧法向。 */
    double area;                      /* 表面总预紧测度。 */
    ccx_int first_copy_node_index;    /* 首个复制节点索引。 */
    int first_normal_dof;             /* 首复制节点法向依赖自由度 1 到 3。 */
    double first_normal_component;    /* 法向在依赖自由度上的分量。 */
    ccx_int first_dependent_node_index; /* 首个预紧方程依赖节点索引。 */
    double first_dependent_coefficient; /* 首个预紧方程依赖项系数。 */
    double reference_coefficient;     /* 首个预紧方程参考节点自由度 1 系数。 */
    ccx_int *copy_original;           /* 原节点索引数组，模型拥有。 */
    ccx_int *copy_nodes;              /* 复制节点索引数组，模型拥有。 */
    ccx_int copy_count;               /* 复制节点对数量。 */
    size_t copy_capacity;             /* 数组容量。 */
} CcxPretensionSection;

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
 * 单元积分点初始塑性应变记录。
 * element_index 为从 0 开始的单元数组索引；integration_point 为从 0 开始的
 * 积分点序号（对应单元积分规则中的点序）；values 为六个全局应变分量
 * xx、yy、zz、xy、xz、yz，剪应变按旧程序 prestr 的张量剪应变约定保存
 * （换算到项目工程剪应变时乘 2）。同一单元/积分点重复定义时仅保留最后
 * 写入的一条，未定义的积分点视为零。
 */
typedef struct CcxInitialPlasticStrain {
    ccx_int element_index;            /* 单元数组索引。 */
    int integration_point;            /* 从 0 开始的积分点序号。 */
    double values[6];                 /* 六分量初始塑性应变。 */
} CcxInitialPlasticStrain;

/*
 * 单元积分点初始残余应力记录。
 * element_index 为从 0 开始的单元数组索引；integration_point 为从 0 开始的
 * 积分点序号；values 为六个应力分量 sxx、syy、szz、sxy、sxz、syz。
 * 同一单元/积分点重复定义时仅保留最后写入的一条，未定义的积分点视为零。
 */
typedef struct CcxInitialStress {
    ccx_int element_index;            /* 单元数组索引。 */
    int integration_point;            /* 从 0 开始的积分点序号。 */
    double values[6];                 /* 六分量初始应力。 */
} CcxInitialStress;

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

    CcxOrientation *orientations;     /* *ORIENTATION 定义数组。 */
    ccx_int orientation_count;        /* 方向定义数量。 */
    size_t orientation_capacity;      /* 方向定义数组容量。 */

    CcxDistribution *distributions;   /* *DISTRIBUTION 定义数组。 */
    ccx_int distribution_count;       /* 分布方向定义数量。 */
    size_t distribution_capacity;     /* 分布方向数组容量。 */

    CcxTransform *transforms;         /* *TRANSFORM 节点局部坐标变换定义数组。 */
    ccx_int transform_count;          /* 变换定义数量。 */
    size_t transform_capacity;        /* 变换定义数组容量。 */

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

    CcxMpcDefinition *mpc_definitions; /* *MPC 几何约束定义数组。 */
    ccx_int mpc_definition_count;     /* 几何约束定义数量。 */
    size_t mpc_definition_capacity;   /* 几何约束定义数组容量。 */

    CcxRigidBody *rigid_bodies;       /* *RIGID BODY 刚性体记录数组。 */
    ccx_int rigid_body_count;         /* 刚性体记录数量。 */
    size_t rigid_body_capacity;       /* 刚性体记录数组容量。 */

    CcxSurface *surfaces;             /* *SURFACE 定义的面数组。 */
    ccx_int surface_count;            /* 面数量。 */
    size_t surface_capacity;          /* 面数组容量。 */

    CcxSurfaceInteraction *interactions; /* *SURFACE INTERACTION 定义的相互作用数组。 */
    ccx_int interaction_count;        /* 相互作用数量。 */
    size_t interaction_capacity;      /* 相互作用数组容量。 */

    CcxContactPair *contact_pairs;    /* *CONTACT PAIR 定义的接触对数组。 */
    ccx_int contact_pair_count;       /* 接触对数量。 */
    size_t contact_pair_capacity;     /* 接触对数组容量。 */

    CcxTie *ties;                     /* *TIE 定义的绑定数组。 */
    ccx_int tie_count;                /* 绑定数量。 */
    size_t tie_capacity;              /* 绑定数组容量。 */

    CcxCouplingDefinition *coupling_definitions; /* 耦合定义登记数组。 */
    ccx_int coupling_definition_count; /* 耦合定义数量。 */
    size_t coupling_definition_capacity; /* 耦合定义数组容量。 */

    CcxDistributingCoupling *distributing_couplings; /* *DISTRIBUTING 分布耦合数组。 */
    ccx_int distributing_coupling_count; /* 分布耦合数量。 */
    size_t distributing_coupling_capacity; /* 分布耦合数组容量。 */

    CcxPretensionSection pretension;  /* *PRE-TENSION SECTION 预紧截面记录。 */

    CcxAmplitude *amplitudes;         /* *AMPLITUDE 定义的振幅曲线数组。 */
    ccx_int amplitude_count;          /* 振幅曲线数量。 */
    size_t amplitude_capacity;        /* 振幅曲线数组容量。 */

    CcxSpringCurve *spring_curves;    /* *SPRING,NONLINEAR 力-位移曲线数组。 */
    ccx_int spring_curve_count;       /* 非线性弹簧曲线数量。 */
    size_t spring_curve_capacity;     /* 非线性弹簧曲线数组容量。 */

    CcxDashpotTable *dashpot_tables;  /* *DASHPOT 频率相关阻尼器表数组。 */
    ccx_int dashpot_table_count;      /* 频率相关阻尼器表数量。 */
    size_t dashpot_table_capacity;    /* 阻尼器表数组容量。 */

    int newton_gravity_defined;       /* 是否定义了 *PHYSICAL CONSTANTS,NEWTON GRAVITY。 */
    double newton_gravity;            /* 牛顿引力常数 G。 */
    int absolute_zero_defined;        /* 是否定义了 *PHYSICAL CONSTANTS,ABSOLUTE ZERO。 */
    double absolute_zero;             /* 绝对温度零点偏移量。 */
    int stefan_boltzmann_defined;     /* 是否定义了 *PHYSICAL CONSTANTS,STEFAN BOLTZMANN。 */
    double stefan_boltzmann;          /* 斯特藩-玻尔兹曼常数。 */

    CcxInitialPlasticStrain *initial_plastic_strains; /* 初始塑性应变记录数组，模型拥有。 */
    ccx_int initial_plastic_strain_count; /* 初始塑性应变记录数量。 */
    size_t initial_plastic_strain_capacity; /* 初始塑性应变记录数组容量。 */
    int initial_plastic_strain_defined; /* 是否已定义 *INITIAL CONDITIONS,TYPE=PLASTIC STRAIN。 */
    CcxInitialStress *initial_stresses; /* 初始残余应力记录数组，模型拥有。 */
    ccx_int initial_stress_count;      /* 初始应力记录数量。 */
    size_t initial_stress_capacity;    /* 初始应力记录数组容量。 */
    int initial_stress_defined;        /* 是否已定义 *INITIAL CONDITIONS,TYPE=STRESS。 */
} CcxModel;

void ccx_model_init(CcxModel *model);
void ccx_model_free(CcxModel *model);
int ccx_model_solid_supports_initial_plastic_strain(CcxElementType type);
int ccx_model_initial_plastic_strain_location(const CcxModel *model,
                                              ccx_int element_index,
                                              int point_index,
                                              CcxError *error);
int ccx_model_set_initial_plastic_strain(CcxModel *model,
                                         ccx_int element_index,
                                         int point_index,
                                         const double values[6],
                                         CcxError *error);
int ccx_model_get_initial_plastic_strain(const CcxModel *model,
                                         ccx_int element_index,
                                         int point_index, double values[6]);
int ccx_model_element_initial_plastic_strain(const CcxModel *model,
                                             ccx_int element_index,
                                             int point_count,
                                             double *values, int *nonzero);
int ccx_model_solid_supports_initial_stress(CcxElementType type);
int ccx_model_initial_stress_location(const CcxModel *model,
                                      ccx_int element_index,
                                      int point_index, CcxError *error);
int ccx_model_set_initial_stress(CcxModel *model, ccx_int element_index,
                                 int point_index, const double values[6],
                                 CcxError *error);
int ccx_model_get_initial_stress(const CcxModel *model,
                                 ccx_int element_index, int point_index,
                                 double values[6]);
int ccx_model_element_initial_stress(const CcxModel *model,
                                     ccx_int element_index, int point_count,
                                     double *values, int *nonzero);
int ccx_model_expand_incompatible_nodes(CcxModel *model, CcxError *error);
ccx_int ccx_model_output_node_count(const CcxModel *model);
int ccx_model_has_c3d8i(const CcxModel *model);

int ccx_model_add_node(CcxModel *model, ccx_int id, const double xyz[3], CcxError *error);
int ccx_model_add_element_typed(CcxModel *model, ccx_int id, CcxElementType type,
                                const ccx_int *node_indices, int node_count,
                                CcxError *error);
int ccx_model_add_material(CcxModel *model, const char *name, CcxError *error);
int ccx_model_set_elastic(CcxModel *model, ccx_int material_index, double young,
                          double poisson, CcxError *error);
int ccx_model_set_elastic_anisotropic(CcxModel *model, ccx_int material_index,
                                      const double constants[21],
                                      CcxError *error);
int ccx_model_set_elastic_orthotropic(CcxModel *model, ccx_int material_index,
                                      const double constants[9],
                                      CcxError *error);
int ccx_model_set_elastic_engineering(CcxModel *model, ccx_int material_index,
                                      const double constants[9],
                                      CcxError *error);
int ccx_model_add_elastic_anisotropic_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[21],
                                            double temperature,
                                            CcxError *error);
int ccx_model_add_elastic_orthotropic_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[9],
                                            double temperature,
                                            CcxError *error);
int ccx_model_add_elastic_engineering_point(CcxModel *model,
                                            ccx_int material_index,
                                            const double constants[9],
                                            double temperature,
                                            CcxError *error);
int ccx_model_add_elastic_point(CcxModel *model, ccx_int material_index,
                                double young, double poisson,
                                double temperature, CcxError *error);
int ccx_model_add_orientation(CcxModel *model, const char *name, int system,
                              const double raw[6], int rotation_axis,
                              double rotation_angle, CcxError *error);
int ccx_model_add_orientation_distribution(CcxModel *model, const char *name,
                                           const char *distribution_name,
                                           int system, int rotation_axis,
                                           double rotation_angle,
                                           CcxError *error);
ccx_int ccx_model_find_orientation(const CcxModel *model, const char *name);
ccx_int ccx_model_find_distribution(const CcxModel *model, const char *name);
int ccx_model_add_distribution(CcxModel *model, const char *name,
                               CcxError *error);
int ccx_model_add_distribution_default(CcxModel *model,
                                       ccx_int distribution_index,
                                       const double raw[6], CcxError *error);
int ccx_model_add_distribution_override(CcxModel *model,
                                        ccx_int distribution_index,
                                        const char *elset,
                                        const double raw[6], CcxError *error);
int ccx_model_validate_distributions(CcxModel *model, CcxError *error);
int ccx_model_add_transform(CcxModel *model, const char *nset_name,
                            int system, const double raw[6],
                            CcxError *error);
int ccx_model_has_transforms(const CcxModel *model);
int ccx_model_node_has_transform(const CcxModel *model, ccx_int node_index);
void ccx_model_node_transform_matrix(const CcxModel *model,
                                     ccx_int node_index, double matrix[9]);
void ccx_model_node_transform_global_to_local(const CcxModel *model,
                                              ccx_int node_index,
                                              const double global[3],
                                              double local[3]);
void ccx_model_node_transform_local_to_global(const CcxModel *model,
                                              ccx_int node_index,
                                              const double local[3],
                                              double global[3]);
int ccx_model_orientation_axes_for_element(const CcxModel *model,
                                           ccx_int orientation_index,
                                           ccx_int element_id,
                                           double axes[9], CcxError *error);
int ccx_model_orientation_definition_for_element(const CcxModel *model,
                                                 ccx_int orientation_index,
                                                 ccx_int element_id,
                                                 int *system, double axes[9],
                                                 double axis_origin[3],
                                                 double axis_direction[3],
                                                 CcxError *error);
int ccx_model_validate_solid_orientations(const CcxModel *model,
                                          CcxError *error);
int ccx_model_set_density(CcxModel *model, ccx_int material_index, double density,
                          CcxError *error);
int ccx_model_add_density_point(CcxModel *model, ccx_int material_index,
                                double density, double temperature,
                                CcxError *error);
int ccx_model_set_expansion(CcxModel *model, ccx_int material_index, double expansion,
                            double zero_temperature, CcxError *error);
int ccx_model_add_expansion_point(CcxModel *model, ccx_int material_index,
                                  double expansion, double temperature,
                                  double zero_temperature, CcxError *error);
int ccx_model_set_expansion_vector(CcxModel *model, ccx_int material_index,
                                   int expansion_type,
                                   const double coefficients[6],
                                   double zero_temperature, CcxError *error);
int ccx_model_add_expansion_point_vector(CcxModel *model,
                                         ccx_int material_index,
                                         int expansion_type,
                                         const double coefficients[6],
                                         double temperature,
                                         double zero_temperature,
                                         CcxError *error);
int ccx_model_add_plastic_point(CcxModel *model, ccx_int material_index,
                                double yield_stress, double plastic_strain,
                                CcxError *error);
int ccx_model_add_plastic_point_temperature(CcxModel *model,
                                            ccx_int material_index,
                                            double yield_stress,
                                            double plastic_strain,
                                            double temperature,
                                            int has_temperature,
                                            CcxError *error);
int ccx_model_set_mohr_coulomb(CcxModel *model, ccx_int material_index,
                               double phi, double psi, CcxError *error);
int ccx_model_add_mohr_hardening_point(CcxModel *model,
                                       ccx_int material_index,
                                       double cohesion,
                                       double equivalent_plastic_strain,
                                       CcxError *error);
int ccx_model_set_creep(CcxModel *model, ccx_int material_index,
                        double a, double n, double m, CcxError *error);
int ccx_model_add_creep_point(CcxModel *model, ccx_int material_index,
                              double a, double n, double m,
                              double temperature, int has_temperature,
                              CcxError *error);
int ccx_model_set_plastic_hardening(CcxModel *model, ccx_int material_index,
                                    int hardening, CcxError *error);
int ccx_model_set_johnson_cook(CcxModel *model, ccx_int material_index,
                               double a, double b, double n, double m,
                               int thermal_defined, double tmelt,
                               double ttransition, CcxError *error);
int ccx_model_set_rate_dependent(CcxModel *model, ccx_int material_index,
                                 double c, double epsdot0, CcxError *error);
int ccx_model_add_cyclic_point(CcxModel *model, ccx_int material_index,
                               double yield_stress, double plastic_strain,
                               CcxError *error);
int ccx_model_add_cyclic_point_temperature(CcxModel *model,
                                           ccx_int material_index,
                                           double yield_stress,
                                           double plastic_strain,
                                           double temperature,
                                           int has_temperature,
                                           CcxError *error);
int ccx_model_set_hyperelastic_neo_hooke(CcxModel *model,
                                         ccx_int material_index, double c10,
                                         double d1, CcxError *error);
int ccx_model_set_hyperelastic(CcxModel *model, ccx_int material_index,
                               int model_kind, const double parameters[6],
                               int parameter_count, CcxError *error);
int ccx_model_set_hyperelastic_ogden(CcxModel *model, ccx_int material_index,
                                     int order, const double mu[3],
                                     const double alpha[3],
                                     const double d[3], CcxError *error);
int ccx_model_set_hyperelastic_polynomial(CcxModel *model,
                                          ccx_int material_index, int order,
                                          int reduced, const double c[9],
                                          const double d[3], CcxError *error);
int ccx_model_set_hyperfoam(CcxModel *model, ccx_int material_index,
                            int order, const double mu[3],
                            const double alpha[3], const double nu[3],
                            CcxError *error);
int ccx_model_add_section_full(CcxModel *model, const char *elset_name,
                               const char *material_name, double area, double offset,
                               CcxError *error);
int ccx_model_add_section_oriented(CcxModel *model, const char *elset_name,
                                   const char *material_name, double area,
                                   double offset, ccx_int orientation_index,
                                   CcxError *error);
int ccx_model_add_section_nodal_oriented(CcxModel *model,
                                         const char *elset_name,
                                         const char *material_name,
                                         double offset,
                                         ccx_int orientation_index,
                                         CcxError *error);
int ccx_model_add_beam_section(CcxModel *model, const char *elset_name,
                               const char *material_name, int shape,
                               const double parameters[6],
                               const double axis[3],
                               CcxError *error);
int ccx_model_add_beam_section_offset(CcxModel *model, const char *elset_name,
                                      const char *material_name, int shape,
                                      const double parameters[6],
                                      const double axis[3], double offset1,
                                      double offset2, CcxError *error);
int ccx_model_add_shell_section(CcxModel *model, const char *elset_name,
                                const char *material_name, double thickness,
                                CcxError *error);
int ccx_model_add_shell_section_nodal(CcxModel *model, const char *elset_name,
                                      const char *material_name,
                                      double thickness, int nodal_thickness,
                                      CcxError *error);
int ccx_model_add_shell_section_nodal_offset(CcxModel *model,
                                             const char *elset_name,
                                             const char *material_name,
                                             double thickness,
                                             int nodal_thickness,
                                             double offset,
                                             CcxError *error);
int ccx_model_add_shell_section_oriented(CcxModel *model,
                                         const char *elset_name,
                                         const char *material_name,
                                         double thickness,
                                         int nodal_thickness,
                                         double offset,
                                         ccx_int orientation_index,
                                         CcxError *error);
int ccx_model_add_membrane_section(CcxModel *model, const char *elset_name,
                                   const char *material_name, double thickness,
                                   CcxError *error);
int ccx_model_has_membrane(const CcxModel *model);
int ccx_model_add_shell_section_composite(CcxModel *model,
                                          const char *elset_name,
                                          ccx_int default_orientation_index,
                                          const CcxShellLayer *layers,
                                          int layer_count, CcxError *error);
int ccx_model_has_composite_shell_section(const CcxModel *model);
int ccx_model_validate_composite_shell_sections(const CcxModel *model,
                                                CcxError *error);
int ccx_model_set_nodal_thickness(CcxModel *model, ccx_int node_index,
                                  double thickness, CcxError *error);
int ccx_model_get_nodal_thickness(const CcxModel *model, ccx_int node_index,
                                  double *thickness);
int ccx_model_element_nodal_thickness(const CcxModel *model,
                                      const CcxElement *element,
                                      double *thicknesses,
                                      CcxError *error);
int ccx_model_validate_nodal_thickness_sections(const CcxModel *model,
                                                CcxError *error);
int ccx_model_set_spring(CcxModel *model, const char *elset_name,
                         int dof1, int dof2, double stiffness, CcxError *error);
int ccx_model_set_spring_nonlinear(CcxModel *model, const char *elset_name,
                                   int dof1, int dof2,
                                   const CcxSpringCurvePoint *points,
                                   size_t point_count, CcxError *error);
int ccx_model_set_spring_nonlinear_temperature(
    CcxModel *model, const char *elset_name, int dof1, int dof2,
    const CcxSpringCurveGroup *groups, size_t group_count, CcxError *error);
int ccx_model_validate_spring_curves(const CcxModel *model, CcxError *error);
int ccx_model_has_nonlinear_spring(const CcxModel *model);
int ccx_model_has_temperature_dependent_spring(const CcxModel *model);
int ccx_model_spring_curve_is_temperature_dependent(const CcxModel *model,
                                                    ccx_int curve_index);
int ccx_model_spring_curve_eval(const CcxModel *model, ccx_int curve_index,
                                double displacement, double *force,
                                double *tangent, CcxError *error);
int ccx_model_spring_curve_eval_temperature(
    const CcxModel *model, ccx_int curve_index, double displacement,
    double temperature, double *force, double *tangent, CcxError *error);
int ccx_model_set_dashpot(CcxModel *model, const char *elset_name,
                          int dof1, int dof2, double coefficient,
                          CcxError *error);
int ccx_model_set_dashpot_table(CcxModel *model, const char *elset_name,
                                int dof1, int dof2,
                                const CcxDashpotPoint *points,
                                size_t point_count, CcxError *error);
int ccx_model_validate_dashpot_tables(const CcxModel *model, CcxError *error);
int ccx_model_has_frequency_dependent_dashpot(const CcxModel *model);
int ccx_model_dashpot_coefficient_at(const CcxModel *model,
                                     ccx_int table_index, double frequency,
                                     double *coefficient, CcxError *error);
int ccx_model_element_dashpot_coefficient(const CcxModel *model,
                                          const CcxElement *element,
                                          double frequency,
                                          double *coefficient,
                                          CcxError *error);
int ccx_model_set_mass(CcxModel *model, const char *elset_name,
                       double mass, CcxError *error);
int ccx_model_set_gap(CcxModel *model, const char *elset_name,
                      double clearance, const double normal[3],
                      double stiffness, double infinity_force,
                      CcxError *error);
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, double value,
                             ccx_int amplitude_index, CcxError *error);
int ccx_model_update_constraint(CcxModel *model, ccx_int node_index,
                                int first_dof, int last_dof, double value,
                                ccx_int amplitude_index, int allow_update,
                                CcxError *error);
int ccx_model_update_constraint_fixed(CcxModel *model, ccx_int node_index,
                                      int first_dof, int last_dof,
                                      double value,
                                      ccx_int amplitude_index,
                                      int allow_update, int fixed,
                                      CcxError *error);
int ccx_model_has_nonzero_constraint(const CcxModel *model);
int ccx_model_constraint_value(const CcxModel *model, ccx_int node_index,
                               int dof, double *prescribed_value,
                               ccx_int *amplitude_index);
void ccx_model_clear_constraints(CcxModel *model);
int ccx_model_copy_constraints(const CcxModel *model,
                               CcxConstraint **out_constraints,
                               ccx_int *out_count, CcxError *error);
void ccx_model_free_constraint_snapshot(CcxConstraint *constraints);
int ccx_model_add_load(CcxModel *model, ccx_int node_index, int dof, double value,
                       CcxError *error);
int ccx_model_add_load_case(CcxModel *model, ccx_int node_index, int dof,
                            double value, int load_case, CcxError *error);
int ccx_model_add_pressure(CcxModel *model, const CcxElement *element,
                           int face, double pressure, CcxError *error);
int ccx_model_add_pressure_case(CcxModel *model, const CcxElement *element,
                                int face, double pressure, int load_case,
                                CcxError *error);
int ccx_model_add_gravity(CcxModel *model, const CcxElement *element,
                          double magnitude, const double direction[3],
                          CcxError *error);
int ccx_model_add_gravity_case(CcxModel *model, const CcxElement *element,
                               double magnitude, const double direction[3],
                               int load_case, CcxError *error);
int ccx_model_add_centrifugal(CcxModel *model, const CcxElement *element,
                              double omega_squared, const double center[3],
                              const double axis[3], CcxError *error);
int ccx_model_set_newton_gravity(CcxModel *model, double value,
                                 CcxError *error);
int ccx_model_set_conductivity(CcxModel *model, ccx_int material_index,
                               double value, CcxError *error);
int ccx_model_set_specific_heat(CcxModel *model, ccx_int material_index,
                                double value, CcxError *error);
int ccx_model_set_absolute_zero(CcxModel *model, double value,
                                CcxError *error);
int ccx_model_set_stefan_boltzmann(CcxModel *model, double value,
                                   CcxError *error);
int ccx_model_add_newton(CcxModel *model, const CcxElement *element,
                         CcxError *error);
int ccx_model_add_centrifugal_case(CcxModel *model, const CcxElement *element,
                                   double omega_squared,
                                   const double center[3],
                                   const double axis[3], int load_case,
                                   CcxError *error);
int ccx_model_add_shell_pressure(CcxModel *model, const CcxElement *element,
                                 double pressure, CcxError *error);
int ccx_model_add_shell_pressure_case(CcxModel *model,
                                      const CcxElement *element,
                                      double pressure, int load_case,
                                      CcxError *error);
int ccx_model_add_surface_pressure(CcxModel *model, ccx_int surface_index,
                                   double pressure, ccx_int amplitude_index,
                                   CcxError *error);
int ccx_model_add_surface_pressure_case(CcxModel *model,
                                        ccx_int surface_index,
                                        double pressure,
                                        ccx_int amplitude_index,
                                        int load_case, CcxError *error);
int ccx_model_add_beam_pressure(CcxModel *model, const CcxElement *element,
                                int local_axis, double magnitude,
                                CcxError *error);
int ccx_model_add_beam_pressure_case(CcxModel *model,
                                     const CcxElement *element,
                                     int local_axis, double magnitude,
                                     int load_case, CcxError *error);
int ccx_model_set_initial_temperature(CcxModel *model, ccx_int node_index,
                                      double temperature, CcxError *error);

int ccx_model_add_amplitude(CcxModel *model, const char *name,
                            ccx_int *amplitude_index, CcxError *error);
int ccx_model_add_amplitude_point(CcxModel *model, ccx_int amplitude_index,
                                  double time, double value,
                                  CcxError *error);
ccx_int ccx_model_find_amplitude(const CcxModel *model, const char *name);
double ccx_model_amplitude_value(const CcxModel *model,
                                 ccx_int amplitude_index, double time);
double ccx_model_amplitude_value_time(const CcxModel *model,
                                      ccx_int amplitude_index,
                                      double step_time, double total_offset);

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
int ccx_model_add_mpc_definition(CcxModel *model, int kind, const char *label,
                                 const ccx_int *node_indices,
                                 ccx_int node_count, double reference_length,
                                 int jmax, ccx_int *out_index,
                                 CcxError *error);
int ccx_model_add_mpc_meanrot_definition(CcxModel *model, const char *label,
                                         const ccx_int *cloud_nodes,
                                         ccx_int cloud_count,
                                         ccx_int axis_node_index,
                                         ccx_int *out_index, CcxError *error);
int ccx_model_add_mpc_equation(CcxModel *model, const CcxMpcTerm *terms,
                               int term_count, int mpc_kind,
                               ccx_int mpc_group, ccx_int mpc_target_node,
                               CcxError *error);
int ccx_model_mpc_requires_nlgeom(const CcxModel *model);
int ccx_model_remove_equation_dof(CcxModel *model, ccx_int node_index,
                                  int dof, CcxError *error);
void ccx_model_remove_all_equations(CcxModel *model);
int ccx_model_copy_equations(const CcxModel *model,
                             CcxMpcEquation **out_equations,
                             ccx_int *out_count, CcxError *error);
void ccx_model_free_equation_snapshot(CcxMpcEquation *equations,
                                      ccx_int equation_count);
int ccx_model_add_rigid_body(CcxModel *model, const char *nset_name,
                             ccx_int ref_node_index, ccx_int rot_node_index,
                             const ccx_int *node_indices, ccx_int node_count,
                             CcxError *error);
int ccx_model_validate_rigid_bodies(const CcxModel *model, CcxError *error);
int ccx_model_add_surface(CcxModel *model, const char *name,
                          ccx_int *surface_index, CcxError *error);
int ccx_model_set_surface_type(CcxModel *model, ccx_int surface_index,
                               CcxSurfaceType type, CcxError *error);
int ccx_model_add_surface_node(CcxModel *model, ccx_int surface_index,
                               ccx_int node_index, CcxError *error);
int ccx_model_add_surface_face(CcxModel *model, ccx_int surface_index,
                               ccx_int element_index, int face,
                               const ccx_int *node_indices, int node_count,
                               CcxError *error);
ccx_int ccx_model_find_surface(const CcxModel *model, const char *name);
int ccx_model_element_face_nodes(const CcxModel *model, const CcxElement *element,
                                 int face, ccx_int *node_indices,
                                 int *node_count, CcxError *error);
int ccx_model_validate_section_print_surface(const CcxModel *model,
                                             ccx_int surface_index,
                                             CcxError *error);
int ccx_model_validate_solid_face_surface(const CcxModel *model,
                                          ccx_int surface_index,
                                          const char *context,
                                          CcxError *error);
int ccx_model_add_coupling_definition(CcxModel *model, const char *name,
                                      ccx_int ref_node_index,
                                      int distributing, CcxError *error);
int ccx_model_add_kinematic_orientation_equations(
    CcxModel *model, ccx_int ref_node_index, ccx_int surface_index,
    ccx_int orientation_index, int local_dof_mask, CcxError *error);
ccx_int ccx_model_find_distributing_coupling(const CcxModel *model,
                                             const char *name);
ccx_int ccx_model_find_distributing_coupling_by_ref(
    const CcxModel *model, ccx_int ref_node_index);
int ccx_model_add_distributing_coupling(CcxModel *model, const char *name,
                                        ccx_int ref_node_index,
                                        ccx_int surface_index,
                                        int rotational_mask,
                                        CcxError *error);
int ccx_model_add_distributing_coupling_oriented(
    CcxModel *model, const char *name, ccx_int ref_node_index,
    ccx_int surface_index, int rotational_mask, ccx_int orientation_index,
    CcxError *error);
int ccx_model_expand_distributing_load(CcxModel *model,
                                       ccx_int coupling_index, int dof,
                                       double value, ccx_int amplitude_index,
                                       int load_case, CcxError *error);
int ccx_model_validate_distributing_couplings(const CcxModel *model,
                                              CcxError *error);
int ccx_model_add_pretension_section(CcxModel *model, ccx_int surface_index,
                                     ccx_int ref_node_index,
                                     const double *normal, CcxError *error);
int ccx_model_add_beam_pretension_section(CcxModel *model,
                                          ccx_int element_index,
                                          ccx_int ref_node_index,
                                          const double *normal,
                                          CcxError *error);
ccx_int ccx_model_pretension_copy_node(const CcxModel *model,
                                       ccx_int original_node_index);
int ccx_model_validate_pretension_section(const CcxModel *model,
                                          CcxError *error);

int ccx_model_add_interaction(CcxModel *model, const char *name,
                              ccx_int *interaction_index, CcxError *error);
ccx_int ccx_model_find_interaction(const CcxModel *model, const char *name);
int ccx_model_set_surface_behavior_linear(CcxModel *model,
                                          ccx_int interaction_index,
                                          double normal_stiffness,
                                          CcxError *error);
int ccx_model_set_surface_behavior_linear_fields(
    CcxModel *model, ccx_int interaction_index, double normal_stiffness,
    double tension, int tension_given, double c0, int c0_given,
    CcxError *error);
int ccx_model_set_surface_behavior_tabular(CcxModel *model,
                                           ccx_int interaction_index,
                                           CcxError *error);
int ccx_model_add_surface_tabular_point(CcxModel *model,
                                        ccx_int interaction_index,
                                        double pressure, double overclosure,
                                        CcxError *error);
int ccx_model_set_surface_behavior_hard(CcxModel *model,
                                        ccx_int interaction_index,
                                        CcxError *error);
int ccx_model_set_surface_behavior_exponential(CcxModel *model,
                                               ccx_int interaction_index,
                                               double c0, double p0,
                                               CcxError *error);
int ccx_model_set_surface_behavior_tied(CcxModel *model,
                                        ccx_int interaction_index,
                                        CcxError *error);
int ccx_model_set_surface_behavior_tied_stiffness(CcxModel *model,
                                                  ccx_int interaction_index,
                                                  double normal_stiffness,
                                                  CcxError *error);
int ccx_model_set_contact_damping(CcxModel *model, ccx_int interaction_index,
                                  double damping,
                                  double tangent_fraction, CcxError *error);
int ccx_model_set_friction(CcxModel *model, ccx_int interaction_index,
                           double friction_coefficient,
                           double friction_stiffness, CcxError *error);
int ccx_model_add_contact_pair(CcxModel *model, ccx_int slave_surface,
                               ccx_int master_surface,
                               const char *interaction_name,
                               CcxError *error);
int ccx_model_add_contact_pair_typed(CcxModel *model, ccx_int slave_surface,
                                     ccx_int master_surface,
                                     const char *interaction_name, int type,
                                     int adjust_mode, double adjust_value,
                                     const char *adjust_nset, CcxError *error);
int ccx_model_set_contact_clearance(CcxModel *model, ccx_int slave_surface,
                                    ccx_int master_surface, double clearance,
                                    CcxError *error);
int ccx_model_add_tie(CcxModel *model, const char *name,
                      ccx_int slave_surface, ccx_int master_surface,
                      double position_tolerance, int adjust, CcxError *error);
ccx_int ccx_model_find_tie(const CcxModel *model, const char *name);
int ccx_model_add_gap_conductance_point(CcxModel *model,
                                        ccx_int interaction_index,
                                        double conductance, double pressure,
                                        double temperature, CcxError *error);
double ccx_model_eval_gap_conductance(
    const CcxSurfaceInteraction *interaction, double pressure,
    double temperature, CcxError *error);

#endif
