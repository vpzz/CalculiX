#ifndef CCX_C_CONTACT_H
#define CCX_C_CONTACT_H

#include "model.h"

#define CCX_CONTACT_MAX_FACE_NODES 8
#define CCX_CONTACT_MAX_LOCAL_NODES (CCX_CONTACT_MAX_FACE_NODES + 1)
#define CCX_CONTACT_LOCAL_DOFS (CCX_CONTACT_MAX_LOCAL_NODES * 3)

struct CcxStaticResult;

/*
 * 空间点到主面的最近投影结果。
 * point 为投影点，normal 为朝外单位法向，distance 为点到投影点距离；
 * weights 为主面各节点插值权重，face_index 为主面内部面记录索引。
 */
typedef struct CcxContactProjection {
    ccx_int face_index;                 /* 主面内部单元面记录索引。 */
    double xi;                          /* 面自然坐标 xi。 */
    double eta;                         /* 面自然坐标 eta。 */
    double point[3];                    /* 最近投影点整体坐标。 */
    double normal[3];                   /* 主面朝外单位法向。 */
    double tangent1[3];                 /* 投影点局部切向基第一向量。 */
    double tangent2[3];                 /* 投影点局部切向基第二向量。 */
    double distance;                    /* 点与投影点之间的距离。 */
    int master_node_count;              /* 主面节点数量。 */
    ccx_int master_nodes[CCX_CONTACT_MAX_FACE_NODES]; /* 主面节点索引。 */
    double weights[CCX_CONTACT_MAX_FACE_NODES];       /* 形函数权重。 */
} CcxContactProjection;

/*
 * 单个从节点的接触状态。
 * traction 为从节点处的物理切向接触应力；relative_displacement 为
 * 上一提交状态的从节点相对主面插值位移，用于增量摩擦更新。
 */
typedef struct CcxContactNodeState {
    int active;                         /* 1 表示从节点接触激活。 */
    int stick;                          /* 1 表示粘着或无摩擦。 */
    ccx_int face_index;                 /* 最近主面内部面记录索引。 */
    double xi;                          /* 主面投影自然坐标 xi。 */
    double eta;                         /* 主面投影自然坐标 eta。 */
    double gap;                         /* 当前法向间隙，负值为过盈。 */
    double normal[3];                   /* 接触主面朝外单位法向。 */
    double tangent1[3];                 /* 投影点局部切向基第一向量。 */
    double tangent2[3];                 /* 投影点局部切向基第二向量。 */
    double pressure;                    /* 法向接触压力。 */
    double traction[3];                 /* 物理切向接触应力向量。 */
    double local_traction[2];           /* 切向接触应力在局部切向基下的分量。 */
    double local_relative[2];           /* 相对位移在局部切向基下的分量。 */
    double slip;                        /* 累计滑移量。 */
    double relative_displacement[3];    /* 已提交相对位移向量（MORTAR 为双基切向相对位移）。 */
    double mortar_traction[3];          /* MORTAR 内部双基切向牵引向量（已提交/试验）。 */
    double slave_area;                  /* 从节点代表面积。 */
    double contact_energy;              /* 当前激活法向接触弹簧能量（面积积分）。 */
} CcxContactNodeState;

/*
 * 面面接触单个从面积分片（接触弹簧）几何与状态。
 * slave_nodes/slave_weights 为从面节点及该积分点处形函数值；
 * natural_r/natural_s 为从面自然坐标；weight_factor 为相对参考自然域的
 * 积分权重（与当前面雅可比相乘得到接触面积）；gap_shift 为 *CLEARANCE 或
 * ADJUST 引入的初始间隙平移；committed/trial 为积分片接触状态。
 */
typedef struct CcxContactPatch {
    ccx_int slave_element_index;        /* 从面所属单元数组索引。 */
    int slave_face;                     /* 从面面编号。 */
    int node_count;                     /* 从面节点数量。 */
    ccx_int slave_nodes[CCX_CONTACT_MAX_FACE_NODES]; /* 从面节点数组索引。 */
    double slave_weights[CCX_CONTACT_MAX_FACE_NODES]; /* 积分点从面形函数值。 */
    double natural_r;                   /* 从面自然坐标 r。 */
    double natural_s;                   /* 从面自然坐标 s。 */
    double weight_factor;               /* 相对参考自然域的积分权重。 */
    double gap_shift;                   /* 附加到原始间隙的初始调整量。 */
    double ramp_start_gap;              /* 接触对 ADD 激活步起始法向间隙。 */
    CcxContactNodeState committed;      /* 已提交积分片接触状态。 */
    CcxContactNodeState trial;          /* 当前试验积分片接触状态。 */
} CcxContactPatch;

/*
 * 接触对求解缓存。
 * 拥有从节点列表、积分片数组、已提交与试验状态数组；面与相互作用参数
 * 只读引用模型。
 */
typedef struct CcxContactPairCache {
    const CcxContactPair *pair;         /* 模型中的接触对，只读引用。 */
    const CcxSurface *slave_surface;    /* 从面，只读引用。 */
    const CcxSurface *master_surface;   /* 主面，只读引用。 */
    const CcxSurfaceInteraction *interaction; /* 相互作用，只读引用。 */
    int tied;                           /* 1 表示 TIED 接触对，按绑定罚函数约束求解。 */
    int tied_patch;                     /* 1 表示带指定罚刚度的 TIED 面面接触补丁。 */
    int dimension2;                     /* 1 表示二维平面/轴对称实体线边接触。 */
    int axisymmetric;                   /* 1 表示二维接触采用轴对称 2*pi*r 测度。 */
    int surface_to_surface;             /* 1 表示 TYPE=SURFACE TO SURFACE 面面接触。 */
    ccx_int patch_count;                /* 面面接触积分片数量。 */
    CcxContactPatch *patches;           /* 面面接触积分片数组，由缓存拥有。 */
    ccx_int slave_count;                /* 从节点数量。 */
    ccx_int *slave_nodes;               /* 从节点数组索引。 */
    double *slave_areas;                /* 每个从节点的代表面积。 */
    double *slave_gap_shift;            /* 每个从节点的初始间隙调整量，未指定 *CLEARANCE 时为 NULL。 */
    double *slave_ramp_start_gap;       /* 每个从节点在 ADD 激活步起始的法向间隙，可空。 */
    int activation_ramp;                /* 1 表示本分析步由 MODEL CHANGE ADD 激活，间隙按步时间线性释放。 */
    int friction_enabled;               /* 是否启用摩擦。 */
    double normal_stiffness;            /* 法向罚刚度。 */
    int pressure_law;                   /* 0 线性既有，1 指数，2 线性扩展，3 表格。 */
    double linear_tension;              /* 线性扩展关系大间隙张拉值。 */
    double linear_c0;                   /* 线性扩展关系接触弹簧阈值系数。 */
    double linear_epsilon;              /* 线性扩展关系平滑长度 T*pi/K。 */
    const CcxContactTabularPoint *tabular_points; /* 表格点数组，只读引用模型。 */
    ccx_int tabular_count;              /* 表格点数量。 */
    double exponential_c0;              /* 指数关系 c0。 */
    double exponential_p0;              /* 指数关系 p0。 */
    double exponential_beta;            /* 指数关系衰减系数 ln(100)/c0。 */
    double friction_coefficient;        /* 摩擦系数。 */
    double friction_stiffness;          /* 切向罚刚度。 */
    int disabled;                       /* 1 表示模型变更 REMOVE 后禁用，不参与装配。 */
    ccx_int tie_index;                  /* TIED 接触对对应绑定缓存索引，无则为 -1。 */
    CcxContactNodeState *committed;     /* 已提交接触状态数组。 */
    CcxContactNodeState *trial;         /* 当前试验接触状态数组。 */
    signed char *frozen_active;         /* 冻结接触活动集：-1 未冻结，0 无单元，1 强制保留单元。 */
    double *slave_stiffness_scale;      /* 节点面显式接触每从节点刚度缩放因子，NULL 表示 1。 */
    double *patch_stiffness_scale;      /* 面面显式接触每积分片刚度缩放因子，NULL 表示 1。 */
    int mortar;                         /* 1 表示 TYPE=MORTAR 接触对。 */
    int mortar_hard;                    /* 1 表示 MORTAR 采用默认/HARD 高罚刚度法向约束。 */
    ccx_int mortar_master_count;        /* MORTAR 主面唯一节点数量。 */
    ccx_int *mortar_master_nodes;       /* MORTAR 主面唯一节点数组索引。 */
    double *mortar_a;                   /* MORTAR 位移变换 A（物理->双基）从节点×从节点稠密矩阵。 */
    double *mortar_c;                   /* MORTAR 输出变换 C（双基->标准）从节点×从节点稠密矩阵。 */
    double *mortar_b;                   /* MORTAR 耦合矩阵 B（从节点×主节点）稠密矩阵。 */
    double *mortar_d;                   /* MORTAR 对偶对角权重 d_p。 */
    double *mortar_gap_offset;          /* MORTAR 每从节点初始法向间隙与调整偏移。 */
    double *mortar_normal;              /* MORTAR 每从节点参考主面法向，长度 3*slave_count。 */
    double *mortar_tangent1;            /* MORTAR 每从节点局部切向基第一向量。 */
    double *mortar_tangent2;            /* MORTAR 每从节点局部切向基第二向量。 */
} CcxContactPairCache;

/*
 * 绑定从节点在主面上的固定投影关系。
 * 权重由参考构型投影确定，后续每个迭代按该投影施加罚函数绑定。
 */
typedef struct CcxTieAnchor {
    ccx_int slave_node;                 /* 从节点数组索引。 */
    int master_node_count;              /* 主面节点数量。 */
    ccx_int master_nodes[CCX_CONTACT_MAX_FACE_NODES]; /* 主面节点索引。 */
    double weights[CCX_CONTACT_MAX_FACE_NODES];       /* 形函数权重。 */
    double offset[3];                   /* ADJUST=YES 时主面投影点减从节点参考坐标。 */
} CcxTieAnchor;

/*
 * 单个绑定的求解缓存。
 * 锚点数组由缓存拥有，从面和主面只读引用模型。
 */
typedef struct CcxTieCache {
    const CcxTie *tie;                  /* 模型中的绑定，只读引用。 */
    const CcxSurface *slave_surface;    /* 从面，只读引用。 */
    const CcxSurface *master_surface;   /* 主面，只读引用。 */
    int dimension2;                     /* 非零表示二维平面/轴对称实体绑定。 */
    int axisymmetric;                   /* 二维绑定时非零表示轴对称面。 */
    ccx_int anchor_count;               /* 成功投影的从节点数量。 */
    CcxTieAnchor *anchors;              /* 绑定锚点数组。 */
    int disabled;                       /* 1 表示关联接触对被 REMOVE，不参与装配。 */
} CcxTieCache;

/*
 * 接触与绑定求解工作区。
 * 拥有接触对和绑定缓存；通过力与矩阵条目回调向装配层输出贡献。
 */
typedef struct CcxContactWorkspace {
    const CcxModel *model;              /* 模型，只读引用。 */
    int finite_sliding;                 /* 1 表示按当前位置更新主面几何。 */
    int symmetric_tangent;              /* 1 表示对称化接触局部切线。 */
    int use_committed_stick_state;      /* 1 表示切线按已提交粘着/滑动状态分支。 */
    int pair_count;                     /* 接触对缓存数量。 */
    CcxContactPairCache *pairs;         /* 接触对缓存数组。 */
    int tie_count;                      /* 绑定缓存数量。 */
    CcxTieCache *ties;                  /* 绑定缓存数组。 */
    double tie_stiffness;               /* 绑定罚刚度。 */
    double *u_scratch;                  /* NLGEOM 二维接触数值切线用位移暂存数组。 */
    double contact_ramp_fraction;       /* 当前分析步时间比例（0..1），用于 ADD 激活间隙释放。 */
    int freeze_slave_areas;             /* 显式罚接触增量内冻结从节点面积，1 表示跳过刷新。 */
    int explicit_penalty;               /* 1 表示显式罚接触开关：正间隙压力与切向力归零。 */
} CcxContactWorkspace;

/*
 * 单个接触对跨分析步保存的已提交接触状态。
 * slave_count/patch_count 为该对节点面或面面积分片数量；
 * slave_states 节点面从节点已提交状态数组；patch_states 面面接触各积分片
 * 已提交状态数组；两者由状态存储拥有，数量为零时指针为空。
 */
typedef struct CcxContactPairState {
    int surface_to_surface;             /* 1 表示面面接触状态。 */
    ccx_int slave_count;                /* 从节点状态数量。 */
    CcxContactNodeState *slave_states;  /* 从节点已提交状态副本。 */
    ccx_int patch_count;                /* 面面积分片状态数量。 */
    CcxContactNodeState *patch_states;  /* 面面积分片已提交状态副本。 */
} CcxContactPairState;

/*
 * 跨分析步接触状态存储。
 * 按接触对索引保存已提交接触状态，用于多步静力每步从上一分析步末状态
 * 继续；pair_count 为零表示尚未捕获状态，导入时保持零初始状态。
 */
typedef struct CcxContactStateStore {
    int pair_count;                     /* 接触对状态数量。 */
    CcxContactPairState *pairs;         /* 接触对状态数组，由存储拥有。 */
} CcxContactStateStore;

/*
 * 向整体内力向量累加一个节点平移自由度的接触或绑定贡献。
 * context：装配层上下文；global_dof：整体平移自由度索引 node*6+component；
 * value：残差内力增量。
 */
typedef void (*CcxContactForceSink)(void *context, ccx_int global_dof,
                                    double value);

/*
 * 向整体切线矩阵累加一个平移自由度条目。
 * context：装配层上下文；row_dof、col_dof：整体平移自由度索引；
 * value：切线刚度增量。
 */
typedef void (*CcxContactEntrySink)(void *context, ccx_int row_dof,
                                    ccx_int col_dof, double value);

int ccx_contact_workspace_build(CcxContactWorkspace *workspace,
                                const CcxModel *model, int finite_sliding,
                                double tie_stiffness, CcxError *error);
void ccx_contact_workspace_free(CcxContactWorkspace *workspace);
int ccx_contact_workspace_refresh_areas(CcxContactWorkspace *workspace,
                                        const double *u_global,
                                        CcxError *error);
int ccx_contact_workspace_init_stiffness_scales(
    CcxContactWorkspace *workspace, CcxError *error);
int ccx_contact_workspace_set_pair_disabled(CcxContactWorkspace *workspace,
                                            ccx_int pair_index, int disabled,
                                            CcxError *error);
int ccx_contact_workspace_prepare_pair_ramp(CcxContactWorkspace *workspace,
                                            ccx_int pair_index,
                                            const double *u_global,
                                            CcxError *error);

int ccx_contact_project_point(const CcxSurface *surface,
                              const CcxModel *model,
                              const double *u_global,
                              const double point[3],
                              CcxContactProjection *projection,
                              CcxError *error);

int ccx_contact_evaluate_node(const CcxModel *model,
                              const CcxSurface *master_surface,
                              ccx_int slave_node,
                              const double *u_global,
                              const CcxContactNodeState *committed,
                              int finite_sliding,
                              double slave_area,
                              double normal_stiffness,
                              int friction_enabled,
                              double friction_coefficient,
                              double friction_stiffness,
                              int symmetric_tangent,
                              CcxContactNodeState *trial,
                              ccx_int *local_node_count,
                              ccx_int local_nodes[CCX_CONTACT_MAX_LOCAL_NODES],
                              double force[CCX_CONTACT_MAX_LOCAL_NODES][3],
                              double tangent[CCX_CONTACT_LOCAL_DOFS]
                                             [CCX_CONTACT_LOCAL_DOFS],
                              CcxError *error);

int ccx_contact_assemble(CcxContactWorkspace *workspace,
                         const double *u_global, int tangent_needed,
                         CcxContactForceSink force_sink,
                         CcxContactEntrySink entry_sink, void *sink_context,
                         CcxError *error);
void ccx_contact_commit(CcxContactWorkspace *workspace);
int ccx_contact_fill_result(const CcxContactWorkspace *workspace,
                            struct CcxStaticResult *result, CcxError *error);
void ccx_contact_state_store_init(CcxContactStateStore *store);
void ccx_contact_state_store_free(CcxContactStateStore *store);
int ccx_contact_state_store_capture(CcxContactStateStore *store,
                                    const CcxContactWorkspace *workspace,
                                    CcxError *error);
int ccx_contact_workspace_import_state(
    CcxContactWorkspace *workspace, const CcxContactStateStore *store,
    CcxError *error);

#endif
