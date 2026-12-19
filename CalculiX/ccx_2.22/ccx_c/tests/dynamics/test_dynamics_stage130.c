#include "test_dynamics_common.h"

/*
 * 阶段130 隐式动力三维节点-面接触线性化刚度与接触阻尼测试。
 */

#define S130_NODES_HEAD \
    "*NODE,NSET=NALL\n1,0.,0.,0.\n2,%.17g,0.,0.\n"
#define S130_NODES_BODY_C1                                                   \
    "3,1.,-.1,.1\n4,1.2,-.1,.1\n5,1.2,-.1,-.1\n6,1.,-.1,-.1\n"           \
    "7,1.,.1,.1\n8,1.2,.1,.1\n9,1.2,.1,-.1\n10,1.,.1,-.1\n"              \
    "11,1.,-.1,.1\n12,1.2,-.1,.1\n13,1.2,-.1,-.1\n14,1.,-.1,-.1\n"       \
    "15,1.,.1,.1\n16,1.2,.1,.1\n17,1.2,.1,-.1\n18,1.,.1,-.1\n"
#define S130_NODES_BODY_C2                                                   \
    "3,1.,-.1,.1\n4,1.2,-.1,.1\n5,1.2,-.1,-.1\n6,1.,-.1,-.1\n"           \
    "7,1.,.1,.1\n8,1.2,.1,.1\n9,1.2,.1,-.1\n10,1.,.1,-.1\n"              \
    "11,1.,-.1,.1\n12,2.,-.1,.1\n13,2.,-.1,-.1\n14,1.,-.1,-.1\n"         \
    "15,1.,.1,.1\n16,2.,.1,.1\n17,2.,.1,-.1\n18,1.,.1,-.1\n"
#define S130_MESH_BOUNDARY                                                   \
    "*ELEMENT,TYPE=SPRINGA,ELSET=ESPRING\n1,1,2\n"                       \
    "*ELEMENT,TYPE=C3D8,ELSET=EMASSA\n"                                  \
    "2,3,4,5,6,7,8,9,10\n3,11,12,13,14,15,16,17,18\n"                   \
    "*BOUNDARY\n1,1,3\n2,2,3\n"                                          \
    "*NSET,NSET=NMASSA,GENERATE\n3,10\n"                                 \
    "*NSET,NSET=NCONTACT,GENERATE\n11,18\n"                              \
    "*BOUNDARY\nNMASSA,2,3\nNCONTACT,1,3\n"                              \
    "*SPRING,ELSET=ESPRING\n10.\n"
#define S130_TAIL                                                            \
    "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,.3\n*DENSITY\n7.8E-9\n"       \
    "*SOLID SECTION,ELSET=EMASSA,MATERIAL=EL\n"                           \
    "*EQUATION\n2\n3,1,1.,2,1,-1.\n*EQUATION\n2\n4,1,1.,2,1,-1.\n"       \
    "*EQUATION\n2\n5,1,1.,2,1,-1.\n*EQUATION\n2\n6,1,1.,2,1,-1.\n"       \
    "*EQUATION\n2\n7,1,1.,2,1,-1.\n*EQUATION\n2\n8,1,1.,2,1,-1.\n"       \
    "*EQUATION\n2\n9,1,1.,2,1,-1.\n*EQUATION\n2\n10,1,1.,2,1,-1.\n"
#define S130_DYN_STEP                                                        \
    "*STEP,INC=400\n*DYNAMIC,DIRECT\n1.e-7,1.e-5\n"                      \
    "*CLOAD\n4,1,1.\n5,1,1.\n8,1,1.\n9,1,1.\n"                           \
    "*NODE PRINT,NSET=NALL,FREQUENCY=10\nU\n"                             \
    "*NODE PRINT,NSET=NALL,FREQUENCY=10\nV\n*END STEP\n"
#define S130_PAIR_N2S                                                        \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nDEP,INDEP\n"
#define S130_BEHAVIOR_EXT                                                   \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e-10,1.e-12\n"

/*
 * 接触动力对照算例参数：输入几何、主面从节点坐标、接触行为与阻尼块、
 * 等效无接触弹簧/阻尼系数及比较容差。
 */
typedef struct Stage130Case {
    const char *name;
    int geometry;
    double slave_x;
    const char *behavior;
    const char *damping;
    double spring;
    double dashpot;
    double rel_tol;
    double abs_tol;
    const char *description;
} Stage130Case;

static const Stage130Case s130_cases[] = {
    {"stage130_normal_damp", 1, 1.0, S130_BEHAVIOR_EXT,
     "*CONTACT DAMPING\n2.5e-4\n", 10.0, 1.0e-5, 1.0e-6, 1.0e-10,
     "法向接触阻尼 area*c=1e-5 应与等效 DASHPOTA 响应一致"},
    {"stage130_tangent_damp", 2, 1.1, S130_BEHAVIOR_EXT,
     "*CONTACT DAMPING,TANGENTFRACTION=1.\n5.e-5\n", 10.0, 1.0e-5, 1.0e-6,
     1.0e-10, "切向接触阻尼 area*c*tf=1e-5 应与等效 DASHPOTA 响应一致"},
    {"stage130_zero_tangent", 2, 1.1, S130_BEHAVIOR_EXT,
     "*CONTACT DAMPING,TANGENTFRACTION=0.\n5.e-5\n", 10.0, 0.0, 1.0e-6,
     1.0e-9, "TANGENTFRACTION=0 不应产生切向阻尼"},
    {"stage130_separated", 1, 0.99,
     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e5\n",
     "*CONTACT DAMPING\n0.\n", 10.0, 0.0, 1.0e-6, 1.0e-10,
     "分离从节点应无接触刚度和阻尼贡献"},
    {"stage130_linear_k", 1, 1.0,
     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e5\n",
     "*CONTACT DAMPING\n0.\n", 4010.0, 0.0, 1.0e-6, 1.0e-12,
     "线性接触切线面积刚度应等效于并联弹簧"},
    {"stage130_linear_ext_k", 1, 1.0,
     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1.e5,1.e3\n",
     "*CONTACT DAMPING\n0.\n", 2010.0, 0.0, 1.0e-6, 1.0e-12,
     "零间隙线性扩展切线刚度应等效于并联弹簧"},
    {"stage130_exp_k", 1, 1.0,
     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=EXPONENTIAL\n0.01,100.\n",
     "*CONTACT DAMPING\n0.\n", 1852.0680744, 0.0, 1.0e-6, 1.0e-12,
     "指数接触零间隙切线刚度应等效于并联弹簧"},
    {"stage130_tabular_k", 1, 1.0,
     "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TABULAR\n0.,0.\n100.,0.01\n",
     "*CONTACT DAMPING\n0.\n", 410.0, 0.0, 1.0e-6, 1.0e-12,
     "表格接触零过盈斜率刚度应等效于并联弹簧"}};

/*
 * 构造三维接触动力模型输入文本。
 * buffer、size：输出缓冲区与大小；geometry：1 为主面 S6（法向 x），
 * 2 为主面 S1（法向 y，面积 0.2）；slave_x：geometry=1 的从节点 x 坐标；
 * pair_block：接触对或绑定定义；behavior、damping：相互作用行为与阻尼块；
 * step_block：分析步块。返回值：成功返回 1，缓冲区不足返回 0。
 */
static int stage130_contact_text(char *buffer, size_t size, int geometry,
                                 double slave_x, const char *pair_block,
                                 const char *behavior, const char *damping,
                                 const char *step_block)
{
    int length;

    if (geometry == 1) {
        length = snprintf(
            buffer, size,
            S130_NODES_HEAD S130_NODES_BODY_C1 S130_MESH_BOUNDARY
            "*SURFACE,NAME=INDEP\n3,S6\n*SURFACE,NAME=DEP,TYPE=NODE\n2\n%s"
            "*SURFACE INTERACTION,NAME=SI1\n%s%s" S130_TAIL "%s",
            slave_x, pair_block, behavior, damping, step_block);
    } else {
        length = snprintf(
            buffer, size,
            S130_NODES_HEAD S130_NODES_BODY_C2 S130_MESH_BOUNDARY
            "*SURFACE,NAME=INDEP\n3,S1\n*SURFACE,NAME=DEP,TYPE=NODE\n2\n%s"
            "*SURFACE INTERACTION,NAME=SI1\n%s%s" S130_TAIL "%s",
            1.1, pair_block, behavior, damping, step_block);
    }
    return length >= 0 && (size_t)length < size;
}

/*
 * 构造无接触等效单自由度弹簧-质量-阻尼器输入文本。
 * buffer、size：输出缓冲区与大小；spring：SPRINGA 刚度；dashpot：DASHPOTA
 * 阻尼系数（不大于零时不定义阻尼器）；step_block：分析步块。
 * 返回值：成功返回 1，缓冲区不足返回 0。
 */
static int stage130_bare_text(char *buffer, size_t size, double spring,
                              double dashpot, const char *step_block)
{
    char dash_text[256];
    int length;

    dash_text[0] = '\0';
    if (dashpot > 0.0) {
        snprintf(dash_text, sizeof(dash_text),
                 "*ELEMENT,TYPE=DASHPOTA,ELSET=EDASH\n3,1,2\n"
                 "*DASHPOT,ELSET=EDASH\n%.17g\n", dashpot);
    }
    length = snprintf(
        buffer, size,
        "*NODE,NSET=NALL\n1,0.,0.,0.\n2,1.,0.,0.\n"
        "3,1.,-.1,.1\n4,1.2,-.1,.1\n5,1.2,-.1,-.1\n6,1.,-.1,-.1\n"
        "7,1.,.1,.1\n8,1.2,.1,.1\n9,1.2,.1,-.1\n10,1.,.1,-.1\n"
        "*ELEMENT,TYPE=SPRINGA,ELSET=ESPRING\n1,1,2\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EMASSA\n2,3,4,5,6,7,8,9,10\n%s"
        "*BOUNDARY\n1,1,3\n2,2,3\n*NSET,NSET=NMASSA,GENERATE\n3,10\n"
        "*BOUNDARY\nNMASSA,2,3\n*SPRING,ELSET=ESPRING\n%.17g\n" S130_TAIL
        "%s",
        dash_text, spring, step_block);
    return length >= 0 && (size_t)length < size;
}

/*
 * 运行两个动力输入文本并比较前 compared_nodes 个节点的全部位移/速度快照。
 * name：算例前缀；text_a、text_b：两个输入文本；compared_nodes：比较节点数；
 * rel_tol、abs_tol：容差；description：断言说明。
 */
static void stage130_compare_models(const char *name, const char *text_a,
                                    const char *text_b, int compared_nodes,
                                    double rel_tol, double abs_tol,
                                    const char *description)
{
    CcxModel model_a;
    CcxModel model_b;
    CcxAnalysisSpec spec_a;
    CcxAnalysisSpec spec_b;
    CcxStaticResult result_a;
    CcxStaticResult result_b;
    CcxError error;
    char file_a[256];
    char file_b[256];
    double max_diff = 0.0;
    double max_scale = 0.0;
    int status_a;
    int status_b;
    int ok = 1;
    ccx_int snapshot;
    int node;
    int component;

    snprintf(file_a, sizeof(file_a), "%s_a.inp", name);
    snprintf(file_b, sizeof(file_b), "%s_b.inp", name);
    ccx_model_init(&model_b);
    ccx_analysis_spec_init(&spec_b);
    ccx_static_result_init(&result_b);
    status_a = run_dyn_case(file_a, text_a, &model_a, &spec_a, &result_a,
                            &error);
    if (status_a == CCX_OK) {
        status_b = run_dyn_case(file_b, text_b, &model_b, &spec_b,
                                &result_b, &error);
    } else {
        status_b = status_a;
    }
    if (status_a != CCX_OK || status_b != CCX_OK) {
        DYN_CHECK(0, error.message);
        goto cleanup;
    }
    if (result_a.dynamic_output_count != result_b.dynamic_output_count ||
        result_a.dynamic_displacements == NULL ||
        result_b.dynamic_displacements == NULL ||
        result_a.dynamic_velocities == NULL ||
        result_b.dynamic_velocities == NULL) {
        ok = 0;
    }
    for (snapshot = 0; ok && snapshot < result_a.dynamic_output_count;
         ++snapshot) {
        for (node = 0; node < compared_nodes; ++node) {
            for (component = 0; component < 6; ++component) {
                size_t index_a =
                    ((size_t)snapshot * (size_t)model_a.node_count +
                     (size_t)node) * 6 + (size_t)component;
                size_t index_b =
                    ((size_t)snapshot * (size_t)model_b.node_count +
                     (size_t)node) * 6 + (size_t)component;
                double pairs[4];
                int p;

                pairs[0] = result_a.dynamic_displacements[index_a];
                pairs[1] = result_b.dynamic_displacements[index_b];
                pairs[2] = result_a.dynamic_velocities[index_a];
                pairs[3] = result_b.dynamic_velocities[index_b];
                for (p = 0; p < 4; p += 2) {
                    double diff = fabs(pairs[p] - pairs[p + 1]);
                    double scale = fabs(pairs[p]) > fabs(pairs[p + 1])
                                       ? fabs(pairs[p])
                                       : fabs(pairs[p + 1]);
                    if (diff > max_diff) {
                        max_diff = diff;
                    }
                    if (scale > max_scale) {
                        max_scale = scale;
                    }
                }
            }
        }
    }
    DYN_CHECK(ok, description);
    if (ok) {
        DYN_CHECK(max_diff <= abs_tol + rel_tol * max_scale, description);
    }
cleanup:
    ccx_static_result_free(&result_b);
    ccx_analysis_spec_free(&spec_b);
    ccx_model_free(&model_b);
    ccx_static_result_free(&result_a);
    ccx_analysis_spec_free(&spec_a);
    ccx_model_free(&model_a);
}

/*
 * 运行动力输入文本并断言失败且错误信息包含指定文本。
 * name：文件名；text：输入文本；needle：期望错误片段；description：说明。
 */
static void stage130_expect_error(const char *name, const char *text,
                                  const char *needle,
                                  const char *description)
{
    CcxModel model;
    CcxAnalysisSpec spec;
    CcxStaticResult result;
    CcxError error;
    int status;

    status = run_dyn_case(name, text, &model, &spec, &result, &error);
    DYN_CHECK(status != CCX_OK && strstr(error.message, needle) != NULL,
              description);
    ccx_static_result_free(&result);
    ccx_analysis_spec_free(&spec);
    ccx_model_free(&model);
}

/*
 * 构造并运行指定接触组合动力输入，断言错误信息包含 needle。
 * name：文件名；geometry、slave_x、behavior、damping、step_block 含义同
 * stage130_contact_text；pair_block：接触对或绑定块；needle：错误片段；
 * description：断言说明。
 */
static void stage130_expect_contact_error(const char *name, int geometry,
                                          double slave_x,
                                          const char *pair_block,
                                          const char *behavior,
                                          const char *damping,
                                          const char *step_block,
                                          const char *needle,
                                          const char *description)
{
    char text[16384];

    if (!stage130_contact_text(text, sizeof(text), geometry, slave_x,
                               pair_block, behavior, damping, step_block)) {
        DYN_CHECK(0, "构造接触错误输入失败");
        return;
    }
    stage130_expect_error(name, text, needle, description);
}

/*
 * 运行表中 start 起 count 个接触与等效无接触模型的动力响应比较。
 * start、count：算例表起止范围；每例构造接触与等效输入并比较快照。
 */
static void stage130_run_case_range(int start, int count)
{
    int index;

    for (index = start; index < start + count; ++index) {
        const Stage130Case *item = &s130_cases[index];
        char contact[16384];
        char bare[8192];

        DYN_REQUIRE(stage130_contact_text(
                        contact, sizeof(contact), item->geometry,
                        item->slave_x, S130_PAIR_N2S, item->behavior,
                        item->damping, S130_DYN_STEP),
                    "构造接触动力输入失败");
        DYN_REQUIRE(stage130_bare_text(bare, sizeof(bare), item->spring,
                                       item->dashpot, S130_DYN_STEP),
                    "构造等效无接触输入失败");
        stage130_compare_models(item->name, contact, bare, 10, item->rel_tol,
                                item->abs_tol, item->description);
    }
}

/* 检查前 4 组法向/切向阻尼、零切向比例与分离状态响应。 */
void test_stage130_contact_damping_response(void)
{
    stage130_run_case_range(0, 4);
}

/* 检查后 4 组线性/线性扩展/指数/表格切线刚度与 c=0 无阻尼退化。 */
void test_stage130_contact_stiffness_laws(void)
{
    stage130_run_case_range(4, 4);
}

/* 检查静力接触中定义 *CONTACT DAMPING 可正常求解且无阻尼效应。 */
void test_stage130_static_contact_damping_ignored(void)
{
    static const char *const static_prefix =
        "*NODE,NSET=NALL\n"
        "3,0.8,-.1,.1\n4,1.,-.1,.1\n5,1.,-.1,-.1\n6,0.8,-.1,-.1\n"
        "7,0.8,.1,.1\n8,1.,.1,.1\n9,1.,.1,-.1\n10,0.8,.1,-.1\n"
        "11,1.,-.1,.1\n12,1.2,-.1,.1\n13,1.2,-.1,-.1\n14,1.,-.1,-.1\n"
        "15,1.,.1,.1\n16,1.2,.1,.1\n17,1.2,.1,-.1\n18,1.,.1,-.1\n"
        "*ELEMENT,TYPE=C3D8,ELSET=EMASSA\n"
        "2,3,4,5,6,7,8,9,10\n3,11,12,13,14,15,16,17,18\n"
        "*NSET,NSET=NFIXM\n11,12,13,14,15,16,17,18\n"
        "*NSET,NSET=NMASSA,GENERATE\n3,10\n"
        "*NSET,NSET=NSLAV\n4,5,8,9\n"
        "*BOUNDARY\nNFIXM,1,3\nNMASSA,2,3\n"
        "*SURFACE,NAME=INDEP\n3,S6\n"
        "*SURFACE,NAME=DEP,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nDEP,INDEP\n"
        "*MATERIAL,NAME=EL\n*ELASTIC\n210000.,.3\n"
        "*SOLID SECTION,ELSET=EMASSA,MATERIAL=EL\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n100000.\n";
    static const char *const static_step =
        "*STEP\n*STATIC\n0.1,1.\n*CLOAD\n3,1,1.\n6,1,1.\n7,1,1.\n"
        "10,1,1.\n*END STEP\n";
    char text_damped[16384];
    char text_plain[16384];
    CcxModel model_a;
    CcxModel model_b;
    CcxAnalysisSpec spec_a;
    CcxAnalysisSpec spec_b;
    CcxStaticResult result_a;
    CcxStaticResult result_b;
    CcxError error;
    int status;
    double max_diff = 0.0;
    size_t i;

    DYN_REQUIRE(snprintf(text_damped, sizeof(text_damped),
                         "%s*CONTACT DAMPING\n1.e-3\n%s", static_prefix,
                         static_step) > 0,
                "构造静力接触阻尼输入失败");
    DYN_REQUIRE(snprintf(text_plain, sizeof(text_plain),
                         "%s*CONTACT DAMPING\n0.\n%s", static_prefix,
                         static_step) > 0,
                "构造静力无阻尼接触输入失败");
    ccx_error_init(&error);
    ccx_model_init(&model_a);
    ccx_analysis_spec_init(&spec_a);
    ccx_static_result_init(&result_a);
    status = parse_dyn_case("stage130_static_damped.inp", text_damped,
                            &model_a, &spec_a, &error);
    if (status == CCX_OK) {
        status = ccx_analyze_static(&model_a, &spec_a, &result_a, &error);
    }
    DYN_CHECK(status == CCX_OK, error.message);
    if (status == CCX_OK) {
        ccx_error_init(&error);
        ccx_model_init(&model_b);
        ccx_analysis_spec_init(&spec_b);
        ccx_static_result_init(&result_b);
        status = parse_dyn_case("stage130_static_plain.inp", text_plain,
                                &model_b, &spec_b, &error);
        if (status == CCX_OK) {
            status = ccx_analyze_static(&model_b, &spec_b, &result_b, &error);
        }
        DYN_CHECK(status == CCX_OK, error.message);
        if (status == CCX_OK && result_a.displacements != NULL &&
            result_b.displacements != NULL) {
            for (i = 0; i < (size_t)model_a.node_count * 3; ++i) {
                double diff = fabs(result_a.displacements[i] -
                                   result_b.displacements[i]);
                if (diff > max_diff) {
                    max_diff = diff;
                }
            }
            DYN_CHECK(max_diff < 1.0e-12,
                      "静力接触分析中 *CONTACT DAMPING 不应改变结果");
        } else {
            DYN_CHECK(0, "静力接触阻尼对照求解失败");
        }
        ccx_static_result_free(&result_b);
        ccx_analysis_spec_free(&spec_b);
        ccx_model_free(&model_b);
    }
    ccx_static_result_free(&result_a);
    ccx_analysis_spec_free(&spec_a);
    ccx_model_free(&model_a);
}

/* 检查显式动力、二维、面面、TIED、*TIE、摩擦和预载组合的明确报错。 */
void test_stage130_contact_damping_errors(void)
{
    static const char *const explicit_step =
        "*STEP\n*DYNAMIC,EXPLICIT\n1.e-7,1.e-5\n*CLOAD\n4,1,1.\n*END STEP\n";
    static const char *const s2s_pair =
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=SURFACE TO SURFACE\n"
        "DEP,INDEP\n";
    static const char *const tie_pair = "*TIE,NAME=T1\nDEP,INDEP\n";
    static const char *const preload_step =
        "*STEP\n*STATIC\n0.1,1.\n*CLOAD\n4,1,1.\n*END STEP\n"
        "*STEP\n*DYNAMIC,DIRECT\n1.e-7,1.e-5\n*END STEP\n";
    static const char *const planar_contact =
        "*NODE\n1,0,0\n2,1,0\n3,1,1\n4,0,1\n5,0,1\n6,1,1\n7,1,2\n8,0,2\n"
        "*ELEMENT,TYPE=CPE4,ELSET=EALL\n1,1,2,3,4\n2,5,6,7,8\n"
        "*NSET,NSET=NSLAV\n5,6\n"
        "*SURFACE,NAME=SMAST\n1,S3\n"
        "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n"
        "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n"
        "*SURFACE INTERACTION,NAME=SI1\n"
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"
        "*CONTACT DAMPING\n1.e-5\n"
        "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n*DENSITY\n1.e-9\n"
        "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"
        "*BOUNDARY\n1,1,2\n2,1,2\n3,1,1\n4,1,1\n5,1,1\n6,1,1\n"
        "7,1,1\n8,1,1\n"
        "*STEP\n*DYNAMIC,DIRECT\n1.e-5,1.e-4\n*CLOAD\n7,2,1.\n*END STEP\n";

    stage130_expect_contact_error(
        "stage130_explicit.inp", 1, 1.0, S130_PAIR_N2S, S130_BEHAVIOR_EXT,
        "", explicit_step, "TYPE=ELEMENT",
        "显式动力节点面罚接触应拒绝 TYPE=NODE 从面");
    stage130_expect_contact_error(
        "stage130_s2s.inp", 1, 1.0, s2s_pair, S130_BEHAVIOR_EXT, "",
        S130_DYN_STEP, "SURFACE TO SURFACE", "动力面面接触应明确拒绝");
    stage130_expect_contact_error(
        "stage130_tied.inp", 1, 1.0, S130_PAIR_N2S,
        "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=TIED\n", "", S130_DYN_STEP,
        "TIED", "动力 TIED 接触应明确拒绝");
    stage130_expect_contact_error(
        "stage130_tie.inp", 1, 1.0, tie_pair, S130_BEHAVIOR_EXT, "",
        S130_DYN_STEP, "*TIE", "动力 *TIE 绑定应明确拒绝");
    stage130_expect_contact_error(
        "stage130_friction.inp", 1, 1.0, S130_PAIR_N2S, S130_BEHAVIOR_EXT,
        "*FRICTION\n0.5\n", S130_DYN_STEP, "*FRICTION",
        "动力接触摩擦应明确拒绝");
    stage130_expect_contact_error(
        "stage130_preload.inp", 1, 1.0, S130_PAIR_N2S, S130_BEHAVIOR_EXT,
        "", preload_step, "接触或绑定静力步",
        "含接触的静力预载动力组合应明确拒绝");
    stage130_expect_error("stage130_2d.inp", planar_contact,
                          "二维或轴对称", "二维实体接触动力应明确拒绝");
}
