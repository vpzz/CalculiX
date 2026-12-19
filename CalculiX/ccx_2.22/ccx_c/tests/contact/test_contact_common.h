/*
 * contact 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_CONTACT_COMMON_H
#define TEST_CONTACT_COMMON_H

#include "analysis.h"
#include "contact.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CT_REQUIRE(condition, message)                                       \
    do {                                                                      \
        ++g_ct_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_ct_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define CT_CHECK(condition, message)                                         \
    do {                                                                      \
        ++g_ct_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_ct_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 两个共面立方体算例的节点和公共集合。 */
#define CT_STACK_PREFIX \
    "*NODE\n" \
    "1,0,0,0\n2,1,0,0\n3,1,1,0\n4,0,1,0\n" \
    "5,0,0,1\n6,1,0,1\n7,1,1,1\n8,0,1,1\n" \
    "9,0,0,1\n10,1,0,1\n11,1,1,1\n12,0,1,1\n" \
    "13,0,0,2\n14,1,0,2\n15,1,1,2\n16,0,1,2\n" \
    "*NSET,NSET=NBASE\n1,2,3,4\n" \
    "*NSET,NSET=NSLAV\n9,10,11,12\n" \
    "*NSET,NSET=NSIDE\n5,6,7,8,9,10,11,12,13,14,15,16\n" \
    "*NSET,NSET=NTOP\n13,14,15,16\n" \
    "*NSET,NSET=NBOTALL\n1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=NTOPCUBE\n9,10,11,12,13,14,15,16\n"

/* 单材料两单元公共连接块。 */
#define CT_ELEMENTS \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n" \
    "1,1,2,3,4,5,6,7,8\n" \
    "2,9,10,11,12,13,14,15,16\n"

#define CT_PROPERTIES \
    "*MATERIAL,NAME=M\n*ELASTIC\n1000.,0.3\n" \
    "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"

#define CT_BOUNDARY_STACK "*BOUNDARY\nNBASE,1,3\nNSIDE,1,2\n"

#define CT_CONTACT_NORMAL \
    "*SURFACE,NAME=SMAST\n1,S2\n" \
    "*SURFACE,NAME=SSLAV,TYPE=NODE\nNSLAV\n" \
    "*CONTACT PAIR,INTERACTION=SI1,TYPE=NODE TO SURFACE\nSSLAV,SMAST\n" \
    "*SURFACE INTERACTION,NAME=SI1\n" \
    "*SURFACE BEHAVIOR,PRESSURE-OVERCLOSURE=LINEAR\n1000000.\n"

/* 双立方体三维节点从面按旧程序外部面约定：每个角节点相邻三个外部
 * 单元面（底面与两个侧面），各分配面面积的 1/4，代表面积 0.75，
 * 四个从节点总面积 3；平面应变等效模量用于串联压缩解析。 */
#define CT_STACK_NODE_AREA 0.75
#define CT_STACK_TOTAL_AREA 3.0
#define CT_STACK_EFF_MODULUS (1000.0 * 0.7 / (1.3 * 0.4))

/*
 * 接触装配测试回调收集器。
 * dof_count 为整体自由度数；force 累加节点力；tangent 累加行优先切线条目。
 */
typedef struct CtLawSink {
    ccx_int dof_count;                  /* 整体自由度数。 */
    double *force;                      /* 节点力累加数组。 */
    double *tangent;                    /* 行优先切线累加数组。 */
} CtLawSink;

/* 当前测试累计检查数和失败数。 */
extern int g_ct_checks;
extern int g_ct_failures;
extern const char *g_ct_workdir;

int build_stack_case(char *buffer, size_t size, const char *elements, const char *boundary, const char *properties, const char *contact, const char *step_options, const char *increment, const char *loads);
int file_contains(const char *path, const char *needle);
int parse_frd_contact_line(const char *line, long long *node_id, double values[6]);
int frd_contact_row(const char *path, ccx_int node_id, double values[6]);
int count_frd_contact_rows(const char *path);
int parse_dat_contact_line(const char *line, long long *node_id, double values[3]);
int dat_contact_lookup(const char *path, const char *header, ccx_int node_id, double values[3], int find_row);
void ct_law_force_sink(void *context, ccx_int dof, double value);
void ct_law_entry_sink(void *context, ccx_int row, ccx_int col, double value);
int ct_build_contact_workspace(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxContactWorkspace *workspace, CcxError *error);
int ct_assemble_at_gap(CcxContactWorkspace *workspace, ccx_int slave_index, double gap, double *force, double *tangent, CcxError *error);
int parse_contact_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_contact_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
void expect_parse_error(const char *name, const char *text, const char *token, const char *message);
void expect_analysis_error(const char *name, const char *text, const char *token, const char *message);
void expect_behavior_error(const char *name, const char *contact, const char *token, const char *message);
void test_contact_parser(void);
double vector_length(const double vector[3]);
void test_contact_projection_and_friction(void);
void check_all_contact_active(const CcxStaticResult *result, const char *message);
void test_contact_normal_block(void);
void test_contact_hard_block(void);
void test_contact_exponential_block(void);
void test_contact_friction_block(void);
void test_tie_block(void);
void test_tie_adjust_block(void);
void test_contact_nlgeom_block(void);
void test_contact_plastic_block(void);
void test_contact_clearance_and_tied_parser(void);
void test_contact_clearance_block(void);
void test_contact_tied_block(void);
void test_contact_behavior_fields_parser(void);
void test_contact_tabular_law(void);
void test_contact_linear_fields_law(void);
void test_contact_tabular_block(void);
void test_contact_linear_fields_block(void);
void test_contact_tabular_unloading(void);
void expect_contact_output_error(const char *name, const char *step_text, const char *token, const char *message);
void test_contact_output_parser(void);
void test_contact_output_blocks(void);
void test_contact_output_inactive_and_filters(void);
void test_contact_output_friction_sliding(void);
void test_contact_energy_laws_workspace(void);
void test_contact_cels_cnum_linear_stats(void);
void test_contact_cels_friction_forces(void);
void test_contact_cels_force_filters(void);
void test_contact_cels_inactive_and_tied(void);
void test_contact_totals_yes_dat(void);
void test_contact_totals_only_dat(void);
void test_contact_totals_filters_zero_and_inactive(void);
void test_contact_file_cels_frd(void);
void test_contact_2d_parser_and_areas(void);
void test_contact_2d_rejections(void);
void test_contact_2d_blocks(void);
void test_contact_2d_sliding_gap_output(void);
void test_contact_2d_nlgeom_validation(void);
void test_contact_2d_nlgeom_tilted_compression(void);
void test_contact_2d_nlgeom_axisym_and_small_load(void);
void test_contact_2d_nlgeom_friction_and_output(void);
void test_contact_stage103_cels_frd_parity(void);
void test_contact_2d_material_validation(void);
void test_contact_2d_material_plastic_cycle_output(void);
void test_contact_2d_material_creep_jc_softening(void);
void test_contact_2d_material_plane_strain_axisym(void);
void test_contact_s2s_parser_validation(void);
void test_contact_s2s_analysis(void);
void test_contact_2d_s2s_parser_validation(void);
void test_contact_2d_s2s_plane_laws_and_output(void);
void test_contact_2d_s2s_cps8r_axisym_nlgeom(void);
void test_contact_2d_tie_parser_and_cache(void);
void test_contact_2d_tie_analytical(void);
void test_contact_2d_tie_contact_combinations(void);
void test_contact_2d_thermal_nlgeom(void);
void test_contact_stage116_area_semantics(void);
void test_contact_stage116_area_laws(void);
void test_contact_stage119_pretension_solid(void);
void test_contact_stage119_force_and_reject(void);
void test_contact_stage128_parser(void);
void test_contact_stage128_analytic(void);
void test_contact_stage128_workspace(void);
void test_contact_stage131_reference_state(void);
void test_contact_stage131_preload(void);
void test_contact_stage131_errors(void);
void test_contact_stage163_mortar_linear(void);
void test_contact_stage163_mortar_hard(void);
void test_contact_stage163_mortar_friction_output(void);
void test_contact_stage163_mortar_sliding(void);
void test_contact_stage163_mortar_nlgeom(void);
void test_contact_stage163_mortar_errors(void);

#endif /* TEST_CONTACT_COMMON_H */
