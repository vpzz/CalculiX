/*
 * structures 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_STRUCTURES_COMMON_H
#define TEST_STRUCTURES_COMMON_H

#include "analysis.h"
#include "beam.h"
#include "beam_section.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include "shell.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define STRUCT_REQUIRE(condition, message)                                    \
    do {                                                                      \
        ++g_struct_checks;                                                    \
        if (!(condition)) {                                                   \
            ++g_struct_failures;                                              \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define STRUCT_CHECK(condition, message)                                      \
    do {                                                                      \
        ++g_struct_checks;                                                    \
        if (!(condition)) {                                                   \
            ++g_struct_failures;                                              \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 当前测试累计检查数和失败数。 */
extern int g_struct_checks;
extern int g_struct_failures;
extern const char *g_struct_workdir;
/* 标准楔形单元、壳单元节点坐标表。 */
extern const double wedge6_coords[6][3];
extern const double wedge15_coords[15][3];
extern const double tri_unit_coords[6][3];
extern const double quad_unit_coords[8][3];

int parse_structure_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_structure_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
void init_test_material(CcxMaterial *material, double young, double poisson);
void test_wedge_modules(void);
void test_beam_modules(void);
void test_shell_modules(void);
void test_beam_solver(void);
void test_connection_solver(void);
void test_constraints_solver(void);
void test_shell_solver(void);
void test_wedge_solver_and_errors(void);
void test_beam_section_extended(void);
void test_thermal_extended(void);
void test_temperature_dependent_structures(void);
void test_centrifugal_structures(void);
int struct_append(char *buffer, size_t size, size_t *used, const char *format, ...);
int build_shell_strip_offset(char *buffer, size_t size, size_t *used, int elements, double length, double width, double t0, double t1, double nominal, double offset, int use_nodal, double young, double poisson, double density, double expansion);
int build_shell_strip(char *buffer, size_t size, size_t *used, int elements, double length, double width, double t0, double t1, double nominal, int use_nodal, double young, double poisson, double density, double expansion);
double max_array_difference(const double *first, const double *second, int count);
int shell_quadratic_energy(const CcxShellGeometry *geometry, const CcxMaterial *material, const double *displacement, double *energy, CcxError *error);
void test_nodal_thickness_shell_modules(void);
void test_nodal_thickness_analytic_quad(void);
void test_nodal_thickness_overall(void);
void test_dsload_structures(void);
void shell_offset_global_transform(const CcxShellGeometry *geometry, double *G);
void shell_offset_similarity(const double *G, const double *A, double *out, int n);
void shell_offset_transpose_vector(const double *G, const double *v, double *out, int n);
double shell_offset_max_abs(const double *values, int count);
double shell_offset_quadratic(const double *A, const double *v, int n);
void test_shell_offset_modules(void);
int build_shell_offset_strip(char *buffer, size_t size, size_t *used, int elements, double length, double width, double thickness, double offset, double young, double poisson, double density, double expansion);
void test_shell_offset_overall(void);
void test_shell_variable_offset_modules(void);
int beam_offset_global_transform(const CcxBeamGeometry *geometry, const CcxSection *section, double *G, CcxError *error);
void beam_offset_cross(const double a[3], const double b[3], double out[3]);
void beam_offset_resultants(double coords[][3], int node_count, const double *global_load, double force[3], double moment[3]);
void test_beam_offset_modules(void);
int build_beam_offset_case(char *buffer, size_t size, int b32, double offset1, double offset2, const char *extra);
void test_beam_offset_overall(void);
int build_beam_pipe_box_offset_case(char *buffer, size_t size, int box, double offset1, double offset2, const char *extra);
void test_beam_pipe_box_offset_overall(void);
void test_shell_variable_offset_overall(void);
int build_rigid_cube(char *buffer, size_t size, const char *material_extra, const char *pre_rigid, const char *rigid_lines, const char *step_header, const char *step_body);
int rigid_parse_expect_error(const char *name, const char *text, int expected_code, const char *needle);
int rigid_equation_has_term(const CcxMpcEquation *equation, ccx_int node, int dof, double coefficient);
double rigid_equation_residual(const CcxModel *model, const double *disp);
const CcxMpcEquation *rigid_equation_for_dof(const CcxModel *model, ccx_int node, int dof);
int rigid_result_zero_stress(const CcxModel *model, const CcxStaticResult *result);
int build_two_bar_rigid(char *buffer, size_t size, const char *material_extra, const char *pre_rigid, const char *post_rigid, const char *step_keyword, const char *load_lines);
void test_rigid_body_input_and_equations(void);
void test_rigid_body_elset(void);
void test_rigid_body_overall(void);
void test_rigid_body_rotational_input(void);
void test_rigid_body_rotational_overall(void);
void test_kinematic_rotational_input_and_equations(void);
double kinematic_result_max_difference(const CcxStaticResult *a, const CcxStaticResult *b, ccx_int node_count, ccx_int element_count);
void test_kinematic_rotational_overall(void);
void test_mass_static_overall(void);
void test_spring_nonlinear_static_rejection(void);
void test_zero_free_linear_static(void);
void test_shell_anisotropic(void);
void test_shell_anisotropic_analytic(void);
void test_shell_anisotropic_expansion(void);
void test_shell_orientation_parser(void);
void test_shell_orientation_analytic(void);
void test_shell_orientation_distribution_thermal_modal(void);
void test_shell_orientation_cylindrical(void);
void test_shell_composite(void);
void test_shell_composite_layers(void);
void test_solid_perturbation_tangent(void);
void test_stage90_dcoup_static_and_totals(void);
void test_stage90_dcoup_overlap(void);
void test_membrane_structures(void);
void test_shell_follower_pressure_modules(void);
void test_stage107_structures_energy(void);
void test_pretension_structures_analytic(void);
void test_pretension_beam_structures_analytic(void);
void test_kinematic_orientation_structures(void);
void test_stage125_s6_shell(void);
void test_stage129_section_forces_structures(void);

#endif /* TEST_STRUCTURES_COMMON_H */
