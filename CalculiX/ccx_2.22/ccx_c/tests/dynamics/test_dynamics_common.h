/*
 * dynamics 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_DYNAMICS_COMMON_H
#define TEST_DYNAMICS_COMMON_H

#include "analysis.h"
#include "element.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include "shell.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define DYN_REQUIRE(condition, message)                                     \
    do {                                                                    \
        ++g_dyn_checks;                                                     \
        if (!(condition)) {                                                 \
            ++g_dyn_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                         \
        }                                                                   \
    } while (0)
#define DYN_CHECK(condition, message)                                       \
    do {                                                                    \
        ++g_dyn_checks;                                                     \
        if (!(condition)) {                                                 \
            ++g_dyn_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                   \
    } while (0)

/* 当前测试累计检查数和失败数。 */
extern int g_dyn_checks;
extern int g_dyn_failures;
extern const char *g_dyn_workdir;

int append_format(char *buffer, size_t size, size_t *used, const char *format, ...);
int file_contains(const char *path, const char *needle);
int count_lines_with(const char *path, const char *needle);
int read_frd_last_block(const char *path, const char *block, const CcxModel *model, int components, double *values);
int read_dat_last_element_row(const char *path, const char *needle, int element_id, int point, int components, double *values);
int read_dat_last_nodal_block(const char *path, const char *needle, const CcxModel *model, int components, double *values);
int read_dat_last_centrifugal(const char *path, int element_id, double *omega);
int build_prescribed_static_text(char *buffer, size_t size, const char *prefix, const CcxModel *model, const double *global_u, const int *active_dofs, int active_count);
int parse_dyn_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_dyn_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
void compare_centrifugal_static_dynamic(const char *name, const char *prefix, const char *static_step, const char *dynamic_step, double tolerance, double total_force[3], double total_moment[3], const char *description);
int build_sdof_text(char *buffer, size_t size, const char *pre_step, const char *step_block);
int build_parser_text(char *buffer, size_t size, const char *step_block);
void expect_parse_error(const char *name, const char *text, const char *needle, const char *description);
void test_dynamics_parser(void);
void test_implicit_dynamics(void);
void test_dashpot_and_preload(void);
void test_explicit_dynamics(void);
void test_temperature_dependent_dynamics(void);
void test_dynamics_centrifugal_parser(void);
void test_dynamics_centrifugal_truss_response(void);
void test_dynamics_centrifugal_element_loads(void);
void test_dynamics_centrifugal_output(void);
void test_dynamics_dsload_pressure(void);
void test_axisym_reduced_dynamics(void);
void test_dynamic_output_parser_errors(void);
void test_dynamic_sdof_element_output(void);
void test_dynamic_element_print_filter(void);
void test_dynamic_element_output_consistency(void);
void test_nodal_thickness_dynamics(void);
void test_shell_offset_dynamics(void);
void test_shell_variable_offset_dynamics(void);
void test_beam_offset_dynamics(void);
void test_dynamic_temperature_output(void);
void test_dynamic_peeq_output(void);
void test_beam_pipe_box_offset_dynamics(void);
void test_rigid_body_dynamics(void);
void test_rigid_body_rotational_dynamics(void);
double kinematic_dynamic_result_difference(const CcxStaticResult *a, const CcxStaticResult *b, ccx_int node_count);
double kinematic_dynamic_result_scale(const CcxStaticResult *result, ccx_int node_count);
void test_kinematic_rotational_dynamics(void);
void test_mass_dynamics(void);
double dynamic_disp_difference(const CcxStaticResult *a, const CcxStaticResult *b, int count);
void test_anisotropic_dynamics(void);
void test_orientation_anisotropic_dynamics(void);
void test_distribution_dynamics(void);
void test_engineering_dynamics(void);
void test_cylindrical_orientation_dynamics(void);
void test_2d_anisotropic_dynamics(void);
void test_spring_nonlinear_dynamics(void);
void test_modal_dynamic(void);
void test_modal_dynamic_multistep(void);
void test_modal_dynamic_adaptive_sdof(void);
void test_modal_dynamic_timepoints_sdof(void);
void test_modal_dynamic_steady_state_sdof(void);
void test_modal_dynamic_modal_damping(void);
void test_steady_state_sdof_analytical(void);
void test_steady_state_multidof_direct(void);
void test_steady_state_equation_projection(void);
void test_steady_state_output(void);
void test_steady_state_analysis_errors(void);
void test_steady_state_structural_damping(void);
void test_steady_state_dashpot_sdof_constant(void);
void test_steady_state_dashpot_table_sdof(void);
void test_steady_state_dashpot_damping_priority(void);
void test_steady_state_dashpot_multidof_direct(void);
void test_steady_state_dashpot_equation_projection(void);
void test_steady_state_dashpot_output(void);
void test_steady_state_dashpot_errors(void);
void test_steady_state_dynamics(void);
void test_steady_complex_load_sdof(void);
void test_steady_complex_load_matrix_paths(void);
void test_steady_complex_load_multidof(void);
void test_steady_complex_load_equation_projection(void);
void test_steady_complex_load_output(void);
void test_steady_complex_load_errors(void);
void test_steady_prescribed_sdof_undamped(void);
void test_steady_prescribed_sdof_loads(void);
void test_steady_prescribed_sdof_damping(void);
void test_steady_prescribed_multidof_direct(void);
void test_steady_prescribed_equation_mpc(void);
void test_steady_prescribed_truss_beam_direct(void);
void test_steady_prescribed_output_and_errors(void);
void test_steady_frd_pdisp_phases(void);
void test_steady_frd_minimal_order(void);
void test_steady_frd_solid_components(void);
void test_steady_frd_errors_and_write_failure(void);
void test_steady_frd_filters(void);
void test_steady_phs_truss_phases(void);
void test_steady_phs_solid_components(void);
void test_steady_phs_combinations(void);
void test_steady_phs_errors_and_write_failure(void);
void test_steady_base_motion_sdof_displacement(void);
void test_steady_base_motion_sdof_acceleration(void);
void test_steady_base_motion_sdof_damping(void);
void test_steady_base_motion_multidof_direct(void);
void test_steady_base_motion_truss_beam_direct(void);
void test_steady_base_motion_multiple_dofs_and_override(void);
void test_steady_base_motion_equation_mpc(void);
void test_steady_base_motion_output_and_frd(void);
void test_steady_base_motion_regression_and_errors(void);
void test_steady_harmonic_no_periodic_boundary(void);
void test_steady_harmonic_no_cload_and_errors(void);
void test_modal_base_motion(void);
void test_modal_base_motion_sdof_undamped(void);
void test_modal_base_motion_sdof_damped(void);
void test_modal_base_motion_multidof_equivalent_load(void);
void test_modal_base_motion_multiple_directions_override(void);
void test_modal_base_motion_mpc_equation(void);
void test_modal_base_motion_initial_conditions_output(void);
void test_modal_base_motion_errors(void);
void test_modal_boundary_override_sdof(void);
void test_equation_remove_dynamics(void);
void test_boundary_op_dynamics(void);
void test_stage117_preloaded_perturbation_modal(void);
void test_stage120_dynamic_multiblock_output(void);
void test_stage120_dynamic_elset_filter(void);
void test_stage120_modal_timepoints_blocks(void);
void test_stage121_modal_dashpot_sdof(void);
void test_stage121_modal_dashpot_coupled_damping(void);
void test_stage121_modal_dashpot_adaptive_and_errors(void);
void test_stage122_c3d20r_implicit_mass(void);
void test_stage122_c3d20r_implicit_dynamic(void);
void test_stage122_adaptive_and_rayleigh(void);
void test_stage130_contact_damping_response(void);
void test_stage130_contact_stiffness_laws(void);
void test_stage130_static_contact_damping_ignored(void);
void test_stage130_contact_damping_errors(void);
void test_stage135_newton_pair_and_api(void);
void test_stage135_newton_three_body_and_subset(void);
void test_stage135_newton_errors(void);
void test_stage157_rigid_motion(void);
void test_stage157_elastic_and_time_controls(void);
void test_stage157_c3d20r_ortho_and_output(void);
void test_stage157_linear_explicit_regression(void);
void test_stage158_linear_massless_contact(void);
void test_stage158_nlgeom_massless_contact(void);
void test_stage158_friction_massless_contact(void);
void test_stage158_massless_runtime_errors(void);
void test_stage159_hybrid_penalty_n2s(void);
void test_stage159_change_to_n2s(void);
void test_stage159_change_to_massless(void);
void test_stage159_explicit_penalty_single_step(void);
void test_stage159_hybrid_errors(void);
int run_steady_case(const char *name, const char *text, CcxModel *model,
                    CcxAnalysisSpec *spec, CcxSteadyStateResult *result,
                    CcxEigenResult *modes, CcxError *error);
void free_steady_case(CcxModel *model, CcxAnalysisSpec *spec,
                      CcxSteadyStateResult *result, CcxEigenResult *modes);
int steady_close(double actual, double expected, double tolerance,
                 double scale);
int steady_direct_response_structural(int n, const double *k,
                                      const double *m, double omega,
                                      double alpha, double beta, double eta,
                                      const double *force, double *u_re,
                                      double *u_im);
int steady_read_nodal_block(const char *path, const char *needle,
                            int occurrence, int node_id,
                            double values[3]);

#endif /* TEST_DYNAMICS_COMMON_H */
