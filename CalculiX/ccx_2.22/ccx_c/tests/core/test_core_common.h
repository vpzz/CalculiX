/*
 * core 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_CORE_COMMON_H
#define TEST_CORE_COMMON_H

#include "analysis.h"
#include "element.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REQUIRE(condition, message)                                           \
    do {                                                                      \
        ++g_checks;                                                           \
        if (!(condition)) {                                                   \
            ++g_failures;                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define CHECK(condition, message)                                             \
    do {                                                                      \
        ++g_checks;                                                           \
        if (!(condition)) {                                                   \
            ++g_failures;                                                     \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

extern int g_checks;
extern int g_failures;
extern const char *g_workdir;

int write_input_text(const char *name, const char *text, char *path, size_t path_size);
int file_contains(const char *path, const char *needle);
int file_line_with(const char *path, const char *needle);
int read_dat_last_node_values(const char *path, const char *needle, int node_id, int components, double *values);
int read_frd_last_node_value(const char *path, const char *block, int node_id, int component, double *value);
int run_static_text_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
int parse_text_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
void test_truss_stiffness(void);
void test_single_bar(void);
void test_two_bar_truss(void);
void expect_parse_failure(const char *name, const char *text, const char *needle);
void test_nodal_thickness_parser(void);
void test_shell_offset_parser(void);
void test_dsload_parser(void);
void test_input_errors(void);
int build_centrifugal_cube(char *text, size_t size, const char *pre_step, const char *density, const char *dload_block, const char *print_block);
void test_centrifugal_parser(void);
void test_centrifugal_dat_output(void);
void test_dangling_dof(void);
void test_singular_system(void);
void test_output_component_parser(void);
void test_rotation_output(void);
void test_temperature_output(void);
void test_node_file_temperature_output(void);
void test_beam_offset_parser(void);
void test_rigid_body_rotational_parser(void);
void test_kinematic_rotational_parser(void);
void test_mass_parser(void);
void test_anisotropic_elastic_parser(void);
void test_engineering_constants_parser(void);
void test_orientation_and_anisotropic_temperature_parser(void);
void test_distribution_parser(void);
void test_coord_output(void);
void test_2d_anisotropic_parser(void);
void test_2d_orientation_parser(void);
void test_spring_nonlinear_parser(void);
void test_spring_nonlinear_temperature_parser(void);
void test_spring_nonlinear_temperature_eval(void);
void test_empty_print_block_parser(void);
void test_spring_active_mask_translations(void);
void test_modal_dynamic_parser(void);
void test_modal_multistep_parser(void);
void test_modal_adaptive_parser(void);
void test_time_points_parser(void);
void test_node_print_timepoints_parser(void);
void test_steady_state_parser_positive(void);
void test_steady_state_parser_errors(void);
void test_steady_file_parser_positive(void);
void test_steady_file_parser_errors(void);
void test_steady_phs_parser_positive(void);
void test_steady_phs_parser_errors(void);
void test_steady_phs_reset_and_validation(void);
void test_modal_damping_parser_errors(void);
void test_structural_damping_parser(void);
void test_expansion_anisotropic_parser_positive(void);
void test_expansion_anisotropic_parser_errors(void);
void test_dashpot_parser_constant_compat(void);
void test_dashpot_parser_table_positive(void);
void test_dashpot_parser_table_errors(void);
void test_dashpot_table_analysis_restrictions(void);
void test_load_case_cload_parser(void);
void test_load_case_frequency_storage_rules(void);
void test_load_case_distributed_parser(void);
void test_load_case_parser_errors(void);
void test_steady_boundary_parser_positive(void);
void test_steady_boundary_spec_api(void);
void test_steady_boundary_parser_errors(void);
void test_steady_harmonic_no_parser_positive(void);
void test_steady_harmonic_no_parser_errors(void);
void test_base_motion_parser_positive(void);
void test_base_motion_spec_api(void);
void test_base_motion_parser_errors(void);
void test_modal_base_motion_modal_parser_positive(void);
void test_modal_base_motion_modal_parser_errors(void);
void test_modal_base_motion_modal_spec_lifecycle(void);
void test_modal_boundary_override_parser(void);
void test_contact_print_parser_positive(void);
void test_contact_print_parser_errors(void);
void test_contact_print_preload_snapshot(void);
void test_contact_totals_parser_positive(void);
void test_contact_totals_parser_errors(void);
void test_contact_file_cels_parser(void);
void test_contact_totals_lifecycle(void);
void test_section_print_parser_positive(void);
void test_section_print_parser_errors(void);
void test_section_print_lifecycle(void);
void test_distributing_coupling_parser(void);
void test_distributing_coupling_errors(void);
void test_perturbation_parser(void);
void test_stage90_coupling_orientation_parser(void);
void test_stage90_distributing_coupling_parser(void);
void test_stage90_node_print_totals_parser(void);
void test_stage91_el_file_the(void);
void test_stage92_equation_remove_parser_positive(void);
void test_stage92_equation_remove_parser_errors(void);
void test_stage92_equation_remove_model_api(void);
void test_stage94_boundary_op_parser_positive(void);
void test_stage94_boundary_op_parser_errors(void);
void test_plane8r_type_and_parser(void);
void test_stage96_nodal_thickness_parser(void);
void test_stage97_me_output(void);
void test_stage98_energy_boundary(void);
void test_stage101_membrane_parser(void);
void test_stage103_density_temperature(void);
void test_stage103_contact_file_cels_parser(void);
void test_stage104_section_defaults(void);
void test_stage107_file_energy(void);
void test_pretension_section_parser(void);
void test_pretension_beam_parser(void);
void test_kinematic_orientation_parser(void);
void test_stage114_visco_parser(void);
void test_stage115_c3d8i_parser(void);
void test_stage117_preload_perturbation_parser(void);
void test_stage119_boundary_empty_fields(void);
void test_stage119_pretension_combinations(void);
void test_stage120_dynamic_multiblock_parser(void);
void test_stage120_modal_preload_snapshot(void);
void test_stage120_parser_errors(void);
void test_stage121_dashpot_modal_parser(void);
void test_stage123_transform_parser(void);
void test_stage124_composite_print_parser(void);
void test_stage129_section_forces_parser_positive(void);
void test_stage129_section_forces_parser_errors(void);
void test_stage130_contact_damping_parser_positive(void);
void test_stage130_contact_damping_parser_errors(void);
void test_stage131_model_change_parser_positive(void);
void test_stage131_model_change_parser_errors(void);
void test_stage132_gap_parser_positive(void);
void test_stage132_gap_parser_errors(void);
void test_stage133_mohr_coulomb_parser_positive(void);
void test_stage133_mohr_coulomb_parser_errors(void);
void test_stage134_two_static_parser_positive(void);
void test_stage134_two_static_parser_errors(void);
void test_stage135_newton_parser_positive(void);
void test_stage135_newton_parser_errors(void);
void test_stage137_initial_strain_parser_positive(void);
void test_stage137_initial_strain_parser_errors(void);
void test_stage138_heat_parser_positive(void);
void test_stage138_heat_parser_errors(void);
void test_stage139_heat_parser_positive(void);
void test_stage139_heat_parser_errors(void);
void test_stage140_mpc_parser_positive(void);
void test_stage140_mpc_parser_errors(void);
void test_stage141_meanrot_parser_positive(void);
void test_stage141_controls_field_parser(void);
void test_stage141_meanrot_parser_errors(void);
void test_stage142_truss_parser_positive(void);
void test_stage142_truss_parser_errors(void);
void test_stage143_transient_parser_positive(void);
void test_stage143_transient_parser_errors(void);
void test_stage144_parser_positive(void);
void test_stage144_network_errors(void);
void test_stage144_film_errors(void);
void test_stage145_two_step_nlgeom_parser_positive(void);
void test_stage145_dist_parser_positive(void);
void test_stage145_dist_parser_errors(void);
void test_stage145_two_step_nlgeom_parser_errors(void);
void test_stage146_element_model_change_parser_positive(void);
void test_stage146_element_model_change_parser_errors(void);
void test_stage147_three_step_parser_positive(void);
void test_stage147_three_step_parser_errors(void);
void test_stage148_five_step_parser_positive(void);
void test_stage148_parser_errors(void);
void test_stage149_initial_stress_parser_positive(void);
void test_stage149_initial_stress_plastic_conflict(void);
void test_stage149_initial_stress_parser_errors(void);
void test_stage150_contact_behavior_parser_positive(void);
void test_stage150_contact_friction_and_table_positive(void);
void test_stage150_equation_contact_parser_positive(void);
void test_stage150_contact_change_parser_errors(void);
void test_stage151_contact_pair_change_snapshots(void);
void test_stage151_contact_temperature_parser_positive(void);
void test_stage151_parser_errors(void);
void test_stage152_output_compat_positive(void);
void test_stage152_output_compat_errors(void);
void test_stage153_gap_conductance_parser_positive(void);
void test_stage153_gap_conductance_errors(void);
void test_stage154_nset_frequency_parser(void);
void test_stage154_static_solver_parser(void);
void test_stage154_multistep_amplitude_contact_parser(void);
void test_stage155_coupled_parser(void);
void test_stage155_coupled_errors(void);
void test_stage156_coupled_steady_parser(void);
void test_stage157_elset_duplicate_semantics(void);
void test_stage157_explicit_nlgeom_parser(void);
void test_stage158_massless_parser_positive(void);
void test_stage158_massless_errors(void);
void test_stage158_massless_fixed_and_output(void);
void test_stage159_explicit_contact_parser(void);
void test_stage159_hybrid_change_parser(void);
void test_stage159_parser_errors(void);
void test_stage163_mortar_parser_positive(void);
void test_stage163_mortar_parser_errors(void);
void test_stage156_coupled_steady_errors(void);

#endif /* TEST_CORE_COMMON_H */
