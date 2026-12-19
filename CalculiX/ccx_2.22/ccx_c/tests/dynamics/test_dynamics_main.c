#include "test_dynamics_common.h"

/*
 * 运行全部 dynamics 测试并汇总检查数量和失败数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在未通过检查返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_dyn_workdir = argv[1];
    }
    test_dynamics_parser();
    test_implicit_dynamics();
    test_dashpot_and_preload();
    test_explicit_dynamics();
    test_temperature_dependent_dynamics();
    test_dynamics_centrifugal_parser();
    test_dynamics_centrifugal_truss_response();
    test_dynamics_centrifugal_element_loads();
    test_dynamics_centrifugal_output();
    test_dynamics_dsload_pressure();
    test_axisym_reduced_dynamics();
    test_dynamic_output_parser_errors();
    test_dynamic_sdof_element_output();
    test_dynamic_element_print_filter();
    test_dynamic_element_output_consistency();
    test_nodal_thickness_dynamics();
    test_shell_offset_dynamics();
    test_shell_variable_offset_dynamics();
    test_beam_offset_dynamics();
    test_beam_pipe_box_offset_dynamics();
    test_dynamic_temperature_output();
    test_dynamic_peeq_output();
    test_rigid_body_dynamics();
    test_rigid_body_rotational_dynamics();
    test_kinematic_rotational_dynamics();
    test_mass_dynamics();
    test_anisotropic_dynamics();
    test_orientation_anisotropic_dynamics();
    test_distribution_dynamics();
    test_engineering_dynamics();
    test_cylindrical_orientation_dynamics();
    test_2d_anisotropic_dynamics();
    test_spring_nonlinear_dynamics();
    test_modal_dynamic();
    test_modal_dynamic_multistep();
    test_modal_dynamic_adaptive_sdof();
    test_modal_dynamic_timepoints_sdof();
    test_modal_dynamic_steady_state_sdof();
    test_steady_state_dashpot_sdof_constant();
    test_steady_state_dashpot_table_sdof();
    test_steady_state_dashpot_damping_priority();
    test_steady_state_dashpot_multidof_direct();
    test_steady_state_dashpot_equation_projection();
    test_steady_state_dashpot_output();
    test_steady_state_dashpot_errors();
    test_steady_state_dynamics();
    test_steady_complex_load_sdof();
    test_steady_complex_load_matrix_paths();
    test_steady_complex_load_multidof();
    test_steady_complex_load_equation_projection();
    test_steady_complex_load_output();
    test_steady_complex_load_errors();
    test_steady_prescribed_sdof_undamped();
    test_steady_prescribed_sdof_loads();
    test_steady_prescribed_sdof_damping();
    test_steady_prescribed_multidof_direct();
    test_steady_prescribed_equation_mpc();
    test_steady_prescribed_truss_beam_direct();
    test_steady_prescribed_output_and_errors();
    test_steady_frd_pdisp_phases();
    test_steady_frd_minimal_order();
    test_steady_frd_solid_components();
    test_steady_frd_errors_and_write_failure();
    test_steady_frd_filters();
    test_steady_phs_truss_phases();
    test_steady_phs_solid_components();
    test_steady_phs_combinations();
    test_steady_phs_errors_and_write_failure();
    test_steady_base_motion_sdof_displacement();
    test_steady_base_motion_sdof_acceleration();
    test_steady_base_motion_sdof_damping();
    test_steady_base_motion_multidof_direct();
    test_steady_base_motion_truss_beam_direct();
    test_steady_base_motion_multiple_dofs_and_override();
    test_steady_base_motion_equation_mpc();
    test_steady_base_motion_output_and_frd();
    test_steady_base_motion_regression_and_errors();
    test_steady_harmonic_no_periodic_boundary();
    test_steady_harmonic_no_cload_and_errors();
    test_modal_base_motion();
    test_modal_boundary_override_sdof();
    test_equation_remove_dynamics();
    test_boundary_op_dynamics();
    test_stage117_preloaded_perturbation_modal();
    test_stage120_dynamic_multiblock_output();
    test_stage120_dynamic_elset_filter();
    test_stage120_modal_timepoints_blocks();
    test_stage121_modal_dashpot_sdof();
    test_stage121_modal_dashpot_coupled_damping();
    test_stage121_modal_dashpot_adaptive_and_errors();
    test_stage122_c3d20r_implicit_mass();
    test_stage122_c3d20r_implicit_dynamic();
    test_stage122_adaptive_and_rayleigh();
    test_stage130_contact_damping_response();
    test_stage130_contact_stiffness_laws();
    test_stage130_static_contact_damping_ignored();
    test_stage130_contact_damping_errors();
    test_stage135_newton_pair_and_api();
    test_stage135_newton_three_body_and_subset();
    test_stage135_newton_errors();
    test_stage157_rigid_motion();
    test_stage157_elastic_and_time_controls();
    test_stage157_c3d20r_ortho_and_output();
    test_stage157_linear_explicit_regression();
    test_stage158_linear_massless_contact();
    test_stage158_nlgeom_massless_contact();
    test_stage158_friction_massless_contact();
    test_stage158_massless_runtime_errors();
    test_stage159_hybrid_penalty_n2s();
    test_stage159_change_to_n2s();
    test_stage159_change_to_massless();
    test_stage159_explicit_penalty_single_step();
    test_stage159_hybrid_errors();
    if (g_dyn_failures == 0) {
        printf("结构动力学测试通过：%d 项检查\n", g_dyn_checks);
    } else {
        printf("结构动力学测试失败：%d/%d 项检查未通过\n",
               g_dyn_failures, g_dyn_checks);
    }
    return g_dyn_failures == 0 ? 0 : 1;
}
