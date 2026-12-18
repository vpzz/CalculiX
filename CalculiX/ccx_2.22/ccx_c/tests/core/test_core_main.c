#include "test_core_common.h"

/*
 * 运行全部阶段1模块测试并汇总检查数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在失败返回 1。
 */
int main(int argc, char **argv)
{
    if (argc > 1) {
        g_workdir = argv[1];
    }
    test_truss_stiffness();
    test_single_bar();
    test_two_bar_truss();
    test_input_errors();
    test_nodal_thickness_parser();
    test_shell_offset_parser();
    test_beam_offset_parser();
    test_dsload_parser();
    test_centrifugal_parser();
    test_centrifugal_dat_output();
    test_dangling_dof();
    test_singular_system();
    test_output_component_parser();
    test_rotation_output();
    test_temperature_output();
    test_node_file_temperature_output();
    test_rigid_body_rotational_parser();
    test_kinematic_rotational_parser();
    test_mass_parser();
    test_anisotropic_elastic_parser();
    test_engineering_constants_parser();
    test_orientation_and_anisotropic_temperature_parser();
    test_distribution_parser();
    test_coord_output();
    test_2d_anisotropic_parser();
    test_2d_orientation_parser();
    test_spring_nonlinear_parser();
    test_spring_nonlinear_temperature_parser();
    test_spring_nonlinear_temperature_eval();
    test_empty_print_block_parser();
    test_spring_active_mask_translations();
    test_modal_dynamic_parser();
    test_modal_multistep_parser();
    test_modal_adaptive_parser();
    test_time_points_parser();
    test_node_print_timepoints_parser();
    test_steady_state_parser_positive();
    test_steady_state_parser_errors();
    test_steady_file_parser_positive();
    test_steady_file_parser_errors();
    test_steady_phs_parser_positive();
    test_steady_phs_parser_errors();
    test_steady_phs_reset_and_validation();
    test_modal_damping_parser_errors();
    test_structural_damping_parser();
    test_expansion_anisotropic_parser_positive();
    test_expansion_anisotropic_parser_errors();
    test_dashpot_parser_constant_compat();
    test_dashpot_parser_table_positive();
    test_dashpot_parser_table_errors();
    test_dashpot_table_analysis_restrictions();
    test_load_case_cload_parser();
    test_load_case_frequency_storage_rules();
    test_load_case_distributed_parser();
    test_load_case_parser_errors();
    test_steady_boundary_parser_positive();
    test_steady_boundary_spec_api();
    test_steady_boundary_parser_errors();
    test_steady_harmonic_no_parser_positive();
    test_steady_harmonic_no_parser_errors();
    test_base_motion_parser_positive();
    test_base_motion_spec_api();
    test_base_motion_parser_errors();
    test_modal_base_motion_modal_parser_positive();
    test_modal_base_motion_modal_parser_errors();
    test_modal_base_motion_modal_spec_lifecycle();
    test_modal_boundary_override_parser();
    test_contact_print_parser_positive();
    test_contact_print_parser_errors();
    test_contact_print_preload_snapshot();
    test_contact_totals_parser_positive();
    test_contact_totals_parser_errors();
    test_contact_file_cels_parser();
    test_contact_totals_lifecycle();
    test_section_print_parser_positive();
    test_section_print_parser_errors();
    test_section_print_lifecycle();
    test_distributing_coupling_parser();
    test_distributing_coupling_errors();
    test_kinematic_orientation_parser();
    test_perturbation_parser();
    test_stage90_coupling_orientation_parser();
    test_stage90_distributing_coupling_parser();
    test_stage90_node_print_totals_parser();
    test_stage91_el_file_the();
    test_stage92_equation_remove_parser_positive();
    test_stage92_equation_remove_parser_errors();
    test_stage92_equation_remove_model_api();
    test_stage94_boundary_op_parser_positive();
    test_stage94_boundary_op_parser_errors();
    test_plane8r_type_and_parser();
    test_stage96_nodal_thickness_parser();
    test_stage97_me_output();
    test_stage98_energy_boundary();
    test_stage101_membrane_parser();
    test_stage103_density_temperature();
    test_stage103_contact_file_cels_parser();
    test_stage104_section_defaults();
    test_stage107_file_energy();
    test_pretension_section_parser();
    test_pretension_beam_parser();
    test_stage114_visco_parser();
    test_stage115_c3d8i_parser();
    test_stage117_preload_perturbation_parser();
    test_stage119_boundary_empty_fields();
    test_stage119_pretension_combinations();
    test_stage120_dynamic_multiblock_parser();
    test_stage120_modal_preload_snapshot();
    test_stage120_parser_errors();
    test_stage121_dashpot_modal_parser();
    test_stage123_transform_parser();
    test_stage124_composite_print_parser();
    test_stage129_section_forces_parser_positive();
    test_stage129_section_forces_parser_errors();
    test_stage130_contact_damping_parser_positive();
    test_stage130_contact_damping_parser_errors();
    test_stage131_model_change_parser_positive();
    test_stage131_model_change_parser_errors();
    if (g_failures != 0) {
        fprintf(stderr, "模块测试失败：%d/%d 项检查未通过\n", g_failures,
                g_checks);
        return 1;
    }
    printf("模块测试通过：%d 项检查\n", g_checks);
    return 0;
}
