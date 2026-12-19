#include "test_solids_common.h"

/*
 * 运行全部 solids 测试并汇总检查数量和失败数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在未通过检查返回 1。
 */
int main(int argc, char **argv)
{
    if (argc > 1) {
        g_solid_workdir = argv[1];
    }
    test_shape_partition();
    test_rigid_body_modes();
    test_constant_strain_patch();
    test_pressure_resultants();
    test_body_load_resultants();
    test_centrifugal_solid_modules();
    test_thermal_expansion_patch();
    test_node_extrapolation_constant();
    test_c3d20r_reduced_integration();
    test_c3d20r_extrapolation_field();
    test_c3d8_pressure_input();
    test_dsload_solid_inputs();
    test_c3d8_gravity_input();
    test_c3d8_temperature_input();
    test_reduced_hourglass_stiffness();
    test_reduced_static_inputs();
    test_axisym_types_and_shape();
    test_axisym_patch_and_stiffness();
    test_axisym_thermal_static_inputs();
    test_axisym_pressure_static_inputs();
    test_centrifugal_plane_bar();
    test_centrifugal_axisym_cylinder();
    test_axisym_errors();
    test_temperature_dependent_parser();
    test_solid_temperature_properties();
    test_temperature_dependent_static_inputs();
    test_axisym_reduced_hourglass_and_extrapolation();
    test_axisym_section_and_prescribed_displacement();
    test_axisym_reduced_load_quadrature();
    test_mass_solid_input();
    test_anisotropic_elastic_elements();
    test_anisotropic_element_results();
    test_anisotropic_solid_loads_and_rejections();
    test_anisotropic_static_inputs();
    test_orientation_solid_elements();
    test_orientation_static_inputs();
    test_cylindrical_orientation_axes();
    test_cylindrical_orientation_elements();
    test_cylindrical_orientation_static_inputs();
    test_cylindrical_orientation_loads_and_rejections();
    test_distribution_static_inputs();
    test_distribution_all_solid_types();
    test_engineering_static_inputs();
    test_engineering_all_solid_types();
    test_2d_anisotropic_types_and_stiffness();
    test_2d_anisotropic_integration_results();
    test_2d_anisotropic_static_types();
    test_2d_anisotropic_mass_and_loads();
    test_2d_anisotropic_rejections();
    test_2d_orientation_matrices();
    test_2d_orientation_thermal_and_hourglass();
    test_2d_orientation_cax_equivalence();
    test_3d_anisotropic_free_expansion_types();
    test_3d_anisotropic_constrained_stress();
    test_3d_orientation_thermal_rotation();
    test_3d_cylindrical_thermal_rotation();
    test_3d_anisotropic_temperature_and_output();
    test_2d_anisotropic_free_expansion_types();
    test_2d_anisotropic_constrained_stress();
    test_2d_anisotropic_temperature_and_output();
    test_section_print_solid_types();
    test_section_print_bending_and_torque();
    test_section_print_output_and_nonlinear();
    test_section_print_errors();
    test_plane8r_uniaxial_and_outputs();
    test_plane8r_pressure_surface_and_compare();
    test_plane8r_extrapolation();
    test_plane8r_thermal_and_anisotropic();
    test_plane8r_modal_dynamic_buckling();
    test_solid_nodal_thickness_modules();
    test_solid_nodal_thickness_static_modal();
    test_stage98_solid_energy();
    test_solid_follower_pressure();
    test_stage115_c3d8i_module();
    test_stage115_c3d8i_cantilever_and_output();
    test_stage123_transform_cases();
    test_stage126_anisotropic_plastic_solids();
    test_stage127_anisotropic_creep_solids();
    test_stage134_solid_section_change_solve();
    test_stage134_load_persistence_and_addition();
    test_stage134_boundary_op_new_solve();
    test_stage134_two_step_output();
    test_stage134_solver_change_errors();
    test_stage137_free_expansion_and_zero();
    test_stage137_constrained_analytic_stress();
    test_stage137_two_step_accumulation_and_output();
    test_stage137_unsupported_combinations();
    test_stage138_conduction_loads();
    test_stage138_c3d20r_output_and_reduced();
    test_stage139_radiation_analytic();
    test_stage139_radiation_errors();
    test_stage139_plane_cax_conduction();
    test_stage142_t2d2_analytic();
    test_stage142_t2d2_errors();
    test_stage142_t3d3_linear();
    test_stage142_t3d3_nlgeom();
    test_stage142_t3d3_errors();
    test_stage143_transient_consistent_capacity();
    test_stage143_transient_film_and_ramp();
    test_stage143_transient_cax();
    test_stage143_transient_output();
    test_stage143_transient_errors();
    test_stage144_steady_forced_film();
    test_stage144_transient_forced_step();
    test_stage144_transient_forced_ramp();
    test_stage144_errors();
    test_stage149_free_analytic();
    test_stage149_fixed_stress_and_output();
    test_stage149_nonuniform_and_zero_regression();
    test_stage149_unsupported_combinations();
    test_stage153_steady_gap_analytic();
    test_stage153_transient_contact();
    test_stage153_c3d8i_equivalence();
    test_stage153_contact_errors();
    test_stage155_coupled_no_contact();
    test_stage155_coupled_contact();
    test_stage155_coupled_errors();
    test_stage156_steady_free_expansion();
    test_stage156_steady_constrained_stress();
    test_stage156_mixed_two_step();
    test_stage156_steady_errors();
    test_stage161_frd_strain_and_connectivity();
    if (g_solid_failures != 0) {
        fprintf(stderr, "实体测试失败：%d/%d 项检查未通过\n",
                g_solid_failures, g_solid_checks);
        return 1;
    }
    printf("实体测试通过：%d 项检查\n", g_solid_checks);
    return 0;
}
