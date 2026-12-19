#include "test_nlgeom_common.h"

/*
 * 运行全部阶段5几何非线性测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_nl_workdir = argv[1];
    }
    test_nlgeom_parser();
    test_truss_nlgeom();
    test_beam_nlgeom();
    test_solid_nlgeom();
    test_shell_nlgeom();
    test_shell_offset_nonlinear_rejection();
    test_beam_offset_nonlinear_rejection();
    test_spring_nlgeom();
    test_nlgeom_errors();
    test_nlgeom_prescribed();
    test_nlgeom_temperature_and_direct();
    test_nlgeom_temperature_dependent();
    test_nlgeom_nonsolid_temperature_truss();
    test_nlgeom_nonsolid_temperature_beams();
    test_nlgeom_nonsolid_temperature_shells();
    test_nlgeom_nonsolid_temperature_direct();
    test_nlgeom_nonsolid_temperature_consistency();
    test_nlgeom_nonsolid_temperature_stiffness();
    test_nlgeom_nonsolid_temperature_errors();
    test_nlgeom_mpc();
    test_nlgeom_centrifugal();
    test_nlgeom_dsload_pressure();
    test_nlgeom_temperature_output();
    test_nlgeom_rotation_output();
    test_2d_nlgeom_element_types();
    test_2d_nlgeom_plane_stress_types();
    test_2d_nlgeom_rejections();
    test_2d_nlgeom_plane_strain_analytical();
    test_2d_nlgeom_plane_stress_analytical();
    test_2d_nlgeom_axisymmetric_analytical();
    test_2d_nlgeom_objectivity();
    test_2d_nlgeom_tangent_energy();
    test_2d_nlgeom_geometry_errors();
    test_2d_nlgeom_loads_and_increments();
    test_2d_nlgeom_plane_stress_loads_and_increments();
    test_2d_nlgeom_results_output();
    test_2d_nlgeom_plane_stress_results_output();
    test_2d_nlgeom_thick_cylinder_and_cutback();
    test_2d_nlgeom_thermal_analytical();
    test_2d_nlgeom_mpc();
    test_2d_reduced_nlgeom_types();
    test_2d_reduced_nlgeom_hourglass();
    test_2d_reduced_nlgeom_analytical();
    test_2d_reduced_nlgeom_loads_increments();
    test_2d_reduced_nlgeom_cylinder();
    test_2d_reduced_nlgeom_results_output();
    test_2d_hyperelastic_element_types();
    test_2d_hyperelastic_models();
    test_2d_hyperelastic_3d_consistency();
    test_2d_hyperelastic_plane_strain_analytical();
    test_2d_hyperelastic_plane_stress_analytical();
    test_2d_hyperelastic_axisymmetric_analytical();
    test_2d_hyperelastic_objectivity();
    test_2d_hyperelastic_tangent_energy();
    test_2d_hyperelastic_large_deformation_types();
    test_2d_hyperelastic_loads_increments();
    test_2d_hyperelastic_output();
    test_2d_hyperelastic_rejections();
    test_2d_reduced_hyperelastic_types();
    test_2d_reduced_hyperelastic_models();
    test_2d_reduced_hyperelastic_uniform_consistency();
    test_2d_reduced_hyperelastic_hourglass();
    test_2d_reduced_hyperelastic_analytical();
    test_2d_reduced_hyperelastic_cylinder();
    test_2d_reduced_hyperelastic_loads_increments();
    test_2d_reduced_hyperelastic_output();
    test_2d_reduced_hyperelastic_rejections();
    test_hyperfoam_solid_overall();
    test_kinematic_rotational_nonlinear();
    test_spring_nonlinear_internal();
    test_spring_nonlinear_springa_solve();
    test_spring_nonlinear_fixed_direction();
    test_spring_nonlinear_mixed();
    test_spring_nonlinear_increments();
    test_spring_nonlinear_temperature_internal();
    test_spring_nonlinear_temperature_solves();
    test_spring_nonlinear_temperature_mixed();
    test_spring_nonlinear_temperature_rejections();
    test_nlgeom_zero_free_spring();
    test_nlgeom_zero_free_solid_and_material();
    test_nlgeom_zero_free_contact();
    test_nlgeom_anisotropic_expansion_rejections();
    test_plane8r_nlgeom_and_plastic();
    test_nlgeom_follower_pressure();
    test_nlgeom_membrane();
    test_nlgeom_shell_follower();
    test_stage114_nlgeom_visco();
    test_stage115_nlgeom_c3d8i();
    test_stage126_anisotropic_plastic_boundaries();
    test_stage127_anisotropic_creep_boundaries();
    test_stage132_gap_analytical();
    test_stage132_gap_nlgeom_solve();
    test_stage132_gap_rejections();
    test_stage136_nlgeom_rigid_kinematics();
    test_stage136_nlgeom_rigid_solve();
    test_stage136_nlgeom_rigid_small_rotation();
    test_stage136_nlgeom_rigid_rejections();
    test_stage140_nlgeom_beam_auto();
    test_stage140_nlgeom_straight_plane();
    test_stage141_linear_meanrot();
    test_stage141_nlgeom_meanrot();
    test_stage141_nlgeom_rejections();
    test_stage145_two_step_solid_continuation();
    test_stage145_two_step_load_change();
    test_stage145_dist_unilateral_constraint();
    test_stage146_element_remove_add_with_strain();
    test_stage146_element_change_rejections();
    test_stage147_three_step_stress_free();
    test_stage147_three_step_rejections();
    test_stage148_five_step_mech_fixed_op();
    test_stage148_four_step_add_dload_rejections();
    test_stage150_change_friction_solve();
    test_stage150_change_behavior_tied_linear();
    test_stage150_equation_contact_solve();
    test_stage150_solver_rejections();
    test_stage151_contact_pair_remove_add_solve();
    test_stage151_contact_temperature_three_step();
    test_stage154_multistep_contact_amplitude_solve();
    test_stage154_amplitude_time_base_and_persistence();
    test_stage154_amplitude_rejections();
    if (g_nl_failures == 0) {
        printf("几何非线性测试通过：%d 项检查\n", g_nl_checks);
    } else {
        printf("几何非线性测试失败：%d/%d 项检查未通过\n",
               g_nl_failures, g_nl_checks);
    }
    return g_nl_failures == 0 ? 0 : 1;
}
