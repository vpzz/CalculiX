#include "test_structures_common.h"

/*
 * 运行全部 structures 测试并汇总检查数量和失败数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在未通过检查返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_struct_workdir = argv[1];
    }
    test_wedge_modules();
    test_beam_modules();
    test_shell_modules();
    test_beam_solver();
    test_connection_solver();
    test_constraints_solver();
    test_shell_solver();
    test_dsload_structures();
    test_wedge_solver_and_errors();
    test_beam_section_extended();
    test_thermal_extended();
    test_temperature_dependent_structures();
    test_centrifugal_structures();
    test_nodal_thickness_shell_modules();
    test_nodal_thickness_analytic_quad();
    test_nodal_thickness_overall();
    test_shell_offset_modules();
    test_shell_offset_overall();
    test_shell_variable_offset_modules();
    test_shell_variable_offset_overall();
    test_beam_offset_modules();
    test_beam_offset_overall();
    test_beam_pipe_box_offset_overall();
    test_rigid_body_input_and_equations();
    test_rigid_body_elset();
    test_rigid_body_overall();
    test_rigid_body_rotational_input();
    test_rigid_body_rotational_overall();
    test_kinematic_rotational_input_and_equations();
    test_kinematic_rotational_overall();
    test_mass_static_overall();
    test_spring_nonlinear_static_rejection();
    test_zero_free_linear_static();
    test_shell_anisotropic();
    test_shell_anisotropic_analytic();
    test_shell_anisotropic_expansion();
    test_shell_orientation_parser();
    test_shell_orientation_analytic();
    test_shell_orientation_distribution_thermal_modal();
    test_shell_orientation_cylindrical();
    test_shell_composite();
    test_shell_composite_layers();
    test_solid_perturbation_tangent();
    test_stage90_dcoup_static_and_totals();
    test_stage90_dcoup_overlap();
    test_membrane_structures();
    test_shell_follower_pressure_modules();
    test_stage107_structures_energy();
    test_pretension_structures_analytic();
    test_pretension_beam_structures_analytic();
    test_kinematic_orientation_structures();
    test_stage125_s6_shell();
    test_stage129_section_forces_structures();
    if (g_struct_failures == 0) {
        printf("结构单元测试通过：%d 项检查\n", g_struct_checks);
    } else {
        printf("结构单元测试失败：%d/%d 项检查未通过\n",
               g_struct_failures, g_struct_checks);
    }
    return g_struct_failures == 0 ? 0 : 1;
}
