#include "test_eigen_common.h"

/*
 * 运行全部 eigen 测试并汇总检查数量和失败数量。
 * argc、argv：测试程序命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，存在未通过检查返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_eigen_workdir = argv[1];
    }
    test_element_matrices();
    test_truss_frequency();
    test_temperature_dependent_eigen();
    test_beam_eigen();
    test_dsload_eigen();
    test_eigen_errors();
    test_eigen_output_parser();
    test_eigen_output_numerical();
    test_eigen_output_blocks();
    test_axisym_reduced_frequency();
    test_nodal_thickness_eigen();
    test_shell_offset_eigen();
    test_shell_variable_offset_eigen();
    test_beam_offset_eigen();
    test_beam_pipe_box_offset_eigen();
    test_rigid_body_eigen();
    test_rigid_body_rotational_eigen();
    test_kinematic_rotational_eigen();
    test_mass_eigen();
    test_anisotropic_eigen();
    test_orientation_anisotropic_eigen();
    test_distribution_eigen();
    test_engineering_eigen();
    test_cylindrical_orientation_eigen();
    test_2d_anisotropic_eigen();
    test_spring_nonlinear_eigen();
    test_eigen_empty_print_and_zero_free();
    test_eigen_preload_print_output();
    test_modal_storage_and_normalization();
    test_eigen_steady_state_storage();
    test_eigen_modal_mass_tables();
    test_perturbation_truss_analytic();
    test_equation_remove_eigen();
    test_boundary_op_eigen();
    test_stage115_c3d8i_frequency();
    test_stage117_truss_nlgeom_tangent();
    test_stage117_spring_nlgeom_tangent();
    test_buckling_arpack_mode4();
    if (g_eigen_failures == 0) {
        printf("模态与屈曲测试通过：%d 项检查\n", g_eigen_checks);
    } else {
        printf("模态与屈曲测试失败：%d/%d 项检查未通过\n",
               g_eigen_failures, g_eigen_checks);
    }
    return g_eigen_failures == 0 ? 0 : 1;
}
