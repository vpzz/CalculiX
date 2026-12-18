#include "test_material_common.h"

/*
 * 运行全部阶段6材料非线性测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_mat_workdir = argv[1];
    }
    test_material_point_j2();
    test_johnson_cook_parser();
    test_johnson_cook_material_point();
    test_johnson_cook_cube_and_tangent();
    test_material_point_kinematic_combined();
    test_material_point_neo_hooke();
    test_material_point_hyperelastic_models();
    test_material_parser();
    test_hyperfoam_parser_and_combinations();
    test_hardening_parser_extensions();
    test_plastic_cube_cycle();
    test_plastic_cube_nlgeom();
    test_plastic_cube_hardening();
    test_hyperelastic_cube();
    test_peeq_print();
    test_peeq_file_output();
    test_reduced_material_cube();
    test_creep_parser_and_errors();
    test_creep_material_point();
    test_creep_cube();
    test_temperature_dependent_curve_parser();
    test_temperature_dependent_material_points();
    test_temperature_dependent_cubes();
    test_2d_plastic_element_types();
    test_plane_strain_plastic_cycle_and_output();
    test_plane_strain_vs_3d_cyclic();
    test_axisymmetric_plastic_uniaxial_and_hoop();
    test_2d_plastic_temperature();
    test_2d_plastic_rejections();
    test_2d_creep_rejections();
    test_2d_plastic_linear_regression();
    test_plane_stress_element_types();
    test_plane_stress_material_points();
    test_plane_stress_cycle_and_output();
    test_plane_stress_temperature();
    test_2d_reduced_plastic_element_types();
    test_2d_reduced_hourglass();
    test_2d_reduced_cycle_and_output();
    test_2d_reduced_axisym_and_cylinder();
    test_2d_reduced_temperature();
    test_2d_creep_element_types();
    test_2d_creep_constant_load();
    test_2d_creep_plane_strain_fixed_lateral();
    test_2d_creep_material_points();
    test_2d_creep_time_increments();
    test_2d_creep_temperature();
    test_2d_creep_axisym_cylinder();
    test_2d_creep_reduced_hourglass();
    test_anisotropic_elastic_materials();
    test_anisotropic_temperature_and_orientation();
    test_engineering_constants_materials();
    test_cylindrical_orientation_materials();
    test_2d_anisotropic_matrices();
    test_2d_orthotropic_engineering_matrices();
    test_2d_anisotropic_temperature();
    test_anisotropic_expansion_material_vectors();
    test_thermal_strain_rotation_material();
    test_anisotropic_expansion_material_errors();
    test_stage88_2d_johnson_cook();
    test_stage88_softening();
    test_stage114_viscoplastic_material();
    test_stage114_2d_combined();
    test_stage126_anisotropic_plastic_material_points();
    test_stage127_anisotropic_creep_material_points();
    test_stage133_mohr_material_point();
    test_stage133_mohr_cube();
    test_stage133_mohr_rejections();
    if (g_mat_failures == 0) {
        printf("材料非线性测试通过：%d 项检查\n", g_mat_checks);
    } else {
        printf("材料非线性测试失败：%d/%d 项检查未通过\n",
               g_mat_failures, g_mat_checks);
    }
    return g_mat_failures == 0 ? 0 : 1;
}
