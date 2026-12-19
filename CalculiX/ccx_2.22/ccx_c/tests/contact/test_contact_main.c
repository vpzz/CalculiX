#include "test_contact_common.h"

/*
 * 运行全部阶段7接触与绑定测试。
 * argc、argv：命令行参数，可选第一个参数为测试工作目录。
 * 返回值：全部通过返回 0，否则返回 1。
 */
int main(int argc, char *argv[])
{
    if (argc > 1) {
        g_ct_workdir = argv[1];
    }
    test_contact_parser();
    test_contact_projection_and_friction();
    test_contact_normal_block();
    test_contact_hard_block();
    test_contact_exponential_block();
    test_contact_friction_block();
    test_tie_block();
    test_tie_adjust_block();
    test_contact_nlgeom_block();
    test_contact_plastic_block();
    test_contact_clearance_and_tied_parser();
    test_contact_clearance_block();
    test_contact_tied_block();
    test_contact_behavior_fields_parser();
    test_contact_tabular_law();
    test_contact_linear_fields_law();
    test_contact_tabular_block();
    test_contact_tabular_unloading();
    test_contact_linear_fields_block();
    test_contact_output_parser();
    test_contact_output_blocks();
    test_contact_output_inactive_and_filters();
    test_contact_output_friction_sliding();
    test_contact_energy_laws_workspace();
    test_contact_cels_cnum_linear_stats();
    test_contact_cels_friction_forces();
    test_contact_cels_force_filters();
    test_contact_cels_inactive_and_tied();
    test_contact_totals_yes_dat();
    test_contact_totals_only_dat();
    test_contact_totals_filters_zero_and_inactive();
    test_contact_file_cels_frd();
    test_contact_2d_parser_and_areas();
    test_contact_2d_rejections();
    test_contact_2d_blocks();
    test_contact_2d_sliding_gap_output();
    test_contact_2d_nlgeom_validation();
    test_contact_2d_nlgeom_tilted_compression();
    test_contact_2d_nlgeom_axisym_and_small_load();
    test_contact_2d_nlgeom_friction_and_output();
    test_contact_stage103_cels_frd_parity();
    test_contact_2d_material_validation();
    test_contact_2d_material_plastic_cycle_output();
    test_contact_2d_material_creep_jc_softening();
    test_contact_2d_material_plane_strain_axisym();
    test_contact_s2s_parser_validation();
    test_contact_s2s_analysis();
    test_contact_2d_s2s_parser_validation();
    test_contact_2d_s2s_plane_laws_and_output();
    test_contact_2d_s2s_cps8r_axisym_nlgeom();
    test_contact_2d_tie_parser_and_cache();
    test_contact_2d_tie_analytical();
    test_contact_2d_tie_contact_combinations();
    test_contact_2d_thermal_nlgeom();
    test_contact_stage116_area_semantics();
    test_contact_stage116_area_laws();
    test_contact_stage119_pretension_solid();
    test_contact_stage119_force_and_reject();
    test_contact_stage128_parser();
    test_contact_stage128_analytic();
    test_contact_stage128_workspace();
    test_contact_stage131_reference_state();
    test_contact_stage131_preload();
    test_contact_stage131_errors();
    test_contact_stage163_mortar_linear();
    test_contact_stage163_mortar_hard();
    test_contact_stage163_mortar_friction_output();
    test_contact_stage163_mortar_sliding();
    test_contact_stage163_mortar_nlgeom();
    test_contact_stage163_mortar_errors();
    if (g_ct_failures == 0) {
        printf("接触非线性测试通过：%d 项检查\n", g_ct_checks);
    } else {
        printf("接触非线性测试失败：%d/%d 项检查未通过\n",
               g_ct_failures, g_ct_checks);
    }
    return g_ct_failures == 0 ? 0 : 1;
}
