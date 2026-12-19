/*
 * nlgeom 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_NLGEOM_COMMON_H
#define TEST_NLGEOM_COMMON_H

#include "analysis.h"
#include "input.h"
#include "model.h"
#include "output.h"
#include "../../src/analysis/nlgeom_internal.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NL_REQUIRE(condition, message)                                       \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define NL_CHECK(condition, message)                                         \
    do {                                                                      \
        ++g_nl_checks;                                                        \
        if (!(condition)) {                                                   \
            ++g_nl_failures;                                                  \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 平面应变 CPE4 2x2 块体网格，节点按行优先编号，含常用边界与顶边集合。 */
#define nl_2d_block_mesh_text \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n" \
    "4,0,1\n5,1,1\n6,2,1\n" \
    "7,0,2\n8,1,2\n9,2,2\n" \
    "*ELEMENT,TYPE=CPE4,ELSET=E\n" \
    "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n" \
    "*ELSET,ELSET=TOPEL\n3,4\n" \
    "*NSET,NSET=LEFT\n1,4,7\n" \
    "*NSET,NSET=RIGHT\n3,6,9\n" \
    "*NSET,NSET=BOT\n1,2,3\n" \
    "*NSET,NSET=TOP\n7,8,9\n"

/* 平面应力 CPS4 2x2 块体网格，节点与集合布局同平面应变块体。 */
#define nl_2d_cps_block_mesh_text \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n" \
    "4,0,1\n5,1,1\n6,2,1\n" \
    "7,0,2\n8,1,2\n9,2,2\n" \
    "*ELEMENT,TYPE=CPS4,ELSET=E\n" \
    "1,1,2,5,4\n2,2,3,6,5\n3,4,5,8,7\n4,5,6,9,8\n" \
    "*ELSET,ELSET=TOPEL\n3,4\n" \
    "*NSET,NSET=LEFT\n1,4,7\n" \
    "*NSET,NSET=RIGHT\n3,6,9\n" \
    "*NSET,NSET=BOT\n1,2,3\n" \
    "*NSET,NSET=TOP\n7,8,9\n"

/* 当前测试累计检查数和失败数。 */
extern int g_nl_checks;
extern int g_nl_failures;
extern const char *g_nl_workdir;
/* 二维几何非线性八种完全积分单元的类型名。 */
extern const char *const nl_2d_type_names[8];
/* 二维几何非线性八种完全积分单元的单单元网格文本。 */
extern const char *const nl_2d_meshes[8];
/* 二维几何非线性单单元测试的零指定位移边界条件。 */
extern const char *const nl_2d_boundaries[8];
/* 二维几何非线性单单元测试的截面厚度行（轴对称为空）。 */
extern const char *const nl_2d_sections[8];
/* 二维几何非线性单单元测试的小集中载荷。 */
extern const char *const nl_2d_loads[8];
/* 平面应力四种完全积分单元的类型名。 */
extern const char *const nl_2d_cps_type_names[4];
/* 平面应力四种完全积分单元的单单元网格文本。 */
extern const char *const nl_2d_cps_meshes[4];
/* 二维几何非线性四种减缩积分单元的类型名。 */
extern const char *const nl_2d_reduced_type_names[4];
/* 二维几何非线性四种减缩积分单元的单单元网格文本。 */
extern const char *const nl_2d_reduced_meshes[4];
/* 二维几何非线性四种减缩积分单元的单单元指定位移边界。 */
extern const char *const nl_2d_reduced_boundaries[4];
/* 二维几何非线性四种减缩积分单元的单单元截面厚度行（轴对称为空）。 */
extern const char *const nl_2d_reduced_sections[4];
/* 二维几何非线性四种减缩积分单元的小集中载荷。 */
extern const char *const nl_2d_reduced_loads[4];
/*
 * 阶段37二维超弹性测试覆盖的可压缩超弹性材料文本。
 * 依次覆盖 Neo-Hooke、Mooney-Rivlin、Yeoh、Arruda-Boyce、Ogden N=1/2/3、
 * 多项式 N=1/2/3 和减缩多项式 N=1/2/3，全部采用正的 D 参数。
 */
extern const char *const nl_hyperelastic_material_texts[14];

int append_format(char *buffer, size_t size, size_t *used, const char *format, ...);
int file_contains(const char *path, const char *needle);
double array_max_abs_difference(const double *left, const double *right, size_t count);
double array_max_abs_value(const double *values, size_t count);
int replace_substring_copy(char *dest, size_t size, const char *source, const char *from, const char *to);
void nl_test_neohooke_reference(const double c10, const double d1, const double deformation[3][3], double second_piola[6], double cauchy[6]);
double nl_test_neohooke_lateral_stretch(double c10, double d1, double lambda_y, int plane_strain);
int nl_test_parse_hyper_element(const char *name, const char *mesh, const char *section, const char *hyper_text, CcxModel *model, CcxAnalysisSpec *spec, CcxNlElementCache *cache, CcxError *error);
int nl_test_hyperelastic_moduli(const CcxMaterial *material, double *young, double *poisson, CcxError *error);
int parse_nl_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_nl_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
int build_2d_nl_case_text(char *buffer, size_t size, const char *mesh_text, const char *replace_from, const char *replace_to, const char *material_text, const char *section_text, const char *boundary_text, const char *model_extra, const char *step_keyword, const char *static_text, const char *step_extra, const char *load_text, const char *print_text);
void check_2d_reduced_zero_tangent(const char *name, const char *mesh, const char *section);
void check_2d_reduced_hourglass_force(const char *name, const char *mesh, const char *section, int axisymmetric);
void check_2d_reduced_tangent(const char *name, const char *mesh, const char *section, const double *u_local, int dof_count);
int build_truss_case(char *buffer, size_t size, int nlgeom, double load, const char *static_line, const char *extra, int use_temperature);
int build_beam_case(char *buffer, size_t size, int nlgeom, double load);
int build_b32_case(char *buffer, size_t size, int nlgeom, double load);
int build_solid_case(char *buffer, size_t size, int nlgeom, double load, const char *element_type);
int build_shell_case(char *buffer, size_t size, int nlgeom, double load);
void test_nlgeom_parser(void);
void test_truss_nlgeom(void);
void test_beam_nlgeom(void);
void test_solid_nlgeom(void);
void test_shell_nlgeom(void);
void test_shell_offset_nonlinear_rejection(void);
void test_beam_offset_nonlinear_rejection(void);
void test_spring_nlgeom(void);
void test_nlgeom_errors(void);
void test_nlgeom_prescribed(void);
int build_thermal_cube(char *buffer, size_t size, int direct, const char *static_line);
void test_nlgeom_temperature_and_direct(void);
int build_nl_tension_cube(char *buffer, size_t size, const char *material_block, const char *element_type);
void test_nlgeom_temperature_dependent(void);
void test_nlgeom_mpc(void);
void test_nlgeom_centrifugal(void);
void test_nlgeom_dsload_pressure(void);
void test_nlgeom_temperature_output(void);
void test_nlgeom_rotation_output(void);
int shell_temperature_coordinates(const char *type, double coords[8][2]);
int build_beam_temperature_input(char *buffer, size_t size, const char *type, int constrained, int temperature_dependent);
int build_shell_temperature_input(char *buffer, size_t size, const char *type, int constrained, int temperature_dependent);
void test_nlgeom_nonsolid_temperature_truss(void);
void test_nlgeom_nonsolid_temperature_beams(void);
void test_nlgeom_nonsolid_temperature_shells(void);
void test_nlgeom_nonsolid_temperature_direct(void);
void test_nlgeom_nonsolid_temperature_consistency(void);
void test_nlgeom_nonsolid_temperature_stiffness(void);
void test_nlgeom_nonsolid_temperature_errors(void);
void test_2d_nlgeom_element_types(void);
void test_2d_nlgeom_plane_stress_types(void);
void test_2d_nlgeom_rejections(void);
void test_2d_nlgeom_plane_strain_analytical(void);
void test_2d_nlgeom_plane_stress_analytical(void);
void test_2d_nlgeom_axisymmetric_analytical(void);
void test_2d_nlgeom_objectivity(void);
void check_2d_nlgeom_internal_tangent(const char *name, const char *mesh, const char *section, const double *u_local, const double *expected_strain, const double deformation[3][3], double volume);
void test_2d_nlgeom_tangent_energy(void);
void test_2d_nlgeom_loads_and_increments(void);
void test_2d_nlgeom_plane_stress_loads_and_increments(void);
void test_2d_nlgeom_results_output(void);
void test_2d_nlgeom_plane_stress_results_output(void);
int build_2d_axisym_cylinder_input(char *buffer, size_t size, int radial_count, double pressure);
void test_2d_nlgeom_thick_cylinder_and_cutback(void);
void test_2d_nlgeom_thermal_analytical(void);
void test_stage114_nlgeom_visco(void);
void test_stage115_nlgeom_c3d8i(void);

void test_2d_nlgeom_mpc(void);
void test_2d_nlgeom_geometry_errors(void);
int build_2d_axisym_patch_input(char *buffer, size_t size, const char *element_type, double radial_stretch, double axial_stretch);
int build_2d_axisym_cylinder_cax8_input(char *buffer, size_t size, int radial_count, double pressure);
void test_2d_reduced_nlgeom_types(void);
void test_2d_reduced_nlgeom_hourglass(void);
void test_2d_reduced_nlgeom_analytical(void);
void test_2d_reduced_nlgeom_loads_increments(void);
void test_2d_reduced_nlgeom_cylinder(void);
void test_2d_reduced_nlgeom_results_output(void);
void test_2d_hyperelastic_element_types(void);
void test_2d_hyperelastic_models(void);
void test_2d_hyperelastic_3d_consistency(void);
void test_2d_hyperelastic_plane_strain_analytical(void);
void test_2d_hyperelastic_plane_stress_analytical(void);
void test_2d_hyperelastic_axisymmetric_analytical(void);
void test_2d_hyperelastic_objectivity(void);
void check_2d_hyperelastic_tangent_energy( const char *name, const char *mesh, const char *section, const char *hyper_text, int plane_stress, int axisymmetric, double volume, const double deformation[3][3]);
void test_2d_hyperelastic_tangent_energy(void);
void test_2d_hyperelastic_large_deformation_types(void);
void test_2d_hyperelastic_loads_increments(void);
void test_2d_hyperelastic_output(void);
void test_2d_hyperelastic_rejections(void);
void check_2d_reduced_hyperelastic_zero_tangent(const char *name, const char *mesh, const char *section, const char *hyper_material);
void check_2d_reduced_hyperelastic_tangent( const char *name, const char *mesh, const char *section, const double *u_local, int dof_count);
void test_2d_reduced_hyperelastic_types(void);
void test_2d_reduced_hyperelastic_models(void);
void test_2d_reduced_hyperelastic_uniform_consistency(void);
void test_2d_reduced_hyperelastic_hourglass(void);
void test_2d_reduced_hyperelastic_analytical(void);
void test_2d_reduced_hyperelastic_loads_increments(void);
void test_2d_reduced_hyperelastic_output(void);
void test_2d_reduced_hyperelastic_rejections(void);
void test_2d_reduced_hyperelastic_cylinder(void);
int build_hyperfoam_cube_input(char *buffer, size_t size, const char *element_type, const char *material_text, const char *model_extra, const char *step_keyword, const char *static_text, const char *load_text, const char *output_text);
void test_hyperfoam_solid_overall(void);
double nl_kinematic_result_difference(const CcxStaticResult *a, const CcxStaticResult *b, ccx_int node_count, ccx_int element_count);
double nl_kinematic_result_scale(const CcxStaticResult *result, ccx_int node_count);
void test_kinematic_rotational_nonlinear(void);
void test_plane8r_nlgeom_and_plastic(void);
void test_nlgeom_follower_pressure(void);
void test_nlgeom_membrane(void);
void test_nlgeom_shell_follower(void);
void test_spring_nonlinear_internal(void);
void test_spring_nonlinear_springa_solve(void);
void test_spring_nonlinear_fixed_direction(void);
void test_spring_nonlinear_mixed(void);
void test_spring_nonlinear_increments(void);
void test_spring_nonlinear_temperature_internal(void);
void test_spring_nonlinear_temperature_solves(void);
void test_spring_nonlinear_temperature_mixed(void);
void test_spring_nonlinear_temperature_rejections(void);
void test_nlgeom_zero_free_spring(void);
void test_nlgeom_zero_free_solid_and_material(void);
void test_nlgeom_zero_free_contact(void);
void test_nlgeom_anisotropic_expansion_rejections(void);
void test_stage126_anisotropic_plastic_boundaries(void);
void test_stage127_anisotropic_creep_boundaries(void);
void test_stage132_gap_analytical(void);
void test_stage132_gap_nlgeom_solve(void);
void test_stage132_gap_rejections(void);
void test_stage136_nlgeom_rigid_kinematics(void);
void test_stage136_nlgeom_rigid_solve(void);
void test_stage136_nlgeom_rigid_small_rotation(void);
void test_stage136_nlgeom_rigid_rejections(void);
void test_stage140_nlgeom_beam_auto(void);
void test_stage140_nlgeom_straight_plane(void);
void test_stage141_linear_meanrot(void);
void test_stage141_nlgeom_meanrot(void);
void test_stage141_nlgeom_rejections(void);
void test_stage145_two_step_solid_continuation(void);
void test_stage145_two_step_load_change(void);
void test_stage145_dist_unilateral_constraint(void);
void test_stage146_element_remove_add_with_strain(void);
void test_stage146_element_change_rejections(void);
void test_stage147_three_step_stress_free(void);
void test_stage147_three_step_rejections(void);
void test_stage148_five_step_mech_fixed_op(void);
void test_stage148_four_step_add_dload_rejections(void);
void test_stage150_change_friction_solve(void);
void test_stage150_change_behavior_tied_linear(void);
void test_stage150_equation_contact_solve(void);
void test_stage150_solver_rejections(void);
void test_stage151_contact_pair_remove_add_solve(void);
void test_stage151_contact_temperature_three_step(void);
void test_stage154_multistep_contact_amplitude_solve(void);
void test_stage154_amplitude_time_base_and_persistence(void);
void test_stage154_amplitude_rejections(void);

#endif /* TEST_NLGEOM_COMMON_H */
