/*
 * solids 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_SOLIDS_COMMON_H
#define TEST_SOLIDS_COMMON_H

#include "analysis.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SOLID_REQUIRE(condition, message)                                     \
    do {                                                                      \
        ++g_solid_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_solid_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define SOLID_CHECK(condition, message)                                       \
    do {                                                                      \
        ++g_solid_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_solid_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 当前测试累计检查数和失败数，用于汇总测试结果。 */
extern int g_solid_checks;
extern int g_solid_failures;
/* 测试工作目录，默认使用当前目录。 */
extern const char *g_solid_workdir;
/* 轴对称实体单元测试使用的类型，含完全积分和减缩积分类型。 */
extern const CcxElementType axisym_test_types[6];
/* 测试中使用的圆周率常数。 */
extern const double solid_test_pi;
/* 单元测试覆盖的全部实体类型。 */
extern const CcxElementType solid_test_types[18];
/* 标准单位三角形、四边形、四面体和六面体节点坐标表。 */
extern const double tri_unit_coords[6][3];
extern const double quad_unit_coords[8][3];
extern const double tet_unit_coords[10][3];
extern const double hex_unit_coords[20][3];
/* C3D6/C3D15 楔形单元节点坐标表，与单元类型节点顺序一致。 */
extern const double wedge6_coords[6][3];
extern const double wedge15_coords[15][3];
/* C3D20R 外推检查使用的 20 节点自然坐标表，与 HEX20 节点顺序一致。 */
extern const double c3d20r_node_natural[20][3];

int solid_test_is_plane_strain(CcxElementType type);
int create_unit_geometry(CcxElementType type, double thickness, CcxSolidGeometry *geometry);
int create_axisym_geometry(CcxElementType type, double radial_offset, double thickness, CcxSolidGeometry *geometry);
void test_axisym_types_and_shape(void);
void test_axisym_patch_and_stiffness(void);
void run_axisym_thermal_case(const char *case_name, CcxElementType type);
void test_axisym_thermal_static_inputs(void);
void run_axisym_cylinder_case(const char *case_name, const char *input, int node_count, double tolerance);
void test_axisym_pressure_static_inputs(void);
void run_centrifugal_plane_bar(const char *case_name, const char *type_name, int plane_strain);
void test_centrifugal_plane_bar(void);
void run_centrifugal_axisym_case(const char *case_name, const char *input, int node_count, double tolerance);
void test_centrifugal_axisym_cylinder(void);
void test_axisym_errors(void);
double max_matrix_vector_product(const double *matrix, const double *vector, int n);
void test_shape_partition(void);
void test_rigid_body_modes(void);
void test_constant_strain_patch(void);
void test_pressure_resultants(void);
void test_body_load_resultants(void);
void test_centrifugal_solid_modules(void);
void test_thermal_expansion_patch(void);
void test_node_extrapolation_constant(void);
void test_c3d20r_reduced_integration(void);
void test_c3d20r_extrapolation_field(void);
int parse_solid_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
void test_c3d8_pressure_input(void);
void test_dsload_solid_inputs(void);
void test_c3d8_gravity_input(void);
void test_c3d8_temperature_input(void);
void test_reduced_hourglass_stiffness(void);
void test_reduced_static_inputs(void);
double geometry_component(const CcxModel *model, int node, int axis);
int solid_parse_material_block(const char *name, const char *material_block);
void test_temperature_dependent_parser(void);
void test_solid_temperature_properties(void);
void test_temperature_dependent_static_inputs(void);
void test_axisym_reduced_hourglass_and_extrapolation(void);
void check_axisym_section_input(const char *case_name, CcxElementType type, const char *data_lines, int expect_success);
void test_axisym_section_and_prescribed_displacement(void);
void test_axisym_reduced_load_quadrature(void);
void test_mass_solid_input(void);
int create_anisotropic_test_geometry(CcxElementType type, CcxSolidGeometry *geometry, CcxError *error);
void test_anisotropic_elastic_elements(void);
void test_anisotropic_element_results(void);
void test_anisotropic_solid_loads_and_rejections(void);
void test_anisotropic_static_inputs(void);
int build_orientation_probe_material(CcxMaterial *material, const double constants[9], CcxError *error);
void test_orientation_solid_elements(void);
void test_orientation_static_inputs(void);
void test_cylindrical_orientation_axes(void);
void test_cylindrical_orientation_elements(void);
void test_cylindrical_orientation_static_inputs(void);
void test_cylindrical_orientation_loads_and_rejections(void);
double distribution_result_difference(const CcxModel *model, const CcxStaticResult *left, const CcxStaticResult *right);
void test_distribution_static_inputs(void);
void test_distribution_all_solid_types(void);
int build_engineering_probe_material(CcxMaterial *material, const double constants[9], CcxError *error);
void test_engineering_static_inputs(void);
void test_engineering_all_solid_types(void);
void test_2d_anisotropic_types_and_stiffness(void);
void test_2d_anisotropic_integration_results(void);
void test_2d_anisotropic_static_types(void);
void test_2d_anisotropic_mass_and_loads(void);
void test_2d_anisotropic_rejections(void);
void test_2d_orientation_matrices(void);
void test_2d_orientation_thermal_and_hourglass(void);
void test_2d_orientation_cax_equivalence(void);
void test_3d_anisotropic_free_expansion_types(void);
void test_3d_anisotropic_constrained_stress(void);
void test_3d_orientation_thermal_rotation(void);
void test_3d_cylindrical_thermal_rotation(void);
void test_3d_anisotropic_temperature_and_output(void);
void test_2d_anisotropic_free_expansion_types(void);
void test_2d_anisotropic_constrained_stress(void);
void test_2d_anisotropic_temperature_and_output(void);
void test_section_print_solid_types(void);
void test_section_print_bending_and_torque(void);
void test_section_print_output_and_nonlinear(void);
void test_section_print_errors(void);
void test_plane8r_uniaxial_and_outputs(void);
void test_plane8r_pressure_surface_and_compare(void);
void test_plane8r_extrapolation(void);
void test_plane8r_thermal_and_anisotropic(void);
void test_plane8r_modal_dynamic_buckling(void);
void test_solid_nodal_thickness_modules(void);
void test_solid_nodal_thickness_static_modal(void);
void test_stage98_solid_energy(void);
void test_solid_follower_pressure(void);
void test_stage115_c3d8i_module(void);
void test_stage115_c3d8i_cantilever_and_output(void);
void test_stage123_transform_cases(void);
void test_stage126_anisotropic_plastic_solids(void);
void test_stage127_anisotropic_creep_solids(void);
void test_stage134_solid_section_change_solve(void);
void test_stage134_load_persistence_and_addition(void);
void test_stage134_boundary_op_new_solve(void);
void test_stage134_two_step_output(void);
void test_stage134_solver_change_errors(void);
void test_stage137_free_expansion_and_zero(void);
void test_stage137_constrained_analytic_stress(void);
void test_stage137_two_step_accumulation_and_output(void);
void test_stage137_unsupported_combinations(void);
void test_stage138_conduction_loads(void);
void test_stage138_c3d20r_output_and_reduced(void);
void test_stage139_radiation_analytic(void);
void test_stage139_radiation_errors(void);
void test_stage139_plane_cax_conduction(void);
void test_stage142_t2d2_analytic(void);
void test_stage142_t2d2_errors(void);
void test_stage142_t3d3_linear(void);
void test_stage142_t3d3_nlgeom(void);
void test_stage142_t3d3_errors(void);
void test_stage143_transient_consistent_capacity(void);
void test_stage143_transient_film_and_ramp(void);
void test_stage143_transient_cax(void);
void test_stage143_transient_output(void);
void test_stage143_transient_errors(void);
void test_stage144_steady_forced_film(void);
void test_stage144_transient_forced_step(void);
void test_stage144_transient_forced_ramp(void);
void test_stage144_errors(void);
void test_stage149_free_analytic(void);
void test_stage149_fixed_stress_and_output(void);
void test_stage149_nonuniform_and_zero_regression(void);
void test_stage149_unsupported_combinations(void);
void test_stage153_steady_gap_analytic(void);
void test_stage153_transient_contact(void);
void test_stage153_c3d8i_equivalence(void);
void test_stage153_contact_errors(void);
void test_stage155_coupled_no_contact(void);
void test_stage155_coupled_contact(void);
void test_stage155_coupled_errors(void);
void test_stage156_steady_free_expansion(void);
void test_stage156_steady_constrained_stress(void);
void test_stage156_mixed_two_step(void);
void test_stage156_steady_errors(void);
void test_stage161_frd_strain_and_connectivity(void);

#endif /* TEST_SOLIDS_COMMON_H */
