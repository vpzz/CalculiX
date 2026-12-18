/*
 * material 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_MATERIAL_COMMON_H
#define TEST_MATERIAL_COMMON_H

#include "analysis.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "material_nl.h"
#include "model.h"
#include "output.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MAT_REQUIRE(condition, message)                                      \
    do {                                                                      \
        ++g_mat_checks;                                                       \
        if (!(condition)) {                                                   \
            ++g_mat_failures;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define MAT_CHECK(condition, message)                                        \
    do {                                                                      \
        ++g_mat_checks;                                                       \
        if (!(condition)) {                                                   \
            ++g_mat_failures;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/*
 * 二维（平面应变与轴对称）小应变 J2 塑性测试共用的材料与网格文本。
 */
#define material_2d_j2_isotropic \
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" \
    "*PLASTIC\n200.,0.\n300.,0.1\n"

#define material_2d_j2_kinematic \
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" \
    "*PLASTIC,HARDENING=KINEMATIC\n200.,0.\n300.,0.1\n"

#define material_2d_j2_combined \
    "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n" \
    "*PLASTIC,HARDENING=COMBINED\n200.,0.\n400.,0.1\n" \
    "*CYCLIC HARDENING\n200.,0.\n300.,0.1\n"

#define material_2d_elastic "*MATERIAL,NAME=M\n*ELASTIC\n200000.,0.3\n"

/*
 * 二维塑性测试默认的节点/单元打印块：全部节点位移和反力、全部单元应力
 * 应变和等效塑性应变。
 */
#define print_block_2d_default "*NODE PRINT,NSET=NALL\nU,RF\n*EL PRINT,ELSET=EALL\nS,E,PEEQ\n"

/*
 * 两单元平面应变条带网格：长度 2、高度 1、厚度 1，节点集 LEFT 和 RIGHT。
 * NALL 为全部 6 个节点，用于整体约束和输出。
 */
#define plane_strip_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n" \
    "*ELEMENT,TYPE=CPE4,ELSET=EALL\n" \
    "1,1,2,5,4\n2,2,3,6,5\n" \
    "*NSET,NSET=LEFT\n1,4\n" \
    "*NSET,NSET=RIGHT\n3,6\n"

#define plane_strip_section_2d "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n1.\n"

/*
 * 两单元平面应力 CPS4 条带网格：与平面应变条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
#define plane_stress_strip_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n" \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n" \
    "1,1,2,5,4\n2,2,3,6,5\n" \
    "*NSET,NSET=LEFT\n1,4\n" \
    "*NSET,NSET=RIGHT\n3,6\n"

/*
 * 两单元平面应力 CPS4R 条带网格：与平面应力条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
#define plane_stress_cps4r_strip_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n" \
    "*ELEMENT,TYPE=CPS4R,ELSET=EALL\n" \
    "1,1,2,5,4\n2,2,3,6,5\n" \
    "*NSET,NSET=LEFT\n1,4\n" \
    "*NSET,NSET=RIGHT\n3,6\n"

/*
 * 两单元平面应变 CPE4R 条带网格：与平面应变条带几何相同，长度 2、高度 1、
 * 厚度 1，节点集 LEFT 和 RIGHT。
 */
#define plane_strain_cpe4r_strip_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,2,0\n4,0,1\n5,1,1\n6,2,1\n" \
    "*ELEMENT,TYPE=CPE4R,ELSET=EALL\n" \
    "1,1,2,5,4\n2,2,3,6,5\n" \
    "*NSET,NSET=LEFT\n1,4\n" \
    "*NSET,NSET=RIGHT\n3,6\n"

/*
 * 单 CPS4 平面应力单元网格：单位正方形，节点集 LEFT、BOT 和 RIGHT，
 * 用于自由热膨胀等需要最小约束的算例。
 */
#define plane_stress_quad_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,1,1\n4,0,1\n" \
    "*ELEMENT,TYPE=CPS4,ELSET=EALL\n" \
    "1,1,2,3,4\n" \
    "*NSET,NSET=LEFT\n1,4\n" \
    "*NSET,NSET=BOT\n1,2\n" \
    "*NSET,NSET=RIGHT\n2,3\n"

/*
 * 单 CPS8 平面应力单元网格：单位正方形，边中点按 CPS8 顺序编号，节点集
 * LEFT、BOT 和 RIGHT。
 */
#define plane_stress_cps8_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0\n2,1,0\n3,1,1\n4,0,1\n" \
    "5,0.5,0\n6,1,0.5\n7,0.5,1\n8,0,0.5\n" \
    "*ELEMENT,TYPE=CPS8,ELSET=EALL\n" \
    "1,1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=LEFT\n1,4,8\n" \
    "*NSET,NSET=BOT\n1,2,5\n" \
    "*NSET,NSET=RIGHT\n2,3,6\n"

/*
 * 两单元三维立方体条带网格：与平面应变条带同构，沿 x 长 2、y 和 z 各 1，
 * 节点集 LEFT 和 RIGHT，用于与平面应变同应变路径比较。
 */
#define solid_strip_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,0,0,0\n2,0,0,1\n3,0,1,0\n4,0,1,1\n" \
    "5,1,0,0\n6,1,0,1\n7,1,1,0\n8,1,1,1\n" \
    "9,2,0,0\n10,2,0,1\n11,2,1,0\n12,2,1,1\n" \
    "*ELEMENT,TYPE=C3D8,ELSET=EALL\n" \
    "1,1,3,4,2,5,7,8,6\n" \
    "2,5,7,8,6,9,11,12,10\n" \
    "*NSET,NSET=LEFT\n1,2,3,4\n" \
    "*NSET,NSET=RIGHT\n9,10,11,12\n"

#define solid_strip_section_2d "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"

/*
 * 单 CAX4 轴对称网格：半径 1 到 2、轴向长度 1，节点集 BOT 和 TOP。
 */
#define axisym_quad_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n" \
    "*ELEMENT,TYPE=CAX4,ELSET=EALL\n1,1,2,3,4\n" \
    "*NSET,NSET=BOT\n1,2\n" \
    "*NSET,NSET=TOP\n3,4\n"

#define axisym_quad_section_2d "*SOLID SECTION,ELSET=EALL,MATERIAL=M\n"

/*
 * 单 CAX4R 轴对称网格：半径 1 到 2、轴向长度 1，节点集 BOT 和 TOP。
 */
#define axisym_cax4r_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n" \
    "*ELEMENT,TYPE=CAX4R,ELSET=EALL\n1,1,2,3,4\n" \
    "*NSET,NSET=BOT\n1,2\n" \
    "*NSET,NSET=TOP\n3,4\n"

/*
 * 单 CAX8R 轴对称网格：半径 1 到 2、轴向长度 1，边中点按 CAX8 顺序编号，
 * 节点集 BOT 和 TOP。
 */
#define axisym_cax8r_mesh_2d \
    "*NODE,NSET=NALL\n" \
    "1,1,0\n2,2,0\n3,2,1\n4,1,1\n" \
    "5,1.5,0\n6,2,0.5\n7,1.5,1\n8,1,0.5\n" \
    "*ELEMENT,TYPE=CAX8R,ELSET=EALL\n1,1,2,3,4,5,6,7,8\n" \
    "*NSET,NSET=BOT\n1,2,5\n" \
    "*NSET,NSET=TOP\n3,4,7\n"

/* 当前测试累计检查数和失败数。 */
extern int g_mat_checks;
extern int g_mat_failures;
extern const char *g_mat_workdir;

int append_format(char *buffer, size_t size, size_t *used, const char *format, ...);
int file_contains(const char *path, const char *needle);
int read_frd_last_scalar_block(const char *path, const char *block, const CcxModel *model, double *values);
int parse_mat_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_mat_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxStaticResult *result, CcxError *error);
int build_cube_case(char *buffer, size_t size, const char *material_block, const char *amplitude_block, const char *step_options, const char *static_line, const char *cload_options, double total_load);
int switch_cube_to_c3d8r(char *text, size_t size);
int switch_cube_static_direct(char *text, size_t size);
int insert_cube_step_block(char *text, size_t size, const char *block);
int uniaxial_plastic_state(const CcxMaterial *material, double total_axial_strain, double young, double *plastic_strain, double *stress);
void fill_uniaxial_strain(double total_axial_strain, double plastic_strain, double stress, double young, double poisson, double strain[6]);
int build_2d_case(char *buffer, size_t size, const char *mesh_block, const char *material_block, const char *section_block, const char *boundary_block, const char *amplitude_block, const char *step_options, const char *step_keyword, const char *static_line, const char *cload_block, const char *step_extra_block, const char *print_block, const char *file_block);
int build_2d_type_case(char *buffer, size_t size, const char *element_type, const char *material_block, const char *step_options);
int build_2d_reduced_hourglass_case(char *buffer, size_t size, const char *element_type, const char *material_block, int linear);
int evaluate_material_point(const CcxModel *model, double temperature, const double strain[6], CcxMaterialPointResult *result, CcxError *error);
int replay_2d_axial_strain(const CcxModel *model, const CcxStaticResult *result, double peak_strain, int use_amplitude, double initial_temperature, double temperature_change, CcxMaterialPointResult *final_result, CcxError *error);
int solve_axisym_radial_strain(const CcxMaterial *material, double axial_strain, double *radial_strain, CcxMaterialPointResult *result, CcxError *error);
int solve_plane_stress_uniaxial( const CcxMaterial *material, const CcxMaterialHistory *old_history, double axial_strain, double time_increment, double analysis_time, double *lateral_strain, double *out_of_plane_strain, CcxMaterialPointResult *result, CcxError *error);
int replay_plane_stress_axial_fixed_y( const CcxModel *model, const CcxStaticResult *result, double peak_strain, double initial_temperature, double temperature_change, double *final_out_of_plane_total, CcxMaterialPointResult *final_result, CcxError *error);
double plane_stress_relative_mises(const double stress[6], const double back_stress[6]);
void test_material_point_j2(void);
void test_johnson_cook_parser(void);
void test_johnson_cook_material_point(void);
void test_johnson_cook_cube_and_tangent(void);
void test_material_point_neo_hooke(void);
void test_material_point_hyperelastic_models(void);
void expect_parse_error(const char *name, const char *text, const char *needle, const char *description);
void test_material_parser(void);
void test_hyperfoam_parser_and_combinations(void);
void check_plastic_cube_peak(const CcxStaticResult *result);
void test_plastic_cube_cycle(void);
void test_plastic_cube_nlgeom(void);
void test_hyperelastic_cube(void);
int build_hardening_material(CcxModel *model, int combined, CcxError *error);
void test_material_point_kinematic_combined(void);
void test_hardening_parser_extensions(void);
void test_plastic_cube_hardening(void);
void test_peeq_print(void);
void test_peeq_file_output(void);
void test_reduced_material_cube(void);
void test_creep_parser_and_errors(void);
void test_creep_material_point(void);
void test_creep_cube(void);
void test_temperature_dependent_curve_parser(void);
void test_temperature_dependent_material_points(void);
void test_temperature_dependent_cubes(void);
int build_2d_contact_case_text(char *buffer, size_t size, int contact_pair, const char *element_type);
void test_2d_plastic_element_types(void);
void test_plane_strain_plastic_cycle_and_output(void);
void test_plane_strain_vs_3d_cyclic(void);
void test_axisymmetric_plastic_uniaxial_and_hoop(void);
void test_2d_plastic_temperature(void);
void test_2d_plastic_rejections(void);
void test_2d_plastic_linear_regression(void);
void test_plane_stress_element_types(void);
int build_plane_stress_model(CcxModel *model, int hardening, CcxError *error);
int plane_stress_tangent_shape_ok( const CcxMaterialPointResult *result);
void test_plane_stress_material_points(void);
void test_plane_stress_cycle_and_output(void);
void test_plane_stress_temperature(void);
double max_matrix_vector_residual(const double *matrix, const double *vector, int count);
double matrix_quadratic_form(const double *matrix, const double *vector, int count);
int build_axisym_cylinder_plastic_case(char *buffer, size_t size, const char *element_type);
void test_2d_reduced_plastic_element_types(void);
void test_2d_reduced_hourglass(void);
void test_2d_reduced_cycle_and_output(void);
void test_2d_reduced_axisym_and_cylinder(void);
void test_2d_reduced_temperature(void);
int build_2d_type_creep_load_case(char *buffer, size_t size, const char *element_type, const char *material_block, double total_force, int increments, const char *step_extra_block, const char *print_block, const char *file_block);
void creep_reference_state(int family, double sigma, double young, double poisson, double a, double n, double m, int increments, double dt, double stress[6], double strain[6]);
void creep_ip_field_error(const CcxStaticResult *result, const CcxModel *model, const double stress[6], const double strain[6], double *stress_error, double *strain_error);
void creep_nodal_field_error(const CcxStaticResult *result, const CcxModel *model, const double stress[6], const double strain[6], double *stress_error, double *strain_error);
double creep_displacement_error(const CcxModel *model, const CcxStaticResult *result, const double strain[6]);
void creep_reaction_sums(const CcxModel *model, const CcxStaticResult *result, double *sum_x, double *sum_y);
int build_2d_type_creep_disp_case(char *buffer, size_t size, const char *element_type, const char *material_block, double axial_strain, int increments, int fix_lateral, const char *step_extra_block, const char *print_block, const char *file_block);
void creep_reference_strain_control(int family, double axial_strain, double young, double poisson, double a, double n, double m, int increments, double dt, double stress[6], double strain[6]);
void test_2d_creep_element_types(void);
void test_2d_creep_constant_load(void);
void test_2d_creep_rejections(void);
void test_2d_creep_material_points(void);
void test_2d_creep_time_increments(void);
void test_2d_creep_temperature(void);
int build_axisym_cylinder_creep_case(char *buffer, size_t size, const char *element_type, const char *material_block);
void test_2d_creep_axisym_cylinder(void);
void test_2d_creep_reduced_hourglass(void);
void test_2d_creep_plane_strain_fixed_lateral(void);
void test_anisotropic_elastic_materials(void);
void test_anisotropic_temperature_and_orientation(void);
void test_engineering_constants_materials(void);
void test_cylindrical_orientation_materials(void);
void test_2d_anisotropic_matrices(void);
void test_2d_orthotropic_engineering_matrices(void);
void test_2d_anisotropic_temperature(void);
void test_anisotropic_expansion_material_vectors(void);
void test_thermal_strain_rotation_material(void);
void test_anisotropic_expansion_material_errors(void);
void test_stage88_2d_johnson_cook(void);
void test_stage88_softening(void);
void test_stage114_viscoplastic_material(void);
void test_stage114_2d_combined(void);
void test_stage126_anisotropic_plastic_material_points(void);
void test_stage127_anisotropic_creep_material_points(void);
void test_stage133_mohr_material_point(void);
void test_stage133_mohr_cube(void);
void test_stage133_mohr_rejections(void);

#endif /* TEST_MATERIAL_COMMON_H */
