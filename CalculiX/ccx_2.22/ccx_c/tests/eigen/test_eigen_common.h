/*
 * eigen 测试程序内部共享声明。
 * 集中放置头文件包含、测试断言宏、共享计数与工作目录声明、
 * 共享测试常量和数据、测试辅助函数及测试函数声明。
 */
#ifndef TEST_EIGEN_COMMON_H
#define TEST_EIGEN_COMMON_H

#include "analysis.h"
#include "element.h"
#include "input.h"
#include "material.h"
#include "model.h"
#include "output.h"
#include "shell.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define EIGEN_REQUIRE(condition, message)                                    \
    do {                                                                      \
        ++g_eigen_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_eigen_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
            return;                                                           \
        }                                                                     \
    } while (0)
#define EIGEN_CHECK(condition, message)                                      \
    do {                                                                      \
        ++g_eigen_checks;                                                     \
        if (!(condition)) {                                                   \
            ++g_eigen_failures;                                               \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, message); \
        }                                                                     \
    } while (0)

/* 当前阶段4测试累计检查数和失败数。 */
extern int g_eigen_checks;
extern int g_eigen_failures;
extern const char *g_eigen_workdir;

int parse_eigen_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_eigen_case(const char *name, const char *text, CcxModel *model, CcxAnalysisSpec *spec, CcxEigenResult *result, CcxError *error);
int parse_beam_case(const char *name, const char *step_block, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_beam_case(const char *name, const char *step_block, CcxModel *model, CcxAnalysisSpec *spec, CcxEigenResult *result, CcxError *error);
void test_element_matrices(void);
void test_truss_frequency(void);
void test_temperature_dependent_eigen(void);
void test_beam_eigen(void);
void test_dsload_eigen(void);
char *eigen_read_text(const char *path);
int eigen_count_text(const char *text, const char *needle);
int eigen_close(double first, double second, double relative_tolerance);
const char *eigen_dat_rows_start(const char *text, const char *header);
const char *eigen_dat_row_pointer(const char *text, const char *header, int row);
int eigen_dat_block_rows(const char *text, const char *header);
int eigen_dat_node_row(const char *text, const char *header, int row, ccx_int *node_id, double values[3]);
int eigen_dat_element_row(const char *text, const char *header, int row, ccx_int *element_id, ccx_int *point, double values[6]);
const char *eigen_frd_row_pointer(const char *text, const char *header, int row);
int eigen_frd_node_row(const char *text, const char *header, int row, ccx_int *node_id, double *values, int nvalues);
int eigen_frd_mode_numbers(const char *text, ccx_int *modes, int max);
int eigen_expect_error(const char *name, const char *text, const char *needle);
void test_eigen_errors(void);
void test_rigid_body_eigen(void);
void test_axisym_reduced_frequency(void);
void test_nodal_thickness_eigen(void);
void test_shell_offset_eigen(void);
void test_shell_variable_offset_eigen(void);
void test_beam_offset_eigen(void);
void test_beam_pipe_box_offset_eigen(void);
void test_eigen_output_parser(void);
void test_eigen_output_numerical(void);
void test_eigen_output_blocks(void);
int parse_beam_rigid_case(const char *name, const char *step_block, double ref_x, CcxModel *model, CcxAnalysisSpec *spec, CcxError *error);
int run_beam_rigid_case(const char *name, const char *step_block, double ref_x, CcxModel *model, CcxAnalysisSpec *spec, CcxEigenResult *result, CcxError *error);
void test_rigid_body_rotational_eigen(void);
void test_kinematic_rotational_eigen(void);
void test_mass_eigen(void);
void test_anisotropic_eigen(void);
void test_orientation_anisotropic_eigen(void);
void test_distribution_eigen(void);
void test_engineering_eigen(void);
void test_cylindrical_orientation_eigen(void);
void test_2d_anisotropic_eigen(void);
void test_spring_nonlinear_eigen(void);
void test_eigen_empty_print_and_zero_free(void);
void test_eigen_preload_print_output(void);
void test_modal_storage_and_normalization(void);
void test_eigen_steady_state_storage(void);
void test_eigen_modal_mass_tables(void);
void test_perturbation_truss_analytic(void);
void test_equation_remove_eigen(void);
void test_boundary_op_eigen(void);
void test_stage115_c3d8i_frequency(void);
void test_stage117_truss_nlgeom_tangent(void);
void test_stage117_spring_nlgeom_tangent(void);
void test_buckling_arpack_mode4(void);

#endif /* TEST_EIGEN_COMMON_H */
