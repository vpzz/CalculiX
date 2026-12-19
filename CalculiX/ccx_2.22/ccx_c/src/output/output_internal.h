/*
 * 结果输出模块内部头文件。
 * 声明拆分后的模块内部共享类型、常量和跨源文件辅助函数，不对外公开。
 */

#ifndef OUTPUT_INTERNAL_H
#define OUTPUT_INTERNAL_H

#include "output.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 动态 FRD 结果块的节点选择过滤集合。
 * mask 为 NULL 表示输出全部外部节点；否则按模型节点数组索引保存掩码。
 */
typedef struct CcxFrdNodeSelection {
    unsigned char *mask;
    size_t count;
} CcxFrdNodeSelection;

/* 模块内部跨文件函数声明。 */
int write_text(FILE *stream, const char *format, ...);
int open_output_file(const char *base, const char *suffix, FILE **file,
                     CcxError *error);
int close_output_file(FILE *file, const char *name, CcxError *error);
int write_sta_file(const CcxAnalysisSpec *spec,
                   const CcxStaticResult *result, FILE *file,
                   CcxError *error);
int write_cvg_file(const CcxStaticResult *result, FILE *file,
                   CcxError *error);
int write_dat_eigen_file(const CcxModel *model,
                         const CcxAnalysisSpec *spec,
                         const CcxEigenResult *result, FILE *file,
                         CcxError *error);
int write_frd_mesh(const CcxModel *model, FILE *file, CcxError *error);
int write_frd_step_header(const CcxModel *model, const CcxAnalysisSpec *spec, FILE *file, CcxError *error);
int write_frd_file(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, FILE *file, CcxError *error);
int write_frd_static_blocks(const CcxModel *model,
                            const CcxAnalysisSpec *spec,
                            const CcxStaticResult *result, FILE *file,
                            CcxError *error);
int write_frd_two_static_file(const CcxModel *model,
                              const CcxAnalysisSpec *first_spec,
                              const CcxStaticResult *first_result,
                              const CcxAnalysisSpec *second_spec,
                              const CcxStaticResult *second_result,
                              FILE *file, CcxError *error);
int write_frd_nlgeom_two_step_file(const CcxModel *first_model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first_result,
                                   const CcxModel *second_model,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second_result,
                                   double first_period, FILE *file,
                                   CcxError *error);
int write_frd_nlgeom_three_step_file(
    const CcxModel *first_model, const CcxAnalysisSpec *first_spec,
    const CcxStaticResult *first_result, const CcxModel *second_model,
    const CcxAnalysisSpec *second_spec,
    const CcxStaticResult *second_result, const CcxModel *third_model,
    const CcxAnalysisSpec *third_spec, const CcxStaticResult *third_result,
    double first_period, double second_period, FILE *file, CcxError *error);
int write_frd_nlgeom_multi_step_file(
    const CcxModel *const *models, const CcxAnalysisSpec *const *specs,
    const CcxStaticResult *const *results, const double *time_offsets,
    int step_count, FILE *file, CcxError *error);
void apply_print_snapshot(CcxAnalysisSpec *target,
                          const CcxPreloadPrintSpec *snapshot);
int write_sta_geometric_steps_file(
    const double *time_offsets, const CcxStaticResult *const *results,
    int step_count, FILE *file, CcxError *error);
int write_cvg_geometric_steps_file(
    const CcxStaticResult *const *results, int step_count, FILE *file,
    CcxError *error);
void inherit_two_step_file_requests(CcxAnalysisSpec *second,
                                    const CcxAnalysisSpec *first);
void inherit_dat_print_requests(CcxAnalysisSpec *target,
                                const CcxAnalysisSpec *previous);
int dynamic_output_due(ccx_int increment, ccx_int final_increment, int frequency);
int write_frd_dynamic_file(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, FILE *file, CcxError *error);
int write_frd_static_explicit_file(const CcxModel *model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first_result,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second_result,
                                   FILE *file, CcxError *error);
int ccx_frd_build_selection(const CcxModel *model, const char *nset_name,
                            const char *elset_name,
                            CcxFrdNodeSelection *selection, CcxError *error);
void ccx_frd_selection_free(CcxFrdNodeSelection *selection);
int ccx_frd_selection_contains(const CcxFrdNodeSelection *selection,
                               size_t node_index);
int write_frd_steady_file(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxSteadyStateResult *result, FILE *file, CcxError *error);
int printed_node_at(const CcxModel *model, const CcxAnalysisSpec *spec, size_t position, ccx_int *node_index, CcxError *error);
int printed_node_count(const CcxModel *model, const CcxAnalysisSpec *spec, size_t *count, CcxError *error);
int write_dat_rotation_values(const CcxModel *model, const CcxAnalysisSpec *spec, const double *values, size_t stride, size_t offset, double time, FILE *file, CcxError *error);
int write_dat_stress(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, double time, FILE *file, CcxError *error);
int write_dat_coordinates(const CcxModel *model, const CcxAnalysisSpec *spec, double time, FILE *file, CcxError *error);
int write_dat_strain(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, double time, FILE *file, CcxError *error);
int write_dat_mechanical_strain(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, double time, FILE *file, CcxError *error);
int write_dat_centrifugal(const CcxModel *model, const CcxAnalysisSpec *spec, double time, FILE *file, CcxError *error);
double output_node_total_temperature(const CcxModel *model, const CcxAnalysisSpec *spec, ccx_int node_index);
int write_dat_temperature(const CcxModel *model, const CcxAnalysisSpec *spec, double time, int initial_only, FILE *file, CcxError *error);
int write_dat_peeq(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, double time, FILE *file, CcxError *error);
int write_dat_energy_density(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result, double time,
                             FILE *file, CcxError *error);
int contact_print_selected(const CcxModel *model,
                           const CcxAnalysisSpec *spec,
                           const CcxContactStatus *status,
                           int *include, CcxError *error);
int contact_status_slave_point(const CcxModel *model,
                               const CcxStaticResult *result,
                               const CcxContactStatus *status,
                               double point[3], CcxError *error);
void format_fortran_e14_7(double value, char *buffer, size_t size);
int write_dat_section_prints(const CcxModel *model,
                             const CcxAnalysisSpec *spec,
                             const CcxStaticResult *result,
                             int preceding_block, FILE *file,
                             CcxError *error);
int write_dat_contact_extended(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxStaticResult *result, FILE *file,
                               CcxError *error);
int write_dat_file(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, FILE *file, CcxError *error);
int write_dat_nlgeom_increments(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                const CcxStaticResult *result, FILE *file,
                                double time_offset, int step_number,
                                CcxError *error);
int write_dat_coupled_steady_increment(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       const CcxStaticResult *result,
                                       FILE *file, int step_number,
                                       ccx_int increment_number,
                                       int write_step_header,
                                       CcxError *error);
int write_dat_dynamic_file(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxStaticResult *result, FILE *file, CcxError *error);
int write_dat_static_explicit_file(const CcxModel *model,
                                   const CcxAnalysisSpec *first_spec,
                                   const CcxStaticResult *first,
                                   const CcxAnalysisSpec *second_spec,
                                   const CcxStaticResult *second, FILE *file,
                                   CcxError *error);
int eigen_mode_output_due(ccx_int mode_index, double frequency);
int write_dat_eigen_mode(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxEigenResult *result, ccx_int mode, FILE *file, CcxError *error);
int write_dat_eigen_modal_mass(const CcxEigenResult *result, FILE *file, CcxError *error);
int write_frd_eigen_mode(const CcxModel *model, const CcxAnalysisSpec *spec, const CcxEigenResult *result, ccx_int mode, FILE *file, CcxError *error);

#endif /* OUTPUT_INTERNAL_H */
