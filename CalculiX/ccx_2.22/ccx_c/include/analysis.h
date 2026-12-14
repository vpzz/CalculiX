#ifndef CCX_C_ANALYSIS_H
#define CCX_C_ANALYSIS_H

#include "model.h"

typedef struct CcxAnalysisSpec {
    int has_step;
    int has_static;
    int step_closed;
    double step_time;

    int node_file_u;
    int node_file_rf;
    int el_file_s;
    int el_file_noe;

    int el_print_s;
    double el_print_frequency;
    char el_print_elset[CCX_NAME_MAX];

    int node_print_u;
    int node_print_rf;
    double node_print_frequency;
    char node_print_nset[CCX_NAME_MAX];
} CcxAnalysisSpec;

typedef struct CcxStaticResult {
    double *displacements;
    double *reactions;
    double *element_stress;
    double *element_axial_stress;
    double *element_axial_force;
    double *nodal_stress;

    ccx_int free_dof_count;
    double max_free_residual;
} CcxStaticResult;

void ccx_analysis_spec_init(CcxAnalysisSpec *spec);
void ccx_static_result_init(CcxStaticResult *result);
void ccx_static_result_free(CcxStaticResult *result);

int ccx_analyze_static(const CcxModel *model, const CcxAnalysisSpec *spec,
                       CcxStaticResult *result, CcxError *error);

#endif
