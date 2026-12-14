#ifndef CCX_C_MODEL_H
#define CCX_C_MODEL_H

#include "ccx_types.h"

typedef struct CcxNode {
    ccx_int id;
    double xyz[3];
} CcxNode;

typedef struct CcxElement {
    ccx_int id;
    ccx_int node_index[2];
    ccx_int section_index;
} CcxElement;

typedef struct CcxMaterial {
    ccx_int id;
    char name[CCX_NAME_MAX];
    double young;
    double poisson;
    int elastic_defined;
} CcxMaterial;

typedef struct CcxSection {
    ccx_int material_index;
    double area;
    char elset[CCX_NAME_MAX];
} CcxSection;

typedef struct CcxConstraint {
    ccx_int node_index;
    unsigned int dof_mask;
} CcxConstraint;

typedef struct CcxLoad {
    ccx_int node_index;
    int dof;
    double value;
} CcxLoad;

typedef struct CcxIdSet {
    char name[CCX_NAME_MAX];
    ccx_int *ids;
    ccx_int count;
    size_t capacity;
} CcxIdSet;

typedef struct CcxModel {
    CcxNode *nodes;
    ccx_int node_count;
    size_t node_capacity;

    CcxElement *elements;
    ccx_int element_count;
    size_t element_capacity;

    CcxMaterial *materials;
    ccx_int material_count;
    size_t material_capacity;

    CcxSection *sections;
    ccx_int section_count;
    size_t section_capacity;

    CcxConstraint *constraints;
    ccx_int constraint_count;
    size_t constraint_capacity;

    CcxLoad *loads;
    ccx_int load_count;
    size_t load_capacity;

    CcxIdSet *node_sets;
    ccx_int node_set_count;
    size_t node_set_capacity;

    CcxIdSet *element_sets;
    ccx_int element_set_count;
    size_t element_set_capacity;
} CcxModel;

void ccx_model_init(CcxModel *model);
void ccx_model_free(CcxModel *model);

int ccx_model_add_node(CcxModel *model, ccx_int id, const double xyz[3], CcxError *error);
int ccx_model_add_element(CcxModel *model, ccx_int id, ccx_int node1_index,
                          ccx_int node2_index, CcxError *error);
int ccx_model_add_material(CcxModel *model, const char *name, CcxError *error);
int ccx_model_set_elastic(CcxModel *model, ccx_int material_index, double young,
                          double poisson, CcxError *error);
int ccx_model_add_section(CcxModel *model, const char *elset_name,
                          const char *material_name, double area, CcxError *error);
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, CcxError *error);
int ccx_model_add_load(CcxModel *model, ccx_int node_index, int dof, double value,
                       CcxError *error);

ccx_int ccx_model_find_node(const CcxModel *model, ccx_int id);
ccx_int ccx_model_find_element(const CcxModel *model, ccx_int id);
ccx_int ccx_model_find_material(const CcxModel *model, const char *name);
ccx_int ccx_model_find_node_set(const CcxModel *model, const char *name);
ccx_int ccx_model_find_element_set(const CcxModel *model, const char *name);

int ccx_model_add_node_set(CcxModel *model, const char *name, ccx_int *set_index,
                           CcxError *error);
int ccx_model_add_element_set(CcxModel *model, const char *name, ccx_int *set_index,
                              CcxError *error);
int ccx_model_add_node_to_set(CcxModel *model, ccx_int set_index, ccx_int node_id,
                              CcxError *error);
int ccx_model_add_element_to_set(CcxModel *model, ccx_int set_index, ccx_int element_id,
                                 CcxError *error);

int ccx_model_constrained(const CcxModel *model, ccx_int node_index, int dof);

#endif
