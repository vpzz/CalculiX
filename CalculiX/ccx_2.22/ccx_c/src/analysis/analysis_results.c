/*
 * 线性静力、模态与屈曲分析：analysis_results 源文件。
 */

#include "analysis_internal.h"

/*
 * 初始化静力结果结构，所有指针置空。
 * result：待初始化的结果结构。
 */
void ccx_static_result_init(CcxStaticResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放静力结果结构占用的全部数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_static_result_free(CcxStaticResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->displacements);
    free(result->rotations);
    free(result->reactions);
    free(result->internal_forces);
    free(result->reaction_moments);
    free(result->element_stress);
    free(result->element_strain);
    free(result->element_mechanical_strain);
    free(result->element_local_stress);
    free(result->element_local_strain);
    free(result->element_local_mechanical_strain);
    free(result->element_ip_layer);
    free(result->element_ip_z);
    free(result->element_energy_density);
    free(result->element_internal_energy);
    free(result->element_volume);
    free(result->element_plastic_strain);
    free(result->element_equivalent_plastic_strain);
    free(result->element_axial_stress);
    free(result->element_axial_force);
    free(result->nodal_stress);
    free(result->nodal_section_forces);
    free(result->nodal_strain);
    free(result->nodal_mechanical_strain);
    free(result->nodal_energy_density);
    free(result->nodal_equivalent_plastic_strain);
    free(result->element_state_variables);
    free(result->nodal_state_variables);
    free(result->contact_statuses);
    free(result->element_ip_offset);
    free(result->element_ip_count);
    free(result->history_increments);
    free(result->history_times);
    free(result->history_iterations);
    free(result->history_residuals);
    free(result->dynamic_increments);
    free(result->dynamic_step_numbers);
    free(result->dynamic_times);
    free(result->dynamic_displacements);
    free(result->dynamic_velocities);
    free(result->dynamic_accelerations);
    free(result->dynamic_reactions);
    free(result->dynamic_energies);
    free(result->dynamic_total_internal_energy);
    free(result->dynamic_total_kinetic_energy);
    free(result->dynamic_total_volume);
    free(result->dynamic_element_internal_energy);
    free(result->dynamic_element_kinetic_energy);
    free(result->dynamic_element_volume);
    if (result->nl_snapshots != NULL) {
        ccx_int snapshot_index;

        for (snapshot_index = 0; snapshot_index < result->nl_snapshot_count;
             ++snapshot_index) {
            ccx_static_result_free(&result->nl_snapshots[snapshot_index]);
        }
        free(result->nl_snapshots);
    }
    free(result->nl_snapshot_times);
    ccx_static_result_init(result);
}

/*
 * 初始化模态或屈曲结果结构，所有指针置空。
 * result：待初始化的结果结构。
 */
void ccx_eigen_result_init(CcxEigenResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放模态或屈曲结果拥有的全部数组并清零，mode_results 数组按模态逐个释放
 * 其单元结果数组。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_eigen_result_free(CcxEigenResult *result)
{
    ccx_int mode;

    if (result == NULL) {
        return;
    }
    if (result->mode_results != NULL) {
        for (mode = 0; mode < result->mode_count; ++mode) {
            ccx_static_result_free(&result->mode_results[mode]);
        }
        free(result->mode_results);
    }
    ccx_static_result_free(&result->preload_result);
    if (result->prior_frequency != NULL) {
        ccx_eigen_result_free(result->prior_frequency);
        free(result->prior_frequency);
        result->prior_frequency = NULL;
        result->has_prior_frequency = 0;
    }
    free(result->eigenvalues);
    free(result->omegas);
    free(result->frequencies);
    free(result->mode_shapes);
    free(result->participation_factors);
    free(result->effective_modal_mass);
    free(result->effective_modal_mass_total);
    free(result->total_effective_mass);
    ccx_eigen_result_init(result);
}

/*
 * 用给定整体位移计算线性静力各单元的积分点应力、总应变和节点平均结果。
 * model：模型；global_solution：长度 6*node_count 的整体位移向量；
 * temperature_change：节点温度增量数组；temperature_total：节点总温度数组；
 * reaction_global：长度 6*node_count 的整体反力数组，供静力求解累加；
 * free_internal：自由方程内力数组；free_index、expansions：自由度映射；
 * result：已分配结果数组的静力结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或材料求值失败返回相应错误码。
 */
int analysis_collect_linear_results(
    const CcxModel *model,
    const double *global_solution,
    const double *temperature_change,
    const double *temperature_total,
    double *reaction_global,
    double *free_internal,
    const ccx_int *free_index,
    const CcxDofExpansion *expansions,
    int transform_variables,
    int compute_section_forces,
    CcxStaticResult *result,
    CcxError *error)
{
    size_t i;
    size_t j;
    double *node_weights = NULL;
    double *section_weights = NULL;
    double *stiffness = NULL;
    double *local_load = NULL;
    double *local_displacement = NULL;
    double *local_internal = NULL;
    double *global_displacement = NULL;
    CcxSolidPointResult points[27];
    CcxSolidPointResult *shell_point_heap = NULL;
    double *shell_weight_heap = NULL;
    size_t max_shell_points = 27;
    double point_stress_values[27 * CCX_SOLID_COMPONENTS];
    double point_strain_values[27 * CCX_SOLID_COMPONENTS];
    double point_mechanical_values[27 * CCX_SOLID_COMPONENTS];
    double point_energy_values[27];
    double initial_plastic_strain[27 * CCX_SOLID_COMPONENTS];
    int has_initial_plastic_strain;
    double initial_stress[27 * CCX_SOLID_COMPONENTS];
    int has_initial_stress;
    double local_nodal_stress[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_strain[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_mechanical[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_energy[CCX_MAX_ELEMENT_NODES];
    double section_internal[CCX_MAX_ELEMENT_DOFS];
    double section_values[CCX_MAX_ELEMENT_DOFS];
    double nodal_temperature[CCX_MAX_ELEMENT_NODES];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    const CcxElement *element;
    const CcxSection *section;
    const CcxElementTypeInfo *info;
    const CcxMaterial *material;
    CcxMaterial resolved_material;
    CcxTrussGeometry truss_geometry;
    CcxTruss3PointResult truss3_points[3];
    double truss3_coordinates[3][3];
    double truss3_stiffness[81];
    double truss3_average_stress[6];
    double truss3_average_strain[6];
    double truss3_average_mechanical[6];
    double truss3_volume = 0.0;
    double truss3_weight_sum = 0.0;
    double truss3_internal_energy = 0.0;
    int truss3_point_count = 0;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxMembraneGeometry membrane_geometry;
    double end_force[3];
    int dof_per_node;
    int local_dof_count;
    int a;
    int b;
    int c;
    int ip;
    int ip_count;
    int any_temperature;
    double axial_strain;
    double axial_stress;
    double axial_force;
    double stress[6];
    double strain[6];
    double thermal_strain[6];
    int status = CCX_OK;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (result->element_ip_count != NULL &&
            result->element_ip_count[i] > 0 &&
            (size_t)result->element_ip_count[i] > max_shell_points) {
            max_shell_points = (size_t)result->element_ip_count[i];
        }
    }
    if (max_shell_points > 27) {
        shell_point_heap = (CcxSolidPointResult *)calloc(
            max_shell_points, sizeof(*shell_point_heap));
        shell_weight_heap =
            (double *)calloc(max_shell_points, sizeof(*shell_weight_heap));
    }
    node_weights = (double *)calloc((size_t)model->node_count,
                                    sizeof(*node_weights));
    if (compute_section_forces) {
        section_weights = (double *)calloc(
            (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
            sizeof(*section_weights));
        if (result->nodal_section_forces == NULL) {
            result->nodal_section_forces = (double *)calloc(
                (size_t)model->node_count * 6 > 0
                    ? (size_t)model->node_count * 6
                    : 1,
                sizeof(*result->nodal_section_forces));
        }
    }
    stiffness = (double *)malloc(CCX_MAX_ELEMENT_DOFS *
                                 CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    local_displacement = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                          sizeof(*local_displacement));
    local_internal = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                      sizeof(*local_internal));
    global_displacement = (double *)calloc(CCX_MAX_ELEMENT_DOFS,
                                           sizeof(*global_displacement));
    if (node_weights == NULL ||
        (compute_section_forces &&
         (section_weights == NULL || result->nodal_section_forces == NULL)) ||
        stiffness == NULL || local_load == NULL ||
        local_displacement == NULL || local_internal == NULL ||
        global_displacement == NULL ||
        (max_shell_points > 27 &&
         (shell_point_heap == NULL || shell_weight_heap == NULL))) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配线性单元结果工作数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        element = &model->elements[i];
        if (element->removed) {
            continue;
        }
        info = ccx_element_type_info(element->type);
        dof_per_node = info->dof_per_node;
        local_dof_count = element->node_count * dof_per_node;
        element_global_dofs(element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            global_displacement[a] = global_solution[global_dof[a]];
        }
        if (info->category == CCX_CATEGORY_MASS ||
            info->category == CCX_CATEGORY_DCOUP) {
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            if (info->category == CCX_CATEGORY_DASHPOT) {
                continue;
            }
            {
                double coordinates[CCX_MAX_ELEMENT_NODES][3];
                element_coordinates(model, element, coordinates);
                status = ccx_connection_stiffness(
                    element, (const double (*)[3])coordinates, stiffness, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            for (a = 0; a < local_dof_count; ++a) {
                local_internal[a] = 0.0;
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            if (transform_variables) {
                analysis_rotate_element_vector_to_local(
                    model, element, dof_per_node, local_internal,
                    local_dof_count);
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
            continue;
        }
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
        for (a = 0; a < element->node_count; ++a) {
            nodal_temperature[a] = temperature_change[element->node_index[a]];
        }
        if (info->category != CCX_CATEGORY_SOLID) {
            status = analysis_resolve_element_material(
                model, element, material, temperature_total,
                &resolved_material, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            material = &resolved_material;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            if (element->type == CCX_ELEMENT_T2D2) {
                static const int pair_i[6] = {0, 1, 2, 0, 0, 1};
                static const int pair_j[6] = {0, 1, 2, 1, 2, 2};
                double delta_temperature;
                double mechanical_axial_strain;

                status = ccx_truss_2d_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                axial_strain = 0.0;
                for (a = 0; a < 2; ++a) {
                    axial_strain +=
                        (global_displacement[2 + a] -
                         global_displacement[a]) *
                        truss_geometry.direction[a];
                }
                axial_strain /= truss_geometry.length;
                delta_temperature =
                    0.5 * (nodal_temperature[0] + nodal_temperature[1]);
                mechanical_axial_strain = axial_strain;
                if (!ccx_material_expansion_is_isotropic(material)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "非实体单元不支持各向异性热膨胀：%s",
                                  material->name);
                    status = error->code;
                    goto cleanup;
                }
                status = ccx_elastic_thermal_strain(
                    material, delta_temperature, thermal_strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                mechanical_axial_strain -= thermal_strain[0];
                status = ccx_truss_stress(&truss_geometry, material,
                                          mechanical_axial_strain, stress,
                                          &axial_stress, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                axial_force = axial_stress * section->area;
                result->element_axial_stress[i] = axial_stress;
                result->element_axial_force[i] = axial_force;
                ip = (int)result->element_ip_offset[i];
                for (a = 0; a < 6; ++a) {
                    result->element_stress[(size_t)ip * 6 + (size_t)a] =
                        stress[a];
                    result->element_strain[(size_t)ip * 6 + (size_t)a] =
                        axial_strain * truss_geometry.direction[pair_i[a]] *
                        truss_geometry.direction[pair_j[a]];
                    result->element_mechanical_strain[
                        (size_t)ip * 6 + (size_t)a] =
                        result->element_strain[(size_t)ip * 6 + (size_t)a] -
                        thermal_strain[a];
                }
                {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_TRUSS, stress,
                        &result->element_mechanical_strain[(size_t)ip * 6]);
                    double volume = truss_geometry.length * section->area;

                    if (!(section->area > 0.0) || !(volume > 0.0) ||
                        !isfinite(energy) || !isfinite(volume)) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "T2D2 桁架单元能量或参考体积无效");
                        status = error->code;
                        goto cleanup;
                    }
                    result->element_energy_density[(size_t)ip] = energy;
                    result->element_volume[i] = volume;
                    result->element_internal_energy[i] = energy * volume;
                    for (a = 0; a < 2; ++a) {
                        result->nodal_energy_density[element->node_index[a]] +=
                            energy;
                    }
                }
                memset(local_internal, 0,
                       (size_t)local_dof_count * sizeof(*local_internal));
                for (a = 0; a < 2; ++a) {
                    end_force[a] =
                        axial_force * truss_geometry.direction[a];
                }
                for (a = 0; a < 2; ++a) {
                    double sign = (a == 0) ? -1.0 : 1.0;
                    ccx_int node_index = element->node_index[a];

                    for (b = 0; b < 2; ++b) {
                        local_internal[a * 2 + b] = sign * end_force[b];
                        reaction_global[node_index * 6 + b] +=
                            sign * end_force[b];
                    }
                    for (b = 0; b < 6; ++b) {
                        result->nodal_stress[node_index * 6 + (size_t)b] +=
                            stress[b];
                        result->nodal_strain[node_index * 6 + (size_t)b] +=
                            result->element_strain[(size_t)ip * 6 +
                                                   (size_t)b];
                        result->nodal_mechanical_strain[
                            node_index * 6 + (size_t)b] +=
                            result->element_mechanical_strain[
                                (size_t)ip * 6 + (size_t)b];
                    }
                    node_weights[node_index] += 1.0;
                }
                if (transform_variables) {
                    analysis_rotate_element_vector_to_local(
                        model, element, dof_per_node, local_internal,
                        local_dof_count);
                }
                scatter_internal_vector(global_dof, local_internal,
                                        local_dof_count, free_internal,
                                        free_index, expansions);
            } else if (element->type == CCX_ELEMENT_T3D3) {
                int node;
                int point;

                for (node = 0; node < 3; ++node) {
                    for (a = 0; a < 3; ++a) {
                        truss3_coordinates[node][a] =
                            model->nodes[element->node_index[node]].xyz[a];
                    }
                }
                status = ccx_truss_3d_linear_results(
                    (const double (*)[3])truss3_coordinates,
                    global_displacement, material,
                    section->area, truss3_points, &truss3_point_count,
                    &axial_stress, &axial_force, &truss3_volume, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                if (truss3_point_count != 3 ||
                    result->element_ip_count[i] != 3) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "T3D3 桁架积分点数量与结果布局不一致");
                    status = error->code;
                    goto cleanup;
                }
                result->element_axial_stress[i] = axial_stress;
                result->element_axial_force[i] = axial_force;
                ip = (int)result->element_ip_offset[i];
                memset(truss3_average_stress, 0,
                       sizeof(truss3_average_stress));
                memset(truss3_average_strain, 0,
                       sizeof(truss3_average_strain));
                memset(truss3_average_mechanical, 0,
                       sizeof(truss3_average_mechanical));
                truss3_weight_sum = 0.0;
                truss3_internal_energy = 0.0;
                for (point = 0; point < 3; ++point) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_TRUSS, truss3_points[point].stress,
                        truss3_points[point].mechanical_strain);

                    for (b = 0; b < 6; ++b) {
                        result->element_stress[
                            ((size_t)ip + (size_t)point) * 6 + (size_t)b] =
                            truss3_points[point].stress[b];
                        result->element_strain[
                            ((size_t)ip + (size_t)point) * 6 + (size_t)b] =
                            truss3_points[point].strain[b];
                        result->element_mechanical_strain[
                            ((size_t)ip + (size_t)point) * 6 + (size_t)b] =
                            truss3_points[point].mechanical_strain[b];
                        truss3_average_stress[b] +=
                            truss3_points[point].weight *
                            truss3_points[point].stress[b];
                        truss3_average_strain[b] +=
                            truss3_points[point].weight *
                            truss3_points[point].strain[b];
                        truss3_average_mechanical[b] +=
                            truss3_points[point].weight *
                            truss3_points[point].mechanical_strain[b];
                    }
                    result->element_energy_density[
                        (size_t)ip + (size_t)point] = energy;
                    truss3_internal_energy +=
                        truss3_points[point].weight * section->area * energy;
                    truss3_weight_sum += truss3_points[point].weight;
                }
                if (!(truss3_volume > 0.0) || !(truss3_weight_sum > 0.0) ||
                    !isfinite(truss3_internal_energy) ||
                    !isfinite(truss3_volume)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "T3D3 桁架能量或参考体积无效");
                    status = error->code;
                    goto cleanup;
                }
                for (b = 0; b < 6; ++b) {
                    truss3_average_stress[b] /= truss3_weight_sum;
                    truss3_average_strain[b] /= truss3_weight_sum;
                    truss3_average_mechanical[b] /= truss3_weight_sum;
                }
                result->element_volume[i] = truss3_volume;
                result->element_internal_energy[i] =
                    truss3_internal_energy;
                for (a = 0; a < 3; ++a) {
                    ccx_int node_index = element->node_index[a];

                    for (b = 0; b < 6; ++b) {
                        result->nodal_stress[node_index * 6 + (size_t)b] +=
                            truss3_average_stress[b];
                        result->nodal_strain[node_index * 6 + (size_t)b] +=
                            truss3_average_strain[b];
                        result->nodal_mechanical_strain[
                            node_index * 6 + (size_t)b] +=
                            truss3_average_mechanical[b];
                    }
                    result->nodal_energy_density[node_index] +=
                        truss3_internal_energy / truss3_volume;
                    node_weights[node_index] += 1.0;
                }
                status = ccx_truss_3d_stiffness(
                    (const double (*)[3])truss3_coordinates, material,
                    section->area,
                    truss3_stiffness, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                memset(local_internal, 0,
                       (size_t)local_dof_count * sizeof(*local_internal));
                for (a = 0; a < 9; ++a) {
                    double value = 0.0;

                    for (b = 0; b < 9; ++b) {
                        value += truss3_stiffness[a * 9 + b] *
                                 global_displacement[b];
                    }
                    local_internal[a] = value;
                    reaction_global[global_dof[a]] += value;
                }
                if (compute_section_forces) {
                    for (a = 0; a < 3; ++a) {
                        ccx_int node_index = element->node_index[a];

                        result->nodal_section_forces[
                            node_index * 6 + 2] += axial_force;
                        section_weights[node_index] += 1.0;
                    }
                }
                if (transform_variables) {
                    analysis_rotate_element_vector_to_local(
                        model, element, dof_per_node, local_internal,
                        local_dof_count);
                }
                scatter_internal_vector(global_dof, local_internal,
                                        local_dof_count, free_internal,
                                        free_index, expansions);
            } else {
                static const int pair_i[6] = {0, 1, 2, 0, 0, 1};
                static const int pair_j[6] = {0, 1, 2, 1, 2, 2};
                double delta_temperature;
                double mechanical_axial_strain;

                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                axial_strain = 0.0;
                for (a = 0; a < 3; ++a) {
                    axial_strain +=
                        (global_displacement[3 + a] -
                         global_displacement[a]) *
                        truss_geometry.direction[a];
                }
                axial_strain /= truss_geometry.length;
                delta_temperature =
                    0.5 * (nodal_temperature[0] + nodal_temperature[1]);
                mechanical_axial_strain = axial_strain;
                if (!ccx_material_expansion_is_isotropic(material)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "非实体单元不支持各向异性热膨胀：%s",
                                  material->name);
                    status = error->code;
                    goto cleanup;
                }
                status = ccx_elastic_thermal_strain(
                    material, delta_temperature, thermal_strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                mechanical_axial_strain -= thermal_strain[0];
                status = ccx_truss_stress(&truss_geometry, material,
                                          mechanical_axial_strain, stress,
                                          &axial_stress, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                axial_force = axial_stress * section->area;
                result->element_axial_stress[i] = axial_stress;
                result->element_axial_force[i] = axial_force;
                ip = (int)result->element_ip_offset[i];
                for (a = 0; a < 6; ++a) {
                    result->element_stress[(size_t)ip * 6 + (size_t)a] =
                        stress[a];
                    result->element_strain[(size_t)ip * 6 + (size_t)a] =
                        axial_strain * truss_geometry.direction[pair_i[a]] *
                        truss_geometry.direction[pair_j[a]];
                    result->element_mechanical_strain[
                        (size_t)ip * 6 + (size_t)a] =
                        result->element_strain[(size_t)ip * 6 + (size_t)a] -
                        thermal_strain[a];
                }
                {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_TRUSS, stress,
                        &result->element_mechanical_strain[(size_t)ip * 6]);
                    double volume = truss_geometry.length * section->area;

                    if (!(section->area > 0.0) || !(volume > 0.0) ||
                        !isfinite(energy) || !isfinite(volume)) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "桁架单元能量或参考体积无效");
                        status = error->code;
                        goto cleanup;
                    }
                    result->element_energy_density[(size_t)ip] = energy;
                    result->element_volume[i] = volume;
                    result->element_internal_energy[i] = energy * volume;
                    for (a = 0; a < 2; ++a) {
                        result->nodal_energy_density[element->node_index[a]] +=
                            energy;
                    }
                }
                memset(local_internal, 0,
                       (size_t)local_dof_count * sizeof(*local_internal));
                for (a = 0; a < 3; ++a) {
                    end_force[a] =
                        axial_force * truss_geometry.direction[a];
                }
                for (a = 0; a < 2; ++a) {
                    double sign = (a == 0) ? -1.0 : 1.0;
                    ccx_int node_index = element->node_index[a];

                    for (b = 0; b < 3; ++b) {
                        local_internal[a * 3 + b] = sign * end_force[b];
                        reaction_global[node_index * 6 + b] +=
                            sign * end_force[b];
                    }
                    for (b = 0; b < 6; ++b) {
                        result->nodal_stress[node_index * 6 + (size_t)b] +=
                            stress[b];
                        result->nodal_strain[node_index * 6 + (size_t)b] +=
                            result->element_strain[(size_t)ip * 6 +
                                                   (size_t)b];
                        result->nodal_mechanical_strain[
                            node_index * 6 + (size_t)b] +=
                            result->element_mechanical_strain[
                                (size_t)ip * 6 + (size_t)b];
                    }
                    node_weights[node_index] += 1.0;
                }
                if (transform_variables) {
                    analysis_rotate_element_vector_to_local(
                        model, element, dof_per_node, local_internal,
                        local_dof_count);
                }
                scatter_internal_vector(global_dof, local_internal,
                                        local_dof_count, free_internal,
                                        free_index, expansions);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            status = build_beam_geometry(model, element, section,
                                         &beam_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            {
                double local_u[CCX_MAX_ELEMENT_DOFS];
                double delta_temperature;
                double thermal_axial_strain = 0.0;
                ccx_beam_global_to_local(&beam_geometry, global_displacement,
                                         local_u);
                if (element->node_count == 2) {
                    delta_temperature =
                        0.5 * (nodal_temperature[0] +
                               nodal_temperature[1]);
                } else {
                    delta_temperature = (nodal_temperature[0] +
                                         4.0 * nodal_temperature[1] +
                                         nodal_temperature[2]) / 6.0;
                }
                if (!ccx_material_expansion_is_isotropic(material)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "非实体单元不支持各向异性热膨胀：%s",
                                  material->name);
                    status = error->code;
                    goto cleanup;
                }
                status = ccx_elastic_thermal_strain(
                    material, delta_temperature, thermal_strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                thermal_axial_strain = thermal_strain[0];
                status = ccx_beam_axial_results(element->type, &beam_geometry,
                                                section, material, local_u,
                                                thermal_axial_strain,
                                                stress, strain, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            ip = (int)result->element_ip_offset[i];
            for (a = 0; a < 6; ++a) {
                result->element_stress[(size_t)ip * 6 + (size_t)a] = stress[a];
                result->element_strain[(size_t)ip * 6 + (size_t)a] = strain[a];
                result->element_mechanical_strain[(size_t)ip * 6 + (size_t)a] =
                    strain[a] - thermal_strain[a];
            }
            {
                double energy = ccx_static_energy_density_value(
                    CCX_CATEGORY_BEAM, stress,
                    &result->element_mechanical_strain[(size_t)ip * 6]);
                double volume = beam_geometry.length * section->area;
                if (!(section->area > 0.0) || !(volume > 0.0) ||
                    !isfinite(energy) || !isfinite(volume)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "梁单元能量或参考体积无效");
                    status = error->code;
                    goto cleanup;
                }
                result->element_energy_density[(size_t)ip] = energy;
                result->element_volume[i] = volume;
                result->element_internal_energy[i] = energy * volume;
                for (a = 0; a < element->node_count; ++a) {
                    result->nodal_energy_density[element->node_index[a]] +=
                        energy;
                }
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (b = 0; b < 6; ++b) {
                    result->nodal_stress[node_index * 6 + (size_t)b] += stress[b];
                    result->nodal_strain[node_index * 6 + (size_t)b] += strain[b];
                    result->nodal_mechanical_strain[node_index * 6 + (size_t)b] +=
                        result->element_mechanical_strain[(size_t)ip * 6 +
                                                          (size_t)b];
                }
                node_weights[node_index] += 1.0;
            }
            status = ccx_beam_stiffness(element->type, &beam_geometry, section,
                                        material, stiffness, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0, (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            if (compute_section_forces) {
                int has_temperature_change = 0;

                memcpy(section_internal, local_internal,
                       (size_t)local_dof_count * sizeof(*section_internal));
                for (a = 0; a < element->node_count; ++a) {
                    if (nodal_temperature[a] != 0.0) {
                        has_temperature_change = 1;
                    }
                }
                if (has_temperature_change) {
                    memset(local_load, 0,
                           (size_t)local_dof_count * sizeof(*local_load));
                    status = ccx_beam_thermal_load(
                        element->type, &beam_geometry, section, material,
                        nodal_temperature, local_load, error);
                    if (status != CCX_OK) {
                        goto cleanup;
                    }
                    for (a = 0; a < local_dof_count; ++a) {
                        section_internal[a] -= local_load[a];
                    }
                }
                status = ccx_beam_section_forces(
                    &beam_geometry, section, section_internal, section_values,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < element->node_count; ++a) {
                    ccx_int node_index = element->node_index[a];
                    for (b = 0; b < 6; ++b) {
                        result->nodal_section_forces[
                            node_index * 6 + (size_t)b] +=
                            section_values[a * 6 + b];
                    }
                    section_weights[node_index] += 1.0;
                }
            }
            if (transform_variables) {
                analysis_rotate_element_vector_to_local(
                    model, element, dof_per_node, local_internal,
                    local_dof_count);
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double local_u[CCX_MAX_ELEMENT_DOFS];
            CcxSolidPointResult *shell_points = points;
            double shell_weights[27];
            double *shell_weight_ptr = shell_weights;
            int shell_capacity = 27;
            int shell_ip = 0;
            status = build_shell_geometry_temperature(
                model, element, section, temperature_total, &shell_geometry,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (shell_geometry.composite) {
                status = ccx_shell_result_point_count(
                    element->type, section, &shell_ip, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                if (shell_ip > 27) {
                    if (shell_point_heap == NULL ||
                        shell_weight_heap == NULL ||
                        (size_t)shell_ip > max_shell_points) {
                        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                      "复合壳积分点结果工作空间不足");
                        status = error->code;
                        goto cleanup;
                    }
                    shell_points = shell_point_heap;
                    shell_weight_ptr = shell_weight_heap;
                    shell_capacity = shell_ip;
                }
            }
            ccx_shell_global_to_local(&shell_geometry, global_displacement,
                                      local_u);
            status = ccx_shell_integration_results(&shell_geometry, material,
                                                   local_u, nodal_temperature,
                                                   shell_points, shell_capacity,
                                                   &shell_ip, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (shell_ip <= 0 ||
                shell_ip != result->element_ip_count[i]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳单元积分点数量与结果布局不一致");
                status = error->code;
                goto cleanup;
            }
            ip = (int)result->element_ip_offset[i];
            memset(local_nodal_stress, 0, sizeof(local_nodal_stress));
            memset(local_nodal_strain, 0, sizeof(local_nodal_strain));
            memset(local_nodal_mechanical, 0, sizeof(local_nodal_mechanical));
            memset(local_nodal_energy, 0, sizeof(local_nodal_energy));
            {
                double shell_volume = 0.0;
                status = ccx_static_shell_point_weights(
                    &shell_geometry, shell_points, shell_ip, shell_weight_ptr,
                    &shell_volume, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                result->element_volume[i] = shell_volume;
                result->element_internal_energy[i] = 0.0;
                for (b = 0; b < shell_ip; ++b) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_SHELL, shell_points[b].stress,
                        shell_points[b].mechanical_strain);
                    result->element_energy_density[
                        (size_t)ip + (size_t)b] = energy;
                    result->element_internal_energy[i] +=
                        shell_weight_ptr[b] * energy;
                    if (shell_points[b].layer_index >= 0) {
                        local_nodal_energy[0] +=
                            shell_points[b].layer_thickness * energy;
                    } else {
                        local_nodal_energy[0] += energy;
                    }
                }
            }
            {
                double weight_sum = 0.0;
            for (b = 0; b < shell_ip; ++b) {
                double weight =
                    (shell_points[b].layer_index >= 0)
                        ? shell_points[b].layer_thickness
                        : 1.0;
                if (result->element_ip_layer != NULL) {
                    result->element_ip_layer[(size_t)ip + (size_t)b] =
                        shell_points[b].layer_index;
                }
                if (result->element_ip_z != NULL) {
                    result->element_ip_z[(size_t)ip + (size_t)b] =
                        shell_points[b].layer_z;
                }
                for (c = 0; c < 6; ++c) {
                    result->element_stress[((size_t)ip + (size_t)b) * 6 +
                                           (size_t)c] =
                        shell_points[b].stress[c];
                    result->element_strain[((size_t)ip + (size_t)b) * 6 +
                                           (size_t)c] =
                        shell_points[b].strain[c];
                    result->element_mechanical_strain[
                        ((size_t)ip + (size_t)b) * 6 + (size_t)c] =
                        shell_points[b].mechanical_strain[c];
                    if (shell_points[b].layer_index >= 0 &&
                        result->element_local_stress != NULL &&
                        result->element_local_strain != NULL &&
                        result->element_local_mechanical_strain != NULL) {
                        result->element_local_stress[
                            ((size_t)ip + (size_t)b) * 6 + (size_t)c] =
                            shell_points[b].local_stress[c];
                        result->element_local_strain[
                            ((size_t)ip + (size_t)b) * 6 + (size_t)c] =
                            shell_points[b].local_strain[c];
                        result->element_local_mechanical_strain[
                            ((size_t)ip + (size_t)b) * 6 + (size_t)c] =
                            shell_points[b].local_mechanical_strain[c];
                    }
                    local_nodal_stress[c] +=
                        weight * shell_points[b].stress[c];
                    local_nodal_strain[c] +=
                        weight * shell_points[b].strain[c];
                    local_nodal_mechanical[c] +=
                        weight * shell_points[b].mechanical_strain[c];
                }
                weight_sum += weight;
            }
            if (!(weight_sum > 0.0) || !isfinite(weight_sum)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳积分点结果加权权重无效");
                status = error->code;
                goto cleanup;
            }
            for (c = 0; c < 6; ++c) {
                local_nodal_stress[c] /= weight_sum;
                local_nodal_strain[c] /= weight_sum;
                local_nodal_mechanical[c] /= weight_sum;
            }
            local_nodal_energy[0] /= weight_sum;
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_nodal_mechanical[c];
                }
                result->nodal_energy_density[node_index] +=
                    local_nodal_energy[0];
                node_weights[node_index] += 1.0;
            }
            }
            status = ccx_shell_stiffness(&shell_geometry, material, stiffness,
                                         error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0, (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
                reaction_global[global_dof[a]] += local_internal[a];
            }
            if (transform_variables) {
                analysis_rotate_element_vector_to_local(
                    model, element, dof_per_node, local_internal,
                    local_dof_count);
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else if (info->category == CCX_CATEGORY_MEMBRANE) {
            int ip_offset;
            int any_temperature;
            status = build_membrane_geometry(model, element, section,
                                             &membrane_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            ip = 0;
            status = ccx_membrane_integration_results(
                &membrane_geometry, material, global_displacement,
                nodal_temperature, points, 27, &ip, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            ip_offset = (int)result->element_ip_offset[i];
            memset(local_nodal_stress, 0, sizeof(local_nodal_stress));
            memset(local_nodal_strain, 0, sizeof(local_nodal_strain));
            memset(local_nodal_mechanical, 0, sizeof(local_nodal_mechanical));
            memset(local_nodal_energy, 0, sizeof(local_nodal_energy));
            if (ip <= 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "薄膜单元积分点数量无效");
                status = error->code;
                goto cleanup;
            }
            result->element_volume[i] = 0.0;
            result->element_internal_energy[i] = 0.0;
            for (b = 0; b < ip; ++b) {
                double energy = ccx_static_energy_density_value(
                    CCX_CATEGORY_MEMBRANE, points[b].stress,
                    points[b].mechanical_strain);
                for (c = 0; c < 6; ++c) {
                    result->element_stress[
                        ((size_t)ip_offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].stress[c];
                    result->element_strain[
                        ((size_t)ip_offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].strain[c];
                    result->element_mechanical_strain[
                        ((size_t)ip_offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].mechanical_strain[c];
                    local_nodal_stress[c] += points[b].stress[c];
                    local_nodal_strain[c] += points[b].strain[c];
                    local_nodal_mechanical[c] +=
                        points[b].mechanical_strain[c];
                }
                result->element_energy_density[(size_t)ip_offset + (size_t)b] =
                    energy;
                result->element_internal_energy[i] += points[b].weight * energy;
                result->element_volume[i] += points[b].weight;
                local_nodal_energy[0] += energy;
            }
            if (!(result->element_volume[i] > 0.0) ||
                !isfinite(result->element_volume[i])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "薄膜单元参考体积无效");
                status = error->code;
                goto cleanup;
            }
            for (c = 0; c < 6; ++c) {
                local_nodal_stress[c] /= (double)ip;
                local_nodal_strain[c] /= (double)ip;
                local_nodal_mechanical[c] /= (double)ip;
            }
            local_nodal_energy[0] /= (double)ip;
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_nodal_mechanical[c];
                }
                result->nodal_energy_density[node_index] +=
                    local_nodal_energy[0];
                node_weights[node_index] += 1.0;
            }
            status = ccx_membrane_stiffness(&membrane_geometry, material,
                                            stiffness, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0,
                   (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        global_displacement[b];
                }
            }
            any_temperature = 0;
            for (a = 0; a < element->node_count; ++a) {
                if (nodal_temperature[a] != 0.0) {
                    any_temperature = 1;
                }
            }
            if (any_temperature) {
                memset(local_load, 0,
                       (size_t)local_dof_count * sizeof(*local_load));
                status = ccx_membrane_thermal_load(
                    &membrane_geometry, material, nodal_temperature,
                    local_load, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    local_internal[a] -= local_load[a];
                }
            }
            for (a = 0; a < local_dof_count; ++a) {
                reaction_global[global_dof[a]] += local_internal[a];
            }
            if (transform_variables) {
                analysis_rotate_element_vector_to_local(
                    model, element, dof_per_node, local_internal,
                    local_dof_count);
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        } else {
            for (a = 0; a < local_dof_count; ++a) {
                local_displacement[a] = global_displacement[a];
            }
            status = build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = analysis_set_solid_temperature(
                model, element, temperature_total, &solid_geometry, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            has_initial_plastic_strain = 0;
            if (model->initial_plastic_strain_count > 0) {
                if (info->integration_point_count <= 0 ||
                    info->integration_point_count > 27) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "实体单元初始塑性应变积分点数量无效");
                    status = error->code;
                    goto cleanup;
                }
                status = ccx_model_element_initial_plastic_strain(
                    model, (ccx_int)i, info->integration_point_count,
                    initial_plastic_strain, &has_initial_plastic_strain);
                if (status != CCX_OK) {
                    ccx_error_set(error, status, 0,
                                  "读取单元初始塑性应变失败");
                    status = error->code;
                    goto cleanup;
                }
            }
            has_initial_stress = 0;
            if (model->initial_stress_count > 0) {
                if (info->integration_point_count <= 0 ||
                    info->integration_point_count > 27) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "实体单元初始应力积分点数量无效");
                    status = error->code;
                    goto cleanup;
                }
                status = ccx_model_element_initial_stress(
                    model, (ccx_int)i, info->integration_point_count,
                    initial_stress, &has_initial_stress);
                if (status != CCX_OK) {
                    ccx_error_set(error, status, 0,
                                  "读取单元初始应力失败");
                    status = error->code;
                    goto cleanup;
                }
            }
            ip = 0;
            if (has_initial_stress) {
                status = ccx_solid_integration_results_initial_stress(
                    &solid_geometry, material, local_displacement,
                    nodal_temperature, initial_stress, points, 27, &ip,
                    error);
            } else {
                status = ccx_solid_integration_results_initial_strain(
                    &solid_geometry, material, local_displacement,
                    nodal_temperature,
                    has_initial_plastic_strain ? initial_plastic_strain : NULL,
                    points, 27, &ip, error);
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (b = 0; b < ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    point_stress_values[b * 6 + c] = points[b].stress[c];
                    point_strain_values[b * 6 + c] = points[b].strain[c];
                    point_mechanical_values[b * 6 + c] =
                        points[b].mechanical_strain[c];
                }
            }
            {
                double weights[27];
                double volume = 0.0;
                int weight_count = 0;

                status = ccx_solid_integration_weights(
                    &solid_geometry, weights, 27, &weight_count, &volume,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                if (weight_count != ip) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "实体能量积分点数与体积权重不一致");
                    status = error->code;
                    goto cleanup;
                }
                result->element_volume[i] = volume;
                result->element_internal_energy[i] = 0.0;
                for (b = 0; b < ip; ++b) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_SOLID, points[b].stress,
                        points[b].mechanical_strain);
                    result->element_energy_density[
                        (size_t)result->element_ip_offset[i] + (size_t)b] =
                        energy;
                    result->element_internal_energy[i] += weights[b] * energy;
                    point_energy_values[b] = energy;
                }
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_stress_values, ip,
                local_nodal_stress, 6, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_strain_values, ip,
                local_nodal_strain, 6, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_mechanical_values, ip,
                local_nodal_mechanical, 6, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_solid_extrapolate_to_nodes(
                &solid_geometry, point_energy_values, ip,
                local_nodal_energy, 1, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_stress[a * 6 + c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_strain[a * 6 + c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_nodal_mechanical[a * 6 + c];
                }
                result->nodal_energy_density[node_index] +=
                    local_nodal_energy[a];
                node_weights[node_index] += 1.0;
            }
            ip_count = (int)result->element_ip_offset[i];
            for (b = 0; b < ip; ++b) {
                for (c = 0; c < 6; ++c) {
                    result->element_stress[((size_t)ip_count + (size_t)b) * 6 +
                                           (size_t)c] = points[b].stress[c];
                    result->element_strain[((size_t)ip_count + (size_t)b) * 6 +
                                           (size_t)c] = points[b].strain[c];
                    result->element_mechanical_strain[
                        ((size_t)ip_count + (size_t)b) * 6 + (size_t)c] =
                        points[b].mechanical_strain[c];
                }
            }
            status = ccx_solid_stiffness(&solid_geometry, material, stiffness,
                                         error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            memset(local_internal, 0,
                   (size_t)local_dof_count * sizeof(*local_internal));
            for (a = 0; a < local_dof_count; ++a) {
                for (b = 0; b < local_dof_count; ++b) {
                    local_internal[a] +=
                        stiffness[a * local_dof_count + b] *
                        local_displacement[b];
                }
            }
            any_temperature = 0;
            for (a = 0; a < element->node_count; ++a) {
                if (nodal_temperature[a] != 0.0) {
                    any_temperature = 1;
                }
            }
            if (any_temperature) {
                memset(local_load, 0,
                       (size_t)local_dof_count * sizeof(*local_load));
                status = ccx_solid_thermal_load(
                    &solid_geometry, material, nodal_temperature, local_load,
                    error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    local_internal[a] -= local_load[a];
                }
            }
            if (has_initial_plastic_strain) {
                memset(local_load, 0,
                       (size_t)local_dof_count * sizeof(*local_load));
                status = ccx_solid_initial_strain_load(
                    &solid_geometry, material, initial_plastic_strain,
                    local_load, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    local_internal[a] -= local_load[a];
                }
            }
            if (has_initial_stress) {
                memset(local_load, 0,
                       (size_t)local_dof_count * sizeof(*local_load));
                status = ccx_solid_initial_stress_load(
                    &solid_geometry, initial_stress, local_load, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    local_internal[a] -= local_load[a];
                }
            }
            for (a = 0; a < local_dof_count; ++a) {
                reaction_global[global_dof[a]] += local_internal[a];
            }
            if (transform_variables) {
                analysis_rotate_element_vector_to_local(
                    model, element, dof_per_node, local_internal,
                    local_dof_count);
            }
            scatter_internal_vector(global_dof, local_internal, local_dof_count,
                                    free_internal, free_index, expansions);
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        if (node_weights[i] > 0.0) {
            for (j = 0; j < 6; ++j) {
                result->nodal_stress[i * 6 + j] /= node_weights[i];
                result->nodal_strain[i * 6 + j] /= node_weights[i];
                result->nodal_mechanical_strain[i * 6 + j] /= node_weights[i];
            }
            if (result->nodal_energy_density != NULL) {
                result->nodal_energy_density[i] /= node_weights[i];
            }
        }
        if (section_weights != NULL && section_weights[i] > 0.0) {
            for (j = 0; j < 6; ++j) {
                result->nodal_section_forces[i * 6 + j] /= section_weights[i];
            }
        }
    }

    status = CCX_OK;

cleanup:
    free(shell_weight_heap);
    free(shell_point_heap);
    free(global_displacement);
    free(local_internal);
    free(local_displacement);
    free(local_load);
    free(stiffness);
    free(node_weights);
    free(section_weights);
    return status;
}

/*
 * 由给定整体位移计算线性静力单元应力/应变和节点平均结果。
 * model：模型；spec：分析请求（提供温度覆盖）；global_solution：长度
 * 6*node_count 的整体位移向量；result：调用前已初始化且为空的结果结构，调用后
 * 拥有单元和节点结果数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败释放已分配结果数组并返回相应错误码。
 * 该函数复用线性静力单元结果和节点聚合逻辑，供动力学快照单元输出调用。
 */
int ccx_analysis_evaluate_linear_results(const CcxModel *model,
                                         const CcxAnalysisSpec *spec,
                                         const double *global_solution,
                                         CcxStaticResult *result,
                                         CcxError *error)
{
    size_t global_dof_count;
    size_t total_ip = 0;
    size_t alloc_ip;
    size_t i;
    double *temperature_change = NULL;
    double *temperature_total = NULL;
    double *dummy_reaction = NULL;
    double *dummy_free = NULL;
    ccx_int *dummy_index = NULL;
    CcxDofExpansion *dummy_expansions = NULL;
    const CcxSection *section;
    int status = CCX_OK;

    if (model == NULL || spec == NULL || global_solution == NULL ||
        result == NULL || error == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性单元结果计算参数为空");
        return error->code;
    }
    if (result->element_stress != NULL || result->nodal_stress != NULL ||
        result->element_ip_offset != NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "线性单元结果计算要求结果结构已初始化且为空");
        return error->code;
    }
    global_dof_count = (size_t)model->node_count * 6;
    temperature_change = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*temperature_change));
    temperature_total = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*temperature_total));
    dummy_reaction = (double *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*dummy_reaction));
    dummy_free = (double *)calloc(1, sizeof(*dummy_free));
    dummy_index = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*dummy_index));
    dummy_expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1,
        sizeof(*dummy_expansions));
    result->element_ip_offset = (ccx_int *)calloc(
        (size_t)model->element_count + 1, sizeof(*result->element_ip_offset));
    result->element_ip_count = (int *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_ip_count));
    result->element_axial_stress = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_axial_stress));
    result->element_axial_force = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_axial_force));
    result->nodal_stress = (double *)calloc(
        (size_t)model->node_count * 6 > 0 ? (size_t)model->node_count * 6 : 1,
        sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc(
        (size_t)model->node_count * 6 > 0 ? (size_t)model->node_count * 6 : 1,
        sizeof(*result->nodal_strain));
    result->nodal_mechanical_strain = (double *)calloc(
        (size_t)model->node_count * 6 > 0 ? (size_t)model->node_count * 6 : 1,
        sizeof(*result->nodal_mechanical_strain));
    result->nodal_energy_density = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*result->nodal_energy_density));
    result->reactions = (double *)calloc(
        (size_t)model->node_count * 3 > 0
            ? (size_t)model->node_count * 3
            : 1,
        sizeof(*result->reactions));
    result->internal_forces = (double *)calloc(
        (size_t)model->node_count * 3 > 0
            ? (size_t)model->node_count * 3
            : 1,
        sizeof(*result->internal_forces));
    if (temperature_change == NULL || temperature_total == NULL ||
        dummy_reaction == NULL || dummy_free == NULL || dummy_index == NULL ||
        dummy_expansions == NULL || result->element_ip_offset == NULL ||
        result->element_ip_count == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->nodal_mechanical_strain == NULL ||
        result->nodal_energy_density == NULL ||
        result->reactions == NULL || result->internal_forces == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配线性单元结果数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < global_dof_count; ++i) {
        dummy_index[i] = CCX_INDEX_NONE;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_total[i] = model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        ccx_int node = spec->temperatures[i].node_index;
        temperature_total[node] = spec->temperatures[i].value;
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        temperature_change[i] =
            temperature_total[i] - model->nodes[i].initial_temperature;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int ip_count;
        if (element->removed) {
            result->element_ip_offset[i] = (ccx_int)total_ip;
            result->element_ip_count[i] = 0;
            continue;
        }
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            status = error->code;
            goto cleanup;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            ip_count = info->integration_point_count > 0
                           ? info->integration_point_count
                           : 1;
        } else if (info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SHELL) {
            if (element->section_index < 0 ||
                element->section_index >= model->section_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "壳单元截面索引无效");
                status = error->code;
                goto cleanup;
            }
            section = &model->sections[element->section_index];
            status = ccx_shell_result_point_count(element->type, section,
                                                  &ip_count, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_MEMBRANE) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[i] = (ccx_int)total_ip;
        result->element_ip_count[i] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    alloc_ip = total_ip > 0 ? total_ip : 1;
    result->element_stress = (double *)calloc(
        alloc_ip * 6, sizeof(*result->element_stress));
    result->element_strain = (double *)calloc(
        alloc_ip * 6, sizeof(*result->element_strain));
    result->element_mechanical_strain = (double *)calloc(
        alloc_ip * 6, sizeof(*result->element_mechanical_strain));
    if (ccx_model_has_composite_shell_section(model)) {
        result->element_local_stress = (double *)calloc(
            alloc_ip * 6, sizeof(*result->element_local_stress));
        result->element_local_strain = (double *)calloc(
            alloc_ip * 6, sizeof(*result->element_local_strain));
        result->element_local_mechanical_strain = (double *)calloc(
            alloc_ip * 6,
            sizeof(*result->element_local_mechanical_strain));
        result->element_ip_layer = (ccx_int *)calloc(
            alloc_ip, sizeof(*result->element_ip_layer));
        result->element_ip_z = (double *)calloc(
            alloc_ip, sizeof(*result->element_ip_z));
    }
    result->element_energy_density = (double *)calloc(
        alloc_ip, sizeof(*result->element_energy_density));
    result->element_internal_energy = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_internal_energy));
    result->element_volume = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_volume));
    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_mechanical_strain == NULL ||
        result->element_energy_density == NULL ||
        result->element_internal_energy == NULL ||
        result->element_volume == NULL ||
        (ccx_model_has_composite_shell_section(model) &&
         (result->element_local_stress == NULL ||
          result->element_local_strain == NULL ||
          result->element_local_mechanical_strain == NULL ||
          result->element_ip_layer == NULL ||
          result->element_ip_z == NULL))) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配线性单元积分点结果数组失败");
        status = error->code;
        goto cleanup;
    }
    if (result->element_ip_layer != NULL) {
        for (i = 0; i < alloc_ip; ++i) {
            result->element_ip_layer[i] = -1;
        }
    }
    status = analysis_collect_linear_results(
        model, global_solution, temperature_change, temperature_total,
        dummy_reaction, dummy_free, dummy_index, dummy_expansions, 0,
        spec->el_file_section_forces && spec->el_file_s, result, error);
    if (status == CCX_OK) {
        size_t node;
        size_t component;

        for (node = 0; node < (size_t)model->node_count; ++node) {
            for (component = 0; component < 3; ++component) {
                double value =
                    dummy_reaction[node * 6 + component];
                result->reactions[node * 3 + component] = value;
                result->internal_forces[node * 3 + component] = value;
            }
        }
    }

cleanup:
    free(dummy_expansions);
    free(dummy_index);
    free(dummy_free);
    free(dummy_reaction);
    free(temperature_total);
    free(temperature_change);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}
