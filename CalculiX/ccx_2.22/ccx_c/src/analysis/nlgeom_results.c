/*
 * 几何非线性静力分析：nlgeom_results 源文件。
 */

#include "nlgeom_internal.h"

#define CCX_NL_SDV_COUNT 20

/*
 * 为非线性静力结果分配数组并写入位移和反力。
 * workspace：工作区；result：输出结果结构；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int nl_prepare_result(CcxNlWorkspace *workspace,
                             CcxStaticResult *result, CcxError *error)
{
    const CcxModel *model = workspace->model;
    size_t node_dof_count = (size_t)model->node_count * 3;
    size_t global_dof_count = (size_t)model->node_count * 6;
    size_t total_ip = 0;
    size_t i;
    int j;
    ccx_int element_index;

    result->displacements = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->displacements));
    result->rotations = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->rotations));
    result->reactions = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1, sizeof(*result->reactions));
    /*
     * 旧程序 *NODE PRINT 的 RF/forces 块按节点内部力 fn 输出；几何非线性
     * 路径始终保存 internal_global，使受直接外载的约束节点力与官方参考
     * 一致，而不受是否含接触/绑定的影响。
     */
    result->internal_forces = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1,
        sizeof(*result->internal_forces));
    result->reaction_moments = (double *)calloc(
        node_dof_count > 0 ? node_dof_count : 1,
        sizeof(*result->reaction_moments));
    result->nodal_stress = (double *)calloc(
        (size_t)model->node_count * 6, sizeof(*result->nodal_stress));
    result->nodal_strain = (double *)calloc(
        (size_t)model->node_count * 6, sizeof(*result->nodal_strain));
    result->nodal_mechanical_strain = (double *)calloc(
        (size_t)model->node_count * 6,
        sizeof(*result->nodal_mechanical_strain));
    result->nodal_energy_density = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*result->nodal_energy_density));
    result->nodal_equivalent_plastic_strain = (double *)calloc(
        (size_t)model->node_count,
        sizeof(*result->nodal_equivalent_plastic_strain));
    result->element_axial_stress = (double *)calloc(
        (size_t)model->element_count, sizeof(*result->element_axial_stress));
    result->element_axial_force = (double *)calloc(
        (size_t)model->element_count, sizeof(*result->element_axial_force));
    result->element_ip_offset = (ccx_int *)calloc(
        (size_t)model->element_count + 1, sizeof(*result->element_ip_offset));
    result->element_ip_count = (int *)calloc(
        (size_t)model->element_count, sizeof(*result->element_ip_count));
    if (workspace->spec->el_file_section_forces) {
        result->nodal_section_forces = (double *)calloc(
            (size_t)model->node_count * 6 > 0
                ? (size_t)model->node_count * 6
                : 1,
            sizeof(*result->nodal_section_forces));
    }
    if (result->displacements == NULL || result->rotations == NULL ||
        result->reactions == NULL || result->reaction_moments == NULL ||
        result->internal_forces == NULL ||
        result->nodal_stress == NULL || result->nodal_strain == NULL ||
        result->nodal_mechanical_strain == NULL ||
        result->nodal_energy_density == NULL ||
        result->nodal_equivalent_plastic_strain == NULL ||
        result->element_axial_stress == NULL ||
        result->element_axial_force == NULL ||
        result->element_ip_offset == NULL ||
        result->element_ip_count == NULL ||
        (workspace->spec->el_file_section_forces &&
         result->nodal_section_forces == NULL)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性结果数组失败");
        return error->code;
    }
    for (element_index = 0; element_index < model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        int ip_count;
        if (element->removed) {
            result->element_ip_offset[element_index] = (ccx_int)total_ip;
            result->element_ip_count[element_index] = 0;
            continue;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            ip_count = info->integration_point_count > 0
                           ? info->integration_point_count
                           : 1;
        } else if (info->category == CCX_CATEGORY_BEAM) {
            ip_count = 1;
        } else if (info->category == CCX_CATEGORY_SOLID ||
                   info->category == CCX_CATEGORY_SHELL ||
                   info->category == CCX_CATEGORY_MEMBRANE) {
            ip_count = info->integration_point_count;
        } else {
            ip_count = 0;
        }
        result->element_ip_offset[element_index] = (ccx_int)total_ip;
        result->element_ip_count[element_index] = ip_count;
        total_ip += (size_t)ip_count;
    }
    result->element_ip_offset[model->element_count] = (ccx_int)total_ip;
    result->element_stress = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6, sizeof(*result->element_stress));
    result->element_strain = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6, sizeof(*result->element_strain));
    result->element_mechanical_strain = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6,
        sizeof(*result->element_mechanical_strain));
    result->element_energy_density = (double *)calloc(
        total_ip > 0 ? total_ip : 1, sizeof(*result->element_energy_density));
    result->element_internal_energy = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_internal_energy));
    result->element_volume = (double *)calloc(
        (size_t)model->element_count > 0 ? (size_t)model->element_count : 1,
        sizeof(*result->element_volume));
    result->element_plastic_strain = (double *)calloc(
        (total_ip > 0 ? total_ip : 1) * 6,
        sizeof(*result->element_plastic_strain));
    result->element_equivalent_plastic_strain = (double *)calloc(
        total_ip > 0 ? total_ip : 1,
        sizeof(*result->element_equivalent_plastic_strain));
    if (workspace->spec->el_file_sdv) {
        result->element_state_variables = (double *)calloc(
            (total_ip > 0 ? total_ip : 1) * CCX_NL_SDV_COUNT,
            sizeof(*result->element_state_variables));
        result->nodal_state_variables = (double *)calloc(
            ((size_t)model->node_count > 0 ? (size_t)model->node_count : 1) *
                CCX_NL_SDV_COUNT,
            sizeof(*result->nodal_state_variables));
    }
    if (result->element_stress == NULL || result->element_strain == NULL ||
        result->element_mechanical_strain == NULL ||
        result->element_energy_density == NULL ||
        result->element_internal_energy == NULL ||
        result->element_volume == NULL ||
        result->element_plastic_strain == NULL ||
        result->element_equivalent_plastic_strain == NULL ||
        (workspace->spec->el_file_sdv &&
         (result->element_state_variables == NULL ||
          result->nodal_state_variables == NULL))) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配非线性积分点结果数组失败");
        return error->code;
    }
    result->free_dof_count = (ccx_int)workspace->free_count;
    for (i = 0; i < (size_t)model->node_count; ++i) {
        for (j = 0; j < 3; ++j) {
            result->displacements[i * 3 + (size_t)j] =
                workspace->u_global[i * 6 + (size_t)j];
            result->rotations[i * 3 + (size_t)j] =
                workspace->u_global[i * 6 + 3 + (size_t)j];
        }
    }
    {
        int has_gap = 0;

        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElement *element = &model->elements[i];
            const CcxElementTypeInfo *info =
                ccx_element_type_info(element->type);

            if (!element->removed && info != NULL &&
                info->category == CCX_CATEGORY_GAP) {
                has_gap = 1;
                break;
            }
        }
        for (i = 0; i < global_dof_count; ++i) {
            size_t node = i / 6;
            size_t component = i % 6;
            /*
             * 含 GAPUNI 模型按官方 RF 内部力口径输出：加载自由节点等于
             * 所施加外载、固定节点等于支反力，与 FRD FORC 块一致。
             */
            double reaction = has_gap
                                  ? workspace->internal_global[i]
                                  : workspace->internal_global[i] -
                                        workspace->external_global[i];
            if (component < 3) {
                result->reactions[node * 3 + component] = reaction;
                if (result->internal_forces != NULL) {
                    result->internal_forces[node * 3 + component] =
                        workspace->internal_global[i];
                }
            } else {
                result->reaction_moments[node * 3 + (component - 3)] =
                    reaction;
            }
        }
    }
    if (model->mpc_definition_count > 0 && result->internal_forces != NULL) {
        ccx_int e;

        for (e = 0; e < model->equation_count; ++e) {
            const CcxMpcEquation *equation = &model->equations[e];
            const CcxMpcDefinition *definition;
            ccx_int nkn;
            ccx_int axis;
            ccx_int dep_node;
            int dep_dof;
            ccx_int dep_k = -1;
            double *u_cloud;
            double *grad;
            double theta;
            double residual = 0.0;
            double a_dep;
            double a_axis;
            double r_dep;
            double correction;
            ccx_int k;
            int d;
            int status;

            if (equation->mpc_kind != CCX_MPC_CONSTRAINT_MEANROT ||
                equation->terms == NULL || equation->term_count < 2 ||
                equation->mpc_group < 0 ||
                equation->mpc_group >= model->mpc_definition_count) {
                continue;
            }
            definition = &model->mpc_definitions[equation->mpc_group];
            if (definition->kind != CCX_MPC_CONSTRAINT_MEANROT) {
                continue;
            }
            nkn = definition->node_count;
            axis = definition->axis_node_index;
            if (axis < 0 || axis >= model->node_count ||
                !workspace->fixed[(size_t)axis * 6] ||
                definition->node_indices == NULL || nkn <= 0) {
                continue;
            }
            dep_node = equation->terms[0].node_index;
            dep_dof = equation->terms[0].dof - 1;
            if (dep_node < 0 || dep_node >= model->node_count ||
                dep_dof < 0 || dep_dof > 2) {
                continue;
            }
            for (k = 0; k < nkn; ++k) {
                if (definition->node_indices[k] == dep_node) {
                    dep_k = k;
                    break;
                }
            }
            if (dep_k < 0) {
                continue;
            }
            u_cloud = (double *)malloc((size_t)nkn * 3 * sizeof(*u_cloud));
            grad = (double *)malloc(((size_t)nkn * 3 + 1) * sizeof(*grad));
            if (u_cloud == NULL || grad == NULL) {
                free(u_cloud);
                free(grad);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配 MEANROT 反力计算数组失败");
                return error->code;
            }
            for (k = 0; k < nkn; ++k) {
                for (d = 0; d < 3; ++d) {
                    u_cloud[k * 3 + (ccx_int)d] =
                        workspace->u_global[
                            definition->node_indices[k] * 6 + (ccx_int)d];
                }
            }
            theta = workspace->u_global[(size_t)axis * 6];
            status = nl_mpc_meanrot_eval(
                model, definition->node_indices, nkn, axis, u_cloud, theta,
                grad, &residual, error);
            free(u_cloud);
            if (status != CCX_OK) {
                free(grad);
                return status;
            }
            a_dep = grad[dep_k * 3 + (ccx_int)dep_dof];
            a_axis = grad[(size_t)nkn * 3];
            free(grad);
            if (!isfinite(a_dep) || fabs(a_dep) <= 1.0e-300) {
                continue;
            }
            r_dep = result->internal_forces[
                (size_t)dep_node * 3 + (size_t)dep_dof];
            correction = -(a_axis / a_dep) * r_dep;
            result->internal_forces[(size_t)axis * 3] += correction;
            result->reactions[(size_t)axis * 3] += correction;
        }
    }
    if (workspace->has_rigid_body && result->internal_forces != NULL) {
        size_t b;

        /*
         * 有限转动刚性体的 REF/ROT 节点为独立广义自由度，旧程序 forces
         * 块在其中输出从节点内力对独立自由度的共轭广义力：REF 平动为
         * 从节点同向内力之和，ROT 自由度为从节点内力与有限转动切线
         * ∂R/∂w r 的乘积之和。
         */
        for (b = 0; b < (size_t)model->rigid_body_count; ++b) {
            const CcxRigidBody *body = &model->rigid_bodies[b];
            ccx_int ref = body->ref_node_index;
            ccx_int rot = body->rot_node_index;
            double w[3];
            double R[3][3];
            double dR[3][3][3];
            ccx_int n;
            int j;
            int k;
            int m;

            for (j = 0; j < 3; ++j) {
                w[j] = workspace->u_global[(size_t)rot * 6 + (size_t)j];
            }
            nl_rigid_rotation_derivative(w, R, dR);
            for (n = 0; n < body->node_count; ++n) {
                ccx_int node = body->node_indices[n];
                double r[3];

                for (j = 0; j < 3; ++j) {
                    r[j] = model->nodes[node].xyz[j] -
                           model->nodes[ref].xyz[j];
                }
                for (j = 0; j < 3; ++j) {
                    double force =
                        workspace->internal_global[(size_t)node * 6 +
                                                   (size_t)j];

                    result->internal_forces[(size_t)ref * 3 + (size_t)j] +=
                        force;
                    result->reactions[(size_t)ref * 3 + (size_t)j] +=
                        force;
                    for (k = 0; k < 3; ++k) {
                        double coefficient = 0.0;

                        for (m = 0; m < 3; ++m) {
                            coefficient += dR[j][m][k] * r[m];
                        }
                        result->internal_forces[
                            (size_t)rot * 3 + (size_t)k] +=
                            force * coefficient;
                        result->reactions[(size_t)rot * 3 + (size_t)k] +=
                            force * coefficient;
                    }
                }
            }
        }
    }
    if (model->pretension.defined) {
        ccx_int ref = model->pretension.ref_node_index;
        ccx_int dep = model->pretension.first_dependent_node_index;
        int dof = model->pretension.first_normal_dof;

        if (ref >= 0 && ref < model->node_count && dep >= 0 &&
            dep < model->node_count && dof >= 1 && dof <= 3 &&
            fabs(model->pretension.first_dependent_coefficient) > 1.0e-300 &&
            isfinite(model->pretension.first_dependent_coefficient) &&
            isfinite(model->pretension.reference_coefficient)) {
            result->internal_forces[ref * 3] +=
                -(model->pretension.reference_coefficient /
                  model->pretension.first_dependent_coefficient) *
                result->internal_forces[dep * 3 + (ccx_int)(dof - 1)];
        }
    }
    return CCX_OK;
}

/*
 * 提取几何非线性分析的各单元积分点和节点应力应变结果。
 * workspace：工作区；result：已分配数组的结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何或结果计算失败返回相应错误码。
 */
int nl_collect_element_results(CcxNlWorkspace *workspace,
                                      CcxStaticResult *result,
                                      CcxError *error)
{
    const CcxModel *model = workspace->model;
    double *node_weights = (double *)calloc(
        (size_t)model->node_count, sizeof(*node_weights));
    CcxSolidPointResult points[27];
    double point_stress_values[27 * CCX_SOLID_COMPONENTS];
    double point_strain_values[27 * CCX_SOLID_COMPONENTS];
    double point_mechanical_values[27 * CCX_SOLID_COMPONENTS];
    double point_energy_values[27];
    double local_nodal_stress[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_strain[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_mechanical[CCX_MAX_ELEMENT_NODES * CCX_SOLID_COMPONENTS];
    double local_nodal_energy[CCX_MAX_ELEMENT_NODES];
    double point_peeq_values[27];
    double local_nodal_peeq[CCX_MAX_ELEMENT_NODES];
    double point_state_values[27 * CCX_NL_SDV_COUNT];
    double local_nodal_state[CCX_MAX_ELEMENT_NODES * CCX_NL_SDV_COUNT];
    double local_displacement[CCX_MAX_ELEMENT_DOFS];
    double local_temperature[CCX_MAX_ELEMENT_NODES];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double local_stress[6];
    double local_strain[6];
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    ccx_int element_index;
    int a;
    int b;
    int c;
    int ip_count;
    int status;

    if (node_weights == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配节点平均权重失败");
        return error->code;
    }
    for (element_index = 0; element_index < model->element_count;
         ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        CcxNlElementCache *cache = &workspace->elements[element_index];
        const CcxElementTypeInfo *info = cache->info;
        int local_dof_count = cache->local_dof_count;
        int offset = (int)result->element_ip_offset[element_index];
        if (element->removed) {
            continue;
        }

        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT ||
            info->category == CCX_CATEGORY_GAP) {
            continue;
        }
        nl_element_global_dofs(element, global_dof);
        for (a = 0; a < local_dof_count; ++a) {
            local_displacement[a] = workspace->u_global[global_dof[a]];
        }
        for (a = 0; a < element->node_count; ++a) {
            local_temperature[a] =
                workspace->temperature_change[element->node_index[a]];
            local_total_temperature[a] =
                workspace->temperature_total[element->node_index[a]];
        }
        if (info->category == CCX_CATEGORY_TRUSS ||
            info->category == CCX_CATEGORY_BEAM ||
            info->category == CCX_CATEGORY_SHELL ||
            info->category == CCX_CATEGORY_MEMBRANE) {
            status = nl_update_element_temperature_material(
                cache, workspace->temperature_total, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
        }
        if (info->category == CCX_CATEGORY_SOLID) {
            const CcxMaterialHistory *history = NULL;
            CcxMaterialHistory *trial_history = NULL;
            if (cache->integration_point_count > 0) {
                history = &workspace->history[cache->state_offset];
                trial_history = &workspace->trial_history[cache->state_offset];
            }
            status = nl_solid_internal(
                cache, local_displacement, workspace->local_f, NULL, points,
                &ip_count, history, trial_history, local_temperature,
                local_total_temperature, 0.0, 0.0, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (b = 0; b < ip_count; ++b) {
                for (c = 0; c < 6; ++c) {
                    point_stress_values[b * 6 + c] = points[b].stress[c];
                    point_strain_values[b * 6 + c] = points[b].strain[c];
                    point_mechanical_values[b * 6 + c] =
                        points[b].mechanical_strain[c];
                    result->element_stress[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].stress[c];
                    result->element_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].strain[c];
                    result->element_mechanical_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].mechanical_strain[c];
                }
                if (history != NULL) {
                    for (c = 0; c < 6; ++c) {
                        result->element_plastic_strain[
                            ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                            history[b].plastic_strain[c];
                    }
                    result->element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)b] =
                        history[b].equivalent_plastic_strain;
                }
                point_peeq_values[b] =
                    result->element_equivalent_plastic_strain[
                        (size_t)offset + (size_t)b];
                if (result->element_state_variables != NULL) {
                    double *sdv = &result->element_state_variables[
                        ((size_t)offset + (size_t)b) * CCX_NL_SDV_COUNT];

                    for (c = 0; c < CCX_NL_SDV_COUNT; ++c) {
                        sdv[c] = 0.0;
                    }
                    if (history != NULL) {
                        sdv[0] = history[b].equivalent_plastic_strain;
                        sdv[7] = history[b].equivalent_plastic_strain;
                        for (c = 0; c < 3; ++c) {
                            sdv[1 + c] = history[b].plastic_strain[c];
                            sdv[8 + c] = history[b].plastic_strain[c];
                        }
                        for (c = 3; c < 6; ++c) {
                            double half =
                                0.5 * history[b].plastic_strain[c];

                            sdv[1 + c] = half;
                            sdv[8 + c] = half;
                        }
                        for (c = 0; c < 6; ++c) {
                            sdv[14 + c] = -history[b].back_stress[c];
                        }
                    }
                    for (c = 0; c < CCX_NL_SDV_COUNT; ++c) {
                        point_state_values[b * CCX_NL_SDV_COUNT + c] =
                            sdv[c];
                    }
                }
            }
            {
                double weights[27];
                double volume = 0.0;
                int weight_count = 0;

                status = ccx_solid_integration_weights(
                    &cache->solid, weights, 27, &weight_count, &volume,
                    error);
                if (status != CCX_OK) {
                    free(node_weights);
                    return status;
                }
                if (weight_count != ip_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "非线性实体能量积分点数与体积权重不一致");
                    free(node_weights);
                    return error->code;
                }
                result->element_volume[element_index] = volume;
                result->element_internal_energy[element_index] = 0.0;
                for (b = 0; b < ip_count; ++b) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_SOLID, points[b].stress,
                        points[b].mechanical_strain);
                    result->element_energy_density[
                        (size_t)offset + (size_t)b] = energy;
                    result->element_internal_energy[element_index] +=
                        weights[b] * energy;
                    point_energy_values[b] = energy;
                }
            }
            status = ccx_solid_extrapolate_to_nodes(
                &cache->solid, point_stress_values, ip_count,
                local_nodal_stress, 6, error);
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_strain_values, ip_count,
                    local_nodal_strain, 6, error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_mechanical_values, ip_count,
                    local_nodal_mechanical, 6, error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_peeq_values, ip_count,
                    local_nodal_peeq, 1, error);
            }
            if (status == CCX_OK) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_energy_values, ip_count,
                    local_nodal_energy, 1, error);
            }
            if (status == CCX_OK &&
                result->element_state_variables != NULL) {
                status = ccx_solid_extrapolate_to_nodes(
                    &cache->solid, point_state_values, ip_count,
                    local_nodal_state, CCX_NL_SDV_COUNT, error);
            }
            if (status != CCX_OK) {
                free(node_weights);
                return status;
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
                result->nodal_equivalent_plastic_strain[node_index] +=
                    local_nodal_peeq[a];
                if (result->nodal_state_variables != NULL) {
                    for (c = 0; c < CCX_NL_SDV_COUNT; ++c) {
                        result->nodal_state_variables[
                            (size_t)node_index * CCX_NL_SDV_COUNT +
                            (size_t)c] +=
                            local_nodal_state[
                                a * CCX_NL_SDV_COUNT + c];
                    }
                }
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            if (element->type == CCX_ELEMENT_T3D3) {
                CcxTruss3PointResult points3[3];
                double coordinates3[3][3];
                double force3[9];
                double average_stress[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                double average_strain[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                double average_mechanical[6] = {
                    0.0, 0.0, 0.0, 0.0, 0.0, 0.0
                };
                double axial_stress = 0.0;
                double axial_force = 0.0;
                double volume = 0.0;
                double weight_sum = 0.0;
                double internal_energy = 0.0;
                int point_count = 0;
                int node;
                int point;

                for (node = 0; node < 3; ++node) {
                    for (a = 0; a < 3; ++a) {
                        coordinates3[node][a] =
                            cache->reference_coordinates[node][a];
                    }
                }
                for (a = 0; a < 3; ++a) {
                    if (local_temperature[a] != 0.0) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "T3D3 桁架不支持温度载荷");
                        free(node_weights);
                        return error->code;
                    }
                }
                status = ccx_truss_3d_internal(
                    (const double (*)[3])coordinates3, local_displacement,
                    cache->material,
                    cache->section->area, 0, force3, NULL, points3,
                    &point_count, &axial_stress, &axial_force, &volume,
                    error);
                if (status != CCX_OK) {
                    free(node_weights);
                    return status;
                }
                if (point_count != 3 ||
                    result->element_ip_count[element_index] != 3) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "非线性 T3D3 桁架积分点数量与结果布局不一致");
                    free(node_weights);
                    return error->code;
                }
                result->element_axial_stress[element_index] = axial_stress;
                result->element_axial_force[element_index] = axial_force;
                for (point = 0; point < 3; ++point) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_TRUSS, points3[point].stress,
                        points3[point].mechanical_strain);

                    for (c = 0; c < 6; ++c) {
                        result->element_stress[
                            ((size_t)offset + (size_t)point) * 6 +
                            (size_t)c] = points3[point].stress[c];
                        result->element_strain[
                            ((size_t)offset + (size_t)point) * 6 +
                            (size_t)c] = points3[point].strain[c];
                        result->element_mechanical_strain[
                            ((size_t)offset + (size_t)point) * 6 +
                            (size_t)c] =
                            points3[point].mechanical_strain[c];
                        average_stress[c] += points3[point].weight *
                                             points3[point].stress[c];
                        average_strain[c] += points3[point].weight *
                                             points3[point].strain[c];
                        average_mechanical[c] +=
                            points3[point].weight *
                            points3[point].mechanical_strain[c];
                    }
                    result->element_energy_density[
                        (size_t)offset + (size_t)point] = energy;
                    internal_energy += points3[point].weight *
                                       cache->section->area * energy;
                    weight_sum += points3[point].weight;
                }
                if (!(volume > 0.0) || !(weight_sum > 0.0) ||
                    !isfinite(internal_energy) || !isfinite(volume)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "非线性 T3D3 桁架能量或参考体积无效");
                    free(node_weights);
                    return error->code;
                }
                for (c = 0; c < 6; ++c) {
                    average_stress[c] /= weight_sum;
                    average_strain[c] /= weight_sum;
                    average_mechanical[c] /= weight_sum;
                }
                result->element_volume[element_index] = volume;
                result->element_internal_energy[element_index] =
                    internal_energy;
                for (a = 0; a < 3; ++a) {
                    ccx_int node_index = element->node_index[a];

                    for (c = 0; c < 6; ++c) {
                        result->nodal_stress[node_index * 6 + (size_t)c] +=
                            average_stress[c];
                        result->nodal_strain[node_index * 6 + (size_t)c] +=
                            average_strain[c];
                        result->nodal_mechanical_strain[
                            node_index * 6 + (size_t)c] +=
                            average_mechanical[c];
                    }
                    result->nodal_energy_density[node_index] +=
                        internal_energy / volume;
                    node_weights[node_index] += 1.0;
                    if (result->nodal_section_forces != NULL) {
                        result->nodal_section_forces[
                            (size_t)node_index * 6 + 2] += axial_force;
                    }
                }
                continue;
            }
            double dx[3];
            double length;
            double stretch;
            double green_strain;
            double second_pk;
            double axial_stress;
            double axial_force;
            double mechanical_strain;
            double thermal_strain[6];
            double delta_temperature =
                0.5 * (local_temperature[0] + local_temperature[1]);
            if (!ccx_material_expansion_is_isotropic(cache->material)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非实体单元不支持各向异性热膨胀：%s",
                              cache->material->name);
                free(node_weights);
                return error->code;
            }
            status = ccx_elastic_thermal_strain(
                cache->material, delta_temperature, thermal_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (a = 0; a < 3; ++a) {
                dx[a] = cache->reference_coordinates[1][a] -
                        cache->reference_coordinates[0][a] +
                        local_displacement[3 + a] - local_displacement[a];
            }
            length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
            stretch = length / cache->truss.length;
            green_strain = 0.5 * (stretch * stretch - 1.0);
            mechanical_strain = green_strain - thermal_strain[0];
            second_pk = cache->material->young * mechanical_strain;
            axial_stress = second_pk * stretch;
            axial_force = axial_stress * cache->section->area;
            result->element_axial_stress[element_index] = axial_stress;
            result->element_axial_force[element_index] = axial_force;
            memset(local_stress, 0, sizeof(local_stress));
            memset(local_strain, 0, sizeof(local_strain));
            for (a = 0; a < 3; ++a) {
                for (b = 0; b < 3; ++b) {
                    int component;
                    if (a == 0 && b == 0) {
                        component = 0;
                    } else if (a == 1 && b == 1) {
                        component = 1;
                    } else if (a == 2 && b == 2) {
                        component = 2;
                    } else if ((a == 0 && b == 1) || (a == 1 && b == 0)) {
                        component = 3;
                    } else if ((a == 0 && b == 2) || (a == 2 && b == 0)) {
                        component = 4;
                    } else {
                        component = 5;
                    }
                    local_stress[component] += axial_stress *
                        cache->truss.direction[a] *
                        cache->truss.direction[b];
                    local_strain[component] += green_strain *
                        cache->truss.direction[a] *
                        cache->truss.direction[b];
                }
            }
            for (c = 0; c < 6; ++c) {
                result->element_stress[(size_t)offset * 6 + (size_t)c] =
                    local_stress[c];
                result->element_strain[(size_t)offset * 6 + (size_t)c] =
                    local_strain[c];
                result->element_mechanical_strain[
                    (size_t)offset * 6 + (size_t)c] =
                    local_strain[c] - thermal_strain[c];
            }
            {
                double energy = ccx_static_energy_density_value(
                    CCX_CATEGORY_TRUSS, local_stress,
                    &result->element_mechanical_strain[
                        (size_t)offset * 6]);
                double volume =
                    cache->truss.length * cache->section->area;
                if (!(cache->section->area > 0.0) || !(volume > 0.0) ||
                    !isfinite(energy) || !isfinite(volume)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "非线性桁架单元能量或参考体积无效");
                    free(node_weights);
                    return error->code;
                }
                result->element_energy_density[(size_t)offset] = energy;
                result->element_volume[element_index] = volume;
                result->element_internal_energy[element_index] =
                    energy * volume;
                for (a = 0; a < 2; ++a) {
                    result->nodal_energy_density[element->node_index[a]] +=
                        energy;
                }
            }
            for (a = 0; a < 2; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_strain[c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_strain[c] - thermal_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            double local_deformation[CCX_MAX_ELEMENT_DOFS];
            double axes_current[3][3];
            double thermal_strain[6];
            double delta_temperature;
            status = CCX_OK;
            if (element->node_count == 2) {
                delta_temperature =
                    0.5 * (local_temperature[0] + local_temperature[1]);
            } else {
                delta_temperature =
                    (local_temperature[0] +
                     4.0 * local_temperature[1] +
                     local_temperature[2]) / 6.0;
            }
            status = ccx_elastic_thermal_strain(
                cache->material, delta_temperature, thermal_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = nl_beam_local_deformation(
                cache, local_displacement, local_deformation, axes_current,
                error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = ccx_beam_axial_results(
                element->type, &cache->beam, cache->section, cache->material,
                local_deformation, thermal_strain[0], local_stress,
                local_strain, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            for (c = 0; c < 6; ++c) {
                result->element_stress[(size_t)offset * 6 + (size_t)c] =
                    local_stress[c];
                result->element_strain[(size_t)offset * 6 + (size_t)c] =
                    local_strain[c];
                result->element_mechanical_strain[
                    (size_t)offset * 6 + (size_t)c] =
                    local_strain[c] - thermal_strain[c];
            }
            {
                double energy = ccx_static_energy_density_value(
                    CCX_CATEGORY_BEAM, local_stress,
                    &result->element_mechanical_strain[
                        (size_t)offset * 6]);
                double volume =
                    cache->beam.length * cache->section->area;
                if (!(cache->section->area > 0.0) || !(volume > 0.0) ||
                    !isfinite(energy) || !isfinite(volume)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "非线性梁单元能量或参考体积无效");
                    free(node_weights);
                    return error->code;
                }
                result->element_energy_density[(size_t)offset] = energy;
                result->element_volume[element_index] = volume;
                result->element_internal_energy[element_index] =
                    energy * volume;
                for (a = 0; a < element->node_count; ++a) {
                    result->nodal_energy_density[element->node_index[a]] +=
                        energy;
                }
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_strain[c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_strain[c] - thermal_strain[c];
                }
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_MEMBRANE) {
            int membrane_ip = 0;
            double local_nodal_membrane_stress[6] = {0.0, 0.0, 0.0,
                                                     0.0, 0.0, 0.0};
            double local_nodal_membrane_strain[6] = {0.0, 0.0, 0.0,
                                                     0.0, 0.0, 0.0};
            double local_nodal_membrane_mechanical[6] = {0.0, 0.0, 0.0,
                                                        0.0, 0.0, 0.0};
            double membrane_volume = 0.0;
            double membrane_internal_energy = 0.0;
            double membrane_nodal_energy = 0.0;
            status = nl_membrane_internal(
                cache, local_displacement, workspace->local_f, NULL, points,
                &membrane_ip, local_temperature, 0.0, 0.0, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            if (membrane_ip <= 0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性薄膜单元积分点数量无效");
                free(node_weights);
                return error->code;
            }
            for (b = 0; b < membrane_ip; ++b) {
                double energy = ccx_static_energy_density_value(
                    CCX_CATEGORY_MEMBRANE, points[b].stress,
                    points[b].mechanical_strain);
                for (c = 0; c < 6; ++c) {
                    result->element_stress[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].stress[c];
                    result->element_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].strain[c];
                    result->element_mechanical_strain[
                        ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                        points[b].mechanical_strain[c];
                    local_nodal_membrane_stress[c] += points[b].stress[c];
                    local_nodal_membrane_strain[c] += points[b].strain[c];
                    local_nodal_membrane_mechanical[c] +=
                        points[b].mechanical_strain[c];
                }
                result->element_energy_density[
                    (size_t)offset + (size_t)b] = energy;
                membrane_internal_energy += points[b].weight * energy;
                membrane_volume += points[b].weight;
                membrane_nodal_energy += energy;
            }
            for (c = 0; c < 6; ++c) {
                local_nodal_membrane_stress[c] /= (double)membrane_ip;
                local_nodal_membrane_strain[c] /= (double)membrane_ip;
                local_nodal_membrane_mechanical[c] /= (double)membrane_ip;
            }
            membrane_nodal_energy /= (double)membrane_ip;
            result->element_internal_energy[element_index] =
                membrane_internal_energy;
            result->element_volume[element_index] = membrane_volume;
            if (!(membrane_volume > 0.0) || !isfinite(membrane_volume)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性薄膜单元参考体积无效");
                free(node_weights);
                return error->code;
            }
            for (a = 0; a < element->node_count; ++a) {
                ccx_int node_index = element->node_index[a];
                for (c = 0; c < 6; ++c) {
                    result->nodal_stress[node_index * 6 + (size_t)c] +=
                        local_nodal_membrane_stress[c];
                    result->nodal_strain[node_index * 6 + (size_t)c] +=
                        local_nodal_membrane_strain[c];
                    result->nodal_mechanical_strain[node_index * 6 +
                                                     (size_t)c] +=
                        local_nodal_membrane_mechanical[c];
                }
                result->nodal_energy_density[node_index] +=
                    membrane_nodal_energy;
                node_weights[node_index] += 1.0;
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double local_deformation[CCX_MAX_ELEMENT_DOFS];
            double axes_current[3][3];
            double shell_nodal_energy = 0.0;
            int shell_ip = 0;
            status = nl_shell_local_deformation(
                cache, local_displacement, local_deformation, axes_current,
                error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            status = ccx_shell_integration_results(
                &cache->shell, cache->material, local_deformation,
                local_temperature,
                points, 27, &shell_ip, error);
            if (status != CCX_OK) {
                free(node_weights);
                return status;
            }
            if (shell_ip <= 0 ||
                shell_ip != result->element_ip_count[element_index]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性壳单元积分点数量与结果布局不一致");
                free(node_weights);
                return error->code;
            }
            memset(local_nodal_stress, 0, sizeof(local_nodal_stress));
            memset(local_nodal_strain, 0, sizeof(local_nodal_strain));
            memset(local_nodal_mechanical, 0,
                   sizeof(local_nodal_mechanical));
            {
                double shell_weights[27];
                double shell_volume = 0.0;
                status = ccx_static_shell_point_weights(
                    &cache->shell, points, shell_ip, shell_weights,
                    &shell_volume, error);
                if (status != CCX_OK) {
                    free(node_weights);
                    return status;
                }
                result->element_volume[element_index] = shell_volume;
                result->element_internal_energy[element_index] = 0.0;
                for (b = 0; b < shell_ip; ++b) {
                    double energy = ccx_static_energy_density_value(
                        CCX_CATEGORY_SHELL, points[b].stress,
                        points[b].mechanical_strain);
                    result->element_energy_density[
                        (size_t)offset + (size_t)b] = energy;
                    result->element_internal_energy[element_index] +=
                        shell_weights[b] * energy;
                    shell_nodal_energy += energy;
                }
                shell_nodal_energy /= (double)shell_ip;
            }
            {
                double averaged_mechanical[6] = {0.0, 0.0, 0.0,
                                                 0.0, 0.0, 0.0};
                for (b = 0; b < shell_ip; ++b) {
                    for (c = 0; c < 6; ++c) {
                        result->element_stress[
                            ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                            points[b].stress[c];
                        result->element_strain[
                            ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                            points[b].strain[c];
                        result->element_mechanical_strain[
                            ((size_t)offset + (size_t)b) * 6 + (size_t)c] =
                            points[b].mechanical_strain[c];
                        local_nodal_stress[c] += points[b].stress[c];
                        local_nodal_strain[c] += points[b].strain[c];
                        averaged_mechanical[c] +=
                            points[b].mechanical_strain[c];
                    }
                }
                for (c = 0; c < 6; ++c) {
                    local_nodal_stress[c] /= (double)shell_ip;
                    local_nodal_strain[c] /= (double)shell_ip;
                    averaged_mechanical[c] /= (double)shell_ip;
                    local_nodal_mechanical[c] = averaged_mechanical[c];
                }
            }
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
                    shell_nodal_energy;
                node_weights[node_index] += 1.0;
            }
        }
    }
    for (a = 0; a < model->node_count; ++a) {
        if (node_weights[a] > 0.0) {
            for (c = 0; c < 6; ++c) {
                result->nodal_stress[(size_t)a * 6 + (size_t)c] /=
                    node_weights[a];
                result->nodal_strain[(size_t)a * 6 + (size_t)c] /=
                    node_weights[a];
                result->nodal_mechanical_strain[(size_t)a * 6 +
                                                 (size_t)c] /=
                    node_weights[a];
            }
            result->nodal_energy_density[a] /= node_weights[a];
            result->nodal_equivalent_plastic_strain[a] /= node_weights[a];
            if (result->nodal_state_variables != NULL) {
                for (c = 0; c < CCX_NL_SDV_COUNT; ++c) {
                    result->nodal_state_variables[
                        (size_t)a * CCX_NL_SDV_COUNT + (size_t)c] /=
                        node_weights[a];
                }
            }
            if (result->nodal_section_forces != NULL) {
                for (c = 0; c < 6; ++c) {
                    result->nodal_section_forces[
                        (size_t)a * 6 + (size_t)c] /= node_weights[a];
                }
            }
        }
    }
    free(node_weights);
    return CCX_OK;
}
