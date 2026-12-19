/*
 * 单分析步瞬态耦合温度-位移求解：coupled 源文件。
 * 实现解析校验、热传导（含接触间隙导热）与隐式 HHT-α 几何非线性
 * 结构方程的块迭代耦合求解及增量历史结果保存。
 */

#include "analysis_internal.h"
#include "coupled_internal.h"
#include "heat_internal.h"
#include "nlgeom_internal.h"
#include "solver.h"
#include "contact.h"
#include "../contact/contact_internal.h"
#include "element.h"

/*
 * 初始化耦合结果结构并清零。
 * result：待初始化的结果结构。
 */
void ccx_coupled_result_init(CcxCoupledResult *result)
{
    if (result != NULL) {
        memset(result, 0, sizeof(*result));
    }
}

/*
 * 释放耦合结果拥有的全部动态数组并清零。
 * result：待释放的结果结构，允许为 NULL。
 */
void ccx_coupled_result_free(CcxCoupledResult *result)
{
    if (result == NULL) {
        return;
    }
    free(result->increment_times);
    free(result->increment_iterations);
    free(result->increment_residuals);
    free(result->increment_flux_residuals);
    free(result->increment_temperatures);
    free(result->increment_displacements);
    free(result->increment_velocities);
    free(result->temperatures);
    free(result->displacements);
    free(result->velocities);
    free(result->contact_offsets);
    free(result->contact_history);
    free(result->contact_statuses);
    ccx_coupled_result_init(result);
}

/*
 * 校验耦合温度-位移分析的模型、材料、边界、接触与输出范围。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：满足本阶段范围返回 CCX_OK，否则写入明确错误并返回错误码。
 */
int ccx_analysis_validate_coupled(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  CcxError *error)
{
    ccx_int i;
    int has_initial = 0;
    int mixed;
    int single_ok;
    int mixed_ok;
    int unsupported_output;

    if (spec == NULL || !spec->has_coupled || model == NULL) {
        return CCX_OK;
    }
    mixed = spec->static_coupled_steady_two_step;
    single_ok = (spec->step_count == 1 && !spec->has_static &&
                 !spec->has_dynamic && !spec->has_frequency &&
                 !spec->has_buckle && !spec->has_modal_dynamic &&
                 !spec->has_steady_state && !spec->has_heat &&
                 !spec->has_visco && !spec->perturbation &&
                 !spec->has_preload && !spec->static_two_step &&
                 !spec->static_two_step_nlgeom && !mixed);
    mixed_ok = (mixed && spec->step_count == 2 && spec->has_coupled &&
                spec->coupled_steady_state && spec->has_preload &&
                spec->preload_from_static && !spec->preload_nlgeom &&
                !spec->static_two_step && !spec->static_two_step_nlgeom &&
                !spec->has_static && !spec->has_dynamic &&
                !spec->has_frequency && !spec->has_buckle &&
                !spec->has_modal_dynamic && !spec->has_steady_state &&
                !spec->has_heat && !spec->has_visco && !spec->perturbation);
    if (!single_ok && !mixed_ok) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移仅支持单分析步或线性静力+耦合稳态两步"
                      "混合序列，不能与动力、模态、屈曲、稳态频响、热传导、"
                      "*VISCO、多步、预载或扰动组合");
        return error->code;
    }
    if (mixed && !spec->coupled_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "静态+耦合两步混合序列仅支持 STEADY STATE 稳态耦合"
                      "温度-位移分析步");
        return error->code;
    }
    if (spec->step_amplitude == 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移暂不支持 *STEP,AMPLITUDE=RAMP");
        return error->code;
    }
    if (model->node_count <= 0 || model->element_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "耦合温度-位移模型缺少节点或单元");
        return error->code;
    }
    if (model->tie_count > 0 || model->pretension.defined ||
        model->rigid_body_count > 0 || model->coupling_definition_count > 0 ||
        model->distributing_coupling_count > 0 ||
        model->mpc_definition_count > 0 || model->equation_count > 0 ||
        ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移不支持绑定、预紧、刚性体、耦合、*TRANSFORM、"
                      "*MPC 或 *EQUATION 组合");
        return error->code;
    }
    if (model->amplitude_count > 0 || spec->temperature_count > 0 ||
        model->load_count > 0 || model->dload_count > 0 ||
        spec->thermal_dflux_count > 0 || spec->thermal_cflux_count > 0 ||
        spec->thermal_film_count > 0 || spec->thermal_radiate_count > 0 ||
        model->initial_plastic_strain_count > 0 ||
        model->initial_stress_defined || model->initial_stress_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移仅支持温度边界与机械位移边界，不支持 "
                      "*AMPLITUDE、*TEMPERATURE、机械 *CLOAD/*DLOAD、热流/"
                      "对流/辐射载荷、初始塑性应变或初始应力");
        return error->code;
    }
    unsupported_output =
        (spec->contact_print_cels || spec->contact_print_cnum ||
         spec->contact_print_cf || spec->contact_print_cfn ||
         spec->contact_print_cfs || spec->contact_print_totals != 0 ||
         spec->contact_file_cdisp || spec->contact_file_cstress ||
         spec->contact_file_cels ||
         (!spec->coupled_steady_state &&
          (spec->node_print_u || spec->node_print_nt || spec->el_print_s)) ||
         spec->node_print_rot ||
         spec->node_print_rf || spec->node_print_totals != 0 ||
         spec->node_print_global != 0 || spec->node_print_request_count > 0 ||
         spec->el_print_e || spec->el_print_me ||
        spec->el_print_peeq || spec->el_print_cent ||
        spec->el_print_coord || spec->el_print_ener ||
        spec->el_print_else || spec->el_print_elke ||
        spec->el_print_evol || spec->el_print_totals != 0 ||
        spec->node_print_rfl || spec->el_print_hfl ||
        spec->node_file_u || spec->node_file_rot || spec->node_file_nt ||
        spec->node_file_rf || spec->node_file_pu || spec->node_file_v ||
        spec->el_file_s || spec->el_file_section_forces ||
        spec->el_file_e || spec->el_file_the || spec->el_file_me ||
        spec->el_file_phs || spec->el_file_peeq || spec->el_file_sdv ||
        spec->el_file_ener || spec->el_file_noe ||
        spec->section_print_count > 0);
    if (unsupported_output) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移暂不支持该打印或文件输出项（瞬态仅支持 "
                      "*CONTACT PRINT 的 CDIS/CSTRESS，稳态仅支持 *NODE PRINT "
                      "的 U/NT 与 *EL PRINT 的 S）");
        return error->code;
    }
    if (!(spec->coupled_initial_increment > 0.0) ||
        !isfinite(spec->coupled_initial_increment) ||
        !(spec->coupled_time_period > 0.0) ||
        !isfinite(spec->coupled_time_period) ||
        spec->coupled_initial_increment > spec->coupled_time_period) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "耦合温度-位移初始增量与总时间必须为正有限数且初始增量"
                      "不大于总时间");
        return error->code;
    }
    if (!(spec->coupled_min_increment > 0.0) ||
        !isfinite(spec->coupled_min_increment) ||
        !(spec->coupled_max_increment > 0.0) ||
        !isfinite(spec->coupled_max_increment) ||
        spec->coupled_max_increment < spec->coupled_min_increment ||
        !(spec->coupled_deltmx > 0.0) ||
        !isfinite(spec->coupled_deltmx)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "耦合温度-位移时间增量边界或 DELTMX 无效");
        return error->code;
    }
    if (model->contact_pair_count > 0) {
        for (i = 0; i < model->contact_pair_count; ++i) {
            const CcxContactPair *pair = &model->contact_pairs[i];
            const CcxSurfaceInteraction *interaction;
            ccx_int interaction_index;

            if (pair->type != 1) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "耦合温度-位移接触仅支持 NODE TO SURFACE 类型");
                return error->code;
            }
            if (pair->clearance_defined || pair->adjust_mode != 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "耦合温度-位移接触不支持 *CLEARANCE 或 ADJUST");
                return error->code;
            }
            if (pair->slave_surface < 0 ||
                pair->slave_surface >= model->surface_count ||
                pair->master_surface < 0 ||
                pair->master_surface >= model->surface_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "耦合温度-位移接触对引用了不存在的表面");
                return error->code;
            }
            interaction_index =
                ccx_model_find_interaction(model, pair->interaction);
            if (interaction_index == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "耦合温度-位移接触对引用了未定义的相互作用：%s",
                              pair->interaction);
                return error->code;
            }
            interaction = &model->interactions[interaction_index];
            if (!interaction->behavior_defined ||
                !interaction->behavior_linear ||
                interaction->behavior_tied ||
                interaction->behavior_exponential ||
                interaction->behavior_tabular ||
                interaction->behavior_hard) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "耦合温度-位移接触仅支持 LINEAR 压力-过盈关系"
                              "（不支持 TIED/指数/TABULAR/HARD）：%s",
                              interaction->name);
                return error->code;
            }
            if (interaction->friction_defined ||
                interaction->contact_damping_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "耦合温度-位移接触不支持 *FRICTION 或 "
                              "*CONTACT DAMPING：%s", interaction->name);
                return error->code;
            }
        }
    }
    for (i = 0; i < (ccx_int)model->material_count; ++i) {
        const CcxMaterial *material = &model->materials[i];

        if (!material->elastic_defined ||
            material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
            material->elastic_temperature_dependent ||
            !(material->young > 0.0) || !isfinite(material->young) ||
            !(material->poisson > -1.0) || !(material->poisson < 0.5)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "耦合温度-位移仅支持常值各向同性线弹性材料：%s",
                          material->name);
            return error->code;
        }
        if (material->expansion_defined &&
            (material->expansion_type != CCX_EXPANSION_ISOTROPIC ||
             material->expansion_temperature_dependent ||
             !isfinite(material->expansion) ||
             !isfinite(material->expansion_zero))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "耦合温度-位移仅支持常值各向同性热膨胀：%s",
                          material->name);
            return error->code;
        }
        if (!material->conductivity_defined ||
            !(material->conductivity > 0.0) ||
            !isfinite(material->conductivity) ||
            !material->specific_heat_defined ||
            !(material->specific_heat > 0.0) ||
            !isfinite(material->specific_heat) ||
            !material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合温度-位移材料需要正的 *CONDUCTIVITY、"
                          "*SPECIFIC HEAT 与 *DENSITY：%s", material->name);
            return error->code;
        }
        if (material->plastic_defined || material->creep_defined ||
            material->hyperelastic_defined || material->hyperfoam_defined ||
            material->mohr_coulomb_defined ||
            material->johnson_cook_defined || material->cyclic_point_count > 0 ||
            material->density_temperature_dependent) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "耦合温度-位移不支持材料非线性或温度相关条目：%s",
                          material->name);
            return error->code;
        }
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);

        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 || element->type == CCX_ELEMENT_C3D8I ||
            !ccx_heat_type_supported(element->type)) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "耦合温度-位移仅支持三维实体 C3D4/C3D6/C3D8/"
                          "C3D8R/C3D10/C3D15/C3D20/C3D20R（不支持 C3D8I、"
                          "二维、壳梁或连接单元）：%" PRId64, element->id);
            return error->code;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count ||
            model->sections[element->section_index].material_index < 0 ||
            model->sections[element->section_index].material_index >=
                model->material_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合温度-位移单元截面或材料无效：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    for (i = 0; i < model->node_count; ++i) {
        if (!isfinite(model->nodes[i].initial_temperature)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合温度-位移节点初始温度不是有限数：%" PRId64,
                          model->nodes[i].id);
            return error->code;
        }
        if (model->nodes[i].initial_temperature_defined) {
            has_initial = 1;
        }
    }
    if (!has_initial) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移分析缺少 *INITIAL CONDITIONS,"
                      "TYPE=TEMPERATURE 初始温度尚未支持");
        return error->code;
    }
    for (i = 0; i < spec->thermal_boundary_count; ++i) {
        const CcxThermalBoundary *boundary = &spec->thermal_boundaries[i];

        if (boundary->node_index < 0 ||
            boundary->node_index >= model->node_count ||
            !isfinite(boundary->value)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "耦合温度-位移热温度边界引用无效节点或温度值");
            return error->code;
        }
    }
    if (spec->thermal_boundary_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "耦合温度-位移缺少温度边界（*BOUNDARY 自由度 11）");
        return error->code;
    }
    for (i = 0; i < model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];
        int dof;

        for (dof = 0; dof < 6; ++dof) {
            if ((constraint->dof_mask & (1U << (unsigned int)dof)) != 0 &&
                constraint->amplitude_index[dof] >= 0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "耦合温度-位移暂不支持带振幅的机械位移约束");
                return error->code;
            }
        }
    }
    return CCX_OK;
}

/*
 * 建立三维实体一致质量矩阵在自由方程空间中的稀疏条目。
 * workspace：几何非线性工作区（参考构型单元缓存与自由度映射）；
 * entries/count/capacity：输出自由方程矩阵条目；error：错误对象。
 * 返回值：成功返回 CCX_OK，质量矩阵计算或内存错误返回错误码。
 */
static int coupled_build_mass(const CcxNlWorkspace *workspace,
                              CcxSolverEntry **entries, size_t *count,
                              size_t *capacity, CcxError *error)
{
    size_t element_count = (size_t)workspace->element_count;
    double *local_mass = NULL;
    size_t i;

    local_mass = (double *)malloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * (size_t)CCX_MAX_ELEMENT_DOFS *
        sizeof(*local_mass));
    if (local_mass == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合一致质量矩阵工作数组失败");
        return error->code;
    }
    for (i = 0; i < element_count; ++i) {
        const CcxNlElementCache *cache = &workspace->elements[i];
        const CcxElement *element;
        int node_count;
        int local_dof_count;
        int a;
        int b;
        int c;
        int d;
        int status;

        if (cache->info == NULL ||
            cache->info->category != CCX_CATEGORY_SOLID ||
            cache->solid.dimension != 3) {
            continue;
        }
        element = cache->element;
        node_count = element->node_count;
        local_dof_count = node_count * 3;
        memset(local_mass, 0,
               (size_t)local_dof_count * (size_t)local_dof_count *
                   sizeof(*local_mass));
        status = ccx_solid_mass_implicit(&cache->solid, cache->base_material,
                                         local_mass, error);
        if (status != CCX_OK) {
            free(local_mass);
            return status;
        }
        for (a = 0; a < node_count; ++a) {
            for (c = 0; c < 3; ++c) {
                ccx_int ga = element->node_index[a] * 6 + c;
                ccx_int fa = workspace->free_index[ga];

                if (fa == CCX_INDEX_NONE) {
                    continue;
                }
                for (b = 0; b < node_count; ++b) {
                    for (d = 0; d < 3; ++d) {
                        ccx_int gb = element->node_index[b] * 6 + d;
                        ccx_int fb = workspace->free_index[gb];
                        double value;

                        if (fb == CCX_INDEX_NONE) {
                            continue;
                        }
                        value = local_mass[
                            (size_t)(a * 3 + c) *
                                (size_t)local_dof_count +
                            (size_t)(b * 3 + d)];
                        status = coupled_add_entry(entries, count, capacity,
                                                   fa, fb, value, error);
                        if (status != CCX_OK) {
                            free(local_mass);
                            return status;
                        }
                    }
                }
            }
        }
    }
    free(local_mass);
    return CCX_OK;
}

/*
 * 合并质量矩阵与缩放后的切线刚度矩阵条目，形成有效代数矩阵。
 * mass/count/scale_mass 与 stiffness/count/scale_stiffness：两部分条目；
 * output/output_count：输出条目；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int coupled_combine_matrices(const CcxSolverEntry *mass,
                                     size_t mass_count, double scale_mass,
                                     const CcxSolverEntry *stiffness,
                                     size_t stiffness_count,
                                     double scale_stiffness,
                                     CcxSolverEntry **output,
                                     size_t *output_count, CcxError *error)
{
    size_t total = mass_count + stiffness_count;
    CcxSolverEntry *entries = NULL;
    size_t i;
    size_t write = 0;

    *output = NULL;
    *output_count = 0;
    if (total == 0) {
        return CCX_OK;
    }
    entries = (CcxSolverEntry *)malloc(total * sizeof(*entries));
    if (entries == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合有效矩阵条目失败");
        return error->code;
    }
    for (i = 0; i < mass_count; ++i) {
        double value = scale_mass * mass[i].value;

        if (value != 0.0) {
            entries[write].row = mass[i].row;
            entries[write].col = mass[i].col;
            entries[write].value = value;
            ++write;
        }
    }
    for (i = 0; i < stiffness_count; ++i) {
        double value = scale_stiffness * stiffness[i].value;

        if (value != 0.0) {
            entries[write].row = stiffness[i].row;
            entries[write].col = stiffness[i].col;
            entries[write].value = value;
            ++write;
        }
    }
    *output = entries;
    *output_count = write;
    return CCX_OK;
}

/*
 * 追加一个收敛增量的结果历史（时间、温度、位移、接触状态等），按增量
 * 数量重新分配结果数组并保留已有内容。
 * result：耦合结果；node_count：节点数；status_count：每增量接触状态数；
 * statuses：当前增量全部接触状态数组；time、iterations、residual、
 * flux_residual：增量摘要；temperature、displacement、velocity：当前增量
 * 节点结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int coupled_result_append(CcxCoupledResult *result,
                                 ccx_int node_count,
                                 ccx_int status_count,
                                 const CcxContactStatus *statuses,
                                 double time, ccx_int iterations,
                                 double residual, double flux_residual,
                                 const double *temperature,
                                 const double *displacement,
                                 const double *velocity,
                                 CcxError *error)
{
    size_t old_count = (size_t)result->increment_count;
    size_t new_count = old_count + 1;
    size_t nodes = (size_t)node_count;
    size_t dofs = nodes * 3;
    size_t statuses_new = new_count * (size_t)status_count;
    double *ptr_d;
    ccx_int *ptr_i;

#define COUPLED_RESIZE_D(pointer, new_size)                                  \
    do {                                                                     \
        ptr_d = (double *)realloc((pointer), (new_size) * sizeof(double));   \
        if (ptr_d == NULL) {                                                 \
            ccx_error_set(error, CCX_ERR_MEMORY, 0,                          \
                          "分配耦合结果历史数组失败");                       \
            return error->code;                                              \
        }                                                                    \
        (pointer) = ptr_d;                                                   \
    } while (0)

    COUPLED_RESIZE_D(result->increment_times, new_count);
    COUPLED_RESIZE_D(result->increment_residuals, new_count);
    COUPLED_RESIZE_D(result->increment_flux_residuals, new_count);
    COUPLED_RESIZE_D(result->increment_temperatures, new_count * nodes);
    COUPLED_RESIZE_D(result->increment_displacements, new_count * dofs);
    COUPLED_RESIZE_D(result->increment_velocities, new_count * dofs);
    ptr_i = (ccx_int *)realloc(result->increment_iterations,
                               new_count * sizeof(ccx_int));
    if (ptr_i == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合增量迭代历史失败");
        return error->code;
    }
    result->increment_iterations = ptr_i;
    ptr_i = (ccx_int *)realloc(result->contact_offsets,
                               (new_count + 1) * sizeof(ccx_int));
    if (ptr_i == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合接触历史偏移失败");
        return error->code;
    }
    result->contact_offsets = ptr_i;
    if (statuses_new > 0) {
        CcxContactStatus *ptr_s =
            (CcxContactStatus *)realloc(result->contact_history,
                                        statuses_new * sizeof(*ptr_s));

        if (ptr_s == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配耦合接触历史数组失败");
            return error->code;
        }
        result->contact_history = ptr_s;
        if (statuses != NULL && status_count > 0) {
            memcpy(result->contact_history + old_count * (size_t)status_count,
                   statuses, (size_t)status_count * sizeof(*statuses));
        }
    }
    result->increment_times[old_count] = time;
    result->increment_iterations[old_count] = iterations;
    result->increment_residuals[old_count] = residual;
    result->increment_flux_residuals[old_count] = flux_residual;
    memcpy(result->increment_temperatures + old_count * nodes, temperature,
           nodes * sizeof(double));
    memcpy(result->increment_displacements + old_count * dofs, displacement,
           dofs * sizeof(double));
    memcpy(result->increment_velocities + old_count * dofs, velocity,
           dofs * sizeof(double));
    result->contact_record_count = status_count;
    result->contact_offsets[old_count] = (ccx_int)(old_count *
                                                   (size_t)status_count);
    result->contact_offsets[new_count] = (ccx_int)(new_count *
                                                   (size_t)status_count);
    result->increment_count = (ccx_int)new_count;
#undef COUPLED_RESIZE_D
    return CCX_OK;
}

/*
 * 读取节点当前位移到长度 3*node_count 数组。
 * workspace：工作区；displacement：输出节点平移位移数组。
 */
static void coupled_gather_displacement(const CcxNlWorkspace *workspace,
                                        double *displacement)
{
    size_t node_count = (size_t)workspace->model->node_count;
    size_t i;

    for (i = 0; i < node_count; ++i) {
        displacement[i * 3 + 0] = workspace->u_global[i * 6 + 0];
        displacement[i * 3 + 1] = workspace->u_global[i * 6 + 1];
        displacement[i * 3 + 2] = workspace->u_global[i * 6 + 2];
    }
}

/*
 * 由自由方程速度/加速度数组展开节点平移速度。
 * workspace：工作区；v_free、a_free：自由方程速度与加速度（均可为 NULL，
 * 加速度用于按 HHT 更新速度）；beta/gamma/dt 保留；v_out：输出 3*node 数组。
 */
static void coupled_gather_velocity(const CcxNlWorkspace *workspace,
                                    const double *v_pred_free,
                                    const double *a_free, double gamma,
                                    double dt, double *v_out)
{
    size_t node_count = (size_t)workspace->model->node_count;
    size_t i;

    for (i = 0; i < node_count; ++i) {
        int a;

        for (a = 0; a < 3; ++a) {
            ccx_int gd = (ccx_int)(i * 6 + (size_t)a);
            ccx_int fi = workspace->free_index[gd];

            if (fi != CCX_INDEX_NONE) {
                v_out[i * 3 + (size_t)a] =
                    v_pred_free[fi] + gamma * dt * a_free[fi];
            } else {
                v_out[i * 3 + (size_t)a] = 0.0;
            }
        }
    }
}

/*
 * 收集当前接触工作区全部从节点状态到临时 CcxStaticResult 并返回状态数组。
 * workspace：工作区；statuses：输出状态数组（调用者释放）；count：输出
 * 状态数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存或接触状态错误返回错误码。
 */
static int coupled_collect_contact(const CcxNlWorkspace *workspace,
                                   CcxContactStatus **statuses,
                                   ccx_int *count, CcxError *error)
{
    CcxStaticResult temp;
    int status;

    ccx_static_result_init(&temp);
    status = ccx_contact_fill_result(&workspace->contact, &temp, error);
    if (status != CCX_OK) {
        ccx_static_result_free(&temp);
        return status;
    }
    *statuses = temp.contact_statuses;
    *count = temp.contact_status_count;
    temp.contact_statuses = NULL;
    ccx_static_result_free(&temp);
    return CCX_OK;
}

/*
 * 设置工作区节点温度数组并启用直接温度模式。
 * workspace：工作区；temperature：长度 node_count 的当前节点温度。
 */
static void coupled_set_workspace_temperature(CcxNlWorkspace *workspace,
                                              const double *temperature)
{
    size_t node_count = (size_t)workspace->model->node_count;

    memcpy(workspace->temperature_total, temperature,
           node_count * sizeof(double));
    workspace->has_temperature = 1;
    workspace->temperature_direct = 1;
    workspace->prescribed_step = 1;
}

/*
 * 构造 HHT-α 与 Newmark 常数。
 * alpha：HHT 参数；beta_out、gamma_out：输出 Newmark 常数。
 */
static void coupled_hht_constants(double alpha, double *beta_out,
                                  double *gamma_out)
{
    *gamma_out = 0.5 - alpha;
    *beta_out = 0.25 * (1.0 - alpha) * (1.0 - alpha);
}

/*
 * 清除接触工作区各接触对的冻结活动集标记，允许下一增量重新生成接触单元。
 * workspace：耦合求解工作区。
 */
static void coupled_clear_contact_freeze(CcxNlWorkspace *workspace)
{
    int pair_index;

    for (pair_index = 0; pair_index < workspace->contact.pair_count;
         ++pair_index) {
        CcxContactPairCache *cache = &workspace->contact.pairs[pair_index];

        free(cache->frozen_active);
        cache->frozen_active = NULL;
    }
}

/*
 * 按当前接触试验状态冻结活动集：从节点 active 记为 1，非 active 记为 0；
 * 之后接触装配与间隙导热沿用该集合直至本增量结束，对应旧程序第 8 次
 * 迭代起不再重新生成接触单元的行为。
 * workspace：耦合求解工作区；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int coupled_freeze_contact(CcxNlWorkspace *workspace,
                                  int use_committed, CcxError *error)
{
    int pair_index;

    for (pair_index = 0; pair_index < workspace->contact.pair_count;
         ++pair_index) {
        CcxContactPairCache *cache = &workspace->contact.pairs[pair_index];
        ccx_int s;

        free(cache->frozen_active);
        cache->frozen_active = NULL;
        if (cache->slave_count <= 0) {
            continue;
        }
        cache->frozen_active = (signed char *)malloc(
            (size_t)cache->slave_count * sizeof(*cache->frozen_active));
        if (cache->frozen_active == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配耦合冻结接触活动集失败");
            return error->code;
        }
        for (s = 0; s < cache->slave_count; ++s) {
            int active = use_committed ? cache->committed[s].active
                                       : cache->trial[s].active;

            cache->frozen_active[s] =
                active ? (signed char)1 : (signed char)0;
        }
    }
    return CCX_OK;
}

/*
 * 求解单步耦合瞬态温度-位移问题并保存全部增量历史结果。
 * model：模型；spec：分析请求（已通过解析校验）；result：已初始化结果；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK 并填充结果；失败返回相应错误码并释放部分结果。
 */
int ccx_analyze_coupled(const CcxModel *model, const CcxAnalysisSpec *spec,
                        CcxCoupledResult *result, CcxError *error)
{
    CcxAnalysisSpec workspace_spec;
    CcxNlWorkspace workspace;
    CcxCoupledThermalMap thermal_map;
    CcxSolverEntry *mass_entries = NULL;
    size_t mass_count = 0;
    size_t mass_capacity = 0;
    double *u_free = NULL;
    double *v_free = NULL;
    double *a_free = NULL;
    double *u_pred = NULL;
    double *v_pred = NULL;
    double *u_trial = NULL;
    double *v_trial = NULL;
    double *a_old = NULL;
    double *f_int_old = NULL;
    double *rhs_mech = NULL;
    double *delta_a = NULL;
    double *mass_a = NULL;
    CcxSolverEntry *combined = NULL;
    size_t combined_count = 0;
    double *temperature = NULL;
    double *temperature_new = NULL;
    double *temperature_old = NULL;
    double *displacement = NULL;
    double *velocity = NULL;
    CcxContactStatus *last_statuses = NULL;
    ccx_int last_status_count = 0;
    double time = 0.0;
    double dt;
    double period;
    double minimum;
    double maximum;
    double alpha;
    double beta;
    double gamma;
    double ig = 4.5;
    double il = 10.5;
    double dd = 1.5;
    double db = 0.75;
    int istab = 0;
    int direct;
    int max_iterations = 30;
    ccx_int increment = 0;
    ccx_int max_increments;
    size_t free_count;
    size_t node_count;
    size_t dofs;
    double max_free_residual = 0.0;
    int status = CCX_OK;
    size_t i;

    if (result == NULL || model == NULL || spec == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "耦合温度-位移输入为空");
        return error->code;
    }
    ccx_coupled_result_init(result);
    status = ccx_analysis_validate_coupled(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (spec->coupled_steady_state) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "耦合温度-位移 STEADY STATE 需由稳态耦合求解入口处理");
        return error->code;
    }
    node_count = (size_t)model->node_count;
    dofs = node_count * 3;
    period = spec->coupled_time_period;
    minimum = spec->coupled_min_increment;
    maximum = spec->coupled_max_increment;
    dt = spec->coupled_initial_increment;
    alpha = spec->coupled_alpha;
    direct = spec->coupled_direct;
    coupled_hht_constants(alpha, &beta, &gamma);
    if (dt > maximum) {
        dt = maximum;
    }
    if (dt < minimum) {
        dt = minimum;
    }
    if (dt > period) {
        dt = period;
    }
    max_increments = spec->step_max_increments > 0
                         ? spec->step_max_increments
                         : 100000;
    if (spec->controls_i0 > 0 && spec->controls_i0 <= 10000) {
        max_iterations = spec->controls_i0;
    }
    if (spec->controls_time_incrementation) {
        if (spec->controls_integer[5] > 0) {
            ig = (double)spec->controls_integer[5] + 0.5;
        }
        if (spec->controls_integer[4] > 0) {
            il = (double)spec->controls_integer[4] + 0.5;
        }
        if (spec->controls_real[6] > 0.0) {
            dd = spec->controls_real[6];
        }
        if (spec->controls_real[2] > 0.0) {
            db = spec->controls_real[2];
        }
    }
    workspace_spec = *spec;
    workspace_spec.nlgeom = 1;
    workspace_spec.has_static = 0;
    workspace_spec.static_time_period = period;
    memset(&workspace, 0, sizeof(workspace));
    memset(&thermal_map, 0, sizeof(thermal_map));
    status = ccx_analysis_validate_model(model, &workspace_spec, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = nl_workspace_init(&workspace, model, &workspace_spec, NULL,
                               error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    workspace.prescribed_step = 1;
    workspace.temperature_direct = 1;
    workspace.has_temperature = 1;
    for (i = 0; i < (size_t)workspace.element_count; ++i) {
        workspace.elements[i].legacy_thermal_stretch = 1;
    }
    free_count = workspace.free_count;
    status = coupled_build_thermal_map(model, spec, &thermal_map, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    status = coupled_build_mass(&workspace, &mass_entries, &mass_count,
                                &mass_capacity, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    u_free = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*u_free));
    v_free = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*v_free));
    a_free = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*a_free));
    u_pred = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*u_pred));
    v_pred = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*v_pred));
    u_trial = (double *)calloc(free_count > 0 ? free_count : 1,
                               sizeof(*u_trial));
    v_trial = (double *)calloc(free_count > 0 ? free_count : 1,
                               sizeof(*v_trial));
    a_old = (double *)calloc(free_count > 0 ? free_count : 1,
                             sizeof(*a_old));
    f_int_old = (double *)calloc(free_count > 0 ? free_count : 1,
                                 sizeof(*f_int_old));
    rhs_mech = (double *)calloc(free_count > 0 ? free_count : 1,
                                sizeof(*rhs_mech));
    delta_a = (double *)calloc(free_count > 0 ? free_count : 1,
                               sizeof(*delta_a));
    mass_a = (double *)calloc(free_count > 0 ? free_count : 1,
                              sizeof(*mass_a));
    temperature = (double *)calloc(node_count, sizeof(*temperature));
    temperature_new = (double *)calloc(node_count, sizeof(*temperature_new));
    temperature_old = (double *)calloc(node_count, sizeof(*temperature_old));
    displacement = (double *)calloc(dofs, sizeof(*displacement));
    velocity = (double *)calloc(dofs, sizeof(*velocity));
    if (u_free == NULL || v_free == NULL || a_free == NULL ||
        u_pred == NULL || v_pred == NULL || u_trial == NULL ||
        v_trial == NULL || a_old == NULL || f_int_old == NULL ||
        rhs_mech == NULL || delta_a == NULL || mass_a == NULL ||
        temperature == NULL || temperature_new == NULL ||
        temperature_old == NULL || displacement == NULL ||
        velocity == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合求解工作数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        temperature[i] = model->nodes[i].initial_temperature;
        temperature_new[i] = temperature[i];
        temperature_old[i] = temperature[i];
    }
    coupled_set_workspace_temperature(&workspace, temperature);
    status = nl_assemble_system(&workspace, u_free, 0.0, 1, NULL, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    if (free_count > 0) {
        memcpy(f_int_old, workspace.internal_free,
               free_count * sizeof(*f_int_old));
        /* 初始加速度：M a0 = -f_int 与少量切线正则化，与旧程序启动一致。 */
        {
            double initial_dt = dt / 10.0;
            double scale = beta * initial_dt * initial_dt * (1.0 + alpha);

            coupled_matvec(mass_entries, mass_count, free_count, a_free,
                           mass_a);
            for (i = 0; i < free_count; ++i) {
                rhs_mech[i] = -f_int_old[i] - mass_a[i];
            }
            free(combined);
            combined = NULL;
            combined_count = 0;
            status = coupled_combine_matrices(
                mass_entries, mass_count, 1.0, workspace.entries,
                workspace.entry_count, scale, &combined, &combined_count,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = coupled_solve_linear(free_count, combined,
                                          combined_count, rhs_mech, a_free,
                                          error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    workspace.committed_time = 0.0;
    while (time < period - 1.0e-12 * period) {
        double remaining = period - time;
        double step = dt;
        double target_time;
        double rel_force = 0.0;
        double rel_flux = 0.0;
        int iteration;
        int converged = 0;
        int cutback = 0;
        double max_delta_t = 0.0;
        double cam_disp = 0.0;
        double cam_temp = 0.0;
        double uam_disp = 0.0;
        double uam_temp = 0.0;
        double qam_force = 0.0;
        double qam_flux = 0.0;
        ccx_int previous_active_count = -1;
        int iit = 0;

        if (increment >= max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合温度-位移达到 *STEP,INC 最大增量数");
            status = error->code;
            goto cleanup;
        }
        if (step >= remaining - 1.0e-12 * period) {
            step = remaining;
        } else if (step < minimum) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合温度-位移时间增量小于最小增量");
            status = error->code;
            goto cleanup;
        }
        target_time = time + step;
        if (target_time > period) {
            target_time = period;
        }
        if (step == remaining) {
            target_time = period;
        }
        coupled_clear_contact_freeze(&workspace);
        status = coupled_freeze_contact(&workspace, 1, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < free_count; ++i) {
            u_pred[i] = u_free[i] + step * v_free[i] +
                        step * step * (0.5 - beta) * a_free[i];
            v_pred[i] = v_free[i] + step * (1.0 - gamma) * a_free[i];
            a_old[i] = a_free[i];
            uam_disp = fmax(uam_disp, fabs(u_pred[i] - u_free[i]));
        }
        for (i = 0; i < node_count; ++i) {
            temperature_old[i] = temperature[i];
        }
        for (i = 0; i < free_count; ++i) {
            u_trial[i] = u_pred[i];
            v_trial[i] = v_pred[i];
            a_old[i] = 0.0;
        }
        /* 迭代初值：未知量为增量加速度 a_new（初值 0）。 */
        if (free_count > 0) {
            memset(a_free, 0, free_count * sizeof(*a_free));
        }
        iteration = 0;
        for (;;) {
            double residual_norm = 0.0;
            double k_scale = (1.0 + alpha) * beta * step * step;
            ccx_int active_count = 0;
            double mean_force = 0.0;
            double mean_flux = 0.0;
            double flux_res = 0.0;
            double c1_force = 0.005;
            double c2_disp = 0.01;
            double c1_flux = 0.005;
            double c2_temp = 0.01;
            int force_ok;
            int flux_ok;
            int disp_ok;
            int temp_ok;
            int active_stable;

            for (i = 0; i < free_count; ++i) {
                u_trial[i] = u_pred[i] + beta * step * step * a_free[i];
                v_trial[i] = v_pred[i] + gamma * step * a_free[i];
            }
            coupled_set_workspace_temperature(&workspace, temperature);
            status = nl_assemble_system(&workspace, u_trial, target_time, 1,
                                        NULL, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            {
                int pair_index;

                for (pair_index = 0;
                     pair_index < workspace.contact.pair_count;
                     ++pair_index) {
                    const CcxContactPairCache *cache =
                        &workspace.contact.pairs[pair_index];
                    ccx_int s;

                    for (s = 0; s < cache->slave_count; ++s) {
                        if (cache->trial[s].active) {
                            ++active_count;
                        }
                    }
                }
            }
            /* 旧程序第 8 次迭代开始不再重新生成接触单元。 */
            if (iteration + 1 == 8) {
                status = coupled_freeze_contact(&workspace, 0, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            if (free_count > 0) {
                coupled_matvec(mass_entries, mass_count, free_count, a_free,
                               mass_a);
                for (i = 0; i < free_count; ++i) {
                    double fext = workspace.external_free[i];
                    double value = (1.0 + alpha) * (fext -
                                   workspace.internal_free[i]) -
                                   alpha * (0.0 - f_int_old[i]) -
                                   mass_a[i];

                    rhs_mech[i] = value;
                    if (fabs(value) > residual_norm) {
                        residual_norm = fabs(value);
                    }
                    mean_force += fabs(workspace.internal_free[i]);
                }
                mean_force /= (double)free_count;
            }
            status = coupled_solve_thermal(
                model, spec, &workspace, step, &thermal_map,
                temperature_old, temperature, temperature_new, &flux_res,
                &mean_flux, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            if (qam_force <= 0.0) {
                qam_force = fmax(mean_force, 1.0e-2);
            } else if (iteration > 0) {
                qam_force = 0.5 * (qam_force +
                                   fmax(mean_force, 1.0e-2));
            }
            if (qam_flux <= 0.0) {
                qam_flux = fmax(mean_flux, 1.0e-2);
            } else if (iteration > 0) {
                qam_flux = 0.5 * (qam_flux +
                                  fmax(mean_flux, 1.0e-2));
            }
            if (mean_force <= 1.0e-5 * qam_force) {
                c1_force = 1.0e-5;
                c2_disp = 1.0e-3;
            } else if (iteration + 1 > 9) {
                c1_force = 0.02;
            }
            if (mean_flux <= 1.0e-5 * qam_flux) {
                c1_flux = 1.0e-5;
                c2_temp = 1.0e-3;
            } else if (iteration + 1 > 9) {
                c1_flux = 0.02;
            }
            force_ok = (residual_norm <= c1_force * qam_force);
            flux_ok = (flux_res <= c1_flux * qam_flux);
            disp_ok = (cam_disp <= c2_disp * uam_disp) ||
                      (cam_disp < 1.0e-8);
            temp_ok = (cam_temp <= c2_temp * uam_temp) ||
                      (cam_temp < 1.0e-8);
            active_stable = (previous_active_count == active_count);
            rel_force = (qam_force > 0.0)
                            ? residual_norm / qam_force
                            : 0.0;
            rel_flux = (qam_flux > 0.0) ? flux_res / qam_flux : 0.0;
            if (iteration > 0 && force_ok && flux_ok && disp_ok &&
                temp_ok && active_stable) {
                converged = 1;
                iit = iteration;
                break;
            }
            if (iteration >= max_iterations) {
                break;
            }
            if (free_count > 0) {
                free(combined);
                combined = NULL;
                combined_count = 0;
                status = coupled_combine_matrices(
                    mass_entries, mass_count, 1.0, workspace.entries,
                    workspace.entry_count, k_scale, &combined,
                    &combined_count, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = coupled_solve_linear(free_count, combined,
                                              combined_count, rhs_mech,
                                              delta_a, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                cam_disp = 0.0;
                for (i = 0; i < free_count; ++i) {
                    a_free[i] += delta_a[i];
                    cam_disp = fmax(cam_disp,
                                    fabs(beta * step * step * delta_a[i]));
                }
            } else {
                cam_disp = 0.0;
            }
            if (cam_disp > uam_disp) {
                uam_disp = cam_disp;
            }
            cam_temp = 0.0;
            for (i = 0; i < node_count; ++i) {
                double delta_t = fabs(temperature_new[i] - temperature[i]);

                if (delta_t > cam_temp) {
                    cam_temp = delta_t;
                }
                temperature[i] = temperature_new[i];
            }
            if (cam_temp > uam_temp) {
                uam_temp = cam_temp;
            }
            for (i = 0; i < node_count; ++i) {
                double total_change = fabs(temperature[i] -
                                           temperature_old[i]);

                if (total_change > max_delta_t) {
                    max_delta_t = total_change;
                }
            }
            previous_active_count = active_count;
            ++iteration;
            if (iteration >= 1 && iteration <= 7) {
                coupled_clear_contact_freeze(&workspace);
            }
        }
        if (!converged) {
            if (!direct && step > minimum * (1.0 + 1.0e-9)) {
                step *= 0.5;
                if (step < minimum) {
                    step = minimum;
                }
                dt = step;
                ccx_error_init(error);
                cutback = 1;
            } else {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "耦合温度-位移增量求解未收敛（时间 %.6e）",
                              target_time);
                status = error->code;
                goto cleanup;
            }
        }
        if (cutback) {
            continue;
        }
        if (!direct && spec->coupled_deltmx > 0.0 &&
            max_delta_t > spec->coupled_deltmx &&
            step > minimum * (1.0 + 1.0e-9)) {
            step = fmax(minimum, step * spec->coupled_deltmx / max_delta_t);
            dt = step;
            ccx_error_init(error);
            continue;
        }
        /* 最终状态再装配一次以刷新接触试验状态与内力，并提交接触状态。 */
        coupled_set_workspace_temperature(&workspace, temperature);
        for (i = 0; i < free_count; ++i) {
            u_trial[i] = u_pred[i] + beta * step * step * a_free[i];
            v_trial[i] = v_pred[i] + gamma * step * a_free[i];
        }
        status = nl_assemble_system(&workspace, u_trial, target_time, 0,
                                    NULL, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        ccx_contact_commit(&workspace.contact);
        free(last_statuses);
        last_statuses = NULL;
        last_status_count = 0;
        status = coupled_collect_contact(&workspace, &last_statuses,
                                         &last_status_count, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        for (i = 0; i < free_count; ++i) {
            u_free[i] = u_trial[i];
            v_free[i] = v_trial[i];
            f_int_old[i] = workspace.internal_free[i];
        }
        workspace.committed_time = target_time;
        coupled_gather_displacement(&workspace, displacement);
        coupled_gather_velocity(&workspace, v_pred, a_free, gamma, step,
                                velocity);
        for (i = 0; i < node_count; ++i) {
            temperature_new[i] = temperature[i];
        }
        status = coupled_result_append(
            result, model->node_count, last_status_count, last_statuses,
            target_time, iit, rel_force, rel_flux, temperature,
            displacement, velocity, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        time = target_time;
        ++increment;
        max_free_residual = rel_force;
        if (!direct) {
            if (1.0 > il) {
                dt = dt * db;
            } else if (1.0 <= ig) {
                if (istab != 0) {
                    dt = dt * dd;
                } else {
                    istab = 1;
                }
            } else {
                istab = 0;
            }
            if (dt > maximum) {
                dt = maximum;
            }
            if (dt < minimum) {
                dt = minimum;
            }
        }
        ccx_error_init(error);
    }
    result->node_count = model->node_count;
    result->element_count = model->element_count;
    result->free_dof_count = (ccx_int)free_count;
    result->max_free_residual = max_free_residual;
    if (result->increment_count > 0) {
        size_t last = (size_t)result->increment_count - 1;

        result->temperatures = (double *)malloc(node_count * sizeof(double));
        result->displacements = (double *)malloc(dofs * sizeof(double));
        result->velocities = (double *)malloc(dofs * sizeof(double));
        if (result->temperatures == NULL || result->displacements == NULL ||
            result->velocities == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配耦合最终结果数组失败");
            status = error->code;
            goto cleanup;
        }
        memcpy(result->temperatures,
               result->increment_temperatures + last * node_count,
               node_count * sizeof(double));
        memcpy(result->displacements,
               result->increment_displacements + last * dofs,
               dofs * sizeof(double));
        memcpy(result->velocities,
               result->increment_velocities + last * dofs,
               dofs * sizeof(double));
        result->contact_record_count = last_status_count;
        if (last_status_count > 0) {
            result->contact_statuses =
                (CcxContactStatus *)malloc((size_t)last_status_count *
                                           sizeof(*result->contact_statuses));
            if (result->contact_statuses == NULL) {
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配耦合最终接触状态失败");
                status = error->code;
                goto cleanup;
            }
            memcpy(result->contact_statuses, last_statuses,
                   (size_t)last_status_count *
                       sizeof(*result->contact_statuses));
        }
    }
    status = CCX_OK;

cleanup:
    free(last_statuses);
    free(combined);
    free(mass_entries);
    free(u_free);
    free(v_free);
    free(a_free);
    free(u_pred);
    free(v_pred);
    free(u_trial);
    free(v_trial);
    free(a_old);
    free(f_int_old);
    free(rhs_mech);
    free(delta_a);
    free(mass_a);
    free(temperature);
    free(temperature_new);
    free(temperature_old);
    free(displacement);
    free(velocity);
    coupled_free_thermal_map(&thermal_map);
    nl_workspace_free(&workspace);
    if (status != CCX_OK) {
        ccx_coupled_result_free(result);
    }
    return status;
}
