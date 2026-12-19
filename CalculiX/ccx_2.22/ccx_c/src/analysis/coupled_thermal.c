/*
 * 耦合温度-位移热方程：线性条目工具、热自由度映射、参考几何导热/
 * 热容装配、接触间隙导热与固定温度消元求解。
 */

#include "coupled_internal.h"
#include "nlgeom_internal.h"
#include "contact.h"
#include "../contact/contact_internal.h"
#include "element.h"

/*
 * 向稀疏矩阵条目数组追加一项并跳过零值。
 * entries/count/capacity：条目数组与容量；row、col：自由方程索引；
 * value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int coupled_add_entry(CcxSolverEntry **entries, size_t *count,
                             size_t *capacity, ccx_int row, ccx_int col,
                             double value, CcxError *error)
{
    if (value == 0.0) {
        return CCX_OK;
    }
    return ccx_heat_append_entry(entries, count, capacity, row, col, value,
                                 error);
}

/*
 * 对自由方程稀疏向量执行矩阵乘加 y = A*x。
 * entries/count：稀疏条目；size：方程数；x、y：输入与输出向量。
 */
void coupled_matvec(const CcxSolverEntry *entries, size_t count,
                           size_t size, const double *x, double *y)
{
    size_t i;

    for (i = 0; i < size; ++i) {
        y[i] = 0.0;
    }
    for (i = 0; i < count; ++i) {
        if (entries[i].row >= 0 && (size_t)entries[i].row < size &&
            entries[i].col >= 0 && (size_t)entries[i].col < size) {
            y[entries[i].row] += entries[i].value * x[entries[i].col];
        }
    }
}

/*
 * 比较两个稀疏条目按行列排序。
 * left、right：条目指针。返回值：标准 qsort 比较结果。
 */
static int coupled_entry_compare(const void *left, const void *right)
{
    const CcxSolverEntry *a = (const CcxSolverEntry *)left;
    const CcxSolverEntry *b = (const CcxSolverEntry *)right;

    if (a->row != b->row) {
        return (a->row < b->row) ? -1 : 1;
    }
    if (a->col != b->col) {
        return (a->col < b->col) ? -1 : 1;
    }
    return 0;
}

/*
 * 合并重复行列条目并删除零值，供 SPOOLES 求解。
 * entries/count/capacity：输入条目数组；merged/merged_count：输出数组；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int coupled_merge_entries(CcxSolverEntry *entries, size_t count,
                                 CcxSolverEntry **merged,
                                 size_t *merged_count, CcxError *error)
{
    size_t i;
    size_t write = 0;

    *merged = NULL;
    *merged_count = 0;
    if (count == 0) {
        return CCX_OK;
    }
    qsort(entries, count, sizeof(*entries), coupled_entry_compare);
    *merged = (CcxSolverEntry *)malloc(count * sizeof(**merged));
    if (*merged == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配耦合线性矩阵条目失败");
        return error->code;
    }
    for (i = 0; i < count; ++i) {
        if (write > 0 && (*merged)[write - 1].row == entries[i].row &&
            (*merged)[write - 1].col == entries[i].col) {
            (*merged)[write - 1].value += entries[i].value;
        } else {
            (*merged)[write++] = entries[i];
        }
    }
    {
        size_t kept = 0;

        for (i = 0; i < write; ++i) {
            if ((*merged)[i].value != 0.0) {
                (*merged)[kept++] = (*merged)[i];
            }
        }
        *merged_count = kept;
    }
    return CCX_OK;
}

/*
 * 求解自由方程线性方程组 A*x=rhs。
 * size：方程数；entries/count：稀疏条目；rhs：右端向量；solution：输出解；
 * error：错误对象。返回值：成功返回 CCX_OK，奇异或内存错误返回错误码。
 */
int coupled_solve_linear(size_t size, CcxSolverEntry *entries,
                                size_t count, const double *rhs,
                                double *solution, CcxError *error)
{
    CcxSolverInfo info;
    size_t i;

    if (size == 0) {
        return CCX_OK;
    }
    if (size <= 800) {
        return nl_dense_solve(size, entries, count, rhs, solution, error);
    }
    {
        CcxSolverEntry *merged = NULL;
        size_t merged_count = 0;
        int status = coupled_merge_entries(entries, count, &merged,
                                           &merged_count, error);

        if (status != CCX_OK) {
            return status;
        }
        memset(&info, 0, sizeof(info));
        status = ccx_solver_spooles_solve((ccx_int)size, merged, merged_count,
                                          rhs, solution, &info, error);
        free(merged);
        if (status == CCX_OK) {
            for (i = 0; i < size; ++i) {
                if (!isfinite(solution[i])) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "耦合线性方程组解包含非有限数");
                    return error->code;
                }
            }
        }
        return status;
    }
}

/*
 * 建立耦合步热自由度映射，固定节点来自温度边界与内部约束节点。
 * model：模型；spec：分析请求；map：输出映射；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
int coupled_build_thermal_map(const CcxModel *model,
                                     const CcxAnalysisSpec *spec,
                                     CcxCoupledThermalMap *map,
                                     CcxError *error)
{
    size_t node_count = (size_t)model->node_count;
    size_t i;

    memset(map, 0, sizeof(*map));
    map->fixed = (unsigned char *)calloc(node_count > 0 ? node_count : 1,
                                         sizeof(*map->fixed));
    map->fixed_value = (double *)calloc(node_count > 0 ? node_count : 1,
                                        sizeof(*map->fixed_value));
    map->free_index = (ccx_int *)malloc((node_count > 0 ? node_count : 1) *
                                        sizeof(*map->free_index));
    if (map->fixed == NULL || map->fixed_value == NULL ||
        map->free_index == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合热自由度映射失败");
        free(map->fixed);
        free(map->fixed_value);
        free(map->free_index);
        memset(map, 0, sizeof(*map));
        return error->code;
    }
    for (i = 0; i < node_count; ++i) {
        map->free_index[i] = CCX_INDEX_NONE;
    }
    for (i = 0; i < (size_t)spec->thermal_boundary_count; ++i) {
        const CcxThermalBoundary *boundary = &spec->thermal_boundaries[i];

        map->fixed[boundary->node_index] = 1;
        map->fixed_value[boundary->node_index] = boundary->value;
    }
    for (i = 0; i < node_count; ++i) {
        if (model->nodes[i].internal) {
            map->fixed[i] = 1;
            map->fixed_value[i] = model->nodes[i].initial_temperature;
        }
    }
    for (i = 0; i < node_count; ++i) {
        if (!map->fixed[i]) {
            map->free_index[i] = map->free_count++;
        }
    }
    return CCX_OK;
}

/*
 * 释放热自由度映射。
 * map：待释放映射。
 */
void coupled_free_thermal_map(CcxCoupledThermalMap *map)
{
    free(map->fixed);
    free(map->fixed_value);
    free(map->free_index);
    memset(map, 0, sizeof(*map));
}

/*
 * 向热自由方程系统加入单节点对刚度/热容项，并处理固定温度消元。
 * row、col：节点索引；value：刚度或热容项；capacity_divisor：对热容项
 * 除以 dt 的因子（导热项传 1）；is_capacity：1 表示热容项；
 * map：热自由度映射；rhs：输出右端向量（长度 free_count）；
 * T_old：上一增量节点温度；entries/count/capacity：自由方程条目数组；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回错误码。
 */
static int coupled_thermal_pair(const CcxCoupledThermalMap *map,
                                 ccx_int row, ccx_int col, double value,
                                 double capacity_divisor, int is_capacity,
                                 double *rhs, const double *T_old,
                                 CcxSolverEntry **entries, size_t *count,
                                 size_t *capacity, CcxError *error)
{
    int status;

    if (value == 0.0 || map->fixed[row]) {
        return CCX_OK;
    }
    if (map->fixed[col]) {
        if (!is_capacity) {
            rhs[map->free_index[row]] -= value * map->fixed_value[col];
        }
        return CCX_OK;
    }
    if (is_capacity) {
        double scaled = value / capacity_divisor;

        rhs[map->free_index[row]] += scaled * T_old[col];
        status = coupled_add_entry(entries, count, capacity,
                                   map->free_index[row],
                                   map->free_index[col], scaled, error);
        return status;
    }
    status = coupled_add_entry(entries, count, capacity,
                               map->free_index[row], map->free_index[col],
                               value, error);
    return status;
}

/*
 * 向热自由方程系统加入单个接触从节点的间隙导热刚度贡献。
 * model：模型；workspace：已按当前位移装配接触的工作区；cache：接触对缓存；
 * slave_index：从节点序号；map：热自由度映射；rhs/entries/count/capacity：
 * 热自由方程系统；error：错误对象。
 * 返回值：成功返回 CCX_OK，投影/表格/内存错误返回相应错误码。
 */
static int coupled_thermal_contact_node(const CcxModel *model,
                                        CcxNlWorkspace *workspace,
                                        CcxContactPairCache *cache,
                                        ccx_int slave_index,
                                        const CcxCoupledThermalMap *map,
                                        double *rhs,
                                        CcxSolverEntry **entries,
                                        size_t *count, size_t *capacity,
                                        CcxError *error)
{
    const CcxContactNodeState *state = &cache->trial[slave_index];
    ccx_int slave_node;
    double point[3];
    CcxContactProjection projection;
    double area;
    double pressure;
    double conductance;
    double coefficient;
    ccx_int nodes[COUPLED_CONTACT_LOCAL_MAX];
    double weights[COUPLED_CONTACT_LOCAL_MAX];
    int local_count = 0;
    int j;
    int status;

    if (!state->active) {
        return CCX_OK;
    }
    if (cache->interaction == NULL ||
        !cache->interaction->gap_conductance_defined) {
        return CCX_OK;
    }
    slave_node = cache->slave_nodes[slave_index];
    if (slave_node < 0 || slave_node >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "耦合间隙导热从节点索引无效");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        point[j] = model->nodes[slave_node].xyz[j] +
                   workspace->u_global[(size_t)slave_node * 6 + (size_t)j];
    }
    status = ccx_contact_project_point(cache->master_surface, model,
                                       workspace->u_global, point, &projection,
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    area = cache->slave_areas[slave_index];
    if (!(area > 0.0)) {
        status = contact_master_fallback_area(model, &projection,
                                              workspace->u_global, &area,
                                              error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (state->pressure != 0.0) {
        pressure = state->pressure;
    } else {
        double tangent;
        double energy;

        contact_normal_law_values(
            cache->pressure_law, cache->normal_stiffness,
            cache->exponential_beta, cache->exponential_p0,
            cache->linear_epsilon, cache->tabular_points,
            cache->tabular_count, state->gap, &pressure, &tangent, &energy);
    }
    conductance = ccx_model_eval_gap_conductance(cache->interaction, pressure,
                                                 0.0, error);
    if (!(conductance > 0.0) || !isfinite(conductance)) {
        if (error->code == CCX_OK) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "耦合间隙导热系数必须为正的有限数");
        }
        return error->code;
    }
    coefficient = conductance * area;
    nodes[local_count] = slave_node;
    weights[local_count] = 1.0;
    ++local_count;
    for (j = 0; j < projection.master_node_count; ++j) {
        nodes[local_count] = projection.master_nodes[j];
        weights[local_count] = -projection.weights[j];
        ++local_count;
    }
    for (j = 0; j < local_count; ++j) {
        int k;

        for (k = 0; k < local_count; ++k) {
            double value = coefficient * weights[j] * weights[k];

            status = coupled_thermal_pair(
                map, nodes[j], nodes[k], value, 1.0, 0, rhs, NULL,
                entries, count, capacity, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 装配给定增量步长与当前变形几何下的热方程矩阵与右端向量。
 * model：模型；spec：分析请求；workspace：机械装配工作区（其接触试验状态
 * 与从节点面积对应当前位移）；dt：时间增量；map：热自由度映射；
 * T_old：上一增量节点温度；T_new：输出新节点温度；flux_residual：若不为
 * NULL 输出当前试探温度代入后的最大热残差；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何/接触/求解或内存错误返回相应错误码。
 */
int coupled_solve_thermal(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxNlWorkspace *workspace, double dt,
                                 const CcxCoupledThermalMap *map,
                                 const double *T_old,
                                 const double *T_trial, double *T_new,
                                 double *flux_residual,
                                 double *mean_flux, CcxError *error)
{
    size_t node_count = (size_t)model->node_count;
    size_t element_count = (size_t)model->element_count;
    CcxSolverEntry *entries = NULL;
    size_t entry_count = 0;
    (void)spec;
    size_t entry_capacity = 0;
    double *rhs = NULL;
    double *solution = NULL;
    double max_residual = 0.0;
    size_t i;
    int status = CCX_OK;

    rhs = (double *)calloc(map->free_count > 0 ? (size_t)map->free_count : 1,
                           sizeof(*rhs));
    solution = (double *)calloc(map->free_count > 0 ? (size_t)map->free_count
                                                    : 1,
                                sizeof(*solution));
    if (rhs == NULL || solution == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配耦合热方程向量失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxSection *section = &model->sections[element->section_index];
        const CcxMaterial *material =
            &model->materials[section->material_index];
        const CcxQuadratureRule *rule =
            ccx_solid_quadrature(element->type);
        double conductivity = material->conductivity;
        double heat_capacity = material->density * material->specific_heat;
        CcxSolidGeometry geometry;
        int point;
        int node_a;
        int node_b;
        int node_count_element = ccx_heat_element_node_count(element);

        status = build_solid_geometry(model, element, section, &geometry,
                                      error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (rule == NULL || rule->point_count <= 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "耦合热传导单元缺少积分规则：%" PRId64,
                          element->id);
            status = error->code;
            goto cleanup;
        }
        for (point = 0; point < rule->point_count; ++point) {
            CcxSolidShape shape;
            double weight;

            status = ccx_solid_shape_evaluate(&geometry, &rule->points[point],
                                              &shape, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = ccx_heat_integration_weight(
                &geometry, &shape, rule->points[point].weight, &weight,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
            for (node_a = 0; node_a < node_count_element; ++node_a) {
                ccx_int ga = element->node_index[node_a];

                for (node_b = 0; node_b < node_count_element; ++node_b) {
                    ccx_int gb = element->node_index[node_b];
                    double dot = 0.0;
                    double k_value;
                    double c_value;
                    int d;

                    for (d = 0; d < 3; ++d) {
                        dot += shape.derivative_global[node_a][d] *
                               shape.derivative_global[node_b][d];
                    }
                    k_value = conductivity * weight * dot;
                    c_value = heat_capacity * weight * shape.shape[node_a] *
                              shape.shape[node_b];
                    status = coupled_thermal_pair(
                        map, ga, gb, k_value, 1.0, 0, rhs, T_old,
                        &entries, &entry_count, &entry_capacity, error);
                    if (status != CCX_OK) {
                        goto cleanup;
                    }
                    status = coupled_thermal_pair(
                        map, ga, gb, c_value, dt, 1, rhs, T_old,
                        &entries, &entry_count, &entry_capacity, error);
                    if (status != CCX_OK) {
                        goto cleanup;
                    }
                }
            }
        }
    }
    for (i = 0; i < (size_t)workspace->contact.pair_count; ++i) {
        CcxContactPairCache *cache = &workspace->contact.pairs[i];
        ccx_int slave_index;

        if (cache->disabled || cache->tied || cache->surface_to_surface) {
            continue;
        }
        for (slave_index = 0; slave_index < cache->slave_count;
             ++slave_index) {
            status = coupled_thermal_contact_node(
                model, workspace, cache, slave_index, map, rhs, &entries,
                &entry_count, &entry_capacity, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (map->free_count > 0) {
        double *residual = (double *)calloc((size_t)map->free_count,
                                            sizeof(*residual));
        double *trial_free = (double *)calloc((size_t)map->free_count,
                                              sizeof(*trial_free));
        double flux_sum = 0.0;

        if (residual == NULL || trial_free == NULL) {
            free(residual);
            free(trial_free);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配耦合热残差数组失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < node_count; ++i) {
            if (map->free_index[i] != CCX_INDEX_NONE) {
                trial_free[map->free_index[i]] = T_trial[i];
            }
        }
        coupled_matvec(entries, entry_count, (size_t)map->free_count,
                       trial_free, residual);
        for (i = 0; i < (size_t)map->free_count; ++i) {
            double value = fabs(residual[i] - rhs[i]);

            if (value > max_residual) {
                max_residual = value;
            }
            flux_sum += fabs(residual[i]);
        }
        if (mean_flux != NULL) {
            *mean_flux = flux_sum / (double)map->free_count;
        }
        free(trial_free);
        free(residual);
    }
    if (flux_residual != NULL) {
        *flux_residual = max_residual;
    }
    status = coupled_solve_linear((size_t)map->free_count, entries,
                                  entry_count, rhs, solution, error);
    if (status != CCX_OK) {
        if (error->code == CCX_ERR_SOLVER) {
            char original[512];

            snprintf(original, sizeof(original), "%.380s", error->message);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "耦合温度方程组奇异或无解：%s", original);
        }
        goto cleanup;
    }
    for (i = 0; i < node_count; ++i) {
        if (map->fixed[i]) {
            T_new[i] = map->fixed_value[i];
        } else {
            T_new[i] = solution[map->free_index[i]];
            if (!isfinite(T_new[i])) {
                ccx_error_set(error, CCX_ERR_SOLVER, 0,
                              "耦合温度解包含非有限数");
                status = error->code;
                goto cleanup;
            }
        }
    }
    status = CCX_OK;

cleanup:
    free(solution);
    free(rhs);
    free(entries);
    return status;
}
