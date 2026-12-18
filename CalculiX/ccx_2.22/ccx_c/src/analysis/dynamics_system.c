/*
 * 结构动力学：dynamics_system 源文件。
 */

#include "dynamics_internal.h"

/*
 * 向稀疏条目数组追加一个条目，必要时扩展数组容量。
 * entries：条目数组地址；count：当前条目数地址；capacity：容量地址；
 * row、col：自由方程行列索引；value：条目值；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
static int dyn_append_entry(CcxSolverEntry **entries, size_t *count,
                            size_t *capacity, ccx_int row, ccx_int col,
                            double value, CcxError *error)
{
    CcxSolverEntry *new_entries;
    size_t new_capacity;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (*count == *capacity) {
        new_capacity = (*capacity == 0) ? 128 : *capacity * 2;
        new_entries = (CcxSolverEntry *)realloc(
            *entries, new_capacity * sizeof(*new_entries));
        if (new_entries == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学稀疏矩阵条目失败");
            return error->code;
        }
        *entries = new_entries;
        *capacity = new_capacity;
    }
    (*entries)[*count].row = row;
    (*entries)[*count].col = col;
    (*entries)[*count].value = value;
    ++*count;
    return CCX_OK;
}

/*
 * 把来源稀疏矩阵按比例追加到目标条目数组。
 * output、count、capacity：目标数组状态；source、source_count：来源矩阵；
 * factor：比例系数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_append_scaled_entries(CcxSolverEntry **output, size_t *count,
                                     size_t *capacity,
                                     const CcxSolverEntry *source,
                                     size_t source_count, double factor,
                                     CcxError *error)
{
    size_t i;
    int status;

    if (factor == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < source_count; ++i) {
        status = dyn_append_entry(output, count, capacity, source[i].row,
                                  source[i].col, factor * source[i].value,
                                  error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 由最多三个稀疏矩阵线性组合生成新的条目数组。
 * a、b、c：来源矩阵，允许为 NULL；factor_a、factor_b、factor_c：比例系数；
 * output：输出数组地址；count：输出条目数地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
int dyn_combine_entries(const CcxSolverEntry *a, size_t a_count,
                               double factor_a,
                               const CcxSolverEntry *b, size_t b_count,
                               double factor_b,
                               const CcxSolverEntry *c, size_t c_count,
                               double factor_c,
                               CcxSolverEntry **output, size_t *count,
                               CcxError *error)
{
    size_t capacity = 0;
    int status;

    *output = NULL;
    *count = 0;
    status = dyn_append_scaled_entries(output, count, &capacity, a, a_count,
                                       factor_a, error);
    if (status == CCX_OK) {
        status = dyn_append_scaled_entries(output, count, &capacity, b,
                                           b_count, factor_b, error);
    }
    if (status == CCX_OK) {
        status = dyn_append_scaled_entries(output, count, &capacity, c,
                                           c_count, factor_c, error);
    }
    if (status != CCX_OK) {
        free(*output);
        *output = NULL;
        *count = 0;
    }
    return status;
}

/*
 * 计算稀疏矩阵与向量的乘积 y = A*x，重复条目按各自贡献累加。
 * entries：条目数组；count：条目数量；size：向量长度；x：输入向量；
 * y：输出向量，调用方提供长度为 size 的存储。
 */
void dyn_matvec(const CcxSolverEntry *entries, size_t count, ccx_int size,
                       const double *x, double *y)
{
    size_t i;

    memset(y, 0, (size_t)size * sizeof(*y));
    for (i = 0; i < count; ++i) {
        y[entries[i].row] += entries[i].value * x[entries[i].col];
    }
}

/*
 * 计算单元局部自由度对应的整体 6 自由度节点索引。
 * element：单元；global_dof：输出局部自由度映射。
 */
void dyn_element_global_dofs(const CcxElement *element,
                                    ccx_int *global_dof)
{
    const CcxElementTypeInfo *info;
    int i;
    int j;

    info = ccx_element_type_info(element->type);
    for (i = 0; i < element->node_count; ++i) {
        for (j = 0; j < info->dof_per_node; ++j) {
            global_dof[i * info->dof_per_node + j] =
                element->node_index[i] * 6 + j;
        }
    }
}

/*
 * 取单元节点整体坐标数组。
 * model：模型；element：单元；coordinates：输出坐标数组。
 */
static void dyn_element_coordinates(const CcxModel *model,
                                    const CcxElement *element,
                                    double coordinates[CCX_MAX_ELEMENT_NODES][3])
{
    int i;

    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
}

/*
 * 由模型节点和截面构造实体单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_solid_geometry(const CcxModel *model,
                                    const CcxElement *element,
                                    const CcxSection *section,
                                    CcxSolidGeometry *geometry,
                                    CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double temperatures[CCX_MAX_ELEMENT_NODES];
    double nodal_thickness[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    dyn_element_coordinates(model, element, coordinates);
    for (i = 0; i < element->node_count; ++i) {
        temperatures[i] =
            model->nodes[element->node_index[i]].initial_temperature;
    }
    status = ccx_solid_geometry_init(element->type,
                                     (const double (*)[3])coordinates,
                                     element->node_count, section->area,
                                     geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    if (section->nodal_thickness) {
        status = ccx_model_element_nodal_thickness(
            model, element, nodal_thickness, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_solid_geometry_set_nodal_thickness(
            geometry, nodal_thickness, element->node_count, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    status = ccx_solid_geometry_set_temperature(geometry, temperatures,
                                                element->node_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (section->orientation_index != CCX_INDEX_NONE) {
        double axes[9];
        double axis_origin[3];
        double axis_direction[3];
        int system = 1;

        status = ccx_model_orientation_definition_for_element(
            model, section->orientation_index, element->id, &system, axes,
            axis_origin, axis_direction, error);
        if (status != CCX_OK) {
            return status;
        }
        if (system == 2) {
            return ccx_solid_geometry_set_cylindrical_orientation(
                geometry, axis_origin, axis_direction, error);
        }
        return ccx_solid_geometry_set_orientation(geometry, axes, error);
    }
    return CCX_OK;
}

/*
 * 按单元平均初始温度解析非实体单元材料常值字段。
 * model：模型；element：单元；material：原始材料；resolved：输出只读浅拷贝；
 * error：错误对象。返回值：成功返回 CCX_OK，插值失败返回相应错误码。
 * 温度平均权重与静力热载荷一致：B32 按 (1,4,1)/6 加权，其余节点算术平均。
 */
static int dyn_resolve_material(const CcxModel *model,
                                const CcxElement *element,
                                const CcxMaterial *material,
                                CcxMaterial *resolved, CcxError *error)
{
    double temperature = 0.0;
    double weight;
    int i;

    for (i = 0; i < element->node_count; ++i) {
        if ((element->type == CCX_ELEMENT_B32 ||
             element->type == CCX_ELEMENT_B32R) &&
            element->node_count == 3) {
            weight = (i == 1) ? (4.0 / 6.0) : (1.0 / 6.0);
        } else {
            weight = 1.0 / (double)element->node_count;
        }
        temperature +=
            weight *
            model->nodes[element->node_index[i]].initial_temperature;
    }
    return ccx_material_resolve_temperature(material, temperature, resolved,
                                            error);
}

/*
 * 由模型节点和梁截面构造梁单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int dyn_build_beam_geometry(const CcxModel *model,
                                   const CcxElement *element,
                                   const CcxSection *section,
                                   CcxBeamGeometry *geometry,
                                   CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];

    dyn_element_coordinates(model, element, coordinates);
    return ccx_beam_geometry(element->type, (const double (*)[3])coordinates,
                             element->node_count, section->beam_axis, geometry,
                             error);
}

/*
 * 由模型节点和壳截面构造壳单元几何对象。
 * model：模型；element：单元；section：截面；geometry：输出几何对象；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_shell_geometry(const CcxModel *model,
                                    const CcxElement *element,
                                    const CcxSection *section,
                                    CcxShellGeometry *geometry,
                                    CcxError *error)
{
    return ccx_shell_geometry_build(model, element, section, NULL, geometry,
                                    error);
}

/*
 * 计算一个单元的局部刚度、一致质量和阻尼矩阵；不需要的矩阵可传 NULL。
 * model：模型；element：单元；stiffness、mass、damping：输出矩阵；
 * implicit_solid_mass：非零时减缩实体质量按旧程序隐式动力完全积分口径
 * 计算（C3D20R 27 点、C3D4 4 点），为零时沿用普通质量规则；
 * full_solid_stiffness：非空时输出实体单元初始加速度完全积分刚度矩阵；
 * error：错误对象。矩阵按局部自由度行主序存储，函数先清零再累加。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int dyn_element_local_matrices(const CcxModel *model,
                                      const CcxElement *element,
                                      double *stiffness, double *mass,
                                      double *damping,
                                      int implicit_solid_mass,
                                      double *full_solid_stiffness,
                                      CcxError *error)
{
    const CcxElementTypeInfo *info;
    const CcxSection *section;
    const CcxMaterial *material;
    int local_count;
    size_t matrix_size;
    int status = CCX_OK;

    info = ccx_element_type_info(element->type);
    if (info == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学单元类型无效");
        return error->code;
    }
    local_count = element->node_count * info->dof_per_node;
    matrix_size = (size_t)local_count * (size_t)local_count;
    if (stiffness != NULL) {
        memset(stiffness, 0, matrix_size * sizeof(*stiffness));
    }
    if (mass != NULL) {
        memset(mass, 0, matrix_size * sizeof(*mass));
    }
    if (damping != NULL) {
        memset(damping, 0, matrix_size * sizeof(*damping));
    }
    if (full_solid_stiffness != NULL) {
        memset(full_solid_stiffness, 0,
               matrix_size * sizeof(*full_solid_stiffness));
    }
    if (info->category == CCX_CATEGORY_DCOUP) {
        return CCX_OK;
    }
    if (info->category == CCX_CATEGORY_SPRING ||
        info->category == CCX_CATEGORY_DASHPOT) {
        double coordinates[CCX_MAX_ELEMENT_NODES][3];

        dyn_element_coordinates(model, element, coordinates);
        if (stiffness != NULL) {
            status = ccx_connection_stiffness(
                element, (const double (*)[3])coordinates, stiffness, error);
        }
        if (status == CCX_OK && damping != NULL &&
            info->category == CCX_CATEGORY_DASHPOT) {
            status = ccx_connection_damping(
                element, (const double (*)[3])coordinates, damping, error);
        }
        return status;
    }
    if (info->category == CCX_CATEGORY_MASS) {
        if (mass != NULL) {
            status = ccx_mass_local_mass(element, mass, error);
        }
        return status;
    }
    section = &model->sections[element->section_index];
    material = &model->materials[section->material_index];
    {
        CcxMaterial resolved_material;

        if (info->category != CCX_CATEGORY_SOLID &&
            info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT) {
            status = dyn_resolve_material(model, element, material,
                                          &resolved_material, error);
            if (status != CCX_OK) {
                return status;
            }
            material = &resolved_material;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            CcxTrussGeometry geometry;

            status = ccx_truss_geometry(
                model->nodes[element->node_index[0]].xyz,
                model->nodes[element->node_index[1]].xyz, &geometry, error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_truss_stiffness(&geometry, material, section->area,
                                             stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_truss_mass(&geometry, material, section->area, mass,
                                        error);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            CcxBeamGeometry geometry;

            status = dyn_build_beam_geometry(model, element, section, &geometry,
                                             error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_beam_stiffness(element->type, &geometry, section,
                                            material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_beam_mass(element->type, &geometry, section, material,
                                       mass, error);
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            CcxShellGeometry geometry;

            status = dyn_build_shell_geometry(model, element, section, &geometry,
                                              error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_shell_stiffness(&geometry, material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                status = ccx_shell_mass(&geometry, material, mass, error);
            }
        } else if (info->category == CCX_CATEGORY_SOLID) {
            CcxSolidGeometry geometry;

            status = dyn_build_solid_geometry(model, element, section, &geometry,
                                              error);
            if (status == CCX_OK && stiffness != NULL) {
                status = ccx_solid_stiffness(&geometry, material, stiffness, error);
            }
            if (status == CCX_OK && mass != NULL) {
                if (implicit_solid_mass) {
                    status = ccx_solid_mass_implicit(&geometry, material, mass,
                                                     error);
                } else {
                    status = ccx_solid_mass(&geometry, material, mass, error);
                }
            }
            if (status == CCX_OK && full_solid_stiffness != NULL) {
                status = ccx_solid_stiffness_implicit(
                    &geometry, material, full_solid_stiffness, error);
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "动力学单元类别不支持");
            return error->code;
        }
    }
    return status;
}

/*
 * 计算单个分布载荷记录的局部等效节点力。支持实体/壳/梁压力、重力
 * 以及按参考构型积分的 CENTRIF 离心体力（实体、桁架、梁和壳，含截面
 * 偏移和轴对称环向测度）。
 * model：模型；dload：分布载荷记录；local_load：输出长度
 * CCX_MAX_ELEMENT_DOFS 的局部载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int dyn_build_dload_local(const CcxModel *model,
                                 const CcxDistributedLoad *dload,
                                 const CcxNewtonCache *newton_cache,
                                 double *local_load, CcxError *error)
{
    const CcxElement *element = &model->elements[dload->element_index];
    const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
    const CcxSection *section = NULL;
    const CcxMaterial *material = NULL;
    const CcxMaterial *load_material = NULL;
    CcxMaterial resolved_material;
    int local_count = element->node_count * info->dof_per_node;
    CcxSolidGeometry solid_geometry;
    CcxShellGeometry shell_geometry;
    CcxBeamGeometry beam_geometry;
    CcxTrussGeometry truss_geometry;
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double acceleration[3];
    int status;
    int i;

    if (dload->pressure_node_index >= 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*DLOAD P?NP 压力边界仅支持静力分析，不支持动力或"
                      "模态动力分析");
        return error->code;
    }
    if (info->category != CCX_CATEGORY_MASS) {
        section = &model->sections[element->section_index];
        material = &model->materials[section->material_index];
    }
    load_material = material;
    if (material != NULL && material->density_temperature_dependent &&
        dload->kind == CCX_DLOAD_NEWTON) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NEWTON 目标单元暂不支持温度相关 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    if (material != NULL && material->density_temperature_dependent &&
        (dload->kind == CCX_DLOAD_CENTRIF ||
         dload->kind == CCX_DLOAD_GRAVITY)) {
        double average_temperature = 0.0;
        int node_index;
        int resolve_status;

        for (node_index = 0; node_index < element->node_count;
             ++node_index) {
            average_temperature +=
                model->nodes[element->node_index[node_index]]
                    .initial_temperature /
                (double)element->node_count;
        }
        resolve_status = ccx_material_resolve_temperature(
            material, average_temperature, &resolved_material, error);
        if (resolve_status != CCX_OK) {
            return error->code;
        }
        load_material = &resolved_material;
    }
    memset(local_load, 0,
           (size_t)local_count * sizeof(*local_load));
    if (dload->kind == CCX_DLOAD_PRESSURE) {
        status = dyn_build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
        if (status == CCX_OK) {
            status = ccx_solid_pressure_load(&solid_geometry, dload->face,
                                             dload->magnitude, local_load,
                                             error);
        }
    } else if (dload->kind == CCX_DLOAD_SHELL_PRESSURE) {
        status = dyn_build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
        if (status == CCX_OK) {
            status = ccx_shell_pressure_load(&shell_geometry, dload->magnitude,
                                             local_load, error);
        }
    } else if (dload->kind == CCX_DLOAD_BEAM_PRESSURE) {
        status = dyn_build_beam_geometry(model, element, section, &beam_geometry,
                                         error);
        if (status == CCX_OK) {
            status = ccx_beam_distributed_load_section(
                element->type, &beam_geometry, section, dload->face,
                dload->magnitude, local_load, error);
        }
    } else if (dload->kind == CCX_DLOAD_CENTRIF) {
        dyn_element_coordinates(model, element, coordinates);
        if (info->category == CCX_CATEGORY_MASS) {
            status = ccx_mass_centrifugal_load(
                element, (const double (*)[3])coordinates,
                dload->omega_squared, dload->center, dload->axis,
                local_load, error);
        } else if (info->category == CCX_CATEGORY_TRUSS) {
            status = ccx_truss_geometry(
                model->nodes[element->node_index[0]].xyz,
                model->nodes[element->node_index[1]].xyz, &truss_geometry,
                error);
            if (status == CCX_OK) {
                status = ccx_truss_centrifugal_load(
                    (const double (*)[3])coordinates, &truss_geometry,
                    load_material, section->area, dload->omega_squared,
                    dload->center, dload->axis, local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_BEAM) {
            status = dyn_build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
            if (status == CCX_OK) {
                status = ccx_beam_centrifugal_load(
                    element->type, &beam_geometry, section,
                    (const double (*)[3])coordinates,
                    load_material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            }
        } else if (info->category == CCX_CATEGORY_SHELL) {
            status = dyn_build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
            if (status == CCX_OK) {
                status = ccx_shell_centrifugal_load(
                    &shell_geometry, load_material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            }
        } else {
            status = dyn_build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
            if (status == CCX_OK) {
                status = ccx_solid_centrifugal_load(
                    &solid_geometry, load_material->density,
                    dload->omega_squared, dload->center, dload->axis,
                    local_load, error);
            }
        }
    } else if (dload->kind == CCX_DLOAD_NEWTON) {
        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3 || element->type == CCX_ELEMENT_C3D8I) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NEWTON 载荷只支持三维实体单元");
            return error->code;
        }
        if (newton_cache == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "NEWTON 动力学载荷缺少引力源缓存");
            return error->code;
        }
        status = dyn_build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
        if (status == CCX_OK) {
            status = dyn_newton_local_load(model, newton_cache, element,
                                           &solid_geometry,
                                           load_material->density, local_load,
                                           error);
        }
    } else if (info->category == CCX_CATEGORY_MASS) {
        status = ccx_mass_gravity_load(element, dload->magnitude,
                                       dload->direction, local_load, error);
    } else if (info->category == CCX_CATEGORY_BEAM) {
        status = dyn_build_beam_geometry(model, element, section, &beam_geometry,
                                         error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_beam_gravity_load(element->type, &beam_geometry,
                                           section, load_material->density,
                                           acceleration, local_load, error);
        }
    } else if (info->category == CCX_CATEGORY_SHELL) {
        status = dyn_build_shell_geometry(model, element, section,
                                          &shell_geometry, error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_shell_gravity_load(&shell_geometry,
                                            load_material->density,
                                            acceleration, local_load, error);
        }
    } else {
        status = dyn_build_solid_geometry(model, element, section,
                                          &solid_geometry, error);
        for (i = 0; i < 3 && status == CCX_OK; ++i) {
            acceleration[i] = dload->magnitude * dload->direction[i];
        }
        if (status == CCX_OK) {
            status = ccx_solid_body_load(&solid_geometry,
                                         load_material->density,
                                         acceleration, local_load, error);
        }
    }
    return status;
}

/*
 * 向展开式加入一项，同一自由方程索引的系数累加。
 * expansion：目标展开式；index：自由方程索引；coefficient：系数；
 * error：错误对象。返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
static int dyn_expansion_add(CcxDofExpansion *expansion, ccx_int index,
                             double coefficient, CcxError *error)
{
    int i;
    CcxDofTerm *new_terms;
    int new_capacity;

    if (coefficient == 0.0) {
        return CCX_OK;
    }
    for (i = 0; i < expansion->count; ++i) {
        if (expansion->terms[i].index == index) {
            expansion->terms[i].coefficient += coefficient;
            return CCX_OK;
        }
    }
    if (expansion->count == expansion->capacity) {
        new_capacity = (expansion->capacity == 0) ? 4 : expansion->capacity * 2;
        new_terms = (CcxDofTerm *)realloc(
            expansion->terms, (size_t)new_capacity * sizeof(*new_terms));
        if (new_terms == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学多点约束展开项失败");
            return error->code;
        }
        expansion->terms = new_terms;
        expansion->capacity = new_capacity;
    }
    expansion->terms[expansion->count].index = index;
    expansion->terms[expansion->count].coefficient = coefficient;
    ++expansion->count;
    return CCX_OK;
}

/*
 * 递归消去依赖自由度，生成其相对于基本自由方程的展开式。
 * model：模型；dof：当前整体自由度；dep_equation：自由度到方程索引映射；
 * free_index：基本自由方程映射；active、fixed：活动与固定掩码；
 * expansions：全部依赖自由度展开式；state：递归状态数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，循环依赖或内存不足返回相应错误码。
 */
static int dyn_resolve_dependent_dof(const CcxModel *model, ccx_int dof,
                                     const ccx_int *dep_equation,
                                     const ccx_int *free_index,
                                     const unsigned char *active,
                                     const unsigned char *fixed,
                                     CcxDofExpansion *expansions,
                                     unsigned char *state, CcxError *error)
{
    ccx_int equation_index;
    const CcxMpcEquation *equation;
    double dependent_coefficient;
    int i;
    int j;
    int status;

    if (state[dof] == 2) {
        return CCX_OK;
    }
    if (state[dof] == 1) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学多点约束形成循环依赖");
        return error->code;
    }
    state[dof] = 1;
    equation_index = dep_equation[dof];
    if (equation_index < 0 || equation_index >= model->equation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学多点约束方程索引无效");
        return error->code;
    }
    equation = &model->equations[equation_index];
    dependent_coefficient = equation->terms[0].coefficient;
    for (i = 1; i < equation->term_count; ++i) {
        ccx_int other = equation->terms[i].node_index * 6 +
                        (equation->terms[i].dof - 1);
        double coefficient = -equation->terms[i].coefficient /
                             dependent_coefficient;
        if (coefficient == 0.0 || fixed[other]) {
            continue;
        }
        if (!active[other]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "动力学多点约束引用了不活动的自由度");
            return error->code;
        }
        if (dep_equation[other] == -1) {
            status = dyn_expansion_add(&expansions[dof], free_index[other],
                                       coefficient, error);
            if (status != CCX_OK) {
                return status;
            }
        } else {
            status = dyn_resolve_dependent_dof(model, other, dep_equation,
                                               free_index, active, fixed,
                                               expansions, state, error);
            if (status != CCX_OK) {
                return status;
            }
            for (j = 0; j < expansions[other].count; ++j) {
                status = dyn_expansion_add(
                    &expansions[dof], expansions[other].terms[j].index,
                    coefficient * expansions[other].terms[j].coefficient,
                    error);
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
    }
    state[dof] = 2;
    return CCX_OK;
}

/*
 * 取一个整体自由度在基本自由方程上的展开项。
 * free_index：基本自由方程映射；expansions：依赖展开式；dof：整体自由度；
 * single：直接自由度存储槽；terms：输出展开项指针；count：输出项数。
 * 固定或不活动自由度返回 0 项。
 */
static void dyn_dof_terms(const ccx_int *free_index,
                          const CcxDofExpansion *expansions, ccx_int dof,
                          CcxDofTerm *single, const CcxDofTerm **terms,
                          int *count)
{
    if (free_index[dof] != CCX_INDEX_NONE) {
        single->index = free_index[dof];
        single->coefficient = 1.0;
        *terms = single;
        *count = 1;
    } else if (expansions[dof].count > 0) {
        *terms = expansions[dof].terms;
        *count = expansions[dof].count;
    } else {
        *terms = NULL;
        *count = 0;
    }
}

/*
 * 把一个整体自由度行列条目经自由度映射展开并追加到自由方程稀疏矩阵。
 * system：动力学自由度映射；global_row、global_col：整体自由度索引；
 * value：整体自由度空间条目值；entries、count、capacity：目标稀疏条目状态；
 * error：错误对象。函数按依赖自由度展开系数生成全部自由方程条目，
 * 固定或不活动自由度不生成条目。返回值：成功返回 CCX_OK，
 * 内存不足返回 CCX_ERR_MEMORY。
 */
int dyn_assemble_entry(const CcxDynamicSystem *system, ccx_int global_row,
                       ccx_int global_col, double value,
                       CcxSolverEntry **entries, size_t *count,
                       size_t *capacity, CcxError *error)
{
    CcxDofTerm single_row;
    CcxDofTerm single_col;
    const CcxDofTerm *row_terms;
    const CcxDofTerm *col_terms;
    int row_count;
    int col_count;
    int i;
    int j;
    int status;

    if (value == 0.0) {
        return CCX_OK;
    }
    if (global_row < 0 || global_row >= system->global_dof_count ||
        global_col < 0 || global_col >= system->global_dof_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "动力学条目引用了不存在的整体自由度");
        return error->code;
    }
    dyn_dof_terms(system->free_index, system->expansions, global_row,
                  &single_row, &row_terms, &row_count);
    if (row_count == 0) {
        return CCX_OK;
    }
    dyn_dof_terms(system->free_index, system->expansions, global_col,
                  &single_col, &col_terms, &col_count);
    if (col_count == 0) {
        return CCX_OK;
    }
    for (i = 0; i < row_count; ++i) {
        for (j = 0; j < col_count; ++j) {
            double transformed = value * row_terms[i].coefficient *
                                 col_terms[j].coefficient;
            status = dyn_append_entry(entries, count, capacity,
                                      row_terms[i].index,
                                      col_terms[j].index, transformed, error);
            if (status != CCX_OK) {
                return status;
            }
        }
    }
    return CCX_OK;
}

/*
 * 把一个整体自由度空间载荷向量按自由度映射装配到自由方程空间。
 * external：整体载荷向量，允许为 NULL；free_vector：自由方程载荷向量；
 * global_dof：局部到整体自由度映射；local_load：局部载荷；
 * local_count：局部自由度数；system：动力学自由度映射。
 */
static void dyn_scatter_load(const double *local_load, const ccx_int *global_dof,
                             int local_count, double *external,
                             double *free_vector,
                             const CcxDynamicSystem *system)
{
    int i;
    int j;
    CcxDofTerm single;
    const CcxDofTerm *terms;
    int count;

    for (i = 0; i < local_count; ++i) {
        ccx_int global = global_dof[i];
        if (local_load[i] == 0.0) {
            continue;
        }
        if (external != NULL) {
            external[global] += local_load[i];
        }
        dyn_dof_terms(system->free_index, system->expansions, global, &single,
                      &terms, &count);
        for (j = 0; j < count; ++j) {
            free_vector[terms[j].index] += terms[j].coefficient * local_load[i];
        }
    }
}

/*
 * 把单元局部矩阵变换并装配到自由方程稀疏矩阵。
 * local：局部矩阵；local_count：局部自由度数；global_dof：局部自由度映射；
 * system：自由度映射；entries、count、capacity：目标稀疏条目状态；
 * diagonal：可选的自由方程对角线累加数组；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回相应错误码。
 */
int dyn_assemble_element_matrix(const double *local, int local_count,
                                       const ccx_int *global_dof,
                                       const CcxDynamicSystem *system,
                                       CcxSolverEntry **entries,
                                       size_t *count, size_t *capacity,
                                       double *diagonal, CcxError *error)
{
    int a;
    int b;
    int ia;
    int ib;
    CcxDofTerm single_a;
    CcxDofTerm single_b;
    const CcxDofTerm *terms_a;
    const CcxDofTerm *terms_b;
    int count_a;
    int count_b;
    double value;
    int status;

    for (a = 0; a < local_count; ++a) {
        dyn_dof_terms(system->free_index, system->expansions, global_dof[a],
                      &single_a, &terms_a, &count_a);
        if (count_a == 0) {
            continue;
        }
        for (b = 0; b < local_count; ++b) {
            value = local[a * local_count + b];
            if (value == 0.0) {
                continue;
            }
            dyn_dof_terms(system->free_index, system->expansions,
                          global_dof[b], &single_b, &terms_b, &count_b);
            if (count_b == 0) {
                continue;
            }
            for (ia = 0; ia < count_a; ++ia) {
                for (ib = 0; ib < count_b; ++ib) {
                    double transformed = value * terms_a[ia].coefficient *
                                         terms_b[ib].coefficient;
                    status = dyn_append_entry(
                        entries, count, capacity, terms_a[ia].index,
                        terms_b[ib].index, transformed, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                    if (diagonal != NULL &&
                        terms_a[ia].index == terms_b[ib].index) {
                        diagonal[terms_a[ia].index] += transformed;
                    }
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 建立动力学自由方程映射和依赖自由度展开式。
 * model：模型；active：活动掩码；fixed：固定掩码；free_index_out：输出映射；
 * expansions_out：输出展开式数组；free_count_out：输出自由方程数；
 * error：错误对象。返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int dyn_build_dof_map(const CcxModel *model, const unsigned char *active,
                             const unsigned char *fixed,
                             ccx_int **free_index_out,
                             CcxDofExpansion **expansions_out,
                             ccx_int *free_count_out, CcxError *error)
{
    size_t global_dof_count = (size_t)model->node_count * 6;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    ccx_int free_count = 0;
    size_t i;
    int status;
    int a;

    free_index = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                   sizeof(*free_index));
    dep_equation = (ccx_int *)malloc((global_dof_count > 0 ? global_dof_count : 1) *
                                     sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(global_dof_count > 0 ? global_dof_count : 1,
                                    sizeof(*state));
    if (free_index == NULL || dep_equation == NULL || expansions == NULL ||
        state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学自由度映射失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < global_dof_count; ++i) {
        free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        ccx_int dependent;
        if (model->equations[i].term_count < 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "多点约束方程项数无效");
            status = error->code;
            goto cleanup;
        }
        dependent = model->equations[i].terms[0].node_index * 6 +
                    (model->equations[i].terms[0].dof - 1);
        if (dependent < 0 || (size_t)dependent >= global_dof_count ||
            !active[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            status = error->code;
            goto cleanup;
        }
        if (fixed[dependent]) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            status = error->code;
            goto cleanup;
        }
        if (dep_equation[dependent] != -1) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "多点约束依赖自由度重复定义");
            status = error->code;
            goto cleanup;
        }
        for (a = 1; a < model->equations[i].term_count; ++a) {
            ccx_int other = model->equations[i].terms[a].node_index * 6 +
                            (model->equations[i].terms[a].dof - 1);
            if (other < 0 || (size_t)other >= global_dof_count ||
                !active[other]) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                status = error->code;
                goto cleanup;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (active[i] && !fixed[i] && dep_equation[i] == -1) {
            free_index[i] = free_count++;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = dyn_resolve_dependent_dof(
                model, (ccx_int)i, dep_equation, free_index, active, fixed,
                expansions, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (free_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "动力学模型没有自由自由度");
        status = error->code;
        goto cleanup;
    }
    status = CCX_OK;
    *free_index_out = free_index;
    *expansions_out = expansions;
    *free_count_out = free_count;
    free_index = NULL;
    expansions = NULL;

cleanup:
    free(state);
    free(dep_equation);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(free_index);
    return status;
}

/*
 * 释放动力学载荷组及其向量。
 * loads：待释放的载荷组，允许为 NULL。
 */
void dyn_load_set_free(CcxDynamicLoadSet *loads)
{
    ccx_int i;

    if (loads == NULL) {
        return;
    }
    if (loads->free_vectors != NULL) {
        for (i = 0; i < loads->group_count; ++i) {
            free(loads->free_vectors[i]);
        }
    }
    if (loads->global_vectors != NULL) {
        for (i = 0; i < loads->group_count; ++i) {
            free(loads->global_vectors[i]);
        }
    }
    free(loads->free_vectors);
    free(loads->global_vectors);
    free(loads->amplitudes);
    memset(loads, 0, sizeof(*loads));
}

/*
 * 判断载荷记录的载荷工况是否属于请求的载荷工况编号。
 * record_case：记录载荷工况（0 或 1 为实部，2 为虚部）；
 * requested：请求载荷工况（1 实部，2 虚部）。
 * 返回值：匹配返回 1，否则返回 0。
 */
static int dyn_load_case_matches(int record_case, int requested)
{
    if (record_case == 0 || record_case == 1) {
        return requested == 1;
    }
    if (record_case == 2) {
        return requested == 2;
    }
    return 0;
}

/*
 * 按振幅分组预装配指定载荷工况的动力学外载荷，供各时间点线性组合求值。
 * model：模型；system：自由度映射；load_case：载荷工况（1 实部，2 虚部）；
 * loads：输出载荷组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 记录载荷工况为 0 或 1 的载荷仅进入实部载荷组，载荷工况为 2 的载荷仅
 * 进入虚部载荷组；非法载荷工况编号明确报错。
 */
int dyn_build_load_set_case(const CcxModel *model,
                            const CcxDynamicSystem *system, int load_case,
                            CcxDynamicLoadSet *loads, CcxError *error)
{
    ccx_int group_count = 1 + model->amplitude_count;
    size_t i;
    ccx_int g;
    ccx_int global_dof_count = system->global_dof_count;
    ccx_int free_count = system->free_count;
    int status = CCX_OK;
    double *local_load = NULL;
    ccx_int *global_dof = NULL;
    CcxNewtonCache newton_cache;
    int has_newton = 0;

    memset(&newton_cache, 0, sizeof(newton_cache));
    if (load_case != 1 && load_case != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "动力学载荷工况必须为 1 或 2");
        return error->code;
    }
    memset(loads, 0, sizeof(*loads));
    loads->group_count = group_count;
    loads->amplitudes = (ccx_int *)malloc((size_t)group_count *
                                          sizeof(*loads->amplitudes));
    loads->free_vectors = (double **)calloc((size_t)group_count,
                                            sizeof(*loads->free_vectors));
    loads->global_vectors = (double **)calloc((size_t)group_count,
                                              sizeof(*loads->global_vectors));
    if (loads->amplitudes == NULL || loads->free_vectors == NULL ||
        loads->global_vectors == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学载荷组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        if (model->dloads[i].kind == CCX_DLOAD_NEWTON) {
            has_newton = 1;
            break;
        }
    }
    if (has_newton) {
        status = dyn_newton_cache_build(model, NULL, &newton_cache, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    loads->amplitudes[0] = -1;
    for (g = 1; g < group_count; ++g) {
        loads->amplitudes[g] = g - 1;
    }
    for (g = 0; g < group_count; ++g) {
        loads->free_vectors[g] =
            (double *)calloc((size_t)free_count, sizeof(double));
        loads->global_vectors[g] =
            (double *)calloc((size_t)global_dof_count, sizeof(double));
        if (loads->free_vectors[g] == NULL ||
            loads->global_vectors[g] == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配动力学载荷向量失败");
            status = error->code;
            goto cleanup;
        }
    }
    local_load = (double *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*local_load));
    global_dof = (ccx_int *)malloc(CCX_MAX_ELEMENT_DOFS * sizeof(*global_dof));
    if (local_load == NULL || global_dof == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配动力学校核载荷缓存失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->load_count; ++i) {
        const CcxLoad *load = &model->loads[i];
        ccx_int group = (load->amplitude_index >= 0)
                            ? load->amplitude_index + 1
                            : 0;
        ccx_int dof = load->node_index * 6 + (load->dof - 1);
        CcxDofTerm single;
        const CcxDofTerm *terms;
        int count;
        int j;

        if (load->load_case < 0 || load->load_case > 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "集中载荷记录的 LOAD CASE 无效");
            status = error->code;
            goto cleanup;
        }
        if (!dyn_load_case_matches(load->load_case, load_case)) {
            continue;
        }
        loads->global_vectors[group][dof] += load->value;
        dyn_dof_terms(system->free_index, system->expansions, dof, &single,
                      &terms, &count);
        for (j = 0; j < count; ++j) {
            loads->free_vectors[group][terms[j].index] +=
                terms[j].coefficient * load->value;
        }
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *dload = &model->dloads[i];
        const CcxElement *element = &model->elements[dload->element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int local_count = element->node_count * info->dof_per_node;
        ccx_int group = (dload->amplitude_index >= 0)
                            ? dload->amplitude_index + 1
                            : 0;

        if (dload->load_case < 0 || dload->load_case > 2) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布载荷记录的 LOAD CASE 无效");
            status = error->code;
            goto cleanup;
        }
        if (!dyn_load_case_matches(dload->load_case, load_case)) {
            continue;
        }
        status = dyn_build_dload_local(model, dload,
                                       has_newton ? &newton_cache : NULL,
                                       local_load, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        dyn_element_global_dofs(element, global_dof);
        if (info->category == CCX_CATEGORY_MASS) {
            int local_index;
            for (local_index = 0; local_index < local_count; ++local_index) {
                if (!system->active[global_dof[local_index]]) {
                    local_load[local_index] = 0.0;
                }
            }
        }
        dyn_scatter_load(local_load, global_dof, local_count,
                         loads->global_vectors[group],
                         loads->free_vectors[group], system);
    }
    status = CCX_OK;

cleanup:
    dyn_newton_cache_free(&newton_cache);
    free(global_dof);
    free(local_load);
    if (status != CCX_OK) {
        dyn_load_set_free(loads);
    }
    return status;
}

/*
 * 按振幅分组预装配动力学外载荷，默认仅使用实部载荷，供既有动力和模态
 * 动力路径使用。
 * model：模型；system：自由度映射；loads：输出载荷组；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int dyn_build_load_set(const CcxModel *model,
                              const CcxDynamicSystem *system,
                              CcxDynamicLoadSet *loads, CcxError *error)
{
    return dyn_build_load_set_case(model, system, 1, loads, error);
}

/*
 * 在给定分析步时间处组合各载荷组，得到自由方程和整体空间载荷向量。
 * model：模型；loads：载荷组；time：分析步时间；free_count：自由方程数量；
 * global_count：整体自由度数量；free_out：自由方程载荷输出，允许为 NULL；
 * global_out：整体载荷输出，允许为 NULL。
 */
void dyn_evaluate_load_vector(const CcxModel *model,
                                     const CcxDynamicLoadSet *loads,
                                     double time, ccx_int free_count,
                                     ccx_int global_count, double *free_out,
                                     double *global_out)
{
    ccx_int g;
    ccx_int i;
    double factor;

    if (free_out != NULL) {
        memset(free_out, 0, (size_t)free_count * sizeof(*free_out));
    }
    if (global_out != NULL) {
        memset(global_out, 0, (size_t)global_count * sizeof(*global_out));
    }
    for (g = 0; g < loads->group_count; ++g) {
        if (loads->amplitudes[g] < 0) {
            factor = 1.0;
        } else {
            factor = ccx_model_amplitude_value_time(
                model, loads->amplitudes[g], time,
                loads->total_time_offset);
        }
        if (factor == 0.0) {
            continue;
        }
        if (free_out != NULL) {
            for (i = 0; i < free_count; ++i) {
                free_out[i] += factor * loads->free_vectors[g][i];
            }
        }
        if (global_out != NULL) {
            for (i = 0; i < global_count; ++i) {
                global_out[i] += factor * loads->global_vectors[g][i];
            }
        }
    }
}

/*
 * 把自由方程向量展开为整体自由度向量，固定自由度取零。
 * system：自由度映射；free_vector：自由方程向量；global_vector：输出向量。
 */
void dyn_expand_free_vector(const CcxDynamicSystem *system,
                                   const double *free_vector,
                                   double *global_vector)
{
    ccx_int g;
    int j;

    for (g = 0; g < system->global_dof_count; ++g) {
        if (system->free_index[g] != CCX_INDEX_NONE) {
            global_vector[g] = free_vector[system->free_index[g]];
        } else if (system->expansions[g].count > 0) {
            double value = 0.0;
            for (j = 0; j < system->expansions[g].count; ++j) {
                value += system->expansions[g].terms[j].coefficient *
                         free_vector[system->expansions[g].terms[j].index];
            }
            global_vector[g] = value;
        } else {
            global_vector[g] = 0.0;
        }
    }
}

/*
 * 由整体集中质量对角线生成显式分析自由方程对角质量。
 * 同时检查多点约束变换后是否产生非对角质量耦合和零质量自由度。
 * system：动力学系统；mass_out：输出自由方程对角质量；error：错误对象。
 * 返回值：成功返回 CCX_OK，出现耦合或零质量返回 CCX_ERR_UNSUPPORTED。
 */
int dyn_build_lumped_free_mass(const CcxDynamicSystem *system,
                                      double **mass_out, CcxError *error)
{
    double *mass = NULL;
    double off_diagonal = 0.0;
    double max_diagonal = 0.0;
    double tolerance;
    ccx_int g;
    ccx_int a;
    ccx_int b;

    mass = (double *)calloc((size_t)system->free_count, sizeof(*mass));
    if (mass == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配显式集中质量数组失败");
        return error->code;
    }
    for (g = 0; g < system->global_dof_count; ++g) {
        double m = system->lumped_global[g];
        if (m == 0.0) {
            continue;
        }
        if (system->free_index[g] != CCX_INDEX_NONE) {
            mass[system->free_index[g]] += m;
        } else if (system->expansions[g].count > 0) {
            const CcxDofExpansion *expansion = &system->expansions[g];
            for (a = 0; a < expansion->count; ++a) {
                ccx_int index_a = expansion->terms[a].index;
                double coefficient_a = expansion->terms[a].coefficient;
                mass[index_a] += m * coefficient_a * coefficient_a;
                for (b = 0; b < expansion->count; ++b) {
                    if (a != b) {
                        double term = fabs(m * coefficient_a *
                                           expansion->terms[b].coefficient);
                        if (term > off_diagonal) {
                            off_diagonal = term;
                        }
                    }
                }
            }
        }
    }
    for (a = 0; a < system->free_count; ++a) {
        if (fabs(mass[a]) > max_diagonal) {
            max_diagonal = fabs(mass[a]);
        }
    }
    tolerance = 1.0e-12 * (max_diagonal > 1.0 ? max_diagonal : 1.0);
    if (off_diagonal > tolerance) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "显式动力学的多点约束集中质量出现非对角耦合");
        free(mass);
        return error->code;
    }
    if (!(max_diagonal > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "显式动力学模型没有集中质量");
        free(mass);
        return error->code;
    }
    for (a = 0; a < system->free_count; ++a) {
        if (!(mass[a] > tolerance)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "显式动力学自由度 %" PRId64 " 缺少集中质量", a + 1);
            free(mass);
            return error->code;
        }
    }
    *mass_out = mass;
    return CCX_OK;
}

/*
 * 释放动力学系统拥有的数组。
 * system：待释放的动力学系统，允许为 NULL。
 */
void dyn_system_free(CcxDynamicSystem *system)
{
    ccx_int i;

    if (system == NULL) {
        return;
    }
    dyn_load_set_free(&system->loads);
    free(system->lumped_global);
    free(system->mass_diagonal);
    free(system->damping);
    free(system->initial_stiffness);
    free(system->mass);
    free(system->stiffness);
    if (system->expansions != NULL) {
        for (i = 0; i < system->global_dof_count; ++i) {
            free(system->expansions[i].terms);
        }
    }
    free(system->expansions);
    free(system->fixed);
    free(system->active);
    free(system->free_index);
    memset(system, 0, sizeof(*system));
}

/*
 * 判断模型中是否存在非零偏移的梁截面。
 * model：模型。
 * 返回值：存在至少一个 OFFSET1/OFFSET2 非零的梁截面返回 1，否则返回 0。
 */
int ccx_dynamics_model_has_beam_offset(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        if (model->sections[i].kind == CCX_SECTION_BEAM &&
            (model->sections[i].beam_offset1 != 0.0 ||
             model->sections[i].beam_offset2 != 0.0)) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在非零偏移的壳截面。
 * model：模型。
 * 返回值：存在至少一个 OFFSET 非零的壳截面返回 1，否则返回 0。
 */
int ccx_dynamics_model_has_shell_offset(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        if (model->sections[i].kind == CCX_SECTION_SHELL &&
            model->sections[i].offset != 0.0) {
            return 1;
        }
    }
    return 0;
}

/*
 * 构造梁截面重心偏移在整体自由度下的变换矩阵 G（q_c = G*q_ref）。
 * geometry：梁几何；section：梁截面；G：输出 6*node_count 阶矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，截面偏移无效返回相应错误码。
 * 重心局部偏移坐标由 beam_centroid_offset 按截面形状统一计算，PIPE/BOX 使用
 * 外径或外尺寸比例。
 */
int dyn_beam_offset_transform(const CcxBeamGeometry *geometry,
                              const CcxSection *section, double *G,
                              CcxError *error)
{
    double r1 = 0.0;
    double r2 = 0.0;
    double r[3];
    int n = geometry->node_count * 6;
    int node;
    int k;
    int i;
    int status;

    status = beam_centroid_offset(section, &r1, &r2, error);
    if (status != CCX_OK) {
        return status;
    }

    for (k = 0; k < 3; ++k) {
        r[k] = r1 * geometry->axes[1][k] + r2 * geometry->axes[2][k];
    }
    memset(G, 0, (size_t)n * (size_t)n * sizeof(*G));
    for (i = 0; i < n; ++i) {
        G[i * n + i] = 1.0;
    }
    for (node = 0; node < geometry->node_count; ++node) {
        int base = node * 6;
        G[(base + 0) * n + base + 3 + 1] = r[2];
        G[(base + 0) * n + base + 3 + 2] = -r[1];
        G[(base + 1) * n + base + 3 + 0] = -r[2];
        G[(base + 1) * n + base + 3 + 2] = r[0];
        G[(base + 2) * n + base + 3 + 0] = r[1];
        G[(base + 2) * n + base + 3 + 1] = -r[0];
    }
    return CCX_OK;
}
