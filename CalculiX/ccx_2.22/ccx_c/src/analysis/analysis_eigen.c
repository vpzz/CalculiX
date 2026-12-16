/*
 * 线性静力、模态与屈曲分析：analysis_eigen 源文件。
 */

#include "analysis_internal.h"

/*
 * 判断模态或屈曲步是否需要按振型计算单元应力/应变结果数组。
 * spec：分析请求。
 * 返回值：请求了 S/E 打印或文件输出且对应输出频率大于等于 1 时返回 1，否则 0。
 */
static int eigen_mode_results_requested(const CcxAnalysisSpec *spec)
{
    if ((spec->el_print_s || spec->el_print_e) &&
        spec->el_print_frequency >= 1.0) {
        return 1;
    }
    if ((spec->el_file_s || spec->el_file_e) &&
        spec->el_file_frequency >= 1) {
        return 1;
    }
    return 0;
}

/*
 * 用每个模态或屈曲模态的振型向量计算线性弹性单元应力和应变结果。
 * model：模型；spec：分析请求；result：已保存振型向量的特征值结果，调用后
 * 拥有 mode_results 数组（长度 mode_count，可为 NULL 表示无需计算）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；失败时释放已分配的全部模态结果并返回相应错误码。
 * 每个振型向量按整体 6 自由度布局直接作为位移输入复用线性静力单元结果逻辑，
 * 不改变振型归一化或相位；单元应力/应变和节点平均结果因此与同一向量作为
 * 静力位移时完全一致。
 */
static int evaluate_eigen_mode_results(const CcxModel *model,
                                       const CcxAnalysisSpec *spec,
                                       CcxEigenResult *result, CcxError *error)
{
    size_t global_dof_count = (size_t)model->node_count * 6;
    ccx_int mode;
    ccx_int j;
    int status = CCX_OK;

    if (result->mode_count <= 0) {
        return CCX_OK;
    }
    result->mode_results = (CcxStaticResult *)calloc(
        (size_t)result->mode_count, sizeof(*result->mode_results));
    if (result->mode_results == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配模态单元结果数组失败");
        return error->code;
    }
    for (mode = 0; mode < result->mode_count; ++mode) {
        ccx_static_result_init(&result->mode_results[mode]);
        status = ccx_analysis_evaluate_linear_results(
            model, spec,
            &result->mode_shapes[(size_t)mode * global_dof_count],
            &result->mode_results[mode], error);
        if (status != CCX_OK) {
            break;
        }
    }
    if (status != CCX_OK) {
        for (j = 0; j < result->mode_count; ++j) {
            ccx_static_result_free(&result->mode_results[j]);
        }
        free(result->mode_results);
        result->mode_results = NULL;
    }
    return status;
}

/*
 * 运行模态或线性屈曲特征值分析。
 * model：已解析模型，当前步载荷保存在 model 中；spec：分析请求；
 * result：调用前已初始化、调用后拥有新数组的结果；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 频率问题求解 (K+Kgeo_pre)phi=omega^2*M*phi；
 * 屈曲问题求解 (K+Kgeo_pre)phi=lambda*(-Kgeo_ref)*phi。
 */
int ccx_analyze_eigen(const CcxModel *model, const CcxAnalysisSpec *spec,
                      CcxEigenResult *result, CcxError *error)
{
    size_t node_dof_count;
    size_t global_dof_count;
    size_t free_count = 0;
    size_t i;
    size_t j;
    size_t entry_count_a = 0;
    size_t entry_capacity_a = 0;
    size_t entry_count_b = 0;
    size_t entry_capacity_b = 0;
    ccx_int *free_index = NULL;
    ccx_int *dep_equation = NULL;
    CcxDofExpansion *expansions = NULL;
    unsigned char *state = NULL;
    unsigned char *active = NULL;
    unsigned char *fixed = NULL;
    double *diagonal_a = NULL;
    double *diagonal_b = NULL;
    CcxSolverEntry *entries_a = NULL;
    CcxSolverEntry *entries_b = NULL;
    CcxStaticResult pre_result;
    CcxStaticResult ref_result;
    ccx_int raw_mode_count = 0;
    ccx_int requested_eigen_count;
    double *requested_values = NULL;
    double *requested_vectors = NULL;
    double *stiffness = NULL;
    double *mass = NULL;
    double *geometric = NULL;
    double *final_mode_shapes = NULL;
    double *final_values = NULL;
    double *final_omegas = NULL;
    double *final_frequencies = NULL;
    double *normalized_vector = NULL;
    ccx_int global_dof[CCX_MAX_ELEMENT_DOFS];
    CcxTrussGeometry truss_geometry;
    CcxSolidGeometry solid_geometry;
    CcxBeamGeometry beam_geometry;
    CcxShellGeometry shell_geometry;
    CcxMaterial eigen_material;
    int is_buckling;
    int status;
    int a;
    int b;
    size_t accepted = 0;
    double max_lambda = 0.0;

    ccx_eigen_result_init(result);
    ccx_static_result_init(&result->preload_result);
    ccx_static_result_init(&pre_result);
    ccx_static_result_init(&ref_result);
    is_buckling = spec->has_buckle;
    if (ccx_model_has_material_nonlinearity(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持材料非线性模型");
        return error->code;
    }
    if (ccx_model_has_nonlinear_spring(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持非线性弹簧 (*SPRING,NONLINEAR)");
        return error->code;
    }
    if (model->contact_pair_count > 0 || model->tie_count > 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持接触或绑定模型");
        return error->code;
    }
    if (ccx_model_has_nonzero_constraint(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移仅支持静力分析，模态或屈曲只支持固定零位移");
        return error->code;
    }
    if (model->amplitude_count > 0 && !spec->frequency_storage) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲暂不支持 *AMPLITUDE");
        return error->code;
    }
    if (!spec->has_frequency && !spec->has_buckle) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "缺少模态或屈曲分析请求");
        return error->code;
    }
    if (spec->has_frequency && spec->has_buckle) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "同一分析步不能同时定义模态和屈曲");
        return error->code;
    }
    if (spec->eigen_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "请求的特征值数量必须为正整数");
        return error->code;
    }
    if (spec->node_print_nt || spec->node_print_rf || spec->node_print_v ||
        spec->el_print_peeq || spec->el_print_cent || spec->el_print_coord ||
        spec->node_file_nt || spec->node_file_rf || spec->node_file_v ||
        spec->el_file_peeq || spec->el_file_ener) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "模态或屈曲步暂不支持该输出分量：仅支持 *NODE PRINT/FILE "
                      "的 U、ROT 与 *EL PRINT/FILE 的 S、E");
        return error->code;
    }
    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    node_dof_count = (size_t)model->node_count * 3;
    global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &active, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    fixed = (unsigned char *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*fixed));
    free_index = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*free_index));
    dep_equation = (ccx_int *)malloc(
        (global_dof_count > 0 ? global_dof_count : 1) * sizeof(*dep_equation));
    expansions = (CcxDofExpansion *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*expansions));
    state = (unsigned char *)calloc(
        global_dof_count > 0 ? global_dof_count : 1, sizeof(*state));
    if (fixed == NULL || free_index == NULL || dep_equation == NULL ||
        expansions == NULL || state == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值自由度映射失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                fixed[(size_t)node * 6 + (size_t)a] = 1;
            }
        }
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
            free_index[i] = (ccx_int)free_count++;
        }
    }
    for (i = 0; i < global_dof_count; ++i) {
        if (dep_equation[i] != -1) {
            status = resolve_dependent_dof(model, (ccx_int)i, dep_equation,
                                           free_index, active, fixed,
                                           expansions, state, error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
    }
    if (free_count == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "模型没有自由自由度");
        status = error->code;
        goto cleanup;
    }
    requested_eigen_count = spec->eigen_count;
    if (requested_eigen_count > (ccx_int)free_count) {
        requested_eigen_count = (ccx_int)free_count;
    }
    if (spec->has_preload) {
        CcxModel preload_model = *model;
        CcxAnalysisSpec preload_spec = *spec;
        preload_model.loads = spec->preload_loads;
        preload_model.load_count = spec->preload_load_count;
        preload_model.dloads = spec->preload_dloads;
        preload_model.dload_count = spec->preload_dload_count;
        preload_spec.temperatures = spec->preload_temperatures;
        preload_spec.temperature_count = spec->preload_temperature_count;
        status = ccx_analyze_static(&preload_model, &preload_spec,
                                    &pre_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    }
    if (is_buckling) {
        if (model->load_count == 0 && model->dload_count == 0) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "屈曲分析步缺少参考载荷");
            status = error->code;
            goto cleanup;
        }
        status = ccx_analyze_static(model, spec, &ref_result, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
    } else if (model->load_count != 0 || model->dload_count != 0) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "频率分析步不接受新增 *CLOAD 或 *DLOAD");
        status = error->code;
        goto cleanup;
    }

    diagonal_a = (double *)calloc(free_count, sizeof(*diagonal_a));
    diagonal_b = (double *)calloc(free_count, sizeof(*diagonal_b));
    stiffness = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*stiffness));
    mass = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*mass));
    geometric = (double *)malloc(
        CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS * sizeof(*geometric));
    requested_values = (double *)calloc((size_t)requested_eigen_count,
                                        sizeof(*requested_values));
    requested_vectors = (double *)calloc(
        free_count * (size_t)requested_eigen_count, sizeof(*requested_vectors));
    if (diagonal_a == NULL || diagonal_b == NULL || stiffness == NULL ||
        mass == NULL || geometric == NULL || requested_values == NULL ||
        requested_vectors == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值装配数组失败");
        status = error->code;
        goto cleanup;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        const CcxSection *section = NULL;
        const CcxMaterial *material = NULL;
        size_t dof_size;
        int local_dof_count;
        int point_count;

        local_dof_count = element->node_count * info->dof_per_node;
        dof_size = (size_t)local_dof_count * (size_t)local_dof_count;
        element_global_dofs(element, global_dof);
        memset(stiffness, 0, dof_size * sizeof(*stiffness));
        memset(mass, 0, dof_size * sizeof(*mass));
        memset(geometric, 0, dof_size * sizeof(*geometric));
        if (info->category == CCX_CATEGORY_MASS) {
            if (!is_buckling) {
                status = ccx_mass_local_mass(element, mass, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = assemble_element_stiffness(
                    mass, local_dof_count, global_dof, free_index,
                    expansions, &entries_b, &entry_count_b,
                    &entry_capacity_b, diagonal_b, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            continue;
        }
        if (info->category == CCX_CATEGORY_SPRING ||
            info->category == CCX_CATEGORY_DASHPOT) {
            double coordinates[CCX_MAX_ELEMENT_NODES][3];
            element_coordinates(model, element, coordinates);
            status = ccx_connection_stiffness(
                element, (const double (*)[3])coordinates, stiffness, error);
        } else {
            section = &model->sections[element->section_index];
            material = &model->materials[section->material_index];
            if (info->category != CCX_CATEGORY_SOLID) {
                status = analysis_resolve_element_material(
                    model, element, material, NULL, &eigen_material, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
                material = &eigen_material;
            }
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_geometry(
                    model->nodes[element->node_index[0]].xyz,
                    model->nodes[element->node_index[1]].xyz,
                    &truss_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_truss_stiffness(&truss_geometry, material,
                                                 section->area, stiffness,
                                                 error);
                }
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = build_beam_geometry(model, element, section,
                                             &beam_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_beam_stiffness(element->type, &beam_geometry,
                                                section, material, stiffness,
                                                error);
                }
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = build_shell_geometry(model, element, section,
                                              &shell_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_shell_stiffness(&shell_geometry, material,
                                                 stiffness, error);
                }
            } else {
                status = build_solid_geometry(model, element, section,
                                              &solid_geometry, error);
                if (status == CCX_OK) {
                    status = ccx_solid_stiffness(&solid_geometry, material,
                                                 stiffness, error);
                }
            }
        }
        if (status != CCX_OK) {
            goto cleanup;
        }
        status = assemble_element_stiffness(
            stiffness, local_dof_count, global_dof, free_index, expansions,
            &entries_a, &entry_count_a, &entry_capacity_a, diagonal_a, error);
        if (status != CCX_OK) {
            goto cleanup;
        }
        if (!is_buckling) {
            if (info->category == CCX_CATEGORY_TRUSS) {
                status = ccx_truss_mass(&truss_geometry, material,
                                        section->area, mass, error);
            } else if (info->category == CCX_CATEGORY_BEAM) {
                status = ccx_beam_mass(element->type, &beam_geometry, section,
                                       material, mass, error);
            } else if (info->category == CCX_CATEGORY_SHELL) {
                status = ccx_shell_mass(&shell_geometry, material, mass,
                                        error);
            } else if (info->category == CCX_CATEGORY_SOLID) {
                status = ccx_solid_mass(&solid_geometry, material, mass,
                                        error);
            } else {
                status = CCX_OK;
            }
            if (status != CCX_OK) {
                goto cleanup;
            }
            status = assemble_element_stiffness(
                mass, local_dof_count, global_dof, free_index, expansions,
                &entries_b, &entry_count_b, &entry_capacity_b, diagonal_b,
                error);
            if (status != CCX_OK) {
                goto cleanup;
            }
        }
        if (info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT) {
            if (spec->has_preload) {
                memset(geometric, 0, dof_size * sizeof(*geometric));
                if (info->category == CCX_CATEGORY_TRUSS) {
                    status = ccx_truss_geometric_stiffness(
                        &truss_geometry, pre_result.element_axial_force[i],
                        geometric, error);
                } else if (info->category == CCX_CATEGORY_BEAM) {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    status = ccx_beam_geometric_stiffness(
                        element->type, &beam_geometry, section, material,
                        &pre_result.element_stress[ip * 6], geometric, error);
                } else if (info->category == CCX_CATEGORY_SHELL) {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    point_count = pre_result.element_ip_count[i];
                    status = ccx_shell_geometric_stiffness(
                        &shell_geometry, material,
                        &pre_result.element_stress[ip * 6], point_count,
                        geometric, error);
                } else {
                    size_t ip = (size_t)pre_result.element_ip_offset[i];
                    point_count = pre_result.element_ip_count[i];
                    status = ccx_solid_geometric_stiffness(
                        &solid_geometry, &pre_result.element_stress[ip * 6],
                        point_count, geometric, error);
                }
                if (status != CCX_OK) {
                    goto cleanup;
                }
                status = assemble_element_stiffness(
                    geometric, local_dof_count, global_dof, free_index,
                    expansions, &entries_a, &entry_count_a,
                    &entry_capacity_a, diagonal_a, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
            if (is_buckling) {
                memset(geometric, 0, dof_size * sizeof(*geometric));
                if (info->category == CCX_CATEGORY_TRUSS) {
                    status = ccx_truss_geometric_stiffness(
                        &truss_geometry, ref_result.element_axial_force[i],
                        geometric, error);
                } else if (info->category == CCX_CATEGORY_BEAM) {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    status = ccx_beam_geometric_stiffness(
                        element->type, &beam_geometry, section, material,
                        &ref_result.element_stress[ip * 6], geometric, error);
                } else if (info->category == CCX_CATEGORY_SHELL) {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    point_count = ref_result.element_ip_count[i];
                    status = ccx_shell_geometric_stiffness(
                        &shell_geometry, material,
                        &ref_result.element_stress[ip * 6], point_count,
                        geometric, error);
                } else {
                    size_t ip = (size_t)ref_result.element_ip_offset[i];
                    point_count = ref_result.element_ip_count[i];
                    status = ccx_solid_geometric_stiffness(
                        &solid_geometry, &ref_result.element_stress[ip * 6],
                        point_count, geometric, error);
                }
                if (status != CCX_OK) {
                    goto cleanup;
                }
                for (a = 0; a < local_dof_count; ++a) {
                    for (b = 0; b < local_dof_count; ++b) {
                        geometric[(size_t)a * (size_t)local_dof_count +
                                  (size_t)b] =
                            -geometric[(size_t)a * (size_t)local_dof_count +
                                       (size_t)b];
                    }
                }
                status = assemble_element_stiffness(
                    geometric, local_dof_count, global_dof, free_index,
                    expansions, &entries_b, &entry_count_b,
                    &entry_capacity_b, diagonal_b, error);
                if (status != CCX_OK) {
                    goto cleanup;
                }
            }
        }
    }
    if (entry_count_a == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "特征值问题刚度矩阵为空");
        status = error->code;
        goto cleanup;
    }
    if (entry_count_b == 0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      is_buckling ? "参考载荷未产生几何刚度矩阵"
                                  : "模型质量矩阵为空");
        status = error->code;
        goto cleanup;
    }
    if (is_buckling) {
        double max_b_diagonal = 0.0;
        double regularization;

        for (i = 0; i < (size_t)free_count; ++i) {
            if (fabs(diagonal_b[i]) > max_b_diagonal) {
                max_b_diagonal = fabs(diagonal_b[i]);
            }
        }
        if (max_b_diagonal > 0.0) {
            regularization = 1.0e-12 * max_b_diagonal;
            for (i = 0; i < (size_t)free_count; ++i) {
                if (fabs(diagonal_b[i]) >
                    max_b_diagonal * 1.0e-14) {
                    continue;
                }
                if (entry_count_b == entry_capacity_b) {
                    size_t new_capacity = (entry_capacity_b == 0)
                                              ? 256
                                              : entry_capacity_b * 2;
                    CcxSolverEntry *new_entries;

                    if (new_capacity < entry_capacity_b ||
                        new_capacity > SIZE_MAX / sizeof(*entries_b)) {
                        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                      "屈曲几何刚度正则化条目过多");
                        status = error->code;
                        goto cleanup;
                    }
                    new_entries = (CcxSolverEntry *)realloc(
                        entries_b, new_capacity * sizeof(*entries_b));
                    if (new_entries == NULL) {
                        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                      "分配屈曲几何刚度正则化条目失败");
                        status = error->code;
                        goto cleanup;
                    }
                    entries_b = new_entries;
                    entry_capacity_b = new_capacity;
                }
                entries_b[entry_count_b].row = (ccx_int)i;
                entries_b[entry_count_b].col = (ccx_int)i;
                entries_b[entry_count_b].value = regularization;
                ++entry_count_b;
                diagonal_b[i] = regularization;
            }
        }
    }
    if (!is_buckling) {
        double max_mass = 0.0;
        for (i = 0; i < free_count; ++i) {
            if (fabs(diagonal_b[i]) > max_mass) {
                max_mass = fabs(diagonal_b[i]);
            }
        }
        for (i = 0; i < free_count; ++i) {
            if (fabs(diagonal_b[i]) <= max_mass * 1.0e-14) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "模态分析中存在无质量自由度");
                status = error->code;
                goto cleanup;
            }
        }
    }
    status = ccx_solver_arpack_generalized(
        (ccx_int)free_count, entries_a, entry_count_a, entries_b,
        entry_count_b, requested_eigen_count,
        is_buckling ? spec->buckle_tolerance : 1.0e-10, requested_values,
        requested_vectors, &raw_mode_count, error);
    if (status != CCX_OK) {
        goto cleanup;
    }
    for (i = 0; i < (size_t)raw_mode_count; ++i) {
        if (isfinite(requested_values[i]) && requested_values[i] > max_lambda) {
            max_lambda = requested_values[i];
        }
    }
    {
        typedef struct CcxEigenCandidate {
            double value;
            double frequency;
            ccx_int raw_index;
        } CcxEigenCandidate;
        CcxEigenCandidate *candidates;

        candidates = (CcxEigenCandidate *)calloc(
            (size_t)raw_mode_count, sizeof(*candidates));
        if (candidates == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配特征值候选数组失败");
            status = error->code;
            goto cleanup;
        }
        for (i = 0; i < (size_t)raw_mode_count; ++i) {
            double lambda = requested_values[i];
            double omega;
            double frequency;
            if (!isfinite(lambda)) {
                continue;
            }
            if (lambda < 0.0 &&
                fabs(lambda) <= 1.0e-10 * fmax(max_lambda, 1.0)) {
                lambda = 0.0;
            }
            if (is_buckling) {
                if (!(lambda > 0.0)) {
                    continue;
                }
                omega = 0.0;
                frequency = 0.0;
            } else {
                if (lambda < 0.0) {
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "模态分析得到负特征值");
                    free(candidates);
                    status = error->code;
                    goto cleanup;
                }
                omega = sqrt(lambda);
                frequency = omega / (2.0 * 3.14159265358979323846);
                if (frequency + 1.0e-12 < spec->frequency_lower ||
                    (spec->frequency_upper > 0.0 &&
                     frequency - 1.0e-12 > spec->frequency_upper)) {
                    continue;
                }
            }
            candidates[accepted].value = lambda;
            candidates[accepted].frequency = frequency;
            candidates[accepted].raw_index = (ccx_int)i;
            ++accepted;
        }
        if (accepted == 0) {
            free(candidates);
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          is_buckling ? "没有正的屈曲因子"
                                      : "指定频率范围内没有特征模态");
            status = error->code;
            goto cleanup;
        }
        for (i = 1; i < accepted; ++i) {
            CcxEigenCandidate key = candidates[i];
            j = i;
            while (j > 0 && candidates[j - 1].value > key.value) {
                candidates[j] = candidates[j - 1];
                --j;
            }
            candidates[j] = key;
        }
        final_values = (double *)calloc(accepted, sizeof(*final_values));
        final_omegas = (double *)calloc(accepted, sizeof(*final_omegas));
        final_frequencies = (double *)calloc(accepted, sizeof(*final_frequencies));
        final_mode_shapes = (double *)calloc(
            accepted * global_dof_count, sizeof(*final_mode_shapes));
        if (final_values == NULL || final_omegas == NULL ||
            final_frequencies == NULL || final_mode_shapes == NULL) {
            free(candidates);
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配模态或屈曲结果数组失败");
            status = error->code;
            goto cleanup;
        }
        if (!is_buckling) {
            normalized_vector =
                (double *)malloc(free_count * sizeof(*normalized_vector));
            if (normalized_vector == NULL) {
                free(candidates);
                ccx_error_set(error, CCX_ERR_MEMORY, 0,
                              "分配模态振型归一化数组失败");
                status = error->code;
                goto cleanup;
            }
        }
        for (i = 0; i < accepted; ++i) {
            const double *free_vector =
                &requested_vectors[(size_t)candidates[i].raw_index *
                                   free_count];
            final_values[i] = candidates[i].value;
            if (!is_buckling) {
                double norm_sq = 0.0;
                double scale;
                size_t entry_index;

                final_omegas[i] = sqrt(candidates[i].value);
                final_frequencies[i] = candidates[i].frequency;
                for (entry_index = 0; entry_index < entry_count_b;
                     ++entry_index) {
                    const CcxSolverEntry *entry = &entries_b[entry_index];
                    norm_sq += entry->value * free_vector[entry->row] *
                               free_vector[entry->col];
                }
                if (!isfinite(norm_sq) || !(norm_sq > 0.0)) {
                    free(candidates);
                    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                                  "模态振型质量归一化失败");
                    status = error->code;
                    goto cleanup;
                }
                scale = 1.0 / sqrt(norm_sq);
                for (j = 0; j < (size_t)free_count; ++j) {
                    normalized_vector[j] = free_vector[j] * scale;
                }
            }
            expand_free_vector(is_buckling ? free_vector : normalized_vector,
                               free_index, expansions, global_dof_count,
                               &final_mode_shapes[i * global_dof_count]);
        }
        free(candidates);
    }
    result->is_buckling = is_buckling;
    result->mode_count = (ccx_int)accepted;
    result->free_dof_count = (ccx_int)free_count;
    result->eigenvalues = final_values;
    result->omegas = final_omegas;
    result->frequencies = final_frequencies;
    result->mode_shapes = final_mode_shapes;
    final_values = NULL;
    final_omegas = NULL;
    final_frequencies = NULL;
    final_mode_shapes = NULL;
    status = CCX_OK;
    if (spec->has_preload) {
        result->preload_result = pre_result;
        ccx_static_result_init(&pre_result);
        result->has_preload_result = 1;
    }
    (void)node_dof_count;
    (void)requested_values;
    if (eigen_mode_results_requested(spec)) {
        status = evaluate_eigen_mode_results(model, spec, result, error);
        if (status != CCX_OK) {
            ccx_eigen_result_free(result);
        }
    }

cleanup:
    free(final_values);
    free(final_omegas);
    free(final_frequencies);
    free(final_mode_shapes);
    free(normalized_vector);
    free(requested_vectors);
    free(requested_values);
    free(geometric);
    free(mass);
    free(stiffness);
    free(entries_b);
    free(entries_a);
    free(diagonal_b);
    free(diagonal_a);
    ccx_static_result_free(&ref_result);
    ccx_static_result_free(&pre_result);
    if (expansions != NULL) {
        for (i = 0; i < global_dof_count; ++i) {
            free(expansions[i].terms);
        }
        free(expansions);
    }
    free(state);
    free(dep_equation);
    free(free_index);
    free(fixed);
    free(active);
    if (status != CCX_OK) {
        ccx_eigen_result_free(result);
    }
    return status;
}
