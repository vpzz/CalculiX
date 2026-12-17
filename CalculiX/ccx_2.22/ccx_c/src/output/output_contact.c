/*
 * 结果输出：output_contact 源文件。
 */

#include "output_internal.h"
#include "contact.h"
#include <math.h>
#include <inttypes.h>

/*
 * 判断节点是否属于指定节点集。
 * model：模型；set_name：节点集名称；node_index：节点数组索引。
 * 返回值：节点集存在且包含该节点返回 1，否则返回 0。
 */
static int contact_print_node_in_set(const CcxModel *model,
                                     const char *set_name,
                                     ccx_int node_index)
{
    ccx_int set_index;
    size_t i;

    if (set_name == NULL || set_name[0] == '\0' || node_index < 0 ||
        (size_t)node_index >= (size_t)model->node_count) {
        return 0;
    }
    set_index = ccx_model_find_node_set(model, set_name);
    if (set_index == CCX_INDEX_NONE) {
        return 0;
    }
    for (i = 0; i < (size_t)model->node_sets[set_index].count; ++i) {
        if (model->node_sets[set_index].ids[i] ==
            model->nodes[node_index].id) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断单条接触状态是否属于 *CONTACT PRINT 的 SLAVE/MASTER 面过滤范围。
 * model：模型；spec：分析请求；status：接触状态；include：输出是否包含；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，接触对索引无效返回 CCX_ERR_MODEL。
 */
int contact_print_selected(const CcxModel *model,
                           const CcxAnalysisSpec *spec,
                           const CcxContactStatus *status,
                           int *include, CcxError *error)
{
    const CcxContactPair *pair;

    *include = 0;
    if (status->pair_index < 0 ||
        status->pair_index >= model->contact_pair_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触状态引用了无效的接触对");
        return error->code;
    }
    pair = &model->contact_pairs[status->pair_index];
    if (spec->contact_print_slave[0] != '\0' &&
        !ccx_names_equal(model->surfaces[pair->slave_surface].name,
                         spec->contact_print_slave)) {
        return CCX_OK;
    }
    if (spec->contact_print_master[0] != '\0' &&
        !ccx_names_equal(model->surfaces[pair->master_surface].name,
                         spec->contact_print_master)) {
        return CCX_OK;
    }
    if (spec->contact_print_nset[0] != '\0') {
        int matched = 0;

        if (status->surface_to_surface) {
            int k;

            for (k = 0; k < status->slave_face_node_count; ++k) {
                if (contact_print_node_in_set(
                        model, spec->contact_print_nset,
                        status->slave_face_nodes[k])) {
                    matched = 1;
                    break;
                }
            }
        } else {
            matched = contact_print_node_in_set(
                model, spec->contact_print_nset, status->slave_node_index);
        }
        if (!matched) {
            return CCX_OK;
        }
    }
    *include = 1;
    return CCX_OK;
}

/*
 * 计算接触状态对应从面点（节点面为从节点，面面接触为积分点插值点）的
 * 当前整体坐标，供接触力统计与输出使用。
 * model：模型；result：静力结果（允许 displacements 为 NULL）；status：接触状态；
 * point：输出当前坐标；error：错误对象。
 * 返回值：成功返回 CCX_OK，节点或面索引无效返回 CCX_ERR_MODEL。
 */
int contact_status_slave_point(const CcxModel *model,
                               const CcxStaticResult *result,
                               const CcxContactStatus *status,
                               double point[3], CcxError *error)
{
    int component;

    if (!status->surface_to_surface) {
        ccx_int node_index = status->slave_node_index;

        if (node_index < 0 || (size_t)node_index >= (size_t)model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触状态的从节点索引越界");
            return error->code;
        }
        for (component = 0; component < 3; ++component) {
            double value = model->nodes[node_index].xyz[component];

            if (result->displacements != NULL) {
                value += result->displacements[node_index * 3 + component];
            }
            point[component] = value;
        }
        return CCX_OK;
    }
    for (component = 0; component < 3; ++component) {
        point[component] = 0.0;
    }
    if (status->slave_face_node_count <= 0 ||
        status->slave_face_node_count > CCX_CONTACT_MAX_FACE_NODES) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "面面接触状态的从面节点数量无效");
        return error->code;
    }
    {
        int k;

        for (k = 0; k < status->slave_face_node_count; ++k) {
            ccx_int node_index = status->slave_face_nodes[k];
            double weight = status->slave_face_weights[k];

            if (node_index < 0 ||
                (size_t)node_index >= (size_t)model->node_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "面面接触状态的从面节点索引越界");
                return error->code;
            }
            for (component = 0; component < 3; ++component) {
                double value = model->nodes[node_index].xyz[component];

                if (result->displacements != NULL) {
                    value +=
                        result->displacements[node_index * 3 + component];
                }
                point[component] += weight * value;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算经过 SLAVE/MASTER 面过滤后的全部从节点接触弹簧能量之和。
 * model：模型；spec：分析请求；result：静力结果；total：输出总能量，
 * 无匹配状态时为 0；error：错误对象。
 * 返回值：成功返回 CCX_OK，接触对索引无效或状态引用错误返回相应错误码。
 */
static int contact_print_total_energy(const CcxModel *model,
                                      const CcxAnalysisSpec *spec,
                                      const CcxStaticResult *result,
                                      double *total, CcxError *error)
{
    ccx_int i;

    *total = 0.0;
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *contact = &result->contact_statuses[i];
        int include = 0;
        int status;

        status = contact_print_selected(model, spec, contact, &include,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        if (include) {
            *total += contact->contact_energy;
        }
    }
    return CCX_OK;
}

/*
 * 按旧程序统计块格式写出六个实数分量行。
 * file：输出文件；values：至少包含 count 个数值的数组；count：分量数
 * （期望 3 或 6）；error：错误对象。
 * 返回值：成功返回 CCX_OK，写入失败返回 CCX_ERR_IO。
 */
static int contact_write_values(FILE *file, const double values[6],
                                int count, CcxError *error)
{
    int a;

    if (count == 3) {
        if (write_text(file,
                       "   %13.6E %13.6E %13.6E\n", values[0],
                       values[1], values[2]) == EOF) {
            goto failure;
        }
        return CCX_OK;
    }
    if (write_text(file, "  ") == EOF) {
        goto failure;
    }
    for (a = 0; a < count; ++a) {
        if (write_text(file, " %13.6E", values[a]) == EOF) {
            goto failure;
        }
    }
    if (write_text(file, "\n") == EOF) {
        goto failure;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 接触统计数值失败");
    return error->code;
}

/*
 * 写出 *CONTACT PRINT 的 CELS 接触弹簧能量逐从节点块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。每行给出从节点号和该节点接触弹簧能量，未激活节点
 * 能量为零；按 SLAVE/MASTER 面过滤；无匹配状态时仅输出标题。当
 * TOTALS=ONLY（contact_print_totals==2）时不写逐节点标题和数据行。
 * 返回值：成功返回 CCX_OK，接触对无效或写入失败返回相应错误码。
 */
static int write_dat_contact_cels(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int i;
    int has_node = 0;
    int has_surface = 0;

    if (spec->contact_print_totals == 2) {
        return CCX_OK;
    }
    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *contact = &result->contact_statuses[i];
        int include = 0;
        int status = contact_print_selected(model, spec, contact, &include,
                                            error);

        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (contact->surface_to_surface) {
            has_surface = 1;
        } else {
            has_node = 1;
        }
    }
    if (has_node) {
        if (write_text(file,
                       "\n contact spring energy (slave node,energy) for all "
                       "contact elements and time %14.7E\n\n",
                       spec->step_time) == EOF) {
            goto failure;
        }
        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;
            int status;

            if (contact->surface_to_surface) {
                continue;
            }
            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (write_text(file,
                           "%10" PRId64 " %13.6E\n",
                           model->nodes[contact->slave_node_index].id,
                           contact->contact_energy) == EOF) {
                goto failure;
            }
        }
    }
    if (has_surface) {
        if (write_text(file,
                       "\n contact spring energy (slave element+face,energy) "
                       "for all contact elements and time %14.7E\n\n",
                       spec->step_time) == EOF) {
            goto failure;
        }
        for (i = 0; i < result->contact_status_count; ++i) {
            const CcxContactStatus *contact = &result->contact_statuses[i];
            int include = 0;
            int status;

            if (!contact->surface_to_surface) {
                continue;
            }
            status = contact_print_selected(model, spec, contact, &include,
                                            error);
            if (status != CCX_OK) {
                return status;
            }
            if (!include) {
                continue;
            }
            if (contact->slave_element_index < 0 ||
                (size_t)contact->slave_element_index >=
                    (size_t)model->element_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "面面接触状态引用了无效的从面单元");
                return error->code;
            }
            if (write_text(file, "%10" PRId64 " %10d %13.6E\n",
                           model->elements[contact->slave_element_index].id,
                           contact->slave_face,
                           contact->contact_energy) == EOF) {
                goto failure;
            }
        }
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 接触弹簧能量块失败");
    return error->code;
}

/*
 * 写出 *CONTACT PRINT 的总接触弹簧能量块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。仅在 TOTALS=YES（1）或 TOTALS=ONLY（2）时写出；
 * 总能量为经过 SLAVE/MASTER 面过滤后全部从节点接触能之和，无匹配状态
 * 时为有限零值。标题和数值格式与旧程序 write(5,125)/write(5,'(6x,1p,1x,e13.6)')
 * 对齐：标题行 ` total contact spring energy for time %14.7E`，数值行
 * 7 个空格后接 `%13.6E`。
 * 返回值：成功返回 CCX_OK，接触对无效或写入失败返回相应错误码。
 */
static int write_dat_contact_total_energy(const CcxModel *model,
                                          const CcxAnalysisSpec *spec,
                                          const CcxStaticResult *result,
                                          FILE *file, CcxError *error)
{
    double total;
    int status;

    if (spec->contact_print_totals == 0) {
        return CCX_OK;
    }
    status = contact_print_total_energy(model, spec, result, &total, error);
    if (status != CCX_OK) {
        return status;
    }
    if (write_text(file,
                   "\n total contact spring energy for time %14.7E\n\n",
                   spec->step_time) == EOF ||
        write_text(file, "       %13.6E\n", total) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 总接触弹簧能量块失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 *CONTACT PRINT 的 CNUM 接触单元数量块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。数量为经过 SLAVE/MASTER 面过滤后的接触状态记录数
 * （每个普通接触对从节点对应一个接触单元记录，含未激活状态，TIED
 * 接触对不生成普通接触状态记录因而不计入）。
 * 返回值：成功返回 CCX_OK，接触对无效或写入失败返回相应错误码。
 */
static int write_dat_contact_cnum(const CcxModel *model,
                                  const CcxAnalysisSpec *spec,
                                  const CcxStaticResult *result, FILE *file,
                                  CcxError *error)
{
    ccx_int i;
    ccx_int count = 0;

    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *contact = &result->contact_statuses[i];
        int include = 0;
        int status;

        status = contact_print_selected(model, spec, contact, &include,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        if (include) {
            if (!contact->surface_to_surface || contact->active) {
                ++count;
            }
        }
    }
    if (write_text(file,
                   "\n total number of contact elements for time %14.7E\n\n",
                   spec->step_time) == EOF ||
        write_text(file, "       %10" PRId64 "\n", count) == EOF) {
        ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 接触单元数量块失败");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 写出 *CONTACT PRINT 的 CF/CFN/CFS 接触表面力统计块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * kind：0 总接触力 CF，1 法向接触力 CFN，2 切向接触力 CFS；
 * error：错误对象。
 * 统计对象为经过 SLAVE/MASTER 面过滤的全部从节点接触状态：
 * 从节点接触力向量 dF = A_slave * (pressure*normal + traction)
 * （CFN 仅取 pressure*normal，CFS 仅取 traction），其中 normal 为主面
 * 朝外单位法向、traction 为物理切向接触应力，力和力矩与既有接触力
 * 装配/反力符号一致；以当前变形后从节点坐标计算对坐标原点的力矩，
 * 重心与平均法向取平均法向为 -normal（使法向力正值为拉伸、压缩为负，
 * 与旧程序约定一致）；无匹配状态时面积和力统计输出零并避免除零。
 * 返回值：成功返回 CCX_OK，接触对无效或写入失败返回相应错误码。
 */
static int write_dat_contact_forces(const CcxModel *model,
                                    const CcxAnalysisSpec *spec,
                                    const CcxStaticResult *result,
                                    FILE *file, int kind, CcxError *error)
{
    const char *slave_name =
        spec->contact_print_slave[0] != '\0' ? spec->contact_print_slave
                                             : "all";
    const char *master_name =
        spec->contact_print_master[0] != '\0' ? spec->contact_print_master
                                              : "all";
    const char *force_header;
    double force[3] = {0.0, 0.0, 0.0};
    double moment_origin[3] = {0.0, 0.0, 0.0};
    double center[3] = {0.0, 0.0, 0.0};
    double mean_normal[3] = {0.0, 0.0, 0.0};
    double area = 0.0;
    double normal_force;
    double shear_force;
    double residual_shear[3];
    double moment_center[3];
    double six[6];
    double three[3];
    ccx_int i;

    for (i = 0; i < result->contact_status_count; ++i) {
        const CcxContactStatus *contact = &result->contact_statuses[i];
        double coords[3];
        double df[3];
        double a;
        int include = 0;
        int component;
        int status;

        status = contact_print_selected(model, spec, contact, &include,
                                        error);
        if (status != CCX_OK) {
            return status;
        }
        if (!include) {
            continue;
        }
        if (contact->surface_to_surface && !contact->active) {
            continue;
        }
        a = contact->slave_area;
        if (!isfinite(a) || a < 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触状态从节点代表面积无效");
            return error->code;
        }
        {
            int point_status = contact_status_slave_point(
                model, result, contact, coords, error);

            if (point_status != CCX_OK) {
                return point_status;
            }
        }
        for (component = 0; component < 3; ++component) {
            df[component] = 0.0;
        }
        if (contact->active) {
            if (kind == 0) {
                for (component = 0; component < 3; ++component) {
                    df[component] =
                        a * (contact->pressure * contact->normal[component] +
                             contact->traction[component]);
                }
            } else if (kind == 1) {
                for (component = 0; component < 3; ++component) {
                    df[component] =
                        a * contact->pressure * contact->normal[component];
                }
            } else {
                for (component = 0; component < 3; ++component) {
                    df[component] = a * contact->traction[component];
                }
            }
        }
        for (component = 0; component < 3; ++component) {
            force[component] += df[component];
            center[component] += coords[component] * a;
            mean_normal[component] -= contact->normal[component] * a;
        }
        moment_origin[0] += coords[1] * df[2] - coords[2] * df[1];
        moment_origin[1] += coords[2] * df[0] - coords[0] * df[2];
        moment_origin[2] += coords[0] * df[1] - coords[1] * df[0];
        area += a;
    }
    if (area > 0.0) {
        for (i = 0; i < 3; ++i) {
            center[i] /= area;
            mean_normal[i] /= area;
        }
    } else {
        for (i = 0; i < 3; ++i) {
            center[i] = 0.0;
            mean_normal[i] = 0.0;
        }
    }
    normal_force = force[0] * mean_normal[0] +
                   force[1] * mean_normal[1] +
                   force[2] * mean_normal[2];
    for (i = 0; i < 3; ++i) {
        residual_shear[i] = force[i] - normal_force * mean_normal[i];
    }
    shear_force = sqrt(residual_shear[0] * residual_shear[0] +
                       residual_shear[1] * residual_shear[1] +
                       residual_shear[2] * residual_shear[2]);
    moment_center[0] = moment_origin[0] -
                       (center[1] * force[2] - center[2] * force[1]);
    moment_center[1] = moment_origin[1] -
                       (center[2] * force[0] - center[0] * force[2]);
    moment_center[2] = moment_origin[2] -
                       (center[0] * force[1] - center[1] * force[0]);
    if (kind == 0) {
        force_header =
            "   total surface force (fx,fy,fz) and moment about the origin "
            "(mx,my,mz)";
    } else if (kind == 1) {
        force_header =
            "   total normal surface force (fx,fy,fz) and its moment about "
            "the origin (mx,my,mz)";
    } else {
        force_header =
            "   total shear surface force (fx,fy,fz) and its moment about "
            "the origin (mx,my,mz)";
    }
    if (write_text(file,
                   "\n statistics for slave set %s, master set %s and time "
                   "%14.7E\n",
                   slave_name, master_name, spec->step_time) == EOF) {
        goto failure;
    }
    if (write_text(file, "\n%s\n\n", force_header) == EOF) {
        goto failure;
    }
    six[0] = force[0];
    six[1] = force[1];
    six[2] = force[2];
    six[3] = moment_origin[0];
    six[4] = moment_origin[1];
    six[5] = moment_origin[2];
    if (contact_write_values(file, six, 6, error) != CCX_OK) {
        return error->code;
    }
    if (write_text(file,
                   "\n   center of gravity and mean normal\n\n") == EOF) {
        goto failure;
    }
    six[0] = center[0];
    six[1] = center[1];
    six[2] = center[2];
    six[3] = mean_normal[0];
    six[4] = mean_normal[1];
    six[5] = mean_normal[2];
    if (contact_write_values(file, six, 6, error) != CCX_OK) {
        return error->code;
    }
    if (write_text(file,
                   "\n   moment about the center of gravity(mx,my,mz)\n\n")
        == EOF) {
        goto failure;
    }
    three[0] = moment_center[0];
    three[1] = moment_center[1];
    three[2] = moment_center[2];
    six[0] = three[0];
    six[1] = three[1];
    six[2] = three[2];
    if (contact_write_values(file, six, 3, error) != CCX_OK) {
        return error->code;
    }
    if (write_text(file,
                   "\n   area,  normal force (+ = tension) and shear force "
                   "(size)\n\n") == EOF) {
        goto failure;
    }
    six[0] = area;
    six[1] = normal_force;
    six[2] = shear_force;
    if (contact_write_values(file, six, 3, error) != CCX_OK) {
        return error->code;
    }
    return CCX_OK;

failure:
    ccx_error_set(error, CCX_ERR_IO, 0, "写入 .dat 接触力统计块失败");
    return error->code;
}

/*
 * 按固定顺序写出 *CONTACT PRINT 新增的 CELS（含可选总能量块）、CNUM、
 * CF、CFN、CFS 块。
 * model：模型；spec：分析请求；result：静力结果；file：输出文件；
 * error：错误对象。各块仅在其请求标志置位时写出，块顺序固定为
 * CELS 逐从节点块（TOTALS=ONLY 时省略）、总接触能块（TOTALS=YES/ONLY
 * 时）、CNUM、CF、CFN、CFS，位于既有 CDIS/CSTR 块之后；CNUM/CF/CFN/CFS
 * 为总量统计块，不受 TOTALS=ONLY 抑制。
 * 返回值：成功返回 CCX_OK，否则返回相应错误码。
 */
int write_dat_contact_extended(const CcxModel *model,
                               const CcxAnalysisSpec *spec,
                               const CcxStaticResult *result, FILE *file,
                               CcxError *error)
{
    int status;

    if (spec->contact_print_cels) {
        status = write_dat_contact_cels(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
        status = write_dat_contact_total_energy(model, spec, result, file,
                                                error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->contact_print_cnum) {
        status = write_dat_contact_cnum(model, spec, result, file, error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->contact_print_cf) {
        status = write_dat_contact_forces(model, spec, result, file, 0,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->contact_print_cfn) {
        status = write_dat_contact_forces(model, spec, result, file, 1,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (spec->contact_print_cfs) {
        status = write_dat_contact_forces(model, spec, result, file, 2,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}
