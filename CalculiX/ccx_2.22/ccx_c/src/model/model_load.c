/*
 * 模型数据：model_load 源文件。
 */

#include "model_internal.h"

/*
 * 校验载荷工况编号。
 * load_case：载荷工况，0 表示缺省实部，1 为实部，2 为稳态频响虚部；
 * error：错误对象。
 * 返回值：有效返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
static int validate_load_case(int load_case, CcxError *error)
{
    if (load_case != 0 && load_case != 1 && load_case != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "载荷工况 LOAD CASE 必须为 1 或 2");
        return error->code;
    }
    return CCX_OK;
}

/*
 * 查找指定名称的振幅曲线。
 * model：模型；name：振幅名称，不区分大小写。
 * 返回值：找到返回从 0 开始的索引，找不到返回 CCX_INDEX_NONE。
 */
ccx_int ccx_model_find_amplitude(const CcxModel *model, const char *name)
{
    ccx_int i;

    for (i = 0; i < model->amplitude_count; ++i) {
        if (ccx_names_equal(model->amplitudes[i].name, name)) {
            return i;
        }
    }
    return CCX_INDEX_NONE;
}

/*
 * 向模型添加一条空振幅曲线。
 * model：模型；name：振幅名称；amplitude_index：输出曲线索引；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_amplitude(CcxModel *model, const char *name,
                            ccx_int *amplitude_index, CcxError *error)
{
    int status;
    CcxAmplitude *amplitude;

    if (name == NULL || strlen(name) == 0 || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "振幅名称长度无效");
        return error->code;
    }
    if (ccx_model_find_amplitude(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "振幅重复定义：%s", name);
        return error->code;
    }
    status = reserve_array((void **)&model->amplitudes,
                           &model->amplitude_capacity,
                           (size_t)model->amplitude_count + 1,
                           sizeof(*model->amplitudes), "振幅数组", error);
    if (status != CCX_OK) {
        return status;
    }
    amplitude = &model->amplitudes[model->amplitude_count];
    memset(amplitude, 0, sizeof(*amplitude));
    snprintf(amplitude->name, sizeof(amplitude->name), "%s", name);
    *amplitude_index = model->amplitude_count++;
    return CCX_OK;
}

/*
 * 向振幅曲线追加一个时间-比例数据点。
 * model：模型；amplitude_index：振幅索引；time：分析步时间；
 * value：载荷比例；error：错误对象。
 * 返回值：成功返回 CCX_OK，索引、时间顺序或数值无效返回相应错误码。
 */
int ccx_model_add_amplitude_point(CcxModel *model, ccx_int amplitude_index,
                                  double time, double value, CcxError *error)
{
    CcxAmplitude *amplitude;
    CcxAmplitudePoint *points;
    size_t new_capacity;
    CcxAmplitudePoint *point;

    if (amplitude_index < 0 || amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "振幅引用了不存在的曲线");
        return error->code;
    }
    amplitude = &model->amplitudes[amplitude_index];
    if (!isfinite(time) || !isfinite(value) || time < 0.0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*AMPLITUDE 数据必须为非负时间对应的有限数：%s",
                      amplitude->name);
        return error->code;
    }
    if (amplitude->point_count > 0 &&
        !(time > amplitude->points[amplitude->point_count - 1].time)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*AMPLITUDE 时间必须严格递增：%s", amplitude->name);
        return error->code;
    }
    if ((size_t)amplitude->point_count == amplitude->point_capacity) {
        new_capacity = (amplitude->point_capacity == 0)
                           ? 8
                           : amplitude->point_capacity * 2;
        if (new_capacity < amplitude->point_capacity ||
            new_capacity > SIZE_MAX / sizeof(*points)) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "振幅数据点过多");
            return error->code;
        }
        points = (CcxAmplitudePoint *)realloc(
            amplitude->points, new_capacity * sizeof(*points));
        if (points == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配振幅数据点失败");
            return error->code;
        }
        amplitude->points = points;
        amplitude->point_capacity = new_capacity;
    }
    point = &amplitude->points[amplitude->point_count++];
    point->time = time;
    point->value = value;
    return CCX_OK;
}

/*
 * 计算振幅曲线在给定分析步时间的载荷比例因子。
 * model：模型；amplitude_index：振幅索引；time：分析步时间。
 * 返回值：曲线范围内按相邻点线性插值；早于首点或晚于末点时分别取
 * 首点或末点值；索引或曲线无效返回 0。
 */
double ccx_model_amplitude_value(const CcxModel *model,
                                 ccx_int amplitude_index, double time)
{
    return ccx_model_amplitude_value_time(model, amplitude_index, time, 0.0);
}

/*
 * 计算振幅曲线在给定分析步时间或总时间处的载荷比例因子。
 * model：模型；amplitude_index：振幅索引；step_time：当前分析步时间；
 * total_offset：总时间中此前分析步的累计时间。
 * 返回值：曲线标记为 TIME=TOTAL TIME 时按 step_time+total_offset 求值，
 * 否则按 step_time 求值；早于首点或晚于末点取端点值，无效索引返回 0。
 */
double ccx_model_amplitude_value_time(const CcxModel *model,
                                      ccx_int amplitude_index,
                                      double step_time, double total_offset)
{
    const CcxAmplitude *amplitude;
    const CcxAmplitudePoint *left;
    const CcxAmplitudePoint *right;
    ccx_int i;
    double time;

    if (model == NULL || amplitude_index < 0 ||
        amplitude_index >= model->amplitude_count) {
        return 0.0;
    }
    amplitude = &model->amplitudes[amplitude_index];
    time = amplitude->total_time ? (step_time + total_offset) : step_time;
    if (amplitude->point_count == 0) {
        return 0.0;
    }
    if (time <= amplitude->points[0].time) {
        return amplitude->points[0].value;
    }
    if (time >= amplitude->points[amplitude->point_count - 1].time) {
        return amplitude->points[amplitude->point_count - 1].value;
    }
    for (i = 0; i + 1 < amplitude->point_count; ++i) {
        left = &amplitude->points[i];
        right = &amplitude->points[i + 1];
        if (time <= right->time) {
            double fraction = (time - left->time) /
                              (right->time - left->time);
            return left->value + fraction * (right->value - left->value);
        }
    }
    return amplitude->points[amplitude->point_count - 1].value;
}

/*
 * 为节点添加自由度约束并保存指定位移值和可选振幅索引；同一节点自由度在
 * 后续分析步再次给出 *BOUNDARY 时按旧程序覆盖语义更新指定位移值和振幅。
 * model：模型；node_index：节点的 0 基索引；first_dof、last_dof：起止自由度数，
 * 范围为 1 到 6；value：指定位移值；amplitude_index：振幅曲线索引，-1 表示无振幅；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
/*
 * 添加或按允许更新语义修改节点自由度约束。
 * model：模型；node_index：节点索引；first_dof、last_dof：起止自由度；
 * value：指定位移；amplitude_index：振幅索引；allow_update：1 表示同一节点
 * 自由度的后续 *BOUNDARY 覆盖原值，0 表示重叠重复约束报错；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
/*
 * 添加或更新节点自由度约束，并按 fixed 参数设置或清除 *BOUNDARY,FIXED
 * 标记位；固定标记在求解分析步开始时按上一步末位移解析为数值指定位移。
 * model：模型；node_index：节点索引；first_dof、last_dof：起止自由度；
 * value：指定位移；amplitude_index：振幅索引；allow_update：1 表示允许
 * 后续步覆盖；fixed：1 表示该自由度由 FIXED 固定于上一步末位移；error：
 * 错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_update_constraint_fixed(CcxModel *model, ccx_int node_index,
                                      int first_dof, int last_dof,
                                      double value,
                                      ccx_int amplitude_index,
                                      int allow_update, int fixed,
                                      CcxError *error)
{
    unsigned int mask = 0;
    unsigned int fixed_bits = 0;
    int dof;
    int status;
    size_t i;
    int slot;
    CcxConstraint *constraint;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "约束引用了不存在的节点");
        return error->code;
    }
    if (first_dof < 1 || first_dof > 6 || last_dof < first_dof || last_dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "约束自由度范围必须位于 1 到 6");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "指定位移值必须为有限数");
        return error->code;
    }
    if (amplitude_index < -1 || amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "边界约束振幅索引无效");
        return error->code;
    }
    for (dof = first_dof; dof <= last_dof; ++dof) {
        mask |= 1U << (unsigned int)(dof - 1);
    }
    fixed_bits = fixed ? mask : 0U;
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        if (model->constraints[i].node_index == node_index) {
            if (allow_update) {
                model->constraints[i].dof_mask |= mask;
                model->constraints[i].fixed_mask =
                    (model->constraints[i].fixed_mask & ~mask) | fixed_bits;
                for (dof = first_dof; dof <= last_dof; ++dof) {
                    slot = dof - 1;
                    model->constraints[i].prescribed[slot] = value;
                    model->constraints[i].amplitude_index[slot] =
                        amplitude_index;
                }
                return CCX_OK;
            }
            if ((model->constraints[i].dof_mask & mask) != 0) {
                if ((model->constraints[i].dof_mask & mask) == mask) {
                    int identical = 1;
                    for (dof = first_dof; dof <= last_dof; ++dof) {
                        slot = dof - 1;
                        if (model->constraints[i].prescribed[slot] != value ||
                            model->constraints[i].amplitude_index[slot] !=
                                amplitude_index ||
                            (((model->constraints[i].fixed_mask >>
                               (unsigned int)slot) & 1U) !=
                             (fixed ? 1U : 0U))) {
                            identical = 0;
                        }
                    }
                    if (identical) {
                        return CCX_OK;
                    }
                }
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "节点约束重复定义：%" PRId64,
                              model->nodes[node_index].id);
                return error->code;
            }
            model->constraints[i].dof_mask |= mask;
            model->constraints[i].fixed_mask =
                (model->constraints[i].fixed_mask & ~mask) | fixed_bits;
            for (dof = first_dof; dof <= last_dof; ++dof) {
                slot = dof - 1;
                model->constraints[i].prescribed[slot] = value;
                model->constraints[i].amplitude_index[slot] = amplitude_index;
            }
            return CCX_OK;
        }
    }
    status = reserve_array((void **)&model->constraints, &model->constraint_capacity,
                           model->constraint_count + 1, sizeof(*model->constraints),
                           "约束数组", error);
    if (status != CCX_OK) {
        return status;
    }
    constraint = &model->constraints[model->constraint_count++];
    constraint->node_index = node_index;
    constraint->dof_mask = mask;
    constraint->fixed_mask = fixed_bits;
    for (slot = 0; slot < 6; ++slot) {
        constraint->prescribed[slot] = 0.0;
        constraint->amplitude_index[slot] = -1;
    }
    for (dof = first_dof; dof <= last_dof; ++dof) {
        slot = dof - 1;
        constraint->prescribed[slot] = value;
        constraint->amplitude_index[slot] = amplitude_index;
    }
    return CCX_OK;
}

/*
 * 为节点添加或更新普通位移约束（不带 *BOUNDARY,FIXED 标记）。
 * model：模型；node_index：节点索引；first_dof、last_dof：起止自由度；
 * value：指定位移；amplitude_index：振幅索引；allow_update：1 表示后续步
 * 允许覆盖；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_update_constraint(CcxModel *model, ccx_int node_index,
                                int first_dof, int last_dof, double value,
                                ccx_int amplitude_index, int allow_update,
                                CcxError *error)
{
    return ccx_model_update_constraint_fixed(
        model, node_index, first_dof, last_dof, value, amplitude_index,
        allow_update, 0, error);
}

/*
 * 为节点添加自由度约束；模型定义阶段的重复约束保持明确报错。
 */
int ccx_model_add_constraint(CcxModel *model, ccx_int node_index, int first_dof,
                             int last_dof, double value,
                             ccx_int amplitude_index, CcxError *error)
{
    return ccx_model_update_constraint(model, node_index, first_dof,
                                       last_dof, value, amplitude_index, 0,
                                       error);
}

/*
 * 判断模型是否存在非零指定位移约束。
 * model：模型对象。
 * 返回值：存在任意非零指定位移返回 1，否则返回 0。
 */
int ccx_model_has_nonzero_constraint(const CcxModel *model)
{
    size_t i;
    int dof;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        for (dof = 0; dof < 6; ++dof) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)dof)) != 0 &&
                model->constraints[i].prescribed[dof] != 0.0) {
                return 1;
            }
        }
    }
    return 0;
}

/*
 * 查询节点指定自由度是否受位移约束并返回指定位移值与振幅索引。
 * model：模型；node_index：节点数组索引；dof：自由度 1 到 6；
 * prescribed_value：找到约束时写入指定位移值；amplitude_index：找到约束时写入
 * 振幅索引（-1 表示无振幅）。
 * 返回值：找到该自由度约束返回 1，否则返回 0。
 */
int ccx_model_constraint_value(const CcxModel *model, ccx_int node_index,
                               int dof, double *prescribed_value,
                               ccx_int *amplitude_index)
{
    size_t i;

    if (model == NULL || node_index < 0 || node_index >= model->node_count ||
        dof < 1 || dof > 6) {
        return 0;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];

        if (constraint->node_index == node_index &&
            (constraint->dof_mask & (1U << (unsigned int)(dof - 1))) != 0) {
            if (prescribed_value != NULL) {
                *prescribed_value = constraint->prescribed[dof - 1];
            }
            if (amplitude_index != NULL) {
                *amplitude_index = constraint->amplitude_index[dof - 1];
            }
            return 1;
        }
    }
    return 0;
}

/*
 * 清除模型中的全部位移约束并释放约束数组，用于 *BOUNDARY,OP=NEW。
 * model：模型对象，允许为 NULL；调用后约束数量与容量均为 0。
 */
void ccx_model_clear_constraints(CcxModel *model)
{
    if (model == NULL) {
        return;
    }
    free(model->constraints);
    model->constraints = NULL;
    model->constraint_count = 0;
    model->constraint_capacity = 0;
}

/*
 * 深拷贝模型的位移约束数组，用于预载静力步约束快照。
 * model：源模型；out_constraints：输出约束数组地址，成功时由调用方拥有；
 * out_count：输出约束数量地址；error：错误对象。
 * 返回值：成功返回 CCX_OK，参数无效或内存不足返回相应错误码；
 * 失败时不保留部分分配。
 */
int ccx_model_copy_constraints(const CcxModel *model,
                               CcxConstraint **out_constraints,
                               ccx_int *out_count, CcxError *error)
{
    CcxConstraint *copy;

    if (model == NULL || out_constraints == NULL || out_count == NULL ||
        error == NULL) {
        if (error != NULL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "拷贝位移约束参数无效");
            return error->code;
        }
        return CCX_ERR_INPUT;
    }
    *out_constraints = NULL;
    *out_count = 0;
    if (model->constraint_count <= 0) {
        return CCX_OK;
    }
    if (model->constraints == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "位移约束数组结构无效");
        return error->code;
    }
    if ((size_t)model->constraint_count >
        SIZE_MAX / sizeof(*copy)) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "位移约束数量过多");
        return error->code;
    }
    copy = (CcxConstraint *)malloc((size_t)model->constraint_count *
                                   sizeof(*copy));
    if (copy == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配预载位移约束快照失败");
        return error->code;
    }
    memcpy(copy, model->constraints,
           (size_t)model->constraint_count * sizeof(*copy));
    *out_constraints = copy;
    *out_count = model->constraint_count;
    return CCX_OK;
}

/*
 * 释放位移约束快照数组。
 * constraints：快照数组，允许为 NULL。
 */
void ccx_model_free_constraint_snapshot(CcxConstraint *constraints)
{
    free(constraints);
}

/*
 * 向模型加入一条带载荷工况的集中力记录，校验节点索引、自由度、数值
 * 有限性和载荷工况。
 * model：模型；node_index：节点的 0 基索引；dof：自由度方向 1 到 6；
 * value：集中力值；load_case：载荷工况（0 缺省实部，1 实部，2 虚部）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_load_case(CcxModel *model, ccx_int node_index, int dof,
                            double value, int load_case, CcxError *error)
{
    int status;
    CcxLoad *load;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "集中力引用了不存在的节点");
        return error->code;
    }
    if (dof < 1 || dof > 6) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "集中载荷自由度必须为 1 到 6");
        return error->code;
    }
    if (!isfinite(value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "集中力数值必须为有限数");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->loads, &model->load_capacity,
                           model->load_count + 1, sizeof(*model->loads),
                           "集中力数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->loads[model->load_count++];
    load->node_index = node_index;
    load->dof = dof;
    load->value = value;
    load->amplitude_index = -1;
    load->load_case = load_case;
    return CCX_OK;
}

/*
 * 向模型加入一条集中力记录，保留原有缺省实部载荷工况接口。
 * model：模型；node_index：节点的 0 基索引；dof：自由度方向 1 到 6；
 * value：集中力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_load(CcxModel *model, ccx_int node_index, int dof, double value,
                       CcxError *error)
{
    return ccx_model_add_load_case(model, node_index, dof, value, 0, error);
}

/*
 * 为指定实体单元添加一个带载荷工况的边或面压力载荷记录。
 * model：模型；element：模型内单元指针；face：边或面编号，从 1 开始；
 * pressure：压力值；load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_pressure_case(CcxModel *model, const CcxElement *element,
                                int face, double pressure, int load_case,
                                CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "压力载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->dimension < 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "压力标签施加到了非实体单元");
        return error->code;
    }
    if (face < 1 || face > info->face_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "单元 %" PRId64 " 的压力面编号超出范围：%d",
                      element->id, face);
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "压力值必须为有限数");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_PRESSURE;
    load->element_index = element_index;
    load->face = face;
    load->magnitude = pressure;
    load->amplitude_index = -1;
    load->load_case = load_case;
    load->pressure_node_index = -1;
    return CCX_OK;
}

/*
 * 为指定实体单元添加边或面压力载荷记录，保留原有缺省实部工况接口。
 * model：模型；element：模型内单元指针；face：边或面编号，从 1 开始；
 * pressure：压力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_pressure(CcxModel *model, const CcxElement *element,
                           int face, double pressure, CcxError *error)
{
    return ccx_model_add_pressure_case(model, element, face, pressure, 0,
                                       error);
}

/*
 * 为指定实体单元添加带载荷工况的重力体力记录，方向向量会被归一化。
 * model：模型；element：模型内单元指针；magnitude：重力加速度幅值；
 * direction：三个方向分量；load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_gravity_case(CcxModel *model, const CcxElement *element,
                               double magnitude, const double direction[3],
                               int load_case, CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    double norm;
    int status;
    int i;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "重力载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL ||
        (info->category != CCX_CATEGORY_SOLID &&
         info->category != CCX_CATEGORY_BEAM &&
         info->category != CCX_CATEGORY_SHELL &&
         info->category != CCX_CATEGORY_MASS &&
         info->category != CCX_CATEGORY_MEMBRANE &&
         !(info->category == CCX_CATEGORY_TRUSS &&
           element->type == CCX_ELEMENT_T3D3))) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "GRAV 体力只作用于实体、梁、壳、薄膜、T3D3 二次桁架和 "
                      "MASS 点质量单元");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "重力幅值必须为有限数");
        return error->code;
    }
    norm = 0.0;
    for (i = 0; i < 3; ++i) {
        if (!isfinite(direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "重力方向分量必须为有限数");
            return error->code;
        }
        norm += direction[i] * direction[i];
    }
    norm = sqrt(norm);
    if (!(norm > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "重力方向向量长度必须为正");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_GRAVITY;
    load->element_index = element_index;
    load->magnitude = magnitude;
    for (i = 0; i < 3; ++i) {
        load->direction[i] = direction[i] / norm;
    }
    load->amplitude_index = -1;
    load->load_case = load_case;
    load->pressure_node_index = -1;
    return CCX_OK;
}

/*
 * 为指定单元添加重力体力记录，保留原有缺省实部工况接口。
 * model：模型；element：模型内单元指针；magnitude：重力加速度幅值；
 * direction：三个方向分量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_gravity(CcxModel *model, const CcxElement *element,
                          double magnitude, const double direction[3],
                          CcxError *error)
{
    return ccx_model_add_gravity_case(model, element, magnitude, direction, 0,
                                      error);
}

/*
 * 为指定单元添加带载荷工况的离心体力载荷记录，保存角速度平方、轴上
 * 参考点和归一化轴向。
 * model：模型；element：模型内单元指针；omega_squared：角速度平方 ω²；
 * center：旋转轴上的参考点 (x0,y0,z0)；axis：旋转轴方向向量，函数内部归一化；
 * load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK；ω²、轴上点、轴向、单元类型、密度或重复载荷无效时
 * 返回相应错误码。平面单元要求轴平行全局 z 轴，轴对称单元要求轴平行全局 y 轴
 * 且轴上点的 x 分量为零；同一单元只允许一个 CENTRIF 记录。
 */
int ccx_model_add_centrifugal_case(CcxModel *model,
                                   const CcxElement *element,
                                   double omega_squared,
                                   const double center[3],
                                   const double axis[3], int load_case,
                                   CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    double norm;
    double normalized[3];
    int status;
    int i;
    CcxDistributedLoad *load;
    const CcxSection *section;
    const CcxMaterial *material;
    ccx_int j;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL ||
        (info->category != CCX_CATEGORY_SOLID &&
         info->category != CCX_CATEGORY_TRUSS &&
         info->category != CCX_CATEGORY_BEAM &&
         info->category != CCX_CATEGORY_SHELL &&
         info->category != CCX_CATEGORY_MASS &&
         info->category != CCX_CATEGORY_MEMBRANE)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "CENTRIF 离心载荷只作用于实体、桁架、梁、壳、薄膜和 "
                      "MASS 点质量单元");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!isfinite(omega_squared) || !(omega_squared > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 的 ω² 必须为正的有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(center[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "CENTRIF 轴上参考点分量必须为有限数");
            return error->code;
        }
        if (!isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "CENTRIF 轴向分量必须为有限数");
            return error->code;
        }
    }
    norm = sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    if (!isfinite(norm) || !(norm > CCX_CENTRIF_AXIS_NORM_TOL)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 旋转轴向量长度必须大于 1e-14");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        normalized[i] = axis[i] / norm;
    }
    if (info->category == CCX_CATEGORY_SOLID && info->dimension == 2) {
        if (ccx_element_type_is_axisymmetric(element->type)) {
            if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                fabs(normalized[2]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "轴对称单元 CENTRIF 旋转轴必须平行全局 y 轴");
                return error->code;
            }
            if (fabs(center[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "轴对称单元 CENTRIF 旋转轴必须通过 r=0，"
                              "轴上点 x 分量必须为零");
                return error->code;
            }
        } else if (fabs(normalized[0]) > CCX_CENTRIF_AXIS_PARALLEL_TOL ||
                   fabs(normalized[1]) > CCX_CENTRIF_AXIS_PARALLEL_TOL) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "平面单元 CENTRIF 旋转轴必须平行全局 z 轴");
            return error->code;
        }
    }
    for (j = 0; j < model->dload_count; ++j) {
        if (model->dloads[j].kind == CCX_DLOAD_CENTRIF &&
            model->dloads[j].element_index == element_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一单元不能定义多个 CENTRIF 载荷：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    if (info->category == CCX_CATEGORY_MASS) {
        status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                               model->dload_count + 1, sizeof(*model->dloads),
                               "分布载荷数组", error);
        if (status != CCX_OK) {
            return status;
        }
        load = &model->dloads[model->dload_count++];
        memset(load, 0, sizeof(*load));
        load->kind = CCX_DLOAD_CENTRIF;
        load->element_index = element_index;
        load->omega_squared = omega_squared;
        for (i = 0; i < 3; ++i) {
            load->center[i] = center[i];
            load->axis[i] = normalized[i];
        }
        load->amplitude_index = -1;
        load->load_case = load_case;
        load->pressure_node_index = -1;
        return CCX_OK;
    }
    if (element->section_index < 0 ||
        element->section_index >= model->section_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 目标单元缺少截面：%" PRId64, element->id);
        return error->code;
    }
    section = &model->sections[element->section_index];
    if (section->material_index < 0 ||
        section->material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "CENTRIF 目标单元截面引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[section->material_index];
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "CENTRIF 载荷需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_CENTRIF;
    load->element_index = element_index;
    load->omega_squared = omega_squared;
    for (i = 0; i < 3; ++i) {
        load->center[i] = center[i];
        load->axis[i] = normalized[i];
    }
    load->amplitude_index = -1;
    load->load_case = load_case;
    load->pressure_node_index = -1;
    return CCX_OK;
}

/*
 * 为指定单元添加离心体力载荷记录，保留原有缺省实部工况接口。
 * model：模型；element：模型内单元指针；omega_squared：角速度平方 ω²；
 * center：旋转轴上的参考点；axis：旋转轴方向向量；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_centrifugal(CcxModel *model, const CcxElement *element,
                              double omega_squared, const double center[3],
                              const double axis[3], CcxError *error)
{
    return ccx_model_add_centrifugal_case(model, element, omega_squared,
                                          center, axis, 0, error);
}

/*
 * 为壳单元添加带载荷工况的法向压力载荷记录。
 * model：模型；element：壳单元；pressure：压力值；load_case：载荷工况；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_pressure_case(CcxModel *model,
                                      const CcxElement *element,
                                      double pressure, int load_case,
                                      CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳压力引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SHELL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳压力只能作用于壳单元");
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳压力必须为有限数");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_SHELL_PRESSURE;
    load->element_index = element_index;
    load->magnitude = pressure;
    load->amplitude_index = -1;
    load->load_case = load_case;
    load->pressure_node_index = -1;
    return CCX_OK;
}

/*
 * 为壳单元添加法向压力载荷记录，保留原有缺省实部工况接口。
 * model：模型；element：壳单元；pressure：压力值；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_pressure(CcxModel *model, const CcxElement *element,
                                 double pressure, CcxError *error)
{
    return ccx_model_add_shell_pressure_case(model, element, pressure, 0,
                                             error);
}

/*
 * 把一个 *SURFACE,TYPE=ELEMENT 表面展开为带载荷工况的逐单元面压力记录。
 * model：模型；surface_index：表面索引；pressure：压力值，正负号沿用
 * *DLOAD 压力约定；amplitude_index：振幅索引，-1 表示无振幅；
 * load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK；表面类型、空面列表、单元类别、压力或振幅无效时
 * 返回相应错误码。
 * 实体面按面编号生成 CCX_DLOAD_PRESSURE 记录；壳面按面 1/2 生成
 * CCX_DLOAD_SHELL_PRESSURE 记录，面 1 保持既有壳压力方向，面 2 取反压力值，
 * 并把面编号写入记录供追溯。所有新记录的振幅索引设为 amplitude_index；
 * 重叠面或重复表面按现有分布载荷规则逐条累加。
 */
int ccx_model_add_surface_pressure_case(CcxModel *model,
                                        ccx_int surface_index,
                                        double pressure,
                                        ccx_int amplitude_index,
                                        int load_case, CcxError *error)
{
    const CcxSurface *surface;
    size_t i;
    int status;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "表面压力载荷模型为空");
        return error->code;
    }
    if (surface_index < 0 || surface_index >= model->surface_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "表面压力载荷引用了不存在的表面");
        return error->code;
    }
    if (!isfinite(pressure)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "表面压力值必须为有限数");
        return error->code;
    }
    if (amplitude_index < -1 ||
        amplitude_index >= model->amplitude_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "表面压力载荷的振幅索引无效");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    surface = &model->surfaces[surface_index];
    if (surface->type != CCX_SURFACE_ELEMENT) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "表面压力只支持 TYPE=ELEMENT 单元面：%s",
                      surface->name);
        return error->code;
    }
    if (surface->face_count <= 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "表面压力引用的表面没有单元面：%s", surface->name);
        return error->code;
    }
    for (i = 0; i < (size_t)surface->face_count; ++i) {
        const CcxSurfaceFace *face = &surface->faces[i];
        const CcxElement *element;
        const CcxElementTypeInfo *info;

        if (face->element_index < 0 ||
            face->element_index >= model->element_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "表面压力面记录引用了不存在的单元");
            return error->code;
        }
        element = &model->elements[face->element_index];
        info = ccx_element_type_info(element->type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "表面压力目标单元类型无效");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_SOLID) {
            status = ccx_model_add_pressure_case(model, element, face->face,
                                                 pressure, load_case, error);
        } else if (info->category == CCX_CATEGORY_SHELL) {
            double effective;
            if (face->face != 1 && face->face != 2) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "壳压力面编号无效：%d", face->face);
                return error->code;
            }
            effective = (face->face == 2) ? -pressure : pressure;
            status = ccx_model_add_shell_pressure_case(model, element,
                                                       effective, load_case,
                                                       error);
            if (status == CCX_OK) {
                model->dloads[model->dload_count - 1].face = face->face;
            }
        } else {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "表面压力只支持实体和壳单元：%s", surface->name);
            return error->code;
        }
        if (status != CCX_OK) {
            return status;
        }
        model->dloads[model->dload_count - 1].amplitude_index =
            amplitude_index;
    }
    return CCX_OK;
}

/*
 * 把一个表面展开为逐单元压力载荷记录，保留原有缺省实部工况接口。
 * model：模型；surface_index：表面索引；pressure：压力值；
 * amplitude_index：振幅索引；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_surface_pressure(CcxModel *model, ccx_int surface_index,
                                   double pressure, ccx_int amplitude_index,
                                   CcxError *error)
{
    return ccx_model_add_surface_pressure_case(
        model, surface_index, pressure, amplitude_index, 0, error);
}

/*
 * 为梁单元添加带载荷工况的局部 1 或 2 方向均布载荷记录。
 * model：模型；element：梁单元；local_axis：1 或 2；magnitude：单位长度载荷；
 * load_case：载荷工况；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_beam_pressure_case(CcxModel *model,
                                     const CcxElement *element,
                                     int local_axis, double magnitude,
                                     int load_case, CcxError *error)
{
    const CcxElementTypeInfo *info;
    ccx_int element_index;
    int status;
    CcxDistributedLoad *load;

    if (element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "梁分布载荷引用了不属于当前模型的单元");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "梁分布载荷只能作用于梁单元");
        return error->code;
    }
    if (local_axis != 1 && local_axis != 2) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷方向必须为 P1 或 P2");
        return error->code;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁分布载荷必须为有限数");
        return error->code;
    }
    status = validate_load_case(load_case, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_BEAM_PRESSURE;
    load->element_index = element_index;
    load->face = local_axis;
    load->magnitude = magnitude;
    load->amplitude_index = -1;
    load->load_case = load_case;
    load->pressure_node_index = -1;
    return CCX_OK;
}

/*
 * 为梁单元添加局部 1 或 2 方向均布载荷记录，保留原有缺省实部工况接口。
 * model：模型；element：梁单元；local_axis：1 或 2；magnitude：单位长度载荷；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_beam_pressure(CcxModel *model, const CcxElement *element,
                                int local_axis, double magnitude,
                                CcxError *error)
{
    return ccx_model_add_beam_pressure_case(model, element, local_axis,
                                            magnitude, 0, error);
}

/*
 * 为节点设置初始温度，供温度载荷计算温差使用。
 * model：模型；node_index：节点索引；temperature：初始温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_initial_temperature(CcxModel *model, ccx_int node_index,
                                      double temperature, CcxError *error)
{
    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "初始温度引用了不存在的节点");
        return error->code;
    }
    if (!isfinite(temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "初始温度必须为有限数");
        return error->code;
    }
    model->nodes[node_index].initial_temperature = temperature;
    model->nodes[node_index].initial_temperature_defined = 1;
    return CCX_OK;
}

/*
 * 为指定三维实体单元添加 *DLOAD,NEWTON 单元间引力载荷记录。
 * model：模型；element：目标单元；error：错误对象。
 * 返回值：成功返回 CCX_OK；引力常数缺失或非正、目标非三维实体单元、
 * C3D8I、缺少截面或材料、目标密度缺失/非正/温度相关、同一单元重复定义
 * 返回相应错误码。记录保持 amplitude_index=-1、load_case=1，载荷语义由
 * 分析阶段按参考构型全部活动实体单元的质量与质心计算。
 */
int ccx_model_add_newton(CcxModel *model, const CcxElement *element,
                         CcxError *error)
{
    const CcxElementTypeInfo *info;
    const CcxSection *section;
    const CcxMaterial *material;
    CcxDistributedLoad *load;
    ccx_int element_index;
    ccx_int j;
    int status;

    if (model == NULL || element == NULL || model->element_count == 0 ||
        element < model->elements ||
        element >= model->elements + model->element_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NEWTON 载荷引用了不属于当前模型的单元");
        return error->code;
    }
    if (!model->newton_gravity_defined ||
        !isfinite(model->newton_gravity) ||
        !(model->newton_gravity > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "NEWTON 载荷需要在 *STEP 之前定义正的 "
                      "*PHYSICAL CONSTANTS,NEWTON GRAVITY");
        return error->code;
    }
    element_index = (ccx_int)(element - model->elements);
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        info->dimension != 3 || element->type == CCX_ELEMENT_C3D8I) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NEWTON 载荷只支持三维实体单元 "
                      "C3D4/C3D6/C3D8/C3D8R/C3D10/C3D15/C3D20/C3D20R");
        return error->code;
    }
    if (element->section_index < 0 ||
        element->section_index >= model->section_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NEWTON 目标单元缺少截面：%" PRId64, element->id);
        return error->code;
    }
    section = &model->sections[element->section_index];
    if (section->material_index < 0 ||
        section->material_index >= model->material_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "NEWTON 目标单元截面引用了不存在的材料");
        return error->code;
    }
    material = &model->materials[section->material_index];
    if (material->density_temperature_dependent) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "NEWTON 目标单元暂不支持温度相关 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    if (!material->density_defined || !(material->density > 0.0) ||
        !isfinite(material->density)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "NEWTON 目标单元需要材料定义正的 *DENSITY：%s",
                      material->name);
        return error->code;
    }
    for (j = 0; j < model->dload_count; ++j) {
        if (model->dloads[j].kind == CCX_DLOAD_NEWTON &&
            model->dloads[j].element_index == element_index) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一单元不能定义多个 NEWTON 载荷：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    status = reserve_array((void **)&model->dloads, &model->dload_capacity,
                           model->dload_count + 1, sizeof(*model->dloads),
                           "分布载荷数组", error);
    if (status != CCX_OK) {
        return status;
    }
    load = &model->dloads[model->dload_count++];
    memset(load, 0, sizeof(*load));
    load->kind = CCX_DLOAD_NEWTON;
    load->element_index = element_index;
    load->amplitude_index = -1;
    load->load_case = 1;
    load->pressure_node_index = -1;
    return CCX_OK;
}
