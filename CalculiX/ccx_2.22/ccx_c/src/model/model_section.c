/*
 * 模型数据：model_section 源文件。
 */

#include "model_internal.h"

/*
 * 由六个方向数据构造正交基，并按需绕局部轴追加旋转。
 * raw：前三个数为局部 1 轴参考向量，后三个数为确定局部 1-2 平面的向量；
 * rotation_axis：额外旋转轴 1 到 3，0 表示无额外旋转；rotation_angle：
 * 额外旋转角度（度）；axes：输出行主序 3x3 方向余弦，第 j 列为局部轴 j；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；数值非有限、向量退化、两向量平行或旋转轴
 * 无效返回相应错误码。局部 1 轴按 raw 前三个数归一化；局部 2 轴由 raw
 * 后三个数减去其在局部 1 轴上的投影后归一化；局部 3 轴由 e1 叉乘 e2 得到，
 * 形成右手正交基；额外旋转绕局部轴 rotation_axis 旋转 rotation_angle 度。
 */
static int orientation_build_axes(const double raw[6], int rotation_axis,
                                  double rotation_angle, double axes[9],
                                  CcxError *error)
{
    static const double pi = 3.14159265358979323846;
    double e1[3];
    double e2[3];
    double e3[3];
    double axis_vector[3];
    double cosine;
    double sine;
    double norm;
    double dot;
    int j;
    int k;

    if (raw == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料方向输入为空");
        return error->code;
    }
    if (!isfinite(rotation_angle) || rotation_axis < 0 || rotation_axis > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向额外旋转参数无效");
        return error->code;
    }
    for (j = 0; j < 6; ++j) {
        if (!isfinite(raw[j])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "材料方向数据必须为有限数");
            return error->code;
        }
    }
    for (j = 0; j < 3; ++j) {
        e1[j] = raw[j];
    }
    norm = sqrt(e1[0] * e1[0] + e1[1] * e1[1] + e1[2] * e1[2]);
    if (!(norm > 1.0e-12) || !isfinite(norm)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料方向局部 1 轴向量退化或长度为零");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        e1[j] /= norm;
    }
    dot = e1[0] * raw[3] + e1[1] * raw[4] + e1[2] * raw[5];
    for (j = 0; j < 3; ++j) {
        e2[j] = raw[3 + j] - dot * e1[j];
    }
    norm = sqrt(e2[0] * e2[0] + e2[1] * e2[1] + e2[2] * e2[2]);
    if (!(norm > 1.0e-12) || !isfinite(norm)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料方向局部 2 轴向量与局部 1 轴平行或退化");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        e2[j] /= norm;
    }
    e3[0] = e1[1] * e2[2] - e1[2] * e2[1];
    e3[1] = e1[2] * e2[0] - e1[0] * e2[2];
    e3[2] = e1[0] * e2[1] - e1[1] * e2[0];
    if (rotation_axis != 0) {
        double rotated1[3];
        double rotated2[3];
        double axis_cross1[3];
        double axis_cross2[3];
        double angle = rotation_angle * pi / 180.0;

        cosine = cos(angle);
        sine = sin(angle);
        if (rotation_axis == 1) {
            for (j = 0; j < 3; ++j) {
                axis_vector[j] = e1[j];
            }
        } else if (rotation_axis == 2) {
            for (j = 0; j < 3; ++j) {
                axis_vector[j] = e2[j];
            }
        } else {
            for (j = 0; j < 3; ++j) {
                axis_vector[j] = e3[j];
            }
        }
        axis_cross1[0] = axis_vector[1] * e1[2] - axis_vector[2] * e1[1];
        axis_cross1[1] = axis_vector[2] * e1[0] - axis_vector[0] * e1[2];
        axis_cross1[2] = axis_vector[0] * e1[1] - axis_vector[1] * e1[0];
        axis_cross2[0] = axis_vector[1] * e2[2] - axis_vector[2] * e2[1];
        axis_cross2[1] = axis_vector[2] * e2[0] - axis_vector[0] * e2[2];
        axis_cross2[2] = axis_vector[0] * e2[1] - axis_vector[1] * e2[0];
        dot = axis_vector[0] * e1[0] + axis_vector[1] * e1[1] +
              axis_vector[2] * e1[2];
        for (j = 0; j < 3; ++j) {
            rotated1[j] = cosine * e1[j] + (1.0 - cosine) * dot *
                                              axis_vector[j] +
                          sine * axis_cross1[j];
        }
        dot = axis_vector[0] * e2[0] + axis_vector[1] * e2[1] +
              axis_vector[2] * e2[2];
        for (j = 0; j < 3; ++j) {
            rotated2[j] = cosine * e2[j] + (1.0 - cosine) * dot *
                                              axis_vector[j] +
                          sine * axis_cross2[j];
        }
        for (j = 0; j < 3; ++j) {
            e1[j] = rotated1[j];
            e2[j] = rotated2[j];
        }
        e3[0] = e1[1] * e2[2] - e1[2] * e2[1];
        e3[1] = e1[2] * e2[0] - e1[0] * e2[2];
        e3[2] = e1[0] * e2[1] - e1[1] * e2[0];
    }
    for (k = 0; k < 3; ++k) {
        axes[k * 3 + 0] = e1[k];
        axes[k * 3 + 1] = e2[k];
        axes[k * 3 + 2] = e3[k];
    }
    return CCX_OK;
}

/*
 * 校验并保存圆柱坐标系方向的轴定义。
 * raw：六个输入数，前三个为圆柱轴线上第一点，后三个为轴线上第二点；
 * origin：输出轴线上第一点；direction：输出归一化轴向单位向量；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；数据非有限或轴方向退化返回相应错误码。
 * 轴向由第二点减第一点并归一化，长度不大于 1e-12 视为退化。
 */
static int orientation_build_cylindrical(const double raw[6],
                                         double origin[3],
                                         double direction[3],
                                         CcxError *error)
{
    double length;
    int j;

    if (raw == NULL || origin == NULL || direction == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "圆柱材料方向输入为空");
        return error->code;
    }
    for (j = 0; j < 6; ++j) {
        if (!isfinite(raw[j])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "圆柱材料方向数据必须为有限数");
            return error->code;
        }
    }
    for (j = 0; j < 3; ++j) {
        origin[j] = raw[j];
        direction[j] = raw[3 + j] - raw[j];
    }
    length = sqrt(direction[0] * direction[0] +
                  direction[1] * direction[1] +
                  direction[2] * direction[2]);
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "圆柱材料方向轴向退化或长度为零");
        return error->code;
    }
    for (j = 0; j < 3; ++j) {
        direction[j] /= length;
    }
    return CCX_OK;
}

/*
 * 向模型加入材料方向定义，并计算矩形方向的局部轴或圆柱方向的轴定义。
 * model：模型；name：方向名称；system：坐标系类型，1 为矩形、2 为圆柱；
 * raw：矩形时前三个为局部 1 轴方向向量、后三个为确定局部 1-2 平面的向量；
 * 圆柱时前三个为轴线上第一点、后三个为轴线上第二点；rotation_axis：额外
 * 旋转轴 1 到 3，0 表示无额外旋转；rotation_angle：额外旋转角度（度）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；名称无效/重复、坐标系不支持、数值非有限、
 * 向量或圆柱轴向退化、旋转轴无效或圆柱方向带额外旋转返回相应错误码。
 * 旧程序只允许矩形方向追加旋转，圆柱方向带旋转明确报错。
 */
int ccx_model_add_orientation(CcxModel *model, const char *name, int system,
                              const double raw[6], int rotation_axis,
                              double rotation_angle, CcxError *error)
{
    CcxOrientation *orientation;
    double axes[9];
    double cylindrical_origin[3];
    double cylindrical_axis[3];
    int j;
    int status;

    if (model == NULL || name == NULL || raw == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "材料方向输入为空");
        return error->code;
    }
    if (strlen(name) == 0 || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向名称长度无效");
        return error->code;
    }
    if (!isfinite(rotation_angle) || rotation_axis < 0 || rotation_axis > 3) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向额外旋转参数无效");
        return error->code;
    }
    if (ccx_model_find_orientation(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向重复定义：%s", name);
        return error->code;
    }
    if (system != 1 && system != 2) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料方向坐标系类型不支持：%d", system);
        return error->code;
    }
    if (system == 2) {
        if (rotation_axis != 0) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "圆柱坐标系材料方向不支持额外旋转");
            return error->code;
        }
        status = orientation_build_cylindrical(raw, cylindrical_origin,
                                               cylindrical_axis, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(axes, 0, sizeof(axes));
        axes[0] = 1.0;
        axes[4] = 1.0;
        axes[8] = 1.0;
    } else {
        status = orientation_build_axes(raw, rotation_axis, rotation_angle,
                                        axes, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(cylindrical_origin, 0, sizeof(cylindrical_origin));
        memset(cylindrical_axis, 0, sizeof(cylindrical_axis));
    }
    status = reserve_array((void **)&model->orientations,
                           &model->orientation_capacity,
                           (size_t)model->orientation_count + 1,
                           sizeof(*model->orientations), "材料方向数组", error);
    if (status != CCX_OK) {
        return status;
    }
    orientation = &model->orientations[model->orientation_count];
    memset(orientation, 0, sizeof(*orientation));
    snprintf(orientation->name, sizeof(orientation->name), "%s", name);
    orientation->system = system;
    orientation->distribution_index = CCX_INDEX_NONE;
    orientation->rotation_axis = rotation_axis;
    orientation->rotation_angle = rotation_angle;
    for (j = 0; j < 6; ++j) {
        orientation->raw[j] = raw[j];
    }
    for (j = 0; j < 9; ++j) {
        orientation->axes[j] = axes[j];
    }
    for (j = 0; j < 3; ++j) {
        orientation->cylindrical_origin[j] = cylindrical_origin[j];
        orientation->cylindrical_axis[j] = cylindrical_axis[j];
    }
    ++model->orientation_count;
    return CCX_OK;
}

/*
 * 向模型加入空的分布方向记录。
 * model：模型；name：分布名称；error：错误对象。
 * 返回值：成功返回 CCX_OK；名称为空/过长、名称重复或内存分配失败返回
 * 相应错误码。记录创建后需要通过默认方向和覆盖方向接口填充数据。
 */
int ccx_model_add_distribution(CcxModel *model, const char *name,
                               CcxError *error)
{
    CcxDistribution *distribution;
    int status;

    if (model == NULL || name == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布方向输入为空");
        return error->code;
    }
    if (strlen(name) == 0 || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分布方向名称长度无效");
        return error->code;
    }
    if (ccx_model_find_distribution(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分布方向重复定义：%s", name);
        return error->code;
    }
    status = reserve_array((void **)&model->distributions,
                           &model->distribution_capacity,
                           (size_t)model->distribution_count + 1,
                           sizeof(*model->distributions), "分布方向数组",
                           error);
    if (status != CCX_OK) {
        return status;
    }
    distribution = &model->distributions[model->distribution_count];
    memset(distribution, 0, sizeof(*distribution));
    snprintf(distribution->name, sizeof(distribution->name), "%s", name);
    distribution->has_default = 0;
    ++model->distribution_count;
    return CCX_OK;
}

/*
 * 设置分布方向的默认方向行。
 * model：模型；distribution_index：分布方向索引；raw：六个方向数据；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；索引无效、默认行重复、数值非有限或方向退化
 * 返回相应错误码。
 */
int ccx_model_add_distribution_default(CcxModel *model,
                                       ccx_int distribution_index,
                                       const double raw[6], CcxError *error)
{
    CcxDistribution *distribution;
    double axes[9];
    int status;
    int j;

    if (model == NULL || raw == NULL || distribution_index < 0 ||
        distribution_index >= model->distribution_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布方向索引无效");
        return error->code;
    }
    distribution = &model->distributions[distribution_index];
    if (distribution->has_default) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布方向默认数据行重复：%s", distribution->name);
        return error->code;
    }
    status = orientation_build_axes(raw, 0, 0.0, axes, error);
    if (status != CCX_OK) {
        return status;
    }
    for (j = 0; j < 6; ++j) {
        distribution->default_raw[j] = raw[j];
    }
    for (j = 0; j < 9; ++j) {
        distribution->default_axes[j] = axes[j];
    }
    distribution->has_default = 1;
    return CCX_OK;
}

/*
 * 为分布方向加入一个单元集覆盖方向行。
 * model：模型；distribution_index：分布方向索引；elset：单元集名称；
 * raw：六个方向数据；error：错误对象。
 * 返回值：成功返回 CCX_OK；索引无效、单元集名称缺失/重复、数值非有限或
 * 方向退化返回相应错误码。单元集是否存在在 ccx_model_validate_distributions
 * 中检查，以支持输入中稍后定义的单元集。
 */
int ccx_model_add_distribution_override(CcxModel *model,
                                        ccx_int distribution_index,
                                        const char *elset,
                                        const double raw[6], CcxError *error)
{
    CcxDistribution *distribution;
    CcxDistributionEntry *entry;
    double axes[9];
    int status;
    int j;
    size_t i;

    if (model == NULL || elset == NULL || raw == NULL ||
        distribution_index < 0 ||
        distribution_index >= model->distribution_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布方向覆盖输入无效");
        return error->code;
    }
    if (strlen(elset) == 0 || strlen(elset) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分布方向单元集名称无效");
        return error->code;
    }
    distribution = &model->distributions[distribution_index];
    for (i = 0; i < (size_t)distribution->entry_count; ++i) {
        if (ccx_names_equal(distribution->entries[i].elset, elset)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "分布方向单元集覆盖重复：%s", elset);
            return error->code;
        }
    }
    status = orientation_build_axes(raw, 0, 0.0, axes, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&distribution->entries,
                           &distribution->entry_capacity,
                           (size_t)distribution->entry_count + 1,
                           sizeof(*distribution->entries),
                           "分布方向覆盖数组", error);
    if (status != CCX_OK) {
        return status;
    }
    entry = &distribution->entries[distribution->entry_count];
    memset(entry, 0, sizeof(*entry));
    snprintf(entry->elset, sizeof(entry->elset), "%s", elset);
    entry->elset_index = CCX_INDEX_NONE;
    for (j = 0; j < 6; ++j) {
        entry->raw[j] = raw[j];
    }
    for (j = 0; j < 9; ++j) {
        entry->axes[j] = axes[j];
    }
    ++distribution->entry_count;
    return CCX_OK;
}

/*
 * 在全部输入解析完成后校验分布方向，并解析覆盖方向的单元集索引。
 * model：模型；error：错误对象。
 * 返回值：成功返回 CCX_OK；缺少默认方向行、覆盖方向引用了不存在或为空
 * 的单元集返回相应错误码。函数会把每个覆盖方向的 elset_index 设置为对应
 * 单元集数组索引。
 */
int ccx_model_validate_distributions(CcxModel *model, CcxError *error)
{
    size_t d;
    size_t i;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布方向校验模型为空");
        return error->code;
    }
    for (d = 0; d < (size_t)model->distribution_count; ++d) {
        CcxDistribution *distribution = &model->distributions[d];

        if (!distribution->has_default) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "分布方向缺少默认方向行：%s", distribution->name);
            return error->code;
        }
        for (i = 0; i < (size_t)distribution->entry_count; ++i) {
            CcxDistributionEntry *entry = &distribution->entries[i];
            ccx_int set_index =
                ccx_model_find_element_set(model, entry->elset);

            if (set_index == CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "分布方向引用了不存在的单元集：%s",
                              entry->elset);
                return error->code;
            }
            if (model->element_sets[set_index].count == 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "分布方向引用了为空的单元集：%s",
                              entry->elset);
                return error->code;
            }
            entry->elset_index = set_index;
        }
    }
    return CCX_OK;
}

/*
 * 向模型加入引用分布方向的方向定义。
 * model：模型；name：方向名称；distribution_name：分布名称；system：
 * 坐标系类型，只支持 1（矩形），圆柱坐标系方向引用分布明确报错；rotation_axis：额外旋转轴 1 到 3，
 * 0 表示无额外旋转；rotation_angle：额外旋转角度（度）；error：错误对象。
 * 返回值：成功返回 CCX_OK；名称重复、分布未定义、坐标系不支持、旋转参数
 * 无效或分配失败返回相应错误码。
 * 方向记录保存分布索引和额外旋转，axes 预置为默认方向经额外旋转后的正交基；
 * 逐单元方向必须通过 ccx_model_orientation_axes_for_element 查询。
 */
int ccx_model_add_orientation_distribution(CcxModel *model, const char *name,
                                           const char *distribution_name,
                                           int system, int rotation_axis,
                                           double rotation_angle,
                                           CcxError *error)
{
    CcxOrientation *orientation;
    CcxDistribution *distribution;
    ccx_int distribution_index;
    double axes[9];
    int status;
    int j;

    if (model == NULL || name == NULL || distribution_name == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "分布方向引用输入为空");
        return error->code;
    }
    if (strlen(name) == 0 || strlen(name) >= CCX_NAME_MAX) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向名称长度无效");
        return error->code;
    }
    if (ccx_model_find_orientation(model, name) != CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "材料方向重复定义：%s", name);
        return error->code;
    }
    distribution_index =
        ccx_model_find_distribution(model, distribution_name);
    if (distribution_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料方向引用了不存在的分布方向：%s",
                      distribution_name);
        return error->code;
    }
    if (system != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "圆柱坐标系材料方向不支持 *DISTRIBUTION 分布名称引用");
        return error->code;
    }
    distribution = &model->distributions[distribution_index];
    if (!distribution->has_default) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布方向缺少默认方向行：%s", distribution->name);
        return error->code;
    }
    if (distribution->referenced) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布方向已被其他材料方向引用：%s",
                      distribution->name);
        return error->code;
    }
    status = orientation_build_axes(distribution->default_raw, rotation_axis,
                                    rotation_angle, axes, error);
    if (status != CCX_OK) {
        return status;
    }
    status = reserve_array((void **)&model->orientations,
                           &model->orientation_capacity,
                           (size_t)model->orientation_count + 1,
                           sizeof(*model->orientations), "材料方向数组", error);
    if (status != CCX_OK) {
        return status;
    }
    orientation = &model->orientations[model->orientation_count];
    memset(orientation, 0, sizeof(*orientation));
    snprintf(orientation->name, sizeof(orientation->name), "%s", name);
    orientation->system = system;
    orientation->distribution_index = distribution_index;
    orientation->rotation_axis = rotation_axis;
    orientation->rotation_angle = rotation_angle;
    for (j = 0; j < 6; ++j) {
        orientation->raw[j] = distribution->default_raw[j];
    }
    for (j = 0; j < 9; ++j) {
        orientation->axes[j] = axes[j];
    }
    distribution->referenced = 1;
    ++model->orientation_count;
    return CCX_OK;
}

/*
 * 查询指定单元的有效材料方向正交基。
 * model：模型；orientation_index：方向索引；element_id：单元用户编号；
 * axes：输出行主序 3x3 方向余弦；error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引无效、分布索引或单元集索引未解析、
 * 缺少默认方向返回相应错误码。
 * 普通方向直接返回其正交基；分布方向按覆盖行输入顺序检查单元是否属于
 * 对应单元集，最后一个命中的覆盖行优先，均未命中时使用默认方向，再施加
 * 方向定义中的额外旋转。
 */
int ccx_model_orientation_axes_for_element(const CcxModel *model,
                                           ccx_int orientation_index,
                                           ccx_int element_id,
                                           double axes[9], CcxError *error)
{
    const CcxOrientation *orientation;
    const CcxDistribution *distribution;
    const double *selected_raw;
    size_t i;
    int status;
    int j;

    if (model == NULL || axes == NULL || orientation_index < 0 ||
        orientation_index >= model->orientation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元材料方向索引无效");
        return error->code;
    }
    orientation = &model->orientations[orientation_index];
    if (orientation->system != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "圆柱坐标系材料方向随积分点变化，需按点查询方向");
        return error->code;
    }
    if (orientation->distribution_index == CCX_INDEX_NONE) {
        for (j = 0; j < 9; ++j) {
            axes[j] = orientation->axes[j];
        }
        return CCX_OK;
    }
    if (orientation->distribution_index < 0 ||
        orientation->distribution_index >= model->distribution_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料方向引用了不存在的分布方向");
        return error->code;
    }
    distribution =
        &model->distributions[orientation->distribution_index];
    if (!distribution->has_default) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "分布方向缺少默认方向行：%s", distribution->name);
        return error->code;
    }
    selected_raw = distribution->default_raw;
    for (i = 0; i < (size_t)distribution->entry_count; ++i) {
        const CcxDistributionEntry *entry = &distribution->entries[i];
        const CcxIdSet *set;
        int matched = 0;
        size_t k;

        if (entry->elset_index < 0 ||
            entry->elset_index >= model->element_set_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "分布方向单元集索引尚未解析：%s", entry->elset);
            return error->code;
        }
        set = &model->element_sets[entry->elset_index];
        for (k = 0; k < (size_t)set->count; ++k) {
            if (set->ids[k] == element_id) {
                matched = 1;
                break;
            }
        }
        if (matched) {
            selected_raw = entry->raw;
        }
    }
    status = orientation_build_axes(selected_raw, orientation->rotation_axis,
                                    orientation->rotation_angle, axes, error);
    return status;
}

/*
 * 查询指定单元的材料方向定义，区分常量矩形方向和随点变化的圆柱方向。
 * model：模型；orientation_index：方向索引；element_id：单元用户编号；
 * system：输出坐标系类型，1 矩形、2 圆柱；axes：矩形方向输出行主序 3x3
 * 方向余弦；axis_origin：圆柱方向输出轴线上一点；axis_direction：圆柱方向
 * 输出归一化轴向；error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引无效、方向用于分布时返回相应错误码。
 * 圆柱方向不使用分布索引；矩形方向按分布规则解析并返回逐单元正交基，
 * 圆柱方向直接返回轴定义，局部轴由实体单元按积分点整体坐标计算。
 */
int ccx_model_orientation_definition_for_element(
    const CcxModel *model, ccx_int orientation_index, ccx_int element_id,
    int *system, double axes[9], double axis_origin[3],
    double axis_direction[3], CcxError *error)
{
    const CcxOrientation *orientation;
    int j;
    int status;

    if (model == NULL || system == NULL || axes == NULL ||
        axis_origin == NULL || axis_direction == NULL ||
        orientation_index < 0 ||
        orientation_index >= model->orientation_count) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "单元材料方向查询输入无效");
        return error->code;
    }
    orientation = &model->orientations[orientation_index];
    if (orientation->system == 2) {
        *system = 2;
        for (j = 0; j < 9; ++j) {
            axes[j] = 0.0;
        }
        axes[0] = 1.0;
        axes[4] = 1.0;
        axes[8] = 1.0;
        for (j = 0; j < 3; ++j) {
            axis_origin[j] = orientation->cylindrical_origin[j];
            axis_direction[j] = orientation->cylindrical_axis[j];
        }
        return CCX_OK;
    }
    if (orientation->system != 1) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "材料方向坐标系类型不支持：%d", orientation->system);
        return error->code;
    }
    *system = 1;
    status = ccx_model_orientation_axes_for_element(
        model, orientation_index, element_id, axes, error);
    if (status != CCX_OK) {
        return status;
    }
    for (j = 0; j < 3; ++j) {
        axis_origin[j] = 0.0;
        axis_direction[j] = 0.0;
    }
    return CCX_OK;
}

/*
 * 为单元集合创建截面并绑定材料；二维截面使用厚度，三维截面不需要面积数据。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * area：桁架截面积或二维厚度；offset：平面截面偏移；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_section_full(CcxModel *model, const char *elset_name,
                               const char *material_name, double area, double offset,
                               CcxError *error)
{
    return ccx_model_add_section_oriented(model, elset_name, material_name,
                                          area, offset, CCX_INDEX_NONE, error);
}

/*
 * 检查材料方向与实体单元类型在几何上的兼容性。
 * info：单元类型信息；system：方向坐标系类型，1 矩形、2 圆柱；axes：
 * 矩形方向行主序 3x3 方向余弦；axis_origin、axis_direction：圆柱轴线
 * 一点与归一化轴向；element_id：单元编号；error：错误对象。
 * 返回值：兼容返回 CCX_OK，非实体单元、二维平面方向偏离 x-y 平面/圆柱轴
 * 不平行 z、轴对称非圆柱方向/轴向不平行 y 或轴原点不在 y 轴上报错。
 * 三维实体保持既有行为，不做额外几何限制。
 */
static int orientation_check_solid_type(const CcxElementTypeInfo *info,
                                        int system, const double axes[9],
                                        const double axis_origin[3],
                                        const double axis_direction[3],
                                        ccx_int element_id,
                                        CcxError *error)
{
    const double tol = CCX_SOLID_ORIENTATION_TOL;

    if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
        (info->dimension != 2 && info->dimension != 3)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "ORIENTATION 只支持实体单元：%" PRId64, element_id);
        return error->code;
    }
    if (info->dimension == 3) {
        return CCX_OK;
    }
    if (ccx_element_type_is_axisymmetric(info->type)) {
        if (system != 2) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "轴对称实体的材料方向只支持圆柱坐标系（不支持矩形"
                          "或分布方向）：%" PRId64,
                          element_id);
            return error->code;
        }
        if (fabs(axis_direction[0]) > tol ||
            fabs(axis_direction[2]) > tol ||
            fabs(fabs(axis_direction[1]) - 1.0) > tol) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "轴对称实体的圆柱材料方向轴必须平行整体 y 轴"
                          "（对称轴）：%" PRId64,
                          element_id);
            return error->code;
        }
        if (fabs(axis_origin[0]) > tol ||
            fabs(axis_origin[2]) > tol) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "轴对称实体的圆柱材料方向轴原点必须位于整体 y 轴"
                          "（对称轴）上：%" PRId64,
                          element_id);
            return error->code;
        }
        return CCX_OK;
    }
    if (system == 2) {
        if (fabs(axis_direction[0]) > tol ||
            fabs(axis_direction[1]) > tol ||
            fabs(fabs(axis_direction[2]) - 1.0) > tol) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "二维平面实体的圆柱材料方向轴必须平行整体 z 轴：%"
                          PRId64,
                          element_id);
            return error->code;
        }
        return CCX_OK;
    }
    if (system != 1 ||
        fabs(axes[2]) > tol || fabs(axes[5]) > tol ||
        fabs(axes[6]) > tol || fabs(axes[7]) > tol ||
        fabs(fabs(axes[8]) - 1.0) > tol) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "二维平面实体的材料方向必须使局部 1、2 轴位于整体 x-y "
                      "平面内且局部 3 轴沿整体 z 轴：%" PRId64,
                      element_id);
        return error->code;
    }
    return CCX_OK;
}

/*
 * 校验模型中全部二维/轴对称实体截面的材料方向兼容性。
 * model：模型；error：错误对象。
 * 返回值：兼容返回 CCX_OK；方向查询失败或单元类型与方向不兼容返回相应
 * 错误码。逐单元按分布方向覆盖规则查询有效方向定义后检查；三维实体、
 * 无方向的二维实体以及非实体单元不在此处限制。
 */
int ccx_model_validate_solid_orientations(const CcxModel *model,
                                          CcxError *error)
{
    size_t i;

    if (model == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "实体材料方向校验模型为空");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        const CcxSection *section;
        double axes[9];
        double axis_origin[3];
        double axis_direction[3];
        int system = 1;
        int status;

        if (info == NULL || info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 2) {
            continue;
        }
        if (element->section_index < 0 ||
            element->section_index >= model->section_count) {
            continue;
        }
        section = &model->sections[element->section_index];
        if (section->kind != CCX_SECTION_SOLID ||
            section->orientation_index == CCX_INDEX_NONE) {
            continue;
        }
        status = ccx_model_orientation_definition_for_element(
            model, section->orientation_index, element->id, &system, axes,
            axis_origin, axis_direction, error);
        if (status != CCX_OK) {
            return status;
        }
        status = orientation_check_solid_type(
            info, system, axes, axis_origin, axis_direction, element->id,
            error);
        if (status != CCX_OK) {
            return status;
        }
    }
    return CCX_OK;
}

/*
 * 为单元集合创建实体/桁架截面并绑定材料，供常厚度和节点厚度两种入口复用。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * area：桁架截面积或二维常数厚度（节点厚度模式下忽略）；offset：平面截面
 * 偏移；orientation_index：材料方向数组索引，CCX_INDEX_NONE 表示整体坐标轴；
 * nodal_thickness：非零表示二维平面实体的 *NODAL THICKNESS 截面；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引越界、方向与单元类型不兼容、参数无效、
 * 节点厚度用于非二维平面实体或重复定义返回相应错误码。
 */
static int add_section_oriented_impl(CcxModel *model, const char *elset_name,
                                     const char *material_name, double area,
                                     double offset, ccx_int orientation_index,
                                     int nodal_thickness, CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    int dimension = 0;
    int truss_section = 0;
    int non_truss_section = 0;
    int status;
    size_t i;
    CcxSection *section;

    if (!isfinite(area) || !isfinite(offset)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面参数必须为有限数");
        return error->code;
    }
    if (fabs(offset) > 1.0e-14) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "当前实现只支持 OFFSET=0 的平面截面");
        return error->code;
    }
    if (orientation_index != CCX_INDEX_NONE &&
        (orientation_index < 0 ||
         orientation_index >= model->orientation_count)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "截面引用了不存在的材料方向");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用了不存在的单元集合：%s",
                      elset_name);
        return error->code;
    }
    if (model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用的单元集合为空：%s",
                      elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    if (!model->materials[material_index].elastic_defined &&
        !model->materials[material_index].hyperelastic_defined &&
        !model->materials[material_index].conductivity_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "材料缺少 *ELASTIC、*HYPERELASTIC 或 *HYPERFOAM：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(model,
                                               model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_TRUSS) {
            truss_section = 1;
        } else {
            non_truss_section = 1;
        }
        if (truss_section && non_truss_section) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一截面的单元集合不能混合桁架与非桁架单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (nodal_thickness &&
            (info->category != CCX_CATEGORY_SOLID ||
             info->dimension != 2 ||
             ccx_element_type_is_axisymmetric(info->type))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "NODAL THICKNESS 的 *SOLID SECTION 仅支持二维平面"
                          "应力/平面应变实体（CPS/CPE）：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MASS 点质量单元不需要也不接受 *SOLID SECTION：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_GAP) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "GAPUNI 间隙单元不接受 *SOLID SECTION，请使用 *GAP："
                          "%" PRId64, model->elements[element_index].id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_DCOUP) {
            if (orientation_index != CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "DCOUP3D 单元不支持材料方向：%" PRId64,
                              model->elements[element_index].id);
                return error->code;
            }
            if (dimension == 0) {
                dimension = info->dimension;
            } else if (dimension != info->dimension) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "同一截面的单元集合混用了不同维数的单元");
                return error->code;
            }
            if (model->elements[element_index].section_index !=
                CCX_INDEX_NONE) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "单元截面重复定义：%" PRId64,
                              model->elements[element_index].id);
                return error->code;
            }
            continue;
        }
        if (orientation_index != CCX_INDEX_NONE) {
            const CcxOrientation *orientation =
                &model->orientations[orientation_index];

            status = orientation_check_solid_type(
                info, orientation->system, orientation->axes,
                orientation->cylindrical_origin,
                orientation->cylindrical_axis,
                model->elements[element_index].id, error);
            if (status != CCX_OK) {
                return status;
            }
        }
        if (dimension == 0) {
            dimension = info->dimension;
        } else if (dimension != info->dimension) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "同一截面的单元集合混用了不同维数的单元");
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    if ((dimension != 3 || truss_section) &&
        (!(area > 0.0) || !isfinite(area))) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "截面面积或厚度必须为正的有限数");
        return error->code;
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = material_index;
    section->orientation_index = orientation_index;
    section->kind = CCX_SECTION_SOLID;
    section->dimension = dimension;
    section->area =
        (nodal_thickness || (dimension == 3 && !truss_section)) ? 1.0 : area;
    section->nodal_thickness = (nodal_thickness != 0) ? 1 : 0;
    section->offset = offset;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(model,
                                               model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 为单元集合创建带材料方向索引的截面并绑定材料。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * area：桁架截面积或二维厚度；offset：平面截面偏移；orientation_index：
 * 材料方向数组索引，CCX_INDEX_NONE 表示使用整体坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引越界、方向用于非三维实体、参数无效或
 * 重复定义返回相应错误码。
 * 当前只允许三维实体单元使用 ORIENTATION，其余单元类别明确拒绝。
 */
int ccx_model_add_section_oriented(CcxModel *model, const char *elset_name,
                                   const char *material_name, double area,
                                   double offset, ccx_int orientation_index,
                                   CcxError *error)
{
    return add_section_oriented_impl(model, elset_name, material_name, area,
                                     offset, orientation_index, 0, error);
}

/*
 * 为二维平面实体（CPS/CPE）创建带 *NODAL THICKNESS 标志的截面。
 * model：模型；elset_name：单元集合名称；material_name：材料名称；
 * offset：平面截面偏移（当前必须为 0）；orientation_index：材料方向数组
 * 索引，CCX_INDEX_NONE 表示整体坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK；单元集合含非二维平面实体（三维实体、CAX、
 * 桁架、DCOUP3D、质量/梁/壳等）或其它校验失败返回相应错误码。
 * 截面名义面积保存为占位值 1，实际厚度在各单元构造几何时由 *NODAL THICKNESS
 * 逐节点取值并按形函数插值。
 */
int ccx_model_add_section_nodal_oriented(CcxModel *model,
                                         const char *elset_name,
                                         const char *material_name,
                                         double offset,
                                         ccx_int orientation_index,
                                         CcxError *error)
{
    return add_section_oriented_impl(model, elset_name, material_name, 1.0,
                                     offset, orientation_index, 1, error);
}

/*
 * 向模型加入带截面偏移的梁截面并绑定单元集合。
 * model：模型；elset_name：梁单元集合名称；material_name：材料名称；
 * shape：1 矩形，2 圆/椭圆，3 圆管，4 箱形；parameters：截面参数数组，
 * 含义见 beam_section.h；axis：梁局部 1 方向参考向量；
 * offset1、offset2：局部 1、2 方向偏移比例（截面尺寸分数，默认 0）；error：
 * 错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 偏移比例接受任意有限数；PIPE 使用外径 2R、BOX 使用外尺寸 a、b 作为尺寸
 * 基准，与 RECT/CIRC 采用相同的重心偏移约定。
 */
int ccx_model_add_beam_section_offset(CcxModel *model, const char *elset_name,
                                      const char *material_name, int shape,
                                      const double parameters[6],
                                      const double axis[3], double offset1,
                                      double offset2, CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    CcxBeamSectionProperties properties;
    double norm;
    size_t i;
    int status;
    CcxSection *section;

    if (parameters == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面参数为空");
        return error->code;
    }
    if (!isfinite(offset1) || !isfinite(offset2)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁截面 OFFSET1 和 OFFSET2 必须为有限数");
        return error->code;
    }
    if (shape < (int)CCX_BEAM_SECTION_RECT ||
        shape > (int)CCX_BEAM_SECTION_BOX) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面形状不支持：%d", shape);
        return error->code;
    }
    status = ccx_beam_section_properties((CcxBeamSectionShape)shape,
                                         parameters, &properties, error);
    if (status != CCX_OK) {
        return error->code;
    }
    norm = 0.0;
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面方向向量必须为有限数");
            return error->code;
        }
        norm += axis[i] * axis[i];
    }
    if (!(norm > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面方向向量长度必须为正");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "梁截面引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "梁截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_BEAM) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "梁截面只能赋予梁单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = material_index;
    section->orientation_index = CCX_INDEX_NONE;
    section->kind = CCX_SECTION_BEAM;
    section->dimension = 1;
    section->area = properties.area;
    section->offset = 0.0;
    section->beam_shape = shape;
    section->beam_dim1 = parameters[0];
    section->beam_dim2 = parameters[1];
    section->beam_offset1 = offset1;
    section->beam_offset2 = offset2;
    for (i = 0; i < 6; ++i) {
        section->beam_params[i] = parameters[i];
    }
    for (i = 0; i < 3; ++i) {
        section->beam_axis[i] = axis[i] / sqrt(norm);
    }
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 向模型加入零偏移的梁截面并绑定单元集合。
 * model：模型；elset_name：梁单元集合名称；material_name：材料名称；
 * shape：截面形状；parameters：截面参数数组；axis：局部 1 方向参考向量；
 * error：错误对象。返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_beam_section(CcxModel *model, const char *elset_name,
                               const char *material_name, int shape,
                               const double parameters[6],
                               const double axis[3], CcxError *error)
{
    return ccx_model_add_beam_section_offset(
        model, elset_name, material_name, shape, parameters, axis, 0.0, 0.0,
        error);
}

/*
 * 向模型加入带偏移的壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：截面名义厚度；nodal_thickness：非零表示截面使用
 * *NODAL THICKNESS 的逐节点厚度；offset：中面相对参考面的有符号偏移比例
 * （厚度分数）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 名义厚度始终保存并校验为正，节点厚度模式下由节点表决定实际厚度；
 * 非零偏移可与节点厚度组合，积分点偏移距离为 offset 乘局部插值厚度。
 */
int ccx_model_add_shell_section_nodal_offset(CcxModel *model,
                                             const char *elset_name,
                                             const char *material_name,
                                             double thickness,
                                             int nodal_thickness,
                                             double offset,
                                             CcxError *error)
{
    return ccx_model_add_shell_section_oriented(
        model, elset_name, material_name, thickness, nodal_thickness, offset,
        CCX_INDEX_NONE, error);
}

/*
 * 向模型加入带偏移和材料方向索引的壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：截面名义厚度；nodal_thickness：非零表示截面使用
 * *NODAL THICKNESS 的逐节点厚度；offset：中面相对参考面的有符号偏移比例
 * （厚度分数）；orientation_index：材料方向数组索引，CCX_INDEX_NONE 表示
 * 材料轴等于壳局部坐标轴；error：错误对象。
 * 返回值：成功返回 CCX_OK；方向索引越界或截面参数无效返回相应错误码。
 * 壳接受矩形常量/分布方向与圆柱坐标系方向；名义厚度始终为正，非零偏移
 * 可与节点厚度组合，积分点偏移距离为 offset 乘局部插值厚度。
 */
int ccx_model_add_shell_section_oriented(CcxModel *model,
                                         const char *elset_name,
                                         const char *material_name,
                                         double thickness,
                                         int nodal_thickness,
                                         double offset,
                                         ccx_int orientation_index,
                                         CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int status;
    CcxSection *section;

    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳厚度必须为正的有限数");
        return error->code;
    }
    if (!isfinite(offset)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳截面偏移必须为有限数");
        return error->code;
    }
    if (orientation_index != CCX_INDEX_NONE) {
        if (orientation_index < 0 ||
            orientation_index >= model->orientation_count) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳截面引用了不存在的材料方向");
            return error->code;
        }
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "壳截面引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "壳截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_SHELL) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "壳截面只能赋予壳单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = material_index;
    section->orientation_index = orientation_index;
    section->kind = CCX_SECTION_SHELL;
    section->dimension = 2;
    section->area = thickness;
    section->offset = offset;
    section->nodal_thickness = (nodal_thickness != 0) ? 1 : 0;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index = (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 向模型加入零偏移的壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：截面名义厚度；nodal_thickness：非零表示截面使用
 * *NODAL THICKNESS 的逐节点厚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_section_nodal(CcxModel *model, const char *elset_name,
                                      const char *material_name,
                                      double thickness, int nodal_thickness,
                                      CcxError *error)
{
    return ccx_model_add_shell_section_nodal_offset(
        model, elset_name, material_name, thickness, nodal_thickness, 0.0,
        error);
}

/*
 * 向模型加入等厚度壳截面并绑定壳单元集合。
 * model：模型；elset_name：壳单元集合名称；material_name：材料名称；
 * thickness：壳厚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_add_shell_section(CcxModel *model, const char *elset_name,
                                const char *material_name, double thickness,
                                CcxError *error)
{
    return ccx_model_add_shell_section_nodal(model, elset_name, material_name,
                                             thickness, 0, error);
}

/*
 * 为单个节点设置 *NODAL THICKNESS 厚度，同一节点重复定义时报错。
 * model：模型；node_index：节点 0 基索引；thickness：节点厚度；
 * error：错误对象。返回值：成功返回 CCX_OK，输入无效或重复返回错误码。
 */
int ccx_model_set_nodal_thickness(CcxModel *model, ccx_int node_index,
                                  double thickness, CcxError *error)
{
    CcxNode *node;

    if (node_index < 0 || node_index >= model->node_count) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "节点厚度引用了不存在的节点");
        return error->code;
    }
    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "节点厚度必须为正的有限数：%" PRId64,
                      model->nodes[node_index].id);
        return error->code;
    }
    node = &model->nodes[node_index];
    if (node->nodal_thickness_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "节点厚度重复定义：%" PRId64, node->id);
        return error->code;
    }
    node->nodal_thickness = thickness;
    node->nodal_thickness_defined = 1;
    return CCX_OK;
}

/*
 * 查询节点厚度。
 * model：模型；node_index：节点 0 基索引；thickness：输出节点厚度；
 * 返回值：节点已定义厚度返回 1，未定义或索引无效返回 0。
 */
int ccx_model_get_nodal_thickness(const CcxModel *model, ccx_int node_index,
                                  double *thickness)
{
    if (node_index < 0 || node_index >= model->node_count ||
        !model->nodes[node_index].nodal_thickness_defined) {
        return 0;
    }
    if (thickness != NULL) {
        *thickness = model->nodes[node_index].nodal_thickness;
    }
    return 1;
}

/*
 * 取出一个单元各节点的 *NODAL THICKNESS 厚度。
 * model：模型；element：单元；thicknesses：输出按节点顺序排列的厚度数组；
 * error：错误对象。返回值：全部节点已定义返回 CCX_OK，否则返回错误码。
 */
int ccx_model_element_nodal_thickness(const CcxModel *model,
                                      const CcxElement *element,
                                      double *thicknesses,
                                      CcxError *error)
{
    int i;

    if (model == NULL || element == NULL || thicknesses == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "节点厚度查询输入为空");
        return error->code;
    }
    for (i = 0; i < element->node_count; ++i) {
        ccx_int node_index = element->node_index[i];
        if (node_index < 0 || node_index >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元节点索引无效");
            return error->code;
        }
        if (!model->nodes[node_index].nodal_thickness_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "使用 NODAL THICKNESS 的截面缺少节点 %" PRId64
                          " 的厚度定义（单元 %" PRId64 "）",
                          model->nodes[node_index].id, element->id);
            return error->code;
        }
        thicknesses[i] = model->nodes[node_index].nodal_thickness;
    }
    return CCX_OK;
}

/*
 * 为单元集合中的点质量单元设置质量值。
 * model：模型；elset_name：点质量单元集合；mass：质量值；error：错误对象。
 * 返回值：成功返回 CCX_OK，质量非法、集合无效、含非 MASS 单元或重复定义时
 * 返回相应错误码。函数先完整校验全部成员再写入，避免部分修改。
 */
int ccx_model_set_mass(CcxModel *model, const char *elset_name,
                       double mass, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;

    if (!(mass > 0.0) || !isfinite(mass)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*MASS 质量必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*MASS 引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "*MASS 集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_MASS) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MASS 只能赋予 MASS 点质量单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].mass_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*MASS 质量定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].mass_defined = 1;
        model->elements[element_index].mass_value = mass;
    }
    return CCX_OK;
}

/*
 * 校验所有启用 NODAL THICKNESS 的壳及二维平面实体截面：截面内每个单元的
 * 全部节点必须已由 *NODAL THICKNESS 定义正有限厚度。
 * model：模型；error：错误对象。
 * 返回值：全部满足返回 CCX_OK，否则返回 CCX_ERR_INPUT。
 */
int ccx_model_validate_nodal_thickness_sections(const CcxModel *model,
                                                CcxError *error)
{
    size_t i;
    size_t j;
    int k;

    for (i = 0; i < (size_t)model->section_count; ++i) {
        const CcxSection *section = &model->sections[i];
        if ((section->kind != CCX_SECTION_SHELL &&
             section->kind != CCX_SECTION_SOLID) ||
            !section->nodal_thickness) {
            continue;
        }
        for (j = 0; j < (size_t)model->element_count; ++j) {
            const CcxElement *element = &model->elements[j];
            const CcxElementTypeInfo *info;

            if ((size_t)element->section_index != i) {
                continue;
            }
            info = ccx_element_type_info(element->type);
            if (section->kind == CCX_SECTION_SOLID &&
                (info == NULL || info->category != CCX_CATEGORY_SOLID ||
                 info->dimension != 2 ||
                 ccx_element_type_is_axisymmetric(info->type))) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "NODAL THICKNESS 的 *SOLID SECTION 仅支持二维"
                              "平面应力/平面应变实体（CPS/CPE）：%" PRId64,
                              element->id);
                return error->code;
            }
            for (k = 0; k < element->node_count; ++k) {
                ccx_int node_index = element->node_index[k];
                if (node_index < 0 || node_index >= model->node_count) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "单元节点索引无效");
                    return error->code;
                }
                if (!model->nodes[node_index].nodal_thickness_defined) {
                    ccx_error_set(
                        error, CCX_ERR_INPUT, 0,
                        "使用 NODAL THICKNESS 的截面缺少节点 %" PRId64
                        " 的厚度定义（单元 %" PRId64 "）",
                        model->nodes[node_index].id, element->id);
                    return error->code;
                }
                if (!(model->nodes[node_index].nodal_thickness > 0.0) ||
                    !isfinite(model->nodes[node_index].nodal_thickness)) {
                    ccx_error_set(
                        error, CCX_ERR_INPUT, 0,
                        "节点厚度必须为正的有限数：%" PRId64,
                        model->nodes[node_index].id);
                    return error->code;
                }
            }
        }
    }
    return CCX_OK;
}

/*
 * 为单元集合中的弹簧单元设置线性刚度与方向自由度。
 * model：模型；elset_name：弹簧单元集合；dof1、dof2：SPRING1/2 的自由度编号，
 * SPRINGA 传 0；stiffness：弹簧刚度；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_spring(CcxModel *model, const char *elset_name,
                         int dof1, int dof2, double stiffness, CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int status;

    if (!(stiffness > 0.0) || !isfinite(stiffness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "弹簧刚度必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "弹簧定义引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_SPRING) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "弹簧定义只能赋予弹簧单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_SPRINGA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRINGA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_SPRING1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "SPRING1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "SPRING2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        status = model->elements[element_index].spring_defined;
        if (status) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "弹簧定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        model->elements[element_index].spring_defined = 1;
        model->elements[element_index].spring_stiffness = stiffness;
        model->elements[element_index].spring_dof1 = dof1;
        model->elements[element_index].spring_dof2 = dof2;
    }
    return CCX_OK;
}

/*
 * 向模型加入薄膜截面并绑定薄膜单元集合。
 * model：模型；elset_name：薄膜单元集合名称；material_name：材料名称；
 * thickness：薄膜厚度，必须为正的有限数；error：错误对象。
 * 返回值：成功返回 CCX_OK；集合或材料不存在/为空、集合包含非薄膜单元、
 * 单元截面重复定义或厚度无效时返回相应错误码。
 * 薄膜截面保存 kind=CCX_SECTION_MEMBRANE、dimension=2、area=thickness，
 * offset 固定为 0，不引用材料方向。
 */
int ccx_model_add_membrane_section(CcxModel *model, const char *elset_name,
                                   const char *material_name, double thickness,
                                   CcxError *error)
{
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;
    int status;
    CcxSection *section;

    if (!(thickness > 0.0) || !isfinite(thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜截面厚度必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "薄膜截面引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    material_index = ccx_model_find_material(model, material_name);
    if (material_index == CCX_INDEX_NONE) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "薄膜截面引用了不存在的材料：%s",
                      material_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元集合引用了不存在的单元");
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_MEMBRANE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "薄膜截面只能赋予薄膜单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    status = reserve_array((void **)&model->sections, &model->section_capacity,
                           model->section_count + 1, sizeof(*model->sections),
                           "截面数组", error);
    if (status != CCX_OK) {
        return status;
    }
    section = &model->sections[model->section_count];
    memset(section, 0, sizeof(*section));
    section->material_index = material_index;
    section->orientation_index = CCX_INDEX_NONE;
    section->kind = CCX_SECTION_MEMBRANE;
    section->dimension = 2;
    section->area = thickness;
    section->offset = 0.0;
    snprintf(section->elset, sizeof(section->elset), "%s", elset_name);
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        model->elements[element_index].section_index =
            (ccx_int)model->section_count;
    }
    ++model->section_count;
    return CCX_OK;
}

/*
 * 判断模型中是否存在薄膜单元。
 * model：模型；返回值：存在 M3D3/M3D4/M3D8 返回 1，否则返回 0。
 */
int ccx_model_has_membrane(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElementTypeInfo *info =
            ccx_element_type_info(model->elements[i].type);
        if (info != NULL && info->category == CCX_CATEGORY_MEMBRANE) {
            return 1;
        }
    }
    return 0;
}
