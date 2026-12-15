/*
 * 模型数据：model_section 源文件。
 */

#include "model_internal.h"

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
    ccx_int set_index;
    ccx_int material_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    int dimension = 0;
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
        !model->materials[material_index].hyperelastic_defined) {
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
        if (info->category == CCX_CATEGORY_MASS) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "MASS 点质量单元不需要也不接受 *SOLID SECTION：%" PRId64,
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
        if (model->elements[element_index].section_index != CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "单元截面重复定义：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    if (dimension != 3 && (!(area > 0.0) || !isfinite(area))) {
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
    section->kind = CCX_SECTION_SOLID;
    section->dimension = dimension;
    section->area = (dimension == 3) ? 1.0 : area;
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
                          "使用 NODAL THICKNESS 的壳截面缺少节点 %" PRId64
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
 * 校验所有启用 NODAL THICKNESS 的壳截面：截面内每个壳单元的全部节点必须
 * 已由 *NODAL THICKNESS 定义厚度。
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
        if (section->kind != CCX_SECTION_SHELL ||
            !section->nodal_thickness) {
            continue;
        }
        for (j = 0; j < (size_t)model->element_count; ++j) {
            const CcxElement *element = &model->elements[j];
            if ((size_t)element->section_index != i) {
                continue;
            }
            for (k = 0; k < element->node_count; ++k) {
                ccx_int node_index = element->node_index[k];
                if (!model->nodes[node_index].nodal_thickness_defined) {
                    ccx_error_set(
                        error, CCX_ERR_INPUT, 0,
                        "使用 NODAL THICKNESS 的壳截面缺少节点 %" PRId64
                        " 的厚度定义（单元 %" PRId64 "）",
                        model->nodes[node_index].id, element->id);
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
 * 为单元集合中的阻尼器单元设置线性阻尼系数。
 * model：模型；elset_name：阻尼器单元集合；dof1、dof2：方向自由度；
 * coefficient：阻尼系数；error：错误对象。静态分析中阻尼器不产生刚度。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_model_set_dashpot(CcxModel *model, const char *elset_name,
                          int dof1, int dof2, double coefficient,
                          CcxError *error)
{
    ccx_int set_index;
    ccx_int element_index;
    const CcxElementTypeInfo *info;
    size_t i;

    if (!(coefficient > 0.0) || !isfinite(coefficient)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼系数必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "阻尼器定义引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_DASHPOT) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "阻尼器定义只能赋予阻尼器单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (info->type == CCX_ELEMENT_DASHPOTA) {
            if (dof1 != 0 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOTA 不接受方向自由度行");
                return error->code;
            }
        } else if (info->type == CCX_ELEMENT_DASHPOT1) {
            if (dof1 < 1 || dof1 > 6 || dof2 != 0) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "DASHPOT1 需要一个 1 到 6 的方向自由度");
                return error->code;
            }
        } else if (dof1 < 1 || dof1 > 6 || dof2 < 1 || dof2 > 6) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "DASHPOT2 需要两个 1 到 6 的方向自由度");
            return error->code;
        }
        if (model->elements[element_index].dashpot_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0, "阻尼器定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        model->elements[element_index].dashpot_defined = 1;
        model->elements[element_index].dashpot_coefficient = coefficient;
        model->elements[element_index].dashpot_dof1 = dof1;
        model->elements[element_index].dashpot_dof2 = dof2;
    }
    return CCX_OK;
}
