/*
 * 模型数据：GAPUNI 间隙参数源文件。
 */

#include "model_internal.h"

/*
 * 把 *GAP 参数写入单元集合中的全部 GAPUNI 单元。
 * model：模型；elset_name：单元集合名称；clearance：初始间隙（可正可负）；
 * normal：三个法向分量（按输入原样使用，不要求归一化）；stiffness：弹簧常数；
 * infinity_force：大间隙张拉极限力；error：错误对象。
 * 返回值：成功返回 CCX_OK；参数非有限/零法向/非正刚度或极限力、集合不存在
 * 或为空、集合含非 GAPUNI 单元或同一单元重复定义时返回相应错误码。
 * 先完成全部校验再写入，失败时不修改任何单元。
 */
int ccx_model_set_gap(CcxModel *model, const char *elset_name,
                      double clearance, const double normal[3],
                      double stiffness, double infinity_force,
                      CcxError *error)
{
    ccx_int set_index;
    size_t i;
    double norm_squared;
    int k;

    if (model == NULL || elset_name == NULL || normal == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "*GAP 定义参数为空");
        return error->code;
    }
    if (!isfinite(clearance)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*GAP 初始间隙必须为有限数");
        return error->code;
    }
    norm_squared = 0.0;
    for (k = 0; k < 3; ++k) {
        if (!isfinite(normal[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*GAP 法向分量必须为有限数");
            return error->code;
        }
        norm_squared += normal[k] * normal[k];
    }
    if (!(norm_squared > 0.0) || !isfinite(norm_squared)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "*GAP 法向向量不能为零");
        return error->code;
    }
    if (!isfinite(stiffness) || !(stiffness > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*GAP 弹簧常数必须为正的有限数");
        return error->code;
    }
    if (!isfinite(infinity_force) || !(infinity_force > 0.0)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*GAP 大间隙极限力必须为正的有限数");
        return error->code;
    }
    set_index = ccx_model_find_element_set(model, elset_name);
    if (set_index == CCX_INDEX_NONE ||
        model->element_sets[set_index].count == 0) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "*GAP 引用了不存在或为空的单元集合：%s", elset_name);
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        ccx_int element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        const CcxElementTypeInfo *info;

        if (element_index == CCX_INDEX_NONE) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*GAP 集合引用了不存在的单元：%" PRId64,
                          model->element_sets[set_index].ids[i]);
            return error->code;
        }
        info = ccx_element_type_info(model->elements[element_index].type);
        if (info == NULL || info->category != CCX_CATEGORY_GAP) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "*GAP 只能赋予 GAPUNI 间隙单元：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
        if (model->elements[element_index].gap_defined) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "GAPUNI 间隙定义重复：%" PRId64,
                          model->elements[element_index].id);
            return error->code;
        }
    }
    for (i = 0; i < (size_t)model->element_sets[set_index].count; ++i) {
        ccx_int element_index = ccx_model_find_element(
            model, model->element_sets[set_index].ids[i]);
        CcxElement *element = &model->elements[element_index];

        element->gap_defined = 1;
        element->gap_clearance = clearance;
        element->gap_normal[0] = normal[0];
        element->gap_normal[1] = normal[1];
        element->gap_normal[2] = normal[2];
        element->gap_stiffness = stiffness;
        element->gap_infinity_force = infinity_force;
    }
    return CCX_OK;
}
