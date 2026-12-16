/*
 * 接触与绑定：contact_geometry_dim 源文件。
 */

#include "contact_internal.h"

/*
 * 判断接触面所属单元的几何维数并检查二维/三维及轴对称/平面一致性。
 * model：模型；surface：待检查面；planar：输出是否二维平面/轴对称接触；
 * axisymmetric：输出二维面是否轴对称；determined：输出是否找到相关单元；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，单元类别混合或类型无效返回相应错误码。
 * 对面表面检查面记录的单元；对节点面检查包含面节点的实体/壳单元。
 */
int contact_surface_planar_dimension(const CcxModel *model,
                                     const CcxSurface *surface,
                                     int *planar, int *axisymmetric,
                                     int *determined, CcxError *error)
{
    int saw_planar = 0;
    int saw_spatial = 0;
    int axisym_defined = 0;
    int is_axisym = 0;
    int found_element = 0;
    size_t i;

    *planar = 0;
    *axisymmetric = 0;
    if (determined != NULL) {
        *determined = 0;
    }
    if (model == NULL || surface == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "接触面维数检查输入为空");
        return error->code;
    }
    if (surface->face_count > 0 && surface->faces != NULL) {
        for (i = 0; i < (size_t)surface->face_count; ++i) {
            const CcxSurfaceFace *face = &surface->faces[i];
            const CcxElement *element;
            const CcxElementTypeInfo *info;

            if (face->element_index < 0 ||
                (size_t)face->element_index >= (size_t)model->element_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触面 %s 引用了不存在的单元",
                              surface->name);
                return error->code;
            }
            element = &model->elements[face->element_index];
            info = ccx_element_type_info(element->type);
            if (info == NULL) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "接触面 %s 包含无效单元类型", surface->name);
                return error->code;
            }
            if ((info->category == CCX_CATEGORY_SOLID) ||
                info->category == CCX_CATEGORY_SHELL) {
                found_element = 1;
            }
            if (info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 2) {
                int ax = ccx_element_type_is_axisymmetric(element->type);
                if (saw_spatial) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合二维和三维单元",
                                  surface->name);
                    return error->code;
                }
                if (axisym_defined && ax != is_axisym) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合平面和轴对称单元",
                                  surface->name);
                    return error->code;
                }
                axisym_defined = 1;
                is_axisym = ax;
                saw_planar = 1;
            } else if ((info->category == CCX_CATEGORY_SOLID &&
                        info->dimension == 3) ||
                       info->category == CCX_CATEGORY_SHELL) {
                if (saw_planar) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合二维和三维单元",
                                  surface->name);
                    return error->code;
                }
                saw_spatial = 1;
            }
        }
    } else {
        for (i = 0; i < (size_t)model->element_count; ++i) {
            const CcxElement *element = &model->elements[i];
            const CcxElementTypeInfo *info =
                ccx_element_type_info(element->type);
            int contains = 0;
            size_t j;
            size_t k;

            if (info == NULL) {
                continue;
            }
            if (!((info->category == CCX_CATEGORY_SOLID) ||
                  info->category == CCX_CATEGORY_SHELL)) {
                continue;
            }
            for (j = 0;
                 j < (size_t)surface->node_count && !contains; ++j) {
                for (k = 0; k < (size_t)element->node_count; ++k) {
                    if (element->node_index[k] ==
                        surface->node_indices[j]) {
                        contains = 1;
                        break;
                    }
                }
            }
            if (!contains) {
                continue;
            }
            found_element = 1;
            if (info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 2) {
                int ax = ccx_element_type_is_axisymmetric(element->type);
                if (saw_spatial) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合二维和三维单元",
                                  surface->name);
                    return error->code;
                }
                if (axisym_defined && ax != is_axisym) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合平面和轴对称单元",
                                  surface->name);
                    return error->code;
                }
                axisym_defined = 1;
                is_axisym = ax;
                saw_planar = 1;
            } else {
                if (saw_planar) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "接触面 %s 不能混合二维和三维单元",
                                  surface->name);
                    return error->code;
                }
                saw_spatial = 1;
            }
        }
    }
    *planar = saw_planar;
    *axisymmetric = saw_planar ? is_axisym : 0;
    if (determined != NULL) {
        *determined = found_element;
    }
    return CCX_OK;
}

