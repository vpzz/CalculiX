/*
 * 几何非线性静力分析：nlgeom 源文件。
 */

#include "nlgeom_internal.h"

static int nl_model_has_t3d3(const CcxModel *model);

/*
 * 判断模型中是否存在绑定的接触面相互作用。
 * model：模型。
 * 返回值：存在 PRESSURE-OVERCLOSURE=TIED 的相互作用返回 1，否则返回 0。
 */
static int model_has_tied_interaction(const CcxModel *model)
{
    ccx_int i;

    for (i = 0; i < model->interaction_count; ++i) {
        if (model->interactions[i].behavior_tied) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在塑性或蠕变材料定义。
 * model：模型。
 * 返回值：存在 *PLASTIC 或 *CREEP 材料返回 1，否则返回 0。
 * 二维实体的几何非线性只新开放超弹性材料，模型中出现塑性或蠕变材料时
 * 仍需明确拒绝，避免与二维超弹性或线弹性大变形路径静默混合。
 */
static int model_has_plastic_or_creep(const CcxModel *model)
{
    ccx_int i;

    for (i = 0; i < model->material_count; ++i) {
        if (model->materials[i].plastic_defined ||
            model->materials[i].creep_defined) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在 Johnson-Cook 率相关塑性材料。
 * model：模型。
 * 返回值：存在 Johnson-Cook *PLASTIC 材料返回 1，否则返回 0。
 */
static int model_has_johnson_cook(const CcxModel *model)
{
    ccx_int i;

    for (i = 0; i < model->material_count; ++i) {
        if (ccx_material_is_johnson_cook(&model->materials[i])) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断模型中是否存在 Mohr-Coulomb 材料。
 * model：模型。
 * 返回值：存在 *MOHR COULOMB 材料返回 1，否则返回 0。
 */
static int model_has_mohr_coulomb(const CcxModel *model)
{
    ccx_int i;

    for (i = 0; i < model->material_count; ++i) {
        if (model->materials[i].mohr_coulomb_defined) {
            return 1;
        }
    }
    return 0;
}

/*
 * 判断分析步是否实际施加了非零节点温度变化。
 * model：模型；spec：分析请求（提供节点温度目标值）。
 * 返回值：存在目标温度与节点初始温度不同的记录返回 1，否则返回 0。
 * 目标温度与初始温度完全相等时温差不产生热应变，可用于兼容只带恒定
 * 温度场的二维几何非线性输入。
 */
static int nl_temperature_change_present(const CcxModel *model,
                                         const CcxAnalysisSpec *spec)
{
    ccx_int i;

    for (i = 0; i < spec->temperature_count; ++i) {
        const CcxTemperatureEntry *entry = &spec->temperatures[i];

        if (entry->node_index < 0 ||
            (size_t)entry->node_index >= (size_t)model->node_count) {
            return 1;
        }
        if (!isfinite(entry->value) ||
            entry->value !=
                model->nodes[entry->node_index].initial_temperature) {
            return 1;
        }
    }
    return 0;
}

/*
 * 检查模型在几何或材料非线性增量静力分析下的适用条件。
 * model：模型；spec：分析请求；error：错误对象。
 * 返回值：适用返回 CCX_OK，否则返回相应错误码。
 */
static int nl_validate_geometry(const CcxModel *model,
                                const CcxAnalysisSpec *spec,
                                CcxError *error)
{
    ccx_int i;
    int status;
    int has_material_nonlinear = ccx_model_has_material_nonlinearity(model);
    int has_plastic_or_creep = model_has_plastic_or_creep(model);
    int small_strain_material = (!spec->nlgeom && has_material_nonlinear);
    int has_contact_constraint =
        (model->contact_pair_count > 0 || model->tie_count > 0 ||
         model_has_tied_interaction(model)) ? 1 : 0;
    int has_tied_constraint =
        (model->tie_count > 0 || model_has_tied_interaction(model)) ? 1 : 0;
    int contact_dimension = 0;
    int has_johnson_cook = model_has_johnson_cook(model);
    int has_temperature_change =
        nl_temperature_change_present(model, spec);

    status = ccx_analysis_validate_model(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    if (has_johnson_cook && spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Johnson-Cook 塑性不支持 NLGEOM 几何非线性");
        return error->code;
    }
    for (i = 0; i < model->material_count; ++i) {
        if (model->materials[i].expansion_defined &&
            model->materials[i].expansion_type !=
                CCX_EXPANSION_ISOTROPIC) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "各向异性热膨胀仅支持线性静力，不支持非线性静力"
                          "（含几何、材料、接触或绑定非线性）：%s",
                          model->materials[i].name);
            return error->code;
        }
    }
    for (i = 0; i < model->material_count; ++i) {
        if (model->materials[i].elastic_type != CCX_ELASTIC_ISOTROPIC) {
            if (spec->nlgeom) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性不支持 "
                              "NLGEOM 几何非线性：%s",
                              model->materials[i].name);
                return error->code;
            }
            if (model->materials[i].creep_defined) {
                if (model->materials[i].plastic_defined &&
                    model->materials[i].plastic_hardening !=
                        CCX_PLASTIC_HARDENING_ISOTROPIC) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "各向异性/正交各向异性/工程常数线弹性与 "
                                  "*PLASTIC 非各向同性硬化和 *CREEP 组合"
                                  "不支持：%s", model->materials[i].name);
                    return error->code;
                }
            }
            if (model->materials[i].hyperelastic_defined ||
                model->materials[i].hyperfoam_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "各向异性/正交各向异性/工程常数线弹性不支持与"
                              "超弹性组合：%s",
                              model->materials[i].name);
                return error->code;
            }
        }
    }
    for (i = 0; i < model->amplitude_count; ++i) {
        if (model->amplitudes[i].point_count <= 0 ||
            model->amplitudes[i].points == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "振幅曲线没有数据点");
            return error->code;
        }
    }
    for (i = 0; i < model->load_count; ++i) {
        if (model->loads[i].amplitude_index < -1 ||
            model->loads[i].amplitude_index >= model->amplitude_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "集中载荷振幅索引无效");
            return error->code;
        }
    }
    for (i = 0; i < model->dload_count; ++i) {
        if (model->dloads[i].amplitude_index < -1 ||
            model->dloads[i].amplitude_index >= model->amplitude_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "分布载荷振幅索引无效");
            return error->code;
        }
    }
    for (i = 0; i < model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxElementTypeInfo *info = ccx_element_type_info(element->type);
        const CcxMaterial *material = NULL;
        int material_nonlinear = 0;

        if (element->removed) {
            continue;
        }
        if (info == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "单元类型无效");
            return error->code;
        }
        if (info->category == CCX_CATEGORY_MASS) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "几何非线性、材料非线性或接触/绑定静力分析暂不支持 "
                          "MASS 点质量单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_DCOUP) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "DCOUP3D 分布耦合不支持几何非线性、材料非线性或"
                          "接触/绑定静力分析：%" PRId64, element->id);
            return error->code;
        }
        if (element->type == CCX_ELEMENT_C3D8I) {
            if (has_material_nonlinear) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "C3D8I 不协调模式实体单元不支持材料非线性"
                              "（塑性、蠕变、Johnson-Cook 或超弹性）：%" PRId64,
                              element->id);
                return error->code;
            }
            if (has_contact_constraint) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "C3D8I 不协调模式实体单元不支持接触或绑定组合：%"
                              PRId64,
                              element->id);
                return error->code;
            }
        }
        if (info->category != CCX_CATEGORY_SPRING &&
            info->category != CCX_CATEGORY_DASHPOT &&
            element->section_index >= 0 &&
            element->section_index < model->section_count) {
            const CcxSection *section = &model->sections[element->section_index];
            if (section->material_index >= 0 &&
                section->material_index < model->material_count) {
                material = &model->materials[section->material_index];
                material_nonlinear = ccx_material_is_nonlinear(material);
            }
            if (material != NULL &&
                material->elastic_type != CCX_ELASTIC_ISOTROPIC) {
                if (has_contact_constraint) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "各向异性/正交各向异性/工程常数线弹性暂不"
                                  "支持接触或绑定：%" PRId64,
                                  element->id);
                    return error->code;
                }
                if (material->plastic_defined) {
                    if (material->plastic_hardening ==
                        CCX_PLASTIC_HARDENING_JOHNSON_COOK) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "各向异性/正交各向异性/工程常数线弹性不"
                                      "支持 Johnson-Cook *PLASTIC：%" PRId64,
                                      element->id);
                        return error->code;
                    }
                    if (info->category != CCX_CATEGORY_SOLID ||
                        info->dimension != 3) {
                        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                      "各向异性/正交各向异性/工程常数线弹性与 "
                                      "*PLASTIC 组合仅支持三维实体小应变静力：%"
                                      PRId64,
                                      element->id);
                        return error->code;
                    }
                } else if (info->category != CCX_CATEGORY_SOLID ||
                           info->dimension != 3) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "非线性静力中的各向异性/正交各向异性/工程"
                                  "常数线弹性仅支持三维实体：%" PRId64,
                                  element->id);
                    return error->code;
                }
            }
            if (has_contact_constraint &&
                material != NULL && ccx_material_is_johnson_cook(material) &&
                !(info->category == CCX_CATEGORY_SOLID &&
                  info->dimension == 2 && !spec->nlgeom &&
                  !has_tied_constraint)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "Johnson-Cook 塑性不支持接触或绑定组合");
                return error->code;
            }
            if (info->category == CCX_CATEGORY_SOLID &&
                info->dimension == 2 &&
                section->orientation_index != CCX_INDEX_NONE &&
                material != NULL && ccx_material_is_johnson_cook(material)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维 Johnson-Cook 塑性不支持材料方向组合：%"
                              PRId64,
                              element->id);
                return error->code;
            }
        }
        if (info->category == CCX_CATEGORY_MEMBRANE) {
            if (has_contact_constraint) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "薄膜单元不支持接触或绑定组合：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material == NULL || !material->elastic_defined ||
                material->elastic_type != CCX_ELASTIC_ISOTROPIC ||
                ccx_material_is_nonlinear(material) ||
                material->plastic_defined || material->creep_defined ||
                material->johnson_cook_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "几何非线性薄膜单元只支持各向同性线弹性材料：%"
                              PRId64,
                              element->id);
                return error->code;
            }
            if (material->expansion_defined &&
                !ccx_material_expansion_is_isotropic(material)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "薄膜单元只支持各向同性热膨胀：%" PRId64,
                              element->id);
                return error->code;
            }
        }
        if (has_contact_constraint &&
            info->category != CCX_CATEGORY_SOLID) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "接触或绑定只支持三维实体或二维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (info->category == CCX_CATEGORY_SOLID && info->dimension == 2) {
            if (spec->nlgeom) {
                if (!nl_solid_2d_nlgeom_supported(element->type)) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "二维实体的几何非线性只支持平面应变 "
                                  "CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力 "
                                  "CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称 "
                                  "CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 单元：%"
                                  PRId64,
                                  element->id);
                    return error->code;
                }
                if (has_plastic_or_creep) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "二维实体的几何非线性暂不支持塑性或蠕变"
                                  "材料：%" PRId64,
                                  element->id);
                    return error->code;
                }
                if (has_contact_constraint) {
                    if (material_nonlinear) {
                        ccx_error_set(
                            error, CCX_ERR_UNSUPPORTED, 0,
                            "二维实体的几何非线性接触或绑定暂不支持"
                            "材料非线性：%"
                            PRId64,
                            element->id);
                        return error->code;
                    }
                    if (element->section_index >= 0 &&
                        (size_t)element->section_index <
                            (size_t)model->section_count &&
                        model->sections[element->section_index]
                                .orientation_index != CCX_INDEX_NONE) {
                        ccx_error_set(
                            error, CCX_ERR_UNSUPPORTED, 0,
                            "二维实体的几何非线性接触或绑定暂不支持"
                            "材料方向：%"
                            PRId64,
                            element->id);
                        return error->code;
                    }
                    if (has_tied_constraint && has_temperature_change) {
                        ccx_error_set(
                            error, CCX_ERR_UNSUPPORTED, 0,
                            "二维实体的几何非线性绑定（TIE）暂不支持温度"
                            "载荷：%" PRId64,
                            element->id);
                        return error->code;
                    }
                }
            } else if (has_material_nonlinear &&
                       !nl_solid_2d_material_supported(element->type)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体的材料非线性静力只支持平面应变 "
                              "CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力 "
                              "CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称 "
                              "CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 单元：%" PRId64,
                              element->id);
                return error->code;
            } else if (has_contact_constraint) {
                /*
                 * 小应变二维接触可与已支持的二维材料非线性（J2、软化、
                 * Norton 蠕变等）组合；绑定（TIE）在同一小应变范围内
                 * 支持线弹性与已支持材料非线性，但 Johnson-Cook 与绑定
                 * 组合仍由上方规则拒绝，温度载荷组合也继续明确拒绝。
                 */
                if (spec->temperature_count > 0) {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "二维实体的接触或绑定暂不支持温度载荷：%"
                                  PRId64,
                                  element->id);
                    return error->code;
                }
            }
        }
        if (has_contact_constraint &&
            info->category == CCX_CATEGORY_SOLID) {
            if (contact_dimension == 0) {
                contact_dimension = info->dimension;
            } else if (contact_dimension != info->dimension) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "接触或绑定模型不能混合二维和三维实体单元：%"
                              PRId64,
                              element->id);
                return error->code;
            }
        }
        if (spec->temperature_count > 0 &&
            info->category == CCX_CATEGORY_SPRING) {
            int curve_temperature_dependent = 0;

            if (element->spring_nonlinear &&
                element->spring_curve_index >= 0 &&
                element->spring_curve_index < model->spring_curve_count &&
                model->spring_curves[element->spring_curve_index]
                    .temperature_dependent) {
                curve_temperature_dependent = 1;
            }
            if (!curve_temperature_dependent) {
                ccx_error_set(
                    error, CCX_ERR_UNSUPPORTED, 0,
                    element->spring_nonlinear
                        ? "非线性静力温度载荷不支持常值非线性弹簧曲线"
                          "（连接单元曲线无温度列）：%" PRId64
                        : "非线性静力温度载荷不支持线性弹簧等连接单元：%" PRId64,
                    element->id);
                return error->code;
            }
            if (has_contact_constraint) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非线性静力非实体单元温度载荷暂不支持与接触或"
                              "绑定组合：%" PRId64,
                              element->id);
                return error->code;
            }
        } else if (spec->temperature_count > 0 &&
                   !(info->category == CCX_CATEGORY_SOLID &&
                     info->dimension == 2 && spec->nlgeom &&
                     !has_temperature_change)) {
            int temperature_category_supported =
                ((info->category == CCX_CATEGORY_SOLID &&
                  (info->dimension == 3 ||
                   (info->dimension == 2 &&
                    nl_solid_2d_material_supported(element->type)))) ||
                 info->category == CCX_CATEGORY_TRUSS ||
                 info->category == CCX_CATEGORY_BEAM ||
                 info->category == CCX_CATEGORY_SHELL ||
                 info->category == CCX_CATEGORY_MEMBRANE) ? 1 : 0;

            if (!temperature_category_supported) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非线性静力温度载荷暂不支持该单元类型或连接单元：%" PRId64,
                              element->id);
                return error->code;
            }
            if (info->category != CCX_CATEGORY_SOLID &&
                has_contact_constraint) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "非线性静力非实体单元温度载荷暂不支持与接触或绑定组合：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material == NULL || !material->expansion_defined) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "非线性静力温度载荷需要材料定义 *EXPANSION：%" PRId64,
                              element->id);
                return error->code;
            }
            if (material->hyperelastic_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "超弹性材料暂不支持温度载荷：%" PRId64,
                              element->id);
                return error->code;
            }
        }
        if (!spec->nlgeom &&
            (model->contact_pair_count > 0 || model->tie_count > 0) &&
            (info->category != CCX_CATEGORY_SOLID ||
             (info->dimension != 3 && info->dimension != 2))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "未启用 NLGEOM 的接触或绑定只支持三维实体或二维实体"
                          "单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material_nonlinear &&
            (info->category != CCX_CATEGORY_SOLID ||
             (info->dimension != 3 && info->dimension != 2))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "材料非线性（塑性、超弹性或蠕变）只支持三维实体或二维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material != NULL && ccx_material_is_johnson_cook(material) &&
            (info->category != CCX_CATEGORY_SOLID ||
             (info->dimension != 3 &&
              !(info->dimension == 2 &&
                nl_solid_2d_material_supported(element->type))))) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "Johnson-Cook 塑性仅支持三维实体或平面应变/平面应力/"
                          "轴对称二维实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
        if (material_nonlinear && info->category == CCX_CATEGORY_SOLID &&
            info->dimension == 2) {
            if (!nl_solid_2d_material_supported(element->type)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体的材料非线性只支持平面应变 "
                              "CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力 "
                              "CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称 "
                              "CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 单元：%" PRId64,
                              element->id);
                return error->code;
            }
        }
        if (material != NULL && material->hyperelastic_defined &&
            !spec->nlgeom) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "*HYPERELASTIC/*HYPERFOAM 需要与 "
                          "*STEP,NLGEOM 一起使用");
            return error->code;
        }
        if (small_strain_material &&
            info->category != CCX_CATEGORY_SOLID) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "材料非线性静力未启用 *NLGEOM 时只支持实体单元：%" PRId64,
                          element->id);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 判断多点约束方程项是否引用了带非零指定位移的固定自由度。
 * model：模型。返回值：存在此类引用返回 1，否则返回 0。用于仅在确实
 * 存在非零指定位移与用户方程组合冲突时拒绝计算。
 */
static int nl_equations_use_nonzero_prescribed(const CcxModel *model)
{
    ccx_int i;

    if (model == NULL) {
        return 0;
    }
    for (i = 0; i < model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        int t;

        for (t = 0; t < equation->term_count; ++t) {
            const CcxMpcTerm *term = &equation->terms[t];
            size_t c;

            for (c = 0; c < (size_t)model->constraint_count; ++c) {
                const CcxConstraint *constraint = &model->constraints[c];
                int dof = term->dof - 1;

                if (dof < 0 || dof > 5) {
                    continue;
                }
                if (constraint->node_index == term->node_index &&
                    (constraint->dof_mask &
                     (1U << (unsigned int)dof)) != 0 &&
                    constraint->prescribed[dof] != 0.0) {
                    return 1;
                }
            }
        }
    }
    return 0;
}

/*
 * 释放几何非线性求解工作区拥有的全部数组并清零。
 * workspace：待释放工作区。
 */
void nl_workspace_free(CcxNlWorkspace *workspace)
{
    ccx_int i;

    if (workspace == NULL) {
        return;
    }
    if (workspace->elements != NULL) {
        for (i = 0; i < workspace->element_count; ++i) {
            free(workspace->elements[i].local_stiffness);
        }
        free(workspace->elements);
    }
    if (workspace->expansions != NULL) {
        for (i = 0; i < (ccx_int)workspace->global_dof_count; ++i) {
            free(workspace->expansions[i].terms);
            free(workspace->expansions[i].fixed_terms);
        }
        free(workspace->expansions);
    }
    free(workspace->active);
    free(workspace->fixed);
    free(workspace->free_index);
    free(workspace->u_free);
    free(workspace->work_u);
    free(workspace->u_global);
    free(workspace->prescribed_global);
    free(workspace->prescribed_amplitude);
    free(workspace->temperature_target);
    free(workspace->temperature_start);
    free(workspace->temperature_change);
    free(workspace->temperature_total);
    free(workspace->external_global);
    free(workspace->external_free);
    free(workspace->internal_global);
    free(workspace->internal_free);
    free(workspace->residual);
    free(workspace->correction);
    free(workspace->trial_u);
    free(workspace->local_f);
    free(workspace->local_k);
    free(workspace->local_u);
    free(workspace->global_dof);
    free(workspace->entries);
    free(workspace->diagonal);
    free(workspace->history);
    free(workspace->trial_history);
    free(workspace->initial_strain);
    free(workspace->history_increments);
    free(workspace->history_times);
    free(workspace->history_iterations);
    free(workspace->history_residuals);
    ccx_contact_workspace_free(&workspace->contact);
    memset(workspace, 0, sizeof(*workspace));
}

/*
 * 在零位移参考构型下估算结构单元切线刚度最大对角值。
 * workspace：已建立单元缓存与材料历史数组的工作区；scale：输出最大对角值；
 * error：错误对象。函数调用单元内力/切线计算，不修改已提交材料历史。
 * 返回值：成功返回 CCX_OK，单元计算失败返回相应错误码。
 */
static int nl_estimate_stiffness_scale(CcxNlWorkspace *workspace,
                                       double *scale, CcxError *error)
{
    double zero_u[CCX_MAX_ELEMENT_DOFS];
    double local_total_temperature[CCX_MAX_ELEMENT_NODES];
    double maximum = 0.0;
    size_t element_index;
    int a;

    memset(zero_u, 0, sizeof(zero_u));
    for (element_index = 0;
         element_index < (size_t)workspace->element_count; ++element_index) {
        CcxNlElementCache *cache = &workspace->elements[element_index];
        const CcxMaterialHistory *history = NULL;
        int local_dof_count = cache->local_dof_count;
        int status;
        int dof;

        if (cache->info == NULL) {
            continue;
        }
        if (cache->integration_point_count > 0) {
            history = &workspace->history[cache->state_offset];
        }
        for (a = 0; a < cache->node_count; ++a) {
            local_total_temperature[a] =
                workspace->temperature_total[
                    cache->element->node_index[a]];
        }
        status = nl_element_internal(cache, zero_u, workspace->local_f,
                                     workspace->local_k, history, NULL,
                                     NULL, local_total_temperature, 0.0,
                                     0.0, error);
        if (status != CCX_OK) {
            return status;
        }
        for (dof = 0; dof < local_dof_count; ++dof) {
            double value = fabs(workspace->local_k[
                (size_t)dof * (size_t)local_dof_count + (size_t)dof]);
            if (value > maximum) {
                maximum = value;
            }
        }
    }
    if (!(maximum > 0.0) || !isfinite(maximum)) {
        maximum = 1.0;
    }
    *scale = maximum;
    return CCX_OK;
}

/*
 * 根据外载荷幅值与轴向刚度估计 T3D3 初始横向切线数值稳定系数。
 * workspace：已建立单元缓存的工作区；model：模型。
 * 返回值：无。T3D3 单元缓存的 stabilization_factor 被写入。
 * 直杆初始构型零应力横向切线奇异，稳定项仅用于 Newton 方向启动；
 * 系数按 δ ~ (F L^3/(EA))^(1/3) 的尺度选取，使初始试探位移与
 * 平衡垂度同量级，避免过强/过弱正则化导致的大量迭代。
 */
static void nl_set_truss3_stabilization(CcxNlWorkspace *workspace,
                                        const CcxModel *model)
{
    double total_force = 0.0;
    double axial_stiffness_sum = 0.0;
    double axial_stiffness_average = 0.0;
    double factor_base;
    size_t t3d3_count = 0;
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElement *element = &model->elements[i];
        const CcxNlElementCache *cache = &workspace->elements[i];

        if (element->removed || element->type != CCX_ELEMENT_T3D3 ||
            cache->section == NULL || cache->material == NULL) {
            continue;
        }
        axial_stiffness_sum += cache->material->young *
                               cache->section->area;
        ++t3d3_count;
    }
    if (t3d3_count == 0) {
        return;
    }
    axial_stiffness_average =
        axial_stiffness_sum / (double)t3d3_count;
    for (i = 0; i < (size_t)model->load_count; ++i) {
        total_force += fabs(model->loads[i].value);
    }
    for (i = 0; i < (size_t)model->dload_count; ++i) {
        const CcxDistributedLoad *load = &model->dloads[i];
        const CcxNlElementCache *cache;

        if (load->kind != CCX_DLOAD_GRAVITY ||
            load->element_index < 0 ||
            (size_t)load->element_index >= (size_t)model->element_count) {
            continue;
        }
        cache = &workspace->elements[load->element_index];
        if (cache->element == NULL ||
            cache->element->type != CCX_ELEMENT_T3D3 ||
            cache->section == NULL || cache->material == NULL) {
            continue;
        }
        total_force += cache->material->density * cache->section->area *
                       cache->truss.length * fabs(load->magnitude);
    }
    if (!(total_force > 0.0) || !isfinite(total_force) ||
        !(axial_stiffness_average > 0.0) ||
        !isfinite(axial_stiffness_average)) {
        return;
    }
    factor_base = (1.0 / 2.88) *
                  pow(total_force / axial_stiffness_average, 2.0 / 3.0);
    for (i = 0; i < (size_t)model->element_count; ++i) {
        CcxNlElementCache *cache = &workspace->elements[i];
        double factor;

        if (cache->element == NULL ||
            cache->element->type != CCX_ELEMENT_T3D3) {
            continue;
        }
        factor = factor_base;
        if (!isfinite(factor) || factor < 0.0) {
            factor = 0.0;
        } else if (factor > 1.0e-2) {
            factor = 1.0e-2;
        }
        cache->stabilization_factor = factor;
    }
}

/*
 * 初始化几何非线性求解工作区，建立自由度映射、单元缓存和参考载荷。
 * workspace：待初始化工作区；model：模型；spec：分析请求；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int nl_workspace_init(CcxNlWorkspace *workspace, const CcxModel *model,
                      const CcxAnalysisSpec *spec,
                      const double *temperature_start, CcxError *error)
{
    size_t i;
    int a;
    int status;
    size_t free_alloc;
    size_t global_alloc;
    size_t total_state = 0;
    ccx_int *dep_equation = NULL;
    unsigned char *mpc_state = NULL;

    memset(workspace, 0, sizeof(*workspace));
    workspace->model = model;
    workspace->spec = spec;
    workspace->element_count = model->element_count;
    workspace->has_c3d8i = 0;
    workspace->has_rigid_body =
        (spec->nlgeom && model->rigid_body_count > 0) ? 1 : 0;
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (model->elements[i].type == CCX_ELEMENT_C3D8I) {
            workspace->has_c3d8i = 1;
            break;
        }
    }
    status = nl_validate_geometry(model, spec, error);
    if (status != CCX_OK) {
        return status;
    }
    workspace->global_dof_count = (size_t)model->node_count * 6;
    status = ccx_analysis_build_active_mask(model, &workspace->active, error);
    if (status != CCX_OK) {
        return status;
    }
    global_alloc = workspace->global_dof_count > 0
                       ? workspace->global_dof_count
                       : 1;
    workspace->fixed = (unsigned char *)calloc(global_alloc, sizeof(*workspace->fixed));
    workspace->free_index = (ccx_int *)malloc(
        global_alloc * sizeof(*workspace->free_index));
    workspace->expansions = (NlDofExpansion *)calloc(
        global_alloc, sizeof(*workspace->expansions));
    dep_equation = (ccx_int *)malloc(
        global_alloc * sizeof(*dep_equation));
    mpc_state = (unsigned char *)calloc(global_alloc, sizeof(*mpc_state));
    if (workspace->fixed == NULL || workspace->free_index == NULL ||
        workspace->expansions == NULL || dep_equation == NULL ||
        mpc_state == NULL) {
        free(dep_equation);
        free(mpc_state);
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性自由度映射失败");
        return error->code;
    }
    if (!model->pretension.defined && model->equation_count > 0 &&
        ccx_model_has_nonzero_constraint(model) &&
        !(model->contact_pair_count > 0 &&
          !nl_equations_use_nonzero_prescribed(model)) &&
        !(spec->nlgeom && (model->rigid_body_count > 0 ||
                           model->mpc_definition_count > 0))) {
        free(dep_equation);
        free(mpc_state);
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非零指定位移暂不支持与多点约束或运动耦合同时使用");
        return error->code;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        ccx_int node = model->constraints[i].node_index;
        for (a = 0; a < 6; ++a) {
            if ((model->constraints[i].dof_mask & (1U << (unsigned int)a)) != 0) {
                workspace->fixed[(size_t)node * 6 + (size_t)a] = 1;
            }
        }
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        workspace->free_index[i] = CCX_INDEX_NONE;
        dep_equation[i] = -1;
    }
    for (i = 0; i < (size_t)model->equation_count; ++i) {
        const CcxMpcEquation *equation = &model->equations[i];
        ccx_int dependent;
        int t;

        if (equation->term_count < 2) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束方程项数无效");
            return error->code;
        }
        dependent = equation->terms[0].node_index * 6 +
                    (equation->terms[0].dof - 1);
        if (dependent < 0 ||
            (size_t)dependent >= workspace->global_dof_count ||
            !workspace->active[dependent]) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度不活动或不存在");
            return error->code;
        }
        if (workspace->fixed[dependent]) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "多点约束依赖自由度同时被 *BOUNDARY 固定");
            return error->code;
        }
        if (dep_equation[dependent] != -1) {
            free(dep_equation);
            free(mpc_state);
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "多点约束依赖自由度重复定义");
            return error->code;
        }
        for (t = 1; t < equation->term_count; ++t) {
            ccx_int other = equation->terms[t].node_index * 6 +
                            (equation->terms[t].dof - 1);
            if (other < 0 ||
                (size_t)other >= workspace->global_dof_count ||
                !workspace->active[other]) {
                free(dep_equation);
                free(mpc_state);
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "多点约束引用了不活动的自由度");
                return error->code;
            }
        }
        dep_equation[dependent] = (ccx_int)i;
    }
    workspace->free_count = 0;
    for (i = 0; i < workspace->global_dof_count; ++i) {
        if (workspace->active[i] && !workspace->fixed[i] &&
            dep_equation[i] == -1) {
            workspace->free_index[i] = (ccx_int)workspace->free_count++;
        }
    }
    if (model->pretension.defined) {
        status = nl_resolve_pretension_dependencies(
            model, dep_equation, workspace->free_index, workspace->active,
            workspace->fixed, workspace->expansions, error);
        if (status != CCX_OK) {
            free(dep_equation);
            free(mpc_state);
            return status;
        }
    } else {
        for (i = 0; i < workspace->global_dof_count; ++i) {
            if (dep_equation[i] != -1) {
                status = nl_resolve_dependent_dof(
                    model, (ccx_int)i, dep_equation, workspace->free_index,
                    workspace->active, workspace->fixed,
                    workspace->expansions, mpc_state, error);
                if (status != CCX_OK) {
                    free(dep_equation);
                    free(mpc_state);
                    return status;
                }
            }
        }
    }
    free(dep_equation);
    free(mpc_state);
    workspace->use_dense = (workspace->free_count <= 800) ? 1 : 0;
    free_alloc = workspace->free_count > 0 ? workspace->free_count : 1;
    workspace->u_free = (double *)calloc(free_alloc, sizeof(*workspace->u_free));
    workspace->work_u = (double *)calloc(free_alloc, sizeof(*workspace->work_u));
    workspace->u_global = (double *)calloc(global_alloc, sizeof(*workspace->u_global));
    workspace->prescribed_global =
        (double *)calloc(global_alloc, sizeof(*workspace->prescribed_global));
    workspace->prescribed_amplitude =
        (ccx_int *)malloc(global_alloc * sizeof(*workspace->prescribed_amplitude));
    workspace->temperature_target = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_target));
    workspace->temperature_start = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_start));
    workspace->temperature_change = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_change));
    workspace->temperature_total = (double *)calloc(
        (size_t)model->node_count > 0 ? (size_t)model->node_count : 1,
        sizeof(*workspace->temperature_total));
    workspace->external_global =
        (double *)calloc(global_alloc, sizeof(*workspace->external_global));
    workspace->external_free =
        (double *)calloc(free_alloc, sizeof(*workspace->external_free));
    workspace->internal_global =
        (double *)calloc(global_alloc, sizeof(*workspace->internal_global));
    workspace->internal_free =
        (double *)calloc(free_alloc, sizeof(*workspace->internal_free));
    workspace->residual = (double *)calloc(free_alloc, sizeof(*workspace->residual));
    workspace->correction =
        (double *)calloc(free_alloc, sizeof(*workspace->correction));
    workspace->trial_u = (double *)calloc(free_alloc, sizeof(*workspace->trial_u));
    workspace->local_f =
        (double *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->local_f));
    workspace->local_k = (double *)calloc(
        (size_t)CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS,
        sizeof(*workspace->local_k));
    workspace->local_u =
        (double *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->local_u));
    workspace->global_dof =
        (ccx_int *)calloc(CCX_MAX_ELEMENT_DOFS, sizeof(*workspace->global_dof));
    workspace->diagonal = (double *)calloc(free_alloc, sizeof(*workspace->diagonal));
    if (workspace->u_free == NULL || workspace->work_u == NULL ||
        workspace->u_global == NULL || workspace->prescribed_global == NULL ||
        workspace->prescribed_amplitude == NULL ||
         workspace->temperature_target == NULL ||
         workspace->temperature_start == NULL ||
         workspace->temperature_change == NULL ||
        workspace->temperature_total == NULL ||
        workspace->external_global == NULL ||
        workspace->external_free == NULL || workspace->internal_global == NULL ||
        workspace->internal_free == NULL || workspace->residual == NULL ||
        workspace->correction == NULL || workspace->trial_u == NULL ||
        workspace->local_f == NULL || workspace->local_k == NULL ||
        workspace->local_u == NULL || workspace->global_dof == NULL ||
        workspace->diagonal == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性工作数组失败");
        return error->code;
    }
    for (i = 0; i < workspace->global_dof_count; ++i) {
        workspace->prescribed_amplitude[i] = -1;
    }
    for (i = 0; i < (size_t)model->constraint_count; ++i) {
        const CcxConstraint *constraint = &model->constraints[i];
        for (a = 0; a < 6; ++a) {
            size_t global;
            if ((constraint->dof_mask & (1U << (unsigned int)a)) == 0) {
                continue;
            }
            global = (size_t)constraint->node_index * 6 + (size_t)a;
            workspace->prescribed_global[global] = constraint->prescribed[a];
            workspace->prescribed_amplitude[global] =
                constraint->amplitude_index[a];
            /*
             * 未连接到任何活动单元的自由度不进入自由方程；旧程序对这类
             * 自由度上的指定值不建立方程，这里同样保留记录但不参与装配。
             */
        }
    }
    for (i = 0; i < (size_t)model->node_count; ++i) {
        double initial = model->nodes[i].initial_temperature;
        double start =
            (temperature_start != NULL) ? temperature_start[i] : initial;

        workspace->temperature_start[i] = start;
        workspace->temperature_target[i] = start;
        workspace->temperature_total[i] = start;
        workspace->temperature_change[i] = start - initial;
    }
    for (i = 0; i < (size_t)spec->temperature_count; ++i) {
        workspace->temperature_target[spec->temperatures[i].node_index] =
            spec->temperatures[i].value;
    }
    workspace->has_temperature =
        (spec->temperature_count > 0 || temperature_start != NULL) ? 1 : 0;
    workspace->elements = (CcxNlElementCache *)calloc(
        workspace->element_count > 0 ? (size_t)workspace->element_count : 1,
        sizeof(*workspace->elements));
    if (workspace->elements == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配几何非线性单元缓存失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        const CcxElementTypeInfo *info;

        if (model->elements[i].removed) {
            continue;
        }
        status = nl_build_element_cache(model, (ccx_int)i,
                                        &workspace->elements[i], error);
        if (status != CCX_OK) {
            return status;
        }
        workspace->elements[i].symmetrize_tangent =
            workspace->use_dense ? 0 : 1;
        workspace->elements[i].small_strain = spec->nlgeom ? 0 : 1;
        info = workspace->elements[i].info;
        if (info != NULL && info->category == CCX_CATEGORY_SOLID) {
            const CcxQuadratureRule *rule =
                ccx_solid_quadrature(workspace->elements[i].element->type);
            workspace->elements[i].integration_point_count =
                (rule != NULL) ? rule->point_count : 0;
            workspace->elements[i].state_offset = (ccx_int)total_state;
            total_state += (size_t)workspace->elements[i].integration_point_count;
        }
    }
    nl_set_truss3_stabilization(workspace, model);
    workspace->state_count = total_state;
    workspace->history = (CcxMaterialHistory *)calloc(
        total_state > 0 ? total_state : 1, sizeof(*workspace->history));
    workspace->trial_history = (CcxMaterialHistory *)calloc(
        total_state > 0 ? total_state : 1, sizeof(*workspace->trial_history));
    workspace->initial_strain = (double *)calloc(
        (total_state > 0 ? total_state : 1) * 6,
        sizeof(*workspace->initial_strain));
    if (workspace->history == NULL || workspace->trial_history == NULL ||
        workspace->initial_strain == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0,
                      "分配积分点材料历史或初始应变数组失败");
        return error->code;
    }
    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (workspace->elements[i].integration_point_count > 0 &&
            workspace->elements[i].state_offset >= 0) {
            workspace->elements[i].initial_strain =
                workspace->initial_strain +
                (size_t)workspace->elements[i].state_offset * 6;
        }
    }
    {
        double tie_stiffness = 1.0;
        int needs_tie_stiffness = (model->tie_count > 0) ? 1 : 0;
        if (!needs_tie_stiffness) {
            ccx_int interaction_index;
            for (interaction_index = 0;
                 interaction_index < model->interaction_count;
                 ++interaction_index) {
                if (model->interactions[interaction_index].behavior_tied) {
                    needs_tie_stiffness = 1;
                    break;
                }
            }
        }
        if (needs_tie_stiffness) {
            double scale = 1.0;
            status = nl_estimate_stiffness_scale(workspace, &scale, error);
            if (status != CCX_OK) {
                return status;
            }
            tie_stiffness = 1.0e4 * scale;
        }
        status = ccx_contact_workspace_build(
            &workspace->contact, model, spec->nlgeom, tie_stiffness, error);
        if (status != CCX_OK) {
            return status;
        }
        workspace->contact.symmetric_tangent =
            workspace->use_dense ? 0 : 1;
    }
    status = nl_assemble_external_loads(workspace, 0.0, error);
    if (status != CCX_OK) {
        return status;
    }
    return CCX_OK;
}

/*
 * 用回溯线搜索寻找使残差下降的 Newton 步长。
 * workspace：工作区；u_free：当前自由方程位移；direction：Newton 修正方向；
 * residual_norm：当前残差范数；time：当前分析步时间；
 * error：错误对象。成功时把接受位移写入 workspace->trial_u。
 * 返回值：成功返回 CCX_OK，找不到下降步返回 CCX_ERR_SOLVER。
 */
static int nl_line_search(CcxNlWorkspace *workspace,
                          const double *u_free, const double *direction,
                          double residual_norm, double time,
                          CcxError *error)
{
    double alpha = 1.0;
    double trial_norm;
    size_t i;
    int max_attempts = workspace->has_c3d8i ? 16 : 60;
    int attempt;
    int status;
    int has_s2s_contact = 0;
    int line_search_controls = 0;
    int fixed_factor = 0;
    int has_mohr = model_has_mohr_coulomb(workspace->model);
    double alpha_min = 0.0;
    double alpha_max = 1.0;

    if (has_mohr || nl_model_has_t3d3(workspace->model)) {
        /*
         * 旧程序静力路径不做线搜索：直接采用完整 Newton 修正步；
         * T3D3 直杆初始横向零切线经数值稳定后也按完整 Newton 步推进，
         * 避免浅垂度构型中线搜索在残差平台上的极小步长停滞。若装配失败
         * 则由增量回退处理。
         */
        for (i = 0; i < workspace->free_count; ++i) {
            workspace->trial_u[i] = u_free[i] + direction[i];
        }
        status = nl_assemble_system(workspace, workspace->trial_u, time, 0,
                                    &trial_norm, error);
        if (status != CCX_OK) {
            return status;
        }
        if (error->code != CCX_OK) {
            ccx_error_init(error);
        }
        return CCX_OK;
    }

    for (i = 0; i < (size_t)workspace->model->contact_pair_count; ++i) {
        if (workspace->model->contact_pairs[i].type == 2) {
            has_s2s_contact = 1;
            break;
        }
    }
    if (workspace->spec->controls_line_search_defined && has_s2s_contact) {
        line_search_controls = 1;
        alpha_min = workspace->spec->controls_line_search[1];
        alpha_max = workspace->spec->controls_line_search[2];
        if (!(alpha_min > 0.0) || !isfinite(alpha_min)) {
            alpha_min = 1.0e-8;
        }
        if (!(alpha_max > 0.0) || !isfinite(alpha_max)) {
            alpha_max = 1.0;
        }
        if (alpha_min > alpha_max) {
            double swap = alpha_min;
            alpha_min = alpha_max;
            alpha_max = swap;
        }
        if (alpha > alpha_max) {
            alpha = alpha_max;
        }
        if (alpha < alpha_min) {
            alpha = alpha_min;
        }
        fixed_factor = fabs(alpha_max - alpha_min) <= 1.0e-12;
    }

    for (attempt = 0; attempt < max_attempts; ++attempt) {
        for (i = 0; i < workspace->free_count; ++i) {
            workspace->trial_u[i] =
                u_free[i] + alpha * direction[i];
        }
        status = nl_assemble_system(workspace, workspace->trial_u,
                                    time, 0, &trial_norm, error);
        if (status == CCX_OK &&
            (fixed_factor ||
             trial_norm < residual_norm * (1.0 - 1.0e-4 * alpha))) {
            if (error->code != CCX_OK) {
                ccx_error_init(error);
            }
            return CCX_OK;
        }
        if (fixed_factor) {
            break;
        }
        if (line_search_controls && alpha <= alpha_min * (1.0 + 1.0e-12)) {
            break;
        }
        alpha *= 0.5;
        if (line_search_controls && alpha < alpha_min) {
            alpha = alpha_min;
        }
    }
    if (!workspace->has_c3d8i &&
        !nl_model_has_t3d3(workspace->model)) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "非线性静力线搜索未找到残差下降步");
        return error->code;
    }
    /*
     * C3D8I 内部不协调模式在薄板弯曲初始切线步上可能出现残差暂时
     * 增大而下一迭代收敛；高刚度内部模式也使回溯到极小步长无意义，
     * 找不到下降步时退回完整 Newton 步，由最大迭代次数和增量回退控制风险。
     */
    for (i = 0; i < workspace->free_count; ++i) {
        workspace->trial_u[i] = u_free[i] + direction[i];
    }
    status = nl_assemble_system(workspace, workspace->trial_u, time, 0,
                                &trial_norm, error);
    if (status == CCX_OK) {
        if (error->code != CCX_OK) {
            ccx_error_init(error);
        }
        return CCX_OK;
    }
    ccx_error_set(error, CCX_ERR_SOLVER, 0,
                  "非线性静力线搜索未找到残差下降步");
    return error->code;
}

/*
 * 判断模型是否包含三节点二次桁架 T3D3 单元。
 * model：模型。
 * 返回值：存在 T3D3 单元返回 1，否则返回 0。
 */
static int nl_model_has_t3d3(const CcxModel *model)
{
    size_t i;

    for (i = 0; i < (size_t)model->element_count; ++i) {
        if (!model->elements[i].removed &&
            model->elements[i].type == CCX_ELEMENT_T3D3) {
            return 1;
        }
    }
    return 0;
}

/*
 * 用全 Newton 迭代求解一个固定时间的增量。
 * workspace：工作区；target_time：目标分析步时间；start_u：增量起始位移；
 * out_u：成功时输出收敛位移；iteration_count：输出本次迭代次数；error：错误对象。
 * 返回值：成功返回 CCX_OK，不收敛或矩阵奇异返回相应错误码。
 */
int nl_solve_increment(CcxNlWorkspace *workspace,
                       double target_time, const double *start_u,
                       double *out_u, int *iteration_count,
                       CcxError *error)
{
    int max_iterations = 30;
    int iteration;
    double residual_norm;
    double force_norm;
    double tolerance;
    double initial_residual = 0.0;
    int status;
    CcxSolverInfo solver_info;
    size_t i;

    if (workspace->spec->controls_i0 > 0 &&
        workspace->spec->controls_i0 <= 10000) {
        max_iterations = workspace->spec->controls_i0;
    }
    memcpy(workspace->work_u, start_u,
           workspace->free_count * sizeof(*workspace->work_u));
    for (iteration = 0;; ++iteration) {
        status = nl_assemble_system(workspace, workspace->work_u,
                                    target_time, 1, &residual_norm, error);
        if (status != CCX_OK) {
            return status;
        }
        if (iteration == 0) {
            initial_residual = residual_norm;
        }
        force_norm = nl_vector_norm(workspace->internal_free,
                                    workspace->free_count);
        {
            double external_norm = nl_vector_norm(
                workspace->external_free, workspace->free_count);
            force_norm = fmax(force_norm, external_norm);
            /*
             * 仅施加指定位移的接触模型在自由方程上没有外载荷，收敛时
             * 自由方程内力趋近于零；以接触罚刚度计算残差时坐标舍入误差
             * 会形成绝对噪声底。此处用整体内力（含固定自由度反力）的
             * 小比例作为力尺度下限，避免收敛判据严格于机器噪声。
             */
            if (external_norm <= 1.0e-14 &&
                (workspace->contact.pair_count > 0 ||
                 workspace->contact.tie_count > 0) &&
                initial_residual > 0.0) {
                /*
                 * 无自由方程外载的接触模型在平衡后接触力与弹性内力
                 * 相互抵消，残差范数分母塌缩到舍入噪声；以增量首次
                 * 装配残差作为力尺度下限，保持相对残差含义。
                 */
                force_norm = fmax(force_norm, 1.0e-2 * initial_residual);
            }
        }
        force_norm = fmax(force_norm, 1.0e-12);
        tolerance = 1.0e-8 * force_norm + 1.0e-12;
        if (workspace->absolute_residual_tolerance > tolerance) {
            tolerance = workspace->absolute_residual_tolerance;
        }
        if (residual_norm <= tolerance) {
            memcpy(out_u, workspace->work_u,
                   workspace->free_count * sizeof(*out_u));
            *iteration_count = iteration;
            return CCX_OK;
        }
        if (iteration >= max_iterations) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力 Newton 迭代超过 %d 次仍未收敛",
                          max_iterations);
            return error->code;
        }
        for (i = 0; i < workspace->free_count; ++i) {
            workspace->trial_u[i] = -workspace->residual[i];
        }
        memset(&solver_info, 0, sizeof(solver_info));
        if (workspace->use_dense) {
            status = nl_dense_solve(
                workspace->free_count, workspace->entries,
                workspace->entry_count, workspace->trial_u,
                workspace->correction, error);
            if (status != CCX_OK && nl_model_has_t3d3(workspace->model)) {
                double max_entry = 0.0;
                double shift;
                size_t entry_index;

                /*
                 * 初始直杆构型的 T3D3 切线在横向为零能模式；用仅叠加在
                 * 线性求解矩阵对角线上的小正则化获得启动方向，平衡残差
                 * 仍由精确单元内力计算，收敛解不受正则化影响。
                 */
                for (entry_index = 0;
                     entry_index < workspace->entry_count; ++entry_index) {
                    double value = fabs(
                        workspace->entries[entry_index].value);
                    if (value > max_entry) {
                        max_entry = value;
                    }
                }
                shift = max_entry * 1.0e-13;
                if (shift > 0.0 && isfinite(shift)) {
                    ccx_error_init(error);
                    status = nl_dense_solve_shifted(
                        workspace->free_count, workspace->entries,
                        workspace->entry_count, workspace->trial_u,
                        workspace->correction, shift, error);
                }
            }
        } else {
            status = ccx_solver_spooles_solve(
                (ccx_int)workspace->free_count, workspace->entries,
                workspace->entry_count, workspace->trial_u,
                workspace->correction, &solver_info, error);
        }
        if (status != CCX_OK) {
            return status;
        }
        {
            double correction_norm = nl_vector_norm(
                workspace->correction, workspace->free_count);
            double displacement_norm = nl_vector_norm(
                workspace->work_u, workspace->free_count);
            if (residual_norm <= 20.0 * tolerance &&
                correction_norm <= 1.0e-8 * fmax(1.0, displacement_norm)) {
                memcpy(out_u, workspace->work_u,
                       workspace->free_count * sizeof(*out_u));
                *iteration_count = iteration + 1;
                return CCX_OK;
            }
            /*
             * 内部不协调模式自由度的高刚度使残差可能在机器噪声附近
             * 波动；若残差已降到力尺度的小比例且位移修正已到舍入量级，
             * 视为收敛，避免线搜索/增量回退陷入残差噪声底。
             */
            if (workspace->has_c3d8i &&
                residual_norm <= 1.0e-5 * force_norm + 1.0e-12 &&
                correction_norm <= 1.0e-12 *
                                       fmax(1.0, displacement_norm)) {
                memcpy(out_u, workspace->work_u,
                       workspace->free_count * sizeof(*out_u));
                *iteration_count = iteration + 1;
                return CCX_OK;
            }
        }
        status = nl_line_search(workspace, workspace->work_u,
                                workspace->correction, residual_norm,
                                target_time, error);
        if (status != CCX_OK) {
            if (residual_norm <= 5.0 * tolerance) {
                memcpy(out_u, workspace->work_u,
                       workspace->free_count * sizeof(*out_u));
                *iteration_count = iteration + 1;
                ccx_error_init(error);
                return CCX_OK;
            }
            return status;
        }
        memcpy(workspace->work_u, workspace->trial_u,
               workspace->free_count * sizeof(*workspace->work_u));
    }
}

/*
 * 查找当前增量区间内最近的振幅曲线转折时间；对 TIME=TOTAL TIME 振幅
 * 按分析步累计总时间偏移换算为步内时间。
 * workspace：已初始化工作区；time：当前分析步时间；target：原定目标时间。
 * 返回值：不越过原定目标且晚于当前时间的最近振幅数据点时间；
 * 没有更近转折点时返回原定目标时间。
 */
double nl_next_amplitude_breakpoint(const CcxNlWorkspace *workspace,
                                    double time, double target)
{
    const CcxModel *model = workspace->model;
    double period = workspace->spec->static_time_period;
    double tolerance = 1.0e-12 * period;
    double next = target;
    ccx_int i;
    ccx_int j;

    for (i = 0; i < model->amplitude_count; ++i) {
        const CcxAmplitude *amplitude = &model->amplitudes[i];
        for (j = 0; j < amplitude->point_count; ++j) {
            double point_time = amplitude->points[j].time;

            if (amplitude->total_time) {
                point_time -= workspace->spec->amplitude_time_offset;
            }
            if (point_time <= time + tolerance) {
                continue;
            }
            if (point_time > period + tolerance) {
                break;
            }
            if (point_time < next - tolerance) {
                next = point_time;
            }
            break;
        }
    }
    return next;
}

/*
 * 追加一条收敛增量历史记录。
 * workspace：工作区；increment：增量序号；time：分析步时间；
 * iterations：本次增量迭代次数；residual：自由方程残差范数；error：错误对象。
 * 返回值：成功返回 CCX_OK，内存不足返回 CCX_ERR_MEMORY。
 */
int nl_record_history(CcxNlWorkspace *workspace, ccx_int increment,
                      double time, ccx_int iterations,
                      double residual, CcxError *error)
{
    ccx_int new_capacity;

    if (workspace->history_count == workspace->history_capacity) {
        new_capacity = (workspace->history_capacity == 0)
                           ? 16
                           : workspace->history_capacity * 2;
        if (new_capacity <= workspace->history_capacity) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0, "增量历史记录过多");
            return error->code;
        }
        workspace->history_increments = (ccx_int *)realloc(
            workspace->history_increments,
            (size_t)new_capacity * sizeof(*workspace->history_increments));
        workspace->history_times = (double *)realloc(
            workspace->history_times,
            (size_t)new_capacity * sizeof(*workspace->history_times));
        workspace->history_iterations = (ccx_int *)realloc(
            workspace->history_iterations,
            (size_t)new_capacity * sizeof(*workspace->history_iterations));
        workspace->history_residuals = (double *)realloc(
            workspace->history_residuals,
            (size_t)new_capacity * sizeof(*workspace->history_residuals));
        if (workspace->history_increments == NULL ||
            workspace->history_times == NULL ||
            workspace->history_iterations == NULL ||
            workspace->history_residuals == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性增量历史数组失败");
            return error->code;
        }
        workspace->history_capacity = new_capacity;
    }
    workspace->history_increments[workspace->history_count] = increment;
    workspace->history_times[workspace->history_count] = time;
    workspace->history_iterations[workspace->history_count] = iterations;
    workspace->history_residuals[workspace->history_count] = residual;
    ++workspace->history_count;
    return CCX_OK;
}

/*
 * 在增量收敛位移处重新计算试验材料历史并提交为已提交历史。
 * workspace：工作区；u_free：收敛位移；time：当前分析步时间；
 * committed_residual：输出提交状态下的相对自由方程残差
 * （残差范数除以内力与外载荷范数的较大值，分母下限 1.0）；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料更新或装配失败返回相应错误码。
 * 只有完整装配成功后才复制历史数组，失败时保留增量前的已提交状态。
 */
int nl_commit_trial_history(CcxNlWorkspace *workspace,
                            const double *u_free, double time,
                            double *committed_residual,
                            CcxError *error)
{
    double residual_norm = 0.0;
    int status;

    status = nl_assemble_system(workspace, u_free, time, 0, &residual_norm,
                                error);
    if (status == CCX_OK && workspace->state_count > 0) {
        memcpy(workspace->history, workspace->trial_history,
               workspace->state_count * sizeof(*workspace->history));
    }
    if (status == CCX_OK) {
        ccx_contact_commit(&workspace->contact);
    }
    if (status == CCX_OK && committed_residual != NULL) {
        double force_norm = fmax(
            nl_vector_norm(workspace->internal_free, workspace->free_count),
            nl_vector_norm(workspace->external_free, workspace->free_count));
        *committed_residual = residual_norm / fmax(force_norm, 1.0);
    }
    return status;
}

/*
 * 计算当前增量组合黏塑性材料等效蠕变率变化指标（旧程序 depvisc）。
 * workspace：求解工作区；time_increment：当前增量时间增量。
 * 返回值：全部组合黏塑性积分点上 |新等效黏塑性应变增量 -
 * dt*上一增量率| 的最大值；无组合材料时返回 0。
 * 该指标用于 *VISCO,CETOL 收敛判据：超过 CETOL 时在非 DIRECT 自适应步中
 * 折减时间增量重新求解，使粗步长蠕变增量的变化受控。
 */
static double nl_viscoplastic_rate_change(const CcxNlWorkspace *workspace,
                                          double time_increment)
{
    double maximum = 0.0;
    ccx_int element_index;

    if (workspace == NULL || !(time_increment > 0.0) ||
        !isfinite(time_increment)) {
        return 0.0;
    }
    for (element_index = 0; element_index < workspace->element_count;
         ++element_index) {
        const CcxNlElementCache *cache =
            &workspace->elements[element_index];
        const CcxMaterial *material = cache->base_material;
        int point;

        if (material == NULL || !material->creep_defined ||
            material->plastic_hardening ==
                CCX_PLASTIC_HARDENING_JOHNSON_COOK ||
            cache->integration_point_count <= 0) {
            continue;
        }
        for (point = 0; point < cache->integration_point_count; ++point) {
            size_t index = (size_t)cache->state_offset + (size_t)point;
            double old_rate =
                workspace->history[index].plastic_strain_rate;
            double new_rate =
                workspace->trial_history[index].plastic_strain_rate;
            double change =
                fabs(new_rate - old_rate) * time_increment;

            if (change > maximum) {
                maximum = change;
            }
        }
    }
    return maximum;
}

/*
 * 按自适应时间增量运行完整非线性静力分析，并提交每个收敛增量的材料状态。
 * workspace：已初始化工作区；residual_norm：输出最终自由方程残差范数；
 * increment_count：输出完成增量数；iteration_count：输出累计迭代次数；
 * error：错误对象。返回值：成功返回 CCX_OK，不收敛返回相应错误码。
 * 增量目标时间会被限制在振幅曲线转折点上，保证卸载和再加载拐点不被跳过。
 */
static int nl_run_load_steps(CcxNlWorkspace *workspace, double *residual_norm,
                             ccx_int *increment_count,
                             ccx_int *iteration_count, CcxError *error)
{
    const CcxAnalysisSpec *spec = workspace->spec;
    double period = spec->static_time_period;
    double min_delta;
    double max_delta;
    double delta;
    double time = 0.0;
    double target;
    double committed_residual = 0.0;
    int used_iterations = 0;
    int has_mohr = 0;
    int mohr_istab = 0;
    double *previous_u = NULL;
    double previous_delta = 0.0;
    char saved_message[512];
    int status;

    if (!(period > 0.0) || !isfinite(period)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "分析步总时间必须为正");
        return error->code;
    }
    has_mohr = model_has_mohr_coulomb(workspace->model);
    if (has_mohr) {
        previous_u = (double *)calloc(
            workspace->free_count > 0 ? workspace->free_count : 1,
            sizeof(*previous_u));
        if (previous_u == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配 Mohr-Coulomb 预测位移保存数组失败");
            return error->code;
        }
    }
    min_delta = spec->static_min_increment;
    max_delta = spec->static_max_increment;
    if (!(min_delta > 0.0) || !isfinite(min_delta)) {
        min_delta = 1.0e-6;
    }
    if (!(max_delta > 0.0) || !isfinite(max_delta)) {
        max_delta = period;
    }
    if (min_delta > period) {
        min_delta = period;
    }
    if (max_delta > period) {
        max_delta = period;
    }
    if (max_delta < min_delta) {
        max_delta = min_delta;
    }
    delta = spec->static_initial_increment;
    if (!(delta > 0.0) || !isfinite(delta)) {
        delta = max_delta;
    }
    if (delta < min_delta) {
        delta = min_delta;
    }
    if (delta > max_delta) {
        delta = max_delta;
    }
    *increment_count = 0;
    *iteration_count = 0;
    workspace->committed_time = 0.0;
    while (time < period - 1.0e-12 * period) {
        if (spec->step_max_increments > 0 &&
            *increment_count >= spec->step_max_increments) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力达到 *STEP,INC 增量上限");
            free(previous_u);
            return error->code;
        }
        target = time + delta;
        if (target > period) {
            target = period;
        }
        target = nl_next_amplitude_breakpoint(workspace, time, target);
        if (!(target > time + 1.0e-14 * period)) {
            target = fmin(period, time + delta);
        }
        {
            const double *start_u = workspace->u_free;
            double increment_time = target - time;

            if (has_mohr && *increment_count > 0 &&
                previous_delta > 0.0 &&
                workspace->free_count > 0) {
                double ratio = increment_time / previous_delta;
                size_t dof;

                for (dof = 0; dof < workspace->free_count; ++dof) {
                    workspace->trial_u[dof] =
                        workspace->u_free[dof] +
                        ratio * (workspace->u_free[dof] -
                                 previous_u[dof]);
                }
                start_u = workspace->trial_u;
            }
            status = nl_solve_increment(workspace, target, start_u,
                                        workspace->work_u, &used_iterations,
                                        error);
        }
        if (status == CCX_OK && spec->has_visco && !spec->static_direct &&
            spec->visco_cetol > 0.0 &&
            nl_viscoplastic_rate_change(workspace, target - time) >
                spec->visco_cetol &&
            delta > min_delta * (1.0 + 1.0e-9)) {
            delta *= 0.5;
            if (delta < min_delta) {
                delta = min_delta;
            }
            ccx_error_init(error);
            continue;
        }
        if (status == CCX_OK) {
            status = nl_commit_trial_history(workspace, workspace->work_u,
                                             target, &committed_residual,
                                             error);
        }
        if (status == CCX_OK) {
            if (has_mohr) {
                memcpy(previous_u, workspace->u_free,
                       workspace->free_count * sizeof(*previous_u));
                previous_delta = target - time;
            }
            memcpy(workspace->u_free, workspace->work_u,
                   workspace->free_count * sizeof(*workspace->u_free));
            time = target;
            workspace->committed_time = time;
            ++*increment_count;
            *iteration_count += used_iterations;
            status = nl_record_history(
                workspace, *increment_count, time,
                (used_iterations > 0) ? used_iterations : 1,
                committed_residual, error);
            if (status != CCX_OK) {
                free(previous_u);
                return status;
            }
            if (!spec->static_direct && has_mohr) {
                /*
                 * 旧程序增量控制：首次收敛或回退后的增量保持
                 * 原尺寸（istab），随后每次收敛按 1.5 倍增长。
                 * Mohr-Coulomb 的等效塑性应变历史按增量累积，
                 * 需保持该增量序列以与官方参考路径一致。
                 */
                if (mohr_istab == 1) {
                    delta = fmin(max_delta, delta * 1.5);
                } else {
                    mohr_istab = 1;
                }
            } else if (!spec->static_direct && used_iterations <= 12) {
                delta = fmin(max_delta, delta * 1.5);
            } else if (!spec->static_direct && used_iterations >= 20) {
                delta = fmax(min_delta, delta * 0.75);
            }
            ccx_error_init(error);
        } else {
            snprintf(saved_message, sizeof(saved_message), "%s", error->message);
            if (!spec->static_direct &&
                delta > min_delta * (1.0 + 1.0e-9) && delta > 1.0e-12) {
                if (has_mohr) {
                    delta *= 0.25;
                    mohr_istab = 0;
                } else {
                    delta *= 0.5;
                }
                if (delta < min_delta) {
                    delta = min_delta;
                }
                continue;
            }
            ccx_error_set(error, status, 0,
                          spec->static_direct
                              ? "非线性静力固定增量求解未收敛：%s"
                              : "非线性静力求解在最小增量下未收敛：%s",
                          saved_message);
            free(previous_u);
            return status;
        }
        if (*increment_count > 20000) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0,
                          "非线性静力载荷增量数量超过上限");
            free(previous_u);
            return error->code;
        }
    }
    status = nl_assemble_system(workspace, workspace->u_free, period, 0,
                                residual_norm, error);
    free(previous_u);
    return status;
}

/*
 * 判断模型中是否存在非零偏移的壳截面。
 * model：模型。
 * 返回值：存在至少一个 offset 非零的壳截面返回 1，否则返回 0。
 */
static int model_has_shell_offset(const CcxModel *model)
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
 * 判断模型中是否存在非零偏移的梁截面。
 * model：模型。
 * 返回值：存在至少一个 OFFSET1 或 OFFSET2 非零的梁截面返回 1，否则返回 0。
 */
static int model_has_beam_offset(const CcxModel *model)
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
 * 执行几何、材料或接触非线性增量静力分析并返回最终收敛状态结果。
 * model：已解析模型；spec：分析请求；result：调用前已初始化、调用后拥有结果
 * 数组的结果结构；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 非零壳截面偏移与非线性路径组合暂不支持，进入工作区前明确报错。
 */
int ccx_analyze_geometric_static(const CcxModel *model,
                                 const CcxAnalysisSpec *spec,
                                 CcxStaticResult *result, CcxError *error)
{
    CcxNlWorkspace workspace;
    int status;
    double residual_norm = 0.0;
    ccx_int increments = 0;
    ccx_int iterations = 0;

    memset(&workspace, 0, sizeof(workspace));
    if (ccx_model_has_transforms(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*TRANSFORM 暂不支持几何、材料或接触非线性静力分析");
        return error->code;
    }
    if (model->rigid_body_count > 0 && !spec->nlgeom) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "*RIGID BODY 暂不支持几何/材料/接触非线性静力分析");
        return error->code;
    }
    if (ccx_model_has_composite_shell_section(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "复合壳截面暂不支持几何、材料或接触非线性组合");
        return error->code;
    }
    if (model_has_shell_offset(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "壳截面非零 OFFSET 暂不支持几何、材料或接触非线性组合");
        return error->code;
    }
    if (model_has_beam_offset(model)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "梁截面非零 OFFSET1/OFFSET2 暂不支持几何、材料或接触非线性组合");
        return error->code;
    }
    if (nl_model_has_dist_mpc(model) && spec->step_count == 1 &&
        !spec->preload_from_static) {
        return nl_analyze_dist_single_step(model, spec, result, error);
    }
    status = nl_workspace_init(&workspace, model, spec, NULL, error);
    if (status != CCX_OK) {
        nl_workspace_free(&workspace);
        return status;
    }
    status = nl_run_load_steps(&workspace, &residual_norm, &increments,
                               &iterations, error);
    if (status != CCX_OK) {
        nl_workspace_free(&workspace);
        return status;
    }
    status = nl_prepare_result(&workspace, result, error);
    if (status == CCX_OK && workspace.history_count > 0) {
        size_t count = (size_t)workspace.history_count;
        result->history_increments = (ccx_int *)malloc(
            count * sizeof(*result->history_increments));
        result->history_times = (double *)malloc(
            count * sizeof(*result->history_times));
        result->history_iterations = (ccx_int *)malloc(
            count * sizeof(*result->history_iterations));
        result->history_residuals = (double *)malloc(
            count * sizeof(*result->history_residuals));
        if (result->history_increments == NULL ||
            result->history_times == NULL ||
            result->history_iterations == NULL ||
            result->history_residuals == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配非线性增量历史结果数组失败");
            status = error->code;
        } else {
            memcpy(result->history_increments, workspace.history_increments,
                   count * sizeof(*result->history_increments));
            memcpy(result->history_times, workspace.history_times,
                   count * sizeof(*result->history_times));
            memcpy(result->history_iterations, workspace.history_iterations,
                   count * sizeof(*result->history_iterations));
            memcpy(result->history_residuals, workspace.history_residuals,
                   count * sizeof(*result->history_residuals));
            result->history_count = workspace.history_count;
        }
    }
    if (status == CCX_OK) {
        status = nl_collect_element_results(&workspace, result, error);
    }
    if (status == CCX_OK) {
        status = ccx_contact_fill_result(&workspace.contact, result, error);
    }
    if (status == CCX_OK) {
        result->max_free_residual = residual_norm;
        result->is_nonlinear = 1;
        result->is_material_nonlinear =
            ccx_model_has_material_nonlinearity(model);
        result->is_contact_nonlinear =
            (model->contact_pair_count > 0 || model->tie_count > 0) ? 1 : 0;
        result->increment_count = increments;
        result->iteration_count = iterations;
        result->final_load_factor = 1.0;
    }
    nl_workspace_free(&workspace);
    if (status != CCX_OK) {
        ccx_static_result_free(result);
    }
    return status;
}
