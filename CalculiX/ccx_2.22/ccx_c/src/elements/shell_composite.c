/*
 * 壳单元：shell_composite 源文件，复合层合平面壳的几何构造、层合 A/B/D
 * 刚度、质量、热载荷与积分点结果。
 */

#include "shell_internal.h"
#include "model.h"
#include "material.h"

/*
 * 返回壳单元在线性结果中使用的积分点总数。
 * type：壳单元类型；section：壳截面，允许为 NULL（按单层处理）；count：
 * 输出结果点数；error：错误对象。
 * 返回值：成功返回 CCX_OK；单元类型不支持或复合壳层数无效返回相应错误码。
 * 非复合壳返回面内规则点数；复合壳每个输入层包含两个厚度 Gauss 点
 * （对应旧程序壳展开后的层内两点积分），结果点数为面内点数乘 2 再乘层数。
 */
int ccx_shell_result_point_count(CcxElementType type,
                                 const CcxSection *section, int *count,
                                 CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    int rule_count = 0;

    if (count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳结果点数输出为空");
        return error->code;
    }
    if (!shell_rule(type, 0, &points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    if (section != NULL && section->composite) {
        if (section->layer_count < 1 ||
            section->layer_count > CCX_SHELL_MAX_LAYERS) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳层数无效");
            return error->code;
        }
        *count = rule_count * 2 * (int)section->layer_count;
    } else {
        *count = rule_count;
    }
    return CCX_OK;
}

/*
 * 校验复合壳几何对象的基本有效性。
 * geometry：壳几何；error：错误对象。
 * 返回值：非复合壳、层数越界或层材料为空返回相应错误码，否则返回 CCX_OK。
 */
static int shell_composite_check(const CcxShellGeometry *geometry,
                                 CcxError *error)
{
    int i;

    if (geometry == NULL || !geometry->composite) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "不是复合壳几何对象");
        return error->code;
    }
    if (geometry->composite_layer_count < 1 ||
        geometry->composite_layer_count > CCX_SHELL_MAX_LAYERS) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳层数无效");
        return error->code;
    }
    for (i = 0; i < geometry->composite_layer_count; ++i) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[i];
        if (!(layer->thickness > 0.0) || !isfinite(layer->thickness) ||
            layer->material == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "复合壳第 %d 层厚度或材料无效", i + 1);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 由复合壳整体几何与指定层构造仅含材料方向字段的壳几何视图。
 * geometry：复合壳几何；layer_index：层索引；view：输出视图。
 * 视图只填写材料方向相关字段与局部轴，供既有单层本构和热应变函数复用；
 * 其余字段不初始化也不被这些函数读取。
 */
static void shell_composite_layer_view(const CcxShellGeometry *geometry,
                                       int layer_index,
                                       CcxShellGeometry *view)
{
    const CcxShellCompositeLayer *layer =
        &geometry->composite_layers[layer_index];
    int a;
    int j;

    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            view->axes[a][j] = geometry->axes[a][j];
            view->material_axes[a][j] = layer->material_axes[a][j];
        }
    }
    view->has_material_axes = layer->has_material_axes;
    view->material_cylindrical_defined =
        layer->material_cylindrical_defined;
    for (j = 0; j < 3; ++j) {
        view->material_axis_origin[j] = layer->material_axis_origin[j];
        view->material_axis_direction[j] = layer->material_axis_direction[j];
    }
}

/*
 * 取复合壳某层在当前温度下使用的材料副本。
 * geometry：复合壳几何；layer_index：层索引；resolved：调用方提供的材料
 * 副本存储；out：输出材料指针；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料缺失或温度解析失败返回相应错误码。
 * 材料为常值时直接返回模型材料指针；温度相关弹性或热膨胀材料按几何保存的
 * 单元平均当前/初始温度解析，温度相关热膨胀按 secant 形式转换为等效常值
 * 膨胀向量，与线性静力非实体单元材料解析约定一致。
 */
static int shell_composite_layer_material(const CcxShellGeometry *geometry,
                                          int layer_index,
                                          CcxMaterial *resolved,
                                          const CcxMaterial **out,
                                          CcxError *error)
{
    const CcxMaterial *base =
        geometry->composite_layers[layer_index].material;
    int status;
    int i;

    if (base == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳层材料为空");
        return error->code;
    }
    if (!base->elastic_defined) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "复合壳层材料缺少线弹性定义：%s", base->name);
        return error->code;
    }
    if ((base->elastic_temperature_dependent ||
         (base->expansion_defined &&
          base->expansion_temperature_dependent)) &&
        !base->temperature_resolved) {
        status = ccx_material_resolve_temperature(
            base, geometry->composite_temperature, resolved, error);
        if (status != CCX_OK) {
            return status;
        }
        if (base->expansion_defined &&
            base->expansion_temperature_dependent) {
            double thermal_strain[6];
            double delta = geometry->composite_temperature -
                           geometry->composite_initial_temperature;

            status = ccx_elastic_thermal_strain_temperature(
                base, geometry->composite_temperature,
                geometry->composite_initial_temperature, thermal_strain,
                error);
            if (status != CCX_OK) {
                return status;
            }
            for (i = 0; i < 6; ++i) {
                resolved->expansion_vector[i] =
                    (delta != 0.0)
                        ? (thermal_strain[i] / delta)
                        : resolved->expansion_vector[i];
            }
            resolved->expansion = resolved->expansion_vector[0];
        }
        *out = resolved;
        return CCX_OK;
    }
    *out = base;
    return CCX_OK;
}

/*
 * 初始化复合层合壳单元几何。
 * type：壳单元类型；coordinates：节点整体坐标；node_count：节点数；
 * materials：按自底向上顺序的层材料指针数组；thicknesses：层厚度数组；
 * integration_points：层积分点字段数组，可为 NULL；layer_count：层数；
 * geometry：输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入无效返回相应错误码。
 * 总厚度为各层厚度之和并作为单层几何 thickness 保存；层中心相对总厚度
 * 中面按输入顺序自底向上计算，偏移固定为 0。
 */
int ccx_shell_geometry_init_composite(
    CcxElementType type, const double coordinates[][3], int node_count,
    const CcxMaterial *const *materials, const double *thicknesses,
    const int *integration_points, int layer_count,
    CcxShellGeometry *geometry, CcxError *error)
{
    double total_thickness = 0.0;
    double cumulative;
    int status;
    int i;

    if (geometry == NULL || materials == NULL || thicknesses == NULL ||
        layer_count < 1 || layer_count > CCX_SHELL_MAX_LAYERS) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "复合壳几何输入无效");
        return error->code;
    }
    for (i = 0; i < layer_count; ++i) {
        if (materials[i] == NULL ||
            !(thicknesses[i] > 0.0) || !isfinite(thicknesses[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳第 %d 层材料或厚度无效", i + 1);
            return error->code;
        }
        total_thickness += thicknesses[i];
    }
    if (!(total_thickness > 0.0) || !isfinite(total_thickness)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳总厚度必须为正的有限数");
        return error->code;
    }
    status = ccx_shell_geometry_init_offset(type, coordinates, node_count,
                                            total_thickness, 0.0, geometry,
                                            error);
    if (status != CCX_OK) {
        return status;
    }
    geometry->composite = 1;
    geometry->composite_layer_count = layer_count;
    cumulative = -0.5 * total_thickness;
    for (i = 0; i < layer_count; ++i) {
        CcxShellCompositeLayer *layer = &geometry->composite_layers[i];
        int a;
        int j;

        layer->thickness = thicknesses[i];
        layer->z_center = cumulative + 0.5 * thicknesses[i];
        cumulative += thicknesses[i];
        layer->material = materials[i];
        layer->orientation_index = CCX_INDEX_NONE;
        layer->integration_points =
            (integration_points != NULL) ? integration_points[i] : 0;
        layer->has_material_axes = 0;
        layer->material_cylindrical_defined = 0;
        for (a = 0; a < 3; ++a) {
            for (j = 0; j < 3; ++j) {
                layer->material_axes[a][j] = (a == j) ? 1.0 : 0.0;
            }
        }
        for (j = 0; j < 3; ++j) {
            layer->material_axis_origin[j] = 0.0;
            layer->material_axis_direction[j] = 0.0;
        }
    }
    geometry->composite_temperature = 0.0;
    geometry->composite_initial_temperature = 0.0;
    return CCX_OK;
}

/*
 * 为复合壳指定层设置矩形常量材料方向。
 * geometry：复合壳几何；layer：层索引（0 基）；orientation_axes：模型材料
 * 方向给出的行主序 3x3 整体正交基，第 j 列为材料轴 j；error：错误对象。
 * 返回值：成功返回 CCX_OK；索引、方向矩阵非正交或非右手旋转返回错误码。
 * 按壳局部轴与整体方向基计算该层材料轴在壳局部坐标中的方向余弦，
 * 与单层壳 ccx_shell_geometry_set_orientation 约定一致。
 */
int ccx_shell_geometry_set_composite_orientation(
    CcxShellGeometry *geometry, int layer, const double orientation_axes[9],
    CcxError *error)
{
    CcxShellCompositeLayer *target;
    double rotation[3][3];
    double det;
    int a;
    int j;
    int k;

    if (geometry == NULL || !geometry->composite ||
        layer < 0 || layer >= geometry->composite_layer_count ||
        orientation_axes == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "复合壳层材料方向设置输入无效");
        return error->code;
    }
    target = &geometry->composite_layers[layer];
    if (target->material_cylindrical_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "复合壳层材料方向已经定义，不能重复设置");
        return error->code;
    }
    for (k = 0; k < 9; ++k) {
        if (!isfinite(orientation_axes[k])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳层材料方向包含非有限数");
            return error->code;
        }
    }
    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            double value = 0.0;

            for (k = 0; k < 3; ++k) {
                value += geometry->axes[a][k] *
                         orientation_axes[k * 3 + j];
            }
            rotation[a][j] = value;
        }
    }
    for (j = 0; j < 3; ++j) {
        for (k = 0; k < 3; ++k) {
            double dot = 0.0;
            double expected = (j == k) ? 1.0 : 0.0;

            for (a = 0; a < 3; ++a) {
                dot += rotation[a][j] * rotation[a][k];
            }
            if (fabs(dot - expected) > 1.0e-9) {
                ccx_error_set(error, CCX_ERR_INPUT, 0,
                              "复合壳层材料方向矩阵必须正交");
                return error->code;
            }
        }
    }
    det = rotation[0][0] *
              (rotation[1][1] * rotation[2][2] -
               rotation[1][2] * rotation[2][1]) -
          rotation[0][1] *
              (rotation[1][0] * rotation[2][2] -
               rotation[1][2] * rotation[2][0]) +
          rotation[0][2] *
              (rotation[1][0] * rotation[2][1] -
               rotation[1][1] * rotation[2][0]);
    if (!(det > 0.0) || fabs(det - 1.0) > 1.0e-8) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳层材料方向矩阵必须为右手旋转");
        return error->code;
    }
    for (a = 0; a < 3; ++a) {
        for (j = 0; j < 3; ++j) {
            target->material_axes[a][j] = rotation[a][j];
        }
    }
    target->has_material_axes = 1;
    return CCX_OK;
}

/*
 * 为复合壳指定层设置圆柱坐标系材料方向轴定义。
 * geometry：复合壳几何；layer：层索引（0 基）；axis_origin：圆柱轴线上一点；
 * axis_direction：圆柱轴向向量，函数内归一化；error：错误对象。
 * 返回值：成功返回 CCX_OK；索引无效、数据非有限、方向退化或已设置其他
 * 方向返回相应错误码。各积分点径向/环向/轴向局部基规则与单层壳圆柱方向一致。
 */
int ccx_shell_geometry_set_composite_cylindrical_orientation(
    CcxShellGeometry *geometry, int layer, const double axis_origin[3],
    const double axis_direction[3], CcxError *error)
{
    CcxShellCompositeLayer *target;
    double length;
    int i;

    if (geometry == NULL || !geometry->composite ||
        layer < 0 || layer >= geometry->composite_layer_count ||
        axis_origin == NULL || axis_direction == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "复合壳层圆柱材料方向输入无效");
        return error->code;
    }
    target = &geometry->composite_layers[layer];
    if (target->has_material_axes ||
        target->material_cylindrical_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "复合壳层材料方向已经定义，不能重复设置");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(axis_origin[i]) || !isfinite(axis_direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳层圆柱材料方向轴数据必须为有限数");
            return error->code;
        }
    }
    length = sqrt(axis_direction[0] * axis_direction[0] +
                  axis_direction[1] * axis_direction[1] +
                  axis_direction[2] * axis_direction[2]);
    if (!(length > 1.0e-12) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳层圆柱材料方向轴向退化或长度为零");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        target->material_axis_origin[i] = axis_origin[i];
        target->material_axis_direction[i] = axis_direction[i] / length;
    }
    target->material_cylindrical_defined = 1;
    return CCX_OK;
}

/*
 * 设置复合壳单元平均当前总温度和初始总温度。
 * geometry：复合壳几何；current_temperature：单元平均当前总温度；
 * initial_temperature：单元平均初始总温度；error：错误对象。
 * 返回值：成功返回 CCX_OK，几何非复合或温度非有限返回相应错误码。
 */
int ccx_shell_geometry_set_composite_temperature(
    CcxShellGeometry *geometry, double current_temperature,
    double initial_temperature, CcxError *error)
{
    if (geometry == NULL || !geometry->composite) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "不是复合壳几何对象");
        return error->code;
    }
    if (!isfinite(current_temperature) || !isfinite(initial_temperature)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "复合壳温度必须为有限数");
        return error->code;
    }
    geometry->composite_temperature = current_temperature;
    geometry->composite_initial_temperature = initial_temperature;
    return CCX_OK;
}

/*
 * 由模型节点、壳截面和可选节点总温度构造壳单元几何对象。
 * model：模型；element：壳单元；section：壳截面；total_temperature：长度
 * node_count 的节点总温度数组，NULL 表示使用模型节点初始温度；geometry：
 * 输出几何；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 单层壳保持既有 NODAL THICKNESS/OFFSET/ORIENTATION 构造路径；复合壳按
 * 各层厚度初始化总厚度中面几何，逐层保存材料与输入积分点字段，按截面
 * 默认方向或层方向索引解析矩形（常量/分布）或圆柱方向，并按单元平均温度
 * 保存复合壳温度供层材料解析使用。
 */
int ccx_shell_geometry_build(const CcxModel *model, const CcxElement *element,
                             const CcxSection *section,
                             const double *total_temperature,
                             CcxShellGeometry *geometry, CcxError *error)
{
    double coordinates[CCX_MAX_ELEMENT_NODES][3];
    double nodal_thickness[CCX_MAX_ELEMENT_NODES];
    int status;
    int i;

    if (model == NULL || element == NULL || section == NULL ||
        geometry == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "壳几何构造输入为空");
        return error->code;
    }
    for (i = 0; i < element->node_count; ++i) {
        coordinates[i][0] = model->nodes[element->node_index[i]].xyz[0];
        coordinates[i][1] = model->nodes[element->node_index[i]].xyz[1];
        coordinates[i][2] = model->nodes[element->node_index[i]].xyz[2];
    }
    if (section->composite) {
        const CcxMaterial *materials[CCX_SHELL_MAX_LAYERS];
        double thicknesses[CCX_SHELL_MAX_LAYERS];
        int integration_points[CCX_SHELL_MAX_LAYERS];
        double initial_temperature = 0.0;
        double current_temperature = 0.0;
        int layer_count = (int)section->layer_count;

        if (section->layers == NULL || layer_count < 1 ||
            layer_count > CCX_SHELL_MAX_LAYERS ||
            section->offset != 0.0 || section->nodal_thickness) {
            ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                          "复合壳截面层数据或偏移组合无效");
            return error->code;
        }
        for (i = 0; i < layer_count; ++i) {
            const CcxShellLayer *layer = &section->layers[i];

            if (layer->material_index < 0 ||
                layer->material_index >= model->material_count) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "复合壳第 %d 层材料索引无效", i + 1);
                return error->code;
            }
            materials[i] = &model->materials[layer->material_index];
            thicknesses[i] = layer->thickness;
            integration_points[i] = layer->integration_points;
        }
        status = ccx_shell_geometry_init_composite(
            element->type, (const double (*)[3])coordinates,
            element->node_count, materials, thicknesses, integration_points,
            layer_count, geometry, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < element->node_count; ++i) {
            ccx_int node_index = element->node_index[i];
            initial_temperature +=
                model->nodes[node_index].initial_temperature;
            current_temperature +=
                (total_temperature != NULL)
                    ? total_temperature[node_index]
                    : model->nodes[node_index].initial_temperature;
        }
        initial_temperature /= (double)element->node_count;
        current_temperature /= (double)element->node_count;
        status = ccx_shell_geometry_set_composite_temperature(
            geometry, current_temperature, initial_temperature, error);
        if (status != CCX_OK) {
            return status;
        }
        for (i = 0; i < layer_count; ++i) {
            ccx_int orientation_index = section->layers[i].orientation_index;

            geometry->composite_layers[i].orientation_index =
                orientation_index;
            if (orientation_index == CCX_INDEX_NONE) {
                orientation_index = section->orientation_index;
            }
            if (orientation_index != CCX_INDEX_NONE) {
                double axes[9];
                double axis_origin[3];
                double axis_direction[3];
                int system = 1;

                status = ccx_model_orientation_definition_for_element(
                    model, orientation_index, element->id, &system, axes,
                    axis_origin, axis_direction, error);
                if (status != CCX_OK) {
                    return status;
                }
                if (system == 2) {
                    status =
                        ccx_shell_geometry_set_composite_cylindrical_orientation(
                            geometry, i, axis_origin, axis_direction, error);
                } else if (system == 1) {
                    status = ccx_shell_geometry_set_composite_orientation(
                        geometry, i, axes, error);
                } else {
                    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                                  "复合壳层材料方向坐标系类型不支持：%d",
                                  system);
                    return error->code;
                }
                if (status != CCX_OK) {
                    return status;
                }
            }
        }
        return CCX_OK;
    }
    if (section->nodal_thickness) {
        status = ccx_model_element_nodal_thickness(model, element,
                                                   nodal_thickness, error);
        if (status != CCX_OK) {
            return status;
        }
        status = ccx_shell_geometry_init_nodal_offset(
            element->type, (const double (*)[3])coordinates,
            element->node_count, section->area, nodal_thickness,
            section->offset, geometry, error);
    } else {
        status = ccx_shell_geometry_init_offset(
            element->type, (const double (*)[3])coordinates,
            element->node_count, section->area, section->offset, geometry,
            error);
    }
    if (status != CCX_OK) {
        return status;
    }
    return ccx_shell_geometry_apply_section_orientation(
        model, element, section, geometry, error);
}

/*
 * 计算复合壳在某面内整体坐标点处的层合刚度 A、B、D 与等效剪切模量。
 * geometry：复合壳几何；point_global：积分点整体坐标；A、B、D：输出 3x3
 * 层合膜、耦合、弯曲刚度；shear：输出按层厚加权的等效剪切模量平均值；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，层材料或方向无效返回相应错误码。
 * 各层平面应力矩阵按该层材料方向与温度解析后在壳局部坐标求得；层中心
 * 坐标 z_l 相对总厚度中面，A=Σdm*t，B=Σdm*t*z，D=Σdm*(t^3/12+t*z^2)；
 * 等效剪切模量取各层 shell_shear_modulus 按层厚加权平均。
 */
int ccx_shell_composite_abd(const CcxShellGeometry *geometry,
                            const double *point_global, double A[3][3],
                            double B[3][3], double D[3][3], double *shear,
                            CcxError *error)
{
    double shear_sum = 0.0;
    double total_thickness = 0.0;
    int layer_count;
    int i;
    int a;
    int b;
    int status;

    if (A == NULL || B == NULL || D == NULL || shear == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳层合刚度输出为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            A[a][b] = 0.0;
            B[a][b] = 0.0;
            D[a][b] = 0.0;
        }
    }
    layer_count = geometry->composite_layer_count;
    for (i = 0; i < layer_count; ++i) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[i];
        CcxShellGeometry view;
        CcxMaterial resolved;
        const CcxMaterial *material = NULL;
        double dm[3][3];
        double g = 0.0;
        double t = layer->thickness;
        double z = layer->z_center;

        status = shell_composite_layer_material(geometry, i, &resolved,
                                                &material, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_composite_layer_view(geometry, i, &view);
        status = shell_plane_stress_matrix(&view, material, point_global, dm,
                                           error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_shear_modulus(&view, material, point_global, &g,
                                     error);
        if (status != CCX_OK) {
            return status;
        }
        for (a = 0; a < 3; ++a) {
            for (b = 0; b < 3; ++b) {
                A[a][b] += dm[a][b] * t;
                B[a][b] += dm[a][b] * t * z;
                D[a][b] += dm[a][b] * (t * t * t / 12.0 + t * z * z);
            }
        }
        shear_sum += g * t;
        total_thickness += t;
    }
    if (!(total_thickness > 0.0) || !isfinite(total_thickness)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳总厚度无效");
        return error->code;
    }
    *shear = shear_sum / total_thickness;
    return CCX_OK;
}

/*
 * 计算复合壳单元整体坐标下的线性静力刚度矩阵。
 * geometry：复合壳几何；stiffness：输出 6*node_count 阶扁平矩阵；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 在面内积分点按层合 A/B/D 装配
 * bm^T A bm + bm^T B bb + bb^T B bm + bb^T D bb 与钻转稳定项，剪切
 * 积分点按层厚加权剪切刚度装配横向剪切项，最后变换到整体坐标；复合壳
 * 无偏移，钻转基函数退化为零偏移形式。
 */
int shell_composite_stiffness(const CcxShellGeometry *geometry,
                              double *stiffness, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    const CcxQuadraturePoint *drill_points = NULL;
    double A[3][3];
    double B[3][3];
    double D[3][3];
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double drill_basis[CCX_MAX_ELEMENT_DOFS];
    double shear = 0.0;
    double jacobian;
    int dof_count;
    int count = 0;
    int shear_count = 0;
    int drill_count = 0;
    int status;
    int p;
    int i;
    int j;
    int k;
    int l;

    if (stiffness == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳刚度输出为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, sizeof(local));
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double weight;
        double point_global[3];

        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        status = ccx_shell_composite_abd(geometry, point_global, A, B, D,
                                         &shear, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = 0.0;

                for (k = 0; k < 3; ++k) {
                    for (l = 0; l < 3; ++l) {
                        value += bm[k][i] * A[k][l] * bm[l][j];
                        value += bm[k][i] * B[k][l] * bb[l][j];
                        value += bb[k][i] * B[k][l] * bm[l][j];
                        value += bb[k][i] * D[k][l] * bb[l][j];
                    }
                }
                local[i * dof_count + j] += value * weight;
            }
        }
    }
    if (!shell_rule(geometry->type, 1, &points, &shear_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < shear_count; ++p) {
        double weight;
        double point_global[3];
        double shear_stiffness;
        double A[3][3];
        double B[3][3];
        double D[3][3];

        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        status = ccx_shell_composite_abd(geometry, point_global, A, B, D,
                                         &shear, error);
        if (status != CCX_OK) {
            return status;
        }
        shear_stiffness = (5.0 / 6.0) * shear * geometry->thickness;
        weight = points[p].weight * jacobian;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = bs[0][i] * shear_stiffness * bs[0][j] +
                               bs[1][i] * shear_stiffness * bs[1][j];

                local[i * dof_count + j] += value * weight;
            }
        }
    }
    if (!shell_drill_rule(geometry->type, &drill_points, &drill_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < drill_count; ++p) {
        double point_global[3];
        double offset_gradient[2] = {0.0, 0.0};
        double jacobian_check = 0.0;
        double weight;

        status = shell_point_basis(geometry, drill_points[p].natural[0],
                                   drill_points[p].natural[1], shape, dshape,
                                   &jacobian_check, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        status = ccx_shell_composite_abd(geometry, point_global, A, B, D,
                                         &shear, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_drill_basis(geometry, shape, dshape, 0.0, offset_gradient,
                          drill_basis);
        weight = drill_points[p].weight * jacobian_check;
        for (i = 0; i < dof_count; ++i) {
            for (j = 0; j < dof_count; ++j) {
                double value = 1.0e-3 * shear * geometry->thickness *
                               drill_basis[i] * drill_basis[j];
                local[i * dof_count + j] += value * weight;
            }
        }
    }
    shell_transform_matrix(geometry, dof_count, local, stiffness);
    return CCX_OK;
}

/*
 * 计算复合壳单元的一致质量矩阵。
 * geometry：复合壳几何；mass：输出 6*node_count 阶整体矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，层密度缺失或无效返回相应错误码。
 * 按层积分得到面密度 m0=Σρ_l*t_l、面内-转动耦合 m1=Σρ_l*t_l*z_l 和
 * 转动惯量 m2=Σρ_l*(t_l^3/12+t_l*z_l^2)，与既有壳质量矩阵的平动/耦合/
 * 转动装配约定一致并变换到整体坐标；均质单层退化为既有单层壳质量。
 */
int shell_composite_mass(const CcxShellGeometry *geometry, double *mass,
                         CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double local[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double m0 = 0.0;
    double m1 = 0.0;
    double m2 = 0.0;
    double jacobian;
    int dof_count;
    int count = 0;
    int layer_count;
    int status;
    int p;
    int i;
    int j;
    int l;
    int component;

    if (mass == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳质量输出为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    layer_count = geometry->composite_layer_count;
    for (l = 0; l < layer_count; ++l) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[l];
        const CcxMaterial *material = layer->material;
        double t = layer->thickness;
        double z = layer->z_center;

        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳质量矩阵需要第 %d 层材料定义正的 *DENSITY：%s",
                          l + 1, material->name);
            return error->code;
        }
        m0 += material->density * t;
        m1 += material->density * t * z;
        m2 += material->density * (t * t * t / 12.0 + t * z * z);
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, sizeof(local));
    if (!shell_mass_rule(geometry->type, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    for (p = 0; p < count; ++p) {
        double weight;

        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian;
        for (i = 0; i < geometry->node_count; ++i) {
            for (j = 0; j < geometry->node_count; ++j) {
                double product = shape[i] * shape[j] * weight;
                double coupling = m1 * product;
                double rotational = m2 * product;

                for (component = 0; component < 3; ++component) {
                    local[(i * 6 + component) * dof_count +
                          (j * 6 + component)] += m0 * product;
                }
                if (m1 != 0.0) {
                    local[(i * 6 + 0) * dof_count + (j * 6 + 4)] += coupling;
                    local[(i * 6 + 4) * dof_count + (j * 6 + 0)] += coupling;
                    local[(i * 6 + 1) * dof_count + (j * 6 + 3)] -= coupling;
                    local[(i * 6 + 3) * dof_count + (j * 6 + 1)] -= coupling;
                }
                for (component = 3; component < 6; ++component) {
                    local[(i * 6 + component) * dof_count +
                          (j * 6 + component)] += rotational;
                }
            }
        }
    }
    shell_transform_matrix(geometry, dof_count, local, mass);
    return CCX_OK;
}

/*
 * 计算复合壳的等效面密度。
 * geometry：复合壳几何；area_density：输出 Σρ_l*t_l；error：错误对象。
 * 返回值：成功返回 CCX_OK，任一层密度缺失或无效返回相应错误码。
 */
int shell_composite_area_density(const CcxShellGeometry *geometry,
                                 double *area_density, CcxError *error)
{
    double value = 0.0;
    int layer_count;
    int l;
    int status;

    if (area_density == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳面密度输出为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    layer_count = geometry->composite_layer_count;
    for (l = 0; l < layer_count; ++l) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[l];
        const CcxMaterial *material = layer->material;

        if (!material->density_defined || !(material->density > 0.0) ||
            !isfinite(material->density)) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "复合壳体载荷需要第 %d 层材料定义正的 *DENSITY：%s",
                          l + 1, material->name);
            return error->code;
        }
        value += material->density * layer->thickness;
    }
    if (!(value > 0.0) || !isfinite(value)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳面密度必须为正的有限数");
        return error->code;
    }
    *area_density = value;
    return CCX_OK;
}

/*
 * 计算复合壳在给定温度变化下的层合热内力 N_th 与 M_th。
 * geometry：复合壳几何；point_global：积分点整体坐标；delta_temperature：
 * 温度变化；N：输出 3 分量膜热内力；M：输出 3 分量热弯矩；error：错误对象。
 * 返回值：成功返回 CCX_OK，层材料、方向或热膨胀求值失败返回相应错误码。
 * 每层按材料方向旋转得到壳局部热应变面内分量 [εxx,εyy,γxy]，热应力为
 * dm*ε_th，N=Σ热应力*t_l，M=Σ热应力*t_l*z_l；均质单层退化为既有膜热载荷。
 */
int ccx_shell_composite_thermal_resultants(
    const CcxShellGeometry *geometry, const double *point_global,
    double delta_temperature, double N[3], double M[3], CcxError *error)
{
    int layer_count;
    int i;
    int a;
    int b;
    int status;

    if (N == NULL || M == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳热内力输出为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    for (a = 0; a < 3; ++a) {
        N[a] = 0.0;
        M[a] = 0.0;
    }
    layer_count = geometry->composite_layer_count;
    for (i = 0; i < layer_count; ++i) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[i];
        CcxShellGeometry view;
        CcxMaterial resolved;
        const CcxMaterial *material = NULL;
        double dm[3][3];
        double thermal_strain[6];
        double membrane[3];
        double stress[3];
        double t = layer->thickness;
        double z = layer->z_center;

        status = shell_composite_layer_material(geometry, i, &resolved,
                                                &material, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_composite_layer_view(geometry, i, &view);
        status = shell_plane_stress_matrix(&view, material, point_global, dm,
                                           error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_thermal_strain(&view, material, point_global,
                                      delta_temperature, thermal_strain,
                                      error);
        if (status != CCX_OK) {
            return status;
        }
        membrane[0] = thermal_strain[0];
        membrane[1] = thermal_strain[1];
        membrane[2] = thermal_strain[3];
        for (a = 0; a < 3; ++a) {
            stress[a] = 0.0;
            for (b = 0; b < 3; ++b) {
                stress[a] += dm[a][b] * membrane[b];
            }
            N[a] += stress[a] * t;
            M[a] += stress[a] * t * z;
        }
    }
    return CCX_OK;
}

/*
 * 计算复合壳单元的整体等效膜/弯热载荷。
 * geometry：复合壳几何；nodal_temperature_change：各节点温差；
 * load：输出整体节点载荷（累加）；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入、层材料或热应变无效返回相应错误码。
 * 积分点膜/弯矩阵与热内力按 Bm^T*N_th + Bb^T*M_th 装配后变换到整体坐标。
 */
int shell_composite_thermal_load(const CcxShellGeometry *geometry,
                                 const double *nodal_temperature_change,
                                 double *load, CcxError *error)
{
    const CcxQuadraturePoint *points = NULL;
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double local[CCX_MAX_ELEMENT_DOFS];
    double global[CCX_MAX_ELEMENT_DOFS];
    double N[3];
    double M[3];
    double jacobian;
    double delta_temperature;
    int dof_count;
    int count = 0;
    int status;
    int p;
    int i;
    int j;

    if (load == NULL || nodal_temperature_change == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳温度载荷输入为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!shell_rule(geometry->type, 0, &points, &count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    memset(local, 0, (size_t)dof_count * sizeof(*local));
    for (p = 0; p < count; ++p) {
        double weight;
        double point_global[3];

        status = shell_strain_matrices(geometry, points[p].natural[0],
                                       points[p].natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, points[p].natural[0],
                                   points[p].natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global);
        delta_temperature = 0.0;
        for (i = 0; i < geometry->node_count; ++i) {
            delta_temperature +=
                shape[i] * nodal_temperature_change[i];
        }
        status = ccx_shell_composite_thermal_resultants(
            geometry, point_global, delta_temperature, N, M, error);
        if (status != CCX_OK) {
            return status;
        }
        weight = points[p].weight * jacobian;
        for (j = 0; j < dof_count; ++j) {
            for (i = 0; i < 3; ++i) {
                local[j] += (bm[i][j] * N[i] + bb[i][j] * M[i]) * weight;
            }
        }
    }
    ccx_shell_local_to_global(geometry, local, global);
    for (i = 0; i < dof_count; ++i) {
        load[i] += global[i];
    }
    return CCX_OK;
}

/*
 * 计算复合壳逐层逐厚度积分点的总应变、机械应变与应力结果。
 * geometry：复合壳几何；local_displacement：局部节点位移；nodal_temperature_
 * change：各节点温差，NULL 表示无温度变化；points：输出积分点结果数组；
 * point_capacity：容量；point_count：输出积分点数；error：错误对象。
 * 返回值：成功返回 CCX_OK；层材料、方向或结果容量无效返回相应错误码。
 * 结果点按旧程序壳展开语义排列：层按输入顺序自底向上，每层先取厚度方向
 * 下侧 Gauss 点再取上侧 Gauss 点（ζ=±1/√3），每个厚度点内按面内积分点
 * 规则顺序输出；四边形二点规则按旧程序 C3D20R 顺序调整为
 * (-,-)、(+,-)、(-,+)、(+,+)，与下方 order 映射一致。
 * 每点应变由 Bm*u+z*Bb*u 得层总应变，扣除该层热应变得机械应变，再由该层
 * 平面应力矩阵求应力；同时保存壳局部、整体和层材料局部三个坐标系的六分量
 * 结果。平面应力模型给出 szz=sxz=syz=0，旧程序三维展开产生的横向分量
 * 差异在限制记录中说明。
 */
int shell_composite_integration_results(
    const CcxShellGeometry *geometry, const double *local_displacement,
    const double *nodal_temperature_change, CcxSolidPointResult *points,
    int point_capacity, int *point_count, CcxError *error)
{
    const CcxQuadraturePoint *rule_points = NULL;
    double bm[3][CCX_MAX_ELEMENT_DOFS];
    double bb[3][CCX_MAX_ELEMENT_DOFS];
    double bs[2][CCX_MAX_ELEMENT_DOFS];
    double shape[CCX_MAX_ELEMENT_NODES];
    double dshape[CCX_MAX_ELEMENT_NODES][2];
    double membrane[9][3];
    double bending[9][3];
    double point_global[9][3];
    double delta_temperature[9];
    double area_weight[9];
    double local_shell_strain[6];
    double local_shell_mechanical[6];
    double local_shell_stress[6];
    double rotation[9];
    double qmat[3][3];
    int rule_count = 0;
    int order[9];
    int layer_count;
    int dof_count;
    int total_points;
    int out_index = 0;
    int status;
    int k;
    int i;
    int j;
    int a;
    int b;
    int q;

    if (local_displacement == NULL || points == NULL || point_count == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "复合壳积分点结果输入为空");
        return error->code;
    }
    status = shell_composite_check(geometry, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!shell_rule(geometry->type, 0, &rule_points, &rule_count)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "壳单元类型不支持");
        return error->code;
    }
    layer_count = geometry->composite_layer_count;
    total_points = rule_count * 2 * layer_count;
    if (point_capacity < total_points) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "壳积分点结果容量不足");
        return error->code;
    }
    dof_count = geometry->node_count * 6;
    for (k = 0; k < rule_count; ++k) {
        order[k] = k;
    }
    if ((geometry->type == CCX_ELEMENT_S4 ||
         geometry->type == CCX_ELEMENT_S4R ||
         geometry->type == CCX_ELEMENT_S8R) && rule_count == 4) {
        order[2] = 3;
        order[3] = 2;
    }
    for (k = 0; k < rule_count; ++k) {
        const CcxQuadraturePoint *rule = &rule_points[order[k]];
        double jacobian = 0.0;
        double delta = 0.0;

        status = shell_strain_matrices(geometry, rule->natural[0],
                                       rule->natural[1], bm, bb, bs,
                                       &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        status = shell_point_basis(geometry, rule->natural[0],
                                   rule->natural[1], shape, dshape,
                                   &jacobian, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_shape_global_point(geometry, shape, point_global[k]);
        for (i = 0; i < 3; ++i) {
            membrane[k][i] = 0.0;
            bending[k][i] = 0.0;
            for (j = 0; j < dof_count; ++j) {
                membrane[k][i] += bm[i][j] * local_displacement[j];
                bending[k][i] += bb[i][j] * local_displacement[j];
            }
        }
        if (nodal_temperature_change != NULL) {
            for (i = 0; i < geometry->node_count; ++i) {
                delta += shape[i] * nodal_temperature_change[i];
            }
        }
        delta_temperature[k] = delta;
        area_weight[k] = rule->weight * jacobian;
    }
    for (a = 0; a < layer_count; ++a) {
        const CcxShellCompositeLayer *layer =
            &geometry->composite_layers[a];
        CcxShellGeometry view;
        CcxMaterial resolved;
        const CcxMaterial *material = NULL;

        status = shell_composite_layer_material(geometry, a, &resolved,
                                                &material, error);
        if (status != CCX_OK) {
            return status;
        }
        shell_composite_layer_view(geometry, a, &view);
        for (q = 0; q < 2; ++q) {
            double zeta = (q == 0) ? -CCX_SHELL_INV_SQRT3
                                   : CCX_SHELL_INV_SQRT3;
            double z = layer->z_center + 0.5 * zeta * layer->thickness;

            for (k = 0; k < rule_count; ++k) {
                const CcxQuadraturePoint *rule =
                    &rule_points[order[k]];
                CcxSolidPointResult *out = &points[out_index++];
                double dm[3][3];
                double thermal_strain[6] = {0.0, 0.0, 0.0,
                                            0.0, 0.0, 0.0};
                double layer_strain[3];
                double layer_mechanical[3];
                double layer_stress[3];

                status = shell_plane_stress_matrix(
                    &view, material, point_global[k], dm, error);
                if (status != CCX_OK) {
                    return status;
                }
                if (nodal_temperature_change != NULL) {
                    status = shell_thermal_strain(
                        &view, material, point_global[k],
                        delta_temperature[k], thermal_strain, error);
                    if (status != CCX_OK) {
                        return status;
                    }
                }
                for (i = 0; i < 3; ++i) {
                    layer_strain[i] =
                        membrane[k][i] + z * bending[k][i];
                    layer_mechanical[i] = layer_strain[i];
                }
                layer_mechanical[0] -= thermal_strain[0];
                layer_mechanical[1] -= thermal_strain[1];
                layer_mechanical[2] -= thermal_strain[3];
                for (i = 0; i < 3; ++i) {
                    layer_stress[i] = 0.0;
                    for (b = 0; b < 3; ++b) {
                        layer_stress[i] +=
                            dm[i][b] * layer_mechanical[b];
                    }
                }
                memset(local_shell_strain, 0,
                       sizeof(local_shell_strain));
                memset(local_shell_mechanical, 0,
                       sizeof(local_shell_mechanical));
                memset(local_shell_stress, 0,
                       sizeof(local_shell_stress));
                local_shell_strain[0] = layer_strain[0];
                local_shell_strain[1] = layer_strain[1];
                local_shell_strain[3] = layer_strain[2];
                local_shell_mechanical[0] = layer_mechanical[0];
                local_shell_mechanical[1] = layer_mechanical[1];
                local_shell_mechanical[2] = -thermal_strain[2];
                local_shell_mechanical[3] = layer_mechanical[2];
                local_shell_mechanical[4] = -thermal_strain[4];
                local_shell_mechanical[5] = -thermal_strain[5];
                local_shell_stress[0] = layer_stress[0];
                local_shell_stress[1] = layer_stress[1];
                local_shell_stress[3] = layer_stress[2];
                status = ccx_shell_geometry_material_rotation_at(
                    &view, point_global[k], rotation, error);
                if (status != CCX_OK) {
                    return status;
                }
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        qmat[i][j] = rotation[i * 3 + j];
                    }
                }
                memset(out, 0, sizeof(*out));
                out->natural[0] = rule->natural[0];
                out->natural[1] = rule->natural[1];
                out->natural[2] = zeta;
                out->weight = area_weight[k];
                out->layer_index = a;
                out->layer_z = z;
                out->layer_thickness = layer->thickness;
                shell_transform_result(geometry->axes, local_shell_strain,
                                       out->strain, 1);
                shell_transform_result(geometry->axes,
                                       local_shell_mechanical,
                                       out->mechanical_strain, 1);
                shell_transform_result(geometry->axes, local_shell_stress,
                                       out->stress, 0);
                shell_transform_result((const double (*)[3])qmat,
                                       local_shell_strain,
                                       out->local_strain, 1);
                shell_transform_result((const double (*)[3])qmat,
                                       local_shell_mechanical,
                                       out->local_mechanical_strain, 1);
                shell_transform_result((const double (*)[3])qmat,
                                       local_shell_stress,
                                       out->local_stress, 0);
            }
        }
    }
    *point_count = out_index;
    return CCX_OK;
}
