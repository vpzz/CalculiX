#include "beam_section.h"

#include <math.h>
#include <stdio.h>

/* 圆周率常数，与 beam.c 中使用的一致。 */
static const double CCX_BEAM_SECTION_PI = 3.14159265358979323846;

/*
 * 设置截面模块的错误并返回错误码。
 * error：错误对象，可为 NULL；code：错误码；message：中文错误说明。
 * 返回值：传入的错误码。
 */
static int beam_section_fail(CcxError *error, int code, const char *message)
{
    if (error != NULL && error->code == CCX_OK) {
        error->code = code;
        error->line = 0;
        snprintf(error->message, sizeof(error->message), "%s", message);
    }
    return code;
}

/*
 * 判断数值是否为有限正数。
 * value：待检查的数值。
 * 返回值：是有限正数返回 1，否则返回 0。
 */
static int beam_section_positive_finite(double value)
{
    return isfinite(value) && value > 0.0;
}

/*
 * 计算梁截面几何性质：面积、两个方向的惯性矩、扭转常数和有效剪切面积。
 * shape：截面形状；parameters：形状参数，含义见 beam_section.h；
 * properties：输出截面几何性质；error：错误对象，可为 NULL。
 * 返回值：成功返回 CCX_OK；未知形状返回 CCX_ERR_UNSUPPORTED；
 * 参数非法返回 CCX_ERR_INPUT。
 *
 * 约定说明：
 * 1. RECT 与 CIRC 的面积、惯性矩、扭转常数、剪切修正系数与 beam.c 现有
 *    beam_section_properties 完全一致。CIRC 的 d1、d2 按椭圆两个直径处理。
 * 2. PIPE 按圆环截面计算，剪切修正系数取 0.5。
 * 3. BOX 按同心矩形薄壁闭合截面近似计算，不处理质心偏移，也不考虑壁厚
 *    引起的惯性矩平行移轴修正；壁厚顺序依据 beamintscheme.f 的积分点定位：
 *    t1 为局部 1 正方向壁厚，t2 为局部 2 负方向壁厚，t3 为局部 1 负方向
 *    壁厚，t4 为局部 2 正方向壁厚。扭转常数采用闭口薄壁 Bredt 公式。
 */
int ccx_beam_section_properties(CcxBeamSectionShape shape,
                                const double parameters[6],
                                CcxBeamSectionProperties *properties,
                                CcxError *error)
{
    double d1;
    double d2;

    if (parameters == NULL || properties == NULL) {
        return beam_section_fail(error, CCX_ERR_INPUT,
                                 "梁截面参数或输出指针为空");
    }
    properties->area = 0.0;
    properties->inertia1 = 0.0;
    properties->inertia2 = 0.0;
    properties->torsion = 0.0;
    properties->shear_area = 0.0;

    switch (shape) {
    case CCX_BEAM_SECTION_RECT:
        d1 = parameters[0];
        d2 = parameters[1];
        if (!beam_section_positive_finite(d1) ||
            !beam_section_positive_finite(d2)) {
            return beam_section_fail(error, CCX_ERR_INPUT,
                                     "矩形截面尺寸必须为有限正数");
        }
        properties->area = d1 * d2;
        properties->inertia1 = d1 * d2 * d2 * d2 / 12.0;
        properties->inertia2 = d2 * d1 * d1 * d1 / 12.0;
        {
            double a = (d1 > d2) ? d1 : d2;
            double b = (d1 > d2) ? d2 : d1;

            properties->torsion =
                a * b * b * b *
                (1.0 / 3.0 - 0.21 * (b / a) *
                                 (1.0 - (b * b * b * b) /
                                            (12.0 * a * a * a * a)));
        }
        properties->shear_area = (5.0 / 6.0) * properties->area;
        return CCX_OK;

    case CCX_BEAM_SECTION_CIRC:
        d1 = parameters[0];
        d2 = parameters[1];
        if (!beam_section_positive_finite(d1) ||
            !beam_section_positive_finite(d2)) {
            return beam_section_fail(error, CCX_ERR_INPUT,
                                     "圆形截面直径必须为有限正数");
        }
        properties->area = 0.25 * CCX_BEAM_SECTION_PI * d1 * d2;
        properties->inertia1 =
            CCX_BEAM_SECTION_PI * d1 * d1 * d1 * d2 / 64.0;
        properties->inertia2 =
            CCX_BEAM_SECTION_PI * d2 * d2 * d2 * d1 / 64.0;
        properties->torsion = properties->inertia1 + properties->inertia2;
        properties->shear_area = 0.9 * properties->area;
        return CCX_OK;

    case CCX_BEAM_SECTION_PIPE:
        {
            double outer = parameters[0];
            double thickness = parameters[1];
            double inner;
            double fourth;

            if (!beam_section_positive_finite(outer) ||
                !beam_section_positive_finite(thickness)) {
                return beam_section_fail(error, CCX_ERR_INPUT,
                                         "圆管截面外半径和壁厚必须为有限正数");
            }
            if (thickness >= outer) {
                return beam_section_fail(error, CCX_ERR_INPUT,
                                         "圆管截面壁厚必须小于外半径");
            }
            inner = outer - thickness;
            fourth = outer * outer * outer * outer -
                     inner * inner * inner * inner;
            properties->area = CCX_BEAM_SECTION_PI *
                               (outer * outer - inner * inner);
            properties->inertia1 =
                CCX_BEAM_SECTION_PI * fourth / 4.0;
            properties->inertia2 = properties->inertia1;
            properties->torsion = CCX_BEAM_SECTION_PI * fourth / 2.0;
            properties->shear_area = 0.5 * properties->area;
            return CCX_OK;
        }

    case CCX_BEAM_SECTION_BOX:
        {
            double a = parameters[0];
            double b = parameters[1];
            double t1 = parameters[2];
            double t2 = parameters[3];
            double t3 = parameters[4];
            double t4 = parameters[5];
            double inner_a;
            double inner_b;
            double center_a;
            double center_b;
            double numerator;
            double denominator;

            if (!beam_section_positive_finite(a) ||
                !beam_section_positive_finite(b) ||
                !beam_section_positive_finite(t1) ||
                !beam_section_positive_finite(t2) ||
                !beam_section_positive_finite(t3) ||
                !beam_section_positive_finite(t4)) {
                return beam_section_fail(error, CCX_ERR_INPUT,
                                         "箱形截面尺寸和壁厚必须为有限正数");
            }
            if (t1 + t3 >= a || t2 + t4 >= b) {
                return beam_section_fail(error, CCX_ERR_INPUT,
                                         "箱形截面壁厚之和不小于对应外尺寸，截面退化");
            }
            inner_a = a - t1 - t3;
            inner_b = b - t2 - t4;
            properties->area = a * b - inner_a * inner_b;
            properties->inertia1 =
                a * b * b * b / 12.0 -
                inner_a * inner_b * inner_b * inner_b / 12.0;
            properties->inertia2 =
                b * a * a * a / 12.0 -
                inner_b * inner_a * inner_a * inner_a / 12.0;
            center_a = a - 0.5 * (t1 + t3);
            center_b = b - 0.5 * (t2 + t4);
            numerator = 4.0 * center_a * center_a * center_b * center_b;
            denominator = center_b / t1 + center_a / t2 +
                          center_b / t3 + center_a / t4;
            properties->torsion = numerator / denominator;
            properties->shear_area = 0.5 * properties->area;
            return CCX_OK;
        }

    default:
        return beam_section_fail(error, CCX_ERR_UNSUPPORTED,
                                 "梁截面形状不支持");
    }
}
