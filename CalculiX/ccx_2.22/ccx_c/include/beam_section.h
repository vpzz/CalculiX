#ifndef CCX_C_BEAM_SECTION_H
#define CCX_C_BEAM_SECTION_H

#include "ccx_types.h"

/*
 * 梁截面形状类型。
 * RECT 为矩形，CIRC 为圆形或椭圆形，PIPE 为圆管，BOX 为矩形薄壁箱形。
 */
typedef enum CcxBeamSectionShape {
    CCX_BEAM_SECTION_RECT = 1,
    CCX_BEAM_SECTION_CIRC = 2,
    CCX_BEAM_SECTION_PIPE = 3,
    CCX_BEAM_SECTION_BOX = 4
} CcxBeamSectionShape;

/*
 * 梁截面几何性质。
 * area 为截面积；inertia1 为绕局部 1 轴的惯性矩（沿用 beam.c 的 I1：
 * ∫ y2^2 dA，矩形为 d1*d2^3/12）；inertia2 为绕局部 2 轴的惯性矩
 * （沿用 beam.c 的 I2：∫ y1^2 dA，矩形为 d2*d1^3/12）；
 * torsion 为扭转常数 J；shear_area 为 Timoshenko 有效剪切面积。
 */
typedef struct CcxBeamSectionProperties {
    double area;        /* 截面积 */
    double inertia1;    /* 沿用 beam.c 的 I1：∫ y2^2 dA，即 d1*d2^3/12 约定 */
    double inertia2;    /* 沿用 beam.c 的 I2：∫ y1^2 dA，即 d2*d1^3/12 约定 */
    double torsion;     /* 扭转常数 J */
    double shear_area;  /* Timoshenko 有效剪切面积 */
} CcxBeamSectionProperties;

/*
 * 计算梁截面几何性质。
 * shape：截面形状，取值见 CcxBeamSectionShape；
 * parameters：形状参数数组，含义随形状而变：
 *   RECT：[0]=局部 1 方向厚度 d1，[1]=局部 2 方向厚度 d2；
 *   CIRC：[0]=局部 1 方向直径 d1，[1]=局部 2 方向直径 d2；
 *   PIPE：[0]=外半径 R，[1]=壁厚 t，且 0<t<R；
 *   BOX：[0]=局部 1 方向外尺寸 a，[1]=局部 2 方向外尺寸 b，
 *        [2..5]=t1、t2、t3、t4，依次对应局部 1 正方向、局部 2 负方向、
 *        局部 1 负方向、局部 2 正方向壁厚，并要求 t1+t3<a、t2+t4<b；
 * properties：输出截面几何性质；
 * error：错误对象，可为 NULL。
 * 返回值：成功返回 CCX_OK；未知形状返回 CCX_ERR_UNSUPPORTED；
 * 参数非法返回 CCX_ERR_INPUT。
 */
int ccx_beam_section_properties(CcxBeamSectionShape shape,
                                const double parameters[6],
                                CcxBeamSectionProperties *properties,
                                CcxError *error);

#endif
