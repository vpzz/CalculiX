/*
 * 点质量单元：质量矩阵、重力载荷和离心载荷。
 */

#include "mass.h"

#include <math.h>
#include <string.h>

/*
 * 校验点质量单元定义是否完整有效。
 * element：待校验单元；mass：输出质量值；error：错误对象。
 * 返回值：成功返回 CCX_OK，非 MASS 单元、缺少 *MASS 或质量非法时返回错误码。
 */
static int mass_check_element(const CcxElement *element, double *mass,
                              CcxError *error)
{
    const CcxElementTypeInfo *info;

    if (element == NULL || mass == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "点质量单元输入为空");
        return error->code;
    }
    info = ccx_element_type_info(element->type);
    if (info == NULL || info->category != CCX_CATEGORY_MASS) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "不是 MASS 点质量单元");
        return error->code;
    }
    if (!element->mass_defined) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "点质量单元缺少 *MASS 定义：%" PRId64, element->id);
        return error->code;
    }
    if (!(element->mass_value > 0.0) || !isfinite(element->mass_value)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0,
                      "点质量单元质量必须为正的有限数：%" PRId64, element->id);
        return error->code;
    }
    *mass = element->mass_value;
    return CCX_OK;
}

/*
 * 计算 MASS 单元的局部质量矩阵。
 * element：点质量单元；mass：输出 3x3 行主序局部质量矩阵（先清零）；
 * error：错误对象。单节点点质量只对三个平移自由度贡献对角质量 m，
 * 不包含转动惯量，与旧程序的处理一致。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
int ccx_mass_local_mass(const CcxElement *element, double *mass,
                        CcxError *error)
{
    double value;
    int status;
    int i;

    if (mass == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "点质量矩阵输出为空");
        return error->code;
    }
    status = mass_check_element(element, &value, error);
    if (status != CCX_OK) {
        return status;
    }
    memset(mass, 0, 9 * sizeof(*mass));
    for (i = 0; i < 3; ++i) {
        mass[i * 3 + i] = value;
    }
    return CCX_OK;
}

/*
 * 计算 MASS 单元的重力等效节点载荷。
 * element：点质量单元；magnitude：重力加速度幅值；direction：单位方向向量；
 * load：输出长度 3 的局部载荷（x、y、z 平移）；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 每个平移自由度的载荷为 m*g*n_i；二维/轴对称模型中的非活跃分量由调用方
 * 按活动自由度掩码清除。
 */
int ccx_mass_gravity_load(const CcxElement *element, double magnitude,
                          const double direction[3], double *load,
                          CcxError *error)
{
    double value;
    int status;
    int i;

    if (load == NULL || direction == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "点质量重力载荷输入为空");
        return error->code;
    }
    status = mass_check_element(element, &value, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!isfinite(magnitude)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "重力幅值必须为有限数");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        if (!isfinite(direction[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "重力方向分量必须为有限数");
            return error->code;
        }
        load[i] = value * magnitude * direction[i];
    }
    return CCX_OK;
}

/*
 * 计算 MASS 单元的离心等效节点载荷。
 * element：点质量单元；coordinates：单元节点整体坐标数组（仅使用第一节点）；
 * omega_squared：角速度平方 ω²；center：旋转轴上的参考点；axis：单位旋转轴；
 * load：输出长度 3 的局部载荷；error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 * 离心力为 m*ω²*r_perp，其中 r_perp 为节点相对旋转轴参考点的垂向向量；
 * 二维/轴对称模型中的非活跃分量由调用方按活动自由度掩码清除。
 */
int ccx_mass_centrifugal_load(const CcxElement *element,
                              const double coordinates[][3],
                              double omega_squared, const double center[3],
                              const double axis[3], double *load,
                              CcxError *error)
{
    double value;
    double r[3];
    double projection;
    int status;
    int i;

    if (load == NULL || coordinates == NULL || center == NULL || axis == NULL) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "点质量离心载荷输入为空");
        return error->code;
    }
    status = mass_check_element(element, &value, error);
    if (status != CCX_OK) {
        return status;
    }
    if (!isfinite(omega_squared)) {
        ccx_error_set(error, CCX_ERR_INPUT, 0, "离心载荷 ω² 必须为有限数");
        return error->code;
    }
    projection = 0.0;
    for (i = 0; i < 3; ++i) {
        if (!isfinite(coordinates[0][i]) || !isfinite(center[i]) ||
            !isfinite(axis[i])) {
            ccx_error_set(error, CCX_ERR_INPUT, 0,
                          "离心载荷坐标、轴上点或轴向分量必须为有限数");
            return error->code;
        }
        r[i] = coordinates[0][i] - center[i];
        projection += r[i] * axis[i];
    }
    for (i = 0; i < 3; ++i) {
        double perpendicular = r[i] - projection * axis[i];
        load[i] = value * omega_squared * perpendicular;
    }
    return CCX_OK;
}
