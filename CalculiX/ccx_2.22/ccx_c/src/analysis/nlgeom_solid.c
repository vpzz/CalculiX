/*
 * 几何非线性静力分析：nlgeom_solid 源文件。
 */

#include "nlgeom_internal.h"

/*
 * 判断二维实体单元类型是否属于小应变材料非线性支持范围。
 * type：单元类型。
 * 返回值：平面应变 CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力
 * CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 单元返回 1，其余类型返回 0。
 */
int nl_solid_2d_material_supported(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_CPE6 || type == CCX_ELEMENT_CPE8 ||
           type == CCX_ELEMENT_CPE8R ||
           type == CCX_ELEMENT_CPS3 || type == CCX_ELEMENT_CPS4 ||
           type == CCX_ELEMENT_CPS4R ||
           type == CCX_ELEMENT_CPS6 || type == CCX_ELEMENT_CPS8 ||
           type == CCX_ELEMENT_CPS8R ||
           type == CCX_ELEMENT_CAX3 || type == CCX_ELEMENT_CAX4 ||
           type == CCX_ELEMENT_CAX4R ||
           type == CCX_ELEMENT_CAX6 || type == CCX_ELEMENT_CAX8 ||
           type == CCX_ELEMENT_CAX8R;
}

/*
 * 判断二维实体单元类型是否属于几何非线性（StVK）支持范围。
 * type：单元类型。
 * 返回值：平面应变 CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力
 * CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 返回 1，其余二维类型返回 0。
 * 单点减缩单元 CPS4R/CPE4R/CAX4R 同样走 StVK 总拉格朗日格式，并在非线性
 * 内力与切线中叠加参考构型沙漏刚度；CAX8R、CPS8R 和 CPE8R 为 2x2 四点
 * 减缩积分，不设沙漏项。
 */
int nl_solid_2d_nlgeom_supported(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_CPE6 || type == CCX_ELEMENT_CPE8 ||
           type == CCX_ELEMENT_CPE8R ||
           type == CCX_ELEMENT_CPS3 || type == CCX_ELEMENT_CPS4 ||
           type == CCX_ELEMENT_CPS4R ||
           type == CCX_ELEMENT_CPS6 || type == CCX_ELEMENT_CPS8 ||
           type == CCX_ELEMENT_CPS8R ||
           type == CCX_ELEMENT_CAX3 || type == CCX_ELEMENT_CAX4 ||
           type == CCX_ELEMENT_CAX4R ||
           type == CCX_ELEMENT_CAX6 || type == CCX_ELEMENT_CAX8 ||
           type == CCX_ELEMENT_CAX8R;
}

/*
 * 判断二维实体单元类型是否属于超弹性支持范围。
 * type：单元类型。
 * 返回值：平面应变 CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力
 * CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 返回 1，其余类型返回 0。
 * 二维超弹性沿用总拉格朗日格式，阶段38起同时开放减缩积分单元；
 * 单点减缩单元 CPS4R/CPE4R/CAX4R 在单点本构之后累加与线性静力相同的
 * 参考构型沙漏稳定内力和常切线，CAX8R、CPS8R 和 CPE8R 为 2x2 四点减缩
 * 积分且不设沙漏项。
 */
int nl_solid_2d_hyperelastic_supported(CcxElementType type)
{
    return type == CCX_ELEMENT_CPE3 || type == CCX_ELEMENT_CPE4 ||
           type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_CPE6 || type == CCX_ELEMENT_CPE8 ||
           type == CCX_ELEMENT_CPE8R ||
           type == CCX_ELEMENT_CPS3 || type == CCX_ELEMENT_CPS4 ||
           type == CCX_ELEMENT_CPS4R ||
           type == CCX_ELEMENT_CPS6 || type == CCX_ELEMENT_CPS8 ||
           type == CCX_ELEMENT_CPS8R ||
           type == CCX_ELEMENT_CAX3 || type == CCX_ELEMENT_CAX4 ||
           type == CCX_ELEMENT_CAX4R ||
           type == CCX_ELEMENT_CAX6 || type == CCX_ELEMENT_CAX8 ||
           type == CCX_ELEMENT_CAX8R;
}

/*
 * 判断二维实体单元是否按平面应力条件求解面外应变。
 * type：单元类型。
 * 返回值：CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 返回 1，其余类型返回 0。
 */
static int nl_solid_plane_stress_type(CcxElementType type)
{
    return type == CCX_ELEMENT_CPS3 || type == CCX_ELEMENT_CPS4 ||
           type == CCX_ELEMENT_CPS4R ||
           type == CCX_ELEMENT_CPS6 || type == CCX_ELEMENT_CPS8 ||
           type == CCX_ELEMENT_CPS8R;
}

/*
 * 判断二维实体单元类型是否为需要沙漏稳定项的单点减缩积分单元。
 * type：单元类型。
 * 返回值：CPS4R、CPE4R 或 CAX4R 返回 1，其余类型返回 0。
 */
static int nl_solid_reduced_2d_hourglass_type(CcxElementType type)
{
    return type == CCX_ELEMENT_CPS4R || type == CCX_ELEMENT_CPE4R ||
           type == CCX_ELEMENT_CAX4R;
}

/*
 * 计算二维实体单元积分点的体积权重和轴对称半径。
 * geometry：实体单元几何；shape：当前积分点形状函数；rule_weight：积分规则
 * 权重；volume_weight：输出面积乘厚度或 2*pi*r 的体积权重；radius：输出轴对称
 * 半径，非轴对称单元写 0；error：错误对象。
 * 返回值：成功返回 CCX_OK，轴对称积分点半径非正或非有限返回 CCX_ERR_MODEL。
 * 平面应变单元使用截面厚度，轴对称单元使用 2*pi*r 体积测度。
 */
static int nl_solid_measure_2d(const CcxSolidGeometry *geometry,
                               const CcxSolidShape *shape, double rule_weight,
                               double *volume_weight, double *radius,
                               CcxError *error)
{
    double point_radius = 0.0;
    int i;

    if (ccx_element_type_is_axisymmetric(geometry->type)) {
        for (i = 0; i < geometry->node_count; ++i) {
            point_radius += shape->shape[i] * geometry->node_coordinates[i][0];
        }
        if (!(point_radius > 0.0) || !isfinite(point_radius)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "轴对称单元积分点半径必须为正");
            return error->code;
        }
        *volume_weight = rule_weight * shape->jacobian_det * 2.0 * CCX_NL_PI *
                         point_radius;
    } else {
        double point_thickness =
            ccx_solid_shape_thickness(geometry, shape);

        if (!(point_thickness > 0.0) || !isfinite(point_thickness)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维实体积分点插值厚度必须为正的有限数");
            return error->code;
        }
        *volume_weight = rule_weight * shape->jacobian_det *
                         point_thickness;
    }
    *radius = point_radius;
    return CCX_OK;
}

/*
 * 形成二维实体单元积分点的应变-位移矩阵 B，列顺序为节点径向/水平与轴向/
 * 竖向自由度交替排列。
 * geometry：二维实体几何；shape：形状函数；radius：轴对称半径；b_matrix：
 * 输出 6x60 矩阵，行顺序为 xx、yy、zz、xy、xz、yz。
 * 平面应变固定 zz 与 xz、yz 应变为零；轴对称把 zz 作为环向应变并对径向自由度
 * 填入形状函数除以半径的项。
 */
static void nl_solid_b_matrix_2d(const CcxSolidGeometry *geometry,
                                 const CcxSolidShape *shape, double radius,
                                 double b_matrix[CCX_SOLID_COMPONENTS]
                                                 [CCX_MAX_ELEMENT_DOFS])
{
    int node;
    int col;
    int axisymmetric = ccx_element_type_is_axisymmetric(geometry->type);

    memset(b_matrix, 0,
           CCX_SOLID_COMPONENTS * CCX_MAX_ELEMENT_DOFS * sizeof(**b_matrix));
    for (node = 0; node < geometry->node_count; ++node) {
        col = node * 2;
        b_matrix[0][col] = shape->derivative_global[node][0];
        b_matrix[1][col + 1] = shape->derivative_global[node][1];
        b_matrix[3][col] = shape->derivative_global[node][1];
        b_matrix[3][col + 1] = shape->derivative_global[node][0];
        if (axisymmetric) {
            b_matrix[2][col] = shape->shape[node] / radius;
        }
    }
}

/*
 * 计算给定厚度伸长下超弹性平面应力条件的面外第二 Piola 应力。
 * material：已按温度解析的超弹性材料；
 * deformation：当前面内变形梯度，仅使用左上 2x2 块与单位厚度分量；
 * stretch：候选厚度伸长 lambda_z；
 * stress：输出六分量第二 Piola-Kirchhoff 应力；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，材料应力求值失败返回相应错误码。
 * 构造 Fzz=stretch 且其余面外分量为零的 3x3 变形梯度，调用材料层超弹性
 * 应力函数，结果中的 zz 分量即平面应力约束函数 Szz(lambda_z)。
 */
static int nl_solid_hyperelastic_szz(const CcxMaterial *material,
                                     double deformation[3][3],
                                     double stretch, double stress[6],
                                     CcxError *error)
{
    double local[3][3];
    int i;
    int j;

    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            local[i][j] = deformation[i][j];
        }
    }
    local[2][2] = stretch;
    return ccx_material_hyperelastic_stress(
        material, (const double (*)[3])local, stress, error);
}

/*
 * 求解超弹性平面应力条件 Szz(lambda_z)=0 的厚度伸长。
 * material：已按温度解析的超弹性材料；
 * deformation：当前面内变形梯度（左上 2x2 块有效）；
 * stretch：输出满足 Szz=0 的正厚度伸长 lambda_z；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK；面内变形梯度行列式非正、Szz 无法确定符号
 * 变化区间、应力求值失败或二分未达到收敛要求时返回相应错误码。
 * 面内变形固定而厚度方向变形梯度取 Fzz=lambda_z。以近乎不可压缩估计
 * 1/det(F_in) 为初值，若 Szz>0 说明试算拉伸过大则向下减半扩展区间，若
 * Szz<0 则向上倍增扩展区间；确定异号区间后用二分法求根。最终检查应力
 * 有限以及 |Szz| 相对应力尺度收敛，避免求解失败后继续计算。
 */
static int nl_solid_plane_stress_hyperelastic_solve(
    const CcxMaterial *material, double deformation[3][3],
    double *stretch, CcxError *error)
{
    double stress[6];
    double in_plane_det;
    double guess;
    double low = 0.0;
    double high = 0.0;
    double mid;
    double f_mid;
    double floor;
    double scale;
    double value;
    int found = 0;
    int iteration;
    int i;
    int status;

    in_plane_det = deformation[0][0] * deformation[1][1] -
                   deformation[0][1] * deformation[1][0];
    if (!(in_plane_det > 1.0e-12) || !isfinite(in_plane_det)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力超弹性面内变形梯度行列式非正");
        return error->code;
    }
    guess = 1.0 / in_plane_det;
    if (!(guess > 0.0) || !isfinite(guess)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力超弹性厚度伸长初值无效");
        return error->code;
    }
    status = nl_solid_hyperelastic_szz(material, deformation, guess, stress,
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    f_mid = stress[2];
    if (!isfinite(f_mid)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力超弹性 Szz 非有限");
        return error->code;
    }
    if (f_mid == 0.0) {
        *stretch = guess;
        return CCX_OK;
    }
    if (f_mid > 0.0) {
        high = guess;
        low = guess;
        floor = 1.0e-6 * guess;
        if (!(floor > 0.0) || !isfinite(floor)) {
            floor = 1.0e-12;
        }
        for (iteration = 0; iteration < 200; ++iteration) {
            low *= 0.5;
            if (low < floor) {
                low = floor;
            }
            status = nl_solid_hyperelastic_szz(material, deformation, low,
                                               stress, error);
            if (status != CCX_OK) {
                return status;
            }
            if (!isfinite(stress[2])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "平面应力超弹性 Szz 非有限");
                return error->code;
            }
            if (stress[2] <= 0.0) {
                found = 1;
                break;
            }
            if (low <= floor) {
                break;
            }
        }
        if (!found) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "平面应力超弹性 Szz=0 无法确定下限区间");
            return error->code;
        }
    } else {
        low = guess;
        high = guess;
        for (iteration = 0; iteration < 200; ++iteration) {
            high *= 2.0;
            if (!isfinite(high) || high > 1.0e15) {
                break;
            }
            status = nl_solid_hyperelastic_szz(material, deformation, high,
                                               stress, error);
            if (status != CCX_OK) {
                return status;
            }
            if (!isfinite(stress[2])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "平面应力超弹性 Szz 非有限");
                return error->code;
            }
            if (stress[2] >= 0.0) {
                found = 1;
                break;
            }
        }
        if (!found) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "平面应力超弹性 Szz=0 无法确定上限区间");
            return error->code;
        }
    }
    for (iteration = 0; iteration < 120; ++iteration) {
        mid = 0.5 * (low + high);
        if (!(mid > low && mid < high)) {
            break;
        }
        status = nl_solid_hyperelastic_szz(material, deformation, mid,
                                           stress, error);
        if (status != CCX_OK) {
            return status;
        }
        f_mid = stress[2];
        if (!isfinite(f_mid)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "平面应力超弹性 Szz 非有限");
            return error->code;
        }
        if (f_mid > 0.0) {
            high = mid;
        } else {
            low = mid;
        }
        if (high - low <= 1.0e-14 * fmax(1.0, fabs(mid))) {
            break;
        }
    }
    mid = 0.5 * (low + high);
    status = nl_solid_hyperelastic_szz(material, deformation, mid, stress,
                                       error);
    if (status != CCX_OK) {
        return status;
    }
    f_mid = stress[2];
    scale = 1.0;
    for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
        value = fabs(stress[i]);
        if (value > scale) {
            scale = value;
        }
    }
    if (!isfinite(f_mid) || fabs(f_mid) > 1.0e-7 * scale) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力超弹性 Szz=0 求解未收敛");
        return error->code;
    }
    *stretch = mid;
    return CCX_OK;
}

/*
 * 按 StVK 平面应力条件 Szz=0 计算面外 Green-Lagrange 应变与厚度伸长。
 * material：已按温度解析的各向同性线弹性材料；exx、eyy：面内 Green-Lagrange
 * 正应变；ezz：输出面外 Green-Lagrange 应变；stretch：输出厚度伸长
 * lambda_z=sqrt(1+2*Ezz)；error：错误对象。
 * 返回值：成功返回 CCX_OK，弹性常数无效或 1+2*Ezz 非正返回 CCX_ERR_MODEL。
 * 面外条件为 Szz=lambda*(E_xx+E_yy+E_zz)+2*mu*E_zz=0，解得
 * E_zz=-lambda/(lambda+2*mu)*(E_xx+E_yy)，并要求 1+2*Ezz>0。
 */
static int nl_solid_plane_stress_stvk(const CcxMaterial *material, double exx,
                                      double eyy, double *ezz,
                                      double *stretch, CcxError *error)
{
    double lambda;
    double shear;
    double denominator;
    double out_of_plane;
    double factor;

    lambda = material->young * material->poisson /
             ((1.0 + material->poisson) *
              (1.0 - 2.0 * material->poisson));
    shear = material->young / (2.0 * (1.0 + material->poisson));
    denominator = lambda + 2.0 * shear;
    if (!(denominator > 0.0) || !isfinite(denominator) ||
        !isfinite(lambda)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力 StVK 弹性常数无效：%s", material->name);
        return error->code;
    }
    out_of_plane = -(lambda / denominator) * (exx + eyy);
    if (!isfinite(out_of_plane)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力 StVK 面外应变非有限：%s", material->name);
        return error->code;
    }
    factor = 1.0 + 2.0 * out_of_plane;
    if (!(factor > 0.0) || !isfinite(factor)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力 StVK 面外伸长非正：%s", material->name);
        return error->code;
    }
    *ezz = out_of_plane;
    *stretch = sqrt(factor);
    return CCX_OK;
}

/*
 * 把三维材料切线缩聚为平面应力面内一致切线。
 * d_matrix：输入 6x6 全三维材料切线，输出缩聚后的 6x6 切线，仅保留
 * xx、yy、xy 工程剪应变对应行列，面外与横向剪切行列清零；error：错误对象。
 * 返回值：成功返回 CCX_OK，Dzz 非正或非有限返回 CCX_ERR_MODEL。
 * 缩聚公式为 D_ab - D_a2*D_2b/D_22（a、b 取 xx、yy、xy 工程剪分量），
 * 对应 Szz=0 约束下 S 对面内 Green-Lagrange 应变的导数；线弹性 StVK 和
 * 超弹性平面应力路径均使用该缩聚。
 */
static int nl_solid_plane_stress_tangent(double d_matrix[36],
                                         CcxError *error)
{
    static const int in_plane[3] = {0, 1, 3};
    double full[36];
    double d22;
    int a;
    int b;
    int row;
    int column;

    memcpy(full, d_matrix, sizeof(full));
    d22 = full[2 * CCX_SOLID_COMPONENTS + 2];
    if (!(d22 > 0.0) || !isfinite(d22)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "平面应力切线缩聚 Dzz 无效");
        return error->code;
    }
    memset(d_matrix, 0, 36 * sizeof(*d_matrix));
    for (a = 0; a < 3; ++a) {
        for (b = 0; b < 3; ++b) {
            row = in_plane[a];
            column = in_plane[b];
            d_matrix[row * CCX_SOLID_COMPONENTS + column] =
                full[row * CCX_SOLID_COMPONENTS + column] -
                full[row * CCX_SOLID_COMPONENTS + 2] *
                    full[2 * CCX_SOLID_COMPONENTS + column] /
                    d22;
        }
    }
    return CCX_OK;
}

/*
 * 计算二维几何非线性含热膨胀时的机械 Green-Lagrange 应变与平面应力总厚度伸长。
 * material：已按积分点总温度解析的线弹性材料；
 * deformation：输入/输出 3x3 总变形梯度（二维面内块与 Fzz/环向伸长；
 * 平面应力时 Fzz 由本函数按 Szz=0 求解并写回总厚度伸长）；
 * thermal_strain：六分量热应变（xx、yy、zz、xy、xz、yz，工程剪应变）；
 * plane_stress：1 表示平面应力，由 Szz=0 确定机械厚度伸长；
 * mechanical：输出六分量机械 Green-Lagrange 应变（工程剪应变）；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，平面应力面外伸长非正或弹性常数无效返回相应错误码。
 * 按旧程序 calcmechstrain 约定，先从总变形梯度扣除对称热伸长矩阵 H 得到
 * 机械变形梯度 W=F-H，再由 W^T W 计算机械 Green-Lagrange 应变；因此总应变
 * 由 F^T F 给出，机械应变为 E(W)，热应变为二者之差。轴对称环向分量与
 * 平面应变面外分量同样在 W 中扣除热伸长；平面应力由 Szz=0 解 Wzz 后
 * 写回总厚度伸长 Fzz=Wzz+Hzz。
 */
static int nl_solid_2d_thermal_mechanical(const CcxMaterial *material,
                                          double deformation[3][3],
                                          const double thermal_strain[6],
                                          int plane_stress,
                                          double mechanical[6],
                                          CcxError *error)
{
    double thermal_matrix[3][3];
    double mechanical_deformation[3][3];
    double cauchy_green[3][3];
    double value;
    int i;
    int j;
    int k;

    memset(thermal_matrix, 0, sizeof(thermal_matrix));
    thermal_matrix[0][0] = thermal_strain[0];
    thermal_matrix[1][1] = thermal_strain[1];
    thermal_matrix[2][2] = thermal_strain[2];
    thermal_matrix[0][1] = thermal_matrix[1][0] = 0.5 * thermal_strain[3];
    thermal_matrix[0][2] = thermal_matrix[2][0] = 0.5 * thermal_strain[4];
    thermal_matrix[1][2] = thermal_matrix[2][1] = 0.5 * thermal_strain[5];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            mechanical_deformation[i][j] =
                deformation[i][j] - thermal_matrix[i][j];
        }
    }
    if (plane_stress) {
        double exx = 0.0;
        double eyy = 0.0;
        double ezz = 0.0;
        double stretch = 1.0;
        int status;

        for (k = 0; k < 3; ++k) {
            exx += mechanical_deformation[k][0] *
                   mechanical_deformation[k][0];
            eyy += mechanical_deformation[k][1] *
                   mechanical_deformation[k][1];
        }
        exx = 0.5 * (exx - 1.0);
        eyy = 0.5 * (eyy - 1.0);
        status = nl_solid_plane_stress_stvk(
            material, exx, eyy, &ezz, &stretch, error);
        if (status != CCX_OK) {
            return status;
        }
        mechanical_deformation[2][2] = stretch;
        deformation[2][2] = stretch + thermal_matrix[2][2];
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            value = 0.0;
            for (k = 0; k < 3; ++k) {
                value += mechanical_deformation[k][i] *
                         mechanical_deformation[k][j];
            }
            cauchy_green[i][j] = value;
        }
    }
    mechanical[0] = 0.5 * (cauchy_green[0][0] - 1.0);
    mechanical[1] = 0.5 * (cauchy_green[1][1] - 1.0);
    mechanical[2] = 0.5 * (cauchy_green[2][2] - 1.0);
    mechanical[3] = cauchy_green[0][1];
    mechanical[4] = cauchy_green[0][2];
    mechanical[5] = cauchy_green[1][2];
    for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
        if (!isfinite(mechanical[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "二维大变形热弹性机械应变非有限：%s",
                          material->name);
            return error->code;
        }
    }
    return CCX_OK;
}

/*
 * 按实体单元材料方向旋转积分点解析材料副本的各向异性弹性矩阵。
 * cache：单元缓存（提供材料方向定义）；shape：积分点形状函数；material：
 * 已按积分点温度解析的材料副本，函数就地修改其弹性矩阵；error：错误对象。
 * 返回值：成功返回 CCX_OK，圆柱方向轴点计算或矩阵旋转失败返回相应错误码。
 * 各向同性材料、无材料方向或非各向异性弹性材料保持原样不变。
 */
static int nl_rotate_solid_material(const CcxNlElementCache *cache,
                                    const CcxSolidShape *shape,
                                    CcxMaterial *material, CcxError *error)
{
    double axes[9];
    double rotated[36];
    double point[3];
    int a;
    int j;
    int status;

    if (!ccx_material_is_anisotropic_elastic(material)) {
        return CCX_OK;
    }
    if (!cache->solid.material_rotation_defined &&
        !cache->solid.material_cylindrical_defined) {
        return CCX_OK;
    }
    if (cache->solid.material_cylindrical_defined) {
        for (j = 0; j < 3; ++j) {
            point[j] = 0.0;
        }
        for (a = 0; a < cache->node_count; ++a) {
            for (j = 0; j < 3; ++j) {
                point[j] += shape->shape[a] *
                            cache->solid.node_coordinates[a][j];
            }
        }
        status = ccx_solid_orientation_axes_at(&cache->solid, point, axes,
                                               error);
        if (status != CCX_OK) {
            return status;
        }
    } else {
        memcpy(axes, cache->solid.material_rotation, sizeof(axes));
    }
    status = ccx_elastic_matrix_rotate(material->elastic_matrix, axes,
                                       rotated, error);
    if (status != CCX_OK) {
        return status;
    }
    memcpy(material->elastic_matrix, rotated, sizeof(rotated));
    return CCX_OK;
}

/*
 * 按给定局部总位移计算三维实体单元各积分点的当前 Green-Lagrange 应变。
 * cache：单元缓存；u_local：单元局部总位移；strains：输出 6*积分点数
 * 应变数组（xx、yy、zz、xy、xz、yz，剪应变为工程剪应变约定，与
 * nl_solid_internal 一致）；point_count：输出积分点数量；error：错误对象。
 * 返回值：成功返回 CCX_OK，单元类型不支持或形函数求值失败返回相应错误码。
 */
int nl_solid_green_strain(const CcxNlElementCache *cache,
                          const double *u_local, double *strains,
                          int *point_count, CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    double displacement_gradient[3][3];
    int point;
    int a;
    int i;
    int j;
    int status;

    if (cache == NULL || cache->info == NULL ||
        cache->info->category != CCX_CATEGORY_SOLID ||
        cache->solid.dimension != 3 || cache->small_strain) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "应力-free 初始应变仅支持三维几何非线性实体单元");
        return error->code;
    }
    rule = ccx_solid_quadrature(cache->element->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "实体单元没有积分规则");
        return error->code;
    }
    for (point = 0; point < rule->point_count; ++point) {
        double *out = strains + (size_t)point * 6;

        status = ccx_solid_shape_evaluate(&cache->solid,
                                          &rule->points[point], &shape,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
        memset(displacement_gradient, 0, sizeof(displacement_gradient));
        for (a = 0; a < cache->node_count; ++a) {
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    displacement_gradient[i][j] +=
                        u_local[a * 3 + i] *
                        shape.derivative_global[a][j];
                }
            }
        }
        out[0] = displacement_gradient[0][0] +
                 0.5 * (displacement_gradient[0][0] *
                            displacement_gradient[0][0] +
                        displacement_gradient[1][0] *
                            displacement_gradient[1][0] +
                        displacement_gradient[2][0] *
                            displacement_gradient[2][0]);
        out[1] = displacement_gradient[1][1] +
                 0.5 * (displacement_gradient[0][1] *
                            displacement_gradient[0][1] +
                        displacement_gradient[1][1] *
                            displacement_gradient[1][1] +
                        displacement_gradient[2][1] *
                            displacement_gradient[2][1]);
        out[2] = displacement_gradient[2][2] +
                 0.5 * (displacement_gradient[0][2] *
                            displacement_gradient[0][2] +
                        displacement_gradient[1][2] *
                            displacement_gradient[1][2] +
                        displacement_gradient[2][2] *
                            displacement_gradient[2][2]);
        out[3] = displacement_gradient[0][1] +
                 displacement_gradient[1][0] +
                 displacement_gradient[0][0] *
                     displacement_gradient[0][1] +
                 displacement_gradient[1][0] *
                     displacement_gradient[1][1] +
                 displacement_gradient[2][0] *
                     displacement_gradient[2][1];
        out[4] = displacement_gradient[0][2] +
                 displacement_gradient[2][0] +
                 displacement_gradient[0][0] *
                     displacement_gradient[0][2] +
                 displacement_gradient[1][0] *
                     displacement_gradient[1][2] +
                 displacement_gradient[2][0] *
                     displacement_gradient[2][2];
        out[5] = displacement_gradient[1][2] +
                 displacement_gradient[2][1] +
                 displacement_gradient[0][1] *
                     displacement_gradient[0][2] +
                 displacement_gradient[1][1] *
                     displacement_gradient[1][2] +
                 displacement_gradient[2][1] *
                     displacement_gradient[2][2];
    }
    if (point_count != NULL) {
        *point_count = rule->point_count;
    }
    return CCX_OK;
}

/*
 * 计算三维或二维实体单元的当前位置内力和切线刚度，并更新积分点试验材料状态。
 * cache：单元缓存；u_local：单元局部自由度总位移；f_local：输出局部内力；
 * k_local：输出局部切线矩阵，传 NULL 时跳过；points：可选积分点结果数组；
 * point_count：可选输出积分点数量；history：增量开始时已提交的积分点材料历史；
 * trial_history：输出当前试验位移下的材料历史，传 NULL 时跳过；
 * nodal_temperature：节点当前温差数组，传 NULL 表示无温度载荷；
 * nodal_total_temperature：节点当前总温度数组，传 NULL 时按温差作为总温度；
 * time_increment：当前增量的时间增量；step_time：增量结束时的分析步时间；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，变形梯度非正或材料更新失败返回相应错误码。
 * 小应变模式下三维应变取位移梯度的对称部分且不装配几何刚度；大变形模式采用
 * 总拉格朗日 Green-Lagrange 应变和第二 Piola-Kirchhoff 应力。二维实体的大变形
 * 模式支持平面应变 CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R（Fzz=1、Ezz=0、面内剪切）、
 * 平面应力 CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R（由 Szz=0 确定 Ezz 与厚度伸长
 * λz=sqrt(1+2Ezz)，要求 1+2Ezz>0，面内应力用缩聚切线）和轴对称
 * CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R（当前半径 r_cur=ΣN_i(r_i+u_ri)、环向
 * 伸长 λθ=r_cur/r_ref、Eθθ=0.5(λθ²-1)、参考构型 2*pi*r_ref 体积权重）的
 * StVK 线弹性，并装配材料切线加几何切线（轴对称含 Sθθ*N_a*N_b/R² 环向项）；
 * 单点减缩单元 CPS4R/CPE4R/CAX4R 在这一 StVK 内力和切线基础上叠加参考构型
 * 沙漏项（内力加 K_hg*u、切线加 K_hg，CAX4R 含环向 u_r/r 项与 2*pi*r 测度），
 * CAX8R、CPS8R 和 CPE8R 的 2x2 四点减缩积分不设沙漏项。二维大变形模式还支持全部二维实体
 * 单元的可压缩超弹性：完全积分 CPE3/CPE4/CPE6/CPE8、CPS3/CPS4/CPS6/CPS8、
 * CAX3/CAX4/CAX6/CAX8 和减缩积分 CPS4R/CPE4R/CAX4R/CAX8R；平面应变/
 * 轴对称构造三维变形梯度后调用既有超弹性应力与材料切线，平面应力以标量
 * 二分求 Szz=0 的厚度伸长 λz 并缩聚面内切线；单点减缩单元的沙漏项与
 * 线弹性、J2 塑性和 StVK 几何非线性路径使用相同的参考构型 K_hg，
 * 超弹性沙漏剪切模量取各模型初始剪切模量；二维塑性/蠕变、温度载荷和
 * 二维接触/绑定在大变形模式明确拒绝。小应变模式支持全部二维材料非线性，
 * 并可与阶段100二维节点-面接触在已支持范围内组合：
 * 平面应变按
 * [xx,yy,0,xy,0,0] 应变装配，轴对称使用 [rr,轴向,环向,rz,0,0] 应变和
 * 2*pi*r 体积测度，平面应力把面外应变作为未知量求解 σzz=0 并缩聚面内一致
 * 切线；二维装配仅使用与二维自由度对应的 B 行，但材料更新始终使用完整六分量
 * 应变和切线。二维实体在提供正时间增量和分析步时间时按 Norton 蠕变法则更新
 * 积分点蠕变历史，零或负时间增量退化为纯弹性。二维单点减缩单元
 * （CPS4R、CPE4R、CAX4R）在单点本构积分后按参考构型累加沙漏稳定内力和切线，
 * CAX8R、CPS8R 和 CPE8R 的 2x2 减缩积分不设沙漏项。积分点结果在三维与二维大变形模式下输出
 * Green-Lagrange 应变和 Cauchy 应力 F*S*F^T/J。
 */
int nl_solid_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local, CcxSolidPointResult *points,
                             int *point_count,
                             const CcxMaterialHistory *history,
                             CcxMaterialHistory *trial_history,
                             const double *nodal_temperature,
                             const double *nodal_total_temperature,
                             double time_increment, double step_time,
                             CcxError *error)
{
    const CcxQuadratureRule *rule;
    CcxSolidShape shape;
    CcxMaterialHistory zero_history;
    CcxMaterialPointResult material_result;
    CcxMaterialHistory mohr_recovery_history;
    CcxMaterial point_material;
    double d_matrix[36];
    double deformation[3][3];
    double displacement_gradient[3][3];
    double right_cauchy[3][3];
    double strain[6];
    double mechanical_strain[6];
    double thermal_strain[6];
    double stress[6];
    double stress_matrix[3][3];
    double b_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double db_matrix[CCX_SOLID_COMPONENTS][CCX_MAX_ELEMENT_DOFS];
    double volume_weight = 0.0;
    double radius = 0.0;
    double determinant = 0.0;
    double value;
    int dimension = cache->solid.dimension;
    int dof_count;
    int small_strain = cache->small_strain;
    int hyperelastic = cache->material->hyperelastic_defined;
    int johnson_cook = ccx_material_is_johnson_cook(cache->material);
    int plane_stress =
        (dimension == 2 && nl_solid_plane_stress_type(cache->element->type));
    int plane_stress_large =
        (dimension == 2 && !small_strain && plane_stress);
    int point;
    double delta_temperature;
    double point_temperature;
    int a;
    int b;
    int i;
    int j;
    int k;
    int status;

    if (cache->info->category != CCX_CATEGORY_SOLID ||
        (dimension != 2 && dimension != 3)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "非线性实体单元只支持二维或三维实体");
        return error->code;
    }
    if (cache->material->mohr_coulomb_defined &&
        (dimension != 3 || !small_strain)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Mohr-Coulomb 仅支持三维实体小应变材料非线性静力：%"
                      PRId64, cache->element->id);
        return error->code;
    }
    if (dimension == 2) {
        if (!small_strain) {
            if (!nl_solid_2d_nlgeom_supported(cache->element->type)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体的几何非线性只支持平面应变 "
                              "CPE3/CPE4/CPE4R/CPE6/CPE8/CPE8R、平面应力 "
                              "CPS3/CPS4/CPS4R/CPS6/CPS8/CPS8R 或轴对称 "
                              "CAX3/CAX4/CAX4R/CAX6/CAX8/CAX8R 单元：%" PRId64,
                              cache->element->id);
                return error->code;
            }
            if (cache->material->plastic_defined ||
                cache->material->creep_defined) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体的几何非线性暂不支持塑性或蠕变材料：%"
                              PRId64,
                              cache->element->id);
                return error->code;
            }
        } else {
            if (!nl_solid_2d_material_supported(cache->element->type)) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体的材料非线性只支持平面应变、平面应力和"
                              "轴对称二维实体单元：%" PRId64,
                              cache->element->id);
                return error->code;
            }
            if (hyperelastic) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "二维实体暂不支持 *HYPERELASTIC 材料");
                return error->code;
            }
        }
    }
    if (dimension == 3 && johnson_cook && !small_strain) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "Johnson-Cook 塑性不支持几何非线性：%" PRId64,
                      cache->element->id);
        return error->code;
    }
    rule = ccx_solid_quadrature(cache->element->type);
    if (rule == NULL) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0, "实体单元没有积分规则");
        return error->code;
    }
    ccx_material_history_init(&zero_history);
    dof_count = cache->node_count * cache->solid.dof_per_node;
    memset(f_local, 0, (size_t)dof_count * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    for (point = 0; point < rule->point_count; ++point) {
        status = ccx_solid_shape_evaluate(&cache->solid, &rule->points[point],
                                          &shape, error);
        if (status != CCX_OK) {
            return status;
        }
        memset(b_matrix, 0, sizeof(b_matrix));
        if (dimension == 2) {
            status = nl_solid_measure_2d(&cache->solid, &shape,
                                         rule->points[point].weight,
                                         &volume_weight, &radius, error);
            if (status != CCX_OK) {
                return status;
            }
            if (small_strain) {
                nl_solid_b_matrix_2d(&cache->solid, &shape, radius, b_matrix);
                for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                    strain[i] = 0.0;
                    for (j = 0; j < dof_count; ++j) {
                        strain[i] += b_matrix[i][j] * u_local[j];
                    }
                }
            } else {
                /*
                 * 二维大变形：平面应变取面内 2x2 变形梯度与 Fzz=1；
                 * 轴对称取当前半径与参考半径之比作为环向伸长。
                 */
                int axisymmetric =
                    ccx_element_type_is_axisymmetric(cache->solid.type);
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        deformation[i][j] = (i == j) ? 1.0 : 0.0;
                    }
                }
                for (a = 0; a < cache->node_count; ++a) {
                    for (i = 0; i < 2; ++i) {
                        for (j = 0; j < 2; ++j) {
                            deformation[i][j] +=
                                u_local[a * 2 + i] *
                                shape.derivative_global[a][j];
                        }
                    }
                }
                if (axisymmetric) {
                    double current_radius = radius;
                    for (a = 0; a < cache->node_count; ++a) {
                        current_radius +=
                            shape.shape[a] * u_local[a * 2];
                    }
                    if (!(current_radius > 0.0) ||
                        !isfinite(current_radius)) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "轴对称单元当前半径必须为正：%" PRId64,
                                      cache->element->id);
                        return error->code;
                    }
                    deformation[2][2] = current_radius / radius;
                }
                if (!plane_stress_large) {
                    determinant = nl_mat3_det(deformation);
                    if (!(determinant > 1.0e-12) ||
                        !isfinite(determinant)) {
                        ccx_error_set(error, CCX_ERR_MODEL, 0,
                                      "实体单元变形梯度行列式非正：%" PRId64,
                                      cache->element->id);
                        return error->code;
                    }
                }
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        right_cauchy[i][j] = 0.0;
                        for (k = 0; k < 3; ++k) {
                            right_cauchy[i][j] += deformation[k][i] *
                                                  deformation[k][j];
                        }
                    }
                }
                strain[0] = 0.5 * (right_cauchy[0][0] - 1.0);
                strain[1] = 0.5 * (right_cauchy[1][1] - 1.0);
                strain[2] = 0.5 * (right_cauchy[2][2] - 1.0);
                strain[3] = right_cauchy[0][1];
                strain[4] = right_cauchy[0][2];
                strain[5] = right_cauchy[1][2];
                for (a = 0; a < cache->node_count; ++a) {
                    for (i = 0; i < 2; ++i) {
                        int col = a * 2 + i;
                        double n0 = shape.derivative_global[a][0];
                        double n1 = shape.derivative_global[a][1];
                        b_matrix[0][col] = deformation[i][0] * n0;
                        b_matrix[1][col] = deformation[i][1] * n1;
                        b_matrix[3][col] = deformation[i][0] * n1 +
                                           deformation[i][1] * n0;
                    }
                    if (axisymmetric) {
                        b_matrix[2][a * 2] =
                            deformation[2][2] * shape.shape[a] / radius;
                    }
                }
            }
        } else {
            if (small_strain) {
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        deformation[i][j] = (i == j) ? 1.0 : 0.0;
                    }
                }
                for (a = 0; a < cache->node_count; ++a) {
                    for (i = 0; i < 3; ++i) {
                        for (j = 0; j < 3; ++j) {
                            deformation[i][j] +=
                                u_local[a * 3 + i] *
                                shape.derivative_global[a][j];
                        }
                    }
                }
            } else {
                /*
                 * 由位移梯度 H 直接计算 Green-Lagrange 应变
                 * E=0.5(H+H^T+H^T H)，避免 F=I+H 平方后减去单位矩阵在
                 * 小应变高模量算例中损失有效数字。
                 */
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        deformation[i][j] = (i == j) ? 1.0 : 0.0;
                    }
                }
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        displacement_gradient[i][j] = 0.0;
                    }
                }
                for (a = 0; a < cache->node_count; ++a) {
                    for (i = 0; i < 3; ++i) {
                        for (j = 0; j < 3; ++j) {
                            double term =
                                u_local[a * 3 + i] *
                                shape.derivative_global[a][j];

                            deformation[i][j] += term;
                            displacement_gradient[i][j] += term;
                        }
                    }
                }
            }
            determinant = nl_mat3_det(deformation);
            if (!(determinant > 1.0e-12) || !isfinite(determinant)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "实体单元变形梯度行列式非正：%" PRId64,
                              cache->element->id);
                return error->code;
            }
            if (small_strain) {
                strain[0] = deformation[0][0] - 1.0;
                strain[1] = deformation[1][1] - 1.0;
                strain[2] = deformation[2][2] - 1.0;
                strain[3] = deformation[0][1] + deformation[1][0];
                strain[4] = deformation[0][2] + deformation[2][0];
                strain[5] = deformation[1][2] + deformation[2][1];
                for (a = 0; a < cache->node_count; ++a) {
                    int col_x = a * 3;
                    int col_y = a * 3 + 1;
                    int col_z = a * 3 + 2;
                    double n0 = shape.derivative_global[a][0];
                    double n1 = shape.derivative_global[a][1];
                    double n2 = shape.derivative_global[a][2];
                    b_matrix[0][col_x] = n0;
                    b_matrix[1][col_y] = n1;
                    b_matrix[2][col_z] = n2;
                    b_matrix[3][col_x] = n1;
                    b_matrix[3][col_y] = n0;
                    b_matrix[4][col_x] = n2;
                    b_matrix[4][col_z] = n0;
                    b_matrix[5][col_y] = n2;
                    b_matrix[5][col_z] = n1;
                }
            } else {
                strain[0] = displacement_gradient[0][0] +
                            0.5 * (displacement_gradient[0][0] *
                                       displacement_gradient[0][0] +
                                   displacement_gradient[1][0] *
                                       displacement_gradient[1][0] +
                                   displacement_gradient[2][0] *
                                       displacement_gradient[2][0]);
                strain[1] = displacement_gradient[1][1] +
                            0.5 * (displacement_gradient[0][1] *
                                       displacement_gradient[0][1] +
                                   displacement_gradient[1][1] *
                                       displacement_gradient[1][1] +
                                   displacement_gradient[2][1] *
                                       displacement_gradient[2][1]);
                strain[2] = displacement_gradient[2][2] +
                            0.5 * (displacement_gradient[0][2] *
                                       displacement_gradient[0][2] +
                                   displacement_gradient[1][2] *
                                       displacement_gradient[1][2] +
                                   displacement_gradient[2][2] *
                                       displacement_gradient[2][2]);
                strain[3] = displacement_gradient[0][1] +
                            displacement_gradient[1][0] +
                            displacement_gradient[0][0] *
                                displacement_gradient[0][1] +
                            displacement_gradient[1][0] *
                                displacement_gradient[1][1] +
                            displacement_gradient[2][0] *
                                displacement_gradient[2][1];
                strain[4] = displacement_gradient[0][2] +
                            displacement_gradient[2][0] +
                            displacement_gradient[0][0] *
                                displacement_gradient[0][2] +
                            displacement_gradient[1][0] *
                                displacement_gradient[1][2] +
                            displacement_gradient[2][0] *
                                displacement_gradient[2][2];
                strain[5] = displacement_gradient[1][2] +
                            displacement_gradient[2][1] +
                            displacement_gradient[0][1] *
                                displacement_gradient[0][2] +
                            displacement_gradient[1][1] *
                                displacement_gradient[1][2] +
                            displacement_gradient[2][1] *
                                displacement_gradient[2][2];
                for (a = 0; a < cache->node_count; ++a) {
                    for (i = 0; i < 3; ++i) {
                        int col = a * 3 + i;
                        double n0 = shape.derivative_global[a][0];
                        double n1 = shape.derivative_global[a][1];
                        double n2 = shape.derivative_global[a][2];
                        b_matrix[0][col] = deformation[i][0] * n0;
                        b_matrix[1][col] = deformation[i][1] * n1;
                        b_matrix[2][col] = deformation[i][2] * n2;
                        b_matrix[3][col] = deformation[i][0] * n1 +
                                           deformation[i][1] * n0;
                        b_matrix[4][col] = deformation[i][0] * n2 +
                                           deformation[i][2] * n0;
                        b_matrix[5][col] = deformation[i][1] * n2 +
                                           deformation[i][2] * n1;
                    }
                }
            }
            volume_weight = rule->points[point].weight * shape.jacobian_det;
        }
        memset(thermal_strain, 0, sizeof(thermal_strain));
        delta_temperature = 0.0;
        if (nodal_temperature != NULL) {
            for (a = 0; a < cache->node_count; ++a) {
                delta_temperature +=
                    shape.shape[a] * nodal_temperature[a];
            }
        }
        point_temperature = delta_temperature;
        if (nodal_total_temperature != NULL) {
            point_temperature = 0.0;
            for (a = 0; a < cache->node_count; ++a) {
                point_temperature +=
                    shape.shape[a] * nodal_total_temperature[a];
            }
        }
        if (cache->legacy_thermal_stretch && dimension == 3 &&
            cache->element->type == CCX_ELEMENT_C3D8) {
            double average_delta = 0.0;
            double average_total = point_temperature;

            for (a = 0; a < cache->node_count; ++a) {
                if (nodal_temperature != NULL) {
                    average_delta += nodal_temperature[a];
                }
                if (nodal_total_temperature != NULL) {
                    if (a == 0) {
                        average_total = 0.0;
                    }
                    average_total += nodal_total_temperature[a];
                }
            }
            if (nodal_temperature != NULL) {
                delta_temperature =
                    average_delta / (double)cache->node_count;
            }
            if (nodal_total_temperature != NULL) {
                point_temperature =
                    average_total / (double)cache->node_count;
            } else {
                point_temperature = delta_temperature;
            }
        }
        status = ccx_material_resolve_temperature(
            cache->material, point_temperature, &point_material, error);
        if (status != CCX_OK) {
            return status;
        }
        status = nl_rotate_solid_material(cache, &shape, &point_material,
                                          error);
        if (status != CCX_OK) {
            return status;
        }
        if (nodal_temperature != NULL) {
            status = ccx_elastic_thermal_strain_temperature(
                cache->material, point_temperature,
                point_temperature - delta_temperature, thermal_strain,
                error);
            if (status != CCX_OK) {
                return status;
            }
            if (hyperelastic && delta_temperature != 0.0) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "超弹性材料暂不支持温度载荷");
                return error->code;
            }
        }
        if (cache->legacy_thermal_stretch && !small_strain &&
            dimension == 3 && !hyperelastic && nodal_temperature != NULL) {
            double thermal_matrix[3][3];
            double mechanical_deformation[3][3];
            double cauchy_green[3][3];

            memset(thermal_matrix, 0, sizeof(thermal_matrix));
            thermal_matrix[0][0] = thermal_strain[0];
            thermal_matrix[1][1] = thermal_strain[1];
            thermal_matrix[2][2] = thermal_strain[2];
            thermal_matrix[0][1] = thermal_matrix[1][0] =
                0.5 * thermal_strain[3];
            thermal_matrix[0][2] = thermal_matrix[2][0] =
                0.5 * thermal_strain[4];
            thermal_matrix[1][2] = thermal_matrix[2][1] =
                0.5 * thermal_strain[5];
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    mechanical_deformation[i][j] =
                        deformation[i][j] - thermal_matrix[i][j];
                }
            }
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    value = 0.0;
                    for (k = 0; k < 3; ++k) {
                        value += mechanical_deformation[k][i] *
                                 mechanical_deformation[k][j];
                    }
                    cauchy_green[i][j] = value;
                }
            }
            mechanical_strain[0] =
                0.5 * (cauchy_green[0][0] - 1.0);
            mechanical_strain[1] =
                0.5 * (cauchy_green[1][1] - 1.0);
            mechanical_strain[2] =
                0.5 * (cauchy_green[2][2] - 1.0);
            mechanical_strain[3] = cauchy_green[0][1];
            mechanical_strain[4] = cauchy_green[0][2];
            mechanical_strain[5] = cauchy_green[1][2];
        } else {
            for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                mechanical_strain[i] = strain[i] - thermal_strain[i];
            }
        }
        if (cache->initial_strain != NULL) {
            for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                mechanical_strain[i] -=
                    cache->initial_strain[(size_t)point * 6 + (size_t)i];
            }
        }
        if (dimension == 2 && !small_strain && !hyperelastic) {
            status = nl_solid_2d_thermal_mechanical(
                &point_material, deformation, thermal_strain,
                plane_stress, mechanical_strain, error);
            if (status != CCX_OK) {
                return status;
            }
            if (plane_stress_large) {
                strain[2] = 0.5 *
                            (deformation[2][2] * deformation[2][2] - 1.0);
                determinant = nl_mat3_det(deformation);
                if (!(determinant > 1.0e-12) ||
                    !isfinite(determinant)) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "实体单元变形梯度行列式非正：%" PRId64,
                                  cache->element->id);
                    return error->code;
                }
            }
        } else if (plane_stress_large) {
            double out_of_plane = 0.0;
            double stretch = 1.0;

            status = nl_solid_plane_stress_hyperelastic_solve(
                &point_material, deformation, &stretch, error);
            if (status == CCX_OK) {
                out_of_plane = 0.5 * (stretch * stretch - 1.0);
            }
            if (status != CCX_OK) {
                return status;
            }
            deformation[2][2] = stretch;
            strain[2] = out_of_plane;
            determinant = nl_mat3_det(deformation);
            if (!(determinant > 1.0e-12) || !isfinite(determinant)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "实体单元变形梯度行列式非正：%" PRId64,
                              cache->element->id);
                return error->code;
            }
        }
        if (hyperelastic) {
            status = ccx_neo_hooke_stress_tangent(
                &point_material, deformation, stress, d_matrix, error);
            if (status == CCX_OK && plane_stress_large) {
                status = nl_solid_plane_stress_tangent(d_matrix, error);
            }
            if (status == CCX_OK && trial_history != NULL) {
                trial_history[point] = (history != NULL) ? history[point]
                                                         : zero_history;
            }
        } else {
            const CcxMaterialHistory *old =
                (history != NULL) ? &history[point] : &zero_history;
            if (cache->material->mohr_coulomb_defined &&
                time_increment == 0.0 && history != NULL) {
                /*
                 * 结果恢复：Mohr-Coulomb 旧算法在增量内以增量开始的
                 * 等效塑性应变回映且不更新塑性应变张量；输出收敛应力
                 * 需使用上次增量开始时的等效塑性应变，避免对已提交
                 * 历史再次回映造成应力偏移。
                 */
                mohr_recovery_history = history[point];
                mohr_recovery_history.equivalent_plastic_strain =
                    history[point].mohr_previous_equivalent_plastic_strain;
                old = &mohr_recovery_history;
            }
            if (johnson_cook && time_increment == 0.0 &&
                !(plane_stress && small_strain)) {
                status = ccx_material_johnson_cook_recover(
                    &point_material, mechanical_strain, old,
                    &material_result, error);
            } else if (plane_stress && small_strain) {
                double in_plane[3];
                double out_of_plane = 0.0;

                in_plane[0] = mechanical_strain[0];
                in_plane[1] = mechanical_strain[1];
                in_plane[2] = mechanical_strain[3];
                status = ccx_material_plane_stress_update(
                    &point_material, in_plane, old, time_increment, step_time,
                    &out_of_plane, &material_result, error);
                if (status == CCX_OK) {
                    strain[2] = out_of_plane + thermal_strain[2];
                }
            } else {
                status = ccx_material_solid_update_step(
                    &point_material, mechanical_strain, old, time_increment,
                    step_time, &material_result, error);
            }
            if (status == CCX_OK) {
                memcpy(stress, material_result.stress, sizeof(stress));
                memcpy(d_matrix, material_result.tangent, sizeof(d_matrix));
                if (plane_stress_large) {
                    status = nl_solid_plane_stress_tangent(d_matrix, error);
                }
                if (trial_history != NULL) {
                    trial_history[point] = material_result.history;
                }
            }
        }
        if (status != CCX_OK) {
            return status;
        }
        stress_matrix[0][0] = stress[0];
        stress_matrix[1][1] = stress[1];
        stress_matrix[2][2] = stress[2];
        stress_matrix[0][1] = stress[3];
        stress_matrix[1][0] = stress[3];
        stress_matrix[0][2] = stress[4];
        stress_matrix[2][0] = stress[4];
        stress_matrix[1][2] = stress[5];
        stress_matrix[2][1] = stress[5];
        for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
            for (j = 0; j < dof_count; ++j) {
                value = 0.0;
                for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                    value += d_matrix[i * CCX_SOLID_COMPONENTS + k] *
                             b_matrix[k][j];
                }
                db_matrix[i][j] = value;
            }
        }
        for (j = 0; j < dof_count; ++j) {
            value = 0.0;
            for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                value += b_matrix[k][j] * stress[k];
            }
            f_local[j] += value * volume_weight;
        }
        if (k_local != NULL) {
            for (i = 0; i < dof_count; ++i) {
                for (j = 0; j < dof_count; ++j) {
                    value = 0.0;
                    for (k = 0; k < CCX_SOLID_COMPONENTS; ++k) {
                        value += b_matrix[k][i] * db_matrix[k][j];
                    }
                    k_local[(size_t)i * (size_t)dof_count + (size_t)j] +=
                        value * volume_weight;
                }
            }
            if (!small_strain) {
                if (dimension == 3) {
                    for (a = 0; a < cache->node_count; ++a) {
                        for (b = 0; b < cache->node_count; ++b) {
                            value = 0.0;
                            for (i = 0; i < 3; ++i) {
                                for (j = 0; j < 3; ++j) {
                                    value += shape.derivative_global[a][i] *
                                             stress_matrix[i][j] *
                                             shape.derivative_global[b][j];
                                }
                            }
                            for (i = 0; i < 3; ++i) {
                                k_local[(size_t)(a * 3 + i) *
                                            (size_t)dof_count +
                                        (size_t)(b * 3 + i)] +=
                                    value * volume_weight;
                            }
                        }
                    }
                } else {
                    /*
                     * 二维几何刚度：面内部分按 S 的面内 2x2 子块；
                     * 轴对称环向 Green-Lagrange 应变的二阶项给出径向-径向
                     * Sθθ*N_a*N_b/R² 贡献。
                     */
                    int axisymmetric =
                        ccx_element_type_is_axisymmetric(cache->solid.type);
                    for (a = 0; a < cache->node_count; ++a) {
                        for (b = 0; b < cache->node_count; ++b) {
                            value = 0.0;
                            for (i = 0; i < 2; ++i) {
                                for (j = 0; j < 2; ++j) {
                                    value += shape.derivative_global[a][i] *
                                             stress_matrix[i][j] *
                                             shape.derivative_global[b][j];
                                }
                            }
                            for (i = 0; i < 2; ++i) {
                                k_local[(size_t)(a * 2 + i) *
                                            (size_t)dof_count +
                                        (size_t)(b * 2 + i)] +=
                                    value * volume_weight;
                            }
                            if (axisymmetric) {
                                double hoop;
                                hoop = stress_matrix[2][2] *
                                       shape.shape[a] * shape.shape[b] /
                                       (radius * radius);
                                k_local[(size_t)(a * 2) *
                                            (size_t)dof_count +
                                        (size_t)(b * 2)] +=
                                    hoop * volume_weight;
                            }
                        }
                    }
                }
            }
        }
        if (points != NULL) {
            double cauchy[3][3];
            points[point].natural[0] = rule->points[point].natural[0];
            points[point].natural[1] = rule->points[point].natural[1];
            points[point].natural[2] = rule->points[point].natural[2];
            points[point].weight = rule->points[point].weight;
            for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                points[point].strain[i] = strain[i];
                points[point].mechanical_strain[i] = mechanical_strain[i];
            }
            if (small_strain) {
                for (i = 0; i < CCX_SOLID_COMPONENTS; ++i) {
                    points[point].stress[i] = stress[i];
                }
            } else {
                for (i = 0; i < 3; ++i) {
                    for (j = 0; j < 3; ++j) {
                        cauchy[i][j] = 0.0;
                        for (a = 0; a < 3; ++a) {
                            for (b = 0; b < 3; ++b) {
                                cauchy[i][j] += deformation[i][a] *
                                                 stress_matrix[a][b] *
                                                 deformation[j][b];
                            }
                        }
                        cauchy[i][j] /= determinant;
                    }
                }
                points[point].stress[0] = cauchy[0][0];
                points[point].stress[1] = cauchy[1][1];
                points[point].stress[2] = cauchy[2][2];
                points[point].stress[3] = cauchy[0][1];
                points[point].stress[4] = cauchy[0][2];
                points[point].stress[5] = cauchy[1][2];
            }
        }
    }
    /*
     * 单点减缩积分实体（三维 C3D8R 和二维 CPS4R/CPE4R/CAX4R）在单点本构
     * 积分后按参考构型沙漏刚度累加内力 K_hg*u 与常切线 K_hg；沙漏刚度对
     * 刚体运动、常应变场零作用，材料切线/历史仍由单点本构给出，几何非线性
     * 路径的沙漏项与线性静力 ccx_solid_stiffness 使用的 K_hg 完全相同。
     * CAX8R、CPS8R 和 CPE8R 为 2x2 减缩积分，与 C3D20R 约定一致不设沙漏项。
     */
    if (cache->element->type == CCX_ELEMENT_C3D8R ||
        (dimension == 2 &&
         nl_solid_reduced_2d_hourglass_type(cache->element->type))) {
        double *hourglass;
        double hourglass_temperature = 0.0;
        CcxMaterial hourglass_material;
        CcxSolidGeometry hourglass_geometry = cache->solid;
        size_t entry;
        size_t entry_count = (size_t)dof_count * (size_t)dof_count;

        hourglass = (double *)calloc(entry_count, sizeof(*hourglass));
        if (hourglass == NULL) {
            ccx_error_set(error, CCX_ERR_MEMORY, 0,
                          "分配沙漏稳定刚度失败");
            return error->code;
        }
        if (nodal_total_temperature != NULL) {
            status = ccx_solid_geometry_set_temperature(
                &hourglass_geometry, nodal_total_temperature,
                cache->node_count, error);
            if (status != CCX_OK) {
                free(hourglass);
                return status;
            }
        }
        if (hourglass_geometry.temperature_defined) {
            for (a = 0; a < cache->node_count; ++a) {
                hourglass_temperature +=
                    hourglass_geometry.node_temperature[a];
            }
            hourglass_temperature /= (double)cache->node_count;
        }
        status = ccx_material_resolve_temperature(
            cache->material, hourglass_temperature, &hourglass_material,
            error);
        if (status == CCX_OK) {
            status = ccx_solid_hourglass_stiffness(
                &hourglass_geometry, &hourglass_material, hourglass, error);
        }
        if (status == CCX_OK) {
            for (i = 0; i < dof_count; ++i) {
                value = 0.0;
                for (j = 0; j < dof_count; ++j) {
                    value += hourglass[(size_t)i * (size_t)dof_count +
                                       (size_t)j] *
                             u_local[j];
                }
                f_local[i] += value;
            }
            if (k_local != NULL) {
                for (entry = 0; entry < entry_count; ++entry) {
                    k_local[entry] += hourglass[entry];
                }
            }
        }
        free(hourglass);
        if (status != CCX_OK) {
            return status;
        }
    }
    if (point_count != NULL) {
        *point_count = rule->point_count;
    }
    return CCX_OK;
}

/*
 * 用总拉格朗日格式计算两节点桁架的当前位置内力和切线刚度。
 * cache：单元缓存；u_local：长度 6 的局部自由度位移；f_local：输出局部内力；
 * k_local：输出 6x6 局部切线矩阵，传 NULL 时跳过；
 * nodal_temperature_change：两节点当前温差数组，传 NULL 表示无温差；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，长度无效或材料热应变求值失败返回相应错误码。
 * 机械 Green-Lagrange 应变取总 Green-Lagrange 应变减去单元平均热应变
 * alpha_eff*ΔT，轴力由机械应变乘弹性模量得到，切线对位移的导数保持一致。
 */
int nl_truss_internal(const CcxNlElementCache *cache,
                             const double *u_local, double *f_local,
                             double *k_local,
                             const double *nodal_temperature_change,
                             CcxError *error)
{
    const CcxElement *element = cache->element;
    const CcxSection *section = cache->section;
    const CcxMaterial *material = cache->material;
    double length0 = cache->truss.length;
    double dx[3];
    double length;
    double stretch;
    double green_strain;
    double second_pk;
    double thermal_strain[6];
    double mechanical_strain;
    double force_vector[3];
    double tangent[3][3];
    double coefficient;
    double identity[3][3];
    int i;
    int j;
    int status;

    memset(f_local, 0, 6 * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0, 36 * sizeof(*k_local));
    }
    if (!(length0 > 0.0) || !(material->young > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架参考长度或弹性模量无效");
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        dx[i] = cache->reference_coordinates[1][i] -
                cache->reference_coordinates[0][i] +
                u_local[3 + i] - u_local[i];
    }
    length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
    if (!(length > 1.0e-14) || !isfinite(length)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0, "桁架当前长度非正：%" PRId64,
                      element->id);
        return error->code;
    }
    stretch = length / length0;
    green_strain = 0.5 * (stretch * stretch - 1.0);
    mechanical_strain = green_strain;
    if (nodal_temperature_change != NULL) {
        double delta_temperature =
            0.5 * (nodal_temperature_change[0] +
                   nodal_temperature_change[1]);
        status = ccx_elastic_thermal_strain(
            material, delta_temperature, thermal_strain, error);
        if (status != CCX_OK) {
            return status;
        }
        mechanical_strain -= thermal_strain[0];
    }
    second_pk = material->young * mechanical_strain;
    coefficient = second_pk * section->area / length0;
    for (i = 0; i < 3; ++i) {
        force_vector[i] = coefficient * dx[i];
        f_local[i] = -force_vector[i];
        f_local[3 + i] = force_vector[i];
    }
    if (k_local != NULL) {
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                identity[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                tangent[i][j] =
                    (section->area / length0) *
                    (second_pk * identity[i][j] +
                     material->young * dx[i] * dx[j] /
                         (length0 * length0));
            }
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                k_local[i * 6 + j] = tangent[i][j];
                k_local[i * 6 + (3 + j)] = -tangent[i][j];
                k_local[(3 + i) * 6 + j] = -tangent[i][j];
                k_local[(3 + i) * 6 + (3 + j)] = tangent[i][j];
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算弹簧或阻尼器单元的当前位置内力和切线刚度。
 * cache：单元缓存；u_local：长度 6*node_count 的局部位移；f_local：输出局部内力；
 * k_local：输出局部切线，传 NULL 时跳过；temperature：弹簧局部总温度；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，长度无效或材料/截面缺失返回相应错误码。
 * 非线性弹簧按模型力-位移曲线计算内力和切线；线性 SPRINGA 按当前长度
 * 计算轴向力，线性 SPRING1/SPRING2 保持固定方向线性刚度。
 */
int nl_connection_internal(const CcxNlElementCache *cache,
                           const double *u_local, double *f_local,
                           double *k_local, double temperature,
                           CcxError *error)
{
    const CcxElement *element = cache->element;
    const CcxElementTypeInfo *info = cache->info;
    int dof_count = cache->local_dof_count;
    int i;
    int j;
    double stiffness[CCX_MAX_ELEMENT_DOFS * CCX_MAX_ELEMENT_DOFS];
    double dx[3];
    double length0;
    double length;
    double direction[3];
    double force[3];
    double k3[3][3];
    double axial_force;
    double k;
    int status;

    memset(f_local, 0, (size_t)dof_count * sizeof(*f_local));
    if (k_local != NULL) {
        memset(k_local, 0,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    if (info->category == CCX_CATEGORY_DASHPOT) {
        return CCX_OK;
    }
    if (element->spring_nonlinear) {
        if (cache->model == NULL) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "非线性弹簧单元缓存缺少模型指针：%" PRId64,
                          element->id);
            return error->code;
        }
        return ccx_connection_nonlinear_internal(
            cache->model, element,
            (const double (*)[3])cache->reference_coordinates, u_local,
            temperature, f_local, k_local, error);
    }
    if (element->type == CCX_ELEMENT_SPRINGA) {
        k = element->spring_stiffness;
        if (!(k >= 0.0) || !isfinite(k)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0, "SPRINGA 刚度无效");
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            dx[i] = cache->reference_coordinates[1][i] -
                    cache->reference_coordinates[0][i] +
                    u_local[6 + i] - u_local[i];
        }
        length0 = sqrt(
            (cache->reference_coordinates[1][0] -
             cache->reference_coordinates[0][0]) *
                (cache->reference_coordinates[1][0] -
                 cache->reference_coordinates[0][0]) +
            (cache->reference_coordinates[1][1] -
             cache->reference_coordinates[0][1]) *
                (cache->reference_coordinates[1][1] -
                 cache->reference_coordinates[0][1]) +
            (cache->reference_coordinates[1][2] -
             cache->reference_coordinates[0][2]) *
                (cache->reference_coordinates[1][2] -
                 cache->reference_coordinates[0][2]));
        length = sqrt(dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]);
        if (!(length0 > 0.0) || !(length > 1.0e-14) || !isfinite(length)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "SPRINGA 当前或参考长度非正：%" PRId64,
                          element->id);
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            direction[i] = dx[i] / length;
        }
        axial_force = k * (length - length0);
        for (i = 0; i < 3; ++i) {
            force[i] = axial_force * direction[i];
            f_local[i] = -force[i];
            f_local[6 + i] = force[i];
        }
        if (k_local != NULL) {
            double transverse = k * (length - length0) / length;

            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    k3[i][j] =
                        (k - transverse) * direction[i] * direction[j] +
                        ((i == j) ? transverse : 0.0);
                }
            }
            for (i = 0; i < 3; ++i) {
                for (j = 0; j < 3; ++j) {
                    k_local[i * dof_count + j] = k3[i][j];
                    k_local[i * dof_count + (6 + j)] = -k3[i][j];
                    k_local[(6 + i) * dof_count + j] = -k3[i][j];
                    k_local[(6 + i) * dof_count + (6 + j)] = k3[i][j];
                }
            }
        }
        return CCX_OK;
    }
    status = ccx_connection_stiffness(
        element, (const double (*)[3])cache->reference_coordinates, stiffness,
        error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < dof_count; ++i) {
        double value = 0.0;
        for (j = 0; j < dof_count; ++j) {
            value += stiffness[(size_t)i * (size_t)dof_count + (size_t)j] *
                     u_local[j];
        }
        f_local[i] = value;
    }
    if (k_local != NULL) {
        memcpy(k_local, stiffness,
               (size_t)dof_count * (size_t)dof_count * sizeof(*k_local));
    }
    return CCX_OK;
}
