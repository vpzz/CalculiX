/*
 * 材料本构：Mohr-Coulomb 弹塑性材料源文件。
 */

#include "material_nl.h"
#include "material.h"

#include <math.h>
#include <string.h>

/*
 * 按粘聚力硬化曲线计算当前等效塑性应变处的粘聚力和斜率。
 * material：含 *MOHR COULOMB HARDENING 曲线的材料；
 * ep：等效塑性应变；cohesion：输出粘聚力；slope：输出斜率；
 * error：错误对象。返回值：成功返回 CCX_OK，曲线缺失返回相应错误码。
 * 插值语义与旧程序 ident 一致：低于首点取首点粘聚力且斜率为零，
 * 高于末点取末点粘聚力且斜率为零，区间内按相邻点线性插值，
 * 首点处使用第一段斜率。
 */
static int mohr_hardening_eval(const CcxMaterial *material, double ep,
                               double *cohesion, double *slope,
                               CcxError *error)
{
    ccx_int count;
    ccx_int lower;
    ccx_int upper;
    ccx_int middle;
    const CcxPlasticPoint *last;
    const CcxPlasticPoint *left;
    const CcxPlasticPoint *right;

    if (material == NULL || cohesion == NULL || slope == NULL ||
        !material->mohr_hardening_defined ||
        material->mohr_point_count <= 0 || material->mohr_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 材料缺少硬化曲线");
        return error->code;
    }
    count = material->mohr_point_count;
    lower = 0;
    upper = count + 1;
    while (upper - lower > 1) {
        middle = (lower + upper) / 2;
        if (ep >= material->mohr_points[middle - 1].plastic_strain) {
            lower = middle;
        } else {
            upper = middle;
        }
    }
    if (lower == 0) {
        *cohesion = material->mohr_points[0].yield_stress;
        *slope = 0.0;
        return CCX_OK;
    }
    if (lower == count) {
        last = &material->mohr_points[count - 1];
        *cohesion = last->yield_stress;
        *slope = 0.0;
        return CCX_OK;
    }
    left = &material->mohr_points[lower - 1];
    right = &material->mohr_points[lower];
    if (!(right->plastic_strain > left->plastic_strain)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 硬化曲线应变顺序无效");
        return error->code;
    }
    *slope = (right->yield_stress - left->yield_stress) /
             (right->plastic_strain - left->plastic_strain);
    *cohesion = left->yield_stress +
                *slope * (ep - left->plastic_strain);
    return CCX_OK;
}

/*
 * 计算三维向量叉积。
 * a、b：输入向量；c：输出向量 a×b。
 */
static void mohr_cross(const double a[3], const double b[3], double c[3])
{
    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
}

/*
 * 计算三维向量点积。
 * a、b：输入向量。返回值：a·b。
 */
static double mohr_dot(const double a[3], const double b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/*
 * 对 3x3 对称应力矩阵执行 Jacobi 特征分解并按特征值降序返回。
 * stress：Voigt 应力 [xx,yy,zz,xy,xz,yz]；eigenvalues：输出降序特征值；
 * vectors：输出特征向量矩阵，vectors[row][col] 为第 col 个特征向量在
 * 整体坐标 row 方向的分量。无错误返回。
 * 采用循环 Jacobi 旋转，直到最大非对角元小于矩阵尺度的 1e-15 或达到
 * 60 轮扫描；零矩阵返回单位特征向量。
 */
static void mohr_principal_stress(const double stress[6],
                                  double eigenvalues[3],
                                  double vectors[3][3])
{
    double a[3][3];
    double v[3][3] = {{1.0, 0.0, 0.0},
                      {0.0, 1.0, 0.0},
                      {0.0, 0.0, 1.0}};
    double scale = 0.0;
    double diagonal[3];
    int order[3] = {0, 1, 2};
    int sweep;
    int p;
    int q;
    int k;
    int i;
    int j;

    a[0][0] = stress[0];
    a[1][1] = stress[1];
    a[2][2] = stress[2];
    a[0][1] = a[1][0] = stress[3];
    a[0][2] = a[2][0] = stress[4];
    a[1][2] = a[2][1] = stress[5];
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double magnitude = fabs(a[i][j]);
            if (magnitude > scale) {
                scale = magnitude;
            }
        }
    }
    if (scale == 0.0) {
        eigenvalues[0] = eigenvalues[1] = eigenvalues[2] = 0.0;
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                vectors[i][j] = (i == j) ? 1.0 : 0.0;
            }
        }
        return;
    }
    for (sweep = 0; sweep < 60; ++sweep) {
        double max_off = 0.0;

        for (p = 0; p < 3; ++p) {
            for (q = p + 1; q < 3; ++q) {
                if (fabs(a[p][q]) > max_off) {
                    max_off = fabs(a[p][q]);
                }
            }
        }
        if (max_off <= 1.0e-15 * scale) {
            break;
        }
        for (p = 0; p < 3; ++p) {
            for (q = p + 1; q < 3; ++q) {
                double apq = a[p][q];
                double theta;
                double c;
                double s;
                double app;
                double aqq;

                if (fabs(apq) <= 1.0e-300) {
                    continue;
                }
                theta = 0.5 * atan2(2.0 * apq, a[q][q] - a[p][p]);
                c = cos(theta);
                s = sin(theta);
                app = a[p][p];
                aqq = a[q][q];
                for (k = 0; k < 3; ++k) {
                    double akp;
                    double akq;

                    if (k == p || k == q) {
                        continue;
                    }
                    akp = a[k][p];
                    akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[p][k] = a[k][p];
                    a[k][q] = s * akp + c * akq;
                    a[q][k] = a[k][q];
                }
                a[p][p] = c * c * app - 2.0 * s * c * apq + s * s * aqq;
                a[q][q] = s * s * app + 2.0 * s * c * apq + c * c * aqq;
                a[p][q] = 0.0;
                a[q][p] = 0.0;
                for (i = 0; i < 3; ++i) {
                    double vip = v[i][p];
                    double viq = v[i][q];

                    v[i][p] = c * vip - s * viq;
                    v[i][q] = s * vip + c * viq;
                }
            }
        }
    }
    diagonal[0] = a[0][0];
    diagonal[1] = a[1][1];
    diagonal[2] = a[2][2];
    if (diagonal[order[1]] > diagonal[order[0]]) {
        int temporary = order[0];
        order[0] = order[1];
        order[1] = temporary;
    }
    if (diagonal[order[2]] > diagonal[order[1]]) {
        int temporary = order[1];
        order[1] = order[2];
        order[2] = temporary;
    }
    if (diagonal[order[1]] > diagonal[order[0]]) {
        int temporary = order[0];
        order[0] = order[1];
        order[1] = temporary;
    }
    for (j = 0; j < 3; ++j) {
        eigenvalues[j] = diagonal[order[j]];
        for (i = 0; i < 3; ++i) {
            vectors[i][j] = v[i][order[j]];
        }
    }
}

/*
 * 形成 Mohr-Coulomb 塑性返回映射在整体坐标系的 6x6 一致切线。
 * sc、sb：主应力空间中回映后和试探主应力；s1、s2、s6：三个塑性势方向
 * 对应的弹性应力向量；z：按主应力降序排列的特征向量矩阵；k、um2、lambda、
 * um、dk、dm：材料与算法参数；slope：当前硬化曲线斜率；region：扇区编号
 * 1 到 4；tangent：输出整体 6x6 切线（工程剪应变约定）；error：错误对象。
 * 返回值：成功返回 CCX_OK，主应力空间线性方程奇异或切线非有限返回错误码。
 * 算法按旧程序 mohrcoulomb.f：先在各扇区形成主应力空间切线
 * dsde(i,j)=lambda-b s_i da_j（加 2G 对角与主剪模量项），再用旧程序 Voigt
 * 变换矩阵 T 计算 C=T^T dsde T 并对称化。
 */
static int mohr_build_tangent(const double sc[3], const double sb[3],
                              const double s1[3], const double s2[3],
                              const double s6[3], double z[3][3],
                              double k, double um2, double lambda,
                              double um, double dk, double dm,
                              double slope, int region,
                              double tangent[36], CcxError *error)
{
    double dsde[6][6];
    double t[6][6];
    double dum[6][6];
    double a1[3] = {0.0, 0.0, 0.0};
    double a2[3] = {0.0, 0.0, 0.0};
    double a6[3] = {0.0, 0.0, 0.0};
    double da1[3];
    double da2[3];
    double da6[3];
    const double *active_s[3];
    const double *active_a[3];
    const double *active_da[3];
    double matrix[3][3];
    double inverse[3][3];
    double tracea;
    double det;
    double ratio;
    double diff;
    int nsurf;
    int p;
    int q;
    int i;
    int j;

    memset(dsde, 0, sizeof(dsde));
    memset(t, 0, sizeof(t));
    memset(dum, 0, sizeof(dum));
    memset(matrix, 0, sizeof(matrix));
    memset(inverse, 0, sizeof(inverse));
    a1[0] = k;
    a1[1] = 0.0;
    a1[2] = -1.0;
    a2[0] = 0.0;
    a2[1] = k;
    a2[2] = -1.0;
    a6[0] = k;
    a6[1] = -1.0;
    a6[2] = 0.0;
    tracea = k - 1.0;
    for (i = 0; i < 3; ++i) {
        da1[i] = um2 * a1[i] + lambda * tracea;
        da2[i] = um2 * a2[i] + lambda * tracea;
        da6[i] = um2 * a6[i] + lambda * tracea;
    }
    if (region == 1) {
        nsurf = 1;
        active_s[0] = s1;
        active_a[0] = a1;
        active_da[0] = da1;
    } else if (region == 2) {
        nsurf = 2;
        active_s[0] = s1;
        active_s[1] = s2;
        active_a[0] = a1;
        active_a[1] = a2;
        active_da[0] = da1;
        active_da[1] = da2;
    } else if (region == 3) {
        nsurf = 2;
        active_s[0] = s1;
        active_s[1] = s6;
        active_a[0] = a1;
        active_a[1] = a6;
        active_da[0] = da1;
        active_da[1] = da6;
    } else {
        nsurf = 3;
        active_s[0] = s1;
        active_s[1] = s2;
        active_s[2] = s6;
        active_a[0] = a1;
        active_a[1] = a2;
        active_a[2] = a6;
        active_da[0] = da1;
        active_da[1] = da2;
        active_da[2] = da6;
    }
    for (p = 0; p < nsurf; ++p) {
        for (q = 0; q < nsurf; ++q) {
            matrix[p][q] = active_a[p][0] * active_s[q][0] +
                           active_a[p][1] * active_s[q][1] +
                           active_a[p][2] * active_s[q][2] +
                           dk * dm * slope;
        }
    }
    if (!isfinite(matrix[0][0]) || matrix[0][0] == 0.0) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 切线方程奇异");
        return error->code;
    }
    if (nsurf == 1) {
        inverse[0][0] = 1.0 / matrix[0][0];
    } else if (nsurf == 2) {
        det = matrix[0][0] * matrix[1][1] -
              matrix[1][0] * matrix[0][1];
        if (!isfinite(det) || det == 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 切线方程奇异");
            return error->code;
        }
        inverse[0][0] = matrix[1][1] / det;
        inverse[0][1] = -matrix[0][1] / det;
        inverse[1][0] = -matrix[1][0] / det;
        inverse[1][1] = matrix[0][0] / det;
    } else {
        double cofactor[3][3];

        cofactor[0][0] = matrix[1][1] * matrix[2][2] -
                         matrix[1][2] * matrix[2][1];
        cofactor[0][1] = -(matrix[1][0] * matrix[2][2] -
                           matrix[1][2] * matrix[2][0]);
        cofactor[0][2] = matrix[1][0] * matrix[2][1] -
                         matrix[1][1] * matrix[2][0];
        cofactor[1][0] = -(matrix[0][1] * matrix[2][2] -
                           matrix[0][2] * matrix[2][1]);
        cofactor[1][1] = matrix[0][0] * matrix[2][2] -
                         matrix[0][2] * matrix[2][0];
        cofactor[1][2] = -(matrix[0][0] * matrix[2][1] -
                           matrix[0][1] * matrix[2][0]);
        cofactor[2][0] = matrix[0][1] * matrix[1][2] -
                         matrix[0][2] * matrix[1][1];
        cofactor[2][1] = -(matrix[0][0] * matrix[1][2] -
                           matrix[0][2] * matrix[1][0]);
        cofactor[2][2] = matrix[0][0] * matrix[1][1] -
                         matrix[0][1] * matrix[1][0];
        det = matrix[0][0] * cofactor[0][0] +
              matrix[0][1] * cofactor[0][1] +
              matrix[0][2] * cofactor[0][2];
        if (!isfinite(det) || det == 0.0) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 切线方程奇异");
            return error->code;
        }
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                inverse[i][j] = cofactor[j][i] / det;
            }
        }
    }
    for (i = 0; i < 3; ++i) {
        for (j = 0; j < 3; ++j) {
            double value = lambda;

            for (p = 0; p < nsurf; ++p) {
                for (q = 0; q < nsurf; ++q) {
                    value -= inverse[p][q] * active_s[p][i] *
                             active_da[q][j];
                }
            }
            dsde[i][j] = value;
        }
        dsde[i][i] += um2;
    }
    diff = sb[0] - sb[1];
    ratio = (fabs(diff) > 1.0e-300) ? (sc[0] - sc[1]) / diff : 1.0;
    dsde[3][3] = ratio * um;
    diff = sb[0] - sb[2];
    ratio = (fabs(diff) > 1.0e-300) ? (sc[0] - sc[2]) / diff : 1.0;
    dsde[4][4] = ratio * um;
    diff = sb[1] - sb[2];
    ratio = (fabs(diff) > 1.0e-300) ? (sc[1] - sc[2]) / diff : 1.0;
    dsde[5][5] = ratio * um;
    for (p = 0; p < 3; ++p) {
        t[p][0] = z[0][p] * z[0][p];
        t[p][1] = z[1][p] * z[1][p];
        t[p][2] = z[2][p] * z[2][p];
        t[p][3] = z[0][p] * z[1][p];
        t[p][4] = z[2][p] * z[0][p];
        t[p][5] = z[1][p] * z[2][p];
    }
    t[3][0] = 2.0 * z[0][0] * z[0][1];
    t[3][1] = 2.0 * z[1][0] * z[1][1];
    t[3][2] = 2.0 * z[2][0] * z[2][1];
    t[3][3] = z[0][0] * z[1][1] + z[0][1] * z[1][0];
    t[3][4] = z[2][0] * z[0][1] + z[2][1] * z[0][0];
    t[3][5] = z[1][0] * z[2][1] + z[1][1] * z[2][0];
    t[4][0] = 2.0 * z[0][2] * z[0][0];
    t[4][1] = 2.0 * z[1][2] * z[1][0];
    t[4][2] = 2.0 * z[2][2] * z[2][0];
    t[4][3] = z[0][2] * z[1][0] + z[0][0] * z[1][2];
    t[4][4] = z[2][2] * z[0][0] + z[2][0] * z[0][2];
    t[4][5] = z[1][2] * z[2][0] + z[1][0] * z[2][2];
    t[5][0] = 2.0 * z[0][1] * z[0][2];
    t[5][1] = 2.0 * z[1][1] * z[1][2];
    t[5][2] = 2.0 * z[2][1] * z[2][2];
    t[5][3] = z[0][1] * z[1][2] + z[0][2] * z[1][1];
    t[5][4] = z[2][1] * z[0][2] + z[2][2] * z[0][1];
    t[5][5] = z[1][1] * z[2][2] + z[1][2] * z[2][1];
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            double value = 0.0;

            for (p = 0; p < 6; ++p) {
                value += dsde[i][p] * t[p][j];
            }
            dum[i][j] = value;
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            double value = 0.0;

            for (p = 0; p < 6; ++p) {
                value += t[p][i] * dum[p][j];
            }
            dsde[i][j] = value;
        }
    }
    for (i = 0; i < 6; ++i) {
        for (j = 0; j < 6; ++j) {
            double value = 0.5 * (dsde[i][j] + dsde[j][i]);

            if (!isfinite(value)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 切线包含非有限数");
                return error->code;
            }
            tangent[i * 6 + j] = value;
        }
    }
    return CCX_OK;
}

/*
 * 执行 Mohr-Coulomb 弹性试探与主应力空间分扇区返回映射。
 * material：Mohr-Coulomb 材料；strain：总应变工程六分量；
 * old_history：增量开始的材料历史；stress：输出整体应力六分量；
 * new_history：输出更新后的试验历史；plastic：输出是否发生塑性流动；
 * error：错误对象。返回值：成功返回 CCX_OK，参数无效或返回映射未收敛
 * 返回相应错误码。
 * 算法与旧程序 mohrcoulomb.f 一致：仅内部剪切应变和塑性应变转换为
 * 张量剪应变（旧程序 emec 约定），输出应力与塑性应变仍按工程剪应变
 * 约定保存；历史等效塑性应变累积而塑性应变张量保持初值，返回映射
 * 完成后应力在主应力空间回映并通过特征向量旋回整体坐标。
 */
static int mohr_evaluate(const CcxMaterial *material, const double strain[6],
                         const CcxMaterialHistory *old_history,
                         double stress[6], double tangent[36],
                         CcxMaterialHistory *new_history, int *plastic,
                         CcxError *error)
{
    double tensor_strain[6];
    double epl[6];
    double elastic_strain[6];
    double trial_stress[6];
    double sb[3];
    double z[3][3];
    double k;
    double m;
    double young;
    double poisson;
    double um2;
    double lambda;
    double sqrt_k;
    double sa;
    double dk;
    double dm;
    double fiso0;
    double dfiso0;
    double ftrial;
    double b1[3];
    double b2[3];
    double b6[3];
    double s1[3];
    double s2[3];
    double s6[3];
    double r1[3];
    double r6[3];
    double cross_value[3];
    double shifted[3];
    double trace_b;
    double ps1r1;
    double ps1r6;
    double ps1s2;
    double ps6s1;
    double sc[3] = {0.0, 0.0, 0.0};
    double epini;
    double ep_last;
    double cohesion;
    double slope;
    int i;
    int j;
    int region;
    int status;

    if (material == NULL || old_history == NULL || stress == NULL ||
        tangent == NULL ||
        new_history == NULL || plastic == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 材料更新参数为空");
        return error->code;
    }
    if (!material->mohr_coulomb_defined ||
        !material->mohr_hardening_defined ||
        material->mohr_point_count <= 0 ||
        material->mohr_points == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 材料定义不完整：%s", material->name);
        return error->code;
    }
    young = material->young;
    poisson = material->poisson;
    if (!isfinite(young) || !(young > 0.0) ||
        !isfinite(poisson) || !(poisson > -1.0 && poisson < 0.5)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 弹性参数无效：%s", material->name);
        return error->code;
    }
    k = material->mohr_coulomb_k;
    m = material->mohr_coulomb_m;
    if (!isfinite(k) || !(k > 1.0) || !isfinite(m) || !(m > 0.0)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 参数 k、m 无效：%s", material->name);
        return error->code;
    }
    for (i = 0; i < 3; ++i) {
        tensor_strain[i] = strain[i];
        tensor_strain[i + 3] = 0.5 * strain[i + 3];
        epl[i] = old_history->plastic_strain[i];
        epl[i + 3] = 0.5 * old_history->plastic_strain[i + 3];
    }
    epini = old_history->equivalent_plastic_strain;
    ep_last = epini;
    um2 = young / (1.0 + poisson);
    lambda = um2 * poisson / (1.0 - 2.0 * poisson);
    status = mohr_hardening_eval(material, epini, &fiso0, &dfiso0, error);
    if (status != CCX_OK) {
        return status;
    }
    (void)dfiso0;
    for (i = 0; i < 6; ++i) {
        elastic_strain[i] = tensor_strain[i] - epl[i];
        trial_stress[i] = um2 * elastic_strain[i];
    }
    {
        double trace_e = elastic_strain[0] + elastic_strain[1] +
                         elastic_strain[2];

        for (i = 0; i < 3; ++i) {
            trial_stress[i] += lambda * trace_e;
        }
    }
    mohr_principal_stress(trial_stress, sb, z);
    sqrt_k = sqrt(k);
    ftrial = k * sb[0] - sb[2] - 2.0 * fiso0 * sqrt_k;
    if (ftrial <= 1.0e-10) {
        for (i = 0; i < 6; ++i) {
            stress[i] = trial_stress[i];
        }
        memset(tangent, 0, 36 * sizeof(*tangent));
        for (i = 0; i < 3; ++i) {
            for (j = 0; j < 3; ++j) {
                tangent[i * 6 + j] =
                    (i == j) ? (lambda + um2) : lambda;
            }
        }
        tangent[3 * 6 + 3] = um2 / 2.0;
        tangent[4 * 6 + 4] = um2 / 2.0;
        tangent[5 * 6 + 5] = um2 / 2.0;
        *new_history = *old_history;
        new_history->mohr_previous_equivalent_plastic_strain =
            old_history->equivalent_plastic_strain;
        *plastic = 0;
        return CCX_OK;
    }
    trace_b = m - 1.0;
    b1[0] = m;
    b1[1] = 0.0;
    b1[2] = -1.0;
    b2[0] = 0.0;
    b2[1] = m;
    b2[2] = -1.0;
    b6[0] = m;
    b6[1] = -1.0;
    b6[2] = 0.0;
    for (i = 0; i < 3; ++i) {
        s1[i] = um2 * b1[i] + lambda * trace_b;
        s2[i] = um2 * b2[i] + lambda * trace_b;
        s6[i] = um2 * b6[i] + lambda * trace_b;
    }
    r1[0] = 1.0;
    r1[1] = 1.0;
    r1[2] = k;
    r6[0] = 1.0;
    r6[1] = k;
    r6[2] = k;
    sa = 2.0 * fiso0 * sqrt_k / (k - 1.0);
    for (i = 0; i < 3; ++i) {
        shifted[i] = sb[i] - sa;
    }
    mohr_cross(s1, r1, cross_value);
    ps1r1 = mohr_dot(cross_value, shifted);
    mohr_cross(s1, r6, cross_value);
    ps1r6 = mohr_dot(cross_value, shifted);
    if (ps1r1 >= 0.0 && ps1r6 <= 0.0) {
        region = 1;
    } else {
        mohr_cross(s1, s2, cross_value);
        ps1s2 = mohr_dot(cross_value, shifted);
        if (ps1r1 <= 0.0 && ps1s2 <= 0.0) {
            region = 2;
        } else {
            mohr_cross(s6, s1, cross_value);
            ps6s1 = mohr_dot(cross_value, shifted);
            if (ps1r6 >= 0.0 && ps6s1 <= 0.0) {
                region = 3;
            } else {
                region = 4;
            }
        }
    }
    dk = 2.0 * sqrt_k;
    dm = sqrt(2.0 * (m * m + 1.0) / 3.0);
    if (region == 1) {
        int iteration = 0;
        double dlambda = 0.0;

        for (;;) {
            double h;
            double dh;
            double ddlambda;
            double ep;

            ++iteration;
            ep = epini + dm * dlambda;
            ep_last = ep;
            status = mohr_hardening_eval(material, ep, &cohesion, &slope,
                                         error);
            if (status != CCX_OK) {
                return status;
            }
            h = k * (sb[0] - dlambda * s1[0]) -
                (sb[2] - dlambda * s1[2]) - dk * cohesion;
            dh = -k * s1[0] + s1[2] - dk * dm * slope;
            if (!isfinite(h) || !isfinite(dh) || dh == 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射奇异");
                return error->code;
            }
            ddlambda = -h / dh;
            if (!isfinite(ddlambda)) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射数值无效");
                return error->code;
            }
            if (fabs(ddlambda) < 1.0e-10 ||
                fabs(ddlambda) < 1.0e-4 * dlambda) {
                break;
            }
            dlambda += ddlambda;
            if (iteration > 15 || dlambda <= -1.0e-10) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射未收敛");
                return error->code;
            }
        }
        if (dlambda < 0.0) {
            dlambda = 0.0;
        }
        for (i = 0; i < 3; ++i) {
            sc[i] = sb[i] - dlambda * s1[i];
        }
    } else if (region == 2) {
        int iteration = 0;
        double dlambda[2] = {0.0, 0.0};

        for (;;) {
            double h[2];
            double dh[2][2];
            double dd[2];
            double det;
            double ep;

            ++iteration;
            ep = epini + dm * (dlambda[0] + dlambda[1]);
            ep_last = ep;
            status = mohr_hardening_eval(material, ep, &cohesion, &slope,
                                         error);
            if (status != CCX_OK) {
                return status;
            }
            h[0] = k * (sb[0] - dlambda[0] * s1[0] -
                        dlambda[1] * s2[0]) -
                   (sb[2] - dlambda[0] * s1[2] -
                    dlambda[1] * s2[2]) - dk * cohesion;
            h[1] = k * (sb[1] - dlambda[0] * s1[1] -
                        dlambda[1] * s2[1]) -
                   (sb[2] - dlambda[0] * s1[2] -
                    dlambda[1] * s2[2]) - dk * cohesion;
            dh[0][0] = -k * s1[0] + s1[2] - dk * dm * slope;
            dh[0][1] = -k * s2[0] + s2[2] - dk * dm * slope;
            dh[1][0] = -k * s1[1] + s1[2] - dk * dm * slope;
            dh[1][1] = -k * s2[1] + s2[2] - dk * dm * slope;
            det = dh[0][0] * dh[1][1] - dh[1][0] * dh[0][1];
            if (!isfinite(det) || det == 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射奇异");
                return error->code;
            }
            dd[0] = -(h[0] * dh[1][1] - h[1] * dh[0][1]) / det;
            dd[1] = -(dh[0][0] * h[1] - dh[1][0] * h[0]) / det;
            if (!isfinite(dd[0]) || !isfinite(dd[1])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射数值无效");
                return error->code;
            }
            if ((fabs(dd[0]) < 1.0e-10 ||
                 fabs(dd[0]) < 1.0e-4 * dlambda[0]) &&
                (fabs(dd[1]) < 1.0e-10 ||
                 fabs(dd[1]) < 1.0e-4 * dlambda[1])) {
                break;
            }
            dlambda[0] += dd[0];
            dlambda[1] += dd[1];
            if (iteration > 15 || dlambda[0] <= -1.0e-10 ||
                dlambda[1] <= -1.0e-10) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射未收敛");
                return error->code;
            }
        }
        for (i = 0; i < 2; ++i) {
            if (dlambda[i] < 0.0) {
                dlambda[i] = 0.0;
            }
        }
        for (i = 0; i < 3; ++i) {
            sc[i] = sb[i] - dlambda[0] * s1[i] - dlambda[1] * s2[i];
        }
    } else if (region == 3) {
        int iteration = 0;
        double dlambda[2] = {0.0, 0.0};

        for (;;) {
            double h[2];
            double dh[2][2];
            double dd[2];
            double det;
            double ep;

            ++iteration;
            ep = epini + dm * (dlambda[0] + dlambda[1]);
            ep_last = ep;
            status = mohr_hardening_eval(material, ep, &cohesion, &slope,
                                         error);
            if (status != CCX_OK) {
                return status;
            }
            h[0] = k * (sb[0] - dlambda[0] * s1[0] -
                        dlambda[1] * s6[0]) -
                   (sb[2] - dlambda[0] * s1[2] -
                    dlambda[1] * s6[2]) - dk * cohesion;
            h[1] = k * (sb[0] - dlambda[0] * s1[0] -
                        dlambda[1] * s6[0]) -
                   (sb[1] - dlambda[0] * s1[1] -
                    dlambda[1] * s6[1]) - dk * cohesion;
            dh[0][0] = -k * s1[0] + s1[2] - dk * dm * slope;
            dh[0][1] = -k * s6[0] + s6[2] - dk * dm * slope;
            dh[1][0] = -k * s1[0] + s1[1] - dk * dm * slope;
            dh[1][1] = -k * s6[0] + s6[1] - dk * dm * slope;
            det = dh[0][0] * dh[1][1] - dh[1][0] * dh[0][1];
            if (!isfinite(det) || det == 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射奇异");
                return error->code;
            }
            dd[0] = -(h[0] * dh[1][1] - h[1] * dh[0][1]) / det;
            dd[1] = -(dh[0][0] * h[1] - dh[1][0] * h[0]) / det;
            if (!isfinite(dd[0]) || !isfinite(dd[1])) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射数值无效");
                return error->code;
            }
            if ((fabs(dd[0]) < 1.0e-10 ||
                 fabs(dd[0]) < 1.0e-4 * dlambda[0]) &&
                (fabs(dd[1]) < 1.0e-10 ||
                 fabs(dd[1]) < 1.0e-4 * dlambda[1])) {
                break;
            }
            dlambda[0] += dd[0];
            dlambda[1] += dd[1];
            if (iteration > 15 || dlambda[0] <= -1.0e-10 ||
                dlambda[1] <= -1.0e-10) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射未收敛");
                return error->code;
            }
        }
        for (i = 0; i < 2; ++i) {
            if (dlambda[i] < 0.0) {
                dlambda[i] = 0.0;
            }
        }
        for (i = 0; i < 3; ++i) {
            sc[i] = sb[i] - dlambda[0] * s1[i] - dlambda[1] * s6[i];
        }
    } else {
        int iteration = 0;
        double dlambda[3] = {0.0, 0.0, 0.0};

        for (;;) {
            double h[3];
            double dh[3][3];
            double dd[3];
            double cofactor[3][3];
            double det;
            double ep;

            ++iteration;
            ep = epini + dm * (dlambda[0] + dlambda[1] + dlambda[2]);
            ep_last = ep;
            status = mohr_hardening_eval(material, ep, &cohesion, &slope,
                                         error);
            if (status != CCX_OK) {
                return status;
            }
            h[0] = k * (sb[0] - dlambda[0] * s1[0] -
                        dlambda[1] * s2[0] - dlambda[2] * s6[0]) -
                   (sb[2] - dlambda[0] * s1[2] -
                    dlambda[1] * s2[2] - dlambda[2] * s6[2]) -
                   dk * cohesion;
            h[1] = k * (sb[1] - dlambda[0] * s1[1] -
                        dlambda[1] * s2[1] - dlambda[2] * s6[1]) -
                   (sb[2] - dlambda[0] * s1[2] -
                    dlambda[1] * s2[2] - dlambda[2] * s6[2]) -
                   dk * cohesion;
            h[2] = k * (sb[0] - dlambda[0] * s1[0] -
                        dlambda[1] * s2[0] - dlambda[2] * s6[0]) -
                   (sb[1] - dlambda[0] * s1[1] -
                    dlambda[1] * s2[1] - dlambda[2] * s6[1]) -
                   dk * cohesion;
            dh[0][0] = -k * s1[0] + s1[2] - dk * dm * slope;
            dh[0][1] = -k * s2[0] + s2[2] - dk * dm * slope;
            dh[0][2] = -k * s6[0] + s6[2] - dk * dm * slope;
            dh[1][0] = -k * s1[1] + s1[2] - dk * dm * slope;
            dh[1][1] = -k * s2[1] + s2[2] - dk * dm * slope;
            dh[1][2] = -k * s6[1] + s6[2] - dk * dm * slope;
            dh[2][0] = -k * s1[0] + s1[1] - dk * dm * slope;
            dh[2][1] = -k * s2[0] + s2[1] - dk * dm * slope;
            dh[2][2] = -k * s6[0] + s6[1] - dk * dm * slope;
            cofactor[0][0] = dh[1][1] * dh[2][2] - dh[1][2] * dh[2][1];
            cofactor[0][1] = -(dh[1][0] * dh[2][2] - dh[1][2] * dh[2][0]);
            cofactor[0][2] = dh[1][0] * dh[2][1] - dh[1][1] * dh[2][0];
            cofactor[1][0] = -(dh[0][1] * dh[2][2] - dh[0][2] * dh[2][1]);
            cofactor[1][1] = dh[0][0] * dh[2][2] - dh[0][2] * dh[2][0];
            cofactor[1][2] = -(dh[0][0] * dh[2][1] - dh[0][1] * dh[2][0]);
            cofactor[2][0] = dh[0][1] * dh[1][2] - dh[0][2] * dh[1][1];
            cofactor[2][1] = -(dh[0][0] * dh[1][2] - dh[0][2] * dh[1][0]);
            cofactor[2][2] = dh[0][0] * dh[1][1] - dh[0][1] * dh[1][0];
            det = dh[0][0] * cofactor[0][0] +
                  dh[0][1] * cofactor[0][1] +
                  dh[0][2] * cofactor[0][2];
            if (!isfinite(det) || det == 0.0) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射奇异");
                return error->code;
            }
            for (i = 0; i < 3; ++i) {
                dd[i] = -(cofactor[0][i] * h[0] +
                          cofactor[1][i] * h[1] +
                          cofactor[2][i] * h[2]) / det;
                if (!isfinite(dd[i])) {
                    ccx_error_set(error, CCX_ERR_MODEL, 0,
                                  "Mohr-Coulomb 返回映射数值无效");
                    return error->code;
                }
            }
            if ((fabs(dd[0]) < 1.0e-10 ||
                 fabs(dd[0]) < 1.0e-4 * dlambda[0]) &&
                (fabs(dd[1]) < 1.0e-10 ||
                 fabs(dd[1]) < 1.0e-4 * dlambda[1]) &&
                (fabs(dd[2]) < 1.0e-10 ||
                 fabs(dd[2]) < 1.0e-4 * dlambda[2])) {
                break;
            }
            for (i = 0; i < 3; ++i) {
                dlambda[i] += dd[i];
            }
            if (iteration > 15 || dlambda[0] <= -1.0e-10 ||
                dlambda[1] <= -1.0e-10 || dlambda[2] <= -1.0e-10) {
                ccx_error_set(error, CCX_ERR_MODEL, 0,
                              "Mohr-Coulomb 返回映射未收敛");
                return error->code;
            }
        }
        for (i = 0; i < 3; ++i) {
            if (dlambda[i] < 0.0) {
                dlambda[i] = 0.0;
            }
        }
        for (i = 0; i < 3; ++i) {
            sc[i] = sb[i] - dlambda[0] * s1[i] -
                    dlambda[1] * s2[i] - dlambda[2] * s6[i];
        }
    }
    stress[0] = sc[0] * z[0][0] * z[0][0] +
                sc[1] * z[0][1] * z[0][1] +
                sc[2] * z[0][2] * z[0][2];
    stress[1] = sc[0] * z[1][0] * z[1][0] +
                sc[1] * z[1][1] * z[1][1] +
                sc[2] * z[1][2] * z[1][2];
    stress[2] = sc[0] * z[2][0] * z[2][0] +
                sc[1] * z[2][1] * z[2][1] +
                sc[2] * z[2][2] * z[2][2];
    stress[3] = sc[0] * z[0][0] * z[1][0] +
                sc[1] * z[0][1] * z[1][1] +
                sc[2] * z[0][2] * z[1][2];
    stress[4] = sc[0] * z[0][0] * z[2][0] +
                sc[1] * z[0][1] * z[2][1] +
                sc[2] * z[0][2] * z[2][2];
    stress[5] = sc[0] * z[1][0] * z[2][0] +
                sc[1] * z[1][1] * z[2][1] +
                sc[2] * z[1][2] * z[2][2];
    for (i = 0; i < 6; ++i) {
        if (!isfinite(stress[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 返回应力包含非有限数");
            return error->code;
        }
    }
    if (!isfinite(ep_last)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 等效塑性应变包含非有限数");
        return error->code;
    }
    status = mohr_build_tangent(sc, sb, s1, s2, s6, z, k, um2, lambda,
                                um2 / 2.0, dk, dm, slope, region, tangent,
                                error);
    if (status != CCX_OK) {
        return status;
    }
    *new_history = *old_history;
    new_history->mohr_previous_equivalent_plastic_strain =
        old_history->equivalent_plastic_strain;
    new_history->equivalent_plastic_strain = ep_last;
    *plastic = 1;
    return CCX_OK;
}

/*
 * 查询 Mohr-Coulomb 粘聚力硬化曲线在当前等效塑性应变处的值。
 * material：材料对象；equivalent_plastic_strain：等效塑性应变；
 * cohesion：输出粘聚力；slope：输出曲线斜率；error：错误对象。
 * 返回值：成功返回 CCX_OK，曲线缺失或材料无效返回相应错误码。
 */
int ccx_material_mohr_cohesion(const CcxMaterial *material,
                               double equivalent_plastic_strain,
                               double *cohesion, double *slope,
                               CcxError *error)
{
    if (material == NULL || cohesion == NULL || slope == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 粘聚力查询参数为空");
        return error->code;
    }
    if (!material->mohr_coulomb_defined) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "材料缺少 *MOHR COULOMB 定义");
        return error->code;
    }
    return mohr_hardening_eval(material, equivalent_plastic_strain,
                               cohesion, slope, error);
}

/*
 * 更新单个积分点的 Mohr-Coulomb 弹塑性状态与中心差分一致切线。
 * material：Mohr-Coulomb 材料；strain：总应变工程六分量；
 * old_history：增量开始的已提交历史；result：输出应力、切线、试验历史与
 * 塑性标志；error：错误对象。
 * 返回值：成功返回 CCX_OK，材料无效、返回映射失败或切线非有限返回相应
 * 错误码。切线采用与旧程序返回映射一致的解析主应力空间一致切线并
 * 旋回整体坐标；失败时不修改 result。
 */
int ccx_material_mohr_coulomb_update(
    const CcxMaterial *material, const double strain[6],
    const CcxMaterialHistory *old_history, CcxMaterialPointResult *result,
    CcxError *error)
{
    CcxMaterialHistory history;
    double stress[6];
    double tangent[36];
    int plastic = 0;
    int i;
    int status;

    if (material == NULL || strain == NULL || old_history == NULL ||
        result == NULL) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "Mohr-Coulomb 材料更新参数为空");
        return error->code;
    }
    status = mohr_evaluate(material, strain, old_history, stress, tangent,
                           &history, &plastic, error);
    if (status != CCX_OK) {
        return status;
    }
    for (i = 0; i < 6; ++i) {
        if (!isfinite(strain[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 应变包含非有限数");
            return error->code;
        }
    }
    for (i = 0; i < 36; ++i) {
        if (!isfinite(tangent[i])) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "Mohr-Coulomb 切线包含非有限数");
            return error->code;
        }
    }
    memcpy(result->stress, stress, sizeof(result->stress));
    memcpy(result->tangent, tangent, sizeof(result->tangent));
    result->history = history;
    result->plastic = plastic;
    return CCX_OK;
}
