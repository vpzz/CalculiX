#ifndef CCX_C_HYPERELASTIC_H
#define CCX_C_HYPERELASTIC_H

#include "ccx_types.h"

/*
 * 可压缩超弹性本构模型编号。
 * 各编号与 *HYPERELASTIC 模型字符串一一对应。
 */
typedef enum CcxHyperelasticModel {
    CCX_HYPERELASTIC_NEO_HOOKE = 0,     /* 可压缩 Neo-Hooke 模型。 */
    CCX_HYPERELASTIC_MOONEY_RIVLIN,     /* 可压缩 Mooney-Rivlin 模型。 */
    CCX_HYPERELASTIC_YEOH,              /* 可压缩 Yeoh（三阶缩减多项式）模型。 */
    CCX_HYPERELASTIC_ARRUDA_BOYCE,      /* 可压缩 Arruda-Boyce 模型。 */
    CCX_HYPERELASTIC_OGDEN,             /* 可压缩 Ogden 模型，阶数由 order 给出。 */
    CCX_HYPERELASTIC_POLYNOMIAL,        /* 可压缩高阶多项式模型，阶数由 order 给出。 */
    CCX_HYPERELASTIC_REDUCED_POLYNOMIAL, /* 可压缩高阶减缩多项式模型，阶数由 order 给出。 */
    CCX_HYPERELASTIC_HYPERFOAM          /* 可压缩泡沫超弹性模型，阶数由 order 给出。 */
} CcxHyperelasticModel;

/*
 * 通用超弹性模型参数。
 * 不同模型只使用与其对应的参数，未使用的字段被忽略。
 */
typedef struct CcxHyperelasticParameters {
    CcxHyperelasticModel model; /* 模型编号。 */
    double c10;                 /* Neo-Hooke、Mooney-Rivlin、Yeoh 的 C10。 */
    double c01;                 /* Mooney-Rivlin 的 C01。 */
    double c20;                 /* Yeoh 的 C20。 */
    double c30;                 /* Yeoh 的 C30。 */
    double mu;                  /* Arruda-Boyce 的 μ。 */
    double lambda_m;            /* Arruda-Boyce 的 λm。 */
    double d1;                  /* 可压缩参数 D1；Arruda-Boyce 时作为 D。 */
    double d2;                  /* Yeoh 的 D2。 */
    double d3;                  /* Yeoh 的 D3。 */
    int order;                  /* Ogden 或多项式模型阶数，范围 1 到 3。 */
    double poly_c[9];           /* 多项式系数 C_ij，依次为 C10,C01,C20,C11,C02,C30,C21,C12,C03。 */
    double ogden_mu[3];         /* Ogden 模型参数 μ_i。 */
    double ogden_alpha[3];      /* Ogden 模型参数 α_i。 */
    double d[3];                /* 高阶模型体积参数 D_1 到 D_3。 */
    double foam_mu[3];          /* Hyperfoam 模型参数 μ_i。 */
    double foam_alpha[3];       /* Hyperfoam 模型参数 α_i。 */
    double foam_nu[3];          /* Hyperfoam 模型参数 ν_i。 */
} CcxHyperelasticParameters;

/*
 * 计算超弹性应变能密度 U(C)。
 * parameters：模型参数，必须通过可压缩性与正性校验；
 * right_cauchy：对称右 Cauchy-Green 张量 C=F^T F；
 * energy：输出应变能密度；
 * error：错误对象，可为 NULL。返回值：成功返回 CCX_OK，失败返回错误码。
 */
int ccx_hyperelastic_energy(const CcxHyperelasticParameters *parameters,
                            const double right_cauchy[3][3],
                            double *energy, CcxError *error);

/*
 * 由右 Cauchy-Green 张量计算第二 Piola-Kirchhoff 应力 S=2 ∂U/∂C。
 * parameters：模型参数，必须通过校验；
 * right_cauchy：对称右 Cauchy-Green 张量 C=F^T F；
 * stress：输出 xx、yy、zz、xy、xz、yz 六分量应力；
 * error：错误对象，可为 NULL。返回值：成功返回 CCX_OK，失败返回错误码。
 */
int ccx_hyperelastic_stress(const CcxHyperelasticParameters *parameters,
                            const double right_cauchy[3][3],
                            double stress[6], CcxError *error);

/*
 * 由变形梯度计算第二 Piola-Kirchhoff 应力与材料切线。
 * parameters：模型参数，必须通过校验；
 * deformation：变形梯度 F，行 i 列 j 表示 dx_i/dX_j；
 * stress：输出六分量第二 Piola-Kirchhoff 应力；
 * tangent：输出 6x6 材料切线（行主序），对应 Green-Lagrange 工程应变分量；
 * error：错误对象，可为 NULL。返回值：成功返回 CCX_OK，失败返回错误码。
 */
int ccx_hyperelastic_stress_tangent(const CcxHyperelasticParameters *parameters,
                                    double deformation[3][3],
                                    double stress[6], double tangent[36],
                                    CcxError *error);

#endif
