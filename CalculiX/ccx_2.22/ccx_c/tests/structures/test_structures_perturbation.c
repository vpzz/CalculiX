#include "test_structures_common.h"

/*
 * 检查三维实体预载初始位移切线刚度增量：均匀各向同性膨胀预载
 * H=eps*I 使 F=(1+eps)I，增量矩阵应等于 ((1+eps)^2-1) 倍线性刚度；
 * 零预载位移时增量矩阵应为零。
 */
void test_solid_perturbation_tangent(void)
{
    static const double coordinates[8][3] = {
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {1.0, 1.0, 0.0},
        {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 1.0},
        {1.0, 1.0, 1.0}, {0.0, 1.0, 1.0}
    };
    CcxMaterial material;
    CcxSolidGeometry geometry;
    CcxError error;
    double stiffness[24 * 24];
    double tangent[24 * 24];
    double displacement[24];
    double epsilon = 0.01;
    double factor = (1.0 + epsilon) * (1.0 + epsilon) - 1.0;
    double scale = 0.0;
    double max_error = 0.0;
    int i;
    int j;
    int status;

    init_test_material(&material, 1000.0, 0.3);
    ccx_error_init(&error);
    status = ccx_solid_geometry_init(CCX_ELEMENT_C3D8,
                                     (const double (*)[3])coordinates, 8,
                                     1.0, &geometry, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    memset(stiffness, 0, sizeof(stiffness));
    status = ccx_solid_stiffness(&geometry, &material, stiffness, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 8; ++i) {
        for (j = 0; j < 3; ++j) {
            displacement[i * 3 + j] = epsilon * coordinates[i][j];
        }
    }
    memset(tangent, 0, sizeof(tangent));
    status = ccx_solid_initial_displacement_stiffness(
        &geometry, &material, displacement, tangent, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    for (i = 0; i < 24 * 24; ++i) {
        if (fabs(stiffness[i]) > scale) {
            scale = fabs(stiffness[i]);
        }
    }
    STRUCT_REQUIRE(scale > 0.0, "线性实体刚度应非零");
    for (i = 0; i < 24 * 24; ++i) {
        double error = fabs(tangent[i] - factor * stiffness[i]);
        if (error > max_error) {
            max_error = error;
        }
    }
    STRUCT_CHECK(max_error <= 1.0e-10 * scale,
                 "均匀膨胀预载切线增量应等于因子倍线性刚度");
    memset(displacement, 0, sizeof(displacement));
    memset(tangent, 0, sizeof(tangent));
    status = ccx_solid_initial_displacement_stiffness(
        &geometry, &material, displacement, tangent, &error);
    STRUCT_REQUIRE(status == CCX_OK, error.message);
    max_error = 0.0;
    for (i = 0; i < 24 * 24; ++i) {
        if (fabs(tangent[i]) > max_error) {
            max_error = fabs(tangent[i]);
        }
    }
    STRUCT_CHECK(max_error <= 1.0e-14 * scale,
                 "零预载位移时初始位移切线增量应为零");
}
