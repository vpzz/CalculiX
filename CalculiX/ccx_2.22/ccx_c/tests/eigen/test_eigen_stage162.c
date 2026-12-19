#include "test_eigen_common.h"
#include "solver.h"

/*
 * 构造对角刚度 K=1 与对角几何刚度 KG=1/lambda 的广义屈曲测试矩阵。
 * n：方程数；offset：最小屈曲因子；step：相邻因子间隔；
 * stiffness、geometric：输出稀疏条目数组，长度均为 n。
 */
static void stage162_fill_diagonal_buckling(int n, double offset,
                                            double step,
                                            CcxSolverEntry *stiffness,
                                            CcxSolverEntry *geometric)
{
    int i;

    for (i = 0; i < n; ++i) {
        double lambda = offset + step * (double)i;

        stiffness[i].row = (ccx_int)i;
        stiffness[i].col = (ccx_int)i;
        stiffness[i].value = 1.0;
        geometric[i].row = (ccx_int)i;
        geometric[i].col = (ccx_int)i;
        geometric[i].value = 1.0 / lambda;
    }
}

/*
 * 验证 ARPACK 屈曲模式对指定对角广义问题返回按升序排列的最小因子，
 * 并检查返回模态对应的残差范数。
 * name：测试名称；offset、step：因子序列参数；requested：请求数量；
 * tolerance：求解容差。
 */
static void stage162_check_diagonal_buckling(const char *name, double offset,
                                             double step, int requested,
                                             double tolerance)
{
    enum { STAGE162_N = 80 };
    CcxSolverEntry stiffness[STAGE162_N];
    CcxSolverEntry geometric[STAGE162_N];
    double eigenvalues[5];
    double eigenvectors[STAGE162_N * 5];
    CcxError error;
    ccx_int mode_count = 0;
    int status;
    int mode;
    int i;

    stage162_fill_diagonal_buckling(STAGE162_N, offset, step, stiffness,
                                    geometric);
    ccx_error_init(&error);
    status = ccx_solver_arpack_buckling(
        (ccx_int)STAGE162_N, stiffness, (size_t)STAGE162_N, geometric,
        (size_t)STAGE162_N, (ccx_int)requested, tolerance, eigenvalues,
        eigenvectors, &mode_count, &error);
    EIGEN_REQUIRE(status == CCX_OK, error.message);
    EIGEN_REQUIRE(mode_count == requested, "屈曲模态数量应与请求数量一致");
    for (mode = 0; mode < requested; ++mode) {
        double expected = offset + step * (double)mode;
        double norm = 0.0;
        double residual_norm = 0.0;

        EIGEN_CHECK(fabs(eigenvalues[mode] - expected) <=
                        tolerance * fabs(expected) * 10.0 + 1.0e-8,
                    name);
        for (i = 0; i < STAGE162_N; ++i) {
            double value = eigenvectors[(size_t)mode * STAGE162_N + i];
            double lambda_i = offset + step * (double)i;
            double residual = value * (1.0 - eigenvalues[mode] / lambda_i);

            norm += value * value;
            residual_norm += residual * residual;
        }
        EIGEN_CHECK(norm > 0.0 && residual_norm <=
                        1.0e-8 * norm * eigenvalues[mode] *
                            eigenvalues[mode] + 1.0e-20,
                    "屈曲模态应满足 K*v=lambda*KG*v 残差");
    }
}

/*
 * 检查阶段162 ARPACK 屈曲模式：小因子（自适应移位小于 1）与
 * 大因子（移位保持 1）均返回最小升序屈曲因子并保持多阶顺序。
 */
void test_buckling_arpack_mode4(void)
{
    stage162_check_diagonal_buckling(
        "小因子屈曲序列应按升序返回最小因子", 0.25, 0.75, 4, 1.0e-10);
    stage162_check_diagonal_buckling(
        "大因子屈曲序列应使用移位 1 并保持顺序", 12.0, 10.0, 3, 1.0e-10);

    {
        enum { STAGE162_N = 80 };
        CcxSolverEntry stiffness[STAGE162_N];
        CcxSolverEntry geometric[STAGE162_N];
        double eigenvalues[2] = {0.0, 0.0};
        double eigenvectors[STAGE162_N * 2];
        CcxError error;
        ccx_int mode_count = 0;
        int status;

        stage162_fill_diagonal_buckling(STAGE162_N, 0.5, 1.0, stiffness,
                                        geometric);
        ccx_error_init(&error);
        status = ccx_solver_arpack_buckling(
            (ccx_int)STAGE162_N, stiffness, (size_t)STAGE162_N, geometric,
            (size_t)STAGE162_N, 2, 1.0e-10, eigenvalues, eigenvectors,
            &mode_count, &error);
        EIGEN_REQUIRE(status == CCX_OK, error.message);
        EIGEN_REQUIRE(mode_count == 2, "屈曲模态数量错误");
        EIGEN_CHECK(fabs(eigenvalues[0] - 0.5) < 1.0e-8 &&
                        fabs(eigenvalues[1] - 1.5) < 1.0e-8,
                    "小因子 0.5 应为第一阶且顺序正确");
    }
}
