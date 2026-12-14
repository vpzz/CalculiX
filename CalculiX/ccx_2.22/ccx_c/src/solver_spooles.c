#include "solver.h"

#include "misc.h"
#include "FrontMtx.h"
#include "SymbFac.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * 比较两个稀疏矩阵条目，先按行、再按列排序。
 * left、right：指向待比较条目的指针。
 * 返回值：left 小于 right 返回负数，相等返回 0，大于返回正数。
 */
static int solver_entry_compare(const void *left, const void *right)
{
    const CcxSolverEntry *a = (const CcxSolverEntry *)left;
    const CcxSolverEntry *b = (const CcxSolverEntry *)right;

    if (a->row != b->row) {
        return (a->row < b->row) ? -1 : 1;
    }
    if (a->col != b->col) {
        return (a->col < b->col) ? -1 : 1;
    }
    return 0;
}

/*
 * 校验条目范围，把相同行列的重复项求和，并只保留对称矩阵上三角条目。
 * equation_count：方程数；entries：输入条目；entry_count：输入条目数；
 * output_entries：输出新数组地址；output_count：输出压缩后的条目数；
 * error：错误对象。
 * 返回值：成功返回 CCX_OK，失败返回相应错误码。
 */
static int combine_entries(ccx_int equation_count, const CcxSolverEntry *entries,
                           size_t entry_count, CcxSolverEntry **output_entries,
                           size_t *output_count, CcxError *error)
{
    CcxSolverEntry *combined;
    size_t i;
    size_t write_count;
    size_t kept;

    if (entry_count == 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "刚度矩阵没有非零条目");
        return error->code;
    }
    combined = (CcxSolverEntry *)malloc(entry_count * sizeof(*combined));
    if (combined == NULL) {
        ccx_error_set(error, CCX_ERR_MEMORY, 0, "分配稀疏矩阵条目失败");
        return error->code;
    }
    for (i = 0; i < entry_count; ++i) {
        if (entries[i].row < 0 || entries[i].row >= equation_count ||
            entries[i].col < 0 || entries[i].col >= equation_count) {
            free(combined);
            ccx_error_set(error, CCX_ERR_SOLVER, 0, "稀疏矩阵索引超出方程范围");
            return error->code;
        }
        if (!isfinite(entries[i].value)) {
            free(combined);
            ccx_error_set(error, CCX_ERR_SOLVER, 0, "稀疏矩阵条目不是有限数");
            return error->code;
        }
        combined[i] = entries[i];
    }
    qsort(combined, entry_count, sizeof(*combined), solver_entry_compare);
    write_count = 0;
    for (i = 0; i < entry_count; ++i) {
        if (write_count > 0 &&
            combined[write_count - 1].row == combined[i].row &&
            combined[write_count - 1].col == combined[i].col) {
            combined[write_count - 1].value += combined[i].value;
        } else {
            combined[write_count++] = combined[i];
        }
    }
    kept = 0;
    for (i = 0; i < write_count; ++i) {
        if (combined[i].row <= combined[i].col) {
            combined[kept++] = combined[i];
        }
    }
    write_count = kept;
    *output_entries = combined;
    *output_count = write_count;
    return CCX_OK;
}

/*
 * 通过 SPOOLES 求解稀疏对称线性方程组 K*x=rhs。
 * equation_count：方程数；entries：0 基行列稀疏条目；entry_count：条目数；
 * rhs：右端向量，长度为 equation_count；solution：输出解向量，长度相同；
 * info：输出求解规模和压缩后条目数信息，允许为 NULL；error：错误对象。
 * 返回值：成功返回 CCX_OK，输入超范围、奇异或求解失败返回相应错误码。
 */
int ccx_solver_spooles_solve(ccx_int equation_count, const CcxSolverEntry *entries,
                             size_t entry_count, const double *rhs, double *solution,
                             CcxSolverInfo *info, CcxError *error)
{
    CcxSolverEntry *combined = NULL;
    size_t combined_count = 0;
    int status;
    int i;
    int neqns;
    int nedges;
    int front_error = -1;
    int stats[20];
    double cpus[10];
    double value;
    FILE *msg_file = NULL;
    InpMtx *mtxA = NULL;
    DenseMtx *mtxY = NULL;
    DenseMtx *mtxX = NULL;
    Graph *graph = NULL;
    IVL *adjIVL = NULL;
    ETree *frontETree = NULL;
    IVL *symbfacIVL = NULL;
    IV *oldToNewIV = NULL;
    IV *newToOldIV = NULL;
    FrontMtx *frontmtx = NULL;
    SubMtxManager *mtxmanager = NULL;
    ChvManager *chvmanager = NULL;
    Chv *rootchv = NULL;
    int *oldToNew;
    int *newToOld;

    if (equation_count <= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "方程数必须为正");
        return error->code;
    }
    if (equation_count > INT_MAX) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "方程数超出 SPOOLES 可表示的 32 位范围");
        return error->code;
    }
    if (rhs == NULL || solution == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "线性方程组向量为空");
        return error->code;
    }
    status = combine_entries(equation_count, entries, entry_count, &combined,
                             &combined_count, error);
    if (status != CCX_OK) {
        return status;
    }
    if (combined_count > (size_t)INT_MAX) {
        free(combined);
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "矩阵条目数超出 SPOOLES 可表示的 32 位范围");
        return error->code;
    }
    neqns = (int)equation_count;
    msg_file = tmpfile();
    if (msg_file == NULL) {
        free(combined);
        ccx_error_set(error, CCX_ERR_IO, 0, "创建 SPOOLES 消息临时文件失败");
        return error->code;
    }
    mtxA = InpMtx_new();
    InpMtx_init(mtxA, INPMTX_BY_ROWS, SPOOLES_REAL, (int)combined_count, neqns);
    for (size_t k = 0; k < combined_count; ++k) {
        InpMtx_inputRealEntry(mtxA, (int)combined[k].row, (int)combined[k].col,
                              combined[k].value);
    }
    InpMtx_changeStorageMode(mtxA, INPMTX_BY_VECTORS);
    free(combined);
    combined = NULL;

    mtxY = DenseMtx_new();
    DenseMtx_init(mtxY, SPOOLES_REAL, 0, 0, neqns, 1, 1, neqns);
    DenseMtx_zero(mtxY);
    for (i = 0; i < neqns; ++i) {
        DenseMtx_setRealEntry(mtxY, i, 0, rhs[i]);
    }

    graph = Graph_new();
    adjIVL = InpMtx_fullAdjacency(mtxA);
    nedges = IVL_tsize(adjIVL);
    Graph_init2(graph, 0, neqns, 0, nedges, neqns, nedges, adjIVL,
                NULL, NULL);
    frontETree = orderViaMMD(graph, 12345, 0, msg_file);
    if (frontETree == NULL) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "SPOOLES 排序失败");
        status = error->code;
        goto cleanup;
    }
    oldToNewIV = ETree_oldToNewVtxPerm(frontETree);
    oldToNew = IV_entries(oldToNewIV);
    newToOldIV = ETree_newToOldVtxPerm(frontETree);
    newToOld = IV_entries(newToOldIV);
    (void)newToOld;
    ETree_permuteVertices(frontETree, oldToNewIV);
    InpMtx_permute(mtxA, oldToNew, oldToNew);
    InpMtx_mapToUpperTriangle(mtxA);
    InpMtx_changeCoordType(mtxA, INPMTX_BY_CHEVRONS);
    InpMtx_changeStorageMode(mtxA, INPMTX_BY_VECTORS);
    DenseMtx_permuteRows(mtxY, oldToNewIV);
    symbfacIVL = SymbFac_initFromInpMtx(frontETree, mtxA);

    frontmtx = FrontMtx_new();
    mtxmanager = SubMtxManager_new();
    SubMtxManager_init(mtxmanager, NO_LOCK, 0);
    FrontMtx_init(frontmtx, frontETree, symbfacIVL, SPOOLES_REAL,
                  SPOOLES_SYMMETRIC, FRONTMTX_DENSE_FRONTS, SPOOLES_NO_PIVOTING,
                  NO_LOCK, 0, NULL, mtxmanager, 0, msg_file);
    chvmanager = ChvManager_new();
    ChvManager_init(chvmanager, NO_LOCK, 1);
    memset(cpus, 0, sizeof(cpus));
    memset(stats, 0, sizeof(stats));
    rootchv = FrontMtx_factorInpMtx(frontmtx, mtxA, 100.0, 0.0, chvmanager,
                                    &front_error, cpus, stats, 0, msg_file);
    ChvManager_free(chvmanager);
    chvmanager = NULL;
    if (rootchv != NULL) {
        Chv_free(rootchv);
        rootchv = NULL;
        ccx_error_set(error, CCX_ERR_SOLVER, 0,
                      "刚度矩阵奇异或存在未约束的刚体自由度");
        status = error->code;
        goto cleanup;
    }
    if (front_error >= 0) {
        ccx_error_set(error, CCX_ERR_SOLVER, 0, "SPOOLES 分解失败，出错前沿：%d",
                      front_error);
        status = error->code;
        goto cleanup;
    }
    FrontMtx_postProcess(frontmtx, 0, msg_file);

    mtxX = DenseMtx_new();
    DenseMtx_init(mtxX, SPOOLES_REAL, 0, 0, neqns, 1, 1, neqns);
    DenseMtx_zero(mtxX);
    FrontMtx_solve(frontmtx, mtxX, mtxY, mtxmanager, cpus, 3, msg_file);
    DenseMtx_permuteRows(mtxX, newToOldIV);
    for (i = 0; i < neqns; ++i) {
        DenseMtx_realEntry(mtxX, i, 0, &value);
        if (!isfinite(value)) {
            ccx_error_set(error, CCX_ERR_SOLVER, 0, "SPOOLES 解向量包含非有限数");
            status = error->code;
            goto cleanup;
        }
        solution[i] = value;
    }
    if (info != NULL) {
        info->equation_count = equation_count;
        info->input_entry_count = entry_count;
        info->assembled_entry_count = combined_count;
    }
    status = CCX_OK;

cleanup:
    if (rootchv != NULL) {
        Chv_free(rootchv);
    }
    if (chvmanager != NULL) {
        ChvManager_free(chvmanager);
    }
    if (frontmtx != NULL) {
        FrontMtx_free(frontmtx);
    }
    if (mtxX != NULL) {
        DenseMtx_free(mtxX);
    }
    if (mtxY != NULL) {
        DenseMtx_free(mtxY);
    }
    if (newToOldIV != NULL) {
        IV_free(newToOldIV);
    }
    if (oldToNewIV != NULL) {
        IV_free(oldToNewIV);
    }
    if (symbfacIVL != NULL) {
        IVL_free(symbfacIVL);
    }
    if (frontETree != NULL) {
        ETree_free(frontETree);
    }
    if (graph != NULL) {
        Graph_free(graph);
    }
    if (mtxA != NULL) {
        InpMtx_free(mtxA);
    }
    if (mtxmanager != NULL) {
        SubMtxManager_free(mtxmanager);
    }
    if (msg_file != NULL) {
        fclose(msg_file);
    }
    return status;
}
