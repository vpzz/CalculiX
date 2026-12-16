/*
 * 三维实体单元面形函数与高斯积分规则共享辅助头文件。
 * 供 *SECTION PRINT 截面统计与 *DISTRIBUTING 分布耦合共同使用。
 */

#ifndef CCX_C_SOLID_FACE_H
#define CCX_C_SOLID_FACE_H

#include "element.h"

/*
 * 面高斯积分点数据。
 * r、s 为面自然坐标；weight 为高斯权重。
 */
typedef struct CcxSolidFacePoint {
    double r;                         /* 面自然坐标 r。 */
    double s;                         /* 面自然坐标 s。 */
    double weight;                    /* 高斯积分权重。 */
} CcxSolidFacePoint;

int ccx_solid_face_shape(int node_count, double r, double s,
                         double shape[8], double dshape_r[8],
                         double dshape_s[8]);
int ccx_solid_face_rule(CcxElementType type, int node_count,
                        const CcxSolidFacePoint **points, int *count,
                        const char *context, CcxError *error);
int ccx_solid_face_element_supported(CcxElementType type);

#endif /* CCX_C_SOLID_FACE_H */
