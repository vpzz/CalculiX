/*
 * 三维实体单元面形函数与高斯积分规则共享辅助源文件。
 */

#include "solid_face.h"
#include <string.h>

/*
 * 计算三、四、六或八节点面形函数及对自然坐标的导数。
 * node_count：面节点数量，只接受 3、4、6、8；
 * r、s：自然坐标；shape：输出形函数，长度至少 8；
 * dshape_r、dshape_s：输出对 r、s 的导数，长度至少 8。
 * 返回值：节点数量受支持返回 1，否则返回 0。
 */
int ccx_solid_face_shape(int node_count, double r, double s,
                         double shape[8], double dshape_r[8],
                         double dshape_s[8])
{
    int i;

    memset(shape, 0, 8 * sizeof(*shape));
    memset(dshape_r, 0, 8 * sizeof(*dshape_r));
    memset(dshape_s, 0, 8 * sizeof(*dshape_s));
    if (node_count == 3) {
        shape[0] = 1.0 - r - s;
        shape[1] = r;
        shape[2] = s;
        dshape_r[0] = -1.0;
        dshape_r[1] = 1.0;
        dshape_s[0] = -1.0;
        dshape_s[2] = 1.0;
        return 1;
    }
    if (node_count == 6) {
        double l1 = 1.0 - r - s;
        double l2 = r;
        double l3 = s;

        shape[0] = l1 * (2.0 * l1 - 1.0);
        shape[1] = l2 * (2.0 * l2 - 1.0);
        shape[2] = l3 * (2.0 * l3 - 1.0);
        shape[3] = 4.0 * l1 * l2;
        shape[4] = 4.0 * l2 * l3;
        shape[5] = 4.0 * l3 * l1;
        dshape_r[0] = -(4.0 * l1 - 1.0);
        dshape_r[1] = 4.0 * l2 - 1.0;
        dshape_r[2] = 0.0;
        dshape_r[3] = 4.0 * (l1 - l2);
        dshape_r[4] = 4.0 * l3;
        dshape_r[5] = -4.0 * l3;
        dshape_s[0] = -(4.0 * l1 - 1.0);
        dshape_s[1] = 0.0;
        dshape_s[2] = 4.0 * l3 - 1.0;
        dshape_s[3] = -4.0 * l2;
        dshape_s[4] = 4.0 * l2;
        dshape_s[5] = 4.0 * (l1 - l3);
        return 1;
    }
    if (node_count == 4) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};

        for (i = 0; i < 4; ++i) {
            shape[i] = 0.25 * (1.0 + sign[i][0] * r) *
                       (1.0 + sign[i][1] * s);
            dshape_r[i] = 0.25 * sign[i][0] *
                          (1.0 + sign[i][1] * s);
            dshape_s[i] = 0.25 * sign[i][1] *
                          (1.0 + sign[i][0] * r);
        }
        return 1;
    }
    if (node_count == 8) {
        static const double sign[4][2] = {
            {-1.0, -1.0}, {1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}};

        for (i = 0; i < 4; ++i) {
            double ri = sign[i][0];
            double si = sign[i][1];

            shape[i] = 0.25 * (1.0 + ri * r) * (1.0 + si * s) *
                       (ri * r + si * s - 1.0);
            dshape_r[i] = 0.25 * ri * (1.0 + si * s) *
                          (2.0 * ri * r + si * s);
            dshape_s[i] = 0.25 * si * (1.0 + ri * r) *
                          (ri * r + 2.0 * si * s);
        }
        shape[4] = 0.5 * (1.0 - r * r) * (1.0 - s);
        shape[5] = 0.5 * (1.0 + r) * (1.0 - s * s);
        shape[6] = 0.5 * (1.0 - r * r) * (1.0 + s);
        shape[7] = 0.5 * (1.0 - r) * (1.0 - s * s);
        dshape_r[4] = -r * (1.0 - s);
        dshape_r[5] = 0.5 * (1.0 - s * s);
        dshape_r[6] = -r * (1.0 + s);
        dshape_r[7] = -0.5 * (1.0 - s * s);
        dshape_s[4] = -0.5 * (1.0 - r * r);
        dshape_s[5] = -s * (1.0 + r);
        dshape_s[6] = 0.5 * (1.0 - r * r);
        dshape_s[7] = -s * (1.0 - r);
        return 1;
    }
    return 0;
}

/*
 * 判断单元类型是否为支持三维实体面处理的三维实体单元。
 * type：单元类型编号。
 * 返回值：支持返回 1，否则返回 0。
 */
int ccx_solid_face_element_supported(CcxElementType type)
{
    switch (type) {
    case CCX_ELEMENT_C3D4:
    case CCX_ELEMENT_C3D6:
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8R:
    case CCX_ELEMENT_C3D8I:
    case CCX_ELEMENT_C3D10:
    case CCX_ELEMENT_C3D15:
    case CCX_ELEMENT_C3D20:
    case CCX_ELEMENT_C3D20R:
        return 1;
    default:
        return 0;
    }
}

/*
 * 选择单元面高斯积分规则，按旧程序各单元类型规则区分完全/减缩积分
 * 和楔形三角/四边形面。
 * type：父实体单元类型；node_count：面节点数量；
 * points：输出积分点数组指针；count：输出积分点数量；
 * context：错误信息中使用的调用上下文名称；error：错误对象。
 * 返回值：面类型受支持返回 CCX_OK，否则返回 CCX_ERR_UNSUPPORTED。
 */
int ccx_solid_face_rule(CcxElementType type, int node_count,
                        const CcxSolidFacePoint **points, int *count,
                        const char *context, CcxError *error)
{
    static const CcxSolidFacePoint quad1[1] = {
        {0.0, 0.0, 4.0}
    };
    static const CcxSolidFacePoint quad2[4] = {
        {-0.57735026918962576451, -0.57735026918962576451, 1.0},
        {0.57735026918962576451, -0.57735026918962576451, 1.0},
        {-0.57735026918962576451, 0.57735026918962576451, 1.0},
        {0.57735026918962576451, 0.57735026918962576451, 1.0}
    };
    static const CcxSolidFacePoint quad3[9] = {
        {-0.77459666924148337704, -0.77459666924148337704,
         0.30864197530864196},
        {0.0, -0.77459666924148337704, 0.49382716049382713},
        {0.77459666924148337704, -0.77459666924148337704,
         0.30864197530864196},
        {-0.77459666924148337704, 0.0, 0.49382716049382713},
        {0.0, 0.0, 0.7901234567901234},
        {0.77459666924148337704, 0.0, 0.49382716049382713},
        {-0.77459666924148337704, 0.77459666924148337704,
         0.30864197530864196},
        {0.0, 0.77459666924148337704, 0.49382716049382713},
        {0.77459666924148337704, 0.77459666924148337704,
         0.30864197530864196}
    };
    static const CcxSolidFacePoint tri1[1] = {
        {0.33333333333333333333, 0.33333333333333333333, 0.5}
    };
    static const CcxSolidFacePoint tri3[3] = {
        {0.16666666666666666667, 0.16666666666666666667,
         0.16666666666666666667},
        {0.66666666666666666667, 0.16666666666666666667,
         0.16666666666666666667},
        {0.16666666666666666667, 0.66666666666666666667,
         0.16666666666666666667}
    };

    *points = NULL;
    *count = 0;
    switch (type) {
    case CCX_ELEMENT_C3D4:
        if (node_count == 3) {
            *points = tri1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D6:
        if (node_count == 3) {
            *points = tri1;
            *count = 1;
            return CCX_OK;
        }
        if (node_count == 4) {
            *points = quad1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D8:
    case CCX_ELEMENT_C3D8I:
        if (node_count == 4) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D8R:
        if (node_count == 4) {
            *points = quad1;
            *count = 1;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D10:
        if (node_count == 6) {
            *points = tri3;
            *count = 3;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D15:
        if (node_count == 6) {
            *points = tri3;
            *count = 3;
            return CCX_OK;
        }
        if (node_count == 8) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D20:
        if (node_count == 8) {
            *points = quad3;
            *count = 9;
            return CCX_OK;
        }
        break;
    case CCX_ELEMENT_C3D20R:
        if (node_count == 8) {
            *points = quad2;
            *count = 4;
            return CCX_OK;
        }
        break;
    default:
        break;
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                  "%s 不支持该实体单元面类型或节点数量",
                  context != NULL ? context : "实体面");
    return error->code;
}
