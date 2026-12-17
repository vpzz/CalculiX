/*
 * 接触与绑定：contact_area 源文件。
 * 负责三维节点-面和单元从面的从节点代表面积，按旧程序约定
 * 对节点从面汇总从节点相邻外部实体面面积、对单元从面按面节点
 * 权重分配面积，并在无从面面积时提供主面局部 Jacobian 回退。
 */

#include "contact_internal.h"

/*
 * 三维从面候选面记录，用于局部坐标下的外部面去重。
 * element_index、face：所属单元索引与面编号；node_count：完整面节点数；
 * corner_count：角节点数（三角形 3、四边形 4）；corners：排序后的角节点
 * 索引，三角形第 4 项为 -1；nodes：有序完整面节点索引。
 */
typedef struct ContactAreaFaceRecord {
    ccx_int element_index;
    int face;
    int node_count;
    int corner_count;
    ccx_int corners[4];
    ccx_int nodes[CCX_CONTACT_MAX_FACE_NODES];
} ContactAreaFaceRecord;

/*
 * 判断两个面记录的外部面角节点键是否相同。
 * left、right：ContactAreaFaceRecord 指针。
 * 返回值：角节点数量和排序后的角节点完全一致返回 1，否则返回 0。
 */
static int contact_area_same_key(const void *left, const void *right)
{
    const ContactAreaFaceRecord *a = (const ContactAreaFaceRecord *)left;
    const ContactAreaFaceRecord *b = (const ContactAreaFaceRecord *)right;
    int i;

    if (a->corner_count != b->corner_count) {
        return 0;
    }
    for (i = 0; i < a->corner_count; ++i) {
        if (a->corners[i] != b->corners[i]) {
            return 0;
        }
    }
    return 1;
}

/*
 * 比较两个三维面记录的外部面键。
 * left、right：ContactAreaFaceRecord 指针。
 * 返回值：负、零、正表示键的先后顺序；键由角节点数量和排序后的
 * 角节点索引组成，并用单元索引和面编号作确定性次序。
 */
static int contact_area_compare_faces(const void *left, const void *right)
{
    const ContactAreaFaceRecord *a = (const ContactAreaFaceRecord *)left;
    const ContactAreaFaceRecord *b = (const ContactAreaFaceRecord *)right;
    int i;

    if (a->corner_count != b->corner_count) {
        return (a->corner_count < b->corner_count) ? -1 : 1;
    }
    for (i = 0; i < a->corner_count; ++i) {
        if (a->corners[i] != b->corners[i]) {
            return (a->corners[i] < b->corners[i]) ? -1 : 1;
        }
    }
    if (a->element_index != b->element_index) {
        return (a->element_index < b->element_index) ? -1 : 1;
    }
    if (a->face != b->face) {
        return (a->face < b->face) ? -1 : 1;
    }
    return 0;
}

/*
 * 收集三维实体网格的全部外部面（仅属于一个单元的面）。
 * model：模型；faces：输出分配的面记录数组；face_count：输出外部面数量；
 * error：错误对象。函数遍历全部活动三维实体单元的单元面，以排序后的
 * 角节点集合为键按出现次数奇偶保留外部面（成对共享的内部面被消去），
 * 与旧程序按角节点目录外表面的做法一致。
 * 返回值：成功返回 CCX_OK，内存或面节点查询失败返回相应错误码。
 */
static int contact_area_collect_external_faces(
    const CcxModel *model, ContactAreaFaceRecord **faces,
    size_t *face_count, CcxError *error)
{
    ContactAreaFaceRecord *records = NULL;
    size_t count = 0;
    size_t capacity = 0;
    size_t element_index;
    size_t position;
    size_t write;
    int status;

    *faces = NULL;
    *face_count = 0;
    for (element_index = 0;
         element_index < (size_t)model->element_count; ++element_index) {
        const CcxElement *element = &model->elements[element_index];
        const CcxElementTypeInfo *info =
            ccx_element_type_info(element->type);
        int face;

        if (element->removed || info == NULL ||
            info->category != CCX_CATEGORY_SOLID ||
            info->dimension != 3) {
            continue;
        }
        for (face = 1; face <= info->face_count; ++face) {
            ccx_int nodes[CCX_MAX_ELEMENT_NODES];
            int node_count = 0;
            int i;
            int j;
            ContactAreaFaceRecord *record;

            status = ccx_model_element_face_nodes(model, element, face,
                                                  nodes, &node_count, error);
            if (status != CCX_OK) {
                free(records);
                return status;
            }
            if (node_count != 3 && node_count != 4 && node_count != 6 &&
                node_count != 8) {
                ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                              "三维接触外部面包含不支持的 %d 节点面",
                              node_count);
                free(records);
                return error->code;
            }
            if (count == capacity) {
                size_t new_capacity = (capacity == 0) ? 64 : capacity * 2;
                ContactAreaFaceRecord *resized =
                    (ContactAreaFaceRecord *)realloc(
                        records, new_capacity * sizeof(*records));
                if (resized == NULL) {
                    ccx_error_set(error, CCX_ERR_MEMORY, 0,
                                  "分配接触外部面缓存失败");
                    free(records);
                    return error->code;
                }
                records = resized;
                capacity = new_capacity;
            }
            record = &records[count++];
            record->element_index = (ccx_int)element_index;
            record->face = face;
            record->node_count = node_count;
            record->corner_count =
                (node_count == 3 || node_count == 6) ? 3 : 4;
            for (i = 0; i < node_count; ++i) {
                record->nodes[i] = nodes[i];
            }
            for (i = 0; i < record->corner_count; ++i) {
                record->corners[i] = nodes[i];
            }
            for (i = 1; i < record->corner_count; ++i) {
                ccx_int key = record->corners[i];
                j = i - 1;
                while (j >= 0 && record->corners[j] > key) {
                    record->corners[j + 1] = record->corners[j];
                    --j;
                }
                record->corners[j + 1] = key;
            }
            for (i = record->corner_count; i < 4; ++i) {
                record->corners[i] = -1;
            }
        }
    }
    if (count > 1) {
        qsort(records, count, sizeof(*records), contact_area_compare_faces);
    }
    write = 0;
    position = 0;
    while (position < count) {
        size_t end = position + 1;
        while (end < count &&
               contact_area_same_key(&records[position], &records[end])) {
            ++end;
        }
        if (((end - position) % 2) == 1) {
            if (write != position) {
                records[write] = records[position];
            }
            ++write;
        }
        position = end;
    }
    *faces = records;
    *face_count = write;
    return CCX_OK;
}

/*
 * 返回旧程序单元面面积分配到面节点的权重。
 * node_count：面节点数量（3、4、6 或 8）；position：有序面节点位置
 * （0 起，前 3 或 4 个为角节点）；error：错误对象。
 * 返回值：线性三角形 1/3、线性四边形 1/4；6 节点三角形角点 1/999、
 * 中节点 332/999；8 节点四边形角点 1/100、中节点 24/100；不受支持时
 * 设置错误并返回 0。
 */
static double contact_area_face_node_weight(int node_count, int position,
                                            CcxError *error)
{
    if (node_count == 3) {
        return 1.0 / 3.0;
    }
    if (node_count == 4) {
        return 0.25;
    }
    if (node_count == 6) {
        return (position < 3) ? 1.0 / 999.0 : 332.0 / 999.0;
    }
    if (node_count == 8) {
        return (position < 4) ? 1.0 / 100.0 : 24.0 / 100.0;
    }
    ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                  "接触面包含不支持的 %d 节点面", node_count);
    return 0.0;
}

/*
 * 在从节点数组中查找节点索引。
 * cache：接触对缓存；node：节点索引。
 * 返回值：找到返回从节点序号，否则返回 -1。
 */
static ccx_int contact_area_find_slave(const CcxContactPairCache *cache,
                                       ccx_int node)
{
    ccx_int i;

    for (i = 0; i < cache->slave_count; ++i) {
        if (cache->slave_nodes[i] == node) {
            return i;
        }
    }
    return -1;
}

/*
 * 计算三维单元从面（TYPE=ELEMENT）的从节点代表面积。
 * model：模型；cache：接触对缓存；u_global：整体位移向量，非 NULL 时
 * 按当前构型计算，NULL 表示参考构型；error：错误对象。
 * 每个从面按完整面面积乘旧程序面节点权重（线性 1/n，二次面角点与
 * 中节点特殊权重）累加到对应从节点，函数修改 cache->slave_areas。
 * 返回值：成功返回 CCX_OK，面退化或内存错误返回相应错误码。
 */
static int contact_area_element_slave(const CcxModel *model,
                                      CcxContactPairCache *cache,
                                      const double *u_global,
                                      CcxError *error)
{
    ccx_int i;

    for (i = 0; i < cache->slave_surface->face_count; ++i) {
        const CcxSurfaceFace *face = &cache->slave_surface->faces[i];
        double area;
        double normal[3];
        int position;
        ccx_int j;

        if (!contact_face_area_geometry(face, model, u_global, &area,
                                        normal, error)) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "从面 %s 存在退化单元面",
                          cache->slave_surface->name);
            return error->code;
        }
        for (position = 0; position < face->node_count; ++position) {
            double weight = contact_area_face_node_weight(
                face->node_count, position, error);
            if (weight == 0.0) {
                return error->code;
            }
            j = contact_area_find_slave(cache,
                                        face->node_indices[position]);
            if (j >= 0) {
                cache->slave_areas[j] += area * weight;
            }
        }
    }
    return CCX_OK;
}

/*
 * 计算三维节点从面（TYPE=NODE）的从节点代表面积。
 * model：模型；cache：接触对缓存；u_global：整体位移向量，非 NULL 时
 * 按当前构型计算，NULL 表示参考构型；error：错误对象。函数收集活动
 * 三维实体单元的全部外部面，对每个包含从面角节点的外部面按其面积乘
 * 该角节点权重累加到该从节点（与旧程序对节点从面累加相邻外部面面积
 * 的做法一致，不再按主面法向过滤侧向面）；退化的外部面贡献为零，
 * 未获得面积的从节点保留零值，由接触计算时按主面局部 Jacobian 回退。
 * 函数修改 cache->slave_areas。
 * 返回值：成功返回 CCX_OK，几何或内存错误返回相应错误码。
 */
static int contact_area_node_slave(const CcxModel *model,
                                   CcxContactPairCache *cache,
                                   const double *u_global, CcxError *error)
{
    ContactAreaFaceRecord *faces = NULL;
    size_t face_count = 0;
    size_t face_index;
    int status;

    status = contact_area_collect_external_faces(model, &faces, &face_count,
                                                 error);
    if (status != CCX_OK) {
        return status;
    }
    for (face_index = 0; face_index < face_count; ++face_index) {
        const ContactAreaFaceRecord *record = &faces[face_index];
        CcxSurfaceFace face;
        double area;
        double normal[3];
        int has_slave = 0;
        int corner;

        for (corner = 0; corner < record->corner_count; ++corner) {
            if (contact_area_find_slave(cache,
                                        record->nodes[corner]) >= 0) {
                has_slave = 1;
                break;
            }
        }
        if (!has_slave) {
            continue;
        }
        memset(&face, 0, sizeof(face));
        face.element_index = record->element_index;
        face.face = record->face;
        face.node_count = record->node_count;
        face.orientation = 1;
        for (corner = 0; corner < record->node_count; ++corner) {
            face.node_indices[corner] = record->nodes[corner];
        }
        if (!contact_face_area_geometry(&face, model, u_global, &area,
                                        normal, error)) {
            continue;
        }
        for (corner = 0; corner < record->corner_count; ++corner) {
            ccx_int slave = contact_area_find_slave(
                cache, record->nodes[corner]);
            double weight;
            if (slave < 0) {
                continue;
            }
            weight = contact_area_face_node_weight(record->node_count,
                                                   corner, error);
            if (weight == 0.0) {
                free(faces);
                return error->code;
            }
            cache->slave_areas[slave] += area * weight;
        }
    }
    free(faces);
    return CCX_OK;
}

/*
 * 计算三维接触对的从节点代表面积（旧程序约定）。
 * model：模型；cache：接触对缓存，函数修改其 slave_areas 数组；
 * u_global：整体位移向量，非 NULL 时按当前构型计算，NULL 表示参考构型；
 * error：错误对象。单元从面按面节点权重分配完整面面积；节点从面按
 * 相邻外部实体面角点权重累加，允许结果为零以触发主面回退。
 * 返回值：成功返回 CCX_OK，几何或内存错误返回相应错误码。
 */
int contact_compute_slave_areas_3d(const CcxModel *model,
                                   CcxContactPairCache *cache,
                                   const double *u_global, CcxError *error)
{
    memset(cache->slave_areas, 0,
           (size_t)cache->slave_count * sizeof(*cache->slave_areas));
    if (cache->slave_surface->type == CCX_SURFACE_ELEMENT) {
        return contact_area_element_slave(model, cache, u_global, error);
    }
    return contact_area_node_slave(model, cache, u_global, error);
}

/*
 * 计算三维从节点零面积或无相邻面时的主面局部面积回退。
 * model：模型；projection：从节点在主面上的投影（提供主面节点、节点数
 * 与自然坐标）；u_global：整体位移向量，非 NULL 时按参考坐标加位移的
 * 当前构型计算；area：输出回退面积；error：错误对象。
 * 按旧程序 springforc_n2f 约定：在主面投影点由形函数切向量叉积计算
 * dm=|∂x/∂ξ×∂x/∂η|，主面节点数 nterms 为 3 时取 dm/2，其余（4、6、8
 * 节点面）取 dm*4；主面局部 Jacobian 退化或非有限时明确报错。
 * 返回值：成功返回 CCX_OK，主面退化返回模型错误。
 */
int contact_master_fallback_area(const CcxModel *model,
                                 const CcxContactProjection *projection,
                                 const double *u_global, double *area,
                                 CcxError *error)
{
    double weights[CCX_CONTACT_MAX_FACE_NODES];
    double dr[CCX_CONTACT_MAX_FACE_NODES];
    double ds[CCX_CONTACT_MAX_FACE_NODES];
    double tangent_r[3] = {0.0, 0.0, 0.0};
    double tangent_s[3] = {0.0, 0.0, 0.0};
    double cross[3];
    double dm;
    int i;
    int c;

    if (projection->master_node_count < 3 ||
        projection->master_node_count > CCX_CONTACT_MAX_FACE_NODES ||
        !contact_surface_face_shape(projection->master_node_count,
                                    projection->xi, projection->eta,
                                    weights, dr, ds)) {
        ccx_error_set(error, CCX_ERR_UNSUPPORTED, 0,
                      "接触主面节点数量 %d 不支持面积回退",
                      projection->master_node_count);
        return error->code;
    }
    for (i = 0; i < projection->master_node_count; ++i) {
        ccx_int node = projection->master_nodes[i];
        const double *xyz;
        if (node < 0 || node >= model->node_count) {
            ccx_error_set(error, CCX_ERR_MODEL, 0,
                          "接触主面回退引用了不存在的节点");
            return error->code;
        }
        xyz = model->nodes[node].xyz;
        for (c = 0; c < 3; ++c) {
            double value = xyz[c];
            if (u_global != NULL) {
                value += u_global[node * 6 + c];
            }
            tangent_r[c] += dr[i] * value;
            tangent_s[c] += ds[i] * value;
        }
    }
    cross[0] = tangent_r[1] * tangent_s[2] -
               tangent_r[2] * tangent_s[1];
    cross[1] = tangent_r[2] * tangent_s[0] -
               tangent_r[0] * tangent_s[2];
    cross[2] = tangent_r[0] * tangent_s[1] -
               tangent_r[1] * tangent_s[0];
    dm = contact_norm3(cross);
    if (!(dm > 0.0) || !isfinite(dm)) {
        ccx_error_set(error, CCX_ERR_MODEL, 0,
                      "接触从节点零面积且主面局部 Jacobian 退化");
        return error->code;
    }
    *area = (projection->master_node_count == 3) ? 0.5 * dm : 4.0 * dm;
    return CCX_OK;
}
