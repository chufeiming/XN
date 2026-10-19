/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   StockQuery.cpp
 *  模块:   setup（L5 工艺建模） / stockquery（残料模型查询接口）
 *  职责:   残料模型的创建、统计与只读查询面 / 写入面
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **残料模型在本实现里是什么**：一个**逐列高度场**——把毛坯的全局包围盒
 *      切成 `nx × ny` 列，每列记着"当前材料顶面 `topZ`"与"已加工基准面
 *      `floorZ`"，外加一个"该列被切过没有"的标记。契约里的
 *      `XnStockProbe.topZ` / `floorZ` / `capThk` **本来就是列语义**
 *      （`XN/Setup/StockQuery.h:106-108`），本实现与之逐项对齐。
 *      《06 篇》§4.3 提的**分层体素 + RLE** 是存储层的优化（"内部结构尚未
 *      冻结，待 20 篇立项"），本实现不冒充那份未冻结的契约。
 *
 *      **内部表示怎么挂上去**：公共头只冻结了摘要字段
 *      （`XnStockModel` 的 8 个字段），没有放内部数据的指针。故本实现用
 *      **"首成员 + 魔数"** 的经典手法：内部结构以 `XnStockModel` 为**首成员**，
 *      对外交出 `&internal.head`，查询侧再取回首成员还原。魔数用于识别
 *      "这是本实现创建的模型"，避免把调用方自造的摘要当成模型解读。
 *
 *      **只依赖毛坯的解析包围盒**：盒（`XN_STOCK_BLOCK`）与棒
 *      （`XN_STOCK_CYLINDER`）的包围盒可解析求出 ⇒ **不依赖几何内核**，
 *      残料模型可建、列高度场可算。实体/网格毛坯的包围盒须 XK 的包围盒查询
 *      ⇒ 降级 `XN_NOT_IMPLEMENTED`（诚实桩，不臆造包围盒）。
 *
 *      **诚实桩清单**（本工程以 `-DXN_WITH_XK=OFF` 构建）：
 *        ① `XnStockModel_Create`（实体/网格/无毛坯三种毛坯）：缺 **XK 的
 *           包围盒查询**（盒与棒已真实实现）。
 *        ② `XnStockQuery_Corner`：角区判据里的"最小口袋半径"与"前一刀未到"
 *           属**边界曲线**那半边表示（06 篇 §4.2），逐列高度场给不出。
 *        ③ `XnStockQuery_Reach`：要把不可达报告的每条记录落到具体列上，须
 *           "面 → 列"的几何映射（XK 侧）。
 *        ④ `XnStockQuery_WallDist`：壁面距离走边界曲线那半边表示。
 *        ⑤ `XnStockQuery_Boundary`：壁面曲线集合本身。
 *        ⑥ `XnStockQuery_LayerContour`：分层体素 + RLE（内部结构未冻结）。
 *      **不受降级影响**：`XnStockQuery_Source` / `_IsAuthoritative` / `_Info`、
 *      `XnStockQuery_Probe` / `_TopZ` / `_Thickness` / `_Machined` /
 *      `_FaceMachined` / `_Region`、`XnStockModel_Create`（盒/棒）、
 *      `XnStockModel_Stats`、`XnStockModel_SetSource` /
 *      `_MarkMachinedFace` / `_MarkMachinedColumn` / `_TrimColumn`。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *
 *      ① **残料模型的内部结构未冻结**：现象——`XN/Setup/Setup.h:133-144` 的
 *         `XnStockModel` 只有摘要字段，**没有任何放内部数据的指针**；而
 *         `XN/Setup/StockQuery.h` 的十四个查询入口都要读内部数据。
 *         依据——《06 篇》§4.3 明写"已冻结的 `XnStockModel` 只有 6 个统计字段，
 *         是 Stats 出参，**内部结构尚未冻结** —— 以下为本文提议，待 20 篇立项"；
 *         《06 篇》§7 缺口 L5-c 同款登记。
 *         处置——本实现取**实现私有**的内部布局（首成员 + 魔数），**不进
 *         公共头、不承诺 ABI**；公共头的摘要字段含义不变。
 *         待裁——20 篇立项时冻结内部视图（届时应把 `nx/ny/nLayer/cellXY/
 *         layerDZ` 之外的字段一并冻结）。
 *
 *      ② **"新模型从哪来"与"来源声明"的先后**：现象——`XnStockModel_Create`
 *         没有来源形参，而 `XnStockModel_SetSource` 明写"当模型当前已是预测
 *         来源而 `src` 要求权威时**拒绝**切换"（`XN/Setup/StockQuery.h:455-461`）。
 *         若新建模型一律标成"预测"，则**权威模型永远产生不出来**，写入口
 *         `MarkMachined*` 将恒返 `XN_BAD_PARAM`，整条权威更新路径不可达。
 *         处置——本实现让**新建模型处于"来源未指定"**（`source =
 *         `XN_STOCKSRC_NONE`，`predicted = 0`），由调用方**显式声明**来源；
 *         这与契约的"调用方须从毛坯重建模型后再做权威更新"（同上）自洽，
 *         且满足本头不变量"`source == XN_STOCKSRC_PREDICTED` 当且仅当
 *         `predicted != 0`"（NONE 与预测互斥，二者皆假，成立）。
 *         待裁——是否给 `XnStockModel_Create` 增加来源形参（需解冻公共头）。
 *
 *      ③ **口袋半径只有下界**：现象——`XnStockProbe.minPocketR` 记"该处刀具
 *         可达的最小口袋半径"（`XN/Setup/StockQuery.h:109`），而精确的最小
 *         内切圆半径属**边界曲线**那半边表示（06 篇 §4.2）。
 *         处置——本实现给出**逐列高度场可算的下界估计**（到最近"高出本列"
 *         的材料的水平距离，误差量级 `cellXY`），并在注释中标明是估计。
 *         待裁——边界曲线那半边落地后，改为取精确值。
 *
 *      ④ **毛坯坐标系的原点约定未规定**：现象——`XnStock.frame` 给的是原点
 *         与三轴，但**原点在毛坯的哪个位置**（底面中心？几何中心？）契约没说。
 *         处置——本实现取工程常见约定：**原点在底面中心，局部 Z 取 `[0, h]`**；
 *         并**要求三轴为单位正交右手系**（否则 `XN_BAD_PARAM`）——**零帧不被
 *         当作单位系**（不静默修正）。
 *         待裁——毛坯坐标系的原点约定是否应进契约。
 *
 *      ⑤ **查询面无分区通道**：`XnStockQuery_*` 一律**没有 `part` 形参**
 *         （残料模型不是分区实体，是 Arena 里的借用视图），故 `geomSet` 的
 *         存活校验**无处落地**（无分区对象可查）。
 *         处置——面限定类入口（`Region` 的 `face >= 0`、`FaceMachined`）不谎称
 *         校验过句柄；`Region` 的面限定分支直接降级（见下）。
 *         待裁——残料模型是否应挂到分区实体表上以获得句柄校验能力。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、geomprep/stock
 *          （毛坯自洽性校验）、setup/setup（`XnStockModel` 摘要类型）、
 *          setup/stockquery（本层公共头）
 *  导出:   XnStockModel_Create、XnStockModel_Stats、XnStockQuery_Source、
 *          XnStockQuery_IsAuthoritative、XnStockQuery_Info、
 *          XnStockQuery_Probe、XnStockQuery_TopZ、XnStockQuery_Thickness、
 *          XnStockQuery_Machined、XnStockQuery_FaceMachined、
 *          XnStockQuery_Region、XnStockQuery_Corner、XnStockQuery_Reach、
 *          XnStockQuery_WallDist、XnStockQuery_Boundary、
 *          XnStockQuery_LayerContour、XnStockModel_SetSource、
 *          XnStockModel_MarkMachinedFace、XnStockModel_MarkMachinedColumn、
 *          XnStockModel_TrimColumn
 *  不变量: 同一残料状态必给出同一答案（列遍历按索引升序、体积按列序累加）；
 *          `source == XN_STOCKSRC_PREDICTED` 当且仅当 `predicted != 0`；
 *          除 `XN_OVERFLOW` 外，一切失败**不写**出参；残料推进单调（回填拒绝）
 *  线程:   partition-confined（残料模型是 Arena 借用视图，随调用方 Arena 存活）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W20d 实现组：逐列高度场完整实现，六个依赖
 *                    边界曲线 / 分层体素 / XK 包围盒的入口按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#include "XN/GeomPrep/Stock.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"

#include <math.h>

namespace {

/// 残料模型的 XY 网格边长（mm）——《06 篇》§4.4 的工程下限（0.25mm，防细特征丢失）
constexpr double kCellXY = 0.25;

/// 面标记表容量（固定容量；超出报 `XN_OVERFLOW`，不做静默丢弃）
constexpr int32_t kMaxFaceMarks = 256;

/// 内部模型的魔数（识别"本实现创建的残料模型"）
constexpr int32_t kModelMagic = 0x584E4D31;

/// 自由空间半径的射线步进上限（步；超出即以步长下界收口）
constexpr int32_t kMaxRaySteps = 64;

/// 坐标系单位性与正交性的判定容差（无量纲）
constexpr double kFrameTol = 1.0e-3;

/// 残料列（逐列高度场的最小单元）
struct XnStockColumn {
    double  topZ;      ///< 该列当前材料顶面高度（工件系 Z，mm）
    double  floorZ;    ///< 该列已加工基准面高度（工件系 Z，mm）
    int32_t machined;  ///< 非 0 = 该列被前序工序切削过
};

/// 面标记条目（面级已加工标记）
struct XnFaceMark {
    XnHandle geomSet;  ///< 几何集句柄
    int32_t  face;     ///< 几何集内面下标
    int32_t  used;     ///< 非 0 = 本条目有效
};

/// 残料模型的内部表示（**实现私有**，不进公共头、不承诺 ABI）
struct XnStockModelInternal {
    XnStockModel  head;                        ///< 公共摘要（**首成员** ⇒ 指针可互换）
    int32_t       magic;                       ///< 内部魔数（识别用）
    int32_t       nx;                          ///< XY 网格列数（X 方向）
    int32_t       ny;                          ///< XY 网格列数（Y 方向）
    int32_t       nFaceMark;                   ///< 已用面标记条目数
    double        cellXY;                      ///< XY 网格边长（mm）
    XnStockColumn* col;                        ///< 列数组（长度 nx*ny）
    XnFaceMark    faceMark[kMaxFaceMarks];     ///< 面标记表
};

/// 取内部表示（**只对本实现创建的模型有效**）
const XnStockModelInternal* internalOf(const XnStockModel* model)
{
    return reinterpret_cast<const XnStockModelInternal*>(model);
}

/// 取内部表示（可写）
XnStockModelInternal* internalOf(XnStockModel* model)
{
    return reinterpret_cast<XnStockModelInternal*>(model);
}

/// 校验"这是一个本实现创建的残料模型"，并交出内部表示
///
/// @note 公共头只冻结了摘要字段（内部结构未冻结，见文件头缺口 ①），故内部
///       数据靠"首成员 + 魔数"识别：魔数不匹配 ⇒ 判为非法参数，而不是把
///       调用方自造的摘要当成模型解读。
XnStatus checkModel(const XnStockModel* model, const XnStockModelInternal** out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (model->structSize != static_cast<int32_t>(sizeof(XnStockModel))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;                    // 不是本实现创建的模型
    }
    *out = internal;
    return XN_OK;
}

/// 判定坐标系是否为**单位正交右手系**（零帧不当作单位系——不静默修正）
bool frameIsUnitOrtho(const XnFrame* frame)
{
    const double zx = frame->z.x * frame->x.x + frame->z.y * frame->x.y +
                      frame->z.z * frame->x.z;
    const double zy = frame->z.x * frame->y.x + frame->z.y * frame->y.y +
                      frame->z.z * frame->y.z;
    const double xy = frame->x.x * frame->y.x + frame->x.y * frame->y.y +
                      frame->x.z * frame->y.z;
    const double lenZ = frame->z.x * frame->z.x + frame->z.y * frame->z.y +
                        frame->z.z * frame->z.z;
    const double lenX = frame->x.x * frame->x.x + frame->x.y * frame->x.y +
                        frame->x.z * frame->x.z;
    const double lenY = frame->y.x * frame->y.x + frame->y.y * frame->y.y +
                        frame->y.z * frame->y.z;
    return std::fabs(lenZ - 1.0) <= kFrameTol &&
           std::fabs(lenX - 1.0) <= kFrameTol &&
           std::fabs(lenY - 1.0) <= kFrameTol &&
           std::fabs(zx) <= kFrameTol &&
           std::fabs(zy) <= kFrameTol &&
           std::fabs(xy) <= kFrameTol;
}

/// 毛坯的**全局**包围盒（解析体毛坯：盒与棒）
///
/// @note 局部约定：原点在**底面中心**，局部 Z 取 `[0, h]`（文件头缺口 ④）。
/// @note 棒料取其外接盒（旋转后的 AABB）——高度场本就是盒近似，此处不另做
///       圆截面裁剪（那会把"面积随高度变化"的语义塞进轴对齐列里）。
XnStatus stockGlobalBox(const XnStock* stock, XnVec3* bbMin, XnVec3* bbMax)
{
    if (stock == nullptr || bbMin == nullptr || bbMax == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!frameIsUnitOrtho(&stock->frame)) {
        return XN_BAD_PARAM;                    // 坐标系非法（不静默修正）
    }
    double lx0 = 0.0;
    double lx1 = 0.0;
    double ly0 = 0.0;
    double ly1 = 0.0;
    if (stock->type == XN_STOCK_BLOCK) {
        lx0 = -stock->size.x * 0.5;
        lx1 = stock->size.x * 0.5;
        ly0 = -stock->size.y * 0.5;
        ly1 = stock->size.y * 0.5;
    } else {
        const double radius = stock->size.x * 0.5;
        lx0 = -radius;
        lx1 = radius;
        ly0 = -radius;
        ly1 = radius;
    }
    const double lz0 = 0.0;
    const double lz1 = stock->size.z;
    double gx0 = 0.0;
    double gx1 = 0.0;
    double gy0 = 0.0;
    double gy1 = 0.0;
    double gz0 = 0.0;
    double gz1 = 0.0;
    for (int32_t c = 0; c < 8; ++c) {
        const double lx = ((c & 1) != 0) ? lx1 : lx0;
        const double ly = ((c & 2) != 0) ? ly1 : ly0;
        const double lz = ((c & 4) != 0) ? lz1 : lz0;
        const double gx = stock->frame.origin.x + lx * stock->frame.x.x +
                          ly * stock->frame.y.x + lz * stock->frame.z.x;
        const double gy = stock->frame.origin.y + lx * stock->frame.x.y +
                          ly * stock->frame.y.y + lz * stock->frame.z.y;
        const double gz = stock->frame.origin.z + lx * stock->frame.x.z +
                          ly * stock->frame.y.z + lz * stock->frame.z.z;
        if (c == 0) {
            gx0 = gx;
            gx1 = gx;
            gy0 = gy;
            gy1 = gy;
            gz0 = gz;
            gz1 = gz;
        } else {
            if (gx < gx0) { gx0 = gx; }
            if (gx > gx1) { gx1 = gx; }
            if (gy < gy0) { gy0 = gy; }
            if (gy > gy1) { gy1 = gy; }
            if (gz < gz0) { gz0 = gz; }
            if (gz > gz1) { gz1 = gz; }
        }
    }
    bbMin->x = gx0;
    bbMin->y = gy0;
    bbMin->z = gz0;
    bbMax->x = gx1;
    bbMax->y = gy1;
    bbMax->z = gz1;
    return XN_OK;
}

/// 自由空间半径下界（mm）：到最近"高出本列"的材料的水平距离
///
/// @note **这是估计，不是精确的最小内切圆半径**——后者属边界曲线那半边
///       表示（文件头缺口 ③）。误差量级为一个 `cellXY`。
double freeRadiusLowerBound(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    static const int32_t kDi[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int32_t kDj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double top = m->col[static_cast<int64_t>(j) *
                              static_cast<int64_t>(m->nx) +
                          static_cast<int64_t>(i)].topZ;
    double best = kMaxRaySteps * m->cellXY;
    for (int32_t d = 0; d < 8; ++d) {
        int32_t steps = 1;
        for (;;) {
            const int32_t ii = i + kDi[d] * steps;
            const int32_t jj = j + kDj[d] * steps;
            if (ii < 0 || jj < 0 || ii >= m->nx || jj >= m->ny) {
                // 出了模型：自由空间至少延伸到模型边界（取下界）
                const double reach = static_cast<double>(steps) * m->cellXY;
                if (reach < best) { best = reach; }
                break;
            }
            const double neighbour = m->col[static_cast<int64_t>(jj) *
                                            static_cast<int64_t>(m->nx) +
                                        static_cast<int64_t>(ii)].topZ;
            if (neighbour > top) {
                const double reach = (static_cast<double>(steps) - 0.5) * m->cellXY;
                if (reach < best) { best = reach; }
                break;
            }
            ++steps;
            if (steps > kMaxRaySteps) {
                const double reach = static_cast<double>(steps) * m->cellXY;
                if (reach < best) { best = reach; }
                break;
            }
        }
    }
    return best;
}

/// 全局点 → 列下标；点在模型外时返回 0
bool locateColumn(const XnStockModelInternal* m, double x, double y,
                  int32_t* outI, int32_t* outJ)
{
    const int32_t i = static_cast<int32_t>(std::floor((x - m->head.bbMin.x) /
                                                       m->cellXY));
    const int32_t j = static_cast<int32_t>(std::floor((y - m->head.bbMin.y) /
                                                       m->cellXY));
    if (i < 0 || j < 0 || i >= m->nx || j >= m->ny) {
        return false;
    }
    *outI = i;
    *outJ = j;
    return true;
}

/// 取列指针（**调用方须已确认下标在界内**）
XnStockColumn* columnAt(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    return &m->col[static_cast<int64_t>(j) * static_cast<int64_t>(m->nx) +
                   static_cast<int64_t>(i)];
}

/// 模型的初始材料体积（mm³；高度场盒近似）
double initialVolume(const XnStockModelInternal* m)
{
    const double height = m->head.bbMax.z - m->head.bbMin.z;
    const double cellArea = m->cellXY * m->cellXY;
    return static_cast<double>(m->nx) * static_cast<double>(m->ny) *
           cellArea * height;
}

/// 判定来源是否**权威**（仿真权威或实测）
///
/// @note 契约的 `@note` 说"等价于「`source != XN_STOCKSRC_PREDICTED`」"，
///       而 `@param` 说"非 0 = 权威：仿真权威或实测"。两者在"来源未指定"
///       （`XN_STOCKSRC_NONE`）这一态上不一致：本实现取后者（**未声明来源
///       不等于权威**），否则一个还没声明来源的模型会被判成"权威残料"。
///       见文件头缺口 ②。
bool sourceIsAuthoritative(XnStockSource src)
{
    return src == XN_STOCKSRC_SIMULATED || src == XN_STOCKSRC_MEASURED;
}

/// 取模型的来源字段
///
/// @note 公共头里 `XnStockModel.source` 的**类型是 `int32_t`**（取值域见
///       `XnStockSource`），不是枚举本身 ⇒ 此处做一次显式转换。
XnStockSource sourceOf(const XnStockModel* model)
{
    return static_cast<XnStockSource>(model->source);
}

}  // namespace

// ── 创建残料模型（由毛坯初始化）────────────────────────────────────────────
//
// **盒与棒是真实实现**：解析包围盒 → `nx × ny` 列高度场 → 列的初始状态为
// "未加工"（`topZ = bbMax.z`，`floorZ = bbMin.z`）。
// **实体/网格/无毛坯降级**：它们的包围盒须 XK 的包围盒查询（"无毛坯"还要从
// 零件几何反推，06 篇 §2.1）⇒ `XN_NOT_IMPLEMENTED`。
//
// **新模型处于"来源未指定"**（`source = XN_STOCKSRC_NONE`，`predicted = 0`）：
// 调用方随后用 `XnStockModel_SetSource` 显式声明来源——这是"重建后做权威
// 更新"能走通的前提，见文件头缺口 ②。
XnStatus XnStockModel_Create(int32_t part, const XnStock* stock, XnArena* arena,
                             XnStockModel** out)
{
    if (part < 0 || stock == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPrepFault fault = XN_PREPFAULT_OK;
    const XnStatus stStock = XnStock_Validate(stock, &fault);
    if (stStock != XN_OK) {
        return stStock;                           // XN_PREP_FAULT
    }
    if (stock->type != XN_STOCK_BLOCK && stock->type != XN_STOCK_CYLINDER) {
        return XN_NOT_IMPLEMENTED;               // 缺 XK 的包围盒查询
    }
    XnVec3 bbMin;
    XnVec3 bbMax;
    const XnStatus stBox = stockGlobalBox(stock, &bbMin, &bbMax);
    if (stBox != XN_OK) {
        return stBox;                             // 坐标系非法
    }
    const double dx = bbMax.x - bbMin.x;
    const double dy = bbMax.y - bbMin.y;
    const double dz = bbMax.z - bbMin.z;
    if (!(dx > 0.0) || !(dy > 0.0) || !(dz > 0.0)) {
        return XN_BAD_PARAM;                      // 包围盒退化
    }
    const int64_t nx = static_cast<int64_t>(std::ceil(dx / kCellXY));
    const int64_t ny = static_cast<int64_t>(std::ceil(dy / kCellXY));
    if (nx < 1 || ny < 1) {
        return XN_BAD_PARAM;
    }
    const int64_t nCol = nx * ny;                 // 溢出检查在下方显式做
    if (nx > 0 && nCol / nx != ny) {
        return XN_OOM;                             // 列数乘法溢出
    }
    XnStockModelInternal* model = nullptr;
    const XnStatus stModel = XN_ARENA_NEW(arena, XnStockModelInternal, 1, &model);
    if (stModel != XN_OK) {
        return stModel;                           // XN_OOM（配额不足）
    }
    XnStockColumn* cols = nullptr;
    const XnStatus stCols = XN_ARENA_NEW(arena, XnStockColumn, nCol, &cols);
    if (stCols != XN_OK) {
        return stCols;                            // XN_OOM（体素量超出配额）
    }
    model->magic = kModelMagic;
    model->nx = static_cast<int32_t>(nx);
    model->ny = static_cast<int32_t>(ny);
    model->nFaceMark = 0;
    model->cellXY = kCellXY;
    model->col = cols;
    model->head.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    model->head.predicted = 0;                   // 来源未指定 ⇒ 非预测
    model->head.nOps = 0;
    model->head.bbMin = bbMin;
    model->head.bbMax = bbMax;
    model->head.source = static_cast<int32_t>(XN_STOCKSRC_NONE);        // 待调用方声明
    // 初始化列：未加工 ⇒ 顶面在毛坯顶、基准面在毛坯底
    for (int64_t k = 0; k < nCol; ++k) {
        cols[k].topZ = bbMax.z;
        cols[k].floorZ = bbMin.z;
        cols[k].machined = 0;
    }
    model->head.residualVol = initialVolume(model);
    model->head.removedVol = 0.0;
    *out = &model->head;
    return XN_OK;
}

// ── 汇总残料模型统计 ───────────────────────────────────────────────────────
//
// 《06 篇》§4.3 的定位：`XnStockModel` **就是**统计出参（"已冻结的
// `XnStockModel` 只有统计字段，是 Stats 出参"），故本入口原样回报并补齐
// `structSize`。体积量在写入面（`TrimColumn`）时**增量维护**，故这里回报的
// 值与模型内部恒一致。
XnStatus XnStockModel_Stats(const XnStockModel* model, XnStockModel* stats)
{
    if (model == nullptr || stats == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stats->structSize != static_cast<int32_t>(sizeof(XnStockModel))) {
        return XN_BAD_PARAM;
    }
    *stats = *model;
    stats->structSize = static_cast<int32_t>(sizeof(XnStockModel));
    return XN_OK;
}

// ── 查残料模型的来源三态 ───────────────────────────────────────────────────
//
// `XN_STOCKSRC_NONE` 是哨兵（"来源未指定"），**不会被写出**：模型尚未声明
// 来源时本入口不回答来源（`XN_BAD_PARAM`），而不是把哨兵当成答案。
// **rev3（2026-10-20，负责人裁决 D-48）——本入口**如实读出**当前来源，包括
// "来源未指定"（`XN_STOCKSRC_NONE`）**。
//
// **rev2 的做法是错的**：它对 `XN_STOCKSRC_NONE` 返回 `XN_BAD_PARAM`（"哨兵不
// 作为答案"）。但 `XnStockModel_Create` 产出的模型**正是**该状态（"待调用方
// 声明来源"）⇒ **新建模型永远读不出自己的来源**。而 D-44 改判后的
// `XnProbe_ApplyMeasured` 的来源闸门正是靠本入口判"是不是 `XN_STOCKSRC_PREDICTED`"
// ⇒ 闸门对**任何新建模型**都恒失败 ⇒ 实测回写**恒不可用**（入口从"恒
// `XN_NOT_IMPLEMENTED`"变成"恒 `XN_BAD_PARAM`"——把一个明白的诚实桩换成隐蔽的
// 失败，**这比原桩更坏**）。
//
// **裁决依据**：`StockQuery.h` 的 `XnStockQuery_Source` 的 `@retval` **只列"空指
// 针"**为失败原因，**并未规定"来源为 NONE 时报错"** ⇒ 那是实现自加的规则，
// 而它与 `XnStockModel_Create` 的"新模型处于来源未指定"**直接冲突**。
//
// **"拒绝 NONE"的纪律不变，但落在写入面**：`XN_STOCKSRC_NONE` 作为**输入声明**
// 仍被拒绝（`XnStockModel_SetSource` 明写"不得为 `XN_STOCKSRC_NONE`"）——
// **不接受 NONE 作为声明**与**读不出 NONE 状态**是两件事，前者管住写入，后者
// 不该让读取失败。
XnStatus XnStockQuery_Source(const XnStockModel* model, XnStockSource* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = sourceOf(model);
    return XN_OK;
}

// ── 判残料是否为权威来源 ───────────────────────────────────────────────────
XnStatus XnStockQuery_IsAuthoritative(const XnStockModel* model, int32_t* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = sourceIsAuthoritative(sourceOf(model)) ? 1 : 0;
    return XN_OK;
}

// ── 读残料模型的能力与来源视图 ─────────────────────────────────────────────
//
// **分辨率字段的诚实说明**：本实现是**逐列高度场**（Z 向连续，无分层量化），
// 故 `nLayer` 与 `layerDZ` 恒为 0——"0 = 不构成分辨率下限"，调用方据此**不会**
// 因厚度窗口而误判"分辨率不足"。`cellXY` 给出 XY 分辨率下限。
XnStatus XnStockQuery_Info(const XnStockModel* model, XnStockModelInfo* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnStockModelInfo))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    out->predicted = model->predicted;
    out->nOps = model->nOps;
    out->nx = internal->nx;
    out->ny = internal->ny;
    out->nLayer = 0;                              // 逐列模型无分层量化
    out->cellXY = internal->cellXY;
    out->layerDZ = 0.0;                          // Z 向连续 ⇒ 无下限
    out->source = sourceOf(model);
    out->bbMin = model->bbMin;
    out->bbMax = model->bbMax;
    return XN_OK;
}

// ── 残料点查询 ─────────────────────────────────────────────────────────────
//
// **"此处无残料"是正常结果**：返回 `XN_OK` 且 `hasResidual == 0`、**
// `capThk == 0`；它与"查询失败"（返回错误码）是两回事。
// **`machined` 的三态**：预测来源的模型**不携带**该信息 ⇒ `XN_MACHINED_NA`，
// 调用方不得据此推断"已加工"或"未加工"。
XnStatus XnStockQuery_Probe(const XnStockModel* model, double x, double y,
                             XnStockProbe* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnStockProbe))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    out->machined = XN_MACHINED_NA;
    out->minPocketR = 0.0;
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        // 模型之外：没有材料，也没有列
        out->hasResidual = 0;
        out->topZ = model->bbMin.z;
        out->floorZ = model->bbMin.z;
        out->capThk = 0.0;
        if (sourceOf(model) != XN_STOCKSRC_PREDICTED) {
            out->machined = XN_MACHINED_NO;
        }
        return XN_OK;
    }
    const XnStockColumn* col = columnAt(internal, i, j);
    const double capThk = col->topZ - col->floorZ;
    out->hasResidual = (capThk > 0.0) ? 1 : 0;
    out->topZ = col->topZ;
    out->floorZ = col->floorZ;
    out->capThk = capThk;
    out->minPocketR = freeRadiusLowerBound(internal, i, j);
    if (sourceOf(model) != XN_STOCKSRC_PREDICTED) {
        out->machined = (col->machined != 0) ? XN_MACHINED_YES : XN_MACHINED_NO;
    }
    return XN_OK;
}

// ── 查某列的残料柱顶高度 ───────────────────────────────────────────────────
//
// **无残料不是失败**：该列无余料时返回 `XN_OK`，`out` 为该列的基准面高度
// （即残料帽厚度为 0）。
XnStatus XnStockQuery_TopZ(const XnStockModel* model, double x, double y,
                            double* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = model->bbMin.z;                    // 模型之外 ⇒ 无材料
        return XN_OK;
    }
    *out = columnAt(internal, i, j)->topZ;
    return XN_OK;
}

// ── 查某点处的连续材料厚度（自 z 向上量测）─────────────────────────────────
//
// 量测方向恒为 **+Z**：自 `z` 起材料连续存在的那一段高度。
XnStatus XnStockQuery_Thickness(const XnStockModel* model, double x, double y,
                                 double z, double* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = 0.0;                               // 模型之外无材料
        return XN_OK;
    }
    const XnStockColumn* col = columnAt(internal, i, j);
    const double thk = col->topZ - z;
    *out = (thk > 0.0) ? thk : 0.0;
    return XN_OK;
}

// ── 查某列的已加工面标记（列级三态）────────────────────────────────────────
//
// 预测来源的模型**不携带**该信息 ⇒ `XN_MACHINED_NA`。
XnStatus XnStockQuery_Machined(const XnStockModel* model, double x, double y,
                               XnMachinedState* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        *out = XN_MACHINED_NA;
        return XN_OK;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = XN_MACHINED_NO;                    // 模型之外从未被切削
        return XN_OK;
    }
    *out = (columnAt(internal, i, j)->machined != 0) ? XN_MACHINED_YES
                                                      : XN_MACHINED_NO;
    return XN_OK;
}

// ── 查某面是否已被前序工序加工过（面级三态）────────────────────────────────
//
// 面级标记由**面标记表**承载（`MarkMachinedFace` 写入）：面 → 列的聚合
// 需要"面覆盖哪些列"的几何映射（XK 侧），本实现给不出，故只记面级事实。
//
// **这是过切防线的面级入口**：清根只应在 `XN_MACHINED_YES` 的面上动刀；
// 返回 `XN_MACHINED_NA`（预测来源）时，正确处置是**拒绝**在该面生成刀路。
XnStatus XnStockQuery_FaceMachined(const XnStockModel* model, XnHandle geomSet,
                                    int32_t face, XnMachinedState* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (face < 0) {
        return XN_BAD_PARAM;                      // 面下标越界
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    for (int32_t k = 0; k < internal->nFaceMark; ++k) {
        if (internal->faceMark[k].used != 0 &&
            internal->faceMark[k].geomSet == geomSet &&
            internal->faceMark[k].face == face) {
            *out = XN_MACHINED_YES;
            return XN_OK;
        }
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        *out = XN_MACHINED_NA;
        return XN_OK;
    }
    *out = XN_MACHINED_NO;
    return XN_OK;
}

// ── 区域残料查询（盒域 → 是否有残、厚度区间、残料体积）─────────────────────
//
// **采样口径**：取**列中心**落在盒域内的列（确定性、与遍历顺序无关）。
// 厚度统计取**残料帽厚度**（基准是该列的已加工面），与清根的厚度窗口语义
// 一致，可直接与 `tMin` / `tMax` 比较。
//
// **面限定分支降级**：`region->face >= 0` 时要按面限定，而"面 → 列"的几何
// 映射本实现给不出 ⇒ 降级 `XN_NOT_IMPLEMENTED`（**不谎称**已按面过滤）。
XnStatus XnStockQuery_Region(const XnStockModel* model,
                              const XnStockRegion* region, XnStockRegionStat* stat)
{
    if (model == nullptr || region == nullptr || stat == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stat->structSize != static_cast<int32_t>(sizeof(XnStockRegionStat))) {
        return XN_BAD_PARAM;
    }
    if (region->face >= 0) {
        return XN_NOT_IMPLEMENTED;               // 缺"面 → 列"的几何映射
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    stat->structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    stat->hasResidual = 0;
    stat->nMachined = 0;
    stat->nSampled = 0;
    stat->thkMin = 0.0;
    stat->thkMax = 0.0;
    stat->thkAvg = 0.0;
    stat->residualVol = 0.0;
    double sum = 0.0;
    double thkMin = 0.0;
    double thkMax = 0.0;
    int32_t nSampled = 0;
    int32_t nMachined = 0;
    int32_t hasResidual = 0;
    double residualVol = 0.0;
    const double cellArea = internal->cellXY * internal->cellXY;
    for (int32_t j = 0; j < internal->ny; ++j) {
        const double cy = model->bbMin.y +
                          (static_cast<double>(j) + 0.5) * internal->cellXY;
        if (cy < region->bbMin.y || cy > region->bbMax.y) {
            continue;
        }
        for (int32_t i = 0; i < internal->nx; ++i) {
            const double cx = model->bbMin.x +
                              (static_cast<double>(i) + 0.5) * internal->cellXY;
            if (cx < region->bbMin.x || cx > region->bbMax.x) {
                continue;
            }
            const XnStockColumn* col = columnAt(internal, i, j);
            const double thk = col->topZ - col->floorZ;
            ++nSampled;
            if (col->machined != 0) {
                ++nMachined;
            }
            if (thk > 0.0) {
                hasResidual = 1;
                residualVol += thk * cellArea;
                if (nSampled == 1 || thk < thkMin) {
                    thkMin = thk;
                }
                if (thk > thkMax) {
                    thkMax = thk;
                }
                sum += thk;
            }
        }
    }
    stat->hasResidual = hasResidual;
    stat->nMachined = nMachined;
    stat->nSampled = nSampled;
    stat->thkMin = (hasResidual != 0) ? thkMin : 0.0;
    stat->thkMax = (hasResidual != 0) ? thkMax : 0.0;
    stat->thkAvg = (hasResidual != 0 && nSampled > 0) ? (sum / nSampled) : 0.0;
    stat->residualVol = residualVol;
    return XN_OK;
}

// ── 提取"前一刀未到"的角区（两段式）────────────────────────────────────────
//
// **降级点**：角区判据是三者同时成立——残料帽厚度落在 `[tMin, tMax]`、最小
// 口袋半径小于阈值、且口袋半径小于 `prevToolR`（前一刀进不去）。后两条要
// **精确**的内切圆半径，属**边界曲线**那半边表示（06 篇 §4.2），逐列高度场
// 只给得出下界估计（见文件头缺口 ③）——用下界去判"前一刀进不去"会**误判**
// （把其实进得去的地方当成角区），那正是过切的来源。故本入口整体降级。
//
// 接上边界曲线后要做的事：按列高度场筛出厚度落在窗口内的列 → 对每列求精确
// 最小内切圆半径 → 半径小于 `minPocketR` 且小于 `prevToolR` 的列聚成角区 →
// 按面归属输出 `XnStockCorner`（代表点 / 外法向 / 面积）。
XnStatus XnStockQuery_Corner(const XnStockModel* model,
                              const XnStockCornerQuery* query, XnStockCorner* buf,
                              int32_t cap, int32_t* n)
{
    if (model == nullptr || query == nullptr || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    if (query->tMin > query->tMax) {
        return XN_BAD_PARAM;
    }
    (void)query;
    (void)buf;
    return XN_NOT_IMPLEMENTED;                   // 缺边界曲线那半边表示
}

// ── 角区可达性判定（按刀具半径重算）────────────────────────────────────────
//
// **降级点**：要逐条重算不可达报告里的每个特征，须"特征 → 列"的几何映射
// （不可达特征带面下标与位置），本实现给不出 ⇒ 降级。
//
// 接上 XK 后要做的事：按 `toolR` 逐条重算特征的内切圆半径 ⇒ `reachable`；
// 半径达标但厚度落在 `[tMin, tMax]` 的特征才是清根目标（资格判定另由
// `XnStockQuery_FaceMachined` 承担）。
XnStatus XnStockQuery_Reach(const XnStockModel* model,
                             const XnStockReachQuery* query, XnStockReach* buf,
                             int32_t cap, int32_t* n)
{
    if (model == nullptr || query == nullptr || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    (void)query;
    (void)buf;
    return XN_NOT_IMPLEMENTED;                   // 缺"特征 → 列"的几何映射
}

// ── 查残料壁面到某点的距离（沿给定方向）────────────────────────────────────
//
// **降级点**：壁面距离走**边界曲线**那半边表示（06 篇 §4.2），逐列高度场
// 只知道"每列的顶面在哪"，不知道"壁面在哪" ⇒ 降级。
XnStatus XnStockQuery_WallDist(const XnStockModel* model, const XnVec3* p,
                                const XnVec3* dir, double* out)
{
    if (model == nullptr || p == nullptr || dir == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const double len = dir->x * dir->x + dir->y * dir->y + dir->z * dir->z;
    if (std::fabs(len - 1.0) > kFrameTol) {
        return XN_BAD_PARAM;                      // 方向必须为单位向量
    }
    return XN_NOT_IMPLEMENTED;                   // 缺边界曲线那半边表示
}

// ── 取残料的壁面曲线集合（借用视图）─────────────────────────────────────────
//
// **降级点**：壁面曲线是**边界曲线**那半边表示的产物，本实现只有高度场那
// 半边 ⇒ 降级（不返回空集合冒充"没有壁面"——那会让侧铣余量核算失去依据）。
//
// **契约缺口**：`XN/Setup/StockQuery.h:420` 要求"`out->structSize` 须为
// `sizeof(XnStockBoundary)`"，但 `XnStockBoundary`（同头 183-190 行）**并无
// `structSize` 字段** ⇒ 该校验**无法实现**（照文档写会编译不过）。
// 处置——不校验（结构体没有版本字段可校验），并在此登记待裁。
XnStatus XnStockQuery_Boundary(const XnStockModel* model, XnStockBoundary* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    return XN_NOT_IMPLEMENTED;                   // 缺边界曲线那半边表示
}

// ── 取某一层的待加工轮廓（借用视图）─────────────────────────────────────────
//
// **降级点**：分层体素 + RLE 的内部结构**尚未冻结**（06 篇 §4.3 / 缺口
// L5-c），本实现是逐列高度场，**没有"层"这个概念** ⇒ 降级。
//
// **契约缺口**：同 `XnStockQuery_Boundary`——`XN/Setup/StockQuery.h:435` 提到
// 的 `out->structSize` 在 `XnStockBoundary` 里并不存在，故不校验。
XnStatus XnStockQuery_LayerContour(const XnStockModel* model, int32_t layer,
                                    XnStockBoundary* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (layer < 0) {
        return XN_BAD_PARAM;                      // 层号越界
    }
    return XN_NOT_IMPLEMENTED;                   // 缺分层体素那半边表示
}

// ── 声明残料模型的来源（写入面）────────────────────────────────────────────
//
// **纪律的实现**：预测来源的模型**不得**被贴上权威标签；权威来源的模型
// **不得**退回预测（标签必须与内容同生共死）；同一来源的重复声明幂等。
// **"来源未指定"（NONE）可以声明成任何合法来源**——这是"重建后做权威更新"
// 能走通的前提（文件头缺口 ②）。
XnStatus XnStockModel_SetSource(XnStockModel* model, XnStockSource src)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (src == XN_STOCKSRC_NONE) {
        return XN_BAD_PARAM;                      // 哨兵值非法
    }
    if (sourceOf(model) == src) {
        return XN_OK;                             // 幂等
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED && sourceIsAuthoritative(src)) {
        return XN_BAD_PARAM;                      // 不得把预测残料贴权威标签
    }
    if (sourceIsAuthoritative(sourceOf(model)) && src == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 反向切换同样被拒绝
    }
    model->source = static_cast<int32_t>(src);
    model->predicted = (src == XN_STOCKSRC_PREDICTED) ? 1 : 0;
    return XN_OK;
}

// ── 标记某面已被切削（写入面）───────────────────────────────────────────────
//
// **预测来源的模型不得写已加工标记**：预测路径本就不携带该信息，给它补上
// 标记等于伪造权威 ⇒ `XN_BAD_PARAM`。
//
// **幂等**：重复标记同一面不改变结果。**面 → 列的聚合未做**（须"面覆盖哪些
// 列"的几何映射），故面级标记不会自动点亮它覆盖的列。
XnStatus XnStockModel_MarkMachinedFace(XnStockModel* model, XnHandle geomSet,
                                        int32_t face)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (face < 0) {
        return XN_BAD_PARAM;                      // 面下标越界
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;                      // 不是本实现创建的模型
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 预测来源不得写已加工标记
    }
    for (int32_t k = 0; k < internal->nFaceMark; ++k) {
        if (internal->faceMark[k].used != 0 &&
            internal->faceMark[k].geomSet == geomSet &&
            internal->faceMark[k].face == face) {
            return XN_OK;                         // 幂等
        }
    }
    if (internal->nFaceMark >= kMaxFaceMarks) {
        return XN_OVERFLOW;                       // 固定容量表已满（需求数=表容量）
    }
    XnFaceMark* slot = &internal->faceMark[internal->nFaceMark];
    slot->geomSet = geomSet;
    slot->face = face;
    slot->used = 1;
    ++internal->nFaceMark;
    return XN_OK;
}

// ── 标记某列已被切削（写入面）───────────────────────────────────────────────
//
// 与面级标记同纪律：**预测来源的模型不得写已加工标记**。
XnStatus XnStockModel_MarkMachinedColumn(XnStockModel* model, double x, double y)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 预测来源不得写已加工标记
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        return XN_BAD_PARAM;                      // 列坐标越界
    }
    columnAt(internal, i, j)->machined = 1;
    return XN_OK;
}

// ── 残料推进：把某列的材料截到指定高度（写入面）─────────────────────────────
//
// **单调**：推进到更高的高度属于**回填**（残料凭空长回去）⇒ 拒绝；
// 推进到低于该列底面的高度同样拒绝。重复推进到同一高度**幂等**。
//
// 体积同步维护：`residualVol` 减去本次移除的量，`removedVol` 加上同一量
// （按列序累加，保证同一状态同一结果）。
XnStatus XnStockModel_TrimColumn(XnStockModel* model, double x, double y,
                                  double zFloor)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        return XN_BAD_PARAM;                      // 列坐标越界
    }
    XnStockColumn* col = columnAt(internal, i, j);
    if (zFloor < col->floorZ) {
        return XN_BAD_PARAM;                      // 低于该列底面
    }
    if (zFloor > col->topZ) {
        return XN_BAD_PARAM;                      // 回填：高于已推进到的高度
    }
    const double removed = (col->topZ - zFloor) * internal->cellXY *
                           internal->cellXY;
    col->topZ = zFloor;
    col->floorZ = zFloor;
    model->residualVol -= removed;
    model->removedVol += removed;
    if (model->residualVol < 0.0) {
        model->residualVol = 0.0;                // 浮点累计误差的收口（不制造负料）
    }
    return XN_OK;
}
