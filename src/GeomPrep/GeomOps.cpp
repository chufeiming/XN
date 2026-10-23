/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   GeomOps.cpp
 *  模块:   geomprep（L4 几何准备） / geomops（几何运算面实现）
 *  职责:   L4 几何运算面的实现：P1 包围盒（真实几何）+ P2–P8 诚实桩
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本 TU 是几何运算的唯一实现点**（L4 是唯一被授权消费 XK 的层，见
 *      `include/XN/GeomPrep/GeomOps.h` 的说明段）。下游层（L5/L6/L9）**不得**
 *      直接 include XK 头 ⇒ `tools/depscan.py` 的 D010 按层拦截本仓的越界引用。
 *
 *      **确定性初始化（P6）**：XK 的并行档是**进程级全局**（`XkParallel_SetMode`
 *      ⇒ 内核内的原子量），默认 `XK_PARALLEL_ON_DEMAND` ⇒ 完成顺序不可预测 ⇒
 *      会传导成**刀路不可复现**。⇒ 本 TU 在**库装载时**（静态初始化）一次性把
 *      并行档设为 `XK_PARALLEL_OFF`，此后本层任何入口都不再改它。
 *      ⚠️ **反向风险（已登记）**：这是**进程级**开关 ⇒ 影响宿主进程内**其他**
 *      XK 使用者（他们失去并行收益；XK 的分区分块并行本就承诺结果逐位一致，
 *      故只损失吞吐、不损失正确性）。此权衡由负责人裁定并登记在公共头说明段。
 *      ⚠️ **为什么用静态初始化而不是"每次调用都设"**：每次调用都设 ⇒ 与其他
 *      使用者的意图反复互相覆盖（谁最后调用谁赢）⇒ **不可复现**；只设一次 ⇒
 *      全进程一个口径。静态初始化的时机（装载时）早于任何几何调用 ⇒ 顺序可
 *      预测 ⇒ 逐位可复现。
 *
 *      **失败契约（17 篇 §3.1）**：除 `XN_OVERFLOW` 外的一切失败**一律不改写**
 *      调用方出参；本 TU 的诚实桩**只返回状态码**，绝不碰出参 ⇒ 哨兵值原样留存。
 *      `XN_OVERFLOW` 必须写出**需求数**（`*n`）——但本波 P2–P8 尚未实现 ⇒ 无从
 *      知道需求数 ⇒ 诚实返回 `XN_NOT_IMPLEMENTED` 且**不写** `*n`（写 0 会与
 *      "结果为空"混淆）。
 *
 *      **P2–P8 为诚实桩的依据与缺口**：逐条登记在公共头
 *      `include/XN/GeomPrep/GeomOps.h` 的说明段（现象 → 依据 → 处置 → 待裁）。
 *      摘要——① 面度量缺 XK 的逐面**曲率**读口；② 截面轮廓缺求交结果的**闭环
 *      提取**读口；③ 偏置的**自交检测**必须由 XN 侧兜住（XK 的 `XkPoly_Offset`
 *      **无自交检测** ⇒ 属"承重判据"，本波**不返回半成品**）；④ 布尔缺结果
 *      **环/孔归属**的提取读口；⑤ 切扫缺**刀具扫掠体**构造入口；⑥ 点内外
 *      分类缺**点包含**判定入口；⑦ 最近点缺**面级**距离算子读口。
 *      ⇒ **P1 包围盒是本波唯一的真实实现**（XK 的 `XkBody_BBox` 已是真实现，
 *      且 L4 既有代码已在用它 ⇒ 缺的只是**通道**）。
 *
 *      **跨 TU 内部胶水**（同层静态库内共享；**不进公共头**，公共 ABI 不变）：
 *      XnGpResolvePartition / XnGpResolveBody / XnGpMapStatus 定义在
 *      `src/GeomPrep/Prep.cpp`（既有胶水，本 TU 复用 ⇒ **分区号口径、跨区拦截
 *      与状态码映射只有一处真值**）。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Core/{Handle,Status,Thread,XRef}.h、XN/GeomPrep/{GeomOps,GeomSet}.h
 *  导出:   XnGeomOps_AskBodyBox / _AskFaceMetrics / _AskContours /
 *          _OffsetContour / _CombineContours / _CutByToolpath /
 *          _ClassifyPoint / _AskNearest（与公共头逐一对应）
 *  不变量: 除 `XN_OVERFLOW` 外的一切失败不改写调用方出参；诚实桩不碰出参；
 *          P1 的结果逐位取自几何内核，不二次加工
 *  线程:   partition-confined（分区即锁域；须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1  初版（W267：L4 几何运算面 P0 契约冻结）——P1 真实现
 *                    （`XkBody_BBox` 通道打通），P2–P8 诚实桩；L4 装载期一次性
 *                    关闭几何内核的并行档（确定性 P6）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"

#include "XN/GeomPrep/GeomOps.h"
#include "XN/GeomPrep/GeomSet.h"

#include <math.h>
#include <string.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Thread.h"
#include "XK/Topo/Body.h"
#endif  // XN_HAVE_XK

#ifdef XN_HAVE_XK

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水的**声明**（定义在 `src/GeomPrep/Prep.cpp`；同层静态库内共享）
// ═══════════════════════════════════════════════════════════════════════════
//
// ⚠️ **必须在文件作用域（不得放进匿名命名空间）**：匿名命名空间给的是
//    **内部链接** ⇒ 本 TU 的声明会与 Prep.cpp 里的**外部链接**定义**配不上**
//    ⇒ 链接期报 "declared `static` but never defined"（XK=ON 构型实测）。
//    `src/GeomPrep/Stock.cpp` 的同名胶水正是这么写的（同向先例）。
//
// ⚠️ **为什么复用既有胶水而不另写一份**：分区号口径、跨区拦截与状态码映射
//    必须**只有一处真值** ⇒ 本 TU 与 `Stock.cpp` / `Prep.cpp` 走同一套解析。

/// XK 状态码 → XN 状态码（语义等价逐条映射）。
XnStatus XnGpMapStatus(XkStatus st);

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
XnStatus XnGpResolvePartition(int32_t part, XnPartition** out);

/// 解回外部几何引用并取出 XK 体句柄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out);

#endif  // XN_HAVE_XK

namespace {

// ── 诚实桩的返回码（**故意写字面量，不经中间常量**）────────────────────────
//
// 取 `XN_NOT_IMPLEMENTED`（Core 段、MILD 级）而不是 `XN_PREP_FAULT`：后者
// 意味着"执行失败"⇒ 调用方会以为几何**有**而本层**算错**了；前者明说
// "这个能力不存在"⇒ 调用方**如实降级**，不会把缺失当失败重试。
//
// ⚠️ **为什么必须是字面量 `XN_NOT_IMPLEMENTED`（不可"顺手重构"成常量）**：
//    `tools/deadopts.py` 的**诚实桩豁免**判据是**字面量扫描**——实现体里含
//    `XN_NOT_IMPLEMENTED` 的入口，其入参向结构体的"从不读的字段"归入
//    **pending（未实现）**而不是**死选项（判红）**（该工具文件头："诚实桩不算
//    死选项：实现体含 `XN_NOT_IMPLEMENTED` 的入口是**未实现**"）。
//    ⇒ 若把本文件的诚实桩改成经**中间常量**返回，工具就**看不见**它 ⇒ 本层
//    契约字段（`XnGeomOpsContour.isOuter` / `.pts` / `XnGeomOpsPoly.isHole` /
//    `.pts`）会被误判成"死选项"而**假红**——而它们其实只是**本波未实现**。
//    ⇒ 纪律：本文件的诚实桩**一律直写 `XN_NOT_IMPLEMENTED`**。
//    （L4 的既有文件用 `kHonestStub` 中间常量：那些入口的契约字段的消费方在
//    别的层、且那些消费方写的是字面量 ⇒ 未触发该判据；**本文件是这些字段的
//    唯一消费方** ⇒ 必须直写。）

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举对象的**有效值域**只含它列出的那几个值；调用方塞进来的越界值使该对象的
// 值落在值域之外 ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。
// `memcpy` 只拷**对象表示**（字节），不做枚举转换 ⇒ 对越界值安全。形参取
// **const 引用** ⇒ 不在调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

// ── 纯值守卫（**不依赖几何内核**：两构型同结论）────────────────────────────

/// 判定一个三维点的三个分量是否全部有限。
///
/// @param[in] p 待判定的点。
/// @return 非 0 表示全部有限。
/// @note **只判有限性**：不判正交性、不判单位长、不夹值、不换缺省 ⇒ 合法输入
///       的行为逐位不变（D-93：位模式硬判据）。
bool pointFinite(const XnVec3& p)
{
    return isfinite(p.x) && isfinite(p.y) && isfinite(p.z);
}

/// 判定运算坐标系的三个向量是否全部有限。
///
/// @param[in] f 待判定的坐标系。
/// @return 非 0 表示全部有限。
/// @note **不判退化**（法向为零向量）：退化是**奇异**（`XN_MATH_SINGULAR`），
///       与**非法**（非有限）不是一回事 ⇒ 两者分属不同的失败码，不混判。
bool frameFinite(const XnGeomOpsFrame& f)
{
    return pointFinite(f.origin) && pointFinite(f.normal) && pointFinite(f.uAxis);
}

/// 判定截面请求的两个平面向量是否全部有限。
///
/// @param[in] r 待判定的请求。
/// @return 非 0 表示全部有限。
bool contourReqFinite(const XnGeomOpsContourReq& r)
{
    return pointFinite(r.planeOrigin) && pointFinite(r.planeNormal);
}

#ifdef XN_HAVE_XK

/// L4 几何运算面的**一次性确定性初始化**（装载期执行；见文件头说明段）。
///
/// ⚠️ **为什么放在静态初始化而不是入口里**：入口里每次都设 ⇒ 与宿主进程内
///    其他 XK 使用者**反复互相覆盖**（谁最后调用谁赢）⇒ 不可复现；装载期只设
///    一次 ⇒ 全进程一个口径。装载期早于任何几何调用 ⇒ 顺序可预测。
/// ⚠️ **反向风险**：进程级开关 ⇒ 影响宿主进程内其他 XK 使用者（只损失吞吐，
///    不损失正确性——XK 的分区分块并行本就承诺结果逐位一致）。
struct L4GeomOpsDeterminismInit
{
    L4GeomOpsDeterminismInit()
    {
        (void)XkParallel_SetMode(XK_PARALLEL_OFF);
    }
};

/// 静态初始化的载体（**内部链接**：不导出符号，只跑一次构造）。
const L4GeomOpsDeterminismInit sL4GeomOpsDeterminismInit;

/// 解析体级入口的公共前置（分区 + 体引用）。
///
/// @param[in]  part     分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[out] body     接收 XK 体句柄。
/// @return XnStatus 成功返回 `XN_OK`（`XN_STALE_HANDLE` / `XN_WRONG_PARTITION`）。
XnStatus resolveBody(int32_t part, XnHandle partBody, XkBody* body)
{
    XnPartition* partObj = nullptr;
    const XnStatus stPart = XnGpResolvePartition(part, &partObj);
    if (stPart != XN_OK) {
        return stPart;
    }
    XnXRef ref;
    return XnGpResolveBody(partObj, partBody, &ref, body);
}

#endif  // XN_HAVE_XK

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  P1 体级：包围盒（**本波唯一的真实实现**）
// ═══════════════════════════════════════════════════════════════════════════

/// 取零件体的轴对齐包围盒（真实几何：逐位取自 `XkBody_BBox`）。
///
/// @param[in]  part     所属分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[out] bbMin    接收最小角点。
/// @param[out] bbMax    接收最大角点。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note **失败路径不改写出参**：出参只在全部几何步骤成功后才被写。
XnStatus XnGeomOps_AskBodyBox(int32_t part, XnHandle partBody, XnVec3* bbMin, XnVec3* bbMax)
{
    if (bbMin == nullptr || bbMax == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)part;
    (void)partBody;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    XkBody xkBody = 0u;
    XnStatus st = resolveBody(part, partBody, &xkBody);
    if (st != XN_OK) {
        return st;                              // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    XkBBox box;
    box.valid = 0;
    st = XnGpMapStatus(XkBody_BBox(xkBody, &box));
    if (st != XN_OK) {
        return st;
    }
    if (box.valid == 0) {
        return XN_PREP_FAULT;                   // 几何内核给出的包围盒无效
    }
    // 逐位搬运：**不二次加工**（不膨胀、不吸附、不改容差）。
    bbMin->x = box.min.x;
    bbMin->y = box.min.y;
    bbMin->z = box.min.z;
    bbMax->x = box.max.x;
    bbMax->y = box.max.y;
    bbMax->z = box.max.z;
    return XN_OK;
#endif  // XN_HAVE_XK
}

// ═══════════════════════════════════════════════════════════════════════════
//  P2 面级：面度量（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 取若干面的几何度量（两段式）。
///
/// @param[in]  part    分区号。
/// @param[in]  geomSet 加工几何集合句柄。
/// @param[in]  faces   面下标数组（几何集内下标）。
/// @param[in]  nFaces  面下标个数。
/// @param[out] buf     接收度量记录（调用方提供的缓冲）。
/// @param[in]  cap     `buf` 容量。
/// @param[out] n       接收面数（`XN_OVERFLOW` 时为需求数）。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`（未接几何内核时同）。
/// @note **诚实桩不改写任何出参**（`*n` 与 `buf` 原样留存）⇒ 调用方不会把
///       "未实现"误读成"结果为空"。
XnStatus XnGeomOps_AskFaceMetrics(int32_t part, XnHandle geomSet, const int32_t* faces,
                                  int32_t nFaces, XnGeomOpsFaceMetric* buf, int32_t cap,
                                  int32_t* n)
{
    if (faces == nullptr || buf == nullptr || n == nullptr || cap < 0 || nFaces < 0 ||
        part < 0) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)geomSet;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    // 分区与几何集句柄的校验（**在诚实桩之前**）：让"句柄悬空 / 跨区"这两类
    // 调用方错误**与"本原语未实现"区分开** ⇒ 调用方拿到的是可定位的错误。
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSet view;
    view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
    st = XnGeomSet_Ask(geomSet, &view);
    if (st != XN_OK) {
        return st;                              // XN_STALE_HANDLE / XN_BAD_PARAM
    }
    for (int32_t i = 0; i < nFaces; ++i) {
        if (faces[i] < 0 || faces[i] >= view.nFace) {
            return XN_BAD_PARAM;                // 面下标越界（几何集内）
        }
    }
    (void)buf;
    (void)cap;
    (void)n;
    return XN_NOT_IMPLEMENTED;                         // 逐面曲率读口缺失（见公共头缺口 ①）
#endif  // XN_HAVE_XK
}

// ═══════════════════════════════════════════════════════════════════════════
//  P3 体级：截面轮廓（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 取零件体与平面（或面集）的交线轮廓（两段式）。
///
/// @param[in]  part    分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[in]  req     截面请求。
/// @param[out] buf     接收轮廓记录（调用方提供的缓冲）。
/// @param[in]  cap     `buf` 容量。
/// @param[out] n       接收轮廓数（`XN_OVERFLOW` 时为需求数）。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`（未接几何内核时同）。
XnStatus XnGeomOps_AskContours(int32_t part, XnHandle partBody,
                               const XnGeomOpsContourReq* req, XnGeomOpsContour* buf,
                               int32_t cap, int32_t* n)
{
    if (req == nullptr || buf == nullptr || n == nullptr || cap < 0 || part < 0) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnGeomOpsContourReq))) {
        return XN_BAD_PARAM;                    // 结构体版本不符
    }
    // 取法取值域（**按位比较**：读越界的枚举值本身是 UB，D-109 ③）。
    const int32_t mode = req->mode;
    if (mode != XN_GEOPS_CMODE_NONE && mode != XN_GEOPS_CMODE_FACES &&
        mode != XN_GEOPS_CMODE_PLANE) {
        return XN_BAD_PARAM;                    // 取法越界
    }
    if (mode == XN_GEOPS_CMODE_FACES &&
        (req->nFaces < 0 || (req->nFaces > 0 && req->faces == nullptr))) {
        return XN_BAD_PARAM;                    // 面清单不自洽
    }
    if (!contourReqFinite(*req)) {
        return XN_BAD_PARAM;                    // 非有限平面参数（D-94 第三类浮点入参）
    }
#ifndef XN_HAVE_XK
    (void)part;
    (void)partBody;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    XkBody xkBody = 0u;
    XnStatus st = resolveBody(part, partBody, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    (void)buf;
    (void)cap;
    (void)n;
    return XN_NOT_IMPLEMENTED;                         // 求交结果的闭环提取读口缺失（缺口 ②）
#endif  // XN_HAVE_XK
}

// ═══════════════════════════════════════════════════════════════════════════
//  P4 平面级：轮廓偏置（**诚实桩**：本波未实现；自交判据待落地）
// ═══════════════════════════════════════════════════════════════════════════

/// 把一条轮廓沿法向偏置（两段式）。
///
/// @param[in]  frame 运算坐标系。
/// @param[in]  src   源轮廓。
/// @param[in]  nSrc  源轮廓条数。
/// @param[in]  dist  偏置距离（mm）。
/// @param[out] out   接收结果多边形（调用方提供的缓冲）。
/// @param[in]  cap   `out` 容量。
/// @param[out] n     接收结果条数（`XN_OVERFLOW` 时为需求数）。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`。
/// @note **不返回半成品**：偏置的**自交判据**尚未落地（XK 的 `XkPoly_Offset`
///       **无自交检测**）⇒ 在判据就位之前，宁可**无结果**也不出坏轮廓。
XnStatus XnGeomOps_OffsetContour(const XnGeomOpsFrame* frame, const XnGeomOpsContour* src,
                                 int32_t nSrc, double dist, XnGeomOpsPoly* out, int32_t cap,
                                 int32_t* n)
{
    if (frame == nullptr || src == nullptr || out == nullptr || n == nullptr ||
        cap < 0 || nSrc < 0) {
        return XN_BAD_PARAM;
    }
    if (frame->structSize != static_cast<int32_t>(sizeof(XnGeomOpsFrame))) {
        return XN_BAD_PARAM;                    // 结构体版本不符
    }
    if (!frameFinite(*frame)) {
        return XN_BAD_PARAM;                    // 非有限坐标系（D-94 第三类浮点入参）
    }
    if (!isfinite(dist)) {
        return XN_BAD_PARAM;                    // 非有限偏置距离
    }
    (void)src;
    (void)nSrc;
    (void)out;
    (void)cap;
    (void)n;
    return XN_NOT_IMPLEMENTED;                         // 自交判据未落地（缺口 ③）
}

// ═══════════════════════════════════════════════════════════════════════════
//  P5 平面级：轮廓布尔（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 两条二维多边形的布尔运算（两段式）。
///
/// @param[in]  frame 运算坐标系。
/// @param[in]  a     多边形甲。
/// @param[in]  b     多边形乙。
/// @param[in]  op    布尔操作码。
/// @param[out] out   接收结果多边形（调用方提供的缓冲）。
/// @param[in]  cap   `out` 容量。
/// @param[out] n     接收结果条数（`XN_OVERFLOW` 时为需求数）。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`。
XnStatus XnGeomOps_CombineContours(const XnGeomOpsFrame* frame, const XnGeomOpsPoly* a,
                                   const XnGeomOpsPoly* b, XnGeomOpsPolyOp op,
                                   XnGeomOpsPoly* out, int32_t cap, int32_t* n)
{
    if (frame == nullptr || a == nullptr || b == nullptr || out == nullptr || n == nullptr ||
        cap < 0) {
        return XN_BAD_PARAM;
    }
    if (frame->structSize != static_cast<int32_t>(sizeof(XnGeomOpsFrame))) {
        return XN_BAD_PARAM;                    // 结构体版本不符
    }
    if (!frameFinite(*frame)) {
        return XN_BAD_PARAM;                    // 非有限坐标系
    }
    // 操作码取值域（**按位取值**：读越界的枚举值本身就是 UB，D-109 ③）。
    const int32_t opRaw = sEnumRaw(op);
    if (opRaw != XN_GEOPS_POP_NONE && opRaw != XN_GEOPS_POP_UNION &&
        opRaw != XN_GEOPS_POP_INTER && opRaw != XN_GEOPS_POP_DIFF) {
        return XN_BAD_PARAM;                    // 操作码越界（含 NONE）
    }
    if (opRaw == XN_GEOPS_POP_NONE) {
        return XN_BAD_PARAM;                    // 未指定操作码不是合法请求
    }
    (void)a;
    (void)b;
    (void)out;
    (void)cap;
    (void)n;
    return XN_NOT_IMPLEMENTED;                         // 布尔结果的环/孔归属提取缺失（缺口 ④）
}

// ═══════════════════════════════════════════════════════════════════════════
//  P6 体级：刀路切扫（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 以刀具沿刀路扫掠，量出被去除的体积。
///
/// @param[in]  part    分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[in]  path    刀路点列。
/// @param[in]  nPath   点数。
/// @param[in]  toolR   刀具半径（mm）。
/// @param[out] out     接收体积结果。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`（未接几何内核时同）。
XnStatus XnGeomOps_CutByToolpath(int32_t part, XnHandle partBody, const XnVec3* path,
                                 int32_t nPath, double toolR, XnGeomOpsCut* out)
{
    if (path == nullptr || out == nullptr || nPath < 0 || part < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnGeomOpsCut))) {
        return XN_BAD_PARAM;                    // 结构体版本不符
    }
    if (!isfinite(toolR) || toolR <= 0.0) {
        return XN_BAD_PARAM;                    // 刀具半径非法（非有限 / 非正）
    }
    for (int32_t i = 0; i < nPath; ++i) {
        if (!pointFinite(path[i])) {
            return XN_BAD_PARAM;                // 刀路含非有限点（D-94 第三类浮点入参）
        }
    }
#ifndef XN_HAVE_XK
    (void)part;
    (void)partBody;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    XkBody xkBody = 0u;
    XnStatus st = resolveBody(part, partBody, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    return XN_NOT_IMPLEMENTED;                         // 刀具扫掠体构造入口缺失（缺口 ⑤）
#endif  // XN_HAVE_XK
}

// ═══════════════════════════════════════════════════════════════════════════
//  P7 体级：点内外分类（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 判定一点相对零件体的位置（内 / 外 / 面上）。
///
/// @param[in]  part    分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[in]  p       待判定的点。
/// @param[in]  tol     面上判定的容差（mm）。
/// @param[out] out     接收分类结果。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`（未接几何内核时同）。
XnStatus XnGeomOps_ClassifyPoint(int32_t part, XnHandle partBody, XnVec3 p, double tol,
                                 XnGeomOpsClass* out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(p)) {
        return XN_BAD_PARAM;                    // 非有限查询点
    }
    if (!isfinite(tol) || tol < 0.0) {
        return XN_BAD_PARAM;                    // 容差非法（非有限 / 负）
    }
#ifndef XN_HAVE_XK
    (void)part;
    (void)partBody;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    XkBody xkBody = 0u;
    XnStatus st = resolveBody(part, partBody, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    return XN_NOT_IMPLEMENTED;                         // 点包含判定入口缺失（缺口 ⑥）
#endif  // XN_HAVE_XK
}

// ═══════════════════════════════════════════════════════════════════════════
//  P8 体级：最近点查询（**诚实桩**：本波未实现）
// ═══════════════════════════════════════════════════════════════════════════

/// 取零件体上距给定点最近的点及其距离。
///
/// @param[in]  part    分区号。
/// @param[in]  partBody 外部引用句柄。
/// @param[in]  p       查询点。
/// @param[in]  tol     搜索容差（mm）。
/// @param[out] out     接收最近点结果。
/// @return XnStatus 本波恒返回 `XN_NOT_IMPLEMENTED`（未接几何内核时同）。
XnStatus XnGeomOps_AskNearest(int32_t part, XnHandle partBody, XnVec3 p, double tol,
                              XnGeomOpsNear* out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnGeomOpsNear))) {
        return XN_BAD_PARAM;                    // 结构体版本不符
    }
    if (!pointFinite(p)) {
        return XN_BAD_PARAM;                    // 非有限查询点
    }
    if (!isfinite(tol) || tol < 0.0) {
        return XN_BAD_PARAM;                    // 容差非法（非有限 / 负）
    }
#ifndef XN_HAVE_XK
    (void)part;
    (void)partBody;
    return XN_NOT_IMPLEMENTED;                         // 未接几何内核：整体降级
#else
    XkBody xkBody = 0u;
    XnStatus st = resolveBody(part, partBody, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    return XN_NOT_IMPLEMENTED;                         // 面级距离算子读口缺失（缺口 ⑦）
#endif  // XN_HAVE_XK
}
