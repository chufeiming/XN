/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   GeomSet.cpp
 *  模块:   geomprep（L4 几何准备） / geomset（加工几何集合与分类视图）
 *  职责:   加工面集合实体、四类语义分组视图与不可达报告的承载与查询
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **GeomSet 是"索引 + 标注"层，不复制几何**（《04 篇》§6.1）。真正的 B-Rep
 *      数据仍住在 XK 实体表里，本层只持有体引用与**几何集内下标**。分类前置成
 *      显式集合，是为了让 L6 策略拿到零遍历成本的语义视图（底面 / 顶面 / 侧壁
 *      / 加工面），而不是让每个策略各写一遍分类逻辑。
 *
 *      **分类视图存下标而非 XK 面句柄**（《04 篇》§6.2）：缝合会产生新体，届时
 *      原面句柄全部失效；而"几何集内第 k 个面"在几何集自身生命周期内恒定。
 *      代价是面下标**只在同一个几何集内有意义**——这一条已写进每个下标出参
 *      的契约。
 *
 *      **本层的簿记逻辑与几何逻辑是分开的**：四组下标的归并、簇与域的索引
 *      构造，是**纯簿记**（只依赖逐面的分组标签），由 sBuildViews 完整实现；
 *      唯一的几何依赖是 sFetchGeomData——从零件 B-Rep 取出逐面的法向、面积
 *      与邻接，并据此完成法向聚类 → 面积过滤 → 连通合并（《04 篇》§4.1）。
 *      几何缺席时簿记逻辑仍可被逐条复核，而不会连坐成"整层掏空"。
 *
 *      **XK 接入阶段 2（2026-10-20）：几何依赖环节已真实实现**。链接几何内核
 *      的构型（`-DXN_WITH_XK=ON` ⇒ `XN_HAVE_XK=1`）下，`sFetchGeomData` 走
 *      《04 篇》§4.1 的三级识别算法的**真实几何**：法向聚类（角度容差取自 XK
 *      的容差族）、面积过滤、拓扑邻接求连通域、按外法向打语义标签。
 *      未链接时**仍是诚实桩**（`XN_NOT_IMPLEMENTED`）——**绝不**用假面数 /
 *      随机法向糊过去：几何集未建成却报成功，会让上层以为可以出刀路。
 *      纯读取本层已建索引的入口（`Ask*` / `Delete`）**完全不受影响**。
 *
 *      **契约缺口登记**（如实登记，不在实现里偷偷绕过）：
 *        ① 实体表类别表（`Store.h` 的 `XnStoreClass`）没有"去特征判定"一类，
 *           故几何集合与去特征判定共用 `XN_STORE_GEOMSET` 槽位，载荷自带魔数
 *           区分（同 `Tool.cpp` 的"刀具与刀具库同槽位"先例）——**待裁**。
 *        ② 头文件说分组数组与报告分配在**调用方提供的 Arena**（随 Arena 生命
 *           周期），而 `Ask` 的说明又说借用视图"生命周期随实体表"——两处口径
 *           不一致。本实现按**头文件的分配口径**执行（数组在 Arena 里），并
 *           声明"实体存活期间不得释放该 Arena"——**待裁**。
 *        ③ 头文件的 `XnGeomSet` 视图**没有簇 / 域的索引数组**，而
 *           `AskClusterFaces` / `AskDomainFaces` 两个入口必须能取到它们。本
 *           实现在实体载荷里**另存**这两组索引（不进公共视图，故 ABI 不变），
 *           并声明其为内部扩展——**待裁**。
 *        ④ **创建入口无法接收已算好的视图**：冻结的 `XnGeomSet_Create` 只收
 *           体引用与 Arena，而分组视图与不可达报告是准备流水线的产物。头文件
 *           **没有**"把已算好的视图填进几何集合"的入口，故流水线与本层之间
 *           缺一段传递契约。本实现把归并入口收敛在本文件内的 sBuildViews，
 *           并在创建路径上按"由本层自取几何数据"的形态编排——**待裁**（建议在
 *           `GeomSet.h` 追加版本化的视图填充入口）。
 *        ⑤ **`XnUnreach` 的六个 double（`size` / `reqREff` / `at.x` / `at.y` /
 *           `at.z` / `tolEff`）= D-94 第三类盲区（B 类：经 `XnStockReachQuery.
 *           unreach` 的**指针**间接到达 ⇒ 门禁的清单枚举不到 ⇒ 族级登记）**，
 *           本批（W98）逐点查实 ＋ **W272 事实订正**：逐字段查实 ⇒ `at.x` /
 *           `at.y` **有活读点**（宿主 `XnStockQuery_Reach`，见 ②）⇒ 这两个
 *           double 的非有限值由**判据侧**处理 ⇒ **已覆盖**；其余四个 double
 *           **无活读点** ⇒ 按「不读不判」**不设守卫**。
 *           ① 本层的两处读点都是**整体拷贝**（`sBuildViews` 的 `buf[i] =
 *              unreach[i]` 与 `XnGeomSet_AskUnreach` 的 `buf[i] =
 *              payload->unreach[i]`），但**创建路径恒以空报告建集**
 *              （`sBuildViews(arena, data, 0, nullptr, payload)` ⇒
 *              `payload->unreach == nullptr` 且 `nUnreach == 0`，即缺口 ④ 的
 *              直接后果）⇒ 两处拷贝循环**永不执行**。
 *           ② 另一宿主 `XnStockQuery_Reach`（`src/Setup/StockQuery.cpp:1754`）
 *              **已不是诚实桩**（W272 改成**真实实现**）⇒ 它现在**真读**
 *              `query->unreach[k]` 的 `at.x` / `at.y`（`:1811` 取特征、
 *              `:1823` 送 `locateColumn`）⇒ 这两个 double 的非有限值由**判据侧**
 *              处理：`locateColumn`（`:887`）对非有限坐标返 false ⇒ 该条判
 *              **不可达**（保守）且**不越界**（边界判定在 double 空间完成）⇒
 *              ⇒ **已覆盖，不需守卫**。
 *              其余四个 double（`size` / `reqREff` / `at.z` / `tolEff`）在该入口
 *              **仍无活读点** ⇒ 按 D-94 的「**不读不判**」口径**不设守卫**（也不为
 *              "让盲区消失"而给不读该字段的入口加跨域校验 ⇒ 不误拒合法调用方）。
 *           ⑥ **判据方向（交 Defeature 层）**：真正的"不可达"判据在**孪生**
 *              结构体 `XnDefeatRec`（`include/XN/GeomPrep/Defeature.h`，同六个
 *              浮点字段）上，由 `src/GeomPrep/Defeature.cpp` 的 `sJudgeRec`
 *              执行（`rec->size < eff.minFeatRadius - tolEff` ⇒ 不可达，否则
 *              可达）⇒ **非有限（NaN）的 `size` 让比较恒假 ⇒ 判成"可达" ⇒
 *              不可达特征被静默漏报 ⇒ 漏报 = 过切侧（D-98）** ⇒ 守卫必须落在
 *              **判据侧**（Defeature 层），**不是**本层的拷贝侧。
 *           ⑦ **门禁盲区（交负责人修门禁）**：`XnDefeatRec`（6 个 double）与
 *              `XnDefeatLogEntry`（3 个 double）**既不在门禁的清单里、也不在
 *              盲区清单里**（实测 `tools/structfloat.py --list` 零命中）⇒
 *              违反 D-103「盲区必须可见」。根因：工具的可达性闭包只认
 *              `const T*` 入参，而这两者只经**出参方向**的 `XnDefeat_AskRecs(buf)`
 *              / `XnDefeat_AskLogs(buf)` 到达，且其宿主 `XnDefeatReport` 是**纯值
 *              视图**（无指针成员）⇒ 工具的 `indirect` 集合收不到它们。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status、core/store、core/thread、math/pos、
 *          geomprep/geomset
 *  导出:   XnGeomSet_Create、XnGeomSet_Ask、XnGeomSet_AskGroupFaces、
 *          XnGeomSet_AskClusterFaces、XnGeomSet_AskDomainFaces、
 *          XnGeomSet_AskFaceGroup、XnGeomSet_AskUnreach、XnGeomSet_Delete
 *  不变量: 面下标 ∈ [0, nFace)；簇 id ∈ [0, nCluster)；域 id ∈ [0, nDomain)；
 *          四个分组视图的下标两两不相交，并集是全部面的子集；
 *          unreach[i].tolEff 恒等于 geomSet->tolEff；
 *          失败路径不改写调用方出参（XN_OVERFLOW 除外，它必须写需求数）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  XK 接入阶段 2：`sFetchGeomData` 真实实现（法向聚类 →
 *                    面积过滤 → 拓扑邻接连通域 → 语义分类），未链接 XK 时仍按
 *                    诚实桩降级；分类基准轴取世界 Z 轴（契约缺口已登记）
 *      2026-10-19  rev1  初版（W20b 实现组：分组 / 簇 / 域簿记与全部查询入口
 *                    实现，实体创建按冻结契约降级为 XN_NOT_IMPLEMENTED）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Math/Tol.h"
#include "XK/Mesh/Mesh.h"
#include "XK/Topo/Body.h"
#include "XK/Topo/Iter.h"
#include "XK/Topo/Topo.h"
#endif  // XN_HAVE_XK

#ifdef XN_HAVE_XK

// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h:130,135` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局开
//    `-Wold-style-cast -Werror` ⇒ 引用这些宏的区段做**局部**抑制（诊断点在 XK 的
//    头里，不在 XN 的代码里；D-75 已批准）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水的**声明**（定义在 `Prep.cpp`；同层静态库内共享）
// ═══════════════════════════════════════════════════════════════════════════

/// XK 状态码 → XN 状态码（语义等价逐条映射；定义在 `Prep.cpp`）。
XnStatus XnGpMapStatus(XkStatus st);

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
XnStatus XnGpResolvePartition(int32_t part, XnPartition** out);

/// 解回外部几何引用并取出 XK 体句柄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out);

/// 取引用的**完整容差族**（长度容差 + 角度容差；唯一来源：XK）。
XnStatus XnGpAskTol(const XnXRef* ref, XkTol* out);

/// 取引用的生效容差（**唯一来源：XK 的有效容差**）。
XnStatus XnGpTolEff(const XnXRef* ref, double* out);

/// 取粗网格档位（**冻结常量 + 输入包围盒的纯函数**）。
XnStatus XnGpTessParams(XkBody body, XkTessParams* out);

/// 逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
typedef struct XnGpFaceMetric {
    double area;       ///< 面积（mm²）
    double normal[3];  ///< 外法向（单位向量；退化面为全零）
    double center[3];  ///< 面积加权质心（零件系 mm）
    double extent[3];  ///< 该面自身包围盒的逐轴尺寸（mm）
} XnGpFaceMetric;

/// 取逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
XnStatus XnGpFaceMetrics(const XkTessParams* params,
                         const XkFace* faces, int32_t nFace,
                         XnGpFaceMetric* out);

/// 取体的面清单（两段式：先数后取）。
XnStatus XnGpFaceList(XkBody body, XkFace* faces, int32_t cap, int32_t* n);


#endif  // XN_HAVE_XK

namespace {

// ── 载荷判别魔数（与去特征判定载荷区分，见文件头缺口 ①）─────────────────
constexpr int64_t kGeomSetMagic = 0x584E5F4745534554LL;  ///< "XN_GSET"

// ── 几何准备默认参数族（《04 篇》§4.1；与 `Prep.cpp` 同值，同源）──────────
// ⚠️ 以下四个常量**只在 `XN_HAVE_XK` 块内被使用**（面聚类/分类判据在
//    `sFetchGeomData` 的 XK 路径里）⇒ 必须与使用点**同块**，否则**未接 XK 的
//    构型**下它们是未使用常量 ⇒ clang 的 `-Wunused-const-variable` 判红
//    （gcc 默认不报这个 ⇒ **只有 clang 构型能发现**，D-109 记录）。
#ifdef XN_HAVE_XK
constexpr double kDefaultBaseAngleDeg = 15.0; ///< 底面/侧壁分界角（度）
constexpr double kDefaultMinFaceArea  = 0.5;  ///< 最小面面积（mm²）

/// 角度容差的**兜底值**（rad）：XK 的容差族未给出正的角度容差时使用。
constexpr double kDefaultAngTol = 1e-6;

/// 圆周率（度 ↔ 弧度换算；不引 `<math.h>` 的 `M_PI`，其可移植性无保证）。
constexpr double kPi = 3.14159265358979323846;
#endif  // XN_HAVE_XK

/// 诚实桩的**唯一**返回码（未接几何内核时"能力缺失"的标准表达）。
constexpr XnStatus kHonestStub = XN_NOT_IMPLEMENTED;

// ── 语义分组的合法取值（`XN_FACEGRP_NONE` 不落在任何分组视图里）──────────
//
// **按整数值判**（不读枚举值）：枚举的值域只含它列出的那几个值 ⇒ 读取越界枚举
// 对象本身即 UB（D-109 ③）⇒ "先读再判"的守卫自身成了缺陷。`memcpy` 只拷对象
// 表示（字节），不做枚举转换 ⇒ 对越界值安全。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

bool sValidGroupRaw(int32_t groupRaw)
{
    switch (groupRaw) {
    case XN_FACEGRP_BASE:
    case XN_FACEGRP_TOP:
    case XN_FACEGRP_WALL:
    case XN_FACEGRP_MACH:
        return true;
    default:
        return false;                               // NONE 与越界值都不是合法分组
    }
}

// ── 几何集合实体载荷：视图 + 借用指针 ────────────────────────────────────
typedef struct XnGeomSetPayload {
    int64_t        magic;         ///< 载荷魔数（与去特征判定载荷区分）
    int32_t        nFace;         ///< 几何集内面总数
    int32_t        nCluster;      ///< 法向簇数
    int32_t        nDomain;       ///< 连通域数
    int32_t        nBase;         ///< 底面下标数
    int32_t        nTop;          ///< 顶面下标数
    int32_t        nWall;         ///< 侧壁面下标数
    int32_t        nMach;         ///< 加工面下标数
    int32_t        nUnreach;      ///< 不可达记录数
    int32_t        reserved0;     ///< 显式填充（保持 8 字节对齐）
    int32_t*        baseFaces;     ///< 底面下标（借用视图；建集时填充）
    int32_t*        topFaces;      ///< 顶面下标（借用视图；建集时填充）
    int32_t*        wallFaces;     ///< 侧壁面下标（借用视图；建集时填充）
    int32_t*        machFaces;     ///< 加工面下标（借用视图；建集时填充）
    int32_t*        clusterStart;  ///< 簇起始下标（借用视图；nCluster + 1 项）
    int32_t*        clusterFaces;  ///< 簇内面下标（借用视图）
    int32_t*        domainStart;   ///< 域起始下标（借用视图；nDomain + 1 项）
    int32_t*        domainFaces;   ///< 域内面下标（借用视图）
    XnUnreach*      unreach;       ///< 不可达报告（借用视图）
    XnHandle       body;          ///< 零件体引用
    XnHandle       sewBody;       ///< 缝合后体引用
    double         tolEff;        ///< 本几何集全部判定的有效容差（mm）
} XnGeomSetPayload;

// ── 几何数据抓取结果（**几何依赖环节的产物**）────────────────────────────
typedef struct XnGeomSetData {
    int32_t       nFace;        ///< 面总数
    int32_t       nCluster;     ///< 法向簇数
    int32_t       nDomain;      ///< 连通域数
    double        tolEff;       ///< 本轮有效容差（mm；唯一来源是 XK）
    const int32_t* faceGroup;   ///< 逐面语义分组（借用视图）
    const int32_t* faceCluster; ///< 逐面簇 id（借用视图）
    const int32_t* faceDomain;  ///< 逐面域 id（借用视图）
} XnGeomSetData;

// ── 解析调用线程绑定的分区，并与请求的分区号比对 ─────────────────────────
XnStatus sResolvePartition(int32_t part, XnPartition** out)
{
    XnPartition* current = nullptr;
    XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 线程未绑定分区：先绑定再建实体
    }
    int32_t id = -1;
    st = XnThread_PartitionId(current, &id);
    if (st != XN_OK) {
        return st;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;                // 跨区引用：唯一拦截点在此
    }
    *out = current;
    return XN_OK;
}

// ── 取当前线程绑定的分区（供无分区号形参的入口反查）──────────────────────
XnStatus sCurrentPartition(XnPartition** out)
{
    XnPartition* current = nullptr;
    const XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 未绑定分区：无从解析句柄
    }
    *out = current;
    return XN_OK;
}

// ── 句柄 → 几何集合载荷（世代 + 分区 + 类别 + 魔数四道校验）──────────────
XnStatus sLookupGeomSet(XnPartition* partition, XnHandle h, XnGeomSetPayload** out)
{
    void* raw = nullptr;
    XnStatus st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;                                 // 悬垂 ⇒ XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    st = XnStore_ClassOf(partition, h, &cls);
    if (st != XN_OK) {
        return st;
    }
    if (cls != XN_STORE_GEOMSET) {
        return XN_BAD_PARAM;                       // 句柄不是本类槽位上的实体
    }
    XnGeomSetPayload* payload = static_cast<XnGeomSetPayload*>(raw);
    if (payload->magic != kGeomSetMagic) {
        return XN_BAD_PARAM;                       // 句柄是去特征判定实体
    }
    *out = payload;
    return XN_OK;
}

// ── 在 Arena 中分配一个下标数组（计数为 0 时不分配，指针置空）─────────────
//
// 注意出参类型是 `int32_t**` 而**不是** `const int32_t**`：调用方传的是
// `&payload->xxxFaces`（类型 `int32_t**`），而 `int32_t**` 不能隐式转成
// `const int32_t**`（二级指针加 const 的经典陷阱）。出参本身可写，
// 故不取 const。
XnStatus sAllocIndexArray(XnArena* arena, int32_t count, int32_t** out)
{
    if (count == 0) {
        *out = nullptr;
        return XN_OK;
    }
    int32_t* buf = nullptr;
    const XnStatus st = XN_ARENA_NEW(arena, int32_t, count, &buf);
    if (st != XN_OK) {
        return st;                                 // 配额不足 ⇒ XN_OOM
    }
    *out = buf;
    return XN_OK;
}

#ifdef XN_HAVE_XK
namespace {

// ── 面句柄 → 面下标的索引（排序 + 二分；避免 O(n²) 反查）─────────────────

/// 面句柄与下标的配对（用于排序后二分反查）。
typedef struct XnFaceIndexPair {
    XkHandle handle; ///< 面句柄（排序键）
    int32_t  index;  ///< 面下标（几何集内下标域）
} XnFaceIndexPair;

/// 排序比较器：按面句柄**升序**（句柄唯一 ⇒ 全序 ⇒ 排序结果唯一，P6）。
int sCmpFaceIndex(const void* a, const void* b)
{
    const XnFaceIndexPair* pa = static_cast<const XnFaceIndexPair*>(a);
    const XnFaceIndexPair* pb = static_cast<const XnFaceIndexPair*>(b);
    if (pa->handle < pb->handle) {
        return -1;
    }
    if (pa->handle > pb->handle) {
        return 1;
    }
    return 0;
}

/// 在排序后的索引里二分查面下标；找不到返回 -1。
int32_t sFindFaceIndex(const XnFaceIndexPair* table, int32_t count, XkHandle handle)
{
    int32_t lo = 0;
    int32_t hi = count - 1;
    while (lo <= hi) {
        const int32_t mid = lo + (hi - lo) / 2;
        if (table[mid].handle == handle) {
            return table[mid].index;
        }
        if (table[mid].handle < handle) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return -1;
}

/// 并查集：找根（路径压缩）。
int32_t sFindRoot(int32_t* parent, int32_t x)
{
    while (parent[x] != x) {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    return x;
}

/// 并查集：合并两个集合（按**小下标**为根 ⇒ 结果与合并次序无关，P6）。
void sUnion(int32_t* parent, int32_t a, int32_t b)
{
    const int32_t ra = sFindRoot(parent, a);
    const int32_t rb = sFindRoot(parent, b);
    if (ra == rb) {
        return;
    }
    if (ra < rb) {
        parent[rb] = ra;
    } else {
        parent[ra] = rb;
    }
}

}  // namespace

// ── 抓取零件的逐面分类数据（**唯一的几何依赖环节**）─────────────────────
//
// 《04 篇》§4.1 的三级识别算法（**全部真实几何，无臆造**）：
//   ① 法向聚类：按**外法向**把面聚成簇，判据是**角度容差**——角度容差与长度
//      容差**分开**存放，角度容差取自 XK 的容差族（`XkTol.angular`），本层
//      **不自行合成**（《04 篇》§3.3：容差只有一个来源）。
//   ② 面积过滤：簇的总面积不足最小面面积 ⇒ 该簇**不作为基准面簇**（其面归入
//      加工面）。
//   ③ 连通合并：由**拓扑邻接**（半边 → 边 → 邻面）求连通域；邻接用并查集，
//      **按小下标为根** ⇒ 结果与合并次序无关（P6 确定性）。
//   ④ 语义分类：按外法向与**基准轴**的夹角打 BASE / TOP / WALL / MACH 标签。
//
// **契约缺口（待裁）**：分类基准轴取**世界 Z 轴**——冻结的 `XnGeomSet_Create`
//    签名收不到毛坯坐标系，而棒料装夹时零件主轴未必与世界 Z 重合；分界角
//    取默认 15°、最小面面积取默认 0.5mm²（同 `Prep.cpp` 的默认族，冻结的
//    创建入口同样收不到选项）。
XnStatus sFetchGeomData(XnHandle partBody, XnArena* arena, XnGeomSetData* out)
{
    if (out == nullptr || arena == nullptr) {
        return XN_BAD_PARAM;
    }
    // ① 解析分区与外部引用
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnXRef ref;
    XkBody body = 0u;
    st = XnGpResolveBody(partition, partBody, &ref, &body);
    if (st != XN_OK) {
        return st;
    }
    XkTol tol = XkTol_Default();
    st = XnGpAskTol(&ref, &tol);
    if (st != XN_OK) {
        return st;
    }
    const double tolEff = XkTol_Effective(&tol);
    if (!(tolEff > 0.0)) {
        return XN_PREP_FAULT;
    }
    const double angTol = (tol.angular > 0.0) ? tol.angular : kDefaultAngTol;
    const double cosAng = cos(angTol);

    // ② 面清单
    int32_t nFace = 0;
    st = XnGpFaceList(body, nullptr, 0, &nFace);
    if (st != XN_OK) {
        return st;
    }
    if (nFace <= 0) {
        return XN_PREP_FAULT;                   // 没有面 ⇒ 无从分类（不建空集）
    }
    // ③ 分配工作数组（借用视图；生命周期随调用方 Arena）
    XkFace* faces = nullptr;
    XnFaceIndexPair* table = nullptr;
    int32_t* faceGroup = nullptr;
    int32_t* faceCluster = nullptr;
    int32_t* faceDomain = nullptr;
    int32_t* parent = nullptr;
    XnGpFaceMetric* metric = nullptr;
    double* clusNormal = nullptr;
    double* clusArea = nullptr;
    const int64_t n = static_cast<int64_t>(nFace);
    st = XN_ARENA_NEW(arena, XkFace, n, &faces);
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, XnFaceIndexPair, n, &table);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, int32_t, n, &faceGroup);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, int32_t, n, &faceCluster);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, int32_t, n, &faceDomain);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, int32_t, n, &parent);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, XnGpFaceMetric, n, &metric);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, double, n * 3, &clusNormal);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(arena, double, n, &clusArea);
    }
    if (st != XN_OK) {
        return st;                             // Arena 配额不足 ⇒ XN_OOM
    }
    int32_t nGot = 0;
    st = XnGpFaceList(body, faces, nFace, &nGot);
    if (st != XN_OK) {
        return st;
    }
    if (nGot != nFace) {
        return XN_PREP_FAULT;                  // 面数与清单不一致：如实拒答
    }
    // ④ 逐面度量（真实几何：面积 + 外法向）
    XkTessParams params;
    st = XnGpTessParams(body, &params);
    if (st != XN_OK) {
        return st;
    }
    st = XnGpFaceMetrics(&params, faces, nFace, metric);
    if (st != XN_OK) {
        return st;
    }
    // ⑤ 法向聚类（代表法向取簇内**首个**面的法向 ⇒ 与遍历序绑定，恒定）
    int32_t nCluster = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        const double nx = metric[i].normal[0];
        const double ny = metric[i].normal[1];
        const double nz = metric[i].normal[2];
        const bool degenerate = (nx == 0.0 && ny == 0.0 && nz == 0.0);
        int32_t found = -1;
        if (!degenerate) {
            for (int32_t c = 0; c < nCluster; ++c) {
                const double d = nx * clusNormal[3 * c + 0] +
                                 ny * clusNormal[3 * c + 1] +
                                 nz * clusNormal[3 * c + 2];
                if (d >= cosAng) {
                    found = c;
                    break;
                }
            }
        }
        if (found < 0) {
            found = nCluster;
            clusNormal[3 * found + 0] = nx;
            clusNormal[3 * found + 1] = ny;
            clusNormal[3 * found + 2] = nz;
            clusArea[found] = 0.0;
            ++nCluster;
        }
        clusArea[found] += metric[i].area;
        faceCluster[i] = found;
    }
    // ⑥ 连通域：拓扑邻接（半边 → 边 → 邻面）→ 并查集
    for (int32_t i = 0; i < nFace; ++i) {
        table[i].handle = faces[i];
        table[i].index = i;
        parent[i] = i;
    }
    qsort(table, static_cast<size_t>(nFace), sizeof(XnFaceIndexPair), sCmpFaceIndex);
    for (int32_t i = 0; i < nFace; ++i) {
        XkIter* it = nullptr;
        const XkStatus stIt = XkIter_OverFins(faces[i], &it);
        if (stIt != XK_OK) {
            return XnGpMapStatus(stIt);
        }
        XkHandle fin = 0u;
        while (!XkIter_Done(it)) {
            const XkStatus stNext = XkIter_Next(it, &fin);
            if (stNext != XK_OK) {
                XkIter_End(it);
                return XnGpMapStatus(stNext);
            }
            XkEdge edge = 0u;
            const XkStatus stEdge = XkFin_AskEdge(fin, &edge);
            if (stEdge != XK_OK) {
                XkIter_End(it);
                return XnGpMapStatus(stEdge);
            }
            XkFin edgeFins[4];
            int32_t nFin = 0;
            const XkStatus stFins = XkEdge_AskFins(edge, edgeFins, 4, &nFin);
            if (stFins != XK_OK) {
                XkIter_End(it);
                return XnGpMapStatus(stFins);
            }
            for (int32_t k = 0; k < nFin; ++k) {
                XkFace neighbour = 0u;
                const XkStatus stFace = XkFin_AskFace(edgeFins[k], &neighbour);
                if (stFace != XK_OK) {
                    XkIter_End(it);
                    return XnGpMapStatus(stFace);
                }
                const int32_t j = sFindFaceIndex(table, nFace, neighbour);
                if (j >= 0) {
                    sUnion(parent, i, j);
                }
            }
        }
        XkIter_End(it);
    }
    // 域 id：按**根下标升序**编号 ⇒ 与遍历序无关（P6）
    int32_t domainOf[/* 动态 */1];
    (void)domainOf;
    int32_t* rootToDomain = nullptr;
    st = XN_ARENA_NEW(arena, int32_t, n, &rootToDomain);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nFace; ++i) {
        rootToDomain[i] = -1;
    }
    int32_t nDomain = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        const int32_t root = sFindRoot(parent, i);
        if (rootToDomain[root] < 0) {
            rootToDomain[root] = nDomain;
            ++nDomain;
        }
        faceDomain[i] = rootToDomain[root];
    }
    // ⑦ 语义分类（基准轴 = 世界 Z；分界角取默认 15°）
    const double cosBase = cos(kDefaultBaseAngleDeg * kPi / 180.0);
    for (int32_t i = 0; i < nFace; ++i) {
        const double nx = metric[i].normal[0];
        const double ny = metric[i].normal[1];
        const double nz = metric[i].normal[2];
        int32_t group = XN_FACEGRP_NONE;
        if (nx != 0.0 || ny != 0.0 || nz != 0.0) {
            if (nz >= cosBase) {
                group = XN_FACEGRP_TOP;
            } else if (nz <= -cosBase) {
                group = XN_FACEGRP_BASE;
            } else if ((nx >= cosBase) || (nx <= -cosBase) ||
                       (ny >= cosBase) || (ny <= -cosBase)) {
                group = XN_FACEGRP_WALL;
            } else {
                group = XN_FACEGRP_MACH;
            }
            // 面积过滤：簇的总面积不足最小面面积 ⇒ 不作为基准面簇
            if (group != XN_FACEGRP_NONE && clusArea[faceCluster[i]] < kDefaultMinFaceArea) {
                group = XN_FACEGRP_MACH;
            }
        }
        faceGroup[i] = group;
    }
    // ⑧ 交付
    out->nFace       = nFace;
    out->nCluster    = nCluster;
    out->nDomain     = nDomain;
    out->tolEff      = tolEff;
    out->faceGroup   = faceGroup;
    out->faceCluster = faceCluster;
    out->faceDomain  = faceDomain;
    return XN_OK;
}
#else  // XN_HAVE_XK

// ── 抓取零件的逐面分类数据（**降级桩**：未接几何内核时）──────────────────
//
// **诚实桩**：面清单与法向提取必须依赖 XK 的面遍历 ⇒ 无几何时本环节**如实
// 降级**，不臆造面数、法向与分组标签（AGENTS.md §3.4）。**绝不用假数据糊过去**：
// 几何集未建成却报成功，会让上层以为可以出刀路。
XnStatus sFetchGeomData(XnHandle partBody, XnArena* arena, XnGeomSetData* out)
{
    (void)partBody;
    (void)arena;
    (void)out;
    return kHonestStub;                         // 缺 XK 的面遍历与法向提取
}


#endif  // XN_HAVE_XK

// ── 由逐面标签归并出四组下标与簇 / 域索引（**纯簿记**）───────────────────
//
// 入参：逐面的语义分组（`XnFaceGroup` 值）、逐面的簇 id、逐面的域 id。
// 归并规则：按面下标升序扫描，逐面归入其分组桶；簇 / 域按 id 升序成段，
// 段起点记在 start 数组里。**未分组面（`XN_FACEGRP_NONE`）不落在任何分组
// 视图里**——调用方需要它们时用 `nFace` 减去四组之和自取。四组视图天然两两
// 不相交（每个面只进一个桶），不变量由构造保证而非事后校验。
XnStatus sBuildViews(XnArena* arena, const XnGeomSetData& data, int32_t nUnreach,
                     const XnUnreach* unreach, XnGeomSetPayload* payload)
{
    const int32_t nFace = data.nFace;
    const int32_t nCluster = data.nCluster;
    const int32_t nDomain = data.nDomain;
    if (nFace < 0 || nCluster < 0 || nDomain < 0 || nUnreach < 0) {
        return XN_BAD_PARAM;
    }
    if (nFace > 0 && (data.faceGroup == nullptr || data.faceCluster == nullptr ||
                      data.faceDomain == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (nUnreach > 0 && unreach == nullptr) {
        return XN_BAD_PARAM;
    }
    // 先数各桶的容量（一次扫描，确定性）
    int32_t nBase = 0;
    int32_t nTop = 0;
    int32_t nWall = 0;
    int32_t nMach = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        switch (data.faceGroup[i]) {
        case XN_FACEGRP_BASE:
            ++nBase;
            break;
        case XN_FACEGRP_TOP:
            ++nTop;
            break;
        case XN_FACEGRP_WALL:
            ++nWall;
            break;
        case XN_FACEGRP_MACH:
            ++nMach;
            break;
        default:
            break;                                  // 未分组：不进任何桶
        }
        if (data.faceCluster[i] < 0 || data.faceCluster[i] >= nCluster) {
            return XN_BAD_PARAM;                   // 簇 id 越界
        }
        if (data.faceDomain[i] < 0 || data.faceDomain[i] >= nDomain) {
            return XN_BAD_PARAM;                   // 域 id 越界
        }
    }
    // 分配四组下标数组与簇 / 域索引
    XnStatus st = sAllocIndexArray(arena, nBase, &payload->baseFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nTop, &payload->topFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nWall, &payload->wallFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nMach, &payload->machFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nFace, &payload->clusterFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nFace, &payload->domainFaces);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nCluster + 1, &payload->clusterStart);
    if (st != XN_OK) {
        return st;
    }
    st = sAllocIndexArray(arena, nDomain + 1, &payload->domainStart);
    if (st != XN_OK) {
        return st;
    }
    // 四组下标：按面下标升序填充（分组视图内部也是升序，便于比对与二分）
    int32_t ib = 0;
    int32_t it = 0;
    int32_t iw = 0;
    int32_t im = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        switch (data.faceGroup[i]) {
        case XN_FACEGRP_BASE:
            payload->baseFaces[ib] = i;
            ++ib;
            break;
        case XN_FACEGRP_TOP:
            payload->topFaces[it] = i;
            ++it;
            break;
        case XN_FACEGRP_WALL:
            payload->wallFaces[iw] = i;
            ++iw;
            break;
        case XN_FACEGRP_MACH:
            payload->machFaces[im] = i;
            ++im;
            break;
        default:
            break;
        }
    }
    // 簇索引：前缀和给出每簇的段起点，再按 id 落位
    for (int32_t c = 0; c <= nCluster; ++c) {
        payload->clusterStart[c] = 0;
    }
    for (int32_t i = 0; i < nFace; ++i) {
        ++payload->clusterStart[data.faceCluster[i] + 1];
    }
    for (int32_t c = 0; c < nCluster; ++c) {
        payload->clusterStart[c + 1] += payload->clusterStart[c];
    }
    // 域索引：同上
    for (int32_t d = 0; d <= nDomain; ++d) {
        payload->domainStart[d] = 0;
    }
    for (int32_t i = 0; i < nFace; ++i) {
        ++payload->domainStart[data.faceDomain[i] + 1];
    }
    for (int32_t d = 0; d < nDomain; ++d) {
        payload->domainStart[d + 1] += payload->domainStart[d];
    }
    // 落位游标：一次分配，簇与域各用一段（游标本身也是借用视图）
    const int32_t nCursor = nCluster + nDomain;
    int32_t* cursor = nullptr;
    if (nCursor > 0) {
        const XnStatus allocSt = XN_ARENA_NEW(arena, int32_t, nCursor, &cursor);
        if (allocSt != XN_OK) {
            return allocSt;
        }
        for (int32_t c = 0; c < nCluster; ++c) {
            cursor[c] = payload->clusterStart[c];
        }
        for (int32_t d = 0; d < nDomain; ++d) {
            cursor[nCluster + d] = payload->domainStart[d];
        }
    }
    for (int32_t i = 0; i < nFace; ++i) {
        const int32_t c = data.faceCluster[i];
        payload->clusterFaces[cursor[c]] = i;
        ++cursor[c];
    }
    for (int32_t i = 0; i < nFace; ++i) {
        const int32_t d = data.faceDomain[i];
        payload->domainFaces[cursor[nCluster + d]] = i;
        ++cursor[nCluster + d];
    }
    // 不可达报告：拷贝到 Arena（借用视图随 Arena 存活，不随调用方缓冲）
    if (nUnreach > 0) {
        XnUnreach* buf = nullptr;
        const XnStatus allocSt = XN_ARENA_NEW(arena, XnUnreach, nUnreach, &buf);
        if (allocSt != XN_OK) {
            return allocSt;
        }
        for (int32_t i = 0; i < nUnreach; ++i) {
            buf[i] = unreach[i];
        }
        payload->unreach = buf;
    } else {
        payload->unreach = nullptr;
    }
    payload->nFace    = nFace;
    payload->nCluster = nCluster;
    payload->nDomain  = nDomain;
    payload->nBase    = nBase;
    payload->nTop     = nTop;
    payload->nWall    = nWall;
    payload->nMach    = nMach;
    payload->nUnreach = nUnreach;
    return XN_OK;
}

// ── 取某分组的下标数组（`XN_FACEGRP_NONE` 恒为空组）─────────────────────
const int32_t* sGroupFaces(const XnGeomSetPayload* payload, XnFaceGroup group,
                           int32_t* outCount)
{
    switch (group) {
    case XN_FACEGRP_BASE:
        *outCount = payload->nBase;
        return payload->baseFaces;
    case XN_FACEGRP_TOP:
        *outCount = payload->nTop;
        return payload->topFaces;
    case XN_FACEGRP_WALL:
        *outCount = payload->nWall;
        return payload->wallFaces;
    case XN_FACEGRP_MACH:
        *outCount = payload->nMach;
        return payload->machFaces;
    default:
        *outCount = 0;
        return nullptr;
    }
}

// ── 两段式复制：容量不足写需求数并报溢出；其余失败不写出参 ───────────────
XnStatus sCopyIndexList(const int32_t* src, int32_t count, int32_t* dst, int32_t cap,
                        int32_t* n)
{
    if (count > cap) {
        *n = count;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < count; ++i) {
        dst[i] = src[i];
    }
    *n = count;
    return XN_OK;
}

// ── 取某簇 / 某域的面下标段（借用载荷内的紧凑数组）──────────────────────
XnStatus sCopySegment(const int32_t* start, const int32_t* faces, int32_t id,
                      int32_t* dst, int32_t cap, int32_t* n)
{
    const int32_t begin = start[id];
    const int32_t count = start[id + 1] - begin;
    if (count > cap) {
        *n = count;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < count; ++i) {
        dst[i] = faces[begin + i];
    }
    *n = count;
    return XN_OK;
}

}  // namespace

// ── 创建加工几何集合实体 ─────────────────────────────────────────────────
extern "C" XnStatus XnGeomSet_Create(int32_t part, XnHandle partBody, XnHandle sewBody,
                                    XnArena* arena, XnHandle* out)
{
    if (out == nullptr || arena == nullptr) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;                       // 分区号非负
    }
    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        return st;
    }
    // 体引用必须仍然活着：悬垂 ⇒ XN_STALE_HANDLE，跨区 ⇒ XN_WRONG_PARTITION
    void* raw = nullptr;
    st = XnStore_Lookup(partition, partBody, &raw);
    if (st != XN_OK) {
        return st;
    }
    if (sewBody != XN_HANDLE_NULL) {
        st = XnStore_Lookup(partition, sewBody, &raw);
        if (st != XN_OK) {
            return st;
        }
    }
    // 几何数据抓取：读取面清单与法向需要 XK（降级契约见 GeomSet.h 文件头）
    XnGeomSetData data = XnGeomSetData{};
    st = sFetchGeomData(partBody, arena, &data);
    if (st != XN_OK) {
        return st;                                 // 不建实体：几何集未成形不得报成功
    }
    // 建实体（体引用 + 视图指针；视图的存储在调用方 Arena 里）
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_GEOMSET,
                        static_cast<int64_t>(sizeof(XnGeomSetPayload)), &h);
    if (st != XN_OK) {
        return st;                                 // 配额不足 ⇒ XN_OOM
    }
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = static_cast<XnGeomSetPayload*>(raw);
    payload->magic   = kGeomSetMagic;
    payload->body    = partBody;
    payload->sewBody = sewBody;
    payload->tolEff  = data.tolEff;
    // 归并四组下标与簇 / 域索引；不可达报告由准备流水线的判定阶段带入
    // （缺口 ④：冻结的创建入口收不到已算好的报告，此处先按空报告建集）。
    st = sBuildViews(arena, data, 0, nullptr, payload);
    if (st != XN_OK) {
        (void)XnStore_Destroy(partition, h);       // 回收槽位，不留空洞实体
        return st;
    }
    *out = h;
    return XN_OK;
}

// ── 读取几何集合属性视图 ─────────────────────────────────────────────────
extern "C" XnStatus XnGeomSet_Ask(XnHandle h, XnGeomSet* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnGeomSet))) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnGeomSet));
    out->nFace      = payload->nFace;
    out->nCluster   = payload->nCluster;
    out->nDomain    = payload->nDomain;
    out->body       = payload->body;
    out->sewBody    = payload->sewBody;
    out->nBase      = payload->nBase;
    out->pad0       = 0;
    out->baseFaces  = payload->baseFaces;
    out->nTop       = payload->nTop;
    out->pad1       = 0;
    out->topFaces   = payload->topFaces;
    out->nWall      = payload->nWall;
    out->pad2       = 0;
    out->wallFaces  = payload->wallFaces;
    out->nMach      = payload->nMach;
    out->pad3       = 0;
    out->machFaces  = payload->machFaces;
    out->nUnreach   = payload->nUnreach;
    out->pad4       = 0;
    out->unreach    = payload->unreach;
    out->tolEff     = payload->tolEff;
    return XN_OK;
}

// ── 取某一语义分组下的面下标（两段式）──────────────────────────────────
extern "C" XnStatus XnGeomSet_AskGroupFaces(XnHandle h, XnFaceGroup group,
                                           int32_t* faces, int32_t cap, int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (faces == nullptr && cap > 0) {
        return XN_BAD_PARAM;                       // 有容量却无缓冲：调用方写错了
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;                                 // 失败不写 *n（17 篇 §3.1 主表）
    }
    const int32_t groupRaw = sEnumRaw(group);        // **按位取值**（不读枚举值）
    if (groupRaw == XN_FACEGRP_NONE) {
        *n = 0;                                    // 未分组面不落在任何分组视图里
        return XN_OK;
    }
    if (!sValidGroupRaw(groupRaw)) {
        return XN_BAD_PARAM;                       // 分组枚举越界
    }
    int32_t count = 0;
    const int32_t* src = sGroupFaces(payload, static_cast<XnFaceGroup>(groupRaw), &count);
    if (count == 0) {
        *n = 0;
        return XN_OK;
    }
    return sCopyIndexList(src, count, faces, cap, n);
}

// ── 取某一法向簇下的面下标（两段式）────────────────────────────────────
extern "C" XnStatus XnGeomSet_AskClusterFaces(XnHandle h, int32_t cluster,
                                             int32_t* faces, int32_t cap, int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (faces == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    if (cluster < 0 || cluster >= payload->nCluster) {
        return XN_BAD_PARAM;                       // 簇 id 越界
    }
    return sCopySegment(payload->clusterStart, payload->clusterFaces, cluster, faces,
                        cap, n);
}

// ── 取某一连通域下的面下标（两段式）────────────────────────────────────
extern "C" XnStatus XnGeomSet_AskDomainFaces(XnHandle h, int32_t domain,
                                            int32_t* faces, int32_t cap, int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (faces == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    if (domain < 0 || domain >= payload->nDomain) {
        return XN_BAD_PARAM;                       // 域 id 越界
    }
    return sCopySegment(payload->domainStart, payload->domainFaces, domain, faces,
                        cap, n);
}

// ── 查单个面的语义分组 ───────────────────────────────────────────────────
extern "C" XnStatus XnGeomSet_AskFaceGroup(XnHandle h, int32_t face, XnFaceGroup* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    if (face < 0 || face >= payload->nFace) {
        return XN_BAD_PARAM;                       // 面下标越界
    }
    // 四组视图两两不相交，故首个命中即答案（按组序确定性扫描）
    const XnFaceGroup order[4] = {XN_FACEGRP_BASE, XN_FACEGRP_TOP,
                                   XN_FACEGRP_WALL, XN_FACEGRP_MACH};
    for (int32_t g = 0; g < 4; ++g) {
        int32_t count = 0;
        const int32_t* src = sGroupFaces(payload, order[g], &count);
        for (int32_t i = 0; i < count; ++i) {
            if (src[i] == face) {
                *out = order[g];
                return XN_OK;
            }
        }
    }
    *out = XN_FACEGRP_NONE;                        // 未分组（人工剔除的面）
    return XN_OK;
}

// ── 取不可达特征报告（两段式）──────────────────────────────────────────
extern "C" XnStatus XnGeomSet_AskUnreach(XnHandle h, XnUnreach* buf, int32_t cap,
                                         int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    const int32_t count = payload->nUnreach;
    if (count > cap) {
        *n = count;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < count; ++i) {
        buf[i] = payload->unreach[i];
    }
    *n = count;
    return XN_OK;
}

// ── 删除几何集合实体 ─────────────────────────────────────────────────────
extern "C" XnStatus XnGeomSet_Delete(XnHandle h)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnGeomSetPayload* payload = nullptr;
    st = sLookupGeomSet(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 不级联：本体持有的 body / sewBody 是外部引用，删除几何集合不动 XK 几何
    return XnStore_Destroy(partition, h);
}

