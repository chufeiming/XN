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
 *      **诚实桩原则**：本工程以 `-DXN_WITH_XK=OFF` 构建，XK 的面遍历与法向
 *      提取**不可用**。`XnGeomSet_Create` 需要读取 XK 实体（面清单与法向），
 *      故按冻结契约（`GeomSet.h` 的降级契约）返回 `XN_NOT_IMPLEMENTED`（Core
 *      段、MILD 级）。**绝不**用假面数 / 随机法向糊过去——几何集未建成却报
 *      成功，会让上层以为可以出刀路。纯读取本层已建索引的入口（`Ask*` /
 *      `Delete`）**完全不受影响**，已按契约实现。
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
 *      2026-10-19  rev1  初版（W20b 实现组：分组 / 簇 / 域簿记与全部查询入口
 *                    实现，实体创建按冻结契约降级为 XN_NOT_IMPLEMENTED）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"

namespace {

// ── 载荷判别魔数（与去特征判定载荷区分，见文件头缺口 ①）─────────────────
constexpr int64_t kGeomSetMagic = 0x584E5F4745534554LL;  ///< "XN_GSET"

// ── 语义分组的合法取值（`XN_FACEGRP_NONE` 不落在任何分组视图里）──────────
bool sValidGroup(XnFaceGroup group)
{
    switch (group) {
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

// ── 抓取零件的逐面分类数据（**唯一的几何依赖环节**）─────────────────────
//
// 接上 XK 后要做的事（《04 篇》§4.1 的三级识别算法）：
//   ① 法向聚类：按外法向把面聚成簇，判据是角度容差（角度容差与长度容差分开
//      存放，不自行计算——容差只来自 XK 的有效容差族）；
//   ② 面积过滤：丢弃面积小于最小面面积的簇；
//   ③ 连通合并：法向相邻且面积达标的簇合并为一个基准面集；
//   ④ 语义分类：按与毛坯主轴的夹角与到边界的距离打 BASE / TOP / WALL / MACH
//      标签，并给出连通域 id。
// 输出的三个逐面数组由本函数持有（借用视图），有效容差同样取自 XK。
// 几何缺席时**如实降级**——不臆造法向、面积与分组标签。
XnStatus sFetchGeomData(XnHandle partBody, XnGeomSetData* out)
{
    (void)partBody;
    (void)out;
    return XN_NOT_IMPLEMENTED;                    // 缺 XK 的面遍历与法向提取
}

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
    st = sFetchGeomData(partBody, &data);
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
    if (group == XN_FACEGRP_NONE) {
        *n = 0;                                    // 未分组面不落在任何分组视图里
        return XN_OK;
    }
    if (!sValidGroup(group)) {
        return XN_BAD_PARAM;                       // 分组枚举越界
    }
    int32_t count = 0;
    const int32_t* src = sGroupFaces(payload, group, &count);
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
