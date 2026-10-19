/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   XRef.cpp
 *  模块:   core（L0 底座） / xref（外部引用桥）
 *  职责:   外部几何引用在分区实体表中的登记与解回
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是"引用"这条链的存储侧**：它把一条指向外部几何内核实体的引用
 *      登记进 XN 的分区实体表（`XN_STORE_BODY` 槽位），并能把它原样解回。
 *      载荷结构**只在实现侧**（`XRefPayload`），公共头 `XN/Core/XRef.h` 只承载
 *      与内核版本无关的定宽整数。
 *
 *      **为什么载荷要自带标记（magic + version）**：实体表只管槽位唯一与世代
 *      正确、**不解释载荷内容**（`XN/Core/Store.h:196-198`）。于是"有人用
 *      `XnStore_Create` 手工造了一个 `XN_STORE_BODY` 槽位并写了 32 字节垃圾"
 *      这件事在实体表看来完全合法。若解回时不校验标记，那串垃圾会被当成一个
 *      外部句柄交出去——**静默的错误引用**比报错坏得多。标记让这种状态可检出
 *      （返回 `XN_BAD_PARAM`），而不是被下游当成真几何去用。
 *
 *      **本文件不含任何外部几何内核的依赖**：登记与解回都只是**搬运数值**，
 *      不需要几何能力 ⇒ 在未接入几何内核的构型下**照常可用**，且**不**返回
 *      `XN_NOT_IMPLEMENTED`（`AGENTS.md` §3.4：不依赖几何内核的数据结构、簿记、
 *      判据必须真实实现，不得借"需要几何"整层掏空）。
 *      引用**指向的实体是否还活着**由消费方校验——本桥不拥有外部实体的生命
 *      周期，销毁引用实体不会释放外部几何体。
 *
 *      **载荷与公共头刻意不同构**：公共头是"搬运格式"（给调用方看的），载荷是
 *      "存储格式"（给实体表看的）。两者分开，将来载荷加字段时公共头的语义不必
 *      跟着变；公共头用 `structSize` 做版本门闩，载荷用 magic + version 做。
 *------------------------------------------------------------------------------
 *  依赖:   core/xref、core/store、core/thread、core/handle（同层向下，无环）
 *  导出:   XnBody_Attach、XnBody_Resolve
 *  不变量: 引用实体的类别恒为 XN_STORE_BODY；载荷的外部句柄一经登记不再改写；
 *          跨分区解析必返 XN_WRONG_PARTITION
 *  线程:   partition-confined（分区即锁域，实体表内部不加锁；调用线程须已绑定该分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（XK 接入阶段 1：外部引用桥；
 *                    `docs/XK接入评估.md` §⑥ 阶段 1「外部引用桥 + 有效容差」）
 *============================================================================*/
#include "XN/Core/XRef.h"

#include "XN/Core/Handle.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"

namespace {

// ── 引用载荷（存储格式；**只在实现侧**）─────────────────────────────────────
//
// 公共头 `XN/Core/XRef.h` 的 `XnXRef` 是"搬运格式"；这里的载荷是"存储格式"。
// 两者**刻意不同构**：载荷多带 magic + version，用来区分"本桥登记的引用"与
// "别人手工塞进 `XN_STORE_BODY` 槽位的一堆字节"（见文件头说明段）。
struct XRefPayload {
    uint32_t magic;       ///< 载荷标记（kXRefMagic）：非本桥载荷即拒绝解回
    uint32_t version;     ///< 载荷版本（kXRefVersion）：布局演进时递增
    int32_t  kind;        ///< 引用类别（`XnXRefKind`）
    int32_t  reserved0;   ///< 显式填充（保持 8 字节对齐；ABI 保留位，必须为 0）
    uint64_t xkHandle;    ///< 外部几何内核的实体句柄（不透明 64 位整数）
    uint32_t xkSession;   ///< 外部几何内核的会话号（0 = 未绑定）
    uint32_t xkPartition; ///< 外部几何内核的分区号（0 = 未绑定）
};

/// 载荷标记：ASCII "XFR0"（`XRef` + 版本 0 的魔数位）。非本桥写入的载荷必不匹配。
constexpr uint32_t kXRefMagic = 0x58465230u;

/// 载荷版本：布局变更时递增；不匹配即拒绝解回（不猜测、不兼容解读）。
constexpr uint32_t kXRefVersion = 1u;

}  // namespace

// ── 登记一条外部几何引用 ───────────────────────────────────────────────────
//
// 落点：分区实体表的 `XN_STORE_BODY` 槽位（**不新增实体类别**）。
// 载荷由分区私有 Arena 分配（零初始化），故本入口逐字段写满、不依赖初值。
XnStatus XnBody_Attach(XnPartition* part, const XnXRef* ref, XnHandle* out)
{
    if (part == nullptr || ref == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ref->structSize != static_cast<int32_t>(sizeof(XnXRef))) {
        return XN_BAD_PARAM;                   // 版本化门闩：布局不符即拒
    }
    if (ref->kind != XN_XREF_BODY && ref->kind != XN_XREF_MESH) {
        return XN_BAD_PARAM;                   // 类别未指定或非法
    }
    if (ref->xkHandle == 0u) {
        return XN_BAD_PARAM;                   // 空外部句柄不是一条引用
    }

    // 建槽：配额闸门在分配前生效（XN_OVERFLOW 不占槽位；XN_OOM 亦归还槽位）
    XnHandle h = XN_HANDLE_NULL;
    const XnStatus st = XnStore_Create(part, XN_STORE_BODY,
                                        static_cast<int64_t>(sizeof(XRefPayload)), &h);
    if (st != XN_OK) {
        return st;
    }

    // 取载荷指针并写满：实体表不解释载荷内容，载荷结构由本桥定义
    void* raw = nullptr;
    const XnStatus stLook = XnStore_Lookup(part, h, &raw);
    if (stLook != XN_OK) {
        // 理论不可达（槽位刚建）：真发生了就回收槽位，不留半成品实体
        (void)XnStore_Destroy(part, h);
        return stLook;
    }
    XRefPayload* payload = static_cast<XRefPayload*>(raw);
    payload->magic       = kXRefMagic;
    payload->version     = kXRefVersion;
    payload->kind        = ref->kind;
    payload->reserved0   = 0;
    payload->xkHandle    = ref->xkHandle;
    payload->xkSession   = ref->xkSession;
    payload->xkPartition = ref->xkPartition;

    *out = h;
    return XN_OK;
}

// ── 解回一条外部几何引用 ───────────────────────────────────────────────────
//
// 三道闸门，顺序即成本递增：① 跨区引用拦截（放行会让调用方读到别处的实体，
// 且无异常、无越界、无告警）② 类别核对（不是引用实体就报错，不猜）③ 载荷
// 标记核对（不是本桥登记的载荷就报错，不解读）。
// **失败路径不改写调用方出参**：一切失败都在写 `*out` 之前返回。
XnStatus XnBody_Resolve(const XnPartition* part, XnHandle xref, XnXRef* out)
{
    if (part == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnXRef))) {
        return XN_BAD_PARAM;                   // 版本化门闩：布局不符即拒
    }

    // ① 跨区引用拦截（句柄分区域与所在分区必须一致）
    const XnStatus stPart = XnThread_CheckPartition(part, XN_HANDLE_PARTITION(xref));
    if (stPart != XN_OK) {
        return stPart;                         // XN_WRONG_PARTITION
    }

    // ② 类别核对：引用实体必须是 XN_STORE_BODY
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus stCls = XnStore_ClassOf(part, xref, &cls);
    if (stCls != XN_OK) {
        return stCls;                          // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    if (cls != XN_STORE_BODY) {
        return XN_BAD_PARAM;                   // 不是引用实体（不解读、不改写出参）
    }

    // ③ 取载荷并核对标记
    void* raw = nullptr;
    const XnStatus stLook = XnStore_Lookup(part, xref, &raw);
    if (stLook != XN_OK) {
        return stLook;                         // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    const XRefPayload* payload = static_cast<const XRefPayload*>(raw);
    if (payload->magic != kXRefMagic || payload->version != kXRefVersion) {
        return XN_BAD_PARAM;                   // 载荷不是本桥登记的（拒绝解读）
    }

    out->kind        = payload->kind;
    out->xkHandle    = payload->xkHandle;
    out->xkSession   = payload->xkSession;
    out->xkPartition = payload->xkPartition;
    return XN_OK;
}
