/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Prep.cpp
 *  模块:   geomprep（L4 几何准备） / prep（几何准备流水线编排）
 *  职责:   七阶段准备流水线的编排、默认选项族与生效容差族
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是编排面，不是几何算法面**（《04 篇》§3.1 / §3.2）：缝合走 XK
 *      缝合算子、判定走本层去特征入口、毛坯走本层毛坯入口、面合并的分级提交
 *      是本层唯一的自研保形逻辑。本文件只做三件事：给出**可复现的默认值**、
 *      给出**阶段次序与失败分档的落点**、以及在几何能力缺席时**如实降级**。
 *
 *      **诚实桩原则（本组最关键的纪律）**：本工程当前以 `-DXN_WITH_XK=OFF`
 *      构建，XK 的几何能力（面遍历、法向聚类、缝合/治愈、布尔差集、网格化）
 *      **不可用**。凡**必须**做真实几何运算的入口一律返回
 *      `XN_NOT_IMPLEMENTED`（Core 段、MILD 级），并在下段逐条登记缺哪一块
 *      能力、接上 XK 后要做什么。
 *      **绝不**用假数据糊过去：几何准备未完成却报成功，会让上层以为可以出
 *      刀路——那是最坏的一种半成品（《04 篇》§2.1 的核心裁决同源）。
 *      ※ **例外（2026-10-20，XK 接入阶段 1）**：`XnPrep_AskTol` 在链接几何
 *        内核的构型下**已真实实现**（取 XK 的有效容差），未链接时仍是
 *        `XN_NOT_IMPLEMENTED`——**降级契约按构型切换，不是有条件的假成功**。
 *
 *      **XK 能力缺口清单**（本文件涉及的三个入口，逐条对应《04 篇》）：
 *        ① `XnPrep_AskTol`：**已接入**（2026-10-20）——链接几何内核时走 XK 的
 *           有效容差算子（`XkTol_Effective`），本层的 `tolEff` **只消费、不
 *           自行计算**（《04 篇》§3.3：容差只有一个来源）；没有它就没有
 *           `tCam`，整条流水线的离散公差无从谈起。
 *        ② `XnPrep_CheckStock`：缺 **XK 的零件包围盒与粗网格体积**（面遍历 +
 *           网格化）。快检三步（包围盒比对 / 余量下界 / 体积粗估）全部落在
 *           XK 侧；毛坯侧的包围盒本层可算，但**没有零件包围盒就无从比对**。
 *        ③ `XnGeomPrep_Build`：缺 **XK 的缝合 / 治愈 / 网格化算子**与本层的
 *           缝合候选配对生成（BVH 最近点粗筛 + 精确最近点定间隙）。七阶段
 *           里有六阶段依赖它（仅"毛坯快检"的毛坯侧可算）。
 *
 *      **不依赖几何的部分已完整实现**：默认选项族是纯值函数，与 XK 无关，
 *      照常可用；它同时是**上层填参的参照**（"我传了 0"与"我没填"必须可
 *      区分，故默认项由本入口**整体给出**而不是惰性填空）。
 *
 *      **容差族里两个字段在本阶段取不到值（契约缺口，如实登记）**：
 *        ① `tSurface`（表面质量公差）：`XnPrepOpts` **没有**该字段（已冻结，
 *           不可加），而表面质量公差是 L6 的**验收指标**（03 篇 §6.3），不是
 *           本层的输入 ⇒ 记 0，语义为"不参与合成"（`tCam = max(tolEff,
 *           tChord)`）。
 *        ② `minWallTol`（缝合容差下限 = 零件最小壁厚 × 1e-3）：最小壁厚是
 *           **几何量**，须经 XK 的面遍历才算得出（阶段 2 的几何准备才有）
 *           ⇒ 记 0，语义为"下限未施加"，故"缝合容差 < 壁厚下限"的冲突检查
 *           在本阶段**恒不触发**。
 *        两处都**不臆造数值**（AGENTS.md §3.4）：记 0 是"未取到"的诚实标记，
 *        不是"零公差"。**待裁**：是否给 `XnPrepTol` 追加表面质量公差与最小
 *        壁厚字段（公共头追加，须走 api-review）。
 *
 *      **XK 失败码的映射规则**：XK 与 XN 的状态码是两个**独立**的编号空间
 *      （段号与段内序号各自维护），故本文件按**语义等价**逐条映射（见
 *      `sMapXkStatus`）；XK 侧无对等项的失败一律上抛**段码** `XN_PREP_FAULT`。
 *      **不静默降级**：XK 失败绝不改写成成功，也不重试掩盖（AGENTS.md §3.3）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/store、core/thread、core/xref、
 *          geomprep/prep（prep.h 已含 geomprep/stock）
 *  导出:   XnPrep_AskDefaults、XnPrep_AskTol、XnPrep_CheckStock、XnGeomPrep_Build
 *  不变量: 默认选项的字段值与《04 篇》§4.1（分界角、最小面面积）与
 *          §5.2（余量分配）的工程默认值一致；`tCam == max(tolEff, tChord, tSurface)`
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  `XnPrep_AskTol` 接入几何内核（XK 接入阶段 1）：链接
 *                    XK 时经外部引用桥（`XN/Core/XRef.h`）取 XK 有效容差
 *                    （`XkTol_Effective`），未链接时仍 `XN_NOT_IMPLEMENTED`
 *                    （诚实桩，按构型切换，非有条件的假成功）
 *      2026-10-19  rev1  初版（L4 几何准备 + L5 工艺建模实现组：默认值完整实现，
 *                    三个几何依赖入口按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"

#include "XN/GeomPrep/Prep.h"

#ifdef XN_HAVE_XK
#include "XK/Math/Tol.h"
#include "XK/Session/Partition.h"
#include "XK/Session/Session.h"
#endif

namespace {

// ── 几何准备默认参数族（《04 篇》§4.1 的分界角与面积阈）──────────────────
//
// 这些常量是**工程默认值**而非魔法数：底面/侧壁分界角取 15°、最小面面积取
// 0.5mm²，与《04 篇》§4.1 的分级识别算法一致。放在文件作用域是为了让
// 默认值有唯一出处——散落在多个函数里的同一常量迟早会漂移。
constexpr double kDefaultBaseAngleDeg = 15.0; ///< 底面/侧壁分界角（度）
constexpr double kDefaultMinFaceArea  = 0.5;  ///< 最小面面积（mm²）

}  // namespace

// ── 取几何准备选项的默认值 ───────────────────────────────────────────────
//
// 纯值函数：不触碰实体表、不依赖几何内核，故在无 XK 构型下**完全可用**。
XnStatus XnPrep_AskDefaults(XnPrepOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize   = static_cast<int32_t>(sizeof(XnPrepOpts));
    opts->doCheckStock = 1;                    // 毛坯快检默认开（毫秒级拦截）
    opts->doMerge      = 1;                    // 同族面合并默认开
    opts->doDefeature  = 1;                    // 不可达报告默认开
    opts->doTessellate = 0;                    // 离散默认关（只服务 L9 与快检）
    opts->keepLog      = 0;                    // 逐阶段日志默认关
    opts->sewTol       = 0.0;                  // <= 0 = 取 XK 有效容差
    opts->mergeTol     = 0.0;                  // <= 0 = 取 sewTol
    opts->baseAngleDeg = kDefaultBaseAngleDeg;
    opts->minFaceArea  = kDefaultMinFaceArea;
    opts->chordTol     = 0.0;                  // <= 0 = 按 tCam 继承
    opts->arena        = nullptr;              // 空 = 分区默认 Arena
    return XN_OK;
}

#ifdef XN_HAVE_XK
namespace {

// ── 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致 ─────────────
//
// 分区对象只能经**绑定关系**取：本引擎不设全局上下文注册表（`XN/Core/Store.h`
// 的说明段），故"分区号 → 分区对象"这条路上唯一的入口是 `XnThread_Current`。
// 与 `src/Setup/Setup.cpp` 的同名辅助同一口径。
XnStatus sResolvePartition(int32_t part, XnPartition** out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* bound = nullptr;
    const XnStatus st = XnThread_Current(&bound);
    if (st != XN_OK) {
        return st;
    }
    if (bound == nullptr) {
        return XN_WRONG_PARTITION;              // 线程未绑定分区
    }
    int32_t id = 0;
    const XnStatus stId = XnThread_PartitionId(bound, &id);
    if (stId != XN_OK) {
        return stId;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;              // 传入的分区号与线程绑定的不是同一个
    }
    *out = bound;
    return XN_OK;
}

// ── XK 状态码 → XN 状态码（语义等价逐条映射）─────────────────────────────
//
// 两套状态码是**独立**的编号空间（段号与段内序号各自维护），故按语义等价
// 映射；XK 侧无对等项的失败上抛段码 `XN_PREP_FAULT`（不吞、不改写成成功）。
//
// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局开
//    `-Wold-style-cast -Werror` ⇒ 在**非系统头**引入路径下展开这些宏会命中
//    该告警（CMake 对 imported target 的默认是**系统头**，故正式构建不报；
//    单文件校验用普通 `-I` 时会报）。诊断点在 **XK 的头里**，不在 XN 的代码
//    里，故此处**局部**抑制，只覆盖本文件里两处引用 XK 状态宏的函数（XN 侧的
//    同类问题有 `XN_CAST` 助手，见 `XN/Core/Status.h`；XK 侧没有对应助手，
//    本文件是消费方）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif
XnStatus sMapXkStatus(XkStatus st)
{
    switch (st) {
        case XK_OK:              return XN_OK;
        case XK_BAD_PARAM:       return XN_BAD_PARAM;
        case XK_OOM:             return XN_OOM;
        case XK_STALE_HANDLE:    return XN_STALE_HANDLE;
        case XK_WRONG_PARTITION: return XN_WRONG_PARTITION;
        case XK_NOT_IMPLEMENTED: return XN_NOT_IMPLEMENTED;
        case XK_OVERFLOW:        return XN_OVERFLOW;
        default:                 return XN_PREP_FAULT;
    }
}

// ── 向 XK 取本体的生效容差 ────────────────────────────────────────────────
//
// **容差只有一个来源**（《04 篇》§3.3）：取引用所属 XK 分区的生效容差——
// XK 的分区精度自带"分区自有覆盖 + 会话级回退"（`XkPartition_AskPrecision`），
// 正是"本分区粗精度试算、另一分区精精度定型"的正规入口。引用未登记分区时
// 取会话容差。**XN 不自行计算容差**；也**不在分区查询失败时偷偷改用会话容差**
// ——那会把"分区已销毁"这条真实故障掩盖成另一个数（AGENTS.md §3.3）。
XnStatus sAskXkTolerance(const XnXRef* ref, XkTol* out)
{
    if (ref->xkPartition != 0u) {
        int own = 0;
        const XkStatus st = XkPartition_AskPrecision(
            static_cast<XkPartition>(ref->xkPartition), out, &own);
        if (st == XK_OK) {
            return XN_OK;
        }
        return sMapXkStatus(st);
    }
    if (ref->xkSession != 0u) {
        const XkStatus st = XkSession_AskPrecision(
            static_cast<XkSession>(ref->xkSession), out);
        if (st == XK_OK) {
            return XN_OK;
        }
        return sMapXkStatus(st);
    }
    return XN_BAD_PARAM;    // 引用未绑定外部会话/分区 ⇒ 无从取容差
}
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

}  // namespace
#endif  // XN_HAVE_XK

// ── 查询本体的生效容差族 ─────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：有效容差来自 XK，本层只消费不计算
// （《04 篇》§3.3）。没有 XK 的有效容差算子 ⇒ 本入口无法给出 `tolEff`，故
// 返回 `XN_NOT_IMPLEMENTED`（MILD 级）——**不**用臆造的容差填出参。
// **链接几何内核后**：走 `XnBody_Resolve` 解回外部引用 → 向 XK 取生效容差
// → 合成 `tCam = max(tolEff, tChord, tSurface)`；壁厚下限的校验因缺最小壁厚
// （几何量）在本阶段不触发（见文件头说明段的契约缺口登记）。
//
// **失败路径不改写调用方出参**（AGENTS.md §3.3）：除成功外，`*out` 的任何
// 字段都不被改写。
XnStatus XnPrep_AskTol(int32_t part, XnHandle body, const XnPrepOpts* opts,
                       XnPrepTol* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnPrepTol))) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;                    // 分区号非负（Thread.h）
    }
#ifndef XN_HAVE_XK
    (void)body;                                 // 未接几何内核：容差无从取起
    (void)opts;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 有效容差算子
#else
    // ① 解析分区：分区对象只能经线程绑定关系取（不设全局上下文注册表）
    XnPartition* partObj = nullptr;
    XnStatus st = sResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;                              // XN_WRONG_PARTITION 等
    }

    // ② 解回外部引用：世代校验、分区校验、类别核对都在桥内完成
    XnXRef ref;
    ref.structSize  = static_cast<int32_t>(sizeof(XnXRef));
    ref.kind        = XN_XREF_NONE;
    ref.xkHandle    = 0u;
    ref.xkSession   = 0u;
    ref.xkPartition = 0u;
    st = XnBody_Resolve(partObj, body, &ref);
    if (st != XN_OK) {
        return st;                              // XN_STALE_HANDLE / XN_WRONG_PARTITION / XN_BAD_PARAM
    }
    if (ref.kind != XN_XREF_BODY) {
        return XN_BAD_PARAM;                    // 不是体引用（不解读、不改写出参）
    }

    // ③ 向 XK 取生效容差（**唯一来源**；XN 不自行计算）
    XkTol tol = XkTol_Default();
    st = sAskXkTolerance(&ref, &tol);
    if (st != XN_OK) {
        return st;                              // 如实上抛（不降级、不重试）
    }
    const double tolEff = XkTol_Effective(&tol);
    if (!(tolEff > 0.0)) {
        return XN_PREP_FAULT;                   // 容差非法（<= 0）
    }

    // ④ 合成容差族：tCam = max(tolEff, tChord, tSurface)
    //    `tChord` 未单独指定（<= 0）时按 `tCam` 继承（`XnPrepOpts.chordTol` 契约）。
    const double tSurface = 0.0;                // 本层无来源（见文件头契约缺口登记）
    const double chordTol  = (opts != nullptr) ? opts->chordTol : 0.0;
    double tChord = (chordTol > 0.0) ? chordTol : 0.0;
    double tCam = tolEff;
    if (tChord > tCam) {
        tCam = tChord;
    }
    if (tSurface > tCam) {
        tCam = tSurface;
    }
    if (tChord <= 0.0) {
        tChord = tCam;                          // 未单独指定 ⇒ 按 tCam 继承
    }

    // ⑤ 缝合容差下限校验：下限 = 零件最小壁厚 × 1e-3（《04 篇》§3.3）
    //    最小壁厚是几何量 ⇒ 本阶段取不到（记 0 ⇒ 校验恒不触发，**不臆造**）。
    const double minWallTol = 0.0;
    const double sewTol = (opts != nullptr && opts->sewTol > 0.0) ? opts->sewTol : tolEff;
    if (minWallTol > 0.0 && sewTol < minWallTol) {
        return XN_PREP_FAULT;                   // 缝合容差低于最小壁厚下限
    }

    out->tolEff     = tolEff;
    out->tChord     = tChord;
    out->tSurface   = tSurface;
    out->tCam       = tCam;
    out->minWallTol = minWallTol;
    return XN_OK;
#endif
}

// ── 毛坯干涉快检（流水线的 CHECK_STOCK 阶段独立出口）──────────────────────
//
// **降级点**：快检的**零件侧**输入（零件包围盒、零件到毛坯边界的最小距离、
// 零件体积粗估）全部需要 XK 的面遍历与网格化；毛坯侧的包围盒本层可算，
// 但**没有零件包围盒就无从比对**，故整体降级。
// 接上 XK 后要做的事：三步上界近似（包围盒比对 / 余量下界 / 体积粗估），
// 越界即 `XN_PREP_FAULT`，余量不足与体积比 > 0.98 走告警而不失败。
XnStatus XnPrep_CheckStock(int32_t part, XnHandle partBody, const XnStock* stock,
                           const XnPrepOpts* opts, XnPrepStockCheck* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnPrepStockCheck))) {
        return XN_BAD_PARAM;
    }
    if (part < 0 || stock == nullptr) {
        return XN_BAD_PARAM;
    }
    (void)partBody;
    (void)opts;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的零件包围盒与粗网格体积
}

// ── 执行几何准备流水线 ───────────────────────────────────────────────────
//
// **降级点**：七阶段里只有"毛坯快检"的毛坯侧不依赖 XK，其余六阶段（缝合 /
// 合并 / 去特征 / 基准面提取 / 离散 / 组装）全部需要 XK 的几何算子。本入口
// 连带 `XnGeomSet_Create` 一并降级，故本构型下**不存在**几何集合实体。
// 接上 XK 后要做的事：按 CHECK_STOCK → SEW → MERGE → DEFEATURE → EXTRACT
// → TESSELLATE → ASSEMBLE 的固定次序执行，逐阶段记录状态与容差；hard 失败
// 终止并上抛、soft 失败记录后继续、warn 成功执行并带告警（《04 篇》§3.1）。
XnStatus XnGeomPrep_Build(int32_t part, XnHandle partBody, const XnStock* stock,
                          const XnPrepOpts* opts, XnPrepReport* rep)
{
    if (rep == nullptr ||
        rep->structSize != static_cast<int32_t>(sizeof(XnPrepReport))) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    (void)partBody;
    (void)stock;
    (void)opts;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 的缝合/合并/离散算子与本层配对生成
}
