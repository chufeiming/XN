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
 *      构建，XK 的几何能力（面遍历、法向聚类、缝合/治愈、布尔差集、网格化、
 *      有效容差）**不可用**。凡**必须**做真实几何运算的入口一律返回
 *      `XN_NOT_IMPLEMENTED`（Core 段、MILD 级），并在下段逐条登记缺哪一块
 *      能力、接上 XK 后要做什么。
 *      **绝不**用假数据糊过去：几何准备未完成却报成功，会让上层以为可以出
 *      刀路——那是最坏的一种半成品（《04 篇》§2.1 的核心裁决同源）。
 *
 *      **XK 能力缺口清单**（本文件涉及的三个入口，逐条对应《04 篇》）：
 *        ① `XnPrep_AskTol`：缺 **XK 的有效容差查询**（XK 侧的有效容差算子）。
 *           本层的 `tolEff` **只消费、不自行计算**（《04 篇》§3.3：容差只有
 *           一个来源）；没有它就没有 `tCam`，整条流水线的离散公差无从谈起。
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
 *------------------------------------------------------------------------------
 *  依赖:   core/status、geomprep/prep（prep.h 已含 geomprep/stock）
 *  导出:   XnPrep_AskDefaults、XnPrep_AskTol、XnPrep_CheckStock、XnGeomPrep_Build
 *  不变量: 默认选项的字段值与《04 篇》§4.1（分界角、最小面面积）与
 *          §5.2（余量分配）的工程默认值一致
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L4 几何准备 + L5 工艺建模实现组：默认值完整实现，
 *                    三个几何依赖入口按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Status.h"

#include "XN/GeomPrep/Prep.h"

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

// ── 查询本体的生效容差族 ─────────────────────────────────────────────────
//
// **降级点**：有效容差来自 XK，本层只消费不计算（《04 篇》§3.3）。
// 缺少 XK 的有效容差算子 ⇒ 本入口无法给出 `tolEff`，故返回
// `XN_NOT_IMPLEMENTED`（MILD 级）——**不**用臆造的容差填出参。
// 接上 XK 后要做的事：取 XK 的有效容差 → 按本层下限规则（缝合容差不得小于
// 零件最小壁厚的千分之一）校验 → 合成 `tCam = max(tolEff, tChord, tSurface)`。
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
    (void)body;                                 // 句柄校验在接上 XK 后随容差查询一并做
    (void)opts;
    return XN_NOT_IMPLEMENTED;                  // 缺 XK 有效容差算子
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
