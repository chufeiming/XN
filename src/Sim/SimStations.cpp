/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   SimStations.cpp
 *  模块:   src / Sim（L9 仿真与验证）/ stations（门面级多工位入口）
 *  职责:   仿真门面的**多工位**入口 `XnSim_RunStations`（逐工位的包络与刃径判过切）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么单独一个 TU**（W231 / 性能债 K-06）：W131 把这条**追加式**的
 *      多工位门面入口写进了 `src/Sim/Sim.cpp` ⇒ 该 TU 里 `sRunTimeline` /
 *      `sToolpathExtent` / `sCountStations` / `sPrepareStations` /
 *      `sJudgeStations` 这 **5 个热路径助手**由"各只被调用一次"变成"各被调用
 *      两次" ⇒ GCC 的 `-finline-functions-called-once`（**只对内部链接且本 TU
 *      内只被调用一次的函数生效**）不再适用 ⇒ 5 个助手被编译成独立的
 *      `.part.0` 克隆、`XnSim_Run` 走真实调用 ⇒ K-06 的指令 **+8.79%** /
 *      分支 **+37.74%**（相对同源锚 `d32d249`；W226 已用确定性计数器双向证明
 *      **被执行到的函数体逐字节相同** ⇒ 纯代码生成副作用，非"多做了工作"）。
 *      ⇒ 本波把本入口**整个搬到独立 TU** ⇒ 两个 TU 里那 5 个助手各自
 *      **只被调用一次** ⇒ 内联恢复 ⇒ 增量回落。
 *      ⇒ **共享件的实现**在层内内部头 `src/Sim/SimFacade.h`（**每个 TU 一份
 *      私有副本** ⇒ 各自满足"内部链接 + 调用一次"）。
 *
 *      **零行为变化**：本文件的函数体与 `Sim.cpp` 拆分前**逐字相同**（只多了
 *      命名空间限定前缀）⇒ 判据、错误码、覆盖位语义、失败路径的出参处置
 *      **一字未改**；**公共头零改动** ⇒ 零 ABI。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、tool/tool、
 *           machine/machine、motion/toolpath、setup/setup、setup/stockquery、
 *           sim/sim、sim/remove、sim/remove（`XnRemove_Apply`）
 *  导出:   XnSim_RunStations
 *  不变量: 成功路径下 `out[]` / `rep` / 命中缓冲被完整写入；失败路径不改写调用方
 *          出参（`rep->fault` 作为失败原因出参除外）；同一输入两次跑**逐位相同**
 *          （P6）；工位数必须与刀路里的 `XN_LINK_STATION` 标记数相符
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *  变更:
 *      2026-10-22  rev1  **W231：从 `src/Sim/Sim.cpp` 拆出**（性能债 K-06 的主修法）
 *              ——**只搬不改**：函数体与 Doxygen 逐字搬迁，助手调用点只加命名空间
 *              限定前缀 ⇒ 行为逐位不变；**唯一**的效果是让 `XnSim_Run` 所在的 TU
 *              恢复"热路径助手整体内联"的代码生成形态。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Remove.h"

/* **层内内部头**（门面的**跨 TU 共享内部件**；**非公共头** ⇒ 不进 ABI 面）：
   引用方式用**尖括号**（`src/` 已在各层目标的私有 include 路径上 ⇒ 路径与 CWD
   无关，且不进 lint / depscan 的引号 include 扫描）⇒ 同款机制见
   `src/Sim/StationIndex.h`（W146 建）。 */
#include <Sim/SimFacade.h>

#include <cmath>
#include <math.h>
#include <string.h>

/**
 * @brief 仿真门面的**多工位**版本：过切校核按**每工位的包络与刃径**逐工位判。[STABLE]
 * @param[in,out] req 请求（`structSize` 必须为 `sizeof(XnSimStationsReq)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`part < 0` / `nStations < 0` / `out == NULL` 而 `outCap > 0`
 *         / `outCap < nStations` / `structSize` 不符）。
 * @retval XN_STALE_HANDLE 句柄悬空（`op` / `mach` / 工序的 `tool` / 工位的 `tool`）——
 *         **原样传播**（与 `XnSim_Run` / `XnSim_CheckGougeEx` /
 *         `XnSim_CheckGougeStations` **同款口径**：D-58 / D-69 ——"**属别的分区**"
 *         （`XN_WRONG_PARTITION`）与"**未登记**"（`XN_STALE_HANDLE`）是**两回事**，
 *         **不得**归一）。
 * @note **旧入口 `XnSim_Run` 一个字节未改**（仍是"一份包络/一把刀"的单工位用法）。
 * @note **覆盖位沿用「全检语义」**（D-156 ①）：只有**每个工位段都判过**
 *       （`out[i].judged == 1`）才置 `XN_CLASHCOV_GOUGE_STOCK`；否则**不置位**
 *       ⇒ 调用方**不得**把"没有命中"读成"没切坏"。
 * @note **逐工位缺包络或缺刀** ⇒ 该工位 `judged = 0`、**不判**；汇总覆盖位**不置位**；
 *       `rep->nSkipped += 1`（**归因不可得**）。
 * @note **本入口只改"过切"这一段**：工时与材料**仍按整条刀路**算一次
 *       （逐工位工时/材料属**另一波**——先裁工时口径统一，见 23 篇 D-164）。
 * @note **门面级**的多工位入口：**复用** W123 的逐工位内核（`sCountStations` /
 *       `sPrepareStations` / `sJudgeStations` **一字未改**）⇒ 逐工位判定与
 *       `XnSim_CheckGougeStations` **逐位一致**（**同一套判据**，不另写一套）。
 * @note **工位数**：由 IR 的 `XN_LINK_STATION` 标记**自数**（**不依赖** L8；口径与
 *       L8 **一致**：标记之前 = −1、标记本身及其后 = 该工位号，0 起）⇒ **零标记**
 *       ⇒ 整条刀路归**工位 0**（工位数 = 1）；**n 个标记 = n 个工位** ⇒
 *       `nStations` **必须**等于该工位数（不符 ⇒ `XN_BAD_PARAM`，**不裁剪、不投影、
 *       不静默忽略**——否则会有工位段**无人判**而覆盖位仍置位 ⇒ 谎报"已检且干净"）。
 * @note **命中缓冲**沿用门面的 `opts->hits` / `opts->capHits`（与 `XnSim_Run`
 *       **同款口径**）；容量不足 ⇒ **截断** + `rep->fault = XN_SIM_MEMORY`
 *       （**返回码仍是成功**）⇒ 命中数与 `maxGouge` **只覆盖已写入**的条目。
 * @note **失败路径不改写调用方出参**：`out` / 命中缓冲**逐字节未改写**
 *       （**预检遍零写入**；判定遍**不再失败** ⇒ 无半写）。
 * @note **`rep->fault` 是"失败原因出参"**（**契约的一部分**）：空刀路 ⇒
 *       `XN_SIM_INPUT`、体素分辨率过高 ⇒ `XN_SIM_MEMORY`（**与 `XnSim_Run` 同款**）
 *       ⇒ **写它不违反**"失败路径不改写调用方出参"——那条纪律指的是**其它**出参，
 *       **不含**失败原因出参。`rep` 的**其它**字段在失败路径上**逐字节未改写**。
 */
XnStatus XnSim_RunStations(XnSimStationsReq* req)
{
    // ══ 预检遍（**除失败原因出参 `rep->fault` 外零写入**：不碰 `out` / 命中缓冲，
    //    `rep` 的**其它**字段也不碰）═════════════════════════════════════════════
    if (req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnSimStationsReq))) {
        return XN_BAD_PARAM;
    }
    if (req->part < 0) {
        return XN_BAD_PARAM;
    }
    if (req->nStations < 0 || req->outCap < 0) {
        return XN_BAD_PARAM;
    }
    if (req->tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->stations == nullptr && req->nStations > 0) {
        return XN_BAD_PARAM;
    }
    if (req->out == nullptr && req->outCap > 0) {
        return XN_BAD_PARAM;   // 容量非零却无缓冲：自相矛盾
    }
    if (req->out != nullptr && req->outCap < req->nStations) {
        return XN_BAD_PARAM;   // 逐工位结果**不可截断**（截断 ⇒ "哪些工位判过"看不见）
    }
    if (req->rep != nullptr &&
        req->rep->structSize != static_cast<int32_t>(sizeof(XnSimReport))) {
        return XN_BAD_PARAM;
    }
    const XnSimOpts* opts = req->opts;
    const XnStatus stHits = xn_sim_facade::sCheckHitsBuffer(opts);
    if (stHits != XN_OK) {
        return stHits;
    }
    // ── 并行档位：本门面**只有串行档** ⇒ 请求并行档时**显式拒绝**（同 `XnSim_Run`）
    if (opts != nullptr && opts->parallel > 1) {
        return XN_NOT_IMPLEMENTED;  // 失败路径：不改写调用方出参
    }
    if (opts != nullptr && opts->voxel < 0) {
        return XN_BAD_PARAM;        // 非法分辨率（负值）：在动手之前就拒
    }
    /* **第三类浮点入参（D-94）·进给倍率**：本门面**读** `opts->feedOverride`
       （`sRunTimeline` → `sEffectiveFeed`）⇒ 非有限时的后果是**静默的错数** ⇒
       非有限 ⇒ `XN_BAD_PARAM`（**不夹值、不换缺省**；与 `XnSim_Run` **同款判据**）。
       判据置于**任何落笔之前** ⇒ `out` / `rep` 一个字节都不动。 */
    if (opts != nullptr && !std::isfinite(opts->feedOverride)) {
        return XN_BAD_PARAM;
    }
    if (req->op != XN_HANDLE_NULL && XN_HANDLE_PARTITION(req->op) != req->part) {
        return XN_WRONG_PARTITION;
    }
    if (req->mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(req->mach) != req->part) {
        return XN_WRONG_PARTITION;
    }
    if (XnToolpath_Count(req->tp) <= 0) {
        /* **空刀路 ⇒ `XN_SIM_INPUT`**（与 `XnSim_Run` **同款**）：`rep->fault` 是
           **失败原因出参**（契约的一部分）⇒ **写它不违反**"失败路径不改写调用方
           出参"（那条纪律指的是**其它**出参）。其余出参（`out` / 命中缓冲）**仍
           不改写**。 */
        if (req->rep != nullptr) {
            req->rep->fault = XN_SIM_INPUT;  // 空刀路：失败**原因出参**
        }
        return XN_SIM_FAULT;
    }

    // ── 机床（可空）：快移速率 / 定位稳定时间 / 主轴转速上限 / **默认进给倍率** ──
    double rapidRate = 0.0;
    double settleSec = 0.0;
    double spindleRpmMax = 0.0;
    double machFeedDefault = 1.0;      // 机床默认进给倍率（D-183 ①：因子；无机床 ⇒ 1.0）
    if (req->mach != XN_HANDLE_NULL) {
        XnMachine machData = {};
        const XnStatus st = XnMachine_Ask(req->mach, &machData);
        if (st != XN_OK) {
            return st;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`），不改写调用方出参
        }
        rapidRate = xn_sim_facade::sRapidRate(&machData);
        settleSec = static_cast<double>(machData.settleTimeMs) / 1000.0;
        spindleRpmMax = static_cast<double>(machData.spindle.rpmMax);
        machFeedDefault = machData.feedOverride;
    }

    // ── 工序（可空）：**恒线速段的实际进给反算**需要刀径（**同一来源**，与旧
    //    门面一致：工时**按整条刀路**算一次 ⇒ 与旧入口**同口径**）────────────
    double toolDia = 0.0;
    if (req->op != XN_HANDLE_NULL) {
        XnOperation opAttr = {};
        const XnStatus st = XnOperation_Ask(req->op, &opAttr);
        if (st != XN_OK) {
            return st;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）
        }
        if (opAttr.tool != XN_HANDLE_NULL) {
            XnTool toolData = {};
            const XnStatus stTool = XnTool_Ask(opAttr.tool, &toolData);
            if (stTool != XN_OK) {
                return stTool;  // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）
            }
            toolDia = toolData.dia;
        }
    }

    // ── 阶段 A：时间轴与统计（**整条刀路算一次**；纯簿记，真做）────────────
    xn_sim_facade::XnSimTimeline tl;
    /* **进给倍率的缺省来源在此解析**（D-183 ① ② + 追加裁定 ② + D-187 ① 订正）：
       与 `XnSim_Run` **同款**——门面**有**机床句柄 ⇒ `opts->feedOverride <= 0` ⇒
       取**机床默认倍率**（无机床 ⇒ 1.0）；`> 0` ⇒ 用该显式因子。两个门面**必须
       同口径**（D-182 ③「必须同波统一口径」）⇒ 同一助手、同一规则；且**与工时层
       既有归一逐字同款** ⇒ 门面与直调**不再分叉**。 */
    const XnStatus stTl = xn_sim_facade::sRunTimeline(req->tp, toolDia, spindleRpmMax, rapidRate,
                                        settleSec,
                                        xn_sim_facade::sResolveFeedOverride(
                                            (opts != nullptr) ? opts->feedOverride : 0.0,
                                            machFeedDefault),
                                        &tl);
    if (stTl != XN_OK) {
        return stTl;
    }

    // ── 工位边界：**本层自数** IR 里的 `XN_LINK_STATION` 标记（**不依赖** L8 的
    //    `XnIkMoveSolve.station`——仿真**不必然**先跑 IK；口径与 L8 **一致**：
    //    标记之前 = −1、标记本身及其后 = 该工位号，0 起）──────────────────────
    //    **零标记 ⇒ 整条刀路归工位 0** ⇒ 工位数 = 1（与 W123 的"零标记 ⇒ 无工位
    //    可判"**刻意不同**：门面级必须能把**单工位**刀路也纳入"全检"口径）。
    int32_t nMark = 0;
    XnStatus st = xn_sim_facade::sCountStations(req->tp, &nMark);
    if (st != XN_OK) {
        return st;   // 刀路取不到 / 切削类 Move 的刀尖坐标非有限（如实上报）
    }
    const int32_t nStationTotal = xn_sim_station::StationTotal(nMark);
    if (req->nStations != nStationTotal) {
        // 工位数与刀路里的工位标记数不符 ⇒ **不裁剪、不投影、不静默忽略**：
        // 若"少给"则有工位段**无人判**而覆盖位仍可能置位 ⇒ 谎报"已检且干净"
        // （D-18 反例）；若"多给"则多出来的工位**并不存在**（`stations[k].station`
        // 与"第 k 个工位"无从对应）⇒ 与 `sPrepareStations` 的 `station == k`
        // 判据**同款**（照实报错）。
        return XN_BAD_PARAM;
    }

    // ── 工位上下文（**临时 Arena**；分配失败**如实报** `XN_OOM`）───────────
    XnArena* owned = nullptr;
    st = XnArena_Create(&owned, nullptr);
    if (st != XN_OK) {
        return st;
    }
    xn_sim_facade::XnGougeStationCtx* ctx = nullptr;
    if (req->nStations > 0) {
        st = XN_ARENA_NEW(owned, xn_sim_facade::XnGougeStationCtx, req->nStations, &ctx);
        if (st != XN_OK) {
            XnArena_Destroy(owned);
            return st;   // `XN_OOM`：如实上报，**不静默降级**为"不判"
        }
    }
    // ── 预检遍 ②：逐工位输入的**校验与取数**（**不写调用方出参**）────────────
    st = xn_sim_facade::sPrepareStations(req->part, req->stations, req->nStations, ctx);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 句柄悬空：**原样传播**（`XN_STALE_HANDLE`）；尚未落笔 ⇒
                     // `out` / `rep` / 命中缓冲 **逐字节未改写**
    }

    // ── 阶段 B：残料权威更新（**仅在调用方显式要求时**执行；**整条刀路**一次）─
    //    （与 `XnSim_Run` **同款**：推进引擎依赖真实几何，XK 未接入 ⇒ 如实返回
    //    `XN_NOT_IMPLEMENTED` 且**不写残料**——绝不静默降级。）
    if (opts != nullptr && opts->updateStock != 0) {
        if (req->stock == nullptr) {
            XnArena_Destroy(owned);
            return XN_SIM_FAULT;   // 无残料模型（**不改写调用方出参**）
        }
        XnRemoveRequest rq = {};
        rq.structSize = static_cast<int32_t>(sizeof(XnRemoveRequest));
        rq.tp = req->tp;
        rq.opts = nullptr;
        const XnStatus stRem = XnRemove_Apply(req->part, &rq, req->stock);
        if (stRem != XN_OK) {
            XnArena_Destroy(owned);
            return stRem;
        }
    }

    // ── 阶段 B'：体素分辨率与网格规模（**分辨率过高 ⇒ 失败**）──────────────
    //    （与 `XnSim_Run` **同款**：`voxel` 是残料/干涉判定的分辨率 ⇒ 网格过密
    //    即内存不足 ⇒ `XN_SIM_MEMORY` 的分类语义。本入口**写** `rep->fault`
    //    （**失败原因出参** ⇒ 契约的一部分；**不违反**"失败路径不改写调用方出参"
    //    ——那条纪律指的是**其它**出参）；其余出参（`out` / 命中缓冲）**不改写**。）
    XnVec3 bbMin = {};
    XnVec3 bbMax = {};
    bool haveBox = false;
    if (req->stock != nullptr &&
        req->stock->structSize == static_cast<int32_t>(sizeof(XnStockModel))) {
        bbMin = req->stock->bbMin;
        bbMax = req->stock->bbMax;
        haveBox = true;
    }
    if (!haveBox) {
        const XnStatus stExt = xn_sim_facade::sToolpathExtent(req->tp, &bbMin, &bbMax);
        if (stExt == XN_OK) {
            haveBox = true;
        }
    }
    if (haveBox) {
        const double voxel = xn_sim_facade::sResolveVoxel(opts, bbMin, bbMax);
        if (voxel > 0.0) {
            const int64_t cells = xn_sim_facade::sGridCells(bbMin, bbMax, voxel);
            if (cells > xn_sim_facade::kVoxelCellsMax) {
                XnArena_Destroy(owned);
                if (req->rep != nullptr) {
                    req->rep->fault = XN_SIM_MEMORY;  // 体素分辨率过高：失败**原因出参**
                }
                return XN_SIM_FAULT;   // 体素分辨率过高（其余出参**不改写**）
            }
        }
        // 分辨率不可解（范围不可得）时**不猜**：材料阶段照旧按"未执行"披露
    }

    // ══ 判定遍（**此后不再失败** ⇒ 出参不会被半写）══════════════════════════
    xn_sim_facade::XnGougeStationsOutcome oc;
    st = xn_sim_facade::sJudgeStations(req->tp, ctx, req->nStations,
                        (opts != nullptr) ? opts->hits : nullptr,
                        (opts != nullptr) ? opts->capHits : 0, &oc);
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return st;   // 不可达（判定遍不再失败）⇒ 仍按"失败不改写出参"处置
    }

    // ── 交付：逐工位结果（成功路径一次性写全）──────────────────────────────
    if (req->out != nullptr) {
        for (int32_t k = 0; k < req->nStations; ++k) {
            req->out[k].structSize = static_cast<int32_t>(sizeof(XnGougeStationResult));
            req->out[k].station = k;
            req->out[k].judged = ctx[k].judged;
            req->out[k].nGouge = ctx[k].nGouge;
            req->out[k].maxGouge = ctx[k].maxGouge;
        }
    }
    // ── 交付：汇总报告（成功路径一次性写全；**与旧入口同口径**）────────────
    if (req->rep != nullptr) {
        xn_sim_facade::sInitReport(req->rep);
        req->rep->cutTimeSec = tl.cutTimeSec;
        req->rep->totalTimeSec = tl.totalTimeSec;
        req->rep->nSpeedCapped = tl.nSpeedCapped;
        req->rep->nHits = oc.nWritten;
        req->rep->nGouge = oc.nWritten;      // **等于**各工位 `nGouge` 之和
        req->rep->maxGouge = oc.maxDepth;
        /* **覆盖位的"全检语义"**（D-156 ①）：只有**每个工位段都判过**
           （每个 `out[i].judged == 1`）才置位 ⇒ 否则"没判全"绝不读成"已检且
           干净"（D-18）。**命中照常产出**（保守方向 D-98）。*/
        if (req->nStations > 0 && oc.nUnjudged == 0) {
            req->rep->coverage |= XN_CLASHCOV_GOUGE_STOCK;
        }
        /* `nSkipped` 的口径（与旧入口 `XnSim_Run` **同款**）：材料去除 + "工件
           成品面"那一类（XK 未接入 ⇒ 未执行）+ 碰撞检测（**仅在请求集内**时）
           ⇒ **另**加每个**未判**工位 **1** 项（**项**，不是工位数；**归因不可得**）。*/
        int32_t nSkipped = 0;
        nSkipped += 1;  // 材料去除（网格体素推进）：XK 未接入
        nSkipped += 1;  // 过切检测（扫掠体 vs 工件成品面）：XK 未接入
        if (opts == nullptr || opts->checkHolder != 0) {
            nSkipped += 1;  // 碰撞检测（几何后端）：门面无注入点
        }
        nSkipped += oc.nUnjudged;  // **逐工位**缺包络/缺刀（各 1 项）
        req->rep->nSkipped = nSkipped;
        req->rep->fault = XN_SIM_OTHER;  // 部分未执行：报告不完整，不可作最终依据
        if (oc.truncated != 0) {
            // 命中清单**截断** ⇒ 结果不完整（**返回码仍是成功**，与旧入口同款口径）
            req->rep->fault = XN_SIM_MEMORY;
        }
    }
    XnArena_Destroy(owned);
    // **命中不是失败**（全局铁律）：检出过切走 `rep->nGouge` / 覆盖位，**不**走
    // 错误码（与门面 `XnSim_Run` **同款口径** ⇒ 单工位时**逐位一致**）。
    return XN_OK;
}
