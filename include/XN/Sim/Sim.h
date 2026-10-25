/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Sim.h
 *  模块:   sim（L9 仿真与验证） / sim（材料去除、过切与碰撞检测）
 *  职责:   毛坯逐步去除仿真、Gouge 过切检测、碰撞检测与工时/材料核算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **仿真不是可选的"检查按钮"，而是工业 CAM 的交付前提**（研究资料 §2.1
 *      Step 7：干涉检查不通过就要回到参数重来）。出的程序不敢上机，等于没做。
 *      故本层在 `00 篇 §4` 的主干管线中占据**闭环位置**——它的输出回写残料模型，
 *      而非只输出一份报告。
 *
 *      **两级精度策略**：Gouge 检测用**网格近似**（BVH + 刀具包络求交，快）；
 *      工件边界与残差分析用**B-Rep 精确**（慢）。这是工业界的通行折中——
 *      过切是**安全性**问题，宁可保守（假阳性）不可漏检；而成品表面精度是
 *      **质量**问题，可由后续工序或手工修整兜底。
 *
 *      **检测对象分层**：刀具刃口（切过）vs 刀具刀柄（碰过）vs 主轴头（撞过）
 *      是三件不同的事，处置也不同——刃口过切通常可接受（留量设计），
 *      刀柄干涉不可接受，主轴头碰撞是安全事故。本层三者分别报告，不合并成
 *      一个布尔值。
 *
 *      **检测结果的"可审计"要求**：过切报告必须能定位到**具体 Move 序号**，
 *      否则使用者无法据此改参数。本层出参一律带 `moveIndex`。
 *
 *      **逐工位的过切校核（W123）**：多工位刀路下"**一份**包络 + **一把**刀"
 *      **无法**保证各工位段都判过 ⇒ 覆盖位按"**全检语义**"（每个工位段都判过
 *      才置位）**恒不置位** ⇒ "没判全"会被读成"已检且干净" ⇒ **漏报**（D-98）。
 *      本波**追加**一个**逐工位**入口（`XnSim_CheckGougeStations`）：调用方
 *      **每工位给一份**毛坯包络与**一把**刀 ⇒ 每个工位段按**它自己的**包络与
 *      刃径判 ⇒ "**每个工位段都判过**"**可兑现**。**缺包络或缺刀**的工位 ⇒ 该
 *      工位 `judged = 0`、**不判**、汇总覆盖位**不置位**、计入 `nSkipped`
 *      （**其它工位照判**）⇒ 调用方能区分"**这一工位根本没查**"与"查过且干净"
 *      （D-18）。**不自动修正**：不借用邻工位的包络、不把多工位合并成一份悄悄
 *      判完。
 *
 *      **门面级的多工位版本（W131）**：上面那个逐工位入口**只做过切**（跳过材料
 *      去除与工时），而**门面** `XnSim_Run` 的签名里**只有一份**包络与**一把**刀
 *      ⇒ 多工位刀路下它**永远不置** `XN_CLASHCOV_GOUGE_STOCK` ⇒ **门面级**的
 *      多工位能力**不可达**。⇒ 本波**追加**`XnSim_RunStations`（**请求结构体
 *      打包**——参数 > 5 ⇒ 用结构体，同 `XnRemoveRequest` 先例；旧入口 `XnSim_Run`
 *      **一个字节未改**）：调用方**每工位给一份**毛坯包络与**一把**刀 ⇒ 门面按
 *      **每工位**的包络与刃径判 ⇒ 覆盖位在**全部工位都判过**时**才**置位 ⇒
 *      **全检语义**在**门面级**同样**可兑现**。**工时与材料仍按整条刀路算一次**
 *      （逐工位工时/材料属**另一波**——先裁工时口径统一，见 23 篇 D-164）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、tool/tool、
 *           machine/machine、motion/toolpath、setup/setup
 *  导出:   XnSimFault、XnSimTarget、XnSimHitKind、XnSimHit、XnSimReport、
 *          XnSimOpts、XnGougeStation、XnGougeStationResult、XnSimStationsReq、
 *          XnSim_Run、XnSim_RunStations、XnSim_CheckGouge、XnSim_CheckGougeEx、
 *          XnSim_CheckGougeStations、XnSim_CheckClash
 *  不变量: 每个 hit 的 moveIndex 在 `[0, XnToolpath_Count)` 内；
 *          检出碰撞时绝不修改刀路（只报告）
 *  线程:   ctx-confined；内部可并行只读阶段（结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev10  ★ **公共头契约 vs 实现行为偏差订正**（0.7.0 第 3 波 ·
 *                    组员 R 审计订正；**纯注释、零契约变更、零 ABI 漂移**）：①
 *                    `XnSim_CheckGouge` / `XnSim_CheckClash` —— 公共头**未披露**实现恒返
 *                    `XN_NOT_IMPLEMENTED`（XK 未接入前的诚实桩）⇒ 补 `@retval` 并改
 *                    `@return` 措辞（原写"返回 `XN_OK` 或 `XN_SIM_GOUGE_FOUND`"/
 *                    "`XN_SIM_CLASH_FOUND`" ⇒ 调用方按字面写会把桩读成"干净"＝**假绿**），
 *                    另补"不得把返回读成已检且干净"注记；② `XnSim_RunStations` ——
 *                    补 `@retval XN_NOT_IMPLEMENTED`（请求并行档 `opts->parallel > 1`）。
 *      2026-10-21  rev9  **D-185 ①：补 `XnSimReport` 的「两个生产者 + 读 0 ≠ 没有」
 *                    注记**（**纯注记、零布局变化、零 ABI 破坏**）：本结构体有**两个**
 *                    写入来源——① 门面 `XnSim_Run`（`src/Sim/Sim.cpp`）**只**写
 *                    `fault` / `nHits` / `nGouge` / `maxGouge` / `cutTimeSec` /
 *                    `totalTimeSec` / `nSpeedCapped` / `nSkipped` / `coverage` ⇒
 *                    **`removedVol` / `stockLeft` / `toolLifePct` / `nAirMoves` /
 *                    `airTimeSec` / `nClash` 恒为 0**；② 投影 `XnSimReport_ToFacade`
 *                    （`src/Sim/Report.cpp`）**会填**这 6 个字段（对应段未提供时仍
 *                    投影 0）。⇒ **公共头此前未写明这一点** ⇒ 宿主读门面报告时会把
 *                    「**碰撞没判过**」「**材料没核算**」误读成「检查过且干净」
 *                    ⇒ 现在逐字段标注 + 结构体 @note 写明。**结构体 / 枚举 / 函数
 *                    签名一个未改**。
 *      2026-10-21  rev8  **W139 查实 / D-174 裁定：补“切片式分段”的工时口径注记**
 *                    （**纯注记、零布局变化、零 ABI 破坏**）：① `XnSim_Run` 与
 *                    `XnSim_RunStations` 披露“工时 / 材料**仍按整条刀路算一次**”
 *                    是**刻意**的，并给出理由（切片 ⇒ 工时整条丢掉；材料口径不可分
 *                    解）；② 指明**分段工时当前没有公共入口**（宿主不要自造切片），
 *                    正确形态见 23 篇 D-164。**结构体 / 枚举 / 函数签名一个未改**。
 *      2026-10-21  rev7  **W134 / D-167：订正 `XnSim_RunStations` 的"句柄悬空"
 *                    口径**（**纯注记、零布局变化、零 ABI 破坏**）：该入口此前把
 *                    悬空**归一**为 `XN_BAD_PARAM`，与**同族**入口（`XnSim_Run` /
 *                    `XnSim_CheckGougeEx` / `XnSim_CheckGougeStations`）**不一致**
 *                    （它们都**原样传播** `XN_STALE_HANDLE`）⇒ `@retval` 把
 *                    "句柄悬空"从 `XN_BAD_PARAM` 移出、**另列** `XN_STALE_HANDLE`。
 *                    **跨分区仍是 `XN_WRONG_PARTITION`（不动）**——D-58 / D-69：
 *                    "**属别的分区**"与"**未登记**"是**两回事**（两种病因）⇒
 *                    归一会把两者混成一种 ⇒ 定位信息丢失。**结构体 / 枚举 / 函数
 *                    签名一个未改** ⇒ **零布局变化**。
 *      2026-10-21  rev6  **W131：追加"门面级"的多工位入口**（D-153 ③ 的追加式纪律：
 *                    **新请求结构体 + 新入口**；既有结构体**一个字段未加** ⇒ **零
 *                    布局变化**、零 ABI 破坏）：① `XnSimStationsReq`（**请求结构体
 *                    打包**——参数 > 5 ⇒ 用结构体，同 `XnRemoveRequest` 先例）；
 *                    ② `XnSim_RunStations`（门面按**每工位**的毛坯包络与刃径判 ⇒
 *                    W112-A / D-156 ① 收紧的"**全检语义**"（每个工位段都判过才置
 *                    `XN_CLASHCOV_GOUGE_STOCK`）在**门面级****可兑现**——此前门面
 *                    `XnSim_Run` 只收**一份**包络 + 工序的**一把**刀 ⇒ 多工位下
 *                    **永远不置位**）。**旧入口 `XnSim_Run` 一个字节未改**（仍是
 *                    "一份包络 / 一把刀"的单工位用法）。**未改 `XnSimReport` /
 *                    `XnSimHit` / `XnSimOpts` / `XnStockModel` / `XnGougeStation` /
 *                    `XnGougeStationResult`**⇒ **零布局变化**。**工时与材料仍按整条
 *                    刀路算一次**（逐工位工时/材料属**另一波**，见 23 篇 D-164）。
 *      2026-10-21  rev5  **W123：追加"逐工位"过切校核**（D-153 ③ 的追加式纪律：
 *                    **新结构体 + 新入口**；既有结构体**一个字段未加** ⇒ **零布局
 *                    变化**、零 ABI 破坏）：① `XnGougeStation`（**每工位一份**毛坯
 *                    模型 + 刀具）与 `XnGougeStationResult`（**每工位一条**：是否
 *                    已判 / 命中数 / 最大深度）；② `XnSim_CheckGougeStations`
 *                    （**逐工位**用**各自的**包络与刃径判）⇒ W112-A 收紧的
 *                    "**全检语义**"（每个工位段都判过才置 `XN_CLASHCOV_GOUGE_STOCK`）
 *                    **首次可兑现**。**旧入口 `XnSim_CheckGougeEx` 一个字节未改**
 *                    （仍是"一份包络 / 一把刀"的单工位用法）。**未改 `XnSimReport`
 *                    / `XnSimHit` / `XnSimOpts` / `XnStockModel`**——给带精确
 *                    `structSize` 校验的结构体追加字段 ≡ **破坏性变更**（D-153 ③）
 *                    ⇒ 只能走"新结构体 + 新入口"。
 *      2026-10-21  rev4  **多工位刀路的"全检语义"披露**（W112-A）：`coverage` 与
 *                    `nSkipped` 两个字段的注释**追加**多工位口径（IR 含
 *                    `XN_LINK_STATION` 标记 ⇒ 只有全部工位段都判过才置覆盖位，
 *                    否则保持 0）；`XnSim_CheckGougeEx` 的 `@note` **追加**同口径
 *                    说明（只拿到一份毛坯包络/一把刀 ⇒ 无法保证逐工位判定 ⇒ 覆盖位
 *                    保持未置位、`nSkipped` 至少为 1）。**只加注释**：结构体布局、
 *                    枚举、函数签名**一个未改** ⇒ **零 ABI**、既有调用方零破坏。
 *      2026-10-20  rev3  **追加** `XnSim_CheckGougeEx`（D-145）：**过切校核**此前
 *                    **恒为诚实桩**（`XnSim_CheckGouge` 的签名里没有残料模型 ⇒
 *                    无从判定 ⇒ 对一个 CAM 引擎来说"能不能证明没切坏"是**核心
 *                    安全能力**，不能一直缺位）。新入口**显式**收残料模型与刀具
 *                    ⇒ 可判"**高度场可判**"的两类：① 刀刃包络**越出毛坯 XY
 *                    包络**（切空/撞夹具侧）；② 刀尖 Z **穿出毛坯底面**。
 *                    "刀刃是否越出**工件成品面**"（真正的过切）仍需工件的 B-Rep
 *                    **包含**判定（XK 注入点未接通）⇒ 该类**覆盖位不置位**⇒
 *                    "已检且干净"与"这一类根本没检"**可区分**（D-18）。
 *                    **旧入口 `XnSim_CheckGouge` 一个字节未改**（零破坏、零布局
 *                    变化 ⇒ 既有调用方不受影响）。
 *      2026-10-12  rev1  初版（阶段一：L9 仿真契约冻结）
 *      2026-10-20  rev2  `voxel` 的**单位由 mm 改为 µm**（D-63 补落地 / D-91）：
 *                     `int32_t` 不变 ⇒ **零 ABI**；头注释同步订正取值域
 *============================================================================*/
#ifndef XN_SIM_SIM_H
#define XN_SIM_SIM_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 检测对象 [STABLE]
typedef enum XnSimTarget {
    XN_SIM_WORKPIECE = 0,  ///< 工件（叶片 / 模具型腔 / 毛坯）
    XN_SIM_FIXTURE  = 1,  ///< 夹具（虎钳 / 卡盘 / 真空吸盘）
    XN_SIM_STOCK    = 2,  ///< 毛坯（未切除部分）
    XN_SIM_HOLDER   = 3   ///< 刀柄与夹头
} XnSimTarget;

/// 命中部位 [STABLE]
typedef enum XnSimHitKind {
    XN_HIT_CUTTING_EDGE = 0,  ///< 切削刃口（通常在设计留量内，可接受）
    XN_HIT_FLANK        = 1,  ///< 刃侧 / 刀刃圆柱面
    XN_HIT_HOLDER       = 2,  ///< 刀柄或夹头（不可接受）
    XN_HIT_SPINDLE_HEAD = 3   ///< 主轴头（严重安全事故）
} XnSimHitKind;

/// 仿真执行失败分类 [STABLE]
typedef enum XnSimFault {
    XN_SIM_OK          = 0,  ///< 无失败
    XN_SIM_BVH_FAIL    = 1,  ///< 加速结构构建失败
    XN_SIM_MEMORY      = 2,  ///< 内存不足（体素分辨率过高）
    XN_SIM_INPUT       = 3,  ///< 输入数据非法（空刀路 / 无残料模型）
    XN_SIM_OTHER       = 4   ///< 其它
} XnSimFault;

/// 单个命中记录 [STABLE]
typedef struct XnSimHit {
    XnSimTarget target;  ///< 命中对象
    XnSimHitKind kind;   ///< 命中部位
    int32_t     moveIndex;///< 命中的 Move 序号（**可审计性要求**，见文件头）
    XnVec3      pt;      ///< 命中位置（工件系，mm）
    double      depth;   ///< 过切深度（mm；对 HOLDER/HEAD 表示侵入量）
} XnSimHit;

/** 仿真报告 [STABLE]
 *
 * @note **本结构体有两个生产者，字段填充口径不同**（D-185 ①）：① **门面
 *       `XnSim_Run`**（`src/Sim/Sim.cpp`）：`sInitReport` 清零后**只**写
 *       `fault` / `nHits` / `nGouge` / `maxGouge` / `cutTimeSec` / `totalTimeSec` /
 *       `nSpeedCapped` / `nSkipped` / `coverage` ⇒ ⇒ **`removedVol` / `stockLeft` /
 *       `toolLifePct` / `nAirMoves` / `airTimeSec` / `nClash` 这 **6 个字段**在该路径下
 *       **恒为 0**；② **投影 `XnSimReport_ToFacade`**（`src/Sim/Report.cpp`）：从
 *       `XnSimReportDetail` 投影 ⇒ **会填**这 6 个字段，但**对应段未提供时仍投影 0**
 *       （detail 的 `material` / `time` / `clash` 段 `structSize == 0` ⇒ 投影 0 且
 *       **不读**那些字段）。
 * @note ⚠️ **读 0 ≠ "没有"**（D-185 ①）：门面路径下 `nClash == 0` 的含义是
 *       「**碰撞检查根本没做**」（该路径只判过切；碰撞的覆盖位**不置位** ⇒ 符合
 *       D-18「覆盖位被置位 ⟺ 该检查确实执行过」），**不是**「检查过且没碰撞」；
 *       `removedVol == 0` 的含义是「**材料核算没做**」，**不是**「没切掉料」。
 *       ⇒ 宿主**必须**把 `coverage` 与 `nSkipped` 一起读，**不得**单独把这 6 个
 *       字段的 0 当作结论。
 */
typedef struct XnSimReport {
    int32_t   structSize; ///< 必须为 `sizeof(XnSimReport)`
    XnSimFault fault;     ///< 执行失败分类
    int32_t   nHits;      ///< 命中总数
    int32_t   nGouge;     ///< 过切命中数（刃口 + 刃侧）
    int32_t   nClash;     ///< 碰撞命中数（刀柄 + 主轴头）｜**门面路径恒为 0 = 没判过**
                          ///< （见结构体 @note）
    double    maxGouge;   ///< 最大过切深度（mm）
    double    cutTimeSec; ///< 切削工时（s）
    double    totalTimeSec;///< 含快移的总工时（s）
    double    removedVol; ///< 去除材料体积（mm³）｜**门面路径恒为 0 = 没核算**（见结构体 @note）
    double    stockLeft;  ///< 剩余材料体积（mm³）｜**门面路径恒为 0 = 没核算**（见结构体 @note）
    double    toolLifePct;///< 刀具寿命消耗估计（0..1；> 1 表示过载）｜**门面路径恒为 0 = 没核算**
    /* ── rev2 追加（2026-10-13，负责人裁定 D-18）────────────────────────────
     * **覆盖披露必须上到门面**，不能只藏在 `XnSimReportDetail` 里。
     * 理由：门面是上层最常用的读取口；若披露只在深层结构里，上层用门面
     * 读报告就会**漏掉"某些检查根本没做"**——而那正是最危险的情形
     * （把"没检查"误读成"检查过且干净"）。
     *
     * **不变式（与 Sim/Clash.h 的覆盖位同源）**：
     *   **覆盖位被置位 ⟺ 该检查确实执行过**。
     *   未置位 = **没检查**，绝不 = "检查了且没问题"。
     */
    uint32_t  coverage;   ///< 覆盖位（`XN_CLASHCOV_*` 系列；0 = 什么都没查）
                          ///< **多工位刀路（IR 含 `XN_LINK_STATION` 标记）下，只有全部工位段
                          ///< 都判过才置位；否则该位保持 0（"没判全"，绝不读成"已检且干净"）**
    int32_t   nSkipped;   ///< 因能力缺失而**未执行**的检查项数（>0 ⇒ 报告不完整）
                          ///< **跨多工位而只提供一份毛坯包络/一把刀时，本项 +1（能力缺失：缺每工位的包络与刃径）；归因不可得（无法指出是哪个工位）**
    int32_t   nAirMoves;  ///< 空切 Move 数（空切不浪费材料但浪费工时）｜**门面路径恒为 0 = 没统计**
    double    airTimeSec; ///< 空切工时（s；已从 totalTimeSec 中区分）｜**门面路径恒为 0 = 没统计**
    int32_t   nSpeedCapped;///< 因主轴转速封顶导致进给被下调的 Move 数
} XnSimReport;

/// 仿真选项（版本化）[EVOLVING]
typedef struct XnSimOpts {
    int32_t structSize;   ///< 必须为 `sizeof(XnSimOpts)`
    int32_t  voxel;       ///< 体素边长（**µm**；取值域 1 ~ 2 147 483 647，即 1 µm ~ 2 147 mm；
                          ///< 0 = 按模型自动选分辨率；负值非法 ⇒ `XN_BAD_PARAM`）
    int32_t  checkHolder; ///< 非 0 = 检查刀柄/主轴头碰撞（默认建议开）
    int32_t  updateStock; ///< 非 0 = 就地更新残料模型（仿真为权威源，见 Setup.h）
    int32_t  parallel;    ///< 并行度（<= 1 为串行；结果与串行逐位一致，见 P6）
    double   feedOverride;///< 进给倍率（0 = 用机床默认）
    XnSimHit*    hits;     ///< 命中数组（**由调用方预分配**）
    int32_t  capHits;     ///< `hits` 容量（超出时截断并置 `fault = XN_SIM_MEMORY`）
} XnSimOpts;

/// 逐工位的过切校核输入（**每工位一份**毛坯包络与刀具）[STABLE]
typedef struct XnGougeStation {
    int32_t        structSize; ///< 必须为 `sizeof(XnGougeStation)`
    int32_t        station;    ///< 工位号（0 起；与 IR 的 `XN_LINK_STATION` 出现序一致）
    const XnStockModel* stock; ///< 该工位的毛坯模型（**必填**；**可空** = 该工位不判）
    XnHandle       tool;       ///< 该工位的刀具（**可空** = 该工位不判）
} XnGougeStation;

/// 逐工位的过切校核结果（**每工位一条**）[STABLE]
typedef struct XnGougeStationResult {
    int32_t structSize; ///< 必须为 `sizeof(XnGougeStationResult)`
    int32_t station;    ///< 工位号（0 起）
    int32_t judged;     ///< 1 = 该工位**已判**；0 = **未判**（缺包络或缺刀 ⇒ **不得**读成"干净"）
    int32_t nGouge;     ///< 该工位的过切命中数
    double  maxGouge;   ///< 该工位的最大过切深度（mm；无命中 = 0.0）
} XnGougeStationResult;

/// 仿真门面的**多工位**请求（**追加式**；旧入口 `XnSim_Run` 一个字节未改）[STABLE]
typedef struct XnSimStationsReq {
    int32_t           structSize; ///< 必须为 `sizeof(XnSimStationsReq)`
    int32_t           part;       ///< 分区号（>= 0）
    XnHandle          op;         ///< 工序句柄（**可空** = 不用工序上下文）
    const XnToolpath* tp;         ///< 刀路（工件系；工位边界由其中的 `XN_LINK_STATION` 标记给出）
    XnHandle          mach;       ///< 机床句柄（**可空**）
    const XnSimOpts*  opts;       ///< 仿真选项（**可空** = 用缺省）
    const XnGougeStation* stations; ///< 逐工位输入（**长度 = 工位数**）
    int32_t           nStations;  ///< `stations` 的长度（>= 0）
    XnStockModel*     stock;      ///< 整条刀路的毛坯模型（**可空** = 不用）
    XnGougeStationResult* out;     ///< 逐工位结果（**可空** = 只取汇总）
    int32_t           outCap;     ///< `out` 的容量（条）
    XnSimReport*      rep;        ///< 汇总报告（**可空**）
} XnSimStationsReq;

/**
 * @brief 对一条刀路执行完整仿真（材料去除 + 过切 + 碰撞）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in]     op    工序句柄（提供策略上下文与残料模型归属）。
 * @param[in]     tp    刀路（只读）。
 * @param[in]     mach  机床句柄（可空 = 跳过碰撞检查，只做过切与材料）。
 * @param[in]     opts  仿真选项（可空 = 默认：自动分辨率 + 不更新残料）。
 * @param[in,out] stock 残料模型（可空；非空且 `opts->updateStock` 时就地更新）。
 * @param[out]    rep   接收报告（`rep->structSize` 必须为 `sizeof(XnSimReport)`）。
 * @return XnStatus 仿真成功返回 `XN_OK`（**含检出过切**：检测成功才是成功）。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或 `opts->feedOverride`
 *         **非有限**（NaN / ±Inf）。
 * @retval XN_SIM_FAULT 执行失败（原因见 `rep->fault`）。
 * @note **`feedOverride` 必须有限**（D-94 第三类浮点入参审计）：本入口**读**
 *       该倍率并把它乘进实际进给 ⇒ 非有限时的后果是**静默的错数**而不是"不知道"：
 *       `+Inf` ⇒ 段长/Inf = 0 ⇒ **切削工时被算成 0**（静默低估，且报 `XN_OK`）；
 *       `NaN` ⇒ `feedOverride > 0.0` 恒假 ⇒ 倍率被**静默丢弃** ⇒ 工时按名义
 *       进给算 ⇒ 调用方要求的倍率**根本没生效**。⇒ 非有限一律 `XN_BAD_PARAM`
 *       （**不夹值、不换缺省**；判据置于任何落笔之前 ⇒ `rep` 逐字节未改写）。
 * @note **倍率 `<= 0` 是合法值**：`0` = "用机床默认"，负值 = "不缩放"
 *       （`sEffectiveFeed` 的 `feedOverride > 0.0` 判据）⇒ 守卫**只判非有限**。
 * @note 检出过切时**不返回错误码**：调用方应据 `rep->nGouge` 决策。
 *       返回错误码会把"检查成功且发现问题"与"检查本身失败"混为一谈——
 *       这正是本引擎把 Gouge 归入 `XN_SIM_*` 段而非错误路径的原因（见 Status.h）。
 * @note **工时按整条刀路算一次**（W131 的既定口径，**刻意**）：本入口**不做**逐工
 *       位工时——那会触发“切片式分段每段首条长度恒 0 ⇒ 工时少算”的陷阱（W139 查
 *       实：切片求解时后一段首条 Move 的工时整条丢掉；**材料**口径更严重——不可分
 *       解，见 `Sim/Material.h` 的“不可按段核算”警告）。
 * @note **分段工时当前没有公共入口**：需要逐工位 / 分段工时的宿主**不要**自造切片
 *       （会丢工时）⇒ 等 23 篇 D-164 的“引擎侧单遍累加 + 按工位归属”。
 */
XnStatus XnSim_Run(int32_t part, XnHandle op, const XnToolpath* tp,
                   XnHandle mach, const XnSimOpts* opts, XnStockModel* stock,
                   XnSimReport* rep);

/**
 * @brief 仿真门面的**多工位**版本：过切校核按**每工位的包络与刃径**逐工位判。[STABLE]
 * @param[in,out] req 请求（`structSize` 必须为 `sizeof(XnSimStationsReq)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`part < 0` / `nStations < 0` / `out == NULL` 而 `outCap > 0`
 *         / `outCap < nStations` / `structSize` 不符）。
 * @retval XN_STALE_HANDLE 句柄悬空（`op` / `mach` / 工序的 `tool` / 工位的 `tool`）——
 *         **原样传播**（与 `XnSim_Run` / `XnSim_CheckGougeEx` /
 *         `XnSim_CheckGougeStations` **同款口径**："**属别的分区**"
 *         （`XN_WRONG_PARTITION`）与"**未登记**"（`XN_STALE_HANDLE`）是**两回事**）。
 * @retval XN_SIM_FAULT 执行失败（**原因见 `rep->fault`**：`XN_SIM_INPUT` = 空刀路 /
 *         `XN_SIM_MEMORY` = 体素分辨率过高）——**失败原因出参**（写它**不违反**失败契约：
 *         "失败路径不改写调用方出参"指的是**其它**出参，**不含**失败原因出参）。
 * @retval XN_NOT_IMPLEMENTED 请求了**并行档**（`opts->parallel > 1`）——本门面**只有
 *         串行档**（与 `XnSim_Run` 同款判据）；失败路径 `out` / `rep` **逐字节未改写**。
 * @note **旧入口 `XnSim_Run` 一个字节未改**（仍是"一份包络/一把刀"的单工位用法）。
 * @note **覆盖位沿用「全检语义」**（D-156 ①）：只有**每个工位段都判过**
 *       （`out[i].judged == 1`）才置 `XN_CLASHCOV_GOUGE_STOCK`；否则**不置位**
 *       ⇒ 调用方**不得**把"没有命中"读成"没切坏"。
 * @note **逐工位缺包络或缺刀** ⇒ 该工位 `judged = 0`、**不判**；汇总覆盖位**不置位**；
 *       `rep->nSkipped += 1`（**归因不可得**）。
 * @note **本入口只改“过切”这一段**：工时与材料**仍按整条刀路**算一次
 *       （逐工位工时/材料属**另一波**——先裁工时口径统一，见 23 篇 D-164）。
 * @note **为什么“仍按整条算一次”是刻意的**（W139 查实 / D-174）：切片式分段求解
 *       会让后一段首条 Move 的工时整条丢掉；**材料**口径更严重——不可分解（见
 *       `Sim/Material.h` 的“不可按段核算”警告）⇒ 逐工位工时 / 材料必须由**引擎
 *       侧单遍累加 + 按工位归属**给出（23 篇 D-164），**不能**由宿主侧切片自造。
 */
XnStatus XnSim_RunStations(XnSimStationsReq* req);

/**
 * @brief 仅做过切检测（跳过材料去除与碰撞；最快的安全检查）。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  tp    刀路（只读）。
 * @param[in]  opts  仿真选项（`hits`/`capHits` 生效；其余字段忽略）。
 * @param[out] hits  接收命中记录数组（借用视图，指向 `opts->hits`）。
 * @param[out] rep   接收报告（可空）。
 * @return XnStatus 成功返回 `XN_OK` 或 `XN_SIM_GOUGE_FOUND`；**当前恒返
 *         `XN_NOT_IMPLEMENTED`**（XK 未接入前的诚实桩——见下方 `@retval`）。
 * @retval XN_NOT_IMPLEMENTED **当前恒返此码**：过切检测依赖真实几何（刀尖轨迹扫掠体
 *         vs 工件的点-体包含判定）⇒ **不产出任何命中**，也不产出任何"零命中即无
 *         过切"的结论；`hits` 与 `rep` **一个字节都不写**。
 * @note 与 `XnSim_Run` 的区别：本入口**不做材料更新**，因此可在刀路生成的
 *       早期反复调用做参数扫描（幂等）。这是策略层"自检预判"（`XN_STRAT_GOUGE_PREDICT`）
 *       的实现出口。
 * @note **本入口只读 `opts` 的 `hits` / `capHits`**（其余字段**忽略**，含
 *       `feedOverride`）⇒ 选项里带非有限的 `feedOverride` **不构成**参数非法
 *       （D-94 审计结论：入口不读该字段 ⇒ 不做跨域校验、不误拒）。
 * @note **不得把本入口的返回读成"已检且干净"**：当前恒返 `XN_NOT_IMPLEMENTED` ⇒
 *       调用方**必须**按"**没查过**"处置（读成"干净"＝**假绿**，本头 D-18 条款
 *       禁止）；要判"没切坏"请用 `XnSim_CheckGougeEx`（并读它的覆盖位与
 *       `rep->nSkipped`）。
 */
XnStatus XnSim_CheckGouge(int32_t part, const XnToolpath* tp,
                          const XnSimOpts* opts, XnSimHit* hits, XnSimReport* rep);

/**
 * @brief 过切检测（**高度场可判类别**：刀刃包络**越出毛坯边界** / 穿出毛坯底面）。[EVOLVING]
 * @param[in]  part  所属分区号。
 * @param[in]  tp    刀路（只读）。
 * @param[in]  stock 残料模型（只读；提供**剩余材料**的高度场与毛坯包络）。
 * @param[in]  tool  刀具句柄（提供**刃径** ⇒ 刀刃包络半径；必填）。
 * @param[in]  opts  仿真选项（`hits`/`capHits` 生效；其余字段忽略）。
 * @param[out] hits  接收命中记录数组（借用视图，指向 `opts->hits`；可空）。
 * @param[out] rep   接收报告（可空）。
 * @return XnStatus 返回 `XN_OK` 或 `XN_SIM_GOUGE_FOUND`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或 `stock`/`tool` 为空。
 * @note **为什么是"追加式"的新入口**（D-145）：`XnSim_CheckGouge` 的签名里**没有
 *       残料模型**，而"刀刃是否越出毛坯"**必须**拿毛坯包络与刃径才能判 ⇒ 旧入口
 *       **保持诚实桩**（`XN_NOT_IMPLEMENTED`，不产出任何"零命中即无过切"的结论）；
 *       本入口**显式**收残料模型与刀具 ⇒ 可判 ⇒ **旧入口一个字节未改**（零破坏）。
 * @note **本入口只判"高度场可判"的类别**（D-145 的裁决）：
 *       ① 刀刃包络（以刀尖为中心、以刃径/2 为半径的圆盘）**越出毛坯的 XY 包络**
 *       ⇒ **切空 / 撞夹具侧**（刀在毛坯外走）；② 刀尖 **Z 低于毛坯底面**
 *       ⇒ **穿出毛坯底面**（下扎过深/顶到夹具底座侧）。
 * @note **不判**"刀刃是否越出**工件成品面**"——那需要工件的 B-Rep **包含**判定，
 *       属 XK 的几何能力（**注入点**未接通）⇒ 该类**覆盖位不置位**
 *       （`XN_CLASHCOV_GOUGE_STOCK` 只表示上面**两类**已检）⇒ 调用方能区分
 *       "**已检且干净**"与"**这一类根本没检**"（D-18：覆盖位被置位 ⟺ 该检查确实
 *       执行过）。
 * @note **保守方向**（D-98）：判据取"**越出即命中**"，宁可多报不可漏报 ⇒ 命中数
 *       上界与 `opts->capHits` 一致（超出即截断并置 `rep->fault = XN_SIM_MEMORY`）。
 * @note **本入口不判"工件成品面过切"** ⇒ 该类**没有覆盖位**（覆盖位的语义是
 *       "确实执行过"，D-18）⇒ `rep->nSkipped` **至少为 1**（报告被标注"不完整"）
 *       ⇒ 调用方**必须**读本条与 `nSkipped`，**不得**把"没有命中"读成"没切坏"。
 * @note **贴边不算越界**：判据用**严格**不等号 ⇒ 刀刃恰好落在毛坯边界上是**正常
 *       加工状态**（毛坯侧壁本就是刀刃的合法活动面）⇒ 判成过切会产生大量假阳性。
 * @note **多工位刀路下本入口只拿到一份毛坯包络与一把刀 ⇒ 无法保证逐工位判定 ⇒ 覆盖位按"全检语义"保持未置位，
 *       nSkipped 至少为 1（"未判全" ⇒ 不得把"没有命中"读成"没切坏"）**
 */
XnStatus XnSim_CheckGougeEx(int32_t part, const XnToolpath* tp,
                            const XnStockModel* stock, XnHandle tool,
                            const XnSimOpts* opts, XnSimHit* hits, XnSimReport* rep);

/**
 * @brief **逐工位**的过切校核：每个工位用**各自的**毛坯包络与刃径判。[STABLE]
 * @param[in]  part     分区号（>= 0）。
 * @param[in]  tp       刀路（工件系；工位边界由其中的 `XN_LINK_STATION` 标记给出）。
 * @param[in]  stations 逐工位输入数组（长度 = 工位数）。
 * @param[in]  nStations 数组长度（>= 0）。
 * @param[out] out      逐工位结果数组（**可空** = 只取汇总）。
 * @param[in]  outCap   `out` 的容量（条）。
 * @param[out] hits     命中数组（**可空** = 不取命中明细）。
 * @param[in]  capHits  `hits` 的容量（条）。
 * @param[out] rep      汇总报告（**可空**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @note **旧入口 `XnSim_CheckGougeEx` 一个字节未改**（仍是"一份包络/一把刀"的单工位用法）。
 * @note **覆盖位语义（D-156 登记的「全检语义」）**：只有**每个工位段都判过**
 *       （`out[i].judged == 1`）才置 `XN_CLASHCOV_GOUGE_STOCK`；否则**不置位**
 *       ⇒ 调用方**不得**把"没有命中"读成"没切坏"。
 * @note **本入口不收 `opts`**（与派工单给的签名**一处**差异，**已如实报出**）：
 *       ① 过切判据是**纯算术**（毛坯包络 + 刃径）⇒ 仿真选项（体素分辨率 / 刀柄
 *       检查 / 并行档 / 进给倍率）**一律不参与** ⇒ 收它**必然从不读**；② 收一个
 *       **从不读**的公共形参会被 `tools/deadopts.py` 判红（"公共函数形参在实现体中
 *       从未被读"；`(void)opts;` **不算读**——那是该工具明写的规则），而**指针形参**
 *       还会让 `tools/structfloat.py` 要求在 `tools/structfloat-audit.txt` **登记
 *       台账**（该台账**不在本组路权** ⇒ 不可改）⇒ 两条**门禁**同时要求"**不收**
 *       `opts`"⇒ 照派工单的签名实现**必然**两门红 ⇒ 取"**不收**"。命中缓冲由
 *       `hits` / `capHits` 形参承担（**权威**）。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符、`stations[k].station` 与工位号
 *         不匹配、工位数与刀路里的工位标记数不符、`outCap` 不足、容量与缓冲自相
 *         矛盾，或**切削类** Move 的刀尖坐标非有限。
 * @retval XN_WRONG_PARTITION 某工位的刀具句柄属其它分区（与本层 `XnSim_CheckGougeEx`
 *         同款纪律）。
 * @retval XN_OOM 工位上下文的内存分配失败（**如实上报**，不静默降级）。
 * @retval XN_SIM_GOUGE_FOUND 检出过切（**检查成功** ⇒ 按 `rep->nGouge` 决策，**不是
 *         失败**；与 `XnSim_CheckGougeEx` 同款口径）。
 * @note **工位边界**：由 IR 里的 `XN_LINK_STATION` 标记给出 ⇒ 工位号 = 标记出现序
 *       （0 起）⇒ **n 个标记 = n 个工位** ⇒ `nStations` **必须**等于刀路里的标记数
 *       （否则 `XN_BAD_PARAM`）。**第一个标记之前的那段刀位归第 0 工位**（L8 给那一段
 *       的工位号**标签**是 −1，**归属**归第 0 工位）⇒ 刀路里的**每一条**切削 Move
 *       都**有且只有一个**主人 ⇒ "全检"不会留下**没判**的刀位。
 * @note **工位与输入的对应**：`stations[k].station` **必须**恰好等于第 k 个工位的
 *       工位号（**按数组下标**对应）⇒ 不一致 ⇒ `XN_BAD_PARAM`（**不裁剪、不投影、
 *       不静默忽略**）。
 * @note **缺资料 ⇒ 该工位不判**：`stock == NULL` 或 `tool == XN_HANDLE_NULL` ⇒ 该
 *       工位 `judged = 0`、**不判**、**不借用**邻工位的包络 ⇒ 汇总覆盖位**不置位**
 *       且 `rep->nSkipped` **+1**（**项**，不是工位数；**归因不可得**）⇒ **其它工位
 *       照判**（不因一个工位缺资料就整体不判）。
 * @note **命中缓冲以本入口的 `hits` / `capHits` 形参为准**（**权威**；旧入口那套"**借用
 *       视图**"（指向 `opts->hits`）口径**只属于** `XnSim_CheckGougeEx`）；`capHits` 不足
 *       ⇒ **截断** + `rep->fault = XN_SIM_MEMORY`（**返回码仍是成功**，与旧入口同款口径）
 *       ⇒ 命中数与 `maxGouge` **只覆盖已写入**的条目（⇒ `rep->nGouge` **等于**各工位
 *       `nGouge` 之和）。
 * @note **逐工位结果数组**：`out` **由本入口写入**（含 `out[i].structSize`）⇒ 调用方
 *       **无须预置**；`outCap < nStations` ⇒ `XN_BAD_PARAM`（**不截断**：截断会让调用方
 *       看不到"哪些工位判过"⇒ 覆盖位语义被架空；且本入口签名**没有**可写"需求数"的
 *       出参 ⇒ 不用 `XN_OVERFLOW`）。
 * @note **`nSkipped` 的口径**：恒含**"刀刃是否越出工件成品面"那一类**（XK 的 B-Rep
 *       包含判定未接通 ⇒ 未执行）这 **1** 项（与 `XnSim_CheckGougeEx` 同款）⇒ **另**加
 *       每个**未判**工位 **1** 项；刀路**无工位标记**时**另**加 **1** 项（逐工位校核
 *       **未执行**）。
 * @note **零标记（单工位刀路）⇒ 无工位可判** ⇒ 覆盖位**不置位**（"没判"绝不读成
 *       "干净"）⇒ 单工位刀路请用 `XnSim_CheckGougeEx`。
 * @note **失败路径不改写调用方出参**：`rep` / `hits` / `out` **逐字节未改写**（所有
 *       校验置于任何落笔之前；判定遍**不再失败** ⇒ 无半写）。
 */
XnStatus XnSim_CheckGougeStations(int32_t part, const XnToolpath* tp,
                                  const XnGougeStation* stations, int32_t nStations,
                                  XnGougeStationResult* out, int32_t outCap,
                                  XnSimHit* hits, int32_t capHits, XnSimReport* rep);

/**
 * @brief 仅做碰撞检测（刀柄 / 主轴头 / 夹具）。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  mach  机床句柄（**必填**——无机床无从定义主轴头与行程）。
 * @param[in]  tp    刀路（只读）。
 * @param[in]  fixture 夹具句柄（0 = 不检查夹具）。
 * @param[in]  opts  仿真选项（`hits`/`capHits` 生效）。
 * @param[out] hits  接收命中记录数组（可空）。
 * @param[out] nHits 接收命中数（可空）。
 * @return XnStatus 成功返回 `XN_OK` 或 `XN_SIM_CLASH_FOUND`；**当前恒返
 *         `XN_NOT_IMPLEMENTED`**（XK 未接入前的诚实桩——见下方 `@retval`）。
 * @retval XN_NOT_IMPLEMENTED **当前恒返此码**：碰撞检测依赖真实几何后端，XK 未接入
 *         ⇒ **不产出任何命中**；`hits` 与 `nHits` **一个字节都不写**（不产出任何
 *         "零命中即无碰撞"的结论）。
 * @note **本入口只读 `opts` 的 `hits` / `capHits`**（其余字段**忽略**，含
 *       `feedOverride`）⇒ 选项里带非有限的 `feedOverride` **不构成**参数非法
 *       （D-94 审计结论：入口不读该字段 ⇒ 不做跨域校验、不误拒）。
 * @note **不得把本入口的返回读成"已检且干净"**：当前恒返 `XN_NOT_IMPLEMENTED` ⇒
 *       调用方**必须**按"**没查过**"处置（读成"干净"＝**假绿**，本头 D-18 条款
 *       禁止）。
 */
XnStatus XnSim_CheckClash(int32_t part, XnHandle mach, const XnToolpath* tp,
                          XnHandle fixture, const XnSimOpts* opts,
                          XnSimHit* hits, int32_t* nHits);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_SIM_SIM_H */