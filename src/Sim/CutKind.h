/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   CutKind.h
 *  模块:   src / Sim（L9 仿真与验证）/ **层内内部头**（非公共头 ⇒ 不进 ABI 面）
 *  职责:   「切削类 Move」判据的**唯一**实现（L9 层内共享）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么要有这个文件**：「哪些 Move 算切削类」在 L9 内有**三处消费者**——
 *      ① 仿真门面（`src/Sim/Sim.cpp` 的私有时间轴 `sRunTimeline` 一带，宿主可见
 *      字段为 `XnSimReport.nSpeedCapped` / `cutTimeSec` / `totalTimeSec`）；② 公共
 *      工时层（`src/Sim/Time.cpp` 的 `XnSimTime_Compute` / `…ComputeStations`，以及
 *      实际进给反算 `sEffectiveFeed`）；③ 材料判读（`src/Sim/Material.cpp` 的
 *      `XnMaterial_Account` 一带）。三处**必须**给出**逐位一致**的切削类判定 ⇒
 *      判据**只允许有一份实现** ⇒ 抄三份必然分叉（分叉后"门面的工时"与"工时的
 *      工时"对不上 ⇒ 宿主拿到两个矛盾的数，而**没有任何机制**会报出来）。
 *      本文件把三份拷贝收敛为**一份** ⇒ 分叉**不可能**再发生。
 *
 *      **本文件是层内内部头**：`include/` 下是**公共契约面**（ABI 冻结），本文件
 *      **不**属于它 ⇒ **不进 ABI 快照**、**不**承诺任何对外符号。引用方式用
 *      **尖括号**（`<Sim/CutKind.h>`）：`src/` 已在各层目标的私有 include 路径
 *      上（`CMakeLists.txt` 的 `target_include_directories(... PRIVATE .../src)`）
 *      ⇒ 路径**与 CWD 无关**。⚠️ 尖括号写法**不进入** `tools/lint.py` 的 L001 与
 *      `tools/depscan.py` 的 D001/D002 引号 include 扫描（两者都只扫**双引号**
 *      形式）⇒ 本文件**不构成**对门禁的规避：**公共头的引用路径一个未改**。
 *      同层先例：`src/Sim/StationIndex.h`（W146 建）、`src/Sim/SegmentLength.h`
 *      （W167 建，同款机制）。
 *
 *      **判据（逐字沿用 W168 / D-197 ③ 落地的那一份，**一字未改**）**：白名单 =
 *      {`XN_MOVE_FEED`, `XN_MOVE_ARC`, `XN_MOVE_HELIX`, `XN_MOVE_TROCHOID`,
 *      `XN_MOVE_LEAD_IN`, `XN_MOVE_LEAD_OUT`, `XN_MOVE_DRILL`}；其余 ⇒ 非切削类。
 *      **刻意排除 `XN_MOVE_ARC_MORPH`**：它**只动刀轴不动刀尖** ⇒ **不参与材料
 *      去除** ⇒ W168（D-197 ③）已裁定以公共端 `XnSimTime_Compute` 为**唯一权威**，
 *      门面的旧「排除法」（≠ 快移 且 ≠ 停留）已随之改为**白名单**。
 *      **LEAD_IN / LEAD_OUT 计入**（公共头 `XN/Sim/Time.h` 的 `nCutMoves` 明写含之）；
 *      **DRILL 计入**（是否计入工时另由 `countDrillAsCut` 开关控制——那是**调用方
 *      选项**，不是判据分叉；默认值为 1 ⇒ 默认配置下两侧口径同款）。
 *
 *      **枚举读取口径**：判定一律走**按位取值**（`xn_sim_station::EnumRaw`，W146
 *      建于 `src/Sim/StationIndex.h`）⇒ **不读枚举值** ⇒ 越界枚举不构成 UB
 *      （D-109 ③）⇒ **复用既有实现**，**不**新写第二份"按位取值"。形参取
 *      **const 引用** ⇒ 调用点**不触发** lvalue-to-rvalue 转换。
 *
 *      **零行为变化**：本波是**纯重构**——case 集合、判定顺序、返回值**一字未改**；
 *      三处调用点只把"本地副本"换成"共享实现"⇒ 全部可达输入上**逐位相同**。
 *      唯一的形式差异：门面那份形参原先是**按值**（`XnMoveKind kind`）⇒ 调用点
 *      会触发 lvalue-to-rvalue 转换；共享实现取 **const 引用** ⇒ 该转换消失。
 *      **越界枚举值这一格**：按位取值走 `default` ⇒ 非切削 ⇒ **改前改后同为
 *      `false`**（改前是 UB 下的"通常结果"，改后是**定义良好的**）⇒ **移除 UB 面，
 *      不是新增行为**（论证方式同 W167 的 `src/Sim/SegmentLength.h`）。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Motion/Toolpath.h
 *  导出:   xn_sim_cut::IsCutKind
 *  不变量: IsCutKind 对 {FEED, ARC, HELIX, TROCHOID, LEAD_IN, LEAD_OUT, DRILL}
 *          恒真；对 {RAPID, DWELL, ARC_MORPH} 恒假；对越界值恒假（走 `default`
 *          ⇒ 定义良好，不构成 UB）
 *  线程:   无状态（纯函数；可被任意线程并发调用）
 *  变更:
 *      2026-10-21  rev1  W173：初版——「切削类」判据从 `src/Sim/Sim.cpp` /
 *              `src/Sim/Time.cpp` / `src/Sim/Material.cpp` 的**三份**拷贝抽到本文件
 *              **一份**实现 ⇒ 三处**不可能**分叉（case 集合与判定**一字未改** ⇒
 *              **零行为变化**）
 *============================================================================*/
#ifndef XN_SRC_SIM_CUTKIND_H
#define XN_SRC_SIM_CUTKIND_H

#include "XN/Motion/Toolpath.h"

#include <Sim/StationIndex.h>

namespace xn_sim_cut {

/// 该 Move 是否为**切削类**（白名单；参与切削工时与空切判读）。
///
/// @param kind Move 类型（**按位取值**判 ⇒ 对越界值定义良好）
/// @return 非 0 = 切削类（FEED / ARC / HELIX / TROCHOID / LEAD_IN / LEAD_OUT /
///         DRILL）；0 = 非切削类（含**刻意排除**的 ARC_MORPH）
inline bool IsCutKind(const XnMoveKind& kind)
{
    switch (xn_sim_station::EnumRaw(kind)) {   // **按位取值**（不读枚举值；D-109 ③）
    case XN_MOVE_FEED:
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
    case XN_MOVE_TROCHOID:
    case XN_MOVE_LEAD_IN:
    case XN_MOVE_LEAD_OUT:
    case XN_MOVE_DRILL:
        return true;
    default:
        return false;
    }
}

}  // namespace xn_sim_cut

#endif /* XN_SRC_SIM_CUTKIND_H */
