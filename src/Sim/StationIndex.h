/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   StationIndex.h
 *  模块:   src / Sim（L9 仿真与验证）/ **层内内部头**（非公共头 ⇒ 不进 ABI 面）
 *  职责:   工位（换面）边界的**唯一**判定实现（L9 层内共享）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么要有这个文件**：工位划分判据（"哪条 Move 带工位标记 / 一共几个
 *      工位 / 一条 Move 归哪个工位"）在 L9 内**有两处消费者**——① 仿真门面的
 *      逐工位过切校核（`src/Sim/Sim.cpp` 的 `XnSim_RunStations` 一带）；② 逐工位
 *      工时分解（`src/Sim/Time.cpp` 的 `XnSimTime_ComputeStations`）。两处**必须**
 *      给出**逐位一致**的工位划分 ⇒ 判据**只允许有一份实现** ⇒ 抄两份必然分叉
 *      （分叉后"门面的工位"与"工时的工位"不是同一个工位 ⇒ 报价与安全校核对不上，
 *      且**没有任何机制**会报出来）。
 *
 *      **本文件是层内内部头**：`include/` 下是**公共契约面**（ABI 冻结），本文件
 *      **不**属于它 ⇒ **不进 ABI 快照**、**不**承诺任何对外符号。引用方式用
 *      **尖括号**（`<Sim/StationIndex.h>`）：`src/` 已在各层目标的私有 include 路径
 *      上（`CMakeLists.txt` 的 `target_include_directories(... PRIVATE .../src)`）
 *      ⇒ 路径**与 CWD 无关**（不用 `"../Foo.h"` 那种依赖 CWD 的相对写法）。
 *      ⚠️ 尖括号写法**不进入** `tools/lint.py` 的 L001 引号 include 扫描（该规则
 *      只管**公共头路径前缀**白名单，理由见 `tools/depscan.py` 的
 *      `ALLOWED_PREFIXES`）⇒ 本文件**不构成**对 L001 的规避：**公共头的引用
 *      路径一个未改**，被引的仍是 `XN/...` 白名单内的路径。
 *
 *      **口径（与 L8 的 `XnIkMoveSolve.station` 一致）**：IR 里的
 *      `XN_LINK_STATION` 标记**按索引升序**出现 ⇒ 第 j 个标记**开启**第 j 个
 *      工位（0 起）⇒ **n 个标记 = n 个工位**；**第一个标记之前**的那段刀位归
 *      **第 0 工位**；**零标记 ⇒ 整条刀路归工位 0 ⇒ 工位数 = 1**（门面级必须能把
 *      **单工位**刀路也纳入"全检"口径 ⇒ 零标记**不是**"没有工位"）。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Motion/Toolpath.h
 *  导出:   xn_sim_station::EnumRaw / IsStationMark / StationTotal / OwnerOf
 *  不变量: StationTotal(n) == (n > 0 ? n : 1)；OwnerOf(-1) == 0；
 *          OwnerOf(c) == c（c >= 0）；IsStationMark 只看 `link` 字段
 *  线程:   无状态（纯函数；可被任意线程并发调用）
 *  变更:
 *      2026-10-21  rev1  W146：初版（D-174 裁①"引擎侧单遍累加 + 按工位归属"：
 *              判据从 `src/Sim/Sim.cpp` 抽出，与工时侧 `src/Sim/Time.cpp` 共用
 *              本文件**一份**实现 ⇒ 工位划分**不可能**分叉）
 *============================================================================*/
#ifndef XN_SRC_SIM_STATIONINDEX_H
#define XN_SRC_SIM_STATIONINDEX_H

#include "XN/Motion/Toolpath.h"

#include <string.h>

namespace xn_sim_station {

/// 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）。
///
/// @param e 待取的枚举值
/// @return 该枚举的整数值（**不**做枚举转换 ⇒ 对越界值安全）
template <typename E>
int32_t EnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

/// 该 Move 是否带**工位（换面）标记**。
///
/// @param mv Move（只读；可空 = 非工位标记）
/// @return 非 0 = 该 Move 带 `XN_LINK_STATION` 标记
inline bool IsStationMark(const XnMove* mv)
{
    return (mv != nullptr) && (EnumRaw(mv->link) == XN_LINK_STATION);
}

/// 工位数（**零标记 ⇒ 1**：整条刀路归工位 0）。
///
/// @param nMark 刀路里的 `XN_LINK_STATION` 标记数
/// @return 工位数（>= 1）
inline int32_t StationTotal(int32_t nMark)
{
    return (nMark > 0) ? nMark : 1;
}

/// 一条 Move 所属的工位号。
///
/// @param cur 已见标记数 − 1（−1 = 还在第一个标记之前）
/// @return 工位号（0 起；标记之前的那段归第 0 工位）
inline int32_t OwnerOf(int32_t cur)
{
    return (cur < 0) ? 0 : cur;
}

}  // namespace xn_sim_station

#endif /* XN_SRC_SIM_STATIONINDEX_H */
