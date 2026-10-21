/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   SegmentLength.h
 *  模块:   src / Sim（L9 仿真与验证）/ **层内内部头**（非公共头 ⇒ 不进 ABI 面）
 *  职责:   段长 / 弧长算法的**唯一**实现（L9 层内共享）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么要有这个文件**：段长 / 弧长算法在 L9 内**有三处消费者**——① 仿真门面
 *      的私有时间轴（`src/Sim/Sim.cpp` 的 `sRunTimeline`）；② 公共工时层
 *      （`src/Sim/Time.cpp` 的 `XnSimTime_Compute` / `…ComputeStations`）；③ 材料
 *      判读（`src/Sim/Material.cpp` 的 `XnMaterial_Account` 一带）。三处**必须**给出
 *      **逐位一致**的段长 ⇒ 算法**只允许有一份实现** ⇒ 抄三份必然分叉（分叉后
 *      "门面的工时"与"工时的工时"对不上 ⇒ 进报价与排程后才暴露，且**没有任何机制**
 *      会报出来）。本文件把三份拷贝收敛为**一份** ⇒ 分叉**不可能**再发生。
 *
 *      **本文件是层内内部头**：`include/` 下是**公共契约面**（ABI 冻结），本文件
 *      **不**属于它 ⇒ **不进 ABI 快照**、**不**承诺任何对外符号。引用方式用
 *      **尖括号**（`<Sim/SegmentLength.h>`）：`src/` 已在各层目标的私有 include 路径
 *      上（`CMakeLists.txt` 的 `target_include_directories(... PRIVATE .../src)`）
 *      ⇒ 路径**与 CWD 无关**（不用 `"../Foo.h"` 那种依赖 CWD 的相对写法）。
 *      ⚠️ 尖括号写法**不进入** `tools/lint.py` 的 L001 与 `tools/depscan.py` 的
 *      D001/D002 引号 include 扫描（两者都只扫**双引号**形式）⇒ 本文件**不构成**
 *      对门禁的规避：**公共头的引用路径一个未改**，被引的仍是 `XN/...` 白名单内的
 *      路径。先例：`src/Sim/StationIndex.h`（W146 建，同一层的同一机制）。
 *
 *      **枚举读取口径（本文件与三份历史拷贝的唯一差别）**：`SegmentLength` 的
 *      `switch` 一律走**按位取值**（`xn_sim_station::EnumRaw`，W146 建于
 *      `src/Sim/StationIndex.h`）⇒ **不读枚举值** ⇒ 越界枚举不构成 UB（D-109 ③）。
 *      **历史**：门面那份（`src/Sim/Sim.cpp`）此前写的是 `switch (mv->kind)`（**直接
 *      读枚举**），工时 / 材料两份写的是 `switch (sEnumRaw(mv->kind))` ⇒ 本波统一
 *      为按位取值。**该统一是零行为变化**（可证，非"大概"）：IR 写入门
 *      `XnToolpath_Push` 已按 `sMoveEnumsInDomain`（`src/Motion/Toolpath.cpp:312-317`
 *      / `:626`）把 `kind` 收口在 `[XN_MOVE_RAPID, XN_MOVE_ARC_MORPH]` 内，且
 *      `XnToolpath` 是**不透明**容器（`include/XN/Motion/Toolpath.h:224`）⇒ 宿主
 *      **无法**绕过写入门 ⇒ **全部可达输入**上两种写法逐 case 等价。越界值域那一格
 *      旧写法本就是 UB（无"可保持的行为"），新写法是定义良好的 ⇒ **移除 UB 面，
 *      不是新增行为**。
 *
 *      **本波刻意不动的三件事**：① `sIsCutting`（门面，**排除法**）与 `sIsCutKind`
 *      （工时 / 材料，**白名单**、**刻意排除 `XN_MOVE_ARC_MORPH`**）是**两套口径**
 *      ⇒ 前者把 `ARC_MORPH` 当切削类、后者不当 ⇒ 该分歧**已被断言 R3 钉死**
 *      （`tests/Unit/sim/TestSim.cpp:2766-2822`）⇒ **不合并**（合并虽不改数值，
 *      但会把"待裁的口径"从"两个函数"变成"一个函数"⇒ 反而**放大**改动面）。
 *      ② `sEffectiveFeed` / `sRapidRate` 两侧**签名不同**（吃不同参数）⇒ 不合并。
 *      ③ `ARC_MORPH` 的口径本身**不改**（等负责人裁定）。
 *
 *      **常量归属**：`kTwoPi` / `kRadToDeg` / `kDegToRad` **只服务于**本文件的四个
 *      函数 ⇒ 随函数同迁至此（**值的十进制字面量一字不改** ⇒ 同一 double ⇒ 逐位
 *      相同）。其余常量（`kPi` / `kLenEps` / `kTimeEps` / `kMinToSec`）服务于各 TU 的
 *      其它函数 ⇒ **留在调用方**，不搬。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Motion/Toolpath.h
 *  导出:   xn_sim_segment::Dist / AzimuthDeg / ArcLength / SegmentLength
 *  不变量: SegmentLength(nullptr, mv) == 0.0；ARC_MORPH / DWELL 段长恒 0（无位移）；
 *          整圆弧段长 == radius × 2π；非整圆弧段长 == radius × |Δθ|（带符号小角差）；
 *          摆线段取弦长（IR 未携带摆线幅度）
 *  线程:   无状态（纯函数；可被任意线程并发调用）
 *  变更:
 *      2026-10-21  rev1  W167：初版（执行契约缺口 ⑥ / 台账 D-174 ⑥「把段长算法提到
 *              L9 的公共头或一个内部头」）——段长 / 弧长算法从 `src/Sim/Sim.cpp` /
 *              `src/Sim/Time.cpp` / `src/Sim/Material.cpp` 的三处拷贝抽到本文件
 *              **一份**实现 ⇒ 三处**不可能**分叉；`switch` 统一为**按位取值**
 *              （**零行为变化**，理由见「说明」段）
 *============================================================================*/
#ifndef XN_SRC_SIM_SEGMENTLENGTH_H
#define XN_SRC_SIM_SEGMENTLENGTH_H

#include "XN/Motion/Toolpath.h"

#include <Sim/StationIndex.h>

#include <cmath>
#include <math.h>

namespace xn_sim_segment {

// ── 常量（**只服务于**本文件的四个函数；值的字面量与历史拷贝逐字相同）────────
constexpr double kTwoPi = 6.28318530717958647692;     ///< 2π
constexpr double kRadToDeg = 57.29577951308232087680; ///< 弧度 → 度
constexpr double kDegToRad = 0.01745329251994329577;  ///< 度 → 弧度

/// 两点距离。
///
/// @param a 起点
/// @param b 终点
/// @return 两点间的欧氏距离（mm）
inline double Dist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 绕圆心的方位角（度）：取值域 [0, 360)。
///
/// @param p     求方位角的点
/// @param center 圆心
/// @return 方位角（度；负角折到正半轴 ⇒ `[0, 360)`）
inline double AzimuthDeg(const XnVec3& p, const XnVec3& center)
{
    const double a = atan2(p.y - center.y, p.x - center.x) * kRadToDeg;
    return (a < 0.0) ? (a + 360.0) : a;
}

/// 圆弧类段长：radius × |Δθ|（带符号小角差；整圆取 2π）。
///
/// @param mv   该 Move（圆弧类；`arcFull` / `radius` / `center` / `pt` 在此被读）
/// @param prev 上一 Move 的刀尖（**起点**）
/// @return 该段弧长（mm）
inline double ArcLength(const XnMove* mv, const XnVec3& prev)
{
    if (mv->arcFull != 0) {
        return mv->radius * kTwoPi;
    }
    double d = AzimuthDeg(mv->pt, mv->center) - AzimuthDeg(prev, mv->center);
    if (d > 180.0) {
        d -= 360.0;
    } else if (d < -180.0) {
        d += 360.0;
    }
    return mv->radius * fabs(d) * kDegToRad;
}

/// 段长：自上一 Move 的刀尖到本 Move 刀尖（首段无起点，长度记 0）。
///
/// @param prev 上一 Move（**可空** = 首段 ⇒ 长度记 0）
/// @param mv   本 Move
/// @return 该段长度（mm；`ARC_MORPH` / `DWELL` 恒 0——无位移）
inline double SegmentLength(const XnMove* prev, const XnMove* mv)
{
    if (prev == nullptr) {
        return 0.0;
    }
    switch (xn_sim_station::EnumRaw(mv->kind)) {   // **按位取值**（不读枚举值）
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
        return ArcLength(mv, prev->pt);
    case XN_MOVE_TROCHOID:
        return Dist(prev->pt, mv->pt);  // 摆线段取弦长（IR 未携带摆线幅度）
    case XN_MOVE_DWELL:
    case XN_MOVE_ARC_MORPH:
        return 0.0;                      // 无位移
    default:
        return Dist(prev->pt, mv->pt);
    }
}

}  // namespace xn_sim_segment

#endif /* XN_SRC_SIM_SEGMENTLENGTH_H */
