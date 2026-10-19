/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Step.h
 *  模块:   math（L1 CAM 数学） / step（自适应离散步长）
 *  职责:   弦高公差到离散步长的反解契约：刀心轨迹曲率半径的求法与不可达判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **步长由弦高公差反解，而不是给定的固定步距**（`00 篇` ADR-8）。固定步距
 *      在小半径处必然过切、在大半径处必然欠切，故 L1 只提供"容差到步长"的反解
 *      原语；表面质量、刀轴角增量、切向转角这三项自适应由 L6 与本结果取小
 *      （`03 篇` §6.2）。
 *
 *      **凹面够不着是工艺问题，不是数值问题**（`03 篇` §6.1 的明文裁决）：凹面
 *      曲率半径小于刀具有效半径时，刀心轨迹曲率半径趋零、步长趋零；此时继续
 *      加密只会让点集发散，把工艺问题伪装成数值问题。故该情形返回
 *      `XN_STRAT_UNREACHABLE`（交 L6 换更小的刀或改策略），而不是
 *      `XN_MATH_DEGENERATE`——两者的处置完全不同，前者是工艺决策，后者是输入
 *      非法，混用会让诊断层把锅甩给错误的一方。
 *
 *      **两个反解式的作用域不同，不可合并成一个带开关的函数**：圆弧路径用精确
 *      式 `Δ = 2·sqrt(2·R·h − h²)`（弦高与弦长的精确关系），一般曲面用刀心
 *      轨迹曲率半径的近似式 `Δ ≈ sqrt(8·rho_c·h)`。前者精确、后者是小角度近似，
 *      精度口径不同，故分成两个入口各自冻结。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnStepOpts、XnStep_Adaptive、XnStep_ChordHeight
 *  不变量: 成功路径上步长恒有限且为正；失败路径不改写任何出参；
 *          刀心轨迹曲率半径恒为正（否则步长退化为零）
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W80：订正 `XnStep_Adaptive` 的 `@retval` —— 补上**非有限**
 *                    浮点入参（`rho` / `rEff` / `chordTol` ⇒ `XN_MATH_DEGENERATE`）
 *                    这一实现已兑现的语义（**纯注释，零 ABI**）。
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型冻结而来）
 *============================================================================*/
#ifndef XN_MATH_STEP_H
#define XN_MATH_STEP_H

#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 自适应离散步长选项（版本化）[EVOLVING]
 *
 *  @note 单位：长度一律 mm。`rho` 是**加工面**的曲率半径（凹面取正），不是
 *        刀心轨迹的曲率半径——后者由本结构体按 `convex` 推出并经
 *        `XnStep_Adaptive` 的出参回报。
 */
typedef struct XnStepOpts {
    int32_t structSize; ///< 必须为 `sizeof(XnStepOpts)`；版本化打头
    double  rho;        ///< 加工面曲率半径（mm，> 0；凹面取正）
    double  rEff;       ///< 刀具有效半径（mm，>= 0；含磨损，FLAT 取刀具半径）
    double  chordTol;   ///< 弦高公差（mm，> 0）
    int32_t convex;     ///< 非 0 = 凸面外偏（刀心轨迹在加工面外侧），0 = 凹面内偏
} XnStepOpts;

/**
 * @brief 按弦高公差自适应求离散步长（一般曲面）。[STABLE]
 * @param[in]  opts         步长选项（`opts->structSize` 必须为 `sizeof(XnStepOpts)`）。
 * @param[out] stepOut      接收步长（mm）。
 * @param[out] rhoCenterOut 接收刀心轨迹曲率半径（mm；可空，为空则不回报）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_MATH_DEGENERATE 退化几何（曲率半径或弦高公差非正或**非有限**、有效半径
 *         为负或**非有限**、或刀心轨迹曲率半径归零）。
 * @retval XN_STRAT_UNREACHABLE 凹面曲率半径小于刀具有效半径（这把刀够不着
 *         该凹角——**工艺问题而非数值问题**，见 `03 篇` §6.1）。
 * @note **公式**：刀心轨迹曲率半径 `rho_c = rho + rEff`（凸面外偏）/
 *       `|rho − rEff|`（凹面内偏）；步长 `Δ ≈ sqrt(8·rho_c·chordTol)`。
 * @note **非有限浮点入参**：`rho` / `rEff` / `chordTol` 任一为 `NaN` 或 `±Inf` ⇒
 *       `XN_MATH_DEGENERATE`（**不夹值、不换缺省**；`rEff = 0` 是合法值——FLAT 刀具，
 *       不判非法；守卫只判非有限）。
 * @note **失败不改写**：失败路径上 `*stepOut` 与 `*rhoCenterOut` 保持调用方原值，
 *       调用方据此判定"本次未算出步长"，而不是拿到一个半写出的数值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnStep_ChordHeight
 */
XnStatus XnStep_Adaptive(const XnStepOpts* opts, double* stepOut,
                         double* rhoCenterOut);

/**
 * @brief 按弦高公差反解圆弧路径的弦长（精确式）。[STABLE]
 * @param[in]  radius   圆弧路径半径（mm，> 0）。
 * @param[in]  chordTol 弦高公差（mm，> 0；且不得大于 `radius`）。
 * @param[out] stepOut  接收弦长即步长（mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `stepOut` 为 NULL。
 * @retval XN_MATH_DEGENERATE 退化几何（半径非正、弦高公差非正、弦高公差超过
 *         半径、或判别式非正）。
 * @note **公式**：弦高与弦长的精确关系 `h = R − sqrt(R² − (Δ/2)²)` 的反解
 *       `Δ = 2·sqrt(2·R·h − h²)`。本式**精确**，不可用 `sqrt(8·R·h)` 近似
 *       替代——后者在弦高接近半径时误差可达数十个百分点。
 * @note **弦高公差不得超过半径**：最长弦（2R）对应的弦高恰为 R，超过即无解；
 *       此时根号内仍为正但解出的弦长大于 2R，几何上不存在该弦。
 * @note **失败不改写**：失败路径上 `*stepOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnStep_Adaptive
 */
XnStatus XnStep_ChordHeight(double radius, double chordTol, double* stepOut);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MATH_STEP_H */
