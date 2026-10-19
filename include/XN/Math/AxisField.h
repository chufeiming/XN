/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   AxisField.h
 *  模块:   math（L1 CAM 数学） / axisField（刀轴向量场）
 *  职责:   刀轴 roll 参考的平行输运与刀轴球面插值契约（法向连续化原语）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **刀轴方向定了，roll 没定**（`03 篇` §3.2）。相邻刀位之间若 roll 任意，
 *      IK 会解出任意大的 A/B/C 跳变，表现为机床抖动。本层提供 roll 的传播规则：
 *      平行输运（零扭转标架的离散形式）。被否决的 Frenet 标架在曲率拐点处无定义，
 *      固定世界向量投影法在法向与投影轴平行时整片退化。
 *
 *      **最小旋转用闭式给出，不用三角函数**：单位向量之间的旋转满足
 *      `cosφ = a·b`、`sinφ = |a×b|`，故 Rodrigues 公式的两项系数由点积与叉积
 *      直接得出，不调用 `sin`/`cos`——没有 sincos 融合风险，逐位可复现
 *      （`00 篇` P6 的确定性纪律）。角度读数用 `atan2`，它不在 sincos 融合
 *      路径上，且同输入逐位可复现。
 *
 *      **法向翻转时 roll 有确定延续**（`03 篇` §3.2 新增约定）：目标法向与来源
 *      法向反向（`a = −b`，如跨越锥顶锐边）时转轴不定，本契约规定**以来源
 *      roll 为转轴旋转 π**，从而 roll 原样保留，而不是任选一个。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos
 *  导出:   XnRoll、XnAxis_Transport、XnAxis_Slerp
 *  不变量: 成功路径上 roll 输出恒为单位长度且与目标刀轴正交；失败路径不改写
 *          任何出参；角度读数恒落在 [0, π]
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型冻结而来）
 *============================================================================*/
#ifndef XN_MATH_AXISFIELD_H
#define XN_MATH_AXISFIELD_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/** roll 参考向量（切平面内、垂直于刀轴的参考方向）[STABLE]
 *
 *  @note **为什么要有这个别名**：roll 的语义（"绕刀轴的参考方向"）无法由
 *        `XnVec3` 这个通用三维向量承载，只能靠注释说明——而注释会被读漏。
 *        语义别名让类型本身携带这层信息，且它是 `XnVec3` 的别名，**内存布局
 *        与 ABI 完全一致**，不引入任何新的数据形态。
 *  @note roll 必须与所在刀轴正交且非零长度，否则本层的两个入口都判退化。
 */
typedef XnVec3 XnRoll;

/**
 * @brief 平行输运：把来源刀轴的 roll 参考平行搬到目标刀轴。[STABLE]
 * @param[in]  from       来源刀轴（单位向量；不可空）。
 * @param[in]  to         目标刀轴（单位向量；不可空）。
 * @param[in]  roll       来源 roll 参考（非零长度且与 `from` 正交；不可空）。
 * @param[out] rollOut    接收输运后的 roll 参考（单位向量；不可空）。
 * @param[out] angleRadOut 接收两刀轴之间的夹角（rad，落在 [0, π]；可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `from`、`to`、`roll` 或 `rollOut` 为 NULL。
 * @retval XN_MATH_SINGULAR 刀轴零长度（无方向可定向）。
 * @retval XN_MATH_DEGENERATE 退化几何（分量非有限、刀轴非单位、roll 未与来源
 *         刀轴正交、或 roll 零长度）。
 * @note **公式**：Rodrigues 最小旋转 `t' = t·cosφ + (k×t)·sinφ + k·(k·t)·(1−cosφ)`，
 *       其中 `k = (a×b)/sinφ`，而 `cosφ = a·b`、`sinφ = |a×b|` 由点积叉积闭式
 *       给出——**不调用 `sin`/`cos`**，故无 sincos 融合风险、逐位可复现。
 * @note **法向翻转约定**：来源与目标刀轴反向时（`a = −b`），以 `roll` 为转轴
 *       旋转 π，`roll` 本身原样保留（`03 篇` §3.2）。
 * @note **失败不改写**：失败路径上 `*rollOut` 与 `*angleRadOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnAxis_Slerp
 */
XnStatus XnAxis_Transport(const XnAxis* from, const XnAxis* to,
                           const XnRoll* roll, XnRoll* rollOut,
                           double* angleRadOut);

/**
 * @brief 刀轴球面线性插值（沿最短弧）。[STABLE]
 * @param[in]  v0  起始刀轴（单位向量；不可空）。
 * @param[in]  v1  终止刀轴（单位向量；不可空）。
 * @param[in]  t   插值参数（落在 [0, 1]；0 = `v0`，1 = `v1`）。
 * @param[out] out 接收插值刀轴（单位向量；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针，或 `t` 不在 [0, 1] 或非有限）。
 * @retval XN_MATH_SINGULAR 刀轴零长度（无方向可定向）。
 * @retval XN_MATH_DEGENERATE 退化几何（分量非有限、刀轴非单位，或两刀轴反向
 *         ——此时最短弧不唯一）。
 * @note **公式**：`SlERP(V0,V1,t) = (sin((1−t)Ω)/sinΩ)·V0 + (sin(tΩ)/sinΩ)·V1`，
 *       `Ω = ∠(V0,V1)`。**禁止**用分量线性插值再归一化替代——那会改变角度随
 *       时间的分布，角速度不可控（`08 篇` §4.2）。
 * @note **同向与反向是两回事**：两刀轴同向时无旋转可插，直接返回 `v0`；反向时
 *       最短弧不唯一（存在无数条等长弧），本契约判退化而不是任选一条。
 * @note **失败不改写**：失败路径上 `*out` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnAxis_Transport
 */
XnStatus XnAxis_Slerp(const XnAxis* v0, const XnAxis* v1, double t, XnAxis* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MATH_AXISFIELD_H */
