/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Entry.h
 *  模块:   math（L1 CAM 数学） / entry（进刀几何判据与参数化）
 *  职责:   螺旋进刀的自交与撞壁判据、摆线与 HSM 的啮合弧角及径向切深契约
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **判据逐条给出，不逐条设出参**（`03 篇` §4.1）。螺旋进刀的失败原因有
 *      多种（撞壁、相邻圈自交、螺旋角越界、刃长不足、径向螺距越界），逐个
 *      设布尔出参会让调用方写一串 `if`，且新增判据时必然漏改调用点。位掩码
 *      让"哪几条不过"一次读出，且**新增判据只需追加一位**。
 *
 *      **数值退化与工艺判据分属两类错误码**：半径非正、螺距非正、刃数非正等
 *      是**数值退化**（`XN_MATH_DEGENERATE`，`03 篇` §4.1 的 H5 明文如此），
 *      撞壁、相邻圈自交等是**工艺判据不通过**（`XN_MATH_SELF_INTERSECT`）。
 *      两者处置不同：前者是输入非法，后者要交 L6 改参数。
 *
 *      **`Rc` 一名两义必须消歧**：03 篇 §4.2 的"摆动圆半径"（振荡圆）与 07 篇
 *      §7.1 的球头刀半径是两回事，同名会让两族判据被误配。故本契约用
 *      `rcOsc`（摆动圆半径）与 `rBall`（刀球半径）两个名字，且**分别绑定到
 *      各自的公式**——摆线族用 `rcOsc`，HSM 族用 `rBall`。
 *
 *      **两个"弧角"也是两回事**：07 篇 §7.1 的啮合弧角（全角，判啮合是否
 *      充分）与 03 篇 §4.2 的前进/回退弧角（摆线循环圆的一周内的分段）是
 *      不同的量，文档里都写作 θ。本契约用不同的出参名与不同的公式区分。
 *
 *      **本契约的摆线选项曾与 L6 撞名，已改名（D-109）**：L1 的摆线选项原名
 *      `XnTrochoidOpts`，与 L6 `Strategy/Trochoid.h` 的同名结构体**字段完全
 *      不同** ⇒ 同名不同布局的类型同时存在于一个程序 ⇒ 违反 ODR ⇒
 *      `sizeof` 在不同 TU 算出不同值 ⇒ 版本化守卫判据在不同 TU 不一致 ⇒
 *      字段可能在错误偏移上被读写 ⇒ **静默的错误几何**。
 *      ⇒ 按 **D-23** 改名（不豁免）：本类型改名 `XnEntryTrochoidOpts`，
 *      **与消费它的入口族 `XnEntry_*` 对齐**；L6 侧一字不改。
 *      ⇒ **布局零变化**（只改名，不动字段）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos
 *  导出:   XnHelixFail、XnHelixOpts、XnEntryTrochoidOpts、
 *          XnEntry_HelixCheck、XnEntry_HelixAngle、XnEntry_HelixPoint、
 *          XnEntry_TrochoidEngage、XnEntry_TrochoidArcAngles、
 *          XnEntry_TrochoidStepFromApRad、XnEntry_TrochoidPoint、
 *          XnEntry_HsmEngageAngle
 *  不变量: 成功路径上出参恒有限；除螺旋判据失败路径（该路径按契约写出失败
 *          掩码）外，失败路径不改写任何出参
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  W64：`XnTrochoidOpts` 改名 `XnEntryTrochoidOpts`
 *                    （**只改名、布局零变化**）——消除与 L6 `Strategy/Trochoid.h`
 *                    的 `XnTrochoidOpts` 的 **ODR 违规**（D-109 / D-23）
 *      2026-10-20  rev2  W56：补 8 个入口的"**结构体入参的浮点字段非有限 ⇒
 *                    `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，D-94 第三类
 *                    浮点入参）
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型冻结而来）
 *============================================================================*/
#ifndef XN_MATH_ENTRY_H
#define XN_MATH_ENTRY_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 螺旋进刀判据的失败位掩码（各位可按位与组合）[STABLE]
 *
 *  @note 位序即追加序：新增判据只追加更高位，**既有位的取值永不变**，
 *        故掩码可跨版本安全传递。
 */
typedef enum XnHelixFail {
    XN_HELIX_FAIL_NONE   = 0,  ///< 无失败（全部判据通过）
    XN_HELIX_FAIL_WALL   = 1,  ///< H1 撞壁：刀具扫掠环外缘超出腔壁
    XN_HELIX_FAIL_SELF   = 2,  ///< H2 相邻圈不自交：螺距不大于每转送进量
    XN_HELIX_FAIL_ANGLE  = 4,  ///< H3 螺旋角越界：不在 [2°, 10°] 区间内
    XN_HELIX_FAIL_FLUTE  = 8,  ///< H4 刃长相容：总降深超过刃长
    XN_HELIX_FAIL_RADIAL = 16  ///< 径向螺距越界：每转径向推进量超过两倍刀具半径
} XnHelixFail;

/** 螺旋进刀选项（版本化）[EVOLVING]
 *
 *  @note 判据 H1–H4 与径向螺距用本结构体；H5（半径非退化）由本结构体的
 *        `radius` 表达，其失败是**数值退化**而非工艺判据。
 */
typedef struct XnHelixOpts {
    int32_t structSize; ///< 必须为 `sizeof(XnHelixOpts)`；版本化打头
    double  cx;         ///< 螺旋中心 X（mm）
    double  cy;         ///< 螺旋中心 Y（mm）
    double  z0;         ///< 起始 Z 高度（mm）
    double  radius;     ///< 螺旋半径 r_h（mm，> 0）
    double  pitch;      ///< 螺距 p（mm/rev，> 0）
    double  turns;      ///< 圈数 n（> 0）
    int32_t sense;      ///< 旋向（+1 或 −1；取值须为这两个值之一）
    double  rEff;       ///< 刀具有效半径 R_eff（mm，>= 0）
    double  wallRadius; ///< 腔壁半径 r_wall（mm）
    double  clearance;  ///< 边距 clearance（mm）
    int32_t teeth;      ///< 刃数 z（> 0）
    double  fz;         ///< 单齿进给（mm/z，> 0）
    double  fluteLen;   ///< 刃长（mm）
    double  radialPitch;///< 径向螺距（每转径向推进量，mm；<= 0 表示不检查此项）
} XnHelixOpts;

/** 摆线与 HSM 选项（版本化）[EVOLVING]
 *
 *  @note **两个半径不可互换**：`rcOsc` 是摆线振荡圆半径（`03 篇` §4.2 的 R_c），
 *        `rBall` 是刀球半径（`07 篇` §13 的 R_ball）。摆线族的弧角与径向切深
 *        用 `rcOsc`，HSM 族的啮合弧角用 `rBall`。
 *
 *  @note ⚠️ **本类型与 L6 的 `XnTrochoidOpts` 同名不同义，故改名（D-109）**：
 *        `include/XN/Math/Entry.h`（L1，本类型）与
 *        `include/XN/Strategy/Trochoid.h`（L6）**各自定义了一个
 *        `XnTrochoidOpts`**，字段完全不同（本类型 5 个 double，L6 那个 8 个
 *        double）⇒ **同名不同布局的两个类型同时存在于一个程序** ⇒ 违反 ODR
 *        ⇒ 改名前 `sizeof` 在不同 TU **算出不同值** ⇒
 *        `opts->structSize != sizeof(...)` 这道版本化守卫**在不同 TU 判据不同**
 *        ⇒ 调用方把 A 结构体传给 B 入口时守卫可能「恰好通过」，随后字段在
 *        **错误偏移**上被读写 ⇒ **静默的错误几何**。
 *        ⇒ 处置：按 **D-23（规则撞上合法领域概念时改名而非开豁免）**，
 *        **L1 侧改名**为 `XnEntryTrochoidOpts`，**L6 侧一字不改**
 *        （L6 那个被 `XnHsmOpts` 类型别名、两个族实现与参数描述表广泛引用，
 *        爆炸半径大得多）。**新名与消费它的入口族 `XnEntry_*` 对齐**，
 *        一眼可辨其服务于哪一族入口。
 *        ⇒ **布局零变化**：只改名、不动字段 ⇒ 各字段偏移与 `sizeof` 完全不变。
 */
typedef struct XnEntryTrochoidOpts {
    int32_t structSize; ///< 必须为 `sizeof(XnEntryTrochoidOpts)`；版本化打头
    double  rcOsc;       ///< 摆动圆半径 R_c（mm，> 0；摆线族用）
    double  rBall;       ///< 刀球半径 R_ball（mm；HSM 族用；> 0）
    double  ae;          ///< 径向步距（mm，>= 0；啮合弧角判据用）
    double  v;           ///< 前进速度（mm/min，>= 0）
    double  omega;       ///< 摆动频率（rad/min，> 0）
} XnEntryTrochoidOpts;

/**
 * @brief 螺旋进刀判据求值（撞壁 / 自交 / 螺旋角 / 刃长 / 径向螺距）。[STABLE]
 * @param[in]  opts     螺旋选项（`opts->structSize` 必须为 `sizeof(XnHelixOpts)`）。
 * @param[out] failMask 接收失败位掩码（`XnHelixFail` 的按位组合；全部通过时为
 *                      `XN_HELIX_FAIL_NONE`；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `cx` / `cy` / `z0` / `wallRadius` / `clearance` / `fluteLen` /
 *              `radialPitch`。
 * @retval XN_MATH_DEGENERATE 数值退化（半径、螺距、圈数、刃数、单齿进给非正，
 *         或刀具有效半径为负）。
 * @retval XN_MATH_SELF_INTERSECT 工艺判据不通过（原因见 `failMask`）。
 * @note **判据**（`03 篇` §4.1）：H1 撞壁 `r_h + R_eff ≤ r_wall − clearance`；
 *       H2 相邻圈不自交 `p > z·fz`；H3 螺旋角 `atan(p/(2π·r_h)) ∈ [2°, 10°]`；
 *       H4 刃长相容 `n·p ≤ fluteLen`；径向螺距 `≤ 2·R_eff`。
 * @note **H5 半径非退化不占掩码位**：半径非正按 `03 篇` §4.1 的明文返回
 *       `XN_MATH_DEGENERATE`（它是数值退化，不是工艺判据），故失败掩码里
 *       没有对应位。
 * @note **掩码是失败原因本身，故在判据失败路径上写出**：返回
 *       `XN_MATH_SELF_INTERSECT` 时 `*failMask` 必被写入，调用方据此知道
 *       "哪几条不过"并去改参数；只有参数非法与数值退化这两类失败（与判据
 *       无关、没有"哪几条不过"可言）才不改写 `*failMask`。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnHelixFail
 */
XnStatus XnEntry_HelixCheck(const XnHelixOpts* opts, int32_t* failMask);

/**
 * @brief 求螺旋角（度）。[STABLE]
 * @param[in]  opts      螺旋选项（`opts->structSize` 必须为 `sizeof(XnHelixOpts)`）。
 * @param[out] angleDegOut 接收螺旋角（度；`atan(p/(2π·r_h))`；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `cx` / `cy` / `z0` / `turns` / `rEff` / `wallRadius` / `clearance` /
 *              `fz` / `fluteLen` / `radialPitch`。
 * @retval XN_MATH_DEGENERATE 数值退化（半径或螺距非正，或分量非有限）。
 * @note 本入口**只算角、不判区间**：区间判据由 `XnEntry_HelixCheck` 的 H3 承担，
 *       拆开是因为策略层常需要在不判红的情况下把角度报给用户看。
 * @note **失败不改写**：失败路径上 `*angleDegOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_HelixCheck
 */
XnStatus XnEntry_HelixAngle(const XnHelixOpts* opts, double* angleDegOut);

/**
 * @brief 螺旋参数化求点。[STABLE]
 * @param[in]  opts   螺旋选项（`opts->structSize` 必须为 `sizeof(XnHelixOpts)`）。
 * @param[in]  theta  螺旋参数（rad；从 0 起算，方向随 `opts->sense`）。
 * @param[out] ptOut  接收螺旋上的点（mm；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、`structSize` 不符，或 `sense` 不是 ±1）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `turns` / `rEff` / `wallRadius` / `clearance` / `fz` / `fluteLen` /
 *              `radialPitch`。
 * @retval XN_MATH_DEGENERATE 数值退化（半径或螺距非正，或参数非有限）。
 * @note **公式**：`x = cx + r_h·cosθ`；`y = cy + r_h·sinθ`；
 *       `z = z0 − sense·(p/2π)·θ`（`03 篇` §4.1）。
 * @note **失败不改写**：失败路径上 `*ptOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_HelixCheck
 */
XnStatus XnEntry_HelixPoint(const XnHelixOpts* opts, double theta, XnVec3* ptOut);

/**
 * @brief 求摆线啮合弧角与自动径向切深。[STABLE]
 * @param[in]  opts       摆线选项（`opts->structSize` 必须为 `sizeof(XnEntryTrochoidOpts)`）。
 * @param[out] thetaRadOut 接收啮合弧角（全角，rad；`2·arctan(ae/(2·rcOsc))`；不可空）。
 * @param[out] apRadOut   接收摆线自动提供的径向切深（mm；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `rBall` / `v` / `omega`。
 * @retval XN_MATH_DEGENERATE 数值退化（摆动圆半径非正或径向步距为负）。
 * @note **公式**（`07 篇` §7.1）：啮合弧角 `θ = 2·arctan(ae/(2·rcOsc))`；
 *       径向切深 `ap_rad = 2·rcOsc·(1 − rcOsc/sqrt(rcOsc² + (ae/2)²))`。
 * @note **径向切深用精确式，不用小角度近似**：近似式 `ap_rad ≈ ae²/(4·rcOsc)`
 *       在 `ae/(2·rcOsc)` 接近 1 时误差过大；且近似式与本契约的精确反解
 *       `XnEntry_TrochoidStepFromApRad` **不是互逆的一对**，混用会引入不可
 *       见的半径切深偏差。
 * @note **失败不改写**：失败路径上两个出参均保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_HsmEngageAngle
 */
XnStatus XnEntry_TrochoidEngage(const XnEntryTrochoidOpts* opts, double* thetaRadOut,
                                 double* apRadOut);

/**
 * @brief 求 HSM 啮合弧角（球头刀族）。[STABLE]
 * @param[in]  opts       摆线选项（`opts->structSize` 必须为 `sizeof(XnEntryTrochoidOpts)`）。
 * @param[out] thetaRadOut 接收啮合弧角（全角，rad；`2·arctan(ae/(2·rBall))`；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `rcOsc` / `v` / `omega`。
 * @retval XN_MATH_DEGENERATE 数值退化（刀球半径非正或径向步距为负）。
 * @note **公式**（`07 篇` §13）：`θ = 2·arctan(ae/(2·R_ball))`，角下限按工况
 *       取 45°–60°。本入口**只算角、不判下限**——下限是材料相关的工艺参数，
 *       归 L11 材料知识库，不在内核里写死。
 * @note **与摆线族分开的理由**：HSM 用刀球半径，摆线用振荡圆半径；公式形状
 *       相同而半径语义不同，故不合并成一个"半径来源可切换"的入口——那会让
 *       两族判据被误配，正是本契约要消除的歧义。
 * @note **失败不改写**：失败路径上 `*thetaRadOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_TrochoidEngage
 */
XnStatus XnEntry_HsmEngageAngle(const XnEntryTrochoidOpts* opts, double* thetaRadOut);

/**
 * @brief 求摆线循环圆的前进弧角与回退弧角。[STABLE]
 * @param[in]  opts      摆线选项（`opts->structSize` 必须为 `sizeof(XnEntryTrochoidOpts)`）。
 * @param[out] cutRadOut 接收前进弧角（rad；`2π − 2·arccos(α)`；不可空）。
 * @param[out] retRadOut 接收回退弧角（rad；`2·arccos(α)`；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `rBall` / `ae`。
 * @retval XN_MATH_DEGENERATE 数值退化（摆动圆半径或摆动频率非正、前进速度为负，
 *         或 `α = v/(R_c·ω)` 不落在 [0, 1)）。
 * @note **公式**（`03 篇` §4.2）：`α = v/(R_c·ω)`；`θ_ret = 2·arccos(α)`；
 *       `θ_cut = 2π − θ_ret`。`α → 1` 时退化为一个圆、刀具几乎原地打转，
 *       判为不可用（退化）。
 * @note **与啮合弧角不是同一个量**：本入口给出的是循环圆一周内的分段弧角，
 *       `XnEntry_TrochoidEngage` 给出的是刀具与材料的啮合全角。文档里两者
 *       都写作 θ，调用方不可混用。
 * @note **失败不改写**：失败路径上两个出参均保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_TrochoidEngage
 */
XnStatus XnEntry_TrochoidArcAngles(const XnEntryTrochoidOpts* opts, double* cutRadOut,
                                    double* retRadOut);

/**
 * @brief 由目标径向切深反解径向步距（精确解）。[STABLE]
 * @param[in]  opts   摆线选项（`opts->structSize` 必须为 `sizeof(XnEntryTrochoidOpts)`）。
 * @param[in]  apRad  目标径向切深（mm；>= 0；须小于 `2·rcOsc`）。
 * @param[out] aeOut  接收径向步距（mm；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `rBall` / `ae` / `v` / `omega`。
 * @retval XN_MATH_DEGENERATE 数值退化（摆动圆半径非正、目标径向切深为负，
 *         或目标径向切深不小于 `2·rcOsc`——该值不可达到）。
 * @note **公式**：`ap_rad = 2·R_c·(1 − R_c/sqrt(R_c² + (ae/2)²))` 的精确反解
 *       `ae = 2·R_c·sqrt(1/(1 − ap_rad/(2·R_c))² − 1)`。
 * @note **与文档近似式的差异**：07 篇 §7.2 写作 `ae = 2·sqrt(4·R_c·ap_rad)`，
 *       与其 §7.1 的近似式 `ap_rad ≈ ae²/(4·R_c)`（反解为 `ae ≈ 2·sqrt(R_c·ap_rad)`）
 *       相差一个因子 2。本契约按**精确关系**实现，故与 §7.2 的写法不一致；
 *       差异与改写建议见本轮契约补齐报告。
 * @note **失败不改写**：失败路径上 `*aeOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_TrochoidEngage
 */
XnStatus XnEntry_TrochoidStepFromApRad(const XnEntryTrochoidOpts* opts, double apRad,
                                       double* aeOut);

/**
 * @brief 求摆线刀心轨迹上的点。[STABLE]
 * @param[in]  opts   摆线选项（`opts->structSize` 必须为 `sizeof(XnEntryTrochoidOpts)`）。
 * @param[in]  t      时间参数（min；自 0 起算）。
 * @param[out] ptOut  接收刀心点（mm；不可空）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符）。
 * @retval XN_BAD_PARAM `opts` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `rBall` / `ae`。
 * @retval XN_MATH_DEGENERATE 数值退化（摆动圆半径或摆动频率非正，或参数非有限）。
 * @note **公式**（`03 篇` §4.2）：`C(t) = (v·t, 0)`；
 *       `T(t) = C(t) + R_c·(sin(ωt), −cos(ωt))`。
 * @note **失败不改写**：失败路径上 `*ptOut` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 * @see XnEntry_TrochoidArcAngles
 */
XnStatus XnEntry_TrochoidPoint(const XnEntryTrochoidOpts* opts, double t, XnVec3* ptOut);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MATH_ENTRY_H */
