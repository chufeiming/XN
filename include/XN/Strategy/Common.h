/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Common.h
 *  模块:   strategy（L6 刀路策略） / common（通用参数层）
 *  职责:   跨策略族**同义**的通用参数与公共约定的单一归属
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是 Wave 2 跨组口径冲突的裁决落点**（D-10）。
 *
 *      **冲突是什么**：策略族 A 组按"无宿主 + 族语义核心 ⇒ 族内定义并论证"
 *      落位（`ZLevel.h` 定义了 `stepDown`/`stepover`）；策略族 B 组按
 *      "跨族量 ⇒ 不在族内定义"落位（`Flowline.h` 等五个头都不定义，
 *      理由是"由通用参数层承载"）。**而通用参数层当时并不存在**——
 *      且 Wave 2 期间禁止新建共享头，因为两个组在同目录并行写会撞车。
 *      结果是同一件事（等高的 `stepDown`）在两组得出两种归属结论。
 *
 *      **裁决与依据**：
 *      ① **通用参数层建立**（本头）。Wave 2 期间不建是因为并发，
 *         现在两个策略组都已交付，`Strategy/` 无并发写入者，正是建它的时机。
 *      ② **判据从"是否跨族"改为"是否跨族同义"**。原先的二元判据
 *         （跨族 ⇒ 通用；不跨族 ⇒ 族内）把"跨族"与"同义"混为一谈，
 *         而真正决定归属的是**语义是否相同**：
 *
 *           - `chordTol`（弦高离散公差）、`passes`（走刀次数）、
 *             `stepover`（刀轨间距）、`safeZ`（安全面高度）、
 *             `selfCheck`（生成后自检）—— **跨族同义** ⇒ 本层。
 *           - 层高（`stepDown`）—— **同名不同义**：等高是 Z 向层高、
 *             轮廓是沿壁法向、平行是沿投影法向。放进通用层会出现
 *             "一个字段四种含义"的**静默错用**（且不报错，最难查）。
 *             ⇒ **留族内**，但各族的测量基准必须显式（投影法向 / 侧壁法向）。
 *      ③ **组合方式**：`XnStrategy_Run` 的 `opts` 形参**必须拆分**为
 *         `common` + `opts` 两个指针（见 `Strategy.h` 的 rev2）。
 *         若仍用单一 `const void*`，通用参数就只能"复制进每个族"，
 *         而那正是本裁决要消除的重复。
 *
 *      **为什么通用层归 L6 而非 L0**：它表达的是**加工语义**（刀轨间距、
 *      走刀次数、安全面），不是几何机制。按 `00 篇 §1` P3
 *      （机制进核心，语义交上层），它属于加工域，故在 L6。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos
 *  导出:   XnStratCommon、XnStratCommon_Default
 *  不变量: structSize == sizeof(XnStratCommon)；chordTol > 0；stepover > 0；
 *          passes >= 1；safeZ 的负值表示"取毛坯顶面"（由实现解析）
 *  线程:   immutable（纯 POD）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W58：补**非有限浮点入参的拒绝契约**与"本入口是默认值
 *                    填充器、不做非有限拒绝"的说明（纯注释，零 ABI；D-94 第三类
 *                    浮点入参）。
 *      2026-10-19  rev1  初版（负责人裁决 D-10：通用参数层的建立与组合方式）
 *============================================================================*/
#ifndef XN_STRATEGY_COMMON_H
#define XN_STRATEGY_COMMON_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 跨策略族通用的加工参数。[EVOLVING]
 *
 *  @note **本结构体与族选项结构体是"并列"而非"嵌套"**：调用方同时持有
 *        `common` 与族的 `opts`，由 `XnStrategy_Run` 分别传入。
 *        嵌套（把 common 放进每个族的 opts）会让每个族重复 6 个字段，
 *        改一次要改 10 处——那正是本层要消除的重复。
 *  @note **非有限浮点入参一律拒绝**（D-94 第三类浮点入参）：`chordTol` /
 *        `stepover` / `safeZ` 任一为 NaN / ±Inf ⇒ 消费方（`XnStrategy_Run`
 *        与各族族入口）返回 `XN_BAD_PARAM`，**失败时出参逐字节未改写**。
 *        理由：NaN 与任何值比较**恒为 false** ⇒ 穿过所有 `> tol` 类判据 ⇒
 *        **弦高/步距/抬刀判据静默失效**（可能产出自交刀路）；`+Inf` 穿得过
 *        `!(x > 0.0)` 这类判据。**不夹值、不换缺省**。
 */
typedef struct XnStratCommon {
    int32_t structSize;  ///< 必须为 `sizeof(XnStratCommon)`；版本化打头
    double  chordTol;    ///< 弦高离散公差（mm，> 0；刀轨点按此离散）
    double  stepover;    ///< 刀轨间距（mm，> 0；**测量基准由各族的投影法向决定**）
    int32_t passes;      ///< 走刀次数（>= 1；留量分刀用）
    double  safeZ;       ///< 安全面高度（mm，绝对 Z；**负值 = 取毛坯顶面**）
    int32_t selfCheck;   ///< 非 0 = 生成后自检过切（走 L9 `XnSim_CheckGouge`）
} XnStratCommon;

/**
 * @brief 写入通用参数的默认值。[STABLE]
 * @param[out] opts 接收默认值（就地写入）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认值取**刀具相关**的经验值（如 `chordTol = 0.02·D`），
 *       但本函数没有刀具入参，故只能给出**与刀径无关的绝对默认**；
 *       真正的刀径相关派生在策略实现期按 `op->tool` 计算。
 *       这是刻意的分层：通用层不依赖刀具实体，刀具几何属 L2。
 * @note **本入口是"默认值填充器"，不是校验入口**：`opts` 是**出参**（默认值
 *       写进去），**没有入参可校验** ⇒ 本入口**不做**非有限拒绝，也不该被
 *       当作校验对象。非有限的 `XnStratCommon` 由**消费方**（`XnStrategy_Run`
 *       与各族族入口）拒绝，见上方结构体注记。
 */
XnStatus XnStratCommon_Default(XnStratCommon* opts);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_STRATEGY_COMMON_H */
