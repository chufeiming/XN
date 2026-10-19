/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Speed.h
 *  模块:   math（L1 CAM 数学） / speed（进给与速度链）
 *  职责:   恒线速到实际转速/实际线速/实际进给的求解契约与约束取小口径
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **封顶后必须如实回写实际线速**（`03 篇` §5.3）。恒线速 `n = 1000·v_c/(π·D)`
 *      被 `rpmMax` 封顶时，实际线速只有 `π·D·n/1000`；若仍把目标线速报给上层，
 *      工时与刀具寿命估算会全部偏乐观。故本契约强制同时回报实际转速、实际线速
 *      与封顶标志，进给也**按实际转速**反算。
 *
 *      **扭矩是切宽约束，不是进给约束**（`03 篇` §5.2 的表格行）。扭矩给出的是
 *      "切宽上限" `A_e ≤ T_max·1000/(k_c·R)`，把它当进给上限塞进取小式，
 *      等于凭空再压一道进给，工时会系统性偏保守。功率项与扭矩项同时存在是
 *      大扭矩低速机床的常态：小切宽时功率富余而扭矩见底，大切宽时相反。
 *
 *      **本层不内置材料表，也不消费刀具额定值**（`03 篇` §5.2 的裁决）。比切削能
 *      `k_c` 与目标单齿进给来自材料知识库（L11），本入口只提供约束链的求解；
 *      刀具额定线速、额定切宽、额定切深由调用方按 `XnTool` 先裁剪后再传入——
 *      L1 不依赖 L2 刀具库，依赖方向只向下。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnSpeedIn、XnSpeedOut、XnSpeed_Resolve
 *  不变量: 成功路径上转速落在 `rpmMin`..`rpmMax` 区间内；实际线速与实际转速
 *          满足 `v_c = π·D·n/1000`；进给恒为正且有限；失败路径不改写出参
 *  线程:   immutable（纯函数，无共享可变状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev2  W56：补 `XnSpeed_Resolve` 的"**结构体入参的浮点字段
 *                    非有限 ⇒ `XN_BAD_PARAM`**" `@retval`（**纯注释，零 ABI**，
 *                    D-94 第三类浮点入参）
 *      2026-10-19  rev1  初版（L1 数学契约补齐组：由 CAM 原型冻结而来）
 *============================================================================*/
#ifndef XN_MATH_SPEED_H
#define XN_MATH_SPEED_H

#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 速度链输入（版本化）[EVOLVING]
 *
 *  @note 单位纪律：线速 m/min、转速 rpm、进给 mm/min、长度 mm、功率 kW、
 *        扭矩 N·m、比切削能 N/mm²。**内部不做单位换算**——换算只允许发生在
 *        NC 输出与宿主 API 两个边界（`XN/Math/Pos.h` 的单位纪律）。
 */
typedef struct XnSpeedIn {
    int32_t structSize; ///< 必须为 `sizeof(XnSpeedIn)`；版本化打头
    double  vcTarget;   ///< 目标线速（m/min；> 0）
    double  dia;        ///< 刀具直径（mm；> 0）
    int32_t teeth;      ///< 刃数（> 0）
    double  fzTarget;   ///< 目标单齿进给（mm/z；> 0）
    double  maxFz;      ///< 单齿进给上限（mm/z；<= 0 表示不约束）
    double  rpmMin;     ///< 最低转速（rpm）
    double  rpmMax;     ///< 最高转速（rpm；> 0）
    double  feedMax;    ///< 机床进给上限（mm/min；<= 0 表示不约束）
    double  powerKw;    ///< 可用功率（kW；<= 0 表示不约束功率项）
    double  kc;         ///< 比切削能（N/mm²；<= 0 表示不约束功率项）
    double  ae;         ///< 切宽（mm）
    double  ap;         ///< 切深（mm）
    double  torqueNm;   ///< 主轴扭矩上限（N·m；<= 0 表示不约束）
    double  rEff;       ///< 刀具有效回转半径（mm；扭矩约束用；> 0）
} XnSpeedIn;

/** 速度链输出（版本化）[EVOLVING] */
typedef struct XnSpeedOut {
    int32_t structSize; ///< 必须为 `sizeof(XnSpeedOut)`；版本化打头
    double  rpm;        ///< 实际转速（rpm）
    double  vcActual;   ///< 实际线速（m/min；封顶后为真实线速，非目标线速）
    double  feed;       ///< 实际进给（mm/min；按实际转速反算）
    double  aeMaxTorque;///< 扭矩上限允许的最大切宽（mm；<= 0 表示未计算）
    int32_t capped;     ///< 非 0 = 恒线速被转速上限封顶（已退化为恒转速）
    int32_t feedLimited;///< 非 0 = 进给被约束项压低（不是单齿载荷项单独决定）
} XnSpeedOut;

/**
 * @brief 求解速度链：恒线速到实际转速、实际线速与实际进给。[STABLE]
 * @param[in]  in  速度链输入（`in->structSize` 必须为 `sizeof(XnSpeedIn)`）。
 * @param[out] out 速度链输出（`out->structSize` 必须为 `sizeof(XnSpeedOut)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针或 `structSize` 不符），或转速区间自相
 *         矛盾（`rpmMin` 大于 `rpmMax`）。
 * @retval XN_BAD_PARAM `in` 的**下列浮点字段任一非有限**（NaN/±Inf）：
 *              `maxFz` / `rpmMin` / `feedMax` / `powerKw` / `kc` / `ae` / `ap` /
 *              `torqueNm` / `rEff`。
 * @note **"约束项"字段（`maxFz` / `feedMax` / `powerKw` / `kc` / `ae` / `ap` /
 *       `torqueNm` / `rEff`）非有限 ⇒ 显式报错**：这些字段以"`<= 0` 表示不约束"
 *       的方式表达"无约束"，若非有限值被当成"无约束"**静默忽略**，产出的进给
 *       会**偏乐观**（工时与刀具寿命估算随之偏乐观）⇒ 故一律拒绝，不夹值、
 *       不换缺省（`23 篇` D-94 的第三类浮点入参）。
 * @retval XN_MATH_DEGENERATE 退化几何（直径、目标线速、目标单齿进给或转速上限
 *         非正，刃数非正）。
 * @note **求解链**：`n = 1000·v_c/(π·D)`；`n = clamp(n, rpmMin, rpmMax)`；
 *       **按封顶后的 n 回写实际线速** `v_c = π·D·n/1000`；
 *       `f_tooth = n·z·min(maxFz, f_z_target)`；
 *       `f_power = P·60000/(k_c·A_e·A_p)`；
 *       `f = min(f_tooth, f_power, feedMax)`。
 * @note **扭矩不进取小**：扭矩给出切宽上限 `A_e ≤ T_max·1000/(k_c·R)`，经
 *       `out->aeMaxTorque` 回报，由调用方据此收窄切宽；它不是进给约束。
 * @note **封顶后必须用实际线速反算进给**：否则工时与刀具寿命估算会全部偏乐观
 *       （`03 篇` §5.3）。`out->capped` 非 0 即表示恒线速已退化为恒转速。
 * @note **本入口不消费刀具额定值**（额定线速、额定切宽、额定切深）：调用方须
 *       先按刀具实体裁剪 `vcTarget`/`ae`/`ap` 再传入。理由：L1 不依赖 L2
 *       刀具库，且材料知识库归 L11（`03 篇` §5.2 的裁决）。
 * @note **失败不改写**：失败路径上 `*out` 保持调用方原值。
 * @warning 并发约束：immutable，本入口可被多线程并发调用。
 */
XnStatus XnSpeed_Resolve(const XnSpeedIn* in, XnSpeedOut* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MATH_SPEED_H */
