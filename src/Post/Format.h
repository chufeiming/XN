/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Format.h
 *  模块:   src / Post（L10 后处理）/ **层内内部头**（非公共头 ⇒ 不进 ABI 面）
 *  职责:   定点量化与生效小数位的**唯一**实现（L10 层内共享）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **为什么要有这个文件**：「控制器分辨得出多少」这件事在 L10 内**必须只有
 *      一份算术**——① NC 写出器把数值渲染成**文本**（`src/Post/NcWriter.cpp` 的
 *      `FormatValue`：先乘后舍、逢半远离零、负零归一）；② 钻削支路的旋转模态
 *      判据（G2，`src/Post/Emitter.cpp` 的 `CheckCycleRotary`）要回答「已发出的
 *      姿态与所需姿态**是不是同一个姿态**」。
 *
 *      **判据必须是「按控制器分辨率量化后精确相等」**，理由是**结构**而非量级：
 *        - 用**浮点相等** ⇒ 把**渲染后同文本**的两个角判成不一致 ⇒ **误拒合法
 *          程序**（假报错）；
 *        - 用**容差** ⇒ 留出一个「控制器**看得见**差异却被放过」的窗口 ⇒
 *          **fail-open**（钻孔在**错误位姿**执行 ⇒ 过切/撞机）；
 *        - 用**量化后精确相等** ⇒ 窗口 = **0** ⇒ 不存在「控制器看得见却放过」
 *          的点（安全论证**不靠量级、靠结构**）。
 *      而「控制器分辨率」= **写出器实际用的那个 decimals** ⇒ 量化算术与
 *      decimals 公式**必须**与写出器**同一份** ⇒ 抄两份必然分叉（分叉后判据
 *      与控制器所见脱节 ⇒ 恰好在最危险的时候失配）⇒ 本文件把两份收敛为
 *      **一份** ⇒ 分叉**不可能**再发生。
 *
 *      **本文件是层内内部头**：`include/` 下是**公共契约面**（ABI 冻结），本文件
 *      **不**属于它 ⇒ **不进 ABI 快照**、**不**承诺任何对外符号。引用方式用
 *      **尖括号**（`<Post/Format.h>`）：`src/` 已在各层目标的私有 include 路径上
 *      （`CMakeLists.txt` 的 `target_include_directories(... PRIVATE .../src)`）
 *      ⇒ 路径**与 CWD 无关**（不用 `"../Foo.h"` 那种依赖 CWD 的相对写法）。
 *      ⚠️ 尖括号写法**不进入** `tools/lint.py` 的 L001 与 `tools/depscan.py` 的
 *      D001/D002 引号 include 扫描（两者都只扫**双引号**形式）⇒ 本文件**不构成**
 *      对门禁的规避：**公共头的引用路径一个未改**，被引的仍是 `XN/...` 白名单内
 *      的路径。先例：`src/Sim/SegmentLength.h`（W167 建）、`src/Sim/StationIndex.h`
 *      （W146 建）。
 *
 *      **舍入口径（本文件唯一的量化语义；写出器逐字同款）**：
 *        ① **先乘后舍**：`scaled = value × 10^dec`，再对 `scaled` 取整；
 *        ② **逢半远离零**：`|scaled| + 0.5` 向零截断（等价 round-half-away）；
 *        ③ **负零归一**：舍入后幅值为 0 ⇒ **不带负号**（`-0.0004` 在 3 位下
 *           渲染成 `0.000`）；
 *        ④ **符号取自 `scaled`**（**不是**取自 `value`）⇒ `-0.0` 与 `+0.0`
 *           同归 0；
 *        ⑤ **非有限 / 越界 ⇒ 失败**（**不产出**任何量化值 ⇒ 调用方必须把
 *           「量化不出来」判成**不可表达**，**不得**当成「相同」）。
 *      ★ 写出器的 `FormatValue` **改调本文件的 `Quantize`** ⇒ 「写出的文本」与
 *      「比较用的量化值」**在算术层面就是同一次计算** ⇒ **不可能漂移**。
 *
 *      **「生效 decimals」的唯一来源**：写出器在 `XnNcWriter_Begin` 期算出并固化
 *      它；本文件的 `EffectiveDecimals` **就是那份算式**（选项优先、其次方言
 *      默认 + 区间检查 + 方言上限检查）⇒ 写出器与判据侧**调同一个函数**、
 *      **喂同一对入参** ⇒ 两处**不可能**算出不同的值。
 *------------------------------------------------------------------------------
 *  依赖:   XN/Core/Status.h、XN/Post/Dialect.h
 *  导出:   xn_post_format::EffectiveDecimals / Quantize / XnPostFixed
 *  不变量: Quantize 成功 ⇒ `units` = 写出器渲染同一数值时用的那个定点整数
 *          （含符号）；Quantize 失败 ⇒ `*out` **未被改写**；EffectiveDecimals
 *          成功 ⇒ 返回值 == 写出器 `XnNcWriter_Begin` 固化的那个 `decimals`
 *          （同一函数、同一对入参 ⇒ 逐位相同）
 *  线程:   无状态（纯函数；可被任意线程并发调用）
 *  变更:
 *      2026-10-21  rev1  W170：初版（D-197 ⑤①）——把写出器的定点量化与「生效
 *              decimals」公式提成**一份**实现 ⇒ 钻削支路的旋转模态判据（G2）
 *              得以按**控制器分辨率**比较 ⇒ **零 fail-open 窗口**
 *============================================================================*/
#ifndef XN_SRC_POST_FORMAT_H
#define XN_SRC_POST_FORMAT_H

#include "XN/Core/Status.h"
#include "XN/Post/Dialect.h"

#include <math.h>

namespace xn_post_format {

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr int32_t kMinDecimals = 2;    ///< 小数位下限（方言契约）
constexpr int32_t kMaxDecimals = 6;    ///< 小数位上限（与方言 `decimalsMax` 同域）

/// 定点量化结果。
typedef struct XnPostFixed {
    int64_t units;  ///< 带符号量化值（单位 = 10^-dec；符号与写出器一致）
    int64_t scale;  ///< 10^dec（把 `units` 除以它得整数部分）
} XnPostFixed;

/// 生效小数位：**选项优先、其次方言默认**；并做合法性检查。
///
/// @param optDecimals 选项给定的小数位（0 或负 = 用方言默认）
/// @param dialect     方言表（只读）
/// @param outDec      出参（收到生效小数位；**仅在成功时**被改写）
/// @return `XN_OK` = 成功；`XN_BAD_PARAM` = 小数位越界（不在 2..6）；
///         `XN_POST_UNREPRESENTABLE` = 超出该控制器的上限
/// @note **口径逐字同款于写出器**：选项优先、其次方言默认；小数位必须落在
///       2..6；且不得超出方言自报的 `decimalsMax` ⇒ 越界即**整次翻译早失败**
///       （**不**产生第二个错误码）。
/// @note 写出器侧与判据侧**调同一个函数**、**喂同一对入参** ⇒ 两处算出的值
///       **不可能不同** ⇒ 「比较用的分辨率」就是「控制器实际看到的分辨率」。
inline XnStatus EffectiveDecimals(int32_t optDecimals, const XnDialectTable* dialect,
                                  int32_t* outDec)
{
    if ((dialect == nullptr) || (outDec == nullptr)) {
        return XN_BAD_PARAM;
    }
    const int32_t dec = (optDecimals > 0) ? optDecimals : dialect->decimals;
    if ((dec < kMinDecimals) || (dec > kMaxDecimals)) {
        return XN_BAD_PARAM;
    }
    if ((dialect->decimalsMax > 0) && (dec > dialect->decimalsMax)) {
        return XN_POST_UNREPRESENTABLE;
    }
    *outDec = dec;
    return XN_OK;
}

/// 定点量化：把 `value` 按 `dec` 位小数量化成一个**带符号**整数。
///
/// @param value 待量化的数值
/// @param dec   小数位（0 = 整数；合法区间 0..6）
/// @param out   出参（收到量化结果；**仅在成功时**被改写）
/// @return 1 = 成功；0 = 失败（值非有限 / `dec` 越界 / 缩放后越界）
/// @note **舍入口径**（与写出器逐字同款）：先乘后舍、逢半远离零、负零归一、
///       符号取自缩放后的值 ⇒ 量化值与写出器渲染出的文本**一一对应**。
/// @note **带符号是安全要求**：只比幅值会把 `+1.0004` 与 `-1.0004` 判成相同
///       （而写出器渲染成 `A1.000` 与 `A-1.000` —— **控制器看得见差异**）
///       ⇒ 那就是 fail-open。
/// @note **失败必须判「不可表达」**：失败时**不产出**量化值 ⇒ 调用方**不得**
///       把「量化不出来」当成「两者相同」。
inline int32_t Quantize(double value, int32_t dec, XnPostFixed* out)
{
    if (out == nullptr) {
        return 0;
    }
    if (!isfinite(value)) {
        return 0;
    }
    if ((dec < 0) || (dec > kMaxDecimals)) {
        return 0;
    }
    int64_t p10 = 1;
    for (int32_t i = 0; i < dec; ++i) {
        p10 *= 10;
    }
    const double scaled = value * static_cast<double>(p10);
    if ((scaled > 9.0e15) || (scaled < -9.0e15)) {
        return 0;
    }
    const double mag = (scaled < 0.0) ? -scaled : scaled;
    const int64_t n = static_cast<int64_t>(mag + 0.5);
    const int32_t neg = ((scaled < 0.0) && (n != 0)) ? 1 : 0;
    out->units = (neg != 0) ? -n : n;
    out->scale = p10;
    return 1;
}

}  // namespace xn_post_format

#endif /* XN_SRC_POST_FORMAT_H */
