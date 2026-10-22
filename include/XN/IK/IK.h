/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   IK.h
 *  模块:   ik（L8 机床运动学） / ik（正逆运动学与解选择）
 *  职责:   FK/IK 求解、奇异处理、多解选择与机床坐标变换
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **IK 是 ADR-5 的落点**：刀路里存的是刀尖位置 + 刀轴向量（工件系），
 *      关节角 A/B/C 是**在选定机床后**才解出来的。因此一条刀轨可以先算好、
 *      存档、再按不同机床分别出程序——这是复用工装、多机床生产的刚需。
 *
 *      **奇异不是异常，是需要建模的状态**。当刀轴与某旋转轴共线时，该旋转轴
 *      的角不唯一（可绕自身任意转），此时正确行为是**固定该轴取上一刀位的值**
 *      并保持连续，而不是报错。用错误码表达奇异会导致大量本可加工的刀位被
 *      拒——研究资料 §4.1 已指出 IK 解不唯一是常态而非例外。
 *
 *      **解选择策略是五轴平滑的关键**。同一个刀轴方向对应多个 (A,B,C) 组合，
 *      选哪个直接决定机床是否抖动。工业惯例是 **nearest-pose（就近连续）**：
 *      每次取距上一刀位最近的解。本引擎把它做成显式策略枚举而非硬编码，
 *      因为部分零件（如整体叶盘）需要"锁定 A 轴只摆 C 轴"的策略。
 *
 *      **奇异退化必须"退化到可用"而不是"退化到无穷"**：轴锁死时，若下游按
 *      正常插补算角速度会得到 0 或无穷。故本层在锁轴时返回
 *      `XnIkStatus.AXIS_LOCKED` 标记而非改变数值，上层据此在输出端用固定值。
 *
 *      **非有限浮点入参一律拒（D-94 结构体承载浮点审计，rev2 已兑现）**：
 *      `XnIkOpts` 的**全部浮点字段**——`tolDeg` 与 `work` 帧的**十二个**分量
 *      （`origin` / `z` / `x` / `y` 各三分量）——出现 NaN 或 ±Inf ⇒
 *      `XN_BAD_PARAM`；**失败路径不改写调用方出参**（实测哨兵 0x5A5A5A5A
 *      未被改写）；**合法入参逐位不变**（修复前后出参位模式逐字节相同）。
 *      **为什么**——`tolDeg` 是**校核容差**：`+Inf` 让"刀轴夹角 <= 容差"恒
 *      成立 ⇒ **FK 往返校核被架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀
 *      风险）；`NaN` 与任何值的比较恒为 false ⇒ 容差被**静默换成默认 0.01**
 *      ⇒ 调用方要求的容差根本没生效；`work` 帧的 NaN 让工件系被**静默丢弃**、
 *      改用机床默认系 ⇒ 刀位整体错位。**处置**——只报错、**绝不修正**
 *      （不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）；校验在**任何落笔之前**
 *      ⇒ 失败不改写出参。**判据只管非有限**：`tolDeg <= 0`（用默认 0.01）与
 *      `work` 全零（未给工件系）皆**合法** ⇒ 不得把 0 判成非法。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine
 *  导出:   XnIkStatus、XnIkSolveMode、XnIkResult、XnIk_Solve、XnIk_Forward
 *  不变量: 输出关节角数 == chain.nJoints；非 AXIS_LOCKED 时刀轴方向与目标
 *          的夹角 <= opts.tolDeg
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev4  **修正 rev3 引入的**行宽超限**（W155 实测暴露）：rev3 的一条
 *                    注释行长 **101 > 100**（注释区上限）⇒ 触发 `lint` 的 L003
 *                    ⇒ **本条只做排版重排**（拆成两行），**语义一字未改**
 *                    ——**纯注释，零 ABI 变化**。
 *                    ⚠️ **诚实登记**：该超限是**我**（负责人）引入的，且**我上一轮只在
 *                    隔离树跑了 `abi --check` 就当"门禁全绿"** ⇒ **漏跑了 `lint`**
 *                    ⇒ **被 W155 组员发现并归因到我** ⇒ ⇒ **教训：验收必须跑**全量**
 *                    门禁，**不能**用「跑了其中一项」代替「跑了门禁」。
 *      2026-10-21  rev3  负责人（D-184 ②）：**订正 `XnIkOpts.work` 的注释**——曾写
 *                    「工件坐标系（刀轨点所在系；**NULL** 用机床默认）」，**三处失准**：
 *                    ① 本字段是**结构体不是指针** ⇒ 「NULL」是**措辞错误**；真实的「未给」
 *                    判据是 **`work.z` 为零向量**（`LenSq(z) > 1e-12`）；
 *                    ② **未写「给出即整体取代」**——给出 `work.z` 非零时，本帧**整体取代**
 *                    机床工件系，且机床的 `wcs.shift[0..2]` **与** `wcs.rotary`（β）
 *                    **被清零**（不叠加）；
 *                    ③ **未写「该取代对调用方不可见」**——返回码 / 诊断 / 覆盖位**均无差异**
 *                    ⇒ 宿主无法自省「β 被丢弃」⇒ **已登记为缺口（D-184 ③）**；
 *                    并补「**门面路径永不触发**」（Post 门面恒清零 `work`）
 *                    ——**纯注释，零 ABI**
 *      2026-10-12  rev1  初版（阶段一：L8 运动学契约冻结）
 *      2026-10-20  rev2  D-94：补 `XnIkOpts` 的**非有限浮点入参**语义
 *                    （`tolDeg` + `work` 帧十二分量 ⇒ `XN_BAD_PARAM`；失败
 *                    不改写出参；`<= 0` 与全零仍是合法值）——**只补注释，
 *                    零 ABI 变化**（未动任何字段 / 类型 / 签名）。
 *============================================================================*/
#ifndef XN_IK_IK_H
#define XN_IK_IK_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"

#ifdef __cplusplus
extern "C" {
#endif

/// IK 求解结果分类 [STABLE]
typedef enum XnIkStatus {
    XN_IK_OK          = 0,  ///< 解出且未退化
    XN_IK_AXIS_LOCKED = 1,  ///< 奇异：该轴被锁死，角度由上游固定（不是失败）
    XN_IK_NO_SOLUTION = 2,  ///< 无解（该刀位不可达）
    XN_IK_OUT_LIMIT   = 3,  ///< 有解但超出行程限位
    XN_IK_SWAPPED     = 4   ///< 经头/台等效替换后的解（机床构型等价变换）
} XnIkStatus;

/// 多解选择策略 [STABLE]
typedef enum XnIkSolveMode {
    XN_IK_NEAREST = 0,  ///< 就近连续（工业默认；机床抖动最小）
    XN_IK_FIXED   = 1,  ///< 锁定 `opts.lockAxis` 指定的那根轴（如叶盘锁 A 只摆 C）
    XN_IK_MIN_TURN= 2,  ///< 总转角最小（跳加工/换面用）[EVOLVING]
    XN_IK_FIXED_AXIS= 3 ///< 指定轴固定，其余就近（需 opts.lockAxis 有效）[EVOLVING]
} XnIkSolveMode;

/// IK 选项（版本化）[EVOLVING]
typedef struct XnIkOpts {
    int32_t        structSize; ///< 必须为 `sizeof(XnIkOpts)`
    XnIkSolveMode  mode;       ///< 多解选择策略
    int32_t        lockAxis;   ///< **FIXED 与 FIXED_AXIS 两种模式**下要锁定的轴号（>=0）
                                ///< ⚠️ **链内关节号**（不是"第几根旋转轴"）——T-T 上二者差别很大。
                                ///< 2026-10-19 rev2：初版注释只对 FIXED_AXIS 有效，
                                ///< 导致 `XN_IK_FIXED` **无字段指定锁哪根轴**（形同不可用）。
                                ///< 现两种模式共用本字段。
    XnFrame        work;       ///< 工件坐标系（刀轨点所在系；**未给时用机床默认**）
                                ///< ⚠️ **D-184 ②**：本字段是**结构体不是指针** ⇒ 旧措辞「NULL 用机床
                                ///< 默认」是**措辞错误**；「**未给**」的真实判据是 **`work.z` 为零向量**
                                ///< （判据 `LenSq(z) > 1e-12`，见 `src/IK/Inverse.cpp` 的
                                ///< `EffectiveWcs`）。
                                ///< ⚠️ **给出即整体取代**：一旦 `work.z` 非零 ⇒ 本帧**整体取代**机床的
                                ///< 工件坐标系，且机床的 `wcs.shift[0..2]` **与** `wcs.rotary`
                                ///< **被清零**（**不叠加**）——语义是「调用方给的帧是**绝对**的，
                                ///< 不再叠加机床的 G54 偏置与装夹角 β」。
                                ///< ⚠️ **该取代对调用方不可见**：返回码、诊断、覆盖位**均无差异**
                                ///< ⇒ 宿主**无法自省**「β 被丢弃」⇒ **已登记为缺口（D-184 ③）**。
                                ///< ⚠️ **门面路径永不触发**：Post 门面恒把 `work` 清零
                                ///< （`src/Post/Emitter.cpp`）⇒ 该取代**只可能由宿主显式调用**。
    double         prev[6];    ///< 上一刀位的关节角（NEAREST 用；首刀位填 0）
    int32_t        nPrev;      ///< `prev` 有效长度（须 == chain.nJoints）
    double         tolDeg;     ///< 刀轴方向允许的角误差（度；<=0 用默认 0.01）
} XnIkOpts;

/// 单点 IK 结果 [STABLE]
typedef struct XnIkResult {
    int32_t structSize; ///< 必须为 `sizeof(XnIkResult)`
    XnIkStatus status;  ///< 求解分类
    double    joints[6];///< 关节角（平移 mm、旋转 度）
    int32_t   nJoints;  ///< 有效关节数（== 机床链关节数）
    double    axisErr;  ///< 实际刀轴与目标刀轴的夹角误差（度）
    /* ── rev2 追加（2026-10-13，负责人裁定 D-01）────────────────────────────
     * **只追加到末尾**，符合 17 篇 §2.4 的版本化结构体规则 2。
     * ABI 基线 0.1.0 **尚未发布**，此刻追加零成本。 */
    int32_t   lockedAxis;///< **锁死轴位掩码**：bit j = 链内关节 j 被锁死（0 = 无锁死）
                           ///< ⚠️ 多轴同时锁死时，单值 `XnIkStatus` 表达不了"该固定哪几根"；
                           ///< 本字段给出确切轴集，上游据此**沿用上一刀位**的这些轴值。
                           ///< 编号空间与 `XnIkOpts.lockAxis` 相同（链内关节号）。
    double    singDist;  ///< **奇异距离**（度）：`min_j acos(|dot(V, dir_j)|)`
                           ///< 0 = 恰在奇异；90° = 离奇异最远；无旋转关节时为 NaN 约定值。
                           ///< 用途：不仅"避奇"，还可**离奇优化**（主动把刀路推离奇异面）——
                           ///< 外部调研 arXiv:1910.04810 的结论。
} XnIkResult;

/**
 * @brief 逆运动学求解（刀尖 + 刀轴 → 关节角）。[STABLE]
 * @param[in]  mach 机床句柄。
 * @param[in]  tip  刀尖位置（工件坐标系，mm）。
 * @param[in]  axis 刀轴单位向量（工件坐标系）。
 * @param[in]  opts IK 选项（可空 ⇒ 取默认 NEAREST + 机床默认坐标系）。
 * @param[out] res  接收解（`res->structSize` 必须为 `sizeof(XnIkResult)`）。
 * @return XnStatus 成功返回 `XN_OK`（**含 AXIS_LOCKED**：奇异是可解的）。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_MACH_AXIS_LOCK 机床处于禁止运动的奇异构型（如双轴锁死）。
 * @retval XN_MACH_LIMIT    解超出全部行程（须由上层改策略，本层不裁剪）。
 *       ⚠️ **语义边界（0.3.0 A18 修订）**：本码在公共面上**同时覆盖「不可达」
 *       与「超限」**（见 `XN_MACH_LIMIT` 的定义处）⇒ **宿主侧分不开**这两种情形
 *       ⇒ **只可断言「返回码由失败转成功」，不可断言「原本几何不可达」**
 *       （A18 起，一批此前报本码的目标已变为可解；成因未定）。
 * @warning **不裁剪超限解**：把超限解裁剪到边界会让刀尖偏离目标位置，产生
 *          实际过切。正确处置是报错让上层改刀路——这也是 PowerMill/NX 的做法。
 * @note **非有限浮点入参一律拒**（D-94 结构体承载浮点审计）：`opts` 的
 *       **全部浮点字段**——`tolDeg` 与 `work` 帧的**十二个**分量
 *       （`origin` / `z` / `x` / `y` 各三分量）——出现 NaN 或 ±Inf ⇒
 *       `XN_BAD_PARAM`，且**失败路径不改写 `res`**。**为什么**——`tolDeg` 是
 *       **校核容差**：`+Inf` 让"刀轴夹角 <= 容差"恒成立 ⇒ **FK 往返校核被
 *       架空** ⇒ 未校核的解被写进刀路（过切 / 撞刀风险）；`NaN` 与任何值的
 *       比较恒为 false ⇒ 容差被**静默换成默认 0.01** ⇒ 调用方要求的容差根本
 *       没生效；`work` 帧的 NaN 让工件系被**静默丢弃**、改用机床默认系 ⇒
 *       刀位整体错位。**只报错、绝不修正**（不夹 0、不换缺省）。
 * @note **`<= 0` 仍是合法值**：`tolDeg <= 0` 表示"用默认 0.01"（头注），
 *       `work` 全零表示"未给工件系" ⇒ 二者**不**被非有限判据波及。
 */
XnStatus XnIk_Solve(XnHandle mach, const XnVec3* tip, const XnAxis* axis,
                    const XnIkOpts* opts, XnIkResult* res);

/**
 * @brief 正运动学求解（关节角 → 刀尖 + 刀轴）。[STABLE]
 * @param[in]  mach   机床句柄。
 * @param[in]  joints 关节角（长度须 == `chain.nJoints`）。
 * @param[in]  n      关节数。
 * @param[out] tip    接收刀尖位置（机床坐标系）。
 * @param[out] axis   接收刀轴单位向量（机床坐标系）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或关节数不匹配。
 * @note 与 IK 互为验证工具；后处理的仿真实例依赖它做"程序回放校验"。
 */
XnStatus XnIk_Forward(XnHandle mach, const double* joints, int32_t n,
                      XnVec3* tip, XnAxis* axis);

/**
 * @brief 批量求解整条刀路（就地回填 Move 的 A/B/C 与 jointValid）。[STABLE]
 * @param[in]  mach 机床句柄。
 * @param[in]  tp   刀路（**可写**；本函数就地修改 `joint*` 字段）。
 * @param[in]  opts IK 选项（可空）。
 * @param[out] nOk  接收求解成功（含 AXIS_LOCKED）的 Move 数（可空）。
 * @param[out] nBad 接收无解/超限的 Move 数（可空）。
 * @param[out] nLocked 接收**发生锁死**（AXIS_LOCKED）的 Move 数（可空）。
 *                      **rev2 追加（2026-10-13，负责人裁定 D-03）**。
 * @return XnStatus 成功返回 `XN_OK`；`nBad > 0` 时返回 `XN_MACH_LIMIT`
 *       （⚠️ 该码**同时覆盖「不可达」与「超限」** ⇒ 宿主侧**分不开** ⇒
 *       **只可断言「由失败转成功」**，**不可断言「原本几何不可达」**）。
 * @note **就地回填而非另出数组**（ADR-5）：角度与刀位一一对应，内嵌可避免
 *       两者失步。`jointValid = 0` 的 Move 表示该刀位未解出，下游必须回退到
 *       固定姿态而**不得**沿用上一组角度（那会造成跳变）。
 * @note **非有限浮点入参一律拒**（D-94）：`opts` 的 `tolDeg` 与 `work` 帧
 *       十二个分量出现 NaN / ±Inf ⇒ `XN_BAD_PARAM`，且**失败路径不改写
 *       `nOk` / `nBad` / `nLocked`**、**刀路不被就地回填**（任何 Move 的
 *       `jointValid` 仍为 0）——这一条尤其要紧：本入口是**就地回填**的，
 *       非有限容差若被放行，**未校核的解会被写进刀路**（过切 / 撞刀风险）。
 * @note **A/B/C 取"链中按物理串联序排列的旋转关节"**（≤3 个），**不是**
 *       `joints[3..5]`——后者在 T-T 上会把**平移的毫米值**写进 A/B/C。
 *       详见《09 篇》§10.1 的 2026-10-19 修正。
 * @note `nLocked` 为什么必须单独回报：后处理需要区分"**解出**"与"**锁定保持**"——
 *       前者角度是新解出的，后者是沿用上一刀位的值。两者在 NC 上的处理不同
 *       （后者不应产生新的定位指令）。
 */
XnStatus XnIk_SolvePath(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                        int32_t* nOk, int32_t* nBad, int32_t* nLocked);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IK_IK_H */