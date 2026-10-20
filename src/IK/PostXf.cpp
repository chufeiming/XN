/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   PostXf.cpp
 *  模块:   ik（L8 机床运动学） / ik（机床坐标变换与后处理映射）
 *  职责:   工件系到机床系的复合变换、换面/换装夹的工位变换、IK 解到 NC 的映射
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **刀轨存工件系，机床系由变换得出**（ADR-5）。换机床时只换 `partFrame`
 *      与运动链，刀轨本身不动——这是"一条刀轨多机复用"的技术前提。因此本层
 *      的职责不是"再算一遍坐标"，而是把**已解出的刀轨**与**选定的机床**之间
 *      的那层变换显式化：谁在哪个坐标系里、换面后往哪转、NC 该写什么。
 *
 *      **复合变换的次序不可交换**：`p_machine = T_part · T_wcs · p_work`。
 *      先 `T_wcs`（工件系内部：绕 z 转 `rotary`、平移 `shift`、按 `frame`
 *      定位），再 `T_part`（工件安装到机床）。次序写反会得到"位置对、方向
 *      错"或反之的结果——这类错误在五轴上表现为刀轴始终差一个固定角。
 *
 *      **换面/换装夹是多工位问题，不是多坐标系问题**：换面后**刀轨不变**，
 *      变的是"这个刀轨相对哪个工位"。故本层用工位（`XnIkStation`）承载
 *      每次装夹的工件系，换面即换工位。**换面处工件系的重定向在刀路 IR
 *      里不可见**——现有链接标记无法表达"此处工件系变了"，仿真与后处理会
 *      把坐标跳变当成连续运动，上机表现是工件突然转到另一个方位。
 *
 *      **变换算式只有一份**：`Inverse.cpp` 的层内内核 `ComposeXf` /
 *      `ApplyPoint` / `ApplyAxis` 作用在**公共头**的 `XnIkXf` 上，本文件
 *      的对外入口只是它们的薄封装——避免"两份变换各写一遍、迟早分叉"。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① `XnIkXf_Compose` 的头注释写"wcs 可空 ⇒ 取 `chain.wcs`"，但冻结的
 *         `XnKinChain` **没有 `wcs` 成员**（WCS 挂在 `XnMachine` 上）⇒ 空
 *         `wcs` 无源可取，本实现按 `XN_BAD_PARAM` 报出并登记。
 *      ② **等效替换（swapped）未实现**：`XN_IK_SWAPPED` 与
 *         `XnIkSolveDetail.swapRot` 因此恒未使用。《09 篇》§8.1 的三条判据
 *         里第 ③ 条（结构不干涉）须 L9 的碰撞检查确认，而 L8 没有该入口；
 *         《09 篇》§11.1 又把 swapped 降格为"同构构型之间的真实等效变换"。
 *         ⇒ 本层**不产出**无法背书的 SWAPPED 解（宁可少一条解，不产出
 *         坐标系跳变对调用方不可见的解）。`XnIkXf_SwappedWcs` 仍完整实现
 *         （它是"把已知的预旋转落到 WCS 上"的纯函数），供上游在拿到 L9
 *         结论后使用。
 *      ③ 逐刀位明细数组的长度**恒等于 Move 数**（含未解出的点），故调用方
 *         必须按 Move 数预分配；容量不足时本层返回 `XN_OVERFLOW` 并**写出
 *         需求数**（两段式失败契约）。
 *      ④ `XnIkXf_SelectStation` 的 `XnIkStation.structSize` 校核（**已兑现**，rev8）：
 *         W96 批登记的契约缺口——本入口当时**只校核空指针与序号越界**，而同族
 *         版本化入口（`XnIkXf_Compose` / `XnIkXf_SolveMove` / `XnIkXf_SolvePath`
 *         **均**校核版本头）⇒ 同族口径不一致。经负责人裁决（0.2.0 清单第 6 项，
 *         D-137 ③③）**统一到"校"** ⇒ 本入口**新增**校核 `list[seq].structSize`
 *         （**只校被访问的那一个**）⇒ 不符 ⇒ `XN_BAD_PARAM`（**不静默按旧布局
 *         解释**）。**行为变更**：不预置版本头的调用方会被拒。
 *
 *      **非有限浮点入参（D-88 / D-64 全树审计；rev2 已兑现）**：
 *      `XnIkXf_SwappedWcs` 的**全部浮点入参**——预旋转角 `rotaryDeg`、附加平移
 *      `shift` 的三分量、以及基准工件坐标系 `base` 的全部浮点字段（`rotary` /
 *      `shift[3]` / `frame` 的九个分量）——须有限；非有限 ⇒ `XN_BAD_PARAM`。
 *      **为什么**——该函数把预旋转**落到工件坐标系**上，其结果直接决定**后处理
 *      写 G54 时的轴向**；NaN 写进 G54 意味着程序里的工件坐标系与实际不符 ⇒
 *      "工件转了但程序没转"（该类错误极难排查）。而 NaN 与任何值的比较恒为
 *      false ⇒ 非有限值能**穿过**任何范围判据直入坐标变换 ⇒ 坐标跳变对调用方
 *      不可见。**实测**（W48 离屏探针，修复前）：`rotaryDeg = NaN` / `shift.x =
 *      NaN` ⇒ 返回 `XN_OK` 且 `out` 被写成 NaN。**处置**——只补校验、只报错，
 *      **绝不修正**（不夹 0、不换缺省：那属"自动修正"，`00 篇` §3.3 禁）；校验
 *      在**任何落笔之前** ⇒ **失败路径不改写调用方出参**（哨兵 0x5A5A5A5A 实测
 *      未被改写）；**合法入参逐位不变**（修复前后出参位模式相同）。
 *
 *      **非有限浮点入参（D-94 结构体承载浮点审计；rev3 已兑现）**：
 *      ① `XnIkXf` 的**全部浮点字段**——`part` 帧的**十二个**分量与 `wcs` 的
 *      **十六个**分量（`frame` 十二 + `shift[3]` + `rotary`）——须有限；非有限
 *      ⇒ `XN_BAD_PARAM`，**失败路径不改写调用方出参**（实测哨兵未被改写），
 *      **合法入参逐位不变**。**为什么**——本文件的出参是**机床系坐标与刀轴**，
 *      是后处理写 NC 的直接依据：`wcs.rotary = NaN` ⇒ 旋转矩阵整片变 NaN ⇒
 *      出参全 NaN 而返回值仍是 `XN_OK`（**坐标跳变对调用方不可见**）；
 *      `part.origin.x = +Inf` ⇒ `pMachine.x = +Inf` ⇒ NaN / Inf 直接进 NC 文本。
 *      ② `XnIkOpts` 的**全部浮点字段**（`tolDeg` + `work` 帧十二分量）须有限；
 *      理由见 `Inverse.cpp` 的 `OptsFinite`（容差被架空 ⇒ FK 往返校核失效）。
 *      ③ `XnIkXf_Compose`（**产出** `XnIkXf` 的入口）的入参浮点须有限：它**读取**
 *      `chain->partFrame`（十二分量）与 `wcs`（坐标系十二分量 + 偏置三项 +
 *      旋转角）⇒ 非有限 ⇒ `XN_BAD_PARAM`；`chain->toolFrame` **本入口不读**
 *      ⇒ **不拒**（对不读的字段做非有限校验属**过度校验**）。**为什么**——
 *      `ComposeXf` 把二者**整体拷贝**进出参 ⇒ 非有限值原样落到出参而返回值
 *      仍是 `XN_OK`（**实测**：修复前 `partFrame.origin.x = NaN` ⇒ `st = XN_OK`
 *      且 `out.part.origin.x` 的位型为 `0x7ff8000000000000`）。
 *      **处置**——只补校验、只报错，**绝不修正**（不夹 0、不换缺省）；校验在
 *      **任何落笔之前** ⇒ 失败不改写出参；**判据只管非有限**（`rotary = 0`、
 *      `shift = 0` 皆合法）。
 *      ④ `XnIkXf_SelectStation` **不读**任何浮点字段（只做空指针 / 序号越界 /
 *         **版本头**校核并回传 `&list[seq]` 的**借用视图**）⇒ 第三类浮点入参审计（结构体承载浮点）
 *         对本入口的处置是 **NA（不适用）**：按 D-94 口径「**不读 ⇒ 不判**」，
 *         对一个**不读**的字段做非有限校验属**过度校验**（把出参当入参去校验）。
 *         **实测**（W96 离屏探针）：`part.z` 的三个分量分别喂 NaN / ±Inf ⇒
 *         仍返回 `XN_OK`、仍回传**同一借用视图**、调用方数组**逐字节未被改写**
 *         ⇒ 佐证"确实不读"。**全树佐证**：`XnIkStation` 在 `src/` 里**只出现于**
 *         本入口 ⇒ 其浮点承载**无任何读取点**（与 W75 已登记的同族 10 条 NA 一致）。
 *         ⚠️ **换面/装夹变换的"消费点"已接通**（rev6，D-135）：新增
 *         `XnIkXf_ComposeStation`（**追加式**，零破坏）把**工位**自带的 `wcs`/
 *         `part` 落进复合变换 ⇒ `out->station = st->seq`、`out->part = st->part`、
 *         `out->wcs = st->wcs` ⇒ 宿主终于能**表达**换面安装位姿（此前全树无消费
 *         点 ⇒ 不可表达）。⇒ 本入口 `SelectStation` 仍是**只读不判**（它**不读**
 *         浮点）；**真读工位的消费点是 `ComposeStation`** ⇒ 它的浮点守卫在
 *         **那里**（非有限 ⇒ `XN_BAD_PARAM`，只报错不修正）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos、machine/machine、
 *           motion/toolpath、ik/ik、ik/inverse
 *  导出:   XnIkXf_Compose、XnIkXf_ComposeStation、XnIkXf_ApplyPoint、
 *          XnIkXf_ApplyAxis、XnIkXf_SwappedWcs、XnIkXf_SelectStation、
 *          XnIkXf_SolveMove、XnIkXf_SolvePath
 *           （`XnIkXf`、`XnIkStation`、`XnIkMoveSolve`、`XnIkPathReq` 为
 *             冻结头中的类型，实现在头里）
 *  不变量: 变换恒为**刚体变换**（旋转保长度、平移不改变方向）；`XnIkXf`
 *          的 `part` 取自 `chain.partFrame`（`Compose`）**或** `station.part`
 *          （`ComposeStation`，**站位优先**）；`XnIkMoveSolve.joints` 恒按
 *          物理串联序、长度 == 链内关节数；`XnIkMoveSolve.tip`/`axis` 恒在
 *          **机床系**；`XnIkMoveSolve.station` 恒为**逐刀位**工位号
 *          （`SolvePath` 批量回填；`SolveMove` 单点恒 -1）
 *  线程:   ctx-confined（只读机床句柄时可 thread-safe）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev9  W111 / D-149（0.2.0 清单第 8 项后半）：`XnIkXf_SolveMove`
 *                    **回填** `out->station = -1`——本入口**无刀路上下文**（只见
 *                    单个刀位）⇒ 工位归属**不适用**；**逐刀位**工位号由**批量**
 *                    入口 `XnIkXf_SolvePath` 按 `XN_LINK_STATION` 标记回填
 *                    （`src/IK/Inverse.cpp` 的 `SolvePathCore`）。**既有字段与
 *                    既有行为逐位不变**（仅新增一个出参字段的写值）。
 *      2026-10-20  rev8  W104（0.2.0 清单第 6 项 · **IK 侧**，负责人裁决）：
 *                    `XnIkXf_SelectStation` **新增**校核 `list[seq].structSize`
 *                    （**只校被访问的那一个**）⇒ 不符 ⇒ `XN_BAD_PARAM`
 *                    （**不静默按旧布局解释**）⇒ 与同族 `XnIkXf_Compose` /
 *                    `XnIkXf_SolveMove` / `XnIkXf_SolvePath` 口径**统一**（此前
 *                    **唯独本入口不校** ⇒ 同族口径不一致）。校核置于**任何落笔
 *                    之前** ⇒ 失败时 `*out` **逐字节未改写**（哨兵实测）；**合法
 *                    路径行为逐位不变**（仍回传 `&list[seq]` 的同一借用视图）；
 *                    **未被访问**的元素的版本头不符 ⇒ **不拒**（本入口不读它）。
 *                    **行为变更**（"不预置版本头"的既有调用方会被拒）⇒ 属 0.2.0
 *                    批次；**既有守卫的判据与错误码一字不动**（D-102 ①）；
 *                    **零布局变化**。
 *      2026-10-20  rev7  W103：第三类浮点入参审计（`XnMove` 承载的 16 键）**结论
 *                    登记**——`XnIkXf_SolveMove` 的 `mv->pt` 三分量与 `mv->axis`
 *                    三分量处置 = **PRE-EXISTING**：本入口**只**把这两个字段交给
 *                    `XnIk_SolveDetail`（`src/IK/Inverse.cpp:422` 行的
 *                    `XnIk_SolveDetail(mach, &mv->pt, &mv->axis, opts, &det)`），
 *                    而该被委派入口**既有**守卫 `xn_ik::Vec3Finite(*tip)` /
 *                    `Vec3Finite(*axis)`（同文件 2181 行）逐分量拒非有限 ⇒
 *                    `XN_BAD_PARAM`；本入口**原样透传**该状态码且在写 `*out` **之前**
 *                    返回 ⇒ 失败时出参**逐字节未改写**（哨兵实测）。**既有守卫的判据
 *                    与错误码一字不动**（D-102 ①）⇒ **行为零变更**（不重复加守卫：
 *                    冗余守卫只会把"机床句柄非法 + 非有限入参"的报错次序从
 *                    `XN_STALE_HANDLE` 改成 `XN_BAD_PARAM`，无收益）。
 *                    `mv` 的其余字段（关节角 `a`/`b`/`c`、`center`、`feed`、`rpm`、
 *                    `rpmMax`、`radius`）在本入口**零读点** ⇒ **NA**（D-94「不读 ⇒
 *                    不判」⇒ 不做过度校验、不误拒合法调用方；实测：喂 NaN 仍
 *                    `XN_OK` 且出参位模式不变）。
 *      2026-10-20  rev6  D-135（负责人）：**新增** `XnIkXf_ComposeStation`——
 *                    把**工位**自带的 `wcs`/`part` 落进复合变换，接通**换面/换装夹**
 *                    的安装位姿（此前站位浮点**全树无消费点** ⇒ 不可表达）：
 *                    `out->station = st->seq`、`out->part = st->part`、
 *                    `out->wcs = st->wcs`；非有限 ⇒ `XN_BAD_PARAM`（只报错不修正，
 *                    置于任何落笔之前 ⇒ 失败时出参逐字节未改写）；**追加式**，
 *                    零破坏、零布局变化；复合次序仍由既有 `ApplyPoint`/`ApplyAxis`
 *                    承担（**不重复实现**）。
 *      2026-10-20  rev5  W96：第三类浮点入参审计（结构体承载浮点）**结论登记**——
 *                    `XnIkXf_ApplyPoint` / `XnIkXf_ApplyAxis` 的 `part.z` 三分量
 *                    处置 = **PRE-EXISTING**（既有守卫 `sXfFinite` → `sFrameFinite`
 *                    覆盖 `part` 帧十二分量 ⇒ 非有限 ⇒ `XN_BAD_PARAM`，失败路径
 *                    不改写出参，哨兵逐字节未改写，**实测**）；`XnIkXf_SelectStation`
 *                    的 `XnIkStation.part.z` 三分量处置 = **NA**（本入口**不读**任何
 *                    浮点 ⇒ 按 D-94「不读 ⇒ 不判」不做跨域校验；实测：喂 NaN 仍返回
 *                    `XN_OK` 且回传同一借用视图、调用方数组逐字节未改写）。
 *                    **行为零变更**（本批未新增/未改动任何守卫的判据与错误码）；
 *                    另登记契约缺口 ④（`XnIkStation.structSize` 未校核）待裁。
 *      2026-10-20  rev4  W84：补 `XnIkXf_Compose` 的**入参浮点守卫**（D-94 第三类，
 *                    Machine 批：审计 `XnKinChain` / `XnWcs` 的浮点字段）——它**读取**
 *                    `chain->partFrame`（十二分量）与 `wcs`（十六分量）⇒ 非有限 ⇒
 *                    `XN_BAD_PARAM`，**失败路径不改写调用方出参**（哨兵逐字节未改写，
 *                    实测），**合法入参逐位不变**（修复前后出参位模式相同）；`chain->
 *                    toolFrame` **本入口不读** ⇒ **不拒**（不做过度校验）。
 *      2026-10-19  rev1  初版（L8 运动学实现组：坐标变换 / 工位 / 批量映射）
 *      2026-10-20  rev3  D-94：补 `XnIkXf`（`part` 十二 + `wcs` 十六分量）与
 *                    `XnIkOpts` 的浮点入参守卫（非有限 ⇒ `XN_BAD_PARAM`；失败
 *                    不改写出参；合法入参逐位不变）。既有 `XN_OVERFLOW` 守卫
 *                    的判据与错误码**不动**（只在其后新增非有限校验）。
 *      2026-10-20  rev2  D-88：等效替换落 WCS 拒非有限浮点入参
 *                    （`XN_BAD_PARAM`；失败不改写出参；合法入参逐位不变）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/PostXf.h"

#include <cmath>

namespace {

/// 向量三分量是否**全为有限值**（NaN / ±Inf ⇒ 否）。
/// @param v 待判向量。
/// @return 真 iff 三个分量均有限。
bool sVec3Finite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

/// 右手坐标系框架（`XnFrame`）的**全部浮点字段**是否有限。
/// @param f 待判框架。
/// @return 真 iff `origin` / `z` / `x` / `y` 的**十二个**分量均有限。
/// @note 刀轴向量 `z` 一并纳入：它既是**旋转轴**（`ApplyPoint` 以
///       `wcs.frame.z` 建旋转矩阵）又是"工件系是否给定"的判据
///       （`EffectiveWcs` 以 `LenSq(f.z) > kTiny` 判"未给"）⇒ 漏判它就是
///       漏判一条真实读点。
bool sFrameFinite(const XnFrame& f)
{
    return sVec3Finite(f.origin) && sVec3Finite(f.z) &&
           sVec3Finite(f.x) && sVec3Finite(f.y);
}

/// 工件坐标系（`XnWcs`）的**全部浮点字段**是否有限。
/// @param w 待判工件坐标系（基准坐标系）。
/// @return 真 iff `rotary`、`shift[3]`、`frame` 的九个分量均有限。
/// @note `frame` 的九个分量一并纳入：它们被**原样复制**进出参，而出参的后继
///       用途是**写 G54 轴向**（见文件头说明的 D-88 条）⇒ 非有限值会一路走到
///       NC 文本里。
bool sWcsFinite(const XnWcs& w)
{
    if (!std::isfinite(w.rotary)) {
        return false;
    }
    for (int32_t k = 0; k < 3; ++k) {
        if (!std::isfinite(w.shift[k])) {
            return false;
        }
    }
    return sFrameFinite(w.frame);
}

/// 复合变换（`XnIkXf`）的**全部浮点字段**是否有限。
/// @param xf 待判复合变换。
/// @return 真 iff `part`（十二分量）与 `wcs`（十六分量）均有限。
bool sXfFinite(const XnIkXf& xf)
{
    return sFrameFinite(xf.part) && sWcsFinite(xf.wcs);
}

}  // namespace

namespace xn_ik {

// ── 层内共享内核（定义在 `Inverse.cpp`）────────────────────────────────────
void ComposeXf(const XnKinChain& chain, const XnWcs& wcs, XnIkXf* out);  ///< 合成变换
void ApplyPoint(const XnIkXf& xf, const XnVec3& pWork, XnVec3* pMachine);  ///< 点变换
void ApplyAxis(const XnIkXf& xf, const XnAxis& aWork, XnAxis* aMachine);   ///< 方向变换
void FkChain(const XnKinChain& chain, const double* joints, XnVec3* tip, XnAxis* axis);
bool OptsFinite(const XnIkOpts* opts);   ///< `XnIkOpts` 的浮点字段是否全有限
XnStatus SolvePathCore(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                        XnIkMoveSolve* out, int32_t outCap, XnIkPathStat* stat);

}  // namespace xn_ik

// ── 合成"工件系 → 机床系"的复合变换 ────────────────────────────────────────
extern "C" XnStatus XnIkXf_Compose(const XnKinChain* chain, const XnWcs* wcs, XnIkXf* out)
{
    if (chain == nullptr || wcs == nullptr || out == nullptr) {
        return XN_BAD_PARAM;                            // 见文件头缺口 ①
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnIkXf))) {
        return XN_BAD_PARAM;
    }
    // **D-94：结构体入参的浮点字段须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    // **校验范围严格按本入口实际读取的字段划分**（⇒ 不误拒）：
    // ① `chain->partFrame`——`ComposeXf` 把它**整体拷贝**进 `out->part`（十二个
    //    分量）⇒ 非有限值原样落进出参，而出参是后处理写 NC 的直接依据；
    // ② `wcs`——`ComposeXf` 把它**整体拷贝**进 `out->wcs`（坐标系十二个分量 +
    //    偏置三项 + 旋转角）⇒ 同上；
    // ③ `chain->toolFrame`——**本入口不读**（`ComposeXf` 不碰它，`XnIkXf` 也
    //    没有该字段）⇒ **不拒**（对不读的字段做非有限校验属**过度校验**）。
    // **只报错、绝不修正**（不夹 0、不换缺省）；校验在**任何落笔之前** ⇒ 失败
    // 路径**不改写调用方出参**（哨兵逐字节未改写，实测）。
    if (!sFrameFinite(chain->partFrame) || !sWcsFinite(*wcs)) {
        return XN_BAD_PARAM;
    }
    xn_ik::ComposeXf(*chain, *wcs, out);
    return XN_OK;
}

// ── 按工位合成"工件系 → 机床系"的复合变换（换面 / 换装夹）────────────────────
//
// **D-135**：站位的浮点承载此前**全树无消费点**（`XnIkXf_SelectStation` 只校序号
// 与版本头并回传借用视图）⇒ 换面换装夹的**安装位姿不可表达**（宿主能自己把
// `&station.wcs` 传给 `Compose`，却**根本写不出** `station.part`）⇒ 本入口把
// 站位自带的坐标系与安装系落进复合变换 ⇒ **"换面即换工位"可执行**。
//
// **次序不可交换**（`PostXf.h` 与《09 篇》§1.1）：
//     p_machine = T_part · T_wcs · p_work
// 先 `T_wcs`（工件系内部），再 `T_part`（工件安装到机床）——算式由既有的
// `ApplyPoint` / `ApplyAxis` 承担，**本入口不重复实现**（无第二份实现 ⇒ 无失同步）。
//
// **"站位优先"**：本入口**不**收运动链 ⇒ 不存在"链级 `partFrame` 与站位 `part`
// 打架"的情形（换**机床**换**链**，换**面**换**工位**，两者是不同维度）。
extern "C" XnStatus XnIkXf_ComposeStation(const XnIkStation* st, XnIkXf* out)
{
    if (st == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (st->structSize != static_cast<int32_t>(sizeof(XnIkStation))) {
        // 版本化结构体：布局不符即拒（**不静默重解释**）。
        // 与同族 `XnIkXf_SelectStation` 的口径**现已统一**（rev8 / 0.2.0 清单
        // 第 6 项 · IK 侧）：两者**都**校 `structSize` ⇒ 同族口径一致。
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnIkXf))) {
        return XN_BAD_PARAM;
    }
    // **D-94：结构体入参的浮点字段须有限**——`st->part`（**十二个**分量）与
    // `st->wcs`（`frame` 十二 + `shift[3]` + `rotary`）都会被**原样落进出参** ⇒
    // 非有限值一旦落进出参，后处理写 NC 的依据就是 `NaN`/`Inf`（与 W75 同源危害）。
    // **只报错、绝不修正**（不夹 0、不换缺省）；校验在**任何落笔之前** ⇒ 失败时
    // `*out` **逐字节未改写**（哨兵实测）。
    if (!sFrameFinite(st->part) || !sWcsFinite(st->wcs)) {
        return XN_BAD_PARAM;
    }
    out->station = st->seq;               // 工位号（0 起；换面时递增）
    out->pad0 = 0;
    out->pad1 = 0;
    out->part = st->part;                 // 工位安装参考系（**站位优先**）
    out->wcs = st->wcs;                   // 工位工件坐标系（偏置 + 旋转）
    return XN_OK;
}

// ── 把工件系的点变换到机床系 ────────────────────────────────────────────────
extern "C" XnStatus XnIkXf_ApplyPoint(const XnIkXf* xf, const XnVec3* pWork,
                                      XnVec3* pMachine)
{
    if (xf == nullptr || pWork == nullptr || pMachine == nullptr) {
        return XN_BAD_PARAM;
    }
    // **D-94：复合变换的浮点入参须有限**（NaN / ±Inf ⇒ `XN_BAD_PARAM`）。
    //
    // **为什么**——本函数的出参是**机床系坐标**，是后处理写 NC 的直接依据：
    // `wcs.rotary = NaN` ⇒ `DegToRad(NaN)` ⇒ 旋转矩阵整片变 NaN ⇒
    // `pMachine` 全分量 NaN，而返回值仍是 `XN_OK`（**坐标跳变对调用方不可见**）；
    // `part.origin.x = +Inf` ⇒ `pMachine.x = +Inf` ⇒ NaN / Inf 直接进 NC 文本。
    // 非有限值与任何值的比较恒为 false ⇒ 它能**穿过**任何范围判据直入坐标
    // 变换（`00 篇` §3.3 的"缺陷静默传播"）。
    //
    // **只报错、绝不修正**（不夹 0、不换缺省）；校验在**任何落笔之前** ⇒
    // 失败路径**不改写调用方出参**（哨兵 0x5A5A5A5A 实测未被改写）；
    // 合法入参的返回值与出参**逐位不变**。
    if (!sXfFinite(*xf) || !sVec3Finite(*pWork)) {
        return XN_BAD_PARAM;
    }
    xn_ik::ApplyPoint(*xf, *pWork, pMachine);
    return XN_OK;
}

// ── 把工件系的方向（刀轴）变换到机床系 ──────────────────────────────────────
extern "C" XnStatus XnIkXf_ApplyAxis(const XnIkXf* xf, const XnAxis* aWork, XnAxis* aMachine)
{
    if (xf == nullptr || aWork == nullptr || aMachine == nullptr) {
        return XN_BAD_PARAM;
    }
    // **D-94：浮点入参须有限**（理由同 `XnIkXf_ApplyPoint`）：出参是**机床系
    // 刀轴**，非有限 ⇒ 归一化得 NaN ⇒ "此处无有效刀轴"的信息被 NaN 吞掉
    // （下游一切比较恒假 ⇒ 缺陷静默传播）。失败路径不改写调用方出参。
    if (!sXfFinite(*xf) || !sVec3Finite(*aWork)) {
        return XN_BAD_PARAM;
    }
    xn_ik::ApplyAxis(*xf, *aWork, aMachine);
    return XN_OK;
}

// ── 把等效替换（swapped）的预旋转角落到工件坐标系上 ────────────────────────
extern "C" XnStatus XnIkXf_SwappedWcs(const XnWcs* base, double rotaryDeg,
                                     const XnVec3* shift, XnWcs* out)
{
    if (base == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    // **D-88：全部浮点入参须有限**（NaN / ±Inf ⇒ 参数值非法 ⇒ `XN_BAD_PARAM`）。
    // 校验对象：预旋转角 `rotaryDeg`、附加平移 `shift`（可空 ⇒ 为空时不校验）、
    // 以及基准坐标系 `base` 的全部浮点字段。**为什么**——出参是**后处理写 G54
    // 的直接依据**（见文件头说明的 D-88 条）：NaN 写进去 ⇒ 程序里的工件坐标
    // 系与实际不符 ⇒ "工件转了但程序没转"，极难排查。
    // ① 放在**任何落笔之前**（下一行就是 `*out = *base;`）⇒ 失败路径**不改写
    //    调用方出参**（哨兵 0x5A5A5A5A 实测未被改写）。
    // ② **只报错、绝不修正**（不夹 0、不换缺省：`00 篇` §3.3 禁"自动修正"）。
    // ③ 合法入参的返回值与出参**逐位不变**（修复前后位模式相同）。
    if (!std::isfinite(rotaryDeg)) {
        return XN_BAD_PARAM;
    }
    if (shift != nullptr && !sVec3Finite(*shift)) {
        return XN_BAD_PARAM;
    }
    if (!sWcsFinite(*base)) {
        return XN_BAD_PARAM;
    }
    // ⚠️ 冻结头写"`out->structSize` 必须为 `sizeof(XnWcs)`"，但 `XnWcs`
    // **没有 `structSize` 字段**（它不是版本化结构体）⇒ 无版本头可校核，
    // 本实现直接写入（已登记为契约缺口 ④）。
    *out = *base;                                      // 位置不变：安装原点不动
    out->rotary = base->rotary + rotaryDeg;            // 方向随预旋转转
    if (shift != nullptr) {
        out->shift[0] = base->shift[0] + shift->x;
        out->shift[1] = base->shift[1] + shift->y;
        out->shift[2] = base->shift[2] + shift->z;
    }
    return XN_OK;
}

// ── 按序号取加工工位（换面 / 换装夹）───────────────────────────────────────
//
// **本入口不读任何浮点字段**：只校核空指针、序号越界与**被访问元素**的版本头，
// 然后回传 `&list[seq]` 的**借用视图**（不拷贝、不变换、不消费任何分量）⇒ 按 D-94
// 口径「**不读 ⇒ 不判**」**不做**非有限校验（对一个不读的字段做跨域校验属
// **过度校验**）。
//
// **实测**（W96 离屏探针）：`part.z` 的三个分量分别喂 NaN / ±Inf ⇒ 仍返回
// `XN_OK`、仍回传**同一借用视图**、调用方数组**逐字节未被改写** ⇒ 佐证"确实不读"。
//
// **版本头校核（0.2.0 清单第 6 项 · IK 侧 · W104）**：同族的 `XnIkXf_Compose` /
// `XnIkXf_SolveMove` / `XnIkXf_SolvePath` **都**校 `structSize`，唯独本入口此前
// **不校** ⇒ 同族口径不一致 ⇒ 统一到"**校**"：**不静默按旧布局解释**。
//
// **只校被访问的那一个**（`list[seq]`）：本入口**不读**其它元素 ⇒ 按 D-94 的
// `NA` 口径「**不读 ⇒ 不判**」**不扫全数组**（扫全数组属**过度校验** ⇒ 会误拒
// 合法调用方）。
//
// **置于任何落笔之前** ⇒ 失败时 `*out` **逐字节未改写**（哨兵实测）。
extern "C" XnStatus XnIkXf_SelectStation(const XnIkStation* list, int32_t n, int32_t seq,
                                        const XnIkStation** out)
{
    if (list == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (seq < 0 || seq >= n) {
        return XN_BAD_PARAM;                            // 序号越界
    }
    // 版本化结构体：布局不符即拒（**不静默重解释**）——与同族其它入口口径统一
    // （0.2.0 清单第 6 项 · IK 侧）。
    // ⚠️ **只校被访问的那一个**（`list[seq]`）：本入口不读其它元素 ⇒ 不扫全数组
    //     （扫全数组属**过度校验** ⇒ 会误拒合法调用方）。
    if (list[seq].structSize != static_cast<int32_t>(sizeof(XnIkStation))) {
        return XN_BAD_PARAM;                            // 版本头不符（不静默按旧布局解释）
    }
    *out = &list[seq];                                 // 借用视图（生命周期随 list）
    return XN_OK;
}

// ── 求解单个刀位并给出机床系结果 ────────────────────────────────────────────
extern "C" XnStatus XnIkXf_SolveMove(XnHandle mach, const XnMove* mv, const XnIkOpts* opts,
                                    XnIkMoveSolve* out)
{
    if (mv == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnIkMoveSolve))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    XnMachine machInfo;
    const XnStatus st = XnMachine_Ask(mach, &machInfo);
    if (st != XN_OK) {
        return st;
    }

    XnIkSolveDetail det;
    det.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    const XnStatus sst = XnIk_SolveDetail(mach, &mv->pt, &mv->axis, opts, &det);
    if (sst != XN_OK) {
        return sst;                                    // 失败路径不改写调用方出参
    }

    // 机床系刀尖与刀轴：由解出的关节角正解得到（含全部变换，无二义）
    XnVec3 tip;
    XnAxis axis;
    xn_ik::FkChain(machInfo.chain, det.joints, &tip, &axis);

    out->status = det.status;
    out->lockedMask = det.lockedMask;
    out->nJoints = det.nJoints;
    out->tip = tip;
    out->axis = axis;
    for (int32_t j = 0; j < 6; ++j) {
        out->joints[j] = det.joints[j];
    }
    /* **逐刀位工位号**（D-149 / W111）：本入口**无刀路上下文**（只见单个刀位，
       不知其前是否已有 `XN_LINK_STATION` 标记）⇒ 工位归属**不适用** ⇒ 恒 -1。
       逐刀位的工位号由**批量**入口 `XnIkXf_SolvePath` 回填（`SolvePathCore`）。 */
    out->station = -1;
    return XN_OK;
}

// ── 批量求解整条刀路：就地回填 A/B/C，并可选输出逐刀位明细 ─────────────────
extern "C" XnStatus XnIkXf_SolvePath(XnHandle mach, XnToolpath* tp, const XnIkOpts* opts,
                                     XnIkPathReq* req)
{
    if (tp == nullptr || req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnIkPathReq))) {
        return XN_BAD_PARAM;
    }
    if (opts != nullptr && opts->structSize != static_cast<int32_t>(sizeof(XnIkOpts))) {
        return XN_BAD_PARAM;
    }
    const int32_t nMoves = XnToolpath_Count(tp);
    if (req->out != nullptr && req->cap < nMoves) {
        req->nOut = nMoves;                             // 两段式失败契约：写出需求数
        return XN_OVERFLOW;
    }

    // **D-94 / D-88：浮点入参须有限**（理由见 `Inverse.cpp` 的 `OptsFinite`）。
    // 校验在 `SolvePathCore` **之前** ⇒ 批量解算**不就地回填**任何 Move
    // （刀路不被改写），且**失败路径不改写调用方出参**（`req->nOut` 保持
    // 调用方原值）。**次序**：在 `XN_OVERFLOW`（容量不足，既有守卫）之后 ——
    // 容量是调用方**可自行纠正**的量，先报它更贴近两段式失败契约。
    if (!xn_ik::OptsFinite(opts)) {
        return XN_BAD_PARAM;
    }

    XnIkPathStat local;
    local.structSize = static_cast<int32_t>(sizeof(XnIkPathStat));
    XnIkPathStat* stat = (req->stat != nullptr) ? req->stat : &local;
    if (req->stat != nullptr && stat->structSize != static_cast<int32_t>(sizeof(XnIkPathStat))) {
        return XN_BAD_PARAM;
    }

    const XnStatus st = xn_ik::SolvePathCore(mach, tp, opts, req->out, req->cap, stat);
    // **只在解算真的产出结果时照写** `req->nOut`：`XN_MACH_LIMIT`（有坏刀位）
    // 时明细**已写出** ⇒ 照写；其余失败（`XN_BAD_PARAM` / `XN_STALE_HANDLE` /
    // `XN_MACH_TOPO_BAD`）**未写出任何明细** ⇒ **不改写调用方出参**
    // （此前失败路径也会写 `nOut` ⇒ 报"写了 N 条"而实际一条没写）。
    if (st == XN_OK || st == XN_MACH_LIMIT) {
        if (req->out != nullptr) {
            req->nOut = (req->cap < nMoves) ? req->cap : nMoves;
        } else {
            req->nOut = 0;                             // 只要统计，不取逐点明细
        }
    }
    return st;
}
