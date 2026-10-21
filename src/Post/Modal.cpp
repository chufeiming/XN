/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Modal.cpp
 *  模块:   post（L10 后处理） / modal（模态压缩与块合并）
 *  职责:   模态状态的表达、模态压缩的语义等价判定与强制全量输出边界
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层只做判定，不做改写**（`Modal.h`）：模态状态的**表示**与**判据**在本层，
 *      状态的**迁移**归状态机（`Emitter.cpp`）⇒ 本文件是**纯函数**的集合：给定
 *      "状态快照 + 事件描述"，回答"哪些字必须输出、这一块是否落在强制全量边界上"。
 *
 *      **判据是"值不同才输出"，不是"值相同就省略"**（`Modal.h` 的 @note）：后者在
 *      状态机与控制器实际状态不一致时会静默丢字。故本层的输入是**状态机自己的
 *      状态**，而状态机是唯一被允许推进状态的地方（`Emitter.cpp` 的 `AdvanceMove`）。
 *
 *      **强制全量输出边界是保守策略，宁可多几行**（11 篇 §5）：子程序入口/出口、
 *      换刀点、回参考点与程序结束、圆弧前后、循环前后——这些位置"外部可能改写
 *      状态"，落在其上的块一律全量输出；边界名一律用**动作**命名而非命令字面量
 *      （命令字是方言表的事，方言无关层不认它）。
 *
 *      **不自动修正运动**（20 篇 §4.3）：块合并与圆弧拟合都是"改写程序"的变换，
 *      但它们**只在调用方显式开启、且结果落在声明容差内**时才允许发生；超出容差
 *      一律**拒绝**（报错），绝不"尽力而为地拟合"。圆弧拟合**默认关闭**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **"运动模态未设"在初态里不可表达**：`XnMoveKind` 无"未设"成员，而
 *         `Modal.h` 要求初态"什么都没假定"。本层取枚举零值（`XN_MOVE_RAPID`）。
 *         **安全性不依赖该取值**：状态机把**首个运动块恒为全量输出**（`Emitter.cpp`
 *         的 `firstMotion`）⇒ 不会漏写运动字。登记待裁（建议 `XnModalState.motion`
 *         增"未设"位或 `XnMoveKind` 增哨兵）。
 *      ② **`XnModal_Decide` 无 `XnModalOpts` 入参**：其 @note 规定"压缩未启用 ⇒
 *         full = 1"，而本函数**无从得知**压缩是否启用。**rev3 已由族内入口兑现**
 *         （D-62）：判定层新增**族内**入口 `xn_modal_decide_with_opts`（不进公共头、
 *         不进 ABI），以 `enableCompress` 为**权威开关**读它；冻结头的
 *         `XnModal_Decide` 签名**不动**（追加公共入口被 D-62 明令禁止）。登记待裁
 *         （公共头解冻后把族内入口并入公共 API）。
 *      ③ **块合并的"三点共线"缺一段起点**：合同要求三点点列 (P0, a.pt, b.pt)
 *         共线，其中 P0 是 a 段的**起点**。而 IR 的 `XnMove` **只带终点**、不带走
 *         前一点 ⇒ P0 在冻结签名内**不可得** ⇒ 共线**不可证明**。按"证明不了就
 *         不合并"：把两段**非共线**的直线并成一条，会让程序沿直线直达 b 的终点，
 *         **程序与刀路不一致**（过切/漏切）——这正是 20 篇 §4.3 禁止的自动修正
 *         ⇒ 本层**拒绝合并**（`joinable = 0`），并把最小修法登记在下方"待裁"。**注**
 *         ：所需证据在状态机里是有的（合并块的首组坐标即段起点），缺的只是**签名**
 *         ——故这是一处**签名缺口**，不是数据缺口。
 *      ④ **圆弧旋向不在模态态内**：`XnModalState` 无旋向位，而同平面内 G02↔G03
 *         的切换**不是模态变化**。故圆弧块**恒显式写旋向**（保守多写，不是自动
 *         修正）——由状态机保证（`Emitter.cpp` 缺口 ①），本层不参与。
 *      ⑤ **"压缩未启用"不是本层可判的量**（同缺口 ②）：故 `XnModal_DefaultOpts`
 *         的 `enableCompress = 1` 只是**缺省建议**，真实开关由门面选项给出。
 *      ⑥ **"填默认值 / 初始化"类入口不校验入参 `structSize`**（**裁决**）：冻结头
 *         的 `@retval` 对 `XnModal_DefaultOpts` / `XnModal_InitState` 只列了"空
 *         指针"一种失败，而 `@param` 的"`structSize` 须为 `sizeof(...)`"是**调用
 *         方的前置约定**。本层据此**写入**正确的 `structSize`（出参自描述），**不**
 *         因入参不匹配而失败。**实测依据**：状态机在 `XnEmitter_Begin` 里对**零
 *         初始化**的状态成员调用 `XnModal_InitState`（未预置 `structSize`），若
 *         本层严格校验入参，整个 L10 层在运行期一律返回 `XN_BAD_PARAM`（已实测
 *         复现）。登记待裁（可改由状态机预置 `structSize` 后，本层恢复严格校验）。
 *         注：`XnModal_Decide` 的 @retval **明列**了"`structSize` 不符"⇒ 该入口
 *         **仍严格校验**（且本层已保证初态的 `structSize` 正确）。
 *      ⑦ **共线容差 `joinTolMm` 的真实落点（rev2）**：合同第 ④ 条的"三点共线"
 *         判据在**冻结签名内不可证明**（缺"段起点"，见缺口 ③）⇒ 合并一律拒绝。
 *         但**容差本身是实打实的判据**，本层用它做**退化段拒绝**：两块的终点
 *         重合（距离 <= 容差）时合并不产生任何几何变化，却会在一行里写出**重复
 *         的同一组坐标**（X/Y/Z 各两遍）——那是控制器侧的畸形行 ⇒ 显式判不可
 *         合并。**残余缺口（待裁）**：容差的**主用途**（共线偏差）仍需段起点，
 *         最小修法见缺口 ③。
 *      ⑧ **拟合结果的"整圆 / 张角"自洽性（rev2）**：`XnArcFit` 的 `arcFull` 与
 *         `sweepDeg` 原先只写不读 ⇒ 拟合器可以交出**自相矛盾**的结果（自称整圆
 *         却只扫了 90°，或张角超过一整圈）而无人拦。本层据此加**自洽性判定**：
 *         ① 张角非有限或超过一整圈 ⇒ 拒绝；② 自称整圆（`arcFull != 0`）时张角
 *         必须是整圈（|sweepDeg| = 360°，在张角容差内）⇒ 否则拒绝。**理由**：
 *         容差判定管的是"近似得多好"，自洽性判定管的是"**结果是不是真的那个
 *         结果**"——自相矛盾的结果不是"近似可接受"，而是**错的**（20 篇 §4.3：
 *         不接受即拒绝，绝不"尽量接近"）。
 *      ⑨ **三个"写而不读"字段的诊断（rev2 登记；rev3 兑现前两条）**：
 *         ① `XnModalOpts.enableCompress`——原与 `XnEmitterOpts.modal` 双写而判定走
 *            别的路径 ⇒ 字段死。**rev3 已兑现（D-62）**：判定层以它为**权威开关**
 *            读它（族内入口，见缺口 ②）⇒ 公共头零改动、行为逐位不变。
 *         ② `XnModalState.subDepth`——原恒为初值 0。**rev3 已兑现（D-62）**：状态机
 *            （`Emitter.cpp`）维护深度（进入 +1 / 退出 −1）并按深度**隔离模态组
 *            栈**（子程序内的模态态不泄漏到主程序，反之亦然）；本层不参与该判定
 *            （深度不是判据，是**状态**）。
 *         ③ `XnModalEvent.arcFull`——**判定层冗余**：圆弧事件恒命中
 *            `XN_MODAL_FULL_ARC_PRE|ARC_POST` ⇒ 圆弧块恒为全量输出，"整圆与否"
 *            不改变判定结果。其真实作用在**写出层**（整圆不可表达时报
 *            `XN_POST_UNREPRESENTABLE`）——见 `Emitter.cpp`。**待裁**：或从
 *            `XnModalEvent` 删除该字段，或让判定层用它区分两类强制边界。
 *      ⑩ **非有限浮点入参一律报 `XN_BAD_PARAM`（rev3/rev4，D-64）**：拟合半径、弦高
 *         偏差、张角误差与两个拟合容差任一为 NaN / Inf ⇒ 报 `XN_BAD_PARAM`（**只补
 *         校验、只报错**，不修正、不改写出参）——**现象 / 依据 / 处置 / 待裁详见函数
 *         内注释**（含实测证据：`maxDevMm = NaN` ⇒ 原判"可接受"、`fitTolMm = +Inf`
 *         ⇒ 容差判据被架空）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、math/pos、motion/toolpath、post/post、post/modal
 *  导出:   XnModal_DefaultOpts、XnModal_InitState、XnModal_FullBoundary、
 *          XnModal_Decide、XnModal_Join、XnModal_FitArcCheck；另含族内跨 TU 入口
 *          `xn_modal_decide_with_opts`（不进公共头、不属 ABI）
 *  不变量: 判定为"可省"的模态字，其当前值必与状态机持有的值**逐位相同**；落在
 *          `XnModalFull` 任一边界上的块**必为全量输出**；压缩关闭时判定结果与全量
 *          输出**逐块等价**；拟合半径/偏差/张角误差/两拟合容差任一非有限 ⇒ 必报
 *          `XN_BAD_PARAM` 且不改写出参
 *  线程:   ctx-confined（判据为纯函数；状态由状态机独占）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev3  **W198：清掉 `XnModalEvent` / `XnModalState` / `XnMove`
 *                    的**残余读点**（D-109 ③）**——三者都是**宿主直接给的公共结构体**
 *                    （`XnModal_Decide(st, mev, …)` / `XnModal_Join(opts, a, b, …)`）
 *                    ⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB**。处置：① 内部
 *                    `MotionModeOf` 的形参由**按值**改 **const 引用**、体内改
 *                    **按位取值**（D-118 ① 的既定修法），且**返回 `int32_t` 而非
 *                    枚举对象** ⇒ 越界的 `cur` **不会**经返回值传播成"越界的枚举
 *                    对象"；② `st->motion` / `mev->plane` / `mev->comp` / `st->plane`
 *                    / `st->comp` 的比较一律**按位取值**；③ `a->kind` / `b->kind`
 *                    / `a->comp` / `b->comp`（`XnModal_Join` 的 `XnMove*` **不经**
 *                    IR 写入门 ⇒ **无值域收口**）一律**按位取值**；④ 事件种类的
 *                    边界掩码改走**内部** `sFullBoundaryRaw`（**按整数值**）⇒
 *                    **绕开**公共 `XnModal_FullBoundary` 的**按值**枚举形参
 *                    （D-118 ④：调用点的 lvalue-to-rvalue 转换消不掉）⇒ 公共函数
 *                    改为转调同一份 `switch`（**对外行为逐位不变**）。**判据与错误码
 *                    一字未动**（D-102 ①）。**零 ABI**：公共头**一字未动**。
 *      2026-10-20  rev1  初版（W26：模态判据 + 强制全量边界 + 块合并 + 圆弧拟合容差）
 *      2026-10-20  rev2  **接通两个"写而不读"的字段**（D-50 派工）：`joinTolMm`
 *                      真实参与块合并判定（退化段拒绝）；`XnArcFit` 的 `arcFull` /
 *                      `sweepDeg` 真实参与拟合可接受性判定（整圆/张角自洽性）；另
 *                      登记三个本层**无权**接通的字段的根因与最小修法。
 *      2026-10-20  rev3  **`enableCompress` 兑现 + NaN 半径校验**（D-62 / D-64）：
 *                      判定层新增**族内**入口 `xn_modal_decide_with_opts`，以
 *                      `enableCompress` 为**权威开关**读它（公共头零改动、行为逐位
 *                      不变）；`XnModal_FitArcCheck` 的 NaN / Inf 半径改报
 *                      `XN_BAD_PARAM`（只补校验、不修正、不写出参）。
 *      2026-10-20  rev4  **D-64 全树浮点入参审计的同族补齐**：`XnModal_FitArcCheck`
 *                      的 `maxDevMm`/`sweepErrDeg`/`fitTolMm`/`fitTolDeg` 非有限 ⇒
 *                      `XN_BAD_PARAM`（`sweepDeg` 口径待裁，见说明段缺口 ⑩）。
 *      2026-10-20  rev5  **W88：D-94 第三类浮点入参审计（Post 批）**：
 *                      ① `XnModal_Decide` 增四个浮点字段（`st->feed`/`st->rpm`/
 *                         `mev->feed`/`mev->rpm`）的逐字段 `isfinite` 守卫 ⇒ 非有限
 *                         ⇒ `XN_BAD_PARAM`（**置于任何落笔之前** ⇒ `*dec` 逐字节
 *                         未改写）；**要害**：NaN 让"值不同才输出"判据恒真化，而
 *                         写出层以 `feed > 0.0` 决定是否写 F 字 ⇒ **NaN > 0.0 为
 *                         false** ⇒ **F 字被静默省略** ⇒ 程序该块没有进给 ⇒ 过切。
 *                      ② `XnModal_Join` 增 `opts->joinTolMm` 的 `isfinite` 守卫 ⇒
 *                         非有限 ⇒ `XN_BAD_PARAM`（置于 `*joinable = 0;` **之前**
 *                         ⇒ 出参哨兵未改写）；**要害**：NaN 被缺省口径
 *                         `joinTolMm > 0.0` **静默换成 1e-6 mm**（自动修正）。
 *                         ③ **`<= 0` 是合法值**（用缺省）⇒ 两个守卫**只判非有限**。
 *                         既有守卫（`structSize` / 空指针 / `radius` 的 NaN 判定 /
 *                         `maxDevMm` 与两个容差的非有限判定 / `sweepDeg` 的非有限
 *                         判定）**判据与错误码一律不动**（D-102 ①）。
 *      2026-10-20  rev6  **W95：D-94 第三类浮点入参审计（Post 批，35 键逐条核完）**
 *                      ——族内入口 `xn_modal_decide_with_opts` 补**同判据、同错误码**
 *                      的浮点守卫（`XN_BAD_PARAM`，D-102 ①：既有判据与错误码原样保留）：
 *                      ① **压缩关闭的早退支路原先根本不进 `XnModal_Decide`** ⇒ 那条
 *                         支路**从不校验** `st->feed`/`st->rpm`/`mev->feed`/`mev->rpm`
 *                         ⇒ 非有限进给一路流到写出层（`Emitter.cpp` 以 `mv->feed > 0.0`
 *                         决定是否写 F 字，而 **NaN > 0.0 为 false** ⇒ **F 字被静默
 *                         省略**）⇒ 产出**没有进给字**的运动块 ⇒ 机床沿用上一块的进给
 *                         ⇒ **程序与刀路不一致 ⇒ 过切**（W95 实测：`modal = 0` + NaN
 *                         进给 ⇒ 发射器返回 `XN_OK` 且产出 **7 个无 F 字**的 G01 块）。
 *                      ② 守卫**置于 `memset(dec, …)` 之前** ⇒ 失败路径**不改写**调用方
 *                         出参（铁律 1；原先 `memset` 先落笔、再由被委派的
 *                         `XnModal_Decide` 拒绝 ⇒ 出参已被改写）。
 *                      ③ `<= 0` 仍是**合法值**（0 = "不假定任何进给/转速"）⇒ 守卫
 *                         **只判非有限**；合法值路径**逐位不变**。
 *                      ④ **NA 处置（本批逐条实测）**：`XnModal_FitArcCheck` 不读
 *                         `opts->joinTolMm` 与 `fit->center`；`XnModal_Join` 不读
 *                         `opts->fitTolMm`/`fitTolDeg` ⇒ 这些字段**非有限也不拒**
 *                         （对不读的字段做非有限校验属**过度校验** ⇒ 会误拒合法调用方）。
 *      2026-10-20  rev7  **W103：D-94 第三类浮点入参审计（Move 键 16 条）**——
 *                      `XnModal_Join` 增**新增覆盖**的浮点守卫：`a` / `b` 的 `pt` 三分量
 *                      与 `feed` 任一非有限 ⇒ `XN_BAD_PARAM`（既有守卫 `joinTolMm` 的
 *                      判据与错误码**一字不动**，D-102 ①），**置于 `*joinable = 0;`
 *                      之前** ⇒ 失败时出参哨兵**逐字节未改写**。
 *                      **为什么必须判（本入口真的读它们）**：① `a->feed != b->feed`
 *                      （"两块进给相同"判据）；② `b->pt - a->pt` 的三分量（段长判据）。
 *                      **要害**：**NaN 与任何值的比较恒为 false** ⇒ 非有限值让这两条
 *                      判据**静默失效** ⇒ 判据被架空而调用方**收不到任何告警**
 *                      （改前：非有限 `pt` ⇒ `segLen` 为 NaN ⇒ `!(segLen > tolMm)` 恒真
 *                      ⇒ 静默判"不可合并"；非有限 `feed` ⇒ 静默判"进给不同"）。当前
 *                      实现因"共线判据不可证明"（缺口 ③）而**恒判不可合并**，故今日的
 *                      后果是**保守侧**（不合并 = 不改几何）；但那是**实现的偶然**，不是
 *                      **判据的自证**——一旦缺口 ③ 按最小修法补上"段起点"，同样的 NaN
 *                      就会直接流进共线判据 ⇒ 必须**在边界拒**，不能靠下游兜。
 *                      **NA 处置（不读 ⇒ 不判）**：`a` / `b` 的 `a`/`b`/`c` 关节角、
 *                      `axis`、`center`、`radius`、`rpm`、`rpmMax` 在本入口**零读点**
 *                      ⇒ 非有限**不拒**（过度校验会误拒合法调用方）。
 *                      **契约缺口（登记待裁）**：公共头 `include/XN/Post/Modal.h` 的
 *                      `XnModal_Join` @retval **未列**本条非有限拒绝（只列了
 *                      `opts->joinTolMm`）⇒ 头已冻结、不改，交负责人并入 0.2.0。
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Post/Modal.h"

#include <math.h>
#include <string.h>

/// 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）——
///
/// **前置声明**（定义见本文件下方 `sEnumRaw`）：`MotionModeOf` 在其定义之前就要用
/// ⇒ 先声明。**放在文件作用域**（与下方**定义**同域 ⇒ 不是另一个重载；
/// 与 `src/Post/NcWriter.cpp:169` 的**同款**做法）。
template <typename E>
int32_t sEnumRaw(const E& e);

namespace {

// ── 缺省容差（选项给 0 或负值时取用）──────────────────────────────────────
constexpr double kDefaultJoinTolMm = 1e-6;   ///< 块合并共线容差缺省（mm）
constexpr double kDefaultFitTolMm  = 1e-3;   ///< 圆弧拟合弦高容差缺省（mm）
constexpr double kDefaultFitTolDeg = 0.01;   ///< 圆弧拟合张角容差缺省（度）

/// 取某类 Move 对应的**运动模态**。
/// @param kind Move 类型（**按位取值**判 ⇒ 对越界值安全）。
/// @param cur  当前运动模态（**按位取值**；供"该 Move 不改变运动模态"的种类沿用）。
/// @return 运动模态的**整数值**（`XN_MOVE_RAPID` / `XN_MOVE_FEED` / `XN_MOVE_ARC`）。
///
/// @note **枚举读取口径（D-109 ③）**：形参取 **const 引用** ⇒ 调用点**不触发**
///       lvalue-to-rvalue 转换；体内**按位取值**。**返回 `int32_t` 而非枚举对象**
///       ⇒ 越界的 `cur` **不会**经返回值传播成"越界的枚举对象"（C++：把值域外的
///       值装进枚举对象本身即 UB）。合法值上返回值**逐位等价** ⇒ 零行为变化。
int32_t MotionModeOf(const XnMoveKind& kind, const XnMoveKind& cur) {
    const int32_t curRaw = sEnumRaw(cur);            // **按位取值**（不读枚举值）
    switch (sEnumRaw(kind)) {                       // **按位取值**（不读枚举值）
        case XN_MOVE_RAPID:     return XN_MOVE_RAPID;
        case XN_MOVE_FEED:      return XN_MOVE_FEED;
        case XN_MOVE_ARC:       return XN_MOVE_ARC;
        case XN_MOVE_HELIX:     return XN_MOVE_ARC;
        case XN_MOVE_TROCHOID:  return XN_MOVE_FEED;
        case XN_MOVE_LEAD_IN:   return XN_MOVE_FEED;
        case XN_MOVE_LEAD_OUT:  return XN_MOVE_FEED;
        case XN_MOVE_DRILL:     return XN_MOVE_FEED;
        case XN_MOVE_DWELL:     return curRaw;   ///< 停留：无运动，模态不变
        case XN_MOVE_ARC_MORPH: return curRaw;   ///< 刀轴渐变：只动刀轴，模态不变
    }
    return curRaw;
}

/// 取边界位掩码对应的判定理由。
/// @param mask 边界位掩码（`XnModalFull` 的按位或；0 = 无边界）。
/// @return 判定理由。
XnModalReason ReasonOfMask(uint32_t mask) {
    if (((mask & XN_MODAL_FULL_SUB_ENTER) != 0u) ||
        ((mask & XN_MODAL_FULL_SUB_EXIT) != 0u)) {
        return XN_MODAL_REASON_SUBPROGRAM;
    }
    if ((mask & XN_MODAL_FULL_TOOL_CHG) != 0u) {
        return XN_MODAL_REASON_TOOLCHANGE;
    }
    if (((mask & XN_MODAL_FULL_REF_POINT) != 0u) ||
        ((mask & XN_MODAL_FULL_PROG_STOP) != 0u)) {
        return XN_MODAL_REASON_RESET;
    }
    if (((mask & XN_MODAL_FULL_ARC_PRE) != 0u) ||
        ((mask & XN_MODAL_FULL_ARC_POST) != 0u)) {
        return XN_MODAL_REASON_ARC;
    }
    if (((mask & XN_MODAL_FULL_CYCLE_PRE) != 0u) ||
        ((mask & XN_MODAL_FULL_CYCLE_POST) != 0u)) {
        return XN_MODAL_REASON_CYCLE;
    }
    if (mask != 0u) {
        return XN_MODAL_REASON_BOUNDARY;
    }
    return XN_MODAL_REASON_OK;
}

} // namespace

extern "C" XnStatus XnModal_DefaultOpts(XnModalOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnModalOpts));
    opts->enableCompress = 1;    // 模态压缩缺省开启
    opts->enableBlockJoin = 0;   // 块合并缺省关闭（改变可读性，收益小）
    opts->enableArcFit = 0;      // 圆弧拟合缺省关闭（改的是几何）
    opts->reserved0 = 0;
    opts->reserved1 = 0;
    opts->joinTolMm = 0.0;       // 0 = 用缺省 1e-6
    opts->fitTolMm = 0.0;        // 0 = 用缺省 1e-3
    opts->fitTolDeg = 0.0;       // 0 = 用缺省 0.01
    return XN_OK;
}

extern "C" XnStatus XnModal_InitState(XnModalState* st) {
    if (st == nullptr) {
        return XN_BAD_PARAM;
    }
    st->structSize = static_cast<int32_t>(sizeof(XnModalState));
    st->plane = XN_ARC_NONE;     // 平面未选
    st->motion = XN_MOVE_RAPID;  // 运动模态"未设"不可表达（缺口 ①）
    st->comp = XN_COMP_OFF;      // 补偿关闭
    st->tool = 0;                // 未装刀
    st->subDepth = 0;            // 主程序层
    st->inCycle = 0;             // 不在固定循环的模态体系内
    st->feed = 0.0;              // 无进给值（不假定）
    st->rpm = 0.0;               // 无转速值（不假定）
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

/// 内部：按**整数值**算全量边界掩码（值域外的值 ⇒ 掩码 0）。
///
/// @param evRaw 事件种类的**整数值**（**按位取值**得来）
/// @return 边界掩码（`XN_MODAL_FULL_*` 的按位或）
///
/// @note **为什么要有这个内部入口（D-109 ③）**：`XnModal_FullBoundary` 的形参
///       `ev` 是**按值**枚举 ⇒ 公共头不能改（D-118 ④：改 `const E&` 属**破坏性**
///       ⇒ 归下一版本）⇒ **调用点**的 lvalue-to-rvalue 转换消不掉。
///       但**引擎内部**的调用点（`XnModal_Decide` 读宿主给的 `mev->event`）可以
///       绕开该公共入口 ⇒ 直接调本内部函数 ⇒ **不再有枚举对象的读**。
///       **对外行为逐位不变**：公共 `XnModal_FullBoundary` 改为转调本函数，
///       **同一个 `switch`、同一组 case、同一返回值**。
uint32_t sFullBoundaryRaw(int32_t evRaw) {
    uint32_t m = 0;
    switch (evRaw) {
        case XN_EV_PROGRAM_BEGIN:
            m = static_cast<uint32_t>(XN_MODAL_FULL_PROG_BEGIN);
            break;
        case XN_EV_PROGRAM_END:
            m = static_cast<uint32_t>(XN_MODAL_FULL_PROG_END) |
                static_cast<uint32_t>(XN_MODAL_FULL_PROG_STOP);
            break;
        case XN_EV_TOOL_CHANGE:
            // 换刀块组内含**回参考点**块（回参考点改变坐标系）⇒ 两条边界同时命中
            m = static_cast<uint32_t>(XN_MODAL_FULL_TOOL_CHG) |
                static_cast<uint32_t>(XN_MODAL_FULL_REF_POINT);
            break;
        case XN_EV_SUB_BEGIN:
            m = static_cast<uint32_t>(XN_MODAL_FULL_SUB_ENTER);
            break;
        case XN_EV_SUB_END:
            m = static_cast<uint32_t>(XN_MODAL_FULL_SUB_EXIT);
            break;
        case XN_EV_ARC:
            m = static_cast<uint32_t>(XN_MODAL_FULL_ARC_PRE) |
                static_cast<uint32_t>(XN_MODAL_FULL_ARC_POST);
            break;
        case XN_EV_CYCLE:
            m = static_cast<uint32_t>(XN_MODAL_FULL_CYCLE_PRE) |
                static_cast<uint32_t>(XN_MODAL_FULL_CYCLE_POST);
            break;
        case XN_EV_CUT_BEGIN:
        case XN_EV_CUT_END:
        case XN_EV_LEAD:
        case XN_EV_DWELL:
        case XN_EV_COMMENT:
            m = static_cast<uint32_t>(XN_MODAL_FULL_NONE);
            break;
    }
    return m;
}

extern "C" XnStatus XnModal_FullBoundary(XnPostEvent ev, uint32_t* mask) {
    if (mask == nullptr) {
        return XN_BAD_PARAM;
    }
    uint32_t m = sFullBoundaryRaw(sEnumRaw(ev));           // **按位取值**（不读枚举值）
    *mask = m;
    return XN_OK;
}

extern "C" XnStatus XnModal_Decide(const XnModalState* st, const XnModalEvent* mev,
                                   XnModalDecision* dec) {
    if ((st == nullptr) || (mev == nullptr) || (dec == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (st->structSize != static_cast<int32_t>(sizeof(XnModalState))) {
        return XN_BAD_PARAM;
    }
    if (mev->structSize != static_cast<int32_t>(sizeof(XnModalEvent))) {
        return XN_BAD_PARAM;
    }
    if (dec->structSize != static_cast<int32_t>(sizeof(XnModalDecision))) {
        return XN_BAD_PARAM;
    }
    // **非有限浮点入参一律报 `XN_BAD_PARAM`（D-94 第三类，本批 W88 补齐）**：
    // `st->feed` / `st->rpm` / `mev->feed` / `mev->rpm` 四个 double 任一为
    // NaN / Inf ⇒ 拒绝。**只报错、绝不修正**（不夹 0、不换缺省 ⇒ 属"自动修正"，
    // `00 篇` §3.3 禁）；失败路径**不改写** `*dec`（守卫在 `dec->fullMask = mask;`
    // **之前** ⇒ 调用方的出参哨兵原样还在）。
    // **要害**：本函数的判据是 `mev->feed != st->feed`，而 **NaN 与任何值的比较
    // 恒为 true** ⇒ NaN 把"值不同才输出"判据**恒真化**；更坏的是写出层以
    // `mv->feed > 0.0` 决定是否写 F 字 ⇒ **NaN > 0.0 为 false** ⇒ **F 字被
    // 静默省略** ⇒ 程序里那一块**没有进给** ⇒ 机床沿用上一块的进给（首块则是
    // 机床自身的缺省）⇒ **程序与刀路不一致 ⇒ 过切**。转速同理（S 字被省略 ⇒
    // 主轴沿用旧转速 ⇒ 刀具过载）。
    // **`<= 0` 是合法值**（0 = "不假定任何进给/转速"，见 `XnModal_InitState`）
    // ⇒ 守卫**只判非有限**，不判 `<= 0`。
    if (!isfinite(st->feed) || !isfinite(st->rpm) ||
        !isfinite(mev->feed) || !isfinite(mev->rpm)) {
        return XN_BAD_PARAM;
    }
    // ① 强制全量边界（由**事件种类**决定，与当前状态无关）
    // ⚠️ `mev->event` 是**宿主给的公共结构体字段** ⇒ 属**引擎外**的值 ⇒ 越界值
    //    **一读即 UB**（D-109 ③）⇒ **按位取值**；且**绕开**公共入口
    //    `XnModal_FullBoundary`（其形参 `ev` 是**按值**枚举 ⇒ 调用点的
    //    lvalue-to-rvalue 转换消不掉，D-118 ④）⇒ 直接调内部
    //    `sFullBoundaryRaw`（**同一组 case、同一返回值** ⇒ 逐位等价）。
    uint32_t mask = sFullBoundaryRaw(sEnumRaw(mev->event));   // **按位取值**（不读枚举值）
    dec->fullMask = mask;
    if (mask != 0u) {
        dec->full = 1;
        dec->needMotion = 1;
        dec->needPlane = 1;
        dec->needFeed = 1;
        dec->needComp = 1;
        dec->needSpindle = 1;
        dec->joinable = 0;
        dec->reason = ReasonOfMask(mask);
        return XN_OK;
    }
    // ② 逐项比较：值不同者其 need* 置 1（"值不同才输出"，不是"相同就省略"）
    // ⚠️ `st` / `mev` 都是**宿主给的公共结构体** ⇒ 它们的枚举字段属**引擎外**的值
    //    ⇒ 越界值**一读即 UB**（D-109 ③）⇒ 一律**按位取值**再**按整数值**比。
    //    `st->motion` 的**值域外**情形：由 `MotionModeOf` **按位**沿用 ⇒ 与改前
    //    "沿用当前模态"的口径**逐位相同**（改前是 UB 下的"通常结果"）。
    const int32_t curMotionRaw = sEnumRaw(st->motion);      // **按位取值**
    const int32_t modeRaw = MotionModeOf(mev->kind, st->motion);
    dec->needMotion = (modeRaw != curMotionRaw) ? 1 : 0;
    dec->needPlane = (sEnumRaw(mev->plane) != sEnumRaw(st->plane)) ? 1 : 0;
    dec->needFeed = (mev->feed != st->feed) ? 1 : 0;
    dec->needComp = (sEnumRaw(mev->comp) != sEnumRaw(st->comp)) ? 1 : 0;
    dec->needSpindle = (mev->rpm != st->rpm) ? 1 : 0;
    dec->full = 0;
    // `joinable` 不由本函数判定：块合并的判据需要**相邻两块** Move（`XnModal_Join`），
    // 而本函数只看一块 ⇒ 恒 0（调用方另调 `XnModal_Join` 判定）。
    dec->joinable = 0;
    if (dec->needComp != 0) {
        dec->reason = XN_MODAL_REASON_COMP;
    } else if ((dec->needMotion != 0) || (dec->needPlane != 0) ||
               (dec->needFeed != 0) || (dec->needSpindle != 0)) {
        dec->reason = XN_MODAL_REASON_CHANGED;
    } else {
        dec->reason = XN_MODAL_REASON_OK;
    }
    return XN_OK;
}

// ── 族内入口（不进公共头、不进 ABI）：判定层以 `enableCompress` 为权威开关 ──
//
// **为什么需要族内入口**：`XnModal_Decide` 的冻结签名是 `(st, mev, dec)`——
// **没有 `XnModalOpts` 入参** ⇒ 判定层**无从得知**压缩是否启用（文件头缺口 ②）。
// D-62 裁决：**模态层以 `XnModalOpts.enableCompress` 为权威开关，判定必须读它**；
// 上游总开关 `XnEmitterOpts.modal` 在**写入面**恒等映射为 `enableCompress`
// （`modal ⇒ enableCompress`）⇒ **行为逐位不变**（既有 NC 输出逐字节相同），
// 而字段从"只写不读"变为**真被消费**。
//
// **为什么不新增公共入口**（D-62 明令"禁止为此新增公共入口"）：公共头已冻结，
// 追加一个带 opts 入参的判定入口会动公共头 ABI（须版本递增）。本入口是**族内**
// 跨 TU 入口，与 `Thread.cpp` 的 `xn_core_thread_parallel_depth`、`Macro.cpp` 的
// `XnMacro_Sandbox*` 同形：**不进公共头、不进 ABI、不承诺为公共符号**。
//
// @param[in]  opts 模态选项（`enableCompress` = 权威开关）。
// @param[in]  st   模态状态（只读）。
// @param[in]  mev  事件的结构化展开。
// @param[out] dec  判定结果。
// @return XnStatus 成功返回 `XN_OK`。
extern "C" XnStatus xn_modal_decide_with_opts(const XnModalOpts* opts, const XnModalState* st,
                                              const XnModalEvent* mev, XnModalDecision* dec) {
    if ((opts == nullptr) || (st == nullptr) || (mev == nullptr) || (dec == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnModalOpts))) {
        return XN_BAD_PARAM;
    }
    // **非有限浮点入参一律拒绝（D-94 第三类，W95 补齐）**：`st->feed` / `st->rpm` /
    // `mev->feed` / `mev->rpm` 四个 double 任一为 NaN / Inf ⇒ `XN_BAD_PARAM`。
    // **判据与错误码与 `XnModal_Decide` 的既有守卫逐字相同**（D-102 ①：既有判据与
    // 错误码原样保留）——本处**只把它提前**，并补上它**原先到不了的支路**：
    // ① **压缩关闭的早退支路原先根本不进 `XnModal_Decide`**（下方 ① 的早退）⇒ 那条
    //    支路**从不校验**这四个字段 ⇒ 非有限进给一路流到写出层（`Emitter.cpp` 的
    //    ⑪ 步以 `mv->feed > 0.0` 决定是否写 F 字，而 **NaN > 0.0 为 false** ⇒
    //    **F 字被静默省略**）⇒ 产出**没有进给字**的运动块 ⇒ 机床沿用上一块的进给 ⇒
    //    **程序与刀路不一致 ⇒ 过切**（W95 实测：`modal = 0` + NaN 进给 ⇒ 发射器
    //    返回 `XN_OK` 且产出 **7 个无 F 字**的 G01 块；转速同理 ⇒ S 字被省略 ⇒
    //    刀具过载）。
    // ② **置于 `memset(dec, …)` 之前** ⇒ 失败路径**不改写**调用方出参（铁律 1）：
    //    原先 `memset` 先落笔、再由被委派的 `XnModal_Decide` 拒绝 ⇒ 出参**已被改写**。
    // `<= 0` 仍是**合法值**（0 = "不假定任何进给/转速"）⇒ 守卫**只判非有限**。
    if (!isfinite(st->feed) || !isfinite(st->rpm) ||
        !isfinite(mev->feed) || !isfinite(mev->rpm)) {
        return XN_BAD_PARAM;
    }
    memset(dec, 0, sizeof(*dec));
    dec->structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    // ① **权威开关**：`enableCompress == 0` ⇒ 恒全量输出（`Modal.h` 的 @note：
    //    压缩关闭时判定结果与全量输出**逐块等价**）
    if (opts->enableCompress == 0) {
        dec->full = 1;
        dec->needMotion = 1;
        dec->needPlane = 1;
        dec->needFeed = 1;
        dec->needComp = 1;
        dec->needSpindle = 1;
        dec->fullMask = 0;
        dec->reason = XN_MODAL_REASON_DISABLED;
        return XN_OK;
    }
    // ② 压缩启用 ⇒ 走纯判据（"值不同才输出"）
    return XnModal_Decide(st, mev, dec);
}

extern "C" XnStatus XnModal_Join(const XnModalOpts* opts, const XnMove* a,
                                  const XnMove* b, int32_t* joinable) {
    if ((opts == nullptr) || (a == nullptr) || (b == nullptr) ||
        (joinable == nullptr)) {
        return XN_BAD_PARAM;
    }
    // **非有限容差一律报 `XN_BAD_PARAM`（D-94 第三类，本批 W88 补齐）**：
    // `opts->joinTolMm` 是**调用方给出的数值判据**，NaN / Inf 既非"`<= 0` 用缺省"
    // 也非具体容差 ⇒ **参数值非法**。**要害**：下一行取缺省的口径是
    // `opts->joinTolMm > 0.0`，而 **NaN > 0.0 为 false** ⇒ NaN 被**静默换成缺省
    // 1e-6 mm**（调用方给的容差从未生效）；`+Inf` 则让容差恒真 ⇒ **每一对相邻块
    // 都被判"退化"** ⇒ 合并恒被拒。两者都是**静默改写调用方的参数**（属"自动
    // 修正"，`00 篇` §3.3 禁）⇒ 改为**只报错、绝不修正**（不夹 0、不换缺省）。
    // **`<= 0` 是合法值**（0 = 用缺省 1e-6 mm）⇒ 守卫**只判非有限**。
    // 失败路径**不改写** `*joinable`（守卫在 `*joinable = 0;` **之前** ⇒ 出参
    // 哨兵原样还在）。
    if (!isfinite(opts->joinTolMm)) {
        return XN_BAD_PARAM;
    }
    /* **Move 侧浮点入参非有限 ⇒ 报 `XN_BAD_PARAM`**（D-94 第三类，W103 补齐；
     * **新增覆盖** ⇒ 错误码取 `XN_BAD_PARAM`；既有守卫 `joinTolMm` 的判据与错误码
     * **一字不动**，D-102 ①）：
     * **本入口真的读这些字段**——① `a->feed != b->feed`（"两块进给相同"判据）；
     * ② `b->pt.x/y/z - a->pt.x/y/z`（段长判据，`segLen`）。
     * **要害**：**NaN 与任何值的比较恒为 false** ⇒ 非有限值让上述两条判据**静默失效**
     * ⇒ 判据被架空而调用方**收不到任何告警**（改前：非有限 `pt` ⇒ `segLen` 为 NaN ⇒
     * `!(segLen > tolMm)` 恒真 ⇒ 静默判"不可合并"；非有限 `feed` ⇒ 静默判"进给不同"）。
     * 今日的后果落在**保守侧**（不合并 = 不改几何），但那是**实现的偶然**（缺口 ③：
     * "共线判据所需的段起点在冻结签名内不可得 ⇒ 恒判不可合并"），**不是判据的自证**
     * ——一旦缺口 ③ 按最小修法补上"段起点"，同样的 NaN 就会直接流进共线判据 ⇒ 必须
     * **在边界拒**，不能靠下游兜。与同文件 `XnModal_FitArcCheck` 的 `fit->radius`
     * （同族：参数值非法 ⇒ `XN_BAD_PARAM`）**同口径**。
     * **`<= 0` 是合法值**（`feed <= 0` 合法、"不假定进给"）⇒ 守卫**只判非有限**。
     * **置于 `*joinable = 0;` 之前** ⇒ 失败路径**不改写调用方出参**（哨兵原样还在）。
     * **不读 ⇒ 不判**：`a` / `b` 的关节角 / `axis` / `center` / `radius` / `rpm` /
     * `rpmMax` 在本入口**零读点** ⇒ 非有限**不拒**（过度校验会误拒合法调用方）。 */
    if (!isfinite(a->pt.x) || !isfinite(a->pt.y) || !isfinite(a->pt.z) ||
        !isfinite(b->pt.x) || !isfinite(b->pt.y) || !isfinite(b->pt.z) ||
        !isfinite(a->feed) || !isfinite(b->feed)) {
        return XN_BAD_PARAM;
    }
    *joinable = 0;
    // ① 块合并未启用 ⇒ 恒不可合并
    if (opts->enableBlockJoin == 0) {
        return XN_OK;
    }
    // ② 两块均为直线切削
    // ⚠️ `a` / `b` 是**宿主给的 `XnMove*`**（本入口**不经** IR 写入门 ⇒ **无值域
    //    收口**）⇒ 其枚举字段属**引擎外**的值 ⇒ 越界值**一读即 UB**（D-109 ③）
    //    ⇒ 一律**按位取值**再**按整数值**比。
    if ((sEnumRaw(a->kind) != XN_MOVE_FEED) || (sEnumRaw(b->kind) != XN_MOVE_FEED)) {
        return XN_OK;
    }
    // ③ 刀具号 / 补偿模式 / 进给相同
    if ((a->tool != b->tool) || (sEnumRaw(a->comp) != sEnumRaw(b->comp)) ||
        (a->feed != b->feed)) {
        return XN_OK;
    }
    // ④ **共线容差 `opts->joinTolMm` 真的参与判定**（rev2）：合同第 ④ 条的"三点
    //    共线"在**冻结签名内不可证明**（缺"段起点"，见文件头缺口 ③）⇒ 合并一律
    //    拒绝。但**容差本身是实打实的判据**：两块的终点重合（距离 <= 容差）时，
    //    合并不产生任何几何变化，却会在一行里写出**重复的同一组坐标**
    //    （X/Y/Z 各两遍）——那是控制器侧的畸形行 ⇒ 显式判不可合并。
    //    容差 <= 0 时取缺省 1e-6 mm（与选项的缺省口径一致）。
    const double tolMm = (opts->joinTolMm > 0.0) ? opts->joinTolMm : kDefaultJoinTolMm;
    const double ddx = b->pt.x - a->pt.x;
    const double ddy = b->pt.y - a->pt.y;
    const double ddz = b->pt.z - a->pt.z;
    const double segLen = sqrt(ddx * ddx + ddy * ddy + ddz * ddz);
    if (!(segLen > tolMm)) {
        return XN_OK;    // 终点重合（或非有限）：合并无几何收益且会产生畸形行
    }
    // ⑤ **三点共线**（合同第 ④ 条）：三点点列为 (P0, a.pt, b.pt)，P0 是 a 段的
    //    起点。IR 的 `XnMove` **只带终点**、不带走前一点 ⇒ P0 在冻结签名内
    //    **不可得** ⇒ 共线**不可证明**。合同要求"共线才合并"，而"不可证明"
    //    不等于"共线"：把两段非共线的直线并成一条，会让程序沿直线直达 b 的终点
    //    ⇒ **程序与刀路不一致**（过切/漏切）——20 篇 §4.3 禁止的自动修正。
    //    ⇒ 本层**拒绝合并**（`joinable = 0`）。
    //    **待裁（最小修法）**：`XnModal_Join` 增"段起点"入参
    //    （如 `const XnVec3* start`），或 `XnMove` 增"前一点"字段；届时本函数
    //    用"点到直线距离 ≤ `opts->joinTolMm`"完成第 ④ 条即可合并。
    //    （所需证据在状态机里是有的：合并块的首组坐标即段起点。）
    return XN_OK;
}

extern "C" XnStatus XnModal_FitArcCheck(const XnModalOpts* opts, const XnArcFit* fit,
                                         int32_t* acceptable) {
    if ((opts == nullptr) || (fit == nullptr) || (acceptable == nullptr)) {
        return XN_BAD_PARAM;
    }
    // **NaN / Inf 半径一律报 `XN_BAD_PARAM`（D-64）**：原校验写作 `radius <= 0.0`，
    // 而 **NaN 与任何值的比较恒为 false** ⇒ NaN 半径能**穿过**校验 ⇒ NaN 传播进
    // 模态判定与弧长 ⇒ 后续所有比较恒为 false ⇒ 判据**静默失效**（沉默的失败比
    // 报错危险得多）。**只补校验、报错，绝不修正**（不夹到 0、不替换默认值——
    // 那属"自动修正"，`00 篇` §3.3 禁）；失败路径**不改写** `*acceptable`。
    // 理由（为何是 `XN_BAD_PARAM` 而非字面量格式类错误码）：NaN 是**参数值非法**，
    // 不是**字面量格式非法**（后者按 D-54 的订正指"缺少整数位"一类问题）。
    if (!isfinite(fit->radius)) {
        return XN_BAD_PARAM;
    }
    // **其余浮点字段同样不得非有限（D-64 全树审计的同族缺口，rev4 补齐）**：
    //  - `maxDevMm` / `sweepErrDeg`：判据写作 `> tol`，而 **NaN 与任何值的比较恒为
    //    false** ⇒ NaN 的偏差/张角误差**穿过**判据 ⇒ 容差检查**静默失效** ⇒ 拟合
    //    结果被判为"可接受"（**实测**：`maxDevMm = NaN` ⇒ `acceptable = 1`）⇒ 一条
    //    错的弧被写进 NC。与半径同族、同处置。
    //  - `fitTolMm` / `fitTolDeg`：**容差非有限 ⇒ 判据被架空**（**实测**：
    //    `fitTolMm = +Inf` 时 `maxDevMm = 1e6` 仍被判"可接受"）⇒ "容差"不再是
    //    容差。这与 `src/Tool/Tool.cpp` 的 `XnTool_AskLimits` 同口径（"期望值非有限
    //    既非'不限'也非具体上限" ⇒ `XN_BAD_PARAM`）。
    // 三者都是**参数值非法** ⇒ 与半径同码 `XN_BAD_PARAM`；**只补校验、只报错**，
    // 绝不修正（不夹到 0、不替换缺省 ⇒ 自动修正，`00 篇` §3.3 禁）；失败路径
    // **不改写** `*acceptable`（本判据位于 `*acceptable = 0;` 之前）。
    if (!isfinite(fit->maxDevMm) || !isfinite(fit->sweepErrDeg) ||
        !isfinite(opts->fitTolMm) || !isfinite(opts->fitTolDeg)) {
        return XN_BAD_PARAM;
    }
    *acceptable = 0;
    // 圆弧拟合**默认关闭**（改的是几何，几何的正确性归策略层）
    if (opts->enableArcFit == 0) {
        return XN_OK;
    }
    const double tolMm = (opts->fitTolMm > 0.0) ? opts->fitTolMm : kDefaultFitTolMm;
    const double tolDeg = (opts->fitTolDeg > 0.0) ? opts->fitTolDeg : kDefaultFitTolDeg;
    if (fit->maxDevMm > tolMm) {
        return XN_OK;    // 弦高偏差超容差 ⇒ 不接受
    }
    if (fabs(fit->sweepErrDeg) > tolDeg) {
        return XN_OK;    // 张角偏差超容差 ⇒ 不接受
    }
    if (fit->radius <= 0.0) {
        return XN_OK;    // 半径非正 ⇒ 拟合结果不成立
    }
    // ④ **整圆标志与张角的自洽性**（rev2）：拟合结果自称整圆（`arcFull != 0`）时，
    //    其张角必须是整圈（|sweepDeg| = 360°，在张角容差内）；任何拟合结果的张角
    //    都不得超过一整圈。**自相矛盾或越界的结果不是"近似可接受"的拟合结果，
    //    而是错的结果** ⇒ 拒绝（20 篇 §4.3：不接受即拒绝，绝不"尽量接近"）。
    const double sweep = fit->sweepDeg;
    if (!isfinite(sweep)) {
        return XN_OK;    // 张角非有限 ⇒ 拟合结果不成立
    }
    if (fabs(sweep) > 360.0 + tolDeg) {
        return XN_OK;    // 张角超过一整圈 ⇒ 拟合结果不成立
    }
    if (fit->arcFull != 0) {
        if (fabs(fabs(sweep) - 360.0) > tolDeg) {
            return XN_OK;    // 自称整圆却不是整圈 ⇒ 结果自相矛盾 ⇒ 拒绝
        }
    }
    *acceptable = 1;
    return XN_OK;
}
