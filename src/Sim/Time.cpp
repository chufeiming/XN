/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Time.cpp
 *  模块:   sim（L9 仿真与验证） / time（工时与节拍）
 *  职责:   切削 / 空切 / 快移 / 换刀 / 定向 / 定位稳定六段工时链的核算与恒线速进给反算
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工时是报价与排程的输入，不是事后统计**（10 篇 §1）。故本层把工时拆成
 *      可逐段核对的链：切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定。少算一段
 *      不会让程序跑错，但会让报价系统性偏低——而报价偏低的代价要到车间才结算。
 *
 *      **本层是真做，不是桩**：工时链全部由刀路 IR 的事件与长度、机床的限位与
 *      稳定时间、刀具与主轴的封顶参数**算出来**，不依赖任何真实几何 ⇒ XK 未
 *      接入**不影响**本层的可用性。（与 `Sim.cpp` / `Clash.cpp` 的诚实桩口径
 *      不同：那两个入口缺的是**几何判定**能力，工时链不缺。）
 *
 *      **恒线速段的实际进给必须反算，不能用名义进给**（10 篇 §6）。恒线速指令
 *      的名义进给按**请求转速**算出，而请求转速可能被 `rpmMax`（刀具策略上限或
 *      机床主轴上限）封顶；封顶后机床实际跑的是更低的转速、更低的进给，若仍按
 *      名义进给算时间，**该段工时被系统性低估**——低估幅度与封顶比例成正比。
 *      故本层把"实际进给"做成**独立可测的纯函数**（`XnSimTime_EffectiveFeed`），
 *      并给出被封顶的 Move 计数（`nSpeedCapped`）——低估值必须可被看见。
 *
 *      **空切判定的权威在材料模块，本层只提供接缝**：是否切到材料要问体素场，
 *      而体素场由去除 / 材料模块拥有。故本层以回调（`XnSimAirCutProbe`）接入，
 *      **不**反向依赖材料模块——依赖方向只向下，且两个模块可以各自独立落地。
 *      回调为空时本层**不区分**空切（全部计入切削段），**不得**因此报错。
 *
 *      **检出问题 ≠ 执行失败**：本层不产出任何问题分类，只产出工时数字；"空切"
 *      在本层是**工时链的一个分段**，不是错误码（10 篇 §6 的空切/切削分列口径）。
 *
 *      **进给倍率必须有限**（D-89 ③）：`feedOverride` 非有限（NaN / ±Inf）时，
 *      旧入口 `XnSimTime_EffectiveFeed`（返回 `double`，**无错误码通道**）
 *      **返回 NaN 并发一条诊断**。理由：`+Inf` 过去返回 `inf` ⇒
 *      `段长/inf = 0` ⇒ **工时被静默算成 0**——0 是一个"看起来合理"的错数，
 *      它会进报价与排程，代价到车间才结算；NaN 则沿时间累加一路传到总工时
 *      ⇒ **总量显式失真**（一看就知道坏），符合 D-44/D-48/D-59"宁可说不知道，
 *      不可说没有"。**不得**把非有限倍率夹成 1.0（掩盖问题）或 0.0（零进给 =
 *      机床不动，风险不低于 NaN）——两种做法均已被 D-89 ③ 明文否决。
 *
 *      **本层有诊断落点**（`XnDiag_Record`，L0 Core 的既有设施，非本层自造）：
 *      旧入口**没有**状态码通道，诊断是它唯一的报告出口；新入口
 *      `XnSimTime_EffectiveFeedEx`（只追加，返回 `XnStatus`）以状态码报告，
 *      **不再**重复发诊断（状态码即报告，避免同一件事两条通道各报一次）。
 *      `XnSimTime_Compute` 在**倍率归一之后**只发**一条**诊断（倍率是全局
 *      入参，逐 Move 发会把诊断环形缓冲冲掉，见 `XN_DIAG_MAX_RECORDS`）。
 *
 *      **刀具直径必须有限**（D-94 第三类浮点入参，W62）：`tool` 是**结构体
 *      指针** ⇒ 浮点藏在签名之外。恒线速段的进给反算读 `tool->dia`
 *      （`f_rpm = π·D·n/1000`）⇒ 非有限时 `tool->dia > 0.0` 恒 false ⇒
 *      **封顶判据被静默跳过**（退化为名义进给 ⇒ 该段工时被系统性低估 ⇒
 *      进报价与排程）。旧入口沿 D-89 ③ 的既定口径"非有限 ⇒ 返回 NaN"（无
 *      错误码通道）；新入口 `…Ex` 报 `XN_BAD_PARAM` 且**不改写出参**。
 *      `XnTool` 的其余 13 个 `double` 本层**不读** ⇒ 不拒（不误拒）。
 *
 *      **Move 载荷侧的浮点也必须有限**（D-94 第三类浮点入参，W70）：`mv->feed` /
 *      `mv->rpm` / `mv->rpmMax` 是**刀路 IR 的载荷**（本层只读、不拥有）⇒
 *      浮点藏在签名之外 ⇒ 非有限时的后果与 `tool->dia` **同一类**：
 *        · `mv->feed = +Inf` ⇒ 旧行为返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被
 *          静默算成 0**（D-89 ③ 要消灭的那个错数）；`NaN` ⇒ `fNom <= 0.0` 恒假
 *          ⇒ 进给为 NaN ⇒ 下游 `feed > kTimeEps` 恒假 ⇒ 该段**不参与切削**；
 *        · `mv->rpm` / `mv->rpmMax` 非有限 ⇒ 恒线速封顶判据被**静默跳过**
 *          （`n > cap` / `cap > 0.0` 恒假）⇒ 实际进给退化为名义进给 ⇒ 该段
 *          工时被**系统性低估**。
 *      旧入口**无错误码通道** ⇒ 沿 D-89 ③ 的既定口径**返回 NaN**（并发一条
 *      诊断）；新入口 `…Ex` 报 `XN_BAD_PARAM` 且**失败不改写出参**。
 *
 *      **其余三项全局浮点入参也必须有限**（W70）：`opts->rapidOverride` /
 *      `opts->rapidRateMmPerMin` / `opts->toolChangeSec` / `opts->orientSec`
 *      与 W55 修掉的 `feedOverride` **同类、同入口、同语义** ⇒ **沿用同一
 *      口径**：逐项**各发一条诊断** + **相应工时显式 NaN**（不夹 0、不夹 1.0）。
 *      逐项各一条的理由：倍率 / 速率是**全局**入参，逐 Move 发会把诊断环形
 *      缓冲（`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
 *
 *      **刀具侧诊断在 `Compute` 里上提到调用级**（W74 裁决 ③）：`tool` 是
 *      **每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取一次），
 *      **不是逐 Move 的** ⇒ `tool->dia` 非有限时**每次调用发一条**诊断，
 *      **不是逐 Move 一条**。理由：一条刀路上百万条 Move ⇒ 逐 Move 发会把
 *      诊断环形缓冲**冲掉** ⇒ 真正的告警被挤掉 ⇒ **诊断通道整体失效**（比多发
 *      几条诊断坏得多）。口径与 W70 对全局入参定的「**全局入参 ⇒ 一条诊断**」
 *      **一致**。⚠️ **判据与错误码一字不动**：非有限 ⇒ 同一后果（旧入口仍返回
 *      **NaN**、`…Ex` 仍报 **`XN_BAD_PARAM`**）；改的只是**诊断的发出频率**。
 *      ⇒ 实现上：公共入口 `XnSimTime_EffectiveFeed` 仍**逐次**发它的诊断（它
 *      没有状态码通道，诊断是它唯一的出口）；`XnSimTime_Compute` 改用**共用
 *      内核**并**关闭刀具侧诊断**，在**调用级**自己发那**一条**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **`capped` 的口径歧义**：`Time.h` 的 @note 写"capped 置位 ⟺ f < f_nom"，
 *         而同头的结构体字段写"**因封顶而降速**的 Move 数"。二者只在"进给倍率
 *         < 1"时分歧（倍率缩小也会让 f < f_nom，但与封顶无关）。本实现取**后者**：
 *         `capped` ⟺ 恒线速封顶把进给压低（**进给倍率不参与该判定**）。理由：
 *         门面 `XnSimReport.nSpeedCapped` 的语义是"因主轴转速封顶导致进给被
 *         下调"，且与 W23b 的 `Sim.cpp` 同口径——两个模块对同一批 Move 必须给
 *         同一答案。待裁：把 `Time.h` 的 @note 写死为"封顶前/后"口径。
 *      ② **进给 / 快移倍率的缺省来源歧义**：`XnMachine.feedOverride` /
 *         `rapidOverride` 的字段注释是"倍率**上限**"，而 `Time.h` 的选项注释是
 *         "0 = 用机床默认"——"上限"与"默认值"不是一回事。本实现取"选项优先，
 *         为 0 时取机床值，机床值也 <= 0 时取 1.0"，并把机床值当**倍率因子**
 *         用（而非上限裁剪）。待裁：写死机床字段的语义。
 *      ③ **钻孔段是否计入切削由开关决定**：`countDrillAsCut` 为 0 时钻孔段
 *         **不计入** `nCutMoves` / `cutLength` / `cutTimeSec`（但 `nDrillMoves`
 *         仍如实给出）。本实现让"切削 Move 数"与"贡献切削长度的 Move 集合"
 *         **恒等**，避免出现"计数算作切削、长度却不计"的错账。
 *      ④ **换刀 / 定向时间无机床字段**：`XnMachine` / `XnAtc` 没有换刀时间与
 *         定向时间字段（01 篇 §11 缺口清单）⇒ 由 `opts->toolChangeSec` /
 *         `opts->orientSec` 提供，缺省 0（**不计**）。此时 `nToolChanges` 仍
 *         如实给出次数——**不得**把 0 读成"不换刀"。
 *      ⑤ **弧长取近似**：圆弧段长按"半径 × 方位角小角差"算（整圆取 2π），
 *         摆线段取弦长（IR 未携带摆线幅度）。这是 10 篇 §2 "统计量对离散误差
 *         不敏感"的授权口径；`Sim.cpp` 的门面时间轴用**同一套**算法，两处
 *         必须给出同一个数。
 *      ⑥ **段长辅助函数与 `Sim.cpp` 重复**：L9 内部无共享私有头的机制（公共头
 *         冻结，私有头不在本组归属内）⇒ 本文件复制了同一套段长/弧长算法。
 *         两处必须逐位一致；改动其一必须同步另一（登记待裁：把段长算法提到
 *         L9 的公共头或一个内部头）。
 *      ⑦ ~~旧入口对非有限的 `mv->feed` 仍原样返回~~（**W70 已闭合**）：本缺口
 *         由 W70 补齐——`mv->feed` / `mv->rpm` / `mv->rpmMax` 非有限时，旧入口
 *         **返回 NaN**（并发一条诊断）、新入口 `…Ex` 报 `XN_BAD_PARAM`（失败不改
 *         写出参），口径与 `feedOverride` / `tool->dia` **同源**。IR 写入门侧
 *         另有 `XnToolpath_Push` 的 `sMoveFinite`（拒非有限的 `feed` / `rpm` /
 *         `rpmMax`）⇒ 本层的守卫是**读边界**上的纵深防御（对绕过 IR 直接构造
 *         `XnMove` 的调用方可见）。
 *      ⑧ **`Compute` 对非有限有效进给把该段工时传播为 NaN**：无论来源是倍率
 *         （缺口外的本轮修复）还是 `mv->feed`（缺口 ⑦），**有效进给非有限 ⇒
 *         该段工时未知 ⇒ 传播 NaN**，**不得**夹 0（`len/inf = 0` 即"静默低估"，
 *         正是 D-89 ③ 要消灭的那个错数）。总工时因此为 NaN ⇒ **这份工时不可
 *         用于报价**——这是**修正**（显式失真）而不是回归。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/diag、math/pos、tool/tool、
 *           machine/machine、motion/toolpath、sim/sim、sim/time
 *  导出:   XnSimTime_EffectiveFeed、XnSimTime_EffectiveFeedEx、XnSimTime_Compute
 *  不变量: `totalTimeSec` == 切削（含空切）+ 换刀 + 定向 + 快移 + 定位稳定；
 *          `materialCutTimeSec` + `airCutTimeSec` == `cutTimeSec`；
 *          切削与空切的 Move 数之和 == 参与判读的 Move 数；
 *          实际进给恒 > 0 当且仅当该 Move 参与切削（**有限**进给口径；非有限
 *          进给 ⇒ 该 Move 的工时未知 ⇒ NaN，见缺口 ⑧）；
 *          遍历按 Move 序号升序
 *  线程:   ctx-confined（只读刀路；结果与串行逐位一致，见 P6）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev6  **清掉「读枚举判越界」UB**（W73 待裁① 的上游侧）：本文件
 *                     读 `XnMove` 的枚举字段（`kind` / `speedMode`）一律改**按位
 *                     取值**（`sEnumRaw`）+ **按整数值**判；按值枚举形参
 *                     `sIsCutKind` 改取 `const XnMoveKind&` ⇒ 调用点不再触发
 *                     lvalue-to-rvalue 转换。**判据与错误码一字不动**（越界取值
 *                     走既有 `default` 分支 ⇒ 确定性、与 pristine 的可观测行为
 *                     逐位相同）；写入门侧的**值域收口**在 `src/Motion/Toolpath.cpp`
 *                     （`XnToolpath_Push` 新增守卫 ⇒ IR 里不出现越界枚举）。
 *      2026-10-20  rev5  W74 裁决③：把 `Compute` 的**刀具侧**非有限判据
 *                     **上提**到**调用级**——`tool->dia` 非有限时**每次调用发
 *                     一条**诊断（**不是逐 Move 一条**）：`tool` 是每次调用一个
 *                     的入参 ⇒ 与 W70 的「全局入参 ⇒ 一条诊断」口径一致；
 *                     逐 Move 发会把诊断环形缓冲冲掉 ⇒ 真正的告警被挤掉。
 *                     **判据与错误码一字不动**（旧入口仍返回 NaN、`…Ex` 仍报
 *                     `XN_BAD_PARAM`）——改的只是**诊断的发出频率**。实现上把
 *                     旧入口的守卫体提成**共用内核** `sEffectiveFeedGuarded`
 *                     （`reportToolDia` 控制刀具侧诊断），公共入口传 `true`、
 *                     `Compute` 传 `false` 并在调用级自己发那一条。
 *      2026-10-20  rev4  W70：补齐 L9 工时层的**浮点入参守卫**（D-94 第三类）——
 *                     ① Move 载荷侧（`mv->feed` / `mv->rpm` / `mv->rpmMax`）：
 *                     旧入口非有限 ⇒ 返回 NaN 并发诊断；`…Ex` ⇒ `XN_BAD_PARAM`
 *                     （失败不改写出参）；② `XnSimTimeOpts` 的其余四项
 *                     （`rapidOverride` / `rapidRateMmPerMin` / `toolChangeSec` /
 *                     `orientSec`）：沿 W55 的 `feedOverride` 同口径——逐项各发
 *                     **一条**诊断 + 相应工时**显式 NaN**
 *      2026-10-20  rev3  W62：刀具侧（`tool->dia`）浮点入参——旧入口非有限 ⇒
 *                     返回 NaN（D-89 ③ 同口径）；`…Ex` ⇒ `XN_BAD_PARAM`（D-94）
 *      2026-10-20  rev2  W55：进给倍率有限性判据（D-89 ③）——旧入口非有限
 *                     ⇒ 返回 NaN 并发诊断；只追加 `XnSimTime_EffectiveFeedEx`
 *                     （非有限 ⇒ `XN_BAD_PARAM`，失败不改写出参）；`Compute`
 *                     把非有限有效进给的段工时显式传播为 NaN（不夹 0）
 *      2026-10-20  rev1  初版（L9 仿真实现组：工时链核算 / 恒线速进给反算）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"

#include <cmath>
#include <limits>
#include <math.h>
#include <string.h>

namespace {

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

// ── 常量 ────────────────────────────────────────────────────────────────────
constexpr double kPi = 3.14159265358979323846;       ///< π
constexpr double kTwoPi = 6.28318530717958647692;     ///< 2π
constexpr double kRadToDeg = 57.29577951308232087680; ///< 弧度 → 度
constexpr double kDegToRad = 0.01745329251994329577;  ///< 度 → 弧度
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）
constexpr double kMinToSec = 60.0;                    ///< 分钟 → 秒

// ── 静默 NaN（**唯一的"不知道"载体**）────────────────────────────────────────
//
// 口径：D-89 ③ 裁定的"非有限倍率 ⇒ 返回 NaN"。用 `quiet_NaN()` 而非 `0.0/0.0`：
// 后者是常量折叠下的除零（编译器可能告警，且在常量上下文中直接是错误），
// 前者是**标准库定义的合规写法**（无告警、无未定义行为）。
double sNaN()
{
    return std::numeric_limits<double>::quiet_NaN();
}

// ── 该 Move 是否为**切削类**（参与切削工时与空切判读）────────────────────────
//
// 口径：**排除** RAPID（快移不是切削）、DWELL（无运动）、ARC_MORPH（只动刀轴
// 不动刀尖）。LEAD_IN / LEAD_OUT 计入（`Time.h` 的 `nCutMoves` 明写含之），
// DRILL 计入（是否计入工时另由 `countDrillAsCut` 开关控制）。
bool sIsCutKind(const XnMoveKind& kind)
{
    switch (sEnumRaw(kind)) {          // **按位取值**（不读枚举值）
    case XN_MOVE_FEED:
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
    case XN_MOVE_TROCHOID:
    case XN_MOVE_LEAD_IN:
    case XN_MOVE_LEAD_OUT:
    case XN_MOVE_DRILL:
        return true;
    default:
        return false;
    }
}

// ── 两点距离 ────────────────────────────────────────────────────────────────
double sDist(const XnVec3& a, const XnVec3& b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

// ── 绕圆心的方位角（度）：取值域 [0, 360) ───────────────────────────────────
double sAzimuthDeg(const XnVec3& p, const XnVec3& center)
{
    const double a = atan2(p.y - center.y, p.x - center.x) * kRadToDeg;
    return (a < 0.0) ? (a + 360.0) : a;
}

// ── 圆弧类段长：radius × |Δθ|（带符号小角差；整圆取 2π）────────────────────
double sArcLength(const XnMove* mv, const XnVec3& prev)
{
    if (mv->arcFull != 0) {
        return mv->radius * kTwoPi;
    }
    double d = sAzimuthDeg(mv->pt, mv->center) - sAzimuthDeg(prev, mv->center);
    if (d > 180.0) {
        d -= 360.0;
    } else if (d < -180.0) {
        d += 360.0;
    }
    return mv->radius * fabs(d) * kDegToRad;
}

// ── 段长：自上一 Move 的刀尖到本 Move 刀尖（首段无起点，长度记 0）──────────
double sSegmentLength(const XnMove* prev, const XnMove* mv)
{
    if (prev == nullptr) {
        return 0.0;
    }
    switch (sEnumRaw(mv->kind)) {      // **按位取值**（不读枚举值）
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
        return sArcLength(mv, prev->pt);
    case XN_MOVE_TROCHOID:
        return sDist(prev->pt, mv->pt);  // 摆线段取弦长（IR 未携带摆线幅度）
    case XN_MOVE_DWELL:
    case XN_MOVE_ARC_MORPH:
        return 0.0;                      // 无位移
    default:
        return sDist(prev->pt, mv->pt);
    }
}

// ── 快移速率：机床 `limit.rapidMax` 的**各线性轴最小值**（保守取值）────────
//
// 无机床（或机床无有效快移限位）时返回 0 —— 调用方据此判定"快移工时不可算"，
// **不用任何假定的快移速度糊一个数出来**（与 `Sim.cpp` 同口径）。
double sRapidRate(const XnMachine* mach)
{
    if (mach == nullptr) {
        return 0.0;
    }
    double rate = 0.0;
    const int32_t nJ = mach->chain.nJoints;
    for (int32_t i = 0; i < nJ; ++i) {
        if (mach->chain.joints[i].type != XN_JOINT_LINEAR) {
            continue;  // 旋转轴单位为度/分，不参与
        }
        const double v = mach->limit.rapidMax[i];
        if (v <= 0.0) {
            continue;
        }
        if (rate <= 0.0 || v < rate) {
            rate = v;
        }
    }
    return rate;
}

// ── 把一条空切记录并入"最严重前 N 条"（按长度降序；同长保留先到者）──────────
//
// 确定性：插入位置由长度**严格大于**决定 ⇒ 同长时先到者留在前面，遍历序变化
// 不会改出不同的表（见 P6）。
void sInsertTopAir(XnSimTimeIssue* top, int32_t* nTop, const XnSimTimeIssue& rec)
{
    const int32_t cap = XN_SIM_TIME_TOP_AIR_MAX;
    int32_t n = *nTop;
    if (n >= cap) {
        if (!(rec.magnitude > top[n - 1].magnitude)) {
            return;  // 不比最差的一条更严重 ⇒ 丢弃（同长保留先到者）
        }
        n = cap - 1;  // 挤出最差的一条
    }
    int32_t pos = n;
    while (pos > 0 && rec.magnitude > top[pos - 1].magnitude) {
        top[pos] = top[pos - 1];
        --pos;
    }
    top[pos] = rec;
    *nTop = n + 1;
}

// ── 实际进给反算（**共用内核**）：旧入口与 Ex 入口走**同一条**代码路径 ───────
//
// 为什么共用：两个入口对**合法**入参必须给出**逐位相同**的结果（D-89 ③）。
// 靠"两份实现互相对照"保证逐位一致，是把一致性寄托在人的自觉上；靠**同一条
// 路径**保证，则一致性是**结构性的**——不存在两份代码漂移的可能。
// 口径：`capped` ⟺ **恒线速封顶**把进给压低（倍率不参与该判定，见缺口 ①）。
double sEffectiveFeed(const XnMove* mv, const XnTool* tool, const XnSpindle* spindle,
                      double feedOverride, int32_t* capped)
{
    if (capped != nullptr) {
        *capped = 0;
    }
    if (mv == nullptr || !sIsCutKind(mv->kind)) {
        return 0.0;  // 不参与切削
    }
    const double fNom = mv->feed;
    if (fNom <= 0.0) {
        return 0.0;  // 无进给信息
    }
    double feed = fNom;
    if (sEnumRaw(mv->speedMode) == XN_SPEED_SURFACE) {   // **按位取值**（不读枚举值）
        double cap = 0.0;
        if (mv->rpmMax > 0.0) {
            cap = mv->rpmMax;
        }
        if (spindle != nullptr && spindle->rpmMax > 0 &&
            (cap <= 0.0 || static_cast<double>(spindle->rpmMax) < cap)) {
            cap = static_cast<double>(spindle->rpmMax);
        }
        double n = mv->rpm;
        if (cap > 0.0 && n > cap) {
            n = cap;
        }
        if (n > 0.0 && tool != nullptr && tool->dia > 0.0) {
            const double fRpm = kPi * tool->dia * n / 1000.0;  // mm/min
            if (fRpm < feed) {
                feed = fRpm;
                if (capped != nullptr) {
                    *capped = 1;
                }
            }
        }
    }
    if (feedOverride > 0.0) {
        feed *= feedOverride;
    }
    return feed;
}

// ── 受守卫的进给反算（**共用内核**）：旧入口与 `Compute` 走**同一条**路径 ───
//
// 为什么共用：两个调用方对**合法**入参必须给出**逐位相同**的结果（D-89 ③）。
// 靠"两份实现互相对照"保证逐位一致，是把一致性寄托在人的自觉上；靠**同一条
// 路径**保证，则一致性是**结构性的**——不存在两份代码漂移的可能。
//
// `reportToolDia` = 是否发出**刀具侧**诊断：
//   · 旧入口 `XnSimTime_EffectiveFeed` ⇒ `true`（它**没有状态码通道**，诊断是
//     它唯一的报告出口 ⇒ 必须逐次发声）。
//   · `XnSimTime_Compute` ⇒ `false`——刀具侧判据**上提**到**调用级**（W74
//     裁决 ③）：`tool` 是**每次调用一个**的入参 ⇒ 逐 Move 发会把诊断环形
//     缓冲冲掉（真正的告警被挤掉 ⇒ 诊断通道整体失效）。
//   · `XnSimTime_EffectiveFeedEx` **不经过本函数**（它以状态码报告，不重复
//     发诊断——同一件事只在一条通道上出现一次）。
//
// ⚠️ **判据一字不动**：`reportToolDia` 只控制**诊断的发出**，**不**控制**判据**
// ——`tool->dia` 非有限时本内核**照样返回 NaN**（后果不变），只是不再**逐次**
// 发诊断。错误码（D-102 ①）也不动：旧入口 NaN、`…Ex` 报 `XN_BAD_PARAM`。
double sEffectiveFeedGuarded(const XnMove* mv, const XnTool* tool, const XnSpindle* spindle,
                              double feedOverride, int32_t* capped, bool reportToolDia)
{
    // ── 有限性判据置于**任何计算之前**（D-89 ③）────────────────────────────
    //
    // 判据在**进给计算之前**：非有限倍率若进入计算，`feed *= feedOverride`
    // 会把 inf / NaN 灌进中间量 ⇒ 再乘一次、再除一次，错的还是错，但**错得
    // 看不出来源**。放在最前面，NaN 就是"倍率非有限"这一个事实的直接表达。
    //
    // 判据在"参与切削"判据**之前**：倍率是**入参**，它非有限与否与本 Move
    // 是否参与切削无关 ⇒ 非有限时**一律**返回 NaN，不返回"本 Move 不切削 ⇒ 0"。
    // 理由：0 与 NaN 在下游的**可区分性**不同——"不切削所以是 0"是一个可解释
    // 的数，"倍率坏了所以是 0"不是。
    if (!std::isfinite(feedOverride)) {
        if (capped != nullptr) {
            *capped = 0;  // 出参仍被清零（不留调用方的旧值）
        }
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_EffectiveFeed: feedOverride 非有限（NaN/±Inf）"
                      " ⇒ 返回 NaN（工时显式失真）；请改用 "
                      "XnSimTime_EffectiveFeedEx 以取得状态码");
        return sNaN();
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本内核读 `tool->dia`（恒线速段的进给
       反算 `f_rpm = π·D·n/1000`）⇒ 非有限时 `tool->dia > 0.0` 恒 false ⇒
       **恒线速封顶判据被静默跳过**（退化为名义进给 ⇒ 该段工时被系统性低估）。
       旧入口**没有错误码通道**（返回 `double`）⇒ 沿 D-89 ③ 的既定口径
       "非有限 ⇒ 返回 NaN"处理：NaN 是唯一能让"不知道"显式传出去的载体
       （不夹 1.0 = 掩盖问题；不夹 0.0 = 机床不动）。
       ⚠️ **判据与错误码一字不动**（D-102 ①）：`reportToolDia` 只控制**诊断的
       发出**，不控制判据 ⇒ 非有限时**照样返回 NaN**。 */
    if (tool != nullptr && !std::isfinite(tool->dia)) {
        if (capped != nullptr) {
            *capped = 0;  // 出参仍被清零（不留调用方的旧值）
        }
        if (reportToolDia) {
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: tool->dia 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；请改用 "
                          "XnSimTime_EffectiveFeedEx 以取得状态码");
        }
        return sNaN();
    }
    /* **第三类浮点入参（D-94）·Move 载荷侧**（W70）：`mv->feed` / `mv->rpm` /
       `mv->rpmMax` 是**刀路 IR 的载荷**（本层只读、不拥有）⇒ 浮点藏在签名
       之外 ⇒ 非有限时的后果与 `tool->dia` **同一类**：
         · `mv->feed = +Inf` ⇒ 旧行为返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被
           静默算成 0**（D-89 ③ 要消灭的那个错数）；`NaN` ⇒ `fNom <= 0.0` 恒假
           ⇒ 进给为 NaN ⇒ 下游 `feed > kTimeEps` 恒假 ⇒ 该段**不参与切削**；
         · `mv->rpm` / `mv->rpmMax` 非有限 ⇒ 恒线速封顶判据被**静默跳过**
           （`n > cap` / `cap > 0.0` 恒假）⇒ 实际进给退化为名义进给 ⇒ 该段
           工时被**系统性低估**。
       旧入口**没有错误码通道**（返回 `double`）⇒ 沿 D-89 ③ 的既定口径
       "非有限 ⇒ 返回 NaN"处理：NaN 是唯一能让"不知道"显式传出去的载体
       （不夹 1.0 = 掩盖问题；不夹 0.0 = 机床不动）。
       ⚠️ 判据**追加在既有守卫之后**（D-102 ①：既有守卫的判据与错误码不动）
       ⇒ 同一 Move 若同时带坏倍率与坏载荷，报出来的仍是**倍率**那条诊断。
       ⚠️ **Move 载荷侧是逐 Move 的事实**（与刀具侧不同）⇒ 诊断**逐 Move 发**
       是对的，不上提。 */
    if (mv != nullptr) {
        if (!std::isfinite(mv->feed)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->feed 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（工时显式失真）；请改用 "
                          "XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
        if (!std::isfinite(mv->rpm)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->rpm 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；"
                          "请改用 XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
        if (!std::isfinite(mv->rpmMax)) {
            if (capped != nullptr) {
                *capped = 0;  // 出参仍被清零（不留调用方的旧值）
            }
            XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                          "XnSimTime_EffectiveFeed: mv->rpmMax 非有限（NaN/±Inf）"
                          " ⇒ 返回 NaN（恒线速封顶判据失效，工时显式失真）；"
                          "请改用 XnSimTime_EffectiveFeedEx 以取得状态码");
            return sNaN();
        }
    }
    return sEffectiveFeed(mv, tool, spindle, feedOverride, capped);
}

}  // namespace

/**
 * @brief 反算一条 Move 的**实际进给**（恒线速封顶后的真实值）。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @return 实际进给（mm/min）；该 Move 不参与切削时返回 0。
 * @note **恒线速段必须按实际转速反算**（10 篇 §6）：
 *
 *        ```
 *        f_nom = mv->feed
 *        若 speedMode == XN_SPEED_SURFACE:
 *            cap  = min(mv->rpmMax, spindle->rpmMax)   （仅取 > 0 者）
 *            n    = min(mv->rpm, cap)
 *            f_rpm = π * D * n / 1000      （D = 刀具直径 mm，n = rpm）
 *            f     = min(f_nom, f_rpm)
 *        否则:
 *            f = f_nom
 *        f *= feedOverride
 *        ```
 *
 *        `capped` 置位 ⟺ **恒线速封顶把进给压低**（即 `f_rpm < f_nom`）。
 *        **进给倍率不参与该判定**——倍率缩小与"封顶"是两件事，混在一起会让
 *        `nSpeedCapped` 谎报"因主轴封顶降速"（口径说明见本文件头缺口 ①）。
 * @note `mv->rpm <= 0` 时无转速信息可反算，退化为名义进给且 `capped` 不置位；
 *       无刀具（`tool == nullptr`）时无刀径可反算，同样退化为名义进给。
 * @note 参与切削的 Move 口径：FEED / ARC / HELIX / TROCHOID / LEAD_IN /
 *       LEAD_OUT / DRILL；RAPID / DWELL / ARC_MORPH 返回 0。
 * @note **进给倍率必须有限**（D-89 ③）：`feedOverride` 为 NaN / ±Inf 时本入口
 *       **返回 NaN**（并发一条诊断），**不**夹成 1.0、**不**夹成 0.0——夹 1.0
 *       是**掩盖**问题，夹 0.0 是"零进给 = 机床不动"，风险不低于 NaN，两者均
 *       已被 D-89 ③ 明文否决。判据在**任何计算之前**、且在"是否参与切削"
 *       判据**之前**（倍率是入参，它坏不坏与本 Move 是否切削无关）。
 * @note 本入口**没有错误码通道**（返回类型是 `double`）⇒ 需要状态码的调用方
 *       请用 `XnSimTime_EffectiveFeedEx`（只追加，不破 ABI）。
 * @note **本入口逐次发刀具侧诊断**（`tool->dia` 非有限 ⇒ 一条）：它没有状态码
 *       通道，诊断是它唯一的报告出口。`XnSimTime_Compute` 则把**刀具侧**判据
 *       **上提到调用级**（**每次调用一条**）——`tool` 是每次调用一个的入参，
 *       逐 Move 发会把诊断环形缓冲冲掉（W74 裁决 ③）。两处的**判据与后果
 *       完全相同**（非有限 ⇒ 实际进给 NaN）。
 */
double XnSimTime_EffectiveFeed(const XnMove* mv, const XnTool* tool,
                               const XnSpindle* spindle, double feedOverride,
                               int32_t* capped)
{
    // 与 `Compute` **共用同一条**受守卫内核（`sEffectiveFeedGuarded`）⇒ 对**合法**
    // 入参两者的返回值**逐位相同**是**结构性**的，不是"两份实现互相对照"。
    // 本入口传 `reportToolDia = true`：它**没有状态码通道**，诊断是它唯一的
    // 报告出口 ⇒ **逐次发声**（`Compute` 在调用级发那一条，见 W74 裁决 ③）。
    return sEffectiveFeedGuarded(mv, tool, spindle, feedOverride, capped, true);
}

/**
 * @brief 反算一条 Move 的**实际进给**——**可报错**版本（`XnStatus` 通道）。[STABLE]
 * @param[in]  mv           Move（只读）。
 * @param[in]  tool         刀具（可空 = 无刀具信息，按名义进给处理）。
 * @param[in]  spindle      主轴参数（可空 = 无封顶约束）。
 * @param[in]  feedOverride 进给倍率（0 = 不额外缩放；**必须有限**）。
 * @param[out] capped       接收"是否因封顶而降速"标志（可空）。
 * @param[out] out          接收实际进给（mm/min；该 Move 不参与切削时为 0）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为空，或 `feedOverride` 非有限。
 * @note **与 `XnSimTime_EffectiveFeed` 同源**：两者走**同一条**计算路径 ⇒ 对
 *        **合法**入参，`*out` 与旧入口的返回值**逐位相同**（不是"约定相同"，
 *        是**同一条代码**的两次执行）。
 * @note **失败不改写调用方出参**：`out` 为空或倍率非有限时，`*out` 与
 *        `*capped` **一个字节都不动** ⇒ 调用方可区分"算出来的 0"与"没算出来"。
 * @note **本入口不重复发诊断**：状态码**就是**报告（旧入口无状态码通道，
 *        才必须靠诊断发声）⇒ 同一件事只在一条通道上出现一次。
 * @note 旧入口的语义**不变**：本入口是**只追加**的补充（不破 ABI，见 D-38），
 *        旧入口的返回值口径、倍率语义（`<= 0` = 不覆盖）一字未改。
 */
XnStatus XnSimTime_EffectiveFeedEx(const XnMove* mv, const XnTool* tool,
                                   const XnSpindle* spindle, double feedOverride,
                                   int32_t* capped, double* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;  // 无处交付 ⇒ 失败；不改写任何出参
    }
    if (!std::isfinite(feedOverride)) {
        return XN_BAD_PARAM;  // 失败路径不改写调用方出参（out 与 capped 均不动）
    }
    /* **第三类浮点入参（D-94）·刀具侧**：本入口读 `tool->dia`（恒线速段的进给
       反算 `f_rpm = π·D·n/1000`）⇒ 非有限一律 `XN_BAD_PARAM`（不夹值、不换
       缺省、不静默忽略）。危害：非有限刀径使 `tool->dia > 0.0` 恒 false ⇒
       **恒线速封顶判据被静默跳过** ⇒ 实际进给退化为名义进给 ⇒ 该段工时被
       系统性低估。校验置于**任何落笔之前** ⇒ 失败时 `*out` 与 `*capped`
       **逐字节未改写**。 */
    if (tool != nullptr && !std::isfinite(tool->dia)) {
        return XN_BAD_PARAM;
    }
    /* **第三类浮点入参（D-94）·Move 载荷侧**（W70）：`mv->feed` / `mv->rpm` /
       `mv->rpmMax` 非有限一律 `XN_BAD_PARAM`（不夹值、不换缺省、不静默忽略）。
       危害：非有限进给使 `fNom <= 0.0` 恒假 ⇒ 进给为 inf / NaN ⇒ `段长/inf = 0`
       ⇒ **工时被静默算成 0**；非有限转速使恒线速封顶判据被**静默跳过** ⇒
       实际进给退化为名义进给 ⇒ 该段工时被**系统性低估**。校验置于**任何落笔
       之前** ⇒ 失败时 `*out` 与 `*capped` **逐字节未改写**。
       ⚠️ `mv == nullptr` **不拒**（旧入口对它的语义是"无 Move ⇒ 无进给 ⇒ 0"，
       本入口**平移**该语义，见下方 @note）。 */
    if (mv != nullptr) {
        if (!std::isfinite(mv->feed) || !std::isfinite(mv->rpm) ||
            !std::isfinite(mv->rpmMax)) {
            return XN_BAD_PARAM;
        }
    }
    *out = sEffectiveFeed(mv, tool, spindle, feedOverride, capped);
    return XN_OK;
}

/**
 * @brief 汇总一条刀路的工时链。[STABLE]
 * @param[in]  part 所属分区号（用于校验 `opts` 内句柄的分区归属）。
 * @param[in]  opts  选项（`structSize` 必须为 `sizeof(XnSimTimeOpts)`；可空 = 全部默认）。
 * @param[in]  tp   刀路（只读）。
 * @param[out] out  接收工时分解（`structSize` 必须为 `sizeof(XnSimTimeBreakdown)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_WRONG_PARTITION `opts` 内的机床 / 刀具句柄不属本分区。
 * @retval XN_STALE_HANDLE `opts` 内的机床 / 刀具句柄悬空。
 * @note **工时链的六段**：① 切削 = Σ(段长 / 实际进给)，其中空切单列；② 换刀 =
 *       `toolChangeSec` × 换刀次数（ATC）；③ 定向 = `orientSec` × 定向次数
 *       （机床 `spindle.orientable` 非 0 时定向次数 = 换刀次数）；④ 快移 =
 *       Σ(段长 / 快移速率)；⑤ 定位稳定 = `settleTimeMs` × 定位事件数
 *       （取自 `XnMachine.settleTimeMs`）；⑥ 合计 = ①+②+③+④+⑤。
 * @note **定位事件的来源**由 `settleOnRapid` / `settleOnLead` / `settleOnToolChange`
 *       三个开关分别控制（快移后 / LEAD 段后 / 换刀后），事件数落在
 *       `nSettleEvents`；机床无 `settleTimeMs`（或无机床）时该段工时为 0，
 *       **事件数仍如实给出**——不得读成"没有稳定事件"。
 * @note **换刀与定向时间是选项而非机床字段**：缺省为 0（**不计**），此时
 *       `nToolChanges` 仍如实给出次数，报告据此显示"换刀 N 次，换刀时间未计入"。
 * @note **快移速率的缺省取法**：`opts->rapidRateMmPerMin` 为 0 时，由机床
 *       `limit.rapidMax` 的**各线性轴最小值**推导（旋转轴单位为度/分，不参与）。
 *       取最小值是**保守**的：快移是多轴联动的合成速度，按最慢轴估只会让工时
 *       偏高，不会偏低。
 * @note **空切判别**由 `opts->airCut` 回调提供（权威在材料模块）；回调为空时
 *       **不区分**空切（全部计入切削段），**不报错**。
 * @note **检出问题 ≠ 执行失败**：本入口不产生任何问题分类，空切只是工时链的
 *       一个分段，**不**返回 `XN_SIM_FAULT`。
 * @note **进给倍率非有限 ⇒ 工时显式失真**（D-89 ③）：归一后的倍率（含被采纳
 *       的机床 `feedOverride`）非有限时，切削段的实际进给**未知** ⇒ 该段工时
 *       按 **NaN** 计入 ⇒ `cutTimeSec` / `totalTimeSec` / `minActualFeed` /
 *       `avgActualFeed` 皆为 NaN ⇒ **这份工时不可用于报价**。**不得**把 NaN
 *       夹回 0（那是"静默低估"，D-89 ③ 要消灭的错数）或 1.0（那是"掩盖问题"），
 *       两种做法均已被否决。快移 / 换刀 / 定向 / 稳定四段与倍率无关，仍**如实
 *       给出**；`cutLength` 等**长度**量也仍如实给出（长度是已知量）。
 * @note 本入口**不因倍率非有限而报错**（而把 NaN 传播出去）：报错会把快移 /
 *       换刀 / 稳定这些**仍可算**的段一并丢掉；NaN 总工时已经足够醒目
 *       （"这份工时不可用"），且另有**一条诊断**指明原因。
 */
XnStatus XnSimTime_Compute(int32_t part, const XnSimTimeOpts* opts,
                           const XnToolpath* tp, XnSimTimeBreakdown* out)
{
    if (tp == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnSimTimeBreakdown))) {
        return XN_BAD_PARAM;
    }

    // ── 选项归一（可空 = 全部默认）─────────────────────────────────────────
    XnSimTimeOpts o = {};
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnSimTimeOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        o.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        o.settleOnRapid = 1;        // 默认：快移后计一次定位稳定
        o.settleOnLead = 1;         // 默认：进退刀后计一次定位稳定
        o.settleOnToolChange = 0;   // 默认：换刀后不计
        o.countDrillAsCut = 1;      // 默认：钻孔段计入切削时间
        o.pad0 = 0;
        o.toolChangeSec = 0.0;
        o.orientSec = 0.0;
        o.rapidRateMmPerMin = 0.0;
        o.feedOverride = 0.0;
        o.rapidOverride = 0.0;
        o.mach = XN_HANDLE_NULL;
        o.tool = XN_HANDLE_NULL;
        o.airCut = nullptr;
        o.airCutCtx = nullptr;
    }
    if (o.mach != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.mach) != part) {
        return XN_WRONG_PARTITION;
    }
    if (o.tool != XN_HANDLE_NULL && XN_HANDLE_PARTITION(o.tool) != part) {
        return XN_WRONG_PARTITION;
    }

    // ── 实体读取（机床 / 刀具）：句柄悬空如实上报 ─────────────────────────
    XnMachine mach = {};
    const XnMachine* machPtr = nullptr;
    if (o.mach != XN_HANDLE_NULL) {
        const XnStatus st = XnMachine_Ask(o.mach, &mach);
        if (st != XN_OK) {
            return st;
        }
        machPtr = &mach;
    }
    XnTool tool = {};
    const XnTool* toolPtr = nullptr;
    if (o.tool != XN_HANDLE_NULL) {
        const XnStatus st = XnTool_Ask(o.tool, &tool);
        if (st != XN_OK) {
            return st;
        }
        toolPtr = &tool;
    }

    // ── 倍率与速率归一（口径歧义见本文件头缺口 ②）─────────────────────────
    double feedOverride = o.feedOverride;
    if (feedOverride <= 0.0 && machPtr != nullptr && machPtr->feedOverride > 0.0) {
        feedOverride = machPtr->feedOverride;
    }
    if (feedOverride <= 0.0) {
        feedOverride = 1.0;
    }
    // ── 倍率有限性判据（D-89 ③）：非有限 ⇒ 切削工时**未知** ⇒ 显式传播 NaN ──
    //
    // 判据放在**归一之后**：归一会采纳机床的 `feedOverride`（缺口 ②），那也是
    // 一个倍率 ⇒ 同样要判。只发**一条**诊断：倍率是**全局**入参，逐 Move 发
    // 会把诊断环形缓冲（`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
    const bool feedUnknown = !std::isfinite(feedOverride);
    if (feedUnknown) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: feedOverride 非有限（NaN/±Inf）⇒ 切削段"
                      "工时未知（总工时显式失真为 NaN，不可用于报价）");
    }
    double rapidOverride = o.rapidOverride;
    if (rapidOverride <= 0.0 && machPtr != nullptr && machPtr->rapidOverride > 0.0) {
        rapidOverride = machPtr->rapidOverride;
    }
    if (rapidOverride <= 0.0) {
        rapidOverride = 1.0;
    }
    double rapidRate = o.rapidRateMmPerMin;
    if (rapidRate <= 0.0) {
        rapidRate = sRapidRate(machPtr);
    }
    /* ── **W70：其余三项全局浮点入参的有限性判据**（口径与上面同源）─────────
       判据放在**归一之后**：归一会采纳机床的 `rapidOverride` 与
       `limit.rapidMax`（那些也是倍率 / 速率）⇒ 同样要判。逐项**各发一条
       诊断**：倍率 / 速率是**全局**入参，逐 Move 发会把诊断环形缓冲
       （`XN_DIAG_MAX_RECORDS`）冲掉，真正的告警反被挤掉。
         · `rapidOverride` 非有限 ⇒ 快移倍率未知 ⇒ **快移工时未知** ⇒ 显式
           NaN（`+Inf` 时 `len/inf = 0` ⇒ **快移工时被静默算成 0**；`NaN` 时
           `rapidRate > kTimeEps` 恒假 ⇒ 整段快移工时**静默漏算**）；
         · `rapidRateMmPerMin` 非有限 ⇒ 快移速率未知 ⇒ 同上；
         · `toolChangeSec` / `orientSec` 非有限 ⇒ 换刀 / 定向工时未知 ⇒ 显式
           NaN（`+Inf` 时该段工时为 `+Inf` ⇒ **总工时为无穷大**；`NaN` 时该段
           被 IEEE 运算**静默染成** NaN ⇒ 调用方**分辨不出是哪一项坏了**）。
       ⚠️ **不夹 0、不夹 1.0**（D-89 ③ 已明文否决）：`0` 是"静默低估"，
       `1.0` 是"掩盖问题"。本入口**不因非有限而报错**（报错会把仍可算的段
       一并丢掉）⇒ 以 NaN 传播 + 一条诊断报告。 */
    const bool rapidOverrideUnknown = !std::isfinite(rapidOverride);
    if (rapidOverrideUnknown) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: rapidOverride 非有限（NaN/±Inf）⇒ 快移"
                      "倍率未知（快移工时显式失真为 NaN，总工时不可用于报价）");
    }
    const bool rapidRateUnknown = !std::isfinite(rapidRate);
    if (rapidRateUnknown) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: rapidRateMmPerMin 非有限（NaN/±Inf）⇒ "
                      "快移速率未知（快移工时显式失真为 NaN，总工时不可用于报价）");
    }
    const bool toolChgUnknown = !std::isfinite(o.toolChangeSec);
    if (toolChgUnknown) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: toolChangeSec 非有限（NaN/±Inf）⇒ 换刀"
                      "工时未知（总工时显式失真为 NaN，不可用于报价）");
    }
    const bool orientUnknown = !std::isfinite(o.orientSec);
    if (orientUnknown) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: orientSec 非有限（NaN/±Inf）⇒ 定向工时"
                      "未知（总工时显式失真为 NaN，不可用于报价）");
    }
    /* ── **刀具侧**非有限判据：诊断**在调用级发一条**（W74 裁决 ③）────────────
       `tool` 是**每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取一次），
       **不是逐 Move 的** ⇒ 诊断**每次调用一条**，**不是逐 Move 一条**。
       理由：一条刀路上百万条 Move ⇒ 逐 Move 发会把诊断环形缓冲
       （`XN_DIAG_MAX_RECORDS`）**冲掉** ⇒ 真正的告警被挤掉 ⇒ **诊断通道整体
       失效**（比多发几条诊断坏得多）。口径与 W70 对全局入参定的「**全局入参
       ⇒ 一条诊断**」**一致**（倍率 / 速率 / 时间是全局入参，刀具也是）。
       ⚠️ **判据与错误码一字不动**（D-102 ①）：非有限 ⇒ **同一后果**（逐 Move
       的实际进给仍为 NaN ⇒ 该段工时仍显式失真为 NaN）；改的只是**诊断的发出
       频率**。本层只读 `tool->dia`（`XnTool` 的其余 13 个 `double` 本层
       **不读** ⇒ 不拒，不误拒）。 */
    if (toolPtr != nullptr && !std::isfinite(toolPtr->dia)) {
        XnDiag_Record(XN_DIAG_ERROR, XN_BAD_PARAM,
                      "XnSimTime_Compute: tool->dia 非有限（NaN/±Inf）⇒ 恒线速封顶"
                      "判据失效（工时显式失真为 NaN，总工时不可用于报价）；"
                      "**每次调用一条**诊断（刀具侧是每次调用一个的入参）");
    }
    const bool rapidUnknown = rapidOverrideUnknown || rapidRateUnknown;
    if (rapidRate > 0.0) {
        rapidRate *= rapidOverride;
    }
    double settleSec = 0.0;
    if (machPtr != nullptr && machPtr->settleTimeMs > 0) {
        settleSec = static_cast<double>(machPtr->settleTimeMs) / 1000.0;
    }

    // ── 逐 Move 推进（遍历按序号升序，结果与并行度无关，见 P6）────────────
    const int32_t nMoves = XnToolpath_Count(tp);
    const XnSpindle* spindlePtr = (machPtr != nullptr) ? &machPtr->spindle : nullptr;
    int32_t nCutMoves = 0;
    int32_t nRapidMoves = 0;
    int32_t nDrillMoves = 0;
    int32_t nToolChanges = 0;
    int32_t nSettleEvents = 0;
    int32_t nAirCutMoves = 0;
    int32_t nSpeedCapped = 0;
    int32_t nTopAir = 0;
    double cutLength = 0.0;
    double rapidLength = 0.0;
    double cutTimeSec = 0.0;
    double airCutTimeSec = 0.0;
    double materialCutTimeSec = 0.0;
    double rapidTimeSec = 0.0;
    double minActualFeed = 0.0;
    bool hasFeedSample = false;
    bool feedSampleUnknown = false;  // 出现过非有限有效进给 ⇒ 进给统计量未知
    double feedWeighted = 0.0;  // Σ(长度 × 实际进给)
    double feedLength = 0.0;    // Σ(长度)
    const XnMove* prev = nullptr;
    int32_t prevTool = 0;
    XnSimTimeIssue topAir[XN_SIM_TIME_TOP_AIR_MAX] = {};

    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus stMv = XnToolpath_At(tp, i, &mv);
        if (stMv != XN_OK || mv == nullptr) {
            return (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
        }
        const double len = sSegmentLength(prev, mv);
        const bool drill = (sEnumRaw(mv->kind) == XN_MOVE_DRILL);   // **按位取值**
        const bool cutMove = drill ? (o.countDrillAsCut != 0) : sIsCutKind(mv->kind);

        // ── Move 分类计数 ──────────────────────────────────────────────────
        if (sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**（不读枚举值）
            nRapidMoves += 1;
            rapidLength += len;
        } else if (drill) {
            nDrillMoves += 1;
            if (cutMove) {
                nCutMoves += 1;
                cutLength += len;
            }
        } else if (cutMove) {
            nCutMoves += 1;
            cutLength += len;
        }

        // ── 切削工时（含空切分列）──────────────────────────────────────────
        if (cutMove) {
            int32_t capped = 0;
            // 刀具侧诊断**已在调用级发那一条**（W74 裁决 ③）⇒ 逐 Move 调用
            // **关闭**刀具侧诊断（`reportToolDia = false`），避免把诊断环形
            // 缓冲冲掉。**判据与后果一字不动**：非有限刀径仍使本 Move 的实际
            // 进给为 NaN ⇒ 该段工时仍显式失真。
            const double feed = feedUnknown
                ? sNaN()
                : sEffectiveFeedGuarded(mv, toolPtr, spindlePtr, feedOverride, &capped,
                                         false);
            if (capped != 0) {
                nSpeedCapped += 1;
            }
            if (!std::isfinite(feed)) {
                // ── 有效进给**非有限** ⇒ 该段工时**未知** ⇒ 显式传播 NaN ─────
                // 不得夹 0：`len/inf = 0` 正是 D-89 ③ 要消灭的那个错数（工时
                // 被静默算成 0 ⇒ 进报价与排程 ⇒ 到车间才结算）。也不得夹 1.0
                // 或换缺省：那会**掩盖**"倍率坏了"这个事实（D-89 ③ 明文否决）。
                // 段长为 0 的 Move 不贡献工时 ⇒ 不传播（无时间可算）。
                feedSampleUnknown = true;
                if (len > kLenEps) {
                    const double segTime = sNaN();
                    cutTimeSec += segTime;
                    const bool air = (o.airCut != nullptr) &&
                                     (o.airCut(o.airCutCtx, i) != 0);
                    if (air) {
                        airCutTimeSec += segTime;
                        nAirCutMoves += 1;
                    } else {
                        materialCutTimeSec += segTime;
                    }
                }
            } else if (feed > kTimeEps) {
                if (!hasFeedSample || feed < minActualFeed) {
                    minActualFeed = feed;
                }
                hasFeedSample = true;
                feedWeighted += len * feed;
                feedLength += len;
                if (len > kLenEps) {
                    const double segTime = len / feed * kMinToSec;  // mm/(mm/min) → s
                    cutTimeSec += segTime;
                    const bool air = (o.airCut != nullptr) &&
                                     (o.airCut(o.airCutCtx, i) != 0);
                    if (air) {
                        airCutTimeSec += segTime;
                        nAirCutMoves += 1;
                        XnSimTimeIssue rec = {};
                        rec.structSize = static_cast<int32_t>(sizeof(XnSimTimeIssue));
                        rec.seg = XN_TIMESEG_AIRCUT;
                        rec.moveIndex = i;
                        rec.pad0 = 0;
                        rec.pt = mv->pt;
                        rec.magnitude = len;  // 该段长度（mm）
                        sInsertTopAir(topAir, &nTopAir, rec);
                    } else {
                        materialCutTimeSec += segTime;
                    }
                }
            }
        } else if (sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**（不读枚举值）
            if (len > kLenEps) {
                if (rapidUnknown) {
                    // ── 快移倍率 / 速率**未知** ⇒ 该段快移工时**未知** ⇒ 显式
                    // NaN（**不得**夹 0：`len/inf = 0` 正是 D-89 ③ 要消灭的
                    // 那个错数——一个"看起来合理"的 0 会进报价与排程）。
                    rapidTimeSec += sNaN();
                } else if (rapidRate > kTimeEps) {
                    rapidTimeSec += len / rapidRate * kMinToSec;
                }
            }
        }

        // ── 换刀事件（刀号变化即换刀；刀号 0 = 不换刀）────────────────────
        bool toolChanged = false;
        if (mv->tool != 0 && mv->tool != prevTool) {
            nToolChanges += 1;
            toolChanged = true;
        }
        if (mv->tool != 0) {
            prevTool = mv->tool;
        }

        // ── 定位稳定事件（快移后 / 进退刀后 / 换刀后，各由开关控制）────────
        if (o.settleOnRapid != 0 && sEnumRaw(mv->kind) == XN_MOVE_RAPID) {   // **按位取值**
            nSettleEvents += 1;
        }
        if (o.settleOnLead != 0 &&
            (sEnumRaw(mv->kind) == XN_MOVE_LEAD_IN ||    // **按位取值**（不读枚举值）
             sEnumRaw(mv->kind) == XN_MOVE_LEAD_OUT)) {
            nSettleEvents += 1;
        }
        if (o.settleOnToolChange != 0 && toolChanged) {
            nSettleEvents += 1;
        }

        prev = mv;
    }

    // ── 换刀 / 定向 / 定位稳定三段 ────────────────────────────────────────
    // 非有限的 `toolChangeSec` / `orientSec` ⇒ 该段工时**未知** ⇒ 显式 NaN
    // （不夹 0、不夹 1.0；理由见上面的判据块）。
    // ⚠️ 计数为 0 时该段本无贡献，本实现**仍给 NaN** ⇒ 换来一条**可判别的
    //    不变式**：「**任一**非有限的全局入参 ⇒ 总工时恒为 NaN」⇒ 调用方
    //    一眼可辨"这份工时不可用"，不必逐项追问是哪一项坏了。
    const double toolChangeTimeSec = toolChgUnknown
        ? sNaN()
        : o.toolChangeSec * static_cast<double>(nToolChanges);
    int32_t nOrientEvents = 0;
    if (machPtr != nullptr && machPtr->spindle.orientable != 0) {
        nOrientEvents = nToolChanges;  // 可定向机床：每次换刀都要定向
    }
    const double orientTimeSec = orientUnknown
        ? sNaN()
        : o.orientSec * static_cast<double>(nOrientEvents);
    const double settleTimeSec = settleSec * static_cast<double>(nSettleEvents);
    const double totalTimeSec = cutTimeSec + toolChangeTimeSec + orientTimeSec +
                                rapidTimeSec + settleTimeSec;
    const double avgActualFeed = (feedLength > kLenEps) ? (feedWeighted / feedLength) : 0.0;

    // ── 写回（成功路径一次性写全；失败路径不改写调用方出参）──────────────
    out->fault = XN_SIM_OK;
    out->nMoves = nMoves;
    out->nCutMoves = nCutMoves;
    out->nRapidMoves = nRapidMoves;
    out->nDrillMoves = nDrillMoves;
    out->nToolChanges = nToolChanges;
    out->nOrientEvents = nOrientEvents;
    out->nSettleEvents = nSettleEvents;
    out->nAirCutMoves = nAirCutMoves;
    out->nSpeedCapped = nSpeedCapped;
    out->nTopAirCut = nTopAir;
    out->cutLength = cutLength;
    out->rapidLength = rapidLength;
    out->cutTimeSec = cutTimeSec;
    out->airCutTimeSec = airCutTimeSec;
    out->materialCutTimeSec = materialCutTimeSec;
    out->rapidTimeSec = rapidTimeSec;
    out->toolChangeTimeSec = toolChangeTimeSec;
    out->orientTimeSec = orientTimeSec;
    out->settleTimeSec = settleTimeSec;
    out->totalTimeSec = totalTimeSec;
    out->minActualFeed = feedSampleUnknown ? sNaN()
                                            : (hasFeedSample ? minActualFeed : 0.0);
    out->avgActualFeed = feedSampleUnknown ? sNaN() : avgActualFeed;
    for (int32_t i = 0; i < nTopAir; ++i) {
        out->topAirCut[i] = topAir[i];
    }
    for (int32_t i = nTopAir; i < XN_SIM_TIME_TOP_AIR_MAX; ++i) {
        out->topAirCut[i] = XnSimTimeIssue();
    }
    return XN_OK;
}
