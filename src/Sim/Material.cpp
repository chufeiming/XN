/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Material.cpp
 *  模块:   sim（L9 仿真与验证） / material（材料模型与去除量核算）
 *  职责:   切削 / 空切分列统计、去除量与利用率核算、刀具寿命消耗估算、空切段清单
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **空切与切削是两类问题，绝不可合并成一个数字**（`Material.h` 的定位）。
 *      空切不浪费材料（根本没切掉东西），但**浪费工时**——刀具在空气中走完全程。
 *      两者混报时，材料利用率看起来正常而工时成本被低估，报价就错了。
 *
 *      **本层就地模拟"高度场推进"，但不写残料模型**：入参 `stock` 是**只读**的
 *      （L5 拥有残料数据，见 `Sim/Remove.h` 的边界约定）⇒ 本层在**本地**维护
 *      一份"有效顶面"场（`effTop`）推进判读：某列的材料一旦被本刀路切掉，本地
 *      顶面即下降，后续 Move 看到的是**切过之后**的料高。于是：① 同一列的材料
 *      **只被计一次**（顶面单调下降，天然无重复计数）；② 每个 Move 的"切到料 /
 *      空切"判据与它自己的去除量**同源**——不会出现"判为空切却算了它的去除量"
 *      这种自相矛盾的账。
 *
 *      **网格体素是本层的授权精度**：10 篇 §2 把"残料体积 / 材料利用率 / 工时"
 *      判给"网格体素"（统计量对离散误差不敏感）；B-Rep 精确那一半留给
 *      `Sim/Remove.h` 的残差轮廓。故本层用残料模型**自身的**网格（`cellXY`）
 *      推进，**不另立分辨率**——残料模型的分辨率就是本层的精度下限。
 *
 *      **刀具半径含磨损带**：扫掠半径取 `dia/2 + wearR`。磨损后的实际刃口比
 *      名义刀径大，判空切时不计磨损会把"贴着旧刀走的那一刀"误判成切削。
 *
 *      **刀具寿命是估算，不是测量**：`toolLifePct` = 实际材料去除率与刀具额定去除率
 *      之比，乘磨损系数与材料加工性系数。两个系数由调用方给定——**工艺知识库属 L11，
 *      本层只消费不裁决**。刀具未登记额定上限（`maxVc` / `maxFz` / 刃数）时本项**不可
 *      估算**，此时 `toolLifeValid` 为 0，调用方**不得**把 `toolLifePct` 读成"刀具未磨损"。
 *
 *      **分区校验（rev2，2026-10-20，W46）**：本层入口的 `part` **不是废参数**——它是
 *      "本入口属于哪个分区"的声明。实现按 `XN/Core/Thread.h` 冻结的**跨区引用唯一拦截
 *      点**（`XnThread_CheckPartition`）把它与**当前线程绑定的分区**比对：一致 ⇒ 放行；
 *      **不一致 ⇒ `XN_WRONG_PARTITION`**（真实病因是**调用方的分区用错了**，与 D-58
 *      策略引用、D-69 刀具引用同族）。**未绑定分区时不报**跨区：无分区上下文 ⇒ 不存在
 *      跨区串用的事实，报"跨区"是假断言。
 *
 *      **宿主递入的非有限浮点一律拒绝**（D-94 第三类浮点入参，W90）：`tool` /
 *      `mv` / `stock` / `opts` 都是**宿主递入的结构体指针** ⇒ 浮点藏在签名
 *      之外 ⇒ `NaN` 与任何值的比较**恒为假** ⇒ 它能穿过 `dia <= 0.0` /
 *      `maxVc > 0.0` 这类判据 ⇒ 判据**静默失效**（不是"值不准"）。最重的
 *      后果是**野指针写**：`tool->dia = NaN` ⇒ `radius = NaN` ⇒ 列下标换算得
 *      `NaN` ⇒ `(int32_t)NaN` 是 **UB**（不是"取 0"）⇒ 野指针写 ⇒ **SIGSEGV**
 *      （实测改前：`SEGV in sProbeColumn /src/Sim/Material.cpp:289`）；而
 *      `maxVc = NaN` ⇒ 寿命判据恒假 ⇒ **刀具寿命被静默清零**（D-98：漏报 =
 *      过切）。处置：非有限 ⇒ **`XN_BAD_PARAM`**，**置于任何落笔之前** ⇒ 失败时
 *      出参**逐字节未改写**；**绝不夹值**（夹成 0 / 1.0 = 掩盖问题）。**既有判据
 *      与错误码一字不动**（D-102 ①）⇒ 只**新增**有限性判据；**不读 ⇒ 不判**。⚠️
 *      `XnStockQuery_Info` **不复检** `model->bbMin` 的有限性（W82 只护了另外五个
 *      读入口）⇒ 本层**自行**守卫该可写字段（待裁：给 `Info` 补 `@retval`）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **额定去除率的公式未在冻结头写死**：`Material.h` 只说"由实际材料
 *         去除率与刀具额定去除率之比"，未给额定去除率怎么算。本实现取工程
 *         通式 `Q = 1000·maxVc·maxFz·fluteZ`（mm³/min：线速度 × 单齿进给 ×
 *         刃数），并在文件头登记。待裁：把该公式写进冻结头，否则不同实现
 *         给出的 `toolLifePct` 不可比。
 *      ② **`mrr` 的分母取"真正切到材料的时间"**：`cutTimeSec` 在本层与
 *         `airTimeSec` 是**互斥**的两列（与工时链模块的"切削含空切"口径
 *         **不同**，勿混用），故 MRR 取 `cutVolume / cutTimeSec × 60`。把空切
 *         时间计入分母会低估去除率，进而低估刀具寿命消耗——那正是"空切浪费
 *         工时"最该被看见的地方被抹平。
 *      ③ **入参残料是"本刀路执行前"还是"执行后"未写死**：`XnMaterialRequest` 的
 *         `stock` 字段只说"提供剩余体积"。本实现取**当前状态**口径：`stockVolume` 直取
 *         残料模型的 `residualVol`，**不**在本层就地推进残料模型（入参只读）。若调用方
 *         要"执行后"的剩余量，应在推进残料后再次调用本入口。待裁：写死口径或追加"残料
 *         状态"。
 *      ④ **残料模型不带分区标识**（rev2 收窄）：`XnStockModel` 无 `part` 字段 ⇒ "**残料
 *         模型**不属本分区"这一句**仍无法校验**。本实现**不伪造**该检查（伪造恒真的检查
 *         比不检查更坏：会让调用方以为分区已被守住），改为校验**能**校验的那一件（声明
 *         的 `part` vs **本线程绑定的分区**，`sCheckPartition`）⇒ 跨区串用被拒
 *         （`XN_WRONG_PARTITION`）。待裁：追加 `part` 字段或带句柄的残料访问面。
 *      ⑤ **扫掠体的覆盖判据是"列中心落在刀盘内"**：高度场的标准体素口径，误差量级
 *         O(周长 × 网格 / 2)（毫米量级），且**无偏**（多报与少报相抵）。残料模型的网格
 *         分辨率是本层体积精度的**下限**。
 *      ⑥ **段长辅助函数与 `Time.cpp` / `Sim.cpp` 重复**：L9 内部无共享私有头的机制（公共
 *         头冻结，私有头不在本组归属内）⇒ 三处各存一份。三者必须逐位一致；改动其一必须
 *         同步其余两处。
 *      ⑦ **材料模块拿不到机床**：请求结构无机床句柄 ⇒ 恒线速段的进给只能用 `mv->rpmMax`
 *         封顶，**没有**机床主轴上限的二次封顶。两边的切削时间会有差（差额只允许出现在
 *         "封顶"这一项上）。待裁：给 `XnMaterialRequest` 追加机床句柄以对齐口径。
 *      ⑧ **`wearR` 的负值未拒**（W90 登记，**不修**）：`wearR < 0`（**有限**）
 *         会让扫掠半径小于真实刃口 ⇒ 去除量被**少算** ⇒ 漏料。但它是**值域**
 *         判据而非有限性判据 ⇒ 按 D-102 ①（既有判据与错误码不动）本批
 *         **不新增** ⇒ 登记为待裁：给 `XnTool.wearR` 定下"非负"不变式，
 *         或在 `XnTool_Create` 侧拒负磨损。
 *
 *      **`kPi` 是死常量**（rev3 登记）：本文件的圆周率需求由 `kTwoPi`（2π）与
 *      `kRadToDeg` / `kDegToRad`（换算）覆盖 ⇒ 原 `kPi` **全文件无任何使用点**
 *      （clang `-Wunused-const-variable` 判红，gcc 默认不报）⇒ **已删**（零行为变更）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、core/thread、tool/tool、motion/toolpath、
 *           setup/setup、setup/stockquery、sim/material、sim/time
 *  导出:   XnMaterial_DefaultOpts、XnMaterial_Account、XnMaterial_AskAirRuns
 *  不变量: 切削与空切的 Move 数之和 == 参与判读的 Move 数；
 *          `cutVolume` 只统计切削（空切恒不贡献材料去除）；
 *          `utilization` == `cutVolume` / `stockTotal`；
 *          同一列的材料只被计一次（有效顶面单调下降）；遍历按 Move 序号升序
 *  线程:   partition-confined（只读刀路与残料模型；本地场随调用创建与销毁）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev7  **W173：「切削类」判据提到层内内部头
 *                    `src/Sim/CutKind.h`（**零行为变化**）**——本文件复制的
 *                    `sIsCutKind` **一份**拷贝（与 `src/Sim/Time.cpp` 的
 *                    `sIsCutKind` / `src/Sim/Sim.cpp` 的 `sIsCutting` **逐 case
 *                    相同**）收敛为**一份**实现 ⇒ 三处**不可能**再分叉（抄三份必然
 *                    分叉，分叉后"门面的工时"与"工时的工时"对不上 ⇒ 宿主拿到两个
 *                    矛盾的数，而**没有任何机制**会报出来）。
 *                    ① **case 集合与判定顺序一字未改**（白名单 = {`FEED`, `ARC`,
 *                    `HELIX`, `TROCHOID`, `LEAD_IN`, `LEAD_OUT`, `DRILL`}）⇒
 *                    **零行为变化**；**`XN_MOVE_ARC_MORPH` 仍刻意排除**（只动 axis
 *                    不动 pt ⇒ 不参与材料去除 ⇒ 空切判读不把它算进去）。
 *                    ② 本文件**本地**的 `sEnumRaw` **保留不动**（它还服务
 *                    `sHasArcFields` 的按位取值）⇒ **不扩大**改动面。
 *                    ③ 公共头（`include/` 目录）**一字未动** ⇒ **零 ABI**。
 *      2026-10-21  rev6  **W167（执行契约缺口 ⑥ / 台账 D-174 ⑥）：段长 / 弧长算法
 *                    提到层内内部头 `src/Sim/SegmentLength.h`**——本文件复制的
 *                    `sDist` / `sAzimuthDeg` / `sArcLength` / `sSegmentLength`（与
 *                    `src/Sim/Sim.cpp` / `src/Sim/Time.cpp` **逐份相同**）收敛为
 *                    **一份**实现 ⇒ 三处**不可能**再分叉；`kTwoPi` / `kRadToDeg` /
 *                    `kDegToRad` **随算法同迁**（**值的字面量一字不改** ⇒ 逐位不变）。
 *                    ⇒ 文件头 rev3 段提到的"π 需求由 `kTwoPi` 覆盖"现已改由层内内部头
 *                    提供（**历史条目不改写**）。**零行为变化**。
 *      2026-10-20  rev5  W90：补**宿主递入非有限浮点的逐点守卫**（D-94 第三类浮点
 *                    入参）：`tool->dia` / `wearR`（`sJudge`）、`tool->maxVc` /
 *                    `maxFz` / `fluteZ` 与 `opts->wearFactor` / `matFactor` /
 *                    `stockTotal`（`XnMaterial_Account`）、`stock->residualVol` /
 *                    `removedVol`、残料包围盒 `info.bbMin` / `info.cellXY`、逐 Move
 *                    的 `mv->pt`（+ 圆弧类的 `center` / `radius`）、以及**有效进给**
 *                    （源自 `mv->feed` / `rpm` / `rpmMax`）⇒ 非有限一律
 *                    **`XN_BAD_PARAM`**，**置于任何落笔之前** ⇒ 失败时出参**逐字节未
 *                    改写**。另在**列下标换算**处加**纵深防御**：换算结果非有限 ⇒
 *                    **显式拒绝**（不静默钳制）。修掉**野指针写 ⇒ SIGSEGV**
 *                    （`tool->dia = NaN`）与**刀具寿命被静默清零**（`maxVc = NaN`）
 *                    两个 P0。**判据与错误码一字不动**（D-102 ①：只新增有限性判据）
 *                    ⇒ 合法入参**逐位不变**。零 ABI。
 *      2026-10-20  rev4  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`mv->kind`
 *                    先**按位**取整数值再判（`memcpy` 只拷对象表示、不做枚举转换 ⇒
 *                    越界值不触发 UB）；`sIsCutKind` 的按值枚举形参改取 **const 引用**
 *                    ⇒ 调用点不再触发 lvalue-to-rvalue 转换。**`XnMove` 是公共结构体、
 *                    宿主可构造** ⇒ `mv->kind` 属**引擎外**值（并非引擎内部字段）⇒
 *                    按准则**必须改**。判据与错误码**一律不动**（D-102 ①）。零 ABI。
 *      2026-10-20  rev3  删死常量 `kPi`（π 需求由 `kTwoPi` 覆盖；clang 构型暴露，
 *                    gcc 不报）——零行为变更。
 *      2026-10-20  rev2  W46：`part` 兑现为**分区校验**（调用方声明的分区必须
 *                    就是本线程绑定的分区；跨区 ⇒ `XN_WRONG_PARTITION`），
 *                    不再是"读了不用"的形参
 *      2026-10-20  rev1  初版（L9 仿真实现组：材料核算 / 空切分列 / 寿命估算）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Thread.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Time.h"

/* **层内内部头**（段长 / 弧长算法的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   材料判读与门面侧（`src/Sim/Sim.cpp`）、工时侧（`src/Sim/Time.cpp`）**共用同一份**
   段长算法 ⇒ 三处**不可能**分叉（W167）。同样用**尖括号**（理由同上：路径与 CWD
   无关，且不进 lint / depscan 的引号 include 扫描）。 */
#include <Sim/SegmentLength.h>

/* **层内内部头**（「切削类」判据的**唯一**实现；**非公共头** ⇒ 不进 ABI 面）：
   材料判读与门面侧（`src/Sim/Sim.cpp`）、工时侧（`src/Sim/Time.cpp`）**共用同一份**
   切削类判据 ⇒ 三处**不可能**再分叉（W173）。同样用**尖括号**（理由同上：路径与
   CWD 无关，且不进 lint / depscan 的引号 include 扫描）。 */
#include <Sim/CutKind.h>

#include <cmath>
#include <math.h>
#include <string.h>

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnMoveKind'`）。`memcpy` 只拷**对象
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

namespace {

// ── 常量（`kTwoPi` / `kRadToDeg` / `kDegToRad` **已搬到**层内内部头
// `src/Sim/SegmentLength.h`——它们**只**服务于段长 / 弧长算法 ⇒ 随算法同迁）────
constexpr double kLenEps = 1.0e-9;                    ///< 段长判零容差（mm）
constexpr double kTimeEps = 1.0e-12;                  ///< 时间判零容差（s）
constexpr double kMinToSec = 60.0;                    ///< 分钟 → 秒
constexpr double kUnprobed = 1.0e300;                 ///< "尚未探测"的哨兵（真实 Z 不会取到）

// ── 分区校验：调用方声明的分区必须就是本线程当前所在的分区 ─────────────────
//
// **为什么不能只靠"残料模型"来判分区**：`XnStockModel` 不带分区标识（见文件头
// 缺口 ④）⇒ 本层**能**校验的只有"调用方声明的 `part`"与"本线程绑定的分区"
// 是否一致——这正是 `XN/Core/Thread.h` 冻结的**跨区引用唯一拦截点**
// （`XnThread_CheckPartition`：各层入口的 `@retval XN_WRONG_PARTITION` 均由它
// 兑现）。
//
// **未绑定分区时不报"跨区"**：本层是**只读核算**（不改任何实体），没有分区上下文
// 时**不存在**"跨区串用实体"的事实 ⇒ 报"跨分区"是**假断言**（与 D-59 同源的
// 纪律：不可知就报不可知，不报"没有"）。**已绑定**分区时则严格比对，不符即
// `XN_WRONG_PARTITION` ⇒ 跨分区串用被拒。
XnStatus sCheckPartition(int32_t part)
{
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* bound = nullptr;
    const XnStatus st = XnThread_Current(&bound);
    if (st != XN_OK) {
        return st;
    }
    if (bound == nullptr) {
        return XN_OK;                          // 无分区上下文 ⇒ 无跨区声明可违反
    }
    return XnThread_CheckPartition(bound, part);
}

// ── 该 Move 是否**参与判读**（**口径已收敛为一份**）──────────────────────────
//
// ⚠️ **W173：本地实现已删除** ⇒ 本文件的切削类判定改用层内内部头
// `src/Sim/CutKind.h` 的 `xn_sim_cut::IsCutKind`（**唯一**实现）⇒ 材料判读、工时层
// （`src/Sim/Time.cpp`）与门面（`src/Sim/Sim.cpp`）**三处共用一份** ⇒
// **分叉不可能**再发生（同款机制：`src/Sim/SegmentLength.h` / W167）。
//
// **判据一字未改**（白名单）：`FEED` / `ARC` / `HELIX` / `TROCHOID` / `LEAD_IN` /
// `LEAD_OUT` / `DRILL` ⇒ 参与判读；其余 ⇒ 不参与。
// 口径与工时层**同款**：空切是"切削段没切到料"，快移与停留本就不切，把它们算成
// 空切会让"空切工时"虚高（快移时间另有其段）。
// ⚠️ **`XN_MOVE_ARC_MORPH` 刻意排除**（只动 axis 不动 pt ⇒ **不参与材料去除**
// ⇒ 不参与判读）；**`DRILL` 参与判读**（是否计入工时另由 `countDrillAsCut`
// 开关控制——那是**调用方选项**，不是判据分叉；默认 1 ⇒ 默认配置下与工时层**同款**）。
//
// ⚠️ **形参取 const 引用**（共享实现）⇒ 调用点**不触发** lvalue-to-rvalue 转换
// （读越界的枚举对象本身即 UB，D-109 ③）；函数体内部再按位取值。

// ── 该 Move 是否**带圆弧场**（`center` / `radius` 在此才被读）────────────────
//
// **与 `xn_sim_segment::SegmentLength` 的 switch 同一集合口径**（ARC / HELIX）⇒
// 守卫范围与**实际读取范围**逐字一致（**不读 ⇒ 不判**，避免过度校验）。按位取值
// （读越界的枚举对象本身即 UB，D-109 ③）。
bool sHasArcFields(const XnMoveKind& kind)
{
    switch (sEnumRaw(kind)) {
    case XN_MOVE_ARC:
    case XN_MOVE_HELIX:
        return true;
    default:
        return false;
    }
}

// ── 有限性守卫（第三类浮点入参，D-94）：**非有限一律拒绝，绝不夹值** ────────
//
// **为什么必须显式判**：`NaN` 与任何值的比较**恒为假** ⇒ 它能穿过一切
// `> 0.0` / `<= 0.0` 判据 ⇒ 判据**静默失效**（不是"值不准"）。本层的判据
// 大量写成 `<= 0.0` / `> 0.0` 形式 ⇒ 非有限值会**原样进入列下标换算**，
// 而 `(int32_t)NaN` 是 **UB**（**不是**"取 0"）⇒ 野指针写 ⇒ SIGSEGV。
//
// **处置**：非有限 ⇒ `XN_BAD_PARAM`（**参数值非法**），**置于任何落笔之前**
// ⇒ 失败时调用方出参**逐字节未改写**。**不夹值**（夹成 0 / 1.0 会把坏值
// 变成"看起来合理的错数"⇒ 掩盖问题）。**既有判据与错误码一字不动**
// （D-102 ①）⇒ 本守卫**只新增**有限性判据。
bool sVec3Finite(const XnVec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// ── 材料判读的内部产物（**不进公共 ABI**）──────────────────────────────────
typedef struct XnMaterialJudge {
    int32_t nCutMoves;   ///< 切到材料的 Move 数
    int32_t nAirMoves;   ///< 空切的 Move 数
    int32_t nAirRuns;    ///< 连续空切段数
    double  cutVolume;   ///< 去除材料体积（mm³）
    double  cutLength;   ///< 有效切削长度（mm）
    double  airLength;   ///< 空切长度（mm）
    double  cutTimeSec;  ///< 切削工时（s；**不含**空切）
    double  airTimeSec;  ///< 空切工时（s）
} XnMaterialJudge;

// ── 本地高度场（**判读用**，不写回残料模型）────────────────────────────────
//
// `effTop` = 该列的**有效顶面**（残料顶面被本刀路切掉后下降）；`floorZ` = 该列
// 的已加工基准面。两者都是**首次访问**时才从残料模型探测（惰性探测），未探测
// 的格子以 `kUnprobed` 标记。
typedef struct XnMaterialField {
    const XnStockModel* stock;  ///< 残料模型（只读）
    XnVec3  bbMin;              ///< 残料包围盒最小角（工件系，mm）
    double  cellXY;             ///< 网格边长（mm）
    int32_t nx;                 ///< X 方向列数
    int32_t ny;                 ///< Y 方向列数
    double* effTop;             ///< 每列有效顶面（未探测 = `kUnprobed`）
    double* floorZ;             ///< 每列已加工基准面（mm）
} XnMaterialField;

// ── 列下标 → 场数组下标（**行主序**：j 优先，与 L5 的列排布一致）──────────
int64_t sFieldIndex(const XnMaterialField* f, int32_t i, int32_t j)
{
    return static_cast<int64_t>(j) * static_cast<int64_t>(f->nx) +
           static_cast<int64_t>(i);
}

// ── 惰性探测一列：首次访问时读残料模型，填入有效顶面与基准面 ───────────────
//
// 返回 `hasMaterial` = 该列当前**还有料**（`effTop > floorZ`）。
// 探测失败（模型句柄异常等）**如实上报**，不静默当作"无料"——那会让去除量
// 被悄悄少算，而少算的去除量没人会发现。
XnStatus sProbeColumn(XnMaterialField* f, int32_t i, int32_t j, bool* hasMaterial)
{
    const int64_t idx = sFieldIndex(f, i, j);
    if (f->effTop[idx] == kUnprobed) {
        const double cx = f->bbMin.x + (static_cast<double>(i) + 0.5) * f->cellXY;
        const double cy = f->bbMin.y + (static_cast<double>(j) + 0.5) * f->cellXY;
        XnStockProbe probe = {};
        probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        const XnStatus st = XnStockQuery_Probe(f->stock, cx, cy, &probe);
        if (st != XN_OK) {
            return st;
        }
        f->floorZ[idx] = probe.floorZ;
        f->effTop[idx] = (probe.hasResidual != 0) ? probe.topZ : probe.floorZ;
    }
    *hasMaterial = (f->effTop[idx] > f->floorZ[idx]);
    return XN_OK;
}

// ── 走一遍 Move 的扫掠体：逐样本、逐列推进有效顶面并累计本 Move 的去除量 ──
//
// **推进即判据**：某列的有效顶面被本次扫掠压低 ⇒ 该 Move 切到了料。
// 顶面单调下降 ⇒ 同一列的材料只被计一次（无重复计数）。
//
// 样本步长取 `max(网格/2, 半径/8)`：前者保证不跳过整列，后者把"大刀具"的
// 样本数压到与半径成正比（成本 O(长度 × 半径 / 网格²)）。
XnStatus sSweepMove(XnMaterialField* f, const XnVec3& from, const XnVec3& to,
                    double radius, double* removedVol, bool* engaged)
{
    *removedVol = 0.0;
    *engaged = false;

    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    const double dz = to.z - from.z;
    const double len = sqrt(dx * dx + dy * dy + dz * dz);

    double step = f->cellXY * 0.5;
    const double byRadius = radius * 0.125;
    if (byRadius > step) {
        step = byRadius;
    }
    if (step < kLenEps) {
        step = kLenEps;
    }
    int32_t nSamples = 1;
    if (len > kLenEps) {
        nSamples = static_cast<int32_t>(ceil(len / step));
        if (nSamples < 1) {
            nSamples = 1;
        }
    }

    const double cellArea = f->cellXY * f->cellXY;
    const double r2 = radius * radius;

    for (int32_t s = 0; s < nSamples; ++s) {
        const double t = (nSamples == 1)
                             ? 1.0
                             : static_cast<double>(s) / static_cast<double>(nSamples - 1);
        const double px = from.x + dx * t;
        const double py = from.y + dy * t;
        const double pz = from.z + dz * t;

        // 刀盘覆盖的列范围（先在 double 域裁剪，避免越界转换）
        const double fx0 = floor((px - radius - f->bbMin.x) / f->cellXY);
        const double fx1 = floor((px + radius - f->bbMin.x) / f->cellXY);
        const double fy0 = floor((py - radius - f->bbMin.y) / f->cellXY);
        const double fy1 = floor((py + radius - f->bbMin.y) / f->cellXY);
        // **下标换算的纵深防御**（W90）：换算结果非有限 ⇒ **显式拒绝**（**不静默
        // 钳制**成合法值——钳制会把坏值变成"看起来合理的错数"⇒ 掩盖问题）。
        // 上游已逐点判过有限性（刀具 / Move / 残料包围盒 / 网格边长），此处是
        // **最后一道**：任何"漏网的非有限量"在此被**拒绝**，而不是被**写坏内存**
        // ——`(int32_t)NaN` 是 **UB**（不是"取 0"）⇒ 会变成野指针写 ⇒ SIGSEGV。
        if (!std::isfinite(fx0) || !std::isfinite(fx1) ||
            !std::isfinite(fy0) || !std::isfinite(fy1)) {
            return XN_BAD_PARAM;
        }
        if (fx1 < 0.0 || fx0 >= static_cast<double>(f->nx) ||
            fy1 < 0.0 || fy0 >= static_cast<double>(f->ny)) {
            continue;  // 整片在残料模型之外 ⇒ 无料可切
        }
        const int32_t i0 = (fx0 < 0.0) ? 0 : static_cast<int32_t>(fx0);
        const int32_t i1 = (fx1 >= static_cast<double>(f->nx))
                               ? (f->nx - 1)
                               : static_cast<int32_t>(fx1);
        const int32_t j0 = (fy0 < 0.0) ? 0 : static_cast<int32_t>(fy0);
        const int32_t j1 = (fy1 >= static_cast<double>(f->ny))
                               ? (f->ny - 1)
                               : static_cast<int32_t>(fy1);

        for (int32_t j = j0; j <= j1; ++j) {
            for (int32_t i = i0; i <= i1; ++i) {
                // 覆盖判据：列中心落在刀盘内（体素口径，误差无偏）
                const double cx = f->bbMin.x + (static_cast<double>(i) + 0.5) * f->cellXY;
                const double cy = f->bbMin.y + (static_cast<double>(j) + 0.5) * f->cellXY;
                const double ddx = cx - px;
                const double ddy = cy - py;
                if (ddx * ddx + ddy * ddy > r2) {
                    continue;
                }
                bool has = false;
                const XnStatus st = sProbeColumn(f, i, j, &has);
                if (st != XN_OK) {
                    return st;
                }
                const int64_t idx = sFieldIndex(f, i, j);
                double cut = pz;
                if (cut < f->floorZ[idx]) {
                    cut = f->floorZ[idx];  // 不低于已加工基准面（基准面以下无残料）
                }
                if (f->effTop[idx] > cut) {
                    *removedVol += (f->effTop[idx] - cut) * cellArea;
                    f->effTop[idx] = cut;
                    *engaged = true;
                }
            }
        }
    }
    return XN_OK;
}

// ── 收尾一个连续空切段：写入清单（容量不足时只计数）并累加段数 ─────────────
//
// **段数恒为真实段数**（不是写入数）：两段式溢出契约要靠它写出"需求数"。
void sEmitAirRun(XnMaterialAirRun* runs, int32_t capRuns, int32_t* nWritten,
                 int32_t* nRuns, int32_t firstMove, int32_t lastMove,
                 double length, double timeSec)
{
    if (runs != nullptr && *nWritten < capRuns) {
        XnMaterialAirRun rec = {};
        rec.firstMove = firstMove;
        rec.lastMove = lastMove;
        rec.pad0 = 0;
        rec.pad1 = 0;
        rec.length = length;
        rec.timeSec = timeSec;
        runs[*nWritten] = rec;
        *nWritten += 1;
    }
    *nRuns += 1;
}

// ── 判读主循环：逐 Move 推进本地高度场，产出判读结果与空切段清单 ──────────
//
// **空切段的定义**：参与判读的 Move 序列中**极大连续**的空切子序列。
// RAPID / DWELL / ARC_MORPH 不参与判读，故**不打断**空切段，也不计入其长度
// 与工时（快移工时另有其段，混进来会让"空切段工时"虚高）。
XnStatus sJudgeRun(XnMaterialField* field, const XnToolpath* tp, const XnTool* tool,
                   const XnMaterialOpts* o, XnMaterialAirRun* runs, int32_t capRuns,
                   int32_t* nRuns, XnMaterialJudge* jg)
{
    const double radius = tool->dia * 0.5 + tool->wearR;  // 磨损带计入实际刃口
    const int32_t nMoves = XnToolpath_Count(tp);
    const XnMove* prev = nullptr;
    int32_t runFirst = -1;
    int32_t runLast = -1;
    int32_t nWritten = 0;
    double runLen = 0.0;
    double runTime = 0.0;
    *nRuns = 0;

    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus stMv = XnToolpath_At(tp, i, &mv);
        if (stMv != XN_OK || mv == nullptr) {
            return (stMv != XN_OK) ? stMv : XN_BAD_PARAM;
        }
        // ── 有限性守卫（Move 载荷侧，**逐 Move**）──────────────────────────
        //
        // `pt` 进扫掠体的**列下标换算** ⇒ 非有限 ⇒ `(int32_t)NaN`（UB）⇒ 野指针
        // 写 ⇒ SIGSEGV。`center` / `radius` **只在圆弧类 kind 上被读**
        // （`xn_sim_segment::ArcLength`）⇒ **不读 ⇒ 不判**（避免过度校验）。
        // ⚠️ IR 写入门（`XnToolpath_Push`）已拒非有限的 Move ⇒ 本守卫是**读
        // 边界上的纵深防御**（对绕过写入门、事后改写已入库 Move 的宿主可见）。
        if (!sVec3Finite(mv->pt)) {
            return XN_BAD_PARAM;
        }
        if (sHasArcFields(mv->kind) &&
            (!sVec3Finite(mv->center) || !std::isfinite(mv->radius))) {
            return XN_BAD_PARAM;
        }
        const double len = xn_sim_segment::SegmentLength(prev, mv);
        if (!xn_sim_cut::IsCutKind(mv->kind)) {
            prev = mv;
            continue;  // 不参与判读的 Move
        }

        // ── 进给与工时（本模块拿不到机床 ⇒ 无主轴二次封顶，见文件头缺口 ⑦）──
        int32_t capped = 0;
        const double feed = XnSimTime_EffectiveFeed(mv, tool, nullptr, 1.0, &capped);
        // **有效进给非有限 ⇒ 该段工时未知**（D-89 ③ ⑧：不得夹 0）。旧入口
        // `XnSimTime_EffectiveFeed` **无状态码通道** ⇒ 非有限时**返回 NaN**
        // （`src/Sim/Time.cpp` 的既定口径）⇒ 本层若照单全收，`feed > kTimeEps`
        // 恒假 ⇒ 该段工时被**静默算成 0** ⇒ 切削时间被低估 ⇒ MRR 与刀具寿命
        // 一并**被静默清零**（D-98：漏报 = 过切）⇒ **显式拒绝**，不静默清零。
        if (!std::isfinite(feed)) {
            return XN_BAD_PARAM;
        }
        const double segTime =
            (feed > kTimeEps && len > kLenEps) ? (len / feed * kMinToSec) : 0.0;

        // ── 扫掠判读：推进本地高度场，得到本 Move 的去除量与"切到料"结论 ────
        const XnVec3 from = (prev != nullptr) ? prev->pt : mv->pt;
        double removed = 0.0;
        bool engaged = false;
        const XnStatus stSw = sSweepMove(field, from, mv->pt, radius, &removed, &engaged);
        if (stSw != XN_OK) {
            return stSw;
        }
        if (o->airDetect == 0) {
            engaged = true;  // 不做空切判定：全部计入切削列
        }

        if (engaged) {
            jg->nCutMoves += 1;
            jg->cutLength += len;
            jg->cutTimeSec += segTime;
            jg->cutVolume += removed;
            if (runFirst >= 0) {
                sEmitAirRun(runs, capRuns, &nWritten, nRuns, runFirst, runLast,
                            runLen, runTime);
                runFirst = -1;
            }
        } else {
            jg->nAirMoves += 1;
            jg->airLength += len;
            jg->airTimeSec += segTime;
            if (runFirst < 0) {
                runFirst = i;
                runLen = 0.0;
                runTime = 0.0;
            }
            runLast = i;
            runLen += len;
            runTime += segTime;
        }
        prev = mv;
    }
    if (runFirst >= 0) {
        sEmitAirRun(runs, capRuns, &nWritten, nRuns, runFirst, runLast, runLen, runTime);
    }
    jg->nAirRuns = *nRuns;  // 段数与清单同源（清单可能未写全，段数恒为真实值）
    return XN_OK;
}

// ── 判读编排：建场 → 跑主循环 → 拷清单 → 拆场（拆场点唯一 ⇒ 无泄漏）───────
//
// `outBuf` 为调用方的清单缓冲（可空 = 不产出清单，只给段数）；**只有判读成功
// 且段数不超过 `capRuns` 时才写入**——失败路径与溢出路径都不碰它。
XnStatus sJudge(const XnMaterialRequest* req, const XnMaterialOpts* o,
                XnMaterialAirRun* outBuf, int32_t capRuns, int32_t* nRuns,
                XnMaterialJudge* jg)
{
    const XnStockModel* stock = req->stock;
    const XnTool* tool = req->tool;
    if (stock == nullptr || tool == nullptr || req->tp == nullptr) {
        return XN_BAD_PARAM;
    }
    if (tool->dia <= 0.0) {
        return XN_BAD_PARAM;  // 扫掠体包络无来源（刀径非法）
    }
    // **有限性守卫**（W90；**既有判据与错误码一字不动**，D-102 ①）：上面的
    // `tool->dia <= 0.0` 对 `NaN` **恒假** ⇒ `NaN` 穿过去了（既有判据拦不住，
    // 但既有判据与错误码**保持原样**）⇒ 这里**新增**有限性判据。
    // `dia` / `wearR` 进 `radius` ⇒ 进**列下标换算** ⇒ `NaN` ⇒ `(int32_t)NaN`
    // 是 **UB**（不是"取 0"）⇒ **野指针写 ⇒ SIGSEGV**（实测改前：
    // `SEGV in sProbeColumn /src/Sim/Material.cpp:289`）。
    if (!std::isfinite(tool->dia) || !std::isfinite(tool->wearR)) {
        return XN_BAD_PARAM;
    }

    // ── 残料网格（**用残料模型自身的分辨率**，不另立网格）──────────────────
    XnStockModelInfo info = {};
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    const XnStatus stInfo = XnStockQuery_Info(stock, &info);
    if (stInfo != XN_OK) {
        return stInfo;
    }
    if (info.nx <= 0 || info.ny <= 0 || info.cellXY <= 0.0) {
        return XN_BAD_PARAM;  // 残料模型无网格 ⇒ 无从判读
    }
    // **有限性守卫**（W90）：`info.cellXY` 是**列下标换算的除数**、`info.bbMin`
    // 是**被减数** ⇒ 任一非有限 ⇒ 换算得 `NaN` ⇒ `(int32_t)NaN`（UB）⇒ 野指针
    // 写 ⇒ SIGSEGV。上面的 `info.cellXY <= 0.0` 对 `NaN` **恒假** ⇒ 既有判据
    // 拦不住 ⇒ 这里**新增**有限性判据（既有判据与错误码**一字不动**）。
    // ⚠️ `info.bbMin` 来自 `model->bbMin`——**公共头里的可写字段** ⇒ 调用方能
    // 在模型建出后把它改成 `NaN`；`XnStockQuery_Info` **不复检**它（W82 只护了
    // 另外五个读入口）⇒ 本层**自行**守卫。
    if (!std::isfinite(info.cellXY) || !sVec3Finite(info.bbMin)) {
        return XN_BAD_PARAM;
    }
    const int64_t nx = static_cast<int64_t>(info.nx);
    const int64_t ny = static_cast<int64_t>(info.ny);
    const int64_t nCol = nx * ny;
    if (nx > 0 && nCol / nx != ny) {
        return XN_OOM;  // 列数乘法溢出
    }

    // ── 空切段清单的**内部缓冲**（Arena 作用域）──────────────────────────
    //
    // 清单先落在内部缓冲，**判读成功之后**才拷给调用方 ⇒ 失败路径绝不写调用方
    // 的缓冲（"除 `XN_OVERFLOW` 外的一切失败必须不写 `buf`"的契约）。
    const int64_t nMoveTotal = static_cast<int64_t>(XnToolpath_Count(req->tp));
    const int64_t maxRuns = nMoveTotal / 2 + 2;  // 空切段数上界（切 / 空交替）

    // ── 本地高度场（两张 double 表；Arena 作用域分配，失败如实报 XN_OOM）────
    XnArena* arena = nullptr;
    XnArenaQuota quota = {};
    quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    quota.maxBytes = nCol * 16 + maxRuns * static_cast<int64_t>(sizeof(XnMaterialAirRun)) +
                     4096;
    quota.maxBlocks = 8;
    quota.maxBlockBytes = quota.maxBytes;
    const XnStatus stArena = XnArena_Create(&arena, &quota);
    if (stArena != XN_OK) {
        return stArena;
    }
    XnMaterialField field = {};
    field.stock = stock;
    field.bbMin = info.bbMin;
    field.cellXY = info.cellXY;
    field.nx = info.nx;
    field.ny = info.ny;
    XnMaterialAirRun* runs = nullptr;
    XnStatus stField = XN_ARENA_NEW(arena, double, nCol, &field.effTop);
    if (stField == XN_OK) {
        stField = XN_ARENA_NEW(arena, double, nCol, &field.floorZ);
    }
    if (stField == XN_OK) {
        stField = XN_ARENA_NEW(arena, XnMaterialAirRun, maxRuns, &runs);
    }
    if (stField == XN_OK) {
        for (int64_t k = 0; k < nCol; ++k) {
            field.effTop[k] = kUnprobed;  // 惰性探测的"未访问"标记
            field.floorZ[k] = 0.0;
        }
        stField = sJudgeRun(&field, req->tp, tool, o, runs,
                            static_cast<int32_t>(maxRuns), nRuns, jg);
    }
    // ── 判读成功 ⇒ 才把清单拷给调用方（溢出时**不写**，由调用方报需求数）──
    if (stField == XN_OK && outBuf != nullptr && *nRuns <= capRuns) {
        for (int32_t i = 0; i < *nRuns; ++i) {
            outBuf[i] = runs[i];
        }
    }
    XnArena_Destroy(arena);  // 拆场点唯一（整体释放，无泄漏）
    return stField;
}

// ── 选项归一（可空 = 全部默认）─────────────────────────────────────────────
XnStatus sNormalizeOpts(const XnMaterialRequest* req, XnMaterialOpts* out)
{
    if (req->opts != nullptr) {
        if (req->opts->structSize != static_cast<int32_t>(sizeof(XnMaterialOpts))) {
            return XN_BAD_PARAM;
        }
        *out = *req->opts;
        return XN_OK;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnMaterialOpts));
    out->airDetect = 1;   // 默认**开启**空切判定
    out->toolLife = 1;    // 默认**开启**刀具寿命估算
    out->pad0 = 0;
    out->pad1 = 0;
    out->wearFactor = 1.0;  // 基准磨损
    out->matFactor = 1.0;   // 基准材料
    out->stockTotal = 0.0;  // <= 0 = 由残料模型推导
    return XN_OK;
}

}  // namespace

/**
 * @brief 写入材料核算的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认**开启**空切判定与刀具寿命估算：两者都是工业报价与排程的必需
 *       输入，默认关闭等于让上层拿到一份"看起来干净"的错账。
 * @note 默认两个系数取 1.0（基准材料 + 基准磨损）；真实值属工艺知识库，
 *       由 L11 给出。
 * @note 默认 `stockTotal` 为 0（<= 0），即由残料模型的剩余量与已去除量之和
 *       推导。
 */
XnStatus XnMaterial_DefaultOpts(XnMaterialOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnMaterialOpts));
    opts->airDetect = 1;
    opts->toolLife = 1;
    opts->pad0 = 0;
    opts->pad1 = 0;
    opts->wearFactor = 1.0;
    opts->matFactor = 1.0;
    opts->stockTotal = 0.0;
    return XN_OK;
}

/**
 * @brief 核算一条刀路的材料去除与工时（切削与空切分列）。[STABLE]
 * @param[in]  part 所属分区号（残料模型须与本分区同属；见文件头缺口 ④）。
 * @param[in]  req  核算请求（刀路 / 刀具 / 残料模型 / 选项）。
 * @param[out] out  接收统计（`out->structSize` 必须为 `sizeof(XnMaterialStat)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符，或残料模型无网格。
 * @retval XN_OOM 本地判读场分配失败（残料模型过大）。
 * @note **切削与空切必须分列读**：`cutVolume` 只统计切削；空切不贡献任何
 *       材料去除量，但它的长度与工时计入 `airLength` / `airTimeSec`。
 *       两者不可相加成一个"总工作量"——那正是把两类问题混为一谈。
 * @note `utilization` 的口径是 **去除占比**（`cutVolume / ` `stockTotal`），
 *       见 10 篇 §6。坯料利用率（零件体积 / 毛坯体积）**不是**本项。
 * @note `stockTotal` 取 `opts->stockTotal`；该值 <= 0 时由残料模型的剩余量
 *       与已去除量之和推导。
 * @note `toolLifePct` > 1 表示**刀具过载**，调用方应据此触发换刀或报警
 *       （与刀具段的过载告警联动）。刀具未登记额定上限时 `toolLifeValid`
 *       为 0，该项**不可估算**。
 * @note **本层不就地推进残料模型**（入参只读）：判读在本地高度场上进行，
 *       残料模型的状态保持不变。需要"执行后"的剩余量请在推进残料后复算。
 * @see XnMaterial_AskAirRuns
 */
XnStatus XnMaterial_Account(int32_t part, const XnMaterialRequest* req,
                             XnMaterialStat* out)
{
    if (req == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 分区校验（**先于任何出参写入**）：调用方声明的分区必须就是本线程当前所在
     * 的分区；跨区 ⇒ `XN_WRONG_PARTITION`（见 `sCheckPartition`）。*/
    const XnStatus stPart = sCheckPartition(part);
    if (stPart != XN_OK) {
        return stPart;                        // 失败路径不改写调用方出参
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnMaterialRequest))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnMaterialStat))) {
        return XN_BAD_PARAM;
    }
    XnMaterialOpts o = {};
    const XnStatus stOpt = sNormalizeOpts(req, &o);
    if (stOpt != XN_OK) {
        return stOpt;
    }
    if (req->tp == nullptr || req->tool == nullptr || req->stock == nullptr) {
        return XN_BAD_PARAM;
    }

    // ── 有限性守卫（**置于任何落笔之前**；W90）───────────────────────────────
    //
    // ① **刀具寿命域**（`maxVc` / `maxFz` / `fluteZ` / `wearFactor` /
    //    `matFactor`）：`NaN` 让 `> 0.0` 判据**恒假** ⇒ 寿命**不可估算**
    //    （`toolLifeValid = 0`）⇒ 实测 `toolLifeValid` **1 → 0**、
    //    `toolLifePct` **0.92916666666650605 → 0** ⇒ **刀具寿命被静默清零**
    //    （D-98：漏报 = 过切）。**只在寿命估算被启用时判**（`o.toolLife != 0`）
    //    ⇒ **不读 ⇒ 不判**。
    // ② **`stockTotal`**：`NaN` 让 `o.stockTotal > 0.0` **恒假** ⇒ 静默退回
    //    "由残料模型推导" ⇒ **换一个值**（静默换缺省 ⇒ 掩盖问题）。
    // ③ **残料体量**（`residualVol` / `removedVol`）：**公共头里的可写字段**
    //    ⇒ 调用方能改成 `NaN` ⇒ 剩余量 / 利用率 / 毛坯总量**失真**。
    if (o.toolLife != 0) {
        if (!std::isfinite(req->tool->maxVc) || !std::isfinite(req->tool->maxFz) ||
            !std::isfinite(req->tool->fluteZ) ||
            !std::isfinite(o.wearFactor) || !std::isfinite(o.matFactor)) {
            return XN_BAD_PARAM;
        }
    }
    if (!std::isfinite(o.stockTotal)) {
        return XN_BAD_PARAM;
    }
    if (!std::isfinite(req->stock->residualVol) ||
        !std::isfinite(req->stock->removedVol)) {
        return XN_BAD_PARAM;
    }

    XnMaterialJudge jg = {};
    int32_t nRuns = 0;
    const XnStatus st = sJudge(req, &o, nullptr, 0, &nRuns, &jg);
    if (st != XN_OK) {
        return st;  // 失败路径不改写调用方出参
    }

    // ── 汇总（切削与空切**分列**；去除量只来自切削）────────────────────────
    const double cutTimeSec = jg.cutTimeSec;
    const double mrr = (cutTimeSec > kTimeEps) ? (jg.cutVolume / cutTimeSec * kMinToSec) : 0.0;
    const double stockVolume = req->stock->residualVol;
    const double stockTotal = (o.stockTotal > 0.0)
                                  ? o.stockTotal
                                  : (req->stock->residualVol + req->stock->removedVol);
    const double utilization = (stockTotal > 0.0) ? (jg.cutVolume / stockTotal) : 0.0;

    // ── 刀具寿命消耗（**估算**，非测量；额定去除率公式见文件头缺口 ①）──────
    double toolLifePct = 0.0;
    int32_t toolLifeValid = 0;
    if (o.toolLife != 0 && req->tool->maxVc > 0.0 && req->tool->maxFz > 0.0 &&
        req->tool->fluteZ > 0.0) {
        const double ratedMrr = 1000.0 * req->tool->maxVc * req->tool->maxFz *
                                req->tool->fluteZ;  // mm³/min
        if (ratedMrr > 0.0) {
            toolLifeValid = 1;
            if (mrr > 0.0) {
                toolLifePct = (mrr / ratedMrr) * o.wearFactor * o.matFactor;
            }
        }
    }

    out->nCutMoves = jg.nCutMoves;
    out->nAirMoves = jg.nAirMoves;
    out->nAirRuns = jg.nAirRuns;
    out->toolLifeValid = toolLifeValid;
    out->pad0 = 0;
    out->cutVolume = jg.cutVolume;
    out->stockVolume = stockVolume;
    out->stockTotal = stockTotal;
    out->utilization = utilization;
    out->cutLength = jg.cutLength;
    out->airLength = jg.airLength;
    out->cutTimeSec = cutTimeSec;
    out->airTimeSec = jg.airTimeSec;
    out->mrr = mrr;
    out->toolLifePct = toolLifePct;
    return XN_OK;
}

/**
 * @brief 取连续空切段清单（两段式）。[STABLE]
 * @param[in]  part 所属分区号（残料模型须与本分区同属；见文件头缺口 ④）。
 * @param[in]  req  核算请求（与核算入口同一组输入）。
 * @param[out] buf  接收空切段（**调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap  `buf` 的容量（元素数）。
 * @param[out] n    接收段数（成功时为已写入数；溢出时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容**不得依赖**。
 * @retval XN_BAD_PARAM 参数非法或 `cap < 0`。
 * @note **失败契约**：除 `XN_OVERFLOW` 外的一切失败**必须不**写 `*n` 与
 *       `buf`——写 0 与"没有空切段"不可区分。
 * @note **本实现比契约更强**：空切段清单先落**内部缓冲**，判读成功且段数不
 *       超过 `cap` 时才拷给 `buf` ⇒ 失败路径与溢出路径都**不写** `buf`
 *       （契约只要求"溢出时不得依赖"，本实现连写都不写）。
 * @note **"没有空切段"是正常结果**：返回 `XN_OK` 且 `*n == 0`。
 * @note 本入口与核算入口复用同一套判读，**同输入必给同输出**。
 * @note **空切段的定义**：参与判读的 Move 序列中**极大连续**的空切子序列；
 *       RAPID / DWELL / ARC_MORPH 不参与判读，故不打断空切段，也不计入其
 *       长度与工时。
 * @see XnMaterial_Account
 */
XnStatus XnMaterial_AskAirRuns(int32_t part, const XnMaterialRequest* req,
                                XnMaterialAirRun* buf, int32_t cap, int32_t* n)
{
    if (req == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 分区校验（**先于任何出参写入**）：同 `XnMaterial_Account`，跨区 ⇒
     * `XN_WRONG_PARTITION`；`buf` 与 `*n` 在失败路径**一律不写**。*/
    const XnStatus stPart = sCheckPartition(part);
    if (stPart != XN_OK) {
        return stPart;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnMaterialRequest))) {
        return XN_BAD_PARAM;
    }
    if (req->tp == nullptr || req->tool == nullptr || req->stock == nullptr) {
        return XN_BAD_PARAM;
    }
    XnMaterialOpts o = {};
    const XnStatus stOpt = sNormalizeOpts(req, &o);
    if (stOpt != XN_OK) {
        return stOpt;
    }

    XnMaterialJudge jg = {};
    int32_t nRuns = 0;
    const XnStatus st = sJudge(req, &o, buf, cap, &nRuns, &jg);
    if (st != XN_OK) {
        return st;  // 失败路径不改写调用方出参
    }
    if (nRuns > cap) {
        *n = nRuns;  // 需求数
        return XN_OVERFLOW;  // `buf` 内容不得依赖
    }
    *n = nRuns;
    return XN_OK;
}
