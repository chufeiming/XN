/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSimTime.cpp
 *  模块:   tests / Unit（L2 单元层）/ sim（L9 仿真与验证）/ time（工时与节拍）
 *  职责:   对进给倍率的有限性判据与新旧入口的失败契约做行为断言（D-89 ③）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本组用例钉的是"不知道"的可传播性**（D-44/D-48/D-59）。进给倍率非有限
 *      时，旧入口过去的行为是两种"看起来正常"的错数：
 *        · `+Inf` ⇒ 返回 `inf` ⇒ `段长/inf = 0` ⇒ **工时被静默算成 0**；
 *        · `NaN`  ⇒ `if (feedOverride > 0.0)` 为假 ⇒ 被**静默当作 1.0**。
 *      两者都不报错、不留痕，报价与排程直接吃到错数，代价到车间才结算。
 *      D-89 ③ 的处置：旧入口（无错误码通道）**返回 NaN 并发诊断**；新入口
 *      `XnSimTime_EffectiveFeedEx`（只追加）返回 `XN_BAD_PARAM` 且**失败不改写
 *      出参**。**不得**把非有限倍率夹成 1.0（掩盖）或 0.0（零进给 = 机床不动）。
 *
 *      **判别性设计的落点**：本组断言在 **pristine 树**（修复前）上**必红**——
 *      `+Inf` 的返回值是 `inf`（非 NaN）、`NaN` 的返回值是 `100.0`（被当作
 *      1.0 倍率）、新入口**不存在**（链接期即缺符号）。在修复后的树上**必绿**。
 *      ⇒ 这不是"回归保护"，是"缺陷本身"的判别器。
 *
 *      **逐位不变（非有限之外的输入一个字节都不许动）**：合法倍率
 *      （0 / 负数 / 0.5 / 2.0 / 1e-300 / 1e300）的返回值必须与 pristine 树
 *      **逐位相同**——本文件把这些值**钉成常量位模式**（不写容差），
 *      任何"顺手把倍率语义改了"的改动都会立刻判红。
 *
 *      **总工时是 before/after 的判据**：倍率 `+Inf` 时，pristine 树的总工时
 *      是 **0**（静默低估），修复后是 **NaN**（显式失真）⇒ 0 ⇒ NaN 是
 *      **修正**（一眼就知道坏）而不是回归。
 *
 *      **刀具侧同理**（W62 / D-94 第三类）：`tool` 是**结构体指针** ⇒ 浮点藏在
 *      签名之外。恒线速段的进给反算读 `tool->dia` ⇒ 非有限时封顶判据**静默失效**
 *      （pristine 树返回名义进给 ⇒ 工时低估）。旧入口沿 D-89 ③ 的既定口径返回
 *      **NaN**（无错误码通道），新入口 `…Ex` 返回 `XN_BAD_PARAM` 且不改写出参。
 *
 *      **Move 载荷侧与全局选项侧**（W70 / D-94 第三类）：① `mv->feed` /
 *      `mv->rpm` / `mv->rpmMax` 是**刀路 IR 的载荷**（本层只读）⇒ 非有限 ⇒
 *      旧入口 **NaN**、新入口 `XN_BAD_PARAM`（与刀具侧**同口径**）；
 *      ② `XnSimTimeOpts` 的 `rapidOverride` / `rapidRateMmPerMin` /
 *      `toolChangeSec` / `orientSec` 与 `feedOverride` **同类、同入口、同语义**
 *      ⇒ 沿用同一口径：**逐项一条诊断** + **相应工时显式 NaN**（不夹 0 / 1.0）。
 *      **`<= 0` 在这些字段上仍是合法值**（0 = 不计 / 用机床默认）⇒ 只判非有限。
 *
 *      **刀具侧诊断在 `Compute` 里上提到调用级**（W74 裁决 ③）：`tool` 是
 *      **每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取一次），
 *      **不是逐 Move 的** ⇒ 非有限刀径 ⇒ **每次调用一条**诊断，**不是逐 Move
 *      一条**。危害：一条刀路上百万条 Move ⇒ 逐 Move 发会把诊断环形缓冲
 *      （`XN_DIAG_MAX_RECORDS`）**冲掉** ⇒ **真正的告警被挤掉** ⇒ 诊断通道
 *      **整体失效**（比多发几条诊断坏得多）。口径与 W70 对全局入参定的
 *      「**全局入参 ⇒ 一条诊断**」**一致**。**判据与错误码一字不动**：工时仍
 *      显式失真为 **NaN**（旧入口仍 NaN、`…Ex` 仍 `XN_BAD_PARAM`）；改的只是
 *      **诊断的发出频率**。
 *      ⚠️ **实体表里造不出非有限刀径**（`XnTool_Create` 拒 ⇒ W57 守卫）⇒
 *      本用例**直接改写实体表载荷**来构造该场景（**测试专用**，偏移由载荷
 *      自身反推 ⇒ 布局若变，改完的 `XnTool_Ask` 自检会红，不会静默失效）。
 *
 *      **本文件是"before/after 的判别器"**：新断言在 pristine 树上**必红**
 *      （旧行为给出的是"看起来合理"的错数：0 / inf / 名义进给），在本树上
 *      **必绿**；合法路径的产出**逐位指纹**在两棵树上**逐字节相同**。
 *
 *      **W146：逐工位工时分解（`XnSimTime_ComputeStations`）**——形态是**引擎侧
 *      单遍累加 + 按工位归属**（D-174 裁①）⇒ **一次遍历整条刀路**，把每条 Move
 *      的段工时记到它**所属的工位**上 ⇒ **不丢任何段**（宿主侧切片会丢掉被切那条
 *      段首条 Move 的**整条**工时）。本文件钉住六条判据：**不丢段**（Σ 各工位
 *      vs 整条，**绝对容差 1e-12**——求和结合律不同 ⇒ **不得**用零容差）、
 *      **同一段工时逐位相等**（工位里只有一条贡献 Move 时可逐位比对）、
 *      **工位划分与门面 `XnSim_RunStations` 一致**（用本入口算出的工位数去调门面
 *      ⇒ 被接受；多给 / 少给一个 ⇒ 门面**必须**报 `XN_BAD_PARAM`）、
 *      **两段式契约**（容量不足 ⇒ `XN_OVERFLOW` + `*n` 写需求数 + `buf` 不可依赖；
 *      `buf == NULL` ⇒ 只取工位数）、**失败路径不改写出参**、**确定性**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Diag,Handle,Mem,Status,
 *           Store,Thread}.h、XN/Math/Pos.h、XN/Tool/Tool.h、XN/Motion/Toolpath.h、
 *           XN/Sim/{Sim,Time}.h
 *  导出:   用例 Unit.SimTimeFeedOverride
 *  不变量: 非有限倍率 ⇒ 旧入口返回 NaN、新入口返回 XN_BAD_PARAM 且不改写出参；
 *          合法倍率 ⇒ 两入口逐位相同；总工时对非有限倍率显式失真（NaN）；
 *          非有限的 Move 载荷 ⇒ 同上；非有限的全局选项 ⇒ 相应段工时为 NaN
 *          且逐项一条诊断；**非有限刀径 ⇒ `Compute` 每次调用一条刀具侧诊断**
 *          （不是逐 Move 一条），工时仍显式失真为 NaN
 *  线程:   单线程（测试工具；诊断环形缓冲是进程级全局，本用例独占其读写窗口）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev5  W146 / D-174 裁①：并入**逐工位工时分解**（`…Stations`）
 *                     的六条判据（**未新增用例名**——用例声明清单在
 *                     `tests/Framework/TestMain.cpp`，**不在本组路权** ⇒ 并入已
 *                     登记的 `Unit.SimTimeFeedOverride`）。为此新增**测试夹具**
 *                     （带工位标记的刀路）与 `XN/Sim/Sim.h` 的引用（门面交叉验证）。
 *      2026-10-20  rev4  W74 裁决③：并入"`Compute` 的**刀具侧**诊断**上提**到
 *                     **调用级**"的判别性断言（新增 ⑪ 节：**4 条切削 Move** +
 *                     **非有限 `tool->dia`** ⇒ 刀具侧诊断**恰好 1 条**；pristine
 *                     树此处为 **4 条** = 切削 Move 数 ⇒ 断言**红**；工时仍
 *                     显式失真为 NaN ⇒ 判据与错误码**一字不动**）。为此新增
 *                     **测试夹具**（分区 / 刀具选项 / 多段切削刀路 / 载荷改写）——
 *                     **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`）。
 *      2026-10-20  rev3  W70：并入 D-94 第三类浮点入参的**Move 载荷侧**断言
 *                     （`mv->feed` / `mv->rpm` / `mv->rpmMax` ⇒ 旧入口 NaN /
 *                     新入口 BAD_PARAM）与**全局选项侧**断言（`rapidOverride` /
 *                     `rapidRateMmPerMin` / `toolChangeSec` / `orientSec` ⇒
 *                     逐项一条诊断 + 相应工时显式 NaN；含 0 值合法路径）
 *      2026-10-20  rev2  W62：并入 D-94 第三类浮点入参的**刀具侧**断言
 *                     （`tool->dia` 非有限 ⇒ 旧入口 NaN / 新入口 BAD_PARAM）
 *      2026-10-20  rev1  初版（W55 测试组：进给倍率有限性判据 + 新旧入口
 *                     失败契约 + 总工时 before/after；D-89 ③）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"

#include <cmath>
#include <limits>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 造一条零填充的 Move（**逐字节确定**，便于逐位比对）。
///
/// @param feed 名义进给（mm/min）
/// @return 参与切削的 `XN_MOVE_FEED` Move
XnMove MakeFeedMove(double x, double y, double z, double feed)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = XN_MOVE_FEED;
    mv.pt = XnVec3{x, y, z};
    mv.axis = XnAxis{0.0, 0.0, 1.0};
    mv.feed = feed;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    return mv;
}

/// 取 double 的**位模式**（逐位断言的唯一可靠载体）。
///
/// @param v 待取位模式的 double
/// @return 64 位位模式
uint64_t BitsOf(const double* v)
{
    uint64_t u = 0;
    memcpy(&u, v, sizeof(u));
    return u;
}

/// 造一条**两段轴对齐**刀路（0,0,0) → (100,0,0)，名义进给 100 mm/min。
///
/// @note 段长 **100 mm 逐位精确**（轴对齐 ⇒ 无开方误差）⇒ 合法倍率下
///       切削工时可被**逐位**断言（100 mm ÷ 100 mm/min = 60 s）。
/// @param arena 内存池（刀路归属之）
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeLineToolpath(XnArena* arena, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    const XnMove m0 = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
    const XnMove m1 = MakeFeedMove(100.0, 0.0, 0.0, 100.0);
    st = XnToolpath_Push(tp, &m0);
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m1);
    }
    if (st != XN_OK) {
        return st;
    }
    *out = tp;
    return XN_OK;
}

/// 构造**单位化的**刀尖 / 工件参考系（z = +Z，x = +X，y = +Y）。
///
/// @note `XnMachine_Create` 的链校验要求**刀尖参考系**的 z **单位**、x **非零**
///       （D-35）⇒ 零初始化会**创建即拒** ⇒ 这里给足合法值。
XnFrame BaseMachineFrame()
{
    XnFrame f;
    memset(&f, 0, sizeof(f));
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 构造合法的机床选项（三轴机；各用例只改自己关心的字段）。
///
/// @note 三轴机（`XN_KIN_3AXIS`）：关节数 3、**全为平移**、构型声明相符 ⇒
///       `XnMachine_Create` 接受（05 篇 §3.1）。工件坐标系留全零 ⇒ 归一为机床系。
///       **本波（W153）用得上它**：机床默认进给倍率的**写入面**是
///       `XnMachine_SetOverride`（`Machine.h`），而仿真侧的回落要读的就是它。
XnMachineOpts BaseMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W153_MACHINE";
    o.chain.nJoints = 3;
    for (int32_t i = 0; i < 3; ++i) {   // 遍历按索引升序（确定性）
        XnJoint j;
        memset(&j, 0, sizeof(j));
        j.type = XN_JOINT_LINEAR;
        j.dir = XnVec3{ 0.0, 0.0, 0.0 };
        j.dir.x = (i == 0) ? 1.0 : 0.0;
        j.dir.y = (i == 1) ? 1.0 : 0.0;
        j.dir.z = (i == 2) ? 1.0 : 0.0;
        j.origin = XnVec3{ 0.0, 0.0, 0.0 };
        j.minT = -500.0;
        j.maxT = 500.0;
        o.chain.joints[i] = j;
    }
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseMachineFrame();
    o.chain.partFrame = BaseMachineFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.spindle.orientable = 1;
    o.spindle.taper = 40;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    o.atc.random = 0;
    return o;
}

/// 跑一次**门面** `XnSim_Run` 并回传**切削工时**（只测进给倍率这条轴）。
///
/// @param part        分区号（机床句柄须属此分区）
/// @param tp          刀路
/// @param mach        机床句柄（`XN_HANDLE_NULL` = 无机床）
/// @param feedOverride 仿真选项里的进给倍率（`<= 0` = 取机床默认；`> 0` = 显式因子）
/// @param outSt       接收状态码
/// @return 切削工时（s）
double FacadeCutTime(int32_t part, const XnToolpath* tp, XnHandle mach,
                     double feedOverride, XnStatus* outSt)
{
    XnSimOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    o.feedOverride = feedOverride;
    XnSimReport rep;
    memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    const XnStatus st = XnSim_Run(part, XN_HANDLE_NULL, tp, mach, &o, nullptr, &rep);
    *outSt = st;
    return rep.cutTimeSec;
}

/// 跑一次**直调** `XnSimTime_Compute` 并回传**切削工时**（时间层路径）。
///
/// @note 直调入口**自带** `opts->mach` ⇒ 既有实现**已经**在 `0` 时回落机床默认
///       （`src/Sim/Time.cpp` 的 `sPrepareTime`）⇒ 它是"门面 vs 直调"对照的另一半。
double DirectCutTime(int32_t part, const XnToolpath* tp, XnHandle mach,
                     double feedOverride, XnStatus* outSt)
{
    XnSimTimeOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
    o.feedOverride = feedOverride;
    o.mach = mach;
    XnSimTimeBreakdown bd;
    memset(&bd, 0, sizeof(bd));
    bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
    const XnStatus st = XnSimTime_Compute(part, &o, tp, &bd);
    *outSt = st;
    return bd.cutTimeSec;
}

/// 造一条**"切削 + 快移 + 换刀"**的刀路（各段长 **100 mm 逐位精确**）。
///
/// @note 结构：`move0` = FEED @ (0,0,0) 刀号 1；`move1` = FEED @ (100,0,0)
///       刀号 1；`move2` = RAPID @ (200,0,0) 刀号 2。
///       ⇒ 切削长 100 mm、快移长 100 mm、换刀 **2** 次（刀号 1→2，含首次
///       0→1 的一次）；无机床 ⇒ 定向次数 0；`settleOn*` 全 0 ⇒ 稳定事件 0。
/// @param arena 内存池（刀路归属之）
/// @param out   接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeMixedToolpath(XnArena* arena, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    XnMove m0 = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
    m0.tool = 1;
    XnMove m1 = MakeFeedMove(100.0, 0.0, 0.0, 100.0);
    m1.tool = 1;
    XnMove m2 = MakeFeedMove(200.0, 0.0, 0.0, 0.0);
    m2.kind = XN_MOVE_RAPID;
    m2.tool = 2;
    st = XnToolpath_Push(tp, &m0);
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m1);
    }
    if (st == XN_OK) {
        st = XnToolpath_Push(tp, &m2);
    }
    if (st != XN_OK) {
        return st;
    }
    *out = tp;
    return XN_OK;
}

/// 查诊断环形缓冲里**有没有**提到指定关键字的记录。
///
/// @param key 关键字（如 "feedOverride"）
/// @return 命中条数
int32_t CountDiagMentioning(const char* key)
{
    XnDiagRecord buf[64];
    int32_t n = 0;
    int32_t dropped = 0;
    if (XnDiag_Read(buf, 64, &n, &dropped) != XN_OK) {
        return 0;
    }
    int32_t hits = 0;
    for (int32_t i = 0; i < n; ++i) {
        if (buf[i].msg != nullptr && strstr(buf[i].msg, key) != nullptr) {
            hits += 1;
        }
    }
    return hits;
}

/// 非有限浮点样本（D-94 的"坏值"全集：NaN / +Inf / −Inf；**逐个**喂不抽样）。
///
/// @param b 样本序号（0 = NaN；1 = +Inf；2 = −Inf）
/// @return 样本值
double kBadFloat(int b)
{
    if (b == 0) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    return (b == 1) ? std::numeric_limits<double>::infinity()
                    : -std::numeric_limits<double>::infinity();
}

/// 实体表夹具：上下文 + 分区（分区即锁域；实体创建要求调用线程已绑定分区）。
struct XnTestPartition
{
    XnContext*   ctx = nullptr;  ///< 引擎上下文
    XnPartition* part = nullptr; ///< 分区
    int32_t      id = 0;         ///< 分区号（实体创建入口按分区号校验绑定关系）
};

/// 建立夹具：创建上下文与分区，并把分区绑定到当前线程。
bool SetupPartition(XnTestPartition* f)
{
    if (XnContext_Create(nullptr, &f->ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(f->ctx, &f->part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(f->part, &f->id) != XN_OK) {
        return false;
    }
    return XnThread_Bind(f->part) == XN_OK;
}

/// 拆夹具：解绑线程、销毁分区与上下文。
void TeardownPartition(XnTestPartition* f)
{
    XnThread_Unbind();
    if (f->part != nullptr) {
        XnStore_DestroyPartition(f->part);
        f->part = nullptr;
    }
    if (f->ctx != nullptr) {
        XnContext_Destroy(f->ctx);
        f->ctx = nullptr;
    }
}

/// 构造合法的刀具选项（直径 10 mm 的平底铣刀；带名称）。
XnToolOpts BaseToolOpts()
{
    XnToolOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
    o.number = 1;
    o.kind = XN_TOOL_MILL;
    o.geom = XN_GEOM_FLAT;
    o.dia = 10.0;
    o.cornerR = 0.0;
    o.fluteLen = 30;
    o.fluteZ = 3;
    o.shankDia = 0.0;         // 0 = 默认取刃径
    o.fluteToHolder = 0.0;    // 0 = 默认取刃长
    o.maxVc = 0.0;            // <= 0 = 不限
    o.maxFz = 0.0;            // <= 0 = 不限
    o.name = "W74_TOOL";
    return o;
}

/// 造一条 **n 条连续 FEED 切削 Move** 的直刀路（名义进给 100 mm/min）。
///
/// @note 相邻 Move 相距 100 mm ⇒ 段长 100 mm；第 1 条的段长为 0（无前驱）。
///       **每一条 FEED 都是"参与切削"的 Move** ⇒ 逐 Move 判据会命中**每一条**。
/// @param arena  内存池（刀路归属之）
/// @param nMoves 切削 Move 条数（>= 1）
/// @param out    接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeMultiFeedToolpath(XnArena* arena, int32_t nMoves, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove mv = MakeFeedMove(static_cast<double>(i) * 100.0, 0.0, 0.0, 100.0);
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一条**带工位标记**的刀路（`XN_LINK_STATION`；FEED 切削 Move）。
///
/// @note **标记归属**：第 j 个标记**开启**第 j 个工位（0 起）⇒ **标记本身属
///       该工位**；**第一个标记之前**的那段刀位归**第 0 工位**（与门面
///       `XnSim_RunStations` **同一份判据**：`src/Sim/StationIndex.h`）。
/// @note 相邻 Move 相距 100 mm（轴对齐 ⇒ 段长 **100 mm 逐位精确**）；第 1 条的
///       段长为 0（无前驱）⇒ 名义进给 100 mm/min 时每段工时 **60 s 逐位精确**。
/// @param arena   内存池（刀路归属之）
/// @param nMoves  刀路里的 Move 条数（>= 1）
/// @param marks   标记所在的 Move 下标（**升序**；可空 = 无标记）
/// @param nMarks  标记数（0 = 无标记 ⇒ 整条刀路归**工位 0**，工位数 = 1）
/// @param out     接收刀路指针
/// @return `XN_OK`；分配或写入失败时返回相应状态码
XnStatus MakeStationToolpath(XnArena* arena, int32_t nMoves, const int32_t* marks,
                             int32_t nMarks, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        XnMove mv = MakeFeedMove(static_cast<double>(i) * 100.0, 0.0, 0.0, 100.0);
        for (int32_t k = 0; k < nMarks; ++k) {
            if (marks[k] == i) {
                mv.link = XN_LINK_STATION;
            }
        }
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 把实体表里那把刀的**刀径改成给定值**（**测试专用**：模拟"绕过写入门守卫
/// 的调用方"）。
///
/// @note `XnTool_Create` **拒**非有限 `dia`（W57 的 D-94 守卫）⇒ **公共 API
///       造不出**这个场景；本用例要验的是**读边界**上的纵深防御 ⇒ 直接改写
///       实体表载荷。**偏移不写死**：刀具实体的名称缓冲**紧随载荷结构之后**
///       ⇒ 由"`name` 指针 − 载荷首地址 − `sizeof(XnTool)`"反推出 `XnTool`
///       子对象在载荷内的首地址（`sizeof(XnTool)` 来自**公共头**）⇒ 载荷布局
///       若变，本函数**返回 `XN_BAD_PARAM` 而不改写**（自检在写入前）。
/// @param part   分区（实体表所在）
/// @param h      刀具句柄
/// @param badDia 要写入的刀径
/// @return `XN_OK`；定位失败或布局无法反推时返回相应状态码
XnStatus CorruptToolDia(XnPartition* part, XnHandle h, double badDia)
{
    void* raw = nullptr;
    XnStatus st = XnStore_Lookup(part, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnTool tool;
    memset(&tool, 0, sizeof(tool));
    st = XnTool_Ask(h, &tool);
    if (st != XN_OK) {
        return st;
    }
    if (tool.name == nullptr) {
        return XN_BAD_PARAM;   // 名称为空 ⇒ 无法反推偏移（本夹具必带名称）
    }
    const char* base = static_cast<const char*>(raw);
    const ptrdiff_t off = (tool.name - base) - static_cast<ptrdiff_t>(sizeof(XnTool));
    if (off < 0 || off > 64) {
        return XN_BAD_PARAM;   // 反推出的偏移越界 ⇒ 不写脏
    }
    XnTool* stored = reinterpret_cast<XnTool*>(const_cast<char*>(base) + off);
    if (stored->dia != tool.dia) {
        return XN_BAD_PARAM;   // 反推错位 ⇒ **不写脏**，直接失败（调用方自检会红）
    }
    stored->dia = badDia;
    return XN_OK;
}

}  // namespace

// ── L9-④ 进给倍率的有限性判据（D-89 ③）─────────────────────────────────────
XN_TEST(Unit, SimTimeFeedOverride)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    const XnMove mv = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
    const double kNan = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();
    const double kHundred = 100.0;
    const double kSixty = 60.0;
    const double kZero = 0.0;
    const double kSentinel = -12345.0;

    /* ── ① 旧入口：`feedOverride = +Inf` ⇒ 返回 **NaN**（不是 inf、不是 0）───
     *    pristine 树此处返回 `inf` ⇒ 段长/inf = 0 ⇒ **工时静默低估为 0**。 */
    {
        int32_t capped = 7;  // 哨兵：出参应被清零，不留调用方的旧值
        const double r = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, kInf, &capped);
        XN_CHECK_TRUE(std::isnan(r));
        XN_CHECK_TRUE(BitsOf(&r) != BitsOf(&kInf));
        XN_CHECK_TRUE(BitsOf(&r) != BitsOf(&kHundred));
        XN_CHECK_EQ(capped, 0);
        XN_NOTE("old(+Inf) => %.17g (isnan=1)", r);
    }

    /* ── ② 旧入口：`feedOverride = NaN` ⇒ 返回 **NaN**（不再被静默当作 1.0）──
     *    pristine 树此处返回 `100.0`（`NaN > 0.0` 为假 ⇒ 倍率被当作 1.0）。 */
    {
        int32_t capped = 7;
        const double r = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, kNan, &capped);
        XN_CHECK_TRUE(std::isnan(r));
        XN_CHECK_TRUE(BitsOf(&r) != BitsOf(&kHundred));
        XN_CHECK_EQ(capped, 0);
        XN_NOTE("old(NaN) => %.17g (isnan=1; pristine 树此处为 100)", r);
    }

    /* ── ③ 旧入口：**合法**倍率逐位不变（pristine 树的钉死值）──────────────
     *    0 / 负数 = "不覆盖"（不缩放）；0.5 / 2.0 = 正常倍率；两端极值 = 量级锚点。 */
    {
        struct Case {
            double  ov;
            double  want;
            const char* what;
        };
        const Case cases[] = {
            {0.0,    100.0, "0（不覆盖）"},
            {1.0,    100.0, "1（不缩放）"},
            {0.5,     50.0, "0.5"},
            {2.0,    200.0, "2"},
            {-1.0,   100.0, "-1（不覆盖）"},
        };
        const int32_t n = static_cast<int32_t>(sizeof(cases) / sizeof(cases[0]));
        for (int32_t i = 0; i < n; ++i) {  // 遍历按索引升序（确定性）
            int32_t capped = 0;
            const double r = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr,
                                                     cases[i].ov, &capped);
            XN_CHECK_TRUE(BitsOf(&r) == BitsOf(&cases[i].want));
            XN_NOTE("old(ov=%.17g) => %.17g [%s]", cases[i].ov, r, cases[i].what);
        }
        /* 量级锚点：两端极值**只比相对量级**（1e-300 / 1e300 的乘积不逐位钉死，
         * 但两入口必须逐位相同 ⇒ 见 ④ 的逐位对照）。 */
        {
            int32_t capped = 0;
            const double lo = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, 1e-300, &capped);
            const double hi = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, 1e300, &capped);
            XN_CHECK_TRUE(lo > 0.0);
            XN_CHECK_TRUE(hi > 1e300);
            XN_NOTE("old(ov=1e-300) => %.17g ; old(ov=1e300) => %.17g", lo, hi);
        }
    }

    /* ── ④ 新入口：非有限 ⇒ `XN_BAD_PARAM`，且出参**逐字节未改写**（哨兵）── */
    {
        double out = -12345.0;
        int32_t capped = 7;
        uint64_t bitsBefore = BitsOf(&out);
        XnDiag_Clear();
        const XnStatus st = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr, kInf,
                                                      &capped, &out);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        /* 失败路径**不改写调用方出参**：`out` 逐字节未动、`capped` 逐字节未动 */
        XN_CHECK_TRUE(BitsOf(&out) == bitsBefore);
        XN_CHECK_EQ(capped, 7);
        XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&kSentinel));
        /* NaN 倍率同判据 */
        double out2 = -12345.0;
        int32_t capped2 = 7;
        const XnStatus st2 = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr, kNan,
                                                       &capped2, &out2);
        XN_CHECK_STATUS_EQ(st2, XN_BAD_PARAM);
        XN_CHECK_TRUE(BitsOf(&out2) == BitsOf(&kSentinel));
        XN_CHECK_EQ(capped2, 7);
    }

    /* ── ⑤ 新入口：合法 ⇒ `XN_OK`，且 `*out` 与旧入口**逐位相同** ────────── */
    {
        const double ovs[] = {0.0, 1.0, 0.5, 2.0, -1.0, 1e-300, 1e300};
        const int32_t n = static_cast<int32_t>(sizeof(ovs) / sizeof(ovs[0]));
        for (int32_t i = 0; i < n; ++i) {
            int32_t cappedOld = 0;
            const double old = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr,
                                                      ovs[i], &cappedOld);
            double out = -1.0;
            int32_t cappedNew = 7;
            const XnStatus st = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr,
                                                          ovs[i], &cappedNew, &out);
            XN_CHECK_STATUS(st);
            XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&old));
            XN_CHECK_EQ(cappedNew, cappedOld);
        }
    }

    /* ── ⑥ 新入口的其它失败情形：照旧入口的既有语义 ───────────────────────
     *    · `out == nullptr` ⇒ 无处交付 ⇒ `XN_BAD_PARAM`（不写任何出参）；
     *    · `mv == nullptr` ⇒ 旧入口返回 0（"无 Move ⇒ 无进给"）⇒ 新入口
     *      同样**成功**并交付 0（语义**平移**，不是改判）。 */
    {
        const XnStatus st = XnSimTime_EffectiveFeedEx(&mv, nullptr, nullptr, 1.0,
                                                      nullptr, nullptr);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        double out = -1.0;
        XN_CHECK_STATUS(XnSimTime_EffectiveFeedEx(nullptr, nullptr, nullptr, 1.0,
                                                  nullptr, &out));
        XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&kZero));
    }

    /* ── ⑦ 诊断落点：旧入口**发诊断**（它没有状态码通道，诊断是唯一出口）── */
    {
        XnDiag_Clear();
        int32_t capped = 0;
        const double r = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, kInf, &capped);
        XN_CHECK_TRUE(std::isnan(r));
        XN_CHECK_TRUE(CountDiagMentioning("feedOverride") >= 1);
        XN_NOTE("diag records mentioning feedOverride: %d",
                static_cast<int>(CountDiagMentioning("feedOverride")));
    }

    /* ── ⑧ 刀具侧（`XnTool`）的浮点入参（D-94 第三类）：`tool->dia` 非有限 ──
     *    **现象**——`tool` 是**结构体指针** ⇒ 浮点藏在签名之外。恒线速段的
     *    进给反算读 `tool->dia`（`f_rpm = π·D·n/1000`）⇒ 非有限时
     *    `tool->dia > 0.0` 恒 false ⇒ **恒线速封顶判据被静默跳过**（实际进给
     *    退化为名义进给 ⇒ 该段工时被**系统性低估** ⇒ 进报价与排程）。
     *    pristine 树：旧入口返回**名义进给**（一个"看起来合理"的错数），
     *    新入口返回**成功码**并交付该错数。
     *    修复后：旧入口（无错误码通道）沿 D-89 ③ 的既定口径**返回 NaN**；
     *    新入口 `…Ex` 返回 `XN_BAD_PARAM` 且**失败不改写出参**。 */
    {
        /* 恒线速段：名义进给 1000 mm/min、转速 3000 rpm ⇒ 有效刀径 D=10 时
         * `f_rpm = π·10·3000/1000 = 94.24777960769379` < 1000 ⇒ **会被封顶**。 */
        XnMove surf = MakeFeedMove(0.0, 0.0, 0.0, 1000.0);
        surf.speedMode = XN_SPEED_SURFACE;
        surf.rpm = 3000.0;
        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 10.0;                       // 合法刀径 ⇒ 封顶生效
        tool.fluteLen = 30.0;
        tool.fluteZ = 3.0;
        tool.shankDia = 10.0;
        tool.wearR = 0.0;

        /* 合法刀径 ⇒ 封顶生效（实际进给 = f_rpm，且 `capped` 置位） */
        {
            int32_t capped = 0;
            const double r = XnSimTime_EffectiveFeed(&surf, &tool, nullptr, 1.0, &capped);
            XN_CHECK_EQ(capped, 1);
            XN_CHECK_TRUE(r < 1000.0);
            XN_NOTE("旧入口·合法刀径 ⇒ 实际进给 %.17g（封顶置位）", r);
        }

        /* 坏刀径（NaN / +Inf / −Inf）⇒ 旧入口返回 **NaN**（pristine：返回名义
         * 进给 1000.0 ⇒ 封顶判据被静默跳过 ⇒ 工时低估）。 */
        for (int b = 0; b < 3; ++b) {
            XnTool bad = tool;
            bad.dia = kBadFloat(b);
            int32_t capped = 7;
            const double r = XnSimTime_EffectiveFeed(&surf, &bad, nullptr, 1.0, &capped);
            XN_CHECK_TRUE(std::isnan(r));
            XN_CHECK_TRUE(BitsOf(&r) != BitsOf(&kHundred));
            XN_CHECK_EQ(capped, 0);
            XN_NOTE("旧入口·刀径坏值 ⇒ %.17g (isnan=1; pristine 树此处为 1000)", r);
        }

        /* 新入口 `…Ex`：坏刀径 ⇒ `XN_BAD_PARAM` 且出参**逐字节未改写**（哨兵） */
        for (int b = 0; b < 3; ++b) {
            XnTool bad = tool;
            bad.dia = kBadFloat(b);
            double out = kSentinel;
            int32_t capped = 7;
            const uint64_t bitsBefore = BitsOf(&out);
            const XnStatus st = XnSimTime_EffectiveFeedEx(&surf, &bad, nullptr, 1.0,
                                                          &capped, &out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(BitsOf(&out) == bitsBefore);
            XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&kSentinel));
            XN_CHECK_EQ(capped, 7);
        }

        /* 合法刀径 ⇒ 两入口**逐位相同**（封顶判据仍照常生效） */
        {
            int32_t cappedOld = 0;
            const double old = XnSimTime_EffectiveFeed(&surf, &tool, nullptr, 1.0,
                                                       &cappedOld);
            double out = -1.0;
            int32_t cappedNew = 7;
            XN_CHECK_STATUS(XnSimTime_EffectiveFeedEx(&surf, &tool, nullptr, 1.0,
                                                      &cappedNew, &out));
            XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&old));
            XN_CHECK_EQ(cappedNew, cappedOld);
            XN_CHECK_EQ(cappedNew, 1);
        }

        /* 诊断落点：旧入口对坏刀径**发诊断**（它没有状态码通道） */
        {
            XnDiag_Clear();
            XnTool bad = tool;
            bad.dia = kNan;
            int32_t capped = 0;
            const double r = XnSimTime_EffectiveFeed(&surf, &bad, nullptr, 1.0, &capped);
            XN_CHECK_TRUE(std::isnan(r));
            XN_CHECK_TRUE(CountDiagMentioning("tool->dia") >= 1);
        }
    }

    /* ── ⑨ 总工时 before/after：倍率 `+Inf` ⇒ 0（静默低估）⇒ **NaN** ─────
     *    pristine 树：段长/inf = 0 ⇒ 总工时 **0.0**（一个"看起来合理"的错数，
     *    它会进报价与排程，代价到车间才结算）。
     *    修复后：有效进给非有限 ⇒ 该段工时**未知** ⇒ 显式传播 NaN。 */
    {
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(MakeLineToolpath(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);

        /* 合法倍率 ⇒ 总工时逐位精确（100 mm ÷ 100 mm/min = 60 s） */
        {
            XnSimTimeOpts opts;
            memset(&opts, 0, sizeof(opts));
            opts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
            opts.feedOverride = 1.0;
            XnSimTimeBreakdown bd;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XN_CHECK_STATUS(XnSimTime_Compute(0, &opts, tp, &bd));
            XN_CHECK_TRUE(BitsOf(&bd.totalTimeSec) == BitsOf(&kSixty));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_TRUE(BitsOf(&bd.materialCutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_EQ(bd.nCutMoves, 2);
            XN_CHECK_TRUE(BitsOf(&bd.cutLength) == BitsOf(&kHundred));
        }

        /* 非有限倍率 ⇒ 切削工时与总工时**显式失真**为 NaN */
        {
            XnSimTimeOpts opts;
            memset(&opts, 0, sizeof(opts));
            opts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
            opts.feedOverride = kInf;
            XnSimTimeBreakdown bd;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &opts, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.cutTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.materialCutTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.minActualFeed));
            /* **W146 补的回归护栏**：进给统计量**两个**都必须显式失真 ⇒
             * `avgActualFeed` 与 `minActualFeed` **同款**为 NaN（一个坏进给 ⇒
             * 整份进给统计都不可信）。本断言在 W146 的重构中**真的红过一次**
             * （重构时 `avgActualFeed` 漏了 `feedSampleUnknown ⇒ NaN` 这条覆盖
             * ⇒ 它给出 0.0 = "平均进给是 0" ⇒ 一个**看起来合理**的错数）⇒
             * 由 pristine 树与本树的 **A/B 逐位对照**发现（`build/wave/
             * w146_ab_compare.cpp`）。**不得**再删。 */
            XN_CHECK_TRUE(std::isnan(bd.avgActualFeed));
            /* **长度**仍如实给出（长度是已知量，不因工时未知而丢失） */
            XN_CHECK_TRUE(BitsOf(&bd.cutLength) == BitsOf(&kHundred));
            XN_CHECK_EQ(bd.nCutMoves, 2);
            XN_CHECK_TRUE(CountDiagMentioning("feedOverride") >= 1);
            XN_NOTE("Compute(ov=+Inf) => totalTimeSec=%.17g cutTimeSec=%.17g "
                    "minActualFeed=%.17g", bd.totalTimeSec, bd.cutTimeSec,
                    bd.minActualFeed);
        }
    }

    /* ── ⑩ `XnSimTime_Compute` 的其余四项全局浮点入参（W70）─────────────────
     *    口径与 W55 的 `feedOverride` **同源**：**逐项一条诊断** + **相应工时
     *    显式 NaN**（不夹 0 / 不夹 1.0）。pristine 树（修复前）的实测行为：
     *      · `rapidOverride = +Inf` ⇒ 快移倍率无穷 ⇒ `段长/inf = 0` ⇒ **快移
     *        工时被静默算成 0**（该段 1.2 s **整段丢失** ⇒ 总工时低估）；
     *      · `rapidRateMmPerMin = NaN` ⇒ `rapidRate > kTimeEps` 恒假 ⇒ **整段
     *        快移工时被静默漏算**（同上）；
     *      · `toolChangeSec = +Inf` ⇒ 换刀段工时 = `+Inf` ⇒ **总工时 = 无穷大**。
     *    修复后：对应段工时**显式 NaN** ⇒ 总工时 NaN ⇒ **这份工时不可用于
     *    报价**；**仍可算的段照常如实给出**（不因一段坏就丢掉全部）。 */
    {
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(MakeMixedToolpath(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);

        const double kSix = 6.0;      // 换刀 2 次 × 3 s
        const double kOneTwo = 1.2;   // 快移 100 mm @ 5000 mm/min

        XnSimTimeOpts base;
        memset(&base, 0, sizeof(base));
        base.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        base.feedOverride = 1.0;
        base.rapidRateMmPerMin = 5000.0;
        base.rapidOverride = 1.0;
        base.toolChangeSec = 3.0;
        base.orientSec = 2.0;

        XnSimTimeBreakdown bd;
        memset(&bd, 0, sizeof(bd));
        bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));

        /* ── 合法基准（**逐位钉死**）：切削 100 mm @ 100 mm/min = 60 s；快移
         *    100 mm @ 5000 mm/min = 1.2 s；换刀 2 次 × 3 s = 6 s；定向 0 次
         *    （无机床 ⇒ 不可定向）⇒ 0 s；稳定事件 0 ⇒ 0 s。 */
        XN_CHECK_STATUS(XnSimTime_Compute(0, &base, tp, &bd));
        XN_CHECK_EQ(bd.nMoves, 3);
        XN_CHECK_EQ(bd.nCutMoves, 2);
        XN_CHECK_EQ(bd.nRapidMoves, 1);
        XN_CHECK_EQ(bd.nToolChanges, 2);
        XN_CHECK_EQ(bd.nOrientEvents, 0);
        XN_CHECK_EQ(bd.nSettleEvents, 0);
        XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
        XN_CHECK_TRUE(BitsOf(&bd.materialCutTimeSec) == BitsOf(&kSixty));
        XN_CHECK_NEAR(bd.rapidTimeSec, kOneTwo, 1e-12, "快移 100 mm @ 5000 mm/min = 1.2 s");
        XN_CHECK_TRUE(BitsOf(&bd.toolChangeTimeSec) == BitsOf(&kSix));
        XN_CHECK_TRUE(BitsOf(&bd.orientTimeSec) == BitsOf(&kZero));
        XN_CHECK_NEAR(bd.totalTimeSec, 67.2, 1e-12, "总工时 = 60 + 6 + 0 + 1.2 + 0");
        /* **逐位指纹**：合法路径的产出逐位打印 ⇒ pristine 树与本树的这一行
         * **逐字节相同** ⇒ 即"合法入参逐位不变"的可执行证据。 */
        XN_NOTE("legal-fingerprint: cut=%.17g rapid=%.17g toolchg=%.17g orient=%.17g "
                "total=%.17g", bd.cutTimeSec, bd.rapidTimeSec, bd.toolChangeTimeSec,
                bd.orientTimeSec, bd.totalTimeSec);

        /* ── ⑩-a `rapidOverride = +Inf` ⇒ 快移工时**显式 NaN**（pristine：0）── */
        {
            XnSimTimeOpts o = base;
            o.rapidOverride = kInf;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &o, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.rapidTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_TRUE(BitsOf(&bd.toolChangeTimeSec) == BitsOf(&kSix));
            XN_CHECK_TRUE(BitsOf(&bd.rapidLength) == BitsOf(&kHundred));
            XN_CHECK_EQ(CountDiagMentioning("rapidOverride"), 1);
            XN_CHECK_EQ(CountDiagMentioning("rapidRateMmPerMin"), 0);
            XN_NOTE("rapidOverride=+Inf => rapidTimeSec=%.17g totalTimeSec=%.17g "
                    "(pristine 树：0 / 66)", bd.rapidTimeSec, bd.totalTimeSec);
        }

        /* ── ⑩-b `rapidRateMmPerMin = NaN` ⇒ 快移工时**显式 NaN**（pristine：0）─ */
        {
            XnSimTimeOpts o = base;
            o.rapidRateMmPerMin = kNan;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &o, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.rapidTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_EQ(CountDiagMentioning("rapidRateMmPerMin"), 1);
            XN_CHECK_EQ(CountDiagMentioning("rapidOverride"), 0);
            XN_NOTE("rapidRateMmPerMin=NaN => rapidTimeSec=%.17g totalTimeSec=%.17g "
                    "(pristine 树：0 / 66)", bd.rapidTimeSec, bd.totalTimeSec);
        }

        /* ── ⑩-c `toolChangeSec = +Inf` ⇒ 换刀工时**显式 NaN**（pristine：inf）─ */
        {
            XnSimTimeOpts o = base;
            o.toolChangeSec = kInf;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &o, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.toolChangeTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_NEAR(bd.rapidTimeSec, kOneTwo, 1e-12, "快移段仍如实给出");
            XN_CHECK_EQ(CountDiagMentioning("toolChangeSec"), 1);
            XN_NOTE("toolChangeSec=+Inf => toolChangeTimeSec=%.17g totalTimeSec=%.17g "
                    "(pristine 树：inf / inf)", bd.toolChangeTimeSec, bd.totalTimeSec);
        }

        /* ── ⑩-d `orientSec = +Inf` ⇒ 定向工时**显式 NaN** ───────────────────
         *    ⚠️ 本项与前三项的**差别在诊断**：无机床 ⇒ 定向次数 0 ⇒ pristine
         *    树的 `+Inf × 0` 已按 IEEE 算出 NaN ⇒ 总量在改前**也是** NaN；
         *    但改前**没有任何诊断** ⇒ 调用方**分辨不出是哪一项坏了**。改后
         *    定向段**显式**为 NaN 且**指名字段**的诊断 1 条。 */
        {
            XnSimTimeOpts o = base;
            o.orientSec = kInf;
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &o, tp, &bd));
            XN_CHECK_TRUE(std::isnan(bd.orientTimeSec));
            XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_EQ(CountDiagMentioning("orientSec"), 1);
            XN_NOTE("orientSec=+Inf => orientTimeSec=%.17g totalTimeSec=%.17g "
                    "(pristine 树同为 nan ⇒ 差别在诊断：改前 0 条 / 改后 1 条)",
                    bd.orientTimeSec, bd.totalTimeSec);
        }

        /* ── ⑩-e 合法入参（0 值 = "用缺省"语义）**逐位不变** ─────────────────── */
        {
            XnSimTimeOpts o = base;
            o.rapidRateMmPerMin = 0.0;  // 0 = 由机床 limit 推导（无机床 ⇒ 无速率）
            o.rapidOverride = 0.0;      // 0 = 用机床默认（无机床 ⇒ 1.0）
            o.toolChangeSec = 0.0;      // 0 = 不计
            o.orientSec = 0.0;          // 0 = 不计
            memset(&bd, 0, sizeof(bd));
            bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
            XnDiag_Clear();
            XN_CHECK_STATUS(XnSimTime_Compute(0, &o, tp, &bd));
            XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kSixty));
            XN_CHECK_TRUE(BitsOf(&bd.rapidTimeSec) == BitsOf(&kZero));
            XN_CHECK_TRUE(BitsOf(&bd.toolChangeTimeSec) == BitsOf(&kZero));
            XN_CHECK_TRUE(BitsOf(&bd.orientTimeSec) == BitsOf(&kZero));
            XN_CHECK_TRUE(BitsOf(&bd.totalTimeSec) == BitsOf(&kSixty));
            XN_CHECK_EQ(CountDiagMentioning("rapid"), 0);
            XN_CHECK_EQ(CountDiagMentioning("toolChangeSec"), 0);
            XN_CHECK_EQ(CountDiagMentioning("orientSec"), 0);
            XN_NOTE("legal-zero-fingerprint: cut=%.17g rapid=%.17g toolchg=%.17g "
                    "orient=%.17g total=%.17g", bd.cutTimeSec, bd.rapidTimeSec,
                    bd.toolChangeTimeSec, bd.orientTimeSec, bd.totalTimeSec);
        }
    }

    /* ── ⑪ Move 载荷侧的浮点守卫（W70）：`mv->feed` / `mv->rpm` / `mv->rpmMax` ──
     *    两个入口的口径**不同且已定**（D-89 ③）：旧入口（**无错误码通道**）⇒
     *    非有限 ⇒ **返回 NaN**（并发一条诊断）；新入口 `…Ex`（**有错误码通道**）
     *    ⇒ 非有限 ⇒ `XN_BAD_PARAM`（**失败不改写调用方出参**）。 */
    {
        XnTool tool;
        memset(&tool, 0, sizeof(tool));
        tool.number = 1;
        tool.geom = XN_GEOM_FLAT;
        tool.dia = 10.0;         // 合法刀径 ⇒ 恒线速封顶**生效**（否则测不到封顶失效）
        tool.fluteLen = 30.0;
        tool.fluteZ = 3.0;
        tool.shankDia = 10.0;

        /* 恒线速基准：名义 1000 mm/min、请求 6000 rpm、封顶 4000 rpm ⇒ 有效
         * 进给 = π·10·4000/1000 = 125.66370614359172（**被封顶** ⇒ capped=1）。 */
        XnMove surf = MakeFeedMove(0.0, 0.0, 0.0, 1000.0);
        surf.speedMode = XN_SPEED_SURFACE;
        surf.rpm = 6000.0;
        surf.rpmMax = 4000.0;

        /* ① `mv->feed` 非有限（NaN / +Inf / −Inf **逐个**喂，不抽样） */
        for (int b = 0; b < 3; ++b) {
            XnMove bad = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
            bad.feed = kBadFloat(b);
            /* 旧入口 ⇒ NaN + 一条诊断（pristine：`+Inf` ⇒ 返回 `inf` ⇒
             *   `段长/inf = 0` ⇒ **工时被静默算成 0**） */
            int32_t capped = 7;
            XnDiag_Clear();
            const double r = XnSimTime_EffectiveFeed(&bad, nullptr, nullptr, 1.0, &capped);
            XN_CHECK_TRUE(std::isnan(r));
            XN_CHECK_EQ(capped, 0);
            XN_CHECK_EQ(CountDiagMentioning("mv->feed 非"), 1);
            /* 新入口 ⇒ `XN_BAD_PARAM` + 出参**逐字节未改写**（哨兵） */
            double out = kSentinel;
            int32_t cappedEx = 7;
            const uint64_t bitsBefore = BitsOf(&out);
            const XnStatus st = XnSimTime_EffectiveFeedEx(&bad, nullptr, nullptr, 1.0,
                                                          &cappedEx, &out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(BitsOf(&out) == bitsBefore);
            XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&kSentinel));
            XN_CHECK_EQ(cappedEx, 7);
            XN_NOTE("mv->feed 坏值 %d => old=%.17g (isnan=1)", b, r);
        }

        /* ② `mv->rpm` 非有限 ⇒ **恒线速封顶判据被静默跳过** ⇒ 工时低估 */
        for (int b = 0; b < 3; ++b) {
            XnMove bad = surf;
            bad.rpm = kBadFloat(b);
            int32_t capped = 7;
            XnDiag_Clear();
            const double r = XnSimTime_EffectiveFeed(&bad, &tool, nullptr, 1.0, &capped);
            XN_CHECK_TRUE(std::isnan(r));
            XN_CHECK_EQ(capped, 0);
            XN_CHECK_EQ(CountDiagMentioning("mv->rpm 非"), 1);
            double out = kSentinel;
            int32_t cappedEx = 7;
            const uint64_t bitsBefore = BitsOf(&out);
            const XnStatus st = XnSimTime_EffectiveFeedEx(&bad, &tool, nullptr, 1.0,
                                                          &cappedEx, &out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(BitsOf(&out) == bitsBefore);
            XN_CHECK_EQ(cappedEx, 7);
            XN_NOTE("mv->rpm 坏值 %d => old=%.17g (isnan=1; pristine 树此处为 "
                    "名义进给或封顶后的值)", b, r);
        }

        /* ③ `mv->rpmMax` 非有限 ⇒ 封顶上限失效 ⇒ 实际进给偏大 ⇒ 工时低估 */
        for (int b = 0; b < 3; ++b) {
            XnMove bad = surf;
            bad.rpmMax = kBadFloat(b);
            int32_t capped = 7;
            XnDiag_Clear();
            const double r = XnSimTime_EffectiveFeed(&bad, &tool, nullptr, 1.0, &capped);
            XN_CHECK_TRUE(std::isnan(r));
            XN_CHECK_EQ(capped, 0);
            XN_CHECK_EQ(CountDiagMentioning("mv->rpmMax 非"), 1);
            double out = kSentinel;
            int32_t cappedEx = 7;
            const uint64_t bitsBefore = BitsOf(&out);
            const XnStatus st = XnSimTime_EffectiveFeedEx(&bad, &tool, nullptr, 1.0,
                                                          &cappedEx, &out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(BitsOf(&out) == bitsBefore);
            XN_CHECK_EQ(cappedEx, 7);
            XN_NOTE("mv->rpmMax 坏值 %d => old=%.17g (isnan=1)", b, r);
        }

        /* ④ 合法载荷 ⇒ 两入口**逐位相同**、封顶照常生效（守卫**不误拒**） */
        {
            int32_t cappedOld = 0;
            const double old = XnSimTime_EffectiveFeed(&surf, &tool, nullptr, 1.0,
                                                       &cappedOld);
            double out = -1.0;
            int32_t cappedNew = 7;
            XN_CHECK_STATUS(XnSimTime_EffectiveFeedEx(&surf, &tool, nullptr, 1.0,
                                                      &cappedNew, &out));
            XN_CHECK_TRUE(BitsOf(&out) == BitsOf(&old));
            XN_CHECK_EQ(cappedOld, 1);
            XN_CHECK_EQ(cappedNew, 1);
            XN_NOTE("legal-surface-fingerprint: feed=%.17g capped=%d", old, cappedOld);
        }
    }

    /* ── ⑪ 裁决③（W74）：`Compute` 的**刀具侧**诊断**上提**到**调用级** ─────────
     *    `tool` 是**每次调用一个**的入参（`opts->tool` 句柄 ⇒ `XnTool_Ask` 取
     *    一次）⇒ 非有限刀径 ⇒ **每次调用一条**诊断，**不是逐 Move 一条**。
     *    pristine 树：逐 Move 发 ⇒ 4 条切削 Move ⇒ **4 条**诊断 ⇒ 诊断环形缓冲
     *    （`XN_DIAG_MAX_RECORDS`）被冲掉 ⇒ **真正的告警被挤掉**（诊断通道整体
     *    失效，比多发几条诊断坏得多）。修复后：**1 条**。
     *    ⚠️ **判别性**：pristine 树此处 `CountDiagMentioning("tool->dia") == 4`
     *    ⇒ 本断言**红**（⇒ 断言是缺陷的判别器，不是"回归保护"）。
     *    ⚠️ **判据与错误码一字不动**（D-102 ①）：工时仍**显式失真为 NaN**
     *    （不是 0、不是 1.0）；`…Ex` 仍报 `XN_BAD_PARAM`（上面 ⑧ 已钉）。 */
    {
        XnTestPartition fx;
        XN_REQUIRE_TRUE(SetupPartition(&fx));

        const XnToolOpts tops = BaseToolOpts();
        XnHandle toolHandle = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTool_Create(fx.id, &tops, &toolHandle));
        XN_REQUIRE_TRUE(toolHandle != XN_HANDLE_NULL);

        /* 实体表里**造不出**非有限刀径（`XnTool_Create` 拒）⇒ 直接改写载荷
         * （**测试专用**的"绕过写入门守卫"场景；偏移由载荷自身反推，不写死）。 */
        XN_CHECK_STATUS(CorruptToolDia(fx.part, toolHandle, kNan));
        {
            XnTool check;
            memset(&check, 0, sizeof(check));
            XN_CHECK_STATUS(XnTool_Ask(toolHandle, &check));
            XN_REQUIRE_TRUE(std::isnan(check.dia));   // 自检：布局失配即红
        }

        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(MakeMultiFeedToolpath(arena, 4, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);

        XnSimTimeOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        opts.feedOverride = 1.0;
        opts.tool = toolHandle;

        XnSimTimeBreakdown bd;
        memset(&bd, 0, sizeof(bd));
        bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
        XnDiag_Clear();
        XN_CHECK_STATUS(XnSimTime_Compute(fx.id, &opts, tp, &bd));

        /* **每次调用一条**（不是逐 Move 一条） */
        XN_CHECK_EQ(CountDiagMentioning("tool->dia"), 1);
        /* 判据与后果**一字不动**：工时仍显式失真为 NaN。 */
        XN_CHECK_TRUE(std::isnan(bd.cutTimeSec));
        XN_CHECK_TRUE(std::isnan(bd.materialCutTimeSec));
        XN_CHECK_TRUE(std::isnan(bd.totalTimeSec));
        XN_CHECK_EQ(bd.nCutMoves, 4);
        XN_NOTE("Compute(tool->dia=NaN, 4 切削 Move) => 刀具侧诊断 %d 条"
                "（pristine 树此处为 4 条 = 切削 Move 数）", CountDiagMentioning("tool->dia"));

        TeardownPartition(&fx);
    }

    /* ── ⑫ 「读枚举判越界」UB（`XnMove.kind` 越界 ⇒ 读它即 UB）──────────────
     *    现象：公共头把 `XnMove.kind` 暴露给宿主 ⇒ 宿主可写入**值域外**的取值 ⇒
     *          引擎**读**该字段即 UB（UBSan：`load of value 99, which is not a
     *          valid value for type 'XnMoveKind'`）。pristine 树：本文件读点的
     *          `sIsCutKind(mv->kind)` 与 `switch (mv->kind)` 都是**按值**读/判 ⇒
     *          **每次调用都是 UB**（不是"只在坏数据下才触发"）。
     *    处置：读点改**按位取值**（`sEnumRaw`）+ **按整数值**判 ⇒ 越界取值走既有
     *          `default` 分支 ⇒ **确定性**；写入门侧的值域收口在
     *          `src/Motion/Toolpath.cpp`（`XnToolpath_Push` 新增守卫）⇒ IR 里
     *          不出现越界枚举。**判据与错误码一字不动**。
     *    注入：**memcpy 按位写** 99（不写 `= 99`——那本身是第二处 UB）。 */
    {
        /* ① 越界 kind 直接喂给旧入口（不经 IR）：走 `default` ⇒ 不参与切削 */
        XnMove bad = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
        const int32_t badRaw = 99;
        memcpy(&bad.kind, &badRaw, sizeof(badRaw));      // **按位**写
        int32_t capped = 7;                               // 哨兵
        const double r = XnSimTime_EffectiveFeed(&bad, nullptr, nullptr, 0.0, &capped);
        XN_CHECK_TRUE(BitsOf(&r) == BitsOf(&kZero));      // 不参与切削 ⇒ 0.0
        XN_CHECK_EQ(capped, 0);                           // 出参哨兵未被改写
        XN_NOTE("out-of-domain kind(99) => %.17g capped=%d（pristine 树此处为 UB）", r, capped);

        /* ② 越界 kind 已入库 ⇒ 工时核算的读点**不得**是 UB。
         *    手法（W73 同款）：**先按合法 kind 入库，再按位改写已入库那条** ⇒
         *    把读点隔离在被测模块内。 */
        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);
        XnMove m0 = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
        XN_CHECK_STATUS(XnToolpath_Push(tp, &m0));
        const XnMove* view = nullptr;
        XN_CHECK_STATUS(XnToolpath_At(tp, 0, &view));
        XN_REQUIRE_TRUE(view != nullptr);
        XnMove* mut = const_cast<XnMove*>(view);          // 容器存的是**非 const** 对象
        memcpy(&mut->kind, &badRaw, sizeof(badRaw));      // **按位**改写已入库那条

        XnSimTimeOpts opts;
        memset(&opts, 0, sizeof(opts));
        opts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        XnSimTimeBreakdown bd;
        memset(&bd, 0, sizeof(bd));
        bd.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
        XN_CHECK_STATUS(XnSimTime_Compute(0, &opts, tp, &bd));
        XN_CHECK_EQ(bd.nMoves, 1);
        XN_CHECK_EQ(bd.nCutMoves, 0);                     // 越界 kind ⇒ 不参与切削
        XN_CHECK_EQ(bd.nRapidMoves, 0);                   // 也不是快移 ⇒ **静默丢弃**
        XN_CHECK_TRUE(BitsOf(&bd.cutTimeSec) == BitsOf(&kZero));
        XN_NOTE("out-of-domain kind in IR => nMoves=%d nCut=%d nRapid=%d cutTime=%.17g",
                bd.nMoves, bd.nCutMoves, bd.nRapidMoves, bd.cutTimeSec);
    }

    /* ── ⑬ 合法 kind 逐个：进给反算的返回值**逐位钉死**（行为不变）──────────
     *    口径：`sIsCutKind` 的切削集合 = {FEED, ARC, HELIX, TROCHOID, LEAD_IN,
     *    LEAD_OUT, DRILL}；RAPID / DWELL / ARC_MORPH 不参与 ⇒ 返回 0.0。
     *    本断言对**合法值**逐位钉死 ⇒ 改前 / 改后**逐位相同**（行为不变证据）。 */
    {
        for (int32_t k = 0; k <= 9; ++k) {
            XnMove mv = MakeFeedMove(0.0, 0.0, 0.0, 100.0);
            const int32_t kindRaw = k;
            memcpy(&mv.kind, &kindRaw, sizeof(kindRaw));  // **按位**写（合法值）
            int32_t capped = 7;
            const double r = XnSimTime_EffectiveFeed(&mv, nullptr, nullptr, 0.0, &capped);
            const bool isCut = (k >= 1 && k <= 7);         // 切削集合（不含 RAPID/DWELL/MORPH）
            if (isCut) {
                XN_CHECK_TRUE(BitsOf(&r) == BitsOf(&kHundred));
            } else {
                XN_CHECK_TRUE(BitsOf(&r) == BitsOf(&kZero));
            }
            XN_CHECK_EQ(capped, 0);
        }
    }

    /* ── ⑭ 逐工位工时分解（`XnSimTime_ComputeStations`；W146 / D-174 裁①）──────
     *    **为什么并入本用例**：新增用例名须经 `tests/Framework/TestMain.cpp` 的
     *    **声明清单**（**不在本组路权**）⇒ 并入**已登记**用例可让判据**本轮即执行**。
     *
     *    **形态**：**引擎侧单遍累加 + 按工位归属**（D-174 裁①）⇒ **一次遍历整条
     *    刀路**，把每条 Move 的段工时记到它**所属的工位**上 ⇒ **不丢任何段**
     *    （宿主侧切片会丢掉被切那条段首条 Move 的**整条**工时）。
     *
     *    ① **不丢段**：Σ 各工位 `cutTimeSec` 与整条 `cutTimeSec` 之差 **≤ 1e-12**
     *       （**不用零容差**：整条是**单**累加器、各工位是**各自**累加器 ⇒
     *       **求和结合律不同** ⇒ 至多差 1 ULP 量级——这是**结构性**的，不是缺陷）。
     *    ② **逐位一致（同一段工时）**：工位里**只有一条**贡献 Move 时，该工位的
     *       `cutTimeSec` **就是**那条 Move 的段工时 ⇒ 可与整条模式**逐位**比对
     *       ⇒ 证明两模式**同一套算法**（**不是"两套近似"**）。
     *    ③ **工位划分与门面逐位一致**：门面 `XnSim_RunStations` 对"工位数与刀路里
     *       的标记数不符"是**显式报错**的 ⇒ 用**本入口算出的工位数**去调门面：
     *       被接受 ⇒ 两侧工位数一致；故意多给 / 少给一个 ⇒ 门面**必须**报
     *       `XN_BAD_PARAM`（**判别性**：证明确有这一判据在把关）。
     *    ④ **两段式契约**：`cap` 不足 ⇒ `XN_OVERFLOW` + `*n` 写**需求数** +
     *       `buf` **不可依赖**；`buf == NULL` ⇒ **只取工位数**；**零标记** ⇒
     *       工位数 = 1（整条归工位 0；与门面**同款**）。
     *    ⑤ **失败路径不改写出参**。
     *    ⑥ **确定性**：同输入两次 ⇒ 逐位相同。 */
    {
        XnSimTimeOpts sOpts;
        memset(&sOpts, 0, sizeof(sOpts));
        sOpts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
        const double kOneTwenty = 120.0;
        const double kOneEighty = 180.0;
        const double kTwoForty = 240.0;

        /* ── 刀路 A：**两个工位标记**（5 条 Move；段长 100 mm 逐位精确）──────
         *    move0 (0,0,0)   NONE     → 工位 0
         *    move1 (100,0,0) STATION  → 工位 0（**第一个标记开启工位 0**）
         *    move2 (200,0,0) NONE     → 工位 0
         *    move3 (300,0,0) STATION  → 工位 1（**第二个标记开启工位 1**）
         *    move4 (400,0,0) NONE     → 工位 1
         *    ⇒ 工位数 = 2；工位 0 = 3 条、工位 1 = 2 条；整条 4 段 × 60 s。 */
        const int32_t marksA[2] = {1, 3};
        XnToolpath* tpA = nullptr;
        XN_CHECK_STATUS(MakeStationToolpath(arena, 5, marksA, 2, &tpA));
        XN_REQUIRE_TRUE(tpA != nullptr);

        XnSimTimeBreakdown wholeA;
        memset(&wholeA, 0, sizeof(wholeA));
        wholeA.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
        XN_CHECK_STATUS(XnSimTime_Compute(0, &sOpts, tpA, &wholeA));
        XN_CHECK_EQ(wholeA.nMoves, 5);
        XN_CHECK_EQ(wholeA.nCutMoves, 5);
        XN_CHECK_TRUE(BitsOf(&wholeA.cutTimeSec) == BitsOf(&kTwoForty));

        XnSimStationTime stA[2];
        memset(stA, 0, sizeof(stA));
        int32_t nStA = 0;
        XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpA, stA, 2, &nStA));
        XN_CHECK_EQ(nStA, 2);
        XN_CHECK_EQ(stA[0].structSize, static_cast<int32_t>(sizeof(XnSimStationTime)));
        XN_CHECK_EQ(stA[0].station, 0);
        XN_CHECK_EQ(stA[1].station, 1);
        XN_CHECK_EQ(stA[0].nMoves, 3);      // 工位 0 = move0 / move1(标记) / move2
        XN_CHECK_EQ(stA[1].nMoves, 2);      // 工位 1 = move3(标记) / move4
        XN_CHECK_EQ(stA[0].nCutMoves, 3);
        XN_CHECK_EQ(stA[1].nCutMoves, 2);
        XN_CHECK_TRUE(BitsOf(&stA[0].cutTimeSec) == BitsOf(&kOneTwenty));
        XN_CHECK_TRUE(BitsOf(&stA[1].cutTimeSec) == BitsOf(&kOneTwenty));

        /* ① **不丢段**：Σ 各工位 = 整条（**绝对容差**，非零容差：求和结合律不同） */
        const double sumCutA = stA[0].cutTimeSec + stA[1].cutTimeSec;
        XN_CHECK_NEAR(sumCutA, wholeA.cutTimeSec, 1.0e-12,
                      "Σ 各工位切削工时 vs 整条（绝对容差 1e-12；求和结合律不同 ⇒ 不用零容差）");
        const double sumTotA = stA[0].totalTimeSec + stA[1].totalTimeSec;
        XN_CHECK_NEAR(sumTotA, wholeA.totalTimeSec, 1.0e-12,
                      "Σ 各工位总工时 vs 整条（绝对容差 1e-12）");
        /* 本例各段 60 s **逐位精确** ⇒ 两者的求和结合律**不产生**差异 */
        XN_CHECK_TRUE(BitsOf(&sumCutA) == BitsOf(&wholeA.cutTimeSec));
        XN_NOTE("stations(A): n=%d s0{moves=%d cut=%.17g} s1{moves=%d cut=%.17g} "
                "sum=%.17g whole=%.17g", nStA, stA[0].nMoves, stA[0].cutTimeSec,
                stA[1].nMoves, stA[1].cutTimeSec, sumCutA, wholeA.cutTimeSec);

        /* ── 刀路 B：**三个工位**；工位 1 / 2 **各只有一条**贡献 Move ───────
         *    ⇒ 每个工位的 `cutTimeSec` **就是**那条 Move 的段工时 ⇒ 可与整条
         *    模式**逐位**比对（**同一段工时逐位相等**的判别性证据）。 */
        const int32_t marksB[3] = {1, 2, 3};
        XnToolpath* tpB = nullptr;
        XN_CHECK_STATUS(MakeStationToolpath(arena, 4, marksB, 3, &tpB));
        XN_REQUIRE_TRUE(tpB != nullptr);
        XnSimTimeBreakdown wholeB;
        memset(&wholeB, 0, sizeof(wholeB));
        wholeB.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
        XN_CHECK_STATUS(XnSimTime_Compute(0, &sOpts, tpB, &wholeB));
        XN_CHECK_TRUE(BitsOf(&wholeB.cutTimeSec) == BitsOf(&kOneEighty));
        XnSimStationTime stB[3];
        memset(stB, 0, sizeof(stB));
        int32_t nStB = 0;
        XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpB, stB, 3, &nStB));
        XN_CHECK_EQ(nStB, 3);
        XN_CHECK_EQ(stB[0].nMoves, 2);
        XN_CHECK_EQ(stB[1].nMoves, 1);
        XN_CHECK_EQ(stB[2].nMoves, 1);
        XN_CHECK_TRUE(BitsOf(&stB[1].cutTimeSec) == BitsOf(&kSixty));
        XN_CHECK_TRUE(BitsOf(&stB[2].cutTimeSec) == BitsOf(&kSixty));

        /* ── ③ 工位划分与门面 `XnSim_RunStations` 逐位一致 ───────────────────
         *    门面把"工位数与刀路里的标记数不符"当**显式错误**（不裁剪、不投影）
         *    ⇒ 用**本入口算出的工位数**去调门面：被接受 ⇒ 两侧一致；多给 / 少给
         *    一个 ⇒ 门面**必须**报 `XN_BAD_PARAM`（**判别性**）。 */
        {
            XnGougeStation gIn[4];
            memset(gIn, 0, sizeof(gIn));
            for (int32_t k = 0; k < 4; ++k) {
                gIn[k].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
                gIn[k].station = k;
                gIn[k].stock = nullptr;        // 缺包络 ⇒ 该工位**不判**（不误判）
                gIn[k].tool = XN_HANDLE_NULL;
            }
            XnGougeStationResult gOut[4];
            memset(gOut, 0, sizeof(gOut));
            XnSimReport gRep;
            memset(&gRep, 0, sizeof(gRep));
            gRep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
            XnSimStationsReq gReq;
            memset(&gReq, 0, sizeof(gReq));
            gReq.structSize = static_cast<int32_t>(sizeof(XnSimStationsReq));
            gReq.part = 0;
            gReq.op = XN_HANDLE_NULL;
            gReq.tp = tpA;
            gReq.mach = XN_HANDLE_NULL;
            gReq.opts = nullptr;
            gReq.stations = gIn;
            gReq.nStations = nStA;            // ← **本入口算出的**工位数
            gReq.stock = nullptr;
            gReq.out = gOut;
            gReq.outCap = 4;
            gReq.rep = &gRep;
            /* 门面**接受**这个工位数（工位数不符 ⇒ 门面报 `XN_BAD_PARAM`） */
            const XnStatus stG = XnSim_RunStations(&gReq);
            XN_CHECK_TRUE(stG != XN_BAD_PARAM);
            XN_CHECK_EQ(gOut[0].station, 0);
            XN_CHECK_EQ(gOut[1].station, 1);
            /* 故意**多给**一个工位 ⇒ 门面**必须**报错（判别性） */
            gReq.nStations = 3;
            XN_CHECK_STATUS_EQ(XnSim_RunStations(&gReq), XN_BAD_PARAM);
            /* 故意**少给**一个工位 ⇒ 门面**必须**报错（判别性） */
            gReq.nStations = 1;
            XN_CHECK_STATUS_EQ(XnSim_RunStations(&gReq), XN_BAD_PARAM);
        }

        /* ── ④ 两段式契约：容量不足 ⇒ `XN_OVERFLOW` + `*n` 写**需求数** ───── */
        {
            XnSimStationTime over[2];
            memset(over, 0, sizeof(over));
            over[0].station = 777;            // 哨兵
            over[0].structSize = 999;         // 哨兵
            int32_t nOver = 4242;             // 哨兵
            XN_CHECK_STATUS_EQ(XnSimTime_ComputeStations(0, &sOpts, tpA, over, 1, &nOver),
                               XN_OVERFLOW);
            XN_CHECK_EQ(nOver, 2);                     // **需求数**（必须写出）
            /* `buf` 内容**不得依赖**（本实现**一个字节都不写**）⇒ 哨兵仍在 */
            XN_CHECK_EQ(over[0].station, 777);
            XN_CHECK_EQ(over[0].structSize, 999);
        }
        /* `buf == NULL` ⇒ **只取工位数**（长度查询；不读机床 / 刀具） */
        {
            int32_t nOnly = 0;
            XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpA, nullptr, 0, &nOnly));
            XN_CHECK_EQ(nOnly, 2);
        }
        /* **零标记** ⇒ 工位数 = 1（整条刀路归**工位 0**；与门面**同款**） */
        {
            XnToolpath* tpC = nullptr;
            XN_CHECK_STATUS(MakeStationToolpath(arena, 3, nullptr, 0, &tpC));
            XN_REQUIRE_TRUE(tpC != nullptr);
            XnSimStationTime stC[1];
            memset(stC, 0, sizeof(stC));
            int32_t nC = 0;
            XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpC, stC, 1, &nC));
            XN_CHECK_EQ(nC, 1);
            XN_CHECK_EQ(stC[0].nMoves, 3);
            XN_CHECK_EQ(stC[0].nCutMoves, 3);
        }

        /* ── ⑤ 失败路径不改写出参（`opts->structSize` 不符 ⇒ `XN_BAD_PARAM`）─ */
        {
            XnSimTimeOpts badOpts;
            memset(&badOpts, 0, sizeof(badOpts));
            badOpts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts)) + 1;
            XnSimStationTime badBuf[2];
            memset(badBuf, 0, sizeof(badBuf));
            badBuf[0].station = 777;
            int32_t nBad = 4242;
            XN_CHECK_STATUS_EQ(XnSimTime_ComputeStations(0, &badOpts, tpA, badBuf, 2, &nBad),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(nBad, 4242);            // 哨兵未被改写
            XN_CHECK_EQ(badBuf[0].station, 777);
        }

        /* ── ⑥ 确定性：同输入两次 ⇒ 逐位相同 ─────────────────────────────── */
        {
            XnSimStationTime d1[2];
            XnSimStationTime d2[2];
            memset(d1, 0, sizeof(d1));
            memset(d2, 0, sizeof(d2));
            int32_t n1 = 0;
            int32_t n2 = 0;
            XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpA, d1, 2, &n1));
            XN_CHECK_STATUS(XnSimTime_ComputeStations(0, &sOpts, tpA, d2, 2, &n2));
            XN_CHECK_EQ(n1, n2);
            for (int32_t k = 0; k < 2; ++k) {
                XN_CHECK_TRUE(BitsOf(&d1[k].cutTimeSec) == BitsOf(&d2[k].cutTimeSec));
                XN_CHECK_TRUE(BitsOf(&d1[k].totalTimeSec) == BitsOf(&d2[k].totalTimeSec));
                XN_CHECK_EQ(d1[k].nMoves, d2[k].nMoves);
                XN_CHECK_EQ(d1[k].nCutMoves, d2[k].nCutMoves);
            }
        }
    }

    /* ── ⑾ W153（D-183 ① ② + 追加裁定 ② + D-187 ①）：**机床默认倍率的回落** ───
     *   契约：机床默认倍率 = **因子**（1.0 = 100%）；唯一写入面 =
     *   `XnMachine_SetOverride`（`Machine.h`）；仿真侧 `opts->feedOverride <= 0`
     *   ⇒ **取机床默认倍率**（兑现 `Sim/Sim.h` 的 "0 = 用机床默认" 承诺）⇒
     *   **与工时层既有归一逐字同款** ⇒ 门面与直调**逐位同款、不再分叉**。
     *   **两条路径并排取证**（追加裁定 ⑤ 的对照表底数）：
     *     · **门面** `XnSim_Run`（**有**机床句柄 ⇒ 本波在此解析最终因子）；
     *     · **直调** `XnSimTime_Compute`（**自带** `opts->mach` ⇒ 既有实现已回落）。
     *   刀路：两段 FEED、第二段 100 mm（名义进给 100 mm/min）⇒ 因子 1.0 时切削
     *   工时 **60 s**、因子 0.5 时 **120 s**、因子 2.0 时 **30 s**。 */
    {
        XnTestPartition fx;
        XN_REQUIRE_TRUE(SetupPartition(&fx));

        XnMachineOpts mo = BaseMachineOpts();
        XnHandle mh = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo, &mh));
        XN_REQUIRE_TRUE(XnHandle_Valid(mh) != 0);

        XnToolpath* tp = nullptr;
        XN_CHECK_STATUS(MakeLineToolpath(arena, &tp));
        XN_REQUIRE_TRUE(tp != nullptr);

        /* 机床默认进给倍率写成 **0.5**（因子）⇒ 回落必须按它缩放。 */
        XnMachineOverride ov;
        memset(&ov, 0, sizeof(ov));
        ov.structSize = static_cast<int32_t>(sizeof(XnMachineOverride));
        ov.feedOverride = 0.5;
        ov.rapidOverride = 1.0;
        XN_CHECK_STATUS(XnMachine_SetOverride(mh, &ov));

        const double kZero = 0.0;
        const double kNeg = -1.0;
        const double kTwo = 2.0;
        const double kSixty = 60.0;
        const double kOneTwenty = 120.0;
        const double kThirty = 30.0;

        /* ①–⑦ **全格取证**：opts ∈ {0, 负数, 正数} × {有机床(默认 0.5), 无机床}
         *   ⇒ **门面**与**直调**两条路径各自的切削工时。**D-187 ①**：负数与 0
         *   **同义**（都取机床默认）⇒ 门面与直调**逐位同款，六个格子全部一致**。
         *   钉法（**比原断言更强**）：除了各自钉住期望工时，**每格都额外断言两条
         *   路径的工时逐位相同**（`BitsOf` 相等）⇒ 任何一格里门面与直调再次分叉
         *   ⇒ 立刻判红。 */
        struct Grid {
            double      opts;        ///< opts->feedOverride
            bool        withMach;    ///< 是否给机床（默认进给倍率 0.5）
            double      wantFacade;  ///< 门面期望切削工时（s）
            double      wantDirect;  ///< 直调期望切削工时（s）
            const char* what;        ///< 格名（同时作断言的容差来源说明）
        };
        const Grid grid[] = {
            {kZero,  true,  kOneTwenty, kOneTwenty, "opts=0 / 有机床(默认0.5)"},
            {kZero,  false, kSixty,     kSixty,     "opts=0 / 无机床"},
            {kNeg,   true,  kOneTwenty, kOneTwenty, "opts=-1 / 有机床(默认0.5)"},
            {kNeg,   false, kSixty,     kSixty,     "opts=-1 / 无机床"},
            {kTwo,   true,  kThirty,    kThirty,    "opts=2 / 有机床(默认0.5)"},
            {kTwo,   false, kThirty,    kThirty,    "opts=2 / 无机床"},
        };
        const int32_t nGrid = static_cast<int32_t>(sizeof(grid) / sizeof(grid[0]));
        for (int32_t i = 0; i < nGrid; ++i) {   // 遍历按索引升序（确定性）
            const XnHandle mach = grid[i].withMach ? mh : XN_HANDLE_NULL;
            XnStatus stF = XN_OK;
            const double tf = FacadeCutTime(fx.id, tp, mach, grid[i].opts, &stF);
            XN_CHECK_STATUS(stF);
            XN_CHECK_NEAR(tf, grid[i].wantFacade, 1.0e-9, grid[i].what);
            XnStatus stD = XN_OK;
            const double td = DirectCutTime(fx.id, tp, mach, grid[i].opts, &stD);
            XN_CHECK_STATUS(stD);
            XN_CHECK_NEAR(td, grid[i].wantDirect, 1.0e-9, grid[i].what);
            /* **跨路径逐位一致**（D-187 ① 的硬判据）：门面与直调**同格同值**。 */
            XN_CHECK_TRUE(BitsOf(&tf) == BitsOf(&td));
            XN_NOTE("对照表 %s => 门面 %.17g / 直调 %.17g（逐位同款）", grid[i].what, tf, td);
        }
        /* ⑧ 逐工位（`XnSimTime_ComputeStations`）同样回落：opts=0 + 机床 ⇒ 120 s。 */
        {
            const int32_t marks[2] = { 0, 1 };
            XnToolpath* tpS = nullptr;
            XN_CHECK_STATUS(MakeStationToolpath(arena, 2, marks, 2, &tpS));
            XN_REQUIRE_TRUE(tpS != nullptr);
            XnSimTimeOpts o;
            memset(&o, 0, sizeof(o));
            o.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
            o.feedOverride = kZero;
            o.mach = mh;
            XnSimStationTime stS[2];
            memset(stS, 0, sizeof(stS));
            int32_t nSt = 0;
            XN_CHECK_STATUS(XnSimTime_ComputeStations(fx.id, &o, tpS, stS, 2, &nSt));
            XN_CHECK_EQ(nSt, 2);
            XN_CHECK_NEAR(stS[1].cutTimeSec, kOneTwenty, 1.0e-9,
                          "逐工位：opts=0 + 机床默认 0.5 ⇒ 工位 1 的 100 mm ⇒ 120 s");
            XN_NOTE("逐工位 opts=0(有机床,默认0.5) => s0.cut=%.17g s1.cut=%.17g",
                    stS[0].cutTimeSec, stS[1].cutTimeSec);
        }
        /* ⑨ 既有断言逐位不变：**未**调用 setter 的新机床（默认 1.0）⇒ 门面
         *    `opts == 0` ⇒ 60 s **逐位**（因子 1.0 的乘法是位精确的）。 */
        {
            XnMachineOpts mo2 = BaseMachineOpts();
            XnHandle mh2 = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo2, &mh2));
            XnStatus st = XN_OK;
            const double t = FacadeCutTime(fx.id, tp, mh2, kZero, &st);
            XN_CHECK_STATUS(st);
            XN_CHECK_TRUE(BitsOf(&t) == BitsOf(&kSixty));
            XN_NOTE("门面 opts=0(有机床,默认1.0=未写) => cutTimeSec=%.17g（逐位 60）", t);
        }

        TeardownPartition(&fx);
    }

    XnArena_Destroy(arena);
}
