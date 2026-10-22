/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestEntities.cpp
 *  模块:   tests / Unit（L2 单元层）/ entities（L2 刀具 + L3 机床实体 + L5 Setup 子层）
 *  职责:   对 src/Tool/Tool.cpp、src/Machine/Machine.cpp 的自洽校验做行为断言，
 *           并（W82）覆盖 src/Setup/Setup.cpp 与 src/Setup/StockQuery.cpp 的
 *           "结构体承载浮点"非有限拒绝契约
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **实体自洽必须在创建期一次性校验**（`Machine.h` 的 @note）：机床定义通常
 *      来自机床厂商表格，错了要立刻发现，不能带着错配置跑完整条刀路。同理，
 *      一把圆角半径超界的刀在几何上是可表达的，却会让包络计算**静默出错**——
 *      故 L2 显式拒绝而不代为修正（`Tool.h` 的 @note）。
 *
 *      **"引擎不替调用方修正非法几何"是本文件的核心判据**：每条非法组合都必须
 *      换来一个错误码，而**不是**一个被悄悄改过的合法值。故本文件对每种非法
 *      组合都断言"返回 XN_TOOL_FAULT / XN_MACH_TOPO_BAD 且不改写句柄出参"。
 *
 *      **段归属不能混**（`Tool.h` 的 @note）：几何不自洽归 TOOL 段；入参本身非法
 *      （刀号 <= 0、枚举越界、structSize 不符）归 BAD_PARAM；而"刀具够不够得进
 *      零件最小内圆角"归 **PREP** 段（`XN_PREP_TOO_FINE`）——那是几何准备阶段
 *      的判据，段归属必须与实际发出阶段一致，否则诊断路由把锅甩给刀具库。
 *
 *      **D-35 的工件坐标系归一**（见《23 篇》）：`XnWcs.frame.z` 为零向量视为
 *      "未设置"⇒ 归一为机床系（故零初始化 `XnMachineOpts` 的调用方不会被拒）；
 *      `z` 非单位或 `x` 为零向量 ⇒ 创建即报 `XN_MACH_TOPO_BAD`。起因是退化坐标系
 *      会让 L8 的坐标变换带缩放或出现零列，外部表现是"所有刀位都不可达"的
 *      **误导性**错误码——真正的原因是机床定义错，不是刀路不可达。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Store.h、
 *           XN/Core/Thread.h、XN/Tool/Tool.h、XN/Machine/Machine.h
 *  导出:   用例 Unit.ToolGeometrySelfConsistency / Unit.ToolEntityRoundTrip /
 *          Unit.MachineChainConsistency / Unit.MachineWcsNormalize /
 *          Unit.MachineCheckJoint
 *  不变量: 非法几何/链/坐标系一律创建期拒绝；失败路径不改写句柄出参
 *  线程:   单线程（测试工具；实体表为分区隔离，本用例单分区单线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev5  W214（D-217 ③）：并入**建机期校验两个洞**的行为断言
 *                    （**并入既有用例** `Unit.MachineChainConsistency`，不新增用例名）：
 *                    ① **跨平移块**的两根旋转轴平行 ⇒ `XN_MACH_TOPO_BAD`
 *                    （C4 的取值范围由「相邻」扩到「链内任意两根」⇒ 退化机床
 *                    建不出来；否则 56/56 目标报 `XN_MACH_LIMIT`——**误导为
 *                    「超行程」，实为拓扑坏**）＋ **合法回归**：同样的跨平移块
 *                    布局、旋转轴**不平行**时 T-H / H-T 仍建机成功（不误杀）；
 *                    ② **构型—链一致性**：`MIXED` 恰 3 根、`MILLTURN` 恰 2 根
 *                    旋转关节 ⇒ 少/多一律 `XN_MACH_TOPO_BAD` ⇒ **建机期契约
 *                    ＝ 求解期契约** ⇒ 造不出**僵尸机床**（建机过、求解恒
 *                    `XN_MACH_TOPO_BAD`）。**失败路径不改写句柄出参**照旧断言。
 *      2026-10-20  rev4  W82：并入 L5 Setup 子层的"**结构体承载浮点**"非有限拒绝
 *                    断言（D-94 第三类；**并入既有用例**，不新增用例名）：①
 *                    `XnSetup_Create` 的毛坯尺寸 `+Inf` ⇒ `XN_BAD_PARAM`、`NaN` ⇒
 *                    `XN_PREP_FAULT`（既有判据与错误码不变，D-102 ①）；②
 *                    `XnStockModel_Create` 的毛坯原点非有限 ⇒ `XN_BAD_PARAM`；
 *                    ③ 残料模型**可写**的 `bbMin` 被注入 `NaN` ⇒ 读它的查询入口
 *                    一律 `XN_BAD_PARAM` + 出参哨兵逐字节未改写（改前：静默答
 *                    "此处无残料" ⇒ 漏料 ⇒ 过切）+ 合法路径**逐位不变**。
 *      2026-10-20  rev3  W66：并入越界枚举值的**判别性断言**（D-109 ③）——按位注入越界值 ⇒ 期望 `XN_BAD_PARAM`、**不崩**、出参未被改写。
 *      2026-10-20  rev1  初版（W27 测试组：L2 刀具 + L3 机床实体的行为断言）
 *      2026-10-20  rev2  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
 *                    `XnToolOpts` 6 个 double 与 `XnMachineOpts` 携带的 double
 *                    （限位表 / 参考系 / 工件坐标系）逐字段拒非有限；**错误码按
 *                    D-102 ① 分工**：既有守卫已覆盖的字段（`dia` / `cornerR` /
 *                    `shankDia` / `maxVc` / `maxFz` ⇒ `XN_TOOL_FAULT`；关节限位
 *                    与主轴功率扭矩 ⇒ `XN_MACH_TOPO_BAD`）**原样保留**，本批新增
 *                    覆盖的字段 ⇒ `XN_BAD_PARAM`；并在 `Unit.MachineCheckJoint`
 *                    内钉住危害证明（`limit.travel[0] = NaN` ⇒ 行程判据静默失效
 *                    ⇒ 超限刀位被判为"在行程内"）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Tool/Tool.h"

#include <limits>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 哨兵句柄：用于证明失败路径**不改写**调用方出参。
constexpr XnHandle kHandleSentinel = static_cast<XnHandle>(-1);

/// 哨兵浮点值（`0x5A5A5A5A5A5A5A5A` 的位型）：用于证明失败路径**不改写**调用方
/// 出参（浮点类出参）。
///
/// @note 用**位型**而非十进制常量 ⇒ 断言可写成 `memcmp` 逐字节比较（浮点相等
///       判据在 `NaN` 上恒假，用 `==` 验不出"出参被写成 NaN"）；该位型是
///       **有限**值（非 `NaN`、非 `±Inf`）⇒ 不会与"非有限入参"的症状混淆。
double SentinelDouble()
{
    const unsigned long long bits = 0x5A5A5A5A5A5A5A5Aull;
    double d = 0.0;
    memcpy(&d, &bits, sizeof(d));
    return d;
}

/// 测试夹具：上下文 + 分区（分区即锁域，实体创建要求调用线程已绑定分区）。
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

/// 构造合法的刀具选项（各用例只改自己关心的字段）。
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
    o.maxFz = 0.0;
    o.name = nullptr;
    return o;
}

/// 构造一个关节。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    j.type = type;
    j.dir = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT = lo;
    j.maxT = hi;
    return j;
}

/// 构造标准刀尖参考系（z = +Z，x = +X）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 构造合法的毛坯定义（盒毛坯：底面中心为原点，局部 Z 取 `[0, h]`）。
///
/// @note 局部约定见 `src/Setup/StockQuery.cpp` 的文件头缺口 ④：原点在**底面
///       中心** ⇒ 10×20×30 的盒毛坯的包围盒是 `(-5,-10,0) .. (5,10,30)`。
XnStock BaseStock()
{
    XnStock s;
    memset(&s, 0, sizeof(s));
    s.type = XN_STOCK_BLOCK;
    s.frame = BaseFrame();
    s.size = XnVec3{ 10.0, 20.0, 30.0 };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 构造合法的机床选项（三轴机为基底；各用例只改自己关心的字段）。
XnMachineOpts BaseMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W27_TEST_MACHINE";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    /* limit.travel 留 0 = 未设置 ⇒ 只受关节自身限位约束（05 篇 §3.3）。 */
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
    /* wcs 留全零 ⇒ D-35 判为"未设置"⇒ 归一为机床系。 */
    return o;
}

} // namespace

// ── L2 刀具几何自洽：六种刀刃剖面的圆角半径约束 ────────────────────────────
XN_TEST(Unit, ToolGeometrySelfConsistency)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnHandle h = kHandleSentinel;

    /* 平底：圆角半径取 0。 */
    XnToolOpts flat = BaseToolOpts();
    flat.geom = XN_GEOM_FLAT;
    flat.cornerR = 0.0;
    XN_CHECK_STATUS(XnTool_Create(fx.id, &flat, &h));
    XN_CHECK_TRUE(XnHandle_Valid(h) != 0);

    /* 球头：圆角半径**必须恰为**直径的一半。
     * 防的回归：球头刀给一个不等于 dia/2 的圆角 ⇒ 球面包络算错，而几何上
     * 完全可表达 ⇒ 刀路偏移在最后才暴露。 */
    XnToolOpts ball = BaseToolOpts();
    ball.geom = XN_GEOM_BALL;
    ball.cornerR = 5.0;           // = dia / 2
    XN_CHECK_STATUS(XnTool_Create(fx.id, &ball, &h));

    ball.cornerR = 4.0;           // < dia / 2 ⇒ 拒绝
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &ball, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    ball.cornerR = 6.0;           // > dia / 2 ⇒ 拒绝（圆角半径不得超过半径）
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &ball, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 球形（成形/雕刻）：与球头同一条约束。 */
    XnToolOpts sphere = BaseToolOpts();
    sphere.geom = XN_GEOM_SPHERE;
    sphere.cornerR = 5.0;
    XN_CHECK_STATUS(XnTool_Create(fx.id, &sphere, &h));
    sphere.cornerR = 3.0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &sphere, &h), XN_TOOL_FAULT);

    /* 牛鼻：圆角半径须落在开区间内（0, dia/2] —— 冻结头不变式为 `<= dia/2`，
     * 而 `Tool.h` 的枚举注释写作 `< dia/2`；**实现按不变式（`<=`）**。
     * ⚠️ 该措辞不一致已在 05 篇 §2.1 / `Tool.h` 枚举注释处登记为待裁项；
     *    本用例按**冻结头不变式**（`<= dia/2`）断言，与实现一致。 */
    XnToolOpts bull = BaseToolOpts();
    bull.geom = XN_GEOM_BULL;
    bull.cornerR = 2.0;           // 区间内部 ⇒ 合法
    XN_CHECK_STATUS(XnTool_Create(fx.id, &bull, &h));

    bull.cornerR = 0.0;           // 零圆角 ⇒ 牛鼻退化为平底 ⇒ 拒绝
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bull, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    bull.cornerR = 5.5;           // > dia / 2 ⇒ 拒绝
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bull, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 盘铣 / 圆环面：圆角半径取 0 合法。 */
    XnToolOpts disc = BaseToolOpts();
    disc.geom = XN_GEOM_DISC;
    disc.cornerR = 0.0;
    XN_CHECK_STATUS(XnTool_Create(fx.id, &disc, &h));
    disc.geom = XN_GEOM_TORUS;
    XN_CHECK_STATUS(XnTool_Create(fx.id, &disc, &h));

    /* 通用不变量：直径 > 0 / 刃长 > 0 / 刃数 > 0 / 刀柄 >= 刃径。 */
    XnToolOpts bad = BaseToolOpts();
    bad.dia = 0.0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    bad = BaseToolOpts();
    bad.fluteLen = 0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_TOOL_FAULT);

    bad = BaseToolOpts();
    bad.fluteZ = 0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_TOOL_FAULT);

    bad = BaseToolOpts();
    bad.shankDia = 5.0;           // 刀柄小于刃径 ⇒ 拒绝
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_TOOL_FAULT);
    XN_CHECK_EQ(h, kHandleSentinel);

    bad = BaseToolOpts();
    bad.shankDia = 12.0;          // 刀柄大于刃径 ⇒ 合法
    XN_CHECK_STATUS(XnTool_Create(fx.id, &bad, &h));

    /* 入参非法（**不是**几何不自洽）⇒ 段归属不同：BAD_PARAM。 */
    bad = BaseToolOpts();
    bad.number = 0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_BAD_PARAM);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ── W66（D-109 ③）：越界枚举值 ⇒ `XN_BAD_PARAM`、**不崩**、出参未改写 ────
     * 防的回归：**读取**一个取值超出枚举有效值域的枚举对象**本身就是 UB**——
     * 枚举的值域只含它列出的那几个值 ⇒ 旧实现"先读再判"的守卫**自身**触发了
     * UB（UBSan：`load of value 99, which is not a valid value for type
     * 'XnToolGeom'`）⇒ 越界入参不是"被拒"，而是"先炸再被拒"。
     * 构造用 `memcpy` **按位**写入：把 99 转成枚举类型**同样**越出值域（那是
     * 第二处 UB）⇒ 只有按位写入才造得出货真价实的"越界枚举对象"。 */
    {
        const int32_t kOutOfRange = 99;         // 不在 XnToolGeom / XnToolKind 值域内
        XnToolOpts o = BaseToolOpts();
        memcpy(&o.geom, &kOutOfRange, sizeof(kOutOfRange));
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), XN_BAD_PARAM);
        XN_CHECK_EQ(h, kHandleSentinel);        // 出参未被改写

        o = BaseToolOpts();
        memcpy(&o.kind, &kOutOfRange, sizeof(kOutOfRange));
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), XN_BAD_PARAM);
        XN_CHECK_EQ(h, kHandleSentinel);        // 出参未被改写
    }

    /* 版本自证：structSize 不符即参数非法（绝不按旧布局解释）。 */
    bad = BaseToolOpts();
    bad.structSize = static_cast<int32_t>(sizeof(XnToolOpts)) + 1;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, &h), XN_BAD_PARAM);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, nullptr, &h), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &bad, nullptr), XN_BAD_PARAM);

    /* ── W57（D-94 第三类浮点入参）：非有限浮点 ⇒ 拒绝，且出参未改写 ────────
     * 防的回归：`fluteToHolder` 此前**无任何有限性守卫** ⇒ `NaN` 被"0 = 默认
     * 取刃长"的三元式**静默换成缺省**（宿主以为自己给了 25 mm），`+Inf` 则被
     * **原样存进实体**（⇒ 后续干涉计算带 Inf）。两者都不报错、不留痕。
     * **错误码分工（D-102 ①）**：**既有守卫已覆盖**的字段（`dia` / `cornerR` /
     * `shankDia` / `maxVc` / `maxFz`）**仍报 `XN_TOOL_FAULT`**（判据与错误码
     * 原样保留）；**本批新增覆盖**的字段（`fluteToHolder`）⇒ `XN_BAD_PARAM`。*/
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        for (int32_t field = 0; field < 6; ++field) {
            for (int32_t which = 0; which < 2; ++which) {
                const double bad = (which == 0) ? kNan : kInf;
                XnToolOpts o = BaseToolOpts();
                XnStatus want = XN_BAD_PARAM;      // 新增覆盖 ⇒ 形态非法
                switch (field) {
                    case 0:  o.dia = bad; want = XN_TOOL_FAULT; break;
                    case 1:  o.cornerR = bad; want = XN_TOOL_FAULT; break;
                    case 2:  o.shankDia = bad; want = XN_TOOL_FAULT; break;
                    case 3:  o.fluteToHolder = bad; break;   // 本批新增覆盖
                    case 4:  o.maxVc = bad; want = XN_TOOL_FAULT; break;
                    default: o.maxFz = bad; want = XN_TOOL_FAULT; break;
                }
                h = kHandleSentinel;
                XN_CHECK_STATUS_EQ(XnTool_Create(fx.id, &o, &h), want);
                XN_CHECK_EQ(h, kHandleSentinel);
            }
        }
    }

    TeardownPartition(&fx);
}

// ── L2 刀具实体：属性回读、默认值、额定上限与特征可加工性 ─────────────────
XN_TEST(Unit, ToolEntityRoundTrip)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnToolOpts opts = BaseToolOpts();
    opts.geom = XN_GEOM_BULL;
    opts.dia = 10.0;
    opts.cornerR = 2.0;
    opts.fluteLen = 40;
    opts.fluteZ = 4;
    opts.maxVc = 250.0;
    opts.maxFz = 0.05;
    opts.name = "W27_BULL_10";

    XnHandle h = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnTool_Create(fx.id, &opts, &h));

    /* 回读：属性必须逐项一致（实体存的是拷贝，不是借用视图）。 */
    XnTool tool;
    memset(&tool, 0, sizeof(tool));
    XN_CHECK_STATUS(XnTool_Ask(h, &tool));
    XN_CHECK_EQ(tool.number, 1);
    XN_CHECK_EQ(static_cast<long long>(tool.kind), static_cast<long long>(XN_TOOL_MILL));
    XN_CHECK_EQ(static_cast<long long>(tool.geom), static_cast<long long>(XN_GEOM_BULL));
    XN_CHECK_NEAR(tool.dia, 10.0, 1e-12, "解析：直径原样保存");
    XN_CHECK_NEAR(tool.cornerR, 2.0, 1e-12, "解析：圆角半径原样保存");
    XN_CHECK_NEAR(tool.fluteLen, 40.0, 1e-12, "解析：刃长原样保存");
    XN_CHECK_NEAR(tool.fluteZ, 4.0, 1e-12, "解析：刃数原样保存");
    XN_CHECK_NEAR(tool.maxVc, 250.0, 1e-12, "解析：额定线速原样保存");
    XN_CHECK_NEAR(tool.maxFz, 0.05, 1e-12, "解析：额定单齿进给原样保存");

    /* 默认值：刀柄直径取刃径、刃尖到刀柄端面距离取刃长。
     * 防的回归：默认派生被改成 0 ⇒ 干涉计算拿到零刀柄，结论全错。 */
    XN_CHECK_NEAR(tool.shankDia, 10.0, 1e-12, "解析：刀柄直径 0 ⇒ 默认取刃径");
    XN_CHECK_NEAR(tool.fluteToHolder, 40.0, 1e-12, "解析：刀柄距离 0 ⇒ 默认取刃长");
    XN_CHECK_NEAR(tool.wearR, 0.0, 0.0, "解析：初始磨损为 0（由上层按工时推进）");

    /* 额定上限取"最严者"：min(期望, 额定)。 */
    XnTool allowed;
    memset(&allowed, 0, sizeof(allowed));
    XN_CHECK_STATUS(XnTool_AskLimits(h, 500.0, 0.1, 5.0, 2.0, &allowed));
    XN_CHECK_NEAR(allowed.maxVc, 250.0, 1e-12, "解析：min(500, 额定 250) = 250");
    XN_CHECK_NEAR(allowed.maxFz, 0.05, 1e-12, "解析：min(0.1, 额定 0.05) = 0.05");
    XN_CHECK_NEAR(allowed.maxAe, 5.0, 1e-12, "解析：额定不限 ⇒ 取期望值");
    XN_CHECK_NEAR(allowed.maxAp, 2.0, 1e-12, "解析：额定不限 ⇒ 取期望值");

    XN_CHECK_STATUS(XnTool_AskLimits(h, 100.0, 0.2, 0.0, 0.0, &allowed));
    XN_CHECK_NEAR(allowed.maxVc, 100.0, 1e-12, "解析：期望更严 ⇒ 取期望值");
    XN_CHECK_NEAR(allowed.maxFz, 0.05, 1e-12, "解析：额定更严 ⇒ 取额定值");

    /* 非有限期望值：参数非法（既非"不限"也非具体上限）。 */
    XN_CHECK_STATUS_EQ(XnTool_AskLimits(h, std::numeric_limits<double>::quiet_NaN(),
                                        0.1, 5.0, 2.0, &allowed),
                        XN_BAD_PARAM);

    /* **特征可加工性归 PREP 段**（`Tool.h` 的 @note）：牛鼻有效角半径 = 2 mm。 */
    XN_CHECK_STATUS(XnTool_CheckFeature(h, 3.0));    // 2 <= 3 ⇒ 进得去
    XN_CHECK_STATUS_EQ(XnTool_CheckFeature(h, 1.5), XN_PREP_TOO_FINE);
    XN_CHECK_STATUS(XnTool_CheckFeature(h, 0.0));    // 无凹特征 ⇒ 任何刀都能进
    XN_CHECK_STATUS_EQ(XnTool_CheckFeature(h, std::numeric_limits<double>::quiet_NaN()),
                        XN_BAD_PARAM);

    /* 悬空句柄：世代不匹配 ⇒ 不得当成"已存在"返回。 */
    XnHandle stale = h ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnTool_Ask(stale, &tool), XN_STALE_HANDLE);

    /* ═══════════════════════════════════════════════════════════════════════
     * W82（L5 Setup 子层）：**结构体承载浮点**的非有限拒绝（D-94 第三类）
     * ───────────────────────────────────────────────────────────────────────
     * 本段**并入本既有用例**（不新增用例名，`TestMain.cpp` 的用例清单不在本组
     * 路权内）。Setup 层的入参是**结构体指针**（`const XnSetup*` /
     * `const XnStock*` / `const XnStockModel*`）⇒ 浮点字段藏在**签名之外**
     * ⇒ 只按入口签名枚举**必然漏掉**这一类（D-94 的审计方法论补一条）。
     *
     * 三条被钉住的契约：
     *  ① `XnSetup_Create`：毛坯尺寸 `+Inf` ⇒ `XN_BAD_PARAM`（本批新增守卫）；
     *     `NaN` ⇒ `XN_PREP_FAULT`（**既有判据与错误码原样保留**，D-102 ①）。
     *  ② `XnStockModel_Create`：毛坯**原点**非有限 ⇒ `XN_BAD_PARAM`。
     *  ③ 残料模型的**包围盒下界角**（`model->bbMin` 是**可写**字段！）非有限 ⇒
     *     读它的查询入口一律 `XN_BAD_PARAM`（改前：静默答"此处无残料" ⇒
     *     漏料 ⇒ 过切，D-98 的方向判据：漏报 = 过切）。
     * ═══════════════════════════════════════════════════════════════════════ */

    /* ── ① Setup 实体：毛坯尺寸的 `+Inf` 必须被拒 ───────────────────────── */
    XnMachineOpts machOpts = BaseMachineOpts();
    XnHandle machH = kHandleSentinel;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &machOpts, &machH));

    XnSetup setupOpts;
    memset(&setupOpts, 0, sizeof(setupOpts));
    setupOpts.machine = machH;
    setupOpts.part = XN_HANDLE_NULL;
    setupOpts.stock = BaseStock();
    setupOpts.fixture.solid = XN_HANDLE_NULL;
    setupOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    setupOpts.fixture.clampPt = -1;
    setupOpts.seq = 0;
    setupOpts.name = "W82_SETUP";

    /* 合法路径：Setup 建得出，属性逐项回读一致（毛坯尺寸**原样保存**）。 */
    XnHandle setupH = kHandleSentinel;
    XN_CHECK_STATUS(XnSetup_Create(fx.id, &setupOpts, &setupH));
    XN_CHECK_TRUE(XnHandle_Valid(setupH) != 0);
    XnSetup readBack;
    memset(&readBack, 0, sizeof(readBack));
    XN_CHECK_STATUS(XnSetup_Ask(setupH, &readBack));
    XN_CHECK_NEAR(readBack.stock.size.x, 10.0, 0.0, "解析：毛坯尺寸原样保存");
    XN_CHECK_NEAR(readBack.stock.size.z, 30.0, 0.0, "解析：毛坯尺寸原样保存");

    /* `+Inf` 毛坯尺寸：**改前**建得出（无限大的毛坯被原样存进 Setup 实体 ⇒
     * 后续建体得到无界包围盒 ⇒ 加工区域无界 ⇒ 过切）；**改后** ⇒
     * `XN_BAD_PARAM`，且句柄出参哨兵**逐字节未改写**。 */
    XnSetup badInf = setupOpts;
    badInf.stock.size.x = std::numeric_limits<double>::infinity();
    XnHandle hInf = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnSetup_Create(fx.id, &badInf, &hInf), XN_BAD_PARAM);
    XN_CHECK_EQ(hInf, kHandleSentinel);

    /* `NaN` 毛坯尺寸：**既有判据与错误码原样保留**（L4 的 `XnStock_Validate`
     * 判 `!(x > 0.0)` ⇒ `XN_PREP_FAULT`）⇒ 本批的新守卫**不得**改写它
     * （D-102 ①）。 */
    XnSetup badNan = setupOpts;
    badNan.stock.size.y = std::numeric_limits<double>::quiet_NaN();
    XnHandle hNan = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnSetup_Create(fx.id, &badNan, &hNan), XN_PREP_FAULT);
    XN_CHECK_EQ(hNan, kHandleSentinel);

    /* ── ② 残料模型：毛坯原点的非有限值 ─────────────────────────────────── */
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    XnStock stock = BaseStock();
    XnStockModel* model = nullptr;
    XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &model));
    XN_REQUIRE_TRUE(model != nullptr);

    /* 合法毛坯 ⇒ 包围盒逐位为解析值（**精确可表示量** ⇒ 位模式判据，D-93）。 */
    XN_CHECK_NEAR(model->bbMin.x, -5.0, 0.0, "解析：盒毛坯下界角（精确可表示量）");
    XN_CHECK_NEAR(model->bbMin.z, 0.0, 0.0, "解析：盒毛坯下界角（精确可表示量）");
    XN_CHECK_NEAR(model->bbMax.z, 30.0, 0.0, "解析：盒毛坯上界角（精确可表示量）");

    /* 毛坯原点非有限 ⇒ `XN_BAD_PARAM`，且 `*out`（模型指针）哨兵**未改写**。 */
    XnStock stockNaNOrigin = stock;
    stockNaNOrigin.frame.origin.x = std::numeric_limits<double>::quiet_NaN();
    XnStockModel dummyModel;
    memset(&dummyModel, 0, sizeof(dummyModel));
    XnStockModel* modelOut = &dummyModel;
    XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &stockNaNOrigin, arena, &modelOut),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(modelOut == &dummyModel);

    XnStock stockInfOrigin = stock;
    stockInfOrigin.frame.origin.y = std::numeric_limits<double>::infinity();
    modelOut = &dummyModel;
    XN_CHECK_STATUS_EQ(XnStockModel_Create(fx.id, &stockInfOrigin, arena, &modelOut),
                       XN_BAD_PARAM);
    XN_CHECK_TRUE(modelOut == &dummyModel);

    /* ── ③ 残料模型的包围盒下界角被调用方改写（`bbMin` 是**可写**字段）────── */
    XnStockRegion region;
    memset(&region, 0, sizeof(region));
    region.structSize = static_cast<int32_t>(sizeof(XnStockRegion));
    region.face = -1;
    /* **子区域**（不是整个毛坯）：盒域过滤若被架空，统计会把**区域外**的列
     * 也计入 ⇒ 答案错得**看得见**（`nSampled` / `residualVol` 偏大）。 */
    region.bbMin = XnVec3{ 0.0, 0.0, -10.0 };
    region.bbMax = XnVec3{ 5.0, 5.0, 40.0 };

    /* 合法路径的**指纹**（精确可表示量 ⇒ 逐位判据，D-93）。 */
    XnStockProbe good;
    memset(&good, 0, sizeof(good));
    good.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.0, 0.0, &good));
    XN_CHECK_EQ(good.hasResidual, 1);
    XN_CHECK_NEAR(good.topZ, 30.0, 0.0, "解析：列顶 = 毛坯顶面（精确可表示量）");
    XN_CHECK_NEAR(good.floorZ, 0.0, 0.0, "解析：基准面 = 毛坯底面（精确可表示量）");
    XN_CHECK_NEAR(good.capThk, 30.0, 0.0, "解析：帽厚度 = 顶 − 底（精确可表示量）");
    double topZGood = 0.0;
    XN_CHECK_STATUS(XnStockQuery_TopZ(model, 0.0, 0.0, &topZGood));
    XN_CHECK_NEAR(topZGood, 30.0, 0.0, "解析：柱顶 = 毛坯顶面（精确可表示量）");
    double thkGood = 0.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(model, 0.0, 0.0, 0.0, &thkGood));
    XN_CHECK_NEAR(thkGood, 30.0, 0.0, "解析：厚度 = 顶 − 量测起点（精确可表示量）");
    XnStockRegionStat statGood;
    memset(&statGood, 0, sizeof(statGood));
    statGood.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    XN_CHECK_STATUS(XnStockQuery_Region(model, &region, &statGood));
    XN_CHECK_EQ(statGood.hasResidual, 1);
    XN_CHECK_EQ(statGood.nSampled, 400);
    XN_CHECK_NEAR(statGood.residualVol, 750.0, 0.0, "解析：子区域残料体积 = 400 列 × 1.875");

    /* **危害证明**：`bbMin.x = NaN` ⇒ `locateColumn` 的下标换算得 `NaN` ⇒ 落进
     * "模型之外"分支 ⇒ **静默答"此处无残料"**（改前 `XN_OK` + `hasResidual == 0`）
     * ⇒ 下游把"查不到"读成"没残料" ⇒ **漏料 ⇒ 过切**。改后一律 `XN_BAD_PARAM`。 */
    model->bbMin.x = std::numeric_limits<double>::quiet_NaN();

    /* **读出面**（rev6 / W98）：`XnStockQuery_Info` 与 `XnStockModel_Stats` 把包围盒
     * **原样转发** ⇒ 转发出去的就是一份**被毒化的视图/统计**：下游把 `bbMin` 当
     * 列下标换算的**被减数** ⇒ `(int32_t)NaN`（**UB**，不是"取 0"）⇒ 野指针写
     * ⇒ SIGSEGV（W90 实测栈：`sProbeColumn` → `sSweepMove` → `sJudgeRun` →
     * `sJudge` → `XnMaterial_Account`）。改后一律 `XN_BAD_PARAM`，**只报错不修正**
     * （不夹值、不换缺省），且失败时出参**逐字节未改写**。 */
    XnStockModelInfo infoBad;
    memset(&infoBad, 0xA5, sizeof(infoBad));
    infoBad.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    XnStockModelInfo infoBadBefore = infoBad;
    XN_CHECK_STATUS_EQ(XnStockQuery_Info(model, &infoBad), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&infoBad, &infoBadBefore, sizeof(infoBad)) == 0);

    XnStockModel statBad;
    memset(&statBad, 0xA5, sizeof(statBad));
    statBad.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XnStockModel statBadBefore = statBad;
    XN_CHECK_STATUS_EQ(XnStockModel_Stats(model, &statBad), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&statBad, &statBadBefore, sizeof(statBad)) == 0);

    XnStockProbe probe;
    memset(&probe, 0xA5, sizeof(probe));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XnStockProbe probeBefore = probe;
    XN_CHECK_STATUS_EQ(XnStockQuery_Probe(model, 0.0, 0.0, &probe), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&probe, &probeBefore, sizeof(probe)) == 0);

    double topZ = SentinelDouble();
    double topZBefore = topZ;
    XN_CHECK_STATUS_EQ(XnStockQuery_TopZ(model, 0.0, 0.0, &topZ), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&topZ, &topZBefore, sizeof(topZ)) == 0);

    double thk = SentinelDouble();
    double thkBefore = thk;
    XN_CHECK_STATUS_EQ(XnStockQuery_Thickness(model, 0.0, 0.0, 0.0, &thk), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&thk, &thkBefore, sizeof(thk)) == 0);

    XnMachinedState machined = XN_MACHINED_YES;
    XnMachinedState machinedBefore = machined;
    XN_CHECK_STATUS_EQ(XnStockQuery_Machined(model, 0.0, 0.0, &machined), XN_BAD_PARAM);
    XN_CHECK_EQ(static_cast<long long>(machined),
                static_cast<long long>(machinedBefore));

    XnStockRegionStat stat;
    memset(&stat, 0xA5, sizeof(stat));
    stat.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    XnStockRegionStat statBefore = stat;
    XN_CHECK_STATUS_EQ(XnStockQuery_Region(model, &region, &stat), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&stat, &statBefore, sizeof(stat)) == 0);

    /* `bbMin.z = NaN` ⇒ `Probe`/`TopZ`/`Region` 用到 Z（判"还有没有料"、列顶、
     * 材料高度）⇒ 同样被拒（改前：`hasResidual` 恒为 0 ⇒ 静默答"无残料"）。 */
    model->bbMin.x = -5.0;
    model->bbMin.z = std::numeric_limits<double>::quiet_NaN();
    memset(&probe, 0xA5, sizeof(probe));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    probeBefore = probe;
    XN_CHECK_STATUS_EQ(XnStockQuery_Probe(model, 0.0, 0.0, &probe), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&probe, &probeBefore, sizeof(probe)) == 0);

    /* **只判本入口真用到的分量**（D-94 的 `NA` 口径：不对不读的字段做过度
     * 校验）：`Thickness` / `Machined` 只用 `bbMin` 的 X/Y ⇒ `bbMin.z` 非有限
     * **不拦**它们（它们的答案不受 Z 影响）。 */
    double thkZNaN = 0.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(model, 0.0, 0.0, 0.0, &thkZNaN));
    XN_CHECK_NEAR(thkZNaN, 30.0, 0.0, "解析：不读 Z 的入口不受 bbMin.z 影响");
    model->bbMin.z = 0.0;

    /* ── ③' 残料模型的**体量字段**被调用方改写（`residualVol`/`removedVol` 与
     *    `bbMin`/`bbMax` **同源**：都是**公共头里的可写字段**）⇒
     *    `XnStockModel_Stats` 是**整结构转发**（`*stats = *model`）⇒ 非有限体量
     *    **原样落进**调用方的统计出参 ⇒ 下游拿它做**算术**（材料去除率 =
     *    `removedVol / residualVol`、剩余体积百分比）⇒ 污染下游（D-140：
     *    "读出面向外给出的一切数值都要有限"；0.2.0 第 7 项："基准与结果一视同仁"）。
     *    改后一律 `XN_BAD_PARAM`（**只报错不修正**：不夹值、不换缺省），且失败时
     *    出参**逐字节未改写**。 ────────────────────────────────────────────── */
    XnStockModel statsGood;
    memset(&statsGood, 0xA5, sizeof(statsGood));
    statsGood.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &statsGood));
    XN_CHECK_NEAR(statsGood.residualVol, 6000.0, 0.0,
                  "解析：初始材料体积 = 3200 列 × 1.875（精确可表示量）");
    XN_CHECK_NEAR(statsGood.removedVol, 0.0, 0.0,
                  "解析：尚未去除 ⇒ 已去除体量为 0（精确可表示量）");

    /* **`NaN` 体量** ⇒ 拒绝（`XN_BAD_PARAM`），且 `*stats` **逐字节未改写**。 */
    model->residualVol = std::numeric_limits<double>::quiet_NaN();
    XnStockModel statVolBad;
    memset(&statVolBad, 0xA5, sizeof(statVolBad));
    statVolBad.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XnStockModel statVolBadBefore = statVolBad;
    XN_CHECK_STATUS_EQ(XnStockModel_Stats(model, &statVolBad), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&statVolBad, &statVolBadBefore, sizeof(statVolBad)) == 0);

    /* **`±Inf` 体量** ⇒ 同样拒绝（**只判非有限** ⇒ 三种非有限一视同仁）。 */
    model->residualVol = 6000.0;
    model->removedVol = std::numeric_limits<double>::infinity();
    memset(&statVolBad, 0xA5, sizeof(statVolBad));
    statVolBad.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    statVolBadBefore = statVolBad;
    XN_CHECK_STATUS_EQ(XnStockModel_Stats(model, &statVolBad), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&statVolBad, &statVolBadBefore, sizeof(statVolBad)) == 0);

    model->removedVol = -std::numeric_limits<double>::infinity();
    memset(&statVolBad, 0xA5, sizeof(statVolBad));
    statVolBad.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    statVolBadBefore = statVolBad;
    XN_CHECK_STATUS_EQ(XnStockModel_Stats(model, &statVolBad), XN_BAD_PARAM);
    XN_CHECK_TRUE(memcmp(&statVolBad, &statVolBadBefore, sizeof(statVolBad)) == 0);

    /* **`0` 是合法值**（还没切 / 还没去除）⇒ **不拒**（不得引入 `<= 0` 值域判据）。 */
    model->residualVol = 0.0;
    model->removedVol = 0.0;
    XnStockModel statVolZero;
    memset(&statVolZero, 0xA5, sizeof(statVolZero));
    statVolZero.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &statVolZero));
    XN_CHECK_NEAR(statVolZero.residualVol, 0.0, 0.0, "解析：体量 0 合法（不拒）");
    XN_CHECK_NEAR(statVolZero.removedVol, 0.0, 0.0, "解析：体量 0 合法（不拒）");

    /* **反向判据**（D-94「不读 ⇒ 不判」⇒ 不做过度校验）：`XnStockQuery_Info`
     *  **不读**体量（其出参 `XnStockModelInfo` **不含**体量字段 ⇒ 无体量可转发）
     *  ⇒ 体量带 `NaN` **不拒** ⇒ 该入口对同一份模型仍给出**有限**的视图。 */
    model->residualVol = std::numeric_limits<double>::quiet_NaN();
    model->removedVol = std::numeric_limits<double>::quiet_NaN();
    XnStockModelInfo infoVolNaN;
    memset(&infoVolNaN, 0xA5, sizeof(infoVolNaN));
    infoVolNaN.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    XN_CHECK_STATUS(XnStockQuery_Info(model, &infoVolNaN));
    XN_CHECK_NEAR(infoVolNaN.bbMin.x, -5.0, 0.0,
                  "解析：Info 不读体量 ⇒ 视图照常给出（不拒）");

    /* **合法路径逐位不变**（D-93 位模式硬判据）：体量恢复成模型原值后，统计出参
     *  与前面**逐字节相同**（守卫只拒非有限值 ⇒ 有限入参的执行路径一字未变）。 */
    model->residualVol = 6000.0;
    model->removedVol = 0.0;
    XnStockModel statsAfter;
    memset(&statsAfter, 0xA5, sizeof(statsAfter));
    statsAfter.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    XN_CHECK_STATUS(XnStockModel_Stats(model, &statsAfter));
    XN_CHECK_TRUE(memcmp(&statsAfter, &statsGood, sizeof(statsAfter)) == 0);

    /* ── ④ 合法路径**逐位不变**：坏值往返之后，合法查询的答案与前面**逐字节
     *    相同**（守卫只拒非有限值 ⇒ 有限入参的执行路径一字未变）。 ──────── */
    XnStockProbe after;
    memset(&after, 0, sizeof(after));
    after.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    XN_CHECK_STATUS(XnStockQuery_Probe(model, 0.0, 0.0, &after));
    XN_CHECK_TRUE(memcmp(&after, &good, sizeof(after)) == 0);
    double topZAfter = 0.0;
    XN_CHECK_STATUS(XnStockQuery_TopZ(model, 0.0, 0.0, &topZAfter));
    XN_CHECK_TRUE(memcmp(&topZAfter, &topZGood, sizeof(topZAfter)) == 0);
    double thkAfter = 0.0;
    XN_CHECK_STATUS(XnStockQuery_Thickness(model, 0.0, 0.0, 0.0, &thkAfter));
    XN_CHECK_TRUE(memcmp(&thkAfter, &thkGood, sizeof(thkAfter)) == 0);
    XnStockRegionStat statAfter;
    memset(&statAfter, 0, sizeof(statAfter));
    statAfter.structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    XN_CHECK_STATUS(XnStockQuery_Region(model, &region, &statAfter));
    XN_CHECK_TRUE(memcmp(&statAfter, &statGood, sizeof(statAfter)) == 0);

    /* 释放本用例自建的 Arena（**必须**：否则 ASan/LSan 会报 142472 B 泄漏
     * ——3 次分配：Arena 本体 56 B + 两个 chunk（76848 B + 65568 B，
     * 其中 76848 B 来自 `XnStockModel_Create` 的 `XnArena_AllocArray`））。
     * `model` 指向 Arena 内部 ⇒ 必须在最后一次使用 `model` **之后**才释放。 */
    XnArena_Destroy(arena);

    TeardownPartition(&fx);
}

// ── L3 机床运动链自洽：构型与链的交叉校验 ─────────────────────────────────
XN_TEST(Unit, MachineChainConsistency)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnHandle h = kHandleSentinel;

    /* 三轴：0 个旋转关节、关节数恰为 3。 */
    XnMachineOpts m = BaseMachineOpts();
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &h));
    XN_CHECK_TRUE(XnHandle_Valid(h) != 0);

    /* 台台（T-T）：两个摆动工作台轴**全在平移块之前**（物理序 [旋1][旋2][X][Y][Z]）。 */
    XnMachineOpts tt = BaseMachineOpts();
    tt.chain.nJoints = 5;
    tt.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    tt.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    tt.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    tt.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    tt.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    tt.chain.kin = XN_KIN_TABLE_TABLE;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &tt, &h));

    /* 台头（T-H）：平移块**前后各一个**旋转关节。 */
    XnMachineOpts th = BaseMachineOpts();
    th.chain.nJoints = 5;
    th.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    th.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    th.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    th.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    th.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    th.chain.kin = XN_KIN_TABLE_HEAD;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &th, &h));

    /* 头头（H-H）：两个主轴头轴**全在平移块之后**。 */
    XnMachineOpts hh = BaseMachineOpts();
    hh.chain.nJoints = 5;
    hh.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    hh.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    hh.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    hh.chain.joints[3] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    hh.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    hh.chain.kin = XN_KIN_HEAD_HEAD;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &hh, &h));

    /* **构型—链不一致 ⇒ 拒绝**（`Machine.h` 的 @retval：旋转轴的数量/位置须与
     * `kin` 声明相符）。防的回归：T-T 声明却把摆台轴放在平移块之上 ⇒ 链与实物
     * 不符，IK 结果整体偏移且偏移量随摆角变化（最难查的一类错）。 */
    XnMachineOpts mismatch = tt;
    mismatch.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    mismatch.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    mismatch.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    mismatch.chain.joints[3] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    mismatch.chain.joints[4] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &mismatch, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 旋转关节数量与构型不符 ⇒ 拒绝。 */
    XnMachineOpts oneRotary = tt;
    oneRotary.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &oneRotary, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 关节数越界（3..6）⇒ 拒绝。 */
    XnMachineOpts tooFew = BaseMachineOpts();
    tooFew.chain.nJoints = 2;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &tooFew, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    XnMachineOpts tooMany = BaseMachineOpts();
    tooMany.chain.nJoints = 7;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &tooMany, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 限位上下界倒置 ⇒ 拒绝。 */
    XnMachineOpts flipped = BaseMachineOpts();
    flipped.chain.joints[0].minT = 100.0;
    flipped.chain.joints[0].maxT = -100.0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &flipped, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* **相邻旋转轴平行 ⇒ 拒绝**（双轴锁死构型子集，05 篇 §3.2 的 C4）。
     * 防的回归：两轴共线 ⇒ 该位形的 A/B 角不唯一，IK 解出任意大的跳变。 */
    XnMachineOpts parallelAxes = tt;
    parallelAxes.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &parallelAxes, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* ── W214（缺陷①）：**跨平移块**的两根旋转轴平行 ⇒ 同样拒绝 ────────────
     * 防的回归：C4 的原实现只比 `joints[i-1]` 与 `joints[i]`（**相邻**）⇒ 两根
     * 旋转轴**被平移块隔开**时不相邻 ⇒ 判据**不触发** ⇒ 退化机床**建得出来**
     * ⇒ 建成后 56/56 个目标报 `XN_MACH_LIMIT`（**误导为「超行程」，实为拓扑
     * 坏**）。实测（W213 探针 `build/wave/w207/probe2.out` 的 P4）：TT2（相邻）
     * 建机 `XN_MACH_TOPO_BAD` ✓、**TH2（跨平移块）建机 `XN_OK` ✗** ⇒ 56 目标
     * `OK=0 XN_MACH_LIMIT=56`。
     * ⚠️ **判据范围**：C4 的语义是「两根旋转轴平行 ⇒ 双轴锁死构型子集」，该
     * 语义与两根轴**是否相邻无关** ⇒ 判据扩到「链内任意两根旋转轴」。 */
    {
        /* T-H（台头）：两根旋转轴一前一后夹住平移块（[旋X][移][移][移][旋Y]）。 */
        XnMachineOpts straddleParallel = th;
        straddleParallel.chain.joints[4] =
            MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);   // 与 joints[0] 同向 ⇒ 平行
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &straddleParallel, &h),
                           XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);

        /* H-T（头台）：同一条链、换 `kin` ⇒ **同样**必须被拒（判据不按构型分叉）。 */
        XnMachineOpts htParallel = straddleParallel;
        htParallel.chain.kin = XN_KIN_HEAD_TABLE;
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &htParallel, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);

        /* **合法回归（不得误杀）**：同样的跨平移块布局、但两根旋转轴**不平行**
         * ⇒ 仍必须建机成功（T-H 与 H-T 两个「平移块前后各一个」的构型）。 */
        h = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &th, &h));
        XN_REQUIRE_TRUE(XnHandle_Valid(h) != 0);
        XnMachineOpts ht = th;
        ht.chain.kin = XN_KIN_HEAD_TABLE;
        ht.name = "W214_HT_5AXIS";
        h = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &ht, &h));
        XN_REQUIRE_TRUE(XnHandle_Valid(h) != 0);
    }

    /* ── W214（缺陷②）：**建机期**的构型契约必须与**求解期**一致 ────────────
     * 防的回归：建机期放行 `MIXED` / `MILLTURN` 的 1..3 根旋转关节，而求解期
     * 要求**恰好 3 根**（`XnIk_RotMixed`）／**恰好 2 根**（`XnIk_RotMillTurn`）
     * ⇒ ⇒ **建机过、求解恒 `XN_MACH_TOPO_BAD`** ⇒ 造出**僵尸机床**。
     * 实测（W213 探针 P5）：MIXED nRot=1/2、MILLTURN nRot=1/3 建机 `XN_OK` ⇒
     * 求解 56/56 报 `XN_MACH_TOPO_BAD`。
     * **依据**：09 篇 §4.6（MIXED ＝ 3 根旋转轴解 2 维约束、冗余 1 维）／
     * §4.7（MILLTURN ＝ 折叠 `C_lock` 后退化为两旋转闭式）＝ 冻结头的**不变式**
     * 「链中旋转轴的数量与位置须与 `chain.kin` 声明的构型一致」。 */
    {
        /* MIXED：3 根旋转关节（头 + 台 + 附加轴）⇒ 合法，必须建机成功。 */
        XnMachineOpts mixed3 = BaseMachineOpts();
        mixed3.chain.nJoints = 6;
        mixed3.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
        mixed3.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
        mixed3.chain.joints[2] = MakeJoint(XN_JOINT_ROTARY, 0.0, 0.0, 1.0, -120.0, 120.0);
        mixed3.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
        mixed3.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
        mixed3.chain.joints[5] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        mixed3.chain.kin = XN_KIN_MIXED;
        h = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mixed3, &h));
        XN_REQUIRE_TRUE(XnHandle_Valid(h) != 0);

        /* MIXED：2 根 / 1 根旋转关节 ⇒ 与声明构型不符 ⇒ 拒绝（错误码沿用
         * `XN_MACH_TOPO_BAD`，失败路径不改写句柄出参）。 */
        XnMachineOpts mixed2 = mixed3;
        mixed2.chain.nJoints = 5;
        mixed2.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &mixed2, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);

        XnMachineOpts mixed1 = mixed2;
        mixed1.chain.nJoints = 4;
        mixed1.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &mixed1, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);

        /* MILLTURN：2 根旋转关节（主轴索引轴 + 摆轴）⇒ 合法，必须建机成功。 */
        XnMachineOpts millturn2 = BaseMachineOpts();
        millturn2.chain.nJoints = 5;
        millturn2.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 0.0, 1.0, -120.0, 120.0);
        millturn2.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
        millturn2.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
        millturn2.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
        millturn2.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        millturn2.chain.kin = XN_KIN_MILLTURN;
        h = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &millturn2, &h));
        XN_REQUIRE_TRUE(XnHandle_Valid(h) != 0);

        /* MILLTURN：1 根 / 3 根旋转关节 ⇒ 与声明构型不符 ⇒ 拒绝。 */
        XnMachineOpts millturn1 = millturn2;
        millturn1.chain.nJoints = 4;
        millturn1.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &millturn1, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);

        XnMachineOpts millturn3 = millturn2;
        millturn3.chain.nJoints = 6;
        /* ⚠️ **6 个关节必须逐个填齐**：`millturn2` 只有 5 个 ⇒ 沿用它的 `joints[5]`
         * 会是 `BaseMachineOpts` 的**零值**（`type` ＝ LINEAR ＋ `dir` ＝ 零向量）
         * ⇒ 会被**零向量平移轴**的既有守卫拦下 ⇒ 本断言就会**因错误的原因**通过
         * （变异树实测抓到：修 MILLTURN 判据时这条断言**没有变红**）⇒ ⇒ 这里
         * 把 3 根旋转轴（Z / Y / X）与 3 根平移轴（X / Y / Z）**显式写全**。 */
        millturn3.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 0.0, 1.0, -120.0, 120.0);
        millturn3.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
        millturn3.chain.joints[2] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
        millturn3.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
        millturn3.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
        millturn3.chain.joints[5] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &millturn3, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);
    }

    /* 旋转轴轴向未单位化 ⇒ 拒绝（非单位化的轴向会让 IK 解出错误的旋转角）。 */
    XnMachineOpts unnormalized = tt;
    unnormalized.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 2.0, 0.0, -120.0, 120.0);
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &unnormalized, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 刀库 / 主轴自洽性。 */
    XnMachineOpts badAtc = BaseMachineOpts();
    badAtc.atc.capacity = 0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badAtc, &h), XN_MACH_TOPO_BAD);

    badAtc = BaseMachineOpts();
    badAtc.atc.nStations = 999;    // 装刀数超过容量
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badAtc, &h), XN_MACH_TOPO_BAD);

    XnMachineOpts badSpindle = BaseMachineOpts();
    badSpindle.spindle.rpmMin = 0;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badSpindle, &h), XN_MACH_TOPO_BAD);

    badSpindle = BaseMachineOpts();
    badSpindle.spindle.rpmMax = 50;   // 上限低于下限
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badSpindle, &h), XN_MACH_TOPO_BAD);

    /* 版本自证：structSize 不符即参数非法。 */
    XnMachineOpts badSize = BaseMachineOpts();
    badSize.structSize = static_cast<int32_t>(sizeof(XnMachineOpts)) + 1;
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badSize, &h), XN_BAD_PARAM);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, nullptr, &h), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &m, nullptr), XN_BAD_PARAM);

    /* ── W57（D-94 第三类浮点入参）：机床定义携带**上百个 double**（链 / 限位 /
     * 主轴 / 工件坐标系），逐字段拒非有限。防的回归：`limit.travel` / `wcs.shift`
     * / `chain.toolFrame` 此前**无任何有限性守卫** ⇒ 非有限值一路进实体 ⇒
     * 行程判据、坐标变换在**别处**静默失效（见 `Unit.MachineCheckJoint`）。
     * **错误码分工（D-102 ①）**：**既有守卫已覆盖**的字段（关节限位、主轴功率与
     * 扭矩）**仍报 `XN_MACH_TOPO_BAD`**；**本批新增覆盖**的字段 ⇒ `XN_BAD_PARAM`。*/
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        for (int32_t which = 0; which < 2; ++which) {
            const double bad = (which == 0) ? kNan : kInf;
            for (int32_t field = 0; field < 8; ++field) {
                XnMachineOpts o = BaseMachineOpts();
                XnStatus want = XN_BAD_PARAM;      // 新增覆盖 ⇒ 形态非法
                switch (field) {
                    case 0: o.limit.travel[0] = bad; break;
                    case 1: o.limit.feedMax[0] = bad; break;
                    case 2: o.limit.accel[0] = bad; break;
                    case 3: o.wcs.shift[0] = bad; break;
                    case 4: o.wcs.rotary = bad; break;
                    case 5: o.chain.toolFrame.origin.x = bad; break;
                    case 6: o.wcs.frame.z.x = bad; break;   // 归一前拦（防静默归一）
                    default:
                        o.chain.joints[0].minT = bad;
                        want = XN_MACH_TOPO_BAD;   // 既有守卫 ⇒ 原码
                        break;
                }
                h = kHandleSentinel;
                XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &o, &h), want);
                XN_CHECK_EQ(h, kHandleSentinel);
            }
        }
        /* 主轴功率 / 扭矩此前由 `XN_MACH_TOPO_BAD` 拦下（既有守卫）⇒ 原码保留。 */
        XnMachineOpts badSp = BaseMachineOpts();
        badSp.spindle.powerKw = kInf;
        h = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &badSp, &h), XN_MACH_TOPO_BAD);
        XN_CHECK_EQ(h, kHandleSentinel);
    }

    /* ── W153（D-183 ①）：机床默认倍率的**写入面** `XnMachine_SetOverride` ──
     *   契约（`Machine.h`）：两个倍率都是**因子**（1.0 = 100%）、必须**有限且 > 0**；
     *   **两段式**——两字段**全部**校验通过后才**一次性**落笔 ⇒ 任一非法 ⇒ 机床的
     *   `feedOverride` / `rapidOverride` **逐字节未改写**（**不得只写了一半**）。
     *   并入本用例的理由：本用例是**机床实体的契约用例**（创建 / 版本自证 /
     *   失败契约 / 浮点守卫都在此），且已持有机床夹具与哨兵句柄 ⇒ 新写入面的
     *   失败契约与它同族。 */
    {
        XnMachineOpts mo = BaseMachineOpts();
        XnHandle mh = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &mo, &mh));
        XN_REQUIRE_TRUE(XnHandle_Valid(mh) != 0);

        const double kOne = 1.0;
        const double kHalf = 0.5;
        const double kQuarter = 0.25;
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();

        /* 初值：两个默认倍率恒为 **1.0**（因子；1.0 = 100%）⇒ 仿真侧的回落
         * **逐位中性**（安全阀 ⇒ 既有工时断言逐位不变）。 */
        XnMachine mach;
        memset(&mach, 0, sizeof(mach));
        XN_CHECK_STATUS(XnMachine_Ask(mh, &mach));
        XN_CHECK_TRUE(memcmp(&mach.feedOverride, &kOne, sizeof(double)) == 0);
        XN_CHECK_TRUE(memcmp(&mach.rapidOverride, &kOne, sizeof(double)) == 0);

        /* 合法写入 ⇒ 读回**逐位**相同（`XnMachine_Ask` 是**值拷贝** ⇒ 读-改-写可行）。 */
        XnMachineOverride ov;
        memset(&ov, 0, sizeof(ov));
        ov.structSize = static_cast<int32_t>(sizeof(XnMachineOverride));
        ov.feedOverride = kHalf;
        ov.rapidOverride = kQuarter;
        XN_CHECK_STATUS(XnMachine_SetOverride(mh, &ov));
        memset(&mach, 0, sizeof(mach));
        XN_CHECK_STATUS(XnMachine_Ask(mh, &mach));
        XN_CHECK_TRUE(memcmp(&mach.feedOverride, &kHalf, sizeof(double)) == 0);
        XN_CHECK_TRUE(memcmp(&mach.rapidOverride, &kQuarter, sizeof(double)) == 0);

        /* ── 两段式的取证：每一组非法输入 ⇒ `XN_BAD_PARAM` 且两个字段**逐字节
         *   未改写**（哨兵 = 上一次合法写入的 0.5 / 0.25）。**先判内容** ⇒
         *   `feedOverride` 合法而 `rapidOverride` 非法时**同样不得写半个字段**。 */
        struct BadCase {
            double      feed;    ///< 送入的 feedOverride
            double      rapid;   ///< 送入的 rapidOverride
            const char* what;    ///< 失败原因（打印用）
        };
        const BadCase bads[] = {
            {0.0,    kQuarter, "feed=0"},
            {-1.0,   kQuarter, "feed<0"},
            {kNan,   kQuarter, "feed=NaN"},
            {kInf,   kQuarter, "feed=+Inf"},
            {-kInf,  kQuarter, "feed=-Inf"},
            {kHalf,  0.0,      "rapid=0"},
            {kHalf,  -1.0,     "rapid<0"},
            {kHalf,  kNan,     "rapid=NaN"},
            {kHalf,  kInf,     "rapid=+Inf"},
            {kHalf,  -kInf,    "rapid=-Inf"},
        };
        const int32_t nBad = static_cast<int32_t>(sizeof(bads) / sizeof(bads[0]));
        for (int32_t i = 0; i < nBad; ++i) {   // 遍历按索引升序（确定性）
            XnMachineOverride b;
            memset(&b, 0, sizeof(b));
            b.structSize = static_cast<int32_t>(sizeof(XnMachineOverride));
            b.feedOverride = bads[i].feed;
            b.rapidOverride = bads[i].rapid;
            XN_CHECK_STATUS_EQ(XnMachine_SetOverride(mh, &b), XN_BAD_PARAM);
            XnMachine after;
            memset(&after, 0, sizeof(after));
            XN_CHECK_STATUS(XnMachine_Ask(mh, &after));
            XN_CHECK_TRUE(memcmp(&after.feedOverride, &kHalf, sizeof(double)) == 0);
            XN_CHECK_TRUE(memcmp(&after.rapidOverride, &kQuarter, sizeof(double)) == 0);
        }

        /* 版本自证：`structSize` 不符 ⇒ `XN_BAD_PARAM` 且实体逐字节未改写。 */
        {
            XnMachineOverride b;
            memset(&b, 0, sizeof(b));
            b.structSize = static_cast<int32_t>(sizeof(XnMachineOverride)) + 1;
            b.feedOverride = 2.0;
            b.rapidOverride = 3.0;
            XN_CHECK_STATUS_EQ(XnMachine_SetOverride(mh, &b), XN_BAD_PARAM);
            XnMachine after;
            memset(&after, 0, sizeof(after));
            XN_CHECK_STATUS(XnMachine_Ask(mh, &after));
            XN_CHECK_TRUE(memcmp(&after.feedOverride, &kHalf, sizeof(double)) == 0);
            XN_CHECK_TRUE(memcmp(&after.rapidOverride, &kQuarter, sizeof(double)) == 0);
        }

        /* 空指针 ⇒ `XN_BAD_PARAM`（不写任何东西）。 */
        XN_CHECK_STATUS_EQ(XnMachine_SetOverride(mh, nullptr), XN_BAD_PARAM);

        /* 句柄悬空 ⇒ `XN_STALE_HANDLE`（**不**误报 `XN_BAD_PARAM`：两类错误码
         * 各有各的归属，"属别的分区"与"未登记"是两回事）。悬空句柄的造法沿用本
         * 文件既有用例（翻世代号位 ⇒ 槽位还在、世代不匹配）。 */
        {
            XnMachineOverride b;
            memset(&b, 0, sizeof(b));
            b.structSize = static_cast<int32_t>(sizeof(XnMachineOverride));
            b.feedOverride = 2.0;
            b.rapidOverride = 3.0;
            const XnHandle stale = mh ^ static_cast<XnHandle>(0x1000000);
            XN_CHECK_STATUS_EQ(XnMachine_SetOverride(stale, &b), XN_STALE_HANDLE);
        }
    }

    TeardownPartition(&fx);
}

// ── D-35：工件坐标系的创建期归一与畸形拒绝 ────────────────────────────────
XN_TEST(Unit, MachineWcsNormalize)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnHandle h = kHandleSentinel;

    /* **未设置**（z 为零向量）⇒ 归一为机床系，且**创建成功**。
     * 防的回归：一刀切拒绝 ⇒ 所有零初始化 `XnMachineOpts` 的调用方全部失败，
     * 那是破坏性的（与 L8 `EffectiveWcs` 的"零向量 z 视为未给"约定冲突）。 */
    XnMachineOpts zeroWcs = BaseMachineOpts();
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &zeroWcs, &h));
    XN_CHECK_TRUE(XnHandle_Valid(h) != 0);

    XnMachine mach;
    memset(&mach, 0, sizeof(mach));
    XN_CHECK_STATUS(XnMachine_Ask(h, &mach));
    XN_CHECK_NEAR(mach.wcs.frame.z.x, 0.0, 1e-12, "D-35：z 归一为 (0,0,1) 的 x 分量");
    XN_CHECK_NEAR(mach.wcs.frame.z.y, 0.0, 1e-12, "D-35：z 归一为 (0,0,1) 的 y 分量");
    XN_CHECK_NEAR(mach.wcs.frame.z.z, 1.0, 1e-12, "D-35：z 归一为 (0,0,1) 的 z 分量");
    XN_CHECK_NEAR(mach.wcs.frame.x.x, 1.0, 1e-12, "D-35：x 归一为 (1,0,0) 的 x 分量");
    XN_CHECK_NEAR(mach.wcs.frame.x.y, 0.0, 1e-12, "D-35：x 归一为 (1,0,0) 的 y 分量");
    XN_CHECK_NEAR(mach.wcs.frame.x.z, 0.0, 1e-12, "D-35：x 归一为 (1,0,0) 的 z 分量");
    XN_CHECK_NEAR(mach.wcs.frame.y.y, 1.0, 1e-12, "D-35：y 归一为 (0,1,0) 的 y 分量");

    /* **z 非单位化 ⇒ 拒绝**（变换会带缩放 ⇒ 所有刀位"不可达"的误导性错误码）。 */
    XnMachineOpts scaled = BaseMachineOpts();
    scaled.wcs.frame.z = XnVec3{ 0.0, 0.0, 2.0 };
    scaled.wcs.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    scaled.wcs.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &scaled, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* **x 为零向量 ⇒ 拒绝**（正交化后仍是零 ⇒ 变换矩阵出现零列）。 */
    XnMachineOpts zeroX = BaseMachineOpts();
    zeroX.wcs.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    zeroX.wcs.frame.x = XnVec3{ 0.0, 0.0, 0.0 };
    zeroX.wcs.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &zeroX, &h), XN_MACH_TOPO_BAD);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* 正常坐标系：创建成功且**原样保留**（归一只在"明确未设置"时发生）。 */
    XnMachineOpts good = BaseMachineOpts();
    good.wcs.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
    good.wcs.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
    good.wcs.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
    good.wcs.shift[0] = 12.5;
    good.wcs.shift[1] = -3.0;
    good.wcs.shift[2] = 0.0;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &good, &h));
    memset(&mach, 0, sizeof(mach));
    XN_CHECK_STATUS(XnMachine_Ask(h, &mach));
    XN_CHECK_NEAR(mach.wcs.frame.z.z, 1.0, 1e-12, "解析：正常坐标系原样保留");
    XN_CHECK_NEAR(mach.wcs.shift[0], 12.5, 1e-12, "解析：G54 偏置原样保留");
    XN_CHECK_NEAR(mach.wcs.shift[1], -3.0, 1e-12, "解析：G54 偏置原样保留");

    TeardownPartition(&fx);
}

// ── 关节空间校核：有效行程取最严者，越限时回报首个越限关节 ───────────────
XN_TEST(Unit, MachineCheckJoint)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = BaseMachineOpts();
    XnHandle h = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &h));

    /* 全部在行程内 ⇒ XN_OK，出参为 -1（"无越限关节"）。 */
    int32_t out = 12345;
    const double inRange[3] = { 0.0, 0.0, 0.0 };
    XN_CHECK_STATUS(XnMachine_CheckJoint(h, inRange, 3, &out));
    XN_CHECK_EQ(out, -1);

    /* 越限 ⇒ XN_MACH_LIMIT，出参为**首个**越限关节下标。
     * 防的回归：不写 out ⇒ 调用方无法定位是哪根轴超了，只能逐轴试。 */
    const double overY[3] = { 0.0, 900.0, 0.0 };
    out = 12345;
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(h, overY, 3, &out), XN_MACH_LIMIT);
    XN_CHECK_EQ(out, 1);

    const double overBoth[3] = { 900.0, 900.0, 0.0 };
    out = 12345;
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(h, overBoth, 3, &out), XN_MACH_LIMIT);
    XN_CHECK_EQ(out, 0);

    /* 负向越限同样判超限（行程是双侧的）。 */
    const double underX[3] = { -600.0, 0.0, 0.0 };
    out = 12345;
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(h, underX, 3, &out), XN_MACH_LIMIT);
    XN_CHECK_EQ(out, 0);

    /* 机床行程比关节限位更严 ⇒ 取最严者（05 篇 §3.3）。 */
    XnMachineOpts tight = BaseMachineOpts();
    tight.limit.travel[0] = 100.0;    // X 轴机床行程 ±100（比关节的 ±500 严）
    XnHandle ht = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &tight, &ht));
    const double x200[3] = { 200.0, 0.0, 0.0 };
    out = 12345;
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(ht, x200, 3, &out), XN_MACH_LIMIT);
    XN_CHECK_EQ(out, 0);
    const double x50[3] = { 50.0, 0.0, 0.0 };
    out = 12345;
    XN_CHECK_STATUS(XnMachine_CheckJoint(ht, x50, 3, &out));
    XN_CHECK_EQ(out, -1);

    /* 关节数与链不一致 / 空指针：参数非法。 */
    out = 12345;
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(h, inRange, 5, &out), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(h, nullptr, 3, &out), XN_BAD_PARAM);

    /* 悬空句柄：世代不匹配 ⇒ 不得当成有效机床。 */
    XnHandle stale = h ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(stale, inRange, 3, &out), XN_STALE_HANDLE);

    /* ── W57：危害证明——`limit.travel[0] = NaN` ⇒ 行程判据**静默失效** ──────
     * 机制：判据写成 `travel > 0.0` ⇒ 对 NaN **恒为 false** ⇒ 该轴的机床行程
     * 被当成"未设置" ⇒ 只剩关节自身限位（±500）⇒ **超行程 100mm 的刀位被判为
     * "在行程内"**（`XN_OK`、出参 -1）——**静默答错**，方向为**漏报**（过切侧）。
     * 修复：建机即拒 ⇒ 这种机床**建不出来** ⇒ 答错无从发生。*/
    {
        XnMachineOpts tightOk = BaseMachineOpts();
        tightOk.limit.travel[0] = 300.0;        // 机床行程 ±300（比关节 ±500 严）
        XnHandle ho = kHandleSentinel;
        XN_CHECK_STATUS(XnMachine_Create(fx.id, &tightOk, &ho));
        const double x400[3] = { 400.0, 0.0, 0.0 };
        out = 12345;
        XN_CHECK_STATUS_EQ(XnMachine_CheckJoint(ho, x400, 3, &out), XN_MACH_LIMIT);
        XN_CHECK_EQ(out, 0);

        XnMachineOpts nanTravel = BaseMachineOpts();
        nanTravel.limit.travel[0] = std::numeric_limits<double>::quiet_NaN();
        XnHandle hn = kHandleSentinel;
        XN_CHECK_STATUS_EQ(XnMachine_Create(fx.id, &nanTravel, &hn), XN_BAD_PARAM);
        XN_CHECK_EQ(hn, kHandleSentinel);
    }

    TeardownPartition(&fx);
}
