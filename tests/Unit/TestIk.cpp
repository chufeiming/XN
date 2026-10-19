/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestIk.cpp
 *  模块:   tests / Unit（L2 单元层）/ ik（L8 机床运动学）
 *  职责:   对 src/IK/ 的正逆运动学做**往返数值**断言（FK∘IK = 恒等）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **IK 与 FK 互为验证工具**（`IK.h` 的 @note）：刀路里存的是刀尖位置 +
 *      刀轴向量，关节角是选定机床后才解出来的。故"解出来的角度代回正运动学
 *      是否还原原刀位"是本层**唯一**能同时钉住两侧实现的判据——只测 IK 的
 *      自洽（角度落在区间内）或只测 FK 的自洽（输出是个合法位姿）都不够。
 *
 *      **往返的构造方式**（本用例的核心手法）：不手工编造目标刀位，而是
 *      ① 用 FK 从**已知的关节角**生成 (tip, axis)，② 把这对值喂给 IK，
 *      ③ 再用 IK 解出的关节角走一次 FK，④ 比较两次 FK 的输出。
 *      这样期望值来自**正运动学本身**（无外部权威解可比），而"两次 FK 必相等"
 *      是一条**解析上必须成立**的恒等式。手工编造目标刀位则不行——那样只能
 *      测到"IK 返回了一个看起来合法的解"，测不到"它解的是不是原来那个解"。
 *
 *      **容差依据**：负责人在 T-T 五轴机上实测的往返偏差为
 *      **刀尖 1.46e-14 mm / 刀轴 0.000000°**（见《23 篇》D-35 附带记录）。
 *      本用例取 **1e-9 mm / 1e-9°**，比实测基线宽 5 个数量级（足以吸收不同
 *      平台与编译器的浮点差异），又远严于任何工程容差——它是**浮点噪声量级**的
 *      判据，不是"差不多就行"。
 *
 *      **三轴机的刀轴是机床属性，不是刀路属性**（ADR-5）：三轴机的 IK 退化为
 *      恒等映射，链的零位刀轴即其唯一可达刀轴；目标刀轴与之不匹配即无解
 *      （`XN_MACH_LIMIT`），而不是"解出一个歪的刀轴来"。这条单独断言。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Store.h、
 *           XN/Core/Thread.h、XN/IK/IK.h、XN/Machine/Machine.h
 *  导出:   用例 Unit.IkThreeAxisAnalytic / Unit.IkFkIkRoundTrip /
 *          Unit.IkFailureContract
 *  不变量: FK(IK(FK(q))) 的刀尖与刀轴与 FK(q) 一致（在 1e-9 容差内）
 *  线程:   单线程（测试工具；实体表为分区隔离，本用例单分区单线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W27 测试组：L8 运动学的 FK/IK 往返数值断言）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/IK/IK.h"
#include "XN/Machine/Machine.h"

#include <math.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 往返容差（mm / 度）。依据：负责人实测基线 1.46e-14 mm / 0.000000°，
/// 此处放宽 5 个数量级以吸收平台差异，仍是浮点噪声量级。
constexpr double kTipTolMm = 1e-9;
constexpr double kAxisTolDeg = 1e-9;

/// 测试夹具：上下文 + 分区（分区即锁域，实体创建要求调用线程已绑定分区）。
struct XnTestPartition
{
    XnContext*   ctx = nullptr;  ///< 引擎上下文
    XnPartition* part = nullptr; ///< 分区
    int32_t      id = 0;         ///< 分区号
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

/// 点积。
double Dot(XnVec3 a, XnVec3 b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

/// 叉积。
XnVec3 Cross(XnVec3 a, XnVec3 b)
{
    return XnVec3{ a.y * b.z - a.z * b.y,
                   a.z * b.x - a.x * b.z,
                   a.x * b.y - a.y * b.x };
}

/// 两单位向量之间的夹角（度）。
/// @note 用 `atan2(|a×b|, a·b)` 而非 `acos(a·b)`：acos 在夹角趋近 0 时
///       丢失精度（导数发散），会把 1e-8 级的误差放大成 1e-4 级。
double AngleDeg(XnVec3 a, XnVec3 b)
{
    const double c = Dot(a, b);
    const XnVec3 cr = Cross(a, b);
    const double s = sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
    return atan2(s, c) * 180.0 / 3.14159265358979323846;
}

/// 两点之间的距离（mm）。
double Dist(XnVec3 a, XnVec3 b)
{
    const double dx = a.x - b.x;
    const double dy = a.y - b.y;
    const double dz = a.z - b.z;
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 构造合法的三轴机（三轴机是 IK 的解析基准：旋转步恒等，退化为线性解）。
XnMachineOpts ThreeAxisOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W27_3AXIS";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造合法的台台（T-T）五轴机：物理串联序 [B][C][X][Y][Z]。
/// @note 旋转轴**全在平移块之前**（`Machine.h` rev2 勘误：关节序列 = 物理
///       串联序；T-T 双摆台的旋转轴在 X/Y/Z **之下**）。
XnMachineOpts TableTableOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W27_TT_5AXIS";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_TABLE_TABLE;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 构造默认 IK 选项（工件系留零 ⇒ 取机床默认工件坐标系）。
XnIkOpts BaseIkOpts()
{
    XnIkOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    o.mode = XN_IK_NEAREST;
    o.lockAxis = -1;
    o.work = XnFrame{};
    o.nPrev = 0;       // 长度不符 ⇒ prev 全 0（首刀位）
    o.tolDeg = 0.0;    // <= 0 ⇒ 用默认 0.01
    return o;
}

} // namespace

// ── 三轴机：解析基准（FK 是恒等映射，IK 退化为线性解）────────────────────
XN_TEST(Unit, IkThreeAxisAnalytic)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = ThreeAxisOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    /* **解析对照**：三轴机无旋转关节 ⇒ FK 退化为 (qx, qy, qz) 与刀轴 +Z。
     * 往返：FK → IK → FK 必须逐项还原。 */
    const double q[3] = { 10.0, -20.0, 30.0 };
    XnVec3 tip;
    XnAxis axis;
    XN_CHECK_STATUS(XnIk_Forward(mach, q, 3, &tip, &axis));
    XN_CHECK_NEAR(tip.x, 10.0, 1e-12, "解析：三轴机 FK 的 x = 关节角 x");
    XN_CHECK_NEAR(tip.y, -20.0, 1e-12, "解析：三轴机 FK 的 y = 关节角 y");
    XN_CHECK_NEAR(tip.z, 30.0, 1e-12, "解析：三轴机 FK 的 z = 关节角 z");
    XN_CHECK_NEAR(axis.x, 0.0, 1e-15, "解析：三轴机零位刀轴 = +Z");
    XN_CHECK_NEAR(axis.y, 0.0, 1e-15, "解析：三轴机零位刀轴 = +Z");
    XN_CHECK_NEAR(axis.z, 1.0, 1e-15, "解析：三轴机零位刀轴 = +Z");

    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &res));
    XN_CHECK_EQ(res.nJoints, 3);
    XN_CHECK_EQ(static_cast<long long>(res.status), static_cast<long long>(XN_IK_OK));
    XN_CHECK_NEAR(res.joints[0], 10.0, 1e-9, "解析：IK 还原 X 关节角");
    XN_CHECK_NEAR(res.joints[1], -20.0, 1e-9, "解析：IK 还原 Y 关节角");
    XN_CHECK_NEAR(res.joints[2], 30.0, 1e-9, "解析：IK 还原 Z 关节角");
    XN_CHECK_NEAR(res.axisErr, 0.0, 1e-9, "解析：刀轴误差为 0（退化到恒等映射）");

    /* 三轴机的刀轴是**机床属性**：目标刀轴与链零位刀轴不匹配 ⇒ 无解
     * （ADR-5）。防的回归：三轴机"解出"一个歪刀轴 ⇒ 刀路带着一个机床做不到
     * 的姿态下发到机床。 */
    const XnAxis tilted = XnVec3{ 1.0, 0.0, 0.0 };
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &tilted, &opts, &res), XN_MACH_LIMIT);

    TeardownPartition(&fx);
}

// ── T-T 五轴机：FK∘IK 往返（负责人实测基线 1.46e-14 mm / 0.000000°）──────
XN_TEST(Unit, IkFkIkRoundTrip)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = TableTableOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    /* 6 组关节角：全零、大小角度混合、含负值、含非 +Z 的斜刀轴。
     * 期望值**不手工编造**——由 FK 生成，故"两次 FK 必相等"是被测的恒等式。 */
    const double cases[6][5] = {
        {   0.0,    0.0,    0.0,   0.0,   0.0 },
        {  10.0,   15.0,  100.0, 200.0, -50.0 },
        { -25.0,   30.0,  -80.0,  40.0, 120.0 },
        {   5.0,  -40.0,    0.0,   0.0,   0.0 },
        {  35.0,  -20.0,  250.0, -150.0,  75.0 },
        { -10.0,   45.0,  -20.0,  10.0, -30.0 }
    };

    for (int i = 0; i < 6; ++i) {
        const double* q = cases[i];

        /* ① 正运动学：由关节角生成刀位。 */
        XnVec3 tip;
        XnAxis axis;
        XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

        /* ② 逆运动学：从刀位解回关节角。 */
        memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &res));
        XN_CHECK_EQ(res.nJoints, 5);
        XN_CHECK_TRUE(res.axisErr <= 1e-9);

        /* ③ 把解出的角度代回正运动学 ⇒ 必须还原原刀位。 */
        XnVec3 tip2;
        XnAxis axis2;
        XN_CHECK_STATUS(XnIk_Forward(mach, res.joints, 5, &tip2, &axis2));

        const double tipErr = Dist(tip, tip2);
        const double axisErr = AngleDeg(axis, axis2);
        XN_CHECK_NEAR(tipErr, 0.0, kTipTolMm,
                      "解析：FK(IK(FK(q))) 的刀尖偏差为 0（基线 1.46e-14 mm）");
        XN_CHECK_NEAR(axisErr, 0.0, kAxisTolDeg,
                      "解析：FK(IK(FK(q))) 的刀轴偏差为 0（基线 0.000000°）");
    }

    /* **同一刀位求解两次 ⇒ 逐位相同**（P6 确定性：同输入 ⇒ 同输出）。
     * 防的回归：解算过程中用了无序容器/哈希序 ⇒ 同一刀位两次出不同的 A/B/C，
     * 刀路在机床上来回跳动（"抖动"是五轴最典型的现场故障）。 */
    XnVec3 tip;
    XnAxis axis;
    const double q[5] = { 12.0, 18.0, 60.0, 30.0, -20.0 };
    XN_CHECK_STATUS(XnIk_Forward(mach, q, 5, &tip, &axis));

    XnIkResult r1;
    memset(&r1, 0, sizeof(r1));
    r1.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &r1));
    XnIkResult r2;
    memset(&r2, 0, sizeof(r2));
    r2.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    XN_CHECK_STATUS(XnIk_Solve(mach, &tip, &axis, &opts, &r2));
    for (int j = 0; j < 5; ++j) {
        XN_CHECK_NEAR(r2.joints[j], r1.joints[j], 0.0,
                      "P6：同输入两次求解的关节角逐位相同");
    }
    XN_CHECK_NEAR(r2.axisErr, r1.axisErr, 0.0, "P6：同输入两次求解的误差逐位相同");

    TeardownPartition(&fx);
}

// ── 失败契约：版本自证、空指针、悬空句柄、关节数不符 ─────────────────────
XN_TEST(Unit, IkFailureContract)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    XnMachineOpts m = ThreeAxisOpts();
    XnHandle mach = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnMachine_Create(fx.id, &m, &mach));

    XnIkOpts opts = BaseIkOpts();
    XnIkResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));

    const XnVec3 tip = XnVec3{ 10.0, 20.0, 30.0 };
    const XnAxis axis = XnVec3{ 0.0, 0.0, 1.0 };

    /* 版本自证：出参 structSize 不符 ⇒ 参数非法（绝不按旧布局解释）。 */
    XnIkResult badRes = res;
    badRes.structSize = static_cast<int32_t>(sizeof(XnIkResult)) + 1;
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &opts, &badRes), XN_BAD_PARAM);

    /* 入参选项的 structSize 不符 ⇒ 参数非法。 */
    XnIkOpts badOpts = opts;
    badOpts.structSize = static_cast<int32_t>(sizeof(XnIkOpts)) + 1;
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &badOpts, &res), XN_BAD_PARAM);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, nullptr, &axis, &opts, &res), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, nullptr, &opts, &res), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Solve(mach, &tip, &axis, &opts, nullptr), XN_BAD_PARAM);

    /* 悬空机床句柄：世代不匹配 ⇒ 不得当成有效机床继续解算。 */
    XnHandle stale = mach ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnIk_Solve(stale, &tip, &axis, &opts, &res), XN_STALE_HANDLE);

    /* 正运动学：关节数与链不符 / 空指针 ⇒ 参数非法。 */
    XnVec3 outTip;
    XnAxis outAxis;
    const double q[3] = { 0.0, 0.0, 0.0 };
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 5, &outTip, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, nullptr, 3, &outTip, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 3, nullptr, &outAxis), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(mach, q, 3, &outTip, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnIk_Forward(stale, q, 3, &outTip, &outAxis), XN_STALE_HANDLE);

    TeardownPartition(&fx);
}
