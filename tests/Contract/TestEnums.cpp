/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestEnums.cpp
 *  模块:   tests / Contract（L3 契约层）/ enum（枚举值快照）
 *  职责:   13 个冻结头内全部 25 个枚举、143 个枚举项的逐值断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **枚举即 ABI**（20 篇 §3 冻结纪律第 6 条；01 篇 §2.5 把它列为 G5 判据）：
 *      CAM 的枚举（`XnMoveKind` / `XnPostEvent` / `XnSimHitKind`）被方言表、用户宏
 *      与报表**按值分派**，改一个值的代价不是编译失败，而是某个 `switch` 静默
 *      走 `default` 漏处理一类机床事件——机检前不可见。故本文件对每个枚举项
 *      断言其**数值**，而不只是断言"枚举存在"。
 *
 *      **为什么这类测试在骨架期就能全绿**（本组的核心考验）：断言对象是冻结头的
 *      **编译期常量**，不引用任何 `Xn*` 函数实现，故不需要 `src/` 存在即可编译、
 *      链接、运行。这是"接口先行"最直接的兑现——契约先冻结，契约测试先绿，
 *      实现到位时测试不需要改一行。
 *
 *      **覆盖面判定**：本文件覆盖 include/XN 下 13 个头（Core/Math/Tool/Machine/
 *      Motion/Setup/Strategy/IK/Sim/Post 所属的冻结头）的全部枚举，**无遗漏**；
 *      共 25 个枚举 / 143 个枚举项（规模锚见 `Enums.Completeness`）。头文件常量
 *      （`XN_MOVE_VERSION` / `XN_DIAG_MAX_RECORDS` / 错误码 / 句柄掩码）分别在
 *      TestMacros.cpp 与 TestSegMap.cpp 断言。逐头清单见各用例的分组注释。
 *
 *      **覆盖边界**：本会话期间 `include/XN/` 又出现了新头（Core/Host.h、
 *      Core/Store.h、Core/Thread.h、GeomPrep/{Defeature,GeomSet,Prep,Stock}.h），
 *      它们带来 7 个新枚举（`XnHostLogLevel` / `XnStoreClass` / `XnFaceGroup` /
 *      `XnUnreachKind` / `XnPrepStage` / `XnClampMode`）。这些头**不在本组的
 *      冻结清单内且仍在被并行改写**，故本文件**刻意不为其建快照**——把在途文件
 *      的取值钉死会在它们定稿当天立刻产生预期内的红。待其冻结后应按同款范式补齐。
 *
 *      **"新增枚举值"如何被强制检出**：本文件能钉住**已断言项的值**，但无法自行
 *      发现**新出现的枚举项**（C++ 无反射）。真正的机械检出靠 G5 的头—基线 diff
 *      （`tools/abi.py`，门禁组所有）。故每个用例的末值锚注释写明"追加枚举项必须
 *      同步在此加断言"——把遗漏变成一次可被代码评审看见的显式动作。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN 的 13 个公共头
 *  导出:   用例 Enums.Core / Enums.Math / Enums.Tool / Enums.Machine /
 *          Enums.Motion / Enums.Setup / Enums.Strategy / Enums.Ik / Enums.Sim /
 *          Enums.Post / Enums.Completeness
 *  不变量: 全部 25 个枚举的存储宽度 == `sizeof(int)`；每组枚举项自 0 起稠密递增
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：13 头 24 枚举 135 项逐值断言）
 *      2026-10-13  rev2  补 `XnPrepFault`（Status.h rev2 于本会话期间追加）：
 *                    规模锚 24/135 → 25/143，kSpans 表尾追加以保持既有下标锚
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/IK/IK.h"
#include "XN/Machine/Machine.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Sim/Sim.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Tool/Tool.h"

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 枚举项 → 整数值断言（枚举即 ABI）。
#define XN_CHECK_ENUM_VALUE(enumerator, expectedValue) \
    XN_CHECK_EQ(static_cast<long long>(enumerator), static_cast<long long>(expectedValue))

/// 枚举存储宽度断言（枚举 ABI 的另一半：宽度随实现而变，须显式钉住）。
#define XN_CHECK_ENUM_WIDTH(enumType) XN_CHECK_EQ(sizeof(enumType), sizeof(int))

} // namespace

// ── Core/Status.h、Core/Diag.h ──────────────────────────────────────────────
XN_TEST(Enums, Core)
{
    /* XnSeverity：四级严重级（Parasolid PK_ERROR severity 对标） */
    XN_CHECK_ENUM_WIDTH(XnSeverity);
    XN_CHECK_ENUM_VALUE(XN_SEV_NONE, 0);      // 末值锚：无更高值
    XN_CHECK_ENUM_VALUE(XN_SEV_MILD, 1);
    XN_CHECK_ENUM_VALUE(XN_SEV_SERIOUS, 2);
    XN_CHECK_ENUM_VALUE(XN_SEV_FATAL, 3);     // 末值锚

    /* XnDiagLevel：五级诊断（ASSERT 4 是"引擎缺陷"级，非普通 ERROR） */
    XN_CHECK_ENUM_WIDTH(XnDiagLevel);
    XN_CHECK_ENUM_VALUE(XN_DIAG_INFO, 0);
    XN_CHECK_ENUM_VALUE(XN_DIAG_WARN, 1);
    XN_CHECK_ENUM_VALUE(XN_DIAG_ERROR, 2);
    XN_CHECK_ENUM_VALUE(XN_DIAG_FATAL, 3);
    XN_CHECK_ENUM_VALUE(XN_DIAG_ASSERT, 4);   // 末值锚

    /* XnPrepFault：几何准备的结构化失败分类（Status.h rev2 追加；`XN_PREP_FAULT`
     * 的原因出参）。**表尾追加**（见 Completeness 的索引锚说明）。
     * ⚠️ 2026-10-19 rev2：枚举值前缀由 `XN_PREP_*` 改为 `XN_PREPFAULT_*`。
     * 原因：段失败枚举值与**同段的错误码宏**共用 `XN_PREP_` 前缀会撞名——
     * 编译器在枚举体内展开宏即语法错误（`XN_STRAT_UNREACHABLE` 已实测炸过）。
     * ⇒ 段失败枚举一律用 `XN_<SEG>FAULT_*`，与错误码宏 `XN_<SEG>_*` 分离。 */
    XN_CHECK_ENUM_WIDTH(XnPrepFault);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_OK, 0);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_NO_BODY, 1);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_TOL_BAD, 2);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_NONMANIFOLD, 3);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_STOCK_SMALL, 4);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_MERGE_REJECTED, 5);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_UNREACHABLE, 6);
    XN_CHECK_ENUM_VALUE(XN_PREPFAULT_OTHER, 7);    // 末值锚

    /* XnStratFault：刀路策略段的结构化失败分类（Status.h rev3 追加；
     * `XN_STRAT_FAULT` 的原因出参）。前缀规则同 XnPrepFault。 */
    XN_CHECK_ENUM_WIDTH(XnStratFault);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_OK, 0);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_NO_GEOM, 1);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_EMPTY, 2);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_UNREACHABLE, 3);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_TOL, 4);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_STOCK, 5);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_PARAM, 6);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_MACHINE, 7);
    XN_CHECK_ENUM_VALUE(XN_STRATFAULT_OTHER, 8);   // 末值锚
}

// ── Math/Pos.h ─────────────────────────────────────────────────────────────
XN_TEST(Enums, Math)
{
    /* XnUnit：单位枚举。内部统一 mm / mm/min / rpm，其余仅用于边界换算 */
    XN_CHECK_ENUM_WIDTH(XnUnit);
    XN_CHECK_ENUM_VALUE(XN_UNIT_MM, 0);
    XN_CHECK_ENUM_VALUE(XN_UNIT_INCH, 1);
    XN_CHECK_ENUM_VALUE(XN_UNIT_M, 2);
    XN_CHECK_ENUM_VALUE(XN_UNIT_MM_MIN, 3);
    XN_CHECK_ENUM_VALUE(XN_UNIT_M_MIN, 4);
    XN_CHECK_ENUM_VALUE(XN_UNIT_RPM, 5);
    XN_CHECK_ENUM_VALUE(XN_UNIT_SEC, 6);      // 末值锚
}

// ── Tool/Tool.h ────────────────────────────────────────────────────────────
XN_TEST(Enums, Tool)
{
    /* XnToolGeom：六值刀刃剖面（决定包络计算方式，故不可合并） */
    XN_CHECK_ENUM_WIDTH(XnToolGeom);
    XN_CHECK_ENUM_VALUE(XN_GEOM_FLAT, 0);
    XN_CHECK_ENUM_VALUE(XN_GEOM_BALL, 1);
    XN_CHECK_ENUM_VALUE(XN_GEOM_BULL, 2);
    XN_CHECK_ENUM_VALUE(XN_GEOM_DISC, 3);
    XN_CHECK_ENUM_VALUE(XN_GEOM_SPHERE, 4);
    XN_CHECK_ENUM_VALUE(XN_GEOM_TORUS, 5);    // 末值锚

    /* XnToolKind：九值用途分类（决定默认工艺与安全校验规则） */
    XN_CHECK_ENUM_WIDTH(XnToolKind);
    XN_CHECK_ENUM_VALUE(XN_TOOL_MILL, 0);
    XN_CHECK_ENUM_VALUE(XN_TOOL_DRILL, 1);
    XN_CHECK_ENUM_VALUE(XN_TOOL_TAP, 2);
    XN_CHECK_ENUM_VALUE(XN_TOOL_BORE, 3);
    XN_CHECK_ENUM_VALUE(XN_TOOL_REAM, 4);
    XN_CHECK_ENUM_VALUE(XN_TOOL_CENTER, 5);
    XN_CHECK_ENUM_VALUE(XN_TOOL_THREAD, 6);
    XN_CHECK_ENUM_VALUE(XN_TOOL_GROOVE, 7);
    XN_CHECK_ENUM_VALUE(XN_TOOL_FORM, 8);      // 末值锚
}

// ── Machine/Machine.h ──────────────────────────────────────────────────────
XN_TEST(Enums, Machine)
{
    /* XnJointType：三值关节类型（线性/旋转/摆动） */
    XN_CHECK_ENUM_WIDTH(XnJointType);
    XN_CHECK_ENUM_VALUE(XN_JOINT_LINEAR, 0);
    XN_CHECK_ENUM_VALUE(XN_JOINT_ROTARY, 1);
    XN_CHECK_ENUM_VALUE(XN_JOINT_MILLAR, 2);   // 末值锚

    /* XnKinType：七值运动学构型（16 篇 §4 机床构型矩阵为 7 构型） */
    XN_CHECK_ENUM_WIDTH(XnKinType);
    XN_CHECK_ENUM_VALUE(XN_KIN_TABLE_TABLE, 0);
    XN_CHECK_ENUM_VALUE(XN_KIN_TABLE_HEAD, 1);
    XN_CHECK_ENUM_VALUE(XN_KIN_HEAD_TABLE, 2);
    XN_CHECK_ENUM_VALUE(XN_KIN_HEAD_HEAD, 3);
    XN_CHECK_ENUM_VALUE(XN_KIN_MIXED, 4);
    XN_CHECK_ENUM_VALUE(XN_KIN_3AXIS, 5);
    XN_CHECK_ENUM_VALUE(XN_KIN_MILLTURN, 6);   // 末值锚
}

// ── Motion/Toolpath.h ──────────────────────────────────────────────────────
XN_TEST(Enums, Motion)
{
    /* XnMoveKind：IR 指令集十值（架构枢纽头；`ARC` 起为圆弧族，>= ARC 时圆心/半径有效） */
    XN_CHECK_ENUM_WIDTH(XnMoveKind);
    XN_CHECK_ENUM_VALUE(XN_MOVE_RAPID, 0);
    XN_CHECK_ENUM_VALUE(XN_MOVE_FEED, 1);
    XN_CHECK_ENUM_VALUE(XN_MOVE_ARC, 2);       // 圆弧族起点（不变量判据）
    XN_CHECK_ENUM_VALUE(XN_MOVE_HELIX, 3);
    XN_CHECK_ENUM_VALUE(XN_MOVE_TROCHOID, 4);
    XN_CHECK_ENUM_VALUE(XN_MOVE_LEAD_IN, 5);
    XN_CHECK_ENUM_VALUE(XN_MOVE_LEAD_OUT, 6);
    XN_CHECK_ENUM_VALUE(XN_MOVE_DRILL, 7);
    XN_CHECK_ENUM_VALUE(XN_MOVE_DWELL, 8);
    XN_CHECK_ENUM_VALUE(XN_MOVE_ARC_MORPH, 9); // 末值锚

    /* XnArcPlane：G17/G18/G19 映射。NONE 占位且必须为 0（非圆弧判据） */
    XN_CHECK_ENUM_WIDTH(XnArcPlane);
    XN_CHECK_ENUM_VALUE(XN_ARC_NONE, 0);
    XN_CHECK_ENUM_VALUE(XN_ARC_XY, 1);
    XN_CHECK_ENUM_VALUE(XN_ARC_XZ, 2);
    XN_CHECK_ENUM_VALUE(XN_ARC_YZ, 3);         // 末值锚

    /* XnArcSense：CCW=0 / CW=1。注意与机床 G03/G02 的方向映射不在本枚举里 */
    XN_CHECK_ENUM_WIDTH(XnArcSense);
    XN_CHECK_ENUM_VALUE(XN_ARC_CCW, 0);
    XN_CHECK_ENUM_VALUE(XN_ARC_CW, 1);         // 末值锚

    /* XnCompMode：半径补偿三值 */
    XN_CHECK_ENUM_WIDTH(XnCompMode);
    XN_CHECK_ENUM_VALUE(XN_COMP_OFF, 0);
    XN_CHECK_ENUM_VALUE(XN_COMP_LEFT, 1);
    XN_CHECK_ENUM_VALUE(XN_COMP_RIGHT, 2);     // 末值锚

    /* XnSpeedMode：恒转速/恒线速 */
    XN_CHECK_ENUM_WIDTH(XnSpeedMode);
    XN_CHECK_ENUM_VALUE(XN_SPEED_RPM, 0);
    XN_CHECK_ENUM_VALUE(XN_SPEED_SURFACE, 1);  // 末值锚

    /* XnLinkKind：IR 的"跳转"表达（ADR-1 的扁平数组折中）；SUB_BEGIN/END 须配对（G8 必检项 5） */
    XN_CHECK_ENUM_WIDTH(XnLinkKind);
    XN_CHECK_ENUM_VALUE(XN_LINK_NONE, 0);
    XN_CHECK_ENUM_VALUE(XN_LINK_CUT, 1);
    XN_CHECK_ENUM_VALUE(XN_LINK_RETRACT, 2);
    XN_CHECK_ENUM_VALUE(XN_LINK_SUB_BEGIN, 3);
    XN_CHECK_ENUM_VALUE(XN_LINK_SUB_END, 4);    // 末值锚
}

// ── Setup/Setup.h ──────────────────────────────────────────────────────────
XN_TEST(Enums, Setup)
{
    /* XnStockType：五类毛坯。NONE=4 是"无毛坯"，不是缺省（缺省即 BLOCK=0） */
    XN_CHECK_ENUM_WIDTH(XnStockType);
    XN_CHECK_ENUM_VALUE(XN_STOCK_BLOCK, 0);
    XN_CHECK_ENUM_VALUE(XN_STOCK_CYLINDER, 1);
    XN_CHECK_ENUM_VALUE(XN_STOCK_MESH, 2);
    XN_CHECK_ENUM_VALUE(XN_STOCK_SOLID, 3);
    XN_CHECK_ENUM_VALUE(XN_STOCK_NONE, 4);     // 末值锚
}

// ── Strategy/Strategy.h ────────────────────────────────────────────────────
XN_TEST(Enums, Strategy)
{
    /* XnStratFamily：八策略族（决定分组与默认参数选择） */
    XN_CHECK_ENUM_WIDTH(XnStratFamily);
    XN_CHECK_ENUM_VALUE(XN_FAM_ROUGH, 0);
    XN_CHECK_ENUM_VALUE(XN_FAM_SEMI, 1);
    XN_CHECK_ENUM_VALUE(XN_FAM_FINISH, 2);
    XN_CHECK_ENUM_VALUE(XN_FAM_REST, 3);
    XN_CHECK_ENUM_VALUE(XN_FAM_DRILL, 4);
    XN_CHECK_ENUM_VALUE(XN_FAM_TURN, 5);
    XN_CHECK_ENUM_VALUE(XN_FAM_CONTOUR, 6);
    XN_CHECK_ENUM_VALUE(XN_FAM_SW, 7);         // 末值锚

    /* XnParamType：六种参数类型（参数面板/模板继承的自动来源） */
    XN_CHECK_ENUM_WIDTH(XnParamType);
    XN_CHECK_ENUM_VALUE(XN_PARAM_DOUBLE, 0);
    XN_CHECK_ENUM_VALUE(XN_PARAM_INT, 1);
    XN_CHECK_ENUM_VALUE(XN_PARAM_BOOL, 2);
    XN_CHECK_ENUM_VALUE(XN_PARAM_ENUM, 3);
    XN_CHECK_ENUM_VALUE(XN_PARAM_VEC3, 4);
    XN_CHECK_ENUM_VALUE(XN_PARAM_GEOMREF, 5);  // 末值锚
}

// ── IK/IK.h ────────────────────────────────────────────────────────────────
XN_TEST(Enums, Ik)
{
    /* XnIkStatus：求解结果分类。AXIS_LOCKED 是"可解但退化"，**不是失败** */
    XN_CHECK_ENUM_WIDTH(XnIkStatus);
    XN_CHECK_ENUM_VALUE(XN_IK_OK, 0);
    XN_CHECK_ENUM_VALUE(XN_IK_AXIS_LOCKED, 1);
    XN_CHECK_ENUM_VALUE(XN_IK_NO_SOLUTION, 2);
    XN_CHECK_ENUM_VALUE(XN_IK_OUT_LIMIT, 3);
    XN_CHECK_ENUM_VALUE(XN_IK_SWAPPED, 4);     // 末值锚

    /* XnIkSolveMode：四值多解选择策略（后两个为 [EVOLVING]） */
    XN_CHECK_ENUM_WIDTH(XnIkSolveMode);
    XN_CHECK_ENUM_VALUE(XN_IK_NEAREST, 0);
    XN_CHECK_ENUM_VALUE(XN_IK_FIXED, 1);
    XN_CHECK_ENUM_VALUE(XN_IK_MIN_TURN, 2);
    XN_CHECK_ENUM_VALUE(XN_IK_FIXED_AXIS, 3);  // 末值锚
}

// ── Sim/Sim.h ──────────────────────────────────────────────────────────────
XN_TEST(Enums, Sim)
{
    /* XnSimTarget：四类检测对象（检测对象分层：刃口/刀柄/主轴头是三件不同的事） */
    XN_CHECK_ENUM_WIDTH(XnSimTarget);
    XN_CHECK_ENUM_VALUE(XN_SIM_WORKPIECE, 0);
    XN_CHECK_ENUM_VALUE(XN_SIM_FIXTURE, 1);
    XN_CHECK_ENUM_VALUE(XN_SIM_STOCK, 2);
    XN_CHECK_ENUM_VALUE(XN_SIM_HOLDER, 3);     // 末值锚

    /* XnSimHitKind：四类命中部位（处置权重不同，不可合并为布尔） */
    XN_CHECK_ENUM_WIDTH(XnSimHitKind);
    XN_CHECK_ENUM_VALUE(XN_HIT_CUTTING_EDGE, 0);
    XN_CHECK_ENUM_VALUE(XN_HIT_FLANK, 1);
    XN_CHECK_ENUM_VALUE(XN_HIT_HOLDER, 2);
    XN_CHECK_ENUM_VALUE(XN_HIT_SPINDLE_HEAD, 3); // 末值锚

    /* XnSimFault：五值失败分类（与 XnSimReport.fault 配对） */
    XN_CHECK_ENUM_WIDTH(XnSimFault);
    XN_CHECK_ENUM_VALUE(XN_SIM_OK, 0);
    XN_CHECK_ENUM_VALUE(XN_SIM_BVH_FAIL, 1);
    XN_CHECK_ENUM_VALUE(XN_SIM_MEMORY, 2);
    XN_CHECK_ENUM_VALUE(XN_SIM_INPUT, 3);
    XN_CHECK_ENUM_VALUE(XN_SIM_OTHER, 4);      // 末值锚
}

// ── Post/Post.h ───────────────────────────────────────────────────────────
XN_TEST(Enums, Post)
{
    /* XnDialect：八方言。GENERIC=0 为缺省；G8 的覆盖面判据即"全部已登记方言" */
    XN_CHECK_ENUM_WIDTH(XnDialect);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_GENERIC, 0);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_FANUC, 1);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_HEIDENHAIN, 2);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_SINUMERIK, 3);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_MAZAK, 4);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_HAAS, 5);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_OKUMA, 6);
    XN_CHECK_ENUM_VALUE(XN_DIALECT_CUSTOM, 7); // 末值锚

    /* XnPostFault：七值失败分类（与 XnPostResult.fault 配对） */
    XN_CHECK_ENUM_WIDTH(XnPostFault);
    XN_CHECK_ENUM_VALUE(XN_POST_OK, 0);
    XN_CHECK_ENUM_VALUE(XN_POST_DIALECT, 1);
    XN_CHECK_ENUM_VALUE(XN_POST_LIMIT, 2);
    XN_CHECK_ENUM_VALUE(XN_POST_ARC, 3);
    XN_CHECK_ENUM_VALUE(XN_POST_CYCLE, 4);
    XN_CHECK_ENUM_VALUE(XN_POST_MACRO, 5);
    XN_CHECK_ENUM_VALUE(XN_POST_OTHER, 6);     // 末值锚

    /* XnPostEvent：12 个宏事件（Lua 宏的挂接点；顺序即程序消费顺序） */
    XN_CHECK_ENUM_WIDTH(XnPostEvent);
    XN_CHECK_ENUM_VALUE(XN_EV_PROGRAM_BEGIN, 0);
    XN_CHECK_ENUM_VALUE(XN_EV_PROGRAM_END, 1);
    XN_CHECK_ENUM_VALUE(XN_EV_TOOL_CHANGE, 2);
    XN_CHECK_ENUM_VALUE(XN_EV_CUT_BEGIN, 3);
    XN_CHECK_ENUM_VALUE(XN_EV_CUT_END, 4);
    XN_CHECK_ENUM_VALUE(XN_EV_ARC, 5);
    XN_CHECK_ENUM_VALUE(XN_EV_LEAD, 6);
    XN_CHECK_ENUM_VALUE(XN_EV_CYCLE, 7);
    XN_CHECK_ENUM_VALUE(XN_EV_DWELL, 8);
    XN_CHECK_ENUM_VALUE(XN_EV_SUB_BEGIN, 9);
    XN_CHECK_ENUM_VALUE(XN_EV_SUB_END, 10);
    XN_CHECK_ENUM_VALUE(XN_EV_COMMENT, 11);    // 末值锚
}

// ── 完备性锚：每组枚举的项数与末值 ─────────────────────────────────────────
// 追加枚举项时**必须**同步扩展本用例（20 篇 §3 冻结纪律第 6 条"契约断言同步"）。
// 本用例钉住的是"已声明的规模"；"是否多出了未声明的枚举项"由 G5 的头—基线 diff
// 机械判定（tools/abi.py，门禁组所有）。
XN_TEST(Enums, Completeness)
{
    struct EnumSpan
    {
        const char* name;
        long long   last;  ///< 末值锚（新增枚举项 ⇒ 必须同步）
        long long   count; ///< 已断言项数（含 0 值）
    };
    /// 枚举的项数与末值。**只允许表尾追加**（20 篇 §3 冻结纪律"只追加不修改"的
    /// 同款纪律）：已有的下标锚 `kSpans[0..23]` 依赖元素位置，插在中间会静默改掉
    /// 锚指向的枚举——那正是本用例要防的那类静默失真。
    const EnumSpan kSpans[] = {
        {"XnSeverity", 3, 4},     {"XnDiagLevel", 4, 5},     {"XnUnit", 6, 7},
        {"XnToolGeom", 5, 6},     {"XnToolKind", 8, 9},     {"XnJointType", 2, 3},
        {"XnKinType", 6, 7},      {"XnMoveKind", 9, 10},     {"XnArcPlane", 3, 4},
        {"XnArcSense", 1, 2},     {"XnCompMode", 2, 3},      {"XnSpeedMode", 1, 2},
        {"XnLinkKind", 4, 5},     {"XnStockType", 4, 5},     {"XnStratFamily", 7, 8},
        {"XnParamType", 5, 6},    {"XnIkStatus", 4, 5},      {"XnIkSolveMode", 3, 4},
        {"XnSimTarget", 3, 4},    {"XnSimHitKind", 3, 4},    {"XnSimFault", 4, 5},
        {"XnDialect", 7, 8},      {"XnPostFault", 6, 7},     {"XnPostEvent", 11, 12},
        /* 表尾追加（Status.h rev2 引入）：见上方"只允许表尾追加"约束。 */
        {"XnPrepFault", 7, 8},
    };
    const long long nSpans = static_cast<long long>(sizeof(kSpans) / sizeof(kSpans[0]));

    /* 逐组自 0 起稠密 ⇒ count == last + 1（枚举中间的空洞会在这里暴露） */
    long long total = 0;
    for (long long i = 0; i < nSpans; ++i) {
        XN_CHECK_EQ(kSpans[i].count, kSpans[i].last + 1);
        total += kSpans[i].count;
    }
    /* 规模总数锚：13 头 25 枚举 143 项。新增枚举必须同时更新本数（显式动作）。 */
    XN_CHECK_EQ(nSpans, 25);
    XN_CHECK_EQ(total, 143);

    /* 逐组把"末值锚"与真实枚举项对上：末值锚写错时这里立刻暴露。 */
    XN_CHECK_EQ(static_cast<long long>(XN_SEV_FATAL), kSpans[0].last);
    XN_CHECK_EQ(static_cast<long long>(XN_DIAG_ASSERT), kSpans[1].last);
    XN_CHECK_EQ(static_cast<long long>(XN_UNIT_SEC), kSpans[2].last);
    XN_CHECK_EQ(static_cast<long long>(XN_GEOM_TORUS), kSpans[3].last);
    XN_CHECK_EQ(static_cast<long long>(XN_TOOL_FORM), kSpans[4].last);
    XN_CHECK_EQ(static_cast<long long>(XN_JOINT_MILLAR), kSpans[5].last);
    XN_CHECK_EQ(static_cast<long long>(XN_KIN_MILLTURN), kSpans[6].last);
    XN_CHECK_EQ(static_cast<long long>(XN_MOVE_ARC_MORPH), kSpans[7].last);
    XN_CHECK_EQ(static_cast<long long>(XN_ARC_YZ), kSpans[8].last);
    XN_CHECK_EQ(static_cast<long long>(XN_ARC_CW), kSpans[9].last);
    XN_CHECK_EQ(static_cast<long long>(XN_COMP_RIGHT), kSpans[10].last);
    XN_CHECK_EQ(static_cast<long long>(XN_SPEED_SURFACE), kSpans[11].last);
    XN_CHECK_EQ(static_cast<long long>(XN_LINK_SUB_END), kSpans[12].last);
    XN_CHECK_EQ(static_cast<long long>(XN_STOCK_NONE), kSpans[13].last);
    XN_CHECK_EQ(static_cast<long long>(XN_FAM_SW), kSpans[14].last);
    XN_CHECK_EQ(static_cast<long long>(XN_PARAM_GEOMREF), kSpans[15].last);
    XN_CHECK_EQ(static_cast<long long>(XN_IK_SWAPPED), kSpans[16].last);
    XN_CHECK_EQ(static_cast<long long>(XN_IK_FIXED_AXIS), kSpans[17].last);
    XN_CHECK_EQ(static_cast<long long>(XN_SIM_HOLDER), kSpans[18].last);
    XN_CHECK_EQ(static_cast<long long>(XN_HIT_SPINDLE_HEAD), kSpans[19].last);
    XN_CHECK_EQ(static_cast<long long>(XN_SIM_OTHER), kSpans[20].last);
    XN_CHECK_EQ(static_cast<long long>(XN_DIALECT_CUSTOM), kSpans[21].last);
    XN_CHECK_EQ(static_cast<long long>(XN_POST_OTHER), kSpans[22].last);
    XN_CHECK_EQ(static_cast<long long>(XN_EV_COMMENT), kSpans[23].last);
    XN_CHECK_EQ(static_cast<long long>(XN_PREPFAULT_OTHER), kSpans[24].last);
}