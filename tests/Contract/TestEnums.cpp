/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestEnums.cpp
 *  模块:   tests / Contract（L3 契约层）/ enum（枚举值快照）
 *  职责:   全部公共头枚举的逐值断言 + 编译期完备性闸 + 规模锚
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
 *      **覆盖面**：本文件覆盖 include/XN 下**全部**公共头的**全部**枚举——
 *      104 个枚举 / 625 个枚举项（规模锚见 `Enums.Completeness`）。头文件常量
 *      （`XN_MOVE_VERSION` / `XN_DIAG_MAX_RECORDS` / 错误码 / 句柄掩码）分别在
 *      TestMacros.cpp 与 TestSegMap.cpp 断言。**枚举项的数值清单**在
 *      `Contract/EnumRegistry.h`（人手抄的冻结转写），本文件是它的消费者。
 *
 *      **"新增枚举项"如何被强制检出——两级机制**：
 *        ① **编译期（本文件的穷尽 switch）**：每个枚举都有一个**不写 default** 的
 *           `switch`，其 `case` 覆盖该枚举的**全部**枚举项。头里给已登记的枚举
 *           追加一个枚举项 ⇒ GCC 的 `-Wswitch` 报警（点名漏掉的枚举项）⇒ 工程的
 *           `-Werror` ⇒ **构建失败**。这一级**不依赖构建机上有没有源码树**，
 *           是最强的一级。（机制已实测：漏一个枚举项时 GCC 报
 *           `enumeration value 'X' not handled in switch [-Werror=switch]`。）
 *        ② **头—登记表比对（`tests/Contract/scan_enums.py`）**：头里**新增一个
 *           枚举类型**（连 switch 都没有对应物）时 ① 无从触发，由本脚本把
 *           "头里的枚举集合"与"契约测试登记的枚举集合"机械求差，**漏了就判红**。
 *           这一级必须读源码，故在有源码树的地方跑（CI / 开发机）。
 *      ⇒ ①挡住"加了枚举项"，②挡住"加了枚举类型"，合起来才是完整的"不漏"。
 *
 *      **手抄表 vs 自动发现，各自的局限**（本组最需要说清的一笔账）：
 *        · **手抄表**（本文件 + EnumRegistry.h）能保证"**抄过的没变**"：
 *          头里改一个值 ⇒ 逐值断言立刻红。它**保证不了"没漏"**——新枚举没有
 *          对应断言时，抄过的那些照样全绿。⇒ 手抄表单独用是**不够**的。
 *        · **自动发现**（穷尽 switch + 扫描脚本）能保证"**不漏**"，但它
 *          **不保证"抄对了"**：脚本只能发现"多/少"，不能替你判断某个值是不是
 *          业务上正确的值。⇒ 两者**互为补充而非替代**，缺一不可。
 *      本文件因此同时具备二者：逐值断言（抄过的没变）+ 穷尽 switch 与扫描脚本
 *      （没漏）。
 *
 *      **用例名的约束（须记录在案）**：本组**不拥有** `tests/Framework/TestMain.cpp`
 *      （用例声明清单）与 `tests/CMakeLists.txt`（用例登记），故**不能新增用例名**，
 *      也不能新增会被编译的 .cpp。后果是：GeomPrep（L4）、Plan（L11）、IO（L12）
 *      三个域**没有自己的用例名**，其枚举并入语义最接近的既有用例
 *      （GeomPrep→Setup、Plan→Strategy、IO→Post）。这是**归属妥协**，
 *      不是覆盖缺口——每个枚举项仍逐值断言，只是不在同名用例里。
 *      建议（见交付报告）：由清单所有者增补 `Enums.GeomPrep` / `Enums.Plan` /
 *      `Enums.Io` 三个用例名，把这三域拆出来。
 *
 *      **既有下标锚不许漂移**：既有 25 个枚举在锚表中的**下标保持不变**
 *      （`kSpans[0]` 仍是 `XnSeverity`），新枚举一律**表尾追加**
 *      （20 篇 §3 冻结纪律"只追加不修改"的同款纪律）——插在中间会静默改掉锚
 *      指向的枚举，那正是本机制要防的那类静默失真。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、Contract/EnumRegistry.h、
 *           XN 的全部公共头
 *  导出:   用例 Enums.Core / Enums.Math / Enums.Tool / Enums.Machine /
 *          Enums.Motion / Enums.Setup / Enums.Strategy / Enums.Ik / Enums.Sim /
 *          Enums.Post / Enums.Completeness
 *  不变量: 全部枚举的存储宽度 == `sizeof(int)`；每组枚举项自 0 起严格递增，
 *          且形态为"稠密（0..n-1）"或"纯位标志（0 + 2 的幂）"二者之一
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  **W300 单①**：**追加** `XnPostWcsVerdict`（6 项：0..5
 *                    稠密）⇒ 规模锚 104/625 → **105/631**；锚表**表尾追加**一行
 *                    （`{"XnPostWcsVerdict", "XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL",
 *                    5, 6}`）以保持既有下标锚 `kSpans[0..24]` **不漂移**。
 *                    其**穷尽 switch**（`Ordinal_postWcsVerdict`）由
 *                    `XN_ENUM_REGISTRY` 自动展开 ⇒ 头里给它追加枚举项即
 *                    `-Wswitch` + `-Werror` ⇒ **构建失败**。
 *      2026-10-21  rev4  **W113' / D-149**：两族各**追加一项**（既有项的值与顺序
 *                    一个未动）：`XnPostEvent` 追加 `XN_EV_STATION = 12`、
 *                    `XnNcBlockFlag` 追加 `XN_NC_BLOCK_STATION = 512` ⇒ 规模锚
 *                    623 → **625**（+2）；锚表两行同步（末值锚 `XN_EV_STATION` /
 *                    `XN_NC_BLOCK_STATION`，项数 +1）；末值锚断言
 *                    （`kSpans[23]`）同步为 `XN_EV_STATION`。
 *      2026-10-13  rev1  初版（骨架期：13 头 24 枚举 135 项逐值断言）
 *      2026-10-13  rev2  补 `XnPrepFault`（Status.h rev2 于本会话期间追加）：
 *                    规模锚 24/135 → 25/143，kSpans 表尾追加以保持既有下标锚
 *      2026-10-19  rev3  **全量覆盖**：13 头 25 枚举 → 全部公共头 104 枚举 616 项。
 *                    ① 逐值断言改为由 EnumRegistry.h 展开（数据与消费方分离）；
 *                    ② 新增每枚举的**穷尽 switch**（编译期完备性闸，-Wswitch +
 *                       -Werror ⇒ 追加枚举项即构建失败）；
 *                    ③ 锚表由 25 行扩到 95 行，既有 25 个枚举**下标不变**、
 *                       新枚举表尾追加；
 *                    ④ 新增形状判据（稠密 / 位标志）与首值 0 判据。
 *============================================================================*/
// 全部公共头（由 scripts 维护，见 tests/Contract/EnumRegistry.h 的说明）：
// 本 TU 包含**每一个**公共头——枚举断言的完整性由"头 vs 登记表"比对保证，
// 而比对的前提是本 TU 看得见全部头。
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Host.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Prep.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IK/PostXf.h"
#include "XN/IK/Singular.h"
#include "XN/IO/Archive.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"
#include "XN/IO/XNFormat.h"
#include "XN/Machine/Machine.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Corner.h"
#include "XN/Motion/Entry.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Smooth.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Batch.h"
#include "XN/Plan/Probe.h"
#include "XN/Plan/Schedule.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/Macro.h"
#include "XN/Post/Modal.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Remove.h"
#include "XN/Sim/Report.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Contour.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/HSM.h"
#include "XN/Strategy/MultiAxis.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Pocket.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Spiral.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Swarf.h"
#include "XN/Strategy/Trochoid.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"
#include "Contract/EnumRegistry.h"
#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 枚举项 → 整数值断言（枚举即 ABI）。
#define XN_CHECK_ENUM_VALUE(enumerator, expectedValue) \
    XN_CHECK_EQ(static_cast<long long>(enumerator), static_cast<long long>(expectedValue))

/// 枚举存储宽度断言（枚举 ABI 的另一半：宽度随实现而变，须显式钉住）。
#define XN_CHECK_ENUM_WIDTH(enumType) XN_CHECK_EQ(sizeof(enumType), sizeof(int))

/// 登记表的一行：枚举项名 + 冻结值。
struct EnumEntry
{
    const char* name;
    long long   value;
};

/// 值清单 → 数组元素。
#define XN_ENTRY_ITEM(name, value) { #name, static_cast<long long>(value) },

/// 值清单 → switch 的 case（**不写 default**：见文件头"编译期完备性闸"）。
#define XN_CASE_ITEM(name, value) case name: return static_cast<long long>(value);

/// 值清单 → 逐值断言。
#define XN_ASSERT_ITEM(name, value) XN_CHECK_ENUM_VALUE(name, value);

/// 每个枚举两件产物：
///   ① `kEntries_<后缀>`：值表数组（供锚表与形状判据使用）；
///   ② `Ordinal_<后缀>`：**穷尽 switch**，其 case 覆盖该枚举的全部枚举项。
///      它的**唯一职责是编译期完备性闸**：头里追加一个枚举项 ⇒ `-Wswitch` 点名
///      报错 ⇒ `-Werror` ⇒ 构建失败。它**不参与运行期断言**：case 的返回值与
///      清单同源，拿它断言等于拿清单自己对照自己（无判别力）；运行期的值保护
///      由 `XN_CHECK_ENUM_VALUE` 承担（那一侧是**头里的真值**）。
///      ⇒ 标 `[[maybe_unused]]`：它的价值在编译期，不在运行期。
#define XN_ENUM_ARTIFACTS(suffix, type, list)                                          \
    const EnumEntry kEntries_##suffix[] = { list(XN_ENTRY_ITEM) };                     \
    constexpr long long kCount_##suffix =                                              \
        static_cast<long long>(sizeof(kEntries_##suffix) / sizeof(kEntries_##suffix[0])); \
    [[maybe_unused]] long long Ordinal_##suffix(type v)                                \
    {                                                                                  \
        switch (v) {                                                                   \
            list(XN_CASE_ITEM)                                                         \
        }                                                                              \
        return -1;                                                                     \
    }                                                                                  \
    /** 该枚举是否"稠密"（取值恰为 0..n-1）。*/                                      \
    [[maybe_unused]] bool Dense_##suffix()                                             \
    {                                                                                  \
        for (long long i = 0; i < kCount_##suffix; ++i) {                              \
            if (kEntries_##suffix[i].value != i)                                      \
                return false;                                                          \
        }                                                                              \
        return true;                                                                   \
    }                                                                                  \
    /** 该枚举是否"纯位标志"（除 0 外全为 2 的幂）。*/                                \
    [[maybe_unused]] bool Flags_##suffix()                                             \
    {                                                                                  \
        for (long long i = 0; i < kCount_##suffix; ++i) {                              \
            const long long v = kEntries_##suffix[i].value;                            \
            if (v == 0)                                                                \
                continue;                                                              \
            if ((v & (v - 1)) != 0)                                                    \
                return false;                                                          \
        }                                                                              \
        return true;                                                                   \
    }

XN_ENUM_REGISTRY(XN_ENUM_ARTIFACTS)

/// 值清单 → 宽度断言 + 逐值断言（域分组 → 契约用例的展开入口）。
#define XN_ASSERT_ENUM(suffix, type, list)      \
    XN_CHECK_ENUM_WIDTH(type);                  \
    list(XN_ASSERT_ITEM)

/// 值清单 → 形状判据（**稠密**（取值恰为 0..n-1）**或纯位标志**（除 0 外全为
/// 2 的幂）二者之一）。
/// @note 它钉的是**枚举的形状**而不只是某一个值：失败分类枚举一旦出现空洞，
///       就有 `switch` 会静默漏处理；能力位枚举一旦混入非 2 的幂，按位与的
///       组合语义就废了。⇒ 抄错一个值也会被它当场抓住。
#define XN_CHECK_ENUM_SHAPE(suffix, type, list)      \
    XN_CHECK_EQ(kEntries_##suffix[0].value, 0);      \
    XN_CHECK_TRUE(Dense_##suffix() || Flags_##suffix());

/// 字符串相等（锚表的**下标锚**要按名字比对，不能只比数值）。
bool StrEq(const char* a, const char* b)
{
    while (*a != '\0' && *a == *b) {
        ++a;
        ++b;
    }
    return *a == *b;
}

/// **规模锚（手写，刻意不自动推导）**：新增一个枚举类型时必须**显式**更新这两个
/// 数——这正是 20 篇 §3 冻结纪律第 6 条"契约断言同步"的落点：把"多了一个枚举"
/// 变成一次必做的、能在代码评审里被看见的动作。
/// 口径：枚举个数 = 公共头中 `typedef enum` 的**类型**数；
///       枚举项数 = 这些类型的**枚举项**总数（位标志型的每一位各计 1）。
constexpr long long kExpectedEnumCount       = 105;
constexpr long long kExpectedEnumValueCount  = 631;

} // namespace

// ── Core（Status.h / Diag.h / Host.h / Store.h）─────────────────────────────
XN_TEST(Enums, Core)
{
    /* 层级说明：Core 域含 `XnSeverity`（四级严重级）、`XnDiagLevel`（五级诊断，
     * ASSERT 4 是"引擎缺陷"级）、`XnPrepFault` / `XnStratFault`（段失败的结构化
     * 分类；**前缀规则**：段失败枚举一律 `XN_<SEG>FAULT_*`，与错误码宏
     * `XN_<SEG>_*` 分离——否则编译器在枚举体内展开宏即语法错误）、
     * `XnHostLogLevel`（宿主日志级）、`XnStoreClass`（实体仓库的分类）。 */
    XN_ENUMS_CORE(XN_ASSERT_ENUM)
}

// ── Math（Pos.h）───────────────────────────────────────────────────────────
XN_TEST(Enums, Math)
{
    /* `XnUnit`：单位枚举。内部统一 mm / mm/min / rpm，其余仅用于边界换算 */
    XN_ENUMS_MATH(XN_ASSERT_ENUM)
}

// ── Tool（Tool.h）──────────────────────────────────────────────────────────
XN_TEST(Enums, Tool)
{
    /* `XnToolGeom`：六值刀刃剖面（决定包络计算方式，故不可合并）；
     * `XnToolKind`：九值用途分类（决定默认工艺与安全校验规则）。 */
    XN_ENUMS_TOOL(XN_ASSERT_ENUM)
}

// ── Machine（Machine.h）─────────────────────────────────────────────────────
XN_TEST(Enums, Machine)
{
    /* `XnJointType`：三值关节类型（线性/旋转/摆动）；
     * `XnKinType`：七值运动学构型（16 篇 §4 机床构型矩阵为 7 构型）。 */
    XN_ENUMS_MACHINE(XN_ASSERT_ENUM)
}

// ── Motion（Toolpath.h / Corner.h / Entry.h / Link.h / Smooth.h）──────────
XN_TEST(Enums, Motion)
{
    /* 运动合成域：IR 指令集（`XnMoveKind` 十值 / `ARC` 起为圆弧族）、
     * 圆弧平面与转向、半径补偿、转速模式、跳转类型（`SUB_BEGIN/END` 须配对，
     * G8 必检项 5），以及圆角/切入/跳转/光顺四组策略枚举与各自的失败分类。 */
    XN_ENUMS_MOTION(XN_ASSERT_ENUM)
}

// ── Setup（Setup.h / StockQuery.h）+ GeomPrep（GeomSet.h / Prep.h / Stock.h）──
XN_TEST(Enums, Setup)
{
    /* **本用例并入两个域**（用例名受 TestMain 声明清单约束，见文件头）：
     *   ① Setup（L5 工艺建模）：`XnStockType`（五类毛坯，NONE=4 是"无毛坯"
     *      而非缺省）、`XnStockSource`（残料来源三态：预测/仿真权威/实测）、
     *      `XnMachinedState`（面已加工态）、`XnSkipReason`（**工序跳过原因七值**：
     *      NONE=0 / DISABLED / CONDITION / NO_STOCK / NO_TOOL / CONSTRAINT /
     *      UNRESOLVED —— 2026-10-20 由 L11 `Plan/Workflow.h` **迁至 L5
     *      `Setup/Setup.h`**，理由是 `skipReason` 字段落在 L5 的 `XnOperation`
     *      上而 L5 不得依赖 L11，枚举必须与字段同层可及；既有三项 0/1/2 逐值
     *      不变，只追加 4 项）；
     *   ② GeomPrep（L4 几何准备）：`XnFaceGroup`（面分组）、`XnUnreachKind`
     *      （不可达类型）、`XnPrepStage`（准备阶段）、`XnClampMode`（装夹方式）。 */
    XN_ENUMS_SETUP(XN_ASSERT_ENUM)
}

// ── Strategy（Strategy.h 及 12 个策略族头）+ Plan（Batch/Probe/Template/Workflow）──
XN_TEST(Enums, Strategy)
{
    /* **本用例并入两个域**（同上）：Strategy（L6 刀路策略：策略族、参数类型、
     * 侧铣/流线/等高/摆线/区域清除/平行/多轴/清根/摆线铣削等各族的参数枚举）
     * 与 Plan（L11 工艺规划：批次参数角色、限值类型、模板覆盖/条件/序列化/
     * 差异、**工作流约束**）。
     * @note `XnSkipReason`（工序跳过原因）**不在本域**：它已于 2026-10-20 由
     *       L11 `Plan/Workflow.h` 迁至 L5 `Setup/Setup.h`（枚举须与
     *       `XnOperation.skipReason` 字段同层可及），故归属改判到 Setup 域。 */
    XN_ENUMS_STRATEGY(XN_ASSERT_ENUM)
}

// ── IK（IK.h / Singular.h）────────────────────────────────────────────────
XN_TEST(Enums, Ik)
{
    /* `XnIkStatus`：求解结果分类。AXIS_LOCKED 是"可解但退化"，**不是失败**；
     * `XnIkSolveMode`：多解选择策略（后两个为 [EVOLVING]）；
     * `XnSingularCause`：奇异成因分类。 */
    XN_ENUMS_IK(XN_ASSERT_ENUM)
}

// ── Sim（Sim.h / Clash.h / Remove.h / Report.h / Time.h）───────────────────
XN_TEST(Enums, Sim)
{
    /* 仿真域：检测对象（刃口/刀柄/主轴头是三件不同的事）、命中部位、失败分类、
     * 碰撞处置与跳过原因、碰撞段范围、移除精度、问题种类与度量、时间段分类。 */
    XN_ENUMS_SIM(XN_ASSERT_ENUM)
}

// ── Post（Post.h / Dialect.h / Macro.h / Modal.h / NcWriter.h）+ IO（XNFormat.h）──
XN_TEST(Enums, Post)
{
    /* **本用例并入两个域**（同上）：Post（L10 后处理：方言、失败分类、宏事件、
     * 方言能力位/字、用户宏能力位、模态全量位与原因、NC 块标志/检查级别与
     * 检查码/操作种类/差异种类）与 IO（L12 数据交换：容器故障分类与标量线型）。 */
    XN_ENUMS_POST(XN_ASSERT_ENUM)
}

// ── 完备性锚：每组枚举的项数与末值 ─────────────────────────────────────────
// 追加枚举项时**必须**同步扩展本用例（20 篇 §3 冻结纪律第 6 条"契约断言同步"）。
// 本用例钉住的是"已声明的规模"；"是否多出了未声明的枚举项"由每个枚举的**穷尽
// switch** 在编译期机械判定（`-Wswitch` + `-Werror`），
// "是否多出了未声明的**枚举类型**"由 `tests/Contract/scan_enums.py` 机械判定。
XN_TEST(Enums, Completeness)
{
    struct EnumSpan
    {
        const char* name;     ///< 枚举名（与总登记同序 ⇒ **下标锚**）
        const char* lastName; ///< 末值锚的枚举项名（人读面：一眼看出末值是谁）
        long long   last;     ///< 末值锚（新增枚举项 ⇒ 必须同步）
        long long   count;    ///< 已断言项数（含 0 值）
    };
    /// 枚举的项数与末值。**只允许表尾追加**（20 篇 §3 冻结纪律"只追加不修改"的
    /// 同款纪律）：已有的下标锚 `kSpans[0..24]` 依赖元素位置，插在中间会静默改掉
    /// 锚指向的枚举——那正是本用例要防的那类静默失真。
    const EnumSpan kSpans[] = {
            {"XnSeverity", "XN_SEV_FATAL", 3, 4},
    {"XnDiagLevel", "XN_DIAG_ASSERT", 4, 5},
    {"XnUnit", "XN_UNIT_SEC", 6, 7},
    {"XnToolGeom", "XN_GEOM_TORUS", 5, 6},
    {"XnToolKind", "XN_TOOL_FORM", 8, 9},
    {"XnJointType", "XN_JOINT_MILLAR", 2, 3},
    {"XnKinType", "XN_KIN_MILLTURN", 6, 7},
    {"XnMoveKind", "XN_MOVE_ARC_MORPH", 9, 10},
    {"XnArcPlane", "XN_ARC_YZ", 3, 4},
    {"XnArcSense", "XN_ARC_CW", 1, 2},
    {"XnCompMode", "XN_COMP_RIGHT", 2, 3},
    {"XnSpeedMode", "XN_SPEED_SURFACE", 1, 2},
    {"XnLinkKind", "XN_LINK_STATION", 5, 6},
    {"XnStockType", "XN_STOCK_NONE", 4, 5},
    {"XnStratFamily", "XN_FAM_SW", 7, 8},
    {"XnParamType", "XN_PARAM_GEOMREF", 5, 6},
    {"XnIkStatus", "XN_IK_SWAPPED", 4, 5},
    {"XnIkSolveMode", "XN_IK_FIXED_AXIS", 3, 4},
    {"XnSimTarget", "XN_SIM_HOLDER", 3, 4},
    {"XnSimHitKind", "XN_HIT_SPINDLE_HEAD", 3, 4},
    {"XnSimFault", "XN_SIM_OTHER", 4, 5},
    {"XnDialect", "XN_DIALECT_CUSTOM", 7, 8},
    {"XnPostFault", "XN_POST_OTHER", 6, 7},
    {"XnPostEvent", "XN_EV_STATION", 12, 13},
    {"XnPrepFault", "XN_PREPFAULT_NONFINITE", 8, 9},
    {"XnHostLogLevel", "XN_HOST_LOG_ERROR", 3, 4},
    {"XnStoreClass", "XN_STORE_OPERATION", 8, 9},
    {"XnStratFault", "XN_STRATFAULT_OTHER", 8, 9},
    {"XnCornerFault", "XN_CORNER_FAULT_BUDGET", 5, 6},
    {"XnCornerMode", "XN_CORNER_CUT", 2, 3},
    {"XnEntryFault", "XN_ENTRY_FAULT_BUDGET", 6, 7},
    {"XnEntryKind", "XN_ENTRY_ARC", 4, 5},
    {"XnLinkFault", "XN_LINK_FAULT_BUDGET", 4, 5},
    {"XnSmoothFault", "XN_SMOOTH_FAULT_BUDGET", 4, 5},
    {"XnSmoothScope", "XN_SMOOTH_SCOPE_ALL", 3, 4},
    {"XnClampMode", "XN_CLAMP_NONE", 4, 5},
    {"XnFaceGroup", "XN_FACEGRP_MACH", 4, 5},
    {"XnMachinedState", "XN_MACHINED_NA", 2, 3},
    {"XnPrepStage", "XN_PREP_STAGE_ASSEMBLE", 7, 8},
    {"XnStockSource", "XN_STOCKSRC_MEASURED", 3, 4},
    {"XnUnreachKind", "XN_UNREACH_THINWALL", 6, 7},
    {"XnCondDim", "XN_COND_STOCKDIM", 4, 5},
    {"XnCondOp", "XN_CONDOP_LE", 3, 4},
    {"XnContourComp", "XN_CONTOUR_COMP_CTRL_RIGHT", 3, 4},
    {"XnContourCorner", "XN_CONTOUR_CORNER_RESIDUAL", 3, 4},
    {"XnContourSide", "XN_CONTOUR_SIDE_OUT", 2, 3},
    {"XnContourTarget", "XN_CONTOUR_TARGET_AUTO", 3, 4},
    {"XnDiffKind", "XN_DIFF_CHANGED", 3, 4},
    {"XnFlowlineCurv", "XN_FLOWLINE_CURV_FIXED", 2, 3},
    {"XnFlowlineDir", "XN_FLOWLINE_DIR_MIXED", 3, 4},
    {"XnFlowlineSpacing", "XN_FLOWLINE_SPACING_REAL", 2, 3},
    {"XnLimitKind", "XN_LIMIT_AP", 4, 5},
    {"XnMultiAxisProbe", "XN_MULTIAXIS_PROBE_SAMPLE", 3, 4},
    {"XnMultiAxisStrategy", "XN_MULTIAXIS_STRATEGY_BLEND", 6, 7},
    {"XnOverrideKind", "XN_OVR_COND", 3, 4},
    {"XnParallelDir", "XN_PARALLEL_DIR_CONVENTIONAL", 3, 4},
    {"XnParallelFace", "XN_PARALLEL_FACE_WALL", 3, 4},
    {"XnParamRole", "XN_PROLE_TOOLGEOM", 7, 8},
    {"XnParamSource", "XN_PSRC_VARIABLE", 4, 5},
    {"XnPlanFault", "XN_PLANFAULT_OTHER", 11, 12},
    {"XnPocketBase", "XN_POCKET_BASE_STOCK", 3, 4},
    {"XnPocketFill", "XN_POCKET_FILL_DESPILL", 6, 7},
    {"XnProbeKind", "XN_PROBE_TOOL", 3, 4},
    {"XnRestStockTrust", "XN_REST_TRUST_PREDICTED", 2, 3},
    {"XnRestUnreach", "XN_REST_UNREACH_FAIL", 2, 3},
    {"XnSerializeMode", "XN_SERMODE_RESOLVED", 1, 2},
    {"XnSkipReason", "XN_SKIP_UNRESOLVED", 6, 7},
    {"XnSpiralCenter", "XN_SPIRAL_CENTER_BBOX", 3, 4},
    {"XnSpiralEntry", "XN_SPIRAL_ENTRY_PLUNGE", 3, 4},
    {"XnSpiralTurn", "XN_SPIRAL_TURN_CW", 2, 3},
    {"XnSwarfMode", "XN_SWARF_MODE_AXIS", 2, 3},
    {"XnSwarfSweep", "XN_SWARF_SWEEP_ISO", 3, 4},
    {"XnWfConstraint", "XN_WFC_STOCKALLOW", 4, 5},
    {"XnWfSeverity", "XN_WFSEV_ERROR", 2, 3},
    {"XnZLevelFill", "XN_ZLEVEL_FILL_PARALLEL", 3, 4},
    {"XnZLevelLink", "XN_ZLEVEL_LINK_PLUNGE", 3, 4},
    {"XnZLevelRef", "XN_ZLEVEL_REF_STOCK", 3, 4},
    {"XnSingularCause", "XN_SING_REDUNDANT", 4, 5},
    {"XnRemovePrecision", "XN_REMOVE_HYBRID", 3, 4},
    {"XnSimClashSegScope", "XN_CLASHSEG_ALL", 1, 2},
    {"XnSimClashSkip", "XN_CLASHSKIP_OTHER", 7, 8},
    {"XnSimDisposition", "XN_DISP_ACCIDENT", 2, 3},
    {"XnSimIssueKind", "XN_ISSUE_OTHER", 8, 9},
    {"XnSimMeasure", "XN_MEASURE_VOLUME", 4, 5},
    {"XnSimTimeSeg", "XN_TIMESEG_SETTLE", 6, 7},
    {"XnArchiveClass", "XN_ARCHCLS_STOCK", 7, 8},
    {"XnArchiveOp", "XN_ARCHOP_REMOVE", 3, 4},
    {"XnArchiveRecord", "XN_ARCHREC_MARK", 3, 4},
    {"XnClField", "XN_CLFIELD_C", 19, 20},
    {"XnClForm", "XN_CL_FORM_BINARY", 2, 3},
    {"XnDialectCap", "XN_DIALECT_CAP_WCS_SELECT", 262144, 20},
    {"XnDialectWord", "XN_DIALECT_WORD_PROG", 18, 19},
    {"XnFormatScalar", "XN_FMT_F64", 6, 7},
    {"XnIoFault", "XN_IOFAULT_OTHER", 10, 11},
    {"XnMacroCap", "XN_MACRO_CAP_REFLECT", 64, 8},
    {"XnModalFull", "XN_MODAL_FULL_CYCLE_POST", 1024, 12},
    {"XnModalReason", "XN_MODAL_REASON_DISABLED", 9, 10},
    {"XnNcBlockFlag", "XN_NC_BLOCK_STATION", 512, 11},
    {"XnNcCheckCode", "XN_NC_CHECK_CODE_BAD_PROGRAM_NO", 15, 16},
    {"XnNcCheckLevel", "XN_NC_CHECK_SEMANTIC", 3, 4},
    {"XnNcDiffKind", "XN_NC_DIFF_STRUCTURE", 6, 7},
    {"XnNcOpKind", "XN_NC_OP_PROG_END", 8, 9},
    {"XnProjectClass", "XN_PROJ_CLASS_TOOLPATH", 7, 8},
    {"XnProjectParamType", "XN_PROJPARAM_GEOMREF", 6, 7},
    {"XnPostWcsVerdict", "XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL", 5, 6},
    };

    /// 总登记的运行期视图（由同一份值清单展开，故与 kSpans 是**两份独立转写**：
    /// 值清单给全量项，锚表给项数与末值——任一侧被单独改动都会在此对不上）。
    struct EnumRow
    {
        const char* name;
        const char* lastName;
        long long   last;
        long long   count;
    };
#define XN_ROW_ITEM(suffix, type, list)                       \
    {                                                          \
        #type, kEntries_##suffix[kCount_##suffix - 1].name,   \
        kEntries_##suffix[kCount_##suffix - 1].value,         \
        kCount_##suffix                                        \
    },
    const EnumRow kRows[] = {
        XN_ENUM_REGISTRY(XN_ROW_ITEM)
    };
#undef XN_ROW_ITEM

    const long long nSpans = static_cast<long long>(sizeof(kSpans) / sizeof(kSpans[0]));
    const long long nRows  = static_cast<long long>(sizeof(kRows) / sizeof(kRows[0]));
    XN_CHECK_EQ(nRows, nSpans);

    /* 规模总数锚：全部公共头的枚举个数与枚举项个数。**新增枚举必须同时更新
     * 这两个数**（显式动作）——它把"头里多了一个枚举类型"这件事变成一次
     * 必做的登记动作。注：新增**枚举项**（已有枚举加一项）由该枚举的穷尽
     * switch 在**编译期**挡住，不需要动这两个数。 */
    XN_CHECK_EQ(nSpans, kExpectedEnumCount);
    XN_CHECK_EQ(nRows, kExpectedEnumCount);

    long long total = 0;
    for (long long i = 0; i < nSpans; ++i) {
        /* 下标锚：锚表的第 i 行必须仍是总登记的第 i 个枚举（按名字比）。
         * 名字错位 = 锚被静默改指向 = 本机制要防的那类失真。 */
        XN_CHECK_TRUE(StrEq(kSpans[i].name, kRows[i].name));
        XN_CHECK_TRUE(StrEq(kSpans[i].lastName, kRows[i].lastName));
        XN_CHECK_EQ(kSpans[i].count, kRows[i].count);
        XN_CHECK_EQ(kSpans[i].last, kRows[i].last);
        total += kSpans[i].count;
    }
    /* 枚举项总数锚（口径：全部公共头枚举的枚举项个数，含位标志型的每一个位）。 */
    XN_CHECK_EQ(total, kExpectedEnumValueCount);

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
    XN_CHECK_EQ(static_cast<long long>(XN_LINK_STATION), kSpans[12].last);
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
    XN_CHECK_EQ(static_cast<long long>(XN_EV_STATION), kSpans[23].last);
    XN_CHECK_EQ(static_cast<long long>(XN_PREPFAULT_NONFINITE), kSpans[24].last);

    /* 形状判据：稠密 or 纯位标志（并入本用例——本组不拥有用例声明清单，
     * 不能新增用例名；见文件头"用例名的约束"）。 */
    XN_ENUM_REGISTRY(XN_CHECK_ENUM_SHAPE)
}
