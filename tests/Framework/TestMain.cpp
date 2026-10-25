/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestMain.cpp
 *  模块:   tests / Framework（自研测试运行器） / runner 入口
 *  职责:   程序入口 + 用例声明清单（与注册表交叉校验的清单侧）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **单一 main**：多个 `.cpp` 各带 `main` 会在链接期撞符号，故用例经
 *      `XN_TEST` 静态自注册，入口只负责启动 Runner。
 *
 *      **本文件同时是"用例声明清单"**——它把骨架期真实存在的用例逐条列出，
 *      Runner 启动时与注册表双向核对。清单的第二个用途是可读性：它是测试覆盖
 *      现状的一份**可被人核对**的账（14 篇 §4 要求统计口径可核对），而不是
 *      只能靠 `--list` 反查运行产物。
 *
 *      **清单不是重复**：`XN_TEST` 宏给出"注册"，本清单给出"声明"，两者交叉
 *      校验；删任一侧都会在启动期硬失败。这堵的是母版 XK 记录的"漏登记即
 *      永不编译 ⇒ 用例静默消失且测试仍全绿"（XK `CMakeLists.txt` 原话）。
 *
 *      **清单按测试金字塔分层列出**（16 篇 §1）：L3 契约层只依赖冻结头的编译期
 *      常量；L2 单元层对**已落地的实现**做真实行为断言。
 *      L0 fuzz / L1 不变式 / L4 集成 / L5 验收尚未登记——**不预登记空套件**，
 *      预登记会让清单看起来比实际覆盖更完整。
 *
 *      **清单规模锚**：33 条用例 / 2 个套件名（L3 用 suite=功能域，L2 用 suite=Unit，
 *      故契约层各域不另起 suite 名——否则 `suites` 口径会随文件拆分而漂移，
 *      失去跨版本可比性，14 篇 §4 明确要求口径稳定可核对）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Runner.h
 *  导出:   main
 *  不变量: 本清单与 `XN_TEST` 注册表双向完全一致（Runner 启动期校验，不一致即红）
 *  线程:   单线程（单元层；并发用例自带同步，另行登记）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  W33 测试组：登记 L5 工艺建模的 6 条运行期用例
 *                    （TestProcess.cpp：策略引用链路 / 工艺树往返 / 失败契约 /
 *                    残料模型 / 毛坯自洽 / 跳过原因落库）
 *      2026-10-20  rev2  W27 测试组：移除两个已过期的实现占位用例
 *                    （Unit.CoreStatusPending / Unit.MathPending），改写为
 *                    真实行为断言并迁出本清单（TestCore.cpp / TestMath.cpp）。
 *      2026-10-13  rev1  初版（骨架期：登记 L3 契约 29 条 + L2 骨架占位 4 条，共 33 条）
 *============================================================================*/
#include "Framework/Runner.h"

int main(int argc, char** argv)
{
    /* ── 用例声明清单 ───────────────────────────────────────────────────────
     * 新增用例时**必须**在此加一行，否则 Runner 启动期报 "缺声明" 并判红。
     * 顺序按 16 篇 §1 五层测试金字塔列出；L0/L1/L4/L5 待实现后追加。
     */
    static const xntest::DeclaredCase kDeclared[] = {
        /* ── L3 契约层（tests/Contract/）——只依赖冻结头的编译期常量，骨架期即可全绿 */
        /* Enums：13 头 25 枚举 135 项逐值断言 */
        {"Enums", "Core"},
        {"Enums", "Math"},
        {"Enums", "Tool"},
        {"Enums", "Machine"},
        {"Enums", "Motion"},
        {"Enums", "Setup"},
        {"Enums", "Strategy"},
        {"Enums", "Ik"},
        {"Enums", "Sim"},
        {"Enums", "Post"},
        {"Enums", "Completeness"},
        /* Layout：14 个结构体的 sizeof/offsetof 快照 + 跨 ABI 不变量 */
        {"Layout", "AbiPortable"},
        {"Layout", "Core"},
        {"Layout", "Math"},
        {"Layout", "Move"},
        {"Layout", "Setup"},
        {"Layout", "Strategy"},
        {"Layout", "Ik"},
        {"Layout", "Sim"},
        {"Layout", "Post"},
        /* Macros：状态码位域 + 编号自洽 + 句柄 64 位往返 */
        {"Macros", "StatusBits"},
        {"Macros", "StatusNumbering"},
        {"Macros", "HandleFields"},
        {"Macros", "HandleRoundTrip"},
        {"Macros", "HandleSlotWidth"},
        {"Macros", "Constants"},
        /* SegMap：错误码段号 ≡ 00 篇 §3 层序 */
        {"SegMap", "LayerSegments"},
        {"SegMap", "LayerNames"},
        {"SegMap", "CodeOwnership"},
        /* ── L2 单元层（tests/Unit/）——对**已落地实现**的真实行为断言 ────────── */
        /* 框架自检：Runner/REQUIRE/中止链路（与实现无关） */
        {"Unit", "FrameworkSelfCheck"},
        {"Unit", "RequireAbortPath"},
        /* L0 状态码：文本化 / 严重级 / 段归属（tests/Unit/TestCore.cpp） */
        {"Unit", "CoreStatusText"},
        {"Unit", "CoreStatusSeverity"},
        {"Unit", "CoreStatusLayer"},
        /* L1 数学：与解析解对照（tests/Unit/TestMath.cpp） */
        {"Unit", "MathAxisNormalize"},
        {"Unit", "MathUnitConvert"},
        {"Unit", "MathStepAdaptive"},
        {"Unit", "MathStepChordHeight"},
        {"Unit", "MathSpeedResolve"},
        {"Unit", "MathAxisTransport"},
        {"Unit", "MathAxisSlerp"},
        /* L6 策略注册表与统一入口（tests/Unit/TestStrategy.cpp） */
        {"Unit", "StrategyRegistryAllFamilies"},
        {"Unit", "StrategyDuplicateRegister"},
        {"Unit", "StrategyRunLayoutGuard"},
        /* L2 刀具 + L3 机床实体（tests/Unit/TestEntities.cpp） */
        {"Unit", "ToolGeometrySelfConsistency"},
        {"Unit", "ToolEntityRoundTrip"},
        {"Unit", "MachineChainConsistency"},
        {"Unit", "MachineWcsNormalize"},
        {"Unit", "MachineCheckJoint"},
        /* L8 运动学：FK/IK 往返（tests/Unit/TestIk.cpp） */
        {"Unit", "IkThreeAxisAnalytic"},
        {"Unit", "IkFkIkRoundTrip"},
        {"Unit", "IkFailureContract"},
        /* L8 运动学：批量 IK 的栈安全 / 逐位一致 / 统计自洽（W41，tests/Unit/TestIk.cpp） */
        {"Unit", "IkBatchPathLongToolpathStackSafety"},
        {"Unit", "IkBatchPathBadPointContract"},
        /* L8 运动学：0.3.0 A18 —— 锁死判据的致命计数口径 ＋ 求解次序重排
         * （tests/Unit/TestIk.cpp；W239）：致命计数剔除「结构性 no-op 轴」／
         * 锁死状态如实上报（`status` ＋ `lockedMask` 双钉）／真实入口 `MIN_TURN` */
        {"Unit", "IkAxisLockFatalCountConvention"},
        {"Unit", "IkLockedMaskHonestReport"},
        {"Unit", "IkPathRealEntryMinTurn"},
        /* L11 工艺模板：继承链与 D-43 累积区间约束（tests/Unit/TestTemplate.cpp） */
        {"Unit", "TemplateConstraintSemantics"},
        /* L4 几何准备：诚实桩降级 / 纯值判据 / 失败契约（tests/Unit/TestGeomPrep.cpp） */
        {"Unit", "GeomPrepStockValidate"},
        {"Unit", "GeomPrepHonestStub"},
        {"Unit", "GeomPrepFailureContract"},
        {"Unit", "GeomPrepDefaults"},
        {"Unit", "GeomOpsCriteriaSelfIntersect"},
        {"Unit", "GeomOpsCriteriaRingDepth"},
        {"Unit", "GeomOpsCriteriaSweepCapsule"},
        {"Unit", "GeomOpsCriteriaOnTolerance"},
        /* L9 仿真碰撞面：公共入口的**后端注入契约** / 覆盖位语义 /
           漏检边界 / 命中集合审计（tests/Unit/sim/TestSimFacade.cpp） */
        {"Unit", "SimClashNoBackendHonestStub"},
        {"Unit", "SimClashCoverageSemantics"},
        {"Unit", "SimClashHolderNonCutBoundary"},
        {"Unit", "SimClashHitSetAudit"},
        {"Unit", "SimClashBackendFailureContract"},
        {"Unit", "SimFacadeCheckClashHonestStub"},
        /* L9 门面级碰撞接线 `XnSim_RunClash`（Q-04b）——tests/Unit/sim/TestSimClashFacade.cpp */
        {"Unit", "SimClashFacadeDiscriminating"},
        {"Unit", "SimClashFacadeSkippedAccounting"},
        {"Unit", "SimClashFacadeHonestStubNoBackend"},
        {"Unit", "SimClashFacadeFailureZeroWrite"},
        {"Unit", "SimClashFacadeCoverageDisclosure"},
        {"Unit", "SimClashFacadeNoDrift"},
        /* 0.7.0 方案 D2：夹具三态（在场 / 未请求 / 被请求但无实体）——
           tests/Unit/sim/TestSimClashFacade.cpp */
        {"Unit", "SimClashFacadeFixtureSource"},
        {"Unit", "SimClashFacadeFixtureInactive"},
        {"Unit", "SimClashFacadeFixtureNoEntity"},
        /* bench harness 常驻回归：`Note()` 的 UTF-8 尾字节吞修复
           （tests/Unit/bench/TestBenchHarness.cpp） */
        {"Unit", "BenchHarnessNoteAsciiTail"},
        {"Unit", "BenchHarnessNoteUtf8Boundary"},
        {"Unit", "BenchHarnessNoteEmpty"},
        {"Unit", "BenchHarnessNoteConcat"},
        /* L7 运动合成：IR 写入契约 / 统计口径 / 进退刀构造（tests/Unit/TestMotion.cpp） */
        {"Unit", "MotionIrKindInvariant"},
        {"Unit", "MotionIrStats"},
        {"Unit", "MotionEntryLeadLength"},
        {"Unit", "MotionEntryBuildDeterminism"},
        /* L10 后处理：模态判定 / 方言能力 / NC 产出判据（tests/Unit/TestPost.cpp） */
        {"Unit", "PostModalDecide"},
        {"Unit", "PostModalJoin"},
        {"Unit", "PostDialectCapability"},
        {"Unit", "PostNcOutput"},
        /* L12 数据交换：容器编解码 / 损坏分级 / 归档两段式（tests/Unit/TestIO.cpp） */
        {"Unit", "IoFormatContainer"},
        {"Unit", "IoFormatScalars"},
        {"Unit", "IoFormatFailurePaths"},
        {"Unit", "IoArchiveMarks"},
        /* L5 工艺建模：策略引用链路（D-49）/ 工艺树往返 / 失败契约 /
         * 残料模型运行期 / 毛坯自洽 / 跳过原因落库（tests/Unit/TestProcess.cpp） */
        {"Unit", "ProcessStrategyReference"},
        {"Unit", "ProcessTreeRoundTrip"},
        {"Unit", "ProcessFailureContract"},
        {"Unit", "ProcessStockModelRuntime"},
        {"Unit", "ProcessStockValidate"},
        {"Unit", "ProcessSkipReason"},
        /* L9 仿真：体素分辨率单位语义（µm）/ 自动派生逐位不变 / 失败契约
         * （tests/Unit/sim/TestSim.cpp；D-63 补落地 + D-91 判别性测试） */
        {"Unit", "SimVoxelUnitSemantics"},
        {"Unit", "SimVoxelAutoDerive"},
        {"Unit", "SimFailureContract"},
        /* L0 Core：分块输出槽数据通道（tests/Unit/TestCore.cpp；D-89 ① / D-99） */
        {"Unit", "CoreThreadSlotChannel"},
        /* L0 Core：诊断文本所有权（tests/Unit/TestCore.cpp；W164 / D-196 ④）
         * —— 独立成用例而非并入 CoreStatusLayer：那个用例讲的是**段号与层序**，
         *    与"诊断文本归属"毫无关系 ⇒ **用例名不副实比没有测试更危险**
         *    （本文件既有先例：CoreThreadSlotChannel 亦因此独立成用例）。 */
        {"Unit", "CoreDiagMsgOwnership"},
        /* L9 仿真：进给倍率的有限性契约（tests/Unit/sim/TestSimTime.cpp；
         * D-89 ③ 旧入口非有限 ⇒ NaN + 诊断，新入口 …Ex ⇒ XN_BAD_PARAM） */
        {"Unit", "SimTimeFeedOverride"},
        /* L4 几何准备：残料分层轮廓 + 角区提取（tests/Unit/geomprep/TestStockContour.cpp；
         * W-5 组员 A1）——两个入口在 W-5 前为诚实桩，落地后断言真实行为 */
        {"Unit", "StockContourLayerAndCorner"},
        /* L9 仿真：残料推进体素精度路径（tests/Unit/sim/TestRemoveVoxel.cpp；
         * W-5 组员 A2）——两个入口在 W-5 前为诚实桩，落地后断言真实行为 */
        {"Unit", "RemoveVoxelAdvance"},
    };

    return xntest::RunAll(kDeclared,
                          sizeof(kDeclared) / sizeof(kDeclared[0]), argc, argv);
}