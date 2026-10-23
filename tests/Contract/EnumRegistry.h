/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   EnumRegistry.h
 *  模块:   tests / Contract（L3 契约层） / enum（枚举值登记表）
 *  职责:   全部公共头枚举的**值清单**与**分组**——契约测试的唯一数据源
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是"手抄的冻结转写"，不是自动生成的**。它的每一行都是一次
 *      **显式的人工动作**：把某个枚举项的数值抄下来，等于宣告"这个值从此
 *      冻结"。改一个数字就是改一条已发布的契约，必须是一次能被代码评审看见
 *      的显式改动——这正是 20 篇 §3 冻结纪律第 6 条"契约断言同步"要的形式。
 *
 *      **为什么值清单与断言代码分处两个文件**：断言代码（TestEnums.cpp）需要
 *      同一份清单展开出三样东西——逐值断言、穷尽 switch、规模锚——若把清单
 *      内联在断言文件里，宏的自引用会让"清单本身"变成不可读的展开结果。
 *      拆成"数据 / 消费方"两半后：数据可被人逐行核对（这是契约的**人读面**），
 *      消费方只负责把它变成断言（这是契约的**机器面**）。
 *
 *      **三张清单的分工**：
 *        ① `XN_EV_<NAME>(X)` —— **值清单**（数据本体）：`X(枚举项名, 数值)`。
 *           数值一律写十进制**求值后的结果**（头里写 `1 << 3` 则此处写 8）：
 *           契约关心的是**值**，不是值的书写形式。
 *        ② `XN_ENUMS_<DOMAIN>(X)` —— **域分组**：把枚举分派到各契约用例
 *           （用例名受 TestMain 声明清单约束，故 GeomPrep/Plan/IO 三域并入
 *           既有用例，见 TestEnums.cpp 文件头的说明）。
 *        ③ `XN_ENUM_REGISTRY(X)` —— **总登记**：**锚表下标序**的全量清单。
 *           既有 25 个枚举保持原下标不动（老锚不许漂移），新枚举一律**表尾追加**
 *           （20 篇 §3 冻结纪律"只追加不修改"的同款纪律）。
 *
 *      **不变量**（由 TestEnums.cpp 的 Completeness 用例 + scan_enums.py 双向核对）：
 *        · ①②③ 三张清单的枚举集合**完全一致**（无遗漏、无多余、无重复）；
 *        · 每个枚举项的数值与头文件**逐项相等**；
 *        · ③ 的顺序是**冻结**的：插在中间会静默改掉锚表指向的枚举——那正是
 *          本机制要防的那类静默失真。
 *------------------------------------------------------------------------------
 *  依赖:   无（纯宏定义；由 TestEnums.cpp 消费）
 *  导出:   XN_EV_*（值清单）、XN_ENUMS_*（域分组）、XN_ENUM_REGISTRY（总登记）
 *  不变量: 见上；③ 只允许表尾追加
 *  线程:   单线程（编译期常量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev3  **W300 单①**：**追加** `XN_EV_POST_WCS_VERDICT` 族
 *                   （`XnPostWcsVerdict`，6 项，取值 0..5 稠密）⇒ **全量值清单
 *                   = 105 个枚举 / 631 项**（rev2 的 104/625 已被本条追加过时）。
 *                   **只追加**：既有族的值与顺序**一个未动** ⇒ 零布局变化。
 *                   域分组与总登记同步**表尾追加** `postWcsVerdict`
 *                   （POST 域；既有下标锚不漂移）。
 *      2026-10-21  rev2  **W113' / D-149**：两族各**追加一项**（既有项的值与顺序
 *                   一个未动 ⇒ 零布局变化）：`XN_EV_POST_EVENT` 族追加
 *                   `XN_EV_STATION = 12`；`XN_EV_NC_BLOCK_FLAG` 族追加
 *                   `XN_NC_BLOCK_STATION = 512`。**当前全量值清单 = 104 个枚举 /
 *                   625 项**（rev1 的"616 项"是当时的数，已被其后的波次追加过时；
 *                   本条订正为当前值）。**分族方式不变**（仍按既有的
 *                   `XN_EV_*` 值清单族，无新造分族）。
 *      2026-10-19  rev1  初版（契约冻结期：全部公共头 104 个枚举 / 616 项的全量值清单；
 *                   既有 25 个枚举保持原下标，新枚举表尾追加）
 *============================================================================*/
#ifndef XN_TESTS_CONTRACT_ENUMREGISTRY_H
#define XN_TESTS_CONTRACT_ENUMREGISTRY_H

/* ── ① 值清单（每枚举一条）───────────────────────────────────────────────── */
#define XN_EV_SEVERITY(X) \
    X(XN_SEV_NONE, 0) \
    X(XN_SEV_MILD, 1) \
    X(XN_SEV_SERIOUS, 2) \
    X(XN_SEV_FATAL, 3)
#define XN_EV_DIAG_LEVEL(X) \
    X(XN_DIAG_INFO, 0) \
    X(XN_DIAG_WARN, 1) \
    X(XN_DIAG_ERROR, 2) \
    X(XN_DIAG_FATAL, 3) \
    X(XN_DIAG_ASSERT, 4)
#define XN_EV_UNIT(X) \
    X(XN_UNIT_MM, 0) \
    X(XN_UNIT_INCH, 1) \
    X(XN_UNIT_M, 2) \
    X(XN_UNIT_MM_MIN, 3) \
    X(XN_UNIT_M_MIN, 4) \
    X(XN_UNIT_RPM, 5) \
    X(XN_UNIT_SEC, 6)
#define XN_EV_TOOL_GEOM(X) \
    X(XN_GEOM_FLAT, 0) \
    X(XN_GEOM_BALL, 1) \
    X(XN_GEOM_BULL, 2) \
    X(XN_GEOM_DISC, 3) \
    X(XN_GEOM_SPHERE, 4) \
    X(XN_GEOM_TORUS, 5)
#define XN_EV_TOOL_KIND(X) \
    X(XN_TOOL_MILL, 0) \
    X(XN_TOOL_DRILL, 1) \
    X(XN_TOOL_TAP, 2) \
    X(XN_TOOL_BORE, 3) \
    X(XN_TOOL_REAM, 4) \
    X(XN_TOOL_CENTER, 5) \
    X(XN_TOOL_THREAD, 6) \
    X(XN_TOOL_GROOVE, 7) \
    X(XN_TOOL_FORM, 8)
#define XN_EV_JOINT_TYPE(X) \
    X(XN_JOINT_LINEAR, 0) \
    X(XN_JOINT_ROTARY, 1) \
    X(XN_JOINT_MILLAR, 2)
#define XN_EV_KIN_TYPE(X) \
    X(XN_KIN_TABLE_TABLE, 0) \
    X(XN_KIN_TABLE_HEAD, 1) \
    X(XN_KIN_HEAD_TABLE, 2) \
    X(XN_KIN_HEAD_HEAD, 3) \
    X(XN_KIN_MIXED, 4) \
    X(XN_KIN_3AXIS, 5) \
    X(XN_KIN_MILLTURN, 6)
#define XN_EV_MOVE_KIND(X) \
    X(XN_MOVE_RAPID, 0) \
    X(XN_MOVE_FEED, 1) \
    X(XN_MOVE_ARC, 2) \
    X(XN_MOVE_HELIX, 3) \
    X(XN_MOVE_TROCHOID, 4) \
    X(XN_MOVE_LEAD_IN, 5) \
    X(XN_MOVE_LEAD_OUT, 6) \
    X(XN_MOVE_DRILL, 7) \
    X(XN_MOVE_DWELL, 8) \
    X(XN_MOVE_ARC_MORPH, 9)
#define XN_EV_ARC_PLANE(X) \
    X(XN_ARC_NONE, 0) \
    X(XN_ARC_XY, 1) \
    X(XN_ARC_XZ, 2) \
    X(XN_ARC_YZ, 3)
#define XN_EV_ARC_SENSE(X) \
    X(XN_ARC_CCW, 0) \
    X(XN_ARC_CW, 1)
#define XN_EV_COMP_MODE(X) \
    X(XN_COMP_OFF, 0) \
    X(XN_COMP_LEFT, 1) \
    X(XN_COMP_RIGHT, 2)
#define XN_EV_SPEED_MODE(X) \
    X(XN_SPEED_RPM, 0) \
    X(XN_SPEED_SURFACE, 1)
#define XN_EV_LINK_KIND(X) \
    X(XN_LINK_NONE, 0) \
    X(XN_LINK_CUT, 1) \
    X(XN_LINK_RETRACT, 2) \
    X(XN_LINK_SUB_BEGIN, 3) \
    X(XN_LINK_SUB_END, 4) \
    X(XN_LINK_STATION, 5)
#define XN_EV_STOCK_TYPE(X) \
    X(XN_STOCK_BLOCK, 0) \
    X(XN_STOCK_CYLINDER, 1) \
    X(XN_STOCK_MESH, 2) \
    X(XN_STOCK_SOLID, 3) \
    X(XN_STOCK_NONE, 4)
#define XN_EV_STRAT_FAMILY(X) \
    X(XN_FAM_ROUGH, 0) \
    X(XN_FAM_SEMI, 1) \
    X(XN_FAM_FINISH, 2) \
    X(XN_FAM_REST, 3) \
    X(XN_FAM_DRILL, 4) \
    X(XN_FAM_TURN, 5) \
    X(XN_FAM_CONTOUR, 6) \
    X(XN_FAM_SW, 7)
#define XN_EV_PARAM_TYPE(X) \
    X(XN_PARAM_DOUBLE, 0) \
    X(XN_PARAM_INT, 1) \
    X(XN_PARAM_BOOL, 2) \
    X(XN_PARAM_ENUM, 3) \
    X(XN_PARAM_VEC3, 4) \
    X(XN_PARAM_GEOMREF, 5)
#define XN_EV_IK_STATUS(X) \
    X(XN_IK_OK, 0) \
    X(XN_IK_AXIS_LOCKED, 1) \
    X(XN_IK_NO_SOLUTION, 2) \
    X(XN_IK_OUT_LIMIT, 3) \
    X(XN_IK_SWAPPED, 4)
#define XN_EV_IK_SOLVE_MODE(X) \
    X(XN_IK_NEAREST, 0) \
    X(XN_IK_FIXED, 1) \
    X(XN_IK_MIN_TURN, 2) \
    X(XN_IK_FIXED_AXIS, 3)
#define XN_EV_SIM_TARGET(X) \
    X(XN_SIM_WORKPIECE, 0) \
    X(XN_SIM_FIXTURE, 1) \
    X(XN_SIM_STOCK, 2) \
    X(XN_SIM_HOLDER, 3)
#define XN_EV_SIM_HIT_KIND(X) \
    X(XN_HIT_CUTTING_EDGE, 0) \
    X(XN_HIT_FLANK, 1) \
    X(XN_HIT_HOLDER, 2) \
    X(XN_HIT_SPINDLE_HEAD, 3)
#define XN_EV_SIM_FAULT(X) \
    X(XN_SIM_OK, 0) \
    X(XN_SIM_BVH_FAIL, 1) \
    X(XN_SIM_MEMORY, 2) \
    X(XN_SIM_INPUT, 3) \
    X(XN_SIM_OTHER, 4)
#define XN_EV_DIALECT(X) \
    X(XN_DIALECT_GENERIC, 0) \
    X(XN_DIALECT_FANUC, 1) \
    X(XN_DIALECT_HEIDENHAIN, 2) \
    X(XN_DIALECT_SINUMERIK, 3) \
    X(XN_DIALECT_MAZAK, 4) \
    X(XN_DIALECT_HAAS, 5) \
    X(XN_DIALECT_OKUMA, 6) \
    X(XN_DIALECT_CUSTOM, 7)
#define XN_EV_POST_FAULT(X) \
    X(XN_POST_OK, 0) \
    X(XN_POST_DIALECT, 1) \
    X(XN_POST_LIMIT, 2) \
    X(XN_POST_ARC, 3) \
    X(XN_POST_CYCLE, 4) \
    X(XN_POST_MACRO, 5) \
    X(XN_POST_OTHER, 6)
#define XN_EV_POST_EVENT(X) \
    X(XN_EV_PROGRAM_BEGIN, 0) \
    X(XN_EV_PROGRAM_END, 1) \
    X(XN_EV_TOOL_CHANGE, 2) \
    X(XN_EV_CUT_BEGIN, 3) \
    X(XN_EV_CUT_END, 4) \
    X(XN_EV_ARC, 5) \
    X(XN_EV_LEAD, 6) \
    X(XN_EV_CYCLE, 7) \
    X(XN_EV_DWELL, 8) \
    X(XN_EV_SUB_BEGIN, 9) \
    X(XN_EV_SUB_END, 10) \
    X(XN_EV_COMMENT, 11) \
    X(XN_EV_STATION, 12)
#define XN_EV_PREP_FAULT(X) \
    X(XN_PREPFAULT_OK, 0) \
    X(XN_PREPFAULT_NO_BODY, 1) \
    X(XN_PREPFAULT_TOL_BAD, 2) \
    X(XN_PREPFAULT_NONMANIFOLD, 3) \
    X(XN_PREPFAULT_STOCK_SMALL, 4) \
    X(XN_PREPFAULT_MERGE_REJECTED, 5) \
    X(XN_PREPFAULT_UNREACHABLE, 6) \
    X(XN_PREPFAULT_OTHER, 7) \
    X(XN_PREPFAULT_NONFINITE, 8)
#define XN_EV_HOST_LOG_LEVEL(X) \
    X(XN_HOST_LOG_INFO, 0) \
    X(XN_HOST_LOG_NOTICE, 1) \
    X(XN_HOST_LOG_WARN, 2) \
    X(XN_HOST_LOG_ERROR, 3)
#define XN_EV_STORE_CLASS(X) \
    X(XN_STORE_NONE, 0) \
    X(XN_STORE_BODY, 1) \
    X(XN_STORE_GEOMSET, 2) \
    X(XN_STORE_TOOL, 3) \
    X(XN_STORE_MACHINE, 4) \
    X(XN_STORE_STRATEGY, 5) \
    X(XN_STORE_SETUP, 6) \
    X(XN_STORE_GROUP, 7) \
    X(XN_STORE_OPERATION, 8)
#define XN_EV_STRAT_FAULT(X) \
    X(XN_STRATFAULT_OK, 0) \
    X(XN_STRATFAULT_NO_GEOM, 1) \
    X(XN_STRATFAULT_EMPTY, 2) \
    X(XN_STRATFAULT_UNREACHABLE, 3) \
    X(XN_STRATFAULT_TOL, 4) \
    X(XN_STRATFAULT_STOCK, 5) \
    X(XN_STRATFAULT_PARAM, 6) \
    X(XN_STRATFAULT_MACHINE, 7) \
    X(XN_STRATFAULT_OTHER, 8)
#define XN_EV_CORNER_FAULT(X) \
    X(XN_CORNER_FAULT_NONE, 0) \
    X(XN_CORNER_FAULT_ANGLE, 1) \
    X(XN_CORNER_FAULT_LENGTH, 2) \
    X(XN_CORNER_FAULT_CURVATURE, 3) \
    X(XN_CORNER_FAULT_TOOL, 4) \
    X(XN_CORNER_FAULT_BUDGET, 5)
#define XN_EV_CORNER_MODE(X) \
    X(XN_CORNER_NONE, 0) \
    X(XN_CORNER_ROUND, 1) \
    X(XN_CORNER_CUT, 2)
#define XN_EV_ENTRY_FAULT(X) \
    X(XN_ENTRY_FAULT_NONE, 0) \
    X(XN_ENTRY_FAULT_RADIUS, 1) \
    X(XN_ENTRY_FAULT_LENGTH, 2) \
    X(XN_ENTRY_FAULT_ANGLE, 3) \
    X(XN_ENTRY_FAULT_TOOL, 4) \
    X(XN_ENTRY_FAULT_PLANE, 5) \
    X(XN_ENTRY_FAULT_BUDGET, 6)
#define XN_EV_ENTRY_KIND(X) \
    X(XN_ENTRY_NONE, 0) \
    X(XN_ENTRY_PLUNGE, 1) \
    X(XN_ENTRY_RAMP, 2) \
    X(XN_ENTRY_HELIX, 3) \
    X(XN_ENTRY_ARC, 4)
#define XN_EV_LINK_FAULT(X) \
    X(XN_LINK_FAULT_NONE, 0) \
    X(XN_LINK_FAULT_PLAN, 1) \
    X(XN_LINK_FAULT_HEIGHT, 2) \
    X(XN_LINK_FAULT_BLOCKED, 3) \
    X(XN_LINK_FAULT_BUDGET, 4)
#define XN_EV_SMOOTH_FAULT(X) \
    X(XN_SMOOTH_FAULT_NONE, 0) \
    X(XN_SMOOTH_FAULT_TURN, 1) \
    X(XN_SMOOTH_FAULT_AXIS, 2) \
    X(XN_SMOOTH_FAULT_PIN, 3) \
    X(XN_SMOOTH_FAULT_BUDGET, 4)
#define XN_EV_SMOOTH_SCOPE(X) \
    X(XN_SMOOTH_SCOPE_NONE, 0) \
    X(XN_SMOOTH_SCOPE_POS, 1) \
    X(XN_SMOOTH_SCOPE_AXIS, 2) \
    X(XN_SMOOTH_SCOPE_ALL, 3)
#define XN_EV_CLAMP_MODE(X) \
    X(XN_CLAMP_CHUCK, 0) \
    X(XN_CLAMP_COLLET, 1) \
    X(XN_CLAMP_TAILSTOCK, 2) \
    X(XN_CLAMP_SOFT, 3) \
    X(XN_CLAMP_NONE, 4)
#define XN_EV_FACE_GROUP(X) \
    X(XN_FACEGRP_NONE, 0) \
    X(XN_FACEGRP_BASE, 1) \
    X(XN_FACEGRP_TOP, 2) \
    X(XN_FACEGRP_WALL, 3) \
    X(XN_FACEGRP_MACH, 4)
#define XN_EV_MACHINED_STATE(X) \
    X(XN_MACHINED_NO, 0) \
    X(XN_MACHINED_YES, 1) \
    X(XN_MACHINED_NA, 2)
#define XN_EV_PREP_STAGE(X) \
    X(XN_PREP_STAGE_NONE, 0) \
    X(XN_PREP_STAGE_CHECK_STOCK, 1) \
    X(XN_PREP_STAGE_SEW, 2) \
    X(XN_PREP_STAGE_MERGE, 3) \
    X(XN_PREP_STAGE_DEFEATURE, 4) \
    X(XN_PREP_STAGE_EXTRACT, 5) \
    X(XN_PREP_STAGE_TESSELLATE, 6) \
    X(XN_PREP_STAGE_ASSEMBLE, 7)
#define XN_EV_STOCK_SOURCE(X) \
    X(XN_STOCKSRC_NONE, 0) \
    X(XN_STOCKSRC_PREDICTED, 1) \
    X(XN_STOCKSRC_SIMULATED, 2) \
    X(XN_STOCKSRC_MEASURED, 3)
#define XN_EV_UNREACH_KIND(X) \
    X(XN_UNREACH_NONE, 0) \
    X(XN_UNREACH_INFILLET, 1) \
    X(XN_UNREACH_OUTFILLET, 2) \
    X(XN_UNREACH_STEP, 3) \
    X(XN_UNREACH_SLOT, 4) \
    X(XN_UNREACH_SLENDER, 5) \
    X(XN_UNREACH_THINWALL, 6)
#define XN_EV_COND_DIM(X) \
    X(XN_COND_NONE, 0) \
    X(XN_COND_MATERIAL, 1) \
    X(XN_COND_MACHINE, 2) \
    X(XN_COND_STOCKTYPE, 3) \
    X(XN_COND_STOCKDIM, 4)
#define XN_EV_COND_OP(X) \
    X(XN_CONDOP_EQ, 0) \
    X(XN_CONDOP_NEQ, 1) \
    X(XN_CONDOP_GE, 2) \
    X(XN_CONDOP_LE, 3)
#define XN_EV_CONTOUR_COMP(X) \
    X(XN_CONTOUR_COMP_NONE, 0) \
    X(XN_CONTOUR_COMP_GEOM, 1) \
    X(XN_CONTOUR_COMP_CTRL_LEFT, 2) \
    X(XN_CONTOUR_COMP_CTRL_RIGHT, 3)
#define XN_EV_CONTOUR_CORNER(X) \
    X(XN_CONTOUR_CORNER_NONE, 0) \
    X(XN_CONTOUR_CORNER_THEORY, 1) \
    X(XN_CONTOUR_CORNER_OVERCUT, 2) \
    X(XN_CONTOUR_CORNER_RESIDUAL, 3)
#define XN_EV_CONTOUR_SIDE(X) \
    X(XN_CONTOUR_SIDE_NONE, 0) \
    X(XN_CONTOUR_SIDE_IN, 1) \
    X(XN_CONTOUR_SIDE_OUT, 2)
#define XN_EV_CONTOUR_TARGET(X) \
    X(XN_CONTOUR_TARGET_NONE, 0) \
    X(XN_CONTOUR_TARGET_WALL, 1) \
    X(XN_CONTOUR_TARGET_BASE, 2) \
    X(XN_CONTOUR_TARGET_AUTO, 3)
#define XN_EV_DIFF_KIND(X) \
    X(XN_DIFF_NONE, 0) \
    X(XN_DIFF_ADDED, 1) \
    X(XN_DIFF_REMOVED, 2) \
    X(XN_DIFF_CHANGED, 3)
#define XN_EV_FLOWLINE_CURV(X) \
    X(XN_FLOWLINE_CURV_NONE, 0) \
    X(XN_FLOWLINE_CURV_SCALLOW, 1) \
    X(XN_FLOWLINE_CURV_FIXED, 2)
#define XN_EV_FLOWLINE_DIR(X) \
    X(XN_FLOWLINE_DIR_NONE, 0) \
    X(XN_FLOWLINE_DIR_U, 1) \
    X(XN_FLOWLINE_DIR_V, 2) \
    X(XN_FLOWLINE_DIR_MIXED, 3)
#define XN_EV_FLOWLINE_SPACING(X) \
    X(XN_FLOWLINE_SPACING_NONE, 0) \
    X(XN_FLOWLINE_SPACING_PARAM, 1) \
    X(XN_FLOWLINE_SPACING_REAL, 2)
#define XN_EV_LIMIT_KIND(X) \
    X(XN_LIMIT_NONE, 0) \
    X(XN_LIMIT_VC, 1) \
    X(XN_LIMIT_FZ, 2) \
    X(XN_LIMIT_AE, 3) \
    X(XN_LIMIT_AP, 4)
#define XN_EV_MULTI_AXIS_PROBE(X) \
    X(XN_MULTIAXIS_PROBE_NONE, 0) \
    X(XN_MULTIAXIS_PROBE_OFF, 1) \
    X(XN_MULTIAXIS_PROBE_STATIC, 2) \
    X(XN_MULTIAXIS_PROBE_SAMPLE, 3)
#define XN_EV_MULTI_AXIS_STRATEGY(X) \
    X(XN_MULTIAXIS_STRATEGY_NONE, 0) \
    X(XN_MULTIAXIS_STRATEGY_NORMAL, 1) \
    X(XN_MULTIAXIS_STRATEGY_SWARM, 2) \
    X(XN_MULTIAXIS_STRATEGY_TOWARD, 3) \
    X(XN_MULTIAXIS_STRATEGY_FIXED, 4) \
    X(XN_MULTIAXIS_STRATEGY_CONE, 5) \
    X(XN_MULTIAXIS_STRATEGY_BLEND, 6)
#define XN_EV_OVERRIDE_KIND(X) \
    X(XN_OVR_NONE, 0) \
    X(XN_OVR_VALUE, 1) \
    X(XN_OVR_RANGE, 2) \
    X(XN_OVR_COND, 3)
#define XN_EV_PARALLEL_DIR(X) \
    X(XN_PARALLEL_DIR_NONE, 0) \
    X(XN_PARALLEL_DIR_AUTO, 1) \
    X(XN_PARALLEL_DIR_CLIMB, 2) \
    X(XN_PARALLEL_DIR_CONVENTIONAL, 3)
#define XN_EV_PARALLEL_FACE(X) \
    X(XN_PARALLEL_FACE_NONE, 0) \
    X(XN_PARALLEL_FACE_AUTO, 1) \
    X(XN_PARALLEL_FACE_MACH, 2) \
    X(XN_PARALLEL_FACE_WALL, 3)
#define XN_EV_PARAM_ROLE(X) \
    X(XN_PROLE_NONE, 0) \
    X(XN_PROLE_CUTCOND, 1) \
    X(XN_PROLE_RATIO, 2) \
    X(XN_PROLE_STOCK, 3) \
    X(XN_PROLE_DIMENSION, 4) \
    X(XN_PROLE_TOLERANCE, 5) \
    X(XN_PROLE_ORG, 6) \
    X(XN_PROLE_TOOLGEOM, 7)
#define XN_EV_PARAM_SOURCE(X) \
    X(XN_PSRC_NONE, 0) \
    X(XN_PSRC_DEFAULT, 1) \
    X(XN_PSRC_TEMPLATE, 2) \
    X(XN_PSRC_OPERATION, 3) \
    X(XN_PSRC_VARIABLE, 4)
#define XN_EV_PLAN_FAULT(X) \
    X(XN_PLANFAULT_OK, 0) \
    X(XN_PLANFAULT_NO_TEMPLATE, 1) \
    X(XN_PLANFAULT_CHAIN_BROKEN, 2) \
    X(XN_PLANFAULT_PARAM_UNKN, 3) \
    X(XN_PLANFAULT_UNIT_DRIFT, 4) \
    X(XN_PLANFAULT_RANGE, 5) \
    X(XN_PLANFAULT_VAR_UNDEF, 6) \
    X(XN_PLANFAULT_VAR_ROLE, 7) \
    X(XN_PLANFAULT_LIMIT, 8) \
    X(XN_PLANFAULT_ORDER, 9) \
    X(XN_PLANFAULT_CAPABILITY, 10) \
    X(XN_PLANFAULT_OTHER, 11)
#define XN_EV_POCKET_BASE(X) \
    X(XN_POCKET_BASE_NONE, 0) \
    X(XN_POCKET_BASE_FACE, 1) \
    X(XN_POCKET_BASE_REGION, 2) \
    X(XN_POCKET_BASE_STOCK, 3)
#define XN_EV_POCKET_FILL(X) \
    X(XN_POCKET_FILL_NONE, 0) \
    X(XN_POCKET_FILL_ZIGZAG, 1) \
    X(XN_POCKET_FILL_VORONOI, 2) \
    X(XN_POCKET_FILL_PENTA, 3) \
    X(XN_POCKET_FILL_TETRA, 4) \
    X(XN_POCKET_FILL_STEEPLE, 5) \
    X(XN_POCKET_FILL_DESPILL, 6)
#define XN_EV_PROBE_KIND(X) \
    X(XN_PROBE_NONE, 0) \
    X(XN_PROBE_RESIDUAL, 1) \
    X(XN_PROBE_SURFACE, 2) \
    X(XN_PROBE_TOOL, 3)
#define XN_EV_REST_STOCK_TRUST(X) \
    X(XN_REST_TRUST_NONE, 0) \
    X(XN_REST_TRUST_SIMULATED, 1) \
    X(XN_REST_TRUST_PREDICTED, 2)
#define XN_EV_REST_UNREACH(X) \
    X(XN_REST_UNREACH_NONE, 0) \
    X(XN_REST_UNREACH_SKIP, 1) \
    X(XN_REST_UNREACH_FAIL, 2)
#define XN_EV_SERIALIZE_MODE(X) \
    X(XN_SERMODE_OWN, 0) \
    X(XN_SERMODE_RESOLVED, 1)
#define XN_EV_SKIP_REASON(X) \
    X(XN_SKIP_NONE, 0) \
    X(XN_SKIP_DISABLED, 1) \
    X(XN_SKIP_CONDITION, 2) \
    X(XN_SKIP_NO_STOCK, 3) \
    X(XN_SKIP_NO_TOOL, 4) \
    X(XN_SKIP_CONSTRAINT, 5) \
    X(XN_SKIP_UNRESOLVED, 6)
#define XN_EV_SPIRAL_CENTER(X) \
    X(XN_SPIRAL_CENTER_NONE, 0) \
    X(XN_SPIRAL_CENTER_CENTROID, 1) \
    X(XN_SPIRAL_CENTER_INSCIRCLE, 2) \
    X(XN_SPIRAL_CENTER_BBOX, 3)
#define XN_EV_SPIRAL_ENTRY(X) \
    X(XN_SPIRAL_ENTRY_NONE, 0) \
    X(XN_SPIRAL_ENTRY_HELIX, 1) \
    X(XN_SPIRAL_ENTRY_RAMP, 2) \
    X(XN_SPIRAL_ENTRY_PLUNGE, 3)
#define XN_EV_SPIRAL_TURN(X) \
    X(XN_SPIRAL_TURN_NONE, 0) \
    X(XN_SPIRAL_TURN_CCW, 1) \
    X(XN_SPIRAL_TURN_CW, 2)
#define XN_EV_SWARF_MODE(X) \
    X(XN_SWARF_MODE_NONE, 0) \
    X(XN_SWARF_MODE_OFFSET, 1) \
    X(XN_SWARF_MODE_AXIS, 2)
#define XN_EV_SWARF_SWEEP(X) \
    X(XN_SWARF_SWEEP_NONE, 0) \
    X(XN_SWARF_SWEEP_SPAN, 1) \
    X(XN_SWARF_SWEEP_CHORD, 2) \
    X(XN_SWARF_SWEEP_ISO, 3)
#define XN_EV_WF_CONSTRAINT(X) \
    X(XN_WFC_NONE, 0) \
    X(XN_WFC_RESIDUAL, 1) \
    X(XN_WFC_TOOL, 2) \
    X(XN_WFC_MACHINE, 3) \
    X(XN_WFC_STOCKALLOW, 4)
#define XN_EV_WF_SEVERITY(X) \
    X(XN_WFSEV_INFO, 0) \
    X(XN_WFSEV_WARN, 1) \
    X(XN_WFSEV_ERROR, 2)
#define XN_EV_Z_LEVEL_FILL(X) \
    X(XN_ZLEVEL_FILL_NONE, 0) \
    X(XN_ZLEVEL_FILL_ZIGZAG, 1) \
    X(XN_ZLEVEL_FILL_SPIRAL, 2) \
    X(XN_ZLEVEL_FILL_PARALLEL, 3)
#define XN_EV_Z_LEVEL_LINK(X) \
    X(XN_ZLEVEL_LINK_NONE, 0) \
    X(XN_ZLEVEL_LINK_RAMP, 1) \
    X(XN_ZLEVEL_LINK_HELIX, 2) \
    X(XN_ZLEVEL_LINK_PLUNGE, 3)
#define XN_EV_Z_LEVEL_REF(X) \
    X(XN_ZLEVEL_REF_NONE, 0) \
    X(XN_ZLEVEL_REF_TOP, 1) \
    X(XN_ZLEVEL_REF_REGION, 2) \
    X(XN_ZLEVEL_REF_STOCK, 3)
#define XN_EV_SINGULAR_CAUSE(X) \
    X(XN_SING_NONE, 0) \
    X(XN_SING_AXIS_COLLINEAR, 1) \
    X(XN_SING_DETERMINANT, 2) \
    X(XN_SING_BRANCH_MERGE, 3) \
    X(XN_SING_REDUNDANT, 4)
#define XN_EV_REMOVE_PRECISION(X) \
    X(XN_REMOVE_NONE, 0) \
    X(XN_REMOVE_VOXEL, 1) \
    X(XN_REMOVE_BREP, 2) \
    X(XN_REMOVE_HYBRID, 3)
#define XN_EV_SIM_CLASH_SEG_SCOPE(X) \
    X(XN_CLASHSEG_NONCUT, 0) \
    X(XN_CLASHSEG_ALL, 1)
#define XN_EV_SIM_CLASH_SKIP(X) \
    X(XN_CLASHSKIP_NONE, 0) \
    X(XN_CLASHSKIP_NO_MACHINE, 1) \
    X(XN_CLASHSKIP_NO_TOOL, 2) \
    X(XN_CLASHSKIP_HEAD_UNMODELED, 3) \
    X(XN_CLASHSKIP_NO_JOINT, 4) \
    X(XN_CLASHSKIP_NO_FIXTURE, 5) \
    X(XN_CLASHSKIP_NO_BACKEND, 6) \
    X(XN_CLASHSKIP_OTHER, 7)
#define XN_EV_SIM_DISPOSITION(X) \
    X(XN_DISP_ACCEPT, 0) \
    X(XN_DISP_REWORK, 1) \
    X(XN_DISP_ACCIDENT, 2)
#define XN_EV_SIM_ISSUE_KIND(X) \
    X(XN_ISSUE_NONE, 0) \
    X(XN_ISSUE_GOUGE_EDGE, 1) \
    X(XN_ISSUE_GOUGE_FLANK, 2) \
    X(XN_ISSUE_CLASH_HOLDER, 3) \
    X(XN_ISSUE_CLASH_HEAD, 4) \
    X(XN_ISSUE_CLASH_FIXTURE, 5) \
    X(XN_ISSUE_AIR_CUT, 6) \
    X(XN_ISSUE_OVERLOAD, 7) \
    X(XN_ISSUE_OTHER, 8)
#define XN_EV_SIM_MEASURE(X) \
    X(XN_MEASURE_NONE, 0) \
    X(XN_MEASURE_LENGTH, 1) \
    X(XN_MEASURE_TIME, 2) \
    X(XN_MEASURE_RATIO, 3) \
    X(XN_MEASURE_VOLUME, 4)
#define XN_EV_SIM_TIME_SEG(X) \
    X(XN_TIMESEG_NONE, 0) \
    X(XN_TIMESEG_CUT, 1) \
    X(XN_TIMESEG_AIRCUT, 2) \
    X(XN_TIMESEG_RAPID, 3) \
    X(XN_TIMESEG_TOOLCHG, 4) \
    X(XN_TIMESEG_ORIENT, 5) \
    X(XN_TIMESEG_SETTLE, 6)
#define XN_EV_ARCHIVE_CLASS(X) \
    X(XN_ARCHCLS_NONE, 0) \
    X(XN_ARCHCLS_TOOL, 1) \
    X(XN_ARCHCLS_MACHINE, 2) \
    X(XN_ARCHCLS_SETUP, 3) \
    X(XN_ARCHCLS_GROUP, 4) \
    X(XN_ARCHCLS_OPERATION, 5) \
    X(XN_ARCHCLS_TOOLPATH, 6) \
    X(XN_ARCHCLS_STOCK, 7)
#define XN_EV_ARCHIVE_OP(X) \
    X(XN_ARCHOP_NONE, 0) \
    X(XN_ARCHOP_ADD, 1) \
    X(XN_ARCHOP_REPLACE, 2) \
    X(XN_ARCHOP_REMOVE, 3)
#define XN_EV_ARCHIVE_RECORD(X) \
    X(XN_ARCHREC_NONE, 0) \
    X(XN_ARCHREC_SNAPSHOT, 1) \
    X(XN_ARCHREC_DELTA, 2) \
    X(XN_ARCHREC_MARK, 3)
#define XN_EV_CL_FIELD(X) \
    X(XN_CLFIELD_NONE, 0) \
    X(XN_CLFIELD_KIND, 1) \
    X(XN_CLFIELD_TOOL, 2) \
    X(XN_CLFIELD_PT, 3) \
    X(XN_CLFIELD_AXIS, 4) \
    X(XN_CLFIELD_FEED, 5) \
    X(XN_CLFIELD_SPEEDMODE, 6) \
    X(XN_CLFIELD_RPM, 7) \
    X(XN_CLFIELD_RPMMAX, 8) \
    X(XN_CLFIELD_ARCPLANE, 9) \
    X(XN_CLFIELD_ARCSENSE, 10) \
    X(XN_CLFIELD_ARCFULL, 11) \
    X(XN_CLFIELD_CENTER, 12) \
    X(XN_CLFIELD_RADIUS, 13) \
    X(XN_CLFIELD_COMP, 14) \
    X(XN_CLFIELD_LINK, 15) \
    X(XN_CLFIELD_JOINTVALID, 16) \
    X(XN_CLFIELD_A, 17) \
    X(XN_CLFIELD_B, 18) \
    X(XN_CLFIELD_C, 19)
#define XN_EV_CL_FORM(X) \
    X(XN_CL_FORM_NONE, 0) \
    X(XN_CL_FORM_TEXT, 1) \
    X(XN_CL_FORM_BINARY, 2)
#define XN_EV_DIALECT_CAP(X) \
    X(XN_DIALECT_CAP_NONE, 0) \
    X(XN_DIALECT_CAP_5AXIS, 1) \
    X(XN_DIALECT_CAP_ARC_XY, 2) \
    X(XN_DIALECT_CAP_ARC_XZ, 4) \
    X(XN_DIALECT_CAP_ARC_YZ, 8) \
    X(XN_DIALECT_CAP_ARC_R, 16) \
    X(XN_DIALECT_CAP_ARC_R_NEG, 32) \
    X(XN_DIALECT_CAP_ARC_FULL, 64) \
    X(XN_DIALECT_CAP_ARC_FULL_ABS_IJK, 128) \
    X(XN_DIALECT_CAP_CYCLE, 256) \
    X(XN_DIALECT_CAP_SUBPROGRAM, 512) \
    X(XN_DIALECT_CAP_COMP, 1024) \
    X(XN_DIALECT_CAP_TOOL_CHANGE, 2048) \
    X(XN_DIALECT_CAP_ORIENT, 4096) \
    X(XN_DIALECT_CAP_LINE_NUMBER, 8192) \
    X(XN_DIALECT_CAP_M30, 16384) \
    X(XN_DIALECT_CAP_G28, 32768) \
    X(XN_DIALECT_CAP_HELIX, 65536) \
    X(XN_DIALECT_CAP_TROCHOID, 131072) \
    X(XN_DIALECT_CAP_WCS_SELECT, 262144)
#define XN_EV_DIALECT_WORD(X) \
    X(XN_DIALECT_WORD_NONE, 0) \
    X(XN_DIALECT_WORD_X, 1) \
    X(XN_DIALECT_WORD_Y, 2) \
    X(XN_DIALECT_WORD_Z, 3) \
    X(XN_DIALECT_WORD_A, 4) \
    X(XN_DIALECT_WORD_B, 5) \
    X(XN_DIALECT_WORD_C, 6) \
    X(XN_DIALECT_WORD_R, 7) \
    X(XN_DIALECT_WORD_Q, 8) \
    X(XN_DIALECT_WORD_P, 9) \
    X(XN_DIALECT_WORD_F, 10) \
    X(XN_DIALECT_WORD_S, 11) \
    X(XN_DIALECT_WORD_T, 12) \
    X(XN_DIALECT_WORD_D, 13) \
    X(XN_DIALECT_WORD_I, 14) \
    X(XN_DIALECT_WORD_J, 15) \
    X(XN_DIALECT_WORD_K, 16) \
    X(XN_DIALECT_WORD_L, 17) \
    X(XN_DIALECT_WORD_PROG, 18)
#define XN_EV_FORMAT_SCALAR(X) \
    X(XN_FMT_NONE, 0) \
    X(XN_FMT_U16, 1) \
    X(XN_FMT_U32, 2) \
    X(XN_FMT_U64, 3) \
    X(XN_FMT_I32, 4) \
    X(XN_FMT_I64, 5) \
    X(XN_FMT_F64, 6)
#define XN_EV_IO_FAULT(X) \
    X(XN_IOFAULT_OK, 0) \
    X(XN_IOFAULT_MAGIC, 1) \
    X(XN_IOFAULT_VERSION, 2) \
    X(XN_IOFAULT_CRC, 3) \
    X(XN_IOFAULT_TRUNCATED, 4) \
    X(XN_IOFAULT_LIMIT, 5) \
    X(XN_IOFAULT_MALFORMED, 6) \
    X(XN_IOFAULT_UNSUPPORTED, 7) \
    X(XN_IOFAULT_MISSING, 8) \
    X(XN_IOFAULT_ROUNDTRIP, 9) \
    X(XN_IOFAULT_OTHER, 10)
#define XN_EV_MACRO_CAP(X) \
    X(XN_MACRO_CAP_NONE, 0) \
    X(XN_MACRO_CAP_READ_PARAM, 1) \
    X(XN_MACRO_CAP_WRITE_TEXT, 2) \
    X(XN_MACRO_CAP_QUERY_IR, 4) \
    X(XN_MACRO_CAP_CUSTOM_CYCLE, 8) \
    X(XN_MACRO_CAP_FILE, 16) \
    X(XN_MACRO_CAP_NETWORK, 32) \
    X(XN_MACRO_CAP_REFLECT, 64)
#define XN_EV_MODAL_FULL(X) \
    X(XN_MODAL_FULL_NONE, 0) \
    X(XN_MODAL_FULL_PROG_BEGIN, 1) \
    X(XN_MODAL_FULL_PROG_END, 2) \
    X(XN_MODAL_FULL_SUB_ENTER, 4) \
    X(XN_MODAL_FULL_SUB_EXIT, 8) \
    X(XN_MODAL_FULL_TOOL_CHG, 16) \
    X(XN_MODAL_FULL_REF_POINT, 32) \
    X(XN_MODAL_FULL_PROG_STOP, 64) \
    X(XN_MODAL_FULL_ARC_PRE, 128) \
    X(XN_MODAL_FULL_ARC_POST, 256) \
    X(XN_MODAL_FULL_CYCLE_PRE, 512) \
    X(XN_MODAL_FULL_CYCLE_POST, 1024)
#define XN_EV_MODAL_REASON(X) \
    X(XN_MODAL_REASON_OK, 0) \
    X(XN_MODAL_REASON_CHANGED, 1) \
    X(XN_MODAL_REASON_BOUNDARY, 2) \
    X(XN_MODAL_REASON_SUBPROGRAM, 3) \
    X(XN_MODAL_REASON_TOOLCHANGE, 4) \
    X(XN_MODAL_REASON_ARC, 5) \
    X(XN_MODAL_REASON_CYCLE, 6) \
    X(XN_MODAL_REASON_COMP, 7) \
    X(XN_MODAL_REASON_RESET, 8) \
    X(XN_MODAL_REASON_DISABLED, 9)
#define XN_EV_NC_BLOCK_FLAG(X) \
    X(XN_NC_BLOCK_NONE, 0) \
    X(XN_NC_BLOCK_MODAL_FULL, 1) \
    X(XN_NC_BLOCK_ARC, 2) \
    X(XN_NC_BLOCK_CYCLE, 4) \
    X(XN_NC_BLOCK_TOOL_CHANGE, 8) \
    X(XN_NC_BLOCK_SUB, 16) \
    X(XN_NC_BLOCK_COMMENT, 32) \
    X(XN_NC_BLOCK_JOINED, 64) \
    X(XN_NC_BLOCK_MACRO, 128) \
    X(XN_NC_BLOCK_PROGRAM, 256) \
    X(XN_NC_BLOCK_STATION, 512)
#define XN_EV_NC_CHECK_CODE(X) \
    X(XN_NC_CHECK_CODE_OK, 0) \
    X(XN_NC_CHECK_CODE_BAD_CHAR, 1) \
    X(XN_NC_CHECK_CODE_BAD_NUMBER, 2) \
    X(XN_NC_CHECK_CODE_VALUE_RANGE, 3) \
    X(XN_NC_CHECK_CODE_BAD_WORD, 4) \
    X(XN_NC_CHECK_CODE_BAD_GCODE, 5) \
    X(XN_NC_CHECK_CODE_BAD_MCODE, 6) \
    X(XN_NC_CHECK_CODE_EMPTY_BLOCK, 7) \
    X(XN_NC_CHECK_CODE_MODAL_OPEN, 8) \
    X(XN_NC_CHECK_CODE_ARC_IJK, 9) \
    X(XN_NC_CHECK_CODE_SUB_UNPAIRED, 10) \
    X(XN_NC_CHECK_CODE_COMP_UNPAIRED, 11) \
    X(XN_NC_CHECK_CODE_CYCLE_UNPAIRED, 12) \
    X(XN_NC_CHECK_CODE_LINE_TOO_LONG, 13) \
    X(XN_NC_CHECK_CODE_NO_GEOMETRY, 14) \
    X(XN_NC_CHECK_CODE_BAD_PROGRAM_NO, 15)
#define XN_EV_NC_CHECK_LEVEL(X) \
    X(XN_NC_CHECK_OK, 0) \
    X(XN_NC_CHECK_LEXICAL, 1) \
    X(XN_NC_CHECK_SYNTAX, 2) \
    X(XN_NC_CHECK_SEMANTIC, 3)
#define XN_EV_NC_DIFF_KIND(X) \
    X(XN_NC_DIFF_NONE, 0) \
    X(XN_NC_DIFF_COUNT, 1) \
    X(XN_NC_DIFF_KIND, 2) \
    X(XN_NC_DIFF_GEOMETRY, 3) \
    X(XN_NC_DIFF_MODAL, 4) \
    X(XN_NC_DIFF_TOOL, 5) \
    X(XN_NC_DIFF_STRUCTURE, 6)
#define XN_EV_NC_OP_KIND(X) \
    X(XN_NC_OP_NONE, 0) \
    X(XN_NC_OP_MOTION, 1) \
    X(XN_NC_OP_TOOL_CHG, 2) \
    X(XN_NC_OP_DWELL, 3) \
    X(XN_NC_OP_CYCLE, 4) \
    X(XN_NC_OP_SUB_BEGIN, 5) \
    X(XN_NC_OP_SUB_END, 6) \
    X(XN_NC_OP_PROG_BEGIN, 7) \
    X(XN_NC_OP_PROG_END, 8)
#define XN_EV_PROJECT_CLASS(X) \
    X(XN_PROJ_CLASS_NONE, 0) \
    X(XN_PROJ_CLASS_PART, 1) \
    X(XN_PROJ_CLASS_MACHINE, 2) \
    X(XN_PROJ_CLASS_TOOL, 3) \
    X(XN_PROJ_CLASS_SETUP, 4) \
    X(XN_PROJ_CLASS_GROUP, 5) \
    X(XN_PROJ_CLASS_OPERATION, 6) \
    X(XN_PROJ_CLASS_TOOLPATH, 7)
#define XN_EV_PROJECT_PARAM_TYPE(X) \
    X(XN_PROJPARAM_NONE, 0) \
    X(XN_PROJPARAM_REAL, 1) \
    X(XN_PROJPARAM_INT, 2) \
    X(XN_PROJPARAM_BOOL, 3) \
    X(XN_PROJPARAM_TEXT, 4) \
    X(XN_PROJPARAM_VEC3, 5) \
    X(XN_PROJPARAM_GEOMREF, 6)
/* W300 单①（G54 逐工位 WCS 对账表）：头 `XN/Post/Post.h` rev6 的
 * `XnPostWcsVerdict`（**表尾追加**，既有族一个未动）。 */
#define XN_EV_POST_WCS_VERDICT(X) \
    X(XN_POST_WCS_HOST_CHECK_REQUIRED, 0) \
    X(XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO, 1) \
    X(XN_POST_WCS_CTRL_OFFSET_UNKNOWN, 2) \
    X(XN_POST_WCS_NOT_DECLARED, 3) \
    X(XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED, 4) \
    X(XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL, 5)

/* ── ② 域分组（用例归属；三个域并入既有用例，理由见 TestEnums.cpp 文件头）── */
#define XN_ENUMS_CORE(X) \
    X(severity, XnSeverity, XN_EV_SEVERITY) \
    X(diagLevel, XnDiagLevel, XN_EV_DIAG_LEVEL) \
    X(prepFault, XnPrepFault, XN_EV_PREP_FAULT) \
    X(hostLogLevel, XnHostLogLevel, XN_EV_HOST_LOG_LEVEL) \
    X(storeClass, XnStoreClass, XN_EV_STORE_CLASS) \
    X(stratFault, XnStratFault, XN_EV_STRAT_FAULT)
#define XN_ENUMS_MATH(X) \
    X(unit, XnUnit, XN_EV_UNIT)
#define XN_ENUMS_TOOL(X) \
    X(toolGeom, XnToolGeom, XN_EV_TOOL_GEOM) \
    X(toolKind, XnToolKind, XN_EV_TOOL_KIND)
#define XN_ENUMS_MACHINE(X) \
    X(jointType, XnJointType, XN_EV_JOINT_TYPE) \
    X(kinType, XnKinType, XN_EV_KIN_TYPE)
#define XN_ENUMS_MOTION(X) \
    X(moveKind, XnMoveKind, XN_EV_MOVE_KIND) \
    X(arcPlane, XnArcPlane, XN_EV_ARC_PLANE) \
    X(arcSense, XnArcSense, XN_EV_ARC_SENSE) \
    X(compMode, XnCompMode, XN_EV_COMP_MODE) \
    X(speedMode, XnSpeedMode, XN_EV_SPEED_MODE) \
    X(linkKind, XnLinkKind, XN_EV_LINK_KIND) \
    X(cornerFault, XnCornerFault, XN_EV_CORNER_FAULT) \
    X(cornerMode, XnCornerMode, XN_EV_CORNER_MODE) \
    X(entryFault, XnEntryFault, XN_EV_ENTRY_FAULT) \
    X(entryKind, XnEntryKind, XN_EV_ENTRY_KIND) \
    X(linkFault, XnLinkFault, XN_EV_LINK_FAULT) \
    X(smoothFault, XnSmoothFault, XN_EV_SMOOTH_FAULT) \
    X(smoothScope, XnSmoothScope, XN_EV_SMOOTH_SCOPE)
#define XN_ENUMS_SETUP(X) \
    X(stockType, XnStockType, XN_EV_STOCK_TYPE) \
    X(clampMode, XnClampMode, XN_EV_CLAMP_MODE) \
    X(faceGroup, XnFaceGroup, XN_EV_FACE_GROUP) \
    X(machinedState, XnMachinedState, XN_EV_MACHINED_STATE) \
    X(prepStage, XnPrepStage, XN_EV_PREP_STAGE) \
    X(stockSource, XnStockSource, XN_EV_STOCK_SOURCE) \
    X(unreachKind, XnUnreachKind, XN_EV_UNREACH_KIND) \
    X(skipReason, XnSkipReason, XN_EV_SKIP_REASON)
#define XN_ENUMS_STRATEGY(X) \
    X(stratFamily, XnStratFamily, XN_EV_STRAT_FAMILY) \
    X(paramType, XnParamType, XN_EV_PARAM_TYPE) \
    X(condDim, XnCondDim, XN_EV_COND_DIM) \
    X(condOp, XnCondOp, XN_EV_COND_OP) \
    X(contourComp, XnContourComp, XN_EV_CONTOUR_COMP) \
    X(contourCorner, XnContourCorner, XN_EV_CONTOUR_CORNER) \
    X(contourSide, XnContourSide, XN_EV_CONTOUR_SIDE) \
    X(contourTarget, XnContourTarget, XN_EV_CONTOUR_TARGET) \
    X(diffKind, XnDiffKind, XN_EV_DIFF_KIND) \
    X(flowlineCurv, XnFlowlineCurv, XN_EV_FLOWLINE_CURV) \
    X(flowlineDir, XnFlowlineDir, XN_EV_FLOWLINE_DIR) \
    X(flowlineSpacing, XnFlowlineSpacing, XN_EV_FLOWLINE_SPACING) \
    X(limitKind, XnLimitKind, XN_EV_LIMIT_KIND) \
    X(multiAxisProbe, XnMultiAxisProbe, XN_EV_MULTI_AXIS_PROBE) \
    X(multiAxisStrategy, XnMultiAxisStrategy, XN_EV_MULTI_AXIS_STRATEGY) \
    X(overrideKind, XnOverrideKind, XN_EV_OVERRIDE_KIND) \
    X(parallelDir, XnParallelDir, XN_EV_PARALLEL_DIR) \
    X(parallelFace, XnParallelFace, XN_EV_PARALLEL_FACE) \
    X(paramRole, XnParamRole, XN_EV_PARAM_ROLE) \
    X(paramSource, XnParamSource, XN_EV_PARAM_SOURCE) \
    X(planFault, XnPlanFault, XN_EV_PLAN_FAULT) \
    X(pocketBase, XnPocketBase, XN_EV_POCKET_BASE) \
    X(pocketFill, XnPocketFill, XN_EV_POCKET_FILL) \
    X(probeKind, XnProbeKind, XN_EV_PROBE_KIND) \
    X(restStockTrust, XnRestStockTrust, XN_EV_REST_STOCK_TRUST) \
    X(restUnreach, XnRestUnreach, XN_EV_REST_UNREACH) \
    X(serializeMode, XnSerializeMode, XN_EV_SERIALIZE_MODE) \
    X(spiralCenter, XnSpiralCenter, XN_EV_SPIRAL_CENTER) \
    X(spiralEntry, XnSpiralEntry, XN_EV_SPIRAL_ENTRY) \
    X(spiralTurn, XnSpiralTurn, XN_EV_SPIRAL_TURN) \
    X(swarfMode, XnSwarfMode, XN_EV_SWARF_MODE) \
    X(swarfSweep, XnSwarfSweep, XN_EV_SWARF_SWEEP) \
    X(wfConstraint, XnWfConstraint, XN_EV_WF_CONSTRAINT) \
    X(wfSeverity, XnWfSeverity, XN_EV_WF_SEVERITY) \
    X(zLevelFill, XnZLevelFill, XN_EV_Z_LEVEL_FILL) \
    X(zLevelLink, XnZLevelLink, XN_EV_Z_LEVEL_LINK) \
    X(zLevelRef, XnZLevelRef, XN_EV_Z_LEVEL_REF)
#define XN_ENUMS_IK(X) \
    X(ikStatus, XnIkStatus, XN_EV_IK_STATUS) \
    X(ikSolveMode, XnIkSolveMode, XN_EV_IK_SOLVE_MODE) \
    X(singularCause, XnSingularCause, XN_EV_SINGULAR_CAUSE)
#define XN_ENUMS_SIM(X) \
    X(simTarget, XnSimTarget, XN_EV_SIM_TARGET) \
    X(simHitKind, XnSimHitKind, XN_EV_SIM_HIT_KIND) \
    X(simFault, XnSimFault, XN_EV_SIM_FAULT) \
    X(removePrecision, XnRemovePrecision, XN_EV_REMOVE_PRECISION) \
    X(simClashSegScope, XnSimClashSegScope, XN_EV_SIM_CLASH_SEG_SCOPE) \
    X(simClashSkip, XnSimClashSkip, XN_EV_SIM_CLASH_SKIP) \
    X(simDisposition, XnSimDisposition, XN_EV_SIM_DISPOSITION) \
    X(simIssueKind, XnSimIssueKind, XN_EV_SIM_ISSUE_KIND) \
    X(simMeasure, XnSimMeasure, XN_EV_SIM_MEASURE) \
    X(simTimeSeg, XnSimTimeSeg, XN_EV_SIM_TIME_SEG)
#define XN_ENUMS_POST(X) \
    X(dialect, XnDialect, XN_EV_DIALECT) \
    X(postFault, XnPostFault, XN_EV_POST_FAULT) \
    X(postEvent, XnPostEvent, XN_EV_POST_EVENT) \
    X(archiveClass, XnArchiveClass, XN_EV_ARCHIVE_CLASS) \
    X(archiveOp, XnArchiveOp, XN_EV_ARCHIVE_OP) \
    X(archiveRecord, XnArchiveRecord, XN_EV_ARCHIVE_RECORD) \
    X(clField, XnClField, XN_EV_CL_FIELD) \
    X(clForm, XnClForm, XN_EV_CL_FORM) \
    X(dialectCap, XnDialectCap, XN_EV_DIALECT_CAP) \
    X(dialectWord, XnDialectWord, XN_EV_DIALECT_WORD) \
    X(formatScalar, XnFormatScalar, XN_EV_FORMAT_SCALAR) \
    X(ioFault, XnIoFault, XN_EV_IO_FAULT) \
    X(macroCap, XnMacroCap, XN_EV_MACRO_CAP) \
    X(modalFull, XnModalFull, XN_EV_MODAL_FULL) \
    X(modalReason, XnModalReason, XN_EV_MODAL_REASON) \
    X(ncBlockFlag, XnNcBlockFlag, XN_EV_NC_BLOCK_FLAG) \
    X(ncCheckCode, XnNcCheckCode, XN_EV_NC_CHECK_CODE) \
    X(ncCheckLevel, XnNcCheckLevel, XN_EV_NC_CHECK_LEVEL) \
    X(ncDiffKind, XnNcDiffKind, XN_EV_NC_DIFF_KIND) \
    X(ncOpKind, XnNcOpKind, XN_EV_NC_OP_KIND) \
    X(projectClass, XnProjectClass, XN_EV_PROJECT_CLASS) \
    X(projectParamType, XnProjectParamType, XN_EV_PROJECT_PARAM_TYPE) \
    X(postWcsVerdict, XnPostWcsVerdict, XN_EV_POST_WCS_VERDICT)

/* ── ③ 总登记（锚表下标序：既有 25 个保持原下标，新枚举表尾追加）────────── */
#define XN_ENUM_REGISTRY(X) \
    X(severity, XnSeverity, XN_EV_SEVERITY) \
    X(diagLevel, XnDiagLevel, XN_EV_DIAG_LEVEL) \
    X(unit, XnUnit, XN_EV_UNIT) \
    X(toolGeom, XnToolGeom, XN_EV_TOOL_GEOM) \
    X(toolKind, XnToolKind, XN_EV_TOOL_KIND) \
    X(jointType, XnJointType, XN_EV_JOINT_TYPE) \
    X(kinType, XnKinType, XN_EV_KIN_TYPE) \
    X(moveKind, XnMoveKind, XN_EV_MOVE_KIND) \
    X(arcPlane, XnArcPlane, XN_EV_ARC_PLANE) \
    X(arcSense, XnArcSense, XN_EV_ARC_SENSE) \
    X(compMode, XnCompMode, XN_EV_COMP_MODE) \
    X(speedMode, XnSpeedMode, XN_EV_SPEED_MODE) \
    X(linkKind, XnLinkKind, XN_EV_LINK_KIND) \
    X(stockType, XnStockType, XN_EV_STOCK_TYPE) \
    X(stratFamily, XnStratFamily, XN_EV_STRAT_FAMILY) \
    X(paramType, XnParamType, XN_EV_PARAM_TYPE) \
    X(ikStatus, XnIkStatus, XN_EV_IK_STATUS) \
    X(ikSolveMode, XnIkSolveMode, XN_EV_IK_SOLVE_MODE) \
    X(simTarget, XnSimTarget, XN_EV_SIM_TARGET) \
    X(simHitKind, XnSimHitKind, XN_EV_SIM_HIT_KIND) \
    X(simFault, XnSimFault, XN_EV_SIM_FAULT) \
    X(dialect, XnDialect, XN_EV_DIALECT) \
    X(postFault, XnPostFault, XN_EV_POST_FAULT) \
    X(postEvent, XnPostEvent, XN_EV_POST_EVENT) \
    X(prepFault, XnPrepFault, XN_EV_PREP_FAULT) \
    X(hostLogLevel, XnHostLogLevel, XN_EV_HOST_LOG_LEVEL) \
    X(storeClass, XnStoreClass, XN_EV_STORE_CLASS) \
    X(stratFault, XnStratFault, XN_EV_STRAT_FAULT) \
    X(cornerFault, XnCornerFault, XN_EV_CORNER_FAULT) \
    X(cornerMode, XnCornerMode, XN_EV_CORNER_MODE) \
    X(entryFault, XnEntryFault, XN_EV_ENTRY_FAULT) \
    X(entryKind, XnEntryKind, XN_EV_ENTRY_KIND) \
    X(linkFault, XnLinkFault, XN_EV_LINK_FAULT) \
    X(smoothFault, XnSmoothFault, XN_EV_SMOOTH_FAULT) \
    X(smoothScope, XnSmoothScope, XN_EV_SMOOTH_SCOPE) \
    X(clampMode, XnClampMode, XN_EV_CLAMP_MODE) \
    X(faceGroup, XnFaceGroup, XN_EV_FACE_GROUP) \
    X(machinedState, XnMachinedState, XN_EV_MACHINED_STATE) \
    X(prepStage, XnPrepStage, XN_EV_PREP_STAGE) \
    X(stockSource, XnStockSource, XN_EV_STOCK_SOURCE) \
    X(unreachKind, XnUnreachKind, XN_EV_UNREACH_KIND) \
    X(condDim, XnCondDim, XN_EV_COND_DIM) \
    X(condOp, XnCondOp, XN_EV_COND_OP) \
    X(contourComp, XnContourComp, XN_EV_CONTOUR_COMP) \
    X(contourCorner, XnContourCorner, XN_EV_CONTOUR_CORNER) \
    X(contourSide, XnContourSide, XN_EV_CONTOUR_SIDE) \
    X(contourTarget, XnContourTarget, XN_EV_CONTOUR_TARGET) \
    X(diffKind, XnDiffKind, XN_EV_DIFF_KIND) \
    X(flowlineCurv, XnFlowlineCurv, XN_EV_FLOWLINE_CURV) \
    X(flowlineDir, XnFlowlineDir, XN_EV_FLOWLINE_DIR) \
    X(flowlineSpacing, XnFlowlineSpacing, XN_EV_FLOWLINE_SPACING) \
    X(limitKind, XnLimitKind, XN_EV_LIMIT_KIND) \
    X(multiAxisProbe, XnMultiAxisProbe, XN_EV_MULTI_AXIS_PROBE) \
    X(multiAxisStrategy, XnMultiAxisStrategy, XN_EV_MULTI_AXIS_STRATEGY) \
    X(overrideKind, XnOverrideKind, XN_EV_OVERRIDE_KIND) \
    X(parallelDir, XnParallelDir, XN_EV_PARALLEL_DIR) \
    X(parallelFace, XnParallelFace, XN_EV_PARALLEL_FACE) \
    X(paramRole, XnParamRole, XN_EV_PARAM_ROLE) \
    X(paramSource, XnParamSource, XN_EV_PARAM_SOURCE) \
    X(planFault, XnPlanFault, XN_EV_PLAN_FAULT) \
    X(pocketBase, XnPocketBase, XN_EV_POCKET_BASE) \
    X(pocketFill, XnPocketFill, XN_EV_POCKET_FILL) \
    X(probeKind, XnProbeKind, XN_EV_PROBE_KIND) \
    X(restStockTrust, XnRestStockTrust, XN_EV_REST_STOCK_TRUST) \
    X(restUnreach, XnRestUnreach, XN_EV_REST_UNREACH) \
    X(serializeMode, XnSerializeMode, XN_EV_SERIALIZE_MODE) \
    X(skipReason, XnSkipReason, XN_EV_SKIP_REASON) \
    X(spiralCenter, XnSpiralCenter, XN_EV_SPIRAL_CENTER) \
    X(spiralEntry, XnSpiralEntry, XN_EV_SPIRAL_ENTRY) \
    X(spiralTurn, XnSpiralTurn, XN_EV_SPIRAL_TURN) \
    X(swarfMode, XnSwarfMode, XN_EV_SWARF_MODE) \
    X(swarfSweep, XnSwarfSweep, XN_EV_SWARF_SWEEP) \
    X(wfConstraint, XnWfConstraint, XN_EV_WF_CONSTRAINT) \
    X(wfSeverity, XnWfSeverity, XN_EV_WF_SEVERITY) \
    X(zLevelFill, XnZLevelFill, XN_EV_Z_LEVEL_FILL) \
    X(zLevelLink, XnZLevelLink, XN_EV_Z_LEVEL_LINK) \
    X(zLevelRef, XnZLevelRef, XN_EV_Z_LEVEL_REF) \
    X(singularCause, XnSingularCause, XN_EV_SINGULAR_CAUSE) \
    X(removePrecision, XnRemovePrecision, XN_EV_REMOVE_PRECISION) \
    X(simClashSegScope, XnSimClashSegScope, XN_EV_SIM_CLASH_SEG_SCOPE) \
    X(simClashSkip, XnSimClashSkip, XN_EV_SIM_CLASH_SKIP) \
    X(simDisposition, XnSimDisposition, XN_EV_SIM_DISPOSITION) \
    X(simIssueKind, XnSimIssueKind, XN_EV_SIM_ISSUE_KIND) \
    X(simMeasure, XnSimMeasure, XN_EV_SIM_MEASURE) \
    X(simTimeSeg, XnSimTimeSeg, XN_EV_SIM_TIME_SEG) \
    X(archiveClass, XnArchiveClass, XN_EV_ARCHIVE_CLASS) \
    X(archiveOp, XnArchiveOp, XN_EV_ARCHIVE_OP) \
    X(archiveRecord, XnArchiveRecord, XN_EV_ARCHIVE_RECORD) \
    X(clField, XnClField, XN_EV_CL_FIELD) \
    X(clForm, XnClForm, XN_EV_CL_FORM) \
    X(dialectCap, XnDialectCap, XN_EV_DIALECT_CAP) \
    X(dialectWord, XnDialectWord, XN_EV_DIALECT_WORD) \
    X(formatScalar, XnFormatScalar, XN_EV_FORMAT_SCALAR) \
    X(ioFault, XnIoFault, XN_EV_IO_FAULT) \
    X(macroCap, XnMacroCap, XN_EV_MACRO_CAP) \
    X(modalFull, XnModalFull, XN_EV_MODAL_FULL) \
    X(modalReason, XnModalReason, XN_EV_MODAL_REASON) \
    X(ncBlockFlag, XnNcBlockFlag, XN_EV_NC_BLOCK_FLAG) \
    X(ncCheckCode, XnNcCheckCode, XN_EV_NC_CHECK_CODE) \
    X(ncCheckLevel, XnNcCheckLevel, XN_EV_NC_CHECK_LEVEL) \
    X(ncDiffKind, XnNcDiffKind, XN_EV_NC_DIFF_KIND) \
    X(ncOpKind, XnNcOpKind, XN_EV_NC_OP_KIND) \
    X(projectClass, XnProjectClass, XN_EV_PROJECT_CLASS) \
    X(projectParamType, XnProjectParamType, XN_EV_PROJECT_PARAM_TYPE) \
    X(postWcsVerdict, XnPostWcsVerdict, XN_EV_POST_WCS_VERDICT)

#endif /* XN_TESTS_CONTRACT_ENUMREGISTRY_H */
