/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestStrategy.cpp
 *  模块:   tests / Unit（L2 单元层）/ strategy（L6 策略注册表与统一入口）
 *  职责:   对 src/Strategy/Strategy.cpp 的注册表与统一入口做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **注册表是引擎级共享的唯一映射**（`Strategy.cpp` 文件头）：策略键的
 *      不可变性是全局不变量——若注册表按分区存放，同一个键可在两个分区各注册
 *      一次，存档里的策略键便指向两份不同的实现，这正是 `XN_OVERFLOW` 要防的事。
 *
 *      **同名键不覆盖**是本层最要紧的一条：静默覆盖会让已存档的工艺指向错误
 *      的实现，而存档里没有任何版本标记能让调用方察觉。故本文件显式断言
 *      "重复登记 ⇒ XN_OVERFLOW **且**原登记的句柄不变"。
 *
 *      **统一入口只认"登记时声明的布局"**：`opts` 的首字段 `structSize` 必须
 *      等于登记时的 `optsSize`，不等即 `XN_BAD_PARAM`——不做静默重解释。传错
 *      布局若被默许，读到的就是别人的字段，且**不会产生任何错误码**。
 *
 *      **几何未接入时的诚实桩**（`XN_WITH_XK=OFF`）：凡必须做真实几何运算才能
 *      出刀路的族，统一入口一律返回 `XN_NOT_IMPLEMENTED`，**绝不**用假坐标
 *      产出"看起来像刀路"的结果。故本文件断言"11 个族无一能产出刀路，
 *      且失败路径不改写 `*out`"——这正是 AGENTS.md §3.4 诚实桩原则的可执行形式。
 *
 *      **宿主选项块的容量必须容得下该族声明的 `optsSize`**（W41 修订）：
 *      `opts` 是**宿主给的裸块**，族的实现按契约读**自己结构体的字段**
 *      （`structSize == optsSize` 只证明"布局对得上"，不证明"块够大"）。宿主
 *      给的块若小于 `optsSize`，族读字段时就会**跑出块外**——实测（ASan）：
 *      `stack-buffer-overflow READ of size 4` @
 *      `src/Strategy/families/Parallel.cpp:362`（`dirMode`，offset 84，
 *      而宿主块只有 64 字节 ⇒ 越界 20 字节）。无 ASan 时读到的是**栈上残值**
 *      ⇒ 同一输入的返回码随栈内容漂移（P6 确定性被破坏）。
 *      ⇒ 本文件的宿主块按**最大族**定容（`kOptsBufBytes`），并**逐族断言**
 *        `desc.optsSize <= 容量`：新增族变大时**当场**判红，而不是等 ASan 报警。
 *
 *      **非有限浮点入参的契约**（W58 / D-94 第三类浮点入参）：入参方向的结构体
 *      （`XnStratCommon` / `XnSwarfOpts` / `XnTrochoidOpts` / `XnZLevelOpts` /
 *      `XnParamDesc`）的**每一个**浮点字段为 NaN / ±Inf ⇒ `XN_BAD_PARAM`，且
 *      **失败时出参逐字节未改写**（哨兵同时查"指针变量"与"被指内存"两处）。
 *      **出参方向**（`Xn*_DefaultOpts` / `XnStratCommon_Default` 这类默认值
 *      填充器）**不做**非有限拒绝——它们没有入参可校验。
 *      机理：NaN 与任何值比较**恒为 false** ⇒ 穿过所有 `> tol` 类判据 ⇒
 *      **判据静默失效**（不是"值不准"）；`+Inf` 穿得过 `!(x > 0.0)` 这类判据。
 *
 *      **族入口自己的守卫**（W60 / D-94 第三类浮点入参）：统一入口
 *      `XnStrategy_Run` 在分派前已审过一遍通用参数（`Strategy.cpp` 的
 *      `sValidateCommon`）⇒ **只有直调族入口**才能证明"族入口自己的守卫"生效。
 *      本文件为此直接声明八个族（HSM / Contour / Flowline / Parallel / Pocket /
 *      Rest / Spiral / MultiAxis）的**导出 C 符号**——它们**不在公共头里**
 *      （公共头只给族特有侧的数据与缺省）⇒ 本文件的声明是**测试专用**的外部
 *      声明，**不构成公共 API 承诺**，也不改变公共头的 ABI 契约。
 *
 *      **族锚点表的容量契约**（W279 / W275 复现的栈缓冲区越界写）：族锚点表是
 *      **构建期生成**的内部符号（核心与族实现之间的接线），**不在公共头里**
 *      ⇒ 本文件以**测试专用**的外部声明直接调用它。W275 实测（ASan）：族数
 *      ≥ 65 时，W260 的旧写法（表函数**无条件写全部项** ＋ 调用方**先写后判
 *      容量**）会把 65 项写进核心那 64 项的栈数组 ⇒ **栈缓冲区越界写**。
 *      本文件把两条契约变成**可执行判据**（见用例内的 W279 段）：① 写入量
 *      **≤ 容量**（容量外的槽逐槽未改写）；② 返回值是**真实项数**（**不是**
 *      被截断后的数）⇒ 调用方才能在**使用前**判超容量并**显式失败**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Handle.h、
 *           XN/Core/Mem.h、XN/Core/Status.h、XN/Core/Store.h、XN/Core/Thread.h、
 *           XN/Strategy/ 下的 11 个族契约头 + 注册表 + 通用参数
 *  导出:   用例 Unit.StrategyRegistryAllFamilies /
 *          Unit.StrategyDuplicateRegister / Unit.StrategyRunLayoutGuard
 *  不变量: 11 个内建策略键全部可查；同名键不覆盖；失败路径不改写 `*out`；
 *          非有限浮点入参一律 XN_BAD_PARAM；**注册表持有族自己的键对象**
 *          （键串单源，无第二份真相）；**族锚点表只写 min(项数, 容量) 项**
 *          且返回**真实项数**（写入量恒 ≤ 缓冲容量 ⇒ 越界写不可能）；
 *          **级别 2 采样探测的调用契约**（探测点 = `k * stride`、按索引升序、
 *          首个未通过即停、空回调不探测）与**非有限守卫**（失败期出参逐字节
 *          未改写）
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev9  W300②：**并入既有用例**（不新增 `XN_TEST` 名）：级别 2
 *                    采样探测的**回调型新入口** `XnMultiAxis_ProbeSample`（07 篇
 *                    §17 D-08；台账 23 篇 ③）——① **调用契约**（探测点取法
 *                    `k * stride`、升序、次数、"首个未通过即停"）写成**可执行
 *                    断言**（回调替身记录调用序列）；② **非有限守卫**：宿主写出的
 *                    非有限值（被探测刀位的 6 个分量 × NaN/±Inf）与**回调写坏
 *                    它拿到的刀位** ⇒ `XN_BAD_PARAM` ＋ **出参哨兵逐字节未改写**；
 *                    ③ **空回调** ⇒ 不探测（不判红）；④ **布局自证**与空指针
 *                    守卫；⑤ 族 opts 字节数**仍是改前的 88 字节**（注入点**不在**
 *                    族 opts 的可执行证据）。
 *      2026-10-23  rev8  W279：**族锚点表的容量契约**（**并入既有用例**，不新增
 *                    `XN_TEST` 名）：以**小容量**直调族锚点表（内部符号，测试专用
 *                    声明）⇒ ① 容量外的槽**逐槽未改写**（写入量 ≤ 容量）、
 *                    ② 返回值仍是**真实项数**（不截断）⇒ W275 复现的**栈缓冲区
 *                    越界写**被钉成可执行判据（回退即红，且**不靠崩溃暴露**）。
 *      2026-10-22  rev7  W200（D-210 ④ / D005×11）：**并入既有用例**（零新增
 *                    `XN_TEST` 名）三条新判据——
 *                    ① **键串单源**（指针同一）：注册表持有的键/参数表/族/选项
 *                       大小/版本必须**就是族描述符的那几个对象** ⇒ 把"核心不
 *                       复制键串"从注释变成可执行判据（防"核心引族头取宏"回潮）；
 *                    ② **键 → 族实现绑定**：统一入口 + 本族默认选项 ⇒ 必须返回
 *                       本族的返回码（三种码互不相同 ⇒ 分派错位/未分派必判红）；
 *                    ③ **分区路径 + 注册顺序**：建分区并绑定，把此前**从未被
 *                       执行**的 `sEnsurePartitionBuiltins`（按键反查引擎级槽位）
 *                       点亮，并钉死 11 个策略实体的**注册顺序**。
 *      2026-10-20  rev6  W73：四个族的**枚举字段**越界值注入（**并入既有用例**，
 *                    不新增用例名）：用 `memcpy` **按位**注入 99（**不写 `= 99`**
 *                    ——那是第二处 UB）⇒ 读枚举判越界的守卫自身不再触发 UB
 *                    （D-109 ③）⇒ 既有错误码 `XN_BAD_PARAM` + 不崩 + 出参哨兵
 *                    未改写（D-102 ①：判据与错误码**一律不动**）。
 *      2026-10-20  rev5  W63：后四族（Pocket / Rest / Spiral / MultiAxis）的
 *                    **族入口**通用参数校验（**并入既有用例**，不新增用例名）：
 *                    **直调族入口**的通用参数 NaN / ±Inf 矩阵（3 字段 × 3 坏值
 *                    × 4 族 = 36 组）⇒ XN_BAD_PARAM + 出参哨兵未改写；既有
 *                    "非正"那支错误码**不变**；`safeZ` 负值（缺省 −1.0）仍合法。
 *      2026-10-20  rev4  W60：四个族（HSM / Contour / Flowline / Parallel）的
 *                    **族入口**通用参数校验（**并入既有用例**，不新增用例名）：
 *                    **直调族入口**的通用参数 NaN / ±Inf 矩阵（3 字段 × 3 坏值
 *                    × 4 族 = 36 组）⇒ XN_BAD_PARAM + 出参哨兵未改写；既有
 *                    "非正"那支错误码**不变**；HSM 的 `rc` 分流与 `stepDown`
 *                    非有限拒绝。
 *      2026-10-20  rev3  W58：非有限浮点入参的契约（**并入既有用例**，不新增
 *                    用例名）：通用参数 / 三个族选项 / 参数表边界的 NaN 与
 *                    ±Inf 矩阵 ⇒ XN_BAD_PARAM + 出参哨兵未改写；参数表边界的
 *                    登记时拒绝；摆动半径"非有限 vs 摆幅非法"的分流。
 *      2026-10-20  rev1  初版（W27 测试组：L6 策略注册表与统一入口的行为断言）
 *      2026-10-20  rev2  W41：修**宿主选项块欠容量**导致的栈越界读
 *                    （`optsBuf` 64 → 128 字节 + 逐族断言 `optsSize <= 容量`）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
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

#include <limits>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

// ── 族生成入口（族内实现文件的**导出 C 符号**；**未列入公共头**）────────────────
// @note **为何在测试里直接声明它们**：族入口是**导出的 C 符号**，可被直接链接
//       调用（D-103 的族入口审计口径）；统一入口 `XnStrategy_Run` 在分派前已
//       审过一遍通用参数（`Strategy.cpp` 的 `sValidateCommon`）⇒ **只有直调
//       族入口**才能证明"族入口自己的守卫"是否生效。
// @note ⚠️ 这些符号**不在公共头里**（公共头只给族特有侧的数据与缺省，见
//       `Strategy.h` 说明段）⇒ 本文件的声明是**测试专用**的外部声明，
//       **不构成公共 API 承诺**，也不改变公共头的 ABI 契约。
extern "C" XnStatus XnHsm_Generate(const void* opts, const XnStratCommon* common,
                                   XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnContour_Generate(const void* opts, const XnStratCommon* common,
                                       XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnFlowline_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnParallelStrat_Generate(const void* opts, const XnStratCommon* common,
                                             XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnPocket_Generate(const void* opts, const XnStratCommon* common,
                                      XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnRest_Generate(const void* opts, const XnStratCommon* common,
                                    XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnSpiral_Generate(const void* opts, const XnStratCommon* common,
                                       XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnMultiAxis_Generate(const void* opts, const XnStratCommon* common,
                                          XnHandle op, XnArena* arena, XnToolpath** out);

// ── 族描述符提供者（族实现导出的 C 符号；**未列入公共头**）────────────────────
// @note **为何在测试里直接声明它们**：族描述符是**导出的 C 符号**（注册表经
//       `desc()` 函数指针调用它们），可被直接链接调用；公共头只给族特有侧的
//       数据与缺省，**不含**族入口/描述符 ⇒ 本文件的声明是**测试专用**的外部
//       声明，**不构成公共 API 承诺**，也不改变公共头的 ABI 契约
//       （同本文件对 `*_Generate` 的既有做法，见上）。
// @note **W200 的用途**：断言"注册表持有的键串就是族自己的那个键对象"
//       （指针同一）⇒ 把"键串单源"从注释变成**可执行**的判据。
extern "C" const XnStrategyDesc* XnZLevel_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnParallelStrat_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnPocket_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnTrochoid_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnSwarf_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnSpiral_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnContour_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnFlowline_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnRest_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnMultiAxis_StrategyDesc(void);
extern "C" const XnStrategyDesc* XnHsm_StrategyDesc(void);

// ── 族锚点表（**构建期生成**的内部符号；**未列入公共头**）────────────────────
// @note **为何在测试里直接声明它**：族锚点表是核心与族实现之间的**内部接线**
//       （构建期生成的族清单），**不在公共头里** ⇒ 本文件的声明是**测试专用**的
//       外部声明，**不构成公共 API 承诺**，也不改变公共头的 ABI 契约
//       （同本文件对 `*_Generate` / `*_StrategyDesc` 的既有做法，见上）。
// @note **为什么要直接测它**：W275 实测（ASan）——族数 ≥ 65 时，族锚点表会把
//       65 项写进核心那 64 项的栈数组 ⇒ **栈缓冲区越界写**。根因是"表函数**没有
//       容量形参** ＋ 调用方**先写后判容量**"。本文件以**小容量**直接调用表
//       函数，把"写入量 ≤ 容量"与"返回真实项数"两条契约变成**可执行判据**。
typedef XnStatus (*XnStratFamilyAnchor)(void);
extern "C" int32_t XnStratFamilyTable(XnStratFamilyAnchor* out, int32_t cap);

namespace {

/// 一条内建策略的登记事实：键 / 族 / 族描述符提供者 / 默认选项填充器 /
/// 统一入口的**预期**返回码。
///
/// @note **W200 扩列**：前三列是既有事实；后三列是本波新增的**可执行判据**
///       所需（族描述符提供者 ＝ 族实现导出的 C 符号；默认选项填充器 ＝ 族特有
///       缺省填充器；预期返回码 ＝ 该族在统一入口上的**实测**返回码，见下）。
struct XnStratRow
{
    const char*   key;    ///< 策略键（与族契约头一致）
    XnStratFamily family; ///< 族归属（与族契约头一致）
    const XnStrategyDesc* (*desc)(void);  ///< 族描述符提供者（族实现导出的 C 符号）
    void (*fillOpts)(void*);              ///< 族默认选项填充器（测试专用适配层）
    XnStatus      runStatus;              ///< 统一入口的**预期**返回码（见下）
};

/// 族默认选项填充器的**统一适配**（各族签名不同：族特有选项结构体指针）。
/// @note 适配层放在测试里（**不**改公共头的 `*_DefaultOpts` 签名 ⇒ 零 ABI）。
void FillZLevelOpts(void* p) { XnZLevel_DefaultOpts(static_cast<XnZLevelOpts*>(p)); }
void FillParallelOpts(void* p) { XnParallelStrat_DefaultOpts(static_cast<XnParallelStratOpts*>(p)); }
void FillPocketOpts(void* p) { XnPocket_DefaultOpts(static_cast<XnPocketOpts*>(p)); }
void FillTrochoidOpts(void* p) { XnTrochoid_DefaultOpts(static_cast<XnTrochoidOpts*>(p)); }
void FillSwarfOpts(void* p) { XnSwarf_DefaultOpts(static_cast<XnSwarfOpts*>(p)); }
void FillSpiralOpts(void* p) { XnSpiral_DefaultOpts(static_cast<XnSpiralOpts*>(p)); }
void FillContourOpts(void* p) { XnContour_DefaultOpts(static_cast<XnContourOpts*>(p)); }
void FillFlowlineOpts(void* p) { XnFlowline_DefaultOpts(static_cast<XnFlowlineOpts*>(p)); }
void FillRestOpts(void* p) { XnRest_DefaultOpts(static_cast<XnRestOpts*>(p)); }
void FillMultiAxisOpts(void* p) { XnMultiAxis_DefaultOpts(static_cast<XnMultiAxisOpts*>(p)); }
void FillHsmOpts(void* p) { XnHsm_DefaultOpts(static_cast<XnHsmOpts*>(p)); }

/// 11 个内建族（与 `src/Strategy/Strategy.cpp` 的 `s_impls` 一一对应）。
///
/// @note **`runStatus` 的口径**（W200 新增，逐族说明，避免"钉了个随手值"）：
///   - 九个几何族：几何内核未接入（`XN_WITH_XK=OFF`）⇒ 族入口**诚实桩**
///     ⇒ `XN_NOT_IMPLEMENTED`（**不是** `XN_BAD_PARAM`：族的参数自证已过）。
///   - `Parallel`：`XnParallelStrat_CheckPre` 判"自动取向要求残料模型可用"
///     而本次无残料 ⇒ `XN_BAD_PARAM`（缺省 `dirMode = XN_PARALLEL_DIR_AUTO`）。
///   - `Rest`：`XnRest_CheckPre` 判"残料模型缺失" ⇒ `XN_STRAT_FAULT`
///     （不按名义余量清根）。
///   ⇒ 三种码**互不相同** ⇒ 统一入口若分派到**别的**族（或根本没分派出去），
///     返回码必然对不上 ⇒ 本列因此**能判红**"键 → 族实现绑定"被改坏的情形。
const XnStratRow kBuiltins[] = {
    { XN_STRAT_KEY_ZLEVEL,    XN_STRAT_FAMILY_ZLEVEL,    &XnZLevel_StrategyDesc,
      &FillZLevelOpts,    XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_PARALLEL,  XN_STRAT_FAMILY_PARALLEL,  &XnParallelStrat_StrategyDesc,
      &FillParallelOpts,  XN_BAD_PARAM },
    { XN_STRAT_KEY_POCKET,    XN_STRAT_FAMILY_POCKET,    &XnPocket_StrategyDesc,
      &FillPocketOpts,    XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_TROCHOID,  XN_STRAT_FAMILY_TROCHOID,  &XnTrochoid_StrategyDesc,
      &FillTrochoidOpts,  XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_SWARF,     XN_STRAT_FAMILY_SWARF,     &XnSwarf_StrategyDesc,
      &FillSwarfOpts,     XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_SPIRAL,    XN_STRAT_FAMILY_SPIRAL,    &XnSpiral_StrategyDesc,
      &FillSpiralOpts,    XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_CONTOUR,   XN_STRAT_FAMILY_CONTOUR,   &XnContour_StrategyDesc,
      &FillContourOpts,   XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_FLOWLINE,  XN_STRAT_FAMILY_FLOWLINE,  &XnFlowline_StrategyDesc,
      &FillFlowlineOpts,  XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_REST,      XN_STRAT_FAMILY_REST,      &XnRest_StrategyDesc,
      &FillRestOpts,      XN_STRAT_FAULT },
    { XN_STRAT_KEY_MULTIAXIS, XN_STRAT_FAMILY_MULTIAXIS, &XnMultiAxis_StrategyDesc,
      &FillMultiAxisOpts, XN_NOT_IMPLEMENTED },
    { XN_STRAT_KEY_HSM,       XN_STRAT_FAMILY_HSM,       &XnHsm_StrategyDesc,
      &FillHsmOpts,       XN_NOT_IMPLEMENTED },
};

/// 内建族条数（冻结事实：11 族）。
constexpr long long kBuiltinCount =
    static_cast<long long>(sizeof(kBuiltins) / sizeof(kBuiltins[0]));

/// 哨兵句柄：用于证明失败路径**不改写**调用方出参。
constexpr XnHandle kHandleSentinel = static_cast<XnHandle>(-1);

/// 哨兵锚点（**不是族**）：只作"容量外的槽是否被改写"的比对基准。
///
/// @note 用它的**地址**给槽位做初值 ⇒ 表函数一旦越界写入，槽里就不再是它 ⇒
///       "容量外逐槽未改写"这条断言即可判红（**不靠崩溃暴露** ⇒ 回退时的失败
///       是**确定性**的红，且失败信息直接指出被改写的槽号）。
XnStatus FamilyTableCanary(void) { return XN_STRAT_FAULT; }

/// 宿主选项块（`opts`）的**容量下界**（字节）。
///
/// 族的实现按契约读**自己结构体**的字段：`structSize == optsSize` 只证明"**布局**对
/// 得上"，**不证明"块够大"**——宿主给的块若小于该族的 `optsSize`，族读字段时就会
/// **跑出块外**。ASan 实测：`stack-buffer-overflow READ of size 4` @
/// `src/Strategy/families/Parallel.cpp:362`（读 `dirMode`，offset 84，而宿主块只有
/// 64 字节 ⇒ 越界 20 字节）。**无 ASan 时读到的是栈上残值** ⇒ 同一输入的返回码随栈
/// 内容漂移（P6 确定性被破坏）。
///
/// 取 128 字节：11 个族当前最大 `optsSize` = 96（`XnParallelStratOpts`），留 32 字节
/// 余量；**新增族变大时由逐族断言当场判红**，而不是等 ASan 偶然抓到。
constexpr int32_t kOptsBufBytes = 128;

/// 构造一个"结构上有效"的句柄（`XnHandle_Valid` 只做结构检查，不查实体表）。
/// @note `XnStrategy_Run` 在分派前只校验 `op` 的**结构**有效性，不解引用它
///       （几何未接入 ⇒ 族实现不解引用 op），故此合成句柄足够。
XnHandle MakeStructurallyValidHandle()
{
    return XN_MAKE_HANDLE(0, 1, 1);
}

/// 判定状态码是否是**已登记的真实错误码**。
/// @note 用 L0 的查表入口 `XnStatus_Text` 反查：未登记码返回哨兵串
///       `XN_UNKNOWN`。故本判据等价于"这个码在错误码表里查得到"。
///       之所以用"是否登记"而不是"属于哪一段的白名单"：族可能因**参数校验**
///       （BAD_PARAM）、**前置条件**（STRAT_FAULT）、**数学判据**
///       （MATH_SELF_INTERSECT / MATH_DEGENERATE）、**工艺判据**
///       （STRAT_EMPTY_REGION / UNREACHABLE / TOL_NOT_MET / GOUGE_PREDICT）、
///       **容量**（OVERFLOW）或**诚实桩**（NOT_IMPLEMENTED）失败——白名单会随
///       新族新判据不断扩张而脆断；"必须已登记"才是稳定且有意义的约束
///       （未登记码在日志里静默消失，是 `Status.cpp` 文件头所述的失败模式）。
bool IsRegisteredStatus(XnStatus st)
{
    return strcmp(XnStatus_Text(st), "XN_UNKNOWN") != 0;
}

// ── W58：非有限浮点入参的契约（D-94 第三类浮点入参） ─────────────────────────
//
//  **入参方向 vs 出参方向**：本文件断言的全部是**入参方向**的结构体
//  （`XnStratCommon` / `XnSwarfOpts` / `XnTrochoidOpts` / `XnZLevelOpts` /
//  `XnParamDesc`）⇒ 其浮点字段为 NaN/±Inf 时必须 `XN_BAD_PARAM`。
//  **出参方向**（`XnStratCommon_Default` / `Xn*_DefaultOpts` 这类默认值填充器）
//  **不**做非有限拒绝——它们没有入参可校验。

/// 坏值全集：NaN / +Inf / −Inf（**不抽样**：D-88 的"探针优先于读码"口径）。
struct BadValue
{
    const char* name;  ///< 坏值名（诊断用）
    double      v;     ///< 坏值
};

const BadValue kBadValues[3] = {
    { "NaN",  std::numeric_limits<double>::quiet_NaN() },
    { "+Inf", HUGE_VAL },
    { "-Inf", -HUGE_VAL },
};

/// 出参哨兵：64 字节全 0x5A ＋ 一个指向它的 `XnToolpath*`。
/// @note 失败路径必须**两处都不动**：指针变量本身（实现可能改写 `*out`）与
///       被指内存（实现可能写穿）。只查其一 ⇒ 半个哨兵，判据不完整。
struct ToolpathSentinel
{
    unsigned char buf[64];  ///< 被指内存（哨兵填充）
    XnToolpath*  out;       ///< 出参指针（哨兵填充）
};

/// 铺哨兵。
void SentinelInit(ToolpathSentinel* s)
{
    memset(s->buf, 0x5A, sizeof(s->buf));
    s->out = reinterpret_cast<XnToolpath*>(s->buf);
}

/// 哨兵是否**逐字节未改写**。
bool SentinelIntact(ToolpathSentinel* s)
{
    if (s->out != reinterpret_cast<XnToolpath*>(s->buf)) {
        return false;
    }
    for (size_t i = 0; i < sizeof(s->buf); ++i) {
        if (s->buf[i] != 0x5A) {
            return false;
        }
    }
    return true;
}

// ── W300②：级别 2 采样探测（07 篇 §17 D-08；台账 23 篇 ③）的**测试替身** ───────
//
//  **为什么必须有 spy**：本单的契约面是"回调被调了几次、按什么顺序、拿到的是
//  哪个刀位"——这些**只有回调侧看得见** ⇒ 必须做成**可执行断言**，不能只写在
//  注释里（注释不是判据）。
//
//  **替身怎么知道自己是第几次被调**：宿主把刀位索引编在 `tip.x` 里（引擎**原样
//  传递**、不解释）⇒ 替身据此还原索引 ⇒ 顺序与取法都能断言。

/// 探测回调的**替身状态**（宿主侧）。
struct ProbeSpy
{
    int32_t  nCalls;      ///< 被调用次数
    int32_t  idx[64];     ///< 每次调用对应的刀位索引（按调用顺序）
    int32_t  failAt;      ///< 第几次调用起返回"未通过"（-1 = 全部通过）
    XnStatus failStatus;  ///< "未通过"时返回的码
    int32_t  corruptAt;   ///< 第几次调用起把 NaN 写进 axis.z（-1 = 不写）
    void*    seenUser;    ///< 收到的 `user`（引擎须原样回传）
};

/// 探测回调替身：记录调用序列，并按剧本作答。
extern "C" XnStatus ProbeSpyCallback(void* user, const XnVec3* tip, const XnAxis* axis)
{
    ProbeSpy* spy = static_cast<ProbeSpy*>(user);
    const int32_t idx = (tip != nullptr) ? static_cast<int32_t>(tip->x) : -1;
    if (spy->nCalls < static_cast<int32_t>(sizeof(spy->idx) / sizeof(spy->idx[0]))) {
        spy->idx[spy->nCalls] = idx;
    }
    spy->seenUser = user;
    ++spy->nCalls;
    if (spy->corruptAt > 0 && spy->nCalls == spy->corruptAt && axis != nullptr) {
        /* 模拟"宿主在回调里写坏了它拿到的刀位"——宿主写出的数据对引擎是**入
           方向** ⇒ 引擎必须逐字段复查并判红（`XN_BAD_PARAM`）。 */
        const_cast<XnAxis*>(axis)->z = std::numeric_limits<double>::quiet_NaN();
    }
    if (spy->failAt > 0 && spy->nCalls == spy->failAt) {
        return spy->failStatus;
    }
    return XN_OK;
}

/// 探测结果的**出参哨兵**：整块填 0x5A，但 `structSize` 由调用方预置（布局
/// 自证要用它）⇒ 哨兵覆盖**载荷三字段**；`structSize` 另做"未被改写"断言。
void ProbeSentinelInit(XnMultiAxisProbeResult* r)
{
    memset(r, 0x5A, sizeof(*r));
    r->structSize = static_cast<int32_t>(sizeof(XnMultiAxisProbeResult));
}

/// 哨兵是否**逐字节未改写**（载荷三字段仍是 0x5A，且 `structSize` 未被改写）。
bool ProbeSentinelIntact(const XnMultiAxisProbeResult* r)
{
    if (r->structSize != static_cast<int32_t>(sizeof(XnMultiAxisProbeResult))) {
        return false;
    }
    const unsigned char* b = reinterpret_cast<const unsigned char*>(r);
    const size_t off = offsetof(XnMultiAxisProbeResult, structSize) + sizeof(r->structSize);
    for (size_t i = off; i < sizeof(*r); ++i) {
        if (b[i] != 0x5A) {
            return false;
        }
    }
    return true;
}

/// 通用参数（`XnStratCommon`）的**非有限矩阵**：逐字段 × 逐坏值。
/// @param opts 该族的**合法**选项块（族自身要能通过校验，才能证明失败是
///             "通用参数坏了"造成的，而不是"族选项坏了"）。
void CheckCommonNonFinite(XnArena* arena, XnHandle op, XnHandle strat, const void* opts)
{
    struct FieldRef
    {
        const char*              name;
        double XnStratCommon::*   p;
    };
    const FieldRef fields[] = {
        { "chordTol", &XnStratCommon::chordTol },
        { "stepover", &XnStratCommon::stepover },
        { "safeZ",    &XnStratCommon::safeZ },
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f) {
        for (int b = 0; b < 3; ++b) {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            c.*(fields[f].p) = kBadValues[b].v;
            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = XnStrategy_Run(0, strat, op, &c, opts, arena, nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }
}

/// 等高铣选项（`XnZLevelOpts`，6 个 double）的**非有限矩阵**。
void CheckZLevelOptsNonFinite(XnArena* arena, XnHandle op, XnHandle strat,
                                const XnStratCommon* common)
{
    XnZLevelOpts base;
    XnZLevel_DefaultOpts(&base);
    struct FieldRef
    {
        const char*            name;
        double XnZLevelOpts::*  p;
    };
    const FieldRef fields[] = {
        { "stepDown", &XnZLevelOpts::stepDown }, { "stepOver", &XnZLevelOpts::stepOver },
        { "cutAngle", &XnZLevelOpts::cutAngle }, { "rampAngle", &XnZLevelOpts::rampAngle },
        { "helixDiaFactor", &XnZLevelOpts::helixDiaFactor },
        { "steepAngle", &XnZLevelOpts::steepAngle },
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f) {
        for (int b = 0; b < 3; ++b) {
            XnZLevelOpts o = base;
            o.*(fields[f].p) = kBadValues[b].v;
            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = XnStrategy_Run(0, strat, op, common, &o, arena,
                                               nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }
}

/// 侧铣选项（`XnSwarfOpts`，4 个 double）的**非有限矩阵**。
void CheckSwarfOptsNonFinite(XnArena* arena, XnHandle op, XnHandle strat,
                              const XnStratCommon* common)
{
    XnSwarfOpts base;
    XnSwarf_DefaultOpts(&base);
    struct FieldRef
    {
        const char*          name;
        double XnSwarfOpts::*  p;
    };
    const FieldRef fields[] = {
        { "leadAngle", &XnSwarfOpts::leadAngle }, { "trailAngle", &XnSwarfOpts::trailAngle },
        { "offset", &XnSwarfOpts::offset }, { "resThk", &XnSwarfOpts::resThk },
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f) {
        for (int b = 0; b < 3; ++b) {
            XnSwarfOpts o = base;
            o.*(fields[f].p) = kBadValues[b].v;
            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = XnStrategy_Run(0, strat, op, common, &o, arena,
                                               nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }
}

/// 摆线选项（`XnTrochoidOpts`，8 个 double）的**非有限矩阵**。
void CheckTrochoidOptsNonFinite(XnArena* arena, XnHandle op, XnHandle strat,
                                const XnStratCommon* common)
{
    XnTrochoidOpts base;
    XnTrochoid_DefaultOpts(&base);
    struct FieldRef
    {
        const char*             name;
        double XnTrochoidOpts::*  p;
    };
    const FieldRef fields[] = {
        { "rc", &XnTrochoidOpts::rc }, { "apRad", &XnTrochoidOpts::apRad },
        { "apRatio", &XnTrochoidOpts::apRatio }, { "arcMinDeg", &XnTrochoidOpts::arcMinDeg },
        { "arcMaxDeg", &XnTrochoidOpts::arcMaxDeg },
        { "axisTiltDeg", &XnTrochoidOpts::axisTiltDeg }, { "fz", &XnTrochoidOpts::fz },
        { "stepDown", &XnTrochoidOpts::stepDown },
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f) {
        for (int b = 0; b < 3; ++b) {
            XnTrochoidOpts o = base;
            o.*(fields[f].p) = kBadValues[b].v;
            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = XnStrategy_Run(0, strat, op, common, &o, arena,
                                               nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }
}

/// 族生成入口的函数类型（四个族的族入口同签名）。
typedef XnStatus (*FamilyGenerate)(const void* opts, const XnStratCommon* common,
                                   XnHandle op, XnArena* arena, XnToolpath** out);

/// 族入口的**通用参数非有限矩阵**（W60 / D-94 第三类浮点入参）：逐字段 × 逐坏值。
/// @param gen  族生成入口（**直调** ⇒ 绕开统一入口自己那遍校验 ⇒ 验的是
///              **族入口自己的守卫**）。
/// @param opts 该族的**合法**选项块（族自身要能通过校验 ⇒ 失败只可能由
///              "通用参数坏了"造成，而不是"族选项坏了"）。
/// @note `safeZ` 的**负值合法**（负值 = 取毛坯顶面）⇒ 只拒**非有限**、不拒负值。
void CheckFamilyCommonNonFinite(FamilyGenerate gen, const void* opts)
{
    struct FieldRef
    {
        const char*            name;
        double XnStratCommon::* p;
    };
    const FieldRef fields[] = {
        { "chordTol", &XnStratCommon::chordTol },
        { "stepover", &XnStratCommon::stepover },
        { "safeZ",    &XnStratCommon::safeZ },
    };
    for (size_t f = 0; f < sizeof(fields) / sizeof(fields[0]); ++f) {
        for (int b = 0; b < 3; ++b) {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            c.*(fields[f].p) = kBadValues[b].v;
            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = gen(opts, &c, XN_HANDLE_NULL, nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }
}

/// 族入口的**既有"非正"那支**：判据与错误码**一字不改**（D-102）⇒ 有限但非正
/// 的 `chordTol` / `stepover` / `passes` 仍报**同一个**错误码（`XN_BAD_PARAM`）。
/// @note 这条断言是"**加强不是放松**"的护栏：新增的非有限拒绝不得顺手把既有
///       判据的错误码改成别的。
void CheckFamilyCommonNonPositive(FamilyGenerate gen, const void* opts)
{
    struct Case
    {
        const char* name;
        double      chordTol;
        double      stepover;
        int32_t     passes;
    };
    const Case cases[] = {
        { "chordTol=0",  0.0,   1.0, 1 },
        { "chordTol<0", -0.01,  1.0, 1 },
        { "stepover=0",  0.02,  0.0, 1 },
        { "stepover<0",  0.02, -0.01, 1 },
        { "passes=0",    0.02,  1.0, 0 },
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        XnStratCommon c;
        XN_CHECK_STATUS(XnStratCommon_Default(&c));
        c.chordTol = cases[i].chordTol;
        c.stepover = cases[i].stepover;
        c.passes = cases[i].passes;
        ToolpathSentinel s;
        SentinelInit(&s);
        const XnStatus st = gen(opts, &c, XN_HANDLE_NULL, nullptr, &s.out);
        XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
        XN_CHECK_TRUE(SentinelIntact(&s));
    }
}

// ── W73：枚举字段的**越界值注入**（D-109 ③：读枚举判越界即 UB）────────────────
//
// 公共头把**宿主可写**的枚举值放在结构体字段里（`XnPocketOpts.fillMode` 等）。
// 引擎读该字段时编译器假定取值**必在枚举域内** ⇒ 宿主塞进来的越界值**一读即
// UB**（UBSan：`load of value 99, which is not a valid value for type
// 'XnPocketFill'`）⇒ "先读再判"的守卫**自身**成了缺陷。
//
// **注入手法**：`memcpy` **按位**写字段的字节，**不写 `= 99`**——把越界的整数转成
// 枚举**本身就是第二处 UB** ⇒ 那样注入会让**测试自己**先崩，证明不了引擎的缺陷。
//
// **判据**（D-102 ①：既有守卫的判据与错误码**一律不动**）：越界值 ⇒ 既有错误码
// `XN_BAD_PARAM` + **不崩** + **出参哨兵未改写**。
//
// @note 注入的 99 落在**所有**相关枚举的值域之外（各族的枚举值域都是 0..6 的
//       小整数）⇒ 必然触发越界。
XnStatus CallWithBadEnumField(const void* legalOpts, size_t optsBytes, size_t fieldOffset,
                              FamilyGenerate gen, const XnStratCommon* common,
                              ToolpathSentinel* s)
{
    alignas(8) unsigned char buf[kOptsBufBytes];
    memset(buf, 0, sizeof(buf));
    memcpy(buf, legalOpts, optsBytes);
    const int32_t bad = 99;                                  // 越界值（不在任何枚举值域内）
    memcpy(buf + fieldOffset, &bad, sizeof(bad));            // **按位**注入
    SentinelInit(s);
    return gen(buf, common, XN_HANDLE_NULL, nullptr, &s->out);
}

} // namespace

// ── 注册表：11 族全部接线，且键 / 族 / 参数表三者自洽 ─────────────────────
XN_TEST(Unit, StrategyRegistryAllFamilies)
{
    XN_CHECK_EQ(kBuiltinCount, 11);

    for (long long i = 0; i < kBuiltinCount; ++i) {
        XnHandle h = XN_HANDLE_NULL;

        /* 按键可查。防的回归：某个族忘了登记 ⇒ 上层按名创建时才发现。 */
        XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));
        XN_CHECK_TRUE(XnHandle_Valid(h) != 0);

        /* 描述符自洽：键与族必须与族契约头一致。
         * 防的回归：注册表里的族归属与族自身的描述不符 ⇒ 分派到错误的族实现
         * （`Strategy.cpp` 的 `impl->family != d.family` 判据能挡住，但那是运行期
         * 才发现；此处是创建期的静态一致性）。 */
        XnStrategyDesc desc;
        memset(&desc, 0, sizeof(desc));
        XN_CHECK_STATUS(XnStrategy_AskDesc(h, &desc));
        XN_CHECK_EQ(strcmp(desc.key, kBuiltins[i].key), 0);
        XN_CHECK_EQ(static_cast<long long>(desc.family),
                    static_cast<long long>(kBuiltins[i].family));
        XN_CHECK_TRUE(desc.optsSize > 0);
        XN_CHECK_TRUE(desc.version > 0);

        /* ── W200（D-210 ④ / D005×11）：**键串单源**——注册表持有的必须是
         * **族自己的那个键对象**（**指针同一**），不是一个内容相同的副本。
         *
         * 防的回归：注册表把键串**复制**一份（族头宏或字面量）⇒ 键串双源 ⇒
         * 键改名要改两处 ⇒ 漏改即"注册表与族实现各说各话"，且**运行期才**发现
         * （编译期对字符串相等零告警）。更根本的是：核心要拿到键串就得静态
         * include 族头 ⇒ **核心依赖 Component**（21 篇 §5 第 3 条明文禁止，
         * G4 门禁 D005 判红 11 项）。
         *
         * @note **指针同一**（而非仅内容相等）是本条的全部判据：内容相等只证明
         *       "没写错字"，证不了"没有第二份真相"。本条因此把"键串单源"从
         *       注释变成了**可执行**的约束。
         * @note 描述符的其余字段同样逐项比对：注册表登记的必须是**族描述符本身**
         *       （键 / 族 / 参数表 / 选项大小 / 版本五项同源），而不是"族描述符
         *       加上一份核心侧的改写"。 */
        const XnStrategyDesc* familyDesc = kBuiltins[i].desc();
        XN_CHECK_TRUE(familyDesc != nullptr);
        XN_CHECK_TRUE(desc.key == familyDesc->key);
        XN_CHECK_TRUE(desc.params == familyDesc->params);
        XN_CHECK_EQ(static_cast<long long>(desc.family),
                    static_cast<long long>(familyDesc->family));
        XN_CHECK_EQ(static_cast<long long>(desc.optsSize),
                    static_cast<long long>(familyDesc->optsSize));
        XN_CHECK_EQ(static_cast<long long>(desc.version),
                    static_cast<long long>(familyDesc->version));

        /* 参数表：条数为正、选项大小与描述符一致、表以 name == NULL 结尾。
         * 防的回归：参数表少一个 NULL 终止项 ⇒ 读表时越界。 */
        const XnParamDesc* params = nullptr;
        int32_t nParams = 0;
        int32_t optsSize = 0;
        XN_CHECK_STATUS(XnStrategy_AskParams(h, &params, &nParams, &optsSize));
        XN_CHECK_TRUE(params != nullptr);
        XN_CHECK_TRUE(nParams > 0);
        XN_CHECK_EQ(optsSize, desc.optsSize);

        /* 每个参数的 offset 必须落在宿主选项结构体范围内
         * （否则模板/批处理的参数绑定会写到结构体之外）。 */
        for (int32_t k = 0; k < nParams; ++k) {
            XN_CHECK_TRUE(params[k].name != nullptr);
            XN_CHECK_TRUE(params[k].offset >= 0);
            XN_CHECK_TRUE(params[k].offset < optsSize);
            /* 参数表的三个 double（边界与默认值）**必须有限**（W58 / D-94）。
             * 边界是**判据的两端**（下游 `src/Plan/Batch.cpp` 的越界判据写作
             * `minVal <= maxVal && (value < minVal || value > maxVal)`）：
             * NaN 边界让第一项**恒为 false** ⇒ **整个越界判据被架空** ⇒
             * 越界值被静默接受（实测 999.0 > maxVal 10.0 被接受）；
             * `defVal` 是模板解析结果的"引擎默认值" ⇒ NaN 会一路进工艺。
             * ⇒ 内建族的表**必须**全有限：这一条对 11 个族逐个断言，
             *   新增族写错边界时**当场**判红，而不是等下游静默答错。 */
            XN_CHECK_TRUE(isfinite(params[k].minVal));
            XN_CHECK_TRUE(isfinite(params[k].maxVal));
            XN_CHECK_TRUE(isfinite(params[k].defVal));
        }
        XN_CHECK_TRUE(params[nParams].name == nullptr);
    }

    /* 未登记的键：策略段失败（调用方须能区分"没登记"与"查错了名字"）。 */
    XnHandle missing = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnStrategy_Find("w27_no_such_strategy", &missing), XN_STRAT_FAULT);
    XN_CHECK_EQ(missing, XN_HANDLE_NULL);

    /* 空键 / 非法键：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStrategy_Find("", &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find(nullptr, &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find("has space", &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find("w27_key", nullptr), XN_BAD_PARAM);

    /* ── W200：**键 → 族实现**的绑定（统一入口必须分派到**本族**的实现） ──────
     *
     * 防的回归：分派表的条目错位（族 A 的行挂上族 B 的实现 / 描述符）⇒ 键仍
     * 查得到、描述符仍自洽，**但**下刀路时跑的是别的族 ⇒ 轻则参数布局错位
     * （别的族按自己的字段偏移读宿主选项块），重则产出错的刀路。
     * 判据：统一入口 + **本族的默认选项** ⇒ 必须返回**本族**的返回码
     * （`kBuiltins[].runStatus`：九个几何族 ＝ 诚实桩 `XN_NOT_IMPLEMENTED`；
     * `Parallel` ＝ `XN_BAD_PARAM`（自动取向要残料模型）；`Rest` ＝
     * `XN_STRAT_FAULT`（残料模型缺失））⇒ 三种码**互不相同** ⇒ 分派到别的族
     * （别的族先撞布局自证 ⇒ `XN_BAD_PARAM`）或**根本没分派出去**
     * （`XN_NOT_IMPLEMENTED` 与诚实桩撞码 ⇒ 靠 Parallel/Rest 两族区分）
     * 时，返回码必然对不上 ⇒ 本条**能判红**。
     * @note 出参哨兵同查：失败路径**不得**改写 `*out`（含被指内存）。 */
    {
        XnArena* arena = nullptr;
        XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
        XnStratCommon common;
        XN_CHECK_STATUS(XnStratCommon_Default(&common));
        const XnHandle op = MakeStructurallyValidHandle();

        for (long long i = 0; i < kBuiltinCount; ++i) {
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));

            alignas(8) unsigned char optsBuf[kOptsBufBytes];
            memset(optsBuf, 0, sizeof(optsBuf));
            kBuiltins[i].fillOpts(optsBuf);
            /* 族默认选项的 `structSize` 必须等于登记的 `optsSize`（布局自证）。 */
            XnStrategyDesc desc;
            memset(&desc, 0, sizeof(desc));
            XN_CHECK_STATUS(XnStrategy_AskDesc(h, &desc));
            int32_t structSize = 0;
            memcpy(&structSize, optsBuf, sizeof(structSize));
            XN_CHECK_EQ(structSize, desc.optsSize);

            ToolpathSentinel s;
            SentinelInit(&s);
            const XnStatus st = XnStrategy_Run(XN_HANDLE_PARTITION(h), h, op, &common,
                                               optsBuf, arena, nullptr, &s.out);
            XN_CHECK_STATUS_EQ(st, kBuiltins[i].runStatus);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        XnArena_Destroy(arena);
    }

    /* ── W200：**分区路径**下的键查找 + 注册顺序 ──────────────────────────────
     *
     * 此前本文件**从未绑定分区** ⇒ `XnStrategy_Find` 走的是"引擎级句柄"分支
     * ⇒ `sEnsurePartitionBuiltins`（内建族**按分区惰性物化**，其内含"按键反查
     * 引擎级槽位"的读点 —— 正是 W200 改动的那一处）**从未被执行** ⇒ 键串来源
     * 改错时**无人发现**。⇒ 这里建一个分区并绑定，把那条路径点亮。
     *
     * 判据（三条，缺一不可）：
     * ① 11 个键**逐个**可查（任一反查失败 ⇒ `XN_STRAT_FAULT`"注册表自相矛盾"）；
     * ② 绑定分区后拿到的是**分区实体句柄**（分区号 ＝ 本分区，**不是**保留的
     *    引擎级分区号 65535）⇒ 证明 11 个内建族真的被物化了；
     * ③ 分区里 11 个策略实体的**枚举顺序**（`XnStore_Enumerate` 按槽位号升序）
     *    必须与 `kBuiltins[]` 的族顺序**逐条一致** ⇒ **注册顺序**被钉死
     *    （顺序是存档逐字节可复现的前提，`Store.h`"顺序即契约"）。 */
    {
        XnContext* ctx = nullptr;
        XnPartition* part = nullptr;
        int32_t partId = -1;
        XN_CHECK_STATUS(XnContext_Create(nullptr, &ctx));
        XN_CHECK_STATUS(XnStore_CreatePartition(ctx, &part));
        XN_CHECK_STATUS(XnThread_PartitionId(part, &partId));
        XN_CHECK_STATUS(XnThread_Bind(part));

        for (long long i = 0; i < kBuiltinCount; ++i) {
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));
            XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_PARTITION(h)),
                        static_cast<long long>(partId));
            XN_CHECK_TRUE(XN_HANDLE_PARTITION(h) != 65535);   // 不是引擎级保留分区
        }

        XnHandle ents[16];
        int32_t nEnts = 0;
        XN_CHECK_STATUS(XnStore_Enumerate(part, XN_STORE_STRATEGY, ents, 16, &nEnts));
        XN_CHECK_EQ(nEnts, kBuiltinCount);
        for (int32_t e = 0; e < nEnts && e < kBuiltinCount; ++e) {
            XnStrategyDesc d2;
            memset(&d2, 0, sizeof(d2));
            XN_CHECK_STATUS(XnStrategy_AskDesc(ents[e], &d2));
            XN_CHECK_EQ(strcmp(d2.key, kBuiltins[e].key), 0);
        }

        XnThread_Unbind();
        XnStore_DestroyPartition(part);
        XnContext_Destroy(ctx);
    }

    /* ── W260：**引擎级槽位**的登记顺序（族自报登记顺序号 ⇒ 槽位逐位不变） ───────
     *
     * @why 单独钉这一条：上面的分区块钉的是**分区实体**的枚举序（物化顺序），而
     *      宿主存档里的策略句柄用的是**引擎级槽位号** ⇒ 登记顺序一变，存档里的
     *      句柄就会**错位** ⇒ 这是"既有 11 族对外行为逐位不变"判据里最容易被
     *      漏掉的一环。
     * @note 引擎级槽位的**基址不公开**（保留基址，见 Strategy.cpp）⇒ 只断言
     *      **相对首个族的偏移 == 族索引**：既钉住"连续"，也钉住"次序"（任何重排
     *      或插队都会让偏移与索引不等）。
     * @note 登记顺序自 W260 起由**族自报的登记顺序号**承担（同号按键名升序）⇒
     *      本条是那个机制的**回归锁**：族表的来源变了，但对外的槽位必须不变。 */
    {
        XnThread_Unbind();                 // 强制走"引擎级句柄"分支（幂等）
        XnHandle first = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[0].key, &first));
        const long long baseSlot = static_cast<long long>(XN_HANDLE_SLOT(first));
        for (long long i = 0; i < kBuiltinCount; ++i) {
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));
            XN_CHECK_EQ(static_cast<long long>(XN_HANDLE_SLOT(h)) - baseSlot, i);
        }
    }

    /* ── W279：族锚点表的**容量契约**（W275 栈缓冲区越界写的回归锁） ─────────────
     *
     * @why 族数 ≥ 65 时，W260 的旧写法（表函数**无条件写全部项** ＋ 调用方
     *      **先写后判容量**）会把 65 项写进 64 项的栈数组 ⇒ **栈缓冲区越界写**
     *      （ASan 实测：`stack-buffer-overflow WRITE of size 8`）。
     * @note 本条**直接钉住表函数的容量语义**（不依赖族数、不依赖 ASan 构型）：
     *      ① 允许写入的项数**≤ 容量**（容量外的槽**逐槽未改写**）；
     *      ② 返回值仍是**真实项数**（**不是**被截断后的数）⇒ 调用方才能在
     *         **使用前**判出"族数超容量"并**显式失败**（XN_OVERFLOW），而不是
     *         **静默截断**（静默截断 = 悄悄丢族 ⇒ 上层会拿到"策略已登记却查不到
     *         实现"的自相矛盾状态）。
     * @note 缓冲区开得**比族数大** ⇒ 即便表函数被回退成旧写法（无视容量），
     *      本用例也**不会**越界，而是被"容量外逐槽未改写"**当场判红** ⇒
     *      回退 ＝ 确定性红（不是靠崩溃暴露，也不是"跑通即算"）。 */
    {
        XnStratFamilyAnchor full[64];
        for (int32_t i = 0; i < 64; ++i) {
            full[i] = &FamilyTableCanary;
        }
        const int32_t nTrue = XnStratFamilyTable(full, 64);
        XN_CHECK_EQ(nTrue, kBuiltinCount);   // 族表项数 == 已登记内建族数（11）
        XN_CHECK_TRUE(full[0] != nullptr);    // 第 0 项确实被写入

        XnStratFamilyAnchor capped[64];
        for (int32_t i = 0; i < 64; ++i) {
            capped[i] = &FamilyTableCanary;
        }
        const int32_t nCapped = XnStratFamilyTable(capped, 1);
        XN_CHECK_EQ(nCapped, nTrue);          // 容量 1 仍返回**真实项数**（不截断）
        XN_CHECK_TRUE(capped[0] != nullptr);  // 允许写的那 1 项已写
        XN_CHECK_TRUE(capped[0] == full[0]);  // 且写的是**第一个族**的锚点
        int32_t firstDirty = -1;              // 首个被越界改写的槽号（-1 = 无）
        for (int32_t i = 1; i < 64; ++i) {
            if (capped[i] != &FamilyTableCanary && firstDirty < 0) {
                firstDirty = i;
            }
        }
        XN_CHECK_EQ(firstDirty, -1);          // 容量外**逐槽未改写**

        XnStratFamilyAnchor none[2];
        none[0] = &FamilyTableCanary;
        none[1] = &FamilyTableCanary;
        const int32_t nZero = XnStratFamilyTable(none, 0);
        XN_CHECK_EQ(nZero, nTrue);            // 容量 0 仍返回**真实项数**
        XN_CHECK_TRUE(none[0] == &FamilyTableCanary);   // 容量 0 ⇒ **零写入**
    }
}

// ── 同名重复登记 ⇒ XN_OVERFLOW，且**原登记不被覆盖** ──────────────────────
XN_TEST(Unit, StrategyDuplicateRegister)
{
    XnHandle original = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &original));

    /* 构造一个"键与内建族同名、其它字段合法"的描述符。 */
    static const XnParamDesc kDummyParams[] = {
        { "w27_dummy", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "W27 探针参数" },
        { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr }
    };
    XnStrategyDesc dup;
    memset(&dup, 0, sizeof(dup));
    dup.key = XN_STRAT_KEY_ZLEVEL;
    dup.name = "W27 重复登记探针";
    dup.family = XN_STRAT_FAMILY_ZLEVEL;
    dup.version = 1u;
    dup.optsSize = static_cast<int32_t>(sizeof(kDummyParams));
    dup.params = kDummyParams;
    dup.nParams = 1;
    dup.prereq = nullptr;

    /* 同名登记：溢出（**不覆盖**）。 */
    XnHandle h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &dup, &h), XN_OVERFLOW);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* **原登记未被覆盖**：再查一次，句柄必须与原来完全相同。
     * 防的回归：同名登记改为"静默覆盖" ⇒ 已存档的工艺指向错误的实现，
     * 而存档里没有任何版本标记能让调用方察觉。 */
    XnHandle after = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &after));
    XN_CHECK_EQ(after, original);

    /* 新键可以登记成功，并立即可查（证明上面的 OVERFLOW 不是"注册功能坏了"）。 */
    XnStrategyDesc fresh = dup;
    fresh.key = "w27_fresh_strategy";
    fresh.name = "W27 新登记探针";
    XnHandle freshH = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Register(0, &fresh, &freshH));
    XN_CHECK_TRUE(XnHandle_Valid(freshH) != 0);
    XnHandle foundFresh = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find("w27_fresh_strategy", &foundFresh));
    XN_CHECK_EQ(foundFresh, freshH);

    /* 非法描述符：参数非法。 */
    XnHandle bad = kHandleSentinel;
    XnStrategyDesc invalid = dup;
    invalid.key = "w27_invalid_key";
    invalid.optsSize = 0;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);
    XN_CHECK_EQ(bad, kHandleSentinel);

    invalid = dup;
    invalid.key = "";                       // 空键
    invalid.optsSize = 16;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    invalid = dup;
    invalid.key = "w27 bad key";            // 键含空白
    invalid.optsSize = 16;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    invalid = dup;
    invalid.key = "w27_offset_key";
    invalid.optsSize = 16;
    XnParamDesc offsetParams[2];
    memcpy(offsetParams, kDummyParams, sizeof(offsetParams));
    offsetParams[0].offset = 16;         // offset 越界（须落在 optsSize 内）
    invalid.params = offsetParams;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    /* 参数表未以 NULL 结尾：参数非法（表越界读）。
     * ⚠️ 判据读的是 `params[nParams]`——故测试表**必须**有 nParams+1 项，
     *    否则校验本身就越界读（那会把"测试写坏了"误报成"实现放行了坏描述符"）。
     *    这里给 3 项、声明 2 项：终止位落在第 2 项上且非 NULL ⇒ 缺终止项。 */
    static const XnParamDesc kUnterminated[] = {
        { "w27_a", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "a" },
        { "w27_b", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "b" },
        { "w27_c", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "c" }
    };
    invalid = dup;
    invalid.key = "w27_unterminated_key";
    invalid.optsSize = 16;
    invalid.params = kUnterminated;
    invalid.nParams = 2;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);
    XN_CHECK_EQ(bad, kHandleSentinel);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, nullptr, &bad), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &fresh, nullptr), XN_BAD_PARAM);

    /* ── W58：参数表里的**非有限边界/默认值** ⇒ 登记即拒 ────────────────────
     * 防的回归：带 NaN 边界的参数表进了注册表 ⇒ 下游 `src/Plan/Batch.cpp` 的
     * 越界判据 `pd.minVal <= pd.maxVal && (...)` 的**第一项恒为 false**
     * ⇒ **整个越界判据被架空** ⇒ 越界值（实测 999.0 > maxVal 10.0）被
     * **静默接受**并写进参数集（危害证明见交付报告）。
     * ⇒ 登记时一次拒（`XN_BAD_PARAM`），**失败时句柄出参逐字节未改写**。
     * 依据：D-94（凡入参是结构体指针，必须审计该结构体的全部浮点字段）。*/
    {
        struct BoundRef
        {
            const char*             name;
            double XnParamDesc::*     p;
        };
        const BoundRef bounds[] = {
            { "minVal", &XnParamDesc::minVal },
            { "maxVal", &XnParamDesc::maxVal },
            { "defVal", &XnParamDesc::defVal },
        };
        int32_t caseIdx = 0;
        for (size_t bi = 0; bi < sizeof(bounds) / sizeof(bounds[0]); ++bi) {
            for (int b = 0; b < 3; ++b) {
                XnParamDesc badParams[2];
                memcpy(badParams, kDummyParams, sizeof(badParams));
                badParams[0].*(bounds[bi].p) = kBadValues[b].v;

                XnStrategyDesc badDesc = dup;
                /* 键必须**静态存储**：注册表按值存描述符（`key` 指针会被留存），
                   栈上的键在登记返回后即悬垂。*/
                static char keys[9][32];
                char* key = keys[caseIdx];
                snprintf(key, sizeof(keys[0]), "w58_nonfinite_%d", caseIdx);
                ++caseIdx;
                badDesc.key = key;
                badDesc.params = badParams;
                badDesc.nParams = 1;
                badDesc.optsSize = 16;

                XnHandle h2 = kHandleSentinel;
                XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &badDesc, &h2), XN_BAD_PARAM);
                XN_CHECK_EQ(h2, kHandleSentinel);
            }
        }
    }
}

// ── 统一入口：布局自证 + 诚实桩 + 失败不改写出参 ──────────────────────────
XN_TEST(Unit, StrategyRunLayoutGuard)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    XnStratCommon common;
    XN_CHECK_STATUS(XnStratCommon_Default(&common));

    const XnHandle op = MakeStructurallyValidHandle();

    for (long long i = 0; i < kBuiltinCount; ++i) {
        XnHandle h = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));

        XnStrategyDesc desc;
        memset(&desc, 0, sizeof(desc));
        XN_CHECK_STATUS(XnStrategy_AskDesc(h, &desc));

        /* 布局自证：opts 首字段 structSize 必须等于登记时的 optsSize。
         * 防的回归：统一入口不再校验布局 ⇒ 传错布局时读到的是别人的字段，
         * 且**不产生任何错误码**（静默的数据错位）。 */
        alignas(8) unsigned char optsBuf[kOptsBufBytes];
        memset(optsBuf, 0, sizeof(optsBuf));
        /* 块容量必须容得下该族声明的 `optsSize`——否则族读字段会跑出块外（越界读）。
         * **逐族断言**：新增族变大时**当场**判红，而不是等 ASan 偶然抓到。 */
        XN_CHECK_TRUE(desc.optsSize <= kOptsBufBytes);
        const int32_t wrongSize = desc.optsSize + 1;
        memcpy(optsBuf, &wrongSize, sizeof(wrongSize));

        XnToolpath* tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 句柄悬空：世代/分区不匹配 ⇒ 不得当成"已注册"继续跑。 */
        XnHandle stale = h ^ static_cast<XnHandle>(0x1000000);
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, stale, op, &common, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_STALE_HANDLE);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 空指针：参数非法。 */
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, nullptr, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, nullptr, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                          nullptr),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, XN_HANDLE_NULL, &common, optsBuf, arena,
                                          nullptr, &tpOut),
                            XN_BAD_PARAM);

        /* 通用参数的 structSize 不符 ⇒ 参数非法。 */
        XnStratCommon badCommon = common;
        badCommon.structSize = static_cast<int32_t>(sizeof(XnStratCommon)) + 1;
        int32_t wrongSizeBuf = desc.optsSize;
        memcpy(optsBuf, &wrongSizeBuf, sizeof(wrongSizeBuf));
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &badCommon, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 布局自证通过（structSize 正确）但**参数全零** ⇒ 族必须显式失败，
         * 且返回的是**已登记的真实错误码**，且**不得**产出刀路。
         * 防的回归：族在参数非法时"顺手给一条刀路" ⇒ 上层拿到一条看似正常的
         * 刀路，而它其实与用户要的完全无关（这是 CAM 里最难查的一类缺陷）。 */
        int32_t rightSizeBuf = desc.optsSize;
        memset(optsBuf, 0, sizeof(optsBuf));
        memcpy(optsBuf, &rightSizeBuf, sizeof(rightSizeBuf));
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        const XnStatus stZero = XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                                &tpOut);
        XN_CHECK_TRUE(IsRegisteredStatus(stZero));
        XN_CHECK_TRUE(stZero != XN_OK);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));
    }

    /* **诚实桩专项**（等高铣，参数合法）：几何未接入 ⇒ XN_NOT_IMPLEMENTED，
     * 且**不改写** `*out`。
     * 防的回归：族用假坐标/随机数糊出一份"看起来像刀路"的结果 ⇒ 上层误以为
     * 策略已实现，那比"明确未实现"更坏（AGENTS.md §3.4）。 */
    XnHandle zl = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &zl));
    XnZLevelOpts zlOpts;
    XnZLevel_DefaultOpts(&zlOpts);
    XN_CHECK_EQ(zlOpts.structSize, static_cast<int32_t>(sizeof(XnZLevelOpts)));

    alignas(8) unsigned char tpSentinel[64];
    memset(tpSentinel, 0, sizeof(tpSentinel));
    XnToolpath* tpOut = reinterpret_cast<XnToolpath*>(tpSentinel);
    const XnStatus stZl = XnStrategy_Run(0, zl, op, &common, &zlOpts, arena, nullptr,
                                          &tpOut);
    XN_CHECK_STATUS_EQ(stZl, XN_NOT_IMPLEMENTED);
    XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(tpSentinel));

    /* ── W58：非有限浮点入参的契约（D-94 第三类浮点入参） ────────────────────
     * 防的回归：NaN 穿过所有 `> tol` 类判据（NaN 与任何值比较**恒为 false**）
     * ⇒ **判据静默失效**（离散步长 / 抬刀高度判据失效能产出自交刀路）；
     * `+Inf` 穿得过 `!(x > 0.0)` 这类判据。
     * ⇒ 通用参数与族选项的**每一个**浮点字段为 NaN / ±Inf ⇒ `XN_BAD_PARAM`，
     *   且**失败时 `*out` 逐字节未改写**（哨兵实测：指针 + 被指内存都查）。
     *   **不夹值、不换缺省**（修法口径第 1、2 条）。*/
    {
        XnHandle sw = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_SWARF, &sw));
        XnHandle tc = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_TROCHOID, &tc));

        XnSwarfOpts swOpts;
        XnSwarf_DefaultOpts(&swOpts);
        XnTrochoidOpts tcOpts;
        XnTrochoid_DefaultOpts(&tcOpts);

        /* 通用参数（三个 float 字段 × 三个坏值 × 三个族）。 */
        CheckCommonNonFinite(arena, op, zl, &zlOpts);
        CheckCommonNonFinite(arena, op, sw, &swOpts);
        CheckCommonNonFinite(arena, op, tc, &tcOpts);

        /* 族选项（等高铣 6 + 侧铣 4 + 摆线 8 个 double）。 */
        CheckZLevelOptsNonFinite(arena, op, zl, &common);
        CheckSwarfOptsNonFinite(arena, op, sw, &common);
        CheckTrochoidOptsNonFinite(arena, op, tc, &common);

        /* **摆动半径的"非有限"与"摆幅非法"必须分开**（Trochoid.h 明文）：
         * 有限但 `rc <= 0` ⇒ `XN_MATH_SELF_INTERSECT`（工艺/几何问题）；
         * 非有限 ⇒ `XN_BAD_PARAM`（入参不是数）。
         * 防的回归：把两者混为一谈 ⇒ 调用方把"垃圾输入"误读成"这把刀摆不动"，
         * 于是去换刀而不是去查入参。 */
        XnTrochoidOpts negRc = tcOpts;
        negRc.rc = -0.5;
        ToolpathSentinel negSentinel;
        SentinelInit(&negSentinel);
        const XnStatus stNegRc = XnStrategy_Run(0, tc, op, &common, &negRc, arena, nullptr,
                                                &negSentinel.out);
        XN_CHECK_STATUS_EQ(stNegRc, XN_MATH_SELF_INTERSECT);
        XN_CHECK_TRUE(SentinelIntact(&negSentinel));

        /* **合法入参的产出逐位不变**：三个族用**各自的默认选项**（全部有限合法）
         * 走统一入口 ⇒ 同一个诚实桩返回码 + 同一个"出参未改写"。
         * 防的回归：新增的有限性校验误伤了合法入参（把默认值当坏值）。 */
        {
            struct Legal { const char* key; const void* opts; };
            const Legal legal[] = {
                { XN_STRAT_KEY_ZLEVEL, &zlOpts },
                { XN_STRAT_KEY_SWARF, &swOpts },
                { XN_STRAT_KEY_TROCHOID, &tcOpts },
            };
            for (size_t li = 0; li < sizeof(legal) / sizeof(legal[0]); ++li) {
                XnHandle h = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnStrategy_Find(legal[li].key, &h));
                ToolpathSentinel s;
                SentinelInit(&s);
                const XnStatus st = XnStrategy_Run(0, h, op, &common, legal[li].opts, arena,
                                                   nullptr, &s.out);
                XN_CHECK_STATUS_EQ(st, XN_NOT_IMPLEMENTED);
                XN_CHECK_TRUE(SentinelIntact(&s));
            }
        }
    }

    /* ── W60：四个族的**族入口**通用参数校验（D-94 第三类浮点入参） ────────────
     * 防的回归：族入口的通用参数判据写作 `c->chordTol <= 0.0 || c->stepover <= 0.0`
     * ⇒ **NaN 与任何值比较恒为 false** ⇒ 整个判据的**开关恒假** ⇒ NaN / ±Inf
     * 穿过 ⇒ 离散步长与抬刀判据**静默失效**（且 `safeZ` 此前**根本没查**）。
     * ⇒ 族入口对 `chordTol` / `stepover` / `safeZ` 的 NaN 与 ±Inf 一律
     *   `XN_BAD_PARAM`，**失败时出参逐字节未改写**。
     * ⚠️ **直调族入口**（不是统一入口）：统一入口 `XnStrategy_Run` 在分派前已审过
     *   一遍通用参数 ⇒ 只有直调才能验"族入口自己的守卫"。*/
    {
        XnHsmOpts hsmOpts;
        XnHsm_DefaultOpts(&hsmOpts);
        XnContourOpts contourOpts;
        XnContour_DefaultOpts(&contourOpts);
        XnFlowlineOpts flowlineOpts;
        XnFlowline_DefaultOpts(&flowlineOpts);
        XnParallelStratOpts parallelOpts;
        XnParallelStrat_DefaultOpts(&parallelOpts);

        const FamilyGenerate gens[4] = {
            &XnHsm_Generate, &XnContour_Generate,
            &XnFlowline_Generate, &XnParallelStrat_Generate,
        };
        const void* optsList[4] = {
            &hsmOpts, &contourOpts, &flowlineOpts, &parallelOpts,
        };

        /* 通用参数的 NaN / ±Inf 矩阵（3 字段 × 3 坏值 × 4 族 = 36 组）。 */
        for (size_t i = 0; i < 4; ++i) {
            CheckFamilyCommonNonFinite(gens[i], optsList[i]);
        }
        /* 既有"非正"那支：错误码**不变**（加强不是放松）。 */
        for (size_t i = 0; i < 4; ++i) {
            CheckFamilyCommonNonPositive(gens[i], optsList[i]);
        }
        /* **合法入参**：族入口仍走到诚实桩（`XN_NOT_IMPLEMENTED`）且出参未改写
         * ⇒ 新增的有限性校验**没有误伤**合法入参。 */
        for (size_t i = 0; i < 4; ++i) {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(gens[i](optsList[i], &c, XN_HANDLE_NULL, nullptr, &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        /* HSM：`rc` 的"非有限 vs 实现半径非法"**分流**（D-103 派工第 2 条）。 */
        {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            for (int b = 0; b < 3; ++b) {
                XnHsmOpts o = hsmOpts;
                o.rc = kBadValues[b].v;                 // 实现半径非有限 ⇒ 入参不是数
                ToolpathSentinel s;
                SentinelInit(&s);
                XN_CHECK_STATUS_EQ(XnHsm_Generate(&o, &c, XN_HANDLE_NULL, nullptr, &s.out),
                                    XN_BAD_PARAM);
                XN_CHECK_TRUE(SentinelIntact(&s));
            }
            /* 有限但 `rc <= 0` ⇒ **既有错误码不变**（`XN_MATH_SELF_INTERSECT`）。 */
            const double badRc[2] = { 0.0, -0.5 };
            for (int i = 0; i < 2; ++i) {
                XnHsmOpts o = hsmOpts;
                o.rc = badRc[i];
                ToolpathSentinel s;
                SentinelInit(&s);
                XN_CHECK_STATUS_EQ(XnHsm_Generate(&o, &c, XN_HANDLE_NULL, nullptr, &s.out),
                                    XN_MATH_SELF_INTERSECT);
                XN_CHECK_TRUE(SentinelIntact(&s));
            }
            /* `stepDown` 非有限 ⇒ `XN_BAD_PARAM`（此前**根本不审**该字段）。 */
            for (int b = 0; b < 3; ++b) {
                XnHsmOpts o = hsmOpts;
                o.stepDown = kBadValues[b].v;
                ToolpathSentinel s;
                SentinelInit(&s);
                XN_CHECK_STATUS_EQ(XnHsm_Generate(&o, &c, XN_HANDLE_NULL, nullptr, &s.out),
                                    XN_BAD_PARAM);
                XN_CHECK_TRUE(SentinelIntact(&s));
            }
        }

        /* 统一入口路径上的同一契约（**族选项由族自己审** ⇒ 统一入口不重复审）。 */
        {
            XnHandle hsm = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_HSM, &hsm));

            XnHsmOpts o = hsmOpts;
            o.stepDown = kBadValues[0].v;               // NaN 层高
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(XnStrategy_Run(0, hsm, op, &common, &o, arena, nullptr,
                                              &s.out),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));

            XnHsmOpts oRc = hsmOpts;
            oRc.rc = kBadValues[0].v;                   // NaN 实现半径
            ToolpathSentinel sRc;
            SentinelInit(&sRc);
            XN_CHECK_STATUS_EQ(XnStrategy_Run(0, hsm, op, &common, &oRc, arena, nullptr,
                                              &sRc.out),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&sRc));

            /* 合法 HSM 选项经统一入口 ⇒ 仍是诚实桩（`XN_NOT_IMPLEMENTED`）。 */
            ToolpathSentinel sOk;
            SentinelInit(&sOk);
            XN_CHECK_STATUS_EQ(XnStrategy_Run(0, hsm, op, &common, &hsmOpts, arena, nullptr,
                                              &sOk.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&sOk));
        }
    }

    /* ── W63：后四族（Pocket / Rest / Spiral / MultiAxis）的**族入口**通用参数
     * 校验（D-94 第三类浮点入参） ─────────────────────────────────────────────
     * 防的回归：与 W60 同一族缺陷——族入口的通用参数判据写作
     *   `c->chordTol <= 0.0 || c->stepover <= 0.0 || c->passes < 1`
     * ⇒ **NaN 与任何值比较恒为 false** ⇒ 整个判据的**开关恒假** ⇒ NaN 穿过；
     *   `+Inf` 穿得过 `!(x > 0.0)` 这类判据；且 `safeZ` 此前**根本没查**。
     * ⇒ 族入口对 `chordTol` / `stepover` / `safeZ` 的 NaN 与 ±Inf 一律
     *   `XN_BAD_PARAM`，**失败时出参逐字节未改写**。
     * ⚠️ **直调族入口**（不是统一入口）：统一入口 `XnStrategy_Run` 在分派前已审过
     *   一遍通用参数 ⇒ 只有直调才能验"族入口自己的守卫"。*/
    {
        XnPocketOpts pocketOpts;
        XnPocket_DefaultOpts(&pocketOpts);
        XnRestOpts restOpts;
        XnRest_DefaultOpts(&restOpts);
        XnSpiralOpts spiralOpts;
        XnSpiral_DefaultOpts(&spiralOpts);
        XnMultiAxisOpts multiAxisOpts;
        XnMultiAxis_DefaultOpts(&multiAxisOpts);

        const FamilyGenerate gens[4] = {
            &XnPocket_Generate, &XnRest_Generate, &XnSpiral_Generate, &XnMultiAxis_Generate,
        };
        const void* optsList[4] = {
            &pocketOpts, &restOpts, &spiralOpts, &multiAxisOpts,
        };

        /* 通用参数的 NaN / ±Inf 矩阵（3 字段 × 3 坏值 × 4 族 = 36 组）。 */
        for (size_t i = 0; i < 4; ++i) {
            CheckFamilyCommonNonFinite(gens[i], optsList[i]);
        }
        /* 既有"非正"那支：错误码**不变**（加强不是放松）。 */
        for (size_t i = 0; i < 4; ++i) {
            CheckFamilyCommonNonPositive(gens[i], optsList[i]);
        }
        /* **合法入参**：族入口仍走到诚实桩（`XN_NOT_IMPLEMENTED`）且出参未改写
         * ⇒ 新增的有限性校验**没有误伤**合法入参（`safeZ` 缺省 −1.0 仍合法）。 */
        for (size_t i = 0; i < 4; ++i) {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(gens[i](optsList[i], &c, XN_HANDLE_NULL, nullptr, &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        /* `safeZ` 的**负值**（"取毛坯顶面"语义）**仍合法** ⇒ 只拒非有限、不拒负值。 */
        for (size_t i = 0; i < 4; ++i) {
            XnStratCommon c;
            XN_CHECK_STATUS(XnStratCommon_Default(&c));
            c.safeZ = -1.0;
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(gens[i](optsList[i], &c, XN_HANDLE_NULL, nullptr, &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }

    /* ── W73：四个族的**枚举字段**越界值注入（D-109 ③：读枚举判越界即 UB）────────
     * 防的回归：族的参数校验写成 `o->fillMode != XN_POCKET_FILL_ZIGZAG && ...`
     * ⇒ 编译器假定 `fillMode` 的取值**必在枚举域内** ⇒ 宿主塞进来的越界值
     *   **一读即 UB**（UBSan：`load of value 99, which is not a valid value for
     *   type 'XnPocketFill'`）⇒ "先读再判"的守卫**自身**成了缺陷。
     * ⇒ 越界值 ⇒ **既有**错误码 `XN_BAD_PARAM`（D-102 ①：既有守卫的判据与错误码
     *   **一律不动**）+ **不崩** + **出参哨兵未改写**。
     * ⚠️ **直调族入口**（不是统一入口）：统一入口不替族审族选项 ⇒ 只有直调才
     *   验得到"族入口自己的守卫"。*/
    {
        XnPocketOpts pocketOpts;
        XnPocket_DefaultOpts(&pocketOpts);
        XnRestOpts restOpts;
        XnRest_DefaultOpts(&restOpts);
        XnSpiralOpts spiralOpts;
        XnSpiral_DefaultOpts(&spiralOpts);
        XnMultiAxisOpts multiAxisOpts;
        XnMultiAxis_DefaultOpts(&multiAxisOpts);

        /* 注入缓冲的容量下界（`kOptsBufBytes`）必须容得下四个族的选项块。 */
        static_assert(sizeof(XnPocketOpts) <= static_cast<size_t>(kOptsBufBytes),
                      "Pocket 选项块超容");
        static_assert(sizeof(XnRestOpts) <= static_cast<size_t>(kOptsBufBytes),
                      "Rest 选项块超容");
        static_assert(sizeof(XnSpiralOpts) <= static_cast<size_t>(kOptsBufBytes),
                      "Spiral 选项块超容");
        static_assert(sizeof(XnMultiAxisOpts) <= static_cast<size_t>(kOptsBufBytes),
                      "MultiAxis 选项块超容");

        XnStratCommon c;
        XN_CHECK_STATUS(XnStratCommon_Default(&c));

        /* **基线**：四个族的**合法默认选项**都过得了自己的校验 ⇒ 下面的
         * `XN_BAD_PARAM` 只可能由**注入的越界字段**造成，不是基线本来就坏。 */
        {
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(XnPocket_Generate(&pocketOpts, &c, XN_HANDLE_NULL, nullptr,
                                                 &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(XnRest_Generate(&restOpts, &c, XN_HANDLE_NULL, nullptr, &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(XnSpiral_Generate(&spiralOpts, &c, XN_HANDLE_NULL, nullptr,
                                                  &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            SentinelInit(&s);
            XN_CHECK_STATUS_EQ(XnMultiAxis_Generate(&multiAxisOpts, &c, XN_HANDLE_NULL, nullptr,
                                                    &s.out),
                                XN_NOT_IMPLEMENTED);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        /* ── Pocket：`fillMode` / `baseRef` ─────────────────────────────────── */
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&pocketOpts, sizeof(XnPocketOpts),
                                                    offsetof(XnPocketOpts, fillMode),
                                                    &XnPocket_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&pocketOpts, sizeof(XnPocketOpts),
                                                    offsetof(XnPocketOpts, baseRef),
                                                    &XnPocket_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        /* ── Rest：`trust` / `unreach` ─────────────────────────────────────── */
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&restOpts, sizeof(XnRestOpts),
                                                    offsetof(XnRestOpts, trust),
                                                    &XnRest_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&restOpts, sizeof(XnRestOpts),
                                                    offsetof(XnRestOpts, unreach),
                                                    &XnRest_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        /* ── Spiral：`turnSense` / `centerMode` / `entryMode` ───────────────── */
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&spiralOpts, sizeof(XnSpiralOpts),
                                                    offsetof(XnSpiralOpts, turnSense),
                                                    &XnSpiral_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&spiralOpts, sizeof(XnSpiralOpts),
                                                    offsetof(XnSpiralOpts, centerMode),
                                                    &XnSpiral_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&spiralOpts, sizeof(XnSpiralOpts),
                                                    offsetof(XnSpiralOpts, entryMode),
                                                    &XnSpiral_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }

        /* ── MultiAxis：`strategy` / `secondary` / `probe` ──────────────────── */
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&multiAxisOpts, sizeof(XnMultiAxisOpts),
                                                    offsetof(XnMultiAxisOpts, strategy),
                                                    &XnMultiAxis_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&multiAxisOpts, sizeof(XnMultiAxisOpts),
                                                    offsetof(XnMultiAxisOpts, secondary),
                                                    &XnMultiAxis_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
        {
            ToolpathSentinel s;
            XN_CHECK_STATUS_EQ(CallWithBadEnumField(&multiAxisOpts, sizeof(XnMultiAxisOpts),
                                                    offsetof(XnMultiAxisOpts, probe),
                                                    &XnMultiAxis_Generate, &c, &s),
                                XN_BAD_PARAM);
            XN_CHECK_TRUE(SentinelIntact(&s));
        }
    }

    /* ── W300②：级别 2 采样探测的**回调型新入口**（07 篇 §17 D-08；台账 23 篇 ③）─
     *
     * 防的回归（四条）：
     * ① **注入点错位**：把回调塞进族 opts ⇒ 追加字段破坏 `structSize` 契约
     *    （**破坏性变更**；D-153 ③ 的标准处置是"新结构体 + 新入口"）
     *    ⇒ 断言 `XnMultiAxisOpts` 的字节数**仍是改前的 88 字节**（注入点**不在**
     *    族 opts 的可执行证据），且新入口**独立于** `XnStrategy_Run` 存在。
     * ② **调用契约漂移**：探测点的取法（`k * stride`）、顺序（升序）、次数
     *    （`ceil(nSamples / stride)`）、"首个未通过即停"任一被改坏 ⇒ 宿主对探测
     *    成本的预估失效（P6 确定性）。
     * ③ **非有限守卫缺失**：宿主写出的非有限值穿过判据（NaN 与任何值比较**恒为
     *    false** ⇒ 判据静默失效）⇒ 引擎必须 `XN_BAD_PARAM` 且**失败期出参逐字节
     *    未改写**。
     * ④ **空回调被误当非法**：空回调 ⇒ **不探测**（**不**判红）。 */
    {
        /* ① 族 opts **一字未改**：字节数仍是改前的 88 字节 ⇒ 探测回调的注入点
         *    **不在**族 opts 里（`structSize` 契约未被破坏 ⇒ 非破坏性变更）。 */
        XnMultiAxisOpts maOpts;
        XnMultiAxis_DefaultOpts(&maOpts);
        XN_CHECK_EQ(maOpts.structSize, static_cast<int32_t>(sizeof(XnMultiAxisOpts)));
        XN_CHECK_EQ(static_cast<long long>(sizeof(XnMultiAxisOpts)), 88LL);
        XN_CHECK_EQ(static_cast<long long>(sizeof(XnMultiAxisProbeSample)), 48LL);
        XN_CHECK_EQ(static_cast<long long>(sizeof(XnMultiAxisProbeRequest)), 40LL);
        XN_CHECK_EQ(static_cast<long long>(sizeof(XnMultiAxisProbeResult)), 16LL);

        /* 构造 10 个刀位（刀位索引编在 `tip.x` 里 ⇒ 替身可还原索引）。 */
        XnMultiAxisProbeSample samples[10];
        for (int32_t i = 0; i < 10; ++i) {
            samples[i].tip.x = static_cast<double>(i);
            samples[i].tip.y = 0.0;
            samples[i].tip.z = 0.0;
            samples[i].axis.x = 0.0;
            samples[i].axis.y = 0.0;
            samples[i].axis.z = 1.0;
        }

        XnMultiAxisProbeRequest req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnMultiAxisProbeRequest));
        req.stride = 3;
        req.nSamples = 10;
        req.probe = &ProbeSpyCallback;
        req.user = nullptr;
        req.samples = samples;

        ProbeSpy spy;
        memset(&spy, 0, sizeof(spy));
        spy.failAt = -1;
        spy.corruptAt = -1;
        spy.failStatus = XN_OK;
        req.user = &spy;

        /* ② **调用契约**：探测索引 = `k * stride`（k = 0,1,2,…）⇒ stride = 3、
         *    nSamples = 10 ⇒ 探测 {0, 3, 6, 9}，**4 次**，**按索引升序**；
         *    索引 0 必被探测（"每 N 个刀位"从首个刀位起算）。 */
        XnMultiAxisProbeResult res;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&req, &res), XN_OK);
        XN_CHECK_EQ(res.nProbed, 4);
        XN_CHECK_EQ(res.firstBadIndex, -1);
        XN_CHECK_EQ(res.firstBadStatus, XN_OK);
        XN_CHECK_EQ(spy.nCalls, 4);
        XN_CHECK_EQ(spy.idx[0], 0);
        XN_CHECK_EQ(spy.idx[1], 3);
        XN_CHECK_EQ(spy.idx[2], 6);
        XN_CHECK_EQ(spy.idx[3], 9);
        XN_CHECK_TRUE(spy.seenUser == &spy);      /* `user` 原样回传 */
        XN_CHECK_TRUE(spy.nCalls < 4 || spy.idx[3] == 9);   /* 升序（末项最大） */

        /* ② **首个未通过即停**：第 2 次调用（刀位索引 3）返回 `XN_MACH_LIMIT`
         *    ⇒ 记录**首个**未通过索引 = 3、**停在那里**（索引 6/9 不再探测）、
         *    原样回报回调的码。★ 引擎**不**把"探测到未通过"变成自己的失败码
         *    （探测结论由出参给出，同 07 篇 §11.3 级别 3 的口径）。 */
        memset(&spy, 0, sizeof(spy));
        spy.failAt = 2;
        spy.corruptAt = -1;
        spy.failStatus = XN_MACH_LIMIT;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&req, &res), XN_OK);
        XN_CHECK_EQ(res.nProbed, 2);
        XN_CHECK_EQ(res.firstBadIndex, 3);
        XN_CHECK_EQ(res.firstBadStatus, XN_MACH_LIMIT);
        XN_CHECK_EQ(spy.nCalls, 2);
        XN_CHECK_EQ(spy.idx[0], 0);
        XN_CHECK_EQ(spy.idx[1], 3);

        /* ② **探测次数的边界**：`stride` 大于刀位数 ⇒ 只探测索引 0（一次）；
         *    `stride` 恰等于刀位数 ⇒ 同样只探测索引 0（末位推进不得越界/溢出）。 */
        {
            const int32_t strides[4] = { 1, 5, 10, 11 };
            const int32_t expect[4] = { 10, 2, 1, 1 };
            for (int k = 0; k < 4; ++k) {
                memset(&spy, 0, sizeof(spy));
                spy.failAt = -1;
                spy.corruptAt = -1;
                XnMultiAxisProbeRequest sreq = req;
                sreq.stride = strides[k];
                sreq.user = &spy;
                ProbeSentinelInit(&res);
                XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&sreq, &res), XN_OK);
                XN_CHECK_EQ(res.nProbed, expect[k]);
                XN_CHECK_EQ(spy.nCalls, expect[k]);
                XN_CHECK_EQ(res.firstBadIndex, -1);
            }
        }

        /* ④ **回调可为空** ⇒ **不探测**：不判红、`nProbed = 0`、无未通过索引；
         *    且引擎**不读**刀位数组 ⇒ 刀位里的非有限值**不判**（不读 ⇒ 不判）。 */
        memset(&spy, 0, sizeof(spy));
        spy.failAt = -1;
        spy.corruptAt = -1;
        XnMultiAxisProbeSample badSamples[10];
        for (int32_t i = 0; i < 10; ++i) {
            badSamples[i] = samples[i];
        }
        badSamples[0].tip.x = std::numeric_limits<double>::quiet_NaN();
        XnMultiAxisProbeRequest nullReq = req;
        nullReq.probe = nullptr;
        nullReq.samples = badSamples;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&nullReq, &res), XN_OK);
        XN_CHECK_EQ(res.nProbed, 0);
        XN_CHECK_EQ(res.firstBadIndex, -1);
        XN_CHECK_EQ(res.firstBadStatus, XN_OK);
        XN_CHECK_EQ(spy.nCalls, 0);

        /* ③ **宿主写出的非有限数据**（被探测刀位）⇒ `XN_BAD_PARAM`，且**失败期
         *    出参逐字节未改写**（哨兵实测）；**不夹取、不换缺省**。 */
        const double kBad[3] = {
            std::numeric_limits<double>::quiet_NaN(),
            HUGE_VAL,
            -HUGE_VAL,
        };
        for (int b = 0; b < 3; ++b) {
            for (int32_t field = 0; field < 6; ++field) {
                XnMultiAxisProbeSample bad[10];
                for (int32_t i = 0; i < 10; ++i) {
                    bad[i] = samples[i];
                }
                switch (field) {
                    case 0: bad[3].tip.x = kBad[b]; break;
                    case 1: bad[3].tip.y = kBad[b]; break;
                    case 2: bad[3].tip.z = kBad[b]; break;
                    case 3: bad[3].axis.x = kBad[b]; break;
                    case 4: bad[3].axis.y = kBad[b]; break;
                    default: bad[3].axis.z = kBad[b]; break;
                }
                memset(&spy, 0, sizeof(spy));
                spy.failAt = -1;
                spy.corruptAt = -1;
                XnMultiAxisProbeRequest badReq = req;
                badReq.samples = bad;
                badReq.user = &spy;
                ProbeSentinelInit(&res);
                XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&badReq, &res), XN_BAD_PARAM);
                XN_CHECK_TRUE(ProbeSentinelIntact(&res));
                XN_CHECK_EQ(spy.nCalls, 1);   /* 索引 0 通过 ⇒ 索引 3 才判红 */
            }
        }

        /* ③ **回调写坏了它拿到的刀位** ⇒ 回调返回后复查发现非有限 ⇒
         *    `XN_BAD_PARAM` ＋ **出参逐字节未改写**（宿主写出的数据对引擎是
         *    **入方向** ⇒ 引擎必须逐字段守卫）。 */
        memset(&spy, 0, sizeof(spy));
        spy.failAt = -1;
        spy.corruptAt = 1;
        XnMultiAxisProbeRequest corruptReq = req;
        corruptReq.user = &spy;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&corruptReq, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));
        XN_CHECK_EQ(spy.nCalls, 1);

        /* **布局自证**：请求 / 结果的 `structSize` 不符 ⇒ `XN_BAD_PARAM`，
         *    且**出参逐字节未改写**（不静默按旧布局解释）。 */
        memset(&spy, 0, sizeof(spy));
        spy.failAt = -1;
        spy.corruptAt = -1;
        XnMultiAxisProbeRequest badSizeReq = req;
        badSizeReq.structSize = static_cast<int32_t>(sizeof(XnMultiAxisProbeRequest)) + 1;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&badSizeReq, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));

        ProbeSentinelInit(&res);
        res.structSize = static_cast<int32_t>(sizeof(XnMultiAxisProbeResult)) + 1;
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&req, &res), XN_BAD_PARAM);
        XN_CHECK_EQ(res.structSize, static_cast<int32_t>(sizeof(XnMultiAxisProbeResult)) + 1);

        /* **空指针**：请求 / 结果为空 ⇒ `XN_BAD_PARAM`。 */
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(nullptr, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&req, nullptr), XN_BAD_PARAM);

        /* **采样间隔 / 刀位数非法** ⇒ `XN_BAD_PARAM` ＋ 出参未改写。 */
        XnMultiAxisProbeRequest badStride = req;
        badStride.stride = 0;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&badStride, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));

        XnMultiAxisProbeRequest badCount = req;
        badCount.nSamples = -1;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&badCount, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));

        XnMultiAxisProbeRequest nullSamples = req;
        nullSamples.samples = nullptr;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&nullSamples, &res), XN_BAD_PARAM);
        XN_CHECK_TRUE(ProbeSentinelIntact(&res));

        /* **零刀位** ⇒ 合法（无刀位可探测）⇒ `XN_OK` ＋ 零次探测。 */
        XnMultiAxisProbeRequest emptyReq = req;
        emptyReq.nSamples = 0;
        emptyReq.samples = nullptr;
        memset(&spy, 0, sizeof(spy));
        spy.failAt = -1;
        spy.corruptAt = -1;
        emptyReq.user = &spy;
        ProbeSentinelInit(&res);
        XN_CHECK_STATUS_EQ(XnMultiAxis_ProbeSample(&emptyReq, &res), XN_OK);
        XN_CHECK_EQ(res.nProbed, 0);
        XN_CHECK_EQ(res.firstBadIndex, -1);
        XN_CHECK_EQ(spy.nCalls, 0);
    }

    XnArena_Destroy(arena);
}
