/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Strategy.cpp
 *  模块:   strategy（L6 刀路策略） / registry（策略注册表与统一入口）
 *  职责:   策略的登记、查找、参数描述查询与刀路生成统一入口（按族分派）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **注册表是引擎级共享的静态表，不是分区实体**：策略键的不可变性是
 *      全局不变量（`Strategy.h` 不变量段的"策略键全局唯一"）。若注册表按分区
 *      存放，同一个键可在两个分区各注册一次，存档里的策略键便指向两份不同的
 *      实现——这正是 `XN_OVERFLOW` 要防的那件事。故本表**全引擎唯一**。
 *
 *      **同名键不覆盖**：键已存在即返回 `XN_OVERFLOW`，绝不替换。静默覆盖会让
 *      已存档的工艺指向错误的实现，而存档里没有任何版本标记能让调用方察觉。
 *
 *      **rev2（2026-10-20，负责人裁决 D-49）：引擎级键表 + 分区实体表"双登记"**
 *      —— D-33 把注册表定为引擎级静态表时，**未同步枚举它的消费方**：L5 的
 *      `XnOperation_Create`（`src/Setup/Setup.cpp`）按**分区实体表**校验策略
 *      （`lookupPayload(part, op->strategy, XN_STORE_STRATEGY, …)`），而引擎级
 *      静态表里的句柄**不在分区实体表里** ⇒ 查不到 ⇒ **任何工序都建不出来**
 *      （实测：`XnOperation_Create` 恒返 `XN_STRAT_FAULT`）。
 *      而 **L5 不得依赖 L6**（依赖只向下）⇒ L5 只能经实体表校验 ⇒
 *      **策略实体必须真实存在于分区的 `XN_STORE_STRATEGY` 类里**。故本文件：
 *      ① 引擎级键表仍管"键全局唯一 / 同名不覆盖 / 族分派"；
 *      ② 每个分区按需**惰性物化**该策略的实体槽位（`XN_STORE_STRATEGY`），
 *      载荷只存"引擎级槽位号"（**描述符的唯一权威仍是引擎级键表**，不复制第二份）；
 *      ③ 对外句柄有**两种形态且自描述**（见下"句柄的两种形态"）。
 *
 *      **句柄的两种形态（自描述，不依赖环境状态）**：
 *      ① **分区实体句柄**（分区已绑定时给出）：分区实体表里的
 *         `XN_STORE_STRATEGY` 实体 ⇒ **L5 的工序创建可直接引用**（这正是
 *         D-49 要修的那条链）。
 *      ② **引擎级句柄**（分区未绑定时给出）：分区号取**保留分区号 65535**、
 *         槽位号取**引擎级槽位基址 2^20** 起的区间 ⇒ 与任何真实实体句柄
 *         **不可能混淆**（真实分区的实体槽位号上限 2^18 < 2^20）。
 *         它只服务**纯引擎级消费方**（存档/工艺模板加载时的"策略是否仍存在"
 *         校验，见 `Strategy.h` 的 `XnStrategy_Find` 说明）。
 *      两种形态由**句柄自身**区分（不靠"当前线程是否绑定分区"这种环境状态），
 *      故"取到的句柄"与"解读句柄"之间没有时序耦合。
 *
 *      **统一入口只认"登记时声明的布局"**：`opts` 的首字段 `structSize` 必须
 *      等于登记时的 `optsSize`，不等即 `XN_BAD_PARAM`——不做静默重解释。
 *      传错布局若被默许，读到的就是别人的字段，且不会产生任何错误码。
 *
 *      **分派按"键 → 族实现"的固定表**（线性扫描，索引升序 ⇒ 确定性）：族枚举
 *      不足以分派（三个粗加工族共用同一个族值），而"已登记但本构建没有族
 *      实现"必须显式失败为 `XN_NOT_IMPLEMENTED`，不能落到某个默认实现上。
 *
 *      **几何未接入时的诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，几何内核
 *      （截面提取 / 环偏置 / 面识别 / 扫掠求交）不在链接里。凡**必须**做真实
 *      几何运算才能出刀路的族，统一入口一律返回 `XN_NOT_IMPLEMENTED`（MILD），
 *      **绝不**用假坐标产出"看起来像刀路"的结果——那会让上层误以为策略已
 *      实现，是比"明确未实现"更坏的半成品。各族已完整实现的部分：参数校验、
 *      失败分类判据、参数表与键名、层序列与刀路骨架编排（见各族 .cpp）。
 *
 *      **rev4（W200 / D-210 ④）：键串与族归属的唯一权威是"族自己的描述符"**——
 *      注册表**不持有**键串副本，一律经 `desc()->key` / `desc()->family` 取。
 *      此前本文件静态 include 了全部 11 个族头**只为取键串宏** ⇒ 核心依赖
 *      Component（21 篇 §5 第 3 条明文禁止，G4 门禁 D005 判红 11 项），且与
 *      §5.5"新增策略不需要改核心"字面矛盾。改后：核心**只**知道"哪个实现"，
 *      键串**单源**（族描述符是唯一权威）⇒ 不存在"两处键串漂移"的可能。
 *      ⚠️ **残余债（规范待补，不属本波）**：`s_impls[]` 仍是核心侧的一张 11 行
 *      表 ⇒ 加族仍要改核心一行 ⇒ §5.5 的"新增策略不需要改核心"**仍未兑现**。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status、core/mem、core/store、core/thread、
 *           motion/toolpath、setup/setup、strategy/common、strategy/strategy
 *  导出:   XnStrategy_Register、XnStrategy_Find、XnStrategy_Run、
 *          XnStrategy_AskParams、XnStrategy_AskDesc
 *  不变量: 策略键全局唯一；句柄可在登记表内反查；失败路径不改写调用方出参；
 *          遍历一律按索引升序（同输入 ⇒ 同输出）；分区实体槽位与引擎级槽位
 *          一一对应（同一引擎槽位在**同一分区**内至多一个实体 ⇒ 幂等物化）；
 *          引擎级句柄与真实实体句柄**位域不相交**（可无歧义互判）；
 *          **注册表不持有键串副本**（键串单源：族描述符是唯一权威）
 *  线程:   ctx-confined（登记在引擎初始化期完成，运行期只读；
 *          分区实体物化随该分区的锁域，调用线程须已绑定该分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev4  W200：修 D005×11（核心静态 include 全部 11 个族头 ⇒
 *                    核心依赖 Component ⇒ 21 篇 §5 第 3 条违规）——注册表**不再
 *                    静态 include 族头**；键串与族归属改由**族自己的描述符**取
 *                    （`desc()->key` / `desc()->family`）⇒ 键串单源、核心不依赖
 *                    族头 ⇒ D005 消红。零 ABI、零公共 API 变更（公共结构体与
 *                    注册表的对外接口一个字段都没动）；族的行为一字未改。
 *      2026-10-20  rev3  W58：参数表边界/默认值的**非有限拒绝**（D-94 第三类
 *                    浮点入参：入参是结构体指针 ⇒ 审它的全部浮点字段）——
 *                    `XnStrategy_Register` 拒带非有限 `minVal` / `maxVal` /
 *                    `defVal` 的参数表（`XN_BAD_PARAM`）；判据被架空的实测见
 *                    `src/Plan/Batch.cpp` 的批处理越界判据（NaN 边界 ⇒ 越界值
 *                    999.0 被静默接受）。零 ABI（公共头只加注释）。
 *      2026-10-20  rev2  D-49：双登记（引擎级键表 + 分区实体表惰性物化）、
 *                    句柄两形态自描述（分区实体句柄 / 引擎级句柄）
 *      2026-10-19  rev1  初版（L6 策略实现组：注册表 / 统一入口 / 族分派）
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"

// ⚠️ **本文件（注册表 ＝ 核心）不得 include 任何族头**（21 篇 §5 第 3 条：
// "Core 不得依赖 Component"；由 G4 门禁 `depscan.py` 的 D005 规则判红）。
//
// **rev4（W200 / D-210 ④）**：此前本文件**静态 include 了全部 11 个族头**，只为
// 取每族的键串宏 `XN_STRAT_KEY_*`（另加族枚举别名 `XN_STRAT_FAMILY_*`）⇒ 核心
// 依赖 Component ⇒ D005 判红 11 项，且与 21 篇 §5.5"新增策略不需要改核心"
// **字面矛盾**（每加一族就要改核心三处，其中一处正是被明文禁止的方向）。
//
// ⇒ **处置**：键串与族归属改由**族自己的描述符**索取（`desc()->key` /
// `desc()->family`）⇒ **键串单源**（族的描述符是唯一权威，核心不再复制第二份）
// ⇒ ⇒ 核心**不再依赖族头** ⇒ D005 消红。
//
// **为什么可行（本文件实测复核）**：11 个族头对本文件的**唯一贡献就是键串宏**——
// ① 族生成入口 / 描述符提供者 / 前置条件回调**全部**是本文件下方的本地
// `extern "C"` 前置声明（见下）；② 族枚举 `XN_FAM_*` 在**核心头**
// `XN/Strategy/Strategy.h` 里；③ 本文件**不引用任何族特有类型**（族选项结构体
// 一个都不出现）⇒ 去掉 include 后，核心对族**没有任何类型依赖**。
//
// @note **族的注册机制一字未动**：`s_impls[]` 仍是核心侧的一张 11 行表，族实现
//       仍由本地前置声明绑定 ⇒ **21 篇 §5.5 的"新增策略不需要改核心"仍未兑现**
//       （那是**规范待补**项：措辞须与"族清单由 `s_impls[]` 一处承担"的构建形态
//       对齐）——**不在本波范围内**。

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 内建族的生成入口与描述符提供者（各族的 .cpp 提供；不经公共头暴露）──────
// **公共头是冻结的 ABI 面**：族实现入口属 L6 层内部符号，只在本组内部可见，
//   不写进公共头（那会动 ABI 面），故在此显式声明一次。
extern "C" XnStatus XnZLevel_Generate(const void* opts, const XnStratCommon* common,
                                      XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnParallelStrat_Generate(const void* opts, const XnStratCommon* common,
                                             XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnPocket_Generate(const void* opts, const XnStratCommon* common,
                                      XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnTrochoid_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnSwarf_Generate(const void* opts, const XnStratCommon* common,
                                     XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnSpiral_Generate(const void* opts, const XnStratCommon* common,
                                       XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnContour_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnFlowline_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnRest_Generate(const void* opts, const XnStratCommon* common,
                                    XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnMultiAxis_Generate(const void* opts, const XnStratCommon* common,
                                          XnHandle op, XnArena* arena, XnToolpath** out);
extern "C" XnStatus XnHsm_Generate(const void* opts, const XnStratCommon* common,
                                   XnHandle op, XnArena* arena, XnToolpath** out);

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

// ── 族前置条件核对回调（签名：选项 + 残料模型是否可用） ───────────────────────
// **为什么放在统一入口**：部分前置条件依赖**引擎上下文**而非族内参数——
//   典型如平行加工的"自动取向要求残料模型可用"。族内无从得知残料是否可用，
//   故由入口在分派前把上下文事实传给族，族只负责判定。
extern "C" XnStatus XnParallelStrat_CheckPre(const void* opts, int32_t hasStock);
extern "C" XnStatus XnRest_CheckPre(const void* opts, int32_t hasStock);

// ── 族生成入口的函数指针类型（分派表用） ────────────────────────────────────
typedef XnStatus (*XnStratGenerateFn)(const void* opts, const XnStratCommon* common,
                                       XnHandle op, XnArena* arena, XnToolpath** out);

// ── 族实现分派表（键 → 族实现；线性扫描，索引升序 ⇒ 确定性） ─────────────────
//
// ⚠️ **rev4（W200）**：本表**不再持有键串与族归属**——两者一律向**族自己的描述符**
// 索取（`desc()->key` / `desc()->family`）⇒ **键串单源**（族描述符是唯一权威）。
// 原因：持有键串就得静态 include 族头取宏 ⇒ 核心依赖 Component ⇒ D005 判红
// （21 篇 §5 第 3 条）。改后核心**只**知道"哪个实现"，不再复制族的事实。
//
// @note 表**仍是核心侧的一张 11 行表**：族的登记清单仍由核心承担（21 篇 §5.5
//       的"新增策略不需要改核心"尚未兑现 ⇒ 规范待补，不属本波）。
typedef struct XnStratImpl {
    XnStratGenerateFn  gen;    ///< 族生成入口
    const XnStrategyDesc* (*desc)(void);  ///< 族描述符提供者（借用视图）
    XnStatus (*check)(const void* opts, int32_t hasStock);  ///< 族前置条件核对（可空）
} XnStratImpl;

static const XnStratImpl s_impls[] = {
    { &XnZLevel_Generate,      &XnZLevel_StrategyDesc,      nullptr },
    { &XnParallelStrat_Generate, &XnParallelStrat_StrategyDesc, &XnParallelStrat_CheckPre },
    { &XnPocket_Generate,      &XnPocket_StrategyDesc,      nullptr },
    { &XnTrochoid_Generate,    &XnTrochoid_StrategyDesc,    nullptr },
    { &XnSwarf_Generate,       &XnSwarf_StrategyDesc,       nullptr },
    { &XnSpiral_Generate,      &XnSpiral_StrategyDesc,      nullptr },
    { &XnContour_Generate,     &XnContour_StrategyDesc,     nullptr },
    { &XnFlowline_Generate,    &XnFlowline_StrategyDesc,    nullptr },
    { &XnRest_Generate,        &XnRest_StrategyDesc,        &XnRest_CheckPre },
    { &XnMultiAxis_Generate,   &XnMultiAxis_StrategyDesc,   nullptr },
    { &XnHsm_Generate,         &XnHsm_StrategyDesc,         nullptr },
};

// ── 族描述符（**借用视图**；进程级寿命） ──────────────────────────────────────
//
// @note `desc()` 返回 `nullptr` 的情形**已在登记期判红**（`sRegisterBuiltins`：
//       `XN_STRAT_FAULT`）⇒ 到达这里的读点**必然**拿到非空指针。此处仍做防御：
//       判据一旦被绕过（登记路径被改写），返回**空键** ⇒ 查找不命中 ⇒
//       显式"未实现"/"自相矛盾"，**绝不**解引用空指针。
static const XnStrategyDesc* sImplDesc(const XnStratImpl* impl)
{
    if (impl == nullptr) {
        return nullptr;
    }
    return impl->desc();
}

/// 族策略键（**唯一来源：族自己的描述符**）。
static const char* sImplKey(const XnStratImpl* impl)
{
    const XnStrategyDesc* d = sImplDesc(impl);
    return (d != nullptr) ? d->key : "";
}

/// 注册表容量上限（固定容量 ⇒ 运行期零分配 ⇒ 零异常的前提之一）。
constexpr int32_t kStratMaxEntries = 128;

/// 策略键长度上限（`Strategy.h`：ASCII，<= 48）。
constexpr int32_t kStratKeyMax = 48;

/// 参数键名长度上限（`Strategy.h`：ASCII，<= 32）。
constexpr int32_t kStratParamNameMax = 32;

/// 引擎级句柄的**保留分区号**（分区号上限 65535，见 `src/Core/Store.cpp` 的
/// `kMaxPartitionId`）。
///
/// @note 与真实分区号**取值域相交**（65535 本身是合法分区号），故**不能单靠它**
///       区分句柄形态——必须与"引擎级槽位基址"合用（见下）。
constexpr int32_t kEnginePartId = 65535;

/// 引擎级句柄的**槽位基址**（真实分区的实体槽位号上限 262144 = 2^18）。
///
/// @why 取 2^20：使"引擎级句柄"与"任何真实实体句柄"**位域不相交** ⇒ 两种形态
///      可由句柄自身无歧义互判，**不依赖"当前线程是否绑定分区"这种环境状态**
///      （后者会让"取句柄"与"解读句柄"之间产生时序耦合）。
constexpr int64_t kEngineSlotBase = 1 << 20;

/// 单分区内可容纳的策略实体数上限（引擎级键表上限 128 ⇒ 每分区至多 128 个
/// 策略实体；此处留一倍余量）。
constexpr int32_t kMaxPartitionStrategies = 256;

// ── 注册表静态存储（引擎级共享；初始化期登记、运行期只读） ──────────────────
typedef struct XnStratSlot {
    XnStrategyDesc desc;   ///< 描述符拷贝（key/name/params 为借用视图）
    XnHandle       handle; ///< 对外句柄（槽位号 + 世代号）
    int32_t        gen;    ///< 世代号（登记项作废时递增）
    int32_t        used;   ///< 非 0 = 槽位已占用
} XnStratSlot;

static XnStratSlot s_slots[kStratMaxEntries];  ///< 登记项（索引升序遍历）
static int32_t     s_slotCount = 0;            ///< 已占用槽位数
static int32_t     s_builtinsReady = 0;        ///< 非 0 = 内建族已登记

// ── 键查找（线性扫描，索引升序 ⇒ 与哈希表迭代序无关） ───────────────────────
static int32_t sFindSlotByKey(const char* key)
{
    for (int32_t i = 0; i < s_slotCount; ++i) {
        if (s_slots[i].used != 0 && strcmp(s_slots[i].desc.key, key) == 0) {
            return i;
        }
    }
    return -1;
}

// ── 句柄形态判别（**自描述**：两种形态的位域不相交） ─────────────────────────
//
// ① 引擎级句柄：分区号 == `kEnginePartId` 且槽位号 >= `kEngineSlotBase`
//    ——"分区未绑定"时给出（纯引擎级消费方：存档/模板加载校验）。
// ② 分区实体句柄：其余一切 —— 分区实体表里的 `XN_STORE_STRATEGY` 实体
//    ——"分区已绑定"时给出（可被 L5 的工序创建直接引用）。
static XnHandle sEngineHandle(int32_t slot, int32_t gen)
{
    return XN_MAKE_HANDLE(kEnginePartId, kEngineSlotBase + static_cast<int64_t>(slot),
                          gen);
}

static bool sIsEngineHandle(XnHandle h)
{
    return XN_HANDLE_PARTITION(h) == kEnginePartId &&
           XN_HANDLE_SLOT(h) >= kEngineSlotBase;
}

// ── 分区实体表里的策略实体载荷（**实现私有**；不进公共头、不承诺 ABI） ────────
//
// @note 只存"引擎级槽位号"：描述符的**唯一权威**是引擎级键表。分区实体是它在
//       某个分区里的**引用**，若把描述符也复制一份，就会出现两个真相来源
//       （改了引擎级那一份，分区里那份不变 ⇒ 同一分区出现两个不同策略）。
typedef struct XnStratEntity {
    int32_t engineSlot;  ///< 引擎级键表中的槽位号（描述符所在地）
} XnStratEntity;

// ── 取当前线程绑定的分区（**可空**：未绑定时 `*out == nullptr`） ──────────────
//
// @note `XnThread_Current` 在未绑定时写 NULL 并返回 `XN_OK`（不是失败）。
static XnStatus sBoundPartition(XnPartition** out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPartition* p = nullptr;
    const XnStatus st = XnThread_Current(&p);
    if (st != XN_OK) {
        return st;
    }
    *out = p;
    return XN_OK;
}

// ── 分区实体物化（低层）：找到（或建立）某引擎级槽位对应的策略实体 ───────────
//
// @note **幂等**：已存在则直接返回既有句柄（**不新建**）⇒ 反复查询同一策略
//       不会在分区里堆出一串重复实体。
// @note 遍历按**槽位号升序**（`XnStore_Enumerate` 的顺序即契约）⇒ 同一分区
//       的实体集合与创建历史无关。
static XnStatus sMaterializeEntity(XnPartition* p, int32_t engineSlot, XnHandle* out)
{
    if (p == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    int32_t nAll = 0;
    const XnStatus stCount = XnStore_Count(p, XN_STORE_STRATEGY, &nAll);
    if (stCount != XN_OK) {
        return stCount;
    }
    if (nAll > 0) {
        if (nAll > kMaxPartitionStrategies) {
            return XN_OVERFLOW;            // 固定容量表不够：显式失败，不做部分枚举
        }
        XnHandle local[kMaxPartitionStrategies];
        int32_t nLocal = 0;
        const XnStatus stEnum = XnStore_Enumerate(p, XN_STORE_STRATEGY, local,
                                                  kMaxPartitionStrategies, &nLocal);
        if (stEnum != XN_OK) {
            return stEnum;                 // XN_OVERFLOW：需求数已由实体表写入
        }
        for (int32_t i = 0; i < nLocal; ++i) {
            void* payload = nullptr;
            if (XnStore_Lookup(p, local[i], &payload) != XN_OK) {
                continue;                   // 槽位已回收：跳过
            }
            const XnStratEntity* ent = static_cast<const XnStratEntity*>(payload);
            if (ent->engineSlot == engineSlot) {
                *out = local[i];
                return XN_OK;              // 已有：幂等返回
            }
        }
    }
    // 未找到 ⇒ 新建（**创建是最后一步可失败动作** ⇒ 失败不留半成品）
    XnHandle h = XN_HANDLE_NULL;
    const XnStatus stCreate = XnStore_Create(p, XN_STORE_STRATEGY,
                                             static_cast<int64_t>(sizeof(XnStratEntity)),
                                             &h);
    if (stCreate != XN_OK) {
        return stCreate;                   // XN_OVERFLOW（配额）/ XN_OOM
    }
    void* payload = nullptr;
    const XnStatus stLook = XnStore_Lookup(p, h, &payload);
    if (stLook != XN_OK) {
        return stLook;
    }
    static_cast<XnStratEntity*>(payload)->engineSlot = engineSlot;
    *out = h;
    return XN_OK;
}

// ── 内建族按分区惰性登记（11 族；**每个分区各有一份**实体槽位） ─────────────
//
// @why 必须在**每个分区**各有一份：D-49 的根因正是"引擎级句柄不在分区实体表里"
//      ⇒ L5 的工序创建查不到策略。登记是**分区级**事实（策略要能在本分区的
//      工序树里被引用），不是引擎级事实。
// @note 幂等：已登记过的族不重复建槽位 ⇒ 反复查询不会堆出重复实体。
// @note 只登记**引擎级键表里已存在**的内建族（键 → 槽位号经 `sFindSlotByKey`
//       反查，不假定内建族占据固定槽位号）。
static XnStatus sEnsurePartitionBuiltins(XnPartition* p)
{
    const int32_t n = static_cast<int32_t>(sizeof(s_impls) / sizeof(s_impls[0]));
    for (int32_t i = 0; i < n; ++i) {
        /* rev4（W200）：键取自**族自己的描述符**（`desc()->key`）⇒ 核心不再持有
         * 键串副本 ⇒ 不再需要族头 ⇒ 核心不依赖 Component（D005）。 */
        const int32_t slot = sFindSlotByKey(sImplKey(&s_impls[i]));
        if (slot < 0) {
            return XN_STRAT_FAULT;       // 内建族不在引擎级键表 ⇒ 注册表自相矛盾
        }
        XnHandle h = XN_HANDLE_NULL;
        const XnStatus st = sMaterializeEntity(p, slot, &h);
        if (st != XN_OK) {
            return st;
        }
    }
    return XN_OK;
}

// ── 分区策略物化（对外唯一落点）：先登记内建族，再物化目标策略 ──────────────
static XnStatus sMaterialize(XnPartition* p, int32_t engineSlot, XnHandle* out)
{
    if (p == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stBuiltins = sEnsurePartitionBuiltins(p);
    if (stBuiltins != XN_OK) {
        return stBuiltins;
    }
    return sMaterializeEntity(p, engineSlot, out);
}

// ── 句柄 → 引擎级槽位号（两种形态统一入口） ─────────────────────────────────
//
// @note 引擎级句柄：直接解出槽位号并核对世代号（世代不符 ⇒ 悬空）。
// @note 分区实体句柄：经**分区实体表**反查（世代与分区校验都收敛在实体表里，
//       本入口不重复实现一遍）。
static XnStatus sEngineSlotOf(XnHandle h, int32_t* outSlot)
{
    if (outSlot == nullptr) {
        return XN_BAD_PARAM;
    }
    if (XnHandle_Valid(h) == 0) {
        return XN_STALE_HANDLE;            // 空句柄 / 世代号为 0
    }
    if (sIsEngineHandle(h)) {
        const int64_t slot = XN_HANDLE_SLOT(h) - kEngineSlotBase;
        if (slot < 0 || slot >= static_cast<int64_t>(s_slotCount)) {
            return XN_STALE_HANDLE;
        }
        const XnStratSlot& s = s_slots[slot];
        if (s.used == 0 || s.handle != h) {
            return XN_STALE_HANDLE;        // 世代不符 ⇒ 句柄已悬空
        }
        *outSlot = static_cast<int32_t>(slot);
        return XN_OK;
    }
    // 分区实体句柄：先解出分区对象（只能经绑定关系取，见 Store.h 的说明）
    XnPartition* p = nullptr;
    const XnStatus stPart = sBoundPartition(&p);
    if (stPart != XN_OK) {
        return stPart;
    }
    if (p == nullptr) {
        return XN_WRONG_PARTITION;        // 未绑定分区 ⇒ 无从解析分区实体
    }
    int32_t id = 0;
    const XnStatus stId = XnThread_PartitionId(p, &id);
    if (stId != XN_OK) {
        return stId;
    }
    if (id != XN_HANDLE_PARTITION(h)) {
        return XN_WRONG_PARTITION;        // 句柄属其它分区
    }
    void* payload = nullptr;
    const XnStatus stLook = XnStore_Lookup(p, h, &payload);
    if (stLook != XN_OK) {
        return stLook;                     // XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    const XnStatus stCls = XnStore_ClassOf(p, h, &cls);
    if (stCls != XN_OK) {
        return stCls;
    }
    if (cls != XN_STORE_STRATEGY) {
        return XN_STALE_HANDLE;           // "不是该类实体"与"句柄悬空"对调用方同义
    }
    const XnStratEntity* ent = static_cast<const XnStratEntity*>(payload);
    const int32_t slot = ent->engineSlot;
    if (slot < 0 || slot >= s_slotCount || s_slots[slot].used == 0) {
        return XN_STALE_HANDLE;
    }
    *outSlot = slot;
    return XN_OK;
}

// ── 分派表查找（索引升序） ───────────────────────────────────────────────────
static const XnStratImpl* sFindImpl(const char* key)
{
    const int32_t n = static_cast<int32_t>(sizeof(s_impls) / sizeof(s_impls[0]));
    for (int32_t i = 0; i < n; ++i) {
        /* rev4（W200）：键取自**族自己的描述符**（`desc()->key`）——与引擎级键表
         * 里登记的键**同源**（两者都来自族描述符）⇒ 不会出现"两处键串漂移"。 */
        if (strcmp(sImplKey(&s_impls[i]), key) == 0) {
            return &s_impls[i];
        }
    }
    return nullptr;
}

// ── ASCII 键合法性（可打印、无空白） ─────────────────────────────────────────
static bool sAsciiKeyOk(const char* s, int32_t maxLen)
{
    int32_t n = 0;
    for (; s[n] != '\0'; ++n) {
        const unsigned char c = static_cast<unsigned char>(s[n]);
        if (c < 0x21u || c > 0x7Eu) {
            return false;
        }
        if (n >= maxLen) {
            return false;
        }
    }
    return n > 0;
}

// ── 描述符合法性校验（键、选项大小、参数表结尾与 offset 范围） ───────────────
static XnStatus sValidateDesc(const XnStrategyDesc* desc)
{
    if (desc->optsSize <= 0) {
        return XN_BAD_PARAM;                // 宿主选项结构体字节数必须为正
    }
    if (desc->nParams < 0) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiKeyOk(desc->key, kStratKeyMax)) {
        return XN_BAD_PARAM;                // 键为空 / 超长 / 非可打印 ASCII
    }
    if (desc->nParams > 0 && desc->params == nullptr) {
        return XN_BAD_PARAM;
    }
    for (int32_t i = 0; i < desc->nParams; ++i) {
        const XnParamDesc& p = desc->params[i];
        if (!sAsciiKeyOk(p.name, kStratParamNameMax)) {
            return XN_BAD_PARAM;
        }
        if (p.offset < 0 || p.offset >= desc->optsSize) {
            return XN_BAD_PARAM;            // offset 必须落在宿主选项结构体内
        }
        /* **第三类浮点入参（D-94）**：参数表的三个 double 是**判据**，不是装饰。
         *   ① `minVal` / `maxVal` 是**越界判据的两端**：`src/Plan/Batch.cpp` 的
         *      批处理越界判据写作
         *          `ranged && pd.minVal <= pd.maxVal &&
         *           (value < pd.minVal || value > pd.maxVal)`
         *      ——NaN 边界让**第一项恒为 false**（NaN 与任何值比较恒假）⇒
         *      **整个越界判据被架空** ⇒ 越界值（实测 999.0 > maxVal 10.0）
         *      被**静默接受**并写进参数集 ⇒ 判据静默失效（不是"值不准"）。
         *   ② `defVal` 是**模板解析结果的"引擎默认值"**（`src/Plan/Template.cpp`
         *      的 `rec.v = params[i].defVal`）⇒ NaN 默认值会一路进工艺参数集。
         *   ⇒ 处置：**登记时一次拒**（`XN_BAD_PARAM`）——不夹值、不换缺省、不静默
         *      忽略；坏描述符根本进不了注册表，被架空的判据即不可达。
         *      边界须有限是**登记契约**的一部分（`Strategy.h` 的 @retval 已注）。*/
        if (!isfinite(p.minVal) || !isfinite(p.maxVal) || !isfinite(p.defVal)) {
            return XN_BAD_PARAM;            // 参数表的边界与默认值必须有限
        }
    }
    /* 参数表以 name == NULL 结尾是契约的一部分（表项数 = nParams，终止项在表内）。*/
    if (desc->params != nullptr && desc->params[desc->nParams].name != nullptr) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 通用参数合法性校验（跨族同义量：一次校验，各族共用） ─────────────────────
static XnStatus sValidateCommon(const XnStratCommon* c)
{
    if (!isfinite(c->chordTol) || !(c->chordTol > 0.0)) {
        return XN_BAD_PARAM;                // 弦高公差必须为正且有限
    }
    if (!isfinite(c->stepover) || !(c->stepover > 0.0)) {
        return XN_BAD_PARAM;                // 刀轨间距必须为正且有限
    }
    if (c->passes < 1) {
        return XN_BAD_PARAM;                // 走刀次数至少 1
    }
    if (!isfinite(c->safeZ)) {
        return XN_BAD_PARAM;                // 安全面高度必须有限（负值 = 毛坯顶面）
    }
    return XN_OK;
}

// ── 引擎级键表登记（键全局唯一；同名不覆盖） ────────────────────────────────
//
// @note 与"分区实体表登记"是**两件事**：本函数只管引擎级键表（描述符的唯一
//       权威）；分区实体由 `sMaterialize` **按分区惰性物化**。
static XnStatus sRegisterEngine(const XnStrategyDesc* desc)
{
    const XnStatus stValid = sValidateDesc(desc);
    if (stValid != XN_OK) {
        return stValid;
    }
    if (sFindSlotByKey(desc->key) >= 0) {
        return XN_OVERFLOW;                 // 同名已登记：绝不覆盖
    }
    if (s_slotCount >= kStratMaxEntries) {
        return XN_OVERFLOW;                 // 注册表已满
    }
    const int32_t slot = s_slotCount;
    XnStratSlot& s = s_slots[slot];
    s.desc = *desc;                         // 描述符拷贝（params 仍是借用视图）
    s.gen = 1;
    s.used = 1;
    s.handle = sEngineHandle(slot, s.gen);
    s_slotCount = slot + 1;
    return XN_OK;
}

// ── 内建族登记（**引擎级**、一次性、幂等） ───────────────────────────────────
//
// @note rev2（D-49）：内建族**只进引擎级键表**；它们在各分区的实体槽位由
//       `sEnsurePartitionBuiltins` **按分区惰性登记**（分区首次需要策略时）。
// @note 幂等且可重入：键已在引擎级键表里 ⇒ 跳过（不重复登记）⇒ 上一次登记
//       中途失败后重试仍能收敛（不会因"同名"而永久卡死）。
static XnStatus sRegisterBuiltins(void)
{
    if (s_builtinsReady != 0) {
        return XN_OK;                      // 幂等：登记过程只发生一次
    }
    const int32_t n = static_cast<int32_t>(sizeof(s_impls) / sizeof(s_impls[0]));
    for (int32_t i = 0; i < n; ++i) {
        const XnStrategyDesc* d = s_impls[i].desc();
        if (d == nullptr) {
            return XN_STRAT_FAULT;
        }
        if (sFindSlotByKey(d->key) >= 0) {
            continue;                      // 已在引擎级键表里（重入）⇒ 跳过
        }
        const XnStatus st = sRegisterEngine(d);
        if (st != XN_OK) {
            return st;
        }
    }
    s_builtinsReady = 1;                   // 全部登记成功后才置位
    return XN_OK;
}

// ── 登记策略（**双登记**：引擎级键表 + 分区实体表；同名键不覆盖） ────────────
//
// @note rev2（D-49）：`part` **直到现在才真正有用途**——它决定策略实体登记到
//       **哪个分区**的实体表里。`out` 返回的**是该分区的实体句柄** ⇒ L5 的
//       `XnOperation_Create` 能把它写进 `XnOperation.strategy` 并解析得到。
// @note **分区未绑定**时（纯引擎级用法：存档/模板加载时校验"策略是否仍存在"）：
//       只登记引擎级键表，`out` 返回**引擎级句柄**（保留分区号 + 引擎级槽位
//       基址 ⇒ 与任何真实实体句柄位域不相交）。该句柄**不可**用于建工序
//       （建工序需要分区）。
// @note **跨区登记被拒绝**：实体表不做跨区写（"分区即锁域"）⇒ 线程绑定的分区号
//       与 `part` 不符即 `XN_WRONG_PARTITION`。
extern "C" XnStatus XnStrategy_Register(int32_t part, const XnStrategyDesc* desc,
                                        XnHandle* out)
{
    if (desc == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (part < 0 || part > 0xFFFF) {
        return XN_BAD_PARAM;                // 分区号须落在句柄分区位内
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    const XnStatus stValid = sValidateDesc(desc);
    if (stValid != XN_OK) {
        return stValid;
    }
    if (sFindSlotByKey(desc->key) >= 0) {
        return XN_OVERFLOW;                 // 同名已登记：绝不覆盖
    }
    if (s_slotCount >= kStratMaxEntries) {
        return XN_OVERFLOW;                 // 注册表已满
    }

    /* 分区解析：实体表不做跨区写 ⇒ 线程必须已绑定 `part`。 */
    XnPartition* p = nullptr;
    const XnStatus stPart = sBoundPartition(&p);
    if (stPart != XN_OK) {
        return stPart;
    }
    if (p != nullptr) {
        int32_t id = 0;
        const XnStatus stId = XnThread_PartitionId(p, &id);
        if (stId != XN_OK) {
            return stId;
        }
        if (id != part) {
            return XN_WRONG_PARTITION;      // 绑到的分区不是调用方指定的那个
        }
    }

    /* 引擎级槽位号**先占不提交**（分区实体的载荷要引用它）：物化失败则不提交
     * ⇒ 不留"键已登记但实体没有"的半登记状态。 */
    const int32_t slot = s_slotCount;
    XnHandle h = XN_HANDLE_NULL;
    if (p != nullptr) {
        const XnStatus stEnt = sMaterialize(p, slot, &h);
        if (stEnt != XN_OK) {
            return stEnt;                   // XN_OVERFLOW（配额）/ XN_OOM
        }
    }
    XnStratSlot& s = s_slots[slot];
    s.desc = *desc;                         // 描述符拷贝（params 仍是借用视图）
    s.gen = 1;
    s.used = 1;
    s.handle = sEngineHandle(slot, s.gen);
    s_slotCount = slot + 1;

    *out = (p != nullptr) ? h : s.handle;   // 分区实体句柄 / 引擎级句柄
    return XN_OK;
}

// ── 按键查找策略（未登记 ⇒ 策略段失败） ─────────────────────────────────────
//
// @note rev2（D-49）：**分区已绑定**时，本入口在该分区**惰性物化**该策略的实体
//       （并顺带登记该分区的 11 个内建族）⇒ 返回的句柄是**分区实体句柄**，
//       可被 L5 的工序创建直接引用（这正是 D-49 要修的那条断链）。
// @note **分区未绑定**时返回**引擎级句柄**（纯引擎级消费方：存档/模板校验）。
extern "C" XnStatus XnStrategy_Find(const char* key, XnHandle* out)
{
    if (key == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiKeyOk(key, kStratKeyMax)) {
        return XN_BAD_PARAM;
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    const int32_t idx = sFindSlotByKey(key);
    if (idx < 0) {
        return XN_STRAT_FAULT;             // 未登记
    }
    XnPartition* p = nullptr;
    const XnStatus stPart = sBoundPartition(&p);
    if (stPart != XN_OK) {
        return stPart;
    }
    if (p != nullptr) {
        const XnStatus stMat = sMaterialize(p, idx, out);
        if (stMat != XN_OK) {
            return stMat;                   // XN_OVERFLOW（配额）/ XN_OOM
        }
        return XN_OK;
    }
    *out = s_slots[idx].handle;            // 引擎级句柄（分区未绑定）
    return XN_OK;
}

// ── 查询参数描述表（借用视图） ───────────────────────────────────────────────
extern "C" XnStatus XnStrategy_AskParams(XnHandle strat, const XnParamDesc** params,
                                         int32_t* n, int32_t* optsSize)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    int32_t idx = 0;
    const XnStatus stSlot = sEngineSlotOf(strat, &idx);
    if (stSlot != XN_OK) {
        return stSlot;                      // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    *params = s_slots[idx].desc.params;     // 借用视图：指向注册时的表
    *n = s_slots[idx].desc.nParams;
    if (optsSize != nullptr) {
        *optsSize = s_slots[idx].desc.optsSize;
    }
    return XN_OK;
}

// ── 查询策略描述符（键 / 族 / 版本 / 前置条件 / 选项大小） ────────────────────
extern "C" XnStatus XnStrategy_AskDesc(XnHandle strat, XnStrategyDesc* desc)
{
    if (desc == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    int32_t idx = 0;
    const XnStatus stSlot = sEngineSlotOf(strat, &idx);
    if (stSlot != XN_OK) {
        return stSlot;                      // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    *desc = s_slots[idx].desc;              // params 字段仍是借用视图
    return XN_OK;
}

// ── 读选项结构体的首字段（布局自证用；memcpy 规避别名假设） ──────────────────
static int32_t sReadStructSize(const void* opts)
{
    int32_t v = 0;
    memcpy(&v, opts, sizeof(v));
    return v;
}

// ── 统一入口：生成刀路（按族分派） ───────────────────────────────────────────
extern "C" XnStatus XnStrategy_Run(int32_t part, XnHandle strat, XnHandle op,
                                   const XnStratCommon* common, const void* opts,
                                   XnArena* arena, XnStockModel* stock, XnToolpath** out)
{
    if (out == nullptr || opts == nullptr || arena == nullptr) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    if (XnHandle_Valid(op) == 0) {
        return XN_BAD_PARAM;                // 工序句柄非法
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    int32_t idx = 0;
    const XnStatus stSlot = sEngineSlotOf(strat, &idx);
    if (stSlot != XN_OK) {
        return stSlot;                      // XN_STALE_HANDLE / XN_WRONG_PARTITION
    }
    /* 跨区引用拦截：分区实体句柄必须属调用方声明的分区（引擎级句柄无分区归属）。 */
    if (!sIsEngineHandle(strat) && XN_HANDLE_PARTITION(strat) != part) {
        return XN_WRONG_PARTITION;
    }
    const XnStrategyDesc& d = s_slots[idx].desc;

    /* 布局自证：首字段 structSize 必须等于登记时的 optsSize，不等即失败。 */
    if (sReadStructSize(opts) != d.optsSize) {
        return XN_BAD_PARAM;
    }

    /* 通用参数：可空 = 引擎默认；给定则须自证布局。 */
    XnStratCommon local;
    const XnStratCommon* cm = common;
    if (common == nullptr) {
        const XnStatus st = XnStratCommon_Default(&local);
        if (st != XN_OK) {
            return st;
        }
        cm = &local;
    } else if (common->structSize != static_cast<int32_t>(sizeof(XnStratCommon))) {
        return XN_BAD_PARAM;
    }
    const XnStatus stCommon = sValidateCommon(cm);
    if (stCommon != XN_OK) {
        return stCommon;
    }

    /* 分派：键 → 族实现。已登记但本构建无族实现 ⇒ 显式未实现，不落默认实现。 */
    const XnStratImpl* impl = sFindImpl(d.key);
    if (impl == nullptr) {
        return XN_NOT_IMPLEMENTED;
    }
    /* 族归属自洽：登记的族必须与族实现自报的族一致（自相矛盾 ⇒ 显式失败）。
     * @note rev4（W200）：族归属也改由**族自己的描述符**取（`desc()->family`）
     *       ⇒ 对内建族二者**恒等**（登记的描述符就是该族描述符的拷贝，族描述符
     *       本身不可变）⇒ 本判据自 rev4 起是**防御性**判据：它防的是"登记表与
     *       族实现指向不同描述符"这一未来可能的改动，不是今日的活判据。 */
    const XnStrategyDesc* implDesc = sImplDesc(impl);
    if (implDesc == nullptr) {
        return XN_STRAT_FAULT;              // 族实现不提供描述符 ⇒ 注册表自相矛盾
    }
    if (implDesc->family != d.family) {
        return XN_STRAT_FAULT;              // 登记的族与族实现不符 ⇒ 注册表自相矛盾
    }
    /* 族前置条件核对（依赖引擎上下文者在此核对：残料模型是否可用等）。 */
    if (impl->check != nullptr) {
        const XnStatus stPre = impl->check(opts, (stock != nullptr) ? 1 : 0);
        if (stPre != XN_OK) {
            return stPre;                    // 前置不满足 ⇒ 不分派、不出刀路
        }
    }
    return impl->gen(opts, cm, op, arena, out);
}
