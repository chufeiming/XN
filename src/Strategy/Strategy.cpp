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
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status、core/mem、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy
 *  导出:   XnStrategy_Register、XnStrategy_Find、XnStrategy_Run、
 *          XnStrategy_AskParams、XnStrategy_AskDesc
 *  不变量: 策略键全局唯一；句柄可在登记表内反查；失败路径不改写调用方出参；
 *          遍历一律按索引升序（同输入 ⇒ 同输出）
 *  线程:   ctx-confined（登记在引擎初始化期完成，运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-19  rev1  初版（L6 策略实现组：注册表 / 统一入口 / 族分派）
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Pocket.h"
#include "XN/Strategy/Trochoid.h"
#include "XN/Strategy/Swarf.h"
#include "XN/Strategy/Spiral.h"
#include "XN/Strategy/Contour.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/MultiAxis.h"
#include "XN/Strategy/HSM.h"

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
typedef struct XnStratImpl {
    const char*        key;    ///< 策略键（与族契约头一致）
    XnStratFamily      family; ///< 族归属（与族契约头一致）
    XnStratGenerateFn  gen;    ///< 族生成入口
    const XnStrategyDesc* (*desc)(void);  ///< 族描述符提供者（借用视图）
    XnStatus (*check)(const void* opts, int32_t hasStock);  ///< 族前置条件核对（可空）
} XnStratImpl;

static const XnStratImpl s_impls[] = {
    { XN_STRAT_KEY_ZLEVEL, XN_STRAT_FAMILY_ZLEVEL, &XnZLevel_Generate,
      &XnZLevel_StrategyDesc, nullptr },
    { XN_STRAT_KEY_PARALLEL, XN_STRAT_FAMILY_PARALLEL, &XnParallelStrat_Generate,
      &XnParallelStrat_StrategyDesc, &XnParallelStrat_CheckPre },
    { XN_STRAT_KEY_POCKET, XN_STRAT_FAMILY_POCKET, &XnPocket_Generate,
      &XnPocket_StrategyDesc, nullptr },
    { XN_STRAT_KEY_TROCHOID, XN_STRAT_FAMILY_TROCHOID, &XnTrochoid_Generate,
      &XnTrochoid_StrategyDesc, nullptr },
    { XN_STRAT_KEY_SWARF, XN_STRAT_FAMILY_SWARF, &XnSwarf_Generate,
      &XnSwarf_StrategyDesc, nullptr },
    { XN_STRAT_KEY_SPIRAL, XN_STRAT_FAMILY_SPIRAL, &XnSpiral_Generate,
      &XnSpiral_StrategyDesc, nullptr },
    { XN_STRAT_KEY_CONTOUR, XN_STRAT_FAMILY_CONTOUR, &XnContour_Generate,
      &XnContour_StrategyDesc, nullptr },
    { XN_STRAT_KEY_FLOWLINE, XN_STRAT_FAMILY_FLOWLINE, &XnFlowline_Generate,
      &XnFlowline_StrategyDesc, nullptr },
    { XN_STRAT_KEY_REST, XN_STRAT_FAMILY_REST, &XnRest_Generate,
      &XnRest_StrategyDesc, &XnRest_CheckPre },
    { XN_STRAT_KEY_MULTIAXIS, XN_STRAT_FAMILY_MULTIAXIS, &XnMultiAxis_Generate,
      &XnMultiAxis_StrategyDesc, nullptr },
    { XN_STRAT_KEY_HSM, XN_STRAT_FAMILY_HSM, &XnHsm_Generate,
      &XnHsm_StrategyDesc, nullptr },
};

/// 注册表容量上限（固定容量 ⇒ 运行期零分配 ⇒ 零异常的前提之一）。
constexpr int32_t kStratMaxEntries = 128;

/// 策略键长度上限（`Strategy.h`：ASCII，<= 48）。
constexpr int32_t kStratKeyMax = 48;

/// 参数键名长度上限（`Strategy.h`：ASCII，<= 32）。
constexpr int32_t kStratParamNameMax = 32;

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

// ── 句柄反查（分区 + 槽位 + 世代三重比对 ⇒ 悬空句柄可判） ───────────────────
static int32_t sFindSlotByHandle(XnHandle h)
{
    if (XnHandle_Valid(h) == 0) {
        return -1;
    }
    const int64_t slot = XN_HANDLE_SLOT(h);
    if (slot < 0 || slot >= static_cast<int64_t>(s_slotCount)) {
        return -1;
    }
    const XnStratSlot& s = s_slots[slot];
    if (s.used == 0 || s.handle != h) {
        return -1;                          // 世代或分区不符 ⇒ 句柄已悬空
    }
    return static_cast<int32_t>(slot);
}

// ── 分派表查找（索引升序） ───────────────────────────────────────────────────
static const XnStratImpl* sFindImpl(const char* key)
{
    const int32_t n = static_cast<int32_t>(sizeof(s_impls) / sizeof(s_impls[0]));
    for (int32_t i = 0; i < n; ++i) {
        if (strcmp(s_impls[i].key, key) == 0) {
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

// ── 内建族登记（一次性、幂等；内建族属引擎级 ⇒ 固定登记在分区 0） ───────────
static XnStatus sRegisterBuiltins(void)
{
    if (s_builtinsReady != 0) {
        return XN_OK;                      // 幂等：登记过程只发生一次
    }
    s_builtinsReady = 1;                   // 先置位 ⇒ 递归进入时立即返回，不重复登记
    const int32_t n = static_cast<int32_t>(sizeof(s_impls) / sizeof(s_impls[0]));
    for (int32_t i = 0; i < n; ++i) {
        const XnStrategyDesc* d = s_impls[i].desc();
        if (d == nullptr) {
            return XN_STRAT_FAULT;
        }
        XnHandle h = XN_HANDLE_NULL;
        const XnStatus st = XnStrategy_Register(0, d, &h);
        if (st != XN_OK) {
            return st;
        }
    }
    return XN_OK;
}

// ── 登记策略（同名键不覆盖） ─────────────────────────────────────────────────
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

    const int32_t slot = s_slotCount;
    XnStratSlot& s = s_slots[slot];
    s.desc = *desc;                         // 描述符拷贝（params 仍是借用视图）
    s.gen = 1;
    s.used = 1;
    s.handle = XN_MAKE_HANDLE(part, slot, s.gen);
    s_slotCount = slot + 1;

    *out = s.handle;
    return XN_OK;
}

// ── 按键查找策略（未登记 ⇒ 策略段失败） ─────────────────────────────────────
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
    *out = s_slots[idx].handle;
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
    const int32_t idx = sFindSlotByHandle(strat);
    if (idx < 0) {
        return XN_STALE_HANDLE;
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
    const int32_t idx = sFindSlotByHandle(strat);
    if (idx < 0) {
        return XN_STALE_HANDLE;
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
    (void)part;                             // 分区号仅用于诊断路由
    if (out == nullptr || opts == nullptr || arena == nullptr) {
        return XN_BAD_PARAM;
    }
    if (XnHandle_Valid(op) == 0) {
        return XN_BAD_PARAM;                // 工序句柄非法
    }
    const XnStatus stReady = sRegisterBuiltins();
    if (stReady != XN_OK) {
        return stReady;
    }
    const int32_t idx = sFindSlotByHandle(strat);
    if (idx < 0) {
        return XN_STALE_HANDLE;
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
    if (impl->family != d.family) {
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
