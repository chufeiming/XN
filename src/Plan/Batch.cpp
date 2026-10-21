/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Batch.cpp
 *  模块:   plan（L11 工艺规划） / batch（批处理）
 *  职责:   批处理的零件列表、模板绑定、变量替换的安全边界与额定校核
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **批处理解决的是"重复件"**（12 篇 §1）：同一零件的几十台，工艺必须完全
 *      一致（参数、刀具、顺序）；手工复制必然漂移。故批处理的产出不是"一批
 *      刀路"，而是**一批可复现的工艺**。
 *
 *      **变量替换的安全边界是本层的核心纪律**（12 篇 §4 的三条）。真实事故
 *      模式是"改材料时顺手把切深也改了"——它的机理是**隐式耦合**。本层用
 *      **三条机制**切断它：
 *
 *        ① **显式标记**：只有模板里把参数值写成 `@变量名` 的参数才成为变量
 *           引用；未标记的参数**一律不动**。变量替换**不按参数名猜**。
 *        ② **语义白名单**：即使被标记，参数所属的**工艺角色**也必须允许被
 *           替换。允许替换的只有三类：**切削用量**、**刀具额定比例**、**留量**。
 *           **不可替换**的是：几何定义量、精度承诺、工艺组织、刀具实体几何。
 *           白名单是**默认拒绝**制：未在角色表登记的参数**不可替换**。
 *        ③ **替换后必须重跑约束检查**：材料变了，切深可能超刀具额定。
 *
 *      **违反额定上限时"报错"而非"钳位"**（12 篇 §4 第 3 条）：钳位会让使用
 *      者以为参数已被合理化，而"我明明填了 3 mm 却被悄悄改成 1.5 mm"在工件
 *      上表现为无法复现的差异，且事后从存档里看不出来。宁可停下报错。
 *
 *      **未定义变量必须失败**（07 篇 §14.2）：不得替换为 0 或留空——静默默认
 *      值会让整批零件用错参数，且事后无法从存档看出。
 *
 *      **角色白名单是引擎级的**：登记入口 `XnBatch_DeclareRole` 不带批处理句
 *      柄 ⇒ 角色表是**全局**的；`XnBatch_Ask` 报出的 `roles` 是**与本批相关
 *      的子集**（本批模板所绑策略的专有登记 + 跨策略通用登记），不是全表。
 *
 *      **本层不写文件**：工程文件与 NC 的实际写出属 L12 与上层；本层只声明
 *      "写到哪、怎么命名"（输出绑定）。
 *
 *      **替换后必须重跑约束检查**（12 篇 §4 第 3 条）：材料变了，切深可能超刀具
 *      额定，也**可能跑出模板继承链累积下来的稳健区间**（D-43）。本实现在
 *      替换的**校验遍**里同时查两道闸：① 策略参数表的上下界（`XnParamDesc`）；
 *      ② 模板解析结果带出的**累积区间约束**（`constrained` / `cLo` / `cHi`）。
 *      两者**来源不同、都必须查**：前者是"参数本身的合法域"，后者是"工艺人员
 *      在父模板里写下的稳健约束"。任一越界 ⇒ **报错，绝不钳位/裁剪**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **父批处理键不校验存在性**：冻结头只把"键已被占用"列为创建失败，
 *         未要求父批处理存在。本实现因此**只登记不校验**（允许先建子后建父）。
 *      ② **角色登记的"初始化期"约束无强制机制**：冻结头要求"登记只在引擎初
 *         始化期允许"，但无初始化钩子可依。本实现以**幂等 + 冲突检测**保证
 *         运行期不漂移（同键同角色重复登记不报错；同键异角色失败）。
 *      ③ **角色登记的粒度**：冻结头只把"角色不同"列为失败。本实现把**额定
 *         对应（limit）不同**也判为冲突——同一条登记里两个互相矛盾的额定
 *         对应同样是知识库自相矛盾。登记粒度取 (策略键, 参数键) ⇒ 内容为
 *         (角色, 额定对应) 二元组。
 *      ④ **失败分类无承载通道**：`XnPlanFault` 是本段的结构化失败分类，但
 *         冻结头的入口只返回 `XnStatus`。本实现按契约返回 XN_PLAN_FAULT，
 *         并在实现内保留分类判定（供宿主按阶段区分）。
 *      ⑤ **XK 几何未接入**：本层**不依赖**几何——零件条目只登记标识与路径，
 *         不读几何、不算刀路，故**无诚实桩**：本文件不返回 XN_NOT_IMPLEMENTED。
 *         真正需要几何的是"按零件算刀路"，那属 L5/L6。
 *      ⑥ **额定校核的浮点入参是"门禁盲区"**（rev3，W93；承接 W91/W92 的 Plan 层残余）：`XnBatch_CheckLimits`
 *         读的 `set->items[i].v`（`XnOverride.v`）经**指针数组**到达 ⇒ 门禁
 *         **枚举不到**（`XnParamSet` 自身无 `double` 字段 ⇒ 它不是"浮点结构体"
 *         ⇒ 连盲区清单都不进）⇒ 本层**自守**。危害（实测）：`v = NaN` ⇒
 *         `v > limit` **恒假** ⇒ **超额定校核被静默跳过** ⇒ 参数集带着 NaN
 *         通过额定闸门（漏报 ⇒ 过切侧）。rev3 已在该入口补逐字段 isfinite 守卫
 *         ⇒ `NaN` / `-Inf` ⇒ `XN_BAD_PARAM`（**新增覆盖**）；**既有判据与错误码
 *         一字不动**（D-102 ①）：超限仍 `XN_PLAN_FAULT`（`+Inf` 亦然 ⇒ 走既有
 *         判据）。同批另补**数组与长度一致性**判据（`items` 为空而 `n > 0`
 *         ⇒ **野指针读** ⇒ SIGSEGV；实测崩）。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、tool/tool、machine/machine、
 *           strategy/strategy、plan/template、plan/batch
 *  导出:   XnBatch_Create、XnBatch_Ask、XnBatch_Delete、XnBatch_AddPart、
 *          XnBatch_BindTemplate、XnBatch_BindMachine、XnBatch_SetVar、
 *          XnBatch_SetOutput、XnBatch_DeclareRole、XnBatch_LookupRole、
 *          XnBatch_RoleReplaceable、XnBatch_Substitute、XnBatch_CheckLimits
 *  不变量: 角色表中未登记的参数一律不可替换（默认拒绝）；变量替换只作用于
 *          模板中显式标记 `@变量名` 的参数；替换后不钳位（超限一律失败）；
 *          未定义变量不替换为 0 或留空（失败）
 *  线程:   ctx-confined（批处理实体在引擎初始化期建、运行期读写；角色表在
 *           引擎级共享，初始化期写、运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev6  W198（续）：清掉 `XnParamDesc.type` 的**残余读点**
 *                    （D-109 ③）——参数表由宿主经 `XnStrategy_Register` 的
 *                    `desc->params` 给出（`XnStrategy_AskParams` **借出**该表；
 *                    宿主**可在登记后改写**它，见 W102 段）⇒ `pd.type` 属
 *                    **引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ 区间判据里
 *                    "先读再判"的那一处**自身**成了缺陷。处置：改**按位取值**
 *                    （`sEnumRaw`；本 TU 既有助手）后**按整数值**比。**判据与
 *                    错误码一字未动**（D-102 ①：`ranged` 的取值集合逐条不变、
 *                    仍报 `XN_PLAN_FAULT`）⇒ **合法路径逐位不变**。**零 ABI**：
 *                    公共头**一字未动**。
 *      2026-10-21  rev5  W198：清掉 `XnParamRoleEntry.role` / `.limit` 的**残余读点**
 *                    （D-109 ③）——两者是**公共结构体**的字段、宿主**可构造**
 *                    （入口 `XnBatch_DeclareRole` 收 `const XnParamRoleEntry*`）⇒
 *                    属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫
 *                    **自身**成了缺陷。处置：既有守卫（只拒 `XN_PROLE_NONE`）改
 *                    **按位取值**；登记**落笔**改 `memcpy` 写**原始整数**（避免
 *                    "把越界值赋给枚举对象"这**第二处** UB）；查重、限额
 *                    校核、回写调用方**一律按位取值**。**值域集合与错误码一字
 *                    未动**（D-102 ①：仍只拒 `XN_PROLE_NONE`、仍报 `XN_BAD_PARAM`
 *                    / `XN_PLAN_FAULT`）⇒ **合法路径逐位不变**。**零 ABI**：公共头
 *                    **一字未动**（本波**未**改任何公共头）。
 *      2026-10-20  rev4  W93（承接 W91/W92 的 Plan 层残余）：`XnBatch_CheckLimits` 补**第三类浮点入参**守卫（D-94）——
 *                    本入口读的 `set->items[i].v` 经**指针数组**到达 ⇒ 门禁**枚举不到**
 *                    ⇒ 本层自守：`NaN` / `-Inf` ⇒ `XN_BAD_PARAM`（**新增覆盖** ⇒
 *                    既有判据与错误码不动：**超限仍 `XN_PLAN_FAULT`**，`+Inf` 走既有
 *                    判据）；危害实测：改前 `v = NaN` ⇒ `v > limit` 恒假 ⇒
 *                    **超额定校核被静默跳过**（漏报 ⇒ 过切侧）。**只判非有限**：
 *                    `v <= 0` 合法 ⇒ 不判 0 / 负值。同批补**数组与长度一致性**判据
 *                    （`items` 空而 `n > 0` ⇒ 野指针读 ⇒ SIGSEGV，改前实测崩）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：批处理实体 / 角色白名单 /
 *                         变量替换 / 额定校核）
 *      2026-10-20  rev2  变量替换后**重跑继承链累积区间校验**（负责人裁决 D-43）：
 *                         与参数表范围校验并存，越界一律报错不裁剪
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Batch.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）——
//
// **前置声明**（定义见本文件下方 `sEnumRaw`）：`sLookupRole` 在其定义之前就要用
// ⇒ 先声明（与 `src/Post/NcWriter.cpp:169` 的**同款**做法）。
template <typename E>
int32_t sEnumRaw(const E& e);

// ── 容量常量（固定容量 ⇒ 运行期零分配 ⇒ 零异常的前提之一）────────────────────
constexpr int32_t kBatchMaxEntries = 32;    ///< 批处理注册表槽位数
constexpr int32_t kBatchMaxParts   = 16;    ///< 单批零件条目数上限
constexpr int32_t kBatchMaxVars    = 16;    ///< 单批变量数上限
constexpr int32_t kRoleMaxEntries  = 64;    ///< 角色白名单条目数上限
constexpr int32_t kBatchKeyMax     = 64;    ///< 批处理键长度上限（ASCII，<= 64）
constexpr int32_t kBatchPartIdMax  = 64;    ///< 零件标识长度上限
constexpr int32_t kBatchPathMax    = 192;   ///< 零件路径长度上限
constexpr int32_t kBatchVarNameMax = 32;    ///< 变量名长度上限（ASCII，<= 32）
constexpr int32_t kBatchUnitMax    = 16;    ///< 单位串长度上限
constexpr int32_t kBatchDirMax     = 192;   ///< 输出目录长度上限
constexpr int32_t kBatchPatternMax = 64;    ///< 零件文件命名模板长度上限
constexpr int32_t kRoleStratKeyMax = 48;    ///< 策略键长度上限（ASCII，<= 48）
constexpr int32_t kRoleParamKeyMax = 32;    ///< 参数键长度上限（ASCII，<= 32）

constexpr size_t kBatchKeyBuf     = static_cast<size_t>(kBatchKeyMax) + 1u;
constexpr size_t kBatchPartIdBuf  = static_cast<size_t>(kBatchPartIdMax) + 1u;
constexpr size_t kBatchPathBuf    = static_cast<size_t>(kBatchPathMax) + 1u;
constexpr size_t kBatchVarBuf     = static_cast<size_t>(kBatchVarNameMax) + 1u;
constexpr size_t kBatchUnitBuf    = static_cast<size_t>(kBatchUnitMax) + 1u;
constexpr size_t kBatchDirBuf     = static_cast<size_t>(kBatchDirMax) + 1u;
constexpr size_t kBatchPatternBuf = static_cast<size_t>(kBatchPatternMax) + 1u;
constexpr size_t kRoleStratBuf    = static_cast<size_t>(kRoleStratKeyMax) + 1u;
constexpr size_t kRoleParamBuf    = static_cast<size_t>(kRoleParamKeyMax) + 1u;

/// 零件条目的自有字符串（条目本身用 `const char*` 借用视图）。
struct XnBatchPartStr {
    char id[kBatchPartIdBuf];    ///< 零件标识副本
    char path[kBatchPathBuf];    ///< 零件路径副本
};

/// 变量的自有字符串。
struct XnBatchVarStr {
    char name[kBatchVarBuf];     ///< 变量名副本
    char unit[kBatchUnitBuf];    ///< 单位副本
};

/// 批处理注册表槽位（引擎级共享；索引升序遍历 ⇒ 确定性）。
struct XnBatchSlot {
    char           key[kBatchKeyBuf];      ///< 批处理键
    char           parentKey[kBatchKeyBuf];///< 父批处理键（空 = 无）
    XnHandle       templateH;             ///< 批级模板绑定（0 = 未绑定）
    XnHandle       machine;               ///< 批级机床绑定（0 = 未绑定）
    int32_t        nParts;                ///< 零件条目数
    XnBatchPart    parts[kBatchMaxParts];  ///< 零件条目
    XnBatchPartStr partStr[kBatchMaxParts];///< 零件条目的自有字符串
    int32_t        nVars;                 ///< 变量数
    XnBatchVar     vars[kBatchMaxVars];    ///< 变量
    XnBatchVarStr  varStr[kBatchMaxVars];  ///< 变量的自有字符串
    int32_t        nRoles;                ///< 与本批相关的角色条数
    XnParamRoleEntry roles[kRoleMaxEntries];///< 与本批相关的角色（借用视图）
    XnBatchOutput  output;                ///< 输出绑定
    char           outDir[kBatchDirBuf];      ///< 输出目录副本
    char           outPattern[kBatchPatternBuf];///< 命名模板副本
    char           outNcDir[kBatchDirBuf];    ///< NC 输出目录副本
    XnHandle       handle;                ///< 对外句柄
    int32_t        gen;                   ///< 世代号（槽位复用时递增）
    int32_t        used;                  ///< 非 0 = 槽位已占用
};

/// 角色白名单条目（引擎级共享；初始化期写、运行期只读）。
struct XnRoleSlot {
    char        stratKey[kRoleStratBuf];///< 策略键（空 = 跨策略通用登记）
    char        paramKey[kRoleParamBuf];///< 参数键
    XnParamRole role;                   ///< 工艺角色
    XnLimitKind limit;                  ///< 对应的刀具额定量
    int32_t     used;                   ///< 非 0 = 条目已占用
};

XnBatchSlot s_batches[kBatchMaxEntries];  ///< 批处理注册表
int32_t     s_batchCount = 0;            ///< 已占用批处理槽位数
XnRoleSlot  s_roles[kRoleMaxEntries];     ///< 角色白名单
int32_t     s_roleCount = 0;              ///< 已占用角色条目数

// ── Arena 分配助手（类型化；经 void* 中转以避免常量性歧义）─────────────────
template <typename T>
XnStatus sAllocArray(XnArena* arena, int64_t count, T** out)
{
    if (arena == nullptr || out == nullptr || count <= 0) {
        return XN_BAD_PARAM;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_AllocArray(arena, count,
                                           static_cast<int64_t>(sizeof(T)), &raw);
    if (st != XN_OK) {
        return st;                          // XN_OOM（配额不足）
    }
    *out = static_cast<T*>(raw);
    return XN_OK;
}

// ── ASCII 键合法性（可打印、无空白；长度受限）───────────────────────────────
bool sAsciiOk(const char* s, int32_t maxLen)
{
    if (s == nullptr) {
        return false;
    }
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

/// 字符串拷贝（截断到容量；返回是否发生截断）。
bool sCopyBounded(char* dst, size_t cap, const char* src)
{
    if (dst == nullptr || cap == 0u) {
        return false;
    }
    size_t i = 0;
    if (src != nullptr) {
        for (; src[i] != '\0' && i + 1u < cap; ++i) {
            dst[i] = src[i];
        }
    }
    const bool truncated = (src != nullptr && src[i] != '\0');
    dst[i] = '\0';
    return truncated;
}

// ── 注册表查找（线性扫描，索引升序）────────────────────────────────────────
int32_t sFindBatchByKey(const char* key)
{
    for (int32_t i = 0; i < s_batchCount; ++i) {
        if (s_batches[i].used != 0 && strcmp(s_batches[i].key, key) == 0) {
            return i;
        }
    }
    return -1;
}

int32_t sFindBatchByHandle(XnHandle h)
{
    if (XnHandle_Valid(h) == 0) {
        return -1;
    }
    const int64_t slot = XN_HANDLE_SLOT(h);
    if (slot < 0 || slot >= static_cast<int64_t>(s_batchCount)) {
        return -1;
    }
    const XnBatchSlot& s = s_batches[slot];
    if (s.used == 0 || s.handle != h) {
        return -1;                          // 世代或分区不符 ⇒ 句柄已悬空
    }
    return static_cast<int32_t>(slot);
}

int32_t sAllocBatchSlot(void)
{
    for (int32_t i = 0; i < s_batchCount; ++i) {
        if (s_batches[i].used == 0) {
            return i;
        }
    }
    if (s_batchCount >= kBatchMaxEntries) {
        return -1;
    }
    const int32_t idx = s_batchCount;
    s_batchCount = idx + 1;
    return idx;
}

// ── 角色表查找（先专有 (策略键, 参数键)，再通用 (空, 参数键)）──────────────
int32_t sFindRole(const char* stratKey, const char* paramKey)
{
    for (int32_t i = 0; i < s_roleCount; ++i) {
        if (s_roles[i].used == 0) {
            continue;
        }
        if (strcmp(s_roles[i].paramKey, paramKey) != 0) {
            continue;
        }
        if (stratKey != nullptr && stratKey[0] != '\0') {
            if (strcmp(s_roles[i].stratKey, stratKey) == 0) {
                return i;
            }
            continue;                       // 专有未命中 ⇒ 继续找通用登记
        }
        if (s_roles[i].stratKey[0] == '\0') {
            return i;                       // 通用登记
        }
    }
    return -1;
}

/// 查角色（专有优先，通用次之；未命中 ⇒ 默认拒绝）。
XnStatus sLookupRole(const char* stratKey, const char* paramKey, XnParamRoleEntry* out)
{
    if (paramKey == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    int32_t idx = sFindRole(stratKey, paramKey);
    if (idx < 0 && stratKey != nullptr && stratKey[0] != '\0') {
        idx = sFindRole(nullptr, paramKey); // 退到跨策略通用登记
    }
    if (idx < 0) {
        return XN_PLAN_FAULT;               // 未登记 ⇒ 默认不可替换
    }
    const XnRoleSlot& r = s_roles[idx];
    out->stratKey = r.stratKey;
    out->paramKey = r.paramKey;
    /* 登记表里的两个枚举字段**按位取值**再**按位写回**（D-109 ③）：宿主可在
     * `XnBatch_DeclareRole` 登记一个**值域外**的角色（既有守卫只拒 `XN_PROLE_NONE`
     * ⇒ 其余越界值**照收**）⇒ 直接 `out->role = r.role;` 既是**读**越界枚举（UB）
     * 又是"把越界值赋给枚举对象"（第二处 UB）⇒ 两处都走 `memcpy` 的原始整数
     * （合法值上**逐字节相同** ⇒ 零行为变化）。*/
    const int32_t roleRaw = sEnumRaw(r.role);
    const int32_t limitRaw = sEnumRaw(r.limit);
    memcpy(&out->role, &roleRaw, sizeof(roleRaw));
    memcpy(&out->limit, &limitRaw, sizeof(limitRaw));
    return XN_OK;
}

/// 角色是否允许被变量替换（只三类允许：切削用量 / 额定比例 / 留量）。
///
/// **按整数值判**（不读枚举值）：枚举的值域只含它列出的那几个值 ⇒ 读取越界枚举
/// 对象本身即 UB（D-109 ③）⇒ "先读再判"的守卫自身成了缺陷。`memcpy` 只拷对象
/// 表示（字节），不做枚举转换 ⇒ 对越界值安全。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

bool sRoleReplaceableRaw(int32_t roleRaw)
{
    return (roleRaw == XN_PROLE_CUTCOND) || (roleRaw == XN_PROLE_RATIO) ||
           (roleRaw == XN_PROLE_STOCK);
}

/// 查变量（同名即命中；未命中 ⇒ 未定义）。
///
/// @param unit 接收变量单位（借用视图；可空）。
bool sFindVarFull(const XnBatchSlot& b, const char* name, double* value, const char** unit)
{
    if (name == nullptr) {
        return false;
    }
    for (int32_t i = 0; i < b.nVars; ++i) {
        if (strcmp(b.vars[i].name, name) == 0) {
            if (value != nullptr) {
                *value = b.vars[i].value;
            }
            if (unit != nullptr) {
                *unit = b.vars[i].unit;
            }
            return true;
        }
    }
    return false;
}

/// 参数表查找（线性扫描，索引升序）。
int32_t sFindParamIdx(const XnParamDesc* params, int32_t n, const char* key)
{
    if (params == nullptr || key == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < n; ++i) {
        if (strcmp(params[i].name, key) == 0) {
            return i;
        }
    }
    return -1;
}

/// 取批处理所绑模板的策略键（未绑定模板 ⇒ 空串 = 只查通用登记）。
XnStatus sBatchStratKey(const XnBatchSlot& b, char* out, size_t cap)
{
    if (out == nullptr || cap == 0u) {
        return XN_BAD_PARAM;
    }
    out[0] = '\0';
    if (b.templateH == XN_HANDLE_NULL) {
        return XN_OK;
    }
    XnTemplate tmpl;
    tmpl.structSize = static_cast<int32_t>(sizeof(XnTemplate));
    const XnStatus st = XnTemplate_Ask(b.templateH, &tmpl);
    if (st != XN_OK) {
        return st;
    }
    (void)sCopyBounded(out, cap, (tmpl.stratKey != nullptr) ? tmpl.stratKey : "");
    return XN_OK;
}

}  // namespace

// ── 创建批处理实体（键已占用即失败，不覆盖）───────────────────────────────
extern "C" XnStatus XnBatch_Create(int32_t part, const XnBatchOpts* opts, XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnBatchOpts))) {
        return XN_BAD_PARAM;
    }
    if (part < 0 || part > 0xFFFF) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiOk(opts->key, kBatchKeyMax)) {
        return XN_BAD_PARAM;
    }
    const bool hasParent = (opts->parentKey != nullptr && opts->parentKey[0] != '\0');
    if (hasParent && !sAsciiOk(opts->parentKey, kBatchKeyMax)) {
        return XN_BAD_PARAM;
    }
    if (sFindBatchByKey(opts->key) >= 0) {
        return XN_PLAN_FAULT;               // 键已被占用：绝不覆盖
    }
    const int32_t idx = sAllocBatchSlot();
    if (idx < 0) {
        return XN_OVERFLOW;                // 注册表已满
    }
    XnBatchSlot& s = s_batches[idx];
    (void)sCopyBounded(s.key, kBatchKeyBuf, opts->key);
    (void)sCopyBounded(s.parentKey, kBatchKeyBuf, hasParent ? opts->parentKey : "");
    s.templateH = XN_HANDLE_NULL;
    s.machine = XN_HANDLE_NULL;
    s.nParts = 0;
    s.nVars = 0;
    s.nRoles = 0;
    s.output.dir = s.outDir;
    s.output.partPattern = s.outPattern;
    s.output.ncDir = s.outNcDir;
    s.outDir[0] = '\0';
    s.outPattern[0] = '\0';
    s.outNcDir[0] = '\0';
    s.gen = (s.gen > 0) ? (s.gen + 1) : 1;
    s.used = 1;
    s.handle = XN_MAKE_HANDLE(part, idx, s.gen);
    *out = s.handle;
    return XN_OK;
}

// ── 读取批处理实体属性（标量值拷贝；各数组为借用视图）──────────────────────
extern "C" XnStatus XnBatch_Ask(XnHandle h, XnBatch* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnBatch))) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    XnBatchSlot& s = s_batches[idx];
    out->key = s.key;
    out->parentKey = (s.parentKey[0] != '\0') ? s.parentKey : nullptr;
    out->templateH = s.templateH;
    out->machine = s.machine;
    out->nParts = s.nParts;
    out->parts = (s.nParts > 0) ? &s.parts[0] : nullptr;
    out->nVars = s.nVars;
    out->vars = (s.nVars > 0) ? &s.vars[0] : nullptr;

    /* 角色视图 = 与本批相关的子集：本批模板所绑策略的专有登记 + 通用登记。*/
    char stratKey[kRoleStratBuf];
    const XnStatus stKey = sBatchStratKey(s, stratKey, kRoleStratBuf);
    if (stKey != XN_OK) {
        return stKey;
    }
    s.nRoles = 0;
    for (int32_t i = 0; i < s_roleCount; ++i) {
        if (s_roles[i].used == 0 || s.nRoles >= kRoleMaxEntries) {
            continue;
        }
        const bool generic = (s_roles[i].stratKey[0] == '\0');
        const bool specific = (stratKey[0] != '\0' &&
                               strcmp(s_roles[i].stratKey, stratKey) == 0);
        if (!generic && !specific) {
            continue;
        }
        XnParamRoleEntry& e = s.roles[s.nRoles];
        e.stratKey = s_roles[i].stratKey;
        e.paramKey = s_roles[i].paramKey;
        /* 同 `sLookupRole`：**按位取值** ＋ **按位写入**（D-109 ③；登记表里的
         * 角色可能是宿主登记的**值域外**值 ⇒ 直读直赋都是 UB）。*/
        const int32_t roleRaw = sEnumRaw(s_roles[i].role);
        const int32_t limitRaw = sEnumRaw(s_roles[i].limit);
        memcpy(&e.role, &roleRaw, sizeof(roleRaw));
        memcpy(&e.limit, &limitRaw, sizeof(limitRaw));
        ++s.nRoles;
    }
    out->nRoles = s.nRoles;
    out->roles = (s.nRoles > 0) ? &s.roles[0] : nullptr;
    out->output = s.output;
    return XN_OK;
}

// ── 删除批处理实体（**不级联**：零件、模板与机床是共享资产）────────────────
extern "C" XnStatus XnBatch_Delete(XnHandle h)
{
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    XnBatchSlot& s = s_batches[idx];
    s.used = 0;
    s.nParts = 0;
    s.nVars = 0;
    s.nRoles = 0;
    s.templateH = XN_HANDLE_NULL;
    s.machine = XN_HANDLE_NULL;
    s.handle = XN_HANDLE_NULL;
    return XN_OK;
}

// ── 追加一个零件条目（来源二选一：已载入的给句柄，或给路径）────────────────
extern "C" XnStatus XnBatch_AddPart(XnHandle h, const XnBatchPart* part)
{
    if (part == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    if (!sAsciiOk(part->id, kBatchPartIdMax)) {
        return XN_BAD_PARAM;                // 零件标识不得为空
    }
    const bool hasPath = (part->path != nullptr && part->path[0] != '\0');
    if (part->part == XN_HANDLE_NULL && !hasPath) {
        return XN_BAD_PARAM;                // 零件来源必须明确
    }
    XnBatchSlot& s = s_batches[idx];
    if (s.nParts >= kBatchMaxParts) {
        return XN_OVERFLOW;                // 零件条目数已满
    }
    const int32_t at = s.nParts;
    ++s.nParts;
    XnBatchPart& p = s.parts[at];
    XnBatchPartStr& ps = s.partStr[at];
    (void)sCopyBounded(ps.id, kBatchPartIdBuf, part->id);
    if (hasPath) {
        (void)sCopyBounded(ps.path, kBatchPathBuf, part->path);
        p.path = ps.path;
    } else {
        ps.path[0] = '\0';
        p.path = nullptr;
    }
    p.id = ps.id;
    p.part = part->part;
    p.templateH = part->templateH;
    p.machine = part->machine;
    return XN_OK;
}

// ── 绑定批级模板（键 + 版本；版本可空 = 最新）──────────────────────────────
extern "C" XnStatus XnBatch_BindTemplate(XnHandle h, const char* key, const XnSemVer* ver)
{
    if (key == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    XnHandle tmpl = XN_HANDLE_NULL;
    const XnStatus st = XnTemplate_Find(key, ver, &tmpl);
    if (st != XN_OK) {
        return XN_PLAN_FAULT;               // 模板不存在或版本不匹配
    }
    s_batches[idx].templateH = tmpl;
    return XN_OK;
}

// ── 绑定批级机床（必填项：能力检查与换刀路径都依赖它）──────────────────────
extern "C" XnStatus XnBatch_BindMachine(XnHandle h, XnHandle machine)
{
    if (machine == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    XnMachine m;
    const XnStatus st = XnMachine_Ask(machine, &m);
    if (st != XN_OK) {
        return st;                          // XN_STALE_HANDLE（句柄悬空）
    }
    s_batches[idx].machine = machine;
    return XN_OK;
}

// ── 登记一个批处理变量（同名再次登记即替换）───────────────────────────────
extern "C" XnStatus XnBatch_SetVar(XnHandle h, const XnBatchVar* var)
{
    if (var == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    if (!sAsciiOk(var->name, kBatchVarNameMax)) {
        return XN_BAD_PARAM;                // 变量名不得为空 / 超长
    }
    if (!isfinite(var->value)) {
        return XN_BAD_PARAM;
    }
    XnBatchSlot& s = s_batches[idx];
    int32_t at = -1;
    for (int32_t i = 0; i < s.nVars; ++i) {
        if (strcmp(s.vars[i].name, var->name) == 0) {
            at = i;                          // 同名变量再次登记 ⇒ 替换
            break;
        }
    }
    if (at < 0) {
        if (s.nVars >= kBatchMaxVars) {
            return XN_OVERFLOW;             // 变量数已满
        }
        at = s.nVars;
        ++s.nVars;
    }
    XnBatchVar& v = s.vars[at];
    XnBatchVarStr& vs = s.varStr[at];
    (void)sCopyBounded(vs.name, kBatchVarBuf, var->name);
    if (var->unit != nullptr) {
        (void)sCopyBounded(vs.unit, kBatchUnitBuf, var->unit);
        v.unit = vs.unit;
    } else {
        vs.unit[0] = '\0';
        v.unit = nullptr;
    }
    v.name = vs.name;
    v.value = var->value;
    return XN_OK;
}

// ── 声明批处理的输出绑定（本层不写文件，只声明落点）────────────────────────
extern "C" XnStatus XnBatch_SetOutput(XnHandle h, const XnBatchOutput* o)
{
    if (o == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindBatchByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    if (!sAsciiOk(o->dir, kBatchDirMax)) {
        return XN_BAD_PARAM;                // 输出目录不得为空
    }
    XnBatchSlot& s = s_batches[idx];
    (void)sCopyBounded(s.outDir, kBatchDirBuf, o->dir);
    if (o->partPattern != nullptr) {
        (void)sCopyBounded(s.outPattern, kBatchPatternBuf, o->partPattern);
    } else {
        s.outPattern[0] = '\0';
    }
    if (o->ncDir != nullptr) {
        (void)sCopyBounded(s.outNcDir, kBatchDirBuf, o->ncDir);
    } else {
        s.outNcDir[0] = '\0';
    }
    s.output.dir = s.outDir;
    s.output.partPattern = s.outPattern;
    s.output.ncDir = (s.outNcDir[0] != '\0') ? s.outNcDir : nullptr;
    return XN_OK;
}

// ── 登记一条参数角色（引擎级白名单；同键同内容幂等，异内容失败）──────────
extern "C" XnStatus XnBatch_DeclareRole(const XnParamRoleEntry* e)
{
    if (e == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiOk(e->paramKey, kRoleParamKeyMax)) {
        return XN_BAD_PARAM;
    }
    const bool generic = (e->stratKey == nullptr || e->stratKey[0] == '\0');
    if (!generic && !sAsciiOk(e->stratKey, kRoleStratKeyMax)) {
        return XN_BAD_PARAM;
    }
    if (sEnumRaw(e->role) == XN_PROLE_NONE) {   // **按位取值**（不读枚举值）
        return XN_BAD_PARAM;                // 未分类不是一条可用的登记
    }
    const char* stratKey = generic ? "" : e->stratKey;
    /* 宿主给的两个枚举字段**按位取值**一次（`e->role` / `e->limit` 是**公共结构体**
     * `XnParamRoleEntry` 的字段 ⇒ 宿主**可构造** ⇒ 越界值**一读即 UB**，D-109 ③）。
     * 落笔时用 `memcpy` 写**原始整数** ⇒ 避免"把越界值赋给枚举对象"这第二处 UB
     * （C++：赋一个值域外的值给枚举对象同样是 UB）——与 `src/IK/Inverse.cpp` 的
     * `memcpy(&eff.mode, &modeRaw, sizeof(modeRaw));` **同款**做法。*/
    const int32_t roleRaw = sEnumRaw(e->role);
    const int32_t limitRaw = sEnumRaw(e->limit);

    /* 查重：同 (策略键, 参数键) 已登记时，内容必须完全一致。*/
    for (int32_t i = 0; i < s_roleCount; ++i) {
        if (s_roles[i].used == 0) {
            continue;
        }
        if (strcmp(s_roles[i].stratKey, stratKey) != 0 ||
            strcmp(s_roles[i].paramKey, e->paramKey) != 0) {
            continue;
        }
        if (sEnumRaw(s_roles[i].role) == roleRaw &&
            sEnumRaw(s_roles[i].limit) == limitRaw) {
            return XN_OK;                   // 幂等：重复登记不报错
        }
        return XN_PLAN_FAULT;               // 同一参数有两种矛盾定义
    }
    if (s_roleCount >= kRoleMaxEntries) {
        return XN_OVERFLOW;                // 角色表已满
    }
    const int32_t at = s_roleCount;
    s_roleCount = at + 1;
    XnRoleSlot& r = s_roles[at];
    (void)sCopyBounded(r.stratKey, kRoleStratBuf, stratKey);
    (void)sCopyBounded(r.paramKey, kRoleParamBuf, e->paramKey);
    memcpy(&r.role, &roleRaw, sizeof(roleRaw));    // **按位写入**（不 assigns 越界值）
    memcpy(&r.limit, &limitRaw, sizeof(limitRaw));  // **按位写入**
    r.used = 1;
    return XN_OK;
}

// ── 查询某参数的角色登记（专有优先，通用次之；未登记即失败）────────────────
extern "C" XnStatus XnBatch_LookupRole(const char* stratKey, const char* paramKey,
                                      XnParamRoleEntry* out)
{
    if (paramKey == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    return sLookupRole(stratKey, paramKey, out);
}

// ── 判定某工艺角色是否允许被变量替换（只三类允许）─────────────────────────
extern "C" int32_t XnBatch_RoleReplaceable(XnParamRole role)
{
    return sRoleReplaceableRaw(sEnumRaw(role)) ? 1 : 0;   // **按位取值**
}

// ── 按批处理变量替换模板中的变量引用（只替换被显式标记的参数）────────────
//
// **三条机制按序执行**（12 篇 §4）：① 只替换被 `@变量名` 标记的项；② 角色
// 白名单裁决（未登记 ⇒ 不可替换）；③ 替换后**重跑参数范围校验**（越界 ⇒ 报错，
// 不裁剪）。三步任何一步不通过即整体失败——半替换的结果比不替换更危险。
extern "C" XnStatus XnBatch_Substitute(XnHandle h, XnHandle tmpl, const XnResolveCtx* ctx,
                                        XnArena* arena, XnParamSet** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t bidx = sFindBatchByHandle(h);
    if (bidx < 0) {
        return XN_STALE_HANDLE;
    }
    XnBatchSlot& b = s_batches[bidx];

    XnParamSet* resolved = nullptr;
    XnStatus st = XnTemplate_Resolve(tmpl, ctx, arena, &resolved);
    if (st != XN_OK) {
        return st;
    }
    XnTemplate tv;
    tv.structSize = static_cast<int32_t>(sizeof(XnTemplate));
    st = XnTemplate_Ask(tmpl, &tv);
    if (st != XN_OK) {
        return st;
    }
    const char* stratKey = (tv.stratKey != nullptr) ? tv.stratKey : "";

    /* 参数表 = 范围校验的唯一事实源。*/
    const XnParamDesc* params = nullptr;
    int32_t nParams = 0;
    st = XnTemplate_AskParams(tmpl, &params, &nParams);
    if (st != XN_OK) {
        return st;                          // 模板 ↔ 策略不一致
    }

    XnOverride* items = nullptr;
    if (resolved->n > 0) {
        const XnStatus stAlloc = sAllocArray<XnOverride>(arena, resolved->n, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;
        }
    }

    /* 第一遍：校验每一处变量引用，并收集用到的变量名（去重）。*/
    const char* usedNames[kBatchMaxVars];
    int32_t nUsed = 0;
    for (int32_t i = 0; i < resolved->n; ++i) {
        const char* varName = resolved->items[i].varName;
        if (varName == nullptr) {
            continue;                       // 未标记项：原样带出，绝不"顺手"改
        }
        double value = 0.0;
        const char* varUnit = nullptr;
        if (!sFindVarFull(b, varName, &value, &varUnit)) {
            return XN_PLAN_FAULT;           // 变量未定义（不替换为 0、不留空）
        }
        XnParamRoleEntry role;
        if (sLookupRole(stratKey, resolved->items[i].paramKey, &role) != XN_OK) {
            return XN_PLAN_FAULT;           // 未登记 ⇒ 默认拒绝
        }
        if (!sRoleReplaceableRaw(sEnumRaw(role.role))) {
            return XN_PLAN_FAULT;           // 角色不允许替换
        }
        const int32_t pi = sFindParamIdx(params, nParams, resolved->items[i].paramKey);
        const char* pUnit = (pi >= 0) ? params[pi].unit : nullptr;
        if (varUnit != nullptr && (pUnit == nullptr || strcmp(varUnit, pUnit) != 0)) {
            return XN_PLAN_FAULT;           // 单位漂移：变量单位与参数表不符
        }
        if (pi >= 0) {
            const XnParamDesc& pd = params[pi];
            /* **按位取值**（D-109 ③ / D-118 ①）：参数表由宿主经
               `XnStrategy_Register` 的 `desc->params` 给出（`XnStrategy_AskParams`
               借出该表）⇒ `pd.type` 是**引擎外**的值 ⇒ **读越界的枚举对象本身
               即 UB** ⇒ "先读再判"的判据自身成了缺陷。判据与错误码**一字不动**
               （D-102 ①）：`ranged` 的取值集合逐位不变。*/
            const int32_t pdTypeRaw = sEnumRaw(pd.type);
            const bool ranged = (pdTypeRaw == XN_PARAM_DOUBLE || pdTypeRaw == XN_PARAM_INT ||
                                 pdTypeRaw == XN_PARAM_ENUM);
            if (ranged && pd.minVal <= pd.maxVal &&
                (value < pd.minVal || value > pd.maxVal)) {
                return XN_PLAN_FAULT;       // 越界 ⇒ 报错，不裁剪
            }
        }
        /* 替换后**重跑区间校验**（12 篇 §4 第 3 条；rev2 / D-43）：替换值落在
         * 继承链累积下来的稳健区间外 ⇒ 报错，**绝不钳位/裁剪**——钳位会让使用者
         * 以为参数已被合理化，而这批零件的存档里看不出来。
         * 与上面的"参数表范围"校验**并存**：两者来源不同（参数表合法域 vs 模板
         * 继承链约束），都要查。`constrained == 0` 表示该参数未受区间约束。*/
        if (resolved->items[i].constrained != 0 &&
            (value < resolved->items[i].cLo || value > resolved->items[i].cHi)) {
            return XN_PLAN_FAULT;           // 越界 ⇒ 报错，不裁剪
        }
        bool seen = false;
        for (int32_t k = 0; k < nUsed; ++k) {
            if (strcmp(usedNames[k], varName) == 0) {
                seen = true;
                break;
            }
        }
        if (!seen) {
            if (nUsed >= kBatchMaxVars) {
                return XN_OVERFLOW;         // 用到的变量数超限
            }
            usedNames[nUsed] = varName;
            ++nUsed;
        }
    }

    /* 第二遍：变量名归入 Arena（批处理实体可能被删除 ⇒ 结果不借用其内存）。*/
    int64_t total = 0;
    for (int32_t k = 0; k < nUsed; ++k) {
        total += static_cast<int64_t>(strlen(usedNames[k])) + 1;
    }
    char* pool = nullptr;
    if (total > 0) {
        const XnStatus stPool = sAllocArray<char>(arena, total, &pool);
        if (stPool != XN_OK) {
            return stPool;
        }
    }
    const char* nameAddr[kBatchMaxVars];
    char* cursor = pool;
    for (int32_t k = 0; k < nUsed; ++k) {
        const size_t len = strlen(usedNames[k]);
        memcpy(cursor, usedNames[k], len + 1u);
        nameAddr[k] = cursor;
        cursor += (len + 1u);
    }

    /* 第三遍：落替换结果。*/
    for (int32_t i = 0; i < resolved->n; ++i) {
        items[i] = resolved->items[i];
        const char* varName = items[i].varName;
        if (varName == nullptr) {
            continue;
        }
        double value = 0.0;
        (void)sFindVarFull(b, varName, &value, nullptr);
        const char* origin = nullptr;
        for (int32_t k = 0; k < nUsed; ++k) {
            if (strcmp(usedNames[k], varName) == 0) {
                origin = nameAddr[k];
                break;
            }
        }
        items[i].kind = XN_OVR_VALUE;
        items[i].v = value;
        items[i].hi = 0.0;
        items[i].src = XN_PSRC_VARIABLE;
        items[i].origin = origin;
        items[i].varName = nullptr;
    }

    XnParamSet* set = nullptr;
    const XnStatus stSet = sAllocArray<XnParamSet>(arena, 1, &set);
    if (stSet != XN_OK) {
        return stSet;
    }
    set->structSize = static_cast<int32_t>(sizeof(XnParamSet));
    set->n = resolved->n;
    set->items = items;
    *out = set;
    return XN_OK;
}

// ── 按刀具额定上限校核参数集（超限 ⇒ 报错，不钳位）────────────────────────
extern "C" XnStatus XnBatch_CheckLimits(XnHandle h, const XnParamSet* set, XnHandle tool)
{
    if (set == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 数组与长度不一致 ⇒ 不得解引用（`items` 为空指针而 `n > 0` ⇒ **野指针读**）。
     * 与既有入口同款口径（`n < 0 || (items == nullptr && n > 0)`）。*/
    if (set->n < 0 || (set->items == nullptr && set->n > 0)) {
        return XN_BAD_PARAM;
    }
    const int32_t bidx = sFindBatchByHandle(h);
    if (bidx < 0) {
        return XN_STALE_HANDLE;
    }
    if (tool == XN_HANDLE_NULL) {
        return XN_BAD_PARAM;
    }
    XnTool t;
    const XnStatus stTool = XnTool_Ask(tool, &t);
    if (stTool != XN_OK) {
        return stTool;                      // XN_STALE_HANDLE（刀具句柄悬空）
    }
    const XnBatchSlot& b = s_batches[bidx];
    char stratKey[kRoleStratBuf];
    const XnStatus stKey = sBatchStratKey(b, stratKey, kRoleStratBuf);
    if (stKey != XN_OK) {
        return stKey;
    }
    for (int32_t i = 0; i < set->n; ++i) {
        const XnOverride& it = set->items[i];
        if (it.paramKey == nullptr) {
            continue;
        }
        XnParamRoleEntry role;
        if (sLookupRole(stratKey, it.paramKey, &role) != XN_OK) {
            continue;                       // 未登记 ⇒ 无额定对应 ⇒ 不校核
        }
        double limit = 0.0;
        switch (sEnumRaw(role.limit)) {   // **按位取值**（不读枚举值）
            case XN_LIMIT_VC: limit = t.maxVc; break;
            case XN_LIMIT_FZ: limit = t.maxFz; break;
            case XN_LIMIT_AE: limit = t.maxAe; break;
            case XN_LIMIT_AP: limit = t.maxAp; break;
            default: continue;               // XN_LIMIT_NONE
        }
        if (limit <= 0.0) {
            continue;                       // 该刀无此项额定 ⇒ 不校核
        }
        if (it.v > limit) {
            return XN_PLAN_FAULT;           // 超额定 ⇒ 报错，不钳位、不"合理化"
        }
        /* **第三类浮点入参（D-94）**：`it.v` 经 `set->items[]`（**指针数组**）
         * 到达 ⇒ 门禁**枚举不到**（`XnParamSet` 自身无 `double` 字段 ⇒ 它不是
         * "浮点结构体" ⇒ 连盲区清单都不进）⇒ 本层**自守**。
         *
         * **危害（实测）**：`it.v = NaN` ⇒ `it.v > limit` **恒假**（NaN 与任何
         * 值比较恒为 false）⇒ **超额定校核被静默跳过** ⇒ 参数集**带着 NaN 通过
         * 额定闸门**（下游拿 NaN 与任何值比较恒假 ⇒ 校核被架空）⇒ **漏报 ⇒
         * 过切/超限侧**。`-Inf` 同理（`-Inf > limit` 恒假）。
         *
         * **只判非有限**（D-107）：`it.v <= 0`（负切削用量 / 零）是**合法值**
         * ⇒ 不判 0 / 负值，只判 NaN / ±Inf；**不夹值、不换缺省**。
         * **只判本入口真读的字段**：本入口只读 `it.v` ⇒ `hi` / `cLo` / `cHi` /
         * `cond.num` 本入口**不读** ⇒ 不判（判它属**过度校验**）。`limit <= 0`
         * ⇒ 本入口不比较 `it.v` ⇒ **不读不判**。
         *
         * **既有判据与错误码一字不动**（D-102 ① / D-108 ① 的既定做法：有限性
         * 检查置于**既有守卫之后**）⇒ 超限仍是 `XN_PLAN_FAULT`（`+Inf` 亦然：
         * `+Inf > limit` 为真 ⇒ 报"超额定"，**既有错误码原样保留**）；本批**新增
         * 覆盖**的形态非法（NaN / `-Inf` ⇒ 既有守卫恒假而静默放行的那一类）⇒
         * `XN_BAD_PARAM`。校验置于**任何落笔之前**（本入口无出参可改写 ⇒ 天然满足）。*/
        if (!isfinite(it.v)) {
            return XN_BAD_PARAM;            // 形态非法：NaN / -Inf
        }
    }
    return XN_OK;
}

