/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestTemplate.cpp
 *  模块:   tests / Unit（L2 单元层）/ template（L11 工艺模板的继承链与约束）
 *  职责:   对 src/Plan/Template.cpp 的覆盖链解析与**累积区间约束**做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件覆盖 D-43 的语义核心**（`src/Plan/Template.cpp` rev2）：
 *      继承链上的区间约束**逐层累积、取交集**，且**不产生值**——它约束"最终生效
 *      值必须落在哪里"，而 `v` / `hi` 表达"这一条声明了什么值"。两者**语义正交**，
 *      不可合并（合并会让"值本身是区间"与"值受区间约束"不可区分）。
 *
 *      **头号场景**（实现文件头原文）：父模板写"切深 ∈ [1.0, 2.0]"（稳健约束），
 *      子模板写"切深 = 1.5" ⇒ 生效值是单值 1.5，而**区间约束仍在**——缺了它，
 *      父层的稳健意图在解析后**静默消失**。本用例把这条场景逐项钉住。
 *
 *      **越界 ⇒ 报错，绝不钳位**（12 篇 §4 第 3 条）：钳位会让使用者以为参数
 *      已被合理化，而实际上原始意图（1.0..2.0）与子层声明（3.0）**不可兼容**。
 *
 *      **声明层不带约束**（实现注释）：`XnTemplate_SetOverride` 存入的声明一律
 *      把 `constrained` / `cLo` / `cHi` 清零——约束是**解析期**的产物（继承链
 *      逐层累积而来），不是声明的属性。故本用例断言"调用方即使在声明里塞进
 *      非零的 cLo/cHi，存下来也必须是零"：否则调用方就能绕过累积与取交集，
 *      凭空给一条参数加上一条谁也没声明过的约束。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Handle.h、
 *           XN/Core/Mem.h、XN/Core/Store.h、XN/Core/Thread.h、
 *           XN/Plan/Template.h、XN/Strategy/Strategy.h、XN/Strategy/ZLevel.h
 *  导出:   用例 Unit.TemplateConstraintSemantics
 *  不变量: 值覆盖不产生约束；区间覆盖逐层取交集；越界报错不钳位；
 *          声明层不携带约束
 *  线程:   单线程（测试工具；模板注册表为引擎级共享，本用例单分区单线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  W73：覆盖声明的**枚举字段**越界值注入（**并入既有用例**，
 *                    不新增用例名）：用 `memcpy` **按位**注入 99（**不写 `= 99`**
 *                    ——那是第二处 UB）⇒ 读枚举判越界的守卫自身不再触发 UB
 *                    （D-109 ③）⇒ `kind` / `cond.cmp` 越界仍报**既有**
 *                    `XN_BAD_PARAM`；`cond.dim` 越界仍按**既有**行为被接受但判据
 *                    永不成立（D-102 ①：判据与错误码**一律不动**）。
 *      2026-10-20  rev1  初版（W27 测试组：L11 模板继承链与 D-43 累积约束断言）
 *      2026-10-20  rev2  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
 *                    `XnOverride` 的 5 个 double 与 `XnResolveCtx.stockDim`
 *                    逐字段拒非有限；**错误码按 D-102 ① 分工**：`v` 与区间形式
 *                    的 `hi`、数值维度的 `cond.num` **既有守卫原样保留**，本批新增
 *                    覆盖的字段 ⇒ `XN_BAD_PARAM`；并钉住危害证明
 *                    （`stockDim = NaN` ⇒ 条件判据恒假 ⇒ 条件覆盖被静默跳过
 *                    ⇒ 声明的工艺参数退回默认值）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Plan/Template.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"

#include <limits>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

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

/// 构造模板创建选项。
XnTemplateOpts BaseTemplateOpts(const char* key, const char* parentKey)
{
    XnTemplateOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnTemplateOpts));
    o.key = key;
    o.version.major = 1;
    o.version.minor = 0;
    o.version.patch = 0;
    o.parentKey = parentKey;
    o.stratKey = XN_STRAT_KEY_ZLEVEL;
    o.stratVersion = 1u;
    return o;
}

/// 构造一条覆盖声明（单位留空 ⇒ 不触发单位漂移检查）。
XnOverride BaseOverride(XnOverrideKind kind, const char* paramKey, double v, double hi)
{
    XnOverride o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnOverride));
    o.kind = kind;
    o.paramKey = paramKey;
    o.unit = nullptr;
    o.v = v;
    o.hi = hi;
    o.src = XN_PSRC_TEMPLATE;
    o.origin = nullptr;
    o.varName = nullptr;
    o.cond.dim = XN_COND_NONE;
    o.cond.cmp = XN_CONDOP_EQ;
    o.cond.key = nullptr;
    o.cond.num = 0.0;
    o.constrained = 0;
    o.cLo = 0.0;
    o.cHi = 0.0;
    return o;
}

/// 在解析结果里按参数键找到那条记录；找不到返回 nullptr。
const XnOverride* FindItem(const XnParamSet* set, const char* paramKey)
{
    for (int32_t i = 0; i < set->n; ++i) {
        if (set->items[i].paramKey != nullptr && strcmp(set->items[i].paramKey, paramKey) == 0) {
            return &set->items[i];
        }
    }
    return nullptr;
}

} // namespace

// ── L11 模板：累积区间约束（D-43）与越界不钳位 ────────────────────────────
XN_TEST(Unit, TemplateConstraintSemantics)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));

    /* 取绑定策略的参数表，并挑一个**实数**参数（区间覆盖只对实数有语义）。 */
    XnHandle strat = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &strat));
    const XnParamDesc* params = nullptr;
    int32_t nParams = 0;
    int32_t optsSize = 0;
    XN_CHECK_STATUS(XnStrategy_AskParams(strat, &params, &nParams, &optsSize));
    XN_CHECK_TRUE(nParams > 0);

    const char* key = nullptr;
    for (int32_t i = 0; i < nParams; ++i) {
        if (params[i].type == XN_PARAM_DOUBLE) {
            key = params[i].name;
            break;
        }
    }
    XN_REQUIRE_TRUE(key != nullptr);

    /* ── 父模板：声明区间 [1.0, 2.0] ─────────────────────────────────────── */
    XnTemplateOpts parentOpts = BaseTemplateOpts("w27_tmpl_parent", nullptr);
    XnHandle parent = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnTemplate_Create(fx.id, &parentOpts, &parent));

    XnOverride rangeOv = BaseOverride(XN_OVR_RANGE, key, 1.0, 2.0);
    XN_CHECK_STATUS(XnTemplate_SetOverride(parent, &rangeOv));

    /* ── 声明层不带约束**（即便调用方塞进非零 cLo/cHi）────────────────────
     * 防的回归：声明能夹带约束 ⇒ 调用方绕过"逐层累积取交集"凭空加约束，
     * 而父层的稳健区间在解析后被悄悄改写。 */
    XnTemplate parentView;
    memset(&parentView, 0, sizeof(parentView));
    parentView.structSize = static_cast<int32_t>(sizeof(XnTemplate));
    XN_CHECK_STATUS(XnTemplate_Ask(parent, &parentView));
    XN_CHECK_EQ(parentView.nOverrides, 1);
    XN_CHECK_EQ(parentView.overrides[0].constrained, 0);
    XN_CHECK_NEAR(parentView.overrides[0].cLo, 0.0, 0.0, "D-43：声明层不携带约束下界");
    XN_CHECK_NEAR(parentView.overrides[0].cHi, 0.0, 0.0, "D-43：声明层不携带约束上界");

    /* 显式塞一条带约束的声明，验证存储时同样被清零。 */
    XnHandle smuggler = XN_HANDLE_NULL;
    XnTemplateOpts smuggleOpts = BaseTemplateOpts("w27_tmpl_smuggle", nullptr);
    XN_CHECK_STATUS(XnTemplate_Create(fx.id, &smuggleOpts, &smuggler));
    XnOverride smuggleOv = BaseOverride(XN_OVR_VALUE, key, 1.0, 0.0);
    smuggleOv.constrained = 1;
    smuggleOv.cLo = 5.0;
    smuggleOv.cHi = 9.0;
    XN_CHECK_STATUS(XnTemplate_SetOverride(smuggler, &smuggleOv));
    XnTemplate smuggleView;
    memset(&smuggleView, 0, sizeof(smuggleView));
    smuggleView.structSize = static_cast<int32_t>(sizeof(XnTemplate));
    XN_CHECK_STATUS(XnTemplate_Ask(smuggler, &smuggleView));
    XN_CHECK_EQ(smuggleView.overrides[0].constrained, 0);
    XN_CHECK_NEAR(smuggleView.overrides[0].cLo, 0.0, 0.0, "D-43：声明层的约束被清零");
    XN_CHECK_NEAR(smuggleView.overrides[0].cHi, 0.0, 0.0, "D-43：声明层的约束被清零");

    /* ── 子模板：声明单值 1.5（落在父层区间内）───────────────────────────── */
    XnTemplateOpts childOpts = BaseTemplateOpts("w27_tmpl_child", "w27_tmpl_parent");
    XnHandle child = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnTemplate_Create(fx.id, &childOpts, &child));
    XnOverride valueOv = BaseOverride(XN_OVR_VALUE, key, 1.5, 0.0);
    XN_CHECK_STATUS(XnTemplate_SetOverride(child, &valueOv));

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    XnResolveCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.structSize = static_cast<int32_t>(sizeof(XnResolveCtx));
    ctx.material = nullptr;
    ctx.machine = nullptr;
    ctx.stockType = -1;
    ctx.stockDim = 0.0;

    /* **头号场景**：父层区间 [1,2] + 子层单值 1.5 ⇒ 生效值 1.5，
     * 而**累积约束仍在**且可见（constrained != 0，cLo/cHi = 父层区间）。 */
    XnParamSet* set = nullptr;
    XN_CHECK_STATUS(XnTemplate_Resolve(child, &ctx, arena, &set));
    XN_REQUIRE_TRUE(set != nullptr);
    const XnOverride* rec = FindItem(set, key);
    XN_REQUIRE_TRUE(rec != nullptr);
    XN_CHECK_NEAR(rec->v, 1.5, 1e-12, "D-43：子层单值 1.5 生效");
    XN_CHECK_EQ(rec->constrained, 1);
    XN_CHECK_NEAR(rec->cLo, 1.0, 1e-12, "D-43：父层区间下界在解析结果中可见");
    XN_CHECK_NEAR(rec->cHi, 2.0, 1e-12, "D-43：父层区间上界在解析结果中可见");

    /* **两组区间语义正交**（D-43 的核心裁决）：`v`/`hi` 是"本条声明了什么值"，
     * `cLo`/`cHi` 是"最终值受什么约束"——子层声明单值 ⇒ `hi` 不承载区间，
     * 而约束区间仍在另一组字段里。 */
    XN_CHECK_NEAR(rec->hi, 0.0, 0.0, "D-43：值覆盖的 hi 不承载区间（与 cHi 正交）");

    /* ── 纯值模板（继承链上无任何区间）⇒ **无约束** ────────────────────────
     * 这就是"`constrained == 0` 时 `cLo`/`cHi` 被忽略"的可断言形式：
     * 约束状态**只由 `constrained` 标志决定**；标志为 0 时区间字段不承载
     * 任何语义（此处为全 0）。 */
    XnTemplateOpts loneOpts = BaseTemplateOpts("w27_tmpl_lone", nullptr);
    XnHandle lone = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnTemplate_Create(fx.id, &loneOpts, &lone));
    XnOverride loneOv = BaseOverride(XN_OVR_VALUE, key, 7.0, 0.0);
    XN_CHECK_STATUS(XnTemplate_SetOverride(lone, &loneOv));

    XnParamSet* loneSet = nullptr;
    XN_CHECK_STATUS(XnTemplate_Resolve(lone, &ctx, arena, &loneSet));
    XN_REQUIRE_TRUE(loneSet != nullptr);
    const XnOverride* loneRec = FindItem(loneSet, key);
    XN_REQUIRE_TRUE(loneRec != nullptr);
    XN_CHECK_NEAR(loneRec->v, 7.0, 1e-12, "解析：纯值模板的生效值即声明值");
    XN_CHECK_EQ(loneRec->constrained, 0);
    XN_CHECK_NEAR(loneRec->cLo, 0.0, 0.0, "D-43：constrained == 0 ⇒ cLo 不承载语义");
    XN_CHECK_NEAR(loneRec->cHi, 0.0, 0.0, "D-43：constrained == 0 ⇒ cHi 不承载语义");

    /* ── 越界 ⇒ 报错，**绝不钳位** ─────────────────────────────────────────
     * 防的回归：把 3.0 钳到 2.0 ⇒ 使用者以为参数已被合理化，而实际上
     * 父层的稳健意图与子层声明不可兼容（12 篇 §4 第 3 条）。 */
    XnTemplateOpts badOpts = BaseTemplateOpts("w27_tmpl_bad", "w27_tmpl_parent");
    XnHandle bad = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnTemplate_Create(fx.id, &badOpts, &bad));
    XnOverride badOv = BaseOverride(XN_OVR_VALUE, key, 3.0, 0.0);
    XN_CHECK_STATUS(XnTemplate_SetOverride(bad, &badOv));

    XnParamSet* badSet = nullptr;
    XN_CHECK_STATUS_EQ(XnTemplate_Resolve(bad, &ctx, arena, &badSet), XN_PLAN_FAULT);
    XN_CHECK_TRUE(badSet == nullptr);

    /* ── 失败契约：版本自证 / 空指针 / 悬空句柄 / 父模板不存在 ──────────── */
    XnTemplateOpts badSize = BaseTemplateOpts("w27_tmpl_badsize", nullptr);
    badSize.structSize = static_cast<int32_t>(sizeof(XnTemplateOpts)) + 1;
    XnHandle h = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnTemplate_Create(fx.id, &badSize, &h), XN_BAD_PARAM);

    XnTemplateOpts noParent = BaseTemplateOpts("w27_tmpl_noparent", "w27_no_such_parent");
    h = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnTemplate_Create(fx.id, &noParent, &h), XN_PLAN_FAULT);

    XN_CHECK_STATUS_EQ(XnTemplate_Create(fx.id, nullptr, &h), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnTemplate_Create(fx.id, &parentOpts, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(child, nullptr), XN_BAD_PARAM);

    /* 悬空句柄：世代不匹配 ⇒ 不得当成有效模板。 */
    XnHandle stale = child ^ static_cast<XnHandle>(0x1000000);
    XN_CHECK_STATUS_EQ(XnTemplate_Ask(stale, &parentView), XN_STALE_HANDLE);
    XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(stale, &valueOv), XN_STALE_HANDLE);

    /* ── W57（D-94 第三类浮点入参）：非有限浮点 ⇒ `XN_BAD_PARAM`，出参未改写 ──
     * **危害证明**：`ctx.stockDim = NaN` 时，条件判据 `stockDim >= 50` 因
     * "NaN 与任何值的比较恒为 false"而**恒不成立** ⇒ 条件覆盖被**静默跳过**
     * ⇒ 解析结果退回引擎默认值（声明的 2.0 变成 0.0）——**静默答错**，
     * 方向为**漏报**（过切侧：声明的工艺参数不生效）。
     * 修复：上下文一进解析入口即拒 ⇒ 出参逐字节未改写。*/
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        /* 指针哨兵（64 位，逐位可记）：用于证明失败路径**不改写**调用方出参。 */
        XnParamSet* const kSetSentinel = reinterpret_cast<XnParamSet*>(0x5A5A5A5A5A5A5A5AULL);
        XnDiff* const kDiffSentinel = reinterpret_cast<XnDiff*>(0x5A5A5A5A5A5A5A5AULL);
        char* const kTextSentinel = reinterpret_cast<char*>(0x5A5A5A5A5A5A5A5AULL);

        /* 覆盖声明的 5 个浮点字段（`v` / `hi` / `cLo` / `cHi` / `cond.num`）。 */
        XnOverride nanOv = BaseOverride(XN_OVR_VALUE, key, 1.5, 0.0);
        nanOv.cLo = kNan;
        XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(child, &nanOv), XN_BAD_PARAM);
        nanOv = BaseOverride(XN_OVR_VALUE, key, 1.5, 0.0);
        nanOv.cHi = kInf;
        XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(child, &nanOv), XN_BAD_PARAM);
        nanOv = BaseOverride(XN_OVR_VALUE, key, 1.5, 0.0);
        nanOv.hi = kInf;                       // 值覆盖形式下 `hi` 本被忽略
        XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(child, &nanOv), XN_BAD_PARAM);
        nanOv = BaseOverride(XN_OVR_COND, key, 1.5, 0.0);
        nanOv.cond.dim = XN_COND_STOCKDIM;
        nanOv.cond.cmp = XN_CONDOP_GE;
        nanOv.cond.num = kNan;
        XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(child, &nanOv), XN_BAD_PARAM);

        /* 上下文 `stockDim` 非有限 ⇒ 条件判据静默失效 ⇒ 显式拒。 */
        XnResolveCtx badCtx;
        memset(&badCtx, 0, sizeof(badCtx));
        badCtx.structSize = static_cast<int32_t>(sizeof(XnResolveCtx));
        badCtx.stockType = -1;
        badCtx.stockDim = kNan;
        XnParamSet* badSet2 = kSetSentinel;
        XN_CHECK_STATUS_EQ(XnTemplate_Resolve(child, &badCtx, arena, &badSet2),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(badSet2 == kSetSentinel);

        badCtx.stockDim = kInf;
        XN_CHECK_STATUS_EQ(XnTemplate_Resolve(child, &badCtx, arena, &badSet2),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(badSet2 == kSetSentinel);

        /* 序列化 / diff 同样吃上下文 ⇒ 同样拒。 */
        char* text = kTextSentinel;
        int32_t len = 0x5A5A5A5A;
        XN_CHECK_STATUS_EQ(XnTemplate_Serialize(child, XN_SERMODE_RESOLVED, &badCtx,
                                                arena, &text, &len),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(text == kTextSentinel);
        XN_CHECK_EQ(len, 0x5A5A5A5A);
        XnDiff* diff = kDiffSentinel;
        XN_CHECK_STATUS_EQ(XnTemplate_Diff(child, child, &badCtx, arena, &diff),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(diff == kDiffSentinel);
    }

    /* ── W73：覆盖声明的**枚举字段**越界值注入（D-109 ③：读枚举判越界即 UB）────
     * 防的回归：公共头把**宿主可写**的枚举值放在结构体字段里（`XnOverride.kind` /
     *   `XnOverride.cond.dim` / `XnOverride.cond.cmp`）⇒ 引擎读该字段时编译器
     *   假定取值**必在枚举域内** ⇒ 越界值**一读即 UB**（UBSan：`load of value 99,
     *   which is not a valid value for type 'XnCondDim'`）⇒ "先读再判"的守卫
     *   **自身**成了缺陷。
     * **注入手法**：`memcpy` **按位**写字段的字节，**不写 `= 99`**——把越界的整数
     *   转成枚举**本身就是第二处 UB** ⇒ 那样注入会让**测试自己**先崩，证明不了
     *   引擎的缺陷。
     * **判据**（D-102 ①：既有守卫的判据与错误码**一律不动**）：
     *   · `kind` 越界 ⇒ 既有 `default` 分支的 `XN_BAD_PARAM`（**不改**）；
     *   · `cond.cmp` 越界 ⇒ 既有守卫的 `XN_BAD_PARAM`（**不改**）；
     *   · `cond.dim` 越界 ⇒ 既有守卫**只**拒 `XN_COND_NONE` ⇒ 99 被**接受**（既有
     *     行为，**不改**）⇒ 但该判据**永不成立**（落到 `default`）⇒ 条件覆盖
     *     不生效 ⇒ 生效值退回引擎默认值；维度名落 `default` ⇒ "unknown"。 */
    {
        /* 该参数键在策略参数表里的**引擎默认值**（条件不成立时的退回值）。 */
        double defVal = 0.0;
        for (int32_t i = 0; i < nParams; ++i) {
            if (params[i].name != nullptr && strcmp(params[i].name, key) == 0) {
                defVal = params[i].defVal;
                break;
            }
        }

        /* ① `kind` 越界 ⇒ 既有 `default` 分支的 `XN_BAD_PARAM`，且**不落声明**。 */
        {
            XnTemplateOpts tOpts = BaseTemplateOpts("w73_tmpl_kind", nullptr);
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTemplate_Create(fx.id, &tOpts, &h));
            XnOverride ov = BaseOverride(XN_OVR_VALUE, key, 1.5, 0.0);
            const int32_t bad = 99;
            memcpy(&ov.kind, &bad, sizeof(bad));      // **按位**注入
            XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(h, &ov), XN_BAD_PARAM);
            XnTemplate view;
            memset(&view, 0, sizeof(view));
            view.structSize = static_cast<int32_t>(sizeof(XnTemplate));
            XN_CHECK_STATUS(XnTemplate_Ask(h, &view));
            XN_CHECK_EQ(view.nOverrides, 0);           // 失败 ⇒ 模板里没有这条声明
        }

        /* ② `cond.cmp` 越界 ⇒ 既有守卫的 `XN_BAD_PARAM`，且**不落声明**。 */
        {
            XnTemplateOpts tOpts = BaseTemplateOpts("w73_tmpl_cmp", nullptr);
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTemplate_Create(fx.id, &tOpts, &h));
            XnOverride ov = BaseOverride(XN_OVR_COND, key, 1.5, 0.0);
            ov.cond.dim = XN_COND_MATERIAL;
            ov.cond.key = "w73_mat";
            const int32_t bad = 99;
            memcpy(&ov.cond.cmp, &bad, sizeof(bad));   // **按位**注入
            XN_CHECK_STATUS_EQ(XnTemplate_SetOverride(h, &ov), XN_BAD_PARAM);
            XnTemplate view;
            memset(&view, 0, sizeof(view));
            view.structSize = static_cast<int32_t>(sizeof(XnTemplate));
            XN_CHECK_STATUS(XnTemplate_Ask(h, &view));
            XN_CHECK_EQ(view.nOverrides, 0);
        }

        /* ③ `cond.dim` 越界 ⇒ 既有守卫**只**拒 `XN_COND_NONE` ⇒ 99 被接受
         *    （**既有行为，不改**）⇒ 该判据**永不成立** ⇒ 条件覆盖不生效。 */
        {
            XnTemplateOpts tOpts = BaseTemplateOpts("w73_tmpl_dim", nullptr);
            XnHandle h = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTemplate_Create(fx.id, &tOpts, &h));
            XnOverride ov = BaseOverride(XN_OVR_COND, key, 1.5, 0.0);
            ov.cond.cmp = XN_CONDOP_EQ;
            ov.cond.key = "w73_mat";
            const int32_t bad = 99;
            memcpy(&ov.cond.dim, &bad, sizeof(bad));   // **按位**注入
            XN_CHECK_STATUS(XnTemplate_SetOverride(h, &ov));

            XnResolveCtx hitCtx;
            memset(&hitCtx, 0, sizeof(hitCtx));
            hitCtx.structSize = static_cast<int32_t>(sizeof(XnResolveCtx));
            hitCtx.material = "w73_mat";         // 即便上下文**命中**该材料
            hitCtx.stockType = -1;
            hitCtx.stockDim = 0.0;

            XnParamSet* s = nullptr;
            XN_CHECK_STATUS(XnTemplate_Resolve(h, &hitCtx, arena, &s));
            XN_REQUIRE_TRUE(s != nullptr);
            const XnOverride* r = FindItem(s, key);
            XN_REQUIRE_TRUE(r != nullptr);
            XN_CHECK_EQ(static_cast<long long>(r->kind),
                         static_cast<long long>(XN_OVR_NONE));
            XN_CHECK_NEAR(r->v, defVal, 0.0,
                          "越界维度 ⇒ 判据永不成立 ⇒ 生效值退回引擎默认值");

            /* 序列化：维度名落 `default` ⇒ "unknown"（**不崩**）。 */
            char* text = nullptr;
            int32_t len = 0;
            XN_CHECK_STATUS(XnTemplate_Serialize(h, XN_SERMODE_OWN, &hitCtx, arena,
                                                 &text, &len));
            XN_REQUIRE_TRUE(text != nullptr);
            XN_CHECK_TRUE(strstr(text, "unknown") != nullptr);
        }
    }

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}
