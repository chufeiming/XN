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
 *
 *      **`XnParamDesc` 盲区 B 的读点（W102）**：该结构体的三个 double
 *      （`defVal` / `minVal` / `maxVal`）**只经指针间接到达** ⇒ 门禁枚举不到
 *      逐字段键 ⇒ 必须**族级登记**。本用例把两条读点的行为钉住：
 *      ① `defVal`（引擎默认值）在 `XnTemplate_Resolve` 被物化进工艺参数集；
 *      ② `minVal` / `maxVal`（取值域）是 `src/Plan/Batch.cpp` 越界判据的两端。
 *      **要害**：`XnStrategyDesc.params` 是**宿主自有的借用视图**（契约只要求
 *      "活得比注册表久"，**不要求"不被改写"**）⇒ 登记后宿主改写该表 ⇒ **登记时**
 *      的非有限拒绝（`src/Strategy/Strategy.cpp:507`）**不再支配**读点 ⇒ 读点
 *      必须自守（否则 NaN 默认值进工艺参数集、越界判据整个被架空 ⇒ **漏报 ⇒
 *      过切侧**，D-98）。断言含**反向判据**：本读点不读的字段带 NaN ⇒ **不拒**
 *      （"不读 ⇒ 不判"，D-94）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Handle.h、
 *           XN/Core/Mem.h、XN/Core/Store.h、XN/Core/Thread.h、XN/Math/Pos.h、
 *           XN/Machine/Machine.h、XN/Motion/Toolpath.h、XN/Plan/Batch.h、
 *           XN/Plan/Probe.h、XN/Plan/Template.h、XN/Plan/Workflow.h、
 *           XN/Setup/Setup.h、XN/Setup/StockQuery.h、XN/Strategy/Strategy.h、
 *           XN/Strategy/Rest.h、XN/Strategy/ZLevel.h、XN/Tool/Tool.h
 *  导出:   用例 Unit.TemplateConstraintSemantics
 *  不变量: 值覆盖不产生约束；区间覆盖逐层取交集；越界报错不钳位；
 *          声明层不携带约束；结构体入参的浮点字段非有限 ⇒ 拒绝；
 *          参数表的 `defVal` / `minVal` / `maxVal` 非有限 ⇒ 拒绝（读点自守）；
 *          **工位缺口对账**：报出的 `station` 是**计划工位号**（**不是**标记出现序）；
 *          **缺口为零是合法结果**；失败路径不改写调用方出参（`XN_OVERFLOW` 除外）；
 *          **零差异的 diff 不触碰差异数组**（`items` 为空 ⇒ 不得解引用 —— D-272）；
 *          **diff 的键序按参数键名字典序**；**序列化的键序固定 / 定点 6 位 /
 *          负零归一**
 *  线程:   单线程（测试工具；模板注册表为引擎级共享，本用例单分区单线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev9  W3：**栈帧收敛波（`src/Plan/Template.cpp` rev8）的回归**
 *                    ＋ **D-272 内存安全缺陷的锁死**（**并入既有用例**
 *                    `Unit.TemplateConstraintSemantics`，**未新增用例名**——用例
 *                    清单在 `tests/Framework/TestMain.cpp`（不在本组路权））：
 *                    ① **无差异回归**（**D-272**）：`XnTemplate_Diff(child, child,
 *                    &ctx, arena, &diff)`（**ctx 合法** ⇒ 不再被 `XN_BAD_PARAM`
 *                    提前挡掉）⇒ 必须**不崩溃**、`XN_OK`、`nItems == 0`、
 *                    `nSame == 解析出的项数`、`items` 为**空**。★ **突变体自证
 *                    （实测）**：在**独立副本**里撤掉该修复（把落笔挪回「未变化」
 *                    判定之前）⇒ 本用例**进程崩溃** ⇒ 缺陷确实被本用例锁住。
 *                    ② **多键 diff**：**同一策略** ⇒ `XN_DIFF_CHANGED`（改值 /
 *                    新增声明 / 未声明 三类来源标识逐条核对 + 键序字典序）；
 *                    **两侧绑定不同策略**（`zl_*` vs `rs_*`，键集合互斥）⇒
 *                    `XN_DIFF_ADDED` / `XN_DIFF_REMOVED` **可达**（**同一策略
 *                    下不可达**：解析结果覆盖参数表**每一个**参数 ⇒ 键集合相同）
 *                    ⇒ 逐条核对 `kind` / `oldV` / `newV` / `paramKey` 顺序。
 *                    ③ **`XN_SERMODE_RESOLVED` 成功例**（此前全仓零覆盖）：抬头
 *                    五行、每参数一行、**键序严格递增**、**确定性**（两次逐字节
 *                    相同）、`OWN` 与 `RESOLVED` **可分**（`src=` / `origin=`）、
 *                    **负零归一为 `0.000000`**。
 *                    **既有断言一条未改**。
 *      2026-10-21  rev8  W152：并入**只读对账入口** `XnWorkflow_ReportStationGaps`
 *                    的断言（**并入既有用例**，不新增用例名 —— L016 硬阈 12 已满）：
 *                    **口径与门面同源**（缺口记录的工位号 / 第一道参与工序下标与
 *                    `XnWorkflow_PlanStations` **逐字一致**）；**口径与写出器 / 仿真
 *                    一致**（装配结果里的 `XN_LINK_STATION` **标记数** ==
 *                    **计划工位数 − 缺口数**）；**缺口为零是合法结果**；**两个缺口**
 *                    时按 `station` **升序**；**两段式**（`cap` 不足 ⇒ `XN_OVERFLOW`
 *                    + `*n` 写**需求数** + `buf` **逐字节未改写**；`cap == 0` 同口径）；
 *                    **失败路径不改写**（`XN_BAD_PARAM` / `XN_WRONG_PARTITION` /
 *                    `XN_STALE_HANDLE` **原样传播** ⇒ `*n` 与 `buf` 均未被改写）；
 *                    **确定性**（同输入两次 ⇒ 缺口记录**逐字节相同**）
 *      2026-10-21  rev7  W150：并入**追加式新入口** `XnProbe_ApplyMeasuredFloor`
 *                    的断言（**并入既有用例**，不新增用例名 —— L016 硬阈 12 已满）：
 *                    **失败时 `stock` 逐字节未改写**（9 条失败路径逐条判）；**同列
 *                    矛盾在校验段判**（不是靠落笔段被拒 ⇒ 断言"没有任何一列被写"）；
 *                    **成功路径**：`floorZ` = 实测高度、`capThk` 变小、**材料账与
 *                    体积字段一字未变**、`source` → 实测态、`predicted` → 0；
 *                    **确定性**：同输入两次 ⇒ 残料状态逐位相同（P6）
 *      2026-10-20  rev6  W102：并入**`XnParamDesc` 盲区 B**的读点断言（D-94 第三类 /
 *                    D-136，**并入既有用例**，不新增用例名）：宿主自有参数表在**登记
 *                    后**被改写 ⇒ 登记时的非有限拒绝不再支配读点。断言：`defVal`
 *                    非有限 ⇒ `XnTemplate_Resolve` 报 `XN_BAD_PARAM`（改前 `XN_OK`
 *                    ⇒ NaN 默认值进了工艺参数集）；`minVal`/`maxVal` 非有限 ⇒
 *                    `XnBatch_Substitute` 报 `XN_BAD_PARAM`（改前 `XN_OK` ⇒ 越界值
 *                    999.0 被静默接受）；两者**出参哨兵逐字节未改写**；**越界仍是
 *                    `XN_PLAN_FAULT`**（既有判据与错误码不动，D-102 ①）；合法路径
 *                    **逐位不变**（D-93）；**反向判据**：本读点不读的字段带 NaN ⇒
 *                    **不拒**（"不读 ⇒ 不判"）。
 *      2026-10-20  rev5  W91：并入**额定校核的门禁盲区**读点断言（D-94，**并入
 *                    既有用例**，不新增用例名）：`XnBatch_CheckLimits` 读的
 *                    `set->items[i].v` 经**指针数组**到达 ⇒ 门禁**枚举不到**
 *                    ⇒ 该入口自守。断言：非有限（NaN / ±Inf）⇒ `XN_BAD_PARAM`
 *                    （改前返回 `XN_OK` ⇒ **超额定校核被静默跳过**）；**超限仍是
 *                    `XN_PLAN_FAULT`**（既有判据与错误码不动，D-102 ①）；`v <= 0`
 *                    **合法** ⇒ 不拒（D-107 只判非有限）；`items` 空而 `n > 0`
 *                    ⇒ `XN_BAD_PARAM`（改前实测 SIGSEGV）。
 *      2026-10-20  rev4  W92：并入**第三类浮点入参**（D-94）断言（**并入既有用例**，
 *                    不新增用例名 —— L016 硬阈 12 已满，且用例清单在
 *                    `tests/Framework/TestMain.cpp`（不在本组路权））：探测采样
 *                    落地/统计入口拒非有限值（`XN_BAD_PARAM`，出参未改写）、
 *                    哨兵采样与**不被读取**的字段（`accuracy` / `pt.*`）**不拒**
 *                    （反向判据）、批处理变量值与替换上下文的既有守卫、
 *                    合法路径**逐位不变**（D-93：0 容差、位模式硬判据）。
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
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Batch.h"
#include "XN/Plan/Probe.h"
#include "XN/Plan/Template.h"
#include "XN/Plan/Workflow.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"

#include <limits>
#include <stddef.h>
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

    /* ── W92（D-94 第三类浮点入参）：Plan 层 9 个未审计键的逐条判定 ──────────
     *
     * **并入既有用例的理由**：L016 硬阈 12（`tests/Unit` 下的 `.cpp` 已满）⇒ 不得
     * 新增测试文件；用例清单在 `tests/Framework/TestMain.cpp`（不在本组路权）
     * ⇒ 不得新增 `XN_TEST` 名 ⇒ 本段并入 `Unit.TemplateConstraintSemantics`。
     *
     * 逐条判定（判定依据与实测见交付报告）：
     *   ① `XnProbe_Result_Create` × `XnProbeSample.measured / .nominal / .pt.x /
     *      .pt.y / .pt.z` ⇒ **GUARD**（本批补逐字段 isfinite 守卫）；
     *   ② `XnProbe_Result_Summary` × `XnProbeResult.accuracy` ⇒ **NA**（不读）；
     *   ③ `XnProbe_ApplyMeasured` × `XnProbeResult.accuracy` ⇒ **NA**（不读）；
     *   ④ `XnBatch_SetVar` × `XnBatchVar.value` ⇒ **PRE-EXISTING**；
     *   ⑤ `XnBatch_Substitute` × `XnResolveCtx.stockDim` ⇒ **PRE-EXISTING**
     *      （经 `XnTemplate_Resolve` 转交 `ctx`，既有守卫覆盖）。
     *
     * **合法路径一律用位模式硬判据**（D-93：精确可表示量 ⇒ 0 容差、逐位比）。
     */
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        const double kAcc = 0.01;               // 设备标称精度（合法值）

        /* ── ① 采样落地入口：5 个浮点字段 × {NaN, +Inf} 共 10 组 ──────────────
         * 危害：`measured = NaN` 落地后，`XnProbe_Result_Summary` 的偏差
         * `|measured − nominal|` 为 NaN ⇒ `meanDeviation` 为 NaN 而入口**报成功**
         * ⇒ **静默答错**。改后：非有限 ⇒ `XN_BAD_PARAM`，`*out` 未改写。 */
        XnProbeSample sm;
        memset(&sm, 0, sizeof(sm));
        sm.kind = XN_PROBE_RESIDUAL;
        sm.face = -1;
        sm.group = XN_FACEGRP_NONE;
        sm.pt = XnVec3{ 1.0, 2.0, 0.0 };
        sm.measured = 1.5;
        sm.nominal = 0.5;

        XnProbeResult* const kResSentinel =
            reinterpret_cast<XnProbeResult*>(0x5A5A5A5A5A5A5A5AULL);
        auto expectCreateRejects = [&](const XnProbeSample& s) {
            XnProbeResult* outp = kResSentinel;
            XN_CHECK_STATUS_EQ(XnProbe_Result_Create(fx.id, &s, 1, "w92_probe", kAcc,
                                                     arena, &outp),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(outp == kResSentinel);   // 失败路径不改写调用方出参
        };

        XnProbeSample bad = sm;
        bad.measured = kNan;      expectCreateRejects(bad);
        bad = sm; bad.measured = kInf;   expectCreateRejects(bad);
        bad = sm; bad.nominal = kNan;    expectCreateRejects(bad);
        bad = sm; bad.nominal = kInf;    expectCreateRejects(bad);
        bad = sm; bad.pt.x = kNan;        expectCreateRejects(bad);
        bad = sm; bad.pt.x = kInf;        expectCreateRejects(bad);
        bad = sm; bad.pt.y = kNan;        expectCreateRejects(bad);
        bad = sm; bad.pt.y = kInf;        expectCreateRejects(bad);
        bad = sm; bad.pt.z = kNan;        expectCreateRejects(bad);
        bad = sm; bad.pt.z = kInf;        expectCreateRejects(bad);

        /* **反向判据**：哨兵采样（`XN_PROBE_NONE`）的浮点字段**不承载语义**且
         * 无入口读取 ⇒ **不判**（判它属过度校验：会误拒"尚未填写"的占位记录）。 */
        XnProbeSample sentinel = sm;
        sentinel.kind = XN_PROBE_NONE;
        sentinel.measured = kNan;
        sentinel.nominal = kNan;
        sentinel.pt = XnVec3{ kNan, kNan, kNan };
        XnProbeResult* resSentinel = nullptr;
        XN_CHECK_STATUS(XnProbe_Result_Create(fx.id, &sentinel, 1, "w92_probe", kAcc,
                                               arena, &resSentinel));
        XN_REQUIRE_TRUE(resSentinel != nullptr);

        /* **合法路径逐位不变**：落地的采样按字节与入参一致（`memcpy` 落地，
         * 不夹值、不换缺省）；落地的 `accuracy` 亦逐位一致。 */
        XnProbeResult* resOk = nullptr;
        XN_CHECK_STATUS(XnProbe_Result_Create(fx.id, &sm, 1, "w92_probe", kAcc,
                                               arena, &resOk));
        XN_REQUIRE_TRUE(resOk != nullptr);
        XN_CHECK_EQ(resOk->nSamples, 1);
        XN_CHECK_EQ(memcmp(&resOk->samples[0], &sm, sizeof(sm)), 0);
        XN_CHECK_EQ(memcmp(&resOk->accuracy, &kAcc, sizeof(kAcc)), 0);

        /* ── ② 偏差统计：非有限 `measured` / `nominal` ⇒ `XN_BAD_PARAM` ─────────
         * **入口不得假定结果集必来自 `XnProbe_Result_Create`** ⇒ 这里**手工
         * 构造**结果集（宿主亦可自行构造）⇒ 统计入口必须自己守。 */
        XnProbeSummary sum;
        memset(&sum, 0x5A, sizeof(sum));
        sum.structSize = static_cast<int32_t>(sizeof(XnProbeSummary));
        const XnProbeSummary sumSnap = sum;

        XnProbeSample hand[1];
        hand[0] = sm;
        XnProbeResult handRes;
        memset(&handRes, 0, sizeof(handRes));
        handRes.structSize = static_cast<int32_t>(sizeof(XnProbeResult));
        handRes.nSamples = 1;
        handRes.samples = hand;
        handRes.source = "w92_hand";
        handRes.accuracy = kAcc;

        hand[0].measured = kNan;
        XN_CHECK_STATUS_EQ(XnProbe_Result_Summary(&handRes, &sum), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&sum, &sumSnap, sizeof(sum)), 0);   // 出参逐字节未改写

        hand[0] = sm;
        hand[0].nominal = kInf;
        XN_CHECK_STATUS_EQ(XnProbe_Result_Summary(&handRes, &sum), XN_BAD_PARAM);
        XN_CHECK_EQ(memcmp(&sum, &sumSnap, sizeof(sum)), 0);

        /* **合法路径**：偏差 `|1.5 − 0.5| = 1.0` ⇒ 逐位（0 容差）符合预期。 */
        hand[0] = sm;
        XnProbeSummary good;
        memset(&good, 0, sizeof(good));
        good.structSize = static_cast<int32_t>(sizeof(XnProbeSummary));
        XN_CHECK_STATUS(XnProbe_Result_Summary(&handRes, &good));
        const double kExpectDev = 1.0;
        XN_CHECK_EQ(memcmp(&good.maxDeviation, &kExpectDev, sizeof(kExpectDev)), 0);
        XN_CHECK_EQ(memcmp(&good.meanDeviation, &kExpectDev, sizeof(kExpectDev)), 0);
        XN_CHECK_EQ(good.nResidual, 1);

        /* **反向判据（②）**：`XnProbeResult.accuracy` 本入口**不读**（设备标称
         * 精度是元数据，不参与任何判据与算术）⇒ `NaN` **不拒**，且统计结果
         * 与有限精度那次**逐字节相同** ⇒ `NA` 的行为证据。 */
        XnProbeResult accNan = *resOk;
        accNan.accuracy = kNan;
        XnProbeSummary sumAcc;
        memset(&sumAcc, 0, sizeof(sumAcc));
        sumAcc.structSize = static_cast<int32_t>(sizeof(XnProbeSummary));
        XN_CHECK_STATUS(XnProbe_Result_Summary(&accNan, &sumAcc));
        XN_CHECK_EQ(memcmp(&sumAcc, &good, sizeof(sumAcc)), 0);

        /* **反向判据**：`pt.*` 本入口**不读**（偏差只由 `measured` / `nominal`
         * 决定）⇒ 非有限 `pt` **不拒**（判它属过度校验）。 */
        hand[0].pt = XnVec3{ kNan, kNan, kNan };
        XnProbeSummary sumPt;
        memset(&sumPt, 0, sizeof(sumPt));
        sumPt.structSize = static_cast<int32_t>(sizeof(XnProbeSummary));
        XN_CHECK_STATUS(XnProbe_Result_Summary(&handRes, &sumPt));

        /* ── ③ 实测回写：`accuracy` **不读** ⇒ 有限与 NaN 两次回写 ────────────
         * 两次回写唯一的差别是 `accuracy`（0.01 vs NaN）⇒ 残料模型必须**逐位
         * 相同** ⇒ 证明该字段未参与本入口的任何判定（`NA` 的行为证据）。 */
        XnStock stock;
        memset(&stock, 0, sizeof(stock));
        stock.type = XN_STOCK_BLOCK;
        stock.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
        stock.frame.z = XnVec3{ 0.0, 0.0, 1.0 };
        stock.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
        stock.frame.y = XnVec3{ 0.0, 1.0, 0.0 };
        stock.size = XnVec3{ 10.0, 20.0, 30.0 };
        stock.solid = XN_HANDLE_NULL;

        XnStockModel* modelA = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelA));
        XN_REQUIRE_TRUE(modelA != nullptr);
        XnStockModel* modelB = nullptr;
        XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &modelB));
        XN_REQUIRE_TRUE(modelB != nullptr);

        XnProbeResult accNanMeas = *resOk;
        accNanMeas.accuracy = kNan;
        XN_CHECK_STATUS(XnProbe_ApplyMeasured(fx.id, modelA, resOk, arena));
        XN_CHECK_STATUS(XnProbe_ApplyMeasured(fx.id, modelB, &accNanMeas, arena));
        XN_CHECK_EQ(memcmp(&modelA->residualVol, &modelB->residualVol,
                           sizeof(double)), 0);
        XN_CHECK_EQ(memcmp(&modelA->removedVol, &modelB->removedVol,
                           sizeof(double)), 0);
        XN_CHECK_EQ(modelA->source, modelB->source);
        XnStockProbe prA;
        memset(&prA, 0, sizeof(prA));
        prA.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelA, 1.0, 2.0, &prA));
        XnStockProbe prB;
        memset(&prB, 0, sizeof(prB));
        prB.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        XN_CHECK_STATUS(XnStockQuery_Probe(modelB, 1.0, 2.0, &prB));
        XN_CHECK_EQ(memcmp(&prA.topZ, &prB.topZ, sizeof(double)), 0);
        XN_CHECK_EQ(memcmp(&prA.floorZ, &prB.floorZ, sizeof(double)), 0);

        /* ── ⑤ W150：追加式新入口 `XnProbe_ApplyMeasuredFloor`（实测面 → 基准面）──
         *
         * **并入既有用例的理由**：L016 硬阈 12（`tests/Unit` 下的 `.cpp` 已满）⇒ 不得
         * 新增测试文件；用例清单在 `tests/Framework/TestMain.cpp`（不在本组路权）
         * ⇒ 不得新增 `XN_TEST` 名 ⇒ 本段并入 `Unit.TemplateConstraintSemantics`。
         *
         * **毛坯场景**（沿用本用例已建的 `stock`：10×20×30，格点原点 (0,0,0)）
         *   ⇒ 残料包围盒 bbMin = (0,0,0)、bbMax = (10,20,30)；网格 `cellXY` = 0.25
         *   ⇒ nx = 40、ny = 80；测点 (1.0, 2.0) ⇒ 列 (i=4, j=8)；测点 (1.1, 2.1) 与
         *   之**同列**（0.25 的一格内）。列初始状态：F = 0（毛坯底）、T = 30（毛坯顶）。
         *
         * 判据（逐条，对应交付报告的验收标准）：
         *   ① **失败时 `stock` 逐字节未改写**（9 条失败路径逐条判）；
         *   ② **同列矛盾在校验段判**（不是靠落笔段被拒）⇒ 断言"没有任何一列被写"；
         *   ③ **成功路径**：`floorZ` = 实测高度、`capThk` 相应变小、**材料账与体积
         *      字段一字未变**、`source` 变实测态、`predicted` 变 0；
         *   ④ **确定性**：同输入两次 ⇒ 残料状态逐位相同（P6）。
         */
        {
            /* 残料状态快照（公共摘要**逐字节** + 两列的读出值）。
             * ⚠️ 残料的列高程住在**内部表示**里（公共头不暴露列数组）⇒ "逐字节未改写"
             *   对列只能经**读出面**（`XnStockQuery_Probe`）取证。*/
            struct Snap {
                XnStockModel head;     ///< 公共摘要（`memcmp` 逐字节比）
                double       floorZ;   ///< 受影响列 (1.0, 2.0) 的本地已加工基准面 F
                double       topZ;     ///< 受影响列的残料顶 T
                double       capThk;   ///< 受影响列的残料帽厚
                double       farFloorZ;///< 未受影响列 (5.0, 6.0) 的 F
                double       farTopZ;  ///< 未受影响列的 T
            };
            auto takeSnap = [&](XnStockModel* m, Snap* out) {
                out->head = *m;
                XnStockProbe pr;
                memset(&pr, 0, sizeof(pr));
                pr.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
                const XnStatus st = XnStockQuery_Probe(m, 1.0, 2.0, &pr);
                out->floorZ = pr.floorZ;
                out->topZ = pr.topZ;
                out->capThk = pr.capThk;
                XnStockProbe far;
                memset(&far, 0, sizeof(far));
                far.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
                const XnStatus stFar = XnStockQuery_Probe(m, 5.0, 6.0, &far);
                out->farFloorZ = far.floorZ;
                out->farTopZ = far.topZ;
                return (st == XN_OK && stFar == XN_OK) ? XN_OK : XN_BAD_PARAM;
            };
            /* "状态逐位相同"的判据（公共摘要 + 两列，**逐字节**比）。*/
            auto sameSnap = [&](const Snap& a, const Snap& b) {
                return memcmp(&a.head, &b.head, sizeof(XnStockModel)) == 0 &&
                       memcmp(&a.floorZ, &b.floorZ, sizeof(double)) == 0 &&
                       memcmp(&a.topZ, &b.topZ, sizeof(double)) == 0 &&
                       memcmp(&a.capThk, &b.capThk, sizeof(double)) == 0 &&
                       memcmp(&a.farFloorZ, &b.farFloorZ, sizeof(double)) == 0 &&
                       memcmp(&a.farTopZ, &b.farTopZ, sizeof(double)) == 0;
            };

            const double kMeasZ = 20.0;       // 实测面绝对 Z（F = 0 ≤ 20 ≤ T = 30）
            const double kMeasZ2 = 25.0;      // 同列的另一个实测高度（⇒ 矛盾）
            XnProbeSample surf;
            memset(&surf, 0, sizeof(surf));
            surf.kind = XN_PROBE_SURFACE;
            surf.face = -1;
            surf.group = XN_FACEGRP_NONE;
            surf.pt = XnVec3{ 1.0, 2.0, 20.0 };
            surf.nominal = 20.0;
            surf.measured = kMeasZ;

            /* ── ③ 成功路径：实测面 20.0 ⇒ 该列基准面抬到 20（**只抬 F**）────── */
            XnStockModel* mOk = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mOk));
            XN_REQUIRE_TRUE(mOk != nullptr);
            Snap okBefore;
            XN_CHECK_STATUS(takeSnap(mOk, &okBefore));
            XN_CHECK_STATUS(XnProbe_ApplyMeasuredFloor(fx.id, &surf, 1, mOk));
            Snap okAfter;
            XN_CHECK_STATUS(takeSnap(mOk, &okAfter));
            /* F = 实测高度；T **不动**；帽厚 = 30 − 20 = 10（**变小**）。*/
            XN_CHECK_EQ(memcmp(&okAfter.floorZ, &kMeasZ, sizeof(double)), 0);
            XN_CHECK_EQ(memcmp(&okAfter.topZ, &okBefore.topZ, sizeof(double)), 0);
            const double kCap10 = 10.0;
            XN_CHECK_EQ(memcmp(&okAfter.capThk, &kCap10, sizeof(double)), 0);
            /* **材料账与体积字段一字未变**（`SetFloor` 只写 F）。*/
            XN_CHECK_EQ(memcmp(&okAfter.head.residualVol, &okBefore.head.residualVol,
                               sizeof(double)), 0);
            XN_CHECK_EQ(memcmp(&okAfter.head.removedVol, &okBefore.head.removedVol,
                               sizeof(double)), 0);
            XN_CHECK_EQ(okAfter.head.nOps, okBefore.head.nOps);
            XN_CHECK_EQ(memcmp(&okAfter.head.bbMin, &okBefore.head.bbMin,
                               sizeof(XnVec3)), 0);
            XN_CHECK_EQ(memcmp(&okAfter.head.bbMax, &okBefore.head.bbMax,
                               sizeof(XnVec3)), 0);
            /* 来源 → 实测态；`predicted` → 0（它是 `source` 的派生量）。*/
            XN_CHECK_EQ(okAfter.head.source,
                        static_cast<long long>(XN_STOCKSRC_MEASURED));
            XN_CHECK_EQ(okAfter.head.predicted, 0);
            /* **未被写到的列逐位不变**（基准面只抬被点名的那一列）。*/
            XN_CHECK_EQ(memcmp(&okAfter.farFloorZ, &okBefore.farFloorZ,
                               sizeof(double)), 0);
            XN_CHECK_EQ(memcmp(&okAfter.farTopZ, &okBefore.farTopZ, sizeof(double)), 0);

            /* ── ① 失败路径：逐条判 ⇒ 每次失败后 `stock` **逐字节未改写** ─────── */
            /* **每个失败用例用自己的一份模型**（不共用）：否则前一个用例的半写会
             * 污染后一个用例的"未改写"断言 ⇒ 红行归因会失真（判别性取证要求
             * **逐条独立**）。*/
            auto expectBadParamUnchanged = [&](const XnProbeSample* sm, int32_t cnt) {
                XnStockModel* m = nullptr;
                XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &m));
                XN_REQUIRE_TRUE(m != nullptr);
                Snap before;
                XN_CHECK_STATUS(takeSnap(m, &before));
                XN_CHECK_STATUS_EQ(XnProbe_ApplyMeasuredFloor(fx.id, sm, cnt, m),
                                   XN_BAD_PARAM);
                Snap now;
                XN_CHECK_STATUS(takeSnap(m, &now));
                XN_CHECK_TRUE(sameSnap(before, now));   // 失败路径不改写 stock
            };
            /* (a) 空指针 / 采样数与数组长度不一致。*/
            XN_CHECK_STATUS_EQ(XnProbe_ApplyMeasuredFloor(fx.id, nullptr, 1, nullptr),
                               XN_BAD_PARAM);      // 采样数组与模型皆空
            expectBadParamUnchanged(nullptr, 1);              // 采样数组为空
            expectBadParamUnchanged(&surf, 0);                // 采样数 = 0
            /* (b) **无 `XN_PROBE_SURFACE` 采样**（残料类采样归既有入口 ⇒ 本入口拒）。*/
            XnProbeSample resid = surf;
            resid.kind = XN_PROBE_RESIDUAL;
            resid.measured = 1.5;
            expectBadParamUnchanged(&resid, 1);
            /* (c) **被读浮点非有限**（`NaN` / `±Inf` ⇒ 一律拒，不夹值、不换缺省）。*/
            XnProbeSample nanMeas = surf;
            nanMeas.measured = kNan;
            expectBadParamUnchanged(&nanMeas, 1);
            XnProbeSample infMeas = surf;
            infMeas.measured = kInf;
            expectBadParamUnchanged(&infMeas, 1);
            XnProbeSample nanPt = surf;
            nanPt.pt.x = kNan;
            expectBadParamUnchanged(&nanPt, 1);
            /* (d) **坐标越界**（测点落在模型之外 ⇒ 无列可写）。*/
            XnProbeSample oob = surf;
            oob.pt = XnVec3{ 100.0, 2.0, 20.0 };
            expectBadParamUnchanged(&oob, 1);
            /* (e) 目标高度**低于该列当前基准面**（F = 0 ⇒ z < 0 ⇒ 只升不降）。*/
            XnProbeSample below = surf;
            below.measured = -1.0;
            expectBadParamUnchanged(&below, 1);
            /* (f) 目标高度**高于该列残料顶面**（T = 30 ⇒ z > 30 ⇒ 不得凭空造料）。*/
            XnProbeSample above = surf;
            above.measured = 35.0;
            expectBadParamUnchanged(&above, 1);
            /* (g) **同一列的多个采样互相矛盾** ⇒ 矛盾**在校验段**判 ⇒
             *     **没有任何一列被写**（第一条采样本可合法落笔 ⇒ 若实现是"边校验
             *     边写"，这里就会看到 F 被抬到 20 ⇒ **半写**）。*/
            XnProbeSample two[2];
            two[0] = surf;                                  // (1.0, 2.0) ⇒ 20.0
            two[1] = surf;                                  // (1.1, 2.1) ⇒ **同列** ⇒ 25.0
            two[1].pt = XnVec3{ 1.1, 2.1, 25.0 };
            two[1].measured = kMeasZ2;
            expectBadParamUnchanged(two, 2);
            /* (g2) **同一条判据的"顺序变体"**：把两条采样的**高度次序调换**
             *   （先 25.0、后 20.0）⇒ 若实现是"边校验边写"，第一条会把 F 抬到
             *   25，第二条因"低于当前基准面"被拒 ⇒ 报的是 `XN_BAD_PARAM`（**错误码
             *   与 (g) 一样**）⇒ **只有"失败后模型未改写"这一条能把两种实现分开**
             *   ⇒ 这就是"矛盾必须在**校验段**判"的判别性证据。*/
            XnProbeSample twoDesc[2];
            twoDesc[0] = surf;                              // (1.0, 2.0) ⇒ 25.0（先落笔）
            twoDesc[1] = surf;                              // (1.1, 2.1) ⇒ **同列** ⇒ 20.0
            twoDesc[0].measured = kMeasZ2;
            twoDesc[0].pt = XnVec3{ 1.0, 2.0, 25.0 };
            twoDesc[1].pt = XnVec3{ 1.1, 2.1, 20.0 };
            twoDesc[1].measured = kMeasZ;
            expectBadParamUnchanged(twoDesc, 2);
            /* (h) **预测来源的模型须拒**（实测不得覆盖预测 ⇒ 须从毛坯重建）。*/
            XnStockModel* mPred = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mPred));
            XN_REQUIRE_TRUE(mPred != nullptr);
            XN_CHECK_STATUS(XnStockModel_SetSource(mPred, XN_STOCKSRC_PREDICTED));
            Snap predBefore;
            XN_CHECK_STATUS(takeSnap(mPred, &predBefore));
            XN_CHECK_STATUS_EQ(XnProbe_ApplyMeasuredFloor(fx.id, &surf, 1, mPred),
                               XN_BAD_PARAM);
            Snap predAfter;
            XN_CHECK_STATUS(takeSnap(mPred, &predAfter));
            XN_CHECK_TRUE(sameSnap(predBefore, predAfter));
            /* (i) **跨分区** ⇒ `XN_WRONG_PARTITION`（D-86），且模型原样。*/
            XnStockModel* mPart = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mPart));
            XN_REQUIRE_TRUE(mPart != nullptr);
            Snap partBefore;
            XN_CHECK_STATUS(takeSnap(mPart, &partBefore));
            XN_CHECK_STATUS_EQ(XnProbe_ApplyMeasuredFloor(fx.id + 1, &surf, 1, mPart),
                               XN_WRONG_PARTITION);
            Snap partAfter;
            XN_CHECK_STATUS(takeSnap(mPart, &partAfter));
            XN_CHECK_TRUE(sameSnap(partBefore, partAfter));

            /* ── ② **前置自证**：两个测点确实落在**同一列** ─────────────────────
             * 否则 (g) 那条判据可能因**别的原因**通过 ⇒ 判据无效。证明方式走
             * **纯读出面**：先在另一个模型上把 (1.0, 2.0) 的基准面抬到 20，再读
             * (1.1, 2.1) ⇒ 若同列，读到的 F 也是 20（不依赖实现内部的换算公式）。*/
            XnStockModel* mCell = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mCell));
            XN_REQUIRE_TRUE(mCell != nullptr);
            XN_CHECK_STATUS(XnProbe_ApplyMeasuredFloor(fx.id, &surf, 1, mCell));
            XnStockProbe prCell;
            memset(&prCell, 0, sizeof(prCell));
            prCell.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
            XN_CHECK_STATUS(XnStockQuery_Probe(mCell, 1.1, 2.1, &prCell));
            XN_CHECK_EQ(memcmp(&prCell.floorZ, &kMeasZ, sizeof(double)), 0);

            /* ── ④ **确定性**：同输入两次 ⇒ 残料状态逐位相同（P6）────────────── */
            XnStockModel* mDet1 = nullptr;
            XnStockModel* mDet2 = nullptr;
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mDet1));
            XN_CHECK_STATUS(XnStockModel_Create(fx.id, &stock, arena, &mDet2));
            XN_REQUIRE_TRUE(mDet1 != nullptr);
            XN_REQUIRE_TRUE(mDet2 != nullptr);
            XN_CHECK_STATUS(XnProbe_ApplyMeasuredFloor(fx.id, &surf, 1, mDet1));
            XN_CHECK_STATUS(XnProbe_ApplyMeasuredFloor(fx.id, &surf, 1, mDet2));
            Snap det1;
            Snap det2;
            XN_CHECK_STATUS(takeSnap(mDet1, &det1));
            XN_CHECK_STATUS(takeSnap(mDet2, &det2));
            XN_CHECK_TRUE(sameSnap(det1, det2));
        }

        /* ── ④ 批处理变量：非有限 `value` ⇒ `XN_BAD_PARAM`（**既有守卫**）────── */
        XnBatchOpts bo;
        memset(&bo, 0, sizeof(bo));
        bo.structSize = static_cast<int32_t>(sizeof(XnBatchOpts));
        bo.key = "w92_batch";
        bo.parentKey = nullptr;
        XnHandle bh = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnBatch_Create(fx.id, &bo, &bh));

        XnBatchVar var;
        memset(&var, 0, sizeof(var));
        var.name = "w92_var";
        var.unit = nullptr;
        var.value = kNan;
        XN_CHECK_STATUS_EQ(XnBatch_SetVar(bh, &var), XN_BAD_PARAM);
        var.value = kInf;
        XN_CHECK_STATUS_EQ(XnBatch_SetVar(bh, &var), XN_BAD_PARAM);
        var.value = 1.25;
        XN_CHECK_STATUS(XnBatch_SetVar(bh, &var));
        XnBatch bview;
        memset(&bview, 0, sizeof(bview));
        bview.structSize = static_cast<int32_t>(sizeof(XnBatch));
        XN_CHECK_STATUS(XnBatch_Ask(bh, &bview));
        XN_CHECK_EQ(bview.nVars, 1);
        XN_CHECK_EQ(memcmp(&bview.vars[0].value, &var.value, sizeof(var.value)), 0);

        /* ── ⑤ 变量替换：非有限 `stockDim` ⇒ `XN_BAD_PARAM`（**既有守卫**）─────
         * 本入口**不直接读** `stockDim`，而是把 `ctx` **原样转交**
         * `XnTemplate_Resolve` ⇒ 由其既有守卫 `sResolveCtxFinite` 拦下 ⇒
         * 错误码原样透传，失败时 `*out` 未改写。 */
        XnResolveCtx badCtx;
        memset(&badCtx, 0, sizeof(badCtx));
        badCtx.structSize = static_cast<int32_t>(sizeof(XnResolveCtx));
        badCtx.material = nullptr;
        badCtx.machine = nullptr;
        badCtx.stockType = -1;
        badCtx.stockDim = kNan;

        XnParamSet* const kSetSentinel =
            reinterpret_cast<XnParamSet*>(0x5A5A5A5A5A5A5A5AULL);
        XnParamSet* outSet = kSetSentinel;
        XN_CHECK_STATUS_EQ(XnBatch_Substitute(bh, child, &badCtx, arena, &outSet),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(outSet == kSetSentinel);

        /* **合法路径**：有限 `stockDim` ⇒ 不因有限性被拒 ⇒ 替换照常完成，
         * 生效值逐位不变（D-93：0 容差、位模式硬判据）。 */
        badCtx.stockDim = 0.0;
        outSet = nullptr;
        XN_CHECK_STATUS(XnBatch_Substitute(bh, child, &badCtx, arena, &outSet));
        XN_REQUIRE_TRUE(outSet != nullptr);
        const XnOverride* subRec = FindItem(outSet, key);
        XN_REQUIRE_TRUE(subRec != nullptr);
        const double kExpectV = 1.5;
        XN_CHECK_EQ(memcmp(&subRec->v, &kExpectV, sizeof(kExpectV)), 0);
    }

    /* ── W91（D-94 第三类浮点入参）：额定校核的**门禁盲区**读点 ──────────────
     *
     * **并入既有用例的理由**：L016 硬阈 12（`tests/Unit/` 下的测试文件已满）
     * ⇒ 不得新增测试文件；用例清单在 `tests/Framework/TestMain.cpp`（不在本组路权）
     * ⇒ 不得新增 `XN_TEST` 名 ⇒ 本段并入 `Unit.TemplateConstraintSemantics`。
     *
     * **被测读点**：`XnBatch_CheckLimits` 读的 `set->items[i].v`（`XnOverride.v`）
     * 经**指针数组**到达 ⇒ 门禁**枚举不到**（`XnParamSet` 自身无 `double` 字段
     * ⇒ 它不是"浮点结构体" ⇒ 连盲区清单都不进）⇒ 该入口**自守**。
     *
     * **危害（实测）**：`v = NaN` ⇒ `v > limit` **恒假**（NaN 与任何值比较恒为
     * false）⇒ **超额定校核被静默跳过** ⇒ 参数集带着 NaN 通过额定闸门
     * （漏报 ⇒ 过切侧）。改前：返回 `XN_OK`；改后：`XN_BAD_PARAM`。
     * **既有判据与错误码不动**（D-102 ①）：超限仍是 `XN_PLAN_FAULT`。
     */
    {
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();

        /* 角色登记：参数键 ⇒ 切削用量，额定对应 = 切削速度（`maxVc`）。 */
        XnParamRoleEntry role;
        memset(&role, 0, sizeof(role));
        role.stratKey = nullptr;               // 跨策略通用登记
        role.paramKey = "w91_vc_param";
        role.role = XN_PROLE_CUTCOND;
        role.limit = XN_LIMIT_VC;
        XN_CHECK_STATUS(XnBatch_DeclareRole(&role));

        /* ── **W198（D-109 ③）**：`role` 的**值域外**值 ⇒ 定义良好 ────────────
         * `role` 是**公共结构体 `XnParamRoleEntry` 的字段**、宿主**可构造**
         * （`XnBatch_DeclareRole` 收宿主给的条目）⇒ 属**引擎外**的值 ⇒ 越界值
         * **一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。**注入手法**：**按字节
         * 偏移 `memcpy`** 写原始整数——**不得**写 `role.role = 99`（**把越界整数
         * 转成枚举本身就是第二处 UB**）。
         * **判据与错误码一字未动**（D-102 ①）：既有守卫**只拒 `XN_PROLE_NONE`** ⇒
         * 其余越界值**照收**（登记成功）⇒ 本断言钉住的是"**不崩、不 UB、且判据
         * 未变**"（改前在 UB 下也是登记成功 ⇒ **同结果**）。 */
        {
            XnParamRoleEntry badRole;
            memset(&badRole, 0, sizeof(badRole));
            badRole.stratKey = nullptr;
            badRole.paramKey = "w198_out_of_domain_role";
            badRole.role = XN_PROLE_CUTCOND;
            badRole.limit = XN_LIMIT_VC;
            const int32_t kBadRaw = 99;              // 值域外的整数
            memcpy(reinterpret_cast<unsigned char*>(&badRole) + offsetof(XnParamRoleEntry, role),
                   &kBadRaw, sizeof(kBadRaw));
            XN_CHECK_STATUS(XnBatch_DeclareRole(&badRole));
        }

        /* 批处理句柄（提供角色表里的额定对应关系）。 */
        XnBatchOpts bo91;
        memset(&bo91, 0, sizeof(bo91));
        bo91.structSize = static_cast<int32_t>(sizeof(XnBatchOpts));
        bo91.key = "w91_limits_batch";
        bo91.parentKey = nullptr;
        XnHandle bh91 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnBatch_Create(fx.id, &bo91, &bh91));

        /* 刀具：`maxVc = 100`（额定上限；`maxFz = 0` ⇒ 该刀无单齿进给额定）。 */
        XnToolOpts tops;
        memset(&tops, 0, sizeof(tops));
        tops.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
        tops.number = 91;
        tops.kind = XN_TOOL_MILL;
        tops.geom = XN_GEOM_FLAT;
        tops.dia = 10.0;
        tops.cornerR = 0.0;
        tops.fluteLen = 20;
        tops.fluteZ = 3;
        tops.shankDia = 10.0;
        tops.fluteToHolder = 20;
        tops.maxVc = 100.0;
        tops.maxFz = 0.0;
        tops.name = "w91_tool";
        XnHandle toolH = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTool_Create(fx.id, &tops, &toolH));

        /* 一条被校核的声明项：`paramKey` 命中上面的登记。 */
        XnOverride ov;
        memset(&ov, 0, sizeof(ov));
        ov.structSize = static_cast<int32_t>(sizeof(XnOverride));
        ov.kind = XN_OVR_VALUE;
        ov.paramKey = "w91_vc_param";
        ov.unit = nullptr;
        ov.v = 50.0;                            // 合法值（在额定内）
        ov.hi = 0.0;
        ov.src = XN_PSRC_TEMPLATE;
        ov.origin = nullptr;
        ov.varName = nullptr;
        ov.cond.dim = XN_COND_NONE;
        ov.cond.cmp = XN_CONDOP_EQ;
        ov.cond.key = nullptr;
        ov.cond.num = 0.0;
        ov.constrained = 0;
        ov.cLo = 0.0;
        ov.cHi = 0.0;

        XnParamSet set;
        memset(&set, 0, sizeof(set));
        set.structSize = static_cast<int32_t>(sizeof(XnParamSet));
        set.n = 1;
        set.items = &ov;

        /* ① **合法路径**：有限且在额定内 ⇒ 放行（`v = 50 < 100`）。 */
        XN_CHECK_STATUS(XnBatch_CheckLimits(bh91, &set, toolH));

        /* ② **超额定**：有限但 `v = 300 > 100` ⇒ **既有**判据 `XN_PLAN_FAULT`
         *    **原样保留**（D-102 ①）⇒ 证明本批**未改**既有判据与错误码。 */
        ov.v = 300.0;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &set, toolH), XN_PLAN_FAULT);

        /* ③ **非有限** ⇒ `XN_BAD_PARAM`（本批新增覆盖）⇒ 额定校核不再被静默跳过。
         *    注意 `-Inf`：`+Inf > limit` 为真 ⇒ 走**既有**超限判据 ⇒ 报既有的
         *    `XN_PLAN_FAULT`（D-102 ①：既有错误码一字不动）⇒ 这里只断言 NaN 与
         *    `-Inf`（`+Inf` 归 ② 的既有判据，见下）。 */
        ov.v = kNan;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &set, toolH), XN_BAD_PARAM);
        ov.v = -kInf;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &set, toolH), XN_BAD_PARAM);

        /* ③b **`+Inf`**：`+Inf > limit` 为真 ⇒ **既有**超限判据先拦 ⇒ 报既有的
         *     `XN_PLAN_FAULT`（既有错误码**原样保留**，D-102 ①）⇒ 本批未改它。 */
        ov.v = kInf;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &set, toolH), XN_PLAN_FAULT);

        /* ④ **只判非有限**：`v <= 0` 是**合法值**（零/负切削用量）⇒ **不拒**
         *    （D-107 判据文本统一：只判非有限，不判 0 / 负值）。 */
        ov.v = 0.0;
        XN_CHECK_STATUS(XnBatch_CheckLimits(bh91, &set, toolH));
        ov.v = -1.0;
        XN_CHECK_STATUS(XnBatch_CheckLimits(bh91, &set, toolH));

        /* ⑤ **数组与长度不一致**：`items` 为空而 `n > 0` ⇒ 改前**野指针读**
         *    （实测 SIGSEGV）⇒ 改后 `XN_BAD_PARAM`（不崩）。 */
        XnParamSet badSet;
        memset(&badSet, 0, sizeof(badSet));
        badSet.structSize = static_cast<int32_t>(sizeof(XnParamSet));
        badSet.n = 1;
        badSet.items = nullptr;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &badSet, toolH), XN_BAD_PARAM);

        /* ⑥ **长度非负**：`n < 0` ⇒ `XN_BAD_PARAM`（不越界遍历）。 */
        badSet.n = -1;
        badSet.items = &ov;
        XN_CHECK_STATUS_EQ(XnBatch_CheckLimits(bh91, &badSet, toolH), XN_BAD_PARAM);
    }

    /* ── W102（D-94 第三类浮点入参 · `XnParamDesc` 盲区 B）：参数表的三个 double ──
     *
     * **被测对象**：`XnParamDesc` 的 `defVal` / `minVal` / `maxVal`（门禁**盲区 B**
     * ——浮点只经**指针**间接到达 ⇒ 门禁枚举不到逐字段键 ⇒ 必须**族级登记**）。
     *
     * **为何要测**：`XnStrategy_Register` 已在**登记时**拒非有限参数表
     * （`src/Strategy/Strategy.cpp:507`），但 `XnStrategyDesc.params` 是**宿主
     * 自有的借用视图**——`Strategy.h` 的 rev2 注记只要求它"活得比注册表久"，
     * **不要求"不被改写"** ⇒ 登记后宿主改写该表 ⇒ 登记期守卫**不再支配**读点。
     * 实测（改前）：登记后把 `defVal` 改成 NaN ⇒ `XnTemplate_Resolve` 仍返回
     * `XN_OK` 且解析结果里落地的是 NaN；把 `minVal`/`maxVal` 改成 NaN ⇒
     * `src/Plan/Batch.cpp:819` 的越界判据整个被架空（NaN 让 `minVal <= maxVal`
     * **恒假**）⇒ 越界值 999.0 被**静默接受**并写进参数集。
     * ⇒ 方向：**漏报 ⇒ 过切侧**（D-98）。
     *
     * **并入既有用例的理由**：L016 硬阈 12（`tests/Unit/` 已满）⇒ 不得新增测试
     * 文件；用例清单在 `tests/Framework/TestMain.cpp`（不在本组路权）⇒ 不得新增
     * `XN_TEST` 名 ⇒ 本段并入 `Unit.TemplateConstraintSemantics`。
     */
    {
        /* 宿主自有的**可变**参数表（借用视图：登记后宿主可改写 ⇒ 读点必须自守）。 */
        static XnParamDesc sW102Params[3] = {
            { "w102_p", XN_PARAM_DOUBLE, 0, 0.0, 10.0, 1.0, 0, "mm", "W102 参数(被变量覆盖)" },
            { "w102_q", XN_PARAM_DOUBLE, 0, 0.0, 20.0, 2.0, 0, "mm", "W102 参数(不被覆盖⇒默认值读点)" },
            { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr }
        };
        const double kNan = std::numeric_limits<double>::quiet_NaN();

        XnStrategyDesc desc;
        memset(&desc, 0, sizeof(desc));
        desc.key = "w102_probe";
        desc.name = "W102 探针策略";
        desc.family = XN_FAM_ROUGH;
        desc.version = 1u;
        desc.optsSize = 64;
        desc.params = sW102Params;
        desc.nParams = 2;
        desc.prereq = nullptr;
        XnHandle strat102 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Register(fx.id, &desc, &strat102));

        XnTemplateOpts tops102;
        memset(&tops102, 0, sizeof(tops102));
        tops102.structSize = static_cast<int32_t>(sizeof(XnTemplateOpts));
        tops102.key = "w102_tmpl";
        tops102.version.major = 1;
        tops102.version.minor = 0;
        tops102.version.patch = 0;
        tops102.parentKey = nullptr;
        tops102.stratKey = "w102_probe";
        tops102.stratVersion = 1u;
        XnHandle tmpl102 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &tops102, &tmpl102));

        /* 一条**变量引用**覆盖（批处理替换路径的入口）。 */
        XnOverride ov102;
        memset(&ov102, 0, sizeof(ov102));
        ov102.structSize = static_cast<int32_t>(sizeof(XnOverride));
        ov102.kind = XN_OVR_VALUE;
        ov102.paramKey = "w102_p";
        ov102.unit = nullptr;
        ov102.v = 0.0;
        ov102.hi = 0.0;
        ov102.src = XN_PSRC_TEMPLATE;
        ov102.origin = nullptr;
        ov102.varName = "w102_v";
        ov102.cond.dim = XN_COND_NONE;
        ov102.cond.cmp = XN_CONDOP_EQ;
        ov102.cond.key = nullptr;
        ov102.cond.num = 0.0;
        ov102.constrained = 0;
        ov102.cLo = 0.0;
        ov102.cHi = 0.0;
        XN_CHECK_STATUS(XnTemplate_SetOverride(tmpl102, &ov102));

        /* 角色登记（变量替换的前提；`stratKey` 空 ⇒ 跨策略通用登记）。 */
        XnParamRoleEntry role102;
        memset(&role102, 0, sizeof(role102));
        role102.stratKey = nullptr;
        role102.paramKey = "w102_p";
        role102.role = XN_PROLE_CUTCOND;
        role102.limit = XN_LIMIT_VC;
        XN_CHECK_STATUS(XnBatch_DeclareRole(&role102));

        XnBatchOpts bopts102;
        memset(&bopts102, 0, sizeof(bopts102));
        bopts102.structSize = static_cast<int32_t>(sizeof(XnBatchOpts));
        bopts102.key = "w102_batch";
        bopts102.parentKey = nullptr;
        XnHandle batch102 = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnBatch_Create(fx.id, &bopts102, &batch102));

        XnBatchVar var102;
        memset(&var102, 0, sizeof(var102));
        var102.name = "w102_v";
        var102.value = 5.0;                       /* 合法值（域 [0, 10]） */
        var102.unit = nullptr;
        XN_CHECK_STATUS(XnBatch_SetVar(batch102, &var102));

        /* ① **合法路径（对照组）**：全有限 ⇒ 解析出**引擎默认值** `2.0`（逐位），
         *    批处理替换出变量值 `5.0`（逐位）⇒ 证明合法路径**逐位不变**（D-93）。 */
        {
            XnParamSet* set = nullptr;
            XN_CHECK_STATUS(XnTemplate_Resolve(tmpl102, nullptr, arena, &set));
            XN_CHECK_EQ(set->n, 2);
            const XnOverride* q = FindItem(set, "w102_q");
            XN_REQUIRE_TRUE(q != nullptr);
            const double kExpectQ = 2.0;
            XN_CHECK_EQ(memcmp(&q->v, &kExpectQ, sizeof(kExpectQ)), 0);

            XnParamSet* sub = nullptr;
            XN_CHECK_STATUS(XnBatch_Substitute(batch102, tmpl102, nullptr, arena, &sub));
            const XnOverride* p = FindItem(sub, "w102_p");
            XN_REQUIRE_TRUE(p != nullptr);
            const double kExpectP = 5.0;
            XN_CHECK_EQ(memcmp(&p->v, &kExpectP, sizeof(kExpectP)), 0);
        }

        /* ② **越界仍报既有判据**（D-102 ①：既有守卫的判据与错误码**一律不动**）：
         *    变量 999.0 超出参数表合法域 [0, 10] ⇒ `XN_PLAN_FAULT`（**原样保留**）。 */
        {
            var102.value = 999.0;
            XN_CHECK_STATUS(XnBatch_SetVar(batch102, &var102));
            XnParamSet* sub = nullptr;
            XN_CHECK_STATUS_EQ(XnBatch_Substitute(batch102, tmpl102, nullptr, arena, &sub),
                               XN_PLAN_FAULT);
        }

        /* ③ **坏值 ⇒ 拒**：`defVal` 非有限 ⇒ `XnTemplate_Resolve` 报
         *    `XN_BAD_PARAM`（改前返回 `XN_OK` ⇒ NaN 默认值进了工艺参数集）；
         *    **出参哨兵逐字节未改写**（`out` 指针与被指内存两处都查）。 */
        {
            sW102Params[1].defVal = kNan;
            XnParamSet kSentinel;
            memset(&kSentinel, 0x5A, sizeof(kSentinel));
            unsigned char kExpectBytes[sizeof(XnParamSet)];
            memset(kExpectBytes, 0x5A, sizeof(kExpectBytes));
            XnParamSet* outSet = &kSentinel;
            XN_CHECK_STATUS_EQ(XnTemplate_Resolve(tmpl102, nullptr, arena, &outSet),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(outSet == &kSentinel);
            XN_CHECK_EQ(memcmp(&kSentinel, kExpectBytes, sizeof(kSentinel)), 0);
            sW102Params[1].defVal = 2.0;
        }

        /* ④ **坏值 ⇒ 拒**：`minVal` / `maxVal` 非有限 ⇒ 越界判据被架空 ⇒
         *    `XnBatch_Substitute` 报 `XN_BAD_PARAM`（改前返回 `XN_OK` ⇒ 越界值
         *    999.0 被静默接受）；**出参哨兵逐字节未改写**。 */
        {
            sW102Params[0].minVal = kNan;
            sW102Params[0].maxVal = kNan;
            XnParamSet kSentinel;
            memset(&kSentinel, 0x5A, sizeof(kSentinel));
            unsigned char kExpectBytes[sizeof(XnParamSet)];
            memset(kExpectBytes, 0x5A, sizeof(kExpectBytes));
            XnParamSet* outSet = &kSentinel;
            XN_CHECK_STATUS_EQ(XnBatch_Substitute(batch102, tmpl102, nullptr, arena, &outSet),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(outSet == &kSentinel);
            XN_CHECK_EQ(memcmp(&kSentinel, kExpectBytes, sizeof(kSentinel)), 0);
            sW102Params[0].minVal = 0.0;
            sW102Params[0].maxVal = 10.0;
        }

        /* ⑤ **反向判据（不读 ⇒ 不判）**：`defVal` 有限而**边界**非有限 ⇒
         *    `XnTemplate_Resolve` **不拒**（本函数不读 `minVal`/`maxVal`——
         *    那两项的读点在 `src/Plan/Batch.cpp:819`）⇒ 证明新守卫**只判
         *    各读点真正用到的字段**，不误拒合法调用方。 */
        {
            sW102Params[0].minVal = kNan;
            sW102Params[0].maxVal = kNan;
            XnParamSet* set = nullptr;
            XN_CHECK_STATUS(XnTemplate_Resolve(tmpl102, nullptr, arena, &set));
            sW102Params[0].minVal = 0.0;
            sW102Params[0].maxVal = 10.0;
        }

        /* ⑥ **W198（D-109 ③）**：参数表的 `type` 是**枚举字段**且**宿主可改写**
         *    （`XnStrategyDesc.params` 是**宿主自有的借用视图**——W102 段已述
         *    "登记后宿主可改写该表"；`sValidateDesc` 只校 `minVal`/`maxVal`/
         *    `defVal` 的有限性，**不校 `type` 的值域**）⇒ `src/Plan/Batch.cpp`
         *    的 `ranged` 判据**直接读**它 ⇒ 越界值**一读即 UB** ⇒ "先读再判"
         *    的判据**自身**成了缺陷。**注入手法**：**按字节偏移 `memcpy`** 写
         *    原始整数——**不写** `type = 99`（**把越界整数转成枚举本身就是第二
         *    处 UB**，C++17 [expr.enum]/3）⇒ 注入点自己不炸 ⇒ 证的是引擎的**读**。
         *    **判据与错误码一字未动**（D-102 ①）：域外的 `type` **不匹配**
         *    `XN_PARAM_DOUBLE` / `XN_PARAM_INT` / `XN_PARAM_ENUM` 三者 ⇒
         *    `ranged` 为假 ⇒ 与改前（UB 下的同一取值）**逐位同结果**。本断言
         *    钉住的是"**不崩、结果不变**"。*/
        {
            var102.value = 5.0;                       /* 落在合法域内 ⇒ 结果与
                                                          `ranged` 真假无关 */
            XN_CHECK_STATUS(XnBatch_SetVar(batch102, &var102));
            const int32_t kBadRaw = 99;               // 值域外的整数
            memcpy(reinterpret_cast<unsigned char*>(&sW102Params[0]) +
                       offsetof(XnParamDesc, type),
                   &kBadRaw, sizeof(kBadRaw));
            XnParamSet* sub = nullptr;
            XN_CHECK_STATUS(XnBatch_Substitute(batch102, tmpl102, nullptr, arena, &sub));
            const XnOverride* p = FindItem(sub, "w102_p");
            XN_REQUIRE_TRUE(p != nullptr);
            const double kExpectP = 5.0;
            XN_CHECK_EQ(memcmp(&p->v, &kExpectP, sizeof(kExpectP)), 0);
            /* 复原（该表是**静态**的 ⇒ 不得影响后续用例）。 */
            const int32_t kGoodRaw = XN_PARAM_DOUBLE;
            memcpy(reinterpret_cast<unsigned char*>(&sW102Params[0]) +
                       offsetof(XnParamDesc, type),
                   &kGoodRaw, sizeof(kGoodRaw));
            var102.value = 999.0;                     /* 复原块 ② 的取值 */
        }
    }

    /* ── W152：工位缺口对账（`XnWorkflow_ReportStationGaps`）─────────────────────
     *
     * **并入既有用例的理由**：L016 硬阈 12（`tests/Unit` 下的 `.cpp` 已满）⇒ 不得
     * 新增测试文件；用例清单在 `tests/Framework/TestMain.cpp`（不在本组路权）
     * ⇒ 不得新增 `XN_TEST` 名 ⇒ 本段并入 `Unit.TemplateConstraintSemantics`。
     *
     * **危害（23 篇 D-162 ③ / W148 ②）**：某**计划工位一条 Move 都不产** ⇒ 该工位
     * **无** `XN_LINK_STATION` **标记** ⇒ **标记出现序号与计划工位号错位** ⇒ 写出器
     * （按**标记出现序**取 G54 族）与仿真同口径 ⇒ **后一个**工位的档位被配给
     * **前一个**工位的刀位 ⇒ **坐标系与实际装夹反过来**（偏 120.0 mm）⇒ 宿主此前
     * **无法自省**（无任何公共面能报出"哪个工位没标记"）。本入口**只报告、绝不代偿**。
     *
     * **场景**：三个装夹（**装夹序** 0 / 1 / 2 ⇒ **计划工位号** 0 / 1 / 2），每个装夹
     * 一道工序（工位 0 = 装夹 A、工位 1 = 装夹 B、工位 2 = 装夹 C）。刀路三态：
     * **有 Move** / **空刀路**（`Count == 0`）/ **空指针**（`NULL`）。
     */
    {
        /* ── 夹具：机床 + 刀具 + 三个装夹（**给定装夹序**） + 三个工序 ──────── */
        auto makeJoint = [](XnJointType type, double dx, double dy, double dz,
                            double lo, double hi) {
            XnJoint j;
            memset(&j, 0, sizeof(j));
            j.type = type;
            j.dir = XnVec3{ dx, dy, dz };
            j.origin = XnVec3{ 0.0, 0.0, 0.0 };
            j.minT = lo;
            j.maxT = hi;
            return j;
        };
        auto makeFrame = []() {
            XnFrame f;
            memset(&f, 0, sizeof(f));
            f.origin = XnVec3{ 0.0, 0.0, 0.0 };
            f.z = XnVec3{ 0.0, 0.0, 1.0 };
            f.x = XnVec3{ 1.0, 0.0, 0.0 };
            f.y = XnVec3{ 0.0, 1.0, 0.0 };
            return f;
        };

        XnMachineOpts mOpts;
        memset(&mOpts, 0, sizeof(mOpts));
        mOpts.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
        mOpts.name = "W152_TEST_MACHINE";
        mOpts.chain.nJoints = 3;
        mOpts.chain.joints[0] = makeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
        mOpts.chain.joints[1] = makeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
        mOpts.chain.joints[2] = makeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
        mOpts.chain.kin = XN_KIN_3AXIS;
        mOpts.chain.toolFrame = makeFrame();
        mOpts.chain.partFrame = makeFrame();
        mOpts.spindle.rpmMin = 100;
        mOpts.spindle.rpmMax = 10000;
        mOpts.spindle.powerKw = 15.0;
        mOpts.spindle.torqueNm = 50.0;
        mOpts.spindle.orientable = 1;
        mOpts.spindle.taper = 40;
        mOpts.atc.capacity = 20;
        mOpts.atc.nStations = 10;
        mOpts.atc.initSta = 1;
        mOpts.atc.random = 0;
        XnHandle machine = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(XnMachine_Create(fx.id, &mOpts, &machine) == XN_OK);

        XnToolOpts tOpts;
        memset(&tOpts, 0, sizeof(tOpts));
        tOpts.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
        tOpts.number = 1;
        tOpts.kind = XN_TOOL_MILL;
        tOpts.geom = XN_GEOM_FLAT;
        tOpts.dia = 10.0;
        tOpts.fluteLen = 30;
        tOpts.fluteZ = 3;
        XnHandle tool = XN_HANDLE_NULL;
        XN_REQUIRE_TRUE(XnTool_Create(fx.id, &tOpts, &tool) == XN_OK);

        /* 装夹序 = 工位号的**权威来源**（12 篇 §3.1 排序键首键）⇒ 必须能显式指定。 */
        static const char* kW152SetupNames[3] = {
            "W152_SETUP_A", "W152_SETUP_B", "W152_SETUP_C"
        };
        XnHandle setups[3] = { XN_HANDLE_NULL, XN_HANDLE_NULL, XN_HANDLE_NULL };
        XnHandle groups[3] = { XN_HANDLE_NULL, XN_HANDLE_NULL, XN_HANDLE_NULL };
        XnHandle opHandles[3] = { XN_HANDLE_NULL, XN_HANDLE_NULL, XN_HANDLE_NULL };
        for (int32_t i = 0; i < 3; ++i) {
            XnSetup sOpts;
            memset(&sOpts, 0, sizeof(sOpts));
            sOpts.machine = machine;
            sOpts.part = XN_HANDLE_NULL;
            sOpts.stock.type = XN_STOCK_BLOCK;
            sOpts.stock.frame = makeFrame();
            sOpts.stock.size = XnVec3{ 10.0, 20.0, 30.0 };
            sOpts.stock.solid = XN_HANDLE_NULL;
            sOpts.fixture.solid = XN_HANDLE_NULL;
            sOpts.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
            sOpts.fixture.clampPt = -1;
            sOpts.fixture.active = 0;
            sOpts.fixtureSetup = XN_HANDLE_NULL;
            sOpts.seq = i;                          // 装夹序 0 / 1 / 2
            sOpts.name = kW152SetupNames[i];
            XN_REQUIRE_TRUE(XnSetup_Create(fx.id, &sOpts, &setups[i]) == XN_OK);
            XN_REQUIRE_TRUE(XnGroup_Create(fx.id, setups[i], XN_HANDLE_NULL, &groups[i]) == XN_OK);
            XnOperation opOpts;
            memset(&opOpts, 0, sizeof(opOpts));
            opOpts.number = 0;                     // 建时由实现分配
            opOpts.strategy = strat;
            opOpts.tool = tool;
            opOpts.group = XN_HANDLE_NULL;         // 建时由实现确定
            opOpts.seq = 0;                        // 建时由实现分配
            opOpts.enabled = 1;
            opOpts.simulated = 0;
            opOpts.stockAllow = 0.0;
            opOpts.comment = nullptr;
            opOpts.skipReason = XN_SKIP_NONE;
            XN_REQUIRE_TRUE(XnOperation_Create(fx.id, groups[i], &opOpts, &opHandles[i]) == XN_OK);
        }

        /* 刀路三态：**有 Move** / **空刀路**（`Count == 0`）/ **空指针**。 */
        auto makeMove = [](double x, double feed) {
            XnMove m;
            memset(&m, 0, sizeof(m));
            m.structSize = static_cast<int32_t>(sizeof(XnMove));
            m.kind = XN_MOVE_FEED;
            m.tool = 1;
            m.pt = XnVec3{ x, 0.0, 0.0 };
            m.axis = XnAxis{ 0.0, 0.0, 1.0 };
            m.feed = feed;
            m.speedMode = XN_SPEED_RPM;
            m.rpm = 800.0;
            m.rpmMax = 0.0;
            m.arcPlane = XN_ARC_NONE;
            m.arcSense = XN_ARC_CCW;
            m.comp = XN_COMP_OFF;
            m.link = XN_LINK_NONE;
            return m;
        };
        XnToolpath* pathFull = nullptr;            // 2 条 Move
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathFull) == XN_OK);
        {
            const XnMove m0 = makeMove(1.0, 100.0);
            const XnMove m1 = makeMove(2.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(pathFull, &m0));
            XN_CHECK_STATUS(XnToolpath_Push(pathFull, &m1));
        }
        XnToolpath* pathEmpty = nullptr;           // `Count == 0`
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathEmpty) == XN_OK);
        XnToolpath* pathOne = nullptr;             // 1 条 Move
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &pathOne) == XN_OK);
        {
            const XnMove m0 = makeMove(3.0, 100.0);
            XN_CHECK_STATUS(XnToolpath_Push(pathOne, &m0));
        }

        auto makePair = [](XnHandle op, XnToolpath* p) {
            XnOpPathPair pr;
            memset(&pr, 0, sizeof(pr));
            pr.structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
            pr.op = op;
            pr.path = p;
            return pr;
        };

        /* 三个场景（同一批工序，不同刀路配置 ⇒ 不同缺口集）。 */
        XnOpPathPair reqOne[3] = { makePair(opHandles[0], pathFull),
                                   makePair(opHandles[1], pathEmpty),
                                   makePair(opHandles[2], pathOne) };
        XnOpPathPair reqTwo[3] = { makePair(opHandles[0], pathEmpty),
                                   makePair(opHandles[1], nullptr),
                                   makePair(opHandles[2], pathOne) };
        XnOpPathPair reqNone[3] = { makePair(opHandles[0], pathFull),
                                    makePair(opHandles[1], pathFull),
                                    makePair(opHandles[2], pathOne) };

        /* ── ① **口径与门面同源**：计划入口给出的工位号 / 第一道参与工序下标，
         *    必须与缺口记录**逐字一致**（两个入口**共用**同一份装夹归属与排序） ── */
        XnHandle planOps[3] = { opHandles[0], opHandles[1], opHandles[2] };
        XnStationPlanEntry plan[3];
        memset(plan, 0, sizeof(plan));
        int32_t nPlan = -1;
        XN_CHECK_STATUS(XnWorkflow_PlanStations(fx.id, planOps, 3, plan, 3, &nPlan));
        XN_CHECK_EQ(nPlan, 3);
        XN_CHECK_EQ(plan[0].station, 0);
        XN_CHECK_EQ(plan[1].station, 1);
        XN_CHECK_EQ(plan[2].station, 2);

        /* ── ② **缺口 = 1**（工位 1 一条 Move 都不产 ⇒ 该工位无标记） ────────── */
        XnStationGap gaps[4];
        memset(gaps, 0x5A, sizeof(gaps));
        int32_t nGap = -1;
        XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, gaps, 4, &nGap));
        XN_CHECK_EQ(nGap, 1);
        XN_CHECK_EQ(gaps[0].structSize, static_cast<long long>(sizeof(XnStationGap)));
        XN_CHECK_EQ(gaps[0].station, 1);        // **计划工位号**（**不是**标记出现序）
        XN_CHECK_EQ(gaps[0].opIndex, 1);        // 该工位**第一道参与工序**的下标
        XN_CHECK_EQ(gaps[0].pad0, 0);
        XN_CHECK_EQ(gaps[0].station, plan[1].station);   // 与**计划入口同源**
        XN_CHECK_EQ(gaps[0].opIndex, plan[1].opIndex);

        /* ── ③ **口径与写出器 / 仿真一致**：装配结果里的 `XN_LINK_STATION` **标记数**
         *    必须 == **计划工位数 − 缺口数** ⇒ 写出器按**标记出现序**取 G54 档时，
         *    "标记序"与"计划工位号"的错位**恰好**等于本入口报出的缺口 ────────── */
        XnToolpath* asmOut = nullptr;
        XN_REQUIRE_TRUE(XnToolpath_Create(arena, &asmOut) == XN_OK);
        XN_CHECK_STATUS(XnWorkflow_AssembleStations(fx.id, reqOne, 3, asmOut, arena));
        {
            int32_t nMarks = 0;
            for (int32_t i = 0; i < XnToolpath_Count(asmOut); ++i) {
                const XnMove* mv = nullptr;
                XN_REQUIRE_TRUE(XnToolpath_At(asmOut, i, &mv) == XN_OK);
                XN_REQUIRE_TRUE(mv != nullptr);
                if (mv->link == XN_LINK_STATION) {
                    ++nMarks;
                }
            }
            XN_CHECK_EQ(nMarks, 3 - nGap);      // 3 个工位 − 1 个缺口 = 2 个标记
        }

        /* ── ④ **缺口为零是合法结果**（`XN_OK` + `*n == 0` ⇒ **不是**"检查失败"） ── */
        {
            XnStationGap none[4];
            memset(none, 0x5A, sizeof(none));
            int32_t nNone = -1;
            XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqNone, 3, none, 4, &nNone));
            XN_CHECK_EQ(nNone, 0);
        }

        /* ── ⑤ **两个缺口 + 按 `station` 升序**（工位 0 空刀路、工位 1 空指针） ── */
        {
            XnStationGap two[4];
            memset(two, 0x5A, sizeof(two));
            int32_t nTwo = -1;
            XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqTwo, 3, two, 4, &nTwo));
            XN_CHECK_EQ(nTwo, 2);
            XN_CHECK_EQ(two[0].station, 0);
            XN_CHECK_EQ(two[0].opIndex, 0);
            XN_CHECK_EQ(two[1].station, 1);
            XN_CHECK_EQ(two[1].opIndex, 1);
            XN_CHECK_TRUE(two[0].station < two[1].station);   // **升序**
        }

        /* ── ⑥ **两段式**：`cap` 不足 ⇒ `XN_OVERFLOW` + `*n` 写**需求数** + `buf`
         *    **逐字节未改写**；`cap == 0`（**先问需求数**）⇒ 同一口径 ─────────── */
        {
            XnStationGap buf[4];
            memset(buf, 0x5A, sizeof(buf));
            XnStationGap ref[4];
            memset(ref, 0x5A, sizeof(ref));
            int32_t nNeed = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, buf, 0, &nNeed),
                               XN_OVERFLOW);
            XN_CHECK_EQ(nNeed, 1);                              // **需求数**（不是写入数）
            XN_CHECK_EQ(memcmp(buf, ref, sizeof(buf)), 0);      // `buf` 逐字节未改写

            /* `buf == NULL` 且 `cap == 0` ⇒ 只取需求数（与计划入口同口径）。 */
            int32_t nNeed2 = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, nullptr, 0, &nNeed2),
                               XN_OVERFLOW);
            XN_CHECK_EQ(nNeed2, 1);

            /* `cap` 恰好够 ⇒ `XN_OK` + 写入。 */
            XnStationGap buf2[1];
            memset(buf2, 0x5A, sizeof(buf2));
            int32_t nOne = -1;
            XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, buf2, 1, &nOne));
            XN_CHECK_EQ(nOne, 1);
            XN_CHECK_EQ(buf2[0].station, 1);
        }

        /* ── ⑦ **失败路径不改写调用方出参**（`XN_OVERFLOW` 除外——它必须写需求数） ── */
        {
            XnStationGap buf[4];
            memset(buf, 0x5A, sizeof(buf));
            XnStationGap ref[4];
            memset(ref, 0x5A, sizeof(ref));

            int32_t nBad = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(-1, reqOne, 3, buf, 4, &nBad),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(nBad, -1);                              // **`*n` 未被改写**
            XN_CHECK_EQ(memcmp(buf, ref, sizeof(buf)), 0);

            /* `structSize` 错配 ⇒ `XN_BAD_PARAM`（真正的版本错配 ⇒ 绝不按旧布局解释）。 */
            XnOpPathPair badSs[3] = { reqOne[0], reqOne[1], reqOne[2] };
            badSs[1].structSize = static_cast<int32_t>(sizeof(XnOpPathPair)) + 4;
            int32_t nBad2 = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(fx.id, badSs, 3, buf, 4, &nBad2),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(nBad2, -1);
            XN_CHECK_EQ(memcmp(buf, ref, sizeof(buf)), 0);

            /* **跨分区** ⇒ `XN_WRONG_PARTITION`（与"悬空"是**两种病因**）。 */
            int32_t nPart = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(fx.id + 1, reqOne, 3, buf, 4, &nPart),
                               XN_WRONG_PARTITION);
            XN_CHECK_EQ(nPart, -1);
            XN_CHECK_EQ(memcmp(buf, ref, sizeof(buf)), 0);
        }

        /* ── ⑧ **确定性**（P6）：同输入两次 ⇒ 缺口记录**逐字节相同** ──────────── */
        {
            XnStationGap d1[4];
            XnStationGap d2[4];
            memset(d1, 0x5A, sizeof(d1));
            memset(d2, 0x5A, sizeof(d2));
            int32_t n1 = -1;
            int32_t n2 = -1;
            XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, d1, 4, &n1));
            XN_CHECK_STATUS(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, d2, 4, &n2));
            XN_CHECK_EQ(n1, n2);
            XN_CHECK_EQ(memcmp(d1, d2, sizeof(d1)), 0);
        }

        /* ── ⑨ **悬空 ⇒ `XN_STALE_HANDLE` 原样传播**（与"跨分区"是**两种病因**）：
         *    删掉装夹 B ⇒ 其下的组 / 工序**不被级联删除**（孤儿仍可读）⇒ 读装夹
         *    时报悬空。⚠️ 放在**最后**（它破坏了装夹 B）。 ─────────────────── */
        {
            XN_CHECK_STATUS(XnSetup_Delete(setups[1]));
            XnStationGap buf[4];
            memset(buf, 0x5A, sizeof(buf));
            int32_t nStale = -1;
            XN_CHECK_STATUS_EQ(XnWorkflow_ReportStationGaps(fx.id, reqOne, 3, buf, 4, &nStale),
                               XN_STALE_HANDLE);
            XN_CHECK_EQ(nStale, -1);
        }
    }

    /* ── W3 ⑴：`XnTemplate_Diff` 的**无差异回归**（锁死 D-272 的空指针写） ──────
     *
     * **缺陷史**（`src/Plan/Template.cpp` rev5 的缺陷修复 / D-272）：两个模板
     *   **完全相同** ⇒ `nDiff == 0` ⇒ `items` **未分配（NULL）**；而旧写法
     *   **先取 `items[w]` 的引用再判「未变化」** ⇒ **经空指针写** ⇒ **段错误**。
     *   ⇒ 修复：「未变化」的判定**前移到任何 `items` 解引用之前**（两侧都在且
     *   值相同 ⇒ 不进差异数组 ⇒ **不碰 `items`**）。
     * **为什么既有断言没抓到**：既有那段 `XnTemplate_Diff(child, child,
     *   &badCtx, arena, &diff)` **只因 `badCtx` 的 `stockDim` 非法而提前返回
     *   `XN_BAD_PARAM`** ⇒ **压根没走到差异数组那一段** ⇒ **ctx 合法时同一
     *   调用必崩**。
     * **本段的判据**：`ctx` **合法** + **同一模板对自身** ⇒ 必须**不崩溃**
     *   （崩溃 ⇒ 进程死 ⇒ ctest 判红 ⇒ 缺陷不可回归），且 `XN_OK` /
     *   `nItems == 0` / `nSame == 解析出的项数` / `items` 为**空**。
     * **契约依据**：公共头 `include/XN/Plan/Template.h` 的 `XnDiff`（`nItems` =
     *   差异条数；`nSame` = 未变化项数；`items` = 差异数组（借用视图，随 Arena））。
     */
    {
        XnDiff* diff = nullptr;
        XN_CHECK_STATUS(XnTemplate_Diff(child, child, &ctx, arena, &diff));
        XN_REQUIRE_TRUE(diff != nullptr);
        XN_CHECK_EQ(diff->structSize, static_cast<long long>(sizeof(XnDiff)));
        /* **零差异**（同一模板对自身 ⇒ 解析结果逐项相同）。 */
        XN_CHECK_EQ(diff->nItems, 0);
        /* **未变化项数 == 解析出的项数**：解析结果覆盖策略的**每一个**参数、
         *   恰好一条记录 ⇒ 项数 = 策略参数表长度（`nParams`）。 */
        XN_CHECK_EQ(diff->nSame, nParams);
        /* **零差异 ⇒ 差异数组未被分配（空指针）⇒ 不得被解引用**。
         *   ★ 本条是缺陷的**直接观测面**：修复前此处是**经空指针写** ⇒ 段错误。
         *   （公共头只把 `items` 描述为"差异数组（借用视图）"，未规定零差异时
         *   的形态；本断言锁住实现当前给出的"**零差异 ⇒ 不分配**"形态。）*/
        XN_CHECK_TRUE(diff->items == nullptr);
    }

    /* ── W3 ⑵：`XnTemplate_Diff` 的**多键例**（改值 / 新增 / 删除 / 键序） ──────
     *
     * **契约依据**（公共头 `include/XN/Plan/Template.h` 的 `XnTemplate_Diff`
     *   与 `XnDiffItem`）：
     *   · "比较的是**解析后的有效值**（含继承），不是两边的声明列表"；
     *   · `XnDiffKind`：`XN_DIFF_ADDED`（**右侧有、左侧无**）/
     *     `XN_DIFF_REMOVED`（**左侧有、右侧无**）/ `XN_DIFF_CHANGED`
     *     （**两侧都有但值不同**）；
     *   · `XnDiffItem`：`oldV`（`ADDED` 时无意义）/ `newV`（`REMOVED` 时无意义）
     *     / `oldOrigin` / `newOrigin`（来源标识；借用视图；可空）。
     *   · 键序：规范化契约"**键序固定（按参数键名字典序）**"。
     * ★ **可观测性前提**：解析结果覆盖策略参数表的**每一个**参数 ⇒ 同一策略
     *   绑定的两个模板**键集合相同** ⇒ **`ADDED` / `REMOVED` 不可达** ⇒
     *   要覆盖"新增 / 删除"必须让两侧**绑定不同策略**（本段用 ZLevel `zl_*`
     *   与 Rest `rs_*`——两族键名前缀不同 ⇒ 键集合**互斥**）。
     */
    {
        /* ── ⑵-a **同一策略**（ZLevel）：改值 + 未变化 ⇒ `XN_DIFF_CHANGED` ──── */
        XnTemplateOpts leftOpts = BaseTemplateOpts("w3_diff_left", nullptr);
        XnHandle tplL = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &leftOpts, &tplL));
        XnOverride ovStepdown = BaseOverride(XN_OVR_VALUE, "zl_stepdown", 1.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplL, &ovStepdown));
        XnOverride ovStepover = BaseOverride(XN_OVR_VALUE, "zl_stepover", 2.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplL, &ovStepover));
        XnOverride ovCutangle = BaseOverride(XN_OVR_VALUE, "zl_cutangle", 3.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplL, &ovCutangle));

        XnTemplateOpts rightOpts = BaseTemplateOpts("w3_diff_right", nullptr);
        XnHandle tplR = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &rightOpts, &tplR));
        XnOverride ovStepdown2 = BaseOverride(XN_OVR_VALUE, "zl_stepdown", 1.5, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplR, &ovStepdown2));
        XnOverride ovCutangle2 = BaseOverride(XN_OVR_VALUE, "zl_cutangle", 3.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplR, &ovCutangle2));
        XnOverride ovRampangle = BaseOverride(XN_OVR_VALUE, "zl_rampangle", 4.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(tplR, &ovRampangle));

        XnDiff* diffSame = nullptr;
        XN_CHECK_STATUS(XnTemplate_Diff(tplL, tplR, &ctx, arena, &diffSame));
        XN_REQUIRE_TRUE(diffSame != nullptr);
        /* **三条变更**（zl_stepdown / zl_rampangle / zl_stepover）、其余未变。 */
        XN_CHECK_EQ(diffSame->nItems, 3);
        XN_CHECK_EQ(diffSame->nSame, nParams - 3);
        XN_REQUIRE_TRUE(diffSame->items != nullptr);
        /* **键序**：差异数组按参数键名**字典序**。 */
        XN_CHECK_TRUE(strcmp(diffSame->items[0].paramKey, "zl_rampangle") == 0);
        XN_CHECK_TRUE(strcmp(diffSame->items[1].paramKey, "zl_stepdown") == 0);
        XN_CHECK_TRUE(strcmp(diffSame->items[2].paramKey, "zl_stepover") == 0);
        /* 逐条：**种类 / 旧值 / 新值 / 来源标识**。 */
        XN_CHECK_EQ(static_cast<long long>(diffSame->items[0].kind),
                    static_cast<long long>(XN_DIFF_CHANGED));
        XN_CHECK_NEAR(diffSame->items[0].oldV, 5.0, 0.0,
                       "左侧未声明 ⇒ 旧值取引擎默认值（zl_rampangle 的 defVal）");
        XN_CHECK_NEAR(diffSame->items[0].newV, 4.0, 0.0, "新值取新模板的声明值");
        XN_CHECK_TRUE(diffSame->items[0].oldOrigin == nullptr);
        XN_CHECK_TRUE(diffSame->items[0].newOrigin != nullptr &&
                      strcmp(diffSame->items[0].newOrigin, "w3_diff_right") == 0);
        XN_CHECK_EQ(static_cast<long long>(diffSame->items[1].kind),
                    static_cast<long long>(XN_DIFF_CHANGED));
        XN_CHECK_NEAR(diffSame->items[1].oldV, 1.0, 0.0, "旧值取旧模板的声明值");
        XN_CHECK_NEAR(diffSame->items[1].newV, 1.5, 0.0, "新值取新模板的声明值");
        XN_CHECK_TRUE(diffSame->items[1].oldOrigin != nullptr &&
                      strcmp(diffSame->items[1].oldOrigin, "w3_diff_left") == 0);
        XN_CHECK_TRUE(diffSame->items[1].newOrigin != nullptr &&
                      strcmp(diffSame->items[1].newOrigin, "w3_diff_right") == 0);
        XN_CHECK_EQ(static_cast<long long>(diffSame->items[2].kind),
                    static_cast<long long>(XN_DIFF_CHANGED));
        XN_CHECK_NEAR(diffSame->items[2].oldV, 2.0, 0.0, "旧值取旧模板的声明值");
        XN_CHECK_NEAR(diffSame->items[2].newV, 0.0, 0.0,
                      "右侧未声明 ⇒ 新值取引擎默认值（zl_stepover 的 defVal）");
        XN_CHECK_TRUE(diffSame->items[2].oldOrigin != nullptr &&
                      strcmp(diffSame->items[2].oldOrigin, "w3_diff_left") == 0);
        XN_CHECK_TRUE(diffSame->items[2].newOrigin == nullptr);

        /* ── ⑵-b **两侧绑定不同策略**（键集合互斥）⇒ 新增 / 删除 可达 ────── */
        XnHandle stratRest = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_REST, &stratRest));
        const XnParamDesc* restParams = nullptr;
        int32_t nRestParams = 0;
        int32_t restOptsSize = 0;
        XN_CHECK_STATUS(XnStrategy_AskParams(stratRest, &restParams, &nRestParams,
                                             &restOptsSize));
        XN_CHECK_TRUE(nRestParams > 0);

        XnTemplateOpts restTplOpts = BaseTemplateOpts("w3_diff_rest", nullptr);
        restTplOpts.stratKey = XN_STRAT_KEY_REST;
        XnHandle tplRest = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &restTplOpts, &tplRest));

        /* 两侧策略参数表的**键名互斥**（`zl_*` vs `rs_*`）⇒ 断言的前提。 */
        {
            int32_t overlap = 0;
            for (int32_t i = 0; i < nParams; ++i) {
                for (int32_t j = 0; j < nRestParams; ++j) {
                    if (params[i].name != nullptr && restParams[j].name != nullptr &&
                        strcmp(params[i].name, restParams[j].name) == 0) {
                        ++overlap;
                    }
                }
            }
            XN_CHECK_EQ(overlap, 0);
        }

        /* **期望键序**：两侧**全部**键名合并后按**字典序**排序
         *   （公共头规范化契约："键序固定（按参数键名字典序）"）。*/
        const char* expectKeys[64];
        int32_t nExpect = 0;
        for (int32_t i = 0; i < nParams; ++i) {
            expectKeys[nExpect] = params[i].name;
            ++nExpect;
        }
        for (int32_t i = 0; i < nRestParams; ++i) {
            expectKeys[nExpect] = restParams[i].name;
            ++nExpect;
        }
        for (int32_t i = 1; i < nExpect; ++i) {
            const char* cur = expectKeys[i];
            int32_t j = i - 1;
            while (j >= 0 && strcmp(expectKeys[j], cur) > 0) {
                expectKeys[j + 1] = expectKeys[j];
                --j;
            }
            expectKeys[j + 1] = cur;
        }

        /* 模板的**生效值**（声明优先；否则取策略参数表的引擎默认值）。 */
        auto resolvedValue = [&](XnHandle tpl, const char* paramKey,
                                 const XnParamDesc* table, int32_t nTable) -> double {
            XnTemplate view;
            memset(&view, 0, sizeof(view));
            view.structSize = static_cast<int32_t>(sizeof(XnTemplate));
            if (XnTemplate_Ask(tpl, &view) != XN_OK) {
                return 0.0;
            }
            for (int32_t i = 0; i < view.nOverrides; ++i) {
                if (view.overrides[i].paramKey != nullptr &&
                    strcmp(view.overrides[i].paramKey, paramKey) == 0) {
                    return view.overrides[i].v;
                }
            }
            for (int32_t i = 0; i < nTable; ++i) {
                if (table[i].name != nullptr && strcmp(table[i].name, paramKey) == 0) {
                    return table[i].defVal;
                }
            }
            return 0.0;
        };

        XnDiff* diffCross = nullptr;
        XN_CHECK_STATUS(XnTemplate_Diff(tplL, tplRest, &ctx, arena, &diffCross));
        XN_REQUIRE_TRUE(diffCross != nullptr);
        XN_CHECK_EQ(diffCross->nItems, nExpect);
        XN_CHECK_EQ(diffCross->nSame, 0);      // 键集合互斥 ⇒ **没有未变化项**
        XN_REQUIRE_TRUE(diffCross->items != nullptr);
        for (int32_t i = 0; i < nExpect; ++i) {
            const char* keyI = diffCross->items[i].paramKey;
            XN_REQUIRE_TRUE(keyI != nullptr);
            /* **键序**：与"全部键名按字典序排序"的期望**逐位一致**。 */
            XN_CHECK_TRUE(strcmp(keyI, expectKeys[i]) == 0);
            /* **种类**：键在左侧 ⇒ `REMOVED`；键在右侧 ⇒ `ADDED`（互斥 ⇒ 必居其一）。 */
            bool inLeft = false;
            bool inRight = false;
            for (int32_t j = 0; j < nParams; ++j) {
                if (params[j].name != nullptr && strcmp(params[j].name, keyI) == 0) {
                    inLeft = true;
                }
            }
            for (int32_t j = 0; j < nRestParams; ++j) {
                if (restParams[j].name != nullptr &&
                    strcmp(restParams[j].name, keyI) == 0) {
                    inRight = true;
                }
            }
            if (inLeft) {
                XN_CHECK_EQ(static_cast<long long>(diffCross->items[i].kind),
                            static_cast<long long>(XN_DIFF_REMOVED));
                /* `REMOVED` ⇒ **旧值有意义**（左侧生效值）、**新值无意义**（0）。 */
                XN_CHECK_NEAR(diffCross->items[i].oldV,
                              resolvedValue(tplL, keyI, params, nParams), 0.0,
                              "REMOVED 项的旧值 = 左侧的生效值");
                XN_CHECK_NEAR(diffCross->items[i].newV, 0.0, 0.0,
                              "REMOVED 项的新值无意义（公共头原文）");
            } else if (inRight) {
                XN_CHECK_EQ(static_cast<long long>(diffCross->items[i].kind),
                            static_cast<long long>(XN_DIFF_ADDED));
                /* `ADDED` ⇒ **新值有意义**（右侧生效值）、**旧值无意义**（0）。 */
                XN_CHECK_NEAR(diffCross->items[i].newV,
                              resolvedValue(tplRest, keyI, restParams, nRestParams), 0.0,
                              "ADDED 项的新值 = 右侧的生效值");
                XN_CHECK_NEAR(diffCross->items[i].oldV, 0.0, 0.0,
                              "ADDED 项的旧值无意义（公共头原文）");
            }
        }
        /* **来源标识**：被删项的旧来源 = 左侧模板键；新增项的新来源 = 右侧模板键
         *   （右侧模板未声明任何键 ⇒ 新来源为空 ⇒ 与"未声明"可区分）。 */
        {
            int32_t nRemoved = 0;
            int32_t nAdded = 0;
            for (int32_t i = 0; i < diffCross->nItems; ++i) {
                if (diffCross->items[i].kind == XN_DIFF_REMOVED) {
                    ++nRemoved;
                    if (diffCross->items[i].oldOrigin != nullptr) {
                        XN_CHECK_TRUE(strcmp(diffCross->items[i].oldOrigin,
                                             "w3_diff_left") == 0);
                    }
                } else if (diffCross->items[i].kind == XN_DIFF_ADDED) {
                    ++nAdded;
                    XN_CHECK_TRUE(diffCross->items[i].newOrigin == nullptr);
                }
            }
            XN_CHECK_EQ(nRemoved, nParams);
            XN_CHECK_EQ(nAdded, nRestParams);
        }
    }

    /* ── W3 ⑶：`XnTemplate_Serialize` 的 **`XN_SERMODE_RESOLVED` 成功例** ──────
     *
     * **为什么补**：既有断言只覆盖 `XN_SERMODE_OWN` 的成功路径（与 `OWN` 的失败
     *   路径）⇒ **解析模式（`RESOLVED`）的成功路径全仓零覆盖**——而它恰好是
     *   **栈帧收敛波**改过的那条路径（`XnTemplate_Serialize` 删掉了键名副本表
     *   `keys[512]`，改为**现取** `recs[idx].paramKey`）⇒ **键序 / 落字顺序
     *   必须逐位不变**。
     * **契约依据**（公共头 `include/XN/Plan/Template.h` 的 `XnTemplate_Serialize`）：
     *   · "**规范化是契约的一部分**：键序固定（按参数键名字典序）、浮点定点 6 位
     *     小数、负零归一为 `0.000000`、**无时间戳**、无绝对路径、无机器标识"；
     *   · "文本形如 `xn-template/1` 抬头 + 键/版本/父键/策略行 + 每参数一行；
     *     行尾一律 `\n`，文本以 `\0` 结尾但 `len` 不含它"；
     *   · `mode` 为 `XN_SERMODE_RESOLVED` ⇒ 序列化**解析后的有效值**
     *     （**含继承与来源标识**）。
     */
    {
        /* 父模板声明一个键、子模板声明另一个键 ⇒ 解析结果**含继承**且
         *   **来源标识可分**（父键 / 子键）。 */
        XnTemplateOpts serParentOpts = BaseTemplateOpts("w3_ser_parent", nullptr);
        XnHandle serParent = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &serParentOpts, &serParent));
        XnOverride serParentOv = BaseOverride(XN_OVR_VALUE, "zl_cutangle", 3.0, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(serParent, &serParentOv));

        XnTemplateOpts serChildOpts = BaseTemplateOpts("w3_ser_child", "w3_ser_parent");
        XnHandle serChild = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnTemplate_Create(fx.id, &serChildOpts, &serChild));
        XnOverride serChildOv = BaseOverride(XN_OVR_VALUE, "zl_stepdown", 1.5, 0.0);
        XN_CHECK_STATUS(XnTemplate_SetOverride(serChild, &serChildOv));

        char* text = nullptr;
        int32_t len = 0;
        XN_CHECK_STATUS(XnTemplate_Serialize(serChild, XN_SERMODE_RESOLVED, &ctx, arena,
                                             &text, &len));
        XN_REQUIRE_TRUE(text != nullptr);
        XN_CHECK_TRUE(len > 0);
        /* 文本以 `\0` 结尾，但 `len` **不含**它（公共头 `@note` 原文）。 */
        XN_CHECK_EQ(text[len], '\0');
        /* **抬头**：版本行 / 键行 / 父键行 / 策略行 / 模式行。 */
        XN_CHECK_TRUE(strstr(text, "xn-template/1\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "key: w3_ser_child\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "version: 1.0.0\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "parent: w3_ser_parent\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "strategy: rough_zlevel@1\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "mode: resolved\n") != nullptr);
        /* **每参数一行**：`param: <键> = <定点 6 位>[ <单位>][ src=…][ origin=…]`。 */
        XN_CHECK_TRUE(strstr(text, "param: zl_cutangle = 3.000000 deg src=template "
                                   "origin=w3_ser_parent\n") != nullptr);
        XN_CHECK_TRUE(strstr(text, "param: zl_stepdown = 1.500000 mm src=template "
                                   "origin=w3_ser_child\n") != nullptr);
        /* **未声明的参数** ⇒ `src=default`、**无** `origin=`（"未声明"与
         *   "显式声明了默认值"**可区分** ⇒ 公共头不变量的直接观测面）。 */
        XN_CHECK_TRUE(strstr(text, "param: zl_stepover = 0.000000 mm src=default\n")
                      != nullptr);
        /* **键序固定**（按参数键名字典序）⇒ 逐条 `param:` 行的键名**严格递增**。 */
        {
            char prevKey[64];
            memset(prevKey, 0, sizeof(prevKey));
            bool havePrev = false;
            int32_t nLines = 0;
            const char* p = text;
            while ((p = strstr(p, "param: ")) != nullptr) {
                const char* k0 = p + 7;
                const char* k1 = strchr(k0, ' ');
                XN_REQUIRE_TRUE(k1 != nullptr);
                const size_t klen = static_cast<size_t>(k1 - k0);
                XN_REQUIRE_TRUE(klen < sizeof(prevKey));
                char curKey[64];
                memset(curKey, 0, sizeof(curKey));
                memcpy(curKey, k0, klen);
                if (havePrev) {
                    XN_CHECK_TRUE(strcmp(prevKey, curKey) < 0);   // **严格递增**
                }
                memcpy(prevKey, curKey, sizeof(prevKey));
                havePrev = true;
                ++nLines;
                p = k1;
            }
            XN_CHECK_EQ(nLines, nParams);       // **每个参数恰好一行**
        }
        /* **确定性**（P6）：同一语义两次序列化 ⇒ 文本**逐字节相同**。 */
        {
            char* text2 = nullptr;
            int32_t len2 = 0;
            XN_CHECK_STATUS(XnTemplate_Serialize(serChild, XN_SERMODE_RESOLVED, &ctx,
                                                 arena, &text2, &len2));
            XN_REQUIRE_TRUE(text2 != nullptr);
            XN_CHECK_EQ(len2, len);
            XN_CHECK_EQ(memcmp(text, text2, static_cast<size_t>(len)), 0);
        }
        /* **模式可分**：`OWN` 只写本层声明（**不带** `src=` / `origin=`）。 */
        {
            char* ownText = nullptr;
            int32_t ownLen = 0;
            XN_CHECK_STATUS(XnTemplate_Serialize(serChild, XN_SERMODE_OWN, &ctx, arena,
                                                 &ownText, &ownLen));
            XN_REQUIRE_TRUE(ownText != nullptr);
            XN_CHECK_TRUE(strstr(ownText, "mode: own\n") != nullptr);
            XN_CHECK_TRUE(strstr(ownText, " src=") == nullptr);
            XN_CHECK_TRUE(strstr(ownText, " origin=") == nullptr);
        }
        /* **负零归一为 `0.000000`**（规范化契约明列的一条）。 */
        {
            XnTemplateOpts negOpts = BaseTemplateOpts("w3_ser_negzero", nullptr);
            XnHandle negTpl = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnTemplate_Create(fx.id, &negOpts, &negTpl));
            XnOverride negOv = BaseOverride(XN_OVR_VALUE, "zl_cutangle", -0.0, 0.0);
            XN_CHECK_STATUS(XnTemplate_SetOverride(negTpl, &negOv));
            char* negText = nullptr;
            int32_t negLen = 0;
            XN_CHECK_STATUS(XnTemplate_Serialize(negTpl, XN_SERMODE_RESOLVED, &ctx,
                                                 arena, &negText, &negLen));
            XN_REQUIRE_TRUE(negText != nullptr);
            XN_CHECK_TRUE(strstr(negText, "-0.000000") == nullptr);
            XN_CHECK_TRUE(strstr(negText, "param: zl_cutangle = 0.000000 deg src=template "
                                         "origin=w3_ser_negzero\n") != nullptr);
        }
    }

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
}
