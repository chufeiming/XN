/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Template.cpp
 *  模块:   plan（L11 工艺规划） / template（工艺模板）
 *  职责:   工艺模板注册表、继承链扁平化、变量引用、规范化序列化与模板 diff
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **模板注册表归本层（D-22）**：L6 策略层只提供**策略描述符**（键 + 参数表
 *      + 族），本层负责把它们**组合成可复用的工艺模板**。注册表是**引擎级共享
 *      的静态表**，与策略注册表同构——模板键的全局唯一性是跨零件复用的前提，
 *      按分区隔离会让"同一套模板跑不同机台"必须复制三份。
 *
 *      **同名不覆盖**：同一 (键, 版本) 已存在即创建失败，绝不替换。静默覆盖会让
 *      已存档的工艺文件指向另一个模板，而这种错误在工件上表现为"参数莫名变了"。
 *
 *      **只存差异 + 显式来源标记**（12 篇 §2.2）：模板记录里只有本层显式声明的
 *      那些项；解析时按父链深度优先**扁平化一次**，得到"根 → … → 本层"的覆盖序。
 *      扁平化之所以必要，是因为"未声明"与"显式声明了默认值"**必须可区分**——
 *      前者由 XN_OVR_NONE 表示（其 src 为 XN_PSRC_DEFAULT），后者由
 *      XN_PSRC_TEMPLATE 区分。变型审阅要能回答"这一项是继承来的，还是这一层
 *      恰好也写了默认值"。
 *
 *      **解析结果覆盖策略的每一个参数，恰好一条记录**：未被任何层声明的参数以
 *      XN_OVR_NONE 出现。**区间约束不产生值**：区间只约束——最终生效值落在累积
 *      区间外返回 XN_PLAN_FAULT（区间冲突），落在区间内则沿用继承值。
 *
 *      **继承链累积区间约束（rev2，负责人裁决 D-43）**：区间约束在继承链上
 *      **逐层累积、取交集**——父层 [1.0, 2.0] 与子层 [1.5, 3.0] ⇒ 累积约束
 *      [1.5, 2.0]；交集为空 ⇒ 解析报错。累积约束**不产生值**，但**必须可见**：
 *      解析结果里 `constrained != 0` 且 `cLo` / `cHi` 给出该区间。它与 `v` / `hi`
 *      **语义正交**（前者 = "最终值受什么约束"，后者 = "这一条声明了什么值"）。
 *      典型场景：父模板写"切深 ∈ [1.0, 2.0]"（稳健约束），子模板写"切深 = 1.5"
 *      ⇒ 生效值是单值 1.5，而**区间约束仍在**——缺了它，父层的稳健意图在解析后
 *      **静默消失**。
 *      **校验时机**：累积区间在**整条链走完、最终生效值确定之后**统一校验——
 *      中途的"继承值"尚未终局，拿它判冲突会误伤（父层区间 + 子层单值正是
 *      终局才合法的组合）。越界 ⇒ **报错，绝不钳位/裁剪**（12 篇 §4 第 3 条：
 *      钳位会让使用者以为参数已被合理化）。
 *
 *      **规范化序列化是契约的一部分**（12 篇 §2.3）：键序固定（参数键名字典序）、
 *      浮点定点 6 位小数、负零归一为 0.000000、**无时间戳**、无绝对路径、
 *      无机器标识 ⇒ 同一语义的模板序列化结果**逐字节相同**，外部 diff 工具
 *      才能 diff 出"真正的工艺变更"。本实现**不用 printf 系格式化浮点**
 *      （受 locale 影响 ⇒ 不确定），改用自实现的定点格式化器。
 *
 *      **模板版本独立于内核版本**（12 篇 §2.4）：模板只依赖参数键的**名字与
 *      单位**，不依赖任何结构体布局——本文件因此**不引用任何 offset**。
 *
 *      **不做什么**：本层不替工艺人员决定"用哪个模板、参数填多少"（12 篇 §7）
 *      ——继承 / 覆盖 / 校验是机制，决策在上层。
 *
 *      **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类，全文见函数内注释）。
 *      ✅ **门禁清单管不到的路径已补齐**（rev2，2026-10-20，W57）：`XnWorkflow_Evaluate`
 *      （`src/Plan/Workflow.cpp`）同样吃 `XnResolveCtx` ⇒ 该路径的 `stockDim`
 *      有限性由**该入口自身**的守卫覆盖（`src/Plan/Workflow.cpp` rev3：判
 *      `!isfinite(ctx->stockDim)` ⇒ `XN_BAD_PARAM`，置于任何落笔之前）⇒ 原
 *      "**非本组路权 ⇒ 本组管不到 ⇒ 待裁**"的登记**已关闭**（W57 已获授权扩路权）。
 *
 *      **`XnParamDesc` 的三个 double（门禁盲区 B 类，D-136 / W102）**：该结构体的
 *      浮点**只经指针间接到达**（宿主只暴露指针 ⇒ 门禁**枚举不到**逐字段键 ⇒ 归
 *      **盲区 B**）⇒ 本文件是它**唯一**的读点面。两个字段各有一个活读点：
 *      ① **`defVal`**（引擎默认值）在本文件的 `XnTemplate_Resolve` 被物化进
 *         工艺参数集；② **`minVal` / `maxVal`**（取值域）是 `src/Plan/Batch.cpp`
 *         的**越界判据**的两端（判据本身在 Batch 层，读表在本文件）。
 *      ⚠️ **登记时的守卫不足以支配读点**：`XnStrategy_Register` 已拒非有限参数表
 *      （`src/Strategy/Strategy.cpp:507`），但 `XnStrategyDesc.params` 是**宿主
 *      自有的借用视图**（`Strategy.h` 的 rev2 注记只要求"活得比注册表久"，**不要求
 *      "不被改写"**）⇒ 登记后宿主改写该表 ⇒ 登记期守卫**不再支配**读点（实测：
 *      登记后把 `defVal` 改成 NaN ⇒ `XnTemplate_Resolve` 仍返回 `XN_OK` 且解析结果
 *      里落地的是 NaN；把 `minVal`/`maxVal` 改成 NaN ⇒ 批处理越界判据整个被架空，
 *      越界值 999.0 被**静默接受**）。
 *      ⇒ 本批在**读点**补**新增覆盖**守卫（**只判非有限** ⇒ `XN_BAD_PARAM`，
 *      **不夹值、不换缺省**，置于**任何分配与任何落笔之前** ⇒ 失败时出参逐字节
 *      未改写）：`defVal` 守卫在 `XnTemplate_Resolve`（**只判 `defVal`**）；`minVal` /
 *      `maxVal` 守卫在本文件**唯一的参数表外借点** `XnTemplate_AskParams`
 *      （**只判 `minVal` / `maxVal`**）——判据就地判的**精确**位置是
 *      `src/Plan/Batch.cpp:819`，该文件本波**有他组在途改动** ⇒ 本组**不碰**，
 *      已**登记交负责人处置**（本文件的上游守卫作**纵深防御**）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **模板键的唯一性粒度**：冻结头 `Template.h` 的 Create 写"模板键已被
 *         占用"，而 Find 写"版本不匹配"与"取该键的最新版本"——两者只有在
 *         **同一键可存在多个版本**时才自洽。故本实现按 **(键, 版本) 二元组**
 *         判重：同键同版本 ⇒ XN_PLAN_FAULT；同键不同版本 ⇒ 允许（那正是
 *         "模板版本独立演进"的意义）。待裁：若裁决要求"同键只许一个版本"，
 *         改判重条件即可，Find 的版本分支随之退化为恒等匹配。
 *      ② **父链按"键"而非"(键, 版本)"链接**：`XnTemplateOpts.parentKey` 只有键。
 *         本实现按**该键的最新版本**解析父模板（与 Find 传空版本同规则），
 *         并做**成环检测**（父链上出现重复键 ⇒ XN_PLAN_FAULT）。待裁：若要求
 *         父链精确定版本，`XnTemplateOpts` 需**追加**父版本字段（不得插入）。
 *      ③ **策略参数布局版本不参与裁决**：`XnTemplateOpts.stratVersion` 只登记。
 *         冻结头 `Template.h` 的 AskParams 明写"策略改版新增参数不会让旧模板
 *         失效"，而 `Strategy.h` 又要求"布局变更必须递增 version"——两者相加
 *         会让"模板绑定的策略版本 ≠ 当前登记版本"成为常态。故本实现**不因
 *         版本不等而失败**（只登记、不裁决），以免与"新增参数不使旧模板失效"
 *         这条硬约束打架。待裁：若要求强校验，须先在 `Template.h` 追加一个
 *         "版本不匹配"的专属失败分类。
 *      ④ **区间约束在解析结果中不可见**（**rev2 已关闭**，负责人裁决 D-43）：
 *         现象——`XnOverride` 的 v / hi 在区间形式下承载的是**上下界**而非有效值，
 *         故解析结果里"被区间约束过的参数"只能保留其继承值与来源标记。裁决——
 *         `XnOverride` **末尾追加** `constrained` / `cLo` / `cHi`（不插入），承载
 *         **继承链累积下来的校验区间**（与 v / hi 语义正交，不可合并）⇒ 本实现
 *         据此逐层累积（取交集）、终局校验并回填该三字段。
 *      ④' **累积约束未进入规范化文本 / diff**（**待裁**，D-43 的连带缺口）：
 *         现象——`XnTemplate_Serialize` 的文本格式 `xn-template/1` 是**冻结的
 *         契约**（"规范化是契约的一部分"，12 篇 §2.3），本实现**不改**它；
 *         `XnTemplate_Diff` 的 `XnDiffItem` 亦无承载约束的字段；diff 合并表的条数
 *         上限是 `kTmplMaxSort`（512）。后果——累积区间在**API 面**
 *         （`XnTemplate_Resolve` 的 `XnParamSet`）可见，但在**文本面**与**diff 面**
 *         不可见。待裁：若要求文本/diff 也可见，须由负责人裁定文本格式版本
 *         （`xn-template/2`）与 `XnDiffItem` 的追加字段。
 *      ⑤ **失败分类无承载通道**：`XnPlanFault` 是本段的结构化失败分类，但
 *         冻结头的入口只返回 `XnStatus`，没有出参可承载该分类。本实现按契约
 *         返回 XN_PLAN_FAULT，并在实现内保留分类判定（供宿主按阶段区分）。
 *         待裁：是否把 `XnPlanFault` 作为出参追加到各入口。
 *      ⑥ **XK 几何未接入**：本层**不依赖**几何——模板的增删查、参数表读取与
 *         diff、变量引用标记全部是纯簿记，故**无诚实桩**：本文件不返回
 *         XN_NOT_IMPLEMENTED。真正需要几何的是"刀轨实体重算"，那属 L6/L7。
 *      ⑦ **`XnTemplate_AskParams` 的 `@retval` 未列"参数表边界非有限"**（W102 新增）：
 *         现象——冻结头 `Template.h:430` 写 `XN_BAD_PARAM` 只指"空指针"，而本实现
 *         新增了另一条 `XN_BAD_PARAM` 触发条件（`minVal` / `maxVal` 非有限 ⇒ 坏表
 *         不外借）。**错误码未新增**（仍是 `XN_BAD_PARAM`），**触发条件新增** ⇒
 *         处置：在实现内**如实登记**并在本文件外借点之前拒掉坏表；冻结头**不可改**
 *         ⇒ **待裁**：请负责人把 `Template.h` 的 `@retval` 细化为"空指针**或参数表
 *         的 `minVal` / `maxVal` 非有限**"（纯注释，零 ABI）。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、core/status、strategy/strategy、plan/template
 *  导出:   XnTemplate_Create、XnTemplate_Ask、XnTemplate_Delete、
 *          XnTemplate_SetOverride、XnTemplate_Resolve、XnTemplate_Serialize、
 *          XnTemplate_Diff、XnTemplate_Find、XnTemplate_AskParams
 *          （层内协作符号 XnPlan_CondHolds 供 Workflow 复用条件语义，
 *            **不在公共头**——公共头是冻结的 ABI 面）
 *  不变量: 模板实体只存仅差异（未声明的参数不出现在模板记录里）；解析结果中
 *          每个策略参数恰好一条记录，未声明者为 XN_OVR_NONE；序列化对同一语义
 *          的模板逐字节相同（键序固定、精度固定、无时间戳）；覆盖链按父链深度
 *          优先扁平化一次；失败路径不改写调用方出参
 *  线程:   ctx-confined（注册表在引擎初始化期写、运行期只读；无锁）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev8  **栈帧收敛**（全仓 ≥4 KiB 栈帧治理）：两个公共入口的
 *                    栈工作区瘦身 ⇒ **输出逐位不变**（键序 / 落字顺序 / 匹配语义
 *                    全部照旧），公共头**零改动**：
 *                    ① `XnTemplate_Serialize`：键名副本表（512 × 8 B = 4 KiB）改为
 *                       **现取**（`recs[idx].paramKey`，同一批字符串、同一比较器），
 *                       下标表 `int32` → `uint16`（表长上限 512 ⇒ 下标必在
 *                       `0..511`）⇒ 栈帧 6368 → 1232 B（-O2）。
 *                    ② `XnTemplate_Diff`：合并表由「{键指针, ia, ib} × 512」
 *                       （8 KiB）改为**两张平行表**（槽位排序置换 `uint16` + 每槽位
 *                       的**右侧下标** `int32`）；**左侧下标派生**（槽位号 < 左侧
 *                       表长 ⇒ 就是槽位号）⇒ 栈帧 8368 → 3280 B（-O2）。
 *                       ★ **右侧下标必须留 32 位**：右侧表长 = 策略参数表长度
 *                       （**宿主给定，无上限**），同一键在右侧重复出现时原实现让
 *                       **最后一个**匹配项胜出 ⇒ 窄化会改取值 ⇒ **不可窄化**。
 *                       ★ **槽位数仍是 512**（合并项数超 512 ⇒ `XN_OVERFLOW`，
 *                       **对外可观测** ⇒ 阈值不可动 ⇒ 3 KiB 是"零分配"路线下的
 *                       **下限**。
 *      2026-10-20  rev7  W102：**`XnParamDesc` 盲区 B 的读点守卫**（D-94 第三类 /
 *                    D-136 / D-98）：`defVal` 的读点（`XnTemplate_Resolve` 物化引擎
 *                    默认值）补**只判非有限**的守卫 ⇒ 非有限 `XN_BAD_PARAM`（不夹值、
 *                    不换缺省），置于**任何分配与任何落笔之前** ⇒ 失败时出参逐字节
 *                    未改写；`minVal` / `maxVal` 的读点（`src/Plan/Batch.cpp:819` 的
 *                    越界判据）在本文件**唯一的外借点** `XnTemplate_AskParams` 补
 *                    **上游守卫**（该 Batch 文件有他组在途改动 ⇒ **不碰**，精确
 *                    位置已**登记交负责人**）。**只判各读点真正用到的字段** ⇒
 *                    "不读 ⇒ 不判"（`defVal` 有限而边界 NaN ⇒ 模板解析**不拒**）。
 *                    合法路径**逐位不变**；零 ABI（公共头只加注释）。
 *      2026-10-20  rev6  W92：订正文件头**已过期**的登记——"`XnWorkflow_Evaluate`
 *                    路径的 `stockDim` 有限性本组管不到 ⇒ 待裁"**已于 W57 关闭**
 *                    （该入口自身有守卫：`src/Plan/Workflow.cpp` rev3）⇒ 原
 *                    "待裁"登记作废。**纯注释，零 ABI，判据与错误码未动**。
 *      2026-10-20  rev5  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`ov->kind` /
 *                      `ov->cond.dim` / `ov->cond.cmp` 与序列化 `mode` 按位取值再判，
 *                      按值枚举形参改 const 引用；错误码不动（D-102 ①）。零 ABI。
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：模板注册表 / 继承链 / 规范化序列化 / 模板 diff）
 *      2026-10-20  rev2  继承链累积区间约束（负责人裁决 D-43）：逐层累积取交集、终局
 *                      校验（不钳位）、回填 constrained / cLo / cHi；关闭文件头缺口 ④
 *      2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94）⇒ `XN_BAD_PARAM`。
 *      2026-10-20  rev4  删死常量 `kTmplMergeMax`（`kTmplMaxSort` 同值重复定义，clang 构型暴露）——零行为变更。
 *============================================================================*/

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Plan/Template.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnCondDim'`）。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

namespace {

// ── 容量常量（固定容量 ⇒ 运行期零分配 ⇒ 零异常的前提之一）────────────────────
constexpr int32_t kTmplMaxEntries   = 64;    ///< 模板注册表槽位数
constexpr int32_t kTmplMaxOverrides = 24;    ///< 单模板覆盖条数上限
constexpr int32_t kTmplKeyMax       = 64;    ///< 模板键长度上限（ASCII，<= 64）
constexpr int32_t kTmplStratKeyMax  = 48;    ///< 策略键长度上限（ASCII，<= 48）
constexpr int32_t kTmplParamKeyMax  = 32;    ///< 参数键长度上限（ASCII，<= 32）
constexpr int32_t kTmplVarNameMax   = 32;    ///< 变量名长度上限（ASCII，<= 32）
constexpr int32_t kTmplUnitMax      = 16;    ///< 单位串长度上限
constexpr int32_t kTmplChainMax     = 32;    ///< 父链最大深度

/// 字符串缓冲尺寸（含结尾 `\0`）。
constexpr size_t kTmplKeyBuf   = static_cast<size_t>(kTmplKeyMax) + 1u;
constexpr size_t kTmplStratBuf = static_cast<size_t>(kTmplStratKeyMax) + 1u;
constexpr size_t kTmplParamBuf = static_cast<size_t>(kTmplParamKeyMax) + 1u;
constexpr size_t kTmplVarBuf   = static_cast<size_t>(kTmplVarNameMax) + 1u;
constexpr size_t kTmplUnitBuf  = static_cast<size_t>(kTmplUnitMax) + 1u;

/// 覆盖记录的**自有字符串**（记录本身用 `const char*` 借用视图，故须另存实体）。
struct XnTmplStr {
    char paramKey[kTmplParamBuf];  ///< 参数键名副本
    char unit[kTmplUnitBuf];       ///< 单位副本
    char origin[kTmplKeyBuf];      ///< 来源标识副本（模板键）
    char varName[kTmplVarBuf];     ///< 变量名副本（空 = 非变量引用）
};

/// 模板注册表槽位（引擎级共享；索引升序遍历 ⇒ 确定性）。
struct XnTmplSlot {
    char        key[kTmplKeyBuf];      ///< 模板键
    char        parentKey[kTmplKeyBuf];///< 父模板键（空 = 根模板）
    char        stratKey[kTmplStratBuf];///< 绑定的策略键
    XnSemVer    version;               ///< 模板版本
    uint32_t    stratVersion;          ///< 绑定的策略参数布局版本（登记用）
    int32_t     nOverrides;            ///< 覆盖条数（仅差异）
    XnOverride  ovs[kTmplMaxOverrides];///< 覆盖记录（字符串字段指向 strs）
    XnTmplStr   strs[kTmplMaxOverrides];///< 覆盖记录的自有字符串
    XnHandle    handle;                ///< 对外句柄
    int32_t     gen;                   ///< 世代号（槽位复用时递增）
    int32_t     used;                  ///< 非 0 = 槽位已占用
};

XnTmplSlot s_slots[kTmplMaxEntries];  ///< 注册表（索引升序遍历）
int32_t    s_slotCount = 0;           ///< 已占用槽位数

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

// ── 版本比较（语义化版本：主 > 次 > 修订）────────────────────────────────────
int32_t sVerCmp(const XnSemVer& a, const XnSemVer& b)
{
    if (a.major != b.major) {
        return (a.major < b.major) ? -1 : 1;
    }
    if (a.minor != b.minor) {
        return (a.minor < b.minor) ? -1 : 1;
    }
    if (a.patch != b.patch) {
        return (a.patch < b.patch) ? -1 : 1;
    }
    return 0;
}

// ── 注册表查找（线性扫描，索引升序 ⇒ 与哈希表迭代序无关）────────────────────
/// 按 (键, 版本) 精确查找；`ver` 为空时取该键的**最新**版本。
int32_t sFindSlot(const char* key, const XnSemVer* ver)
{
    int32_t best = -1;
    for (int32_t i = 0; i < s_slotCount; ++i) {
        const XnTmplSlot& s = s_slots[i];
        if (s.used == 0 || strcmp(s.key, key) != 0) {
            continue;
        }
        if (ver != nullptr) {
            if (sVerCmp(s.version, *ver) == 0) {
                return i;
            }
            continue;
        }
        if (best < 0 || sVerCmp(s.version, s_slots[best].version) > 0) {
            best = i;                      // 版本更大者胜；同版本取先登记者
        }
    }
    return best;
}

/// 句柄反查（分区 + 槽位 + 世代三重比对 ⇒ 悬空句柄可判）。
int32_t sFindByHandle(XnHandle h)
{
    if (XnHandle_Valid(h) == 0) {
        return -1;
    }
    const int64_t slot = XN_HANDLE_SLOT(h);
    if (slot < 0 || slot >= static_cast<int64_t>(s_slotCount)) {
        return -1;
    }
    const XnTmplSlot& s = s_slots[slot];
    if (s.used == 0 || s.handle != h) {
        return -1;                          // 世代或分区不符 ⇒ 句柄已悬空
    }
    return static_cast<int32_t>(slot);
}

/// 分配槽位（优先复用已释放槽位；世代号随之递增 ⇒ 旧句柄不可命中）。
int32_t sAllocSlot(void)
{
    for (int32_t i = 0; i < s_slotCount; ++i) {
        if (s_slots[i].used == 0) {
            return i;
        }
    }
    if (s_slotCount >= kTmplMaxEntries) {
        return -1;
    }
    const int32_t idx = s_slotCount;
    s_slotCount = idx + 1;
    return idx;
}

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

// ── 文本构建器（data 为空时只计数，不写）───────────────────────────────────
struct XnTextBuf {
    char*   data;   ///< 目标缓冲（空 = 只计数）
    int32_t cap;    ///< 容量（字节）
    int32_t len;    ///< 已用长度
};

/// 追加字符串（返回 false = 容量不足）。
bool sTextPut(XnTextBuf& b, const char* s)
{
    if (s == nullptr) {
        return true;
    }
    int32_t i = 0;
    for (; s[i] != '\0'; ++i) {
        if (b.data != nullptr) {
            if (b.len + 1 >= b.cap) {
                return false;               // 留一位给结尾 `\0`
            }
            b.data[b.len] = s[i];
        }
        ++b.len;
    }
    return true;
}

/// 追加一个字符。
bool sTextChar(XnTextBuf& b, char c)
{
    if (b.data != nullptr) {
        if (b.len + 1 >= b.cap) {
            return false;
        }
        b.data[b.len] = c;
    }
    ++b.len;
    return true;
}

/// 追加十进制整数。
bool sTextInt(XnTextBuf& b, int64_t v)
{
    char tmp[24];
    int32_t n = 0;
    bool neg = (v < 0);
    uint64_t u = neg ? (0u - static_cast<uint64_t>(v)) : static_cast<uint64_t>(v);
    if (u == 0u) {
        tmp[n] = '0';
        ++n;
    }
    while (u > 0u && n < static_cast<int32_t>(sizeof(tmp))) {
        tmp[n] = static_cast<char>('0' + static_cast<int32_t>(u % 10u));
        ++n;
        u /= 10u;
    }
    if (neg && n < static_cast<int32_t>(sizeof(tmp))) {
        tmp[n] = '-';
        ++n;
    }
    for (int32_t i = n - 1; i >= 0; --i) {
        if (!sTextChar(b, tmp[i])) {
            return false;
        }
    }
    return true;
}

/// 定点 6 位小数格式化（**自实现，不用 printf**：printf 的小数点受 locale 影响，
/// 会让"同一语义的模板逐字节相同"这条契约在非 C locale 下失效）。
///
/// @note 负零归一为 0.000000；超出定点表示范围（|v| >= 1e12）写 "overflow"
///       —— 参数域不会出现这种量级，但**必须**有确定行为，不能写 NaN/Inf。
bool sFormatFixed6(double v, char* out, int32_t cap)
{
    if (out == nullptr || cap < 16) {
        return false;
    }
    if (isnan(v)) {
        sCopyBounded(out, static_cast<size_t>(cap), "nan");
        return true;
    }
    if (isinf(v)) {
        sCopyBounded(out, static_cast<size_t>(cap), (v > 0.0) ? "inf" : "-inf");
        return true;
    }
    const bool neg = (v < 0.0);
    const double x = neg ? -v : v;
    if (!(x < 1.0e12)) {
        sCopyBounded(out, static_cast<size_t>(cap), neg ? "-overflow" : "overflow");
        return true;
    }
    /* 四舍五入到 6 位小数：先放大 1e6 再加 0.5 后截断（x >= 0 ⇒ 截断即向下取整）。*/
    const double scaled = x * 1.0e6;
    const int64_t r = static_cast<int64_t>(scaled + 0.5);
    const int64_t intPart = r / 1000000;
    const int32_t frac = static_cast<int32_t>(r % 1000000);

    int32_t n = 0;
    if (neg && r != 0) {                    // 负零（r == 0）不写负号
        out[n] = '-';
        ++n;
    }
    char digits[24];
    int32_t nd = 0;
    uint64_t ui = (intPart < 0) ? 0u : static_cast<uint64_t>(intPart);
    if (ui == 0u) {
        digits[nd] = '0';
        ++nd;
    }
    while (ui > 0u && nd < static_cast<int32_t>(sizeof(digits))) {
        digits[nd] = static_cast<char>('0' + static_cast<int32_t>(ui % 10u));
        ++nd;
        ui /= 10u;
    }
    for (int32_t i = nd - 1; i >= 0; --i) {
        out[n] = digits[i];
        ++n;
    }
    out[n] = '.';
    ++n;
    for (int32_t div = 100000; div > 0; div /= 10) {
        out[n] = static_cast<char>('0' + ((frac / div) % 10));
        ++n;
    }
    out[n] = '\0';
    return true;
}

/// 追加定点 6 位小数。
bool sTextFixed6(XnTextBuf& b, double v)
{
    char tmp[32];
    if (!sFormatFixed6(v, tmp, static_cast<int32_t>(sizeof(tmp)))) {
        return false;
    }
    return sTextPut(b, tmp);
}

// ── 条件求值（12 篇 §3.2：条件只取上下文属性，不引入参数间耦合）────────────
// 判据维度是否为**数值维度**（数值维度才允许 GE / LE）。
//
// **形参取 const 引用** ⇒ 调用点不做 lvalue-to-rvalue 转换；函数体内部按位取值
// （读越界的枚举对象本身即 UB，D-109 ③）。
bool sCondDimIsNumeric(const XnCondDim& dim)
{
    const int32_t dimRaw = sEnumRaw(dim);        // **按位取值**（不读枚举值）
    return (dimRaw == XN_COND_STOCKTYPE || dimRaw == XN_COND_STOCKDIM);
}

/// 求值单条判据（上下文缺项 ⇒ 判据**不成立**：查不出不等于成立）。
bool sCondHolds(const XnCond& c, const XnResolveCtx* ctx)
{
    /* `c` 来自**公共头里的 `XnCond` 结构体**（宿主可写：`XnOverride.cond`）⇒ 维度
       与算子都可能是越界值 ⇒ 一律按位取值再判。判据与返回值**一律不动**
       （D-102 ①）：越界值仍落到与 `default` 相同的分支。*/
    const int32_t dimRaw = sEnumRaw(c.dim);
    const int32_t cmpRaw = sEnumRaw(c.cmp);
    if (ctx == nullptr || dimRaw == XN_COND_NONE) {
        return false;
    }
    switch (dimRaw) {
        case XN_COND_MATERIAL: {
            if (ctx->material == nullptr || c.key == nullptr) {
                return false;
            }
            const int cmp = strcmp(ctx->material, c.key);
            return (cmpRaw == XN_CONDOP_EQ) ? (cmp == 0) : (cmp != 0);
        }
        case XN_COND_MACHINE: {
            if (ctx->machine == nullptr || c.key == nullptr) {
                return false;
            }
            const int cmp = strcmp(ctx->machine, c.key);
            return (cmpRaw == XN_CONDOP_EQ) ? (cmp == 0) : (cmp != 0);
        }
        case XN_COND_STOCKTYPE: {
            if (ctx->stockType < 0) {
                return false;               // 未知毛坯类型 ⇒ 判据不成立
            }
            const double cur = static_cast<double>(ctx->stockType);
            switch (cmpRaw) {
                case XN_CONDOP_EQ:  return (cur == c.num);
                case XN_CONDOP_NEQ: return (cur != c.num);
                case XN_CONDOP_GE:  return (cur >= c.num);
                case XN_CONDOP_LE:  return (cur <= c.num);
                default:            return false;
            }
        }
        case XN_COND_STOCKDIM: {
            switch (cmpRaw) {
                case XN_CONDOP_EQ:  return (ctx->stockDim == c.num);
                case XN_CONDOP_NEQ: return (ctx->stockDim != c.num);
                case XN_CONDOP_GE:  return (ctx->stockDim >= c.num);
                case XN_CONDOP_LE:  return (ctx->stockDim <= c.num);
                default:            return false;
            }
        }
        default:
            return false;
    }
}

// ── 判定覆盖声明的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// 入参是结构体指针 ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**
// 这一类（D-94 的审计方法论补一条）。`NaN` 与任何值的比较**恒为 false** ⇒ 穿过
// `> tol` / `>=` 类判据 ⇒ **判据静默失效**；`±Inf` 让判据退化为无意义的界。
//
// 本判据置于**既有守卫之前**：**形态非法**（NaN / ±Inf）⇒ `XN_BAD_PARAM`；
// **值非法**（有限但区间倒置）⇒ 既有守卫的 `XN_PLAN_FAULT`。
// `v` / `hi` / `cLo` / `cHi` / `cond.num` **一并校验**——本入口没用到的字段
// 同样不得携带非有限值（同一份声明结构体会被复用于别处）。
bool sOverrideFinite(const XnOverride* o)
{
    return isfinite(o->v) && isfinite(o->hi) && isfinite(o->cLo) &&
           isfinite(o->cHi) && isfinite(o->cond.num);
}

// ── 判定解析上下文的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）──
//
// **要害**：`stockDim` 参与条件判据求值（`sCondHolds` 的 `XN_COND_STOCKDIM`）。
// `NaN` 与任何值的比较恒为 false ⇒ `>=` / `<=` 判据**恒不成立** ⇒ 条件覆盖
// 被**静默跳过**（声明的工艺参数不生效，解析结果退回默认值）；
// 而 `!=` 判据**恒成立** ⇒ 反向地误判成立。两者都是**静默答错**。
bool sResolveCtxFinite(const XnResolveCtx* c)
{
    return isfinite(c->stockDim);
}

// ── 参数表**引擎默认值**的有限性（`defVal` 的读点守卫，D-94）─────────────────
//
// **要害**：`defVal` 是**模板解析结果的"引擎默认值"**（`XnTemplate_Resolve` 的
// `rec.v = params[i].defVal`）⇒ 非有限 ⇒ NaN 默认值直接落进**工艺参数集** ⇒
// 下游任何 `> tol` 类判据对 NaN **恒假** ⇒ **判据静默失效**（不是"值不准"）。
// ⇒ 方向：**漏报 ⇒ 过切侧**（D-98）。
bool sParamDefFinite(const XnParamDesc* params, int32_t n)
{
    if (n <= 0) {
        return true;
    }
    if (params == nullptr) {
        return false;                     // 有参数却无表 ⇒ 非法（正常路径不可达）
    }
    for (int32_t i = 0; i < n; ++i) {
        if (!isfinite(params[i].defVal)) {
            return false;
        }
    }
    return true;
}

// ── 参数表**取值域**的有限性（`minVal` / `maxVal` 的判据守卫，D-94）──────────
//
// **要害**：`minVal` / `maxVal` 是**越界判据的两端**（`src/Plan/Batch.cpp:819` 的
// `ranged && pd.minVal <= pd.maxVal && (value < pd.minVal || value > pd.maxVal)`）
// ——NaN 让**第一项恒为 false**（NaN 与任何值比较恒假）⇒ **整个越界判据被架空**
// ⇒ 越界值被**静默接受**并写进参数集 ⇒ 判据静默失效。
// ⇒ 方向：**漏报 ⇒ 过切侧**（D-98）。
bool sParamBoundsFinite(const XnParamDesc* params, int32_t n)
{
    if (n <= 0) {
        return true;
    }
    if (params == nullptr) {
        return false;                     // 有参数却无表 ⇒ 非法（正常路径不可达）
    }
    for (int32_t i = 0; i < n; ++i) {
        if (!isfinite(params[i].minVal) || !isfinite(params[i].maxVal)) {
            return false;
        }
    }
    return true;
}

// ── 参数表查找（线性扫描，索引升序）────────────────────────────────────────
int32_t sFindParam(const XnParamDesc* params, int32_t n, const char* key)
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

// ── 父链构建（根 → … → 本层；成环与断裂均判为链断裂）──────────────────────
/// @param chain 输出：根 → … → 本层的槽位下标序列。
XnStatus sBuildChain(int32_t selfIdx, int32_t* chain, int32_t* nChain)
{
    int32_t n = 0;
    int32_t cur = selfIdx;
    for (;;) {
        if (n >= kTmplChainMax) {
            return XN_PLAN_FAULT;           // 父链过深 ⇒ 链断裂
        }
        /* 成环检测：新层不得与父链上的任一层同键（同键即同版本链的自我引用）。*/
        for (int32_t i = 0; i < n; ++i) {
            if (strcmp(s_slots[chain[i]].key, s_slots[cur].key) == 0) {
                return XN_PLAN_FAULT;       // 父链成环
            }
        }
        chain[n] = cur;
        ++n;
        const char* pk = s_slots[cur].parentKey;
        if (pk[0] == '\0') {
            break;                         // 根模板
        }
        const int32_t pidx = sFindSlot(pk, nullptr);
        if (pidx < 0) {
            return XN_PLAN_FAULT;           // 父模板不存在 ⇒ 链断裂
        }
        cur = pidx;
    }
    /* chain 收集的是"本层 → 根"，需反转为"根 → 本层"（覆盖序）。*/
    for (int32_t i = 0, j = n - 1; i < j; ++i, --j) {
        const int32_t t = chain[i];
        chain[i] = chain[j];
        chain[j] = t;
    }
    *nChain = n;
    return XN_OK;
}

// ── 排序键（参数键名字典序 ⇒ 序列化与 diff 的键序固定）─────────────────────
/// 对下标数组按**其指向的覆盖记录**的键名做插入排序（稳定、确定性、无分配）。
///
/// @note **rev5（栈帧收敛）**：原实现另备一份 `keys[]` 键名副本（512 × 8 B =
///       **4 KiB 栈**），而键名本就存放在记录里（`XnOverride::paramKey`）⇒ 改为
///       **现取**：**同一批字符串、同一比较器** ⇒ 排序结果**逐位不变**，而
///       `XnTemplate_Serialize` 的栈帧少 4 KiB。
/// @note 下标用 `uint16`（表长上限 512 ⇒ 下标必落在 `0..511`）⇒ 表本身也省一半。
void sSortOverrideIdx(const XnOverride* recs, uint16_t* idx, int32_t n)
{
    for (int32_t i = 1; i < n; ++i) {
        const uint16_t cur = idx[i];
        int32_t j = i - 1;
        while (j >= 0 && strcmp(recs[idx[j]].paramKey, recs[cur].paramKey) > 0) {
            idx[j + 1] = idx[j];
            --j;
        }
        idx[j + 1] = cur;
    }
}

// ── 字符串辅助（长度 / 拷贝到 Arena 池）────────────────────────────────────
int64_t sStrLen(const char* s)
{
    return (s == nullptr) ? 0 : static_cast<int64_t>(strlen(s));
}

/// 把字符串拷进 Arena 池并返回其**池内**地址（`src` 为空 ⇒ 返回空指针）。
const char* sCopyToPool(char*& cursor, const char* src)
{
    if (src == nullptr) {
        return nullptr;
    }
    const size_t n = strlen(src);
    memcpy(cursor, src, n + 1u);
    const char* addr = cursor;
    cursor += (n + 1u);
    return addr;
}

}  // namespace

// ── 层内内部入口：条件求值（供 Workflow 求值工序条件复用同一套语义）───────
//
// **不进公共头**：它是 L11 内部的共享机制，不是对外契约（同 Strategy 族生成
//   入口的处置方式——公共头是冻结的 ABI 面，层内协作符号只在本层可见）。
//   两处各写一份条件语义 ⇒ 迟早漂移，故在此单点实现。
extern "C" int32_t XnPlan_CondHolds(const XnCond* c, const XnResolveCtx* ctx)
{
    if (c == nullptr) {
        return 0;
    }
    return sCondHolds(*c, ctx) ? 1 : 0;
}

// ── 创建模板（同名同版本不覆盖；父模板须存在）──────────────────────────────
extern "C" XnStatus XnTemplate_Create(int32_t part, const XnTemplateOpts* opts,
                                       XnHandle* out)
{
    if (opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnTemplateOpts))) {
        return XN_BAD_PARAM;
    }
    if (part < 0 || part > 0xFFFF) {
        return XN_BAD_PARAM;                // 分区号须落在句柄分区位内
    }
    if (!sAsciiOk(opts->key, kTmplKeyMax)) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiOk(opts->stratKey, kTmplStratKeyMax)) {
        return XN_BAD_PARAM;
    }
    if (opts->version.major < 0 || opts->version.minor < 0 || opts->version.patch < 0) {
        return XN_BAD_PARAM;
    }
    const bool hasParent = (opts->parentKey != nullptr && opts->parentKey[0] != '\0');
    if (hasParent && !sAsciiOk(opts->parentKey, kTmplKeyMax)) {
        return XN_BAD_PARAM;
    }
    /* 同名同版本不覆盖（判重粒度见文件头缺口 ①）。*/
    if (sFindSlot(opts->key, &opts->version) >= 0) {
        return XN_PLAN_FAULT;
    }
    if (hasParent) {
        const int32_t pidx = sFindSlot(opts->parentKey, nullptr);
        if (pidx < 0) {
            return XN_PLAN_FAULT;           // 父模板不存在 ⇒ 链断裂
        }
        int32_t chain[kTmplChainMax];
        int32_t nChain = 0;
        if (sBuildChain(pidx, chain, &nChain) != XN_OK) {
            return XN_PLAN_FAULT;
        }
        for (int32_t i = 0; i < nChain; ++i) {
            if (strcmp(s_slots[chain[i]].key, opts->key) == 0) {
                return XN_PLAN_FAULT;       // 父链成环
            }
        }
    }
    const int32_t idx = sAllocSlot();
    if (idx < 0) {
        return XN_OVERFLOW;                // 注册表已满
    }
    XnTmplSlot& s = s_slots[idx];
    (void)sCopyBounded(s.key, kTmplKeyBuf, opts->key);
    (void)sCopyBounded(s.parentKey, kTmplKeyBuf, hasParent ? opts->parentKey : "");
    (void)sCopyBounded(s.stratKey, kTmplStratBuf, opts->stratKey);
    s.version = opts->version;
    s.stratVersion = opts->stratVersion;
    s.nOverrides = 0;
    s.gen = (s.gen > 0) ? (s.gen + 1) : 1; // 复用槽位 ⇒ 世代号递增（旧句柄失效）
    s.used = 1;
    s.handle = XN_MAKE_HANDLE(part, idx, s.gen);
    *out = s.handle;
    return XN_OK;
}

// ── 读取模板属性（标量值拷贝；覆盖数组为借用视图）──────────────────────────
extern "C" XnStatus XnTemplate_Ask(XnHandle h, XnTemplate* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnTemplate))) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    const XnTmplSlot& s = s_slots[idx];
    out->key = s.key;
    out->version = s.version;
    out->parentKey = (s.parentKey[0] != '\0') ? s.parentKey : nullptr;
    out->stratKey = s.stratKey;
    out->stratVersion = s.stratVersion;
    out->nOverrides = s.nOverrides;
    out->overrides = (s.nOverrides > 0) ? &s.ovs[0] : nullptr;
    return XN_OK;
}

// ── 删除模板（**不级联**：子模板的父键不改写，其覆盖链随之断裂）────────────
extern "C" XnStatus XnTemplate_Delete(XnHandle h)
{
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    XnTmplSlot& s = s_slots[idx];
    s.used = 0;
    s.nOverrides = 0;
    s.handle = XN_HANDLE_NULL;
    return XN_OK;
}

// ── 追加 / 替换一条覆盖声明（同一参数键最多一条）──────────────────────────
extern "C" XnStatus XnTemplate_SetOverride(XnHandle h, const XnOverride* ov)
{
    if (ov == nullptr) {
        return XN_BAD_PARAM;
    }
    if (ov->structSize != static_cast<int32_t>(sizeof(XnOverride))) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    if (!sAsciiOk(ov->paramKey, kTmplParamKeyMax)) {
        return XN_BAD_PARAM;
    }
    /* 变量名允许带前导 '@'（书写约定），归一后存储（不含 '@'）。*/
    const char* varRaw = ov->varName;
    if (varRaw != nullptr && varRaw[0] == '@') {
        varRaw = varRaw + 1;
    }
    if (varRaw != nullptr && !sAsciiOk(varRaw, kTmplVarNameMax)) {
        return XN_BAD_PARAM;
    }
    /* `ov` 是**公共头里的 `XnOverride` 结构体**（宿主可写）⇒ `kind` / `cond.dim` /
       `cond.cmp` 都可能是越界值 ⇒ 一律按位取值再判（读越界的枚举对象本身即 UB，
       D-109 ③）。判据与错误码**一律不动**（D-102 ①）。*/
    const int32_t kindRaw = sEnumRaw(ov->kind);
    const int32_t condDimRaw = sEnumRaw(ov->cond.dim);
    const int32_t condCmpRaw = sEnumRaw(ov->cond.cmp);
    switch (kindRaw) {
        case XN_OVR_VALUE:
            if (!isfinite(ov->v)) {
                return XN_BAD_PARAM;
            }
            break;
        case XN_OVR_RANGE:
            if (!isfinite(ov->v) || !isfinite(ov->hi)) {
                return XN_BAD_PARAM;
            }
            if (ov->hi < ov->v) {
                return XN_PLAN_FAULT;       // 区间上下界倒置
            }
            break;
        case XN_OVR_COND:
            if (condDimRaw == XN_COND_NONE) {
                return XN_BAD_PARAM;        // 哨兵维度非法
            }
            if (condCmpRaw != XN_CONDOP_EQ && condCmpRaw != XN_CONDOP_NEQ &&
                condCmpRaw != XN_CONDOP_GE && condCmpRaw != XN_CONDOP_LE) {
                return XN_BAD_PARAM;
            }
            if ((condCmpRaw == XN_CONDOP_GE || condCmpRaw == XN_CONDOP_LE) &&
                !sCondDimIsNumeric(ov->cond.dim)) {
                return XN_BAD_PARAM;        // GE / LE 仅数值维度
            }
            if (sCondDimIsNumeric(ov->cond.dim)) {
                if (!isfinite(ov->cond.num)) {
                    return XN_BAD_PARAM;
                }
            } else if (ov->cond.key == nullptr) {
                return XN_BAD_PARAM;        // 字符串维度须给出取值
            }
            if (!isfinite(ov->v)) {
                return XN_BAD_PARAM;
            }
            break;
        default:
            return XN_BAD_PARAM;            // XN_OVR_NONE 不是"声明"
    }
    if (varRaw != nullptr && kindRaw != XN_OVR_VALUE) {
        return XN_BAD_PARAM;                // 变量引用只对值形式有意义
    }
    /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①：既有守卫
       的判据与错误码**一律不动**）。既有守卫已覆盖的字段（`v`；区间形式的 `hi`；
       数值维度的 `cond.num`）**仍报原码**（上面已先行拦下）；本批**新增覆盖**的
       字段此前**无任何守卫** ⇒ 非有限值被静默存进声明：
       · `hi`（值/条件形式）：此前被忽略（区间语义只对区间形式有效）；
       · `cLo` / `cHi`：声明层的累积约束**一律被清零**（约束是解析期产物）⇒
         非有限值此前被**静默丢弃**；
       · `cond.num`（字符串维度）：此前不受检。
       ⇒ 现非有限 ⇒ `XN_BAD_PARAM`（形态非法）。置于**任何落笔之前** ⇒ 失败时
       模板槽位逐字节未改写。*/
    if (!sOverrideFinite(ov)) {
        return XN_BAD_PARAM;                // 形态非法：NaN / ±Inf
    }

    XnTmplSlot& s = s_slots[idx];
    int32_t at = -1;
    for (int32_t i = 0; i < s.nOverrides; ++i) {
        if (strcmp(s.ovs[i].paramKey, ov->paramKey) == 0) {
            at = i;                          // 同一参数键再次声明 ⇒ 替换
            break;
        }
    }
    if (at < 0) {
        if (s.nOverrides >= kTmplMaxOverrides) {
            return XN_OVERFLOW;             // 单模板覆盖条数已满
        }
        at = s.nOverrides;
        ++s.nOverrides;
    }
    XnOverride& dst = s.ovs[at];
    XnTmplStr& str = s.strs[at];
    dst.structSize = static_cast<int32_t>(sizeof(XnOverride));
    dst.kind = static_cast<XnOverrideKind>(kindRaw);   // **按位取值**（上面已判合法）
    dst.v = ov->v;
    dst.hi = ov->hi;
    /* 累积约束是**解析期**的产物（继承链上逐层累积而来），声明本身不带约束
     * ⇒ 存储时一律清零（否则槽位复用会把上一次的解析残留带进声明里）。*/
    dst.constrained = 0;
    dst.cLo = 0.0;
    dst.cHi = 0.0;
    dst.src = (varRaw != nullptr) ? XN_PSRC_VARIABLE : XN_PSRC_TEMPLATE;
    dst.cond = ov->cond;
    (void)sCopyBounded(str.paramKey, kTmplParamBuf, ov->paramKey);
    (void)sCopyBounded(str.origin, kTmplKeyBuf, s.key);
    if (ov->unit != nullptr) {
        (void)sCopyBounded(str.unit, kTmplUnitBuf, ov->unit);
        dst.unit = str.unit;
    } else {
        str.unit[0] = '\0';
        dst.unit = nullptr;                 // 未声明单位 ⇒ 不参与单位漂移判定
    }
    if (varRaw != nullptr) {
        (void)sCopyBounded(str.varName, kTmplVarBuf, varRaw);
        dst.varName = str.varName;
    } else {
        str.varName[0] = '\0';
        dst.varName = nullptr;
    }
    dst.paramKey = str.paramKey;
    dst.origin = str.origin;
    return XN_OK;
}

// ── 解析覆盖链（一次扁平化；结果覆盖策略的每一个参数，恰好一条记录）──────
extern "C" XnStatus XnTemplate_Resolve(XnHandle h, const XnResolveCtx* ctx,
                                        XnArena* arena, XnParamSet** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①：既有守卫
       的判据与错误码**一律不动**）——空指针与句柄悬空**先判**。`stockDim` 参与
       条件判据求值 ⇒ `NaN` 让 `>=` / `<=` **恒不成立**（条件覆盖被**静默跳过**
       ⇒ 声明的工艺参数退回默认值）、`!=` **恒成立**（误判成立）⇒ 解析结果
       **静默答错**。本批**新增覆盖** ⇒ 非有限 ⇒ `XN_BAD_PARAM`（形态非法）。
       置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。`ctx` 可空（缺上下文
       ⇒ 判据不成立，既有语义不变）。*/
    if (ctx != nullptr && !sResolveCtxFinite(ctx)) {
        return XN_BAD_PARAM;
    }
    const XnTmplSlot& self = s_slots[idx];

    /* 参数表即唯一事实源：取绑定策略的参数描述表。*/
    XnHandle strat = XN_HANDLE_NULL;
    if (XnStrategy_Find(self.stratKey, &strat) != XN_OK) {
        return XN_PLAN_FAULT;              // 策略未登记
    }
    const XnParamDesc* params = nullptr;
    int32_t nParams = 0;
    int32_t optsSize = 0;
    if (XnStrategy_AskParams(strat, &params, &nParams, &optsSize) != XN_OK) {
        return XN_PLAN_FAULT;
    }
    if (nParams < 0 || (nParams > 0 && params == nullptr)) {
        return XN_PLAN_FAULT;
    }
    /* **第三类浮点入参（D-94）· `XnParamDesc` 的 `defVal` 读点**：本函数把参数表的
     * 引擎默认值物化进解析结果（下方 `rec.v = params[i].defVal`）⇒ `defVal` 非有限
     * ⇒ NaN 默认值直接落进**工艺参数集** ⇒ 下游任何 `> tol` 类判据对 NaN **恒假**
     * ⇒ **判据静默失效** ⇒ 方向为**漏报 ⇒ 过切侧**（D-98）。
     *
     * **为何登记时的守卫不够**：`XnStrategy_Register` 已拒非有限参数表
     * （`src/Strategy/Strategy.cpp:507`），但 `XnStrategyDesc.params` 是
     * **宿主自有的借用视图**（`Strategy.h` 的 rev2 注记只要求"活得比注册表久"，
     * **不要求"不被改写"**）⇒ 登记后宿主改写该表 ⇒ 登记期守卫**不再支配**本读点
     * （实测：登记后把 `defVal` 改成 NaN ⇒ 本入口返回 `XN_OK`，且解析结果里
     * 落地的是 NaN）。
     *
     * ⇒ 处置：**读点**补**新增覆盖**守卫（**只判非有限**）：非有限 ⇒
     * `XN_BAD_PARAM`（形态非法），**不夹值、不换缺省**；置于**任何分配与任何
     * 落笔之前** ⇒ 失败时 `*out` 逐字节未改写。**只判 `defVal`**——本函数不读
     * `minVal` / `maxVal`（那两项是越界判据的两端，读点在 `src/Plan/Batch.cpp:819`）
     * ⇒ 不做跨域校验（D-94 的"不读 ⇒ 不判"）。*/
    if (!sParamDefFinite(params, nParams)) {
        return XN_BAD_PARAM;
    }

    int32_t chain[kTmplChainMax];
    int32_t nChain = 0;
    const XnStatus stChain = sBuildChain(idx, chain, &nChain);
    if (stChain != XN_OK) {
        return stChain;                    // 父链断裂 / 成环
    }

    XnOverride* items = nullptr;
    if (nParams > 0) {
        const XnStatus stAlloc = sAllocArray<XnOverride>(arena, nParams, &items);
        if (stAlloc != XN_OK) {
            return stAlloc;                // XN_OOM
        }
    }

    /* 初值：引擎默认值（未声明 = XN_OVR_NONE，与"显式声明了默认值"可区分）。*/
    for (int32_t i = 0; i < nParams; ++i) {
        XnOverride& rec = items[i];
        rec.structSize = static_cast<int32_t>(sizeof(XnOverride));
        rec.kind = XN_OVR_NONE;
        rec.paramKey = params[i].name;
        rec.unit = params[i].unit;
        rec.v = params[i].defVal;
        rec.hi = 0.0;
        rec.src = XN_PSRC_DEFAULT;
        rec.origin = nullptr;
        rec.varName = nullptr;
        rec.cond.dim = XN_COND_NONE;
        rec.cond.cmp = XN_CONDOP_EQ;
        rec.cond.key = nullptr;
        rec.cond.num = 0.0;
        /* 累积区间约束：初始无约束（rev2 / D-43）。*/
        rec.constrained = 0;
        rec.cLo = 0.0;
        rec.cHi = 0.0;
    }

    /* 覆盖序：根 → … → 本层（深度优先扁平化一次，运行期不再逐层查表）。*/
    for (int32_t c = 0; c < nChain; ++c) {
        const XnTmplSlot& layer = s_slots[chain[c]];
        for (int32_t k = 0; k < layer.nOverrides; ++k) {
            const XnOverride& ov = layer.ovs[k];
            const int32_t pi = sFindParam(params, nParams, ov.paramKey);
            if (pi < 0) {
                return XN_PLAN_FAULT;       // 参数键不在策略参数表内
            }
            if (ov.unit != nullptr) {
                const char* pu = params[pi].unit;
                if (pu == nullptr || strcmp(pu, ov.unit) != 0) {
                    return XN_PLAN_FAULT;   // 单位漂移
                }
            }
            XnOverride& rec = items[pi];
            if (ov.kind == XN_OVR_VALUE) {
                rec.kind = XN_OVR_VALUE;
                rec.v = ov.v;
                rec.hi = 0.0;
                rec.src = (ov.varName != nullptr) ? XN_PSRC_VARIABLE : XN_PSRC_TEMPLATE;
                rec.origin = layer.key;
                rec.varName = ov.varName;
                rec.cond = ov.cond;
            } else if (ov.kind == XN_OVR_RANGE) {
                /* 区间只约束：**不产生值**，只把区间累积到继承链约束上。
                 * 累积规则 = **取交集**（rev2 / D-43）：父层 [1.0, 2.0] 与子层
                 * [1.5, 3.0] ⇒ 累积约束 [1.5, 2.0]——父层的稳健意图不因子层
                 * 声明了单值而消失。交集为空 ⇒ 解析报错（子层的稳健区间与父层
                 * 不可兼容，此时"沿用继承值"无解）。
                 * **不在此处判冲突**：中途的"继承值"尚未终局（子层可能随后声明
                 * 单值），拿它判冲突会误伤"父层区间 + 子层单值"这一**合法**组合。
                 * 终局校验在整条链走完之后统一做（见下）。*/
                double lo = ov.v;
                double hi = ov.hi;
                if (rec.constrained != 0) {
                    if (rec.cLo > lo) {
                        lo = rec.cLo;              // 下界取交集
                    }
                    if (rec.cHi < hi) {
                        hi = rec.cHi;              // 上界取交集
                    }
                }
                if (lo > hi) {
                    return XN_PLAN_FAULT;           // 区间交集为空
                }
                rec.constrained = 1;
                rec.cLo = lo;
                rec.cHi = hi;
            } else if (ov.kind == XN_OVR_COND) {
                if (!sCondHolds(ov.cond, ctx)) {
                    continue;               // 条件不成立 ⇒ 本层不声明该项
                }
                rec.kind = XN_OVR_VALUE;
                rec.v = ov.v;
                rec.hi = 0.0;
                rec.src = (ov.varName != nullptr) ? XN_PSRC_VARIABLE : XN_PSRC_TEMPLATE;
                rec.origin = layer.key;
                rec.varName = ov.varName;
                rec.cond = ov.cond;
            } else {
                return XN_PLAN_FAULT;       // 覆盖形式不自洽
            }
        }
    }

    /* 终局校验：最终生效值必须落在**继承链累积下来的区间约束**内。
     * 越界 ⇒ XN_PLAN_FAULT（XN_PLANFAULT_RANGE）——**报错，绝不钳位/裁剪**
     * （12 篇 §4 第 3 条：钳位会让使用者以为参数已被合理化）。
     * 走完整条链才判，是因为"最终生效值"此时才确定（父层区间 + 子层单值正是
     * 终局才合法的组合）。未受约束的参数不受影响（constrained == 0）。*/
    for (int32_t i = 0; i < nParams; ++i) {
        const XnOverride& rec = items[i];
        if (rec.constrained == 0) {
            continue;
        }
        if (rec.v < rec.cLo || rec.v > rec.cHi) {
            return XN_PLAN_FAULT;                   // 生效值落在累积区间外
        }
    }

    /* 字符串归入 Arena：模板槽位可能被释放 / 复用 ⇒ 解析结果不得借用其内存。*/
    int64_t total = 0;
    for (int32_t i = 0; i < nParams; ++i) {
        total += sStrLen(items[i].paramKey) + 1;
        total += sStrLen(items[i].unit) + 1;
        total += sStrLen(items[i].origin) + 1;
        total += sStrLen(items[i].varName) + 1;
    }
    char* pool = nullptr;
    if (total > 0) {
        const XnStatus stPool = sAllocArray<char>(arena, total, &pool);
        if (stPool != XN_OK) {
            return stPool;
        }
    }
    char* cursor = pool;
    for (int32_t i = 0; i < nParams; ++i) {
        items[i].paramKey = sCopyToPool(cursor, items[i].paramKey);
        items[i].unit = sCopyToPool(cursor, items[i].unit);
        items[i].origin = sCopyToPool(cursor, items[i].origin);
        items[i].varName = sCopyToPool(cursor, items[i].varName);
    }

    XnParamSet* set = nullptr;
    const XnStatus stSet = sAllocArray<XnParamSet>(arena, 1, &set);
    if (stSet != XN_OK) {
        return stSet;
    }
    set->structSize = static_cast<int32_t>(sizeof(XnParamSet));
    set->n = nParams;
    set->items = items;
    *out = set;
    return XN_OK;
}

namespace {

/// 排序 / 合并键表上限（参数表规模上限；超出即显式溢出，不静默截断）。
constexpr int32_t kTmplMaxSort = 512;

/// diff 合并表：**建表槽位**的键名（**派生**：左侧槽 ⇒ 左侧记录的键；否则右侧记录的键）。
///
/// @note **rev5（栈帧收敛）**：原合并表项是 `{const char* key; int32 ia; int32 ib;}`
///       （16 B × 512 = **8 KiB 栈**）⇒ 改为**两张平行表**：
///         · `order[]`（`uint16` × 512 = 1 KiB）：建表槽位的**排序置换**；
///         · `ibSlot[]`（`int32` × 512 = 2 KiB）：每槽位的**右侧下标**。
///       **左侧下标派生**（槽位号 < 左侧表长 ⇒ 就是槽位号；否则左侧无）⇒ 每槽位
///       状态从 16 B 降到 6 B ⇒ 帧少 5 KiB。
/// @note **右侧下标必须留 32 位**：右侧表长 = 策略参数表长度（**宿主给定，无上限**），
///       同一键在右侧重复出现时原实现让**最后一个**匹配项胜出 ⇒ 右侧下标可远超
///       512 ⇒ 窄化会改取值 ⇒ **不可窄化**。
/// @note **槽位数仍是 512**：合并项数超 512 ⇒ `XN_OVERFLOW`（**对外可观测**）⇒
///       阈值不可动 ⇒ 512 槽不可少 ⇒ 3 KiB 是"零分配"路线下的**下限**。
const char* sMergeSlotKey(int32_t slot, int32_t nLeft, const XnOverride* sa,
                          const XnOverride* sb, const int32_t* ibSlot)
{
    return (slot < nLeft) ? sa[slot].paramKey : sb[ibSlot[slot]].paramKey;
}

/// 合并槽位按键名字典序排序（插入排序；稳定、确定性、无分配）。
///
/// @note **rev5**：排序对象从「合并表项」改为「建表槽位序号」⇒ 比较的仍是**同
///       一批键名字符串**、插入排序仍**稳定**（同键按建表序）⇒ 排序结果**逐位不变**。
void sSortMergeSlots(uint16_t* order, int32_t n, int32_t nLeft,
                     const XnOverride* sa, const XnOverride* sb, const int32_t* ibSlot)
{
    for (int32_t i = 1; i < n; ++i) {
        const uint16_t cur = order[i];
        const char* curKey = sMergeSlotKey(cur, nLeft, sa, sb, ibSlot);
        int32_t j = i - 1;
        while (j >= 0 &&
               strcmp(sMergeSlotKey(order[j], nLeft, sa, sb, ibSlot), curKey) > 0) {
            order[j + 1] = order[j];
            --j;
        }
        order[j + 1] = cur;
    }
}

/// 来源标记名（序列化用；固定字面量 ⇒ 逐字节可复现）。
const char* sSrcName(XnParamSource s)
{
    switch (s) {
        case XN_PSRC_NONE:      return "none";
        case XN_PSRC_DEFAULT:   return "default";
        case XN_PSRC_TEMPLATE:  return "template";
        case XN_PSRC_OPERATION: return "operation";
        case XN_PSRC_VARIABLE:  return "variable";
        default:                return "unknown";
    }
}

/// 判据维度名（序列化用）。
///
/// **形参取 const 引用** ⇒ 调用点不做 lvalue-to-rvalue 转换；函数体内部按位取值。
/// ⚠️ `ov.cond.dim` 的**既有守卫只拒绝 `XN_COND_NONE`** ⇒ 其它越界维度值可以
/// 存进模板槽位 ⇒ 这里的 `switch` **必须**能安全地接住越界值（落到 `default`）。
const char* sCondDimName(const XnCondDim& d)
{
    switch (sEnumRaw(d)) {              // **按位取值**（不读枚举值）
        case XN_COND_NONE:      return "none";
        case XN_COND_MATERIAL:  return "material";
        case XN_COND_MACHINE:   return "machine";
        case XN_COND_STOCKTYPE: return "stocktype";
        case XN_COND_STOCKDIM:  return "stockdim";
        default:                return "unknown";
    }
}

/// 比较算子名（序列化用）。
const char* sCondOpName(const XnCondOp& o)
{
    switch (sEnumRaw(o)) {               // **按位取值**（不读枚举值）
        case XN_CONDOP_EQ:  return "eq";
        case XN_CONDOP_NEQ: return "neq";
        case XN_CONDOP_GE:  return "ge";
        case XN_CONDOP_LE:  return "le";
        default:            return "unknown";
    }
}

/// 输出一条参数行（`resolved` 非 0 = 解析模式，追加来源标识）。
bool sEmitParam(XnTextBuf& b, const XnOverride& ov, int32_t resolved)
{
    if (!sTextPut(b, "param: ") || !sTextPut(b, ov.paramKey) || !sTextPut(b, " = ")) {
        return false;
    }
    if (ov.varName != nullptr) {
        if (!sTextPut(b, "@") || !sTextPut(b, ov.varName)) {
            return false;
        }
    } else if (ov.kind == XN_OVR_RANGE) {
        if (!sTextPut(b, "in [") || !sTextFixed6(b, ov.v) || !sTextPut(b, ", ") ||
            !sTextFixed6(b, ov.hi) || !sTextPut(b, "]")) {
            return false;
        }
    } else if (!sTextFixed6(b, ov.v)) {
        return false;
    }
    if (ov.unit != nullptr && ov.unit[0] != '\0') {
        if (!sTextPut(b, " ") || !sTextPut(b, ov.unit)) {
            return false;
        }
    }
    if (ov.kind == XN_OVR_COND) {
        if (!sTextPut(b, " if ") || !sTextPut(b, sCondDimName(ov.cond.dim)) ||
            !sTextPut(b, " ") || !sTextPut(b, sCondOpName(ov.cond.cmp)) ||
            !sTextPut(b, " ")) {
            return false;
        }
        if (sCondDimIsNumeric(ov.cond.dim)) {
            if (!sTextFixed6(b, ov.cond.num)) {
                return false;
            }
        } else if (!sTextPut(b, ov.cond.key)) {
            return false;
        }
    }
    if (resolved != 0) {
        if (!sTextPut(b, " src=") || !sTextPut(b, sSrcName(ov.src))) {
            return false;
        }
        if (ov.origin != nullptr) {
            if (!sTextPut(b, " origin=") || !sTextPut(b, ov.origin)) {
                return false;
            }
        }
    }
    return sTextChar(b, '\n');
}

/// 输出抬头（键 / 版本 / 父键 / 策略行；无时间戳、无绝对路径）。
bool sEmitHeader(XnTextBuf& b, const XnTmplSlot& s, const XnSerializeMode& mode)
{
    const int32_t modeRaw = sEnumRaw(mode);        // **按位取值**（不读枚举值）
    if (!sTextPut(b, "xn-template/1\n") || !sTextPut(b, "key: ") ||
        !sTextPut(b, s.key) || !sTextChar(b, '\n')) {
        return false;
    }
    if (!sTextPut(b, "version: ") || !sTextInt(b, s.version.major) ||
        !sTextChar(b, '.') || !sTextInt(b, s.version.minor) ||
        !sTextChar(b, '.') || !sTextInt(b, s.version.patch) ||
        !sTextChar(b, '\n')) {
        return false;
    }
    if (!sTextPut(b, "parent: ") ||
        !sTextPut(b, (s.parentKey[0] != '\0') ? s.parentKey : "-") ||
        !sTextChar(b, '\n')) {
        return false;
    }
    if (!sTextPut(b, "strategy: ") || !sTextPut(b, s.stratKey) ||
        !sTextChar(b, '@') || !sTextInt(b, static_cast<int64_t>(s.stratVersion)) ||
        !sTextChar(b, '\n')) {
        return false;
    }
    return sTextPut(b, (modeRaw == XN_SERMODE_OWN) ? "mode: own\n" : "mode: resolved\n");
}

/// 两条解析记录是否等价（形式 + 值；区间另比上界）。
bool sOverrideSame(const XnOverride& a, const XnOverride& b)
{
    if (a.kind != b.kind) {
        return false;
    }
    if (a.v != b.v) {                      // 精确比较（-0.0 == 0.0 视为相同）
        return false;
    }
    if (a.kind == XN_OVR_RANGE && a.hi != b.hi) {
        return false;
    }
    return true;
}

}  // namespace

// ── 规范化序列化（键序固定、精度固定、无时间戳 ⇒ 逐字节可复现）────────────
extern "C" XnStatus XnTemplate_Serialize(XnHandle h, XnSerializeMode mode,
                                         const XnResolveCtx* ctx, XnArena* arena,
                                         char** out, int32_t* len)
{
    if (arena == nullptr || out == nullptr || len == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    /* **第三类浮点入参（D-94）**：同 `XnTemplate_Resolve`——`stockDim` 非有限
       ⇒ 条件判据静默失效 ⇒ 序列化出的有效值与刀路不一致。置于**既有守卫之后**
       **与任何落笔之前** ⇒ 失败时 `*out` / `*len` 逐字节未改写。*/
    if (ctx != nullptr && !sResolveCtxFinite(ctx)) {
        return XN_BAD_PARAM;
    }
    const XnTmplSlot& s = s_slots[idx];

    /* `mode` 是**按值的枚举形参**（公共头冻结 ⇒ 签名不可改，ABI 零变化）：调用点的
       lvalue-to-rvalue 转换在**调用方 TU** 内完成，引擎内消不掉；此处把**被调方**
       的读取改成按位（D-109 ③）。判据与错误码**一律不动**（D-102 ①）。*/
    const int32_t modeRaw = sEnumRaw(mode);
    XnParamSet* resolved = nullptr;
    if (modeRaw == XN_SERMODE_RESOLVED) {
        const XnStatus stRes = XnTemplate_Resolve(h, ctx, arena, &resolved);
        if (stRes != XN_OK) {
            return stRes;                  // 解析失败（父链断裂 / 键非法 / 单位漂移）
        }
    } else if (modeRaw != XN_SERMODE_OWN) {
        return XN_BAD_PARAM;
    }

    const XnOverride* recs = (modeRaw == XN_SERMODE_OWN) ? s.ovs : resolved->items;
    const int32_t nRecs = (modeRaw == XN_SERMODE_OWN) ? s.nOverrides : resolved->n;
    if (nRecs > kTmplMaxSort) {
        return XN_OVERFLOW;                // 参数表规模超限（显式溢出，不截断）
    }
    /* **rev5（栈帧收敛）**：下标表用 `uint16`（表长上限 512 ⇒ 下标必在
       `0..511`）⇒ 表从 2 KiB 降到 1 KiB；**不再另备 `keys[]` 键名副本**
       （4 KiB 栈）——键名**现取**（`recs[idx].paramKey`）⇒ **同一批字符串、
       同一比较器** ⇒ 排序结果与落字顺序**逐位不变**。*/
    uint16_t order[kTmplMaxSort];
    for (int32_t i = 0; i < nRecs; ++i) {
        order[i] = static_cast<uint16_t>(i);
    }
    sSortOverrideIdx(recs, order, nRecs);
    /* 两遍：先计数（决定 Arena 分配量），再落字。*/
    XnTextBuf counter{nullptr, 0, 0};
    if (!sEmitHeader(counter, s, mode)) {
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < nRecs; ++i) {
        if (!sEmitParam(counter, recs[order[i]],
                        (modeRaw == XN_SERMODE_RESOLVED) ? 1 : 0)) {
            return XN_OVERFLOW;
        }
    }
    const int32_t need = counter.len + 1;   // 含结尾 `\0`
    char* text = nullptr;
    const XnStatus stAlloc = sAllocArray<char>(arena, need, &text);
    if (stAlloc != XN_OK) {
        return stAlloc;
    }
    XnTextBuf b{text, need, 0};
    if (!sEmitHeader(b, s, mode)) {
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < nRecs; ++i) {
        if (!sEmitParam(b, recs[order[i]],
                        (modeRaw == XN_SERMODE_RESOLVED) ? 1 : 0)) {
            return XN_OVERFLOW;
        }
    }
    text[b.len] = '\0';
    *out = text;
    *len = b.len;
    return XN_OK;
}

// ── 模板 diff（比较**解析后的有效值**，并给出旧/新来源标识）────────────────
extern "C" XnStatus XnTemplate_Diff(XnHandle a, XnHandle b, const XnResolveCtx* ctx,
                                    XnArena* arena, XnDiff** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (sFindByHandle(a) < 0 || sFindByHandle(b) < 0) {
        return XN_STALE_HANDLE;
    }
    /* **第三类浮点入参（D-94）**：同 `XnTemplate_Resolve`——`stockDim` 非有限
       ⇒ 条件判据静默失效 ⇒ diff 比的是**两份都不对**的解析结果。置于**既有
       守卫之后与任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。*/
    if (ctx != nullptr && !sResolveCtxFinite(ctx)) {
        return XN_BAD_PARAM;
    }
    XnParamSet* sa = nullptr;
    XnParamSet* sb = nullptr;
    XnStatus st = XnTemplate_Resolve(a, ctx, arena, &sa);
    if (st != XN_OK) {
        return st;
    }
    st = XnTemplate_Resolve(b, ctx, arena, &sb);
    if (st != XN_OK) {
        return st;
    }

    /* **rev5（栈帧收敛）**：合并表由「{键指针, ia, ib} × 512」（8 KiB 栈）改为
       **两张平行表**（`order` 1 KiB + `ibSlot` 2 KiB = 3 KiB）：
         · 建表槽位 `0..nLeft-1` 来自**左侧**（左侧下标 = 槽位号，**派生**）；
         · 槽位 `nLeft..` 来自**右侧**（右侧下标存 `ibSlot`）。
       ★ **键序、建表序、"首个匹配槽位 + 末次胜出"的匹配语义全部照旧**
       ⇒ 合并项集合、排序结果、分类计数、差异数组**逐位不变**。*/
    const int32_t nLeft = sa->n;
    uint16_t order[kTmplMaxSort];      // 建表槽位的排序置换
    int32_t  ibSlot[kTmplMaxSort];     // 每槽位的右侧下标（-1 = 右侧无）
    int32_t nMerged = 0;
    for (int32_t i = 0; i < nLeft; ++i) {
        if (nMerged >= kTmplMaxSort) {
            return XN_OVERFLOW;
        }
        ibSlot[nMerged] = -1;
        ++nMerged;
    }
    for (int32_t j = 0; j < sb->n; ++j) {
        int32_t found = -1;
        for (int32_t k = 0; k < nMerged; ++k) {
            if (strcmp(sMergeSlotKey(k, nLeft, sa->items, sb->items, ibSlot),
                       sb->items[j].paramKey) == 0) {
                found = k;
                break;
            }
        }
        if (found >= 0) {
            ibSlot[found] = j;          // 同一键右侧重复出现 ⇒ 末次胜出（照旧）
            continue;
        }
        if (nMerged >= kTmplMaxSort) {
            return XN_OVERFLOW;
        }
        ibSlot[nMerged] = j;
        ++nMerged;
    }
    for (int32_t i = 0; i < nMerged; ++i) {
        order[i] = static_cast<uint16_t>(i);
    }
    sSortMergeSlots(order, nMerged, nLeft, sa->items, sb->items, ibSlot);

    int32_t nDiff = 0;
    int32_t nSame = 0;
    for (int32_t i = 0; i < nMerged; ++i) {
        const int32_t slot = order[i];
        const int32_t ia = (slot < nLeft) ? slot : -1;
        const int32_t ib = ibSlot[slot];
        if (ia < 0 || ib < 0) {
            ++nDiff;                        // 一侧缺项 ⇒ 新增 / 删除
            continue;
        }
        if (sOverrideSame(sa->items[ia], sb->items[ib])) {
            ++nSame;
            continue;
        }
        ++nDiff;
    }

    XnDiffItem* items = nullptr;
    if (nDiff > 0) {
        const XnStatus stItems = sAllocArray<XnDiffItem>(arena, nDiff, &items);
        if (stItems != XN_OK) {
            return stItems;
        }
    }
    int32_t w = 0;
    for (int32_t i = 0; i < nMerged; ++i) {
        const int32_t slot = order[i];
        const int32_t ia = (slot < nLeft) ? slot : -1;
        const int32_t ib = ibSlot[slot];
        if (ia < 0 && ib < 0) {
            continue;
        }
        /* **rev5 缺陷修复（D-272）：`nDiff == 0` 时 `items` 为 NULL（未分配），
         * 而旧写法**先取 `items[w]` 引用再判「未变化」** ⇒ 两个模板完全相同
         * （`nDiff == 0`）时**经空指针写** ⇒ 段错误。
         * ⇒ **「未变化」的判定必须前移到任何 `items` 解引用之前**：
         * 两侧都在且值相同 ⇒ 不进差异数组 ⇒ **不碰 `items`**。
         * （`ia < 0` / `ib < 0` 两侧其一缺失 ⇒ 必是差异项 ⇒ 仍要落笔。）*/
        if (ia >= 0 && ib >= 0 && sOverrideSame(sa->items[ia], sb->items[ib])) {
            continue;                        // 未变化（不计入差异数组）
        }
        XnDiffItem& it = items[w];
        it.paramKey = sMergeSlotKey(slot, nLeft, sa->items, sb->items, ibSlot);
        it.oldV = 0.0;
        it.newV = 0.0;
        it.oldOrigin = nullptr;
        it.newOrigin = nullptr;
        if (ia < 0) {
            it.kind = XN_DIFF_ADDED;
            it.newV = sb->items[ib].v;
            it.newOrigin = sb->items[ib].origin;
        } else if (ib < 0) {
            it.kind = XN_DIFF_REMOVED;
            it.oldV = sa->items[ia].v;
            it.oldOrigin = sa->items[ia].origin;
        } else {
            /* 「未变化」已在**上方**（任何 `items` 解引用之前）判掉 ⇒
             * 走到这里两侧都在且**值必不同** ⇒ 恒为 `XN_DIFF_CHANGED`。 */
            const XnOverride& oa = sa->items[ia];
            const XnOverride& ob = sb->items[ib];
            it.kind = XN_DIFF_CHANGED;
            it.oldV = oa.v;
            it.newV = ob.v;
            it.oldOrigin = oa.origin;
            it.newOrigin = ob.origin;
        }
        ++w;
    }

    XnDiff* diff = nullptr;
    const XnStatus stDiff = sAllocArray<XnDiff>(arena, 1, &diff);
    if (stDiff != XN_OK) {
        return stDiff;
    }
    diff->structSize = static_cast<int32_t>(sizeof(XnDiff));
    diff->nItems = nDiff;
    diff->nSame = nSame;
    diff->items = items;
    *out = diff;
    return XN_OK;
}

// ── 按键（可选按版本）查找模板句柄 ────────────────────────────────────────
extern "C" XnStatus XnTemplate_Find(const char* key, const XnSemVer* ver, XnHandle* out)
{
    if (key == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!sAsciiOk(key, kTmplKeyMax)) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindSlot(key, ver);
    if (idx < 0) {
        return XN_PLAN_FAULT;               // 模板不存在或版本不匹配
    }
    *out = s_slots[idx].handle;
    return XN_OK;
}

// ── 取模板所绑策略的参数描述表（同时是一次模板 ↔ 策略一致性检查）──────────
extern "C" XnStatus XnTemplate_AskParams(XnHandle h, const XnParamDesc** params,
                                         int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t idx = sFindByHandle(h);
    if (idx < 0) {
        return XN_STALE_HANDLE;
    }
    const XnTmplSlot& s = s_slots[idx];
    XnHandle strat = XN_HANDLE_NULL;
    if (XnStrategy_Find(s.stratKey, &strat) != XN_OK) {
        return XN_PLAN_FAULT;               // 绑定的策略未登记
    }
    const XnParamDesc* table = nullptr;
    int32_t nParams = 0;
    int32_t optsSize = 0;
    if (XnStrategy_AskParams(strat, &table, &nParams, &optsSize) != XN_OK) {
        return XN_PLAN_FAULT;
    }
    /* **第三类浮点入参（D-94）· `XnParamDesc` 的 `minVal` / `maxVal` 读点的上游守卫**：
     * 这两项是**越界判据的两端**——判据在 `src/Plan/Batch.cpp:819`
     * （`ranged && pd.minVal <= pd.maxVal && (value < pd.minVal || value > pd.maxVal)`）
     * ——NaN 让**第一项恒为 false**（NaN 与任何值比较恒假）⇒ **整个越界判据被架空**
     * ⇒ 越界值被**静默接受**并写进参数集（实测：边界改成 NaN 后
     * `XnBatch_Substitute` 返回 `XN_OK` 且越界值 999.0 进了参数集；边界有限时
     * 同一路径返回 `XN_PLAN_FAULT`）⇒ 方向为**漏报 ⇒ 过切侧**（D-98）。
     *
     * ⚠️ **精确的守卫点**应是 `src/Plan/Batch.cpp:819`（判据就地判）——但该文件
     * 本波**有他组在途改动** ⇒ 本组**不碰**；本入口是 Plan 层**唯一的参数表
     * 外借点**（`src/Plan/Batch.cpp:777` 的唯一来源）⇒ 在**外借之前**拒掉坏表
     * ⇒ 批处理路径的判据不再被架空（**纵深防御**：不改变任何既有判据与错误码；
     * 合法表的行为**逐位不变**）。
     *
     * **只判 `minVal` / `maxVal`**——本入口不读 `defVal`（`defVal` 的读点在
     * `XnTemplate_Resolve`）⇒ 不做跨域校验（D-94 的"不读 ⇒ 不判"）。*/
    if (!sParamBoundsFinite(table, nParams)) {
        return XN_BAD_PARAM;
    }
    for (int32_t i = 0; i < s.nOverrides; ++i) {
        if (sFindParam(table, nParams, s.ovs[i].paramKey) < 0) {
            return XN_PLAN_FAULT;           // 模板声明了参数表里没有的键
        }
    }
    *params = table;
    *n = nParams;
    return XN_OK;
}
