/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Probe.cpp
 *  模块:   plan（L11 工艺规划） / probe（探测与在机补偿预留）
 *  职责:   探测数据契约与"实测残料"回写残料模型（列级残料更新）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本期不做在机测量闭环，但数据落地与回写两条链是完整的**（12 篇 §6，
 *      14 矩阵标 ✗）：在机测量需要接测量机 / 探针与在机控制器，属 MES / 产线层。
 *      **rev2（2026-10-20，负责人裁决 D-44）**：rev1 曾把 `XnProbe_ApplyMeasured`
 *      整体标为"本期仅定义接口、恒返回 `XN_NOT_IMPLEMENTED`"。该结论的唯一依据
 *      （残料模型缺"来源"字段 ⇒ 实测与仿真不可区分）**已由 D-15 rev2 关闭**
 *      （`source` 三态已落地），而真正的阻塞——**写入面的调用方限定**只写了
 *      L9 残料更新路径——**已由 D-44 放宽**为"L9 残料更新路径 **与** L11 实测
 *      回写路径"（`Setup/StockQuery.h` rev2，纯注释、零 ABI）。故本入口**改判为
 *      真实实现**。被排除在外的仍只是**在机测量闭环本身**（设备驱动与测量协议
 *      属 MES / 产线层），待建的只有设备驱动。
 *
 *      **但它不是空头**：10 篇 §3 已定义残料模型的三条更新路径，而本层是第三
 *      条——**实测回写**（来源标记 + 精度最高）的承载点：
 *
 *          路径            触发        精度    `predicted` 标记
 *          预测更新        刀路生成     低          = 1
 *          仿真权威更新    L9 仿真      中高        = 0
 *          实测回写        在机测量     最高        = 0 + **来源标记**
 *
 *      实测回写的意义不是"更准的残料"，而是**工艺闭环的校准**：把"实际切掉了
 *      多少"与"预测切掉了多少"的偏差喂回去，模板与余量分配才有依据。
 *
 *      **本层三件事是真实实现的**（不依赖 XK，故无诚实桩）：
 *      ① 探测结果集的构造（**必带来源标识与设备标称精度**——无来源的实测数据
 *         不可采信：三个月后没人说得清这批数据是哪台测量机、什么标称精度下测的）；
 *      ② 偏差统计（最大 / 平均偏差，只覆盖非哨兵采样）；
 *      ③ **实测残料回写**（rev2）：残料类采样逐点转成列级残料更新，写入后模型
 *         来源置 `XN_STOCKSRC_MEASURED`、`predicted` 恒为 0（它是 `source` 的
 *         派生量）。
 *
 *      **分区校验与 `arena`（rev3，2026-10-20，W46）**：本层两个入口的 `part`
 *      **不是废参数**——它是"本入口属于哪个分区"的声明。实现按
 *      `XN/Core/Thread.h` 冻结的**跨区引用唯一拦截点**（`XnThread_CheckPartition`）
 *      把它与**当前线程绑定的分区**比对：一致 ⇒ 放行；**不一致 ⇒
 *      `XN_WRONG_PARTITION`**（与 D-58 策略引用、D-69 刀具引用同族）。
 *      `arena` 则按头注"模型数据在其中分配"兑现为**空指针校验**（本入口**不
 *      分配**模型数据，只就地更新既有模型）⇒ 形参不再被忽略。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **rev1 的"暂不实现"理由已过期（已关闭）**：`Probe.h` rev1 说
 *         "`XnStockModel` 只有 `predicted` 标志，没有来源字段"——该缺口**已由
 *         D-15 rev2 关闭**（`source` 字段与三态已落地）。据此推出的"恒返回
 *         `XN_NOT_IMPLEMENTED`"**一并订正**（rev2 真实实现）。
 *      ② **rev1 的"残料模型无处可写"是误判（已驳回）**：现象——`XnStockModel`
 *         只承载聚合统计，"逐点实测残料无处可写"。核查结论——**列级写入面一直
 *         都有**（`XnStockModel_TrimColumn` / `_MarkMachinedColumn` /
 *         `_SetSource`），D-44 驳回"追加区域级残料存储"的建议（那会造出与既有
 *         写入面**重复**的第二套残料存储——两套真相源，且新的那套还没有写入面）。
 *         本实现据此走**既有列级写入面**，不新增任何公共 API。
 *      ③ **"残余厚度"的口径冻结头未写死（采用口径已登记，待裁）**：现象——
 *         `XnProbeSample` 的 `measured` 在头注释里写的是"实测值（mm）"，而
 *         `nominal` 写的是"名义值（理论面位置 / 理论留量）"——**头没有写死
 *         `measured` 到底是"面位置"还是"厚度"，也没写死该列的"已加工基准面"
 *         从哪来**。处置——本实现采用的口径是：**`measured` = 该测点处残余材料
 *         的厚度**（基准面之上还剩多少料），`nominal` = **理论留量**（与
 *         `measured` 同量纲 ⇒ 偏差 `measured − nominal` 有意义），**已加工基准面
 *         取模型中该列当前记录的基准面**（`XnStockQuery_Probe.floorZ`——测量量
 *         的是"基准面之上剩多少"，基准面本身是已有信息）。依据：12 篇 §3 的
 *         残料三态把本路径定义为"实测回写"，量的对象是**残余厚度**；基准面取
 *         模型既有记录是**唯一**无需几何、无需猜测的来源。
 *         **待裁**：若上游约定 `measured` 为**面位置**（而非厚度），则写入高度
 *         公式应改为"直接取 `measured`"——该改动只落在本文件的一处公式上。
 *      ④ **L5 的列推进把残料帽厚度压成 0（模型层限制，非本层可修）**：现象——
 *         `XnStockModel_TrimColumn` 把该列的 `topZ` 与 `floorZ` **同时**置为
 *         截断面高度 ⇒ 截断后 `capThk == 0`，模型**无法表达"已加工到某面、
 *         其上还剩一层薄料"**。后果——实测回写把残余厚度记在 **`topZ`**（残余
 *         柱顶 = 基准面 + 实测残余厚度）上，而 `capThk` 恒为 0；下游若只读
 *         `capThk` 会看不到残余。待裁：是否给 `XnStockModel` 追加"目标面"字段
 *         （**不得插入**），或由 L5 另立"只抬基准面、不压柱顶"的列写入面。
 *      ⑤ **回填方向不可表达**：L5 的残料推进是**单向**的（明写拒绝"高于已推进
 *         到的高度"）⇒ 实测残余柱顶**高于**模型现有顶面时**无法表达**，本实现
 *         **报错**（不静默忽略、不改写模型）。这意味着"实测比模型多留了料"这一
 *         情形当前**写不进去**。待裁：L5 是否需要一个显式的"回填/修正"面。
 *      ⑥ **XK 几何未接入**：本层**不依赖**几何——回写只做**列级**更新，不做
 *         区域级余量判定，故**无诚实桩**：本文件不返回 XN_NOT_IMPLEMENTED。
 *      ⑦ **入参不带分区标识 ⇒ 只能校验"调用方声明的分区"**（rev3，2026-10-20，
 *         W46）：现象——`XnProbeResult` 与 `XnStockModel` 均**无分区字段** ⇒
 *         "结果集 / 残料模型属别的分区"在本层**无法**校验。处置——校验**能**校
 *         验的那一件：调用方声明的 `part` 与**本线程绑定的分区**一致
 *         （`sCheckPartition`）⇒ 跨区串用被拒（`XN_WRONG_PARTITION`）；**不**
 *         伪造恒真的归属检查。待裁——`XnStockModel` 追加 `part` 字段或提供带
 *         句柄的残料访问面（与 `src/Sim/Material.cpp` 缺口 ④ 同源）。
 *      ⑧ **`arena` 形参对"分配"而言是契约冗余**（rev3，2026-10-20，W46）：现象
 *         ——`Probe.h` 写"模型数据在其中分配"，但本入口**只就地更新既有模型**、
 *         **不分配任何东西**（`XnProbe_Result_Create` 才分配，且它**已经**用
 *         `arena` 分配）。处置——把 `arena` 兑现为**空指针校验**（头 `@retval`
 *         已列"空指针 ⇒ `XN_BAD_PARAM`"）⇒ 形参**不再是被忽略的废参数**。待裁
 *         ——下一版公共头宜**删除**该形参，或把角色写死为"残料模型所在 Arena；
 *         本入口不向其分配"（公共头为负责人路权，本组只报不改）。
 *      ⑨ **第三类浮点入参（D-94）**：本层的浮点入参**全部藏在结构体指针里**
 *         （`XnProbeSample` 的 5 个 `double`；本层**不涉及** `XnResolveCtx`）
 *         ⇒ 门禁按 `(入口, 字段)` 枚举本层 9 个键。处置：
 *         · `XnProbe_Result_Create`（rev4，W92）：**落地入口**逐字段拒非有限值
 *           ⇒ 非有限 ⇒ `XN_BAD_PARAM`（置于任何分配与落笔之前）；
 *         · `XnProbe_Result_Summary`（rev4，W92）：**偏差统计**读 `measured` /
 *           `nominal` ⇒ 非有限 ⇒ `XN_BAD_PARAM`（失败时 `out` 逐字节未改写）；
 *         · `XnProbe_ApplyMeasured`：**既有守卫已覆盖**（残料类采样的 `pt` /
 *           `measured` / `nominal`）⇒ 判据与错误码原样保留；
 *         · `XnProbeResult.accuracy`：**本层两个消费入口都不读它**（设备标称
 *           精度是元数据，不参与任何判据或算术）⇒ `NA`（不判；对不读的字段
 *           做非有限校验属**过度校验**）。
 *         **哨兵记录（`XN_PROBE_NONE`）不判**：其浮点字段不承载语义且无入口
 *         读取 ⇒ 判它属过度校验（会误拒"尚未填写"的占位记录）。
 *      ⑩ **追加式新入口 `XnProbe_ApplyMeasuredFloor`（rev5，2026-10-21，W150）**：
 *         现象——`XnProbe_ApplyMeasured` **只消费** `XN_PROBE_RESIDUAL`（材料去除
 *         口径）⇒ `XN_PROBE_SURFACE` / `XN_PROBE_TOOL` 被**静默忽略** ⇒ 仓内
 *         **没有"抬高基准面"的消费路径**（`XnStockModel_SetFloor` 零生产调用方）。
 *         处置——**追加式新入口**（+1 公共符号 ⇒ **ABI 基线由负责人重拍**；既有
 *         `ApplyMeasured` 的语义**一个字未改** ⇒ 零 ABI 破坏、不触发 D-153 ③）：
 *         `XN_PROBE_SURFACE` 的**实测面位置**逐列写成该列的**本地已加工基准面 F**
 *         （`XnStockModel_SetFloor` 语义 ⇒ **只写 F**，T / B / `machined` /
 *         体积账一概不动）⇒ **与 `ApplyMeasured` 是两件事、不可互相替代**
 *         （两个写面混写 ⇒ 体积账与基准面语义纠缠 + 半写风险）。
 *         **两段式**（先全量校验、后落笔）⇒ 失败时 `stock` **逐字节未改写**；
 *         **同列矛盾在校验段判**（否则落笔段的第二次抬高会因 `z < F` 被拒 ⇒ 半写）。
 *         **来源本入口自己改**（`SetFloor` 只写 F、不改来源）⇒ 落笔后显式置
 *         `XN_STOCKSRC_MEASURED`；**预测来源的模型须拒**（实测不得覆盖预测）。
 *         **口径待裁**：`XN_PROBE_SURFACE` 的 `measured` = **绝对面位置**这一读法
 *         **冻结头未写死**（据 `Probe.h` 字段注释 + 10 篇 §3 推断）⇒ 已在交付报告
 *         登记为待裁项（改动只落在本文件的一处取值上）。
 *         **零消费者**：本入口在本波**无生产调用方** ⇒ **不是"功能已交付"**。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、core/thread、math/pos、geomprep/geomset、
 *           setup/setup、setup/stockquery（残料列级查询面与写入面）、plan/probe
 *  导出:   XnProbe_Result_Create、XnProbe_ApplyMeasured、XnProbe_ApplyMeasuredFloor、
 *           XnProbe_Result_Summary
 *  不变量: 探测结果必带来源标识与设备标称精度；实测回写**只**在残料模型带来源
 *          标记后启用（预测来源的模型不得被贴权威标签——须从毛坯重建）；
 *          回写**失败不留半写状态**（先全量校验、后落笔）
 *  线程:   ctx-confined（纯数据；无状态、无锁、无全局量；分区校验只读线程绑定
 *          关系，不取全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev6  W198：清掉 `XnProbeSample.kind` 的**全部读点**（D-109 ③）——
 *                    `XnProbeSample` 是**公共结构体**、宿主**可以**构造（入口
 *                    `XnProbe_Result_Create` 收 `const XnProbeSample*`）⇒ 其枚举
 *                    字段属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的
 *                    守卫**自身**成了缺陷。处置：新增本 TU 的 `sEnumRaw`
 *                    （`memcpy` 只拷**对象表示**、**不做**枚举转换 ⇒ 对越界值安全；
 *                    形参取 **const 引用** ⇒ 调用点**不触发** lvalue-to-rvalue
 *                    转换）⇒ **13 处**读点（`kind` 字段）一律改**按位取值**再
 *                    **按整数值**比（`XN_PROBE_NONE` / `XN_PROBE_RESIDUAL` /
 *                    `XN_PROBE_SURFACE`）。**值域集合、拒绝集合与错误码一字未动**
 *                    （D-102 ①：哨兵记录仍**不判**浮点、仍只拒非有限值、仍报
 *                    `XN_BAD_PARAM`）⇒ **合法路径逐位不变**。**零 ABI**：公共头
 *                    **一字未动**（本波**未**改任何公共头）。
 *      2026-10-21  rev5  W150：**追加式新入口** `XnProbe_ApplyMeasuredFloor`
 *                    （把**实测面**回写为残料的**本地已加工基准面 F**，走
 *                    `XnStockModel_SetFloor` 语义）：**+1 公共符号** ⇒ **ABI
 *                    基线须由负责人重拍**；既有 `XnProbe_ApplyMeasured` 的语义
 *                    **一个字未改**（两个写面**不可互相替代** ⇒ 不混写）；两段式
 *                    ⇒ 失败时 `stock` 逐字节未改写；同列矛盾在校验段判；来源由
 *                    本入口自己置实测（预测来源须拒）；零结构体变更 ⇒ 零破坏性
 *                    变更（不触发 D-153 ③）
 *      2026-10-20  rev4  W92：第三类浮点入参（D-94）——`XnProbe_Result_Create`
 *                    逐字段拒非有限采样值（`measured` / `nominal` / `pt.x` /
 *                    `pt.y` / `pt.z`，**哨兵记录不判**）⇒ `XN_BAD_PARAM`，置于
 *                    任何分配与落笔之前；`XnProbe_Result_Summary` 拒非有限
 *                    `measured` / `nominal` ⇒ `XN_BAD_PARAM`，失败时 `out`
 *                    逐字节未改写；`XnProbeResult.accuracy` 本层**不读** ⇒ 不判
 *      2026-10-20  rev3  W46：`part` 兑现为**分区校验**（跨区 ⇒
 *                    `XN_WRONG_PARTITION`）；`arena` 按头注兑现为**空指针校验**
 *                    （本入口不分配模型数据 ⇒ 该形参对分配而言是契约冗余）
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：探测结果集 / 偏差统计 /
 *                         实测回写诚实桩）
 *      2026-10-20  rev2  实测回写**改判为真实实现**（负责人裁决 D-44）：残料类
 *                         采样逐点转成列级残料更新，来源置实测、`predicted` 恒
 *                         为 0，失败不留半写状态；登记口径与 L5 模型层限制
 *============================================================================*/

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Plan/Probe.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

namespace {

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

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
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

// ── 分区校验：调用方声明的分区必须就是本线程当前所在的分区 ─────────────────
//
// **本层能校验的是什么**：本层的两个入口都是**纯数据**（探测结果集落进 Arena、
// 实测回写就地更新残料模型），**入参里没有任何带分区标识的实体**（`XnProbeResult`
// 与 `XnStockModel` 都不带分区字段）⇒ "实体属别的分区"这一句**无法**在本层直接
// 校验（见文件头缺口 ⑦）。**能**校验的是"调用方声明的 `part`"与"**本线程绑定
// 的分区**"是否一致——这正是 `XN/Core/Thread.h` 冻结的**跨区引用唯一拦截点**
// （`XnThread_CheckPartition`：各层入口的 `@retval XN_WRONG_PARTITION` 均由它
// 兑现），与 D-58 策略引用、D-69 刀具引用同族。
//
// **未绑定分区时不报"跨区"**：无分区上下文 ⇒ 不存在跨区串用的事实 ⇒ 报"跨分区"
// 是**假断言**（与 D-59 同源的纪律：不可知就报不可知，不报"没有"）。**已绑定**
// 分区时则严格比对，不符即 `XN_WRONG_PARTITION`。
//
// **本辅助与 `src/Sim/Material.cpp` 的同名件逐字同义**：L11 与 L9 之间无共享
// 私有头的机制（公共头冻结，私有头不属本组归属）⇒ 两处各存一份（同 `Sim` 层
// 内 `Time.cpp` / `Sim.cpp` 的同款做法）。
XnStatus sCheckPartition(int32_t part)
{
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* bound = nullptr;
    const XnStatus st = XnThread_Current(&bound);
    if (st != XN_OK) {
        return st;
    }
    if (bound == nullptr) {
        return XN_OK;                          // 无分区上下文 ⇒ 无跨区声明可违反
    }
    return XnThread_CheckPartition(bound, part);
}

// ── 探测采样的浮点守卫（第三类浮点入参，D-94）──────────────────────────────
//
// `XnProbeSample` 的 5 个 `double`：`measured` / `nominal` / `pt.x` / `pt.y` /
// `pt.z`（头注：实测值 / 名义值 / 测点位置，mm）。
//
// **哨兵记录不判**：`XN_PROBE_NONE` = "哨兵：未分类（非有效记录）"⇒ 它的浮点
// 字段**不承载语义**，且**两个消费入口都不读它**（`XnProbe_Result_Summary`
// 跳过 `XN_PROBE_NONE`；`XnProbe_ApplyMeasured` 只处理 `XN_PROBE_RESIDUAL`）
// ⇒ 对哨兵记录做非有限校验属**过度校验**（会误拒"尚未填写"的占位记录）。
//
// **只判非有限**（D-107）：`measured = 0`（零残余厚度）、`nominal = 0`（零留量）
// 都是**合法值** ⇒ 不判 0 / 负值，只判 NaN / ±Inf；不夹值、不换缺省。
bool sProbeSampleFinite(const XnProbeSample* sm)
{
    return isfinite(sm->measured) && isfinite(sm->nominal) &&
           isfinite(sm->pt.x) && isfinite(sm->pt.y) && isfinite(sm->pt.z);
}

}  // namespace

// ── 构造一次探测的结果集（纯数据落地，不接设备）──────────────────────────
extern "C" XnStatus XnProbe_Result_Create(int32_t part, const XnProbeSample* samples,
                                          int32_t n, const char* source, double accuracy,
                                          XnArena* arena, XnProbeResult** out)
{
    if (arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (source == nullptr || source[0] == '\0') {
        return XN_BAD_PARAM;                // 来源标识不得为空（不可采信的数据）
    }
    if (!isfinite(accuracy) || accuracy <= 0.0) {
        return XN_BAD_PARAM;                // 设备标称精度须为正
    }
    if (n < 0 || (samples == nullptr && n > 0)) {
        return XN_BAD_PARAM;
    }
    /* 分区校验（**先于任何分配**）：调用方声明的分区必须就是本线程当前所在的
     * 分区；跨区 ⇒ `XN_WRONG_PARTITION`（见 `sCheckPartition`）。*/
    const XnStatus stPart = sCheckPartition(part);
    if (stPart != XN_OK) {
        return stPart;                        // 失败路径不改写调用方出参
    }

    /* ── 第三类浮点入参（D-94）：采样的 5 个 double 经**结构体指针**到达 ──────
     * 本入口是宿主采样数据进入引擎的**唯一入口**（纯数据落地）⇒ 非有限值在此
     * 拦下，**不夹值、不换缺省、不静默丢弃**：
     *   · `measured = NaN` 落地后，`XnProbe_Result_Summary` 的偏差
     *     `|measured − nominal|` 为 NaN ⇒ `meanDeviation` 为 NaN 而入口**报成功**
     *     ⇒ 下游拿 NaN 与任何值比较恒为 false ⇒ **静默答错**；
     *   · `pt.x = NaN` 落地后，`XnProbe_ApplyMeasured` 的列坐标算成 NaN ⇒
     *     列下标不可复算 ⇒ 同列冲突检测失效。
     * **哨兵记录（`XN_PROBE_NONE`）不判**（见 `sProbeSampleFinite` 的注记）。
     * 校验置于**任何分配与落笔之前** ⇒ 失败时 `*out` 未改写、Arena 配额未消耗。*/
    for (int32_t i = 0; i < n; ++i) {
        if (sEnumRaw(samples[i].kind) == XN_PROBE_NONE) {   // **按位取值**（不读枚举值）
            continue;                         // 哨兵记录：字段不承载语义（不判）
        }
        if (!sProbeSampleFinite(&samples[i])) {
            return XN_BAD_PARAM;              // 形态非法：NaN / ±Inf
        }
    }

    XnProbeSample* copy = nullptr;
    if (n > 0) {
        const XnStatus stCopy = sAllocArray<XnProbeSample>(arena, n, &copy);
        if (stCopy != XN_OK) {
            return stCopy;                  // XN_OOM
        }
        memcpy(copy, samples, static_cast<size_t>(n) * sizeof(XnProbeSample));
    }

    /* 来源标识归入 Arena：结果集的生命周期随 Arena，来源串须同寿。*/
    const size_t srcLen = strlen(source);
    char* srcCopy = nullptr;
    const XnStatus stSrc = sAllocArray<char>(arena, static_cast<int64_t>(srcLen) + 1,
                                             &srcCopy);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    memcpy(srcCopy, source, srcLen + 1u);

    XnProbeResult* res = nullptr;
    const XnStatus stRes = sAllocArray<XnProbeResult>(arena, 1, &res);
    if (stRes != XN_OK) {
        return stRes;
    }
    res->structSize = static_cast<int32_t>(sizeof(XnProbeResult));
    res->nSamples = n;
    res->samples = copy;
    res->source = srcCopy;
    res->accuracy = accuracy;
    *out = res;
    return XN_OK;
}

// ── 把实测残料回写进残料模型（**rev2 真实实现**：负责人裁决 D-44）─────────
//
// **不是诚实桩了**：rev1 的"不实现"理由（残料模型无来源字段）已由 D-15 rev2
// 关闭（`source` 三态已落地），而真正的阻塞——**写入面的调用方限定**——已由
// D-44 放宽为"L9 残料更新路径 **与** L11 实测回写路径"（`Setup/StockQuery.h`
// rev2，纯注释改动，零 ABI）。列级写入面一直都在：
// `XnStockModel_TrimColumn` / `_MarkMachinedColumn` / `_SetSource`。
//
// **采用的口径（冻结头未写死，如实登记）**：
//   · `XN_PROBE_RESIDUAL` 采样的 `measured` = **该测点处残余材料的厚度**（mm）
//     ——即"基准面之上还剩多少料"（12 篇 §3 的残料三态里"实测回写"是精度最高的
//     一条，量的正是残余厚度）。`nominal` = **理论留量**（mm，与 `measured`
//     **同量纲** ⇒ `XnProbe_Result_Summary` 的偏差 `measured − nominal` 有意义：
//     正值 = 比计划多留了料）。
//   · 该列的**已加工基准面**取**模型中该列当前记录的基准面**
//     （`XnStockQuery_Probe.floorZ`）——测量量的是"基准面之上剩多少"，基准面本身
//     是**已有**信息，不在本次测量里。冻结头未规定该基准面从哪来，此处取模型
//     的既有记录（**唯一**无需几何、无需猜测的来源）。
//   · ⇒ 该列**残余柱顶** = `floorZ + measured`；写入
//     `XnStockModel_TrimColumn(model, x, y, floorZ + measured)` ⇒ 该列材料被截到
//     实测高度。**`topZ` 反映实测值** = 基准面 + 实测残余厚度。
//   · `XnStockModel_MarkMachinedColumn` **按需**调用：当本次截断**确实切掉了
//     材料**（目标高度低于该列原顶面）时标记——"被切削过"是清根资格的前提
//     （06 篇 §4.5），而没有发生切削的列不该被贴上该标记（那是伪造权威）。
//
// **失败不留半写状态**（`stock` 是就地更新的入参）：实现分**两段**——
//   ① **校验段**：逐个采样校验（数值合法、列存在、截断合法、同列不矛盾），
//      **一个字节都不写**；② **落笔段**：全部校验通过后才依次截列、标记、置来源。
//      半写残料比不写更危险：它既不预测也不权威，却看不出异常。
//
// **不接设备**：12 篇 §6 排除的是"在机测量闭环"（设备驱动与测量协议属 MES /
// 产线层）。宿主从设备读出数据 → `XnProbe_Result_Create` 落地 → 本入口回写，
// 这条链在本引擎内是完整的；待建的只有设备驱动。
extern "C" XnStatus XnProbe_ApplyMeasured(int32_t part, XnStockModel* stock,
                                          const XnProbeResult* meas, XnArena* arena)
{
    if (stock == nullptr || meas == nullptr || arena == nullptr) {
        return XN_BAD_PARAM;                    // 空指针（含 arena：模型数据在其内）
    }
    /* 分区校验（**先于任何落笔**）：调用方声明的分区必须就是本线程当前所在的
     * 分区；跨区 ⇒ `XN_WRONG_PARTITION`（见 `sCheckPartition`）。失败路径
     * **不改写** `stock`（回写是就地更新，半写比不写更危险）。*/
    const XnStatus stPart = sCheckPartition(part);
    if (stPart != XN_OK) {
        return stPart;
    }
    if (meas->structSize != static_cast<int32_t>(sizeof(XnProbeResult))) {
        return XN_BAD_PARAM;
    }
    if (meas->nSamples < 0 || (meas->samples == nullptr && meas->nSamples > 0)) {
        return XN_BAD_PARAM;                    // 采样数与数组不一致
    }

    /* ① 来源闸门（L5 纪律）：**预测来源的模型不得被贴权威标签**——实测回写是
     *    权威更新，预测模型必须**从毛坯重建**（`XnStockModel_Create`）后再来。
     *    否则"上层再也显示不出未经仿真验证"这件事就不可逆了（06 篇 §4.6）。*/
    XnStockSource src = XN_STOCKSRC_NONE;
    if (XnStockQuery_Source(stock, &src) != XN_OK) {
        return XN_BAD_PARAM;
    }
    if (src == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                    // 须从毛坯重建模型后再回写
    }

    /* ② 模型能力视图（网格尺寸 ⇒ 列下标可复算，用于同列冲突检测）。*/
    XnStockModelInfo info;
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    if (XnStockQuery_Info(stock, &info) != XN_OK) {
        return XN_BAD_PARAM;
    }
    if (!(info.cellXY > 0.0)) {
        return XN_BAD_PARAM;                    // 非本实现创建的模型
    }

    /* ③ 残料采样计数：无残料类采样 ⇒ 本入口无事可做（契约列为失败）。*/
    int32_t nResidual = 0;
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        if (sEnumRaw(meas->samples[i].kind) == XN_PROBE_RESIDUAL) {   // **按位取值**
            ++nResidual;
        }
    }
    if (nResidual == 0) {
        return XN_BAD_PARAM;                    // 无残料类采样
    }

    /* ── 校验段（**不写任何东西**）───────────────────────────────────────────
     * 逐个残料采样：① 数值合法；② 列存在（可查）；③ 截断合法（不得回填）；
     * ④ 同一列不得出现互相矛盾的量值。任一不通过 ⇒ 整体失败且 `stock` 原样。*/
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        const XnProbeSample& sm = meas->samples[i];
        if (sEnumRaw(sm.kind) != XN_PROBE_RESIDUAL) {   // **按位取值**（不读枚举值）
            continue;                           // 只处理残料类采样
        }
        if (!isfinite(sm.pt.x) || !isfinite(sm.pt.y) || !isfinite(sm.pt.z)) {
            return XN_BAD_PARAM;                // 测点位置非有限值
        }
        if (!isfinite(sm.measured) || sm.measured < 0.0) {
            return XN_BAD_PARAM;                // 残余厚度非法（负厚 = 材料凭空）
        }
        if (!isfinite(sm.nominal)) {
            return XN_BAD_PARAM;                // 理论留量非有限值
        }
        XnStockProbe probe;
        probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        if (XnStockQuery_Probe(stock, sm.pt.x, sm.pt.y, &probe) != XN_OK) {
            return XN_BAD_PARAM;                // 列坐标越界 / 模型不可查
        }
        const double target = probe.floorZ + sm.measured;
        if (target > probe.topZ) {
            /* 实测残余柱顶**高于**模型现有顶面 ⇒ 需要"回填"（残料凭空长回去）。
             * L5 的残料推进是**单向**的（`XnStockModel_TrimColumn` 明写拒绝回填），
             * 故此处**报错**——不静默忽略、也不改写模型。*/
            return XN_BAD_PARAM;
        }
        /* 同一列的多个残料采样：量值必须一致。L5 的列推进在一条列上只能落到
         * 一个高度（第二次推进必然违反单调性）⇒ 量值矛盾即**不可表达**，
         * 按"不可表达一律报错"处置（**不取均值、不挑一个**）。*/
        const int32_t ci = static_cast<int32_t>(std::floor((sm.pt.x - info.bbMin.x) /
                                                           info.cellXY));
        const int32_t cj = static_cast<int32_t>(std::floor((sm.pt.y - info.bbMin.y) /
                                                           info.cellXY));
        for (int32_t j = 0; j < i; ++j) {
            const XnProbeSample& other = meas->samples[j];
            if (sEnumRaw(other.kind) != XN_PROBE_RESIDUAL) {   // **按位取值**
                continue;
            }
            const int32_t oi = static_cast<int32_t>(
                std::floor((other.pt.x - info.bbMin.x) / info.cellXY));
            const int32_t oj = static_cast<int32_t>(
                std::floor((other.pt.y - info.bbMin.y) / info.cellXY));
            if (oi == ci && oj == cj && other.measured != sm.measured) {
                return XN_BAD_PARAM;            // 同列量值矛盾
            }
        }
    }

    /* ── 落笔段（全部校验通过 ⇒ 此处不再失败）───────────────────────────────*/
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        const XnProbeSample& sm = meas->samples[i];
        if (sEnumRaw(sm.kind) != XN_PROBE_RESIDUAL) {   // **按位取值**（不读枚举值）
            continue;
        }
        XnStockProbe probe;
        probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        if (XnStockQuery_Probe(stock, sm.pt.x, sm.pt.y, &probe) != XN_OK) {
            return XN_BAD_PARAM;                // 理论上不可达（校验段已查过）
        }
        const double target = probe.floorZ + sm.measured;
        const XnStatus stTrim = XnStockModel_TrimColumn(stock, sm.pt.x, sm.pt.y,
                                                         target);
        if (stTrim != XN_OK) {
            return stTrim;                      // 理论上不可达（校验段已查过）
        }
        if (target < probe.topZ) {
            /* 本次**确实切掉了材料** ⇒ 该列被切削过 ⇒ 有清根资格（06 篇 §4.5）。*/
            const XnStatus stMark = XnStockModel_MarkMachinedColumn(stock, sm.pt.x,
                                                                    sm.pt.y);
            if (stMark != XN_OK) {
                return stMark;                  // 理论上不可达（非预测来源）
            }
        }
    }
    /* 来源置"实测回写"（三态之一）；`predicted` 是它的派生量 ⇒ 恒为 0。*/
    const XnStatus stSrc = XnStockModel_SetSource(stock, XN_STOCKSRC_MEASURED);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    return XN_OK;
}

// ── 把实测面回写为残料的**本地已加工基准面**（追加式新入口）─────────────────
//
// **两个写面不可互相替代**（`Setup/StockQuery.h` rev9 / D-180 ③）：
//   · `XnProbe_ApplyMeasured` = **材料去除口径**（`XN_PROBE_RESIDUAL` ⇒
//     `XnStockModel_TrimColumn` ⇒ T / F / B 同步下移、**体积账扣减**）；
//   · 本入口 = **基准面口径**（`XN_PROBE_SURFACE` ⇒ `XnStockModel_SetFloor`
//     ⇒ **只写 F**，T / B / `machined` / 体积账**一概不动**）。
// ⇒ **一个入口只做一种写面**：两者混写会让"体积账"与"基准面"语义纠缠，且
// **半写**风险上升（两个写面的守卫不同 ⇒ 一个过、一个不过 ⇒ 模型改了一半）。
// ⇒ **既有 `XnProbe_ApplyMeasured` 的语义一个字未改**（追加式，零 ABI 破坏）。
//
// **采用的口径（冻结头未写死，如实登记）**：
//   · `XN_PROBE_SURFACE` 采样的 `measured` = **实测面位置（绝对 Z，工件系 mm）**
//     ——它回答的是"该列已加工到哪个面" ⇒ 直接作为 `SetFloor` 的 `z`。
//     `nominal` = **理论面位置**（同量纲 ⇒ 偏差 `measured − nominal` 有意义）。
//   · **待裁**：冻结头未写死 `XN_PROBE_SURFACE` 的 `measured` 是"面位置"还是
//     "厚度"；本实现按 10 篇 §3（实测回写 = 来源标记）与 `Probe.h` 的字段注释
//     取"**面位置**"（与 `ApplyMeasured` 的"残余厚度"口径**互斥**）⇒ 若上游约定
//     改口，改动只落在本文件的一处取值上。
//
// **失败不留半写状态**（`stock` 是就地更新的入参）：实现分**两段**——
//   ① **校验段**：逐个采样校验（浮点有限、列在界内、目标高度落在 [F, T] 内、
//      **同列量值不矛盾**），**一个字节都不写**；② **落笔段**：全部校验通过后
//      才逐列抬高基准面，最后置来源。
//   **同列矛盾必须在校验段判**：若放任到落笔段，同列的第二个 `SetFloor` 会因
//   `z < F`（第一次已把 F 抬高到 z）被拒 ⇒ 模型改了一半 ⇒ **半写**。
//   （口径照抄既有 `ApplyMeasured`：矛盾即**不可表达** ⇒ 报错，**不取均值、不挑一个**。）
//
// **来源归属**：**本入口自己改**——`SetFloor` 只写 F、**不改来源** ⇒ 落笔成功后
// 显式置 `XN_STOCKSRC_MEASURED`（`predicted` 是它的派生量 ⇒ 恒为 0）。**预测来源
// 的模型须拒**（`XN_BAD_PARAM`，须从毛坯重建）——**实测不得覆盖预测**（那会让
// 预测与实测混账）；该闸门**先于任何落笔**判。
//
// **确定性（P6）**：遍历按**索引升序**；同列判定用**整数列下标**（不依赖哈希表
// 迭代序）；无并行、无全局量 ⇒ 同输入两次**逐位相同**。
extern "C" XnStatus XnProbe_ApplyMeasuredFloor(int32_t part, const XnProbeSample* samples,
                                               int32_t n, XnStockModel* stock)
{
    if (stock == nullptr || samples == nullptr || n < 1) {
        return XN_BAD_PARAM;                    // 空指针 / 采样数与数组长度不一致
    }
    /* 分区校验（**先于任何落笔**）：调用方声明的分区必须就是本线程当前所在的
     * 分区；跨区 ⇒ `XN_WRONG_PARTITION`（见 `sCheckPartition`）。失败路径
     * **不改写** `stock`（回写是就地更新，半写比不写更危险）。*/
    const XnStatus stPart = sCheckPartition(part);
    if (stPart != XN_OK) {
        return stPart;
    }
    /* ① 来源闸门（L5 纪律）：**预测来源的模型不得被贴权威标签**——实测回写是
     *    权威更新，预测模型必须**从毛坯重建**（`XnStockModel_Create`）后再来。
     *    否则"上层再也显示不出未经仿真验证"这件事就不可逆了（06 篇 §4.6）。*/
    XnStockSource src = XN_STOCKSRC_NONE;
    if (XnStockQuery_Source(stock, &src) != XN_OK) {
        return XN_BAD_PARAM;
    }
    if (src == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                    // 须从毛坯重建模型后再回写
    }
    /* ② 模型能力视图（网格尺寸 ⇒ 列下标可复算，用于越界判定与同列冲突检测）。*/
    XnStockModelInfo info;
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    if (XnStockQuery_Info(stock, &info) != XN_OK) {
        return XN_BAD_PARAM;
    }
    if (!(info.cellXY > 0.0)) {
        return XN_BAD_PARAM;                    // 非本实现创建的模型
    }
    /* ③ 表面类采样计数：无表面类采样 ⇒ 本入口无事可做（契约列为失败）。*/
    int32_t nSurface = 0;
    for (int32_t i = 0; i < n; ++i) {
        if (sEnumRaw(samples[i].kind) == XN_PROBE_SURFACE) {   // **按位取值**
            ++nSurface;
        }
    }
    if (nSurface == 0) {
        return XN_BAD_PARAM;                    // 无表面类采样
    }

    /* ── 校验段（**不写任何东西**）───────────────────────────────────────────
     * 逐个表面类采样：① 浮点有限；② 列在界内；③ 目标高度落在该列的 [F, T] 内；
     * ④ 同一列不得出现互相矛盾的量值。任一不通过 ⇒ 整体失败且 `stock` 原样。*/
    for (int32_t i = 0; i < n; ++i) {
        const XnProbeSample& sm = samples[i];
        if (sEnumRaw(sm.kind) != XN_PROBE_SURFACE) {   // **按位取值**（不读枚举值）
            continue;                           // 只处理表面类采样
        }
        /* 有限性：**沿用族内口径**（`sProbeSampleFinite`：本入口消费的采样上的
         * 5 个浮点字段逐个判非有限 ⇒ `NaN` / `±Inf` 一律拒，不夹值、不换缺省）。*/
        if (!sProbeSampleFinite(&sm)) {
            return XN_BAD_PARAM;                // 被读浮点非有限
        }
        /* 列下标：**抄 `src/Setup/StockQuery.cpp` 的 `locateColumn` 同款换算**
         * （`floor((x − bbMin.x) / cellXY)`）——残料内部表示的公共摘要 `head` 是
         * `XnStockModel` 的**首成员** ⇒ `info.bbMin` 与内部 `head.bbMin` 是
         * **同一块内存** ⇒ 本入口算出的下标与写面（`SetFloor`）**必然一致**。
         * 边界判定在 double 空间完成 ⇒ 不越界转换。*/
        const double fi = std::floor((sm.pt.x - info.bbMin.x) / info.cellXY);
        const double fj = std::floor((sm.pt.y - info.bbMin.y) / info.cellXY);
        if (!(fi >= 0.0 && fi < static_cast<double>(info.nx))) {
            return XN_BAD_PARAM;                // 列坐标越界（X）
        }
        if (!(fj >= 0.0 && fj < static_cast<double>(info.ny))) {
            return XN_BAD_PARAM;                // 列坐标越界（Y）
        }
        /* 该列当前的 F（本地已加工基准面）与 T（残料顶）——与写面读的是同一列。*/
        XnStockProbe probe;
        probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
        if (XnStockQuery_Probe(stock, sm.pt.x, sm.pt.y, &probe) != XN_OK) {
            return XN_BAD_PARAM;                // 模型不可查
        }
        const double z = sm.measured;           // 实测面位置（绝对 Z）
        if (z < probe.floorZ) {
            /* 实测面**低于**该列当前基准面 ⇒ 基准面只能升不能降 ⇒ 不可表达
             * ⇒ 报错（**不自动修正**，AGENTS.md §3.3）。*/
            return XN_BAD_PARAM;
        }
        if (z > probe.topZ) {
            /* 实测面**高于**该列残料顶面 ⇒ 等于凭空造出一段材料 ⇒ 不可表达
             * ⇒ 报错（不静默忽略、不改写模型）。*/
            return XN_BAD_PARAM;
        }
        /* 同一列的多个表面采样：量值必须一致。一条列上只能落到一个基准面高度
         * ⇒ 量值矛盾即**不可表达**，按"不可表达一律报错"处置（**不取均值、
         * 不挑一个**）——**必须在校验段判**，否则落笔段的第二次抬高会因
         * "低于当前基准面"被拒 ⇒ **半写**。*/
        for (int32_t j = 0; j < i; ++j) {
            const XnProbeSample& other = samples[j];
            if (sEnumRaw(other.kind) != XN_PROBE_SURFACE) {   // **按位取值**
                continue;
            }
            const double oi = std::floor((other.pt.x - info.bbMin.x) / info.cellXY);
            const double oj = std::floor((other.pt.y - info.bbMin.y) / info.cellXY);
            if (oi == fi && oj == fj && other.measured != sm.measured) {
                return XN_BAD_PARAM;            // 同列量值矛盾
            }
        }
    }

    /* ── 落笔段（全部校验通过 ⇒ 此处不再失败）───────────────────────────────*/
    for (int32_t i = 0; i < n; ++i) {
        const XnProbeSample& sm = samples[i];
        if (sEnumRaw(sm.kind) != XN_PROBE_SURFACE) {   // **按位取值**（不读枚举值）
            continue;
        }
        /* 逐列抬高**本地已加工基准面 F**：只写 F ⇒ 残料顶面、该列自身切到的
         * 最低面、`machined` 标记、材料与体积账**一概不动**。
         * 同列的重复采样（量值一致）在这里是**幂等**的（`z == F` ⇒ 无副作用）。*/
        const XnStatus stFloor = XnStockModel_SetFloor(stock, sm.pt.x, sm.pt.y,
                                                       sm.measured);
        if (stFloor != XN_OK) {
            return stFloor;                     // 理论上不可达（校验段已查过）
        }
    }
    /* 来源置"实测回写"（三态之一）；`predicted` 是它的派生量 ⇒ 恒为 0。
     * `SetSource` 只在"当前来源是预测"时拒绝权威标签——该态**已在上面拒绝**
     * ⇒ 此处必成功。*/
    const XnStatus stSrc = XnStockModel_SetSource(stock, XN_STOCKSRC_MEASURED);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    return XN_OK;
}

// ── 汇总一次探测结果的偏差统计（只覆盖非哨兵采样）─────────────────────────
extern "C" XnStatus XnProbe_Result_Summary(const XnProbeResult* meas, XnProbeSummary* out)
{
    if (meas == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnProbeSummary))) {
        return XN_BAD_PARAM;
    }
    if (meas->structSize != static_cast<int32_t>(sizeof(XnProbeResult))) {
        return XN_BAD_PARAM;
    }
    if (meas->nSamples < 0 || (meas->samples == nullptr && meas->nSamples > 0)) {
        return XN_BAD_PARAM;
    }

    /* ── 第三类浮点入参（D-94）：本入口真读的采样浮点 ────────────────────────
     * 偏差 = `|measured − nominal|` ⇒ 这两个字段经 `meas->samples`（**指针
     * 数组**）**间接**到达 ⇒ 门禁枚举不到 ⇒ 按**族级**登记（见
     * `tools/structfloat-audit.txt` 的 `XnProbeSample` 族级条目）。
     *
     * **危害（实测）**：`measured = NaN` ⇒ 偏差为 NaN ⇒ `dev > maxDev` 恒假 ⇒
     * `maxDeviation` **停在 0.0**（把"未知"报成"没有偏差"）且 `meanDeviation`
     * 为 **NaN**，而本入口**返回 `XN_OK`** ⇒ 下游拿 NaN 与任何值比较恒为 false
     * ⇒ **静默答错**（漏报 ⇒ 过切侧）。非有限 ⇒ `XN_BAD_PARAM`（不夹值、
     * 不换缺省）。
     *
     * **只判本入口真读的字段**：`measured` / `nominal`；`pt.*` 本入口**不读**
     * ⇒ 不判（对不读的字段做非有限校验属**过度校验**）。
     * **哨兵记录（`XN_PROBE_NONE`）不计入统计** ⇒ 其浮点字段本入口不读 ⇒ 不判。
     * 校验置于**任何落笔之前** ⇒ 失败时 `out` 逐字节未改写。*/
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        const XnProbeSample& sm = meas->samples[i];
        if (sEnumRaw(sm.kind) == XN_PROBE_NONE) {   // **按位取值**（不读枚举值）
            continue;                         // 哨兵采样不计入统计（也不判）
        }
        if (!isfinite(sm.measured) || !isfinite(sm.nominal)) {
            return XN_BAD_PARAM;              // 形态非法：NaN / ±Inf
        }
    }

    int32_t nResidual = 0;
    int32_t nSurface = 0;
    int32_t nCounted = 0;
    double maxDev = 0.0;
    double sumDev = 0.0;
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        const XnProbeSample& sm = meas->samples[i];
        if (sEnumRaw(sm.kind) == XN_PROBE_NONE) {   // **按位取值**（不读枚举值）
            continue;                       // 哨兵采样不计入统计
        }
        if (sEnumRaw(sm.kind) == XN_PROBE_RESIDUAL) {   // **按位取值**
            ++nResidual;
        } else if (sEnumRaw(sm.kind) == XN_PROBE_SURFACE) {   // **按位取值**
            ++nSurface;
        }
        const double dev = fabs(sm.measured - sm.nominal);
        if (dev > maxDev) {
            maxDev = dev;
        }
        sumDev += dev;
        ++nCounted;
    }
    out->nResidual = nResidual;
    out->nSurface = nSurface;
    out->maxDeviation = maxDev;
    out->meanDeviation = (nCounted > 0) ? (sumDev / static_cast<double>(nCounted)) : 0.0;
    return XN_OK;
}
