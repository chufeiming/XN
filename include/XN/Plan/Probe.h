/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Probe.h
 *  模块:   plan（L11 工艺规划） / probe（探测与在机补偿预留）
 *  职责:   探测数据契约与"实测残料"回写残料模型的接口（**回写入口为真实实现**；
 *          **待建的只有设备接入与协议本身**）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本期不做在机测量闭环（12 篇 §6，14 矩阵标 ✗）**：在机测量需要
 *      接测量机 / 探针与在机控制器，属 MES / 产线层。本头因此**如实标注**
 *      "设备接入待建"——但**数据落地与回写两条链在本引擎内是完整的**：
 *      宿主从设备读出数据 → `XnProbe_Result_Create` 落地 → `XnProbe_ApplyMeasured`
 *      回写残料模型。**待建的只有设备驱动与协议本身**。
 *      **rev2 订正（2026-10-20，负责人裁决 D-44）**：rev1 曾把
 *      `XnProbe_ApplyMeasured` 整体标为"本期仅定义接口、恒返回
 *      `XN_NOT_IMPLEMENTED`"。该结论的**唯一依据**（残料模型缺"来源"字段 ⇒
 *      实测与仿真不可区分）**已由 D-15 rev2 关闭**，故该结论**不再成立**，
 *      入口改为**真实实现**。真正排除在外的仍只是**在机测量闭环**本身。
 *
 *      **但它不是空头**：10 篇 §3 已定义残料模型的三条更新路径，而本头是
 *      第三条——**实测回写**（来源标记 + 精度最高）的承载点：
 *
 *          路径            触发        精度    `predicted` 标记
 *          预测更新        刀路生成     低          = 1
 *          仿真权威更新    L9 仿真      中高        = 0
 *          实测回写        在机测量     最高        = 0 + **来源标记**
 *
 *      实测回写的意义不是"更准的残料"，而是**工艺闭环的校准**：把"实际切掉
 *      了多少"与"预测切掉了多少"的偏差喂回去，模板与余量分配才有依据。
 *
 *      **一个曾经如实登记、现已关闭的缺口（rev2 订正，2026-10-20，负责人裁决 D-44）**：
 *        rev1 时 `XnStockModel` 只有 `predicted` 标志，**没有"来源"字段**——
 *        而 10 篇 §3 明确要求实测路径是"`predicted = 0` + 来源标记"。也就是说，
 *        rev1 时三类更新路径在残料模型里**只靠 `predicted` 一个布尔区分**，
 *        仿真更新与实测更新**不可区分**。
 *      该缺口**已由 D-15 rev2（2026-10-13）关闭**：`XnStockModel` 末尾已追加
 *      `source` 字段（`XnStockSource` 三态，定义在 `Setup/StockQuery.h`），
 *      `predicted` 降级为 `source` 的派生量。故**上述阻塞已不存在**。
 *      **rev2 的真实结论（订正）**：桩的真正原因**不是**残料模型无处可写——
 *        列级写入面（`XnStockModel_MarkMachinedColumn` / `XnStockModel_TrimColumn`）
 *        一直都在；而是**写入面的调用方限定**只写了 L9 残料更新路径，L11 的实测
 *        回写路径被挡在门外。经 D-44 放宽该限定后，`XnProbe_ApplyMeasured`
 *        **应当真实实现**（见该入口的契约）。
 *      **本期仍不做的不是本入口**：12 篇 §6 排除的是**在机测量闭环**（设备驱动与
 *        测量协议属 MES / 产线层），不是把已取得的数据回写进残料模型这件事。
 *        宿主从设备读出数据后经 `XnProbe_Result_Create` 落地，再经本入口回写——
 *        这条链在本引擎内**是完整的**。
 *
 *      **不做什么**：本层不接设备、不做在机补偿闭环、不判定成品面精度
 *      （10 篇 §7：网格精度不足以判 micrometer 级，交给在机测量）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、geomprep/geomset、setup/setup
 *  导出:   XnProbeKind、XnProbeSample、XnProbeResult、XnProbeSummary、
 *          XnProbe_Result_Create、XnProbe_ApplyMeasured、XnProbe_ApplyMeasuredFloor、
 *          XnProbe_Result_Summary
 *  不变量: 探测结果**必带来源标识与设备标称精度**（无来源的实测数据不可采信）；
 *          实测回写**只**经残料模型的写面落地（`XnProbe_ApplyMeasured` 走**材料去除**口径、
 *          `XnProbe_ApplyMeasuredFloor` 走**基准面**口径 ⇒ **两写面不可互相替代**）；
 *          两个回写入口**均为真实实现**，**不返回** `XN_NOT_IMPLEMENTED`；
 *          `XnProbe_ApplyMeasuredFloor` **拒收**来源为「预测」的残料模型（实测不得覆盖预测）
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev4  负责人（D-183 ③）：**订正三处与 rev2 自相矛盾的注记**——
 *                    ① 「职责」行曾写"（本期仅定义接口）"，而 rev2 已把
 *                    `XnProbe_ApplyMeasured` 改为**真实实现** ⇒ 订正为"回写入口为真实
 *                    实现；**待建的只有设备接入与协议本身**"；
 *                    ② 「不变量」段曾写"实测回写**只**在残料模型带来源标记的接口落地后
 *                    启用（**当前不启用**）"与"本期入口返回 `XN_NOT_IMPLEMENTED`，
 *                    **不产出**任何残料更新"——两行**均与 rev2 冲突**，且**与实现不符**
 *                    ⇒ 订正为「两入口均为真实实现、**不返回** `XN_NOT_IMPLEMENTED`；
 *                    两写面（材料去除 / 基准面）**不可互相替代**；
 *                    `XnProbe_ApplyMeasuredFloor` 拒收预测来源」；
 *                    **纯注释，零 ABI**
 *      2026-10-21  rev3  W150：**追加式新入口** `XnProbe_ApplyMeasuredFloor`
 *                    （把**实测面**回写为残料的**本地已加工基准面 F**，走
 *                    `XnStockModel_SetFloor` 语义）：**+1 公共符号** ⇒ **ABI
 *                    基线须由负责人重拍**；**既有 `XnProbe_ApplyMeasured` 的语义
 *                    一个字未改**（两个写面**不可互相替代** ⇒ 不混写）；零结构体
 *                    变更 ⇒ 零破坏性变更（不触发 D-153 ③）
 *      2026-10-20  rev2  W92：补**第三类浮点入参**的契约（D-94，纯注释、零
 *                    ABI）：`XnProbe_Result_Create` 拒非有限采样浮点字段、
 *                    `XnProbe_Result_Summary` 拒非有限 `measured` / `nominal`
 *                    ⇒ `XN_BAD_PARAM`（失败时出参未改写）；哨兵采样
 *                    （`XN_PROBE_NONE`）不判；`XnProbeResult.accuracy` 两个
 *                    消费入口都不读 ⇒ 不判
 *      2026-10-19  rev1  初版（阶段一：L11 工艺规划契约冻结；工艺规划组）
 *============================================================================*/
#ifndef XN_PLAN_PROBE_H
#define XN_PLAN_PROBE_H

#include <stdint.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Setup/Setup.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 探测采样类别 [EVOLVING]
typedef enum XnProbeKind {
    XN_PROBE_NONE     = 0,  ///< 哨兵：未分类（非有效记录）
    XN_PROBE_RESIDUAL = 1,  ///< 残料厚度实测（可回写残料模型）
    XN_PROBE_SURFACE  = 2,  ///< 表面偏差实测
    XN_PROBE_TOOL     = 3   ///< 刀具补偿实测（在机测量）
} XnProbeKind;

/// 单个探测采样点 [EVOLVING]
typedef struct XnProbeSample {
    XnVec3      pt;       ///< 测点位置（零件系，mm）
    double      nominal;  ///< 名义值（理论面位置 / 理论留量，mm）
    double      measured; ///< 实测值（mm）
    XnProbeKind kind;     ///< 采样类别
    int32_t     face;     ///< 所属面下标（-1 = 未知；取值域同 `XnGeomSet` 的面下标）
    XnFaceGroup group;    ///< 所属面的语义分组（`XN_FACEGRP_NONE` = 未分组）
} XnProbeSample;

/**
 * 一次探测的结果集 [EVOLVING]
 *
 *  @note **来源标识与设备精度是必填项**：没有来源的实测数据无法进闭环——
 *        三个月后没人说得清这批数据是哪台测量机、什么标称精度下测的。
 *        故本结构**不提供"无来源"的构造方式**。
 *  @note `face` 的取值域只在**同一个几何集内**有意义（`GeomSet.h` 的索引域
 *        约定）：几何集换了一个，相同的下标指向不同的面。
 */
typedef struct XnProbeResult {
    int32_t             structSize;  ///< 必须为 `sizeof(XnProbeResult)`；版本化打头
    int32_t             nSamples;    ///< 采样点数
    const XnProbeSample* samples;     ///< 采样数组（借用视图，随 Arena）
    const char*         source;      ///< 来源标识（测量机 / 探针 ID；借用视图）
    double              accuracy;    ///< 设备标称精度（mm）
} XnProbeResult;

/// 探测结果统计 [EVOLVING]
typedef struct XnProbeSummary {
    int32_t structSize;   ///< 必须为 `sizeof(XnProbeSummary)`；版本化打头
    int32_t nResidual;    ///< 残料类采样数
    int32_t nSurface;     ///< 表面类采样数
    double  maxDeviation; ///< 最大偏差绝对值（mm）
    double  meanDeviation;///< 平均偏差绝对值（mm）
} XnProbeSummary;

/**
 * @brief 构造一次探测的结果集。[STABLE]
 * @param[in]  part     所属分区号。
 * @param[in]  samples  采样数组（可空 = 空结果集）。
 * @param[in]  n        采样点数（>= 0）。
 * @param[in]  source   来源标识（测量机 / 探针 ID；**不得为空**）。
 * @param[in]  accuracy 设备标称精度（mm；> 0）。
 * @param[in]  arena    Arena（结果集在其中分配；由调用方持有并释放）。
 * @param[out] out      接收结果集（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`source` 为空、`accuracy <= 0`、`n < 0`、
 *         采样的浮点字段**非有限**（`measured` / `nominal` / `pt.x` / `pt.y` /
 *         `pt.z`））。
 * @retval XN_WRONG_PARTITION `part` 与**本线程绑定的分区**不符（D-86）。
 * @retval XN_OOM Arena 配额不足。
 * @note **本入口是纯数据落地，不接设备**：设备驱动与协议属 MES / 产线层
 *       （12 篇 §6）。宿主从设备读出数据后，用本入口落成统一的结果集。
 * @note **非有限采样值在此拦下**（D-94 第三类浮点入参，rev2）：本入口是宿主
 *       采样数据进入引擎的**唯一入口** ⇒ `NaN` / `±Inf` 一律 `XN_BAD_PARAM`
 *       （**不夹值、不换缺省、不静默丢弃**）；失败时 `out` 未改写、Arena 配额
 *       未消耗。**哨兵采样（`XN_PROBE_NONE`）不判**：它的浮点字段不承载语义，
 *       且无入口读取 ⇒ 判它属**过度校验**（会误拒"尚未填写"的占位记录）。
 */
XnStatus XnProbe_Result_Create(int32_t part, const XnProbeSample* samples, int32_t n,
                               const char* source, double accuracy, XnArena* arena,
                               XnProbeResult** out);

/**
 * @brief 把实测残料回写进残料模型。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] stock 残料模型（回写后就地更新）。
 * @param[in]     meas  实测结果集（须含残料类采样）。
 * @param[in]     arena Arena（模型数据在其中分配；由调用方持有并释放）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（空指针、采样数与数组不一致、无残料类采样）。
 * @retval XN_WRONG_PARTITION `part` 与**本线程绑定的分区**不符（D-86）。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **rev2 改判（2026-10-20，负责人裁决 D-44）——本入口**不再是**诚实桩**。
 *       它的唯一阻塞（残料模型缺"来源"字段 ⇒ 实测与仿真不可区分）已由
 *       **D-15 rev2** 关闭；列级写入面（`XnStockModel_MarkMachinedColumn` /
 *       `XnStockModel_TrimColumn` / `XnStockModel_SetSource`）一直存在；
 *       写入面的调用方限定亦经本裁决放宽至 L11 实测回写路径
 *       （见 `Setup/StockQuery.h` rev2）。
 * @note **回写语义**：残料类采样（`XN_PROBE_RESIDUAL`）**逐点**转成列级残料
 *       更新（`XnStockModel_TrimColumn`，并按需标记该列已加工）；写入后模型来源
 *       置为 `XN_STOCKSRC_MEASURED`，`predicted` 恒为 0。实测回写**精度最高**，
 *       可作清根与半精留量的正式依据（10 篇 §3）。
 * @note **失败不留半写状态**：`stock` 是就地更新的入参，故实现**必须先校验
 *       全部采样**再落笔——中途失败时 `stock` 不得处于"改了一半"的状态
 *       （半写残料比不写更危险：它既不预测也不权威，却看不出异常）。
 * @note **不做什么**：本入口**不接设备**——12 篇 §6 排除的是**在机测量闭环**
 *       （设备驱动与测量协议属 MES / 产线层）。数据由宿主取得后经
 *       `XnProbe_Result_Create` 落地，再经本入口回写。
 */
XnStatus XnProbe_ApplyMeasured(int32_t part, XnStockModel* stock,
                               const XnProbeResult* meas, XnArena* arena);

/**
 * @brief 把**实测面**回写为残料的**本地已加工基准面**（机测量闭环的一环）。[STABLE]
 * @param[in]     part    所属分区号。
 * @param[in]     samples 实测采样数组（**至少一条** `XN_PROBE_SURFACE` 采样）。
 * @param[in]     n       `samples` 的长度（>= 1）。
 * @param[in,out] stock   残料模型（可写）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法、采样数与数组长度不一致、**无 `XN_PROBE_SURFACE` 采样**、
 *         任一**被读**浮点非有限、坐标越界、目标高度**低于该列当前基准面**或**高于该列
 *         残料顶面**、或**同一列的多个采样互相矛盾**。
 * @retval XN_WRONG_PARTITION `part` 与 `stock` 所属分区不一致。
 * @note **本入口只写「基准面」，不写材料账**：它把每个 `XN_PROBE_SURFACE` 采样的
 *       **实测高度**抬为该列的**本地已加工基准面 F**（`XnStockModel_SetFloor` 语义）⇒
 *       **不改**残料顶面、**不改**该列自身切到的最低面、**不改**材料与体积账 ⇒ **与
 *       `XnProbe_ApplyMeasured`（材料去除口径）是两件事**，**不可互相替代**。
 * @note **来源三态**：本入口把残料来源置为**实测**（`XN_STOCKSRC_MEASURED`）⇒
 *       `predicted` 随之降为 0 ⇒ 该残料此后**是清根的唯一权威依据**（06 篇 §4.6 的权威
 *       路径；**06 篇 §4.6 目前只有预测 / 权威两行，「实测」第三态待补**——决策侧见 D-15）。
 * @note **预测来源的模型须先从毛坯重建**：本入口**拒绝**来源为「预测」的模型
 *       （`XN_BAD_PARAM`）——**实测不得覆盖预测**（那会让预测与实测混账）。
 * @note **两段式**：**先全量校验、后落笔** ⇒ 失败时 `stock` **逐字节未改写**（含"同一列的
 *       多个采样互相矛盾"——必须在校验段判，否则落笔段的第二次抬高会因"低于当前基准面"
 *       被拒 ⇒ **半写**）。
 * @note **零消费者（2026-10-21，负责人登记）**：本入口在本波**无生产调用方**（其消费路径
 *       是宿主侧的机测量闭环）⇒ **不是"功能已交付"**。
 * @see XnProbe_ApplyMeasured
 */
XnStatus XnProbe_ApplyMeasuredFloor(int32_t part, const XnProbeSample* samples, int32_t n,
                                    XnStockModel* stock);

/**
 * @brief 汇总一次探测结果的偏差统计。[STABLE]
 * @param[in]  meas 探测结果集。
 * @param[out] out  接收统计（`out->structSize` 必须为 `sizeof(XnProbeSummary)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符；采样的 `measured` /
 *         `nominal` **非有限**（`NaN` / `±Inf`）。
 * @note 偏差 = `measured` 与 `nominal` 之差；统计只覆盖**非哨兵**采样
 *       （`kind` 为 `XN_PROBE_NONE` 的项不计入）。
 * @note **非有限 ⇒ `XN_BAD_PARAM`**（D-94 第三类浮点入参，rev2）：`NaN` 让偏差
 *       为 `NaN` ⇒ `maxDeviation` 停在 `0.0`（把"未知"报成"没有偏差"）且
 *       `meanDeviation` 为 `NaN`，而入口**报成功** ⇒ 下游拿 `NaN` 与任何值比较
 *       恒为 false ⇒ **静默答错**。失败时 `out` **逐字节未改写**（校验在任何
 *       落笔之前）。本入口**不读** `pt.*` 与 `XnProbeResult.accuracy` ⇒ 不判。
 */
XnStatus XnProbe_Result_Summary(const XnProbeResult* meas, XnProbeSummary* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_PROBE_H */
