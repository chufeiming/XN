/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Probe.h
 *  模块:   plan（L11 工艺规划） / probe（探测与在机补偿预留）
 *  职责:   探测数据契约与"实测残料"回写残料模型的接口（本期仅定义接口）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本期不做探测，只定义接口**（12 篇 §6，14 矩阵标 ✗）：在机测量需要
 *      接测量机 / 探针与在机控制器，属 MES / 产线层。本头因此**如实标注**
 *      "本期仅定义接口，实现待接设备"——入口在设备接入前返回
 *      `XN_NOT_IMPLEMENTED`（MILD 级），**不产出半可信的残料**。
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
 *      **一个必须如实登记的缺口**：`XnStockModel` 只有 `predicted` 标志，
 *      **没有"来源"字段**——而 10 篇 §3 明确要求实测路径是"`predicted = 0`
 *      + 来源标记"。也就是说，当前三类更新路径在残料模型里**只靠
 *      `predicted` 一个布尔区分**，仿真更新与实测更新**不可区分**。
 *      该缺口已列入待新增契约清单（须在 `XnStockModel` 末尾**追加**来源
 *      字段，不得插入——插入会让已存档的残料模型整体错位）。
 *      在该字段落地前，本层的回写入口**不得**把实测结果写进残料模型，
 *      否则"实测"与"仿真"在下游无法分辨。
 *
 *      **不做什么**：本层不接设备、不做在机补偿闭环、不判定成品面精度
 *      （10 篇 §7：网格精度不足以判 micrometer 级，交给在机测量）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、geomprep/geomset、setup/setup
 *  导出:   XnProbeKind、XnProbeSample、XnProbeResult、XnProbeSummary、
 *          XnProbe_Result_Create、XnProbe_ApplyMeasured、XnProbe_Result_Summary
 *  不变量: 探测结果**必带来源标识与设备标称精度**（无来源的实测数据不可采信）；
 *          实测回写**只**在残料模型带来源标记的接口落地后启用（当前不启用）；
 *          本期入口返回 `XN_NOT_IMPLEMENTED`，**不产出**任何残料更新
 *  线程:   ctx-confined（纯数据头；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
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
 * @retval XN_BAD_PARAM 参数非法（`source` 为空、`accuracy <= 0`、`n < 0`）。
 * @retval XN_OOM Arena 配额不足。
 * @note **本入口是纯数据落地，不接设备**：设备驱动与协议属 MES / 产线层
 *       （12 篇 §6）。宿主从设备读出数据后，用本入口落成统一的结果集。
 */
XnStatus XnProbe_Result_Create(int32_t part, const XnProbeSample* samples, int32_t n,
                               const char* source, double accuracy, XnArena* arena,
                               XnProbeResult** out);

/**
 * @brief 把实测残料回写进残料模型（**本期仅定义接口**）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] stock 残料模型（回写后就地更新）。
 * @param[in]     meas  实测结果集（须含残料类采样）。
 * @param[in]     arena Arena（模型数据在其中分配；由调用方持有并释放）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_NOT_IMPLEMENTED **本期恒返回本码**：探测系统未接入（12 篇 §6）。
 * @note **本期恒返回 `XN_NOT_IMPLEMENTED`**，且**不改动** `stock`：
 *       10 篇 §3 要求实测回写须带**来源标记**（`predicted = 0` + 来源），
 *       而 `XnStockModel` 当前只有 `predicted` 一个布尔——在来源标记落地
 *       前写入实测数据，下游无法把它与仿真更新区分开。故宁可**不写**，
 *       也不写一条无法追溯来源的"高精度"残料。
 * @note 设备接入后的契约：实测残料**精度最高**，可作清根与半精留量的
 *       正式依据（优于预测更新），且写入后 `predicted` 恒为 0。
 */
XnStatus XnProbe_ApplyMeasured(int32_t part, XnStockModel* stock,
                               const XnProbeResult* meas, XnArena* arena);

/**
 * @brief 汇总一次探测结果的偏差统计。[STABLE]
 * @param[in]  meas 探测结果集。
 * @param[out] out  接收统计（`out->structSize` 必须为 `sizeof(XnProbeSummary)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符。
 * @note 偏差 = `measured` 与 `nominal` 之差；统计只覆盖**非哨兵**采样
 *       （`kind` 为 `XN_PROBE_NONE` 的项不计入）。
 */
XnStatus XnProbe_Result_Summary(const XnProbeResult* meas, XnProbeSummary* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_PLAN_PROBE_H */
