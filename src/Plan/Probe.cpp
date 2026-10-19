/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Probe.cpp
 *  模块:   plan（L11 工艺规划） / probe（探测与在机补偿预留）
 *  职责:   探测数据契约与"实测残料"回写残料模型的接口（本期仅定义接口）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本期不做探测，只定义接口**（12 篇 §6，14 矩阵标 ✗）：在机测量需要接
 *      测量机 / 探针与在机控制器，属 MES / 产线层。故本层**如实标注**"本期仅
 *      定义接口，实现待接设备"——入口在设备接入前返回 `XN_NOT_IMPLEMENTED`
 *      （MILD 级），**不产出半可信的残料**。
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
 *      **本层两件事是真实实现的**（不依赖 XK，故无诚实桩）：
 *      ① 探测结果集的构造（**必带来源标识与设备标称精度**——无来源的实测数据
 *         不可采信：三个月后没人说得清这批数据是哪台测量机、什么标称精度下测的）；
 *      ② 偏差统计（最大 / 平均偏差，只覆盖非哨兵采样）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **冻结头给出的"暂不实现"理由已部分过期**：`Probe.h` 说"`XnStockModel`
 *         只有 `predicted` 标志，没有来源字段"——但 `Setup.h` 的 rev2（D-15）
 *         已在 `XnStockModel` **末尾追加** `source` 字段（0=预测 / 1=仿真权威 /
 *         2=实测）。故"残料模型表达不了来源"已**不再是**阻塞项。
 *      ② **真正的阻塞项是残料模型没有落点**：`XnStockModel` 只承载**聚合统计**
 *         （包围盒 / 剩余体积 / 已去除体积 / 工序数），**没有按面 / 按区域的
 *         残料存储**。逐点实测残料**无处可写**——写进聚合统计等于把"局部实测"
 *         冒充"整体实测"。故本入口**如实返回** `XN_NOT_IMPLEMENTED` 且
 *         **不改动** `stock`，而不是把采样折算成总体积变化糊进去。
 *         待裁：`XnStockModel` 需**追加**区域级残料存储（**不得插入**：插入会
 *         让已存档的残料模型整体错位），或明确"实测回写只改聚合统计"的语义。
 *------------------------------------------------------------------------------
 *  依赖:   core/mem、core/status、math/pos、geomprep/geomset、setup/setup、
 *           plan/probe
 *  导出:   XnProbe_Result_Create、XnProbe_ApplyMeasured、XnProbe_Result_Summary
 *  不变量: 探测结果必带来源标识与设备标称精度；实测回写只在残料模型带来源
 *          标记且有区域级落点后启用（当前不启用）；本期的回写入口返回
 *          XN_NOT_IMPLEMENTED，**不产出**任何残料更新
 *  线程:   ctx-confined（纯数据；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L11 工艺规划实现组：探测结果集 / 偏差统计 /
 *                         实测回写诚实桩）
 *============================================================================*/

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Setup/Setup.h"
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
    (void)part;                             // 分区号仅用于诊断路由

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

// ── 把实测残料回写进残料模型（**本期仅定义接口**：恒返回未实现）──────────
//
// **诚实桩**：设备未接入（12 篇 §6）且残料模型无区域级落点（见文件头缺口②）。
// 本入口**不改动** `stock`——写一条无法追溯来源、也无法定位到面的"高精度残料"
// 比不写更坏。
extern "C" XnStatus XnProbe_ApplyMeasured(int32_t part, XnStockModel* stock,
                                          const XnProbeResult* meas, XnArena* arena)
{
    (void)part;
    (void)arena;
    if (stock == nullptr || meas == nullptr) {
        return XN_BAD_PARAM;
    }
    if (meas->structSize != static_cast<int32_t>(sizeof(XnProbeResult))) {
        return XN_BAD_PARAM;
    }
    /* 参数校验先行；能力缺失如实报未实现（MILD），且不改写 stock。*/
    return XN_NOT_IMPLEMENTED;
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
    int32_t nResidual = 0;
    int32_t nSurface = 0;
    int32_t nCounted = 0;
    double maxDev = 0.0;
    double sumDev = 0.0;
    for (int32_t i = 0; i < meas->nSamples; ++i) {
        const XnProbeSample& sm = meas->samples[i];
        if (sm.kind == XN_PROBE_NONE) {
            continue;                       // 哨兵采样不计入统计
        }
        if (sm.kind == XN_PROBE_RESIDUAL) {
            ++nResidual;
        } else if (sm.kind == XN_PROBE_SURFACE) {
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
