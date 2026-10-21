/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Remove.cpp
 *  模块:   sim（L9 仿真与验证） / remove（材料去除与残料推进）
 *  职责:   残料推进的入参校验、来源三态纪律、增量游标绑定与残差轮廓取用
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **L5 拥有残料数据，L9 决定切什么**（`Remove.h` 的边界）。本层**不**
 *      改写残料模型的内部结构，只经 L5 的写入面（`Setup/StockQuery.h` 的
 *      `XnStockModel_*` 系列）去推进它。
 *
 *      **两条路径必须分路，不得互相污染**（06 篇 §4.6 的核心裁决）：预测更新
 *      （快、不精确、结果带 `predicted` 标记）与仿真权威更新（慢、准）是
 *      **两个独立入口**，不是一个带开关的入口——理由是带开关的入口迟早会被
 *      "顺手传错开关"地调用，而那条路径的后果是**静默**的（残料不准，而上层
 *      以为它是准的）。本实现守三条纪律：
 *      ① **权威更新拒绝预测残料**：模型当前为预测来源时，`XnRemove_Apply`
 *         返回 `XN_BAD_PARAM` 并**拒绝**推进——权威更新须作用在**从毛坯
 *         重建**的模型上；
 *      ② **预测路径不得写已加工面标记**（预测路径本就不携带该信息，给它补
 *         标记等于伪造权威）；
 *      ③ **反向切换来源被拒**：权威 → 预测的降级同样被 L5 写入面拒绝，故
 *         `XnRemove_Predict` 在权威模型上返回 `XN_BAD_PARAM`。
 *
 *      **诚实桩（XK 未接入）**：残料推进的**几何部分**（刀路扫掠体 ∩ 毛坯的
 *      布尔差集、面级已加工标记、残差轮廓的 B-Rep 精化）重度依赖真实几何，
 *      故推进引擎与残差轮廓入口返回 `XN_NOT_IMPLEMENTED`；而**不依赖 XK 的
 *      判据必须真实实现**：入参版本校验、精度哨兵拒绝、**浮点非有限拒绝**、
 *      来源三态校验、增量游标的来源绑定判定、残差轮廓的层号越界校验——这些
 *      **全部真做**，并在入口返回错误码（**不静默降级**为"按名义余量清根"）。
 *
 *      **浮点入参必须有限**（D-94 / D-102 ①；W70）：`XnRemoveOpts` 的
 *      `cellXY` / `layerDZ` / `minThk` 三个 `double` **逐字段**判**非有限**
 *      （NaN / ±Inf）⇒ `XN_BAD_PARAM`。**只判非有限**：`<= 0` 是**合法值**
 *      （`Remove.h` 明写"用残料模型自身分辨率 / 自身层厚"）⇒ 绝不能把 0
 *      判成非法。理由：残料模型被**非有限**阈值污染的后果**不是一次算错，
 *      而是模型被永久污染**——`cellXY` / `layerDZ` 非有限 ⇒ 网格边长 / 层厚
 *      失效 ⇒ 可能制造退化网格（零长 / 负长 / NaN 步距）⇒ 触发"列被永久
 *      楔死"那类 P0（同族先例：`XnStockModel_TrimColumn` 喂 NaN ⇒ 列被楔死）；
 *      `minThk` 非有限 ⇒ 最小厚度判据失效（`NaN` ⇒ 比较恒假 ⇒ **判不出该
 *      停下的地方**；`+Inf` ⇒ 判据恒真 ⇒ 什么都不推进）。该判据**不依赖
 *      XK** ⇒ 属 AGENTS.md §3.4 的"不依赖 XK 的判据必须真实实现"⇒ 本层
 *      **真做**（不因推进引擎是桩而把这一层掏空）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **推进引擎未实现**：扫掠体与毛坯的布尔差集、逐 Move 的"材料是否
 *         真的被切掉"判定，都需要 XK 的求交 / 布尔能力（`depscan` D007）。
 *         ⇒ `XnRemove_Predict` / `XnRemove_Apply` 在本构建返回
 *         `XN_NOT_IMPLEMENTED`（头文件已把该状态码列入 @retval）。
 *      ② **增量游标的"重置并全量重推"只在成功路径落盘**：来源一变游标即作废
 *         （`Remove.h` 的说明段），但**失败路径不得改写调用方出参**（游标是
 *         出参）⇒ 本实现只做**绑定判定**（`sCursorNeedsFullRepush`），重置
 *         动作由推进引擎在成功路径执行。判定本身已真做（来源不匹配即判
 *         "须全量重推"），不是桩。
 *      ③ **面级已加工标记依赖几何集**：`XnStockModel_MarkMachinedFace` 需要
 *         几何集句柄与面下标（XK 产出的 `XnGeomSet`）⇒ 权威路径的
 *         `markFaces` 在几何集接入前不可执行。列级标记
 *         （`XnStockModel_MarkMachinedColumn`）不依赖几何集，可先行落地。
 *      ④ **残差轮廓的 B-Rep 精化需要 XK**：本入口交付的是**成品面精度**那一
 *         半（`Remove.h` 的 @note）；网格层轮廓由 L5 的
 *         `XnStockQuery_LayerContour` 提供，**口径不同，不可混用**（网格轮廓
 *         是阶梯状的，直接用于成品面会让表面精度失真）。
 *      ⑤ **残料来源是三态而非二值**（D-15）：`predicted` 只是 `source` 的
 *         派生量。本实现一律经 `XnStockQuery_Source` 读**三态**再判定，
 *         不用 `predicted != 0` 代替——二值判据表达不了"权威但来自实测"那一态。
 *      ⑥ **`XnStockBoundary` 没有 `structSize` 字段**：`Remove.h` 的
 *         `XnRemove_ResidualContour` 注释要求"`out->structSize` 须为
 *         `sizeof(XnStockBoundary)`"，而冻结的 `XnStockBoundary`（`Setup/
 *         StockQuery.h`）只有 `nContour` / `nPt` / `pad0` / `pad1` / `pt` /
 *         `start`——**注释承诺了一个不存在的字段**（与 `Toolpath.h` 的
 *         `cycleCount` 同类缺陷）。⇒ 本实现**不做**该项校验（无处可做，
 *         也不伪造一个替身字段），在此登记待裁：`XnStockBoundary` 追加
 *         `structSize`（ABI 变更，须提版本），或修正 `Remove.h` 的注释。
 *         本层的其它版本化结构（`XnRemoveOpts` / `XnRemoveCursor` /
 *         `XnRemoveStat` / `XnRemoveRequest`）**都有** `structSize`，校验照做。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、tool/tool、motion/toolpath、setup/setup、
 *           setup/stockquery、sim/remove
 *  导出:   XnRemove_DefaultOpts、XnRemove_Predict、XnRemove_Apply、
 *          XnRemove_ResidualContour
 *  不变量: 成功路径下出参被完整写入；失败路径不改写调用方出参；权威更新
 *          只作用在非预测来源的模型上；推进方向单调（不回填材料）
 *  线程:   partition-confined（只读刀路；残料写入为串行阶段）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev3  **W198：清掉 `XnRemoveCursor.source` 的**残余读点**
 *                    （D-109 ③）**——`XnRemoveCursor` 是**公共结构体**，且宿主
 *                    **经 `XnRemoveRequest.cursor` 直接给出**（`XnRemoveRequest` 是
 *                    公共结构体、`cursor` 是宿主填的指针）⇒ 属**引擎外**的值 ⇒
 *                    越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。
 *                    处置：新增本 TU 的 `sEnumRaw`（**按位取值**）⇒ 来源绑定判定
 *                    改**按整数值**比。**判据与错误码一字未动**（D-102 ①：仍以
 *                    "来源一变 ⇒ 游标作废"为准）⇒ **合法路径逐位不变**。**零 ABI**：
 *                    公共头**一字未动**。
 *      2026-10-20  rev2  W70：`XnRemoveOpts` 的三个浮点（`cellXY` / `layerDZ` /
 *                     `minThk`）逐字段**非有限拒绝** ⇒ `XN_BAD_PARAM`（D-94 /
 *                     D-102 ①）；`<= 0` 仍是合法值（不拒）；失败时出参未改写
 *      2026-10-20  rev1  初版（L9 仿真实现组：残料推进的校验层 + 诚实桩）
 *============================================================================*/
#include "XN/Core/Status.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Remove.h"

#include <cmath>
#include <string.h>

namespace {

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

// ── 内部：推进请求的公共校验（空指针 / 版本 / 精度哨兵）───────────────────
//
// `needTool` 为真时要求刀具（扫掠体包络的唯一来源）；为假时刀具可空。
XnStatus sCheckRequest(const XnRemoveRequest* req, bool needTool)
{
    if (req == nullptr) {
        return XN_BAD_PARAM;
    }
    if (req->structSize != static_cast<int32_t>(sizeof(XnRemoveRequest))) {
        return XN_BAD_PARAM;
    }
    if (req->tp == nullptr) {
        return XN_BAD_PARAM;  // 空刀路
    }
    if (needTool && req->tool == nullptr) {
        return XN_BAD_PARAM;  // 扫掠体包络无来源
    }
    if (req->opts != nullptr) {
        if (req->opts->structSize != static_cast<int32_t>(sizeof(XnRemoveOpts))) {
            return XN_BAD_PARAM;
        }
        if (req->opts->precision == XN_REMOVE_NONE) {
            return XN_BAD_PARAM;  // 哨兵值：实现须拒绝（`Remove.h` 的 @retval）
        }
        /* ── **浮点入参的有限性判据（D-94 / D-102 ①；W70）**──────────────────
         * 逐字段判**非有限**（NaN / ±Inf）⇒ `XN_BAD_PARAM`。**只判非有限**：
         * `<= 0` 是**合法值**（`Remove.h` 明写"用残料模型自身分辨率 / 自身
         * 层厚"）⇒ 绝不能把 0 判成非法。
         * 危害（为何必须拒）：残料模型一旦被**非有限**阈值污染，后果**不是
         * 一次算错，而是模型被永久污染**——
         *   · `cellXY` / `layerDZ` 非有限 ⇒ 网格边长 / 层厚失效 ⇒ 可能制造
         *     退化网格（零长 / 负长 / NaN 步距）⇒ 触发"列被永久楔死"那类
         *     P0（同族先例：`XnStockModel_TrimColumn` 喂 NaN ⇒ 列被永久楔死）；
         *   · `minThk` 非有限 ⇒ 最小厚度判据失效（`NaN` ⇒ 比较恒假 ⇒ **判不
         *     出该停下的地方**；`+Inf` ⇒ 判据恒真 ⇒ 什么都不推进）。
         * 判据置于**任何落笔之前** ⇒ 失败时 `req->cursor` / `req->stat`
         * **逐字节未改写**（失败路径不改写调用方出参）。
         * ⚠️ 判据**不依赖 XK**（残料推进的几何部分才依赖）⇒ 属 AGENTS.md
         *    §3.4 要求的"不依赖 XK 的判据必须真实实现"，故本层**真做**。 */
        if (!std::isfinite(req->opts->cellXY)) {
            return XN_BAD_PARAM;  // 网格边长非有限 ⇒ 退化网格 / 楔死风险
        }
        if (!std::isfinite(req->opts->layerDZ)) {
            return XN_BAD_PARAM;  // 层厚非有限 ⇒ 退化层 / 楔死风险
        }
        if (!std::isfinite(req->opts->minThk)) {
            return XN_BAD_PARAM;  // 最小可加工厚度非有限 ⇒ 判据失效
        }
    }
    return XN_OK;
}

// ── 内部：残料来源三态读取（D-15；不用二值 `predicted` 代替）────────────────
XnStatus sReadSource(const XnStockModel* stock, XnStockSource* out)
{
    if (stock == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    return XnStockQuery_Source(stock, out);
}

// ── 内部：权威更新的来源闸门（预测残料不得被权威更新）──────────────────────
//
// 依据 06 篇 §4.6 与 `Remove.h` 的 @warning：模型当前为预测来源时，权威更新
// 必须**拒绝**——来源标签一旦被清零，上层就再也无法显示"未经仿真验证"。
XnStatus sCheckAuthoritativeSource(const XnStockModel* stock)
{
    XnStockSource src = XN_STOCKSRC_NONE;
    const XnStatus st = sReadSource(stock, &src);
    if (st != XN_OK) {
        return st;
    }
    if (src == XN_STOCKSRC_NONE) {
        return XN_BAD_PARAM;  // 哨兵：来源未指定
    }
    if (src == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;  // 预测残料不得被权威更新
    }
    return XN_OK;
}

// ── 内部：增量游标的来源绑定判定（来源一变，游标即作废）──────────────────
//
// 返回 true = 须**重置游标并全量重推**；false = 游标可续用。
// 判定为真时，重置动作由推进引擎在**成功路径**执行（失败路径不得改写出参，
// 见文件头缺口 ②）。
bool sCursorNeedsFullRepush(const XnRemoveCursor* cursor, XnStockSource modelSrc)
{
    if (cursor == nullptr) {
        return true;  // 无游标 ⇒ 全条推进
    }
    return sEnumRaw(cursor->source) != modelSrc;   // **按位取值**（不读枚举值）
}

}  // namespace

/**
 * @brief 写入残料推进的默认选项。[STABLE]
 * @param[out] opts 接收默认选项（`opts->structSize` **由本入口写入**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `opts` 为 NULL。
 * @note 默认精度取 `XN_REMOVE_HYBRID`（网格推进 + B-Rep 精化残差轮廓），与
 *       10 篇 §2 的两级精度策略一致。
 * @note 默认 `markFaces` 为**开**：权威路径必须记录"哪些面被切过"，否则残料
 *       模型无法回答"这个面有没有资格被清根"。
 */
XnStatus XnRemove_DefaultOpts(XnRemoveOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnRemoveOpts));
    opts->precision = XN_REMOVE_HYBRID;
    opts->markFaces = 1;
    opts->incremental = 0;  // 默认全条推进（不预置游标）
    opts->pad0 = 0;
    opts->pad1 = 0;
    opts->cellXY = 0.0;   // <= 0 = 用残料模型自身分辨率
    opts->layerDZ = 0.0;  // <= 0 = 用残料模型自身层厚
    opts->minThk = 0.0;   // 不设最小可加工厚度门槛
    return XN_OK;
}

/**
 * @brief 预测更新残料（刀路生成阶段；快、不精确）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`req->opts->precision` 为哨兵值，或模型当前
 *         为**权威来源**（反向降级被拒：`Remove.h` 的 @note「反向切换同样被
 *         拒绝：标签必须与内容同生共死」）。
 * @retval XN_NOT_IMPLEMENTED 残料推进引擎尚未实现（几何部分依赖 XK）。
 * @note 本入口**不写已加工面标记**（`opts->markFaces` 在本入口被忽略）。
 * @note 本入口的结果必须带 `predicted` 标记（来源 `XN_STOCKSRC_PREDICTED`）；
 *       **未仿真的残料不可作为清根的唯一依据**（06 篇 §4.6）。
 */
XnStatus XnRemove_Predict(int32_t part, XnRemoveRequest* req, XnStockModel* stock)
{
    const XnStatus st = sCheckRequest(req, true);
    if (st != XN_OK) {
        return st;
    }
    if (stock == nullptr) {
        return XN_BAD_PARAM;  // 无残料模型
    }
    // ── 来源纪律：预测路径要把来源降为"预测"，而 L5 写入面**拒绝**权威 →
    //    预测的反向切换 ⇒ 在权威模型上直接拒绝，不做"先降级再推进"。
    XnStockSource src = XN_STOCKSRC_NONE;
    const XnStatus stSrc = sReadSource(stock, &src);
    if (stSrc != XN_OK) {
        return stSrc;
    }
    if (src == XN_STOCKSRC_NONE) {
        return XN_BAD_PARAM;  // 哨兵：来源未指定
    }
    if (src != XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;  // 权威 / 实测模型不得被降级为预测
    }
    (void)part;
    return XN_NOT_IMPLEMENTED;  // 推进引擎依赖真实几何（XK 未接入）
}

/**
 * @brief 仿真权威更新残料（逐 Move 精确判定；慢、准）。[STABLE]
 * @param[in]     part  所属分区号。
 * @param[in,out] req   推进请求（`cursor` / `stat` 由本入口改写）。
 * @param[in,out] stock 残料模型（就地更新）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、精度为哨兵值、游标版本不符，或**模型已被
 *         预测更新污染**（来源为 `XN_STOCKSRC_PREDICTED`）——本入口拒绝在
 *         预测残料上做权威更新。
 * @retval XN_NOT_IMPLEMENTED 残料推进引擎尚未实现（几何部分依赖 XK）。
 * @note **本入口是残料模型的唯一权威更新源**（10 篇 §3）。推进后模型的来源
 *       为 `XN_STOCKSRC_SIMULATED`。
 * @note 游标与残料来源**绑定**：来源一变，游标即作废（须重置并全量重推）。
 *       本实现作**绑定判定**（真做），重置动作在推进引擎落地后的成功路径执行。
 */
XnStatus XnRemove_Apply(int32_t part, XnRemoveRequest* req, XnStockModel* stock)
{
    const XnStatus st = sCheckRequest(req, true);
    if (st != XN_OK) {
        return st;
    }
    if (stock == nullptr) {
        return XN_BAD_PARAM;  // 无残料模型
    }
    // ── 闸门一：来源三态 + 预测污染拒绝（06 篇 §4.6 的纪律落点）──────────
    const XnStatus stAuth = sCheckAuthoritativeSource(stock);
    if (stAuth != XN_OK) {
        return stAuth;
    }
    // ── 闸门二：增量游标的版本与来源绑定 ─────────────────────────────────
    if (req->cursor != nullptr) {
        if (req->cursor->structSize != static_cast<int32_t>(sizeof(XnRemoveCursor))) {
            return XN_BAD_PARAM;
        }
        XnStockSource src = XN_STOCKSRC_NONE;
        const XnStatus stSrc = sReadSource(stock, &src);
        if (stSrc != XN_OK) {
            return stSrc;
        }
        if (sCursorNeedsFullRepush(req->cursor, src)) {
            // 判定为"须全量重推"：重置由引擎在成功路径执行（失败不改写出参）
        }
    }
    (void)part;
    return XN_NOT_IMPLEMENTED;  // 推进引擎依赖真实几何（XK 未接入）
}

/**
 * @brief 取残差轮廓（B-Rep 精化视图；**借用视图**）。[STABLE]
 * @param[in]  part  所属分区号。
 * @param[in]  stock 残料模型（只读）。
 * @param[in]  layer 层号（取值域见 `XnStockModelInfo.nLayer`）。
 * @param[out] out   接收轮廓（`out->structSize` 须为 `sizeof(XnStockBoundary)`）。
 * @return XnStatus 见下。
 * @retval XN_BAD_PARAM 参数非法、`structSize` 不符或层号越界。
 * @retval XN_NOT_IMPLEMENTED 残差轮廓的 B-Rep 精化尚未实现（依赖 XK）。
 * @note **网格层轮廓不是本入口**：L5 的 `XnStockQuery_LayerContour` 给的是
 *       网格层轮廓（阶梯状），供快速判定与区域清除取形；本入口给的是**成品
 *       面精度**那一半，二者口径不同，**不可混用**。
 */
XnStatus XnRemove_ResidualContour(int32_t part, const XnStockModel* stock,
                                   int32_t layer, XnStockBoundary* out)
{
    (void)part;
    if (stock == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    // ── 层号越界校验（真做）：层数由残料模型自身给出 ─────────────────────
    XnStockModelInfo info = {};
    info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    const XnStatus stInfo = XnStockQuery_Info(stock, &info);
    if (stInfo != XN_OK) {
        return stInfo;
    }
    if (info.nLayer > 0 && (layer < 0 || layer >= info.nLayer)) {
        return XN_BAD_PARAM;  // 层号越界
    }
    return XN_NOT_IMPLEMENTED;  // B-Rep 精化依赖 XK
}
