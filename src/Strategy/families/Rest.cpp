/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Rest.cpp
 *  模块:   strategy（L6 刀路策略） / rest（清根策略族）
 *  职责:   清根的族实现：参数表与缺省、残料来源可信度闸门、残料厚度窗口、
 *           多刀接力序列规划、角区不可达分类与刀路骨架编排
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **清根是残料模型"一等实体"这个裁定的直接兑现者**（06 篇 §4.1、07 篇
 *      §9）。本族的输入**不是几何，而是残料**；本族也**不重算**"前刀到过哪
 *      里"，那由残料模型的已加工面标记承载。
 *
 *      **残料来源是三态，不是二值**（D-15）：`XnStockSource` 的预测 / 仿真
 *      权威 / 实测回写三态由 `XnStockModel.source` 承载，`predicted` 只是它的
 *      派生量。判据 XnRest_ClassifyTrust（层内符号）按三态判定：
 *        · `XN_REST_TRUST_SIMULATED`（缺省）：残料为预测更新 ⇒ **拒绝生成**
 *          （XN_STRAT_FAULT），因为预测残料**没有**已加工面标记
 *          （XN_MACHINED_NA），拿它清根等于"在没资格动的面上动刀"；
 *        · `XN_REST_TRUST_PREDICTED`：接受预测残料，但结果**必须**标注为
 *          未经仿真验证，不得用作最终验收依据。
 *      **残料不可用时必须报错**（残料模型缺失 ⇒ XN_STRAT_FAULT），**不得**
 *      静默降级为"按名义余量清根"——那等于把残料从一等实体降级成一句留言。
 *
 *      **多刀接力各自独立成工序，不在一条 IR 内换刀**（07 篇 §9.3）。换刀需要
 *      停主轴、回安全位、定向，是**工序级**语义。故本族**只生成当前一把刀**
 *      的那一条；接力参数是**交给 L11 编排的接力参数**，由 Plan 层逐把改写
 *      清根刀直径后再次调用本族。本文件只负责**规划接力半径链**（纯算术）。
 *
 *      **L4 的不可达报告不能直接否决清根**：几何准备层判定的不可达是针对**当
 *      前工序那把刀**的；清根用的是更小的刀，那些被判不可达的内圆角**正是清
 *      根的目标区域**。故本族的可达性按清根刀半径**重算**。
 *
 *      **G-1 适用本族**：清根的路径是前刀包络边界的等距线（07 篇 §9.2），
 *      相邻清根刀轨的径向间距 = 前刀留下的**残料肋距**。故本族核对
 *      肋距 <= 2·D（07 篇 §2.1）；超限**报错**（XN_BAD_PARAM，§2.1 明写的
 *      "参数错误"处置），**不自动夹紧**。族内更严者从其规定：残料厚度窗口
 *      与刀半径可达性同时成立，取更严。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 -DXN_WITH_XK=OFF 构建，残料查询
 *      （`Setup/StockQuery.h` 的契约已冻结但实现未落地）、前刀包络重建与角区
 *      提取均不在链接里。凡必须做真实残料运算才能出刀路的路径返回
 *      XN_NOT_IMPLEMENTED（MILD）并**不写出参**。**缺的三块能力**：
 *        ① 残料列查询（厚度 + 已加工面标记 + 最小口袋半径）；
 *        ② 前刀扫掠包络重建与残料体布尔差；
 *        ③ 角区提取与等距清根路径的偏置求交。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、缺省值、参数表与键名、
 *      残料来源可信度闸门、残料厚度窗口校验、多刀接力半径链、角区不可达分类、
 *      刀路骨架编排。
 *
 *      **层内符号（不经公共头暴露；公共头是冻结的 ABI 面）**：本文件另导出
 *      族描述符提供者、族生成入口与族前置条件核对回调（供注册表分派），以及
 *      上列各项判据入口。**注册表接线不在本文件**：Strategy.cpp 的分派表属
 *      W21a，本组不修改他组文件，接线由负责人统一完成。
 *
 *      **契约缺口登记（详见文件末"契约缺口"段）**：L6 分派面不向族生成入口
 *      传递残料模型 ⇒ `trust` 闸门的三态判定在本族**无法强制执行**；本文件已
 *      实现判据本身并落实"残料模型缺失即报错"这一半，余下的一半待分派面补齐。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、tool/tool、motion/toolpath、setup/setup、
 *           setup/stockquery、strategy/common、strategy/strategy、strategy/rest
 *  导出:   XnRest_DefaultOpts、XnRest_AskParams
 *           （族登记锚点 XnStratFamily_Rest 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnRestOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 XN_MOVE_RAPID / XN_MOVE_FEED / XN_MOVE_LEAD_IN /
 *          XN_MOVE_LEAD_OUT；失败路径不改写调用方出参（XN_OVERFLOW 写出需求数）；
 *          遍历按索引升序
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 8
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`trust` /
 *                      `unreach` 先**按位**取整数值再判范围（`memcpy` 只拷对象表示、
 *                      不做枚举转换 ⇒ 越界值不触发 UB）。判据与错误码**一律不动**
 *                      （D-102 ①）。本族的**残料可信度**与**角区可达**两处分类
 *                      入口，其 `trust` / `unreach` 形参本就是 `int32_t`
 *                      （**不是枚举**）⇒ 无枚举读 ⇒ 不动。
 *      2026-10-20  rev2  W63：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 W21b2：清根族实现；残料段为诚实桩）
 *============================================================================*/

// ── 契约缺口登记（现象 → 依据 → 处置 → 待裁） ─────────────────────────────────
// ① **L6 分派面不向族生成入口传递残料模型 ⇒ trust 闸门无法在族内强制执行**
//    现象：Strategy.cpp 的统一入口把残料模型转给族前置条件核对回调时只传
//          "有无残料"的布尔量，不传模型本身；族生成入口的形参表里没有残料模型。
//          ⇒ 本族读不到 XnStockModel.source（三态），无法自行判定"预测残料 +
//          仿真权威要求 ⇒ 拒绝生成"。
//    依据：Strategy.h 的 XnStrategy_Run 形参表；Rest.h 说明段（trust 闸门与
//          "残料不可用时必须报错"）；Setup.h 的 XnStockModel.source 字段（D-15）。
//    处置：判据本身已实现（层内的残料来源可信度闸门入口，按三态判定并给出
//          "是否经仿真验证"标志）；族前置条件核对落实"残料模型缺失 ⇒
//          XN_STRAT_FAULT"这一半；另一半待分派面补齐。
//    待裁：分派面是否向族生成入口增补残料模型实参（属公共头改动，D-10 的
//          "统一入口"增补须负责人裁定）。
// ② **restDia 与工序刀具直径的一致性校验同样拿不到刀具实参**
//    现象：Rest.h 要求 restDia > 0 时必须等于工序刀具直径，否则 XN_BAD_PARAM。
//    依据：Rest.h 的 XnRestOpts 字段注记（两个真值源会让"清根刀是哪把"取决于
//          实现读哪个字段）。
//    处置：本族只校验 restDia 的取值域（>= 0）；一致性判定放在能读刀具实体的
//          层（Setup/Plan），在分派面补齐刀具实参后接上。
//    待裁：同上。
// ③ **残料查询契约已冻结但实现未落地**
//    现象：Setup/StockQuery.h 的七个查询与角区提取已冻结（Rest.h rev2 段），
//          但实现不在本工程链接里（几何未接入）。
//    依据：Rest.h 说明段（rev2，2026-10-13 负责人裁定 D-16）。
//    处置：生成路径返回 XN_NOT_IMPLEMENTED（诚实桩），不产出假坐标刀路。
//    待裁：无（等 Setup 层实现落地）。

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Rest.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 族内常量 ────────────────────────────────────────────────────────────────

/// 多刀接力的半径递减比下限（07 篇 §9.3：λ ∈ [0.5, 0.7]）。
constexpr double kRestRelayRatioMin = 0.5;

/// 多刀接力的半径递减比上限（07 篇 §9.3）。
constexpr double kRestRelayRatioMax = 0.7;

/// 通用派生约束 G-1 的径向步距上界系数（Δ <= 2·D）。
constexpr double kRestG1Factor = 2.0;

/// 刀路骨架的 Move 条数上限（固定容量；角区条数由残料决定）。
constexpr int32_t kRestMovesMax = 64;

/// 接力序列的段数上限（固定容量；另受 relayMax 与半径链自身约束）。
constexpr int32_t kRestRelayMax = 16;

// ── 参数表（借用视图；与 XnRestOpts 的字段一一对应） ────────────────────────────
// **键名带族前缀 rs_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布
//   不得改名——改名等于让已存档的工艺模板静默丢参数。
// **restDia 的 0 是被定义过的合法值**：0 = 以工序刀具直径为准（不校验一致性）。
static const XnParamDesc s_params[] = {
    { "rs_relaymax", XN_PARAM_INT,
      static_cast<int32_t>(offsetof(XnRestOpts, relayMax)),
      1.0, 16.0, 3.0, 0, "把", "多刀接力的把数上限" },
    { "rs_restdia", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, restDia)),
      0.0, 500.0, 0.0, 0, "mm", "清根刀直径（0 = 以工序刀具直径为准）" },
    { "rs_resminthk", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, resMinThk)),
      0.0, 100.0, 0.01, 0, "mm", "值得清除的残料厚度下限 tMin" },
    { "rs_resmaxthk", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, resMaxThk)),
      0.0, 100.0, 0.5, 0, "mm", "单把清根刀可清除的残料厚度上限 tMax" },
    { "rs_restclear", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, restClear)),
      0.0, 10.0, 0.02, 1, "mm", "刀身与已加工面的让刀间隙" },
    { "rs_relayratio", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, relayRatio)),
      0.5, 0.7, 0.6, 1, nullptr, "接力刀的半径递减比 λ" },
    { "rs_relayvoleps", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnRestOpts, relayVolEps)),
      0.0001, 0.5, 0.001, 1, nullptr, "接力终止的相对残料体积阈值" },
    { "rs_trust", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnRestOpts, trust)),
      1.0, 2.0, 1.0, 0, nullptr, "残料来源的可信度要求" },
    { "rs_unreach", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnRestOpts, unreach)),
      1.0, 2.0, 1.0, 0, nullptr, "角区不可达时的处置" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入清根加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnRest_DefaultOpts(XnRestOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnRestOpts));
    opts->relayMax = 3;                   // 三把接力（工程缺省）
    opts->pad0 = 0;
    opts->restDia = 0.0;                  // 0 = 以工序刀具直径为准
    opts->resMinThk = 0.01;               // 10 µm：低于残料模型可分辨层厚时判公差失败
    opts->resMaxThk = 0.5;                // 单把刀单次可清 0.5 mm
    opts->restClear = 0.02;               // 刀身让刀间隙 20 µm
    opts->relayRatio = 0.6;               // 07 篇 §9.3 的缺省递减比
    opts->relayVolEps = 0.001;            // 残余体积降到千分之一即停止接力
    opts->trust = XN_REST_TRUST_SIMULATED;
    opts->unreach = XN_REST_UNREACH_SKIP;
}

// ── 查询清根加工的参数描述表（借用视图） ───────────────────────────────────────
extern "C" XnStatus XnRest_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 残料来源可信度闸门（三态；缺省要求仿真权威残料） ─────────────────────────
// verified = 0 ⇒ 残料为预测更新，结果**必须**标注为未经仿真验证。
extern "C" XnStatus XnRest_ClassifyTrust(int32_t stockSource, int32_t trust,
                                          int32_t* verifiedOut)
{
    if (verifiedOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (trust != XN_REST_TRUST_SIMULATED && trust != XN_REST_TRUST_PREDICTED) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (stockSource == XN_STOCKSRC_PREDICTED) {
        if (trust == XN_REST_TRUST_SIMULATED) {
            return XN_STRAT_FAULT;        // 预测残料无已加工面标记 ⇒ 拒绝清根
        }
        *verifiedOut = 0;                 // 接受，但须标注未经仿真验证
        return XN_OK;
    }
    if (stockSource == XN_STOCKSRC_SIMULATED || stockSource == XN_STOCKSRC_MEASURED) {
        *verifiedOut = 1;                 // 权威残料
        return XN_OK;
    }
    return XN_STRAT_FAULT;                // 来源未指定 / 残料模型缺失 ⇒ 报错
}

// ── 残料厚度窗口校验（窗口必须覆盖工序留量，见 Rest.h 的字段注记） ────────────
extern "C" XnStatus XnRest_ClassifyWindow(double resMinThk, double resMaxThk,
                                           double stockAllow)
{
    if (!isfinite(resMinThk) || !isfinite(resMaxThk) || !isfinite(stockAllow)) {
        return XN_BAD_PARAM;
    }
    if (resMinThk > resMaxThk) {
        return XN_BAD_PARAM;              // 窗口上下界颠倒
    }
    if (resMinThk > stockAllow) {
        return XN_BAD_PARAM;              // 下界高于工序留量 ⇒ 该清的量没清掉
    }
    if (resMaxThk < stockAllow) {
        return XN_BAD_PARAM;              // 上界低于工序留量 ⇒ 越权清掉别的工序的量
    }
    return XN_OK;
}

// ── 残料模型层厚判据（窗口下界低于模型层厚 ⇒ 模型分辨不出该厚度的残留）──────
extern "C" XnStatus XnRest_ClassifyLayer(double resMinThk, double modelLayerThk)
{
    if (!isfinite(resMinThk) || !isfinite(modelLayerThk)) {
        return XN_BAD_PARAM;
    }
    if (modelLayerThk > 0.0 && resMinThk < modelLayerThk) {
        return XN_STRAT_TOL_NOT_MET;      // 残料模型分辨不出该厚度的残留
    }
    return XN_OK;
}

// ── 角区可达性（按清根刀半径重算）与不可达处置 ───────────────────────────────
// skipped = 1 ⇒ 该角区被跳过（局部降级）：刀路仍产出，但该角区**必须**进诊断，
// 且**不得**声称"已清干净"。
extern "C" XnStatus XnRest_ClassifyReach(double minPocketR, double restRadius,
                                         int32_t unreach, int32_t* skipped)
{
    if (skipped == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(minPocketR) || !isfinite(restRadius)) {
        return XN_BAD_PARAM;
    }
    if (unreach != XN_REST_UNREACH_SKIP && unreach != XN_REST_UNREACH_FAIL) {
        return XN_BAD_PARAM;
    }
    if (!(restRadius > 0.0)) {
        return XN_BAD_PARAM;              // 清根刀半径必须为正
    }
    if (minPocketR >= restRadius) {
        *skipped = 0;                    // 该角区够得着
        return XN_OK;
    }
    if (unreach == XN_REST_UNREACH_FAIL) {
        return XN_STRAT_UNREACHABLE;      // 整体失败：不产出刀路
    }
    *skipped = 1;                        // 局部降级：跳过该角区，继续其余角区
    return XN_OK;
}

// ── 通用派生约束 G-1（07 篇 §2.1）：残料肋距 <= 2·D ─────────────────────────
// **超限报错、不自动夹紧**（P6 确定性 + 「不自动修正运动」）。
extern "C" XnStatus XnRest_CheckG1(double ribPitch, double restDia)
{
    if (!isfinite(ribPitch) || !isfinite(restDia)) {
        return XN_BAD_PARAM;
    }
    if (!(restDia > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (ribPitch > kRestG1Factor * restDia) {
        return XN_BAD_PARAM;              // 参数错误：不夹紧
    }
    return XN_OK;
}

// ── 多刀接力半径链（07 篇 §9.3：r_{k+1} = λ·r_k） ───────────────────────────
typedef struct XnRestRelayStep {
    double  radius;   ///< 本把刀的半径（mm）
    double  dia;      ///< 本把刀的直径（mm）
    int32_t index;    ///< 接力序号（0 起）
    int32_t feasible; ///< 非 0 = 本把刀可行（r <= 角区最小内切圆半径）
} XnRestRelayStep;

extern "C" XnStatus XnRest_PlanRelay(double r0, double minPocketR, double lambda,
                                      double initVol, double curVol, double volEps,
                                      int32_t maxSteps, XnRestRelayStep* out,
                                      int32_t cap, int32_t* n)
{
    if (out == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(r0) || !isfinite(minPocketR) || !isfinite(lambda) ||
        !isfinite(initVol) || !isfinite(curVol) || !isfinite(volEps)) {
        return XN_BAD_PARAM;
    }
    if (!(r0 > 0.0) || !(minPocketR > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (lambda < kRestRelayRatioMin || lambda > kRestRelayRatioMax) {
        return XN_BAD_PARAM;              // λ ∈ [0.5, 0.7]
    }
    if (maxSteps <= 0) {
        return XN_BAD_PARAM;
    }
    if (volEps < 0.0) {
        return XN_BAD_PARAM;
    }
    if (maxSteps > kRestRelayMax) {
        maxSteps = kRestRelayMax;         // 固定容量：超出按上限截断
    }
    /* 体积终止：残余体积已低于相对阈值 ⇒ 无需继续接力（07 篇 §9.3）。 */
    if (initVol > 0.0 && curVol < volEps * initVol) {
        *n = 0;
        return XN_OK;
    }
    int32_t k = 0;
    double r = r0;
    while (k < maxSteps) {
        if (k >= cap) {
            *n = k;                       // XN_OVERFLOW：写出需求数
            return XN_OVERFLOW;
        }
        out[k].radius = r;
        out[k].dia = 2.0 * r;
        out[k].index = k;
        out[k].feasible = (r <= minPocketR) ? 1 : 0;
        ++k;
        if (r <= minPocketR) {
            break;                        // 已达到角区可达下限：没有更小的刀可接力
        }
        const double rNext = lambda * r;  // 半径递推（乘法 ⇒ 无浮点累积漂移）
        if (rNext >= r) {
            break;                        // λ < 1 恒成立；此分支只为防御非有限输入
        }
        r = rNext;
    }
    *n = k;
    return XN_OK;
}

// ── 刀路骨架（**只定结构，不定坐标**） ───────────────────────────────────────
typedef struct XnRestMovePlan {
    int32_t    nMoves;                  ///< 骨架内的 Move 条数
    XnMoveKind kinds[kRestMovesMax];    ///< 每条 Move 的种类
    XnLinkKind links[kRestMovesMax];    ///< 每条 Move 的连接标记
} XnRestMovePlan;

extern "C" XnStatus XnRest_PlanMoves(int32_t nCuts, XnRestMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nCuts <= 0) {
        return XN_STRAT_EMPTY_REGION;    // 无切削段 ⇒ 无料可清
    }
    const int32_t nMoves = nCuts + 4;    // 快移 + 进刀 + 切削 + 退刀 + 抬刀
    if (nMoves > kRestMovesMax) {
        out->nMoves = nMoves;            // XN_OVERFLOW：写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;       // 快移到角区入口（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_LEAD_IN;     // 进刀段（切入残料前的过渡）
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t c = 0; c < nCuts; ++c) {
        out->kinds[i] = XN_MOVE_FEED;    // 沿前刀包络边界的等距清根段
        out->links[i] = (c == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_LEAD_OUT;    // 切出残料
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;       // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnRestStockTrust'`）。`memcpy` 只拷**对象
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

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnRestOpts* o, const XnStratCommon* c)
{
    /* **通用参数也是本族入口的入参**（`const XnStratCommon*`）⇒ 按 D-94 第三类
       浮点入参的规约，本族入口必须审它的**全部**浮点字段：`chordTol` / `stepover`
       / `safeZ`。`XnStrategy_Run` 在分派前已审过一遍（`Strategy.cpp` 的
       `sValidateCommon`），此处**再审一遍**是因为族入口本身是**导出的 C 符号**、
       可被直接链接调用——统一入口不是它唯一的调用者。
       NaN 穿过 `> 0` 类判据（比较恒假）⇒ 离散步长判据静默失效；`safeZ` 决定
       抬刀/快移参考高度，非有限 ⇒ 抬刀判据失效（抬不过腔口 ⇒ 快移穿工件）。*/
    if (!isfinite(c->chordTol) || !(c->chordTol > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(c->stepover) || !(c->stepover > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (c->passes < 1) {
        return XN_BAD_PARAM;                // 走刀次数至少 1
    }
    if (!isfinite(c->safeZ)) {
        return XN_BAD_PARAM;                // 安全面高度必须有限（负值 = 毛坯顶面）
    }
    if (o->relayMax <= 0 || o->relayMax > kRestRelayMax) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->restDia) || o->restDia < 0.0) {
        return XN_BAD_PARAM;              // 0 = 以工序刀具直径为准
    }
    if (!isfinite(o->resMinThk) || o->resMinThk < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->resMaxThk) || o->resMaxThk < 0.0) {
        return XN_BAD_PARAM;
    }
    if (o->resMinThk > o->resMaxThk) {
        return XN_BAD_PARAM;              // 窗口上下界颠倒
    }
    if (!isfinite(o->restClear) || o->restClear < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->relayRatio) || o->relayRatio < kRestRelayRatioMin ||
        o->relayRatio > kRestRelayRatioMax) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->relayVolEps) || o->relayVolEps <= 0.0 || o->relayVolEps > 0.5) {
        return XN_BAD_PARAM;
    }
    /* `trust` / `unreach` 是**公共头里的枚举字段**（宿主可写）⇒ 按位取值再判
       （读越界的枚举对象本身即 UB，D-109 ③）。判据与错误码**一律不动**（D-102 ①）。*/
    const int32_t trustRaw = sEnumRaw(o->trust);
    const int32_t unreachRaw = sEnumRaw(o->unreach);
    if (trustRaw != XN_REST_TRUST_SIMULATED && trustRaw != XN_REST_TRUST_PREDICTED) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (unreachRaw != XN_REST_UNREACH_SKIP && unreachRaw != XN_REST_UNREACH_FAIL) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族前置条件核对（残料模型是本族的一等输入：缺失即报错，不降级） ──────────
extern "C" XnStatus XnRest_CheckPre(const void* opts, int32_t hasStock)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnRestOpts* o = static_cast<const XnRestOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnRestOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    if (hasStock == 0) {
        return XN_STRAT_FAULT;            // 残料模型缺失 ⇒ 报错，不按名义余量清根
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_REST,
    "清根",
    XN_STRAT_FAMILY_REST,
    1u,                                             // 参数布局版本
    static_cast<int32_t>(sizeof(XnRestOpts)),       // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "清根需残料模型；默认只接受仿真权威残料"
};

extern "C" const XnStrategyDesc* XnRest_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：清根刀路生成（残料未接入 ⇒ 诚实桩） ──────────────────────────
extern "C" XnStatus XnRest_Generate(const void* opts, const XnStratCommon* common,
                                    XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待残料接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnRestOpts* o = static_cast<const XnRestOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnRestOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 残料接入点（诚实桩） ────────────────────────────────────────────────
       以下三步全部依赖残料模型（其查询契约已冻结但实现未落地）与几何内核
       （XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 残料列查询：厚度、已加工面标记（XN_MACHINED_YES 才具备清根资格）、
            角区最小口袋半径；
         ② 前刀扫掠包络重建 + 残料体布尔差（残料 R = 目标区域 \ S_prev）；
         ③ 角区提取与等距清根路径（沿 ∂F 内偏置 r_new 后与残料求交）。
       另需在生成前执行三道闸门：
         · 残料来源可信度：按 XnRest_ClassifyTrust 的三态判定（预测残料在
           缺省信任度下一律拒绝生成）；
         · 残料厚度窗口：按 XnRest_ClassifyWindow 核对窗口覆盖工序留量，
           并按 XnRest_ClassifyLayer 核对窗口下界不低于残料模型层厚；
         · 角区可达性与 G-1：按 XnRest_ClassifyReach 与 XnRest_CheckG1 核对。
       以上任一闸门不通过即不出刀路；**不得**静默降级为"按名义余量清根"。
       残料与几何缺一 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
    */
    return XN_NOT_IMPLEMENTED;
}

// ── 族登记锚点（**新增族不改核心**的接线点） ───────────────────────────────────
//
// @note 本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"**自报**给注册表核心。
//       锚点函数名按**文件名字母序**约定（XnStratFamily_<文件名>）⇒ 构建期的族
//       清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加一个 .cpp**：既不改核心
//       （src/Strategy/Strategy.cpp），也不改构建脚本。
// @note 登记顺序号（ordinal）决定本族在注册表里的**登记次序**（同号则按键名
//       升序）⇒ 既存族的槽位与登记顺序逐位不变；**新增族请取大于既有最大值**
//       的值（当前最大 10），以免既有族槽位位移。
extern "C" XnStatus XnStrategyInternal_RegisterFamily(
    int32_t ordinal,
    XnStatus (*gen)(const void* opts, const XnStratCommon* common, XnHandle op,
                    XnArena* arena, XnToolpath** out),
    const XnStrategyDesc* (*desc)(void),
    XnStatus (*check)(const void* opts, int32_t hasStock));

/// 本族在注册表中的**登记顺序号**（0 起；同号则按键名升序）。
constexpr int32_t kStratRegOrdinal = 8;

extern "C" XnStatus XnStratFamily_Rest(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnRest_Generate,
                                              &XnRest_StrategyDesc,
                                              &XnRest_CheckPre);
}
