/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   MultiAxis.cpp
 *  模块:   strategy（L6 刀路策略） / multiaxis（五轴综合策略族）
 *  职责:   五轴综合的族实现：参数表与缺省、六种刀轴策略求解、形态过渡（morph）
 *           链规划、刀轴转角上限复查与限位预判分级
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本族只管"生成什么刀轴"，不管"机床解不解决得出来"**（07 篇 §11）。关
 *      节角 A/B/C 属 L8，在选定机床后才产生；本族产出的是刀尖位置 + 刀轴向量。
 *      本族**不引用运动学层的类型**：L6 → L8 是向上跨越一层，07 篇 §11.3 明文
 *      否决（会形成 L6↔L8 双向依赖，破坏分层的单向性）。
 *
 *      **球头刀的中心零速问题决定了 λ 必须存在**（07 篇 §11.1）：刀轴严格沿法
 *      向时，球头刀的接触点位于球心正下方，该点线速度为 0，只靠自转切削 ⇒ 产
 *      生"抛光摩擦"而非切削，效率极低且烧刀。λ（前/后角）的唯一作用就是把接触
 *      点沿球面偏移，偏心距 e = R_ball·sin λ。**R_ball 是球头半径**，与刀半径
 *      R、摆动半径 rc 是三个互不相干的量（D-28）——本族只用 R_ball 算偏心距。
 *
 *      **形态过渡必须用球面插值，且必须复查转角上限**（07 篇 §11.2）。本族对
 *      过渡链一律调用 L1 的球面线性插值入口，**不用**分量线性插值再归一化——
 *      后者改变角度随时间的分布（先快后慢），使角速度不可控、机床抖动。混合
 *      策略的权重插值同样走球面插值，与 morph 链同源。
 *
 *      **奇异的应对是"不制造奇异"，而不是"处理奇异"**。本族能承担且必须承担
 *      的是：① 刀轴场连续（相邻刀位夹角不超过转角上限）；② 策略边界处的刀轴
 *      跳变一律用 morph 链过渡，**不得直接跨接**。
 *
 *      **限位预判分三级，本族只直接实现第一级的降级形态**（07 篇 §11.3）：
 *        · 级别 1（静态可达性，零成本）：保守包络检查。**结果不是硬失败**：
 *          保守包络误报率高，硬失败会拒掉大量本可加工的刀路；超出者记诊断、
 *          仍生成刀路。
 *        · 级别 2（采样探测）：**回调契约已冻结**（07 篇 D-08 的原型；台账 23 篇 ③
 *          采纳）⇒ 本族实现**独立的新入口** `XnMultiAxis_ProbeSample`（**新结构体
 *          + 新入口**；**注入点不放族 opts**——族 opts 带精确 `structSize` 校验 ⇒
 *          追加字段 ≡ 破坏性变更）。**宿主可在求解过程中提供探测信息**。
 *          ★ **族 opts 的 `probe = SAMPLE` 仍被显式拒绝**（opts 装不下回调 ⇒
 *          级别 2 的能力由独立入口承载；**不得静默降级为级别 1**）。
 *        · 级别 3（完整 IK）：由 L8 批量求解完成，超限时把首个坏点索引回报给
 *          L6，由 L6 切换刀轴策略或收紧 λ——**不在 L6 的返回码里**。
 *
 *      **G-1 不适用本族**：G-1（07 篇 §2.1）约束的是"相邻刀路的径向间距"，
 *      而本族**不产出刀路间距**——它产出的是刀轴向量与刀尖轨迹，刀轨间距由
 *      被驱动的覆盖型族（流线 / 等距 / 平行）承担。故本族既不做 G-1 核对，
 *      也不承担 G-1 的判据量；把间距判据塞进刀轴族会让一个量出现两个宿主。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 -DXN_WITH_XK=OFF 构建，曲面法向、
 *      切向、前进方向与可达性包络的求取均不在链接里。凡必须做真实几何运算
 *      才能出刀路的路径返回 XN_NOT_IMPLEMENTED（MILD）并**不写出参**。**缺的
 *      三块 XK 能力**：
 *        ① 接触点处的曲面法向与切向（法向取自曲面二阶形式）；
 *        ② 刀路前进方向的切向量（用于 SWARM / TOWARD / CONE 的定向）；
 *        ③ 真实可达性包络（07 篇 §17 D-09 的入口尚未冻结，当前只能用行程盒
 *           + 刀身长度做保守包络，**会产生误报**）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、缺省值、参数表与键名、
 *      六种刀轴策略的求解、球面插值、偏心距、morph 链规划、刀轴转角上限复查、
 *      限位预判分级、行程盒保守包络检查、刀路骨架编排。
 *
 *      **层内符号（不经公共头暴露；公共头是冻结的 ABI 面）**：本文件另导出
 *      族描述符提供者与族生成入口（供注册表分派），以及上列各项判据入口。
 *      **注册表接线不在本文件**：Strategy.cpp 的分派表属 W21a，本组不修改他组
 *      文件，接线由负责人统一完成。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、math/pos、math/axisfield、tool/tool、
 *           motion/toolpath、strategy/common、strategy/strategy、
 *           strategy/multiaxis
 *  导出:   XnMultiAxis_DefaultOpts、XnMultiAxis_AskParams、
 *           XnMultiAxis_ProbeSample（级别 2 采样探测的新入口）
 *           （族登记锚点 XnStratFamily_MultiAxis 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnMultiAxisOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 XN_MOVE_RAPID / XN_MOVE_FEED / XN_MOVE_ARC /
 *          XN_MOVE_LEAD_IN / XN_MOVE_LEAD_OUT / XN_MOVE_ARC_MORPH；
 *          失败路径不改写调用方出参（XN_OVERFLOW 写出需求数）；遍历按索引升序；
 *          **探测入口的失败期不改写 `*out`**；**被探测刀位的 6 个浮点分量
 *          逐字段有限**（非有限 ⇒ XN_BAD_PARAM，不夹取、不换缺省）
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev5  W300②：**追加**级别 2 采样探测的**回调型新入口**
 *                    `XnMultiAxis_ProbeSample`（原型逐字取自《07 篇》§17 D-08；
 *                    台账 23 篇 ③ 采纳）——**新结构体 + 新入口**，**注入点不放族
 *                    opts**（族 opts 带精确 `structSize` 校验 ⇒ 追加字段 ≡ 破坏性
 *                    变更）⇒ **`XnMultiAxisOpts` 一字未改**。
 *                    ★ **有限性守卫**：回调方向为引擎 → 宿主 ⇒ 宿主写出的数据对
 *                    引擎是入方向 ⇒ 探测前与**回调后**各做一遍逐字段有限性检查
 *                    （非有限 ⇒ `XN_BAD_PARAM`，**不夹取、不换缺省**）；守卫**先于
 *                    任何出参写入** ⇒ 失败期 `*out` 逐字节未改写。
 *                    ★ **族 opts 的 `probe = SAMPLE` 仍被显式拒绝**（opts 装不下
 *                    回调；**不静默降级为级别 1**）⇒ 既有判据与错误码**一字未动**。
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 9
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W73：清掉"读枚举判越界"这一类 UB（D-109 ③）——`strategy` /
 *                      `secondary` / `probe` 先**按位**取整数值再判范围（`memcpy` 只拷
 *                      对象表示、不做枚举转换 ⇒ 越界值不触发 UB）。判据与错误码**一律
 *                      不动**（D-102 ①）。本族的**刀轴求解**与**限位预判分级**两处
 *                      入口，其形参本就是 `int32_t`（**不是枚举**）⇒ 无枚举读 ⇒ 不动。
 *      2026-10-20  rev2  W63：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 W21b2：五轴族实现；几何段为诚实桩）
 *============================================================================*/

// ── 契约缺口登记（现象 → 依据 → 处置 → 待裁） ─────────────────────────────────
// ① **级别 1 静态包络的行程盒无法由 L6 直接派生**
//    现象：XnLimit.travel 是**物理串联序**的六轴行程（Machine.h 的运动链注
//          记：关节序不必是 X/Y/Z），不是工件系的 XYZ 盒；本族也没有把
//          "关节行程"换算成"工件系可达域"的入口。
//    依据：07 篇 §11.3 级别 1（行程盒 + 刀身长度的保守包络，产生误报）；
//          07 篇 §17 D-09（真正的可达性包络查询入口尚未冻结）。
//    处置：保守包络判据以**显式的工件系行程盒**为入参（层内入口），换算与
//          保守化由 L11/Plan 承担；本族只做"刀尖与刀柄端面是否落在盒内"的
//          判定，且**只记诊断、不硬失败**。
//    待裁：D-09 的可达性包络入口冻结后，改为直接调用该入口。
// ② **刀轴转角上限复查超限的失败码未在族契约中枚举**
//    现象：MultiAxis.h 未列该情形的失败码（族内四类码只覆盖"不可达/公差/
//          过切"），而"刀轴场不连续且无法在转角上限内弥合"需要一个码。
//    依据：07 篇 §11.2 的修复承诺（复查 maxAxisTurn <= 刀轴转角上限）；
//          MultiAxis.h 说明段（本族以"刀轴场连续"履行"不制造奇异"的义务）。
//    处置：本族取 XN_STRAT_UNREACHABLE（"该策略/参数组合不可执行"），并在此
//          登记该映射；**本族不自行新增细分码**（是否补见下「待裁」）。
//    ★ 订正（2026-10-23，W243；台账条目待登记）：原句「**不新增枚举**（枚举即 ABI，
//          改动须走公共头变更）」**过强**——按 01 篇 §6.2 纪律 1，错误码**只能追加**
//          （新增码追加到所属模块段的**末尾**）⇒ **追加**一个新错误码/枚举值到已冻结
//          的公共头**不是破坏性变更**（宿主不需要改代码；先例：IO 段的 5 个码就是
//          冻结后补入的，见 `include/XN/Core/Status.h` 的「L12 数据交换段错误码」登记，
//          2026-10-13）。**但追加会让 ABI 基线的条目数变化**（MACRO 计数 +1）
//          ⇒ ⇒ **须重拍基线**，且按 D-77「漂移必须事先登记、不得用重拍洗掉」
//          **事先登记**那条漂移。
//          **真正破坏性的是三类**：① **改既有码的值**；② **删码**；
//          ③ **改既有类型布局/签名**。
//    待裁：负责人裁定是否新增 L6 段失败枚举（XN_SEG_STRATEGY 段内的细分码）。
// ③ **级别 2 采样探测的回调类型未冻结**（**本波已清偿，见下方"处置"**）
//    现象：07 篇 D-08 的"由 L7/L8 注入的探测回调"类型尚未冻结。
//    依据：MultiAxis.h 说明段（级别 2 在此之前不可用，实现须显式拒绝该取值，
//          不得静默降级为级别 1）。
//    处置（**2026-10-23，W300②**）：**回调类型已冻结并落地**——原型逐字取自
//          《07 篇》§17 D-08（`XnStatus (*XnReachProbe)(void* user, const XnVec3*
//          tip, const XnAxis* axis)`；台账 23 篇 ③ 已采纳），实现为**独立的
//          新结构体 + 独立的新入口** `XnMultiAxis_ProbeSample`（**注入点不放族
//          opts**：族 opts 带精确 `structSize` 校验 ⇒ 追加字段 ≡ 破坏性变更）。
//          ⇒ **本族 opts 的 `probe = SAMPLE` 仍被显式拒绝**（`XN_NOT_IMPLEMENTED`，
//          **不静默降级为级别 1**）：opts 结构体**装不下回调**，级别 2 的能力由
//          **独立入口**承载 ⇒ 两条路径各司其职、互不冒充。
//    待裁：**注入点是否进一步下沉到 L11（Plan）的分派面**（台账 23 篇 ③② 已裁
//          "分派落在 L11"）——本波**不做**（属分派面的事，本单只给族一条探测通道）。
// ④ **分区权重场未冻结 ⇒ 只支持标量权重**
//    现象：07 篇 §11.1 的"分区权重插值"需要一张随位置变化的权重场，其契约
//          尚未冻结。
//    依据：MultiAxis.h 的 blendWeight 字段注记。
//    处置：本族按标量权重实现（混合插值走球面插值，与 morph 链同源）。
//    待裁：权重场契约冻结后扩展。

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Math/Pos.h"
#include "XN/Math/AxisField.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/MultiAxis.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 族内常量 ────────────────────────────────────────────────────────────────

/// 弧度与角度的换算因子（deg → rad）。
constexpr double kMultiAxisDeg2Rad = 3.14159265358979323846 / 180.0;

/// 前后角 λ 的上限（deg）：§11.1 的工业惯例是 15°–30°，上限取宽以容纳特种工艺。
constexpr double kMultiAxisLeadMaxDeg = 60.0;

/// 锥角 γ 的上限（deg）：与主轴轴线的夹角超过 90° 即失去"偏摆"意义。
constexpr double kMultiAxisConeMaxDeg = 90.0;

/// 刀轴转角上限的上限（deg/Move）：超过该值机床必然抖动，无工程意义。
constexpr double kMultiAxisTurnMaxDeg = 45.0;

/// 刀路骨架的 Move 条数上限（固定容量；刀位条数由目标面集决定）。
constexpr int32_t kMultiAxisMovesMax = 64;

/// morph 链的插值步数上限（固定容量；步数由转角与单步上限决定）。
constexpr int32_t kMultiAxisMorphMax = 64;

// ── 参数表（借用视图；与 XnMultiAxisOpts 的字段一一对应） ──────────────────────
// **键名带族前缀 ma_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布
//   不得改名——改名等于让已存档的工艺模板静默丢参数。
static const XnParamDesc s_params[] = {
    { "ma_probestride", XN_PARAM_INT,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, probeStride)),
      1.0, 1000.0, 50.0, 3, "个", "采样预判的刀位间隔（级别 2 用）" },
    { "ma_fixedaxis", XN_PARAM_VEC3,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, fixedAxis)),
      0.0, 0.0, 0.0, 1, nullptr, "FIXED 策略的固定刀轴向量（工件系）" },
    { "ma_coneangle", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, coneAngle)),
      0.1, 90.0, 30.0, 1, "deg", "偏摆策略的锥角 γ（与主轴轴线）" },
    { "ma_leadangle", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, leadAngle)),
      0.0, 60.0, 15.0, 0, "deg", "前后角 λ（法向绕切向的倾角）" },
    { "ma_maxaxisturn", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, maxAxisTurn)),
      0.01, 45.0, 1.5, 0, "deg", "相邻刀位刀轴夹角的硬上限" },
    { "ma_blendweight", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, blendWeight)),
      0.0, 1.0, 0.5, 3, nullptr, "混合模式中副策略的权重" },
    { "ma_strategy", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, strategy)),
      1.0, 6.0, 1.0, 0, nullptr, "主刀轴策略" },
    { "ma_secondary", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, secondary)),
      1.0, 6.0, 1.0, 0, nullptr, "混合模式的副策略（仅 BLEND 生效）" },
    { "ma_probe", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnMultiAxisOpts, probe)),
      1.0, 3.0, 2.0, 3, nullptr, "限位预判级别" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入五轴综合加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnMultiAxis_DefaultOpts(XnMultiAxisOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnMultiAxisOpts));
    opts->probeStride = 50;              // 07 篇 §11.3 的缺省采样间隔
    opts->pad0 = 0;
    opts->fixedAxis.x = 0.0;
    opts->fixedAxis.y = 0.0;
    opts->fixedAxis.z = 1.0;             // 工件系的 +Z（与主轴平行）
    opts->coneAngle = 30.0;              // 偏摆角（仅 CONE 策略生效）
    opts->leadAngle = 15.0;              // 07 篇 §11.1 的工程缺省前后角
    opts->maxAxisTurn = 1.5;             // 07 篇 §11.2 的 morph 单步缺省
    opts->blendWeight = 0.5;             // 标量权重（分区权重场尚未冻结）
    opts->strategy = XN_MULTIAXIS_STRATEGY_NORMAL;
    opts->secondary = XN_MULTIAXIS_STRATEGY_NORMAL;   // 缺省与主策略同 ⇒ 退化为恒等
    opts->probe = XN_MULTIAXIS_PROBE_STATIC;
    opts->pad1 = 0;
}

// ── 查询五轴综合加工的参数描述表（借用视图） ───────────────────────────────────
extern "C" XnStatus XnMultiAxis_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 内部几何辅助（匿名命名空间：不对外承诺符号） ──────────────────────────────
namespace {

/// Rodrigues 旋转：把 v 绕单位轴 k 转 thetaRad 弧度。
/// **不调用 sincos**（禁融合；用 sin/cos 组合），逐位可复现。
void sRotate(const XnAxis* k, const XnVec3* v, double thetaRad, XnVec3* out)
{
    const double c = cos(thetaRad);
    const double s = sin(thetaRad);
    const double kv = k->x * v->x + k->y * v->y + k->z * v->z;
    const double cx = k->y * v->z - k->z * v->y;
    const double cy = k->z * v->x - k->x * v->z;
    const double cz = k->x * v->y - k->y * v->x;
    out->x = v->x * c + cx * s + k->x * kv * (1.0 - c);
    out->y = v->y * c + cy * s + k->y * kv * (1.0 - c);
    out->z = v->z * c + cz * s + k->z * kv * (1.0 - c);
}

/// 两单位向量之间的夹角（deg，落在 [0, 180]）。
double sAngleDeg(const XnAxis* a, const XnAxis* b)
{
    double dot = a->x * b->x + a->y * b->y + a->z * b->z;
    if (dot > 1.0) {
        dot = 1.0;
    }
    if (dot < -1.0) {
        dot = -1.0;
    }
    return acos(dot) / kMultiAxisDeg2Rad;
}

/// 叉积的模（用于判定退化：两向量平行）。
double sCrossLen(const XnVec3* a, const XnVec3* b)
{
    const double cx = a->y * b->z - a->z * b->y;
    const double cy = a->z * b->x - a->x * b->z;
    const double cz = a->x * b->y - a->y * b->x;
    return sqrt(cx * cx + cy * cy + cz * cz);
}

}  // namespace

// ── 偏心距（07 篇 §11.1：e = R_ball·sin λ；R_ball 是球头半径，D-28） ──────────
extern "C" XnStatus XnMultiAxis_Eccentricity(double rBall, double leadAngleDeg,
                                             double* eOut)
{
    if (eOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(rBall) || !isfinite(leadAngleDeg)) {
        return XN_BAD_PARAM;
    }
    if (rBall < 0.0 || leadAngleDeg < 0.0) {
        return XN_BAD_PARAM;
    }
    *eOut = rBall * sin(leadAngleDeg * kMultiAxisDeg2Rad);
    return XN_OK;
}

// ── 刀轴策略求解所需的上下文（几何量由阶段①/②提供） ─────────────────────────
typedef struct XnMultiAxisCtx {
    XnAxis normal;    ///< 接触点处的曲面法向（单位向量）
    XnAxis tangent;   ///< 面内切向（垂直于前进方向；SWARM / TOWARD 的转轴）
    XnAxis feedDir;   ///< 刀路前进方向（单位向量；CONE 的定向）
    XnAxis spindle;   ///< 主轴轴线（单位向量；CONE 策略用）
    XnAxis fixedAxis; ///< 固定刀轴（单位向量；FIXED 策略用）
    double leadDeg;   ///< 前后角 λ（deg）
    double coneDeg;   ///< 锥角 γ（deg）
    double weight;    ///< 副策略权重（0..1；BLEND 用）
} XnMultiAxisCtx;

/// 求解单个刀位的刀轴向量。
extern "C" XnStatus XnMultiAxis_AxisFor(int32_t strategy, int32_t secondary,
                                        const XnMultiAxisCtx* ctx, XnAxis* out)
{
    if (ctx == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(ctx->leadDeg) || !isfinite(ctx->coneDeg) || !isfinite(ctx->weight)) {
        return XN_BAD_PARAM;
    }
    if (ctx->weight < 0.0 || ctx->weight > 1.0) {
        return XN_BAD_PARAM;
    }
    if (strategy == XN_MULTIAXIS_STRATEGY_NONE || strategy < 0) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }

    XnAxis axis;
    XnAxis_Normalize(&axis);
    if (strategy == XN_MULTIAXIS_STRATEGY_NORMAL) {
        axis = ctx->normal;
    } else if (strategy == XN_MULTIAXIS_STRATEGY_SWARM) {
        // 远离前进方向：法向绕切向朝"远离前进方向"倾 λ（07 篇 §11.1 的负号）。
        sRotate(&ctx->tangent, &ctx->normal, -ctx->leadDeg * kMultiAxisDeg2Rad, &axis);
    } else if (strategy == XN_MULTIAXIS_STRATEGY_TOWARD) {
        // 朝向：法向绕切向朝"迎着前进方向"倾 λ（07 篇 §11.1 的正号）。
        sRotate(&ctx->tangent, &ctx->normal, ctx->leadDeg * kMultiAxisDeg2Rad, &axis);
    } else if (strategy == XN_MULTIAXIS_STRATEGY_FIXED) {
        axis = ctx->fixedAxis;
    } else if (strategy == XN_MULTIAXIS_STRATEGY_CONE) {
        // 偏摆：刀轴与主轴轴线成固定锥角 γ，绕"主轴 × 前进方向"的叉积轴旋转。
        const double cl = sCrossLen(&ctx->spindle, &ctx->feedDir);
        if (!(cl > 1.0e-9)) {
            return XN_MATH_SINGULAR;      // 主轴与前进方向平行 ⇒ 偏摆轴不唯一
        }
        XnAxis k;
        k.x = (ctx->spindle.y * ctx->feedDir.z - ctx->spindle.z * ctx->feedDir.y) / cl;
        k.y = (ctx->spindle.z * ctx->feedDir.x - ctx->spindle.x * ctx->feedDir.z) / cl;
        k.z = (ctx->spindle.x * ctx->feedDir.y - ctx->spindle.y * ctx->feedDir.x) / cl;
        sRotate(&k, &ctx->spindle, ctx->coneDeg * kMultiAxisDeg2Rad, &axis);
    } else if (strategy == XN_MULTIAXIS_STRATEGY_BLEND) {
        if (secondary == XN_MULTIAXIS_STRATEGY_NONE || secondary < 0) {
            return XN_BAD_PARAM;
        }
        if (secondary == strategy) {
            axis = ctx->normal;          // 主副同策 ⇒ 退化为法向
            if (strategy != XN_MULTIAXIS_STRATEGY_NORMAL) {
                XnStatus st = XnMultiAxis_AxisFor(strategy, secondary, ctx, &axis);
                if (st != XN_OK) {
                    return st;
                }
            }
        } else {
            XnAxis sub;
            const XnStatus st = XnMultiAxis_AxisFor(secondary, XN_MULTIAXIS_STRATEGY_NONE,
                                                     ctx, &sub);
            if (st != XN_OK) {
                return st;
            }
            const XnStatus stMain = XnMultiAxis_AxisFor(strategy,
                                                         XN_MULTIAXIS_STRATEGY_NONE,
                                                         ctx, &axis);
            if (stMain != XN_OK) {
                return stMain;
            }
            // **球面插值**：与 morph 链同源；分量线性插值再归一化会改变角度随
            // 时间的分布（先快后慢），角速度不可控（07 篇 §11.2）。
            const XnStatus stSlerp = XnAxis_Slerp(&axis, &sub, ctx->weight, &axis);
            if (stSlerp != XN_OK) {
                return stSlerp;
            }
        }
    } else {
        return XN_BAD_PARAM;              // 越界策略值
    }

    const XnStatus stNorm = XnAxis_Normalize(&axis);
    if (stNorm != XN_OK) {
        return stNorm;                   // 零长度刀轴：数学段奇异，不伪装成策略段失败
    }
    *out = axis;
    return XN_OK;
}

// ── morph 链规划（07 篇 §11.2：n = max(1, ceil(θ / 单步上限))） ───────────────
typedef struct XnMultiAxisMorphPlan {
    int32_t nSteps;    ///< 过渡链的插值步数（含终点；不含起点）
    double  totalDeg;  ///< 两端刀轴的夹角（deg）
} XnMultiAxisMorphPlan;

extern "C" XnStatus XnMultiAxis_PlanMorph(const XnAxis* a0, const XnAxis* a1,
                                           double stepDeg, XnMultiAxisMorphPlan* out)
{
    if (a0 == nullptr || a1 == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(stepDeg) || !(stepDeg > 0.0)) {
        return XN_BAD_PARAM;              // 单步转角上限必须为正
    }
    const double theta = sAngleDeg(a0, a1);
    if (!isfinite(theta)) {
        return XN_MATH_DEGENERATE;
    }
    const double raw = ceil(theta / stepDeg);
    if (!isfinite(raw) || raw > static_cast<double>(kMultiAxisMorphMax)) {
        return XN_OVERFLOW;              // 步数超出固定容量：写出需求数
    }
    int32_t n = static_cast<int32_t>(raw);
    if (n < 1) {
        n = 1;                           // 夹角为 0 时仍需一步（终点本身）
    }
    out->nSteps = n;
    out->totalDeg = theta;
    return XN_OK;
}

// ── morph 链上的第 t 个刀轴（球面插值；t ∈ [0, 1]） ──────────────────────────
extern "C" XnStatus XnMultiAxis_MorphAxis(const XnAxis* a0, const XnAxis* a1,
                                           double t, XnAxis* out)
{
    if (a0 == nullptr || a1 == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    return XnAxis_Slerp(a0, a1, t, out);
}

// ── 刀轴转角上限复查（07 篇 §11.2 的修复承诺） ───────────────────────────────
extern "C" XnStatus XnMultiAxis_ClassifyAxisTurn(double maxTurnDeg, double limitDeg)
{
    if (!isfinite(maxTurnDeg) || !isfinite(limitDeg)) {
        return XN_BAD_PARAM;
    }
    if (!(limitDeg > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (maxTurnDeg > limitDeg) {
        return XN_STRAT_UNREACHABLE;      // 刀轴场不连续且无法在上限内弥合
    }
    return XN_OK;
}

// ── 限位预判分级（级别 2 显式拒绝，不静默降级为级别 1） ───────────────────────
extern "C" XnStatus XnMultiAxis_ClassifyProbe(int32_t probe)
{
    if (probe == XN_MULTIAXIS_PROBE_OFF || probe == XN_MULTIAXIS_PROBE_STATIC) {
        return XN_OK;
    }
    if (probe == XN_MULTIAXIS_PROBE_SAMPLE) {
        return XN_NOT_IMPLEMENTED;        // 级别 2 的探测回调契约未冻结（07 篇 D-08）
    }
    return XN_BAD_PARAM;                  // 哨兵值与越界值一律拒绝
}

// ── 级别 1 静态包络（保守；误报率高 ⇒ 只记诊断，不硬失败） ────────────────────
typedef struct XnMultiAxisBox {
    XnVec3 bbMin;   ///< 行程盒最小角（工件系，mm）
    XnVec3 bbMax;   ///< 行程盒最大角（工件系，mm）
} XnMultiAxisBox;

extern "C" XnStatus XnMultiAxis_CheckStaticLimit(const XnVec3* tip, const XnAxis* axis,
                                                  const XnMultiAxisBox* box,
                                                  double fluteToHolder, int32_t* overOut)
{
    if (tip == nullptr || axis == nullptr || box == nullptr || overOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(fluteToHolder) || fluteToHolder < 0.0) {
        return XN_BAD_PARAM;
    }
    *overOut = 0;
    /* 刀柄端面：沿刀轴自刀尖回溯刀身长度（保守包络的上界）。 */
    const XnVec3 holder = {
        tip->x + axis->x * fluteToHolder,
        tip->y + axis->y * fluteToHolder,
        tip->z + axis->z * fluteToHolder
    };
    const double pt[3] = {tip->x, tip->y, tip->z};
    const double hd[3] = {holder.x, holder.y, holder.z};
    const double lo[3] = {box->bbMin.x, box->bbMin.y, box->bbMin.z};
    const double hi[3] = {box->bbMax.x, box->bbMax.y, box->bbMax.z};
    for (int32_t i = 0; i < 3; ++i) {
        if (!isfinite(pt[i]) || !isfinite(hd[i])) {
            return XN_BAD_PARAM;
        }
        if (hd[i] < lo[i] || hd[i] > hi[i] || pt[i] < lo[i] || pt[i] > hi[i]) {
            *overOut = 1;                  // 超出包络：记诊断，仍生成刀路
        }
    }
    return XN_OK;
}

// ── 刀路骨架（**只定结构，不定坐标**） ───────────────────────────────────────
typedef struct XnMultiAxisMovePlan {
    int32_t    nMoves;                     ///< 骨架内的 Move 条数
    XnMoveKind kinds[kMultiAxisMovesMax];  ///< 每条 Move 的种类
    XnLinkKind links[kMultiAxisMovesMax];  ///< 每条 Move 的连接标记
} XnMultiAxisMovePlan;

extern "C" XnStatus XnMultiAxis_PlanMoves(int32_t nCuts, int32_t nMorph,
                                           XnMultiAxisMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nCuts <= 0) {
        return XN_STRAT_EMPTY_REGION;      // 无切削段 ⇒ 无材料可去
    }
    if (nMorph < 0) {
        return XN_BAD_PARAM;
    }
    const int32_t nMoves = nCuts + nMorph + 4;   // 快移 + 进刀 + 切削 + 形变 + 退刀 + 抬刀
    if (nMoves > kMultiAxisMovesMax) {
        out->nMoves = nMoves;              // XN_OVERFLOW：写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;         // 快移到首点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_LEAD_IN;       // 进刀段
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t c = 0; c < nCuts; ++c) {
        out->kinds[i] = XN_MOVE_FEED;      // 切削段（弧段由几何段细化为 XN_MOVE_ARC）
        out->links[i] = (c == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    for (int32_t m = 0; m < nMorph; ++m) {
        out->kinds[i] = XN_MOVE_ARC_MORPH; // 刀轴渐变过渡（只动 axis 不动 pt）
        out->links[i] = XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_LEAD_OUT;      // 切出
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;         // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷（UBSan：`load of value
// 99, which is not a valid value for type 'XnMultiAxisStrategy'`）。`memcpy` 只拷
// **对象表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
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
static XnStatus sValidateOpts(const XnMultiAxisOpts* o, const XnStratCommon* c)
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
    if (o->probeStride < 1) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->coneAngle) || !(o->coneAngle > 0.0) ||
        o->coneAngle > kMultiAxisConeMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->leadAngle) || o->leadAngle < 0.0 ||
        o->leadAngle > kMultiAxisLeadMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->maxAxisTurn) || !(o->maxAxisTurn > 0.0) ||
        o->maxAxisTurn > kMultiAxisTurnMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->blendWeight) || o->blendWeight < 0.0 || o->blendWeight > 1.0) {
        return XN_BAD_PARAM;
    }
    /* `strategy` / `secondary` / `probe` 是**公共头里的枚举字段**（宿主可写）⇒ 按位
       取值再判（读越界的枚举对象本身即 UB，D-109 ③）。判据与错误码**一律不动**
       （D-102 ①）。*/
    const int32_t stratRaw = sEnumRaw(o->strategy);
    const int32_t secRaw = sEnumRaw(o->secondary);
    const int32_t probeRaw = sEnumRaw(o->probe);
    if (stratRaw != XN_MULTIAXIS_STRATEGY_NORMAL &&
        stratRaw != XN_MULTIAXIS_STRATEGY_SWARM &&
        stratRaw != XN_MULTIAXIS_STRATEGY_TOWARD &&
        stratRaw != XN_MULTIAXIS_STRATEGY_FIXED &&
        stratRaw != XN_MULTIAXIS_STRATEGY_CONE &&
        stratRaw != XN_MULTIAXIS_STRATEGY_BLEND) {
        return XN_BAD_PARAM;               // 哨兵值与越界值一律拒绝
    }
    if (secRaw != XN_MULTIAXIS_STRATEGY_NORMAL &&
        secRaw != XN_MULTIAXIS_STRATEGY_SWARM &&
        secRaw != XN_MULTIAXIS_STRATEGY_TOWARD &&
        secRaw != XN_MULTIAXIS_STRATEGY_FIXED &&
        secRaw != XN_MULTIAXIS_STRATEGY_CONE &&
        secRaw != XN_MULTIAXIS_STRATEGY_BLEND) {
        return XN_BAD_PARAM;
    }
    if (probeRaw != XN_MULTIAXIS_PROBE_OFF && probeRaw != XN_MULTIAXIS_PROBE_STATIC &&
        probeRaw != XN_MULTIAXIS_PROBE_SAMPLE) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_MULTIAXIS,
    "五轴综合",
    XN_STRAT_FAMILY_MULTIAXIS,
    1u,                                                // 参数布局版本
    static_cast<int32_t>(sizeof(XnMultiAxisOpts)),    // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "五轴综合需刀轴可控的机床；采样预判（级别 2）的回调契约尚未冻结"
};

extern "C" const XnStrategyDesc* XnMultiAxis_StrategyDesc(void)
{
    return &s_desc;
}

// ── 级别 2 采样探测（07 篇 §11.3；回调原型见《07 篇》§17 D-08） ────────────────
//
//  **注入点不在族 opts 里**：族 opts 带**精确 `structSize` 校验** ⇒ 往里追加字段
//  ≡ **破坏性变更**（台账 23 篇 ③ 的标准处置是"新结构体 + 新入口"）⇒ 本族实现
//  的是**独立的新结构体 + 独立的新入口**（`XnMultiAxis_ProbeSample`），
//  **既有 `XnMultiAxisOpts` 一字未改**。
//
//  **调用契约**（本族自己定的，可执行判据见 `tests/Unit/TestStrategy.cpp`）：
//    ① 被探测的刀位索引 = `k * stride`（k = 0, 1, 2, …，只要 `k*stride < nSamples`）
//       ⇒ 索引 0 必被探测；探测次数 = `ceil(nSamples / stride)`；**按索引升序**。
//    ② **在首个未通过处停止**（07 篇 §11.3「记录首个超限刀位索引」）。
//    ③ 回调返回值：`XN_OK` = 通过；**任何非 `XN_OK` 的码** = 未通过。
//    ④ **回调可为空** ⇒ 不探测（`nProbed = 0`、`firstBadIndex = -1`）。
//
//  **有限性守卫**（本单硬约束）：回调方向是**引擎 → 宿主** ⇒ **宿主写出的数据
//  对引擎是入方向** ⇒ 宿主**可能**传入非有限值 ⇒ 引擎**逐字段**守卫：
//    ① **探测前**：被探测刀位的 6 个浮点分量逐个 `isfinite`（NaN / ±Inf ⇒
//       `XN_BAD_PARAM`，**不夹取、不换缺省**）；
//    ② **回调后**：再查一遍（回调**可能**写坏它拿到的刀位）⇒ 同样 `XN_BAD_PARAM`。
//  ★ 守卫**先于任何出参写入** ⇒ 失败期 `*out` **逐字节未改写**。
//
//  **返回值口径**：本入口是**探测服务**，**不是策略判决** ⇒ 探测到未通过的刀位
//  **不转成引擎自身的失败码**，而是**由出参给出**（同《07 篇》§11.3 级别 3 的
//  「**不在 L6 的返回码里**」）——否则失败期不得写出参的纪律会把"首个坏点索引"
//  一并吞掉（那正是级别 2 存在的意义）。
extern "C" XnStatus XnMultiAxis_ProbeSample(const XnMultiAxisProbeRequest* req,
                                             XnMultiAxisProbeResult* out)
{
    if (req == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    /* 布局自证：请求与结果的首字段 `structSize` 都必须等于当前布局的字节数，
       不等即失败（**不静默按旧布局解释**）。 */
    if (req->structSize != static_cast<int32_t>(sizeof(XnMultiAxisProbeRequest))) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnMultiAxisProbeResult))) {
        return XN_BAD_PARAM;
    }
    if (req->stride < 1) {
        return XN_BAD_PARAM;                  // 采样间隔至少 1（否则探测点重复/退化）
    }
    if (req->nSamples < 0) {
        return XN_BAD_PARAM;                  // 刀位数不能为负
    }
    if (req->nSamples > 0 && req->samples == nullptr) {
        return XN_BAD_PARAM;                  // 有刀位却没给数组 ⇒ 必读越界
    }

    int32_t nProbed = 0;
    int32_t firstBadIndex = -1;
    XnStatus firstBadStatus = XN_OK;

    /* 回调可为空 ⇒ **不探测**：不读刀位数组 ⇒ 刀位里的非有限值**不判**
       （不读 ⇒ 不判，D-94）。 */
    if (req->probe != nullptr) {
        int32_t i = 0;
        while (i < req->nSamples) {
            const XnMultiAxisProbeSample& s = req->samples[i];
            /* 探测前的有限性守卫：宿主写出的数据对引擎是入方向 ⇒ 逐字段判有限。
               **不夹取、不换缺省、不用 0 顶替**（NaN 穿过一切 `> tol` 判据 ⇒
               判据静默失效）。 */
            if (!isfinite(s.tip.x) || !isfinite(s.tip.y) || !isfinite(s.tip.z) ||
                !isfinite(s.axis.x) || !isfinite(s.axis.y) || !isfinite(s.axis.z)) {
                return XN_BAD_PARAM;
            }
            const XnStatus st = req->probe(req->user, &s.tip, &s.axis);
            ++nProbed;
            /* 回调**可能**写坏它拿到的刀位（宿主写出的数据对引擎是入方向）
               ⇒ 回调返回后再查一遍；非有限 ⇒ 同样 `XN_BAD_PARAM`。 */
            if (!isfinite(s.tip.x) || !isfinite(s.tip.y) || !isfinite(s.tip.z) ||
                !isfinite(s.axis.x) || !isfinite(s.axis.y) || !isfinite(s.axis.z)) {
                return XN_BAD_PARAM;
            }
            if (st != XN_OK) {
                /* 探测未通过（不可达 / 超限 / 求解失败）⇒ 记录**首个**未通过索引
                   并停止（07 篇 §11.3）。`XN_MACH_LIMIT` 同时覆盖"不可达"与"超限"
                   （见 `Core/Status.h` 的该码注记）⇒ 本族**不**替宿主细分成因，
                   原样回报回调码。 */
                firstBadIndex = i;
                firstBadStatus = st;
                break;
            }
            /* 推进到下一个探测点：剩余刀位数（`nSamples - i`）不足 `stride` 时，
               下一个探测点必越界 ⇒ 直接停。★ **不用朴素的 `i += stride`**：
               `stride` 与 `i` 都可达 `INT32_MAX` ⇒ 朴素的加法在末位会**有符号
               溢出**（UB，UBSan 可抓）。 */
            if (req->nSamples - i <= req->stride) {
                break;
            }
            i += req->stride;
        }
    }

    /* 成功路径才写出参（失败期逐字节未改写）。 */
    out->nProbed = nProbed;
    out->firstBadIndex = firstBadIndex;
    out->firstBadStatus = firstBadStatus;
    return XN_OK;
}

// ── 族生成入口：五轴刀路生成（几何未接入 ⇒ 诚实桩） ──────────────────────────
extern "C" XnStatus XnMultiAxis_Generate(const void* opts, const XnStratCommon* common,
                                          XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnMultiAxisOpts* o = static_cast<const XnMultiAxisOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnMultiAxisOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }
    /* 限位预判级别 2 的回调契约未冻结 ⇒ 显式拒绝，不静默降级为级别 1。 */
    const XnStatus stProbe = XnMultiAxis_ClassifyProbe(sEnumRaw(o->probe));
    if (stProbe != XN_OK) {
        return stProbe;
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下三步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 接触点处的曲面法向与面内切向；
         ② 刀路前进方向（SWARM / TOWARD / CONE 的定向）；
         ③ 真实可达性包络（07 篇 §17 D-09 的入口尚未冻结；当前只用行程盒 +
            刀身长度做保守包络检查，**会产生误报**）。
       缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：法向/切向求解 → 刀轴策略求解 → 策略边界处插入
       morph 链（球面插值）→ 复查 maxAxisTurn <= 刀轴转角上限 → 级别 1 包络
       预判（超出者记诊断、仍生成刀路）→ 发射 IR。
       级别 2 采样预判与级别 3 全量 IK 均不在本族实现范围内。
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
constexpr int32_t kStratRegOrdinal = 9;

extern "C" XnStatus XnStratFamily_MultiAxis(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnMultiAxis_Generate,
                                              &XnMultiAxis_StrategyDesc,
                                              nullptr);
}
