/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Flowline.cpp
 *  模块:   strategy（L6 刀路策略） / flowline（流线精加工策略族）
 *  职责:   流线精加工的族实现：参数表与缺省、扇贝高步距解算、曲率自适应、
 *           通用派生约束 G-1 核对与刀路骨架编排
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本族的核心取舍是"参数空间等距"，不是"真实等距"**（07 篇 §6.1）。
 *      参数空间等距是纯函数式的：给定 u_k 即得 u_{k+1}，天然满足 P6 的逐位
 *      一致性；真实等距要逐点解测地距离方程（Newton 迭代），成本约 5–10 倍，
 *      且在参数域退化点（E = 0 或 G = 0）不收敛、迭代初值又依赖上一条刀轨
 *      ⇒ 收敛轨迹随浮点舍入漂移，直接违反 P6。故本族默认参数空间等距；
 *      真实等距只作为显式选项存在，其迭代不收敛返回 XN_MATH_NO_CONVERGE
 *      （数学段），**不伪装成策略段失败**。
 *
 *      **扇贝高用刀具的有效角半径，不用名义直径**（07 篇 §6.2）。球头刀的
 *      有效角半径是 cornerR（= dia/2），牛鼻刀是 cornerR，平底刀是 0——平底
 *      刀在平面上根本没有扇贝（圆柱扫掠出的槽底是平的），此时约束退化，步距
 *      改由曲面曲率单独决定。拿 dia/2 代入会在平底刀上凭空造出一个并不存在
 *      的扇贝，并把步距收得过小。
 *
 *      **曲率自适应只在凸处收步距**（07 篇 §6.2）：局部曲率半径 ρ_k 小于刀具
 *      有效角半径时 Δ_k *= clamp(ρ_k / R, 0.2, 1)；否则 Δ_k 不变。收步距**只
 *      在该点生效**，不改判整条刀轨的间距方式——后者等于把参数空间等距偷换成
 *      真实等距，正是 §6.1 否决掉的那条路。
 *
 *      **G-1 适用本族**：流线是"以等距 / 行切方式覆盖区域"的策略（07 篇 §2.1
 *      的适用范围含 fin_parallel / fin_spiral 等覆盖型精加工），其相邻刀轨的
 *      径向间距由扇贝高导出，故必须核对凸角处 Δ <= 2·D。超限**报错**
 *      （XN_BAD_PARAM，§2.1 明写的"参数错误"处置），**不自动夹紧**——隐式
 *      夹紧会引入依赖浮点比较结果的隐藏状态（P6）并违反"不自动修正运动"。
 *      族内更严者从其规定：曲率自适应收步距与扇贝高判据同时成立，取更严。
 *
 *      **刀心偏置在几何侧做**（07 篇 §6.3）：本族发射的 Move 的 comp 恒为
 *      XN_COMP_OFF——控制器再补偿一次就是二次补偿；五轴联动时多数控制器本
 *      就不支持刀轴相关的 C41/C42。故本族**不提供**偏置模式开关。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 -DXN_WITH_XK=OFF 构建，目标面集
 *      提取、曲率统计、刀心偏置与曲面离散化四项几何能力均不在链接里。凡必须
 *      做真实几何运算才能出刀路的路径返回 XN_NOT_IMPLEMENTED（MILD）并**不写
 *      出参**——绝不产出假坐标刀路。**缺的四块 XK 能力**（接上后本族要做的
 *      四件事）：
 *        ① 目标面集提取与连通域划分（阶段①）；
 *        ② 面曲率统计（ρ_min / ρ_max，用于可达性判据与步距自适应）；
 *        ③ 刀心偏置（成品轮廓 ⊖ 有效角半径）；
 *        ④ 曲面离散化（按 L1 弦高自适应给出参数推进点）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、缺省值、参数表与
 *      键名、扇贝高步距解算、曲率自适应、G-1 核对、参数域推进与刀路骨架编排。
 *
 *      **层内符号（不经公共头暴露；公共头是冻结的 ABI 面）**：本文件另导出
 *      族描述符提供者与族生成入口（供注册表分派），以及扇贝高步距解算、曲率
 *      自适应、可达性判据、公差判据、G-1 核对、参数域推进与刀路骨架编排等
 *      判据入口。**注册表接线不在本文件**：Strategy.cpp 的分派表属 W21a，
 *      本组不修改他组文件，接线由负责人统一完成。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、tool/tool、motion/toolpath、
 *           strategy/common、strategy/strategy、strategy/flowline
 *  导出:   XnFlowline_DefaultOpts、XnFlowline_AskParams
 *           （族登记锚点 XnStratFamily_Flowline 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnFlowlineOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 XN_MOVE_RAPID / XN_MOVE_FEED / XN_MOVE_ARC /
 *          XN_MOVE_ARC_MORPH，且 comp 恒为 XN_COMP_OFF；
 *          失败路径不改写调用方出参（XN_OVERFLOW 写出需求数）；遍历按索引升序
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 7
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev2  W60：族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）。
 *                      既有"非正"那支的**错误码不变**（仍 `XN_BAD_PARAM`）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 W21b2：流线族实现；几何段为诚实桩）
 *============================================================================*/

// ── 契约缺口登记（现象 → 依据 → 处置 → 待裁） ─────────────────────────────────
// ① **真实等距模式的 Newton 求解缺回调契约**
//    现象：XN_FLOWLINE_SPACING_REAL 需要逐点解"到前一条刀轨的测地距离差 = 0"，
//          而曲面求值与测地距离函数属 XK，且"求值回调"的类型未冻结。
//    依据：07 篇 §6.1（真实等距的 Newton 迭代与 E/G 退化点）；Flowline.h 说明段
//          （不收敛返回 XN_MATH_NO_CONVERGE，不伪装成策略段失败）。
//    处置：本族**不定义**回调类型；REAL 与 PARAM 两种模式在几何接入前同样返回
//          XN_NOT_IMPLEMENTED；数值判据（扇贝高、曲率自适应、G-1）两种模式共用。
//    待裁：契约补齐后，Newton 迭代落在本文件还是 L1（几何求值属 XK，求解属 L1）。
// ② **族生成入口拿不到刀具实参**
//    现象：扇贝高判据、刀具可达性判据与 G-1 核对都需要刀径与有效角半径，而
//          分派面只传工序句柄，L6 没有读刀具的公开入口。
//    依据：Strategy.h 的 XnStrategy_Run 形参表（opts / common / arena / stock /
//          out）；Flowline.h 不变量段（扇贝高用有效角半径而非名义直径）。
//    处置：上述判据以**显式入参**的层内入口承载（扇贝高步距、曲率自适应、可达
//          性、公差、G-1），生成路径接入时由能读刀具实体的层补齐实参。
//    待裁：分派面是否向族生成入口增补刀具实参（属公共头改动）。
// ③ **目标面集与曲率统计属 XK**
//    现象：ρ_min / ρ_max 需目标面的二阶形式，XK 未接入。
//    依据：07 篇 §6.2（曲率匹配刀具半径）。
//    处置：生成路径返回 XN_NOT_IMPLEMENTED（诚实桩），不产出假坐标刀路。
//    待裁：无（等 XK 接入）。

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Flowline.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// ── 族内常量 ────────────────────────────────────────────────────────────────

/// 扇贝高解算的下限（mm）：低于此值判为退化输入。
constexpr double kFlowlineScallopMin = 1.0e-6;

/// 曲率自适应收步距的比例下界（07 篇 §6.2 的 clamp 下界）。
constexpr double kFlowlineCurvRatioMin = 0.2;

/// 通用派生约束 G-1 的径向步距上界系数（Δ <= 2·D）。
constexpr double kFlowlineG1Factor = 2.0;

/// 刀轴相对曲面法向的倾角上限（deg）：再大则接触点偏移失去工程意义。
constexpr double kFlowlineTiltMaxDeg = 60.0;

/// 刀路骨架的 Move 条数上限（固定容量；刀轨条数由目标面集决定）。
constexpr int32_t kFlowlineMovesMax = 64;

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

// ── 参数表（借用视图；与 XnFlowlineOpts 的字段一一对应） ────────────────────────
// **键名带族前缀 fl_**：参数键会出现在模板、存档与批处理变量的同一作用域里，
//   不加前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布
//   不得改名——改名等于让已存档的工艺模板静默丢参数。
// **uStep / vStep 的 0 是被定义过的合法值**：0 = 不额外限制参数推进的粗细，
//   参数推进改由弦高公差自适应决定（离散公差归 L4 的 tolEff 与 L1 的弦高
//   自适应，本族不承载）。这与"静默把 0 当成别的值"是两件事。
static const XnParamDesc s_params[] = {
    { "fl_scallop", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, scallop)),
      0.0001, 1.0, 0.005, 0, "mm", "允许扇贝高 h（相邻刀轨间的残留高度）" },
    { "fl_ustep", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, uStep)),
      0.0, 1.0, 0.0, 0, nullptr, "参数域 U 步长上限（跨度占比；0 = 由公差自适应）" },
    { "fl_vstep", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, vStep)),
      0.0, 1.0, 0.0, 0, nullptr, "参数域 V 步长上限（跨度占比；0 = 由公差自适应）" },
    { "fl_mincutlen", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, minCutLen)),
      0.0, 1000.0, 0.0, 0, "mm", "最短切削段长（0 = 不合并短段）" },
    { "fl_tiltangle", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, tiltAngle)),
      0.0, 60.0, 0.0, 1, "deg", "刀轴相对曲面法向的倾角（仅刀轴可控时生效）" },
    { "fl_dir", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, dir)),
      1.0, 3.0, 1.0, 0, nullptr, "流线推进方向" },
    { "fl_spacing", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, spacing)),
      1.0, 2.0, 1.0, 0, nullptr, "刀轨间距的确定方式" },
    { "fl_curv", XN_PARAM_ENUM,
      static_cast<int32_t>(offsetof(XnFlowlineOpts, curv)),
      1.0, 2.0, 1.0, 0, nullptr, "曲率自适应策略" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入流线精加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnFlowline_DefaultOpts(XnFlowlineOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnFlowlineOpts));
    opts->pad0 = 0;
    opts->scallop = 0.005;                // 5 µm：与刀具有效角半径联动校验
    opts->uStep = 0.0;                    // 0 = 不额外限制（由弦高公差自适应）
    opts->vStep = 0.0;                    // 0 = 不额外限制（由弦高公差自适应）
    opts->minCutLen = 0.0;                // 0 = 不合并短段
    opts->tiltAngle = 0.0;                // 0 = 不倾斜（三轴机床刀轴固定时本就不生效）
    opts->dir = XN_FLOWLINE_DIR_U;
    opts->spacing = XN_FLOWLINE_SPACING_PARAM;
    opts->curv = XN_FLOWLINE_CURV_SCALLOW;
}

// ── 查询流线精加工的参数描述表（借用视图） ─────────────────────────────────────
extern "C" XnStatus XnFlowline_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 刀具有效角半径（平底刀为 0：平面无扇贝） ────────────────────────────────
extern "C" double XnFlowline_EffectiveCornerR(const XnTool* tool)
{
    if (tool == nullptr || !(tool->dia > 0.0)) {
        return 0.0;
    }
    if (tool->cornerR > 0.0) {
        return tool->cornerR;             // 球头刀 cornerR == dia/2；牛鼻刀 = 刃口圆角
    }
    return 0.0;                           // 平底刀：角半径 0 ⇒ 扇贝约束退化
}

// ── 扇贝高 → 刀轨间距（07 篇 §6.2：Δ(h) = 2·sqrt(2·R·h − h²)） ───────────────
extern "C" XnStatus XnFlowline_ScallopStep(double h, double rEff, double* stepOut)
{
    if (stepOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(h) || !isfinite(rEff)) {
        return XN_BAD_PARAM;
    }
    if (!(h > kFlowlineScallopMin)) {
        return XN_BAD_PARAM;               // 扇贝高必须为正
    }
    if (!(rEff > 0.0)) {
        return XN_STRAT_TOL_NOT_MET;      // 平底刀无角半径 ⇒ 扇贝判据退化
    }
    if (h > rEff) {
        return XN_STRAT_TOL_NOT_MET;      // 扇贝高超过刀具角半径：公式失效（严于刀具能力）
    }
    const double inner = 2.0 * rEff * h - h * h;
    if (!(inner > 0.0)) {
        return XN_STRAT_TOL_NOT_MET;      // h 超过刀具角半径：方程无实根
    }
    *stepOut = 2.0 * sqrt(inner);
    return XN_OK;
}

// ── 曲率自适应（07 篇 §6.2）：凸处 Δ_k *= clamp(ρ_k / R, 0.2, 1)） ───────────
extern "C" XnStatus XnFlowline_CurvAdjust(double step, double rho, double rEff,
                                          double* stepOut)
{
    if (stepOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(step) || !isfinite(rho) || !isfinite(rEff)) {
        return XN_BAD_PARAM;
    }
    if (!(step > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (!(rEff > 0.0)) {
        *stepOut = step;                  // 无有效角半径：曲率自适应退化，不收步距
        return XN_OK;
    }
    if (!(rho > 0.0) || rho >= rEff) {
        *stepOut = step;                  // 曲率未知或刀具够小：不收步距
        return XN_OK;
    }
    double ratio = rho / rEff;
    if (ratio < kFlowlineCurvRatioMin) {
        ratio = kFlowlineCurvRatioMin;    // clamp 下界：不得收得比 0.2 更狠
    }
    *stepOut = step * ratio;
    return XN_OK;
}

// ── 失败分类判据 ①：刀具够不着（目标面最大曲率半径 < 刀具有效角半径）────────
// **不静默继续**：刀具"漂浮"于曲面之上时表面质量不可控，应换更小的刀径。
extern "C" XnStatus XnFlowline_ClassifyReach(double rhoMax, double rEff)
{
    if (!isfinite(rhoMax) || !isfinite(rEff)) {
        return XN_BAD_PARAM;
    }
    if (rEff > 0.0 && rhoMax < rEff) {
        return XN_STRAT_UNREACHABLE;      // 换更小的刀径
    }
    return XN_OK;
}

// ── 失败分类判据 ②：离散公差严于刀具能力（扇贝高超过刀具有效角半径）──────────
extern "C" XnStatus XnFlowline_ClassifyScallop(double h, double rEff)
{
    if (!isfinite(h) || !isfinite(rEff)) {
        return XN_BAD_PARAM;
    }
    if (rEff > 0.0 && h > rEff) {
        return XN_STRAT_TOL_NOT_MET;      // 放宽扇贝高或改用更小的有效角半径
    }
    return XN_OK;
}

// ── 通用派生约束 G-1（07 篇 §2.1）：凸角处径向步距 <= 2·D ───────────────────
// **超限报错、不自动夹紧**（P6 确定性 + 「不自动修正运动」）。
extern "C" XnStatus XnFlowline_CheckG1(double stepRadial, double toolDia)
{
    if (!isfinite(stepRadial) || !isfinite(toolDia)) {
        return XN_BAD_PARAM;
    }
    if (!(toolDia > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (stepRadial > kFlowlineG1Factor * toolDia) {
        return XN_BAD_PARAM;              // 参数错误：不夹紧，由用户显式选择重叠切削
    }
    return XN_OK;
}

// ── 参数域推进（07 篇 §6.1 的参数空间等距；整数递推 ⇒ 无浮点累积漂移）────────
// frac = 单步占参数域跨度的比例上限（<= 0 = 不额外限制）。
extern "C" XnStatus XnFlowline_PlanParamSteps(double span, double frac,
                                              int32_t* nSteps, double* stepOut)
{
    if (nSteps == nullptr || stepOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(span) || !isfinite(frac)) {
        return XN_BAD_PARAM;
    }
    if (!(span > 0.0)) {
        return XN_STRAT_EMPTY_REGION;     // 参数域退化 ⇒ 无推进可言
    }
    if (frac < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!(frac > 0.0)) {
        *nSteps = 1;                      // 不额外限制：整段一次推进
        *stepOut = span;
        return XN_OK;
    }
    const double raw = ceil(1.0 / frac);
    if (!isfinite(raw) || raw > 1.0e6) {
        return XN_BAD_PARAM;              // 段数失控
    }
    int32_t n = static_cast<int32_t>(raw);
    if (n < 1) {
        n = 1;
    }
    *nSteps = n;
    *stepOut = span / static_cast<double>(n);   // 末段正好落在域端点上
    return XN_OK;
}

// ── 最短切削段合并（短于 minLen 的段并入相邻段；只改分段，不改端点）──────────
extern "C" XnStatus XnFlowline_MergeShortSegments(const double* lens, int32_t n,
                                                  double minLen, int32_t* nOut)
{
    if (lens == nullptr || nOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (n <= 0) {
        return XN_STRAT_EMPTY_REGION;
    }
    if (!isfinite(minLen) || minLen < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!(minLen > 0.0)) {
        *nOut = n;                        // 不合并
        return XN_OK;
    }
    int32_t kept = 0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        if (!isfinite(lens[i]) || lens[i] < 0.0) {
            return XN_BAD_PARAM;
        }
        acc += lens[i];
        if (acc >= minLen) {
            ++kept;                      // 该段已成一条合格段
            acc = 0.0;
        }
    }
    if (acc > 0.0) {
        ++kept;                          // 尾段并入上一条
    }
    if (kept < 1) {
        kept = 1;                        // 全短 ⇒ 仍留一条（不得清空刀路）
    }
    *nOut = kept;
    return XN_OK;
}

// ── 刀路骨架（**只定结构，不定坐标**；坐标由几何段补齐） ─────────────────────
typedef struct XnFlowlineMovePlan {
    int32_t    nMoves;                     ///< 骨架内的 Move 条数
    XnMoveKind kinds[kFlowlineMovesMax];   ///< 每条 Move 的种类
    XnLinkKind links[kFlowlineMovesMax];   ///< 每条 Move 的连接标记
} XnFlowlineMovePlan;

extern "C" XnStatus XnFlowline_PlanMoves(int32_t nCuts, XnFlowlineMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nCuts <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 无切削段 ⇒ 无材料可去
    }
    const int32_t nMoves = nCuts + 2;      // 快移 + 切削段 + 抬刀
    if (nMoves > kFlowlineMovesMax) {
        out->nMoves = nMoves;             // XN_OVERFLOW：写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;         // 快移到首点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t c = 0; c < nCuts; ++c) {
        out->kinds[i] = XN_MOVE_FEED;      // 切削段（弧段由几何段细化为 XN_MOVE_ARC）
        out->links[i] = (c == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_RAPID;         // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnFlowlineOpts* o, const XnStratCommon* c)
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
    if (!isfinite(o->scallop) || !(o->scallop > 0.0)) {
        return XN_BAD_PARAM;              // 扇贝高必须为正
    }
    if (!isfinite(o->uStep) || o->uStep < 0.0 || o->uStep > 1.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->vStep) || o->vStep < 0.0 || o->vStep > 1.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->minCutLen) || o->minCutLen < 0.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->tiltAngle) || o->tiltAngle < 0.0 ||
        o->tiltAngle > kFlowlineTiltMaxDeg) {
        return XN_BAD_PARAM;
    }
    const int32_t dirRaw = sEnumRaw(o->dir);            // **按位取值**（不读枚举值）
    const int32_t spacingRaw = sEnumRaw(o->spacing);
    const int32_t curvRaw = sEnumRaw(o->curv);
    if (dirRaw != XN_FLOWLINE_DIR_U && dirRaw != XN_FLOWLINE_DIR_V &&
        dirRaw != XN_FLOWLINE_DIR_MIXED) {
        return XN_BAD_PARAM;              // 哨兵值与越界值一律拒绝
    }
    if (spacingRaw != XN_FLOWLINE_SPACING_PARAM && spacingRaw != XN_FLOWLINE_SPACING_REAL) {
        return XN_BAD_PARAM;
    }
    if (curvRaw != XN_FLOWLINE_CURV_SCALLOW && curvRaw != XN_FLOWLINE_CURV_FIXED) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_FLOWLINE,
    "流线精加工",
    XN_STRAT_FAMILY_FLOWLINE,
    1u,                                              // 参数布局版本
    static_cast<int32_t>(sizeof(XnFlowlineOpts)),   // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "流线精加工需球头刀或圆角铣刀；平底刀无扇贝约束，步距由曲率单独决定"
};

extern "C" const XnStrategyDesc* XnFlowline_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：流线刀路生成（几何未接入 ⇒ 诚实桩） ──────────────────────────
extern "C" XnStatus XnFlowline_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnFlowlineOpts* o = static_cast<const XnFlowlineOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnFlowlineOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 目标面集提取与连通域划分（阶段①）；
         ② 面曲率统计（ρ_min / ρ_max）：ρ_max < 有效角半径 ⇒ XN_STRAT_UNREACHABLE；
         ③ 刀心偏置（成品轮廓 ⊖ 有效角半径）：产出 Move 的 comp 恒为 XN_COMP_OFF；
         ④ 曲面离散化（按 L1 弦高自适应给出参数推进点）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：面集提取 → 曲率统计 → 扇贝高步距解算 →
       曲率自适应 → G-1 核对 → 参数域推进 → 刀心偏置 → 发射 IR（comp = OFF）。
       真实等距模式另需测地距离方程的 Newton 求解，其曲面求值与测地距离函数
       均属 XK，迭代不收敛返回 XN_MATH_NO_CONVERGE（数学段，不伪装成策略段失败）。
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
constexpr int32_t kStratRegOrdinal = 7;

extern "C" XnStatus XnStratFamily_Flowline(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnFlowline_Generate,
                                              &XnFlowline_StrategyDesc,
                                              nullptr);
}
