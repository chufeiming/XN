/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   HSM.cpp
 *  模块:   strategy（L6 刀路策略） / hsm（高速加工策略族）
 *  职责:   高速加工的族实现：参数表与缺省、恒径向切深的步距反解、最小切削弧
 *           判据、刀轴倾角折减与能力分类
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **HSM 不是一种填充方式，而是一组约束**（07 篇 §13）：高进给 + 小切深、
 *      恒定径向切深、刀轴夹角恒定、进给平滑。前三条落在本族的参数面上，第四
 *      条属 L7（08 篇 §3.3 的前瞻平滑），**不**在本族参数表里——本族也不
 *      实现进给平滑，那不是 L6 的职责。
 *
 *      **与摆线族共用同一套选项结构体、但键名与缺省各一套**（07 篇 §13 末段）：
 *      XnHsmOpts 是 XnTrochoidOpts 的**类型别名**（同一类型、sizeof 相同、两族
 *      注册时 optsSize 同值），本族出的是一张**键名不同**（hsm_ 前缀）的参数
 *      描述表，指向**同一组字段偏移**。这就是"一族两套 opts"缺口的收口做法：
 *      **一套结构体、两张键表、两套缺省**。
 *      ⇒ **本族不定义第二个选项结构体**——两份布局会让"共用实现内核"退化成
 *      "共用内核、两套参数"，两套参数各自漂移，最终没人说得清该改哪一份。
 *
 *      **本文件独立实现共用内核的几何关系，不调用摆线族的实现文件**：摆线族
 *      的实现文件属并行的另一实现组，本族**不得跨组修改**它；共用内核若跨
 *      文件互相调用，一方的改动会立刻变成另一方的破坏性变更。故本文件把
 *      07 篇 §7.1 / §7.2 的几何关系在本族内**独立实现**（公式同源，代码各
 *      属），待两侧契约补齐后再由负责人裁定是否收敛为单一实现。
 *
 *      **弧角判据与摆线同源**（07 篇 §13 与 §7.1）：HSM 侧写
 *      θ = 2·arctan(ae / (2·R_ball))，摆线侧写 θ = 2·arctan(ae / (2·rc))。两
 *      式只差一个半径的来源，判据本身**无量纲、与半径无关**，恒等于"刀具在材
 *      料中啮合了多大比例的圆周"。**本族不另立"最小切削弧长"判据**：3D 动
 *      态铣削文献的弧长经验公式口径不一（工具集 R 是刀尖还是刀球、弧长如
 *      何定义），本引擎不把它当硬约束、也不提供对应参数。
 *
 *      **约束校验必须在刀轴倾角折减之后进行**（07 篇 §7.2 / §13）：ap_rad 成
 *      立于刀轴垂直于行进方向的情形；刀轴相对路径法向倾斜 φ 时，有效径向切
 *      深为 ap_rad·cos φ、切宽另按 sin φ 变化。本族先折减再反解步距与弧角，
 *      否则倾斜会把切深悄悄放大。
 *
 *      **步距按精确式反解，不按小角近似**（07 篇 §7.2，D-29）：给定实现半
 *      径 rc 与目标径向切深 ap，c = ap / (2·rc)，ae = 2·rc·sqrt(1/(1−c)² − 1)。
 *      旧写法 ae = 2·sqrt(4·rc·ap) 比正确值大 2 倍，照旧式反解再代回 §7.1 会
 *      让实际径向切深变成目标的 4 倍，直接冲破切深约束。小角近似
 *      2·sqrt(rc·ap) 只供界面预估，**不作实现依据**。c >= 1（即 ap >= 2·rc）
 *      ⇒ 方程无解 ⇒ 报参数错误，**不裁剪、不取近似蒙混**。
 *
 *      **G-1 不适用本族**：G-1（07 篇 §2.1）的适用对象是"以等距 / 平行 / 行
 *      切方式覆盖区域"的策略，其判据量是相邻刀路的径向间距；摆线族已被 §2.1
 *      明文免检（径向步距由 rc 与 ap_rad 反解，上界由弧角窗口与切深比例承担）。
 *      本族与摆线族共用同一实现内核、同一几何关系，故**同免检**——本族既不
 *      做 G-1 核对，也不承担 G-1 的判据量。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 -DXN_WITH_XK=OFF 构建，区域提取、
 *      摆动/恒径向切深路径的几何求交与残料扣减均不在链接里。凡必须做真实几
 *      何运算才能出刀路的路径返回 XN_NOT_IMPLEMENTED（MILD）并**不写出参**。
 *      **缺的三块 XK 能力**：
 *        ① 加工区域提取（阶段①：毛坯 ∩ 目标面集 + 留量 + 刀具可达裁剪）；
 *        ② 恒径向切深路径的几何求交（等距线扫掠）；
 *        ③ 残料预测更新的体积扣减。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、缺省值、参数表与键名、
 *      步距精确反解、弧角判据、刀轴倾角折减、能力分类、刀路骨架编排。
 *
 *      **层内符号（不经公共头暴露；公共头是冻结的 ABI 面）**：本文件另导出
 *      族描述符提供者与族生成入口（供注册表分派），以及上列各项判据入口。
 *      **注册表接线不在本文件**：Strategy.cpp 的分派表属 W21a，本组不修改他组
 *      文件，接线由负责人统一完成。
 *
 *      **层高 `stepDown` 已补齐（2026-10-20 rev2，负责人裁定 D-37）**：07 篇 §2
 *      把 stepDown 列为本族的典型参数，早期契约因共用选项结构体而无字段承载。
 *      裁定取"**追加到共享 opts 末尾**"：`XnTrochoidOpts` 末尾追加该字段
 *      （z 向层高，mm；0 = 按刀径自动派生），本族与摆线族**仍共用同一份结构体**，
 *      差别仍只有键名与缺省。参数布局版本随之 1u → 2u（布局变更必须递增）。
 *      详见文件末"契约缺口"段 ① 与《23_项目决策记录.md》D-37。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/mem、tool/tool、motion/toolpath、
 *           strategy/common、strategy/strategy、strategy/hsm
 *  导出:   XnHsm_DefaultOpts、XnHsm_AskParams
 *           （族登记锚点 XnStratFamily_HSM 属 L6 内部接口，不进公共头）
 *  不变量: XnHsmOpts 与 XnTrochoidOpts 是同一类型（sizeof 相等）；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          本族参数键一律以 hsm_ 开头，与摆线族的 tc_ 前缀不重叠；
 *          产出 Move 仅限 XN_MOVE_RAPID / XN_MOVE_FEED / XN_MOVE_TROCHOID；
 *          失败路径不改写调用方出参（XN_OVERFLOW 写出需求数）；遍历按索引升序
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 10
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev3  W60：① 族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（`safeZ` 原先**根本没查**）；
 *                      ② 实现半径 `rc` 的**非有限**与**有限非法**分流——非有限 ⇒
 *                      `XN_BAD_PARAM`（入参不是数），有限且 `<= 0` ⇒ 仍报
 *                      `XN_MATH_SELF_INTERSECT`（本头明文）；③ 补 `stepDown` 的
 *                      **非有限**拒绝（此前**根本不审**该字段）。零 ABI。
 *      2026-10-20  rev1  初版（L6 策略实现组 W21b2：HSM 族实现；几何段为诚实桩）
 *      2026-10-20  rev2  补 `hsm_stepdown` 参数条目与缺省（负责人裁定 D-37：
 *                      共享 opts 末尾追加 z 向层高），参数布局版本 1u → 2u
 *============================================================================*/

// ── 契约缺口登记（现象 → 依据 → 处置 → 待裁） ─────────────────────────────────
// ① **层高 stepDown 无字段可承载 —— 已由负责人裁定 D-37 关闭**
//    现象：07 篇 §2 把 stepDown 列为本族的典型参数，但本族与摆线族共用同一
//          选项结构体后**没有字段**可承载 z 向层高。
//    依据：HSM.h 说明段（rev2 起已同步裁定结论）。
//    处置：**追加到共享 opts 末尾**——`XnTrochoidOpts` 末尾追加 `stepDown`
//          （z 向层高，mm；0 = 按刀径自动派生），本族与摆线族**仍共用同一份
//          结构体**（不另开结构体 ⇒ 不引入"一族两套 opts"）。两族的差别仍只有
//          键名与缺省：本族 `hsm_stepdown` 缺省 0（自动派生取 0.03·D，
//          见 07 篇 §13 的 0.02–0.05 D）。本族参数布局版本随之 1u → 2u。
//    被否的两个候选：改判为通用层量 ⇒ 通用层的 z 向 `stepDown` 与
//          Contour/Parallel 的族内"沿壁/沿投影法向 `stepDown`"同名不同义并存
//          （D-10 否决）；由共享内核派生 ⇒ z 向负载不可由用户调。
// ② **与摆线族"共用同一实现内核"只能做到"公式同源、代码各属"**
//    现象：07 篇 §13 裁定两族共用同一实现内核，但摆线族的实现文件属并行的
//          另一实现组，本组**不得跨组修改**它；跨文件互相调用会让一方的改动
//          立刻变成另一方的破坏性变更。
//    依据：HSM.h 说明段（共用同一个实现内核，仅参数缺省不同）。
//    处置：本文件把 §7.1 / §7.2 的几何关系**独立实现**（公式同源、代码各属），
//          共享的只有**选项结构体**（类型别名）与**键名/缺省**两处分歧。
//    待裁：是否把几何关系收敛为单一实现（需跨组协调 + 公共头增补内部入口）。
// ③ **刀具额定切深 tool.maxAp 在族生成入口不可得**
//    现象：切深上限判据（§7.2 约束③）需要刀具额定切深，而分派面只传工序句柄。
//    依据：Strategy.h 的 XnStrategy_Run 形参表；Tool.h 的 XnTool.maxAp 字段。
//    处置：该判据以**显式入参**的层内入口承载（切深比例上限、切厚上限），生成
//          路径接入时由能读刀具实体的层补齐实参。
//    待裁：分派面是否向族生成入口增补刀具实参（属公共头改动）。
// ④ **层高 `stepDown` 的区间口径与摆线族不一致 —— 待裁**
//    现象：摆线族 `sValidateOpts` 拒 `stepDown < 0` 与 `> 50 mm`（上界与参数表
//          `tc_stepdown` 的 [0, 50] 逐字一致），本族只拒**非有限**：负值与越界
//          值仍能进族入口。
//    依据：Trochoid.cpp 的 `kTrochoidStepDownMaxMm`；本文件 `sValidateOpts`。
//    处置：本轮**只补非有限拒绝**（D-103 派工范围：既有判据一律不动 ⇒ 新增
//          "负值 / 越上界"拒绝会让此前被接受的入参改判，属**破坏性**语义变更，
//          须版本递增 + 既有 @retval 同步 + 测试同步）。
//    待裁：是否把两族的层高区间口径收敛为一致（D-10 的"跨族同义"判据 ⇒ 同一
//          个字段名 `stepDown` 在两族同为"z 向层高"，语义同义 ⇒ 口径理应一致）。

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Tool/Tool.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/HSM.h"

#include <math.h>
#include <stddef.h>

// ── 族内常量 ────────────────────────────────────────────────────────────────

/// 弧度与角度的换算因子（deg → rad）。
constexpr double kHsmDeg2Rad = 3.14159265358979323846 / 180.0;

/// 刀轴倾角 φ 的上限（deg）：超过 90° 后 cos 折减失去意义。
constexpr double kHsmTiltMaxDeg = 90.0;

/// 弧角窗口的绝对上限（deg）：全角不会超过 180°。
constexpr double kHsmArcAbsMaxDeg = 180.0;

/// 刀路骨架的 Move 条数上限（固定容量；路径条数由区域决定）。
constexpr int32_t kHsmMovesMax = 64;

// ── 参数表（借用视图；与 XnHsmOpts（即 XnTrochoidOpts）的字段一一对应） ───────
// **键名带族前缀 hsm_**：本族与摆线族共用同一组字段，却必须用不同的键名——
//   参数键会出现在模板、存档与批处理变量的同一作用域里，同名键会互相遮蔽。
//   键名与字段的映射是本族与摆线族唯一的结构差别：结构体是同一份，缺省是两份。
static const XnParamDesc s_params[] = {
    { "hsm_rc", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, rc)),
      0.01, 100.0, 1.0, 0, "mm", "实现半径（球头刀工况取刀球半径）" },
    { "hsm_aprad", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, apRad)),
      0.001, 10.0, 0.16, 0, "mm", "目标径向切深" },
    { "hsm_apratio", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, apRatio)),
      0.0, 1.0, 0.5, 0, nullptr, "径向切深占刀具额定切深的上限比例" },
    { "hsm_arcmin", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, arcMinDeg)),
      0.0, 180.0, 45.0, 0, "deg", "切削弧角下限 θ_min（啮合不足的告警线）" },
    { "hsm_arcmax", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, arcMaxDeg)),
      0.0, 180.0, 90.0, 0, "deg", "切削弧角上限 θ_max（单齿负荷过载的告警线）" },
    { "hsm_axistilt", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, axisTiltDeg)),
      0.0, 90.0, 0.0, 1, "deg", "刀轴相对路径法向的倾角（有效切深按 cos 折减）" },
    { "hsm_fz", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, fz)),
      0.0, 10.0, 0.05, 2, "mm/z", "单齿进给" },
    { "hsm_stepdown", XN_PARAM_DOUBLE,
      static_cast<int32_t>(offsetof(XnHsmOpts, stepDown)),
      0.0, 50.0, 0.0, 0, "mm", "z 向层高（0=按刀径自动派生 0.03·D）" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入高速加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnHsm_DefaultOpts(XnHsmOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnHsmOpts));
    opts->pad0 = 0;
    opts->rc = 1.0;            // 实现半径 1.0 mm（球头刀工况取刀球半径）
    opts->apRad = 0.16;        // 目标径向切深 0.16 mm
    opts->apRatio = 0.5;       // 切深比例 0.5
    opts->arcMinDeg = 45.0;    // 一般钢/铝档（硬材料档须由工艺改写为 60°）
    opts->arcMaxDeg = 90.0;
    opts->axisTiltDeg = 0.0;   // 刀轴垂直于行进方向
    opts->fz = 0.05;           // 单齿进给 0.05 mm/z
    opts->stepDown = 0.0;      // z 向层高：0 = 按刀径自动派生（0.03·D，07 篇 §13）
}

// ── 查询高速加工的参数描述表（借用视图） ───────────────────────────────────────
extern "C" XnStatus XnHsm_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

// ── 刀轴倾角折减（07 篇 §13：有效径向切深 = ap_rad·cos φ） ────────────────────
extern "C" XnStatus XnHsm_EffectiveApRad(double apRad, double axisTiltDeg,
                                          double* apEffOut)
{
    if (apEffOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(apRad) || !isfinite(axisTiltDeg)) {
        return XN_BAD_PARAM;
    }
    if (apRad < 0.0) {
        return XN_BAD_PARAM;
    }
    if (axisTiltDeg < 0.0 || axisTiltDeg > kHsmTiltMaxDeg) {
        return XN_BAD_PARAM;
    }
    *apEffOut = apRad * cos(axisTiltDeg * kHsmDeg2Rad);
    return XN_OK;
}

// ── 步距精确反解（07 篇 §7.2：c = ap/(2·rc)，ae = 2·rc·sqrt(1/(1−c)² − 1)） ────
// **约束校验必须在倾角折减之后进行**，故入参 apRad 取的是**有效**径向切深。
extern "C" XnStatus XnHsm_SolveAe(double rc, double apRad, double* aeOut)
{
    if (aeOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(rc) || !isfinite(apRad)) {
        return XN_BAD_PARAM;
    }
    if (!(rc > 0.0)) {
        return XN_MATH_SELF_INTERSECT;   // 摆动/实现半径非法：数学段，不伪装成策略段失败
    }
    if (apRad < 0.0) {
        return XN_BAD_PARAM;
    }
    const double c = apRad / (2.0 * rc);   // 归一化切深
    if (c >= 1.0) {
        return XN_BAD_PARAM;               // 方程无解：不裁剪、不取近似蒙混
    }
    const double one = 1.0 - c;
    const double inner = 1.0 / (one * one) - 1.0;
    if (!(inner >= 0.0)) {
        return XN_BAD_PARAM;               // 数值退化：不得产出负的步距平方
    }
    *aeOut = 2.0 * rc * sqrt(inner);      // 精确式；小角近似只供界面预估
    return XN_OK;
}

// ── 切削弧角（07 篇 §13：θ = 2·arctan(ae / (2·R_ball))） ──────────────────────
extern "C" XnStatus XnHsm_ArcAngle(double rc, double ae, double* thetaOut)
{
    if (thetaOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(rc) || !isfinite(ae)) {
        return XN_BAD_PARAM;
    }
    if (!(rc > 0.0)) {
        return XN_MATH_SELF_INTERSECT;
    }
    if (ae < 0.0) {
        return XN_BAD_PARAM;
    }
    *thetaOut = 2.0 * atan(ae / (2.0 * rc)) / kHsmDeg2Rad;
    return XN_OK;
}

// ── 失败分类判据 ①：弧角窗口无解（07 篇 §7.2 的约束①/②） ─────────────────────
extern "C" XnStatus XnHsm_ClassifyArc(double thetaDeg, double arcMinDeg,
                                       double arcMaxDeg)
{
    if (!isfinite(thetaDeg) || !isfinite(arcMinDeg) || !isfinite(arcMaxDeg)) {
        return XN_BAD_PARAM;
    }
    if (arcMinDeg < 0.0 || arcMaxDeg > kHsmArcAbsMaxDeg || arcMinDeg > arcMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (thetaDeg < arcMinDeg || thetaDeg > arcMaxDeg) {
        return XN_STRAT_TOL_NOT_MET;       // 弧角窗口在当前 rc 与能力下无解
    }
    return XN_OK;
}

// ── 失败分类判据 ②：切深上限（07 篇 §7.2 的约束③） ───────────────────────────
extern "C" XnStatus XnHsm_ClassifyAp(double apEff, double apRatio, double toolApMax)
{
    if (!isfinite(apEff) || !isfinite(apRatio) || !isfinite(toolApMax)) {
        return XN_BAD_PARAM;
    }
    if (apRatio < 0.0 || apRatio > 1.0) {
        return XN_BAD_PARAM;
    }
    if (toolApMax > 0.0 && apEff > apRatio * toolApMax) {
        return XN_STRAT_UNREACHABLE;       // 能力不足：径向切深超过刀具额定切深
    }
    return XN_OK;
}

// ── 失败分类判据 ③：切厚上限（07 篇 §7.2 的约束④） ───────────────────────────
extern "C" XnStatus XnHsm_ClassifyFz(double fz, double apEff)
{
    if (!isfinite(fz) || !isfinite(apEff)) {
        return XN_BAD_PARAM;
    }
    if (fz < 0.0 || apEff < 0.0) {
        return XN_BAD_PARAM;
    }
    if (fz > apEff) {
        return XN_STRAT_UNREACHABLE;       // 单齿进给超过恒径向切深提供的切深
    }
    return XN_OK;
}

// ── 失败分类判据 ④：空区域（无材料可去） ──────────────────────────────────────
extern "C" XnStatus XnHsm_ClassifyEmpty(double areaMm2)
{
    if (!isfinite(areaMm2)) {
        return XN_BAD_PARAM;
    }
    if (!(areaMm2 > 0.0)) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 一次求解：倾角折减 → 步距反解 → 弧角 → 能力分类 ─────────────────────────
// 供族生成入口与上层预览共用；**任一环节不通过即不产出刀路**。
extern "C" XnStatus XnHsm_Solve(const XnHsmOpts* o, double toolApMax,
                                 double* aeOut, double* thetaOut)
{
    if (o == nullptr || aeOut == nullptr || thetaOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (o->structSize != static_cast<int32_t>(sizeof(XnHsmOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    double apEff = 0.0;
    XnStatus st = XnHsm_EffectiveApRad(o->apRad, o->axisTiltDeg, &apEff);
    if (st != XN_OK) {
        return st;
    }
    double ae = 0.0;
    st = XnHsm_SolveAe(o->rc, apEff, &ae);
    if (st != XN_OK) {
        return st;
    }
    double theta = 0.0;
    st = XnHsm_ArcAngle(o->rc, ae, &theta);
    if (st != XN_OK) {
        return st;
    }
    st = XnHsm_ClassifyArc(theta, o->arcMinDeg, o->arcMaxDeg);
    if (st != XN_OK) {
        return st;
    }
    st = XnHsm_ClassifyAp(apEff, o->apRatio, toolApMax);
    if (st != XN_OK) {
        return st;
    }
    st = XnHsm_ClassifyFz(o->fz, apEff);
    if (st != XN_OK) {
        return st;
    }
    *aeOut = ae;
    *thetaOut = theta;
    return XN_OK;
}

// ── 刀路骨架（**只定结构，不定坐标**） ───────────────────────────────────────
typedef struct XnHsmMovePlan {
    int32_t    nMoves;                ///< 骨架内的 Move 条数
    XnMoveKind kinds[kHsmMovesMax];   ///< 每条 Move 的种类
    XnLinkKind links[kHsmMovesMax];   ///< 每条 Move 的连接标记
} XnHsmMovePlan;

extern "C" XnStatus XnHsm_PlanMoves(int32_t nArcs, XnHsmMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nArcs <= 0) {
        return XN_STRAT_EMPTY_REGION;   // 无路径 ⇒ 无材料可去
    }
    const int32_t nMoves = nArcs + 3;  // 快移 + 恒径向切深路径 + 抬刀
    if (nMoves > kHsmMovesMax) {
        out->nMoves = nMoves;           // XN_OVERFLOW：写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;      // 快移到首点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    for (int32_t a = 0; a < nArcs; ++a) {
        out->kinds[i] = XN_MOVE_TROCHOID;   // 恒径向切深路径（摆动内核）
        out->links[i] = (a == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_FEED;       // 切出段
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;      // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ─────────────────────────────────────
static XnStatus sValidateOpts(const XnHsmOpts* o, const XnStratCommon* c)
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
    /* 实现半径：**非有限**与**有限但非法**是两类失败，**不可混用**：
       ① 非有限（NaN / ±Inf）⇒ 入参不是数 ⇒ `XN_BAD_PARAM`（与摆线族**同一
          口径**：先判有限、再判幅度）；
       ② 有限但 `rc <= 0` ⇒ 实现半径非法 ⇒ `XN_MATH_SELF_INTERSECT`（本头明文：
          数学段，不伪装成策略段失败）——那是**工艺/几何**问题，不是入参问题，
          两者混用会让调用方把"垃圾输入"误读成"这把刀实现不了恒径向切深"。*/
    if (!isfinite(o->rc)) {
        return XN_BAD_PARAM;             // 实现半径非有限 ⇒ 入参非法
    }
    if (!(o->rc > 0.0)) {
        return XN_MATH_SELF_INTERSECT;   // 实现半径非法：数学段（不伪装成策略段失败）
    }
    if (!isfinite(o->apRad) || o->apRad <= 0.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->apRatio) || o->apRatio < 0.0 || o->apRatio > 1.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->arcMinDeg) || o->arcMinDeg < 0.0 ||
        o->arcMinDeg > kHsmArcAbsMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->arcMaxDeg) || o->arcMaxDeg < 0.0 ||
        o->arcMaxDeg > kHsmArcAbsMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (o->arcMinDeg > o->arcMaxDeg) {
        return XN_BAD_PARAM;             // 弧角窗口上下界颠倒
    }
    if (!isfinite(o->axisTiltDeg) || o->axisTiltDeg < 0.0 ||
        o->axisTiltDeg > kHsmTiltMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->fz) || o->fz < 0.0) {
        return XN_BAD_PARAM;
    }
    /* z 向层高（D-37 的共享字段）：本族此前**根本不审**它 ⇒ NaN / ±Inf 穿过
       （该字段已在参数表与缺省里存在，坏值却能进族入口）⇒ 补**非有限**拒绝。
       @note 本族**尚未**把层高接进任何计算（层序列仍是待接线）⇒ 本条是
       **契约级**拒绝；不夹值、不换缺省。**不新增**"负值 / 越上界"的拒绝
       （既有判据一律不动）——与摆线族 `stepDown` 区间口径的差异见文件头
       "契约缺口登记"④（待裁）。*/
    if (!isfinite(o->stepDown)) {
        return XN_BAD_PARAM;             // 层高非有限 ⇒ 入参非法
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_HSM,
    "高速加工",
    XN_STRAT_FAMILY_HSM,
    2u,                                          // 参数布局版本（rev2：末尾追加 stepDown）
    static_cast<int32_t>(sizeof(XnHsmOpts)),    // 与摆线族同一类型 ⇒ optsSize 同值
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "高速加工需恒径向切深实现（球头刀或摆线刀具）；层高 stepDown 由共享 opts 承载"
};

extern "C" const XnStrategyDesc* XnHsm_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：HSM 刀路生成（几何未接入 ⇒ 诚实桩） ──────────────────────────
extern "C" XnStatus XnHsm_Generate(const void* opts, const XnStratCommon* common,
                                   XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnHsmOpts* o = static_cast<const XnHsmOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnHsmOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下三步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 加工区域提取（毛坯 ∩ 目标面集 + 留量 + 刀具可达裁剪）；
         ② 恒径向切深路径的几何求交（等距线扫掠，步距由本族反解）；
         ③ 残料预测更新的体积扣减（预测更新，predicted = 1）。
       缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：区域提取 → 倾角折减 → 步距精确反解 → 弧角与能力
       分类 → 恒径向切深路径求交 → 发射 IR（进给平滑由 L7 前瞻平滑承担，
       **不**在本族参数面内）。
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
constexpr int32_t kStratRegOrdinal = 10;

extern "C" XnStatus XnStratFamily_HSM(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnHsm_Generate,
                                              &XnHsm_StrategyDesc,
                                              nullptr);
}
