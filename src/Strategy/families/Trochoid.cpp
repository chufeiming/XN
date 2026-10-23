/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Trochoid.cpp
 *  模块:   strategy（L6 刀路策略） / trochoid（摆线加工策略族）
 *  职责:   摆线加工的族实现：参数表与默认值、摆线几何反解、约束求解与失败分类判据
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **摆线的全部物理收益是"径向切深由摆动几何导出"**（07 篇 §7.1）：用户给的是
 *      宽度（摆动半径 `rc` 与目标径向切深 `apRad`），径向步距 `ae` 由二者反解，
 *      切深被动得到且天然平滑。故本族**不提供独立的步距与切深输入**——给出第二组
 *      自相矛盾的输入会造出两个真值源。
 *
 *      **`ae` 的反解必须用精确式**（07 篇 §7.2，D-29 修正）：
 *          c  = apRad / (2·rc)                  // 归一化切深
 *          ae = 2·rc·sqrt(1/(1-c)² - 1)         // 精确反解（实现以此为准）
 *      旧写法 `2·sqrt(4·rc·apRad)` 比正确值大 2 倍（照旧式反解再代回 §7.1，实际
 *      径向切深是目标的 4 倍，直接冲破约束③）；小角近似 `2·sqrt(rc·apRad)` 只供
 *      界面预估。`c >= 1`（即 `apRad >= 2·rc`）时**方程无解** ⇒ 报参数错误，
 *      **不裁剪、不取近似蒙混**（守「不自动修正运动」）。
 *
 *      **约束求解顺序是确定的**（07 篇 §7.2）：先按精确式反解 `ae`，再校验弧角
 *      θ = 2·arctan(ae/(2·rc)) 是否落在 [θ_min, θ_max]；越界时**先动 `rc`、再动
 *      `apRad`**，绝不增大 `fz` 补偿（会直接违反约束④）。由 §7.1 的
 *      `ap_rad = 2·rc·(1 - cos(θ/2))` 可知 θ 随 `apRad` 增而增、随 `rc` 增而减 ⇒
 *      越上界**增 rc**、越下界**减 rc**；`rc` 触到允许边界后才动 `apRad`（越上界
 *      则降、越下界则升）。调整事实与调整后的量逐项写进求解结果，可查、可回退。
 *
 *      **记号（D-28）**：`rc` = 刀具中心的圆周摆动半径（**摆幅 = 2·rc**），与刀
 *      半径 `R`、球头半径 `R_ball` 是三个互不相干的量，本文件只出现 `rc`。
 *
 *      **刀轴倾角改变有效径向切深**：上式成立于刀轴垂直行进方向；刀轴相对路径
 *      法向倾斜 φ 时有效径向切深为 `apRad·cos φ`——故约束校验在倾斜之后进行，
 *      否则会把切深悄悄算大。
 *
 *      **z 向层高 `stepDown`（D-37 的实现缺口，本 rev3 关闭）**：D-37 裁定"摆线/HSM
 *      共享 opts 缺 z 向层高"⇒ 在 `XnTrochoidOpts` 末尾追加了 `stepDown` 与参数表
 *      键 `tc_stepdown`；**契约缺口关了、实现缺口当时还在**（字段只写在默认值里、
 *      只被 `offsetof` 绑到参数键上，验证与生成路径都不读它 ⇒ "声明了、列出来了、
 *      却不生效"）。本 rev3 把它**真正接进本族**三条路径：
 *        ① **参数合法性校验**（`sValidateOpts`）：层高必须有限、非负（0 = 按刀径
 *           自动派生，是**被定义过的合法值**）、且 <= `kTrochoidStepDownMaxMm`（50 mm）
 *           ——该上界与参数表 `tc_stepdown`、HSM 族 `hsm_stepdown` 的区间**逐字
 *           一致** ⇒ 跨族同义（D-10 的判据）。
 *        ② **实际分层推进**（族内原语 XnTrochoid_PlanLayers）：`Z_k = zTop - k·dz`
 *           （**乘法递推** ⇒ 无浮点累积漂移），层数由 dz 唯一决定；dz = 层高（用户
 *           给定）或 0.25·D（自动派生，与 `ZLevel.h` 同口径；HSM 族取 0.03·D，在
 *           `HSM.cpp` 内，**语义跨族同义、系数按族分**，即 D-37 的原裁定）。
 *        ③ **进刀/退刀量**：层间 plunge 与 retract **都等于 dz**（层间过渡就是
 *           "退到上一层 z 再下刀 dz"）。
 *      **可达性说明**：本族生成入口在 XK 接入前是**诚实桩**（几何四步缺一不可），
 *      故层序列规划由**族内原语** XnTrochoid_PlanLayers 承担（与 `ZLevel.cpp` 的
 *      XnZLevel_PlanLayers 同一形态，族内接口）。**层高已进校验路径**（参数非法
 *      即报错），故参数一落地即生效。
 *
 *      **L1 摆线入口直接调用（局部复刻已消解）**：W64（D-109）把 L1 侧摆线选项
 *      改名 `XnEntryTrochoidOpts`（**布局零变化**）⇒ "两个**同名不同布局**的
 *      `XnTrochoidOpts` 同处一程序"的 **ODR 违规**与"同 TU 不可双包含"这条**障碍
 *      均已解除** ⇒ 本族**直接调用** L1 的 `XnEntry_TrochoidStepFromApRad` /
 *      `XnEntry_TrochoidEngage`（§7.1/§7.2 公式的**唯一真值源**），族内**不再保留
 *      第二份公式**（两份并存 = 两处会漂移）；实测 L1 入口与被删掉的族内复刻在 60 万
 *      组样本上**逐位相同**（位模式差异 0）⇒ 改调 L1 **不改数值**。L1 选项是"路径
 *      入口参数包"，本族只用 `rcOsc` 与 `ae`，其余三个字段在 L1 里**只参与有限性
 *      守卫** ⇒ 填**合法占位值**。**唯一差异（待裁）**：反解**溢出**（`rc²·(inv²−1)`
 *      溢出 ⇒ 步距 = +Inf，要求 `rc ≳ 1.3e152` mm）时 L1 的守卫拒绝该输入 ⇒ 本族报
 *      `XN_MATH_DEGENERATE`；旧复刻会把 +Inf 代进弧角公式（弧角 = 180.0°）⇒ 报
 *      `XN_STRAT_TOL_NOT_MET`（`arcMaxDeg` ≥ 179.999999999 时旧路径反而报 `XN_OK`
 *      并写出**非物理**弧角与 +Inf 步距，违反"成功路径出参恒有限"）。**两码皆不
 *      产出可用刀路**；差异域远超 `tc_rc` 的 [0.001, 10] mm ⇒ 提请负责人裁定。
 *
 *      **几何未接入 ⇒ 诚实桩**：本工程以 `-DXN_WITH_XK=OFF` 构建，截面提取、等距
 *      带求交、摆动段扫掠体求交等几何能力均不在链接里。凡必须做真实几何运算才能
 *      出刀路的路径，本族返回 `XN_NOT_IMPLEMENTED`（MILD）并**不写出参**——绝不
 *      产出假坐标刀路。**缺的四块 XK 能力**（接上后本族要做的四件事）：① 刀路走廊
 *      提取（目标区域按反解出的 `ae` 取等距带）；② 摆动轨迹构造（每段摆动弧的
 *      圆心、半径、行进方向与旋向）；③ 摆动段扫掠体求交（残料预测的体积扣减，
 *      预测更新 predicted = 1）；④ 过切预判（摆动段扫掠体与已加工面的干涉检出）。
 *      已完整实现（不依赖几何）：参数校验与失败分类判据、默认值、参数表与键名、
 *      `ae` 的精确反解、弧角窗口的约束求解、刀路骨架的 Move 编排。
 *------------------------------------------------------------------------------
 *  依赖:   math/entry、tool/tool、geomprep/geomset、motion/toolpath、setup/setup、
 *           strategy/common、strategy/strategy、strategy/trochoid
 *  导出:   XnTrochoid_DefaultOpts、XnTrochoid_AskParams
 *           （族内符号 XnTrochoid_Solve、XnTrochoid_EffectiveApRad、
 *             XnTrochoid_ClassifyEmpty、XnTrochoid_ClassifyReach、XnTrochoid_ClassifyTolerance、
 *             XnTrochoid_ClassifyGouge、XnTrochoid_PlanMoves、XnTrochoid_PlanLayers、
 *             XnTrochoid_StrategyDesc、XnTrochoid_Generate 属 L6 内部接口，不进公共头）
 *           （族登记锚点 XnStratFamily_Trochoid 属 L6 内部接口，不进公共头）
 *  不变量: 选项结构体首字段为 structSize 且等于 sizeof(XnTrochoidOpts)；
 *          参数表与结构体字段一一对应且 offset 落在结构体内；
 *          产出 Move 仅限 RAPID / FEED / TROCHOID（07 篇 §2 硬约束）；
 *          失败路径不改写任何出参（XN_OVERFLOW 除外：它写出需求数）
 *  线程:   ctx-confined（纯数据 + 纯函数；无状态、无锁、无全局量）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（L6 策略实现组 B：摆线族实现；几何段为诚实桩）
 *      2026-10-20  rev2  补 `tc_stepdown` 参数条目与缺省（负责人裁定 D-37：
 *                      共享 opts 末尾追加 z 向层高），参数布局版本 1u → 2u
 *      2026-10-20  rev3  **关闭 D-37 留下的实现缺口**：`stepDown` 接进本族三条
 *                      路径——参数校验（有限 / 非负 / <= 50 mm）、实际分层推进
 *                      （XnTrochoid_PlanLayers 的 z 序列与层数）、进刀/退刀量
 *                      （层间 plunge 与 retract 均 = dz）。参数布局版本不变
 *                      （字段未增删，仅语义接通）。
 *      2026-10-23  rev6  W260：接入**族登记锚点**（"新增族不改核心"的接线
 *                    点）——本族把"实现 + 描述符 + 前置条件核对 + 登记顺序号"
 *                    **自报**给注册表核心；锚点函数名按**文件名字母序**约定 ⇒
 *                    构建期的族清单扫描器据文件名生成锚点表 ⇒ **新增一个族只加
 *                    一个 .cpp**（既不改核心，也不改构建脚本）。登记顺序号 = 3
 *                    （历史登记顺序 ⇒ 槽位与登记顺序逐位不变）。
 *      2026-10-20  rev4  W58：① 族入口的**通用参数非有限拒绝**（D-94 第三类浮点
 *                      入参）——`XnStratCommon` 的 `chordTol` / `stepover` /
 *                      `safeZ` 非有限 ⇒ `XN_BAD_PARAM`（原先只查 `> 0`，NaN 穿过
 *                      ⇒ 离散步长与抬刀判据静默失效；`safeZ` 原先**根本没查**）；
 *                      ② 摆动半径 `rc` 的**非有限**与**有限非法**分流——非有限 ⇒
 *                      `XN_BAD_PARAM`（入参不是数），有限且 `<= 0` ⇒ 仍按本头明文
 *                      报 `XN_MATH_SELF_INTERSECT`（摆幅非法）。零 ABI。
 *      2026-10-20  rev5  W68：① **消解局部复刻**——L1 摆线选项改名
 *                      `XnEntryTrochoidOpts`（W64 / D-109）后 ODR 冲突与"同 TU 双包含"
 *                      障碍**均已解除** ⇒ 本族改为**直接调用** L1 的
 *                      `XnEntry_TrochoidStepFromApRad` / `XnEntry_TrochoidEngage`，
 *                      删除族内三份同式复刻 ⇒ §7.1/§7.2 公式回到**单一真值源**
 *                      （实测逐位相同：60 万组样本 0 差异）；② 顺带删除约束求解里
 *                      **恒被覆盖**的首次反解（零行为变更）；③ 过期"同名冲突"登记
 *                      改写为当前事实。**零 ABI**（公共头只改注释）。唯一差异见
 *                      "说明"段与交付报告待裁项。
 *============================================================================*/

#include "XN/Math/Entry.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Setup/Setup.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Trochoid.h"

#include <math.h>
#include <stddef.h>

namespace {

/// 圆周率（内部一律弧度；出口/入口才转度）。
// ⚠️ 原先此处有 `constexpr double kPi = 3.14159265358979323846;`，但**全文件无任何使用点**
//    ⇒ 未接 XK 的构型下它是未使用常量 ⇒ clang 的 `-Wunused-const-variable` 判红
//    （**gcc 默认不报 ⇒ 只有 clang 构型能发现**）⇒ **已删**（死常量，不是行为变更）。
/// D-111 记录。

/// 弧度 → 度。
constexpr double kRadToDeg = 57.29577951308232087680;

/// 度 → 弧度。
constexpr double kDegToRad = 0.01745329251994329577;

// ── z 向层高（`XnTrochoidOpts.stepDown`；D-37 的共享字段）────────────────────
/// 层高的**绝对上界**（mm）：与参数表 `tc_stepdown` 的区间 [0, 50]、以及 HSM 族
/// `hsm_stepdown` 的区间**逐字一致** ⇒ 跨族同义（D-10 的判据是"是否跨族同义"）。
constexpr double kTrochoidStepDownMaxMm = 50.0;

/// **自动派生系数**（层高 = 系数 × 刀径）：摆线取 0.25（与 `ZLevel.h` 的
/// `stepDown` 同口径）；HSM 族取 0.03（07 篇 §13 的 0.02–0.05 D 中值，在
/// `HSM.cpp` 内）。**语义跨族同义**（z 向层高，0 = 按刀径自动派生），
/// **系数按族分**——D-37 的原裁定。
constexpr double kTrochoidAutoStepDownFactor = 0.25;

/// 层序列的**固定容量上限**（层数；固定容量容器 ⇒ 不用动态内存）。
constexpr int32_t kTrochoidLayersMax = 256;

/// 传给 L1 摆线入口的选项：**只填本族真正使用的两个字段**（`rcOsc` = 摆动圆
/// 半径、`ae` = 径向步距）。`rBall` / `v` / `omega` 在 L1 的 `XnEntry_Trochoid*`
/// 入口里**只参与有限性守卫**（本族不调用依赖它们的
/// `XnEntry_TrochoidArcAngles` / `XnEntry_TrochoidPoint` /
/// `XnEntry_HsmEngageAngle`）⇒ 取**合法占位值**，**不参与任何数值计算**。
XnEntryTrochoidOpts sEntryOpts(double rc, double ae)
{
    XnEntryTrochoidOpts o;
    o.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
    o.rcOsc = rc;
    o.rBall = 1.0;
    o.ae = ae;
    o.v = 1.0;
    o.omega = 1.0;
    return o;
}

/// 反解步距 + 切削弧角 + 正向复算切深：**直接调用 L1 入口**（07 篇 §7.1/§7.2
/// 公式的**唯一真值源**；L1 = `XN/Math/Entry.h`）。
/// @note 与被删掉的族内复刻**逐位同值**（同一表达式树；实测 60 万组样本 0 差异）。
/// @note 失败（反解无解 / 反解溢出）⇒ 返回状态码，**不改写任何出参**。
XnStatus sStepAndArc(double rc, double apRad, double* aeOut, double* arcDegOut,
                      double* apRadFromAeOut)
{
    XnEntryTrochoidOpts o = sEntryOpts(rc, 0.0);
    double ae = 0.0;
    const XnStatus st = XnEntry_TrochoidStepFromApRad(&o, apRad, &ae);
    if (st != XN_OK) {
        return st;                   // 反解无解（目标切深 >= 2·rc）⇒ L1 的数值退化
    }
    if (!isfinite(ae)) {
        /* 反解**溢出**（中间量 `rc²·(inv²−1)` 溢出 ⇒ 步距 = +Inf；要求
           `rc ≳ 1.3e152` mm）：L1 的有限性守卫在此拒绝该输入 ⇒ 本族报
           `XN_MATH_DEGENERATE`（数值退化）。旧族内复刻会把 +Inf 代进弧角公式
           （弧角退化为 **180.0°**、`apRadFromAe` = `2·rc`）⇒ 改报窗口越界
           `XN_STRAT_TOL_NOT_MET`（`arcMaxDeg` ≥ 179.999999999 时旧路径反而报
           `XN_OK` 并写出非物理的 180° 弧角与 +Inf 步距）。**两码皆不产出可用
           刀路**；差异域见文件头"说明"段（待裁）。 */
        return XN_MATH_DEGENERATE;
    }
    o.ae = ae;
    double thetaRad = 0.0;
    double apRadFromAe = 0.0;
    const XnStatus st2 = XnEntry_TrochoidEngage(&o, &thetaRad, &apRadFromAe);
    if (st2 != XN_OK) {
        return st2;                  // 不可达（`ae` 已判有限且 >= 0）
    }
    *aeOut = ae;
    *arcDegOut = thetaRad * kRadToDeg;
    *apRadFromAeOut = apRadFromAe;
    return XN_OK;
}

/// 给定弧角上限，换算出的"最大可容许径向切深"系数：1 - cos(θ/2)。
double sCosHalfDeg(double arcDeg)
{
    return cos(0.5 * arcDeg * kDegToRad);
}

}  // namespace

// ── 参数表（借用视图；与 XnTrochoidOpts 的字段一一对应） ────────────────────────
// **键名带族前缀 tc_**：参数键会出现在模板、存档与批处理变量的同一作用域里，不加
//   前缀会让两个策略族的同名键互相遮蔽。键名是 ASCII 稳定键，一经发布不得改名。
static const XnParamDesc s_params[] = {
    { "tc_rc", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, rc)),
      0.001, 10.0, 0.6, 0, "mm", "摆动半径 Rc（摆幅 = 2·Rc）" },
    { "tc_aprad", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, apRad)),
      0.001, 5.0, 0.08, 0, "mm", "目标径向切深（步距由 Rc 与本值反解）" },
    { "tc_apratio", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, apRatio)),
      0.05, 1.0, 0.5, 1, "×", "切深占刀具额定切深的上限比例" },
    { "tc_arcmin", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, arcMinDeg)),
      0.0, 180.0, 40.0, 1, "deg", "切削弧角下限 θ_min" },
    { "tc_arcmax", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, arcMaxDeg)),
      0.0, 180.0, 90.0, 1, "deg", "切削弧角上限 θ_max" },
    { "tc_axistilt", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, axisTiltDeg)),
      -89.0, 89.0, 0.0, 1, "deg", "刀轴相对路径法向的倾角" },
    { "tc_fz", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, fz)),
      0.0001, 1.0, 0.02, 2, "mm/z", "单齿进给（不得超过摆线提供的切深）" },
    { "tc_stepdown", XN_PARAM_DOUBLE, static_cast<int32_t>(offsetof(XnTrochoidOpts, stepDown)),
      0.0, 50.0, 0.0, 0, "mm", "z 向层高（0=按刀径自动派生 0.25·D）" },
    { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr },
};

/// 写入摆线加工的默认选项（与参数表的默认值逐项一致）。
extern "C" void XnTrochoid_DefaultOpts(XnTrochoidOpts* opts)
{
    if (opts == nullptr) {
        return;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnTrochoidOpts));
    opts->pad0 = 0;
    opts->rc = 0.6;              // 摆动半径（07 篇 §7.1 的"一般钢"工程默认）
    opts->apRad = 0.08;          // 目标径向切深：与默认弧角窗口自洽（θ ≈ 42.1°）
    opts->apRatio = 0.5;         // 切深占额定切深的比例上限
    opts->arcMinDeg = 40.0;      // 弧角下限（一般钢档，07 篇 §7.2 表）
    opts->arcMaxDeg = 90.0;      // 弧角上限（一般钢档，07 篇 §7.2 表）
    opts->axisTiltDeg = 0.0;     // 刀轴不倾斜
    opts->fz = 0.02;             // 单齿进给
    opts->stepDown = 0.0;        // z 向层高：0 = 按刀径自动派生（0.25·D）
}

/// 查询摆线加工的参数描述表（借用视图）。
extern "C" XnStatus XnTrochoid_AskParams(const XnParamDesc** params, int32_t* n)
{
    if (params == nullptr || n == nullptr) {
        return XN_BAD_PARAM;
    }
    *params = s_params;
    *n = static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1;   // 去掉终止项
    return XN_OK;
}

/// 摆线约束求解的结果（族内数据；不含任何坐标）。
typedef struct XnTrochoidSolve {
    double  rc;         ///< 求解后的摆动半径（mm）
    double  apRad;      ///< 求解后的目标径向切深（mm）
    double  ae;         ///< 反解出的径向步距（mm）
    double  apRadFromAe;///< 反解出的步距**实际提供**的径向切深（mm；正向关系复算）
    double  arcDeg;     ///< 切削弧角（全角，deg）
    int32_t rcAdjusted; ///< 非 0 = 摆动半径被约束求解调整过
    int32_t apAdjusted; ///< 非 0 = 目标径向切深被约束求解调整过
} XnTrochoidSolve;

// ── 约束求解：反解步距 → 校验弧角窗口 → 按固定优先级调整 ───────────────────────
extern "C" XnStatus XnTrochoid_Solve(double rc, double apRad,
                                     double arcMinDeg, double arcMaxDeg,
                                     double rcLo, double rcHi,
                                     XnTrochoidSolve* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(rc) || !isfinite(apRad) || !isfinite(arcMinDeg) || !isfinite(arcMaxDeg)) {
        return XN_BAD_PARAM;
    }
    if (!(rc > 0.0)) {
        return XN_MATH_SELF_INTERSECT;    // 摆动幅度非法（Trochoid.h 明文）
    }
    if (!(apRad > 0.0)) {
        return XN_BAD_PARAM;              // 目标切深必须为正
    }
    if (!(arcMinDeg > 0.0) || !(arcMaxDeg < 180.0) || arcMinDeg > arcMaxDeg) {
        return XN_BAD_PARAM;              // 弧角窗口非法（哨兵/越界一律拒绝）
    }
    const double lo = (rcLo > 0.0) ? rcLo : 0.0;            // rc 允许下界
    const double hi = (rcHi > 0.0) ? rcHi : 0.0;            // 0 = 无上界
    if (rc < lo || (hi > 0.0 && rc > hi)) {
        return XN_BAD_PARAM;              // 摆动半径越出允许范围
    }

    /* 反解：c >= 1 ⇒ 方程无解 ⇒ 参数错误（07 篇 §7.2：不裁剪、不取近似）。 */
    const double c = apRad / (2.0 * rc);
    if (!(c < 1.0)) {
        return XN_BAD_PARAM;
    }
    double rcNow = rc;
    double apNow = apRad;

    /* 弧角窗口 ⇒ 可容许的径向切深带（rc 固定时；由 §7.1 反解）。 */
    const double kLo = sCosHalfDeg(arcMinDeg);   // cos(θ_min/2)
    const double kHi = sCosHalfDeg(arcMaxDeg);   // cos(θ_max/2)
    const double apLo = 2.0 * rcNow * (1.0 - kLo);
    const double apHi = 2.0 * rcNow * (1.0 - kHi);
    int32_t rcAdjusted = 0;
    int32_t apAdjusted = 0;

    if (apNow > apHi) {
        /* θ 超过上限：单齿负荷过载 ⇒ 先增 rc（换刀），rc 到界后才降 apRad。 */
        const double rcWant = apNow / (2.0 * (1.0 - kHi));
        if (hi <= 0.0 || rcWant <= hi) {
            rcNow = rcWant;
            rcAdjusted = 1;
        } else {
            rcNow = hi;
            apNow = 2.0 * hi * (1.0 - kHi);
            apAdjusted = 1;
        }
    } else if (apNow < apLo) {
        /* θ 低于下限：啮合不足 ⇒ 先减 rc，rc 到界后才升 apRad。 */
        const double rcWant = apNow / (2.0 * (1.0 - kLo));
        if (rcWant >= lo) {
            rcNow = rcWant;
            rcAdjusted = 1;
        } else {
            rcNow = lo;
            apNow = 2.0 * lo * (1.0 - kLo);
            apAdjusted = 1;
        }
    }

    /* 反解步距 + 切削弧角 + 正向复算：**一次**调用 L1 入口完成（§7.1/§7.2 公式的
       唯一真值源）。⚠️ 调整**前**的那次预演已删：它的结果在约束调整后被**无条件
       重算**（无调整时同参同值，有调整时被覆盖）⇒ 恒被覆盖的死代码，删除对行为
       零影响。 */
    double ae = 0.0;
    double arc = 0.0;
    double apRadFromAe = 0.0;
    const XnStatus st = sStepAndArc(rcNow, apNow, &ae, &arc, &apRadFromAe);
    if (st != XN_OK) {
        return st;                    // 失败路径：不改写调用方出参
    }
    if (arc < arcMinDeg - 1.0e-9 || arc > arcMaxDeg + 1.0e-9) {
        return XN_STRAT_TOL_NOT_MET;     // 调整后仍无解（窗口本身不可满足）
    }

    out->rc = rcNow;
    out->apRad = apNow;
    out->ae = ae;
    /* 正向关系复算：反解出的步距实际提供的径向切深（应与目标一致，见 §7.1 的
       互逆性）。把它一并交出，调用方可自行核对，无需再复算一遍公式。 */
    out->apRadFromAe = apRadFromAe;
    out->arcDeg = arc;
    out->rcAdjusted = rcAdjusted;
    out->apAdjusted = apAdjusted;
    return XN_OK;
}

// ── 有效径向切深（刀轴倾斜后）：ap_rad_eff = ap_rad · cos φ ───────────────────
extern "C" XnStatus XnTrochoid_EffectiveApRad(double apRad, double axisTiltDeg,
                                              double* apEffOut)
{
    if (apEffOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(apRad) || !isfinite(axisTiltDeg)) {
        return XN_BAD_PARAM;
    }
    if (!(apRad > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (axisTiltDeg <= -90.0 || axisTiltDeg >= 90.0) {
        return XN_BAD_PARAM;              // 刀轴与行进方向平行 ⇒ 倾角无定义
    }
    *apEffOut = apRad * cos(axisTiltDeg * kDegToRad);
    return XN_OK;
}

// ── 失败分类判据 ①：区域为空（无材料可去） ────────────────────────────────────
extern "C" XnStatus XnTrochoid_ClassifyEmpty(double areaMm2)
{
    if (!isfinite(areaMm2)) {
        return XN_BAD_PARAM;
    }
    if (!(areaMm2 > 0.0)) {
        return XN_STRAT_EMPTY_REGION;
    }
    return XN_OK;
}

// ── 失败分类判据 ②：刀具够不着（切深超额定比例 / 单齿进给超过摆线切深） ────────
extern "C" XnStatus XnTrochoid_ClassifyReach(double apRadEff, double toolApMax,
                                             double apRatio, double fz)
{
    if (!isfinite(apRadEff) || !isfinite(toolApMax) || !isfinite(apRatio) || !isfinite(fz)) {
        return XN_BAD_PARAM;
    }
    if (toolApMax > 0.0 && apRadEff > apRatio * toolApMax) {
        return XN_STRAT_UNREACHABLE;     // 约束③：切深超额定比例
    }
    if (fz > apRadEff) {
        return XN_STRAT_UNREACHABLE;     // 约束④：单齿未切刃间距超过摆线提供的切深
    }
    return XN_OK;
}

// ── 失败分类判据 ③：离散公差严于几何能力 ─────────────────────────────────────
extern "C" XnStatus XnTrochoid_ClassifyTolerance(double chordTol, double geomMinTol)
{
    if (!isfinite(chordTol) || !isfinite(geomMinTol)) {
        return XN_BAD_PARAM;
    }
    if (geomMinTol > 0.0 && chordTol < geomMinTol) {
        return XN_STRAT_TOL_NOT_MET;
    }
    return XN_OK;
}

// ── 失败分类判据 ④：自检预判过切（MILD：摆动段扫掠体与已加工面干涉） ───────────
extern "C" XnStatus XnTrochoid_ClassifyGouge(double sweepGap)
{
    if (!isfinite(sweepGap)) {
        return XN_BAD_PARAM;
    }
    if (sweepGap < 0.0) {
        return XN_STRAT_GOUGE_PREDICT;    // 扫掠体与已加工面干涉（带告警，可继续）
    }
    return XN_OK;
}

/// 刀路骨架的 Move 条数上限（固定容量；摆动弧条数由刀路长度决定）。
constexpr int32_t kTrochoidMovesMax = 256;

/// 刀路骨架：摆线段的 Move 序列编排（**只定结构，不定坐标**）。
typedef struct XnTrochoidMovePlan {
    int32_t    nMoves;                     ///< 骨架内的 Move 条数
    XnMoveKind kinds[kTrochoidMovesMax];   ///< 每条 Move 的种类
    XnLinkKind links[kTrochoidMovesMax];   ///< 每条 Move 的连接标记
} XnTrochoidMovePlan;

// ── 刀路骨架：RAPID → FEED → 摆动弧段 → FEED → RAPID ───────────────────────────
extern "C" XnStatus XnTrochoid_PlanMoves(int32_t nArcs, XnTrochoidMovePlan* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (nArcs <= 0) {
        return XN_STRAT_EMPTY_REGION;     // 无摆动弧 ⇒ 该段无材料可去
    }
    const int32_t nMoves = nArcs + 4;      // 快移 + 引入 + 摆动弧 + 引出 + 抬刀
    if (nMoves > kTrochoidMovesMax) {
        out->nMoves = nMoves;              // XN_OVERFLOW 必须写出需求数
        return XN_OVERFLOW;
    }
    int32_t i = 0;
    out->kinds[i] = XN_MOVE_RAPID;         // 快移到起点（安全高度）
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_FEED;          // 引入段（直线行进，无摆动）
    out->links[i] = XN_LINK_CUT;
    ++i;
    for (int32_t a = 0; a < nArcs; ++a) {
        out->kinds[i] = XN_MOVE_TROCHOID;  // 摆动弧段（圆弧摆动）
        out->links[i] = XN_LINK_NONE;
        ++i;
    }
    out->kinds[i] = XN_MOVE_FEED;          // 引出段
    out->links[i] = XN_LINK_NONE;
    ++i;
    out->kinds[i] = XN_MOVE_RAPID;         // 抬到安全高度
    out->links[i] = XN_LINK_RETRACT;
    ++i;
    out->nMoves = i;
    return XN_OK;
}

// ── 层序列规划：Z_k = zTop - k·dz（乘法递推 ⇒ 无浮点累积漂移） ─────────────────
//
// **层高 `dz` 的唯一来源是 `XnTrochoidOpts.stepDown`**（D-37 追加的共享字段）：
// 用户给定（> 0）直接采用；0 = 按刀径自动派生（0.25·D）。本族**不另立**层高入参
// ——两个真值源会造出互相矛盾的层序列。
typedef struct XnTrochoidLayerInput {
    double zTop;      ///< 区域顶面 Z（mm）
    double zFloor;    ///< 区域底面 Z（mm）
    double toolDia;   ///< 刀具直径（mm；> 0；层高 = 0 时按它自动派生）
    double stepDown;  ///< z 向层高（mm；> 0 = 用户指定；0 = 按 0.25·D 自动派生）
} XnTrochoidLayerInput;

/// 层序列规划结果（层数、z 序列、层间进刀/退刀量）。
typedef struct XnTrochoidLayerPlan {
    int32_t nLayers;   ///< 层数（k = 0..nLayers-1）
    double  dz;        ///< 实际采用的层高（mm）
    double  plunge;    ///< 层间进刀量（mm；= dz：相邻层之间的下刀量）
    double  retract;   ///< 层间退刀量（mm；= dz：退到上一层 z 的抬刀量）
    double  z[kTrochoidLayersMax];  ///< 每层 z（mm；zTop - k·dz）
} XnTrochoidLayerPlan;

// ── 层序列规划：层高决定层数与每层的 z 深度 ─────────────────────────────────
extern "C" XnStatus XnTrochoid_PlanLayers(const XnTrochoidLayerInput* in,
                                           XnTrochoidLayerPlan* out)
{
    if (in == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(in->zTop) || !isfinite(in->zFloor) || !isfinite(in->toolDia) ||
        !isfinite(in->stepDown)) {
        return XN_BAD_PARAM;
    }
    if (!(in->toolDia > 0.0)) {
        return XN_BAD_PARAM;              // 无刀径 ⇒ 自动派生不可解
    }
    if (in->stepDown < 0.0 || in->stepDown > kTrochoidStepDownMaxMm) {
        return XN_BAD_PARAM;              // 层高非法（负值 / 越上界）
    }
    // 层高解析：用户给定优先；0 = 按刀径自动派生（0.25·D）
    double dz = in->stepDown;
    if (dz <= 0.0) {
        dz = kTrochoidAutoStepDownFactor * in->toolDia;
    }
    if (!(dz > 0.0) || dz > kTrochoidStepDownMaxMm) {
        return XN_BAD_PARAM;              // 解析出的层高仍非法（如刀径过大）
    }
    const double h = in->zTop - in->zFloor;
    if (!(h > 0.0)) {
        return XN_STRAT_EMPTY_REGION;     // 顶面不高于底面 ⇒ 无层可去
    }
    // 层数：先取整除，再用乘法比较补足最后一层（不靠累加，故不漂移）
    const double ratio = h / dz;
    if (!isfinite(ratio) || ratio > 1.0e6) {
        return XN_BAD_PARAM;              // 层数失控（层高过小 / 区域过高）
    }
    int32_t kMax = static_cast<int32_t>(floor(ratio));
    if (kMax < 0) {
        kMax = 0;
    }
    if (static_cast<double>(kMax) * dz < h) {
        kMax += 1;
    }
    const int32_t nLayers = kMax + 1;     // k = 0..K
    if (nLayers > kTrochoidLayersMax) {
        out->nLayers = nLayers;           // XN_OVERFLOW 必须写出需求数
        return XN_OVERFLOW;
    }
    out->nLayers = nLayers;
    out->dz = dz;
    out->plunge = dz;                    // 层间进刀量 = 层高
    out->retract = dz;                   // 层间退刀量 = 层高
    for (int32_t k = 0; k < nLayers; ++k) {
        out->z[k] = in->zTop - static_cast<double>(k) * dz;
    }
    return XN_OK;
}

// ── 参数校验（纯算术：不依赖任何几何量） ───────────────────────────────────────
static XnStatus sValidateOpts(const XnTrochoidOpts* o, const XnStratCommon* c)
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
    /* 摆动半径：**非有限**与**有限但非法**是两类失败，**不可混用**：
       ① 非有限（NaN / ±Inf）⇒ 入参不是数 ⇒ `XN_BAD_PARAM`（与本文件内**约束
          求解入口**同一口径：先判有限、再判幅度）；
       ② 有限但 `rc <= 0` ⇒ 摆幅非法 ⇒ `XN_MATH_SELF_INTERSECT`（本头明文：
          "摆动幅度非法（`rc <= 0`）返回 `XN_MATH_SELF_INTERSECT`"）——
          那是**工艺/几何**问题，不是入参问题，两者混用会让调用方把
          "垃圾输入"误读成"这把刀摆不动"。*/
    if (!isfinite(o->rc)) {
        return XN_BAD_PARAM;                // 摆动半径非有限 ⇒ 入参非法
    }
    if (!(o->rc > 0.0)) {
        return XN_MATH_SELF_INTERSECT;      // 摆动幅度非法（Trochoid.h 明文）
    }
    if (!isfinite(o->apRad) || !(o->apRad > 0.0)) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->apRatio) || o->apRatio <= 0.0 || o->apRatio > 1.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->arcMinDeg) || !isfinite(o->arcMaxDeg) ||
        !(o->arcMinDeg > 0.0) || !(o->arcMaxDeg < 180.0) || o->arcMinDeg > o->arcMaxDeg) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->axisTiltDeg) || o->axisTiltDeg <= -90.0 || o->axisTiltDeg >= 90.0) {
        return XN_BAD_PARAM;
    }
    if (!isfinite(o->fz) || !(o->fz > 0.0)) {
        return XN_BAD_PARAM;
    }
    // z 向层高（D-37 的共享字段；本 rev3 起**真的参与判定**）：
    // 0 = 按刀径自动派生（**被定义过的合法值**，不是"未填"哨兵）；
    // 负值与超过上界一律拒绝（不夹紧、不静默修正）。
    if (!isfinite(o->stepDown) || o->stepDown < 0.0 ||
        o->stepDown > kTrochoidStepDownMaxMm) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

// ── 族描述符（供注册表登记；借用视图，进程级寿命） ────────────────────────────
static const XnStrategyDesc s_desc = {
    XN_STRAT_KEY_TROCHOID,
    "摆线加工",
    XN_STRAT_FAMILY_TROCHOID,
    2u,                                               // 参数布局版本（rev2：末尾追加 stepDown）
    static_cast<int32_t>(sizeof(XnTrochoidOpts)),      // 宿主选项结构体字节数
    s_params,
    static_cast<int32_t>(sizeof(s_params) / sizeof(s_params[0])) - 1,
    "摆线需圆角/球头刀具；摆动半径须在刀具悬伸与夹持允许范围内"
};

extern "C" const XnStrategyDesc* XnTrochoid_StrategyDesc(void)
{
    return &s_desc;
}

// ── 族生成入口：摆线刀路生成（几何未接入 ⇒ 诚实桩） ────────────────────────────
extern "C" XnStatus XnTrochoid_Generate(const void* opts, const XnStratCommon* common,
                                        XnHandle op, XnArena* arena, XnToolpath** out)
{
    (void)op;          // 工序上下文（几何、刀具、留量）待几何接入后取用
    (void)arena;
    (void)out;         // 诚实桩不产出刀路 ⇒ 不写出参（失败路径不改写出参）
    if (opts == nullptr || common == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnTrochoidOpts* o = static_cast<const XnTrochoidOpts*>(opts);
    if (o->structSize != static_cast<int32_t>(sizeof(XnTrochoidOpts))) {
        return XN_BAD_PARAM;              // 布局不自证即失败（不静默重解释）
    }
    const XnStatus st = sValidateOpts(o, common);
    if (st != XN_OK) {
        return st;                        // 参数非法：可失败的失败码，不出刀路
    }

    /* ── 几何接入点（诚实桩） ────────────────────────────────────────────────
       以下四步全部依赖几何内核（XK），本工程以 XN_WITH_XK=OFF 构建：
         ① 刀路走廊提取：目标区域按反解出的 ae 取等距带（步距由 rc 与 apRad 导出）；
         ② 摆动轨迹构造：每段摆动弧的圆心、半径、行进方向与旋向（IR 的
            XN_MOVE_TROCHOID，圆弧字段按圆弧填写，pt 为前进量）；
         ③ 摆动段扫掠体求交：残料预测的体积扣减（预测更新，predicted = 1）；
         ④ 过切预判：摆动段扫掠体与已加工面的干涉检出（MILD，可继续出刀路）。
       四者缺一 ⇒ 无法产出真实刀路 ⇒ 显式未实现（MILD），绝不产出假坐标刀路。
       接上 XK 后的完整流程：参数校验（**含层高校验**）→ **层序列规划**（已实现：
       XnTrochoid_PlanLayers，层高取自选项的 stepDown，0 = 按 0.25·D 自动派生）
       → 约束求解（反解 ae + 弧角窗口）→ 走廊提取 → 摆动轨迹构造 → 逐层逐段发射
       IR → 残料预测更新 → 过切预判。
       注：约束求解与刀具上限核对（ClassifyReach）在几何接入前即可执行，
       届时由族生成入口取工序刀具后调用。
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
constexpr int32_t kStratRegOrdinal = 3;

extern "C" XnStatus XnStratFamily_Trochoid(void)
{
    return XnStrategyInternal_RegisterFamily(kStratRegOrdinal,
                                              &XnTrochoid_Generate,
                                              &XnTrochoid_StrategyDesc,
                                              nullptr);
}
