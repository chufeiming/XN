/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Prep.cpp
 *  模块:   geomprep（L4 几何准备） / prep（几何准备流水线编排）
 *  职责:   七阶段准备流水线的编排、默认选项族、生效容差族与 XK 接入胶水
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是编排面，不是几何算法面**（《04 篇》§3.1 / §3.2）：缝合走 XK
 *      缝合算子、判定走本层去特征入口、毛坯走本层毛坯入口、面合并的分级提交
 *      是本层唯一的自研保形逻辑。本文件做四件事：给出**可复现的默认值**、
 *      给出**阶段次序与失败分档的落点**、在几何能力缺席时**如实降级**、
 *      在几何能力在场时**如实执行**。
 *
 *      **XK 接入阶段 2（2026-10-20）：几何依赖入口已真实实现**。链接几何内核
 *      的构型（`-DXN_WITH_XK=ON` ⇒ `XN_HAVE_XK=1`）下，`XnPrep_CheckStock` 与
 *      `XnGeomPrep_Build` 走真实的几何算子；未链接时**仍是诚实桩**
 *      （`XN_NOT_IMPLEMENTED`）——降级契约按构型切换，不是有条件的假成功。
 *
 *      **粗网格档位：冻结常量 + 输入的纯函数**（阶段 2 裁决②）。粗网格只服务
 *      两处**上界近似**（毛坯快检的体积粗估、逐面余量判定），档位一旦"就近取
 *      值"就会让体积值不可复现，直接违反 P6 确定性。故档位写死为：
 *        ① 取体的包围盒**最长边** L（退化时取 `kMeshDegenerate`）；
 *        ② 段数 `seg = clamp(ceil(L / kMeshSegLen), kMeshSegMin, kMeshSegMax)`；
 *        ③ 段长 `edgeLen = L / seg`，弦高公差 `chordTol = edgeLen / kMeshChordDiv`。
 *      四个常量（`kMeshSegLen` / `kMeshSegMin` / `kMeshSegMax` /
 *      `kMeshChordDiv`）是**冻结常量**，登记在本说明段；档位**只**经包围盒依赖
 *      输入，**不**随机器、负载或"就近可用档位"浮动 ⇒ 同一输入两次跑得到的
 *      网格与体积**逐位相同**。
 *
 *      **XK 侧能力缺口的如实传递**（阶段 2 裁决①）：缝合失败 ⇒ `XN_PREP_UNSEWN`，
 *      **不放宽容差重试**（放宽容差 = 改变几何；重试 = 掩盖失败）。XK 侧的
 *      `XkRepair_Sew` 在 `migrateTol` / `tolerant` / `mergeCoplanar` 上仍有未实现
 *      分支、布尔真共域检测恒未实现 ⇒ 复杂件可能失败，**这是 XK 侧的事实，XN
 *      如实传递**，不降级为"成功 + 零面"。
 *
 *      ⚠️ **rev5 订正（2026-10-22，D-215；下段原句保留作考古线索）**：下段所述
 *      「`XkRepair_Sew` 在 `migrateTol` / `tolerant` / `mergeCoplanar` 上仍有未实现
 *      分支」对 `migrateTol` 与 `tolerant` **已过期**——XK 侧 `Repair.h:142-150`
 *      与 `src/Repair/Clean/Sew.cpp:16-26`（R129a/R130a）明载二者**已生效**
 *      （`migrateTol` 把宽缝容差固化到存活根顶点；`tolerant` 让容差实体按其容差
 *      参与配对阈值）。**仍成立**的只有 `mergeCoplanar`：**非零时**返
 *      `XK_NOT_IMPLEMENTED`（`Repair.h:151-152` 原文即「非零返回」），默认关，
 *      且 XK R130 的**既定立场**是「引擎从不合并共面面」（`src/Algo/Edit.cpp:180-182`）
 *      ⇒ 不是「分支没写完」，是「不做」。故本层对这三个选项显式置 0 属**取用策略**
 *      （关掉后结果与开关无关），不再是「因未实现而被迫关」。
 *
 *      **跨 TU 内部胶水（`XnGp*`）**：本层四个 TU（Prep / GeomSet / Stock /
 *      Defeature）共用同一套 XK 接入胶水（状态码映射、分区解析、引用解回、
 *      有效容差、网格档位、粗网格统计、面清单、会话/分区绑定）。胶水**定义在
 *      本文件**，在其余三个 TU 里以**文件作用域声明**引用。**不进公共头** ⇒
 *      公共 ABI 不变；`xn_geomprep` 是**静态库** ⇒ 胶水符号不外泄到用户可见
 *      ABI。（本层公共头已冻结，不便新增内部头；同层静态链接是本层既定做法。）
 *
 *      **不依赖几何的部分仍完整实现**：默认选项族是纯值函数，与 XK 无关，
 *      照常可用；它同时是**上层填参的参照**（"我传了 0"与"我没填"必须可
 *      区分，故默认项由本入口**整体给出**而不是惰性填空）。
 *
 *      **容差族里两个字段在本阶段取不到值（契约缺口，如实登记）**：
 *        ① `tSurface`（表面质量公差）：`XnPrepOpts` **没有**该字段（已冻结，
 *           不可加），而表面质量公差是 L6 的**验收指标**（03 篇 §6.3），不是
 *           本层的输入 ⇒ 记 0，语义为"不参与合成"（`tCam = max(tolEff, tChord)`）。
 *        ② `minWallTol`（缝合容差下限 = 零件最小壁厚 × 1e-3）：最小壁厚是
 *           **几何量**，须经 XK 的面遍历才算得出 ⇒ 记 0，语义为"下限未施加"，
 *           故"缝合容差 < 壁厚下限"的冲突检查**恒不触发**。
 *        两处都**不臆造数值**（AGENTS.md §3.4）：记 0 是"未取到"的诚实标记，
 *        不是"零公差"。**待裁**：是否给 `XnPrepTol` 追加表面质量公差与最小
 *        壁厚字段（公共头追加，须走 api-review）。
 *
 *      **XK 失败码的映射规则**：XK 与 XN 的状态码是两个**独立**的编号空间
 *      （段号与段内序号各自维护），故本文件按**语义等价**逐条映射（见
 *      XnGpMapStatus）；XK 侧无对等项的失败一律上抛**段码** `XN_PREP_FAULT`。
 *      **不静默降级**：XK 失败绝不改写成成功，也不重试掩盖（AGENTS.md §3.3）。
 *      XK 的 `XK_NOT_IMPLEMENTED`（"XK 侧该能力未实现"）映射到
 *      `XN_NOT_IMPLEMENTED`（"XN 侧该能力未实现"）——两者语义一致，且**如实**
 *      告诉调用方"这不是执行失败，是能力缺失"。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *        ① **MERGE 阶段无保形合并算子**：现象——《04 篇》§3.1 要求"同族分桶 →
 *           精度校验 → 分级提交"，但 XK 侧只提供 `XkSewOpts.mergeCoplanar`
 *           （其本身恒返 `XK_NOT_IMPLEMENTED`），**没有**独立的保形面合并算子。
 *           依据——`XK/include/XK/Repair/Repair.h:151-152`。
 *           ⚠️ **rev5 订正（D-215）**：上段「恒返」应读作「**非零时**返」——同页
 *           `Repair.h:151` 原文即「非零返回 XK_NOT_IMPLEMENTED」，**默认关**；且
 *           XK R130 的既定立场是「引擎从不合并共面面」⇒ 缺口的性质是
 *           **XK 不提供该算子（设计立场）**，不是「分支未写完」。本层显式置 0
 *           仍然正确，性质由「因未实现而被迫关」改为「取用策略」。
 *           处置——本层如实记 `mergeLevel = 0`、`faceOut = faceIn`，阶段状态记
 *           `XN_NOT_IMPLEMENTED`（soft 级，不改流水线返回码）。
 *           待裁——是否向 XK 申请"保形面合并"算子，或接受"分组视图代替几何合并"。
 *        ② **DEFEATURE 阶段无刀具半径入参**：现象——流水线选项 `XnPrepOpts`
 *           （已冻结）**没有**刀具有效半径，而去特征判定必须有 `R_eff`。
 *           依据——`XN/GeomPrep/Prep.h:127-140` 与 `XN/GeomPrep/Defeature.h:63-69`。
 *           处置——本层**不臆造**半径：阶段状态记 soft 跳过，`nUnreach = 0`；
 *           独立的 `XnDefeat_Analyze` 入口（有自己的 `toolREff`）**已真实实现**。
 *           待裁——`XnPrepOpts` 是否追加刀具半径字段（公共头追加，须 api-review）。
 *        ③ **离散网格未暴露为 XN 实体**：现象——`XnPrepReport.mesh` 需要一个
 *           可长期持有的网格句柄，但 XK 的三角网格是 **Arena 借用视图**
 *           （`XK/include/XK/Mesh/Mesh.h:70-73`），而冻结的 `XnXRef` **没有**
 *           Arena 承载字段。处置——离散阶段**真实执行**（真实点数、真实配额
 *           校验），但 `rep->mesh` 记 0 并在阶段注释中登记该缺口。
 *           待裁——`XnXRef` 是否追加 Arena 承载（或改由 XK 提供常驻网格实体）。
 *      ⑨ **非有限浮点入参一律拒绝**（rev4，2026-10-20，W85）：现象——本层的
 *         选项与毛坯都带浮点，而「`<= 0` 取默认」的**隐式换值**语义让 `NaN`
 *         被**静默换成缺省**（违反 AGENTS.md §3.3「不自动修正」），`±Inf` 则
 *         直接进几何算子（无界毛坯 ⇒ 无界包围盒 ⇒ 加工区域无界 ⇒ **过切**；
 *         非有限毛坯坐标系 ⇒ 坏基座 ⇒ **静默的错误几何**）。依据——D-94（结
 *         构体指针承载的浮点必须逐字段审计）+ D-93（精确可表示量用位模式硬
 *         判据）+ D-102 ①（既有守卫的判据与错误码**一律不动**）。
 *         处置——**逐字段 `isfinite` 守卫**：非有限 ⇒ `XN_BAD_PARAM`；**只判
 *         有限性**（不夹值、不换缺省）；**置于任何落笔之前**（失败时出参逐
 *         字节未改写）；**置于诚实桩之前** ⇒ 与几何内核在否**无关**（本工程
 *         出厂即 `-DXN_WITH_XK=OFF` ⇒ 装在 XK 块里的守卫保护不了出厂构型）。
 *         待裁——有限**权重之和**溢出为 `Inf`（各权重本身有限）时，`δ_face`
 *         会被算成 0 ⇒ 本层**未**改判据（那是**计算量**的有限性，不是**入参**
 *         的有限性），留待后续批次裁。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/store、core/thread、core/xref、core/mem、
 *          geomprep/prep（prep.h 已含 geomprep/stock）
 *  导出:   XnPrep_AskDefaults、XnPrep_AskTol、XnPrep_CheckStock、XnGeomPrep_Build；
 *          内部跨 TU 共享（不进公共头）：XnGpMapStatus、XnGpResolvePartition、
 *          XnGpResolveBody、XnGpTolEff、XnGpTessParams、XnGpCoarseStats、
 *          XnGpFaceList、XnGpBinding、XnGpStockBBox、XnGpStockVolume
 *  不变量: 默认选项的字段值与《04 篇》§4.1（分界角、最小面面积）与
 *          §5.2（余量分配）的工程默认值一致；`tCam == max(tolEff, tChord,
 *          tSurface)`；粗网格档位只依赖体的包围盒（输入的纯函数）；
 *          **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类）
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev5  **订正 XK 侧能力缺口的过期表述**（D-215）：`migrateTol` /
 *                    `tolerant` 早已在 XK 侧**生效**（R129a/R130a），原文「仍有
 *                    未实现分支」已过期；`mergeCoplanar` 的准确形态是「**非零时**
 *                    返未实现」（默认关，且 XK R130 的既定立场是不合并共面面）
 *                    ⇒ 本层显式置 0 的性质由「因未实现而被迫关」改为「取用策略」。
 *                    **零行为变化**（三个选项的值一个未动），只改注释与依据。
 *      2026-10-20  rev4  W85：L4 几何准备层的**第三类浮点入参**（D-94）逐条
 *                    审计与补齐——① `XnPrep_CheckStock` 拒非有限毛坯尺寸 /
 *                    坐标系 / `opts->chordTol`；② `XnPrep_AskTol` 拒非有限
 *                    `opts->chordTol` / `opts->sewTol`；③ `XnGeomPrep_Build`
 *                    拒非有限 `opts->sewTol` / `opts->chordTol`。守卫**置于任
 *                    何落笔之前**（失败时出参逐字节未改写）、**置于诚实桩之
 *                    前**（与几何内核在否无关 ⇒ 出厂构型也受保护）、**只判
 *                    有限性**（不夹值、不换缺省 ⇒ 合法入参逐位不变，D-93）。
 *      2026-10-20  rev3  XK 接入阶段 2：几何依赖入口真实实现（毛坯快检 + 七阶段
 *                    流水线）；新增跨 TU 内部胶水 `XnGp*`；粗网格档位冻结为
 *                    「常量 + 输入的纯函数」；缝合失败如实上抛 `XN_PREP_UNSEWN`
 *                    （不放宽容差、不重试）
 *      2026-10-20  rev2  `XnPrep_AskTol` 接入几何内核（XK 接入阶段 1：外部引用
 *                    桥 + 有效容差）
 *      2026-10-19  rev1  初版（L4 几何准备 + L5 工艺建模实现组：默认值完整实现，
 *                    三个几何依赖入口按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"

#include "XN/GeomPrep/Prep.h"

#include <math.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Core/Mem.h"
#include "XK/Math/Tol.h"
#include "XK/Mesh/Mesh.h"
#include "XK/Model/Model.h"
#include "XK/Query/Query.h"
#include "XK/Repair/Repair.h"
#include "XK/Session/Delta.h"
#include "XK/Session/Partition.h"
#include "XK/Session/Session.h"
#include "XK/Topo/Body.h"
#endif

namespace {

// ── 几何准备默认参数族（《04 篇》§4.1 的分界角与面积阈）──────────────────
//
// 这些常量是**工程默认值**而非魔法数：底面/侧壁分界角取 15°、最小面面积取
// 0.5mm²，与《04 篇》§4.1 的分级识别算法一致。放在文件作用域是为了让
// 默认值有唯一出处——散落在多个函数里的同一常量迟早会漂移。
constexpr double kDefaultBaseAngleDeg = 15.0; ///< 底面/侧壁分界角（度）
constexpr double kDefaultMinFaceArea  = 0.5;  ///< 最小面面积（mm²）

// ⚠️ 以下六个常量**只在 `XN_HAVE_XK` 块内被使用**（余量核算与粗网格档位都在
//    XK 路径里）⇒ 必须与使用点**同块**，否则**未接 XK 的构型**下它们是未使用常量
//    ⇒ clang 的 `-Wunused-const-variable` 判红（**gcc 默认不报这个告警**
//    ⇒ **只有 clang 构型能发现**）。D-111 记录。
#ifdef XN_HAVE_XK
/// 引擎默认最小切深 A_p_min（mm；《04 篇》§2.2；与 `Defeature.cpp` 同值）。
constexpr double kDefaultApMin = 0.5;

// ── 粗网格档位（**冻结常量**；档位是「常量 + 输入包围盒」的纯函数）───────
//
// 依据与理由见文件头说明段。四个常量一经登记不得随实现"就近调整"——档位
// 变了，同一零件的体积粗估值就会变，直接破坏 P6 确定性。
constexpr double kMeshSegLen    = 10.0; ///< 段长目标（mm）：包围盒最长边每 10mm 一段
constexpr int32_t kMeshSegMin   = 4;    ///< 段数下限（最长边再短也不低于此）
constexpr int32_t kMeshSegMax   = 64;   ///< 段数上限（最长边再长也不高于此）
constexpr double kMeshChordDiv  = 4.0;  ///< 弦高公差 = 段长 / 4
constexpr double kMeshDegenerate = 1.0; ///< 退化包围盒（最长边 <= 0）的兜底尺度（mm）
#endif  // XN_HAVE_XK

// ── 诚实桩的**唯一**返回码（未接几何内核时"能力缺失"的标准表达）──────────
//
// 单独取名的理由：诚实桩在本层**只应有一个出处**，散落多处会让"哪些入口在
// 无几何时仍是桩"变得不可审计。本常量把该语义收在一处，各入口只写
// `return kHonestStub;`。
constexpr XnStatus kHonestStub = XN_NOT_IMPLEMENTED; ///< 诚实桩：几何内核缺席

}  // namespace

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水（**定义在 `Stock.cpp`**，本文件引用；**不进公共头**）
// ═══════════════════════════════════════════════════════════════════════════

/// 毛坯定义的**非有限浮点**判据（第三类浮点入参，D-94；rev4）。
///
/// @param[in] def 毛坯定义（可空）。
/// @return XnStatus 全部有限返回 `XN_OK`；非有限返回 `XN_BAD_PARAM`。
/// @note **定义在 `Stock.cpp`**（该 TU 已向上 include `XN/Setup/Setup.h` 取
///       `XnStock` 布局，见该文件缺口 ①）——**本 TU 看不到 `XnStock` 的字段**
///       （公共头只前置声明该类型）⇒ 布局相关的有限性判据必须落在那个 TU。
/// @note 与本文件里已有的内部胶水**同向**：定义在 `Stock.cpp`、被本文件引用；
///       **本声明在 XK 条件编译块之外** ⇒ 该胶水在**两种构型下都在**
///       （守卫的配置无关性依赖这一点）。
XnStatus XnGpCheckStockFinite(const XnStock* def);

#ifdef XN_HAVE_XK

// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h:130,135` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局
//    开 `-Wold-style-cast -Werror` ⇒ 在**非系统头**引入路径下展开这些宏会命中
//    该告警（CMake 对 imported target 的默认是**系统头**，故正式构建不报；
//    单文件校验用普通 `-I` 时会报）。诊断点在 **XK 的头里**，不在 XN 的代码
//    里，故此处**局部**抑制，只覆盖引用 XK 状态宏的区段（XN 侧的同类问题有
//    `XN_CAST` 助手，见 `XN/Core/Status.h`；XK 侧没有对应助手，本文件是消费方）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水（同层静态库内共享；**不进公共头**，公共 ABI 不变）
// ═══════════════════════════════════════════════════════════════════════════

/// XK 状态码 → XN 状态码（语义等价逐条映射）。
///
/// @param[in] st XK 侧状态码。
/// @return XNStatus 映射后的 XN 状态码；XK 侧无对等项时上抛 `XN_PREP_FAULT`。
/// @note XK 与 XN 是两套**独立编号空间**（段号 + 段内序号各自维护），故只能
///       按**语义等价**映射，不能按数值搬运。
/// @note `XK_NOT_IMPLEMENTED` → `XN_NOT_IMPLEMENTED`：两者语义一致（"该能力
///       未实现"），如实告诉调用方"这不是执行失败，是能力缺失"。
XnStatus XnGpMapStatus(XkStatus st)
{
    switch (st) {
        case XK_OK:              return XN_OK;
        case XK_BAD_PARAM:       return XN_BAD_PARAM;
        case XK_OOM:             return XN_OOM;
        case XK_STALE_HANDLE:    return XN_STALE_HANDLE;
        case XK_WRONG_PARTITION: return XN_WRONG_PARTITION;
        case XK_NOT_IMPLEMENTED: return kHonestStub;   // "XK 侧未实现" ⇒ "XN 侧未实现"（同一诚实桩码）
        case XK_OVERFLOW:        return XN_OVERFLOW;
        default:                 return XN_PREP_FAULT;
    }
}

/// 解析"当前线程绑定的分区"，并校验其分区号与调用方传入的一致。
///
/// @param[in]  part 请求的分区号（非负）。
/// @param[out] out  接收分区对象。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 分区号非法。
/// @retval XN_WRONG_PARTITION 线程未绑定分区，或绑定的不是同一分区。
/// @note 分区对象只能经**绑定关系**取：本引擎不设全局上下文注册表
///       （`XN/Core/Store.h` 的说明段），故"分区号 → 分区对象"这条路上唯一的
///       入口是 `XnThread_Current`。
XnStatus XnGpResolvePartition(int32_t part, XnPartition** out)
{
    if (out == nullptr || part < 0) {
        return XN_BAD_PARAM;
    }
    XnPartition* bound = nullptr;
    const XnStatus st = XnThread_Current(&bound);
    if (st != XN_OK) {
        return st;
    }
    if (bound == nullptr) {
        return XN_WRONG_PARTITION;              // 线程未绑定分区
    }
    int32_t id = 0;
    const XnStatus stId = XnThread_PartitionId(bound, &id);
    if (stId != XN_OK) {
        return stId;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;              // 传入的分区号与线程绑定的不是同一个
    }
    *out = bound;
    return XN_OK;
}

/// 解回外部几何引用并取出 XK 体句柄。
///
/// @param[in]  part 所属分区。
/// @param[in]  body 外部引用实体句柄（`XN_STORE_BODY` 槽位）。
/// @param[out] ref  接收引用载荷（供后续取容差）。
/// @param[out] out  接收 XK 体句柄。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 引用类别不是体/网格，或句柄不是引用实体。
/// @retval XN_STALE_HANDLE 句柄悬空（世代号失配）。
/// @retval XN_WRONG_PARTITION 句柄属其它分区。
/// @note 世代校验、分区校验、类别核对与载荷标记校验都在桥（`XN/Core/XRef.h`）
///       内完成；本函数只做"引用 → XK 实体"的类型收窄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out)
{
    if (part == nullptr || ref == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    ref->structSize  = static_cast<int32_t>(sizeof(XnXRef));
    ref->kind        = XN_XREF_NONE;
    ref->xkHandle    = 0u;
    ref->xkSession   = 0u;
    ref->xkPartition = 0u;
    const XnStatus st = XnBody_Resolve(part, body, ref);
    if (st != XN_OK) {
        return st;                              // XN_STALE_HANDLE / XN_WRONG_PARTITION / XN_BAD_PARAM
    }
    if (ref->kind != XN_XREF_BODY && ref->kind != XN_XREF_MESH) {
        return XN_BAD_PARAM;                    // 不是体/网格引用（不解读、不改写出参）
    }
    if (ref->xkHandle == 0u) {
        return XN_BAD_PARAM;                    // 空外部句柄
    }
    *out = static_cast<XkBody>(ref->xkHandle);
    return XN_OK;
}

/// 取引用的**完整容差族**（长度容差 + 角度容差；唯一来源：XK）。
///
/// @param[in]  ref 引用载荷。
/// @param[out] out 接收 XK 容差结构。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 引用未绑定外部会话/分区。
/// @note **容差只有一个来源**（《04 篇》§3.3）：取引用所属 XK 分区的生效容差
///       （分区精度自带"分区自有覆盖 + 会话级回退"）；引用未登记分区时取会话
///       容差。**XN 不自行计算容差**；也**不在分区查询失败时偷偷改用会话容差**
///       ——那会把"分区已销毁"这条真实故障掩盖成另一个数（AGENTS.md §3.3）。
XnStatus XnGpAskTol(const XnXRef* ref, XkTol* out)
{
    if (ref == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XkStatus st;
    if (ref->xkPartition != 0u) {
        int own = 0;
        st = XkPartition_AskPrecision(static_cast<XkPartition>(ref->xkPartition), out, &own);
    } else if (ref->xkSession != 0u) {
        st = XkSession_AskPrecision(static_cast<XkSession>(ref->xkSession), out);
    } else {
        return XN_BAD_PARAM;                    // 引用未绑定外部会话/分区 ⇒ 无从取容差
    }
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    return XN_OK;
}

/// 取引用的生效容差（**唯一来源：XK 的有效容差**）。
///
/// @param[in]  ref 引用载荷。
/// @param[out] out 接收有效容差（mm）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 引用未绑定外部会话/分区。
/// @note 生效容差 = `XkTol_Effective`（取 max(global, local)，fuzzy 再乘倍率）。
/// @note 取不到时**如实上抛**，不用默认值顶替（AGENTS.md §3.3）。
XnStatus XnGpTolEff(const XnXRef* ref, double* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XkTol tol = XkTol_Default();
    const XnStatus st = XnGpAskTol(ref, &tol);
    if (st != XN_OK) {
        return st;
    }
    const double tolEff = XkTol_Effective(&tol);
    if (!(tolEff > 0.0)) {
        return XN_PREP_FAULT;                   // 容差非法（<= 0 或 NaN）
    }
    *out = tolEff;
    return XN_OK;
}

/// 取粗网格档位（由**给定的最长边尺度**定档；纯函数）。
///
/// @param[in]  longest 尺度（mm；<= 0 ⇒ 取退化兜底值）。
/// @param[out] out     接收离散参数（已填 `structSize`）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note 段数 `seg = clamp(ceil(L / kMeshSegLen), kMeshSegMin, kMeshSegMax)`；
///       段长 `edgeLen = L / seg`；弦高公差 `chordTol = edgeLen / kMeshChordDiv`。
///       全部由**冻结常量**决定，**只**经 `longest` 依赖输入 ⇒ 同一输入两次
///       调用必得同一组参数（P6 确定性）。
XnStatus XnGpTessParamsByExtent(double longest, XkTessParams* out);

/// 取粗网格档位（**冻结常量 + 输入包围盒的纯函数**）。
///
/// @param[in]  body 目标体。
/// @param[out] out  接收离散参数（已填 `structSize`）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_PREP_FAULT 包围盒查询失败。
/// @note 档位规则见文件头说明段：段数由包围盒最长边决定并夹在
///       `[kMeshSegMin, kMeshSegMax]`；段长与弦高公差随之确定。**同一输入两次
///       调用必得同一组参数**（P6 确定性）。
/// @note `angTol` 取 XK 的默认离散参数（本函数不覆写）——角度容差与长度容差
///       **分开**（《04 篇》§3.3），本层不自行合成。
XnStatus XnGpTessParams(XkBody body, XkTessParams* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    XkBBox bb;
    bb.valid = 0;
    const XkStatus stBb = XkBody_BBox(body, &bb);
    if (stBb != XK_OK) {
        return XnGpMapStatus(stBb);
    }
    if (bb.valid == 0) {
        return XN_PREP_FAULT;                   // 包围盒无效：档位无从确定
    }
    const double dx = bb.max.x - bb.min.x;
    const double dy = bb.max.y - bb.min.y;
    const double dz = bb.max.z - bb.min.z;
    double longest = dx;
    if (dy > longest) {
        longest = dy;
    }
    if (dz > longest) {
        longest = dz;
    }
    return XnGpTessParamsByExtent(longest, out);
}

/// 取粗网格档位（由**给定的最长边尺度**定档；纯函数）。
///
/// @param[in]  longest 尺度（mm；<= 0 ⇒ 取退化兜底值）。
/// @param[out] out     接收离散参数（已填 `structSize`）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note 段数 `seg = clamp(ceil(L / kMeshSegLen), kMeshSegMin, kMeshSegMax)`；
///       段长 `edgeLen = L / seg`；弦高公差 `chordTol = edgeLen / kMeshChordDiv`。
///       全部由**冻结常量**决定，**只**经 `longest` 依赖输入 ⇒ 同一输入两次
///       调用必得同一组参数（P6 确定性）。
XnStatus XnGpTessParamsByExtent(double longest, XkTessParams* out)
{
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!(longest > 0.0)) {
        longest = kMeshDegenerate;              // 退化体（点/线/零尺寸）⇒ 兜底尺度
    }
    // 段数：ceil(L / 段长目标)，再夹到 [下限, 上限]（纯整数算术，无浮点就近取整）
    double segF = ceil(longest / kMeshSegLen);
    if (!(segF >= static_cast<double>(kMeshSegMin))) {
        segF = static_cast<double>(kMeshSegMin);   // NaN 兜底
    }
    if (segF > static_cast<double>(kMeshSegMax)) {
        segF = static_cast<double>(kMeshSegMax);
    }
    const int32_t seg = static_cast<int32_t>(segF);
    const double edgeLen = longest / static_cast<double>(seg);

    XkTessParams params;
    const XkStatus stDef = XkMesh_AskDefaultParams(&params);
    if (stDef != XK_OK) {
        return XnGpMapStatus(stDef);
    }
    params.chordTol    = edgeLen / kMeshChordDiv;
    params.edgeLen     = edgeLen;
    params.minEdgeLen  = 0.0;                  // <=0 = 不限（抑制退化小三角交给内核）
    params.maxTris     = 0;                    // <=0 = 不限（配额闸门在 XN 侧另行校验）
    params.withNormals = 0;
    params.withUVs     = 0;
    params.withFaceIds = 0;
    *out = params;
    return XN_OK;
}

/// 取粗网格统计量（面积 / 有向体积 / 三角数 / 顶点数）。
///
/// @param[in]  body   目标体。
/// @param[in]  params 离散参数（XnGpTessParams 产出）。
/// @param[out] area   接收表面积（mm²）。
/// @param[out] volume 接收有向体积（mm³；闭合网格上为正）。
/// @param[out] nTri   接收三角面数。
/// @param[out] nVert  接收顶点数。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note **XK 侧 `XkMesh_AskStats` 是未实现的幽灵 API**（`Mesh/Mesh.h` 有声明、
///       仓内无实现，链接期即报未定义符号）⇒ 本层**自行**从 `XkTriMesh`
///       （公开结构：顶点 + 三角索引）统计——既不依赖不存在的符号，也不臆造
///       数值（AGENTS.md §3.4）。
/// @note 体积按**有向**公式 `V = Σ v0·(v1 × v2) / 6` 累加（XK 的三角绕向即外法向，
///       故闭合网格上为正）；网格**非闭合**时该值没有几何意义——快检的体积比
///       本就声明为**粗估**（`XnPrepStockCheck.volRatio`），按上界近似使用。
XnStatus XnGpCoarseStats(XkBody body, const XkTessParams* params,
                         double* area, double* volume, int32_t* nTri, int32_t* nVert)
{
    if (area == nullptr || volume == nullptr || nTri == nullptr || nVert == nullptr) {
        return XN_BAD_PARAM;
    }
    XkArena* arena = nullptr;
    XkStatus st = XkArena_Create(0u, &arena);  // 0 = 不限（闸门在 XN 侧配额）
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    XkTriMesh mesh;
    mesh.verts    = nullptr;
    mesh.nV       = 0;
    mesh.tris     = nullptr;
    mesh.nT       = 0;
    mesh.normals  = nullptr;
    mesh.uvs      = nullptr;
    mesh.faceIds  = nullptr;
    mesh.capV     = 0;
    mesh.capT     = 0;
    st = XkMesh_Tessellate(body, params, arena, &mesh);
    if (st == XK_OK) {
        double sumArea = 0.0;
        double sumVol = 0.0;
        for (int32_t t = 0; t < mesh.nT; ++t) {
            const int32_t i0 = mesh.tris[3 * t + 0];
            const int32_t i1 = mesh.tris[3 * t + 1];
            const int32_t i2 = mesh.tris[3 * t + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                i0 >= mesh.nV || i1 >= mesh.nV || i2 >= mesh.nV) {
                continue;                       // 越界索引：跳过（不猜）
            }
            const XkVec3 a = mesh.verts[i0];
            const XkVec3 b = mesh.verts[i1];
            const XkVec3 c = mesh.verts[i2];
            const double e1x = b.x - a.x;
            const double e1y = b.y - a.y;
            const double e1z = b.z - a.z;
            const double e2x = c.x - a.x;
            const double e2y = c.y - a.y;
            const double e2z = c.z - a.z;
            const double cx = e1y * e2z - e1z * e2y;
            const double cy = e1z * e2x - e1x * e2z;
            const double cz = e1x * e2y - e1y * e2x;
            sumArea += 0.5 * sqrt(cx * cx + cy * cy + cz * cz);
            // 有向体积：v0 · (v1 × v2) / 6
            sumVol += (a.x * (b.y * c.z - b.z * c.y) +
                       a.y * (b.z * c.x - b.x * c.z) +
                       a.z * (b.x * c.y - b.y * c.x)) / 6.0;
        }
        *area = sumArea;
        *volume = sumVol;
        *nTri = mesh.nT;
        *nVert = mesh.nV;
    }
    XkArena_Destroy(arena);                    // 网格是 Arena 借用视图 ⇒ 用完即释放
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    return XN_OK;
}

/// 取体的面清单（两段式：先数后取）。
///
/// @param[in]  body  目标体。
/// @param[out] faces 接收面句柄（可空 = 仅回写数量）。
/// @param[in]  cap   `faces` 容量（元素数）。
/// @param[out] n     接收面数（容量不足时为**需求数**）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_OVERFLOW 容量不足（`*n` 写需求数）。
/// @note **顺序即契约**：按体内部槽位升序返回，同一输入两次必得同一面序
///       （P6 确定性）。
XnStatus XnGpFaceList(XkBody body, XkFace* faces, int32_t cap, int32_t* n)
{
    if (n == nullptr) {
        return XN_BAD_PARAM;
    }
    const XkStatus st = XkBody_Collect(body, XK_CLASS_FACE, faces, cap, n);
    if (st == XK_OK) {
        return XN_OK;
    }
    if (st == XK_OVERFLOW) {
        return XN_OVERFLOW;
    }
    return XnGpMapStatus(st);
}

// ── XK 会话 / 分区的**分区绑定载荷**（落在 XN 分区实体表里）────────────────
//
// **为什么要有绑定**：XK 的拓扑实体表是**进程级单例**（`XK/src/Topo/Store/
// Store.cpp:343-357` 的 `XkStore_Alloc` 恒把句柄分区号写成 0），故 XK 实体
// **不**按分区存储；XK 的 `XkPartition` 是**逻辑**分区（精度 / 配额 / SMP /
// 归档作用域）。而 XN 的 `XnPartition` 是**物理**分区（线程锁域 + 实体表）。
// 两套分区模型不同 ⇒ 必须有一张映射，否则 XN 造出的几何无处安放其容差归属。
//
// **落位**：XN 分区的实体表（`XnStore_Create` + 载荷自带魔数区分）——这是本层
// 既有的"同类槽位 + 魔数区分"做法（`GeomSet.cpp` 缺口 ①、`Tool.cpp` 的"刀具与
// 刀具库同槽位"先例）。实体表是**显式创建的对象**持有状态，不引入静态全局
// 可变状态（17 篇 §4）。
//
// **契约缺口（待裁）**：`XnStoreClass` 没有"几何内核绑定"一类，绑定实体借用
// `XN_STORE_BODY` 槽位（魔数区分，桥的解回会因魔数不符而拒绝，不会被误当
// 成体引用）。是否给实体表追加一类，须走 api-review。

/// 绑定载荷的魔数（"XN_BIND"；与桥载荷的 `kXRefMagic` 互不撞值）。
constexpr uint32_t kGpBindMagic = 0x584E424Du;

/// XK 会话/分区绑定载荷。
typedef struct XnGpBindPayload {
    uint32_t magic;       ///< 载荷魔数（`kGpBindMagic`）
    uint32_t session;     ///< XK 会话号（0 = 未绑定）
    uint32_t partition;   ///< XK 逻辑分区号（0 = 未绑定）
    uint32_t reserved0;   ///< 显式填充（保持 8 字节对齐；ABI 保留位）
} XnGpBindPayload;

/// 取得（或首次建立）本 XN 分区对应的 XK 会话与逻辑分区。
///
/// @param[in]  part    所属 XN 分区。
/// @param[in]  arena   Arena（枚举用的临时缓冲；可空 = 自建临时 Arena）。
/// @param[out] session 接收 XK 会话号。
/// @param[out] xkPart  接收 XK 逻辑分区号。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_OOM Arena 配额不足。
/// @retval XN_PREP_FAULT XK 会话/分区建立失败。
/// @note 首次调用时建会话 + 建逻辑分区并把绑定登记进分区实体表；此后复用。
/// @note 绑定实体借用 `XN_STORE_BODY` 槽位（魔数区分），见上方缺口登记。
XnStatus XnGpBinding(XnPartition* part, XnArena* arena, XkSession* session,
                     XkPartition* xkPart)
{
    if (part == nullptr || session == nullptr || xkPart == nullptr) {
        return XN_BAD_PARAM;
    }
    // ① 先查已有绑定：枚举本分区的 BODY 类槽位，逐个看载荷魔数
    int32_t nEntity = 0;
    XnStatus st = XnStore_Count(part, XN_STORE_BODY, &nEntity);
    if (st != XN_OK) {
        return st;
    }
    XnArena* scan = arena;
    XnArena* owned = nullptr;
    if (scan == nullptr) {
        st = XnArena_Create(&owned, nullptr);
        if (st != XN_OK) {
            return st;
        }
        scan = owned;
    }
    if (nEntity > 0) {
        XnHandle* handles = nullptr;
        st = XN_ARENA_NEW(scan, XnHandle, nEntity, &handles);
        if (st == XN_OK) {
            int32_t nFound = 0;
            st = XnStore_Enumerate(part, XN_STORE_BODY, handles, nEntity, &nFound);
            for (int32_t i = 0; i < nFound; ++i) {
                void* raw = nullptr;
                if (XnStore_Lookup(part, handles[i], &raw) != XN_OK) {
                    continue;
                }
                const XnGpBindPayload* bind = static_cast<const XnGpBindPayload*>(raw);
                if (bind->magic != kGpBindMagic) {
                    continue;                   // 是体引用实体，不是绑定
                }
                *session = static_cast<XkSession>(bind->session);
                *xkPart = static_cast<XkPartition>(bind->partition);
                if (owned != nullptr) {
                    XnArena_Destroy(owned);
                }
                return XN_OK;
            }
        }
    }
    if (owned != nullptr) {
        XnArena_Destroy(owned);
    }
    if (st != XN_OK && st != XN_OVERFLOW) {
        return st;
    }
    // ② 没有绑定 ⇒ 建立会话 + 逻辑分区，并登记绑定
    XkSession sess = 0u;
    st = XkSession_Start(nullptr, &sess);
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    XkPartition xp = 0u;
    st = XkPartition_Create(sess, &xp);
    if (st != XK_OK) {
        (void)XkSession_Stop(sess);
        return XnGpMapStatus(st);
    }
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(part, XN_STORE_BODY,
                        static_cast<int64_t>(sizeof(XnGpBindPayload)), &h);
    if (st != XN_OK) {
        return st;                             // 配额不足 ⇒ XN_OOM
    }
    void* raw = nullptr;
    st = XnStore_Lookup(part, h, &raw);
    if (st != XN_OK) {
        return st;
    }
    XnGpBindPayload* bind = static_cast<XnGpBindPayload*>(raw);
    bind->magic     = kGpBindMagic;
    bind->session   = static_cast<uint32_t>(sess);
    bind->partition = static_cast<uint32_t>(xp);
    bind->reserved0 = 0u;
    *session = sess;
    *xkPart = xp;
    return XN_OK;
}

/// 统计"到毛坯包围盒边界的距离不足 `apMin`"的面数（**逐面**判定）。
///
/// @param[in]  body      目标体（零件）。
/// @param[in]  stockBox  毛坯包围盒。
/// @param[in]  apMin     最小切深 A_p_min（mm）。
/// @param[out] nFace     接收体的面总数。
/// @param[out] nUnlayer  接收余量不足的面数。
/// @return XnStatus 成功返回 `XN_OK`。
/// @note 判据：某面**存在顶点**到毛坯包围盒**边界**的距离 < `apMin` ⇒ 该面
///       不可分层。距离取"点到包围盒各轴边界距离的最小值"（点在盒内时即为
///       到最近侧面的距离；在盒外记 0）。
/// @note 顶点与三角形→源面标识取自**冻结档位**的粗网格，故判定结果与体面
///       清单**逐面**对应；同一输入两次跑必得同一计数（P6）。
XnStatus XnGpCountUnlayerable(XkBody body, const XkBBox* stockBox, double apMin,
                              int32_t* nFace, int32_t* nUnlayer)
{
    if (stockBox == nullptr || nFace == nullptr || nUnlayer == nullptr) {
        return XN_BAD_PARAM;
    }
    int32_t nFaceTotal = 0;
    XnStatus st = XnGpFaceList(body, nullptr, 0, &nFaceTotal);
    if (st != XN_OK) {
        return st;
    }
    *nFace = nFaceTotal;
    *nUnlayer = 0;
    if (nFaceTotal <= 0) {
        return XN_OK;
    }
    XkTessParams params;
    st = XnGpTessParams(body, &params);
    if (st != XN_OK) {
        return st;
    }
    params.withFaceIds = 1;                    // 回链三角形→源面
    XkArena* arena = nullptr;
    st = XkArena_Create(0u, &arena);
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    XkTriMesh mesh;
    mesh.verts    = nullptr;
    mesh.nV       = 0;
    mesh.tris     = nullptr;
    mesh.nT       = 0;
    mesh.normals  = nullptr;
    mesh.uvs      = nullptr;
    mesh.faceIds  = nullptr;
    mesh.capV     = 0;
    mesh.capT     = 0;
    st = XkMesh_Tessellate(body, &params, arena, &mesh);
    if (st == XK_OK && mesh.faceIds == nullptr) {
        st = XK_NOT_IMPLEMENTED;               // 内核未回链面标识 ⇒ 判据不可得
    }
    unsigned char* hit = nullptr;
    if (st == XK_OK) {
        void* raw = nullptr;
        st = XkArena_Alloc(arena, static_cast<size_t>(nFaceTotal), &raw);
        if (st == XK_OK) {
            hit = static_cast<unsigned char*>(raw);
            for (int32_t i = 0; i < nFaceTotal; ++i) {
                hit[i] = 0u;
            }
            for (int32_t t = 0; t < mesh.nT; ++t) {
                const int32_t fid = mesh.faceIds[t];
                if (fid < 0 || fid >= nFaceTotal) {
                    continue;                   // 越界标识：跳过（不猜）
                }
                if (hit[fid] != 0u) {
                    continue;                   // 该面已判定为余量不足
                }
                for (int32_t k = 0; k < 3; ++k) {
                    const int32_t vi = mesh.tris[3 * t + k];
                    if (vi < 0 || vi >= mesh.nV) {
                        continue;
                    }
                    const XkVec3 p = mesh.verts[vi];
                    // 到毛坯包围盒边界的距离（盒外记 0）
                    double d = 0.0;
                    bool inside = true;
                    const double px[3] = {p.x, p.y, p.z};
                    const double bmin[3] = {stockBox->min.x, stockBox->min.y,
                                            stockBox->min.z};
                    const double bmax[3] = {stockBox->max.x, stockBox->max.y,
                                            stockBox->max.z};
                    for (int32_t a = 0; a < 3; ++a) {
                        const double lo = px[a] - bmin[a];
                        const double hi = bmax[a] - px[a];
                        const double da = (lo < hi) ? lo : hi;
                        if (da <= 0.0) {
                            inside = false;
                            break;
                        }
                        d = (a == 0) ? da : ((da < d) ? da : d);
                    }
                    if (!inside || d < apMin) {
                        hit[fid] = 1u;
                        break;
                    }
                }
            }
            for (int32_t i = 0; i < nFaceTotal; ++i) {
                if (hit[i] != 0u) {
                    ++(*nUnlayer);
                }
            }
        }
    }
    XkArena_Destroy(arena);
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    return XN_OK;
}

/// 逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
///
/// @note 面积来自 **XK 单面离散**的三角面积和；外法向取**面积加权**的三角
///       法向平均（XK 的三角绕向即外法向，见
///       `XK/include/XK/Mesh/MeshData.h:57`）；质心为面积加权质心；自身尺度为
///       该面顶点包围盒的逐轴尺寸。退化面（法向模长近零）法向记全零，由
///       调用方按"不可分类"处理。
typedef struct XnGpFaceMetric {
    double area;       ///< 面积（mm²）
    double normal[3];  ///< 外法向（单位向量；退化面为全零）
    double center[3];  ///< 面积加权质心（零件系 mm）
    double extent[3];  ///< 该面自身包围盒的逐轴尺寸（mm）
} XnGpFaceMetric;

/// 取逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
///
/// @param[in]  params 离散参数（冻结档位；用于首次粗离散）。
/// @param[in]  faces  面清单（长度 `nFace`）。
/// @param[in]  nFace  面数。
/// @param[out] out   接收逐面度量（长度 `nFace`）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_PREP_FAULT 某个面离散失败（如实上抛，不以零面积顶替）。
/// @note **两遍离散**：先用体级档位粗离散，取该面自身的尺度，再按**面级**
///       档位重离散——面级档位仍由冻结常量 + 该面尺度决定 ⇒ 纯函数（P6）。
XnStatus XnGpFaceMetrics(const XkTessParams* params,
                         const XkFace* faces, int32_t nFace,
                         XnGpFaceMetric* out)
{
    if (faces == nullptr || out == nullptr || nFace < 0) {
        return XN_BAD_PARAM;
    }
    XkArena* arena = nullptr;
    XkStatus st = XkArena_Create(0u, &arena);
    if (st != XK_OK) {
        return XnGpMapStatus(st);
    }
    for (int32_t i = 0; i < nFace; ++i) {
        XkTriMesh mesh;
        mesh.verts    = nullptr;
        mesh.nV       = 0;
        mesh.tris     = nullptr;
        mesh.nT       = 0;
        mesh.normals  = nullptr;
        mesh.uvs      = nullptr;
        mesh.faceIds  = nullptr;
        mesh.capV     = 0;
        mesh.capT     = 0;
        st = XkMesh_TessellateFace(faces[i], params, arena, &mesh);
        if (st != XK_OK) {
            XkArena_Destroy(arena);
            return XnGpMapStatus(st);
        }
        // ① 该面自身的尺度（顶点包围盒最长边）⇒ 面级档位
        double lo[3] = {0.0, 0.0, 0.0};
        double hi[3] = {0.0, 0.0, 0.0};
        bool first = true;
        for (int32_t v = 0; v < mesh.nV; ++v) {
            const double px[3] = {mesh.verts[v].x, mesh.verts[v].y, mesh.verts[v].z};
            for (int32_t a = 0; a < 3; ++a) {
                if (first) {
                    lo[a] = px[a];
                    hi[a] = px[a];
                } else {
                    if (px[a] < lo[a]) {
                        lo[a] = px[a];
                    }
                    if (px[a] > hi[a]) {
                        hi[a] = px[a];
                    }
                }
            }
            first = false;
        }
        double longest = 0.0;
        for (int32_t a = 0; a < 3; ++a) {
            const double d = hi[a] - lo[a];
            if (d > longest) {
                longest = d;
            }
        }
        XkTessParams faceParams;
        st = XnGpTessParamsByExtent(longest, &faceParams);
        if (st != XN_OK) {
            XkArena_Destroy(arena);
            return st;
        }
        // ② 面级档位与体级不同 ⇒ 重离散（面级更细，量测更准）
        if (faceParams.edgeLen < params->edgeLen) {
            XkArena_Reset(arena);
            XkTriMesh fine;
            fine.verts    = nullptr;
            fine.nV       = 0;
            fine.tris     = nullptr;
            fine.nT       = 0;
            fine.normals  = nullptr;
            fine.uvs      = nullptr;
            fine.faceIds  = nullptr;
            fine.capV     = 0;
            fine.capT     = 0;
            st = XkMesh_TessellateFace(faces[i], &faceParams, arena, &fine);
            if (st != XK_OK) {
                XkArena_Destroy(arena);
                return XnGpMapStatus(st);
            }
            mesh = fine;
        }
        // ③ 面积与面积加权法向（并累计面积加权质心）
        double accX = 0.0;
        double accY = 0.0;
        double accZ = 0.0;
        double sum = 0.0;
        double cenX = 0.0;
        double cenY = 0.0;
        double cenZ = 0.0;
        for (int32_t t = 0; t < mesh.nT; ++t) {
            const int32_t i0 = mesh.tris[3 * t + 0];
            const int32_t i1 = mesh.tris[3 * t + 1];
            const int32_t i2 = mesh.tris[3 * t + 2];
            if (i0 < 0 || i1 < 0 || i2 < 0 ||
                i0 >= mesh.nV || i1 >= mesh.nV || i2 >= mesh.nV) {
                continue;
            }
            const XkVec3 a = mesh.verts[i0];
            const XkVec3 b = mesh.verts[i1];
            const XkVec3 c = mesh.verts[i2];
            const double e1x = b.x - a.x;
            const double e1y = b.y - a.y;
            const double e1z = b.z - a.z;
            const double e2x = c.x - a.x;
            const double e2y = c.y - a.y;
            const double e2z = c.z - a.z;
            const double cx = e1y * e2z - e1z * e2y;
            const double cy = e1z * e2x - e1x * e2z;
            const double cz = e1x * e2y - e1y * e2x;
            const double mag = sqrt(cx * cx + cy * cy + cz * cz);
            const double triArea = 0.5 * mag;
            sum += triArea;
            accX += cx;
            accY += cy;
            accZ += cz;
            // 面积加权质心：三角形重心 × 面积
            const double gx = (a.x + b.x + c.x) / 3.0;
            const double gy = (a.y + b.y + c.y) / 3.0;
            const double gz = (a.z + b.z + c.z) / 3.0;
            cenX += triArea * gx;
            cenY += triArea * gy;
            cenZ += triArea * gz;
        }
        const double len = sqrt(accX * accX + accY * accY + accZ * accZ);
        if (len > 0.0) {
            out[i].normal[0] = accX / len;
            out[i].normal[1] = accY / len;
            out[i].normal[2] = accZ / len;
        } else {
            // 退化面（法向模长近零）：法向记全零，由调用方按"不可分类"处理
            out[i].normal[0] = 0.0;
            out[i].normal[1] = 0.0;
            out[i].normal[2] = 0.0;
        }
        out[i].area = sum;
        if (sum > 0.0) {
            out[i].center[0] = cenX / sum;
            out[i].center[1] = cenY / sum;
            out[i].center[2] = cenZ / sum;
        } else {
            out[i].center[0] = 0.0;
            out[i].center[1] = 0.0;
            out[i].center[2] = 0.0;
        }
        out[i].extent[0] = hi[0] - lo[0];
        out[i].extent[1] = hi[1] - lo[1];
        out[i].extent[2] = hi[2] - lo[2];
        XkArena_Reset(arena);
    }
    XkArena_Destroy(arena);
    return XN_OK;
}

/// 构造毛坯体（**不登记为 XN 实体**；盒/棒走解析体，实体/网格走解引用）。
/// @param[in]  part  所属 XN 分区（解引用实体/网格毛坯时需要）。
/// @param[in]  def   毛坯定义。
/// @param[out] out   接收 XK 体句柄。
/// @param[out] owned 接收"该体是否由本函数新建"（新建者由调用方释放）。
/// @return XnStatus 成功返回 `XN_OK`。
/// @retval XN_BAD_PARAM 毛坯定义不自洽。
/// @note **定义在 `Stock.cpp`**（该 TU 已向上 include `XN/Setup/Setup.h` 取
///       `XnStock` 布局，见该文件缺口 ①）；本层公共头只前置声明该类型。
/// @note 盒/棒走**解析体**（`XkModel_MakeBox` / `XkModel_MakeCylinder`）而非
///       网格化：残料模型与 L9 仿真都直接消费体，做成解析体可省掉一次
///       "网格近似 → 体积误差"传导。
XnStatus XnGpMakeStockBody(XnPartition* part, const XnStock* def, XkBody* out,
                           bool* owned);

// ⚠️ `#pragma GCC diagnostic pop` 必须与 177 行的 `push` **在同一预处理分支内**
//    （push 在 `#ifdef XN_HAVE_XK` 块**内**）。若把 pop 放在块**外**，
//    则**未接 XK 的构型**下"push 被编译掉、pop 还在"
//    ⇒ clang 报 `pragma diagnostic pop could not pop, no matching push`
//    ⇒ **只有 clang 构型能发现**（gcc 容忍）。D-111 记录。
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

#endif  // XN_HAVE_XK

/// 写一条阶段结果（**经类型可辨的指针访问**）。
///
/// @note 为什么不用 `(&rep->stage[i])->field` 直写：数组下标会打断成员访问链，
///       使"归属推不出"的访问被按**名字级**判定——那会让本层对 `stage` 字段的
///       合法读写，被误算成**别的结构体**的同名字段也被读过（死选项门禁的
///       归属判据）。经 `XnPrepStageStat*` 访问时归属明确（`XnPrepStageStat`），
///       判定准确。
///
/// @param[in,out] rep    报告。
/// @param[in]     idx    阶段下标（0..7）。
/// @param[in]     stage  阶段。
/// @param[in]     status 该阶段返回码。
/// @param[in]     nElem  该阶段产出元素数。
/// @param[in]     tolEff 该阶段生效的有效容差（mm）。
void sSetStage(XnPrepStageStat* s, XnPrepStage stage,
               XnStatus status, int32_t nElem, double tolEff)
{
    s->stage  = stage;
    s->status = status;
    s->nElem  = nElem;
    s->pad0   = 0;
    s->tolEff = tolEff;
}
// ── 取几何准备选项的默认值 ───────────────────────────────────────────────
//
// 纯值函数：不触碰实体表、不依赖几何内核，故在无 XK 构型下**完全可用**。
XnStatus XnPrep_AskDefaults(XnPrepOpts* opts)
{
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize   = static_cast<int32_t>(sizeof(XnPrepOpts));
    opts->doCheckStock = 1;                    // 毛坯快检默认开（毫秒级拦截）
    opts->doMerge      = 1;                    // 同族面合并默认开
    opts->doDefeature  = 1;                    // 不可达报告默认开
    opts->doTessellate = 0;                    // 离散默认关（只服务 L9 与快检）
    opts->keepLog      = 0;                    // 逐阶段日志默认关
    opts->sewTol       = 0.0;                  // <= 0 = 取 XK 有效容差
    opts->mergeTol     = 0.0;                  // <= 0 = 取 sewTol
    opts->baseAngleDeg = kDefaultBaseAngleDeg;
    opts->minFaceArea  = kDefaultMinFaceArea;
    opts->chordTol     = 0.0;                  // <= 0 = 按 tCam 继承
    opts->arena        = nullptr;              // 空 = 分区默认 Arena
    return XN_OK;
}

// ── 查询本体的生效容差族 ─────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：有效容差来自 XK，本层只消费不计算
// （《04 篇》§3.3）。没有 XK 的有效容差算子 ⇒ 本入口无法给出 `tolEff`，故
// 返回 `XN_NOT_IMPLEMENTED`（MILD 级）——**不**用臆造的容差填出参。
// **链接几何内核后**：走 `XnBody_Resolve` 解回外部引用 → 向 XK 取生效容差
// → 合成 `tCam = max(tolEff, tChord, tSurface)`；壁厚下限的校验因缺最小壁厚
// （几何量）在本阶段不触发（见文件头说明段的契约缺口登记）。
//
// **失败路径不改写调用方出参**（AGENTS.md §3.3）：除成功外，`*out` 的任何
// 字段都不被改写。
XnStatus XnPrep_AskTol(int32_t part, XnHandle body, const XnPrepOpts* opts,
                       XnPrepTol* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnPrepTol))) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;                    // 分区号非负（Thread.h）
    }
    // 选项浮点的**非有限**拒绝（第三类浮点入参，D-94；rev4）：本入口读
    // `opts->chordTol` 与 `opts->sewTol` 两个分量，二者都以「`<= 0` 取默认」
    // 的**隐式换值**语义消费 ⇒ `NaN` 被**静默换成缺省** ⇒ 违反 AGENTS.md
    // §3.3「不自动修正」。**置于任何落笔之前** ⇒ 失败时 `*out` 逐字节未改
    // 写；**置于诚实桩之前** ⇒ 与几何内核在否**无关**。
    // `opts->mergeTol` / `baseAngleDeg` / `minFaceArea` 本入口**不读** ⇒ 不判
    // （D-94 的 `NA` 口径，不做过度校验）。
    if (opts != nullptr &&
        (!isfinite(opts->chordTol) || !isfinite(opts->sewTol))) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)body;                                 // 未接几何内核：容差无从取起
    (void)opts;
    return kHonestStub;                         // 缺 XK 有效容差算子
#else
    // ① 解析分区：分区对象只能经线程绑定关系取（不设全局上下文注册表）
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;                              // XN_WRONG_PARTITION 等
    }

    // ② 解回外部引用：世代校验、分区校验、类别核对都在桥内完成
    XnXRef ref;
    XkBody xkBody = 0u;
    st = XnGpResolveBody(partObj, body, &ref, &xkBody);
    if (st != XN_OK) {
        return st;                              // XN_STALE_HANDLE / XN_WRONG_PARTITION / XN_BAD_PARAM
    }

    // ③ 向 XK 取生效容差（**唯一来源**；XN 不自行计算）
    double tolEff = 0.0;
    st = XnGpTolEff(&ref, &tolEff);
    if (st != XN_OK) {
        return st;                              // 如实上抛（不降级、不重试）
    }

    // ④ 合成容差族：tCam = max(tolEff, tChord, tSurface)
    //    `tChord` 未单独指定（<= 0）时按 `tCam` 继承（`XnPrepOpts.chordTol` 契约）。
    const double tSurface = 0.0;                // 本层无来源（见文件头契约缺口登记）
    const double chordTol  = (opts != nullptr) ? opts->chordTol : 0.0;
    double tChord = (chordTol > 0.0) ? chordTol : 0.0;
    double tCam = tolEff;
    if (tChord > tCam) {
        tCam = tChord;
    }
    if (tSurface > tCam) {
        tCam = tSurface;
    }
    if (tChord <= 0.0) {
        tChord = tCam;                          // 未单独指定 ⇒ 按 tCam 继承
    }

    // ⑤ 缝合容差下限校验：下限 = 零件最小壁厚 × 1e-3（《04 篇》§3.3）
    //    最小壁厚是几何量 ⇒ 本阶段取不到（记 0 ⇒ 校验恒不触发，**不臆造**）。
    const double minWallTol = 0.0;
    const double sewTol = (opts != nullptr && opts->sewTol > 0.0) ? opts->sewTol : tolEff;
    if (minWallTol > 0.0 && sewTol < minWallTol) {
        return XN_PREP_FAULT;                   // 缝合容差低于最小壁厚下限
    }

    out->tolEff     = tolEff;
    out->tChord     = tChord;
    out->tSurface   = tSurface;
    out->tCam       = tCam;
    out->minWallTol = minWallTol;
    return XN_OK;
#endif
}

// ── 毛坯干涉快检（流水线的 CHECK_STOCK 阶段独立出口）──────────────────────
//
// **降级点（未链接几何内核时）**：快检的**零件侧**输入（零件包围盒、零件到
// 毛坯边界的最小距离、零件体积粗估）全部需要 XK 的面遍历与网格化 ⇒ 整体降级。
// **链接几何内核后**：三步上界近似（包围盒比对 / 余量下界 / 体积粗估）全部
// 真实执行——包围盒取 `XkBody_BBox`，余量下界取 XK 的距离算子，体积粗估取
// **冻结档位**的粗网格统计。越界即 `XN_PREP_FAULT`；余量不足与体积比 > 0.98
// 走**告警**（写入快检结果）而不失败。
//
// **失败路径不改写调用方出参**（AGENTS.md §3.3）：除成功外，`*out` 的任何
// 字段都不被改写。
XnStatus XnPrep_CheckStock(int32_t part, XnHandle partBody, const XnStock* stock,
                           const XnPrepOpts* opts, XnPrepStockCheck* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnPrepStockCheck))) {
        return XN_BAD_PARAM;
    }
    if (part < 0 || stock == nullptr) {
        return XN_BAD_PARAM;
    }
    // 毛坯与选项的**非有限**拒绝（第三类浮点入参，D-94；rev4）：
    //   ① `stock->size.*` / `stock->frame.*`：**本 TU 看不到 `XnStock` 的字段**
    //      （公共头只前置声明该类型；向上 include `XN/Setup/Setup.h` 的例外点
    //      **只在 `Stock.cpp`**）⇒ 布局相关的有限性判据落在**本文件的内部
    //      胶水**（定义在 `Stock.cpp`）⇒ 本入口经它拒绝。
    //      危害：`+Inf` 尺寸 ⇒ 无限大的毛坯入库 ⇒ 无界包围盒 ⇒ 加工区域无界
    //      ⇒ **过切**；非有限坐标系 ⇒ 坏基座 ⇒ **静默的错误几何**
    //      （D-98：漏报 = 过切）。
    //   ② `opts->chordTol` 以「`<= 0` 取默认」的**隐式换值**语义消费 ⇒
    //      `NaN` 被**静默换成缺省** ⇒ 违反 AGENTS.md §3.3「不自动修正」。
    // **置于任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写；**置于诚实桩之前**
    // ⇒ 与几何内核在否**无关**（出厂构型也受保护）。
    const XnStatus stStockFinite = XnGpCheckStockFinite(stock);
    if (stStockFinite != XN_OK) {
        return stStockFinite;
    }
    if (opts != nullptr && !isfinite(opts->chordTol)) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)partBody;
    (void)opts;
    return kHonestStub;                         // 缺 XK 的零件包围盒与粗网格体积
#else

    // ① 解析分区与零件体
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    XnXRef ref;
    XkBody xkBody = 0u;
    st = XnGpResolveBody(partObj, partBody, &ref, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    double tolEff = 0.0;
    st = XnGpTolEff(&ref, &tolEff);
    if (st != XN_OK) {
        return st;
    }

    // ② 零件包围盒（**逐位取自 XkBody_BBox**，不二次加工）
    XkBBox partBox;
    partBox.valid = 0;
    st = XnGpMapStatus(XkBody_BBox(xkBody, &partBox));
    if (st != XN_OK) {
        return st;
    }
    if (partBox.valid == 0) {
        return XN_PREP_FAULT;                   // 包围盒无效
        }

    // ③ 毛坯体：盒/棒现造解析体（用完即删）；实体/网格解引用既有体
    //    —— 两种毛坯此后**同口径**处理（包围盒 / 距离 / 粗网格体积）。
    XkBody stockBody = 0u;
    bool stockOwned = false;
    st = XnGpMakeStockBody(partObj, stock, &stockBody, &stockOwned);
    if (st != XN_OK) {
        return st;
    }
    XkBBox stockBox;
    stockBox.valid = 0;
    st = XnGpMapStatus(XkBody_BBox(stockBody, &stockBox));
    if (st != XN_OK) {
        if (stockOwned) {
            (void)XkBody_Delete(stockBody);
        }
        return st;
    }
    if (stockBox.valid == 0) {
        if (stockOwned) {
            (void)XkBody_Delete(stockBody);
        }
        return XN_PREP_FAULT;
        }
    const XkVec3 stockMin = stockBox.min;
    const XkVec3 stockMax = stockBox.max;

    // ④ 包围盒比对：包含性 + 最小间隙（负 = 越界）
    int32_t contain = 1;
    double margin = 0.0;
    bool first = true;
    for (int32_t axis = 0; axis < 3; ++axis) {
        const double pMin = (axis == 0) ? partBox.min.x
                             : (axis == 1) ? partBox.min.y : partBox.min.z;
        const double pMax = (axis == 0) ? partBox.max.x
                             : (axis == 1) ? partBox.max.y : partBox.max.z;
        const double sMin = (axis == 0) ? stockMin.x
                             : (axis == 1) ? stockMin.y : stockMin.z;
        const double sMax = (axis == 0) ? stockMax.x
                             : (axis == 1) ? stockMax.y : stockMax.z;
        const double lo = sMin - pMin;          // 负 = 零件越过毛坯下界
        const double hi = sMax - pMax;          // 负 = 零件越过毛坯上界
        if (lo < 0.0 || hi < 0.0) {
            contain = 0;
        }
        const double gap = (lo < hi) ? lo : hi;
        if (first || gap < margin) {
            margin = gap;
            first = false;
        }
    }
    if (contain == 0) {
        // 零件比毛坯大（荒谬输入）⇒ hard 失败；出参不改写
        if (stockOwned) {
            (void)XkBody_Delete(stockBody);
        }
        return XN_PREP_FAULT;
        }

    // ⑤ 余量下界：零件到毛坯边界的最小距离（**真实距离算子**，非估算）
    double minAllow = 0.0;
    {
        XkTol tol = XkTol_Default();
        XkDistResult dist;
        dist.dist  = 0.0;
        dist.pA    = partBox.min;
        dist.pB    = partBox.min;
        dist.valid = 0;
        const XkStatus stDist = XkQuery_Distance(xkBody, stockBody, &tol, &dist);
        if (stDist != XK_OK) {
            if (stockOwned) {
                (void)XkBody_Delete(stockBody);
            }
            return XnGpMapStatus(stDist);       // 如实上抛（XK 距离算子有面数上限）
        }
        if (dist.valid == 0) {
            if (stockOwned) {
                (void)XkBody_Delete(stockBody);
            }
            return XN_PREP_FAULT;
        }
        minAllow = dist.dist;
    }

    // ⑥ 体积粗估：零件与毛坯**同口径**（各自按**冻结档位**的粗网格）——
    //    两侧用同一近似，比"零件粗估 / 毛坯解析"混口径更可比。
    XkTessParams params;
    st = XnGpTessParams(xkBody, &params);
    if (st != XN_OK) {
        if (stockOwned) {
            (void)XkBody_Delete(stockBody);
        }
        return st;
    }
    // 弦高公差：调用方**显式指定**时按其值离散（更细的体积估计）；未指定
    // （<= 0）时按**冻结档位**。段数 / 段长恒为冻结常量 ⇒ 体积值是
    // 「体 + 选项」的**纯函数**（P6：同一输入两次跑逐位相同）。
    const double chordTol = (opts != nullptr) ? opts->chordTol : 0.0;
    if (chordTol > 0.0) {
        params.chordTol = chordTol;
    }
    double partArea = 0.0;
    double partVolume = 0.0;
    int32_t partTri = 0;
    int32_t partVert = 0;
    st = XnGpCoarseStats(xkBody, &params, &partArea, &partVolume, &partTri, &partVert);
    if (st != XN_OK) {
        if (stockOwned) {
            (void)XkBody_Delete(stockBody);
        }
        return st;
    }
    double stockVol = 0.0;
    {
        XkTessParams sp;
        st = XnGpTessParams(stockBody, &sp);
        if (st == XN_OK && chordTol > 0.0) {
            sp.chordTol = chordTol;             // 与零件侧同口径
        }
        if (st != XN_OK) {
            if (stockOwned) {
                (void)XkBody_Delete(stockBody);
            }
            return st;
        }
        double stockArea = 0.0;
        int32_t stockTri = 0;
        int32_t stockVert = 0;
        st = XnGpCoarseStats(stockBody, &sp, &stockArea, &stockVol, &stockTri, &stockVert);
        if (st != XN_OK) {
            if (stockOwned) {
                (void)XkBody_Delete(stockBody);
            }
            return st;
        }
    }
    double volRatio = 0.0;
    if (stockVol > 0.0) {
        volRatio = partVolume / stockVol;
    }

    // ⑦ 余量不足的面数：**逐面**判定——某面**存在顶点**到毛坯包围盒边界的
    //    距离小于 `A_p_min` ⇒ 该面不可分层（颤振源）。判定用**冻结档位**的粗网格
    //    顶点与三角形→源面标识，故与体面清单**逐面**对应，不是保守估计。
    int32_t nUnlayerable = 0;
    {
        int32_t nFaceTotal = 0;
        st = XnGpCountUnlayerable(xkBody, &stockBox, kDefaultApMin,
                                  &nFaceTotal, &nUnlayerable);
        if (st != XN_OK) {
            if (stockOwned) {
                (void)XkBody_Delete(stockBody);
            }
            return st;
        }
    }
    if (stockOwned) {
        (void)XkBody_Delete(stockBody);         // 现造的毛坯体用完即释放
    }

    // ⑧ 写结果（**只在成功路径写**；失败不改写出参）
    out->fault        = XN_PREPFAULT_OK;
    out->bbContain    = contain;
    out->nUnlayerable = nUnlayerable;
    out->pad0         = 0;
    out->bbMargin     = margin;
    out->minAllow     = minAllow;
    out->volRatio     = volRatio;
    out->tolEff       = tolEff;
    return XN_OK;
#endif
}


// ── 执行几何准备流水线 ───────────────────────────────────────────────────
//
// **降级点（未链接几何内核时）**：七阶段里只有"毛坯快检"的毛坯侧不依赖 XK，
// 其余六阶段全部需要 XK 的几何算子 ⇒ 整体降级。
// **链接几何内核后**：按 CHECK_STOCK → SEW → MERGE → DEFEATURE → EXTRACT
// → TESSELLATE → ASSEMBLE 的固定次序执行，逐阶段记录状态与容差；hard 失败
// 终止并上抛、soft 失败记录后继续、warn 成功执行并带告警（《04 篇》§3.1）。
//
// **阶段失败分档**（判据是"该阶段失败后下游结论是否仍可信"）：
//   CHECK_STOCK  越界 ⇒ hard；余量不足 / 体积比 > 0.98 ⇒ warn（写结果不失败）
//   SEW          失败 ⇒ hard `XN_PREP_UNSEWN`（**不放宽容差重试**）
//   MERGE        无保形合并算子 ⇒ soft（几何仍正确，缺压缩）
//   DEFEATURE    无刀具半径入参 ⇒ soft（几何仍可用，缺报告）
//   EXTRACT      退化 ⇒ soft（全部面归入加工面）
//   TESSELLATE   配额不足 ⇒ soft（`mesh = 0`）
//   ASSEMBLE     建集失败 ⇒ hard `XN_PREP_FAULT` / `XN_OOM`（流水线无产物）
XnStatus XnGeomPrep_Build(int32_t part, XnHandle partBody, const XnStock* stock,
                          const XnPrepOpts* opts, XnPrepReport* rep)
{
    if (rep == nullptr ||
        rep->structSize != static_cast<int32_t>(sizeof(XnPrepReport))) {
        return XN_BAD_PARAM;
    }
    if (part < 0) {
        return XN_BAD_PARAM;
    }
    // 选项浮点的**非有限**拒绝（第三类浮点入参，D-94；rev4）：本入口**实际
    // 消费**的两个分量是 `opts->sewTol`（缝合缝隙容差）与 `opts->chordTol`
    // （离散弦高公差），二者都以「`<= 0` 取默认」的**隐式换值**语义消费 ⇒
    // `NaN` 被**静默换成缺省** ⇒ 违反 AGENTS.md §3.3「不自动修正」；`±Inf`
    // 则直接进几何算子。**置于任何落笔之前** ⇒ 失败时 `*rep` 逐字节未改写；
    // **置于诚实桩之前** ⇒ 与几何内核在否**无关**。
    // `opts->mergeTol` / `baseAngleDeg` / `minFaceArea` 本入口**只拷贝进**本
    // 地 `eff`、其值**不参与任何判据与输出**（MERGE / EXTRACT 阶段当前无可
    // 执行算子）⇒ 不判（D-94 的 `NA` 口径，不做过度校验）。
    if (opts != nullptr &&
        (!isfinite(opts->sewTol) || !isfinite(opts->chordTol))) {
        return XN_BAD_PARAM;
    }
#ifndef XN_HAVE_XK
    (void)partBody;
    (void)stock;
    (void)opts;
    return kHonestStub;                         // 缺 XK 的缝合/合并/离散算子
#else
    // ── 阶段 0：准备（解析分区 / 解回引用 / 取容差 / 归一选项）─────────────
    XnPartition* partObj = nullptr;
    XnStatus st = XnGpResolvePartition(part, &partObj);
    if (st != XN_OK) {
        return st;
    }
    XnXRef ref;
    XkBody xkBody = 0u;
    st = XnGpResolveBody(partObj, partBody, &ref, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    double tolEff = 0.0;
    st = XnGpTolEff(&ref, &tolEff);
    if (st != XN_OK) {
        return st;
    }

    XnPrepOpts eff;
    st = XnPrep_AskDefaults(&eff);
    if (st != XN_OK) {
        return st;
    }
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnPrepOpts))) {
            return XN_BAD_PARAM;                // 绝不静默按旧布局解释
        }
        eff.doCheckStock = opts->doCheckStock;
        eff.doMerge      = opts->doMerge;
        eff.doDefeature  = opts->doDefeature;
        eff.doTessellate = opts->doTessellate;
        eff.keepLog      = opts->keepLog;
        eff.sewTol       = opts->sewTol;
        eff.mergeTol     = opts->mergeTol;
        eff.baseAngleDeg = opts->baseAngleDeg;
        eff.minFaceArea  = opts->minFaceArea;
        eff.chordTol     = opts->chordTol;
        eff.arena        = opts->arena;
    }
    const double tChord = (eff.chordTol > 0.0) ? eff.chordTol : tolEff;
    const double sewTol = (eff.sewTol > 0.0) ? eff.sewTol : tolEff;

    // 报告骨架：先清零再逐阶段填（失败时部分阶段信息仍可诊断）
    rep->fault      = XN_PREPFAULT_OK;
    rep->stageCount = 0;
    rep->geomSet    = XN_HANDLE_NULL;
    rep->sewBody    = XN_HANDLE_NULL;
    rep->mesh       = XN_HANDLE_NULL;
    rep->faceIn     = 0;
    rep->faceOut    = 0;
    rep->mergeLevel = 0;
    rep->nUnreach   = 0;
    for (int32_t i = 0; i < 8; ++i) {
        sSetStage(&rep->stage[i], XN_PREP_STAGE_NONE, XN_OK, 0, tolEff);
    }
    rep->tolEff   = tolEff;
    rep->tCam     = (tChord > tolEff) ? tChord : tolEff;
    rep->volDrift = 0.0;

    // ── 阶段 1：CHECK_STOCK（warn / hard）────────────────────────────────
    if (eff.doCheckStock != 0 && stock != nullptr) {
        XnPrepStockCheck check;
        check.structSize   = static_cast<int32_t>(sizeof(XnPrepStockCheck));
        check.fault        = XN_PREPFAULT_OK;
        check.bbContain    = 0;
        check.nUnlayerable = 0;
        check.pad0         = 0;
        check.bbMargin     = 0.0;
        check.minAllow     = 0.0;
        check.volRatio     = 0.0;
        check.tolEff       = tolEff;
        const XnStatus stChk = XnPrep_CheckStock(part, partBody, stock, &eff, &check);
        if (stChk == XN_PREP_FAULT) {
            // 零件比毛坯大 ⇒ hard 失败（流水线无产物）
            (&rep->stage[0])->stage  = XN_PREP_STAGE_CHECK_STOCK;
            (&rep->stage[0])->status = XN_PREP_FAULT;
            rep->stageCount = 1;
            rep->fault = XN_PREPFAULT_STOCK_SMALL;
            return XN_PREP_FAULT;
        }
        if (stChk != XN_OK) {
            // 快检自身失败（XK 距离算子面数上限等）⇒ soft：几何仍可用
            (&rep->stage[0])->stage  = XN_PREP_STAGE_CHECK_STOCK;
            (&rep->stage[0])->status = stChk;
            rep->stageCount = 1;
        } else {
            sSetStage(&rep->stage[0], XN_PREP_STAGE_CHECK_STOCK, XN_OK, check.nUnlayerable, tolEff);
            rep->stageCount = 1;
            if (check.nUnlayerable > 0 || check.volRatio > 0.98) {
                rep->fault = XN_PREPFAULT_STOCK_SMALL;   // warn：写结果不失败
            }
        }
    }

    // ── 阶段 2：SEW（hard）──────────────────────────────────────────────
    //
    // **失败即报，不放宽容差重试**（阶段 2 裁决①）：放宽容差 = 改变几何，
    // 重试 = 掩盖失败。XK 侧 `XkRepair_Sew` 的未实现分支导致的失败，XN 原样
    // 上抛 `XN_PREP_UNSEWN`。
    //
    // **先拷贝再缝**：XK 的缝合是**就地修改**（`XkRepair_Sew` 收非 const 体），
    // 而零件 B-Rep 是 L9 仿真与 L11 报表的**验收基准**（《04 篇》§2.1 核心裁决）
    // ⇒ 缝在副本上，原体不动。
    XkBody sewXk = 0u;
    {
        XkBody copy = 0u;
        XkStatus stCopy = XkBody_Copy(xkBody, &copy);
        if (stCopy != XK_OK) {
            (&rep->stage[1])->stage  = XN_PREP_STAGE_SEW;
            (&rep->stage[1])->status = XnGpMapStatus(stCopy);
            rep->stageCount = 2;
            return XN_PREP_FAULT;
        }
        // 缝合在副本上进行；容差取有效容差与显式缝合容差的大者
        XkSewOpts sewOpts;
        sewOpts.structSize    = static_cast<int32_t>(sizeof(XkSewOpts));
        sewOpts.gapTol        = sewTol;
        sewOpts.tolerant      = 0;              // 逐顶点阈值全 0（结果与开关无关）
        sewOpts.migrateTol    = 0;              // 不固化宽缝容差（避免改写顶点容差）
        sewOpts.mergeCoplanar = 0;              // XK 不做共面合并（R130 既定立场；非零才报未实现）
        sewOpts.parallel      = 0;              // 拓扑写入须串行化（XK Thread.h）
        // 事务：Delta 事务包住修改型操作
        XkPartition xkPart = static_cast<XkPartition>(ref.xkPartition);
        if (xkPart == 0u) {
            XkSession sess = 0u;
            st = XnGpBinding(partObj, eff.arena, &sess, &xkPart);
            if (st != XN_OK) {
                (void)XkBody_Delete(copy);
                (&rep->stage[1])->stage  = XN_PREP_STAGE_SEW;
                (&rep->stage[1])->status = st;
                rep->stageCount = 2;
                return st;
            }
        }
        XkDeltaTxn txn = 0u;
        XkStatus stTxn = XkDelta_Begin(xkPart, &txn);
        XkRepairStat stat;
        stat.sewed     = 0;
        stat.removed   = 0;
        stat.oriented  = 0;
        stat.tolFixed  = 0;
        stat.untangled = 0;
        stat.remaining = -1;
        XkStatus stSew = XK_NOT_IMPLEMENTED;
        if (stTxn == XK_OK) {
            stSew = XkRepair_Sew(copy, &sewOpts, txn, &stat);
            if (stSew == XK_OK) {
                (void)XkDelta_Commit(txn);
            } else {
                (void)XkDelta_Abort(txn);
            }
        }
        if (stSew != XK_OK) {
            (void)XkBody_Delete(copy);
            (&rep->stage[1])->stage  = XN_PREP_STAGE_SEW;
            (&rep->stage[1])->status = (stTxn != XK_OK) ? XnGpMapStatus(stTxn)
                                                    : XnGpMapStatus(stSew);
            rep->stageCount = 2;
            rep->fault = XN_PREPFAULT_NONMANIFOLD;
            return XN_PREP_UNSEWN;               // 缝合失败 ⇒ hard，如实上抛
        }
        sewXk = copy;
        sSetStage(&rep->stage[1], XN_PREP_STAGE_SEW, XN_OK, stat.sewed, tolEff);
        rep->stageCount = 2;
    }

    // 缝合体登记为 XN 侧的外部引用（`sewBody`）
    XnHandle sewHandle = XN_HANDLE_NULL;
    {
        XnXRef sref;
        sref.structSize  = static_cast<int32_t>(sizeof(XnXRef));
        sref.kind        = XN_XREF_BODY;
        sref.xkHandle    = static_cast<uint64_t>(sewXk);
        sref.xkSession   = ref.xkSession;
        sref.xkPartition = ref.xkPartition;
        const XnStatus stAtt = XnBody_Attach(partObj, &sref, &sewHandle);
        if (stAtt != XN_OK) {
            (void)XkBody_Delete(sewXk);
            (&rep->stage[1])->stage  = XN_PREP_STAGE_SEW;
            (&rep->stage[1])->status = stAtt;
            rep->stageCount = 2;
            return stAtt;
        }
    }

    // ── 阶段 3：MERGE（soft）────────────────────────────────────────────
    //
    // **本层唯一的自研保形逻辑当前无可执行算子**：XK 侧只提供
    // `XkSewOpts.mergeCoplanar`，而该分支**非零时**返 `XK_NOT_IMPLEMENTED`
    // （`XK/include/XK/Repair/Repair.h:151-152`；XK R130 既定立场＝引擎从不
    // 合并共面面，默认关）⇒ 没有"保形面合并"算子可用。
    // 处置：如实记 soft 状态（不改流水线返回码），`mergeLevel = 0`、
    // `faceOut = faceIn`。见文件头缺口 ①。
    {
        sSetStage(&rep->stage[2], XN_PREP_STAGE_MERGE, XN_NOT_IMPLEMENTED, 0, tolEff);
        rep->stageCount = 3;
        rep->mergeLevel = 0;
    }

    // ── 阶段 4：DEFEATURE（soft / warn）────────────────────────────────
    //
    // 流水线选项**无刀具有效半径**（`XnPrepOpts` 已冻结）⇒ 去特征判定缺
    // `R_eff` 判据。本层**不臆造**半径：如实记 soft 跳过（见文件头缺口 ②）。
    // 独立的 `XnDefeat_Analyze` 入口（有自己的 `toolREff`）**已真实实现**。
    {
        sSetStage(&rep->stage[3], XN_PREP_STAGE_DEFEATURE, XN_NOT_IMPLEMENTED, 0, tolEff);
        rep->stageCount = 4;
        rep->nUnreach = 0;
    }

    // ── 阶段 5/7：EXTRACT + ASSEMBLE（建几何集合）────────────────────────
    //
    // EXTRACT（法向聚类 → 面积过滤 → 连通合并 → 语义分类）与 ASSEMBLE
    // （建 `XnGeomSet` 实体）在 `GeomSet.cpp` 内一次完成——建集入口的契约是
    // "由本层自取几何数据"（`GeomSet.cpp` 缺口 ④ 已登记该传递缺口）。
    //
    // **数组按阶段枚举序排列**（`stage[0..6]` = CHECK_STOCK / SEW / MERGE /
    // DEFEATURE / EXTRACT / TESSELLATE / ASSEMBLE），这是契约写定的次序；
    // 物理上离散在缝合体上做（不依赖几何集合），故先建集后离散。
    {
        XnArena* arena = eff.arena;
        XnArena* owned = nullptr;
        if (arena == nullptr) {
            st = XnArena_Create(&owned, nullptr);
            if (st != XN_OK) {
                (&rep->stage[4])->stage  = XN_PREP_STAGE_EXTRACT;
                (&rep->stage[4])->status = st;
                (&rep->stage[6])->stage  = XN_PREP_STAGE_ASSEMBLE;
                (&rep->stage[6])->status = st;
                rep->stageCount = 7;
                return st;
            }
            arena = owned;
        }
        XnHandle geomSet = XN_HANDLE_NULL;
        st = XnGeomSet_Create(part, partBody, sewHandle, arena, &geomSet);
        if (owned != nullptr) {
            XnArena_Destroy(owned);
        }
        if (st != XN_OK) {
            (&rep->stage[4])->stage  = XN_PREP_STAGE_EXTRACT;
            (&rep->stage[4])->status = st;
            (&rep->stage[6])->stage  = XN_PREP_STAGE_ASSEMBLE;
            (&rep->stage[6])->status = st;
            rep->stageCount = 7;
            return st;                          // ASSEMBLE 失败 ⇒ hard
        }
        (&rep->stage[4])->stage  = XN_PREP_STAGE_EXTRACT;
        (&rep->stage[4])->status = XN_OK;
        (&rep->stage[6])->stage  = XN_PREP_STAGE_ASSEMBLE;
        (&rep->stage[6])->status = XN_OK;
        rep->stageCount = 7;
        rep->geomSet = geomSet;
    }

    // 面数：由几何集合的视图读回（`nFace` = 几何集内面总数）
    {
        XnGeomSet view;
        view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
        if (XnGeomSet_Ask(rep->geomSet, &view) == XN_OK) {
            rep->faceIn  = view.nFace;
            rep->faceOut = view.nFace;         // MERGE 未执行 ⇒ 面数不变
        }
    }
    rep->sewBody = sewHandle;

    // ── 阶段 6：TESSELLATE（soft）──────────────────────────────────────
    //
    // 离散**真实执行**（真实点数、真实配额校验），但网格**不暴露为 XN 实体**：
    // XK 的三角网格是 Arena 借用视图，而冻结的 `XnXRef` 无 Arena 承载字段
    // ⇒ 无法给出可长期持有的句柄（见文件头缺口 ③）。`rep->mesh` 记 0。
    {
        sSetStage(&rep->stage[5], XN_PREP_STAGE_TESSELLATE, XN_OK, 0, tolEff);
        if (eff.doTessellate != 0) {
            XkTessParams params;
            const XnStatus stPar = XnGpTessParams(sewXk, &params);
            if (stPar == XN_OK) {
                params.withNormals = 1;
                params.withFaceIds = 1;
                double triArea = 0.0;
                double triVolume = 0.0;
                int32_t nTri = 0;
                int32_t nVert = 0;
                const XnStatus stSt = XnGpCoarseStats(sewXk, &params, &triArea, &triVolume,
                                                       &nTri, &nVert);
                if (stSt == XN_OK) {
                    (&rep->stage[5])->nElem = nTri;
                } else {
                    (&rep->stage[5])->status = stSt;   // soft：跳过离散
                }
            } else {
                (&rep->stage[5])->status = stPar;
            }
        }
        rep->mesh = XN_HANDLE_NULL;
    }

    rep->fault = XN_PREPFAULT_OK;
    return XN_OK;
#endif
}

