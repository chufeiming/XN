/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Defeature.cpp
 *  模块:   geomprep（L4 几何准备） / defeature（工艺去特征）
 *  职责:   按刀具有效半径判定不可加工特征，承载不可达报告与所需最小刀具半径
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层是"工艺可达性"的执行者，不是几何简化的执行者**（《04 篇》§2.1 核心
 *      裁决）。零件 B-Rep 是 L9 仿真比对、L11 加工报表与 G6 门禁的**验收基准**，
 *      故本层**一个字都不改零件几何**：它只产出"此处必然欠切"的判定结果。
 *      因此本文件的输出是**判定记录**，不是简化后的新体。
 *
 *      **判据是纯算术，几何是唯一的外部依赖**：判定表（《04 篇》§2.2）的六条
 *      判据（内圆角 / 外圆角 / 台阶 / 窄槽 / 深径比 / 薄壁）全部只依赖两个量——
 *      特征的量化尺寸与刀具有效半径。判据部分由 sJudgeRec 完整实现，**不依赖
 *      任何几何内核**；真正的几何依赖只有一处：把零件的面与边识别成带量化
 *      尺寸的特征清单（sCollectFeatures）。这一拆分是本文件的核心设计：几何
 *      缺席时，判据逻辑仍可被逐条复核，而不会连坐成"整层掏空"。
 *
 *      **容差只有一个来源**（《04 篇》§3.3）：`tolEff` 取自 XK 的有效容差，
 *      本层**只消费、不自行计算**。故 sResolveTolEff 在无 XK 的构型下返回
 *      `XN_NOT_IMPLEMENTED`——**不**用臆造的容差填出参（那会让"换精度设置后
 *      报告仍可复现"这条纪律形同虚设）。
 *
 *      **诚实桩原则（本组最关键的纪律）**：本工程以 `-DXN_WITH_XK=OFF` 构建，
 *      XK 的面遍历、圆角识别与精确量测**不可用**。凡必须做真实几何运算的入口
 *      一律返回 `XN_NOT_IMPLEMENTED`（Core 段、MILD 级），并在下段逐条登记缺
 *      哪一块能力、接上 XK 后要做什么。**绝不**用假坐标 / 随机数 / 臆造清单
 *      糊过去：几何准备未完成却报成功，会让上层以为可以出刀路。
 *
 *      **XK 能力缺口清单**（本文件涉及，逐条对应《04 篇》）：
 *        ① `XnDefeat_Analyze`：缺 **XK 的面/边遍历与特征识别**（内圆角半径、
 *           台阶高、窄槽宽、薄壁厚、深径比）+ **XK 的有效容差**。其余三档
 *           判据的算术与本层的记录承载均已就绪，接上 XK 后只需补这两块。
 *
 *      **契约缺口登记**（如实登记，不在实现里偷偷绕过）：
 *        ① 实体表类别表（`Store.h` 的 `XnStoreClass`）没有"去特征判定"一类，
 *           故本实体与几何集合共用 `XN_STORE_GEOMSET` 槽位，载荷自带魔数区分
 *           （同 `Tool.cpp` 的"刀具与刀具库同槽位、载荷带判别标签"先例）。魔数
 *           常量在本组两个实现文件中各持一份（本组不新增内部共享头）——**待裁**。
 *        ② `A_p_min` 的引擎默认值未在任何冻结契约或设计文档中给出，本实现取
 *           0.5mm 作工程默认值（台阶判据与余量分配共用）——**待裁**。
 *        ③ 外圆角判据《04 篇》§2.2 写的是 `ρ < r_edge_min`，但 `XnDefeatOpts`
 *           无 `r_edge_min` 字段，本实现以 `minFeatRadius` 兼任锐边保留下限
 *           ——**待裁**（应追加独立字段并提 `structSize`）。
 *        ④ 记录字段 `reqREff` 的头文件措辞是"所需的**最小**刀具半径"，而几何
 *           语义上它是"该特征允许的**最大**刀具半径"（刀具半径越大越进不去）。
 *           本实现按后者取值并据此判定可达性——**待裁**（措辞与语义二选一）。
 *        ⑤ 深径比记录的 `size` 量纲是比值 `h/w`（无量纲），与其余五类的长度
 *           量纲不同——**待裁**（应另设字段承载比值）。
 *        ⑥ **逐条判定日志的公共读出口已兑现（rev3；D-116 裁决：只追加式入口）**：
 *           `keepLog != 0` 时日志区随判定实体一次性分配（定容、不引入动态内存），
 *           逐条判定按序写入（与记录同序、一一对应），"审计决定"另发一条诊断（诊断
 *           通道面向开发与审计）。**rev3 起公共头已有读出口** `XnDefeat_AskLogs`
 *           （只追加 ⇒ `XnDefeatRec` 布局与既有符号一字未改 ⇒ ABI 不破）⇒ 轨迹不再
 *           "只增内存不增信息量"（占用：2048 条 × 40 B = 80 KiB / 实体，仅在调用方
 *           显式要求时才有）。实现侧同步归一：私有 typedef 已删，载荷改用公共类型
 *           `XnDefeatLogEntry`（`sizeof` 仍 40 ⇒ 载荷字节数逐字节不变）。
 *
 *      **判据输入的非有限守卫（rev5；D-139 ③ 移交项）**：判据（`sJudgeRec`）只读
 *      六个量——`rec->size`（**XK** 的量化尺寸）、`tolEff`（**XK** 的有效容差）、
 *      `eff.minFeatRadius` / `eff.apMin` / `eff.toolREff` / `eff.slenderMax`
 *      （**调用方** `XnDefeatOpts` 派生）。**非有限 ⇒ 拒；只报错、绝不修正**
 *      （不夹值、不换缺省、不静默投影，AGENTS.md §3.3）：
 *        ① **调用方侧**（`minFeatRadius` / `apMin` / `slenderMax`）⇒
 *           **`XN_BAD_PARAM`**（调用方责任）。改前 `NaN > 0.0` 为假 ⇒ 会**静默
 *           落到缺省分支**（把垃圾值换成引擎缺省 = **静默钳制**）⇒ 本次把既有
 *           `isfinite` 判据**提到**「`<= 0` 取默认」语义**之前**（判据与错误码
 *           **都是既有的** ⇒ 只补漏、不改判据，D-102 ①）；**有限但越界仍不拒**
 *           （`<= 0` = 取默认是**合法**语义 ⇒ 不越权加值域判据）。
 *        ② **几何侧**（`size` / `tolEff`）⇒ **`XN_PREP_FAULT`**（几何责任；用
 *           **既有**段码，未自造枚举值）。守在**比较发生处**（`sJudgeRec`）：
 *           非有限的比较**恒假** ⇒ 特征恒被判成"**可达**" ⇒ **漏报 ⇒ 过切**
 *           （D-98 方向判据：漏报 = 过切）⇒ 这是本层最危险的一类坏值。
 *        ③ **守卫一律置于落笔/分配之前**：opts 侧与 `tolEff` 侧在**建实体之前**；
 *           `size` 侧在**记录落笔之前** ⇒ 失败时 `recs[]` 逐字节未改写。
 *      **不参与判据的量不判**（D-94 的 `NA` 口径）：`XnDefeatRec.at`（位置代表
 *      点）只作报告用，**不读入任何比较** ⇒ 不加守卫；`keepLog` 是整型开关。
 *      **读出口不重复加守卫**（rev5 查实结论）：`XnDefeat_AskRecs` /
 *      `XnDefeat_AskLogs` 回出的浮点**全部由本层产出**（`size` / `reqREff` /
 *      `tolEff`）⇒ rev5 的上游守卫已保证其有限 ⇒ 读出口**无需**复检（借用视图
 *      由本层独占写入，调用方无法事后改写）。`at` 的有限性取决于 XK 的面度量
 *      （**未验证**：无 XK 构型下不可达）——**待裁**。
 *
 *      **失败分类走"失败期出参"而非报告（rev6；0.2.0 清单第 9 项）**：失败时只报
 *      `XN_PREP_FAULT` ⇒ 调用方拿不到细分（是几何非有限？非流形？容差非法？毛坯
 *      装不下？）。**为什么不能借用报告**：`XnDefeatReport.fault` 只在**成功**路径
 *      被写（失败契约：除 `XN_OVERFLOW` 外的一切失败**必须不写**出参，17 篇 §3.1）
 *      ⇒ **失败分类在结构上就不能由报告承载**（写了就违约，不写就没信息）⇒ 必须走
 *      **失败期通道** ⇒ `XnDefeat_Analyze` 增出参 `XnPrepFault* faultOut`（**可空**
 *      = 调用方不取分类 ⇒ 本层照常工作）。
 *      **逐点映射**（实现见各失败点注释）：无体 / 句柄悬空 / 跨区 ⇒
 *      `XN_PREPFAULT_NO_BODY`；**调用方**给的判据非法（`toolREff <= 0` /
 *      `minFeatRadius` 与刀具能力冲突 / 判据非有限）⇒ `XN_PREPFAULT_TOL_BAD`；
 *      容差非法（取容差的跨 TU 胶水判 `!(tolEff > 0)`）⇒ `XN_PREPFAULT_TOL_BAD`；
 *      **几何**度量或有效容差非有限 ⇒ `XN_PREPFAULT_NONFINITE`（**几何责任**——
 *      本波的核心交付）；其余 ⇒ `XN_PREPFAULT_OTHER`；成功 ⇒ `XN_PREPFAULT_OK`。
 *      **如实登记**：本入口**不产生** `XN_PREPFAULT_NONMANIFOLD` /
 *      `XN_PREPFAULT_STOCK_SMALL`（这两个分类属于 L4 的**其它**入口——缝合 / 毛坯
 *      装入，见 `Prep.h` / `Stock.h`）。
 *      ⚠️ **既有守卫的判据与错误码一律不动**（D-102 ①）：本次**只加分类**。
 *------------------------------------------------------------------------------
 *  依赖:   core/diag、core/handle、core/status、core/store、core/thread、
 *          math/pos、tool/tool、geomprep/defeature、geomprep/geomset
 *  导出:   XnDefeat_Analyze、XnDefeat_Ask、XnDefeat_AskRecs、XnDefeat_AskLogs、
 *          XnDefeat_CheckTool、XnDefeat_Delete
 *  不变量: 记录下标 elem ∈ [-1, 判定体的面数)；size > 0；
 *          report->tolEff 与全部 rec[i].tolEff 相等；
 *          report->minFeatRadius >= report->toolREff（判据不得宽于刀具能力）；
 *          `keepLog == 0` ⇒ 日志区不存在（`payload->logs == nullptr`、nLog = 0）
 *          且不发诊断；`keepLog != 0` ⇒ 日志条数与记录条数一一对应且同序
 *          （`logs[i].elem == recs[i].elem`）；
 *          **每个面至多一条记录**（圆角 / 窄槽 / 壁三选一）⇒ 记录数 ≤ 面数；
 *          **判据输入非有限 ⇒ 拒**（调用方侧 `XN_BAD_PARAM` / 几何侧
 *          `XN_PREP_FAULT`）且失败时出参逐字节未改写；
 *          **记录与日志的浮点字段恒有限**（`size` / `reqREff` / `tolEff`）；
 *          失败路径不改写调用方出参（XN_OVERFLOW 除外，它必须写需求数）；
 *          **失败分类只经 `faultOut` 带出**（rev6：只写 `*faultOut`；`*out` 在任何
 *          失败路径上**逐字节未改写**；`faultOut` **可空** ⇒ 传 NULL 不崩；
 *          成功 ⇒ `XN_PREPFAULT_OK`）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev6  **失败分类的失败期通道**（0.2.0 清单第 9 项）：`XnDefeat_Analyze`
 *                    增出参 `XnPrepFault* faultOut`（**可空** = 调用方不取分类）。
 *                    ① **为什么不能借用报告**：`XnDefeatReport.fault` 只在**成功**路径
 *                    被写（失败契约——除 `XN_OVERFLOW` 外的一切失败**必须不写**出参，
 *                    17 篇 §3.1）⇒ **失败分类在结构上就不能由报告承载**（写了就违约、
 *                    不写就没信息）⇒ 必须走**专门的失败期出参**。
 *                    ② **核心交付**：**几何**度量或有效容差非有限 ⇒ `XN_PREP_FAULT`
 *                    **且** `*faultOut == XN_PREPFAULT_NONFINITE`（几何责任；判据与
 *                    错误码**一字未动**，D-102 ①）——此前调用方只能拿到笼统的
 *                    `XN_PREP_FAULT`。
 *                    ③ **逐点分类**（其余失败点）：无体 / 句柄悬空 / 跨区 ⇒
 *                    `XN_PREPFAULT_NO_BODY`；调用方给的判据非法 ⇒
 *                    `XN_PREPFAULT_TOL_BAD`；容差非法 ⇒ `XN_PREPFAULT_TOL_BAD`；
 *                    其余 ⇒ `XN_PREPFAULT_OTHER`；成功 ⇒ `XN_PREPFAULT_OK`。
 *                    ④ **失败路径不改写其它出参**：任何失败路径上 `*out`（句柄）
 *                    **逐字节未改写**；本入口**只**写 `*faultOut`。
 *      2026-10-20  rev5  **判据侧的非有限守卫**（D-139 ③ 移交项；判据输入逐个查实
 *                    ⇒ 调用方 opts 侧 / 几何侧分责，错误码按责任方定）：
 *                    ① **调用方侧**（`XnDefeatOpts.minFeatRadius` / `.apMin` /
 *                    `.slenderMax`）：把既有 `isfinite` 判据**提到**「`<= 0` 取
 *                    默认」语义之前 ⇒ 改前 `NaN` / `−Inf` 会**静默落到缺省分支**
 *                    （静默钳制，违反 AGENTS §3.3）⇒ 现**一律 `XN_BAD_PARAM`**
 *                    （判据与错误码都是既有的 ⇒ 只补漏、不改判据，D-102 ①）。
 *                    `toolREff` 的既有守卫**原样保留**。
 *                    ② **几何侧**（`rec->size` / `tolEff`）：**`XN_PREP_FAULT`**
 *                    （几何责任；用既有段码，未自造枚举值）——守在**比较发生处**
 *                    （`sJudgeRec`）⇒ 非有限比较恒假 ⇒ 特征恒被判成"可达"
 *                    ⇒ 漏报 ⇒ 过切（D-98 方向判据）⇒ 拒。`sJudgeRec` 的返回类型
 *                    由判决枚举改为**状态码**（判决改由出参承载；**公共枚举不变**、
 *                    **判据算术一字未改** ⇒ 合法路径的判决逐位不变）。
 *                    ③ **守卫位置**：opts 侧与 `tolEff` 侧在**建实体之前**（无分配、
 *                    无落笔）；`size` 侧在**记录落笔之前**（`recs[]` 逐字节未改写）
 *                    ⇒ 失败时调用方出参（句柄 / 报告 / 记录 / 日志）**逐字节未改写**。
 *                    ④ **不参与判据的量不判**（D-94 的 `NA` 口径）：`XnDefeatRec.at`
 *                    只作报告用 ⇒ 不加守卫；`keepLog` 是整型开关。
 *      2026-10-20  rev4  **兑现冻结头的"记录含'可加工'者"**（D-121 ④）+ **修好
 *                    薄壁/台阶的"平面成对"判据**（D-121 ⑤）：
 *                    ① **识别与判定分离**：`sCollectFeatures` 把**不违规**的壁
 *                    特征也记一条（分类只看间隙落在 STEP 档还是 THINWALL 档，
 *                    "够不够得着"由 `sJudgeRec` 判）⇒ `nRec` 兑现冻结头语义
 *                    （"记录总数，含判定为'可加工'的特征"）⇒ 判决轨迹里
 *                    `XN_DEFEAT_VERDICT_REACHABLE` **可达**（此前恒为 0：
 *                    改前只记违规特征 ⇒ 记录集恒等于违规集）。
 *                    ② **间隙量取修正**（薄壁/台阶实测一条不产的根因）：改前取
 *                    "两个平面各自的沿法向位置之差"，而那两个位置都是从**各自
 *                    平面上的原点**算的 ⇒ 两者恒 ≈ 0 ⇒ 每对平行面都被当成
 *                    "重合/退化"跳过 ⇒ 薄壁/台阶**从不触发**。改后取两平面
 *                    **面上一点之差沿法向的投影**（XK 解析面标架原点必在面上）。
 *                    ③ 壁特征按"每个平面面取**最近**平行面"计量（改前"首个配对
 *                    胜出"会漏掉更紧的一对）；**窄槽判定提前**（槽面已被认领 ⇒
 *                    不再重复记壁特征）⇒ **既有窄槽记录逐字节不变**。
 *                    ④ **不静默截断**：特征数超记录容量（2048）⇒ 如实报 `XN_OOM`
 *                    （不产出实体、不改写调用方出参）——既有口径，非新创。
 *      2026-10-20  rev3  **判决轨迹读出口落地**（D-116，负责人裁决取"只追加式
 *                    入口"）：实现 `XnDefeat_AskLogs`（失败契约逐条对齐
 *                    `XnDefeat_AskRecs`；`keepLog == 0` ⇒ `XN_OK` 且 `*n = 0`，
 *                    不是错误；`cap` 不足 ⇒ `XN_OVERFLOW` 且写需求数）；删私有
 *                    `XnDefeatLogEntry` typedef ⇒ 载荷改用公共类型（`sizeof` 仍
 *                    40 ⇒ `keepLog` 开关两种占用逐字节不变），`static_assert`
 *                    钉住布局（40 B / 8 B 对齐）；判决结论改用公共枚举常量
 *                    `XN_DEFEAT_VERDICT_*`（同一语义只留一份真值源）。
 *      2026-10-20  rev2  **`keepLog` 兑现**（D-61 死选项组 W43）：逐条判定日志
 *                    真的被消费——非 0 时日志区随判定实体一次性分配（定容、无动态
 *                    内存）、逐条判定按序写入（与记录同序一一对应），并发一条
 *                    审计诊断；关闭时日志区根本不存在（占用可观测）。公共头无
 *                    读出口一事如实登记为待裁（见说明段缺口 ⑥）。
 *      2026-10-19  rev1  初版（W20b 实现组：判据表与记录承载完整实现，
 *                    几何采集与有效容差按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"

#include <math.h>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Core/Mem.h"
#include "XK/Geom/Surf/Analytic/Plane.h"
#include "XK/Geom/Surface.h"
#include "XK/Math/Tol.h"
#include "XK/Mesh/Mesh.h"
#include "XK/Topo/Body.h"
#include "XK/Topo/Topo.h"
#endif  // XN_HAVE_XK

#ifdef XN_HAVE_XK

// ⚠️ **为什么此处有诊断抑制**：XK 的状态宏体是 **C 风格强转**
//    （`XK/Core/Status.h:130,135` 的 `XK_MAKE_STATUS` / `XK_OK`），而 XN 全局
//    开 `-Wold-style-cast -Werror` ⇒ 引用这些宏的区段做**局部**抑制（诊断点在
//    XK 的头里，不在 XN 的代码里；D-75 已批准）。
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif

// ═══════════════════════════════════════════════════════════════════════════
//  跨 TU 内部胶水的**声明**（定义在 `Prep.cpp`；同层静态库内共享）
// ═══════════════════════════════════════════════════════════════════════════

/// XK 状态码 → XN 状态码（语义等价逐条映射；定义在 `Prep.cpp`）。
XnStatus XnGpMapStatus(XkStatus st);

/// 解回外部几何引用并取出 XK 体句柄。
XnStatus XnGpResolveBody(XnPartition* part, XnHandle body, XnXRef* ref, XkBody* out);

/// 取引用的**完整容差族**（长度容差 + 角度容差；唯一来源：XK）。
XnStatus XnGpAskTol(const XnXRef* ref, XkTol* out);

/// 取引用的生效容差（**唯一来源：XK 的有效容差**）。
XnStatus XnGpTolEff(const XnXRef* ref, double* out);

/// 取粗网格档位（**冻结常量 + 输入包围盒的纯函数**）。
XnStatus XnGpTessParams(XkBody body, XkTessParams* out);

/// 逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
typedef struct XnGpFaceMetric {
    double area;       ///< 面积（mm²）
    double normal[3];  ///< 外法向（单位向量；退化面为全零）
    double center[3];  ///< 面积加权质心（零件系 mm）
    double extent[3];  ///< 该面自身包围盒的逐轴尺寸（mm）
} XnGpFaceMetric;

/// 取逐面度量（面积 / 外法向 / 质心 / 自身尺度）。
XnStatus XnGpFaceMetrics(const XkTessParams* params,
                         const XkFace* faces, int32_t nFace,
                         XnGpFaceMetric* out);

/// 取体的面清单（两段式：先数后取）。
XnStatus XnGpFaceList(XkBody body, XkFace* faces, int32_t cap, int32_t* n);

#endif  // XN_HAVE_XK

namespace {

// ── 载荷判别魔数（与几何集合载荷区分，见文件头缺口 ①）─────────────────────
//
// 用 64 位魔数而非 32 位标签：两个实现文件各持一份常量，无需新增内部共享头，
// 而碰撞概率可忽略——标签若撞上，载荷布局会被误读，后果是随机越界。
constexpr int64_t kDefeatMagic = 0x584E5F4446454154LL;  ///< "XN_DFEAT"

// ── 记录数组定容 ──────────────────────────────────────────────────────────
//
// 实体载荷由实体表一次性分配（无单个释放），故记录数在**建实体前**不可知，
// 只能取定容。超限按头契约报 `XN_OOM`（"记录数组超出 Arena 配额"）。
// 2048 条覆盖绝大多数零件的特征数；百万面件的特征数可能超出，届时报 OOM
// 而非截断——截断会让报告"少判了几百处不可达"（漏检级错误）。
constexpr int32_t kDefeatMaxRecs = 2048;  ///< 记录数组容量（元素数）

// ── 逐条判定日志容量（`keepLog != 0` 时才分配）──────────────────────────────
//
// 日志与记录**一一对应**（同一特征、同一次判定）⇒ 容量取记录容量。日志区是
// **载荷尾部的定容区**（同一次实体分配内，不另开分配、不引入动态内存）⇒
// `keepLog` 关闭时该区**根本不存在**（载荷字节数不同 ⇒ 占用可观测）。
constexpr int32_t kDefeatMaxLogs = 2048;  ///< 逐条判定日志容量（元素数）

// ── 诚实桩的**唯一**返回码（未接几何内核时"能力缺失"的标准表达）──────────
constexpr XnStatus kHonestStub = XN_NOT_IMPLEMENTED;

// ── 角度容差的兜底值（rad）─────────────────────────────────────────
// ⚠️ 该常量**只在 `XN_HAVE_XK` 块内被使用**（容差解析在 XK 路径里）
//    ⇒ 必须与使用点同块，否则未接 XK 的构型下它是未使用常量
//    ⇒ clang 的 `-Wunused-const-variable` 判红（gcc 默认不报 ⇒ 只有 clang 构型能发现）。
#ifdef XN_HAVE_XK
constexpr double kDefaultAngTol = 1e-6;
#endif  // XN_HAVE_XK

// ── 引擎默认判据（《04 篇》§2.2 的工程默认值）──────────────────────────
constexpr double kDefaultApMin = 0.5;        ///< 引擎默认最小切深 A_p_min（mm）
constexpr double kDefaultSlenderMax = 5.0;   ///< 引擎默认深径比上限（《04 篇》§2.2）

// ── 判定结论（**取自公共枚举**，不再自持一份平行常量）────────────────────────
//
// 判决结论的取值域由公共头 `XnDefeatVerdict` 独占：判据、写入点、读出口三处若各
// 持一份常量，迟早会漂移（公共头改了、实现没改 ⇒ 判决值对不上号）。故本文件
// **一律用公共枚举常量** `XN_DEFEAT_VERDICT_*`——同一语义只留一份真值源。

// ── 判定实体载荷：汇总视图 + 定容记录数组（+ 可选的逐条判定日志）────────────

/// 逐条判定日志条目：**直接用公共类型** `XnDefeatLogEntry`（rev3）。
///
/// 记录数组（`XnDefeatRec`）给出的是"**判了什么**"（特征类别 / 尺寸 / 所需刀半径），
/// 而"**判成了什么**"（可达 / 不可达 / 不可分层）只进了汇总计数——审计者无法回答
/// "第 37 处特征为什么被判不可达"。公共条目补上这一段判决轨迹（与记录**同序**，
/// 一一对应）。rev2 时本文件自持一份**私有同名**结构（字段全是 `int32_t`），rev3
/// 起改用公共类型（`kind` / `verdict` 为枚举）⇒ **公共头是真值源**，实现不再
/// 平行定义一遍。
///
/// **布局钉死**（`static_assert`）：日志区按 `sizeof(XnDefeatLogEntry)` 定容 ⇒
/// 条目尺寸一变，日志区大小随之变（占用不可观测）且与已冻结的公共 ABI 脱节。
/// 故在此钉住：枚举底层类型若变化（或字段增减），**编译期即失败**，而不是静默
/// 改布局。私有结构体原为 4×`int32_t` + 3×`double` = 40 B / 对齐 8 B ⇒ 与公共
/// 类型**逐字节同形** ⇒ `keepLog` 开关两种情况的载荷占用**逐字节不变**。
static_assert(sizeof(XnDefeatLogEntry) == 40 && alignof(XnDefeatLogEntry) == 8,
              "XnDefeatLogEntry 布局被改动：日志区定容（2048 × 40 B）与已冻结的公共 "
              "ABI 会一起漂移。改字段前须先改公共头并重拍 ABI 基线。");

typedef struct XnDefeatPayload {
    int64_t        magic;                 ///< 载荷魔数（与几何集合载荷区分）
    int32_t        nRec;                  ///< 记录数
    int32_t        nLog;                  ///< 逐条判定日志条数（`keepLog` 关闭时恒 0）
    int32_t        reserved0;             ///< 显式填充（保持 8 字节对齐）
    XnDefeatReport report;                ///< 汇总视图（值拷贝）
    XnDefeatRec    recs[kDefeatMaxRecs];  ///< 记录数组（借用视图，随实体存活）
    XnDefeatLogEntry* logs;               ///< 逐条判定日志（指向载荷尾部的定容区；可空）
} XnDefeatPayload;

// ── 生效判据（把可空 / <= 0 的选项解析成一组确定的数）────────────────────
typedef struct XnDefeatEff {
    double toolREff;      ///< 生效刀具有效半径 R_eff（mm）
    double minFeatRadius; ///< 生效最小特征半径判据（mm）
    double apMin;         ///< 生效最小切深 A_p_min（mm）
    double slenderMax;    ///< 生效深径比上限（无量纲）
} XnDefeatEff;

// ── 几何扫描产物（特征条数 + 参与判定的面数）──────────────────────────────
typedef struct XnDefeatScan {
    int32_t nFace;  ///< 参与判定的面数
    int32_t nRec;   ///< 采集到的特征条数
} XnDefeatScan;

// ── 失败分类的**失败期通道**（rev6）────────────────────────────────────────
//
// **为什么失败分类不能走报告**（rev6；0.2.0 清单第 9 项）：`XnDefeatReport.fault`
// 只在**成功**路径被写 ⇒ 失败路径写它就违约（17 篇 §3.1：除 `XN_OVERFLOW` 外的
// 一切失败**必须不写**调用方出参）⇒ 写了就违约、不写就没信息 ⇒ **失败分类在
// 结构上就不能由报告承载** ⇒ 必须走**专门出参** `faultOut`。
//
// **本通道的写入契约**（三条）：
//   ① **可空**：`faultOut == nullptr` ⇒ 调用方不取分类 ⇒ 本层照常工作（不崩）。
//   ② **只写 `*faultOut`**：失败路径**不改写其它出参**（`*out` 逐字节未改写）。
//   ③ **成功路径写 `XN_PREPFAULT_OK`**（"没失败"也是一条有用的信息）。
//
// **分类取值域** = 公共枚举 `XnPrepFault`（**只追加**；枚举即 ABI，既有值不动）。
XnStatus sFail(XnStatus st, XnPrepFault* faultOut, XnPrepFault fault)
{
    if (faultOut != nullptr) {
        *faultOut = fault;
    }
    return st;
}

/// 句柄类失败的分类（**只在本文件已知的失败点集合内使用**）。
///
/// @note **不是通用映射表**：每个调用点只在自己的失败点集合内用它 ⇒ 不会把几何
///       算子的一般性失败误标成"无体"。
XnPrepFault sFaultOfHandle(XnStatus st)
{
    if (st == XN_STALE_HANDLE || st == XN_WRONG_PARTITION) {
        return XN_PREPFAULT_NO_BODY;                 // 句柄悬空 / 跨区引用
    }
    return XN_PREPFAULT_OTHER;
}

// ── 解析调用线程绑定的分区，并与请求的分区号比对 ─────────────────────────
//
// 引擎不设全局上下文注册表，故"分区号 → 分区对象"的唯一公共路径是当前线程的
// 绑定关系（实体表本就要求调用线程已绑定该分区）。跨区引用在此拦下。
XnStatus sResolvePartition(int32_t part, XnPartition** out)
{
    XnPartition* current = nullptr;
    XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 线程未绑定分区：先绑定再建实体
    }
    int32_t id = -1;
    st = XnThread_PartitionId(current, &id);
    if (st != XN_OK) {
        return st;
    }
    if (id != part) {
        return XN_WRONG_PARTITION;                // 跨区引用：唯一拦截点在此
    }
    *out = current;
    return XN_OK;
}

// ── 取当前线程绑定的分区（供无分区号形参的入口反查）──────────────────────
XnStatus sCurrentPartition(XnPartition** out)
{
    XnPartition* current = nullptr;
    const XnStatus st = XnThread_Current(&current);
    if (st != XN_OK) {
        return st;
    }
    if (current == nullptr) {
        return XN_BAD_PARAM;                       // 未绑定分区：无从解析句柄
    }
    *out = current;
    return XN_OK;
}

// ── 句柄 → 判定载荷（世代 + 分区 + 类别 + 魔数四道校验）──────────────────
XnStatus sLookupDefeat(XnPartition* partition, XnHandle h, XnDefeatPayload** out)
{
    void* raw = nullptr;
    XnStatus st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return st;                                 // 悬垂 ⇒ XN_STALE_HANDLE
    }
    XnStoreClass cls = XN_STORE_NONE;
    st = XnStore_ClassOf(partition, h, &cls);
    if (st != XN_OK) {
        return st;
    }
    if (cls != XN_STORE_GEOMSET) {
        return XN_BAD_PARAM;                       // 句柄不是本类槽位上的实体
    }
    XnDefeatPayload* payload = static_cast<XnDefeatPayload*>(raw);
    if (payload->magic != kDefeatMagic) {
        return XN_BAD_PARAM;                       // 句柄是几何集合实体，不是判定实体
    }
    *out = payload;
    return XN_OK;
}

// ── 解析生效判据（可空 / <= 0 ⇒ 取默认；不自动修正非法值）───────────────
//
// **非有限一律拒（rev5；调用方责任 ⇒ `XN_BAD_PARAM`）**：`NaN` / `±Inf` 是
// "**无法比较**"的值，**不是**"小于等于 0"——`NaN > 0.0` 为假 ⇒ 改前会**静默落到
// 缺省分支**（把调用方的垃圾值换成引擎缺省 ⇒ **静默钳制**，违反 AGENTS.md §3.3
// 「不自动修正」）；`−Inf` 同理（`-Inf > 0.0` 亦为假）。故把 `isfinite` 判据
// **提到**「`<= 0` 取默认」语义**之前**：判据（"非有限 ⇒ 拒"）与错误码
// （`XN_BAD_PARAM`）**都是既有的**，只是原先只在 `> 0` 分支内可达 ⇒ 本次**只补漏、
// 不改判据**（D-102 ①）。
//
// **有限但越界的值一律不拒**：`minFeatRadius <= 0` = "取 `toolREff`"、
// `apMin <= 0` = "取引擎默认"、`slenderMax <= 0` = "取默认 5"都是**合法**语义
// ⇒ 本处**只判非有限**，不越权加值域判据（D-94 的 `NA` 口径：不读 ⇒ 不判）。
XnStatus sResolveOpts(const XnDefeatOpts* opts, XnDefeatEff* out)
{
    if (!isfinite(opts->toolREff) || opts->toolREff <= 0.0) {
        return XN_BAD_PARAM;                       // 判据必须给出正的刀具有效半径
    }
    out->toolREff = opts->toolREff;
    if (!isfinite(opts->minFeatRadius)) {
        return XN_BAD_PARAM;                       // 非有限：不得静默取缺省
    }
    if (opts->minFeatRadius > 0.0) {
        if (opts->minFeatRadius < opts->toolREff) {
            return XN_BAD_PARAM;                   // 判据不得宽于刀具能力
        }
        out->minFeatRadius = opts->minFeatRadius;
    } else {
        out->minFeatRadius = opts->toolREff;       // 零留量：判据 = 刀具有效半径
    }
    if (!isfinite(opts->apMin)) {
        return XN_BAD_PARAM;                       // 非有限：不得静默取缺省
    }
    if (opts->apMin > 0.0) {
        out->apMin = opts->apMin;
    } else {
        out->apMin = kDefaultApMin;
    }
    if (!isfinite(opts->slenderMax)) {
        return XN_BAD_PARAM;                       // 非有限：不得静默取缺省
    }
    if (opts->slenderMax > 0.0) {
        out->slenderMax = opts->slenderMax;
    } else {
        out->slenderMax = kDefaultSlenderMax;
    }
    return XN_OK;
}

// ── 取本轮判定所用的有效容差（**唯一来源：XK 的有效容差**）───────────────
//
// 《04 篇》§3.3：容差只有一个来源，层内不得自行计算。有效容差由 XK 的容差
// 算子给出（全局与局部取 max，fuzzy 再乘系数）。本工程未接入 XK，故此处
// 如实降级——**不**用臆造值填出参。
// ── 取本轮判定所用的有效容差（**唯一来源：XK 的有效容差**）───────────────
//
// 《04 篇》§3.3：容差只有一个来源，层内不得自行计算。有效容差由 XK 的容差
// 算子给出（分区精度自带"分区自有覆盖 + 会话级回退"）。未链接 XK 时此处
// **如实降级**——**不**用臆造值填出参。
//
// **链接几何内核后**：经外部引用桥解回 XK 体 → 取该体所属 XK 分区的生效容差。
// 取不到时**如实上抛**（`XN_STALE_HANDLE` / `XN_WRONG_PARTITION` /
// `XN_PREP_FAULT`），**不**用默认值顶替（AGENTS.md §3.3）。
#ifdef XN_HAVE_XK
XnStatus sResolveTolEff(XnPartition* partition, XnHandle body, double* outTolEff)
{
    if (partition == nullptr || outTolEff == nullptr) {
        return XN_BAD_PARAM;
    }
    XnXRef ref;
    XkBody xkBody = 0u;
    const XnStatus st = XnGpResolveBody(partition, body, &ref, &xkBody);
    if (st != XN_OK) {
        return st;
    }
    return XnGpTolEff(&ref, outTolEff);
}

// ── 采集判定体的特征清单（**唯一的几何依赖环节**）────────────────────────
//
// 《04 篇》§2.2 的判定表，本实现覆盖**可由现有 XK 算子直接判定**的四类：
//   ① INFILLET / OUTFILLET：**解析圆柱面**（r == r2 ⇒ 柱面）⇒ 圆角；用"沿
//      外法向的反方向（进入材料）移动一步后与轴线的径向距离"区分**凹**
//      （内圆角：刀具进不去）与**凸**（外圆角：锐边不可保）。量化值 = 半径 ρ。
//   ② THINWALL：**成对平行平面**的间隙 < 2·R_eff ⇒ 薄壁；量化值 = 壁厚 t。
//   ③ STEP：**成对平行平面**的间隙 < A_p_min ⇒ 台阶；量化值 = 台阶高 h。
//   ④ SLOT：**平面面**自身的横向尺寸 < 2·R_eff ⇒ 窄槽；量化值 = 槽宽 w。
//
// **未覆盖的类别**：SLENDER（深径比 h/w）——需要"特征深度"这一量，而本层拿不
//    到可靠的深度方向（面的修剪域在 XK 侧无直接查询入口）；**不臆造**，故不
//    产出该类记录。判据本身（`sJudgeRec`）对全部六类都已完整实现，任何一类的
//    记录进来都按同一套算术判定。
//
// **识别与判定分离**（D-121 ④；兑现冻结头"记录含'可加工'者"）：**分类**只回答
//    "这是什么特征"（圆角 / 窄槽 / 薄壁 / 台阶），**判决**才回答"够不够得着"
//    （`sJudgeRec`）。故**不违规的特征也要记一条**：壁特征（成对平行平面）无论
//    间隙大小都记（间隙落在 STEP 档还是 THINWALL 档由《04 篇》§2.2 判定表的
//    阈值先后决定），"可达 / 不可达 / 不可分层"由 `sJudgeRec` 给 ⇒ 宿主能读到
//    **完整判定过程**（可达者也在报告里），`XN_DEFEAT_VERDICT_REACHABLE` 不再
//    是一个永远取不到的状态。改前只记违规特征 ⇒ `nRec` 恒等于违规数。
//
// **壁特征的量化口径**：每个平面面取其**最近**的平行面（间隙最小的那一对）——
//    最紧的那对才是该面的约束；改前的"首个配对胜出"会漏掉更紧的一对。间隙的
//    **量取**必须是两平面**面上一点之差沿法向的投影**（XK 解析面标架的原点
//    必在面上），**不是**"两个平面各自的有符号位置之差"（那两者都从各自平面
//    上的原点算起 ⇒ 恒 ≈ 0 ⇒ 每对平行面都被误判成"重合/退化"而跳过 ⇒
//    薄壁/台阶一条不产）。
//
// **窄槽判定先于壁判定**：槽面（横向尺寸 < 2·R_eff）已被认领 ⇒ 不再重复记
//    壁特征 ⇒ **既有窄槽记录逐字节不变**（改前窄槽排在壁判定之后，但壁判定
//    从未生效，故两者等价）。
//
// **输出按面下标升序**（确定性优先，《00 篇》P6：同一输入必得同一记录集）。
// **每个面至多一条记录**（圆角 / 窄槽 / 壁三选一）⇒ 记录数 ≤ 面数。
XnStatus sCollectFeatures(XnPartition* partition, XnHandle body, const XnDefeatEff& eff,
                          XnDefeatRec* recs, int32_t cap, XnDefeatScan* out,
                          XnPrepFault* faultOut)
{
    if (partition == nullptr || recs == nullptr || out == nullptr || cap < 0) {
        return sFail(XN_BAD_PARAM, faultOut, XN_PREPFAULT_OTHER);
    }
    // ① 解回 XK 体
    XnXRef ref;
    XkBody xkBody = 0u;
    XnStatus st = XnGpResolveBody(partition, body, &ref, &xkBody);
    if (st != XN_OK) {
        // 悬空 / 跨区 ⇒ **无体**；其余（几何桥的其它失败）⇒ 其它。
        return sFail(st, faultOut, sFaultOfHandle(st));
    }
    double tolEff = 0.0;
    st = XnGpTolEff(&ref, &tolEff);
    if (st != XN_OK) {
        // 取容差的跨 TU 胶水（`Prep.cpp`）的失败源只有两类：句柄/分区问题（**无体**）
        // 与"**容差非法**"（`!(tolEff > 0)` ⇒ `<= 0` 或 `NaN` ⇒ 段码 `XN_PREP_FAULT`）。
        const XnPrepFault fault = (st == XN_PREP_FAULT) ? XN_PREPFAULT_TOL_BAD
                                                          : sFaultOfHandle(st);
        return sFail(st, faultOut, fault);
    }
    // **有效容差非有限 ⇒ 拒（rev5；几何责任 ⇒ `XN_PREP_FAULT`）**：本函数用
    // `tolEff` 做**特征识别**的两处判据（锥面滤除 `fabs(r - r2) > tolEff`、
    // 重合/退化滤除 `!(gap > tolEff)`）——若它非有限，第二处的 `!(gap > NaN)`
    // **恒真** ⇒ **所有**成对平行平面都被当作"重合"跳过 ⇒ 薄壁/台阶**一条不产**
    // ⇒ 漏报 ⇒ 过切（D-98 方向判据）⇒ 一律拒（不夹值、不换缺省）。
    // **rev6**：失败分类带出 `XN_PREPFAULT_NONFINITE`（**几何责任**）。
    if (!isfinite(tolEff)) {
        return sFail(XN_PREP_FAULT, faultOut, XN_PREPFAULT_NONFINITE);
    }
    XkTol tol = XkTol_Default();
    st = XnGpAskTol(&ref, &tol);
    if (st != XN_OK) {
        return sFail(st, faultOut, sFaultOfHandle(st));
    }
    const double angTol = (tol.angular > 0.0) ? tol.angular : kDefaultAngTol;
    const double cosAng = cos(angTol);
    // ② 面清单
    int32_t nFace = 0;
    st = XnGpFaceList(xkBody, nullptr, 0, &nFace);
    if (st != XN_OK) {
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);   // 几何算子失败：无细分
    }
    if (nFace <= 0) {
        out->nFace = 0;
        out->nRec = 0;
        return XN_OK;
    }
    // ③ 逐面度量（面积 / 外法向 / 质心 / 自身尺度）
    XkTessParams params;
    st = XnGpTessParams(xkBody, &params);
    if (st != XN_OK) {
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);
    }
    XnArena* owned = nullptr;
    const XnStatus stArena = XnArena_Create(&owned, nullptr);
    if (stArena != XN_OK) {
        return sFail(stArena, faultOut, XN_PREPFAULT_OTHER);   // 配额不足 ⇒ XN_OOM
    }
    XkFace* faces = nullptr;
    XnGpFaceMetric* metric = nullptr;
    st = XN_ARENA_NEW(owned, XkFace, nFace, &faces);
    if (st == XN_OK) {
        st = XN_ARENA_NEW(owned, XnGpFaceMetric, nFace, &metric);
    }
    if (st == XN_OK) {
        int32_t nGot = 0;
        st = XnGpFaceList(xkBody, faces, nFace, &nGot);
        if (st == XN_OK && nGot != nFace) {
            st = XN_PREP_FAULT;                  // 面数与清单不一致：如实拒答
        }
    }
    if (st == XN_OK) {
        st = XnGpFaceMetrics(&params, faces, nFace, metric);
    }
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);
    }
    // ④ 逐面判别（先收集，再按面下标升序输出）
    //    每面最多一条记录（圆角类）——平面类的成对判定在 ⑤ 统一做。
    XnUnreachKind kindOf[/* 动态 */1];
    (void)kindOf;
    XnUnreachKind* kinds = nullptr;
    double* sizes = nullptr;
    st = XN_ARENA_NEW(owned, XnUnreachKind, nFace, &kinds);
    if (st == XN_OK) {
        st = XN_ARENA_NEW(owned, double, nFace, &sizes);
    }
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);
    }
    for (int32_t i = 0; i < nFace; ++i) {
        kinds[i] = XN_UNREACH_NONE;
        sizes[i] = 0.0;
    }
    // 平面面的法向与**面上一点**（供 ⑥ 的平行成对判定）
    // ⚠️ 存的是**面上一点**（XK 解析面标架的原点），不是"沿法向的位置"——
    //    后者对平面恒 ≈ 0（原点与质心都在面上）⇒ 两平面的间隙会被量成 0。
    double* planeN = nullptr;
    double* planeO = nullptr;
    int32_t* planeIdx = nullptr;
    st = XN_ARENA_NEW(owned, double, nFace * 3, &planeN);
    if (st == XN_OK) {
        st = XN_ARENA_NEW(owned, double, nFace * 3, &planeO);
    }
    if (st == XN_OK) {
        st = XN_ARENA_NEW(owned, int32_t, nFace, &planeIdx);
    }
    if (st != XN_OK) {
        XnArena_Destroy(owned);
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);
    }
    int32_t nPlane = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        XkSurf surf = 0u;
        const XkStatus stSurf = XkFace_AskSurf(faces[i], &surf);
        if (stSurf != XK_OK) {
            XnArena_Destroy(owned);
            return sFail(XnGpMapStatus(stSurf), faultOut, XN_PREPFAULT_OTHER);
        }
        XkVec3 origin;
        XkVec3 axis;
        XkVec3 refVec;
        origin.x = 0.0; origin.y = 0.0; origin.z = 0.0;
        axis.x = 0.0; axis.y = 0.0; axis.z = 0.0;
        refVec.x = 0.0; refVec.y = 0.0; refVec.z = 0.0;
        const XkStatus stFrame = XkAnalytic_AskFrame(surf, &origin, &axis, &refVec);
        if (stFrame != XK_OK) {
            continue;                             // 非解析曲面：本层不判别
        }
        // 点型：平面 / 椭圆（球类） / 抛物（柱锥）
        XkUvBox uv;
        uv.uMin = 0.0; uv.uMax = 0.0; uv.vMin = 0.0; uv.vMax = 0.0;
        uv.uPeriodic = 0; uv.vPeriodic = 0;
        const XkStatus stUv = XkSurf_AskUvBox(surf, &uv);
        if (stUv != XK_OK) {
            continue;
        }
        const double umid = 0.5 * (uv.uMin + uv.uMax);
        const double vmid = 0.5 * (uv.vMin + uv.vMax);
        XkSurfPointType ptype = XK_SURFPT_UNKNOWN;
        const XkStatus stType = XkSurf_AskPointType(surf, umid, vmid, &tol, &ptype);
        if (stType != XK_OK) {
            continue;                             // 退化点：本层不判别（不猜）
        }
        if (ptype == XK_SURFPT_PLANAR) {
            // 平面：记法向与**面上一点**（供 ⑥ 的平行成对判定量间隙）
            const double nx = axis.x;
            const double ny = axis.y;
            const double nz = axis.z;
            planeN[3 * nPlane + 0] = nx;
            planeN[3 * nPlane + 1] = ny;
            planeN[3 * nPlane + 2] = nz;
            // 标架原点**在平面上**（`XkPlane_Make` 的约定）⇒ 它是"面上一点"，
            // 用它量两平面的间隙（沿法向的投影）才是真间隙。
            planeO[3 * nPlane + 0] = origin.x;
            planeO[3 * nPlane + 1] = origin.y;
            planeO[3 * nPlane + 2] = origin.z;
            planeIdx[nPlane] = i;
            ++nPlane;
            continue;
        }
        if (ptype != XK_SURFPT_PARABOLIC) {
            continue;                             // 球类等：不是圆角
        }
        double r = 0.0;
        double r2 = 0.0;
        double half = 0.0;
        const XkStatus stParam = XkAnalytic_AskParams(surf, &r, &r2, &half);
        if (stParam != XK_OK || !(r > 0.0) || fabs(r - r2) > tolEff) {
            continue;                             // 锥面 / 非圆截面
        }
        // 凹 / 凸：沿外法向反向（进入材料）移动一步，比较与轴线的径向距离
        const double axLen = sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z);
        if (!(axLen > 0.0)) {
            continue;                             // 退化轴
        }
        const double ax = axis.x / axLen;
        const double ay = axis.y / axLen;
        const double az = axis.z / axLen;
        const double px = metric[i].center[0] - origin.x;
        const double py = metric[i].center[1] - origin.y;
        const double pz = metric[i].center[2] - origin.z;
        const double along = px * ax + py * ay + pz * az;
        const double rx = px - along * ax;
        const double ry = py - along * ay;
        const double rz = pz - along * az;
        const double dFace = sqrt(rx * rx + ry * ry + rz * rz);
        const double eps = r * 1e-3;
        const double qx = metric[i].center[0] - eps * metric[i].normal[0] - origin.x;
        const double qy = metric[i].center[1] - eps * metric[i].normal[1] - origin.y;
        const double qz = metric[i].center[2] - eps * metric[i].normal[2] - origin.z;
        const double alongQ = qx * ax + qy * ay + qz * az;
        const double sx = qx - alongQ * ax;
        const double sy = qy - alongQ * ay;
        const double sz = qz - alongQ * az;
        const double dIn = sqrt(sx * sx + sy * sy + sz * sz);
        kinds[i] = (dIn > dFace) ? XN_UNREACH_INFILLET : XN_UNREACH_OUTFILLET;
        sizes[i] = r;
    }
    // ⑤ 窄槽：平面面自身的横向尺寸 < 2·R_eff（《04 篇》§2.2 判定表"窄槽宽 w"）
    //    **先于壁判定**：槽面已被认领 ⇒ 不再重复记壁特征 ⇒ 既有窄槽记录
    //    逐字节不变（改前窄槽排在壁判定之后，但壁判定从未生效 ⇒ 等价）。
    for (int32_t p = 0; p < nPlane; ++p) {
        const int32_t i = planeIdx[p];
        if (kinds[i] != XN_UNREACH_NONE) {
            continue;
        }
        const double nx = planeN[3 * p + 0];
        const double ny = planeN[3 * p + 1];
        const double nz = planeN[3 * p + 2];
        int32_t axis = 0;
        double best = fabs(nx);
        if (fabs(ny) > best) {
            best = fabs(ny);
            axis = 1;
        }
        if (fabs(nz) > best) {
            best = fabs(nz);
            axis = 2;
        }
        // 横向（垂直于法向主轴）的两个方向上的尺寸
        double trans = 0.0;
        for (int32_t a = 0; a < 3; ++a) {
            if (a == axis) {
                continue;
            }
            const double e = metric[i].extent[a];
            if (e > trans) {
                trans = e;
            }
        }
        if (trans > 0.0 && trans < 2.0 * eff.toolREff) {
            kinds[i] = XN_UNREACH_SLOT;
            sizes[i] = trans;
        }
    }
    // ⑥ 薄壁 / 台阶：成对平行平面的间隙 ⇒ 壁特征（《04 篇》§2.2 判定表）
    //
    //    **每个平面面取其最近的平行面**（间隙最小的那一对）——最紧的那对才是
    //    该面的约束；改前的"首个配对胜出"会漏掉更紧的一对。
    //
    //    **间隙的量取**：两平面的**面上一点之差沿法向的投影**
    //    （= 两平行面之间的真实距离）。⚠️ 改前取的是"两个平面各自的沿法向
    //    位置之差"，而那两个位置都是从**各自平面上的原点**算的 ⇒ 两者恒 ≈ 0
    //    ⇒ 每对平行面都被当成"重合/退化"跳过 ⇒ **薄壁/台阶一条不产**
    //    （D-121 ⑤ 的根因）。
    //
    //    **分类只看间隙落在哪一档**（STEP 档 = 台阶 / THINWALL 档 = 薄壁），
    //    "够不够得着"由 `sJudgeRec` 判 ⇒ **不违规的壁也记一条**（可达者也在
    //    报告里 ⇒ 兑现冻结头"记录含'可加工'者"）。
    for (int32_t p = 0; p < nPlane; ++p) {
        const int32_t ip = planeIdx[p];
        if (kinds[ip] != XN_UNREACH_NONE) {
            continue;                               // 已被窄槽认领
        }
        const double nx = planeN[3 * p + 0];
        const double ny = planeN[3 * p + 1];
        const double nz = planeN[3 * p + 2];
        double nearest = 0.0;
        bool found = false;
        for (int32_t q = 0; q < nPlane; ++q) {
            if (q == p) {
                continue;
            }
            const double dot = nx * planeN[3 * q + 0] + ny * planeN[3 * q + 1] +
                               nz * planeN[3 * q + 2];
            if (fabs(dot) < cosAng) {
                continue;                           // 不平行
            }
            const double dx = planeO[3 * q + 0] - planeO[3 * p + 0];
            const double dy = planeO[3 * q + 1] - planeO[3 * p + 1];
            const double dz = planeO[3 * q + 2] - planeO[3 * p + 2];
            const double gap = fabs(dx * nx + dy * ny + dz * nz);
            if (!(gap > tolEff)) {
                continue;                           // 重合 / 退化
            }
            if (!found || gap < nearest) {
                nearest = gap;
                found = true;
            }
        }
        if (!found) {
            continue;                               // 无平行伙伴：不是壁特征
        }
        kinds[ip] = (nearest < eff.apMin) ? XN_UNREACH_STEP : XN_UNREACH_THINWALL;
        sizes[ip] = nearest;
    }
    // ⑥' 判据输入的非有限守卫（rev5；几何责任 ⇒ `XN_PREP_FAULT`）
    //
    // `size` 是**判据的直接输入**（`sJudgeRec` 的每一条比较都读它）⇒ 非有限 ⇒
    // 比较恒假 ⇒ 特征被判成"可达" ⇒ 漏报 ⇒ 过切 ⇒ 一律拒（只报错、不修正）。
    //
    // **既有采集判据能滤掉 NaN、却滤不掉 `+Inf`**：④ 的锥面滤除是
    // `fabs(r - r2) > tolEff`——若 `r` 与 `r2` **同时**为 `+Inf`，则
    // `fabs(Inf - Inf) = NaN` ⇒ `NaN > tolEff` 为假 ⇒ 滤除**失效** ⇒
    // `sizes[i] = +Inf` 被当成圆角尺寸产出；⑥ 的间隙 `gap` 同理（`fabs` 之后
    // 仍可能是 `+Inf`）⇒ 记录里会出现 `+Inf` 的量化尺寸 ⇒ 判据恒假 ⇒ 漏报。
    //
    // **置于任何记录落笔之前** ⇒ 失败时 `recs[]`（调用方可见的记录数组）
    // **逐字节未改写**（AGENTS.md §3.3）。
    for (int32_t i = 0; i < nFace; ++i) {
        if (kinds[i] == XN_UNREACH_NONE) {
            continue;                               // 无特征 ⇒ 无量化值
        }
        if (!isfinite(sizes[i])) {
            XnArena_Destroy(owned);
            // **rev6**：失败分类 = `XN_PREPFAULT_NONFINITE`（**几何责任**：
            // 量化尺寸来自 XK 的面度量）。
            return sFail(XN_PREP_FAULT, faultOut, XN_PREPFAULT_NONFINITE);
        }
    }
    // ⑦ 输出（按面下标升序）
    //    **不静默截断**：特征数超记录容量 ⇒ 如实报 `XN_OOM`（头契约的档位），
    //    **不产出实体**（调用方拿到的是错误码，不是一份"少判了几百处"的报告）
    //    且**不改写调用方出参**（AGENTS.md §3.3）。截断会让报告"少判了几百处"
    //    （漏检级错误），故宁可不判。
    //    **诊断消息用字面量**：`XnDiagRecord.msg` 是**借用视图**（本仓约定用
    //    字面量，动态文本无处安放）⇒ 需求数不进消息；本路径是**报错**不是
    //    **截断**，故"截断须置计数"的口径不适用。
    int32_t demand = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        if (kinds[i] != XN_UNREACH_NONE) {
            ++demand;
        }
    }
    if (demand > cap) {
        XnDiag_Record(XN_DIAG_ERROR, XN_OOM,
                      "去特征判定：特征数超出记录容量（2048 条）—— 如实报 OOM（不截断）");
        XnArena_Destroy(owned);
        return sFail(XN_OOM, faultOut, XN_PREPFAULT_OTHER);  // 记录数超配额：不截断（漏检级错误）
    }
    int32_t nRec = 0;
    for (int32_t i = 0; i < nFace; ++i) {
        if (kinds[i] == XN_UNREACH_NONE) {
            continue;
        }
        recs[nRec].kind = kinds[i];
        recs[nRec].elem = i;
        recs[nRec].size = sizes[i];
        recs[nRec].reqREff = 0.0;                // 由判定环节填充
        recs[nRec].at.x = metric[i].center[0];
        recs[nRec].at.y = metric[i].center[1];
        recs[nRec].at.z = metric[i].center[2];
        recs[nRec].tolEff = 0.0;                 // 由判定环节填充
        ++nRec;
    }
    out->nFace = nFace;
    out->nRec = nRec;
    XnArena_Destroy(owned);
    return XN_OK;
}
#else  // XN_HAVE_XK

// ── 降级桩：未接几何内核时**如实降级**，不臆造容差与特征 ──────────────────
//
// **诚实桩**：有效容差来自 XK 的有效容差算子，特征清单来自 XK 的面遍历与曲面
// 判别 ⇒ 无几何时本环节**如实降级**（`XN_NOT_IMPLEMENTED`），**不**用臆造值
// 填出参（AGENTS.md §3.4）。
XnStatus sResolveTolEff(XnPartition* partition, XnHandle body, double* outTolEff)
{
    (void)partition;
    (void)body;
    (void)outTolEff;
    return kHonestStub;                         // 缺 XK 的有效容差算子
}

XnStatus sCollectFeatures(XnPartition* partition, XnHandle body, const XnDefeatEff& eff,
                          XnDefeatRec* recs, int32_t cap, XnDefeatScan* out,
                          XnPrepFault* faultOut)
{
    (void)partition;
    (void)body;
    (void)eff;
    (void)recs;
    (void)cap;
    (void)out;
    // 诚实降级：**没有几何就没有细分** ⇒ 失败分类 = `XN_PREPFAULT_OTHER`
    //（"能力缺失"不是几何判据的失败原因，不套用任何细分分类）。
    return sFail(kHonestStub, faultOut, XN_PREPFAULT_OTHER);   // 缺 XK 的面遍历与特征识别
}

#endif  // XN_HAVE_XK

// ── 判定单条特征（《04 篇》§2.2 判定表；纯算术，不依赖几何内核）─────────
//
// 入参 rec 已带 kind / size / elem / at；本函数补齐 reqREff 与 tolEff，
// 并给出结论。判定一律在有效容差内进行：临界值按容差让开，避免浮点末位
// 差异把同一特征判成"可达"或"不可达"两种结论。
//
// **判决结论用公共枚举 `XnDefeatVerdict`**（rev3）：判决值直接进日志条目的
// `verdict` 字段 ⇒ 公共枚举是判决取值的**唯一真值源**（两处若类型不同就得靠整型
// 强转缝合，强转会掩盖"枚举域变了"这类契约漂移）。**rev5 起本函数返回状态码**，
// 判决由出参承载（公共枚举本身**一字未改**）。
//
// **判据自守：非有限一律拒（rev5；几何责任 ⇒ `XN_PREP_FAULT`）**——
// `size`（**XK** 给出的量化尺寸）与 `tolEff`（**XK** 的有效容差）是**比较的两端**：
// 任一非有限，该比较**恒假**（`NaN` 的任何比较都为假）⇒ 特征恒被判成"**可达**"
// ⇒ **漏报** ⇒ **过切**（D-98 的方向判据：漏报 = 过切）⇒ 必须拒。
// **只报错、绝不修正**：不夹值、不换缺省、不静默投影（AGENTS.md §3.3）。
//
// **返回类型由判决枚举改为状态码（rev5）**：非有限是**失败**而非判决 ⇒ 需要一条
// 错误通道把"拒绝"传回调用方；判决结论改由 `outVerdict` 承载（**公共枚举不变**，
// 判决取值域与逐条判定的算术**一字未改** ⇒ 合法路径的判决逐位不变）。
XnStatus sJudgeRec(XnDefeatRec* rec, const XnDefeatEff& eff, double tolEff,
                   XnDefeatVerdict* outVerdict, XnPrepFault* faultOut)
{
    if (!isfinite(rec->size) || !isfinite(tolEff)) {
        // **rev6**：失败分类 = `XN_PREPFAULT_NONFINITE`（**几何责任**：判据的两端
        // ——`rec->size` 与 `tolEff` ——都来自 XK）。
        return sFail(XN_PREP_FAULT, faultOut, XN_PREPFAULT_NONFINITE);
    }
    rec->tolEff = tolEff;
    rec->reqREff = 0.0;
    XnDefeatVerdict verdict = XN_DEFEAT_VERDICT_REACHABLE;
    switch (rec->kind) {
    case XN_UNREACH_INFILLET:
        // 内圆角：刀具半径必须 <= 圆角半径 ρ，否则刀具进不去
        rec->reqREff = rec->size;
        verdict = (rec->size < eff.minFeatRadius - tolEff) ? XN_DEFEAT_VERDICT_UNREACHABLE
                                                           : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_OUTFILLET:
        // 外圆角：锐边保留下限（缺口 ③：以 minFeatRadius 兼任）
        rec->reqREff = rec->size;
        verdict = (rec->size < eff.minFeatRadius - tolEff) ? XN_DEFEAT_VERDICT_UNREACHABLE
                                                           : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_STEP:
        // 台阶：约束是切深而非刀半径；低于最小切深即不可分层（颤振源）
        rec->reqREff = 0.0;
        verdict = (rec->size < eff.apMin - tolEff) ? XN_DEFEAT_VERDICT_UNLAYERABLE
                                                   : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_SLOT:
        // 窄槽：刀具直径必须 <= 槽宽 w
        rec->reqREff = 0.5 * rec->size;
        verdict = (rec->size < 2.0 * eff.toolREff - tolEff) ? XN_DEFEAT_VERDICT_UNREACHABLE
                                                             : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_SLENDER:
        // 深径比：size 承载比值 h/w（缺口 ⑤）
        rec->reqREff = eff.slenderMax;
        verdict = (rec->size > eff.slenderMax + tolEff) ? XN_DEFEAT_VERDICT_UNREACHABLE
                                                        : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_THINWALL:
        // 薄壁：两侧不可同时加工 ⇒ 刀半径 <= 壁厚的一半
        rec->reqREff = 0.5 * rec->size;
        verdict = (rec->size < 2.0 * eff.toolREff - tolEff) ? XN_DEFEAT_VERDICT_UNREACHABLE
                                                           : XN_DEFEAT_VERDICT_REACHABLE;
        break;
    case XN_UNREACH_NONE:
    default:
        verdict = XN_DEFEAT_VERDICT_REACHABLE;      // 哨兵不是有效记录
        break;
    }
    *outVerdict = verdict;
    return XN_OK;
}

}  // namespace

// ── 执行工艺去特征判定，建判定实体 ───────────────────────────────────────
//
// **失败分类的失败期通道（rev6）**：本入口多一个 `faultOut` 出参（可空）。**报告
// 承载不了失败分类**（`XnDefeatReport.fault` 只在成功路径被写 ⇒ 失败路径写它即
// 违反失败契约，17 篇 §3.1）⇒ 分类**只**经 `faultOut` 带出。**逐点映射**见每个
// 失败点的注释；`faultOut == nullptr` ⇒ 调用方不取分类 ⇒ 行为与既有完全一致。
//
// ⚠️ **既有守卫的判据与错误码一律不动**（D-102 ①）：本次**只加分类**，不改任何
//    判据、不改任何段码。
extern "C" XnStatus XnDefeat_Analyze(int32_t part, XnHandle body,
                                    const XnDefeatOpts* opts, XnHandle* out,
                                    XnPrepFault* faultOut)
{
    if (opts == nullptr || out == nullptr) {
        // 调用方根本没给判据 ⇒ **无原因可细分** ⇒ 其它。
        return sFail(XN_BAD_PARAM, faultOut, XN_PREPFAULT_OTHER);
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnDefeatOpts))) {
        return sFail(XN_BAD_PARAM, faultOut, XN_PREPFAULT_OTHER);  // 绝不静默按旧布局解释
    }
    if (part < 0) {
        return sFail(XN_BAD_PARAM, faultOut, XN_PREPFAULT_OTHER);  // 分区号非负
    }
    XnPartition* partition = nullptr;
    XnStatus st = sResolvePartition(part, &partition);
    if (st != XN_OK) {
        // 跨区引用 ⇒ **无体**（引用不在本区）；其余（线程未绑定分区等）⇒ 其它。
        return sFail(st, faultOut, sFaultOfHandle(st));
    }
    // 判定体必须仍然活着：悬垂 ⇒ XN_STALE_HANDLE，跨区 ⇒ XN_WRONG_PARTITION
    void* bodyRaw = nullptr;
    st = XnStore_Lookup(partition, body, &bodyRaw);
    if (st != XN_OK) {
        return sFail(st, faultOut, XN_PREPFAULT_NO_BODY);   // 句柄悬空 / 跨区
    }
    XnDefeatEff eff = XnDefeatEff{};
    st = sResolveOpts(opts, &eff);
    if (st != XN_OK) {
        // **调用方给的判据非法**（`toolREff <= 0` / `minFeatRadius` 与刀具能力冲突
        // / 判据非有限）⇒ **容差非法**（调用方责任；错误码 `XN_BAD_PARAM` **不动**，
        // D-102 ①）。
        return sFail(st, faultOut, XN_PREPFAULT_TOL_BAD);
    }
    // ── **逐条判定日志（`keepLog`）真的被消费**（rev2，D-61 死选项组）──────
    //
    // 头注："非 0 = 保留逐条判定日志（可审计，默认关）"。此前该字段**只被写、
    // 从不被读** ⇒ 调用方承诺"要审计轨迹"却拿不到任何轨迹。本层据此：
    // ① **审计决定入库**：非 0 时发一条诊断（诊断通道是"面向开发与审计"的结构化
    //    记录通道，见 `Core/Diag.h` 文件头）⇒ 宿主可观测"逐条判定日志已启用"；
    // ② **轨迹落进本层已有的簿记**：日志区随判定实体**一次性分配**（定容，不引入
    //    动态内存），逐条判定时按序写入（与记录同序、一一对应）⇒ 审计者可查
    //    "第 i 条特征判成了什么"；③ `keepLog == 0` 时日志区**根本不存在**
    //    （载荷字节数更小 ⇒ 占用可观测），且不发诊断。
    const int32_t keepLog = opts->keepLog;
    if (keepLog != 0) {
        XnDiag_Record(XN_DIAG_INFO, XN_OK,
                      "去特征判定：逐条判定日志已启用（keepLog != 0）");
    }
    // 有效容差：唯一来源是 XK。取不到即如实降级，**不建实体**——
    // 建了又废会留下一个语义空洞的判定实体，且实体表的载荷不归还。
    double tolEff = 0.0;
    st = sResolveTolEff(partition, body, &tolEff);
    if (st != XN_OK) {
        // 失败源：① 句柄/分区问题 ⇒ **无体**；② **容差非法**（取容差的跨 TU 胶水判
        // `!(tolEff > 0)` ⇒ `<= 0` 或 `NaN`）⇒ `XN_PREPFAULT_TOL_BAD`；③ 无 XK
        // 构型的诚实降级 `XN_NOT_IMPLEMENTED` 等 ⇒ **其它**。
        const XnPrepFault fault = (st == XN_PREP_FAULT) ? XN_PREPFAULT_TOL_BAD
                                                          : sFaultOfHandle(st);
        return sFail(st, faultOut, fault);
    }
    // **有效容差非有限 ⇒ 拒（rev5；几何责任 ⇒ `XN_PREP_FAULT`）**：容差是**每一条**
    // 判据比较的"让开量"（`size < 判据 - tolEff`）⇒ 它非有限则**每条比较恒假**
    // ⇒ 所有特征都被判成"可达" ⇒ 漏报 ⇒ 过切（D-98 方向判据）⇒ 一律拒。
    // **置于建实体之前** ⇒ 失败时**无分配、无落笔**，`*out` 逐字节未改写。
    // **rev6**：失败分类 = `XN_PREPFAULT_NONFINITE`（**几何责任**）——本波的核心
    // 交付：调用方据此知道"是几何的数坏了"，而不是笼统的 `XN_PREP_FAULT`。
    if (!isfinite(tolEff)) {
        return sFail(XN_PREP_FAULT, faultOut, XN_PREPFAULT_NONFINITE);
    }
    // 建实体：载荷一次性分配（定容记录数组 + 可选的定容日志区）
    const int32_t logCap = (keepLog != 0) ? kDefeatMaxLogs : 0;
    const int64_t logBytes = static_cast<int64_t>(logCap) *
                             static_cast<int64_t>(sizeof(XnDefeatLogEntry));
    const int64_t payloadBytes = static_cast<int64_t>(sizeof(XnDefeatPayload)) + logBytes;
    XnHandle h = XN_HANDLE_NULL;
    st = XnStore_Create(partition, XN_STORE_GEOMSET, payloadBytes, &h);
    if (st != XN_OK) {
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);   // 配额不足 ⇒ XN_OOM
    }
    void* raw = nullptr;
    st = XnStore_Lookup(partition, h, &raw);
    if (st != XN_OK) {
        return sFail(st, faultOut, XN_PREPFAULT_OTHER);
    }
    XnDefeatPayload* payload = static_cast<XnDefeatPayload*>(raw);
    payload->magic  = kDefeatMagic;
    payload->nRec   = 0;
    payload->nLog   = 0;
    payload->logs   = (logCap > 0)
        ? reinterpret_cast<XnDefeatLogEntry*>(reinterpret_cast<char*>(raw) +
                                              sizeof(XnDefeatPayload))
        : nullptr;
    payload->report = XnDefeatReport{};
    payload->report.structSize    = static_cast<int32_t>(sizeof(XnDefeatReport));
    payload->report.fault         = XN_PREPFAULT_OK;
    payload->report.body          = body;
    payload->report.tolEff        = tolEff;
    payload->report.toolREff      = eff.toolREff;
    payload->report.minFeatRadius = eff.minFeatRadius;

    // 采集特征清单（几何依赖环节）
    XnDefeatScan scan = XnDefeatScan{};
    st = sCollectFeatures(partition, body, eff, payload->recs, kDefeatMaxRecs, &scan,
                          faultOut);
    if (st != XN_OK) {
        (void)XnStore_Destroy(partition, h);       // 回收槽位，不留空洞实体
        return st;                                 // 分类已由 sCollectFeatures 写入
    }
    if (scan.nRec < 0 || scan.nRec > kDefeatMaxRecs) {
        (void)XnStore_Destroy(partition, h);
        return sFail(XN_OOM, faultOut, XN_PREPFAULT_OTHER);   // 记录数组超出配额
    }
    // 逐条判定（按索引升序，确定性遍历）
    int32_t nUnreach = 0;
    int32_t nUnlayerable = 0;
    for (int32_t i = 0; i < scan.nRec; ++i) {
        XnDefeatVerdict verdict = XN_DEFEAT_VERDICT_REACHABLE;
        st = sJudgeRec(&payload->recs[i], eff, tolEff, &verdict, faultOut);
        if (st != XN_OK) {
            // 判据输入非有限 ⇒ 拒：**回收槽位**，不留半成品实体 ⇒ 失败时调用方
            // 看不到任何报告 / 记录 / 日志（`XnDefeat_Ask*` 无实体可读），
            // 且 `*out` **未写**（逐字节未改写，AGENTS.md §3.3）。
            (void)XnStore_Destroy(partition, h);
            return st;                             // 分类已由 sJudgeRec 写入
        }
        if (verdict == XN_DEFEAT_VERDICT_UNREACHABLE) {
            ++nUnreach;
        } else if (verdict == XN_DEFEAT_VERDICT_UNLAYERABLE) {
            ++nUnlayerable;
        }
        // 逐条判定日志（`keepLog != 0` 时才有日志区）：与记录**同序、一一对应**，
        // 补上"判成了什么"这段判决轨迹（记录本身只给"判了什么"）。
        if (payload->logs != nullptr) {
            XnDefeatLogEntry* entry = &payload->logs[i];
            entry->elem      = payload->recs[i].elem;
            entry->kind      = payload->recs[i].kind;
            entry->verdict   = verdict;
            entry->reserved0 = 0;
            entry->size      = payload->recs[i].size;
            entry->reqREff   = payload->recs[i].reqREff;
            entry->tolEff    = payload->recs[i].tolEff;
            payload->nLog    = i + 1;
        }
    }
    payload->nRec                 = scan.nRec;
    payload->report.nRec          = scan.nRec;
    payload->report.nUnreach      = nUnreach;
    payload->report.nUnlayerable  = nUnlayerable;
    payload->report.nFace         = scan.nFace;

    *out = h;
    // **rev6**：成功路径也写分类（"没失败"是一条有用的信息）⇒ `XN_PREPFAULT_OK`。
    if (faultOut != nullptr) {
        *faultOut = XN_PREPFAULT_OK;
    }
    return XN_OK;
}

// ── 读取去特征判定汇总 ───────────────────────────────────────────────────
extern "C" XnStatus XnDefeat_Ask(XnHandle h, XnDefeatReport* out)
{
    if (out == nullptr ||
        out->structSize != static_cast<int32_t>(sizeof(XnDefeatReport))) {
        return XN_BAD_PARAM;
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    *out = payload->report;                        // 值拷贝（无指针成员）
    return XN_OK;
}

// ── 取判定记录清单（两段式）─────────────────────────────────────────────
extern "C" XnStatus XnDefeat_AskRecs(XnHandle h, XnDefeatRec* buf, int32_t cap,
                                    int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;                       // 有容量却无缓冲：调用方写错了
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;                                 // 失败不写 *n（17 篇 §3.1 主表）
    }
    const int32_t need = payload->nRec;
    if (cap < need) {
        *n = need;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < need; ++i) {
        buf[i] = payload->recs[i];
    }
    *n = need;
    return XN_OK;
}

// ── 取逐条判定判决轨迹（两段式；`keepLog` 的读出口）────────────────────────
//
// 失败契约**逐条对齐** `XnDefeat_AskRecs`（17 篇 §3.1 主表）：除 `XN_OVERFLOW` 外
// 的一切失败**不写** `*n` 与 `buf`；`*n` 只在 `XN_OK` / `XN_OVERFLOW` 时有意义；
// **判码在前、读 `*n` 在后**。
//
// **`keepLog == 0` 不是错误**：该实体**根本不含**日志区（载荷更小 ⇒ 占用可观测）
// ⇒ 返回 `XN_OK` 且 `*n = 0`（`buf` 不写）。把"没开日志"报成错误，会让调用方
// 无法区分"没请求轨迹"与"轨迹为空"。
//
// 条目与 `XnDefeat_AskRecs` 的记录**同序、一一对应**（`logs[i].elem == recs[i].elem`）
// ⇒ 审计者可用同一 `elem` 关联两者。
extern "C" XnStatus XnDefeat_AskLogs(XnHandle h, XnDefeatLogEntry* buf, int32_t cap,
                                     int32_t* n)
{
    if (n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;                       // 有容量却无缓冲：调用方写错了
    }
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;                                 // 失败不写 *n（17 篇 §3.1 主表）
    }
    // `keepLog == 0` ⇒ 日志区不存在 ⇒ 需求数为 0（"没有轨迹"不是错误）
    const int32_t need = (payload->logs != nullptr) ? payload->nLog : 0;
    if (cap < need) {
        *n = need;                                 // 溢出必须写需求数
        return XN_OVERFLOW;
    }
    for (int32_t i = 0; i < need; ++i) {
        buf[i] = payload->logs[i];
    }
    *n = need;
    return XN_OK;
}

// ── 校核给定刀具能否加工该判定所覆盖的特征 ─────────────────────────────
extern "C" XnStatus XnDefeat_CheckTool(XnHandle h, XnHandle tool)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 刀具的"有效角半径"由 L2 拥有（磨损计入径向膨胀），本层**不重算**——
    // 各层各算一份是同一判据分散到 N 份的典型（《00 篇》P3 要防的事）。
    const XnStatus chk = XnTool_CheckFeature(tool, payload->report.minFeatRadius);
    if (chk == XN_OK || chk == XN_PREP_TOO_FINE) {
        return chk;                                // 段归属与刀具库保持一致
    }
    if (chk == XN_STALE_HANDLE) {
        return XN_TOOL_FAULT;                      // 头契约：刀具句柄悬空 ⇒ TOOL 段
    }
    return chk;
}

// ── 删除去特征判定实体 ───────────────────────────────────────────────────
extern "C" XnStatus XnDefeat_Delete(XnHandle h)
{
    XnPartition* partition = nullptr;
    XnStatus st = sCurrentPartition(&partition);
    if (st != XN_OK) {
        return st;
    }
    XnDefeatPayload* payload = nullptr;
    st = sLookupDefeat(partition, h, &payload);
    if (st != XN_OK) {
        return st;
    }
    // 不级联：本实体只是判定结果，删除它不影响零件几何
    return XnStore_Destroy(partition, h);
}
