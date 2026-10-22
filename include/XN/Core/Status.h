/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Status.h
 *  模块:   core（L0 底座） / status（错误码）
 *  职责:   全引擎统一错误码定义与字符串化（`txt/XN/01_工程与代码规范.md §6`）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **错误码即契约**：错误码在公共头定义、编号永不复用（Parasolid ifails 经验）。
 *      调用方把错误码当稳定 ABI，故只能追加、不可改值——新增码追加到所属模块段
 *      （`XN_SEG_*`）的**末尾**；插件与行业域组件的扩展码走预留段 `XN_SEG_EXT`。
 *
 *      **分段编码便于诊断路由**：高 16 位是模块段（Core/Math/Strategy/Post…），
 *      低 16 位是段内序号；诊断层据此把错误路由到对应模块的诊断回调，不必维护
 *      一张横跨 12 层、200+ 码的巨大 switch 表。
 *
 *      **核心零异常**（`00 篇 §2` P4）：所有可失败 API 返回 `XnStatus`，出参后置。
 *      错误码附带严重级（none/mild/serious/fatal，PK_ERROR severity 四级对标）。
 *      CAM 引擎的 fatal 语义比几何内核更重——**fatal 意味着残料模型与刀路状态
 *      均不可信**，不得继续产出 NC；处置方式是**丢弃该 Arena 并重建上下文**
 *      （当前回滚粒度即 Arena 整体重置，见 `Mem.h`；细粒度 Mark/Delta 随
 *      Session 层在阶段二落地，见《20_接口先行与头文件冻结计划.md》）。
 *
 *      **CAM 特有的错误语义**：本引擎的错误码须能回答"这会不会毁掉工件"，
 *      因此在通用段之外专设 `XN_TOOL_*` 与 `XN_SIM_GOUGE_*` 两族——前者指刀具
 *      过载/折断风险，后者指已检出的过切（Gouge）。它们不是"失败"，而是**已成功
 *      执行但带安全告警**，故其严重级为 MILD/SERIOUS 而非 FATAL。
 *------------------------------------------------------------------------------
 *  依赖:   无（L0 最底层，仅标准整型）
 *  导出:   XnStatus、XnSeverity、XnPrepFault、XnOK / XN_SUCCEEDED 宏、
 *          XnStatus_Text、XnStatus_Severity、XnStatus_Layer、XnPrep_FaultText
 *  不变量: 0 == XN_OK；模块段内序号单调递增不复用；fatal 码集固定
 *  线程:   immutable（纯查表，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  `XnPrepFault` **只追加** `XN_PREPFAULT_NONFINITE = 8`
 *                    （判据输入非有限：几何度量 / 有效容差为 NaN / ±Inf——**几何
 *                    责任**）。既有值 0..7 **一个不动** ⇒ 对既有调用方零破坏。
 *                    用途：0.2.0 清单第 9 项"去特征**失败分类**带出"的**失败期
 *                    通道**——失败分类**不能**由 `XnDefeatReport.fault` 承载（报告
 *                    只在成功路径被写 ⇒ 失败路径写它即违反失败契约，17 篇 §3.1）
 *                    ⇒ 必须经**专门出参**带出（`XnDefeat_Analyze` 的 `faultOut`）。
 *                    **文本表已同步**：`XnPrep_FaultText` 的登记表
 *                    （`src/Core/Status.cpp`）**已加一行** `XN_PREPFAULT_NONFINITE`
 *                    ⇒ 新值返回**登记短名**（不再是未登记哨兵串）；**既有 8 行的
 *                    文本一个未改**（查表按值比对、不按序号 ⇒ 追加行零破坏）。
 *      2026-10-13  rev2  `XN_MAKE_STATUS` 的 C++ 侧改用 `static_cast`
 *                    （契约测试实跑才暴露的潜伏缺陷，见该宏处注记）；
 *                    补 `XnPrepFault` 段失败枚举（L4 跨头共用，C 不能前向声明
 *                    enum，故下沉 L0 —— XK 对 `XkFeatFault` 做过同一裁决）
 *      2026-10-12  rev1  初版（阶段一：Core 底座契约冻结）
 *============================================================================*/
#ifndef XN_CORE_STATUS_H
#define XN_CORE_STATUS_H

#include <stdint.h>
/* `NULL` 是全引擎最基础的 C 记号，而本头是**所有公共头的传递底座**。
 * 在此一次性保证"凡见本头即见 NULL"，避免依赖编译器的传递包含
 * （clang + libstdc++ 不再传递 MSVC/MinGW 传递的 <stddef.h>）。 */
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/// 错误码（32 位：高 16 位模块段 + 低 16 位段内序号）[STABLE]
/// 约定：0 恒为成功；非 0 由 `XN_MAKE_STATUS(seg, no)` 组装
typedef int32_t XnStatus;

/// 严重级（对齐 Parasolid PK_ERROR severity 四级）[STABLE]
typedef enum XnSeverity {
    XN_SEV_NONE    = 0,  ///< 无错误（仅 XN_OK 使用）
    XN_SEV_MILD    = 1,  ///< 可忽略的降级：近似回退、未实现、已检出的工艺告警
    XN_SEV_SERIOUS = 2,  ///< 操作失败：残料模型与刀路已回滚到操作前状态（默认级别）
    XN_SEV_FATAL   = 3   ///< 引擎状态不可信：残料模型/刀路/机床解均须作废并回滚
} XnSeverity;

/* ───────────────────────────────────────────────────────────────────────────
 * 模块段宏（错误码高 16 位）
 * 说明：段号与 `00 篇 §3` 的 L0–L11 分层一一对应，便于诊断按层路由；
 *       段号一旦发布即固定，新增模块追加段号、不得重排。
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_SEG_CORE      0x0000  ///< L0 Core 底座
#define XN_SEG_MATH      0x0001  ///< L1 CAM 数学内核
#define XN_SEG_TOOL      0x0002  ///< L2 刀具库
#define XN_SEG_MACHINE   0x0003  ///< L3 机床模型
#define XN_SEG_PREP      0x0004  ///< L4 几何准备
#define XN_SEG_SETUP     0x0005  ///< L5 工艺建模
#define XN_SEG_STRATEGY  0x0006  ///< L6 刀路策略
#define XN_SEG_MOTION    0x0007  ///< L7 运动合成
#define XN_SEG_IK        0x0008  ///< L8 机床运动学
#define XN_SEG_SIM       0x0009  ///< L9 仿真与验证
#define XN_SEG_POST      0x000A  ///< L10 后处理
#define XN_SEG_PLAN      0x000B  ///< L11 工艺规划
#define XN_SEG_IO        0x000C  ///< L12 数据交换（XNFormat / CL / 工程文件）
#define XN_SEG_EXT       0x0FFF  ///< 扩展保留段（插件 / 行业域组件）

/* 跨语言转换助手：C 侧 C 风格、C++ 侧 static_cast。[INTERNAL]
 *
 * **为什么需要它**（2026-10-13 实测教训）：本仓的核心头是 `extern "C"` 双语言契约，
 * 宏里必须用 C 风格转换才能在 C 侧编译；但 C++ 侧开了 `-Wold-style-cast -Werror`，
 * 宏**一旦被实际展开**就编译失败。
 * ⇒ 凡是"必须同时支持 C 与 C++ 的宏"，一律用本助手，不要直接写 `(T)(v)`。
 * ⚠️ 潜伏性：骨架期若没人使用该宏，编译器**根本不会展开**，缺陷不显形——
 *   是契约测试（真的会去组装错误码与句柄）把它引爆的。
 */
#ifdef __cplusplus
#define XN_CAST(T, v) static_cast<T>(v)
#else
#define XN_CAST(T, v) ((T)(v))
#endif

/* 组装错误码：高 16 位段号 + 低 16 位序号（段内序号只追加不复用）
 *
 * ⚠️ **rev2：C++ 侧改用 `XN_CAST`**（2026-10-13，契约测试 `TestMacros.cpp`
 * 实跑时暴露）。初版两侧都用 C 风格转换 `(int32_t)(seg)`，在 C 侧合法，
 * 但宏**一旦被实际展开**就会命中 `-Wold-style-cast`，而本仓 `-Werror`。
 */
#define XN_MAKE_STATUS(seg, no)                                          \
    (XN_CAST(int32_t, XN_CAST(int32_t, seg) << 16) | XN_CAST(int32_t, no))

/* ───────────────────────────────────────────────────────────────────────────
 * 通用错误码（Core 段）
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_OK                    (XN_CAST(XnStatus, 0))  ///< 成功（唯一为 0 的码）

/** 判定状态码是否成功。[STABLE]
 *
 *  @note 用法纪律：**必须先判码、再读出参**。跳过判码直接读 `*n` / `*out` 读到
 *        的是调用方自己的栈残值（实测中哨兵 0xCDCDCDCD 曾被当作分配长度）。
 *        见《17 篇 §3.1》两段式失败契约。
 */
#define XN_SUCCEEDED(st)         (((st) == XN_OK))  ///< 成功判定宏

#define XN_BAD_PARAM             XN_MAKE_STATUS(XN_SEG_CORE, 1)   ///< 参数非法（含空指针/越界）
#define XN_OOM                   XN_MAKE_STATUS(XN_SEG_CORE, 2)   ///< 内存不足或超出 Arena 配额
#define XN_STALE_HANDLE          XN_MAKE_STATUS(XN_SEG_CORE, 3)   ///< 句柄悬空（世代号不匹配）
#define XN_WRONG_PARTITION       XN_MAKE_STATUS(XN_SEG_CORE, 4)   ///< 跨分区引用
#define XN_NOT_IMPLEMENTED       XN_MAKE_STATUS(XN_SEG_CORE, 5)   ///< 未实现（骨架期显式声明，MILD 级）
#define XN_OVERFLOW              XN_MAKE_STATUS(XN_SEG_CORE, 6)   ///< 容量或数值溢出
#define XN_LICENSE               XN_MAKE_STATUS(XN_SEG_CORE, 7)   ///< 授权缺失或超出配额
#define XN_CANCELLED             XN_MAKE_STATUS(XN_SEG_CORE, 8)   ///< 宿主经取消回调中止

/* ───────────────────────────────────────────────────────────────────────────
 * 数学段错误码（L1）
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_MATH_SINGULAR         XN_MAKE_STATUS(XN_SEG_MATH, 1)   ///< 奇异：零向量归一化/矩阵不可逆/退化刀轴
#define XN_MATH_NO_CONVERGE      XN_MAKE_STATUS(XN_SEG_MATH, 2)   ///< 迭代不收敛（刀轴优化/投影/牛顿）
#define XN_MATH_SELF_INTERSECT   XN_MAKE_STATUS(XN_SEG_MATH, 3)   ///< 自交（螺旋半径/摆线幅度非法）
#define XN_MATH_DEGENERATE       XN_MAKE_STATUS(XN_SEG_MATH, 4)   ///< 退化几何（零长/零半径/零曲率）

/* ───────────────────────────────────────────────────────────────────────────
 * 刀具段错误码（L2）—— 兼作**工艺安全告警**通道
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_TOOL_FAULT            XN_MAKE_STATUS(XN_SEG_TOOL, 1)   ///< 刀具定义非法（**本段暂无子分类枚举**——见 23 篇 D-169 ①）
#define XN_TOOL_OVERLOAD         XN_MAKE_STATUS(XN_SEG_TOOL, 2)   ///< 过载：切削参数超出刀具额定（MILD）
#define XN_TOOL_FRACTURE_RISK    XN_MAKE_STATUS(XN_SEG_TOOL, 3)   ///< 崩刀风险：切深/切宽/悬伸比超限（MILD）

/* ───────────────────────────────────────────────────────────────────────────
 * 机床段错误码（L3）
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_MACH_UNKNOWN          XN_MAKE_STATUS(XN_SEG_MACHINE, 1) ///< 机床型号未登记
#define XN_MACH_TOPO_BAD         XN_MAKE_STATUS(XN_SEG_MACHINE, 2) ///< 运动链定义非法（环数/轴向不闭合）
/* **⚠️ `XN_MACH_LIMIT` 的语义边界（0.3.0 A18 修订；宿主须知）**
 *
 *   **本码在公共面上同时覆盖「不可达」与「超限」**⇒ **宿主侧分不开这两种情形**
 *   （IK 层不区分：候选集里找不到解与「解超行程」共用本码；见
 *   `src/IK/Inverse.cpp` 的「不可达与超限共用同一 XnStatus」处）。
 *
 *   ⇒ **宿主只可断言「返回码由失败转成功」，不可断言「原本几何不可达」。**
 *
 *   **为什么现在写清**：0.3.0 的 A18（IK 求解次序重排 ＋「结构性 no-op」判据）
 *   使**一批**此前报本码的目标**变为可解**（实测：跨 11 个族共 **98** 例由
 *   `XN_MACH_LIMIT` 转 `XN_OK`）⇒ 「本码 ⇒ 几何不可达」这条推断**不再成立**
 *   ⇒ 这些目标原本是**几何不可达**、还是**求解次序/候选生成器的缺口**，**成因
 *   未定** ⇒ **宿主不得据本码改刀路策略**（那会把「候选集里找不到」当成
 *   「机床做不到」）。
 *
 *   **本码的取值不变**（`XN_MAKE_STATUS(XN_SEG_MACHINE, 3)`）⇒ 零 ABI。 */
#define XN_MACH_LIMIT            XN_MAKE_STATUS(XN_SEG_MACHINE, 3)  ///< 超出行程/转速/扭矩限位（**亦含「不可达」**；口径见上）
#define XN_MACH_NO_TOOL          XN_MAKE_STATUS(XN_SEG_MACHINE, 4)  ///< 刀库中无所需刀具
#define XN_MACH_AXIS_LOCK        XN_MAKE_STATUS(XN_SEG_MACHINE, 5)  ///< 运动学奇异（轴锁死/滚翻）

/* ───────────────────────────────────────────────────────────────────────────
 * 几何准备段错误码（L4）
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_PREP_FAULT            XN_MAKE_STATUS(XN_SEG_PREP, 1)  ///< 几何准备失败（原因见 XnPrepFault 出参）
#define XN_PREP_UNSEWN           XN_MAKE_STATUS(XN_SEG_PREP, 2)  ///< 缝合失败：开口/自交/容差超限
#define XN_PREP_TOO_FINE         XN_MAKE_STATUS(XN_SEG_PREP, 3)  ///< 特征小于刀具半径，无法加工

/* ───────────────────────────────────────────────────────────────────────────
 * 刀路策略段错误码（L6）—— CAM 的主战场
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_STRAT_FAULT           XN_MAKE_STATUS(XN_SEG_STRATEGY, 1)  ///< 策略执行失败（原因见 XnStratFault 出参）
#define XN_STRAT_EMPTY_REGION    XN_MAKE_STATUS(XN_SEG_STRATEGY, 2)  ///< 加工区域为空（无材料可去除）
#define XN_STRAT_GOUGE_PREDICT   XN_MAKE_STATUS(XN_SEG_STRATEGY, 3)  ///< 策略自检预判过切（MILD，可继续）
#define XN_STRAT_UNREACHABLE     XN_MAKE_STATUS(XN_SEG_STRATEGY, 4)  ///< 区域不可达（刀具半径/夹具/余量不足）
#define XN_STRAT_TOL_NOT_MET     XN_MAKE_STATUS(XN_SEG_STRATEGY, 5)  ///< 离散公差无法满足（要求严于几何能力）

/* ───────────────────────────────────────────────────────────────────────────
 * 仿真段错误码（L9）—— **过切检测是成功执行并报告告警**，不是失败
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_SIM_FAULT             XN_MAKE_STATUS(XN_SEG_SIM, 1)   ///< 仿真执行失败（原因见 XnSimFault 出参）
#define XN_SIM_GOUGE_FOUND       XN_MAKE_STATUS(XN_SEG_SIM, 2)   ///< 检出过切（工件/夹具），严重级 SERIOUS
#define XN_SIM_CLASH_FOUND       XN_MAKE_STATUS(XN_SEG_SIM, 3)   ///< 检出碰撞（刀具/刀柄/主轴头）
#define XN_SIM_STOCK_EXHAUSTED   XN_MAKE_STATUS(XN_SEG_SIM, 4)   ///< 残料模型耗尽：剩余材料低于最小可加工厚度

/* ───────────────────────────────────────────────────────────────────────────
 * 后处理段错误码（L10）—— 工业痛点区，错误码须足够细以定位 Post 缺陷
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_POST_FAULT            XN_MAKE_STATUS(XN_SEG_POST, 1)   ///< 后处理失败（原因见 XnPostFault 出参）
#define XN_POST_DIALECT_UNKNOWN  XN_MAKE_STATUS(XN_SEG_POST, 2)   ///< 控制器方言未登记
#define XN_POST_MACRO_ERROR      XN_MAKE_STATUS(XN_SEG_POST, 3)   ///< 用户宏运行期错误
#define XN_POST_UNREPRESENTABLE  XN_MAKE_STATUS(XN_SEG_POST, 4)   ///< 控制器无法表达该运动（如无五轴能力）

/* ── 结构化段失败：按 L4/L9/L10 分族，各自的失败分类见对应层 ─────────────────
 * **为什么段失败枚举住在 L0 而不是各层**（2026-10-13 裁决，XK 先例）：
 * C **不能前向声明 enum**。L4 的 `GeomPrep/{Stock,Defeature,Prep}.h` 都要在入口签名里
 * **按值**引用 `XnPrepFault`；若它留在 `GeomPrep/GeomSet.h`，其余三头就得 include
 * 它——而这会在两种情况下出错：① 同层跨目录 include 被 depscan D003 判红；
 * ② 即使同目录合法，也会让"几何集合"头莫名承担"段失败枚举"的职责，语义错位。
 * XK 当年为 `XkFeatFault` 做过**完全相同**的裁决并下沉到 Status.h（见其注记）。
 * 故：`XnPrepFault` 下沉 L0，与同族内核 XK 的 `XkFeatFault`（**那是 XK 的符号，
 * 不是本仓的**）处置方式一致；**枚举值即 ABI，只可追加**。
 * ──────────────────────────────────────────────────────────────────────── */

/** L4 几何准备段的结构化失败分类（`XN_PREP_FAULT` 的原因出参）。[STABLE] */
typedef enum XnPrepFault {
    XN_PREPFAULT_OK             = 0,  ///< 无失败
    XN_PREPFAULT_NO_BODY        = 1,  ///< 输入体缺失或句柄悬空
    XN_PREPFAULT_TOL_BAD        = 2,  ///< 容差非法（<= 0，或与最小壁厚冲突）
    XN_PREPFAULT_NONMANIFOLD    = 3,  ///< 非流形：缝合配对不自洽
    XN_PREPFAULT_STOCK_SMALL    = 4,  ///< 毛坯装不下零件（棒料装不下 / 夹头夹不住）
    XN_PREPFAULT_MERGE_REJECTED = 5,  ///< 合并全部候选被保形约束否决
    XN_PREPFAULT_UNREACHABLE    = 6,  ///< 检出不可达特征（原因见 `XnUnreach` 出参）
    XN_PREPFAULT_OTHER          = 7,  ///< 其它
    XN_PREPFAULT_NONFINITE      = 8   ///< 判据输入非有限（几何度量 / 有效容差为
                                ///<   NaN / ±Inf）——**几何责任**
} XnPrepFault;

/** L6 刀路策略段的结构化失败分类（`XN_STRAT_FAULT` 的原因出参）。[STABLE]
 *
 *  @note 与 `XnPrepFault` 同理**下沉 L0**：C 不能前向声明 enum，
 *        而策略段的失败分类需被 L6/L9/L10 共同引用（诊断、仿真、后处理
 *        都要把策略失败翻译成人话）。故与 `XnPrepFault` 并列置于本头。
 */
typedef enum XnStratFault {
    XN_STRATFAULT_OK           = 0,  ///< 无失败
    XN_STRATFAULT_NO_GEOM      = 1,  ///< 目标几何缺失或句柄悬空
    XN_STRATFAULT_EMPTY        = 2,  ///< 加工区域为空（无材料可去除）
    XN_STRATFAULT_UNREACHABLE  = 3,  ///< 区域不可达（刀具/余量/夹具约束）
    XN_STRATFAULT_TOL          = 4,  ///< 离散公差无法满足（严于几何能力）
    XN_STRATFAULT_STOCK        = 5,  ///< 残料模型不足或不可信（见 `XnStockModel.predicted`）
    XN_STRATFAULT_PARAM        = 6,  ///< 策略参数非法或相互冲突
    XN_STRATFAULT_MACHINE      = 7,  ///< 机床能力不足（如需五轴而机床非五轴）
    XN_STRATFAULT_OTHER        = 8   ///< 其它
} XnStratFault;

/* ───────────────────────────────────────────────────────────────────────────
 * L12 数据交换段错误码
 * 说明：本段码由 IO 组报出清单、负责人统一补入（2026-10-13）。
 * 段内序号只追加不复用；`XnIoFault`（细分分类）定义在 `IO/XNFormat.h`，
 * 与 `XnPrepFault` / `XnStratFault` 同一先例（同段失败枚举下沉到对应层头，
 * 而**错误码宏**留在本头）。
 * ──────────────────────────────────────────────────────────────────────── */
#define XN_IO_FAULT      XN_MAKE_STATUS(XN_SEG_IO, 1)  ///< IO 段通用失败（细分见 XnIoFault）
#define XN_IO_VERSION    XN_MAKE_STATUS(XN_SEG_IO, 2)  ///< 版本不兼容：主版本不同
#define XN_IO_CRC        XN_MAKE_STATUS(XN_SEG_IO, 3)  ///< 校验和不符：头部或段内容损坏
#define XN_IO_LIMIT      XN_MAKE_STATUS(XN_SEG_IO, 4)  ///< 超出安全上限（长度/实例数/深度）
#define XN_IO_MALFORMED  XN_MAKE_STATUS(XN_SEG_IO, 5)  ///< 结构或记录非法（字段越界等）

/**
 * @brief 取刀路策略段失败的文本描述。[STABLE]
 * @param[in] fault 失败种类。
 * @return 文本常量，恒非 NULL；未登记值返回 `XN_STRAT_` 族名 + `UNKNOWN`
 *         拼成的哨兵文本（**该串是字面量、不是符号**）。
 * @note 与 `XnStatus_Text` 同风格：诊断路径上不得再失败。
 * @see XnStratFault
 */
const char* XnStrat_FaultText(XnStratFault fault);

/**
 * @brief 取几何准备段失败的文本描述。[STABLE]
 * @param[in] fault 失败种类。
 * @return 文本常量，恒非 NULL；未登记值返回 `XN_PREP_` 族名 + `UNKNOWN`
 *         拼成的哨兵文本（**该串是字面量、不是符号**）。
 * @note 与 `XnStatus_Text` 同风格：诊断路径上不得再失败。
 * @see XnPrepFault
 */
const char* XnPrep_FaultText(XnPrepFault fault);

/**
 * @brief 取错误码的文本描述。[STABLE]
 * @param[in] st 错误码。
 * @return 文本常量，恒非 NULL；未登记码返回形如 `XN_UNKNOWN(0x1234)` 的哨兵文本
 *         （**该串是字面量、不是符号**）。
 * @note 诊断路径上不得再失败，故永不返回 NULL。
 */
const char* XnStatus_Text(XnStatus st);

/**
 * @brief 取错误码的严重级。[STABLE]
 * @param[in] st 错误码。
 * @return 对应严重级；未登记码返回 `XN_SEV_SERIOUS`（保守默认，宁可回滚）。
 */
XnSeverity XnStatus_Severity(XnStatus st);

/**
 * @brief 取错误码所属的模块段号。[STABLE]
 * @param[in] st 错误码。
 * @return `XN_SEG_*` 段号；`XN_OK` 返回 `XN_SEG_CORE`（0）。
 * @note 供诊断层按层路由回调，无需展开巨大 switch 表。
 */
int32_t XnStatus_Layer(XnStatus st);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_STATUS_H */
