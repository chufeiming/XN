/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   ClashBackend.h
 *  模块:   geomprep（L4 几何准备） / clashbackend（碰撞真后端的接线骨架）
 *  职责:   碰撞几何后端的层内上下文、目标→几何映射、切换判据与三态标志的承载
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是"接线骨架"，不是"真实几何已覆盖"**（0.7.0 W-F 派工单 / 台账
 *      D-292 ⑤）。负责人已裁定：**真实几何碰撞不进 0.7.0 目标**（成本主体在
 *      XK 侧 ＋ 需跨仓协调）⇒ 本波只做**本仓可闭合的部分**——把真后端的
 *      **接线面**做出来，把"真/假/回落"三态**如实标注**出来。
 *      ⇒ ★ **本头不承诺任何碰撞判定结论**；它承诺的是"结论从哪来"可审计。
 *
 *      **为什么落在 L4（唯一理由）**：`tools/depscan.py` 的
 *      `XK_ALLOWED_SRC_LAYERS = {"GeomPrep"}` ⇒ 只有 L4 可消费几何内核头
 *      （D010）⇒ 真后端**只能**落 L4。而 `src/Sim`（L9）是碰撞编排层，
 *      本波**零改动**（A2 路权）。
 *
 *      **三态标志（本波最重要的产出）**：上层必须能分清三种情形，否则
 *      "接线骨架"就会被读成"真实几何已覆盖"——那正是 D-18「假绿」同族错误：
 *      让"没查真几何"看起来像"查过真几何且没问题"。故本头给三态：
 *        ① XN_GP_CLASH_STATE_REAL     —— **真实几何已用**（真后端回答了本次查询）
 *        ② XN_GP_CLASH_STATE_FAKE     —— **解析式假后端**（几何内核未链接 ⇒ 编译期决定）
 *        ③ XN_GP_CLASH_STATE_FALLBACK —— **输入不齐回落**（真后端在，但运行期输入
 *           不齐 ⇒ 用假后端回答，**并如实标记**；**不许静默回落**）
 *
 *      **切换判据（编译期 ＋ 运行期，两段）**：
 *        编译期：`XN_HAVE_XK` 定义 ⇒ 真后端代码在；未定义 ⇒ 真后端**缺席**
 *          （**不许在 XK=OFF 时假装能算** ⇒ 走解析式假后端并标 `FAKE`）。
 *        运行期：真后端所需**输入是否齐备**——① 上下文有效（分区号非负）；
 *          ② 被查目标的**几何实体句柄**非 0；③ **变换**（实体系 → 工件系）
 *          已给定且有限；④ **间隙**（clearance，mm）有限且非负；⑤ 组件包络
 *          参数（半径/长度/近端距）有限且半径与长度为正。
 *          ⇒ 齐备 ⇒ 真后端（标 `REAL`）；不齐备 ⇒ **回落**到解析式假后端
 *          （XK 已链接 ⇒ 标 `FALLBACK`；未链接 ⇒ 标 `FAKE`）。
 *
 *      **上下文（`ctx`）承载什么**：`XnSimClashBackend` **不持几何**（公共头
 *      `Clash.h` 的明文契约）⇒ 几何、间隙、变换**全部**由本层的
 *      XnGpClashCtx 承载 ⇒ 调用方持有它，把它当 `ctx` 塞进后端即可。
 *      变换方向固定为 **实体系（几何实体所在系）→ 工件系**（行主序 4×4），
 *      与 `XkBvhClash.xfBA`（B 系 → A 系）**同向同义**：A = 工件系（刀具
 *      包络），B = 实体系（工件/毛坯/夹具几何）⇒ 粗筛天然带变换。
 *
 *      **层内自足（不向 L9 借类型）**：本头**刻意不 include `XN/Sim/Clash.h`**
 *      ——L4 → L9 是**向上依赖**（depscan D002 判红）⇒ 本层自备
 *      XnGpClashReq / XnGpClashHit（与 L9 的 `XnSimClashQuery` /
 *      `XnSimClashAnswer` **字段一一对应、取值域一致**）⇒ L9 侧只需一个
 *      **薄适配器**把两者对拷（**该适配器属 L9，本波不在路权内** ⇒ 见
 *      文件头"契约缺口 ①"）。
 *
 *      **★ 注释里的层内标识符一律**不**用反引号**（实测依据）：`tools/lint.py`
 *      的 L013 符号表**只收 `include/` 下的定义**（`lint.py:812`）⇒ 只定义在
 *      `src/` 私有头里的标识符**在反引号里会被判成"悬挂引用"** ⇒ 仓内既有
 *      做法同款（`src/GeomPrep/Defeature.cpp` 把层内符号写在**代码**里、注释
 *      不用反引号引用它们）⇒ 本头照此办理。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *        ① **L9 适配器未落地**：把 XnGpClashQueryFn 接到
 *           `XnSimClashBackend.query` 需要 L9 侧一个字段对拷适配器；L9 需要
 *           看见本层的类型 ⇒ 或把本头升为**公共 L4 面**（`include/XN/GeomPrep/`
 *           追加 ⇒ ABI 变更，须进版本批），或经 `src/Sim` 侧的 extern 声明。
 *           ⇒ 本波**两者都不做**（公共面冻结 ＋ `src/Sim` 是 A2 路权）⇒
 *           **真后端到碰撞编排之间还差这一段**。
 *        ② **侵入深度是径向近似，不是真穿透深度**：真后端给出命中点与
 *           「刀具外表面越过目标表面的径向量」；**真穿透深度**（欧氏最小
 *           平移距离）需 XK 侧补齐输出契约（台账 D-292 ⑤ 的残余项）⇒
 *           本实现**不冒充**。
 *        ③ **XK 侧无网格级精确求交**：`XkBvh_Clash` 只做**包围盒级粗筛**
 *           （`XK/src/Math/Space/BVH.cpp` 的叶层直接吐候选对，不做三角判定）；
 *           `XkQuery_Clash` 的"精筛"是**每三角 4 采样点近似**
 *           （`XK/src/Query/QueryImpl.h` 的 `sTriTriDist`）⇒ ⇒ **真三角级
 *           求交谓词只能落在本层**（本文件 `ClashBackend.cpp`）⇒ 这是
 *           **事实订正**，不是绕过：XK 今日**没有**可调用的真三角级入口。
 *        ④ **刀具包络是离散棱柱**：XK 今日**没有**「刀具扫掠体」构造入口
 *           （`include/XN/GeomPrep/GeomOps.h` 的 P6 契约缺口同款）⇒ 刀具
 *           组件包络由本层构造成**外接棱柱**（侧面数固定 ⇒ 离散误差有界，
 *           见实现文件头的误差式）⇒ **偏保守**（多报不漏报）。
 *        ⑤ **解析式假后端的几何是"解析包围盒"**：它不是实体几何 ⇒ 它的
 *           结论**只能**当"粗筛级"读；本层**如实标注**它，不与真后端混同。
 *------------------------------------------------------------------------------
 *  依赖:   core/handle、core/status
 *  导出:   XnGpClashState、XN_GP_CLASH_STATE_*、XN_GP_CLASH_TGT_*、
 *          XnGpClashTarget、XnGpClashCtx、XnGpClashReq、XnGpClashHit、
 *          XnGpClashQueryFn、XnGpClashBackend、XnGpClash_Init、
 *          XnGpClash_SetTarget、XnGpClash_SetClearance、XnGpClash_SetTransform、
 *          XnGpClash_Backend、XnGpClash_AskState、XnGpClash_StateText
 *  不变量: ① `ctx->state` 恒为 XnGpClashState 的合法取值；
 *          ② 真后端**只在**编译期有 XK **且**运行期输入齐备时才被调用；
 *          ③ 输入不齐 ⇒ **必然**回落假后端**且**状态被标成 `FALLBACK`
 *          （**不存在"静默回落"这条路径**）；
 *          ④ 失败路径**不改写**调用方出参（两段式失败契约）；
 *          ⑤ 同一输入 ⇒ 同一结论（确定性 P6：候选对遍历序固定、并列取最深
 *             且同深取坐标序最小者）
 *  线程:   partition-confined（分区即锁域；调用线程须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev1  初版（0.7.0 W-F：真后端接线骨架——层内上下文 ＋ 目标→几何
 *                    映射 ＋ 切换判据 ＋ 三态标志；**零公共面改动、零 ABI 漂移**）
 *============================================================================*/
#ifndef XN_GEOMPREP_CLASHBACKEND_H
#define XN_GEOMPREP_CLASHBACKEND_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ── 三态标志（"不许把接线骨架写成真实几何已覆盖"的技术落点）────────────── */

/** 真后端状态（**三态**；本波的核心产出）[EVOLVING]
 *
 *  @note 语义严格按"**本次结论从哪来**"划界，**不**混"能力有没有"：
 *        ① `REAL`     = 真后端**回答了**本次查询（真实几何已用）；
 *        ② `FAKE`     = 解析式假后端回答，且原因是**编译期**（几何内核未链接）；
 *        ③ `FALLBACK` = 解析式假后端回答，且原因是**运行期输入不齐**
 *           （真后端在，但所需输入缺 ⇒ **回落被如实标记**）。
 *  @note 三态**互斥**且**穷尽**（除"尚未判定"的 `NONE`）⇒ 上层据此**必然**
 *        能区分"真几何已用 / 假后端 / 输入不齐回落"三种情形。
 */
typedef enum XnGpClashState {
    XN_GP_CLASH_STATE_NONE     = 0,  ///< 尚未判定（还没有任何查询发生）
    XN_GP_CLASH_STATE_REAL     = 1,  ///< 真实几何已用（真后端回答了本次查询）
    XN_GP_CLASH_STATE_FAKE     = 2,  ///< 解析式假后端（几何内核未链接 ⇒ 编译期决定）
    XN_GP_CLASH_STATE_FALLBACK = 3   ///< 输入不齐回落（真后端在，但运行期输入缺）
} XnGpClashState;

/* ── 检测对象标识（L4 自有编码；与 L9 `XnSimTarget` 的取值序一一对应）────── */

/** 检测对象为工件。 [STABLE] */
#define XN_GP_CLASH_TGT_WORKPIECE 0  ///< 工件
/** 检测对象为夹具。 [STABLE] */
#define XN_GP_CLASH_TGT_FIXTURE   1  ///< 夹具
/** 检测对象为毛坯。 [STABLE] */
#define XN_GP_CLASH_TGT_STOCK     2  ///< 毛坯
/** 检测对象为刀柄与夹头。 [STABLE] */
#define XN_GP_CLASH_TGT_HOLDER    3  ///< 刀柄 / 夹头
/** 检测对象总数（上下文里的映射表长度）。 [STABLE] */
#define XN_GP_CLASH_TGT_COUNT     4  ///< 映射表项数

/* ── 目标 → 几何的映射项（**一个目标一份**）─────────────────────────────── */

/** 单个检测对象的几何映射项（**层内**；不进公共面）[EVOLVING]
 *
 *  @note `body` 是**真后端**的几何来源（XK 实体经外部引用桥登记的句柄）；
 *        `boxMin`/`boxMax` 是**解析式假后端**的几何来源（工件系下的轴对齐
 *        包围盒，mm）⇒ 二者**并存**：真后端在位时用 `body`，假后端在位时用盒。
 *  @note `hasBox == 0` ⇒ 假后端**没有**该目标的解析几何 ⇒ 它**不能**给出
 *        结论（**不编造坐标**：见文件头缺口 ⑤）。
 */
typedef struct XnGpClashTarget {
    XnHandle body;       ///< 目标几何的实体句柄（真后端用；0 = 无）
    int32_t  hasBox;     ///< 非 0 = 下面的解析包围盒有效（假后端用）
    int32_t  pad0;       ///< 显式填充（保持 8 字节对齐）
    double   boxMin[3];  ///< 解析包围盒下界（工件系，mm）
    double   boxMax[3];  ///< 解析包围盒上界（工件系，mm）
} XnGpClashTarget;

/* ── 层内上下文（`ctx` 承载体）─────────────────────────────────────────── */

/** 碰撞后端的层内上下文（**`XnSimClashBackend.ctx` 该装的东西**）[EVOLVING]
 *
 *  @note **本结构由调用方持有**（与公共头 `Clash.h` 的 `ctx` 契约一致：
 *        后端**不持几何**、**不解释**上下文生命周期）⇒ 本层只读它 +
 *        只写 `state` 与三个计数器。
 *  @note **变换方向固定**：`xfGeomToWork` 是**实体系 → 工件系**的 4×4
 *        齐次变换（**行主序**：元素 `m[r*4+c]`，末行恒为 `[0,0,0,1]`）⇒ 与
 *        `XkBvhClash.xfBA`（B 系 → A 系）**同向**：A = 工件系（刀具包络），
 *        B = 实体系（目标几何）。
 */
typedef struct XnGpClashCtx {
    int32_t structSize;      ///< 必须为 `sizeof(XnGpClashCtx)`；版本化打头
    int32_t part;            ///< 所属分区号（非负；< 0 = 未设置）
    int32_t hasTransform;    ///< 非 0 = `xfGeomToWork` 已给定且可用
    int32_t state;           ///< 当前三态（XnGpClashState 取值）
    double  xfGeomToWork[16];///< 实体系 → 工件系（行主序 4×4）
    double  clearance;       ///< 最小允许间隙（mm；非负）
    XnGpClashTarget targets[XN_GP_CLASH_TGT_COUNT];  ///< 目标 → 几何映射
    int32_t nRealQueries;    ///< 真后端回答的查询数
    int32_t nFakeQueries;    ///< 假后端回答的查询数（编译期原因）
    int32_t nFallbackQueries;///< 假后端回答的查询数（运行期输入不齐）
    int32_t pad0;            ///< 显式填充（保持 8 字节对齐）
} XnGpClashCtx;

/* ── 查询 / 结论（L4 自有形态；与 L9 契约字段一一对应）───────────────────── */

/** 一次"组件 × 对象"求交请求（**层内形态**）[EVOLVING]
 *
 *  @note 字段与 L9 的 `XnSimClashQuery` **一一对应**（单位与坐标口径全同：
 *        位置一律**工件系**，mm）⇒ L9 侧只需字段对拷（文件头缺口 ①）。
 */
typedef struct XnGpClashReq {
    int32_t comp;      ///< 刀具组件：0 刃口 / 1 刃侧 / 2 刀柄 / 3 主轴头
    int32_t target;    ///< 检测对象（`XN_GP_CLASH_TGT_*`）
    int32_t moveIndex; ///< 触发本次查询的 Move 序号（可审计性要求）
    int32_t pad0;      ///< 显式填充（保持 8 字节对齐）
    double  tip[3];    ///< 刀尖位置（工件系，mm）
    double  axis[3];   ///< 刀轴（工件系，单位向量）
    double  length;    ///< 组件沿刀轴的长度（mm）
    double  radius;    ///< 组件半径（mm）
    double  offset;    ///< 组件近端距刀尖的距离（mm）
} XnGpClashReq;

/** 一次求交的结论（**层内形态**）[EVOLVING]
 *
 *  @note `depth` 的含义**按来源而异**（**读数必须连着状态一起读**）：
 *        真后端给的是**径向侵入量**（刀具外表面越过目标表面的径向量，
 *        **不是**真穿透深度 ⇒ 文件头缺口 ②）；假后端给的是**轴向弦长**
 *        （解析量）或 0（无解析几何时不编造 ⇒ 该目标上假后端**不回答**）。
 */
typedef struct XnGpClashHit {
    int32_t hit;       ///< 非 0 = 相交（后端须保守：宁可假阳性不可漏检）
    int32_t pad0;      ///< 显式填充（保持 8 字节对齐）
    double  pt[3];     ///< 命中位置（工件系，mm）
    double  depth;     ///< 侵入量（mm；口径见上方注）
} XnGpClashHit;

/* ── 后端（**层内形态**；公共面的 `XnSimClashBackend` 由 L9 侧适配）──────── */

/** 碰撞查询回调（**层内形态**）[EVOLVING]
 *
 *  @param[in]  ctx 调用方上下文（**由调用方持有**；本层不解释其生命周期）。
 *  @param[in]  req 求交请求（只读；实现方不得修改）。
 *  @param[out] hit 接收求交结论。
 *  @return 0 表示查询成功；非 0 表示查询本身失败（**不是**"不相交"）。
 */
typedef int32_t (*XnGpClashQueryFn)(void* ctx, const XnGpClashReq* req,
                                    XnGpClashHit* hit);

/** 碰撞查询后端（**层内形态**）[EVOLVING]
 *
 *  @note 与公共面的 `XnSimClashBackend` **同构**（同样**不持几何**）⇒
 *        L9 侧适配器只需把本结构的两项对拷过去。
 */
typedef struct XnGpClashBackend {
    int32_t         structSize;  ///< 必须为 `sizeof(XnGpClashBackend)`
    int32_t         pad0;        ///< 显式填充（保持 8 字节对齐）
    XnGpClashQueryFn query;      ///< 求交回调（为空即"无几何后端"）
    void*           ctx;         ///< 回调上下文（**由调用方持有**；借用视图）
} XnGpClashBackend;

/* ── 入口（层内；**不进公共面**）────────────────────────────────────────── */

/**
 * @brief 初始化层内上下文（**先于任何其它入口**）。[EVOLVING]
 * @param[out] ctx  接收上下文（**由调用方持有**）。
 * @param[in]  part 所属分区号（非负）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `part < 0`。
 * @note 初始化后：状态 = XN_GP_CLASH_STATE_NONE、间隙 = 0、变换未给定、
 *       四个目标**均无几何** ⇒ 此时调用后端工厂必然得到**回落**（输入不齐）。
 */
XnStatus XnGpClash_Init(XnGpClashCtx* ctx, int32_t part);

/**
 * @brief 登记某个检测对象的几何（**目标 → 几何映射**）。[EVOLVING]
 * @param[in,out] ctx   上下文。
 * @param[in]     target 检测对象（`XN_GP_CLASH_TGT_*`）。
 * @param[in]     body   目标几何的实体句柄（真后端用；0 = 无）。
 * @param[in]     boxMin 解析包围盒下界（工件系，mm；可空 = 不提供解析几何）。
 * @param[in]     boxMax 解析包围盒上界（工件系，mm；可空 = 不提供解析几何）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针 / `target` 越界 / 包围盒非有限或上下界颠倒。
 * @note **两个来源可分别给**：`body` 给真后端、盒给假后端 ⇒ 真后端在位时
 *       盒可空；假后端在位时盒不可空（否则假后端**不回答**该目标）。
 */
XnStatus XnGpClash_SetTarget(XnGpClashCtx* ctx, int32_t target, XnHandle body,
                             const double boxMin[3], const double boxMax[3]);

/**
 * @brief 设最小允许间隙（**clearance**，mm）。[EVOLVING]
 * @param[in,out] ctx 上下文。
 * @param[in]     clearance 间隙（mm；非负）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 非有限或为负。
 * @note 间隙在**真后端**里进粗筛（间距 < 间隙亦计入候选 ⇒ 偏保守），
 *       在**假后端**里进包围盒膨胀判据（同向）。
 */
XnStatus XnGpClash_SetClearance(XnGpClashCtx* ctx, double clearance);

/**
 * @brief 设**变换**（实体系 → 工件系，行主序 4×4）。[EVOLVING]
 * @param[in,out] ctx 上下文。
 * @param[in]     xf   4×4 齐次变换（行主序；**实体系 → 工件系**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或元素非有限。
 * @note 变换**缺省即"未给定"** ⇒ 真后端输入不齐 ⇒ 回落（**如实标记**）。
 */
XnStatus XnGpClash_SetTransform(XnGpClashCtx* ctx, const double xf[16]);

/**
 * @brief 造后端（**工厂**）。[EVOLVING]
 * @param[in,out] ctx 上下文（**可写**：本入口会更新 `state`）。
 * @param[out]    out 接收后端（**调用方持有**；`out->ctx` 指回 `ctx`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针 / `ctx->structSize` 不符。
 * @note 本入口**同时给出切换判据的编译期结论**：`XN_HAVE_XK` 未定义 ⇒
 *       状态标 XN_GP_CLASH_STATE_FAKE；已定义但运行期输入不齐 ⇒ 标
 *       XN_GP_CLASH_STATE_FALLBACK；已定义且输入齐备 ⇒ 标
 *       XN_GP_CLASH_STATE_REAL（**"真后端在位"**，是否真被使用以**查询后**
 *       的状态为准）。
 */
XnStatus XnGpClash_Backend(XnGpClashCtx* ctx, XnGpClashBackend* out);

/**
 * @brief 取当前三态。 [EVOLVING]
 * @param[in]  ctx  上下文（只读）。
 * @param[out] out  接收状态（XnGpClashState 取值）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 */
XnStatus XnGpClash_AskState(const XnGpClashCtx* ctx, int32_t* out);

/**
 * @brief 取状态的文字说明（**给日志/报告用**；不改任何判据）。[EVOLVING]
 * @param[in] state 状态（XnGpClashState 取值；越界值按"未知"处理）。
 * @return 文字说明（**静态常量**；调用方不得释放）。
 */
const char* XnGpClash_StateText(int32_t state);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_CLASHBACKEND_H */
