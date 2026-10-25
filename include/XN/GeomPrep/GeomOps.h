/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   GeomOps.h
 *  模块:   geomprep（L4 几何准备） / geomops（几何运算面）
 *  职责:   L4 对外的几何运算契约面：包围盒、面度量、截面轮廓、轮廓偏置、
 *          轮廓布尔、刀路切扫、点内外分类与最近点查询
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本头是几何运算的「单一真值口」**（00 篇 §2 硬约束：求交 / 布尔 / 偏移 /
 *      截面 / 三角化 / BVH 一律走 XK，"重造几何"须判红）。此前 L4 的公共面只
 *      暴露**几何描述符**（`GeomSet.h` 的索引 + 标注、`Stock.h` 的毛坯模型、
 *      `Defeature.h` 的不可达报告），**不暴露任何几何运算原语** ⇒ 11 个策略族
 *      + 残料推进 + 碰撞校核都做不了真实几何（★ **桩点条数不写死**：以冻结清单
 *      `tools/gates/stubclass-expect.txt` 的 `STUBS` 行为准，复算命令
 *      `python3 tools/gates/stubclass.py --root .`；★ 原写「27 处 `XN_NOT_IMPLEMENTED`
 *      实测」为 2026-10-23 快照，**已过期** ⇒ 2026-10-25 订正，**原值留作考古线索**）。
 *      ⇒ 本头把「L4 是唯一被授权消费 XK 的层」这条架构规则**落成可调用的面**：
 *      下游（L5 工艺建模 / L6 策略族 / L9 仿真）**只经本头**取几何运算，
 *      **不得**直接 include XK 头（`tools/depscan.py` 的 D010 按层拦截）。
 *
 *      **本头不 `#ifdef`**（沿用 `GeomSet.h` 的降级契约）：条件只约束实现，不约束
 *      调用方——函数照常导出、签名恒定，调用方无需重编译分支。未链接 XK 时：
 *      **8 个入口全部返回 `XN_NOT_IMPLEMENTED`**（Core 段、MILD 级，见 Status.h），
 *      且**逐字节不改写调用方出参**（17 篇 §3.1 两段式失败契约）。
 *      本头**不 include 任何 XK 头**（公共头是冻结的 ABI 面，引入 XK 头会把 XK
 *      的类型泄进 ABI，也把公共 ABI 绑到 XK 版本上）。
 *
 *      **确定性由本层兜住（P6 优先于速度）**：XK 的并行档是**进程级全局**
 *      （`XkParallel_SetMode`），默认 `XK_PARALLEL_ON_DEMAND` ⇒ 完成顺序不可
 *      预测 ⇒ 会传导成**刀路不可复现**。⇒ L4 在**初始化时一次性**把并行档设为
 *      `XK_PARALLEL_OFF`（此后本层任何入口都不再改它；实现见
 *      `src/GeomPrep/GeomOps.cpp` 的文件头）。
 *      ⚠️ **反向风险（已登记）**：这是**进程级**开关 ⇒ 影响宿主进程内**其他**
 *      XK 使用者（他们失去并行收益，但 XK 的分区分块并行本就承诺结果逐位一致，
 *      故只损失吞吐、不损失正确性）。此权衡由负责人裁定并登记在本段。
 *
 *      **★ P4 的自交判据必须由 XN 侧兜住（承重判据）**：XK 的 `XkPoly_Offset`
 *      **无自交检测**（其 `tol` 参数被忽略，且不做尖角圆弧）⇒ 若直接透传，
 *      自交偏置会**静默产出坏刀路**（非流形轮廓 ⇒ 后续布尔/偏置连锁失真）。
 *      ⇒ 偏置结果**必须由本层做自交检测**，自交即返回 `XN_MATH_SELF_INTERSECT`
 *      并**拒绝**（**不裁成非流形**：裁剪是"自动修正运动"，AGENTS §3.3 禁止）。
 *      该判据**写在契约里**（`XnGeomOps_OffsetContour` 的 `@retval`），
 *      实现落地在下一波（见下"契约缺口"）。
 *
 *      **借用视图与 arena 约定**：`XnGeomOpsContour.pts` / `XnGeomOpsPoly.pts`
 *      是**借用视图**——指向点列数据的指针，**调用方不得释放、不得改写**
 *      （与 `GeomSet.h` 的 `baseFaces` / `unreach` 借用视图同款约定）。
 *      两段式入口的**结果缓冲由调用方提供**（`buf` / `cap`）⇒ 结果记录落在
 *      **调用方的 Arena** 内 ⇒ **本层不拥有**任何输出数据，也不新增实体类别
 *      （不新增 `XN_STORE_*` 枚举值、不新增删除入口）。
 *      ⚠️ **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      现象——点列数据（`pts` 指向的那段）**不在** `buf` 缓冲内，而当前签名
 *      **无 arena 参数** ⇒ 点列数据无法与结果缓冲同处调用方的 Arena。
 *      依据——`XnGeomOps_AskContours` / `_OffsetContour` / `_CombineContours`
 *      的冻结签名没有 `XnArena*` 形参（`GeomSet.h` 的 `XnGeomSet_Create` 有）。
 *      处置——本波（P2–P8 为桩）**不产出任何借用视图**（`pts` 恒为 `NULL`、
 *      `nPt` 恒为 0）⇒ 缺口**不产生实际危害**；契约上如实登记点列数据的
 *      **所有权与有效期**属实现侧（L4 分区级暂存），有效期至**同分区的下一次
 *      本层调用**为止。
 *      待裁——是否给两段式入口补 `XnArena*` 形参（属 ABI 变更 ⇒ 须进版本批）。
 *
 *      **契约缺口（P2–P8 逐条登记；现象 → 依据 → 处置 → 待裁）**：
 *      ① P2 面度量——缺 XK 的**面遍历 + 面积 + 主曲率**读口（XK 有面遍历与
 *         网格化面积，但**无逐面曲率算子**）⇒ 本波返回 `XN_NOT_IMPLEMENTED`；
 *         待裁——曲率是否改由网格近似给出（会引入离散误差）还是取消该字段。
 *      ② P3 截面轮廓——缺 XK 的**体与平面求交**入口的**环提取**读口（XK 的求交
 *         给点集，不给有序闭环）⇒ 本波返回 `XN_NOT_IMPLEMENTED`；待裁——闭环
 *         排序由 XK 负责还是由本层负责。
 *      ③ P4 轮廓偏置——XK 的 `XkPoly_Offset` **存在但不自交检测**（见上）⇒ 本波
 *         返回 `XN_NOT_IMPLEMENTED`（**不返回半成品**：自交判据未落地前，宁可
 *         无结果也不出坏轮廓）；待裁——自交检测的判据阈值与"尖角圆弧"的处理。
 *      ④ P5 轮廓布尔——缺 XK 的**二维多边形布尔**入口的**结果提取**读口 ⇒ 本波
 *         返回 `XN_NOT_IMPLEMENTED`；待裁——布尔结果的环/孔归属由谁判定。
 *      ⑤ P6 刀路切扫——缺 XK 的**刀具扫掠体**构造入口 ⇒ 本波返回
 *         `XN_NOT_IMPLEMENTED`；待裁——扫掠体用**解析胶囊**近似还是**网格**。
 *      ⑥ P7 点内外分类——缺 XK 的**点包含判定**入口 ⇒ 本波返回
 *         `XN_NOT_IMPLEMENTED`；待裁——落在面上时（`ON`）的容差口径。
 *      ⑦ P8 最近点查询——缺 XK 的**最近点/距离**算子的**面级**读口 ⇒ 本波返回
 *         `XN_NOT_IMPLEMENTED`；待裁——超差（`tol`）时是报失败还是报"无解"。
 *      ⇒ **P1 包围盒是本波唯一的真实实现**（XK 的 `XkBody_BBox` 已是真实现，
 *         且 L4 既有代码已在用它 ⇒ 缺的只是**通道**）。
 *
 *      **命名铁律（D-007）**：depscan 只查 `class` / `struct` **声明**里的
 *      符号名（`XK_OWNED_SYMBOLS`：Bvh / Boolean / Offset / Section / Triangul /
 *      Intersection / Intersect）⇒ 本层全部类型一律用 `XnGeomOps*` 前缀，
 *      **不与 XK 拥有的符号同名**（否则会被判成"在 XN 内重造几何"）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、math/pos
 *  导出:   XnGeomOpsContourMode、XnGeomOpsPolyOp、XnGeomOpsClass、
 *          XnGeomOpsFrame、XnGeomOpsFaceMetric、XnGeomOpsContourReq、
 *          XnGeomOpsContour、XnGeomOpsPoly、XnGeomOpsCut、XnGeomOpsNear、
 *          XnGeomOps_AskBodyBox / _AskFaceMetrics / _AskContours /
 *          _OffsetContour / _CombineContours / _CutByToolpath /
 *          _ClassifyPoint / _AskNearest
 *  不变量: 面下标只在同一个几何集内有效；`pts` 是借用视图（调用方不得释放或
 *          改写）；除 `XN_OVERFLOW` 外的一切失败**不改写**调用方出参；
 *          失败路径不得改写运动（不裁剪、不静默投影）
 *  线程:   partition-confined（分区即锁域；须已绑定目标分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev1  初版（W267：L4 几何运算面的契约冻结，P0）——8 个原语 /
 *                    8 个结构体族 / 3 个枚举（纯追加 ⇒ 既有 ABI 条目一条不动）；
 *                    P1 包围盒真实实现，P2–P8 诚实桩并逐条登记契约缺口。
 *============================================================================*/
#ifndef XN_GEOMPREP_GEOMOPS_H
#define XN_GEOMPREP_GEOMOPS_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 截面轮廓的取法模式（`XnGeomOpsContourReq.mode` 的取值域）[STABLE]
typedef enum XnGeomOpsContourMode {
    XN_GEOPS_CMODE_NONE  = 0,  ///< 未指定（等价于不请求轮廓 ⇒ 空结果）
    XN_GEOPS_CMODE_FACES = 1,  ///< 按面集取轮廓：交线落在 `faces` 列出的面上
    XN_GEOPS_CMODE_PLANE = 2   ///< 按平面取轮廓：与 `planeOrigin`/`planeNormal` 求交
} XnGeomOpsContourMode;

/// 轮廓布尔运算的操作码（`XnGeomOps_CombineContours` 的 `op`）[STABLE]
typedef enum XnGeomOpsPolyOp {
    XN_GEOPS_POP_NONE  = 0,  ///< 未指定（非法 ⇒ `XN_BAD_PARAM`）
    XN_GEOPS_POP_UNION = 1,  ///< 并集
    XN_GEOPS_POP_INTER = 2,  ///< 交集
    XN_GEOPS_POP_DIFF  = 3   ///< 差集（`a` 减 `b`）
} XnGeomOpsPolyOp;

/// 点相对实体的位置分类（`XnGeomOps_ClassifyPoint` 的结果）[STABLE]
typedef enum XnGeomOpsClass {
    XN_GEOPS_CLASS_UNKNOWN = 0,  ///< 未知（未分类 / 本次调用未给出结论）
    XN_GEOPS_CLASS_OUTSIDE = 1,  ///< 在实体外部
    XN_GEOPS_CLASS_INSIDE  = 2,  ///< 在实体内部
    XN_GEOPS_CLASS_ON      = 3   ///< 在实体边界上（距表面 <= 容差）
} XnGeomOpsClass;

/// 运算坐标系（原点 + 法向 + 参考轴；平面几何运算的基座）[STABLE]
typedef struct XnGeomOpsFrame {
    int32_t structSize;  ///< 必须为 `sizeof(XnGeomOpsFrame)`；版本化打头
    XnVec3  origin;      ///< 原点（零件系，mm）
    XnVec3  normal;      ///< 法向（平面几何所在平面的法线方向；不要求单位长）
    XnVec3  uAxis;       ///< 参考轴（平面内的 u 方向；不要求与 `normal` 正交）
} XnGeomOpsFrame;

/// 单个面的几何度量（面积 + 外法向 + 主曲率极值）[STABLE]
typedef struct XnGeomOpsFaceMetric {
    int32_t structSize;  ///< 必须为 `sizeof(XnGeomOpsFaceMetric)`；版本化打头
    XnVec3  normal;      ///< 外法向（单位向量；退化面为全零）
    double  area;        ///< 面积（mm²）
    double  curvMin;     ///< 主曲率最小值（1/mm；平面为 0）
    double  curvMax;     ///< 主曲率最大值（1/mm；平面为 0）
} XnGeomOpsFaceMetric;

/// 截面轮廓的请求（取法 + 面集 + 平面）[STABLE]
typedef struct XnGeomOpsContourReq {
    int32_t       structSize;  ///< 必须为 `sizeof(XnGeomOpsContourReq)`；版本化打头
    int32_t       mode;        ///< 取法（取值域见 `XnGeomOpsContourMode`）
    int32_t       nFaces;      ///< `faces` 的元素数（`mode == FACES` 时有效）
    const int32_t* faces;      ///< 面下标（**几何集内**下标；借用视图，调用方持有）
    XnVec3        planeOrigin; ///< 平面上的参考点（零件系，mm；`mode == PLANE` 时有效）
    XnVec3        planeNormal; ///< 平面法向（`mode == PLANE` 时有效；退化即奇异）
} XnGeomOpsContourReq;

/// 一条截面轮廓（有序点列 + 内外属性）[STABLE]
typedef struct XnGeomOpsContour {
    int32_t       structSize;  ///< 必须为 `sizeof(XnGeomOpsContour)`；版本化打头
    int32_t       nPt;         ///< 点数（取值域 `[0, nPt)`）
    int32_t       isOuter;     ///< 外轮廓标记（非 0 = 外轮廓；0 = 孔）
    int32_t       pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnVec3* pts;         ///< 点列（**借用视图**：调用方不得释放/改写）
} XnGeomOpsContour;

/// 一条二维多边形（有序点列 + 孔标记；平面几何运算的载体）[STABLE]
typedef struct XnGeomOpsPoly {
    int32_t       structSize;  ///< 必须为 `sizeof(XnGeomOpsPoly)`；版本化打头
    int32_t       nPt;         ///< 点数（取值域 `[0, nPt)`）
    int32_t       isHole;      ///< 孔标记（非 0 = 孔；0 = 外环）
    int32_t       pad0;        ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnVec2* pts;         ///< 点列（**借用视图**：调用方不得释放/改写）
} XnGeomOpsPoly;

/// 刀路切扫的体积结果（去除量 / 剩余量 / 生效容差）[STABLE]
typedef struct XnGeomOpsCut {
    int32_t structSize;  ///< 必须为 `sizeof(XnGeomOpsCut)`；版本化打头
    double  removedVol;   ///< 被切扫去除的体积（mm³）
    double  remainVol;    ///< 切扫后剩余的体积（mm³）
    double  tolEff;       ///< 本次判定所用的有效容差（mm）
} XnGeomOpsCut;

/// 最近点查询的结果（最近点 + 距离 + 有效性）[STABLE]
typedef struct XnGeomOpsNear {
    int32_t structSize;  ///< 必须为 `sizeof(XnGeomOpsNear)`；版本化打头
    int32_t valid;       ///< 有效性（非 0 = 已找到最近点；0 = 未找到）
    XnVec3  point;       ///< 最近点（零件系，mm）
    double  dist;        ///< 距离（mm；`valid == 0` 时无意义）
} XnGeomOpsNear;

/**
 * @brief 取零件体的轴对齐包围盒。[STABLE]
 * @param[in]  part    所属分区号（非负）。
 * @param[in]  partBody 零件体的**外部引用句柄**（`XN_STORE_BODY` 类槽位）。
 * @param[out] bbMin   接收包围盒最小角点（零件系，mm）。
 * @param[out] bbMax   接收包围盒最大角点（零件系，mm）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `bbMin` / `bbMax` 为空，或 `part < 0`。
 * @retval XN_STALE_HANDLE `partBody` 句柄悬空（世代号失配）。
 * @retval XN_WRONG_PARTITION `partBody` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK（`XN_HAVE_XK` 未定义）时的**降级返回**。
 * @retval XN_PREP_FAULT 几何内核给出的包围盒无效。
 * @note **逐位取自几何内核**，不二次加工（不做膨胀、不做吸附、不改容差）⇒
 *       结果可由几何内核的对应读口逐位复现。
 * @note 本入口是**体级**入口：面级运算走 `XnGeomOps_AskFaceMetrics`（收几何集）。
 */
XnStatus XnGeomOps_AskBodyBox(int32_t part, XnHandle partBody, XnVec3* bbMin, XnVec3* bbMax);

/**
 * @brief 取若干面的几何度量（面积 / 外法向 / 主曲率极值）（两段式）。[STABLE]
 * @param[in]  part   所属分区号（非负）。
 * @param[in]  geomSet 加工几何集合句柄（面下标**只在几何集内**有效）。
 * @param[in]  faces  面下标数组（**几何集内**下标；借用视图，调用方持有）。
 * @param[in]  nFaces `faces` 的元素数。
 * @param[out] buf    接收度量记录（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap    `buf` 的容量（元素数）。
 * @param[out] n      接收面数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0`、`nFaces < 0` 或面下标越界。
 * @retval XN_STALE_HANDLE `geomSet` 句柄悬空。
 * @retval XN_WRONG_PARTITION `geomSet` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note **失败契约**（17 篇 §3.1 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `buf`——写 0 与"结果为空"不可区分。
 *       `*n` 只在 `XN_OK` / `XN_OVERFLOW` 时有意义，**判码在前、读 `*n` 在后**。
 */
XnStatus XnGeomOps_AskFaceMetrics(int32_t part, XnHandle geomSet, const int32_t* faces,
                                  int32_t nFaces, XnGeomOpsFaceMetric* buf, int32_t cap,
                                  int32_t* n);

/**
 * @brief 取零件体与平面（或面集）的交线轮廓（两段式）。[STABLE]
 * @param[in]  part    所属分区号（非负）。
 * @param[in]  partBody 零件体的**外部引用句柄**。
 * @param[in]  req     截面请求（`structSize` 必须为 `sizeof(XnGeomOpsContourReq)`）。
 * @param[out] buf     接收轮廓记录（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap     `buf` 的容量（元素数）。
 * @param[out] n       接收轮廓数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0` 或请求不自洽（`mode` 越界 / `faces` 越界）。
 * @retval XN_STALE_HANDLE `partBody` 句柄悬空。
 * @retval XN_WRONG_PARTITION `partBody` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_MATH_SINGULAR 平面法向退化（零向量 / 不可归一）。
 * @retval XN_PREP_FAULT 该体与该平面**无交线**。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note **失败契约**同 `XnGeomOps_AskFaceMetrics`：除 `XN_OVERFLOW` 外不写出参。
 */
XnStatus XnGeomOps_AskContours(int32_t part, XnHandle partBody,
                               const XnGeomOpsContourReq* req, XnGeomOpsContour* buf,
                               int32_t cap, int32_t* n);

/**
 * @brief 把一条轮廓沿法向偏置（正 = 向外，负 = 向内）（两段式）。[STABLE]
 * @param[in]  frame 运算坐标系（`structSize` 必须为 `sizeof(XnGeomOpsFrame)`）。
 * @param[in]  src   源轮廓（**借用视图**；`nSrc` 条，点在 `frame` 的平面内）。
 * @param[in]  nSrc  源轮廓条数。
 * @param[in]  dist  偏置距离（mm；正 = 沿 `frame.normal` 向外，负 = 向内）。
 * @param[out] out   接收结果多边形（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap   `out` 的容量（元素数）。
 * @param[out] n     接收结果条数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`out` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0`、`nSrc < 0` 或 `dist` 非有限。
 * @retval XN_MATH_SINGULAR 坐标系退化（法向为零向量）。
 * @retval XN_MATH_SELF_INTERSECT **偏置结果自交** ⇒ 拒绝（不裁成非流形）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note **★ 自交判据必须由本层兜住**：几何内核的多边形偏置算子**无自交检测**
 *       （其容差参数被忽略，且不做尖角圆弧）⇒ 自交轮廓会**静默产出坏刀路**
 *       ⇒ 该判据在**本层**实现：检出自交即返回 `XN_MATH_SELF_INTERSECT` 并
 *       **拒绝**（**不裁剪**——裁剪属"自动修正运动"，AGENTS §3.3 禁止）。
 * @note **失败契约**同 `XnGeomOps_AskFaceMetrics`：除 `XN_OVERFLOW` 外不写出参。
 */
XnStatus XnGeomOps_OffsetContour(const XnGeomOpsFrame* frame, const XnGeomOpsContour* src,
                                 int32_t nSrc, double dist, XnGeomOpsPoly* out, int32_t cap,
                                 int32_t* n);

/**
 * @brief 两条二维多边形的布尔运算（两段式）。[STABLE]
 * @param[in]  frame 运算坐标系（`structSize` 必须为 `sizeof(XnGeomOpsFrame)`）。
 * @param[in]  a     多边形甲（**借用视图**；点在 `frame` 的平面内）。
 * @param[in]  b     多边形乙（**借用视图**；点在 `frame` 的平面内）。
 * @param[in]  op    布尔操作码（取值域见 `XnGeomOpsPolyOp`）。
 * @param[out] out   接收结果多边形（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap   `out` 的容量（元素数）。
 * @param[out] n     接收结果条数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`out` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0` 或 `op` 越界（含 `XN_GEOPS_POP_NONE`）。
 * @retval XN_MATH_SINGULAR 坐标系退化（法向为零向量）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note **失败契约**同 `XnGeomOps_AskFaceMetrics`：除 `XN_OVERFLOW` 外不写出参。
 */
XnStatus XnGeomOps_CombineContours(const XnGeomOpsFrame* frame, const XnGeomOpsPoly* a,
                                   const XnGeomOpsPoly* b, XnGeomOpsPolyOp op,
                                   XnGeomOpsPoly* out, int32_t cap, int32_t* n);

/**
 * @brief 以刀具沿刀路扫掠，量出被去除的体积。[STABLE]
 * @param[in]  part    所属分区号（非负）。
 * @param[in]  partBody 零件体的**外部引用句柄**。
 * @param[in]  path    刀路点列（零件系，mm；借用视图，调用方持有）。
 * @param[in]  nPath   `path` 的元素数。
 * @param[in]  toolR   刀具半径（mm；须为有限正数）。
 * @param[out] out     接收体积结果（`structSize` 必须为 `sizeof(XnGeomOpsCut)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针、`nPath < 0` 或 `toolR` 非有限 / 非正。
 * @retval XN_STALE_HANDLE `partBody` 句柄悬空。
 * @retval XN_WRONG_PARTITION `partBody` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_OVERFLOW 扫掠体的中间表示超出可承载规模。
 * @retval XN_MATH_NO_CONVERGE 扫掠体求交**不收敛**（迭代未收敛即失败）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note **确定性**：本入口的扫掠体按**刀路点序**构造（不排序、不重排）⇒
 *       同一刀路逐位可复现。
 * @note **失败契约**：除 `XN_OVERFLOW` 外的一切失败**不改写** `out`。
 */
XnStatus XnGeomOps_CutByToolpath(int32_t part, XnHandle partBody, const XnVec3* path,
                                 int32_t nPath, double toolR, XnGeomOpsCut* out);

/**
 * @brief 判定一点相对零件体的位置（内 / 外 / 面上）。[STABLE]
 * @param[in]  part    所属分区号（非负）。
 * @param[in]  partBody 零件体的**外部引用句柄**。
 * @param[in]  p       待判定的点（零件系，mm；须为有限）。
 * @param[in]  tol     面上判定的容差（mm；须为有限非负）。
 * @param[out] out     接收分类结果（取值域见 `XnGeomOpsClass`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为空，或 `p` / `tol` 非有限，或 `tol < 0`。
 * @retval XN_STALE_HANDLE `partBody` 句柄悬空。
 * @retval XN_WRONG_PARTITION `partBody` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_MATH_SINGULAR 判定所需的几何基座退化。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note 落在面上（`XN_GEOPS_CLASS_ON`）的判据是"到表面的距离 <= `tol`"⇒
 *       `tol` 直接决定该分类的宽窄，调用方须按工艺需要显式给出。
 * @note **失败契约**：失败时**不改写** `out`（调用方读到的是自己的旧值）。
 */
XnStatus XnGeomOps_ClassifyPoint(int32_t part, XnHandle partBody, XnVec3 p, double tol,
                                 XnGeomOpsClass* out);

/**
 * @brief 取零件体上距给定点最近的点及其距离。[STABLE]
 * @param[in]  part    所属分区号（非负）。
 * @param[in]  partBody 零件体的**外部引用句柄**。
 * @param[in]  p       查询点（零件系，mm；须为有限）。
 * @param[in]  tol     搜索容差（mm；须为有限非负；限定搜索范围）。
 * @param[out] out     接收最近点结果（`structSize` 必须为 `sizeof(XnGeomOpsNear)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM `out` 为空，或 `p` / `tol` 非有限，或 `tol < 0`。
 * @retval XN_STALE_HANDLE `partBody` 句柄悬空。
 * @retval XN_WRONG_PARTITION `partBody` 属其它分区，或当前线程未绑定 `part`。
 * @retval XN_MATH_SINGULAR 最近点求解的几何基座退化。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK，或该原语本波**尚未实现**。
 * @note 未找到最近点时 `out->valid` 为 0（此时 `point` 与 `dist` 无意义）；
 *       **失败路径不改写** `out`（"没找到"是成功结论，不是失败）。
 */
XnStatus XnGeomOps_AskNearest(int32_t part, XnHandle partBody, XnVec3 p, double tol,
                              XnGeomOpsNear* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_GEOMOPS_H */
