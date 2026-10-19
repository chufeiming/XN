/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   GeomSet.h
 *  模块:   geomprep（L4 几何准备） / geomset（加工几何集合与分类视图）
 *  职责:   加工面集合实体、面语义分组、法向簇/连通域查询与不可达报告的承载
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **GeomSet 是"索引 + 标注"层，不复制几何**（《04 篇》§6.1）。真正的 B-Rep
 *      数据仍住在 XK 实体表里，本层只持有体引用与**几何集内下标**。之所以把分类
 *      前置成显式集合，而不让策略在运行时逐面查询类型：CAD 交付的 20 万–200 万
 *      面里真正需要刀路的面可能只占 5%（《04 篇》§1），而"底面/侧壁面/加工面"
 *      是 CAM 独有的语义——XK 没有"这个面是给侧铣策略用的"这种概念。
 *
 *      **分类视图存下标而非 XK 面句柄**（《04 篇》§6.2）：缝合会产生新体，届时
 *      原面句柄全部失效；而"几何集内第 k 个面"在几何集自身生命周期内恒定，
 *      还省一次句柄解引用。代价是面下标**只在同一个 GeomSet 内有意义**，跨几何集
 *      不可传递——这一条写进了每个下标出参的契约，而非只写在文件头。
 *
 *      **底面与顶面按法向符号拆开，不沿用《04 篇》§4.1 的绝对值判据**：原文判据
 *      `|n·ẑ| ≥ cos θ_floor` 把 +Z 与 −Z 并成一组，这在等高策略里够用（两组都要
 *      走 Z-Level），但**棒料车削与区域清除必须知道零件在哪一侧**；绝对值把这个
 *      信息在分类阶段就丢掉了。拆成 BASE/TOP 后 Z-Level 仍可并集取用，信息不丢。
 *
 *      **`XN_HAVE_XK` 降级契约**：本头刻意**不 `#ifdef`**——条件只约束实现，不约束
 *      调用方（函数照常导出，签名恒定，调用方无需重编译分支）。未链接 XK 时：
 *      凡需读取 XK 实体的入口（`XnGeomSet_Create`）返回 `XN_NOT_IMPLEMENTED`
 *      （Core 段、MILD 级，见 Status.h）；纯读取本层已建索引的入口（`Ask*`、
 *      `Delete`）**完全不受影响**。同理本头**不 include 任何 XK 头**——
 *      `CMakeLists.txt` 里 XK 接入是 `find_package` 可选项，硬 include 会让
 *      "无 XK 也能构建 L0 以上各层"落空，也把公共 ABI 绑到 XK 版本上
 *      （`Math/Pos.h` 说明段的同一条纪律：ABI 独立）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos
 *  导出:   XnFaceGroup、XnUnreachKind、XnPrepFault、XnUnreach、XnGeomSet、
 *          XnGeomSet_Create / _Ask / _AskGroupFaces / _AskClusterFaces /
 *          _AskDomainFaces / _AskFaceGroup / _AskUnreach / _Delete
 *  不变量: 面下标 ∈ [0, nFace)；簇 id ∈ [0, nCluster)；域 id ∈ [0, nDomain)；
 *          四个分组视图的下标两两不相交，并集是全部面的子集；
 *          `unreach[i].tolEff` 恒等于 `geomSet->tolEff`（同一次判定的容差）
 *  线程:   partition-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（阶段一：L4 几何准备契约冻结；`XnPrepFault` 定义于
 *                    本头，以兑现 Status.h 对该类型的引用而不改动既有头）
 *============================================================================*/
#ifndef XN_GEOMPREP_GEOMSET_H
#define XN_GEOMPREP_GEOMSET_H

#include <stdint.h>

#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 加工面语义分组（供 L6 策略按语义分派）[STABLE]
typedef enum XnFaceGroup {
    XN_FACEGRP_NONE = 0,  ///< 未分组（人工剔除的面；不落在任何分组视图里）
    XN_FACEGRP_BASE = 1,  ///< 底面（外法向指向毛坯 −Z 侧；等高 Z-Level / 区域清除）
    XN_FACEGRP_TOP  = 2,  ///< 顶面（外法向指向毛坯 +Z 侧；Z-Level 的抬刀参考面）
    XN_FACEGRP_WALL = 3,  ///< 侧壁面（近法向侧壁；3 轴侧铣轮廓）
    XN_FACEGRP_MACH = 4   ///< 加工面（自由曲面：未归入基准/侧壁者；流线/投影/5 轴）
} XnFaceGroup;

/// 不可达特征类别（判据见《04 篇》§2.2 判定表）[STABLE]
typedef enum XnUnreachKind {
    XN_UNREACH_NONE      = 0,  ///< 哨兵：未分类（非有效记录）
    XN_UNREACH_INFILLET  = 1,  ///< 内圆角 ρ < R_eff：刀具进不去
    XN_UNREACH_OUTFILLET = 2,  ///< 外圆角 ρ < r_edge_min：锐边不可保
    XN_UNREACH_STEP      = 3,  ///< 台阶 h < A_p_min：不可分层
    XN_UNREACH_SLOT      = 4,  ///< 窄槽 w < 2·R_eff：刀具进不去
    XN_UNREACH_SLENDER   = 5,  ///< 深径比 h/w 超上限：刀具刚性不足
    XN_UNREACH_THINWALL  = 6   ///< 薄壁 t < 2·R_eff：两侧不可同时加工
} XnUnreachKind;

/// 单条不可达特征记录（与 XK `XkFault` 同构：分级 + 量化 + 可定位 + 可复现）[STABLE]
typedef struct XnUnreach {
    XnUnreachKind kind;   ///< 特征类别（决定 `size` 的取值含义）
    int32_t      elem;    ///< 定位下标（索引域见文件头"索引域"约定；-1 = 不可定位）
    double       size;    ///< 量化值（mm）：按 kind 取 ρ / h / w / t 之一
    double       reqREff; ///< 加工该特征所需的最小刀具半径（mm）
    XnVec3       at;      ///< 位置代表点（零件系，mm）
    double       tolEff;  ///< 本条判定所用的有效容差（mm；复现性关键）
} XnUnreach;

/// 几何集合属性视图（`XnGroup.geomSet` 所指实体的内容）[EVOLVING]
typedef struct XnGeomSet {
    int32_t  structSize;        ///< 必须为 `sizeof(XnGeomSet)`；版本化打头
    int32_t  nFace;             ///< 几何集内面总数；面下标取值域 `[0, nFace)`
    int32_t  nCluster;          ///< 法向簇数；簇 id 取值域 `[0, nCluster)`
    int32_t  nDomain;           ///< 连通域数；域 id 取值域 `[0, nDomain)`
    XnHandle body;              ///< XK 零件体（原始，未简化）的外部引用句柄
    XnHandle sewBody;           ///< 缝合/治愈后体的外部引用句柄；0 = 未缝合
    int32_t  nBase;             ///< 底面下标数
    int32_t  pad0;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const int32_t* baseFaces;   ///< 底面下标（借用视图，随实体表；不可释放/改写）
    int32_t  nTop;              ///< 顶面下标数
    int32_t  pad1;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const int32_t* topFaces;    ///< 顶面下标（借用视图，同上）
    int32_t  nWall;             ///< 侧壁面下标数
    int32_t  pad2;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const int32_t* wallFaces;   ///< 侧壁面下标（借用视图，同上）
    int32_t  nMach;             ///< 加工面（自由曲面）下标数
    int32_t  pad3;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const int32_t* machFaces;   ///< 加工面下标（借用视图，同上）
    int32_t  nUnreach;          ///< 不可达特征报告长度
    int32_t  pad4;              ///< 显式填充（保持 8 字节对齐；ABI 保留位）
    const XnUnreach* unreach;   ///< 不可达特征报告（借用视图，随实体表）
    double   tolEff;            ///< 本几何集全部判定的有效容差（mm）
} XnGeomSet;

/**
 * @brief 创建加工几何集合实体（体引用 + 四类分组视图 + 不可达报告）。[STABLE]
 * @param[in]  part     所属分区号。
 * @param[in]  partBody XK 零件体的外部引用句柄（原始几何，不简化）。
 * @param[in]  sewBody  缝合/治愈后体的外部引用句柄（0 = 未缝合，用 `partBody`）。
 * @param[in]  arena    Arena（分组数组与报告在其中分配；由调用方持有并释放）。
 * @param[out] out      接收几何集合句柄（挂到 `XnGroup.geomSet` 的就是它）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法（`out`/`arena` 为空）。
 * @retval XN_STALE_HANDLE 体引用悬空。
 * @retval XN_PREPFAULT_NONMANIFOLD 缝合配对不自洽（《04 篇》§3.1 Step 3 的非流形检查）。
 * @retval XN_OOM Arena 配额不足（百万面零件的分组数组可到数十 MB）。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK（`XN_HAVE_XK` 未定义）时的**降级返回**。
 * @note **不做几何简化**（《04 篇》§2.1 核心裁决）：本入口只建立索引与标注，
 *       一律不改写零件几何——零件 B-Rep 是 L9 仿真与 L11 报表的验收基准。
 */
XnStatus XnGeomSet_Create(int32_t part, XnHandle partBody, XnHandle sewBody,
                          XnArena* arena, XnHandle* out);

/**
 * @brief 读取几何集合属性视图。[STABLE]
 * @param[in]  h   几何集合句柄。
 * @param[out] out 接收属性视图（`out->structSize` 必须为 `sizeof(XnGeomSet)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针或 `structSize` 不符。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 标量字段为**值拷贝**，四个指针字段与 `unreach` 为**借用视图**：生命周期随
 *       产生它的几何集合实体（实体表），一律 `const`、调用方不得释放或改写；
 *       需跨生命周期持有请深拷贝到宿主内存（《17 篇》§3.1.3）。
 */
XnStatus XnGeomSet_Ask(XnHandle h, XnGeomSet* out);

/**
 * @brief 取某一语义分组下的面下标（两段式）。[STABLE]
 * @param[in]  h     几何集合句柄。
 * @param[in]  group 语义分组（`XN_FACEGRP_NONE` 恒返回空组，见下）。
 * @param[out] faces 接收面下标（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap   `faces` 的容量（元素数）。
 * @param[out] n     接收面数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`faces` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @retval XN_NOT_IMPLEMENTED 未链接 XK 时本入口仍可用（读的是本层已建索引）。
 * @note **失败契约**（《17 篇》§3.1 主表）：除 `XN_OVERFLOW` 外的一切失败
 *       **必须不写** `*n` 与 `faces`——写 0 与"分组为空"不可区分。
 *       `*n` 只在 `XN_OK` / `XN_OVERFLOW` 时有意义，**判码在前、读 `*n` 在后**。
 * @note `XN_FACEGRP_NONE` 恒返回 `XN_OK` 且 `*n = 0`：未分组面不落在任何分组
 *       视图里，调用方需要它们时用 `nFace` 减去四组之和自取。
 */
XnStatus XnGeomSet_AskGroupFaces(XnHandle h, XnFaceGroup group, int32_t* faces,
                                 int32_t cap, int32_t* n);

/**
 * @brief 取某一法向簇下的面下标（两段式）。[STABLE]
 * @param[in]  h      几何集合句柄。
 * @param[in]  cluster 簇 id（取值域 `[0, nCluster)`）。
 * @param[out] faces  接收面下标（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap    `faces` 的容量（元素数）。
 * @param[out] n      接收面数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`faces` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0` 或 `cluster` 越界。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **失败契约**同 `XnGeomSet_AskGroupFaces`：除 `XN_OVERFLOW` 外不写出参。
 * @note 簇的含义是**法向 + 面积过滤**（《04 篇》§4.1 Step 1–2），与语义分组不是
 *       一一对应：同一簇内的面可能被分到 BASE 与 TOP 两侧，故取簇请用本入口，
 *       按策略语义取面请用 `XnGeomSet_AskGroupFaces`。
 */
XnStatus XnGeomSet_AskClusterFaces(XnHandle h, int32_t cluster, int32_t* faces,
                                   int32_t cap, int32_t* n);

/**
 * @brief 取某一连通域下的面下标（两段式）。[STABLE]
 * @param[in]  h      几何集合句柄。
 * @param[in]  domain 连通域 id（取值域 `[0, nDomain)`）。
 * @param[out] faces  接收面下标（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap    `faces` 的容量（元素数）。
 * @param[out] n      接收面数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`faces` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针、`cap < 0` 或 `domain` 越界。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **失败契约**同 `XnGeomSet_AskGroupFaces`：除 `XN_OVERFLOW` 外不写出参。
 * @note 连通域用于"一次装夹下的多个独立零件/岛屿"：区域清除与 5 轴策略需要
 *       逐岛规划 z 向层，否则会在岛间无材料区生成空刀轨。
 */
XnStatus XnGeomSet_AskDomainFaces(XnHandle h, int32_t domain, int32_t* faces,
                                  int32_t cap, int32_t* n);

/**
 * @brief 查单个面的语义分组。[STABLE]
 * @param[in]  h    几何集合句柄。
 * @param[in]  face 面下标（取值域 `[0, nFace)`）。
 * @param[out] out  接收分组（`XN_FACEGRP_NONE` 表示未分组）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 空指针。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note 这是 `XnGeomSet_AskGroupFaces` 的反查方向，供 UI 拾取单个面后显示其
 *       归属用；**策略批量取面应走分组入口**，逐面调用会在百万面件上退化成遍历。
 */
XnStatus XnGeomSet_AskFaceGroup(XnHandle h, int32_t face, XnFaceGroup* out);

/**
 * @brief 取不可达特征报告（两段式）。[STABLE]
 * @param[in]  h   几何集合句柄。
 * @param[out] buf 接收记录数组（**由调用方提供**的缓冲，容量 `cap`）。
 * @param[in]  cap `buf` 的容量（元素数）。
 * @param[out] n   接收记录数（`XN_OK` 时为已写入数；`XN_OVERFLOW` 时为**需求数**）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_OVERFLOW `cap` 不足：`*n` 写入需求数，`buf` 内容调用方**不得依赖**。
 * @retval XN_BAD_PARAM 空指针或 `cap < 0`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @note **失败契约**同 `XnGeomSet_AskGroupFaces`：除 `XN_OVERFLOW` 外不写出参。
 * @note 本入口与 `XnGeomSet_Ask` 的 `unreach` 借用视图内容相同：前者在调用方
 *       缓冲里落地（可长期持有），后者零拷贝（仅限实体生命周期内）。
 */
XnStatus XnGeomSet_AskUnreach(XnHandle h, XnUnreach* buf, int32_t cap, int32_t* n);

/**
 * @brief 删除几何集合实体。[STABLE]
 * @param[in] h 几何集合句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_STALE_HANDLE 句柄悬空。
 * @warning **不级联**：本实体持有的 `body` / `sewBody` 是**外部引用**（XK 体），
 *          删除几何集合不会删除 XK 几何。反之亦然——删除 XK 体后本实体的句柄
 *          会悬空，此时所有 `Ask*` 返回 `XN_STALE_HANDLE`。
 */
XnStatus XnGeomSet_Delete(XnHandle h);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_GEOMPREP_GEOMSET_H */