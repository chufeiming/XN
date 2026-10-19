/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   XRef.h
 *  模块:   core（L0 底座） / xref（外部引用桥）
 *  职责:   登记与解回「指向外部几何内核实体的引用」（XK 接入阶段 1）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **桥的两端各说各的话**：XN 的实体句柄（`XnHandle`）与几何内核的实体句柄
 *      是两套互不通用的编码——`XN/Core/Handle.h` 的说明段写死了「两套句柄互不
 *      通用，不做兼容混用……跨 XN/XK 的引用一律经『外部引用』对象解引用，不
 *      共享句柄」。本头就是那个『外部引用』对象的契约面。
 *
 *      **公共头里不出现外部几何内核的类型（硬约束）**：本头**不 include** 任何
 *      几何内核的头，**不出现**任何 `Xk*` 类型；`XnXRef` 只用 `uint64_t` /
 *      `uint32_t` 这类**与内核版本无关的定宽整数**承载外部句柄，**只有实现侧
 *      知道它是什么、怎么解释**。理由：公共头是 ABI 冻结面，把外部内核的类型
 *      写进来等于让 XN 的 ABI 随几何内核版本漂移（`docs/XK接入评估.md` §3.4
 *      「强烈建议不走这条路」）。副作用是依赖门禁的外部内核头白名单保持空集。
 *      ※ 定宽整数**不是**外部内核的类型：它不携带该内核的类型语义与布局，
 *        故不构成 ABI 传染。
 *
 *      **载荷落在既有槽位上，不新增枚举值**：`XN_STORE_BODY`（`XN/Core/Store.h:81`）
 *      的语义本就是「外部几何实体（体 / 网格；毛坯、夹具、零件体）」，且实体表
 *      只管槽位唯一与世代正确、**不解释载荷内容**（`Store.h:196-198`）⇒ 载荷
 *      结构由本桥定义，实现侧持有。
 *
 *      **本桥不拥有外部实体的生命周期**：销毁 XN 侧的引用实体
 *      （`XnStore_Destroy`）**不**释放外部几何体——外部实体的所有权归导入方。
 *      本桥只保证「引用 ↔ 外部句柄」的对应关系不被静默改写。
 *
 *      **本桥不依赖几何能力**：存取一条引用不需要几何 ⇒ 在未接入几何内核的
 *      构型下**照常可用**（不返回 `XN_NOT_IMPLEMENTED`）；引用**指向的实体是否
 *      还活着**，由消费方（接入几何内核后的几何入口）负责校验。**不依赖几何的
 *      簿记必须真实实现**（`AGENTS.md` §3.4 诚实桩原则的后半句）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/thread、core/store（同层向下，无环）
 *  导出:   XnXRefKind、XnXRef、XnBody_Attach、XnBody_Resolve
 *  不变量: 引用实体的类别恒为 XN_STORE_BODY；载荷中的外部句柄一经登记不再改写；
 *          引用实体不跨分区解析（跨区必返 XN_WRONG_PARTITION）
 *  线程:   partition-confined（分区即锁域，实体表内部不加锁；调用线程须已绑定该分区）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（XK 接入阶段 1：外部引用桥；
 *                    `docs/XK接入评估.md` §⑥ 阶段 1「外部引用桥 + 有效容差」）
 *============================================================================*/
#ifndef XN_CORE_XREF_H
#define XN_CORE_XREF_H

#include <stdint.h>

#include "XN/Core/Status.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Thread.h"
#include "XN/Core/Store.h"

#ifdef __cplusplus
extern "C" {
#endif

/// 外部引用类别（实体类标签；枚举即 ABI，只追加不改值）。[EVOLVING]
typedef enum XnXRefKind {
    XN_XREF_NONE = 0, ///< 哨兵（不映射任何引用；仅用于"类别未指定"）
    XN_XREF_BODY = 1, ///< 外部几何内核的**体**（零件 / 毛坯 / 夹具）
    XN_XREF_MESH = 2  ///< 外部几何内核的**网格**（离散产物）
} XnXRefKind;

/// 外部引用载荷（版本化；**不含任何外部几何内核的类型**）。[EVOLVING]
typedef struct XnXRef {
    int32_t  structSize;  ///< 必须为 `sizeof(XnXRef)`；版本化打头
    int32_t  kind;        ///< 引用类别（`XnXRefKind`；不得为 `XN_XREF_NONE`）
    uint64_t xkHandle;    ///< 外部几何内核的实体句柄（**不透明** 64 位整数；仅实现侧解释）
    uint32_t xkSession;   ///< 外部几何内核的会话号（0 = 未绑定；容差与归属的来源）
    uint32_t xkPartition; ///< 外部几何内核的分区号（0 = 未绑定；句柄的分区归属）
} XnXRef;

/**
 * @brief 登记一条外部几何引用：在分区实体表里占一个 `XN_STORE_BODY` 槽位。[EVOLVING]
 * @param[in]  part 所属分区（引用实体建在该分区）。
 * @param[in]  ref  引用载荷（`ref->structSize` **必须**为 `sizeof(XnXRef)`）。
 * @param[out] out  接收引用实体句柄。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为空、`structSize` 不符、`kind` 非法，或 `xkHandle` 为 0。
 * @retval XN_OVERFLOW 实体数或载荷字节超配额（**不占用槽位**）。
 * @retval XN_OOM 载荷分配失败。
 * @note 载荷落在**既有**的 `XN_STORE_BODY` 槽位里，**不新增实体类别**
 *       （`XN/Core/Store.h:81`），故本入口不改动任何既有枚举值。
 * @note **不校验外部句柄的有效性**：本入口只登记**数值**；该数值是否指向一个
 *       活着的外部实体，由消费方在接入几何内核后校验。本桥不拥有外部实体的
 *       生命周期——销毁引用实体（`XnStore_Destroy`）**不**释放外部几何体。
 * @see XnBody_Resolve
 */
XnStatus XnBody_Attach(XnPartition* part, const XnXRef* ref, XnHandle* out);

/**
 * @brief 解回一条外部几何引用：把 `XN_STORE_BODY` 句柄还原成引用载荷。[EVOLVING]
 * @param[in]  part 所属分区（引用实体所在分区）。
 * @param[in]  xref 待解析的引用实体句柄。
 * @param[out] out  接收引用载荷（`out->structSize` **必须**为 `sizeof(XnXRef)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 形参为空、`structSize` 不符、句柄**不是**引用实体
 *                     （类别非 `XN_STORE_BODY`），或载荷标记不匹配。
 * @retval XN_STALE_HANDLE 句柄悬空（世代号不匹配）。
 * @retval XN_WRONG_PARTITION 句柄属其它分区。
 * @note **失败路径不改写调用方出参**（`AGENTS.md` §3.3）：除 `XN_OVERFLOW`
 *       外，一切失败都不写 `*out`。
 * @note 跨分区引用在解引用入口即被拦截（`XN/Core/Thread.h` 的
 *       `XnThread_CheckPartition`）——放行会让调用方拿到"看起来合法"的句柄却读
 *       到别处的实体，且无异常、无越界、无告警。
 * @see XnBody_Attach
 */
XnStatus XnBody_Resolve(const XnPartition* part, XnHandle xref, XnXRef* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_XREF_H */
