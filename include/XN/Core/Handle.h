/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Handle.h
 *  模块:   core（L0 底座） / handle（句柄）
 *  职责:   引擎内一切实体引用的 64 位类型化句柄定义与编解码
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **句柄是唯一的实体引用形式**，禁止在公共 API 中外泄裸指针。实体一律驻留
 *      Partition 实体表（Slot + Generation），句柄把它编码成 64 位整数：这样
 *      ① 调用方无法意外解引用/伪造；② 世代号（gen）使"悬垂句柄"可被检出而不是
 *      变成野指针；③ 跨模块传递是纯值拷贝，无所有权歧义。
 *
 *      **位宽分配的论证**（与 XK 一致但针对 CAM 调整）：刀具库、工序树、刀路、
 *      机床模型都是**小集合**，而刀路点/仿真体素才是百万级。故把位宽让给 slot：
 *      `partition:16 | slot:36 | gen:12`。36 位 slot 可容纳 687 亿个槽位，远超任何
 *      单个 Partition 的真实实体数；12 位世代号意味着同一槽位被回收复用 4096 次
 *      后旧句柄才可能"假命中"——对单次加工会话而言，12 位已足够。
 *
 *      **与 XK 句柄的差异（刻意）**：XK 用 24/32/8，XN 改为 16/36/12。理由是
 *      CAM 的 Partition 数量远少于 CAD 会话（一条产线也就几十条），而刀路相关的
 *      实体（Operation/Group/Setup/刀路段块）数量远超几何实体。两套句柄互不通用，
 *      **不做兼容混用**——跨 XN/XK 的引用一律经"外部引用"对象解引用，不共享句柄。
 *------------------------------------------------------------------------------
 *  依赖:   core/status（仅状态码与诊断约定，本头不引入几何或实体依赖）
 *  导出:   XnHandle、XN_HANDLE_NULL、XN_MAKE_HANDLE / XN_HANDLE_PARTITION /
 *          XN_HANDLE_SLOT / XN_HANDLE_GEN、XnHandle_Valid
 *  不变量: 无效句柄恒等于 XN_HANDLE_NULL(0)；gen 永不为 0（0 保留给空句柄）
 *  线程:   immutable（纯值编解码，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（阶段一：Core 底座契约冻结）
 *============================================================================*/
#ifndef XN_CORE_HANDLE_H
#define XN_CORE_HANDLE_H

#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 引擎统一句柄（64 位：`partition:16 | slot:36 | gen:12`）。[STABLE]
 *
 *  @note 这是**不透明整数**，其位域**不构成对外契约的一部分**——外部只能经
 *        `XN_HANDLE_*` 宏访问字段，不得手工移位。宏的存在正是为了让将来调整
 *        位宽分配时只改本头一处。
 */
typedef int64_t XnHandle;

/// 空句柄（唯一无效值）[STABLE]
#define XN_HANDLE_NULL           (XN_CAST(XnHandle, 0))

#define XN_HANDLE_PART_SHIFT     0   ///< 分区位起始 bit
#define XN_HANDLE_SLOT_SHIFT     16  ///< 槽区位起始 bit
#define XN_HANDLE_GEN_SHIFT      52  ///< 世代区位起始 bit

#define XN_HANDLE_PART_MASK      (XN_CAST(int64_t, 0xFFFF))      ///< 分区位掩码（16 位）
#define XN_HANDLE_SLOT_MASK      (XN_CAST(int64_t, 0xFFFFFFFFF)) ///< 槽区位掩码（36 位）
#define XN_HANDLE_GEN_MASK       (XN_CAST(int64_t, 0xFFF))       ///< 世代区位掩码（12 位）

/* ⚠️ 以下全部经 `XN_CAST`（见 Status.h）而非裸 C 风格转换。
 * 2026-10-13 实测：契约测试 `TestMacros.cpp` 真的去组装句柄时，裸 C 风格转换
 * 命中 `-Wold-style-cast -Werror` 而编译失败。此前库层从不使用这些宏、
 * 宏不展开 ⇒ 缺陷不显形。教训同 `XN_MAKE_STATUS`：**宏体里的问题，
 * 在没人用它之前不会存在**。 */

/// 组装句柄（供引擎内部实体表使用；外部不应手工调用）
///
/// ⚠️ **rev2：slot 不再截断为 `uint32`**（2026-10-13，契约测试 `Macros.HandleSlotWidth`
/// 实测发现）。初版写作 `XN_CAST(uint64_t, XN_CAST(uint32_t, slot))`，与本头
/// 声明的 `slot:36` **直接矛盾**：`XN_MAKE_HANDLE(1, 2^32, 7)` 会被截成 slot=0，
/// 即两个不同实体拿到**同一个句柄**。这不是"取值边界差异"，是**实体寻址失效**。
/// 现改为不截断，掩码自然承担位宽收敛（slot 上界由 `XN_HANDLE_SLOT_MASK` 界定）。
#define XN_MAKE_HANDLE(part, slot, gen)                                            \
    (((XN_CAST(int64_t, XN_CAST(uint16_t, part)) << XN_HANDLE_PART_SHIFT) &        \
      (XN_HANDLE_PART_MASK << XN_HANDLE_PART_SHIFT)) |                             \
     ((XN_CAST(int64_t, XN_CAST(uint64_t, slot)) << XN_HANDLE_SLOT_SHIFT) &        \
      (XN_HANDLE_SLOT_MASK << XN_HANDLE_SLOT_SHIFT)) |                             \
     ((XN_CAST(int64_t, XN_CAST(uint16_t, gen)) << XN_HANDLE_GEN_SHIFT) &          \
      (XN_HANDLE_GEN_MASK << XN_HANDLE_GEN_SHIFT)))

/// 取分区号（[0, 65535]）[STABLE]
#define XN_HANDLE_PARTITION(h)                                                     \
    (XN_CAST(int32_t,                                                              \
             ((XN_CAST(uint64_t, h) >> XN_HANDLE_PART_SHIFT) &                     \
              XN_CAST(uint64_t, XN_HANDLE_PART_MASK))))

/// 取槽位号（[0, 68719476735]）[STABLE]
#define XN_HANDLE_SLOT(h)                                                          \
    (XN_CAST(int64_t,                                                             \
             ((XN_CAST(uint64_t, h) >> XN_HANDLE_SLOT_SHIFT) &                    \
              XN_CAST(uint64_t, XN_HANDLE_SLOT_MASK))))

/// 取世代号（[1, 4095]；0 属非法，仅空句柄所有）[STABLE]
#define XN_HANDLE_GEN(h)                                                          \
    (XN_CAST(int32_t,                                                             \
             ((XN_CAST(uint64_t, h) >> XN_HANDLE_GEN_SHIFT) &                     \
              XN_CAST(uint64_t, XN_HANDLE_GEN_MASK))))

/**
 * @brief 判定句柄是否形如一个**可能的**有效句柄（结构性检查）。[STABLE]
 * @param[in] h 待检句柄。
 * @return 非 0 表示非空且世代号非 0；0 表示 `XN_HANDLE_NULL` 或世代号为 0。
 * @note **仅做结构检查，不查实体表**——它不能证明句柄仍然存活。
 *       真正的存活校验由各实体的读取入口承担：它们在世代号不匹配时返回
 *       `XN_STALE_HANDLE`（例如 `XnTool_Ask`、`XnMachine_Ask`）。
 *       把本函数命名为 Valid 而非 Check 是刻意的——见上文"注意"段。
 * @see `XN_STALE_HANDLE`（存活校验的真实失败码）
 */
int32_t XnHandle_Valid(XnHandle h);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_CORE_HANDLE_H */