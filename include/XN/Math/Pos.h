/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Pos.h
 *  模块:   math（L1 CAM 数学） / pos（位置与向量）
 *  职责:   三维/二维点向量、坐标系框架、刀轴单位向量的值类型定义
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **POD 值类型、零开销、禁异常**（`00 篇 §2` P4）。所有几何数值在本头以
 *      裸 `double` 承载，不引入 XK 的 `XkVec3`——理由有二：① ABI 独立，两套
 *      几何栈的内存布局与演进节奏不同，耦合会让 XN 的 ABI 冻结被 XK 的版本
 *      绑架；② CAM 需要额外维度（单位、容差、刀轴语义），强行塞进通用 Vec3
 *      会让每个调用点都要额外传容差参数。
 *
 *      **单位纪律（CAM 特有，易被忽视）**：本引擎**内部统一 mm**，进给内部统一
 *      mm/min，转速内部统一 rpm。不在引擎内部混用 m/min 与 mm/min，是因为五轴
 *      恒线速计算里两者混算会产生数量级错误（研究资料 §6.2 记载的 G-code 单位
 *      陷阱）。单位换算只允许发生在两个边界：① NC 输出（按控制器方言）；② 宿主
 *      API 的显式换算函数（`XnUnit_Convert`）。
 *
 *      **刀轴向量的不变量**：任何进入刀路 IR 的 `XnAxis` 都必须为单位向量。
 *      引擎在 `XnAxis_Normalize` 处统一强制一次，而非让每个策略各自记得归一化
 *      ——后者是五轴 bug 的经典来源（IK 对非单位向量的长度分量会解出错误的旋转角）。
 *------------------------------------------------------------------------------
 *  依赖:   core/status
 *  导出:   XnVec3、XnVec2、XnFrame、XnAxis、XnAxis_Normalize、XnUnit_Convert
 *  不变量: XnVec3 分量恒有限（无 NaN/Inf 进入引擎）；XnAxis 恒为单位长度
 *  线程:   immutable（纯值类型）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-12  rev1  初版（阶段一：CAM 数学基座契约冻结）
 *============================================================================*/
#ifndef XN_MATH_POS_H
#define XN_MATH_POS_H

#include <stdint.h>

#include "XN/Core/Status.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 三维点/向量（内部单位 mm）[STABLE] */
typedef struct XnVec3 {
    double x;  ///< X 分量
    double y;  ///< Y 分量
    double z;  ///< Z 分量
} XnVec3;

/// 刀轴向量（单位向量，自刀尖指向刀柄外侧）[STABLE]
/// @invariant 长度恒为 1（由 `XnAxis_Normalize` 强制）
typedef XnVec3 XnAxis;

/// 二维点/向量（工艺基准面内坐标）[STABLE]
typedef struct XnVec2 {
    double x;  ///< X 分量
    double y;  ///< Y 分量
} XnVec2;

/// 右手坐标系框架（原点 + 主轴 + 参考轴）[STABLE]
typedef struct XnFrame {
    XnVec3 origin;  ///< 原点
    XnAxis z;       ///< 主轴（单位向量）
    XnVec3 x;       ///< 参考轴（单位向量，垂直于 z）
    XnVec3 y;       ///< 副轴（单位向量，`y = z × x`）
} XnFrame;

/// 物理单位（仅用于边界换算与报表显示）[STABLE]
typedef enum XnUnit {
    XN_UNIT_MM      = 0,  ///< 毫米（引擎内部长度单位）
    XN_UNIT_INCH    = 1,  ///< 英寸
    XN_UNIT_M       = 2,  ///< 米（内部仅用于线速换算：m/min）
    XN_UNIT_MM_MIN  = 3,  ///< 毫米/分钟（引擎内部进给单位）
    XN_UNIT_M_MIN   = 4,  ///< 米/分钟（仅恒线速路径使用）
    XN_UNIT_RPM     = 5,  ///< 转/分钟（引擎内部转速单位）
    XN_UNIT_SEC     = 6   ///< 秒（仅报表）
} XnUnit;

/**
 * @brief 刀轴向量归一化，就地写入单位向量。[STABLE]
 * @param[in,out] axis 待归一化向量（非零长度时按原方向归一化）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_MATH_SINGULAR `axis` 长度为 0，无法定向。
 * @note **就地修改且失败时不改写**：长度为 0 时 `*axis` 保持调用方原值，
 *       调用方据此判定"此处无有效刀轴"，而不是拿到一个被写成零的向量。
 */
XnStatus XnAxis_Normalize(XnAxis* axis);

/**
 * @brief 单位换算（长度 / 进给速度）。[STABLE]
 * @param[in] value     源数值。
 * @param[in] from      源单位。
 * @param[in] to        目标单位。
 * @param[out] converted 接收换算结果。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 单位组合不可换算（如 mm → rpm）。
 * @note 转速**不做**换算——转速只受主轴档位与机床限位约束，不经长度单位。
 */
XnStatus XnUnit_Convert(double value, XnUnit from, XnUnit to, double* converted);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_MATH_POS_H */