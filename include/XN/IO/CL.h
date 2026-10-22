/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   CL.h
 *  模块:   io（L12 数据交换） / cl（刀路交换格式：CL data）
 *  职责:   刀路的导入导出：CL 文本形态与紧凑二进制形态，二者逐位等价
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **CL（Cutter Location）数据交换的是"刀位 + 刀轴 + 进给 + 工艺意图"，
 *      载荷就是 `XnMove` 本身**——本层**不引入第二套运动模型**。这一条是本头
 *      全部契约的根：`XnMove` 是 IR 的唯一指令集（`Motion/Toolpath.h`），CL 只是
 *      它的另一种编码。若 CL 另立一套字段（哪怕只是"把 pt 拆成 x/y/z 两列"），
 *      则每加一个 Move 类型就要改两处，且"IR 与 CL 不一致"这类缺陷要到上机前
 *      才会暴露——那时它表现为**程序与刀路不一致的过切**。
 *
 *      **为什么必须有两种形态**：
 *      - **文本形态**：可 diff、可进版本控制、可人工审查。它是 G6 黄金快照的
 *        **天然基线**——刀路变了哪一条、变了多少，reviewer 一眼可见。
 *      - **紧凑二进制形态**：千万级刀路的文本化体积是二进制的 3–5 倍，且解析
 *        耗时数倍于生成耗时；批量交换与工程文件内嵌用它。
 *      ⇒ **两者必须等价**：同一段 IR，文本形态与二进制形态解析出的 Move 序列
 *      必须**逐字段相同**。这条由 `XnCl_Equivalent` 机器校验，不靠人记。
 *
 *      **往返必须无损（P6 确定性）**：导出再导入，得到的 Move 序列必须与原 IR
 *      **逐位等价**——除 `structSize` 与保留位 `pad0` 外的全部 25 个语义字段
 *      逐位相同。
 *      （`structSize` 是**当前构建的 ABI 事实**而非数据，导入方一律置为本地
 *      `sizeof(XnMove)`；保留位 `pad0` 恒为 0，CL 不存它——若将来它被赋予
 *      语义，CL 格式版本必须同步升 minor。）
 *
 *      **为何不能用 `%.6f`**：六位小数的十进制只有约 1e-6 的相对分辨率，而
 *      double 的尾数有 53 位（约 1e-16）。`%.6f` 写出的值**读回来不是同一个
 *      double**——误差量级 1e-6 mm 在 1000 mm 的刀路上是 1 µm 的轮廓偏差，
 *      在黄金快照里表现为"每次都不一样的最后几位"，**假性失败**且无法收敛。
 *      ⇒ 本层规定实数一律 **`%.17g`**（17 位有效数字对 binary64 是往返最短
 *      保证），**精度不可配置**——可配置的精度会让"往返无损"在某个配置下静默
 *      失效，这是比"多一个选项"坏得多的失败模式。
 *
 *      **导入不信任外部数据**（`01 篇 §8`）：字节数、Move 条数、字段取值域
 *      全部限额；**非有限值（NaN/Inf）一律拒绝**（引擎不变量：坐标恒有限）；
 *      非法 Move **结构化报错**（记录下标 + 出错位置），**绝不静默跳过**
 *      ——跳过一条非法 Move 会让刀路"看起来成功"却少一段切削，那是过切事故的
 *      典型成因。
 *      ⚠️ **定位只到"记录 + 位置"，不到"字段"**：出参 `XnClResult` **没有** `field`
 *      成员 ⇒ 导入路径**不给出字段名**（字段标识只在 `XnCl_Equivalent` 的出参
 *      `XnClDiff` 里给出）⇒ 宿主若要字段名，须自行按 `moveIndex` 复检该记录。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、motion/toolpath（IR 契约面）、io/xnformat
 *  导出:   XnClForm、XnClField、XnClOpts、XnClResult、XnClBlob、XnClDiff、
 *          XnCl_Export、XnCl_Import、XnCl_Equivalent、XnCl_FieldText
 *  不变量: 文本与二进制形态解析出的 Move 序列逐字段相同；
 *          记录字段全部必填（无缺省、无省略）；实数恒为 `%.17g` 文本 / binary64；
 *          导入的每条 Move 满足 `Toolpath.h` 的全部不变量
 *  线程:   ctx-confined（写入器与导入结果均驻留调用方提供的 Arena）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev2  ★ **订正 `XnCl_Import` 的 `@note` 里的不实承诺**（W249，
 *                    **纯注释、零 ABI**）：旧措辞承诺出参给出「记录下标 + **字段**
 *                    （`field`）+ 位置」，但 `XnClResult` **没有** `field` 成员
 *                    （`field` 只在 `XnCl_Equivalent` 的出参 `XnClDiff` 里）⇒
 *                    冻结头承诺了一个**出参结构里根本不存在的成员**。本轮把 `@note`
 *                    改为**如实描述现状**：出参给「记录下标（`moveIndex`）+ 位置
 *                    （`line` / `offset`）」，并**明确写出导入路径不给出字段名**。
 *                    **零 ABI**：未改任何声明 / 成员 / 宏 / `structSize` 语义。
 *      2026-10-19  rev1  初版（阶段二：L12 数据交换契约冻结）
 *============================================================================*/
#ifndef XN_IO_CL_H
#define XN_IO_CL_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IO/XNFormat.h"

/* ───────────────────────────────────────────────────────────────────────────
 * CL 格式规范（**本段即格式契约**；实现必须逐条满足，否则往返不成立）
 *
 * ── 文本形态文法（UTF-8；换行 LF，`opts->crlf` 非 0 时 CRLF）───────────────
 *
 *   %XN-CL <major>.<minor>     ← 格式标识与版本（**首行，强制**）
 *   %FORM TEXT                 ← 形态（强制）
 *   %UNIT MM                   ← 长度单位（强制；恒 mm，见 `Pos.h` 单位纪律）
 *   %MOVE <n>                  ← 记录条数（强制；须与实际记录行数一致）
 *   <record> × n               ← 记录行：**每条 Move 一行，行序即 IR 顺序**
 *   %END <n>                   ← 结束标记并复核条数（强制）
 *
 *   记录行文法（键值对；**字段全部必填、无缺省、无省略**）：
 *
 *   M kind=<Kind> tool=<int> pt=(<f>,<f>,<f>) axis=(<f>,<f>,<f>) feed=<f>
 *     spd=<SpeedMode> rpm=<f> rpmMax=<f> arc=<ArcPlane> sense=<ArcSense>
 *     full=<0|1> center=(<f>,<f>,<f>) radius=<f> comp=<CompMode>
 *     link=<LinkKind> jv=<0|1> a=<f> b=<f> c=<f>
 *
 *   键的**顺序固定**（如上）：解析器**按序**取键，不做名字查找。固定顺序让格式
 *   演进退化为"在行尾追加新键"，而旧解析器遇到不认识的键会**显式拒绝**而不是
 *   错位取值——错位取值的破坏力远大于"读不了新文件"。
 *
 * ── 文本形态的编码规则（**无损的来源**）────────────────────────────────────
 *
 *   ① 实数一律 `%.17g`：17 位有效数字对 IEEE-754 binary64 是**往返最短保证**
 *      （读回必得同一 double）。**禁止** `%.6f` / 默认 `%g` / 定点格式——它们
 *      写出的十进制**读不回同一个 double**，会让黄金快照"每次都差一点"。
 *   ② 实数**禁止** NaN / Inf：引擎不变量是坐标恒有限；出现即 `XN_IO_MALFORMED`。
 *   ③ 整数用十进制（可带负号）；枚举用**名字**（如 `FEED` / `XY` / `CCW`）而
 *      **不用数字**——名字在枚举值重排后依然稳定，数字不是。
 *      **名字的派生规则**：枚举标识符去掉类型前缀（`XN_MOVE_` / `XN_SPEED_` /
 *      `XN_ARC_` / `XN_COMP_` / `XN_LINK_`）后的部分，如 `XN_MOVE_FEED` → `FEED`、
 *      `XN_ARC_XY` → `XY`、`XN_LINK_NONE` → `NONE`。**同一字段内的名字必须唯一**
 *      ——本契约已满足：`kind` / `spd` / `arc` / `sense` / `comp` / `link` 六个
 *      字段各自的值集互不冲突；跨字段同名（`arc=NONE` 与 `link=NONE`）**不构成
 *      歧义**，因为字段名已经确定了该值的类型。
 *   ④ 向量写作 `(v1,v2,v3)`，分量之间**无空格**。
 *   ⑤ 小数点恒为 `.`（C 语言环境语义）；解析须用**正确舍入**的 `strtod`
 *      等价实现（glibc / MSVC 满足；自制的定点解析不满足 ⇒ 不合规）。
 *   ⑥ **不排序、不去重、不合并**：两条完全相同的记录也照写两条——重复的快移
 *      与重复的切削在仿真里不是一回事，合并会改变 IR 语义。
 *   ⑦ **工艺意图随记录走**：`kind` / `link` / `comp` / `spd` 就是意图本身，
 *      本层**不额外发明**意图字段——另立一套就会与 IR 的语义分叉。
 *   ⑧ **钻孔循环不聚合成计数**：连续若干条 `XN_MOVE_DRILL` 构成一个循环，
 *      分组边界由 `link` 标记（`Toolpath.h` 的 IR 约定）。CL **原样保留**这条
 *      序列与标记；把它折成"一个循环 + 次数"会丢失 `link` 的分组边界。
 *
 * ── 二进制形态布局（小端；8 字节对齐）────────────────────────────────────
 *
 *   头（16 字节）：
 *     0:u32 magic 'X','N','C','L' | 4:u16 versionMajor | 6:u16 versionMinor
 *     8:u32 nMoves | 12:u32 flags(=0)
 *   记录（每条 168 字节 = 164 有效 + 4 填充）：
 *     0:u32 kind | 4:i32 tool | 8:u32 speedMode | 12:u32 arcPlane
 *    16:u32 arcSense | 20:u32 comp | 24:u32 link | 28:u32 jointValid
 *    32:u32 arcFull | 36:u32 pad(=0)
 *    40:f64 feed | 48:f64 rpm | 56:f64 rpmMax
 *    64:f64 pt.x | 72:f64 pt.y | 80:f64 pt.z
 *    88:f64 axis.x | 96:f64 axis.y | 104:f64 axis.z
 *   112:f64 center.x | 120:f64 center.y | 128:f64 center.z
 *   136:f64 radius | 144:f64 a | 152:f64 b | 160:f64 c
 *
 *   ⇒ 二进制形态的 16 个 f64 与文本形态的 16 个实数字段**一一对应且顺序相同**；
 *   两种形态因此在结构上同构，等价性由 `XnCl_Equivalent` 逐字段校验。
 *------------------------------------------------------------------------------
 */

#ifdef __cplusplus
extern "C" {
#endif

/// CL 数据形态 [STABLE]
typedef enum XnClForm {
    XN_CL_FORM_NONE   = 0,  ///< 哨兵：未指定（非法）
    XN_CL_FORM_TEXT   = 1,  ///< 文本形态（可 diff / 可版本控制 / 人工审查）
    XN_CL_FORM_BINARY = 2   ///< 紧凑二进制形态（定长记录；大体量交换与工程文件内嵌）
} XnClForm;

/// Move 字段标识（**结构化报错与逐位比对的定位单位**）[STABLE]
typedef enum XnClField {
    XN_CLFIELD_NONE       = 0,  ///< 哨兵：无字段
    XN_CLFIELD_KIND       = 1,  ///< Move 类型（`XnMoveKind`）
    XN_CLFIELD_TOOL       = 2,  ///< 刀具号
    XN_CLFIELD_PT         = 3,  ///< 刀尖位置
    XN_CLFIELD_AXIS       = 4,  ///< 刀轴
    XN_CLFIELD_FEED       = 5,  ///< 进给
    XN_CLFIELD_SPEEDMODE  = 6,  ///< 转速模式（`XnSpeedMode`）
    XN_CLFIELD_RPM        = 7,  ///< 转速
    XN_CLFIELD_RPMMAX     = 8,  ///< 恒线速封顶转速
    XN_CLFIELD_ARCPLANE   = 9,  ///< 圆弧平面（`XnArcPlane`）
    XN_CLFIELD_ARCSENSE   = 10, ///< 圆弧旋向（`XnArcSense`）
    XN_CLFIELD_ARCFULL    = 11, ///< 整圆标记
    XN_CLFIELD_CENTER     = 12, ///< 圆心
    XN_CLFIELD_RADIUS     = 13, ///< 半径
    XN_CLFIELD_COMP       = 14, ///< 补偿模式（`XnCompMode`）
    XN_CLFIELD_LINK       = 15, ///< 连接标记（`XnLinkKind`）
    XN_CLFIELD_JOINTVALID = 16, ///< 关节角有效标记
    XN_CLFIELD_A          = 17, ///< 第 1 个旋转关节角（**位置序**，非轴名）
    XN_CLFIELD_B          = 18, ///< 第 2 个旋转关节角（**位置序**，非轴名）
    XN_CLFIELD_C          = 19  ///< 第 3 个旋转关节角（**位置序**，非轴名）
} XnClField;

/// CL 选项（版本化）[EVOLVING]
typedef struct XnClOpts {
    int32_t  structSize;  ///< 必须为 `sizeof(XnClOpts)`；版本化打头
    XnClForm form;        ///< 形态（TEXT / BINARY）
    int32_t  crlf;        ///< 非 0 = 文本形态用 CRLF 换行（默认 LF）
    int32_t  reserved0;   ///< 显式填充（必须置 0；保持 8 字节对齐）
    int64_t  maxBytes;    ///< 字节数上限（导出结果 / 输入数据；<= 0 = 引擎默认 1 GiB）
    int32_t  maxMoves;    ///< Move 条数上限（<= 0 = 引擎默认 1e8）
} XnClOpts;

/** CL 导入/导出结果（字段按方向取用）[STABLE]
 *
 *  @note **失败契约**：除 `fault` 与定位字段（`line` / `moveIndex` / `offset`）外，
 *        失败时**不写** `data` / `text` / `toolpath`——写 0 与"结果为空"不可区分
 *        （`17 篇 §3.1`）。
 */
typedef struct XnClResult {
    int32_t   structSize; ///< 必须为 `sizeof(XnClResult)`；版本化打头
    XnIoFault fault;      ///< 失败分类（`XN_IOFAULT_OK` = 成功）
    int32_t   nMoves;     ///< 导出：Move 数；导入：读入的 Move 数
    int32_t   nLines;     ///< 导出：文本行数（二进制形态恒为 0）
    int64_t   bytes;      ///< 产出/读入的字节数
    const uint8_t* data;  ///< 导出：字节视图（**借用**，随 Arena 生命周期）
    const char* text;     ///< 导出（文本形态）：NUL 结尾文本（**借用**，随 Arena 生命周期）
    XnToolpath* toolpath; ///< 导入：重建的刀路（**借用**，随 Arena 生命周期）
    int32_t   line;       ///< 导入：出错行号（1 起；0 = 不适用）
    int32_t   moveIndex;  ///< 导入：出错记录下标（0 起；-1 = 不适用）
    int64_t   offset;     ///< 导入：出错字节偏移（-1 = 不适用）
} XnClResult;

/// CL 数据块（**借用**；用于等价性比对）[STABLE]
typedef struct XnClBlob {
    int32_t        structSize; ///< 必须为 `sizeof(XnClBlob)`；版本化打头
    const uint8_t* data;       ///< 数据首地址（**借用视图**，由调用方持有）
    int64_t        bytes;      ///< 字节数
} XnClBlob;

/** CL 逐位等价性比对结果 [STABLE] */
typedef struct XnClDiff {
    int32_t structSize; ///< 必须为 `sizeof(XnClDiff)`；版本化打头
    int32_t equal;      ///< 非 0 = 两段数据解析后逐字段等价
    int32_t moveIndex;  ///< 首个不等价记录下标（-1 = 无差异）
    int32_t field;      ///< 首个不等价字段（`XnClField`；`XN_CLFIELD_NONE` = 无）
    XnMove  left;       ///< 左侧记录（值拷贝）
    XnMove  right;      ///< 右侧记录（值拷贝）
} XnClDiff;

/**
 * @brief 把刀路导出为 CL 数据。[STABLE]
 * @param[in]  tp    刀路（只读；借用视图）。
 * @param[in]  opts  选项（`opts->structSize` 必须为 `sizeof(XnClOpts)`）。
 * @param[in]  arena Arena（导出数据在其中分配）。
 * @param[out] out   接收结果（`out->structSize` 必须为 `sizeof(XnClResult)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_MALFORMED 刀路中存在违反 IR 不变量的记录（如非有限坐标）。
 * @retval XN_IO_LIMIT 产出字节数或 Move 数超出上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **导出是纯函数**：同一刀路 + 同一选项 ⇒ 逐字节相同的输出（`opts->crlf`
 *       是唯一影响字节的选项）。这是黄金快照可回归的前提。
 */
XnStatus XnCl_Export(const XnToolpath* tp, const XnClOpts* opts, XnArena* arena,
                     XnClResult* out);

/**
 * @brief 把 CL 数据导入为刀路。[STABLE]
 * @param[in]  data  CL 数据（**借用视图**，由调用方持有）。
 * @param[in]  len   字节数（必须 >= 0）。
 * @param[in]  opts  选项（`opts->structSize` 必须为 `sizeof(XnClOpts)`；`form` 须
 *                    明确给出，**不由内容猜测**——猜错形态会让"文本当二进制读"
 *                    变成静默的垃圾数据）。
 * @param[in]  arena Arena（刀路在其中分配）。
 * @param[out] out   接收结果（`out->structSize` 必须为 `sizeof(XnClResult)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_MALFORMED 数据非法（记录字段越界 / 非有限值 / 域违规）。
 * @retval XN_IO_VERSION 次版本高于读取端。
 * @retval XN_IO_LIMIT 字节数或 Move 数超出上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **非法记录不静默跳过**：第一条非法记录即失败，出参给出**记录下标
 *       （`moveIndex`）+ 位置（`line` / `offset`）**。跳过一条会让刀路"看起来成功"
 *       却少一段切削。
 * @note **导入路径不给出字段名**：出参 `XnClResult` **没有** `field` 成员 ⇒ 本入口
 *       **只报告"哪一条记录 + 在哪里"**（`moveIndex` + `line` / `offset`），
 *       **不报告"是哪个字段非法"**。字段标识（`XnClField`）**只在**
 *       `XnCl_Equivalent` 的出参 `XnClDiff`（其 `field` 成员，经 `XnCl_FieldText`
 *       取名）里给出 ⇒ 宿主若需要字段名，只能自行按 `moveIndex` 定位到该记录后
 *       **逐字段复检**。
 * @note **导入不修改源数据**：所有解析在调用方缓冲上进行，只读。
 */
XnStatus XnCl_Import(const uint8_t* data, int64_t len, const XnClOpts* opts,
                     XnArena* arena, XnClResult* out);

/**
 * @brief 判定两段 CL 数据是否**逐位等价**（解析后逐条比较全部语义字段）。[STABLE]
 * @param[in]  a    左段数据（**借用视图**）。
 * @param[in]  b    右段数据（**借用视图**）。
 * @param[in]  opts 选项（`opts->structSize` 必须为 `sizeof(XnClOpts)`；`form`
 *                    须与两段数据的实际形态一致）。
 * @param[out] out  接收比对结果（`out->structSize` 必须为 `sizeof(XnClDiff)`）。
 * @return XnStatus 成功返回 `XN_OK`（等价与否看 `out->equal`）；数据不可解析时
 *         返回 `XN_IO_MALFORMED`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符。
 * @retval XN_IO_MALFORMED 数据不可解析（详见 `out->field` / `out->moveIndex`）。
 * @note 这是**文本形态与二进制形态等价性**的机器校验入口，也是 CL 往返无损的
 *       回归门禁：文本 → IR → 文本 → IR 的两条链必须给出同一组 `XnMove`。
 */
XnStatus XnCl_Equivalent(const XnClBlob* a, const XnClBlob* b, const XnClOpts* opts,
                          XnClDiff* out);

/**
 * @brief 取 Move 字段标识的文本名。[STABLE]
 * @param[in] field 字段标识。
 * @return 文本常量，恒非 NULL；未登记值返回 `XN_CLFIELD_` 族名 + `UNKNOWN`
 *         拼成的哨兵文本（**该串是字面量、不是符号**）。
 * @note 供错误报告与差异报告使用；诊断路径上不得再失败。
 */
const char* XnCl_FieldText(XnClField field);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IO_CL_H */
