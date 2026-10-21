/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Dialect.cpp
 *  模块:   post（L10 后处理） / dialect（控制器方言表）
 *  职责:   控制器方言的纯数据表、能力位声明与方言注册/查找
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **方言表是纯数据**（`Dialect.h`）：命令字面量、字序模板、能力位，**不含
 *      函数指针**。本文件是那张表的实现，分三块：① 七张内置方言表（静态只读
 *      数据）；② 方言注册表（进程级、按名唯一、**重名不覆盖**）；③ 表自洽性
 *      校验（注册时一次做完）。
 *
 *      **"不支持"与"没写"必须可区分**（`Dialect.h` 说明段）：能力位是**显式声明**
 *      的——置位表示控制器**能**表达该运动，未置位表示**不能**。调用方据此
 *      **报错**（`XN_POST_DIALECT_UNKNOWN` / `XN_POST_UNREPRESENTABLE`），
 *      **绝不以近似运动代替**（20 篇 §4.3）。
 *
 *      **本表不含坐标数值**（`Dialect.h` 的 @note）：小数位与单位换算由写出器
 *      统一处理，故方言之间不会因"谁负责四舍五入"产出不同字节。
 *
 *      **G54 族字面量归本层所有**（D-89 ④）：G/M 码字面量本就是方言的事
 *      （`modalRapid`/`planeXY`/`safetyLine` 全是字面量），后处理层**不得臆造**
 *      G/M 码。故七张内置表一律给出 `wcsWords = {G54…G59}` 并置位
 *      `XN_DIALECT_CAP_WCS_SELECT`；**某档 WCS 不被该控制器支持时该槽留空**
 *      （⇒ 不可表达 ⇒ 报错，**不静默省略、不换缺省坐标系**）。
 *
 *      **方言上限字段由"只写不读"改为"可强制"**（0.2.0 清单第 4 项）：`feedMax` /
 *      `rapidMax` 此前在**全树**只被初始化、**无任何入口读它们**（W88 / W95 的
 *      **NA** 处置）⇒ 用户设 `feedMax = 5000` 得到**零强制**（静默无操作）。现按
 *      "**显式拒绝 + 告警**"落地（AGENTS.md §3.3「不自动修正」）：
 *      ① **方言表自身非法** ⇒ 本层的 `XnDialect_Validate` 报 `XN_BAD_PARAM`
 *      （**只判非有限**：NaN / ±Inf 的上限毫无意义；`<= 0` = "不限" **仍合法**）⇒
 *      注册路径（`XnDialect_Register` 转交本入口）**同步拒**；
 *      ② **超限** ⇒ 写出器（`src/Post/Emitter.cpp`）**发一条告警**并**原样写出**
 *      进给字（**绝不静默钳位**——静默钳位会让调用方以为自己的上限生效了）。
 *      **本层只判"表是否合法"**：上限**如何作用于运动**属写出器的读点（那边才
 *      知道进给值），故本层**不**比较、**不**夹值。
 *
 *      **`XN_OVERFLOW` 的二义由诊断消歧（零 ABI）**：`XnDialect_Register` 的两条
 *      失败路径——**同名方言已注册**（不覆盖）与**方言注册表已满**（上限 64）——
 *      **共用**同一返回码 ⇒ 宿主**无法仅凭返回码**区分 ⇒ "我注册成功了吗"这个问题
 *      无从回答。本层**返回码不动**（既有 ABI 零漂移、既有调用方的判据零变化）⇒
 *      改在**两条路径上各发一条 WARN 诊断**说明原因（**诊断不是出参**）⇒ 宿主
 *      **读诊断**即可区分。**诊断文本是宿主可 grep 的契约面** ⇒ 两条文本各带一个
 *      **稳定关键词**（"同名" / "已满"＋"上限 64"）且**互不相同** ⇒ 机器可判别；
 *      文本**不内嵌**会漂的行号/数量（上限 64 是**常量**，由 `static_assert` 与
 *      `kMaxDialects` 钉死）。**判据顺序固定**（重名先于表满）⇒ 同一输入 ⇒ 同一
 *      诊断序列（确定性 P6）。**零行为变化**：返回码、注册表内容与
 *      `XnDialect_Find` 的结果**一字不改**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **HEIDENHAIN 的原生对话式程序格式无法由本表结构表达**：该格式用
 *         `L`/`CC`/`C` 块与 `BEGIN PGM`/`END PGM` 头尾，而本表的 `modalRapid`/
 *         `modalFeed`/`progBegin`/`progEnd` 是**单串字面量**而非模板（设计篇
 *         §3 的示意是草图，冻结头已细化为"字面量 + 字序模板"两段）。故本层给出
 *         的 HEIDENHAIN 内置表表达的是该控制器的 **ISO 编程子集**（iTNC 支持
 *         ISO 模式），**不是**其原生格式；原生格式须待方言表增补模板字段后另建。
 *         登记待裁（建议增补 `progBeginTpl` / `modalTpl` 一类模板字段）。
 *      ② **工位选择无字面量字段**（**WCS 侧已解决**）：G54 族字面量已由
 *         `wcsWords[6]` 承载（rev2，D-89 ④）；但**工位选择**（多工位/多装夹）
 *         的命令字与语义**仍未定义**（各家差异极大：有的用 M 字、有的用自定义
 *         宏、有的根本不支持）⇒ 本层**不臆造**、登记待裁（建议增补
 *         `stationWords` 一类字段，或由工位号走机床侧工装配置）。
 *      ③ **"整数/定点"分界无契约字段**：方言表只有 `decimals`（坐标小数位），
 *         无"哪些字按整数输出"的字段。写出层按控制器通用约定裁决（`NcWriter.cpp`
 *         缺口 ①），本层**不重复裁决**。
 *      ④ **整圆 I/J/K 的绝对/增量不设默认**：本层**不替任何内置方言假定**绝对
 *         语义（ISO 6983 与各厂主流控制器均为增量），故七张内置表**均未置位**
 *         `XN_DIALECT_CAP_ARC_FULL_ABS_IJK`。该位是**控制器的选项**而非本层的
 *         默认——取错一边会把整圆画成**偏心圆**（过切）。
 *      ⑤ **`XN_DIALECT_CAP_ARC_R` 无对应字面量字段**：R 是**地址字**
 *         （`XN_DIALECT_WORD_R`）不是命令字，故本表无"R 支持与否"的字符串字段；
 *         "圆弧用 I/J 还是 R"由**状态机**在产出时决定（`Emitter.cpp` 恒用 I/J，
 *         两者互斥）。登记待裁。
 *      ⑥ **单行长度上限取不限**：各厂机床的行长上限不同（手册值），内置表统一
 *         取 `<= 0`（不限），由 `XnDialectOpts.maxLineLen` 覆盖。登记待裁。
 *      ⑦ **"填默认值"入口不校验入参 `structSize`**（**裁决**）：冻结头的 `@retval`
 *         对 `XnDialect_DefaultOpts` 只列了"空指针"一种失败，而 `@param` 的
 *         "`structSize` 须为 `sizeof(...)`"是**调用方的前置约定**。本层据此**写入**
 *         正确的 `structSize`（出参自描述），**不**因入参不匹配而失败。
 *         （`XnDialect_Validate` / `XnDialect_Register` 的 @retval **明列**了
 *         "`structSize` 不符"⇒ 该两条路径**仍严格校验**。）
 *------------------------------------------------------------------------------
 *  依赖:   core/diag、core/status、post/post
 *  导出:   XnDialect_DefaultOpts、XnDialect_Validate、XnDialect_Register、
 *          XnDialect_Find、XnDialect_Builtin、XnDialect_Capable
 *  不变量: 已注册方言名全局唯一；**重名注册必被拒绝（不覆盖）**；方言表的
 *          `structSize` 恒为 `sizeof(XnDialectTable)`；能力位与表内字面量自洽
 *          （置位的能力必有对应的命令字面量或字序模板）
 *  线程:   ctx-confined（注册只在引擎初始化期；运行期只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev4  W198：清掉 `XnDialectTable.id` 与 `XnDialectToken.word`
 *                    的**残余读点**（D-109 ③）——两者都是**公共结构体**的字段、
 *                    宿主**可构造**（`XnDialect_Register` / `XnDialect_Validate`
 *                    都收宿主给的表）⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒
 *                    "先读再判"的守卫**自身**成了缺陷。处置：① `TokensOk` 的
 *                    终止标记判定改**按位取值**；② `XnDialect_Validate` 的
 *                    `static_cast<int32_t>(table->id)` 改 `sEnumRaw(table->id)`
 *                    （该转换**自身**就是缺陷）⇒ 仍**按整数值**判 [GENERIC, CUSTOM]
 *                    区间。**值域集合、拒绝集合与错误码一字未动**（D-102 ①：仍只
 *                    拒区间外者、仍报 `XN_BAD_PARAM`）⇒ **合法路径逐位不变**。
 *                    **零 ABI**：公共头**一字未动**（本波**未**改任何公共头）。
 *      2026-10-20  rev3  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（W26 实现组：七张内置方言表 + 注册表 + 自洽性校验）
 *      2026-10-20  rev2  **G54 族字面量载体**（D-89 ④）：七张内置表补
 *                    `wcsWords`（G54…G59）并置位 `XN_DIALECT_CAP_WCS_SELECT`；
 *                    自洽性校验增"置位 ⇒ `wcsWords[0]` 非空"规则。
 *      2026-10-20  rev4  **方言上限字段由"只写不读"改为"可强制"**（0.2.0 清单
 *                    第 4 项）——`XnDialect_Validate` 增"上限字段（`feedMax` /
 *                    `rapidMax`）**非有限** ⇒ `XN_BAD_PARAM`"规则：**只判非有限**
 *                    （`<= 0` = "不限" **仍合法**，不得改成拒绝）；**不夹值、
 *                    不换缺省**（本入口**不改写**调用方的表 ⇒ 失败路径不改写出参）。
 *                    `XnDialect_Register` 转交本入口 ⇒ 注册路径**同步拒**。
 *                    **既有判据与错误码一字不动**（D-102 ①）；合法表**逐位不变**
 *                    （七张内置表的上限恒为 0.0 = "不限"）。
 *      2026-10-21  rev5  **W175：`XN_OVERFLOW` 二义由诊断消歧（零 ABI）**——`XnDialect_Register`
 *                    的两条失败路径（**同名方言已注册** / **方言注册表已满（上限 64）**）
 *                    **各发一条 WARN 诊断**说明原因（`XnDiag_Record`；**诊断不是出参**）
 *                    ⇒ 宿主**读诊断**即可区分这两种失败。两条文本各带**稳定关键词**
 *                    （"同名" / "已满"＋"上限 64"）且**互不相同** ⇒ 机器可判别。
 *                    **返回码不动**（既有 ABI 零漂移、既有调用方判据零变化）⇒ 注册表
 *                    内容、`XnDialect_Find` 结果与全部既有判据**一字未改**。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Status.h"
#include "XN/Post/Post.h"
#include "XN/Post/Dialect.h"

#include <math.h>
#include <string.h>

// ── 能力位分组（便于逐条核对"置位的能力必有对应字面量"）────────────────────
constexpr uint32_t kCapArcs3 = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XY) |
                               static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XZ) |
                               static_cast<uint32_t>(XN_DIALECT_CAP_ARC_YZ);
constexpr uint32_t kCapArcR = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_R) |
                              static_cast<uint32_t>(XN_DIALECT_CAP_ARC_R_NEG);
constexpr uint32_t kCapArcFull = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_FULL);
constexpr uint32_t kCapIsoCore = static_cast<uint32_t>(XN_DIALECT_CAP_CYCLE) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_COMP) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_TOOL_CHANGE) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_ORIENT) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_M30) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_G28) |
                                 static_cast<uint32_t>(XN_DIALECT_CAP_HELIX);
constexpr uint32_t kCapSubProgram = static_cast<uint32_t>(XN_DIALECT_CAP_SUBPROGRAM);
constexpr uint32_t kCap5Axis = static_cast<uint32_t>(XN_DIALECT_CAP_5AXIS);
constexpr uint32_t kCapLineNo = static_cast<uint32_t>(XN_DIALECT_CAP_LINE_NUMBER);
constexpr uint32_t kCapWcsSelect = static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);

// ── 单个能力位（供自洽性校验逐条核对用）──────────────────────────────────
constexpr uint32_t kBitArcXY = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XY);
constexpr uint32_t kBitArcXZ = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XZ);
constexpr uint32_t kBitArcYZ = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_YZ);
constexpr uint32_t kBitArcR = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_R);
constexpr uint32_t kBitArcRNeg = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_R_NEG);
constexpr uint32_t kBitArcFull = static_cast<uint32_t>(XN_DIALECT_CAP_ARC_FULL);
constexpr uint32_t kBitArcFullAbsIJK =
    static_cast<uint32_t>(XN_DIALECT_CAP_ARC_FULL_ABS_IJK);
constexpr uint32_t kBitCycle = static_cast<uint32_t>(XN_DIALECT_CAP_CYCLE);
constexpr uint32_t kBitSubProgram = static_cast<uint32_t>(XN_DIALECT_CAP_SUBPROGRAM);
constexpr uint32_t kBitComp = static_cast<uint32_t>(XN_DIALECT_CAP_COMP);
constexpr uint32_t kBitToolChange = static_cast<uint32_t>(XN_DIALECT_CAP_TOOL_CHANGE);
constexpr uint32_t kBitOrient = static_cast<uint32_t>(XN_DIALECT_CAP_ORIENT);
constexpr uint32_t kBitLineNumber = static_cast<uint32_t>(XN_DIALECT_CAP_LINE_NUMBER);
constexpr uint32_t kBitM30 = static_cast<uint32_t>(XN_DIALECT_CAP_M30);
constexpr uint32_t kBitG28 = static_cast<uint32_t>(XN_DIALECT_CAP_G28);
constexpr uint32_t kBitWcsSelect = static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);

// ── 字序模板（静态只读）──────────────────────────────────────────────────
// **模板的终止标记是"字种类为 NONE 且无字面量文本"**：字面量项的 `word` 也是
// `XN_DIALECT_WORD_NONE`（字面量约定），故不能只按 `word` 判终止。
const XnDialectToken kTokToolChangeM06[] = {
    {XN_DIALECT_WORD_T,    0, nullptr},   ///< 刀号字（数值由状态机给出）
    {XN_DIALECT_WORD_NONE, 0, "M06"},     ///< 换刀命令
    {XN_DIALECT_WORD_NONE, 0, nullptr}    ///< 终止标记
};

const XnDialectToken kTokToolChangeM6[] = {
    {XN_DIALECT_WORD_T,    0, nullptr},   ///< 刀号字（数值由状态机给出）
    {XN_DIALECT_WORD_NONE, 0, "M6"},      ///< 换刀命令
    {XN_DIALECT_WORD_NONE, 0, nullptr}    ///< 终止标记
};

const XnDialectToken kTokSubCallM98[] = {
    {XN_DIALECT_WORD_P,    0, nullptr},   ///< 子程序号字
    {XN_DIALECT_WORD_NONE, 0, "M98"},     ///< 子程序调用命令
    {XN_DIALECT_WORD_NONE, 0, nullptr}    ///< 终止标记
};

const XnDialectToken kTokCycleDrill[] = {
    {XN_DIALECT_WORD_NONE, 0, "G81"},     ///< 钻孔循环命令
    {XN_DIALECT_WORD_X,    0, nullptr},   ///< X 字（IR 孔位）
    {XN_DIALECT_WORD_Y,    0, nullptr},   ///< Y 字（IR 孔位）
    {XN_DIALECT_WORD_Z,    0, nullptr},   ///< Z 字（IR 孔位）
    {XN_DIALECT_WORD_F,    0, nullptr},   ///< F 字（IR 进给）
    {XN_DIALECT_WORD_NONE, 0, nullptr}    ///< 终止标记
};

// ── 内置方言表（静态只读；**调用方不得改写**）─────────────────────────────
const XnDialectTable kTableGeneric = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_GENERIC,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore | kCapSubProgram |
                     kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "O",
    .progEnd       = "M30",
    .subBegin      = "O",
    .subEnd        = "M99",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = "(",
    .toolChangeWords = kTokToolChangeM06,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 4,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 4,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

const XnDialectTable kTableFanuc = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_FANUC,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore |
                     kCapSubProgram | kCap5Axis | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "O",
    .progEnd       = "M30",
    .subBegin      = "O",
    .subEnd        = "M99",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = "(",
    .toolChangeWords = kTokToolChangeM06,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 4,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 4,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// HEIDENHAIN（iTNC/TNC）——**ISO 编程子集**（见文件头缺口 ①）。
/// @note 原生对话式格式（`L`/`CC`/`C` 块 + `BEGIN PGM`）在本表结构中无字段可放，
///       故 `progBegin`/`subBegin` 取空（该控制器不用 O 号），程序识别靠外部文件名。
const XnDialectTable kTableHeidenhain = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_HEIDENHAIN,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "",
    .progEnd       = "M30",
    .subBegin      = "",
    .subEnd        = "",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = ";",
    .toolChangeWords = kTokToolChangeM6,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 3,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 0,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// SINUMERIK（840D / 828D）——G 码不带前导零；**N 块序号为强制**。
/// @note 该控制器的子程序以 `;` 标签独立成块，本表无标签字段，故不置位
///       `XN_DIALECT_CAP_SUBPROGRAM`（不可表达者**不置能力位**）。
const XnDialectTable kTableSinumerik = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_SINUMERIK,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore |
                     kCap5Axis | kCapLineNo | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G0",
    .modalFeed     = "G1",
    .arcCW         = "G2",
    .arcCCW        = "G3",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M3",
    .spindleRev    = "M4",
    .spindleStop   = "M5",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "",
    .progEnd       = "M30",
    .subBegin      = "",
    .subEnd        = "",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = ";",
    .toolChangeWords = kTokToolChangeM6,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 5,
    .maxLineLen    = 0,
    .needLineNumbers = 1,
    .programNoDigits = 0,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// MAZAK（MAZATROL 兼容 + G 代码）。
const XnDialectTable kTableMazak = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_MAZAK,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore |
                     kCapSubProgram | kCap5Axis | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "O",
    .progEnd       = "M30",
    .subBegin      = "O",
    .subEnd        = "M99",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = "(",
    .toolChangeWords = kTokToolChangeM06,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 4,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 4,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// HAAS（紧凑型 5 轴；英制机默认 4 位小数）。
const XnDialectTable kTableHaas = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_HAAS,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore |
                     kCapSubProgram | kCap5Axis | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "O",
    .progEnd       = "M30",
    .subBegin      = "O",
    .subEnd        = "M99",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = "(",
    .toolChangeWords = kTokToolChangeM06,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 4,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 4,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// OKUMA（OSP-P）。
const XnDialectTable kTableOkuma = {
    .structSize    = static_cast<int32_t>(sizeof(XnDialectTable)),
    .id            = XN_DIALECT_OKUMA,
    .caps          = kCapArcs3 | kCapArcR | kCapArcFull | kCapIsoCore |
                     kCapSubProgram | kCap5Axis | kCapWcsSelect,
    .reserved0     = 0,
    .modalRapid    = "G00",
    .modalFeed     = "G01",
    .arcCW         = "G02",
    .arcCCW        = "G03",
    .planeXY       = "G17",
    .planeXZ       = "G18",
    .planeYZ       = "G19",
    .spindleFwd    = "M03",
    .spindleRev    = "M04",
    .spindleStop   = "M05",
    .orient        = "M19",
    .compLeft      = "G41",
    .compRight     = "G42",
    .compCancel    = "G40",
    .progBegin     = "O",
    .progEnd       = "M30",
    .subBegin      = "O",
    .subEnd        = "M99",
    .safetyLine    = "G90 G40 G49 G80",
    .refPoint      = "G28 Z0",
    .commentPrefix = "(",
    .toolChangeWords = kTokToolChangeM06,
    .subCallWords    = kTokSubCallM98,
    .cycleDrillWords = kTokCycleDrill,
    .cycleCancel     = "G80",
    .decimals      = 3,
    .decimalsMax   = 4,
    .maxLineLen    = 0,
    .needLineNumbers = 0,
    .programNoDigits = 4,
    .blockNoStart  = 1,
    .blockNoStep   = 1,
    .reserved1     = 0,
    .feedMax       = 0.0,
    .rapidMax      = 0.0,
    .wcsWords      = {"G54", "G55", "G56", "G57", "G58", "G59"}
};

/// 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）——
///
/// **前置声明**（定义见本文件下方 `sEnumRaw`）：`TokensOk` / `XnDialect_Validate`
/// 这两处**读宿主给的枚举字段**、而本 TU 的 `sEnumRaw` 定义在其后 ⇒ 先声明。
/// **放在文件作用域**（与下方**定义**同域 ⇒ 不是另一个重载；与
/// `src/Post/NcWriter.cpp:169` 的**同款**做法）。
template <typename E>
int32_t sEnumRaw(const E& e);

namespace {

// ── 注册表（**进程级**；按名唯一；重名注册被拒绝而不覆盖）─────────────────
constexpr int32_t kMaxDialects = 64;   ///< 注册表容量（超出即拒绝注册）
constexpr int32_t kMaxNameLen  = 32;   ///< 方言名最大字符数
constexpr int32_t kMaxTokens   = 64;   ///< 字序模板最大项数（防御上限）

/// 注册表条目。
struct XnDialectSlot {
    char                  name[kMaxNameLen + 1];  ///< 方言名（ASCII 可见字符；NUL 结尾）
    const XnDialectTable* table;                 ///< 方言表（借用视图；生命周期随注册方）
};

XnDialectSlot g_slots[kMaxDialects];  ///< 全局注册表（零初始化；按索引升序遍历）
int32_t       g_count = 0;            ///< 已注册方言数

/// 判定一个字符串字段是否"有内容"（非 NULL 且非空串）。
/// @param s 待判字符串。
/// @return 非 0 = 有内容。
bool HasText(const char* s) {
    return (s != nullptr) && (s[0] != '\0');
}

/// 判定方言名是否可接受（ASCII 可见字符；不含空白与控制字符）。
/// @param name 方言名（非 NULL）。
/// @return 非 0 = 可接受。
bool IsValidName(const char* name) {
    for (int32_t i = 0; i <= kMaxNameLen; ++i) {
        const unsigned char c = static_cast<unsigned char>(name[i]);
        if (c == '\0') {
            return (i > 0);
        }
        if ((c < 0x21u) || (c > 0x7Eu)) {
            return false;
        }
    }
    return false;   // 未在长度上限内遇到 NUL ⇒ 过长
}

/// 校验一个字序模板（终止标记存在、保留位为零、字面量非空串）。
/// @param toks 模板（可空 = 该方言不用此模板）。
/// @return 非 0 = 模板合法。
bool TokensOk(const XnDialectToken* toks) {
    if (toks == nullptr) {
        return true;
    }
    for (int32_t i = 0; i < kMaxTokens; ++i) {
        const XnDialectToken* tk = &toks[i];
        if (tk->reserved0 != 0) {
            return false;
        }
        if (sEnumRaw(tk->word) == XN_DIALECT_WORD_NONE) {   // **按位取值**（不读枚举值）
            if (tk->text == nullptr) {
                return true;            // 终止标记（字面量项 + 无文本）
            }
            if (tk->text[0] == '\0') {
                return false;           // 字面量不得为空串
            }
            continue;
        }
    }
    return false;                       // 超出项数上限仍未见终止标记 ⇒ 模板畸形
}

} // namespace

/* **诊断文本里写死的"上限 64"必须与 `kMaxDialects` 一致**：诊断文本是宿主可
 * grep 的**契约面** ⇒ 上限一旦改动而文本没改，宿主就会读到过期的数字 ⇒ 用
 * **编译期**判据钉住（零运行期成本、零 ABI 变化）。 */
static_assert(kMaxDialects == 64, "诊断文本里的『上限 64』须与 kMaxDialects 同步");

extern "C" XnStatus XnDialect_DefaultOpts(XnDialectOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnDialectOpts));
    opts->decimals = 0;        // 0 = 用方言默认
    opts->maxLineLen = 0;      // 0 = 用方言默认
    opts->lineNumbers = 0;     // 0 = 用方言默认
    opts->requireCaps = 0;     // 0 = 不追加要求
    opts->reserved0 = 0;
    return XN_OK;
}

extern "C" XnStatus XnDialect_Validate(const XnDialectTable* table) {
    if (table == nullptr) {
        return XN_BAD_PARAM;
    }
    if (table->structSize != static_cast<int32_t>(sizeof(XnDialectTable))) {
        return XN_BAD_PARAM;
    }
    if ((table->reserved0 != 0) || (table->reserved1 != 0)) {
        return XN_BAD_PARAM;      // ABI 保留位必须为零
    }
    /* **上限字段必须有限**（0.2.0 清单第 4 项）：`feedMax` / `rapidMax` 由"只写不读"
     * 改为**可强制** ⇒ 非有限（NaN / ±Inf）的上限**毫无意义**——它既不能参与大小
     * 比较（NaN 与任何值的比较恒为 false ⇒ 判据被架空），也不可能是"不限"的合法
     * 取值（"不限"是 `<= 0`，不是 ±Inf）⇒ **拒绝**（`XN_BAD_PARAM`，**调用方
     * 责任**：上限值由写表的人给）。
     * **不夹值、不换缺省**：本入口**不改写**调用方的表（失败路径不改写出参）⇒ 表里
     * 的 NaN/±Inf 位模式原样保留（由 `tests/Unit/TestPost.cpp` 钉住）。
     * **`<= 0` 仍是合法的"不限"语义** ⇒ **只判非有限**（不把 `<= 0` 改成拒绝）。
     * 落点：紧随 ABI 保留位检查（结构合法性优先）之后、**自洽性判据之前** ⇒
     * 非法上限的表**最先**被拒（不与其余自洽性判据混谈）。 */
    if (!isfinite(table->feedMax) || !isfinite(table->rapidMax)) {
        return XN_BAD_PARAM;      // 上限字段非有限（形态非法）
    }
    /* `id` 是**公共结构体 `XnDialectTable` 的字段** ⇒ 宿主**可构造**
     * （`XnDialect_Register` / `XnDialect_Validate` 都收宿主给的表）⇒ 属**引擎外**
     * 的值 ⇒ 越界值**一读即 UB** ⇒ `static_cast<int32_t>(table->id)` 这个转换
     * **自身**就是缺陷（D-109 ③）⇒ 改 `sEnumRaw` **按位取值**。
     * **判据与错误码一字未动**（仍只拒 [GENERIC, CUSTOM] 之外者、仍报
     * `XN_BAD_PARAM`，D-102 ①）。*/
    const int32_t id = sEnumRaw(table->id);   // **按位取值**（不读枚举值）
    if ((id < static_cast<int32_t>(XN_DIALECT_GENERIC)) ||
        (id > static_cast<int32_t>(XN_DIALECT_CUSTOM))) {
        return XN_BAD_PARAM;
    }
    // 小数位：方言契约域 [2, 6]，且实际值不得超上限
    if ((table->decimals < 2) || (table->decimals > 6)) {
        return XN_BAD_PARAM;
    }
    if ((table->decimalsMax < 2) || (table->decimalsMax > 6)) {
        return XN_BAD_PARAM;
    }
    if (table->decimals > table->decimalsMax) {
        return XN_BAD_PARAM;
    }
    if (table->programNoDigits < 0) {
        return XN_BAD_PARAM;
    }
    if (table->blockNoStep < 1) {
        return XN_BAD_PARAM;
    }
    // 能力位与表内字面量自洽（**置位的能力必有对应的命令字面量或字序模板**）
    const uint32_t caps = table->caps;
    if (((caps & kBitArcXY) != 0u) && !HasText(table->planeXY)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitArcXZ) != 0u) && !HasText(table->planeXZ)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitArcYZ) != 0u) && !HasText(table->planeYZ)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitCycle) != 0u) &&
        ((table->cycleDrillWords == nullptr) || !TokensOk(table->cycleDrillWords))) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitSubProgram) != 0u) &&
        ((table->subCallWords == nullptr) || !TokensOk(table->subCallWords) ||
         !HasText(table->subBegin) || !HasText(table->subEnd))) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitComp) != 0u) &&
        (!HasText(table->compLeft) || !HasText(table->compRight) ||
         !HasText(table->compCancel))) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitToolChange) != 0u) &&
        ((table->toolChangeWords == nullptr) || !TokensOk(table->toolChangeWords))) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitOrient) != 0u) && !HasText(table->orient)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitLineNumber) != 0u) && (table->needLineNumbers == 0)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitM30) != 0u) && !HasText(table->progEnd)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitG28) != 0u) && !HasText(table->refPoint)) {
        return XN_BAD_PARAM;
    }
    // **G54 族选择命令字**（D-89 ④）：置位 ⇒ 必须给出 `wcsWords[0]`（G54）的
    // 字面量——"声明支持却不给字面量"的自相矛盾在**注册时**一次抓住，不带着
    // 错配置跑完整条刀路。**其余槽位可空**（该方言不支持那一档 WCS ⇒ 不可
    // 表达 ⇒ 报错，不静默省略）。
    if (((caps & kBitWcsSelect) != 0u) && !HasText(table->wcsWords[0])) {
        return XN_BAD_PARAM;
    }
    // 依赖性能力位：绝对 IJK 蕴含整圆，R 可负蕴含 R 字
    if (((caps & kBitArcFullAbsIJK) != 0u) && ((caps & kBitArcFull) == 0u)) {
        return XN_BAD_PARAM;
    }
    if (((caps & kBitArcRNeg) != 0u) && ((caps & kBitArcR) == 0u)) {
        return XN_BAD_PARAM;
    }
    // 字序模板本身（即便能力位未置位，也不得畸形）
    if (!TokensOk(table->toolChangeWords) || !TokensOk(table->subCallWords) ||
        !TokensOk(table->cycleDrillWords)) {
        return XN_BAD_PARAM;
    }
    return XN_OK;
}

extern "C" XnStatus XnDialect_Register(const char* name,
                                        const XnDialectTable* table) {
    if ((name == nullptr) || (table == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (!IsValidName(name)) {
        return XN_BAD_PARAM;      // 空名 / 过长 / 非 ASCII 可见字符
    }
    XnStatus st = XnDialect_Validate(table);
    if (!XN_SUCCEEDED(st)) {
        return st;                // 表不合法 ⇒ 拒绝注册（不覆盖任何东西）
    }
    // 重名注册**必被拒绝**（不覆盖）：静默覆盖会让已存档工艺文件指向错误的方言表
    for (int32_t i = 0; i < g_count; ++i) {
        if (strcmp(g_slots[i].name, name) == 0) {
            /* **同名已注册** ⇒ `XN_OVERFLOW`（路径①）：本路径与"注册表已满"**共用**
             * 同一返回码（公共头 `Dialect.h` 的 `XnDialect_Register` @retval 已明列
             * 二者）⇒ 宿主**无法仅凭返回码**区分这两种失败 ⇒ 本层在**每条**溢出
             * 路径上**各发一条 WARN 诊断**说明原因（**诊断不是出参**）⇒ 宿主**读
             * 诊断**即可确认"我注册成功了吗"。
             * **文本是宿主可 grep 的契约面** ⇒ 用**稳定关键词**（"同名"）＋ 不内嵌
             * 会漂的行号/数量（**注册表上限 64 是常量** ⇒ 可写，见下 `static_assert`）。 */
            XnDiag_Record(XN_DIAG_WARN, XN_OK,
                          "后处理：同名方言已注册（**不覆盖**）⇒ 注册被拒"
                          "（XN_OVERFLOW）；请改用新名字重新注册");
            return XN_OVERFLOW;
        }
    }
    if (g_count >= kMaxDialects) {
        /* **注册表已满** ⇒ `XN_OVERFLOW`（路径②）：与路径①**共用**同一返回码 ⇒
         * 同理发一条 WARN 诊断说明原因（关键词"已满"＋"上限 64" ⇒ 与路径①的文本
         * **互不相同** ⇒ 宿主可机器判别）。
         * **判据顺序固定**（① 先 ② 后）⇒ 同一输入 ⇒ 同一诊断序列（确定性 P6）：
         * 表满且**又同名**时出的是路径①的诊断（重名优先），不随实现细节漂移。 */
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "后处理：方言注册表已满（上限 64）⇒ 注册被拒"
                      "（XN_OVERFLOW）；请减少注册数或复用已注册方言");
        return XN_OVERFLOW;       // 注册表已满
    }
    const size_t n = strlen(name);
    memcpy(g_slots[g_count].name, name, n + 1u);
    g_slots[g_count].table = table;
    ++g_count;
    return XN_OK;
}

extern "C" XnStatus XnDialect_Find(const char* name, const XnDialectTable** out) {
    if ((name == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    for (int32_t i = 0; i < g_count; ++i) {
        if (strcmp(g_slots[i].name, name) == 0) {
            *out = g_slots[i].table;   // 借用视图：不可改写、不可释放
            return XN_OK;
        }
    }
    return XN_POST_DIALECT_UNKNOWN;
}

// ── 按位取出枚举的整数值（**读枚举判越界本身就是 UB**，D-109 ③）────────────
//
// 枚举的值域只含它列出的那几个值；调用方塞进来的越界值使该对象的值落在值域之外
// ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。`memcpy` 只拷**对象
// 表示**（字节），不做枚举转换 ⇒ 对越界值安全；形参取 **const 引用** ⇒ 不在
// 调用点触发 lvalue-to-rvalue 转换。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

extern "C" XnStatus XnDialect_Builtin(XnDialect id, const XnDialectTable** out) {
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const XnDialectTable* t = nullptr;
    switch (sEnumRaw(id)) {                          // **按位取值**（不读枚举值）
        case XN_DIALECT_GENERIC:    t = &kTableGeneric;    break;
        case XN_DIALECT_FANUC:      t = &kTableFanuc;      break;
        case XN_DIALECT_HEIDENHAIN: t = &kTableHeidenhain; break;
        case XN_DIALECT_SINUMERIK:  t = &kTableSinumerik;  break;
        case XN_DIALECT_MAZAK:      t = &kTableMazak;      break;
        case XN_DIALECT_HAAS:       t = &kTableHaas;       break;
        case XN_DIALECT_OKUMA:      t = &kTableOkuma;      break;
        case XN_DIALECT_CUSTOM:     return XN_POST_DIALECT_UNKNOWN;
        default:                    return XN_BAD_PARAM;
    }
    *out = t;                      // 借用视图：只读静态数据
    return XN_OK;
}

extern "C" XnStatus XnDialect_Capable(const XnDialectTable* table, uint32_t required,
                                      int32_t* out) {
    if (out == nullptr) {
        return XN_BAD_PARAM;
    }
    const uint32_t caps = (table != nullptr) ? table->caps : 0u;
    *out = (((caps & required) == required) ? 1 : 0);
    return XN_OK;
}
