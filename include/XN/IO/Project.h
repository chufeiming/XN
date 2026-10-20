/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Project.h
 *  模块:   io（L12 数据交换） / project（工程文件）
 *  职责:   工程文件的读写：零件几何引用 + 机床 + 刀具库 + 工艺树 + 各工序刀路
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工程文件必须"自包含 + 可重现"**：给定一个工程文件，重建出来的刀路必须与
 *      文件里存的那条**逐位相同**（P6 确定性）。这不是"尽量一致"，而是**逐位**——
 *      因为工程文件是工艺资产的交付物：它要在别人的机器上、半年后、复现出同一
 *      把刀。达不到逐位一致，它就只是一份"参数快照"，不能当工艺资产用。
 *
 *      **为此必须记录什么（本头 `XnProjectMeta` 与各表的职责）**：
 *      ① **策略身份**：策略键（字符串）**加**参数布局版本——策略实现或参数布局
 *         变了就必须升版本，否则旧文件会被新实现按新语义解释，结果"能跑但不是
 *         原来那把刀"。这是工艺资产冻结的前提（`01 篇 §10.1`）。
 *      ② **策略参数**：每个参数的键 + 类型 + 值。参数是刀路的直接输入。
 *      ③ **通用参数**：弦高公差 / 表面质量公差 / 几何容差（ADR-8：离散公差直接
 *         决定刀路形状，漏记它等于换了一把刀）。
 *      ④ **单位**：长度 mm、进给 mm/min（`Pos.h` 的单位纪律）——单位错一次就是
 *         数量级错，而数量级错的刀路**看起来完全正常**。
 *      ⑤ **随机种子**：只要策略链里出现任何随机性（起点抖动、采样顺序），没有
 *         种子就不可能逐位复现。故种子是**显式字段**，不是"引擎内部状态"。
 *      ⑥ **机床**：刀轨本身不依赖机床（ADR-5），但**限位裁剪、干涉、IK 与后处理
 *         都依赖**——换机床会改刀路，故机床定义必须进文件。
 *      ⑦ **刀具**：包络、进给、转速的主输入。
 *      ⑧ **毛坯与夹具**：残料模型初值与清根区域由此而来；残料是跨工序累积状态
 *         （P7），不记它第二道工序就算不出同样结果。
 *      ⑨ **零件几何引用**：目标几何的来源（外部资源，见下"不存绝对路径"）。
 *      ⑩ **残料状态与仿真标记**：每个工序的 `simulated` 与残料模型的 `predicted`
 *         标志——未仿真的残料不得作为清根的唯一依据（`Setup.h` 更新纪律）。
 *      ⑪ **刀路本体**：文件里存下每条工序的刀路，作为**重建结果的验收基准**。
 *
 *      **不存绝对路径**（换机台就失效）：资源只记**相对路径 + 资源标识 + 校验和**，
 *      相对路径以**工程文件所在目录**为基准。**禁止**绝对路径、盘符、UNC 前缀与
 *      越界的 `..`——导入时逐条校验并拒绝（`01 篇 §8` 永不信任外部数据）。
 *
 *      **与 `Setup/Setup.h` 的工艺树结构一致**：本头**不另造一套工序模型**。
 *      `XnProjectSetup` / `XnProjectGroup` / `XnProjectOperation` 与
 *      `XnSetup` / `XnGroup` / `XnOperation` **逐字段同构**（同名同义），只有两处
 *      刻意差别：① 引用字段由 `XnHandle` 改为**文件内稳定 id**（句柄含世代号，
 *      是**会话内**事实，存进文件必然失效）；② 以 `structSize` 打头做版本化。
 *      字段对照（`XnSetup` → `XnProjectSetup`）：
 *      `machine`→`machineId`、`part`→`partId`、`stock.type`→`stockType`、
 *      `stock.frame`→`stockFrame`、`stock.size`→`stockSize`、
 *      `stock.solid`→`stockSolidId`、`fixture.solid`→`fixtureSolidId`、
 *      `fixture.clearance`→`fixtureClearance`、`fixture.clampPt`→`fixtureClampPt`、
 *      `fixture.active`→`fixtureActive`、`seq`→`seq`、`name`→`name`。
 *      `XnGroup`：`setup`→`setupId`、`geomSet`→`geomSetId`、`seq`→`seq`、
 *      `name`→`name`。`XnOperation`：`number`→`number`、`strategy`→`strategy`
 *      （句柄→**字符串键**）、`tool`→`toolId`、`group`→`groupId`、`seq`→`seq`、
 *      `enabled`→`enabled`、`simulated`→`simulated`、`stockAllow`→`stockAllow`、
 *      `comment`→`comment`。
 *
 *      **文件自有词汇与运行时实体表解耦**：本头用 `XnProjectClass` 而**不**直接
 *      复用运行时实体表的类别枚举——文件格式的语义必须独立于运行时实现：运行时
 *      加一个内部类别不该改变文件格式的语义，反之文件格式升版也不该牵动运行时。
 *
 *      **刀路以 CL 二进制形态承载**：工程文件里的每条刀路就是一段 **CL 二进制
 *      数据**（`CL.h`）。**单一序列化实现**是刻意的——两套编码（工程文件一套、
 *      CL 一套）意味着"同一条刀路有两种字节表示"，而它们迟早会分叉；分叉之后
 *      "文件里的刀路"与"导出的 CL"就不再是同一条。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、tool/tool、machine/machine、
 *           setup/setup（工艺树 1:1 镜像的来源）、io/xnformat、io/cl
 *  导出:   XnProjectClass、XnProjectParamType、XnProjectParam、XnProjectResource、
 *          XnProjectMeta、XnProjectMachine、XnProjectTool、XnProjectSetup、
 *          XnProjectGroup、XnProjectOperation、XnProjectPath、XnProject、
 *          XnProjectDiag、XnProjectLoad、XnProject_Write、XnProject_Read、
 *          XnProject_Validate
 *  不变量: 文件内 id 全局唯一；引用（机床/零件/组/刀具/几何）全部闭合；
 *          每个有刀路的工序在 `XnProjectPath` 中恰有一条对应记录；
 *          资源相对路径不含绝对路径、盘符、UNC 前缀与越界 `..`
 *  线程:   immutable（纯编解码与校验，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev3  **只改注释**（W97 / D-143 ④③）：`XnProject_Validate` 与
 *                    `XnProject_Write` 补"元信息容差（`chordTol`/`geomTol`/`surfTol`）
 *                    非有限 ⇒ `XN_BAD_PARAM`"的 `@return` / `@retval` 与危害说明
 *                    （非有限容差会被**原样持久化**进工程文件 ⇒ "打开时才炸"的雷）。
 *                    **零 ABI 变化**（未改字段 / 类型 / 签名）。
 *      2026-10-20  rev2  订正 `XnProject_Validate` 的 `@return` / `@retval` /
 *                    `@note 校验项`（**纯注释，零 ABI**）：旧措辞只写
 *                    `XN_IO_MALFORMED`，而**实现早已在 ⑨（表段记录数超限）返回
 *                    `XN_IO_LIMIT`** ⇒ **本头与实现本就有偏差**（D-91：注释必须
 *                    真在代码里）。本轮把 ⑨ 与新增的 ⑩（单字符串字节上限，
 *                    W77）一并写进校验项清单，并说明**超限与格式错分码**的
 *                    理由（超限与宿主可收紧的 `limits` 直接相关）。
 *      2026-10-19  rev1  初版（阶段二：L12 数据交换契约冻结）
 *============================================================================*/
#ifndef XN_IO_PROJECT_H
#define XN_IO_PROJECT_H

#include <stdint.h>
#include <stddef.h>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/IO/XNFormat.h"
#include "XN/IO/CL.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ───────────────────────────────────────────────────────────────────────────
 * 工程文件格式规范（**本段即格式契约**）
 *
 * 工程文件 = 一个 `XNFormat` 容器，含八段（段标签固定，**顺序即写出顺序**）：
 *   "META"  工程文件元信息（`XnProjectMeta`）
 *   "RESRC" 资源表（`XnProjectResource`）
 *   "MACH"  机床表（`XnProjectMachine`）
 *   "TOOL"  刀具表（`XnProjectTool`）
 *   "SETUP" 装夹表（`XnProjectSetup`）
 *   "GROUP" 工序组表（`XnProjectGroup`）
 *   "OPER"  工序表（`XnProjectOperation`，含参数表）
 *   "PATH"  刀路表（`XnProjectPath`，载荷是 CL 二进制形态）
 *
 * 四个"表"段（资源/机床/刀具/装夹/组/工序/刀路）一律按 `XNFormat.h` 的
 * **表段编码约定**写出：`u32 count` + 逐条 `u32 bytes` + 记录体。
 * 记录体内部按本头定义的字段顺序**逐字段显式编码**（`XnFormatScalar` 线型），
 * **禁止整块 memcpy 宿主结构体**——那会把 `sizeof` 与编译器填充写进文件。
 * 字符串按 `u32 bytes` + UTF-8 字节（**不含结尾 NUL**）编码。
 *------------------------------------------------------------------------------
 */

/// 工程文件内的对象类别（**文件自有词汇**）[STABLE]
typedef enum XnProjectClass {
    XN_PROJ_CLASS_NONE      = 0,  ///< 哨兵：未指定
    XN_PROJ_CLASS_PART      = 1,  ///< 零件几何（外部资源）
    XN_PROJ_CLASS_MACHINE   = 2,  ///< 机床
    XN_PROJ_CLASS_TOOL      = 3,  ///< 刀具
    XN_PROJ_CLASS_SETUP     = 4,  ///< 装夹
    XN_PROJ_CLASS_GROUP     = 5,  ///< 工序组
    XN_PROJ_CLASS_OPERATION = 6,  ///< 工序
    XN_PROJ_CLASS_TOOLPATH  = 7   ///< 刀路
} XnProjectClass;

/// 工序参数的值类型（与策略注册表的参数类型一一对应）[STABLE]
typedef enum XnProjectParamType {
    XN_PROJPARAM_NONE    = 0,  ///< 哨兵：未指定
    XN_PROJPARAM_REAL    = 1,  ///< 实数（对应策略参数表的实数型）
    XN_PROJPARAM_INT     = 2,  ///< 整数
    XN_PROJPARAM_BOOL    = 3,  ///< 布尔
    XN_PROJPARAM_TEXT    = 4,  ///< 枚举名/文本
    XN_PROJPARAM_VEC3    = 5,  ///< 三维向量
    XN_PROJPARAM_GEOMREF = 6   ///< 几何引用（资源 id）
} XnProjectParamType;

/// 工序参数项（键 + 类型化值）[EVOLVING]
typedef struct XnProjectParam {
    int32_t    structSize; ///< 必须为 `sizeof(XnProjectParam)`；版本化打头
    int32_t    type;       ///< 值类型（`XnProjectParamType`）
    int32_t    reserved0;  ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* key;       ///< 参数键（与策略注册表参数表同名；借用视图）
    const char* text;      ///< 文本值（`XN_PROJPARAM_TEXT` 时有效；借用视图）
    double     num;        ///< 数值（REAL / INT / BOOL 时有效）
    int64_t    refId;      ///< 几何引用 id（GEOMREF 时有效；-1 = 无）
    double     vec[3];     ///< 向量分量（VEC3 时有效）
} XnProjectParam;

/// 外部资源引用（**相对路径 + 资源标识**）[EVOLVING]
typedef struct XnProjectResource {
    int32_t    structSize; ///< 必须为 `sizeof(XnProjectResource)`；版本化打头
    int32_t    reserved0;  ///< 显式填充（必须置 0；保持 8 字节对齐）
    int64_t    id;         ///< 资源 id（工程文件内唯一；> 0）
    const char* relPath;   ///< **相对路径**（借用视图；以工程文件所在目录为基准）
    const char* uri;       ///< 内容标识（可空；如内容哈希或版本标签）
    uint64_t   bytes;      ///< 资源字节数
    uint32_t   crc;        ///< 资源内容 CRC-32
} XnProjectResource;

/// 工程文件元信息（**可重现性的总账**）[EVOLVING]
typedef struct XnProjectMeta {
    int32_t  structSize;    ///< 必须为 `sizeof(XnProjectMeta)`；版本化打头
    int32_t  versionMajor;  ///< 工程文件主版本（不兼容变更 ⇒ +1）
    int32_t  versionMinor;  ///< 工程文件次版本（仅追加 ⇒ +1）
    XnUnit   unit;          ///< 长度单位（**恒为毫米**；引擎内部单位纪律）
    XnUnit   feedUnit;      ///< 进给单位（**恒为毫米/分钟**）
    int32_t  strategyVersion; ///< 策略注册表版本（策略族整体布局版本）
    int32_t  reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    uint64_t seed;          ///< 随机种子（0 = 引擎无随机性；非 0 必须被策略消费）
    double   chordTol;      ///< 离散公差（mm；ADR-8 的弦高公差）
    double   surfTol;       ///< 表面质量公差（mm）
    double   geomTol;       ///< 几何容差（mm；取 max(实体容差, 弦高, 表面质量)）
    int64_t  createdUnixMs; ///< 创建时刻（Unix 毫秒；**仅供展示**，不影响可重现性）
} XnProjectMeta;

/// 机床（与 `XnMachine` 同构 + 文件内 id）[EVOLVING]
typedef struct XnProjectMachine {
    int32_t    structSize;    ///< 必须为 `sizeof(XnProjectMachine)`；版本化打头
    int64_t    id;            ///< 机床 id（工程文件内唯一；> 0）
    int32_t    settleTimeMs;  ///< 定位稳定时间（ms）
    int32_t    reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* name;         ///< 机床型号（借用视图）
    XnKinChain chain;         ///< 运动链（与 `XnMachine` 同构）
    XnLimit    limit;         ///< 限位
    XnSpindle  spindle;       ///< 主轴
    XnAtc      atc;           ///< 刀库
    XnWcs      wcs;           ///< 工件坐标系
    double     feedOverride;  ///< 进给倍率上限
    double     rapidOverride; ///< 快移倍率上限
} XnProjectMachine;

/// 刀具（与 `XnTool` 同构 + 文件内 id）[EVOLVING]
typedef struct XnProjectTool {
    int32_t      structSize;    ///< 必须为 `sizeof(XnProjectTool)`；版本化打头
    int64_t      id;            ///< 刀具 id（工程文件内唯一；> 0）
    int32_t      number;        ///< 刀号（T 号，1 起）
    int32_t      gauge;         ///< 刀号占用号
    int32_t      reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    XnToolKind   kind;          ///< 用途分类
    XnToolGeom   geom;          ///< 刀刃几何剖面
    double       dia;           ///< 直径（mm）
    double       cornerR;       ///< 刀刃圆角半径（mm）
    double       fluteLen;      ///< 刃长（mm）
    double       fluteZ;        ///< 刃数
    double       shankDia;      ///< 刀柄直径（mm）
    double       fluteToHolder; ///< 刃尖到刀柄端面距离（mm）
    double       fluteRake;     ///< 前角（度）
    double       fluteHelix;    ///< 螺旋角（度）
    double       wearR;         ///< 当前磨损半径（mm）
    double       maxVc;         ///< 额定切削速度上限（m/min）
    double       maxFz;         ///< 单齿最大进给（mm/z）
    double       maxAe;         ///< 最大径向切宽（mm）
    double       maxAp;         ///< 最大切深（mm）
    double       balance;       ///< 动平衡等级
    const char*  name;          ///< 刀具名（借用视图）
} XnProjectTool;

/// 装夹（与 `XnSetup` 同构 + 文件内 id；引用改为资源/对象 id）[EVOLVING]
typedef struct XnProjectSetup {
    int32_t    structSize;      ///< 必须为 `sizeof(XnProjectSetup)`；版本化打头
    int64_t    id;              ///< 装夹 id（工程文件内唯一；> 0）
    int64_t    machineId;       ///< 机床 id（-1 = 无）
    int64_t    partId;          ///< 零件资源 id（-1 = 无）
    int32_t    seq;             ///< 装夹顺序
    int32_t    reserved0;       ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* name;           ///< 装夹名（借用视图）
    XnStockType stockType;      ///< 毛坯类型
    int32_t    reserved1;       ///< 显式填充（必须置 0；保持 8 字节对齐）
    XnFrame    stockFrame;      ///< 毛坯坐标系
    XnVec3     stockSize;       ///< 毛坯尺寸（mm）
    int64_t    stockSolidId;    ///< 实体/网格毛坯资源 id（-1 = 无）
    int64_t    fixtureSolidId;  ///< 夹具实体资源 id（-1 = 无）
    XnVec3     fixtureClearance;///< 夹具安全间隙（mm）
    int32_t    fixtureClampPt;  ///< 需避让的压板点索引（无则 -1）
    int32_t    fixtureActive;   ///< 非 0 = 参与碰撞检查
} XnProjectSetup;

/// 工序组（与 `XnGroup` 同构 + 文件内 id）[EVOLVING]
typedef struct XnProjectGroup {
    int32_t    structSize;   ///< 必须为 `sizeof(XnProjectGroup)`；版本化打头
    int64_t    id;           ///< 组 id（工程文件内唯一；> 0）
    int64_t    setupId;      ///< 所属装夹 id
    int64_t    geomSetId;    ///< 目标几何资源 id（-1 = 用零件整体）
    int32_t    seq;          ///< 组顺序
    int32_t    reserved0;    ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* name;        ///< 组名（借用视图）
} XnProjectGroup;

/// 工序（与 `XnOperation` 同构 + 文件内 id + 策略身份 + 参数）[EVOLVING]
typedef struct XnProjectOperation {
    int32_t   structSize;     ///< 必须为 `sizeof(XnProjectOperation)`；版本化打头
    int64_t   id;             ///< 工序 id（工程文件内唯一；> 0）
    int64_t   groupId;        ///< 所属组 id
    int64_t   toolId;         ///< 刀具 id
    int32_t   number;         ///< 工序号（1 起；NC 中的 O 号）
    int32_t   seq;            ///< 工序顺序
    int32_t   enabled;        ///< 0 = 抑制（保留参数但不生成刀路）
    int32_t   simulated;      ///< 非 0 = 已通过仿真验证
    double    stockAllow;     ///< 目标留量（mm）
    uint32_t  strategyVersion;///< 策略参数布局版本（策略描述符的版本号）
    int32_t   reserved0;      ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* strategy;     ///< 策略键（**字符串**，非句柄；借用视图）
    const char* comment;      ///< 工序注释（借用视图）
    int32_t   nParams;        ///< 参数项数
    int32_t   reserved1;      ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectParam* params; ///< 参数项（**借用视图**）
} XnProjectOperation;

/// 工序刀路（**CL 二进制形态**）[EVOLVING]
typedef struct XnProjectPath {
    int32_t        structSize;  ///< 必须为 `sizeof(XnProjectPath)`；版本化打头
    int32_t        nMoves;      ///< Move 数
    int32_t        reserved0;   ///< 显式填充（必须置 0；保持 8 字节对齐）
    int64_t        operationId; ///< 所属工序 id
    const uint8_t* cl;          ///< 刀路数据（**CL 二进制形态**；借用视图）
    int64_t        bytes;       ///< `cl` 字节数
    uint32_t       crc;         ///< `cl` 的 CRC-32
} XnProjectPath;

/// 工程文件内容（**只读视图**；各数组随产生它的 Arena 生命周期）[EVOLVING]
typedef struct XnProject {
    int32_t   structSize;    ///< 必须为 `sizeof(XnProject)`；版本化打头
    XnProjectMeta meta;       ///< 元信息
    int32_t   nResources;    ///< 资源数
    int32_t   reserved0;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectResource* resources; ///< 资源表（**借用视图**）
    int32_t   nMachines;     ///< 机床数
    int32_t   reserved1;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectMachine* machines;  ///< 机床表（**借用视图**）
    int32_t   nTools;        ///< 刀具数
    int32_t   reserved2;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectTool* tools;        ///< 刀具表（**借用视图**）
    int32_t   nSetups;       ///< 装夹数
    int32_t   reserved3;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectSetup* setups;      ///< 装夹表（**借用视图**）
    int32_t   nGroups;       ///< 工序组数
    int32_t   reserved4;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectGroup* groups;      ///< 工序组表（**借用视图**）
    int32_t   nOperations;   ///< 工序数
    int32_t   reserved5;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectOperation* operations; ///< 工序表（**借用视图**）
    int32_t   nPaths;        ///< 刀路数
    int32_t   reserved6;     ///< 显式填充（必须置 0；保持 8 字节对齐）
    const XnProjectPath* paths;        ///< 刀路表（**借用视图**）
} XnProject;

/// 工程文件失败诊断（**可定位到对象与下标**）[EVOLVING]
typedef struct XnProjectDiag {
    int32_t   structSize;  ///< 必须为 `sizeof(XnProjectDiag)`；版本化打头
    XnIoFault fault;       ///< 失败分类（`XN_IOFAULT_OK` = 无失败）
    int64_t   objectId;    ///< 出错对象的文件内 id（-1 = 不适用）
    int32_t   index;       ///< 出错下标（-1 = 不适用）
    int32_t   reserved0;   ///< 显式填充（必须置 0；保持 8 字节对齐）
    const char* message;   ///< 人类可读原因（借用视图；可空）
} XnProjectDiag;

/// 工程文件读出结果（内容 + 诊断）[EVOLVING]
typedef struct XnProjectLoad {
    int32_t      structSize; ///< 必须为 `sizeof(XnProjectLoad)`；版本化打头
    XnProject    project;    ///< 读出的内容（各数组为**借用视图**，随 Arena 生命周期）
    XnProjectDiag diag;      ///< 失败诊断（成功时 `fault` 为 `XN_IOFAULT_OK`）
} XnProjectLoad;

/**
 * @brief 写工程文件（把工艺树、机床、刀具库与刀路组装成 XNFormat 容器）。[STABLE]
 * @param[in]  proj   工程文件内容（**只读**；各数组为借用视图）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena  Arena（工程文件字节在其中分配）。
 * @param[out] out    接收工程文件字节（**借用视图**，随 Arena 生命周期）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法；**或 `proj->meta` 的容差（`chordTol`/`geomTol`/
 *         `surfTol`）为 `NaN` / `±Inf`**——非有限容差会被**原样持久化**进工程
 *         文件、读回时又原样还原 ⇒ 一颗"打开时才炸"的雷 ⇒ 写前即拒（**只报错、
 *         不修正**：不夹值、不换缺省），校验置于**任何分配与落笔之前** ⇒ 失败时
 *         `*out` 逐字节未改写。
 * @retval XN_IO_MALFORMED 内容不自洽（id 重复、引用不闭合、相对路径越界等）。
 * @retval XN_IO_LIMIT 产出字节数超出上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **写入前先自洽校验**：引用不闭合或 id 重复的工程文件写出去就是一颗
 *       "打开时才炸"的雷，故本入口在写盘前先做一遍 `XnProject_Validate`。
 */
XnStatus XnProject_Write(const XnProject* proj, const XnFormatLimits* limits,
                          XnArena* arena, XnBytes* out);

/**
 * @brief 读工程文件（逐级校验：魔数 → 头 CRC → 版本 → 段 CRC → 记录域）。[STABLE]
 * @param[in]  data   工程文件字节（**借用视图**，由调用方持有）。
 * @param[in]  len    字节数（必须 >= 0）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[in]  arena  Arena（各表在其中分配）。
 * @param[out] out    接收读出结果（`out->structSize` 必须为 `sizeof(XnProjectLoad)`）。
 * @return XnStatus 成功返回 `XN_OK`。
 * @retval XN_BAD_PARAM 参数非法或 `structSize` 不符；**或记录含非有限实数**
 *         （机床 / 刀具 / 工序的浮点承载 ⇒ **读回即拒**，判在落笔之前 ⇒
 *         `out->project` 逐字节未改写）。
 * @retval XN_IO_FAULT 魔数不匹配或容器结构非法。
 * @retval XN_IO_VERSION 主版本不兼容。
 * @retval XN_IO_CRC 头部或段 CRC 不符（**整文件拒绝**）。
 * @retval XN_IO_MALFORMED 记录非法（字段越界 / 引用不闭合）。
 * @retval XN_IO_LIMIT 超出安全上限。
 * @retval XN_OOM Arena 配额不足。
 * @note **失败时 `out->diag` 给出可定位信息**（`fault` + `objectId` + `index`），
 *       `out->project` 的内容**不可依赖**。
 */
XnStatus XnProject_Read(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                         XnArena* arena, XnProjectLoad* out);

/**
 * @brief 校验工程文件的自洽性（引用闭合 / id 唯一 / 资源路径合法 / 单位合法）。[STABLE]
 * @param[in]  proj   工程文件内容（**只读**）。
 * @param[in]  limits 安全上限（可空 ⇒ 用引擎默认）。
 * @param[out] diag   接收诊断（`diag->structSize` 必须为 `sizeof(XnProjectDiag)`；
 *                    可空 ⇒ 不取诊断）。
 * @return XnStatus 自洽返回 `XN_OK`；否则返回 `XN_BAD_PARAM`（参数或**元信息
 *         的浮点字段非有限**）、`XN_IO_MALFORMED`（内容不自洽）或 `XN_IO_LIMIT`
 *         （超出安全上限）。
 * @retval XN_BAD_PARAM 参数非法；**或 `proj->meta` 的容差（`chordTol`/`geomTol`/
 *         `surfTol`）为 `NaN` / `±Inf`**——**形态非法**（容差非有限 ⇒ 后续一切
 *         以它为"让开量"的判据恒假 ⇒ 静默答错）。
 * @retval XN_IO_MALFORMED 内容不自洽（详见 `diag`）。
 * @retval XN_IO_LIMIT 超出安全上限（**表段记录数**或**单字符串字节数**）——
 *         **超限不是"格式错"**：它与宿主可收紧的 `limits` 直接相关
 *         （`XNFormat.h:183` 的"宿主可收紧"契约），故与 `XN_IO_MALFORMED`
 *         **分码**（rev2 订正：⑨ 早已返回 `XN_IO_LIMIT`，而本 `@return`
 *         的旧措辞只写了 `XN_IO_MALFORMED` ⇒ **与实现本就有偏差**，本轮订正）。
 * @note **校验项**：① 各类 id 在文件内唯一；② 机床/零件/组/刀具/几何引用全部
 *       闭合（-1 表示"无"是合法的）；③ 资源相对路径不含绝对路径、盘符、UNC
 *       前缀与越界的 `..`；④ 单位必须是毫米与毫米/分钟；⑤ 每个工序的刀路
 *       至多一条；⑥ **表段记录数**不超过安全上限（`maxRecords` 等，⑨）；
 *       ⑦ **每个字符串字段**的字节数不超过 `maxStringBytes`（⑩）——与
 *       **写端**（`BinStr`）与**读端**（`RdStr`）用**同一份**归一化上限
 *       ⇒ **引擎写不出自己读不回的工程文件**（往返不变式）。
 * @note ⑥⑦ 两项的失败**带定位**：`diag->fault` = `XN_IOFAULT_LIMIT`，
 *       `diag->objectId` = 记录的文件内 id，`diag->index` = 记录在表内的下标，
 *       诊断消息给出**表 + 字段**。
 */
XnStatus XnProject_Validate(const XnProject* proj, const XnFormatLimits* limits,
                             XnProjectDiag* diag);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* XN_IO_PROJECT_H */
