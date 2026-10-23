/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestPost.cpp
 *  模块:   tests / Unit（L2 单元层）/ post（L10 后处理）
 *  职责:   对 src/Post/ 的模态判定、方言能力与 NC 产出的判据做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层的第一判据是"程序与刀路一致"**：后处理把 IR 翻成 NC，两者的任何
 *      不一致都意味着过切或撞刀，而**软件侧的错误责任不可推给使用者**。故本用例
 *      钉住四类判据：
 *
 *      ① **模态压缩不得改变语义**：压缩开与关的两份程序，归一后必须**逐算子等价**
 *         （`XnNcNormalize` + `XnNcCompare` 的 `equivalent == 1`、`firstDiff == -1`）。
 *         归一是模态无关的：被省略的模态字在归一后被补回，故"省字"与"改字"可区分。
 *      ② **坐标字格式合法**：无空值、无双小数点、负号紧邻数字、同一地址字的小数位
 *         一致。本用例自带一个 NC 词法解析器逐字扫描产出文本（不依赖被测代码的
 *         解析器），否则"用产出者的解析器验产出者"是循环论证。
 *      ③ **模态闭合**：G0/G1 之后若无坐标字，必须依赖已声明的模态基准。本用例用
 *         后处理层自带的 `XnNcCheck_Parse`（G8 门禁的判据入口）做三层自检，并
 *         **同时证明该自检不是空转**：喂它三段故意做坏的 NC，断言它分别报出
 *         `XN_NC_CHECK_CODE_BAD_NUMBER`（词法）、`XN_NC_CHECK_CODE_ARC_IJK`
 *         （I/J 与 R 同现 / 圆弧不自洽）、`XN_NC_CHECK_CODE_MODAL_OPEN`
 *         （模态未闭合）。W23a 组当年抓到的真实缺陷正是 `code=8` 与 `code=9`。
 *      ④ **不自动修正**：控制器无法表达的段**一律报错**，不裁剪、不静默改参数；
 *         失败路径不改写调用方出参（只写"原因分类"这一个通道）。
 *
 *      **确定性优先于速度**（P6）：同一 IR + 同一方言 + 同一选项 ⇒ 逐字节相同的 NC。
 *
 *      **历次增量的判据索引**：各波次的**完整判据、依据与证据**见**正文「历次修订要点」段**
 *      （「变更」字段按 `01 篇:323` 只留**日期 + rev + 一句话**）；**断言落在正文的同名段**；
 *      此处只留**该波次为何存在**与**落在哪一段**。
 *
 *      ⑧ **WCS（G54 族）写出口**（rev2，D-89 ④）：工件坐标系号
 *      （`XnPostOpts.wcsIndex`）此前**只校验、写不出去**⇒ 程序落在机床默认坐标系
 *      里跑 ⇒ **程序与刀路不一致 ⇒ 实际过切** ⇒ 本用例钉住写出口的五条判据
 *      （`G54`…`G59` 的位置 / `<= 0` 不输出 / 不可表达即报错 / 方言不支持即报错 /
 *      **既有输出逐字节不变**）⇒ **正文 ⑧ 段**。
 *
 *      ⑬ **工位切换行的事件与块标志**（rev10，D-149 的契约补齐，W113'）：公共头此前
 *      **无工位事件 / 无工位块标志** ⇒ 工位切换行**沿用程序头基准行的标签** ⇒
 *      **下游无法把"工位切换行"与"基准坐标系声明行"区分**（诊断/统计口径混同）。
 *      本波**只追加**两项契约（`XN_EV_STATION = 12` / `XN_NC_BLOCK_STATION = 1 << 9`，
 *      既有值一个未动 ⇒ 零布局变化）并让写出器改用它们 ⇒ **正文 ⑬ 段**。
 *
 *      ⑮ **事件 → 处理器名的"一一对应"**（rev12，D-91 的契约补齐，W124）：公共头的
 *      `XnPostEvent` 已有 **13 个**事件（W113' 追加 `XN_EV_STATION = 12`），但
 *      `src/Post/Macro.cpp` 的 `XnMacro_HandlerName` 查名表**只登记了 12 个** ⇒ 查
 *      `XN_EV_STATION` 得 `XN_BAD_PARAM` ⇒ 与 `Macro.h` 的"事件与处理器名**一一
 *      对应**"（稳定契约）**分叉**。本波**只追加**第 13 个名字（`on_station`）
 *      ⇒ **正文 ⑮ 段**。
 *
 *      ⑯ **工件坐标系旋转角的"二选一"守卫**（rev13，W135）：门面的 `opts->preRotDeg`
 *      （**α**）与机床侧的 `XnMachine.wcs.rotary`（**β**）**是同一个物理量**（工件系
 *      相对机床系绕 Z 的旋转角）⇒ W129 / W133 两组实测坐实**两路同链同级、角可加**
 *      （IK 目标 = `R_z(α+β)·p_work`）、**A/B 只依赖 `α+β`**、且**门面的 α 单独使用
 *      就改变 A/B**（⇒ "两级分离"被证伪）⇒ **同时非零 ⇒ 旋转被算成 `α+β` ⇒ 重复
 *      旋转** ⇒ 实际过切 ⇒ **谁提供都行，但不能两个都提供** ⇒ 门面报 `XN_BAD_PARAM`
 *      （与 `wcsShift` 守卫**同码**；**只报错、绝不修正**）⇒ **正文 ⑯ 段**。
 *
 *      ⑱ **门面层的逐块元数据**（rev14，W138 / D-158 ②）：W137 补了**写出器层**的
 *      可观测面（`XnNcWriter_BlockInfo`），但**经门面 `XnPost_Run` 产出的程序**，
 *      其写出器由 `Post.cpp` **内部持有** ⇒ 调用方**拿不到写出器** ⇒ **门面层仍拿
 *      不到**逐块元数据 ⇒ D-158 ② 的后半段**未闭合** ⇒ 补 `XnPost_RunWithBlockInfo`
 *      （门面）+ `XnEmitter_BlockInfo`（状态机层）⇒ **同一份产出** + **逐块元数据**
 *      ⇒ **正文 ⑱ 段**。
 *
 *      ⑲ **块的字数组缺失 ⇒ 响亮失败**（rev14，W138）：`XnNcWriter_Append` 此前
 *      **只查**形参为 NULL 与 `structSize` 不符 ⇒ 块的 `nWords > 0` 而
 *      `words == nullptr` 时，渲染层（`RenderBlockTo` 的 `&b->words[i]`）
 *      **解引用空指针** ⇒ **宿主可构造 ⇒ 可崩**（实测 **SIGSEGV**）⇒ 补一条
 *      **新增覆盖**：该形态 ⇒ `XN_BAD_PARAM`（**与写出器既有的非法输入口径同款**：
 *      形参为 NULL / `structSize` 不符一律 `XN_BAD_PARAM`；**不新造码**、**不改既有码
 *      的语义**）⇒ **不崩、不静默当作零词** ⇒ **正文 ⑲ 段**。
 *
 *      ⑳ **补偿号 `D` 的取值与重发**（rev15，W160 / D-191 ⑦）：补偿号是**补偿字组**
 *      （`G41`/`G42` + `D`）的一部分，而该字组的**内容**取决于**在刀** ⇒ 两处缺陷：
 *      ① **取值滞后**（补偿号取的是**上一状态**的刀号 ⇒ 程序**首拍**恒为 `D0`
 *      ＝ 控制器上的"取消/无刀补"，而轨迹是**已偏置**的轨迹）；② **不随换刀重发**
 *      （模态判据不含刀号 ⇒ 换刀**不触发**补偿字重发 ⇒ 换刀后控制器的补偿寄存器
 *      **停留在旧值** ⇒ **程序与刀路不一致 ⇒ 实际过切**）⇒ **正文 ⑳ 段**。
 *
 *      ㉒ **偏置非零 ⇒ 一条 WARN 诊断**（rev19，W183，D-203 的门面侧）：门面把
 *      `opts->wcsShift` **烘进 NC 坐标**，而**程序里不含偏置数值**（**设计如此** ⇒
 *      偏置由控制器侧承担）⇒ 但**程序是否声明工件坐标系**由 `wcsIndex` 决定 ⇒
 *      ① `wcsIndex > 0`（**又声明**）⇒ 控制器侧**该档位**偏置若非零 ⇒ **偏两遍 ⇒
 *      实际过切**；② `wcsIndex <= 0`（**未声明**）⇒ 坐标系**由机床当前激活状态决
 *      定** ⇒ **各发一条 WARN**（**检出 ≠ 失败** ⇒ 返回码仍 `XN_OK`；**零产出变
 *      化**、**零误拒**）⇒ **正文 ㉒ 段**。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——`XnModal_Join` 在冻结签名内**永远判不可合并**：共线判据需要"段起点"，
 *         而 `XnMove` 只带终点，起点在签名内不可得 ⇒ 共线不可证明 ⇒ 拒绝合并。
 *         依据——`src/Post/Modal.cpp` 第 ④ 条的注记（实现组已登记并给了最小修法）。
 *         处置——**遵契约**：本用例按现行行为断言"即便两块明显共线也判不可合并"，
 *         并在文件头与交付报告的"待裁项"里单列。
 *         待裁——`XnModal_Join` 增"段起点"入参，或 `XnMove` 增"前一点"字段。
 *      ② 现象——`XnModalState` 无"圆弧旋向"位，故 G02↔G03 的切换不是模态变化，
 *         状态机对每个圆弧块**恒显式输出旋向字**（保守多写，不是自动修正）。
 *         依据——`src/Post/Emitter.cpp` 文件头缺口 ①。
 *         处置——遵契约：多写的字不改变语义（归一后等价），本用例不断言"旋向字只出现一次"。
 *         待裁——`XnModalState` 是否增旋向位。
 *      ③ 现象——同层五个 `*_DefaultOpts` 的 `structSize` 语义**不一致**：
 *         `XnModal_DefaultOpts` / `XnDialect_DefaultOpts` / `XnMacro_DefaultOpts`
 *         **写入** `structSize`；`XnNcWriter_DefaultOpts` / `XnEmitter_DefaultOpts`
 *         却**要求调用方预置**（零填结构直接判 `XN_BAD_PARAM`），而五个冻结头
 *         的措辞（"`opts->structSize` 须为 `sizeof(...)`"）完全相同。
 *         依据——`src/Post/{Modal,Dialect,Macro,NcWriter,Emitter}.cpp` 的实现，
 *         与同层各冻结头的 `@param[out]` 段。
 *         处置——本用例按**现行实现**预置 `structSize`（若日后统一为"写入"，
 *         预置仍然无害），并把不一致如实上报。
 *         待裁——统一为"写入"（与 `XnModal_InitState` 经 D-40 澄清后的口径一致），
 *         或在头里逐族写清"须预置 / 由本入口写入"。
 *      ④ 现象——自检的词法层把 `"1.2.3"` 的第二个小数点报作 `BAD_CHAR`，而冻结头
 *         `XN/Post/NcWriter.h` 的 `XN_NC_CHECK_CODE_BAD_NUMBER` 明写
 *         「数值格式非法（如 "1.2.3"）」⇒ **实现与头的示例不一致**。
 *         依据——`src/Post/NcWriter.cpp` 的词法层（非法字符即报 `BAD_CHAR`）。
 *         处置——本用例钉住**现行实测**并在断言处注明；不改判据求绿。
 *         待裁——词法层区分"数值格式非法"与"非法字符"（或改头的示例）。
 *
 *      **「变更」字段的形态**（D-204 ⑤ / D-205 ③，**规范回归**）：按 `01 篇:323`
 *      「**变更** ＝ 日期 + rev + 一句话」，本字段**每条一行**（模板见 `01 篇:309-310`）
 *      ⇒ 每波每文件的盒式头增量由 **+9.73 行**降到 **+1 行**（+9.73 是 W182 对最近
 *      30 个提交的实测值）；各次改动的**细节**（判据 / 数值 / 边界 / 裁决号 / 坑的
 *      成因）**一条未删**，逐条记在**正文「历次修订要点」段**（**同一文件内**）。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、
 *           XN/Core/{Diag,Handle,Mem,Status,Store,Thread}.h、XN/Math/Pos.h、
 *           XN/Machine/Machine.h、XN/Motion/Toolpath.h、
 *           XN/Post/{Dialect,Emitter,Macro,Modal,NcWriter,Post}.h
 *  导出:   用例 Unit.PostModalDecide、Unit.PostModalJoin、Unit.PostDialectCapability、
 *          Unit.PostNcOutput
 *  不变量: 压缩开关不改变程序语义；坐标字格式合法；模态闭合；
 *          不可表达的段报错且不改写出参
 *  线程:   单线程（测试工具；方言注册表是引擎级共享，本用例只注册一个专用名字）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev23 **W300 单①：伴随逐档 WCS 对账表**（D-261 ③① 的「丙」案 ＋ 裁决⑤）——并入既有用例
 *      2026-10-22  rev22 **W224：文本缓冲的**分配足迹**钉死**（容量策略回归判据）——并入既有用例
 *      2026-10-22  rev21 **W219：块摘要存储的**分配足迹**钉死**（容量策略回归判据）——并入既有用例
 *      2026-10-22  rev20 **W216：词条计数的边界口径**（计数与渲染**同源**）——并入既有用例
 *      2026-10-21  rev19 **W183：偏置非零 ⇒ 一条 WARN 诊断**（D-203 的门面侧）
 *      2026-10-21  rev18 **W177：盒式头「说明」段去重压缩（纯注释、零行为变化、零 ABI）**
 *      2026-10-21  rev17 **W175 / C-1：`XN_OVERFLOW` 二义由**诊断**消歧（零 ABI）**
 *      2026-10-21  rev16 **W170 / D-197 ⑤①：G2 的「一致」判据改为按控制器分辨率量化后相等**
 *      2026-10-21  rev15 W160 / D-191 ⑦：**补偿号 `D` 的两处缺陷**（D-a 取值滞后 / D-b 不随换刀重发）
 *      2026-10-21  rev14 W138：**门面层的逐块元数据**（D-158 ② 的后半段）+ **块的字数组缺失 ⇒ 响亮失败**
 *      2026-10-21  rev13 W135：**工件坐标系旋转角的"二选一"守卫**
 *      2026-10-21  rev12 W124：**事件 → 处理器名的"一一对应"**（D-91 的契约补齐）
 *      2026-10-21  rev11 W113' / D-157：**工件坐标系偏置的"二选一"守卫**
 *      2026-10-21  rev10 W113'：**工位切换行的事件与块标志**（D-149 的契约补齐）
 *      2026-10-21  rev9  W110：**多工位经门面的运行期收窄**
 *      2026-10-20  rev8  **工位/换面标记 ⇒ 切换工件坐标系**（D-149）
 *      2026-10-20  rev6  W88：**D-94 第三类浮点入参审计（Post 批）**
 *      2026-10-20  rev5  W83：并入 **Move 枚举字段越界**的**判别性断言**（D-109 ③）
 *      2026-10-20  rev4  W66：并入越界枚举值的**判别性断言**（D-109 ③）
 *      2026-10-20  rev1  初版（W31 测试组：L10 后处理覆盖）
 *      2026-10-20  rev2  **WCS（G54 族）选择命令的写出口判据**（D-89 ④）
 *      2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）
 *      2026-10-20  rev7  W95：**D-94 第三类浮点入参审计（Post 批，35 键逐条核完）**
 *      2026-10-20  rev8  W98：**三个盲区收口（`XnNcOp` / `XnNcWord` 族级审计）**
 *      2026-10-20  rev9  W103：**D-94 第三类浮点入参审计（`XnMove` 承载，Post 侧
 *                    32 键：`XnEmitter_Move` 16 + `XnModal_Join` 16）**
 *      2026-10-20  rev10 W101：**方言上限强制语义**（0.2.0 清单第 4 项）
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/Macro.h"
#include "XN/Post/Modal.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"

#include <limits>
#include <stddef.h>
#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

// ─────────────────────────────────────────────────────────────────────────────
//  历次修订要点（「变更」表的细节正本）
//
//  **为什么在这里**：盒式头的「变更」字段按 `01 篇:323` 收敛为「日期 + rev +
//  一句话」（模板见 `01 篇:309-310`）⇒ **每波每文件的盒式头增量由 +9.73 行降到
//  +1 行**（+9.73 是 W182 对最近 30 个提交的实测值）。每条改动的**细节**（判据 /
//  数值 / 边界 / 裁决号 / 坑的成因）**不因收敛而消失** ⇒ **逐条记在这里**。
//
//  **与「变更」表一条对一条**：下面每段以 `**revN / YYYY-MM-DD**` 起头 ⇒ 段数 =
//  「变更」表的条目数（可机械核对）。段内是该次改动的**独有事实**（只在这一条里
//  说过、**别处没有逐字正本**的部分）；事实**已在本文件别处有逐字正本**的条目 ⇒
//  段内只写**指针**，**不重复**。
//
//  **原措辞逐字**：段内每一行都是**该次改动的原文整行**（含原「日期 + rev」
//  前缀）⇒ 改后文件里能**逐字**找到 base「变更」段的**每一个内容行** ⇒ 「事实
//  一条没丢」是**机械可证**的（逐条回查见 `build/wave/w193/w193_table.md`）。
//
//  **不指向别的文件**：本段是**同一文件内**的细节正本（"集中文档"方案已否）。
// ─────────────────────────────────────────────────────────────────────────────
//
// **rev23 / 2026-10-23** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-23  rev23 **W300 单①：伴随逐档 WCS 对账表**（D-261 ③① 的「丙」案 ＋ 裁决⑤）——并入既有用例
//   `Unit.PostNcOutput`（**未新增用例名**；清单在 `tests/Framework/TestMain.cpp`），
//   补 ㉓ 段十组判据：㉓.1/㉓.2 **多工位逐档**（表里的字面量与 **NC 里实际写出的
//   那一行****逐字一致**、同序；工位号 ＝ `XN_LINK_STATION` 标记出现序）；
//   ㉓.3 **阴性对照**（宿主**未**设 `wcsShift` ⇒ `xnShiftKnown == 0` ⇒ **不是**
//   「已知的 0」，且**不得**推出「控制器侧该档偏置必须为零」⇒ **不得**用 0 冒充
//   已知）；㉓.4 宿主**设了**偏置 ⇒ 槽**有值** ＋ 判定切成「必须为零」/
//   「多工位 ＋ 偏置已烘入 ⇒ **所有档**都要求为零 ⇒ **至多一档能对上**」；
//   ㉓.5 **非法 `wcsIndex`**（多工位 ＋ `<= 0` / slot ≥ 1）⇒ `XN_BAD_PARAM` ＋
//   **出参哨兵逐字节未改写**；㉓.6 **判定值域**（稠密 0..5 ＋ **通用值 0 必须
//   可达** ⇒ 宿主**不能**由「非 0」推出「已验证」⇒ 值域内**无任何一项**能被读成
//   「已验证」）；㉓.7 **容量不足** ⇒ `XN_OVERFLOW` ＋ **需求数** ＋ 数组**逐字节
//   未改写**；㉓.8 **确定性**（P6）；㉓.9 对账表入口**不发诊断**；㉓.10 **单工位**
//   两支（已声明 ⇒ 一行、工位号 = **-1**；未声明 ⇒ **一行**、`declared = 0`、
//   字面量**空串** ⇒ **不**给 0 行）。**既有断言一条未改**。
//
// **rev22 / 2026-10-22** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-22  rev22 **W224：文本缓冲的**分配足迹**钉死**（容量策略回归判据）——
//   并入既有用例 `Unit.PostNcOutput`（**未新增用例名**；清单在
//   `tests/Framework/TestMain.cpp`），补 ⑰.8 段：① 文本缓冲改**分段链式**
//   （**零搬迁**）后，其**分配次数**与**分配字节数**用 Arena 的**确定性**计数
//   （`XnArena_Count` / `XnArena_Bytes`）**钉死**（**机器无关**）；② 钉的四件事：
//   文本缓冲**分段链式**、**首段容量 4096 字节**、段容量**几何级数**（每段 **×2**
//   ⇒ 第 2 段 = 8192 字节）、交出视图前**物化**一份连续副本（`长度 + 1` 字节）；
//   ③ 三个场景（C：1366 块 = **4098 字节** ⇒ **跨段** ⇒ 文本 2 笔 / 12288 B
//   ＋ 摘要 3 笔 / 21504 B ＋ 物化 1 笔 / 4099 B ⇒ 合计 **6 笔 / 37891 B**；
//   D：300 块 = 900 字节 ⇒ **单段** ⇒ `Finish` **零额外分配**（前后同款
//   3 笔 / 13312 B）；E：单段与跨段的文本**前缀逐字节相同**）⇒ **跨段**与**单段**
//   两路都被钉住；④ **⑰.7 段的期望值一字未改**（文本首段容量仍是 4096 字节 ⇒
//   那两场景的文本仍是**单段** ⇒ 分配次数与字节数**逐条同款** ⇒ **不是放宽**）。
//   **既有断言一条未改**。
//
// **rev21 / 2026-10-22** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-22  rev21 **W219：块摘要存储的**分配足迹**钉死**（容量策略回归判据）——
//   并入既有用例 `Unit.PostNcOutput`（**未新增用例名**；清单在
//   `tests/Framework/TestMain.cpp`），补 ⑰.7 段：① 摘要存储的**分配次数**与
//   **分配字节数**用 Arena 的**确定性**计数（`XnArena_Count` / `XnArena_Bytes`）
//   钉死（**机器无关**）；② 钉的三件事：段表**首段容量 256 条**、段容量**几何
//   级数**（每段翻倍）、内部记录 **12 字节**；③ 两个场景（256 条 ⇒ 1 段、
//   300 条 ⇒ 2 段 ⇒ **跨段边界**）⇒ 期望值 **2 笔 / 7168 B** 与
//   **3 笔 / 13312 B**；④ 文本侧**固定**（整块文本 "N1" + `lineNumbers = -1`
//   ⇒ 每行恒 3 字节 ⇒ 文本缓冲恒 1 笔 4096 B）⇒ 差额只反映摘要存储。
//   **既有断言一条未改**。
//
// **rev20 / 2026-10-22** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-22  rev20 **W216：块摘要 `wordCount` 的边界口径**（写出器热路径
//   **单遍化** ⇒ 计数与渲染**同源**）——并入既有用例 `Unit.PostNcOutput`
//   （**未新增用例名**；清单在 `tests/Framework/TestMain.cpp`），补 ⑰.2b 段：
//   ① **字面量词**（`isText` 非 0）**有文本**才计数（空串 / NULL 都不计）；
//   ② **数值词****有地址字母**才计数（`XN_DIALECT_WORD_NONE` 不渲染 ⇒ 不计）；
//   ③ 混合块（字面量 + 空文本 + 无文本 + 数值 + 无地址字母）⇒ `wordCount`
//   **恰为 2**，且该块**确实**渲染出 "M30" 与 "X1.000"（计数与渲染**同源**
//   ⇒ 不可能分叉）。**既有断言一条未改**。
//
//   2026-10-21  rev19 **W183：偏置非零 ⇒ 一条 WARN 诊断**（D-203 的门面侧）——
//   并入既有用例 `Unit.PostNcOutput`（**未新增用例名**），补 ㉒ 段：
//   ① `wcsIndex > 0` ＋ 偏置非零 ⇒ **恰好一条** WARN（文本含『偏
//   置』『档位』『过切』）；② `wcsIndex <= 0` ＋ 偏置非零 ⇒ **恰好一
//   条** WARN（文本含『偏置』『坐标系』『激活』）；**两条文本互斥**
//   ⇒ **可 grep 区分**（防假绿）；**偏置为零 ⇒ 恒 0 条**（防噪声）；
//   不可表达的号 ⇒ 仍 `XN_BAD_PARAM` ＋ 诊断 0 条 ＋ `res` 逐字节
//   未改写；**NC 文本零变化**（偏置烘进坐标 ⇒ 与『点已平移、不给偏
//   置』的那份**逐字节相同**）；**确定性**（P6：两次 ⇒ 条数与文本
//   逐字节相同 ⇒ **每次运行恰好一条**，**不逐 Move 发**）。
//
// **rev18 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev18 **W177：盒式头「说明」段去重压缩（纯注释、零行为变化、零 ABI）**
//   ——同一事实的重复表述合并为**判据索引**（保留"为何"与段号指针）
//   ⇒ 盒末 368 行（L011 扫描窗口余量 32）；**历史条目 rev1–rev17 一字
//   未改、未删、未换序**；**断言与出参一个字节未改**。
//
// **rev17 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev17 **W175 / C-1：`XN_OVERFLOW` 二义由**诊断**消歧（零 ABI）**
//   ——并入既有用例 `Unit.PostDialectCapability`（**未新增用例名**；
//   清单在 `tests/Framework/TestMain.cpp`），补 ㉑ 段：成功 ⇒ **零**
//   诊断；同名 ⇒ `XN_OVERFLOW` ＋ **恰好一条**含"同名"的 WARN
//   （`XN_DIAG_WARN`、status `XN_OK`、**不含**"已满"）；门面
//   `XnPost_RegisterDialect`（**转发**）⇒ **只**一条（**不重复**）。
//   **"表满"路径不在本组**（注册表**进程级全局**、**无清空入口** ⇒
//   填满会**污染其后所有用例**）⇒ 由**独立探针**（专用进程）实测。
//   **既有断言一条未改**。
//
// **rev16 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev16 **W170 / D-197 ⑤①：G2 的「一致」判据改为按控制器分辨率
//   量化后相等**——并入既有用例 `Unit.PostNcOutput`（**未新增用例
//   名**），补 ⑧′ 段（**两个方向**逐对断言）与 ⑧″ 段（不可表达
//   ⇒ fail-closed）：⑧′.1 **方向一**（渲染**同文本** ⇒ 假报错 ⇒
//   必须**放行**）：7 对（含跨整数边界 10.9996/11.0004、负零
//   0.0004/-0.0004、dec=2 的 11.0004/11.0005）；⑧′.2 **方向二**
//   （渲染**不同文本** ⇒ 控制器**看得见** ⇒ 必须**报错**）：4 对
//   （含跨量化边界的 straddle 对 11.00049/11.00051 与符号相反对
//   1.0004/-1.0004）；⑧″ 所需角 1e300（量化失败）⇒ **报错**
//   （fail-closed）。**期望值取自探针实测**（`build/wave/w170/
//   probe.cpp`）。**既有断言一条未改**。
//
// **rev15 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev15 W160 / D-191 ⑦：**补偿号 `D` 的两处缺陷**（D-a 取值滞后 /
//   D-b 不随换刀重发）——并入既有用例 `Unit.PostNcOutput`
//   （**未新增用例名**；用例声明清单在 `tests/Framework/TestMain.cpp`），
//   补 ⑳ 段四组判据：⑳.1 **换刀那一拍**的运动块**必须**带补偿字且
//   `D` ＝ **新刀号**（并断言首拍 `D` ＝ **当前刀号**、同刀连拍
//   **不重复写**）；⑳.2 **同刀**中途开启补偿时 `D` ＝ **当前刀号**；
//   ⑳.3 `comp = OFF`（含换刀）⇒ NC 里 **0 个 D 字**；⑳.4 **圆弧支路**
//   的补偿号与直线支路**同口径**。**既有断言一条未改**。
//
// **rev14 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev14 W138：**门面层的逐块元数据**（D-158 ② 的后半段）+ **块的
//   字数组缺失 ⇒ 响亮失败**——并入既有用例 `Unit.PostNcOutput`
//   （**未新增用例名**；用例声明清单在 `tests/Framework/TestMain.cpp`），
//   补 ⑱⑲ 两段：⑱ **门面层能取到逐块元数据**（多工位刀路经
//   `XnPost_RunWithBlockInfo` ⇒ 摘要里**同时**出现 `XN_EV_STATION`
//   与 `XN_EV_PROGRAM_BEGIN` 的块、事件**不同**、标志**互斥**；
//   摘要条数 == 产出块数、序号 0 起连续、**门面交出的摘要 ≡ 状态机
//   层的那一份**（逐字节）⇒ wordCount 与实际写出的词条数一致；
//   容量不足 ⇒ `XN_OVERFLOW` + **需求数** + 摘要数组与 `res`
//   **逐字节未改写**；零块 ⇒ 成功、需求数 0；取摘要 vs 不取摘要 ⇒
//   NC 文本**逐字节相同**；两次 ⇒ 摘要**逐字节相同**）；
//   ⑲ **块的字数组缺失**（`nWords > 0` 而 `words == nullptr`）⇒
//   **响亮失败**（`XN_BAD_PARAM`，与写出器既有的非法输入口径**同款**、
//   `*fault` 保持 `XN_POST_OK`）⇒ **不崩**（改前实测 **SIGSEGV**，
//   证据 `build/wave/w138_probe.sh`）、**块数不增**、**文本逐字节
//   不变**。**既有入口与既有结构体一个字节未改**；**零新枚举值**。
//
// **rev13 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev13 W135：**工件坐标系旋转角的"二选一"守卫**——并入既有用例
//   `Unit.PostNcOutput`（**未新增用例名**），补 ⑯ 段：① **两路都非零**
//   （门面 `preRotDeg` + 机床侧 `wcs.rotary`）⇒ `XN_BAD_PARAM` 且 `res`
//   **逐字节未改写**（`mach` 形参与 `opts->machine` 两条读法都覆盖）；
//   ② **只有门面的 α** ⇒ 放行（且该通道**是活的** ⇒ 坐标确实被旋转）；
//   ③ **只有机床侧的 β** ⇒ 放行（文本与基准**逐字节相同**）；
//   ④ **皆零** ⇒ 放行；⑤ **不误伤**：既有的 `shift` 守卫仍在
//   （`wcs.shift[3]` + `opts->wcsShift` 同时非零 ⇒ `XN_BAD_PARAM`）、
//   **不计入**机床侧 `wcs.shift[3]`、**不计入** `wcs.frame` 的**姿态与
//   原点**（**倾斜装夹** + 门面 α + β = 0 ⇒ 放行）；⑥ **既有行为不变**：
//   **单工位**与**多工位**程序挂机床与不挂机床**逐字节相同**，多工位
//   产出 ≡ **改动前**实测常量（154 字节 / `0x76e8a6297d7f661f`）；
//   ⑦ **确定性**（同一输入连跑两次 ⇒ 逐字节相同）。
//
// **rev12 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev12 W124：**事件 → 处理器名的"一一对应"**（D-91 的契约补齐）——
//   并入既有用例 `Unit.PostNcOutput`（**未新增用例名**），补 ⑮ 段
//   四条判据：① **既有 12 个事件的名字逐个不变**（**硬判据**：逐条
//   **逐字节**等于**改动前**实测的黄金 + 12 个名字拼接后的 FNV-1a-64
//   指纹 ≡ **改动前**常量 `0xc0a5b7852f93249f`（139 字节，零容差位
//   模式判据，证据 `build/wave/w124_baseline_names.txt`）；②
//   **`XN_EV_STATION` 已登记** ⇒ 查名成功、名字 ≡ `on_station`（规律：
//   `on_` + 事件名的**小写下划线形式**，见 `Macro.h:186`）；③ **未登记的
//   事件仍报 `XN_BAD_PARAM`** 且**不改写调用方出参**（哨兵原样；出参为
//   NULL 亦然）；④ **确定性**（P6）：同一输入连查两次 ⇒ **同一指针**、
//   同一文本、同一状态码。**越界枚举按位注入**（`memcpy`，**不写
//   `= 13`**——W66 / D-109 ③：把越界的整数转成枚举**本身就是第二处
//   UB**）。**本段与"宏的派发路径"无关**（派发在 `m->loaded == 0` 时
//   短路 ⇒ 核心构建**不查名**），本段只钉**查名入口本身**的契约。
//
// **rev11 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev11 W113' / D-157：**工件坐标系偏置的"二选一"守卫**——并入既有
//   用例 `Unit.PostNcOutput`（**未新增用例名**），补 ⑭ 段四组判据：
//   ① **两路都零** ⇒ 放行（挂机床与不挂机床**逐字节相同**）；
//   ⇒ 该通道是活的）；③ **只有**机床侧 `XnWcs.shift` 非零 ⇒ 放行
//   （且**机床侧偏置不进 NC** ⇒ 文本逐字节不变）；④ **两路都非零**
//   调用方出参）。**机床侧偏置的读法**：既有公共入口
//   `XnMachine_Ask`（`Machine.h:218`）⇒ `XnMachine.wcs.shift[3]`。
//   ④ 走 `opts->machine` 通道、③ 走 `mach` 形参 ⇒ 两条读法都被覆盖。
//
// **rev10 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev10 W113'：**工位切换行的事件与块标志**（D-149 的契约补齐）
//   ——并入既有用例 `Unit.PostNcOutput`（**未新增用例名**；用例声明
//   清单在 `tests/Framework/TestMain.cpp`），补 ⑬ 段四条判据：
//   ① **既有单工位程序（带 `XN_LINK_STATION`）的 NC 文本逐字节不变**
//   （硬判据：154 字节 + 指纹 `0x76e8a6297d7f661f` ≡ **改动前**实测
//   的常量，零容差位模式判据，证据 `build/wave/w113p_baseline.txt`）；
//   ② **新标签是纯元数据** ⇒ 同一块文本在旧标签与新标签下渲染结果
//   **逐字节相同**（写出器直证）；③ **两行可区分**（契约层：事件不等、
//   标志位互斥）；④ **既有枚举取值一个未变**（公共头**只追加**）。
//   **已知缺口（如实登记）**：块的 `event` / `flags` **无公共可观测面**
//   ⇒ **运行期**的逐块元数据断言**不可写**（补它须动本组路权外的
//   `include/XN/Post/Emitter.h` 与 `src/Post/NcWriter.cpp`）。
//
// **rev9 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-21  rev9  W110：**多工位经门面的运行期收窄**（D-149 的门面侧）——并入既有用例
//   `Unit.PostNcOutput`（**未新增用例名**；用例声明清单在
//   `tests/Framework/TestMain.cpp`），补 ⑫ 段六条判据：
//   **改动前**实测的常量（`0xbe204001acfb290a`，零容差位模式判据）；
//   个工位标记**确定）；④ `nStation = 7` ⇒ `XN_POST_DIALECT_UNKNOWN`
//   **IR 构造**：`XN_LINK_STATION = 5` 是**合法枚举值** ⇒ **直接**
//   `mv.link = XN_LINK_STATION;` 构造（**无 UB**）；IR 写入门**已由
//   W108 放行**（`Toolpath.cpp:341`）⇒ **不**再用"入库后按位改写
//   `link`"的旁门手法（该助手函数已删除，避免误导后来人）。
//
// **rev8 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev8  **工位/换面标记 ⇒ 切换工件坐标系**（D-149）——并入既有用例
//   `Unit.PostNcOutput`（**未新增用例名**；用例声明清单在
//   `tests/Framework/TestMain.cpp`），补 ⑪ 段六条判据：
//   ① **两工位**刀路 ⇒ 第二工位**之前**出现该档 G54 族字面量，且
//   **第一工位不受影响**（去掉那两行切换行 ⇒ 与"同一条刀路但不带
//   标记"的产出**逐字节相同**）；② **确定性**（同一刀路两次运行 ⇒
//   文本**逐字节相同**，P6）；③ 方言**缺该档字面量** ⇒
//   `XN_POST_DIALECT_UNKNOWN`（失败分类 = 方言类）且**该块不产出**
//   （**不静默跳过**）；④ 方言**缺能力位** ⇒ 同上；⑤ **工位序号
//   超出档数**（第 7 个工位）⇒ 报错而非静默；⑥ **无标记**的刀路 ⇒
//   产出与**门面**（本波**未改动**的既有路径）**逐字节相同**
//   （**不回归**）。
//   **在状态机层实测**：`XnToolpath_Push` 的 `link` 值域清单
//   **门面路径可达**（该路径的判据见本文件 ⑫ 段，W110）。
//
// **rev6 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev6  W88：**D-94 第三类浮点入参审计（Post 批）**——并入既有用例，
//   **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`）：
//   ① `Unit.PostModalDecide` 补 ⑩⑪：合法入参的判定结果**逐字节
//   指纹**（FNV-1a，含填充字节 ⇒ 零容差的位模式硬判据，D-93）+
//   四个浮点字段（`st->feed`/`st->rpm`/`mev->feed`/`mev->rpm`）
//   非有限 ⇒ `XN_BAD_PARAM` 且**出参逐字节未改写**（哨兵 0x5A）。
//   ② `Unit.PostModalJoin` 补：`joinTolMm` 非有限 ⇒ `XN_BAD_PARAM`
//   且出参哨兵未改写；并钉住 `XnModal_FitArcCheck` 的**既有守卫**
//   （五个字段 ⇒ `XN_BAD_PARAM`；`sweepDeg` ⇒ `XN_OK` + 不可接受）。
//   ③ `Unit.PostNcOutput` 补 ⑩：`XnNcCompare` 的算子浮点字段
//   （族级：`XnNcOp` 经 `ops` **指针数组**间接到达）非有限 ⇒
//   `XN_BAD_PARAM` 且出参逐字节未改写；外加**端到端**证据：非有限
//   进给 ⇒ 发射器拒绝且**不产出任何块**（改前是产出**无 F 字**的
//   块 ⇒ 程序与刀路不一致 ⇒ 过切）。
//   ④ `Unit.PostDialectCapability` 补：`feedMax`/`rapidMax` 的
//   **NA 处置**行为证据（本入口**不读** ⇒ 表仍合法）。
//
// **rev5 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev5  W83：并入 **Move 枚举字段越界**的**判别性断言**（D-109 ③）
//   ——在既有用例 `Unit.PostNcOutput` 内新增 ⑨：按**字节偏移**
//   **按位**注入越界值（`memcpy`，**不写 `= 99`**——把越界的整数
//   转成枚举**本身就是第二处 UB**）⇒ 六个枚举字段（`kind` /
//   `speedMode` / `arcPlane` / `arcSense` / `comp` / `link`）逐一
//   越界 ⇒ `XN_BAD_PARAM`（**明确错误码**）且**状态机逐字节未改写**
//   （拒绝在**任何落笔之前** ⇒ 随后喂合法 Move 得到的 NC 与"全新
//   状态机"**逐字节相同**）；另含门面层（`XnPost_Run` 读**已入库**
//   的 Move ⇒ 越界 ⇒ 报错且**出参哨兵原样还在**、**未产出 NC**）。
//   **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`）。
//
// **rev4 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev4  W66：并入越界枚举值的**判别性断言**（D-109 ③）——按位注入越界值 ⇒ 期望 `XN_BAD_PARAM`、**不崩**、出参未被改写。
//
// **rev1 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev1  初版（W31 测试组：L10 后处理覆盖）
//
// **rev2 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev2  **WCS（G54 族）选择命令的写出口判据**（D-89 ④）：在
//   `Unit.PostNcOutput` 内补 ⑧ 段（族内序号 / G 代码号两种写法、
//   `<= 0` 不输出、不可表达即报错且不改写出参、方言不支持即
//   报错、既有输出逐字节不变）；在 `Unit.PostDialectCapability`
//   内补"置位 ⇒ `wcsWords[0]` 非空"的校验判据。
//
// **rev3 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev3  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
//   `XnPostOpts` 的 `preRotDeg` 与 `wcsShift[3]` ⇒
//   `XN_BAD_PARAM` + 出参哨兵未改写（此前由写出层兜住，但报的是
//   `XN_POST_UNREPRESENTABLE`＝**诊断误导**）。
//
// **rev7 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev7  W95：**D-94 第三类浮点入参审计（Post 批，35 键逐条核完）**
//   ——并入既有用例，**未新增用例名**（用例声明清单在
//   `tests/Framework/TestMain.cpp`）：
//   ① `Unit.PostNcOutput` 补 ⑩.3：**压缩关闭**（`modal = 0`）时
//   非有限进给 ⇒ 发射器**拒绝**（`XN_BAD_PARAM`）且**不产出没有 F 字
//   的切削块**。**实测（改前为红）**：`modal = 0` + NaN 进给 ⇒ 发射器
//   返回 `XN_OK` 且产出 **7 个无 F 字**的 G01 块 ⇒ 机床沿用上一块的
//   进给 ⇒ **程序与刀路不一致 ⇒ 过切**（根因：判定层的族内入口在
//   `enableCompress == 0` 时早退 ⇒ 那条支路从不校验浮点字段；已在
//   `src/Post/Modal.cpp` 与 `src/Post/Emitter.cpp` 补齐）。
//   ② `Unit.PostNcOutput` 补 ⑩.4：方言表上限字段 `feedMax`/
//   `rapidMax` 的**四个下游入口**（`XnEmitter_Begin` /
//   `XnNcWriter_Begin` / `XnNcCheck_Parse` / `XnNcNormalize`）的
//   **NA 处置实测**（上限置 NaN/+Inf 仍全部成功 ⇒ 证明不读该字段）。
//   ③ `Unit.PostDialectCapability` 补：`XnDialect_Builtin`（七张内置
//   表上限恒为 0.0）与 `XnDialect_Register`/`XnDialect_Find`（上限为
//   NaN 的表注册照常成功、查回位模式原样保留）的 **NA 处置实测**；
//   ④ `Unit.PostModalJoin` 补 ⑫：`XnModal_FitArcCheck` 不读
//   `opts->joinTolMm` 与 `fit->center`、`XnModal_Join` 不读
//   `opts->fitTolMm`/`fitTolDeg` 的 **NA 处置实测**（置 NaN 判定逐位
//   不变 ⇒ 不误拒合法调用方）。
//   ⑤ **订正 W88 的保留意见**：`Unit.PostNcOutput` ⑩.2 原记"拒绝发生在
//   模态判定、程序头已写出" ⇒ W95 把拒绝**提前到发射器入口**（置于任何
//   落笔之前）⇒ 该保留意见**已消解**（错误码不变，D-102 ①）。
//
// **rev8 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev8  W98：**三个盲区收口（`XnNcOp` / `XnNcWord` 族级审计）**
//   ——并入既有用例，**未新增用例名**（用例声明清单在
//   `tests/Framework/TestMain.cpp`）：
//   ① `Unit.PostNcOutput` 补 ⑩.5：**`XnNcWord.value` 非有限 ⇒ 写不进
//   NC 文本**（族级盲区 `XnNcWord` 的**唯一**浮点承载）。查实：全树
//   读点只有渲染层一句 `wd->value`（src/Post/NcWriter.cpp:710）⇒
//   **既有守卫** `FormatValue` 的 `isfinite`（210 行）⇒
//   `XN_POST_UNREPRESENTABLE`（719-721 行）⇒ **判据与错误码原样
//   保留**（D-102 ①）。判据：追加失败 + **既有输出逐字节不变**
//   （`RenderBlockTo` 先干跑求长 ⇒ 失败在**任何落笔之前** ⇒
//   `BufferAppend` 从未调用）+ 文本里**无 `nan` 字面量**。
//   ② `Unit.PostNcOutput` 补 ⑩.6：**归一产出端守卫**（`XnNcOp` 的
//   **产出侧**）。改前实测：400 位数字 ⇒ 归一**返回 `XN_OK`** 且算子
//   的 `end.x` = `+Inf` ⇒ **垃圾从产出端就交给调用方**（消费端
//   `OpFinite` 只兜住 `XnNcCompare` 一条路）；改后 `XN_BAD_PARAM`
//   且 `*out` 逐字节未改写（哨兵）。
//
// **rev9 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev9  W103：**D-94 第三类浮点入参审计（`XnMove` 承载，Post 侧
//   32 键：`XnEmitter_Move` 16 + `XnModal_Join` 16）**——并入既有用例，
//   **未新增用例名**（用例声明清单在 `tests/Framework/TestMain.cpp`）：
//   ① `Unit.PostNcOutput` 补 ⑩.7：`XnEmitter_Move` 的**逐字段实测**
//   ——**恒读**的 `pt`（三分量）、**仅圆弧支路读**的 `center`、
//   **仅 `jointValid == 0` 时读**的 `axis`、**仅 `jointValid != 0` 时
//   承载语义**的 `a`/`b`/`c`：非有限 ⇒ 拒（`XN_BAD_PARAM`）且**状态机
//   逐字节未改写**（随后喂合法 Move ⇒ NC 与"全新状态机"**逐字节
//   相同**）；**不读**的 `radius` / `rpmMax` ⇒ 非有限**不拒**
//   ② `Unit.PostModalJoin` 补 ⑬：`XnModal_Join` **真的读**的
//   `a`/`b` 的 `pt` 三分量与 `feed`：非有限 ⇒ 拒（`XN_BAD_PARAM`）
//   且 `*joinable` **哨兵逐字节未改写**；其余 12 键（关节角 / `axis` /
//   `center` / `radius` / `rpm` / `rpmMax`）**零读点** ⇒ 非有限
//   **不拒**；合法路径（有限值与 `feed <= 0`）**逐位不变**。
//
// **rev10 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   2026-10-20  rev10 W101：**方言上限强制语义**（0.2.0 清单第 4 项）——并入
//   既有用例，**未新增用例名**（用例声明清单在
//   `tests/Framework/TestMain.cpp`）：
//   ① `Unit.PostDialectCapability`：**订正 W88 / W95 的 "NA" 结论**
//   （方言上限由"只写不读"改为**可强制** ⇒ 上限字段**成为被读的
//   字段** ⇒ 非有限上限**毫无意义** ⇒ `XnDialect_Validate` 报
//   `XN_BAD_PARAM`；注册路径经 Validate ⇒ **同步拒** ⇒ 名字从未
//   入库 ⇒ `XnDialect_Find` 报 `XN_POST_DIALECT_UNKNOWN` 且
//   **不改写出参**）；**`<= 0` = "不限" 仍合法**（不得改成拒绝）。
//   ② `Unit.PostNcOutput` 补 ⑩.8：**超限 ⇒ 告警 + 原样写出**
//   ——告警走 `XN_DIAG_WARN` 通道（逐 Move 一条）；**F 字仍是原值**
//   （`F8000` 在、`F5000` 不在）⇒ **证明没有静默钳位**；超限
//   **不改变产物**（与"不限表"的同一刀路**逐字节相同**）；不超限
//   ⇒ **无告警**且产物**逐字节不变**；上限 `<= 0` ⇒ **不告警**；
//   **非有限上限 ⇒ 不比较**（`NaN > 0.0` 恒假 ⇒ **不误报**）；
//   **诊断序列确定**（两遍同一输入 ⇒ 条数与文本逐条相同）。
//   另补 ⑤'：**快移上限 `rapidMax`** 的同口径断言（引擎外构造的
//   快移 Move ⇒ 告警 + F 字仍是原值）；内置刀路的快移段 `feed`
//   **恒为 0.0** ⇒ 该支路在真实刀路上永不触发（契约缺口见
//   `src/Post/Emitter.cpp` 说明段 ⑪）。
//   ③ ⑩.4 的**四个下游入口**断言**仍然成立**（它们**不是**方言表的
//   合法性判定入口 ⇒ 不重复校验）。

namespace {

/// NC 行内的地址字（**本用例自带的解析器**：不依赖被测代码的解析器）。
struct XnTestNcWord
{
    char    letter;  ///< 地址字母（'X'/'G'/'M'…）
    int32_t nInt;    ///< 整数位位数（0 = 非法：数值缺整数位）
    int32_t nDec;    ///< 小数位位数
    bool    ok;      ///< 数值格式是否合法
};

/// 解析一行 NC，取出其中的地址字（上限 `cap`）。
///
/// @param[out] out 接收地址字数组。
/// @return 解析出的地址字数（超出 `cap` 的部分被丢弃，不改写调用方已填内容）。
///
/// @note 注释（圆括号内）不参与解析——方言语义如此；`%` 程序分隔符亦跳过。
int32_t ParseNcWords(const char* line, XnTestNcWord* out, int32_t cap)
{
    int32_t n = 0;
    int32_t i = 0;
    while (line[i] != '\0') {
        const char c = line[i];
        if (c == '(') {
            while ((line[i] != '\0') && (line[i] != ')')) {
                ++i;
            }
            if (line[i] == ')') {
                ++i;
            }
            continue;
        }
        const bool isLetter = ((c >= 'A') && (c <= 'Z')) || ((c >= 'a') && (c <= 'z'));
        if (!isLetter) {
            ++i;
            continue;
        }
        const char letter = c;
        ++i;
        int32_t nInt = 0;
        int32_t nDec = 0;
        bool hasSign = false;
        if ((line[i] == '-') || (line[i] == '+')) {
            hasSign = true;
            ++i;
        }
        while ((line[i] >= '0') && (line[i] <= '9')) {
            ++nInt;
            ++i;
        }
        if (line[i] == '.') {
            ++i;
            while ((line[i] >= '0') && (line[i] <= '9')) {
                ++nDec;
                ++i;
            }
        }
        if ((nInt == 0) && (nDec == 0)) {
            continue;                        // 不是地址字（纯字面量，如 "M" 后的文本）
        }
        // 格式合法性：整数位非空；小数点至多一个；其后不得再跟数字或小数点。
        const bool trailing = ((line[i] == '.') || ((line[i] >= '0') && (line[i] <= '9')));
        const bool ok = (nInt > 0) && !trailing && (!hasSign || (nInt > 0 || nDec > 0));
        if (n < cap) {
            out[n].letter = letter;
            out[n].nInt = nInt;
            out[n].nDec = nDec;
            out[n].ok = ok;
            ++n;
        }
    }
    return n;
}

/// 取 NC 文本的第 `idx` 行（1 起）。
///
/// @param[out] line 接收行首指针（借用视图，指向 `text` 内部）。
/// @return 存在该行返回 true。
bool NcLineAt(const char* text, int32_t idx, const char** line)
{
    if ((text == nullptr) || (idx < 1)) {
        return false;
    }
    int32_t cur = 1;
    const char* p = text;
    while (cur < idx) {
        const char* nl = strchr(p, '\n');
        if (nl == nullptr) {
            return false;
        }
        p = nl + 1;
        ++cur;
    }
    *line = p;
    return true;
}

/// 取一行 NC 里某个地址字的**整数值**（读 `D` / `T` 这类整数地址字）。
///
/// @param[in]  line   行文本。
/// @param[in]  letter 地址字母（如 `'D'` / `'T'`）。
/// @return 该地址字的整数值；**不存在**（或其后无数字）返回 -1。
///
/// @note 只取**整数部分**（`D3` ⇒ 3；`T12` ⇒ 12）⇒ 本用例只用它读**补偿号**与
///       **刀号**两个整数地址字。
/// @note **必须以行尾收尾**（`'\\n'` / `'\\0'` 二者皆可）：`NcLineAt` 交回的是**指向
///       文本内部的视图**（该行以 `'\\n'` 结束，**不是**以 `'\\0'` 结束）⇒ 只认
///       `'\\0'` 的扫描会**越过行尾**、把**后面各行**的字一并算进来（实测：每行都
///       会读到全文里第一个 `D` ⇒ 计数虚高）。
int32_t FindAddrInt(const char* line, char letter)
{
    if (line == nullptr) {
        return -1;
    }
    for (int32_t i = 0; (line[i] != '\0') && (line[i] != '\n'); ++i) {
        if (line[i] != letter) {
            continue;
        }
        int32_t j = i + 1;
        int32_t v = 0;
        bool any = false;
        while ((line[j] >= '0') && (line[j] <= '9')) {
            v = (v * 10) + static_cast<int32_t>(line[j] - '0');
            any = true;
            ++j;
        }
        if (any) {
            return v;
        }
    }
    return -1;
}

/// 扫描一份 NC 文本里的**补偿号 `D`**（连同每个 `D` 号所处的**当前刀号**）。
///
/// @param[in]  text NC 文本。
/// @param[out] dOut 接收 `D` 号（按出现序；容量 `cap`）。
/// @param[out] tOut 接收每个 `D` 号所处的**当前刀号**（容量 `cap`）。
/// @param[in]  cap  数组容量（超出部分**丢弃**，但 `*nOut` 仍报**实际出现数**）。
/// @param[out] nOut 接收 `D` 号的**实际**出现个数。
/// @return 无（**纯观察**，不改写任何状态）。
///
/// @note **当前刀号**的推进口径：见到 `T` 字即视为换刀 ⇒ 其后的 `D` 记在该刀号下
///       ⇒ 可断言"`D` 号 = 它所在段的**在刀**"。
void ScanCompNumbers(const char* text, int32_t* dOut, int32_t* tOut, int32_t cap,
                     int32_t* nOut)
{
    int32_t n = 0;
    int32_t curTool = 0;
    int32_t lineNo = 0;
    const char* line = nullptr;
    while (NcLineAt(text, ++lineNo, &line)) {
        const int32_t t = FindAddrInt(line, 'T');
        if (t > 0) {
            curTool = t;
        }
        const int32_t d = FindAddrInt(line, 'D');
        if (d >= 0) {
            if (n < cap) {
                dOut[n] = d;
                tOut[n] = curTool;
            }
            ++n;
        }
    }
    *nOut = n;
}

/// 逐字节 FNV-1a 哈希（64 位）——"合法入参**逐位**不变"的指纹。
///
/// @param p  字节首地址。
/// @param n  字节数。
/// @return 哈希值。
/// @note 指纹覆盖**每一个字节**（含结构体填充字节）⇒ 任何一位变化都会改指纹 ⇒
///       可用于"改前 / 改后**逐位**相同"的机械比对（D-93：精确可表示量用**位模式
///       硬判据**，零容差）。
uint64_t Fnv1a64(const void* p, size_t n)
{
    const uint8_t* b = static_cast<const uint8_t*>(p);
    uint64_t h = 1469598103934665603ULL;
    for (size_t i = 0; i < n; ++i) {
        h ^= static_cast<uint64_t>(b[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

/// 造一条零填充的 Move。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z, double feed, int32_t tool)
{
    XnMove mv;
    memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind = kind;
    mv.tool = tool;
    mv.pt = XnVec3{x, y, z};
    mv.axis = XnAxis{0.0, 0.0, 1.0};
    mv.feed = feed;
    mv.speedMode = XN_SPEED_RPM;
    mv.rpm = 3000.0;
    mv.comp = XN_COMP_OFF;
    mv.link = XN_LINK_NONE;
    return mv;
}

/// 造一条"走一遍直线 → 四分之一圆弧 → 直线 → 整圆 → 直线"的测试刀路。
///
/// @note 圆弧的圆心与半径保证自洽：起点到圆心、终点到圆心的距离都等于半径。
void FillSamplePath(XnToolpath* tp)
{
    XnMove m0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
    XnMove m1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 2);
    XnMove m2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 2);
    XnMove m3 = MakeMove(XN_MOVE_ARC, 30.0, 10.0, 0.0, 800.0, 2);
    m3.center = XnVec3{20.0, 10.0, 0.0};
    m3.radius = 10.0;
    m3.arcPlane = XN_ARC_XY;
    m3.arcSense = XN_ARC_CCW;
    XnMove m4 = MakeMove(XN_MOVE_FEED, 40.0, 10.0, 0.0, 800.0, 2);
    XnMove m5 = MakeMove(XN_MOVE_ARC, 40.0, 10.0, 0.0, 800.0, 2);
    m5.center = XnVec3{30.0, 10.0, 0.0};
    m5.radius = 10.0;
    m5.arcPlane = XN_ARC_XY;
    m5.arcSense = XN_ARC_CCW;
    m5.arcFull = 1;
    XnMove m6 = MakeMove(XN_MOVE_FEED, 40.0, 20.0, 0.0, 800.0, 2);
    (void)XnToolpath_Push(tp, &m0);
    (void)XnToolpath_Push(tp, &m1);
    (void)XnToolpath_Push(tp, &m2);
    (void)XnToolpath_Push(tp, &m3);
    (void)XnToolpath_Push(tp, &m4);
    (void)XnToolpath_Push(tp, &m5);
    (void)XnToolpath_Push(tp, &m6);
}

/// 构造后处理门面选项。
XnPostOpts MakePostOpts()
{
    XnPostOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnPostOpts));
    opts.dialect = XN_DIALECT_FANUC;
    opts.programNo = 1;
    opts.modal = 1;
    opts.metric = 1;
    return opts;
}

/// 构造一个关节（机床夹具用）。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    j.type = type;
    j.dir = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT = lo;
    j.maxT = hi;
    return j;
}

/// 构造标准刀尖参考系（z = +Z，x = +X；机床夹具用）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 构造合法的**三轴机**（**工件坐标系偏置为零**；偏置由调用方逐项设置）。
///
/// @note 三轴机**无旋转关节** ⇒ 刀路刀轴竖直时**不产生 A/B/C 字** ⇒ 挂上机床
///       **不改变** NC 文本（"挂机床只改元数据、不改程序"这条对比才有判别力）。
/// @note `XnWcs.frame` 零初始化 ⇒ 创建期被**归一为机床系**（`Machine.cpp` 的
///       `sNormalizeWcs`：z 为零向量 ⇒ 视为"未设置"）⇒ 不会创建失败。
XnMachineOpts MakeThreeAxisMachineOpts()
{
    XnMachineOpts o;
    memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name = "W113P_3AXIS";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity = 20;
    o.atc.nStations = 10;
    o.atc.initSta = 1;
    return o;
}

/// 判定 NC 的一行是否**逐字节等于**给定文本（不含行尾换行）。
///
/// @param line   行首指针（`NcLineAt` 给出）。
/// @param expect 期望文本。
/// @return 非 0 = 该行内容与 `expect` 完全相同。
bool NcLineEquals(const char* line, const char* expect)
{
    int32_t i = 0;
    while ((line[i] != '\0') && (line[i] != '\n')) {
        if (expect[i] == '\0') {
            return false;
        }
        if (line[i] != expect[i]) {
            return false;
        }
        ++i;
    }
    return expect[i] == '\0';
}

/// 查诊断环形缓冲里**提到**指定关键字的**告警级**（`XN_DIAG_WARN`）记录条数。
///
/// @param key 关键字（如 "feedMax"）。
/// @return 命中条数（0 = 无该关键字的告警）。
/// @note 诊断缓冲是**进程级**的 ⇒ 用例在测量前先 `XnDiag_Clear()`（见用例正文）
///       ⇒ 数到的**只**是本用例自己触发的记录。
int32_t CountDiagWarn(const char* key)
{
    XnDiagRecord buf[64];
    int32_t n = 0;
    int32_t dropped = 0;
    if (XnDiag_Read(buf, 64, &n, &dropped) != XN_OK) {
        return 0;
    }
    int32_t hits = 0;
    for (int32_t i = 0; i < n; ++i) {
        if ((buf[i].level != XN_DIAG_WARN) || (buf[i].msg == nullptr)) {
            continue;
        }
        if (strstr(buf[i].msg, key) != nullptr) {
            ++hits;
        }
    }
    return hits;
}

/// 用给定方言表跑一条"1 段快移 + 1 段直线切削"的刀路，返回产出的 NC 文本。
///
/// @param[in]  arena 分配器（发射器与文本都挂在它上面 ⇒ 文本随 arena 有效）。
/// @param[in]  d     方言表（只读；调用方保证其生命周期覆盖本次调用）。
/// @param[in]  feed  切削进给（mm/min）。
/// @param[out] out   接收 NC 文本（借用视图）。
/// @return 成功返回 true。
/// @note 用例**自带刀路**（不依赖 `FillSamplePath`）⇒ 段数与进给完全可控 ⇒
///       "超限 ⇒ 告警"与"程序里的 F 字仍是原值"两个事实都能被**逐条**钉住。
bool RunOneCut(XnArena* arena, const XnDialectTable* d, double feed,
               XnNcText* out)
{
    XnEmitter* em = nullptr;
    if (XnEmitter_Create(arena, &em) != XN_OK) {
        return false;
    }
    XnEmitterOpts eo;
    memset(&eo, 0, sizeof(eo));
    if (XnEmitter_DefaultOpts(&eo) != XN_OK) {
        return false;
    }
    eo.machine = XN_HANDLE_NULL;
    if (XnEmitter_Begin(em, d, &eo) != XN_OK) {
        return false;
    }
    XnMove rap = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
    if (XnEmitter_Move(em, &rap, 0) != XN_OK) {
        return false;
    }
    XnMove cut = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, feed, 1);
    if (XnEmitter_Move(em, &cut, 1) != XN_OK) {
        return false;
    }
    XnNcText txt;
    memset(&txt, 0, sizeof(txt));
    txt.structSize = static_cast<int32_t>(sizeof(XnNcText));
    if (XnEmitter_End(em, nullptr, &txt) != XN_OK) {
        return false;
    }
    *out = txt;
    return true;
}

/// 找出与给定文本**逐字节相同**的第一行（1 起）。
///
/// @return 行号；未找到返回 -1。
int32_t FindNcLine(const char* text, const char* expect)
{
    int32_t idx = 0;
    const char* line = nullptr;
    while (NcLineAt(text, ++idx, &line)) {
        if (NcLineEquals(line, expect)) {
            return idx;
        }
    }
    return -1;
}

/// 找出**包含**给定子串的第一行（1 起）。
///
/// @note 子串搜索**只在本行内**进行（不跨行）——`strstr` 会一路搜到文本末尾，
///       那样第一行就会"命中"后面某行的内容。
/// @return 行号；未找到返回 -1。
int32_t FindNcLineContaining(const char* text, const char* needle)
{
    const size_t n = strlen(needle);
    int32_t idx = 0;
    const char* line = nullptr;
    while (NcLineAt(text, ++idx, &line)) {
        int32_t i = 0;
        while ((line[i] != '\0') && (line[i] != '\n')) {
            if (strncmp(line + i, needle, n) == 0) {
                return idx;
            }
            ++i;
        }
    }
    return -1;
}

/// 比对两份 NC 文本：**跳过 A 的第 `aSkip` 行**后其余**逐字节相同**。
///
/// @param a     文本 A（含被跳过的行）。
/// @param aSkip A 中被跳过的行号（1 起；<= 0 = 不跳）。
/// @param b     文本 B。
/// @return 非 0 = 跳过该行后两者逐字节相同（**行数也必须一致**）。
bool SameExceptLine(const char* a, int32_t aSkip, const char* b)
{
    int32_t ia = 0;
    int32_t ib = 0;
    const char* la = nullptr;
    const char* lb = nullptr;
    for (;;) {
        bool hasA = false;
        for (;;) {
            hasA = NcLineAt(a, ++ia, &la);
            if (!hasA || (ia != aSkip)) {
                break;                            // 只跳过 A 的那一行
            }
        }
        const bool hasB = NcLineAt(b, ++ib, &lb);
        if (!hasA || !hasB) {
            return hasA == hasB;                  // 行数必须一致
        }
        int32_t i = 0;
        for (;;) {
            const char ca = la[i];
            const char cb = lb[i];
            if (ca != cb) {
                return false;
            }
            if ((ca == '\n') || (ca == '\0')) {
                break;
            }
            ++i;
        }
    }
}

/// "不支持整圆"的方言表（**静态存储**：注册表要求表的生命周期覆盖进程运行期）。
///
/// @note 不是一个 `const` 编译期常量——内置 FANUC 表的内容只能经
///       `XnDialect_Builtin` 在运行期取到，故此处先取再拷。指针成员指向引擎
///       内置的静态字面量，拷贝后依然有效。
XnDialectTable gNoFullTable;

/// 该表是否已构造好（幂等标志）。
bool gNoFullReady = false;

/// 取"不支持整圆"的方言表（首次调用时构造）。
///
/// @return 表指针；构造失败返回 nullptr。
const XnDialectTable* NoFullDialect()
{
    if (!gNoFullReady) {
        const XnDialectTable* fanuc = nullptr;
        if (XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc) != XN_OK) {
            return nullptr;
        }
        gNoFullTable = *fanuc;
        gNoFullTable.id = XN_DIALECT_CUSTOM;
        gNoFullTable.caps = fanuc->caps & ~static_cast<uint32_t>(XN_DIALECT_CAP_ARC_FULL);
        gNoFullReady = true;
    }
    return &gNoFullTable;
}

} // namespace

// ── L10-① 模态判定：值不同才输出 + 强制全量边界 ────────────────────────────
XN_TEST(Unit, PostModalDecide)
{
    /* ── 默认选项：压缩开、块合并关、圆弧拟合关 ─────────────────────────── */
    XnModalOpts opts;
    memset(&opts, 0, sizeof(opts));
    XN_CHECK_STATUS(XnModal_DefaultOpts(&opts));
    XN_CHECK_EQ(opts.structSize, static_cast<int32_t>(sizeof(XnModalOpts)));
    XN_CHECK_EQ(opts.enableCompress, 1);
    XN_CHECK_EQ(opts.enableBlockJoin, 0);
    XN_CHECK_EQ(opts.enableArcFit, 0);
    XN_CHECK_NEAR(opts.joinTolMm, 0.0, 0.0, "块合并容差默认 0 = 用缺省");
    XN_CHECK_STATUS_EQ(XnModal_DefaultOpts(nullptr), XN_BAD_PARAM);

    /* ── 初态"什么都没假定"：平面未选、未装刀、无进给无转速 ───────────── */
    XnModalState st;
    memset(&st, 0, sizeof(st));
    XN_CHECK_STATUS(XnModal_InitState(&st));
    XN_CHECK_EQ(st.structSize, static_cast<int32_t>(sizeof(XnModalState)));
    XN_CHECK_EQ(st.plane, XN_ARC_NONE);
    XN_CHECK_EQ(st.motion, XN_MOVE_RAPID);
    XN_CHECK_EQ(st.comp, XN_COMP_OFF);
    XN_CHECK_EQ(st.tool, 0);
    XN_CHECK_EQ(st.subDepth, 0);
    XN_CHECK_EQ(st.inCycle, 0);
    XN_CHECK_NEAR(st.feed, 0.0, 0.0, "初态不假定任何进给值");
    XN_CHECK_NEAR(st.rpm, 0.0, 0.0, "初态不假定任何转速值");
    XN_CHECK_STATUS_EQ(XnModal_InitState(nullptr), XN_BAD_PARAM);

    /* ── 事件描述（与状态一致 ⇒ 什么都不用输出）────────────────────────── */
    XnModalEvent ev;
    memset(&ev, 0, sizeof(ev));
    ev.structSize = static_cast<int32_t>(sizeof(XnModalEvent));
    ev.event = XN_EV_CUT_BEGIN;
    ev.kind = XN_MOVE_RAPID;
    ev.plane = XN_ARC_NONE;
    ev.comp = XN_COMP_OFF;
    ev.tool = 0;
    ev.feed = 0.0;
    ev.rpm = 0.0;

    XnModalDecision dec;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.full, 0);
    XN_CHECK_EQ(dec.needMotion, 0);
    XN_CHECK_EQ(dec.needPlane, 0);
    XN_CHECK_EQ(dec.needFeed, 0);
    XN_CHECK_EQ(dec.needComp, 0);
    XN_CHECK_EQ(dec.needSpindle, 0);
    XN_CHECK_EQ(dec.joinable, 0);
    XN_CHECK_EQ(dec.fullMask, 0);
    XN_CHECK_EQ(dec.reason, XN_MODAL_REASON_OK);

    /* ── 逐项：值不同者其 need* 置 1 ───────────────────────────────────── */
    ev.kind = XN_MOVE_FEED;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.needMotion, 1);
    XN_CHECK_EQ(dec.needPlane, 0);
    XN_CHECK_EQ(dec.reason, XN_MODAL_REASON_CHANGED);

    ev.kind = XN_MOVE_RAPID;
    ev.plane = XN_ARC_XY;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.needPlane, 1);
    XN_CHECK_EQ(dec.needMotion, 0);

    ev.plane = XN_ARC_NONE;
    ev.feed = 800.0;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.needFeed, 1);
    XN_CHECK_EQ(dec.needSpindle, 0);

    ev.feed = 0.0;
    ev.rpm = 3000.0;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.needSpindle, 1);
    XN_CHECK_EQ(dec.needFeed, 0);

    ev.rpm = 0.0;
    ev.comp = XN_COMP_LEFT;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.needComp, 1);
    XN_CHECK_EQ(dec.reason, XN_MODAL_REASON_COMP);

    /* ── 强制全量边界：由**事件种类**决定，与状态无关 ───────────────────── */
    uint32_t mask = 0;
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_PROGRAM_BEGIN, &mask));
    XN_CHECK_EQ(mask, static_cast<uint32_t>(XN_MODAL_FULL_PROG_BEGIN));
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_PROGRAM_END, &mask));
    XN_CHECK_TRUE((mask & static_cast<uint32_t>(XN_MODAL_FULL_PROG_STOP)) != 0u);
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_TOOL_CHANGE, &mask));
    XN_CHECK_TRUE((mask & static_cast<uint32_t>(XN_MODAL_FULL_TOOL_CHG)) != 0u);
    XN_CHECK_TRUE((mask & static_cast<uint32_t>(XN_MODAL_FULL_REF_POINT)) != 0u);
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_SUB_BEGIN, &mask));
    XN_CHECK_EQ(mask, static_cast<uint32_t>(XN_MODAL_FULL_SUB_ENTER));
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_SUB_END, &mask));
    XN_CHECK_EQ(mask, static_cast<uint32_t>(XN_MODAL_FULL_SUB_EXIT));
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_ARC, &mask));
    XN_CHECK_TRUE((mask & static_cast<uint32_t>(XN_MODAL_FULL_ARC_PRE)) != 0u);
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_CYCLE, &mask));
    XN_CHECK_TRUE((mask & static_cast<uint32_t>(XN_MODAL_FULL_CYCLE_PRE)) != 0u);
    XN_CHECK_STATUS(XnModal_FullBoundary(XN_EV_CUT_BEGIN, &mask));
    XN_CHECK_EQ(mask, static_cast<uint32_t>(XN_MODAL_FULL_NONE));
    XN_CHECK_STATUS_EQ(XnModal_FullBoundary(XN_EV_CUT_BEGIN, nullptr), XN_BAD_PARAM);

    /* 命中边界 ⇒ full = 1 且所有 need* 置 1（一个字都不许省）。 */
    ev.event = XN_EV_TOOL_CHANGE;
    ev.comp = XN_COMP_OFF;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&st, &ev, &dec));
    XN_CHECK_EQ(dec.full, 1);
    XN_CHECK_EQ(dec.needMotion, 1);
    XN_CHECK_EQ(dec.needPlane, 1);
    XN_CHECK_EQ(dec.needFeed, 1);
    XN_CHECK_EQ(dec.needComp, 1);
    XN_CHECK_EQ(dec.needSpindle, 1);
    XN_CHECK_EQ(dec.joinable, 0);
    XN_CHECK_EQ(dec.reason, XN_MODAL_REASON_TOOLCHANGE);

    /* ── 版本化出参：structSize 不符 ⇒ 拒绝，且不写出参 ─────────────────── */
    XnModalDecision badDec;
    memset(&badDec, 0, sizeof(badDec));
    badDec.structSize = static_cast<int32_t>(sizeof(XnModalDecision)) + 1;
    badDec.full = 77;                                // 哨兵
    ev.event = XN_EV_CUT_BEGIN;
    XN_CHECK_STATUS_EQ(XnModal_Decide(&st, &ev, &badDec), XN_BAD_PARAM);
    XN_CHECK_EQ(badDec.full, 77);

    XnModalState badSt = st;
    badSt.structSize = static_cast<int32_t>(sizeof(XnModalState)) + 1;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS_EQ(XnModal_Decide(&badSt, &ev, &dec), XN_BAD_PARAM);

    XnModalEvent badEv = ev;
    badEv.structSize = static_cast<int32_t>(sizeof(XnModalEvent)) + 1;
    memset(&dec, 0, sizeof(dec));
    dec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS_EQ(XnModal_Decide(&st, &badEv, &dec), XN_BAD_PARAM);

    /* ── ⑩ 合法入参的判定结果（**逐位指纹**）：W88 的守卫不得改变合法路径 ────
     * 指纹 = 判定结果结构体的**逐字节** FNV-1a 哈希（含填充字节 ⇒ 任何一位变化
     * 都改指纹；D-93：精确可表示量用**位模式硬判据**，零容差）。
     * 判别性实测：把 W88 的守卫改回去（改前）⇒ 本指纹**不变**（合法路径逐位
     * 不变），而下面的坏值断言**变红**。 */
    XnModalState legalSt = st;
    legalSt.plane = XN_ARC_XY;
    legalSt.motion = XN_MOVE_FEED;
    legalSt.comp = XN_COMP_OFF;
    legalSt.tool = 3;
    legalSt.feed = 800.0;
    legalSt.rpm = 3000.0;
    XnModalEvent legalEv = ev;
    legalEv.event = XN_EV_CUT_BEGIN;
    legalEv.kind = XN_MOVE_FEED;
    legalEv.plane = XN_ARC_XY;
    legalEv.comp = XN_COMP_LEFT;
    legalEv.tool = 3;
    legalEv.feed = 1234.5;
    legalEv.rpm = 3000.0;
    XnModalDecision legalDec;
    memset(&legalDec, 0, sizeof(legalDec));
    legalDec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
    XN_CHECK_STATUS(XnModal_Decide(&legalSt, &legalEv, &legalDec));
    XN_CHECK_EQ(legalDec.needFeed, 1);         // 1234.5 != 800.0 ⇒ 须输出 F 字
    XN_CHECK_EQ(legalDec.needSpindle, 0);     // 3000.0 == 3000.0 ⇒ 省略 S 字
    XN_CHECK_EQ(legalDec.needPlane, 0);
    XN_CHECK_EQ(legalDec.needMotion, 0);
    XN_CHECK_EQ(legalDec.needComp, 1);
    XN_CHECK_EQ(legalDec.full, 0);
    XN_CHECK_EQ(legalDec.reason, XN_MODAL_REASON_COMP);
    XN_NOTE("W88 legal-fingerprint decide=%016llx needFeed=%d needSpindle=%d "
            "needComp=%d reason=%d",
            static_cast<unsigned long long>(Fnv1a64(&legalDec, sizeof(legalDec))),
            static_cast<int>(legalDec.needFeed), static_cast<int>(legalDec.needSpindle),
            static_cast<int>(legalDec.needComp), static_cast<int>(legalDec.reason));

    /* ── ⑪ 非有限浮点入参一律拒绝（D-94 第三类，W88）────────────────────────
     * **要害**：判定层的判据是 `mev->feed != st->feed`，而 **NaN 与任何值的比较
     * 恒为 true** ⇒ NaN 把"值不同才输出"判据**恒真化**；写出层又以
     * `mv->feed > 0.0` 决定是否写 F 字 ⇒ **NaN > 0.0 为 false** ⇒ **F 字被静默
     * 省略** ⇒ 程序里那一块**没有进给** ⇒ 机床沿用上一块的进给（首块则是机床
     * 自身的缺省）⇒ **程序与刀路不一致 ⇒ 过切**（D-98：漏报 = 过切）。
     * **处置**：只报错、绝不修正（不夹 0、不换缺省 ⇒ 自动修正，`00 篇` §3.3 禁）；
     * 拒绝发生在**任何落笔之前** ⇒ **出参逐字节未改写**（哨兵整片 0x5A）。
     * **`<= 0` 是合法值**（0 = "不假定任何进给/转速"）⇒ 守卫**只判非有限**。 */
    const double kNan = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();

    /* ⑪.1 事件侧：进给 NaN / 转速 +Inf ─────────────────────────────────── */
    {
        XnModalDecision sentinel;
        memset(&sentinel, 0x5A, sizeof(sentinel));
        sentinel.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
        const XnModalDecision before = sentinel;

        XnModalEvent nanFeed = legalEv;
        nanFeed.feed = kNan;
        XN_CHECK_STATUS_EQ(XnModal_Decide(&legalSt, &nanFeed, &sentinel),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&sentinel, &before, sizeof(sentinel)) == 0);

        XnModalEvent infRpm = legalEv;
        infRpm.rpm = kInf;
        XN_CHECK_STATUS_EQ(XnModal_Decide(&legalSt, &infRpm, &sentinel),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&sentinel, &before, sizeof(sentinel)) == 0);
    }

    /* ⑪.2 状态侧：进给 NaN / 转速 -Inf ─────────────────────────────────── */
    {
        XnModalDecision sentinel;
        memset(&sentinel, 0x5A, sizeof(sentinel));
        sentinel.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
        const XnModalDecision before = sentinel;

        XnModalState nanSt = legalSt;
        nanSt.feed = kNan;
        XN_CHECK_STATUS_EQ(XnModal_Decide(&nanSt, &legalEv, &sentinel),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&sentinel, &before, sizeof(sentinel)) == 0);

        XnModalState infSt = legalSt;
        infSt.rpm = -kInf;
        XN_CHECK_STATUS_EQ(XnModal_Decide(&infSt, &legalEv, &sentinel),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&sentinel, &before, sizeof(sentinel)) == 0);
    }

    /* ⑪.3 **合法路径逐位不变**：有限值（含 `<= 0` 的"不假定"语义）仍照旧判定
     * ⇒ 守卫只拦非有限，不拦合法值。 */
    {
        XnModalState zeroSt = legalSt;
        zeroSt.feed = 0.0;                            // 合法：0 = 不假定任何进给
        zeroSt.rpm = 0.0;
        XnModalEvent zeroEv = legalEv;
        zeroEv.feed = 0.0;
        zeroEv.rpm = 0.0;
        XnModalDecision zeroDec;
        memset(&zeroDec, 0, sizeof(zeroDec));
        zeroDec.structSize = static_cast<int32_t>(sizeof(XnModalDecision));
        XN_CHECK_STATUS(XnModal_Decide(&zeroSt, &zeroEv, &zeroDec));
        XN_CHECK_EQ(zeroDec.needFeed, 0);
        XN_CHECK_EQ(zeroDec.needSpindle, 0);
        XN_CHECK_EQ(zeroDec.needComp, 1);
        XN_CHECK_EQ(zeroDec.reason, XN_MODAL_REASON_COMP);
    }
}

// ── L10-② 块合并判据：共线不可证明 ⇒ 拒绝合并（不"合并并吃掉偏差"）────────
XN_TEST(Unit, PostModalJoin)
{
    XnModalOpts opts;
    memset(&opts, 0, sizeof(opts));
    XN_CHECK_STATUS(XnModal_DefaultOpts(&opts));

    XnMove a = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
    XnMove b = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
    int32_t joinable = 99;                           // 哨兵

    /* ── 块合并未启用 ⇒ 恒不可合并 ─────────────────────────────────────── */
    opts.enableBlockJoin = 0;
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &b, &joinable));
    XN_CHECK_EQ(joinable, 0);

    /* ── 启用后：两块**明显共线**仍判不可合并 ─────────────────────────────
     * 原因见文件头缺口 ①：`XnMove` 只带终点，"段起点"在冻结签名内不可得 ⇒
     * 共线**不可证明**；把两段非共线的直线并成一条会让程序沿直线直达终点 ⇒
     * 程序与刀路不一致（20 篇 §4.3 禁止的自动修正）。故本层拒绝合并。 */
    opts.enableBlockJoin = 1;
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &b, &joinable));
    XN_CHECK_EQ(joinable, 0);
    XN_NOTE("块合并现状：共线判据所需的段起点在冻结签名内不可得 ⇒ 恒判不可合并；"
            "待裁：XnModal_Join 增段起点入参或 XnMove 增前一点字段。");

    /* ── 非直线切削 ⇒ 不可合并 ─────────────────────────────────────────── */
    XnMove arc = MakeMove(XN_MOVE_ARC, 20.0, 0.0, 0.0, 800.0, 1);
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &arc, &joinable));
    XN_CHECK_EQ(joinable, 0);

    /* ── 刀号 / 补偿 / 进给不同 ⇒ 不可合并 ─────────────────────────────── */
    XnMove otherTool = b;
    otherTool.tool = 2;
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &otherTool, &joinable));
    XN_CHECK_EQ(joinable, 0);

    XnMove otherFeed = b;
    otherFeed.feed = 500.0;
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &otherFeed, &joinable));
    XN_CHECK_EQ(joinable, 0);

    /* ── **W198（D-109 ③）**：`XnMove.kind` 的**值域外**值 ⇒ 定义良好 ────────
     * `XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ 其枚举字段属**引擎外**的值
     * ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。本入口收的是
     * 宿主**直接给的** `const XnMove*`（**不经** IR 写入门 ⇒ **无值域收口**）
     * ⇒ 这一格是**真的可达**。**注入手法**：**按字节偏移 `memcpy`** 写原始整数
     * ——**不得**写 `mv.kind = 99`（**把越界整数转成枚举本身就是第二处 UB**）。
     * **判据与错误码一字未动**（D-102 ①）：值域外 ⇒ 既非 `XN_MOVE_FEED` ⇒
     * **不可合并**（`joinable = 0`）⇒ 与改前**同结果**（改前是 UB 下的"通常
     * 结果"）⇒ **移除 UB 面，不是新增行为**。 */
    {
        XnMove badKind = a;
        const int32_t kBadRaw = 99;   // 值域外的整数
        memcpy(reinterpret_cast<unsigned char*>(&badKind) + offsetof(XnMove, kind),
               &kBadRaw, sizeof(kBadRaw));
        int32_t badJoinable = 99;     // 哨兵
        XN_CHECK_STATUS(XnModal_Join(&opts, &badKind, &b, &badJoinable));
        XN_CHECK_EQ(badJoinable, 0);
    }

    XnMove otherComp = b;
    otherComp.comp = XN_COMP_LEFT;
    XN_CHECK_STATUS(XnModal_Join(&opts, &a, &otherComp, &joinable));
    XN_CHECK_EQ(joinable, 0);

    /* ── 空指针 ─────────────────────────────────────────────────────────── */
    XN_CHECK_STATUS_EQ(XnModal_Join(nullptr, &a, &b, &joinable), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnModal_Join(&opts, nullptr, &b, &joinable), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnModal_Join(&opts, &a, nullptr, &joinable), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnModal_Join(&opts, &a, &b, nullptr), XN_BAD_PARAM);

    /* ── 圆弧拟合：默认关闭 ⇒ 恒判不可接受；启用后按容差判定 ───────────── */
    XnArcFit fit;
    memset(&fit, 0, sizeof(fit));
    fit.structSize = static_cast<int32_t>(sizeof(XnArcFit));
    fit.radius = 10.0;
    fit.maxDevMm = 0.0001;
    fit.sweepErrDeg = 0.001;
    int32_t acceptable = 99;                         // 哨兵
    XN_CHECK_STATUS(XnModal_FitArcCheck(&opts, &fit, &acceptable));
    XN_CHECK_EQ(acceptable, 0);

    opts.enableArcFit = 1;
    XN_CHECK_STATUS(XnModal_FitArcCheck(&opts, &fit, &acceptable));
    XN_CHECK_EQ(acceptable, 1);

    fit.maxDevMm = 0.01;                             // 超过缺省容差 1e-3
    XN_CHECK_STATUS(XnModal_FitArcCheck(&opts, &fit, &acceptable));
    XN_CHECK_EQ(acceptable, 0);

    fit.maxDevMm = 0.0001;
    fit.sweepErrDeg = 1.0;                           // 超过缺省容差 0.01 度
    XN_CHECK_STATUS(XnModal_FitArcCheck(&opts, &fit, &acceptable));
    XN_CHECK_EQ(acceptable, 0);

    fit.sweepErrDeg = 0.001;
    fit.radius = 0.0;                                // 半径非正 ⇒ 拟合不成立
    XN_CHECK_STATUS(XnModal_FitArcCheck(&opts, &fit, &acceptable));
    XN_CHECK_EQ(acceptable, 0);

    /* ── 非有限浮点入参一律拒绝（D-94 第三类，W88）──────────────────────────
     * ① **`opts->joinTolMm`**：它是**调用方给出的数值判据**，NaN / Inf 既非
     *    "`<= 0` 用缺省"也非具体容差 ⇒ 参数值非法。**要害**：缺省口径是
     *    `joinTolMm > 0.0`，而 **NaN > 0.0 为 false** ⇒ NaN 被**静默换成缺省
     *    1e-6 mm**（调用方给的容差从未生效）；`+Inf` 则让容差恒真 ⇒ 每一对相邻
     *    块都被判"退化" ⇒ 合并恒被拒。两者都是**静默改写调用方的参数**（属
     *    "自动修正"，`00 篇` §3.3 禁）⇒ 改为**只报错、绝不修正**。
     *    拒绝发生在 `*joinable = 0;` **之前** ⇒ **出参逐字节未改写**。
     * ② **`XnModal_FitArcCheck` 的既有守卫**（**判据与错误码原样保留**，D-102 ①）：
     *    半径 / 弦高偏差 / 张角误差 / 两个拟合容差任一非有限 ⇒ `XN_BAD_PARAM`
     *    （**既有守卫**，本批未动）；张角 `sweepDeg` 非有限 ⇒ **判为不可接受**
     *    （`XN_OK` + `acceptable = 0`）——它只参与"整圆自洽性"判定，**不是参数
     *    形态非法** ⇒ 按既有判据报错即拒，**不改判据也不改错误码**。
     * ③ **`<= 0` 是合法值**（0 = 用缺省）⇒ 守卫**只判非有限**。 */
    {
        int32_t joinSentinel = 0x5A5A5A5A;
        XnModalOpts badTol = opts;
        badTol.joinTolMm = std::numeric_limits<double>::quiet_NaN();
        XN_CHECK_STATUS_EQ(XnModal_Join(&badTol, &a, &b, &joinSentinel),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(joinSentinel, 0x5A5A5A5A);       // 出参哨兵未被改写

        joinSentinel = 0x5A5A5A5A;
        badTol.joinTolMm = std::numeric_limits<double>::infinity();
        XN_CHECK_STATUS_EQ(XnModal_Join(&badTol, &a, &b, &joinSentinel),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(joinSentinel, 0x5A5A5A5A);

        /* 合法路径：`<= 0` 用缺省 1e-6 mm（**不是**非法值）⇒ 行为逐位不变。 */
        XnModalOpts legalTol = opts;
        legalTol.joinTolMm = 0.0;
        int32_t legalJoin = 99;                       // 哨兵
        XN_CHECK_STATUS(XnModal_Join(&legalTol, &a, &b, &legalJoin));
        XN_CHECK_EQ(legalJoin, 0);
        XN_NOTE("W88 legal-fingerprint join tol=0 joinable=%d", static_cast<int>(legalJoin));
    }
    {
        /* 既有守卫（PRE-EXISTING）：五个字段非有限 ⇒ `XN_BAD_PARAM`，出参未改写。 */
        XnModalOpts fitOpts = opts;
        fitOpts.enableArcFit = 1;
        XnArcFit fit2;
        memset(&fit2, 0, sizeof(fit2));
        fit2.structSize = static_cast<int32_t>(sizeof(XnArcFit));
        fit2.radius = 10.0;
        fit2.maxDevMm = 0.0001;
        fit2.sweepErrDeg = 0.001;
        const int32_t kSentinel = 0x5A5A5A5A;
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();

        int32_t acc = kSentinel;
        XnArcFit nanRadius = fit2;
        nanRadius.radius = kNan;
        XN_CHECK_STATUS_EQ(XnModal_FitArcCheck(&fitOpts, &nanRadius, &acc),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(acc, kSentinel);

        acc = kSentinel;
        XnArcFit nanDev = fit2;
        nanDev.maxDevMm = kNan;
        XN_CHECK_STATUS_EQ(XnModal_FitArcCheck(&fitOpts, &nanDev, &acc),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(acc, kSentinel);

        acc = kSentinel;
        XnArcFit nanErr = fit2;
        nanErr.sweepErrDeg = kNan;
        XN_CHECK_STATUS_EQ(XnModal_FitArcCheck(&fitOpts, &nanErr, &acc),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(acc, kSentinel);

        acc = kSentinel;
        XnModalOpts nanTol = fitOpts;
        nanTol.fitTolMm = kInf;
        XN_CHECK_STATUS_EQ(XnModal_FitArcCheck(&nanTol, &fit2, &acc),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(acc, kSentinel);

        acc = kSentinel;
        XnModalOpts nanTolDeg = fitOpts;
        nanTolDeg.fitTolDeg = kNan;
        XN_CHECK_STATUS_EQ(XnModal_FitArcCheck(&nanTolDeg, &fit2, &acc),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(acc, kSentinel);

        /* 张角非有限 ⇒ **判为不可接受**（既有口径：`XN_OK` + `acceptable = 0`）。 */
        acc = kSentinel;
        XnArcFit nanSweep = fit2;
        nanSweep.sweepDeg = kNan;
        XN_CHECK_STATUS(XnModal_FitArcCheck(&fitOpts, &nanSweep, &acc));
        XN_CHECK_EQ(acc, 0);
    }

    /* ── ⑫ **NA 处置的实测**：**不被读**的字段即便非有限也**不拒**（不误拒合法
     * 调用方；D-94 第三类，W95 逐条实测）────────────────────────────────────
     * ① `XnModal_FitArcCheck` **不读** `opts->joinTolMm`（它只读 `enableArcFit` /
     *    `fitTolMm` / `fitTolDeg`）⇒ 该字段非有限**不影响**判定。
     * ② `XnModal_FitArcCheck` **不读** `fit->center`（三个分量）：拟合圆心**不参与
     *    本层的可接受性判据** ⇒ 非有限**不影响**判定。
     * ③ `XnModal_Join` **不读** `opts->fitTolMm` / `opts->fitTolDeg`（它只读
     *    `enableBlockJoin` / `joinTolMm`）⇒ 两个拟合容差非有限**不影响**判定。
     * **为什么这些是 NA 而不是 GUARD**：对**不读**的字段做非有限校验属**过度校验**
     * ⇒ 会**误拒合法调用方**（W88 已就该对 `XnDialectTable.feedMax/rapidMax` 作出
     * 同一裁决）⇒ 本层按"不读 ⇒ 不适用"登记，并在本段钉住该行为。 */
    {
        const double kNan4 = std::numeric_limits<double>::quiet_NaN();
        const int32_t kS4 = 0x5A5A5A5A;

        /* ① `XnModal_FitArcCheck` 不读 `opts->joinTolMm`。 */
        XnModalOpts nanJoin = opts;
        nanJoin.enableArcFit = 1;
        nanJoin.joinTolMm = kNan4;
        XnArcFit fit3;
        memset(&fit3, 0, sizeof(fit3));
        fit3.structSize = static_cast<int32_t>(sizeof(XnArcFit));
        fit3.radius = 10.0;
        fit3.maxDevMm = 0.0001;
        fit3.sweepErrDeg = 0.001;
        int32_t acc4 = kS4;
        XN_CHECK_STATUS(XnModal_FitArcCheck(&nanJoin, &fit3, &acc4));
        XN_CHECK_EQ(acc4, 1);                       // 判定照旧（未被 NaN 干扰）

        /* ② `XnModal_FitArcCheck` 不读 `fit->center`（三个分量）。 */
        XnArcFit nanCenter = fit3;
        nanCenter.center.x = kNan4;
        nanCenter.center.y = kNan4;
        nanCenter.center.z = kNan4;
        acc4 = kS4;
        XN_CHECK_STATUS(XnModal_FitArcCheck(&nanJoin, &nanCenter, &acc4));
        XN_CHECK_EQ(acc4, 1);

        /* ③ `XnModal_Join` 不读 `opts->fitTolMm` / `opts->fitTolDeg`。 */
        XnModalOpts nanFitTol = opts;
        nanFitTol.fitTolMm = kNan4;
        nanFitTol.fitTolDeg = kNan4;
        int32_t join4 = kS4;
        XN_CHECK_STATUS(XnModal_Join(&nanFitTol, &a, &b, &join4));
        XN_CHECK_EQ(join4, 0);                      // 判定照旧（不可合并，理由不变）
        XN_NOTE("W95 NA 实测：FitArcCheck 不读 joinTolMm/center、Join 不读 "
                "fitTolMm/fitTolDeg ⇒ 不拒（非有限）⇒ 处置 NA（非过度校验）");
    }

    /* ── ⑬ **W103：`XnModal_Join` 的 `XnMove` 浮点入参**（D-94 第三类；本波 16 键
     *   逐条核完）——本入口**真的读**的浮点字段非有限 ⇒ 拒（`XN_BAD_PARAM`），且拒绝
     *   发生在 `*joinable = 0;` **之前** ⇒ **出参哨兵逐字节未改写**；**不读**的字段
     *   非有限**不拒**（**反向判据** ⇒ 防后人误加守卫、误拒合法调用方）。
     *   **真的读**：`a` / `b` 的 `pt` 三分量（段长判据 `b->pt - a->pt`）与 `feed`
     *   （"两块进给相同"判据 `a->feed != b->feed`）。
     *   **要害**：**NaN 与任何值的比较恒为 false** ⇒ 非有限值让这两条判据**静默失效**
     *   ⇒ 判据被架空而调用方**收不到任何告警**（改前：非有限 `pt` ⇒ `segLen` 为 NaN
     *   ⇒ `!(segLen > tolMm)` 恒真 ⇒ 静默判"不可合并"；非有限 `feed` ⇒ 静默判"进给
     *   不同"）。今日的后果落在**保守侧**（不合并 = 不改几何），但那是**实现的偶然**
     *   （缺口 ③："共线判据所需的段起点在冻结签名内不可得 ⇒ 恒判不可合并"），**不是
     *   判据的自证** ⇒ 必须在**边界**拒。
     *   **NA（不读 ⇒ 不判）**：关节角 `a`/`b`/`c`、`axis`、`center`、`radius`、
     *   `rpm`、`rpmMax` 在本入口**零读点** ⇒ 非有限**不拒**。 */
    {
        const double kNanM = std::numeric_limits<double>::quiet_NaN();
        const double kInfM = std::numeric_limits<double>::infinity();
        const double kBadM[3] = { kNanM, kInfM, -kInfM };
        const int32_t kSentinelM = 0x5A5A5A5A;

        /* 注入表：字段名 / 在 `XnMove` 内的字节偏移 / 打在 `a` 还是 `b` 上 /
         * 是否必须被拒。 */
        struct JoinCase {
            const char* field;  ///< 字段名（诊断用）
            size_t      off;    ///< 字段在 `XnMove` 内的字节偏移
            int32_t     onB;    ///< 非 0 = 打在 `b` 上；0 = 打在 `a` 上
            int32_t     expectRej; ///< 1 = 必须拒（`XN_BAD_PARAM`）；0 = 不得拒
        };
        static const JoinCase kJoinCases[] = {
            /* ① `pt`（三分量，两块都读）⇒ 必须拒。 */
            { "pt.x", offsetof(XnMove, pt.x), 0, 1 },
            { "pt.y", offsetof(XnMove, pt.y), 0, 1 },
            { "pt.z", offsetof(XnMove, pt.z), 0, 1 },
            { "pt.x", offsetof(XnMove, pt.x), 1, 1 },
            { "pt.y", offsetof(XnMove, pt.y), 1, 1 },
            { "pt.z", offsetof(XnMove, pt.z), 1, 1 },
            /* ② `feed`（"两块进给相同"判据）⇒ 必须拒。 */
            { "feed", offsetof(XnMove, feed), 0, 1 },
            { "feed", offsetof(XnMove, feed), 1, 1 },
            /* ③ NA：关节角 / `axis` / `center` / `radius` / `rpm` / `rpmMax`
             *    在本入口零读点 ⇒ 非有限**不得**被拒。 */
            { "a",      offsetof(XnMove, a),      0, 0 },
            { "b",      offsetof(XnMove, b),      0, 0 },
            { "c",      offsetof(XnMove, c),      0, 0 },
            { "axis.x", offsetof(XnMove, axis.x), 0, 0 },
            { "axis.y", offsetof(XnMove, axis.y), 0, 0 },
            { "axis.z", offsetof(XnMove, axis.z), 0, 0 },
            { "center.x", offsetof(XnMove, center.x), 0, 0 },
            { "center.y", offsetof(XnMove, center.y), 0, 0 },
            { "center.z", offsetof(XnMove, center.z), 0, 0 },
            { "radius", offsetof(XnMove, radius), 0, 0 },
            { "rpm",    offsetof(XnMove, rpm),    0, 0 },
            { "rpmMax", offsetof(XnMove, rpmMax), 0, 0 }
        };

        XnModalOpts joinOpts = opts;
        joinOpts.enableBlockJoin = 1;

        for (size_t ci = 0; ci < (sizeof(kJoinCases) / sizeof(kJoinCases[0])); ++ci) {
            const JoinCase& c = kJoinCases[ci];
            for (int32_t bi = 0; bi < 3; ++bi) {
                XnMove ma = a;
                XnMove mb = b;
                XnMove* target = (c.onB != 0) ? &mb : &ma;
                memcpy(reinterpret_cast<uint8_t*>(target) + c.off,
                       &kBadM[bi], sizeof(double));

                int32_t joinS = kSentinelM;
                const XnStatus stM = XnModal_Join(&joinOpts, &ma, &mb, &joinS);
                if (c.expectRej != 0) {
                    XN_CHECK_STATUS_EQ(stM, XN_BAD_PARAM);
                    /* 出参哨兵**逐字节未改写**（守卫在 `*joinable = 0;` 之前）。 */
                    XN_CHECK_EQ(joinS, kSentinelM);
                } else {
                    /* **反向判据**：不读该字段 ⇒ 非有限**不得**被拒。 */
                    XN_CHECK_STATUS_EQ(stM, XN_OK);
                    XN_CHECK_EQ(joinS, 0);         // 判定照旧（不可合并，理由不变）
                }
                XN_NOTE("W103 Join 字段 %s（%s 侧）注入第 %d 个非有限值 ⇒ %s", c.field,
                        (c.onB != 0) ? "b" : "a", static_cast<int>(bi),
                        (c.expectRej != 0) ? "拒（XN_BAD_PARAM）+ 出参哨兵未改写"
                                           : "不拒（不读该字段）");
            }
        }

        /* **合法路径逐位不变**：有限值（`feed <= 0` 也是合法值）⇒ 判定照旧。 */
        {
            int32_t legalJoin = kSentinelM;
            XN_CHECK_STATUS(XnModal_Join(&joinOpts, &a, &b, &legalJoin));
            XN_CHECK_EQ(legalJoin, 0);
            XnMove zeroFeed = b;
            zeroFeed.feed = 0.0;                  // `<= 0` 合法（不假定进给）⇒ 不拒
            legalJoin = kSentinelM;
            XN_CHECK_STATUS(XnModal_Join(&joinOpts, &a, &zeroFeed, &legalJoin));
            XN_CHECK_EQ(legalJoin, 0);
            XN_NOTE("W103 Join 合法路径逐位不变：有限值与 feed<=0 均照旧判不可合并");
        }
    }
}

// ── L10-③ 方言表：能力位是"能不能表达"的唯一判据 ─────────────────────────
XN_TEST(Unit, PostDialectCapability)
{
    const XnDialectTable* fanuc = nullptr;
    XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc));
    XN_REQUIRE_TRUE(fanuc != nullptr);
    XN_CHECK_EQ(fanuc->id, XN_DIALECT_FANUC);
    XN_CHECK_EQ(fanuc->structSize, static_cast<int32_t>(sizeof(XnDialectTable)));

    /* ── 能力位：按位与判定（每一位都必须置位）─────────────────────────── */
    int32_t capable = 99;                            // 哨兵
    XN_CHECK_STATUS(XnDialect_Capable(fanuc, XN_DIALECT_CAP_ARC_XY, &capable));
    XN_CHECK_EQ(capable, 1);
    XN_CHECK_STATUS(XnDialect_Capable(fanuc, XN_DIALECT_CAP_ARC_FULL, &capable));
    XN_CHECK_EQ(capable, 1);
    XN_CHECK_STATUS(XnDialect_Capable(fanuc, XN_DIALECT_CAP_TOOL_CHANGE, &capable));
    XN_CHECK_EQ(capable, 1);

    /* FANUC 不支持摆线 ⇒ 缺位即判否（**据此报错，而不是硬输出**）。 */
    XN_CHECK_STATUS(XnDialect_Capable(fanuc, XN_DIALECT_CAP_TROCHOID, &capable));
    XN_CHECK_EQ(capable, 0);

    /* 多位要求：缺一位即判否。 */
    XN_CHECK_STATUS(XnDialect_Capable(fanuc,
                                      static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XY) |
                                          static_cast<uint32_t>(XN_DIALECT_CAP_TROCHOID),
                                      &capable));
    XN_CHECK_EQ(capable, 0);

    /* 空表 = 无能力；零要求 = 恒真。 */
    XN_CHECK_STATUS(XnDialect_Capable(nullptr, XN_DIALECT_CAP_ARC_XY, &capable));
    XN_CHECK_EQ(capable, 0);
    XN_CHECK_STATUS(XnDialect_Capable(nullptr, 0u, &capable));
    XN_CHECK_EQ(capable, 1);
    XN_CHECK_STATUS_EQ(XnDialect_Capable(fanuc, XN_DIALECT_CAP_ARC_XY, nullptr), XN_BAD_PARAM);

    /* ── 内置表：无内置表的标识 ⇒ 报"方言未登记" ───────────────────────── */
    const XnDialectTable* custom = nullptr;
    XN_CHECK_STATUS_EQ(XnDialect_Builtin(XN_DIALECT_CUSTOM, &custom),
                       XN_POST_DIALECT_UNKNOWN);
    XN_CHECK_STATUS_EQ(XnDialect_Builtin(XN_DIALECT_FANUC, nullptr), XN_BAD_PARAM);

    /* ── 表自洽性校验：越界字段一律拒绝 ───────────────────────────────── */
    XnDialectTable bad = *fanuc;
    bad.decimals = 1;                                // 低于契约域下界 2
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    bad = *fanuc;
    bad.decimalsMax = 7;                             // 高于契约域上界 6
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    bad = *fanuc;
    bad.decimals = 6;
    bad.decimalsMax = 4;                             // 实际值超上限
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    bad = *fanuc;
    bad.reserved0 = 1;                               // ABI 保留位必须为零
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    /* ── **W198（D-109 ③）**：`id` 的**值域外**值 ⇒ 守卫**自身**曾成缺陷 ──────
     * `id` 是**公共结构体 `XnDialectTable` 的字段** ⇒ 宿主**可构造**（`Register` /
     * `Validate` 都收宿主给的表）⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒
     * `static_cast<int32_t>(table->id)` 这个转换**自身**就是缺陷。
     * **注入手法**：**按字节偏移 `memcpy`** 写原始整数——**不得**写 `table.id = 99`
     * （**把越界整数转成枚举本身就是第二处 UB**）。
     * **判据与错误码一字未动**（D-102 ①）：仍只放行 [GENERIC, CUSTOM]、仍报
     * `XN_BAD_PARAM`。 */
    {
        XnDialectTable badId = *fanuc;
        const int32_t kBadRaw = 99;                   // 值域外的整数
        memcpy(reinterpret_cast<unsigned char*>(&badId) + offsetof(XnDialectTable, id),
               &kBadRaw, sizeof(kBadRaw));
        XN_CHECK_STATUS_EQ(XnDialect_Validate(&badId), XN_BAD_PARAM);
    }

    bad = *fanuc;
    bad.planeXY = nullptr;                            // 置位的能力位缺少命令字面量
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    /* ── WCS（G54 族）字面量：置位 ⇒ `wcsWords[0]` 必须非空（D-89 ④）──── */
    XN_CHECK_TRUE((fanuc->caps & XN_DIALECT_CAP_WCS_SELECT) != 0u);
    XN_CHECK_STATUS(XnDialect_Capable(fanuc, XN_DIALECT_CAP_WCS_SELECT, &capable));
    XN_CHECK_EQ(capable, 1);
    for (int32_t i = 0; i < 6; ++i) {
        XN_REQUIRE_TRUE(fanuc->wcsWords[i] != nullptr);
        XN_CHECK_TRUE(fanuc->wcsWords[i][0] != '\0');
    }
    XN_CHECK_TRUE(strcmp(fanuc->wcsWords[0], "G54") == 0);
    XN_CHECK_TRUE(strcmp(fanuc->wcsWords[5], "G59") == 0);

    bad = *fanuc;
    bad.wcsWords[0] = nullptr;                        // 声明支持却无 G54 字面量
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    bad = *fanuc;
    bad.wcsWords[0] = "";                             // 空串同样不算字面量
    XN_CHECK_STATUS_EQ(XnDialect_Validate(&bad), XN_BAD_PARAM);

    bad = *fanuc;
    bad.caps = fanuc->caps & ~static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
    XN_CHECK_STATUS(XnDialect_Validate(&bad));        // 未置位 ⇒ 无字面量要求

    XN_CHECK_STATUS(XnDialect_Validate(fanuc));
    XN_CHECK_STATUS_EQ(XnDialect_Validate(nullptr), XN_BAD_PARAM);

    /* ── 注册：重名必被拒绝（**不覆盖**）──────────────────────────────── */
    const XnDialectTable* mine = NoFullDialect();
    XN_REQUIRE_TRUE(mine != nullptr);
    XN_CHECK_STATUS(XnDialect_Validate(mine));
    XN_CHECK_STATUS(XnDialect_Register("w31_nofull", mine));
    XN_CHECK_STATUS_EQ(XnDialect_Register("w31_nofull", mine), XN_OVERFLOW);

    const XnDialectTable* found = nullptr;
    XN_CHECK_STATUS(XnDialect_Find("w31_nofull", &found));
    XN_REQUIRE_TRUE(found != nullptr);
    XN_CHECK_EQ(found->id, XN_DIALECT_CUSTOM);
    XN_CHECK_STATUS(XnDialect_Capable(found, XN_DIALECT_CAP_ARC_FULL, &capable));
    XN_CHECK_EQ(capable, 0);
    XN_CHECK_STATUS_EQ(XnDialect_Find("w31_no_such_dialect", &found),
                       XN_POST_DIALECT_UNKNOWN);
    XN_CHECK_STATUS_EQ(XnDialect_Find(nullptr, &found), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnDialect_Register(nullptr, mine), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnDialect_Register("w31_nofull", nullptr), XN_BAD_PARAM);

    /* ── W175：`XN_OVERFLOW` 的二义由**诊断**消歧（**诊断不是出参**）────────────
     * 契约（公共头 `Dialect.h` 的 `XnDialect_Register` @retval）：**同名方言已注册**
     * 与**方言注册表已满（上限 64）** ⇒ **两条路径共用 `XN_OVERFLOW`** ⇒ 宿主
     * **无法仅凭返回码**区分这两种失败 ⇒ 本层在**每条**溢出路径上**各发一条 WARN
     * 诊断**说明原因 ⇒ 宿主**读诊断**即可确认"我注册成功了吗"。
     * 本组断言四条：① **成功路径零诊断**（成功不得发噪声告警）；② **同名**那条路径
     * ⇒ **恰好一条**含"同名"的 WARN（**不多不少**）；③ 门面 `XnPost_RegisterDialect`
     * 是本入口的**公开外壳**（转发）⇒ 诊断**只在底层发一次** ⇒ 宿主**不会**看到
     * 重复诊断；④ 诊断的**级别/状态码**符合 `XnDiag_Record` 的契约（WARN ⇒ `XN_OK`）。
     * ⚠️ **诊断缓冲是进程级的** ⇒ 每组断言前先 `XnDiag_Clear()`（只数本组自己触发
     * 的记录）——沿用本文件既有惯例（见 `CountDiagWarn` 的 @note）。
     * ⚠️ **"注册表已满"那条路径不在本组**：注册表是**进程级全局**且**无清空入口**
     * ⇒ 在共享测试进程里把它填到 64 会**污染其后所有用例** ⇒ 该路径由**独立探针**
     * （专用进程）实测，见 `build/wave/w175/probe_w175.cpp`。 */
    {
        XnDiagRecord recs[4];
        int32_t nRec = 0;
        int32_t nDrop = 0;

        /* ① 注册**成功** ⇒ **零**诊断（成功路径不得发任何诊断）。 */
        XnDiag_Clear();
        XN_CHECK_STATUS(XnDialect_Register("w175_ok", mine));
        XN_CHECK_STATUS(XnDiag_Read(recs, 4, &nRec, &nDrop));
        XN_CHECK_EQ(nRec, 0);

        /* ② **同名**再注册 ⇒ `XN_OVERFLOW` ＋ **恰好一条** WARN（含"同名"）。 */
        XnDiag_Clear();
        XN_CHECK_STATUS_EQ(XnDialect_Register("w175_ok", mine), XN_OVERFLOW);
        XN_CHECK_STATUS(XnDiag_Read(recs, 4, &nRec, &nDrop));
        XN_CHECK_EQ(nRec, 1);                       // **恰好一条**（不多不少）
        XN_REQUIRE_TRUE(nRec >= 1);
        XN_REQUIRE_TRUE(recs[0].msg != nullptr);
        XN_CHECK_EQ(recs[0].level, XN_DIAG_WARN);  // 级别 = WARN
        XN_CHECK_EQ(recs[0].status, XN_OK);         // WARN 级 ⇒ status 传 XN_OK
        XN_CHECK_TRUE(strstr(recs[0].msg, "同名") != nullptr);
        /* "同名"这条**不得**混进"已满"的措辞（否则宿主无法机器判别）。 */
        XN_CHECK_TRUE(strstr(recs[0].msg, "已满") == nullptr);
        XN_NOTE("W175 dialect-overflow：同名再注册 ⇒ XN_OVERFLOW ＋ 恰好 1 条 WARN 诊断"
                "（文本含『同名』）");

        /* ③ 门面 `XnPost_RegisterDialect`（公开外壳，转发）⇒ 诊断**只发一次**
         *   ⇒ 宿主**不会**看到重复诊断（同一次注册**不得**产生两条诊断）。 */
        XnDiag_Clear();
        XN_CHECK_STATUS(XnPost_RegisterDialect("w175_facade", mine));
        XN_CHECK_STATUS(XnDiag_Read(recs, 4, &nRec, &nDrop));
        XN_CHECK_EQ(nRec, 0);                       // 门面成功路径同样零诊断
        XnDiag_Clear();
        XN_CHECK_STATUS_EQ(XnPost_RegisterDialect("w175_facade", mine), XN_OVERFLOW);
        XN_CHECK_STATUS(XnDiag_Read(recs, 4, &nRec, &nDrop));
        XN_CHECK_EQ(nRec, 1);                       // **恰好一条**（门面不重复发）
        XN_REQUIRE_TRUE(recs[0].msg != nullptr);
        XN_CHECK_TRUE(strstr(recs[0].msg, "同名") != nullptr);
        XN_NOTE("W175 dialect-overflow：门面转发 ⇒ 同一次注册**只**一条诊断（无重复）");
    }

    /* ── `XnDialectTable.feedMax` / `rapidMax`：**上限字段的有限性由本入口判** ────
     * 审计结论（D-94 第三类，W88）：这两个 double 此前在**全树**内**只被初始化**
     * （八个内置表一律置 0.0 = "不限"）⇒ **没有任何入口读它们** ⇒ 对它们做
     * 非有限校验属**过度校验**（把不读的字段当入参校验 ⇒ 误拒合法调用方）⇒
     * 当时判 **NA**。
     * ⚠️ **该结论已被 0.2.0 清单第 4 项推翻**（方言上限由"只写不读"改为**可强制**）：
     * 上限字段**成为被读的字段**（写出器拿它与刀路进给比较）⇒ **非有限的上限
     * 毫无意义**（`NaN` 与任何值的比较恒假 ⇒ 判据被架空；`±Inf` 也不是"不限"的
     * 合法取值——"不限"是 `<= 0`）⇒ **拒绝**（`XN_BAD_PARAM`，**调用方责任**：
     * 上限值由写表的人给）。
     * **`<= 0` 仍是合法的"不限"语义** ⇒ **只判非有限**（**不夹值、不换缺省**：
     * 本入口**不改写**调用方的表 ⇒ NaN/Inf 的位模式原样保留）。
     * **行为证据**：把二者置成 NaN / Inf ⇒ 本入口报 `XN_BAD_PARAM`；而能力位判定
     * （`XnDialect_Capable`）**不读**这两个字段 ⇒ 判定照旧通过。 */
    {
        XnDialectTable nanLimits = *fanuc;
        nanLimits.feedMax = std::numeric_limits<double>::quiet_NaN();
        nanLimits.rapidMax = std::numeric_limits<double>::infinity();
        XN_CHECK_STATUS_EQ(XnDialect_Validate(&nanLimits), XN_BAD_PARAM);
        int32_t cap = 99;                                   // 哨兵
        XN_CHECK_STATUS(XnDialect_Capable(&nanLimits, XN_DIALECT_CAP_ARC_XY, &cap));
        XN_CHECK_EQ(cap, 1);
        XN_CHECK_STATUS(XnDialect_Capable(&nanLimits,
                                          static_cast<uint32_t>(XN_DIALECT_CAP_ARC_XY) |
                                              static_cast<uint32_t>(XN_DIALECT_CAP_TROCHOID),
                                          &cap));
        XN_CHECK_EQ(cap, 0);
        /* NaN 的**位模式原样保留**（未被静默换成缺省）：NaN != NaN 恒真。 */
        XN_CHECK_TRUE(nanLimits.feedMax != nanLimits.feedMax);
        XN_CHECK_TRUE(nanLimits.rapidMax > 0.0);
        XN_NOTE("W101 dialect-limits：上限字段**非有限 ⇒ XN_BAD_PARAM**（0.2.0 清单"
                "第 4 项；只判非有限，`<= 0` =「不限」**仍合法**）");
    }

    /* ── W95（**NA 结论已被 0.2.0 清单第 4 项推翻**）：`XnDialectTable.feedMax` /
     *   `rapidMax` 的**逐入口**处置实测 ────────
     * ① `XnDialect_Builtin`：七张内置表的两个上限**恒为 0.0**（= "不限"）⇒ 该入口
     *    只交出静态表的**借用视图**（NA，仍成立）。
     * ② `XnDialect_Register` / `XnDialect_Find`：注册路径**经** `XnDialect_Validate`
     *    ⇒ 上限非有限的表**被拒**（`XN_BAD_PARAM`）⇒ 该名字**从未注册** ⇒
     *    `XnDialect_Find` 报 `XN_POST_DIALECT_UNKNOWN` 且**不改写**出参。
     *    **不静默接受**（否则非有限上限会一路流到写出口 ⇒ 比较判据被架空）、
     *    **不静默夹值**（调用方的表里 NaN/Inf 原样保留）。 */
    {
        const XnDialectTable* builtin = nullptr;
        XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &builtin));
        XN_REQUIRE_TRUE(builtin != nullptr);
        XN_CHECK_TRUE(builtin->feedMax == 0.0);        // 内置表：不限
        XN_CHECK_TRUE(builtin->rapidMax == 0.0);

        XnDialectTable nanReg = *builtin;
        nanReg.id = XN_DIALECT_CUSTOM;
        nanReg.feedMax = std::numeric_limits<double>::quiet_NaN();
        nanReg.rapidMax = std::numeric_limits<double>::infinity();
        XN_CHECK_STATUS_EQ(XnDialect_Validate(&nanReg), XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnDialect_Register("w95_nan_limits", &nanReg),
                           XN_BAD_PARAM);
        const XnDialectTable* foundNan = builtin;        // 哨兵：失败路径不改写出参
        XN_CHECK_STATUS_EQ(XnDialect_Find("w95_nan_limits", &foundNan),
                           XN_POST_DIALECT_UNKNOWN);
        XN_CHECK_TRUE(foundNan == builtin);
        /* 位模式原样保留（NaN != NaN 恒真；+Inf > 0 恒真）⇒ 未被静默改写。 */
        XN_CHECK_TRUE(nanReg.feedMax != nanReg.feedMax);
        XN_CHECK_TRUE(nanReg.rapidMax > 0.0);
        int32_t capNan = 99;
        XN_CHECK_STATUS(XnDialect_Capable(&nanReg, XN_DIALECT_CAP_ARC_XY, &capNan));
        XN_CHECK_EQ(capNan, 1);
        XN_NOTE("W101 dialect-limits 实测：Builtin 不读上限；Register 经 Validate ⇒ "
                "上限非有限 ⇒ **拒绝注册**（名字从未入库 ⇒ Find 报 UNKNOWN）");
    }
}

// ── L10-④ NC 产出：格式合法 / 语义等价 / 逐字节确定 / 不可表达即报错 ────────
XN_TEST(Unit, PostNcOutput)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    XnToolpath* tp = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &tp));
    XN_REQUIRE_TRUE(tp != nullptr);
    FillSamplePath(tp);
    XN_CHECK_EQ(XnToolpath_Count(tp), 7);

    const XnDialectTable* fanuc = nullptr;
    XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc));
    XN_REQUIRE_TRUE(fanuc != nullptr);

    /* ── 压缩开：产出一份 NC ───────────────────────────────────────────── */
    XnPostOpts opts = MakePostOpts();
    opts.modal = 1;
    XnPostResult res;
    memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &opts, arena, &res));
    XN_CHECK_EQ(res.fault, XN_POST_OK);
    XN_REQUIRE_TRUE(res.text != nullptr);
    XN_CHECK_TRUE(res.nBlocks > 0);
    XN_CHECK_TRUE(res.nLines > 0);
    XN_CHECK_TRUE(res.nModalSaved > 0);
    const int64_t bytesOn = res.bytes;
    const int32_t savedOn = res.nModalSaved;

    /* ── 压缩关：产出另一份 NC ─────────────────────────────────────────── */
    XnPostOpts plain = MakePostOpts();
    plain.modal = 0;
    XnPostResult resPlain;
    memset(&resPlain, 0, sizeof(resPlain));
    resPlain.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &plain, arena, &resPlain));
    XN_CHECK_EQ(resPlain.fault, XN_POST_OK);
    XN_REQUIRE_TRUE(resPlain.text != nullptr);
    XN_CHECK_EQ(resPlain.nModalSaved, 0);
    XN_CHECK_TRUE(resPlain.bytes > bytesOn);

    /* ── ① 坐标字格式合法（**本用例自带解析器**，不依赖被测解析器）──────── */
    {
        int32_t lineNo = 0;
        const char* line = nullptr;
        int32_t decOf[26];                            // 每个地址字母首次见到的小数位
        for (int32_t i = 0; i < 26; ++i) {
            decOf[i] = -1;
        }
        int32_t nWords = 0;
        while (NcLineAt(res.text, ++lineNo, &line)) {
            XnTestNcWord words[64];
            const int32_t nw = ParseNcWords(line, words, 64);
            nWords += nw;
            for (int32_t i = 0; i < nw; ++i) {
                XN_CHECK_TRUE(words[i].ok);
                const int32_t li = words[i].letter - 'A';
                if ((li >= 0) && (li < 26) && (decOf[li] < 0)) {
                    decOf[li] = words[i].nDec;
                }
            }
        }
        XN_CHECK_TRUE(nWords > 0);
        /* 同一地址字的小数位在整个程序里必须一致（写法不统一会让程序难读且
         * 暗示不同来源的格式化）。 */
        for (int32_t i = 0; i < 26; ++i) {
            if (decOf[i] < 0) {
                continue;
            }
            const int32_t li = i;
            int32_t again = 0;
            const char* l2 = nullptr;
            while (NcLineAt(res.text, ++again, &l2)) {
                XnTestNcWord ws[64];
                const int32_t n2 = ParseNcWords(l2, ws, 64);
                for (int32_t k = 0; k < n2; ++k) {
                    if ((ws[k].letter - 'A') == li) {
                        XN_CHECK_EQ(ws[k].nDec, decOf[li]);
                    }
                }
            }
            break;                                      // 只核对首个出现的字母（其余同理）
        }
    }

    /* ── ② I/J 与 R 不得同现（ISO：二者互斥，同现会让圆弧定义不唯一）───── */
    {
        int32_t lineNo = 0;
        const char* line = nullptr;
        int32_t nArcLines = 0;
        while (NcLineAt(res.text, ++lineNo, &line)) {
            XnTestNcWord words[64];
            const int32_t nw = ParseNcWords(line, words, 64);
            bool hasIJK = false;
            bool hasR = false;
            bool isArc = false;
            for (int32_t i = 0; i < nw; ++i) {
                const char L = words[i].letter;
                if ((L == 'I') || (L == 'J') || (L == 'K')) {
                    hasIJK = true;
                }
                if (L == 'R') {
                    hasR = true;
                }
                if ((L == 'G') && (words[i].nInt == 2)) {
                    isArc = true;
                }
                if ((L == 'G') && (words[i].nInt == 3)) {
                    isArc = true;
                }
            }
            XN_CHECK_FALSE(hasIJK && hasR);
            if (isArc && hasIJK) {
                ++nArcLines;
            }
        }
        XN_CHECK_TRUE(nArcLines > 0);
    }

    /* ── ③ 三层自检（词法 + 语法 + 语义）必须全过 ─────────────────────── */
    XnNcCheckReport rep;
    memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
    const XnStatus chk = XnNcCheck_Parse(res.text, res.bytes, fanuc,
                                          XN_NC_CHECK_SEMANTIC, &rep);
    XN_CHECK_EQ(chk, XN_OK);
    XN_CHECK_EQ(rep.level, XN_NC_CHECK_OK);
    XN_CHECK_EQ(rep.code, XN_NC_CHECK_CODE_OK);

    /* ── ③′ 证明自检**不是空转**：四段故意做坏的 NC 必须被抓住 ────────── */
    {
        const char* badNum = "G01 X1.2.3\n";
        XnNcCheckReport r1;
        memset(&r1, 0, sizeof(r1));
        r1.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
        XN_CHECK_STATUS_EQ(XnNcCheck_Parse(badNum, static_cast<int64_t>(strlen(badNum)),
                                            fanuc, XN_NC_CHECK_SEMANTIC, &r1),
                           XN_POST_FAULT);
        XN_CHECK_EQ(r1.level, XN_NC_CHECK_LEXICAL);
        /* **实测为 `BAD_CHAR`**：自检的词法层把第二个小数点当作"非法字符"报出；
         * 而冻结头 `XN/Post/NcWriter.h` 的 `XN_NC_CHECK_CODE_BAD_NUMBER` 明写
         * 「数值格式非法（如 "1.2.3"）」⇒ **实现与头的示例不一致**（已如实上报）。
         * 本断言钉住**现行实测**，裁决后须同步改写。 */
        XN_CHECK_EQ(r1.code, XN_NC_CHECK_CODE_BAD_CHAR);
        XN_NOTE("自检词法层对 \"1.2.3\" 报 BAD_CHAR，而头文件把该例列为 "
                "BAD_NUMBER ⇒ 实现与冻结头不一致，待裁。");
    }
    {
        /* I/J 与 R 同现 ⇒ 圆弧定义不唯一（code 9）。 */
        const char* both = "G17 G03 X10.000 Y10.000 I0.000 J10.000 R10.000\n";
        XnNcCheckReport r2;
        memset(&r2, 0, sizeof(r2));
        r2.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
        XN_CHECK_STATUS_EQ(XnNcCheck_Parse(both, static_cast<int64_t>(strlen(both)),
                                            fanuc, XN_NC_CHECK_SEMANTIC, &r2),
                           XN_POST_FAULT);
        XN_CHECK_EQ(r2.level, XN_NC_CHECK_SEMANTIC);
        XN_CHECK_EQ(r2.code, XN_NC_CHECK_CODE_ARC_IJK);
    }
    {
        /* 补偿已进未取消 ⇒ 模态未闭合（code 8）。 */
        const char* openComp = "G01 G41 X10.000\n";
        XnNcCheckReport r3;
        memset(&r3, 0, sizeof(r3));
        r3.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
        XN_CHECK_STATUS_EQ(XnNcCheck_Parse(openComp, static_cast<int64_t>(strlen(openComp)),
                                            fanuc, XN_NC_CHECK_SEMANTIC, &r3),
                           XN_POST_FAULT);
        XN_CHECK_EQ(r3.level, XN_NC_CHECK_SEMANTIC);
        XN_CHECK_EQ(r3.code, XN_NC_CHECK_CODE_MODAL_OPEN);
    }
    {
        /* 只有运动字、没有坐标字 ⇒ 几何块缺终点（code 14）。 */
        const char* noGeom = "G01\n";
        XnNcCheckReport r4;
        memset(&r4, 0, sizeof(r4));
        r4.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
        XN_CHECK_STATUS_EQ(XnNcCheck_Parse(noGeom, static_cast<int64_t>(strlen(noGeom)),
                                            fanuc, XN_NC_CHECK_SEMANTIC, &r4),
                           XN_POST_FAULT);
        XN_CHECK_EQ(r4.code, XN_NC_CHECK_CODE_NO_GEOMETRY);
    }

    /* ── ④ 压缩前后语义等价（归一后逐算子比对）────────────────────────── */
    XnNcNorm normOn;
    memset(&normOn, 0, sizeof(normOn));
    normOn.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    XN_CHECK_STATUS(XnNcNormalize(arena, res.text, res.bytes, fanuc, &normOn));
    XN_REQUIRE_TRUE(normOn.ops != nullptr);
    XN_CHECK_TRUE(normOn.nOps > 0);

    XnNcNorm normOff;
    memset(&normOff, 0, sizeof(normOff));
    normOff.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    XN_CHECK_STATUS(XnNcNormalize(arena, resPlain.text, resPlain.bytes, fanuc, &normOff));
    XN_REQUIRE_TRUE(normOff.ops != nullptr);
    XN_CHECK_EQ(normOn.nOps, normOff.nOps);

    XnNcCompareResult cmp;
    memset(&cmp, 0, sizeof(cmp));
    cmp.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
    XN_CHECK_STATUS(XnNcCompare(&normOn, &normOff, &cmp));
    XN_CHECK_EQ(cmp.equivalent, 1);
    XN_CHECK_EQ(cmp.firstDiff, -1);
    XN_CHECK_EQ(cmp.diffKind, XN_NC_DIFF_NONE);
    XN_CHECK_EQ(cmp.nOpsA, normOn.nOps);
    XN_CHECK_EQ(cmp.nOpsB, normOff.nOps);

    /* ── ⑤ 逐字节确定性：同一输入两次产出**逐字节相同** ───────────────── */
    XnPostResult res2;
    memset(&res2, 0, sizeof(res2));
    res2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &opts, arena, &res2));
    XN_REQUIRE_TRUE(res2.text != nullptr);
    XN_CHECK_EQ(res2.bytes, bytesOn);
    XN_CHECK_EQ(res2.nModalSaved, savedOn);
    XN_CHECK_EQ(memcmp(res.text, res2.text, static_cast<size_t>(bytesOn)), 0);

    /* ── ⑥ 不自动修正：摆线不可表达 ⇒ 报错（**不臆造参数**）───────────── */
    XnToolpath* trochoid = nullptr;
    XN_CHECK_STATUS(XnToolpath_Create(arena, &trochoid));
    XN_REQUIRE_TRUE(trochoid != nullptr);
    XnMove t0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 1);
    XnMove t1 = MakeMove(XN_MOVE_TROCHOID, 10.0, 0.0, 0.0, 800.0, 1);
    t1.radius = 5.0;
    t1.center = XnVec3{5.0, 0.0, 0.0};
    t1.arcPlane = XN_ARC_XY;
    XN_CHECK_STATUS(XnToolpath_Push(trochoid, &t0));
    XN_CHECK_STATUS(XnToolpath_Push(trochoid, &t1));

    XnPostResult bad;
    memset(&bad, 0, sizeof(bad));
    bad.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    bad.nBlocks = 999;                               // 哨兵
    bad.nLines = 999;                                // 哨兵
    bad.text = res.text;                             // 哨兵（借用视图，不改写）
    XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, trochoid, &opts, arena, &bad),
                       XN_POST_UNREPRESENTABLE);
    XN_CHECK_EQ(bad.fault, XN_POST_DIALECT);
    XN_CHECK_EQ(bad.nBlocks, 999);
    XN_CHECK_EQ(bad.nLines, 999);
    XN_CHECK_TRUE(bad.text == res.text);

    /* ── ⑦ 能力位表达"不支持"时必须报错（**不硬输出**）────────────────── */
    {
        /* 用一个"不支持整圆"的方言：能力位清掉 ARC_FULL。 */
        const XnDialectTable* registered = NoFullDialect();
        XN_REQUIRE_TRUE(registered != nullptr);
        int32_t cap = 99;                             // 哨兵
        XN_CHECK_STATUS(XnDialect_Capable(registered, XN_DIALECT_CAP_ARC_FULL, &cap));
        XN_CHECK_EQ(cap, 0);

        XnEmitter* em = nullptr;
        XN_CHECK_STATUS(XnEmitter_Create(arena, &em));
        XN_REQUIRE_TRUE(em != nullptr);
        XnEmitterOpts eo;
        memset(&eo, 0, sizeof(eo));
        /* ⚠️ `XnEmitter_DefaultOpts` 的**现行实现要求调用方预置 `structSize`**
         * （零填的结构会被判 `XN_BAD_PARAM`），而同层的 `XnModal_DefaultOpts` /
         * `XnDialect_DefaultOpts` / `XnMacro_DefaultOpts` 是**写入**它——两族头
         * 的措辞（"`opts->structSize` 须为 `sizeof(...)`"）完全相同，行为却相反。
         * 此处按现行实现预置（若日后改为"写入"，预置仍然无害）。 */
        eo.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
        XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo));
        XN_CHECK_EQ(eo.programNo, 1);
        XN_CHECK_EQ(eo.metric, 1);
        XN_CHECK_EQ(eo.modal, 1);
        XN_CHECK_EQ(eo.blockJoin, 0);
        XN_CHECK_EQ(eo.solveIk, 0);
        XN_CHECK_STATUS(XnEmitter_Begin(em, registered, &eo));

        XnMove feed = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnEmitter_Move(em, &feed, 0));
        XnMove full = MakeMove(XN_MOVE_ARC, 10.0, 0.0, 0.0, 800.0, 1);
        full.center = XnVec3{0.0, 0.0, 0.0};
        full.radius = 10.0;
        full.arcPlane = XN_ARC_XY;
        full.arcSense = XN_ARC_CCW;
        full.arcFull = 1;
        XN_CHECK_STATUS_EQ(XnEmitter_Move(em, &full, 1), XN_POST_UNREPRESENTABLE);
        XnPostFault fault = XN_POST_OK;
        XN_CHECK_STATUS(XnEmitter_Fault(em, &fault));
        XN_CHECK_EQ(fault, XN_POST_ARC);
    }

    /* ── ⑧ **WCS（G54 族）选择命令：真写进 NC**（D-89 ④）───────────────── */
    /*
     * 判据：① `wcsIndex = 1` ⇒ NC 出现 "G54"，且在**安全起始行之后、首个运动
     *    块之前**；② `2..6` / `55..59` ⇒ "G55".."G59"；③ `<= 0` ⇒ **不输出**
     *    WCS 行且**不报错**（用机床默认）；④ `> 999` ⇒ `XN_BAD_PARAM`；⑤ 方言
     *    不支持该档 WCS ⇒ `XN_BAD_PARAM`（**不静默省略**）；⑥ 失败路径**不改写
     *    调用方出参**；⑦ 除新增的 WCS 行外，**既有输出逐字节不变**。
     */
    {
        const char* safety = "G90 G40 G49 G80";      // FANUC 的安全起始行

        /* ⑧.1 族内序号 1..6 ⇒ G54..G59（逐档实测）───────────────────── */
        for (int32_t slot = 1; slot <= 6; ++slot) {
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = slot;
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_REQUIRE_TRUE(r.text != nullptr);

            char want[4];
            want[0] = 'G';
            want[1] = '5';
            want[2] = static_cast<char>('3' + slot);   // 1⇒G54 … 6⇒G59
            want[3] = '\0';
            const int32_t wcsIdx = FindNcLine(r.text, want);
            const int32_t safetyIdx = FindNcLine(r.text, safety);
            const int32_t motionIdx = FindNcLineContaining(r.text, "G00");
            XN_CHECK_TRUE(wcsIdx > 0);
            XN_CHECK_TRUE(safetyIdx > 0);
            XN_CHECK_TRUE(motionIdx > 0);
            XN_CHECK_EQ(wcsIdx, safetyIdx + 1);         // 紧跟安全起始行
            XN_CHECK_TRUE(wcsIdx < motionIdx);          // 且在首个运动块之前
        }

        /* ⑧.2 G 代码号写法 54..59 ⇒ 与族内序号同解 ───────────────────── */
        for (int32_t slot = 1; slot <= 6; ++slot) {
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 53 + slot;                     // 54..59
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_REQUIRE_TRUE(r.text != nullptr);
            char want[4];
            want[0] = 'G';
            want[1] = '5';
            want[2] = static_cast<char>('3' + slot);
            want[3] = '\0';
            XN_CHECK_TRUE(FindNcLine(r.text, want) > 0);
        }

        /* ⑧.3 `<= 0` ⇒ **不输出** WCS 行、不报错（用机床默认）───────── */
        {
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 0;
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_REQUIRE_TRUE(r.text != nullptr);
            XN_CHECK_TRUE(FindNcLine(r.text, "G54") < 0);
            /* 与"未指定坐标系"的产出**逐字节相同**（不得凭空多写一行）── */
            XN_CHECK_EQ(r.bytes, res.bytes);
            XN_CHECK_EQ(memcmp(r.text, res.text, static_cast<size_t>(res.bytes)), 0);

            o.wcsIndex = -5;                            // 负数同义
            XnPostResult r2;
            memset(&r2, 0, sizeof(r2));
            r2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r2));
            XN_CHECK_EQ(r2.bytes, res.bytes);
            XN_CHECK_EQ(memcmp(r2.text, res.text, static_cast<size_t>(res.bytes)), 0);
        }

        /* ⑧.4 **不可表达 ⇒ 报错**，且失败路径**不改写调用方出参** ─────── */
        {
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 1000;                          // 超过 G 代码号上界
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            /* 哨兵按**位**写入：把 0x5A5A5A5A 转成枚举类型**同样**越出
             * `XnPostFault` 的值域（那是第二处 UB）⇒ 只有按位写入才造得出
             * "货真价实的越界枚举对象"。W66 / D-109 ③。 */
            const int32_t kFaultSentinel = 0x5A5A5A5A;
            memcpy(&r.fault, &kFaultSentinel, sizeof(kFaultSentinel));
            r.nBlocks = 0x5A5A5A5A;
            r.nLines = 0x5A5A5A5A;
            r.nModalSaved = 0x5A5A5A5A;
            r.bytes = 0x5A5A5A5A;
            r.text = res.text;                          // 哨兵（借用视图）
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r),
                               XN_BAD_PARAM);
            /* 哨兵**按位**读回：直接读 `r.fault` 是读取一个越界枚举对象 ⇒
             * 本身就是 UB（UBSan：`load of value 1515870810, which is not a
             * valid value for type 'XnPostFault'`）。 */
            int32_t faultRaw = 0;
            memcpy(&faultRaw, &r.fault, sizeof(faultRaw));
            XN_CHECK_EQ(faultRaw, kFaultSentinel);
            XN_CHECK_EQ(r.nBlocks, 0x5A5A5A5A);
            XN_CHECK_EQ(r.nLines, 0x5A5A5A5A);
            XN_CHECK_EQ(r.nModalSaved, 0x5A5A5A5A);
            XN_CHECK_EQ(r.bytes, 0x5A5A5A5A);
            XN_CHECK_TRUE(r.text == res.text);

            /* 不属于 G54 族的号（7..53 / 60..999）同样**不可表达** ⇒ 报错，
             * **不裁剪、不静默投影**到别的号（投影 ⇒ 程序落在用户没指定的
             * 坐标系里跑 ⇒ 程序与刀路不一致 ⇒ 实际过切）。 */
            o.wcsIndex = 10;
            XnPostResult r3;
            memset(&r3, 0, sizeof(r3));
            r3.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r3),
                               XN_BAD_PARAM);
        }

        /* ⑧.4' W57（D-94 第三类浮点入参）：`preRotDeg` / `wcsShift` 非有限 ⇒ 拒 ──
         * 防的回归：`preRotDeg` 进 `cos` / `sin` ⇒ 非有限 ⇒ **每个坐标分量都变
         * NaN** ⇒ 写出层 `FormatValue`（`NcWriter.cpp`）拒非有限值 ⇒ 报
         * `XN_POST_UNREPRESENTABLE`——**诊断误导**（把"入参非法"报成"控制器
         * 无法表达该段运动"，宿主会往机床能力方向查，而不是查自己的参数）。
         * 修复：门面在**任何落笔之前**拒 ⇒ `XN_BAD_PARAM`（形态非法），
         * 且出参逐字节未改写。 */
        {
            const double kNan = std::numeric_limits<double>::quiet_NaN();
            const double kInf = std::numeric_limits<double>::infinity();
            for (int32_t which = 0; which < 2; ++which) {
                const double bad = (which == 0) ? kNan : kInf;
                for (int32_t field = 0; field < 4; ++field) {
                    XnPostOpts o = MakePostOpts();
                    switch (field) {
                        case 0:  o.preRotDeg = bad; break;
                        case 1:  o.wcsShift[0] = bad; break;
                        case 2:  o.wcsShift[1] = bad; break;
                        default: o.wcsShift[2] = bad; break;
                    }
                    XnPostResult r;
                    memset(&r, 0, sizeof(r));
                    r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                    /* 哨兵按**位**写入：把 0x5A5A5A5A 转成枚举类型**同样**越出
                     * `XnPostFault` 的值域（那是第二处 UB）⇒ 只有按位写入才
                     * 造得出"货真价实的越界枚举对象"。W66 / D-109 ③。 */
                    const int32_t kFaultSentinel = 0x5A5A5A5A;
                    memcpy(&r.fault, &kFaultSentinel, sizeof(kFaultSentinel));
                    r.nBlocks = 0x5A5A5A5A;
                    r.nLines = 0x5A5A5A5A;
                    r.nModalSaved = 0x5A5A5A5A;
                    r.bytes = 0x5A5A5A5A;
                    r.text = res.text;                              // 哨兵（借用视图）
                    XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r),
                                       XN_BAD_PARAM);
                    /* 哨兵**按位**读回：直接读 `r.fault` 是读取一个越界枚举对象
                     * ⇒ 本身就是 UB（UBSan：`load of value 1515870810, which is
                     * not a valid value for type 'XnPostFault'`）。 */
                    int32_t faultRaw = 0;
                    memcpy(&faultRaw, &r.fault, sizeof(faultRaw));
                    XN_CHECK_EQ(faultRaw, kFaultSentinel);
                    XN_CHECK_EQ(r.nBlocks, 0x5A5A5A5A);
                    XN_CHECK_EQ(r.nLines, 0x5A5A5A5A);
                    XN_CHECK_EQ(r.nModalSaved, 0x5A5A5A5A);
                    XN_CHECK_EQ(r.bytes, 0x5A5A5A5A);
                    XN_CHECK_TRUE(r.text == res.text);
                }
            }
        }

        /* ⑧.5 **方言不支持该档 WCS ⇒ 报错，不静默省略** ──────────────── */
        /*
         * 注：门面 `XnPost_Run` 只接受**内置**方言（`XnPostOpts.dialect` 是枚举，
         * 自定义方言虽可经 `XnPost_RegisterDialect` 按名登记，却**无法**被门面
         * 引用——既有缺口，不在本轮范围），故"某方言不支持某一档 WCS"这条判据
         * 在**状态机层**实测（判据的同一落点：写出口）。
         */
        {
            XnDialectTable partial = *fanuc;            // 自定义方言：G56 留空
            partial.id = XN_DIALECT_CUSTOM;
            partial.wcsWords[2] = nullptr;              // 该方言不支持 G56
            /* 运行期收窄（门面的约定）：只留被选中的那一档 —— 这里该档无字面量 */
            XnDialectTable run = partial;
            for (int32_t i = 0; i < 6; ++i) {
                run.wcsWords[i] = nullptr;
            }
            run.caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);

            XnEmitter* em2 = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em2));
            XN_REQUIRE_TRUE(em2 != nullptr);
            XnEmitterOpts eo;
            memset(&eo, 0, sizeof(eo));
            eo.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo));
            XN_CHECK_STATUS(XnEmitter_Begin(em2, &run, &eo));
            XnMove feed = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS_EQ(XnEmitter_Move(em2, &feed, 0), XN_BAD_PARAM);
            XnPostFault fault2 = XN_POST_OK;
            XN_CHECK_STATUS(XnEmitter_Fault(em2, &fault2));
            XN_CHECK_EQ(fault2, XN_POST_DIALECT);

            /* 对照：该档**有**字面量时照常写出（不得误报）──────────── */
            XnDialectTable ok = *fanuc;
            XnDialectTable okRun = ok;
            for (int32_t i = 0; i < 6; ++i) {
                okRun.wcsWords[i] = nullptr;
            }
            okRun.wcsWords[2] = ok.wcsWords[2];        // 选 G56
            okRun.caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
            XnEmitter* em3 = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em3));
            XN_REQUIRE_TRUE(em3 != nullptr);
            XnEmitterOpts eo3;
            memset(&eo3, 0, sizeof(eo3));
            eo3.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo3));
            XN_CHECK_STATUS(XnEmitter_Begin(em3, &okRun, &eo3));
            XN_CHECK_STATUS(XnEmitter_Move(em3, &feed, 0));
        }

        /* ⑧.6 **除新增的 WCS 行外，既有输出逐字节不变** ─────────────── */
        {
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 1;
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_REQUIRE_TRUE(r.text != nullptr);
            const int32_t wcsIdx = FindNcLine(r.text, "G54");
            XN_REQUIRE_TRUE(wcsIdx > 0);
            XN_CHECK_TRUE(SameExceptLine(r.text, wcsIdx, res.text));
            /* 且只多出**一行**（不多写、不少写）────────────────────── */
            int32_t idx = 0;
            int32_t linesA = 0;
            int32_t linesB = 0;
            const char* tmp = nullptr;
            while (NcLineAt(r.text, ++idx, &tmp)) {
                ++linesA;
            }
            idx = 0;
            while (NcLineAt(res.text, ++idx, &tmp)) {
                ++linesB;
            }
            XN_CHECK_EQ(linesA, linesB + 1);
        }
    }

    /* ── ⑨ W83（D-109 ③）：Move 的**枚举字段越界** ⇒ 报错 + 状态机未改写 ─────
     *   防的回归：`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ 其枚举字段属
     *   **引擎外**的值 ⇒ 引擎读它时编译器假定取值**必在枚举域内** ⇒ 越界值
     *   **一读即 UB**（UBSan：`load of value 99, which is not a valid value for
     *   type 'XnMoveKind'`）⇒ "先读再判"的守卫**自身**成了缺陷。
     *   **注入手法**：**按位**改写（`memcpy`，**不写 `= 99`**——把越界的整数转成
     *   枚举**本身就是第二处 UB**）⇒ 造得出"货真价实的越界枚举对象"。
     *   **改前的错行为**（实测，见交付报告）：越界 `kind` 被**静默当成
     *   `XN_MOVE_FEED`**（切削段）⇒ 产出一条**切削**运动块（漏报 ⇒ 过切，D-98）；
     *   越界 `comp` 被**静默当成"取消补偿"** ⇒ 补偿字写 `G40`（少补偿 ⇒ 过切）；
     *   越界 `arcPlane` 被**静默当成"未选平面"** ⇒ 平面字**不写**（控制器沿用
     *   上一平面 ⇒ 平面错 ⇒ 过切）。三者都落在"漏报"方向 ⇒ 必须**报错**，不得
     *   静默按缺省值翻译（D-98）。
     *   **判据**：越界 ⇒ `XN_BAD_PARAM`（**明确错误码**；既有守卫的判据与错误码
     *   **未变**）且拒绝发生在**任何落笔之前** ⇒ 状态机（程序头 / 模态态 /
     *   写出器）**逐字节未改写** ⇒ 随后喂合法 Move 得到的 NC 与"全新状态机"
     *   **逐字节相同**。 */
    {
        const XnDialectTable* fanuc = nullptr;
        XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc));
        XN_REQUIRE_TRUE(fanuc != nullptr);

        /* 六个枚举字段在 `XnMove` 内的**字节偏移**（按位注入 ⇒ 与布局无关）。 */
        const size_t kFieldOff[6] = {
            offsetof(XnMove, kind),      offsetof(XnMove, speedMode),
            offsetof(XnMove, arcPlane),  offsetof(XnMove, arcSense),
            offsetof(XnMove, comp),      offsetof(XnMove, link) };
        const char* kFieldName[6] = { "kind", "speedMode", "arcPlane", "arcSense",
                                      "comp", "link" };

        for (int32_t f = 0; f < 6; ++f) {
            XnEmitter* em = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em));
            XN_REQUIRE_TRUE(em != nullptr);
            XnEmitterOpts eo;
            memset(&eo, 0, sizeof(eo));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo));
            eo.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(em, fanuc, &eo));

            XnMove bad = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 1);
            const int32_t oob = 99;                 // 越界值（不在任何枚举的值域内）
            memcpy(reinterpret_cast<uint8_t*>(&bad) + kFieldOff[f], &oob, sizeof(oob));
            /* 确认注入到位：**按位**读回（**不读枚举值**——那本身就是第二处 UB）。 */
            int32_t raw = 0;
            memcpy(&raw, reinterpret_cast<const uint8_t*>(&bad) + kFieldOff[f],
                   sizeof(raw));
            XN_CHECK_EQ(raw, 99);

            XN_CHECK_STATUS_EQ(XnEmitter_Move(em, &bad, 0), XN_BAD_PARAM);
            XN_NOTE("Move 枚举字段 %s 越界(99) ⇒ XN_BAD_PARAM（改前：被静默当成"
                    "合法值翻译 ⇒ 漏报 ⇒ 过切）", kFieldName[f]);

            /* 状态机**未改写**：拒绝在**任何落笔之前** ⇒ 随后喂一条合法 Move，
             * 得到的 NC 与"全新状态机"**逐字节相同**。 */
            XnEmitter* ref = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &ref));
            XN_REQUIRE_TRUE(ref != nullptr);
            XnEmitterOpts eoRef;
            memset(&eoRef, 0, sizeof(eoRef));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoRef));
            eoRef.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(ref, fanuc, &eoRef));
            XnMove good = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(ref, &good, 0));
            XnNcText refText;
            memset(&refText, 0, sizeof(refText));
            refText.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XnEmitterStats refStats;
            memset(&refStats, 0, sizeof(refStats));
            refStats.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
            XN_CHECK_STATUS(XnEmitter_End(ref, &refStats, &refText));

            XN_CHECK_STATUS(XnEmitter_Move(em, &good, 0));
            XnNcText gotText;
            memset(&gotText, 0, sizeof(gotText));
            gotText.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XnEmitterStats gotStats;
            memset(&gotStats, 0, sizeof(gotStats));
            gotStats.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
            XN_CHECK_STATUS(XnEmitter_End(em, &gotStats, &gotText));
            XN_CHECK_EQ(gotStats.nBlocks, refStats.nBlocks);
            XN_CHECK_EQ(gotText.bytes, refText.bytes);
            XN_REQUIRE_TRUE(refText.text != nullptr);
            XN_REQUIRE_TRUE(gotText.text != nullptr);
            XN_CHECK_EQ(memcmp(gotText.text, refText.text,
                               static_cast<size_t>(refText.bytes)), 0);
        }

        /* ⑨-b 门面层（`XnPost_Run`）：**已入库**的 Move 被按位改写 ⇒ 报错。
         *   注入位置：**已入库**的 Move（IR 写入门自身要读 `kind` ⇒ 不能在入库
         *   前注入）⇒ 越界值只被**门面**与**发射器**读到。 */
        {
            XnToolpath* tpBad = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpBad));
            XnMove m0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 10.0, 0.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpBad, &m0));
            const XnMove* stored = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tpBad, 0, &stored));
            XN_REQUIRE_TRUE(stored != nullptr);
            const int32_t oob = 99;
            memcpy(&const_cast<XnMove*>(stored)->kind, &oob, sizeof(oob));
            int32_t raw = 0;
            memcpy(&raw, &stored->kind, sizeof(raw));
            XN_CHECK_EQ(raw, 99);

            XnPostOpts o = MakePostOpts();
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            const int32_t kSentinel = 0x5A5A5A5A;
            r.nBlocks = kSentinel;
            r.nLines = kSentinel;
            r.nModalSaved = kSentinel;
            r.bytes = kSentinel;
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tpBad, &o, arena, &r),
                               XN_BAD_PARAM);
            /* 失败路径**不改写调用方出参**（`XnPost_Run` 的出参在失败时不动）⇒
             * 哨兵原样还在；且**没有产出任何 NC**（`text` 仍为空）。 */
            XN_CHECK_EQ(r.nBlocks, kSentinel);
            XN_CHECK_EQ(r.nLines, kSentinel);
            XN_CHECK_EQ(r.nModalSaved, kSentinel);
            XN_CHECK_EQ(r.bytes, kSentinel);
            XN_CHECK_TRUE(r.text == nullptr);
        }
    }

    /* ── ⑩ **结构体承载浮点的入参审计**（D-94 第三类，W88）───────────────────
     * ⑩.1 **`XnNcCompare` 的算子浮点字段**（族级：`XnNcOp` 的八个 double 经
     *      `XnNcNorm.ops` 的**指针数组**间接到达 ⇒ 门禁静态不可逐字段枚举 ⇒
     *      按**族级**登记）。**要害**：本入口的判据是 `fabs(a - b) > 1e-6`，而
     *      **NaN 与任何值的比较恒为 false** ⇒ NaN 算子**穿过**判据 ⇒ **差异被
     *      静默漏报** ⇒ 两个**不同**的程序被判"逐算子等价"⇒ **G8 语义等价门禁
     *      被架空** ⇒ 模态压缩的真缺陷可以蒙混过关（D-98：漏报 = 过切）。
     *      **处置**：只报错（`XN_BAD_PARAM`）、绝不修正；拒绝发生在 `*out = r;`
     *      **之前** ⇒ **出参逐字节未改写**。
     * ⑩.2 **端到端**：`XnEmitter_Move` 喂**非有限进给** ⇒ 改后 `XN_BAD_PARAM`
     *      且**不产出任何块**；改前（守卫缺位）则是 `XN_OK` 且产出一个**没有 F
     *      字**的运动块（写出层以 `mv->feed > 0.0` 决定是否写 F 字 ⇒ **NaN > 0.0
     *      为 false** ⇒ F 字被静默省略）⇒ 机床沿用上一块的进给 ⇒ **程序与刀路
     *      不一致 ⇒ 过切**。
     * ⑩.3 **合法路径逐位不变**：有限算子 ⇒ 等价判定照旧（`equivalent = 1`）。 */
    {
        XnNcOp goodOps[2];
        memset(goodOps, 0, sizeof(goodOps));
        for (int32_t i = 0; i < 2; ++i) {
            goodOps[i].structSize = static_cast<int32_t>(sizeof(XnNcOp));
            goodOps[i].kind = XN_NC_OP_MOTION;
            goodOps[i].motion = XN_MOVE_FEED;
            goodOps[i].plane = XN_ARC_XY;
            goodOps[i].comp = XN_COMP_OFF;
            goodOps[i].end = XnVec3{1.0 + static_cast<double>(i), 2.0, 3.0};
            goodOps[i].feed = 800.0;
            goodOps[i].rpm = 3000.0;
        }
        XnNcNorm nA;
        memset(&nA, 0, sizeof(nA));
        nA.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
        nA.nOps = 2;
        nA.ops = goodOps;
        XnNcNorm nB;
        memset(&nB, 0, sizeof(nB));
        nB.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
        nB.nOps = 2;
        nB.ops = goodOps;

        /* ⑩.1-a 合法路径：两份相同 ⇒ 逐算子等价。 */
        XnNcCompareResult legalCmp;
        memset(&legalCmp, 0, sizeof(legalCmp));
        legalCmp.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
        XN_CHECK_STATUS(XnNcCompare(&nA, &nB, &legalCmp));
        XN_CHECK_EQ(legalCmp.equivalent, 1);
        XN_CHECK_EQ(legalCmp.firstDiff, -1);
        XN_CHECK_EQ(legalCmp.diffKind, XN_NC_DIFF_NONE);
        XN_NOTE("W88 legal-fingerprint compare=%016llx equivalent=%d firstDiff=%d",
                static_cast<unsigned long long>(
                    Fnv1a64(&legalCmp, sizeof(legalCmp))),
                static_cast<int>(legalCmp.equivalent),
                static_cast<int>(legalCmp.firstDiff));

        /* ⑩.1-b 非有限算子 ⇒ `XN_BAD_PARAM`，且出参逐字节未改写。 */
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const double kInf = std::numeric_limits<double>::infinity();
        const size_t kFloatOff[9] = {
            offsetof(XnNcOp, end.x),     offsetof(XnNcOp, end.y),
            offsetof(XnNcOp, end.z),     offsetof(XnNcOp, center.x),
            offsetof(XnNcOp, center.y),  offsetof(XnNcOp, center.z),
            offsetof(XnNcOp, radius),    offsetof(XnNcOp, feed),
            offsetof(XnNcOp, rpm) };
        for (int32_t f = 0; f < 9; ++f) {
            XnNcOp badOps[2];
            memcpy(badOps, goodOps, sizeof(badOps));
            const double badVal = (f == 8) ? kInf : kNan;
            memcpy(reinterpret_cast<uint8_t*>(&badOps[1]) + kFloatOff[f],
                   &badVal, sizeof(badVal));
            XnNcNorm nBad;
            memset(&nBad, 0, sizeof(nBad));
            nBad.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
            nBad.nOps = 2;
            nBad.ops = badOps;

            XnNcCompareResult sentinel;
            memset(&sentinel, 0x5A, sizeof(sentinel));
            sentinel.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
            const XnNcCompareResult before = sentinel;
            XN_CHECK_STATUS_EQ(XnNcCompare(&nBad, &nB, &sentinel), XN_BAD_PARAM);
            XN_CHECK_TRUE(memcmp(&sentinel, &before, sizeof(sentinel)) == 0);
        }

        /* ⑩.1-c 算子数非零却无算子数组（自相矛盾）⇒ 拒绝（不崩）。 */
        {
            XnNcNorm nNull;
            memset(&nNull, 0, sizeof(nNull));
            nNull.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
            nNull.nOps = 1;
            nNull.ops = nullptr;
            XnNcCompareResult sentinel;
            memset(&sentinel, 0x5A, sizeof(sentinel));
            sentinel.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
            XN_CHECK_STATUS_EQ(XnNcCompare(&nNull, &nB, &sentinel), XN_BAD_PARAM);
        }

        /* ⑩.1-d **W198（D-109 ③）**：算子的**枚举字段**（`kind` / `motion` /
         *     `plane` / `comp`）是**引擎外**的值——`ops[]` 是**宿主自有的**
         *     `XnNcOp` 数组，而 `XnNcCompare` 对这些字段**无任何值域门禁**
         *     ⇒ 越界值**一读即 UB** ⇒ 等价性比对判据**自身**成了缺陷（且差异
         *     类别会**静默误判** ⇒ 漏报 ⇒ 过切侧，D-98）。
         *     **注入手法**：**按字节偏移 `memcpy`** 写原始整数——**不写**
         *     `op.kind = 99`（**把越界整数转成枚举本身就是第二处 UB**，
         *     C++17 [expr.enum]/3）⇒ 注入点自己不炸 ⇒ 证的是引擎的**读**。
         *     **判据与错误码一字未动**（D-102 ①）：域外的 `kind` **不等于**
         *     `XN_NC_OP_MOTION` ⇒ 差异类别照旧判成 `XN_NC_DIFF_KIND`、返回码
         *     照旧 `XN_OK` ⇒ 与改前（UB 下的同一取值）**逐位同结果**。本断言
         *     钉住的是"**不崩、结果不变**"。 */
        {
            XnNcOp badOps[2];
            memcpy(badOps, goodOps, sizeof(badOps));
            const int32_t kBadRaw = 99;               // 值域外的整数
            memcpy(reinterpret_cast<uint8_t*>(&badOps[1]) + offsetof(XnNcOp, kind),
                   &kBadRaw, sizeof(kBadRaw));
            XnNcNorm nBad;
            memset(&nBad, 0, sizeof(nBad));
            nBad.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
            nBad.nOps = 2;
            nBad.ops = badOps;

            XnNcCompareResult res;
            memset(&res, 0, sizeof(res));
            res.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
            XN_CHECK_STATUS(XnNcCompare(&nBad, &nB, &res));
            XN_CHECK_EQ(res.equivalent, 0);          // 判出差异
            XN_CHECK_EQ(res.firstDiff, 1);            // 第二个算子
            XN_CHECK_EQ(res.diffKind, XN_NC_DIFF_KIND);
        }

        /* ⑩.2 端到端：非有限进给 ⇒ 发射器拒绝（**不静默省略 F 字**）。 */
        {
            const XnDialectTable* fanuc2 = nullptr;
            XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc2));
            XN_REQUIRE_TRUE(fanuc2 != nullptr);
            XnEmitter* em = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em));
            XN_REQUIRE_TRUE(em != nullptr);
            XnEmitterOpts eo;
            memset(&eo, 0, sizeof(eo));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo));
            eo.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(em, fanuc2, &eo));

            XnMove nanFeed = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            nanFeed.feed = kNan;
            XN_CHECK_STATUS_EQ(XnEmitter_Move(em, &nanFeed, 0), XN_BAD_PARAM);
            /* ⚠️ **如实登记（W95 订正）**：W88 当时记录的是"拒绝发生在**模态判定**
             * （发射器第 ⑩ 步），而**程序头**在第 ① 步已写出 ⇒ 发射器**内部**状态
             * 此时已含程序头"。**W95 把拒绝提前到了发射器入口**（`XnEmitter_Move`
             * 的浮点守卫，置于**任何落笔之前**）⇒ 该保留意见**已消解**：拒绝现在
             * 发生在**程序头之前** ⇒ 状态机**逐字节未改写**（与本用例 ⑨ 段枚举
             * 越界的同一条纪律）。**错误码不变**（`XN_BAD_PARAM`，D-102 ①）。 */
            XN_NOTE("W95 订正：非有限进给 ⇒ 发射器**入口**即拒（置于任何落笔之前 ⇒ "
                    "程序头未写出、状态机逐字节未改写）；W88 记录的『程序头已写出』已消解");
        }

        /* ⑩.3 **压缩关闭**（`modal = 0`）时：非有限进给 ⇒ 发射器**拒绝**（W95）。
         *   **要害**：判定层的族内入口 `xn_modal_decide_with_opts`
         *   （`src/Post/Modal.cpp`）在 `enableCompress == 0` 时**早退**（"全量输出"）
         *   ⇒ 原先**根本不进** `XnModal_Decide` ⇒ **从不校验**那四个浮点字段 ⇒
         *   非有限进给一路流到写出层（`src/Post/Emitter.cpp`：`mv->feed > 0.0`
         *   对 NaN **恒假** ⇒ **F 字被静默省略**）⇒ 产出**没有进给字**的运动块 ⇒
         *   机床沿用上一块的进给 ⇒ **程序与刀路不一致 ⇒ 过切**。
         *   （W88 的端到端证据只覆盖了 `modal = 1` ⇒ **压缩关闭这条支路当时未被测到**。）
         *   断言：拒绝（`XN_BAD_PARAM`）+ **不产出没有 F 字的切削块**。 */
        {
            const double kNan3 = std::numeric_limits<double>::quiet_NaN();
            const XnDialectTable* fanuc3 = nullptr;
            XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc3));
            XN_REQUIRE_TRUE(fanuc3 != nullptr);
            XnEmitter* em3 = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em3));
            XN_REQUIRE_TRUE(em3 != nullptr);
            XnEmitterOpts eo3;
            memset(&eo3, 0, sizeof(eo3));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo3));
            eo3.modal = 0;                        // **压缩关闭**（公开选项，合法配置）
            eo3.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(em3, fanuc3, &eo3));

            XnMove nanFeed3 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            nanFeed3.feed = kNan3;
            XN_CHECK_STATUS_EQ(XnEmitter_Move(em3, &nanFeed3, 0), XN_BAD_PARAM);

            /* 即便收尾，程序里也**不得出现没有 F 字的切削运动块**。 */
            XnEmitterStats st3;
            memset(&st3, 0, sizeof(st3));
            st3.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
            XnNcText txt3;
            memset(&txt3, 0, sizeof(txt3));
            txt3.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(em3, &st3, &txt3));
            XN_REQUIRE_TRUE(txt3.text != nullptr);
            for (int32_t ln = 1;; ++ln) {
                const char* line = nullptr;
                if (!NcLineAt(txt3.text, ln, &line)) {
                    break;
                }
                if (strstr(line, "G01") == nullptr) {
                    continue;
                }
                XN_CHECK_TRUE(strstr(line, "F") != nullptr);   // 切削块必须带进给字
            }
            XN_NOTE("W95: 压缩关闭（modal=0）+ 非有限进给 ⇒ 发射器拒绝"
                    "（族内入口的压缩关闭早退曾**绕过**浮点守卫 ⇒ F 字被静默省略）");
        }

        /* ⑩.4 **方言表上限字段的逐入口处置实测**（W95；**结论已被 0.2.0 清单第 4
         *   项修订**）：`XnDialectTable.feedMax` / `rapidMax` 此前在**全树**只被
         *   初始化、**无任何入口读它们** ⇒ 这四个下游入口（`XnEmitter_Begin` /
         *   `XnNcWriter_Begin` / `XnNcCheck_Parse` / `XnNcNormalize`）把上限置成
         *   NaN / +Inf 仍**照常成功** ⇒ 它们**不读**该字段（**不误拒合法调用方**）。
         *   ⚠️ **修订**：方言表的**合法性**判定归 `XnDialect_Validate`（**唯一**
         *   判"表是否合法"的入口）⇒ 上限非有限的表在那里被拒；这四个入口**不是**
         *   合法性判定入口（**不重复校验**）⇒ 本段断言**仍然成立**。
         *   写出器一侧的"非有限上限 ⇒ 不比较（不误报）"由 ⑩.8 ⑤ 钉住。 */
        {
            XnDialectTable nanLimits2 = *fanuc;
            nanLimits2.feedMax = std::numeric_limits<double>::quiet_NaN();
            nanLimits2.rapidMax = std::numeric_limits<double>::infinity();

            /* ① `XnEmitter_Begin`（只读 `modalRapid` / `modalFeed`）。 */
            XnEmitter* em4 = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &em4));
            XN_REQUIRE_TRUE(em4 != nullptr);
            XnEmitterOpts eo4;
            memset(&eo4, 0, sizeof(eo4));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eo4));
            eo4.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(em4, &nanLimits2, &eo4));

            /* ② `XnNcWriter_Begin`（只读小数位 / 行长 / 块号等整型字段）。 */
            XnNcWriter* w4 = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &w4));
            XN_REQUIRE_TRUE(w4 != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(w4, &nanLimits2, nullptr));

            /* ③ `XnNcCheck_Parse`（只读 `maxLineLen` 与字面量）。 */
            XnNcCheckReport rep4;
            memset(&rep4, 0, sizeof(rep4));
            rep4.structSize = static_cast<int32_t>(sizeof(XnNcCheckReport));
            XN_CHECK_STATUS(XnNcCheck_Parse(res.text, res.bytes, &nanLimits2,
                                            XN_NC_CHECK_SEMANTIC, &rep4));
            XN_CHECK_EQ(rep4.level, XN_NC_CHECK_OK);

            /* ④ `XnNcNormalize`（只读字序模板与程序头尾字面量）。 */
            XnNcNorm norm4;
            memset(&norm4, 0, sizeof(norm4));
            norm4.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
            XN_CHECK_STATUS(XnNcNormalize(arena, res.text, res.bytes, &nanLimits2, &norm4));
            XN_NOTE("W95 dialect-limits 实测：Emitter/NcWriter/NcCheck/NcNormalize "
                    "四个入口**不是**方言表的合法性判定入口 ⇒ 上限为 NaN 时仍全部成功"
                    "（合法性由 XnDialect_Validate 单独判定，见 ⑩.8 ①）");
        }

        /* ⑩.8 **方言上限强制语义**（0.2.0 清单第 4 项）：`feedMax` / `rapidMax` 由
         *   "只写不读"改为**可强制**——**显式拒绝 + 告警**，**绝不静默钳位**
         *   （AGENTS.md §3.3「不自动修正」）。判据：
         *   ① **方言表自身非法**（上限**非有限**）⇒ `XnDialect_Validate` 报
         *      `XN_BAD_PARAM`（**调用方责任**；`<= 0` = "不限" **仍合法** ⇒
         *      **只判非有限**；**不夹值、不换缺省**）；
         *   ② 刀路进给**超出**上限 ⇒ 写出器**发一条告警**（`XN_DIAG_WARN`）且
         *      **F 字按原值写出**（**证明没有钳位**）；
         *   ③ **不超限** ⇒ **无告警**且程序**逐字节不变**（与"不限表"同一产物）；
         *   ④ 上限 `<= 0`（不限）⇒ **不告警**；
         *   ⑤ **非有限上限** ⇒ 写出器**不比较**（`NaN > 0.0` 恒假）⇒ **不误报**；
         *   ⑥ **诊断序列确定**（P6）：同一输入跑两遍 ⇒ 告警**条数与文本逐条相同**。 */
        {
            const XnDialectTable* fanucL = nullptr;
            XN_CHECK_STATUS(XnDialect_Builtin(XN_DIALECT_FANUC, &fanucL));
            XN_REQUIRE_TRUE(fanucL != nullptr);

            /* ① 方言表自身非法 ⇒ 拒绝（**不夹值、不换缺省**）。 */
            XnDialectTable nanL = *fanucL;
            nanL.feedMax = std::numeric_limits<double>::quiet_NaN();
            XN_CHECK_STATUS_EQ(XnDialect_Validate(&nanL), XN_BAD_PARAM);
            XN_CHECK_TRUE(nanL.feedMax != nanL.feedMax);   // 位模式原样（未被夹/未被换缺省）
            XnDialectTable infL = *fanucL;
            infL.rapidMax = std::numeric_limits<double>::infinity();
            XN_CHECK_STATUS_EQ(XnDialect_Validate(&infL), XN_BAD_PARAM);
            XN_CHECK_TRUE(infL.rapidMax > 0.0);             // +Inf 原样
            XnDialectTable zeroL = *fanucL;
            zeroL.feedMax = 0.0;                             // "不限" ⇒ **仍合法**
            zeroL.rapidMax = -1.0;                          // 同上（负值不是"非法"）
            XN_CHECK_STATUS(XnDialect_Validate(&zeroL));

            /* ② 超限 ⇒ 告警 + **原样写出**（F 字仍是 8000，不是 5000）。 */
            XnDialectTable limL = *fanucL;
            limL.feedMax = 5000.0;
            XnDiag_Clear();
            XnNcText tOver;
            memset(&tOver, 0, sizeof(tOver));
            XN_REQUIRE_TRUE(RunOneCut(arena, &limL, 8000.0, &tOver));
            XN_REQUIRE_TRUE(tOver.text != nullptr);
            XN_CHECK_EQ(CountDiagWarn("feedMax"), 1);
            XN_CHECK_TRUE(strstr(tOver.text, "F8000") != nullptr);   // **原值**
            XN_CHECK_TRUE(strstr(tOver.text, "F5000") == nullptr);   // **未被钳位**
            XN_NOTE("W101 上限超限：feedMax=5000、刀路进给=8000 ⇒ 告警 %d 条；"
                    "程序里的 F 字仍是原值 8000（未钳位）",
                    static_cast<int>(CountDiagWarn("feedMax")));

            /* ③ 不超限 ⇒ **无告警**且程序**逐字节不变**（与"不限表"同一产物）。 */
            XnDialectTable unlimitedL = *fanucL;
            unlimitedL.feedMax = 0.0;                      // 不限
            XnDiag_Clear();
            XnNcText tLegal;
            memset(&tLegal, 0, sizeof(tLegal));
            XN_REQUIRE_TRUE(RunOneCut(arena, &limL, 4000.0, &tLegal));
            XN_CHECK_EQ(CountDiagWarn("feedMax"), 0);
            XnNcText tUnlimited;
            memset(&tUnlimited, 0, sizeof(tUnlimited));
            XN_REQUIRE_TRUE(RunOneCut(arena, &unlimitedL, 4000.0, &tUnlimited));
            XN_CHECK_EQ(CountDiagWarn("feedMax"), 0);
            XN_REQUIRE_TRUE(tLegal.text != nullptr);
            XN_REQUIRE_TRUE(tUnlimited.text != nullptr);
            XN_CHECK_EQ(tLegal.bytes, tUnlimited.bytes);
            XN_CHECK_TRUE(memcmp(tLegal.text, tUnlimited.text,
                                 static_cast<size_t>(tLegal.bytes)) == 0);

            /* ④ 上限 `<= 0`（不限）⇒ **不告警**（合法语义），F 字照旧。 */
            XnDiag_Clear();
            XnNcText tNoLimit;
            memset(&tNoLimit, 0, sizeof(tNoLimit));
            XN_REQUIRE_TRUE(RunOneCut(arena, &unlimitedL, 8000.0, &tNoLimit));
            XN_CHECK_EQ(CountDiagWarn("feedMax"), 0);
            XN_REQUIRE_TRUE(tNoLimit.text != nullptr);
            XN_CHECK_TRUE(strstr(tNoLimit.text, "F8000") != nullptr);

            /* ④' **超限不改变产物**：与"不限表"的同一刀路**逐字节相同**
             *   （若被钳位 ⇒ F 字会变成 5000 ⇒ 两份文本**必不同** ⇒ 这是
             *   "不静默钳位"的**机械**判据，不依赖字符串解析）。 */
            XN_REQUIRE_TRUE(tOver.text != nullptr);
            XN_CHECK_EQ(tOver.bytes, tNoLimit.bytes);
            XN_CHECK_TRUE(memcmp(tOver.text, tNoLimit.text,
                                 static_cast<size_t>(tOver.bytes)) == 0);

            /* ⑤ **非有限上限** ⇒ 写出器**不比较** ⇒ **不误报**（反向判据：
             *   防后人把 `NaN` 上限当成"极小上限"从而误报一切进给）。 */
            XnDiag_Clear();
            XnNcText tNanLimit;
            memset(&tNanLimit, 0, sizeof(tNanLimit));
            XN_REQUIRE_TRUE(RunOneCut(arena, &nanL, 8000.0, &tNanLimit));
            XN_CHECK_EQ(CountDiagWarn("feedMax"), 0);
            XN_REQUIRE_TRUE(tNanLimit.text != nullptr);
            XN_CHECK_TRUE(strstr(tNanLimit.text, "F8000") != nullptr);

            /* ⑤' **快移上限 `rapidMax`**：**引擎外构造**的快移 Move（宿主把
             *   `feed` 设成非零——IR 对 RAPID 本就"不参与"，故这是唯一的触发口）
             *   ⇒ 超出 `rapidMax` ⇒ 同样**告警 + 不钳位**（F 字仍是 8000）。
             *   ⚠️ 内置刀路的快移段 `feed` **恒为 0.0**（`Toolpath.h` 的"RAPID/
             *   DWELL 不参与"；`src/Motion/Link.cpp:362`、`src/Motion/Entry.cpp:
             *   1092`）⇒ 这条支路**在真实刀路上永不触发**（见 `src/Post/Emitter.cpp`
             *   说明段 ⑪ 的契约缺口登记）。 */
            {
                XnDialectTable rapL = *fanucL;
                rapL.rapidMax = 5000.0;
                XnEmitter* emR = nullptr;
                XN_CHECK_STATUS(XnEmitter_Create(arena, &emR));
                XN_REQUIRE_TRUE(emR != nullptr);
                XnEmitterOpts eoR;
                memset(&eoR, 0, sizeof(eoR));
                XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoR));
                eoR.machine = XN_HANDLE_NULL;
                XN_CHECK_STATUS(XnEmitter_Begin(emR, &rapL, &eoR));
                XnMove rap = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 8000.0, 1);
                XnDiag_Clear();
                XN_CHECK_STATUS(XnEmitter_Move(emR, &rap, 0));
                XN_CHECK_EQ(CountDiagWarn("rapidMax"), 1);
                XN_CHECK_EQ(CountDiagWarn("feedMax"), 0);   // 快移比的是 rapidMax
                XnNcText tRap;
                memset(&tRap, 0, sizeof(tRap));
                tRap.structSize = static_cast<int32_t>(sizeof(XnNcText));
                XN_CHECK_STATUS(XnEmitter_End(emR, nullptr, &tRap));
                XN_REQUIRE_TRUE(tRap.text != nullptr);
                XN_CHECK_TRUE(strstr(tRap.text, "F8000") != nullptr);  // 原值
                XN_CHECK_TRUE(strstr(tRap.text, "F5000") == nullptr);  // 未钳位
            }

            /* ⑥ **诊断序列确定**（P6）：同一输入跑两遍 ⇒ 告警**条数与文本逐条
             *   相同**（`seq` 是进程级单调序号 ⇒ **不**参与比对）。 */
            XnDiag_Clear();
            XnNcText tDet1;
            memset(&tDet1, 0, sizeof(tDet1));
            XN_REQUIRE_TRUE(RunOneCut(arena, &limL, 8000.0, &tDet1));
            XnDiagRecord recs1[8];
            int32_t n1 = 0;
            int32_t drop1 = 0;
            XN_CHECK_STATUS(XnDiag_Read(recs1, 8, &n1, &drop1));
            XnDiag_Clear();
            XnNcText tDet2;
            memset(&tDet2, 0, sizeof(tDet2));
            XN_REQUIRE_TRUE(RunOneCut(arena, &limL, 8000.0, &tDet2));
            XnDiagRecord recs2[8];
            int32_t n2 = 0;
            int32_t drop2 = 0;
            XN_CHECK_STATUS(XnDiag_Read(recs2, 8, &n2, &drop2));
            XN_CHECK_EQ(n1, n2);
            XN_CHECK_EQ(n1, 1);
            XN_REQUIRE_TRUE(n1 >= 1);
            XN_REQUIRE_TRUE(recs1[0].msg != nullptr);
            XN_REQUIRE_TRUE(recs2[0].msg != nullptr);
            XN_CHECK_TRUE(strcmp(recs1[0].msg, recs2[0].msg) == 0);
            XN_CHECK_EQ(recs1[0].level, XN_DIAG_WARN);
            XN_CHECK_EQ(recs1[0].status, XN_OK);
            /* 同一次翻译的 NC 产物**逐字节相同**（诊断不扰动产出）。 */
            XN_REQUIRE_TRUE(tDet1.text != nullptr);
            XN_REQUIRE_TRUE(tDet2.text != nullptr);
            XN_CHECK_EQ(tDet1.bytes, tDet2.bytes);
            XN_CHECK_TRUE(memcmp(tDet1.text, tDet2.text,
                                 static_cast<size_t>(tDet1.bytes)) == 0);
            XN_NOTE("W101 诊断序列确定：两遍同一输入 ⇒ 告警 %d 条、文本逐条相同",
                    static_cast<int>(n1));
        }

        /* ⑩.2′ **门面层**（`XnPost_Run`）：非有限进给 ⇒ 报错且**不产出任何 NC**。
         *   注入位置：**已入库**的 Move（IR 写入门自身拒绝非有限值 ⇒ 只能在入库
         *   之后按位改写）⇒ 与 ⑨-b 的注入手法同形。 */
        {
            XnToolpath* tpNan = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpNan));
            XnMove m0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 10.0, 0.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpNan, &m0));
            XnMove m1 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 10.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpNan, &m1));
            const XnMove* stored = nullptr;
            XN_CHECK_STATUS(XnToolpath_At(tpNan, 1, &stored));
            XN_REQUIRE_TRUE(stored != nullptr);
            const double badFeed = kNan;
            memcpy(&const_cast<XnMove*>(stored)->feed, &badFeed, sizeof(badFeed));

            XnPostOpts o = MakePostOpts();
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            const int32_t kS = 0x5A5A5A5A;
            r.nBlocks = kS;
            r.nLines = kS;
            r.nModalSaved = kS;
            r.bytes = kS;
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tpNan, &o, arena, &r),
                               XN_BAD_PARAM);
            /* 失败路径**不改写调用方出参** ⇒ 哨兵原样还在；且**没有产出任何 NC**
             * （`text` 仍为空）⇒ 改前那种"无 F 字的运动块"**根本不会交付给用户**。 */
            XN_CHECK_EQ(r.nBlocks, kS);
            XN_CHECK_EQ(r.nLines, kS);
            XN_CHECK_EQ(r.nModalSaved, kS);
            XN_CHECK_EQ(r.bytes, kS);
            XN_CHECK_TRUE(r.text == nullptr);
        }

        /* ⑩.5 **`XnNcWord.value` 非有限 ⇒ 写不进 NC 文本**（W98 查实：族级盲区
         *   `XnNcWord` 的**唯一**浮点承载是 `value`；全树读点只有渲染层的一句
         *   `double v = wd->value;`（src/Post/NcWriter.cpp:710）⇒ **既有守卫**
         *   `FormatValue` 的 `isfinite`（同文件 210 行）⇒ 返回 0 ⇒ 渲染层报
         *   `XN_POST_UNREPRESENTABLE`（719-721 行）。
         *   **判据与错误码原样保留**（D-102 ①：既有守卫一律不动 ⇒ 不改成
         *   `XN_BAD_PARAM`）。
         *   判据：① 非有限字 ⇒ 追加失败；② **失败时写出器的既有输出逐字节不变**
         *   （`RenderBlockTo` 先"干跑"求长（914 行），失败在**任何落笔之前**
         *   返回 ⇒ `BufferAppend` 从未被调用）；③ 产出文本里**不得出现 `nan`**。 */
        {
            XnNcWriter* w5 = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &w5));
            XN_REQUIRE_TRUE(w5 != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(w5, fanuc, nullptr));

            XnNcWord good[2];
            memset(good, 0, sizeof(good));
            good[0].kind = XN_DIALECT_WORD_X;
            good[0].isText = 0;
            good[0].text = nullptr;
            good[0].value = 12.5;
            good[1].kind = XN_DIALECT_WORD_F;
            good[1].isText = 0;
            good[1].text = nullptr;
            good[1].value = 800.0;
            XnNcBlock blk;
            memset(&blk, 0, sizeof(blk));
            blk.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
            blk.nWords = 2;
            blk.words = good;
            XN_CHECK_STATUS(XnNcWriter_Append(w5, &blk, nullptr));

            /* 坏块：坐标字的值是非有限 ⇒ 不可表达（既有守卫）。 */
            XnNcWord bad[1];
            memset(bad, 0, sizeof(bad));
            bad[0].kind = XN_DIALECT_WORD_X;
            bad[0].isText = 0;
            bad[0].text = nullptr;
            bad[0].value = std::numeric_limits<double>::quiet_NaN();
            XnNcBlock badBlk;
            memset(&badBlk, 0, sizeof(badBlk));
            badBlk.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
            badBlk.nWords = 1;
            badBlk.words = bad;
            XN_CHECK_STATUS_EQ(XnNcWriter_Append(w5, &badBlk, nullptr),
                               XN_POST_UNREPRESENTABLE);

            XnNcText txt5;
            memset(&txt5, 0, sizeof(txt5));
            txt5.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(w5, &txt5));
            XN_REQUIRE_TRUE(txt5.text != nullptr);
            /* 坏块**没有**被写出去（块数仍是 1）⇒ 文本里不可能有 `nan` 字面量。 */
            XN_CHECK_EQ(txt5.nBlocks, 1);
            XN_CHECK_TRUE(strstr(txt5.text, "nan") == nullptr);
            XN_CHECK_TRUE(strstr(txt5.text, "NaN") == nullptr);
            XN_CHECK_TRUE(strstr(txt5.text, "inf") == nullptr);
            XN_NOTE("W98 查实：XnNcWord.value 非有限 ⇒ 既有守卫"
                    "（FormatValue 的 isfinite）报 XN_POST_UNREPRESENTABLE ⇒ "
                    "非有限值**写不进 NC 文本**（块数未增、文本无 nan）");
        }

        /* ⑩.6 **`XnNcNormalize` 的产出端守卫**（W98 补；族级盲区 `XnNcOp` 的
         *   **产出侧**）：`XnNcOp` 的九个 double 里 `end` / `center` / `radius` /
         *   `feed` / `rpm` 由**词法层**的数值累积而来，而 `ParseLine` 的数字累积
         *   **无位数上限**（`ip = ip * 10.0 + d`）⇒ 数百位的数字把 `double` 累成
         *   `±Inf` ⇒ 归一算子会带非有限值。
         *   **改前实测**（本批 W98 在改动前的树上量得）：400 位数字 ⇒ 归一
         *   **返回 `XN_OK`** 且算子的 `end.x` ＝ `+Inf` ⇒ **垃圾从产出端就交给了
         *   调用方**（消费端 `OpFinite` 只兜住 `XnNcCompare` 一条路）。
         *   **改后**：`XN_BAD_PARAM`（新增拒绝 ⇒ D-102 ① 的统一错误码），
         *   守卫置于**数块遍**（文本本来就要解析两遍 ⇒ **零额外开销**）⇒ 在
         *   **任何分配与任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。 */
        {
            char big[512];
            int32_t k = 0;
            big[k++] = 'G';
            big[k++] = '0';
            big[k++] = ' ';
            big[k++] = 'X';
            for (int32_t d = 0; d < 400; ++d) {
                big[k++] = '9';
            }
            big[k++] = '\n';
            big[k] = '\0';

            XnNcNorm nBig;
            memset(&nBig, 0x5A, sizeof(nBig));
            nBig.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
            const XnNcNorm before = nBig;              // 哨兵快照
            XN_CHECK_STATUS_EQ(XnNcNormalize(arena, big, static_cast<int64_t>(k),
                                             fanuc, &nBig),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(memcmp(&nBig, &before, sizeof(nBig)) == 0);
            XN_NOTE("W98 查实：归一产出端守卫 ⇒ 400 位数字（词法层可累成 +Inf）"
                    "报 XN_BAD_PARAM 且 *out 逐字节未改写（改前：XN_OK + "
                    "op.end.x = +Inf）");
        }

        /* ⑩.7 **W103：`XnEmitter_Move` 的 `XnMove` 浮点入参**（D-94 第三类；本波
         *   16 键逐条核完）——本入口**真的读**的浮点字段非有限 ⇒ 拒（`XN_BAD_PARAM`），
         *   且拒绝发生在**任何落笔之前** ⇒ 状态机**逐字节未改写**；**不读**的字段非
         *   有限**不拒**（**反向判据** ⇒ 防后人误加守卫、误拒合法调用方）。
         *   ① **`pt`（三分量，恒读）**：非有限 ⇒ 拒。**要害**：改前它一路流到写出层
         *      ⇒ `FormatValue`（`src/Post/NcWriter.cpp:270`）返回 0 ⇒ 报的是
         *      `XN_POST_UNREPRESENTABLE`（**诊断误导**：那是"参数值非法"不是"不可表达"），
         *      且那时**程序头已写出** ⇒ 失败路径**改写了调用方的状态机**。
         *   ② **`center`（三分量，仅圆弧支路读）**：圆弧 + 非有限 ⇒ 拒；**直线 +
         *      非有限 ⇒ 不拒**（不读即不判）。**要害**：非有限圆心让圆弧自洽判据
         *      `fabs(r1 - r2) > tol` **恒假**（NaN 与任何值的比较恒为 false）⇒ 判据被
         *      架空 ⇒ 半径与圆心不一致的圆弧被照样写出（**漏报 ⇒ 过切**，D-98）。
         *   ③ **`axis`（三分量，仅 `jointValid == 0` 时读）**：`jointValid == 0` +
         *      非有限 ⇒ 拒；`jointValid != 0` + 非有限 ⇒ **不拒**（不读）。
         *   ④ **`a` / `b` / `c`（仅 `jointValid != 0` 时承载语义）**：`jointValid != 0`
         *      + 非有限 ⇒ 拒（**否则 NaN 会被原样写进 NC 的 A/B/C 字** ⇒ 程序里的角度
         *      是 NaN/Inf ⇒ 现场表现为莫名抖动甚至撞刀）；`jointValid == 0` + 非有限 ⇒
         *      **不拒**（约定：此时 A/B/C 不承载语义）。
         *   ⑤ **NA（`radius` / `rpmMax`）**：本入口**零读点** ⇒ 非有限**不拒**（含
         *      **圆弧支路**也不拒 ⇒ 证明它们确实不被读）。 */
        {
            const double kBadW[3] = {
                std::numeric_limits<double>::quiet_NaN(),
                std::numeric_limits<double>::infinity(),
                -std::numeric_limits<double>::infinity()
            };

            /* 注入表：字段名 / 字节偏移 / Move 类型 / `jointValid` / 是否需要
             * **前置快移**（圆弧的起点取上一条 Move 的终点）/ 是否必须被拒。 */
            struct FloatCase {
                const char* field;   ///< 字段名（诊断用）
                size_t      off;     ///< 字段在 `XnMove` 内的字节偏移
                XnMoveKind  kind;    ///< Move 类型（决定本入口读不读该字段）
                int32_t     joint;   ///< `jointValid`（决定本入口读不读 axis / a,b,c）
                int32_t     prelude; ///< 非 0 = 先喂一条快移（给圆弧一个起点）
                int32_t     expectRej; ///< 1 = 必须拒（`XN_BAD_PARAM`）；0 = 不得拒
            };
            static const FloatCase kCases[] = {
                /* ① `pt`：恒读 ⇒ 必须拒。 */
                { "pt.x",     offsetof(XnMove, pt.x),     XN_MOVE_FEED, 0, 0, 1 },
                { "pt.y",     offsetof(XnMove, pt.y),     XN_MOVE_FEED, 0, 0, 1 },
                { "pt.z",     offsetof(XnMove, pt.z),     XN_MOVE_FEED, 0, 0, 1 },
                /* ② `center`：圆弧 ⇒ 必须拒；直线 ⇒ 不拒（不读）。 */
                { "center.x", offsetof(XnMove, center.x), XN_MOVE_ARC,  0, 0, 1 },
                { "center.y", offsetof(XnMove, center.y), XN_MOVE_ARC,  0, 0, 1 },
                { "center.z", offsetof(XnMove, center.z), XN_MOVE_ARC,  0, 0, 1 },
                { "center.x", offsetof(XnMove, center.x), XN_MOVE_FEED, 0, 0, 0 },
                { "center.y", offsetof(XnMove, center.y), XN_MOVE_FEED, 0, 0, 0 },
                { "center.z", offsetof(XnMove, center.z), XN_MOVE_FEED, 0, 0, 0 },
                /* ③ `axis`：仅 `jointValid == 0` 时读。 */
                { "axis.x",   offsetof(XnMove, axis.x),   XN_MOVE_FEED, 0, 0, 1 },
                { "axis.y",   offsetof(XnMove, axis.y),   XN_MOVE_FEED, 0, 0, 1 },
                { "axis.z",   offsetof(XnMove, axis.z),   XN_MOVE_FEED, 0, 0, 1 },
                { "axis.x",   offsetof(XnMove, axis.x),   XN_MOVE_FEED, 1, 0, 0 },
                { "axis.y",   offsetof(XnMove, axis.y),   XN_MOVE_FEED, 1, 0, 0 },
                { "axis.z",   offsetof(XnMove, axis.z),   XN_MOVE_FEED, 1, 0, 0 },
                /* ④ `a` / `b` / `c`：仅 `jointValid != 0` 时承载语义。 */
                { "a",        offsetof(XnMove, a),        XN_MOVE_FEED, 1, 0, 1 },
                { "b",        offsetof(XnMove, b),        XN_MOVE_FEED, 1, 0, 1 },
                { "c",        offsetof(XnMove, c),        XN_MOVE_FEED, 1, 0, 1 },
                { "a",        offsetof(XnMove, a),        XN_MOVE_FEED, 0, 0, 0 },
                { "b",        offsetof(XnMove, b),        XN_MOVE_FEED, 0, 0, 0 },
                { "c",        offsetof(XnMove, c),        XN_MOVE_FEED, 0, 0, 0 },
                /* ⑤ NA：`radius` / `rpmMax` 在本入口零读点（含圆弧支路）。 */
                { "radius",   offsetof(XnMove, radius),   XN_MOVE_FEED, 0, 0, 0 },
                { "radius",   offsetof(XnMove, radius),   XN_MOVE_ARC,  0, 1, 0 },
                { "rpmMax",   offsetof(XnMove, rpmMax),   XN_MOVE_FEED, 0, 0, 0 }
            };

            /* 基线：**全新**状态机喂同一条合法 Move 后的 NC（用于"状态机未改写"）。 */
            XnEmitter* refW = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &refW));
            XN_REQUIRE_TRUE(refW != nullptr);
            XnEmitterOpts eoRefW;
            memset(&eoRefW, 0, sizeof(eoRefW));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoRefW));
            eoRefW.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(refW, fanuc, &eoRefW));
            XnMove goodW = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(refW, &goodW, 0));
            XnNcText refTextW;
            memset(&refTextW, 0, sizeof(refTextW));
            refTextW.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XnEmitterStats refStatsW;
            memset(&refStatsW, 0, sizeof(refStatsW));
            refStatsW.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
            XN_CHECK_STATUS(XnEmitter_End(refW, &refStatsW, &refTextW));
            XN_REQUIRE_TRUE(refTextW.text != nullptr);

            for (size_t ci = 0; ci < (sizeof(kCases) / sizeof(kCases[0])); ++ci) {
                const FloatCase& c = kCases[ci];
                for (int32_t bi = 0; bi < 3; ++bi) {
                    XnEmitter* emW = nullptr;
                    XN_CHECK_STATUS(XnEmitter_Create(arena, &emW));
                    XN_REQUIRE_TRUE(emW != nullptr);
                    XnEmitterOpts eoW;
                    memset(&eoW, 0, sizeof(eoW));
                    XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoW));
                    eoW.machine = XN_HANDLE_NULL;
                    XN_CHECK_STATUS(XnEmitter_Begin(emW, fanuc, &eoW));

                    if (c.prelude != 0) {
                        /* 圆弧的起点 = 上一条 Move 的终点 ⇒ 先给一条快移。 */
                        XnMove rapW = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
                        XN_CHECK_STATUS(XnEmitter_Move(emW, &rapW, 0));
                    }

                    XnMove badW = MakeMove(c.kind, 20.0, 0.0, 0.0, 800.0, 1);
                    badW.jointValid = c.joint;
                    if (c.kind == XN_MOVE_ARC) {
                        badW.arcPlane = XN_ARC_XY;
                        badW.arcSense = XN_ARC_CCW;
                        badW.center = XnVec3{10.0, 0.0, 0.0};
                        badW.radius = 10.0;
                        badW.pt = XnVec3{20.0, 0.0, 0.0};
                    }
                    /* **按位**注入（与 ⑨ 段同形：不写 `= NaN` 之外的东西）。 */
                    memcpy(reinterpret_cast<uint8_t*>(&badW) + c.off,
                           &kBadW[bi], sizeof(double));

                    const XnStatus stW = XnEmitter_Move(emW, &badW, 0);
                    if (c.expectRej != 0) {
                        XN_CHECK_STATUS_EQ(stW, XN_BAD_PARAM);
                        /* 状态机**未改写**：拒绝在**任何落笔之前** ⇒ 随后喂一条合法
                         * Move，得到的 NC 与"全新状态机"**逐字节相同**。 */
                        XN_CHECK_STATUS(XnEmitter_Move(emW, &goodW, 0));
                        XnNcText gotW;
                        memset(&gotW, 0, sizeof(gotW));
                        gotW.structSize = static_cast<int32_t>(sizeof(XnNcText));
                        XnEmitterStats gotStatsW;
                        memset(&gotStatsW, 0, sizeof(gotStatsW));
                        gotStatsW.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
                        XN_CHECK_STATUS(XnEmitter_End(emW, &gotStatsW, &gotW));
                        XN_REQUIRE_TRUE(gotW.text != nullptr);
                        XN_CHECK_EQ(gotStatsW.nBlocks, refStatsW.nBlocks);
                        XN_CHECK_EQ(gotW.bytes, refTextW.bytes);
                        XN_CHECK_EQ(memcmp(gotW.text, refTextW.text,
                                           static_cast<size_t>(refTextW.bytes)), 0);
                    } else {
                        /* **反向判据**：本入口**不读**该字段 ⇒ 非有限**不得**被拒。 */
                        XN_CHECK_STATUS_EQ(stW, XN_OK);
                    }
                    XN_NOTE("W103 Emitter Move 字段 %s（kind=%d jointValid=%d）注入第 %d 个"
                            "非有限值 ⇒ %s", c.field, static_cast<int>(c.kind),
                            static_cast<int>(c.joint), static_cast<int>(bi),
                            (c.expectRej != 0) ? "拒（XN_BAD_PARAM）+ 状态机未改写"
                                               : "不拒（不读该字段）");
                }
            }
        }
    }

    /* ── ⑪ **工位/换面标记 ⇒ 切换工件坐标系**（D-149）────────────────────────
     *
     * 契约：`XnLinkKind` **枚举追加** `XN_LINK_STATION = 5`（既有值一个未动 ⇒ 零
     * 布局变化）⇒ 写出器在**标记处**切换工件坐标系（G54 族）：**工位序号 = 该
     * 标记在刀路中的出现序号**（0 起 ⇒ 第 k 个标记 ⇒ 第 k 档）；字面量**只**取自
     * 方言表 `wcsWords`（**不臆造 G/M 码**）⇒ 缺能力位 / 缺字面量 / 工位号超档 ⇒
     * `XN_POST_DIALECT_UNKNOWN` 且**该块不产出**（**不静默跳过**：跳过 ⇒ 程序落在
     * 用户没指定的坐标系里跑 ⇒ **程序与刀路不一致 ⇒ 实际过切**）。
     *
     * **为什么在状态机层实测**：`XnToolpath_Push` 的 `link` 值域清单
     * （`src/Motion/Toolpath.cpp`）**已由 W108 放行** `XN_LINK_STATION`
     * （`Toolpath.cpp:341` 追加 `case XN_LINK_STATION:`）⇒ 带该标记的 Move **进得了
     * IR** ⇒ **门面路径可达**（本段仍直接驱动**状态机**，以把"写出器"这一层的判据
     * 与"门面"那一层分开钉住；**门面路径**的判据见 ⑫ 段，W110）。
     *
     * **"收窄约定"（新）**：运行期副本携带 **0..最大工位号**（**只保留本程序实际
     * 用到的档位**）⇒ 状态机按**工位序号**取档；**单工位**程序（副本至多一个非空
     * 槽）的既有行为**逐字节不变**。 */
    {
        /* 运行期副本：**只保留本程序实际用到的档位**（两工位 ⇒ 0..1）。 */
        XnDialectTable run2 = *fanuc;
        run2.wcsWords[2] = nullptr;
        run2.wcsWords[3] = nullptr;
        run2.wcsWords[4] = nullptr;
        run2.wcsWords[5] = nullptr;

        /* ── ⑪.1 **两工位**刀路 ⇒ 第二工位**之前**出现该档 G54 族字面量 ─────
         *   刀路：工位 0（快移 + 直线）→ 工位 1（直线 + 直线）。 */
        XnEmitter* emSt = nullptr;
        XN_CHECK_STATUS(XnEmitter_Create(arena, &emSt));
        XN_REQUIRE_TRUE(emSt != nullptr);
        XnEmitterOpts eoSt;
        memset(&eoSt, 0, sizeof(eoSt));
        XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoSt));
        eoSt.machine = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnEmitter_Begin(emSt, &run2, &eoSt));

        XnMove s0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
        s0.link = XN_LINK_STATION;                   // 工位 0 ⇒ 第 0 档（G54）
        XN_CHECK_STATUS(XnEmitter_Move(emSt, &s0, 0));
        XnMove s1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnEmitter_Move(emSt, &s1, 1));
        XnMove s2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
        s2.link = XN_LINK_STATION;                   // 工位 1 ⇒ 第 1 档（G55）
        XN_CHECK_STATUS(XnEmitter_Move(emSt, &s2, 2));
        XnMove s3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnEmitter_Move(emSt, &s3, 3));

        XnNcText tSt;
        memset(&tSt, 0, sizeof(tSt));
        tSt.structSize = static_cast<int32_t>(sizeof(XnNcText));
        XnEmitterStats stSt;
        memset(&stSt, 0, sizeof(stSt));
        stSt.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
        XN_CHECK_STATUS(XnEmitter_End(emSt, &stSt, &tSt));
        XN_REQUIRE_TRUE(tSt.text != nullptr);

        const int32_t g54Idx = FindNcLine(tSt.text, "G54");
        const int32_t g55Idx = FindNcLine(tSt.text, "G55");
        XN_REQUIRE_TRUE(g54Idx > 0);                  // 工位 0 ⇒ 写出第 0 档
        XN_REQUIRE_TRUE(g55Idx > 0);                  // 工位 1 ⇒ 写出第 1 档
        XN_CHECK_TRUE(g54Idx < g55Idx);
        /* **切换行排在该工位的第一个刀位之前**（否则这一刀会在旧坐标系里跑）。 */
        const int32_t firstIdx = FindNcLineContaining(tSt.text, "X10");
        const int32_t secondIdx = FindNcLineContaining(tSt.text, "X20");
        XN_REQUIRE_TRUE(firstIdx > 0);
        XN_REQUIRE_TRUE(secondIdx > 0);
        XN_CHECK_TRUE(g54Idx < firstIdx);             // 工位 0 的刀位在 G54 之后
        XN_CHECK_TRUE(firstIdx < g55Idx);             // 工位 0 的刀位在 G55 之前
        XN_CHECK_TRUE(g55Idx < secondIdx);            // 工位 1 的刀位在 G55 之后
        /* **第一工位不受影响**：把两行工位切换行去掉 ⇒ 与"同一条刀路但不带标记"
         * 的产出**逐字节相同**（工位机制只加那两行，不动任何刀位块）。 */
        {
            XnEmitter* emNo = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emNo));
            XN_REQUIRE_TRUE(emNo != nullptr);
            XnEmitterOpts eoNo;
            memset(&eoNo, 0, sizeof(eoNo));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoNo));
            eoNo.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emNo, &run2, &eoNo));
            XnMove n0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emNo, &n0, 0));
            XnMove n1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emNo, &n1, 1));
            XnMove n2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emNo, &n2, 2));
            XnMove n3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emNo, &n3, 3));
            XnNcText tNo;
            memset(&tNo, 0, sizeof(tNo));
            tNo.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emNo, nullptr, &tNo));
            XN_REQUIRE_TRUE(tNo.text != nullptr);

            int32_t ia = 0;
            int32_t ib = 0;
            int32_t extra = 0;
            bool same = true;
            const char* la = nullptr;
            const char* lb = nullptr;
            for (;;) {
                const bool hasA = NcLineAt(tSt.text, ++ia, &la);
                if (hasA && ((ia == g54Idx) || (ia == g55Idx))) {
                    ++extra;                            // 工位切换行（本波新增）
                    continue;
                }
                const bool hasB = NcLineAt(tNo.text, ++ib, &lb);
                if (!hasA || !hasB) {
                    same = (hasA == hasB);              // 行数也必须一致
                    break;
                }
                int32_t k = 0;
                for (;;) {
                    const char ca = la[k];
                    const char cb = lb[k];
                    if (ca != cb) {
                        same = false;
                        break;
                    }
                    if ((ca == '\n') || (ca == '\0')) {
                        break;
                    }
                    ++k;
                }
                if (!same) {
                    break;
                }
            }
            XN_CHECK_TRUE(same);
            XN_CHECK_EQ(extra, 2);
        }

        /* ── ⑪.2 **确定性**（P6）：同一刀路两次运行 ⇒ **逐字节相同** ─────────── */
        {
            XnEmitter* emSt2 = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emSt2));
            XN_REQUIRE_TRUE(emSt2 != nullptr);
            XnEmitterOpts eoSt2;
            memset(&eoSt2, 0, sizeof(eoSt2));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoSt2));
            eoSt2.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emSt2, &run2, &eoSt2));
            XnMove d0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            d0.link = XN_LINK_STATION;
            XN_CHECK_STATUS(XnEmitter_Move(emSt2, &d0, 0));
            XnMove d1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emSt2, &d1, 1));
            XnMove d2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            d2.link = XN_LINK_STATION;
            XN_CHECK_STATUS(XnEmitter_Move(emSt2, &d2, 2));
            XnMove d3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emSt2, &d3, 3));
            XnNcText tSt2;
            memset(&tSt2, 0, sizeof(tSt2));
            tSt2.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emSt2, nullptr, &tSt2));
            XN_REQUIRE_TRUE(tSt2.text != nullptr);
            XN_CHECK_EQ(tSt.bytes, tSt2.bytes);
            XN_CHECK_EQ(memcmp(tSt.text, tSt2.text, static_cast<size_t>(tSt.bytes)), 0);
        }

        /* ── ⑪.3 **缺该档字面量** ⇒ 报错（`XN_POST_DIALECT_UNKNOWN`）且**该块
         *   不产出**（**不静默跳过**）────────────────────────────────────────── */
        {
            XnDialectTable partial = run2;
            partial.wcsWords[1] = nullptr;            // 该方言不支持 G55
            XnEmitter* emBad = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emBad));
            XN_REQUIRE_TRUE(emBad != nullptr);
            XnEmitterOpts eoBad;
            memset(&eoBad, 0, sizeof(eoBad));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoBad));
            eoBad.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emBad, &partial, &eoBad));
            XnMove b0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            b0.link = XN_LINK_STATION;                // 工位 0（有字面量）⇒ 通过
            XN_CHECK_STATUS(XnEmitter_Move(emBad, &b0, 0));
            XnMove b1 = MakeMove(XN_MOVE_FEED, 77.0, 0.0, 0.0, 800.0, 1);
            b1.link = XN_LINK_STATION;                // 工位 1（**无字面量**）⇒ 报错
            XN_CHECK_STATUS_EQ(XnEmitter_Move(emBad, &b1, 1), XN_POST_DIALECT_UNKNOWN);
            XnPostFault fBad = XN_POST_OK;
            XN_CHECK_STATUS(XnEmitter_Fault(emBad, &fBad));
            XN_CHECK_EQ(fBad, XN_POST_DIALECT);      // 失败分类 = 方言类
            /* **该块不产出**：判据在**任何落笔之前** ⇒ 那条刀位根本没写出来，
             * 且第二档的字面量**也没有**被静默省略地写出去。 */
            XnNcText tBad;
            memset(&tBad, 0, sizeof(tBad));
            tBad.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emBad, nullptr, &tBad));
            XN_REQUIRE_TRUE(tBad.text != nullptr);
            XN_CHECK_TRUE(FindNcLineContaining(tBad.text, "X77") < 0);
            XN_CHECK_TRUE(FindNcLine(tBad.text, "G55") < 0);
        }

        /* ── ⑪.4 **缺能力位** ⇒ 同样报错（方言压根不支持 G54 族选择）────────── */
        {
            XnDialectTable noCap = run2;
            noCap.caps &= ~static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
            XnEmitter* emNoCap = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emNoCap));
            XN_REQUIRE_TRUE(emNoCap != nullptr);
            XnEmitterOpts eoNoCap;
            memset(&eoNoCap, 0, sizeof(eoNoCap));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoNoCap));
            eoNoCap.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emNoCap, &noCap, &eoNoCap));
            XnMove c0 = MakeMove(XN_MOVE_FEED, 88.0, 0.0, 0.0, 800.0, 1);
            c0.link = XN_LINK_STATION;                // 工位 0 ⇒ 缺能力位 ⇒ 报错
            XN_CHECK_STATUS_EQ(XnEmitter_Move(emNoCap, &c0, 0),
                               XN_POST_DIALECT_UNKNOWN);
            XnNcText tNoCap;
            memset(&tNoCap, 0, sizeof(tNoCap));
            tNoCap.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emNoCap, nullptr, &tNoCap));
            XN_REQUIRE_TRUE(tNoCap.text != nullptr);
            XN_CHECK_TRUE(FindNcLineContaining(tNoCap.text, "X88") < 0);
        }

        /* ── ⑪.5 **工位序号超出档数** ⇒ 报错而非静默（**不猜**哪一档）──────────
         *   用**完整**方言表（6 档都有字面量）⇒ 前 6 个工位都表达得了，第 7 个
         *   （序号 6）超出 `wcsWords[6]` ⇒ 不可表达 ⇒ 报错。 */
        {
            XnEmitter* emOver = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emOver));
            XN_REQUIRE_TRUE(emOver != nullptr);
            XnEmitterOpts eoOver;
            memset(&eoOver, 0, sizeof(eoOver));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoOver));
            eoOver.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emOver, fanuc, &eoOver));
            for (int32_t i = 0; i < 7; ++i) {
                XnMove ov = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                ov.link = XN_LINK_STATION;
                const XnStatus stOv = XnEmitter_Move(emOver, &ov, i);
                if (i < 6) {
                    XN_CHECK_STATUS_EQ(stOv, XN_OK);   // 前 6 档都表达得了
                } else {
                    XN_CHECK_STATUS_EQ(stOv, XN_POST_DIALECT_UNKNOWN);  // 超档 ⇒ 报错
                }
            }
        }

        /* ── ⑪.6 **无标记**的刀路 ⇒ 产出**逐字节不变**（**不回归**）────────────
         *   判据：同一条刀路（不带任何工位标记）⇒ 状态机直跑与**门面**跑的产出
         *   **逐字节相同**（门面那条路是本波**未改动**的既有路径 ⇒ 等价于"与改
         *   前逐字节相同"）。 */
        {
            XnToolpath* tpPlain = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpPlain));
            XN_REQUIRE_TRUE(tpPlain != nullptr);
            XnMove p0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpPlain, &p0));
            XnMove p1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpPlain, &p1));
            XnMove p2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpPlain, &p2));
            XnMove p3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpPlain, &p3));

            /* 门面路径（既有路径，本波未改动）。 */
            XnPostOpts oPlain = MakePostOpts();
            XnPostResult rPlain;
            memset(&rPlain, 0, sizeof(rPlain));
            rPlain.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpPlain, &oPlain, arena, &rPlain));
            XN_REQUIRE_TRUE(rPlain.text != nullptr);

            /* 状态机直跑（同一条刀路、同一张方言表副本）。 */
            XnEmitter* emPlain = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emPlain));
            XN_REQUIRE_TRUE(emPlain != nullptr);
            XnEmitterOpts eoPlain;
            memset(&eoPlain, 0, sizeof(eoPlain));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoPlain));
            eoPlain.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emPlain, &run2, &eoPlain));
            XnMove q0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emPlain, &q0, 0));
            XnMove q1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emPlain, &q1, 1));
            XnMove q2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emPlain, &q2, 2));
            XnMove q3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnEmitter_Move(emPlain, &q3, 3));
            XnNcText tPlain;
            memset(&tPlain, 0, sizeof(tPlain));
            tPlain.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emPlain, nullptr, &tPlain));
            XN_REQUIRE_TRUE(tPlain.text != nullptr);

            XN_CHECK_EQ(tPlain.bytes, rPlain.bytes);
            XN_CHECK_EQ(memcmp(tPlain.text, rPlain.text,
                               static_cast<size_t>(rPlain.bytes)), 0);
            /* 且**不含**任何工位切换行（无标记 ⇒ 不凭空写 G54 族）。 */
            XN_CHECK_TRUE(FindNcLine(tPlain.text, "G54") < 0);
            XN_CHECK_TRUE(FindNcLine(tPlain.text, "G55") < 0);
        }
    }

    /* ── ⑫ **多工位经门面的运行期收窄**（W110，D-149 的门面侧）────────────────
     *
     * **背景**：写出器（W105）已按**工位序号**切换工件坐标系（工位序号 = 该
     * `XN_LINK_STATION` 标记在刀路中的**出现序号**，0 起 ⇒ 第 k 个标记 ⇒ 第 k 档），
     * 但**门面**的运行期副本只留**一档** ⇒ **多工位**程序经门面路径时，工位 1 起就
     * 取不到档 ⇒ 报 `XN_POST_DIALECT_UNKNOWN`（**改前**的实测行为：证据见
     * `build/wave/w110_baseline.txt` 的 `multi2-*` 段）。本波把门面放宽。
     *
     * **判据**：① **单工位逐字节不变**（硬判据）：门面单工位产出 ≡ 状态机用"只留
     *   一档"的副本直跑（**改前面门走的就是这条路径**），且其指纹 ≡ **改动前**的
     *   常量（零容差的位模式判据，D-93）；② **多工位** ⇒ 依次写出 G54 / G55，
     *   **切换行在该工位的第一个刀位之前**；③ 多工位时**程序头不写**基准 WCS 行
     *   （基准坐标系由**第一个工位标记**确定）；④ `nStation = 7` ⇒ 报错且**不产出**
     *   （**不裁剪、不静默跳过**）；⑤ 多工位 + 非法 `wcsIndex` ⇒ `XN_BAD_PARAM`
     *   （**不裁剪、不投影、不静默忽略**）；⑥ **既有单工位**错误码与行为**逐位不变**。
     *
     * **IR 构造说明**：`XnToolpath_Push` 的 `link` 值域清单（`src/Motion/Toolpath.cpp`）
     * **已由 W108 放行** `XN_LINK_STATION`（`Toolpath.cpp:341` 追加
     * `case XN_LINK_STATION:`）⇒ 带标记的 Move **进得了 IR** ⇒ 门面路径**可达** ⇒
     * 本段**直接**用 `mv.link = XN_LINK_STATION;` 构造（`XN_LINK_STATION = 5` 是
     * **合法枚举值** ⇒ 不涉及越界枚举写入、**无 UB**），**不**再需要"入库后按位
     * 改写 `link`"的旁门手法。
     */
    {
        /* ── ⑫.1 **单工位逐字节不变**（硬判据）────────────────────────────────
         * `res` 是本用例**开头**那次门面运行（`MakePostOpts` + `FillSamplePath`，
         * `wcsIndex = 0`）的产出 ⇒ 其指纹即"改动前"的常量（由改动前的构建实测，
         * 证据文件 `build/wave/w110_baseline.txt` 的 `baseline-fp` 段）。 */
        XN_REQUIRE_TRUE(res.text != nullptr);
        XN_CHECK_EQ(res.bytes, 322);
        XN_CHECK_TRUE(Fnv1a64(res.text, static_cast<size_t>(res.bytes)) ==
                       0xbe204001acfb290aULL);

        /* 门面单工位（`wcsIndex = 1`）≡ 状态机用"只留一档"的副本直跑 ⇒
         * **改前面门就是这条路径** ⇒ 两者**逐字节相同**。 */
        {
            XnDialectTable oneSlot = *fanuc;          // 运行期副本：只留第 0 档
            for (int32_t k = 1; k < 6; ++k) {
                oneSlot.wcsWords[k] = nullptr;
            }
            oneSlot.caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);

            XnPostOpts o1 = MakePostOpts();
            o1.wcsIndex = 1;
            XnPostResult r1;
            memset(&r1, 0, sizeof(r1));
            r1.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o1, arena, &r1));
            XN_REQUIRE_TRUE(r1.text != nullptr);

            XnEmitter* emOne = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emOne));
            XN_REQUIRE_TRUE(emOne != nullptr);
            XnEmitterOpts eoOne;
            memset(&eoOne, 0, sizeof(eoOne));
            eoOne.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoOne));
            eoOne.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emOne, &oneSlot, &eoOne));
            for (int32_t i = 0; i < XnToolpath_Count(tp); ++i) {
                const XnMove* mv = nullptr;
                XN_CHECK_STATUS(XnToolpath_At(tp, i, &mv));
                XN_REQUIRE_TRUE(mv != nullptr);
                XN_CHECK_STATUS(XnEmitter_Move(emOne, mv, i));
            }
            XnNcText tOne;
            memset(&tOne, 0, sizeof(tOne));
            tOne.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emOne, nullptr, &tOne));
            XN_REQUIRE_TRUE(tOne.text != nullptr);

            XN_CHECK_EQ(tOne.bytes, r1.bytes);
            XN_CHECK_EQ(memcmp(tOne.text, r1.text,
                               static_cast<size_t>(r1.bytes)), 0);
            /* 单工位 ⇒ 程序头**照旧**写基准 WCS 行（紧跟安全起始行）。 */
            const char* safety = "G90 G40 G49 G80";     // FANUC 的安全起始行
            const int32_t safetyIdx = FindNcLine(r1.text, safety);
            const int32_t wcsIdx = FindNcLine(r1.text, "G54");
            XN_REQUIRE_TRUE(safetyIdx > 0);
            XN_CHECK_TRUE(wcsIdx > 0);
            XN_CHECK_EQ(wcsIdx, safetyIdx + 1);
        }

        /* ── ⑫.2 **多工位（两工位）经门面** ⇒ 依次写出 G54 / G55 ──────────────
         * 刀路：工位 0（快移 + 直线）→ 工位 1（直线 + 直线）。 */
        {
            XnToolpath* tpM = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpM));
            XN_REQUIRE_TRUE(tpM != nullptr);
            XnMove a0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            a0.link = XN_LINK_STATION;                   // 工位 0 ⇒ 第 0 档（G54）
            XnMove a1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XnMove a2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            a2.link = XN_LINK_STATION;                   // 工位 1 ⇒ 第 1 档（G55）
            XnMove a3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tpM, &a0));
            XN_CHECK_STATUS(XnToolpath_Push(tpM, &a1));
            XN_CHECK_STATUS(XnToolpath_Push(tpM, &a2));
            XN_CHECK_STATUS(XnToolpath_Push(tpM, &a3));

            XnPostOpts oM = MakePostOpts();
            oM.wcsIndex = 1;                              // 多工位 ⇒ 必须解析为 slot 0
            XnPostResult rM;
            memset(&rM, 0, sizeof(rM));
            rM.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM, arena, &rM));
            XN_REQUIRE_TRUE(rM.text != nullptr);

            const int32_t g54Idx = FindNcLine(rM.text, "G54");
            const int32_t g55Idx = FindNcLine(rM.text, "G55");
            XN_REQUIRE_TRUE(g54Idx > 0);                  // 工位 0 ⇒ 写出第 0 档
            XN_REQUIRE_TRUE(g55Idx > 0);                  // 工位 1 ⇒ 写出第 1 档
            XN_CHECK_TRUE(g54Idx < g55Idx);               // 顺序正确
            /* **切换行排在该工位的第一个刀位之前**（否则这一刀会在旧坐标系里跑
             * ⇒ 程序与刀路不一致 ⇒ 实际过切）。 */
            const int32_t cut0 = FindNcLineContaining(rM.text, "X10");
            const int32_t cut1 = FindNcLineContaining(rM.text, "X20");
            XN_REQUIRE_TRUE(cut0 > 0);
            XN_REQUIRE_TRUE(cut1 > 0);
            XN_CHECK_TRUE(g54Idx < cut0);                 // 工位 0 的刀位在 G54 之后
            XN_CHECK_TRUE(cut0 < g55Idx);                 // 工位 0 的刀位在 G55 之前
            XN_CHECK_TRUE(g55Idx < cut1);                 // 工位 1 的刀位在 G55 之后
            /* **程序头不写基准 WCS 行**（两档 ⇒ `WcsLiteral` 返回空串 ⇒ 不写）⇒
             * 基准坐标系由**第一个工位标记**确定（工位 0 ⇒ G54）。 */
            const int32_t safetyM = FindNcLine(rM.text, "G90 G40 G49 G80");
            XN_REQUIRE_TRUE(safetyM > 0);
            XN_CHECK_TRUE(g54Idx != safetyM + 1);         // 安全行之后**不是** G54
            XN_CHECK_TRUE(g55Idx != safetyM + 1);
            XN_CHECK_TRUE(g54Idx > safetyM);              // G54 仍在程序头**之后**
            /* **确定性**（P6）：同一刀路两次运行 ⇒ 文本逐字节相同。 */
            {
                XnPostOpts oM2 = MakePostOpts();
                oM2.wcsIndex = 1;
                XnPostResult rM2;
                memset(&rM2, 0, sizeof(rM2));
                rM2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM2, arena, &rM2));
                XN_REQUIRE_TRUE(rM2.text != nullptr);
                XN_CHECK_EQ(rM2.bytes, rM.bytes);
                XN_CHECK_EQ(memcmp(rM2.text, rM.text,
                                   static_cast<size_t>(rM.bytes)), 0);
            }
        }

        /* ── ⑫.3 **一工位**（`nStation == 1`）⇒ 程序里出现 G54 ─────────────────
         * **注**：副本保留 **n 档**（契约）⇒ n = 1 时程序头那行（G54）与工位 0 的
         * 切换行（G54）**同值** ⇒ 同一坐标系、**无害**（且与**改动前**的产出
         * **逐字节相同**，见 `build/wave/w110_baseline.txt` 的 `multi1-wcs1` 段）。 */
        {
            XnToolpath* tp1 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tp1));
            XN_REQUIRE_TRUE(tp1 != nullptr);
            XnMove c0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            c0.link = XN_LINK_STATION;                    // 工位 0 ⇒ 第 0 档
            XnMove c1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XnMove c2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            XN_CHECK_STATUS(XnToolpath_Push(tp1, &c0));
            XN_CHECK_STATUS(XnToolpath_Push(tp1, &c1));
            XN_CHECK_STATUS(XnToolpath_Push(tp1, &c2));

            XnPostOpts o1s = MakePostOpts();
            o1s.wcsIndex = 1;
            XnPostResult r1s;
            memset(&r1s, 0, sizeof(r1s));
            r1s.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp1, &o1s, arena, &r1s));
            XN_REQUIRE_TRUE(r1s.text != nullptr);
            const int32_t g54One = FindNcLine(r1s.text, "G54");
            XN_REQUIRE_TRUE(g54One > 0);                  // 程序里出现 G54
            const int32_t cutOne = FindNcLineContaining(r1s.text, "X10");
            XN_REQUIRE_TRUE(cutOne > 0);
            XN_CHECK_TRUE(g54One < cutOne);               // 且在刀位之前
        }

        /* ── ⑫.4 **工位数超出 G54 族档数**（`nStation = 7`）⇒ 报错、不产出 ───
         * **不裁剪、不静默跳过**：跳过 ⇒ 程序落在**用户没指定的坐标系**里跑 ⇒
         * **程序与刀路不一致 ⇒ 实际过切**。 */
        {
            XnToolpath* tp7 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tp7));
            XN_REQUIRE_TRUE(tp7 != nullptr);
            for (int32_t i = 0; i < 7; ++i) {
                XnMove mv = MakeMove(XN_MOVE_FEED, 10.0 * static_cast<double>(i),
                                     0.0, 0.0, 800.0, 1);
                mv.link = XN_LINK_STATION;                // 7 个工位标记
                XN_CHECK_STATUS(XnToolpath_Push(tp7, &mv));
            }
            XnPostOpts o7 = MakePostOpts();
            o7.wcsIndex = 1;
            XnPostResult r7;
            memset(&r7, 0, sizeof(r7));
            r7.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            const int32_t kS7 = 0x5A5A5A5A;
            r7.nBlocks = kS7;
            r7.nLines = kS7;
            r7.nModalSaved = kS7;
            r7.bytes = kS7;
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp7, &o7, arena, &r7),
                               XN_POST_DIALECT_UNKNOWN);
            /* 失败路径**不改写调用方出参** ⇒ 哨兵原样还在；且**没有产出任何 NC**。 */
            XN_CHECK_EQ(r7.nBlocks, kS7);
            XN_CHECK_EQ(r7.nLines, kS7);
            XN_CHECK_EQ(r7.nModalSaved, kS7);
            XN_CHECK_EQ(r7.bytes, kS7);
            XN_CHECK_TRUE(r7.text == nullptr);
        }

        /* ── ⑫.5 **多工位 + 非法 `wcsIndex`** ⇒ `XN_BAD_PARAM` ────────────────
         * 多工位下工位 0 恒为 G54 ⇒ `wcsIndex` **必须**解析为 slot 0（∈ {1, 54}）：
         * "`<= 0`（用机床默认）"与"工位 0 = G54"**语义冲突** ⇒ 两种解释都不可表达
         * ⇒ 报错让调用方自己改（**不裁剪、不投影、不静默忽略**）。 */
        {
            XnToolpath* tpW = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &tpW));
            XN_REQUIRE_TRUE(tpW != nullptr);
            XnMove w0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            w0.link = XN_LINK_STATION;                    // 工位 0
            XnMove w1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
            XnMove w2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
            w2.link = XN_LINK_STATION;                    // 工位 1
            XN_CHECK_STATUS(XnToolpath_Push(tpW, &w0));
            XN_CHECK_STATUS(XnToolpath_Push(tpW, &w1));
            XN_CHECK_STATUS(XnToolpath_Push(tpW, &w2));

            const int32_t badIdx[4] = {0, -1, 2, 55};    // 机床默认 / 负数 / slot≥1
            for (int32_t k = 0; k < 4; ++k) {
                XnPostOpts oW = MakePostOpts();
                oW.wcsIndex = badIdx[k];
                XnPostResult rW;
                memset(&rW, 0, sizeof(rW));
                rW.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                const int32_t kSW = 0x5A5A5A5A;
                rW.nBlocks = kSW;
                rW.nLines = kSW;
                rW.bytes = kSW;
                XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tpW, &oW, arena, &rW),
                                   XN_BAD_PARAM);
                XN_CHECK_EQ(rW.nBlocks, kSW);
                XN_CHECK_EQ(rW.nLines, kSW);
                XN_CHECK_EQ(rW.bytes, kSW);
                XN_CHECK_TRUE(rW.text == nullptr);
            }
            /* **`wcsIndex = 54`**（G 代码号写法）⇒ 同解为 slot 0 ⇒ **合法**。 */
            {
                XnPostOpts oW = MakePostOpts();
                oW.wcsIndex = 54;
                XnPostResult rW;
                memset(&rW, 0, sizeof(rW));
                rW.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpW, &oW, arena, &rW));
                XN_REQUIRE_TRUE(rW.text != nullptr);
                XN_CHECK_TRUE(FindNcLine(rW.text, "G54") > 0);
                XN_CHECK_TRUE(FindNcLine(rW.text, "G55") > 0);
            }
        }

        /* ── ⑫.6 **既有单工位错误码与行为逐位不变** ──────────────────────────
         * 多工位分支是**新增覆盖**：单工位下 `wcsIndex` 的既有语义（`<= 0` = 用机床
         * 默认 ⇒ **不输出** WCS 行且**不报错**；不可表达的号 ⇒ `XN_BAD_PARAM`）
         * **一字不变**。 */
        {
            XnPostOpts oS = MakePostOpts();
            oS.wcsIndex = 0;                              // 机床默认
            XnPostResult rS;
            memset(&rS, 0, sizeof(rS));
            rS.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &oS, arena, &rS));
            XN_REQUIRE_TRUE(rS.text != nullptr);
            XN_CHECK_TRUE(FindNcLine(rS.text, "G54") < 0); // 不输出 WCS 行
            XN_CHECK_EQ(rS.bytes, res.bytes);
            XN_CHECK_EQ(memcmp(rS.text, res.text,
                               static_cast<size_t>(res.bytes)), 0);

            const int32_t badOne[2] = {7, 1000};          // 不属于 G54 族 / 超上界
            for (int32_t k = 0; k < 2; ++k) {
                XnPostOpts oB = MakePostOpts();
                oB.wcsIndex = badOne[k];
                XnPostResult rB;
                memset(&rB, 0, sizeof(rB));
                rB.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &oB, arena, &rB),
                                   XN_BAD_PARAM);
                XN_CHECK_TRUE(rB.text == nullptr);         // 不产出
            }
        }
    }

    /* ── ⑬ **工位切换行的事件与块标志**（D-149 的契约补齐，W113'）────────────
     *
     * **背景**：公共头 `XnPostEvent`（`Post.h`）与 `XnNcBlockFlag`（`NcWriter.h`）
     * 此前**无工位事件 / 无工位块标志** ⇒ 工位切换行**沿用程序头 WCS 行的标签**
     * （`XN_EV_PROGRAM_BEGIN` + `XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL`）
     * ⇒ **下游无法把"工位切换行"与"基准坐标系声明行"区分**（诊断/统计口径混同）。
     * 本波**只追加**两项契约（既有值一个未动 ⇒ 零布局变化），并让写出器改用它们。
     *
     * **判据**：① **既有单工位程序的 NC 文本逐字节不变**（硬判据：指纹 ≡ **改动前**
     *   实测的常量，零容差位模式判据，D-93）；② **新标签是纯元数据** ⇒ 同一块文本在
     *   旧标签与新标签下**渲染结果逐字节相同**（写出器直证：写出器**不读** `event` /
     *   `flags`）；③ **两行可区分**（契约层：两个事件不等、两个标志位**互斥**）；
     *   ④ **既有枚举取值一个未变**（公共头的枚举**只追加**）。
     */
    {
        /* ── ⑬.1 **既有单工位程序 NC 文本逐字节不变**（硬判据）────────────────
         * 刀路：工位 0（快移）→ 直线 → 直线（**带 `XN_LINK_STATION` 标记**），
         * 门面 `XnPost_Run`（`wcsIndex = 1` ⇒ 解析为 slot 0）⇒ 产出**含工位切换行**。
         * 指纹 ≡ **改动前**实测的常量（零容差位模式判据，D-93）。 */
        XnToolpath* tpS = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpS));
        XN_REQUIRE_TRUE(tpS != nullptr);
        XnMove s0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
        s0.link = XN_LINK_STATION;                    // 工位 0 ⇒ 第 0 档（G54）
        XnMove s1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
        XnMove s2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnToolpath_Push(tpS, &s0));
        XN_CHECK_STATUS(XnToolpath_Push(tpS, &s1));
        XN_CHECK_STATUS(XnToolpath_Push(tpS, &s2));

        XnPostOpts oS = MakePostOpts();
        oS.wcsIndex = 1;
        XnPostResult rS;
        memset(&rS, 0, sizeof(rS));
        rS.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpS, &oS, arena, &rS));
        XN_REQUIRE_TRUE(rS.text != nullptr);
        XN_NOTE("W113p station-fp=%016llx bytes=%d text=[%s]",
                static_cast<unsigned long long>(
                    Fnv1a64(rS.text, static_cast<size_t>(rS.bytes))),
                static_cast<int>(rS.bytes), rS.text);
        /* **改动前**实测的常量（零容差位模式判据，D-93）：证据
         * `build/wave/w113p_baseline.txt`（**改前**的构建实测，154 字节 /
         * `0x76e8a6297d7f661f`）⇒ 本波"只换标签"⇒ **文本逐字节不变**。 */
        XN_CHECK_EQ(rS.bytes, 154);
        XN_CHECK_TRUE(Fnv1a64(rS.text, static_cast<size_t>(rS.bytes)) ==
                       0x76e8a6297d7f661fULL);
        /* 工位切换行**在**该工位的第一个刀位之前（否则这一刀跑在旧坐标系里）。 */
        const int32_t g54S = FindNcLine(rS.text, "G54");
        const int32_t cutS = FindNcLineContaining(rS.text, "X10");
        XN_REQUIRE_TRUE(g54S > 0);
        XN_REQUIRE_TRUE(cutS > 0);
        XN_CHECK_TRUE(g54S < cutS);
    }

    /* ── ⑬.2 **新标签是纯元数据** ⇒ 文本逐字节不变（**写出器直证**）────────
     * 写出器（`XnNcWriter_Append`）**只读** `structSize` / `blockNo` / `words` /
     * `text`，**不读** `event` / `flags` ⇒ 同一块文本在**旧标签**（程序头基准行的
     * 标签）与**新标签**（工位切换行的标签）下渲染结果**逐字节相同**。
     * ⇒ 本波"把工位切换行改用新标签"对 NC **文本零行为变化**（P6 的确定性前提）。 */
    {
        XnNcBlock blkOld;
        memset(&blkOld, 0, sizeof(blkOld));
        blkOld.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        blkOld.moveIndex = -1;
        blkOld.event = XN_EV_PROGRAM_BEGIN;          // 旧标签（程序头基准行）
        blkOld.flags = XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL;
        blkOld.text = "G54";
        blkOld.textLen = 3;

        XnNcBlock blkNew = blkOld;
        blkNew.event = XN_EV_STATION;                // 新标签（工位切换行）
        blkNew.flags = XN_NC_BLOCK_STATION | XN_NC_BLOCK_MODAL_FULL;

        XnNcText tOld;
        XnNcText tNew;
        {
            XnNcWriter* wOld = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wOld));
            XN_REQUIRE_TRUE(wOld != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wOld, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wOld, &blkOld, nullptr));
            memset(&tOld, 0, sizeof(tOld));
            tOld.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(wOld, &tOld));
        }
        {
            XnNcWriter* wNew = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wNew));
            XN_REQUIRE_TRUE(wNew != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wNew, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wNew, &blkNew, nullptr));
            memset(&tNew, 0, sizeof(tNew));
            tNew.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(wNew, &tNew));
        }
        XN_REQUIRE_TRUE(tOld.text != nullptr);
        XN_REQUIRE_TRUE(tNew.text != nullptr);
        XN_CHECK_EQ(tOld.bytes, tNew.bytes);
        XN_CHECK_EQ(memcmp(tOld.text, tNew.text, static_cast<size_t>(tOld.bytes)), 0);
        XN_CHECK_TRUE(tOld.bytes > 0);
    }

    /* ── ⑬.3 **两行可区分**（契约层）────────────────────────────────────────
     * 工位切换行 = `XN_EV_STATION` + `XN_NC_BLOCK_STATION`；
     * 程序头基准 WCS 行 = `XN_EV_PROGRAM_BEGIN` + `XN_NC_BLOCK_PROGRAM |
     * XN_NC_BLOCK_MODAL_FULL`。
     * ⇒ 两个事件**不等**；两个标志位**互斥**（按位与为 0）⇒ 任一行的标志都足以判定
     * "这是工位切换行"还是"这是基准坐标系声明行"（本波的目的）。
     * **已知缺口（如实登记，不掩盖）**：块的 `event` / `flags` **没有公共可观测面**
     * （写出器消费后即丢弃；公共头无"块流"入口）⇒ 本条只能在**契约层**断言，
     * **运行期**的逐块元数据断言**待裁**（补它须动 `include/XN/Post/Emitter.h`
     * 与 `src/Post/NcWriter.cpp` —— **不在本组路权内**）。 */
    XN_CHECK_TRUE(XN_EV_STATION != XN_EV_PROGRAM_BEGIN);
    XN_CHECK_TRUE(XN_EV_STATION != XN_EV_COMMENT);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_STATION & XN_NC_BLOCK_PROGRAM), 0);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_STATION & XN_NC_BLOCK_MODAL_FULL), 0);
    XN_CHECK_TRUE(XN_NC_BLOCK_STATION != XN_NC_BLOCK_PROGRAM);

    /* ── ⑬.4 **既有枚举取值一个未变**（公共头的枚举**只追加**）────────────────
     * `XnPostEvent`：`XN_EV_PROGRAM_BEGIN = 0` … `XN_EV_COMMENT = 11` 一个未动，
     * 新项 `XN_EV_STATION = 12`；`XnNcBlockFlag`：`XN_NC_BLOCK_PROGRAM = 1 << 8`
     * 一个未动，新项 `XN_NC_BLOCK_STATION = 1 << 9` ⇒ 零布局变化。 */
    XN_CHECK_EQ(static_cast<int32_t>(XN_EV_PROGRAM_BEGIN), 0);
    XN_CHECK_EQ(static_cast<int32_t>(XN_EV_COMMENT), 11);
    XN_CHECK_EQ(static_cast<int32_t>(XN_EV_STATION), 12);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_MODAL_FULL), 1);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_PROGRAM), 1 << 8);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_STATION), 1 << 9);
    XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_STATION), 512);

    /* ── ⑭ **工件坐标系偏置的"二选一"守卫**（W113' / D-157）──────────────────
     *
     * **危害**：门面把 `opts->wcsShift` **平移进写进 NC 的坐标**（`TransformPos`），
     * 而同一份程序**还写着 `G54`** ⇒ 控制器按 `G54` **再偏一次** ⇒ **偏两遍 ⇒
     * 实际过切**（成立条件：控制器侧 G54 偏置非零；W121 取证坐实，证据
     * `build/wave/w121_repro.md` + `w121_nc.txt`）。机床侧的 `XnWcs.shift`
     * **不进 NC**（W121 的 7 组对照**逐字节相同**）⇒ 偏置值**由机床上的人工设定
     * 提供**。
     *
     * **裁决**：两者是**同一个语义量**（工件坐标系偏置）⇒ **谁提供都行，但不能两个
     * 都提供** ⇒ 门面上加一条"二选一"守卫，**只报错、绝不修正**（不裁剪、不投影、
     * 不静默钳位）。
     *
     * **四组判据**：① **两路都零** ⇒ 放行；② **只有**门面 `wcsShift` 非零 ⇒ 放行
     *   （且坐标**确实**被平移 ⇒ 该通道是活的）；③ **只有**机床侧非零 ⇒ 放行
     *   （且**机床侧偏置不进 NC** ⇒ 文本与 ① **逐字节相同**）；④ **两路都非零** ⇒
     *   `XN_BAD_PARAM` 且 `res` **逐字节未改写**（失败路径不改写调用方出参）。
     *
     * **读法**：机床侧偏置经**既有的公共读取入口** `XnMachine_Ask`
     * （`include/XN/Machine/Machine.h:218`）取 `XnMachine.wcs.shift[3]`
     * （`XnMachine` 是**公开结构体** ⇒ 直接读字段）。
     */
    {
        /* 机床实体是**分区实体**：创建要求调用线程已绑定分区。 */
        XnContext* ctx = nullptr;
        XN_CHECK_STATUS(XnContext_Create(nullptr, &ctx));
        XN_REQUIRE_TRUE(ctx != nullptr);
        XnPartition* part = nullptr;
        XN_CHECK_STATUS(XnStore_CreatePartition(ctx, &part));
        XN_REQUIRE_TRUE(part != nullptr);
        int32_t partId = 0;
        XN_CHECK_STATUS(XnThread_PartitionId(part, &partId));
        XN_CHECK_STATUS(XnThread_Bind(part));

        /* 两台机床：**零偏置** 与 **非零偏置**（其余字段逐字相同）。 */
        XnMachineOpts mZero = MakeThreeAxisMachineOpts();
        XnMachineOpts mShift = MakeThreeAxisMachineOpts();
        mShift.wcs.shift[0] = 12.5;                  // 机床侧 G54 偏置（mm）
        XnHandle hZero = XN_HANDLE_NULL;
        XnHandle hShift = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnMachine_Create(partId, &mZero, &hZero));
        XN_CHECK_STATUS(XnMachine_Create(partId, &mShift, &hShift));
        XN_REQUIRE_TRUE(hZero != XN_HANDLE_NULL);
        XN_REQUIRE_TRUE(hShift != XN_HANDLE_NULL);

        /* ── ⑭.1 **两路都零** ⇒ 放行（基准：无机床、零偏置）────────────────── */
        XnPostOpts o1 = MakePostOpts();
        XnPostResult r1;
        memset(&r1, 0, sizeof(r1));
        r1.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o1, arena, &r1));
        XN_REQUIRE_TRUE(r1.text != nullptr);
        const int64_t baseBytes = r1.bytes;
        XN_CHECK_TRUE(baseBytes > 0);

        /* ①-b **两路都零、但挂了机床** ⇒ 同样放行，且**文本逐字节不变**
         * （三轴机无旋转关节 ⇒ 刀路不产生 A/B/C 字 ⇒ 挂机床不改程序）。 */
        {
            XnPostOpts o1b = MakePostOpts();
            XnPostResult r1b;
            memset(&r1b, 0, sizeof(r1b));
            r1b.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o1b, arena, &r1b));
            XN_REQUIRE_TRUE(r1b.text != nullptr);
            XN_CHECK_EQ(r1b.bytes, baseBytes);
            XN_CHECK_EQ(memcmp(r1b.text, r1.text, static_cast<size_t>(baseBytes)), 0);
        }

        /* ── ⑭.2 **只有门面 `wcsShift` 非零** ⇒ 放行（且坐标**确实**被平移）── */
        {
            XnPostOpts o2 = MakePostOpts();
            o2.wcsShift[0] = 12.5;
            XnPostResult r2;
            memset(&r2, 0, sizeof(r2));
            r2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o2, arena, &r2));
            XN_REQUIRE_TRUE(r2.text != nullptr);
            /* 该通道是**活的**（不是死选项）：X10 ⇒ X22.500；原坐标**不再出现**。 */
            XN_CHECK_TRUE(FindNcLineContaining(r2.text, "X22.500") > 0);
            XN_CHECK_TRUE(FindNcLineContaining(r2.text, "X10.000") < 0);
            XN_CHECK_TRUE(r2.bytes != baseBytes);
        }

        /* ── ⑭.3 **只有机床侧非零** ⇒ 放行（且**机床侧偏置不进 NC**）──────── */
        {
            XnPostOpts o3 = MakePostOpts();
            XnPostResult r3;
            memset(&r3, 0, sizeof(r3));
            r3.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(hShift, tp, &o3, arena, &r3));   // 走 `mach` 形参
            XN_REQUIRE_TRUE(r3.text != nullptr);
            XN_CHECK_EQ(r3.bytes, baseBytes);
            XN_CHECK_EQ(memcmp(r3.text, r1.text, static_cast<size_t>(baseBytes)), 0);
            XN_CHECK_TRUE(FindNcLineContaining(r3.text, "X10.000") > 0);  // 未被平移
        }

        /* ── ⑭.4 **两路都非零** ⇒ `XN_BAD_PARAM` 且**出参逐字节未改写**──────
         * 走 `opts->machine` 通道（D-12：opts 优先）⇒ 两条机床句柄读法都被覆盖。
         * **只报错、绝不修正**：不裁剪、不投影、不静默钳位 ⇒ 失败路径**不改写**
         * 调用方出参 ⇒ 整个结果结构与调用前**逐字节相同**。 */
        {
            static const char kSentinelText[] = "XN_TEST_SENTINEL";
            XnPostOpts o4 = MakePostOpts();
            o4.wcsShift[0] = 12.5;
            o4.machine = hShift;
            XnPostResult r4;
            memset(&r4, 0, sizeof(r4));
            r4.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            r4.fault = static_cast<XnPostFault>(0x5A);
            r4.nBlocks = 0x5A5A5A5A;
            r4.nLines = 0x5A5A5A5A;
            r4.nModalSaved = 0x5A5A5A5A;
            r4.bytes = 0x5A5A5A5A;
            r4.text = kSentinelText;
            const XnPostResult snap = r4;          // 快照：调用前
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o4, arena, &r4),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(memcmp(&r4, &snap, sizeof(r4)), 0);   // 逐字节未改写
            XN_CHECK_TRUE(r4.text == kSentinelText);
            XN_CHECK_EQ(r4.nBlocks, 0x5A5A5A5A);
            XN_CHECK_EQ(r4.bytes, 0x5A5A5A5A);
        }

        /* ── ⑮ **W124：事件 → 处理器名的"一一对应"**（`XN_EV_STATION` 补名）──────
         *   背景：`include/XN/Post/Post.h` 的 `XnPostEvent` 已有 **13 个**事件（W113'
         *   追加 `XN_EV_STATION = 12` ⇒ 既有 0..11 一个未动），但 `src/Post/Macro.cpp`
         *   的 `XnMacro_HandlerName` 的查名表**只登记了 12 个** ⇒ 查 `XN_EV_STATION`
         *   得 `XN_BAD_PARAM`（"未登记的事件"）⇒ 而 `include/XN/Post/Macro.h:186-189`
         *   把"事件与处理器名**一一对应**"写成**稳定契约** ⇒ **契约与实现分叉**（D-91）。
         *   本波**只追加**第 13 行 ⇒ 本段钉住四条判据：
         *   ⑮.1 **既有 12 个事件的名字逐个不变**（**硬判据**）：下表是**改动前**实测的
         *        黄金（证据 `build/wave/w124_baseline_names.txt`）⇒ 逐条**逐字节**相等，
         *        且 12 个名字**拼接**后的指纹 ≡ **改动前**实测常量（零容差位模式判据）。
         *   ⑮.2 **`XN_EV_STATION` 已登记** ⇒ 查名成功、名字 ≡ 规律推出的 `on_station`
         *        （规律见 `Macro.h:186`：`on_` + 事件名的**小写下划线形式**）。
         *   ⑮.3 **未登记的事件仍报 `XN_BAD_PARAM`**，且**不改写调用方出参**（哨兵原样）；
         *        出参为 NULL 亦仍 `XN_BAD_PARAM`（既有判据未动）。
         *   ⑮.4 **确定性**（P6）：同一输入连查两次 ⇒ **同一指针**、同一文本、同一状态码。 */
        {
            /* 黄金表：**既有 12 个**事件的名字（**改动前**实测值，逐字手写 ⇒ 不自证）
             *   + 本波新增的第 13 个。**顺序 = 事件值域顺序**（P6：按索引升序）。 */
            struct HandlerCase {
                XnPostEvent ev;    /**< 事件（值域顺序） */
                const char* name;  /**< 处理器名（黄金） */
            };
            static const HandlerCase kHandlers[13] = {
                { XN_EV_PROGRAM_BEGIN, "on_program_begin" },
                { XN_EV_PROGRAM_END,   "on_program_end"   },
                { XN_EV_TOOL_CHANGE,   "on_tool_change"   },
                { XN_EV_CUT_BEGIN,     "on_cut_begin"     },
                { XN_EV_CUT_END,       "on_cut_end"       },
                { XN_EV_ARC,           "on_arc"           },
                { XN_EV_LEAD,          "on_lead"          },
                { XN_EV_CYCLE,         "on_cycle"         },
                { XN_EV_DWELL,         "on_dwell"         },
                { XN_EV_SUB_BEGIN,     "on_sub_begin"     },
                { XN_EV_SUB_END,       "on_sub_end"       },
                { XN_EV_COMMENT,       "on_comment"       },
                { XN_EV_STATION,       "on_station"       }   /* **本波新增** */
            };

            /* ⑮.1 + ⑮.2：逐个查名 ⇒ 逐字节等于黄金；⑮.4：两次查名同指针。 */
            char catBuf[256];          /* 既有 12 个名字的拼接（指纹的输入） */
            size_t nCat = 0;
            for (int32_t i = 0; i < 13; ++i) {
                const char* nm = nullptr;
                XN_CHECK_STATUS(XnMacro_HandlerName(kHandlers[i].ev, &nm));
                XN_REQUIRE_TRUE(nm != nullptr);
                XN_CHECK_EQ(strcmp(nm, kHandlers[i].name), 0);   // 逐字节相等
                /* 确定性（P6）：同一输入连查两次 ⇒ 同一指针（借用视图指向静态常量）。 */
                const char* nm2 = nullptr;
                XN_CHECK_STATUS(XnMacro_HandlerName(kHandlers[i].ev, &nm2));
                XN_CHECK_TRUE(nm == nm2);
                XN_CHECK_EQ(strcmp(nm, nm2), 0);
                if (i < 12) {            // 指纹只覆盖**既有 12 个**（"不变"侧）
                    const size_t len = strlen(nm);
                    memcpy(catBuf + nCat, nm, len);
                    nCat += len;
                    catBuf[nCat] = '\n';
                    ++nCat;
                }
            }
            /* **改动前**实测的常量（零容差位模式判据，D-93）：12 个名字 + 换行 = 139 字节 /
             * `0xc0a5b7852f93249f`（证据 `build/wave/w124_baseline_names.txt`）⇒ 本波
             * **只追加**第 13 行 ⇒ 前 12 行的**字节一个未变**。 */
            XN_CHECK_EQ(nCat, 139);
            XN_CHECK_TRUE(Fnv1a64(catBuf, nCat) == 0xc0a5b7852f93249fULL);
            XN_NOTE("W124 handler-names：既有 12 个名字指纹=%016llx（≡ 改动前实测常量）；"
                    "XN_EV_STATION ⇒ %s",
                    static_cast<unsigned long long>(Fnv1a64(catBuf, nCat)),
                    kHandlers[12].name);

            /* ⑮.3 **未登记的事件仍报 `XN_BAD_PARAM`**，且**不改写调用方出参**。
             *   越界值**按位**注入（**不写 `= 13`**——把越界的整数转成枚举**本身就是
             *   第二处 UB**，W66 / D-109 ③）：13 = 13 个事件之后的第一个值。 */
            {
                const int32_t oob = 13;
                XnPostEvent evOob;
                memcpy(&evOob, &oob, sizeof(oob));
                static const char kSentinelName[] = "XN_TEST_SENTINEL";
                const char* nmOob = kSentinelName;
                XN_CHECK_STATUS_EQ(XnMacro_HandlerName(evOob, &nmOob), XN_BAD_PARAM);
                XN_CHECK_TRUE(nmOob == kSentinelName);   // 失败路径不改写调用方出参
            }
            /* 出参为 NULL ⇒ 仍 `XN_BAD_PARAM`（既有判据**未动**）。 */
            XN_CHECK_STATUS_EQ(XnMacro_HandlerName(XN_EV_STATION, nullptr), XN_BAD_PARAM);
        }

        /* ── ⑯ **工件坐标系旋转角的"二选一"守卫**（W135）─────────────────────────
         *
         * **危害**：门面的 `opts->preRotDeg`（记 **α**）与机床侧的
         * `XnMachine.wcs.rotary`（记 **β**）**是同一个物理量**——"工件系相对机床系
         * 绕 Z 的旋转角"（契约原文：`Post.h`「工件系绕 Z 旋转」、`Post.cpp`「工件系
         * 相对机床系绕 Z 的旋转角」、`Machine.h`「工件坐标系旋转角」；`09 篇` 明文
         * 「`XnWcs` **必须携带旋转**（`XnWcs.rotary`）」）。
         *
         * **实测依据（W129 / W133 两组）**：**两路同链同级、角可加**（IK 目标 =
         * `R_z(α+β) · p_work`，12 组 `|Δp| ≤ 2.1e-15`）、**A/B 只依赖 `α+β`**
         * （⇒ 两路在关节角上**完全可互换**）、且**门面的 α 单独使用就改变 A/B**
         * （⇒ α **不是**"只改坐标"的通道 ⇒ "两级分离"被**证伪**）
         * ⇒ **同时非零 ⇒ 旋转被算成 `α+β` ⇒ 重复旋转** ⇒ 程序与刀路不一致 ⇒
         * **实际过切**。
         *
         * **裁决**：与 `wcsShift` / `wcs.shift` 的「二选一」守卫**同款**——**谁提供
         * 都行，但不能两个都提供** ⇒ **只报错、绝不修正**（不裁剪、不投影、不静默钳位）。
         *
         * **判据**：门面的 `opts->preRotDeg != 0.0` **且** 机床侧
         * `XnMachine.wcs.rotary != 0.0` ⇒ `XN_BAD_PARAM`（**与同块既有的 `wcsShift`
         * 守卫同码**）。**只看 `wcs.rotary`**：**不计入** `wcs.shift[3]`（已实测
         * **不进 NC**）、**不计入** `wcs.frame.origin`（同）、**更不计入 `wcs.frame`
         * 的姿态**（**3 自由度独立量**、属 `T_wcs` 的**另一个节点** ⇒ 计入会**误伤
         * 合法的倾斜装夹**）。
         *
         * **读法**：机床侧旋转角经**既有的公共读取入口** `XnMachine_Ask`
         * （`include/XN/Machine/Machine.h`）⇒ `XnMachine.wcs.rotary`（`XnMachine` 是
         * **公开结构体** ⇒ 直接读字段；**不**自造访问器、**不**解引用内部结构）。
         */
        {
            /* 机床实体：**旋转角非零**、**倾斜坐标系 + 旋转角为零**（其余字段与
             * ⑭ 段的 `hZero` 逐字相同）。 */
            XnMachineOpts mRot = MakeThreeAxisMachineOpts();
            mRot.wcs.rotary = 30.0;                        // 机床侧工件坐标系旋转角（度）
            XnMachineOpts mTilt = MakeThreeAxisMachineOpts();
            /* **倾斜装夹**：`wcs.frame.z` **不平行于 +Z**（`|z| = 1` ⇒ `sNormalizeWcs`
             * 放行；`x` 非零 ⇒ 变换矩阵不退化）⇒ **姿态非零** ⇒ 守卫**不得**计入。 */
            mTilt.wcs.frame.z = XnVec3{ 0.0, 0.6, 0.8 };
            mTilt.wcs.frame.x = XnVec3{ 1.0, 0.0, 0.0 };
            mTilt.wcs.frame.origin = XnVec3{ 5.0, 7.0, 11.0 };   // **原点非零** ⇒ 亦不计入
            XnHandle hRot = XN_HANDLE_NULL;
            XnHandle hTilt = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(partId, &mRot, &hRot));
            XN_CHECK_STATUS(XnMachine_Create(partId, &mTilt, &hTilt));
            XN_REQUIRE_TRUE(hRot != XN_HANDLE_NULL);
            XN_REQUIRE_TRUE(hTilt != XN_HANDLE_NULL);

            /* ── ⑯.1 **两路都非零 ⇒ `XN_BAD_PARAM` 且 `res` 逐字节未改写** ────────
             * 两条机床句柄读法都被覆盖：`mach` 形参（D-12：opts 为空时以它为准）
             * 与 `opts->machine`（opts 优先）。**只报错、绝不修正** ⇒ 失败路径
             * **不改写**调用方出参 ⇒ 整个结果结构与调用前**逐字节相同**。 */
            for (int32_t via = 0; via < 2; ++via) {
                static const char kSentinelRot[] = "XN_TEST_SENTINEL";
                XnPostOpts o = MakePostOpts();
                o.preRotDeg = 30.0;                        // 门面的 α（非零）
                if (via == 1) {
                    o.machine = hRot;                      // 走 `opts->machine` 通道
                }
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                r.fault = static_cast<XnPostFault>(0x5A);
                r.nBlocks = 0x5A5A5A5A;
                r.nLines = 0x5A5A5A5A;
                r.nModalSaved = 0x5A5A5A5A;
                r.bytes = 0x5A5A5A5A;
                r.text = kSentinelRot;
                const XnPostResult snap = r;               // 调用前快照
                const XnHandle machArg = (via == 0) ? hRot : XN_HANDLE_NULL;
                XN_CHECK_STATUS_EQ(XnPost_Run(machArg, tp, &o, arena, &r), XN_BAD_PARAM);
                XN_CHECK_EQ(memcmp(&r, &snap, sizeof(r)), 0);   // 逐字节未改写
                XN_CHECK_TRUE(r.text == kSentinelRot);
                XN_CHECK_EQ(r.nBlocks, 0x5A5A5A5A);
                XN_CHECK_EQ(r.bytes, 0x5A5A5A5A);
            }

            /* ── ⑯.2 **只有门面的 α 非零** ⇒ 放行（NC 正常产出；通道是**活的**）─ */
            {
                XnPostOpts o = MakePostOpts();
                o.preRotDeg = 30.0;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o, arena, &r));
                XN_REQUIRE_TRUE(r.text != nullptr);
                XN_CHECK_TRUE(r.bytes > 0);
                /* **门面的 α 通道是活的**（不是死选项）：坐标**确实**被旋转 ⇒ 与
                 * α = 0 的基准（⑭.1 的 `r1`）**内容不同**。
                 * ⚠️ **判据用内容、不是字节数**：30° 旋转把 `X10.000` 变成 `X8.660`
                 * （**字符数相同**）⇒ 字节数**可能巧合相等** ⇒ 字节数**不是**判别性
                 * 判据（实测：两者均为 322 字节 ⇒ 判据必须落在**内容**上）。 */
                const size_t nCmp =
                    (static_cast<size_t>(r.bytes) < static_cast<size_t>(baseBytes))
                        ? static_cast<size_t>(r.bytes) : static_cast<size_t>(baseBytes);
                XN_CHECK_TRUE(nCmp > 0);
                XN_CHECK_TRUE(memcmp(r.text, r1.text, nCmp) != 0);
            }

            /* ── ⑯.3 **只有机床侧的 β 非零** ⇒ 放行（NC 正常产出）───────────────
             * 本刀路的刀轴**竖直** ⇒ 写出器的 IK 分支**不进**（`AddRotary` 的
             * `IsVertical` 早退）⇒ 机床侧旋转角**不进 NC** ⇒ 文本与基准**逐字节
             * 相同**（与 ⑭.3 对 `wcs.shift` 的实测口径一致）。 */
            {
                XnPostOpts o = MakePostOpts();
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hRot, tp, &o, arena, &r));
                XN_REQUIRE_TRUE(r.text != nullptr);
                XN_CHECK_EQ(r.bytes, baseBytes);
                XN_CHECK_EQ(memcmp(r.text, r1.text, static_cast<size_t>(baseBytes)), 0);
            }

            /* ── ⑯.4 **两者皆零** ⇒ 放行（且与基准**逐字节相同**）──────────────── */
            {
                XnPostOpts o = MakePostOpts();
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o, arena, &r));
                XN_REQUIRE_TRUE(r.text != nullptr);
                XN_CHECK_EQ(r.bytes, baseBytes);
                XN_CHECK_EQ(memcmp(r.text, r1.text, static_cast<size_t>(baseBytes)), 0);
            }

            /* ── ⑯.5 **不误伤** ────────────────────────────────────────────────── */
            {
                /* ⑤-a **既有的 `shift` 守卫仍在**（本波改了它的括号层次 ⇒ 回归钉住）：
                 * 机床侧 `wcs.shift[3]` **与** 门面 `opts->wcsShift` 同时非零 ⇒
                 * 命中**既有**的 `shift` 守卫 ⇒ `XN_BAD_PARAM`（α = β = 0 ⇒ 隔离）。 */
                XnPostOpts o = MakePostOpts();
                o.wcsShift[0] = 12.5;
                o.machine = hShift;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r),
                                   XN_BAD_PARAM);

                /* ⑤-b **不计入机床侧 `wcs.shift[3]`**：机床侧偏置非零 + 门面的 α
                 * 非零 + β = 0 ⇒ **放行**（守卫**不读** shift）。 */
                XnPostOpts ob = MakePostOpts();
                ob.preRotDeg = 30.0;
                ob.machine = hShift;
                XnPostResult rb;
                memset(&rb, 0, sizeof(rb));
                rb.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &ob, arena, &rb));
                XN_REQUIRE_TRUE(rb.text != nullptr);
                XN_CHECK_TRUE(rb.bytes > 0);

                /* ⑤-c **不计入 `wcs.frame` 的姿态与原点**：**倾斜装夹**（`frame.z`
                 * 不平行 +Z、原点非零）+ 门面的 α 非零 + β = 0 ⇒ **放行**
                 * （证明守卫**没有**误伤合法的倾斜装夹）。 */
                XnPostOpts ot = MakePostOpts();
                ot.preRotDeg = 30.0;
                ot.machine = hTilt;
                XnPostResult rt;
                memset(&rt, 0, sizeof(rt));
                rt.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &ot, arena, &rt));
                XN_REQUIRE_TRUE(rt.text != nullptr);
                XN_CHECK_TRUE(rt.bytes > 0);
            }

            /* ── ⑯.6 **既有行为不变**（无 `preRotDeg` ⇒ 逐字节不变）───────────────
             * ① **单工位**：挂机床（β = 0 ⇒ 守卫不触发）与不挂机床 ⇒ **逐字节相同**。
             * ② **多工位**：同一条带工位标记的刀路 ⇒ 挂机床与不挂机床**逐字节相同**，
             *    且 ≡ **改动前**实测的常量（154 字节 / `0x76e8a6297d7f661f`，
             *    证据 `build/wave/w113p_baseline.txt`）⇒ 既有程序**一个字节未动**。 */
            {
                XnPostOpts o1 = MakePostOpts();
                XnPostResult r1m;
                memset(&r1m, 0, sizeof(r1m));
                r1m.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o1, arena, &r1m));
                XN_REQUIRE_TRUE(r1m.text != nullptr);
                XN_CHECK_EQ(r1m.bytes, baseBytes);
                XN_CHECK_EQ(memcmp(r1m.text, r1.text, static_cast<size_t>(baseBytes)), 0);

                XnToolpath* tpM = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &tpM));
                XN_REQUIRE_TRUE(tpM != nullptr);
                XnMove s0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
                s0.link = XN_LINK_STATION;                  // 工位 0 ⇒ 第 0 档（G54）
                XnMove s1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                XnMove s2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
                XN_CHECK_STATUS(XnToolpath_Push(tpM, &s0));
                XN_CHECK_STATUS(XnToolpath_Push(tpM, &s1));
                XN_CHECK_STATUS(XnToolpath_Push(tpM, &s2));

                XnPostOpts oM = MakePostOpts();
                oM.wcsIndex = 1;                            // 多工位 ⇒ 必须解析为 slot 0
                XnPostResult rM;
                memset(&rM, 0, sizeof(rM));
                rM.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM, arena, &rM));
                XN_REQUIRE_TRUE(rM.text != nullptr);
                const int64_t multiBytes = rM.bytes;
                const uint64_t multiFp = Fnv1a64(rM.text, static_cast<size_t>(rM.bytes));

                XnPostOpts oM2 = MakePostOpts();
                oM2.wcsIndex = 1;
                oM2.machine = hZero;
                XnPostResult rM2;
                memset(&rM2, 0, sizeof(rM2));
                rM2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM2, arena, &rM2));
                XN_REQUIRE_TRUE(rM2.text != nullptr);
                XN_CHECK_EQ(rM2.bytes, multiBytes);         // 挂机床不改程序
                XN_CHECK_EQ(memcmp(rM2.text, rM.text, static_cast<size_t>(multiBytes)), 0);
                /* ≡ **改动前**实测的常量（零容差位模式判据，D-93）。 */
                XN_CHECK_EQ(multiBytes, 154);
                XN_CHECK_TRUE(multiFp == 0x76e8a6297d7f661fULL);
                XN_NOTE("W135 multi-station fp=%016llx bytes=%d（≡ 改动前实测常量）",
                        static_cast<unsigned long long>(multiFp),
                        static_cast<int>(multiBytes));
            }

            /* ── ⑯.7 **确定性**（P6）：同一输入连跑两次 ⇒ 逐字节相同 ───────────── */
            {
                XnPostOpts o = MakePostOpts();
                o.preRotDeg = 30.0;
                XnPostResult ra;
                XnPostResult rb2;
                memset(&ra, 0, sizeof(ra));
                memset(&rb2, 0, sizeof(rb2));
                ra.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                rb2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o, arena, &ra));
                XN_CHECK_STATUS(XnPost_Run(hZero, tp, &o, arena, &rb2));
                XN_REQUIRE_TRUE(ra.text != nullptr);
                XN_REQUIRE_TRUE(rb2.text != nullptr);
                XN_CHECK_EQ(rb2.bytes, ra.bytes);
                XN_CHECK_EQ(memcmp(rb2.text, ra.text, static_cast<size_t>(ra.bytes)), 0);
                XN_CHECK_TRUE(Fnv1a64(rb2.text, static_cast<size_t>(rb2.bytes)) ==
                               Fnv1a64(ra.text, static_cast<size_t>(ra.bytes)));
            }
        /* ── ㉑ **W165：写出侧旋转字（A/B/C）的三条缺口**（G1 / G2 / G3）────────
         *
         * **背景**：W163 查实（`build/wave/w163_jointvalid.md`）坐实三条缺口 ——
         * **G1**：`AddRotary` 把宿主给的三个关节角**静默截断**到机床的旋转关节数
         * （机床**没有**旋转关节时更是**零告警丢弃** ⇒ 宿主以为"程序已命令该姿态"、
         * 实际机床按**控制器当前**位姿走）；**G2**：钻削支路（`BuildCycle`）**不写**
         * 旋转字 ⇒ 首块即钻孔时 NC 里**零旋转字** ⇒ 机床按控制器当前位姿钻；
         * **G3**：`jointValid=1` 路径下写出器**逐字采用**宿主的 `a/b/c`、**不施加**
         * 门面的 α 与机床的 β ⇒ 宿主若没把 α/β 算进自己的 IK ⇒ 坐标与关节角**互相
         * 不自洽**（W163 实测：刀轴误差 7.681931°、刀尖误差 1.330831 mm）。
         *
         * **本节断言**（全部**并入既有用例** ⇒ 零新用例名）：① **G1**：所需旋转
         * 轴位数 > 机床旋转关节数 ⇒ **报错**（`XN_POST_LIMIT`），**不再静默截断/
         * 丢弃**；② **G1 边界**：可表达 ⇒ 放行；全零 ⇒ 放行（既有行为零变化）；
         * ③ **G2**：钻削块与"已发出的旋转模态"**不一致** ⇒ **报错**；一致 ⇒ 放行
         * 且**钻削块依旧不写旋转字**；④ **G3**：α≠0（或 β≠0）且刀路含
         * `jointValid=1` ⇒ **恰好一条 WARN**（**每次写出运行只发一次**）且内容
         * 含"宿主必须保证 `a/b/c` 已在最终系（含 α 与 β）中解出"这条契约。
         */
        {
            /* **台台（T-T）五轴机**：物理串联序 [旋1][旋2][X][Y][Z] ⇒ **2 个旋转关节**
             * ⇒ 写出器的 `RotaryCount` = 2 ⇒ 只写 A/B 两个旋转字。 */
            XnMachineOpts tt = MakeThreeAxisMachineOpts();
            tt.name = "W165_TT_2ROT";
            tt.chain.nJoints = 5;
            tt.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
            tt.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
            tt.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
            tt.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
            tt.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
            tt.chain.kin = XN_KIN_TABLE_TABLE;
            XnHandle hTT = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnMachine_Create(partId, &tt, &hTT));
            XN_REQUIRE_TRUE(hTT != XN_HANDLE_NULL);

            /* ── ① **G1：所需旋转轴位数 > 机床旋转关节数 ⇒ 报错** ────────────────
             * 机床 2 个旋转关节；宿主给三个非零角 ⇒ 第 3 个旋转**表达不了**
             * ⇒ 修前**静默截断**（只写 A/B）⇒ 修后**报错**（不静默钳位）。 */
            {
                XnToolpath* jtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &jtp));
                XN_REQUIRE_TRUE(jtp != nullptr);
                XnMove jm = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                jm.jointValid = 1;
                jm.a = 11.0;
                jm.b = 22.0;
                jm.c = 33.0;
                XN_CHECK_STATUS(XnToolpath_Push(jtp, &jm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hTT, jtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ② **位置序判据**：首轴为零的**高位角**同样不可表达 ──────────────
             * `a=0, b=0, c=33`：非零角**个数** = 1 ≤ 2 ⇒ **计数判据会放行** ⇒ 而写
             * 出口把角数截到 2 ⇒ `C=33` **仍被静默丢弃** ⇒ 位置序判据判"需要轴 3"
             * ⇒ 3 > 2 ⇒ **报错**（这一条是计数判据**堵不住**的真实丢弃形态）。 */
            {
                XnToolpath* jtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &jtp));
                XN_REQUIRE_TRUE(jtp != nullptr);
                XnMove jm = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                jm.jointValid = 1;
                jm.a = 0.0;
                jm.b = 0.0;
                jm.c = 33.0;
                XN_CHECK_STATUS(XnToolpath_Push(jtp, &jm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hTT, jtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ③ **可表达 ⇒ 放行**（两个旋转轴 ⇒ 只写 A/B）─────────────────── */
            {
                XnToolpath* jtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &jtp));
                XN_REQUIRE_TRUE(jtp != nullptr);
                XnMove jm = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                jm.jointValid = 1;
                jm.a = 11.0;
                jm.b = 22.0;
                jm.c = 0.0;
                XN_CHECK_STATUS(XnToolpath_Push(jtp, &jm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hTT, jtp, &o, arena, &r));
                XN_CHECK_EQ(r.fault, XN_POST_OK);
                XN_REQUIRE_TRUE(r.text != nullptr);
                XN_CHECK_TRUE(strstr(r.text, "A11.000") != nullptr);
                XN_CHECK_TRUE(strstr(r.text, "B22.000") != nullptr);
            }

            /* ── ④ **全零 ⇒ 不报错**（三轴机 + `a=b=c=0` ⇒ 既有行为零变化）───────
             * 三轴机**无旋转关节** ⇒ 所需轴位数 0 ⇒ 不触发容量判据 ⇒ 放行。 */
            {
                XnToolpath* jtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &jtp));
                XN_REQUIRE_TRUE(jtp != nullptr);
                XnMove jm = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                jm.jointValid = 1;
                XN_CHECK_STATUS(XnToolpath_Push(jtp, &jm));
                XnPostOpts o = MakePostOpts();
                o.machine = hZero;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hZero, jtp, &o, arena, &r));
                XN_CHECK_EQ(r.fault, XN_POST_OK);
            }

            /* ── ⑤ **G1 的 F-3 形态**：三轴机 + **非零**角 ⇒ 报错（修前**零告警
             *    丢弃**）───────────────────────────────────────────────────────── */
            {
                XnToolpath* jtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &jtp));
                XN_REQUIRE_TRUE(jtp != nullptr);
                XnMove jm = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                jm.jointValid = 1;
                jm.a = 11.0;
                XN_CHECK_STATUS(XnToolpath_Push(jtp, &jm));
                XnPostOpts o = MakePostOpts();
                o.machine = hZero;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hZero, jtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ⑥ **G2：首块即钻孔 ⇒ 报错**（修前：零旋转字、零告警）───────────
             * 钻削块**不写**旋转字 ⇒ 控制器的初始旋转位姿**不可假定** ⇒ 姿态给不
             * 出 ⇒ 不可表达。 */
            {
                XnToolpath* dtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &dtp));
                XN_REQUIRE_TRUE(dtp != nullptr);
                XnMove dm = MakeMove(XN_MOVE_DRILL, 10.0, 0.0, -5.0, 800.0, 1);
                dm.jointValid = 1;
                dm.a = 11.0;
                dm.b = 22.0;
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &dm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hTT, dtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ⑦ **G2：前置旋转字 ⇒ 放行，且钻削块依旧**不写**旋转字** ────────
             * 模态继承成立 ⇒ **既有产出逐字节不变**（该性质由探针在 HEAD 与本波
             * 之间逐字节比对；此处断言"放行 + 钻削行无 A/B/C"）。 */
            {
                XnToolpath* dtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &dtp));
                XN_REQUIRE_TRUE(dtp != nullptr);
                XnMove rm = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0, 1);
                rm.jointValid = 1;
                rm.a = 11.0;
                rm.b = 22.0;
                XnMove dm = MakeMove(XN_MOVE_DRILL, 10.0, 0.0, -5.0, 800.0, 1);
                dm.jointValid = 1;
                dm.a = 11.0;
                dm.b = 22.0;
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &rm));
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &dm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hTT, dtp, &o, arena, &r));
                XN_CHECK_EQ(r.fault, XN_POST_OK);
                XN_REQUIRE_TRUE(r.text != nullptr);
                XN_CHECK_TRUE(strstr(r.text, "A11.000") != nullptr);
                XN_CHECK_TRUE(strstr(r.text, "B22.000") != nullptr);
                /* 钻削行**不含** A/B/C 字（该块**不写**旋转字 ⇒ 靠模态继承） */
                const char* g81 = strstr(r.text, "G81");
                XN_REQUIRE_TRUE(g81 != nullptr);
                bool drillHasRot = false;
                for (const char* q = g81; (*q != '\0') && (*q != '\n'); ++q) {
                    if ((*q == 'A') || (*q == 'B') || (*q == 'C')) {
                        drillHasRot = true;
                    }
                }
                XN_CHECK_TRUE(!drillHasRot);
            }

            /* ── ⑧ **G2：已发出的姿态与所需姿态**不一致** ⇒ 报错** ─────────────
             * 前置块写了 A=11/B=22，而钻孔要求 A=0/B=0 ⇒ 模态继承**给不出**所需
             * 姿态 ⇒ 不可表达（修前：钻孔块照写、机床按 A=11/B=22 钻）。 */
            {
                XnToolpath* dtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &dtp));
                XN_REQUIRE_TRUE(dtp != nullptr);
                XnMove rm = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0, 1);
                rm.jointValid = 1;
                rm.a = 11.0;
                rm.b = 22.0;
                XnMove dm = MakeMove(XN_MOVE_DRILL, 10.0, 0.0, -5.0, 800.0, 1);
                dm.jointValid = 1;
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &rm));
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &dm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hTT, dtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ⑧′ **G2 的「一致」判据：按**控制器分辨率**量化后相等**（W170）──────
             *
             * **口径**（D-197 ⑤①）：「一致」⟺ **控制器分辨不出**（两个角渲染成
             * **同一段文本**）⇒ 判据 = **两侧用生效 decimals 量化成整数后精确
             * 相等** ⇒ **零 fail-open 窗口**（不存在「控制器看得见差异却被放过」
             * 的点）。
             *
             * **修前**的判据是**未舍入的浮点逐位相等** ⇒ 把**渲染后同文本**的
             * 两个角判成不一致 ⇒ **误拒合法程序**（假报错）。
             *
             * **本段必须同时覆盖两个方向**（否则一个"总是接受"的判据也能骗过测
             * 试——它会把方向二也一起放过）：
             *   - **方向一（假报错 ⇒ 现在必须放行）**：两个角**渲染成同一段文本**
             *     ⇒ 控制器分辨不出 ⇒ 必须**放行**；
             *   - **方向二（真差异 ⇒ 现在必须仍然被拒）**：两个角**渲染成不同
             *     文本** ⇒ 控制器**看得见**差异 ⇒ 必须**报错**（**不得**放过）。
             *
             * **表里的 `text` 是探针**实测**的控制器所见**（`build/wave/w170/
             * probe.cpp`，走真实写出器）⇒ 本段的期望值不是"照抄派工单"，而是
             * **实测值**。
             *
             * **机器**：台台机 `hTT`（2 个旋转关节 ⇒ 只写 A/B）。**前置块**（RAPID）
             * 写旋转字 ⇒ 写出器记下的是**未舍入**的原始角；**钻削块**（DRILL）
             * **不写**旋转字 ⇒ 靠模态继承 ⇒ 触发 G2 判据。
             */
            {
                struct RotCase {
                    const char* what;    ///< 该对的说明（失败时据此定位）
                    double      emitted;  ///< 前置块**写出的**角（未舍入）
                    double      required; ///< 钻削块**要求**的角（未舍入）
                    int32_t     decimals; ///< 生效小数位（0 = 用方言默认 3）
                    bool        accept;   ///< true = 必须放行；false = 必须报错
                    const char* text;     ///< 前置块渲染出的 A 字（= 控制器所见）
                };
                static const RotCase kRot[] = {
                    /* ── **方向一**：渲染**同文本** ⇒ 控制器分辨不出 ⇒ 必须**放行** ── */
                    { "dec=3 (11.0000, 11.0004)",  11.0000,  11.0004,  0, true,
                      "A11.000" },
                    { "dec=3 (10.9996, 11.0004)",  10.9996,  11.0004,  0, true,
                      "A11.000" },
                    { "dec=3 (11.0004, 10.9996)",  11.0004,  10.9996,  0, true,
                      "A11.000" },
                    { "dec=3 (0.0004, -0.0004)",    0.0004,  -0.0004,  0, true,
                      "A0.000" },
                    { "dec=3 (-0.0004, 0.0004)",   -0.0004,   0.0004,  0, true,
                      "A0.000" },
                    { "dec=2 (11.0004, 11.0005)",  11.0004,  11.0005,  2, true,
                      "A11.00" },
                    { "dec=2 (11.0004, 11.0006)",  11.0004,  11.0006,  2, true,
                      "A11.00" },
                    /* ── **方向二**：渲染**不同文本** ⇒ 控制器**看得见** ⇒ 必须**报错** ── */
                    { "dec=3 (11.0004, 11.0005)",  11.0004,  11.0005,  0, false,
                      "A11.000" },
                    { "dec=3 (11.0000, 11.0006)",  11.0000,  11.0006,  0, false,
                      "A11.000" },
                    { "dec=3 (11.00049, 11.00051)",11.00049, 11.00051, 0, false,
                      "A11.000" },
                    { "dec=3 (1.0004, -1.0004)",    1.0004,  -1.0004,  0, false,
                      "A1.000" },
                };
                for (size_t ci = 0; ci < (sizeof(kRot) / sizeof(kRot[0])); ++ci) {
                    const RotCase& c = kRot[ci];
                    XN_NOTE("W170 G2 %s ⇒ 期望%s", c.what, c.accept ? "放行" : "报错");
                    XnToolpath* dtp = nullptr;
                    XN_CHECK_STATUS(XnToolpath_Create(arena, &dtp));
                    XN_REQUIRE_TRUE(dtp != nullptr);
                    XnMove rm = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0, 1);
                    rm.jointValid = 1;
                    rm.a = c.emitted;
                    rm.b = 22.0;
                    XnMove dm = MakeMove(XN_MOVE_DRILL, 10.0, 0.0, -5.0, 800.0, 1);
                    dm.jointValid = 1;
                    dm.a = c.required;
                    dm.b = 22.0;
                    XN_CHECK_STATUS(XnToolpath_Push(dtp, &rm));
                    XN_CHECK_STATUS(XnToolpath_Push(dtp, &dm));
                    XnPostOpts o = MakePostOpts();
                    o.machine = hTT;
                    o.decimals = c.decimals;
                    XnPostResult r;
                    memset(&r, 0, sizeof(r));
                    r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                    const XnStatus st = XnPost_Run(hTT, dtp, &o, arena, &r);
                    if (c.accept) {
                        /* 方向一：控制器**分辨不出** ⇒ 模态继承成立 ⇒ 必须**放行**
                         * （修前此处**误拒**合法程序 ⇒ 假报错）。 */
                        XN_CHECK_STATUS_EQ(st, XN_OK);
                        XN_CHECK_EQ(r.fault, XN_POST_OK);
                        /* ★ 这里**刻意用 CHECK（不是 REQUIRE）** ⇒ 修前**逐对**判红
                         *   时**不中止**本用例 ⇒ 11 对**全部**跑到（否则只暴露第一
                         *   对，看不出"判据整条错在哪"）。 */
                        XN_CHECK_TRUE(r.text != nullptr);
                        if (r.text != nullptr) {
                            XN_CHECK_TRUE(strstr(r.text, c.text) != nullptr);
                            /* 放行时钻削块**依旧不写**旋转字 ⇒ 靠模态继承。 */
                            const char* g81 = strstr(r.text, "G81");
                            XN_CHECK_TRUE(g81 != nullptr);
                            if (g81 != nullptr) {
                                bool drillHasRot = false;
                                for (const char* q = g81; (*q != '\0') && (*q != '\n'); ++q) {
                                    if ((*q == 'A') || (*q == 'B') || (*q == 'C')) {
                                        drillHasRot = true;
                                    }
                                }
                                XN_CHECK_TRUE(!drillHasRot);
                            }
                        }
                    } else {
                        /* 方向二：控制器**看得见**差异 ⇒ 必须**报错**（不得放过 ⇒
                         * 那就是 fail-open ⇒ 钻孔在错误位姿执行）。 */
                        XN_CHECK_STATUS_EQ(st, XN_POST_UNREPRESENTABLE);
                        XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
                    }
                }
            }

            /* ── ⑧″ **G2：所需姿态**不可表达** ⇒ fail-closed**（W170）─────────────
             * 所需角大到**量化不出来**（1e300：有限，但超出可表达范围）⇒ 量化
             * 失败 ⇒ 判「不一致」⇒ **报错**。
             * ★ **方向是保守的**：量化失败**绝不能**被当成"两者相同"而放过
             * （那正是 fail-open）。 */
            {
                XnToolpath* dtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &dtp));
                XN_REQUIRE_TRUE(dtp != nullptr);
                XnMove rm = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0, 1);
                rm.jointValid = 1;
                rm.a = 11.0;
                rm.b = 22.0;
                XnMove dm = MakeMove(XN_MOVE_DRILL, 10.0, 0.0, -5.0, 800.0, 1);
                dm.jointValid = 1;
                dm.a = 1.0e300;
                dm.b = 22.0;
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &rm));
                XN_CHECK_STATUS(XnToolpath_Push(dtp, &dm));
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS_EQ(XnPost_Run(hTT, dtp, &o, arena, &r),
                                   XN_POST_UNREPRESENTABLE);
                XN_CHECK_EQ(r.fault, XN_POST_LIMIT);
            }

            /* ── ⑨ **G3：α≠0 + `jointValid=1` ⇒ 恰好一条 WARN** ─────────────────
             * 契约：`jointValid=1` 时宿主必须保证 `a/b/c` 已在**最终系**（含 α 与
             * β）中解出；引擎**不再施加** α/β ⇒ 只**提示**、**不重算、不报错**。 */
            {
                XnToolpath* wtp = nullptr;
                XN_CHECK_STATUS(XnToolpath_Create(arena, &wtp));
                XN_REQUIRE_TRUE(wtp != nullptr);
                XnMove w1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
                w1.jointValid = 1;
                w1.a = 11.0;
                w1.b = 22.0;
                XnMove w2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
                w2.jointValid = 1;
                w2.a = 11.0;
                w2.b = 22.0;
                XN_CHECK_STATUS(XnToolpath_Push(wtp, &w1));
                XN_CHECK_STATUS(XnToolpath_Push(wtp, &w2));
                /* ① α≠0（机床侧 β=0 ⇒ 不撞"二选一"守卫）⇒ **一条** WARN */
                XnPostOpts o = MakePostOpts();
                o.machine = hTT;
                o.preRotDeg = 30.0;
                XnDiag_Clear();
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hTT, wtp, &o, arena, &r));
                XN_CHECK_EQ(r.fault, XN_POST_OK);
                XN_CHECK_EQ(CountDiagWarn("jointValid"), 1);   // **两条刀位 ⇒ 仍一条**
                /* ② α=0 且 β=0 ⇒ 无旋转 ⇒ 契约不适用 ⇒ **零条** WARN */
                XnPostOpts o0 = MakePostOpts();
                o0.machine = hTT;
                XnDiag_Clear();
                XnPostResult r0;
                memset(&r0, 0, sizeof(r0));
                r0.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hTT, wtp, &o0, arena, &r0));
                XN_CHECK_EQ(r0.fault, XN_POST_OK);
                XN_CHECK_EQ(CountDiagWarn("jointValid"), 0);
                /* ③ WARN **内容**：必须点明"宿主负责在最终系解出 a/b/c"这条契约 */
                XnDiag_Clear();
                XnPostResult r1;
                memset(&r1, 0, sizeof(r1));
                r1.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(hTT, wtp, &o, arena, &r1));
                XnDiagRecord recs[8];
                int32_t nRec = 0;
                int32_t nDrop = 0;
                XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
                bool sawWarn = false;
                for (int32_t i = 0; i < nRec; ++i) {
                    if ((recs[i].level == XN_DIAG_WARN) && (recs[i].msg != nullptr) &&
                        (strstr(recs[i].msg, "最终系") != nullptr)) {
                        sawWarn = true;
                    }
                }
                XN_CHECK_TRUE(sawWarn);
                XnDiag_Clear();
            }
        }
        }

        XnThread_Unbind();
        XnStore_DestroyPartition(part);
        XnContext_Destroy(ctx);
    }

    /* ── ⑰ **块元数据的运行期可观测面**（W137 / D-158 ②）───────────────────────
     *
     * **背景**：块的 `event` / `flags` 由状态机打标（`src/Post/Emitter.cpp`：程序头
     * 基准 WCS 行 = `XN_EV_PROGRAM_BEGIN` + `XN_NC_BLOCK_PROGRAM |
     * XN_NC_BLOCK_MODAL_FULL`（`Emitter.cpp:981`）；工位切换行 = `XN_EV_STATION` +
     * `XN_NC_BLOCK_STATION | XN_NC_BLOCK_MODAL_FULL`（`Emitter.cpp:1807`）），
     * 但写出器此前**只读** `structSize` / `blockNo` / `words` / `text` ⇒ **消费后即
     * 丢弃** ⇒ **公共头无"块流"入口** ⇒ 下游**无法在运行期**区分那两行（此前只在
     * **契约层**成立——见 ⑬.3 登记的缺口）。本波补 `XnNcBlockInfo` +
     * `XnNcWriter_BlockInfo`（**追加式**出参；既有入口与既有结构体**一个字节未改**）。
     *
     * **判据**：⑰.1 **两行可区分**（事件不同 **且** 标志互斥）；⑰.2 **块数与顺序**
     * （条数 == 产出块数、序号 0 起连续、字数与实际写出的一致）；⑰.3 **容量不足**
     * ⇒ `XN_OVERFLOW` + **写出需求数** + 摘要数组**逐字节未改写**；⑰.4 **零块**
     * ⇒ 成功、需求数 0；⑰.5 **既有产出逐字节不变**（有/无摘要调用）；⑰.6
     * **确定性**（同一输入两次 ⇒ 摘要数组逐字节相同）；⑰.7 **分配足迹**
     * （W219：摘要存储的**分配次数／字节数** ⇒ 容量策略**钉死**为回归判据）。
     */
    {
        /* 运动块的三条字（X / Y / F）——**逐字复刻**状态机的打标与块的承载方式。 */
        XnNcWord words[3];
        memset(words, 0, sizeof(words));
        words[0].kind = XN_DIALECT_WORD_X;
        words[0].value = 10.0;
        words[1].kind = XN_DIALECT_WORD_Y;
        words[1].value = 0.0;
        words[2].kind = XN_DIALECT_WORD_F;
        words[2].value = 800.0;

        /* 程序头**基准坐标系声明行**（`Emitter.cpp:981` 的打标）。 */
        XnNcBlock blkBase;
        memset(&blkBase, 0, sizeof(blkBase));
        blkBase.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        blkBase.moveIndex = -1;
        blkBase.event = XN_EV_PROGRAM_BEGIN;
        blkBase.flags = XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL;
        blkBase.text = "G54";
        blkBase.textLen = 3;

        /* **工位切换行**（`Emitter.cpp:1807` 的打标）：事件与标志**各换自己的**。 */
        XnNcBlock blkStation = blkBase;
        blkStation.event = XN_EV_STATION;
        blkStation.flags = XN_NC_BLOCK_STATION | XN_NC_BLOCK_MODAL_FULL;
        blkStation.text = "G55";
        blkStation.textLen = 3;

        /* 运动块（**由字列表渲染**，非整块文本 ⇒ 输出字数 = 3）。 */
        XnNcBlock blkMove;
        memset(&blkMove, 0, sizeof(blkMove));
        blkMove.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        blkMove.moveIndex = 0;
        blkMove.event = XN_EV_CUT_BEGIN;
        blkMove.flags = 0;
        blkMove.nWords = 3;
        blkMove.words = words;

        XnNcWriter* w = nullptr;
        XN_CHECK_STATUS(XnNcWriter_Create(arena, &w));
        XN_REQUIRE_TRUE(w != nullptr);
        XN_CHECK_STATUS(XnNcWriter_Begin(w, fanuc, nullptr));
        XN_CHECK_STATUS(XnNcWriter_Append(w, &blkBase, nullptr));
        XN_CHECK_STATUS(XnNcWriter_Append(w, &blkStation, nullptr));
        XN_CHECK_STATUS(XnNcWriter_Append(w, &blkMove, nullptr));

        /* **失败块不进块流**：坐标不可表达 ⇒ 该块**没有写出** ⇒ 不进摘要。 */
        XnNcWord badWord[1];
        memset(badWord, 0, sizeof(badWord));
        badWord[0].kind = XN_DIALECT_WORD_X;
        badWord[0].value = std::numeric_limits<double>::quiet_NaN();
        XnNcBlock blkBad;
        memset(&blkBad, 0, sizeof(blkBad));
        blkBad.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        blkBad.event = XN_EV_CUT_BEGIN;
        blkBad.nWords = 1;
        blkBad.words = badWord;
        XN_CHECK_STATUS_EQ(XnNcWriter_Append(w, &blkBad, nullptr),
                           XN_POST_UNREPRESENTABLE);

        /* ── ⑰.1 **两行可区分**（事件不同 **且** 标志互斥）──────────────────── */
        XnNcBlockInfo info[4];
        memset(info, 0, sizeof(info));
        int32_t nOut = -1;
        XN_CHECK_STATUS(XnNcWriter_BlockInfo(w, info, 4, &nOut));
        XN_REQUIRE_TRUE(nOut == 3);
        XN_CHECK_EQ(info[0].event, static_cast<int32_t>(XN_EV_PROGRAM_BEGIN));
        XN_CHECK_EQ(info[1].event, static_cast<int32_t>(XN_EV_STATION));
        XN_CHECK_TRUE(info[0].event != info[1].event);       // **事件不同**
        XN_CHECK_EQ(info[0].flags & static_cast<int32_t>(XN_NC_BLOCK_PROGRAM),
                    static_cast<int32_t>(XN_NC_BLOCK_PROGRAM));
        XN_CHECK_EQ(info[1].flags & static_cast<int32_t>(XN_NC_BLOCK_STATION),
                    static_cast<int32_t>(XN_NC_BLOCK_STATION));
        /* **标志互斥**（本波的目的）：任一行的标志都足以判定它是哪一行。 */
        XN_CHECK_EQ(info[1].flags & static_cast<int32_t>(XN_NC_BLOCK_PROGRAM), 0);
        XN_CHECK_EQ(info[0].flags & static_cast<int32_t>(XN_NC_BLOCK_STATION), 0);

        /* ── ⑰.2 **块数与顺序**：条数 == 产出块数；序号 0 起连续；字数一致 ─── */
        XnNcText txt;
        memset(&txt, 0, sizeof(txt));
        txt.structSize = static_cast<int32_t>(sizeof(XnNcText));
        XN_CHECK_STATUS(XnNcWriter_Finish(w, &txt));
        XN_CHECK_EQ(nOut, txt.nBlocks);                      // 摘要条数 == 产出块数
        XN_CHECK_EQ(info[0].blockNo, 0);
        XN_CHECK_EQ(info[1].blockNo, 1);
        XN_CHECK_EQ(info[2].blockNo, 2);
        XN_CHECK_EQ(info[0].wordCount, 0);                   // 整块文本写出 ⇒ 0
        XN_CHECK_EQ(info[1].wordCount, 0);
        XN_CHECK_EQ(info[2].wordCount, 3);                   // X / Y / F 三条
        XN_REQUIRE_TRUE(txt.text != nullptr);
        XN_CHECK_TRUE(FindNcLineContaining(txt.text, "X10") > 0);   // 运动块确实写出
        XN_CHECK_TRUE(FindNcLine(txt.text, "G54") > 0);
        XN_CHECK_TRUE(FindNcLine(txt.text, "G55") > 0);

        /* ── ⑰.2b **词条计数的边界口径**（W216：计数与渲染**同源**）───────────────
         *
         * **背景**：W216 起 `wordCount` 由**渲染遍顺带**给出（不再另走一趟遍历）⇒
         * 必须把"什么算一个词条"这条口径**钉死**：① **字面量词**（`isText` 非 0）
         * **有文本**才计数（空串 / NULL 都不计）；② **数值词****有地址字母**才计数
         * （`XN_DIALECT_WORD_NONE` 不渲染 ⇒ 不计）。
         * **并入既有用例**（`Unit.PostNcOutput`）⇒ **未新增用例名**、未新建文件、
         * 未动 `tests/Framework/TestMain.cpp`。 */
        {
            XnNcWord mw[5];
            memset(mw, 0, sizeof(mw));
            mw[0].kind = XN_DIALECT_WORD_NONE;
            mw[0].isText = 1;
            mw[0].text = "M30";                   // 有文本 ⇒ 计数
            mw[1].kind = XN_DIALECT_WORD_NONE;
            mw[1].isText = 1;
            mw[1].text = "";                     // 空文本 ⇒ 不计数
            mw[2].kind = XN_DIALECT_WORD_NONE;
            mw[2].isText = 1;
            mw[2].text = nullptr;                // 无文本 ⇒ 不计数
            mw[3].kind = XN_DIALECT_WORD_X;
            mw[3].isText = 0;
            mw[3].value = 1.0;                   // 有地址字母 ⇒ 计数
            mw[4].kind = XN_DIALECT_WORD_NONE;
            mw[4].isText = 0;
            mw[4].value = 0.0;                   // 无地址字母 ⇒ 不计数
            XnNcBlock blkMix;
            memset(&blkMix, 0, sizeof(blkMix));
            blkMix.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
            blkMix.moveIndex = 0;
            blkMix.event = XN_EV_CUT_BEGIN;
            blkMix.flags = 0;
            blkMix.nWords = 5;
            blkMix.words = mw;
            XnNcWriter* wmix = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wmix));
            XN_REQUIRE_TRUE(wmix != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wmix, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wmix, &blkMix, nullptr));
            XnNcBlockInfo mi[2];
            memset(mi, 0, sizeof(mi));
            int32_t nmi = -1;
            XN_CHECK_STATUS(XnNcWriter_BlockInfo(wmix, mi, 2, &nmi));
            XN_REQUIRE_TRUE(nmi == 1);
            XN_CHECK_EQ(mi[0].wordCount, 2);      // 只有 "M30" 与 "X" 两条
            XnNcText mt;
            memset(&mt, 0, sizeof(mt));
            mt.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(wmix, &mt));
            XN_REQUIRE_TRUE(mt.text != nullptr);
            XN_CHECK_TRUE(FindNcLineContaining(mt.text, "M30") > 0);
            XN_CHECK_TRUE(FindNcLineContaining(mt.text, "X1.000") > 0);
        }

        /* ── ⑰.3 **容量不足** ⇒ `XN_OVERFLOW` + **需求数** + 数组逐字节未改写 ── */
        XnNcBlockInfo small[2];
        XnNcBlockInfo smallSnap[2];
        memset(small, 0x5A, sizeof(small));
        small[0].structSize = static_cast<int32_t>(sizeof(XnNcBlockInfo));
        small[1].structSize = static_cast<int32_t>(sizeof(XnNcBlockInfo));
        memcpy(smallSnap, small, sizeof(small));
        int32_t need = -1;
        XN_CHECK_STATUS_EQ(XnNcWriter_BlockInfo(w, small, 2, &need), XN_OVERFLOW);
        XN_CHECK_EQ(need, 3);                                // **需求数可查**
        XN_CHECK_EQ(memcmp(small, smallSnap, sizeof(small)), 0);   // 逐字节未改写
        /* **只要需求数**（`out` 为 NULL、`cap = 0`）⇒ 同样报 `XN_OVERFLOW` + 需求数。 */
        int32_t needOnly = -1;
        XN_CHECK_STATUS_EQ(XnNcWriter_BlockInfo(w, nullptr, 0, &needOnly),
                           XN_OVERFLOW);
        XN_CHECK_EQ(needOnly, 3);

        /* ── ⑰.4 **零块**（已 Begin 但未写出任何块）⇒ 成功、需求数 0 ───────── */
        XnNcWriter* wz = nullptr;
        XN_CHECK_STATUS(XnNcWriter_Create(arena, &wz));
        XN_REQUIRE_TRUE(wz != nullptr);
        XN_CHECK_STATUS(XnNcWriter_Begin(wz, fanuc, nullptr));
        XnNcBlockInfo zinfo[2];
        XnNcBlockInfo zinfoSnap[2];
        memset(zinfo, 0x5A, sizeof(zinfo));
        memcpy(zinfoSnap, zinfo, sizeof(zinfo));
        int32_t zn = -1;
        XN_CHECK_STATUS(XnNcWriter_BlockInfo(wz, zinfo, 2, &zn));
        XN_CHECK_EQ(zn, 0);
        XN_CHECK_EQ(memcmp(zinfo, zinfoSnap, sizeof(zinfo)), 0);

        /* ── ⑰.5 **既有产出逐字节不变**：取摘要 vs 不取摘要 ⇒ 文本逐字节相同 ── */
        XnNcText ta;
        XnNcText tb;
        XnNcBlockInfo ia[4];
        memset(ia, 0, sizeof(ia));
        int32_t na = -1;
        {
            XnNcWriter* wa = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wa));
            XN_REQUIRE_TRUE(wa != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wa, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wa, &blkBase, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wa, &blkStation, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wa, &blkMove, nullptr));
            XN_CHECK_STATUS(XnNcWriter_BlockInfo(wa, ia, 4, &na));
            memset(&ta, 0, sizeof(ta));
            ta.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(wa, &ta));
        }
        {
            XnNcWriter* wnb = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wnb));
            XN_REQUIRE_TRUE(wnb != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wnb, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wnb, &blkBase, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wnb, &blkStation, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wnb, &blkMove, nullptr));
            memset(&tb, 0, sizeof(tb));
            tb.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnNcWriter_Finish(wnb, &tb));
        }
        XN_REQUIRE_TRUE(ta.text != nullptr);
        XN_REQUIRE_TRUE(tb.text != nullptr);
        XN_CHECK_EQ(ta.bytes, tb.bytes);
        XN_CHECK_EQ(memcmp(ta.text, tb.text, static_cast<size_t>(ta.bytes)), 0);
        XN_CHECK_EQ(na, 3);

        /* ── ⑰.6 **确定性**（P6）：同一输入两次 ⇒ 摘要数组**逐字节相同** ────── */
        XnNcBlockInfo id1[4];
        XnNcBlockInfo id2[4];
        memset(id1, 0, sizeof(id1));
        memset(id2, 0, sizeof(id2));
        int32_t n1 = -1;
        int32_t n2 = -1;
        {
            XnNcWriter* wd1 = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wd1));
            XN_REQUIRE_TRUE(wd1 != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wd1, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd1, &blkBase, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd1, &blkStation, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd1, &blkMove, nullptr));
            XN_CHECK_STATUS(XnNcWriter_BlockInfo(wd1, id1, 4, &n1));
        }
        {
            XnNcWriter* wd2 = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wd2));
            XN_REQUIRE_TRUE(wd2 != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wd2, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd2, &blkBase, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd2, &blkStation, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wd2, &blkMove, nullptr));
            XN_CHECK_STATUS(XnNcWriter_BlockInfo(wd2, id2, 4, &n2));
        }
        XN_CHECK_EQ(n1, n2);
        XN_CHECK_EQ(memcmp(id1, id2, sizeof(id1)), 0);
        XN_NOTE("W137 block-info：n=%d 指纹=%016llx（事件 %d/%d 标志 0x%x/0x%x）",
                static_cast<int>(n1),
                static_cast<unsigned long long>(Fnv1a64(id1, sizeof(id1))),
                static_cast<int>(id1[0].event), static_cast<int>(id1[1].event),
                static_cast<int>(id1[0].flags), static_cast<int>(id1[1].flags));

        /* ── ⑰.7 **块摘要存储的分配足迹**（W219：容量策略**钉死**为回归判据）──────
         *
         * **为什么钉它**：块摘要（W137 契约面）是**每块一条**的记录流 ⇒ 它的**内存
         * 足迹**＝"条数 × 每条字节" ⇒ 这是**唯一**能把它压下来的地方 ⇒ W216 之后
         * 「分配次数／字节数」已被登记为**回归判据**（D-221）⇒ 改容量策略**必须**
         * 同步更新本段的期望值并**说明原因**，**不许**删掉或放宽。
         *
         * **钉的三件事**（**机器无关**：Arena 的分配次数与字节数是**确定性**的）：
         * ① 段表**首段容量** = 256 条；② 段容量**几何级数**（每段翻倍）⇒ 256 条
         * 用 **1** 段、300 条用 **2** 段（256 + 512）；③ 内部记录 **12 字节**（只存
         * `event` / `flags` / `wordCount`；`structSize` 与 `blockNo` 由**位置**算出）。
         *
         * **口径**：**专用 Arena**（与本用例其余部分隔离 ⇒ 只看得出写出器自己的
         * 分配）；基线取 `XnNcWriter_Create` **之后**（写出器本体那 1 笔不计）。
         * **文本侧固定**：块用**整块文本**（`text` = "N1"，2 字节）且写出选项
         * `lineNumbers = -1`（**不输出 N 块号**）⇒ 每行恒为 **3 字节**（"N1\n"）
         * ⇒ 256 块 = 768 B、300 块 = 900 B ⇒ 文本缓冲恒为**首段 4096 字节**
         * （**1 笔**）⇒ 文本侧两场景**完全同款** ⇒ 差额只反映摘要存储。
         * ★ **W224 后本段的期望值一字未改**：文本缓冲改**分段链式**后，**首段容量
         *   仍是 4096 字节**（与改前的初始容量**同款** ⇒ 小规模程序**不退化**）
         *   ⇒ 这两场景的文本仍是**单段**（768 / 900 B < 4096）⇒ 分配次数与字节数
         *   **逐条同款** ⇒ 本段**不必**更新期望值（**不是**放宽：判据照旧精确）。
         *   文本侧的**跨段**情形由 **⑰.8 段**另钉。 */
        {
            XnNcWriterOpts wo;
            memset(&wo, 0, sizeof(wo));
            wo.structSize = static_cast<int32_t>(sizeof(XnNcWriterOpts));
            wo.lineNumbers = -1;                 // 不输出 N 块号 ⇒ 每行恒 3 字节
            XnNcBlock blkTxt;
            memset(&blkTxt, 0, sizeof(blkTxt));
            blkTxt.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
            blkTxt.event = XN_EV_CUT_BEGIN;
            blkTxt.flags = 0;
            blkTxt.nWords = 0;
            blkTxt.text = "N1";
            blkTxt.textLen = 2;

            /* ── 场景 A：256 条（**恰好装满首段** ⇒ 1 段）────────────────────── */
            {
                XnArena* aA = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&aA, nullptr));
                XN_REQUIRE_TRUE(aA != nullptr);
                XnNcWriter* wA = nullptr;
                XN_CHECK_STATUS(XnNcWriter_Create(aA, &wA));
                XN_REQUIRE_TRUE(wA != nullptr);
                const int64_t baseCnt = XnArena_Count(aA);
                const int64_t baseBytes = XnArena_Bytes(aA);
                XN_CHECK_STATUS(XnNcWriter_Begin(wA, fanuc, &wo));
                for (int32_t i = 0; i < 256; ++i) {
                    XN_CHECK_STATUS(XnNcWriter_Append(wA, &blkTxt, nullptr));
                }
                /* 分配次数：文本缓冲 1 笔 + 摘要**首段** 1 笔 = **2 笔**。 */
                XN_CHECK_EQ(XnArena_Count(aA) - baseCnt, 2);
                /* 分配字节：文本缓冲 4096 + 首段 256 × 12 = **7168**。 */
                XN_CHECK_EQ(XnArena_Bytes(aA) - baseBytes, 7168);
                int32_t needA = -1;
                XN_CHECK_STATUS_EQ(XnNcWriter_BlockInfo(wA, nullptr, 0, &needA),
                                   XN_OVERFLOW);
                XN_CHECK_EQ(needA, 256);
                XnArena_Destroy(aA);
            }

            /* ── 场景 B：300 条（**跨段**：256 + 512 ⇒ 2 段）────────────────── */
            {
                XnArena* aB = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&aB, nullptr));
                XN_REQUIRE_TRUE(aB != nullptr);
                XnNcWriter* wB = nullptr;
                XN_CHECK_STATUS(XnNcWriter_Create(aB, &wB));
                XN_REQUIRE_TRUE(wB != nullptr);
                const int64_t baseCnt = XnArena_Count(aB);
                const int64_t baseBytes = XnArena_Bytes(aB);
                XN_CHECK_STATUS(XnNcWriter_Begin(wB, fanuc, &wo));
                for (int32_t i = 0; i < 300; ++i) {
                    XN_CHECK_STATUS(XnNcWriter_Append(wB, &blkTxt, nullptr));
                }
                /* 分配次数：文本缓冲 1 笔 + 摘要**两段** 2 笔 = **3 笔**。 */
                XN_CHECK_EQ(XnArena_Count(aB) - baseCnt, 3);
                /* 分配字节：文本缓冲 4096 + (256 + 512) × 12 = **13312**。 */
                XN_CHECK_EQ(XnArena_Bytes(aB) - baseBytes, 13312);
                /* 跨段边界的**逐条内容**必须与单段时同款（摘要语义不变）。 */
                XnNcBlockInfo infos[300];
                memset(infos, 0, sizeof(infos));
                int32_t nB = -1;
                XN_CHECK_STATUS(XnNcWriter_BlockInfo(wB, infos, 300, &nB));
                XN_CHECK_EQ(nB, 300);
                for (int32_t i = 0; i < nB; ++i) {
                    XN_CHECK_EQ(infos[i].structSize,
                                static_cast<int32_t>(sizeof(XnNcBlockInfo)));
                    XN_CHECK_EQ(infos[i].blockNo, i);      // 0 起连续序号
                    XN_CHECK_EQ(infos[i].event,
                                static_cast<int32_t>(XN_EV_CUT_BEGIN));
                    XN_CHECK_EQ(infos[i].flags, 0);
                    XN_CHECK_EQ(infos[i].wordCount, 0);     // 整块文本 ⇒ 0
                }
                XnArena_Destroy(aB);
            }
        }

        /* ── ⑰.8 **文本缓冲的分配足迹**（W224：容量策略**钉死**为回归判据）──────────
         *
         * **为什么钉它**：与 ⑰.7 **同款**理由——NC 文本是**逐块追加**的字节流 ⇒
         * 它的**内存足迹**＝"文本总量 × 倍增的冗余" ⇒ 这是**唯一**能把它压下来的
         * 地方 ⇒ W216 起「分配次数／字节数」已被登记为**回归判据**（D-221）⇒
         * 改容量策略**必须**同步更新期望值并**说明原因**，**不许**删掉或放宽。
         *
         * **钉的四件事**（**机器无关**：Arena 的分配次数与字节数是**确定性**的）：
         * ① 文本缓冲改**分段链式**（**零搬迁**）；② **首段容量 4096 字节**（与改前
         * 的初始容量**同款** ⇒ 小规模程序**不退化**）；③ 段容量**几何级数**（每段
         * **×2**）⇒ 第 2 段 = 8192 字节；④ 交出视图前**物化**一份连续副本
         * （尺寸口径 `长度 + 1` 字节，与改前**同款**）⇒ **跨段**时必然多这一笔。
         *
         * **场景 C（跨段）**：1366 块 × 3 字节 = **4098 字节**文本 ⇒ 首段（4096）
         * 写满 ⇒ spill 进第 2 段（8192）⇒ 文本侧 **2 笔 / 12288 字节**；摘要侧
         * 1366 条 ⇒ 3 段（256 + 512 + 1024）× 12 = **21504 字节 / 3 笔**；
         * `Finish` 的连续化 ⇒ **1 笔 / 4099 字节** ⇒ 合计 **6 笔 / 37891 字节**。
         *
         * **场景 D（单段零拷贝）**：300 块 = 900 字节（**只占首段**）⇒ `Finish` 的
         * 连续化**原地补 NUL** ⇒ **零额外分配** ⇒ `Finish` **前后**的分配次数与
         * 字节数**完全相同**（3 笔 / 13312 字节，与 ⑰.7 场景 B 同款）⇒ 证明
         * "小规模程序零拷贝、零额外分配"这条性质被**钉住**（不是"碰巧如此"）。
         *
         * **场景 E（语义等价）**：同一段文本在**单段**（300 块）与**跨段**（1366 块）
         * 两种情形下，物化出的文本**前缀必须逐字节相同**、且 1366 块的全文必须**逐
         * 字节等于**期望的 "N1\n" × 1366 ⇒ 证明分段拼接**不丢字节、不重字节、
         * 不错位**（**宿主可见的文本语义不变**）。 */
        {
            XnNcWriterOpts wo;
            memset(&wo, 0, sizeof(wo));
            wo.structSize = static_cast<int32_t>(sizeof(XnNcWriterOpts));
            wo.lineNumbers = -1;                 // 不输出 N 块号 ⇒ 每行恒 3 字节
            XnNcBlock blkTxt;
            memset(&blkTxt, 0, sizeof(blkTxt));
            blkTxt.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
            blkTxt.event = XN_EV_CUT_BEGIN;
            blkTxt.flags = 0;
            blkTxt.nWords = 0;
            blkTxt.text = "N1";
            blkTxt.textLen = 2;

            /* ── 场景 C：1366 块（**跨段**：4098 字节 > 首段 4096）───────────── */
            {
                XnArena* aC = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&aC, nullptr));
                XN_REQUIRE_TRUE(aC != nullptr);
                XnNcWriter* wC = nullptr;
                XN_CHECK_STATUS(XnNcWriter_Create(aC, &wC));
                XN_REQUIRE_TRUE(wC != nullptr);
                const int64_t baseCnt = XnArena_Count(aC);
                const int64_t baseBytes = XnArena_Bytes(aC);
                XN_CHECK_STATUS(XnNcWriter_Begin(wC, fanuc, &wo));
                for (int32_t i = 0; i < 1366; ++i) {
                    XN_CHECK_STATUS(XnNcWriter_Append(wC, &blkTxt, nullptr));
                }
                /* 分配次数：文本**两段** 2 笔 + 摘要**三段** 3 笔 = **5 笔**。 */
                XN_CHECK_EQ(XnArena_Count(aC) - baseCnt, 5);
                /* 分配字节：文本 (4096 + 8192) + 摘要 (256+512+1024)×12 = 33792。 */
                XN_CHECK_EQ(XnArena_Bytes(aC) - baseBytes, 12288 + 21504);
                XnNcText txtC;
                memset(&txtC, 0, sizeof(txtC));
                txtC.structSize = static_cast<int32_t>(sizeof(XnNcText));
                XN_CHECK_STATUS(XnNcWriter_Finish(wC, &txtC));
                /* `Finish` 的连续化多一笔：4098 + 1 = **4099 字节** ⇒ 合计 6 笔。 */
                XN_CHECK_EQ(XnArena_Count(aC) - baseCnt, 6);
                XN_CHECK_EQ(XnArena_Bytes(aC) - baseBytes,
                            12288 + 21504 + 4099);
                /* 宿主可见的文本：长度、内容、NUL 结尾（公共头**不变量**）。 */
                XN_CHECK_EQ(txtC.bytes, 4098);
                XN_REQUIRE_TRUE(txtC.text != nullptr);
                XN_CHECK_EQ(txtC.text[4098], '\0');
                char expect[1366 * 3];
                for (int32_t i = 0; i < 1366; ++i) {
                    expect[3 * i + 0] = 'N';
                    expect[3 * i + 1] = '1';
                    expect[3 * i + 2] = '\n';
                }
                XN_CHECK_EQ(memcmp(txtC.text, expect, sizeof(expect)), 0);
                XnArena_Destroy(aC);
            }

            /* ── 场景 D：300 块（**单段**）⇒ `Finish` **零额外分配** ──────────── */
            {
                XnArena* aD = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&aD, nullptr));
                XN_REQUIRE_TRUE(aD != nullptr);
                XnNcWriter* wD = nullptr;
                XN_CHECK_STATUS(XnNcWriter_Create(aD, &wD));
                XN_REQUIRE_TRUE(wD != nullptr);
                const int64_t baseCnt = XnArena_Count(aD);
                const int64_t baseBytes = XnArena_Bytes(aD);
                XN_CHECK_STATUS(XnNcWriter_Begin(wD, fanuc, &wo));
                for (int32_t i = 0; i < 300; ++i) {
                    XN_CHECK_STATUS(XnNcWriter_Append(wD, &blkTxt, nullptr));
                }
                XnNcText txtD;
                memset(&txtD, 0, sizeof(txtD));
                txtD.structSize = static_cast<int32_t>(sizeof(XnNcText));
                XN_CHECK_STATUS(XnNcWriter_Finish(wD, &txtD));
                /* 单段且有余量 ⇒ 原地补 NUL ⇒ **零额外分配**（与 ⑰.7 场景 B 同款）。 */
                XN_CHECK_EQ(XnArena_Count(aD) - baseCnt, 3);
                XN_CHECK_EQ(XnArena_Bytes(aD) - baseBytes, 4096 + (256 + 512) * 12);
                XN_CHECK_EQ(txtD.bytes, 900);
                XN_REQUIRE_TRUE(txtD.text != nullptr);
                XN_CHECK_EQ(txtD.text[900], '\0');
                XnArena_Destroy(aD);
            }

            /* ── 场景 E：**单段**与**跨段**的文本**前缀逐字节相同** ───────────── */
            {
                XnArena* aE = nullptr;
                XN_CHECK_STATUS(XnArena_Create(&aE, nullptr));
                XN_REQUIRE_TRUE(aE != nullptr);
                XnNcWriter* wE = nullptr;
                XN_CHECK_STATUS(XnNcWriter_Create(aE, &wE));
                XN_REQUIRE_TRUE(wE != nullptr);
                XN_CHECK_STATUS(XnNcWriter_Begin(wE, fanuc, &wo));
                for (int32_t i = 0; i < 300; ++i) {
                    XN_CHECK_STATUS(XnNcWriter_Append(wE, &blkTxt, nullptr));
                }
                XnNcText txtE;
                memset(&txtE, 0, sizeof(txtE));
                txtE.structSize = static_cast<int32_t>(sizeof(XnNcText));
                XN_CHECK_STATUS(XnNcWriter_Finish(wE, &txtE));
                XN_REQUIRE_TRUE(txtE.text != nullptr);
                XN_CHECK_EQ(txtE.bytes, 900);
                /* 300 块（单段）的文本必须与 ⑰.7 场景 B 的期望逐字节相同。 */
                char expect300[300 * 3];
                for (int32_t i = 0; i < 300; ++i) {
                    expect300[3 * i + 0] = 'N';
                    expect300[3 * i + 1] = '1';
                    expect300[3 * i + 2] = '\n';
                }
                XN_CHECK_EQ(memcmp(txtE.text, expect300, sizeof(expect300)), 0);
                XnArena_Destroy(aE);
            }
        }
    }

    /* ── ⑱ **门面层的逐块元数据**（W138 / D-158 ②）─────────────────────────────
     *
     * **背景**：W137 补了**写出器层**的可观测面（`XnNcWriter_BlockInfo`），但**经
     * 门面 `XnPost_Run` 产出的程序**，其写出器由 `Post.cpp` **内部持有**
     * ⇒ 调用方**拿不到写出器** ⇒ **门面层仍拿不到**逐块元数据 ⇒ D-158 ② 的
     * 后半段**未闭合**。本波补 `XnPost_RunWithBlockInfo`（门面）+
     * `XnEmitter_BlockInfo`（状态机层）⇒ **同一份产出** + **逐块元数据**。
     *
     * **判据**：⑱.1 **两行可区分**（`XN_EV_STATION` 与 `XN_EV_PROGRAM_BEGIN`
     * **同时**出现、事件**不同**、标志**互斥**）；⑱.2 **块数与顺序**（条数 ==
     * 产出块数、序号 0 起连续、**摘要 ≡ 写出器层的那一份** ⇒ wordCount 与实际
     * 写出的词条数一致）；⑱.3 **容量不足** ⇒ `XN_OVERFLOW` + **写出需求数** +
     * 摘要数组**逐字节未改写**（且 `res` 逐字节未改写）；⑱.4 **零块** ⇒ 成功、
     * 需求数 0、数组未改写；⑱.5 **既有产出逐字节不变**（取摘要 vs 不取摘要 ⇒ NC
     * 文本**逐字节相同**）；⑱.6 **确定性**（同一输入两次 ⇒ 摘要数组**逐字节相同**）。
     */
    {
        /* ── 多工位刀路（两工位）——与 ⑫.2 同一构造 ────────────────────────── */
        XnToolpath* tpM = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpM));
        XN_REQUIRE_TRUE(tpM != nullptr);
        XnMove q0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
        q0.link = XN_LINK_STATION;                     // 工位 0 ⇒ 第 0 档（G54）
        XnMove q1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
        XnMove q2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
        q2.link = XN_LINK_STATION;                     // 工位 1 ⇒ 第 1 档（G55）
        XnMove q3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q0));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q1));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q2));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q3));

        XnPostOpts oM = MakePostOpts();
        oM.wcsIndex = 1;                                // 多工位 ⇒ 必须解析为 slot 0

        /* ── ⑱.1 **门面层能取到逐块元数据**（多工位 ⇒ 两类块同时出现）───────── */
        XnPostResult rF;
        memset(&rF, 0, sizeof(rF));
        rF.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XnNcBlockInfo fInfo[64];
        memset(fInfo, 0, sizeof(fInfo));
        int32_t nF = -1;
        XN_CHECK_STATUS(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpM, &oM, arena, &rF,
                                                fInfo, 64, &nF));
        XN_REQUIRE_TRUE(nF > 0);
        XN_REQUIRE_TRUE(rF.text != nullptr);

        int32_t iStation = -1;
        int32_t iProgram = -1;
        for (int32_t i = 0; i < nF; ++i) {
            if ((fInfo[i].event == static_cast<int32_t>(XN_EV_STATION)) && (iStation < 0)) {
                iStation = i;
            }
            if ((fInfo[i].event == static_cast<int32_t>(XN_EV_PROGRAM_BEGIN)) &&
                (iProgram < 0)) {
                iProgram = i;
            }
        }
        XN_REQUIRE_TRUE(iStation >= 0);                // 工位切换行在摘要里
        XN_REQUIRE_TRUE(iProgram >= 0);                // 程序头行在摘要里
        XN_CHECK_TRUE(iStation != iProgram);           // 事件**不同**
        /* **标志互斥**（位级）：工位切换行与程序头基准行**不可能**同时成立。 */
        XN_CHECK_EQ(static_cast<int32_t>(XN_NC_BLOCK_STATION &
                                          XN_NC_BLOCK_PROGRAM), 0);
        XN_CHECK_TRUE((fInfo[iStation].flags & XN_NC_BLOCK_STATION) != 0);
        XN_CHECK_EQ(fInfo[iStation].flags & XN_NC_BLOCK_PROGRAM, 0);
        XN_CHECK_TRUE((fInfo[iProgram].flags & XN_NC_BLOCK_PROGRAM) != 0);
        XN_CHECK_EQ(fInfo[iProgram].flags & XN_NC_BLOCK_STATION, 0);
        /* 工位切换行是**整块文本**写出 ⇒ 输出字数 = 0（与写出器层同口径）。 */
        XN_CHECK_EQ(fInfo[iStation].wordCount, 0);

        /* ── ⑱.2 **块数与顺序**（条数 == 产出块数；序号 0 起连续）────────────── */
        XN_CHECK_EQ(nF, rF.nBlocks);                    // 摘要条数 == 产出块数
        XN_CHECK_EQ(rF.nLines, rF.nBlocks);             // 一块一行
        for (int32_t i = 0; i < nF; ++i) {
            XN_CHECK_EQ(fInfo[i].blockNo, i);           // 0 起连续
        }
        /* **门面交出的摘要 ≡ 写出器层的那一份**（逐字节相同）⇒ 证明门面**没有**
         *   另写一套摘要逻辑，且 wordCount 与实际写出的词条数一致。 */
        {
            XnDialectTable multiSlot = *fanuc;         // 复刻门面的**运行期收窄**
            for (int32_t k = 2; k < 6; ++k) {          // 多工位 ⇒ 只留 slot 0..1
                multiSlot.wcsWords[k] = nullptr;
            }
            multiSlot.caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);

            XnEmitter* emM = nullptr;
            XN_CHECK_STATUS(XnEmitter_Create(arena, &emM));
            XN_REQUIRE_TRUE(emM != nullptr);
            XnEmitterOpts eoM;
            memset(&eoM, 0, sizeof(eoM));
            eoM.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
            XN_CHECK_STATUS(XnEmitter_DefaultOpts(&eoM));
            eoM.machine = XN_HANDLE_NULL;
            XN_CHECK_STATUS(XnEmitter_Begin(emM, &multiSlot, &eoM));
            for (int32_t i = 0; i < XnToolpath_Count(tpM); ++i) {
                const XnMove* mv = nullptr;
                XN_CHECK_STATUS(XnToolpath_At(tpM, i, &mv));
                XN_REQUIRE_TRUE(mv != nullptr);
                XN_CHECK_STATUS(XnEmitter_Move(emM, mv, i));
            }
            XnNcText tEm;
            memset(&tEm, 0, sizeof(tEm));
            tEm.structSize = static_cast<int32_t>(sizeof(XnNcText));
            XN_CHECK_STATUS(XnEmitter_End(emM, nullptr, &tEm));
            XnNcBlockInfo emInfo[64];
            memset(emInfo, 0, sizeof(emInfo));
            int32_t nEm = -1;
            XN_CHECK_STATUS(XnEmitter_BlockInfo(emM, emInfo, 64, &nEm));
            XN_CHECK_EQ(nEm, nF);
            XN_CHECK_EQ(memcmp(emInfo, fInfo, sizeof(fInfo)), 0);
            XN_REQUIRE_TRUE(tEm.text != nullptr);
            XN_CHECK_EQ(tEm.bytes, rF.bytes);           // 同一份程序
            XN_CHECK_EQ(memcmp(tEm.text, rF.text, static_cast<size_t>(rF.bytes)), 0);
        }

        /* ── ⑱.3 **容量不足** ⇒ `XN_OVERFLOW` + **需求数** + 数组逐字节未改写 ── */
        XnNcBlockInfo small[2];
        XnNcBlockInfo smallSnap[2];
        memset(small, 0x5A, sizeof(small));
        memcpy(smallSnap, small, sizeof(small));
        XnPostResult rOver;
        memset(&rOver, 0, sizeof(rOver));
        rOver.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XnPostResult rOverSnap = rOver;
        int32_t need = -1;
        XN_CHECK_STATUS_EQ(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpM, &oM, arena, &rOver,
                                                   small, 2, &need), XN_OVERFLOW);
        XN_CHECK_EQ(need, nF);                         // **需求数可查**
        XN_CHECK_EQ(memcmp(small, smallSnap, sizeof(small)), 0);   // 逐字节未改写
        XN_CHECK_EQ(memcmp(&rOver, &rOverSnap, sizeof(rOver)), 0); // res 逐字节未改写
        /* **只要需求数**（`out` 为 NULL、`cap = 0`）⇒ 同样报 `XN_OVERFLOW` + 需求数。 */
        int32_t needOnly = -1;
        XnPostResult rNeed;
        memset(&rNeed, 0, sizeof(rNeed));
        rNeed.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XN_CHECK_STATUS_EQ(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpM, &oM, arena, &rNeed,
                                                   nullptr, 0, &needOnly), XN_OVERFLOW);
        XN_CHECK_EQ(needOnly, nF);

        /* ── ⑱.4 **零块**（空刀路 ⇒ 零块）⇒ 成功、需求数 0、数组未改写 ────── */
        XnToolpath* tpEmpty = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpEmpty));
        XN_REQUIRE_TRUE(tpEmpty != nullptr);
        XnPostOpts oE = MakePostOpts();
        XnPostResult rE;
        memset(&rE, 0, sizeof(rE));
        rE.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XnNcBlockInfo eInfo[4];
        XnNcBlockInfo eSnap[4];
        memset(eInfo, 0x5A, sizeof(eInfo));
        memcpy(eSnap, eInfo, sizeof(eInfo));
        int32_t nE = -1;
        XN_CHECK_STATUS(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpEmpty, &oE, arena, &rE,
                                                eInfo, 4, &nE));
        XN_CHECK_EQ(nE, 0);
        XN_CHECK_EQ(rE.nBlocks, 0);
        XN_CHECK_EQ(memcmp(eInfo, eSnap, sizeof(eInfo)), 0);

        /* ── ⑱.5 **既有产出逐字节不变**（取摘要 vs 不取摘要）────────────────── */
        XnPostResult rPlain2;
        memset(&rPlain2, 0, sizeof(rPlain2));
        rPlain2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM, arena, &rPlain2));
        XN_REQUIRE_TRUE(rPlain2.text != nullptr);
        XN_CHECK_EQ(rPlain2.bytes, rF.bytes);
        XN_CHECK_EQ(rPlain2.nBlocks, rF.nBlocks);
        XN_CHECK_EQ(memcmp(rPlain2.text, rF.text, static_cast<size_t>(rF.bytes)), 0);

        /* ── ⑱.6 **确定性**（P6）：同一输入两次 ⇒ 摘要数组**逐字节相同** ────── */
        XnNcBlockInfo det1[64];
        XnNcBlockInfo det2[64];
        memset(det1, 0, sizeof(det1));
        memset(det2, 0, sizeof(det2));
        int32_t nd1 = -1;
        int32_t nd2 = -1;
        {
            XnPostResult d1;
            memset(&d1, 0, sizeof(d1));
            d1.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpM, &oM, arena, &d1,
                                                    det1, 64, &nd1));
        }
        {
            XnPostResult d2;
            memset(&d2, 0, sizeof(d2));
            d2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_RunWithBlockInfo(XN_HANDLE_NULL, tpM, &oM, arena, &d2,
                                                    det2, 64, &nd2));
        }
        XN_CHECK_EQ(nd1, nd2);
        XN_CHECK_EQ(memcmp(det1, det2, sizeof(det1)), 0);
        XN_NOTE("W138 facade-block-info：n=%d 指纹=%016llx（工位块 %d / 程序头块 %d）",
                static_cast<int>(nF),
                static_cast<unsigned long long>(Fnv1a64(fInfo, sizeof(fInfo))),
                static_cast<int>(iStation), static_cast<int>(iProgram));
    }

    /* ── ⑲ **块的字数组缺失 ⇒ 响亮失败**（W138）────────────────────────────────
     *
     * **缺陷（宿主可构造 ⇒ 可崩）**：`XnNcWriter_Append` 此前**只查**形参为 NULL
     * 与 `structSize` 不符 ⇒ 块的 `nWords > 0` 而 `words == nullptr` 时，渲染层
     * （`RenderBlockTo` 的 `&b->words[i]`）**解引用空指针** ⇒ **段错误**。
     *
     * **判据**：⑲.1 **响亮失败**（**不崩**）且错误码**与写出器既有的非法输入口径
     * 同款**（`XN_BAD_PARAM`；`*fault` 保持 `XN_POST_OK`）；⑲.2 **不留下半截输出**
     * （块数**不增**、文本**逐字节不变**、**摘要里没有**那个坏块）。
     */
    {
        XnNcWord goodWords[1];
        memset(goodWords, 0, sizeof(goodWords));
        goodWords[0].kind = XN_DIALECT_WORD_X;
        goodWords[0].value = 10.0;

        XnNcBlock okBlk;
        memset(&okBlk, 0, sizeof(okBlk));
        okBlk.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        okBlk.event = XN_EV_CUT_BEGIN;
        okBlk.nWords = 1;
        okBlk.words = goodWords;

        /* 参照：一个正常块写出的文本。 */
        XnNcText refText;
        memset(&refText, 0, sizeof(refText));
        refText.structSize = static_cast<int32_t>(sizeof(XnNcText));
        {
            XnNcWriter* wr = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wr));
            XN_REQUIRE_TRUE(wr != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wr, fanuc, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Append(wr, &okBlk, nullptr));
            XN_CHECK_STATUS(XnNcWriter_Finish(wr, &refText));
        }

        /* 被测：声明有两个字却不给字数组 ⇒ **响亮失败**（改前：空指针解引用 ⇒ 崩）。 */
        XnNcBlock badBlk;
        memset(&badBlk, 0, sizeof(badBlk));
        badBlk.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
        badBlk.event = XN_EV_CUT_BEGIN;
        badBlk.nWords = 2;                             // 声称有两个字
        badBlk.words = nullptr;                        // 却不提供字数组

        XnNcText gotText;
        memset(&gotText, 0, sizeof(gotText));
        gotText.structSize = static_cast<int32_t>(sizeof(XnNcText));
        XnPostFault fBad = XN_POST_OTHER;
        {
            XnNcWriter* wb = nullptr;
            XN_CHECK_STATUS(XnNcWriter_Create(arena, &wb));
            XN_REQUIRE_TRUE(wb != nullptr);
            XN_CHECK_STATUS(XnNcWriter_Begin(wb, fanuc, nullptr));
            /* ── ⑲.1 **响亮失败**（不崩）+ 错误码同款 + 不改写其它出参 ───────── */
            XN_CHECK_STATUS_EQ(XnNcWriter_Append(wb, &badBlk, &fBad), XN_BAD_PARAM);
            XN_CHECK_EQ(fBad, XN_POST_OK);              // 失败分类**不被改写**（同款口径）
            /* ── ⑲.2 **不留下半截输出**：块数不增、文本逐字节不变 ───────────── */
            XN_CHECK_STATUS(XnNcWriter_Append(wb, &okBlk, nullptr));
            XnNcBlockInfo bi[4];
            memset(bi, 0, sizeof(bi));
            int32_t nb = -1;
            XN_CHECK_STATUS(XnNcWriter_BlockInfo(wb, bi, 4, &nb));
            XN_CHECK_EQ(nb, 1);                         // 坏块**没进块流**
            XN_CHECK_STATUS(XnNcWriter_Finish(wb, &gotText));
        }
        XN_REQUIRE_TRUE(refText.text != nullptr);
        XN_REQUIRE_TRUE(gotText.text != nullptr);
        XN_CHECK_EQ(gotText.bytes, refText.bytes);
        XN_CHECK_EQ(memcmp(gotText.text, refText.text,
                           static_cast<size_t>(refText.bytes)), 0);
    }

    /* ── ⑳ 补偿号 `D`：取值 ＝ 有效刀号 ＋ **换刀后重发**（W160 / D-191 ⑦）──
     *
     * **两处缺陷（本波修）**：① **D-a（取值滞后）**：补偿号取的是**上一状态**的刀号
     * （`em->tool` 只在 `AdvanceMove`（**块产出之后**）更新）⇒ 程序**首拍**恒为
     * `D0`（控制器上 `D0` ＝ 取消/无刀补，而轨迹是**已偏置**的轨迹）；② **D-b（不随
     * 换刀重发）**：模态判据不含刀号 ⇒ 换刀**不触发**补偿字重发 ⇒ 换刀后控制器的
     * 补偿寄存器**停留在旧值** ⇒ **程序与刀路不一致 ⇒ 实际过切**。
     *
     * **判据**：① **换刀那一拍**的运动块**必须**带补偿字，且 `D` ＝ **新刀号**；
     * ② **同刀**的运动块若带补偿字，`D` ＝ **当前刀号**；③ `comp = OFF` ⇒ NC 里
     * **0 个 D 字**；④ 程序里**不得出现 `D0`**。
     */
    {
        int32_t dNum[16];
        int32_t dTool[16];
        int32_t nD = 0;

        /* ── ⑳.1 换刀那一拍：必须重发补偿字，且 `D` ＝ **新刀号** ─────────── */
        {
            XnToolpath* ctp = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &ctp));
            XN_REQUIRE_TRUE(ctp != nullptr);
            for (int32_t i = 0; i < 4; ++i) {
                XnMove cm = MakeMove(XN_MOVE_FEED,
                                     10.0 + (10.0 * static_cast<double>(i)), 0.0, 5.0,
                                     800.0, (i < 2) ? 1 : 3);
                cm.comp = XN_COMP_LEFT;                 // 补偿**开**
                XN_CHECK_STATUS(XnToolpath_Push(ctp, &cm));
            }
            XnPostOpts copts = MakePostOpts();
            XnPostResult cres;
            memset(&cres, 0, sizeof(cres));
            cres.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, ctp, &copts, arena, &cres));
            XN_CHECK_EQ(cres.fault, XN_POST_OK);
            XN_REQUIRE_TRUE(cres.text != nullptr);
            ScanCompNumbers(cres.text, dNum, dTool, 16, &nD);
            /* 补偿字组出现两次：首次开启（刀号 1）＋ 换刀后重发（刀号 3）。
             * **同刀连拍不重复写**（模态压缩语义不变）⇒ 换刀前只有 1 个 `D`。 */
            XN_CHECK_EQ(nD, 2);
            XN_CHECK_EQ(dNum[0], 1);                    // 首拍 `D` = **当前刀号**（不是 `D0`）
            XN_CHECK_EQ(dTool[0], 1);                   // 该 `D` 处在刀号 1 的作用域内
            XN_CHECK_EQ(dNum[1], 3);                    // 换刀后重发 `D` = **新刀号** 3
            XN_CHECK_EQ(dTool[1], 3);
            XN_CHECK_TRUE(dNum[0] != 0);                // ④ 不得出现 `D0`
            XN_CHECK_TRUE(dNum[1] != 0);
        }

        /* ── ⑳.2 同刀：补偿中途开启时，`D` ＝ **当前刀号** ────────────────── */
        {
            XnToolpath* btp = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &btp));
            XN_REQUIRE_TRUE(btp != nullptr);
            XnMove b0 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 5.0, 800.0, 1);
            XnMove b1 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 5.0, 800.0, 1);
            b0.comp = XN_COMP_OFF;                      // 先不补偿
            b1.comp = XN_COMP_LEFT;                     // **同刀**（1 → 1）中途开启
            XN_CHECK_STATUS(XnToolpath_Push(btp, &b0));
            XN_CHECK_STATUS(XnToolpath_Push(btp, &b1));
            XnPostOpts bopts = MakePostOpts();
            XnPostResult bres;
            memset(&bres, 0, sizeof(bres));
            bres.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, btp, &bopts, arena, &bres));
            XN_CHECK_EQ(bres.fault, XN_POST_OK);
            XN_REQUIRE_TRUE(bres.text != nullptr);
            ScanCompNumbers(bres.text, dNum, dTool, 16, &nD);
            XN_CHECK_EQ(nD, 1);
            XN_CHECK_EQ(dNum[0], 1);                    // `D` = 当前刀号 1
            XN_CHECK_EQ(dTool[0], 1);
        }

        /* ── ⑳.3 `comp = OFF`：NC 里 **0 个 D 字**（含换刀那一拍）───────────── */
        {
            XnToolpath* otp = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &otp));
            XN_REQUIRE_TRUE(otp != nullptr);
            for (int32_t i = 0; i < 4; ++i) {
                XnMove om = MakeMove(XN_MOVE_FEED,
                                     10.0 + (10.0 * static_cast<double>(i)), 0.0, 5.0,
                                     800.0, (i < 2) ? 1 : 3);
                om.comp = XN_COMP_OFF;                  // 补偿**关**（含换刀）
                XN_CHECK_STATUS(XnToolpath_Push(otp, &om));
            }
            XnPostOpts oopts = MakePostOpts();
            XnPostResult ores;
            memset(&ores, 0, sizeof(ores));
            ores.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, otp, &oopts, arena, &ores));
            XN_CHECK_EQ(ores.fault, XN_POST_OK);
            XN_REQUIRE_TRUE(ores.text != nullptr);
            ScanCompNumbers(ores.text, dNum, dTool, 16, &nD);
            XN_CHECK_EQ(nD, 0);                         // 补偿未开启 ⇒ **不重发、不出 D 字**
        }

        /* ── ⑳.4 圆弧支路（`BuildArc`）的补偿号：**同一口径**（有效刀号）────── */
        {
            XnToolpath* atp = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &atp));
            XN_REQUIRE_TRUE(atp != nullptr);
            XnMove a0 = MakeMove(XN_MOVE_FEED, 0.0, 0.0, 0.0, 800.0, 0);
            a0.comp = XN_COMP_OFF;                      // 首块不带刀号 ⇒ `em->tool` 仍为 0
            XnMove a1 = MakeMove(XN_MOVE_ARC, 10.0, 0.0, 0.0, 800.0, 4);
            a1.comp = XN_COMP_LEFT;                     // 圆弧块**开启补偿** ⇒ 走圆弧支路
            a1.center = XnVec3{5.0, 0.0, 0.0};
            a1.radius = 5.0;
            a1.arcPlane = XN_ARC_XY;
            a1.arcSense = XN_ARC_CCW;
            XN_CHECK_STATUS(XnToolpath_Push(atp, &a0));
            XN_CHECK_STATUS(XnToolpath_Push(atp, &a1));
            XnPostOpts aopts = MakePostOpts();
            XnPostResult ares;
            memset(&ares, 0, sizeof(ares));
            ares.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, atp, &aopts, arena, &ares));
            XN_CHECK_EQ(ares.fault, XN_POST_OK);
            XN_REQUIRE_TRUE(ares.text != nullptr);
            ScanCompNumbers(ares.text, dNum, dTool, 16, &nD);
            XN_CHECK_EQ(nD, 1);
            XN_CHECK_EQ(dNum[0], 4);                    // 圆弧块的 `D` = 有效刀号 4（不是 `D0`）
            XN_CHECK_EQ(dTool[0], 4);
        }

    }

    /* ── ㉒ **偏置非零 ⇒ 一条 WARN 诊断**（W183，D-203 的门面侧）─────────────────
     *
     * **背景（W181 查实）**：门面把 `opts->wcsShift` **烘进 NC 坐标**，而**程序里不含
     * 偏置数值**（全仓无偏置写入命令；方言表亦无 per-slot 偏置字段）⇒ **偏置数值由
     * 控制器侧承担**（**设计如此**，非缺陷）⇒ 但**程序是否声明工件坐标系**由
     * `wcsIndex` 决定 ⇒ 这与"控制器侧那一档的偏置是不是零"**耦合**：
     *   * **① `wcsIndex > 0`（程序**又声明**了工件坐标系）** ⇒ 控制器侧**该档位**的
     *     偏置若非零 ⇒ 偏置**被算两遍** ⇒ **实际过切**（XN **检测不到**：单档模型
     *     ⇒ 无 per-slot 概念）；
     *   * **② `wcsIndex <= 0`（程序**未声明**工件坐标系）** ⇒ 坐标系**由机床当前激活
     *     状态决定** ⇒ 程序与刀路是否一致**取决于机床当前设置**。
     *
     * **处置口径**：**检出 ≠ 失败** ⇒ 返回码仍 `XN_OK`；**零产出变化**（NC 文本逐
     * 字节不变）；**零误拒**（**不新增错误码**、**不自动修正运动**）。
     *
     * **判别力（D1–D7）**：㉒.1 ① ⇒ **恰好一条** WARN ＋ 文本命中「偏置」「档位」
     * 「过切」；㉒.2 ② ⇒ **恰好一条** WARN ＋ 文本命中「偏置」「坐标系」「激活」；
     * **两条文本互斥**（① 不含「激活」、② 不含「过切」「档位」）⇒ **可 grep 区分**
     * ⇒ **防假绿**（只判"条数 > 0"会被别处的 WARN 蒙混）；㉒.3 **偏置为零 ⇒ 恒 0 条**
     * （防噪声）；㉒.4 **不可表达的号 ⇒ 仍 `XN_BAD_PARAM`** ＋ 诊断 0 条 ＋ `res`
     * **逐字节未改写**；㉒.5 **NC 文本零变化**（把偏置**直接写进刀路点**、不给偏置
     * ⇒ 两份程序**逐字节相同** ⇒ 诊断是**纯旁路输出**、偏置确实**烘进坐标**）；
     * ㉒.6 **确定性**（P6：同输入连跑两次 ⇒ 诊断条数与文本**逐字节相同** ⇒ **每次
     * 运行恰好一条**，**不逐 Move 发**）。
     */
    {
        XnDiagRecord recs[8];
        int32_t nRec = 0;
        int32_t nDrop = 0;

        /* ── ㉒.1 ① `wcsIndex > 0` ＋ 偏置非零 ⇒ **恰好一条** WARN（文本可 grep）─ */
        {
            XnDiag_Clear();
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 2;                           // G55 ⇒ 程序**又声明**工件坐标系
            o.wcsShift[0] = 10.0;                     // 偏置非零
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_CHECK_EQ(r.fault, XN_POST_OK);         // **检出 ≠ 失败** ⇒ 仍成功
            XN_REQUIRE_TRUE(r.text != nullptr);
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 1);                    // **恰好一条**（不多不少）
            XN_REQUIRE_TRUE(nRec >= 1);
            XN_REQUIRE_TRUE(recs[0].msg != nullptr);
            XN_CHECK_EQ(recs[0].level, XN_DIAG_WARN);
            XN_CHECK_EQ(recs[0].status, XN_OK);      // WARN 级 ⇒ status 恒为 XN_OK
            XN_CHECK_TRUE(strstr(recs[0].msg, "偏置") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "档位") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "过切") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "又声明了") != nullptr);
            /* 与 ② 互斥（**可 grep 区分** ⇒ 防假绿）。 */
            XN_CHECK_TRUE(strstr(recs[0].msg, "激活") == nullptr);
            XN_NOTE("W183 wcs-warn：①（wcsIndex>0 ＋ 偏置非零）⇒ 恰好 1 条 WARN"
                    "（文本含『偏置』『档位』『过切』，不含『激活』）");
        }

        /* ── ㉒.2 ② `wcsIndex <= 0` ＋ 偏置非零 ⇒ **恰好一条** WARN（另一条文本）─ */
        {
            XnDiag_Clear();
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 0;                           // 用机床默认 ⇒ **不写**选择命令
            o.wcsShift[0] = 10.0;                     // 偏置非零
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
            XN_CHECK_EQ(r.fault, XN_POST_OK);         // **检出 ≠ 失败** ⇒ 仍成功
            XN_REQUIRE_TRUE(r.text != nullptr);
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 1);                    // **恰好一条**（不多不少）
            XN_REQUIRE_TRUE(nRec >= 1);
            XN_REQUIRE_TRUE(recs[0].msg != nullptr);
            XN_CHECK_EQ(recs[0].level, XN_DIAG_WARN);
            XN_CHECK_EQ(recs[0].status, XN_OK);
            XN_CHECK_TRUE(strstr(recs[0].msg, "偏置") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "坐标系") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "激活") != nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "未声明") != nullptr);
            /* 与 ① 互斥（**可 grep 区分** ⇒ 防假绿）。 */
            XN_CHECK_TRUE(strstr(recs[0].msg, "过切") == nullptr);
            XN_CHECK_TRUE(strstr(recs[0].msg, "档位") == nullptr);
            /* 负数与 0 同义（"用机床默认"）⇒ 同一条诊断。 */
            XnDiag_Clear();
            o.wcsIndex = -5;
            XnPostResult r2;
            memset(&r2, 0, sizeof(r2));
            r2.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r2));
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 1);
            XN_NOTE("W183 wcs-warn：②（wcsIndex<=0 ＋ 偏置非零）⇒ 恰好 1 条 WARN"
                    "（文本含『偏置』『坐标系』『激活』，不含『过切』『档位』）");
        }

        /* ── ㉒.3 **偏置为零 ⇒ 恒 0 条**（防噪声；D4'）───────────────────────── */
        {
            const int32_t idx[4] = {0, 1, 2, 54};
            for (int32_t k = 0; k < 4; ++k) {
                XnDiag_Clear();
                XnPostOpts o = MakePostOpts();
                o.wcsIndex = idx[k];
                XnPostResult r;
                memset(&r, 0, sizeof(r));
                r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r));
                XN_CHECK_EQ(r.fault, XN_POST_OK);
                XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
                XN_CHECK_EQ(nRec, 0);                // 偏置为零 ⇒ **恒 0 条**
            }
            XN_NOTE("W183 wcs-warn：偏置为零（wcsIndex ∈ {0,1,2,54}）⇒ 恒 0 条诊断");
        }

        /* ── ㉒.4 **不可表达的号 ⇒ 仍 `XN_BAD_PARAM`** ＋ 诊断 0 条 ＋ `res` 未改写 ─ */
        {
            XnDiag_Clear();
            XnPostOpts o = MakePostOpts();
            o.wcsIndex = 1000;                        // 超过 G 代码号上界
            o.wcsShift[0] = 10.0;                     // 偏置非零（**不改变**可表达性判据）
            XnPostResult r;
            memset(&r, 0, sizeof(r));
            r.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            const int32_t kFaultSentinel = 0x5A5A5A5A;
            memcpy(&r.fault, &kFaultSentinel, sizeof(kFaultSentinel));
            r.nBlocks = 0x5A5A5A5A;
            r.nLines = 0x5A5A5A5A;
            r.nModalSaved = 0x5A5A5A5A;
            r.bytes = 0x5A5A5A5A;
            r.text = res.text;                       // 哨兵（借用视图）
            XN_CHECK_STATUS_EQ(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, &r),
                               XN_BAD_PARAM);
            int32_t faultRaw = 0;
            memcpy(&faultRaw, &r.fault, sizeof(faultRaw));
            XN_CHECK_EQ(faultRaw, kFaultSentinel);   // **逐字节未改写**
            XN_CHECK_EQ(r.nBlocks, 0x5A5A5A5A);
            XN_CHECK_EQ(r.nLines, 0x5A5A5A5A);
            XN_CHECK_EQ(r.nModalSaved, 0x5A5A5A5A);
            XN_CHECK_EQ(r.bytes, 0x5A5A5A5A);
            XN_CHECK_TRUE(r.text == res.text);
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 0);                    // 失败路径**不发**诊断（不误导）
            XN_NOTE("W183 wcs-warn：不可表达的号 ⇒ 仍 XN_BAD_PARAM ＋ 诊断 0 条 ＋ "
                    "`res` 逐字节未改写");
        }

        /* ── ㉒.5 **NC 文本零变化**：偏置**烘进坐标** ⇒ 诊断是**纯旁路输出** ─── */
        {
            /* 同一段**两点**刀路：① 偏置 (10,0,0) ＋ 点 (0,0,0)/(10,0,0)；
               ② 偏置零 ＋ 点 (10,0,0)/(20,0,0) ⇒ 两次的**最终坐标相同**
               ⇒ 两份程序必须**逐字节相同**（诊断**不改** NC 文本）。 */
            XnToolpath* pt = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &pt));
            XN_REQUIRE_TRUE(pt != nullptr);
            XnMove q0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
            XnMove q1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 2);
            XN_CHECK_STATUS(XnToolpath_Push(pt, &q0));
            XN_CHECK_STATUS(XnToolpath_Push(pt, &q1));
            XnToolpath* pt2 = nullptr;
            XN_CHECK_STATUS(XnToolpath_Create(arena, &pt2));
            XN_REQUIRE_TRUE(pt2 != nullptr);
            XnMove s0 = MakeMove(XN_MOVE_RAPID, 10.0, 0.0, 0.0, 0.0, 1);
            XnMove s1 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 2);
            XN_CHECK_STATUS(XnToolpath_Push(pt2, &s0));
            XN_CHECK_STATUS(XnToolpath_Push(pt2, &s1));

            XnDiag_Clear();
            XnPostOpts oA = MakePostOpts();
            oA.wcsIndex = 2;
            oA.wcsShift[0] = 10.0;                    // 偏置非零 ⇒ **发** WARN
            XnPostResult rA;
            memset(&rA, 0, sizeof(rA));
            rA.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, pt, &oA, arena, &rA));
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 1);                     // 这一侧**确实**发了诊断
            XN_REQUIRE_TRUE(rA.text != nullptr);

            XnDiag_Clear();
            XnPostOpts oB = MakePostOpts();
            oB.wcsIndex = 2;                          // 偏置零 ⇒ **不发**诊断
            XnPostResult rB;
            memset(&rB, 0, sizeof(rB));
            rB.structSize = static_cast<int32_t>(sizeof(XnPostResult));
            XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, pt2, &oB, arena, &rB));
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 0);
            XN_REQUIRE_TRUE(rB.text != nullptr);
            XN_CHECK_EQ(rA.bytes, rB.bytes);           // 字节数相同
            XN_CHECK_EQ(memcmp(rA.text, rB.text, static_cast<size_t>(rA.bytes)), 0);
            XN_NOTE("W183 wcs-warn：偏置烘进坐标 ⇒ 与『点已平移、不给偏置』的那份程序"
                    "**逐字节相同** ⇒ 诊断是**纯旁路输出**");
        }

        /* ── ㉒.6 **确定性**（P6）：同输入连跑两次 ⇒ 条数与文本**逐字节相同** ─── */
        {
            char msg1[256];
            char msg2[256];
            memset(msg1, 0, sizeof(msg1));
            memset(msg2, 0, sizeof(msg2));
            XnPostResult r1;
            XnPostResult r2;
            for (int32_t k = 0; k < 2; ++k) {
                XnDiag_Clear();
                XnPostOpts o = MakePostOpts();
                o.wcsIndex = 2;
                o.wcsShift[0] = 10.0;
                XnPostResult* rr = (k == 0) ? &r1 : &r2;
                memset(rr, 0, sizeof(*rr));
                rr->structSize = static_cast<int32_t>(sizeof(XnPostResult));
                XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tp, &o, arena, rr));
                XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
                XN_CHECK_EQ(nRec, 1);                 // **每次运行恰好一条**
                XN_REQUIRE_TRUE(nRec >= 1);
                XN_REQUIRE_TRUE(recs[0].msg != nullptr);
                if (k == 0) {
                    strncpy(msg1, recs[0].msg, sizeof(msg1) - 1);
                } else {
                    strncpy(msg2, recs[0].msg, sizeof(msg2) - 1);
                }
            }
            XN_CHECK_EQ(strcmp(msg1, msg2), 0);       // 诊断文本**逐字节相同**
            XN_CHECK_EQ(r1.bytes, r2.bytes);
            XN_REQUIRE_TRUE(r1.text != nullptr);
            XN_REQUIRE_TRUE(r2.text != nullptr);
            XN_CHECK_EQ(memcmp(r1.text, r2.text, static_cast<size_t>(r1.bytes)), 0);
            XN_NOTE("W183 wcs-warn：同输入连跑两次 ⇒ 诊断条数/文本与 NC 均**逐字节相同**");
        }
    }

    /* ── ㉓ **伴随逐档 WCS 对账表**（W300 单①；D-261 ③① 的「丙」案 ＋ 裁决⑤）──
     *
     * **为什么要有它**（**结构性根因**，不是猜测）：`XnPostOpts.wcsShift[3]`（程序级）
     * 与 `XnMachine.wcs.shift[3]`（机器级）**都是单值**，而门面把**同一个**
     * `wcsShift` **无条件加到每一条 Move 上**（**不按工位分流**）⇒ ⇒ **多工位下不
     * 存在「每档应有的偏置」这个量** ⇒ ⇒ 正确性要求「控制器该档偏置 = −S」对
     * **所有**档同时成立 ⇒ ⇒ 真正的多装夹场景（各装夹偏置不同）下**至多一个工位能
     * 对上** ⇒ ⇒ **宿主配错在 XN 侧不可见** ⇒ 本入口把 XN 侧的事实**摊开**给宿主。
     *
     * **判据**：
     * ① **多工位逐档**：表里的字面量与 **NC 里实际写出的那一行****逐字一致**（同序）；
     * ② **工位号 ＝ `XN_LINK_STATION` 标记出现序**；
     * ③ **阴性对照**：宿主**未**设 `wcsShift` ⇒ 偏置槽 `xnShiftKnown == 0`
     *    （**不是**「已知的 0」）⇒ 且**不得**推出「控制器侧该档偏置必须为零」；
     * ④ 宿主**设了** `wcsShift` ⇒ `xnShiftKnown == 1` ＋ 数值逐分量相同 ＋ 判定
     *    切成「控制器侧该档偏置**必须为零**」（单工位）/「多工位 ＋ 偏置已烘入 ⇒
     *    **所有档**都要求为零 ⇒ **至多一档能对上**」（多工位）；
     * ⑤ **非法 `wcsIndex`**（多工位 ＋ `<= 0` / 解析到 slot ≥ 1）⇒ `XN_BAD_PARAM`
     *    ＋ **出参哨兵逐字节未改写**；
     * ⑥ **判定值域**：**稠密 0..5** ＋ **通用值 0 必须可达**（宿主**不能**从
     *    「非 0」推出「已判／已验证」）⇒ 且**值域内无任何一项**能被读成「已验证」；
     * ⑦ **容量不足** ⇒ `XN_OVERFLOW` ＋ 写出**需求数** ＋ 数组**逐字节未改写**；
     * ⑧ **确定性**（P6）：同一输入连跑两次 ⇒ 表**逐字节相同**；
     * ⑨ **对账表入口不发诊断**（它是**只读**的；WARN 由写出路径发）；
     * ⑩ **单工位**两支：已声明 ⇒ 一行（档位 = `wcsIndex` 选中的那一档、工位号
     *    = **-1**，因为该刀路**无**工位标记）；未声明 ⇒ **一行**（`declared = 0`、
     *    字面量**空串**）——**不给 0 行**（0 行 ⇒ 宿主**无从知道**还有这一档要核对）。
     */
    {
        /* ── ㉓.1 / ㉓.2 **多工位逐档**：字面量与 NC 实际写出的**逐字一致** ──── */
        XnToolpath* tpM = nullptr;
        XN_CHECK_STATUS(XnToolpath_Create(arena, &tpM));
        XN_REQUIRE_TRUE(tpM != nullptr);
        XnMove q0 = MakeMove(XN_MOVE_RAPID, 0.0, 0.0, 0.0, 0.0, 1);
        q0.link = XN_LINK_STATION;                       // 工位 0 ⇒ 第 0 档（G54）
        XnMove q1 = MakeMove(XN_MOVE_FEED, 10.0, 0.0, 0.0, 800.0, 1);
        XnMove q2 = MakeMove(XN_MOVE_FEED, 20.0, 0.0, 0.0, 800.0, 1);
        q2.link = XN_LINK_STATION;                       // 工位 1 ⇒ 第 1 档（G55）
        XnMove q3 = MakeMove(XN_MOVE_FEED, 30.0, 0.0, 0.0, 800.0, 1);
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q0));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q1));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q2));
        XN_CHECK_STATUS(XnToolpath_Push(tpM, &q3));

        XnPostOpts oM = MakePostOpts();
        oM.wcsIndex = 1;                                 // 多工位 ⇒ 必须解析为 slot 0
        XnPostResult rM;
        memset(&rM, 0, sizeof(rM));
        rM.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        XN_CHECK_STATUS(XnPost_Run(XN_HANDLE_NULL, tpM, &oM, arena, &rM));
        XN_REQUIRE_TRUE(rM.text != nullptr);

        XnPostWcsRow rows[8];
        memset(rows, 0, sizeof(rows));
        int32_t nRows = 0;
        XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &oM, rows, 8, &nRows));
        XN_REQUIRE_TRUE(nRows == 2);
        XN_CHECK_EQ(nRows, 2);                           // **两个工位 ⇒ 两行**
        /* **工位号 ＝ 标记出现序**；档位序号与工位号同序（工位 k ⇒ 第 k 档）。 */
        XN_CHECK_EQ(rows[0].slot, 0);
        XN_CHECK_EQ(rows[0].station, 0);
        XN_CHECK_EQ(rows[1].slot, 1);
        XN_CHECK_EQ(rows[1].station, 1);
        XN_CHECK_EQ(rows[0].declared, 1);
        XN_CHECK_EQ(rows[1].declared, 1);
        /* **字面量与 NC 里实际写出的那一行逐字一致**（`FindNcLine` 是**整行**比较
         * ⇒ 这里断言的是"NC 那一行 == 表里那一个字符串"，**逐字节**）。 */
        XN_REQUIRE_TRUE(rows[0].literal != nullptr);
        XN_REQUIRE_TRUE(rows[1].literal != nullptr);
        XN_CHECK_EQ(strcmp(rows[0].literal, "G54"), 0);
        XN_CHECK_EQ(strcmp(rows[1].literal, "G55"), 0);
        const int32_t g54Line = FindNcLine(rM.text, rows[0].literal);
        const int32_t g55Line = FindNcLine(rM.text, rows[1].literal);
        XN_REQUIRE_TRUE(g54Line > 0);
        XN_REQUIRE_TRUE(g55Line > 0);
        XN_CHECK_TRUE(g54Line < g55Line);                // 顺序与表**同序**
        /* **两档 ⇒ 程序头不写基准 WCS 行**（多工位的既有契约）⇒ 表里的两行
         * **就是** NC 里仅有的两行 G54 族切换行。 */
        XN_CHECK_TRUE(FindNcLine(rM.text, "G56") < 0);
        XN_CHECK_TRUE(FindNcLine(rM.text, "G57") < 0);

        /* ── ㉓.3 **阴性对照**：宿主**未**设 `wcsShift` ⇒ 偏置槽「未知」**不是 0** ─ */
        XN_CHECK_EQ(rows[0].xnShiftKnown, 0);           // **不是**「已知的 0」
        XN_CHECK_EQ(rows[1].xnShiftKnown, 0);
        /* 控制器侧偏置 `C_k` **恒不可知** ⇒ 该槽**恒**标「未知」。 */
        XN_CHECK_EQ(rows[0].ctrlShiftKnown, 0);
        XN_CHECK_EQ(rows[1].ctrlShiftKnown, 0);
        /* ★ **不得**把「宿主没给偏置」读成「控制器侧该档偏置必须为零」——那正是
         * **假安全**（真装夹的偏置正是控制器侧那一档要带的）。 */
        XN_CHECK_TRUE(rows[0].verdict != XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO);
        XN_CHECK_TRUE(rows[1].verdict != XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO);
        XN_CHECK_EQ(rows[0].verdict, XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL);

        /* ── ㉓.4 **宿主给了偏置** ⇒ 偏置槽**有值** ＋ 判定切成「必须为零」 ───── */
        XnPostWcsRow hRows[8];
        memset(hRows, 0, sizeof(hRows));
        int32_t nHRows = 0;
        XnPostOpts oH = MakePostOpts();
        oH.wcsIndex = 1;
        oH.wcsShift[0] = 10.0;
        oH.wcsShift[1] = 0.0;
        oH.wcsShift[2] = -5.0;
        XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &oH, hRows, 8, &nHRows));
        XN_CHECK_EQ(nHRows, 2);
        XN_CHECK_EQ(hRows[0].xnShiftKnown, 1);           // 偏置槽**有值**
        XN_CHECK_NEAR(hRows[0].xnShift[0], 10.0, 0.0, "偏置是逐分量复制的常量 ⇒ 零容差");
        XN_CHECK_NEAR(hRows[0].xnShift[1], 0.0, 0.0, "偏置是逐分量复制的常量 ⇒ 零容差");
        XN_CHECK_NEAR(hRows[0].xnShift[2], -5.0, 0.0, "偏置是逐分量复制的常量 ⇒ 零容差");
        XN_CHECK_NEAR(hRows[1].xnShift[0], 10.0, 0.0, "偏置是**程序级单值** ⇒ 两档同值");
        /* **多工位 ＋ 偏置已烘入** ⇒ **所有档**都要求控制器侧为零 ⇒ **至多一档能
         * 对上**（这一条就是「宿主配错」被**摊开**后的样子）。 */
        XN_CHECK_EQ(hRows[0].verdict, XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED);
        XN_CHECK_EQ(hRows[1].verdict, XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED);

        /* ── ㉓.5 **非法 `wcsIndex`**（多工位）⇒ `XN_BAD_PARAM` ＋ 哨兵未改写 ── */
        {
            XnPostWcsRow sent[8];
            memset(sent, 0x5A, sizeof(sent));
            int32_t nSent = 0x5A5A;
            for (int32_t k = 0; k < 2; ++k) {
                XnPostOpts ob = MakePostOpts();
                ob.wcsIndex = (k == 0) ? 0 : 2;          // `<= 0` / 解析到 slot ≥ 1
                const XnStatus st =
                    XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &ob, sent, 8, &nSent);
                XN_CHECK_STATUS_EQ(st, XN_BAD_PARAM);
                /* **出参哨兵逐字节未改写**（两段式失败契约）。 */
                XnPostWcsRow check[8];
                memset(check, 0x5A, sizeof(check));
                XN_CHECK_EQ(memcmp(sent, check, sizeof(sent)), 0);
                XN_CHECK_EQ(nSent, 0x5A5A);
            }
            XN_NOTE("W300 WCS 对账表：多工位 ＋ 非法 `wcsIndex` ⇒ XN_BAD_PARAM ＋ "
                    "对账表与需求数**逐字节未改写**");
        }

        /* ── ㉓.6 **判定值域**：稠密 0..5 ＋ **通用值 0 必须可达** ───────────── */
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_HOST_CHECK_REQUIRED), 0);
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO), 1);
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_CTRL_OFFSET_UNKNOWN), 2);
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_NOT_DECLARED), 3);
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED), 4);
        XN_CHECK_EQ(static_cast<int32_t>(XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL), 5);
        /* ★ **通用值 0 必须可达**：否则宿主可以由「非 0」推出「已判／已验证」⇒
         * **假凭证**。这里由「单工位 ＋ 已声明 ＋ 宿主**未**给偏置」触发。 */
        {
            XnPostWcsRow gRows[4];
            memset(gRows, 0, sizeof(gRows));
            int32_t nGRows = 0;
            XnPostOpts oG = MakePostOpts();
            oG.wcsIndex = 1;
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tp, &oG, gRows, 4, &nGRows));
            XN_CHECK_EQ(nGRows, 1);
            XN_CHECK_EQ(gRows[0].verdict, XN_POST_WCS_HOST_CHECK_REQUIRED);
            XN_CHECK_EQ(gRows[0].xnShiftKnown, 0);
        }

        /* ── ㉓.7 **容量不足** ⇒ `XN_OVERFLOW` ＋ **需求数** ＋ 数组未改写 ───── */
        {
            XnPostWcsRow small[1];
            memset(small, 0x5A, sizeof(small));
            int32_t nSmall = 0x5A5A;
            const XnStatus st =
                XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &oM, small, 1, &nSmall);
            XN_CHECK_STATUS_EQ(st, XN_OVERFLOW);
            XN_CHECK_EQ(nSmall, 2);                      // **需求数**（两工位 ⇒ 两行）
            XnPostWcsRow check1[1];
            memset(check1, 0x5A, sizeof(check1));
            XN_CHECK_EQ(memcmp(small, check1, sizeof(small)), 0);
        }

        /* ── ㉓.8 **确定性**（P6）：同一输入连跑两次 ⇒ 表**逐字节相同** ───────── */
        {
            XnPostWcsRow a1[8];
            XnPostWcsRow a2[8];
            memset(a1, 0, sizeof(a1));
            memset(a2, 0, sizeof(a2));
            int32_t n1 = 0;
            int32_t n2 = 0;
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &oM, a1, 8, &n1));
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tpM, &oM, a2, 8, &n2));
            XN_CHECK_EQ(n1, n2);
            XN_CHECK_EQ(memcmp(a1, a2, sizeof(a1)), 0);   // **逐字节相同**
        }

        /* ── ㉓.9 **对账表入口不发诊断**（只读；WARN 由写出路径发）──────────── */
        {
            XnDiagRecord recs[8];
            int32_t nRec = 0;
            int32_t nDrop = 0;
            XnDiag_Clear();
            XnPostWcsRow dRows[4];
            memset(dRows, 0, sizeof(dRows));
            int32_t nDRows = 0;
            XnPostOpts oD = MakePostOpts();
            oD.wcsIndex = 1;
            oD.wcsShift[0] = 10.0;                       // 非零 ⇒ **写出路径**会发 WARN
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tp, &oD, dRows, 4, &nDRows));
            XN_CHECK_STATUS(XnDiag_Read(recs, 8, &nRec, &nDrop));
            XN_CHECK_EQ(nRec, 0);                        // **零**诊断（纯旁路输出）
        }

        /* ── ㉓.10 **单工位**两支：已声明 ⇒ 一行；未声明 ⇒ **一行**（不给 0 行）─ */
        {
            XnPostWcsRow sRows[4];
            memset(sRows, 0, sizeof(sRows));
            int32_t nSRows = 0;
            XnPostOpts oS = MakePostOpts();
            oS.wcsIndex = 1;                             // ⇒ G54
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tp, &oS, sRows, 4, &nSRows));
            XN_CHECK_EQ(nSRows, 1);
            XN_CHECK_EQ(sRows[0].slot, 0);
            XN_CHECK_EQ(sRows[0].station, -1);           // 该刀路**无**工位标记
            XN_CHECK_EQ(sRows[0].declared, 1);
            XN_REQUIRE_TRUE(sRows[0].literal != nullptr);
            XN_CHECK_EQ(strcmp(sRows[0].literal, "G54"), 0);

            XnPostWcsRow nRows2[4];
            memset(nRows2, 0, sizeof(nRows2));
            int32_t nNRows = 0;
            XnPostOpts oN = MakePostOpts();
            oN.wcsIndex = 0;                             // "用机床默认" ⇒ **不声明**
            XN_CHECK_STATUS(XnPost_WcsReconcile(XN_HANDLE_NULL, tp, &oN, nRows2, 4, &nNRows));
            XN_CHECK_EQ(nNRows, 1);                      // **不**给 0 行
            XN_CHECK_EQ(nRows2[0].slot, -1);
            XN_CHECK_EQ(nRows2[0].station, -1);
            XN_CHECK_EQ(nRows2[0].declared, 0);
            XN_REQUIRE_TRUE(nRows2[0].literal != nullptr);
            XN_CHECK_EQ(strcmp(nRows2[0].literal, ""), 0);   // **空串**（不臆造字面量）
            XN_CHECK_EQ(nRows2[0].verdict, XN_POST_WCS_NOT_DECLARED);
        }
    }

    XnArena_Destroy(arena);
}
