/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Emitter.cpp
 *  模块:   post（L10 后处理） / emitter（事件驱动状态机）
 *  职责:   消费 Move IR 的事件流，推进模态状态并产出 NC 块
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **事件驱动而非遍历翻译**（11 篇 §4）：上下文完整性（上一块写了什么、当前
 *      在哪个平面、切削是否已开始）收敛到**唯一的状态机**里；方言表只声明"遇到
 *      某个事件时写什么命令字面量"。本层**不得出现任何具体命令字面量**——一切
 *      取自方言表（`Dialect.h`），这是"一条刀轨多机复用"的技术前提。
 *
 *      **IR 表达意图，方言决定怎么写**（ADR-1 / 08 篇 §2.1）：`XN_MOVE_TROCHOID`
 *      之类的复合动作**不在 IR 里展开**——展开与否由方言的能力位决定。摆线在
 *      本层的处置见下方"契约缺口"②。
 *
 *      **模态闭合是硬要求**（11 篇 §5）：任何"状态可能被外部改变"的位置（程序头、
 *      程序尾、子程序入口/出口、换刀点、圆弧前后、循环前后）**强制全量输出**，
 *      且程序尾与子程序返回处**把活动模态写回**。判据取自 `Modal.h` 的
 *      `XnModal_Decide`（纯函数），状态推进只在本文件一处发生——这是"判据说省、
 *      状态机说写"不会打架的唯一保证。
 *
 *      **不自动修正运动**（20 篇 §4.3）：超限、不可表达、关节角缺失，一律**报错**
 *      并停止翻译，绝不裁剪、绝不用近似代替、绝不沿用上一组角度顶替。
 *
 *      **方言上限由"只写不读"改为"可强制"**（rev8，0.2.0 清单第 4 项）：方言表的
 *      `feedMax` / `rapidMax` 此前在**全树**无任何读点（W88 / W95 的 **NA** 处置）
 *      ⇒ 用户设 `feedMax = 5000` 得**零强制**（静默无操作）。现按"**显式拒绝 +
 *      告警**"落地（AGENTS.md §3.3「不自动修正」）：① 方言表**自身非法**（上限
 *      非有限）⇒ `XnDialect_Validate` 报 `XN_BAD_PARAM`（**调用方责任**，见
 *      `src/Post/Dialect.cpp`）；② 刀路进给**超出**上限 ⇒ 本层**发一条告警**
 *      （`XnDiag_Record` 的 `XN_DIAG_WARN` 通道）⇒ **进给字按原值写出**
 *      （**绝不静默钳位**——静默钳位会让调用方以为自己的上限生效了）。
 *      **超限不是失败路径**：程序照常产出（产物与未设上限时**逐字节相同**），
 *      告警另行披露（诊断是引擎的唯一可观测出口）。
 *
 *      **确定性（P6）**：同一 IR + 同一方言 + 同一选项 ⇒ **逐字节相同**的 NC。
 *      状态推进只依赖 IR 顺序与方言表；不含时间戳、随机数与哈希序迭代。
 *
 *      **统计口径（`nModalSaved`）**：模态压缩**不减少块数**——"输出块数 >= Move
 *      数"是本层的硬不变量（每个 Move 至少一个块）。故 `nModalSaved` 计的是
 *      **被省略的模态字个数**（平面/运动/补偿/进给/转速五类中被判"可省"者），
 *      这是门禁可用的压缩力度指标。头文件里"节省的块数"一语按此口径解读。
 *
 *      **WCS（G54 族）选择命令由本层写出**（rev4，D-89 ④）：安全起始行之后、首个
 *      运动块之前独占一行；字面量取自方言表 `wcsWords`（不臆造 G/M 码）。
 *
 *      **工位/换面 ⇒ 切换工件坐标系**（rev9，D-149）：IR 的 `XN_LINK_STATION`
 *      （**枚举追加**，既有值一个未动）标记"此 Move 起属于**新工位**"⇒ 本层在
 *      **该 Move 的块之前独占一行**写出该工位的坐标系选择命令（排在换刀块之后）。
 *      **工位序号 = 该标记在刀路中的出现序号**（0 起）：第 k 个 `XN_LINK_STATION`
 *      ⇒ 第 k 档 G54 族（k=0 ⇒ G54 … k=5 ⇒ G59）⇒ 超出档数 ⇒ 不可表达 ⇒ 报错。
 *      **不臆造 G/M 码**：字面量**只**取自方言表 `wcsWords[工位序号]`；缺能力位
 *      （`XN_DIALECT_CAP_WCS_SELECT` 未置位）/ 缺字面量 ⇒ `XN_POST_DIALECT_UNKNOWN`
 *      且**该 Move 的块不产出**（判据置于**任何落笔之前**）⇒ **不静默跳过**：跳过
 *      ⇒ 程序落在**用户没指定的坐标系**里跑 ⇒ **程序与刀路不一致 ⇒ 实际过切**。
 *      **工位切换不改模态态**：工件坐标系切换（G54↔G55）**不重置**控制器的模态态
 *      （平面/运动/补偿/进给/转速）⇒ 本层**不**强制全量输出 ⇒ 多工位程序只多出那
 *      几行切换行（**保守多写**在此处不成立：多写的是坐标解释，不是修正）。
 *
 *      **"收窄约定"相应放宽**（rev9）：运行期方言副本的 `wcsWords` 过去**至多保留
 *      一个非空槽**（= 程序选中的那一档，适配**单工位**程序）⇒ **多工位**程序需要
 *      **保留 0..最大工位号**（含中间各档）⇒ 本层按**工位序号**取档，故副本携带
 *      **0..最大工位号**各档即可（**只保留本程序实际用到的档位**）。
 *      **程序头 WCS 行的判据一字未动**（副本**恰好一个**非空槽 ⇒ 写出它；零个 ⇒
 *      报错；**多个** ⇒ 未指定选择 ⇒ **不猜**、不写）⇒ **单工位**程序的既有行为
 *      **逐字节不变**；多工位副本（多槽）下程序头**不写**基准 WCS 行 ⇒ 基准坐标系
 *      由**第一个工位标记**确定。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 模态状态无"圆弧旋向"字段：`XnModalState.motion` 只有"直线/圆弧"，而
 *         同一平面内 G02↔G03 的切换**不是模态变化**。故本层对**每个圆弧块恒显式
 *         输出旋向字**（保守多写，不是自动修正）。登记待裁（`XnModalState` 是否
 *         增旋向位）。
 *      ② 摆线（`XN_MOVE_TROCHOID`）**不可表达**：IR 未携带摆动参数（振幅/频率），
 *         方言表亦无摆线字面量字段。展开为"圆弧+直线"需要振幅与频率，二者皆无
 *         来源 ⇒ 报 `XN_POST_UNREPRESENTABLE`，**不臆造参数**。方言若未置
 *         `XN_DIALECT_CAP_TROCHOID`，则报"方言不支持"；置位但缺参数，报"IR 缺参数"。
 *      ③ 固定循环参数（Q 切深 / R 退刀面 / P 暂停 / L 次数）在 IR 中**无对应字段**
 *         （`Toolpath.h` rev2 勘误已明确"次数由分组表达"）。故本层只填可从 IR
 *         得到的字（X/Y/Z/F）；方言的循环字序模板若要求其余参数字 ⇒ 报
 *         `XN_POST_UNREPRESENTABLE`（fault = `XN_POST_CYCLE`），**不臆造数值**。
 *      ④ 停留（`XN_MOVE_DWELL`）时长在 IR 中无字段 ⇒ 报不可表达。
 *      ⑤ 旋转字 A/B/C 与 IR 的 `a/b/c` 的对应：本层按**链中物理串联序**一一对应
 *         （第 1/2/3 旋转关节 ↔ A/B/C），与 `Toolpath.h` rev3 勘误一致；机床运动链
 *         不携带轴名，故该对应是**约定**而非查表结果。登记待裁。
 *      ⑥ **"压缩未启用"改由判定层裁决**（rev3，D-62）：`XnModal_Decide` 的签名无
 *         `XnModalOpts` 入参，但其 @note 规定"压缩未启用 ⇒ full = 1"。rev2 由本层
 *         在调用**之前**自行判定（reason = `XN_MODAL_REASON_DISABLED`）；rev3 改为
 *         **判定层以 `XnModalOpts.enableCompress` 为权威开关**读它（族内入口
 *         `xn_modal_decide_with_opts`，`Modal.cpp` 提供，不进公共头）。本层的
 *         `opts.modal` 在**写入面**恒等映射为 `mopts.enableCompress`
 *         （`modal ⇒ enableCompress`）⇒ **行为逐位不变**（既有 NC 输出逐字节相同），
 *         而 `enableCompress` 从"只写不读"变为真被消费。登记待裁（公共头解冻后
 *         把族内入口并入公共 API）。
 *      ⑦ 子程序号在 IR 中无字段：本层按出现次序自增（1, 2, …），并按方言的
 *         `programNoDigits` 补零；IR 亦无"调用子程序"事件，故本层只产出子程序体
 *         与其返回，调用方由上层另行编排。
 *      ⑧ **子程序嵌套深度与模态组栈（rev3，D-62）**：本层是**状态迁移的唯一入口**，
 *         故子程序嵌套深度（`XnModalState.subDepth`）由本层维护——进入子程序块 **+1**、
 *         退出子程序块 **−1**，深度同时是**模态组栈**（`em->subStack`）的索引：
 *         每层子程序各占一个栈槽。**隔离规则**（NC 方言标准语义）：
 *         ① 进入子程序 ⇒ 压入**调用方**的模态态、深度 +1，并把模态态复位为
 *         "什么都没假定"，且子程序内的**首个运动块强制全量输出**
 *         （`em->subFirstMotion`）⇒ **主程序的状态不泄漏到子程序**（子程序可能
 *         被多处调用，调用点的模态态未必相同）；② 退出子程序 ⇒ 弹出并**恢复调用方
 *         的模态态**，返回块**写回调用方的**平面 / 运动 / 补偿态 ⇒ **子程序内的
 *         模态状态不泄漏到主程序**（控制器侧的模态态与状态机必须逐位一致，否则
 *         压缩会省掉控制器仍需要的字 ⇒ 程序与刀路不一致）。固定循环在子程序返回
 *         处一律取消（控制器已退出循环 ⇒ 状态机不得再声称在循环内）。
 *         **反向风险**：返回块的写回内容由"子程序的活动模态"改为"调用方的模态态"
 *         ⇒ 含子程序的程序，其返回块**字节**与 rev2 不同（rev2 泄漏子程序状态）。
 *         全树既有测试**不含子程序**（IR 的 `link` 全为 `XN_LINK_NONE`），故既有
 *         NC 产物**逐字节不变**；含子程序的程序按本条语义重生成。
 *      ⑨ **"填默认值"入口是出参，写入 `structSize`**（**裁决**，D-53）：冻结头
 *         `Emitter.h` 的 `@retval` 对 `XnEmitter_DefaultOpts` **只列了"空指针"一种
 *         失败**，而 `@param` 的"`structSize` 须为 `sizeof(...)`"是**调用方的前置
 *         约定**。本层据此**写入**正确的 `structSize`（出参自描述），**不**因入参
 *         不匹配而失败——否则零初始化的 `XnEmitterOpts o{};` 直接得到 `XN_BAD_PARAM`，
 *         与同层 `XnModal_DefaultOpts` / `XnDialect_DefaultOpts` / `XnMacro_DefaultOpts`
 *         / `XnNcWriter_DefaultOpts` 的"出参写入"口径分裂（同一层两种用法，调用方须
 *         逐个记忆哪个要预置、哪个不用）。
 *         （`XnEmitter_Begin` / `XnEmitter_Move` 的 @retval **明列**了"`structSize`
 *         不符"⇒ 该两条**入参型**入口**仍严格校验**。）
 *      ⑩ **WCS 选择行与自检的 G 码集合**（rev10 订正 rev4 的陈旧登记）：rev4 记的是
 *         "`CollectCodes` 的扫描清单不含 `wcsWords` ⇒ 自检把本层写出的 `G54` 判成
 *         假阳性"。**该缺口早已被 `b0595be`（W50 / D-89 ④）清偿** ——
 *         `NcWriter.cpp` 的 `CollectCodes` **已**逐档扫 `wcsWords[0..5]` ⇒ 本层写出的
 *         `G54`/`G55` **不会**被判假阳性（W114 实测：自检通过）。**残留条件**（**不是**
 *         引擎侧缺陷）：调用方传入**缺 `wcsWords`** 的方言表 ⇒ 自检会判非法 ⇒ 那是
 *         **宿主侧入参契约**（详见 `WcsLiteral` 的 @note）。
 *      ⑪ **快移上限 `rapidMax` 在写出口没有可比较的值**（rev8）：IR 的
 *         `XnMove.feed` 对 `XN_MOVE_RAPID` **不参与**（`Toolpath.h` 明写
 *         "RAPID/DWELL 不参与"；全树造快移段处一律显式置 `feed = 0.0`，见
 *         `src/Motion/Link.cpp:362` 与 `src/Motion/Entry.cpp:1092`）⇒ 快移段的
 *         实际速率是**机床参数**，IR **不承载** ⇒ 写出口**无法**把"实际快移速率"
 *         与上限比较（要比较就得**臆造**一个速率 ⇒ 违反"不臆造"）。
 *         故本层只对**引擎外构造**的快移 Move（宿主把 `feed` 设成非零）作比较
 *         ⇒ 内置刀路**永不触发**该告警（实测见 `tests/Unit/TestPost.cpp` ⑩.8）。
 *         登记待裁（快移上限若要真正强制，须在 IR 或机床侧承载快移速率 ⇒ 属
 *         0.2.0 的另一批，**不在本批**擅自扩字段）。
 *      ⑫ **门面的运行期收窄仍是"至多一个非空槽"**（rev9）：`src/Post/Post.cpp` 的
 *         门面把方言表**收窄**成运行期副本（只留 `wcsIndex` 选中的那一档）⇒
 *         **多工位**程序经**门面**路径时，工位 1 起就取不到档 ⇒ 本层报
 *         `XN_POST_DIALECT_UNKNOWN`（**诚实报错，不静默**）。放宽需改该文件
 *         （**不在本组路权内**）⇒ 登记待裁（建议：门面按刀路里的
 *         `XN_LINK_STATION` 计数算出**最大工位号**，多工位时副本保留
 *         **0..最大工位号**；注意程序头 WCS 行的判据是"**恰好一个**非空槽"
 *         ⇒ 多工位副本下程序头不写基准 WCS 行，基准坐标系由**第一个工位标记**
 *         确定）。
 *      ⑬ **工位事件与工位块标志已补**（rev11，W113' / D-149）：`XnPostEvent`（`Post.h`）
 *         追加 `XN_EV_STATION = 12`、`XnNcBlockFlag`（`NcWriter.h`）追加
 *         `XN_NC_BLOCK_STATION = 1 << 9`（**既有值一个未动** ⇒ 零布局变化）⇒
 *         工位切换行**改用新标签**（事件 `XN_EV_STATION`、标志
 *         `XN_NC_BLOCK_STATION | XN_NC_BLOCK_MODAL_FULL`，**不含**
 *         `XN_NC_BLOCK_PROGRAM`）⇒ **下游可把"工位切换行"与"程序头基准坐标系声明行"
 *         区分**（此前二者**标签完全相同** ⇒ 诊断/统计口径混同）。
 *         **零行为变化**：事件与块标志是**元数据**（写出器只读 `structSize` /
 *         `blockNo` / `words` / `text`，**不读** `event` / `flags`）⇒ NC **文本
 *         逐字节不变**（实测：单工位程序 154 字节 / 指纹 `0x76e8a6297d7f661f`
 *         改动前后**逐位相同**，证据 `build/wave/w113p_baseline.txt`）。
 *         **残余缺口（如实登记）**：块的 `event` / `flags` **没有公共可观测面**
 *         （写出器消费后即丢弃；公共头无"块流"入口）⇒ **运行期**的逐块元数据
 *         断言**不可写**（补它须动 `include/XN/Post/Emitter.h` 与
 *         `src/Post/NcWriter.cpp`——**不在本组路权内**）⇒ 登记待裁。
 *         ⚠️ **rev12 / W138 已把该缺口闭合到本层**（本文件在本组路权内）：本层
 *         **追加** `XnEmitter_BlockInfo`（**只读出**已产出块流的摘要）⇒ 状态机
 *         侧**可观测**；**门面侧**的交出由 `Post.h` / `Post.cpp`（同组路权）承担
 *         ⇒ **D-158 ② 的后半段已闭合**（**既有入口与既有结构体一个字节未改**）。
 *      ⑭ **IR 写入门与 CL 导入器的 `link` 值域清单未含新值**（rev9）：
 *         `src/Motion/Toolpath.cpp` 的 `sMoveEnumsInDomain` 与 `src/IO/CL.cpp`
 *         的 `ValidateMove` 各有一份 `link` 值域清单 ⇒ **本波未改**（**他组路权**
 *         ）⇒ 带 `XN_LINK_STATION` 的 Move 在那两处会被判**域外** ⇒ 本波的实现
 *         落在**状态机层**（`XnEmitter_*` 直接调用），**门面路径**须等那两处放宽
 *         后才可达（登记待裁）。
 *      ⑮ **补偿号 `D` 的取值与重发规则（公共头无表述，规则登记在本文件头）**
 *         （rev13，W160 / D-191 ⑦）：补偿号是**补偿字组**（`G41`/`G42` + `D`）的
 *         一部分，而该字组的**内容**取决于**在刀** ⇒
 *         ① **取值** ＝ 该 Move 的**有效刀号**（`EffectiveTool`：Move 显式带号
 *         （`mv->tool != 0`）则用它，否则沿用**上一状态**的 `em->st.tool`）⇒ 与模态
 *         事件的刀号（`mev.tool`）**同源**。**不再取 `em->tool`**：它只在
 *         `AdvanceMove`（**块产出之后**）更新 ⇒ 是**上一状态** ⇒ 补偿号**滞后一拍**
 *         （程序首拍恒为 `D0` ＝ 控制器上的"取消/无刀补"，而轨迹是**已偏置**的轨迹）。
 *         **有效刀号为 0 时照旧写 `D0`**（`tool == 0` 的路径**逐字节不变**）。
 *         ② **重发** ＝ **换刀后必须重发补偿字**（换了刀，补号必须跟着换 ⇒ 否则
 *         控制器的补偿寄存器停在旧值 ⇒ **程序与刀路不一致 ⇒ 实际过切**）⇒ 判据是
 *         "**确实换了刀**"（本块触发了换刀块）与"**本 Move 有补偿**"
 *         （`mv->comp != XN_COMP_OFF`）两条**同时**成立 ⇒ **补偿未开启时不重发** ⇒
 *         `comp = OFF` 的路径**逐字节不变**。
 *         **只增写模态字**（`G41`/`G42` + `D`）：**不改坐标、不改路径**（不自动修正
 *         运动）。**登记待裁**：换刀块**本身**要不要带 `D` 字（方言模板层，
 *         `src/Post/Dialect.cpp` **不在本组路权内**）——见交付报告待裁项。
 *
 *      **「变更」表按 01 篇:323 收敛为「日期 + rev + 一句话」**（W185）：盒式头的「变更」
 *      字段**一行一条**（模板见 01 篇:309-310）⇒ **每波每文件的盒式头增量由 +9.73 行
 *      降到 +1 行**（+9.73 是 W182 对最近 30 个提交的实测值）。每条改动的**细节**
 *      （判据 / 数值 / 边界 / 裁决号 / 坑的成因）**不因收敛而消失** ⇒ **逐条迁到本
 *      文件正文**的对应注释旁（**同一文件内**，**不指向别的文件**）；正文的
 *      「历次修订要点」段与「变更」表**一条对一条**（可机械核对）。
 *==============================================================================
 *  依赖:   core/handle、core/mem、core/status、math/pos、machine/machine、
 *           motion/toolpath、ik/ik、post/post、post/dialect、post/modal、
 *           post/ncwriter、post/macro
 *  导出:   XnEmitter_Create、XnEmitter_DefaultOpts、XnEmitter_SetMacro、
 *          XnEmitter_Begin、XnEmitter_Move、XnEmitter_End、XnEmitter_Fault、
 *          XnEmitter_BlockInfo
 *  不变量: 输出块数 >= Move 数（每个 Move 至少产出一个块）；判定为"可省"的模态
 *          字其当前值与状态机持有的值逐位相同；落在强制全量边界上的块必为全量
 *          输出；同一输入重复执行产出逐字节相同的文本；子程序嵌套深度 = 模态组栈
 *          深度，且各层模态态互不泄漏（进出子程序块各 ±1）
 *  线程:   ctx-confined（状态机实例由调用方独占；方言表与机床句柄只读）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-21  rev15 **W198：清掉 `XnDialectToken.word` 的**残余读点**（D-109 ③）**——
 *                    `XnDialectToken` 是**公共结构体**、宿主**可构造**（方言表由
 *                    `XnDialect_Register` 收宿主给的表）⇒ 其枚举字段属**引擎外**的值
 *                    ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。
 *                    处置：两处字序模板循环（换刀 `toolChangeWords` / 固定循环
 *                    `cycleDrillWords`）的**终止标记判定**与**逐字判定**（**14 处**
 *                    读点）一律改**按位取值**（`sEnumRaw`）⇒ 值域外的 `word`
 *                    **确定地**落到既有的"其余字 ⇒ 不可表达"分支
 *                    （`XN_POST_UNREPRESENTABLE`）⇒ **与改前逐位同结果**（改前是
 *                    UB 下的"通常结果"）⇒ **移除 UB 面，不是新增行为**。
 *                    **判据与错误码一字未动**（D-102 ①）。**零 ABI**：公共头
 *                    **一字未动**（本波**未**改任何公共头）。
 *      2026-10-21  rev14 **G2 的「一致」判据改为按控制器分辨率量化后相等**（W170 / D-197 ⑤①）
 *      2026-10-21  rev13 **补偿号 `D` 的两处缺陷**（W160 / D-191 ⑦）：取值滞后 + 不随换刀重发
 *      2026-10-21  rev12 **块元数据的运行期可观测面**（W138 / D-158 ②）：追加 `XnEmitter_BlockInfo`
 *      2026-10-21  rev11 **工位切换行改用新标签**（W113' / D-149；0.2.0 清单第 8 项的契约侧配套）
 *      2026-10-20  rev1  初版（W23a 实现组：事件状态机 + 模态推进 + 块产出）
 *      2026-10-20  rev2  **`XnEmitter_DefaultOpts` 改为写入 `structSize`**（D-53）：与同层其余四个出参口径统一
 *      2026-10-20  rev3  **子程序嵌套深度与模态组栈兑现**（D-62）：`subDepth` 由状态机维护、进出 ±1、模态态不泄漏
 *      2026-10-20  rev4  **WCS（G54 族）选择命令写出**（D-89 ④）：安全行之后、首个运动块之前独占一行
 *      2026-10-20  rev5  **W83：清掉「读枚举判越界」这一类 UB 的残余读点**（D-109 ③；按位取值 + 值域拒收）
 *      2026-10-20  rev6  **W95：D-94 第三类浮点入参审计（Post 批）**——`XnEmitter_Move` 增 `feed` / `rpm` 非有限守卫
 *      2026-10-20  rev7  **W103：D-94 第三类浮点入参审计（Move 键 16 条）**——补各键非有限守卫（按读点分档）
 *      2026-10-20  rev8  **方言上限强制语义**（0.2.0 清单第 4 项）——`feedMax` / `rapidMax` 可强制（告警不钳位）
 *      2026-10-20  rev10 **订正 rev4 遗留的一处陈旧登记**（零行为变化、零 ABI）：`CollectCodes` 缺口早已清偿
 *      2026-10-20  rev9  **工位/换面标记的写出口**（D-149）：`XN_LINK_STATION` 之前独占一行写该工位的 G54 族选择命令
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/Macro.h"
#include "XN/Post/Modal.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"

#include <Post/Format.h>

#include <math.h>
#include <string.h>

// ─────────────────────────────────────────────────────────────────────────────
//  历次修订要点（「变更」表的细节正本）
//
//  **为什么在这里**：盒式头的「变更」字段按 01 篇:323 收敛为「日期 + rev +
//  一句话」（模板见 01 篇:309-310）⇒ **每波每文件的盒式头增量由 +9.73 行降到
//  +1 行**（+9.73 是 W182 对最近 30 个提交的实测值）。每条改动的**细节**（判据 /
//  数值 / 边界 / 裁决号 / 坑的成因）**不因收敛而消失** ⇒ **逐条记在这里**。
//
//  **与「变更」表一条对一条**：下面每段以 `**revN / YYYY-MM-DD**` 起头 ⇒ 段数 =
//  「变更」表的条目数（可机械核对）。段内是该次改动的**独有事实**（只在这一条里
//  说过、**别处没有正本**的部分）；事实**已在本文件别处有正本**的条目 ⇒ 段内只写
//  **指针**（"正本在 …"），**不重复**。
//
//  **不指向别的文件**：本段是**同一文件内**的细节正本（"集中文档"方案已否）。
// ─────────────────────────────────────────────────────────────────────────────
//
// **rev14 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   （W170 / D-197 ⑤①）：钻削支路的旋转模态继承判据由**未舍入的浮点
//   逐位相等**改为「**两侧用生效 decimals 量化成整数后精确相等**」。
//   口径 = 「一致」⟺ **控制器分辨不出**（两个角渲染成**同一段文本**）
//   ⇒ **零 fail-open 窗口**（不存在「控制器看得见差异却被放过」的
//   点）；量化算术与生效 decimals 的算式**改调共享实现**
//   （`<Post/Format.h>`）⇒ 与写出器**同源** ⇒ 不可能漂移。
//   **未改**：`rotVal` 仍存**未舍入**的原始 double（量化在**比较时**
//   做）；`RotaryCount == -1`（**不可知**）**仍不据此报错**；生效
//   decimals 越界仍**在写出器 Begin 期早失败**（错误码次序不变）。
//   **既有入口与既有结构体一个字节未改** ⇒ 零 ABI。
//
// **rev13 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **补偿号 `D` 的两处缺陷**（W160 / D-191 ⑦）：① **取值滞后**
//   （D-a）：补偿号改取该 Move 的**有效刀号**（`EffectiveTool`，与模态
//   事件的 `mev.tool` **同源**）⇒ 不再取**上一状态**的 `em->tool` ⇒
//   程序首拍由 `D0` 变为**当前刀号**（有效刀号为 0 ⇒ 仍照旧 `D0`）；
//   ② **不随换刀重发**（D-b）：换刀后**确实有补偿**时，本块重发
//   `G41`/`G42` + `D<新刀号>` ⇒ 控制器的补偿寄存器跟随新刀。
//   **`comp = OFF` 的路径逐字节不变**；**零公共头改动、零 ABI**
//   （未改任何结构体布局 / 枚举 / `structSize`）。
//
// **rev12 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **块元数据的运行期可观测面**（W138 / D-158 ②）：**追加**
//   `XnEmitter_BlockInfo`——**只读出**本层已产出块流的逐块摘要
//   （序号 / 事件 / 标志 / 输出字数）⇒ 此前"写出器消费后即丢弃"
//   ⇒ **状态机侧与门面侧都拿不到**的缺口，在**本层**闭合。
//   摘要口径**转交** `XnNcWriter_BlockInfo` ⇒ **不另写一套摘要
//   逻辑**；**不改产出**（NC 文本**逐字节不变**）、**不改写**任何块；
//   容量不足 ⇒ `XN_OVERFLOW` + **写出需求数**、摘要数组**逐字节
//   未改写**。**既有入口与既有结构体一个字节未改**（零布局变化、
//   零破坏）；**零新枚举值**。
//
// **rev11 / 2026-10-21** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   的契约侧配套）——公共头**追加** `XN_EV_STATION = 12`（`Post.h`）
//   与 `XN_NC_BLOCK_STATION = 1 << 9`（`NcWriter.h`）⇒ 工位切换行
//   的事件/标志**不再沿用程序头基准行** ⇒ 两行**可区分**。
//   **只换标签**：既有守卫的判据与错误码**一字不动**（D-102 ①）、
//   行为**零变化**（元数据不参与渲染 ⇒ NC 文本逐字节不变）。
//
// **rev1 / 2026-10-20** —— **无残补**：本条的全部事实**已在本文件别处逐字有正本**（盒式头「说明」段 / 正文注释）⇒ 此处**不重复**。
//
// **rev2 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   `XnEmitter_DefaultOpts` 改为**写入** `structSize`（D-53）：
//   与同层其余四个 `*_DefaultOpts` 的出参口径统一
//
// **rev3 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   状态机维护（进入 +1 / 退出 −1）并作为模态组栈索引；各层模态
//   态**互不泄漏**（进入即复位 + 子程序内首块全量；退出恢复调用方
//   模态态并写回）；`opts.modal ⇒ mopts.enableCompress` 的恒等
//   映射落在此处（判定层以 `enableCompress` 为权威开关）
//
// **rev4 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   首个运动块之前独占一行写出方言表 `wcsWords` 的字面量
//
// **rev5 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   W83：清掉"读枚举判越界"这一类 UB 的**残余读点**（D-109 ③）
//   ——`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ 其枚举字段属
//   **引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**
//   成了缺陷。处置：① 形参（`MotionLiteral` / `PlaneLiteral` /
//   `CompLiteral` / `AdvanceMove`）取 **const 引用** ⇒ 调用点不触发
//   lvalue-to-rvalue 转换；② 读点一律 `sEnumRaw` **按位取值** +
//   **按整数值**判；③ **新增覆盖**：入口按**枚举字段值域**拒绝越界
//   Move（`XN_BAD_PARAM`，置于**任何落笔之前** ⇒ 状态机逐字节未改写）
//   ——越界 `kind` 原先被**静默当成切削段**、越界 `comp` 被**静默当成
//   取消补偿**、越界 `arcPlane` 被**静默当成未选平面** ⇒ 全部落在
//   "漏报 ⇒ 过切"的方向（D-98）⇒ 必须报错。
//   既有守卫的判据与错误码**一字不动**（D-102 ①）；合法值路径
//   **逐位不变**。
//
// **rev6 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   增**新增覆盖**的浮点守卫：`mv->feed` / `mv->rpm` 任一非有限 ⇒
//   的判据与错误码**一字不动**）。**置于任何落笔之前**（程序头、模态态、
//   **要害**：写出层以 `mv->feed > 0.0` 决定是否写 F 字，而 **NaN 与任何
//   值的比较恒为 false** ⇒ **F 字被静默省略** ⇒ 产出**没有进给字**的
//   运动块 ⇒ 机床沿用上一块的进给 ⇒ **程序与刀路不一致 ⇒ 过切**（转速
//   同理 ⇒ S 字被省略 ⇒ 刀具过载）。**实测**：改前 `modal = 0`（压缩
//   关闭）时非有限进给被**接受**（`XN_OK`）并产出 **7 个无 F 字**的
//   G01 块（判定层的族内入口在 `enableCompress == 0` 时早退 ⇒ 那条支路
//   从不校验浮点字段；该缺口已在 `src/Post/Modal.cpp` 的
//   `xn_modal_decide_with_opts` 同步补齐）。**为什么在本入口也拒**：
//   ⑨ 宏事件派发**先于**⑩ 模态判定 ⇒ 判定层的守卫覆盖不到宏/固定循环
//   属**引擎外**的值（与本函数既有的"枚举域外"守卫同一条纪律）。
//
// **rev7 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **新增覆盖**的浮点守卫（既有 rev6 的 `feed` / `rpm` 守卫**一字
//   不动**，D-102 ①）：`mv->pt` 三分量（**恒判**）、`mv->center`
//   三分量（**仅** `kind ∈ {ARC, HELIX}`）、`mv->axis` 三分量（**仅**
//   `jointValid == 0`）、`mv->a` / `b` / `c`（**仅**
//   `jointValid != 0`）任一非有限 ⇒ `XN_BAD_PARAM`，**置于任何落笔
//   之前**（程序头 / 模态态 / 宏派发 / 写出器一律未动）⇒ 失败时状态机
//   **逐键读点（实测）**：`pt` 恒读（直线字 1566-1568 / 圆弧终点
//   1256-1258 / 圆弧起点与半径自洽 1194-1208 / 固定循环 1300-1308 /
//   块合并 1425-1427 / 位置推进 515）；`center` **只**在 `BuildArc`
//   读（1206-1236）；`axis` **只**在 `AddRotary` 的 `jointValid == 0`
//   分支读（`IsVertical` 1038 / `XnIk_Solve` 1059）；`a`/`b`/`c`
//   **只**在 `jointValid != 0` 时承载语义（`AddRotary` 1033-1035）。
//   `radius` / `rpmMax` 在本入口**零读点** ⇒ NA（D-94 不读即不判）。
//   **要害**：① 非有限 `pt` / `center` 让写出层的 `FormatValue`
//   （**诊断误导**：那是"参数值非法"不是"不可表达"），且该拒绝发生在
//   **程序头已写出之后** ⇒ 失败路径**改写了调用方的状态机**；② 非有限
//   `center` 让圆弧自洽判据 `fabs(r1 - r2) > tol`（1210）**恒假**
//   （NaN 与任何值的比较恒为 false）⇒ **判据被架空** ⇒ 半径不一致的圆弧
//   被写出（漏报 ⇒ 过切，D-98）；③ 非有限 `axis` 让 `IsVertical` 的
//   `fabs(axis->z - 1.0) <= kAxisTol`（339）恒假 ⇒ "非竖直"被静默采用
//   ⇒ 随后被 `XnIk_Solve` 兜住但报的是 `XN_POST_UNREPRESENTABLE`。
//   **作用域按读点分档**（不读即不判，避免误拒合法调用方）。
//   **契约缺口（登记待裁）**：公共头 `include/XN/Post/Emitter.h` 的
//   `XnEmitter_Move` @retval **未列**本条非有限拒绝 ⇒ 头已冻结、不改，
//   交负责人并入 0.2.0 的 @retval 补录。
//
// **rev8 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   `rapidMax` 由"只写不读"改为**可强制**（**告警，绝不静默钳位**）：
//   ① 新增 `WarnFeedLimit`（本文件内）：切削 Move 比 `feedMax`、
//   快移 Move 比 `rapidMax`；上限 `<= 0` = "不限" ⇒ **不比较**；
//   判据写成 `!(limit > 0.0)` ⇒ `NaN` 上限天然不比较（**不误报**）。
//   ② **落点在 ③ 与 ④ 之间** ⇒ 块合并（④）吞掉的中间 Move
//   **也**被检查 ⇒ **不漏报**（保守方向）。
//   ③ **只发诊断**（`XnDiag_Record` / `XN_DIAG_WARN`）⇒
//   （`AddNum(l, XN_DIALECT_WORD_F, mv->feed)` 那两处一字未动）⇒
//   **超限不是失败路径**：产物与未设上限时**逐字节相同**。
//   ④ **逐 Move 一条**（与模态压缩无关）⇒ 同一输入 ⇒ 同一诊断
//   序列（P6）。
//   **既有守卫的判据与错误码一字不动**（D-102 ①）；合法路径
//   **逐位不变**（内置七张方言表上限恒为 0.0 = "不限" ⇒ 全树
//   既有 NC 产物**逐字节不变**）。契约缺口见说明段 ⑪。
//
// **rev10 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   说明段 ⑩ 与 `WcsLiteral` 的 @note 原写"自检的 `CollectCodes`
//   不含 `wcsWords` ⇒ 本层写出的 `G54` 被判假阳性"——**该缺口早已被
//   `b0595be`（W50 / D-89 ④）清偿**（`CollectCodes` **已**逐档扫
//   `wcsWords[0..5]`）⇒ 改写为"**已清偿**"，并如实登记**残留条件**：
//   调用方传入**缺 `wcsWords`** 的方言表时自检会判非法 ⇒ 那是
//   **宿主侧入参契约**，**不是**本层与自检的不同步。
//   ⚠️ **本条是我从上游继承的错误登记**（W105 报告 → W110 派工单
//   → 我的 D-152 台账都照抄了它）⇒ **W114 实测推翻**（自检通过）
//   ⇒ **教训**：派工单与台账里引用的"已知缺口"必须**先核实**，
//   否则**错误的缺口会被复制到下一波**（本波已扩散到 4 处文本）。
//
// **rev9 / 2026-10-20** —— 残补（该条**独有**的事实；**原措辞逐字保留**）：
//   **工位/换面标记的写出口**（D-149）——IR 的
//   `XN_LINK_STATION`（**枚举追加**，既有值一个未动 ⇒ 零布局
//   变化）⇒ 本层在**该 Move 的块之前独占一行**写出该工位的
//   **工件坐标系（G54 族）选择命令**：① **工位序号 = 该标记在
//   刀路中的出现序号**（0 起 ⇒ 第 k 个标记 ⇒ 第 k 档）；
//   ② **字面量只取自方言表 `wcsWords[工位序号]`**（**不臆造
//   G/M 码**）；③ 缺能力位 / 缺字面量 / 工位号超档 ⇒
//   `XN_POST_DIALECT_UNKNOWN`（**不静默跳过**）且**该 Move 的块
//   不产出**（判据置于**任何落笔之前** ⇒ 失败时状态机**逐字节
//   未改写**）；④ 工位标记是**块合并的硬边界**（不得并进前一条
//   Move 的待写块——合并会把两个工位的刀位写进同一个块）。
//   **"收窄约定"相应放宽**：运行期副本可携带 **0..最大工位号**
//   各档（多工位程序）⇒ 本层按**工位序号**取档；**单工位**程序
//   （副本至多一个非空槽）的既有行为**逐字节不变**（程序头 WCS
//   行的判据**一字未动**）。契约缺口见说明段 ⑫–⑭。

// ── 族内跨 TU 入口（`Modal.cpp` 提供；**不进公共头、不进 ABI**）──────────────
//
// 判定层以 `XnModalOpts.enableCompress` 为**权威开关**读它（D-62）。冻结头
// `XnModal_Decide` 的签名无 opts 入参（`Modal.cpp` 缺口 ②），故走族内入口；
// D-62 明令"禁止为此新增公共入口" ⇒ 公共头零改动、既有 NC 输出逐字节不变。
extern "C" XnStatus xn_modal_decide_with_opts(const XnModalOpts* opts, const XnModalState* st,
                                              const XnModalEvent* mev, XnModalDecision* dec);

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

/// Move 的**枚举字段**是否全部落在值域内（**按整数值判**；D-109 ③）。
///
/// @note **值域集合与 `src/IO/CL.cpp` 的 `ValidateMove`、以及
///       `src/Motion/Toolpath.cpp` 的 `sMoveEnumsInDomain` **完全一致**（同一族
///       判据、同一份清单）⇒ 三处口径不分叉。
/// @note **新增覆盖**：既有守卫（`structSize` / 索引 / 生命周期）的判据与错误码
///       **一字不动**（D-102 ①）；本守卫只接手"既有守卫都放行、但枚举字段越界"
///       的那一类——越界的 `kind` 原先被**静默当成 `XN_MOVE_FEED`**（切削段）、
///       越界的 `comp` 被**静默当成"取消补偿"**、越界的 `arcPlane` 被**静默当成
///       "未选平面"** ⇒ 全部落在"漏报 ⇒ 过切"的方向（D-98）⇒ 必须在**任何
///       落笔之前**拒绝。
bool sMoveEnumsInDomain(const XnMove& mv)
{
    const int32_t kind = sEnumRaw(mv.kind);           // **按位取值**（不读枚举值）
    if (kind < XN_MOVE_RAPID || kind > XN_MOVE_ARC_MORPH) {
        return false;
    }
    switch (sEnumRaw(mv.speedMode)) {
    case XN_SPEED_RPM:
    case XN_SPEED_SURFACE:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.arcPlane)) {
    case XN_ARC_NONE:
    case XN_ARC_XY:
    case XN_ARC_XZ:
    case XN_ARC_YZ:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.arcSense)) {
    case XN_ARC_CCW:
    case XN_ARC_CW:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.comp)) {
    case XN_COMP_OFF:
    case XN_COMP_LEFT:
    case XN_COMP_RIGHT:
        break;
    default:
        return false;
    }
    switch (sEnumRaw(mv.link)) {
    case XN_LINK_NONE:
    case XN_LINK_CUT:
    case XN_LINK_RETRACT:
    case XN_LINK_SUB_BEGIN:
    case XN_LINK_SUB_END:
    case XN_LINK_STATION:   // 工位/换面段开始（D-149；枚举追加，既有值未动）
        break;
    default:
        return false;
    }
    return true;
}

/// 模态组栈的**最大嵌套深度**（子程序嵌套层数上限；超出即报不可表达）。
///
/// 深度是**状态**（`XnModalState.subDepth`）也是**模态组栈的索引**：每层子程序
/// 各占一个栈槽 ⇒ 栈深 = 深度。定容 8 层（与宏的回调深度上限同量级），
/// 超限**报错**（不截断、不静默合并层级——`00 篇` §3.3 不自动修正）。
constexpr int32_t kMaxSubDepth = 8;

/// 状态机本体（不透明类型 `XnEmitter` 的私有布局；公共头只前置声明）
struct XnEmitter {
    XnArena*              arena;       ///< 所属 Arena
    const XnDialectTable* dialect;     ///< 方言表（只读借用）
    XnEmitterOpts         opts;        ///< 生效选项
    XnModalOpts           mopts;       ///< 模态选项（**恒等映射**：`enableCompress` = `opts.modal`）
    XnModalState          st;          ///< 模态状态（状态的唯一表示）
    XnModalState          subStack[kMaxSubDepth]; ///< 模态组栈（按嵌套深度隔离各层模态态）
    XnNcWriter*           writer;      ///< 写出器
    XnMacro*              macro;       ///< 用户宏（借用；可空）
    XnPostFault           fault;       ///< 最近一次失败分类
    XnVec3                pos;         ///< 当前刀位（工件系 mm）
    int32_t               havePos;    ///< 是否已有刀位
    int32_t               begun;       ///< 是否已 Begin
    int32_t               ended;       ///< 是否已 End
    int32_t               headerDone; ///< 程序头是否已产出
    int32_t               tool;        ///< 当前刀号（0 = 未装刀）
    int32_t               nSub;        ///< 已产出的子程序数
    int32_t               nStation;    ///< 已写出的工位标记数（= **下一个**工位序号，0 起）
    int32_t               nBlocks;     ///< 已产出块数
    int32_t               nModalSaved; ///< 被省略的模态字数
    int32_t               nFullBlocks; ///< 强制全量块数
    int32_t               nJoined;     ///< 块合并省下的块数
    int32_t               nArcs;       ///< 圆弧块数
    int32_t               nCycles;     ///< 固定循环块数
    int32_t               pendValid;   ///< 是否有待写出的块（块合并的一步前瞻）
    XnMove                pendMove;    ///< 待写出的块对应的 Move
    XnNcWord              pendWords[32]; ///< 待写出的块的字
    int32_t               pendN;       ///< 待写出的块的字数
    XnPostEvent           pendEvent;   ///< 待写出的块的事件
    uint32_t              pendFlags;   ///< 待写出的块的标志
    int32_t               pendIndex;   ///< 待写出的块对应的 Move 序号
    int32_t               inCut;       ///< 是否处于切削段内
    int32_t               firstMotion; ///< 首个运动块（强制全量）
    int32_t               subFirstMotion; ///< 子程序内的首个运动块（强制全量）
    double                prevJoints[6]; ///< 上一刀位的关节角（IK 连续性）
    int32_t               nPrev;         ///< `prevJoints` 有效长度
    double                rotVal[3];     ///< **已发出**的旋转角（A/B/C；最后写出的值）
    int32_t               rotN;          ///< 已发出的旋转字个数（0..3）
    int32_t               rotHave;       ///< 旋转位姿是否**已完整发出**（0 = 不可假定）
};

namespace {

constexpr int32_t kMaxWords = 32;      ///< 单块最大字数
constexpr double kAxisTol = 1e-6;      ///< 刀轴"竖直"判定的容差
constexpr double kArcTol = 1e-4;       ///< 圆弧半径自洽的相对容差
constexpr int32_t kWcsSlots = 6;       ///< G54 族的槽位数（G54…G59 共 6 档）

/// 字列表（固定容量；不分配）
struct XnWordList {
    XnNcWord words[kMaxWords];  ///< 字数组
    int32_t  n;                 ///< 字数
};

/// 追加一个字面量。
void AddText(XnWordList* l, const char* t) {
    if ((l->n >= kMaxWords) || (t == nullptr)) {
        return;
    }
    l->words[l->n].kind = XN_DIALECT_WORD_NONE;
    l->words[l->n].isText = 1;
    l->words[l->n].text = t;
    l->words[l->n].value = 0.0;
    ++l->n;
}

/// 追加一个地址字。
void AddNum(XnWordList* l, XnDialectWord kind, double v) {
    if (l->n >= kMaxWords) {
        return;
    }
    l->words[l->n].kind = kind;
    l->words[l->n].isText = 0;
    l->words[l->n].text = nullptr;
    l->words[l->n].value = v;
    ++l->n;
}

/// 判定刀轴是否竖直（+Z；三轴刀路的典型情形）。
/// @return 非 0 = 竖直（无需旋转字）。
int32_t IsVertical(const XnAxis* axis) {
    if (axis == nullptr) {
        return 1;
    }
    double d = fabs(axis->z - 1.0);
    return (d <= kAxisTol) ? 1 : 0;
}

/// 取运动模态对应的命令字面量。
/// @return 字面量；无对应字面量时返回空串。
/// @note **按整数值判**（D-109 ③）：形参取 **const 引用** ⇒ 调用点不触发
///       lvalue-to-rvalue 转换；域外值落到 `default` 分支（返回空串）⇒ 与改前
///       **逐位同结果**。
const char* MotionLiteral(const XnDialectTable* d, const XnMoveKind& kind,
                          const XnArcSense& sense) {
    switch (sEnumRaw(kind)) {                          // **按位取值**（不读枚举值）
        case XN_MOVE_RAPID:
            return (d->modalRapid != nullptr) ? d->modalRapid : "";
        case XN_MOVE_FEED:
        case XN_MOVE_LEAD_IN:
        case XN_MOVE_LEAD_OUT:
            return (d->modalFeed != nullptr) ? d->modalFeed : "";
        case XN_MOVE_ARC:
        case XN_MOVE_HELIX:
            if (sEnumRaw(sense) == XN_ARC_CW) {        // **按位取值**（不读枚举值）
                return (d->arcCW != nullptr) ? d->arcCW : "";
            }
            return (d->arcCCW != nullptr) ? d->arcCCW : "";
        default:
            return "";
    }
}

/// 取平面选择字面量。
/// @return 字面量；无对应字面量时返回空串。
/// @note **按整数值判**（D-109 ③）：形参取 **const 引用**；域外值落到 `default`
///       分支（返回空串）⇒ 与改前**逐位同结果**。
const char* PlaneLiteral(const XnDialectTable* d, const XnArcPlane& plane) {
    switch (sEnumRaw(plane)) {                         // **按位取值**（不读枚举值）
        case XN_ARC_XY:
            return (d->planeXY != nullptr) ? d->planeXY : "";
        case XN_ARC_XZ:
            return (d->planeXZ != nullptr) ? d->planeXZ : "";
        case XN_ARC_YZ:
            return (d->planeYZ != nullptr) ? d->planeYZ : "";
        default:
            return "";
    }
}

/// 取补偿字面量。
/// @return 字面量；无对应字面量时返回空串。
/// @note **按整数值判**（D-109 ③）：形参取 **const 引用**；域外值落到 `default`
///       分支（= "取消补偿"字面量）⇒ 与改前**逐位同结果**。
const char* CompLiteral(const XnDialectTable* d, const XnCompMode& comp) {
    switch (sEnumRaw(comp)) {                         // **按位取值**（不读枚举值）
        case XN_COMP_LEFT:
            return (d->compLeft != nullptr) ? d->compLeft : "";
        case XN_COMP_RIGHT:
            return (d->compRight != nullptr) ? d->compRight : "";
        default:
            return (d->compCancel != nullptr) ? d->compCancel : "";
    }
}

/// 取本次翻译要写出的 **WCS（G54 族）选择字面量**。
///
/// @param[in]  d   方言表（**运行期收窄副本**，见 `Dialect.h` 的 @note）。
/// @param[out] out 接收字面量（**本次不写选择命令时为空串**）。
/// @return XN_OK；**声明支持却无字面量**（不可表达）时返回 `XN_BAD_PARAM`。
///
/// @note **收窄约定**：运行期副本的 `wcsWords` 至多一个非空槽位 = 本次选中的
///       那一档（G54…G59）；能力位 `XN_DIALECT_CAP_WCS_SELECT` **仅在已选中时**
///       置位。**未收窄的完整方言表**（六个槽位都有字面量 ⇒ 未指定选择）⇒
///       **不写**（**不猜**：凭空写一个 G54 会改变坐标解释 ⇒ 实际过切）。
/// @note **不可表达 ⇒ 报错，不静默省略**（D-89 ④）：声明支持却一个字面量都没有
///       ⇒ `XN_BAD_PARAM`（不裁剪、不换缺省坐标系）。
/// @note **契约缺口 ⑩ 已清偿（rev10 订正 rev4 的陈旧登记）**：rev4 当时记的是
///       "自检的合法 G 码集合由 `NcWriter.cpp` 的 `CollectCodes` 扫描得出，其扫描
///       清单**不含** `wcsWords` ⇒ `XnNcCheck_Parse` 会把本层**自己写出的** `G54`
///       判成假阳性"。**该缺口早已被 `b0595be`（W50 / D-89 ④）清偿** ——
///       `NcWriter.cpp` 的 `CollectCodes` **已**逐档扫 `wcsWords[0..5]` ⇒ 本层写出的
///       `G54`/`G55` **不会**被判假阳性（W114 实测：自检通过，status=0）。
///       **残留条件（不是引擎侧缺陷）**：调用方若传入**缺 `wcsWords`** 的方言表
///       （例如把 `wcsWords[6]` 置空的**副本**），自检会把 `G54` 判非法
///       （W114 实测：code=5、"非法 G 码：不在方言表声明的命令字面量集合内"）
///       ⇒ 那是**宿主侧入参契约**（方言表必须声明它能写出的全部命令字面量），
///       **不是**本层与自检之间的不同步。
XnStatus WcsLiteral(const XnDialectTable* d, const char** out) {
    *out = "";
    if ((d->caps & XN_DIALECT_CAP_WCS_SELECT) == 0u) {
        return XN_OK;                         // 未选择 ⇒ 用机床默认 ⇒ 不写
    }
    const char* lit = nullptr;
    int32_t n = 0;
    for (int32_t i = 0; i < 6; ++i) {
        const char* w = d->wcsWords[i];
        if ((w != nullptr) && (w[0] != '\0')) {
            ++n;
            lit = w;
        }
    }
    if (n == 0) {
        return XN_BAD_PARAM;                  // 声明支持却无字面量 ⇒ 不可表达
    }
    if (n > 1) {
        return XN_OK;                         // 未收窄的完整表 ⇒ 未指定选择 ⇒ 不猜
    }
    *out = lit;
    return XN_OK;
}

/// 取**工位 k**（换面/换装夹段）要写出的 **WCS（G54 族）选择字面量**。
///
/// @param[in]  d    方言表（**运行期副本**，见 `Dialect.h` 的 @note）。
/// @param[in]  slot 工位序号（0 起 = 该 `XN_LINK_STATION` 标记在刀路中的**出现序号**）。
/// @param[out] out  接收字面量（**成功时必为非空串**）。
/// @return XN_OK 成功；**不可表达** ⇒ `XN_POST_DIALECT_UNKNOWN`。
///
/// @note **不臆造 G/M 码**：字面量**只**取自方言表 `d->wcsWords[slot]`（G54 族）。
///       缺能力位 / 该槽无字面量 / 工位号超出档数 ⇒ **报错**
///       （`XN_POST_DIALECT_UNKNOWN`），**不静默跳过**、不换缺省坐标系——静默跳过
///       ⇒ 程序落在**用户没指定的坐标系**里跑 ⇒ **程序与刀路不一致 ⇒ 实际过切**。
/// @note **工位序号 = 该标记在刀路中的出现序号**（0 起）：第 k 个 `XN_LINK_STATION`
///       ⇒ 第 k 档（k=0 ⇒ G54 … k=5 ⇒ G59）；超出 `wcsWords[6]` ⇒ 不可表达 ⇒ 报错。
/// @note **确定性（P6）**：本函数**只**依赖方言表与工位序号 ⇒ 同一刀路两次运行
///       产出**逐字节相同**的文本。
XnStatus StationLiteral(const XnDialectTable* d, int32_t slot, const char** out) {
    *out = "";
    if ((d->caps & XN_DIALECT_CAP_WCS_SELECT) == 0u) {
        return XN_POST_DIALECT_UNKNOWN;         // 方言缺 G54 族选择能力 ⇒ 不可表达
    }
    if ((slot < 0) || (slot >= kWcsSlots)) {
        return XN_POST_DIALECT_UNKNOWN;         // 工位号超出 G54 族档数 ⇒ 不可表达
    }
    const char* lit = d->wcsWords[slot];
    if ((lit == nullptr) || (lit[0] == '\0')) {
        return XN_POST_DIALECT_UNKNOWN;         // 该档无字面量 ⇒ 不可表达
    }
    *out = lit;
    return XN_OK;
}

/// 产出一个块并交给写出器。
/// @param text 块的整块文本（可空 = 由 `words` 渲染）。
/// @return Xn_OK；写出失败时同步写入 `em->fault`。
XnStatus EmitBlock(XnEmitter* em, const XnWordList* words, XnPostEvent ev,
                   uint32_t flags, int32_t moveIndex, const char* text,
                   int32_t textLen) {
    XnNcBlock b;
    memset(&b, 0, sizeof(b));
    b.structSize = static_cast<int32_t>(sizeof(XnNcBlock));
    b.blockNo = 0;
    b.lineNo = 0;
    b.moveIndex = moveIndex;
    b.event = ev;
    b.flags = flags;
    b.nWords = (words != nullptr) ? words->n : 0;
    b.reserved0 = 0;
    b.words = (words != nullptr) ? words->words : nullptr;
    b.text = text;
    b.textLen = textLen;
    b.reserved1 = 0;
    XnPostFault fault = XN_POST_OK;
    XnStatus st = XnNcWriter_Append(em->writer, &b, &fault);
    if (!XN_SUCCEEDED(st)) {
        em->fault = fault;
        return st;
    }
    ++em->nBlocks;
    return XN_OK;
}

/// 产出一个纯文本块（如安全行、回参考点、模板）。
/// @return Xn_OK。
XnStatus EmitText(XnEmitter* em, const char* text, XnPostEvent ev,
                  uint32_t flags, int32_t moveIndex) {
    if ((text == nullptr) || (text[0] == '\0')) {
        return XN_OK;
    }
    int32_t len = 0;
    while (text[len] != '\0') {
        ++len;
    }
    return EmitBlock(em, nullptr, ev, flags, moveIndex, text, len);
}

/// 判定模态输出要求（**判定层以 `enableCompress` 为权威开关**，D-62）。
///
/// 上游总开关 `em->opts.modal` 在**写入面**恒等映射为 `em->mopts.enableCompress`
/// （`modal ⇒ enableCompress`，见 `XnEmitter_Begin`）⇒ 判定结果与 rev2 之前
/// **逐位相同**（压缩关闭 ⇒ 全量判定，reason = `XN_MODAL_REASON_DISABLED`）。
/// @return XN_OK。
XnStatus Decide(XnEmitter* em, const XnModalEvent* mev, XnModalDecision* dec) {
    return xn_modal_decide_with_opts(&em->mopts, &em->st, mev, dec);
}

/// 取一条 Move 的**有效刀号**（补偿号 `D` 的取值口径，**唯一真源**）。
///
/// @param em 写出器状态机（只读）。
/// @param mv 该 Move（只读）。
/// @return 有效刀号（0 = 未装刀 ⇒ 补偿号按"保持现状"处置）。
/// @note **口径**：Move **显式带刀号**（`mv->tool != 0`）⇒ 用它；否则沿用**上一状态**
///       的刀号（`em->st.tool`）⇒ 与模态事件的刀号（`mev.tool`）**逐位同源**。
/// @note **为什么不能取 `em->tool`**（W160 / D-191 ⑦ 的 D-a）：`em->tool` 只在
///       `AdvanceMove`（**块产出之后**）更新 ⇒ 它是**上一状态**的刀号 ⇒ 补偿号
///       **滞后一拍**（程序首拍恒为 `D0` ＝ 控制器上的"取消/无刀补"，而轨迹是
///       **已偏置**的轨迹）。`em->tool` 与 `em->st.tool` 恒等（`AdvanceMove` 在
///       同一条件下同写），但**语义**上前者是"已产出的刀号"、后者是"模态态里的
///       当前刀号" ⇒ 取值一律走本函数，**不各写各的**。
int32_t EffectiveTool(const XnEmitter* em, const XnMove* mv) {
    return (mv->tool != 0) ? mv->tool : em->st.tool;
}

/// 推进模态状态（**状态迁移的唯一入口**）。
/// @param motion 该 Move 之后的运动模态。
/// @param plane  该 Move 之后的平面模态。
/// @note **按整数值判**（D-109 ③）：枚举形参取 **const 引用** ⇒ 调用点不触发
///       lvalue-to-rvalue 转换（越界值按位传下去，不在调用点炸）。
void AdvanceMove(XnEmitter* em, const XnMove* mv, const XnMoveKind& motion,
                 const XnArcPlane& plane) {
    em->st.plane = plane;
    em->st.motion = motion;
    em->st.comp = mv->comp;
    if (mv->tool != 0) {
        em->st.tool = mv->tool;
        em->tool = mv->tool;
    }
    if (sEnumRaw(mv->kind) != XN_MOVE_RAPID) {         // **按位取值**（不读枚举值）
        em->st.feed = mv->feed;
        em->st.rpm = mv->rpm;
    }
    em->pos = mv->pt;
    em->havePos = 1;
}

} // namespace

// ── 生命周期 ────────────────────────────────────────────────────────────

extern "C" XnStatus XnEmitter_Create(XnArena* arena, XnEmitter** out) {
    if ((arena == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    XnEmitter* em = nullptr;
    XnStatus st = XN_ARENA_NEW(arena, XnEmitter, 1, &em);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    memset(em, 0, sizeof(*em));
    em->arena = arena;
    em->fault = XN_POST_OK;
    *out = em;
    return XN_OK;
}

extern "C" XnStatus XnEmitter_DefaultOpts(XnEmitterOpts* opts) {
    if (opts == nullptr) {
        return XN_BAD_PARAM;
    }
    opts->structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
    opts->programNo = 1;
    opts->metric = 1;
    opts->decimals = 0;
    opts->modal = 1;
    opts->blockJoin = 0;
    opts->safetyLine = 0;
    opts->solveIk = 0;
    opts->machine = XN_HANDLE_NULL;
    opts->headerTpl = nullptr;
    opts->footerTpl = nullptr;
    return XN_OK;
}

extern "C" XnStatus XnEmitter_SetMacro(XnEmitter* em, XnMacro* macro) {
    if (em == nullptr) {
        return XN_BAD_PARAM;
    }
    em->macro = macro;
    return XN_OK;
}

extern "C" XnStatus XnEmitter_Begin(XnEmitter* em, const XnDialectTable* dialect,
                                    const XnEmitterOpts* opts) {
    if ((em == nullptr) || (dialect == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (em->begun != 0) {
        return XN_BAD_PARAM;
    }
    XnEmitterOpts o;
    if (opts != nullptr) {
        if (opts->structSize != static_cast<int32_t>(sizeof(XnEmitterOpts))) {
            return XN_BAD_PARAM;
        }
        o = *opts;
    } else {
        o.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
        o.programNo = 1;
        o.metric = 1;
        o.decimals = 0;
        o.modal = 1;
        o.blockJoin = 0;
        o.safetyLine = 0;
        o.solveIk = 0;
        o.machine = XN_HANDLE_NULL;
        o.headerTpl = nullptr;
        o.footerTpl = nullptr;
    }
    // 方言的最小能力：运动模态的命令字面量必须存在，否则无法表达任何运动。
    if (((dialect->modalRapid == nullptr) || (dialect->modalRapid[0] == '\0')) &&
        ((dialect->modalFeed == nullptr) || (dialect->modalFeed[0] == '\0'))) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    em->dialect = dialect;
    em->opts = o;
    // **模态选项：上游总开关的恒等映射**（D-62）——`XnEmitterOpts.modal`（总开关）
    // ⇒ `XnModalOpts.enableCompress`（**判定层的权威开关**）。映射恒等 ⇒
    // 既有 NC 输出**逐字节不变**，而 `enableCompress` 从"只写不读"变为真被消费。
    em->mopts.structSize     = static_cast<int32_t>(sizeof(XnModalOpts));
    em->mopts.enableCompress = o.modal;          // `modal ⇒ enableCompress`
    em->mopts.enableBlockJoin = o.blockJoin;
    em->mopts.enableArcFit   = 0;                // 圆弧拟合默认关闭（改的是几何）
    em->mopts.reserved0      = 0;
    em->mopts.reserved1      = 0;
    em->mopts.joinTolMm      = 0.0;              // 0 = 用缺省容差
    em->mopts.fitTolMm       = 0.0;
    em->mopts.fitTolDeg      = 0.0;
    XnStatus st = XnModal_InitState(&em->st);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = XnNcWriter_Create(em->arena, &em->writer);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnNcWriterOpts wo;
    wo.structSize = static_cast<int32_t>(sizeof(XnNcWriterOpts));
    wo.metric = o.metric;
    wo.decimals = o.decimals;
    wo.lineNumbers = 0;          // 用方言默认
    wo.maxLineLen = 0;           // 用方言默认
    wo.blockNoStart = 0;         // 用方言默认
    wo.blockNoStep = 0;          // 用方言默认
    wo.reserved0 = 0;
    wo.reserved1 = 0;
    wo.reserved2 = 0;
    st = XnNcWriter_Begin(em->writer, dialect, &wo);
    if (!XN_SUCCEEDED(st)) {
        em->fault = XN_POST_LIMIT;
        return st;
    }
    em->begun = 1;
    em->ended = 0;
    em->headerDone = 0;
    em->firstMotion = 1;
    return XN_OK;
}

namespace {

/// 三维距离。
double dist3(double dx, double dy, double dz) {
    return sqrt(dx * dx + dy * dy + dz * dz);
}

/// 把整数按补零宽度格式化为十进制文本（程序号/子程序号）。
/// @return 字符数（不含结尾 NUL）；0 = 失败。
int32_t FormatPaddedInt(char* buf, int32_t cap, int32_t value, int32_t digits) {
    if (value < 0) {
        return 0;
    }
    char tmp[24];
    int32_t k = 0;
    uint32_t v = static_cast<uint32_t>(value);
    if (v == 0U) {
        tmp[k] = '0';
        ++k;
    }
    while (v > 0U) {
        tmp[k] = static_cast<char>('0' + static_cast<int32_t>(v % 10U));
        ++k;
        v /= 10U;
    }
    int32_t total = (digits > k) ? digits : k;
    if (total + 1 > cap) {
        return 0;
    }
    int32_t o = 0;
    for (int32_t i = k; i < total; ++i) {
        buf[o] = '0';
        ++o;
    }
    for (int32_t i = k - 1; i >= 0; --i) {
        buf[o] = tmp[i];
        ++o;
    }
    buf[o] = '\0';
    return o;
}

/// 判定该 Move 触发的事件种类。
/// @note **事件枚举无"直线运动"项**（契约缺口）：本层以所属切削段的事件标注
///       直线运动块（段首/段内 = `XN_EV_CUT_BEGIN`，段末 = `XN_EV_CUT_END`），
///       切削段外的定位快移记为 `XN_EV_LEAD`。
XnPostEvent EventOf(const XnMove* mv, int32_t* inCut) {
    switch (sEnumRaw(mv->kind)) {                      // **按位取值**（不读枚举值）
        case XN_MOVE_ARC:
        case XN_MOVE_HELIX:
            return XN_EV_ARC;
        case XN_MOVE_LEAD_IN:
        case XN_MOVE_LEAD_OUT:
            return XN_EV_LEAD;
        case XN_MOVE_DRILL:
            return XN_EV_CYCLE;
        case XN_MOVE_DWELL:
            return XN_EV_DWELL;
        default:
            break;
    }
    const int32_t linkRaw = sEnumRaw(mv->link);       // **按位取值**（不读枚举值）
    if (linkRaw == XN_LINK_CUT) {
        *inCut = 1;
        return XN_EV_CUT_BEGIN;
    }
    if (linkRaw == XN_LINK_RETRACT) {
        *inCut = 0;
        return XN_EV_CUT_END;
    }
    return (*inCut != 0) ? XN_EV_CUT_BEGIN : XN_EV_LEAD;
}

/// 查机床运动链的旋转关节数。
/// @return 旋转关节数（0..3）；机床句柄无效时返回 -1（未知）。
int32_t RotaryCount(const XnEmitter* em) {
    if (em->opts.machine == XN_HANDLE_NULL) {
        return -1;
    }
    XnMachine m;
    if (!XN_SUCCEEDED(XnMachine_Ask(em->opts.machine, &m))) {
        return -1;
    }
    int32_t n = 0;
    for (int32_t i = 0; i < m.chain.nJoints; ++i) {
        if (m.chain.joints[i].type != XN_JOINT_LINEAR) {
            ++n;
        }
    }
    return (n > 3) ? 3 : n;
}

/// 产出程序头（模板 + 程序号 + 安全行 + WCS 选择）。
/// @return XN_OK。
XnStatus EmitProgramHeader(XnEmitter* em) {
    const XnDialectTable* d = em->dialect;
    XnStatus st = EmitText(em, em->opts.headerTpl, XN_EV_COMMENT,
                           XN_NC_BLOCK_COMMENT | XN_NC_BLOCK_PROGRAM, -1);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if ((d->progBegin != nullptr) && (d->progBegin[0] != '\0')) {
        XnWordList l;
        memset(&l, 0, sizeof(l));
        // 程序号是**一个字**（"O1000"），不是两个字（"O" + "1000"）——后者在
        // ISO 6983 里是非法词。
        char buf[64];
        int32_t k = 0;
        while ((d->progBegin[k] != '\0') && (k < 32)) {
            buf[k] = d->progBegin[k];
            ++k;
        }
        char num[32];
        int32_t no = (em->opts.programNo > 0) ? em->opts.programNo : 1;
        int32_t n = FormatPaddedInt(num, 32, no, d->programNoDigits);
        for (int32_t i = 0; (i < n) && (k < 60); ++i) {
            buf[k] = num[i];
            ++k;
        }
        buf[k] = '\0';
        AddText(&l, buf);
        st = EmitBlock(em, &l, XN_EV_PROGRAM_BEGIN,
                       XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL, -1,
                       nullptr, 0);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    st = EmitText(em, d->safetyLine, XN_EV_PROGRAM_BEGIN,
                  XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL, -1);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    // ── **工件坐标系（WCS）选择命令**（D-89 ④）─────────────────────────
    //
    // 位置：**安全起始行之后、第一个运动块之前**，独占一行。
    // 为何必须有这一行：`XnPostOpts.wcsIndex` 早已被真消费（可表达性校验），
    // 但此前**写不出去** ⇒ 程序落在机床默认坐标系里跑 ⇒ **程序与刀路不一致
    // ⇒ 实际过切**（D-11 给该通道加的原理由）。
    // 字面量**取自方言表**（`wcsWords`）——本层**不臆造** G/M 码。
    const char* wcs = nullptr;
    st = WcsLiteral(d, &wcs);
    if (!XN_SUCCEEDED(st)) {
        em->fault = XN_POST_DIALECT;
        return st;
    }
    if (wcs[0] != '\0') {
        st = EmitText(em, wcs, XN_EV_PROGRAM_BEGIN,
                      XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL, -1);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    return XN_OK;
}

/// 产出程序尾（活动模态写回 → 取消补偿 → 取消循环 → 停主轴 → 程序尾）。
/// @return XN_OK。
XnStatus EmitProgramFooter(XnEmitter* em) {
    const XnDialectTable* d = em->dialect;
    XnWordList l;
    memset(&l, 0, sizeof(l));
    if (em->st.plane != XN_ARC_NONE) {
        const char* p = PlaneLiteral(d, em->st.plane);
        if (p[0] != '\0') {
            AddText(&l, p);
        }
    }
    if (em->st.motion == XN_MOVE_RAPID) {
        AddText(&l, d->modalRapid);
    } else if (em->st.motion == XN_MOVE_FEED) {
        AddText(&l, d->modalFeed);
    }
    if (em->st.comp != XN_COMP_OFF) {
        AddText(&l, d->compCancel);
    }
    if (em->st.inCycle != 0) {
        AddText(&l, d->cycleCancel);
    }
    AddText(&l, d->spindleStop);
    AddText(&l, d->progEnd);
    XnStatus st = EmitBlock(em, &l, XN_EV_PROGRAM_END,
                            XN_NC_BLOCK_PROGRAM | XN_NC_BLOCK_MODAL_FULL, -1,
                            nullptr, 0);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    return EmitText(em, em->opts.footerTpl, XN_EV_COMMENT,
                    XN_NC_BLOCK_COMMENT | XN_NC_BLOCK_PROGRAM, -1);
}

/// 产出换刀块组（定向 → 退刀 → 换刀）。
/// @return XN_OK。
XnStatus EmitToolChange(XnEmitter* em, int32_t tool) {
    const XnDialectTable* d = em->dialect;
    int32_t capable = 0;
    XnStatus st = XnDialect_Capable(d, XN_DIALECT_CAP_TOOL_CHANGE, &capable);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if ((capable == 0) || (d->toolChangeWords == nullptr)) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    if ((d->caps & XN_DIALECT_CAP_ORIENT) != 0) {
        XnWordList l;
        memset(&l, 0, sizeof(l));
        AddText(&l, d->orient);
        st = EmitBlock(em, &l, XN_EV_TOOL_CHANGE,
                       XN_NC_BLOCK_TOOL_CHANGE | XN_NC_BLOCK_MODAL_FULL, -1,
                       nullptr, 0);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    st = EmitText(em, d->refPoint, XN_EV_TOOL_CHANGE,
                  XN_NC_BLOCK_TOOL_CHANGE | XN_NC_BLOCK_MODAL_FULL, -1);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnWordList l;
    memset(&l, 0, sizeof(l));
    for (int32_t i = 0; sEnumRaw(d->toolChangeWords[i].word) != XN_DIALECT_WORD_NONE ||
                        (d->toolChangeWords[i].text != nullptr); ++i) {
        const XnDialectToken* tk = &d->toolChangeWords[i];
        const int32_t wordRaw = sEnumRaw(tk->word);   // **按位取值**（不读枚举值）
        if (wordRaw == XN_DIALECT_WORD_NONE) {
            AddText(&l, tk->text);
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_T) {
            AddNum(&l, XN_DIALECT_WORD_T, static_cast<double>(tool));
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_D) {
            // 补偿号约定与刀号同值（控制器事实上的默认约定）
            AddNum(&l, XN_DIALECT_WORD_D, static_cast<double>(tool));
            continue;
        }
        // 其余字：IR 无来源 ⇒ 不可表达（不臆造数值）
        em->fault = XN_POST_DIALECT;
        return XN_POST_UNREPRESENTABLE;
    }
    return EmitBlock(em, &l, XN_EV_TOOL_CHANGE,
                     XN_NC_BLOCK_TOOL_CHANGE | XN_NC_BLOCK_MODAL_FULL, -1,
                     nullptr, 0);
}

/// 产出子程序入口块（**模态组栈压入 + 深度 +1 + 子程序不继承调用方模态态**）。
/// @return XN_OK。
XnStatus EmitSubBegin(XnEmitter* em) {
    const XnDialectTable* d = em->dialect;
    if ((d->subBegin == nullptr) || (d->subBegin[0] == '\0')) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    // ── 模态组栈：压入**调用方**的模态态，深度 +1（D-62）────────────────────
    //
    // 深度是**状态**（`XnModalState.subDepth`）也是**模态组栈的索引**：
    // 每层子程序各占一个栈槽 ⇒ 栈深 = 嵌套深度。超限**报错**（不截断、不静默
    // 合并层级——那会丢模态态 ⇒ 程序与刀路不一致）。
    XnModalState* const stp = &em->st;             // 模态态的唯一表示
    if (stp->subDepth >= kMaxSubDepth) {
        em->fault = XN_POST_LIMIT;
        return XN_POST_UNREPRESENTABLE;            // 嵌套深度超限：报不可表达
    }
    em->subStack[stp->subDepth] = *stp;            // 保存调用方的模态态
    ++stp->subDepth;                               // 进入子程序块：深度 +1
    // ── 子程序**不继承**调用方的模态态（"反之亦然"的那一半）────────────────
    //
    // 子程序可能被多处调用，调用点的模态态未必相同 ⇒ 子程序内的模态态必须
    // **自足**：进入子程序即把模态态复位为"什么都没假定"，并令子程序内的
    // **首个运动块强制全量输出**（`em->subFirstMotion`）⇒ 子程序不依赖调用点的
    // 模态态（反之，主程序的状态不泄漏到子程序）。
    stp->plane  = XN_ARC_NONE;                    // 平面未选
    stp->motion = XN_MOVE_RAPID;                  // 运动模态"未设"不可表达（Modal.cpp 缺口 ①）
    stp->comp   = XN_COMP_OFF;                    // 补偿关闭
    stp->feed   = 0.0;                            // 无进给值（不假定）
    stp->rpm    = 0.0;                            // 无转速值（不假定）
    em->subFirstMotion = 1;
    ++em->nSub;
    XnWordList l;
    memset(&l, 0, sizeof(l));
    AddText(&l, d->subBegin);
    char buf[32];
    if (FormatPaddedInt(buf, 32, em->nSub, d->programNoDigits) > 0) {
        AddText(&l, buf);
    }
    return EmitBlock(em, &l, XN_EV_SUB_BEGIN,
                     XN_NC_BLOCK_SUB | XN_NC_BLOCK_MODAL_FULL, -1, nullptr, 0);
}

/// 产出子程序返回块（**模态组栈弹出 + 深度 −1 + 写回调用方的模态态**）。
/// @return XN_OK。
XnStatus EmitSubEnd(XnEmitter* em) {
    const XnDialectTable* d = em->dialect;
    XnModalState* const stp = &em->st;             // 模态态的唯一表示
    // ── 模态组栈：弹出并**恢复调用方的模态态**（子程序内的状态不泄漏到主程序）─
    if (stp->subDepth <= 0) {
        // 子程序结束多于开始：IR 不自洽 ⇒ 报错（不静默忽略）
        em->fault = XN_POST_OTHER;
        return XN_POST_UNREPRESENTABLE;
    }
    const int32_t subInCycle = stp->inCycle;      // 子程序侧的固定循环态
    --stp->subDepth;                              // 退出子程序块：深度 −1
    *stp = em->subStack[stp->subDepth];            // 恢复调用方的模态态（含其深度）
    // ── 写回**调用方**的模态态（控制器侧的模态态必须与状态机逐位一致）──────
    XnWordList l;
    memset(&l, 0, sizeof(l));
    if (stp->plane != XN_ARC_NONE) {
        const char* p = PlaneLiteral(d, stp->plane);
        if (p[0] != '\0') {
            AddText(&l, p);
        }
    }
    if (stp->motion == XN_MOVE_RAPID) {
        AddText(&l, d->modalRapid);
    } else if (stp->motion == XN_MOVE_FEED) {
        AddText(&l, d->modalFeed);
    }
    // 补偿：写回**调用方**的补偿态（无补偿 ⇒ 取消补偿）。不写回则子程序内的补偿
    // 会泄漏到主程序（控制器侧仍带着补偿，而状态机以为已关闭 ⇒ 程序不一致）。
    if (stp->comp != XN_COMP_OFF) {
        AddText(&l, CompLiteral(d, stp->comp));
    } else {
        AddText(&l, d->compCancel);
    }
    // 固定循环：子程序侧的循环必须取消（控制器侧与状态机必须一致）；取消后调用方
    // 的循环态一并作废（控制器已退出循环 ⇒ 状态机不得再声称在循环内）。
    if (subInCycle != 0) {
        AddText(&l, d->cycleCancel);
        stp->inCycle = 0;
    }
    AddText(&l, d->subEnd);
    return EmitBlock(em, &l, XN_EV_SUB_END,
                     XN_NC_BLOCK_SUB | XN_NC_BLOCK_MODAL_FULL, -1, nullptr, 0);
}

/// 产出固定循环取消块（循环组结束时）。
/// @return XN_OK。
XnStatus EmitCycleCancel(XnEmitter* em) {
    const XnDialectTable* d = em->dialect;
    if (d->cycleCancel == nullptr) {
        em->fault = XN_POST_CYCLE;
        return XN_POST_UNREPRESENTABLE;
    }
    XnWordList l;
    memset(&l, 0, sizeof(l));
    AddText(&l, d->cycleCancel);
    em->st.inCycle = 0;
    return EmitBlock(em, &l, XN_EV_CYCLE,
                     XN_NC_BLOCK_CYCLE | XN_NC_BLOCK_MODAL_FULL, -1,
                     nullptr, 0);
}

/// 追加一个字到待写出的块。
void PendAddNum(XnEmitter* em, XnDialectWord kind, double v) {
    if (em->pendN >= kMaxWords) {
        return;
    }
    XnNcWord* w = &em->pendWords[em->pendN];
    w->kind = kind;
    w->isText = 0;
    w->text = nullptr;
    w->value = v;
    ++em->pendN;
}

/// 写出一个待写出的块（块合并的前瞻落地）。
/// @return XN_OK。
XnStatus FlushPending(XnEmitter* em) {
    if (em->pendValid == 0) {
        return XN_OK;
    }
    XnWordList l;
    memset(&l, 0, sizeof(l));
    memcpy(l.words, em->pendWords, sizeof(em->pendWords));
    l.n = em->pendN;
    em->pendValid = 0;
    em->pendN = 0;
    return EmitBlock(em, &l, em->pendEvent, em->pendFlags, em->pendIndex,
                     nullptr, 0);
}

/// 追加旋转字（A/B/C）；必要时就地求 IK。
/// @return XN_OK。
XnStatus AddRotary(XnEmitter* em, XnWordList* l, const XnMove* mv) {
    const XnDialectTable* d = em->dialect;
    double ang[3] = {0.0, 0.0, 0.0};
    int32_t nAng = 0;
    /* **机床旋转关节数**（0..3；**-1 = 未知**：机床句柄为空或 `XnMachine_Ask`
     * 失败）——提前取一次：`RotaryCount` 是**纯查询**（只读机床链 ⇒ 无副作用）
     * ⇒ 与原先在写出口取到的值**逐位同结果**。 */
    const int32_t nRotCap = RotaryCount(em);
    if (mv->jointValid != 0) {
        ang[0] = mv->a;
        ang[1] = mv->b;
        ang[2] = mv->c;
        nAng = 3;
        /* ── **G1：容量判据**（W165）─────────────────────────────────────────
         *
         * **危害**：宿主给了三个关节角，而机床只有 `nRotCap` 个旋转关节 ⇒ 原先
         * `nAng = nRotCap` 把多出来的角**静默截断**；`nRotCap == 0` 时更甚 ⇒
         * `nAng <= 0` ⇒ `return XN_OK` ⇒ **宿主给的角被零告警丢弃**、NC 里**零
         * 旋转字** ⇒ 宿主以为"程序已命令该姿态"，实际机床按**控制器当前**位姿走 ⇒
         * 撞机/过切。⇒ 不可表达一律**报错**（铁律：不得静默钳位）。
         *
         * **判据（位置序）**：`a/b/c` ↔ 旋转关节 1/2/3（**位置序**，见本函数 IK
         * 分支的 `ang[nRot] = ir.joints[i]`）⇒ 所需旋转轴位数 = **最高非零角的下标
         * + 1**（三者全零 ⇒ 0 = "无旋转需求"）。所需轴位数 **> 机床旋转关节数**
         * ⇒ **不可表达** ⇒ `XN_POST_UNREPRESENTABLE`（`em->fault = XN_POST_LIMIT`
         * = "运动超出控制器表达/行程能力"；**零新枚举值**）。
         *
         * **为什么用"位置"而不是"非零角的个数"**：计数判据（"非零角个数 > 关节
         * 数"）**漏掉**一类真实丢弃——机床 2 个旋转关节、宿主给 `a=0, b=0, c=45`
         * ⇒ 非零角个数 = 1 ≤ 2 ⇒ 计数判据**放行** ⇒ 而写出口把 `nAng` 截到 2 ⇒
         * `C=45` **仍被静默丢弃**（"首轴为零的高位角"正是被丢弃的形态）。位置判据
         * 判"需要轴 3" ⇒ 3 > 2 ⇒ 报错 ⇒ **该洞被堵上**。且**所需轴位数 ≥ 非零角
         * 个数**恒成立 ⇒ 位置判据是计数判据的**真超集** ⇒ 计数判据要求的全部
         * 报错**仍然报错**（只多不少）。
         *
         * **全零不报错**：三轴机床上宿主 IK 的合法结果就是 `a=b=c=0` ⇒ 所需轴位数
         * = 0 ⇒ `0 > nRotCap` 恒假（`nRotCap >= 0`）⇒ 放行 ⇒ **既有行为零变化**。
         *
         * **未知容量不判**（`nRotCap < 0`：机床句柄为空 / 询问失败）⇒ 机床有几个
         * 旋转关节**不可知** ⇒ 判据的前提不成立 ⇒ **不报错**（保持既有行为：写出
         * A/B/C 三字）⇒ 免得把"不可知"当成"不可表达"。
         */
        int32_t need = 0;
        for (int32_t i = 0; i < 3; ++i) {
            if (ang[i] != 0.0) {
                need = i + 1;                  // 位置序：最高非零角 ⇒ 所需轴位数
            }
        }
        if ((nRotCap >= 0) && (need > nRotCap)) {
            em->fault = XN_POST_LIMIT;
            return XN_POST_UNREPRESENTABLE;
        }
    } else {
        if (IsVertical(&mv->axis) != 0) {
            return XN_OK;            // 三轴刀路：无需旋转字
        }
        if ((em->opts.solveIk == 0) || (em->opts.machine == XN_HANDLE_NULL)) {
            // 不沿用上一组角度（那会造成跳变）：无解即报错
            em->fault = XN_POST_OTHER;
            return XN_POST_UNREPRESENTABLE;
        }
        XnIkOpts io;
        memset(&io, 0, sizeof(io));
        io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
        io.mode = XN_IK_NEAREST;
        io.lockAxis = -1;
        io.nPrev = em->nPrev;
        for (int32_t i = 0; i < em->nPrev && i < 6; ++i) {
            io.prev[i] = em->prevJoints[i];
        }
        io.tolDeg = 0.0;
        XnIkResult ir;
        memset(&ir, 0, sizeof(ir));
        ir.structSize = static_cast<int32_t>(sizeof(XnIkResult));
        XnStatus st = XnIk_Solve(em->opts.machine, &mv->pt, &mv->axis, &io, &ir);
        if (!XN_SUCCEEDED(st)) {
            em->fault = XN_POST_OTHER;
            return XN_POST_UNREPRESENTABLE;
        }
        XnMachine m;
        int32_t nRot = -1;
        if (XN_SUCCEEDED(XnMachine_Ask(em->opts.machine, &m))) {
            nRot = 0;
            for (int32_t i = 0; i < m.chain.nJoints; ++i) {
                if (m.chain.joints[i].type != XN_JOINT_LINEAR) {
                    if (nRot < 3) {
                        ang[nRot] = ir.joints[i];
                    }
                    ++nRot;
                }
            }
            if (nRot > 3) {
                nRot = 3;
            }
            nAng = nRot;
        }
        em->nPrev = (ir.nJoints <= 6) ? ir.nJoints : 6;
        for (int32_t i = 0; i < em->nPrev; ++i) {
            em->prevJoints[i] = ir.joints[i];
        }
    }
    if ((nRotCap >= 0) && (nRotCap < nAng)) {
        nAng = nRotCap;
    }
    if (nAng <= 0) {
        return XN_OK;
    }
    if ((d->caps & XN_DIALECT_CAP_5AXIS) == 0) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_UNREPRESENTABLE;
    }
    /* **记录"已发出的旋转位姿"**（W165 / G2 的模态继承判据用）——记的是**写进 NC
     * 的那一份**（控制器看得见的），不是"想要"的那一份。 */
    const int32_t nBefore = l->n;
    AddNum(l, XN_DIALECT_WORD_A, ang[0]);
    if (nAng > 1) {
        AddNum(l, XN_DIALECT_WORD_B, ang[1]);
    }
    if (nAng > 2) {
        AddNum(l, XN_DIALECT_WORD_C, ang[2]);
    }
    const int32_t nAdded = l->n - nBefore;
    if (nAdded == nAng) {
        for (int32_t i = 0; i < nAng; ++i) {
            em->rotVal[i] = ang[i];
        }
        em->rotN = nAng;
        em->rotHave = 1;
    } else {
        /* 字表溢出 ⇒ **位姿没被完整表达** ⇒ 控制器当前位姿**不可假定**
         * ⇒ 后续判"模态继承"时一律判"不成立"（保守方向：不静默继承）。 */
        em->rotHave = 0;
    }
    return XN_OK;
}

/// 统计被省略的模态字数（门禁指标）。
void CountSaved(XnEmitter* em, const XnModalDecision* dec, int32_t isCut) {
    if (dec->needPlane == 0) {
        ++em->nModalSaved;
    }
    if (dec->needMotion == 0) {
        ++em->nModalSaved;
    }
    if (dec->needComp == 0) {
        ++em->nModalSaved;
    }
    if ((isCut != 0) && (dec->needFeed == 0)) {
        ++em->nModalSaved;
    }
    if ((isCut != 0) && (dec->needSpindle == 0)) {
        ++em->nModalSaved;
    }
}

/// 派发宏事件（宏缺席不影响正确性）。
/// @return XN_OK。
XnStatus DispatchMacro(XnEmitter* em, const XnMove* mv, XnPostEvent ev,
                       int32_t index) {
    if (em->macro == nullptr) {
        return XN_OK;
    }
    XnMacroCtx ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.structSize = static_cast<int32_t>(sizeof(XnMacroCtx));
    ctx.event = ev;
    ctx.moveIndex = index;
    ctx.tool = mv->tool;
    /* 三个枚举字段承载 Move 的枚举值：`XnEmitter_Move` 入口已按
       `sMoveEnumsInDomain` **拒掉域外值** ⇒ 此处的取值**必在域内** ⇒ 拷贝
       本身不构成越界读（D-109 ③）。*/
    ctx.kind = mv->kind;
    ctx.plane = mv->arcPlane;
    ctx.comp = mv->comp;
    ctx.error = 0;
    ctx.textLen = 0;
    ctx.text = nullptr;
    ctx.feed = mv->feed;
    ctx.rpm = mv->rpm;
    XnStatus st = XnMacro_Dispatch(em->macro, ev, &ctx);
    if (!XN_SUCCEEDED(st)) {
        em->fault = XN_POST_MACRO;
        return XN_POST_MACRO_ERROR;
    }
    if ((ctx.error != 0) || (ctx.textLen <= 0) || (ctx.text == nullptr)) {
        return XN_OK;
    }
    return EmitText(em, ctx.text, ev, XN_NC_BLOCK_MACRO, index);
}

/// 产出圆弧块的字表（**恒用 I/J/K，绝不与 R 同现**）。
/// @return XN_OK。
XnStatus BuildArc(XnEmitter* em, const XnMove* mv, XnWordList* l,
                  const XnModalDecision* dec) {
    const XnDialectTable* d = em->dialect;
    const int32_t planeRaw = sEnumRaw(mv->arcPlane);  // **按位取值**（不读枚举值）
    uint32_t need = 0;
    if (planeRaw == XN_ARC_XY) {
        need = XN_DIALECT_CAP_ARC_XY;
    } else if (planeRaw == XN_ARC_XZ) {
        need = XN_DIALECT_CAP_ARC_XZ;
    } else if (planeRaw == XN_ARC_YZ) {
        need = XN_DIALECT_CAP_ARC_YZ;
    } else {
        em->fault = XN_POST_ARC;
        return XN_POST_UNREPRESENTABLE;
    }
    int32_t capable = 0;
    XnStatus st = XnDialect_Capable(d, need, &capable);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (capable == 0) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    // 起点：上一条 Move 的终点（IR 不携带圆弧起点）
    double sx = 0.0, sy = 0.0, sz = 0.0;
    if (em->havePos != 0) {
        sx = em->pos.x;
        sy = em->pos.y;
        sz = em->pos.z;
    } else if (mv->arcFull != 0) {
        sx = mv->pt.x;
        sy = mv->pt.y;
        sz = mv->pt.z;
    } else {
        em->fault = XN_POST_ARC;
        return XN_POST_UNREPRESENTABLE;
    }
    if ((mv->arcFull != 0) && ((d->caps & XN_DIALECT_CAP_ARC_FULL) == 0)) {
        // 整圆不可表达：报错而非拆成两个半圆（近似即不一致）
        em->fault = XN_POST_ARC;
        return XN_POST_UNREPRESENTABLE;
    }
    double r1 = dist3(mv->center.x - sx, mv->center.y - sy, mv->center.z - sz);
    double r2 = dist3(mv->center.x - mv->pt.x, mv->center.y - mv->pt.y,
                      mv->center.z - mv->pt.z);
    double tol = kArcTol * ((r1 > 1.0) ? r1 : 1.0);
    if (fabs(r1 - r2) > tol) {
        em->fault = XN_POST_ARC;
        return XN_POST_UNREPRESENTABLE;
    }
    // 圆心偏移（平面决定轴向；ISO 的 I/J 在各平面下的含义）
    double di = 0.0, dj = 0.0;
    if (planeRaw == XN_ARC_XY) {
        di = mv->center.x - sx;
        dj = mv->center.y - sy;
    } else if (planeRaw == XN_ARC_XZ) {
        di = mv->center.x - sx;
        dj = mv->center.z - sz;
    } else {
        di = mv->center.y - sy;
        dj = mv->center.z - sz;
    }
    if ((mv->arcFull != 0) && ((d->caps & XN_DIALECT_CAP_ARC_FULL_ABS_IJK) != 0)) {
        if (planeRaw == XN_ARC_XY) {
            di = mv->center.x;
            dj = mv->center.y;
        } else if (planeRaw == XN_ARC_XZ) {
            di = mv->center.x;
            dj = mv->center.z;
        } else {
            di = mv->center.y;
            dj = mv->center.z;
        }
    }
    const char* p = PlaneLiteral(d, mv->arcPlane);
    if (p[0] != '\0') {
        AddText(l, p);                     // 圆弧恒显式平面
    }
    const char* m = MotionLiteral(d, XN_MOVE_ARC, mv->arcSense);
    if (m[0] != '\0') {
        AddText(l, m);                     // 圆弧恒显式旋向（缺口 ①）
    }
    if (dec->needComp != 0) {
        const char* c = CompLiteral(d, mv->comp);
        if (c[0] != '\0') {
            AddText(l, c);
            if (sEnumRaw(mv->comp) != XN_COMP_OFF) {    // **按位取值**（不读枚举值）
                // **补偿号 = 该 Move 的有效刀号**（W160 / D-191 ⑦ 的 D-a）：
                // 原先取 `em->tool`（**上一状态**）⇒ 程序首拍恒为 `D0`、换刀那一拍
                // 仍是**旧刀号** ⇒ 控制器的补偿寄存器与**实际在刀**不符。
                AddNum(l, XN_DIALECT_WORD_D,
                       static_cast<double>(EffectiveTool(em, mv)));
            }
        }
    }
    if (mv->arcFull == 0) {
        AddNum(l, XN_DIALECT_WORD_X, mv->pt.x);
        AddNum(l, XN_DIALECT_WORD_Y, mv->pt.y);
        AddNum(l, XN_DIALECT_WORD_Z, mv->pt.z);
    }
    st = AddRotary(em, l, mv);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    AddNum(l, XN_DIALECT_WORD_I, di);
    AddNum(l, XN_DIALECT_WORD_J, dj);
    if ((dec->needFeed != 0) && (mv->feed > 0.0)) {
        AddNum(l, XN_DIALECT_WORD_F, mv->feed);
    }
    if ((dec->needSpindle != 0) && (mv->rpm > 0.0)) {
        AddNum(l, XN_DIALECT_WORD_S, mv->rpm);
    }
    return XN_OK;
}

/// 判"钻削块的旋转模态继承"是否成立（**该块不写旋转字** ⇒ 控制器沿用上一块
/// 的旋转位姿 ⇒ 只有"所需姿态 ≡ 已发出位姿"才成立）。
///
/// @param[in,out] em 状态机（失败时写 `em->fault`）。
/// @param[in]     mv 待写出的 Move（只读）。
/// @return XN_OK（成立） 或 XN_POST_UNREPRESENTABLE（不成立）。
/// @note **判据**（W165 / G2）：
///       ① `jointValid == 0`（宿主未给关节角）⇒ 姿态由**刀轴**决定：
///          - 刀轴**竖直** ⇒ **无旋转需求** ⇒ 模态继承平凡成立 ⇒ 放行（与
///            `AddRotary` 的"三轴刀路：无需旋转字"**同一口径**）；
///          - 刀轴**非竖直** ⇒ 需要旋转，而本块**不写**旋转字 ⇒ 模态继承**给不出**
///            所需姿态 ⇒ **不可表达** ⇒ 报错。**不重算 IK**（宿主可能已把旋转算进
///            关节角 ⇒ 重算 ⇒ 重复旋转；且重算会改写 `prevJoints` ⇒ 影响后续解）。
///       ② `jointValid != 0`（宿主给了关节角）⇒ 所需姿态 = `(a, b, c)`（**位置序**）：
///          - 所需旋转轴位数（**最高非零角下标 + 1**）**> 机床旋转关节数** ⇒ 机床
///            表达不了 ⇒ 报错（**同 G1 判据**）；
///          - 机床**无旋转关节**（0 个）⇒ 旋转模态**不适用** ⇒ 放行；
///          - **从未发出过**旋转字 ⇒ 控制器的初始旋转位姿**不可假定**（本层既有
///            纪律："控制器的初态不可假定"）⇒ 报错（W163 的 D1：首块即钻孔）；
///          - 已发出的旋转字与所需姿态**按控制器分辨率量化后不相等** ⇒ 模态继承
///            给不出所需姿态 ⇒ 报错（W170：**不再**用未舍入的浮点逐位相等 ⇒
///            渲染后同文本的两个角不再被误拒；**量化相等** ⇔ 控制器分辨不出 ⇒
///            **零 fail-open 窗口**）。
/// @note **零告警不变**：一致时**一个字都不多写**（本块依旧**不写**旋转字）⇒ 既有
///       产出**逐字节不变**。
/// @note **不静默钳位**：不一致时**报错**而非"补写旋转字"或"改用当前位姿"（铁律）。
XnStatus CheckCycleRotary(XnEmitter* em, const XnMove* mv) {
    const int32_t nRotCap = RotaryCount(em);          // 0..3；-1 = 未知
    const int32_t nCap = (nRotCap >= 0) ? ((nRotCap > 3) ? 3 : nRotCap) : 3;
    if (mv->jointValid == 0) {
        if (IsVertical(&mv->axis) != 0) {
            return XN_OK;                             // 无旋转需求 ⇒ 平凡成立
        }
        em->fault = XN_POST_LIMIT;
        return XN_POST_UNREPRESENTABLE;               // 需要旋转而本块不写旋转字
    }
    double req[3] = {mv->a, mv->b, mv->c};
    int32_t need = 0;
    for (int32_t i = 0; i < 3; ++i) {
        if (req[i] != 0.0) {
            need = i + 1;                              // 位置序：最高非零角 ⇒ 所需轴位数
        }
    }
    if ((nRotCap >= 0) && (need > nRotCap)) {
        em->fault = XN_POST_LIMIT;                    // 机床没有那么多旋转轴
        return XN_POST_UNREPRESENTABLE;
    }
    if (nCap <= 0) {
        return XN_OK;                                 // 机床无旋转关节 ⇒ 模态不适用
    }
    if (em->rotHave == 0) {
        em->fault = XN_POST_LIMIT;                    // 从未发出旋转字 ⇒ 初态不可假定
        return XN_POST_UNREPRESENTABLE;
    }
    if (em->rotN < nCap) {
        em->fault = XN_POST_LIMIT;                    // 已发出的位姿不完整
        return XN_POST_UNREPRESENTABLE;
    }
    /* ── **G2 的"一致"判据**：按**控制器分辨率**量化后精确相等（W170）───────────
     *
     * **口径**（D-197 ⑤①）：「一致」⟺ **控制器分辨不出**（两个角渲染成**同一段
     * 文本**）⇒ 判据 = **两侧用生效 decimals 量化成整数后精确相等**。
     *
     * **为什么不能是别的**（安全论证**靠结构、不靠量级**）：
     *   - **未舍入的浮点相等**（改前）⇒ 把**渲染后同文本**的两个角判成不一致 ⇒
     *     **误拒合法程序**（假报错：控制器看得见的是同一个姿态）；
     *   - **容差** ⇒ 留出一个「控制器**看得见**差异却被放过」的**窗口**
     *     ⇒ **fail-open**（钻孔在**错误位姿**执行 ⇒ 过切/撞机）⇒ **一律禁止**；
     *   - **量化后精确相等** ⇒ 窗口 = **0** ⇒ 不存在「控制器看得见却放过」的点。
     *
     * **量化必须与写出器同源**：`xn_post_format::Quantize` 就是写出器
     * `FormatValue` 用的那一份算术（`<Post/Format.h>`）⇒ 「比较用的量化值」与
     * 「写进 NC 的文本」**在算术层面就是同一次计算** ⇒ 不可能漂移。
     * **生效 decimals 也同源**：`xn_post_format::EffectiveDecimals` 就是写出器
     * `XnNcWriter_Begin` 固化分辨率时用的那一份算式 ⇒ 与写出器**喂同一对入参**
     * （`em->opts.decimals` == 写出器收到的 `o.decimals`；`em->dialect` == 写出器
     * 收到的方言表）⇒ 两处算出的分辨率**不可能不同**。
     *
     * **四条边界**：
     *   ① **非有限**（NaN/Inf）⇒ 量化失败 ⇒ 判「不一致」⇒ **fail-closed**
     *      （与写出器的行为一致：`FormatValue` 对非有限返回失败 ⇒ 整块
     *      `XN_POST_UNREPRESENTABLE`；**不得**因此放过）；
     *   ② **负零** ⇒ 量化后**都是 0** ⇒ 判「一致」⇒ 与写出器渲染出的
     *      **同一段文本**相符（`-0.0004` 在 3 位下渲染成 `0.000`）；
     *   ③ **旋转关节数不可知**（`RotaryCount == -1`）⇒ **不据此报错**
     *      （"不可知" ≠ "不可表达"）⇒ 本判据**不新增**任何基于它的错误；
     *   ④ **生效 decimals 越界** ⇒ **在写出器 Begin 期就整次翻译早失败**
     *      （`XN_BAD_PARAM` / `XN_POST_UNREPRESENTABLE`）⇒ **本函数根本不会被
     *      调到** ⇒ **不会**产生第二个错误码（错误码次序不变）。
     */
    int32_t dec = 0;
    if (!XN_SUCCEEDED(xn_post_format::EffectiveDecimals(em->opts.decimals, em->dialect,
                                                         &dec))) {
        /* ★ 理论不可达（写出器 Begin 已用**同一个函数**校验过同一对入参）
         *   ⇒ 若真到这里 ⇒ **fail-closed**（保守方向：宁可误拒，不可放过）。 */
        em->fault = XN_POST_LIMIT;
        return XN_POST_UNREPRESENTABLE;
    }
    for (int32_t i = 0; i < nCap; ++i) {
        xn_post_format::XnPostFixed fxEm;
        xn_post_format::XnPostFixed fxReq;
        const int32_t okEm = xn_post_format::Quantize(em->rotVal[i], dec, &fxEm);
        const int32_t okReq = xn_post_format::Quantize(req[i], dec, &fxReq);
        /* 量化失败（**非有限**等）⇒ 判「不一致」⇒ fail-closed；
         * 量化成功 ⇒ **带符号**量化值**精确**相等才算一致。 */
        if ((okEm == 0) || (okReq == 0) || (fxEm.units != fxReq.units)) {
            em->fault = XN_POST_LIMIT;                // 模态继承给不出所需姿态
            return XN_POST_UNREPRESENTABLE;
        }
    }
    return XN_OK;
}

/// 产出固定循环块的字表（只填可从 IR 得到的字）。
/// @return XN_OK。
XnStatus BuildCycle(XnEmitter* em, const XnMove* mv, XnWordList* l) {
    const XnDialectTable* d = em->dialect;
    if (d->cycleDrillWords == nullptr) {
        em->fault = XN_POST_CYCLE;
        return XN_POST_UNREPRESENTABLE;
    }
    int32_t capable = 0;
    XnStatus st = XnDialect_Capable(d, XN_DIALECT_CAP_CYCLE, &capable);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (capable == 0) {
        em->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    /* ── **G2：钻削块的旋转模态继承**（W165）────────────────────────────────
     *
     * **要害**：`BuildCycle` **不调** `AddRotary` ⇒ 钻削块**本身没有旋转字** ⇒
     * 控制器**沿用上一块**的旋转位姿 ⇒ 若"所需姿态" ≠ "已发出位姿" ⇒ 机床按
     * **控制器当前**位姿钻孔 ⇒ **姿态错位 ⇒ 撞机/过切**（W163 的 F-4 / D1：首块
     * 即钻孔 ⇒ NC 里零旋转字 ⇒ 机床按控制器当前位姿钻）。
     *
     * **处置**：**报错（条件式）**，**不补写**旋转字 ⇒ ① 一致时**模态继承成立**
     * ⇒ **既有产出逐字节不变**（"有前置旋转字"的情形保持原样）；② 不一致时 ⇒
     * **不可表达** ⇒ `XN_POST_UNREPRESENTABLE`（`em->fault = XN_POST_LIMIT`）。
     *
     * **置于任何落笔之前**（本函数只往**本地**字表 `l` 追加，块尚未产出）⇒ 失败
     * 时**块数不增、文本逐字节不变**。 */
    {
        const XnStatus rst = CheckCycleRotary(em, mv);
        if (!XN_SUCCEEDED(rst)) {
            return rst;
        }
    }
    for (int32_t i = 0; sEnumRaw(d->cycleDrillWords[i].word) != XN_DIALECT_WORD_NONE ||
                        (d->cycleDrillWords[i].text != nullptr); ++i) {
        const XnDialectToken* tk = &d->cycleDrillWords[i];
        const int32_t wordRaw = sEnumRaw(tk->word);   // **按位取值**（不读枚举值）
        if (wordRaw == XN_DIALECT_WORD_NONE) {
            AddText(l, tk->text);
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_X) {
            AddNum(l, XN_DIALECT_WORD_X, mv->pt.x);   // **按位取值**已证其等于该值
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_Y) {
            AddNum(l, XN_DIALECT_WORD_Y, mv->pt.y);   // 同上
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_Z) {
            AddNum(l, XN_DIALECT_WORD_Z, mv->pt.z);   // 同上
            continue;
        }
        if (wordRaw == XN_DIALECT_WORD_F) {
            AddNum(l, XN_DIALECT_WORD_F, mv->feed);   // 同上
            continue;
        }
        // 其余字（Q 切深 / R 退刀面 / P 暂停 / L 次数）：IR 无来源 ⇒ 不可表达
        em->fault = XN_POST_CYCLE;
        return XN_POST_UNREPRESENTABLE;
    }
    em->st.inCycle = 1;
    return XN_OK;
}

/// **方言上限超限 ⇒ 告警**（`feedMax` / `rapidMax`；0.2.0 清单第 4 项）。
///
/// @param[in] d       方言表（只读）。
/// @param[in] mv      待写出的 Move（只读）。
/// @param[in] isRapid 非 0 = 快移 Move（比 `rapidMax`），否则比 `feedMax`。
/// @note **绝不钳位**：超限时**只发一条告警**，进给/快移值仍由调用方**原样写出**
///       （AGENTS.md §3.3「不自动修正」：静默钳位会让调用方以为自己的上限生效了，
///       实际却是"上限没生效"——比不设上限更危险）。
/// @note **只判有限**：`<= 0` = "不限" ⇒ **不比较**；判据写成 `!(limit > 0.0)`
///       ⇒ `NaN` 上限天然**不比较**（`NaN > 0.0` 恒假）⇒ **不会误报**；且
///       `XnDialect_Validate` 已拒非有限上限（注册路径不可达，见 `Dialect.cpp`）。
/// @note **逐 Move 一条**（与模态压缩无关）⇒ 同一输入 ⇒ 同一诊断序列（P6），
///       且**不因压缩开关漏报**：F 字被模态省略时控制器上的进给**仍是超限值**。
/// @note 消息文本为**静态存储期**（`XnDiag_Record` 的入参约定）⇒ 文本里**不**
///       内嵌数值（数值随 Move 变，静态文本无法承载 ⇒ 只陈述"超限"这一事实）。
void WarnFeedLimit(const XnDialectTable* d, const XnMove* mv, int32_t isRapid)
{
    const double limit = (isRapid != 0) ? d->rapidMax : d->feedMax;
    if (!(limit > 0.0)) {
        return;                                  // "不限"（<= 0）或非有限 ⇒ 不比较
    }
    if (!(mv->feed > limit)) {
        return;                                  // 未超限 ⇒ 不报
    }
    if (isRapid != 0) {
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "后处理：快移速度超出方言表上限 rapidMax"
                      "（用户设的上限被突破）⇒ 已发告警；**不静默钳位**"
                      "（快移速率不由 NC 表达：请下调快移倍率或改机床参数）");
    } else {
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "后处理：刀路进给超出方言表上限 feedMax"
                      "（用户设的上限被突破）⇒ 已发告警；F 字按**原值**写出"
                      "（**不静默钳位**）");
    }
}

} // namespace

// ── 翻译入口 ────────────────────────────────────────────────────────────

extern "C" XnStatus XnEmitter_Move(XnEmitter* em, const XnMove* mv,
                                    int32_t index) {
    if ((em == nullptr) || (mv == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (mv->structSize != static_cast<int32_t>(sizeof(XnMove))) {
        return XN_BAD_PARAM;
    }
    if (index < 0) {
        return XN_BAD_PARAM;
    }
    if ((em->begun == 0) || (em->ended != 0)) {
        return XN_BAD_PARAM;
    }
    /* **枚举字段的值域**（**新增覆盖**；D-109 ③ / D-98）：`XnMove` 是**公共
       结构体**、宿主**可以**构造 ⇒ 其枚举字段属**引擎外**的值 ⇒ 越界值
       **一读即 UB**（UBSan：`load of value 99, which is not a valid value for
       type 'XnMoveKind'`）⇒ "先读再判"的守卫**自身**成了缺陷。
       越界的 `kind` 原先被**静默当成 `XN_MOVE_FEED`**（= 切削段 ⇒ 过切）、
       越界的 `comp` 被**静默当成"取消补偿"**（⇒ 少补偿 ⇒ 过切）、越界的
       `arcPlane` 被**静默当成"未选平面"**（⇒ 平面不对 ⇒ 过切）⇒ 全部落在
       "漏报 ⇒ 过切"的方向（D-98）⇒ **必须报错**，不得静默按缺省值翻译。
       置于**任何落笔之前**（程序头、模态态、写出器一律未动）⇒ 失败时状态机
       **逐字节未改写**。既有守卫（`structSize` / 索引 / 生命周期）的判据与
       错误码**一字不动**（D-102 ①）。*/
    if (!sMoveEnumsInDomain(*mv)) {
        return XN_BAD_PARAM;                     // 枚举字段越界（形态非法）
    }
    /* **非有限浮点入参一律拒绝**（D-94 第三类，W95 补齐）：`mv->feed` / `mv->rpm`
     * 任一为 NaN / Inf ⇒ `XN_BAD_PARAM`。**新增覆盖**（本入口此前**无**任何浮点
     * 守卫）⇒ 错误码取 `XN_BAD_PARAM`（D-102 ①：新增覆盖的字段用 `XN_BAD_PARAM`；
     * 既有守卫的判据与错误码**一字不动**）。
     * **要害**：写出层以 `mv->feed > 0.0` 决定是否写 F 字（⑪ 步），而 **NaN 与任何值
     * 的比较恒为 false** ⇒ `NaN > 0.0` 为 false ⇒ **F 字被静默省略** ⇒ 产出**没有
     * 进给字**的运动块 ⇒ 机床沿用上一块的进给（首块则是机床自身的缺省）⇒
     * **程序与刀路不一致 ⇒ 过切**（转速同理：S 字被省略 ⇒ 主轴沿用旧转速 ⇒ 刀具
     * 过载）。**实测**（W95）：`modal = 0`（压缩关闭）时，非有限进给曾被**接受**
     * （`XN_OK`）并产出 **7 个无 F 字**的 G01 块——判定层的族内入口在
     * `enableCompress == 0` 时早退 ⇒ 那条支路**从不校验**浮点字段（该缺口已在
     * `src/Post/Modal.cpp` 的 `xn_modal_decide_with_opts` 补齐）。
     * **为什么必须在本入口也拒**：⑨ 宏事件派发（`DispatchMacro`）**先于**⑩ 模态
     * 判定 ⇒ 判定层的守卫**覆盖不到**宏/固定循环支路；且 `XnMove` 是**公共结构体**
     * 、宿主**可以**构造 ⇒ 其浮点字段属**引擎外**的值 ⇒ 与本函数既有的"枚举域外"
     * 守卫同一条纪律（**拒绝在引擎外，不静默按缺省值翻译**）。
     * 置于**任何落笔之前**（程序头、模态态、宏派发、写出器一律未动）⇒ 失败时状态机
     * **逐字节未改写**。 */
    if (!isfinite(mv->feed) || !isfinite(mv->rpm)) {
        return XN_BAD_PARAM;                     // 进给/转速非有限（形态非法）
    }
    const int32_t kindRaw = sEnumRaw(mv->kind);  // **按位取值**（不读枚举值）
    const int32_t linkRaw = sEnumRaw(mv->link);  // **按位取值**（不读枚举值）
    const int32_t compRaw = sEnumRaw(mv->comp);  // **按位取值**（不读枚举值）
    const XnDialectTable* d = em->dialect;
    /* ── **工位/换面标记的可表达性检查**（D-149）─────────────────────────────
     *
     * **位置**：**任何落笔之前**（程序头、模态态、宏派发、写出器一律未动）⇒ 失败时
     * 状态机**逐字节未改写**，且**该 Move 的块不产出**。
     * **判据**（三条，任一不满足 ⇒ `XN_POST_DIALECT_UNKNOWN` + fault = DIALECT）：
     * ① 方言置位 `XN_DIALECT_CAP_WCS_SELECT`（**不臆造 G/M 码**：没有字面量来源
     *    就不写——凭空写一个 `G54` 会改变坐标解释 ⇒ **实际过切**）；
     * ② 工位序号落在 G54 族档数内（0..5；工位序号 = **该标记在刀路中的出现
     *    序号**，0 起 ⇒ 第 k 个标记 ⇒ 第 k 档）；
     * ③ 该档确有字面量（`wcsWords[slot]` 非空、非空串）。
     * **不静默**：缺能力位 / 缺字面量 / 工位号超档 ⇒ **报错**，**不跳过**、不换
     * 缺省坐标系（跳过 ⇒ 程序落在用户没指定的坐标系里跑 ⇒ 程序与刀路不一致）。
     * **既有守卫的判据与错误码一律不动**（D-102 ①）：本块是**新增覆盖**（此前
     * 根本没有工位通道）。
     */
    if (linkRaw == XN_LINK_STATION) {
        const char* stationLit = nullptr;
        if (!XN_SUCCEEDED(StationLiteral(d, em->nStation, &stationLit))) {
            em->fault = XN_POST_DIALECT;
            return XN_POST_DIALECT_UNKNOWN;    // 不可表达 ⇒ 报错（该块不产出）
        }
    }
    /* **非有限浮点入参一律拒绝**（D-94 第三类，W103 补齐；**新增覆盖**）：`XnMove`
     * 是**公共结构体**、宿主**可以**构造 ⇒ 其浮点字段属**引擎外**的值 ⇒ 与本函数
     * 既有的"枚举域外"守卫同一条纪律（**拒绝在引擎外，不静默按缺省值翻译**）。
     * **既有守卫（rev6 / W95 的 `feed` / `rpm`）的判据与错误码一字不动**（D-102 ①）；
     * 本块是**另一条**守卫（新增覆盖的字段 ⇒ 错误码取 `XN_BAD_PARAM`）。
     *
     * **作用域按"本入口真的读它"分档**（D-94 的"不读 ⇒ 不判" ⇒ 不做过度校验、
     * 不误拒合法调用方）：
     * ① `pt`：**恒判**——它被**所有能产出运动块的 kind** 读（直线字 / 圆弧终点 /
     *    圆弧起点与半径自洽 / 固定循环字 / 块合并的中间点 / 位置推进 `em->pos`）。
     *    **要害**：非有限 `pt` 走到写出层 ⇒ `FormatValue`（`src/Post/NcWriter.cpp:270`）
     *    返回 0 ⇒ 报 `XN_POST_UNREPRESENTABLE`（**诊断误导**：那是"参数值非法"，不是
     *    "不可表达"），且该拒绝发生在**程序头已写出之后** ⇒ 失败路径**改写了调用方的
     *    状态机**。
     * ② `center`：**只在** `kind ∈ {ARC, HELIX}` 判（`BuildArc` 是它在本入口的**唯一**
     *    读点）。**要害**：非有限 `center` 让圆弧自洽判据 `fabs(r1 - r2) > tol` **恒假**
     *    （NaN 与任何值的比较恒为 false）⇒ **判据被架空** ⇒ 半径与圆心不一致的圆弧
     *    被照样写出（**漏报 ⇒ 过切**，D-98）。
     * ③ `axis`：**只在** `jointValid == 0` 判（`AddRotary` 的 IK 分支是它在本入口的
     *    **唯一**读点：`IsVertical` / `XnIk_Solve`）。**要害**：非有限 `axis` 让
     *    `IsVertical` 的 `fabs(axis->z - 1.0) <= kAxisTol` **恒假** ⇒ "非竖直"被静默
     *    采用 ⇒ 随后虽被 `XnIk_Solve` 兜住，报的却是 `XN_POST_UNREPRESENTABLE`。
     * ④ `a` / `b` / `c`：**只在** `jointValid != 0` 判（契约：`jointValid` 非 0 时
     *    A/B/C 才承载语义 ⇒ 与 `src/Motion/Toolpath.cpp` 的 `sMoveFinite` **同口径**）。
     *    **要害**：非有限关节角会被 `AddRotary` **原样写进 NC 的 A/B/C 字** ⇒ 程序里的
     *    角度是 NaN/Inf ⇒ 现场表现为莫名抖动甚至撞刀。
     * **置于任何落笔之前**（程序头、模态态、宏派发、写出器一律未动）⇒ 失败时状态机
     * **逐字节未改写**；合法路径**逐位不变**（本块只在 `isfinite` 失败时返回）。 */
    if (!isfinite(mv->pt.x) || !isfinite(mv->pt.y) || !isfinite(mv->pt.z)) {
        return XN_BAD_PARAM;                     // 刀尖位置非有限（形态非法）
    }
    if ((kindRaw == XN_MOVE_ARC) || (kindRaw == XN_MOVE_HELIX)) {
        if (!isfinite(mv->center.x) || !isfinite(mv->center.y) ||
            !isfinite(mv->center.z)) {
            return XN_BAD_PARAM;                 // 圆心非有限（形态非法；仅圆弧支路读它）
        }
    }
    if (mv->jointValid == 0) {
        if (!isfinite(mv->axis.x) || !isfinite(mv->axis.y) ||
            !isfinite(mv->axis.z)) {
            return XN_BAD_PARAM;                 // 刀轴非有限（形态非法；仅无关节角时读它）
        }
    } else {
        if (!isfinite(mv->a) || !isfinite(mv->b) || !isfinite(mv->c)) {
            return XN_BAD_PARAM;                 // 关节角非有限（形态非法；仅 jointValid 时读它）
        }
    }
    XnStatus st;

    // ① 程序头（首条 Move 触发）
    if (em->headerDone == 0) {
        st = EmitProgramHeader(em);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        em->headerDone = 1;
    }
    // ② 事件种类
    XnPostEvent ev = EventOf(mv, &em->inCut);

    // ③ 不可表达的 Move（先判：不在半截程序上继续）
    if (kindRaw == XN_MOVE_TROCHOID) {
        int32_t capable = 0;
        XnStatus cs = XnDialect_Capable(d, XN_DIALECT_CAP_TROCHOID, &capable);
        if (XN_SUCCEEDED(cs) && (capable != 0)) {
            em->fault = XN_POST_OTHER;      // 方言支持，但 IR 缺摆动参数
        } else {
            em->fault = XN_POST_DIALECT;    // 方言不支持摆线
        }
        return XN_POST_UNREPRESENTABLE;
    }
    if (kindRaw == XN_MOVE_DWELL) {
        em->fault = XN_POST_OTHER;          // IR 无停留时长字段
        return XN_POST_UNREPRESENTABLE;
    }
    /* ③' **方言上限超限 ⇒ 告警**（0.2.0 清单第 4 项，`feedMax` / `rapidMax`）。
     *  **落点**：③（不可表达）与 ④（块合并）**之间** ⇒ ① 合并掉的中间 Move
     *  **也**被检查（**不漏报**：合并后块的 F 字取自末条 Move，中间段的进给虽
     *  不出现在 NC 上，控制器上的实际进给仍可能超限）⇒ 保守方向（宁可多报）。
     *  **不钳位**：本调用**只发诊断**，**不改** `mv->feed`、**不改**字表 ⇒ F 字
     *  按**原值**写出（写出口见下方 `AddNum(l, XN_DIALECT_WORD_F, mv->feed)`）。
     *  **不改写出参**：诊断走全局通道，**不是**调用方的出参 ⇒ 状态机与 NC 产物
     *  **逐字节未改写**（超限**不是**失败路径：程序照常产出，告警另行披露）。 */
    WarnFeedLimit(d, mv, (kindRaw == XN_MOVE_RAPID) ? 1 : 0);

    // ④ 块合并：与待写出的块合并（一步前瞻）
    //
    // **工位/换面标记是硬边界**（D-149）：`XN_LINK_STATION` 的 Move **不得**并进
    // 前一条 Move 的待写块——合并会把两条 Move 写进**同一个块**，而工位切换必须
    // 落在**两条块之间**（坐标系切换行独占一行，排在两段之间）⇒ 合并即"把两个
    // 工位的刀位写成一个块"⇒ 程序与刀路不一致。
    if ((em->opts.blockJoin != 0) && (em->pendValid != 0) &&
        (kindRaw == XN_MOVE_FEED) &&
        (linkRaw != XN_LINK_SUB_BEGIN) && (linkRaw != XN_LINK_SUB_END) &&
        (linkRaw != XN_LINK_STATION) &&
        ((mv->tool == 0) || (mv->tool == em->tool))) {
        int32_t joinable = 0;
        // 模态选项用状态机持有的那一份（`em->mopts`）：`enableCompress` 已是
        // `opts.modal` 的**恒等映射**（D-62）；本路径的前提就是 `opts.blockJoin
        // != 0` ⇒ `enableBlockJoin` 必然非 0；容差取缺省（0 ⇒ 用缺省 1e-6 mm）。
        XnStatus js = XnModal_Join(&em->mopts, &em->pendMove, mv, &joinable);
        int32_t sameRot = (em->pendMove.jointValid == mv->jointValid) &&
                          (em->pendMove.a == mv->a) &&
                          (em->pendMove.b == mv->b) &&
                          (em->pendMove.c == mv->c);
        if (XN_SUCCEEDED(js) && (joinable != 0) && (sameRot != 0)) {
            // 合并不改变运动：中间点只作共线校验点，终点仍是本 Move 的终点
            PendAddNum(em, XN_DIALECT_WORD_X, mv->pt.x);
            PendAddNum(em, XN_DIALECT_WORD_Y, mv->pt.y);
            PendAddNum(em, XN_DIALECT_WORD_Z, mv->pt.z);
            em->pendMove = *mv;
            em->pendIndex = index;
            ++em->nJoined;
            st = DispatchMacro(em, mv, ev, index);
            if (!XN_SUCCEEDED(st)) {
                return st;
            }
            AdvanceMove(em, mv, XN_MOVE_FEED, em->st.plane);
            return XN_OK;
        }
    }

    // ⑤ 写出一个待写出的块
    st = FlushPending(em);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    // ⑥ 固定循环取消（循环组结束）
    if ((em->st.inCycle != 0) && (kindRaw != XN_MOVE_DRILL)) {
        st = EmitCycleCancel(em);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    // ⑦ 子程序边界
    if (linkRaw == XN_LINK_SUB_BEGIN) {
        st = EmitSubBegin(em);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    } else if (linkRaw == XN_LINK_SUB_END) {
        st = EmitSubEnd(em);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    // ⑧ 换刀
    //
    // **本块是否换刀**：判据与换刀块本身**同一条**（`mv->tool != 0` 且
    // `mv->tool != em->tool`）⇒ "这一拍换了刀"是**本块的事实**（不是"刀号看起来
    // 变了"的推测）⇒ 供 ⑩' 的"换刀 ⇒ 重发补偿字"用（**先落笔、后判定**，故此处的
    // `em->tool` 仍是**上一状态**的刀号 ⇒ 判据成立）。
    const int32_t toolChanged = ((mv->tool != 0) && (mv->tool != em->tool)) ? 1 : 0;
    if (toolChanged != 0) {
        st = EmitToolChange(em, mv->tool);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    // ⑧' **工位/换面标记 ⇒ 切换工件坐标系（G54 族）**（D-149）
    //
    // **位置**：换刀块**之后**、本 Move 的块**之前**，**独占一行**。
    // 为何在换刀之后：换刀块里是定向 / 回参考点 / 换刀字（**无坐标**）⇒ 坐标系
    // 切换行排在它后面不影响任何坐标解释；而排在它前面会让"换刀期间处于新坐标系"
    // 成为无谓的耦合。
    // 为何在本 Move 的块之前：本 Move 起属于**新工位**⇒ 新坐标系的**选择行**必须
    // 排在**该工位的第一个刀位之前**，否则这一刀会在**旧坐标系**里跑 ⇒
    // **程序与刀路不一致 ⇒ 实际过切**（D-149 的要害）。
    // **字面量取自方言表 `wcsWords[工位序号]`**（**不臆造 G/M 码**）；缺能力位 /
    // 缺字面量 / 工位号超档 ⇒ **报错**且**该块不产出**（判据见本函数入口的检查）。
    // **事件与标志**：**工位切换行有自己的标签**（W113' / D-149）：事件
    // `XN_EV_STATION`、块标志 `XN_NC_BLOCK_STATION`（**不含** `XN_NC_BLOCK_PROGRAM`
    // ——它**不是**程序头块）⇒ **下游可把"工位切换行"与"程序头基准坐标系声明行"
    // 区分**（诊断/统计口径不再混同）。`XN_NC_BLOCK_MODAL_FULL` 保留：工位切换是
    // **硬边界**（该行之后模态态的坐标系解释变了）⇒ 仍标为全量输出块。
    // **既有守卫的判据与错误码一字不动**（D-102 ①）；本波**只换标签**，不改行为。
    if (linkRaw == XN_LINK_STATION) {
        const char* lit = nullptr;
        st = StationLiteral(d, em->nStation, &lit);
        if (!XN_SUCCEEDED(st)) {
            em->fault = XN_POST_DIALECT;
            return st;                           // 不可表达 ⇒ 报错（该块不产出）
        }
        st = EmitText(em, lit, XN_EV_STATION,
                      XN_NC_BLOCK_STATION | XN_NC_BLOCK_MODAL_FULL, index);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        ++em->nStation;                          // 工位序号 = 标记的出现序号（0 起）
    }
    // ⑨ 宏事件派发
    st = DispatchMacro(em, mv, ev, index);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }

    // ⑩ 模态判定
    XnModalEvent mev;
    memset(&mev, 0, sizeof(mev));
    mev.structSize = static_cast<int32_t>(sizeof(XnModalEvent));
    mev.event = ev;
    mev.kind = mv->kind;
    mev.plane = em->st.plane;
    mev.comp = mv->comp;
    // **有效刀号**（W160 / D-191 ⑦ 的 D-a）：与补偿号 `D` 的取值**同源**
    // （`EffectiveTool`）⇒ 模态事件里的刀号与写进 NC 的 `D` 号**永远一致**。
    mev.tool = EffectiveTool(em, mv);
    mev.arcFull = mv->arcFull;
    mev.feed = (kindRaw != XN_MOVE_RAPID) ? mv->feed : em->st.feed;
    mev.rpm = (kindRaw != XN_MOVE_RAPID) ? mv->rpm : em->st.rpm;
    mev.reserved0 = 0;
    XnModalDecision dec;
    st = Decide(em, &mev, &dec);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (em->firstMotion != 0) {
        // 控制器的初态不可假定 ⇒ 首个运动块必为全量输出
        dec.full = 1;
        dec.needMotion = 1;
        dec.needPlane = 1;
        dec.needFeed = 1;
        dec.needComp = 1;
        dec.needSpindle = 1;
        em->firstMotion = 0;
    }
    if (em->subFirstMotion != 0) {
        // 子程序内的首个运动块：子程序可能被多处调用，调用点的模态态**不可假定**
        // ⇒ 必为全量输出（"主程序的状态不泄漏到子程序"，D-62 的模态组栈隔离）
        dec.full = 1;
        dec.needMotion = 1;
        dec.needPlane = 1;
        dec.needFeed = 1;
        dec.needComp = 1;
        dec.needSpindle = 1;
        em->subFirstMotion = 0;
    }
    // ⑩' **换刀 ⇒ 重发补偿字**（W160 / D-191 ⑦ 的 D-b）
    //
    // **要害**：补偿寄存器在控制器上是**活的**——换了刀，补号必须跟着换。换刀后
    // 若不重发，控制器仍拿着**旧刀**（程序首拍则是**无刀补**）的补偿号 ⇒ 轨迹是
    // **已偏置**的轨迹，而控制器按**别的刀**（或**不偏置**）去算 ⇒ **程序与刀路
    // 不一致 ⇒ 实际过切**（`00 篇` §3.3「不自动修正」的反面）。
    //
    // **判据（两条同时成立才重发）**：① **确实换了刀**（`toolChanged` = 本块触发了
    // 换刀块 ⇒ 是**事实**，不是推测）；② **本 Move 有补偿**（`compRaw != XN_COMP_OFF`）
    // ⇒ **补偿未开启时不重发** ⇒ `comp = OFF` 的路径**逐字节不变**（既有 demo 与
    // 既有测试零回归）。
    //
    // **为什么落在本层而不是判定层**（`Modal.cpp` 的 `XnModal_Decide`）：① 公共头
    // `Post/Modal.h` 的判定规则明写"逐项比较 `st` 与 `mev`，**值不同**者其 `need*`
    // 置 1"，而**刀号不是 `need*` 的一项**（`XnModalDecision` 无 `needTool` 字段；
    // 加字段 = **ABI 变化**，公共头已冻结）；② 本层已有**同形先例**：`em->firstMotion`
    // 与 `em->subFirstMotion` 同样在判定**之后**就地置 `need* = 1`（见上两段）⇒
    // 判定层仍是**纯函数**，本层仍是**状态机**（"判据说省、状态机说写"不打架）。
    //
    // **只增写模态字**（`G41`/`G42` + `D`）：**不改坐标、不改路径**（不自动修正运动）。
    if ((toolChanged != 0) && (compRaw != XN_COMP_OFF)) {
        dec.needComp = 1;
        dec.reason = XN_MODAL_REASON_COMP;
    }
    if (dec.full != 0) {
        ++em->nFullBlocks;
    }

    // ⑪ 字表
    XnWordList l;
    memset(&l, 0, sizeof(l));
    int32_t isCut = (kindRaw != XN_MOVE_RAPID) ? 1 : 0;
    XnMoveKind motion = em->st.motion;
    XnArcPlane plane = em->st.plane;
    if ((kindRaw == XN_MOVE_ARC) || (kindRaw == XN_MOVE_HELIX)) {
        motion = XN_MOVE_ARC;
        plane = mv->arcPlane;
        st = BuildArc(em, mv, &l, &dec);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    } else if (kindRaw == XN_MOVE_DRILL) {
        st = BuildCycle(em, mv, &l);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    } else if (kindRaw == XN_MOVE_ARC_MORPH) {
        st = AddRotary(em, &l, mv);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    } else {
        motion = (kindRaw == XN_MOVE_RAPID) ? XN_MOVE_RAPID : XN_MOVE_FEED;
        if (dec.needPlane != 0) {
            const char* p = PlaneLiteral(d, em->st.plane);
            if (p[0] != '\0') {
                AddText(&l, p);
            }
        }
        if (dec.needMotion != 0) {
            const char* m = MotionLiteral(d, mv->kind, XN_ARC_CCW);
            if (m[0] != '\0') {
                AddText(&l, m);
            }
        }
        if (dec.needComp != 0) {
            const char* c = CompLiteral(d, mv->comp);
            if (c[0] != '\0') {
                AddText(&l, c);
                if (compRaw != XN_COMP_OFF) {
                    // **补偿号 = 该 Move 的有效刀号**（W160 / D-191 ⑦ 的 D-a）：
                    // 原先取 `em->tool`（**上一状态**）⇒ 程序首拍恒为 `D0`、换刀那一拍
                    // 仍是**旧刀号** ⇒ 控制器的补偿寄存器与**实际在刀**不符。
                    AddNum(&l, XN_DIALECT_WORD_D,
                           static_cast<double>(EffectiveTool(em, mv)));
                }
            }
        }
        AddNum(&l, XN_DIALECT_WORD_X, mv->pt.x);
        AddNum(&l, XN_DIALECT_WORD_Y, mv->pt.y);
        AddNum(&l, XN_DIALECT_WORD_Z, mv->pt.z);
        st = AddRotary(em, &l, mv);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        if ((dec.needFeed != 0) && (mv->feed > 0.0)) {
            AddNum(&l, XN_DIALECT_WORD_F, mv->feed);
        }
        if ((dec.needSpindle != 0) && (mv->rpm > 0.0)) {
            AddNum(&l, XN_DIALECT_WORD_S, mv->rpm);
        }
    }

    // ⑫ 产出块
    uint32_t flags = 0;
    if (dec.full != 0) {
        flags |= XN_NC_BLOCK_MODAL_FULL;
    }
    if ((kindRaw == XN_MOVE_ARC) || (kindRaw == XN_MOVE_HELIX)) {
        flags |= XN_NC_BLOCK_ARC;
        ++em->nArcs;
    }
    if (kindRaw == XN_MOVE_DRILL) {
        flags |= XN_NC_BLOCK_CYCLE;
        ++em->nCycles;
    }
    if ((em->opts.blockJoin != 0) && (kindRaw == XN_MOVE_FEED) &&
        (l.n <= (kMaxWords - 3))) {
        em->pendValid = 1;
        em->pendMove = *mv;
        memcpy(em->pendWords, l.words, sizeof(em->pendWords));
        em->pendN = l.n;
        em->pendEvent = ev;
        em->pendFlags = flags;
        em->pendIndex = index;
    } else {
        st = EmitBlock(em, &l, ev, flags, index, nullptr, 0);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    CountSaved(em, &dec, isCut);
    AdvanceMove(em, mv, motion, plane);
    return XN_OK;
}

extern "C" XnStatus XnEmitter_End(XnEmitter* em, XnEmitterStats* stats,
                                  XnNcText* text) {
    if ((em == nullptr) || (text == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (text->structSize != static_cast<int32_t>(sizeof(XnNcText))) {
        return XN_BAD_PARAM;
    }
    if ((stats != nullptr) &&
        (stats->structSize != static_cast<int32_t>(sizeof(XnEmitterStats)))) {
        return XN_BAD_PARAM;
    }
    if ((em->begun == 0) || (em->ended != 0)) {
        return XN_BAD_PARAM;
    }
    XnStatus st = FlushPending(em);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    // 程序尾事件（宏缺席不影响正确性）
    // **空刀路不产出"只有头尾"的程序**（`Emitter.h` 的 @note）：没有走过任何 Move
    // ⇒ 不产出程序尾。
    if (em->headerDone != 0) {
        XnMove dummy;
        memset(&dummy, 0, sizeof(dummy));
        dummy.structSize = static_cast<int32_t>(sizeof(XnMove));
        dummy.kind = XN_MOVE_RAPID;
        st = DispatchMacro(em, &dummy, XN_EV_PROGRAM_END, -1);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        st = EmitProgramFooter(em);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    XnNcText t;
    memset(&t, 0, sizeof(t));
    t.structSize = static_cast<int32_t>(sizeof(XnNcText));
    st = XnNcWriter_Finish(em->writer, &t);
    if (!XN_SUCCEEDED(st)) {
        em->fault = XN_POST_OTHER;
        return st;
    }
    if (stats != nullptr) {
        stats->nBlocks = em->nBlocks;
        stats->nLines = t.nLines;
        stats->nModalSaved = em->nModalSaved;
        stats->nFullBlocks = em->nFullBlocks;
        stats->nJoined = em->nJoined;
        stats->nArcs = em->nArcs;
        stats->nCycles = em->nCycles;
    }
    *text = t;
    em->ended = 1;
    return XN_OK;
}

extern "C" XnStatus XnEmitter_BlockInfo(const XnEmitter* em, XnNcBlockInfo* out,
                                        int32_t cap, int32_t* nOut) {
    if (em == nullptr) {
        return XN_BAD_PARAM;
    }
    /* **只读出，不改产出**（W138 / D-158 ②）：摘要口径**转交**写出器层
     * （`XnNcWriter_BlockInfo`）⇒ **不另写一套摘要逻辑** ⇒ 事件 / 标志 / 输出
     * 字数 / 两段式失败契约**逐字同一**。本层**不改写**任何块的 `event` / `flags`，
     * 也**不影响** NC 文本（有/无本次调用 ⇒ 文本**逐字节相同**）。 */
    return XnNcWriter_BlockInfo(em->writer, out, cap, nOut);
}

extern "C" XnStatus XnEmitter_Fault(const XnEmitter* em, XnPostFault* out) {
    if ((em == nullptr) || (out == nullptr)) {
        return XN_BAD_PARAM;
    }
    *out = em->fault;
    return XN_OK;
}

