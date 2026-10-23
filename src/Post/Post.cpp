/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Post.cpp
 *  模块:   post（L10 后处理） / post（后处理门面）
 *  职责:   方言登记、刀路 IR → NC 的门面编排、WCS 变换与结果交付
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **门面只做"翻译与编排"，不含 NC 语义**（`Post.h`）：把公开选项翻译成内部
 *      选项、取出方言表、把 IR 逐条喂给状态机、最后把文本与统计交回调用方。
 *      命令字面量、坐标格式、模态判据分别在方言表 / 写出器 / 模态判据层，本层
 *      **不出现任何 G/M 码字面量**。
 *
 *      **WCS / 工位 / 预旋转角通道是安全性必需，不是锦上添花**（`Post.h` rev2）：
 *      五轴的 `XN_IK_SWAPPED` 会让**工件坐标系**发生变化（C 轴转 90° 后 XY 平面
 *      在机床系里换了向）。若后处理不知道这个预旋转角，就会在错误的平面上解释 XY
 *      刀位 ⇒ **程序与刀路不一致** ⇒ 实际过切。故本层把工件系到机床系的复合变换
 *      显式做出来：
 *
 *          p_machine = T_part · T_wcs · p_work
 *          T_wcs(p) = R_z(preRotDeg) · p + wcsShift
 *
 *      变换的**次序与符号**依 `Machine.h` 的 `XnWcs`（`shift` + `rotary`）与
 *      `IK/PostXf.cpp` 的复合次序（`T_part · T_wcs · p_work`）取定：`preRotDeg`
 *      是**工件系相对机床系绕 Z 的旋转角**（右手系，逆时针为正），故工件系点
 *      映射到机床系时**同向旋转 `preRotDeg`** 再平移 `wcsShift`。刀轴（方向量）
 *      只旋转、不平移。圆心与圆弧偏移随点同变 ⇒ 圆弧在机床系里仍是同一圆。
 *
 *      **机床句柄的权威性**（D-12 裁定，`Post.h` 的 @note）：`opts->machine` 为准；
 *      它为 0 时以 `mach` 形参为准；两者都非 0 且不相等 ⇒ `XN_BAD_PARAM`
 *      （静默取其一会掩盖"机床配错了"这种真实错误）。
 *
 *      **核心零第三方依赖**（ADR-7）：本层**不引入 Lua 或任何第三方库**。宏扩展
 *      （`Macro.h`）是后续组的可选链 Lua 能力，本层只做内核。`XnPost_LoadMacro`
 *      因此恒返回 `XN_POST_DIALECT_UNKNOWN`（**优雅降级**，非致命）——这是冻结头
 *      明文写定的行为，不是临时桩。
 *
 *      **非有限浮点入参一律 `XN_BAD_PARAM`**（D-94 第三类浮点入参）：入参是
 *      **结构体指针** ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举**必然漏掉**
 *      这一类。`NaN` 与任何值的比较**恒为 false** ⇒ 穿过 `> tol` / `>=` 类判据
 *      ⇒ **判据静默失效**；`+Inf` 则穿得过 `!(x > 0.0)` 类判据。
 *      ⇒ `XnPostOpts` 的**全部 double**（`preRotDeg` + `wcsShift[3]`）
 *      **逐字段** `isfinite`。**要害**：`preRotDeg` 进 `cos` / `sin` ⇒ 非有限 ⇒
 *      **每个坐标分量都变 NaN** ⇒ NC 程序里出现 `nan` 坐标 ⇒ 机床执行垃圾程序。
 *      **分工（D-102 ①）**：本批**新增覆盖**（此前无守卫）⇒ 非有限 ⇒
 *      `XN_BAD_PARAM`（形态非法）；**既有守卫**（机床句柄权威性、方言可解析性、
 *      `wcsIndex` 可表达性）**判据与错误码一律不动**。
 *      ⚠️ **第三类浮点入参门禁的清单不覆盖"数组承载"的浮点**（门禁不递归数组）：
 *      `XnPostOpts.wcsShift[3]` 本文件**已逐字段校验**，但键不在清单里 ⇒
 *      **无法登记**（见审计台账）。
 *
 *      **工件坐标系偏置的"二选一"守卫**（rev8，W113' / D-157）：门面把
 *      `opts->wcsShift` **平移进写进 NC 的坐标**（`TransformPos`），而同一份程序
 *      **还写着 `G54`** ⇒ 控制器按 `G54` **再偏一次** ⇒ **偏两遍 ⇒ 实际过切**
 *      （成立条件：控制器侧 G54 偏置非零；W121 取证坐实，证据
 *      `build/wave/w121_repro.md` + `w121_nc.txt`）。机床侧的 `XnWcs.shift`
 *      **不进 NC**（W121 的 7 组对照**逐字节相同**）⇒ 偏置值**由机床上的人工设定
 *      提供**。**裁决**：两者是**同一个语义量**（工件坐标系偏置）⇒ **谁提供都行，
 *      但不能两个都提供** ⇒ 门面上加一条"二选一"守卫，**只报错、绝不修正**（不裁剪、
 *      不投影、不静默钳位）：门面的 `wcsShift` **逐分量非零** **且** 机床侧
 *      `XnWcs.shift` **逐分量非零** ⇒ `XN_BAD_PARAM`（置于**任何落笔之前** ⇒ 失败时
 *      `res` **逐字节未改写**）。**机床侧偏置的读法**：`XnMachine_Ask`（**既有的
 *      公共读取入口**，`Machine.h:218`）⇒ `XnMachine.wcs.shift[3]`（`XnMachine` 是
 *      **公开结构体** ⇒ 直接读字段，**不**自造访问器）。**无机床** ⇒ 不构成冲突
 *      ⇒ 放行；`wcsShift` 为零 **或** 机床侧偏置为零 ⇒ **行为完全不变**。
 *      **rev8 当时不判**机床侧 `rotary` / `frame` 对 NC 的影响（W121 的残余风险 1：
 *      **证据仅为代码级推断**，未实测）⇒ **登记待裁**，不顺手加判据。
 *
 *      **工件坐标系旋转角的"二选一"守卫**（rev9，W135）：门面的 `opts->preRotDeg`
 *      （**α**）与机床侧的 `XnWcs.rotary`（**β**）**是同一个物理量**——"工件系相对
 *      机床系绕 Z 的旋转角"（契约原文：`Post.h`「工件系绕 Z 旋转」、本文件「工件系
 *      相对机床系绕 Z 的旋转角」、`Machine.h`「工件坐标系旋转角」；`09 篇` 明文
 *      「`XnWcs` **必须携带旋转**（`XnWcs.rotary`）」）。W129 / W133 两组实测坐实：
 *      **两路同链同级、角可加**（IK 目标 = `R_z(α+β) · p_work`，12 组
 *      `|Δp| ≤ 2.1e-15`）、**A/B 只依赖 `α+β`**（⇒ 两路在关节角上**完全可互换**）、
 *      且**门面的 α 单独使用就改变 A/B**（⇒ α **不是**"只改坐标"的通道 ⇒ "两级
 *      分离"被**证伪**）⇒ **同时非零 ⇒ 旋转被算成 `α+β` ⇒ 重复旋转** ⇒ 程序与刀路
 *      不一致 ⇒ **实际过切**。⇒ **谁提供都行，但不能两个都提供** ⇒ 门面的
 *      `opts->preRotDeg != 0.0` **且** 机床侧 `XnMachine.wcs.rotary != 0.0` ⇒
 *      `XN_BAD_PARAM`（与 `wcsShift` 守卫**同码**；**只报错、绝不修正**）。
 *      **只看 `wcs.rotary`**——**不计入** `wcs.shift[3]`（已实测**不进 NC**）、
 *      **不计入** `wcs.frame.origin`（同）、**更不计入 `wcs.frame` 的姿态**（**3 自由度
 *      独立量**、属 `T_wcs` 的**另一个节点** ⇒ 计入会**误伤合法的倾斜装夹**）。
 *      **读法**：`XnMachine_Ask`（**既有的公共读取入口**，`Machine.h`）⇒
 *      `XnMachine.wcs.rotary`（`XnMachine` 是**公开结构体** ⇒ 直接读字段）。
 *      **残余（如实登记，不在本波"顺手修掉"）**：⑴ `wcs.frame.z` 不平行于 +Z 时
 *      （实测 T 组：两路旋转轴**不同**）"重复"退化为**两轴复合**，合法性转由**宿主
 *      意图**决定 ⇒ 引擎**无法判定** ⇒ **保守报错**；⑵ **`jointValid=1` 路径独立
 *      不自洽**（门面的 α 改**坐标但不改 A/B**，机床侧 β **静默无效**）⇒ 门面**无法**
 *      按逐刀 `jointValid` 分流 ⇒ **独立缺口**，登记待裁；⑶ **哪一路承载装夹角取决于
 *      控制器侧的 G54 约定** ⇒ **本仓库无权威文本** ⇒ **不能由 XN 单方裁定**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① **工位号（`opts->station`）无处输出**（**WCS 侧已解决**，rev3）：工位
 *         选择（多工位/多装夹）的**命令字与语义未定义**——各家差异极大（有的用
 *         M 字、有的用自定义宏、有的根本不支持）⇒ 本层**不猜**、不臆造 G/M 码
 *         字面量（`NcWriter.h` 明令），该通道**只被记入本层诊断**（见下方
 *         "待裁"），**仍只写不读**。登记待裁（建议在方言表增补 `stationWords`
 *         一类字段，或由工位号走机床侧工装配置）。
 *         **rev2 的 `wcsIndex` 已于 rev3 兑现**：① 校验可表达性（超限 ⇒
 *         `XN_BAD_PARAM`，不裁剪、不投影）；② **真写进 NC 程序**（安全行之后、
 *         首个运动块之前独占一行，字面量取自方言表 `wcsWords`——D-89 ④），
 *         此前"只校验却写不出去"⇒ 程序落在机床默认坐标系里跑 ⇒ **程序与刀路
 *         不一致 ⇒ 实际过切**的缺口**已闭合**；③ 不可表达（方言不支持该档
 *         WCS / 号不属于 G54 族）⇒ **报错，不静默省略**。
 *      ② `opts->safetyLine`（int32）与方言表的 `safetyLine`（字符串）**类型不同、
 *         语义无法直接对应**。本层取"是否输出安全行"的开关义：安全行文本恒取
 *         方言表给定的字符串，本层不臆造安全行内容。登记待裁。
 *      ③ `opts->modal` 的缺省值：门面选项的 0 表示"不压缩"，而内部选项的缺省是
 *         1（压缩开）。本层**原样透传**（0 = 关），不替用户假定。登记待裁。
 *         （rev2：透传关系即 D-62 的**恒等映射** `modal ⇒ enableCompress` ⇒
 *         行为零变化，字段由"只写不读"变为真被消费。）
 *      ④ **多工位下 `opts->wcsIndex` 的取值域被收窄**（W110，负责人裁定）：多工位
 *         时工位 k ⇒ 第 k 档 ⇒ **工位 0 恒为 G54** ⇒ `wcsIndex` **必须解析为
 *         slot 0**（∈ {1, 54}）；`<= 0`（"用机床默认"）或解析到 slot ≥ 1 ⇒
 *         **`XN_BAD_PARAM`**（语义冲突 ⇒ 两种解释都不可表达 ⇒ 报错让调用方自己
 *         改；**不裁剪、不投影、不静默忽略**，**绝不自动修正运动**）。
 *         **现象**：公共头 `Post.h` 的 `wcsIndex` @note 写的是"**`<= 0`** = 用机床
 *         默认（不输出选择命令）"，未提多工位下的收窄。
 *         **依据**：D-149（换面标记贯通）+ 本波负责人口头裁定；公共头 **ABI 冻结**。
 *         **处置**：实现按裁定执行（单工位下 `wcsIndex` 行为**一字不变**），此处
 *         **如实登记**头注缺口。
 *         **待裁**：公共头解冻时，`Post.h` 的 `wcsIndex` @note 补一句"多工位时
 *         必须为 1 或 54"。
 *      ⑤ **方言表的"运行期收窄"约定在多工位下被扩展**（W110）：`Dialect.h` 的
 *         @note 写的是"只保留**本次选中的那一个**槽位"；多工位下本层保留
 *         **0..nStation-1 共 n 档**（写出器按工位序号逐档取字面量）。
 *         **现象**：头注与实现的副本形状不一致。
 *         **依据**：D-149 的工位序号语义（工位 k ⇒ 第 k 档）+ W110 裁定。
 *         **处置**：实现按裁定执行（单工位下副本形状**一字不变**），此处**如实
 *         登记**。
 *         **待裁**：公共头解冻时，`Dialect.h` 的收窄 @note 补"多工位保留 0..n-1"。
 *      ⑥ **IR 写入门曾不放行工位标记**（W110 实测确认，**他组文件**）：
 *         `XnToolpath_Push` 的 `link` 值域清单（`src/Motion/Toolpath.cpp`）原未收录
 *         `XN_LINK_STATION` ⇒ 带标记的 Move **进不了 IR** ⇒ 门面路径**不可达**。
 *         **现象**：Motion 层产出的刀路不含工位标记 ⇒ 换面标记**端到端**断链。
 *         **依据**：`src/Motion/Toolpath.cpp` 的 `sMoveEnumsInDomain`（`link` 的
 *         `switch` 原只有 5 个 `case`）+ `tests/Unit/TestPost.cpp` 的 ⑪ 段说明。
 *         **处置**：本波**只登记、不改他组文件**。
 *         **实测（2026-10-21）**：**W108 已放行**该门（`Toolpath.cpp:341` 追加
 *         `case XN_LINK_STATION:`）⇒ 实测 `XnToolpath_Push` 直接收下带标记的 Move
 *         （status = 0）⇒ 门面多工位路径**端到端可达**（证据：
 *         `build/wave/w110_direct.txt`）⇒ 本缺口**已闭合**。
 *         **待裁**：公共头解冻时，`XnToolpath.h` 的 `link` 取值域说明补
 *         `XN_LINK_STATION`（**头注**与实现对齐，零 ABI 变化）。
 *
 *      **偏置非零时的"坐标系声明"告警**（rev11，W183）：门面把 `opts->wcsShift`
 *      **平移进写进 NC 的坐标**（`TransformPos`），而**程序里不含偏置数值**（全仓
 *      无偏置写入命令；方言表亦无 per-slot 偏置字段）⇒ **偏置数值由控制器侧承担**
 *      （**设计如此**，非缺陷）⇒ 但**程序是否声明工件坐标系**由 `wcsIndex` 决定
 *      ⇒ 这与"控制器侧那一档的偏置是不是零"**耦合**：
 *        * **① 程序**又声明**了工件坐标系**（`wcsIndex > 0`）⇒ 控制器侧**该档位**的
 *          偏置若非零 ⇒ 偏置**被算两遍**（一次在坐标里、一次在控制器里）⇒ **实际
 *          过切**；而 XN **看不见**控制器侧的档位偏置（**单档模型** ⇒ 无 per-slot
 *          概念）⇒ **检测不到**。
 *        * **② 程序**未声明**工件坐标系**（`wcsIndex <= 0`）⇒ 程序的坐标系**由机床
 *          当前激活状态决定** ⇒ 程序与刀路是否一致**取决于机床当前设置**。
 *      ⇒ **处置**：**各发一条 WARN 诊断**（**检出 ≠ 失败** ⇒ 返回码仍 `XN_OK`；
 *      **零 ABI**、**零产出变化**、**零误拒**：**不新增错误码**、**不改出参**、
 *      **不自动修正运动**——偏置非零**不是**引擎能替宿主裁定的事：宿主既选了档位
 *      又给了偏置 ⇒ **责任在宿主**；本仓**无权威控制器文本** ⇒ **不能由 XN 单方
 *      裁定**）。
 *
 *      **用户宏脚本的真实加载路径（rev2）**：`opts->macroPath` 由本层**真消费**
 *      ——在 Arena 里建宏管理器 → `XnMacro_Load`（含脚本字节上限实测）→ 成功则
 *      `XnEmitter_SetMacro` 挂接（状态机逐事件派发 ⇒ 宏真的生效）→ 核心构建无
 *      脚本运行时则**优雅降级为忽略**（发诊断）→ 脚本写错（超上限/编译错）则
 *      **不降级**、如实报错 `XN_POST_MACRO_ERROR`。`XnPost_LoadMacro`（无 Arena
 *      入参 ⇒ 无法建宏管理器）仍为核心构建的降级入口：它**恒**返回
 *      `XN_POST_DIALECT_UNKNOWN`。
 *==============================================================================
 *  依赖:   core/diag、core/handle、core/mem、core/status、math/pos、machine/machine、
 *           motion/toolpath、post/post、post/dialect、post/emitter、post/macro、
 *           post/ncwriter
 *  导出:   XnPost_Run、XnPost_RunWithBlockInfo、XnPost_WcsReconcile、
 *          XnPost_RegisterDialect、XnPost_LoadMacro
 *  不变量: 输出块数 >= Move 数；模态压缩后程序与未压缩程序语义等价；所有已声明
 *          方言均须产出可被目标控制器解析的代码；失败路径除 `res->fault`（失败
 *          分类的指定通道）外不改写调用方出参；`macroPath` 非空 ⇒ 必经过
 *          `XnMacro_Load`（脚本字节上限被实测，坏脚本 ⇒ 失败而非降级）
 *  线程:   ctx-confined
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev12 **W300 单①：伴随逐档 WCS 对账表**（D-261 ③① 的「丙」案
 *                    ＋ 裁决⑤）——**追加** `XnPost_WcsReconcile`（只读、零行为变更）：
 *                    逐档列出 XN **实际写出**的档位字面量 ＋ **该刀位属第几工位** ＋
 *                    **XN 自己知道的偏置** ⇒ 宿主与控制器侧配置**逐档核对** ⇒ 把
 *                    「宿主配错」从**不可见**变成**可对账**。**结构性根因**（本仓代码
 *                    的事实）：`wcsShift`（程序级）与 `wcs.shift`（机器级）**都是单
 *                    值**，而 `TransformPos` 把**同一个** `wcsShift` **无条件加到每
 *                    一条 Move 上**（**不按工位分流**）⇒ **多工位下不存在「每档应有
 *                    的偏置」这个量** ⇒ **至多一个工位能对上**。**实现**：把**收窄段**
 *                    与**工位计数**从 `RunPostCore` **原样抽出**成
 *                    `NarrowWcsTable` / `CountStationMarkers`（**判据与错误码一字未
 *                    动** ⇒ 既有产出**逐字节不变**）⇒ 写出路径与对账表入口**共用同一
 *                    份代码** ⇒ **对账表里的字面量与 NC 里写出的字面量逐字一致**
 *                    （**构造性保证**）。**判定值域刻意没有「一致／已校验通过」**
 *                    （`C_k` 恒不可知 ⇒ 给了「一致」值就是**假凭证**）⇒ 值 0 的措辞
 *                    是「仍须宿主逐档核对」⇒ **值域内无任何一项能被读成「已验证」**。
 *      2026-10-21  rev11 **偏置非零 ⇒ 一条 WARN 诊断**（W183，D-203 的门面侧）——
 *                    门面把 `opts->wcsShift` **烘进 NC 坐标**，而**程序里不含偏置
 *                    数值**（**设计如此** ⇒ 偏置由控制器侧承担）⇒ 但**程序是否声明
 *                    工件坐标系**由 `wcsIndex` 决定 ⇒ 与"控制器侧那一档的偏置是不是
 *                    零"**耦合**：① `wcsIndex > 0` ⇒ 程序**又声明**坐标系 ⇒ 控制器
 *                    侧**该档位**偏置若非零 ⇒ **偏两遍 ⇒ 实际过切**（XN **检测不
 *                    到**）；② `wcsIndex <= 0` ⇒ 程序**未声明**坐标系 ⇒ 坐标系**由
 *                    机床当前激活状态决定**。⇒ **各发一条 WARN**（**检出 ≠ 失败**
 *                    ⇒ 返回码仍 `XN_OK`；**零 ABI**、**零产出变化**、**零误拒**：
 *                    **不新增错误码**、**不改出参**、**不自动修正运动**）。**落点**：
 *                    门面 `RunPostCore`（**两个公开入口共用** ⇒ **每次运行恰好一
 *                    条**）；**置于坐标系解析之后、任何落笔之前** ⇒ 不可表达的号
 *                    **早已**报错返回 ⇒ **失败路径不发**。**判据**：门面的
 *                    `wcsShift` **逐分量非零**（复用 `sShiftNonZero`，与既有「二选
 *                    一」守卫**同口径**）⇒ 再按解析后的 `wcsSlot` 分流（`>= 0` ⇒
 *                    ①；`< 0` ⇒ ②）⇒ **偏置为零 ⇒ 恒 0 条**、**偏置非零 ⇒ 恰好
 *                    1 条**。
 *      2026-10-21  rev10 **门面层的逐块元数据可观测面**（W138 / D-158 ②）——
 *                    **追加** `XnPost_RunWithBlockInfo`：**同一份产出**（既有
 *                    `XnPost_Run` **一个字节未改**）+ **逐块元数据**（事件 / 标志 /
 *                    输出字数）⇒ **经门面产出的程序**的逐块元数据**可被调用方取到**
 *                    （此前写出器消费后即丢弃 ⇒ 门面层**拿不到** ⇒ D-158 ② 的
 *                    后半段未闭合）。**实现**：把 `XnPost_Run` 的函数体**原样搬进**
 *                    内部核心 `RunPostCore`（**判据、变换、收窄、收尾逐字未改**
 *                    ⇒ 既有产出**逐字节不变**），两个公开入口都调它 ⇒ **不复制第二套
 *                    流水线**；摘要的提取**置于 `*res` 的提交之前** ⇒ 容量不足 ⇒
 *                    `XN_OVERFLOW` + **写出需求数**，而 `*res` **逐字节未改写**
 *                    （失败路径不改写调用方出参）。摘要口径**转交**
 *                    `XnEmitter_BlockInfo` → `XnNcWriter_BlockInfo`
 *                    ⇒ **不另写一套摘要逻辑**。**既有结构体一个字节未改**
 *                    （`XnPostResult` **不加字段**）；**零新枚举值**。
 *      2026-10-20  rev6  W83：清掉"读枚举判越界"这一类 UB 的**残余读点**（D-109 ③）
 *                    ——门面把 IR 的 Move 拷成局部副本 `t` 后，原先 `t.kind` 是
 *                    **直读枚举**（`t.kind == XN_MOVE_ARC`）⇒ 越界值**一读即 UB**
 *                    ⇒ 改 `sEnumRaw(t.kind)` **按位取值** + **按整数值**判 ⇒
 *                    **判据集合一字不动**（D-102 ①：仍是"ARC / HELIX 才变换圆心"），
 *                    合法值路径**逐位不变**。
 *      2026-10-20  rev5  W66：清掉"读枚举判越界"这一类 UB（D-109 ③）——先**按位**取整数值再判范围（`memcpy` 只拷对象表示、不做枚举转换 ⇒ 越界
 *                    值不触发 UB）；判据与错误码**一律不动**（D-102 ①）。
 *      2026-10-20  rev1  初版（W23a 实现组：门面编排 + WCS 变换 + 方言登记）
 *      2026-10-20  rev2  **`macroPath` / `wcsIndex` 兑现**（D-61 死选项组 W43）：
 *                    `macroPath` 真被消费（建宏管理器 → `XnMacro_Load` → 挂接
 *                    `XnEmitter_SetMacro` ⇒ 宏生效；无脚本运行时 ⇒ 优雅降级并记
 *                    诊断；脚本写错 ⇒ 报错不降级）；`wcsIndex` 真被消费（可表达
 *                    性校验 + 审计诊断；"写出选择命令"缺方言字段 ⇒ 如实待裁，
 *                    不臆造 G/M 码字面量）。
 *      2026-10-21  rev8  **工件坐标系偏置的"二选一"守卫**（W113' / D-157）——门面的
 *                    `opts->wcsShift` **逐分量非零** **且** 机床侧 `XnWcs.shift`
 *                    **逐分量非零** ⇒ `XN_BAD_PARAM`（**只报错、绝不修正**：不裁剪、
 *                    不投影、不静默钳位）。**为什么**：门面把 `wcsShift` 平移进 NC 的
 *                    坐标，而程序**还写着 `G54`** ⇒ 控制器再偏一次 ⇒ **偏两遍 ⇒
 *                    实际过切**（W121 取证坐实）。**机床侧偏置的读法**：既有公共入口
 *                    `XnMachine_Ask`（`Machine.h:218`）⇒ `XnMachine.wcs.shift[3]`。
 *                    **置于任何落笔之前** ⇒ 失败时 `res` 逐字节未改写；**既有路径
 *                    逐字节不变**（`wcsShift` 为零 / 无机床 / 机床侧为零 ⇒ 放行）。
 *                    **既有守卫的判据与错误码一字不动**（D-102 ①）：本波是**新增
 *                    覆盖**。**不判**机床侧 `rotary` / `frame`（W121 残余风险 1，
 *                    证据仅为代码级推断）⇒ 登记待裁。
 *      2026-10-21  rev9  **工件坐标系旋转角的"二选一"守卫**（W135）——门面的
 *                    `opts->preRotDeg`（**α**）**且** 机床侧 `XnMachine.wcs.rotary`
 *                    （**β**）**同时非零** ⇒ `XN_BAD_PARAM`（**只报错、绝不修正**）。
 *                    **为什么**：两者是**同一个物理量**（工件系相对机床系绕 Z 的旋转
 *                    角）⇒ W129 / W133 实测坐实**两路同链同级、角可加**（IK 目标 =
 *                    `R_z(α+β)·p_work`）、**A/B 只依赖 `α+β`**、且**门面的 α 单独
 *                    使用就改变 A/B**（⇒ "两级分离"被证伪）⇒ 同时非零 ⇒ **旋转被算成
 *                    `α+β` ⇒ 重复旋转 ⇒ 实际过切**。**只看 `wcs.rotary`**：**不计入**
 *                    `wcs.shift[3]`（已实测不进 NC）、**不计入** `wcs.frame.origin`
 *                    （同）、**更不计入 `wcs.frame` 的姿态**（3 自由度独立量 ⇒ 计入会
 *                    **误伤合法的倾斜装夹**）。**读法**：`XnMachine_Ask` ⇒
 *                    `XnMachine.wcs.rotary`。**置于任何落笔之前** ⇒ 失败时 `res`
 *                    逐字节未改写；**既有路径逐字节不变**（α 为零 / 无机床 / β 为零 ⇒
 *                    放行）。**rev8 的 `rotary` 待裁项由此闭合**（`frame` 仍不判）。
 *                    **残余如实登记**：⑴ `wcs.frame.z` 不平行 +Z ⇒ 两路旋转轴不同 ⇒
 *                    退化为两轴复合 ⇒ 合法性由宿主意图决定 ⇒ 引擎无法判定 ⇒ **保守
 *                    报错**；⑵ `jointValid=1` 路径独立不自洽 ⇒ 独立缺口，登记待裁；
 *                    ⑶ 哪一路承载装夹角取决于控制器侧 G54 约定 ⇒ 本仓库无权威文本
 *                    ⇒ 不能由 XN 单方裁定。
 *      2026-10-20  rev3  **`wcsIndex` 真写进 NC**（D-89 ④）：方言表增
 *                    `wcsWords[6]` 后，"校验了却写不出去"的缺口闭合——本层解析
 *                    号 ⇒ G54 族槽位、校验可表达性、**收窄**方言表成运行期副本
 *                    （`wcsWords` 只留选中的一档 + 能力位仅在选中时置位），
 *                    状态机据此在安全行之后写出选择命令；**不可表达 ⇒ 报错**
 *                    （不静默省略、不自动修正）。`opts->station` **仍不处理**
 *                    （命令字与语义未定义 ⇒ 不猜），已在文件头缺口 ① 登记。
 *      2026-10-20  rev4  W57：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）——
 *                    `preRotDeg` 与 `wcsShift[3]` 逐字段 `isfinite`；非有限 ⇒
 *                    `XN_BAD_PARAM`（置于任何落笔之前 ⇒ `res` 逐字节未改写）。
 *                    `wcsIndex` / `station` **未动**（W50 已处理，不重复不回退）。
 *      2026-10-21  rev7  W110：**多工位经门面的运行期收窄放宽**（D-149 的门面侧）
 *                    ——门面先**数**刀路里 `XN_LINK_STATION` 的出现次数 `nStation`
 *                    （`XnToolpath_Count` + `XnToolpath_At`，**按索引升序**遍历）：
 *                    ① **单工位**（`nStation == 0`）⇒ 副本只留 `wcsIndex` 选中的
 *                    那一档、能力位规则与程序头 WCS 行行为**一字不改** ⇒ **既有
 *                    程序逐字节不变**（硬判据）；② **多工位** ⇒ 副本保留 slot
 *                    **0..nStation-1** 各档（写出器按工位序号逐档取字面量）⇒
 *                    程序头**不写**基准 WCS 行（`WcsLiteral` 的"恰好一个非空槽
 *                    才写"判据一字不动 ⇒ 两档及以上 ⇒ 空串），基准坐标系由**第一
 *                    个工位标记**确定；③ `nStation > 6` ⇒ 不可表达 ⇒
 *                    `XN_POST_DIALECT_UNKNOWN`（**不裁剪、不静默跳过**：跳过 ⇒ 程序
 *                    落在用户没指定的坐标系里跑 ⇒ 程序与刀路不一致 ⇒ 实际过切）；
 *                    ④ 多工位下 `wcsIndex` **必须解析为 slot 0**（∈ {1, 54}），
 *                    否则 `XN_BAD_PARAM`（"用机床默认"与"工位 0 = G54"语义冲突 ⇒
 *                    两种解释都不可表达 ⇒ 报错，**不自动修正运动**）；⑤ 多工位下
 *                    方言缺能力位 / 某档无字面量 ⇒ `XN_POST_DIALECT_UNKNOWN`
 *                    （不可表达 ⇒ 报错，不静默省略）。
 *                    **既有守卫的判据与错误码一字不动**（D-102 ①）：本波是**新增
 *                    覆盖**（此前多工位**一律**报 `XN_POST_DIALECT_UNKNOWN`）。
 *============================================================================*/
#include "XN/Core/Diag.h"
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/Macro.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"

#include <math.h>
#include <string.h>

namespace {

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

/// 方言标识是否落在 `XnDialect` 的值域内（**按整数值判**）。
///
/// @note 域外标识的处置与 `XnDialect_Builtin` 内部的 `default` 分支**同一条**
///       失败路径（`XN_POST_DIALECT_UNKNOWN`）⇒ 错误码与判据**一律不动**
///       （D-102 ①）。
bool sDialectInDomain(int32_t dialectRaw)
{
    switch (dialectRaw) {
    case XN_DIALECT_GENERIC:
    case XN_DIALECT_FANUC:
    case XN_DIALECT_HEIDENHAIN:
    case XN_DIALECT_SINUMERIK:
    case XN_DIALECT_MAZAK:
    case XN_DIALECT_HAAS:
    case XN_DIALECT_OKUMA:
    case XN_DIALECT_CUSTOM:
        return true;
    default:
        return false;
    }
}

constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;  ///< 度→弧度

/// G54 族的槽位数（G54…G59 共 6 档）。
constexpr int32_t kWcsSlots = 6;

/// 工件坐标系号的**可表达上界**（G 代码号的数字部分最多三位）。
///
/// 头注只写"G54 族"而未写明编码（族内序号 1..6？还是 G 代码号 54..59？），
/// 故本层**只校验"是个可表达的 G 代码号"**，不解释其具体含义（不裁剪、不静默
/// 投影到别的号）⇒ 上界取 G 代码号的数字部分上界 999。族内编码的歧义如实
/// 登记为待裁（见文件头"待裁"）。
constexpr int32_t kMaxWcsNumber = 999;

/// 把工件坐标系号解析为 **G54 族槽位**。
///
/// @param[in]  index 工件坐标系号（门面 `XnPostOpts.wcsIndex`）。
/// @param[out] slot  接收槽位（0..5 = G54…G59；**-1 = 未选择**）。
/// @return XN_OK 成功；**不可表达的号** ⇒ `XN_BAD_PARAM`。
///
/// @note **编码口径**（D-85/T2 既有裁决，勿改）：`1..6` = 族内序号
///       （1→G54 … 6→G59）；`54..59` = 直接写 G 代码号；`<= 0` = 用机床默认
///       （**不输出**任何 WCS 选择命令）；`> 999` ⇒ `XN_BAD_PARAM`。
/// @note **其余号（7..53 与 60..999）不映射到 G54 族的任何一档 ⇒ 不可表达 ⇒
///       报错**：不裁剪、不静默投影到别的号——投影会让程序落在**用户没指定的
///       坐标系**里跑 ⇒ 程序与刀路不一致 ⇒ 实际过切。
int32_t ResolveWcsSlot(int32_t index, int32_t* slot) {
    if (index <= 0) {
        *slot = -1;                          // 用机床默认 ⇒ 不写选择命令
        return XN_OK;
    }
    if (index > kMaxWcsNumber) {
        return XN_BAD_PARAM;                 // 超过 G 代码号上界
    }
    if ((index >= 1) && (index <= kWcsSlots)) {
        *slot = index - 1;                   // 族内序号：1→G54 … 6→G59
        return XN_OK;
    }
    if ((index >= 54) && (index < (54 + kWcsSlots))) {
        *slot = index - 54;                  // G 代码号：54→G54 … 59→G59
        return XN_OK;
    }
    return XN_BAD_PARAM;                     // 不属于 G54 族 ⇒ 不可表达
}

/// 绕 Z 轴旋转一个方向/位置向量（右手系，逆时针为正）。
/// @param p 被旋转的向量。
/// @param deg 旋转角（度）。
void RotateZ(XnVec3* p, double deg) {
    double r = deg * kDeg2Rad;
    double c = cos(r);
    double s = sin(r);
    double x = p->x * c - p->y * s;
    double y = p->x * s + p->y * c;
    p->x = x;
    p->y = y;
}

/// 工件系点 → 机床系点（旋转 + 偏置）。
/// @param p 被变换的点。
/// @param opts 门面选项（提供 `preRotDeg` 与 `wcsShift`）。
void TransformPos(XnVec3* p, const XnPostOpts* opts) {
    RotateZ(p, opts->preRotDeg);
    p->x += opts->wcsShift[0];
    p->y += opts->wcsShift[1];
    p->z += opts->wcsShift[2];
}

/// 工件系方向 → 机床系方向（**只旋转，不平移**）。
/// @param d 被变换的方向。
/// @param opts 门面选项（提供 `preRotDeg`）。
void TransformDir(XnVec3* d, const XnPostOpts* opts) {
    RotateZ(d, opts->preRotDeg);
}

/// 判定门面选项的**全部浮点字段**是否有限（**第三类浮点入参**，D-94）
///
/// @note 入参是结构体指针 ⇒ 浮点字段藏在**签名之外** ⇒ 只按入口签名枚举
///       **必然漏掉**这一类（D-94 的审计方法论补一条）。`NaN` 与任何值的比较
///       **恒为 false** ⇒ 穿过 `> tol` / `>=` 类判据 ⇒ **判据静默失效**；
///       `±Inf` 让判据退化为无意义的界。
/// @note 本判据的**要害**：`preRotDeg` 进入 `cos` / `sin`，非有限 ⇒
///       `cos(NaN) = NaN` ⇒ **每一个坐标分量都变成 NaN** ⇒ NC 程序里出现
///       `nan` 坐标 ⇒ 机床执行的是**垃圾程序**。`wcsShift` 同理（直接加进
///       坐标）。故二者都在**任何落笔之前**拦下。
bool sPostOptsFinite(const XnPostOpts* o) {
    return isfinite(o->preRotDeg) && isfinite(o->wcsShift[0]) &&
           isfinite(o->wcsShift[1]) && isfinite(o->wcsShift[2]);
}

/// 逐分量判"工件坐标系偏置**非零**"（**语义判据**，W113' / D-157）。
///
/// @param s 偏置三分量（mm）。
/// @return 任一分量非零返回 true。
/// @note **口径**：逐分量判 `!= 0.0` ⇒ `-0.0` 算零（`-0.0 != 0.0` 为假 ⇒ 正确）。
///       `NaN` **不在本判据内**：`NaN != 0.0` 为真 ⇒ 若混进来会把 `NaN` 当"非零"⇒
///       误报；门面侧的 `wcsShift` 由既有的 `sPostOptsFinite` 先拦下，机床侧的
///       `XnWcs.shift` 由 `XnMachine_Create` 的有限性守卫拦下 ⇒ `NaN` **到不了这里**。
bool sShiftNonZero(const double* s)
{
    return (s[0] != 0.0) || (s[1] != 0.0) || (s[2] != 0.0);
}

/// 把方言表收窄成**运行期副本**（单工位 / 多工位两支）。
///
/// @param[in]  table    方言表（**原表**，只读）。
/// @param[in]  nStation 工位数（0 = 单工位；> 0 = 多工位）。
/// @param[in]  wcsSlot  解析出的档位（0..5；**-1 = 未选择**）。
/// @param[out] run      接收**运行期副本**（`wcsWords` 已按分支收窄）。
/// @return Xn_OK 成功；不可表达 ⇒ `XN_BAD_PARAM` / `XN_POST_DIALECT_UNKNOWN`。
///
/// @note **判据、错误码、能力位规则一字未动**（D-102 ①）：本函数**只是**把门面
///       `RunPostCore` 里原有的收窄段**原样搬过来** ⇒ 既有行为**逐字节不变**。
/// @note **抽出成独立函数的理由**：门面（**写出**）与**逐档对账表入口**
///       （`XnPost_WcsReconcile`）**必须取到同一批字面量** ⇒ 同一份代码 ⇒
///       **对账表里的字面量与 NC 里写出的字面量逐字一致**（**构造性保证**，不是
///       「约定一致」）⇒ 两边**不会漂移**。
XnStatus NarrowWcsTable(const XnDialectTable* table, int32_t nStation, int32_t wcsSlot,
                        XnDialectTable* run) {
    *run = *table;                          // 运行期副本（栈上；覆盖本次翻译）
    for (int32_t i = 0; i < kWcsSlots; ++i) {
        run->wcsWords[i] = nullptr;
    }
    if (nStation == 0) {
        /* ── **单工位**：**路径完全不变**（既有逻辑一字不动）──────────────────
         *
         * 判据、错误码、能力位规则**与 rev3 逐字相同**（D-102 ①）⇒ 单工位程序
         * **逐字节不变**（硬判据：改动前后的单工位产出**逐字节相同**）。 */
        if (wcsSlot >= 0) {
            const char* word = table->wcsWords[wcsSlot];
            if (((table->caps & XN_DIALECT_CAP_WCS_SELECT) == 0u) ||
                (word == nullptr) || (word[0] == '\0')) {
                return XN_BAD_PARAM;         // 该方言不支持这一档 WCS ⇒ 不可表达
            }
            run->wcsWords[wcsSlot] = word;
            run->caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
        } else {
            run->caps &= ~static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
        }
    } else {
        /* ── **多工位**（W110，D-149 的门面侧）────────────────────────────────
         *
         * **工位序号 = 该标记在刀路中的出现序号**（0 起）⇒ 第 k 个标记 ⇒ 第 k 档
         * ⇒ **工位 0 恒为 G54** ⇒ 副本必须保留 slot **0..nStation-1** 各档，写出器
         * 才能逐档取到字面量（**不臆造 G/M 码**：字面量**只**取自方言表）。
         *
         * **判据（按序）**：
         * ① **工位数超出 G54 族档数**（`nStation > 6`）⇒ 不可表达 ⇒
         *    `XN_POST_DIALECT_UNKNOWN`。**不裁剪、不静默跳过**：跳过 ⇒ 程序落在
         *    **用户没指定的坐标系**里跑 ⇒ **程序与刀路不一致 ⇒ 实际过切**。
         * ② **`opts->wcsIndex` 必须解析为 slot 0**（即 `wcsIndex` ∈ {1, 54}）：
         *    多工位下工位 0 恒为 G54，而 "`<= 0` = 用机床默认"与"工位 0 = G54"
         *    **语义冲突** ⇒ 两种解释**都不可表达** ⇒ `XN_BAD_PARAM`，**不裁剪、不
         *    投影、不静默忽略用户的声明**（**绝不自动修正运动**）：报错让调用方
         *    自己改（单工位下 `wcsIndex` 的行为**一字不变**）。
         * ③ **方言须声明 `XN_DIALECT_CAP_WCS_SELECT`** ⇒ 否则不可表达 ⇒
         *    `XN_POST_DIALECT_UNKNOWN`（与写出器 `StationLiteral` 的错误码一致）。
         * ④ **逐档字面量必须存在且非空串** ⇒ 否则不可表达 ⇒
         *    `XN_POST_DIALECT_UNKNOWN`（不静默省略 ⇒ 同 ① 的过切风险）。
         *
         * **程序头不写基准 WCS 行**：`WcsLiteral` 的"**恰好一个**非空槽才写"判据
         * **一字不动** ⇒ 两档及以上 ⇒ 它返回空串 ⇒ **不写** ⇒ 基准坐标系由**第一个
         * 工位标记**确定（工位 0 ⇒ G54）。
         *
         * **失败路径不改写调用方出参**（门面侧不写 `res->fault` / `res->text` …；
         * 本函数**不写任何出参**）。 */
        if (nStation > kWcsSlots) {
            return XN_POST_DIALECT_UNKNOWN;  // 超出 G54 族档数 ⇒ 不可表达
        }
        if (wcsSlot != 0) {
            return XN_BAD_PARAM;             // wcsIndex 未解析为 slot 0 ⇒ 语义冲突
        }
        if ((table->caps & XN_DIALECT_CAP_WCS_SELECT) == 0u) {
            return XN_POST_DIALECT_UNKNOWN;  // 方言缺 G54 族选择能力 ⇒ 不可表达
        }
        for (int32_t k = 0; k < nStation; ++k) {
            const char* word = table->wcsWords[k];
            if ((word == nullptr) || (word[0] == '\0')) {
                return XN_POST_DIALECT_UNKNOWN;  // 该档无字面量 ⇒ 不可表达
            }
            run->wcsWords[k] = word;
        }
        run->caps |= static_cast<uint32_t>(XN_DIALECT_CAP_WCS_SELECT);
    }
    return XN_OK;
}

/// 数刀路里的 `XN_LINK_STATION` 标记数与 `jointValid != 0` 的刀位数（**同一次遍历**）。
///
/// @param[in]  tp          刀路（只读）。
/// @param[out] nStation    接收工位数（`XN_LINK_STATION` 标记数；0 = 单工位）。
/// @param[out] nJointValid 接收 `jointValid != 0` 的刀位数（**可空** = 不关心）。
/// @return Xn_OK 成功；取不到条目 ⇒ 原样返回状态码。
///
/// @note **按索引升序**遍历 ⇒ 计数与遍历顺序无关（P6 确定性）。
/// @note **抽出成独立函数的理由**：门面（`RunPostCore`）与**逐档对账表入口**
///       （`XnPost_WcsReconcile`）**必须数出同一个工位数** ⇒ 同一份代码 ⇒ 两边
///       **不会漂移**（工位数错了 ⇒ 对账表把档位对到错的工位 ⇒ **假安全**）。
XnStatus CountStationMarkers(const XnToolpath* tp, int32_t* nStation, int32_t* nJointValid) {
    int32_t nSt = 0;
    int32_t nJv = 0;
    const int32_t nProbe = XnToolpath_Count(tp);
    for (int32_t i = 0; i < nProbe; ++i) {
        const XnMove* mv = nullptr;
        const XnStatus ms = XnToolpath_At(tp, i, &mv);
        if (!XN_SUCCEEDED(ms)) {
            return ms;                       // 取不到条目 ⇒ 不可表达
        }
        /* **按位取值**（D-109 ③）：`link` 是公共枚举、宿主**可以**构造 ⇒ 越界值
           **一读即 UB** ⇒ 按整数值判（与本文件既有 `kind` 的读法同一条纪律）。*/
        if (sEnumRaw(mv->link) == XN_LINK_STATION) {
            ++nSt;
        }
        if ((nJointValid != nullptr) && (mv->jointValid != 0)) {
            ++nJv;
        }
    }
    *nStation = nSt;
    if (nJointValid != nullptr) {
        *nJointValid = nJv;
    }
    return XN_OK;
}

/// 填一行对账表记录（**逐字段显式写** ⇒ 不留未初始化字节 ⇒ P6 逐字节可复现）。
///
/// @param[out] row          接收该行。
/// @param[in]  slot         族内档位序号（**-1 = 无档位**）。
/// @param[in]  station      工位号（**-1 = 该程序无工位标记**）。
/// @param[in]  declared     1 = 该档的坐标系选择命令已写进 NC；0 = 未写。
/// @param[in]  literal      XN **实际写出**的档位字面量（**不得为 NULL**）。
/// @param[in]  verdict      判定。
/// @param[in]  xnShiftKnown 1 = `xnShift` 有意义；0 = **未知**（**不得**读成 0）。
/// @param[in]  xnShift      XN 已知偏置（`xnShiftKnown == 0` ⇒ **不读**）。
///
/// @note **`ctrlShiftKnown` 恒 0、`ctrlShift[3]` 恒全零** ⇒ 控制器侧偏置 `C_k`
///       **恒不可知** ⇒ 本槽**恒无意义** ⇒ **不得**读成 0 ⇒ **严禁臆造数值**
///       （**留出**该槽正是为了让"没有数据"与"数据是零"**在结构上可分**）。
void FillWcsRow(XnPostWcsRow* row, int32_t slot, int32_t station, int32_t declared,
                const char* literal, XnPostWcsVerdict verdict, int32_t xnShiftKnown,
                const double* xnShift) {
    memset(row, 0, sizeof(*row));
    row->structSize = static_cast<int32_t>(sizeof(XnPostWcsRow));
    row->slot = slot;
    row->station = station;
    row->declared = declared;
    row->literal = literal;
    row->verdict = verdict;
    row->xnShiftKnown = xnShiftKnown;
    if (xnShiftKnown != 0) {
        row->xnShift[0] = xnShift[0];
        row->xnShift[1] = xnShift[1];
        row->xnShift[2] = xnShift[2];
    }
}

/// 内部核心：跑一次完整的后处理流水线。
///
/// **为什么要有它**（W138）：`XnPost_Run`（既有）与 `XnPost_RunWithBlockInfo`
/// （新增）**必须是同一份产出** ⇒ 判据、变换、收窄、收尾**逐字同一份代码** ⇒
/// 抽成本函数，**两个公开入口都调它** ⇒ **不复制第二套流水线**。
///
/// @param[in,out] res  接收结果（**`XnPost_Run` 的出参口径一字不改**）。
/// @param[out]    out  摘要数组（**调用方预分配**；`cap` 个 `XnNcBlockInfo`）。
/// @param[in]     cap  `out` 的元素个数（>= 0；0 = 只要需求数）。
/// @param[out]    nOut 接收摘要条数（容量不足时接收**需求数**）。
/// @return XnStatus 同 `XnPost_Run`；另加 `XN_OVERFLOW`（摘要容量不足）。
/// @note **摘要的提取置于 `*res` 的提交之前**（W138）⇒ 容量不足 ⇒
///       `XN_OVERFLOW` + **写出需求数**，而 `*res` **逐字节未改写**
///       （失败路径不改写调用方出参；两段式失败契约只允许写需求数这一个出参）。
/// @note `nOut == nullptr`（= 不取摘要）⇒ 本函数**不碰**摘要 ⇒ `XnPost_Run`
///       的**既有产出逐字节不变**。
XnStatus RunPostCore(XnHandle mach, const XnToolpath* tp, const XnPostOpts* opts,
                     XnArena* arena, XnPostResult* res,
                     struct XnNcBlockInfo* out, int32_t cap, int32_t* nOut) {
    if ((tp == nullptr) || (opts == nullptr) || (arena == nullptr) ||
        (res == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnPostOpts))) {
        return XN_BAD_PARAM;
    }
    if (res->structSize != static_cast<int32_t>(sizeof(XnPostResult))) {
        return XN_BAD_PARAM;
    }
    // 机床句柄的权威性（D-12）：opts 优先；两者都非 0 且不相等 ⇒ 参数非法
    XnHandle machine = opts->machine;
    if (machine == XN_HANDLE_NULL) {
        machine = mach;
    } else if ((mach != XN_HANDLE_NULL) && (mach != machine)) {
        return XN_BAD_PARAM;
    }
    // 方言表（自定义方言按名登记，公开选项只带标识 ⇒ 无从解析）
    //
    // **按位取值**（D-109 ③）：枚举的值域只含它列出的那几个值 ⇒ **读取**越界
    // 枚举对象本身即 UB ⇒ "先读再判"的守卫自身成了缺陷。`memcpy` 只拷对象表示
    // （字节），不做枚举转换 ⇒ 对越界值安全。
    // **域外不进按值形参**：`XnDialect_Builtin` 的形参按值传（公共头 ABI 冻结
    // ⇒ 签名不可改）⇒ 越界值若按值传下去，转换发生在**调用点** ⇒ 域外一律
    // 走与 `XnDialect_Builtin` 内部 `default` **同一条**失败路径（错误码不变）。
    const int32_t dialectRaw = sEnumRaw(opts->dialect);
    const XnDialectTable* table = nullptr;
    XnStatus st = XN_POST_DIALECT_UNKNOWN;
    if (sDialectInDomain(dialectRaw)) {
        st = XnDialect_Builtin(static_cast<XnDialect>(dialectRaw), &table);
    }
    if (!XN_SUCCEEDED(st)) {
        res->fault = XN_POST_DIALECT;
        return XN_POST_DIALECT_UNKNOWN;
    }
    /* **第三类浮点入参（D-94）**：本判据置于**既有守卫之后**（D-102 ①：既有守卫
       的判据与错误码**一律不动**）——机床句柄权威性与方言可解析性**先判**。
       `preRotDeg` 与 `wcsShift[3]` 承载着**工件系到机床系**的换算，非有限 ⇒
       坐标分量全变 NaN ⇒ NC 程序里出现 `nan` 坐标 ⇒ 机床执行垃圾程序；此前
       由写出层兜住，但报的是 `XN_POST_UNREPRESENTABLE`（**诊断误导**：把"入参
       非法"报成"控制器无法表达该段运动"）⇒ 本批**新增覆盖** ⇒ 非有限 ⇒
       `XN_BAD_PARAM`（形态非法）。置于**任何落笔之前** ⇒ 失败时出参
       （`res` 的 fault / nBlocks / nLines / nModalSaved / bytes / text）
       **逐字节未改写**。*/
    if (!sPostOptsFinite(opts)) {
        return XN_BAD_PARAM;                        // 形态非法：NaN / ±Inf
    }
    /* ── **工件坐标系偏置的"二选一"守卫**（W113' / D-157）────────────────────
     *
     * **危害（W121 取证坐实）**：门面把 `opts->wcsShift` **平移进写进 NC 的坐标**
     * （`TransformPos`），而同一份程序**还写着 `G54`** ⇒ 控制器按 `G54` **再偏一次**
     * ⇒ **偏两遍 ⇒ 实际过切**（成立条件：控制器侧 G54 偏置非零）。机床侧的
     * `XnWcs.shift` **不进 NC**（W121 的 7 组对照**逐字节相同**）⇒ 偏置值**由机床上
     * 的人工设定提供**。
     *
     * **裁决**：两者是**同一个语义量**（工件坐标系偏置）⇒ **谁提供都行，但不能两个
     * 都提供** ⇒ 本门面加一条"二选一"守卫，**只报错、绝不修正**（不裁剪、不投影、
     * 不静默钳位）。
     *
     * **判据与口径**：
     * ① **门面的 `opts->wcsShift` 逐分量非零** **且** **机床侧 `XnWcs.shift` 逐分量
     *    非零** ⇒ `XN_BAD_PARAM`。
     * ② **机床侧偏置的读法**：**既有的公共读取入口** `XnMachine_Ask`
     *    （`include/XN/Machine/Machine.h:218`）⇒ 取 `XnMachine.wcs.shift[3]`
     *    （`XnMachine` 是**公开结构体**、非不透明 ⇒ 直接读其字段；**不**解引用内部
     *    结构、**不**自造访问器）。
     * ③ **无机床**（`machine == XN_HANDLE_NULL`）⇒ **不构成冲突** ⇒ 放行。
     * ④ **逐分量判非零**（`!= 0.0`；`-0.0` 算零 ⇒ 正确）；`NaN` 另有有限性守卫
     *    （`sPostOptsFinite` / `XnMachine_Create`），**不在本判据内**。
     * ⑤ **置于任何落笔之前**（状态机尚未创建、写出器尚未落笔）⇒ 失败时 `res` 的
     *    出参**逐字节未改写**。
     * ⑥ **既有路径逐字节不变**：`wcsShift` 为零 **或** 无机床 **或** 机床侧偏置为零
     *    ⇒ 行为**完全不变**（本判据只在"两路都非零"时才触发）。
     * ⑦ **本波（rev8）不判**机床侧 `rotary` / `frame` 对 NC 的影响（W121 的残余风险 1：
     *    当时**证据仅为代码级推断**，未实测）⇒ **登记待裁**，**不**顺手加判据。
     *    ⚠️ **rev9 / W135 已把其中的 `rotary` 一项实测坐实并加判据**（见下方独立
     *    注释块）⇒ 本条**仅对 `frame` 仍然成立**。
     * ⑧ **残余风险（如实登记）**：机床句柄**悬空**时 `XnMachine_Ask` 失败 ⇒ 读不到
     *    机床侧偏置 ⇒ **无法证明冲突** ⇒ 放行（**不新增失败路径**：悬空句柄的既有
     *    行为一字不变）。
     * ⑨ **rev9 / W135 新增覆盖**：**工件坐标系旋转角**的"二选一"守卫（见下）。
     */
    /* **机床侧工件系旋转角 β**（`XnMachine.wcs.rotary`）——G3 的告警要用它。
     * 取值口径与上方"二选一"守卫**同源**（同一次 `XnMachine_Ask`）⇒ 两处判据
     * **不会读到不同的值**；无机床 / 询问失败 ⇒ β = 0（**不可知**按"无旋转"处置：
     * 机床句柄为空的路径上 β 本就无从取得 ⇒ 不据此发告警）。 */
    double betaRot = 0.0;
    if (machine != XN_HANDLE_NULL) {
        XnMachine machAttrs;
        if (XN_SUCCEEDED(XnMachine_Ask(machine, &machAttrs))) {
            betaRot = machAttrs.wcs.rotary;
            /* **既有守卫（rev8 / W113' / D-157）**：判据与错误码**一字未动**
             * （D-102 ①）——本波只是把它从"与 `Ask` 成功**并列**"改为"**在 `Ask`
             * 成功之内**"，以便复用同一次读取机床侧属性；语义**完全相同**。 */
            if (sShiftNonZero(opts->wcsShift) && sShiftNonZero(machAttrs.wcs.shift)) {
                return XN_BAD_PARAM;        // 两路都非零 ⇒ 偏两遍 ⇒ 报错（不修正）
            }
            /* ── **工件坐标系旋转角的"二选一"守卫**（rev9 / W135）────────────────
             *
             * **危害（W129 / W133 两组实测坐实）**：门面的 `opts->preRotDeg`（记 **α**）
             * 与机床侧的 `XnWcs.rotary`（记 **β**）**是同一个物理量**——"工件系相对
             * 机床系绕 Z 的旋转角"（契约原文：`Post.h`「工件系绕 Z 旋转」、
             * `Post.cpp`「工件系相对机床系绕 Z 的旋转角」、`Machine.h`「工件坐标系
             * 旋转角」；且 `09 篇` 明文「`XnWcs` **必须携带旋转**（`XnWcs.rotary`）」）。
             * 实测结论：**两路同链同级、角可加**（IK 目标 = `R_z(α+β) · p_work`，
             * 12 组 `|Δp| ≤ 2.1e-15`）、**A/B 只依赖 `α+β`**（⇒ 两路在关节角上
             * **完全可互换**）、且**门面的 α 单独使用就改变 A/B**（⇒ α **不是**
             * "只改坐标"的通道 ⇒ "两级分离"被**证伪**）。
             * ⇒ **同时非零 ⇒ 旋转被算成 `α+β`** ⇒ **重复旋转** ⇒ 程序与刀路不一致
             * ⇒ **实际过切**。
             *
             * **裁决**：与 `wcsShift` / `wcs.shift` 的"二选一"守卫**同款**——**谁提供
             * 都行，但不能两个都提供** ⇒ **只报错、绝不修正**（不裁剪、不投影、
             * 不静默钳位）。
             *
             * **判据与口径**：
             * ① **门面的 `opts->preRotDeg != 0.0`** **且** **机床侧
             *    `XnMachine.wcs.rotary != 0.0`** ⇒ `XN_BAD_PARAM`（与同块既有的
             *    `wcsShift` 守卫**同码**）。
             * ② **只看 `wcs.rotary`**——**不计入** `wcs.shift[3]`（已实测**不进 NC**）、
             *    **不计入** `wcs.frame.origin`（同）、**更不计入 `wcs.frame` 的姿态**
             *    （**3 自由度独立量**、属 `T_wcs` 的**另一个节点** ⇒ 计入会**误伤
             *    合法的倾斜装夹**）。
             * ③ **机床侧旋转角的读法**：**既有的公共读取入口** `XnMachine_Ask`
             *    （`Machine.h`）⇒ 取 `XnMachine.wcs.rotary`（`XnMachine` 是**公开结构
             *    体**、非不透明 ⇒ 直接读其字段；**不**解引用内部结构、**不**自造访问器）。
             * ④ **无机床**（`machine == XN_HANDLE_NULL`）⇒ **不构成冲突** ⇒ 放行。
             * ⑤ **口径**：判 `!= 0.0` ⇒ `-0.0` 算零（`-0.0 != 0.0` 为假 ⇒ 正确）；
             *    `NaN` **不在本判据内**（门面侧由既有的 `sPostOptsFinite` 先拦下、
             *    机床侧由 `XnMachine_Create` 的有限性守卫拦下 ⇒ `NaN` **到不了这里**；
             *    且即便混入，`NaN != 0.0` 为真 ⇒ 只会**多报**一次 `XN_BAD_PARAM`
             *    ⇒ **失效方向是安全侧**，不会放行一个 NaN 角度）。
             * ⑥ **置于任何落笔之前**（状态机尚未创建、写出器尚未落笔）⇒ 失败时 `res`
             *    的出参**逐字节未改写**。
             * ⑦ **既有路径逐字节不变**：`preRotDeg` 为零 **或** 无机床 **或** 机床侧
             *    旋转角为零 ⇒ 行为**完全不变**（本判据只在"两路都非零"时才触发）。
             *
             * **残余（如实登记，不在本波"顺手修掉"）**：
             * ⑧ **`wcs.frame.z` 不平行于 +Z 时**（实测 T 组：两路旋转轴**不同** ⇒
             *    不再等价）⇒ "重复"退化为**两轴复合**，其合法性转由**宿主意图**决定
             *    ⇒ 引擎**无法判定** ⇒ 守卫**仍应触发**（保守报错）。
             * ⑨ **`jointValid=1` 路径独立不自洽**：门面的 α 改**坐标但不改 A/B**，而
             *    机床侧 β **静默无效**（J00 ≡ J0B）⇒ 门面**无法**按逐刀 `jointValid`
             *    分流 ⇒ **独立缺口** ⇒ 登记**待裁**（属另一批）。
             * ⑩ **哪一路承载装夹角取决于控制器侧的 G54 约定** ⇒ **本仓库无权威文本**
             *    ⇒ **不能由 XN 单方裁定** ⇒ 注记里**如实写明**这一点。
             */
            if (opts->preRotDeg != 0.0 && machAttrs.wcs.rotary != 0.0) {
                return XN_BAD_PARAM;        // 两路都非零 ⇒ 重复旋转 ⇒ 报错（不修正）
            }
        }
    }
    // 状态机
    XnEmitter* em = nullptr;
    st = XnEmitter_Create(arena, &em);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    // ── **用户宏脚本（`opts->macroPath`）真的被消费**（rev2，D-61 死选项组）──
    //
    // 头注："用户宏脚本路径（可空；**无 Lua 时降级为忽略**）"。此前该字段**只被
    // 写、从不被读** ⇒ 调用方给了脚本路径却毫无动静（既不加载、也不报错、也不
    // 记录）⇒ "以为车间惯例生效、实际没生效" = 潜在过切来源。本层据此：
    // ① **真的去加载**：在 Arena 里建宏管理器 → `XnMacro_Load`（含 W34 实装的脚本
    //    字节上限**实测**：超限脚本**拒绝加载**并报 `XN_POST_MACRO_ERROR`）；
    // ② **加载成功就挂接**：`XnEmitter_SetMacro` ⇒ 状态机在每个事件处派发宏回调
    //    （`Emitter.cpp` 的 `DispatchMacro`）⇒ 宏**真的生效**（在链接了脚本运行时
    //    的构建里）；
    // ③ **优雅降级**：核心构建未链接脚本运行时（ADR-7）⇒ `XnMacro_Load` 恒返回
    //    `XN_POST_DIALECT_UNKNOWN`（"本机没有这个能力"，**不是**"脚本写错了"）⇒
    //    按头注"降级为忽略"继续出程序，并发一条诊断如实记录该降级；
    // ④ **脚本写错不降级**：`XN_POST_MACRO_ERROR`（脚本超限 / 编译错）⇒ 整个
    //    `XnPost_Run` 失败（`res->fault = XN_POST_MACRO`）——静默忽略一个坏脚本，
    //    等于让使用者以为车间惯例生效了（那正是"承诺了却不消费"的危害）。
    XnMacro* macro = nullptr;
    if (opts->macroPath != nullptr) {
        st = XnMacro_Create(arena, &macro);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        XnMacroOpts mopts;
        memset(&mopts, 0, sizeof(mopts));
        st = XnMacro_DefaultOpts(&mopts);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        st = XnMacro_Load(macro, opts->macroPath, &mopts);
        if (st == XN_POST_MACRO_ERROR) {
            res->fault = XN_POST_MACRO;
            return XN_POST_MACRO_ERROR;     // 脚本写错（如超字节上限）：不降级，如实报错
        }
        if (st == XN_OK) {
            st = XnEmitter_SetMacro(em, macro);
            if (!XN_SUCCEEDED(st)) {
                return st;
            }
        } else if (st == XN_POST_DIALECT_UNKNOWN) {
            // 优雅降级：本机没有脚本运行时（ADR-7）⇒ 按头注"降级为忽略"
            XnDiag_Record(XN_DIAG_INFO, XN_OK,
                          "后处理：已忽略用户宏脚本（本机构建未链接脚本运行时）");
        } else {
            res->fault = XN_POST_OTHER;
            return st;                       // 其余失败（参数非法等）：如实返回
        }
    }
    // ── **工位/换面标记的计数**（W110，D-149 的门面侧）────────────────────────
    //
    // **为什么门面要先数**：写出器（`Emitter.cpp`）按**工位序号**取 G54 族字面量
    // （工位序号 = 该 `XN_LINK_STATION` 标记在刀路中的**出现序号**，0 起）⇒ 门面
    // 必须知道**本程序实际用到几档**才能把方言表收窄成运行期副本：
    //   * **单工位**（`nStation == 0`）⇒ 副本**只留** `wcsIndex` 选中的那一档、
    //     能力位规则**一字不改**、程序头 WCS 行行为**一字不改** ⇒ **既有程序逐
    //     字节不变**（硬判据，见 `tests/Unit/TestPost.cpp` 的 ⑫ 段）；
    //   * **多工位**（`nStation >= 1`）⇒ 副本保留 slot **0..nStation-1** 各档 ⇒
    //     写出器按工位序号逐档取字面量；程序头的 `WcsLiteral` 因"非空槽 > 1"
    //     返回空串 ⇒ **不写基准 WCS 行** ⇒ 基准坐标系由**第一个工位标记**决定。
    //
    // **数法**：`XnToolpath_Count` + `XnToolpath_At`，**按索引升序**遍历 ⇒ 计数与
    // 遍历顺序无关（P6 确定性：同一刀路两次运行 ⇒ 计数相同 ⇒ 副本相同 ⇒ 文本
    // 逐字节相同）。
    //
    // **失败路径不改写调用方出参**（不写 `res->fault` / `res->text` …）：取不到
    // 条目 ⇒ 不可表达 ⇒ 如实返回状态码。
    int32_t nStation = 0;
    /* **刀路里是否含 `jointValid = 1` 的刀位**（G3 的告警判据用）——与工位计数
     * **同一次遍历**（按索引升序 ⇒ 遍历顺序无关，计数与顺序无关）⇒ **零额外遍历**。 */
    int32_t nJointValid = 0;
    {
        /* **计数抽成 `CountStationMarkers`**：门面与**逐档对账表入口**必须数出
         * **同一个**工位数 ⇒ 同一份代码 ⇒ 两边**不会漂移**（工位数错了 ⇒ 对账表
         * 把档位对到错的工位 ⇒ **假安全**）。 */
        const XnStatus cs = CountStationMarkers(tp, &nStation, &nJointValid);
        if (!XN_SUCCEEDED(cs)) {
            return cs;                          // 取不到条目 ⇒ 不可表达
        }
    }
    /* ── **G3：`jointValid = 1` 路径的 α/β 契约 ⇒ 一条 WARN**（W165）──────────
     *
     * **事实**：写出器在 `jointValid == 1` 时**逐字采用**宿主给的 `a/b/c`
     * （`Emitter.cpp` 的 `AddRotary`）⇒ **不施加**门面的 α（`preRotDeg`）与机床的
     * β（`wcs.rotary`）⇒ 宿主若**没有**把 α/β 算进自己的 IK ⇒ NC 的坐标与关节角
     * **互相不自洽**（W163 实测：刀轴夹角误差 7.681931°、刀尖位置误差 1.330831 mm）。
     *
     * **处置**：**契约化 + 可观测**——**不重算**（宿主可能已把 α/β 算进 IK ⇒ 重算 ⇒
     * 重复旋转；W135 踩过同类的坑）、**不报错**（宿主把 β 算进 IK 后仍会把 β≠0 传
     * 进来 ⇒ 报错会打断**合法**用法）⇒ 只**发一条 WARN**，把"宿主必须保证 `a/b/c`
     * 已在**最终系**（含 α 与 β）中解出；引擎**不再施加** α/β"这条契约**显式交给
     * 宿主**。
     *
     * **落点**：**门面**（`RunPostCore`）——① 门面**才**知道 α（`opts->preRotDeg`）
     * 与 β（机床 `wcs.rotary`）⇒ 写出器**看不到** α（`XnEmitterOpts` 无该字段 ⇒
     * 加字段 = 公共头 ABI 变更 ⇒ 禁）；② 两个公开入口**共用**本函数 ⇒ **每次运行
     * 只发一条**；③ 门面已有**按索引升序**遍历刀路的现成循环 ⇒ 零额外遍历。
     *
     * **不发**：α 与 β **同时**为零 ⇒ 无旋转 ⇒ 契约不适用；刀路里**无**
     * `jointValid = 1` 的刀位 ⇒ 写出器走自己的 IK 路径（那条路径**会**施加 α/β）。
     *
     * **置于写出之前**：契约提示与本次运行成败**无关**（宿主拿到的程序若与关节角
     * 不自洽，责任在宿主的 IK）⇒ 即使后续写出失败，提示也**照发**（诊断不是出参）。
     */
    if ((nJointValid != 0) && ((opts->preRotDeg != 0.0) || (betaRot != 0.0))) {
        XnDiag_Record(XN_DIAG_WARN, XN_OK,
                      "后处理：刀路含 jointValid=1 的刀位且工件系存在旋转"
                      "（门面 preRotDeg 或机床 wcs.rotary 非零）⇒ 写出器**逐字采用**"
                      "宿主给的 a/b/c、**不再施加** α/β ⇒ 宿主必须保证 a/b/c 已在"
                      "**最终系**（含 α 与 β）中解出，否则 NC 坐标与关节角不自洽");
    }
    // ── **工件坐标系号（`opts->wcsIndex`）真被消费并真被写出**（rev3）──────
    //
    // 头注："工件坐标系号（G54 族；<= 0 = 用机床默认）"。此前该字段**只被写、
    // 从不被读** ⇒ 调用方声明了"本程序用哪个工件坐标系"却无人过问；rev2 把它
    // **真消费**为"可表达性校验 + 审计诊断"，但**写不出去**（方言表没有 G54 族
    // 字面量字段）⇒ 程序落在**机床默认坐标系**里跑 ⇒ **程序与刀路不一致 ⇒
    // 实际过切**（D-11 给该通道加的原理由）。rev3 补上写出口：
    //
    // ① **解析**：号 ⇒ G54 族槽位（编码口径见 `ResolveWcsSlot`；不属于该族的
    //    号 ⇒ 不可表达 ⇒ `XN_BAD_PARAM`，**不裁剪、不静默投影**）。
    // ② **可表达性**：方言须声明 `XN_DIALECT_CAP_WCS_SELECT` **且**该槽有
    //    字面量 ⇒ 否则 `XN_BAD_PARAM`（**不可表达 ⇒ 报错，不静默省略**）。
    //    **绝不自动修正**：不改写 `wcsIndex`、不换缺省 WCS、不夹值。
    // ③ **运行期收窄**（Dialect.h 的 @note）：把方言表拷成**运行期副本**，
    //    `wcsWords` 只留**选中的那一档**（其余置空），能力位
    //    `XN_DIALECT_CAP_WCS_SELECT` **仅在已选中时**置位 ⇒ 状态机据此写出
    //    选择命令（`Emitter.cpp` 的 `WcsLiteral`）。**未选择** ⇒ 能力位清零、
    //    全部置空 ⇒ 状态机**不写**任何 WCS 行（用机床默认）。
    //
    // **失败路径不改写调用方出参**（不写 `res->fault`、不写 `res->text`…）。
    int32_t wcsSlot = -1;
    if (!XN_SUCCEEDED(ResolveWcsSlot(opts->wcsIndex, &wcsSlot))) {
        return XN_BAD_PARAM;                 // 不可表达的坐标系号：不修正、不投影
    }
    XnDialectTable run;
    {
        /* **收窄段**（判据、错误码、能力位规则**一字未动**——D-102 ①）：抽出成
         * `NarrowWcsTable`，好让**写出路径**与**逐档对账表入口**
         * （`XnPost_WcsReconcile`）**取到同一批字面量** ⇒ 对账表里的字面量与 NC
         * 里写出的字面量**逐字一致**（**构造性保证**，非「约定一致」）。 */
        const XnStatus nst = NarrowWcsTable(table, nStation, wcsSlot, &run);
        if (!XN_SUCCEEDED(nst)) {
            return nst;                     // 不可表达 ⇒ 报错（不修正、不投影）
        }
    }
    /* ── **偏置非零 ⇒ 一条 WARN 诊断**（W183，D-203 的门面侧）────────────────
     *
     * **事实（W181 实测坐实）**：门面把 `opts->wcsShift` **平移进写进 NC 的坐标**
     * （`TransformPos`），而**程序里不含偏置数值**（全仓无偏置写入命令；方言表亦
     * 无 per-slot 偏置字段）⇒ **偏置数值由控制器侧承担**（**设计如此**，非缺陷）。
     * ⇒ 但**程序是否声明工件坐标系**由 `wcsIndex` 决定 ⇒ 这与"控制器侧那一档的
     * 偏置是不是零"**耦合**：
     *   * **① `wcsSlot >= 0`（程序**又声明**了工件坐标系）**：控制器侧**该档位**的
     *     偏置若非零 ⇒ 偏置**被算两遍**（一次在坐标里、一次在控制器里）⇒ **实际
     *     过切**；而 XN **看不见**控制器侧的档位偏置（**单档模型** ⇒ 无 per-slot
     *     概念）⇒ **检测不到**。
     *   * **② `wcsSlot < 0`（程序**未声明**工件坐标系）**：程序的坐标系**由机床当前
     *     激活状态决定** ⇒ 程序与刀路是否一致**取决于机床当前设置**。
     *
     * **处置**：**各发一条 WARN**（**检出 ≠ 失败** ⇒ 返回码仍 `XN_OK`；**不新增错误
     * 码**、**不改出参**、**不自动修正运动**——偏置非零**不是**引擎能替宿主裁定
     * 的事：宿主既选了档位又给了偏置 ⇒ **责任在宿主**；本仓**无权威控制器文本**
     * ⇒ **不能由 XN 单方裁定**）。
     *
     * **落点**：**门面**（`RunPostCore`）——① 门面**才**知道偏置与档位（写出器看不到
     * `wcsShift`）⇒ ② 两个公开入口**共用**本函数 ⇒ **每次运行恰好一条**（不逐 Move
     * 发）⇒ ③ **置于坐标系解析之后、任何落笔之前** ⇒ 不可表达的号**早已**报错返回
     * ⇒ **失败路径不发**（不误导）⇒ 且**不改正文**（诊断**不改** NC 文本 ⇒ P6）。
     *
     * **判据**：门面的 `wcsShift` **逐分量非零**（复用 `sShiftNonZero`，与既有「二选
     * 一」守卫**同口径**）⇒ 再按解析后的 `wcsSlot` 分流（`>= 0` ⇒ ①；`< 0` ⇒ ②）
     * ⇒ **偏置为零 ⇒ 恒 0 条**（防噪声）；**偏置非零 ⇒ 恰好 1 条**。
     */
    if (sShiftNonZero(opts->wcsShift)) {
        if (wcsSlot >= 0) {
            XnDiag_Record(XN_DIAG_WARN, XN_OK,
                          "后处理：工件坐标系偏置已烘进坐标（wcsShift 非零），"
                          "而程序又声明了工件坐标系（wcsIndex>0）⇒ 控制器侧该档位"
                          "偏置若非零 ⇒ 偏两遍 ⇒ 实际过切 ⇒ 请确认控制器侧该档位"
                          "偏置为零");
        } else {
            XnDiag_Record(XN_DIAG_WARN, XN_OK,
                          "后处理：工件坐标系偏置已烘进坐标（wcsShift 非零），"
                          "而程序未声明工件坐标系（wcsIndex<=0）⇒ 坐标系由机床当前"
                          "激活状态决定 ⇒ 请确认机床当前激活的坐标系偏置与该偏置"
                          "一致");
        }
    }
    XnEmitterOpts eo;
    memset(&eo, 0, sizeof(eo));
    eo.structSize = static_cast<int32_t>(sizeof(XnEmitterOpts));
    eo.programNo = opts->programNo;
    eo.metric = opts->metric;
    eo.decimals = opts->decimals;
    eo.modal = opts->modal;
    eo.blockJoin = opts->blockJoin;
    eo.safetyLine = opts->safetyLine;
    eo.solveIk = (machine != XN_HANDLE_NULL) ? 1 : 0;
    eo.machine = machine;
    eo.headerTpl = opts->headerTpl;
    eo.footerTpl = opts->footerTpl;
    st = XnEmitter_Begin(em, &run, &eo);
    if (!XN_SUCCEEDED(st)) {
        XnPostFault f = XN_POST_OTHER;
        (void)XnEmitter_Fault(em, &f);
        res->fault = f;
        return st;
    }
    // 逐条消费 IR（工件系 → 机床系变换在门面完成）
    int32_t nMoves = XnToolpath_Count(tp);
    for (int32_t i = 0; i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        XnStatus ms = XnToolpath_At(tp, i, &mv);
        if (!XN_SUCCEEDED(ms)) {
            res->fault = XN_POST_OTHER;
            return ms;
        }
        XnMove t = *mv;
        TransformPos(&t.pt, opts);
        TransformDir(&t.axis, opts);
        /* **按位取值**（D-109 ③）：`t` 是 IR 里的 Move 的**局部副本**，而 `XnMove`
           是**公共结构体**、宿主**可以**构造 ⇒ `kind` 属**引擎外**的值 ⇒ 越界值
           **一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷。故按整数值判 ⇒
           **判据集合一字不动**（D-102 ①：仍是"ARC / HELIX 才变换圆心"）。*/
        const int32_t kindRaw = sEnumRaw(t.kind);      // **按位取值**（不读枚举值）
        if ((kindRaw == XN_MOVE_ARC) || (kindRaw == XN_MOVE_HELIX)) {
            TransformPos(&t.center, opts);
        }
        XnStatus es = XnEmitter_Move(em, &t, i);
        if (!XN_SUCCEEDED(es)) {
            XnPostFault f = XN_POST_OTHER;
            (void)XnEmitter_Fault(em, &f);
            res->fault = f;
            return es;
        }
    }
    // 收尾
    XnEmitterStats stats;
    memset(&stats, 0, sizeof(stats));
    stats.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
    XnNcText text;
    memset(&text, 0, sizeof(text));
    text.structSize = static_cast<int32_t>(sizeof(XnNcText));
    st = XnEmitter_End(em, &stats, &text);
    if (!XN_SUCCEEDED(st)) {
        XnPostFault f = XN_POST_OTHER;
        (void)XnEmitter_Fault(em, &f);
        res->fault = f;
        return st;
    }
    /* ── **逐块元数据**（W138 / D-158 ②）────────────────────────────────────
     *
     * **在 `*res` 的提交之前**提取 ⇒ 容量不足 ⇒ `XN_OVERFLOW` + **写出需求数**
     * （两段式失败契约），而 `*res` **逐字节未改写**（失败路径不改写调用方出参：
     * 两段式契约只允许写需求数这一个出参）。
     *
     * **摘要口径转交** `XnEmitter_BlockInfo` → `XnNcWriter_BlockInfo`
     * ⇒ **不另写一套摘要逻辑**；**只读出、不改产出**（不改写任何块的 `event` /
     * `flags`，NC 文本**逐字节不变**）。
     *
     * `nOut == nullptr`（= 不取摘要；`XnPost_Run` 路径）⇒ 本段**不执行**
     * ⇒ **既有产出逐字节不变**。 */
    if (nOut != nullptr) {
        const XnStatus bs = XnEmitter_BlockInfo(em, out, cap, nOut);
        if (!XN_SUCCEEDED(bs)) {
            return bs;                        // XN_OVERFLOW（需求数已写出）
        }
    }
    res->fault = XN_POST_OK;
    res->nBlocks = stats.nBlocks;
    res->nLines = stats.nLines;
    res->nModalSaved = stats.nModalSaved;
    res->text = text.text;
    res->bytes = text.bytes;
    return XN_OK;
}

} // namespace

extern "C" XnStatus XnPost_Run(XnHandle mach, const XnToolpath* tp,
                                const XnPostOpts* opts, XnArena* arena,
                                XnPostResult* res) {
    /* **既有入口**：判据、产出、出参口径**一字未改**（W138 只把函数体搬进
     * `RunPostCore`）⇒ **零布局变化、零破坏**。 */
    return RunPostCore(mach, tp, opts, arena, res, nullptr, 0, nullptr);
}

extern "C" XnStatus XnPost_RunWithBlockInfo(XnHandle mach, const XnToolpath* tp,
                                            const XnPostOpts* opts, XnArena* arena,
                                            XnPostResult* res, struct XnNcBlockInfo* out,
                                            int32_t cap, int32_t* nOut) {
    /* **预检**（置于任何落笔之前 ⇒ 失败时 `*res` 与摘要数组**逐字节未改写**）：
     * 口径与写出器层**同款**（`XnNcWriter_BlockInfo`）：`nOut` 必填、`cap` 非负、
     * `out` 为 NULL 时 `cap` 必为 0（否则**不知道要写哪儿**）。 */
    if (nOut == nullptr) {
        return XN_BAD_PARAM;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    if ((out == nullptr) && (cap > 0)) {
        return XN_BAD_PARAM;
    }
    return RunPostCore(mach, tp, opts, arena, res, out, cap, nOut);
}

extern "C" XnStatus XnPost_WcsReconcile(XnHandle mach, const XnToolpath* tp,
                                         const XnPostOpts* opts, XnPostWcsRow* out,
                                         int32_t cap, int32_t* nOut) {
    /* ── **伴随逐档 WCS 对账表**（W300 单①；D-261 ③① 的「丙」案 ＋ 裁决⑤）──────
     *
     * **结构性根因（本仓代码的事实，不是猜测）**：
     *   * `XnPostOpts.wcsShift[3]`（程序级）与 `XnMachine.wcs.shift[3]`（机器级）
     *     **都是单值**；
     *   * `TransformPos` 把**同一个** `wcsShift` **无条件加到每一条 Move 上**
     *     （逐 Move 循环内、**不按工位分流**）
     *   ⇒ ⇒ **多工位下不存在「每档应有的偏置」这个量**
     *   ⇒ ⇒ 正确性要求「控制器该档偏置 = −S」对**所有**档同时成立
     *   ⇒ ⇒ 真正的多装夹场景（各装夹偏置不同）下**至多一个工位能对上**
     *   ⇒ ⇒ **宿主配错在 XN 侧不可见** ⇒ 本入口把 XN 侧的事实**摊开**给宿主。
     *
     * **本入口做什么**：逐档列出 ① XN **实际写出**的档位字面量、② 该刀位属第几
     * 工位、③ XN **自己知道**的偏置 ⇒ 宿主与控制器侧配置**逐档核对**。
     *
     * **本入口不做什么**（台账已裁，擅自做即越界）：
     *   * **不写偏置**（`G10` 类）——已**明确否决**（风险从宿主侧转移到引擎侧却
     *     不降低）；
     *   * **不接受**宿主给的 per-slot 期望偏置、**不做**「一致／不一致」判定
     *     ⇒ `C_k` **恒不可知** ⇒ 判定值域里**没有**任何一项能被读成「已校验通过」；
     *   * **不按装夹取宿主表**（索引错位风险：宿主表按「装夹」给、XN 按「标记出现
     *     序」取，而某装夹可能一条 Move 都不产 ⇒ 标记序 < 装夹序 ⇒ 错位时产出的是
     *     「假安全」）⇒ **押后**。
     *
     * **零行为变更**：本入口**不产出 NC 文本**、不改坐标、不写偏置、**不发诊断**
     * ⇒ 既有产出**逐字节不变**。
     */
    /* **预检**（口径与 `XnPost_RunWithBlockInfo` 同款）：`nOut` 必填、`cap` 非负、
     * `out` 为 NULL 时 `cap` 必为 0（否则**不知道要写哪儿**）。 */
    if ((tp == nullptr) || (opts == nullptr) || (nOut == nullptr)) {
        return XN_BAD_PARAM;
    }
    if (cap < 0) {
        return XN_BAD_PARAM;
    }
    if ((out == nullptr) && (cap > 0)) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnPostOpts))) {
        return XN_BAD_PARAM;
    }
    /* **机床句柄的权威性（D-12）**：`opts->machine` 为准；它为 0 时以 `mach` 为准；
     * 两者都非 0 且不相等 ⇒ 参数非法（与 `RunPostCore` **同口径**）。 */
    XnHandle machine = opts->machine;
    if (machine == XN_HANDLE_NULL) {
        machine = mach;
    } else if ((mach != XN_HANDLE_NULL) && (mach != machine)) {
        return XN_BAD_PARAM;
    }
    /* **方言表**（与 `RunPostCore` **同一条**解析路径 ⇒ 同一张表 ⇒ 同一批字面量）。 */
    const int32_t dialectRaw = sEnumRaw(opts->dialect);
    const XnDialectTable* table = nullptr;
    XnStatus st = XN_POST_DIALECT_UNKNOWN;
    if (sDialectInDomain(dialectRaw)) {
        st = XnDialect_Builtin(static_cast<XnDialect>(dialectRaw), &table);
    }
    if (!XN_SUCCEEDED(st)) {
        return XN_POST_DIALECT_UNKNOWN;
    }
    /* **非有限浮点入参一律拒绝**（D-94 第三类；与 `RunPostCore` **同码**）。 */
    if (!sPostOptsFinite(opts)) {
        return XN_BAD_PARAM;
    }
    /* **机床侧偏置**（与 `RunPostCore` **同一次** `XnMachine_Ask` ⇒ 两处判据**不会
     * 读到不同的值**；无机床 / 询问失败 ⇒ **不可知**，按"无偏置"处置——与门面的
     * **同口径**：门面的那两条「二选一」守卫同样只在**读到**机床侧属性时才判）。 */
    int32_t machShiftKnown = 0;
    if (machine != XN_HANDLE_NULL) {
        XnMachine machAttrs;
        if (XN_SUCCEEDED(XnMachine_Ask(machine, &machAttrs))) {
            machShiftKnown = sShiftNonZero(machAttrs.wcs.shift) ? 1 : 0;
            /* **「二选一」守卫**（W113' / D-157；**与门面同码**）：门面侧与机床侧的
             * 工件坐标系偏置**同时非零** ⇒ 偏两遍 ⇒ 实际过切 ⇒ 报错（不修正）。 */
            if (sShiftNonZero(opts->wcsShift) && sShiftNonZero(machAttrs.wcs.shift)) {
                return XN_BAD_PARAM;
            }
        }
    }
    /* **工位数**（与门面**同一份**计数代码 ⇒ 同一批工位 ⇒ 不会漂移）。 */
    int32_t nStation = 0;
    {
        const XnStatus cs = CountStationMarkers(tp, &nStation, nullptr);
        if (!XN_SUCCEEDED(cs)) {
            return cs;                      // 取不到条目 ⇒ 不可表达
        }
    }
    /* **档位解析**（与门面**同一口径**：`ResolveWcsSlot`；不可表达的号 ⇒
     * `XN_BAD_PARAM`，**不裁剪、不投影**）。 */
    int32_t wcsSlot = -1;
    if (!XN_SUCCEEDED(ResolveWcsSlot(opts->wcsIndex, &wcsSlot))) {
        return XN_BAD_PARAM;
    }
    /* **收窄**（与写出路径**共用** `NarrowWcsTable` ⇒ 同一批字面量 ＋ 同一批错误
     * 码；**多工位 ＋ `wcsIndex` 未解析为 slot 0 ⇒ `XN_BAD_PARAM`** 亦由此保证——
     * **不裁剪、不投影、不静默忽略用户的声明**）。 */
    XnDialectTable run;
    {
        const XnStatus nst = NarrowWcsTable(table, nStation, wcsSlot, &run);
        if (!XN_SUCCEEDED(nst)) {
            return nst;
        }
    }
    /* **门面的偏置是否已知**：`wcsShift` 全零 ⇒ 与「宿主未设」**不可区分**
     * （`XnPostOpts` 由调用方置零初始化）⇒ XN **不**把零当作已知值 ⇒
     * `xnShiftKnown = 0` ⇒ 本槽**无意义**（**不得**读成 0）。 */
    const int32_t xnShiftKnown = sShiftNonZero(opts->wcsShift) ? 1 : 0;
    /* **行数**：多工位 ⇒ 每工位一行；单工位 ⇒ **一行**（声明了哪一档／或"未声明"
     * ⇒ 由**机床当前激活**的坐标系决定 ⇒ 同样要核对 ⇒ **不**给 0 行）。 */
    const int32_t need = (nStation >= 1) ? nStation : 1;
    if (cap < need) {
        *nOut = need;                      // 两段式失败契约：溢出**必须**写需求数
        return XN_OVERFLOW;               // 对账表数组**逐字节未改写**（不截断）
    }
    if (nStation >= 1) {
        /* **多工位**：第 k 行 = 第 k 档 = 工位 k（工位序号 = `XN_LINK_STATION` 标记
         * 的出现序号 ⇒ 第 k 个标记 ⇒ 第 k 档）。 */
        const XnPostWcsVerdict verdict = (xnShiftKnown != 0)
            ? XN_POST_WCS_MULTI_SLOT_SHIFT_BAKED
            : XN_POST_WCS_MULTI_SLOT_SHIFT_PROGRAM_LEVEL;
        for (int32_t k = 0; k < nStation; ++k) {
            FillWcsRow(&out[k], k, k, 1, run.wcsWords[k], verdict, xnShiftKnown,
                        opts->wcsShift);
        }
    } else if (wcsSlot >= 0) {
        /* **单工位 ＋ 程序声明了坐标系**：那一档写在**程序头**（基准 WCS 行）。
         * **工位号 = -1**（该程序**无** `XN_LINK_STATION` 标记 ⇒ 工位不适用）。 */
        const XnPostWcsVerdict verdict = (xnShiftKnown != 0)
            ? XN_POST_WCS_CTRL_OFFSET_MUST_BE_ZERO
            : ((machShiftKnown != 0) ? XN_POST_WCS_CTRL_OFFSET_UNKNOWN
                                     : XN_POST_WCS_HOST_CHECK_REQUIRED);
        FillWcsRow(&out[0], wcsSlot, -1, 1, run.wcsWords[wcsSlot], verdict,
                    xnShiftKnown, opts->wcsShift);
    } else {
        /* **单工位 ＋ 程序未声明坐标系**：坐标系**由机床当前激活状态决定** ⇒ 该档
         * 的控制器侧偏置**不可知** ⇒ 须宿主核对（**不**臆造字面量 ⇒ 空串）。 */
        FillWcsRow(&out[0], -1, -1, 0, "", XN_POST_WCS_NOT_DECLARED, xnShiftKnown,
                    opts->wcsShift);
    }
    *nOut = need;
    return XN_OK;
}

extern "C" XnStatus XnPost_RegisterDialect(const char* name, const void* table) {
    if ((name == nullptr) || (table == nullptr)) {
        return XN_BAD_PARAM;
    }
    return XnDialect_Register(name, static_cast<const XnDialectTable*>(table));
}

extern "C" XnStatus XnPost_LoadMacro(const char* path) {
    if (path == nullptr) {
        return XN_BAD_PARAM;
    }
    // **核心零第三方依赖**（ADR-7）：核心构建不链接 Lua，宏能力优雅降级。
    // 这是冻结头 `Post.h` 明文写定的返回码（"XN_POST_DIALECT_UNKNOWN 引擎未
    // 链接 Lua（优雅降级，非致命）"），不是临时桩。
    return XN_POST_DIALECT_UNKNOWN;
}
