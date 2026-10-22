/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Project.cpp
 *  模块:   io（L12 数据交换） / project（工程文件）
 *  职责:   工程文件的写、读与自洽校验（工艺树 / 机床 / 刀具 / 刀路）
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **工程文件必须"自包含 + 可重现"**：给定一个工程文件，重建出来的刀路必
 *      须与文件里存的那条**逐位相同**（P6 确定性）。这不是"尽量一致"，而是
 *      **逐位**——工程文件是工艺资产的交付物：它要在别人的机器上、半年后复
 *      现出同一把刀。
 *
 *      **写前先自洽校验**：引用不闭合或 id 重复的工程文件写出去就是一颗"打开
 *      时才炸"的雷，故 `XnProject_Write` 在写盘前先跑一遍 `XnProject_Validate`。
 *
 *      **容差字段必须有限**（rev7；W97 第三类浮点入参审计）：`meta.chordTol` /
 *      `meta.surfTol` / `meta.geomTol` 是**冻结头里的可写字段** ⇒ 调用方**能**在
 *      写盘前把它们改成 `NaN` / `±Inf`；而 `WriteMeta` 以 `BinF64` **原样写入**
 *      ⇒ 非有限容差被**持久化**进"工艺资产的交付物"，`ReadMeta` 再**原样读回**
 *      ⇒ 又一颗"打开时才炸"的雷。故 `XnProject_Validate` 与 `XnProject_Write`
 *      **各自**拒非有限 ⇒ 报 **`XN_BAD_PARAM`**（D-102 ①：新增的非有限拒绝统一
 *      报该码；既有守卫的判据与错误码**一字未动**），**只报错、绝不修正**（不夹
 *      值、不换缺省、不静默钳制），且校验**置于任何分配与落笔之前** ⇒ 失败时
 *      `*out`（`XnBytes`）**逐字节未改写**、Arena **未分配**。⚠️ **只判非有限，
 *      不判值域**：容差为 `0` 或负值是**合法**输入（"继承缺省"由上游按 `<= 0`
 *      口径处理）⇒ 守卫**不越权**加值域判据。
 *
 *      **读回路径也拒非有限**（rev8；0.2.0 清单第 10 项前半）：机床 / 刀具 / 工序
 *      三族的浮点承载（`XnProjectMachine` / `XnProjectTool` / `XnProjectOperation`）
 *      此前**只搬运不判定**——写端以 `BinF64` **原样写入**、读端以 `RdF64`
 *      **原样读回** ⇒ 外来工程文件里的非有限浮点会**原样进入引擎**（"打开时才炸"
 *      的雷，且**没有任何告警**）。而建机期（`XnMachine_Create`）与建刀期
 *      （`XnTool_Create`）的守卫**不支配**这条路径（读回**不经过**那两道构造期
 *      守卫）⇒ 读回路径必须**自守**。
 *      ⇒ 处置：读端新增**位级**判据 `RdFiniteF64`（与 `io/cl` 同口径的
 *      `IsFiniteF64`）⇒ 非有限 ⇒ 记**内部**失败细分 `RdFault::kNonFinite` ⇒
 *      公共入口报 **`XN_BAD_PARAM`**（D-102 ①；"调用方责任"：文件里存了非有限
 *      浮点）⇒ **只报错、绝不修正**（不夹值、不换缺省、不静默钳制）；**只判非
 *      有限**（`0` 与负值合法 ⇒ 不加值域判据）；**判据在落笔之前**（先读进临时
 *      变量、判完才写目标字段）⇒ 失败时目标字段**保持原样**、`out->project`
 *      **逐字节未改写**。**既有守卫的判据与错误码一字未动**（D-102 ①：串超限
 *      仍报 `XN_IO_LIMIT`、其余解析失败仍逐字保持 `XN_IO_MALFORMED`）。
 *      ⇒ **覆盖面**（逐字段）：机床 = 运动链（关节 `dir`/`origin`/`minT`/`maxT`
 *      + 两个参考系的十二个分量）、限位（4×6 数组）、主轴 `powerKw`/`torqueNm`、
 *      工件坐标系（`frame` 十二个分量 + `shift[3]` + `rotary`）、`feedOverride`/
 *      `rapidOverride`；刀具 = 14 个 `double`；工序 = `stockAllow` + 每项参数的
 *      `num` 与 `vec[3]`（**对每一种参数类型都被读出** ⇒ "真读到的字段"）。
 *      ⇒ **不覆盖**（如实登记，不越权扩面）：**装夹族**（`XnProjectSetup` 的
 *      `stockFrame` / `stockSize` / `fixtureClearance`）与**元信息三容差**之外的
 *      其它族**维持原样**（`ReadVec3` / `ReadFrame` 的 `checkFinite` 开关在装夹
 *      路径上为**关**）——见待裁项 ⑩。
 *      ⚠️ **写端尚未对称**（**待裁项 ⑪**，**rev9 已结案**）：本波只补**读回路径**
 *      （0.2.0 清单第 10 项前半的措辞）⇒ `XnProject_Write` 仍会**原样写出**非有限
 *      的机床 / 刀具 / 工序浮点 ⇒ 引擎仍能写出"自己读不回来"的工程文件（**往返
 *      不变式的缺口**，与 W74 裁决 ① 同形）——写端补守卫属**另一处**改动（写路径），
 *      不在本波授权范围 ⇒ 如实登记，交负责人裁定。
 *      ⇒ **rev9（W106）结案**：见下方"rev9"段——同一判据搬到**校验入口** ⇒ 写端
 *      **自动对称**（`XnProject_Write` 写盘前**必先**调 `XnProject_Validate`）。
 *
 *      **写端对称 + 装夹族并入**（rev9；W106；0.2.0 清单第 10 项**后半**）：
 *      W100 已让**读回路径**拒非有限（机床 / 刀具 / 工序三族）⇒ 但**写端仍原样
 *      写出** ⇒ 引擎仍能写出"**自己读不回来**"的工程文件 ⇒ **写成功却读失败**的
 *      自相矛盾状态仍在（W74 裁决 ① 同形）。
 *      ⇒ 处置：把**同一判据**（位级 `IsFiniteF64`，与读回路径**同口径**）搬到
 *      **校验入口** `XnProject_Validate` ⇒ 因为 `XnProject_Write` **写盘前必先**
 *      调它 ⇒ **写端自动对称**（"写不进去" ⇒ 不再存在"写成功却读不回来"）。
 *      **覆盖面 = 四族**：机床（运动链 / 限位四组六元数组 / `spindle.powerKw` /
 *      `torqueNm` / `wcs.frame` / `wcs.shift` / `wcs.rotary` / `feedOverride` /
 *      `rapidOverride`）、刀具（**14 个** `double`）、工序（`stockAllow` + 每个
 *      参数的 `num` / `vec[3]`）、**装夹**（`stockFrame` / `stockSize` /
 *      `fixtureClearance`）——**装夹族**是 W100 只获授权三族时留下的尾巴，本波
 *      一并纳入 ⇒ **四族同口径**。
 *      ⇒ **只判非有限**（`0` / 负值是合法语义 ⇒ 不加值域判据）；**只报错、绝不
 *      修正**（不夹值、不换缺省、不静默钳制）；码 **`XN_BAD_PARAM`**（D-102 ①：
 *      与读回路径**同码** ⇒ 调用方"写前"与"读后"看到同一个码）；**校验置于任何
 *      落笔之前** ⇒ 失败时 `diag` / `*out` **逐字节未改写**、Arena **未分配**。
 *      ⇒ **覆盖面与读回路径逐字对齐**（否则会留下"校验放行、读端拒绝"的**往返
 *      缺口**——正是本波要关的那一类）：关节按 **6 个全量**判（写 / 读端都走
 *      6 个）、四族**全部** `double` 承载逐个判。
 *      ⇒ **读端同步**：装夹族的 `ReadSetup` 原先**只搬运不判定**
 *      （`ReadVec3` / `ReadFrame` 的 `checkFinite` 开关为**关**）⇒ 本波**一并
 *      打开** ⇒ 外来工程文件里的非有限装夹浮点**在解码阶段即被拒**（`XN_BAD_PARAM`
 *      + 可定位诊断）⇒ **四族在读 / 校验 / 写三条路径上完全同口径**。
 *      ⇒ **写端不必另加判据**：`XnProject_Write` 在**任何分配与落笔之前**调
 *      `XnProject_Validate`（本文件"写工程文件"节）⇒ 写端**继承**校验入口的
 *      拒绝 ⇒ 无需在 `WriteMachine` / `WriteTool` / `WriteOperation` / `WriteSetup`
 *      里**重复**同一判据（重复即两处口径可能分叉 ⇒ 分叉即"写成功却读失败"）。
 *
 *      **刀路以 CL 二进制形态承载**：单一序列化实现是刻意的——两套编码（工程
 *      文件一套、CL 一套）意味着"同一条刀路有两种字节表示"，而它们迟早会分叉；
 *      分叉之后"文件里的刀路"与"导出的 CL"就不再是同一条。
 *
 *      **不存绝对路径**：资源只记**相对路径 + 资源标识 + 校验和**，相对路径以
 *      工程文件所在目录为基准。**禁止**绝对路径、盘符、UNC 前缀与越界的 `..`
 *      ——导入时逐条校验并拒绝（换机台就失效的引用是"打开时才炸"的典型）。
 *
 *      **逐字段编解码**：记录体内部按本文件定义的字段顺序**逐字段显式编码**，
 *      **禁止整块 memcpy 宿主结构体**——那会把 `sizeof` 与编译器填充写进文件。
 *      字符串按 `u32 bytes` + UTF-8 字节（**不含结尾 NUL**）编码；读出时另在
 *      Arena 中补 NUL 以便按 `const char*` 使用。
 *
 *      **变长记录自带长度**：每条记录前置 `u32 bytes`，读方不靠猜即可跳过
 *      未知字段（旧记录能被新读方安全跳过），新记录不会被旧读方错位解析。
 *
 *      **段标签的编码**：容器段标签是 `u32`，而本层的段名是 **5 个大写字母**
 *      （`META` / `RESRC` / `MACH` / `TOOL` / `SETUP` / `GROUP` / `OPER` /
 *      `PATH`）。本实现用**每字符 6 bit 打包**（`A`..`Z` → 1..26，首字符在低
 *      位）把段名装进 `u32`：5 字符占 30 bit，`u32` 装得下且**可逆、无碰撞**。
 *      若改用"只取前 4 字符"，`SETUP` 与将来的 `SETU2` 就会撞车——那是一个静默
 *      的错段风险。本编码与 `Archive.cpp` 的 `ARCHM` / `PAYLD` **同规则**。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 冻结头给出了段名与"表段编码约定"，但**未给出各记录体的字段顺序与
 *         字节宽度**。本实现逐记录定义并写在本文件内（见下方各编解码函数），
 *         全部使用 `XnFormatScalar` 线型。待裁：是否提升为公共头的显式契约。
 *      ② `META` 段不是表段，本实现定义为 **64 字节定长记录**；冻结头未规定。
 *      ③ 冻结头的"单位必须是毫米与毫米/分钟"要求**恒定成立**，但 `XnUnit` 里
 *         同时存在 `XN_UNIT_MM`（0）与 `XN_UNIT_MM_MIN`（3）两个"零号"枚举值
 *         ——本实现按**枚举身份**校验（`unit` 必须是 `XN_UNIT_MM`、`feedUnit`
 *         必须是 `XN_UNIT_MM_MIN`），不按数值区间。
 *      ④ **`META` 段的 64 字节定长由**字段表结构**保证，不由常量保证**（rev3）：
 *         写端按固定字段表逐字段写（6×4 + 5×8 = 64 字节），读端逐字段读 ⇒ 定长
 *         性质由**结构**保证 ⇒ 原 `kMetaBytes = 64` 是**死常量**（clang
 *         `-Wunused-const-variable` 判红，gcc 默认不报）⇒ **已删**（"64 字节定长"
 *         这一事实仍由本节 ② 与段标题注释载明）。**观察项**（不在本轮裁决范围）：
 *         读端**不校验**段长是否恰为 64（多出的尾字节会被忽略）——严格化须改
 *         行为（拒读），已报负责人。
 *      ⑤ **`maxStringBytes` 的"宿主可收紧"契约已兑现**（rev4；负责人裁定
 *         D-115）：冻结头 `XNFormat.h:191` 承诺该字段"`<= 0` = 引擎默认
 *         4096"且"宿主可收紧"。rev3 的读端比较点用的是**本地常量**
 *         `kMaxStringBytes`（恒 4096）——归一化**算出了**宿主的值，比较点却
 *         **不吃它** ⇒ 宿主的收紧被静默忽略。rev4 把**归一化后的**
 *         `lim.maxStringBytes` 沿读取游标 `Rd` 下发到每个记录读函数 ⇒ 宿主
 *         可收紧；默认路径（4096）**逐位不变**。
 *      ⑥ **写端也施加同一上限 ⇒ 往返不变式**（rev5；负责人裁定 W74 ①）：
 *         rev4 之后**写端不施加**该上限（`BinStr` 只写长度不判上限）⇒ 宿主
 *         收紧到 8 之后**仍可写出一个自己读不回来的工程文件**（写成功 ⇒
 *         读端报 `XN_IO_MALFORMED`）——那是**自相矛盾**的状态，不是"保护"。
 *         rev5 让**写端与读端用同一份归一化后的 `lim.maxStringBytes`**
 *         （`BinBuf` 新增 `maxStringBytes` 字段；`BinInit` 新增一个参数）⇒
 *         **引擎写出的文件，引擎必然读得回来**。
 *         ⚠️ **默认路径行为确实变了**（这是裁决要的效果，不是意外）：默认
 *         `maxStringBytes = 4096` ⇒ 超过 4096 字节的串从"写得进"变成"写不进"。
 *      ⑦ **"字符串超限"与"格式非法"分报**（rev5；负责人裁定 W74 ②）：超限
 *         **不是**文件损坏——宿主收紧了自己配的上限却被告知"文件损坏"会
 *         **误诊**。rev4 的记录层读函数是 `bool` 粒度 ⇒ "串超长"与"结构
 *         非法"同报 `XN_IO_MALFORMED`。rev5 给读取游标 `Rd` 加一个**内部**
 *         失败细分（`RdFault`）⇒ "串超长"报 **`XN_IO_LIMIT`**，**其余解析
 *         失败仍逐字保持 `XN_IO_MALFORMED`**。记录层读函数是**内部**函数
 *         （`static`）⇒ **不涉及任何公共 ABI**。
 *      ⑧ **校验入口也施加 `maxStringBytes` ⇒ 串超长可定位**（rev6；D-122 ② 的
 *         "能做的部分"）：`XnProject_Validate` **读**字符串 ⇒ 施加**同一份**归一
 *         化上限（与写端/读端同源）⇒ 报得出**是哪一条**（表 + 字段在消息里、记
 *         录下标在 `diag.index`、记录 id 在 `diag.objectId`），错误码
 *         **`XN_IO_LIMIT`**（与 ⑨ 同口径：超限不是格式错）。⚠️ **读端仍拿不到**
 *         该定位（解码阶段就拒了超长串 ⇒ **解码先于校验**）⇒ 读端粒度不变。
 *      ⑨ **`XnProject_Validate` 的 `@return` 散文未列 `XN_BAD_PARAM`**（rev7）：
 *         `include/XN/IO/Project.h:382-383` 的 `@return` 只写"自洽返回 `XN_OK`；
 *         否则返回 `XN_IO_MALFORMED` 或 `XN_IO_LIMIT`"，而同一块的 `@retval`
 *         （`:384`）**已列** `XN_BAD_PARAM`；实现自骨架期起就在入口判空时返回
 *         该码 ⇒ **散文与实现本就有偏差**（与同头 `:389-390` 登记的既有偏差
 *         同形）。本波新增的非有限拒绝沿用**同一码**（`@retval` 已覆盖 ⇒ 契约侧
 *         **无需改动**）⇒ **公共头 `@return` 措辞待裁**（公共头**冻结**，不可改）。
 *      ⑩ **装夹族（`XnProjectSetup`）的浮点承载仍未判**（rev8，**rev9 已结案**）：
 *         `stockFrame` / `stockSize` / `fixtureClearance` 仍**原样搬运**
 *         （`ReadVec3` / `ReadFrame` 的 `checkFinite` 开关在装夹路径上为**关**）
 *         ⇒ 外来工程文件里的非有限装夹浮点仍会进引擎。**W100 只授权三族**（机床 /
 *         刀具 / 工序）⇒ 不越权扩面 ⇒ 登记**待裁**（建议与 ⑪ 一并补齐）。
 *         ⇒ **rev9（W106）结案**：**装夹族**已并入本波（校验入口四族同判据 +
 *         `ReadSetup` 的 `checkFinite` 打开）⇒ 外来文件的非有限装夹浮点**在解码
 *         阶段即被拒**（`XN_BAD_PARAM`）。
 *      ⑪ **写端未对称**（rev8，**rev9 已结案**）：`WriteMachine` / `WriteTool` /
 *         `WriteOperation` / `WriteParam` 仍以 `BinF64` **原样写出**非有限值 ⇒
 *         引擎能写出"自己读不回来"的工程文件（**往返不变式的缺口**；与 W74 裁决 ①
 *         同形）。W100 只补**读回路径** ⇒ 登记**待裁**（建议在写端或
 *         `XnProject_Validate` 补同一判据，使两端同源）。
 *         ⇒ **rev9（W106）结案**：按该建议在 **`XnProject_Validate`** 补同一判据
 *         （**校验入口** ⇒ 写端**自动对称**，不必在写路径上重复判据）⇒ 往返还
 *         不变式**闭合**。
 *      ⑫ **`XnProject_Read` 的 `@retval XN_BAD_PARAM` 未列新触发条件**（rev8）：
 *         公共头 `include/XN/IO/Project.h:372` 已列 `XN_BAD_PARAM`（"参数非法或
 *         `structSize` 不符"）⇒ **错误码未新增**（契约侧**不破**），但本波新增
 *         了**触发条件**（记录里的非有限实数）⇒ 与 D-122 ① 同形 ⇒ 公共头**冻结**
 *         ⇒ 登记**待裁**（负责人可在收口批补纯注释：零 ABI）。
 *      ⑬ **四族非有限拒绝"失败时不填诊断"**（rev9；**本波的裁决点**）：新守卫
 *         **置于任何落笔之前**（早于 `SetDiag`）⇒ 失败时 `diag` **逐字节未改写**
 *         （铁律 ①"失败路径不改写调用方出参"的字面口径）⇒ 代价是**调用方拿不到
 *         "是哪一族 / 哪一条 / 哪个字段"**（错误码 `XN_BAD_PARAM` 是唯一的信号）。
 *         ⚠️ **与 rev7 的容差守卫不一致**：容差非有限**会**填诊断（消息
 *         `meta.chordTol 非有限` 等）⇒ 同一入口内两种非有限拒绝的**诊断行为
 *         不同**。**取舍理由**：本波的任务书明写"失败时 `diag`/出参**逐字节未
 *         改写**"⇒ 按字面执行 ⇒ 把"要不要填诊断"登记为**待裁**：若负责人要求
 *         统一为"填诊断"，改法是**一处一行**（在新守卫的 `return XN_BAD_PARAM`
 *         前加 `SetDiag(diag, XN_IOFAULT_MALFORMED, …, …, 消息)`），四族的族名 /
 *         记录下标已由 `FirstNonFinite*` 的返回值备好（当前**未使用**，故编译期
 *         无告警）。零公共头改动、零 ABI 变化。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、math/pos、tool/tool、machine/machine、
 *           setup/setup、io/xnformat、io/cl
 *  导出:   XnProject_Write、XnProject_Read、XnProject_Validate
 *  不变量: 文件内 id 全局唯一；引用（机床/零件/组/刀具/几何）全部闭合；
 *          每个有刀路的工序在 `XnProjectPath` 中恰有一条对应记录；
 *          资源相对路径不含绝对路径、盘符、UNC 前缀与越界 `..`
 *  线程:   immutable（纯编解码与校验，无状态）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-22  rev12 **W235：引用闭合检查由 O(n²) 改 O(n)**（性能债 N-05 的
 *                    **残余二次项**）——旧代码用 `ContainsId`（**线性扫描**）判
 *                    "这个 id 在不在表里"，而"**每条 X 都要问一次表 Y**"的引用
 *                    闭合检查因此是 `|X| × |Y|` 的**二次项**：最贵的一处是
 *                    **刀路引用的工序**（`ContainsId(operations, …)` 被**每条
 *                    刀路**调用 ⇒ 每条刀路都把整张工序表扫一遍 ⇒ ≈0.5·n² 次
 *                    内层迭代）。⇒ 改为**一次建索引、多处复用**的**私有**开放
 *                    寻址 id 索引（**按需建**：第一次用到某族时才建那张表）。
 *                    ⇒ 校验阶段的二次项消失。
 *                    ⚠️ **诊断逐位不变**：索引判的与旧 `ContainsId` **同一件事**
 *                    （`∃ i: items[i].id == id`）⇒ 判定结果逐位相同 ⇒ **报出的
 *                    下标 / 对象 id / 消息文本 / 错误码一字不变**；**检查顺序
 *                    一字未动** ⇒ 多个错误并存时先报哪一个也逐位相同。
 *                    ⚠️ **暂存不经调用方的 Arena**（自带**私有** Arena ⇒ 宿主
 *                    不可见、用完即销）⇒ 失败路径"调用方的 Arena **未分配**"仍
 *                    成立；私有 Arena 分配失败 ⇒ 退回**旧的精确线性扫描**
 *                    （`ContainsId` 逐字复用 ⇒ 结果逐位相同、**不新增错误码**）。
 *                    **确定性（P6）**：混合函数定值、无随机种子与地址参与、表不按
 *                    迭代序遍历 ⇒ 同一输入两次跑逐位相同。
 *                    零公共头改动、零 ABI 变化。
 *      2026-10-22  rev11 **W232：重复 id 校验由 O(n²) 改 O(n)**（性能债 N-05 的
 *                    **主修法**）——`FindDuplicateId`（六族 id 唯一）与刀路的
 *                    "一个工序至多一条刀路"两处**双层扫描**改为**单遍扫描** +
 *                    **私有暂存**的开放寻址表（线性探测；装载率 ≤ 0.5）。
 *                    ⇒ 时间 **O(n²) → O(n)**（额外空间 O(n)）。
 *                    ⚠️ **报出的重复下标逐位不变**：新旧语义**恒等**（旧扫描报
 *                    "最早的、后面还有同键的那一条" = 该键的**首次**出现下标；
 *                    新扫描取全部重复键的首次出现下标的最小值 ⇒ 恒等）⇒ 诊断
 *                    文本 / 错误码 / `diag.index` / `diag.objectId` **一字不变**。
 *                    ⚠️ **暂存不经调用方的 Arena**（自带**私有** Arena ⇒ 宿主不可见）
 *                    ⇒ 失败路径"调用方的 Arena **未分配**"仍成立；私有 Arena 分配
 *                    失败 ⇒ 退回**旧 O(n²) 精确扫描**（结果逐位相同）。
 *                    **确定性（P6）**：混合函数定值、无随机种子与地址参与、表不按
 *                    迭代序遍历 ⇒ 同一输入两次跑逐位相同。
 *                    零公共头改动、零 ABI 变化。
 *      2026-10-21  rev10 **W198：清掉工程文件读写路径上的**枚举直读与直转**
 *                    （D-109 ③）**——`XnProjectMeta` / `XnProjectTool` /
 *                    `XnProjectSetup` / `XnJoint` / `XnKinChain` 都是**公共结构体**
 *                    ⇒ 宿主**可构造** ⇒ 其枚举字段属**引擎外**的值 ⇒ 越界值
 *                    **一读即 UB**；**反向**也成立：**把一个值域外的整数转成枚举**
 *                    （`static_cast<Enum>(raw)`）**同样是 UB** ⇒ **工程文件里的
 *                    一个字节**就能触发。处置：① 新增本 TU 的 `sEnumRaw`（**读**）
 *                    与 `sEnumFromRaw`（**写**，**不做枚举转换**）；② 写端的
 *                    **7** 处 `static_cast<int32_t>(field)` 改 `sEnumRaw(field)`；
 *                    ③ 读端的 **7** 处 `static_cast<Enum>(raw)` 改
 *                    `sEnumFromRaw(field, raw)`（**按位写入**原始整数）；④ 单位与
 *                    工序参数类型的**判定**改**按位取值**。**值域集合、拒绝集合与
 *                    错误码一字未动**（D-102 ①：单位仍只放行 `XN_UNIT_MM` +
 *                    `XN_UNIT_MM_MIN`、仍报 `XN_IO_MALFORMED`）⇒ **合法路径逐位
 *                    不变**。**零 ABI**：公共头**一字未动**。
 *      2026-10-20  rev9  0.2.0 清单第 10 项（后半）：**写端对称**——把 W100 的
 *                    **读回路径**非有限判据搬到**校验入口** `XnProject_Validate`
 *                    （**四族**：机床 / 刀具 / 工序 / **装夹**；位级 `IsFiniteF64`，
 *                    与读回路径**同口径**）⇒ 非有限 ⇒ **`XN_BAD_PARAM`**（与读回
 *                    路径**同码**）；**只判非有限**（`0` 与负值合法）；**只报错、
 *                    绝不修正**；**校验置于任何落笔之前** ⇒ 失败时 `diag` / `*out`
 *                    **逐字节未改写**、Arena **未分配**。`XnProject_Write` 写盘前
 *                    **必先**调校验入口 ⇒ **写端自动对称** ⇒ "写成功却读不回来"的
 *                    状态**不再存在**（W100 待裁项 ⑩ / ⑪ **结案**）。**读端同步**：
 *                    `ReadSetup` 的 `checkFinite` 打开 ⇒ **装夹族**在解码阶段即拒
 *                    ⇒ 四族在读 / 校验 / 写三条路径上**同口径**。既有守卫的判据
 *                    与错误码**一字未动**。零公共头改动、零 ABI 变化。
 *      2026-10-20  rev8  0.2.0 清单第 10 项（前半）：**读回路径**补**非有限拒绝**
 *                    ——机床 / 刀具 / 工序三族的浮点承载（`XnProjectMachine` /
 *                    `XnProjectTool` / `XnProjectOperation`）在**读端**一律判
 *                    非有限（位级 `IsFiniteF64`，与 `io/cl` 同口径）⇒ 非有限 ⇒
 *                    **`XN_BAD_PARAM`**（D-102 ①；"调用方责任"：文件里存了非有限
 *                    浮点）⇒ **只报错、绝不修正**；**只判非有限**（`0` 与负值
 *                    合法）；**判据在落笔之前**（临时变量 ⇒ 目标字段保持原样）
 *                    ⇒ 失败时 `out->project` **逐字节未改写**。既有守卫的判据
 *                    与错误码**一字未动**（串超限仍 `XN_IO_LIMIT`、其余解析失败
 *                    仍 `XN_IO_MALFORMED`）。零公共头改动、零 ABI 变化。
 *      2026-10-20  rev7  W97（第三类浮点入参审计）：`meta.chordTol` /
 *                    `meta.surfTol` / `meta.geomTol` 补**非有限拒绝**——校验
 *                    入口与写入口**各自独立**调用同一判据（`FirstNonFiniteTol`，
 *                    位级 `IsFiniteF64`，与 `io/cl` 同口径）⇒ 非有限 ⇒
 *                    **`XN_BAD_PARAM`**（D-102 ①）；**只报错、绝不修正**；
 *                    **只判非有限**（`0` 与负值合法）；校验**置于任何分配与落笔
 *                    之前** ⇒ 失败时出参**逐字节未改写**、Arena **未分配**。
 *                    零公共头改动、零 ABI 变化。
 *      2026-10-20  rev6  W77（D-122 ② 的"能做的部分"）：`XnProject_Validate`
 *                    施加 `maxStringBytes` ⇒ 串超长**可定位**；码 **`XN_IO_LIMIT`**。
 *      2026-10-20  rev5  W74 裁决①②：① **写端施加 `maxStringBytes`**（往返
 *                    不变式：`BinBuf` 新增 `maxStringBytes` 字段；`BinInit`
 *                    新增一个参数；`BinStr` 在**写任何字节之前**判上限 ⇒
 *                    超限报 `XN_IO_LIMIT`；入参 `limits` 不被就地改写）；
 *                    ② **"字符串超限"报 `XN_IO_LIMIT`**（读取游标 `Rd` 新增
 *                    **内部**失败细分 `RdFault` ⇒ 记录层读函数可区分"超限"
 *                    与"格式错"；**其余解析失败仍逐字保持 `XN_IO_MALFORMED`**）。
 *                    零公共头改动、零 ABI 变化。
 *      2026-10-20  rev4  兑现 `maxStringBytes` 的"宿主可收紧"契约（D-115）：
 *                    读端的单字符串上限比较点从**本地常量** `kMaxStringBytes`
 *                    改为**归一化后的** `lim.maxStringBytes`——沿读取游标 `Rd`
 *                    下发（`Rd` 新增 `maxStringBytes` 字段；`ReadTable` /
 *                    `ReadMeta` 各增一个参数；7 个表段读入口同步传
 *                    `lim.maxStringBytes`）⇒ 宿主的收紧生效。默认路径
 *                    （4096）**逐位不变**；入参 `limits` **不被就地改写**
 *                    （归一化只产生局部副本）。
 *      2026-10-20  rev3  删死常量 `kMetaBytes`（`META` 段的 64 字节定长由字段表
 *                    结构保证，不靠常量；clang 构型暴露，gcc 不报）——零行为变更。
 *      2026-10-20  rev2  补记**段标签编码**（6 bit/字符打包，与 `Archive.cpp`
 *                    同规则）——rev1 只写了实现，未在文件头说明该编码为何不用
 *                    "只取前 4 字符"。
 *      2026-10-20  rev1  初版（W25 实现组：L12 工程文件实现）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"
#include "XN/Tool/Tool.h"
#include "XN/Machine/Machine.h"
#include "XN/Setup/Setup.h"
#include "XN/IO/XNFormat.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"

#include <stdint.h>
#include <string.h>

namespace {

// ── 枚举的**按位**读写（**读枚举判越界本身就是 UB**，D-109 ③）────────────────
//
// 枚举的值域只含它列出的那几个值；调用方（或**工程文件里的字节**）塞进来的越界值
// 使该对象的值落在值域之外 ⇒ **读取它**即 UB ⇒ "先读再判"的守卫**自身**成了缺陷。
// `memcpy` 只拷**对象表示**（字节），**不做枚举转换** ⇒ 对越界值安全；形参取
// **const 引用** ⇒ 不在调用点触发 lvalue-to-rvalue 转换。
// ⚠️ **两个方向都要**：`sEnumRaw`（**读**）与 `sEnumFromRaw`（**写**）——
// **把一个值域外的整数转成枚举同样是 UB**（C++17）⇒ 读端拿到越界整数后，
// **不得**用 `static_cast<Enum>(raw)` 写回枚举字段。

/// 按位取出枚举的整数值（**不读枚举值** ⇒ 对越界值安全）。
template <typename E>
int32_t sEnumRaw(const E& e)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    int32_t raw = 0;
    memcpy(&raw, &e, sizeof(raw));
    return raw;
}

/// 把**整数值**写回枚举字段（**不做枚举转换** ⇒ 对越界值安全）。
template <typename E>
void sEnumFromRaw(E& dst, int32_t raw)
{
    static_assert(sizeof(E) == sizeof(int32_t), "枚举底层宽度须为 4 字节");
    memcpy(&dst, &raw, sizeof(raw));
}

// ── 常量（格式事实）────────────────────────────────────────────────────────
constexpr int32_t kAlign = 8;             ///< 8 字节对齐
constexpr int32_t kProjectMajor = 1;      ///< 工程文件主版本
constexpr int32_t kProjectMinor = 0;      ///< 工程文件次版本
constexpr int64_t kDefaultMaxBytes = 2147483648LL;  ///< 整文件上限 2 GiB
constexpr int32_t kDefaultMaxSections = 4096;         ///< 段数上限
constexpr int32_t kMaxStringBytes = 4096;             ///< 单字符串字节上限
constexpr int32_t kMaxJoints = 6;                     ///< 运动链关节数上限

/// 段名打包：每字符 6 bit（`A`..`Z` → 1..26），首字符在低位。
constexpr uint32_t TagFromName(const char* name) {
    uint32_t tag = 0;
    for (int32_t i = 0; i < 5; ++i) {
        const char ch = name[i];
        const uint32_t v = (ch >= 'A' && ch <= 'Z')
                               ? static_cast<uint32_t>(ch - 'A' + 1)
                               : 0u;
        tag |= v << (6 * i);
    }
    return tag;
}

constexpr uint32_t kTagMeta   = TagFromName("META");    ///< 元信息段
constexpr uint32_t kTagResrc  = TagFromName("RESRC");   ///< 资源表段
constexpr uint32_t kTagMach   = TagFromName("MACH");    ///< 机床表段
constexpr uint32_t kTagTool   = TagFromName("TOOL");    ///< 刀具表段
constexpr uint32_t kTagSetup  = TagFromName("SETUP");   ///< 装夹表段
constexpr uint32_t kTagGroup  = TagFromName("GROUP");   ///< 工序组表段
constexpr uint32_t kTagOper   = TagFromName("OPER");    ///< 工序表段
constexpr uint32_t kTagPath   = TagFromName("PATH");    ///< 刀路表段

// ── 显式小端存取（与容器字节序一致；不整块拷贝宿主结构体）────────────────
void PutLe32(uint8_t* dst, uint32_t v) {
    dst[0] = static_cast<uint8_t>(v & 0xFFu);
    dst[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    dst[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    dst[3] = static_cast<uint8_t>((v >> 24) & 0xFFu);
}

void PutLe64(uint8_t* dst, uint64_t v) {
    for (int32_t b = 0; b < 8; ++b) {
        dst[b] = static_cast<uint8_t>((v >> (8 * b)) & 0xFFu);
    }
}

void PutLeF64(uint8_t* dst, double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    PutLe64(dst, bits);
}

uint32_t GetLe32(const uint8_t* src) {
    return static_cast<uint32_t>(src[0]) | (static_cast<uint32_t>(src[1]) << 8) |
           (static_cast<uint32_t>(src[2]) << 16) | (static_cast<uint32_t>(src[3]) << 24);
}

uint64_t GetLe64(const uint8_t* src) {
    uint64_t v = 0;
    for (int32_t b = 0; b < 8; ++b) {
        v |= static_cast<uint64_t>(src[b]) << (8 * b);
    }
    return v;
}

double GetLeF64(const uint8_t* src) {
    const uint64_t bits = GetLe64(src);
    double v = 0.0;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

/// 位级有限性判据（**不依赖数学库**：按 IEEE-754 指数位判，与 `io/cl` 同口径）。
///
/// @param[in] v 待判实数。
/// @return 非 0 = 有限（`NaN` / `±Inf` 返回 0）。
///
/// @note **为什么不写 `v == v` 或与无穷比较**：前者对 `NaN` 为假但对 `±Inf` 为真，
///       后者要引入无穷常量 ⇒ 两条都判不准"有限"；按指数位判是**唯一**同时正确
///       覆盖 `NaN` 与 `±Inf` 的口径（指数全 1 ⇒ `NaN` 或无穷）。
bool IsFiniteF64(double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    return ((bits >> 52) & 0x7FFu) != 0x7FFu;
}

/// 取"第一个非有限容差"的下标（`chordTol` / `surfTol` / `geomTol`）。
///
/// @param[in] m 工程元信息（**只读**）。
/// @return 0 = `chordTol`、1 = `surfTol`、2 = `geomTol`、-1 = 三个**全部有限**。
///
/// @note **只判非有限**：容差为 `0` 或负值是**合法**输入（"继承缺省"由上游按
///       `<= 0` 口径处理）⇒ 本判据**不越权**加值域判据（D-102 ①：既有守卫的判据
///       一字不动；新增的只判非有限）。
int32_t FirstNonFiniteTol(const XnProjectMeta* m) {
    if (!IsFiniteF64(m->chordTol)) { return 0; }
    if (!IsFiniteF64(m->surfTol)) { return 1; }
    if (!IsFiniteF64(m->geomTol)) { return 2; }
    return -1;
}

/// 三个容差的诊断消息（**静态字面量**；下标与 FirstNonFiniteTol 的返回值对应）。
const char* const kNonFiniteTolMsg[3] = {
    "meta.chordTol 非有限",   ///< `chordTol`（离散公差，mm）
    "meta.surfTol 非有限",    ///< `surfTol`（表面质量公差，mm）
    "meta.geomTol 非有限",    ///< `geomTol`（几何容差，mm）
};

/// 引擎默认上限（宿主只能收紧）。
XnFormatLimits DefaultLimits() {
    XnFormatLimits lim;
    memset(&lim, 0, sizeof(lim));
    lim.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));
    lim.maxBytes = kDefaultMaxBytes;
    lim.maxSectionBytes = 1073741824LL;
    lim.maxSections = kDefaultMaxSections;
    lim.maxRecords = 100000000;
    lim.maxDepth = 64;
    lim.maxStringBytes = kMaxStringBytes;
    return lim;
}

/// 逐字段取 `min(宿主值, 引擎默认)`。
XnFormatLimits ResolveLimits(const XnFormatLimits* in) {
    XnFormatLimits out = DefaultLimits();
    if (in == nullptr) {
        return out;
    }
    if (in->maxBytes > 0 && in->maxBytes < out.maxBytes) { out.maxBytes = in->maxBytes; }
    if (in->maxSectionBytes > 0 && in->maxSectionBytes < out.maxSectionBytes) {
        out.maxSectionBytes = in->maxSectionBytes;
    }
    if (in->maxSections > 0 && in->maxSections < out.maxSections) {
        out.maxSections = in->maxSections;
    }
    if (in->maxRecords > 0 && in->maxRecords < out.maxRecords) {
        out.maxRecords = in->maxRecords;
    }
    if (in->maxStringBytes > 0 && in->maxStringBytes < out.maxStringBytes) {
        out.maxStringBytes = in->maxStringBytes;
    }
    return out;
}

// ── 二进制构建器（Arena 分配；**分配前**对上限）──────────────────────────
struct BinBuf {
    XnArena* arena;    ///< 所属 Arena
    uint8_t* data;     ///< 缓冲首地址（Arena 内分配）
    int64_t  bytes;    ///< 已写字节数
    int64_t  capacity; ///< 缓冲容量
    int64_t  limit;    ///< 字节上限
    /// 单字符串字节上限（**归一化后的** `lim.maxStringBytes`；与读端**同一份**）。
    ///
    /// ⚠️ **写端与读端必须同源**（W74 裁决 ①）：写端不判上限 ⇒ 宿主收紧后仍
    /// 可写出**读不回来**的工程文件 ⇒ "写成功 ⇒ 读失败"是**自相矛盾**的状态。
    /// 本字段与读端游标 `Rd::maxStringBytes` 取自**同一次** `ResolveLimits`
    /// ⇒ **写端放行的串，读端一定放行**（往返不变式）。
    int32_t maxStringBytes;
};

/// 预留容量。
XnStatus BinReserve(BinBuf* bb, int64_t need) {
    if (need < 0) {
        return XN_BAD_PARAM;
    }
    if (need > bb->limit) {
        return XN_IO_LIMIT;
    }
    if (bb->data != nullptr && bb->capacity >= need) {
        return XN_OK;
    }
    int64_t cap = (bb->capacity > 0) ? bb->capacity : 1024;
    while (cap < need) {
        if (cap > bb->limit / 2) {
            cap = bb->limit;
            break;
        }
        cap *= 2;
    }
    if (cap > bb->limit) {
        cap = bb->limit;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(bb->arena, cap, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (bb->bytes > 0) {
        memcpy(raw, bb->data, static_cast<size_t>(bb->bytes));
    }
    bb->data = static_cast<uint8_t*>(raw);
    bb->capacity = cap;
    return XN_OK;
}

/// 初始化构建器。
///
/// @param[in] maxStringBytes 单字符串字节上限（**归一化后的**
///        `lim.maxStringBytes`；`<= 0` ⇒ 用引擎默认 4096）。
/// @note 该上限与读端游标 `Rd::maxStringBytes` **同源**（同一次
///       `ResolveLimits`）⇒ 往返不变式（W74 裁决 ①）。
XnStatus BinInit(BinBuf* bb, XnArena* arena, int64_t limit, int32_t maxStringBytes) {
    bb->arena = arena;
    bb->data = nullptr;
    bb->bytes = 0;
    bb->capacity = 0;
    bb->limit = (limit > 0) ? limit : kDefaultMaxBytes;
    bb->maxStringBytes = (maxStringBytes > 0) ? maxStringBytes : kMaxStringBytes;
    return BinReserve(bb, 1);
}

/// 追加字节。
XnStatus BinAppend(BinBuf* bb, const void* src, int64_t len) {
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    const XnStatus st = BinReserve(bb, bb->bytes + len);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (len > 0) {
        memcpy(bb->data + bb->bytes, src, static_cast<size_t>(len));
    }
    bb->bytes += len;
    return XN_OK;
}

/// 追加 `u32`。
XnStatus BinU32(BinBuf* bb, uint32_t v) {
    uint8_t tmp[4];
    PutLe32(tmp, v);
    return BinAppend(bb, tmp, 4);
}

/// 追加 `i32`。
XnStatus BinI32(BinBuf* bb, int32_t v) {
    return BinU32(bb, static_cast<uint32_t>(v));
}

/// 追加 `i64`。
XnStatus BinI64(BinBuf* bb, int64_t v) {
    uint8_t tmp[8];
    PutLe64(tmp, static_cast<uint64_t>(v));
    return BinAppend(bb, tmp, 8);
}

/// 追加 `u64`。
XnStatus BinU64(BinBuf* bb, uint64_t v) {
    uint8_t tmp[8];
    PutLe64(tmp, v);
    return BinAppend(bb, tmp, 8);
}

/// 追加 `f64`（IEEE-754 binary64）。
XnStatus BinF64(BinBuf* bb, double v) {
    uint8_t tmp[8];
    PutLeF64(tmp, v);
    return BinAppend(bb, tmp, 8);
}

/// 追加字符串（`u32 bytes` + UTF-8 字节；**不含结尾 NUL**）。
///
/// @note **单字符串上限在写端同样施加**（W74 裁决 ①）：写端与读端用**同一份**
///       归一化后的 `lim.maxStringBytes` ⇒ **引擎写出的文件，引擎必然读得回来**
///       （往返不变式）。超限 ⇒ `XN_IO_LIMIT`（**超限不是格式错**；与读端
///       裁决 ② 同口径），且判据在**写任何字节之前** ⇒ 缓冲不被写脏。
/// @note 判据用 `strlen` 的字节数（UTF-8 字节数）⇒ 与读端的长度前缀同一度量。
XnStatus BinStr(BinBuf* bb, const char* s) {
    const int64_t len = (s == nullptr) ? 0 : static_cast<int64_t>(strlen(s));
    if (len > static_cast<int64_t>(bb->maxStringBytes)) {
        return XN_IO_LIMIT;
    }
    XnStatus st = BinU32(bb, static_cast<uint32_t>(len));
    if (!XN_SUCCEEDED(st) || len == 0) {
        return st;
    }
    return BinAppend(bb, s, len);
}

/// 回填 `u32`（用于记录长度前缀）。
void BinPatch32(BinBuf* bb, int64_t at, uint32_t v) { PutLe32(bb->data + at, v); }

// ── 读取游标（**只读**；越界即失败，不改写调用方出参）────────────────────

/// 读取游标的**失败细分**（**内部**；W74 裁决 ②）。
///
/// @note **为什么需要它**：记录层读函数是 `bool` 粒度 ⇒ "字符串超限"与"结构
///       非法"原本同报 `XN_IO_MALFORMED`。但**超限不是文件损坏**——宿主收紧了
///       自己配的 `maxStringBytes` 却被告知"文件损坏"会**误诊**。本枚举让内部
///       读函数能区分二者 ⇒ 公共入口把"超限"映射成 `XN_IO_LIMIT`，**其余解析
///       失败仍逐字保持 `XN_IO_MALFORMED`**。
/// @note 本枚举是**实现内部**的（记录层读函数皆为 `static`）⇒ **不涉及任何
///       公共 ABI**（D-115：冻结头承诺即契约）。
enum class RdFault {
    kNone = 0,      ///< 无失败
    kMalformed = 1, ///< 格式非法（字段越界 / 记录非法 / Arena 不足）
    kLimit = 2,     ///< 超出安全上限（**单字符串字节数**）
    kNonFinite = 3  ///< **非有限实数**（`NaN` / `±Inf`；调用方责任：文件里存了它）
};

struct Rd {
    const uint8_t* data;  ///< 段字节（借用视图）
    int64_t size;         ///< 段字节数
    int64_t pos;          ///< 当前游标
    /// 单字符串字节上限（**归一化后的** `lim.maxStringBytes`；`XNFormat.h:191`）。
    /// ⚠️ **每个构造点必须显式给值**：留 0 会拒掉一切非空串（⇒ 立刻可见的
    /// 失败，而不是静默放宽）。
    int32_t maxStringBytes;
    /// 失败细分（**最后一次失败的原因**；`kNone` = 无失败）。
    RdFault fault;
};

/// 取 `u32`。
bool RdU32(Rd* r, uint32_t* v) {
    if (r->pos < 0 || r->pos > r->size - 4) {
        return false;
    }
    *v = GetLe32(r->data + r->pos);
    r->pos += 4;
    return true;
}

/// 取 `i32`。
bool RdI32(Rd* r, int32_t* v) {
    uint32_t u = 0;
    if (!RdU32(r, &u)) {
        return false;
    }
    *v = static_cast<int32_t>(u);
    return true;
}

/// 取 `i64`。
bool RdI64(Rd* r, int64_t* v) {
    if (r->pos < 0 || r->pos > r->size - 8) {
        return false;
    }
    *v = static_cast<int64_t>(GetLe64(r->data + r->pos));
    r->pos += 8;
    return true;
}

/// 取 `u64`。
bool RdU64(Rd* r, uint64_t* v) {
    if (r->pos < 0 || r->pos > r->size - 8) {
        return false;
    }
    *v = GetLe64(r->data + r->pos);
    r->pos += 8;
    return true;
}

/// 取 `f64`。
bool RdF64(Rd* r, double* v) {
    if (r->pos < 0 || r->pos > r->size - 8) {
        return false;
    }
    *v = GetLeF64(r->data + r->pos);
    r->pos += 8;
    return true;
}

/// 取 `f64` 并**判非有限**（`NaN` / `±Inf` ⇒ 失败）。
///
/// @param[in]  r 读取游标。
/// @param[out] v 接收实数（**只在有限时才写**）。
/// @return 非 0 = 读出且有限；0 = 读失败（`r->fault` = `kMalformed`）或
///         **值非有限**（`r->fault` = `kNonFinite`）。
///
/// @note **只报错、绝不修正**（不夹值、不换缺省、不静默钳制）：非有限值**不写**
///       `*v` ⇒ 目标字段**保持原样**（"落笔之前"拒绝 ⇒ 失败时**出参逐字节未改写**）。
/// @note **只判非有限**：值域（`v <= 0` 之类）是**合法**语义（"继承缺省"由上游按
///       `<= 0` 口径处理）⇒ 本判据**不越权**加值域判据（D-102 ①）。
/// @note 判据用**位级** `IsFiniteF64`（按 IEEE-754 指数位判；与 `io/cl` 同口径）
///       ⇒ 不依赖数学库、也不引入无穷常量。
bool RdFiniteF64(Rd* r, double* v) {
    double tmp = 0.0;
    if (!RdF64(r, &tmp)) {
        return false;
    }
    if (!IsFiniteF64(tmp)) {
        r->fault = RdFault::kNonFinite;
        return false;
    }
    *v = tmp;
    return true;
}

/// 取字符串（`u32 bytes` + UTF-8；读出时在 Arena 中补 NUL 结尾）。
///
/// @note **失败细分**（W74 裁决 ②）："串超长"记 `RdFault::kLimit`（⇒ 公共入口
///       报 `XN_IO_LIMIT`）；**其余失败一律记 `RdFault::kMalformed`**（⇒ 公共
///       入口仍报 `XN_IO_MALFORMED`，**一个字都不许变**）。含 Arena 分配失败
///       ——它的既有行为就是 `XN_IO_MALFORMED`，本轮**不动**。
bool RdStr(Rd* r, XnArena* arena, const char** out) {
    uint32_t len = 0;
    if (!RdU32(r, &len)) {
        r->fault = RdFault::kMalformed;
        return false;
    }
    // 单字符串字节上限（`XNFormat.h:191`）：用**归一化后的**上限
    // （`lim.maxStringBytes`）⇒ 宿主可收紧；rev4 前这里用的是**本地常量**
    // `kMaxStringBytes`（恒 4096）⇒ 宿主的收紧被静默忽略。
    if (len > static_cast<uint32_t>(r->maxStringBytes)) {
        r->fault = RdFault::kLimit;  // **超限**（不是格式错）
        return false;
    }
    if (r->pos < 0 || r->pos > r->size - static_cast<int64_t>(len)) {
        r->fault = RdFault::kMalformed;
        return false;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(arena, static_cast<int64_t>(len) + 1, 1, &raw);
    if (!XN_SUCCEEDED(st)) {
        r->fault = RdFault::kMalformed;
        return false;
    }
    char* buf = static_cast<char*>(raw);
    if (len > 0) {
        memcpy(buf, r->data + r->pos, len);
    }
    buf[len] = '\0';
    r->pos += static_cast<int64_t>(len);
    *out = buf;
    return true;
}

// ── 几何 / 机床子结构的编解码（逐字段；不整块拷贝）──────────────────────
/// 写 `XnVec3`。
XnStatus WriteVec3(BinBuf* bb, const XnVec3& v) {
    XnStatus st = BinF64(bb, v.x);
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, v.y); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, v.z); }
    return st;
}

/// 读 `XnVec3`。
///
/// @param[in] checkFinite 非 0 = 逐分量**判非有限**（`NaN` / `±Inf` ⇒ 失败，
///        `r->fault` = `kNonFinite`）；0 = **原样搬运**（IO 层"只搬运"的旧行为）。
///
/// @note **为什么带这个开关**：`ReadVec3` / `ReadFrame` 被**两类**记录共用——
///       **机床族**（`chain` 的关节与参考系、`wcs.frame`）与**装夹族**
///       （`stockFrame` / `stockSize` / `fixtureClearance`）。**W106 起两族都判
///       非有限**（W100 只授权三族 ⇒ 装夹族**维持原样**；本波把**装夹族**一并
///       纳入 ⇒ 开关恒为真 ⇒ **四族同口径**：读端拒 ⇒ 写端也拒（校验入口）⇒
///       "写成功却读不回来"的状态**不再存在**）。
bool ReadVec3(Rd* r, XnVec3* v, bool checkFinite) {
    if (checkFinite) {
        return RdFiniteF64(r, &v->x) && RdFiniteF64(r, &v->y) && RdFiniteF64(r, &v->z);
    }
    return RdF64(r, &v->x) && RdF64(r, &v->y) && RdF64(r, &v->z);
}

/// 写 `XnFrame`（原点 + 主轴 + 参考轴 + 副轴）。
XnStatus WriteFrame(BinBuf* bb, const XnFrame& f) {
    XnStatus st = WriteVec3(bb, f.origin);
    if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, f.z); }
    if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, f.x); }
    if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, f.y); }
    return st;
}

/// 读 `XnFrame`。
///
/// @param[in] checkFinite 非 0 = 逐分量**判非有限**（见 `ReadVec3`）。
bool ReadFrame(Rd* r, XnFrame* f, bool checkFinite) {
    return ReadVec3(r, &f->origin, checkFinite) && ReadVec3(r, &f->z, checkFinite) &&
           ReadVec3(r, &f->x, checkFinite) && ReadVec3(r, &f->y, checkFinite);
}

/// 写 `XnKinChain`（关节数 + 6 个关节 + 构型 + 两个参考系）。
XnStatus WriteChain(BinBuf* bb, const XnKinChain& c) {
    XnStatus st = BinI32(bb, c.nJoints);
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < kMaxJoints; ++i) {
        const XnJoint& j = c.joints[i];
        st = BinI32(bb, sEnumRaw(j.type));
        if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, j.dir); }
        if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, j.origin); }
        if (XN_SUCCEEDED(st)) { st = BinF64(bb, j.minT); }
        if (XN_SUCCEEDED(st)) { st = BinF64(bb, j.maxT); }
    }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(c.kin)); }
    if (XN_SUCCEEDED(st)) { st = WriteFrame(bb, c.toolFrame); }
    if (XN_SUCCEEDED(st)) { st = WriteFrame(bb, c.partFrame); }
    return st;
}

/// 读 `XnKinChain`。
///
/// @note **非有限拒绝**（机床族）：本函数**只**被 `ReadMachine` 调用 ⇒ 关节的
///       `dir` / `origin`（`XnVec3`）、`minT` / `maxT` 与两个参考系的十二个分量
///       **一律判非有限**（`NaN` / `±Inf` ⇒ `kNonFinite`）。
bool ReadChain(Rd* r, XnKinChain* c) {
    memset(c, 0, sizeof(*c));
    if (!RdI32(r, &c->nJoints)) {
        return false;
    }
    for (int32_t i = 0; i < kMaxJoints; ++i) {
        XnJoint& j = c->joints[i];
        int32_t type = 0;
        if (!RdI32(r, &type)) {
            return false;
        }
        sEnumFromRaw(j.type, type);   // **按位写入**（不做枚举转换）
        if (!ReadVec3(r, &j.dir, true) || !ReadVec3(r, &j.origin, true)) {
            return false;
        }
        if (!RdFiniteF64(r, &j.minT) || !RdFiniteF64(r, &j.maxT)) {
            return false;
        }
    }
    int32_t kin = 0;
    if (!RdI32(r, &kin)) {
        return false;
    }
    sEnumFromRaw(c->kin, kin);   // **按位写入**（不做枚举转换）
    return ReadFrame(r, &c->toolFrame, true) && ReadFrame(r, &c->partFrame, true);
}

/// 写 `XnLimit`（4 组 × 6 个 double）。
XnStatus WriteLimit(BinBuf* bb, const XnLimit& l) {
    XnStatus st = XN_OK;
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < 6; ++i) { st = BinF64(bb, l.travel[i]); }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < 6; ++i) { st = BinF64(bb, l.feedMax[i]); }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < 6; ++i) { st = BinF64(bb, l.rapidMax[i]); }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < 6; ++i) { st = BinF64(bb, l.accel[i]); }
    return st;
}

/// 读 `XnLimit`。
///
/// @note **非有限拒绝**（机床族）：本函数**只**被 `ReadMachine` 调用 ⇒ 四组六元
///       数组（`travel` / `feedMax` / `rapidMax` / `accel`）**一律判非有限**。
bool ReadLimit(Rd* r, XnLimit* l) {
    double* groups[4] = {l->travel, l->feedMax, l->rapidMax, l->accel};
    for (int32_t g = 0; g < 4; ++g) {
        for (int32_t i = 0; i < 6; ++i) {
            if (!RdFiniteF64(r, &groups[g][i])) { return false; }
        }
    }
    return true;
}

// ── 表段编解码（`u32 count` + 逐条 `u32 bytes` + 记录体）─────────────────
/// 写一张表（记录体由 `writer` 逐字段写出；长度前缀回填）。
template <typename T, typename F>
XnStatus WriteTable(BinBuf* bb, const T* items, int32_t n, F writer) {
    XnStatus st = BinU32(bb, static_cast<uint32_t>(n));
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < n; ++i) {
        const int64_t lenAt = bb->bytes;
        st = BinU32(bb, 0u);   // 长度占位（回填）
        if (XN_SUCCEEDED(st)) {
            st = writer(bb, &items[i]);
        }
        if (XN_SUCCEEDED(st)) {
            BinPatch32(bb, lenAt, static_cast<uint32_t>(bb->bytes - lenAt - 4));
        }
    }
    return st;
}

/// 读一张表（记录体由 `reader` 逐字段读出）。
///
/// @note **失败码的细分**（W74 裁决 ②）：记录读函数返回 `bool`，真正的失败
///       原因由记录游标 `rec.fault` 给出 ⇒ "串超限"（`kLimit`）报
///       **`XN_IO_LIMIT`**；**其余解析失败仍报 `XN_IO_MALFORMED`**（逐字不变）。
template <typename T, typename F>
XnStatus ReadTable(const uint8_t* data, int64_t size, XnArena* arena, int32_t maxCount,
                   int32_t maxStringBytes, const T** out, int32_t* count, F reader) {
    Rd r{data, size, 0, maxStringBytes, RdFault::kNone};
    uint32_t n = 0;
    if (!RdU32(&r, &n)) {
        return XN_IO_MALFORMED;
    }
    if (n > static_cast<uint32_t>(maxCount)) {
        return XN_IO_LIMIT;
    }
    T* items = nullptr;
    if (n > 0) {
        const XnStatus st = XN_ARENA_NEW(arena, T, n, &items);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    for (uint32_t i = 0; i < n; ++i) {
        uint32_t len = 0;
        if (!RdU32(&r, &len)) {
            return XN_IO_MALFORMED;
        }
        if (static_cast<int64_t>(len) > size - r.pos) {
            return XN_IO_MALFORMED;
        }
        Rd rec{r.data + r.pos, static_cast<int64_t>(len), 0, maxStringBytes, RdFault::kNone};
        if (!reader(&rec, &items[i], arena)) {
            // 失败码的细分（W74 裁决 ② + 0.2.0 第 10 项）："串超限" ⇒ `XN_IO_LIMIT`；
            // **非有限实数** ⇒ `XN_BAD_PARAM`（D-102 ①：新增的非有限拒绝统一报该码；
            // "调用方责任"——文件里存了非有限浮点）；**其余解析失败仍逐字保持
            // `XN_IO_MALFORMED`**（既有守卫的判据与错误码一字未动）。
            if (rec.fault == RdFault::kLimit) {
                return XN_IO_LIMIT;
            }
            if (rec.fault == RdFault::kNonFinite) {
                return XN_BAD_PARAM;
            }
            return XN_IO_MALFORMED;
        }
        r.pos += static_cast<int64_t>(len);
    }
    *out = items;
    *count = static_cast<int32_t>(n);
    return XN_OK;
}

// ── 资源（`XnProjectResource`）──────────────────────────────────────────
XnStatus WriteResource(BinBuf* bb, const XnProjectResource* res) {
    XnStatus st = BinI64(bb, res->id);
    if (XN_SUCCEEDED(st)) { st = BinU64(bb, res->bytes); }
    if (XN_SUCCEEDED(st)) { st = BinU32(bb, res->crc); }
    if (XN_SUCCEEDED(st)) { st = BinU32(bb, 0u); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, res->relPath); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, res->uri); }
    return st;
}

bool ReadResource(Rd* r, XnProjectResource* res, XnArena* arena) {
    memset(res, 0, sizeof(*res));
    res->structSize = static_cast<int32_t>(sizeof(XnProjectResource));
    if (!RdI64(r, &res->id) || !RdU64(r, &res->bytes) || !RdU32(r, &res->crc)) {
        return false;
    }
    uint32_t pad = 0;
    if (!RdU32(r, &pad)) {
        return false;
    }
    return RdStr(r, arena, &res->relPath) && RdStr(r, arena, &res->uri);
}

// ── 机床（`XnProjectMachine`）───────────────────────────────────────────
XnStatus WriteMachine(BinBuf* bb, const XnProjectMachine* m) {
    XnStatus st = BinI64(bb, m->id);
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->settleTimeMs); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, m->name); }
    if (XN_SUCCEEDED(st)) { st = WriteChain(bb, m->chain); }
    if (XN_SUCCEEDED(st)) { st = WriteLimit(bb, m->limit); }
    if (XN_SUCCEEDED(st)) {
        st = BinI32(bb, m->spindle.rpmMin);
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->spindle.rpmMax); }
        if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->spindle.powerKw); }
        if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->spindle.torqueNm); }
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->spindle.orientable); }
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->spindle.taper); }
    }
    if (XN_SUCCEEDED(st)) {
        st = BinI32(bb, m->atc.capacity);
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->atc.nStations); }
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->atc.initSta); }
        if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->atc.random); }
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteFrame(bb, m->wcs.frame);
        for (int32_t i = 0; XN_SUCCEEDED(st) && i < 3; ++i) {
            st = BinF64(bb, m->wcs.shift[i]);
        }
        if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->wcs.rotary); }
    }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->feedOverride); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->rapidOverride); }
    return st;
}

bool ReadMachine(Rd* r, XnProjectMachine* m, XnArena* arena) {
    memset(m, 0, sizeof(*m));
    m->structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
    if (!RdI64(r, &m->id) || !RdI32(r, &m->settleTimeMs)) {
        return false;
    }
    uint32_t pad = 0;
    if (!RdU32(r, &pad) || !RdStr(r, arena, &m->name)) {
        return false;
    }
    if (!ReadChain(r, &m->chain) || !ReadLimit(r, &m->limit)) {
        return false;
    }
    int32_t rpmMin = 0;
    int32_t rpmMax = 0;
    int32_t orientable = 0;
    int32_t taper = 0;
    if (!RdI32(r, &rpmMin) || !RdI32(r, &rpmMax)) {
        return false;
    }
    if (!RdFiniteF64(r, &m->spindle.powerKw) || !RdFiniteF64(r, &m->spindle.torqueNm)) {
        return false;
    }
    if (!RdI32(r, &orientable) || !RdI32(r, &taper)) {
        return false;
    }
    m->spindle.rpmMin = rpmMin;
    m->spindle.rpmMax = rpmMax;
    m->spindle.orientable = orientable;
    m->spindle.taper = taper;
    if (!RdI32(r, &m->atc.capacity) || !RdI32(r, &m->atc.nStations) ||
        !RdI32(r, &m->atc.initSta) || !RdI32(r, &m->atc.random)) {
        return false;
    }
    if (!ReadFrame(r, &m->wcs.frame, true)) {
        return false;
    }
    for (int32_t i = 0; i < 3; ++i) {
        if (!RdFiniteF64(r, &m->wcs.shift[i])) {
            return false;
        }
    }
    if (!RdFiniteF64(r, &m->wcs.rotary)) {
        return false;
    }
    return RdFiniteF64(r, &m->feedOverride) && RdFiniteF64(r, &m->rapidOverride);
}

// ── 刀具（`XnProjectTool`）──────────────────────────────────────────────
/// 刀具的实数字段（顺序即编码顺序）。
constexpr int32_t kToolDoubles = 14;

XnStatus WriteTool(BinBuf* bb, const XnProjectTool* t) {
    XnStatus st = BinI64(bb, t->id);
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, t->number); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, t->gauge); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(t->kind)); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(t->geom)); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, t->name); }
    const double dbl[kToolDoubles] = {
        t->dia, t->cornerR, t->fluteLen, t->fluteZ, t->shankDia, t->fluteToHolder,
        t->fluteRake, t->fluteHelix, t->wearR, t->maxVc, t->maxFz, t->maxAe,
        t->maxAp, t->balance};
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < kToolDoubles; ++i) {
        st = BinF64(bb, dbl[i]);
    }
    return st;
}

bool ReadTool(Rd* r, XnProjectTool* t, XnArena* arena) {
    memset(t, 0, sizeof(*t));
    t->structSize = static_cast<int32_t>(sizeof(XnProjectTool));
    int32_t kind = 0;
    int32_t geom = 0;
    if (!RdI64(r, &t->id) || !RdI32(r, &t->number) || !RdI32(r, &t->gauge)) {
        return false;
    }
    if (!RdI32(r, &kind) || !RdI32(r, &geom) || !RdStr(r, arena, &t->name)) {
        return false;
    }
    sEnumFromRaw(t->kind, kind);   // **按位写入**（不做枚举转换）
    sEnumFromRaw(t->geom, geom);   // **按位写入**（不做枚举转换）
    double* dbl[kToolDoubles] = {&t->dia, &t->cornerR, &t->fluteLen, &t->fluteZ,
                                 &t->shankDia, &t->fluteToHolder, &t->fluteRake,
                                 &t->fluteHelix, &t->wearR, &t->maxVc, &t->maxFz,
                                 &t->maxAe, &t->maxAp, &t->balance};
    for (int32_t i = 0; i < kToolDoubles; ++i) {
        if (!RdFiniteF64(r, dbl[i])) {
            return false;
        }
    }
    return true;
}

// ── 装夹（`XnProjectSetup`）─────────────────────────────────────────────
XnStatus WriteSetup(BinBuf* bb, const XnProjectSetup* s) {
    XnStatus st = BinI64(bb, s->id);
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, s->machineId); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, s->partId); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, s->seq); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(s->stockType)); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, s->name); }
    if (XN_SUCCEEDED(st)) { st = WriteFrame(bb, s->stockFrame); }
    if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, s->stockSize); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, s->stockSolidId); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, s->fixtureSolidId); }
    if (XN_SUCCEEDED(st)) { st = WriteVec3(bb, s->fixtureClearance); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, s->fixtureClampPt); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, s->fixtureActive); }
    return st;
}

bool ReadSetup(Rd* r, XnProjectSetup* s, XnArena* arena) {
    memset(s, 0, sizeof(*s));
    s->structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
    int32_t stockType = 0;
    if (!RdI64(r, &s->id) || !RdI64(r, &s->machineId) || !RdI64(r, &s->partId)) {
        return false;
    }
    if (!RdI32(r, &s->seq) || !RdI32(r, &stockType) || !RdStr(r, arena, &s->name)) {
        return false;
    }
    sEnumFromRaw(s->stockType, stockType);   // **按位写入**（不做枚举转换）
    if (!ReadFrame(r, &s->stockFrame, true) || !ReadVec3(r, &s->stockSize, true)) {
        return false;
    }
    if (!RdI64(r, &s->stockSolidId) || !RdI64(r, &s->fixtureSolidId)) {
        return false;
    }
    if (!ReadVec3(r, &s->fixtureClearance, true)) {
        return false;
    }
    return RdI32(r, &s->fixtureClampPt) && RdI32(r, &s->fixtureActive);
}

// ── 工序组（`XnProjectGroup`）───────────────────────────────────────────
XnStatus WriteGroup(BinBuf* bb, const XnProjectGroup* g) {
    XnStatus st = BinI64(bb, g->id);
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, g->setupId); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, g->geomSetId); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, g->seq); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, g->name); }
    return st;
}

bool ReadGroup(Rd* r, XnProjectGroup* g, XnArena* arena) {
    memset(g, 0, sizeof(*g));
    g->structSize = static_cast<int32_t>(sizeof(XnProjectGroup));
    if (!RdI64(r, &g->id) || !RdI64(r, &g->setupId) || !RdI64(r, &g->geomSetId)) {
        return false;
    }
    if (!RdI32(r, &g->seq)) {
        return false;
    }
    uint32_t pad = 0;
    return RdU32(r, &pad) && RdStr(r, arena, &g->name);
}

// ── 工序（`XnProjectOperation`，含参数表）───────────────────────────────
XnStatus WriteParam(BinBuf* bb, const XnProjectParam* p) {
    XnStatus st = BinI32(bb, p->type);
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, p->key); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, p->text); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, p->num); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, p->refId); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, p->vec[0]); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, p->vec[1]); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, p->vec[2]); }
    return st;
}

/// 读 `XnProjectParam`。
///
/// @note **非有限拒绝**（工序族）：本函数**只**被 `ReadOperation` 调用 ⇒ `num` 与
///       `vec[0..2]` **一律判非有限**（它们对**每一种**参数类型都被**读出**⇒
///       "真读到的字段"；D-94 的 NA 口径不适用——NA 只在"**根本不读**"时成立）。
bool ReadParam(Rd* r, XnProjectParam* p, XnArena* arena) {
    memset(p, 0, sizeof(*p));
    p->structSize = static_cast<int32_t>(sizeof(XnProjectParam));
    if (!RdI32(r, &p->type)) {
        return false;
    }
    uint32_t pad = 0;
    if (!RdU32(r, &pad) || !RdStr(r, arena, &p->key) || !RdStr(r, arena, &p->text)) {
        return false;
    }
    if (!RdFiniteF64(r, &p->num) || !RdI64(r, &p->refId)) {
        return false;
    }
    return RdFiniteF64(r, &p->vec[0]) && RdFiniteF64(r, &p->vec[1]) &&
           RdFiniteF64(r, &p->vec[2]);
}

XnStatus WriteOperation(BinBuf* bb, const XnProjectOperation* o) {
    XnStatus st = BinI64(bb, o->id);
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, o->groupId); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, o->toolId); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, o->number); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, o->seq); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, o->enabled); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, o->simulated); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, o->stockAllow); }
    if (XN_SUCCEEDED(st)) { st = BinU32(bb, o->strategyVersion); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, o->strategy); }
    if (XN_SUCCEEDED(st)) { st = BinStr(bb, o->comment); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, o->nParams); }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < o->nParams; ++i) {
        st = WriteParam(bb, &o->params[i]);
    }
    return st;
}

bool ReadOperation(Rd* r, XnProjectOperation* o, XnArena* arena) {
    memset(o, 0, sizeof(*o));
    o->structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
    uint32_t strategyVersion = 0;
    if (!RdI64(r, &o->id) || !RdI64(r, &o->groupId) || !RdI64(r, &o->toolId)) {
        return false;
    }
    if (!RdI32(r, &o->number) || !RdI32(r, &o->seq) || !RdI32(r, &o->enabled) ||
        !RdI32(r, &o->simulated) || !RdFiniteF64(r, &o->stockAllow)) {
        return false;
    }
    if (!RdU32(r, &strategyVersion)) {
        return false;
    }
    o->strategyVersion = strategyVersion;
    uint32_t pad = 0;
    if (!RdU32(r, &pad) || !RdStr(r, arena, &o->strategy) ||
        !RdStr(r, arena, &o->comment)) {
        return false;
    }
    int32_t nParams = 0;
    if (!RdI32(r, &nParams) || nParams < 0) {
        return false;
    }
    o->nParams = nParams;
    if (nParams > 0) {
        XnProjectParam* params = nullptr;
        const XnStatus st = XN_ARENA_NEW(arena, XnProjectParam, nParams, &params);
        if (!XN_SUCCEEDED(st)) {
            return false;
        }
        for (int32_t i = 0; i < nParams; ++i) {
            if (!ReadParam(r, &params[i], arena)) {
                return false;
            }
        }
        o->params = params;
    }
    return true;
}

// ── 刀路（`XnProjectPath`；载荷是 CL 二进制形态）────────────────────────
XnStatus WritePath(BinBuf* bb, const XnProjectPath* p) {
    XnStatus st = BinI64(bb, p->operationId);
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, p->nMoves); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinU32(bb, p->crc); }
    if (XN_SUCCEEDED(st)) { st = BinU32(bb, 0u); }
    if (XN_SUCCEEDED(st) && p->bytes > 0) {
        if (p->cl == nullptr) {
            return XN_BAD_PARAM;
        }
        st = BinAppend(bb, p->cl, p->bytes);
    }
    return st;
}

bool ReadPath(Rd* r, XnProjectPath* p, XnArena* arena) {
    memset(p, 0, sizeof(*p));
    p->structSize = static_cast<int32_t>(sizeof(XnProjectPath));
    if (!RdI64(r, &p->operationId) || !RdI32(r, &p->nMoves)) {
        return false;
    }
    uint32_t pad = 0;
    if (!RdU32(r, &pad) || !RdU32(r, &p->crc)) {
        return false;
    }
    if (!RdU32(r, &pad)) {
        return false;
    }
    const int64_t clBytes = r->size - r->pos;
    if (clBytes < 0) {
        return false;
    }
    if (clBytes > 0) {
        void* raw = nullptr;
        const XnStatus st = XnArena_Alloc(arena, clBytes, 1, &raw);
        if (!XN_SUCCEEDED(st)) {
            return false;
        }
        memcpy(raw, r->data + r->pos, static_cast<size_t>(clBytes));
        p->cl = static_cast<const uint8_t*>(raw);
    }
    p->bytes = clBytes;
    r->pos = r->size;
    return true;
}

// ── `META` 段（64 字节定长记录）─────────────────────────────────────────
XnStatus WriteMeta(BinBuf* bb, const XnProjectMeta* m) {
    XnStatus st = BinI32(bb, m->versionMajor);
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->versionMinor); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(m->unit)); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, sEnumRaw(m->feedUnit)); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, m->strategyVersion); }
    if (XN_SUCCEEDED(st)) { st = BinI32(bb, 0); }
    if (XN_SUCCEEDED(st)) { st = BinU64(bb, m->seed); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->chordTol); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->surfTol); }
    if (XN_SUCCEEDED(st)) { st = BinF64(bb, m->geomTol); }
    if (XN_SUCCEEDED(st)) { st = BinI64(bb, m->createdUnixMs); }
    return st;
}

bool ReadMeta(const uint8_t* data, int64_t size, int32_t maxStringBytes, XnProjectMeta* m) {
    memset(m, 0, sizeof(*m));
    m->structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
    Rd r{data, size, 0, maxStringBytes, RdFault::kNone};
    int32_t unit = 0;
    int32_t feedUnit = 0;
    if (!RdI32(&r, &m->versionMajor) || !RdI32(&r, &m->versionMinor)) {
        return false;
    }
    if (!RdI32(&r, &unit) || !RdI32(&r, &feedUnit) ||
        !RdI32(&r, &m->strategyVersion)) {
        return false;
    }
    sEnumFromRaw(m->unit, unit);   // **按位写入**（不做枚举转换）
    sEnumFromRaw(m->feedUnit, feedUnit);   // **按位写入**（不做枚举转换）
    uint32_t pad = 0;
    if (!RdU32(&r, &pad) || !RdU64(&r, &m->seed)) {
        return false;
    }
    if (!RdF64(&r, &m->chordTol) || !RdF64(&r, &m->surfTol) || !RdF64(&r, &m->geomTol)) {
        return false;
    }
    return RdI64(&r, &m->createdUnixMs);
}

// ── 四族浮点承载的非有限扫描（**校验入口**用；与读回路径**同判据**）────────
/// 判 `XnVec3` 的三个分量是否**全部有限**（**位级**判据）。
///
/// @note **与读回路径同口径**：位级 `IsFiniteF64`（与 `io/cl` 同源）⇒ **写端放行
///       ⇒ 读端一定放行**（往返不变式）。
/// @note **只判非有限**：`0` 与负值是**合法**语义 ⇒ 本判据**不越权**加值域判据
///       （D-102 ①：既有守卫的判据与错误码一字不动；新增的只判非有限）。
bool IsFiniteVec3(const XnVec3& v) {
    return IsFiniteF64(v.x) && IsFiniteF64(v.y) && IsFiniteF64(v.z);
}

/// 判 `XnFrame` 的十二个分量是否**全部有限**（位级判据；见 `IsFiniteVec3`）。
bool IsFiniteFrame(const XnFrame& f) {
    return IsFiniteVec3(f.origin) && IsFiniteVec3(f.z) && IsFiniteVec3(f.x) &&
           IsFiniteVec3(f.y);
}

/// 机床族（`XnProjectMachine`）：返回**首个**含非有限浮点承载的记录下标。
///
/// @param[in] items 机床表（**可空** ⇒ 不扫描）。
/// @param[in] n     记录数。
/// @return 记录下标（>= 0 = 该记录含非有限承载）；-1 = 全部有限。
///
/// @note **覆盖面与读回路径逐字对齐**（`ReadMachine` / `ReadChain` / `ReadLimit`）：
///       运动链（**6 个关节**的 `dir` / `origin` / `minT` / `maxT` + 两个参考系的
///       十二个分量）、限位（4×6 数组）、主轴 `powerKw` / `torqueNm`、工件坐标系
///       （`frame` 十二个分量 + `shift[3]` + `rotary`）、`feedOverride` /
///       `rapidOverride`。
/// @note ⚠️ **关节按 `kMaxJoints`（6）全量判**，**不是**按 `nJoints`：写端
///       `WriteChain` 与读端 `ReadChain` 都**写 / 读 6 个**关节 ⇒ 只判前
///       `nJoints` 个会留下"校验放行、读端拒绝"的**往返缺口**（正是本波要关的
///       那一类）。
int32_t FirstNonFiniteMachine(const XnProjectMachine* items, int32_t n) {
    if (items == nullptr) {
        return -1;   // 表指针为空 ⇒ 不扫描（表结构问题由既有守卫另行报告）
    }
    for (int32_t i = 0; i < n; ++i) {
        const XnProjectMachine& m = items[i];
        const XnKinChain& c = m.chain;
        bool bad = false;
        for (int32_t j = 0; j < kMaxJoints && !bad; ++j) {
            const XnJoint& jt = c.joints[j];
            bad = !IsFiniteVec3(jt.dir) || !IsFiniteVec3(jt.origin) ||
                  !IsFiniteF64(jt.minT) || !IsFiniteF64(jt.maxT);
        }
        if (!bad) {
            bad = !IsFiniteFrame(c.toolFrame) || !IsFiniteFrame(c.partFrame);
        }
        if (!bad) {
            const XnLimit& l = m.limit;
            const double* groups[4] = {l.travel, l.feedMax, l.rapidMax, l.accel};
            for (int32_t g = 0; g < 4 && !bad; ++g) {
                for (int32_t k = 0; k < 6; ++k) {
                    if (!IsFiniteF64(groups[g][k])) {
                        bad = true;
                        break;
                    }
                }
            }
        }
        if (!bad) {
            bad = !IsFiniteF64(m.spindle.powerKw) || !IsFiniteF64(m.spindle.torqueNm);
        }
        if (!bad) {
            bad = !IsFiniteFrame(m.wcs.frame);
            for (int32_t k = 0; k < 3 && !bad; ++k) {
                if (!IsFiniteF64(m.wcs.shift[k])) {
                    bad = true;
                }
            }
            if (!bad) {
                bad = !IsFiniteF64(m.wcs.rotary);
            }
        }
        if (!bad) {
            bad = !IsFiniteF64(m.feedOverride) || !IsFiniteF64(m.rapidOverride);
        }
        if (bad) {
            return i;
        }
    }
    return -1;
}

/// 刀具族（`XnProjectTool`）：返回**首个**含非有限浮点承载的记录下标。
///
/// @note **覆盖面与读回路径逐字对齐**（`ReadTool`）：**14 个** `double` 全部判。
int32_t FirstNonFiniteTool(const XnProjectTool* items, int32_t n) {
    if (items == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < n; ++i) {
        const XnProjectTool& t = items[i];
        if (!IsFiniteF64(t.dia) || !IsFiniteF64(t.cornerR) || !IsFiniteF64(t.fluteLen) ||
            !IsFiniteF64(t.fluteZ) || !IsFiniteF64(t.shankDia) ||
            !IsFiniteF64(t.fluteToHolder) || !IsFiniteF64(t.fluteRake) ||
            !IsFiniteF64(t.fluteHelix) || !IsFiniteF64(t.wearR) || !IsFiniteF64(t.maxVc) ||
            !IsFiniteF64(t.maxFz) || !IsFiniteF64(t.maxAe) || !IsFiniteF64(t.maxAp) ||
            !IsFiniteF64(t.balance)) {
            return i;
        }
    }
    return -1;
}

/// 工序族（`XnProjectOperation`）：返回**首个**含非有限浮点承载的记录下标。
///
/// @note **覆盖面与读回路径逐字对齐**（`ReadOperation` / `ReadParam`）：
///       `stockAllow` + 每个参数的 `num` 与 `vec[3]`（**对每一种参数类型都被
///       读出** ⇒ "真读到的字段"）。
/// @note ⚠️ **参数表为空指针时不扫描参数**：该形态由既有守卫 ⑦ 报"工序参数表
///       为空指针"（**不越权改它的判据**）⇒ 本扫描**不越权**解引用空指针。
int32_t FirstNonFiniteOperation(const XnProjectOperation* items, int32_t n) {
    if (items == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < n; ++i) {
        const XnProjectOperation& o = items[i];
        if (!IsFiniteF64(o.stockAllow)) {
            return i;
        }
        if (o.params == nullptr) {
            continue;   // 参数表为空指针 ⇒ 既有守卫 ⑦ 报告（判据不越权改写）
        }
        for (int32_t k = 0; k < o.nParams; ++k) {
            const XnProjectParam& p = o.params[k];
            if (!IsFiniteF64(p.num) || !IsFiniteF64(p.vec[0]) ||
                !IsFiniteF64(p.vec[1]) || !IsFiniteF64(p.vec[2])) {
                return i;
            }
        }
    }
    return -1;
}

/// 装夹族（`XnProjectSetup`）：返回**首个**含非有限浮点承载的记录下标。
///
/// @note **覆盖面与读回路径逐字对齐**（`ReadSetup`）：`stockFrame`（十二个分量）
///       + `stockSize`（三个分量）+ `fixtureClearance`（三个分量）。
int32_t FirstNonFiniteSetup(const XnProjectSetup* items, int32_t n) {
    if (items == nullptr) {
        return -1;
    }
    for (int32_t i = 0; i < n; ++i) {
        const XnProjectSetup& s = items[i];
        if (!IsFiniteFrame(s.stockFrame) || !IsFiniteVec3(s.stockSize) ||
            !IsFiniteVec3(s.fixtureClearance)) {
            return i;
        }
    }
    return -1;
}

// ── 自洽校验的公共件 ─────────────────────────────────────────────────────
/// 判 id 是否在表中出现（线性扫描；确定性）。
template <typename T>
bool ContainsId(const T* items, int32_t n, int64_t id) {
    for (int32_t i = 0; i < n; ++i) {
        if (items[i].id == id) {
            return true;
        }
    }
    return false;
}

// ── 重复键扫描（**单遍 O(n)**；报出的下标与旧 O(n²) 扫描**逐位相同**）────────
//
// ⚠️ **语义等价性（硬约束：重复下标是宿主可见的诊断内容）**：旧的双层扫描返回
//    `min{ i | ∃ j>i, key[i] == key[j] }`（"最早的、后面还有同键的那一条"）；
//    本扫描返回 `min{ first(v) | 键 v 在表中出现 ≥2 次 }`。
//    二者**恒等**：对每个重复键 v，旧扫描的候选下标集恰是"v 的除末次外的全部
//    出现位置"，其最小值 = v 的**首次**出现位置 ⇒ 对全部重复键取最小 ⇒ 恒等。
//    ⇒ 报出的下标**逐位相同**、扫描顺序语义不变、**仍报最早的那个**。
//
// ⚠️ **暂存内存不经调用方的 Arena**：`XnProject_Validate` 的失败契约要求"失败时
//    调用方的 Arena 未分配"（写端在**任何分配与落笔之前**先校验）⇒ 暂存表自带
//    **私有** Arena（宿主不可见、用完即销）⇒ 调用方的 Arena 逐字节不变。
//    私有 Arena 分配失败 ⇒ 退回**旧 O(n²) 精确扫描**（报出的下标逐位相同）。
//
// ⚠️ **确定性（P6）**：混合函数是**定值**整数运算（无随机种子、无地址参与）；探测
//    是线性探测；表**只查找/插入、从不按迭代序遍历** ⇒ 同一输入两次跑逐位相同。

/// 重复键扫描的**私有暂存槽位**（开放寻址 + 线性探测；槽位数为 2 的幂）。
///
/// @note 槽位记"键 + 该键的**首次**出现下标"；空槽以 `first == 0` 标记
///       （存的是"下标 + 1"⇒ **免初始化**：Arena 的分配零初始化即可当空槽）。
typedef struct XnDupSlot {
    int64_t key;   ///< 槽位键（仅 `first` 非 0 的槽位上有效）
    int32_t first; ///< 该键的**首次**出现下标 **+1**（0 = 空槽）
    int32_t pad;   ///< 显式填充（令槽位为 16 字节 ⇒ 键 8 字节对齐）
} XnDupSlot;

/// 重复键扫描的**私有暂存表**（自带 Arena ⇒ 宿主不可见）。
typedef struct XnDupTable {
    XnArena* arena;   ///< 私有 Arena（**与调用方的 Arena 无关**）
    XnDupSlot* slots; ///< 槽位数组（`cap` 个）
    uint32_t cap;     ///< 槽位数（2 的幂；装载率 ≤ 0.5 ⇒ 探测期望常数）
} XnDupTable;

/// 键的确定性混合（splitmix64 终局器）：**无随机种子、无地址参与** ⇒ P6 确定性。
uint64_t DupMixKey(uint64_t x)
{
    x += UINT64_C(0x9E3779B97F4A7C15);
    x = (x ^ (x >> 30)) * UINT64_C(0xBF58476D1CE4E5B9);
    x = (x ^ (x >> 27)) * UINT64_C(0x94D049BB133111EB);
    return x ^ (x >> 31);
}

/// 建私有暂存表；失败返回 false（调用方退回 O(n²) 精确扫描 ⇒ 结果逐位相同）。
bool DupTableInit(XnDupTable* tbl, int32_t n)
{
    tbl->arena = nullptr;
    tbl->slots = nullptr;
    tbl->cap = 0;
    if (n <= 0) {
        return true;
    }
    // 槽位数 = 不小于 2n 的最小 2 的幂（装载率 ≤ 0.5 ⇒ 探测期望常数）
    const uint64_t want = static_cast<uint64_t>(n) << 1;
    uint32_t cap = 8;
    while (static_cast<uint64_t>(cap) < want && cap < (1u << 30)) {
        cap <<= 1;
    }
    if (static_cast<uint64_t>(cap) < want) {
        return false;               // 条目过多 ⇒ 暂存不可用 ⇒ 调用方退回 O(n²)
    }
    XnArenaQuota quota;
    memset(&quota, 0, sizeof(quota));
    quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    quota.maxBytes = static_cast<int64_t>(cap) *
                     static_cast<int64_t>(sizeof(XnDupSlot)) +
                     static_cast<int64_t>(65536);
    quota.maxBlocks = 8;
    if (XnArena_Create(&tbl->arena, &quota) != XN_OK) {
        tbl->arena = nullptr;
        return false;
    }
    void* raw = nullptr;
    const int64_t bytes = static_cast<int64_t>(cap) *
                          static_cast<int64_t>(sizeof(XnDupSlot));
    if (XnArena_Alloc(tbl->arena, bytes, 16, &raw) != XN_OK) {
        XnArena_Destroy(tbl->arena);
        tbl->arena = nullptr;
        return false;
    }
    tbl->slots = static_cast<XnDupSlot*>(raw);
    tbl->cap = cap;
    return true;
}

/// 释放私有暂存表（**宿主不可见**：与调用方的 Arena 无关）。
void DupTableFree(XnDupTable* tbl)
{
    if (tbl->arena != nullptr) {
        XnArena_Destroy(tbl->arena);
    }
    tbl->arena = nullptr;
    tbl->slots = nullptr;
    tbl->cap = 0;
}

/// 单遍扫描：在键序列上求"首个重复项的下标"（无重复 ⇒ -1）。
///
/// @note 报出的下标与旧 O(n²) 双层扫描**逐位相同**（见本节说明）。
template <typename T>
int32_t FindFirstDuplicate(const T* items, int32_t n, int64_t T::*field,
                            const XnDupTable* tbl)
{
    int32_t best = -1;
    const uint32_t mask = tbl->cap - 1;
    for (int32_t i = 0; i < n; ++i) {
        const int64_t key = items[i].*field;
        uint32_t slot =
            static_cast<uint32_t>(DupMixKey(static_cast<uint64_t>(key))) & mask;
        for (;;) {
            XnDupSlot& s = tbl->slots[slot];
            if (s.first == 0) {
                s.key = key;
                s.first = i + 1;      // 首次出现 ⇒ 记录（后续同键**不覆盖**）
                break;
            }
            if (s.key == key) {
                const int32_t cand = s.first - 1;   // 该键的**首次**出现下标
                if (best < 0 || cand < best) {
                    best = cand;
                }
                break;
            }
            slot = (slot + 1) & mask;
        }
    }
    return best;
}

/// 旧的双层扫描（**O(n²)**）：仅作私有暂存分配失败时的**精确回落**。
///
/// @note 报出的下标与单遍扫描**逐位相同**（二者语义恒等，见本节说明）。
template <typename T>
int32_t FindDuplicateSlow(const T* items, int32_t n, int64_t T::*field)
{
    for (int32_t i = 0; i < n; ++i) {
        for (int32_t j = i + 1; j < n; ++j) {
            if (items[i].*field == items[j].*field) {
                return i;
            }
        }
    }
    return -1;
}

/// 判表内是否有重复键；返回**首个重复项**的下标（无重复 ⇒ -1）。
///
/// @note 报出的下标与旧 O(n²) 扫描**逐位相同**（见本节说明）。
template <typename T>
int32_t FindDuplicateByField(const T* items, int32_t n, int64_t T::*field)
{
    if (n < 2) {
        return -1;                   // 0/1 条 ⇒ 不可能有重复（与旧扫描一致）
    }
    XnDupTable tbl;
    if (!DupTableInit(&tbl, n)) {
        return FindDuplicateSlow(items, n, field);
    }
    const int32_t dup = FindFirstDuplicate(items, n, field, &tbl);
    DupTableFree(&tbl);
    return dup;
}

/// 判表内是否有重复 id；返回**首个重复项**的下标（无重复 ⇒ -1）。
///
/// @note 报出的下标与旧 O(n²) 扫描**逐位相同**（见本节说明）。
template <typename T>
int32_t FindDuplicateId(const T* items, int32_t n) {
    return FindDuplicateByField(items, n, &T::id);
}

// ── 引用闭合的 id 索引（**一次建索引、多处复用**；把 O(n²) 压成 O(n)）────────
//
// ⚠️ **为什么要有它**：旧代码用 `ContainsId(表, n, id)` 判"这个 id 在不在表里"，
//    而 `ContainsId` 是**线性扫描** ⇒ 凡是"**每条 X 都要问一次表 Y**"的引用闭合
//    检查，都是 `|X| × |Y|` 的**二次项**。最贵的一处是**刀路引用的工序**：
//    `ContainsId(operations, nOperations, p.operationId)` 被**每条刀路**调用
//    ⇒ 每条刀路都把**整张工序表**扫一遍 ⇒ n 条刀路 × 平均 n/2 次内层迭代
//    ≈ **0.5·n²** 次迭代（命中位置平均落在表的中段 ⇒ 提前退出）。
//    ⇒ 本索引把"表里有没有这个 id"从"**每次**线性扫描"改成"**一次**建表、
//    **多次**查询"⇒ 该二次项消失。
//
// ⚠️ **语义等价（硬约束：诊断逐位不变）**：旧 `ContainsId` 判的是
//    `∃ i ∈ [0,n): items[i].id == id`；索引判的是**同一件事**（把每条记录的 id
//    放进开放寻址表 ⇒ "命中" ⇔ "存在同 id 的记录"）⇒ 判定结果**逐位相同**
//    ⇒ **报出的下标 / 对象 id / 消息文本 / 错误码一字不变**。
//    ⇒ **检查顺序一字未动**（仍是"族内按下标升序、逐条按字段序"）⇒ 多个错误
//    并存时**先报哪一个**也逐位相同。
//
// ⚠️ **暂存不经调用方的 Arena**：自带**私有** Arena（宿主不可见、用完即销）
//    ⇒ 失败路径上调用方的 Arena 仍"**未分配**"。
//    私有 Arena 分配失败 ⇒ 退回**旧的精确线性扫描**（`ContainsId` 逐字复用）
//    ⇒ 结果逐位相同、**不新增错误码**。
//
// ⚠️ **确定性（P6）**：混合函数是**定值**整数运算（无随机种子、无地址参与）；
//    探测是线性探测；表**只查找/插入、从不按迭代序遍历** ⇒ 同一输入两次跑
//    逐位相同。

/// 引用闭合索引的**族编号**（六族 ＝ 被引用的六张表）。
enum XnRefFamily {
    kRefMachines = 0,  ///< 机床族
    kRefResources,     ///< 资源族
    kRefSetups,        ///< 装夹族
    kRefGroups,        ///< 工序组族
    kRefTools,         ///< 刀具族
    kRefOperations,    ///< 工序族
    kRefFamilyCount    ///< 族数（**数组维度**）
};

/// id 索引的槽位（开放寻址 + 线性探测；槽位数为 2 的幂）。
///
/// @note 槽位记"键 + 已占用"；空槽以 `used == 0` 标记 ⇒ **免初始化**
///       （Arena 的分配零初始化即可当空槽）。
typedef struct XnIdSlot {
    int64_t key;  ///< 槽位键（仅 `used` 非 0 的槽位上有效）
    int32_t used; ///< 1 ＝ 该槽位已占用（0 ＝ 空槽）
    int32_t pad;  ///< 显式填充（令槽位为 16 字节 ⇒ 键 8 字节对齐）
} XnIdSlot;

/// 引用闭合索引的**私有暂存**（自带 Arena ⇒ 宿主不可见）。
///
/// @note 六族各一张表；**按需建**（第一次用到某族时才建那张表 ⇒ 没有引用
///       该族的工程**零额外分配**）。
typedef struct XnRefIndex {
    XnArena* arena;                       ///< 私有 Arena（**与调用方的 Arena 无关**）
    XnIdSlot* slots[kRefFamilyCount];     ///< 各族的槽位数组（未建 ＝ 空指针）
    uint32_t cap[kRefFamilyCount];         ///< 各族的槽位数（2 的幂）
    bool built[kRefFamilyCount];           ///< 该族是否已尝试建表
    bool ok[kRefFamilyCount];              ///< 该族的表是否可用（不可用 ⇒ 退回线性扫描）
} XnRefIndex;

/// 某族所需的槽位数（不小于 2n 的最小 2 的幂；装载率 ≤ 0.5 ⇒ 探测期望常数）。
///
/// @return 槽位数；0 ＝ 该族为空或条目过多（⇒ 索引不可用 ⇒ 退回线性扫描）。
uint32_t RefIndexCap(int32_t n)
{
    if (n <= 0) {
        return 0;
    }
    const uint64_t want = static_cast<uint64_t>(n) << 1;
    uint32_t cap = 8;
    while (static_cast<uint64_t>(cap) < want && cap < (1u << 30)) {
        cap <<= 1;
    }
    if (static_cast<uint64_t>(cap) < want) {
        return 0;               // 条目过多 ⇒ 索引不可用 ⇒ 调用方退回线性扫描
    }
    return cap;
}

/// 建**私有** Arena（宿主不可见；用完即销 ⇒ 调用方的 Arena 逐字节不变）。
bool RefArenaCreate(XnRefIndex* ix)
{
    XnArenaQuota quota;
    memset(&quota, 0, sizeof(quota));
    quota.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    quota.maxBytes = 512LL * 1024LL * 1024LL;   // 私有暂存上限（与调用方无关）
    quota.maxBlocks = 32;                       // 私有块数上限（超出 ⇒ 退回线性扫描）
    if (XnArena_Create(&ix->arena, &quota) != XN_OK) {
        ix->arena = nullptr;
        return false;
    }
    return true;
}

/// 初始化私有索引（**必须先于任何使用**：`built` / `ok` / `slots` / `cap` 全部
/// 归零 ⇒ 未建表的族一律走"退回线性扫描"的路）。
void RefIndexInit(XnRefIndex* ix)
{
    ix->arena = nullptr;
    for (int32_t f = 0; f < kRefFamilyCount; ++f) {
        ix->slots[f] = nullptr;
        ix->cap[f] = 0;
        ix->built[f] = false;
        ix->ok[f] = false;
    }
}

/// 按需建某族的 id 索引（**第一次用到该族时才建**）。
///
/// @return true ＝ 该族已建表（可用）；false ＝ **不可用** ⇒ 调用方**退回精确
///         线性扫描**（结果逐位相同、**不新增错误码**）。
template <typename T>
bool RefIndexEnsure(XnRefIndex* ix, XnRefFamily fam, const T* items, int32_t n)
{
    if (ix->built[fam]) {
        return ix->ok[fam];
    }
    ix->built[fam] = true;
    ix->ok[fam] = false;
    ix->slots[fam] = nullptr;
    ix->cap[fam] = 0;
    if (n <= 0) {
        ix->ok[fam] = true;      // 空表 ⇒ 恒"不存在"（与旧扫描一致）
        return true;
    }
    const uint32_t cap = RefIndexCap(n);
    if (cap == 0) {
        return false;            // 条目过多 ⇒ 退回线性扫描
    }
    if (ix->arena == nullptr && !RefArenaCreate(ix)) {
        return false;            // 私有 Arena 不可用 ⇒ 退回线性扫描
    }
    void* raw = nullptr;
    const int64_t bytes =
        static_cast<int64_t>(cap) * static_cast<int64_t>(sizeof(XnIdSlot));
    if (XnArena_Alloc(ix->arena, bytes, 16, &raw) != XN_OK) {
        return false;            // 分配失败 ⇒ 退回线性扫描
    }
    XnIdSlot* const slots = static_cast<XnIdSlot*>(raw);
    const uint32_t mask = cap - 1;
    for (int32_t i = 0; i < n; ++i) {
        const int64_t key = items[i].id;
        uint32_t slot =
            static_cast<uint32_t>(DupMixKey(static_cast<uint64_t>(key))) & mask;
        for (;;) {
            XnIdSlot& s = slots[slot];
            if (s.used == 0) {
                s.key = key;
                s.used = 1;
                break;
            }
            if (s.key == key) {
                break;           // 同 id 只入表一次（重复 id 已在**前面**报过）
            }
            slot = (slot + 1) & mask;
        }
    }
    ix->slots[fam] = slots;
    ix->cap[fam] = cap;
    ix->ok[fam] = true;
    return true;
}

/// 判 id 是否在表中出现（**索引优先**；索引不可用 ⇒ 退回**精确线性扫描**）。
///
/// @note 与旧 `ContainsId` **逐位等价**（判的都是 `∃ i ∈ [0,n): items[i].id == id`）。
template <typename T>
bool RefIndexHas(XnRefIndex* ix, XnRefFamily fam, const T* items, int32_t n, int64_t id)
{
    if (!RefIndexEnsure(ix, fam, items, n)) {
        return ContainsId(items, n, id);   // 退回**旧的精确线性扫描**（逐位相同）
    }
    const uint32_t cap = ix->cap[fam];
    if (cap == 0) {
        return false;            // 空表 ⇒ 恒"不存在"（与旧扫描一致）
    }
    const uint32_t mask = cap - 1;
    uint32_t slot = static_cast<uint32_t>(DupMixKey(static_cast<uint64_t>(id))) & mask;
    for (;;) {
        const XnIdSlot& s = ix->slots[fam][slot];
        if (s.used == 0) {
            return false;
        }
        if (s.key == id) {
            return true;
        }
        slot = (slot + 1) & mask;
    }
}

/// 释放私有索引（**宿主不可见**：与调用方的 Arena 无关；用完即销）。
void RefIndexFree(XnRefIndex* ix)
{
    if (ix->arena != nullptr) {
        XnArena_Destroy(ix->arena);
    }
    ix->arena = nullptr;
    for (int32_t f = 0; f < kRefFamilyCount; ++f) {
        ix->slots[f] = nullptr;
        ix->cap[f] = 0;
        ix->built[f] = false;
        ix->ok[f] = false;
    }
}

/// 资源相对路径是否合法（**禁**绝对路径、盘符、UNC 前缀与越界 `..`）。
bool IsLegalRelPath(const char* p) {
    if (p == nullptr || p[0] == '\0') {
        return true;   // 无路径（仅内容标识）合法
    }
    if (p[0] == '/' || p[0] == '\\') {
        return false;  // 绝对路径 / UNC 前缀
    }
    for (const char* q = p; *q != '\0'; ++q) {
        if (*q == ':') {
            return false;  // 盘符（`C:`）或 URI 方案（`://`）
        }
    }
    // 逐分量查 `..`
    const char* seg = p;
    for (const char* q = p;; ++q) {
        if (*q == '/' || *q == '\\' || *q == '\0') {
            const size_t len = static_cast<size_t>(q - seg);
            if (len == 2 && seg[0] == '.' && seg[1] == '.') {
                return false;  // 越界 `..`
            }
            if (*q == '\0') {
                break;
            }
            seg = q + 1;
        }
    }
    return true;
}

/// 填诊断（失败时给出可定位信息）。
void SetDiag(XnProjectDiag* diag, XnIoFault fault, int64_t objectId, int32_t index,
             const char* message) {
    if (diag == nullptr) {
        return;
    }
    diag->structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
    diag->fault = fault;
    diag->objectId = objectId;
    diag->index = index;
    diag->reserved0 = 0;
    diag->message = message;
}

/// 判"单个字符串是否超出字节上限"（**与写端/读端同源**的口径）。
///
/// @param[in] s              待检字符串（**可空** ⇒ 长度 0 ⇒ 恒通过）。
/// @param[in] maxStringBytes 归一化后的单字符串字节上限（`lim.maxStringBytes`）。
/// @return 非 0 = 超长。
///
/// @note 口径与写端 `BinStr` **逐字一致**：`strlen` 的**字节数**（UTF-8 字节）⇒
///       同一个串在写端与校验端的长度度量**同一个** ⇒ 不会出现"校验放行、写端
///       拒绝"的分裂（那会让宿主拿到一个**自相矛盾**的状态）。
bool StrOverLimit(const char* s, int32_t maxStringBytes) {
    if (s == nullptr) {
        return false;   // 无串（可空字段）⇒ 长度 0 ⇒ 与 `BinStr` 同口径
    }
    return strlen(s) > static_cast<size_t>(maxStringBytes);
}

/// 报"某条记录的某个字符串字段超长"并**定位**到表 / 字段 / 记录。
///
/// @param[in] diag     诊断出参（可空 ⇒ 不取诊断）。
/// @param[in] objectId 出错记录的文件内 id（-1 = 不适用）。
/// @param[in] index    出错记录在表内的下标（-1 = 不适用）。
/// @param[in] what     字面量：**表名 + 字段名**（借用视图；**须为静态串**）。
/// @return `XN_IO_LIMIT`（**超限不是格式错**——与写端/读端同口径）。
///
/// @note **为什么不用静态缓冲把字节数拼进消息**：诊断的 `message` 是**借用视图**
///       ⇒ 指向静态缓冲会引入**状态**（本入口声明为"无状态"）⇒ 两次诊断互相
///       覆盖，并发调用下不可复现（P6：并行结果与串行逐位一致）⇒ 故**表/字段**
///       用字面量承载，**记录下标**与**记录 id** 由诊断的数值字段承载 ⇒ 定位
///       信息**不丢**（字节数宿主自己量得到：它持有该串）。
XnStatus ReportStrTooLong(XnProjectDiag* diag, int64_t objectId, int32_t index,
                          const char* what) {
    SetDiag(diag, XN_IOFAULT_LIMIT, objectId, index, what);
    return XN_IO_LIMIT;
}

/// 取一个段（缺失即容器结构非法）。
XnStatus GetSection(const XnFormatView* view, uint32_t tag, const uint8_t** data,
                    int64_t* bytes) {
    const XnStatus st = XnFormat_Section(view, tag, data, bytes);
    if (!XN_SUCCEEDED(st)) {
        return XN_IO_FAULT;
    }
    return XN_OK;
}

}  // namespace

// ── 校验 ──────────────────────────────────────────────────────────────────
/// 校验**主体**（**检查顺序一字未动**；`ix` 提供"引用闭合"的 id 索引）。
///
/// @note 单独成函数的原因：私有索引的**生命周期**必须**包住**全部引用闭合检查
///       （跨 ⑤–⑧ 四段），而校验有**多处提前返回** ⇒ 索引的"建 / 销"放在
///       **调用方**（薄壳）里 ⇒ **只有一条出口** ⇒ 不会漏销。
XnStatus ValidateBody(const XnProject* proj, const XnFormatLimits* limits,
                      XnProjectDiag* diag, XnRefIndex* ix) {
    if (proj == nullptr) {
        return XN_BAD_PARAM;
    }
    // ①-3 **四族浮点承载的非有限拒绝**（W106；0.2.0 清单第 10 项后半：**写端
    //      对称** ⇒ **往返不变式**）：机床 / 刀具 / 工序 / **装夹**四族的浮点
    //      承载若含 `NaN` / `±Inf`，写端以 `BinF64` **原样持久化**进工程文件 ⇒
    //      而读端**已拒**（W100）⇒ 引擎能写出"**自己读不回来**"的工程文件
    //      （**自相矛盾**的状态）。
    //      ⇒ 把**同一判据**（位级 `IsFiniteF64`，与读回路径**同口径**）搬到
    //      **校验入口**：`XnProject_Write` 写盘前**必先**调本入口 ⇒ **写端自动
    //      对称**（"写不进去" ⇒ 不再存在"写成功却读失败"）。
    //      **只判非有限**（`0` / 负值是合法语义 ⇒ 不加值域判据）；**只报错、绝不
    //      修正**（不夹值、不换缺省、不静默钳制）；码 **`XN_BAD_PARAM`**（D-102 ①：
    //      与读回路径**同码** ⇒ 调用方"写前"与"读后"看到同一个码）。
    //      ⚠️ **置于任何落笔之前**（本段早于下方的 `SetDiag` 与 `ResolveLimits`）
    //      ⇒ 失败时 `diag` **逐字节未改写**、`*out` **逐字节未改写**、Arena
    //      **未分配**（见文件头"说明"段的待裁项 ⑬：失败时**不填诊断**）。
    {
        const int32_t badMachine = FirstNonFiniteMachine(proj->machines, proj->nMachines);
        const int32_t badTool = FirstNonFiniteTool(proj->tools, proj->nTools);
        const int32_t badOper = FirstNonFiniteOperation(proj->operations, proj->nOperations);
        const int32_t badSetup = FirstNonFiniteSetup(proj->setups, proj->nSetups);
        if (badMachine >= 0 || badTool >= 0 || badOper >= 0 || badSetup >= 0) {
            return XN_BAD_PARAM;
        }
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    SetDiag(diag, XN_IOFAULT_OK, -1, -1, nullptr);
    // ① 单位必须是毫米与毫米/分钟（**按枚举身份**判，不按数值区间）
    // ⚠️ `meta.unit` / `meta.feedUnit` 是**公共结构体 `XnProjectMeta` 的字段** ⇒
    //    宿主**可构造** ⇒ 属**引擎外**的值 ⇒ 越界值**一读即 UB**（D-109 ③）⇒
    //    **按位取值**后**按整数值**比。**判据与错误码一字未动**（仍只放行
    //    `XN_UNIT_MM` + `XN_UNIT_MM_MIN`、仍报 `XN_IO_MALFORMED`，D-102 ①）。
    if (sEnumRaw(proj->meta.unit) != XN_UNIT_MM ||
        sEnumRaw(proj->meta.feedUnit) != XN_UNIT_MM_MIN) {
        SetDiag(diag, XN_IOFAULT_MALFORMED, -1, -1, "单位必须是毫米与毫米/分钟");
        return XN_IO_MALFORMED;
    }
    // ①-2 三个容差必须有限（W97 第三类浮点入参审计）：`meta.chordTol` /
    //      `surfTol` / `geomTol` 是**冻结头里的可写字段** ⇒ 调用方**能**在写盘前
    //      把它们改成 `NaN` / `±Inf`，而写端 `WriteMeta` **原样写入** ⇒ 非有限
    //      容差被**持久化**进"工艺资产的交付物"、读端再**原样读回** ⇒ 一颗
    //      "打开时才炸"的雷 ⇒ 在**校验入口**就拒。
    //      **只报错、绝不修正**（不夹值、不换缺省、不静默钳制）；**只判非有限**。
    //      码 `XN_BAD_PARAM`（D-102 ①：新增的非有限拒绝统一报该码；既有守卫的
    //      判据与错误码**一字未动**）。
    {
        const int32_t badTol = FirstNonFiniteTol(&proj->meta);
        if (badTol >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, -1, -1, kNonFiniteTolMsg[badTol]);
            return XN_BAD_PARAM;
        }
    }
    // ② 资源：id 唯一 + 相对路径合法
    {
        const int32_t dup = FindDuplicateId(proj->resources, proj->nResources);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->resources[dup].id, dup,
                    "资源 id 重复");
            return XN_IO_MALFORMED;
        }
        for (int32_t i = 0; i < proj->nResources; ++i) {
            if (!IsLegalRelPath(proj->resources[i].relPath)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, proj->resources[i].id, i,
                        "资源路径非法（绝对路径/盘符/UNC/越界 `..`）");
                return XN_IO_MALFORMED;
            }
        }
    }
    // ③ 机床：id 唯一
    {
        const int32_t dup = FindDuplicateId(proj->machines, proj->nMachines);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->machines[dup].id, dup,
                    "机床 id 重复");
            return XN_IO_MALFORMED;
        }
    }
    // ④ 刀具：id 唯一
    {
        const int32_t dup = FindDuplicateId(proj->tools, proj->nTools);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->tools[dup].id, dup, "刀具 id 重复");
            return XN_IO_MALFORMED;
        }
    }
    // ⑤ 装夹：id 唯一 + 引用闭合
    {
        const int32_t dup = FindDuplicateId(proj->setups, proj->nSetups);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->setups[dup].id, dup, "装夹 id 重复");
            return XN_IO_MALFORMED;
        }
        for (int32_t i = 0; i < proj->nSetups; ++i) {
            const XnProjectSetup& s = proj->setups[i];
            if (s.machineId != -1 &&
                !RefIndexHas(ix, kRefMachines, proj->machines, proj->nMachines, s.machineId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, s.id, i, "装夹引用的机床不存在");
                return XN_IO_MALFORMED;
            }
            if (s.partId != -1 &&
                !RefIndexHas(ix, kRefResources, proj->resources, proj->nResources, s.partId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, s.id, i, "装夹引用的零件资源不存在");
                return XN_IO_MALFORMED;
            }
            if (s.stockSolidId != -1 &&
                !RefIndexHas(ix, kRefResources, proj->resources, proj->nResources,
                             s.stockSolidId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, s.id, i, "装夹引用的毛坯资源不存在");
                return XN_IO_MALFORMED;
            }
            if (s.fixtureSolidId != -1 &&
                !RefIndexHas(ix, kRefResources, proj->resources, proj->nResources,
                             s.fixtureSolidId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, s.id, i, "装夹引用的夹具资源不存在");
                return XN_IO_MALFORMED;
            }
        }
    }
    // ⑥ 工序组：id 唯一 + 引用闭合
    {
        const int32_t dup = FindDuplicateId(proj->groups, proj->nGroups);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->groups[dup].id, dup, "工序组 id 重复");
            return XN_IO_MALFORMED;
        }
        for (int32_t i = 0; i < proj->nGroups; ++i) {
            const XnProjectGroup& g = proj->groups[i];
            if (g.setupId != -1 &&
                !RefIndexHas(ix, kRefSetups, proj->setups, proj->nSetups, g.setupId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, g.id, i, "工序组引用的装夹不存在");
                return XN_IO_MALFORMED;
            }
            if (g.geomSetId != -1 &&
                !RefIndexHas(ix, kRefResources, proj->resources, proj->nResources, g.geomSetId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, g.id, i, "工序组引用的几何资源不存在");
                return XN_IO_MALFORMED;
            }
        }
    }
    // ⑦ 工序：id 唯一 + 引用闭合
    {
        const int32_t dup = FindDuplicateId(proj->operations, proj->nOperations);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->operations[dup].id, dup,
                    "工序 id 重复");
            return XN_IO_MALFORMED;
        }
        for (int32_t i = 0; i < proj->nOperations; ++i) {
            const XnProjectOperation& o = proj->operations[i];
            if (o.groupId != -1 &&
                !RefIndexHas(ix, kRefGroups, proj->groups, proj->nGroups, o.groupId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, o.id, i, "工序引用的工序组不存在");
                return XN_IO_MALFORMED;
            }
            if (o.toolId != -1 &&
                !RefIndexHas(ix, kRefTools, proj->tools, proj->nTools, o.toolId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, o.id, i, "工序引用的刀具不存在");
                return XN_IO_MALFORMED;
            }
            if (o.nParams < 0 || o.params == nullptr) {
                if (o.nParams > 0) {
                    SetDiag(diag, XN_IOFAULT_MALFORMED, o.id, i, "工序参数表为空指针");
                    return XN_IO_MALFORMED;
                }
            }
            for (int32_t k = 0; k < o.nParams; ++k) {
                if (sEnumRaw(o.params[k].type) < XN_PROJPARAM_REAL ||   // **按位取值**
                    sEnumRaw(o.params[k].type) > XN_PROJPARAM_GEOMREF) {
                    SetDiag(diag, XN_IOFAULT_MALFORMED, o.id, k, "工序参数类型非法");
                    return XN_IO_MALFORMED;
                }
            }
        }
    }
    // ⑧ 刀路：工序必须存在 + 每个工序至多一条 + CRC 必须相符
    {
        // ⚠️ **重复下标的语义逐位不变**：旧的双层扫描报的是"最早的那条"（重复
        //    `operationId` 的**首次**出现下标）⇒ 新扫描同口径（同键 ⇒ 同下标）。
        const int32_t dup = FindDuplicateByField(proj->paths, proj->nPaths,
                                                 &XnProjectPath::operationId);
        if (dup >= 0) {
            SetDiag(diag, XN_IOFAULT_MALFORMED, proj->paths[dup].operationId, dup,
                    "工序刀路重复（一个工序至多一条刀路）");
            return XN_IO_MALFORMED;
        }
        for (int32_t i = 0; i < proj->nPaths; ++i) {
            const XnProjectPath& p = proj->paths[i];
            if (!RefIndexHas(ix, kRefOperations, proj->operations, proj->nOperations,
                             p.operationId)) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, p.operationId, i,
                        "刀路引用的工序不存在");
                return XN_IO_MALFORMED;
            }
            if (p.bytes < 0) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, p.operationId, i, "刀路字节数为负");
                return XN_IO_MALFORMED;
            }
            if (p.bytes > 0 && p.cl == nullptr) {
                SetDiag(diag, XN_IOFAULT_MALFORMED, p.operationId, i, "刀路数据为空指针");
                return XN_IO_MALFORMED;
            }
            if (p.crc != XnFormat_Crc32(p.cl, p.bytes)) {
                SetDiag(diag, XN_IOFAULT_CRC, p.operationId, i, "刀路数据 CRC 不符");
                return XN_IO_MALFORMED;
            }
        }
    }
    // ⑨ 规模上限（宿主可收紧）
    if (proj->nResources > lim.maxRecords || proj->nMachines > lim.maxRecords ||
        proj->nTools > lim.maxRecords || proj->nSetups > lim.maxRecords ||
        proj->nGroups > lim.maxRecords || proj->nOperations > lim.maxRecords ||
        proj->nPaths > lim.maxRecords) {
        SetDiag(diag, XN_IOFAULT_LIMIT, -1, -1, "记录数超出安全上限");
        return XN_IO_LIMIT;
    }
    // ⑩ 单字符串字节上限（`maxStringBytes`；与**写端/读端同一份**归一化上限）
    //
    // **定位**（D-122 ② 的"能做的部分"）：本入口**读**字符串 ⇒ 在这里施加同一
    // 上限，并**指出是哪一条**——**表 + 字段**在诊断消息里，**记录下标**在
    // `diag.index`，**记录 id** 在 `diag.objectId`。
    //
    // ⚠️ **写端行为不变**：写端此前在 `BinStr` 处报**同一个** `XN_IO_LIMIT` ⇒
    //     宿主看到的错误码**逐字不变**，只是失败点提前到本入口（本入口在写盘
    //     之前跑 ⇒ 宿主**先**拿到定位，再拿到编码器的兜底）。
    // ⚠️ **读端仍然拿不到这个定位**（**待办**）：读端在**解码**阶段就以
    //     `XN_IO_LIMIT` 拒了超长串（`RdStr`）⇒ **解码先于本入口** ⇒ 本入口
    //     **看不到**超长串 ⇒ 读端的定位粒度仍停在"某条记录里有串超长"。
    {
        for (int32_t i = 0; i < proj->nResources; ++i) {
            const XnProjectResource& r = proj->resources[i];
            if (StrOverLimit(r.relPath, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, r.id, i, "资源表：相对路径超出单字符串字节上限");
            }
            if (StrOverLimit(r.uri, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, r.id, i, "资源表：内容标识超出单字符串字节上限");
            }
        }
        for (int32_t i = 0; i < proj->nMachines; ++i) {
            const XnProjectMachine& m = proj->machines[i];
            if (StrOverLimit(m.name, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, m.id, i, "机床表：机床名超出单字符串字节上限");
            }
        }
        for (int32_t i = 0; i < proj->nTools; ++i) {
            const XnProjectTool& t = proj->tools[i];
            if (StrOverLimit(t.name, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, t.id, i, "刀具表：刀具名超出单字符串字节上限");
            }
        }
        for (int32_t i = 0; i < proj->nSetups; ++i) {
            const XnProjectSetup& s = proj->setups[i];
            if (StrOverLimit(s.name, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, s.id, i, "装夹表：装夹名超出单字符串字节上限");
            }
        }
        for (int32_t i = 0; i < proj->nGroups; ++i) {
            const XnProjectGroup& g = proj->groups[i];
            if (StrOverLimit(g.name, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, g.id, i, "工序组表：组名超出单字符串字节上限");
            }
        }
        for (int32_t i = 0; i < proj->nOperations; ++i) {
            const XnProjectOperation& o = proj->operations[i];
            if (StrOverLimit(o.strategy, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, o.id, i, "工序表：策略键超出单字符串字节上限");
            }
            if (StrOverLimit(o.comment, lim.maxStringBytes)) {
                return ReportStrTooLong(diag, o.id, i, "工序表：工序注释超出单字符串字节上限");
            }
            for (int32_t k = 0; k < o.nParams; ++k) {
                const XnProjectParam& p = o.params[k];
                if (StrOverLimit(p.key, lim.maxStringBytes)) {
                    return ReportStrTooLong(diag, o.id, k, "工序参数表：参数键超出单字符串字节上限");
                }
                if (StrOverLimit(p.text, lim.maxStringBytes)) {
                    return ReportStrTooLong(diag, o.id, k, "工序参数表：参数文本超出单字符串字节上限");
                }
            }
        }
    }
    return XN_OK;
}

/// 校验入口（**薄壳**）：建 / 销**私有**引用闭合索引 ⇒ 调用方的 Arena 逐字节不变。
///
/// @note ⚠️ **失败路径不改写调用方出参**：私有索引自带**私有** Arena（宿主不可见、
///       用完即销）⇒ 校验失败时调用方的 Arena 仍"**未分配**"、`*out` 仍
///       "**逐字节未改写**"。
///       ⚠️ **私有 Arena 分配失败 ⇒ 退回精确线性扫描**（结果逐位相同、
///       **不新增错误码**）。
/// @note 校验**主体**见 `ValidateBody`（**检查顺序一字未动**）。
XnStatus XnProject_Validate(const XnProject* proj, const XnFormatLimits* limits,
                             XnProjectDiag* diag)
{
    XnRefIndex ix;
    RefIndexInit(&ix);
    const XnStatus st = ValidateBody(proj, limits, diag, &ix);
    RefIndexFree(&ix);
    return st;
}

// ── 写工程文件 ───────────────────────────────────────────────────────────
XnStatus XnProject_Write(const XnProject* proj, const XnFormatLimits* limits,
                          XnArena* arena, XnBytes* out) {
    if (proj == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    // 写前拒非有限容差（W97）：判据与校验入口**同一处**定义、两处各调一次 ⇒ 两个
    // 入口**各自独立**拒（不依赖对方是否被调用）。**置于任何分配与落笔之前**
    // （本行早于下方的 `BinInit` 分配与 `WriteMeta` 落笔）⇒ 失败时 `*out`
    // **逐字节未改写**、Arena **未分配**。码 `XN_BAD_PARAM`（D-102 ①）。
    if (FirstNonFiniteTol(&proj->meta) >= 0) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    // 写前先自洽校验（引用不闭合或 id 重复 = 写出去就是"打开时才炸"的雷）
    const XnStatus vst = XnProject_Validate(proj, &lim, nullptr);
    if (!XN_SUCCEEDED(vst)) {
        return vst;
    }
    // ── 逐段组装（顺序即写出顺序）────────────────────────────────────────
    BinBuf bufs[8];
    const uint32_t tags[8] = {kTagMeta, kTagResrc, kTagMach, kTagTool,
                              kTagSetup, kTagGroup, kTagOper, kTagPath};
    for (int32_t i = 0; i < 8; ++i) {
        // 单字符串上限与读端**同源**（同一次 `ResolveLimits`）⇒ 往返不变式
        // （W74 裁决 ①）：写端放行的串，读端一定放行。
        const XnStatus st = BinInit(&bufs[i], arena, lim.maxBytes, lim.maxStringBytes);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    XnStatus st = WriteMeta(&bufs[0], &proj->meta);
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[1], proj->resources, proj->nResources,
                        [](BinBuf* bb, const XnProjectResource* r) {
                            return WriteResource(bb, r);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[2], proj->machines, proj->nMachines,
                        [](BinBuf* bb, const XnProjectMachine* m) {
                            return WriteMachine(bb, m);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[3], proj->tools, proj->nTools,
                        [](BinBuf* bb, const XnProjectTool* t) {
                            return WriteTool(bb, t);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[4], proj->setups, proj->nSetups,
                        [](BinBuf* bb, const XnProjectSetup* s) {
                            return WriteSetup(bb, s);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[5], proj->groups, proj->nGroups,
                        [](BinBuf* bb, const XnProjectGroup* g) {
                            return WriteGroup(bb, g);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[6], proj->operations, proj->nOperations,
                        [](BinBuf* bb, const XnProjectOperation* o) {
                            return WriteOperation(bb, o);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = WriteTable(&bufs[7], proj->paths, proj->nPaths,
                        [](BinBuf* bb, const XnProjectPath* p) {
                            return WritePath(bb, p);
                        });
    }
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnFormatSegment segs[8];
    memset(segs, 0, sizeof(segs));
    for (int32_t i = 0; i < 8; ++i) {
        segs[i].structSize = static_cast<int32_t>(sizeof(XnFormatSegment));
        segs[i].tag = tags[i];
        segs[i].flags = 0;
        segs[i].data = bufs[i].data;
        segs[i].bytes = bufs[i].bytes;
    }
    return XnFormat_Build(segs, 8, &lim, arena, out);
}

// ── 读工程文件 ───────────────────────────────────────────────────────────
XnStatus XnProject_Read(const uint8_t* data, int64_t len, const XnFormatLimits* limits,
                         XnArena* arena, XnProjectLoad* out) {
    if (data == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnProjectLoad))) {
        return XN_BAD_PARAM;
    }
    const XnFormatLimits lim = ResolveLimits(limits);
    if (len > lim.maxBytes) {
        SetDiag(&out->diag, XN_IOFAULT_LIMIT, -1, -1, "文件字节数超出安全上限");
        return XN_IO_LIMIT;
    }
    XnFormatView view;
    view.structSize = static_cast<int32_t>(sizeof(XnFormatView));
    XnStatus st = XnFormat_Parse(data, len, &lim, arena, &view);
    if (!XN_SUCCEEDED(st)) {
        SetDiag(&out->diag, (st == XN_IO_CRC) ? XN_IOFAULT_CRC : XN_IOFAULT_OTHER, -1,
                view.badSection, "容器解析失败");
        return st;
    }
    const uint8_t* sec[8] = {nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr,
                             nullptr};
    int64_t secLen[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    const uint32_t tags[8] = {kTagMeta, kTagResrc, kTagMach, kTagTool,
                              kTagSetup, kTagGroup, kTagOper, kTagPath};
    for (int32_t i = 0; i < 8; ++i) {
        st = GetSection(&view, tags[i], &sec[i], &secLen[i]);
        if (!XN_SUCCEEDED(st)) {
            SetDiag(&out->diag, XN_IOFAULT_MALFORMED, -1, i, "工程文件缺少必需的段");
            return st;
        }
    }
    XnProject proj;
    memset(&proj, 0, sizeof(proj));
    proj.structSize = static_cast<int32_t>(sizeof(XnProject));
    if (!ReadMeta(sec[0], secLen[0], lim.maxStringBytes, &proj.meta)) {
        SetDiag(&out->diag, XN_IOFAULT_MALFORMED, -1, -1, "元信息段结构非法");
        return XN_IO_MALFORMED;
    }
    if (proj.meta.versionMajor != kProjectMajor) {
        SetDiag(&out->diag, XN_IOFAULT_VERSION, -1, -1, "工程文件主版本不兼容");
        return XN_IO_VERSION;
    }
    if (proj.meta.versionMinor > kProjectMinor) {
        SetDiag(&out->diag, XN_IOFAULT_UNSUPPORTED, -1, -1, "工程文件次版本高于读取端");
        return XN_IO_VERSION;
    }
    st = ReadTable(sec[1], secLen[1], arena, lim.maxRecords, lim.maxStringBytes, &proj.resources,
                    &proj.nResources,
                    [](Rd* r, XnProjectResource* v, XnArena* a) {
                        return ReadResource(r, v, a);
                    });
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[2], secLen[2], arena, lim.maxRecords, lim.maxStringBytes, &proj.machines,
                        &proj.nMachines,
                        [](Rd* r, XnProjectMachine* v, XnArena* a) {
                            return ReadMachine(r, v, a);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[3], secLen[3], arena, lim.maxRecords, lim.maxStringBytes, &proj.tools,
                        &proj.nTools, [](Rd* r, XnProjectTool* v, XnArena* a) {
                            return ReadTool(r, v, a);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[4], secLen[4], arena, lim.maxRecords, lim.maxStringBytes, &proj.setups,
                        &proj.nSetups, [](Rd* r, XnProjectSetup* v, XnArena* a) {
                            return ReadSetup(r, v, a);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[5], secLen[5], arena, lim.maxRecords, lim.maxStringBytes, &proj.groups,
                        &proj.nGroups, [](Rd* r, XnProjectGroup* v, XnArena* a) {
                            return ReadGroup(r, v, a);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[6], secLen[6], arena, lim.maxRecords, lim.maxStringBytes, &proj.operations,
                        &proj.nOperations, [](Rd* r, XnProjectOperation* v, XnArena* a) {
                            return ReadOperation(r, v, a);
                        });
    }
    if (XN_SUCCEEDED(st)) {
        st = ReadTable(sec[7], secLen[7], arena, lim.maxRecords, lim.maxStringBytes, &proj.paths,
                        &proj.nPaths, [](Rd* r, XnProjectPath* v, XnArena* a) {
                            return ReadPath(r, v, a);
                        });
    }
    if (!XN_SUCCEEDED(st)) {
        // 失败码的细分（W74 裁决 ② + 0.2.0 第 10 项）："串超限" ⇒ `XN_IO_LIMIT`
        // （`XN_IOFAULT_LIMIT`）；**非有限实数** ⇒ `XN_BAD_PARAM`（分类 = **记录非法**
        // ⇒ `XN_IOFAULT_MALFORMED`）；**其余解析失败仍逐字保持 `XN_IO_MALFORMED`**。
        // ⚠️ 失败时 `out->project` **逐字节未改写**（内容在成功分支末尾才整体赋值）。
        SetDiag(&out->diag, (st == XN_IO_LIMIT) ? XN_IOFAULT_LIMIT
                                                 : XN_IOFAULT_MALFORMED,
                -1, -1, (st == XN_IO_LIMIT) ? "表段记录超出安全上限（单字符串字节数）"
                        : (st == XN_BAD_PARAM) ? "表段记录含非有限实数（NaN/±Inf）"
                                                : "表段记录非法");
        return st;
    }
    // 记录域校验（引用闭合 / id 唯一 / 路径合法 / 单位合法）
    const XnStatus vst = XnProject_Validate(&proj, &lim, &out->diag);
    if (!XN_SUCCEEDED(vst)) {
        return vst;
    }
    out->project = proj;
    SetDiag(&out->diag, XN_IOFAULT_OK, -1, -1, nullptr);
    return XN_OK;
}

