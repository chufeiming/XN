/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   CL.cpp
 *  模块:   io（L12 数据交换） / cl（刀路交换格式：CL data）
 *  职责:   CL 文本形态与紧凑二进制形态的编解码，以及两形态的逐位等价性校验
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **CL 交换的是刀位，不是第二套运动模型**：载荷就是 `XnMove` 本身。文本
 *      形态与二进制形态是**同一条 IR 的两种编码**，故二者的字段集合、字段顺序
 *      与实数表示**一一对应**——`XnCl_Equivalent` 逐字段校验这条不变量。
 *
 *      **实数一律 `%.17g`**：17 位有效数字是 IEEE-754 binary64 的往返最短
 *      保证（读回必得同一 double）。`%.6f` 写出的值读回来不是同一个 double，
 *      误差量级 1e-6 mm，在 1000 mm 刀路上是 1 µm 轮廓偏差——在黄金快照里表现
 *      为"每次都差最后几位"的假性失败。精度**不可配置**：可配置的精度会让
 *      "往返无损"在某个配置下静默失效。
 *
 *      **解析用 `strtod`**：它正确舍入（glibc / MSVC 满足）；自制的定点解析不
 *      满足 ⇒ 不合规。导出用 `snprintf("%.17g")`：两者配对即得无损往返。
 *
 *      **枚举用名字不用数字**：名字在枚举值重排后依然稳定。名字由枚举标识符
 *      去掉类型前缀派生（`XN_MOVE_FEED` → `FEED`）。字段名已确定值的类型，
 *      故跨字段同名（`arc=NONE` 与 `link=NONE`）不构成歧义。
 *
 *      **导入不信任外部数据**：字节数、Move 条数、字段取值域全部限额；
 *      **非有限值（NaN/Inf）一律拒绝**（引擎不变量：坐标恒有限）；非法 Move
 *      **结构化报错**（记录下标 + 位置），**绝不静默跳过**——跳过一条
 *      非法 Move 会让刀路"看起来成功"却少一段切削，那是过切事故的典型成因。
 *      ⚠️ **定位只到"记录 + 位置"，不到"字段"**（W249 订正，与冻结头 `CL.h`
 *      `XnCl_Import` 的 `@note` 同源）：出参 `XnClResult` **没有** `field` 成员
 *      ⇒ 导入路径**不给出字段名**（字段标识只在 `XnCl_Equivalent` 的出参
 *      `XnClDiff` 里给出）——见本文件说明段的契约缺口 ⑥。
 *
 *      **二进制形态复用 XNFormat 的标量入口**：写入用 `XnFormat_Writer_*`、
 *      读取用 `XnFormat_Reader_Get`，故二进制形态的字段布局**由标量线型唯一
 *      决定**，不出现"第二份手写偏移表"。文本形态因需格式化字符串，另用本文件
 *      的文本构建器（同样是 Arena 分配、同样受上限约束）。
 *
 *      **契约缺口（如实登记，不在实现里偷偷绕过）**：
 *      ① 冻结头 `Toolpath.h` 的不变量写「`kind >= XN_MOVE_ARC` 时 center /
 *         radius 有效」，而 IR 实现（`src/Motion/Toolpath.cpp`）的圆弧类集合是
 *         **{ARC, HELIX, TROCHOID}**（`LEAD_IN` / `DRILL` / `DWELL` 不带圆弧
 *         字段）。二者直接冲突；本实现**跟随 IR 实现**（窄集合），因为按字面
 *         口径会把 `radius = 0` 的 `DRILL` 记录判为非法——而那恰是常规情形。
 *         **已由负责人裁定 D-39 关闭**：`Toolpath.h` 的不变量**措辞**是**范围
 *         比较写错了**（`XN_MOVE_ARC = 2`，而 `kind >= 2` 还包括 LEAD_IN(5) /
 *         LEAD_OUT(6) / DRILL(7) / DWELL(8) / ARC_MORPH(9)）——已改为枚举集合
 *         口径「`kind ∈ {XN_MOVE_ARC, XN_MOVE_HELIX, XN_MOVE_TROCHOID}`」。
 *         纯注释修正，**零 ABI 影响**；本实现的窄集合判定**无需改动**。
 *      ② `XnClOpts.crlf` 只规定**导出**用 CRLF；冻结头未规定导入对 CRLF 的
 *         处置。本实现导入时**同时接受** LF 与 CRLF（剥掉行尾的 `\r`）——行尾
 *         差异不是语义差异；待裁：是否要求导入严格匹配 `crlf`。
 *      ③ 冻结头未规定 CL 的**版本号常量**（`XN_CL_VERSION_*` 不存在）。本实现
 *         在本文件内定义主版本 1 / 次版本 0；文本形态写在首行 `%XN-CL 1.0`，
 *         二进制形态写在头 4/6 字节。待裁：是否提升为公共头常量（属 ABI 变更）。
 *      ④ **二进制形态没有记录级 CRC**（冻结头的二进制布局只有魔数/版本/条数/
 *         标志 + 定长记录，无逐记录校验和）。实测：翻转一条记录里 `feed` 的
 *         最低位后，记录**仍是合法记录**，CL 自身察觉不到——损坏的检出责任在
 *         **外层容器**（工程文件里刀路位于 `PATH` 段，由段 CRC 兜住；实测翻转
 *         末字节即被 `XN_IO_CRC` 拦下）。故"CL 文件单独落盘"时**没有自校验**，
 *         需要自校验的宿主应把 CL 段放进 `XNFormat` 容器。待裁：是否为二进制
 *         形态补记录级 CRC（属格式变更 ⇒ 须升次版本）。
 *      ⑤ **`XnClOpts` 的"引擎默认"限额已兑现**（rev3 登记缺口；rev4 **已修复**）：
 *         冻结头明写 `maxMoves` "`<= 0 = 引擎默认 1e8`"、`maxBytes` "`<= 0 = 引擎默认
 *         1 GiB`"，而 rev3 的实现**从不归一化**这两个字段——`maxMoves` 在全部 **6**
 *         处比较中都是**原值直比**；`maxBytes` 只有**文本导出**路径经 `TextInit`
 *         归一（`<= 0` ⇒ `kDefaultMaxBytes`），**二进制导出 / 二进制导入**两处
 *         仍是原值直比。后果：宿主按冻结头传 `maxMoves <= 0`（意即"用引擎默认"）
 *         时，任何非空刀路都会**立刻**拿到 `XN_IO_LIMIT`。**rev4 已按冻结头兑现**：
 *         新增内部 `ResolveOpts()`，在三个公共入口（`XnCl_Export` / `XnCl_Import` /
 *         `XnCl_Equivalent`）**各归一化一次**并把**局部副本**传下去——**不改写调用方
 *         的 `XnClOpts`**（入参不可就地改写），此后 **9 处**比较点
 *         （`maxMoves` **6** 处 + `maxBytes` **3** 处）全部用归一化后的值。
 *         宿主传 **> 0** 的值时**原样保留** ⇒ 合法路径行为与改前**逐位一致**。
 *         本层**不做**"不可放宽到超过引擎默认"的夹取——`CL.h` 只承诺"`<= 0` = 默认"；
 *         夹取契约（`XNFormat.h:183`）只属于 `XnFormatLimits`，由 `XNFormat.cpp` 的
 *         `ResolveLimits()` 兑现。**rev5 已补上"文本导入"这一半**（rev4 的残留
 *         待裁）：`ImportText` 现在**分配前**施加 `maxBytes`（`CL.h:177` 明写该
 *         字段覆盖"导出结果 / **输入数据**"）⇒ 文本导入不再无字节上限。
 *         ⚠️ **不夹取**：本层仍只兑现"`<= 0` = 默认"——宿主显式传大于引擎默认的
 *         `maxBytes` 时**原样保留**（夹取会改变宿主显式传值时的行为）。
 *      ⑥ **导入路径丢弃了 `ValidateMove` 算出的字段标识**（W249 登记；契约缺口，
 *         **零 ABI 处置 = 订正冻结头措辞**）：`ValidateMove()` 返回 `XnClField`
 *         （**哪个字段**非法），但**导入路径**（`ImportText` / `ImportBinary`）
 *         只用它的 `!= XN_CLFIELD_NONE` 做**判据**，把那个值**丢弃** ⇒ 出参
 *         `XnClResult` **没有** `field` 成员可写 ⇒ 宿主只能拿到「记录下标
 *         （`moveIndex`）+ 位置（`line` / `offset`）」，**拿不到字段名**。
 *         （**导出路径** `ExportText` / `ExportBinary` **同形**——但冻结头
 *         `XnCl_Export` 的 `@note` **从未承诺**字段名，故那里只是**能力缺失**，
 *         不是**假承诺**。）
 *         依据：冻结头 `CL.h` 的 `XnCl_Import` `@note` 旧措辞承诺了「字段
 *         （`field`，经 `XnCl_FieldText` 取名）」——那是**出参结构里根本不存在的
 *         成员**（`field` 只在 `XnCl_Equivalent` 的出参 `XnClDiff` 里）⇒ 冻结头
 *         承诺了一个**假承诺**。处置：**订正冻结头的 `@note` 为如实描述**（W249，
 *         纯注释 ⇒ **零 ABI**）；**不改实现**。待裁：若确需字段名，只能走
 *         **新结构体 + 新入口**（给 `XnClResult` 追加字段 ≡ 破坏性变更）⇒ 属
 *         **版本批（0.3.0）级**公共 API 扩展，另行立项。
 *      ⑦ **等价性路径的「刻意口径」：坏块 vs 好块 ⇒ 报「不等价」而非「不可解析」**
 *         （W253 登记；**负责人裁定**，**刻意**、**不是漏判**）：冻结头 `CL.h` 的
 *         `XnCl_Equivalent` `@retval XN_IO_MALFORMED 数据不可解析` 承诺「不可解析
 *         ⇒ MALFORMED」；本实现（W253 起）在等价性路径上**补上了记录级校验**
 *         （复用导入路径的同一个 `ValidateMove`）⇒ **两块逐字段相等**的那条记录
 *         若违反记录级不变量 ⇒ 报 `XN_IO_MALFORMED` ＋ `out->field`（**真值**）＋
 *         `out->moveIndex` ⇒ 冻结头的 `@retval` 与「详见 `out->field` /
 *         `out->moveIndex`」**双双兑现**。
 *         ⚠️ **但「坏块 vs 好块」仍报「不等价」**（`XN_OK` ＋ `equal = 0` ＋
 *         `field` = 首个不等字段）⇒ **刻意**：等价性路径的职责是**逐字段比对**，
 *         「哪一块坏」的**差异信息**（直接指出**改了哪个字段**）比「谁坏」更有用
 *         ⇒ **两块不等时不报 MALFORMED**。判据与导入路径**同源** ⇒ **不是漏判**。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/mem、motion/toolpath、io/xnformat
 *  导出:   XnCl_Export、XnCl_Import、XnCl_Equivalent、XnCl_FieldText
 *  不变量: 文本与二进制形态解析出的 Move 序列逐字段相同；
 *          记录字段全部必填（无缺省、无省略）；实数恒为 `%.17g` 文本 / binary64；
 *          导入的每条 Move 满足 `Toolpath.h` 的全部不变量；
 *          **枚举名字表的下标 ⇔ 枚举值一一对应**（`kLinkNames` 与 `XnLinkKind`
 *          同步 ⇒ 写端裸下标恒在表内）
 *  线程:   ctx-confined（写入器与导入结果均驻留调用方提供的 Arena）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev10  W253：★ **等价性路径补上记录级校验**（「after」次序：先
 *                    比对、后校验）——缺陷：`EquivalentBinary` / `EquivalentText`
 *                    **从不调** `ValidateMove` ⇒ 冻结头 `CL.h` 的 `XnCl_Equivalent`
 *                    `@retval XN_IO_MALFORMED 数据不可解析` 在等价性路径上**未被
 *                    兑现**（W245 之后只剩**枚举域 6 条**被记录读端兜住 ⇒ 二进制
 *                    路径仍有 **13/19** 条记录级判据、文本路径仍有 **2/19** 条
 *                    ——「刀轴非单位」与「圆弧 `radius <= 0`」——**无人把守**）
 *                    ⇒ 改前把「枚举字段越界的二进制块」判成「可解析」，自比甚至
 *                    判 `equal = 1`。处置：两条等价性路径在**逐字段比对之后**
 *                    （**「after」次序**＝**先比对、后校验**）对**逐字段相等**的
 *                    那条记录做**记录级校验** ⇒ 不满足 ⇒ 报 `XN_IO_MALFORMED` ＋
 *                    `out->field`（**真值**＝`ValidateMove` 的**首个**违规字段，
 *                    **按位取值**写出，D-109 ③）＋ `out->moveIndex`
 *                    ⇒ **兑现**冻结头「详见 `out->field` / `out->moveIndex`」。
 *                    ⚠️ **刻意口径**（文件头 ⑦）：「**坏块 vs 好块**」**仍报
 *                    「不等价」**（`XN_OK` ＋ `equal = 0` ＋ `field` = 首个不等
 *                    字段）——等价性路径的职责是**逐字段比对**，**差异信息**比
 *                    「谁坏」更有用 ⇒ **不等时不报 MALFORMED**（**刻意**，非漏判）。
 *                    **零 ABI**：公共头一字未动（本波**未**改任何公共头）；
 *                    **导入路径的校验逻辑一字未动**（`ImportText` / `ImportBinary`
 *                    本就 **19/19** 覆盖 ⇒ 导入路径的对外行为**逐位不变**）。
 *      2026-10-23  rev9  W245：★ **补上二进制导入边界的枚举值域校验**（M4）——
 *                    `ReadBinaryRecord` 此前把**外部文件字节** `u[0]`..`u[6]`
 *                    **直接** `static_cast` 成 6 个枚举字段（改前 `:1317-1323`），
 *                    **中间无值域校验** ⇒ 越界的外部数据在**转换那一步**就是
 *                    **未定义行为**（[expr.static.cast]/10：转成值域外的枚举
 *                    无定义）⇒ 处置：新增内部 `sBinaryEnumsInDomain()`
 *                    （**按整数值**比范围 ⇒ **先判后转**）⇒ 越界在**转换之前**
 *                    即被拒，报**既有** `XN_IO_MALFORMED`（冻结头 `CL.h` 的
 *                    `@retval` 已把「记录字段越界 / 域违规」钉在该码上）＋
 *                    `XN_IOFAULT_MALFORMED` ＋ `moveIndex` / `offset`（记录首字节）
 *                    ⇒ **拒绝集合、错误码、定位信息与改前逐位一致**（D-102 ①）
 *                    ⇒ **导入路径的对外行为一字未变**。
 *                    ⚠️ **等价性路径的对外行为变了（向冻结头靠拢）**：
 *                    `EquivalentBinary` **从不调** `ValidateMove` ⇒ 改前它把
 *                    **枚举字段越界的二进制块**判成「可解析」（拿自己去比自己时
 *                    甚至判 `equal = 1`）⇒ 改后记录读端即拒 ⇒
 *                    `XnCl_Equivalent` 返回 `XN_IO_MALFORMED` ⇒ 正是冻结头
 *                    `@retval XN_IO_MALFORMED 数据不可解析` 的口径。
 *                    **零 ABI**：公共头一字未动（本波**未**改任何公共头）。
 *      2026-10-21  rev8  W198：清掉 `XnClOpts.form` 的**残余读点**（D-109 ③）——
 *                    `form` 是**公共结构体 `XnClOpts` 的字段** ⇒ 宿主**可构造** ⇒
 *                    属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫
 *                    **自身**成了缺陷。处置：新增内部 `sClFormOk(const XnClForm&)`
 *                    （**按位取值** `sEnumRaw` + **按整数值**比 ⇒ 对越界值安全）
 *                    ⇒ 三个公共入口的**形态守卫**（`XnCl_Export` / `XnCl_Import` /
 *                    `XnCl_Equivalent`，各 **1** 处）改走它；三处**归一化副本**的
 *                    形态分派（各 **1** 处）改 `sEnumRaw(o.form)`。**值域集合、拒绝
 *                    集合与错误码一字未动**（仍只拒 `TEXT` / `BINARY` 之外者、仍报
 *                    `XN_BAD_PARAM`，D-102 ①）⇒ **合法路径逐位不变**。
 *                    **零 ABI**：公共头**一字未动**（本波**未**改任何公共头）。
 *      2026-10-20  rev7  W109：文本 CL 的 `link` **新增名字值** `STATION`（D-149）——
 *                    `XnLinkKind` 的 `XN_LINK_STATION = 5` 已由 W105 冻结进
 *                    `Toolpath.h`（**既有值 0..4 一个未动**）⇒ 本层补齐两处"不认识
 *                    它"的地方：① 文本形态的**名字表** `kLinkNames` **末尾追加**
 *                    `"STATION"`（`kLinkCount` 5 → 6 ⇒ **既有 5 个名字的下标一个
 *                    不变** ⇒ **既有 CL 文件逐字节不变**）；② `ValidateMove` 的
 *                    `link` **值域白名单追加** `XN_LINK_STATION`（**错误码与判据的
 *                    先后次序一字不动**，D-102 ① ⇒ 只多出一个合法值，值域外仍报
 *                    `XN_CLFIELD_LINK`）。**二进制形态不需改**：link 以 u32 **原始值**
 *                    承载（值 5 直接落盘）⇒ 读端按 u32 还原 ⇒ **自动兼容**。
 *                    **写端越界读审计（结论：有检查）**：文本导出在写 `link=` **之前**
 *                    逐记录先过 `ValidateMove`（`ExportText` 的记录循环）⇒ 越界
 *                    `link` 判 `XN_CLFIELD_LINK` ⇒ 报 `XN_IO_MALFORMED` 并**中止导出**
 *                    （**内容通道未交出**：`out->text` / `out->data` 仍为空）
 *                    ⇒ `kLinkNames[link]` 的**裸下标恒在 [0, 6) 内**
 *                    ⇒ **无越界读**。⇒ 名字表与白名单**必须同步**（白名单是裸下标的
 *                    **唯一**防线）。
 *      2026-10-20  rev6  W83：清掉"读枚举判越界"这一类 UB 的**残余读点**（D-109 ③）
 *                    ——`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ 其枚举字段属
 *                    **引擎外**的值 ⇒ 越界值**一读即 UB**（UBSan：`load of value 99,
 *                    which is not a valid value for type 'XnMoveKind'`）⇒ "先读再判"
 *                    的守卫**自身**成了缺陷。处置：新增 `sEnumRaw`（`memcpy` 只拷
 *                    **对象表示**、**不做**枚举转换 ⇒ 越界值不触发 UB）⇒
 *                    `HasArcFields` 形参取 **const 引用**（调用点不触发
 *                    lvalue-to-rvalue 转换）⇒ `ValidateMove` / `SameMove` /
 *                    文本导出 / 二进制导出**一律按整数值**判。
 *                    **值域集合与错误码一字不动**（D-102 ①：仍报 `XN_CLFIELD_KIND`
 *                    等，判据先后次序不变 ⇒ "首个违规字段"口径不变）。
 *      2026-10-20  rev5  **兑现** `CL.h:177` 的"输入数据"那一半（文件头 ⑤ 的
 *                    残留待裁）：`ImportText` **分配前**施加归一化后的
 *                    `opts->maxBytes`（超限 ⇒ `XN_IO_LIMIT` +
 *                    `XN_IOFAULT_LIMIT`）⇒ 文本导入不再无字节上限。
 *                    `opts` 是 `XnCl_Import` 归一化后的**局部副本** ⇒ 入参
 *                    **不被改写**；宿主传 **> 0** 的值**原样保留** ⇒ 合法路径
 *                    与 rev4 **逐位一致**（只多出"输入字节数 > 宿主上限"这一个
 *                    拒绝分支——而那正是宿主自己要的上限）。
 *      2026-10-20  rev4  **兑现** `XnClOpts` 的"引擎默认"限额契约（文件头 ⑤ 由
 *                    "待裁"改为"已修复"）：新增内部 `ResolveOpts()`（返回**局部副本**，
 *                    绝不改写调用方的 `XnClOpts`），在 `XnCl_Export` / `XnCl_Import` /
 *                    `XnCl_Equivalent` 三个公共入口**各归一化一次**——`maxBytes <= 0`
 *                    ⇒ 1 GiB（1073741824 字节，二进制 GiB）、`maxMoves <= 0` ⇒ 1e8
 *                    （100000000 条），随后 **9 处**比较点（`maxMoves` **6** 处 +
 *                    `maxBytes` **3** 处）全部用归一化后的值。宿主传
 *                    **> 0** 的值**原样保留** ⇒ 合法路径行为与 rev3 **逐位一致**；
 *                    传 **<= 0** 时由"立刻 `XN_IO_LIMIT`"改为"走引擎默认路径"。
 *                    另补文件头缺口 ⑤ 的**残留待裁**（文本导入未施加 `maxBytes`）。
 *      2026-10-20  rev3  删死常量 `kDefaultMaxMoves`（1e8）——它承载的是冻结头
 *                    承诺的"引擎默认 Move 条数上限"，而实现**从不归一化**
 *                    `opts->maxMoves` ⇒ 该默认**从未兑现**（功能缺口，已登记
 *                    文件头 ⑤ 并报负责人；补它会改行为 ⇒ 本轮不补）。零行为变更。
 *      2026-10-20  rev2  修正 rev1 的一处**键序缺陷**：文本导出把 `center=`
 *                    误放在 `axis=` 之后（冻结头文法要求它在 `full=` 之后），
 *                    导致自身导出的文本无法被自身解析（实测往返失败）——已按
 *                    冻结头文法改正；另补 gap ④（二进制形态无记录级 CRC）。
 *      2026-10-20  rev1  初版（W25 实现组：L12 CL 数据编解码）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IO/CL.h"
#include "XN/IO/XNFormat.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

// ── 常量（格式事实）────────────────────────────────────────────────────────
constexpr int32_t kAlign = 8;            ///< Arena 分配对齐
constexpr int32_t kClMajor = 1;          ///< CL 格式主版本（不兼容变更 ⇒ +1）
constexpr int32_t kClMinor = 0;          ///< CL 格式次版本（仅追加 ⇒ +1）
constexpr int32_t kClBinaryHeader = 16;  ///< 二进制形态头字节数
constexpr int32_t kClRecordBytes = 168;  ///< 二进制形态单记录字节数
constexpr uint32_t kClMagic = 0x4C434E58u;  ///< 魔数：字节 'X','N','C','L'
constexpr int64_t kDefaultMaxBytes = 1073741824LL;  ///< 默认字节上限 1 GiB（二进制）
constexpr int32_t kDefaultMaxMoves = 100000000;      ///< 默认 Move 条数上限 1e8
constexpr int32_t kTextInitCapacity = 4096;          ///< 文本缓冲初始容量
constexpr int32_t kNumBufBytes = 64;                 ///< 数值格式化缓冲字节数
constexpr int32_t kTokenBufBytes = 64;               ///< 解析记号缓冲字节数
constexpr double kAxisLenTol = 1e-9;                 ///< 单位向量长度判等容差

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

/// 圆弧类 kind 集合（与 IR 实现一致，见文件头缺口 ①）。
///
/// @note **按整数值判**（D-109 ③）：`kind` 是**公共结构体**的字段 ⇒ 宿主可构造
///       ⇒ 属**引擎外**的值 ⇒ 越界值一读即 UB。形参取 **const 引用** ⇒ 调用点
///       不触发 lvalue-to-rvalue 转换；体内按位取值后**按整数值**比。
bool HasArcFields(const XnMoveKind& kind) {
    const int32_t k = sEnumRaw(kind);                // **按位取值**（不读枚举值）
    return k == XN_MOVE_ARC || k == XN_MOVE_HELIX || k == XN_MOVE_TROCHOID;
}

/// `XnClOpts.form` 是否为**合法形态**（**按整数值判**，D-109 ③）。
///
/// @param form 形态（**按位取值**判 ⇒ 对越界值安全）
/// @return 非 0 = 合法形态（`XN_CL_FORM_TEXT` / `XN_CL_FORM_BINARY`）
///
/// @note `form` 是**公共结构体 `XnClOpts` 的字段** ⇒ 宿主可构造 ⇒ 属**引擎外**的值
///       ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**成了缺陷（D-109 ③）。
///       形参取 **const 引用** ⇒ 调用点**不触发** lvalue-to-rvalue 转换；体内
///       **按位取值**后**按整数值**比 ⇒ **判据与错误码一字未动**（D-102 ①）。
bool sClFormOk(const XnClForm& form)
{
    const int32_t f = sEnumRaw(form);       // **按位取值**（不读枚举值）
    return f == XN_CL_FORM_TEXT || f == XN_CL_FORM_BINARY;
}

/// 归一化 `XnClOpts`（**返回局部副本**；绝不改写调用方的结构体）。
///
/// @param in 宿主给定的选项（可空 ⇒ 返回全默认）。
/// @return 归一化后的选项副本。
///
/// @note 冻结头 `CL.h:177-178` 承诺 `maxBytes <= 0` ⇒ 引擎默认 1 GiB、
///       `maxMoves <= 0` ⇒ 引擎默认 1e8——**实现必须兑现**（`AGENTS.md §1` 规则 2：
///       资料与实现冲突时先按资料写）。归一化**只在公共入口做一次**，此后所有
///       比较点都用归一化后的值。
/// @note 宿主传 **> 0** 的值时**原样保留**——合法路径行为与归一化前**逐位一致**。
///       本层**不**做"不可放宽到超过引擎默认"的夹取：`CL.h` 只承诺"`<= 0` = 默认"，
///       夹取会改变宿主显式传大值时的行为（`XNFormat.h:183` 的夹取契约只属于
///       `XnFormatLimits`，那里由 `ResolveLimits` 兑现）。
XnClOpts ResolveOpts(const XnClOpts* in) {
    XnClOpts out;
    memset(&out, 0, sizeof(out));
    if (in == nullptr) {
        out.structSize = static_cast<int32_t>(sizeof(XnClOpts));
        out.maxBytes = kDefaultMaxBytes;
        out.maxMoves = kDefaultMaxMoves;
        return out;
    }
    out = *in;
    if (out.maxBytes <= 0) {
        out.maxBytes = kDefaultMaxBytes;
    }
    if (out.maxMoves <= 0) {
        out.maxMoves = kDefaultMaxMoves;
    }
    return out;
}

// ── 位级工具（实数有限性判据不用数学库：按 IEEE-754 指数位判，别处不依赖）──
bool IsFiniteF64(double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    return ((bits >> 52) & 0x7FFu) != 0x7FFu;
}

/// 取实数的位模式（用于"逐位相同"比较）。
uint64_t F64Bits(double v) {
    uint64_t bits = 0;
    memcpy(&bits, &v, sizeof(bits));
    return bits;
}

/// 两个实数是否**逐位相同**（区分 `0.0` 与 `-0.0`）。
bool SameF64(double a, double b) { return F64Bits(a) == F64Bits(b); }

// ── 枚举名字表（名字由标识符去前缀派生；**顺序即枚举值顺序**）────────────
const char* const kKindNames[] = {
    "RAPID", "FEED", "ARC", "HELIX", "TROCHOID",
    "LEAD_IN", "LEAD_OUT", "DRILL", "DWELL", "ARC_MORPH",
};
constexpr int32_t kKindCount = 10;

const char* const kSpeedNames[] = {"RPM", "SURFACE"};
constexpr int32_t kSpeedCount = 2;

const char* const kPlaneNames[] = {"NONE", "XY", "XZ", "YZ"};
constexpr int32_t kPlaneCount = 4;

const char* const kSenseNames[] = {"CCW", "CW"};
constexpr int32_t kSenseCount = 2;

const char* const kCompNames[] = {"OFF", "LEFT", "RIGHT"};
constexpr int32_t kCompCount = 3;

/* **`link` 名字表（W109 / D-149）**：下标 ⇔ `XnLinkKind` 值**一一对应**
 *   ⇒ 表的下标即枚举值 ⇒ 读端 `ReadEnum` 返下标、写端 `kLinkNames[link]` 取名字，
 *   两侧恒等。**追加必须在末尾**（既有下标一个不变 ⇒ **既有 CL 文件逐字节不变**），
 *   且**必须与 `ValidateMove` 的 `link` 白名单同步**（白名单是写端裸下标的**唯一**
 *   越界防线 ⇒ 表长 6 ⇒ 白名单必须恰好覆盖 {0..5}）。*/
const char* const kLinkNames[] = {"NONE", "CUT", "RETRACT", "SUB_BEGIN", "SUB_END", "STATION"};
constexpr int32_t kLinkCount = 6;

/// 按名字查枚举值（线性扫描；确定性；未登记 ⇒ 失败）。
bool EnumFromName(const char* const* names, int32_t count, const char* token,
                  int32_t tokenLen, int32_t* out) {
    for (int32_t i = 0; i < count; ++i) {
        const char* n = names[i];
        int32_t k = 0;
        while (k < tokenLen && n[k] != '\0') {
            if (n[k] != token[k]) {
                break;
            }
            ++k;
        }
        if (k == tokenLen && n[k] == '\0') {
            *out = i;
            return true;
        }
    }
    return false;
}

// ── 文本构建器（Arena 分配；超限即 `XN_IO_LIMIT`；输出恒 NUL 结尾）────────
struct TextBuf {
    XnArena* arena;   ///< 所属 Arena
    char*    data;    ///< 缓冲首地址（Arena 内分配；扩容时旧块不回收）
    int64_t  bytes;   ///< 已写字节数（不含结尾 NUL）
    int64_t  capacity;///< 缓冲容量（含结尾 NUL 位）
    int64_t  limit;   ///< 字节上限（超限即 `XN_IO_LIMIT`）
};

/// 预留容量（按需翻倍；**分配前**先对上限）。
XnStatus TextReserve(TextBuf* tb, int64_t need) {
    if (need < 0) {
        return XN_BAD_PARAM;
    }
    if (need + 1 > tb->limit) {
        return XN_IO_LIMIT;
    }
    if (tb->data != nullptr && tb->capacity >= need + 1) {
        return XN_OK;
    }
    int64_t cap = (tb->capacity > 0) ? tb->capacity : kTextInitCapacity;
    while (cap < need + 1) {
        if (cap > tb->limit / 2) {
            cap = tb->limit + 1;
            break;
        }
        cap *= 2;
    }
    if (cap > tb->limit + 1) {
        cap = tb->limit + 1;
    }
    void* raw = nullptr;
    const XnStatus st = XnArena_Alloc(tb->arena, cap, kAlign, &raw);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (tb->bytes > 0) {
        memcpy(raw, tb->data, static_cast<size_t>(tb->bytes));
    }
    tb->data = static_cast<char*>(raw);
    tb->capacity = cap;
    return XN_OK;
}

/// 初始化文本缓冲。
XnStatus TextInit(TextBuf* tb, XnArena* arena, int64_t limit) {
    tb->arena = arena;
    tb->data = nullptr;
    tb->bytes = 0;
    tb->capacity = 0;
    tb->limit = (limit > 0) ? limit : kDefaultMaxBytes;
    return TextReserve(tb, 0);
}

/// 追加字节串。
XnStatus TextAppend(TextBuf* tb, const char* s, int64_t len) {
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    const XnStatus st = TextReserve(tb, tb->bytes + len);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (len > 0) {
        memcpy(tb->data + tb->bytes, s, static_cast<size_t>(len));
    }
    tb->bytes += len;
    return XN_OK;
}

/// 追加字面串。
XnStatus TextAppendLit(TextBuf* tb, const char* s) {
    return TextAppend(tb, s, static_cast<int64_t>(strlen(s)));
}

/// 追加一个字符。
XnStatus TextAppendChar(TextBuf* tb, char c) { return TextAppend(tb, &c, 1); }

/// 追加实数（`%.17g`；**精度不可配置**）。
XnStatus TextAppendF64(TextBuf* tb, double v) {
    char buf[kNumBufBytes];
    const int n = snprintf(buf, sizeof(buf), "%.17g", v);
    if (n < 0 || static_cast<int64_t>(n) >= static_cast<int64_t>(sizeof(buf))) {
        return XN_IO_MALFORMED;
    }
    return TextAppend(tb, buf, static_cast<int64_t>(n));
}

/// 追加整数（十进制）。
XnStatus TextAppendInt(TextBuf* tb, int64_t v) {
    char buf[kNumBufBytes];
    const int n = snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(v));
    if (n < 0 || static_cast<int64_t>(n) >= static_cast<int64_t>(sizeof(buf))) {
        return XN_IO_MALFORMED;
    }
    return TextAppend(tb, buf, static_cast<int64_t>(n));
}

/// 追加布尔（`0` / `1`）。
XnStatus TextAppendFlag(TextBuf* tb, int32_t v) {
    return TextAppendLit(tb, (v != 0) ? "1" : "0");
}

/// 收尾（补 NUL 结尾）。
XnStatus TextFinish(TextBuf* tb) {
    const XnStatus st = TextReserve(tb, tb->bytes);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    tb->data[tb->bytes] = '\0';
    return XN_OK;
}

// ── 文本形态解析（**按序取键**，不做名字查找）─────────────────────────────
/// 行游标（游标只在行内前进；不跨行）。
struct LineCursor {
    const char* p;       ///< 当前游标
    const char* end;     ///< 行尾（不含）
    int64_t     offset;  ///< 行首在缓冲中的字节偏移（诊断用）
};

/// 匹配字面量（不匹配即失败，**不跳过**）。
bool LitMatch(LineCursor* c, const char* lit) {
    const size_t n = strlen(lit);
    if (static_cast<size_t>(c->end - c->p) < n) {
        return false;
    }
    if (memcmp(c->p, lit, n) != 0) {
        return false;
    }
    c->p += n;
    return true;
}

/// 跳过行内空白（仅限空格与制表符）。
void SkipBlanks(LineCursor* c) {
    while (c->p < c->end && (*c->p == ' ' || *c->p == '\t')) {
        ++c->p;
    }
}

/// 读十进制整数（溢出即失败）。
bool ReadInt(LineCursor* c, int64_t* out) {
    bool neg = false;
    if (c->p < c->end && (*c->p == '-' || *c->p == '+')) {
        neg = (*c->p == '-');
        ++c->p;
    }
    if (c->p >= c->end || *c->p < '0' || *c->p > '9') {
        return false;
    }
    uint64_t acc = 0;
    while (c->p < c->end && *c->p >= '0' && *c->p <= '9') {
        const uint64_t digit = static_cast<uint64_t>(*c->p - '0');
        if (acc > (UINT64_MAX - digit) / 10u) {
            return false;
        }
        acc = acc * 10u + digit;
        ++c->p;
    }
    const uint64_t mag = neg ? (0u - acc) : acc;
    *out = static_cast<int64_t>(mag);
    return true;
}

/// 读实数（正确舍入的 `strtod`；**非有限值即失败**）。
bool ReadF64(LineCursor* c, double* out) {
    char token[kTokenBufBytes];
    int32_t n = 0;
    while (c->p < c->end) {
        const char ch = *c->p;
        const bool part = (ch >= '0' && ch <= '9') || ch == '+' || ch == '-' ||
                          ch == '.' || ch == 'e' || ch == 'E';
        if (!part) {
            break;
        }
        if (n >= static_cast<int32_t>(sizeof(token)) - 1) {
            return false;
        }
        token[n] = ch;
        ++n;
        ++c->p;
    }
    if (n == 0) {
        return false;
    }
    token[n] = '\0';
    char* endp = nullptr;
    const double v = strtod(token, &endp);
    if (endp != token + n) {
        return false;   // 记号未被完整消费（如 `1e`）
    }
    if (!IsFiniteF64(v)) {
        return false;
    }
    *out = v;
    return true;
}

/// 读向量 `(a,b,c)`。
bool ReadVec3(LineCursor* c, double* v) {
    if (!LitMatch(c, "(")) {
        return false;
    }
    if (!ReadF64(c, &v[0])) {
        return false;
    }
    if (!LitMatch(c, ",")) {
        return false;
    }
    if (!ReadF64(c, &v[1])) {
        return false;
    }
    if (!LitMatch(c, ",")) {
        return false;
    }
    if (!ReadF64(c, &v[2])) {
        return false;
    }
    return LitMatch(c, ")");
}

/// 读枚举名（查名字表；未登记即失败）。
bool ReadEnum(LineCursor* c, const char* const* names, int32_t count, int32_t* out) {
    const char* begin = c->p;
    while (c->p < c->end && *c->p != ' ' && *c->p != ')' && *c->p != '\t') {
        ++c->p;
    }
    const int32_t len = static_cast<int32_t>(c->p - begin);
    if (len == 0) {
        return false;
    }
    return EnumFromName(names, count, begin, len, out);
}

/// 读 `0` / `1`。
bool ReadFlag(LineCursor* c, int32_t* out) {
    if (c->p + 1 > c->end) {
        return false;
    }
    if (c->p[0] == '0' && c->p[1] != '0' && c->p[1] != '1') {
        *out = 0;
        c->p += 1;
        return true;
    }
    if (c->p[0] == '1' && c->p[1] != '0' && c->p[1] != '1') {
        *out = 1;
        c->p += 1;
        return true;
    }
    return false;
}

/// 解析一条记录行（**固定键序**；任何偏差即失败）。
bool ParseRecordLine(LineCursor* c, XnMove* mv) {
    memset(mv, 0, sizeof(*mv));
    mv->structSize = static_cast<int32_t>(sizeof(XnMove));
    int32_t iv = 0;
    if (!LitMatch(c, "M ")) {
        return false;
    }
    if (!LitMatch(c, "kind=") || !ReadEnum(c, kKindNames, kKindCount, &iv)) {
        return false;
    }
    mv->kind = static_cast<XnMoveKind>(iv);
    if (!LitMatch(c, " tool=")) {
        return false;
    }
    int64_t i64 = 0;
    if (!ReadInt(c, &i64) || i64 < 0 || i64 > 2147483647LL) {
        return false;
    }
    mv->tool = static_cast<int32_t>(i64);
    if (!LitMatch(c, " pt=") || !ReadVec3(c, &mv->pt.x)) {
        return false;
    }
    if (!LitMatch(c, " axis=") || !ReadVec3(c, &mv->axis.x)) {
        return false;
    }
    if (!LitMatch(c, " feed=") || !ReadF64(c, &mv->feed)) {
        return false;
    }
    if (!LitMatch(c, " spd=") || !ReadEnum(c, kSpeedNames, kSpeedCount, &iv)) {
        return false;
    }
    mv->speedMode = static_cast<XnSpeedMode>(iv);
    if (!LitMatch(c, " rpm=") || !ReadF64(c, &mv->rpm)) {
        return false;
    }
    if (!LitMatch(c, " rpmMax=") || !ReadF64(c, &mv->rpmMax)) {
        return false;
    }
    if (!LitMatch(c, " arc=") || !ReadEnum(c, kPlaneNames, kPlaneCount, &iv)) {
        return false;
    }
    mv->arcPlane = static_cast<XnArcPlane>(iv);
    if (!LitMatch(c, " sense=") || !ReadEnum(c, kSenseNames, kSenseCount, &iv)) {
        return false;
    }
    mv->arcSense = static_cast<XnArcSense>(iv);
    if (!LitMatch(c, " full=") || !ReadFlag(c, &mv->arcFull)) {
        return false;
    }
    if (!LitMatch(c, " center=") || !ReadVec3(c, &mv->center.x)) {
        return false;
    }
    if (!LitMatch(c, " radius=") || !ReadF64(c, &mv->radius)) {
        return false;
    }
    if (!LitMatch(c, " comp=") || !ReadEnum(c, kCompNames, kCompCount, &iv)) {
        return false;
    }
    mv->comp = static_cast<XnCompMode>(iv);
    if (!LitMatch(c, " link=") || !ReadEnum(c, kLinkNames, kLinkCount, &iv)) {
        return false;
    }
    mv->link = static_cast<XnLinkKind>(iv);
    if (!LitMatch(c, " jv=") || !ReadFlag(c, &mv->jointValid)) {
        return false;
    }
    if (!LitMatch(c, " a=") || !ReadF64(c, &mv->a)) {
        return false;
    }
    if (!LitMatch(c, " b=") || !ReadF64(c, &mv->b)) {
        return false;
    }
    if (!LitMatch(c, " c=") || !ReadF64(c, &mv->c)) {
        return false;
    }
    SkipBlanks(c);
    return c->p == c->end;
}

/// 文本形态解析器（逐行前进；不修改源数据）。
struct TextParser {
    const uint8_t* data;  ///< 源字节（借用视图；**只读**）
    int64_t len;          ///< 源字节数
    int64_t pos;          ///< 当前读位置
    int32_t line;         ///< 当前行号（1 起）
    int32_t nMoves;       ///< 声明的记录条数
    int32_t index;        ///< 已读记录条数
};

/// 取下一行（不含行尾；`\r` 被剥除——行尾差异不是语义差异）。
bool TextNextLine(TextParser* p, LineCursor* c) {
    if (p->pos >= p->len) {
        return false;
    }
    const int64_t begin = p->pos;
    int64_t end = begin;
    while (end < p->len && p->data[end] != '\n') {
        ++end;
    }
    int64_t next = end;
    if (next < p->len) {
        ++next;   // 吃掉 '\n'
    }
    int64_t trimmed = end;
    if (trimmed > begin && p->data[trimmed - 1] == '\r') {
        --trimmed;
    }
    c->p = reinterpret_cast<const char*>(p->data + begin);
    c->end = reinterpret_cast<const char*>(p->data + trimmed);
    c->offset = begin;
    p->pos = next;
    ++p->line;
    return true;
}

// ── 记录校验（IR 不变量 + 字段取值域）────────────────────────────────────
/// 校验一条 Move；返回**首个**违规字段（`XN_CLFIELD_NONE` = 合法）。
XnClField ValidateMove(const XnMove& mv) {
    /* **按位取值**（D-109 ③）：`XnMove` 是**公共结构体**、宿主**可以**构造 ⇒ 其
       枚举字段属**引擎外**的值 ⇒ 越界值**一读即 UB** ⇒ "先读再判"的守卫**自身**
       成了缺陷。故下面**按整数值**判 ⇒ **值域集合与错误码一字不动**（D-102 ①：
       仍报 `XN_CLFIELD_KIND` / `_SPEEDMODE` / `_ARCPLANE` / `_ARCSENSE` / `_COMP` /
       `_LINK`，且**判据的先后次序**不变 ⇒ "首个违规字段"的口径不变）。*/
    const int32_t kindRaw = sEnumRaw(mv.kind);        // **按位取值**（不读枚举值）
    if (kindRaw < XN_MOVE_RAPID || kindRaw > XN_MOVE_ARC_MORPH) {
        return XN_CLFIELD_KIND;
    }
    if (mv.tool < 0) {
        return XN_CLFIELD_TOOL;
    }
    const int32_t speedRaw = sEnumRaw(mv.speedMode);  // **按位取值**（不读枚举值）
    if (speedRaw != XN_SPEED_RPM && speedRaw != XN_SPEED_SURFACE) {
        return XN_CLFIELD_SPEEDMODE;
    }
    const int32_t planeRaw = sEnumRaw(mv.arcPlane);   // **按位取值**（不读枚举值）
    if (planeRaw != XN_ARC_NONE && planeRaw != XN_ARC_XY &&
        planeRaw != XN_ARC_XZ && planeRaw != XN_ARC_YZ) {
        return XN_CLFIELD_ARCPLANE;
    }
    const int32_t senseRaw = sEnumRaw(mv.arcSense);   // **按位取值**（不读枚举值）
    if (senseRaw != XN_ARC_CCW && senseRaw != XN_ARC_CW) {
        return XN_CLFIELD_ARCSENSE;
    }
    if (mv.arcFull != 0 && mv.arcFull != 1) {
        return XN_CLFIELD_ARCFULL;
    }
    const int32_t compRaw = sEnumRaw(mv.comp);        // **按位取值**（不读枚举值）
    if (compRaw != XN_COMP_OFF && compRaw != XN_COMP_LEFT && compRaw != XN_COMP_RIGHT) {
        return XN_CLFIELD_COMP;
    }
    const int32_t linkRaw = sEnumRaw(mv.link);        // **按位取值**（不读枚举值）
    if (linkRaw != XN_LINK_NONE && linkRaw != XN_LINK_CUT && linkRaw != XN_LINK_RETRACT &&
        linkRaw != XN_LINK_SUB_BEGIN && linkRaw != XN_LINK_SUB_END &&
        linkRaw != XN_LINK_STATION) {                  // W109 / D-149：**追加**一个合法值
        return XN_CLFIELD_LINK;
    }
    if (mv.jointValid != 0 && mv.jointValid != 1) {
        return XN_CLFIELD_JOINTVALID;
    }
    if (!IsFiniteF64(mv.feed)) {
        return XN_CLFIELD_FEED;
    }
    if (!IsFiniteF64(mv.rpm)) {
        return XN_CLFIELD_RPM;
    }
    if (!IsFiniteF64(mv.rpmMax)) {
        return XN_CLFIELD_RPMMAX;
    }
    if (!IsFiniteF64(mv.pt.x) || !IsFiniteF64(mv.pt.y) || !IsFiniteF64(mv.pt.z)) {
        return XN_CLFIELD_PT;
    }
    if (!IsFiniteF64(mv.axis.x) || !IsFiniteF64(mv.axis.y) || !IsFiniteF64(mv.axis.z)) {
        return XN_CLFIELD_AXIS;
    }
    if (!IsFiniteF64(mv.center.x) || !IsFiniteF64(mv.center.y) || !IsFiniteF64(mv.center.z)) {
        return XN_CLFIELD_CENTER;
    }
    if (!IsFiniteF64(mv.radius)) {
        return XN_CLFIELD_RADIUS;
    }
    if (!IsFiniteF64(mv.a) || !IsFiniteF64(mv.b) || !IsFiniteF64(mv.c)) {
        return XN_CLFIELD_A;
    }
    // 刀轴恒为单位向量（与 IR 的写入端判据同口径：不修正，只拒绝）
    const double ax = mv.axis.x;
    const double ay = mv.axis.y;
    const double az = mv.axis.z;
    const double lenSq = ax * ax + ay * ay + az * az;
    if (!IsFiniteF64(lenSq)) {
        return XN_CLFIELD_AXIS;
    }
    if (fabs(sqrt(lenSq) - 1.0) > kAxisLenTol) {
        return XN_CLFIELD_AXIS;
    }
    if (HasArcFields(mv.kind) && !(mv.radius > 0.0)) {
        return XN_CLFIELD_RADIUS;
    }
    return XN_CLFIELD_NONE;
}

/// 逐位比较两条记录（**排除** `structSize` 与保留位 `pad0`）。
bool SameMove(const XnMove& l, const XnMove& r, XnClField* field) {
    if (sEnumRaw(l.kind) != sEnumRaw(r.kind)) { *field = XN_CLFIELD_KIND; return false; }
    if (l.tool != r.tool) { *field = XN_CLFIELD_TOOL; return false; }
    if (!SameF64(l.pt.x, r.pt.x) || !SameF64(l.pt.y, r.pt.y) ||
        !SameF64(l.pt.z, r.pt.z)) {
        *field = XN_CLFIELD_PT;
        return false;
    }
    if (!SameF64(l.axis.x, r.axis.x) || !SameF64(l.axis.y, r.axis.y) ||
        !SameF64(l.axis.z, r.axis.z)) {
        *field = XN_CLFIELD_AXIS;
        return false;
    }
    if (!SameF64(l.feed, r.feed)) { *field = XN_CLFIELD_FEED; return false; }
    if (sEnumRaw(l.speedMode) != sEnumRaw(r.speedMode)) {
        *field = XN_CLFIELD_SPEEDMODE;
        return false;
    }
    if (!SameF64(l.rpm, r.rpm)) { *field = XN_CLFIELD_RPM; return false; }
    if (!SameF64(l.rpmMax, r.rpmMax)) { *field = XN_CLFIELD_RPMMAX; return false; }
    if (sEnumRaw(l.arcPlane) != sEnumRaw(r.arcPlane)) {
        *field = XN_CLFIELD_ARCPLANE;
        return false;
    }
    if (sEnumRaw(l.arcSense) != sEnumRaw(r.arcSense)) {
        *field = XN_CLFIELD_ARCSENSE;
        return false;
    }
    if (l.arcFull != r.arcFull) { *field = XN_CLFIELD_ARCFULL; return false; }
    if (!SameF64(l.center.x, r.center.x) || !SameF64(l.center.y, r.center.y) ||
        !SameF64(l.center.z, r.center.z)) {
        *field = XN_CLFIELD_CENTER;
        return false;
    }
    if (!SameF64(l.radius, r.radius)) { *field = XN_CLFIELD_RADIUS; return false; }
    if (sEnumRaw(l.comp) != sEnumRaw(r.comp)) { *field = XN_CLFIELD_COMP; return false; }
    if (sEnumRaw(l.link) != sEnumRaw(r.link)) { *field = XN_CLFIELD_LINK; return false; }
    if (l.jointValid != r.jointValid) { *field = XN_CLFIELD_JOINTVALID; return false; }
    if (!SameF64(l.a, r.a)) { *field = XN_CLFIELD_A; return false; }
    if (!SameF64(l.b, r.b)) { *field = XN_CLFIELD_B; return false; }
    if (!SameF64(l.c, r.c)) { *field = XN_CLFIELD_C; return false; }
    *field = XN_CLFIELD_NONE;
    return true;
}

}  // namespace

// ── 导出 ──────────────────────────────────────────────────────────────────
namespace {

/// 导出文本形态（可 diff / 可版本控制 / 人工审查）。
XnStatus ExportText(const XnToolpath* tp, const XnClOpts* opts, XnArena* arena,
                    XnClResult* out) {
    const int32_t nMoves = XnToolpath_Count(tp);
    if (nMoves > opts->maxMoves) {
        return XN_IO_LIMIT;
    }
    const char* nl = (opts->crlf != 0) ? "\r\n" : "\n";
    TextBuf tb;
    XnStatus st = TextInit(&tb, arena, opts->maxBytes);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = TextAppendLit(&tb, "%XN-CL ");
    if (XN_SUCCEEDED(st)) {
        st = TextAppendInt(&tb, kClMajor);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendChar(&tb, '.');
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendInt(&tb, kClMinor);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, nl);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, "%FORM TEXT");
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, nl);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, "%UNIT MM");
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, nl);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, "%MOVE ");
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendInt(&tb, nMoves);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, nl);
    }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        st = XnToolpath_At(tp, i, &mv);
        if (!XN_SUCCEEDED(st)) {
            break;
        }
        const XnClField bad = ValidateMove(*mv);
        if (bad != XN_CLFIELD_NONE) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            return XN_IO_MALFORMED;
        }
        st = TextAppendLit(&tb, "M kind=");
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kKindNames[sEnumRaw(mv->kind)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " tool=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendInt(&tb, mv->tool);
        }
        const double* vecs[2] = {&mv->pt.x, &mv->axis.x};
        const char* keys[2] = {" pt=(", " axis=("};
        for (int32_t v = 0; XN_SUCCEEDED(st) && v < 2; ++v) {
            st = TextAppendLit(&tb, keys[v]);
            for (int32_t k = 0; XN_SUCCEEDED(st) && k < 3; ++k) {
                if (k > 0) {
                    st = TextAppendChar(&tb, ',');
                }
                if (XN_SUCCEEDED(st)) {
                    st = TextAppendF64(&tb, vecs[v][k]);
                }
            }
            if (XN_SUCCEEDED(st)) {
                st = TextAppendChar(&tb, ')');
            }
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " feed=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendF64(&tb, mv->feed);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " spd=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kSpeedNames[sEnumRaw(mv->speedMode)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " rpm=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendF64(&tb, mv->rpm);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " rpmMax=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendF64(&tb, mv->rpmMax);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " arc=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kPlaneNames[sEnumRaw(mv->arcPlane)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " sense=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kSenseNames[sEnumRaw(mv->arcSense)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " full=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendFlag(&tb, mv->arcFull);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " center=(");
        }
        {
            const double* ctr = &mv->center.x;
            for (int32_t k = 0; XN_SUCCEEDED(st) && k < 3; ++k) {
                if (k > 0) {
                    st = TextAppendChar(&tb, ',');
                }
                if (XN_SUCCEEDED(st)) {
                    st = TextAppendF64(&tb, ctr[k]);
                }
            }
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendChar(&tb, ')');
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " radius=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendF64(&tb, mv->radius);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " comp=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kCompNames[sEnumRaw(mv->comp)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " link=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, kLinkNames[sEnumRaw(mv->link)]);
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, " jv=");
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendFlag(&tb, mv->jointValid);
        }
        const double* abc[3] = {&mv->a, &mv->b, &mv->c};
        const char* abckeys[3] = {" a=", " b=", " c="};
        for (int32_t v = 0; XN_SUCCEEDED(st) && v < 3; ++v) {
            st = TextAppendLit(&tb, abckeys[v]);
            if (XN_SUCCEEDED(st)) {
                st = TextAppendF64(&tb, *abc[v]);
            }
        }
        if (XN_SUCCEEDED(st)) {
            st = TextAppendLit(&tb, nl);
        }
    }
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = TextAppendLit(&tb, "%END ");
    if (XN_SUCCEEDED(st)) {
        st = TextAppendInt(&tb, nMoves);
    }
    if (XN_SUCCEEDED(st)) {
        st = TextAppendLit(&tb, nl);
    }
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    st = TextFinish(&tb);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    out->nMoves = nMoves;
    out->nLines = nMoves + 5;
    out->bytes = tb.bytes;
    out->data = reinterpret_cast<const uint8_t*>(tb.data);
    out->text = tb.data;
    return XN_OK;
}

/// 导出紧凑二进制形态（定长记录；字段布局由标量线型唯一决定）。
XnStatus ExportBinary(const XnToolpath* tp, const XnClOpts* opts, XnArena* arena,
                      XnClResult* out) {
    const int32_t nMoves = XnToolpath_Count(tp);
    if (nMoves > opts->maxMoves) {
        return XN_IO_LIMIT;
    }
    const int64_t total = static_cast<int64_t>(kClBinaryHeader) +
                          static_cast<int64_t>(nMoves) * static_cast<int64_t>(kClRecordBytes);
    if (total > opts->maxBytes) {
        return XN_IO_LIMIT;   // 分配前中止
    }
    XnFormatWriter* w = nullptr;
    XnStatus st = XnFormat_Writer_Create(arena, &w);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    const uint32_t magic = kClMagic;
    const uint16_t major = static_cast<uint16_t>(kClMajor);
    const uint16_t minor = static_cast<uint16_t>(kClMinor);
    const uint32_t count = static_cast<uint32_t>(nMoves);
    const uint32_t flags = 0u;
    st = XnFormat_Writer_Put(w, XN_FMT_U32, &magic, 1);
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Writer_Put(w, XN_FMT_U16, &major, 1);
    }
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Writer_Put(w, XN_FMT_U16, &minor, 1);
    }
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Writer_Put(w, XN_FMT_U32, &count, 1);
    }
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Writer_Put(w, XN_FMT_U32, &flags, 1);
    }
    for (int32_t i = 0; XN_SUCCEEDED(st) && i < nMoves; ++i) {
        const XnMove* mv = nullptr;
        st = XnToolpath_At(tp, i, &mv);
        if (!XN_SUCCEEDED(st)) {
            break;
        }
        const XnClField bad = ValidateMove(*mv);
        if (bad != XN_CLFIELD_NONE) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            return XN_IO_MALFORMED;
        }
        /* **按位取值**（D-109 ③）：枚举字段**一读即 UB** ⇒ 越界值一读即 UB ⇒ 改
           按位取整数值再转 `uint32_t`（**不做枚举转换**）⇒ 写出的字节与改前
           **逐位相同**（域内取值本就非负 ⇒ 两种写法同值）。*/
        const uint32_t kind = static_cast<uint32_t>(sEnumRaw(mv->kind));
        const int32_t tool = mv->tool;
        const uint32_t spd = static_cast<uint32_t>(sEnumRaw(mv->speedMode));
        const uint32_t plane = static_cast<uint32_t>(sEnumRaw(mv->arcPlane));
        const uint32_t sense = static_cast<uint32_t>(sEnumRaw(mv->arcSense));
        const uint32_t comp = static_cast<uint32_t>(sEnumRaw(mv->comp));
        const uint32_t link = static_cast<uint32_t>(sEnumRaw(mv->link));
        const uint32_t jv = static_cast<uint32_t>(mv->jointValid);
        const uint32_t full = static_cast<uint32_t>(mv->arcFull);
        const uint32_t pad = 0u;
        const double* dbl[16] = {&mv->feed, &mv->rpm, &mv->rpmMax,
                                 &mv->pt.x, &mv->pt.y, &mv->pt.z,
                                 &mv->axis.x, &mv->axis.y, &mv->axis.z,
                                 &mv->center.x, &mv->center.y, &mv->center.z,
                                 &mv->radius, &mv->a, &mv->b, &mv->c};
        st = XnFormat_Writer_Put(w, XN_FMT_U32, &kind, 1);
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_I32, &tool, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &spd, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &plane, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &sense, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &comp, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &link, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &jv, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &full, 1); }
        if (XN_SUCCEEDED(st)) { st = XnFormat_Writer_Put(w, XN_FMT_U32, &pad, 1); }
        for (int32_t k = 0; XN_SUCCEEDED(st) && k < 16; ++k) {
            st = XnFormat_Writer_Put(w, XN_FMT_F64, dbl[k], 1);
        }
    }
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    int64_t bytes = 0;
    const uint8_t* data = XnFormat_Writer_Data(w, &bytes);
    out->nMoves = nMoves;
    out->nLines = 0;
    out->bytes = bytes;
    out->data = data;
    out->text = nullptr;
    return XN_OK;
}

}  // namespace

XnStatus XnCl_Export(const XnToolpath* tp, const XnClOpts* opts, XnArena* arena,
                     XnClResult* out) {
    if (tp == nullptr || opts == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnClOpts))) {
        return XN_BAD_PARAM;
    }
    if (!sClFormOk(opts->form)) {
        return XN_BAD_PARAM;   // 形态须明确给出，不由内容猜测
    }
    const XnClOpts o = ResolveOpts(opts);   // 归一化一次（局部副本；不改写调用方）
    out->fault = XN_IOFAULT_OK;
    out->nMoves = 0;
    out->nLines = 0;
    out->bytes = 0;
    out->data = nullptr;
    out->text = nullptr;
    out->toolpath = nullptr;
    out->line = 0;
    out->moveIndex = -1;
    out->offset = -1;
    if (sEnumRaw(o.form) == XN_CL_FORM_TEXT) {
        return ExportText(tp, &o, arena, out);
    }
    return ExportBinary(tp, &o, arena, out);
}

// ── 导入 ──────────────────────────────────────────────────────────────────
namespace {

/// 文本形态：解析头部四行（版本 / 形态 / 单位 / 记录数）。
XnStatus ParseTextHeader(TextParser* p, XnClResult* out) {
    LineCursor c;
    if (!TextNextLine(p, &c)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = p->pos;
        return XN_IO_MALFORMED;
    }
    if (!LitMatch(&c, "%XN-CL ")) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    int64_t major = 0;
    int64_t minor = 0;
    if (!ReadInt(&c, &major) || !LitMatch(&c, ".") || !ReadInt(&c, &minor)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    SkipBlanks(&c);
    if (c.p != c.end) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    if (major != kClMajor || minor > kClMinor) {
        out->fault = XN_IOFAULT_VERSION;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_VERSION;
    }
    if (!TextNextLine(p, &c) || !LitMatch(&c, "%FORM TEXT") || c.p != c.end) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    if (!TextNextLine(p, &c) || !LitMatch(&c, "%UNIT MM") || c.p != c.end) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    if (!TextNextLine(p, &c) || !LitMatch(&c, "%MOVE ")) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    int64_t n = 0;
    if (!ReadInt(&c, &n) || n < 0) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    SkipBlanks(&c);
    if (c.p != c.end) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    p->nMoves = static_cast<int32_t>(n);
    return XN_OK;
}

/// 文本形态：解析下一条记录（**不修改源数据**）。
XnStatus ParseTextRecord(TextParser* p, XnMove* mv, XnClResult* out) {
    LineCursor c;
    if (!TextNextLine(p, &c)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = p->pos;
        return XN_IO_MALFORMED;
    }
    if (!ParseRecordLine(&c, mv)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p->line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    return XN_OK;
}

/// 二进制形态：读头部（魔数 / 版本 / 记录数 / 标志）。
XnStatus ReadBinaryHeader(XnFormatReader* r, int32_t* nMoves, XnClResult* out) {
    uint32_t magic = 0;
    uint16_t major = 0;
    uint16_t minor = 0;
    uint32_t count = 0;
    uint32_t flags = 0;
    XnStatus st = XnFormat_Reader_Get(r, XN_FMT_U32, &magic, 1);
    if (XN_SUCCEEDED(st)) { st = XnFormat_Reader_Get(r, XN_FMT_U16, &major, 1); }
    if (XN_SUCCEEDED(st)) { st = XnFormat_Reader_Get(r, XN_FMT_U16, &minor, 1); }
    if (XN_SUCCEEDED(st)) { st = XnFormat_Reader_Get(r, XN_FMT_U32, &count, 1); }
    if (XN_SUCCEEDED(st)) { st = XnFormat_Reader_Get(r, XN_FMT_U32, &flags, 1); }
    if (!XN_SUCCEEDED(st)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->offset = r->pos;
        return XN_IO_MALFORMED;
    }
    if (magic != kClMagic) {
        out->fault = XN_IOFAULT_MAGIC;
        out->offset = 0;
        return XN_IO_MALFORMED;
    }
    if (major != kClMajor || minor > kClMinor) {
        out->fault = XN_IOFAULT_VERSION;
        out->offset = 4;
        return XN_IO_VERSION;
    }
    if (flags != 0u) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->offset = 12;
        return XN_IO_MALFORMED;
    }
    if (count > static_cast<uint32_t>(2147483647u)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->offset = 8;
        return XN_IO_MALFORMED;
    }
    *nMoves = static_cast<int32_t>(count);
    return XN_OK;
}

/// 二进制记录里 **6 个枚举字段**的值域白名单（**按整数值判**；**不转枚举**）。
///
/// @param u 记录已读入的 9 个 u32 原始字段（`u[0]`..`u[6]` 是枚举字段）
/// @return 非 0 = 六个字段**全部**落在各自枚举的值域内
///
/// @note ★ **先按整数值比范围、再转枚举**（W245）：把外部字节**直接**
///       `static_cast<XnMoveKind>(u[0])` 转成枚举，在**值域外**时本身就是
///       **未定义行为**（[expr.static.cast]/10）⇒ 判定必须发生在**转换之前**，
///       且判定用**整数值**（与 `sEnumRaw` 的按位取值同一思路）。
/// @note 判据与 `ValidateMove` 的**逐条白名单一字不差**（D-102 ①）：六个枚举的
///       枚举项都是 **0..N 连续**（`Toolpath.h:137-193`）⇒ 「`<= N`」与「落在
///       枚举项集合内」**等价** ⇒ 拒绝集合**不变** ⇒ 失败时的错误码与定位信息
///       与改前**逐位一致**。
bool sBinaryEnumsInDomain(const uint32_t* u)
{
    if (u[0] > static_cast<uint32_t>(XN_MOVE_ARC_MORPH)) { return false; }  // kind
    if (u[2] > static_cast<uint32_t>(XN_SPEED_SURFACE)) { return false; }   // speedMode
    if (u[3] > static_cast<uint32_t>(XN_ARC_YZ)) { return false; }           // arcPlane
    if (u[4] > static_cast<uint32_t>(XN_ARC_CW)) { return false; }            // arcSense
    if (u[5] > static_cast<uint32_t>(XN_COMP_RIGHT)) { return false; }       // comp
    if (u[6] > static_cast<uint32_t>(XN_LINK_STATION)) { return false; }      // link
    return true;
}

/// 二进制形态：读一条定长记录（168 字节）。
XnStatus ReadBinaryRecord(XnFormatReader* r, XnMove* mv, XnClResult* out,
                          int32_t index) {
    memset(mv, 0, sizeof(*mv));
    mv->structSize = static_cast<int32_t>(sizeof(XnMove));
    uint32_t u[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
    double d[16] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    XnStatus st = XnFormat_Reader_Get(r, XN_FMT_U32, &u[0], 1);
    for (int32_t k = 1; XN_SUCCEEDED(st) && k < 9; ++k) {
        st = XnFormat_Reader_Get(r, XN_FMT_U32, &u[k], 1);
    }
    uint32_t pad = 0;
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Reader_Get(r, XN_FMT_U32, &pad, 1);
    }
    for (int32_t k = 0; XN_SUCCEEDED(st) && k < 16; ++k) {
        st = XnFormat_Reader_Get(r, XN_FMT_F64, &d[k], 1);
    }
    if (!XN_SUCCEEDED(st)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->moveIndex = index;
        out->offset = r->pos;
        return XN_IO_MALFORMED;
    }
    if (pad != 0u) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->moveIndex = index;
        out->offset = r->pos;
        return XN_IO_MALFORMED;
    }
    /* ★ **枚举字段的值域校验必须发生在转换之前**（W245 / M4）：`u[]` 是**外部
     *   文件字节** ⇒ 值由外部文件决定 ⇒ 转成枚举的那一步在**值域外**时就是
     *   **未定义行为** ⇒ 故这里**先按整数值**判范围，**判过才转**。
     *   失败信息与改前**逐位一致**：`ValidateMove` 的兜底路径给的是
     *   `XN_IO_MALFORMED` ＋ `XN_IOFAULT_MALFORMED` ＋ `moveIndex` ＋
     *   **记录首字节**的 `offset`（`ImportBinary` 的同一口径）⇒ 改前改后
     *   **对外行为一字未变**（D-102 ①）。 */
    if (!sBinaryEnumsInDomain(u)) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->moveIndex = index;
        out->offset = kClBinaryHeader + static_cast<int64_t>(index) * kClRecordBytes;
        return XN_IO_MALFORMED;
    }
    mv->kind = static_cast<XnMoveKind>(u[0]);
    mv->tool = static_cast<int32_t>(u[1]);
    mv->speedMode = static_cast<XnSpeedMode>(u[2]);
    mv->arcPlane = static_cast<XnArcPlane>(u[3]);
    mv->arcSense = static_cast<XnArcSense>(u[4]);
    mv->comp = static_cast<XnCompMode>(u[5]);
    mv->link = static_cast<XnLinkKind>(u[6]);
    mv->jointValid = static_cast<int32_t>(u[7]);
    mv->arcFull = static_cast<int32_t>(u[8]);
    mv->feed = d[0];
    mv->rpm = d[1];
    mv->rpmMax = d[2];
    mv->pt.x = d[3];
    mv->pt.y = d[4];
    mv->pt.z = d[5];
    mv->axis.x = d[6];
    mv->axis.y = d[7];
    mv->axis.z = d[8];
    mv->center.x = d[9];
    mv->center.y = d[10];
    mv->center.z = d[11];
    mv->radius = d[12];
    mv->a = d[13];
    mv->b = d[14];
    mv->c = d[15];
    return XN_OK;
}

/// 导入文本形态。
///
/// @param opts **归一化后的**选项副本（`XnCl_Import` 已用 `ResolveOpts()` 归一
///        过一次 ⇒ `opts->maxBytes` / `opts->maxMoves` 恒 > 0）。
///
/// @note 输入字节上限（`CL.h:177`：`maxBytes` 覆盖"导出结果 / **输入数据**"）：
///       **分配前**判定（ADR-11）——超限的输入连解析都不开始（rev5 补上；
///       rev4 前**文本导入全程不读** `maxBytes` ⇒ 文本导入**无字节上限**）。
XnStatus ImportText(const uint8_t* data, int64_t len, const XnClOpts* opts,
                    XnArena* arena, XnClResult* out) {
    if (len > opts->maxBytes) {
        out->fault = XN_IOFAULT_LIMIT;
        return XN_IO_LIMIT;
    }
    TextParser p;
    p.data = data;
    p.len = len;
    p.pos = 0;
    p.line = 0;
    p.nMoves = 0;
    p.index = 0;
    XnStatus st = ParseTextHeader(&p, out);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (p.nMoves > opts->maxMoves) {
        out->fault = XN_IOFAULT_LIMIT;
        out->line = 4;
        return XN_IO_LIMIT;
    }
    XnToolpath* tp = nullptr;
    st = XnToolpath_Create(arena, &tp);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (p.nMoves > 0) {
        st = XnToolpath_Reserve(tp, p.nMoves);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    for (int32_t i = 0; i < p.nMoves; ++i) {
        XnMove mv;
        st = ParseTextRecord(&p, &mv, out);
        if (!XN_SUCCEEDED(st)) {
            out->moveIndex = i;
            return st;
        }
        /* ★ **已知缺口（W249）**：`ValidateMove` 算出的 `bad`（**哪个字段**非法）
         *   在**导入路径**上**被丢弃**——只用作 `!= XN_CLFIELD_NONE` 判据 ⇒ 出参
         *   `XnClResult` **没有** `field` 成员可写 ⇒ 宿主只拿到「记录下标
         *   （`moveIndex`）+ 位置（`line`）」，**拿不到字段名**。冻结头 `CL.h` 的
         *   `XnCl_Import` `@note` **已按现状订正**（W249，纯注释 ⇒ 零 ABI）
         *   ⇒ 契约与实现一致。补字段名须走**新结构体 + 新入口**（另立项）。 */
        const XnClField bad = ValidateMove(mv);
        if (bad != XN_CLFIELD_NONE) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            out->line = p.line;
            return XN_IO_MALFORMED;
        }
        st = XnToolpath_Push(tp, &mv);
        if (!XN_SUCCEEDED(st)) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            out->line = p.line;
            return XN_IO_MALFORMED;
        }
    }
    // 结束标记（复核条数）
    LineCursor c;
    if (!TextNextLine(&p, &c) || !LitMatch(&c, "%END ")) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p.line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    int64_t n = 0;
    if (!ReadInt(&c, &n) || n != p.nMoves) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p.line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    SkipBlanks(&c);
    if (c.p != c.end) {
        out->fault = XN_IOFAULT_MALFORMED;
        out->line = p.line;
        out->offset = c.offset;
        return XN_IO_MALFORMED;
    }
    // 尾部只允许空行
    while (TextNextLine(&p, &c)) {
        SkipBlanks(&c);
        if (c.p != c.end) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->line = p.line;
            out->offset = c.offset;
            return XN_IO_MALFORMED;
        }
    }
    out->toolpath = tp;
    out->nMoves = p.nMoves;
    return XN_OK;
}

/// 导入紧凑二进制形态。
XnStatus ImportBinary(const uint8_t* data, int64_t len, const XnClOpts* opts,
                      XnArena* arena, XnClResult* out) {
    if (len < kClBinaryHeader) {
        out->fault = XN_IOFAULT_TRUNCATED;
        out->offset = len;
        return XN_IO_MALFORMED;
    }
    if (len > opts->maxBytes) {
        out->fault = XN_IOFAULT_LIMIT;
        return XN_IO_LIMIT;
    }
    XnFormatReader r;
    XnStatus st = XnFormat_Reader_Init(&r, data, len);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    int32_t nMoves = 0;
    st = ReadBinaryHeader(&r, &nMoves, out);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (nMoves > opts->maxMoves) {
        out->fault = XN_IOFAULT_LIMIT;
        out->offset = 8;
        return XN_IO_LIMIT;
    }
    const int64_t need = static_cast<int64_t>(kClBinaryHeader) +
                         static_cast<int64_t>(nMoves) * static_cast<int64_t>(kClRecordBytes);
    if (need > len) {
        out->fault = XN_IOFAULT_TRUNCATED;
        out->offset = len;
        return XN_IO_MALFORMED;
    }
    XnToolpath* tp = nullptr;
    st = XnToolpath_Create(arena, &tp);
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    if (nMoves > 0) {
        st = XnToolpath_Reserve(tp, nMoves);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        XnMove mv;
        st = ReadBinaryRecord(&r, &mv, out, i);
        if (!XN_SUCCEEDED(st)) {
            return st;
        }
        /* ★ **已知缺口（W249）**：`ValidateMove` 算出的 `bad`（**哪个字段**非法）
         *   在**导入路径**上**被丢弃**——只用作 `!= XN_CLFIELD_NONE` 判据 ⇒ 出参
         *   `XnClResult` **没有** `field` 成员可写 ⇒ 宿主只拿到「记录下标
         *   （`moveIndex`）+ 位置（`offset`）」，**拿不到字段名**。冻结头 `CL.h` 的
         *   `XnCl_Import` `@note` **已按现状订正**（W249，纯注释 ⇒ 零 ABI）
         *   ⇒ 契约与实现一致。补字段名须走**新结构体 + 新入口**（另立项）。 */
        const XnClField bad = ValidateMove(mv);
        if (bad != XN_CLFIELD_NONE) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            out->offset = kClBinaryHeader + static_cast<int64_t>(i) * kClRecordBytes;
            return XN_IO_MALFORMED;
        }
        st = XnToolpath_Push(tp, &mv);
        if (!XN_SUCCEEDED(st)) {
            out->fault = XN_IOFAULT_MALFORMED;
            out->moveIndex = i;
            out->offset = kClBinaryHeader + static_cast<int64_t>(i) * kClRecordBytes;
            return XN_IO_MALFORMED;
        }
    }
    out->toolpath = tp;
    out->nMoves = nMoves;
    return XN_OK;
}

}  // namespace

XnStatus XnCl_Import(const uint8_t* data, int64_t len, const XnClOpts* opts,
                     XnArena* arena, XnClResult* out) {
    if (data == nullptr || opts == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (len < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnClOpts))) {
        return XN_BAD_PARAM;
    }
    if (!sClFormOk(opts->form)) {
        return XN_BAD_PARAM;   // 形态须明确给出，不由内容猜测
    }
    const XnClOpts o = ResolveOpts(opts);   // 归一化一次（局部副本；不改写调用方）
    out->fault = XN_IOFAULT_OK;
    out->nMoves = 0;
    out->nLines = 0;
    out->bytes = 0;
    out->data = nullptr;
    out->text = nullptr;
    out->toolpath = nullptr;
    out->line = 0;
    out->moveIndex = -1;
    out->offset = -1;
    if (sEnumRaw(o.form) == XN_CL_FORM_TEXT) {
        return ImportText(data, len, &o, arena, out);
    }
    return ImportBinary(data, len, &o, arena, out);
}

// ── 逐位等价性 ────────────────────────────────────────────────────────────
namespace {

/// 把字段标识写成出参里的**整数值**（**按位取值**；D-109 ③）。
///
/// @param f 字段标识（**按位取值**；不做枚举转换）
/// @return 该标识的整数值（写入 `XnClDiff.field`）
///
/// @note **不做枚举转换、也不直接 `static_cast<int32_t>(enum)`**（D-109 ③）：**读**
///       一个**值域外**的枚举对象即 UB ⇒ 一律走 `sEnumRaw`（`memcpy` 按位取整数
///       值）。与 `Project.cpp` 的写端**同款处置**（`Project.cpp:252`：**7** 处
///       `static_cast<int32_t>(field)` 改 `sEnumRaw(field)`）。
int32_t sClFieldRaw(const XnClField& f) { return sEnumRaw(f); }

/// 等价性路径的**记录级校验**（W253 ·「after」次序＝**先比对、后校验**）。
///
/// @param mv    与对侧**逐字段相等**的那一条记录
/// @param index 该记录下标（写入 `out->moveIndex`）
/// @param out   出参（写 `equal` / `moveIndex` / `field`）
/// @return 非 0 = 该记录**违反记录级不变量**（`out->field` 已给**真值**）
///
/// @note ★ **「after」次序的确切语义**（负责人裁定）：**先逐字段比对、后校验记录级
///       不变量**——① 两条记录**逐字段相等** ⇒ 再校验它是否满足记录级不变量 ⇒
///       不满足 ⇒ 报 `XN_IO_MALFORMED` ＋ `out->field`（**真值**＝`ValidateMove`
///       的**首个**违规字段）＋ `out->moveIndex`；② 两条记录**不等** ⇒ **照旧**报
///       「不等价」（`XN_OK` ＋ `equal = 0` ＋ `field` = 首个不等字段）——**刻意
///       口径**（文件头 ⑦）：等价性路径的职责是**逐字段比对**，「坏 vs 好」的
///       **差异信息**比「谁坏」更有用 ⇒ **两块不等时不报 MALFORMED**。
/// @note **判据同源、不重复实现**：直接复用导入路径的同一个 `ValidateMove`
///       （**19 条判据一个不增、一个不改**，D-102 ①）⇒ 二进制形态的**枚举域 6 条**
///       已由 W245 的记录读端（`sBinaryEnumsInDomain`）兜住 ⇒ 此处**不会**再触发
///       它们（**已覆盖 ≠ 漏覆盖**）；文本形态的**枚举域 6 条 + `tool` + 两个标志 +
///       8 条有限性**已由文本读端兜住 ⇒ 此处**只补**「刀轴非单位」与「圆弧
///       `radius <= 0`」两条。二进制形态则**补 13 条**（`tool` / 两个标志 / 8 条
///       有限性 / 刀轴非单位 / 圆弧 `radius <= 0`）。
/// @note **左右同值**：两条记录**逐字段相等** ⇒ 校验任一侧**同结果** ⇒ 只校验左侧。
bool EquivalentRecordLegal(const XnMove& mv, int32_t index, XnClDiff* out) {
    const XnClField bad = ValidateMove(mv);
    if (bad == XN_CLFIELD_NONE) {
        return true;
    }
    out->equal = 0;
    out->moveIndex = index;
    out->field = sClFieldRaw(bad);
    return false;
}

/// 二进制形态的等价性比对（逐条读、逐字段比；**不分配**）。
XnStatus EquivalentBinary(const XnClBlob* a, const XnClBlob* b, const XnClOpts* opts,
                           XnClDiff* out) {
    XnFormatReader ra;
    XnFormatReader rb;
    XnStatus st = XnFormat_Reader_Init(&ra, a->data, a->bytes);
    if (XN_SUCCEEDED(st)) {
        st = XnFormat_Reader_Init(&rb, b->data, b->bytes);
    }
    if (!XN_SUCCEEDED(st)) {
        return st;
    }
    XnClResult tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.structSize = static_cast<int32_t>(sizeof(XnClResult));
    int32_t na = 0;
    int32_t nb = 0;
    st = ReadBinaryHeader(&ra, &na, &tmp);
    if (XN_SUCCEEDED(st)) {
        st = ReadBinaryHeader(&rb, &nb, &tmp);
    }
    if (!XN_SUCCEEDED(st)) {
        out->moveIndex = tmp.moveIndex;
        out->field = XN_CLFIELD_NONE;
        return XN_IO_MALFORMED;
    }
    if (na > opts->maxMoves || nb > opts->maxMoves) {
        out->moveIndex = -1;
        out->field = XN_CLFIELD_NONE;
        return XN_IO_LIMIT;
    }
    const int32_t n = (na < nb) ? na : nb;
    for (int32_t i = 0; i < n; ++i) {
        XnMove ma;
        XnMove mb;
        st = ReadBinaryRecord(&ra, &ma, &tmp, i);
        if (XN_SUCCEEDED(st)) {
            st = ReadBinaryRecord(&rb, &mb, &tmp, i);
        }
        if (!XN_SUCCEEDED(st)) {
            out->moveIndex = i;
            out->field = XN_CLFIELD_NONE;
            return XN_IO_MALFORMED;
        }
        XnClField field = XN_CLFIELD_NONE;
        if (!SameMove(ma, mb, &field)) {
            out->equal = 0;
            out->moveIndex = i;
            out->field = sClFieldRaw(field);
            out->left = ma;
            out->right = mb;
            return XN_OK;
        }
        /* ★ W253（「after」次序＝**先比对、后校验**）：两条记录**逐字段相等** ⇒ 再校验
         *   它是否满足记录级不变量 ⇒ 不满足 ⇒ `XN_IO_MALFORMED` ＋ `out->field`
         *   （**真值**）＋ `out->moveIndex` ⇒ **兑现**冻结头 `XnCl_Equivalent` 的
         *   `@retval XN_IO_MALFORMED 数据不可解析（详见 out->field / out->moveIndex）`。
         *   ⚠️ **刻意口径**（文件头 ⑦）：两块**不等**时**照旧**报「不等价」
         *   （`XN_OK` ＋ `equal = 0` ＋ `field` = 首个不等字段）⇒ 「坏 vs 好」报的是
         *   **差异**（更有用），不是「谁坏」。 */
        if (!EquivalentRecordLegal(ma, i, out)) {
            return XN_IO_MALFORMED;
        }
    }
    out->equal = (na == nb) ? 1 : 0;
    out->moveIndex = (na == nb) ? -1 : n;
    out->field = XN_CLFIELD_NONE;
    return XN_OK;
}

/// 文本形态的等价性比对（逐行读、逐字段比；**不分配**）。
XnStatus EquivalentText(const XnClBlob* a, const XnClBlob* b, const XnClOpts* opts,
                        XnClDiff* out) {
    TextParser pa;
    TextParser pb;
    pa.data = a->data;
    pa.len = a->bytes;
    pa.pos = 0;
    pa.line = 0;
    pa.nMoves = 0;
    pa.index = 0;
    pb.data = b->data;
    pb.len = b->bytes;
    pb.pos = 0;
    pb.line = 0;
    pb.nMoves = 0;
    pb.index = 0;
    XnClResult tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.structSize = static_cast<int32_t>(sizeof(XnClResult));
    XnStatus st = ParseTextHeader(&pa, &tmp);
    if (XN_SUCCEEDED(st)) {
        st = ParseTextHeader(&pb, &tmp);
    }
    if (!XN_SUCCEEDED(st)) {
        out->moveIndex = -1;
        out->field = XN_CLFIELD_NONE;
        return XN_IO_MALFORMED;
    }
    if (pa.nMoves > opts->maxMoves || pb.nMoves > opts->maxMoves) {
        out->moveIndex = -1;
        out->field = XN_CLFIELD_NONE;
        return XN_IO_LIMIT;
    }
    const int32_t n = (pa.nMoves < pb.nMoves) ? pa.nMoves : pb.nMoves;
    for (int32_t i = 0; i < n; ++i) {
        XnMove ma;
        XnMove mb;
        st = ParseTextRecord(&pa, &ma, &tmp);
        if (XN_SUCCEEDED(st)) {
            st = ParseTextRecord(&pb, &mb, &tmp);
        }
        if (!XN_SUCCEEDED(st)) {
            out->moveIndex = i;
            out->field = XN_CLFIELD_NONE;
            return XN_IO_MALFORMED;
        }
        XnClField field = XN_CLFIELD_NONE;
        if (!SameMove(ma, mb, &field)) {
            out->equal = 0;
            out->moveIndex = i;
            out->field = sClFieldRaw(field);
            out->left = ma;
            out->right = mb;
            return XN_OK;
        }
        /* ★ W253（「after」次序＝**先比对、后校验**）：两条记录**逐字段相等** ⇒ 再校验
         *   它是否满足记录级不变量 ⇒ 不满足 ⇒ `XN_IO_MALFORMED` ＋ `out->field`
         *   （**真值**）＋ `out->moveIndex` ⇒ **兑现**冻结头 `XnCl_Equivalent` 的
         *   `@retval XN_IO_MALFORMED 数据不可解析（详见 out->field / out->moveIndex）`。
         *   ⚠️ **刻意口径**（文件头 ⑦）：两块**不等**时**照旧**报「不等价」
         *   （`XN_OK` ＋ `equal = 0` ＋ `field` = 首个不等字段）⇒ 「坏 vs 好」报的是
         *   **差异**（更有用），不是「谁坏」。 */
        if (!EquivalentRecordLegal(ma, i, out)) {
            return XN_IO_MALFORMED;
        }
    }
    out->equal = (pa.nMoves == pb.nMoves) ? 1 : 0;
    out->moveIndex = (pa.nMoves == pb.nMoves) ? -1 : n;
    out->field = XN_CLFIELD_NONE;
    return XN_OK;
}

}  // namespace

XnStatus XnCl_Equivalent(const XnClBlob* a, const XnClBlob* b, const XnClOpts* opts,
                          XnClDiff* out) {
    if (a == nullptr || b == nullptr || opts == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (a->bytes < 0 || b->bytes < 0) {
        return XN_BAD_PARAM;
    }
    if (opts->structSize != static_cast<int32_t>(sizeof(XnClOpts))) {
        return XN_BAD_PARAM;
    }
    if (!sClFormOk(opts->form)) {
        return XN_BAD_PARAM;
    }
    const XnClOpts o = ResolveOpts(opts);   // 归一化一次（局部副本；不改写调用方）
    out->equal = 0;
    out->moveIndex = -1;
    out->field = XN_CLFIELD_NONE;
    memset(&out->left, 0, sizeof(out->left));
    memset(&out->right, 0, sizeof(out->right));
    if (sEnumRaw(o.form) == XN_CL_FORM_TEXT) {
        return EquivalentText(a, b, &o, out);
    }
    return EquivalentBinary(a, b, &o, out);
}

const char* XnCl_FieldText(XnClField field) {
    switch (field) {
    case XN_CLFIELD_KIND: return "XN_CLFIELD_KIND";
    case XN_CLFIELD_TOOL: return "XN_CLFIELD_TOOL";
    case XN_CLFIELD_PT: return "XN_CLFIELD_PT";
    case XN_CLFIELD_AXIS: return "XN_CLFIELD_AXIS";
    case XN_CLFIELD_FEED: return "XN_CLFIELD_FEED";
    case XN_CLFIELD_SPEEDMODE: return "XN_CLFIELD_SPEEDMODE";
    case XN_CLFIELD_RPM: return "XN_CLFIELD_RPM";
    case XN_CLFIELD_RPMMAX: return "XN_CLFIELD_RPMMAX";
    case XN_CLFIELD_ARCPLANE: return "XN_CLFIELD_ARCPLANE";
    case XN_CLFIELD_ARCSENSE: return "XN_CLFIELD_ARCSENSE";
    case XN_CLFIELD_ARCFULL: return "XN_CLFIELD_ARCFULL";
    case XN_CLFIELD_CENTER: return "XN_CLFIELD_CENTER";
    case XN_CLFIELD_RADIUS: return "XN_CLFIELD_RADIUS";
    case XN_CLFIELD_COMP: return "XN_CLFIELD_COMP";
    case XN_CLFIELD_LINK: return "XN_CLFIELD_LINK";
    case XN_CLFIELD_JOINTVALID: return "XN_CLFIELD_JOINTVALID";
    case XN_CLFIELD_A: return "XN_CLFIELD_A";
    case XN_CLFIELD_B: return "XN_CLFIELD_B";
    case XN_CLFIELD_C: return "XN_CLFIELD_C";
    case XN_CLFIELD_NONE:
    default: return "XN_CLFIELD_UNKNOWN";
    }
}
