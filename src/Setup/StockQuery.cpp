/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   StockQuery.cpp
 *  模块:   setup（L5 工艺建模） / stockquery（残料模型查询接口）
 *  职责:   残料模型的创建、统计与只读查询面 / 写入面
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **残料模型在本实现里是什么**：一个**逐列高度场**——毛坯包围盒切成 `nx × ny`
 *      列，每列记"材料顶面 `topZ`"/"已加工基准面 `floorZ`"/"该列自身切到的最低面
 *      `baseZ`"（**双底列**，rev9 / W147）+ 切过标记；契约的
 *      `XnStockProbe.topZ`/`floorZ`/`capThk` **本就是列语义**（`StockQuery.h:112-121`）。
 *      《06 篇》§4.3 的**分层体素 + RLE** 是存储层优化（内部结构未冻结），不冒充。
 *      **内部表示怎么挂上去**：公共头只冻结了摘要字段（`XnStockModel` 的 8 个），
 *      没有放内部数据的指针 ⇒ 用**"首成员 + 魔数"**（内部结构以 `XnStockModel` 为首
 *      成员，对外交出 `&internal.head`；魔数识别"本实现创建的模型"）。
 *      **只依赖毛坯的解析包围盒**：盒与棒可解析求包围盒 ⇒ **不依赖几何内核**，残料
 *      模型可建；实体/网格毛坯须 XK 包围盒查询 ⇒ 降级 `XN_NOT_IMPLEMENTED`（诚实桩）。
 *      **诚实桩清单**（本工程以 `-DXN_WITH_XK=OFF` 构建）：① `XnStockModel_Create`
 *      （实体/网格/无毛坯三种毛坯）：缺 **XK 的包围盒查询**（盒与棒已真实实现）。
 *      **不受降级影响**：其余全部入口（清单见下方"导出"）均**真实实现**（含 W-5 起
 *      真实实现的 `XnStockQuery_Corner` / `XnStockQuery_LayerContour`）。
 *
 *      **派生壁（rev8 / W141）**：`XnStockQuery_WallDist` / `XnStockQuery_Boundary`
 *      **已真实实现**——壁是**从相邻列的台阶导出**的**轴对齐阶梯壁**（06 篇 §4.2
 *      的"边界曲线"那半边的**可实现子集**）⇒ **零新增存储**（不挂模型）、
 *      **不依赖 XK**、**零维护**（每次调用现算）⇒ 模型更新路径一个字节不动。
 *      ⚠️ **精度 O(cellXY)**（0.25mm）：阶梯壁**不是**精确曲面距离 ⇒ **不得**用它
 *      分辨小于 `cellXY` 的特征。⚠️ **零消费者**：仓内**无生产调用方**（清根族本身
 *      是几何桩）⇒ **本波的实现是"为未来铺路"**，**不是"功能已交付"**。
 *
 *      **残料列是「双底列」（rev9 / W147）**：列单元 ＝ `{T = 残料总顶, F = 本地
 *      已加工基准面, B = 该列自身切到的最低面, machined}`——**F 与 B 必须分开**
 *      （角区列自身从未被切 ⇒ `B` ＝ 毛坯底、而邻域已加工到 30 ⇒ `F` ＝ 30 ⇒
 *      `F ≠ B` ⇒ 残料帽厚 `T − F` 在角区列上**才有意义**）；**零 ABI**（`B` 是
 *      **内部量**、不触发 D-153 ③；列单元 24 B ⇒ 32 B）；**写面分离**：
 *      `TrimColumn` ＝ **回填**（材料只减不增），`XnStockModel_SetFloor` ＝
 *      **抬高基准面**（**只写 F**，材料账与体积账一概不动）⇒ ⚠️ `SetFloor`
 *      **零消费者**（消费路径是机测量回写，下一波接线）⇒ **不是"功能已交付"**。
 *
 *      **可达性判定已真实实现（rev11 / W272）**：`XnStockQuery_Reach` 由**诚实桩**
 *      改为**真实现**（桩因"须『特征 → 列』的几何映射（XK 侧）"**复核后不成立**：
 *      特征带位置代表点 `at` ⇒ "点 → 列"是列高度场内部的 O(1) 换算 ⇒ **可得**）。
 *      **判据**（`r_est` ＝ **F 场台阶估计器**给出的保守自由半径下界）：残料帽厚
 *      落在窗口 `[tMin, tMax]`（`<= 0` ＝ 不限）**且** `r_est >= toolR` ⇒ 可达；
 *      **保守带**（`r_est < toolR <= r_est + cellXY`）⇒ 判**不可达**；**出参
 *      `minPocketR` 仍报 T 场的量**（语义不动）⇒ **与判据用的 F 场值不是同一个数**
 *      （公共头 `:526-530`）。⚠️ **零消费者** ⇒ **为未来铺路**，非"已交付"。
 *
 *      **角区提取与层轮廓已真实实现（W-5，0.7.0 第 5 波）**：两个 WHOLE 桩改为
 *      **真实实现**——判据**只依赖列高度场**（**零 XK 依赖**）⇒ 默认构型
 *      `XN_WITH_XK=OFF` 下**真实可用**；⚠️ **残余局限**：`normal` 是**派生**的水
 *      平基准面法向、**面限定不可答**、暂存区**固定容量**；⚠️ **零消费者** ⇒ **为
 *      未来铺路**，非"已交付"。判据 / 口径 / 失败契约 / 聚合口径的**正本**见变更
 *      `rev13` 与两入口处的注释，契约缺口见 ⑮ / ⑯。
 *
 *      **契约缺口登记（现象 → 依据 → 处置 → 待裁）**：
 *
 *      ① **残料模型的内部结构未冻结**：现象——`XN/Setup/Setup.h:138-149` 的
 *         `XnStockModel` 只有摘要字段，**没有任何放内部数据的指针**；而
 *         `XN/Setup/StockQuery.h` 的十四个查询入口都要读内部数据。
 *         依据——《06 篇》§4.3 明写"已冻结的 `XnStockModel` 只有 6 个统计字段，
 *         是 Stats 出参，**内部结构尚未冻结** —— 以下为本文提议，待 20 篇立项"；
 *         《06 篇》§7 缺口 L5-c 同款登记。
 *         处置——本实现取**实现私有**的内部布局（首成员 + 魔数），**不进
 *         公共头、不承诺 ABI**；公共头的摘要字段含义不变。
 *         待裁——20 篇立项时冻结内部视图（届时应把 `nx/ny/nLayer/cellXY/
 *         layerDZ` 之外的字段一并冻结）。
 *
 *      ② **"新模型从哪来"与"来源声明"的先后**：现象——`XnStockModel_Create`
 *         没有来源形参，而 `XnStockModel_SetSource` 明写"当模型当前已是预测
 *         来源而 `src` 要求权威时**拒绝**切换"（`XN/Setup/StockQuery.h:455-461`）。
 *         若新建模型一律标成"预测"，则**权威模型永远产生不出来**，写入口
 *         `MarkMachined*` 将恒返 `XN_BAD_PARAM`，整条权威更新路径不可达。
 *         处置——本实现让**新建模型处于"来源未指定"**（`source =
 *         `XN_STOCKSRC_NONE`，`predicted = 0`），由调用方**显式声明**来源；
 *         这与契约的"调用方须从毛坯重建模型后再做权威更新"（同上）自洽，
 *         且满足本头不变量"`source == XN_STOCKSRC_PREDICTED` 当且仅当
 *         `predicted != 0`"（NONE 与预测互斥，二者皆假，成立）。
 *         待裁——是否给 `XnStockModel_Create` 增加来源形参（需解冻公共头）。
 *
 *      ③ **口袋半径只有下界**：现象——`XnStockProbe.minPocketR` 记"该处刀具
 *         可达的最小口袋半径"（`XN/Setup/StockQuery.h:109`），而精确的最小
 *         内切圆半径属**边界曲线**那半边表示（06 篇 §4.2）。
 *         处置——本实现给出**逐列高度场可算的下界估计**（到最近"高出本列"
 *         的材料的水平距离，误差量级 `cellXY`），并在注释中标明是估计。
 *         待裁——边界曲线那半边落地后，改为取精确值。
 *
 *      ④ **毛坯坐标系的原点约定未规定**：现象——`XnStock.frame` 给的是原点
 *         与三轴，但**原点在毛坯的哪个位置**（底面中心？几何中心？）契约没说。
 *         处置——本实现取工程常见约定：**原点在底面中心，局部 Z 取 `[0, h]`**；
 *         并**要求三轴为单位正交右手系**（否则 `XN_BAD_PARAM`）——**零帧不被
 *         当作单位系**（不静默修正）。
 *         待裁——毛坯坐标系的原点约定是否应进契约。
 *
 *      ⑤ **查询面无分区通道**：`XnStockQuery_*` 一律**没有 `part` 形参**
 *         （残料模型不是分区实体，是 Arena 里的借用视图），故 `geomSet` 的
 *         存活校验**无处落地**（无分区对象可查）。
 *         处置——面限定类入口（`Region` 的 `face >= 0`、`FaceMachined`）不谎称
 *         校验过句柄；`Region` 的面限定分支直接降级（见下）。
 *         待裁——残料模型是否应挂到分区实体表上以获得句柄校验能力。
 *
 *      ⑥ **"还有没有料"的判定口径（逐列 vs 体量账）**：现象——`TrimColumn` 把 `floorZ`
 *         抬到 `topZ` ⇒ 旧实现按 `capThk` 判"无残料"，体量账却仍计入 `zFloor` 以
 *         下的材料 ⇒ 两条口径矛盾（漏料 ⇒ 过切）。依据——06 篇 §4.5。
 *         处置——改按**列顶相对毛坯底面**判（`floorZ` 只答"切到哪了"），区域
 *         `residualVol` 与模型体量账同口径。**待裁**——`capThk` 对被切过的列恒为
 *         0，若清根要用它判窗口须改公共头定义（待批准）；详见 `Probe` 处注释。
 *
 *      ⑦ **"已加工面标记"在"来源未指定"时不可采信**：现象——`NONE` 来源的模型按
 *         列位读出 `XN_MACHINED_NO` ⇒ **假断言**"没被切削过"。依据——本头"已加工面
 *         标记是本头最要紧的一条"。处置——只有**权威来源**读出 `YES`/`NO`，预测与
 *         未指定一律 `NA`（**收紧**，不产生过切风险）；写面仍宽松。**待裁**——写读
 *         宽严不对称是否收紧写面（不收紧）。
 *      ⑧ **非有限浮点入参**（NaN/±Inf）：一律 `XN_BAD_PARAM`——登记见 `TrimColumn` 与 ⑨
 *      ⑨ **第三类浮点入参（结构体指针承载）**：现象——`Corner`/`Reach`/`Region` 的浮点
 *         字段藏在结构体里，NaN 让窗口/范围判据**恒为 false** ⇒ 静默答错；`Create`
 *         的毛坯 `size` 非有限会毒化包围盒。依据——D-94（按入口签名枚举 ⇒ 必然漏）。
 *         处置——逐字段 `isfinite` 校验，置于**任何落笔之前**（失败时出参未改写）；
 *         **待裁**——全树同类入口的普查待负责人另行派工（本组只覆盖 Setup 层本文件）。
 *      ⑩ **残料模型的包围盒是"可写字段"，非有限值可由调用方注入**（rev5，W82）：
 *         现象——`XnStockModel.bbMin` 是**公共头里的可写字段** ⇒ 调用方**能**在模型
 *         建出后把它改成 `NaN`/`±Inf`；而 `locateColumn` 的下标换算遇 `NaN` 得 `NaN`
 *         ⇒ 落进"模型之外"分支 ⇒ **静默答"此处无残料"/"厚度 0"/"从未被切削"** ⇒
 *         漏料 ⇒ 过切（D-98：漏报 ＝ 过切）。
 *         依据——D-94（结构体指针承载的浮点必须逐字段审计）+ D-93（精确可表示量用
 *         位模式硬判据）。
 *         处置——读 `bbMin` 的入口（`Probe`/`TopZ`/`Thickness`/`Machined`/`Region`）
 *         在**任何落笔之前**判有限 ⇒ 非有限 ⇒ `XN_BAD_PARAM`，出参未改写；**只判
 *         该入口真用到的分量** ⇒ 不做过度校验（D-94 的 `NA` 口径）。**rev6 补齐
 *         "读出面"**——`Info` 与 `Stats` 把包围盒**原样转发** ⇒ 非有限值被转发成
 *         **被毒化的视图/统计**（下游拿 `bbMin` 当被减数 ⇒ `(int32_t)NaN` ⇒ 野指针
 *         写）⇒ 在这**两个转发面**补同一判据。另——`Create` 的毛坯**原点**非有限
 *         此前只靠下游"包围盒退化"判据**偶然**兜住 ⇒ 本批把判据显式化（错误码与
 *         既有可观测行为**不变**，D-102 ①）。
 *
 *      ⑪ **残料模型的体量字段（`residualVol`/`removedVol`）非有限**（rev7，W102）：
 *         现象——两字段与包围盒**同源**（**公共头里的可写字段** ⇒ 调用方**能**改成
 *         `NaN`/`±Inf`）；`XnStockModel_Stats` 是**整结构转发** ⇒ 非有限值**原样落进**
 *         调用方的统计出参 ⇒ 下游拿它做**算术**（材料去除率等）⇒ **污染下游**。
 *         依据——D-140 的"**读出面向外给出的一切数值都要有限**"口径（0.2.0 清单
 *         第 7 项裁决"**基准与结果一视同仁**"）。
 *         处置——`XnStockModel_Stats` 在**任何落笔之前**判两字段有限 ⇒ 非有限 ⇒
 *         `XN_BAD_PARAM`，**只报错、绝不修正**，失败时 `*stats` **逐字节未改写**；
 *         **只判非有限**（`0` 是**合法值** ⇒ 不引入 `<= 0` 值域判据）、**只判被读到
 *         的字段**（D-94 的 `NA` 口径）。⚠️ **`XnStockQuery_Info` 不读体量**（出参
 *         `XnStockModelInfo` 不含体量字段）⇒ 按"不读 ⇒ 不判"**不设守卫**，该入口
 *         的体量两项**维持 `NA`**；此为**与派工单假设不同**之处，**已登记交负责人
 *         裁定**。**已订正（2026-10-23，负责人）**——原文所引"体量字段**维持如实
 *         透传**……**待裁**（D-131）"**已过期**（行号漂移 ⇒ `Setup.h:477` / `:458-476`；
 *         正文亦已写明「体量字段非有限 ⇒ `XN_BAD_PARAM`」）⇒ **与本实现一致** ⇒
 *         「须由负责人订正文字」**这一条已消解**。
 *
 *      ⑫ **"借用视图随残料模型存活"与"派生壁不挂模型"相冲突**（rev8，W141）：
 *         现象——公共头 `XN/Setup/StockQuery.h` 的 `XnStockBoundary` 契约写"点数组
 *         与起点数组均随**残料模型**存活"，而**派生壁是现算的**、**不挂模型**
 *         （挂上去就等于给模型**新增存储** ⇒ 违反本波"零新增存储"的硬要求）
 *         ⇒ 二者**不可兼得**。
 *         依据——D-175 ④："按**既有**契约实现（返回**借用视图**，寿命随模型）⇒
 *         **不得**缓存到别处 ⇒ 若发现该语义在实际使用中会出问题 ⇒ **如实报出**、
 *         **不**自行改契约。"
 *         处置——**按既有契约实现**（返回**借用视图**），并取**三条**最紧的保证：
 *         ① 视图**内容每次调用整体刷新** ⇒ **永不陈旧**（模型是**就地变更**的
 *         ⇒ 缓存派生结果会给出**过期几何** ⇒ 漏料 ⇒ 过切）；② 暂存区**线程局部**
 *         ⇒ **分区间互不干扰**（"分区即锁域"，`Core/Thread.cpp`）；③ 公共头**已
 *         要求**调用方"需跨生命周期持有请深拷贝" ⇒ 别名风险有既有出路。
 *         **存储寿命 = 线程级**（不是"随残料模型存活"）——该偏差**如实登记**。
 *         **待裁**——若将来要求"视图严格随模型"，须在 20 篇立项时给残料模型**内部
 *         私有布局**加一个派生壁缓存区（**不动公共头** ⇒ 不触发 D-153 ③），或把
 *         `XnStockQuery_Boundary` 改成**两段式**（调用方提供缓冲）。
 *
 *      ⑬ **可达性判据的口径（P6 保守带 + F 场台阶估计器）**（rev11，W272）：现象
 *         ——公共头 `StockQuery.h:514-529` 把 P6 判据**文档化**了却明写"**本波不
 *         实现**"：① `r_est` ＝ 自由半径的**下界估计**、`r_ub = r_est + cellXY`
 *         ＝ 其**上界**（带宽 ＝ 1 格 ＝ 0.25mm）⇒ 判**角区/未清**：`r_ub <
 *         prevToolR`；判**已清**：`r_est ≥ prevToolR`；**保守带内** ⇒ 两个方向的
 *         充分条件**都不成立** ⇒ 判**不可清**（**宁可漏清不可过切**）；② `minPocketR`
 *         （**T 场**）**不可**用于 P6 判据（帽会把自己的角藏起来 ⇒ 估计被抬到射线
 *         步进上限）⇒ P6 须另用 **F 场台阶估计器**（任一 `F` 变化即算台阶）。
 *         处置——**实现**该判据（`XnStockQuery_Reach`）：`r_est` 取 F 场估计器、
 *         `reachable = (r_est ≥ toolR)`（带内自然落在 0 侧 ⇒ **保守带被体现**）；
 *         **出参 `minPocketR` 仍报 T 场的量**（语义一字未动）⇒ **两者不是同一个数**。
 *         **零新增存储**、**零 XK 依赖**、**确定性**（8 条固定方向 + 索引升序步进）。
 *         **窗口语义**——公共头 `:230-232` 明写两界"<= 0 = 不限" ⇒ 不限的一侧不参与
 *         判据；窗口倒置（两界都激活且 `tMin > tMax`）⇒ `XN_BAD_PARAM`。
 *      ⑭ **可达性半径估计的偏置方向（rev12，W283）**：现象——独立验收组 W278 用
 *         **自建探针**查出一条**过切方向**的缺陷：本实现的半径估计**两个分支偏置
 *         方向相反**（**命中分支**取 `(hit−0.5)·cellXY` ⇒ **偏小**、安全；**无命中
 *         分支**取 `sOut·cellXY` ⇒ 到最后一格外沿 ⇒ **偏大**、不安全）⇒ 无台阶命中
 *         的场景里 `r_est` **比真值大** ⇒ 把**物理塞不进的刀**判成进得去 ⇒ **过切
 *         方向**（漏报 ＝ 过切侧，D-98）；叠加**特征点的亚格位置被丢弃**（恒按**列心**
 *         量 ⇒ 误差可达 **1 格**）。
 *         处置——① 估计器改为**自特征点起算**（`fFieldStepRadiusAt`，吃**列内偏移**
 *         `uX`/`uY`）；② **两分支同用一条口径**（"自特征点到该墙/该边界的距离"）
 *         ⇒ 两分支都**不再向上偏**；③ **对角方向**取**角点**到特征点的距离（对角
 *         台阶的两张朝向特征点的墙面，其最近点都是那个角点）⇒ 与轴向**同口径**。
 *         ⇒ `r_est` **不大于**真值 ⇒ 判据 `r_est ≥ toolR` 是**充分条件** ⇒ **宁可
 *         漏清不可过切**；**公共头**四处契约文字**同步订正**（**只改注释** ⇒ 零 ABI）。
 *         **加严项（非回归契约）**——`toolR < 0` 判 `reachable = 1` 是**假安全**
 *         （负半径 ⇒ `r_est ≥ toolR` **恒真** ⇒ 过切方向）⇒ **加 `XN_BAD_PARAM`
 *         守卫**（**只报错不修正**；失败时 `*n` 与 `buf` **逐字节未改写**）。
 *         **残余局限（如实登记）**——估计只扫本列所在行/列（＋对角）的台阶 ⇒ 只存在
 *         于别的行/列的墙**可能扫不到** ⇒ 该处 `r_est` **可能大于**真值 ⇒ **残余
 *         过切路径**（**本波未修**；彻底修需全局"网格线活跃度"扫描 ⇒ **已提请裁决**）。
 *
 *      ⑮ **层号取值域：公共头的指向与本实现的派生不一致**（W-5）：现象——公共头
 *         `StockQuery.h:697` 写"取值域见 `XnStockModelInfo.nLayer`"，而该字段恒为 0
 *         ⇒ 按该指向**任何**层号都越界。依据——06 篇 §4.3 的分层体素是**存储层**
 *         提议（内部结构未冻结，见说明 ①）。处置——层网格**查询侧派生**（`dz` ＝ 与
 *         XY 同分辨率、`nLayer = ceil(h/dz)`），越界 ⇒ `XN_BAD_PARAM`；**不改**
 *         `Info.nLayer`（会波及既有断言 ⇒ 非本组路权）。待裁——公共头"取值域"措辞
 *         须改写（或由负责人决定让 `Info` 报出派生的层数）。
 *
 *      ⑯ **角区的"面归属"与"外法向"给不出真实值**（W-5）：现象——`XnStockCorner`
 *         的 `face` / `normal` 承诺面下标与面外法向，而列高度场**没有"面 → 列"的
 *         映射**（`MarkMachinedFace` 只登记面标记、**不点亮**列，见说明 ⑤）⇒
 *         ① **面限定不可答**（`query->face >= 0` ⇒ `XN_BAD_PARAM`，**不谎称已按面
 *         过滤**、**不静默忽略**）；② 记录 `face` 恒 `-1`；③ `normal` 取**水平基准
 *         面**的**精确**法向 `(0, 0, 1)`（**诚实派生**、**不臆造**几何法向；只表达
 *         "帽立在哪个水平基准面上"，**不表达**立柱侧壁朝向）。依据——06 篇 §4.2
 *         （边界曲线那半边未落地）。处置——如上（**如实标注**，不静默填假值）。
 *         待裁——接入 XK 后由几何内核给真值。
 *------------------------------------------------------------------------------
 *  依赖:   core/status、core/handle、core/mem、math/pos、geomprep/stock（毛坯自洽性
 *          校验）、setup/setup（`XnStockModel` 摘要类型）、setup/stockquery（本层头）
 *  导出:   XnStockModel_Create、XnStockModel_Stats、XnStockModel_SetSource、
 *          XnStockModel_MarkMachinedFace、XnStockModel_MarkMachinedColumn、
 *          XnStockModel_TrimColumn、XnStockModel_SetFloor；XnStockQuery_Source /
 *          _IsAuthoritative /
 *          _Info / _Probe / _TopZ / _Thickness / _Machined / _FaceMachined /
 *          _Region / _Corner / _Reach / _WallDist / _Boundary / _LayerContour
 *  不变量: 同一残料状态必给出同一答案（列遍历按索引升序、体积按列序累加）；
 *          `source == XN_STOCKSRC_PREDICTED` 当且仅当 `predicted != 0`；
 *          除 `XN_OVERFLOW` 外，一切失败**不写**出参；残料推进单调（回填拒绝）；
 *          **双底列（W147）**：`B ≤ F ≤ T`（`B` = 该列自身切到的最低面、
 *          `F` = 本地已加工基准面、`T` = 残料总顶）⇒ `capThk = T − F ≥ 0`；
 *          **`SetFloor` 只写 F**：材料账与体积账（`residualVol`/`removedVol`）
 *          与 `machined` 标记**一概不动**（它记的是"已加工到哪个面"，不是
 *          "切掉了多少材料"）
 *          **逐列"还有没有料"与体量账同口径**（列顶相对毛坯底面，见说明 ⑥）；
 *          **读出面（`Info`/`Stats`）向外给出的 double 必有限**——被转发的模型
 *          可写字段（包围盒 / 体量）非有限 ⇒ `XN_BAD_PARAM` 且出参未改写
 *          （说明 ⑩ / ⑪；只报错、绝不修正）；
 *          **派生壁是现算的**：壁集与壁距**只由当前列高度场决定** ⇒ 同一模型
 *          必给出同一份壁集（索引升序遍历）；模型**就地变更**后**必**重算
 *          （视图**永不陈旧**）
 *          **可达性判定是确定且保守的**：同一残料状态 + 同一查询 ⇒ 逐条判定
 *          **逐位相同**；判据取**充分条件方向**（`r_est ≥ toolR` 才判可达）⇒
 *          **宁可漏清不可过切**（见说明 ⑬）
 *          **角区判定是确定且保守的**：同一残料状态 + 同一查询 ⇒ 逐条判定
 *          **逐位相同**；判据取**充分条件方向**（`r_ub < prevToolR` 才判角区）⇒
 *          **保守带内不产出记录**（宁可漏清不可过切，见说明 ⑯）
 *          **层轮廓是现算的**：环集只由当前列高度场决定 ⇒ 同一模型必给出同一份
 *          环集（索引升序遍历）；**借用视图每次调用整体刷新** ⇒ **永不陈旧**
 *  线程:   partition-confined（残料模型是 Arena 借用视图，随调用方 Arena 存活）；
 *          派生壁暂存区**线程局部**（分区间互不干扰）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev13 W-5：**`XnStockQuery_Corner` 与 `XnStockQuery_LayerContour`
 *                    由诚实桩改为真实实现**（**纯行为变更**：公共头**一字未动**
 *                    ⇒ 零 ABI 漂移）。两条桩的原因复核：① "角区列尚无生产者"
 *                    （分类依赖 XK）⇒ **改判**（分类只依赖列高度场 ⇒ **可算**）；
 *                    ② "记录级聚合不可得" ⇒ **已解决**（角区 ＝ **4 连通的列
 *                    集合** ⇒ 面积 / 中心 / 厚度 / 口袋半径均为**真实聚合**）。
 *                    ① **角区提取**（两段式）：判据 ＝ **资格**（`machined == YES`）∧
 *                    **厚度窗口**（`t = T − F`，且 `t > 0`）∧ **P6**（`r_ub <
 *                    prevToolR`；`r_est` 取 **F 场台阶估计器**）⇒ 已清与**保守带**
 *                    都**不产出** ⇒ **宁可漏清不可过切**；`minPocketR`（**T 场**）
 *                    **不参与** P6 判据（公共头 rev9），其**语义与取值一字未动**。
 *                    **失败契约**：除 `XN_OVERFLOW`（写出需求数）外，一切失败**不写**
 *                    `*n` 与 `buf`；**无角区是正常结果** ⇒ `XN_OK` 且 `*n == 0`。
 *                    ② **层轮廓**（借用视图）：**查询侧派生**的层网格 ⇒ 该层的**占据
 *                    位图**（残料帽 `[F, T]`）⇒ 其**边界环**（首尾同点 ⇒ 显式闭合）。
 *                    ③ **零新增存储**、**零 XK 依赖**、**确定性**；**借用视图**指向
 *                    **线程局部**暂存区 ⇒ 下一次 P4 / P5 调用前有效、每次调用整体刷新。
 *                    ④ **残余局限**：层号取值域的公共头指向须同步（说明 ⑮）；单元
 *                    标志暂存区**固定容量**（超出 ⇒ `XN_OOM`）。⑤ **零消费者**
 *                    ⇒ **为未来铺路**。
 *      2026-10-23  rev12 W283：**可达性半径估计的偏置方向修正（过切方向）**
 *                    ＋ **公共头四处契约文字订正**（**只改注释** ⇒ 零 ABI）。
 *                    ① **缺陷**（W278 自建探针实测）：旧实现两个分支**偏置方向
 *                    相反**——命中分支 `(hit−0.5)·cellXY`（**偏小**，安全）、无命中
 *                    分支 `sOut·cellXY`（**偏大**，不安全）⇒ 无台阶命中时 `r_est`
 *                    **比真值大** ⇒ **物理塞不进的刀被判成进得去** ⇒ **过切方向**；
 *                    叠加**特征点亚格位置被丢弃**（恒按列心量 ⇒ 误差可达 1 格）。
 *                    ② **修法**：`fFieldStepRadius` ⇒ `fFieldStepRadiusAt`
 *                    （**自特征点起算**，吃列内偏移 `uX`/`uY`），**两分支同用一条
 *                    口径**（到该墙/该边界的精确距离），**对角方向**取**角点**到
 *                    特征点的距离 ⇒ `r_est` **不大于**真值 ⇒ 判据
 *                    `r_est ≥ toolR` 仍是**充分条件** ⇒ **宁可漏清不可过切**。
 *                    ③ **加严（非回归契约）**：`toolR < 0` ⇒ `XN_BAD_PARAM`
 *                    （负半径 ⇒ 半径条件恒真 ⇒ 恒判可达 ⇒ 过切方向）；**只报错不
 *                    修正**，失败时 `*n` 与 `buf` **逐字节未改写**。
 *                    ④ **零 ABI**：公共头**只改注释/契约文字**（结构体布局、导出
 *                    函数**一字未动**）⇒ ABI 快照**逐位相同**。
 *                    ⚠️ **残余局限（如实登记）**：估计只扫**本列所在行/列**（＋对角）
 *                    ⇒ 只存在于别的行/列的墙**可能扫不到** ⇒ 该处 `r_est` **可能
 *                    大于**真值（**残余过切路径**，本波未修，已提请裁决）。
 *      2026-10-23  rev11 W272：**`XnStockQuery_Reach` 由诚实桩改为真实实现**
 *                    （**纯行为变更**：公共头**一字未动** ⇒ 零 ABI 漂移）。桩的原因
 *                    （"须『特征 → 列』的几何映射（XK 侧）"）**复核后不成立**：特征带
 *                    **位置代表点 `at`** ⇒ "点 → 列"是列高度场内部的 O(1) 换算 ⇒
 *                    **可得**。**新增** `fFieldStepRadius`（**F 场台阶估计器**：任一
 *                    `F` 变化即算台阶；8 条固定方向 + 索引升序步进 ⇒ **确定性**、
 *                    **零新增存储**、**零 XK 依赖**、无 `sincos`）。**判据**（充分
 *                    条件方向 ⇒ 宁可漏清不可过切）：`reachable = (帽厚 ∈ [tMin,
 *                    tMax]) && (r_est ≥ toolR)`（**保守带**内 ⇒ 判**不可达**）；出参
 *                    `minPocketR` 仍报 T 场的量 ⇒ 与判据值**不是同一个数**。
 *                    **失败契约**：除 `XN_OVERFLOW`（写出需求数）外，一切失败**不写**
 *                    `*n` 与 `buf`；**空输入 ⇒ `XN_OK` + `*n == 0`**（公共头承诺
 *                    **兑现**）。⚠️ **零消费者** ⇒ **为未来铺路**，非"功能已交付"。
 *      2026-10-22  rev10 W223：**残料自由半径射线扫描的"界判外提"**（`freeRadius
 *                    LowerBound`）——**算法工作量不变**（同 8 条射线、同 `kMaxRaySteps`
 *                    步上限），变的是**每步做的事**：① **出界步 `sOut` 在进循环前
 *                    一次算完**（只取决于方向与起点）⇒ 循环内**不再每步重判界**；
 *                    ② **列下标按常量步长 `stride = dj·nx + di` 推进** ⇒ 循环内**不再
 *                    有乘法、不再逐步重算下标**。⇒ 每步指令数与分支数都下降（实测：
 *                    `build/wave/w223/`），且**结果与改前逐位相同**（四条收口表达式
 *                    逐条对应，见该函数的 @note）。**零公共头改动**、**零新增存储**、
 *                    **既有错误码与判据一字未改**、**失败路径不改写调用方出参**。
 *                    ⚠️ **不采用** P-c（按列缓存）/ P-d（建表）：P-05 用例对**每一列只
 *                    探一次** ⇒ 缓存**命中率恒为 0**；P-d 的建表成本随模型面积线性
 *                    增长 ⇒ 本用例下**反而更贵**（详见波次报告）。
 *      2026-10-21  rev9  W147：**残料列改为「双底列」**（`{T, F, B}`）——列单元
 *                    由 `{topZ, floorZ, machined}` 改为 `{topZ, floorZ, baseZ,
 *                    machined}`（**内部量**，24 B ⇒ 32 B）；**公共头的结构体与既有
 *                    签名一字未动** ⇒ 零公共头布局变更（不触发 D-153 ③）。
 *                    ① `TrimColumn` 的**下界守卫由 `floorZ` 改为 `baseZ`** ⇒
 *                    **对今天的数据逐位同**（单底列时期 `B ≡ F`）⇒ 既有断言与
 *                    既有行为**一条未变**；② **新增写面** `XnStockModel_SetFloor`
 *                    （**只写 F**：`T`/`B`/`machined`/`residualVol`/`removedVol`
 *                    一概不动 ⇒ 材料账不变）；③ 查询面**只变语义、不变公式**：
 *                    `capThk = T − F` 在**角区列上**由"恒 0"变为真值、
 *                    `floorZ` 在角区列上返回 **F**（不是 `B`）；④ `minPocketR`
 *                    **不动**（它走 `T` 场 ⇒ 帽会把自己的角藏起来 ⇒ **不可**
 *                    用于 P6 判据 ⇒ P6 须另用 F 场台阶估计器 ⇒ **本波只做
 *                    判据的文档化，不实现**）；⑤ P6 的**保守带判据已文档化**
 *                    （判"角区/未清"：`r_ub = r_est + cellXY < prevToolR`；
 *                    判"已清"：`r_est ≥ prevToolR`；带内 ⇒ 判"不可清" ⇒
 *                    **宁可漏清不可过切**；带宽 = 1 格 = `cellXY` = 0.25mm）。
 *                    ⚠️ **`XnStockQuery_Corner` 仍是诚实桩**，但**桩的原因已
 *                    收窄**：由"列模型表达不了"改为"**角区列尚无生产者**"
 *                    （分类路径依赖 XK 的扫掠体求交）+ "记录级聚合不可得"。
 *                    ⚠️ **零消费者**：`SetFloor` 本波**无生产调用方** ⇒
 *                    **不是"功能已交付"**。派生壁**行为零变化**（仍走 `T` 场 ⇒
 *                    壁集与壁距**逐位同**），仅**注记**补"壁含帽的侧面"。
 *      2026-10-21  rev8  W141：**派生壁**（06 篇 §4.2"边界曲线"那半边的**可实现
 *                    子集**）——`XnStockQuery_WallDist`（P4）与
 *                    `XnStockQuery_Boundary`（P5）由**诚实桩**改为**真实实现**。
 *                    壁是**从相邻列的台阶导出**的**轴对齐阶梯壁** ⇒ **零新增存储**
 *                    （不挂模型 ⇒ 残料模型的既有布局与**更新路径一个字节不动**）、
 *                    **不引入 XK 依赖**、**零维护**（每次调用现算 ⇒ 不陈旧）。
 *                    ⚠️ **精度 O(cellXY)**（0.25mm）——阶梯壁**不是**精确曲面距离。
 *                    ⚠️ **零消费者**——仓内无生产调用方 ⇒ **为未来铺路**，非"已交付"。
 *                    既有守卫的**校验次序一字未动**（坏值先拒，D-102 ①）；模型魔数
 *                    校验**置于既有守卫之后**（本入口要读内部数据 ⇒ 必须先确认模型
 *                    合法性）；另补 `model->bbMin`（**公共头里的可写字段**）的 X/Y
 *                    **有限性守卫**（非有限 ⇒ 派生壁几何恒为 `NaN` ⇒ 静默错数 ⇒
 *                    过切风险）⇒ `XN_BAD_PARAM` + 出参逐字节未改写（与 `Probe`/
 *                    `TopZ`/`Thickness` 同一纪律，D-94 / 说明 ⑩）。公共头**只改注记**
 *                    （零 ABI、零布局变化）。
 *      2026-10-20  rev7  W102：残料模型**体量字段**（`residualVol`/`removedVol`，
 *                    **公共头里的可写字段**）的**读出面**补有限性守卫——
 *                    `XnStockModel_Stats` 原样转发整个结构 ⇒ 非有限体量会**原样落进**
 *                    调用方的统计出参 ⇒ 下游拿它做**算术**（材料去除率、剩余体积
 *                    百分比）⇒ 污染下游（D-140："读出面向外给出的一切数值都要有限"；
 *                    0.2.0 清单第 7 项："基准与结果一视同仁"）。只报错、绝不修正
 *                    （不夹值、不换缺省）；**只判非有限**（`0` 是合法值）；置于
 *                    任何落笔之前 ⇒ 失败时出参逐字节未改写；既有守卫的判据与
 *                    错误码**一字未动**（D-102 ①）。**只判被读到的字段**——
 *                    `XnStockQuery_Info` **不读**体量（其出参不含体量字段）⇒
 *                    按 D-94「不读 ⇒ 不判」**不设守卫**，该入口两项维持 `NA`
 *                    （与派工单假设不同，已登记交负责人裁定）
 *      2026-10-20  rev6  负责人（W98）：残料模型包围盒（`bbMin`/`bbMax`，**公共头
 *                    里的可写字段**）的**读出面**补有限性守卫——`XnStockQuery_Info`
 *                    与 `XnStockModel_Stats` 原样转发包围盒 ⇒ 调用方能拿到**被毒化
 *                    的视图/统计**；下游把 `bbMin` 当**被减数**做列下标换算 ⇒
 *                    `(int32_t)NaN`（UB）⇒ 野指针写（W90 的 SIGSEGV 即此路径）。
 *                    只报错、绝不修正（不夹值、不换缺省）；置于任何落笔之前 ⇒
 *                    失败时出参逐字节未改写；既有守卫的判据与错误码**一字未动**
 *                    （D-102 ①：新增覆盖的字段才用 `XN_BAD_PARAM`）。
 *      2026-10-20  rev5  W82：Setup 层第三类浮点入参审计（D-94）——残料模型包围盒
 *                    下界角（`bbMin`，**可写字段**）的非有限拒绝 + 毛坯原点的显式
 *                    有限性守卫（错误码与既有可观测行为不变，D-102 ①）
 *      2026-10-20  rev4  W53：结构体入参的浮点字段拒非有限值（D-94 第三类漏项）
 *      2026-10-20  rev3  W49：非有限浮点入参一律 `XN_BAD_PARAM`；`locateColumn` 消除 UB
 *      2026-10-20  rev2  W39：① 残料"还有没有料"改按**列顶相对毛坯底面**判
 *                    （与体量账同口径 ⇒ 堵死漏料/过切）；② "已加工面标记"在
 *                    **来源未指定**时读出 `XN_MACHINED_NA`；③ 区域 `residualVol`
 *                    与模型体量账同口径；④ 区域厚度下界改按"首个有帽厚度的列"
 *                    初始化。均见说明 ⑥ / ⑦。
 *      2026-10-20  rev1  初版（W20d 实现组：逐列高度场完整实现，六个依赖
 *                    边界曲线 / 分层体素 / XK 包围盒的入口按诚实桩原则降级）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Math/Pos.h"

#include "XN/GeomPrep/Stock.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"

#include <cmath>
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

/// 残料模型的 XY 网格边长（mm）——《06 篇》§4.4 的工程下限（0.25mm，防细特征丢失）
constexpr double kCellXY = 0.25;

/// 面标记表容量（固定容量；超出报 `XN_OVERFLOW`，不做静默丢弃）
constexpr int32_t kMaxFaceMarks = 256;

/// 内部模型的魔数（识别"本实现创建的残料模型"）
constexpr int32_t kModelMagic = 0x584E4D31;

/// 自由空间半径的射线步进上限（步；超出即以步长下界收口）
constexpr int32_t kMaxRaySteps = 64;

/// **派生壁**折线的固定容量（条；实现私有暂存区，超出报 `XN_OVERFLOW`）
constexpr int32_t kMaxWallContour = 4096;

/// 每条**派生壁**的角点数（壁面的边界折线：下沿两点 + 上沿两点）
constexpr int32_t kWallPtPerContour = 4;

/// **派生壁**的点数上限（点；＝ `kMaxWallContour * kWallPtPerContour`）
constexpr int32_t kMaxWallPt = kMaxWallContour * kWallPtPerContour;

/// **层厚**（mm）：**层网格的 Z 向步长**（与 XY 同分辨率 ⇒ 各向同性体素）
///
/// @note 本实现的残料模型是 **Z 向连续**的逐列高度场（**没有"层"这个存储
///       概念**；`XnStockQuery_Info` 的 `nLayer` / `layerDZ` 恒为 0 ⇒"模型自身
///       无分层量化"）⇒ 层号 → Z 带的映射是**查询侧派生**的（见文件头说明 ⑮）。
constexpr double kLayerDZ = 0.25;

/// 层轮廓（**环集**）的固定容量（环；实现私有暂存区，超出报 `XN_OVERFLOW`）
constexpr int32_t kMaxLayerContour = 2048;

/// 层轮廓的点数上限（点；＝ 环数 × 每环点数上限）
constexpr int32_t kMaxLayerPt = 32768;

/// 可暂存的**列数**上限（单元标志 4 bit/列 ⇒ 暂存区 4 MiB）
constexpr int32_t kMaxLayerCells = 1 << 23;

/// 角区**跨度栈**的固定容量（跨度；实现私有暂存区，超出报 `XN_OOM`）
constexpr int32_t kMaxCornerSpans = 1 << 16;

// ── 派生壁的**输出暂存区**（**实现私有**；**不挂模型** ⇒ 残料模型零新增存储）──
//
// **派生壁 = 从列高度场的相邻列台阶导出的轴对齐阶梯壁**（06 篇 §4.2 的"边界曲线"
// 那半边的**可实现子集**）：相邻两列的**顶面不等** ⇒ 该列边界上有一张**竖直
// 壁面**。壁是**每次调用现算**的 ⇒ 模型更新路径**一个字节不动**、派生结果
// **零维护**（D-175 裁①）。
//
// @note **线程局部**（`thread_local`）——"分区即锁域"（`Core/Thread.cpp` 的绑定
//       语义：宿主开 N 个工作线程、各自绑定一个分区）⇒ 各分区各线程各一份
//       暂存区 ⇒ **分区间互不干扰**。
// @note **内容每次调用整体刷新** ⇒ 视图**永不陈旧**——模型是**就地变更**的
//       （06 篇 §4.6），缓存派生结果会给出**过期几何** ⇒ 漏料 ⇒ 过切。
// @note **存储寿命 = 线程级**（不是"随残料模型存活"）——公共头的"随残料模型存活"
//       是**已登记的未决语义**（见文件头缺口 ⑫）⇒ 本波**按既有契约实现**、
//       **不改契约**；调用方**须**在需要跨调用持有时深拷贝（公共头已如此要求）。
thread_local XnVec3  s_wallPt[kMaxWallPt];               ///< 派生壁点（借用视图的存储）
thread_local int32_t s_wallStart[kMaxWallContour + 1];   ///< 每条壁在 `s_wallPt` 中的起点下标

// ── 层轮廓与角区提取的**私有暂存区**（**线程局部**）─────────────────────────
//
// **层轮廓的输出暂存区**（借用视图的存储）：点数组 + 每环的起点下标。
thread_local XnVec3  s_layerPt[kMaxLayerPt];              ///< 层轮廓点（借用视图的存储）
thread_local int32_t s_layerStart[kMaxLayerContour + 1];  ///< 每环在 `s_layerPt` 中的起点下标

/// **单元标志**暂存区（**线程局部**；**每列 4 bit** ⇒ 两列挤在一个字节里）
///
/// @note **两个入口共用**同一块暂存区：层轮廓用 4 个 bit（逐边的"已走"标记）、
///       角区提取用 2 个 bit（"是角区列" / "已归入某个角区"）⇒ 二者**不同时
///       使用**（同线程内串行 ⇒ 每次使用前**整段清零**）。
/// @note **不属任何借用视图** ⇒ 角区提取（或其他调用）覆写它**不影响**层轮廓
///       视图的寿命（视图的存储是 `s_layerPt` / `s_layerStart`）。
thread_local uint8_t s_cellFlag[(kMaxLayerCells + 1) / 2];

/// 角区**跨度栈**（**线程局部**；每项 3 个 `int32_t`：行号 / 起列 / 止列）
thread_local int32_t s_cornerSpan[3 * kMaxCornerSpans];

/// 坐标系单位性与正交性的判定容差（无量纲）
constexpr double kFrameTol = 1.0e-3;

/// 判定二维坐标是否有限（两分量都非 `NaN`、非 `±Inf`）
///
/// @note **D-88 的判据**：`NaN` 与任何值的比较**恒为 false** ⇒ `NaN` 能**穿过**
///       一切 `> tol` 判据 ⇒「**判据静默失效**」（不是"值不准"）。故**非有限
///       入参一律 `XN_BAD_PARAM`**——不夹 0、不换缺省、不静默忽略
///       （AGENTS.md §3.3「不自动修正」）。
bool pointFinite(double x, double y)
{
    return std::isfinite(x) && std::isfinite(y);
}

/// 判定三维向量是否有限（三分量都非 `NaN`、非 `±Inf`）
bool vec3Finite(const XnVec3* v)
{
    return std::isfinite(v->x) && std::isfinite(v->y) && std::isfinite(v->z);
}

/// 判定残料模型包围盒**下界角的平面分量**（X/Y）是否有限（**第三类浮点入参**）
///
/// @note `XnStockModel.bbMin` 是**公共头里的可写字段**（`XnStockModel` 是冻结头
///       里的公开结构）⇒ 调用方**能**在模型建出后把它改成 `NaN`/`±Inf`。
///       而 `locateColumn` 的下标换算 `floor((x - bbMin.x) / cellXY)` 遇 `NaN`
///       得 `NaN` ⇒ 落进"模型之外"分支 ⇒ **静默答"此处无残料"** ⇒ 下游把
///       "查不到"读成"没残料" ⇒ **漏料 ⇒ 过切**（D-98 的方向判据：漏报 = 过切）。
/// @note 只判**被本入口用到**的分量（`locateColumn` 用 X/Y；判"还有没有料"用
///       Z）⇒ 不做过度校验（D-94 的 `NA` 口径）。
bool modelBoxMinXYFinite(const XnStockModel* m)
{
    return std::isfinite(m->bbMin.x) && std::isfinite(m->bbMin.y);
}

/// 判定残料模型包围盒**下界角**（三分量）是否有限（**第三类浮点入参**）
bool modelBoxMinFinite(const XnStockModel* m)
{
    return modelBoxMinXYFinite(m) && std::isfinite(m->bbMin.z);
}

/// 判定残料模型包围盒**上界角**（三分量）是否有限（**第三类浮点入参**，rev6）
///
/// @note 与 `modelBoxMinFinite` 同源：`bbMax` 同为**公共头里的可写字段** ⇒
///       调用方能改写它。本入口（`XnStockQuery_Info` / `XnStockModel_Stats`）把
///       包围盒**原样转发**给调用方 ⇒ 非有限值一旦转发出去，调用方拿到的就是
///       一份**被毒化的视图**。
bool modelBoxMaxFinite(const XnStockModel* m)
{
    return std::isfinite(m->bbMax.x) && std::isfinite(m->bbMax.y) &&
           std::isfinite(m->bbMax.z);
}

/// 判定残料模型的**体量字段**（剩余/已去除材料体积）是否有限（**第三类浮点入参**，rev7）
///
/// @note `XnStockModel.residualVol` / `removedVol` 与 `bbMin`/`bbMax` **同源**：都是
///       **公共头里的可写字段** ⇒ 调用方**能**在模型建出后把它们改成 `NaN`/`±Inf`。
///       `XnStockModel_Stats` 是**整结构转发**（`*stats = *model`）⇒ 非有限值会
///       **原样落进**调用方的统计出参 ⇒ 下游拿它做**算术**（材料去除率
///       `removedVol / residualVol`、剩余体积百分比）⇒ 非有限值**污染下游**
///       （D-140 确立的"读出面向外给出的一切数值都要有限"口径）。
/// @note **口径与包围盒一视同仁**：包围盒是**基准**、体量是**结果**，但两者都经
///       本入口**向外给出** ⇒ 同样"非有限即拒"（只报错、绝不修正）。
/// @note **只判非有限**：`0` 是**合法值**（还没切 / 还没去除 ⇒ 体量为 0）⇒ 本判据
///       **不**引入 `<= 0` 之类值域判据（D-102 ①：既有判据与错误码一字不动）。
bool modelVolumeFinite(const XnStockModel* m)
{
    return std::isfinite(m->residualVol) && std::isfinite(m->removedVol);
}

/// 判定"角区查询"结构体的浮点字段是否全部有限（**第三类浮点入参**，D-94）
///
/// @note 入参本身是**结构体指针** ⇒ 浮点字段藏在**签名之外**，只按入口签名枚举
///       **必然漏掉**这一类（D-94 的审计方法论补一条）。`NaN` 让窗口判据
///       `tMin <= capThk <= tMax` **恒为 false** ⇒ **角区残料被静默漏判**
///       ⇒ 漏料 ⇒ 过切；`±Inf` 则让窗口退化为"恒真/恒假"的无意义判据。
/// @note 复用既有的 `pointFinite`（D-88 的两分量判据），不另造一套。
bool cornerQueryFinite(const XnStockCornerQuery* q)
{
    return pointFinite(q->tMin, q->tMax) &&
           std::isfinite(q->prevToolR) &&
           std::isfinite(q->minPocketR);
}

/// 判定"可达性查询"结构体的浮点字段是否全部有限（**第三类浮点入参**，D-94）
///
/// @note `NaN` 让"按本刀重算可达性"静默失真 ⇒ **清根资格判定错误**。
bool reachQueryFinite(const XnStockReachQuery* q)
{
    return pointFinite(q->tMin, q->tMax) && std::isfinite(q->toolR);
}

/// 判定残料帽厚度是否落在**残料帽厚度窗口**内（`tMin <= 0` ⇒ 下界不限、
/// `tMax <= 0` ⇒ 上界不限）
///
/// @note 公共头 `XN/Setup/StockQuery.h:231-232` 明写两个界"（mm；<= 0 = 不限）"
///       ⇒ **不限的一侧不参与判据**（不是"界 = 0"、也不是"窗口为空"）。
/// @note 与 `XnStockQuery_Corner` 的窗口判据**同款**（角区判据的第一条：残料帽
///       厚度落在 `[tMin, tMax]`）；"不限"语义按**本入口自己的查询结构体**读。
bool capThkInWindow(double capThk, double tMin, double tMax)
{
    if (tMin > 0.0 && capThk < tMin) {
        return false;                           // 低于下界（窗口无下界时不判）
    }
    if (tMax > 0.0 && capThk > tMax) {
        return false;                           // 高于上界（窗口无上界时不判）
    }
    return true;
}

/// 判定"区域查询"结构体的浮点字段（盒域两角）是否全部有限（**第三类浮点入参**）
///
/// @note `NaN` 让范围判据 `cy < bbMin.y || cy > bbMax.y` **恒为 false** ⇒ 盒域
///       过滤**被架空** ⇒ 区域外的列被计入统计（静默答错）。
bool regionBoxFinite(const XnStockRegion* r)
{
    return vec3Finite(&r->bbMin) && vec3Finite(&r->bbMax);
}

/// 残料列（逐列高度场的最小单元；**双底列**，rev9 / W147）
///
/// @note **三个高度各司其职**（W147「双底列」）：`topZ`（**T**）= 该列**残料总顶**；
///       `floorZ`（**F**）= **本地已加工基准面**（毛坯下界或实测基准）；
///       `baseZ`（**B**）= **该列自身切到的最低面**。
/// @note **为什么 F 与 B 必须分开**：工具"没够到"的**角区列**自身从未被切 ⇒
///       `B` = 毛坯底（0），而**邻域**的已加工面已到 30 ⇒ 该列的本地基准面
///       `F` = 30 ⇒ `F ≠ B` ⇒ 残料帽厚 `T − F` 在角区列上**有意义**
///       （此前单底列把二者压成一个量 ⇒ 帽厚恒 0 ⇒ 角区残料无处可存）。
/// @note **`B` 是内部量**（**不对外暴露**）：公共头的结构体**一字未动** ⇒
///       零公共头布局变更（不触发 D-153 ③）；代价是列单元 24 B ⇒ 32 B。
struct XnStockColumn {
    double  topZ;      ///< **T**：该列当前材料顶面高度（工件系 Z，mm）
    double  floorZ;    ///< **F**：该列**本地已加工基准面**高度（工件系 Z，mm）
    double  baseZ;     ///< **B**：该列**自身切到的最低面**高度（工件系 Z，mm）
    int32_t machined;  ///< 非 0 = 该列被前序工序切削过
};

/// 面标记条目（面级已加工标记）
struct XnFaceMark {
    XnHandle geomSet;  ///< 几何集句柄
    int32_t  face;     ///< 几何集内面下标
    int32_t  used;     ///< 非 0 = 本条目有效
};

/// 残料模型的内部表示（**实现私有**，不进公共头、不承诺 ABI）
struct XnStockModelInternal {
    XnStockModel  head;                        ///< 公共摘要（**首成员** ⇒ 指针可互换）
    int32_t       magic;                       ///< 内部魔数（识别用）
    int32_t       nx;                          ///< XY 网格列数（X 方向）
    int32_t       ny;                          ///< XY 网格列数（Y 方向）
    int32_t       nFaceMark;                   ///< 已用面标记条目数
    double        cellXY;                      ///< XY 网格边长（mm）
    XnStockColumn* col;                        ///< 列数组（长度 nx*ny）
    XnFaceMark    faceMark[kMaxFaceMarks];     ///< 面标记表
};

/// 取内部表示（**只对本实现创建的模型有效**）
const XnStockModelInternal* internalOf(const XnStockModel* model)
{
    return reinterpret_cast<const XnStockModelInternal*>(model);
}

/// 取内部表示（可写）
XnStockModelInternal* internalOf(XnStockModel* model)
{
    return reinterpret_cast<XnStockModelInternal*>(model);
}

/// 校验"这是一个本实现创建的残料模型"，并交出内部表示
///
/// @note 公共头只冻结了摘要字段（内部结构未冻结，见文件头缺口 ①），故内部
///       数据靠"首成员 + 魔数"识别：魔数不匹配 ⇒ 判为非法参数，而不是把
///       调用方自造的摘要当成模型解读。
XnStatus checkModel(const XnStockModel* model, const XnStockModelInternal** out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (model->structSize != static_cast<int32_t>(sizeof(XnStockModel))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;                    // 不是本实现创建的模型
    }
    *out = internal;
    return XN_OK;
}

/// 判定坐标系是否为**单位正交右手系**（零帧不当作单位系——不静默修正）
bool frameIsUnitOrtho(const XnFrame* frame)
{
    const double zx = frame->z.x * frame->x.x + frame->z.y * frame->x.y +
                      frame->z.z * frame->x.z;
    const double zy = frame->z.x * frame->y.x + frame->z.y * frame->y.y +
                      frame->z.z * frame->y.z;
    const double xy = frame->x.x * frame->y.x + frame->x.y * frame->y.y +
                      frame->x.z * frame->y.z;
    const double lenZ = frame->z.x * frame->z.x + frame->z.y * frame->z.y +
                        frame->z.z * frame->z.z;
    const double lenX = frame->x.x * frame->x.x + frame->x.y * frame->x.y +
                        frame->x.z * frame->x.z;
    const double lenY = frame->y.x * frame->y.x + frame->y.y * frame->y.y +
                        frame->y.z * frame->y.z;
    return std::fabs(lenZ - 1.0) <= kFrameTol &&
           std::fabs(lenX - 1.0) <= kFrameTol &&
           std::fabs(lenY - 1.0) <= kFrameTol &&
           std::fabs(zx) <= kFrameTol &&
           std::fabs(zy) <= kFrameTol &&
           std::fabs(xy) <= kFrameTol;
}

/// 毛坯的**全局**包围盒（解析体毛坯：盒与棒）
///
/// @note 局部约定：原点在**底面中心**，局部 Z 取 `[0, h]`（文件头缺口 ④）。
/// @note 棒料取其外接盒（旋转后的 AABB）——高度场本就是盒近似，此处不另做
///       圆截面裁剪（那会把"面积随高度变化"的语义塞进轴对齐列里）。
XnStatus stockGlobalBox(const XnStock* stock, XnVec3* bbMin, XnVec3* bbMax)
{
    if (stock == nullptr || bbMin == nullptr || bbMax == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!frameIsUnitOrtho(&stock->frame)) {
        return XN_BAD_PARAM;                    // 坐标系非法（不静默修正）
    }
    if (!std::isfinite(stock->frame.origin.x) ||
        !std::isfinite(stock->frame.origin.y) ||
        !std::isfinite(stock->frame.origin.z)) {
        // 毛坯**原点**非有限（**第三类浮点入参**：字段藏在 `XnStock` 里，D-94）：
        // 原点被加到**每一个**包围盒角点上 ⇒ 包围盒整体变成 NaN/±Inf ⇒
        // **残料模型整体被毒化**（列坐标全 NaN ⇒ 此后一切合法推进恒被拒 ⇒
        // 残料模型永久楔死）。
        // ⚠️ `frameIsUnitOrtho` 只判三轴的**单位正交性**，**不读原点** ⇒ 原点的
        // 非有限值此前只靠下游"包围盒退化"判据**偶然**兜住（错误码也是
        // `XN_BAD_PARAM`）⇒ 本批把判据**显式化**（错误码与可观测行为**不变**，
        // D-102 ①：既有守卫的判据与错误码一律不动）。
        return XN_BAD_PARAM;
    }
    if (!vec3Finite(&stock->size)) {
        // 毛坯尺寸非有限（**第三类浮点入参**：字段藏在 `XnStock` 里，D-94）：
        // 包围盒会变成 NaN/±Inf ⇒ **残料模型整体被毒化**（列坐标全 NaN ⇒ 此后
        // 一切合法推进恒被拒 ⇒ 残料模型永久楔死）。
        // 而 `±Inf` 还会走到 `static_cast<int64_t>(ceil(Inf))` 的**未定义行为**
        // （D-94 批准的 W49 处置口径：把"靠 UB 偶然兜住"换成**显式判据**）。
        return XN_BAD_PARAM;
    }
    double lx0 = 0.0;
    double lx1 = 0.0;
    double ly0 = 0.0;
    double ly1 = 0.0;
    if (sEnumRaw(stock->type) == XN_STOCK_BLOCK) {   // **按位取值**（不读枚举值）
        lx0 = -stock->size.x * 0.5;
        lx1 = stock->size.x * 0.5;
        ly0 = -stock->size.y * 0.5;
        ly1 = stock->size.y * 0.5;
    } else {
        const double radius = stock->size.x * 0.5;
        lx0 = -radius;
        lx1 = radius;
        ly0 = -radius;
        ly1 = radius;
    }
    const double lz0 = 0.0;
    const double lz1 = stock->size.z;
    double gx0 = 0.0;
    double gx1 = 0.0;
    double gy0 = 0.0;
    double gy1 = 0.0;
    double gz0 = 0.0;
    double gz1 = 0.0;
    for (int32_t c = 0; c < 8; ++c) {
        const double lx = ((c & 1) != 0) ? lx1 : lx0;
        const double ly = ((c & 2) != 0) ? ly1 : ly0;
        const double lz = ((c & 4) != 0) ? lz1 : lz0;
        const double gx = stock->frame.origin.x + lx * stock->frame.x.x +
                          ly * stock->frame.y.x + lz * stock->frame.z.x;
        const double gy = stock->frame.origin.y + lx * stock->frame.x.y +
                          ly * stock->frame.y.y + lz * stock->frame.z.y;
        const double gz = stock->frame.origin.z + lx * stock->frame.x.z +
                          ly * stock->frame.y.z + lz * stock->frame.z.z;
        if (c == 0) {
            gx0 = gx;
            gx1 = gx;
            gy0 = gy;
            gy1 = gy;
            gz0 = gz;
            gz1 = gz;
        } else {
            if (gx < gx0) { gx0 = gx; }
            if (gx > gx1) { gx1 = gx; }
            if (gy < gy0) { gy0 = gy; }
            if (gy > gy1) { gy1 = gy; }
            if (gz < gz0) { gz0 = gz; }
            if (gz > gz1) { gz1 = gz; }
        }
    }
    bbMin->x = gx0;
    bbMin->y = gy0;
    bbMin->z = gz0;
    bbMax->x = gx1;
    bbMax->y = gy1;
    bbMax->z = gz1;
    return XN_OK;
}

/// 自由空间半径下界（mm）：到最近"高出本列"的材料的水平距离
///
/// @note **这是估计，不是精确的最小内切圆半径**——后者属边界曲线那半边
///       表示（文件头缺口 ③）。误差量级为一个 `cellXY`。
///
/// @note **【rev10 / W223 · 射线扫描的"界判外提"】** 本函数的**算法工作量
///       一个字节都没变**（同样的 8 条射线、同样的最多 `kMaxRaySteps` 步），
///       变的是**每步要做几件事**：
///       ① **出界判据提到循环外**：一条射线沿固定方向走，**第几步出界只取决于
///          方向与起点**（`sOut`），**与列高无关** ⇒ 循环内**不必每步重判**
///          "是否出界"；② **列下标按常量步长推进**：射线的列数组下标是
///          `起点 + s·(dj·nx + di)` ⇒ **步长 `stride` 恒定** ⇒ 循环内**不再有
///          乘法、也不再逐步重算下标**。
///       ⇒ 每步的**指令数与分支数都下降**（实测见 `build/wave/w223/`），
///       且**结果与旧实现逐位相同**（见下）——**不依赖编译器把界判编成什么
///       形状**（这正是 P-b「把界判写回整数空间」方案的原罪：它赌编译器的
///       代码形状）。
///
/// @note **数值逐位不变的逐条对应**（旧实现 → 新实现）：
///       ① 旧实现每步**先**判出界、**再**判邻列更高 ⇒ 新实现的循环只查
///          `s ∈ [1, min(sOut − 1, kMaxRaySteps)]`（在界内 ∧ 不超步长上限）；
///       ② 命中（邻列更高）⇒ `(s − 0.5)·cellXY`（**同一表达式**）；
///       ③ 未命中且 `sOut ≤ kMaxRaySteps` ⇒ `sOut·cellXY`（出界收口，
///          **同一表达式**）；
///       ④ 未命中且 `sOut > kMaxRaySteps` ⇒ `(kMaxRaySteps + 1)·cellXY`
///          （步长上限收口，**同一表达式**）；
///       ⑤ `best` 的初值与取小规则**一字未改** ⇒ 8 个方向的取小顺序也未改。
///
/// @note **指针纪律**：射线指针**在循环体内先推进再解引用** ⇒ 任何一次解引用
///       都落在**界内**的列上（`s ≤ sOut − 1`）⇒ **不形成越界指针**
///       （旧实现用整型下标判界后取值，纪律相同）。
double freeRadiusLowerBound(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    static const int32_t kDi[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int32_t kDj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const int32_t nx = m->nx;
    const int32_t ny = m->ny;
    const XnStockColumn* col0 = m->col + static_cast<int64_t>(j) *
                                            static_cast<int64_t>(nx) +
                                            static_cast<int64_t>(i);
    const double top = col0->topZ;
    // 四个方向轴上的**出界步数**（该轴不参与的方向不赋值）
    const int32_t sXPos = nx - i;          // +X：第 `nx − i` 步出界
    const int32_t sXNeg = i + 1;           // −X：第 `i + 1` 步出界
    const int32_t sYPos = ny - j;          // +Y：第 `ny − j` 步出界
    const int32_t sYNeg = j + 1;           // −Y：第 `j + 1` 步出界
    double best = kMaxRaySteps * m->cellXY;
    for (int32_t d = 0; d < 8; ++d) {
        const int32_t di = kDi[d];
        const int32_t dj = kDj[d];
        // 该方向的**出界步** `sOut`（0 = 该轴尚未参与）与**列数组步长**
        // `stride`（以列为单位；对角方向 = 两个轴的步长之和）
        int32_t sOut = 0;
        int32_t stride = 0;
        if (di > 0) {
            sOut = sXPos; stride = 1;
        } else if (di < 0) {
            sOut = sXNeg; stride = -1;
        }
        if (dj > 0) {
            if (sOut == 0 || sYPos < sOut) { sOut = sYPos; }
            stride += nx;
        } else if (dj < 0) {
            if (sOut == 0 || sYNeg < sOut) { sOut = sYNeg; }
            stride -= nx;
        }
        // 循环内只需查**在界内**且**不超步长上限**的那些步
        const int32_t sMax = (sOut - 1 < kMaxRaySteps) ? (sOut - 1) : kMaxRaySteps;
        const XnStockColumn* p = col0;
        int32_t hit = 0;
        for (int32_t s = 1; s <= sMax; ++s) {
            p += stride;                       // 先推进 ⇒ 解引用必在界内
            if (p->topZ > top) { hit = s; break; }
        }
        double reach;
        if (hit > 0) {
            reach = (static_cast<double>(hit) - 0.5) * m->cellXY;
        } else if (sOut <= kMaxRaySteps) {
            reach = static_cast<double>(sOut) * m->cellXY;
        } else {
            reach = static_cast<double>(kMaxRaySteps + 1) * m->cellXY;
        }
        if (reach < best) { best = reach; }
    }
    return best;
}

/// **F 场台阶估计器（按特征点求）**：到最近「本地已加工基准面 `F` 发生变化」的台阶的
/// 横向距离（mm）——**自特征点在格内的实际位置起算**
///
/// @param[in] uX 特征点在**所在列内**的 X 偏移（mm；`[0, cellXY]`）
/// @param[in] uY 特征点在**所在列内**的 Y 偏移（mm；`[0, cellXY]`）
///
/// @note **为什么不用 `freeRadiusLowerBound`（T 场）**：公共头
///       `XN/Setup/StockQuery.h:530-536` 明写「`minPocketR` **不可**直接用于 P6
///       判据」——它走 **T 场**（找**更高**的邻居）⇒ **帽会把自己的角藏起来**
///       （帽列的邻居都比它低 ⇒ 找不到更高邻居 ⇒ 半径估计被抬到射线步进上限）
///       ⇒ ⇒ P6 必须另用 **F 场台阶估计器**（**任一 `F` 变化即算台阶**）。
///       本函数即该估计器：逐方向射线步进，取**最近台阶**距离的最小值。
/// @note **算法与 `freeRadiusLowerBound` 同构**（同 8 条方向、同 `kMaxRaySteps`
///       步上限、同"出界步外提"与"常量步长推进"）⇒ **确定性**（方向序固定、
///       步序升序、无哈希序、无 `sincos`）⇒ 同输入两次调用**逐位相同**。
/// @note **只读列场已有数据**（`floorZ`）⇒ **零新增存储**、**零 XK 依赖**。
///
/// @note **【rev12 / W283：两分支偏置同向 + 亚格位置不再被丢弃】** 本波修的是
///       **过切方向**的缺陷：旧实现**命中分支**取 `(hit − 0.5)·cellXY`（**偏小**
///       ⇒ 安全）、**无命中分支**取 `sOut·cellXY`（到最后一格外沿 ⇒ **偏大** ⇒
///       不安全）⇒ **两分支偏置方向相反** ⇒ 无台阶命中的场景里 `r_est` **比真值大**
///       ⇒ 把**物理塞不进的刀**判成进得去 ⇒ **过切方向**。修法（**两条**）：
///       ① **起算点改为特征点**（`uX`/`uY` 参与计算）⇒ 特征点在格内的位置**不再
///       被丢弃**（旧实现恒按**列心**量 ⇒ 误差可达 **1 格**）；
///       ② **两分支同用一条口径**（"自特征点到该墙/该边界的距离"）⇒ **命中分支**
///       = 该墙的**精确**距离、**无命中分支** = 该边界的**精确**距离 ⇒
///       **两分支都不再向上偏**（旧无命中分支的向上偏已消除）⇒ 与 P6 的**保守带**
///       （`r_ub = r_est + cellXY`）配套 ⇒ **宁可漏清不可过切**。
/// @note **距离口径（逐条）**：设该方向第 `s` 步遇台阶（无台阶则 `s` = 出界步）：
///       正向（`+X`/`+Y`）的墙在 `s·cellXY` 处 ⇒ 距离 `s·cellXY − u`；
///       反向（`−X`/`−Y`）的墙在 `(s−1)·cellXY` 处 ⇒ 距离 `(s−1)·cellXY + u`。
///       **轴向**取该距离本身（特征点与墙面**共线** ⇒ 它就是墙面的精确距离）；
///       **对角**取**角点**到特征点的距离 `√(dx² + dy²)`（对角台阶的两张朝向
///       特征点的墙面，其**最近点都是那个角点** ⇒ 这就是该台阶的精确距离）。
double fFieldStepRadiusAt(const XnStockModelInternal* m, int32_t i, int32_t j,
                          double uX, double uY)
{
    static const int32_t kDi[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int32_t kDj[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const int32_t nx = m->nx;
    const int32_t ny = m->ny;
    const XnStockColumn* col0 = m->col + static_cast<int64_t>(j) *
                                            static_cast<int64_t>(nx) +
                                            static_cast<int64_t>(i);
    const double f0 = col0->floorZ;             // 本列的本地已加工基准面 F
    // 四个方向轴上的**出界步数**（该轴不参与的方向不赋值）
    const int32_t sXPos = nx - i;               // +X：第 `nx − i` 步出界
    const int32_t sXNeg = i + 1;                // −X：第 `i + 1` 步出界
    const int32_t sYPos = ny - j;               // +Y：第 `ny − j` 步出界
    const int32_t sYNeg = j + 1;                // −Y：第 `j + 1` 步出界
    double best = kMaxRaySteps * m->cellXY;
    for (int32_t d = 0; d < 8; ++d) {
        const int32_t di = kDi[d];
        const int32_t dj = kDj[d];
        // 该方向的**出界步** `sOut`（0 = 该轴尚未参与）与**列数组步长**
        // `stride`（以列为单位；对角方向 = 两个轴的步长之和）
        int32_t sOut = 0;
        int32_t stride = 0;
        if (di > 0) {
            sOut = sXPos; stride = 1;
        } else if (di < 0) {
            sOut = sXNeg; stride = -1;
        }
        if (dj > 0) {
            if (sOut == 0 || sYPos < sOut) { sOut = sYPos; }
            stride += nx;
        } else if (dj < 0) {
            if (sOut == 0 || sYNeg < sOut) { sOut = sYNeg; }
            stride -= nx;
        }
        // 循环内只需查**在界内**且**不超步长上限**的那些步
        const int32_t sMax = (sOut - 1 < kMaxRaySteps) ? (sOut - 1) : kMaxRaySteps;
        const XnStockColumn* p = col0;
        int32_t hit = 0;
        for (int32_t s = 1; s <= sMax; ++s) {
            p += stride;                       // 先推进 ⇒ 解引用必在界内
            if (p->floorZ != f0) { hit = s; break; }   // **任一 F 变化即算台阶**
        }
        // **有效步数**：命中台阶 ⇒ 台阶所在步；无命中 ⇒ **出界步**（该方向已无
        // 台阶 ⇒ 约束只剩**模型边界**）。出界步超过步长上限时该距离必 ≥ 初始
        // 上限 ⇒ 估计值自然**饱和在步长上限**上（与旧实现的收口**同义**）。
        const int32_t sStep = (hit > 0) ? hit : sOut;
        // 自**特征点**到该台阶（或模型边界）的横向距离（mm）：
        //   正向（`+X`/`+Y`）的墙在 `s·cellXY` 处 ⇒ `s·cellXY − u`；
        //   反向（`−X`/`−Y`）的墙在 `(s−1)·cellXY` 处 ⇒ `(s−1)·cellXY + u`。
        double dX = 0.0;
        double dY = 0.0;
        if (di > 0) {
            dX = static_cast<double>(sStep) * m->cellXY - uX;
        } else if (di < 0) {
            dX = static_cast<double>(sStep - 1) * m->cellXY + uX;
        }
        if (dj > 0) {
            dY = static_cast<double>(sStep) * m->cellXY - uY;
        } else if (dj < 0) {
            dY = static_cast<double>(sStep - 1) * m->cellXY + uY;
        }
        // **轴向**：取该轴的距离（特征点与墙面共线 ⇒ 它就是墙面的精确距离）；
        // **对角**：取**角点**到特征点的距离 `√(dx² + dy²)`——对角台阶的两张
        // 朝向特征点的墙面，其**最近点都是那个角点** ⇒ 这就是该台阶的精确距离
        // （取两条轴向距离的**较小者**会**过度保守**：特征点恰在网格线上时该值
        // 会被压成 0，而墙其实还在另一个轴向方向上）。
        // ⚠️ 用 `sqrt(dx² + dy²)` 而非 `hypot`：平方和开方是 **IEEE 逐位可复现**
        // 的（`hypot` 的最后一位随 libm 实现而异）⇒ P6 逐位可复现优先。
        double reach = 0.0;
        if (di != 0 && dj != 0) {
            reach = std::sqrt(dX * dX + dY * dY);
        } else {
            reach = (di != 0) ? dX : dY;
        }
        if (reach < best) { best = reach; }
    }
    return best;
}

/// 全局点 → 列下标；点在模型外时返回 0
///
/// @note **非有限坐标判为"不可定位"**（返回 false）——**不靠
///       `static_cast<int32_t>(NaN)` 的未定义行为兜底**（D-88 缺陷 ⑥：那是
///       **偶然对**，换编译器/优化级别就可能不兜）。**公共入口已先行校验**，
///       本判据只是纵深防御（不单独构成"报告"）。
/// @note **边界判定在 double 空间完成** ⇒ 下标转 `int32_t` 时值必落在
///       `[0, nx)` / `[0, ny)` 内 ⇒ **不越界转换**（原先的 `static_cast<int32_t>`
///       对 `NaN` / `±Inf` / 超大有限值都是未定义行为）。
bool locateColumn(const XnStockModelInternal* m, double x, double y,
                  int32_t* outI, int32_t* outJ)
{
    if (!pointFinite(x, y)) {
        return false;                              // 非有限坐标：不可定位
    }
    const double fi = std::floor((x - m->head.bbMin.x) / m->cellXY);
    const double fj = std::floor((y - m->head.bbMin.y) / m->cellXY);
    const double nx = static_cast<double>(m->nx);
    const double ny = static_cast<double>(m->ny);
    if (!(fi >= 0.0 && fi < nx) || !(fj >= 0.0 && fj < ny)) {
        return false;                              // 模型之外
    }
    *outI = static_cast<int32_t>(fi);
    *outJ = static_cast<int32_t>(fj);
    return true;
}

/// 坐标 → **所在列内的偏移**（mm；落在 `[0, cellXY]`）
///
/// @param[in] origin 网格起点（工件系 mm；与列下标换算**同一个** `bbMin` 分量）
/// @param[in] k      列下标（**调用方须已确认在界内**）
/// @param[in] cell   网格边长（mm）
/// @param[in] v      特征坐标（工件系 mm）
///
/// @note **为什么要有这个函数（rev12 / W283）**：旧实现**只取列下标**、恒按
///       **列心**量距离 ⇒ 特征点在格内的位置被**丢弃** ⇒ 估计值与真值可差
///       **1 格**。本函数把**亚格位置**交回估计器 ⇒ 特征点越靠近台阶，估计值
///       越小 ⇒ **保守方向**。
/// @note **夹取的理由**：列下标由 `floor((v − origin) / cell)` 取得，而这里的
///       减法是 `v − (origin + k·cell)` ⇒ 两次运算的舍入**可能差一个 ULP**
///       ⇒ 偏移可能略微越出 `[0, cell]` ⇒ 夹到闭区间（**只影响 ULP 量级**）。
///       非有限输入（`NaN`）落到下界 0（**调用方已先行校验**有限性）。
double cellOffset(double origin, int32_t k, double cell, double v)
{
    const double u = v - (origin + static_cast<double>(k) * cell);
    if (!(u > 0.0)) {
        return 0.0;                                // 负值 / NaN ⇒ 夹到 0
    }
    if (u > cell) {
        return cell;                               // 越上界 ⇒ 夹到 `cell`
    }
    return u;
}

/// 取列指针（**调用方须已确认下标在界内**）
XnStockColumn* columnAt(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    return &m->col[static_cast<int64_t>(j) * static_cast<int64_t>(m->nx) +
                   static_cast<int64_t>(i)];
}

// ── 派生壁（**从相邻列的台阶导出**；零新增存储、不依赖 XK）────────────────
//
// **壁的定义**（P4 与 P5 共用同一套判据 ⇒ 两个入口对"壁在哪"**必然一致**）：
//   ① **X 法向壁**：列 `(i−1, j)` 与列 `(i, j)` 的**顶面不等** ⇒ 两列之间有一张
//      竖直壁面，平面 `x = bbMin.x + i·cellXY`，跨 Y 方向**一列**的带宽，
//      高度区间 `[min(顶面), max(顶面)]`；
//   ② **Y 法向壁**：列 `(i, j−1)` 与列 `(i, j)` 的**顶面不等** ⇒ 竖直壁面，
//      平面 `y = bbMin.y + j·cellXY`，跨 X 方向一列的带宽，高度区间同上。
// **只导出内部台阶壁**：毛坯**外侧面**由包围盒表达（`bbMin`/`bbMax`）⇒ 不重复导出。
//
// @note **这是阶梯壁，不是精确曲面**（06 篇 §4.2 要求的"边界曲线"那半边的**可实现
//       子集**）⇒ 位置/距离精度 **O(cellXY)**（0.25mm）⇒ **不得**用它分辨小于
//       `cellXY` 的特征。

/// 取列的**材料顶面**高度（mm；**列下标须在界内**）
double columnTop(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    return m->col[static_cast<int64_t>(j) * static_cast<int64_t>(m->nx) +
                   static_cast<int64_t>(i)].topZ;
}

/// X 方向第 `k` 条**网格线**的 X 坐标（mm；`k ∈ [0, nx]`）
double gridLineX(const XnStockModelInternal* m, int32_t k)
{
    return m->head.bbMin.x + static_cast<double>(k) * m->cellXY;
}

/// Y 方向第 `k` 条**网格线**的 Y 坐标（mm；`k ∈ [0, ny]`）
double gridLineY(const XnStockModelInternal* m, int32_t k)
{
    return m->head.bbMin.y + static_cast<double>(k) * m->cellXY;
}

/// 平面坐标 → **带内列下标**（不在带内 ⇒ -1）
///
/// @note 边界判定在 double 空间完成 ⇒ 下标转 `int32_t` 时值必落在 `[0, n)` 内
///       ⇒ **不越界转换**（与 `locateColumn` 同纪律）。
int32_t bandIndex(double origin, double cell, int32_t n, double v)
{
    const double f = std::floor((v - origin) / cell);
    if (!(f >= 0.0) || !(f < static_cast<double>(n))) {
        return -1;                                  // 带外（含上边界）
    }
    return static_cast<int32_t>(f);
}

/// 写入**一条派生壁**的角点（4 点：下沿两点 + 上沿两点 ⇒ 壁面的边界折线）
///
/// @param[in]  m    内部表示。
/// @param[in]  axis 0 = 法向为 X（平面 `x` 为常数，带在 Y 方向）；
///                1 = 法向为 Y（平面 `y` 为常数，带在 X 方向）。
/// @param[in]  k    网格线序号（法向 X ⇒ X 方向线号；法向 Y ⇒ Y 方向线号）。
/// @param[in]  b    带内列下标（法向 X ⇒ Y 方向列下标；法向 Y ⇒ X 方向列下标）。
/// @param[in]  zLo  壁面下沿高度（mm）。
/// @param[in]  zHi  壁面上沿高度（mm）。
/// @param[out] pt   点缓冲（**须能容下 4 点**）。
/// @param[out] start 起点下标缓冲（**须能容下 1 项**）。
/// @param[in]  nWall 本条壁的序号（0 起）。
void emitWall(const XnStockModelInternal* m, int32_t axis, int32_t k, int32_t b,
              double zLo, double zHi, XnVec3* pt, int32_t* start, int32_t nWall)
{
    const int32_t base = nWall * kWallPtPerContour;
    if (axis == 0) {
        const double x = gridLineX(m, k);
        const double y0 = gridLineY(m, b);
        const double y1 = gridLineY(m, b + 1);
        pt[base + 0].x = x; pt[base + 0].y = y0; pt[base + 0].z = zLo;
        pt[base + 1].x = x; pt[base + 1].y = y1; pt[base + 1].z = zLo;
        pt[base + 2].x = x; pt[base + 2].y = y1; pt[base + 2].z = zHi;
        pt[base + 3].x = x; pt[base + 3].y = y0; pt[base + 3].z = zHi;
    } else {
        const double y = gridLineY(m, k);
        const double x0 = gridLineX(m, b);
        const double x1 = gridLineX(m, b + 1);
        pt[base + 0].x = x0; pt[base + 0].y = y; pt[base + 0].z = zLo;
        pt[base + 1].x = x1; pt[base + 1].y = y; pt[base + 1].z = zLo;
        pt[base + 2].x = x1; pt[base + 2].y = y; pt[base + 2].z = zHi;
        pt[base + 3].x = x0; pt[base + 3].y = y; pt[base + 3].z = zHi;
    }
    start[nWall] = base;
}

/// 枚举模型的**全部派生壁**（**索引升序**遍历 ⇒ 与哈希表迭代序无关）
///
/// @param[in]  m     内部表示。
/// @param[out] pt    点缓冲（**可为空** ⇒ 只计数，不写）。
/// @param[out] start 起点下标缓冲（**可为空** ⇒ 只计数，不写）。
/// @return 派生壁条数。
/// @note **两段式用法**：先以 `pt == nullptr` 计数（得需求数）⇒ 再以真缓冲填充。
/// @note 遍历次序：`j` 外层、`i` 内层（**与列数组布局一致**）；同一列先 X 法向壁
///       后 Y 法向壁 ⇒ **同一模型必给出同一份壁集**（P6 确定性纪律）。
int32_t enumerateDerivedWalls(const XnStockModelInternal* m, XnVec3* pt, int32_t* start)
{
    int32_t nWall = 0;
    for (int32_t j = 0; j < m->ny; ++j) {
        for (int32_t i = 0; i < m->nx; ++i) {
            const double topHere = columnTop(m, i, j);
            if (i >= 1) {                            // X 法向壁：列 (i−1, j) ↔ (i, j)
                const double topLeft = columnTop(m, i - 1, j);
                if (topLeft != topHere) {
                    const double zLo = (topLeft < topHere) ? topLeft : topHere;
                    const double zHi = (topLeft < topHere) ? topHere : topLeft;
                    if (pt != nullptr) {
                        emitWall(m, 0, i, j, zLo, zHi, pt, start, nWall);
                    }
                    ++nWall;
                }
            }
            if (j >= 1) {                            // Y 法向壁：列 (i, j−1) ↔ (i, j)
                const double topBelow = columnTop(m, i, j - 1);
                if (topBelow != topHere) {
                    const double zLo = (topBelow < topHere) ? topBelow : topHere;
                    const double zHi = (topBelow < topHere) ? topHere : topBelow;
                    if (pt != nullptr) {
                        emitWall(m, 1, j, i, zLo, zHi, pt, start, nWall);
                    }
                    ++nWall;
                }
            }
        }
    }
    return nWall;
}

// ── 层网格与层轮廓（**分层高度场那半边**；查询侧派生）─────────────────────
//
// **层网格是查询侧派生的**：本实现的残料模型是 **Z 向连续**的逐列高度场
// （**没有"层"这个存储概念**；`XnStockQuery_Info` 的 `nLayer` / `layerDZ`
// 恒为 0 ⇒"模型自身无分层量化"）⇒ 层号 → Z 带的映射**由入口现算**：
//   `dz = kLayerDZ`（与 XY 同分辨率 ⇒ 各向同性体素）、层带
//   `[bbMin.z + k·dz, bbMin.z + (k+1)·dz)`、层数 `nLayer = ceil(h / dz)`。
//
// **层轮廓 = 该层占据位图的边界环（环集）**：每层的**占据位图**是"该层还有
// 没有**待加工**残料"的 XY 占据图（06 篇 §4.2 的"分层高度场"那半边）；其边界
// 即**该层的待加工轮廓**（06 篇 §4.5 的"层轮廓 → 区域清除取『待加工轮廓』"）。
//   · **占据判据**：列的**残料帽**区间 **[F, T]**（`F` ＝ 本地已加工基准面、
//     `T` ＝ 残料总顶）⇒ 与 `Probe` 的 `capThk` **同口径**（`B` 与体量账口径
//     都**不可**用，理由见 `layerCellOccupied` 的注记）；
//   · **遍历约定**：有向边的**占据侧在左** ⇒ **外环逆时针、内环顺时针**
//     （同一个约定 ⇒ 洞与外环用同一套规则，不需额外判别）；
//   · **转角规则**：到达顶点后按"**先左转、再直行、再右转**"取下一条有向边
//     ⇒ 普通顶点无歧义；**鞍点**（对角相接的两块）左转优先 ⇒ 两块**各走各的
//     环**（不交叉、不合并）。

/// 单元标志的**位序**：字节 `b` 的**低 4 bit** 属**偶数列**、**高 4 bit** 属
/// **奇数列** ⇒ 单元 `c` 的第 `k` 个 bit 落在字节 `c >> 1` 的第
/// `(c & 1)·4 + k` 位。
inline uint8_t cellFlagMask(int64_t cell, uint8_t bit)
{
    return static_cast<uint8_t>(1u << (static_cast<unsigned>(cell & 1) * 4u + bit));
}

/// 置**单元标志**（列下标 `cell`；bit ∈ [0, 4)）
inline void cellFlagSet(int64_t cell, uint8_t bit)
{
    const uint8_t mask = cellFlagMask(cell, bit);
    s_cellFlag[cell >> 1] = static_cast<uint8_t>(s_cellFlag[cell >> 1] | mask);
}

/// 取**单元标志**
inline bool cellFlagGet(int64_t cell, uint8_t bit)
{
    const uint8_t mask = cellFlagMask(cell, bit);
    return (static_cast<uint8_t>(s_cellFlag[cell >> 1] & mask)) != 0u;
}

/// 清零**单元标志**整段（`nCell` = 列数）
inline void cellFlagClear(int64_t nCell)
{
    const int64_t nByte = (nCell + 1) / 2;
    if (nByte > 0) {
        memset(s_cellFlag, 0, static_cast<size_t>(nByte));
    }
}

/// 清零**单元标志**的某一位整段（`bit` ∈ [0, 4)；两半字节同位一起清）
inline void cellFlagClearBit(int64_t nCell, uint8_t bit)
{
    const uint8_t mask = static_cast<uint8_t>((1u << bit) | (1u << (bit + 4u)));
    const int64_t nByte = (nCell + 1) / 2;
    for (int64_t b = 0; b < nByte; ++b) {
        s_cellFlag[b] = static_cast<uint8_t>(s_cellFlag[b] & static_cast<uint8_t>(~mask));
    }
}

/// 该列在给定 Z 带内**有残料**（占据位图的一格；列下标须在界内）
///
/// @note **口径 ＝ 残料帽（`capThk` 那一层）**：列的**待加工**材料是**本地已
///       加工基准面 `F` 之上**那一层（区间 `[F, T]`）⇒ 与 `XnStockQuery_Probe`
///       的 `capThk = T − F` **同口径**、与角区判据**同口径**。
/// @note **为什么不是 `[B, T]`（`B` ＝ 该列自身切到的最低面）**：被切过的列
///       有 `B = F = T` ⇒ `[B, T]` 是**空区间** ⇒ 那个位置的**待加工材料**会被
///       **整片抹掉**（例如已加工到 2 的型腔底 ⇒ 其下方各层都会被判成"无料"）
///       ⇒ ⇒ **必须**用帽区间 `[F, T]`。
/// @note **为什么不是 `[毛坯底, T]`（体量账口径）**：那一层里含**已加工完成**
///       的材料（例如型腔底下方的成品料）⇒ 把它算进"待加工轮廓"会让区域清除
///       **去动已经加工好的面** ⇒ **过切方向** ⇒ 本入口取**帽**（`F` 之上）。
inline bool layerCellOccupied(const XnStockModelInternal* m, int32_t i, int32_t j,
                              double zLo, double zHi)
{
    const XnStockColumn* col = columnAt(m, i, j);
    return (col->floorZ < zHi) && (col->topZ > zLo);
}

/// 占据位图的一格（**界外视为未占据**）
inline bool layerCellOcc(const XnStockModelInternal* m, int32_t i, int32_t j,
                         double zLo, double zHi)
{
    if (i < 0 || j < 0 || i >= m->nx || j >= m->ny) {
        return false;
    }
    return layerCellOccupied(m, i, j, zLo, zHi);
}

/// 顶点 `(a, b)` 处、方向 `dir` 的**有向边**是不是**层边界边**
///
/// @param[in] dir 方向：**0 = +X、1 = +Y、2 = −X、3 = −Y**
///                （⇒ `left(d) = (d+1) % 4`、`right(d) = (d+3) % 4`）
///
/// @note **"占据侧在左"**：有向边的左边是占据格、右边是空格时该边才是边界边
///       ⇒ **外环逆时针、内环顺时针**（同一个遍历约定 ⇒ 洞与外环同规则）。
bool layerEdgeActive(const XnStockModelInternal* m, int32_t a, int32_t b, int32_t dir,
                     double zLo, double zHi)
{
    if (dir == 0) {          // +X：左邻格 (a, b) 占据、右邻格 (a, b−1) 空
        return layerCellOcc(m, a, b, zLo, zHi) && !layerCellOcc(m, a, b - 1, zLo, zHi);
    }
    if (dir == 1) {          // +Y：左邻格 (a−1, b) 占据、右邻格 (a, b) 空
        return layerCellOcc(m, a - 1, b, zLo, zHi) && !layerCellOcc(m, a, b, zLo, zHi);
    }
    if (dir == 2) {          // −X：左邻格 (a−1, b−1) 占据、右邻格 (a−1, b) 空
        return layerCellOcc(m, a - 1, b - 1, zLo, zHi) &&
               !layerCellOcc(m, a - 1, b, zLo, zHi);
    }
    // −Y：左邻格 (a, b−1) 占据、右邻格 (a−1, b−1) 空
    return layerCellOcc(m, a, b - 1, zLo, zHi) && !layerCellOcc(m, a - 1, b - 1, zLo, zHi);
}

/// 有向边的**归属格**（＝该边的**占据侧**那一格；用于"已走"标记）
inline void layerEdgeOwner(int32_t a, int32_t b, int32_t dir, int32_t* oi, int32_t* oj)
{
    if (dir == 0) {
        *oi = a;      *oj = b;
    } else if (dir == 1) {
        *oi = a - 1;  *oj = b;
    } else if (dir == 2) {
        *oi = a - 1;  *oj = b - 1;
    } else {
        *oi = a;      *oj = b - 1;
    }
}

/// 格 `(i, j)` 的第 `dir` 条边的**起点顶点**
inline void layerCellEdgeStart(int32_t i, int32_t j, int32_t dir, int32_t* a, int32_t* b)
{
    if (dir == 0) {
        *a = i;      *b = j;
    } else if (dir == 1) {
        *a = i + 1;  *b = j;
    } else if (dir == 2) {
        *a = i + 1;  *b = j + 1;
    } else {
        *a = i;      *b = j + 1;
    }
}

/// 顶点沿方向 `dir` 前进一步
inline void layerVertexAdvance(int32_t* a, int32_t* b, int32_t dir)
{
    if (dir == 0) {
        *a += 1;
    } else if (dir == 1) {
        *b += 1;
    } else if (dir == 2) {
        *a -= 1;
    } else {
        *b -= 1;
    }
}

/// 顶点 `(a, b)` 处、沿 `dir` 到达后，**下一条有向边**的方向
///
/// @note **转角规则**（先左转、再直行、再右转）：普通顶点只有一条出边 ⇒ 无歧义；
///       **鞍点**（对角相接的两块）有两条出边 ⇒ 左转优先 ⇒ 两块**各走各的环**
///       ⇒ 环集与占据位图**一一对应**（不合并、不交叉）。
int32_t layerNextDir(const XnStockModelInternal* m, int32_t a, int32_t b, int32_t dir,
                     double zLo, double zHi)
{
    const int32_t left = (dir + 1) % 4;
    if (layerEdgeActive(m, a, b, left, zLo, zHi)) {
        return left;
    }
    if (layerEdgeActive(m, a, b, dir, zLo, zHi)) {
        return dir;
    }
    return (dir + 3) % 4;                    // 右转（必有：出边数 ＝ 入边数）
}

/// 枚举某 Z 带内的**层轮廓**（**环集**）
///
/// @param[in]  m      内部表示。
/// @param[in]  zLo    层带下沿（mm）。
/// @param[in]  zHi    层带上沿（mm）。
/// @param[out] pt     点缓冲（**可为空** ⇒ 只计数，不写）。
/// @param[out] start  每环的起点下标（**可为空** ⇒ 只计数，不写）。
/// @param[out] outPt  接收点数合计（可为空）。
/// @return 环数。
///
/// @note **两段式用法**：先以 `pt == nullptr` 计数（得需求数）⇒ 再以真缓冲填充；
///       两次枚举之间模型**未被改写**（只读查询、同线程内无并发写）⇒ 计数与
///       实写**逐位相同**（P6 确定性）。
/// @note **遍历次序**：`j` 外层、`i` 内层（与列数组布局一致）、方向序 0→3 固定
///       ⇒ **同一模型必给出同一份环集**（无哈希序、无 `sincos`）。
/// @note 每个环的点列**首尾相同**（显式闭合）⇒ 调用方不必推断环的闭合。
int32_t enumerateLayerRings(const XnStockModelInternal* m, double zLo, double zHi,
                             XnVec3* pt, int32_t* start, int32_t* outPt)
{
    const int64_t nCell = static_cast<int64_t>(m->nx) * static_cast<int64_t>(m->ny);
    cellFlagClear(nCell);                   // "已走"标记整段清零
    int32_t nRing = 0;
    int32_t nPt = 0;
    const int64_t maxStep = 4 * nCell + 8;  // 环长上界（边数 ≤ 4·列数）
    for (int32_t j = 0; j < m->ny; ++j) {
        for (int32_t i = 0; i < m->nx; ++i) {
            for (int32_t dir = 0; dir < 4; ++dir) {
                int32_t a = 0;
                int32_t b = 0;
                layerCellEdgeStart(i, j, dir, &a, &b);
                if (!layerEdgeActive(m, a, b, dir, zLo, zHi)) {
                    continue;               // 不是边界边
                }
                const int64_t seed = static_cast<int64_t>(j) * m->nx + i;
                if (cellFlagGet(seed, static_cast<uint8_t>(dir))) {
                    continue;               // 已走过（属于别的环）
                }
                // ── 走一个环 ─────────────────────────────────────────────
                const int32_t startA = a;
                const int32_t startB = b;
                const int32_t startDir = dir;
                const int32_t ringBegin = nPt;
                int32_t va = a;
                int32_t vb = b;
                int32_t vd = dir;
                int32_t firstA = a;               // 环的**首个拐点**
                int32_t firstB = b;
                bool haveFirst = false;
                bool closed = false;
                for (int64_t step = 0; step <= maxStep; ++step) {
                    int32_t oi = 0;
                    int32_t oj = 0;
                    layerEdgeOwner(va, vb, vd, &oi, &oj);
                    cellFlagSet(static_cast<int64_t>(oj) * m->nx + oi,
                                static_cast<uint8_t>(vd));
                    int32_t na = va;
                    int32_t nb = vb;
                    layerVertexAdvance(&na, &nb, vd);
                    const int32_t nd = layerNextDir(m, na, nb, vd, zLo, zHi);
                    if (nd != vd) {
                        // 转角 ⇒ 该顶点是环上的**拐点**（**共线段合并**：只留拐点）
                        if (!haveFirst) {
                            firstA = na;
                            firstB = nb;
                            haveFirst = true;
                        }
                        if (pt != nullptr) {
                            pt[nPt].x = gridLineX(m, na);
                            pt[nPt].y = gridLineY(m, nb);
                            pt[nPt].z = zLo;
                        }
                        ++nPt;
                    }
                    va = na;
                    vb = nb;
                    vd = nd;
                    if (va == startA && vb == startB && vd == startDir) {
                        closed = true;
                        break;
                    }
                }
                if (!closed) {
                    // **内部一致性哨兵**（理论上不可达：出边数 ＝ 入边数 ⇒ 走必闭合）
                    // ⇒ 不可达时**如实中止**（返 -1）而不是给出半截轮廓。
                    return -1;
                }
                if (!haveFirst) {
                    // 理论上不可达（闭合环至少有 4 个拐点）⇒ 兜底：写起点两点
                    firstA = startA;
                    firstB = startB;
                    if (pt != nullptr) {
                        pt[nPt].x = gridLineX(m, startA);
                        pt[nPt].y = gridLineY(m, startB);
                        pt[nPt].z = zLo;
                    }
                    ++nPt;
                }
                // 环的**显式闭合**：末点 ＝ 首点（首尾同点 ⇒ 调用方不必推断闭合）
                if (pt != nullptr) {
                    pt[nPt].x = gridLineX(m, firstA);
                    pt[nPt].y = gridLineY(m, firstB);
                    pt[nPt].z = zLo;
                }
                ++nPt;
                if (start != nullptr) {
                    start[nRing] = ringBegin;
                }
                ++nRing;
            }
        }
    }
    if (outPt != nullptr) {
        *outPt = nPt;
    }
    return nRing;
}

/// 取模型的来源字段（**按整数值取**；公共头里 `XnStockModel.source` 的类型是
/// `int32_t`，取值域见 `XnStockSource` —— **以整数为准**，故不构成枚举字段）。
///
/// @note 公共头里 `XnStockModel.source` 的**类型是 `int32_t`**（取值域见
///       `XnStockSource`），不是枚举本身 ⇒ 此处做一次显式转换。
int32_t sourceOf(const XnStockModel* model)
{
    return model->source;
}

/// 判定来源是否**携带"已加工面标记"这一信息**
///
/// @note 与 `sourceIsAuthoritative` 当前取值域相同，但**概念不同**：前者问"这份
///       残料可不可信（能不能当清根依据）"，本函数问"这份残料**带不带**已加工
///       面标记"。预测来源本就不带（06 篇 §4.5：预测路径无此信息）；**来源未
///       指定**（`XN_STOCKSRC_NONE`）则**无从知道**带不带 ⇒ 同样不可采信 ⇒
///       读出侧报 `XN_MACHINED_NA`，**不是**假断言"未加工"（见文件头说明 ⑦）。
/// @note 写入口**不受**本判据约束（`MarkMachined*` 只拒预测来源）：数据先存下，
///       调用方声明来源后即可读出——读面收紧、写面不收紧。
bool sourceCarriesMachined(int32_t srcRaw)
{
    return srcRaw == XN_STOCKSRC_SIMULATED || srcRaw == XN_STOCKSRC_MEASURED;
}

// ── 角区提取（**逐列分类 + 跨列聚合**）────────────────────────────────────
//
// **判据（三者同时成立，缺一不可）**：
//   ① **资格**：该列的已加工标记读出为 `XN_MACHINED_YES`（`XN_MACHINED_NA`
//      与 `XN_MACHINED_NO` 的列**不参与**判定——06 篇 §4.5："清根只在前刀
//      **到过**的面上去做，否则会去动没资格动的面"）；
//   ② **厚度窗口**：残料帽厚度 `t = T − F` 落在 `[tMin, tMax]`，且 `t > 0`
//      （帽厚为 0 ⇒ 该列在本地基准面之上**无残料** ⇒ 不构成角区）；
//   ③ **半径（P6）**：`r_ub < prevToolR` ⇒ 前刀**确定进不去** ⇒ 未清 ⇒ 角区。
//
// **P6 的口径**（与 `XnStockQuery_Reach` 同源；公共头 rev9 / rev11 / rev12 登记）：
//   · `r_est` 取 **F 场台阶估计器**（`fFieldStepRadiusAt`）在**列心**的取值
//     ——**自由半径的下界估计**（不大于真值）；
//   · `r_ub = r_est + cellXY` ＝ **保守上界**（带宽 ＝ 1 格 ＝ 0.25mm）；
//   · 判**角区 / 未清**：`r_ub < prevToolR`（前刀**确定**进不去 ⇒ **产出**）；
//     判**已清**：`r_est >= prevToolR`（前刀**确定**进得去 ⇒ **不产出**）；
//     **保守带内**（`r_est < prevToolR <= r_ub`）⇒ 两个方向的充分条件**都不成立**
//     ⇒ 判**不可清** ⇒ **不产出**（**宁可漏清不可过切**）。
//   ⇒ "已清"与"保守带"都落在**不产出**的一侧 ⇒ 只需一个判据 `r_ub < prevToolR`。
//
// **⚠️ `minPocketR` 不参与本判据**：它走 **T 场**（找**更高**的邻居）⇒
// **帽会把自己的角藏起来**（帽列的邻居都比它低 ⇒ 找不到更高邻居 ⇒ 半径估计被
// 抬到射线步进上限）⇒ 公共头 rev9 登记"`minPocketR` **不可**用于 P6 判据"⇒
// 本入口的 P6 判定**一律用 F 场台阶估计器**。该字段的**语义与取值一字未动**：
// 仍被**有限性校验**，且记录里的 `minPocketR` 报的是 **T 场**量（与
// `XnStockQuery_Probe` / `_Reach` 同口径）⇒ **与判据用的 F 场值不是同一个数**。

/// 角区列标志的**位号**（单元标志 4 bit 里的 2 个）
constexpr uint8_t kCornerBit = 0;      ///< 该列是**角区列**
constexpr uint8_t kCornerSeenBit = 1;  ///< 该列**已归入**某个角区

/// 角区**聚合累加器**（**跨列聚合**的中间量）
struct XnCornerAgg {
    int32_t nCell;      ///< 覆盖列数
    double  sumX;       ///< 覆盖列中心的 X 之和
    double  sumY;       ///< 覆盖列中心的 Y 之和
    double  sumZ;       ///< 覆盖列帽中面高度 `(F + T) / 2` 之和
    double  maxThk;     ///< 角区内**最大**残料帽厚度
    double  minPocketR; ///< 角区内**最小**口袋半径（**T 场**量）
};

/// 该列**是否是尚未归入角区**的角区列（4 连通洪泛的"待处理"判据）
inline bool cornerCellPending(const XnStockModelInternal* m, int32_t i, int32_t j)
{
    if (i < 0 || j < 0 || i >= m->nx || j >= m->ny) {
        return false;
    }
    const int64_t cell = static_cast<int64_t>(j) * m->nx + i;
    return cellFlagGet(cell, kCornerBit) && !cellFlagGet(cell, kCornerSeenBit);
}

/// 角区**跨度**入栈（**固定容量**；满 ⇒ 返回 0）
inline bool pushCornerSpan(int32_t j, int32_t i0, int32_t i1, int32_t* depth)
{
    if (*depth >= kMaxCornerSpans) {
        return false;
    }
    s_cornerSpan[3 * (*depth) + 0] = j;
    s_cornerSpan[3 * (*depth) + 1] = i0;
    s_cornerSpan[3 * (*depth) + 2] = i1;
    ++(*depth);
    return true;
}

/// 把一段**角区列**标记为"已归入"并累加聚合量（**逐列升序**遍历）
///
/// @param[in]  m    内部表示。
/// @param[in]  j    行号。
/// @param[in]  i0   起始列（含）。
/// @param[in]  i1   终止列（含）。
/// @param[out] agg  聚合累加器。
///
/// @note **面积 ＝ 覆盖列数 × `cellXY²`**（列是 `cellXY × cellXY` 的方格 ⇒
///       面积是**真实聚合**，不是单列值）；**中心 ＝ 覆盖列的质心**（XY 取列
///       中心的均值、Z 取各列帽中面 `(F + T) / 2` 的均值）。
void markCornerSpan(const XnStockModelInternal* m, int32_t j, int32_t i0, int32_t i1,
                    XnCornerAgg* agg)
{
    for (int32_t i = i0; i <= i1; ++i) {
        const XnStockColumn* col = columnAt(m, i, j);
        const double capThk = col->topZ - col->floorZ;
        const double cx = gridLineX(m, i) + 0.5 * m->cellXY;   // 列中心 X
        const double cy = gridLineY(m, j) + 0.5 * m->cellXY;   // 列中心 Y
        const double midZ = 0.5 * (col->topZ + col->floorZ);   // 帽中面高度
        const double pocket = freeRadiusLowerBound(m, i, j);   // **T 场**口袋半径
        cellFlagSet(static_cast<int64_t>(j) * m->nx + i, kCornerSeenBit);
        ++agg->nCell;
        agg->sumX += cx;
        agg->sumY += cy;
        agg->sumZ += midZ;
        if (capThk > agg->maxThk) {
            agg->maxThk = capThk;
        }
        if (agg->nCell == 1 || pocket < agg->minPocketR) {
            agg->minPocketR = pocket;
        }
    }
}

/// 分类：标出**角区列**（逐列判据；P6 充分条件方向）
///
/// @param[in] m  内部表示。
/// @param[in] q  角区查询（窗口、前刀半径）。
/// @return `XN_OK`（判定完成）。
///
/// @note 分类结果留在**单元标志暂存区**里（**线程局部**）⇒ 聚合阶段复用，
///       **不重算**半径估计（省一半算量，且两次口径**逐位相同**）。
XnStatus classifyCornerColumns(const XnStockModelInternal* m, const XnStockCornerQuery* q)
{
    const int64_t nCell = static_cast<int64_t>(m->nx) * static_cast<int64_t>(m->ny);
    cellFlagClear(nCell);
    if (!sourceCarriesMachined(sourceOf(&m->head))) {
        // 来源**不携带**"已加工面标记"（预测来源 / 来源未指定）⇒ 全部列读出
        // `XN_MACHINED_NA` ⇒ **无资格列** ⇒ 无角区（**不是**"判成已加工"）。
        return XN_OK;
    }
    const double cellXY = m->cellXY;
    const double half = 0.5 * cellXY;
    for (int32_t j = 0; j < m->ny; ++j) {
        for (int32_t i = 0; i < m->nx; ++i) {
            const XnStockColumn* col = columnAt(m, i, j);
            if (col->machined == 0) {
                continue;                    // 资格：无"已加工"标记 ⇒ 不参与判定
            }
            const double capThk = col->topZ - col->floorZ;
            if (!(capThk > 0.0)) {
                continue;                    // 帽厚为 0 ⇒ 基准面之上**无残料**
            }
            if (capThk < q->tMin || capThk > q->tMax) {
                continue;                    // 厚度窗口外 ⇒ 不参与判定
            }
            // **F 场台阶估计器**（**任一 `F` 变化即算台阶**）在**列心**的取值
            const double rEst = fFieldStepRadiusAt(m, i, j, half, half);
            const double rUb = rEst + cellXY; // 保守上界（带宽 ＝ 1 格）
            if (!(rUb < q->prevToolR)) {
                continue;                    // 非"前刀确定进不去" ⇒ 不产出（含保守带）
            }
            cellFlagSet(static_cast<int64_t>(j) * m->nx + i, kCornerBit);
        }
    }
    return XN_OK;
}

/// 聚合：把**角区列**按 **4 连通**聚成角区，逐区产出记录
///
/// @param[in]  m    内部表示。
/// @param[out] buf  记录缓冲（**可为空** ⇒ 只计数，不写）。
/// @param[in]  cap  缓冲容量（元素数）。
/// @return 角区数（需求数）；`-1` ＝ 跨度栈容量不足（实现容量限制）。
///
/// @note **4 连通**：仅**共边**相邻的角区列属于同一角区（对角相接**不合并**）
///       ⇒ 角区是**连通的列集合**，不是"数学上的一个点"。
/// @note **记录级聚合是真实的**（**跨列聚合**，不是单列值冒充）：面积 ＝ 覆盖
///       列数 × `cellXY²`；中心 ＝ 覆盖列的**质心**；`maxThk` ＝ 区内**最大**
///       帽厚；`minPocketR` ＝ 区内**最小**口袋半径（**T 场**量）。
int32_t aggregateCorners(const XnStockModelInternal* m, XnStockCorner* buf, int32_t cap)
{
    const int64_t nCell = static_cast<int64_t>(m->nx) * static_cast<int64_t>(m->ny);
    cellFlagClearBit(nCell, kCornerSeenBit);
    const double cellArea = m->cellXY * m->cellXY;
    int32_t nRec = 0;
    int32_t depth = 0;                        // 跨度栈深度
    for (int32_t j = 0; j < m->ny; ++j) {
        for (int32_t i = 0; i < m->nx; ++i) {
            const int64_t seed = static_cast<int64_t>(j) * m->nx + i;
            if (!cellFlagGet(seed, kCornerBit) || cellFlagGet(seed, kCornerSeenBit)) {
                continue;                    // 不是角区列，或已归入某个角区
            }
            XnCornerAgg agg;
            agg.nCell = 0;
            agg.sumX = 0.0;
            agg.sumY = 0.0;
            agg.sumZ = 0.0;
            agg.maxThk = 0.0;
            agg.minPocketR = 0.0;
            // 种子所在行内的**极大连续角区段**
            int32_t i0 = i;
            while (i0 > 0 && cornerCellPending(m, i0 - 1, j)) {
                --i0;
            }
            int32_t i1 = i;
            while (i1 + 1 < m->nx && cornerCellPending(m, i1 + 1, j)) {
                ++i1;
            }
            if (!pushCornerSpan(j, i0, i1, &depth)) {
                return -1;                   // 跨度栈满 ⇒ 实现容量不足
            }
            markCornerSpan(m, j, i0, i1, &agg);
            while (depth > 0) {
                --depth;
                const int32_t jj = s_cornerSpan[3 * depth + 0];
                const int32_t a0 = s_cornerSpan[3 * depth + 1];
                const int32_t a1 = s_cornerSpan[3 * depth + 2];
                for (int32_t up = 0; up < 2; ++up) {
                    const int32_t row = (up == 0) ? (jj - 1) : (jj + 1);
                    if (row < 0 || row >= m->ny) {
                        continue;
                    }
                    int32_t x = a0;
                    while (x <= a1) {
                        if (!cornerCellPending(m, x, row)) {
                            ++x;
                            continue;
                        }
                        int32_t s0 = x;
                        while (s0 > 0 && cornerCellPending(m, s0 - 1, row)) {
                            --s0;
                        }
                        int32_t s1 = x;
                        while (s1 + 1 < m->nx && cornerCellPending(m, s1 + 1, row)) {
                            ++s1;
                        }
                        if (!pushCornerSpan(row, s0, s1, &depth)) {
                            return -1;
                        }
                        markCornerSpan(m, row, s0, s1, &agg);
                        x = s1 + 1;
                    }
                }
            }
            if (buf != nullptr && nRec < cap) {
                XnStockCorner rec;
                rec.face = -1;               // 列模型无"面 → 列"映射 ⇒ **未定面**
                rec.pad0 = 0;
                rec.center.x = agg.sumX / static_cast<double>(agg.nCell);
                rec.center.y = agg.sumY / static_cast<double>(agg.nCell);
                rec.center.z = agg.sumZ / static_cast<double>(agg.nCell);
                // **派生法向**（**诚实口径**，不是臆造的几何法向）：角区残料是
                // **恒着地**的帽柱（`F ≤ B ≤ T` ⇒ 帽 `[F, T]` 之下仍有料）⇒
                // 它**坐落**在该列的本地已加工基准面 `F` 上；而 `F` 是**一个高度
                // 值** ⇒ 该处的基准面**就是一个水平面** ⇒ 它的外法向**精确地**
                // 是 `(0, 0, 1)`（指向帽的一侧）⇒ **从列高度场派生的真实法向**。
                // ⚠️ 它**只表达**"帽立在哪个水平基准面上"，**不表达**立柱侧壁
                // 的朝向（后者属边界曲线那半边表示 ⇒ 须 XK）。
                rec.normal.x = 0.0;
                rec.normal.y = 0.0;
                rec.normal.z = 1.0;
                rec.minPocketR = agg.minPocketR;   // **T 场**量（与判据值不同）
                rec.maxThk = agg.maxThk;
                rec.area = static_cast<double>(agg.nCell) * cellArea;
                buf[nRec] = rec;
            }
            ++nRec;
        }
    }
    return nRec;
}

/// 模型的初始材料体积（mm³；高度场盒近似）
double initialVolume(const XnStockModelInternal* m)
{
    const double height = m->head.bbMax.z - m->head.bbMin.z;
    const double cellArea = m->cellXY * m->cellXY;
    return static_cast<double>(m->nx) * static_cast<double>(m->ny) *
           cellArea * height;
}

/// 判定来源是否**权威**（仿真权威或实测）
///
/// @note 契约的 `@note` 说"等价于「`source != XN_STOCKSRC_PREDICTED`」"，
///       而 `@param` 说"非 0 = 权威：仿真权威或实测"。两者在"来源未指定"
///       （`XN_STOCKSRC_NONE`）这一态上不一致：本实现取后者（**未声明来源
///       不等于权威**），否则一个还没声明来源的模型会被判成"权威残料"。
///       见文件头缺口 ②。
bool sourceIsAuthoritative(int32_t srcRaw)
{
    return srcRaw == XN_STOCKSRC_SIMULATED || srcRaw == XN_STOCKSRC_MEASURED;
}

}  // namespace

// ── 创建残料模型（由毛坯初始化）────────────────────────────────────────────
//
// **盒与棒是真实实现**：解析包围盒 → `nx × ny` 列高度场 → 列的初始状态为
// "未加工"（`topZ = bbMax.z`，`floorZ = bbMin.z`）。
// **实体/网格/无毛坯降级**：它们的包围盒须 XK 的包围盒查询（"无毛坯"还要从
// 零件几何反推，06 篇 §2.1）⇒ `XN_NOT_IMPLEMENTED`。
//
// **新模型处于"来源未指定"**（`source = XN_STOCKSRC_NONE`，`predicted = 0`）：
// 调用方随后用 `XnStockModel_SetSource` 显式声明来源——这是"重建后做权威
// 更新"能走通的前提，见文件头缺口 ②。
XnStatus XnStockModel_Create(int32_t part, const XnStock* stock, XnArena* arena,
                             XnStockModel** out)
{
    if (part < 0 || stock == nullptr || arena == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    XnPrepFault fault = XN_PREPFAULT_OK;
    const XnStatus stStock = XnStock_Validate(stock, &fault);
    if (stStock != XN_OK) {
        return stStock;                           // XN_PREP_FAULT
    }
    const int32_t stockTypeRaw = sEnumRaw(stock->type);   // **按位取值**（不读枚举值）
    if (stockTypeRaw != XN_STOCK_BLOCK && stockTypeRaw != XN_STOCK_CYLINDER) {
        return XN_NOT_IMPLEMENTED;               // 缺 XK 的包围盒查询
    }
    XnVec3 bbMin;
    XnVec3 bbMax;
    const XnStatus stBox = stockGlobalBox(stock, &bbMin, &bbMax);
    if (stBox != XN_OK) {
        return stBox;                             // 坐标系非法
    }
    const double dx = bbMax.x - bbMin.x;
    const double dy = bbMax.y - bbMin.y;
    const double dz = bbMax.z - bbMin.z;
    if (!(dx > 0.0) || !(dy > 0.0) || !(dz > 0.0)) {
        return XN_BAD_PARAM;                      // 包围盒退化
    }
    const int64_t nx = static_cast<int64_t>(std::ceil(dx / kCellXY));
    const int64_t ny = static_cast<int64_t>(std::ceil(dy / kCellXY));
    if (nx < 1 || ny < 1) {
        return XN_BAD_PARAM;
    }
    const int64_t nCol = nx * ny;                 // 溢出检查在下方显式做
    if (nx > 0 && nCol / nx != ny) {
        return XN_OOM;                             // 列数乘法溢出
    }
    XnStockModelInternal* model = nullptr;
    const XnStatus stModel = XN_ARENA_NEW(arena, XnStockModelInternal, 1, &model);
    if (stModel != XN_OK) {
        return stModel;                           // XN_OOM（配额不足）
    }
    XnStockColumn* cols = nullptr;
    const XnStatus stCols = XN_ARENA_NEW(arena, XnStockColumn, nCol, &cols);
    if (stCols != XN_OK) {
        return stCols;                            // XN_OOM（体素量超出配额）
    }
    model->magic = kModelMagic;
    model->nx = static_cast<int32_t>(nx);
    model->ny = static_cast<int32_t>(ny);
    model->nFaceMark = 0;
    model->cellXY = kCellXY;
    model->col = cols;
    model->head.structSize = static_cast<int32_t>(sizeof(XnStockModel));
    model->head.predicted = 0;                   // 来源未指定 ⇒ 非预测
    model->head.nOps = 0;
    model->head.bbMin = bbMin;
    model->head.bbMax = bbMax;
    model->head.source = static_cast<int32_t>(XN_STOCKSRC_NONE);        // 待调用方声明
    // 初始化列：未加工 ⇒ 顶面在毛坯顶、基准面在毛坯底、该列自身切到的最低面同在毛坯底
    // （**双底列**，W147：初始 `B = F = bbMin.z`、`T = bbMax.z` ⇒ `capThk` = 毛坯全高）
    for (int64_t k = 0; k < nCol; ++k) {
        cols[k].topZ = bbMax.z;
        cols[k].floorZ = bbMin.z;
        cols[k].baseZ = bbMin.z;
        cols[k].machined = 0;
    }
    model->head.residualVol = initialVolume(model);
    model->head.removedVol = 0.0;
    *out = &model->head;
    return XN_OK;
}

// ── 汇总残料模型统计 ───────────────────────────────────────────────────────
//
// 《06 篇》§4.3 的定位：`XnStockModel` **就是**统计出参（"已冻结的
// `XnStockModel` 只有统计字段，是 Stats 出参"），故本入口原样回报并补齐
// `structSize`。体积量在写入面（`TrimColumn`）时**增量维护**，故这里回报的
// 值与模型内部恒一致。
XnStatus XnStockModel_Stats(const XnStockModel* model, XnStockModel* stats)
{
    if (model == nullptr || stats == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stats->structSize != static_cast<int32_t>(sizeof(XnStockModel))) {
        return XN_BAD_PARAM;
    }
    if (!modelBoxMinFinite(model) || !modelBoxMaxFinite(model)) {
        // 残料模型的包围盒非有限（**第三类浮点入参**，rev6 / D-94）：本入口是
        // **整结构转发**（`*stats = *model`）⇒ 包围盒的非有限值会**原样落进**
        // 调用方的统计出参 ⇒ 调用方拿到的是**被毒化的统计**。与
        // `XnStockQuery_Info` 同判据、同错误码（只报错、绝不修正）；校验置于
        // **任何落笔之前** ⇒ 失败时 `*stats` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (!modelVolumeFinite(model)) {
        // 残料模型的**体量字段**非有限（**第三类浮点入参**，rev7 / W102）：本入口
        // **整结构转发**（`*stats = *model`）⇒ 体量的非有限值会**原样落进**调用方
        // 的统计出参 ⇒ 下游拿它做**算术**（材料去除率 = `removedVol / residualVol`、
        // 剩余体积百分比）⇒ 非有限值**污染下游**。
        // **口径与包围盒一视同仁**（D-140："读出面向外给出的一切数值都要有限"）：
        // 包围盒是**基准**、体量是**结果**，但两者都经本入口**向外给出** ⇒ 同样
        // "非有限即拒"（只报错、绝不修正：不夹值、不换缺省）。
        // **只判非有限**：`0` 是**合法值**（还没切 / 还没去除）⇒ 不引入值域判据。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*stats` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    *stats = *model;
    stats->structSize = static_cast<int32_t>(sizeof(XnStockModel));
    return XN_OK;
}

// ── 查残料模型的来源三态 ───────────────────────────────────────────────────
//
// `XN_STOCKSRC_NONE` 是哨兵（"来源未指定"），**不会被写出**：模型尚未声明
// 来源时本入口不回答来源（`XN_BAD_PARAM`），而不是把哨兵当成答案。
// **rev3（2026-10-20，负责人裁决 D-48）——本入口**如实读出**当前来源，包括
// "来源未指定"（`XN_STOCKSRC_NONE`）**。
//
// **rev2 的做法是错的**：它对 `XN_STOCKSRC_NONE` 返回 `XN_BAD_PARAM`（"哨兵不
// 作为答案"）。但 `XnStockModel_Create` 产出的模型**正是**该状态（"待调用方
// 声明来源"）⇒ **新建模型永远读不出自己的来源**。而 D-44 改判后的
// `XnProbe_ApplyMeasured` 的来源闸门正是靠本入口判"是不是 `XN_STOCKSRC_PREDICTED`"
// ⇒ 闸门对**任何新建模型**都恒失败 ⇒ 实测回写**恒不可用**（入口从"恒
// `XN_NOT_IMPLEMENTED`"变成"恒 `XN_BAD_PARAM`"——把一个明白的诚实桩换成隐蔽的
// 失败，**这比原桩更坏**）。
//
// **裁决依据**：`StockQuery.h` 的 `XnStockQuery_Source` 的 `@retval` **只列"空指
// 针"**为失败原因，**并未规定"来源为 NONE 时报错"** ⇒ 那是实现自加的规则，
// 而它与 `XnStockModel_Create` 的"新模型处于来源未指定"**直接冲突**。
//
// **"拒绝 NONE"的纪律不变，但落在写入面**：`XN_STOCKSRC_NONE` 作为**输入声明**
// 仍被拒绝（`XnStockModel_SetSource` 明写"不得为 `XN_STOCKSRC_NONE`"）——
// **不接受 NONE 作为声明**与**读不出 NONE 状态**是两件事，前者管住写入，后者
// 不该让读取失败。
XnStatus XnStockQuery_Source(const XnStockModel* model, XnStockSource* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = static_cast<XnStockSource>(sourceOf(model));   // **出参方向**：结果字段
    return XN_OK;
}

// ── 判残料是否为权威来源 ───────────────────────────────────────────────────
XnStatus XnStockQuery_IsAuthoritative(const XnStockModel* model, int32_t* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    *out = sourceIsAuthoritative(sourceOf(model)) ? 1 : 0;
    return XN_OK;
}

// ── 读残料模型的能力与来源视图 ─────────────────────────────────────────────
//
// **分辨率字段的诚实说明**：本实现是**逐列高度场**（Z 向连续，无分层量化），
// 故 `nLayer` 与 `layerDZ` 恒为 0——"0 = 不构成分辨率下限"，调用方据此**不会**
// 因厚度窗口而误判"分辨率不足"。`cellXY` 给出 XY 分辨率下限。
XnStatus XnStockQuery_Info(const XnStockModel* model, XnStockModelInfo* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnStockModelInfo))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    if (!modelBoxMinFinite(model) || !modelBoxMaxFinite(model)) {
        // 残料模型的包围盒非有限（**第三类浮点入参**，rev6 / D-94）：`bbMin`/
        // `bbMax` 是**公共头里的可写字段** ⇒ 调用方**能**在模型建出后把它们
        // 改成 `NaN`/`±Inf`；本入口把包围盒**原样转发** ⇒ 转发出去的就是一份
        // **被毒化的视图**：下游把 `bbMin` 当**被减数**做列下标换算
        // `floor((x - bbMin.x) / cellXY)` ⇒ `(int32_t)NaN`（**UB**，不是"取 0"）
        // ⇒ 野指针写 ⇒ SIGSEGV（W90 实测栈：`sProbeColumn` → `sSweepMove` →
        // `sJudgeRun` → `sJudge` → `XnMaterial_Account`）。
        // **只报错、绝不修正**（不夹值、不换缺省、不静默忽略，AGENTS.md §3.3）；
        // 校验置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
        // ⚠️ `Create` 产出的模型包围盒**必为有限**（毛坯经 `XnStock_Validate`
        // 与原点守卫）⇒ 本判据**不会**误伤合法模型，只拦**被改写**的模型。
        return XN_BAD_PARAM;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
    out->predicted = model->predicted;
    out->nOps = model->nOps;
    out->nx = internal->nx;
    out->ny = internal->ny;
    out->nLayer = 0;                              // 逐列模型无分层量化
    out->cellXY = internal->cellXY;
    out->layerDZ = 0.0;                          // Z 向连续 ⇒ 无下限
    out->source = static_cast<XnStockSource>(sourceOf(model));   // **出参方向**：结果字段
    out->bbMin = model->bbMin;
    out->bbMax = model->bbMax;
    return XN_OK;
}

// ── 残料点查询 ─────────────────────────────────────────────────────────────
//
// **"此处无残料"是正常结果**：返回 `XN_OK` 且 `hasResidual == 0`、**
// `capThk == 0`；它与"查询失败"（返回错误码）是两回事。
//
// **"还有没有料"的判定口径**（06 篇 §4.5：列顶高度 ⇒ 判断该位置是否还有料）：
// `hasResidual` 判的是**列顶相对毛坯底面**（`topZ > 毛坯底面`）——**不是**
// `topZ − floorZ`。`floorZ` 是"已加工基准面"（切到哪了），**不参与**"还有
// 多少料"的判定：残料推进只移除 `zFloor` **以上**的材料，`zFloor` 以下的材料
// **仍在工件里、仍记在体量账上** ⇒ 若按 `capThk` 判"无残料"，就会把"下面还
// 有料"的列报成没料 ⇒ 清根与区域清除**漏料 ⇒ 过切**。本判据与体量账同口径
// （列的材料高度 × 单元面积 ⇒ 账上非零 ⟺ 本列 `hasResidual == 1`）⇒ 同一份
// 材料必给同一个答案（文件头说明 ⑥）。
//
// **`machined` 的三态**：只有**权威来源**（仿真权威 / 实测）携带该信息；预测
// 来源与**来源未指定**（`XN_STOCKSRC_NONE`）都不携带 ⇒ `XN_MACHINED_NA`，
// 调用方不得据此推断"已加工"或"未加工"（文件头说明 ⑦）。
//
// **【rev9 / W147 · 双底列】`capThk` 与 `floorZ` 的读法**：
//   公式**一字未改**（`capThk = col->topZ − col->floorZ`）⇒ **语义变真**：
//   `floorZ` 现在是**本地已加工基准面 F** ⇒ ① **被 `TrimColumn` 切过的列**：
//   `T = F` ⇒ `capThk` **仍恒为 0**（既有断言逐位不变）；② **角区列**（自身
//   未被切、经 `SetFloor` 抬过本地基准面）：`F ≠ B` ⇒ `capThk = T − F` **为真
//   值**（此前恒 0 ⇒ 角区残料无处可存）；③ **未加工列**：`F` = 毛坯底 ⇒
//   `capThk` = **毛坯全高**（**事实，不是缺陷**；调用方须先按 `machined` 过滤）。
//   `out->floorZ` 报的是 **F**（**不是**"该列自身切到的最低面" `B`——那是内部
//   量，**不对外暴露**）⇒ 角区列上 `floorZ` 报的是**本地基准面**（如 30），
//   而非该列自身的底面（0）。
//
// **【D-88 登记】非有限浮点入参（现象 → 依据 → 处置 → 待裁）**：
//   现象——`x`/`y` 为 `NaN` 时，`locateColumn` 的下标换算给出的是**未定义
//         行为**的结果（`static_cast<int32_t>(NaN)`），x86 实测落在
//         `INT32_MIN`、被随后的 `i < 0` **偶然**兜住 ⇒ 换编译器/优化级别
//         就可能不兜；而 `±Inf` 更穿得过 `!(x > 0.0)` 一类判据 ⇒ 入口**静默
//         答"模型之外"**（`hasResidual == 0` / 厚度 0 / 柱顶 = 毛坯底面）
//         ⇒ 下游把"查不到"当成"没残料" ⇒ **漏料 ⇒ 过切**。
//   依据——`23 篇` D-88（NaN/Inf 入参审计）与 D-64（NaN 使判据静默失效）；
//         AGENTS.md §3.3「不自动修正」「失败路径不改写调用方出参」。
//   处置——**所有带浮点入参的入口**在**任何落笔之前**校验入参有限 ⇒ 非有限
//         ⇒ `XN_BAD_PARAM`，**出参一律不动**（不夹 0、不换缺省、不静默忽略）。
//         `locateColumn` 内另设显式有限性判据 ⇒ **不再依赖 UB 的偶然结果**。
//   待裁——公共头 `XN/Setup/StockQuery.h` 的 `@retval` 只列"空指针"，未列
//         非有限入参 ⇒ 公共头已冻结，**本组不改公共头**，由负责人裁决是否
//         追加说明（**不自行解冻**）。
XnStatus XnStockQuery_Probe(const XnStockModel* model, double x, double y,
                             XnStockProbe* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y)) {
        return XN_BAD_PARAM;                      // 非有限坐标：判据会静默失效
    }
    if (!modelBoxMinFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：`bbMin` 是
        // 公共头里的**可写**字段 ⇒ 调用方能改写它 ⇒ `locateColumn` 的下标换算
        // 得 `NaN` ⇒ 落进"模型之外"分支 ⇒ **静默答"此处无残料"** ⇒ 漏料 ⇒ 过切。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*out` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (out->structSize != static_cast<int32_t>(sizeof(XnStockProbe))) {
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    out->structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    out->machined = XN_MACHINED_NA;
    out->minPocketR = 0.0;
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        // 模型之外：没有材料，也没有列
        out->hasResidual = 0;
        out->topZ = model->bbMin.z;
        out->floorZ = model->bbMin.z;
        out->capThk = 0.0;
        if (sourceCarriesMachined(sourceOf(model))) {
            out->machined = XN_MACHINED_NO;
        }
        return XN_OK;
    }
    const XnStockColumn* col = columnAt(internal, i, j);
    const double capThk = col->topZ - col->floorZ;
    // "还有没有料"＝**列顶高于毛坯底面**（`floorZ` 不参与该判定，见上）
    out->hasResidual = (col->topZ > model->bbMin.z) ? 1 : 0;
    out->topZ = col->topZ;
    out->floorZ = col->floorZ;
    out->capThk = capThk;
    out->minPocketR = freeRadiusLowerBound(internal, i, j);
    if (sourceCarriesMachined(sourceOf(model))) {
        out->machined = (col->machined != 0) ? XN_MACHINED_YES : XN_MACHINED_NO;
    }
    return XN_OK;
}

// ── 查某列的残料柱顶高度 ───────────────────────────────────────────────────
//
// **无残料不是失败**：该列无余料时返回 `XN_OK`，`out` 为该列的基准面高度
// （即残料帽厚度为 0）。
XnStatus XnStockQuery_TopZ(const XnStockModel* model, double x, double y,
                            double* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y)) {
        return XN_BAD_PARAM;                      // 非有限坐标：判据会静默失效
    }
    if (!modelBoxMinFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：`NaN` 让
        // `locateColumn` 的下标换算恒假 ⇒ 静默答"模型之外 ⇒ 无材料" ⇒
        // **漏料 ⇒ 过切**。校验置于**任何落笔之前** ⇒ 失败时 `*out` 未改写。
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = model->bbMin.z;                    // 模型之外 ⇒ 无材料
        return XN_OK;
    }
    *out = columnAt(internal, i, j)->topZ;
    return XN_OK;
}

// ── 查某点处的连续材料厚度（自 z 向上量测）─────────────────────────────────
//
// 量测方向恒为 **+Z**：自 `z` 起材料连续存在的那一段高度。
XnStatus XnStockQuery_Thickness(const XnStockModel* model, double x, double y,
                                 double z, double* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y) || !std::isfinite(z)) {
        return XN_BAD_PARAM;                      // 非有限坐标/基准面
    }
    if (!modelBoxMinXYFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：本入口只用
        // `bbMin` 的 **X/Y**（`locateColumn` 的下标换算）⇒ 只判这两个分量
        // （不对不读的 Z 分量做过度校验）。`NaN` ⇒ 静默答"模型之外 ⇒ 厚度 0"
        // ⇒ **漏料 ⇒ 过切**。校验置于**任何落笔之前** ⇒ 失败时 `*out` 未改写。
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = 0.0;                               // 模型之外无材料
        return XN_OK;
    }
    const XnStockColumn* col = columnAt(internal, i, j);
    const double thk = col->topZ - z;
    *out = (thk > 0.0) ? thk : 0.0;
    return XN_OK;
}

// ── 查某列的已加工面标记（列级三态）────────────────────────────────────────
//
// **只有权威来源（仿真权威 / 实测）携带该信息**：预测来源本就无此信息（06 篇
// §4.5），**来源未指定**（`XN_STOCKSRC_NONE`）则**根本不知道**⇒ 两者一律
// `XN_MACHINED_NA`。报 `XN_MACHINED_NO` 那是**假断言**"没被切削过"（文件头
// 说明 ⑦）。
//
// **模型之外**：权威来源下报 `XN_MACHINED_NO`（该处从未被切削）；非权威来源在
// 上一步已返回 `NA` ⇒ 不会在这里假断言。
XnStatus XnStockQuery_Machined(const XnStockModel* model, double x, double y,
                               XnMachinedState* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y)) {
        return XN_BAD_PARAM;                      // 非有限坐标：判据会静默失效
    }
    if (!modelBoxMinXYFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：本入口只用
        // `bbMin` 的 **X/Y**（`locateColumn` 的下标换算）⇒ 只判这两个分量。
        // `NaN` ⇒ 静默答"模型之外 ⇒ 从未被切削" ⇒ 清根资格判定失真。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*out` 未改写。
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    if (!sourceCarriesMachined(sourceOf(model))) {
        *out = XN_MACHINED_NA;                    // 来源不携带该信息
        return XN_OK;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        *out = XN_MACHINED_NO;                    // 模型之外从未被切削
        return XN_OK;
    }
    *out = (columnAt(internal, i, j)->machined != 0) ? XN_MACHINED_YES
                                                      : XN_MACHINED_NO;
    return XN_OK;
}

// ── 查某面是否已被前序工序加工过（面级三态）────────────────────────────────
//
// 面级标记由**面标记表**承载（`MarkMachinedFace` 写入）：面 → 列的聚合
// 需要"面覆盖哪些列"的几何映射（XK 侧），本实现给不出，故只记面级事实。
//
// **这是过切防线的面级入口**：清根只应在 `XN_MACHINED_YES` 的面上动刀；
// 返回 `XN_MACHINED_NA`（预测来源 / 来源未指定）时，正确处置是**拒绝**在该面
// 生成刀路，或改用仿真权威残料重来。
//
// **来源判据先于标记表**：非权威来源（预测 / 来源未指定）的残料数据出处不明
// ⇒ 其标记**不可采信** ⇒ 报 `NA`（与列级入口**同一个答案**，见文件头说明 ⑦）。
XnStatus XnStockQuery_FaceMachined(const XnStockModel* model, XnHandle geomSet,
                                    int32_t face, XnMachinedState* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (face < 0) {
        return XN_BAD_PARAM;                      // 面下标越界
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    if (!sourceCarriesMachined(sourceOf(model))) {
        *out = XN_MACHINED_NA;                    // 来源不携带该信息
        return XN_OK;
    }
    for (int32_t k = 0; k < internal->nFaceMark; ++k) {
        if (internal->faceMark[k].used != 0 &&
            internal->faceMark[k].geomSet == geomSet &&
            internal->faceMark[k].face == face) {
            *out = XN_MACHINED_YES;
            return XN_OK;
        }
    }
    *out = XN_MACHINED_NO;
    return XN_OK;
}

// ── 区域残料查询（盒域 → 是否有残、厚度区间、残料体积）─────────────────────
//
// **采样口径**：取**列中心**落在盒域内的列（确定性、与遍历顺序无关）。
//
// **两个口径，各司其职**（文件头说明 ⑥）：
//   · "**还有没有料**"（`hasResidual`）与"**残料体积**"（`residualVol`）按
//     **列的材料高度**（列顶相对毛坯底面）判 ⇒ 与**模型体量账同口径**
//     ⇒ 逐列判定与体量账对同一份材料给**同一个答案**（漏料方向被堵死）。
//   · "**厚度统计**"（`thkMin` / `thkMax` / `thkAvg`）仍取**残料帽厚度**
//     （基准是该列的已加工面）——这是**冻结头明写**的口径（`StockQuery.h`
//     "厚度统计取残料帽厚度…与清根的厚度窗口语义一致"），故**不动**。
//     ⚠️ 帽厚度与材料高度**不是**同一个量（`TrimColumn` 把 `floorZ` 抬到
//     `topZ` ⇒ 被切过的列帽厚度恒为 0）⇒ 二者不同口径属**待裁**（见说明 ⑥）。
//
// **面限定分支降级**：`region->face >= 0` 时要按面限定，而"面 → 列"的几何
// 映射本实现给不出 ⇒ 降级 `XN_NOT_IMPLEMENTED`（**不谎称**已按面过滤）。
XnStatus XnStockQuery_Region(const XnStockModel* model,
                              const XnStockRegion* region, XnStockRegionStat* stat)
{
    if (model == nullptr || region == nullptr || stat == nullptr) {
        return XN_BAD_PARAM;
    }
    if (stat->structSize != static_cast<int32_t>(sizeof(XnStockRegionStat))) {
        return XN_BAD_PARAM;
    }
    if (!regionBoxFinite(region)) {
        // 盒域两角非有限（**第三类浮点入参**，D-94）：`NaN` 让范围判据**恒为
        // false** ⇒ 盒域过滤被架空 ⇒ 区域外的列被计入统计（静默答错）。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*stat` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (!modelBoxMinFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：本入口的
        // 采样列坐标 `cx`/`cy` 由 `model->bbMin` 导出 ⇒ `NaN` 让范围判据恒假
        // ⇒ **盒域过滤被架空** ⇒ 区域外的列被计入统计（静默答错 ⇒ 过切）。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*stat` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (region->face >= 0) {
        return XN_NOT_IMPLEMENTED;               // 缺"面 → 列"的几何映射
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;
    }
    stat->structSize = static_cast<int32_t>(sizeof(XnStockRegionStat));
    stat->hasResidual = 0;
    stat->nMachined = 0;
    stat->nSampled = 0;
    stat->thkMin = 0.0;
    stat->thkMax = 0.0;
    stat->thkAvg = 0.0;
    stat->residualVol = 0.0;
    double sum = 0.0;
    double thkMin = 0.0;
    double thkMax = 0.0;
    int32_t nSampled = 0;
    int32_t nThk = 0;                             // 帽厚度 > 0 的采样列数
    int32_t nMachined = 0;
    int32_t hasResidual = 0;
    double residualVol = 0.0;
    const double cellArea = internal->cellXY * internal->cellXY;
    for (int32_t j = 0; j < internal->ny; ++j) {
        const double cy = model->bbMin.y +
                          (static_cast<double>(j) + 0.5) * internal->cellXY;
        if (cy < region->bbMin.y || cy > region->bbMax.y) {
            continue;
        }
        for (int32_t i = 0; i < internal->nx; ++i) {
            const double cx = model->bbMin.x +
                              (static_cast<double>(i) + 0.5) * internal->cellXY;
            if (cx < region->bbMin.x || cx > region->bbMax.x) {
                continue;
            }
            const XnStockColumn* col = columnAt(internal, i, j);
            const double capThk = col->topZ - col->floorZ;   // 帽厚度（已加工面之上）
            const double matH = col->topZ - model->bbMin.z;  // 材料高度（毛坯底面之上）
            ++nSampled;
            if (col->machined != 0) {
                ++nMachined;
            }
            if (matH > 0.0) {
                // "还有没有料"（与模型体量账同口径）：该列在体量账里的贡献
                // ＝ matH × 单元面积 > 0 ⇔ hasResidual == 1
                hasResidual = 1;
                residualVol += matH * cellArea;
            }
            if (capThk > 0.0) {
                // 厚度统计口径（冻结头：残料帽厚度）；下界由"首个有帽厚度的
                // 采样列"初始化（原用"首个采样列"，首列帽厚度为 0 时会把下界
                // 错留为 0）
                ++nThk;
                if (nThk == 1 || capThk < thkMin) {
                    thkMin = capThk;
                }
                if (capThk > thkMax) {
                    thkMax = capThk;
                }
                sum += capThk;
            }
        }
    }
    stat->hasResidual = hasResidual;
    stat->nMachined = nMachined;
    stat->nSampled = nSampled;
    stat->thkMin = (nThk > 0) ? thkMin : 0.0;
    stat->thkMax = (nThk > 0) ? thkMax : 0.0;
    stat->thkAvg = (nThk > 0 && nSampled > 0) ? (sum / nSampled) : 0.0;
    stat->residualVol = residualVol;
    return XN_OK;
}

// ── 提取"前一刀未到"的角区（两段式）────────────────────────────────────────
//
// **真实实现（W-5，0.7.0 第 5 波）**：本入口此前是**诚实桩**（`XN_NOT_IMPLEMENTED`）。
// **两条桩原因复核**：
//   ① "角区列尚无生产者"（分类路径依赖 XK 的扫掠体求交）⇒ **本波改判**：角区列的
//      **分类只依赖列高度场**（`F` 场台阶估计器，与 `XnStockQuery_Reach` **同源**、
//      **零 XK 依赖**）⇒ **可算**；
//   ② "记录级聚合不可得"（`center` / `normal` / `area` 是**跨列聚合**）⇒ **本波
//      解决**：角区 ＝ **4 连通的角区列集合** ⇒ 面积 ＝ 覆盖列数 × `cellXY²`、
//      中心 ＝ 覆盖列的**质心**、`maxThk` ＝ 区内最大帽厚、`minPocketR` ＝ 区内
//      最小口袋半径（**T 场**量）⇒ **真实聚合**，**不是**单列值冒充。
//
// **判据与口径**：见上方"角区提取"小节（三者同时成立；P6 取 **F 场台阶估计器**、
// **充分条件方向**、含**保守带** ⇒ **宁可漏清不可过切**）。
//
// **失败契约**：除 `XN_OVERFLOW`（写出需求数）外，一切失败**不写** `*n` 与 `buf`
// （空指针 / `cap < 0` / `buf == NULL && cap > 0` / `structSize` 不符 / 浮点入参
// 非有限 / **负 `prevToolR`** / 窗口倒置 / **面限定** / 模型不是本实现创建的）。
//
// **⚠️ 面限定（`query->face >= 0`）不可答**：本实现的残料模型**没有"面 → 列"的
// 几何映射**（`XnStockModel_MarkMachinedFace` 只登记面标记、**不点亮**它覆盖的
// 列；见文件头说明 ⑤ / ⑯）⇒ 按面过滤**给不出** ⇒ **不谎称已按面过滤**
// ⇒ 返 `XN_BAD_PARAM`（**不静默忽略**该限定；见文件头说明 ⑯）。
XnStatus XnStockQuery_Corner(const XnStockModel* model,
                              const XnStockCornerQuery* query, XnStockCorner* buf,
                              int32_t cap, int32_t* n)
{
    if (model == nullptr || query == nullptr || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    if (query->structSize != static_cast<int32_t>(sizeof(XnStockCornerQuery))) {
        return XN_BAD_PARAM;                    // 版本化打头：尺寸须精确匹配
    }
    if (!cornerQueryFinite(query)) {
        // 窗口/半径字段非有限（**第三类浮点入参**，D-94）：`NaN` 让窗口判据
        // `tMin <= capThk <= tMax` **恒为 false** ⇒ 落在窗口内的角区残料被
        // **静默漏判** ⇒ 漏料 ⇒ 过切。**不自动修正**（不夹 0、不换缺省）。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*n` 与 `buf` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (query->tMin > query->tMax) {
        return XN_BAD_PARAM;                    // 窗口倒置（公共头明写）
    }
    if (query->prevToolR < 0.0) {
        // **负"前刀半径" ＝ 越契约**（与 `XnStockQuery_Reach` 的 `toolR < 0`
        // **同款**，rev12 / W283）：负半径让"半径条件"失去意义 ⇒ **只报错、
        // 绝不修正**（不夹 0、不换缺省）；置于**任何落笔之前**。
        return XN_BAD_PARAM;
    }
    if (query->face >= 0) {
        // **面限定不可答**（模型无"面 → 列"映射）⇒ **不谎称已按面过滤**。
        return XN_BAD_PARAM;
    }
    if (!modelBoxMinFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94）：本入口真读
        // `bbMin.x`/`bbMin.y`（列下标换算）与 `bbMin.z`（判"还有没有料"）
        // ⇒ 非有限 ⇒ 派生几何恒为 `NaN` ⇒ 静默错判 ⇒ **只报错、绝不修正**。
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;                         // 不是本实现创建的模型
    }
    const int64_t nCell = static_cast<int64_t>(internal->nx) *
                          static_cast<int64_t>(internal->ny);
    if (nCell > static_cast<int64_t>(kMaxLayerCells)) {
        // 单元标志暂存区容不下该模型的列数 ⇒ **如实报内存不足**（不静默降级、
        // 不截断判定 ⇒ 宁可漏清不可过切）。
        return XN_OOM;
    }
    const XnStatus stClass = classifyCornerColumns(internal, query);
    if (stClass != XN_OK) {
        return stClass;
    }
    // ── 两段式：先数（需求数）⇒ 再填 ──
    const int32_t need = aggregateCorners(internal, nullptr, 0);
    if (need < 0) {
        return XN_OOM;                          // 跨度栈容量不足（实现容量限制）
    }
    if (need > cap) {
        *n = need;                               // `XN_OVERFLOW` 必须写出需求数
        return XN_OVERFLOW;                      // `buf` 内容**不得依赖**（未写）
    }
    const int32_t wrote = aggregateCorners(internal, buf, cap);
    if (wrote < 0) {
        return XN_OOM;                          // 同上（两次口径相同 ⇒ 理论不可达）
    }
    *n = wrote;
    return XN_OK;
}

// ── 角区可达性判定（按刀具半径重算）────────────────────────────────────────
//
// **【rev11 / W272：由诚实桩改为真实实现】**——桩的原因是"须『特征 → 列』的
// 几何映射（XK 侧）"；**复核后该前提不成立**：不可达报告的每条特征都带**位置
// 代表点 `at`**（`XN/GeomPrep/GeomSet.h:88`，零件系 mm），而"点 → 列"是**列
// 高度场内部**的换算（`locateColumn`，O(1)，**纯 XN 侧**、**不依赖 XK**）⇒
// 映射**可得** ⇒ 本入口**真实现**。
//
// **语义（逐条对齐公共头 `XN/Setup/StockQuery.h:545-579` 的 @note）**：
//   ① **不可达必须按本刀重算**（`:569-572`）——本入口以 `toolR` **逐条重算**，
//      **不采信**原报告里的既有可达性结论；`XnUnreach` 在本入口**只提供位置
//      代表点 `at`**（"特征 → 列"）。
//   ② **`reachable` 只回答"进不进得去"，不回答"该不该切"**（`:573-574`）⇒
//      **已加工面标记（`XnStockQuery_FaceMachined`）不掺进本判据**。
//   ③ **残料帽厚度窗口**（`:230-232`）：`tMin` = 窗口下界、`tMax` = 窗口上界，
//      两者"<= 0 = 不限"；**只有帽厚落在窗口内的列参与可达性判定**。
//
// **判据（充分条件方向 ⇒ 宁可漏清不可过切）**：记 `r_est` = **自特征点在格内的
// 实际位置起算**的**保守自由半径下界**（口径见公共头 `:514-529` 的 P6 登记与
// `fFieldStepRadiusAt` 的 @note）、`r_ub = r_est + cellXY` = 其保守上界（带宽 =
// 1 格）：
//   - `r_est >= toolR` ⇒ 刀具**确定**进得去 ⇒ `reachable = 1`（充分条件）；
//   - `r_ub  < toolR` ⇒ 刀具**确定**进不去 ⇒ `reachable = 0`；
//   - **保守带内**（`r_est < toolR <= r_ub`）⇒ 两个方向的充分条件**都不成立**
//     ⇒ `reachable = 0`（不产生清根刀路 ⇒ **宁可漏清不可过切**）。
// ⇒ 三条合起来就是 **`reachable = (r_est >= toolR)`**（带内自然落在 0 侧 ⇒
// **保守带被体现**）。
//
// **为什么 `r_est` 走 F 场而不是 T 场**：公共头 `:530-536` 明写「`minPocketR`
// **不可**直接用于 P6 判据」（它走 **T 场** ⇒ **帽会把自己的角藏起来** ⇒ 帽列
// 找不到更高邻居 ⇒ 半径估计被抬到射线步进上限）⇒ P6 必须另用 **F 场台阶
// 估计器**（任一 `F` 变化即算台阶）⇒ 本入口的 `r_est` = `fFieldStepRadiusAt`。
// ⇒ **出参 `minPocketR` 仍报 T 场的量**（与 `XnStockQuery_Probe` 同口径，**语义
// 一字未动**）⇒ **两者不是同一个数，不许混用**。
//
// **【两段式失败契约】**——除 `XN_OVERFLOW` 外的一切失败**不写** `*n` 与 `buf`：
// 空指针 / `cap < 0` / `buf == NULL && cap > 0` / 浮点入参非有限 / **负 `toolR`**
// / 窗口倒置 ⇒ `XN_BAD_PARAM`；`cap` 不足 ⇒ `XN_OVERFLOW` 且 `*n` 写出**需求
// 条数**。**空输入（`unreach == NULL` 或 `nUnreach == 0`）⇒ `XN_OK` + `*n == 0`**
// （公共头 `:545-551` 承诺的"无结果即空结果"**在本入口兑现**）。
//
// @note **形参名刻意不叫 `query`**：本文件里 `query` 已被 `XnStockQuery_Corner`
//       的 `XnStockCornerQuery* query` 占用；死选项门禁按"**变量名 → 类型**"归属
//       字段读点（同名变量取**首次声明**的类型）⇒ 沿用 `query` 会把本入口对
//       `XnStockReachQuery` 字段的读**误归**给 `XnStockCornerQuery` ⇒ 换成
//       `reachQuery` 即可让归属**如实**（本入口**真读**了全部五个字段）。
XnStatus XnStockQuery_Reach(const XnStockModel* model,
                             const XnStockReachQuery* reachQuery, XnStockReach* buf,
                             int32_t cap, int32_t* n)
{
    if (model == nullptr || reachQuery == nullptr || n == nullptr || cap < 0) {
        return XN_BAD_PARAM;
    }
    if (buf == nullptr && cap > 0) {
        return XN_BAD_PARAM;
    }
    if (reachQuery->structSize != static_cast<int32_t>(sizeof(XnStockReachQuery))) {
        return XN_BAD_PARAM;                    // 版本化打头：尺寸须精确匹配
    }
    if (!reachQueryFinite(reachQuery)) {
        // 刀具半径/窗口字段非有限（**第三类浮点入参**，D-94）：`NaN` 让"按本刀
        // 重算可达性"**静默失真** ⇒ **清根资格判定错误**。
        // 校验置于**任何落笔之前** ⇒ 失败时 `*n` 与 `buf` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    if (reachQuery->nUnreach < 0) {
        // 公共头 `:226` 明写"`unreach` 数组长度（>= 0）"⇒ 负长度是**越契约**。
        return XN_BAD_PARAM;
    }
    if (reachQuery->toolR < 0.0) {
        // **负刀具半径 = 越契约**（rev12 / W283 **加严**项，**非回归契约**）：
        // 负半径让判据 `r_est ≥ toolR` **恒真** ⇒ **恒判可达** ⇒ 把**物理塞不进
        // 的刀**判成进得去 ⇒ **过切方向**（本仓铁律：漏报 = 过切侧，D-98）。
        // **只报错、绝不修正**（不夹 0、不换缺省）；置于**任何落笔之前** ⇒ 失败时
        // `*n` 与 `buf` **逐字节未改写**。
        return XN_BAD_PARAM;
    }
    if (reachQuery->tMin > 0.0 && reachQuery->tMax > 0.0 &&
        reachQuery->tMin > reachQuery->tMax) {
        // **窗口倒置**：与 `XnStockQuery_Corner` 的口径**同款**（公共头 `:486`
        // "或 `tMin` > `tMax`"）⇒ `XN_BAD_PARAM`，出参逐字节未改写。
        // ⚠️ 判据只对**两个有效界都激活**的情形生效——公共头 `:231-232` 明写两个
        // 界"<= 0 = 不限"⇒ `tMax <= 0` 时**上界不限**（窗口 = `[tMin, ∞)`），
        // 此时 `tMin > tMax` **不是**倒置而是**合法输入**（否则"只要下界"的
        // 调用方无法表达自己的意图 ⇒ 与公共头自相矛盾）。
        return XN_BAD_PARAM;
    }
    if (!modelBoxMinFinite(model)) {
        // 残料模型的包围盒下界角非有限（**第三类浮点入参**，D-94 / 说明 ⑩）：
        // 本入口真读到 `bbMin.x`/`bbMin.y`（列下标换算）与 `bbMin.z`（判"还有
        // 没有料"）⇒ 非有限 ⇒ 派生几何恒为 `NaN` ⇒ 静默答"模型之外 ⇒ 不可达"
        // ⇒ 校验置于**任何落笔之前** ⇒ 失败时 `*n` 与 `buf` 逐字节未改写。
        return XN_BAD_PARAM;
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;                         // 不是本实现创建的模型
    }
    if (reachQuery->unreach == nullptr || reachQuery->nUnreach == 0) {
        // **无不可达项 = 正常结果**（公共头 `:545-551` 承诺的"无结果即空结果"）
        // ⇒ `XN_OK` + `*n == 0`，**不是**"永远失败"。
        *n = 0;
        return XN_OK;
    }
    const int32_t need = reachQuery->nUnreach;    // 需求条数 = 输入条数
    if (cap < need) {
        *n = need;                               // `XN_OVERFLOW` 必须写出需求数
        return XN_OVERFLOW;                      // `buf` 内容**不得依赖**（未写）
    }
    for (int32_t k = 0; k < need; ++k) {
        const XnUnreach& feat = reachQuery->unreach[k];
        XnStockReach rec;
        rec.index = k;                           // 原样回填输入下标
        rec.reachable = 0;
        rec.hasResidual = 0;
        rec.pad0 = 0;
        rec.maxThk = 0.0;
        rec.minPocketR = 0.0;
        int32_t i = 0;
        int32_t j = 0;
        // 特征代表点 → 列（O(1)）。点落在毛坯包围盒外（或坐标非有限）⇒
        // `locateColumn` 返 false ⇒ **该条判不可达**（保守）且**不读越界**。
        if (locateColumn(internal, feat.at.x, feat.at.y, &i, &j)) {
            const XnStockColumn* col = columnAt(internal, i, j);
            const double capThk = col->topZ - col->floorZ;   // 残料帽厚（T − F）
            // "还有没有料"＝**列顶高于毛坯底面**（与 `Probe`/`Region` 同口径）
            rec.hasResidual = (col->topZ > model->bbMin.z) ? 1 : 0;
            rec.maxThk = capThk;
            rec.minPocketR = freeRadiusLowerBound(internal, i, j);   // **T 场**
            // **窗口**：只有帽厚落在 `[tMin, tMax]` 内的列**参与**可达性判定
            // （窗口外的列 ⇒ 不参与 ⇒ `reachable` 保持 0；`hasResidual` 与
            // `maxThk` 仍按**实际值**回填）。
            if (capThkInWindow(capThk, reachQuery->tMin, reachQuery->tMax)) {
                // **自特征点起算**（rev12 / W283）：特征点在**所在列内**的偏移
                // （亚格位置）**参与**半径估计 ⇒ 特征点越靠近台阶 ⇒ 估计值越小
                // ⇒ **保守方向**（旧实现恒按**列心**量 ⇒ 位置被丢弃）。
                const double uX = cellOffset(internal->head.bbMin.x, i,
                                             internal->cellXY, feat.at.x);
                const double uY = cellOffset(internal->head.bbMin.y, j,
                                             internal->cellXY, feat.at.y);
                const double rEst = fFieldStepRadiusAt(internal, i, j, uX, uY);
                //                                            ↑ **F 场**
                // **充分条件方向**：`r_est >= toolR` 才判可达 ⇒ 保守带内
                // （`r_est < toolR <= r_est + cellXY`）自然落在不可达侧。
                if (rEst >= reachQuery->toolR) {
                    rec.reachable = 1;
                }
            }
        }
        buf[k] = rec;
    }
    *n = need;
    return XN_OK;
}

// ── 查残料壁面到某点的距离（沿给定方向）────────────────────────────────────
//
// **实现（rev8 / W141）：派生壁射线求交**——壁是**从列高度场的相邻列台阶导出**的
// **轴对齐阶梯壁**（见上方"派生壁"定义）⇒ **零新增存储**、**不依赖 XK**。
//
// **返回值语义**：从 `p` 沿 `dir` 出发，射线遇到的**第一个派生壁**的距离（mm）。
//   ① 射线**起点本身**落在壁面上 ⇒ 距离为 **0**（起点即命中，`t = 0`）；
//   ② 射线上**没有任何壁面** ⇒ **0**（公共头契约明写"方向上无壁面时为 0"）；
//   ③ 射线从壁面的**上方或下方掠过**（交点高度不在壁面高度区间内）⇒ 该壁**不
//      构成命中**（擦过不算撞上）。
//
// **⚠ 精度（必须写进契约）**：派生壁是**阶梯壁** ⇒ 距离与位置的误差 **O(cellXY)**
// （`cellXY` = 0.25mm）⇒ **不是**精确曲面距离 ⇒ **不得**用它分辨小于 `cellXY`
// 的特征。
//
// **⚠ 零消费者（2026-10-21，W141 登记）**：本入口在仓内**无生产调用方**
// （清根族本身仍是几何桩）⇒ **本波的实现是"为未来铺路"**，**不是"功能已交付"**。
XnStatus XnStockQuery_WallDist(const XnStockModel* model, const XnVec3* p,
                                const XnVec3* dir, double* out)
{
    if (model == nullptr || p == nullptr || dir == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!vec3Finite(p) || !vec3Finite(dir)) {
        return XN_BAD_PARAM;                      // 非有限分量：单位性判据会静默失效
    }
    const double len = dir->x * dir->x + dir->y * dir->y + dir->z * dir->z;
    if (std::fabs(len - 1.0) > kFrameTol) {
        return XN_BAD_PARAM;                      // 方向必须为单位向量
    }
    // ↓ 本入口要读**内部数据**（列高度场）⇒ 必须先确认"这是本实现创建的模型"
    // （首成员 + 魔数），否则会把调用方自造的摘要当模型解读。
    // ⚠ 置于**既有守卫之后** ⇒ "坏值先拒"的校验次序**一字未动**（D-102 ①）：
    // 空指针 → 非有限分量 → 方向非单位向量，**依次**判。
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;                           // 不是本实现创建的模型
    }
    if (!modelBoxMinXYFinite(model)) {
        // `bbMin` 是**公共头里的可写字段** ⇒ 调用方**能**在模型建出后把它改成
        // `NaN`/`±Inf`；本入口用它的 X/Y 做**网格线坐标**换算 ⇒ 非有限 ⇒ 派生壁
        // 几何恒为 `NaN` ⇒ 壁距恒为 `NaN`（**静默错数** ⇒ 下游按"无壁"处理 ⇒
        // 过切）。**只报错、绝不修正**（不夹值、不换缺省）；置于**任何落笔之前**
        // ⇒ 失败时 `*out` **逐字节未改写**（与 `Probe`/`TopZ`/`Thickness` 同一
        // 纪律，见文件头说明 ⑩ / D-94）。
        return XN_BAD_PARAM;
    }

    // ── 沿射线逐网格线求交（轴对齐 ⇒ 射线与每张壁面的交点可解析求出）──
    const double cell = internal->cellXY;
    const double x0 = internal->head.bbMin.x;
    const double y0 = internal->head.bbMin.y;
    const int32_t nx = internal->nx;
    const int32_t ny = internal->ny;
    double best = -1.0;                          // 最近命中距离（< 0 = 未命中）

    if (dir->x != 0.0) {
        for (int32_t k = 1; k < nx; ++k) {        // k = 0 / k = nx 是毛坯外边界
            const double t = (gridLineX(internal, k) - p->x) / dir->x;
            if (t < 0.0) { continue; }            // 该网格线在射线身后
            const double yw = p->y + t * dir->y;
            const double zw = p->z + t * dir->z;
            const int32_t j = bandIndex(y0, cell, ny, yw);
            if (j < 0) { continue; }              // 交点不在模型带内
            const double a = columnTop(internal, k - 1, j);
            const double b = columnTop(internal, k, j);
            if (a == b) { continue; }             // 两列等高 ⇒ 该处无台阶 ⇒ 无壁
            const double zLo = (a < b) ? a : b;
            const double zHi = (a < b) ? b : a;
            if (zw < zLo || zw > zHi) { continue; }   // 从壁面上/下方掠过
            if (best < 0.0 || t < best) { best = t; }
        }
    }
    if (dir->y != 0.0) {
        for (int32_t k = 1; k < ny; ++k) {
            const double t = (gridLineY(internal, k) - p->y) / dir->y;
            if (t < 0.0) { continue; }
            const double xw = p->x + t * dir->x;
            const double zw = p->z + t * dir->z;
            const int32_t i = bandIndex(x0, cell, nx, xw);
            if (i < 0) { continue; }
            const double a = columnTop(internal, i, k - 1);
            const double b = columnTop(internal, i, k);
            if (a == b) { continue; }
            const double zLo = (a < b) ? a : b;
            const double zHi = (a < b) ? b : a;
            if (zw < zLo || zw > zHi) { continue; }
            if (best < 0.0 || t < best) { best = t; }
        }
    }
    *out = (best < 0.0) ? 0.0 : best;            // 方向上无壁面 ⇒ 0（契约明写）
    return XN_OK;
}

// ── 取残料的壁面曲线集合（借用视图）─────────────────────────────────────────
//
// **实现（rev8 / W141）：派生壁**——壁是**从列高度场的相邻列台阶导出**的
// **轴对齐阶梯壁**（见上方"派生壁"定义）⇒ **零新增存储**、**不依赖 XK**、
// **零维护**（每次调用现算 ⇒ 模型更新路径一个字节不动）。
//
// **每条折线 = 一张派生壁面的边界**（4 个角点：下沿两点 + 上沿两点）。
// **契约缺口（W140 已查实）**：`XnStockBoundary` 的 `pt` 是 `XnVec3` ⇒ 竖直
// **面片**无法直接表达 ⇒ 本实现以**壁面的边界折线**近似承载；"壁 + 棱边 +
// per-polyline 标签"**装不进**既有 `XnStockBoundary` ⇒ **棱边**与**per-polyline
// 标签**本波**不做**（如实登记，不擅自扩结构体）。
//
// **⚠ 精度（必须写进契约）**：阶梯壁 ⇒ 位置/距离精度 **O(cellXY)**（0.25mm）⇒
// **不是**精确曲面 ⇒ **不得**用它分辨小于 `cellXY` 的特征。
//
// **⚠ 零消费者（2026-10-21，W141 登记）**：本入口在仓内**无生产调用方**
// （清根族本身仍是几何桩）⇒ **本波的实现是"为未来铺路"**，**不是"功能已交付"**。
//
// **契约缺口**：`XN/Setup/StockQuery.h:420` 要求"`out->structSize` 须为
// `sizeof(XnStockBoundary)`"，但 `XnStockBoundary`（同头 183-190 行）**并无
// `structSize` 字段** ⇒ 该校验**无法实现**（照文档写会编译不过）。
// 处置——不校验（结构体没有版本字段可校验），并在此登记待裁。
XnStatus XnStockQuery_Boundary(const XnStockModel* model, XnStockBoundary* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    // 本入口要读**内部数据**（列高度场）⇒ 必须先确认"这是本实现创建的模型"
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;                           // 不是本实现创建的模型
    }
    if (!modelBoxMinXYFinite(model)) {
        // 同 `XnStockQuery_WallDist`：`bbMin` 是**公共头里的可写字段** ⇒ 非有限 ⇒
        // 网格线坐标恒为 `NaN` ⇒ 派生壁点恒为 `NaN`（**静默错数**）⇒ **只报错、
        // 绝不修正**；置于**任何落笔之前** ⇒ 失败时 `*out` **逐字节未改写**。
        return XN_BAD_PARAM;
    }
    // ── 两段式：先数（需求数）⇒ 再填 ──
    const int32_t nWall = enumerateDerivedWalls(internal, nullptr, nullptr);
    if (nWall > kMaxWallContour) {
        out->nContour = nWall;                   // 需求数（XN_OVERFLOW 必须写出需求数）
        out->nPt = nWall * kWallPtPerContour;
        return XN_OVERFLOW;                      // 固定容量暂存区已满（不静默丢弃）
    }
    const int32_t nFilled = enumerateDerivedWalls(internal, s_wallPt, s_wallStart);
    // 两次枚举之间模型**未被改写**（本入口是只读查询、同一线程内无并发写）
    // ⇒ `nFilled == nWall`（不变量；不一致即说明实现有缺陷，故此处如实取值）
    out->nContour = nFilled;
    out->nPt = nFilled * kWallPtPerContour;
    out->pt = s_wallPt;                          // 借用视图（**线程局部暂存区**）
    out->start = s_wallStart;
    s_wallStart[nFilled] = out->nPt;             // 末尾哨兵（便利；契约未要求）
    return XN_OK;
}

// ── 取某一层的待加工轮廓（借用视图）─────────────────────────────────────────
//
// **真实实现（W-5，0.7.0 第 5 波）**：本入口此前是**诚实桩**（`XN_NOT_IMPLEMENTED`，
// 理由"分层体素 + RLE 的内部结构尚未冻结"）。**本波改判**：残料模型虽是**Z 向
// 连续**的高度场（内部结构未冻结这一点**不变**），但"某层的待加工轮廓"**可以
// 从高度场现算** ⇒ 桩的理由**不成立** ⇒ 改为真实实现。
//
// **交付的是哪一半**：ADR-3 的残料模型 ＝ **分层高度场 + 边界曲线**双表示。
// 本入口交付**分层体素那半边**（"某层的占据位图 ⇒ 其边界环"）；`XnStockQuery_Boundary`
// 交付**边界曲线那半边**（相邻列台阶导出的竖直壁）⇒ 两者口径**互补、不重叠**。
//
// **层网格是查询侧派生的**：本实现没有"层"这个存储概念（`Info` 的 `nLayer` /
// `layerDZ` 恒为 0 ⇒"模型自身无分层量化"）⇒ 层号 → Z 带由本入口现算：
// `dz = kLayerDZ`（与 XY 同分辨率）、层带 `[bbMin.z + k·dz, bbMin.z + (k+1)·dz)`、
// 层数 `nLayer = ceil(h / dz)` ⇒ **层号越界**（`layer < 0` 或 `layer >= nLayer`）
// ⇒ `XN_BAD_PARAM`（见文件头说明 ⑮：公共头把取值域指向 `Info.nLayer`，须同步）。
//
// **轮廓 = 该层占据位图的边界环（环集）**：每个环是一条**闭合**折线（首尾同点），
// 环上的点都在**层带下沿** `zLo` 上（XY 为网格线坐标 ⇒ 精度 **O(cellXY)**）。
//   · **占据判据**：列的**残料帽**区间 **[F, T]** ⇒ 与 `Probe` 的 `capThk` 同口径；
//   · **外环逆时针、内环顺时针**（"占据侧在左"的统一遍历约定）。
//
// **失败契约**：除 `XN_OVERFLOW`（写出需求数）外，一切失败**不写** `out`
// （空指针 / 层号越界 / 模型不是本实现创建的 / 包围盒非有限）。
//
// **借用视图**：点数组与起点数组指向**实现私有的暂存区**（**线程局部**）⇒ 视图
// **在下一次 P4 / P5 调用前有效**、每次调用**整体刷新** ⇒ 调用方**不得**释放
// 或改写（需跨调用持有请深拷贝）。
XnStatus XnStockQuery_LayerContour(const XnStockModel* model, int32_t layer,
                                    XnStockBoundary* out)
{
    if (model == nullptr || out == nullptr) {
        return XN_BAD_PARAM;
    }
    if (layer < 0) {
        return XN_BAD_PARAM;                      // 层号越界（负）
    }
    const XnStockModelInternal* internal = nullptr;
    const XnStatus stModel = checkModel(model, &internal);
    if (stModel != XN_OK) {
        return stModel;                           // 不是本实现创建的模型
    }
    if (!modelBoxMinFinite(model) || !modelBoxMaxFinite(model)) {
        // 包围盒是**公共头里的可写字段** ⇒ 非有限 ⇒ 层带坐标恒为 `NaN`
        // ⇒ 轮廓点恒为 `NaN`（**静默错数**）⇒ **只报错、绝不修正**；置于**任何
        // 落笔之前** ⇒ 失败时 `out` **逐字节未改写**。
        return XN_BAD_PARAM;
    }
    const int64_t nCell = static_cast<int64_t>(internal->nx) *
                          static_cast<int64_t>(internal->ny);
    if (nCell > static_cast<int64_t>(kMaxLayerCells)) {
        // 单元标志暂存区容不下该模型的列数 ⇒ **如实报内存不足**（不静默降级）。
        return XN_OOM;
    }
    // ── 层网格（查询侧派生）─────────────────────────────────────────────
    const double dz = kLayerDZ;
    const double height = model->bbMax.z - model->bbMin.z;
    const int64_t nLayer = static_cast<int64_t>(std::ceil(height / dz));
    if (static_cast<int64_t>(layer) >= nLayer) {
        return XN_BAD_PARAM;                      // 层号越界（超出层数）
    }
    const double zLo = model->bbMin.z + static_cast<double>(layer) * dz;
    const double zHi = (zLo + dz < model->bbMax.z) ? (zLo + dz) : model->bbMax.z;
    // ── 两段式：先数（需求数）⇒ 再填 ──
    int32_t nPtNeed = 0;
    const int32_t nRing = enumerateLayerRings(internal, zLo, zHi, nullptr, nullptr,
                                               &nPtNeed);
    if (nRing < 0) {
        return XN_OVERFLOW;                      // 内部一致性哨兵（理论不可达）
    }
    if (nRing > kMaxLayerContour || nPtNeed > kMaxLayerPt) {
        out->nContour = nRing;                   // 需求数（`XN_OVERFLOW` 必须写出）
        out->nPt = nPtNeed;
        return XN_OVERFLOW;                      // 固定容量暂存区已满（不静默丢弃）
    }
    int32_t nPtFilled = 0;
    const int32_t nFilled = enumerateLayerRings(internal, zLo, zHi, s_layerPt,
                                                 s_layerStart, &nPtFilled);
    // 两次枚举之间模型**未被改写**（只读查询、同线程内无并发写）
    // ⇒ `nFilled == nRing`（不变量；不一致即说明实现有缺陷，故此处如实取值）
    out->nContour = nFilled;
    out->nPt = nPtFilled;
    out->pt = s_layerPt;                          // 借用视图（**线程局部暂存区**）
    out->start = s_layerStart;
    s_layerStart[nFilled] = nPtFilled;             // 末尾哨兵（便利；契约未要求）
    return XN_OK;
}

// ── 声明残料模型的来源（写入面）────────────────────────────────────────────
//
// **纪律的实现**：预测来源的模型**不得**被贴上权威标签；权威来源的模型
// **不得**退回预测（标签必须与内容同生共死）；同一来源的重复声明幂等。
// **"来源未指定"（NONE）可以声明成任何合法来源**——这是"重建后做权威更新"
// 能走通的前提（文件头缺口 ②）。
XnStatus XnStockModel_SetSource(XnStockModel* model, XnStockSource src)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    const int32_t srcRaw = sEnumRaw(src);           // **按位取值**（不读枚举值）
    if (srcRaw == XN_STOCKSRC_NONE) {
        return XN_BAD_PARAM;                      // 哨兵值非法
    }
    if (sourceOf(model) == srcRaw) {
        return XN_OK;                             // 幂等
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED && sourceIsAuthoritative(srcRaw)) {
        return XN_BAD_PARAM;                      // 不得把预测残料贴权威标签
    }
    if (sourceIsAuthoritative(sourceOf(model)) && srcRaw == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 反向切换同样被拒绝
    }
    model->source = srcRaw;
    model->predicted = (srcRaw == XN_STOCKSRC_PREDICTED) ? 1 : 0;
    return XN_OK;
}

// ── 标记某面已被切削（写入面）───────────────────────────────────────────────
//
// **预测来源的模型不得写已加工标记**：预测路径本就不携带该信息，给它补上
// 标记等于伪造权威 ⇒ `XN_BAD_PARAM`。
//
// **幂等**：重复标记同一面不改变结果。**面 → 列的聚合未做**（须"面覆盖哪些
// 列"的几何映射），故面级标记不会自动点亮它覆盖的列。
XnStatus XnStockModel_MarkMachinedFace(XnStockModel* model, XnHandle geomSet,
                                        int32_t face)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (face < 0) {
        return XN_BAD_PARAM;                      // 面下标越界
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;                      // 不是本实现创建的模型
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 预测来源不得写已加工标记
    }
    for (int32_t k = 0; k < internal->nFaceMark; ++k) {
        if (internal->faceMark[k].used != 0 &&
            internal->faceMark[k].geomSet == geomSet &&
            internal->faceMark[k].face == face) {
            return XN_OK;                         // 幂等
        }
    }
    if (internal->nFaceMark >= kMaxFaceMarks) {
        return XN_OVERFLOW;                       // 固定容量表已满（需求数=表容量）
    }
    XnFaceMark* slot = &internal->faceMark[internal->nFaceMark];
    slot->geomSet = geomSet;
    slot->face = face;
    slot->used = 1;
    ++internal->nFaceMark;
    return XN_OK;
}

// ── 标记某列已被切削（写入面）───────────────────────────────────────────────
//
// 与面级标记同纪律：**预测来源的模型不得写已加工标记**。
XnStatus XnStockModel_MarkMachinedColumn(XnStockModel* model, double x, double y)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y)) {
        return XN_BAD_PARAM;                      // 非有限坐标：判据会静默失效
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;
    }
    if (sourceOf(model) == XN_STOCKSRC_PREDICTED) {
        return XN_BAD_PARAM;                      // 预测来源不得写已加工标记
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        return XN_BAD_PARAM;                      // 列坐标越界
    }
    columnAt(internal, i, j)->machined = 1;
    return XN_OK;
}

// ── 残料推进：把某列的材料截到指定高度（写入面）─────────────────────────────
//
// **单调**：推进到更高的高度属于**回填**（残料凭空长回去）⇒ 拒绝；
// 推进到低于该列底面的高度同样拒绝。重复推进到同一高度**幂等**。
//
// **推进的语义**（冻结契约）：移除该列 `zFloor` **以上**的材料，并把该列的
// **已加工基准面**抬到 `zFloor`（故 `floorZ = topZ = zFloor`）。`zFloor`
// **以下**的材料**不被移除**、**仍在体量账上** —— 这正是"还有没有料"要按
// **列顶相对毛坯底面**判定的原因（文件头说明 ⑥）。
//
// **【rev9 / W147 · 双底列】下界守卫由 `floorZ` 改为 `baseZ`**：
//   旧——`zFloor < col->floorZ` ⇒ 拒（"低于该列底面"）；新——`zFloor < col->baseZ`
//   ⇒ 拒（"低于该列**自身**切到的最低面"）。语义从"材料底面"变成"该列自身
//   被切到的最低面"。**对今天的数据逐位同**（单底列时期 `B ≡ F` 恒成立 ⇒ 既有
//   断言与既有行为**一条未变**）⇒ **零行为变化**。
//   **为什么必须分开**：角区列（工具没够到、自身从未被切）经 `SetFloor` 抬高了
//   **本地基准面 F**（如 30）而自身底面 **B** 仍是 0 ⇒ 若守卫还用 `F`，则"继续
//   切深到 20"的**合法**推进会被误拒 ⇒ **角区列被永久楔死**（D-93 同族）。
//   ⇒ 守卫守 **B**（材料只减不增的底线），而 **F** 随本次切深同步下移到
//   `zFloor`（切到哪，本地基准面就是哪 ⇒ `F ≤ T` 恒成立 ⇒ `capThk ≥ 0`）。
//   **回滚 ≠ 回填**：回滚是**整列状态的还原**（快照回灌，方向相反）；本入口的
//   "回填禁令"针对的是**推进方向**的调用（把 `zFloor` 抬到已推进到的高度之上
//   ⇒ 让残料凭空长回去）⇒ 两者**不是**一回事（公共头同处已补注记）。
//
// 体积同步维护：`residualVol` 减去本次移除的量，`removedVol` 加上同一量
// （按列序累加，保证同一状态同一结果）。⇒ 体量账的口径恒为
// "**各列材料高度**（列顶 − 毛坯底面）× 单元面积"之和，且
// `residualVol + removedVol` 恒等于初始材料体积（守恒）。
//
// **【D-88 · P0 登记】非有限 `zFloor`（现象 → 依据 → 处置 → 待裁）**：
//   现象——`zFloor` 为 `NaN` 时，`zFloor < col->floorZ` 与 `zFloor > col->topZ`
//         两个判据**恒为 false**（`NaN` 与任何值比较都是 false）⇒ 推进**穿过**
//         了全部校验 ⇒ `col->topZ` / `col->floorZ` 被写成 `NaN`、
//         `residualVol` / `removedVol` 被写成 `NaN` ⇒ **残料模型被永久污染**。
//         污染的**下游后果**（实测）：该列的 `floorZ` 成了 `NaN`，随后任何
//         合法推进的判据仍恒为 false ⇒ 推进"成功"却把列写成 `+Inf` ⇒ 再
//         之后**一切合法推进都被拒**（`zFloor < col->floorZ` 对 `Inf` 恒真）
//         ⇒ **残料不再更新 ⇒ 漏料 ⇒ 过切**。
//   依据——`23 篇` D-88（非有限入参审计）、D-64（NaN 使判据静默失效）；
//         AGENTS.md §3.3「不自动修正」「失败路径不改写调用方出参」。
//   处置——本入口在**任何落笔之前**校验 `x` / `y` / `zFloor` 有限 ⇒ 非有限
//         ⇒ `XN_BAD_PARAM`，**模型与出参一律不动**（不夹 0、不换缺省、
//         不静默忽略）；合法入参的返回值与出参**逐位不变**。
//   待裁——公共头 `XN/Setup/StockQuery.h:754` 的 `@retval` 只列"空指针"，
//         未列非有限入参 ⇒ 公共头已冻结，**本组不改公共头**，由负责人裁决
//         是否追加说明（**不自行解冻**）。
XnStatus XnStockModel_TrimColumn(XnStockModel* model, double x, double y,
                                  double zFloor)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y) || !std::isfinite(zFloor)) {
        return XN_BAD_PARAM;                      // 非有限入参：模型一律不动
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        return XN_BAD_PARAM;                      // 列坐标越界
    }
    XnStockColumn* col = columnAt(internal, i, j);
    if (zFloor < col->baseZ) {
        return XN_BAD_PARAM;                      // 低于该列**自身**切到的最低面（B）
    }
    if (zFloor > col->topZ) {
        return XN_BAD_PARAM;                      // 回填：高于已推进到的高度
    }
    const double removed = (col->topZ - zFloor) * internal->cellXY *
                           internal->cellXY;
    col->topZ = zFloor;
    col->floorZ = zFloor;
    col->baseZ = zFloor;
    model->residualVol -= removed;
    model->removedVol += removed;
    if (model->residualVol < 0.0) {
        model->residualVol = 0.0;                // 浮点累计误差的收口（不制造负料）
    }
    return XN_OK;
}

// ── 抬高某列的本地已加工基准面（写入面；**不切材料**）─────────────────────────
//
// **语义（rev9 / W147）**：把该列的**本地已加工基准面 F**（`floorZ`）抬到 `z`，
// **材料一概不动** ⇒ `T`（残料总顶）、`B`（该列自身切到的最低面）、`machined`
// 标记、`residualVol` / `removedVol` **全部不写**。
//
// **它表达的是"这里已加工到某个面"的实测事实**，**不是**"这里被切掉了多少材料"
// ⇒ ⇒ **回滚 ≠ 回填**：`TrimColumn` 是**回填**语义（材料只减不增）；本入口是
// **抬高基准面**语义（材料量不变）⇒ 两者**不是**一回事。
//
// **它不是"自动修正"**（AGENTS.md §3.3）：① **不增加任何材料**（`T` 不动 ⇒
// 体积账不动）⇒ 不是"补料"；② **不做任何几何判断**（不判"哪列是角区"、不判
// 半径、不判可达性）⇒ 分类责任仍在 L9（与 `TrimColumn` 同一句话："分类由 L9
// 判定，本入口只执行已判定的结果"）；③ 写的是**记录**（本地已加工基准面），
// 不是**运动** ⇒ 不触犯"不自动修正运动"。
//
// **守卫（对称、单调、不造料）**：
//   ① `model == nullptr` / `x`、`y`、`z` 任一**非有限** ⇒ `XN_BAD_PARAM`
//      （沿用 D-93 / D-102 的非有限拒绝；**校验置于任何落笔之前** ⇒ 失败时
//      模型**逐字节未改写**）；
//   ② 列坐标越界（模型外）⇒ `XN_BAD_PARAM`（与 `TrimColumn` 一致）；
//   ③ `z < col->floorZ`（F）⇒ `XN_BAD_PARAM`（**基准面只能升不能降** ⇒ 禁止
//      "把基准面拉低"这一回填方向）；
//   ④ `z > col->topZ`（T）⇒ `XN_BAD_PARAM`（**基准面不得高于该列的材料顶**
//      ⇒ 否则等于凭空造出一段材料 ⇒ 也会让 `capThk = T − F` 变负）；
//   ⑤ `z == col->floorZ` ⇒ `XN_OK` 且**无副作用**（幂等，与 `TrimColumn` 一致）。
//
// **零消费者（2026-10-21，负责人登记）**：本入口在本波**无生产调用方**（其消费
// 路径是机测量回写，下一波接线）⇒ **不是"功能已交付"**。
XnStatus XnStockModel_SetFloor(XnStockModel* model, double x, double y, double z)
{
    if (model == nullptr) {
        return XN_BAD_PARAM;
    }
    if (!pointFinite(x, y) || !std::isfinite(z)) {
        return XN_BAD_PARAM;                      // 非有限入参：模型一律不动
    }
    XnStockModelInternal* internal = internalOf(model);
    if (internal->magic != kModelMagic) {
        return XN_BAD_PARAM;
    }
    int32_t i = 0;
    int32_t j = 0;
    if (!locateColumn(internal, x, y, &i, &j)) {
        return XN_BAD_PARAM;                      // 列坐标越界
    }
    XnStockColumn* col = columnAt(internal, i, j);
    if (z < col->floorZ) {
        return XN_BAD_PARAM;                      // 基准面只能升不能降
    }
    if (z > col->topZ) {
        return XN_BAD_PARAM;                      // 不得高于该列的材料顶（不造料）
    }
    col->floorZ = z;                             // **只写 F**：T / B / machined /
                                                // 体积账一概不动
    return XN_OK;
}
