# XK 对接交接单（XN → XK 仓维护者）

> **性质**：跨仓交接单。**只提请求，不改 XK 仓任何文件**（本单编写期间对 XK 仓只有读取）。
> **依据**：全部结论来自 XK / XN 两仓的源码与仓内文档，**未引用任何外部资料**（AGENTS.md 铁律 9）。
> **扫描时点**：2026-10-22。XK 仓 HEAD `b3712c4`（工作树有 3 处未提交改动：
> `tools/demo/demo_gate.py`、`tools/demo/run_demo.sh`、`tools/verify.py` ——
> **均不在本单引用的文件清单内**（本单只引 `XK/include/**`、`XK/src/**`、`XK/tools/abi.py`、
> `XK/tools/ghostapi.py`、`XK/docs/ABI/**`），故不影响本单任何结论）；
> XN 仓 HEAD `787832e`。
> **证据口径**：每条结论附 `文件:行号`。措辞只分三档：**可复现** / **不可复现** / **成因未定**；
> 凡属**推断**一律显式标注并给出依据。
> **读者**：XK 仓维护者。**本单不含任何 XN 侧排期**（XN 侧时序由 XN 负责人决定）。

---

## 摘要（结论先行）

1. **两条需要 XK 动手的交接项**：
   - **XK-01** —— XK **未提供**「整体型保形共面合并」这一公开能力（设计立场）。
   - **XK-02** —— **声明与实现不一致**：`XkMesh_AskStats` / `XkMesh_AskTetStats` 在公共头有声明、
     无函数体，而 XK 自己的 **11 份 ABI 快照**把二者列为**已导出符号** ⇒ 头与快照互相矛盾。
2. **一条撤销项**：**XK-03**（「XK 球面体读面清单返容量溢出」）经实测**证伪**，与 XK 无关
   ⇒ **不向 XK 提需求**，仅备案以免重复排查。
3. **定性（重要）**：XK-01 是「**XK 未提供该能力（设计立场）**」，XK-02 是「**声明与实现不一致**」。
   **两条都不是「XN 的分支没写完」** —— XN 侧的对应分支按契约如实记 soft 状态，等 XK 的能力到位再接入。
4. **边界**：本单**不要求** XK 改动任何既有算法的语义；只请求
   「**补齐缺失的公开能力** ＋ **修一处声明与实现不一致**」。

---

## ① 一句话背景：XN 被卡在哪两条能力上

XN 的几何准备主入口是 `XnGeomPrep_Build`（`XN/include/XN/GeomPrep/Prep.h:277`），它跑一条七阶段流水线。
本单的两条请求，各自对应其中一个**公开**阶段：

| 阶段 | 公开位置 | 今天的实际状态（证据档） | 后果 |
|---|---|---|---|
| **MERGE**（阶段 3） | `XN_PREP_STAGE_MERGE`，`XN/include/XN/GeomPrep/Prep.h:116`；语义原文「保形合并面（同族分桶 → 精度校验 → 分级提交）」 | **可复现**：恒记 soft 未实现 —— `XN/src/GeomPrep/Prep.cpp:1665` 写 `XN_NOT_IMPLEMENTED`，`:1667` 写 `mergeLevel = 0` | 产出的几何集合**保留源面粒度**（`faceOut == faceIn`，`XN/include/XN/GeomPrep/Prep.h:181`）⇒ 后续按面分组的策略要吃更多面 |
| **CHECK_STOCK**（阶段 0）的体积比 | `XnPrepStockCheck.volRatio`，`XN/include/XN/GeomPrep/Prep.h:168` | **可复现**：XN 只能从离散网格自算（XN 内部实现 `XN/src/GeomPrep/Prep.cpp:510`，**非公共符号**） | 体积比是**网格量**，精度随离散档位走；该字段在头注里本就声明为粗估 |

两条都是 **soft**（**不改**流水线返回码）⇒ `XnGeomPrep_Build` 今天仍返回 `XN_OK`。
**⇒ 卡住的是「工序能出路」的宽度（面粒度、体积比口径），不是能否跑通。**

**与 11 个策略族入口的关系（避免误读，本单特意写明）**：XN 的 11 个策略族入口
（`src/Strategy/families/` 下 11 个实现文件：Contour / HSM / Flowline / Parallel / Pocket / Rest /
MultiAxis / Spiral / Swarf / Trochoid / ZLevel）今天全是**诚实桩**（返回 `XN_NOT_IMPLEMENTED`）。
但它们的**主因**是工程以 `-DXN_WITH_XK=OFF` 构建、XK 几何能力未链接（`AGENTS.md:249-250`），
**不是**本单这两条造成的。本单两条决定的是**接入 XK 之后几何准备层的宽度**，不是家族能否出刀路的开关。

---

## ② 交接项

### XK-01 —— XK 未提供「整体型保形共面合并」公开能力

#### ① 现象与可复现的最小事实

**事实 1（可复现）：XK 有一个**面组级**的共面合并算子，但它的已实现范围只覆盖「平面多面体子集」，
且接口是**调用方给定待并面数组**。**

- 声明：`XkStatus XkModel_MergeFaces(XkBody body, const XkFace* faces, int32_t n, const XkTol* tol, XkBody* out, XkFeatFault* fault);`
  —— `XK/include/XK/Model/Direct.h:143`；实现 `XK/src/Model/Direct.cpp:754`（**有函数体**）。
- 其**已实现范围**自述：「**平面多面体子集**，支持 n >= 2 个共面待并面按『链式吸收』并为一个面」
  —— `XK/include/XK/Model/Direct.h:135-137`。
- 其接口形态：「`faces` 待合并面数组（> 1；须两两相邻且几何相容）」—— `XK/include/XK/Model/Direct.h:124`。
  ⇒ **谁来分组合并，由调用方决定；XK 不提供「找出共面组」这一层。**

**事实 2（可复现）：XK 侧唯一以「共面合并」命名的**选项**是行为开关，非零时才失败。**

| 字段 | 类型 | 声明 | 失败点 | 默认值 |
|---|---|---|---|---|
| `XkSewOpts.mergeCoplanar` | `int` | `XK/include/XK/Repair/Repair.h:151-152` | `XK/src/Repair/Clean/Sew.cpp:258`：`if (lo.mergeCoplanar != 0) return XK_NOT_IMPLEMENTED;` | **0**（`XK/src/Repair/RepairImpl.h:110`） |
| `XkBooleanOpts.mergeCoplanar` | `bool` | `XK/include/XK/Algo/Boolean.h:257` | `XK/src/Algo/Bool/Boolean.cpp:1314`：`if (o->mergeCoplanar) return XK_NOT_IMPLEMENTED;` | **false**（`XK/src/Algo/Bool/Boolean.cpp:1296`） |

⇒ **「该字段恒返未实现」是不准确的**：两个字段都是**非零时才返未实现**，默认路径根本不进那个分支。
⇒ XK 的**既定立场**有案可查：「引擎从不合并共面面」（`XK/src/Algo/Edit.cpp:180-182`）。

**事实 3（可复现）：XN 全仓未调用 `XkModel_MergeFaces`。**
采集口径：XN 仓 `src/**` 全树，去注释与字符串后按 `Xk[A-Z]\w*\(` 匹配调用形态统计 ⇒
`XkModel_MergeFaces` / `XkModel_DeleteEdge` / `XkModel_DeleteFace` 调用数**均为 0**。

**⇒ 定性：XK 未提供「按容差自动分组并整体合并、输出新体」这一整体型公开能力（设计立场）。**
（不是「XN 的分支没写完」：XN 的 MERGE 分支按契约记 soft 状态，位置见
`XN/src/GeomPrep/Prep.cpp:1656-1668`。）

#### ② XN 侧的期望是什么

`XN_PREP_STAGE_MERGE` 的阶段语义是「同族分桶 → 精度校验 → 分级提交」（`XN/include/XN/GeomPrep/Prep.h:116`）——
即**整体型**语义：谁来分桶、谁来校验、提交粒度是几级。
另外，XN 只**消费** XK 的有效容差、不自造容差（`XnPrepTol.tolEff`，`XN/include/XN/GeomPrep/Prep.h:136`
注明「XK 有效容差 tolEff（mm；本层只消费，不自行计算）」；取容差的公开入口是
`double XkTol_Effective(const XkTol* tol);` —— `XK/include/XK/Math/Tol.h:75`）。

#### ③ 对 XK 的具体请求

**请求 1（成本最低，可独立完成）**：把 `XkModel_MergeFaces` 的**已实现范围**写成可判定的边界。
现状是该范围只以一句 `@note` 出现在 `XK/include/XK/Model/Direct.h:135`，
**没有**说明它与「整体型合并」的差距（不分组、只覆盖平面多面体子集、待并面带内孔则
`XK_NOT_IMPLEMENTED` —— `XK/include/XK/Model/Direct.h:132`）。

**请求 2（主请求）**：提供一个**整体型**入口。

- **放在哪个文件**：`XK/include/XK/Repair/Repair.h`（与 `XkRepair_Sew` / `XkRepair_Check` /
  `XkRepair_RunPipeline` 同族），或新建 `XK/include/XK/Repair/Merge.h`。
- **接口长什么样（建议，非强制照抄）**：

  ```c
  XkStatus XkRepair_MergeCoplanar(XkBody src, const XkTol* tol, XkBody* out);
  ```

  - **不需要 `XkDeltaTxn`**：源体不改动、输出新体 —— 与 `XkModel_MergeFaces`（`XK/include/XK/Model/Direct.h:143`）
    同款契约；`XkRepair_Sew` 需要 txn 是因为它**就地改体**。
  - **语义**：遍历体的面 → 按 `XkTol_Effective(tol)` 归并共面组 → 每组调用既有并面原语 →
    输出**新体**；源体**零改动**。
  - 若要回报合并统计，可加一个可空的统计出参（对齐 `XkRepair_Sew` 的 `XkRepairStat* stat` 形态）。

- **错误码怎么用**（沿用 XK 既有约定，`XkStatus` 见 `XK/include/XK/Core/Status.h`）：

  | 情形 | 返回 |
  |---|---|
  | 成功（无可合并面也算成功） | `XK_OK` |
  | 参数非法（`src`/`out` 为空、`tol` 不自洽） | `XK_BAD_PARAM` |
  | 几何不相容（非共面 / 非解析平面 / 过渡拓扑构造不出） | `XK_FEAT_FAULT` + `XkFeatFault`（`XK/include/XK/Core/Status.h:117`），细分用 `XK_FEATFAULT_TANGENT`（`:111`）/ `XK_FEATFAULT_TOPO`（`:112`） |
  | **尚未支持的构型**（如待并面带内孔） | `XK_NOT_IMPLEMENTED`（与 `XkModel_MergeFaces` 的既有口径一致：`XK/include/XK/Model/Direct.h:132`） |
  | 容量越界 | `XK_OVERFLOW` |

  ⚠ **不要用 `XK_NOT_IMPLEMENTED` 表示「整体功能没做」** —— 本单请求的是**补齐能力**，
  不是让调用方拿到一个比现状更含糊的码。

- **本请求不要求 XK 做的事**（避免白做）：
  - **不要求**把 `XkSewOpts.mergeCoplanar` 或 `XkBooleanOpts.mergeCoplanar` 改成「已实现」——
    这两个是**行为开关**且 XK 的既定立场是「引擎从不合并共面面」（`XK/src/Algo/Edit.cpp:180-182`）；
    XN 侧已显式把缝合选项置 0（`XN/src/GeomPrep/Prep.cpp:1590`，注释原文即「XK 不做共面合并（R130 既定立场；非零才报未实现）」）。
  - **不要求**改动布尔 / 缝合 / 修复 / 特征族的任何现有语义或错误码。

#### ④ XN 侧接到后的验收方式

- **公开入口**：`XnGeomPrep_Build`（`XN/include/XN/GeomPrep/Prep.h:277`），出参 `XnPrepReport`（`:173`）。
- **期望判据**（三条，全部落在 `XnPrepReport` 的公开字段上）：

  | 字段 | 位置 | 期望 |
  |---|---|---|
  | `stage[2].status` | `XN/include/XN/GeomPrep/Prep.h:184`（元素类型 `XnPrepStageStat`，`:124-130`） | `XN_OK`（今天为 `XN_NOT_IMPLEMENTED`，`XN/src/GeomPrep/Prep.cpp:1665`） |
  | `mergeLevel` | `XN/include/XN/GeomPrep/Prep.h:182` | `>= 1`（今天恒为 `0`，`XN/src/GeomPrep/Prep.cpp:1667`） |
  | `faceOut` vs `faceIn` | `XN/include/XN/GeomPrep/Prep.h:181` / `:180` | `faceOut < faceIn`（今天相等） |

- **失败路径的回归判据**：XK 侧算子失败时，XN 侧必须**保持今天的 soft 语义**——
  `XnGeomPrep_Build` 仍返回 `XN_OK`，`stage[2].status` 记 `XN_NOT_IMPLEMENTED`，
  `mergeLevel = 0`、`faceOut == faceIn`（与 `XN/src/GeomPrep/Prep.cpp:1662-1667` 一致）。

- **XK 侧建议的验收样本（附一处订正）**：
  1. `XkModel_MakeBox`（`XK/include/XK/Model/Model.h:243`）造 6 面盒体；
  2. 用 `XkBoolean_Imprint`（`XK/include/XK/Algo/Boolean.h:513`，实现 `XK/src/Algo/Bool/Imprint.cpp:566`）
     以一块**与盒体某面共面**的薄板去印记 ⇒ 该面被切成两片**共面**片（面数 6 → 7）；
  3. 对结果体调用新算子 ⇒ 期望面数回到 **6**，`XkBody_Check(out) == XK_OK`
     （`XkStatus XkBody_Check(XkBody b);` —— `XK/include/XK/Topo/Topo.h:241`），且**源体面数不变**（零副作用）；
  4. 确定性：同一输入两次调用 ⇒ 同一面序、同一结果。

  ⚠ **订正（对上一版交接单的验收判据）**：**不要用分面球体当样本。**
  `XkModel_MakeSphere`（`XK/include/XK/Model/Model.h:289`）的 384 个面是**同一个解析球面**上的裁剪片
  （`XK/src/Model/Solid/Solid.cpp:459` 全体共用一个 `sph`，面构造见 `:466-483`），
  两两**不共面** ⇒ 用它验「合并后面数严格减少」**必然失败**。
  同理 `XkSplit_Face`（`XK/include/XK/Algo/Edit/Split.h:103`）标注 `[INTERNAL]` 且算法未落地
  （`:94` 注明返回 `XK_NOT_IMPLEMENTED`）⇒ **不能**用它造样本。

#### ⑤ 这条对 XK 的价值

- XK 已经有一个 [STABLE] 的并面原语（`XkModel_MergeFaces`），但缺「**自动分组**」这一层。
  没有这一层，**每个下游都得自己写共面分组**（那是几何判定，落在不同消费方手里就是不同口径）。
- 补齐后，XK 的局部原语与整体算子可以共用同一条流形复验链路（`XkBody_Check`，`XK/include/XK/Topo/Topo.h:241`），
  避免出现「合并结果未过流形复验」的第二套口径。
- 对 XN 的直接价值：MERGE 阶段从「记 soft、面数不压缩」变成「真合并」，
  下游按面分组的策略族要处理的面数下降。

---

### XK-02 —— `XkMesh_AskStats` / `XkMesh_AskTetStats`：声明与实现不一致，且 ABI 快照声称已导出

#### ① 现象与可复现的最小事实

**事实 1（可复现）：公共头有声明，实现不存在。**

- 声明：`XkStatus XkMesh_AskStats(const XkTriMesh* mesh, XkMeshStats* out);` —— `XK/include/XK/Mesh/Mesh.h:297`
- 声明：`XkStatus XkMesh_AskTetStats(const XkTetMesh* mesh, XkMeshStats* out);` —— `XK/include/XK/Mesh/Mesh.h:307`
- 全 `XK/src/**` 树 grep 这两个名字 ⇒ **0 命中**（本波实测；同头其余 9 条自由函数声明在 `src/` 均有实现）。
- **XK 自己的头已经写明了这件事**：`XK/include/XK/Mesh/Mesh.h:31-33`「至今**仍无函数体**的只有
  XkMesh_AskStats 与 XkMesh_AskTetStats 两个统计查询」；`:35-40`「本头含『尚无实现』的符号……
  调用它们**不会**拿到 XK_NOT_IMPLEMENTED——调用方在**链接期**即失败（undefined reference）」；
  `:42-43` 定性为「组件域**矩阵计划内未建**（随实现批落地），**不是缺陷**」。

**事实 2（可复现）：11 份 ABI 快照把这两个符号列为已导出。**

- `XK/docs/ABI/` 实测 **11** 份（`XK_0.1.0-abi.txt` … `XK_0.11.0-abi.txt`），**每份各 1 行**把二者列入
  `[FUNC]` 段。例：`XK/docs/ABI/XK_0.11.0-abi.txt:1513`（`XkMesh_AskStats`）、`:1516`（`XkMesh_AskTetStats`）；
  `XK_0.9.0-abi.txt:1762` / `:1765`。
- 快照格式：`XK/docs/ABI/XK_0.11.0-abi.txt:1-3` = 「XK ABI SNAPSHOT / version: 0.11.0 /
  **generated by tools/abi.py; do not edit by hand**」；段头 `[FUNC] 1093`（`:936`）。

**事实 3（可复现）：XK 自己的两个门禁都不判红 ⇒ 缺口从门禁的缝隙里漏到了快照里。**

| 门禁 | 规则 | 对这两个符号的结果 |
|---|---|---|
| `XK/tools/abi.py` | 对「全树无定义」的声明**显式跳过**：`XK/tools/abi.py:626-627`（`if name not in defs: continue  # 幽灵 API：不归本规则`）；盒式头 `:41-42` 写明「声明但**全树无定义** ⇒ 跳过，幽灵 API 是 ghostapi 的地盘」 | 不报 |
| `XK/tools/ghostapi.py` | `Mesh` 是**组件层**（`XK/tools/ghostapi.py:297`），组件层用**只许减不许增**的棘轮；该头被钉在 **2** 条（`XK/tools/ghostapi.py:337`：`"include/XK/Mesh/Mesh.h": 2`） | 不判红（低于基线算清偿，高于才红） |

⇒ 棘轮里那 **2** 条经本波独立复核，**恰为** `XkMesh_AskStats` 与 `XkMesh_AskTetStats`（该头共 11 条声明，
9 条在 `src/` 有实现，2 条零命中）。

**⇒ 定性：声明与实现不一致（且 ABI 快照与公共头互相矛盾）。**
**这不是「XN 的分支没写完」** —— XN 侧对这两个符号的调用数**为 0**，且 XN 已在
`XN/src/GeomPrep/Prep.cpp:503-506` 明确登记「XK 侧 `XkMesh_AskStats` 是未实现的幽灵 API……本层**自行**统计」。

#### ② XN 侧的期望是什么

XN 需要一个**权威的网格几何统计**来源。目前 XN 从 `XkTriMesh` 的公开结构（顶点 + 三角索引）自算
（XN 内部实现 `XN/src/GeomPrep/Prep.cpp:510` 的 `XnGpCoarseStats`，**该符号不在 XN 公共头内**，
仅在 `src/GeomPrep/` 内部跨 TU 共享 —— 见 `XN/src/GeomPrep/Prep.cpp:122-124` 的导出清单）。
XN 真正需要的量只有 `XkMeshStats` 这 12 个字段中的 4 个（`area` / `volume` / `nFaces` / `nVerts`，
结构定义见 `XK/include/XK/Mesh/MeshData.h:91-104`），正好对应 XN 自算函数的四个出参
（`XN/src/GeomPrep/Prep.cpp:510`）；XN 今天**不使用**这个结构体本身。
这 4 个量的最终用途是 `XnPrepStockCheck.volRatio`（`XN/include/XN/GeomPrep/Prep.h:168`）。

#### ③ 对 XK 的具体请求

**三选一，必须做一件**（不能维持现状：头说「无函数体、链接期失败」，快照说「已导出」）：

| 方案 | 做什么 | 在哪个文件 | 代价 |
|---|---|---|---|
| **A（推荐，与 XK 既有路线一致）** | **实现**这两个函数 | 实现放在 `XK/src/Mesh/Quality.cpp`（同族范式已在该文件：`XkMesh_AskQuality` `:70` / `XkMesh_AskTetQuality` `:150`）；声明**不改** | 语义口径已由 `XK/include/XK/Mesh/Mesh.h:289-296` 写死（`volume` 仅封闭时有效否则置 0；`genus` 非封闭可定向流形置 −1；与 `XkMesh_AskQuality` 互补） |
| **B** | **删声明** | `XK/include/XK/Mesh/Mesh.h:297` 与 `:307` 两行；连带 11 份快照各少 1 行；`XK/tools/ghostapi.py:337` 的计数由 2 改 0 | 与 XK 自己登记的「矩阵计划内未建，随实现批落地」（`Mesh.h:42-43`）相悖，除非该计划取消 |
| **C** | 让 ABI 快照只收「有定义」的声明 | `XK/tools/abi.py` 的 `[FUNC]` 段提取规则（`:248` 收集、`:262` 汇总） | **推断**：可行但工作量未评估 —— `abi.py` 在同一次运行里已经收集了函数定义（`:514` 盒式头「从**已读入的实现源码文本**里提取文件作用域函数定义」），数据是齐备的；是否引入假红（漏扫实现）需 XK 侧自行评估 |

⚠ **不能只删快照里的行**：快照由 `tools/abi.py` 生成、注明「do not edit by hand」
（`XK/docs/ABI/XK_0.11.0-abi.txt:3`），且 `[FUNC]` 段来自公共头声明（`XK/tools/abi.py:248` / `:262`）
⇒ **要改快照的内容，就必须改声明或改工具**。

**本请求不要求 XK 做的事**：不要求改任何既有算法的语义；不要求把这两个符号补成
「返回 `XK_NOT_IMPLEMENTED` 的桩函数体」—— XK 的头已明确说明桩形态会给出**错误的集成预期**
（`XK/include/XK/Mesh/Mesh.h:37-40`：「把桩的形态套到它们身上会得到错误的集成预期」）。

#### ④ XN 侧接到后的验收方式

- **XK 侧（先决条件）**：
  1. 方案 A：`nm -g --defined-only` 对两个符号各得 **1** 条定义；一个「引用即链接」的最小 TU **链接 rc = 0**
     （今天声明在公共头 ⇒ 编译能过、链接报 `undefined reference`）。
  2. 方案 B：11 份快照的 `[FUNC]` 段不再出现这两个符号，且 `XK/tools/ghostapi.py:337` 的计数改为 0。
  3. 方案 C：重拍快照后，`[FUNC]` 段的每个符号都能在 `src/` 找到定义。
- **XN 侧（公开入口）**：`XnPrep_CheckStock`（`XN/include/XN/GeomPrep/Prep.h:246`）
  ⇒ 期望返回 **`XN_OK`**，且 `XnPrepStockCheck.volRatio`（`Prep.h:168`）由 XK 权威统计给出。
  **回归判据**：`XnPrepStockCheck` 的其余字段不变；`XnPrep_CheckStock` 的返回码不变。
- ⚠ **本条验收尚未实跑**（证据档：不可复现）：XN 当前以 `-DXN_WITH_XK=OFF` 构建，XK 几何能力未链接；
  上述判据是**契约判据**，待 XN 接入构建后验证。

#### ⑤ 这条对 XK 的价值

- **对 XK 自身**：11 份快照是 XK 对下游的**导出面承诺**。快照列了、库里没有 ⇒ 任何按快照选型的调用方
  （CAD / CAM / 仿真宿主）都会在**链接期**失败，且失败信息（`undefined reference`）不指向真正的原因
  （XK 侧从未实现）。
- **一致性收益**：XK 侧已有 `tools/abi.py`（锁「头里写了什么」）与 `tools/ghostapi.py`（锁「声明有没有实现」）
  这一对互补门禁；本条请求只是让**快照**这个对外契约面与这两个门禁的结论**对齐**，不新增门禁、不改判据。

---

## ③ 已撤销的项（写清楚，免得白做）

### XK-03 —— 「XK 球面体读面清单返 `XN_OVERFLOW`」：**撤销，不提需求**

- **曾提出的说法**：XK 的球面体在读取面清单时返回容量溢出。
- **撤销原因（可复现的证伪）**：XN 的面清单读取路径是**两段式**，**cap 恰等于需求数**：
  - 计数段：`XnGpFaceList(body, nullptr, 0, &nFace)` —— `XN/src/GeomPrep/GeomSet.cpp:465`；
  - 取数段：`XnGpFaceList(body, faces, nFace, &nGot)` —— `XN/src/GeomPrep/GeomSet.cpp:512`；
  - 两段都经 `XnGpFaceList`（XN **内部**符号，定义 `XN/src/GeomPrep/Prep.cpp:583`）
    → `XkBody_Collect`（`XN/src/GeomPrep/Prep.cpp:588`），`XK_OVERFLOW` → `XN_OVERFLOW` 映射在 `:592-593`。
  - XK 侧的溢出判据是 `if (out != NULL && k > cap) return XK_OVERFLOW;` —— `XK/src/Topo/Query/Model.cpp:311`
    ⇒ **计数段（`out == NULL`）永不溢出**；只有调用方给的 cap 小于实际面数才溢出。
  - ⇒ **该现象在 XN 侧不成立**，与 XK 无关 ⇒ **撤销，不向 XK 提任何需求**。
- **备案（仅供 XK 侧知悉，不构成请求）**：真正的 XK 侧容量墙在**特征族**的**私有实现常量**
  `XK_FEAT_FCAP = 128` / `XK_FEAT_ECAP = 384`（`XK/src/Feat/FeatImpl.h:154-155`，
  **私有头，非公共契约**），溢出点 `XK/src/Feat/Fillet.cpp:737`。
  XN **不调用**特征族（XN 的 37 个 XK 符号全表里没有 `XkFillet_Edges` / `XkChamfer_Edges` /
  `XkDraft_Faces` / `XkFeat_ReplaceFace`）⇒ 与 XN 无关。是否放宽由 XK 自主决定。

---

## ④ ABI 一致性要求（XK-02 的同步面）

**要同步的东西一共三处**：

| # | 同步对象 | 位置 | 动作 |
|---|---|---|---|
| 1 | **11 份 ABI 快照** | `XK/docs/ABI/XK_0.1.0-abi.txt` … `XK_0.11.0-abi.txt`（实测 11 个 `.txt`），每份 1 行 | 随方案 A 保持不变；随方案 B 各删 1 行；随方案 C 由工具重拍。**不得手改**（快照头注明 do not edit by hand） |
| 2 | **幽灵门禁的组件层棘轮计数** | `XK/tools/ghostapi.py:337`：`"include/XK/Mesh/Mesh.h": 2` | 无论是实现（方案 A）还是删声明（方案 B），该头的幽灵数都归 **0** ⇒ 计数改为 0（棘轮方向「只许减」，下降即清偿） |
| 3 | **公共头的声明** | `XK/include/XK/Mesh/Mesh.h:297` / `:307` | 方案 A 不动；方案 B 删两行。**实现与语义口径已由 `:289-296` 写死** ⇒ 方案 A 的实现必须与之一致，否则会造出「快照没变、语义漂移」的新不一致 |

**XN 侧的 ABI 门禁为什么依赖这条**：

1. **XN 侧是同一对门禁、同一套纪律**：`XN/tools/abi.py`（G5，基线 `docs/ABI/XN_0.5.0-abi.txt`）锁
   「头里写了什么」，`XN/tools/ghostapi.py` 锁「声明了有没有实现」；
   `XN/tools/abi.py:31-32` 明确写「本工具只锁『头里写了什么』，从不看实现长什么样；
   『声明了但无实现』（幽灵 API）归 ghostapi.py。两者方向相反，不可互相替代」。
   AGENTS.md 侧的对应铁律是「**不承诺不存在的符号**：头里声明的必须真有实现（幽灵 API 检查）」（`AGENTS.md:112`）。
2. **XK 侧同名同构的一对目前对这两个符号都不判红**（理由见 XK-02 事实 3）⇒ **缺口从门禁缝隙里漏到了快照里**。
3. **XN 会直接消费 XK 的公共头与静态库**：`-DXN_WITH_XK=ON` 构型下，XN 的链接期失败会以
   `undefined reference` 的形式出现在 **XN 仓**，而根因在 XK 仓 ⇒ 排查成本被推到下游。
   XN 的公共头本身就把 XK 的量当契约面（`XnPrepTol.tolEff`，`XN/include/XN/GeomPrep/Prep.h:136`）。
4. **可复现的下游判据**：任何按 `XK/docs/ABI/XK_*.txt` 选型的调用方，只要调 `XkMesh_AskStats`
   就会在链接期失败 —— 因为**声明在公共头**（能编译过），而**库里没有**。

---

## ⑤ 边界声明

1. 本次**不要求** XK 改动**任何既有算法的语义**。
2. 只请求两件事：
   - **补齐缺失的公开能力** —— 一个「整体型保形共面合并」入口（XK-01）；
   - **修一处声明与实现不一致** —— 两个网格统计查询的头 / 快照 / 实现三方一致性（XK-02）。
3. 明确**不要求** XK 做的事（避免白做）：
   - 不要求把 `XkSewOpts.mergeCoplanar` / `XkBooleanOpts.mergeCoplanar` 改成「已实现」；
   - 不要求改布尔 / 缝合 / 修复 / 特征族的任何现有语义或错误码；
   - 不要求放宽特征族容量（`XK_FEAT_FCAP` / `XK_FEAT_ECAP` 属私有实现常量，与 XN 无关）；
   - 不要求为两个网格统计查询补「返回 `XK_NOT_IMPLEMENTED` 的桩函数体」
     （XK 的头已说明桩形态会给出错误的集成预期：`XK/include/XK/Mesh/Mesh.h:37-40`）。
4. **本单不含 XN 侧的任何日期或排期承诺**；XN 侧的接入时序由 XN 负责人决定。
5. 本单编写期间**未修改 XK 仓任何文件**，对 XK 只有读取。

---

## ⑥ 符号核对清单（本单正文引用的每个符号）

> 采集口径：`XN/build/wave/w220/_verify_symbols_final.py`（在 WSL 内对
> `XK/include/**`、`XK/src/**`、`XN/include/**`、`XN/src/**` 全树逐符号定位，
> 并**断言该符号确实出现在指定的定义文件里**），本波实测。
> **56 个符号全部通过，0 个 MISS / 0 个 MISFILE**：其中 **54 个**必须落在**公共头**
> （`XK/include/**` 或 `XN/include/**`），**2 个**是 XN **内部**符号、已按「内部符号」标注、
> **不作公共能力引用**：`XnGpCoarseStats`、`XnGpFaceList`（XN 内部跨 TU 共享，
> 见 `XN/src/GeomPrep/Prep.cpp:122-124` 的导出清单）。
>
> 另有一次**更宽的普查**（`XN/build/wave/w220/_verify_symbols.py`，50 个候选符号 × 公共头全树）：
> 46 个命中公共头，4 个**不在公共头内** —— 除上述 2 个内部符号外，还有
> `XnPocket_BaseFaceGroup`、`XnZLevel_RefFaceGroup`（XN 内部枚举映射，**本单未引用**）。
>
> 全部 109 处 `文件:行号` 引用另经 `XN/build/wave/w220/_audit_citations.py` 逐条审计
> （文件存在 + 行号在范围内 + 该行内容与正文断言一致）⇒ **0 问题**。

完整清单见随单报告 `build/wave/w220/w220_xk_handoff_notes.md`。要点摘录：

| 符号 | 定义位置 | 符号 | 定义位置 |
|---|---|---|---|
| `XkSewOpts.mergeCoplanar` | `XK/include/XK/Repair/Repair.h:151` | `XkMesh_AskStats` | `XK/include/XK/Mesh/Mesh.h:297` |
| `XkBooleanOpts.mergeCoplanar` | `XK/include/XK/Algo/Boolean.h:257` | `XkMesh_AskTetStats` | `XK/include/XK/Mesh/Mesh.h:307` |
| `XkModel_MergeFaces` | `XK/include/XK/Model/Direct.h:143` | `XkMeshStats` | `XK/include/XK/Mesh/MeshData.h:91` |
| `XkSplit_Face` | `XK/include/XK/Algo/Edit/Split.h:103` | `XkMesh_AskQuality` | `XK/include/XK/Mesh/Mesh.h:274` |
| `XkBoolean_Imprint` | `XK/include/XK/Algo/Boolean.h:513` | `XkMesh_AskTetQuality` | `XK/include/XK/Mesh/Mesh.h:285` |
| `XkModel_MakeBox` | `XK/include/XK/Model/Model.h:243` | `XkBody_Check` | `XK/include/XK/Topo/Topo.h:241` |
| `XkModel_MakeSphere` | `XK/include/XK/Model/Model.h:289` | `XkBody_Collect` | `XK/include/XK/Topo/Topo.h:88` |
| `XkTol_Effective` | `XK/include/XK/Math/Tol.h:75` | `XkRepair_Sew` | `XK/include/XK/Repair/Repair.h:294` |
| `XkFeatFault` | `XK/include/XK/Core/Status.h:117` | `XnGeomPrep_Build` | `XN/include/XN/GeomPrep/Prep.h:277` |
| `XK_CLASS_FACE` | `XK/include/XK/Core/Class.h:57` | `XnPrep_CheckStock` | `XN/include/XN/GeomPrep/Prep.h:246` |
| `XN_PREP_STAGE_MERGE` | `XN/include/XN/GeomPrep/Prep.h:116` | `XnPrepStockCheck` | `XN/include/XN/GeomPrep/Prep.h:160` |
| `XnPrepReport` | `XN/include/XN/GeomPrep/Prep.h:173` | `XnPrepTol` | `XN/include/XN/GeomPrep/Prep.h:133` |

---

## ⑦ 未验证项与推断登记（如实列出）

| # | 项 | 档位 | 说明 |
|---|---|---|---|
| 1 | XN 侧验收判据（XK-01 的 `stage[2].status` / `mergeLevel` / `faceOut`；XK-02 的 `volRatio`）**未实跑** | 不可复现 | XN 当前以 `-DXN_WITH_XK=OFF` 构建；XK 的预构建产物是 MSVC/ucrt64 目标，WSL 不可链接 ⇒ 上述是**契约判据**，待接入构建后验证 |
| 2 | 幽灵 API 的**链接期**取证本波未复跑 | 不可复现 | 本波结论来自源码全树 grep + XK 自身两个门禁的静态配置（`XK/tools/abi.py:626-627`、`XK/tools/ghostapi.py:337`）；链接期证据沿用前一轮记录，本波未重新构建 XK |
| 3 | 方案 C（改 `XK/tools/abi.py` 的 `[FUNC]` 提取规则）的**工作量与副作用** | **推断** | 依据：`abi.py` 在同一次运行里已收集函数定义（`XK/tools/abi.py:514` 盒式头），数据齐备；但是否会因漏扫实现而产生假红，未评估 |
| 4 | 「补整体型合并算子」的**实现工作量** | **推断** | 依据：XK 已有并面原语与流形复验链路（`XkModel_MergeFaces`、`XkBody_Check`），差的主要是「分组 + 逐组编排」；具体工作量需 XK 侧评估 |
| 5 | XK 仓其它头是否还有同类幽灵 | 不可复现 | 本波只核了 `include/XK/Mesh/Mesh.h` 一个头（11 条声明 / 9 条有实现 / 2 条零命中）。**XK 自己的棘轮表显示组件层共有 143 条**（`XK/tools/ghostapi.py:342`），其中其余 141 条是否也进快照，本波未逐条核 |
| 6 | XK 侧既有测试注释里的面数口径 | 不可复现 | XK 测试注释写「面数 386」，而 `XK/src/Model/Solid/Solid.cpp:438`（NL=24、NB=16）的解析计数与前一轮实测均为 **384** ⇒ 注释数字偏大 2。**不影响本单任何判据**，仅供 XK 侧读者对齐时参考，本单**不作为请求** |

---

## ⑧ 取证方法与复现命令（WSL）

```bash
cd /mnt/e/MiniMax/123/XN
# ① 符号核对（含「必须出现在指定定义文件」断言；56 个符号）
python3 build/wave/w220/_verify_symbols_final.py

# ② 候选符号的宽口径普查（50 个候选 × 公共头全树）
python3 build/wave/w220/_verify_symbols.py

# ③ include/XK/Mesh/Mesh.h 的「有声明无实现」集合（应恰为 2 条）
python3 build/wave/w220/_check_mesh_h_ghosts.py

# ④ XN → XK 依赖面（去注释/字符串后按调用形态统计）
python3 build/wave/w220/_xk_surface.py

# ⑤ 本单每处「文件:行号」引用的逐条审计（109 处）
python3 build/wave/w220/_audit_citations.py

# ⑥ 两仓 git 状态与 HEAD
bash    build/wave/w220/_repo_state.sh
```

采集口径补充：③ 的统计口径为「XN 仓 `src/**` 全树，去掉注释与字符串字面量后，
匹配 `Xk[A-Z]\w*\(` 调用形态」⇒ **77 个调用点 / 37 个不同 XK 符号 / 4 个文件**
（`src/GeomPrep/Prep.cpp` 49、`GeomSet.cpp` 13、`Stock.cpp` 9、`Defeature.cpp` 6）。
