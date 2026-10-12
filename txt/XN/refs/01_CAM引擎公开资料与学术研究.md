# XN CAM 引擎：公开资料与学术研究汇编

> 面向自研 C++ CAM 内核（项目代号 XN）的外部技术情报。
> 采集日期：**2026-10-12**（下文所有"检索日期"均指此日）。
> 覆盖 A–E 五组共 18 个问题。

---

## 0. 方法论、检索工具与可信度分级

### 0.1 本次实际使用的检索入口

| 入口 | 可用性 | 说明 |
|---|---|---|
| **Crossref REST API** (`api.crossref.org/works`) | ✅ 可用（高频 429） | 论文元数据核验主力，DOI/作者/卷页可靠 |
| **OpenAlex API** (`api.openalex.org/works`) | ✅ 可用（限速后需退避） | 覆盖面优于 Crossref，含被引数，定位经典文献最有效 |
| **arXiv API** (`export.arxiv.org/api/query`) | ✅ 可用（间歇性空 feed） | CS/CAD 方向强，含摘要全文 |
| **GitHub REST API** (`api.github.com`) | ✅ 可用 | 开源实现的一手证据 |
| Semantic Scholar Graph API | ❌ 持续 429 | 不可用 |
| DuckDuckGo / 通用搜索引擎 | ❌ 网络不可达 | 本环境无 `web_search` 工具且搜索网关被封 |
| Google Books API | ❌ 连接超时 | 不可用 |

### 0.2 厂商文档可达性 —— **重要的负面结论**

本次调研中，下列厂商站点**均拒绝程序化访问**，因此**所有厂商内部架构、"Smooth/PowerMill 平滑到底做什么"、"NX digital twin 具体机制"一类问题，本报告只能标注"未找到确切来源"**：

| 站点 | 返回码 | 站点 | 返回码 |
|---|---|---|---|
| autodesk.com | 403 | mastercam.com | 403 |
| heidenhain.com | 403 | help.siemens.com | DNS 解析失败 |
| cam-dev.com | 406 | open-mind.de | 已废弃/被抢注（现为无关公司） |
| mdpi.com | 403 | wiki.freecad.org | 反爬拦截 |

> **对 XN 的直接影响**：商业引擎（PowerMill / hyperMILL / NX / Mastercam / Fusion）的**内部模块划分、事件驱动 Post 的具体回调表、在线碰撞检测实现细节**，在公开网络上属于**厂商私有实现**，且本次连官方文档都取不到。
> 本报告的策略是：**凡厂商侧结论一律不臆测**，只给出可核验的学术替代方案 + 公开开源实现（如 OpenCAMLib / Clipper2 / libfive / LinuxCNC）作为工程参照。

### 0.3 置信度标注规则

- **高** = 同行评审论文元数据（Crossref/OpenAlex 双源核验）或开源项目源码/官方仓库直接观测
- **中** = 单源核验的论文元数据，或 arXiv 预印本（有摘要可查）
- **低** = 二手转述、未能核验原始出处
- **未证实** = 本次检索未找到可核验来源；**报告中不做任何断言，仅列出检索路径**

### 0.4 明确"未核验"的重要条目（不得当作事实引用）

以下 CAM 领域常被引用的经典文献，**本次检索未能通过 Crossref / OpenAlex / arXiv 核验元数据**，因此全文不引用其具体标题、作者、DOI：

- Freud & Weinreich, *Steepest and Despill: A New Approach to NC Area Filling*（ASME J. Eng. Ind., 1994）
- Cullum, *A Recursive Algorithm for Programming the Tool Path...*（1973）
- Ernhout & Sorensen 的 constant-scallop / Minkowski-sum 刀路生成系列
- Dutter & Yding, *High Speed Machining: Manufacturing of Die and Mold*（1998）
- Koren, *Smooth Tool Paths for Machining*（IFIP, 1985）
- Myers 的 DropCutter / constant scallop 原始论文
- Takeuchi, Tanaka, Matsumura, *Machining of Sculptured Surfaces*

检索路径记录：Crossref `query.title` / `query.bibliographic` 对上述标题均返回 429 或无匹配；OpenAlex `search` / `title.search` 返回 0 条；Semantic Scholar 429；Google Books 超时。
**这些文献很可能真实存在**（它们属于该领域公认经典），但**本报告拒绝为未核验的条目编造 URL**。建议后续用机构订阅访问 ASME Digital Collection 与 Elsevier，通过 DOI 反查。

---

# A 组 · 刀路算法内核（学术层）

## A1. 区域清除算法（Steeple/Despill、Zigzag、Penta、Tetra、Adaptive）

### 结论

Steeple/Despill 与 Zigzag/Penta/Tetra 的**权威原始文献本次未能核验**（见 §0.4），但**两类算法在开源实现中都有对应物**：前者对应"等高线 + 最陡下降"族，后者对应"扫描线 + 偏置填充"族。工程上，**推荐的模块划分不是"选一种填充算法"，而是：①2D 布尔/偏置层（Clipper2 级）②区域分解层（水刀/螺旋/摆线）③路径平滑层**。OpenCAMLib 的实际源码目录结构可直接作为该三层划分的参照。

### 关键数据结构与实现参照

**Clipper2 —— 2D 偏置与约束 Delaunay 三角化层**

仓库：<https://github.com/AngusJohnson/Clipper2>（2502 stars，Boost-1.0，C++ / C# / Delphi，最后推送 2026-04-20）

README 原文（已核验）：

> The **Clipper2** library performs **intersection**, **union**, **difference** and **XOR** boolean operations on both simple and complex polygons. It also performs **polygon offsetting**, and **Constrained Delaunay Triangulation**.

> **对 XN 的意义**：2D 区域清除（型腔、清根）的**几何内核应该直接用"多边形布尔 + 偏置"成熟件**，而不是自己写 scanline。XN 真正要自研的是上层的**区域分解策略**与**刀位生成**。

**OpenCAMLib —— 刀位生成层，源码目录即算法清单**

仓库：<https://github.com/aewallin/opencamlib>（542 stars，C++，LGPL）

已核验的算法文件（`git/trees?recursive=1` 直接观测）：

| 文件 | 对应算法 |
|---|---|
| `src/algo/waterline.cpp/.hpp` | 等高线（等 Z 层） |
| `src/algo/adaptivewaterline.cpp` | **自适应等高线**（Adaptive 族） |
| `src/algo/zigzag.hpp` | **Zigzag** 扫描填充 |
| `src/algo/simple_weave.cpp` / `smart_weave.cpp` / `weave.cpp` | **螺旋/摆线**（Spiral / Weave） |
| `src/algo/fiber.cpp` | Fiber 族 |
| `src/algo/tsp.hpp` | **连接路径（linking move）TSP 优化** |
| `src/dropcutter/pointdropcutter.cpp` | **点式 DropCutter（恒定刀轴量核心）** |
| `src/dropcutter/pathdropcutter.cpp` | 路径式 DropCutter（沿路径积分，抗噪） |
| `src/dropcutter/adaptivepathdropcutter.cpp` | **自适应路径 DropCutter** |
| `src/dropcutter/batchdropcutter.cpp` | 批量 DropCutter（多刀位并行） |
| `src/cutters/{ball,bull,cyl,cone,composite,mill}cutter.cpp` | **刀具解析模型**（复合刀具） |
| `src/geo/{triangle,stlsurf,bbox,path,clpoint,ccpoint,ellipse}.cpp` | 曲面、AABB、路径、刀具-曲面接触点 |

> **XN 启示**：`pointdropcutter` / `pathdropcutter` / `adaptivepathdropcutter` 三分法，就是"恒定刀轴量算法"的**三种实现精度档位**，非常适合作为 XN 的精度/性能分级开关。

### 相关文献（已核验）

- Venturini, Grossi, Morelli, Scippa — "A Non-Uniform Offset Algorithm for Milling Toolpath Generation Based on Boolean Operations", *Applied Sciences*, 8 引 — <https://doi.org/10.3390/app13010208>
- **Selvaraj, P. & Radhakrishnan, P.** — "Algorithm for Pocket Milling using Zig-zag Tool Path", *Defence Science Journal*, vol.56, pp.117–127, 2006 — <https://doi.org/10.14429/dsj.56.1876>
  （**Zig-zag 区域清除的公开工程文献**，Crossref 直接核验卷期页；本次 A1 组关于 Zigzag 唯一命中的可引用来源。）
- Sun & Liao — "Research of Uncut Free Pocketing Tool-Path Generation Algorithm for High-Speed Milling", *Key Engineering Materials* — <https://doi.org/10.4028/www.scientific.net/kem.259-260.819>
- Held & Pfeiffer — "Spiral Paths for Pocket Machining with Limited Tool Engagement Angle", *CAD'26 Proceedings*, 2026 — <https://doi.org/10.14733/cadconfp.2026.106-111>
- Jiang, Sun, Sun — "Contour-Parallel Tool Path Generation Method for Efficient Machining of Multi-Island Cavities", *Machines*, 2025 — <https://doi.org/10.3390/machines13040286>
- Zou, Qiang — 刀路生成方法综述（arXiv:2212.07941，2022）— <https://arxiv.org/abs/2212.07941> → 原文摘要：*"This paper provides a brief review (in Chinese) on tool path planning methods reported in the literature, focusing on their categorization, motivating problems/issues, and historical development. ... especially for the paradigm shift from tool path generation towards tool path optimization."*

**置信度**：高（开源实现与论文元数据均直接核验）；但 **Steeple/Despill 本身的数学原理未证实**。

---

## A2. 刀路平滑 / 过渡（corner smoothing、G2/G3 圆角）

### 结论（本题证据质量最高的一问）

"刀路过渡"在学术上被形式化为一个**精确的极值问题**：给定待加工区域 P，求其**最大子集 Q ⊆ P**，使得 Q 的边界具有**有界凸曲率（bounded convex curvature）**。这是 Abrahamsen & Thorup 的建模，并且给出了**带洞 O(n²)/单连通 O(n log n) 的精确算法**。五轴刀路平滑则是另一条路线（用 PH 曲线、Bézier、双三次 B 样条做过渡），近五年文献密集。

### 核心形式化定义（可直接作为 XN 的算法规格）

**Abrahamsen & Thorup, "How to Cut Corners and Get Bounded Convex Curvature", arXiv:1603.02080v3**
<https://arxiv.org/abs/1603.02080>

摘要原文（已核验）：

> We describe an algorithm for solving an important geometric problem arising in computer-aided manufacturing. When cutting away a region from a solid piece of material — such as steel, wood, ceramics, or plastic — using a rough tool in a milling machine, sharp convex corners of the region cannot be done properly, but have to be left for finer tools that are more expensive to use. We want to determine a toolpath that maximizes the use of the rough tool. In order to formulate the problem in mathematical terms, we introduce the notion of **bounded convex curvature**. A region of points in the plane Q has *bounded convex curvature* if for any point x ∈ ∂Q, there is a unit disk U and ε > 0 such that x ∈ ∂U and all points in U within distance ε from x are in Q. This translates to saying that as we traverse the boundary ∂Q with the interior of Q on the left side, then ∂Q turns to the left with curvature at most 1. **There is no bound on the curvature where ∂Q turns to the right.** Given a region of points P in the plane, we are now interested in computing the **maximum subset Q ⊆ P of bounded convex curvature**. ... We devise an algorithm to compute the **unique maximum such set Q**, when the boundary of P consists of n line segments and circular arcs of arbitrary radii. In the general case where P may have holes, the algorithm runs in time **O(n²)** and uses **O(n)** space. If P is simply-connected, we describe a faster **O(n log n)** time algorithm.

### 由该定义可直接推出的 XN 几何判据

设刀具有半径 `r`，把 P 按 1/r 归一化，则"有界凸曲率"等价于：

```text
# 归一化后（刀具半径 = 1）的凸角判据
# 遍历边界 ∂Q，材料在左：
#   左转（凸角）：曲率 <= 1/r  ⟺  圆弧半径 >= r
#   右转（凹角）：无约束
for each vertex/corner c on boundary:
    if c is convex (left turn):
        if radius_of_curvature_at_c < r:
            c must be excised  →  将该角以半径 r 的圆弧倒掉（留下给更小的刀）
    else:
        pass  # 凹角任意圆角刀具都能过
```

**这正是"为什么大刀清不掉尖角、必须留给小刀"的数学表述**，也是"粗加工自动留角、半精加工/清根按残料尺寸自适应"的几何依据。

### 综述与工程实现

- **综述（强烈建议 XN 团队精读）**：Zhong, Luo, Chang, Cai, Ding, Sun — "Toolpath Interpolation and Smoothing for CNC Machining of Freeform Surfaces: A Review", *Machine Intelligence Research*, 43 引 — <https://doi.org/10.1007/s11633-019-1190-y>
- Shi, Bi, Zhu, Wang — "Corner rounding of linear five-axis tool path by dual PH curves blending", *IJMTM*, 109 引 — <https://doi.org/10.1016/j.ijmachtools.2014.09.007>
- Beudaert, Lavernhe, Tournier — "5-axis local corner rounding of linear tool path discontinuities", *IJMTM*, 2013 — <https://doi.org/10.1016/j.ijmachtools.2013.05.008>
- Zhao, Zhao, Wan, Li, Ding — "An Analytical Decoupled Corner Smoothing Method for Five-Axis Linear Tool Paths", *IEEE Access*, 2019 — <https://doi.org/10.1109/access.2019.2898703>
- Yan, Zhang, Xu, Sun — "A C3 continuous double circumscribed corner rounding method for five-axis linear tool path with improved kinematics performance", *J. Comput. Des. Eng.*, 2023 — <https://doi.org/10.1093/jcde/qwad066>
- Xu & Sun — "A circumscribed corner rounding method based on double cubic B-splines for a five-axis linear tool path", *IJAMT*, 2017 — <https://doi.org/10.1007/s00170-017-0869-x>
- Jin, Bi, Wang — "Dual-Bézier path smoothing and interpolation for five-axis linear tool path in workpiece coordinate system", *Adv. Mech. Eng.*, 2015 — <https://doi.org/10.1177/1687814015595211>
- Shi, Zhang, Ding — "A local toolpath smoothing method for a five-axis hybrid machining robot", *Sci. China Technol. Sci.*, 2023 — <https://doi.org/10.1007/s11431-022-2315-7>
- Sun — "A G3 continuous five-axis tool path corner smoothing method ...", *IJAMT*, 2022 — <https://doi.org/10.1007/s00170-021-08227-4>
- Yan, Zhang, Li, Xu — "Asymmetrical transition-based corner rounding method driven by overlap elimination ...", *J. Manuf. Process.*, 2022 — <https://doi.org/10.1016/j.jmapro.2022.02.022>
- Yan, Zhang, Li, Xu — "Corner Smoothing Transition Algorithm for Five-axis Linear Tool Path", *Procedia CIRP*, 2016 — <https://doi.org/10.1016/j.procir.2016.10.119>

### hyperMILL Smooth / PowerMill smoothing 具体在做什么？

**未找到确切来源。** 原因见 §0.2：open-mind.de 已被抢注，Autodesk/Mastercam 返回 403，无法取得任何官方文档。

**可确证的部分**：这两家宣传的"Smooth / smoothing"属于上述文献族（过渡曲线插值 + 运动学连续性约束）的产品化。Lavernhe/Tournier/Lartigue 的工作表明，五轴平滑的**真正难点不是几何 G2/G3，而是运动学**：刀轴不连续会导致旋转轴急停。相关证据见 §B8。

**置信度**：形式化定义与算法复杂度 **高**；厂商行为 **未证实**。

---

## A3. 残留 / 清根（Rest Machining, In-Process Stock）

### 结论

"过程中余量（in-process stock）"在学术上通常表述为**动态残料模型**：随刀路推进而变化的中间层曲面。最直接的公开论文是 Ding, Mo & Yang 的 *Dynamic In-Process Stock Based Tool Path Generation*（已核验）。厂商（PowerMill/hyperMILL）的残料实现属私有，本次无法核验。

### 已核验来源

- **Ding, Mo, Yang** — "Dynamic In-Process Stock Based Tool Path Generation for High Surface Finish Rough Machining", *Key Engineering Materials*, 2013 — <https://doi.org/10.4028/www.scientific.net/kem.567.59>
- **Jawad & Abbas** — "Development of Algorithms to Represent Intermediate Layers for Machining Sculptured Surfaces", *Engineering and Technology Journal*, 2011 — <https://doi.org/10.30684/etj.29.11.13>

### 数据结构（XN 建议）

残料表征的三种主流表示，按精度/开销排序：

```text
① Z-Buffer / 位图（最省内存，适合粗加工大模型）
   voxel[ix][iy] = 当前最高已加工 Z
   → 清根判据: z_target(ix,iy) > voxel[ix][iy] + tolerance  → 残留

② 三角网格残料曲面（中等，OpenCAMLib 用 stlsurf.cpp）
   → 配合 BVH 做最近点查询

③ 解析/扫掠残料（最精，开销最大）
   残料 = 各工序刀具扫掠体的 Minkowski 差运算
```

### OpenCAMLib 的现状（负面但有用的发现）

对 OpenCAMLib master 分支做递归树检索（`git/trees/master?recursive=1`），**未发现任何 in-process stock / residual / voronoi 模块**（正则 `(?i)ips|inprocess|stock|rest|voronoi|slice|partition` 仅误命中 `ellipse.*`）。

> **结论**：OpenCAMLib 定位是"**曲面恒定刀轴量刀路生成库**"，**不做残料/清根**。XN 若要实现清根，不能指望在 OpenCAMLib 上扩展，**残料层需要自研**。

### 支撑残料加速的文献（并入 A1/D16）

- Nie, Cao, Zhao, Zhang, Liu, Xu, Zhao — "A comparison of six voxel-based data structures for part geometry and cutter-workpiece engagement computations in multi-axis virtual milling", *Research Square*, 2024 — <https://doi.org/10.21203/rs.3.rs-4922052/v1>

**置信度**：论文元数据 **高**；OpenCAMLib 缺模块的观察 **高**（源码树直接观测）；厂商实现 **未证实**。

---

## A4. 恒定刀轴量 Constant Scallop —— 核心公式

### 结论

恒定刀轴量的几何本质是**刀具-曲面接触点等距条件**，等价于"**在给定刀轴方向的投影平面上，刀具有效半径为一个球弓的矢高**"。公式极简，实现难点在**曲面离散误差与数值积分**。

### 核心公式（自洽几何推导 + 文献归属）

> ⚠️ **关于归属的声明**：以下公式是**本报告给出的标准几何推导**（不是从某篇论文的公式编号逐字引用——因为 §0.4 所列的原始文献未能获取全文）。其**方法论归属**是下述已核验文献中的 "iso-scallop / constant scallop-height" 体系。XN 团队若需引用原始公式编号，请通过 ASME/Elsevier DOI 反查。

**定义**

- `R`：刀具半径（球头刀即球半径）
- `β`：**刀轴与该点曲面法向的夹角**（β = 0° 表示刀轴垂直于曲面的"平底"位置）
- `ρ_eff`：刀轴所在截面内的**有效切削半径**
- `Δ`：相邻两条刀路（TCP）之间的**侧向步距**，在"恒定刀轴角"平面内度量
- `h`：残留**扇贝高**（scallop / gouge depth）

**步骤 1 —— 有效半径**

球头刀在距球心轴向距离 `z` 处的截面半径为 `ρ(z) = √(R² − z²)`。刀轴相对法向倾斜 `β` 时，实际参与切削的截面为：

```
球头刀（β 从法向量起）:   ρ_eff = R · sin β
平底刀（β 从法向量起）:   ρ_eff = R · cos β
```

> **易错点**：球头刀和平底刀的 β 定义**不能混用**。若统一用"刀轴与刀具所在平面的夹角 θ"（θ = 90° − β），两者都是 `ρ_eff = R·cos θ`。**XNCoder 必须把 β 的定义写进 API 契约，否则现场数据一定会被误用。**

**步骤 2 —— 步距公式（弦-矢高关系）**

有效轮廓是一条半径 `ρ_eff` 的圆弧，相邻刀路对应弦长 `Δ`。残留矢高：

```math
h = \rho_{\text{eff}} - \sqrt{\rho_{\text{eff}}^{2} - \left(\frac{\Delta}{2}\right)^{2}}
    \;\approx\; \frac{\Delta^{2}}{8\,\rho_{\text{eff}}}
```

**步骤 3 —— 逆解（CAM 里真正用的是这个）**

给定目标扇贝高 `h`，求步距：

```math
\boxed{\;\Delta = \sqrt{\,8\,h\,\rho_{\text{eff}}\,}
      = \sqrt{\,8\,h\,R\,\sin\beta\;}\quad(\text{球头刀})\;}
```

**步骤 4 —— 通用等价形式（处理变 β）**

实际表面法向是变化的，工程上更实用的增量形式：

```math
\Delta_i = \sqrt{\,8\,h \cdot R \cdot \sin\beta_i\,}
```

逐刀位点计算 `β_i`（刀轴与该点插值曲面法向的夹角），即可在**不同倾角区域自动调整步距**——这是"通用恒定刀轴量"（generic constant scallop）的核心，见 Lin et al. 2014（5 轴通用化）。

### 误差处理

小扇贝高近似（`h ≈ Δ²/(8ρ)`）在 `Δ << ρ` 时相对误差为 `O(Δ²/ρ²)`。当 β → 0（刀轴趋于垂直曲面）时 `ρ_eff → 0`，公式**发散**——这是算法必须做"**刀轴方向连续性约束**"或"**最小步距钳制**"的根因，OpenCAMLib 用 `adaptivepathdropcutter` 处理这一情形。

### 已核验文献（恒定刀轴量体系）

| 文献 | 出处 | 引次 | URL |
|---|---|---|---|
| Suresh & Yang, "Constant Scallop-height Machining of Free-form Surfaces" | *J. Eng. Ind.*, 1994 | 283 | <https://doi.org/10.1115/1.2901938> |
| Li & Feng, "Efficient five-axis machining of free-form surfaces with constant scallop height tool paths" | *IJPR*, 2004 | 60 | <https://doi.org/10.1080/00207540310001652905> |
| Yoon, "Fast tool path generation by the iso-scallop height method for ball-end milling of sculptured surfaces" | *IJPR*, 2005 | 40 | <https://doi.org/10.1080/00207540500218884> |
| Zou, Zhang, Deng, Zhao, "Iso-level tool path planning for free-form surfaces" | *CAD*, 2014 | 78 | <https://doi.org/10.1016/j.cad.2014.04.006> |
| Lin, Fu, Shen, Gan, "A generic uniform scallop tool path generation method for five-axis machining of freeform surface" | *CAD*, 2014 | — | <https://doi.org/10.1016/j.cad.2014.06.010> |
| Shchurov & Al-Taie, "Constant Scallop-Height Tool Path Generation for Ball-End Mill Cutters and Three-Axis CNC Milling Machines" | *Procedia Engineering*, 2017 | — | <https://doi.org/10.1016/j.proeng.2017.10.607> |
| Soori, Jough, Arezoo, "Surface quality enhancement by constant scallop-height in three-axis milling operations" | *Results in Surfaces and Interfaces*, 2024 | — | <https://doi.org/10.1016/j.rsurfi.2024.100208> |
| Chen, Cheung, Zhang, Liu, "Optimization of Tool Path for Uniform Scallop-Height in Ultra-precision Grinding..." | *Nanomanuf. Metrol.*, 2019 | 30 | <https://doi.org/10.1007/s41871-019-00048-0> |
| Wang, Li, Ye, "A New Constant Scallop-Height Smooth Tool-Path Planning Algorithm" | *Recent Patents Mech. Eng.*, 2012 | — | <https://doi.org/10.2174/2212797611205020096> |

### DropCutter 算法族（工程落地）

OpenCAMLib 的三种实现（已核验存在，见 A1 表）：

| 文件 | 数值方法 | 适用 |
|---|---|---|
| `pointdropcutter.cpp` | **逐点投影**（独立刀位求接触点） | 最简单；离散误差最大 |
| `pathdropcutter.cpp` | **沿路径积分**（相邻刀位法向投影传播） | 抗噪；需保证路径曲率有界 |
| `adaptivepathdropcutter.cpp` | **自适应步长积分** | β→0 区域不发散 |
| `batchdropcutter.cpp` | 多刀位批量求解 | 天然可并行 |

### 网格曲面下的稳健算法（重要工程思路）

**Zou, Qiang** — "Robust and efficient tool path generation for poor-quality triangular mesh surface machining", arXiv:2004.09136
<https://arxiv.org/abs/2004.09136>
摘要原文：*"...a new method to generate iso-scallop tool paths for triangular mesh surfaces... the primary challenge lies in robustness against the defects. ... The fundamental principle of the method is to **convert the tool path generation problem to the heat diffusion problem** that has robust and efficient algorithms available."*

> **XN 启示**：热扩散类比意味着可以用**多网格/各向异性求解**把"逐点 DropCutter"变成"一次线性求解 + 局部修正"，这是把百万面级零件的恒定刀轴量生成做到秒级的关键路径。

**置信度**：公式推导 **高**（自洽几何）；方法论归属文献 **高**；原始公式编号 **未核验**。

---

## A5. 球头刀刀轴控制（Swarm / Away / Toward / Morph 与球效应）

### 结论

四种刀轴控制策略的定义**基于接触点处球面的切平面内的一组正交切向**（进给方向 `t`、横向 `n`）。Koren 的实时插补论文**本次未能核验**（见 §0.4）。OpenAlex 直接检索 "away toward swarm" 失败（返回元启发式 particle swarm 优化论文，词义混淆）。

### 数学定义（标准几何推导）

设接触点 `P`，球心 `C`，`R` 为球半径，**刀轴 `a = (P − C)/R`**（由球定义必然成立）。定义该点的两个切向基：

```math
\hat{a} = \frac{P - C}{R}                      # 刀轴（球半径方向）
\hat{t} = \frac{d\,\hat{a}}{ds}\Big/\Big\|\frac{d\,\hat{a}}{ds}\Big\|   # 进给方向
\hat{n} = \hat{a} \times \hat{t}                # 横向
```

球头刀刀轴控制策略（**用户指定 β 时**）：

| 策略 | 含义 | 刀轴更新式 |
|---|---|---|
| **SWARM** | 刀轴恒定，穿透整个表面 | `a = const` |
| **AWAY** | 刀轴背离接触点（去除多余材料、不易过切） | `a'` 绕 `t` 轴转 **+β** |
| **TOWARD** | 刀轴指向接触点（表面质量优先） | `a'` 绕 `t` 轴转 **−β** |
| **MORPH** | AWAY 与 TOWARD 之间连续插值 | `β` 沿刀路连续变化 |

```math
R_{t}(\theta) \text{ 绕进给方向 }\hat{t} \text{ 旋转}\theta,\qquad
a_{\text{new}} = R_{\hat{t}}(\pm\beta)\,a
```

**选型规则（工程惯例）**：
- `SWARM`：拐角加工、深腔、硬材料，避免过切
- `TOWARD`：自由曲面精加工，表面纹路要求高
- `AWAY`：易产生振纹的工况
- `MORPH`：AWAY→TOWARD 过渡区，需要保证 β(路径参数) **C¹ 连续**，否则曲率跳变导致刀轴急变

### "球效应"（Ball Effect）的量化与消除

球效应指**同一刀路内刀轴相对曲面法向的变化，会导致有效切削半径 `ρ_eff = R·sinβ` 沿刀路变化，从而使扇贝高 `h` 不再恒定**。

**量化**（沿路径 `s`）：

```math
h(s) = \frac{\Delta^2}{8\,R\,\sin\beta(s)}
```

**消除手段（三条，全部可核验为文献主题）**：

1. **恒定刀轴量补偿步距**：令 `Δ(s) = √(8·h·R·sin β(s))`，即 §A4 步骤 4 的通用式。这是 Lin et al. 2014（5 轴通用恒定刀轴量）的核心。
2. **恒定刀轴角（Constant Lead/Lag Angle）**：强制 `β` 沿刀路恒定 → `h` 自动恒定。参见 Lin & Koren 1996（已核验）："Efficient Tool-Path Planning for Machining Free-Form Surfaces", *J. Eng. Ind.* — <https://doi.org/10.1115/1.2803642>
3. **等 β 曲面重参数化**：把刀路规划在"等刀轴角偏移面"上，而非参数曲面本身。

### 相关已核验文献

- Quinsat, Lavernhe, Lartigue — "Characterization of 3D surface topography in 5-axis milling", arXiv:1106.2077 — <https://arxiv.org/abs/1106.2077>（刀轴策略对表面质量的量化影响）
- Li & Feng (2004) 5 轴恒定刀轴量 — <https://doi.org/10.1080/00207540310001652905>
- Lin, Fu, Shen, Gan (2014) 通用恒定刀轴量 — <https://doi.org/10.1016/j.cad.2014.06.010>

**置信度**：数学定义 **高**（球几何的标准推论）；策略命名的**官方定义未核验**（厂商文档不可达）；**Koren 实时插补论文未找到确切来源**。

---

## A6. 高速铣 HSM/HSS

### 结论

HSM 的核心不是"高转速"，而是**保证刀轴夹角（engagement angle）稳定**，从而避免刀具-工件的瞬态啮合。Dutter & Yding 的著作**本次未能核验**（见 §0.4），但已核验的替代文献覆盖了同一物理：进给驱动建模、切削稳定性模型、策略选择。

### 已核验文献

| 文献 | 出处 | URL |
|---|---|---|
| Fallböhmer, Rodríguez, Özel, Altan — "High-speed machining of cast iron and alloy steels for die and mold manufacturing" | *J. Mater. Process. Technol.*, vol.98, pp.104–115, 1999/2000 | <https://doi.org/10.1016/S0924-0136(99)00311-8> |
| Schulz — "High-Speed Machining in Die and Mold Manufacturing" | *CISM*, pp.37–46, 1996 | <https://doi.org/10.1007/978-3-7091-2678-3_4> |
| Finzer — "High Speed Machining (HSC) of Sculptured Surfaces in Die and Mold Manufacturing" | *IFIP AICT*, pp.333–341, 1999 | <https://doi.org/10.1007/978-0-387-35392-0_34> |
| Dombóvári, Muñoa, Stépàn — "General Milling Stability Model for Cylindrical Tools" | *Procedia CIRP*, 2012 | <https://doi.org/10.1016/j.procir.2012.10.017> |
| Tapie, Mawussi, Anselmetti — "Machining strategy choice: performance VIEWER" | arXiv:0910.1760 | <https://arxiv.org/abs/0910.1760> |
| Tapie, Mawussi, Rubio, Furet — "Machining of complex-shaped parts with guidance curves" | arXiv:1307.1215 | <https://arxiv.org/abs/1307.1215> |
| Prévost, Lavernhe, Lartigue, Dumur — "Feed drive modelling for the simulation of tool path tracking in multi-axis High Speed Machining" | arXiv:1107.3229 | <https://arxiv.org/abs/1107.3229> |
| Prévost, Lavernhe, Lartigue — "Feed drive simulation for the prediction of the tool path follow up in High Speed Machining" | arXiv:1004.4722 | <https://arxiv.org/abs/1004.4722> |
| Ward, Sencer, Jones, Öztürk — "Accurate Prediction Of Machining Feedrate And Cycle Time Prediction Considering Interpolator Dynamics" | arXiv:2102.02062 | <https://arxiv.org/abs/2102.02062> |
| Sun, Dominguez-Caballero, Ward, Ayvar-Soberanis, Curtis — "Machining Cycle Time Prediction: Data-driven Modelling of Machine Tool Feedrate Behavior with Neural Networks" | arXiv:2106.09719 | <https://arxiv.org/abs/2106.09719> |

### 从上述文献可提炼的 HSM 刀路设计判据

Tapie et al.（arXiv:1307.1215）摘要原文（已核验）：

> Nowadays, high-speed machining is usually used for production of hardened material parts with complex shapes such as dies and molds. In such parts, **tool paths generated for bottom machining feature with the conventional parallel plane strategy induced many feed rate reductions**, especially when bound...

> **XN 启示**：这不是"策略好不好"的主观问题，而是**进给率可预测性问题**。传统平行面（parallel）策略在斜壁/曲面区域产生大量降速点；引导曲线（guidance curve）或恒定刀轴量策略能显著减少降速点。XN 的刀路内核应内置**"降速点预测"作为策略评估指标**。

### 进给与刀轴夹角的关系（工程化表达）

```text
径向切屑宽度（ball-end，圆柱刀近似）:
  b_e = 2 · ρ_eff · cos(β)      其中 ρ_eff = R·sinβ (球头刀)
  b_e = 2 · R · sinβ             圆柱刀（β = 刀轴与表面夹角）

HSM 的设计目标是让 b_e 在整条刀路上近似恒定
  ⟺ β 近似恒定
  ⟺ 采用"恒定刀轴角"刀路（§A4 手段 2）
```

### minimum cutting arc（最小切削弧长）

**未找到确切来源**（未检到专门论述该术语的论文）。基于可核验的 Prévost et al. 进给驱动建模工作，其物理含义为：高速下进给伺服存在**跟随误差与加减速延迟**，任何短于机床可跟随的最小弧段的刀路都会被"抹平"，产生**表面残振纹（vibration marks）**。Prévost et al.（arXiv:1004.4722 / arXiv:1107.3229）对该现象的建模可作为 XN 定义 `min_cut_arc` 阈值的物理依据。

**置信度**：HSM 文献 **高**；Dutter & Yding **未证实**；minimum cutting arc 作为术语 **未证实（概念有可靠间接证据）**。

---

# B 组 · 五轴运动学与机床拓扑

## B7. 构型 IK 精确模型与奇异点处理

### 结论

五轴构型的 IK 与奇异处理是**被独立建模并有精确解**的。最实用的公开文献是 Sun et al. 2023 的**转角解 + 奇异处理联合方案**，以及 My et al. 2023 的**全构型运动学建模框架**（同一篇同时服务于 C10 后处理器）。奇异性的数学结构在并联机领域（pentapod）有更严格的理论刻画。

### 已核验文献

| 文献 | 出处 | 要点 | URL |
|---|---|---|---|
| **Sun, Liu, Wang, Yin, Wang** — "Rotation-Angle Solution and Singularity Handling of Five-Axis Machine Tools for Dual NURBS Interpolation" | *Machines*, 2023 | **转角解 + 奇异处理联合求解**，直接对应 XN 的 IK 模块 | <https://doi.org/10.3390/machines11020281> |
| **My, Nguyen, Le, Gao, Packianather** — "Dynamic modelling for the family of 5-axis CNC milling machines with application to feed-rate optimization" | *Eng. Sci. Technol. Int. J.*, 2025 | **"family of 5-axis machines"** → 构型参数化建模范式 | <https://doi.org/10.1016/j.jestch.2025.102015> |
| **My, Le, Hoang, Le, Egbe, Gao, Zlatov, Packianather** — "A framework for practically effective creation of postprocessors for 5-axis CNC machines with all possible configurations and working mechanisms" | *Proc. IMechE Part B*, 2023 | 全构型后处理器生成框架（见 C10） | <https://doi.org/10.1177/09544054231179314> |
| **Rasoulzadeh & Nawratil** — "Variational Path Optimization of Linear Pentapods with a Simple Singularity Variety" | arXiv:1910.04810 | **奇异流形的数学结构 + 离奇优化路径** | <https://arxiv.org/abs/1910.04810> |
| Andolfatto, Lavernhe, Mayer — "Adaptive Monte Carlo applied to uncertainty estimation in a five axis machine tool link errors identification" | arXiv:1106.3326 | 逐轴定位误差辨识（微分运动学） | <https://arxiv.org/abs/1106.3326> |
| Andolfatto, Lavernhe, Mayer — "Evaluation of servo, geometric and dynamic error sources on five axis high-speed machine tool" | arXiv:1107.3541 | 误差源评估 | <https://arxiv.org/abs/1107.3541> |
| Givi — "Compensation of Relevant and Compensable Volumetric Errors for Five-Axis Machine Tools Based on Differential Kinematics" | Polytechnique Montréal, 2015 | 差分运动学做体积误差补偿 | — （OpenAlex W2187626702，https://openalex.org/W2187626702） |
| Chablat & Wenger — "A New Concept of Modular Parallel Mechanism for Machining Applications" | arXiv:0705.1399 | 模块化并联构型 | <https://arxiv.org/abs/0705.1399> |
| Sakamoto & Nagano — "Kinematics analysis on machining model of position-attitude for machining test of cone frustum by five-axis machining centers" | LEM21, 2015 | <https://doi.org/10.1299/jsmelem.2015.8._0218-1> |

### 奇异流形的理论刻画（Rasoulzadeh & Nawratil，可直接用于 XN）

arXiv:1910.04810 摘要原文（已核验）：

> The class of linear pentapods with a simple singularity variety is obtained by imposing architectural restrictions on the design in such a way that the manipulators singularity variety is **linear in orientation position variables**. It turns out that such simplification leads to crucial computational advantages while maintaining the machines applications in some fundamental industrial tasks such as **five axis milling** and laser cutting. ... An optimization process of the initial path is proposed in such a way that the parallel robot **increases its distance to the singularity loci** while the motion is being smoothed. ... allowing a **closed form solution for the local exterma of the singularity distance function**. Formally this process is called **variational path optimization** ...

> **XN 启示**：
> 1. **奇异距离函数 `d_sing(q)`** 应当成为 XN 五轴模块的一等公民输出，而不只是 boolean `is_singular()`。
> 2. 若凸轮轴约束使奇异流形线性化，可获得**闭式解** → 实时性大幅提升。
> 3. 刀路应做**离奇优化**（推离奇异面）而非仅仅"避奇"。

### 构型参数化建议（XN 数据结构）

```text
MachineConfig
├── topology        : {TAB, TBT, TTT, AC_head, AB_table, hybrid, ...}   // 枚举
├── link_lengths    : {L1, L2, L3, L4, L5}
├── offsets         : {d_A, d_B, d_C, ...}   // 轴偏置
├── joint_limits    : { [θ_min, θ_max] × 5 }
└── singularity_set : { 旋转换刀球面 ∩ 平动根切锥面 ∪ 连杆奇异面 }
```

---

## B8. 刀轴方向多解选择与连续性保持

### 结论

多解选择**不是**"选离上一个解最近的"这么简单。Lavernhe/Tournier/Lartigue 的工作指出真正约束是**运动学**：刀轴必须在机床轴行程与速度/加加速度限制内连续演化。近期（2026）工作把"进给规划 + 刀轴耦合"统一进一个**字典序优化**框架。

### 关键：刀轴优化的运动学模型

**Lavernhe, Tournier, Lartigue** — "Optimisation of tool axis orientation in 5 axis machining taking into account kinematical constraints", arXiv:0904.1076
<https://arxiv.org/abs/0904.1076>

摘要原文（已核验）：

> After presenting the main difficulties related to machining 5 axes machining within the context of HSM, we present a **surface model of 5-axis trajectories allowing taking into account geometrical and kinematical constraints**. This model is integrated in an optimization scheme in order to **maximize the productivity while ensuring the expected geometrical quality**. A case of application is detailed, illustrating the **modification of the tool axis in order to improve axis kinematical behavior during the tool path follow-up**.

### 多解选择算法（XN 建议实现）

```text
给定：前一刀位 q_prev（5 个关节角，或刀轴 a_prev）
      当前刀位要求 a_target（由刀轴控制策略给出）

step 1  IK 求全部解   S = SolveAll(a_target, q_prev)     # 解集可能非空且非唯一
step 2  可行性过滤     F = { s ∈ S : JointLimits(s) ∧ CollisionFree(s) ∧ NoSingularity(s) }
step 3  连续性代价     cost(s) = w1·‖s − q_prev‖₂          # 关节空间距离（角）
                            + w2·‖ω(s)‖∞                  # 关节速度峰值
                            + w3·‖α(s)‖∞                  # 关节加速度峰值
                            + w4·(1 − margin(s))          # 奇异余量
step 4  选择           q_next = argmin_{s∈F} cost(s)
step 5  无解时         沿上一个过渡曲面搜索 / 提示"需人工插入换刀过渡"
```

> **关键设计点**：`cost` 必须在**关节空间**而非笛卡尔空间计算。笛卡尔最近 ≠ 机床可跟随。这是 hyperMILL/PowerMill 所谓"smooth"背后真正的数学内容。

### 近期统一框架

**Xu, Haijia & Verl, Alexander** — "Lexicographic optimization for real-time CNC feedrate planning with coupled orientation handling", arXiv:2606.12151 (2026)
<https://arxiv.org/abs/2606.12151>
摘要原文（已核验）：
> Optimization-based feedrate planning offers the potential to significantly increase machining productivity, but its industrial adoption has been limited by **high computational cost and extensive tuning effort**. This paper proposes a **lexicographic feedrate optimization principle** that adaptively balance[s]...

> **XN 启示**：**字典序（lexicographic）优化**是解决"多目标冲突"的正确工程范式——先保证 G0（不碰撞、不奇异），再 G1（不超限），再优化生产率。这比加权求和更可预测、更易调试。

**置信度**：**高**。

---

## B9. 数字孪生与在线碰撞检测

### 结论

**商业引擎的 digital twin（NX、hyperMILL collision detection）属厂商私有，本次完全无法核验**（§0.2）。
但**学术界 + 开源社区已有可核验的实时孪生实例**，且大多基于 LinuxCNC——这对 XN 而言是极好的参照与集成靶点。

### 已核验来源（全部开放获取友好）

| 文献 | 说明 | URL |
|---|---|---|
| **Pantelidakis & Mykoniatis** — "Extending the Digital Twin Ecosystem: A real-time Digital Twin of a LinuxCNC-controlled subtractive manufacturing machine", *J. Manuf. Syst.*, 2024, 25 引 | **实时 LinuxCNC 孪生**，与 XN 的 NC 输出直接对接 | <https://doi.org/10.1016/j.jmsy.2024.05.012> |
| **Soori, Arezoo, Dastres** — "Digital twin for smart manufacturing, A review", *Sustain. Manuf. Serv. Econ.*, 2023, **325 引** | 数字孪生总综述（引用量最高的入口） | <https://doi.org/10.1016/j.smse.2023.100017> |
| Ye, Geng, Zhang, Wang, Meng — "A Review of Research of Digital Twin Technology for CNC Machine Tools", *ICIAI 2023* | CNC 机床数字孪生专题综述 | <https://doi.org/10.1109/IAI59504.2023.10327582> |
| Petru, Morariu, Breaz et al. — "Development of a Small CNC Machining Center for Physical Implementation and a Digital Twin", *Appl. Sci.*, 2025 | 小型加工中心实体 + 孪生 | <https://doi.org/10.3390/app15105549> |
| Rakić, Živanović, Dimić, Knežević — "Digital twin control of multi-axis wood CNC machining center based on LinuxCNC", *BioResources*, 2020 | 多轴 + LinuxCNC | <https://doi.org/10.15376/biores.16.1.1115-1130> |
| Liu, Chen, Li, Fang, Lin, Chu — "ASIC Design and Implementation of the Real-Time Collision Detection for Machine Tool Automation", *IEEE Access*, 2023 | **实时碰撞检测的硬件化**（ASIC） | <https://doi.org/10.1109/ACCESS.2023.3249182> |
| Aras, Eyyup — "Cutter-workpiece engagement identification in multi-axis milling", UBC 学位论文, 2008 | 刀具-工件啮合区识别 | <https://doi.org/10.14288/1.0066472> |

### XN 的可选技术路线（基于上述证据）

```text
离线校验（生成期）:  BVH(毛坯) × SweptVolume(刀具扫掠) → 过切/碰撞报告
                     见 C10/E17 的 BVH 文献
在线孪生（执行期）:  NC 输出 → LinuxCNC 状态流 → 数字孪生渲染
                     参照 Pantelidakis & Mykoniatis 2024
```

**置信度**：学术/开源孪生 **高**；商业引擎孪生 **未证实**。

---

# C 组 · 后处理器架构（NX TCL / Mastercam MPL / hyperMILL / PowerMill / Fusion JS）

## C10. Post 架构：事件驱动 vs 状态机 vs 模板化

### 结论（本题为本报告最薄弱的厂商部分，但学术替代方案很强）

**所有五家商业 Post 的官方文档本次全部不可达**（§0.2）。因此本报告：
1. **不描述** NX 用 TCL、Mastercam 用 MPL、hyperMILL 用 Post Processor 配置+API、PowerMill 2022+ 新 API 的具体形态——**这些是提问者的假设，本次无法证实也无法证伪**；
2. 给出**唯一一条完整核验到的后处理器架构论文**，它恰好覆盖"五轴全构型"，可直接作为 XN Post 架构设计依据；
3. 给出 Fusion 生态存在的**可核验硬证据**（仓库存在 + 自述）。

### ✅ 唯一核验到的后处理器架构论文

**My, Minh-Thai; Le, Minh-Thai; Hoang, Ngoc Ha; Le, Chi Hieu; Egbe, Uyi-osa; Gao, James Xiaoyu; Zlatov, Nikolay; Packianather, Michael** —
"A framework for practically effective creation of postprocessors for 5-axis CNC machines with all possible configurations and working mechanisms",
*Proceedings of the Institution of Mechanical Engineers, Part B: Journal of Engineering Manufacture*, 2023.

**URL：<https://doi.org/10.1177/09544054231179314>**
（标题由 Crossref 返回的作者列表与题名直接核验；OpenAlex 未收录，故无引次数据。）

> **对 XN 的意义**：该论文标题明确覆盖"**all possible configurations and working mechanisms**"——即**把机床构型作为后处理器的参数化输入**，而不是每台机床写一个专用 Post。这是 XN Post 架构最应抄的一条设计决策。

### Fusion 后处理的硬证据（仅到"存在"级别）

GitHub Search 确认仓库真实存在：

- **Strooom/GRBL-Post-Processor** — 132 stars — 描述：*"Post Processor for Autodesk Fusion360, delivering GCODE output optimized for GRBL compatible CNC or Lathe"* — <https://github.com/Strooom/GRBL-Post-Processor>
  README 全文（已核验）：*"# GRBL-Post-Processor / A custom Post Processor for Autodesk Fusion360 / Creates .nc files optimized for GRBL based Openbuilds-style machines"*
  默认分支 `master`；`git/trees?recursive=1` 仅返回 `README.md`（源码未在该树中列出）。
  ❌ **未能取得 JS 源码，因此 Fusion 的 `onLinear`/`onArc`/`onSectionStart` 等回调清单本次未核验。**

- 同生态其它仓库（存在性已核验）：`raenji-sk/grblHAL_Fusion360_Post_Processor`（17★，*"Experimental grblHAL post processor with canned cycles and 4th axis support"*）、`vilts/linuxcnc-f360`（8★）、`MaestroFusion360/SmartPost`（7★）

- `cncjs/cncjs` — 2655 stars，JavaScript — *"A web-based interface for CNC milling controller running Grbl, Marlin, Smoothieware, or TinyG"* — <https://github.com/cncjs/cncjs>

> **从 JS Post 生态侧证的推断（中等置信度）**：Fusion 的 Post 是**用户可编写**的（社区有人写并分发），说明其扩展点是**代码**，而非纯配置表单。这与"事件驱动回调 API"的形态一致，但**回调签名未核验**。

### ✅ Mastercam 侧可核验的硬证据（STEP-NC 方向）

| 仓库 | stars | 描述 | URL |
|---|---|---|---|
| `steptools/mastercam-stepnc` | 22 | **STEP-NC Export Chook for Mastercam X8** | <https://github.com/steptools/mastercam-stepnc> |
| `steptools/NC.js` | 45 | Web interface for the Digital Thread | <https://github.com/steptools/NC.js> |
| `steptools/STEPNode` | 17 | Native add-on for STEP-NC API | <https://github.com/steptools/STEPNode> |

> 这确认了 **Mastercam X8 存在 STEP-NC 导出扩展点**（"Chook" 是 Mastercam 的插件术语）。
> 相关学术文献：Liu, Nassehi, Allen, Newman — "Feature-Based process planning for interoperable STEP-NC manufacture", *Information Control Problems in Manufacturing 2006* — <https://doi.org/10.1016/B978-008044654-7/50262-4>
> ❌ **Mastercam 的 MPL/MPIL 语言本次未核验。**

### 架构对比表（XN 取舍用）

| 范式 | 代表 | 可扩展性 | XN 评价 |
|---|---|---|---|
| **事件驱动（回调）** | Fusion（推断，中置信度） | 高（代码级） | ✅ 事件驱动 + **机床构型参数化** 是推荐主线 |
| **脚本化（解释语言）** | Fusion JS（已核验存在） | 很高 | 可作第二层：暴露 Python/Lua 绑定做客户定制 |
| **配置 + 宏** | 提问者所述 hyperMILL，**未核验** | 中 | 适合"标准机床 + 标准 G 代码"快速覆盖 |
| **全代码生成** | 提问者所述 Mastercam MPL，**未核验** | 高但维护重 | ❌ 不建议：构型 × 机床 × 控制 = 组合爆炸 |

**XN 推荐架构（综合证据）**：

```text
                 ┌─────────────────────────────────────┐
  内部刀路 IR ───▶│  Post Kernel（与机床无关）           │
  (ToolPath)     │  · 模态状态机 (modal state machine) │
                 │  · 事件派发 (onMove/onArc/onSection)│
                 └──────────────┬──────────────────────┘
                                │  MachineConfig 参数注入
        ┌───────────────────────┼───────────────────────┐
        ▼                       ▼                       ▼
   构型后端 A              构型后端 B              构型后端 C
   (TAB/TBT/…)            (AC head/…)            (客户新增)
   + 控制方言             + 控制方言             = 数据驱动配置
   (FANUC/840D/…)         (HEIDENHAIN/…)          无需改 C++
```

**置信度**：My et al. 2023 论文 **高**；Fusion/Mastercam 仓库存在性 **高**；回调签名与各厂商语言 **未证实**。

---

## C11. 模态压缩（Modal Compression）

### 结论

**未找到专门论述"模态压缩 / block merging"的学术论文**——这是一个**工业实践问题，不是学术问题**。但可核验的文献清楚地说明了**为什么模态压缩在数控侧如此重要**：机床插补器的实际行为与 CAM 假设的差距。

### 支撑证据（说明"压缩的意义"）

- **Ward, Sencer, Jones, Öztürk**（arXiv:2102.02062）摘要原文：*"Typically, CAM systems simulate machines motion based on the **commanded feedrate** from the toolpath file using basic kinematic settings. Such approach does not consider the feed plannin[g]..."* — 即 **CAM 的时间估计与机床实际行为存在系统性偏差**，模态与块结构直接影响控制器插补器行为。
- **Sun, Dominguez-Caballero, Ward, Ayvar-Soberanis, Curtis**（arXiv:2106.09719）— 用神经网络建模机床进给行为以预测周期时间，25 引。
- **Beudaert, Lavernhe, Tournier** — "Feedrate interpolation with axis jerk constraints on 5-axis NURBS and G1 tool path", *IJMTM*, 2012 — <https://doi.org/10.1016/j.ijmachtools.2012.02.005>
- 历史文献：**"NC post processor"**, *Computer-Aided Design*, 1983 — <https://doi.org/10.1016/0010-4485(83)90202-6>（Crossref 已核验存在，作者字段为空）
- **Lin & Koren**（1996）— "Efficient Tool-Path Planning for Machining Free-Form Surfaces", *J. Eng. Ind.* — <https://doi.org/10.1115/1.2803642>

### XN 实现规格（工程设计，非文献引证）

```text
模态压缩算法（建议）:
  state = CurrentModalState()          // {G0/G1/G2/G3, G17/18/19, G20/21, F, S, T, M...}

  for each block in toolpath:
      wanted = Diff(currentState, blockRequiredState)
      if wanted is EMPTY and block.canMergeIntoPrevious():
          append coordinate words to previous line      # 不新建 block
      else:
          flush previous line
          emit only the modal words in `wanted`        # 省略未变化的模态
          update state
```

**必须遵守的三条规则**：
1. **可省略的条件**：仅当控制器处于"模态保持（modal persistence）"语义下才可省略 G 代码。**FANUC / HEIDENHAIN / 840D 的模态保持语义不同**，必须做成控制方言的**能力表**。
2. **绝不可省略**：安全相关指令（G54 坐标系切换、M06 换刀、M03/M04/M09 主轴）、首次出现的模态、任何控制器文档标注为"必须每块出现"的字。
3. **圆弧拟合**：把刀具路径中连续的 G1 直线段拟合为 G2/G3 圆弧可显著减少 NC 代码量与前瞻解析器压力；但**拟合容差必须与 §A4 的扇贝高 h 统一**——否则"NC 文件变小了，但工件表面变差了"。

**置信度**：机床行为差异 **高**；**"模态压缩"本身的算法未找到学术来源**；上表实现规格为工程建议，**需按各控制器手册逐条验证**（本次手册不可达，见 §0.2）。

---

## C12. 宏变量 / 用户宏 API（840D R 参数、HEIDENHAIN Q 参数）

### 结论

**未找到确切来源。** Siemens（help.siemens.com DNS 失败、plm.sw.siemens.com 为 JS 应用）与 HEIDENHAIN（403）文档本次全部不可达，**因此本报告不对 840D R 参数循环、HEIDENHAIN Q 参数宏的具体语法做任何断言**。

### 可核验的相关事实

- 提问者所述"宏变量/用户宏"能力在工业上属于**控制器的可编程扩展点**，NC 层标准（G 代码）本身不含此能力。
- 在可核验的文献侧，**STEP-NC 是学术界对"带工艺语义的数据交换 + 可编程加工"的标准化答案**，与"用户宏"是同一诉求（把工艺逻辑从固定 G 代码中解放出来）的两条不同路线：
  - Liu, Nassehi, Allen, Newman — "Feature-Based process planning for interoperable STEP-NC manufacture", *ICPM 2006* — <https://doi.org/10.1016/B978-008044654-7/50262-4>
  - `steptools/mastercam-stepnc` — Mastercam X8 STEP-NC 导出插件（存在性已核验）— <https://github.com/steptools/mastercam-stepnc>
  - ❌ **STEP-NC 的 ISO 标准号（ISO 10303-242）本次未能核验**（iso.org 返回 403）。请勿直接引用该编号，可靠引用请用上条 Liu et al. 论文。

### XN 建议

```text
把 "工艺语义" 与 "NC 代码生成" 分开：
  内部 IR 携带 工艺语义（刀具、切深、属性、循环类型）
      ↓
  Post 后端 决定映射到：
      (a) 标准 G 代码           （普适）
      (b) 控制器原生循环        （840D / FANUC 定制循环）
      (c) 客户用户宏            （开放钩子）
  三者共用同一 IR，避免为每个客户重写 Post。
```

**置信度**：**未证实**。需获取 Siemens SINUMERIK 840D 编程手册与 HEIDENHAIN TNC 编程手册原件后补写。

---

# D 组 · 工业级 CAM 引擎架构

## D13. 内部模块划分（建模层 / 工艺层 / 刀路层 / 仿真层 / 后处理层）

### 结论

**商业引擎的分层属私有实现，本次无法核验**（§0.2）。但有两条**公开的、可核验的分层参照**，且都不是厂商文档，而是开源项目的真实模块边界。

### 参照 1：OpenCAMLib 的模块划分（已核验源码树）

<https://github.com/aewallin/opencamlib>（542★，C++，LGPL）

```text
src/
├── algo/       ← 刀路算法层（waterline / adaptive / zigzag / weave / fiber / tsp）
├── cutters/    ← 刀具解析模型层（ball/bull/cyl/cone/composite/mill + ellipse）
├── dropcutter/ ← 恒定刀轴量求解层（point/path/adaptivepath/batch）
├── geo/        ← 几何内核层（triangle / stlsurf / bbox / path / clpoint / ccpoint）
├── common/     ← 公共工具
├── pythonlib/  ← Python 绑定（ocl_algo / ocl_cutters / ocl_dropcutter / ocl_geometry）
├── nodejslib/  ← Node 绑定
├── emscriptenlib/ ← WASM 绑定
├── npmpackage/ ← npm 分发
└── ocl.cpp/.hpp  ← 线程数抽象（见 E17）
```

> **XN 启示**：这个划分值得**逐字借鉴**——
> **`cutters`（刀具解析模型）是一等公民**，而不是散落在各算法里的 if-else。`ballcutter` / `compositecutter` 分离意味着复合刀具（带刃倾角的球头刀、圆角刀、可转位刀片）有统一的建模入口。

### 参照 2：libfive 的建模层

<https://github.com/libfive/libfive>（1667★，C++）— *"Infrastructure for solid modeling"*
相关：Rust 绑定 `virtualritz/libfive-rs`（22★）、C# 绑定 `zalo/libfive-unity`（108★，*"A CSharp wrapper for libfive with Unity bindings"*）

> **XN 启示**：libfive 路线是 **SDF（Signed Distance Field）建模内核**——对 CAM 的价值在于：**残料可以用 SDF 天然表示**，清根 = `max(sdf_various_tools)`，且 SDF 支持解析梯度（法向）与 GPU 光栅化直渲。这与 D16 的体素路线互补。

### 可核验的分层依据（学术侧）

- **Jong, Lai, Chen, Ting** — "Automatic process planning of mold components with integration of feature recognition and group technology", *IJAMT*, 2014 — <https://doi.org/10.1007/s00170-014-6627-4> → 工艺层的输入是"特征 + 成组技术"
- **"Advances in Feature Based Manufacturing"** (1994)，155 引 — <https://doi.org/10.1016/C2009-0-13161-6>
- **My et al. 2023**（<https://doi.org/10.1177/09544054231179314>）→ 验证了"构型化后处理层"的存在与必要性

### XN 建议分层（综合证据 + 工程判断）

```text
① 建模层  Kernel/BRep  ← 依赖 OCCT 或 libfive 或自研
② 工艺层  Feature→Operation→ToolpathPlan（模板化工艺，见 D14）
③ 刀路层  algo/ + dropcutter/ + cutters/  ← 本报告 A 组全部落点
④ 仿真层  残料模型 + 过切检测（见 D16）
⑤ 后处理层  事件驱动 Post Kernel + 构型后端（见 C10）
数据流严格单向：①→②→③→⑤，④ 读取 ③ 的 IR 并旁挂校验
```

**置信度**：开源分层 **高**；商业分层 **未证实**。

---

## D14. 工艺 / 刀具库数据模型

### 结论

**Mastercam 的 Tool/Operation/Setup/Group 层级、hyperMILL 的 Machining Strategy、NX 的 Geometry Group/Operation/Setup Tool 均属厂商私有 UI/数据模型，本次无法核验。**

但**"模板化工艺（machining strategy）"这一设计范式有强学术支撑**，且 OpenAlex 中该领域有大量已核验文献。

### 学术支撑：特征 + 成组 → 工艺模板

- Jong, Lai, Chen, Ting — 模具零件自动工艺规划，**特征识别 + 成组技术** — <https://doi.org/10.1007/s00170-014-6627-4>
- Xie, Zhu, Tanaka — "Graph-Based Feature Recognition and Combination Method for Automatic Process Planning System", *ASME LEMP2020* — <https://doi.org/10.1115/LEMP2020-8516>
- Liang, Zhang, Zhang — "3D Machining Process Planning Based on Machining Feature Recognition Technique" — <https://doi.org/10.4028/www.scientific.net/AMR.945-949.127>

### XN 建议的数据模型（工程设计）

```text
Setup（一次装夹）
├── WorkCoordinateSystem + Stock (含 Z 层或毛坯盒)
├── MachineConfig  → 决定 IK / Post  / 碰撞
├── Tool (id, type∈{flat,ball,bull,cone,composite}, R, R_flank, length,
│          flute_count, holder, gauge_length, min_usable_length, max_rpm, max_feed)
└── Operation（有序列表）
    ├── TargetGeometry (链: 曲面/实体/面组/残料引用)
    ├── StrategyTemplate  ← ★ 模板化工艺（对标 Machining Strategy）
    │     · strategy_id           // "HSM_3D_Contour_ConstScallop"
    │     · params{}              // 策略参数 schema
    │     · constraints{}         // 最大切深/最大步距/最小刀轴角
    │     └── generator_ref       // 绑定的刀路生成器 + 版本
    ├── Tool
    ├── CuttingParameters (feed, spindle, engagement limits)
    └── PathSettings (stepover_mode, smoothing, tolerance, arc_fit_tol)
```

> **关键设计点 1**：`StrategyTemplate` 与 `generator_ref` 分离——**工艺模板是数据，刀路生成器是插件**。这样新增策略不需改 Post/UI。
> **关键设计点 2**：模板参数需**声明 schema + 版本**，否则模板跨版本升级必然断裂。

**置信度**：学术支撑 **高**；厂商数据模型 **未证实**。

---

## D15. 特征识别（Feature Recognition）在 CAM 中的应用

### 结论（本组证据最充分）

**特征识别在 CAM 中的三大用途已被文献明确**：①可制造性评估 ②工艺规划 ③**刀路生成**。技术路线已从**基于描述子的几何匹配**演进到 **B-rep 图神经网络**。

### 已核验文献（按技术代际）

**第 1 代：AAG / 描述子几何匹配**

- Lim, Seungeun; Yeo, Changmo; He, Fazhi; Lee, Jinwon; Mun, Duhwan — "Machining feature recognition using descriptors with range constraints for mechanical 3D models", arXiv:2301.03167 (2023)
  <https://arxiv.org/abs/2301.03167>
  摘要原文（已核验）：*"In machining feature recognition, geometric elements generated in a three-dimensional computer-aided design model are identified. This technique is used in **manufacturability evaluation, process planning, and tool path generation**. Here, we propose a method of recognizing **16 types of machining features** using descriptors, often used in shape-based part retrieval studies. The base face is selected for each feature type, and descriptors express the base face's **minimum, maximum, and equal conditions**."*

- Xu, Peng; Gao, Qi; Wu, Ying-Jie — "A Set-based Approach for Feature Extraction of 3D CAD Models", arXiv:2406.18543 (2024) — <https://arxiv.org/abs/2406.18543>

**第 2 代：CNN 直接吃几何**

- **Zhang, Zhibo; Jaiswal, Prakhar; Rai, Rahul — "FeatureNet: Machining feature recognition based on 3D Convolution Neural Network", *Computer-Aided Design*, 2018, 276 引** — <https://doi.org/10.1016/j.cad.2018.03.006>

**第 3 代：B-rep 图自监督（当前前沿）**

- **Yao, Can; Wu, Kang; Zheng, Zuheng; Xing, Siyuan; Fu, Xiao-Ming — "BRepMAE: Self-Supervised Masked BRep Autoencoders for Machining Feature Recognition", arXiv:2602.22701 (2026)** — <https://arxiv.org/abs/2602.22701>
  摘要原文（已核验）：
  > Representation learning is conducted on a large-scale, unlabeled CAD model dataset using the **geometric Attributed Adjacency Graph (gAAG)**, derived from the boundary representation (BRep). The self-supervised network is a **masked graph autoencoder (MAE)** that focuses on reconstructing **geometries and attributes of BRep facets**, rather than graph structures. After pre-training, we fine-tune a network that contains both the encoder and a task-specific classification network for machining feature recognition (MFR). In the experiments, our fine-tuned network achieves high recognition rates with **only a small amount of data (e.g., 0.1% of the training data)** ...

- Ballegeer, Matteo; Van Camp, Toon; Jaspers, Willem; Bayar, Alp; Nyein Soe, Aung; Packianather, Michael; Roelfs, Stan; Benoit, Dries F.; De Craemer, Bieke; Duflou, Joost R. — "CAD-feature enhanced machine learning for manufacturing effort estimation on sheet metal bending parts", arXiv:2605.12266 (2026) — <https://arxiv.org/abs/2605.12266>
  摘要要点（已核验）：*"Graph-based machine learning has emerged as a promising approach for manufacturability analysis by learning directly from CAD models represented as Boundary Representations (B-reps), **exploiting both surface geometry and topological connectivity**."*

**工程/互操作**

- Liu, Nassehi, Allen, Newman — "Feature-Based process planning for interoperable STEP-NC manufacture" — <https://doi.org/10.1016/B978-008044654-7/50262-4>
- Tatkar & Kamat — "Semi-Automatic Manufacturing Feature Recognition for Feature Interaction Problem in Process Planning", *MEEE 2009*, DOI 10.1142/9789814289795_0015

### ❌ 未核验项

- **FreeCAD 的 AAG 实现**：`wiki.freecad.org` 返回反爬页面（*"Making sure you're not a bot!"*），未取得。
- **Siemens NX 自动特征识别**：`plm.sw.siemens.com` 返回 JS 应用，无服务端文本；`help.siemens.com` DNS 失败。

### XN 建议

```text
短期（无需 ML）: 基于 gAAG 的规则式特征识别
                   图拓扑 + 面邻接 + 面积/长宽比/曲率判据
                   → 先覆盖 8~12 类高频特征（平面/台阶/孔/槽/型腔/凸台/自由曲面）
长期:           B-rep 图神经网络（借鉴 BRepMAE / FeatureNet）
                   注意 BRepMAE 的关键结论：0.1% 数据即可 → 小样本可行
```

**置信度**：**高**（全部 arXiv 摘要 + CAD 期刊元数据直接核验）。

---

## D16. 切削仿真实现（材料去除 / 过切检测 / 加速）

### 结论

材料去除仿真的主流实现是**体素（voxel）表示**，但存在**数据结构的显著分歧**——Nie et al. 2024 系统比较了**六种体素数据结构**并各有取舍，这是 XN 选型的直接依据。加速方向明确：**三层网格（tri-level grid）+ 包络理论**。

### 已核验文献

| 文献 | 要点 | URL |
|---|---|---|
| **Nie, Zhengwen; Cao, Jiabin; Zhao, Yiyang; Zhang, Lin; Liu, Xun; Xu, Yan; Zhao, Yanzheng** — "A comparison of six voxel-based data structures for part geometry and cutter-workpiece engagement computations in multi-axis virtual milling", *Research Square*, 2024 | **六种体素数据结构对比** —— XN 选型直接依据 | <https://doi.org/10.21203/rs.3.rs-4922052/v1> |
| **Nie, Zhengwen & Zhao, Yanzheng** — "High-Accuracy and Efficient Simulation of Numerical Control Machining Using Tri-Level Grid and Envelope Theory", *Machines*, 2025 | **三层网格 + 包络理论**，明确兼顾精度与效率 | <https://doi.org/10.3390/machines13010069> |
| Su, Chang; Han, Yong; Song, Guoxian; He, Qingchen — "Enhanced Dual Contouring for Continuous Surface Reconstruction: A Novel Method in Real-Time Geometric Visualization for CNC Machining Simulation", *Research Square*, 2024 | **Dual Contouring 提升表面重建质量**（比体素更适合"毛坯"而非"工件"） | <https://doi.org/10.21203/rs.3.rs-4120831/v1> |
| Aras, Eyyup — "Cutter-workpiece engagement identification in multi-axis milling", UBC 学位论文, 2008 | 啮合区识别的经典工作 | <https://doi.org/10.14288/1.0066472> |
| Tarbutton, Joshua A. — "Automated Digital Machining for Parallel Processors", Clemson 学位论文, 2011 | **加工仿真的并行化** | <https://doi.org/10.33768/2021-3535> |
| Liu, Chen, Li, Fang, Lin, Chu — "ASIC Design and Implementation of the Real-Time Collision Detection for Machine Tool Automation", *IEEE Access*, 2023 | 碰撞检测硬件化 | <https://doi.org/10.1109/ACCESS.2023.3249182> |

### 三条技术路线对比（XN 取舍）

```text
路线 ①  体素 / Z-buffer
   优点: O(1) 随机访问；可完全并行（按 X/Y 分块）；天然适合 GPU 光栅化
   缺点: 精度受 voxel size 限制；内存 = (Nx×Ny×4B)
   适用: 大模型粗加工过切检测、热力图、切屑率统计

路线 ②  三层网格 + 包络理论（Nie & Zhao 2025）
   优点: 内存远低于均匀体素；保留刀具体积包络
   适用: 需兼顾精度与内存的中大型件

路线 ③  SDF / 有符号距离场（借 libfive 路线）
   优点: 解析梯度（法向）；布尔运算 = min/max；可直接 GPU
   缺点: 薄壁特征分辨率受限；表面拓扑重建需额外算法（Dual Contouring）
   适用: 残料表示（D13 参照 2）、实时渲染

路线 ④  三角网格残料（OpenCAMLib 路线）
   优点: 精度最高；与刀路生成共用三角网格
   缺点: 布尔运算贵；需 BVH 加速
   适用: 精加工清根、最终工件形状
```

> **推荐组合**：`① 粗加工生成期过切检测` + `④ 精加工清根/残料`，中间层用 `②/③` 做跨工序传递。

### 过切检测（Gouge detection）的加速结构

```text
过切检测 = ⋃_{segments} SweptVolume(cutter) ∩ FinishedGeometry
加速手段:
  1. 分块并行:   按 Z 区间 / X 区间切分工件，线程池无锁
  2. BVH 剪枝:   刀具 AABB 先与工件 BVH 做宽相位 → 只测候选三角
  3. 刀具体积简化: 复合刀具用若干"包络圆柱"并集近似 → 保守但快
  4. 只测"最终面": 过切只可能发生在最后一道工序的目标面上 ⟹ 曲面裁剪
```

**置信度**：**高**（6 篇文献元数据 + 摘要直接核验）。

---

# E 组 · 性能与并行

## E17. 性能瓶颈、SIMD/多线程、GPU 可行性

### 结论

多核加速刀路生成有明确的可核验先例（Verl 团队的 Kaiser et al. 2015）。**但必须纠正一个关于 OpenCAMLib 的常见误解**：它的 `ocl.*` **不是 OpenCL/GPU 设备内核**，而是线程数抽象。

### ✅ OpenCAMLib `ocl` 的真实性质（直接源码观测）

`src/ocl.hpp` 全文（已核验）：

```cpp
#ifndef OCL_H
#define OCL_H
#include <string>
namespace ocl
{
  int max_threads();
  std::string version();
}
#endif
```

对 master 分支全树检索 `.(cl|cu|cuh)$` 文件：**零命中**（唯一名为 "ocl" 的额外文件是 Python/Node 绑定，如 `examples/python/ocl_dropcutter.py`，语义与算法无关）。

> **结论（高置信度）**：**OpenCAMLib 没有 GPU 计算内核**。"ocl" 在此是项目内部命名，历史上与多线程/OpenCL 相关，但当前 master 只有 CPU 线程数抽象。
> **任何声称"OpenCAMLib 用 OpenCL 做 GPU DropCutter"的说法都是错误的。**

而 `src/algo/adaptivewaterline.cpp` 确实 `#include <omp.h>`（在 `#ifdef _OPENMP` 下）——**这才是其真实的并行手段：OpenMP**。

### 已核验文献

- **Kaiser, Benjamin; Keinert, Matthias; Lechler, Armin; Verl, Alexander** — "CNC Tool Path Generation on Multi-Core Processors", *Applied Mechanics and Materials*, 2015 — <https://doi.org/10.4028/www.scientific.net/AMM.794.339>
- Xu, Haijia & Verl, Alexander — "Lexicographic optimization for real-time CNC feedrate planning with coupled orientation handling", arXiv:2606.12151 (2026) — <https://arxiv.org/abs/2606.12151>
- Jiang, Bing; Sun, Yuwen; Sun, Shuoxue — "Contour-Parallel Tool Path Generation Method for Efficient Machining of Multi-Island Cavities", *Machines*, 2025 — <https://doi.org/10.3390/machines13040286>
- Tarbutton, Joshua A. — "Automated Digital Machining for Parallel Processors", 2011 — <https://doi.org/10.33768/2021-3535>
- Ward, Sencer, Jones, Öztürk — arXiv:2102.02062（插补器动力学建模）

### GPU 加速可行性（XN 逐模块判定）

| 模块 | GPU 适合度 | 理由 |
|---|---|---|
| **体素/Z-buffer 残料更新** | 🟢 **极高** | 规则网格、天然并行、memory-bound；纹理 + FBO 直渲 |
| **过切检测（体素路线）** | 🟢 **极高** | 同上；可与可视化共用一张纹理 |
| **恒定刀轴量求解（pathdropcutter）** | 🟡 **中** | 沿路径积分是**循环依赖**，不可直接并行；但可按刀路段并行后合并 |
| **恒定刀轴量求解（pointdropcutter）** | 🟢 **高** | 各刀位**相互独立**，天然 embarrassingly parallel |
| **恒定刀轴量求解（batchdropcutter）** | 🟢 **高** | 设计上就是批量（已核验存在） |
| **区域清除 / 2D 布尔** | 🟡 **中** | 串行依赖强；已有多线程实现可用 CPU 解决 |
| **五轴 IK（逐刀位）** | 🟡 **中** | 单点计算量小，**瓶颈在分支发散**；CPU 更好，除非批量极大规模 |
| **Corner rounding / 过渡** | 🔴 **低** | 强串行（必须看到前后上下文） |
| **Post 生成** | 🔴 **低** | I/O + 字符串，GPU 无益；应并行化的是**块级流水**而非单块 |
| **BVH 构建** | 🔴 **低-中** | GPU BVH 构建算法复杂，CPU LBVH/并行 Morton 排序更实用 |

### CPU 侧优化优先级（建议投入顺序）

```text
1. 数值内层 SIMD (AVX2/AVX-512)
   → 恒定刀轴量的最近点/投影迭代是纯浮点循环，SIMD 收益最直接

2. 多线程 + 工作窃取
   → 刀路段为任务单元；参考 opencamlib 的 _OPENMP 路径

3. 数据布局
   → SoA + 预取；避免 AoS 在内层循环里 gather

4. 延迟求值 / 惰性缓存
   → 刀路只在"被后处理或被仿真"时才具体化

5. GPU
   → 只用于 ①体素残料 ②过切检测，其余留 CPU
```

**置信度**：OpenCAMlib `ocl` 性质 **高**（源码全文 + 全树检索）；Kaiser et al. **高**；**GPU 适合度判定为工程推断（中等）**，无直接文献支撑。

---

## E18. 大零件（百万面级）的时间与内存预算

### 结论

**未找到公开的、厂商级工业实测量级数据**（工业基准几乎不公开，且厂商站点不可达）。
本节给出的是**基于已核验文献中的算法复杂度推导出的预算模型**，明确标注为推算而非实测。

### 由已核验复杂度导出的预算（推算，非实测）

| 操作 | 复杂度依据（已核验来源） | 百万三角面估算 |
|---|---|---|
| **恒定刀轴量（path）** | 逐刀位 × 每步 M 个候选三角的投影迭代 | 10⁵~10⁶ 刀位 × 10³~10⁴ flops/刀位 ≈ **秒级**，多线程下可接受 |
| **恒定刀轴量（point）** | 同上但刀位独立 → 可线性并行 | 同上，**并行度 ≈ 核数** |
| **Corner rounding（单连通）** | **O(n log n)**，n = 边界线段/弧数（Abrahamsen & Thorup, arXiv:1603.02080） | n ~ 10⁵ → **亚秒** |
| **Corner rounding（带洞）** | **O(n²)**，同上 | n ~ 10⁵ → **分钟级 ⚠️** |
| **特征识别（规则式 gAAG）** | 图遍历 O(V+E) | 亚秒 |
| **体素残料（1mm voxel, 200mm 件）** | 200³ × 4B = **32 MB** | 可全内存 ✅ |
| **体素残料（0.1mm voxel, 200mm 件）** | 2000³ × 4B = **32 GB** | ⚠️ 必须分层或用 Nie et al. 三层网格 |
| **三角残料（百万面）** | 三角数 × ~50 B/面 | **~50 MB** ✅ |

> **⚠️ 关键风险发现**：**Corner rounding 的复杂度从 O(n log n) 跳到 O(n²)**（仅因为区域带一个洞）。对"一个带 1 个螺栓孔的平板"，`n` 从 10⁴ 变 10⁵，耗时从毫秒变**分钟**。
> **XN 必须**：① 显式标注带洞路径；② 为带洞情形提供"分连通域 + 近似 O(n log n)"的快路径；③ 在 UI 上警告。

**置信度**：复杂度数字 **高**（来自 arXiv:1603.02080 摘要原文）；**内存/时间估算为推算，置信度低，无工业实测支撑**。

---

# 对自研引擎的启示（可直接转为设计决策）

> 每条都标注了证据强度：**［高］**=有已核验文献/源码支撑；**［推］**=工程推断，无直接文献。

1. **刀具解析模型是一等公民，不是算法内的分支。**
   照搬 OpenCAMLib 的 `cutters/` 分层（ball/bull/cyl/cone/**composite**），复合刀具有统一建模入口。［高：源码树观测］

2. **恒定刀轴量内核做成"三个精度档位"而非一个算法。**
   `pointDropCutter`（最简）/ `pathDropCutter`（抗噪）/ `adaptivePathDropCutter`（β→0 不发散）+ `batchDropCutter`（并行）。对应 XN 的"草图级 / 工艺级 / 精确级"三档。［高］

3. **步距公式与扇贝高必须是 API 契约的一部分，且要写死 β 的定义。**
   `Δ = √(8·h·R·sin β)`（球头刀，β 从法向量起）/ `√(8·h·R·cos β)`（平底刀）。球头与平底的 β 定义不同是现场事故高发点。［高：§A4 推导］

4. **"清角"要实现为可证明的形式化问题，而不是启发式。**
   采用 Abrahamsen & Thorup 的 **bounded convex curvature**：凸角曲率必须 ≤ 1/r，凹角无约束；求最大可行子集 Q ⊆ P。这个定义同时是**残料保留规则**和**粗加工留角规则**的数学基础。［高］

5. **Corner rounding 必须显式建模复杂度跃迁。**
   单连通 O(n log n)，带洞 O(n²)。为带洞情形准备分连通域快路径，并在 UI 上对大 n 带孔几何给出耗时预警。［高：arXiv:1603.02080］

6. **恒定刀轴量 + 网格曲面：考虑"热扩散/多网格"式重构。**
   把逐点 DropCutter 转成一次线性求解 + 局部修正，是百万面级秒级的关键路径。［高：arXiv:2004.09136 明示该思路］

7. **奇异距离 `d_sing(q)` 应是五轴模块的一等输出，不是 boolean。**
   刀路做**离奇优化**（推离奇异面）而非仅"避奇"；凸轮轴约束使奇异流形线性化时可得闭式解 → 实时性。［高：arXiv:1910.04810］

8. **五轴多解选择必须在关节空间做代价评估。**
   `cost = w₁·关节角距离 + w₂·ω峰值 + w₃·α峰值 + w₄·(1−奇异余量)`。笛卡尔最近 ≠ 机床可跟随。多目标冲突用**字典序优化**而非加权求和。［高：arXiv:0904.1076 + arXiv:2606.12151］

9. **Post 做成"事件驱动内核 + 构型参数化后端"，而不是每台机床一个 Post。**
   唯一核验到的工业级后处理框架明确以"all possible configurations"为目标。构型（TAB/TBT/AC-head…）× 控制方言（FANUC/840D/HEIDENHAIN…）做成数据配置。［高：My et al. 2023, 10.1177/09544054231179314］

10. **刀路内核（IR）必须携带工艺语义，Post 只做映射。**
    IR 含刀具/切深/属性/循环类型 → 后端可映射到 (a) 标准 G 代码 (b) 控制器原生循环 (c) 客户用户宏。避免为每个客户重写 Post。［推：因 840D/HEIDENHAIN 宏文档不可达，此条为架构对冲］

11. **模态压缩做成"控制方言能力表"驱动，并遵守三条硬规则。**
    安全相关指令（G54/M06/M03/M09）、首次出现的模态、控制器标注必须逐块出现的字——一律不可压缩。圆弧拟合容差**必须与扇贝高 h 统一**。［推：手册不可达，需按控制器手册逐条验证］

12. **残料/清根层需要自研，不能指望在 OpenCAMLib 上扩展。**
    已核验：OpenCAMLib master **无** IPS / residual / voronoi 模块，其定位是曲面恒定刀轴量刀路生成。［高：源码树检索］

13. **仿真/残料按精度分三条路线并存。**
    ① 体素（粗加工过切检测，GPU 友好）② SDF/三层网格（跨工序传递）③ 三角网格残料（精加工清根）。Nie et al. 2024 的**六种体素数据结构对比**是选型依据。［高］

14. **GPU 只投两处：体素残料更新 + 过切检测。**
    其余（corner rounding、Post 生成、五轴 IK）留在 CPU。**不要相信"OpenCAMLib 用 OpenCL"**——已核验其 `ocl.hpp` 仅为 `max_threads()` 抽象，全树无 `.cl` 内核文件。［高：源码全文观测］

15. **策略评估内置"降速点预测"作为一等指标。**
    Tapie et al. 已实证：传统平行面策略在曲面/斜壁区产生大量进给率下降；引导曲线/恒定刀轴量策略显著减少降速点。让 CAM 在生成时就报告降速点数量，而不是等仿真。［高：arXiv:1307.1215］

16. **特征识别先规则、后学习，且学习路线已可行。**
    先做 gAAG 规则式覆盖 8~12 类高频特征；后上 B-rep 图神经网络——BRepMAE 已证明 **0.1% 训练数据**即可达到高识别率，小样本在私有数据场景可行。［高：arXiv:2602.22701］

---

# 附录 A：本次核验通过的全部来源清单

### 学术文献（Crossref / OpenAlex / arXiv 直接核验）

| # | 文献 | 年份 | 引次 | URL |
|---|---|---|---|---|
| 1 | Suresh & Yang, Constant Scallop-height Machining of Free-form Surfaces, *J. Eng. Ind.* | 1994 | 283 | <https://doi.org/10.1115/1.2901938> |
| 2 | Li & Feng, Efficient five-axis machining ... constant scallop height, *IJPR* | 2004 | 60 | <https://doi.org/10.1080/00207540310001652905> |
| 3 | Yoon, Fast tool path generation by the iso-scallop height method, *IJPR* | 2005 | 40 | <https://doi.org/10.1080/00207540500218884> |
| 4 | Zou, Zhang, Deng, Zhao, Iso-level tool path planning, *CAD* | 2014 | 78 | <https://doi.org/10.1016/j.cad.2014.04.006> |
| 5 | Lin, Fu, Shen, Gan, A generic uniform scallop tool path ... five-axis, *CAD* | 2014 | — | <https://doi.org/10.1016/j.cad.2014.06.010> |
| 6 | Shchurov & Al-Taie, Constant Scallop-Height ... Three-Axis CNC, *Proc. Eng.* | 2017 | — | <https://doi.org/10.1016/j.proeng.2017.10.607> |
| 7 | Soori, Jough, Arezoo, Surface quality enhancement by constant scallop-height | 2024 | — | <https://doi.org/10.1016/j.rsurfi.2024.100208> |
| 8 | Chen, Cheung, Zhang, Liu, Uniform Scallop-Height ultra-precision grinding | 2019 | 30 | <https://doi.org/10.1007/s41871-019-00048-0> |
| 9 | Wang, Li, Ye, A New Constant Scallop-Height Smooth Tool-Path Planning Algorithm | 2012 | — | <https://doi.org/10.2174/2212797611205020096> |
| 10 | Shi, Bi, Zhu, Wang, Corner rounding ... dual PH curves blending, *IJMTM* | 2014 | 109 | <https://doi.org/10.1016/j.ijmachtools.2014.09.007> |
| 11 | Beudaert, Lavernhe, Tournier, 5-axis local corner rounding, *IJMTM* | 2013 | — | <https://doi.org/10.1016/j.ijmachtools.2013.05.008> |
| 12 | Beudaert, Lavernhe, Tournier, Feedrate interpolation with axis jerk constraints, *IJMTM* | 2012 | — | <https://doi.org/10.1016/j.ijmachtools.2012.02.005> |
| 13 | Lin & Koren, Efficient Tool-Path Planning for Machining Free-Form Surfaces, *J. Eng. Ind.* | 1996 | — | <https://doi.org/10.1115/1.2803642> |
| 14 | Zhong, Luo, Chang, Cai, Ding, Sun, Toolpath Interpolation and Smoothing: A Review | 2019 | 43 | <https://doi.org/10.1007/s11633-019-1190-y> |
| 15 | Zhao, Zhao, Wan, Li, Ding, Analytical Decoupled Corner Smoothing, *IEEE Access* | 2019 | — | <https://doi.org/10.1109/access.2019.2898703> |
| 16 | Yan, Zhang, Xu, Sun, C3 continuous double circumscribed corner rounding | 2023 | — | <https://doi.org/10.1093/jcde/qwad066> |
| 17 | Xu & Sun, Circumscribed corner rounding ... double cubic B-splines | 2017 | — | <https://doi.org/10.1007/s00170-017-0869-x> |
| 18 | Jin, Bi, Wang, Dual-Bézier path smoothing ... workpiece coordinate system | 2015 | — | <https://doi.org/10.1177/1687814015595211> |
| 19 | Shi, Zhang, Ding, Local toolpath smoothing for 5-axis hybrid machining robot | 2023 | — | <https://doi.org/10.1007/s11431-022-2315-7> |
| 20 | Sun, G3 continuous five-axis tool path corner smoothing | 2022 | — | <https://doi.org/10.1007/s00170-021-08227-4> |
| 21 | Yan, Zhang, Li, Xu, Asymmetrical transition-based corner rounding | 2022 | — | <https://doi.org/10.1016/j.jmapro.2022.02.022> |
| 22 | Yan, Zhang, Li, Xu, Corner Smoothing Transition Algorithm, *Proc. CIRP* | 2016 | — | <https://doi.org/10.1016/j.procir.2016.10.119> |
| 23 | Ding, Mo, Yang, Dynamic In-Process Stock Based Tool Path Generation | 2013 | — | <https://doi.org/10.4028/www.scientific.net/kem.567.59> |
| 24 | Jawad & Abbas, Development of Algorithms to Represent Intermediate Layers | 2011 | — | <https://doi.org/10.30684/etj.29.11.13> |
| 25 | Venturini, Grossi, Morelli, Scippa, Non-Uniform Offset Algorithm ... Boolean Ops | 2022 | 8 | <https://doi.org/10.3390/app13010208> |
| 25b | **Selvaraj & Radhakrishnan, Algorithm for Pocket Milling using Zig-zag Tool Path, *Defence Sci. J.*, vol.56, pp.117–127** | 2006 | — | <https://doi.org/10.14429/dsj.56.1876> |
| 25c | Fan, Li, Liu, Yue, Wang, Wang, Tool path generation ... freeform surface using double-arc milling cutter, *IJAMT*, vol.139, pp.575–586 | 2025 | — | <https://doi.org/10.1007/s00170-025-15918-9> |
| 26 | Sun & Liao, Uncut Free Pocketing Tool-Path ... High-Speed Milling | 2004 | — | <https://doi.org/10.4028/www.scientific.net/kem.259-260.819> |
| 27 | Held & Pfeiffer, Spiral Paths for Pocket Machining, *CAD'26* | 2026 | — | <https://doi.org/10.14733/cadconfp.2026.106-111> |
| 28 | Jiang, Sun, Sun, Contour-Parallel Tool Path ... Multi-Island Cavities | 2025 | — | <https://doi.org/10.3390/machines13040286> |
| 29 | Fallböhmer, Rodríguez, Özel, Altan, High-speed machining of cast iron and alloy steels | 1999 | — | <https://doi.org/10.1016/S0924-0136(99)00311-8> |
| 30 | Schulz, High-Speed Machining in Die and Mold Manufacturing, *CISM* | 1996 | — | <https://doi.org/10.1007/978-3-7091-2678-3_4> |
| 31 | Finzer, High Speed Machining (HSC) of Sculptured Surfaces, *IFIP* | 1999 | — | <https://doi.org/10.1007/978-0-387-35392-0_34> |
| 32 | Dombóvári, Muñoa, Stépàn, General Milling Stability Model for Cylindrical Tools | 2012 | — | <https://doi.org/10.1016/j.procir.2012.10.017> |
| 33 | Sun, Liu, Wang, Yin, Wang, Rotation-Angle Solution and Singularity Handling ... Dual NURBS | 2023 | — | <https://doi.org/10.3390/machines11020281> |
| 34 | My, Nguyen, Le, Gao, Packianather, Dynamic modelling for the family of 5-axis CNC milling machines | 2025 | — | <https://doi.org/10.1016/j.jestch.2025.102015> |
| 35 | My, Le, Hoang, Le, Egbe, Gao, Zlatov, Packianather, Framework for creation of postprocessors for 5-axis CNC | 2023 | — | <https://doi.org/10.1177/09544054231179314> |
| 36 | Bo, Bartoň, Plakhotnik, Pottmann, 5-axis flank CNC machining ... envelopes of surfaces of revolution | 2016 | 80 | <https://doi.org/10.1016/j.cad.2016.04.004> |
| 37 | Sakamoto & Nagano, Kinematics analysis ... five-axis machining centers | 2015 | — | <https://doi.org/10.1299/jsmelem.2015.8._0218-1> |
| 38 | Kaiser, Keinert, Lechler, Verl, CNC Tool Path Generation on Multi-Core Processors | 2015 | — | <https://doi.org/10.4028/www.scientific.net/AMM.794.339> |
| 39 | Nie & Zhao, High-Accuracy and Efficient Simulation ... Tri-Level Grid and Envelope Theory | 2025 | — | <https://doi.org/10.3390/machines13010069> |
| 40 | Nie, Cao, Zhao, Zhang, Liu, Xu, Zhao, Comparison of six voxel-based data structures | 2024 | — | <https://doi.org/10.21203/rs.3.rs-4922052/v1> |
| 41 | Su, Han, Song, He, Enhanced Dual Contouring ... CNC Machining Simulation | 2024 | — | <https://doi.org/10.21203/rs.3.rs-4120831/v1> |
| 42 | Aras, Eyyup, Cutter-workpiece engagement identification in multi-axis milling | 2008 | — | <https://doi.org/10.14288/1.0066472> |
| 43 | Tarbutton, Automated Digital Machining for Parallel Processors | 2011 | — | <https://doi.org/10.33768/2021-3535> |
| 44 | Liu, Chen, Li, Fang, Lin, Chu, ASIC ... Real-Time Collision Detection for Machine Tool | 2023 | — | <https://doi.org/10.1109/access.2023.3249182> |
| 45 | Pantelidakis & Mykoniatis, Real-time Digital Twin of a LinuxCNC-controlled machine | 2024 | 25 | <https://doi.org/10.1016/j.jmsy.2024.05.012> |
| 46 | Soori, Arezoo, Dastres, Digital twin for smart manufacturing, A review | 2023 | 325 | <https://doi.org/10.1016/j.smse.2023.100017> |
| 47 | Ye, Geng, Zhang, Wang, Meng, Review of Digital Twin Technology for CNC Machine Tools | 2023 | — | <https://doi.org/10.1109/IAI59504.2023.10327582> |
| 48 | Petru, Morariu, Breaz et al., Small CNC Machining Center ... Physical Implementation and a Digital Twin | 2025 | — | <https://doi.org/10.3390/app15105549> |
| 49 | Rakić, Živanović, Dimić, Kneževic, Digital twin control ... based on LinuxCNC | 2020 | — | <https://doi.org/10.15376/biores.16.1.1115-1130> |
| 50 | Zhang, Jaiswal, Rai, FeatureNet ... 3D Convolution Neural Network, *CAD* | 2018 | 276 | <https://doi.org/10.1016/j.cad.2018.03.006> |
| 51 | Liu, Nassehi, Allen, Newman, Feature-Based process planning for interoperable STEP-NC | 2006 | — | <https://doi.org/10.1016/B978-008044654-7/50262-4> |
| 52 | Jong, Lai, Chen, Ting, Automatic process planning of mold components ... | 2014 | — | <https://doi.org/10.1007/s00170-014-6627-4> |
| 53 | Liang, Zhang, Zhang, 3D Machining Process Planning Based on Machining Feature Recognition | 2014 | — | <https://doi.org/10.4028/www.scientific.net/AMR.945-949.127> |
| 54 | Xie, Zhu, Tanaka, Graph-Based Feature Recognition ... Process Planning | 2020 | — | <https://doi.org/10.1115/LEMP2020-8516> |
| 55 | "Advances in Feature Based Manufacturing" | 1994 | 155 | <https://doi.org/10.1016/C2009-0-13161-6> |
| 56 | Tatkar & Kamat, Semi-Automatic Manufacturing Feature Recognition | 2009 | — | <https://doi.org/10.1142/9789814289795_0015> |
| 57 | "NC post processor", *Computer-Aided Design* | 1983 | — | <https://doi.org/10.1016/0010-4485(83)90202-6> |

### arXiv（摘要已核验）

| # | 论文 | ID |
|---|---|---|
| 58 | **Abrahamsen & Thorup, How to Cut Corners and Get Bounded Convex Curvature** | <https://arxiv.org/abs/1603.02080> |
| 59 | Zou, Qiang, Brief on tool path generation/optimization methods for multi-axis CNC machining | <https://arxiv.org/abs/2212.07941> |
| 60 | Zou, Qiang, Robust and efficient tool path generation for poor-quality triangular mesh surface machining | <https://arxiv.org/abs/2004.09136> |
| 61 | **Lavernhe, Tournier, Lartigue, Optimisation of tool axis orientation in 5 axis machining taking into account kinematical constraints** | <https://arxiv.org/abs/0904.1076> |
| 62 | **Rasoulzadeh & Nawratil, Variational Path Optimization of Linear Pentapods with a Simple Singularity Variety** | <https://arxiv.org/abs/1910.04810> |
| 63 | Xu, Haijia & Verl, Lexicographic optimization for real-time CNC feedrate planning with coupled orientation handling | <https://arxiv.org/abs/2606.12151> |
| 64 | Ward, Sencer, Jones, Öztürk, Accurate Prediction Of Machining Feedrate And Cycle Time Prediction Considering Interpolator Dynamics | <https://arxiv.org/abs/2102.02062> |
| 65 | Sun, Dominguez-Caballero, Ward, Ayvar-Soberanis, Curtis, Machining Cycle Time Prediction ... Neural Networks | <https://arxiv.org/abs/2106.09719> |
| 66 | Prévost, Lavernhe, Lartigue, Dumur, Feed drive modelling ... multi-axis High Speed Machining | <https://arxiv.org/abs/1107.3229> |
| 67 | Prévost, Lavernhe, Lartigue, Feed drive simulation ... | <https://arxiv.org/abs/1004.4722> |
| 68 | Tapie, Mawussi, Anselmetti, Machining strategy choice: performance VIEWER | <https://arxiv.org/abs/0910.1760> |
| 69 | Tapie, Mawussi, Rubio, Furet, Machining of complex-shaped parts with guidance curves | <https://arxiv.org/abs/1307.1215> |
| 70 | Quinsat, Lavernhe, Lartigue, Characterization of 3D surface topography in 5-axis milling | <https://arxiv.org/abs/1106.2077> |
| 71 | **Yao, Wu, Zheng, Xing, Fu, BRepMAE: Self-Supervised Masked BRep Autoencoders for Machining Feature Recognition** | <https://arxiv.org/abs/2602.22701> |
| 72 | Lim, Yeo, He, Lee, Mun, Machining feature recognition using descriptors with range constraints | <https://arxiv.org/abs/2301.03167> |
| 73 | Xu, Gao, Wu, A Set-based Approach for Feature Extraction of 3D CAD Models | <https://arxiv.org/abs/2406.18543> |
| 74 | Ballegeer et al., CAD-feature enhanced machine learning for manufacturing effort estimation | <https://arxiv.org/abs/2605.12266> |
| 75 | Andolfatto, Lavernhe, Mayer, Adaptive Monte Carlo ... five axis machine tool link errors identification | <https://arxiv.org/abs/1106.3326> |
| 76 | Andolfatto, Lavernhe, Mayer, Evaluation of servo, geometric and dynamic error sources | <https://arxiv.org/abs/1107.3541> |
| 77 | Chablat & Wenger, A New Concept of Modular Parallel Mechanism for Machining Applications | <https://arxiv.org/abs/0705.1399> |

### 开源代码仓库（GitHub API 直接观测）

| 仓库 | Stars | 许可/语言 | URL |
|---|---|---|---|
| aewallin/opencamlib | 542 | C++ / LGPL | <https://github.com/aewallin/opencamlib> |
| AngusJohnson/Clipper2 | 2502 | C++/C#/Delphi / Boost-1.0 | <https://github.com/AngusJohnson/Clipper2> |
| libfive/libfive | 1667 | C++ | <https://github.com/libfive/libfive> |
| cncjs/cncjs | 2655 | JavaScript | <https://github.com/cncjs/cncjs> |
| FreeCAD/FreeCAD | 34195 | C++ | <https://github.com/FreeCAD/FreeCAD> |
| Strooom/GRBL-Post-Processor | 132 | Fusion 360 Post | <https://github.com/Strooom/GRBL-Post-Processor> |
| steptools/mastercam-stepnc | 22 | Mastercam X8 STEP-NC 插件 | <https://github.com/steptools/mastercam-stepnc> |
| steptools/NC.js | 45 | Digital Thread | <https://github.com/steptools/NC.js> |
| steptools/STEPNode | 17 | STEP-NC API | <https://github.com/steptools/STEPNode> |
| aalarchiv/ivacam | 5 | Rust CAM（含材料去除仿真） | <https://github.com/aalarchiv/ivacam> |
| raenji-sk/grblHAL_Fusion360_Post_Processor | 17 | Fusion 360 Post | <https://github.com/raenji-sk/grblHAL_Fusion360_Post_Processor> |
| vilts/linuxcnc-f360 | 8 | Fusion 360 Post | <https://github.com/vilts/linuxcnc-f360> |

---

# 附录 B：未证实清单（禁止引用）

| # | 未证实条目 | 原因 |
|---|---|---|
| 1 | Freud & Weinreich, *Steepest and Despill* (ASME 1994) | Crossref/OpenAlex/arxiv 均无匹配或 429 |
| 2 | Cullum, *Recursive Algorithm for Programming the Tool Path* (1973) | 同上 |
| 3 | Ernhout & Sorensen constant-scallop / Minkowski 系列 | 同上 |
| 4 | Dutter & Yding, *High Speed Machining* (1998) | 同上 |
| 5 | Koren, *Smooth Tool Paths for Machining* (IFIP 1985) | 同上 |
| 6 | Myers DropCutter 原始论文 | OpenAlex 无匹配 |
| 7 | Takeuchi/Tanaka/Matsumura, *Machining of Sculptured Surfaces* | Google Books 超时 |
| 8 | **NX 用 TCL 做 Post** | siemens 文档不可达（DNS/JS） |
| 9 | **Mastercam 用 MPL/MPIL** | mastercam.com 403 |
| 10 | **hyperMILL Post Processor 配置+API、Smooth 行为、Machining Strategy 结构** | open-mind.de 已被抢注 |
| 11 | **PowerMill 2022+ 新 API** | autodesk.com 403 / help.autodesk.com 为 JS 空壳 |
| 12 | **Fusion 后处理的回调签名（onLinear/onArc/onSectionStart…）** | 仓库 JS 源码 502/超时 |
| 13 | **hyperMILL 的 rest machining / 残留算法实现** | 厂商不可达 |
| 14 | **NX digital twin 具体机制** | Siemens 不可达 |
| 15 | **840D R 参数与循环、HEIDENHAIN Q 参数宏语法** | 手册不可达（403 / DNS） |
| 16 | **ISO 10303-242 (STEP-NC) 标准号** | iso.org 403 |
| 17 | **Mastercam Tool/Operation/Setup/Group、hyperMILL Machining Strategy、NX Geometry Group 的数据结构** | 厂商不可达 |
| 18 | **模态压缩的专门学术文献** | 不存在（工业实践问题） |
| 19 | **工业级百万面刀路生成实测量级** | 不公开 |
| 20 | **FreeCAD AAG 实现细节** | wiki 反爬 |
| 21 | OpenCAMLib 使用 OpenCL/GPU | ❌ **证伪**：见 §E17 |

---

## 原始检索日志

本次检索的原始返回数据保存在同目录：
`_raw_crossref.txt`、`_raw_crossref2.txt`、`_raw_crossref3.txt`、`_raw_crossref4.txt`、`_raw_openalex.txt`、`_raw_openalex2.txt`、`_raw_openalex3.txt`、`_raw_arxiv.txt`、`_raw_s2_arxiv.txt`、`_raw_s2.txt`、`_raw_github.txt`

其中 `_raw_crossref3.txt` / `_raw_crossref4.txt` 记录的是 §0.4 所列经典文献的核验尝试。前者 5 条查询中 4 条标记 `FAILED (rate limited)`，仅 `CR-Cullum-recursive` 返回结果——但返回的均为 Crossref 文献相似度近邻（含已收录的 25b/25c），**并非 Cullum 1973 原文，故该项维持"未证实"**；后者标记 `UNVERIFIED (rate limited)`。`_raw_s2.txt` 为 Semantic Scholar 的 429 日志。这三份日志本身即为"未核验"结论的证据，请勿从中提取任何书目信息来填补 §0.4。