# XN — 工业级自研 CAM 加工引擎

XN 是以 Mastercam / Siemens NX CAM / hyperMILL / PowerMill / RhinoCAM 为对标对象的
**工业级 CAM 加工引擎内核**（C++20），为生产级 CAM 上层系统提供加工智能底座。
**契约期已结束**（63 个公共头 / 1296 条 ABI 契约冻结并通过交叉校验），现处**实现期**：
L0–L3 已落地，L4–L8 实现推进中，L9–L12 待开工。

> **开工前必读**：[`AGENTS.md`](AGENTS.md) —— 本仓库的常驻工作规约
> （常驻开发协议、工程铁律、代码规范、目录归属、构建门禁命令、提交纪律、禁止事项）。

## 与 XK 的关系（一句话）

**几何由 XK 提供，加工由 XN 提供**。XN 对 XK 单向依赖，XK 对 XN 零感知；
XN 不重造 B-Rep、布尔、偏移、网格化与 BVH（详见 `txt/XN/00_总纲与架构设计.md §2`）。

## 定位与设计哲学

| # | 原则 |
|---|---|
| **P1** | **刀路中间表示（IR）唯一化**——所有策略只产出同一条 Move 流，后处理/仿真/工时只消费 IR |
| **P2** | **刀轨点与机床运动分离**——刀轨（工件系刀尖+刀轴）与关节角由 IK 一次分离，一条刀轨可复用多台机床 |
| **P3** | **机制进核心，语义交上层**——内核给残料模型、回滚、录制、事件；工序编排与选刀决策归上层 |
| **P4** | **错误码 API，核心零异常**（`-fno-exceptions` 编译期强制） |
| **P5** | **接口先行（API-First）**——公共头冻结后实现，ABI 快照门禁守护 |
| **P6** | **确定性优先于速度**——并行结果与串行**逐位一致** |
| **P7** | **残料是一等实体**——跨工序累积状态，是清根与半精留量的共同底座 |

## 分层架构（L0–L11）

```
L11 Plan      工艺规划：模板库 / 工序编排 / 批处理            [Component]
L10 Post      后处理：Move→NC 状态机 / 方言 / 模态压缩 / 宏    [可选 Lua]
L9  Sim       仿真：毛坯去除 / Gouge 过切 / 碰撞 / 工时
L8  IK        运动学：FK / IK / 奇异 / 限位 / 解选择
L7  Motion    运动合成：Move IR / 进退刀 / 光顺 / 连刀         ← 架构枢纽
L6  Strategy  刀路策略库：等高/区域清除/流线/摆线/清根/侧铣/5轴 [Component]
L5  Setup     工艺建模：毛坯/夹具/Setup/Group/Operation/残料模型
L4  GeomPrep  几何准备：去特征 / 缝合 / 简化 / 加工基准面 / 毛坯
L3  Machine   机床模型：运动链 / 行程 / 主轴 / 刀库 / 坐标 / 夹具
L2  Tool      刀具库：几何 / 齿形 / 材料 / 磨损 / 刀柄
L1  Math      CAM 数学：包络 / 螺旋 / 摆线 / 刀轴向量场 / 速度链
L0  Core      状态码 / 句柄 / Arena / 诊断 / 线程 / 宿主回调
```

依赖方向**只允许向下**（depscan 门禁强制），且层号在**构建拓扑**上被 CMake
target 实体化——非法依赖会同时被链接顺序与门禁挡住。

## 架构枢纽：`XnMove`（刀路 IR）

```
策略（前端 L6）──▶ Move IR（中端 L7）──▶ 后处理（后端 L10）
                          ├──▶ IK（L8，机床解）
                          └──▶ 仿真（L9，闭环回写残料模型）
```

对标 LLVM 三段式。收益：新增策略不动后处理与仿真；更换机床不重算刀路；
后处理缺陷可单独回归；刀路可导出可 diff。详见 `include/XN/Motion/Toolpath.h`。

## 构建

要求：CMake ≥ 3.20、支持 C++20 的编译器、Python 3（门禁脚本）、XK（几何来源）。

```bash
cmake --preset dev            # 日常构建 → build/
cmake --build build -j        # 编译
ctest --preset dev            # 测试 + 门禁全跑
```

| 预设 | 构型 | 说明 |
|---|---|---|
| `dev` | `-O1` + 断言 | 日常构建（默认） |
| `debug` | `-O0 -g` | 断言全开 |
| `release` | **`-O3` + LTO** | **G6 性能门禁的唯一有效构型** |
| `asan` / `ubsan` / `tsan` | 三种消毒器 | **仅 Linux**（见下方警告） |
| `fuzz` | libFuzzer + ASan | 仅 clang |

离线环境可 `-DXN_WITH_XK=OFF`；未链接 XK 时 L2 以上层缺几何来源，
**如实报告而非静默跳过**。

> ⚠️ **消毒器仅在 Linux 可用**：宿主 MinGW/MSYS2 不提供 `libasan`，
> 故 Windows 侧只能跑 `dev`/`ubsan`，**ASan 须在 CI 的 ubuntu 上跑**。
> `cmake/XNPlatform.cmake` 会对消毒器做**链接探测**，探测失败即配置期硬失败——
> 这是为了杜绝"预设配上了但消毒器没生效"的假绿。

## 门禁

**已实现（当前实跑，四项必须 0 违规）**：

| 门禁 | 内容 | 脚本 |
|---|---|---|
| G1 构建 | CMake `-Werror` 零告警（gcc/clang 双矩阵） | — |
| G2 测试 | ctest + 自研 Runner；断言总数只增不减，是进度事实源 | `tests/Framework` |
| G3 lint | 命名/行宽/裸 new-delete/异常关键字/盒式头/Doxygen 覆盖率 100% | `tools/lint.py` |
| G4 结构 | 依赖只向下 + 盒式头字段与形状 + 扇出 + include 守卫 | `tools/depscan.py`、`tools/plancheck.py` |
| G5 ABI | 公共头签名/枚举快照冻结，漂移即红 | `tools/abi.py` |
| 契约测试 | 枚举完整性 / 结构布局 / 宏语义 / 段映射；用**不带 default 的穷尽 switch** 做编译期自动发现 | `tests/Contract` |
| 常驻守望 | 常驻进程轮跑构建+门禁，缺陷按 (失败步骤, 错误特征) 去重记账 | `tools/xn_watch.py` |

**其余门禁的实现状态**（★ 表内四行曾标注「未实现」，**已于 2026-10-22 按工具自测与 ctest 注册情况订正**——`tools/benchgate.py`、`tools/ncsyntax.py`、`tools/ghostapi.py`、`tools/deadopts.py` **均已实现并注册为门禁**；**G7 仍在规划中**）：

| 门禁 | 内容 | 状态 |
|---|---|---|
| G6 性能 | `release` 预设下 `xn_bench` 比对基线，回退 >15% 判红，多次采样取 min | `tools/benchgate.py` **已实现**（自测 13 组）｜**基线已接线**（`docs/BENCH/baseline-medium.json`，见台账 D-219）｜⚠ **Post 路径确有回退**（**确定性口径**：指令 **+11.9%**／分支 **+25.3%**，见台账 D-220）⇒ **性能债待还，不重拍基线糊绿**；⚠ **门禁的绝对判定在共享开发机上不可靠**（基线采集于高负载时段 ⇒ 今天复测**未修**的 HEAD 判 PASS）⇒ ⇒ **G6 只应在专用 CI 机作闸门**（台账 D-220 ⑧） |
| G7 内存 | 消毒器链接探测 + CI `sanitize` job，**检出报告即失败** | 探测已实现，CI job 待建 |
| G8 NC 语义 | 对 NC **产物**二次解析——块结构/模态闭合/坐标字格式/圆弧 IJK/子程序配对；并比对**模态压缩前后语义等价** | `tools/ncsyntax.py` **已实现**（自测 10 组）｜已接 **NC 产物**真判 |
| 幽灵 API | 公共头有声明、`src/` 无实现者；核心层**新增**即红 | `tools/ghostapi.py` **已实现**（自测 12/12） |
| 死选项 | 形参/选项"写了从不读"；新增即红 | `tools/deadopts.py` **已实现**（自测夹具 2026-10-22 修正，见台账 D-215） |

> **G8 是本引擎特有的一条**：模态压缩、块合并、圆弧拟合都是"改写程序"的变换，
> 每一处都可能产生**语法合法但语义错误**的 NC。传统 C++ 门禁看的是源码，
> 查不出产物问题——必须对产物做二次解析验证。

## 目录结构

```
include/XN/       公共契约头（API-First，ABI 冻结；G5 门禁）
├── Core/         L0  Status Handle Mem Diag
├── Math/         L1  Pos
├── Tool/         L2  Tool
├── Machine/      L3  Machine
├── Setup/        L5  Setup
├── Strategy/     L6  Strategy
├── Motion/       L7  Toolpath  ← 架构枢纽
├── IK/           L8  IK
├── Sim/          L9  Sim
└── Post/         L10 Post
src/              实现层（骨架期部分为桩，标注 XN_NOT_IMPLEMENTED）
tests/            Framework · Unit · Integration · Contract · Fuzz · Golden
bench/            性能基准（见 txt/XN/13）
tools/            abi / depscan / plancheck / lint / benchgate / ncsyntax 门禁
cmake/            XNPlatform（平台假设审计）· XNGates（门禁注册）
docs/ABI/         ABI 快照（随 minor 版本入库）
docs/BENCH/       性能基线
txt/XN/           设计事实源（00–22 篇）
```

## 文档索引

| # | 文档 |
|---|---|
| 00 | 总纲与架构设计（设计哲学 P1–P7、ADR-1~10、超越点） |
| 01 / 17 | 工程与代码规范 / C++ 编码规范 |
| 02 | 全景交付规划（M0–M8 里程碑、W1–W12 工作流、任务台账） |
| 03–12 | 子系统设计（数学 / 几何准备 / 刀具机床 / 工艺建模 / 策略 / IR 与运动合成 / 五轴运动学 / 仿真 / 后处理 / 工艺规划） |
| 13 / 14 / 16 | 性能基准与验收 / 功能覆盖矩阵 / 测试规范 |
| 20 / 21 | 接口先行与头文件冻结计划 / 模块归属与边界评审 |
| 22 | 商业 CAM 功能族覆盖对照 |
| 23 | **项目决策记录**（D-01 ~ D-47；跨组裁决与实测证据） |
| — | **XK 接入 XN 可行性评估**（`docs/XK接入评估.md`）：38 个几何阻塞点全量分档 + 7 阶段接入路线 |

## 几何内核接入（XK）

XN 的几何能力由同族内核 **XK** 提供，XN 单向依赖 XK。**当前尚未接入**——
全树以 `-DXN_WITH_XK=OFF` 构建，38 个 `XN_NOT_IMPLEMENTED` 返回点
（35 个公共入口）标明了"哪一块还缺几何"。

- **接入路线**（7 阶段，关键路径 6 段，峰值并行度 6 组）见
  `docs/XK接入评估.md` 与 `txt/XN/23_项目决策记录.md` 的 **D-47**。
- **`-DXN_WITH_XK=ON` 不会静默降级**：找不到 XK 时配置**直接失败**
  （D-45）——构建成功却无几何，是最坏的失败模式。
- **确定性前提**：XK 自身须设 `-ffp-contract=off`（D-46）——
  XK 是独立静态库，XN 侧的编译旗**管不到 XK 的 TU**。

## License

Apache-2.0（**私用**）。