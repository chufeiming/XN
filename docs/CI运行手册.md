# XN CI 运行手册

> 适用范围：XN 工业级 CAM 引擎内核（本仓）的**构建 + 单测 + 全部门禁**的可复现作业定义。
> 配套脚本：**`tools/ci/xn_ci.sh`**（随仓库走的纯 bash 脚本，不依赖任何 CI 服务）。
> 最后校订：2026-10-23。

---

## 0. 先说现状（事实，不含推测）

| 事实 | 实测依据 |
|---|---|
| 本仓**当前没有远端 CI 服务接线** | 树内**不存在** `.github/`、`.gitlab-ci.yml`、`Jenkinsfile`、`.circleci/`、`azure-pipelines.yml`、`.travis.yml` 中的任何一个（`find` 全树无命中） |
| git 侧存在一个名为 `origin` 的远端 | `git remote -v` 可见；但**没有任何 CI 作业接线到它** |
| 门禁此前**全靠人在本机手工跑** | `cmake/XNGates.cmake` 注册了门禁项，但**没有任何东西会自动去跑它们** |
| ⇒ 性能回归防护现状**等于无防护** | 任何一次提交都能悄悄把门禁基线拖坏，而没人会发现 |

⇒ 本手册的第一要务是把「跑什么、怎么判、怎么复跑」固定下来；
**接不接远端 CI 服务、什么时候跑，由人决定**（见第 7 章的绑定方案，本章不假定任何远端已存在）。

---

## 1. 一条命令跑完全部

```bash
# 通用机档（默认）：任何 Linux 机都能跑，要求全绿
tools/ci/xn_ci.sh

# 专用机档：普通机上会把性能项显式跳过并说明原因（绝不假红）
tools/ci/xn_ci.sh --tier perf

# 专用机档 + 声明本机就是专用性能机：真跑性能门禁
tools/ci/xn_ci.sh --tier perf --perf-machine
```

脚本自带 `--help`。常用参数：

| 参数 | 作用 | 默认值 |
|---|---|---|
| `--tier generic\|perf` | 作业档位（见第 3 章） | `generic` |
| `--perf-machine` | 声明「本机**就是**专用性能机」 | 关（关 ⇒ 性能项 SKIP） |
| `--require-perf` | 性能项**没被评估**就判红（专用机流水线用） | 关 |
| `--source-dir DIR` | 要构建/测试的源码树 | 本脚本上面两层的仓库根 |
| `--build-dir DIR` | **隔离的**构建目录 | `${TMPDIR:-/tmp}/xn_ci_<tier>` |
| `--log-dir DIR` | 日志留存目录 | `<build-dir>/ci-logs` |
| `--build-type NAME` | `CMAKE_BUILD_TYPE` | `generic` → `Dev`；`perf --perf-machine` → `Release` |
| `--jobs N` | 门禁并行度 / ctest 并行度 | `4` |
| `--clean` | 开工前删掉构建目录（幂等重跑） | 关 |

**退出码（机器可读）**：

| 退出码 | 含义 | 对应 `CI_VERDICT=` |
|---|---|---|
| `0` | 全绿 | `PASS` |
| `1` | 有项判红 | `FAIL` |
| `2` | 有项**无法判定**（**不是绿**） | `INDETERMINATE` |
| `64` | 用法错误 / 前置条件不满足（脚本自己没能开工） | — |

---

## 2. 判定行契约（本仓的判定纪律）

脚本的**结论行**一律是 `UPPER_KEY=VALUE`，一行一个，便于机器逐行取：

```
CONFIGURE_RC=0
BUILD_RC=0
XN_TESTS_RC=0
GATE_lint_RC=0
GATE_lint_STATUS=PASS
GATE_bench_RC=SKIP
GATE_bench_STATUS=SKIP
GATE_bench_REASON=build_type_mismatch
GATE_bench_DETAIL=dev_vs_release
CTEST_RC=0
CI_VERDICT=PASS
CI_EXIT_CODE=0
```

**`XXX_RC=` 的取值有三种，含义互斥**：

| 取值 | 含义 |
|---|---|
| 非负整数 | 该项**真的跑了**，值是**它自己的退出码** |
| `SKIP` | 该项**没有跑**，且**这是预期的**（注册条件不满足 / 不在本档位的评估范围） |
| `MISSING` | 该项**没有跑**，且**这本身就是问题**：无条件注册的门禁没出现，或条件满足却没产出 ctest 项 |

**`XXX_STATUS=` 与判定结论**：

| `STATUS` | 含义 |
|---|---|
| `PASS` | 该项通过 |
| `FAIL` | 该项判红（`CI_VERDICT=FAIL`） |
| `INDETERMINATE` | 该项**无法判定**——**既不当绿、也不当红** |
| `SKIP` | 该项未评估，且未评估是预期行为 |

**为什么要有 `INDETERMINATE`**：性能门禁的退出码是**分层语义**的——
`0` 通过 / `1` 性能回退 / `2` 用法或参数错 / `3` 不可判定（采样不足、缺 CPU 数据）/ `4` 口径不符拒绝判定。
后两种**工具自己就写明「不是判绿」** ⇒ 脚本把它们记为 `INDETERMINATE`，
总判定行变成 `CI_VERDICT=INDETERMINATE`、退出码 `2` ⇒ **既不会假绿，也不会假红**。

**汇总行**（末尾）：

```
CI_TOTAL_ITEMS=27
CI_EVALUATED_ITEMS=28
CI_FAILED_ITEMS=xn_gate_abi
CI_INDETERMINATE_ITEMS=
CI_SKIPPED_ITEMS=xn_gate_bench
CI_VERDICT=FAIL
CI_EXIT_CODE=1
```

人读的话以 `#` 开头（不进机器判定通道），例如：

```
# gate xn_gate_abi FAILED (rc=8) — see /tmp/xn_ci_generic/ci-logs/gate_xn_gate_abi.log
```

---

## 3. 两档作业：通用机档 vs 专用机档

| | 通用机档（`--tier generic`） | 专用机档（`--tier perf`） |
|---|---|---|
| 构型 | `Dev` | `Release`（`--perf-machine` 时） |
| 覆盖 | 构建 + `xn_tests` + `ctest` + **全部静态/契约门禁** | 通用机档的**全部内容** ＋ **性能门禁** |
| 能跑在哪 | **任何 Linux 机** | **只有专用性能机** |
| 未在专用机上时 | — | 性能项记 `SKIP` + `REASON=not_perf_machine` + 原因说明 ⇒ **总判定不受影响 ⇒ 绝不假红** |
| 典型耗时（本机实测，36 核） | 构建约 2 分钟 + 门禁约 2 分钟 + 聚合 ctest 约 2 分钟 | 同上 ＋ 基准比对（采样数与重复次数由基线元数据决定） |

### 3.1 为什么性能门禁**不能**在普通机上跑

性能门禁的判据是「**本次实测耗时** vs **基线里的耗时**」，
**基线必须在固定硬件、固定负载、独占执行下采集**才有可比性。普通机上跑会同时踩四个坑：

1. **硬件不同** —— 换了 CPU/内存/频率，耗时天然不同 ⇒ 「回退」判红是**噪声**，不是回归；
2. **负载不独占** —— 同机跑别的编译、别的容器、别的虚拟化邻居，耗时被抢 ⇒ 同样是真噪声；
3. **采样不足** —— 工具的采样下限是 11（不足就**不判定**，退出码 `3`），
   机器忙时根本达不到 ⇒ 得到「无法判定」而不是结论；
4. **口径不符** —— 工具在检测到对比口径不一致时**拒绝判定**（退出码 `4`），
   这是工具**故意**不给你一个假的绿或红。

⇒ 在普通机上硬跑性能门禁，最可能的结果是**产出一个假红**（把提交者引到错误的方向），
或者更糟：产出一个**假绿**（掩盖了真实回归）。
⇒ 所以本脚本的设计是：**普通机上该项根本不跑**，记 `SKIP` 并把原因写出来。

### 3.2 专用机需要什么

| 维度 | 要求 | 为什么 |
|---|---|---|
| **硬件固定** | 与基线采集时**同一台机器**（或同一型号、同一固件、同一电源策略） | 耗时对时钟频率、缓存大小、内存通道数敏感 |
| **工具链固定** | 编译器与版本要和基线一致 —— 当前基线 `docs/BENCH/baseline-medium.json` 的 `build_tag` 记的是 `Release/GNU-15.2.0` | 换编译器会换优化决策 ⇒ 耗时系统性偏移 |
| **独占** | 跑基准期间**没有别的编译、没有别的容器、没有别的租户** | 见 3.1 第 2 点 |
| **散热/供电稳定** | 笔记本需插电、禁用睿频漂移；连续跑多轮不热降频 | 热降频会被读成「性能回退」 |
| **基线锚点** | 基线 JSON 里带 `commit` 字段（当前记的是 `d32d249`）⇒ 工具可做**同场基线**对照 | 让「机器不同」这件事本身可被识别，而不是被误判成回归 |
| **留存现场** | `--log-dir` 的日志**必须留存**（默认在构建目录下） | 回退判红时，唯一能复核的证据就是当场的日志 |

**专用机流水线的额外要求**：建议加 `--require-perf`。
它的作用是「**性能项没被真正评估 ⇒ 整份作业判红**」——
防止专用机因环境缺失（比如基准目标没构建出来）而**静默跳过**性能门禁、留下一份看着是绿的报告。

---

## 4. 构型自省：门禁是**条件注册**的

门禁的**权威注册处**是 `cmake/XNGates.cmake`（由 `CMakeLists.txt` 引入）。
其中有几项是**条件注册**的 ⇒ **本次构型下它们可能根本不存在**：

| 门禁 | 注册条件 |
|---|---|
| `xn_gate_abi` | ABI 基线文件存在（路径由 CMake 变量派生，当前是 `docs/ABI/XN_0.5.0-abi.txt`） | ★ **路径含版本号** ⇒ 版本递增时**必须同步改名基线文件** ⇒ 否则该门禁在配置期**静默不注册**（`cmake/XNGates.cmake` 的 `if(NOT EXISTS …)`）⇒ **「门禁不见了」比「门禁红了」更危险** |
| `xn_gate_bench` | **三者同时成立**：构型为 `release` ＋ 性能基线文件存在 ＋ bench 目标已构建 |
| `xn_gate_output_baseline` | demo 目标存在 |

⇒ **门禁数量随构型变**（实测：当前工作树的 `Dev` 构型注册 **26** 项；
`Release` 构型注册 **27** 项 —— 多出的正是 `xn_gate_bench`）。
⇒ 所以本脚本**不硬编码门禁清单**：
它先 `ctest -N -L gate` **枚举本次构型实际注册了哪些项**，再对照冻结登记表
`tools/gates/gatereg-expect.txt`（期望有哪些）与条件登记表
`tools/gates/gateitems-expect.txt`（条件项的注册条件是什么），
把「**该跑什么**」和「**为什么这一项不存在**」都打印出来。

判定规则：

| 情形 | 结论 |
|---|---|
| 期望项 **注册了** | 跑它，打印 `GATE_<名>_RC=` |
| 期望项 **没注册**，且它**不是**条件项 | `RC=MISSING`、`STATUS=FAIL` —— **门禁不见了比门禁红了更危险** |
| 期望项 **没注册**，条件项的条件**不满足** | `RC=SKIP`，并打印 `REASON=`（`baseline_missing` / `build_type_mismatch` / `target_missing`）与 `DETAIL=` |
| 期望项 **没注册**，条件项的条件**满足** | `RC=MISSING`、`STATUS=FAIL` —— 条件满足却没产出项 ⇒ 判红 |
| 注册了但**不在**期望清单里 | 只告警（`#` 行），不判红（避免误伤） |

条件项的判定与 `tools/gates/gateitems.py` 同源：目标是否存在看 CMake 自己生成的
`CMakeFiles/TargetDirectories.txt`（它在子目录里也有效，**所有生成器都有**，configure 之后即有）。

**降级路径（老树没有条件登记表时）**：若 `tools/gates/gateitems-expect.txt` **不存在**，
脚本**分不清**「条件不满足」与「门禁不见了」⇒ 此时把未注册的期望项记为 `SKIP`
（`REASON=condition_table_missing`）并打告警，**不判红** ⇒ 宁可少报，不报假红。
（源码级的「门禁块被删」仍由仓内 `xn_gate_gatereg` 独立兜住。）

---

## 5. 逐项门禁：是什么 / 失败意味着什么 / 怎么单独复跑

> 「单独复跑」给的是**直接调工具**的形式 —— 门禁脚本与构建**解耦**（`cmake/XNGates.cmake` 的设计纪律 ①），
> 除注明「需要构建产物」的几项外，**不需要先构建**。
> 也可以用 ctest 形式：`cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Dev -DXN_WITH_XK=OFF -DXN_BUILD_TESTS=ON`、
> `cmake --build build -j`、然后 `( cd build && ctest -R "^xn_gate_<名>\$" --output-on-failure )`。

### 5.1 结构与静态类

| 门禁 | 是什么 | 失败意味着什么 | 单独复跑 |
|---|---|---|---|
| `xn_gate_depscan` | 依赖只向下：跨层 include 即失败 | 有代码依赖了比自己高的层 ⇒ 分层边界被打破 | `python3 tools/depscan.py --root .` |
| `xn_gate_plancheck` | 盒式头字段与形状、目录扇出、include 守卫唯一性 | 公共头的形状/守卫/目录职责约定被破坏 | `python3 tools/plancheck.py --root .` |
| `xn_gate_lint` | 命名/行宽/裸分配/异常关键字/盒式头/文档注释覆盖率 | 有静态规范违规被引入 | `python3 tools/lint.py --root .` |
| `xn_gate_ghostapi` | 幽灵 API：公共头有声明、实现里没有 | 头里承诺了但没实现的入口 ⇒ 调用方会拿到未定义行为 | `python3 tools/ghostapi.py --root .` |
| `xn_gate_deadopts` | 死选项：形参/选项写了从不读 | 有参数被传进来却没人用它 ⇒ 接口在骗人 | `python3 tools/deadopts.py --root .` |
| `xn_gate_coverage` | 静态门禁**覆盖面**核对：被编译但零静态检查的代码区必须显式登记 | 有文件进入了构建却没有任何静态门禁看它 ⇒ 没人管。⚠️ 本项靠 `git ls-files` 取 tracked 清单 ⇒ **源码树必须是 git 工作树**（脚本的前置检查会打印 `CI_GIT_WORKTREE=yes/no`） | `python3 tools/gates/coverage.py --root .` |

### 5.2 契约类

| 门禁 | 是什么 | 失败意味着什么 | 单独复跑 |
|---|---|---|---|
| `xn_gate_contract_check` | 公共头 ↔ 文档的**符号一致性**（含 include 守卫、include 白名单、文档里的悬挂引用） | 文档或头里引用了不存在的符号 ⇒ 契约对不上 | `python3 tools/contract_check.py --root .` |
| `xn_gate_contract_check_selftest` | 上一项的**鉴别力护栏**（合成正反例） | **判据本身退化了** ⇒ 上一项的「绿」毫无意义 | `python3 tools/contract_check.py --selftest --root .` |
| `xn_gate_structfloat` | 结构体承载浮点的**入参审计**（清单 vs 审计台账双向比对） | 有浮点入参藏在结构体里却没被审计过 | `python3 tools/structfloat.py --root .` |
| `xn_gate_structfloat_selftest` | 上一项的鉴别力护栏 | 判据退化 | `python3 tools/structfloat.py --selftest --root .` |
| `xn_gate_gatereg` | **门禁注册表**自检：注册块与冻结清单双向逐项比对 | 有门禁被悄悄删掉/改名，或有未登记的门禁 | `python3 tools/gates/gatereg.py --root .` |
| `xn_gate_gateitems` | **本次构型**的 ctest 项核对（构型级） | 条件注册的门禁在本次构型下**静默消失**了 | `python3 tools/gates/gateitems.py --root . --build-dir <build>` |
| `xn_gate_gateitems_selftest` | 上一项的鉴别力护栏 | 判据退化 | `python3 tools/gates/gateitems.py --selftest` |
| `xn_gate_abi` | **ABI 快照冻结**：公共头契约零漂移（条件注册：基线存在） | 公共头改了但基线没重拍 ⇒ 契约发生了**未登记**的变更 | `python3 tools/abi.py --check --baseline docs/ABI/XN_0.5.0-abi.txt --root include/XN` |
| `xn_gate_abi_selftest` | 上一项的鉴别力护栏 | 判据退化 | `python3 tools/abi.py --selftest --root include/XN` |

### 5.3 产物类

| 门禁 | 是什么 | 失败意味着什么 | 单独复跑 |
|---|---|---|---|
| `xn_gate_ncsyntax` | **NC 语义**：对产物二次解析（模态闭合、块结构、坐标字、圆弧参数、子程序配对） | 生成了**语法合法但语义错误**的 NC ⇒ 这类错误传统 C++ 门禁查不出来 | `python3 tools/ncsyntax.py --root . --demo <build>/bin/xn_demo`（需要构建产物） |
| `xn_gate_output_baseline` | demo stdout **逐字节基线**（归一化 5 条后取哈希比对；条件注册：demo 目标存在） | 端到端演示的输出变了 —— 可能是行为回归，也可能是非确定性 | `python3 tools/gates/output_baseline.py --demo <build>/bin/xn_demo --root . --config xk-off`（需要构建产物） |
| `xn_gate_output_baseline_selftest` | 上一项的鉴别力护栏（含三条阳性对照注入） | 判据退化 | `python3 tools/gates/output_baseline.py --selftest` |
| `xn_gate_benchgate_selftest` | 性能判据的鉴别力护栏 | 性能判据退化 ⇒ 性能门禁的「绿」毫无意义 | `python3 tools/benchgate.py --selftest` |

### 5.4 性能类（**只在专用机档跑**）

| 门禁 | 是什么 | 失败意味着什么 | 单独复跑 |
|---|---|---|---|
| `xn_gate_bench` | 性能回归比对（`>15%` 判红）；条件注册：构型 `release` ＋ 基线存在 ＋ bench 目标已构建 | 退出码 `1` = **真的回退了**；`2` = 用法/参数错；`3` = **不可判定**（采样不足/缺 CPU 数据）；`4` = **口径不符、拒绝判定**。后两者**都不是绿** | `python3 tools/benchgate.py --baseline docs/BENCH/baseline-medium.json --bench <build>/bin/xn_bench` |

> 性能基线 `docs/BENCH/baseline-medium.json` 的 `schema` 字段当前是 `xn-bench-baseline/2`
> （工具同时**兼容读**旧的 `/1`）；基线里带 `commit` 字段，用于做**同场基线**对照。

### 5.5 单测

| 项 | 是什么 | 失败意味着什么 | 单独复跑 |
|---|---|---|---|
| `xn_tests` | 自研 Runner 跑全部用例 | 有功能用例挂了 | `<build>/bin/xn_tests` |
| `xn_tests_list` | 列出全部用例（**空注册表时非零**） | 用例注册表空了 ⇒ 「零用例也返回 0」与「全绿」不可区分 | `<build>/bin/xn_tests --list` |

---

## 6. 隔离、幂等、日志

| 性质 | 做法 |
|---|---|
| **不占用仓库根的 `build/`** | 默认构建目录在 `${TMPDIR:-/tmp}/xn_ci_<tier>`；`--build-dir` 可改。**脚本自检**：若目标构建目录已被**另一个源码树**配置过（比对其 `CMakeCache.txt` 里的源码路径），**直接拒绝**而不是复用 ⇒ 杜绝「张冠李戴」的产物 |
| **不写源码树** | 门禁工具按各自约定只读源码树；基准与 demo 产物落在构建目录里 |
| **幂等** | 重复跑：同一构建目录重复 configure + 增量构建；同一份源码 ⇒ 同一份结论行。`--clean` 可强制从零重来 |
| **日志留存** | 每个步骤一份日志（`configure.log` / `build.log` / `xn_tests.log` / `gate_<项名>.log` / `ctest.log`），加一份 `summary.log`（只含判定行）。**结束时日志不删**；路径由 `CI_LOG_DIR=` 打印 |
| **门禁逐项独立** | 每项门禁**单独**一次 ctest 调用 ⇒ 一项崩了不影响其余项，单项退出码直接可读 |

---

## 7. 接远端 CI 服务时的绑定方案

本仓**当前没有远端 CI 作业接线**（见第 0 章）。下面给的是**绑定方案**，不是既成事实；
**是否接、接到哪、用什么镜像，都需要人决定后再落地**。

### 7.1 通用绑定原则

无论用哪个 CI 服务，作业定义**只有一条命令**：

```bash
tools/ci/xn_ci.sh --tier generic
```

⇒ 任何 CI 服务都只需要：① 检出源码；② 装好工具链；③ 跑这条命令；④ 按退出码定成败。

**runner 镜像要求**（本手册的验证环境实测值）：

| 依赖 | 要求 | 验证环境实测 |
|---|---|---|
| Linux | 任意发行版（脚本只依赖 POSIX + bash 4.3+） | Ubuntu（WSL2） |
| CMake | ≥ 3.20（`CMakeLists.txt` 的 `cmake_minimum_required`） | 4.2.3 |
| Ninja | 任意近期版本 | 1.13.2 |
| C++ 编译器 | 支持 C++20 | g++ 15.2.0（GNU 15.2.0） |
| Python | ≥ 3.9（门禁工具与 ctest 驱动都靠它） | 3.14.4 |
| 额外 | `git`（**部分门禁需要**：静态门禁覆盖面核对靠 `git ls-files` 取 tracked 清单 ⇒ **源码树必须是 git 工作树**） | — |

⇒ 最小镜像就是「任意带上述五样的 Linux 容器」；**不需要预装任何本仓特有的东西**。

### 7.2 GitHub Actions 绑定示例

**通用机档**（每个提交都跑）：

```yaml
name: ci-generic
on:
  push:
  pull_request:

jobs:
  generic:
    runs-on: ubuntu-latest
    steps:
      - uses: actions/checkout@v4
      - name: Install toolchain
        run: |
          sudo apt-get update
          sudo apt-get install -y ninja-build g++
          python3 -m pip install --upgrade cmake
      - name: Run XN CI job (generic tier)
        run: tools/ci/xn_ci.sh --tier generic --jobs 4
```

**专用机档**（只在专用机 runner 上跑）：

```yaml
name: ci-perf
on:
  workflow_dispatch:
  schedule:
    - cron: "0 3 * * *"   # 每天一次，夜间负载稳定

jobs:
  perf:
    # ⚠️ 必须是**专用机** runner 标签 —— 不是共享 runner
    #    共享 runner 上跑性能门禁 = 在噪声上判回归 = 假红
    runs-on: [self-hosted, xn-perf-machine]
    steps:
      - uses: actions/checkout@v4
      - name: Run XN CI job (perf tier, dedicated machine)
        run: tools/ci/xn_ci.sh --tier perf --perf-machine --require-perf
```

要点：

- `--require-perf` 让「性能项没被真正评估」这件事**自己变成红灯** ⇒ 专用机环境出问题时不会留下一份假绿报告。
- 专用机 runner 应当**独占**（同一时刻只跑一个作业）；作业之间要有冷却时间，避免连续跑把机器跑热。
- 性能档**不要**挂到「每个提交都跑」的触发器上 —— 它的耗时和独占要求都不适合。

### 7.3 其它服务的等价绑定

| 服务 | 等价做法 |
|---|---|
| GitLab CI | `.gitlab-ci.yml` 的 `script:` 段直接写 `tools/ci/xn_ci.sh --tier generic`；`allow_failure: false` |
| Jenkins | 一个自由风格或流水线阶段，Shell 步骤写同一条命令；用返回码定构建结果 |
| 其它 | 只要能「检出 + 跑命令 + 读退出码」就能接 |

---

## 8. 已知限制（如实登记）

1. **本手册的性能档描述是在普通机上验证的**；**未在真正的专用性能机上跑过** ⇒ 专用机档的
   「真跑性能门禁」路径（退出码 1/2/3/4 的映射）在专用机上的行为**未经验证**。
2. 性能档的**基线重拍**不在本作业范围内（那是基准工具自己的 `--write-baseline` 流程）。
3. 脚本**不负责**判定「这台机器够不够格当专用机」——那需要人/基础设施侧保证；
   脚本只保证「没声明就不跑」。
4. 门禁清单的**权威**始终在 `cmake/XNGates.cmake` 与冻结登记表里；
   本脚本**只读取**它们，**不复制**它们 ⇒ 不会出现两处清单打架。
5. 脚本**不联网**、**不碰 git**（除了门禁工具自身可选的同场基线路径）。
6. ⚠️ **本目录的脚本文件本身不在任何一道静态门禁的扫描面里**
   （八道静态门禁收的是 `.h` / `.cpp` / `.py` / `.cmake` / `.md`（仅 `txt/XN`），
   **`.sh` 不在其中**）⇒ 它一旦被**提交**（进入 tracked 集合），
   静态门禁**覆盖面核对**（`xn_gate_coverage`）会因「未受检且未登记」而判红。
   ⇒ 提交前需在 `tools/gates/uncovered-files.txt` 里**显式登记**它
   （该登记表由门禁工具组维护 ⇒ 由负责人指派）。

---

## 9. 阳性对照（证明这套作业能咬住问题）

做法：在**隔离副本**里故意制造一个门禁红 → 跑作业 → 该项 `RC != 0` 且 `CI_VERDICT=FAIL`
→ 撤除后复跑 → `CI_VERDICT=PASS`。

**副本**：`git archive HEAD` 导出的一份**已提交**的仓库状态（不含未提交的在途改动 ⇒
基线是**自洽且可复现**的），脚本按「随仓库走」的形态放进副本内 `tools/ci/` 并从副本内运行。
**故障注入**：往副本的 ABI 基线里追加一行伪造的公共契约条目
（模拟「改了公共头却没重拍基线」这一最常见的真实失败模式）。

三次运行的关键判定行（原文）：

| 次序 | 状态 | 关键判定行 |
|---|---|---|
| ① | 绿基线 | `GATE_abi_RC=0` ／ `CTEST_RC=0` ／ `CI_VERDICT=PASS` ／ `CI_EXIT_CODE=0` |
| ② | 注入故障 | `GATE_abi_RC=8` ／ `GATE_abi_STATUS=FAIL` ／ `CTEST_RC=8` ／ `CI_FAILED_ITEMS=xn_gate_abi` ／ `CI_VERDICT=FAIL` ／ `CI_EXIT_CODE=1` |
| ③ | 撤除故障 | `GATE_abi_RC=0` ／ `CTEST_RC=0` ／ `CI_VERDICT=PASS` ／ `CI_EXIT_CODE=0` |

⇒ **该红的红、撤了就好** ⇒ 这套作业确实咬得住问题，不是走过场。

### 9.1 专用机档在普通机上的行为（同样实测）

| 运行 | 关键判定行 | 结论 |
|---|---|---|
| `--tier perf`（普通机） | `GATE_bench_RC=SKIP` ／ `GATE_bench_REASON=not_perf_machine` ／ `CI_PERF_STATUS=SKIP` ／ `CI_VERDICT=PASS` ／ `CI_EXIT_CODE=0` | 性能项**没跑**，原因写明，**总判定不受影响** ⇒ **不产假红** |
| `--tier perf --require-perf`（普通机） | 同上 ＋ `CI_FAILED_ITEMS=performance_gate_not_evaluated` ／ `CI_VERDICT=FAIL` | 专用机流水线专用：**性能项没被评估 ⇒ 整份作业判红** ⇒ 防止「静默跳过性能门禁却留下一份看着是绿的报告」 |
