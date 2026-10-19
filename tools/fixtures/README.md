# XN 门禁工具自造样例（**非引擎真实产物**）

> **⚠️ 本目录下全部文件都是"自造样例"**——按 ISO 69882 方言手写或按
> `bench/Bench.cpp` 的报告格式手写的**合成数据**，**不是** XN 引擎的真实
> 输出。理由：XK 几何未接入（`-DXN_WITH_XK=OFF`），后处理器尚无真实 NC
> 产物可比；宿主亦无 C++ 工具链，release 全量 bench 未实跑。
>
> 样例里的缺陷是**刻意注入**的，用于证明校验器确实能抓出对应错误码；
> 拿它们当"真实产品缺陷"是误读。

## `nc/` —— G8 NC 语义门禁（`tools/ncsyntax.py`）自造样例

| 文件 | 用途 | 期望 |
|---|---|---|
| `valid-basic.nc` | 合规程序基线 | 0 违规 |
| `defect-modal-open.nc` | 运动块无坐标且无前序坐标基准 | `code=8` 模态未闭合 |
| `defect-arc-ijk-r.nc` | 圆弧同时给 `R` 与 `I/J` | `code=9` I/J 与 R 同现 |
| `defect-arc-missing-center.nc` | 圆弧既无 `R` 也无 `I/J/K` | `code=6` 缺中心形式 |
| `defect-subprogram.nc` | `M98` 调不存在的子程序且无 `M99` | `code=10` + `code=11` |
| `defect-block-number.nc` | 块号回退（`N20` 后出现 `N15`） | `code=2` 块号不单调 |
| `equiv-plain.nc` / `equiv-compressed.nc` | 模态压缩前后两份写法 | 语义等价（`--compare` 判通过） |
| `differ-a.nc` / `differ-b.nc` | 只差一处进给（F100 vs F250） | 语义不等价，须定位首个差异块 |

`code=8` 与 `code=9` 两类形态取自 W23a 组的实测缺陷（模态未闭合、I/J 与
R 同现），此处按同样的形态**合成**了最小复现。

## `bench/` —— G6 性能门禁（`tools/benchgate.py`）自造样例

| 文件 | 用途 | 期望 |
|---|---|---|
| `baseline.json` | 自造基线（`schema: xn-bench-baseline/1`） | — |
| `report-ok.txt` | 与基线一致的文本报告 | 通过 |
| `report-slow.txt` | `T-02` 回退 20%（250→300 ms） | 判红（阈值 15%） |
| `report-missing.txt` | `T-02` 变成 `MISSING` | 判红（基准消失） |
| `report.json` | JSON 形态的 bench 输出 | 通过（验 JSON 解析分支） |

格式照抄 `bench/Bench.cpp` 的 `# XN bench report v1` 文本报告
（`id|name|metric|target|min_ms|median_ms|max_ms|samples|status`），
**数字是编的**。
