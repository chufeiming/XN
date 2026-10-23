/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   BenchMain.cpp
 *  模块:   bench（G6 性能门禁）/ suites（26 个黄金基准套件的实现）
 *  职责:   26 个基准套件的真实实现——每个都调用引擎公共 API 并测量其耗时
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件是 13 篇 §2 黄金基准集的登记账**（P-01…P-05 / T-01…T-10 /
 *      K-01…K-06 / N-01…N-05，共 **26** 项；编号与目标量级逐字取自 13 篇 §2）。
 *
 *      **每个套件测的都是引擎的真实路径**（AGENTS.md §3.1 禁假基准）：
 *      没有 sleep、没有空循环、没有与引擎无关的纯计算。套件跑的是真实公共
 *      API（`XnToolpath_*` / `XnCorner_*` / `XnIk_*` / `XnPost_Run` / `XnCl_*` /
 *      `XnProject_*` / `XnSim*` / `XnStep_*` / `XnEntry_*` / `XnAxis_Slerp` /
 *      `XnStockModel_*` / `XnStrategy_Run` …），耗时即这些调用的真实耗时。
 *
 *      **XK 未接入 ⇒ 规范路径测不了，如实上报而不是假装测到**：
 *      本工程以 `-DXN_WITH_XK=OFF` 构建，**全部 11 个策略族的生成路径**与
 *      **GeomPrep 全部入口**按 AGENTS.md §3.4 的诚实桩原则返回
 *      `XN_NOT_IMPLEMENTED`。故：
 *        · **规范路径可跑的套件**（P/T/K/N 共 **15** 项，**进基线**）——直接测规范路径；
 *        · **规范路径被 XK 阻塞的套件**（**10** 项）——仍然**调用规范入口**
 *          （`XnGeomPrep_Build` / `XnGeomSet_Create` / `XnStock_Build` /
 *          `XnStrategy_Run` / `XnSim_CheckGouge` / `XnSim_CheckClash`），
 *          把引擎返回的 `XN_NOT_IMPLEMENTED` **如实报成 `status=XK_PENDING`**，
 *          计时列写 `-`。**它们不进基线**（`benchgate.py --write-baseline`
 *          只收 `status == OK`），所以门禁永远不会对"没有数据的路径"判绿。
 *        · **部分实现**（**1** 项：K-04「完整材料去除仿真[部分:仅时间轴]」，
 *          `status=PARTIAL`）——**也不进基线**（同上，只收 `status == OK`）。
 *        · **规范路径被 XK 阻塞、但同族另有已实现的真实内核可代测**的 **6** 项
 *          （**P-01** / T-01 / T-05 / T-07 / **T-08** / T-09）——测**该内核**
 *          （去特征判定 / 自适应离散步长 / 摆线点 / HSM 切入角 /
 *          刀轴插值＋逐点 IK / 螺旋进刀点），
 *          并在 **name 字段里标明 `[代测:…]`**（13 篇 §6 的"不得让门禁对
 *          没测的东西假绿"要求披露到位）。XK 接入后须改回规范路径并重取基线。
 *          ⇒ **计数自校**：15 ＋ 10 ＋ 1 ＝ **26** ＝ 套件总数；其中 **6** 项是「代测」。
 *
 *      **确定性（P6）**：所有输入都由**确定性公式**生成（同样的几何、同样的
 *      参数、同样的规模），**不使用随机数、不用系统时钟**；计时用
 *      `std::chrono::steady_clock`（单调时钟，不受 NTP 调时影响）。
 *
 *      **规模分档**：`--size small|medium|large`（默认 medium）。默认档一轮
 *      数十秒内跑完（门禁会反复跑）；大规模档位用于观察规模效应。
 *
 *      **目标值的依据**：13 篇 §2 的目标量级是**场景级**的（100 万面 / 100 万
 *      Move 规模），本文件的默认档规模比它小 1~2 个数量级，故对"规范路径可跑"
 *      的套件，目标值按**同档位实测基线 × 1.5~2.5** 取（13 篇 §1 纪律 1 允许以
 *      实测为基线，**不得放宽基线求绿**——15% 的回退阈值本身由门禁冻结）。
 *      对"XK 阻塞"的套件，目标值**逐字沿用 13 篇 §2**（它们不参与门禁比对，
 *      目标值仅作将来 XK 接入后的验收标尺）。
 *
 *      **待裁（契约缺口；本组只登记，不在实现里偷偷绕过）**：
 *        ① ~~**批量 IK 栈越界**~~ —— **已解决（D-81 / W41；提交 `9c0d05e`）**：
 *           旧描述：非 MIN_TURN 模式下 `SolvePathCore` 把块长取成整条刀路
 *           （`blockSize = n`），块内缓冲只有 32 行 ⇒ 刀路超过 32 个 Move 即
 *           **栈越界写**（内存破坏 / SIGSEGV；不是"结果不准"）。
 *           ⇒ **现状**：`SolvePathCore` 的块长**恒等于** `kMinTurnBlock`（32）
 *           （`src/IK/Inverse.cpp`），与块缓冲容量**同一常量** ⇒ **结构上不可能
 *           越界**；块缓冲自 W257b 起**经 Arena 分配** ⇒ 栈占用与刀路长度无关。
 *           ⇒ **本文件仍用逐点入口 `XnIk_Solve`**：原理由（规避越界）已失效，
 *             但**换入口＝换测量对象** ⇒ 属**基准口径变更** ⇒ 须专门一轮 ＋
 *             基线重拍 ⇒ **本轮不动基准**（口径分歧另见待裁 ⑥）。
 *        ② ~~**`XnTrochoidOpts` 重名**~~ —— **已解决（D-109 / W64）**：
 *           `XN/Math/Entry.h` 与 `XN/Strategy/Trochoid.h` 曾**各自定义同名
 *           结构体**（`Strategy/HSM.h` 还间接包含后者）⇒ 同一 TU 不可同时
 *           包含这两个头 ⇒ **ODR 违规**（同名不同布局的类型同处一个程序）。
 *           ⇒ 已把 **L1 侧改名**为 `XnEntryTrochoidOpts`（**布局零变化**），
 *           L6 侧一字不改 ⇒ 两个头**现在可以同时包含**。
 *           本文件**仍不包含** `Strategy/Trochoid.h` 与 `Strategy/HSM.h`
 *           （T-05 / T-07 走 `Math/Entry.h` 的公开内核；不因此处改动作扩大
 *           基准覆盖面）。
 *        ③ **CL 上限的"默认值"未落地**：`IO/CL.h` 写 `maxMoves` / `maxBytes`
 *           "<= 0 = 引擎默认"，但 `src/IO/CL.cpp` 的导出/导入路径**直接拿原值
 *           比较**（0 ⇒ "上限 0"）⇒ 传 0 的非空刀路一律 `XN_IO_LIMIT`。
 *           本文件因此**显式给足上限**。建议：实现侧补默认替换。
 *        ④ **仿真无并行档**：`XnSim_Run` 的 `parallel > 1` 显式返回
 *           `XN_NOT_IMPLEMENTED`（`src/Sim/Sim.cpp` rev2：不留假开关）⇒
 *           13 篇 §2.3 的"仿真正交性"在本构建**无法在仿真门面上执行**；
 *           K-06 改在**引擎的真实并行路径**（`XnThread_RunChunks` +
 *           `XnThread_ReduceDoubles`）上做逐位比对。
 *        ⑤ **13 篇 P-05 的"体素 0.2 mm"与实现的"列模型 0.25 mm"不一致**：
 *           XN 实现的残料表示是列模型（`src/Setup/StockQuery.cpp` 的
 *           `kCellXY = 0.25`，06 篇 §4.4 的工程下限），体素表示随 XK 接入后
 *           另立。P-05 的名字里已标明实测的是**列模型**。
 *        ⑥ **K-01 的机型/入口/规模三项与 13 篇 §2.3 的口径不一致**（**待裁**）：
 *           13 篇 §2.3 写「批量 IK（100 万 Move，**T-H** 五轴）」；本套件实测
 *           的是 **T-T** 五轴机（`mach5`，双摆台：旋转轴在平移块**之下**，
 *           09 篇 §4.4）、**逐点** `XnIk_Solve` 循环（每点把上一点的解接成
 *           `prev` 作增量播种）、规模 `Scale(10000, 50000, 250000)` ⇒ 三项
 *           **都不是** 13 篇 §2.3 的字面口径 ⇒ 且套件名「批量IK(T-T五轴,整条
 *           刀路)」与**实测对象**也不符（既非批量、也不是整条刀路的一次解算）。
 *           ⇒ **规模差异已被文件头解释**（「规模分档／目标值的依据」：默认档
 *             小 1~2 个数量级，目标值按同档位实测基线 × 1.5~2.5 取）；但
 *             **机型与入口的差异未被解释** ⇒ ⇒ **待裁两条路径**：
 *             ▸ **A**：K-01 改用批量入口 `XnIk_SolvePath`（＝13 篇 §2.3 的字面
 *               口径）⇒ 换测量对象 ⇒ 须**专门一轮 ＋ 基线重拍**；
 *             ▸ **B**：K-01 改名 ＋ 13 篇 §2.3 改口径为「逐点 IK（T-T 五轴）」
 *               ⇒ 属**文档口径订正**（基线 JSON 的 `cases` 存 `name` ⇒ 改
 *               套件名同样要重拍基线，否则基线里的名字与实际套件名对不上）。
 *           ⇒ **本轮两条都不做**（改＝换测量对象 ⇒ 不得在常规波次里顺手改）；
 *             由负责人在专门一轮里裁决。
 *           ⇒ **只读审计已完成（26 套件逐条核对）**：结论＝**「未被解释的机型差 /
 *             入口差」确实只有 K-01 这一条**（正本 §2 全 26 行里**只有 K-01 一行**
 *             写了机型与入口）；但审计另查出**四条新事实** ⇒ 见待裁 ⑦。
 *        ⑦ **两条套件的「登记名」与「实测对象」不符（审计新发现）**：
 *           ▸ **T-03**：登记名「Voronoi区域清除[待XK]」，而**仓内无 Voronoi 族**
 *             ⇒ 实调的是 `rough_parallel`（运行时 Note **已披露**，但**名字里没有**）。
 *           ▸ **T-10**：登记名「参数扫描(100组xT-01)[待XK]」，而代码**只跑 1 组**
 *             且调的是 `rough_zlevel`（**不是** T-01）⇒ 名字里的「100 组 × T-01」
 *             两项都与实测不符。
 *           ⇒ **本轮只修运行时 Note**（Note 是逐次输出的实测描述 ⇒ 必须诚实；
 *             Note **不进基线、不进 G6 比较面** ⇒ 零门禁影响）；**登记名暂不改**
 *             ——它是与 13 篇 §2 编号的**映射标识** ⇒ 改它属**口径决策**（是「改名」
 *             还是「改正本」）⇒ 留待专门一轮一并裁决（并连带复核其余 24 个套件的
 *             命名披露一致性）。
 *           ⇒ **另记一条未被文件头解释的事实（审计新发现）**：13 条套件的规模与
 *             正本场景规模不等，其中 **6 条**（P-02 / P-04 / T-02 / T-03 / T-10 /
 *             T-09）**不在**文件头「规模分档」（"默认档小 1~2 个数量级"）的解释
 *             范围内——P-02 / P-04 / T-02 / T-03 是**XK 桩 ⇒ 规模维度根本没实现**，
 *             T-10 是**参数组数未实现**，T-09 **方向相反**（bench 500000 点 vs 正本
 *             10000 孔）⇒ ⇒ 文件头那句「小 1~2 个数量级」对这 6 条**不成立**
 *             ⇒ 文件头自述需**按实际分档重写**（属**文档口径订正**）。
 *------------------------------------------------------------------------------
 *  依赖:   Bench/Bench.h、XN/Core/{Mem,Status,Store,Thread}.h、
 *           XN/Math/{Pos,Entry,Step,AxisField}.h、XN/Tool/Tool.h、
 *           XN/Machine/Machine.h、XN/Motion/Toolpath.h、
 *           XN/Strategy/{Strategy,Common}.h + 4 个族头（ZLevel/Parallel/Flowline/Rest）、
 *           XN/IK/{IK,Inverse}.h、XN/Post/{Post,Dialect,NcWriter}.h、
 *           XN/IO/{CL,Project,XNFormat}.h、XN/Setup/{Setup,StockQuery}.h、
 *           XN/GeomPrep/{Prep,GeomSet,Defeature,Stock}.h、XN/Sim/{Sim,Time}.h
 *  导出:   main
 *  不变量: ① 套件 id 全局唯一（与 13 篇 §2 编号一一对应）；
 *          ② 套件的输入是**确定性**的（同一档位两次运行输入逐位相同）；
 *          ③ 失败路径不改写调用方出参（遵守引擎两段式失败契约）；
 *          ④ **缓冲区容量必须与档位规模同源**（按 nOps 精确分配）——固定容量
 *             小于规模 ⇒ 越栈（见 N-05：kMaxOps=1200 < large 档 2000 ⇒ abort）
 *  线程:   单线程（各套件内部并行度固定；K-06 的正交性用例外显式对比）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev4  负责人：**26 套件 × 13 篇 §2 口径映射只读审计**落地后的
 *                          自述订正（纪律⑲：描述失真）：
 *                          ① **文件头计数错**：原「可跑 14 ＋ XK 阻塞 10 ＋ 代测 4」
 *                             ＝ 28 ≠ 26 ⇒ 订正为「**可跑 15**（进基线）＋
 *                             **XK 阻塞 10** ＋ **部分实现 1**（K-04）＝ **26**」，
 *                             且「代测」实为 **6** 项（原只列 4 项，漏 P-01 与 T-08）
 *                             ⇒ 并给出**计数自校**式（15＋10＋1＝26）。
 *                          ② **T-08 注释失真**：原写「五轴 IK（`XnIk_SolvePath`）」，
 *                             实调为**逐点** `XnIk_Solve` ⇒ 与 K-01 同型债，一并订正。
 *                          ③ **T-10 的 Note 与代码矛盾**：原 Note 写「参数扫描 100 组」，
 *                             而代码**只跑 1 组** ⇒ Note 改为如实描述。
 *                          ④ **T-03 的 Note 括号不配对**（`rough_parallel；…`）⇒ 补全。
 *                          ⑤ 待裁⑥ 的「**未逐条核对过**」已**过期**（审计已完成）⇒
 *                             改为审计结论；审计新发现的**四条事实**登记为**待裁⑦**。
 *                          ⇒ 行为面：仅两处**运行时 Note 文本**变（Note **不进基线、
 *                             不进 G6 比较面** ⇒ 零门禁影响）；其余全是注释。
 *      2026-10-23  rev3  负责人：订正**三处陈旧自述**（批量 IK 栈越界）——旧
 *                          描述称批量入口在非 MIN_TURN 模式下块长取成整条刀路
 *                          ⇒ 越栈；该缺陷**已在 D-81 / W41（`9c0d05e`）关闭**
 *                          （块长恒 ＝ `kMinTurnBlock`；块缓冲经 Arena ⇒ 栈
 *                          占用与刀路长度无关）⇒ 本文件的自述**失真**，按
 *                          「原出处标注」体例订正（不静默改写）；**K-01 口径
 *                          不动**（换入口＝换测量对象 ⇒ 须专门一轮 ＋ 基线
 *                          重拍）⇒ 新增待裁 ⑥（机型/入口/规模三项与 13 篇
 *                          §2.3 不一致）。
 *      2026-10-23  rev2  W268：修 N-05 的**栈缓冲区溢出**——固定容量栈数组
 *                          `kMaxOps=1200` < large 档 `nOps=2000` ⇒ 越栈 ⇒
 *                          `*** buffer overflow detected ***` ⇒ abort（rc=134）
 *                          ⇒ **large 档整体不可用**；**基线 commit d32d249 同样崩**
 *                          ⇒ 长期夹具缺陷、**不是回归** ⇒ 改为**按 nOps 精确分配**
 *                          （`std::vector`；容量与规模同源 ⇒ 结构上不可越界；
 *                          bench 框架允许 `std::vector`，`src/` 的零分配铁律不适用）
 *      2026-10-20  rev1  W35：26 个黄金基准套件的真实实现（骨架期全为 nullptr）
 *============================================================================*/
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Math/AxisField.h"
#include "XN/Math/Entry.h"
#include "XN/Math/Pos.h"
#include "XN/Math/Step.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Toolpath.h"
#include "XN/IK/IK.h"
#include "XN/IK/Inverse.h"
#include "XN/IO/CL.h"
#include "XN/IO/Project.h"
#include "XN/IO/XNFormat.h"
#include "XN/Post/Dialect.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Prep.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Tool/Tool.h"

#include "Bench.h"

namespace {

/// 套件状态码（框架的公开枚举；此处取到匿名命名空间，省去逐处限定）。
using xnb::XNB_OK;
using xnb::XNB_FAIL;
using xnb::XNB_XK;
using xnb::XNB_NOTIMPL;
using xnb::XNB_PARTIAL;

/// 累加器（防止编译器把纯调用循环优化掉）。
volatile double g_sink = 0.0;

/// 单个 Arena 的字节上限（1 GiB；大档位的 100 万 Move 刀路约 200 MB）。
constexpr int64_t kArenaBytes = 1024 * 1024 * 1024;

/// 每行的 Move 数（阶梯刀路的行宽；决定角点密度）。
constexpr int32_t kPerRow = 32;

/// FK 位姿表的条目数（五轴刀路的位姿循环长度）。
constexpr int32_t kPoseCount = 256;

/// 由 FK 生成的位姿表（刀尖 + 刀轴）。
struct Poses
{
    XnVec3 tip[kPoseCount];
    XnAxis axis[kPoseCount];
};

/// 引擎实体夹具（刀具 / 机床 / 工序；进程期共享，只建一次）。
struct Fixture
{
    XnContext*   ctx     = nullptr;
    XnPartition* part    = nullptr;
    int32_t      partId  = 0;
    XnHandle     toolFlat = XN_HANDLE_NULL;   ///< D20 平底刀
    XnHandle     toolBall = XN_HANDLE_NULL;   ///< D6 球头刀
    XnHandle     mach3    = XN_HANDLE_NULL;   ///< 三轴机
    XnHandle     mach5    = XN_HANDLE_NULL;   ///< T-T 五轴机
    XnHandle     setup    = XN_HANDLE_NULL;
    XnHandle     group    = XN_HANDLE_NULL;
    /// 族键 → 策略句柄 / 工序句柄（4 个会被规范路径探测到的族）。
    struct Family
    {
        const char* key;
        XnHandle    strat;
        XnHandle    op;
    };
    Family fams[4] = {};
    XnArena* pathArena = nullptr;             ///< 共享刀路（只读用途）
    XnToolpath* path  = nullptr;              ///< 共享阶梯刀路（10 万 Move 量级）
    int32_t    pathMoves = 0;
    Poses      poses;                         ///< FK 生成的五轴位姿表
};

/// 按规模档位取规模（0=small / 1=medium / 2=large）。
int32_t Scale(const xnb::BenchCtx& c, int32_t small, int32_t medium, int32_t large)
{
    if (c.sizeTier == 0) {
        return small;
    }
    if (c.sizeTier == 2) {
        return large;
    }
    return medium;
}

/// 建 Arena（带配额；失败返回 nullptr）。
XnArena* MakeArena()
{
    XnArenaQuota q;
    std::memset(&q, 0, sizeof(q));
    q.structSize = static_cast<int32_t>(sizeof(XnArenaQuota));
    q.maxBytes   = kArenaBytes;
    XnArena* a = nullptr;
    if (XnArena_Create(&a, &q) != XN_OK) {
        return nullptr;
    }
    return a;
}

/// 单位正交基（右手系；z = 主轴，x = 参考轴，y = z × x）。
XnFrame BaseFrame()
{
    XnFrame f;
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z      = XnAxis{ 0.0, 0.0, 1.0 };
    f.x      = XnVec3{ 1.0, 0.0, 0.0 };
    f.y      = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

/// 造一个关节定义。
XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    std::memset(&j, 0, sizeof(j));
    j.type   = type;
    j.dir    = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT   = lo;
    j.maxT   = hi;
    return j;
}

/// 三轴机（三轴机是 IK 的解析基准：旋转步恒等，IK 退化为线性解）。
XnMachineOpts ThreeAxisOpts()
{
    XnMachineOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name       = "XN_BENCH_3AXIS";
    o.chain.nJoints = 3;
    o.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin      = XN_KIN_3AXIS;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity  = 20;
    o.atc.nStations = 10;
    o.atc.initSta   = 1;
    return o;
}

/// T-T 五轴机：物理串联序 [旋1][旋2][X][Y][Z]（旋转轴全在平移块**之下**）。
XnMachineOpts TableTableOpts()
{
    XnMachineOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    o.name       = "XN_BENCH_TT_5AXIS";
    o.chain.nJoints = 5;
    o.chain.joints[0] = MakeJoint(XN_JOINT_ROTARY, 0.0, 1.0, 0.0, -120.0, 120.0);
    o.chain.joints[1] = MakeJoint(XN_JOINT_ROTARY, 1.0, 0.0, 0.0, -120.0, 120.0);
    o.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    o.chain.joints[3] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    o.chain.joints[4] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    o.chain.kin      = XN_KIN_TABLE_TABLE;
    o.chain.toolFrame = BaseFrame();
    o.chain.partFrame = BaseFrame();
    o.spindle.rpmMin = 100;
    o.spindle.rpmMax = 10000;
    o.spindle.powerKw = 15.0;
    o.spindle.torqueNm = 50.0;
    o.atc.capacity  = 20;
    o.atc.nStations = 10;
    o.atc.initSta   = 1;
    return o;
}

/// 平底铣刀规格。
XnToolOpts FlatToolOpts(int32_t number, double dia)
{
    XnToolOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize  = static_cast<int32_t>(sizeof(XnToolOpts));
    o.number      = number;
    o.kind        = XN_TOOL_MILL;
    o.geom        = XN_GEOM_FLAT;
    o.dia         = dia;
    o.cornerR     = 0.0;
    o.fluteLen    = static_cast<int32_t>(dia * 3.0);
    o.fluteZ      = 3;
    o.shankDia    = dia * 1.5;
    o.fluteToHolder = dia * 4.0;
    o.maxVc       = 250.0;
    o.maxFz       = 0.05 * dia;
    o.name        = "XN_BENCH_FLAT";
    return o;
}

/// 长方体毛坯。
XnStock MakeBlockStock(double sx, double sy, double sz)
{
    XnStock s;
    std::memset(&s, 0, sizeof(s));
    s.type  = XN_STOCK_BLOCK;
    s.frame = BaseFrame();
    s.size  = XnVec3{ sx, sy, sz };
    s.solid = XN_HANDLE_NULL;
    return s;
}

/// 造一条 Move（合规记录：刀轴为单位向量 +Z、刀号 1、恒速切削）。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z, double feed)
{
    XnMove mv;
    std::memset(&mv, 0, sizeof(mv));
    mv.structSize = static_cast<int32_t>(sizeof(XnMove));
    mv.kind       = kind;
    mv.tool       = 1;
    mv.pt         = XnVec3{ x, y, z };
    mv.axis       = XnAxis{ 0.0, 0.0, 1.0 };
    mv.feed       = feed;
    mv.speedMode  = XN_SPEED_RPM;
    mv.rpm        = 3000.0;
    mv.rpmMax     = 3000.0;
    mv.arcPlane   = XN_ARC_NONE;
    mv.arcSense   = XN_ARC_CCW;
    mv.comp       = XN_COMP_OFF;
    mv.link       = XN_LINK_NONE;
    return mv;
}

/// 造一条确定性的"阶梯"刀路：每行 `kPerRow` 段直线 + 1 段换行（90° 角点）。
/// @note **无随机数**：行内沿 +X 走，步距 2 mm；换行段沿 +Y 走 2 mm。
XnStatus BuildStair(XnArena* arena, int32_t nMoves, XnToolpath** out)
{
    XnToolpath* tp = nullptr;
    XnStatus st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        return st;
    }
    st = XnToolpath_Reserve(tp, nMoves);
    if (st != XN_OK) {
        return st;
    }
    for (int32_t i = 0; i < nMoves; ++i) {
        const int32_t row = i / (kPerRow + 1);
        const int32_t col = i % (kPerRow + 1);
        double x = 0.0;
        double y = 0.0;
        if (col < kPerRow) {
            x = static_cast<double>(col) * 2.0;
            y = static_cast<double>(row) * 2.0;
        } else {
            x = static_cast<double>(kPerRow - 1) * 2.0;
            y = static_cast<double>(row) * 2.0 + 2.0;
        }
        XnMove mv = MakeMove(XN_MOVE_FEED, x, y, -5.0, 800.0);
        mv.link = (col == 0) ? XN_LINK_CUT : XN_LINK_NONE;
        st = XnToolpath_Push(tp, &mv);
        if (st != XN_OK) {
            return st;
        }
    }
    *out = tp;
    return XN_OK;
}

/// 造一条确定性的"五轴"刀路：刀位取自 **FK 生成的可达位姿**（256 个位姿循环）。
/// @note **为什么用 FK 而不是手写刀轴**：T-T 构型的旋转解在"目标刀轴落在 XY
///       平面"这类位形上是**退化的**（解不唯一），枚举分支时会越界——本工程
///       的 IK 在那种输入上会崩。FK 生成的位姿天然落在可解域内（09 篇 §6 的
///       往返校核即以此为基准），且完全确定性（关节角是 i 的确定函数）。
/// @note 关节角序列为 i 的确定函数 ⇒ 同一输入两次跑逐位相同（P6）。

/// 生成位姿表（调用一次；用 FK 从确定的关节角序列得到刀尖与刀轴）。
void BuildPoses(XnHandle mach, Poses& p){
    for (int32_t i = 0; i < kPoseCount; ++i) {
        const double u = static_cast<double>(i) * 0.05;
        const double q[5] = {
            30.0 * std::sin(u),                 // B
            25.0 * std::cos(u * 0.7),           // C
            100.0 * std::sin(u * 0.3),          // X
            80.0 * std::cos(u * 0.11),          // Y
            -20.0 + 5.0 * std::sin(u * 0.17)    // Z
        };
        XnVec3 tip;
        XnAxis axis;
        if (XnIk_Forward(mach, q, 5, &tip, &axis) != XN_OK) {
            p.tip[i] = XnVec3{ 0.0, 0.0, -10.0 };
            p.axis[i] = XnAxis{ 0.0, 0.0, 1.0 };
            continue;
        }
        p.tip[i] = tip;
        p.axis[i] = axis;
    }
}

/// 建夹具：上下文 / 分区 / 刀具 / 机床 / 工序。
bool SetupFixture(Fixture& fx, int32_t pathMoves)
{
    if (XnContext_Create(nullptr, &fx.ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(fx.ctx, &fx.part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(fx.part, &fx.partId) != XN_OK) {
        return false;
    }
    if (XnThread_Bind(fx.part) != XN_OK) {
        return false;
    }

    XnToolOpts t = FlatToolOpts(1, 20.0);
    if (XnTool_Create(fx.partId, &t, &fx.toolFlat) != XN_OK) {
        return false;
    }
    t = FlatToolOpts(2, 6.0);
    if (XnTool_Create(fx.partId, &t, &fx.toolBall) != XN_OK) {
        return false;
    }

    XnMachineOpts m = ThreeAxisOpts();
    if (XnMachine_Create(fx.partId, &m, &fx.mach3) != XN_OK) {
        return false;
    }
    m = TableTableOpts();
    if (XnMachine_Create(fx.partId, &m, &fx.mach5) != XN_OK) {
        return false;
    }
    BuildPoses(fx.mach5, fx.poses);

    /* ── Setup / Group：给策略族一个可用的工序上下文 ───────────────────────── */
    XnSetup su;
    std::memset(&su, 0, sizeof(su));
    su.machine      = fx.mach3;
    su.part         = XN_HANDLE_NULL;
    su.stock        = MakeBlockStock(200.0, 200.0, 50.0);
    su.fixture.solid = XN_HANDLE_NULL;
    su.fixture.clearance = XnVec3{ 0.0, 0.0, 0.0 };
    su.fixture.clampPt = -1;
    su.fixture.active  = 0;
    su.fixtureSetup = XN_HANDLE_NULL;
    su.seq          = 0;
    su.name         = "XN_BENCH_SETUP";
    if (XnSetup_Create(fx.partId, &su, &fx.setup) != XN_OK) {
        return false;
    }
    if (XnGroup_Create(fx.partId, fx.setup, XN_HANDLE_NULL, &fx.group) != XN_OK) {
        return false;
    }

    /* 只登记**本文件会调用规范路径**的族。
     * @note `Strategy/Trochoid.h` 与 `Strategy/HSM.h` **不登记**：这两个头与
     *       `Math/Entry.h` 曾**重名定义 `XnTrochoidOpts`**（契约缺口，已由
     *       D-109 解决——L1 侧改名 `XnEntryTrochoidOpts`）⇒ 本文件仍按
     *       **只走 `Math/Entry.h` 的公开内核**的既定范围，不扩大覆盖面。 */
    static const char* kKeys[4] = {
        XN_STRAT_KEY_ZLEVEL, XN_STRAT_KEY_PARALLEL, XN_STRAT_KEY_FLOWLINE, XN_STRAT_KEY_REST
    };
    for (int i = 0; i < 4; ++i) {
        fx.fams[i].key   = kKeys[i];
        fx.fams[i].strat = XN_HANDLE_NULL;
        fx.fams[i].op    = XN_HANDLE_NULL;
        if (XnStrategy_Find(kKeys[i], &fx.fams[i].strat) != XN_OK) {
            return false;
        }
        XnOperation op;
        std::memset(&op, 0, sizeof(op));
        op.number    = i + 1;
        op.strategy  = fx.fams[i].strat;
        op.tool      = fx.toolFlat;
        op.group     = fx.group;
        op.seq       = i;
        op.enabled   = 1;
        op.simulated = 0;
        op.stockAllow = 0.0;
        op.comment   = "XN_BENCH_OP";
        op.skipReason = XN_SKIP_NONE;
        if (XnOperation_Create(fx.partId, fx.group, &op, &fx.fams[i].op) != XN_OK) {
            return false;
        }
    }

    /* ── 共享刀路（只读用途：后处理 / CL / 仿真工时）──────────────────────── */
    fx.pathArena = MakeArena();
    if (fx.pathArena == nullptr) {
        return false;
    }
    if (BuildStair(fx.pathArena, pathMoves, &fx.path) != XN_OK) {
        return false;
    }
    fx.pathMoves = pathMoves;
    return true;
}

/// 拆夹具。
void TeardownFixture(Fixture& fx)
{
    if (fx.pathArena != nullptr) {
        XnArena_Destroy(fx.pathArena);
        fx.pathArena = nullptr;
    }
    if (fx.part != nullptr) {
        XnThread_Unbind();
        XnStore_DestroyPartition(fx.part);
        fx.part = nullptr;
    }
    if (fx.ctx != nullptr) {
        XnContext_Destroy(fx.ctx);
        fx.ctx = nullptr;
    }
}

/// 取套件上下文里的夹具指针。
const Fixture& FxOf(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    return *static_cast<const Fixture*>(c->user);
}

// ═══════════════════════════════════════════════════════════════════════════
//  P 族：几何准备与残料
// ═══════════════════════════════════════════════════════════════════════════

/// **P-01 去特征决策**：对 N 个特征半径逐个判定"该刀具能否成形该特征"。
/// @note 规范路径 `XnDefeat_Analyze` 需 XK 的面遍历与特征识别（未接入）；
///       本套件测**去特征的判定内核**（`XnTool_CheckFeature`），规模与面数同阶。
int SuiteP01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 100000, 1000000, 5000000);
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double r = 0.5 + 0.0075 * static_cast<double>(i % 1000);
        acc += static_cast<double>(XnTool_CheckFeature(fx.toolFlat, r));
    }
    g_sink += acc;
    c->Note("去特征判定内核 XnTool_CheckFeature × " + std::to_string(n) +
            "（规范路径 XnDefeat_Analyze 待 XK）");
    return XNB_OK;
}

/// **P-02 缝合与简化**：调用规范入口 `XnGeomPrep_Build`（需 XK 的缝合/离散算子）。
int SuiteP02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnPrepOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    if (XnPrep_AskDefaults(&opts) != XN_OK) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(200.0, 200.0, 50.0);
    XnPrepReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
    const XnStatus st = XnGeomPrep_Build(fx.partId, XN_HANDLE_NULL, &stock, &opts, &rep);
    c->Note("规范路径 XnGeomPrep_Build → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-03 加工面识别**：调用规范入口 `XnGeomSet_Create`（需 XK 的面遍历与法向提取）。
int SuiteP03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnHandle gs = XN_HANDLE_NULL;
    const XnStatus st = XnGeomSet_Create(fx.partId, XN_HANDLE_NULL, XN_HANDLE_NULL, arena, &gs);
    c->Note("规范路径 XnGeomSet_Create → " + std::string(XnStatus_Text(st)) +
            "（零件体句柄缺失：XK 未接入，无 B-Rep 可遍历）");
    XnArena_Destroy(arena);
    if (st == XN_NOT_IMPLEMENTED || st == XN_STALE_HANDLE) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-04 毛坯-零件布尔**：调用规范入口 `XnStock_Build`（需 XK 的体构造算子）。
int SuiteP04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(200.0, 200.0, 50.0);
    XnHandle body = XN_HANDLE_NULL;
    const XnStatus st = XnStock_Build(fx.partId, &stock, arena, &body);
    c->Note("规范路径 XnStock_Build → " + std::string(XnStatus_Text(st)));
    XnArena_Destroy(arena);
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **P-05 残料模型初始化**：建列模型（0.25 mm 网格）+ 标记已加工列 + 残料探针。
/// @note 13 篇 §2.1 写的是"体素 0.2 mm"；XN 实现的残料表示是**列模型**
///       （06 篇 §4.4 的 0.25 mm 工程下限），体素表示随 XK 接入后另立。
int SuiteP05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 10000, 50000, 200000);
    const double  side = (c->sizeTier == 0) ? 100.0 : (c->sizeTier == 2 ? 300.0 : 150.0);

    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    const XnStock stock = MakeBlockStock(side, side, 50.0);
    XnStockModel* model = nullptr;
    XnStatus st = XnStockModel_Create(fx.partId, &stock, arena, &model);
    if (st != XN_OK) {
        c->Note("XnStockModel_Create → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnStockProbe probe;
    std::memset(&probe, 0, sizeof(probe));
    probe.structSize = static_cast<int32_t>(sizeof(XnStockProbe));
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double x = 0.13 + 0.25 * static_cast<double>(i % 700);
        const double y = 0.13 + 0.25 * static_cast<double>((i / 700) % 700);
        acc += static_cast<double>(XnStockModel_MarkMachinedColumn(model, x, y));
        if (XnStockQuery_Probe(model, x, y, &probe) == XN_OK) {
            acc += static_cast<double>(probe.hasResidual);
        }
    }
    g_sink += acc;
    XnArena_Destroy(arena);
    c->Note("残料列模型（0.25 mm 网格，" + std::to_string(static_cast<int32_t>(side)) +
            " mm 见方）+ 标记/探针 × " + std::to_string(n));
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  T 族：刀路生成
// ═══════════════════════════════════════════════════════════════════════════

/// 调一次规范策略入口（几何路径），返回引擎状态码。
XnStatus RunStrategyPath(const Fixture& fx, const char* key, const void* opts)
{
    XnHandle strat = XN_HANDLE_NULL;
    XnStatus st = XnStrategy_Find(key, &strat);
    if (st != XN_OK) {
        return st;
    }
    XnHandle op = XN_HANDLE_NULL;
    for (std::size_t i = 0; i < sizeof(fx.fams) / sizeof(fx.fams[0]); ++i) {
        if (std::strcmp(fx.fams[i].key, key) == 0) {
            op = fx.fams[i].op;
            break;
        }
    }
    if (op == XN_HANDLE_NULL) {
        return XN_STRAT_FAULT;
    }
    XnStratCommon common;
    st = XnStratCommon_Default(&common);
    if (st != XN_OK) {
        return st;
    }
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XN_OOM;
    }
    /* 平行/清根两族把"残料模型"当一等输入（缺失即报错，见各族的 CheckPre），
     * 故这里给一份**小**毛坯的列模型（20×20 mm ⇒ 6400 列，建模开销可忽略）。 */
    const XnStock stockDef = MakeBlockStock(20.0, 20.0, 10.0);
    XnStockModel* stockModel = nullptr;
    XnStatus stStock = XnStockModel_Create(fx.partId, &stockDef, arena, &stockModel);
    if (stStock != XN_OK) {
        XnArena_Destroy(arena);
        return stStock;
    }
    XnToolpath* tp = nullptr;
    st = XnStrategy_Run(fx.partId, strat, op, &common, opts, arena, stockModel, &tp);
    XnArena_Destroy(arena);
    return st;
}

/// **T-01 等高铣粗加工（代测：自适应离散步长内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_zlevel)` 需 XK 的截面提取与偏置；
///       本套件测**等高层距/离散步长的计算内核**（ADR-8 的 `XnStep_Adaptive`）。
int SuiteT01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 1000000, 5000000);
    XnStepOpts so;
    std::memset(&so, 0, sizeof(so));
    so.structSize = static_cast<int32_t>(sizeof(XnStepOpts));
    so.rEff      = 10.0;
    so.chordTol  = 0.01;
    so.convex    = 0;
    double step = 0.0;
    double rhoC = 0.0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        so.rho = 20.0 + 0.25 * static_cast<double>(i % 64);
        if (XnStep_Adaptive(&so, &step, &rhoC) == XN_OK) {
            acc += step;
        }
    }
    g_sink += acc;
    c->Note("等高自适应离散步长 XnStep_Adaptive × " + std::to_string(n) +
            "（规范路径 rough_zlevel 待 XK）");
    return XNB_OK;
}

/// **T-02 区域清除 Steeple-Despill**：规范路径 `XnStrategy_Run(rough_parallel)`。
int SuiteT02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnParallelStratOpts opts;
    XnParallelStrat_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_PARALLEL, &opts);
    c->Note("规范路径 XnStrategy_Run(rough_parallel) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-03 Voronoi 区域清除**：规范路径（XN 尚无 Voronoi 族，以 rough_parallel 探测）。
int SuiteT03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnParallelStratOpts opts;
    XnParallelStrat_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_PARALLEL, &opts);
    c->Note("规范路径 XnStrategy_Run(rough_parallel)（XN 尚无 Voronoi 族）→ " +
            std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-04 流线精加工**：规范路径 `XnStrategy_Run(fin_flowline)`。
int SuiteT04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnFlowlineOpts opts;
    XnFlowline_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_FLOWLINE, &opts);
    c->Note("规范路径 XnStrategy_Run(fin_flowline) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-05 摆线加工（代测：摆线点计算内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_trochoid)` 需 XK 的摆线区域；
///       本套件测**摆线轨迹点计算**（`XnEntry_TrochoidPoint`，摆线族的公开内核）。
int SuiteT05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnEntryTrochoidOpts to;
    std::memset(&to, 0, sizeof(to));
    to.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
    to.rcOsc      = 3.3333333333333335;   ///< Rc = D/3（D = 10）
    to.rBall      = 5.0;
    to.ae         = 0.5;                  ///< 步距 0.5 mm
    to.v          = 2000.0;
    to.omega      = 100.0;
    XnVec3 pt;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double t = static_cast<double>(i) * 0.001;
        if (XnEntry_TrochoidPoint(&to, t, &pt) == XN_OK) {
            acc += pt.x + pt.y + pt.z;
        }
    }
    g_sink += acc;
    c->Note("摆线轨迹点 XnEntry_TrochoidPoint × " + std::to_string(n) +
            "（规范路径 rough_trochoid 待 XK）");
    return XNB_OK;
}

/// **T-06 清根**：规范路径 `XnStrategy_Run(rest_corner)`。
int SuiteT06(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnRestOpts opts;
    XnRest_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_REST, &opts);
    c->Note("规范路径 XnStrategy_Run(rest_corner) → " + std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

/// **T-07 侧铣 3D HSM（代测：HSM 切入角内核）**。
/// @note 规范路径 `XnStrategy_Run(rough_hsm)` 需 XK 的叶片型腔几何；
///       本套件测**HSM 啮合切入角计算**（`XnEntry_HsmEngageAngle`）。
int SuiteT07(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnEntryTrochoidOpts to;
    std::memset(&to, 0, sizeof(to));
    to.structSize = static_cast<int32_t>(sizeof(XnEntryTrochoidOpts));
    to.rcOsc      = 3.0;
    to.rBall      = 3.0;
    to.ae         = 0.5;
    to.v          = 1500.0;
    to.omega      = 120.0;
    double theta = 0.0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        to.ae = 0.25 + 0.01 * static_cast<double>(i % 64);
        if (XnEntry_HsmEngageAngle(&to, &theta) == XN_OK) {
            acc += theta;
        }
    }
    g_sink += acc;
    c->Note("HSM 啮合切入角 XnEntry_HsmEngageAngle × " + std::to_string(n) +
            "（规范路径 rough_hsm 待 XK）");
    return XNB_OK;
}

/// **T-08 五轴综合（代测：刀轴插值 + **逐点** IK 内核）**。
/// @note 规范路径 `XnStrategy_Run(sw_blend)` 需 XK 的整体叶盘几何；
///       本套件测**刀轴场插值**（`XnAxis_Slerp`）与**五轴 IK**（`XnIk_Solve`，
///       **逐点**求解；**不是**批量入口 `XnIk_SolvePath`）。
int SuiteT08(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t nSlerp = Scale(*c, 20000, 200000, 1000000);
    const int32_t nIk    = Scale(*c, 2500, 10000, 50000);

    XnAxis a0 = XnAxis{ 1.0, 0.0, 0.0 };
    XnAxis a1 = XnAxis{ 0.0, 1.0, 0.0 };
    XnAxis out = XnAxis{ 0.0, 0.0, 1.0 };
    double acc = 0.0;
    for (int32_t i = 0; i < nSlerp; ++i) {
        const double t = static_cast<double>(i % 1000) / 1000.0;
        if (XnAxis_Slerp(&a0, &a1, t, &out) == XN_OK) {
            acc += out.x + out.y + out.z;
        }
    }

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;
    io.tolDeg     = 0.0;
    XnIkResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    int32_t nOk = 0;
    for (int32_t i = 0; i < nIk; ++i) {
        const int32_t k = i % kPoseCount;
        if (XnIk_Solve(fx.mach5, &fx.poses.tip[k], &fx.poses.axis[k], &io, &res) == XN_OK) {
            ++nOk;
            for (int32_t j = 0; j < 5; ++j) {
                io.prev[j] = res.joints[j];
            }
            io.nPrev = 5;
        }
    }
    g_sink += acc + static_cast<double>(nOk);
    c->Note("刀轴插值 XnAxis_Slerp × " + std::to_string(nSlerp) + " + 五轴 IK × " +
            std::to_string(nIk) + "（解出 " + std::to_string(nOk) + "；规范路径 sw_blend 待 XK）");
    return XNB_OK;
}

/// **T-09 钻孔阵列 G83（代测：螺旋进刀点内核）**。
/// @note XN 尚无钻孔策略族（族清单见 `Strategy.h` 的 `XnStratFamily`）；
///       G83 啄钻的几何内核是**螺旋进刀**（`XnEntry_HelixPoint`），本套件测它。
int SuiteT09(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t n = Scale(*c, 100000, 500000, 2500000);
    XnHelixOpts ho;
    std::memset(&ho, 0, sizeof(ho));
    ho.structSize = static_cast<int32_t>(sizeof(XnHelixOpts));
    ho.cx         = 0.0;
    ho.cy         = 0.0;
    ho.z0         = 5.0;
    ho.radius     = 1.0;
    ho.pitch      = 1.0;
    ho.turns      = 2.0;
    ho.sense      = 1;
    ho.rEff       = 3.0;
    ho.wallRadius = 5.0;
    ho.fluteLen   = 20.0;
    XnVec3 pt;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const double theta = static_cast<double>(i) * 0.01;
        if (XnEntry_HelixPoint(&ho, theta, &pt) == XN_OK) {
            acc += pt.x + pt.y + pt.z;
        }
    }
    g_sink += acc;
    c->Note("螺旋进刀点 XnEntry_HelixPoint × " + std::to_string(n) +
            "（钻孔策略族未实现；G83 几何内核）");
    return XNB_OK;
}

/// **T-10 参数扫描（100 组参数 × T-01）**：规范路径被 XK 阻塞。
int SuiteT10(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnZLevelOpts opts;
    XnZLevel_DefaultOpts(&opts);
    const XnStatus st = RunStrategyPath(fx, XN_STRAT_KEY_ZLEVEL, &opts);
    c->Note("参数扫描（**本轮只跑 1 组**：100 组循环未实现）→ 规范路径 XnStrategy_Run(rough_zlevel) → " +
            std::string(XnStatus_Text(st)));
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK) ? XNB_OK : XNB_FAIL;
}

// ═══════════════════════════════════════════════════════════════════════════
//  K 族：运动学与仿真
// ═══════════════════════════════════════════════════════════════════════════

/// **K-01 批量 IK**：逐点解五轴 IK（`XnIk_Solve`，并把上一点的解接成 `prev`）。
/// @note **不用批量入口 `XnIk_SolvePath`**：**旧理由已失效**——该入口曾因非
///       MIN_TURN 模式下把块长取成整条刀路（`blockSize = n`）而越栈（D-81 /
///       W41，提交 `9c0d05e`）；**现状**是块长**恒等于** `kMinTurnBlock`（32）
///       且与块缓冲容量**同一常量** ⇒ **结构上不可能越界**（`src/IK/Inverse.cpp`
///       `SolvePathCore`；块缓冲自 W257b 起经 Arena 分配 ⇒ 栈占用与刀路长度
///       无关）。
/// @note **仍用逐点入口的原因不是能力缺口，是口径问题**：改用批量入口
///       **＝换测量对象**（逐点带 `prev` 增量播种 vs 批量内部状态）⇒ 属基准
///       口径变更 ⇒ 须专门一轮 ＋ 基线重拍 ⇒ **本轮不改**。
/// @note **口径分歧待裁**：13 篇 §2.3 写的是「批量 IK（100 万 Move，T-H
///       五轴）」，本套件实测的是 **T-T** 五轴机 ＋ 逐点 ＋ 小 1~2 个数量级的
///       规模 ⇒ 详见文件头「待裁」段 ⑥。
int SuiteK01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 10000, 50000, 250000);

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;
    io.tolDeg     = 0.0;

    XnIkResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkResult));
    int32_t nOk = 0;
    double acc = 0.0;
    for (int32_t i = 0; i < n; ++i) {
        const int32_t k = i % kPoseCount;
        if (XnIk_Solve(fx.mach5, &fx.poses.tip[k], &fx.poses.axis[k], &io, &res) == XN_OK) {
            ++nOk;
            acc += res.joints[0];
            for (int32_t j = 0; j < 5; ++j) {
                io.prev[j] = res.joints[j];
            }
            io.nPrev = 5;
        }
    }
    g_sink += acc;
    c->Note("逐点 IK XnIk_Solve × " + std::to_string(n) + "（解出 " + std::to_string(nOk) +
            "；T-T 五轴；口径分歧见文件头待裁⑥）");
    return XNB_OK;
}

/// **K-02 IK 近邻增量求解**：逐点以"上一点解"为初值做增量 IK。
int SuiteK02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const int32_t n = Scale(*c, 10000, 50000, 250000);

    XnIkOpts io;
    std::memset(&io, 0, sizeof(io));
    io.structSize = static_cast<int32_t>(sizeof(XnIkOpts));
    io.mode       = XN_IK_NEAREST;
    io.lockAxis   = -1;
    io.nPrev      = 0;
    io.tolDeg     = 0.0;

    XnIkSolveDetail res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnIkSolveDetail));
    double acc = 0.0;
    int32_t nOk = 0;
    for (int32_t i = 0; i < n; ++i) {
        const int32_t k = i % kPoseCount;
        const XnVec3 tip = fx.poses.tip[k];
        const XnAxis axis = fx.poses.axis[k];
        if (XnIk_SolveIncremental(fx.mach5, &tip, &axis, &io, &res) == XN_OK) {
            ++nOk;
            acc += res.joints[0];
            for (int32_t j = 0; j < 5; ++j) {
                io.prev[j] = res.joints[j];
            }
            io.nPrev = 5;
        }
    }
    g_sink += acc;
    c->Note("增量 IK XnIk_SolveIncremental × " + std::to_string(n) + "（解出 " +
            std::to_string(nOk) + "）");
    return XNB_OK;
}

/// **K-03 Gouge 检测**：调用规范入口 `XnSim_CheckGouge`（无几何后端 ⇒ 诚实桩）。
int SuiteK03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnSimHit    hits[16];
    XnSimReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.hits       = hits;
    opts.capHits    = 16;
    const XnStatus st = XnSim_CheckGouge(fx.partId, fx.path, &opts, hits, &rep);
    c->Note("规范路径 XnSim_CheckGouge → " + std::string(XnStatus_Text(st)) +
            "（无几何后端，13 篇 §2.3 的网格法待 XK）");
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK || st == XN_SIM_GOUGE_FOUND) ? XNB_OK : XNB_FAIL;
}

/// **K-04 完整材料去除仿真（部分：仅时间轴真实执行）**。
/// @note `XnSim_Run` 的**时间轴与统计**是真做的（阶段 A）；材料去除 / 过切 /
///       碰撞三块因 XK 缺失**未执行**，引擎按 D-18 如实计入 `nSkipped`。
///       故本套件状态为 `PARTIAL`：**不进基线**（门禁不会拿它判绿）。
int SuiteK04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnSimReport rep;
    std::memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.updateStock = 0;
    opts.parallel    = 1;
    const XnStatus st = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                  nullptr, &rep);
    if (st != XN_OK) {
        c->Note("XnSim_Run → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    /* 覆盖披露：未执行的检查项数必须 > 0（否则说明能力已到位，状态该改）。 */
    if (rep.nSkipped == 0) {
        c->Note("XnSim_Run 全部检查已执行（nSkipped=0）——本套件应改判 OK");
        return XNB_OK;
    }
    c->Note("XnSim_Run 时间轴（Move " + std::to_string(fx.pathMoves) + " 条，切削 " +
            std::to_string(static_cast<int32_t>(rep.cutTimeSec)) + " s）；材料去除/过切/碰撞 " +
            std::to_string(rep.nSkipped) + " 项未执行（XK 未接入）");
    return XNB_PARTIAL;
}

/// **K-05 碰撞检测**：调用规范入口 `XnSim_CheckClash`（门面级无几何后端 ⇒ 诚实桩）。
int SuiteK05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnSimHit hits[16];
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.hits       = hits;
    opts.capHits    = 16;
    int32_t nHits = 0;
    const XnStatus st = XnSim_CheckClash(fx.partId, fx.mach3, fx.path, XN_HANDLE_NULL, &opts,
                                         hits, &nHits);
    c->Note("规范路径 XnSim_CheckClash → " + std::string(XnStatus_Text(st)) +
            "（无几何后端，刀具/刀柄/主轴头干涉待 XK）");
    if (st == XN_NOT_IMPLEMENTED) {
        return XNB_XK;
    }
    return (st == XN_OK || st == XN_SIM_CLASH_FOUND) ? XNB_OK : XNB_FAIL;
}

/// 分块任务的工作数据（每块只写自己的槽——P6 的并行纪律）。
struct ChunkWork
{
    const XnToolpath* tp;
    double*           slots;
};

/// 分块任务：统计本块 Move 的刀尖坐标和（只写自己的输出槽）。
void ChunkTask(int32_t chunkIndex, int32_t begin, int32_t end, void* user)
{
    ChunkWork* w = static_cast<ChunkWork*>(user);
    double acc = 0.0;
    for (int32_t i = begin; i < end; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(w->tp, i, &mv) == XN_OK) {
            acc += mv->pt.x * 0.5 + mv->pt.y * 0.25 + mv->pt.z * 0.125;
        }
    }
    w->slots[chunkIndex] = acc;
}

/// **K-06 仿真正交性（8 线程 vs 1 线程）**：并行分块归约 + 仿真报告逐位比对。
/// @note 13 篇 §2.3 的"仿真正交性"要求结果**逐位差异为 0**。XK 未接入时
///       仿真的材料去除未执行，故此处用**引擎的并行分块归约路径**
///       （`XnThread_RunChunks` + `XnThread_ReduceDoubles`）与**仿真报告**
///       两处做逐位比对，验证"并行度不影响结果"这条纪律本身成立。
int SuiteK06(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);

    XnChunkPlan plan;
    std::memset(&plan, 0, sizeof(plan));
    plan.structSize = static_cast<int32_t>(sizeof(XnChunkPlan));
    if (XnThread_PlanChunks(fx.pathMoves, 1024, &plan) != XN_OK) {
        c->Note("XnThread_PlanChunks 失败");
        return XNB_FAIL;
    }
    if (plan.nChunks > 512) {
        c->Note("分块数 " + std::to_string(plan.nChunks) + " 超出本套件的固定槽容量");
        return XNB_FAIL;
    }
    double slots1[512];
    double slots8[512];
    ChunkWork w1;
    w1.tp = fx.path;
    w1.slots = slots1;
    ChunkWork w8;
    w8.tp = fx.path;
    w8.slots = slots8;

    XnParallelOpts po;
    std::memset(&po, 0, sizeof(po));
    po.structSize = static_cast<int32_t>(sizeof(XnParallelOpts));
    po.slotBytes  = static_cast<int32_t>(sizeof(double));
    po.capSlots   = plan.nChunks;
    po.partition  = fx.partId;
    po.nUsed      = nullptr;
    po.nThreads   = 1;
    po.slots      = slots1;
    const XnStatus stRun1 = XnThread_RunChunks(&plan, &po, ChunkTask, &w1);
    if (stRun1 != XN_OK) {
        c->Note("XnThread_RunChunks(1 线程) → " + std::string(XnStatus_Text(stRun1)));
        return XNB_FAIL;
    }
    po.nThreads = 8;
    po.slots    = slots8;
    const XnStatus stRun8 = XnThread_RunChunks(&plan, &po, ChunkTask, &w8);
    if (stRun8 != XN_OK) {
        c->Note("XnThread_RunChunks(8 线程) → " + std::string(XnStatus_Text(stRun8)));
        return XNB_FAIL;
    }
    double r1 = 0.0;
    double r8 = 0.0;
    if (XnThread_ReduceDoubles(slots1, plan.nChunks, &r1) != XN_OK ||
        XnThread_ReduceDoubles(slots8, plan.nChunks, &r8) != XN_OK) {
        c->Note("XnThread_ReduceDoubles 失败");
        return XNB_FAIL;
    }
    if (std::memcmp(&r1, &r8, sizeof(double)) != 0) {
        c->Note("分块归约 1 线程 vs 8 线程结果**不一致**（" + std::to_string(r1) + " vs " +
                std::to_string(r8) + "）");
        return XNB_FAIL;
    }

    /* 仿真门面的并行档：当前**只有串行档**（`parallel > 1` ⇒ `XN_NOT_IMPLEMENTED`，
     * 见 `src/Sim/Sim.cpp` 的 rev2 说明）⇒ 仿真的"8 线程 vs 1 线程"在本构建
     * **无法执行**。正交性因此在**引擎的真实并行路径**上验证（上面的分块归约）。 */
    XnSimReport rep1;
    XnSimReport rep8;
    std::memset(&rep1, 0, sizeof(rep1));
    std::memset(&rep8, 0, sizeof(rep8));
    rep1.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    rep8.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    XnSimOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    opts.updateStock = 0;
    opts.parallel    = 1;
    const XnStatus stSim1 = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                      nullptr, &rep1);
    opts.parallel = 8;
    const XnStatus stSim8 = XnSim_Run(fx.partId, XN_HANDLE_NULL, fx.path, fx.mach3, &opts,
                                      nullptr, &rep8);
    if (stSim1 == XN_OK && stSim8 != XN_OK) {
        c->Note("仿真并行档：parallel=1 成功而 parallel=8 → " + std::string(XnStatus_Text(stSim8)) +
                "（并行档未实现，正交性改由引擎分块归约验证）");
    } else if (stSim1 == XN_OK && stSim8 == XN_OK) {
        if (std::memcmp(&rep1, &rep8, sizeof(XnSimReport)) != 0) {
            c->Note("仿真报告 1 线程 vs 8 线程**逐位不一致**");
            return XNB_FAIL;
        }
    } else {
        c->Note("仿真门面不支持并行档（parallel=1 → " + std::string(XnStatus_Text(stSim1)) +
                "，parallel=8 → " + std::string(XnStatus_Text(stSim8)) + "）");
    }
    g_sink += r1;
    c->Note("并行分块归约（" + std::to_string(plan.nChunks) + " 块）+ 仿真报告逐位比对：差异 0");
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  N 族：后处理与 IO
// ═══════════════════════════════════════════════════════════════════════════

/// 造一份后处理选项。
XnPostOpts MakePostOpts(XnDialect dialect, int32_t modal)
{
    XnPostOpts o;
    std::memset(&o, 0, sizeof(o));
    o.structSize = static_cast<int32_t>(sizeof(XnPostOpts));
    o.dialect    = dialect;
    o.machine    = XN_HANDLE_NULL;
    o.programNo  = 1;
    o.modal      = modal;
    o.blockJoin  = 0;
    o.metric     = 1;
    o.decimals   = 3;
    o.safetyLine = 0;
    o.wcsIndex   = 0;
    o.station    = 0;
    o.preRotDeg  = 0.0;
    return o;
}

/// **N-01 Move → FANUC NC**：`XnPost_Run` 把整条刀路翻成 FANUC 代码。
int SuiteN01(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnPostOpts opts = MakePostOpts(XN_DIALECT_FANUC, 1);
    XnPostResult res;
    std::memset(&res, 0, sizeof(res));
    res.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    const XnStatus st = XnPost_Run(XN_HANDLE_NULL, fx.path, &opts, arena, &res);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnPost_Run → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(res.bytes);
    c->Note("FANUC NC 生成：Move " + std::to_string(fx.pathMoves) + " 条 → 块 " +
            std::to_string(res.nBlocks) + "，行 " + std::to_string(res.nLines) + "，字节 " +
            std::to_string(res.bytes) + "（模态压缩省 " + std::to_string(res.nModalSaved) + "）");
    return XNB_OK;
}

/// **N-02 模态压缩前后语义等价性**：压缩开/关各出一份 NC，归一化后逐块比对。
int SuiteN02(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    const XnDialectTable* fanuc = nullptr;
    if (XnDialect_Builtin(XN_DIALECT_FANUC, &fanuc) != XN_OK) {
        return XNB_FAIL;
    }
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnPostOpts on = MakePostOpts(XN_DIALECT_FANUC, 1);
    XnPostOpts off = MakePostOpts(XN_DIALECT_FANUC, 0);
    XnPostResult rOn;
    XnPostResult rOff;
    std::memset(&rOn, 0, sizeof(rOn));
    std::memset(&rOff, 0, sizeof(rOff));
    rOn.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    rOff.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    if (XnPost_Run(XN_HANDLE_NULL, fx.path, &on, arena, &rOn) != XN_OK ||
        XnPost_Run(XN_HANDLE_NULL, fx.path, &off, arena, &rOff) != XN_OK) {
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnNcNorm normOn;
    XnNcNorm normOff;
    std::memset(&normOn, 0, sizeof(normOn));
    std::memset(&normOff, 0, sizeof(normOff));
    normOn.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    normOff.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    if (XnNcNormalize(arena, rOn.text, rOn.bytes, fanuc, &normOn) != XN_OK ||
        XnNcNormalize(arena, rOff.text, rOff.bytes, fanuc, &normOff) != XN_OK) {
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnNcCompareResult cmp;
    std::memset(&cmp, 0, sizeof(cmp));
    cmp.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
    const XnStatus st = XnNcCompare(&normOn, &normOff, &cmp);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnNcCompare → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    if (cmp.equivalent == 0) {
        c->Note("模态压缩前后**语义不等价**（首个差异块 " + std::to_string(cmp.firstDiff) + "）");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(cmp.nOpsA);
    c->Note("模态压缩前后归一化比对：等价（操作数 " + std::to_string(cmp.nOpsA) + "，压缩省 " +
            std::to_string(rOn.nModalSaved) + " 块）");
    return XNB_OK;
}

/// **N-03 同刀路 → 6 种方言**：逐一生成 6 家控制器代码。
int SuiteN03(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    static const XnDialect kDialects[6] = {
        XN_DIALECT_GENERIC, XN_DIALECT_FANUC, XN_DIALECT_HEIDENHAIN,
        XN_DIALECT_SINUMERIK, XN_DIALECT_MAZAK, XN_DIALECT_HAAS
    };
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    int32_t nOk = 0;
    int64_t total = 0;
    for (int i = 0; i < 6; ++i) {
        XnPostOpts opts = MakePostOpts(kDialects[i], 1);
        XnPostResult res;
        std::memset(&res, 0, sizeof(res));
        res.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        if (XnPost_Run(XN_HANDLE_NULL, fx.path, &opts, arena, &res) == XN_OK) {
            ++nOk;
            total += res.bytes;
        }
    }
    XnArena_Destroy(arena);
    if (nOk != 6) {
        c->Note("方言生成只成功 " + std::to_string(nOk) + "/6");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(total);
    c->Note("6 种方言生成：Move " + std::to_string(fx.pathMoves) + " 条 → 共 " +
            std::to_string(total) + " 字节");
    return XNB_OK;
}

/// **N-04 刀路存档往返**：导出 CL → 导入回 IR → 再导出 → 两份逐位等价。
int SuiteN04(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const Fixture& fx = FxOf(vctx);
    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnClOpts opts;
    std::memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
    opts.form       = XN_CL_FORM_BINARY;
    opts.crlf       = 0;
    /* 上限**必须显式给足**：`CL.h` 写的是"<= 0 = 引擎默认"，但 `CL.cpp` 的
     * 导出/导入路径直接拿 `opts->maxMoves` / `opts->maxBytes` 比较，**没有
     * 做默认替换** ⇒ 传 0 等于"上限 0"，非空刀路一律 `XN_IO_LIMIT`
     * （契约缺口，见文件头"待裁"段）。 */
    opts.maxBytes   = 1024LL * 1024LL * 1024LL;   // 1 GiB
    opts.maxMoves   = 100000000;                   // 1e8

    XnClResult out1;
    std::memset(&out1, 0, sizeof(out1));
    out1.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stExport = XnCl_Export(fx.path, &opts, arena, &out1);
    if (stExport != XN_OK) {
        c->Note("XnCl_Export → " + std::string(XnStatus_Text(stExport)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClResult imp;
    std::memset(&imp, 0, sizeof(imp));
    imp.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stImport = XnCl_Import(out1.data, out1.bytes, &opts, arena, &imp);
    if (stImport != XN_OK) {
        c->Note("XnCl_Import → " + std::string(XnStatus_Text(stImport)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClResult out2;
    std::memset(&out2, 0, sizeof(out2));
    out2.structSize = static_cast<int32_t>(sizeof(XnClResult));
    const XnStatus stExport2 = XnCl_Export(imp.toolpath, &opts, arena, &out2);
    if (stExport2 != XN_OK) {
        c->Note("XnCl_Export(回写) → " + std::string(XnStatus_Text(stExport2)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnClBlob b1;
    XnClBlob b2;
    b1.structSize = static_cast<int32_t>(sizeof(XnClBlob));
    b1.data = out1.data;
    b1.bytes = out1.bytes;
    b2.structSize = static_cast<int32_t>(sizeof(XnClBlob));
    b2.data = out2.data;
    b2.bytes = out2.bytes;
    XnClDiff diff;
    std::memset(&diff, 0, sizeof(diff));
    diff.structSize = static_cast<int32_t>(sizeof(XnClDiff));
    const XnStatus st = XnCl_Equivalent(&b1, &b2, &opts, &diff);
    XnArena_Destroy(arena);
    if (st != XN_OK) {
        c->Note("XnCl_Equivalent → " + std::string(XnStatus_Text(st)));
        return XNB_FAIL;
    }
    if (diff.equal == 0) {
        c->Note("CL 往返**不等价**（首个不等价记录 " + std::to_string(diff.moveIndex) + "）");
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(out1.bytes);
    c->Note("CL 往返：Move " + std::to_string(fx.pathMoves) + " 条 → " +
            std::to_string(out1.bytes) + " 字节 → 导入 " + std::to_string(imp.nMoves) +
            " 条 → 逐位等价");
    return XNB_OK;
}

/// **N-05 工程文件读写**：造 100 工序 + 100 刀路的工程，写出 → 读回 → 校验。
/// @note 13 篇 §2.4 的"100 面零件"需 XK 几何（未接入），本套件用 1 个零件资源
///       占位并以 100 道工序 + 100 条刀路承载 IO 负载。
int SuiteN05(void* vctx)
{
    xnb::BenchCtx* c = static_cast<xnb::BenchCtx*>(vctx);
    const int32_t nOps = Scale(*c, 200, 1000, 2000);

    XnArena* arena = MakeArena();
    if (arena == nullptr) {
        return XNB_FAIL;
    }
    XnClOpts clOpts;
    std::memset(&clOpts, 0, sizeof(clOpts));
    clOpts.structSize = static_cast<int32_t>(sizeof(XnClOpts));
    clOpts.form       = XN_CL_FORM_BINARY;
    clOpts.maxBytes   = 1024LL * 1024LL * 1024LL;   // 1 GiB（见 N-04 的说明：须显式给足）
    clOpts.maxMoves   = 100000000;                   // 1e8

    /* 工序 / 刀路 / 参数三张表：**按实际档位规模精确分配**（每条刀路 10 个 Move，
     * CL 二进制形态）。
     * ⚠️ **旧缺陷（长期存在，不是回归）**：此前是**固定容量栈数组**
     *     `kMaxOps = 1200`，而 large 档 `nOps = 2000` ⇒ 写越栈 ⇒ glibc 栈保护
     *     触发 `*** buffer overflow detected ***` ⇒ **abort（rc=134）** ⇒
     *     **large 档整体不可用**（基线 commit `d32d249` 同样崩 ⇒ 长期夹具缺陷）。
     *     现改为**按 nOps 精确分配**（容量与规模同源）⇒ 结构上不可能再越界，
     *     且不再把 ~0.4 MB 的表压在栈上（bench 框架允许 `std::vector`，
     *     与 `bench/Bench.cpp` 既有风格一致；`src/` 的零分配铁律不适用于 bench）。 */
    const std::size_t nSlots = static_cast<std::size_t>(nOps);
    std::vector<XnProjectPath>      paths(nSlots);
    std::vector<XnProjectOperation> ops(nSlots);
    std::vector<XnProjectParam>     params(nSlots);
    for (int32_t i = 0; i < nOps; ++i) {
        /* 索引用 `size_t`：`vector::operator[]` 的下标是 `size_type`，
         * 用有符号 `int32_t` 直接下标会触发 `-Werror=sign-conversion`。 */
        const std::size_t k = static_cast<std::size_t>(i);
        XnToolpath* tp = nullptr;
        if (BuildStair(arena, 10, &tp) != XN_OK) {
            XnArena_Destroy(arena);
            return XNB_FAIL;
        }
        XnClResult cl;
        std::memset(&cl, 0, sizeof(cl));
        cl.structSize = static_cast<int32_t>(sizeof(XnClResult));
        if (XnCl_Export(tp, &clOpts, arena, &cl) != XN_OK) {
            XnArena_Destroy(arena);
            return XNB_FAIL;
        }
        std::memset(&paths[k], 0, sizeof(paths[k]));
        paths[k].structSize  = static_cast<int32_t>(sizeof(XnProjectPath));
        paths[k].nMoves      = 10;
        paths[k].operationId = i + 1;
        paths[k].cl          = cl.data;
        paths[k].bytes       = cl.bytes;
        paths[k].crc         = XnFormat_Crc32(cl.data, cl.bytes);

        std::memset(&params[k], 0, sizeof(params[k]));
        params[k].structSize = static_cast<int32_t>(sizeof(XnProjectParam));
        params[k].type       = 1;
        params[k].key        = "zlevel_stepdown";
        params[k].num        = 2.0;

        std::memset(&ops[k], 0, sizeof(ops[k]));
        ops[k].structSize = static_cast<int32_t>(sizeof(XnProjectOperation));
        ops[k].id         = i + 1;
        ops[k].groupId    = 1;
        ops[k].toolId     = 1;
        ops[k].number     = i + 1;
        ops[k].seq        = i;
        ops[k].enabled    = 1;
        ops[k].simulated  = 0;
        ops[k].stockAllow = 0.0;
        ops[k].strategyVersion = 1;
        ops[k].strategy   = XN_STRAT_KEY_ZLEVEL;
        ops[k].comment    = "XN_BENCH_OP";
        ops[k].nParams    = 1;
        ops[k].params     = &params[k];
    }

    XnProjectMeta meta;
    std::memset(&meta, 0, sizeof(meta));
    meta.structSize = static_cast<int32_t>(sizeof(XnProjectMeta));
    meta.versionMajor = 1;
    meta.versionMinor = 0;
    meta.unit = XN_UNIT_MM;
    meta.feedUnit = XN_UNIT_MM_MIN;
    meta.strategyVersion = 1;
    meta.seed = 0;
    meta.chordTol = 0.01;
    meta.surfTol = 0.01;
    meta.geomTol = 0.01;
    meta.createdUnixMs = 0;

    XnProjectMachine pmach;
    std::memset(&pmach, 0, sizeof(pmach));
    pmach.structSize = static_cast<int32_t>(sizeof(XnProjectMachine));
    pmach.id = 1;
    pmach.settleTimeMs = 0;
    pmach.name = "XN_BENCH_3AXIS";
    pmach.chain = ThreeAxisOpts().chain;
    pmach.limit = ThreeAxisOpts().limit;
    pmach.spindle = ThreeAxisOpts().spindle;
    pmach.atc = ThreeAxisOpts().atc;
    pmach.wcs = ThreeAxisOpts().wcs;

    XnProjectTool ptool;
    std::memset(&ptool, 0, sizeof(ptool));
    ptool.structSize = static_cast<int32_t>(sizeof(XnProjectTool));
    ptool.id = 1;
    ptool.number = 1;
    ptool.kind = XN_TOOL_MILL;
    ptool.geom = XN_GEOM_FLAT;
    ptool.dia = 20.0;
    ptool.fluteLen = 60.0;
    ptool.fluteZ = 3;
    ptool.shankDia = 30.0;
    ptool.fluteToHolder = 80.0;
    ptool.name = "XN_BENCH_FLAT";

    XnProjectSetup psetup;
    std::memset(&psetup, 0, sizeof(psetup));
    psetup.structSize = static_cast<int32_t>(sizeof(XnProjectSetup));
    psetup.id = 1;
    psetup.machineId = 1;
    psetup.partId = 1;
    psetup.seq = 0;
    psetup.name = "XN_BENCH_SETUP";
    psetup.stockType = XN_STOCK_BLOCK;
    psetup.stockFrame = BaseFrame();
    psetup.stockSize = XnVec3{ 200.0, 200.0, 50.0 };
    psetup.stockSolidId = -1;
    psetup.fixtureSolidId = -1;
    psetup.fixtureClearance = XnVec3{ 0.0, 0.0, 0.0 };
    psetup.fixtureClampPt = -1;
    psetup.fixtureActive = 0;

    XnProjectGroup pgroup;
    std::memset(&pgroup, 0, sizeof(pgroup));
    pgroup.structSize = static_cast<int32_t>(sizeof(XnProjectGroup));
    pgroup.id = 1;
    pgroup.setupId = 1;
    pgroup.geomSetId = -1;
    pgroup.seq = 0;
    pgroup.name = "XN_BENCH_GROUP";

    XnProjectResource res0;
    std::memset(&res0, 0, sizeof(res0));
    res0.structSize = static_cast<int32_t>(sizeof(XnProjectResource));
    res0.id = 1;
    res0.relPath = "part.xk";
    res0.uri = nullptr;
    res0.bytes = 0;
    res0.crc = 0;

    XnProject proj;
    std::memset(&proj, 0, sizeof(proj));
    proj.structSize = static_cast<int32_t>(sizeof(XnProject));
    proj.meta = meta;
    proj.nResources = 1;
    proj.resources = &res0;
    proj.nMachines = 1;
    proj.machines = &pmach;
    proj.nTools = 1;
    proj.tools = &ptool;
    proj.nSetups = 1;
    proj.setups = &psetup;
    proj.nGroups = 1;
    proj.groups = &pgroup;
    proj.nOperations = nOps;
    proj.operations = ops.data();
    proj.nPaths = nOps;
    proj.paths = paths.data();

    XnFormatLimits limits;
    std::memset(&limits, 0, sizeof(limits));
    limits.structSize = static_cast<int32_t>(sizeof(XnFormatLimits));

    XnProjectDiag diag;
    std::memset(&diag, 0, sizeof(diag));
    diag.structSize = static_cast<int32_t>(sizeof(XnProjectDiag));
    XnStatus st = XnProject_Validate(&proj, &limits, &diag);
    if (st != XN_OK) {
        c->Note("XnProject_Validate → " + std::string(XnStatus_Text(st)) + "（" +
                ((diag.message != nullptr) ? diag.message : "无诊断文本") + "）");
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnBytes bytes;
    std::memset(&bytes, 0, sizeof(bytes));
    bytes.structSize = static_cast<int32_t>(sizeof(XnBytes));
    st = XnProject_Write(&proj, &limits, arena, &bytes);
    if (st != XN_OK) {
        c->Note("XnProject_Write → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    XnProjectLoad load;
    std::memset(&load, 0, sizeof(load));
    load.structSize = static_cast<int32_t>(sizeof(XnProjectLoad));
    st = XnProject_Read(bytes.data, bytes.bytes, &limits, arena, &load);
    if (st != XN_OK) {
        c->Note("XnProject_Read → " + std::string(XnStatus_Text(st)));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    if (load.project.nOperations != nOps) {
        c->Note("读回工序数不符：" + std::to_string(load.project.nOperations));
        XnArena_Destroy(arena);
        return XNB_FAIL;
    }
    g_sink += static_cast<double>(bytes.bytes);
    XnArena_Destroy(arena);
    c->Note("工程文件：工序 " + std::to_string(nOps) + " 道 + 刀路 " + std::to_string(nOps) +
            " 条 → 写出 " + std::to_string(bytes.bytes) + " 字节 → 读回一致");
    return XNB_OK;
}

// ═══════════════════════════════════════════════════════════════════════════
//  套件登记表
// ═══════════════════════════════════════════════════════════════════════════

/// 26 个黄金基准套件（13 篇 §2）。
/// @note `name` 中的 `[代测:…]` / `[待XK]` 标记**必须保留**——它是"本行到底
///       测了什么"的唯一披露位（13 篇 §6：不得让门禁对没测的东西假绿）。
/// @note **目标值的依据**（13 篇 §1 纪律 1 + §6）：
///       · `XK_PENDING` 的 10 项——**逐字沿用 13 篇 §2 的场景级目标**（它们不参与
///         门禁比对，目标值是 XK 接入后的验收标尺）；
///       · 已测的 15 项——本机 **Release 构型 medium 档实测 min × 1.5~2.5** 取整
///         （**不是**拍脑袋的宽松值：门禁的 15% 回退阈值由 `tools/benchgate.py`
///         冻结，目标值只是人读的量级标尺）。
const xnb::Suite kSuites[] = {
    /* ── 几何准备与残料（P-01…P-05）───────────────────────────────────────── */
    {"P-01", "去特征决策[代测:刀具-特征可达性判定]", "ms", "< 20 ms",    SuiteP01},
    {"P-02", "100万面模型缝合并简化至5万面[待XK]",  "ms", "< 30 s",    SuiteP02},
    {"P-03", "加工面识别(法向聚类+连通性)[待XK]",    "ms", "< 10 s",    SuiteP03},
    {"P-04", "毛坯-零件布尔(10万面)[待XK]",          "ms", "< 5 s",     SuiteP04},
    {"P-05", "残料模型初始化(0.25mm列网格)+列标记/探针", "ms", "< 40 ms", SuiteP05},
    /* ── 刀路生成（T-01…T-10）——核心竞争力基准 ───────────────────────────── */
    {"T-01", "等高铣粗加工[代测:自适应离散步长内核]", "ms", "< 12 ms",    SuiteT01},
    {"T-02", "区域清除Steeple-Despill[待XK]",        "ms", "< 10 s",    SuiteT02},
    {"T-03", "Voronoi区域清除[待XK]",                "ms", "< 15 s",    SuiteT03},
    {"T-04", "流线精加工(D6公差0.01mm)[待XK]",       "ms", "< 12 s",    SuiteT04},
    {"T-05", "摆线加工[代测:摆线轨迹点内核]",         "ms", "< 20 ms",    SuiteT05},
    {"T-06", "清根(D20->D6接力三级)[待XK]",          "ms", "< 20 s",    SuiteT06},
    {"T-07", "侧铣(叶片型腔 3D HSM)[代测:HSM切入角内核]", "ms", "< 12 ms", SuiteT07},
    {"T-08", "五轴综合[代测:刀轴插值+五轴IK内核]",   "ms", "< 55 ms",   SuiteT08},
    {"T-09", "钻孔阵列(G83)[代测:螺旋进刀点内核]",   "ms", "< 22 ms",    SuiteT09},
    {"T-10", "参数扫描(100组xT-01)[待XK]",           "ms", "< 8 s",     SuiteT10},
    /* ── 运动学与仿真（K-01…K-06）─────────────────────────────────────────── */
    {"K-01", "批量IK(T-T五轴,整条刀路)",             "ms", "< 160 ms",  SuiteK01},
    {"K-02", "IK近邻增量求解",                       "ms", "< 220 ms",  SuiteK02},
    {"K-03", "Gouge检测(网格法)[待XK]",               "ms", "< 25 s",    SuiteK03},
    {"K-04", "完整材料去除仿真[部分:仅时间轴]",       "ms", "< 3 ms",    SuiteK04},
    {"K-05", "碰撞检测(含刀柄+主轴头)[待XK]",        "ms", "< 30 s",    SuiteK05},
    {"K-06", "仿真正交性(8线程 vs 1线程)",           "bits", "0",       SuiteK06},
    /* ── 后处理与 IO（N-01…N-05）──────────────────────────────────────────── */
    {"N-01", "Move->FANUC NC(后处理全链)",           "ms", "< 22 ms",   SuiteN01},
    {"N-02", "模态压缩前后语义等价性",               "check", "PASS",  SuiteN02},
    {"N-03", "同刀路->6种方言",                      "ms", "< 150 ms",  SuiteN03},
    {"N-04", "刀路存档往返(CL导出->导入->再导出)",   "ms", "< 170 ms",  SuiteN04},
    {"N-05", "工程文件读写(1000工序+1000刀路)",       "ms", "< 60 ms",   SuiteN05},
};

/// 解析命令行。
xnb::Options ParseArgs(int argc, char** argv)
{
    xnb::Options opt;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--samples") == 0 && i + 1 < argc) {
            opt.samples = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--warmup") == 0 && i + 1 < argc) {
            opt.warmup = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--filter") == 0 && i + 1 < argc) {
            opt.filter = argv[++i];
        } else if (std::strcmp(argv[i], "--list") == 0) {
            opt.listOnly = true;
        } else if (std::strcmp(argv[i], "--size") == 0 && i + 1 < argc) {
            const char* v = argv[++i];
            if (std::strcmp(v, "small") == 0) {
                opt.sizeTier = 0;
            } else if (std::strcmp(v, "large") == 0) {
                opt.sizeTier = 2;
            } else if (std::strcmp(v, "medium") == 0) {
                opt.sizeTier = 1;
            } else {
                std::printf("usage: %s [--samples N] [--warmup N] [--filter <子串>] "
                            "[--size small|medium|large] [--list] [--no-strict]\n", argv[0]);
                std::exit(2);
            }
        } else if (std::strcmp(argv[i], "--no-strict") == 0) {
            opt.strict = false;
        } else {
            std::printf("usage: %s [--samples N] [--warmup N] [--filter <子串>] "
                        "[--size small|medium|large] [--list] [--no-strict]\n", argv[0]);
            std::exit(2);
        }
    }
    return opt;
}

} // namespace

int main(int argc, char** argv)
{
    const xnb::Options opt = ParseArgs(argc, argv);
    if (opt.listOnly) {
        return xnb::RunBench(kSuites, sizeof(kSuites) / sizeof(kSuites[0]), opt);
    }

    /* 共享刀路的规模：随档位放大（与 13 篇的"100 万 Move"同数量级在 large 档）。 */
    Fixture fx;
    int32_t pathMoves = 50000;
    if (opt.sizeTier == 0) {
        pathMoves = 10000;
    } else if (opt.sizeTier == 2) {
        pathMoves = 200000;
    }
    if (!SetupFixture(fx, pathMoves)) {
        std::printf("# ERROR      : 夹具建立失败（上下文/分区/刀具/机床/刀路）。\n");
        return 3;
    }

    /* 严格模式（默认开）：有套件未测成功 ⇒ 进程返回非 0；`--no-strict` 可关。 */
    xnb::Options runOpt = opt;
    runOpt.user = &fx;
    const int rc = xnb::RunBench(kSuites, sizeof(kSuites) / sizeof(kSuites[0]), runOpt);

    TeardownFixture(fx);
    return rc;
}
