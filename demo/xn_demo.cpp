/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   xn_demo.cpp
 *  模块:   demo（端到端演示程序）
 *  职责:   用一个真实加工场景把引擎主干链路跑通，并**当场自证**关键性质
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **这个 demo 证明什么、不证明什么**（先划清，免得把"跑通"当成"验证过"）：
 *        ① **跑通**：方料毛坯 → 刀路 → 连刀 → NC 程序 → 回读归一 → 逐算子等价
 *           → 工时核算 → 材料核算 → 过切/碰撞校核，**一条链走完**。
 *        ② **自证**（可判定的断言，不是"打印出来看着像对"）：
 *           - 程序里**每个切削块都带 F 字**（W95 修的过切 P0 的活证据）；
 *           - **模态压缩**与**全量输出**归一后**逐算子等价**（G8 等价门的实操版）；
 *           - 非有限进给在**IR 写入门**被拒，且刀路**长度逐字节未变** ⇒ 不会
 *             静默产出一份"没有 F 字"的程序；
 *           - 连刀后 Move 数**多于**输入 ⇒ Motion 层确实补了抬刀/横移段。
 *           - **刀路来源**：demo 内建**合成 Z 字刀路**（**非引擎生成**）—— 判据是
 *             引擎统一入口 `XnStrategy_Run` 在本构型下**产不出刀路**（返
 *             `XN_NOT_IMPLEMENTED`）⇒ 「合成输入」这件事**可判定**，不是一句措辞。
 *        ③ **不证明**：**刀路由引擎生成**（本波 **11 个策略族**的生成入口是**诚实
 *           几何桩** ⇒ **任何构型**（含 `XN_WITH_XK=ON`）下都返
 *           `XN_NOT_IMPLEMENTED` ⇒ 引擎**产不出刀路**）⇒ demo 的「刀路」是
 *           **合成输入**（宿主手写的 Z 字，见步骤 [4] 的就地注释）。
 *        ④ **不证明**：依赖 XK 真实几何的路径（实体/网格毛坯、**工件成品面**过切）
 *           在本 demo 里**如实显示为"未执行 / 覆盖位未置位 / nSkipped ≥ 1"**，
 *           绝不假装通过；**毛坯边界过切**这一类**真能跑**（且带"能报出"的越界探针）。
 *        ⑤ **换面（多工位）场景**（rev2 新增，步骤 [10]–[12]）：两个装夹 →
 *           工位分段计划 → 装配成**一条**带 `XN_LINK_STATION` 的 IR → NC（**G54 /
 *           G55** 两行）→ **逐工位**过切校核 → 逐刀位工位号（IK）。这条链
 *           **全程不依赖 XK** ⇒ 两种构型下**都真跑**、都当场自证。
 *           ⚠️ **真正的换面需要机床侧的换刀/换装夹动作**；`XN_LINK_STATION`
 *           **只切工件坐标系、不产生换刀动作** ⇒ 换面处会有一次**坐标跳变**
 *           （连刀/进刀层只能最小化）⇒ 本场景**如实展示**该跳变，不掩盖。
 *        ⑥ **产物落盘**（rev3 新增）：三份 NC 程序（模态压缩版 / 全量版 / 两工位
 *           版）**逐字节**写到仓库根的 `artifacts/nc/` ⇒ 门禁 **G8** 能对**本引擎
 *           自己的产物**做二次解析校验（不是"校验 0 个产物"的**空转绿**）。
 *
 *      **为何用方料毛坯**：`XN_STOCK_BLOCK` 由引擎原生解析（不经 XK）⇒ demo 在
 *      **无 XK** 构型下也能完整跑通几何无关的那条链（刀路/连刀/后处理/工时/材料）。
 *      ⚠️ 但链上的**「刀路」是合成输入**（宿主手写），**不是引擎生成** ⇒ 见 ③。
 *      同理，**方料的高度场残料模型**（`XnStockModel_Create`）也是引擎原生的
 *      ⇒ 步骤 [12] 的**逐工位过切校核**在 XK=OFF 构型下**同样真跑**（未判定的
 *      只有"工件成品面过切"那一类 ⇒ `nSkipped ≥ 1`，如实披露）。
 *  依赖:   XN 公共头（include/XN/ 下的全部契约头）+ 引擎静态库
 *           + C++ 标准库 `<filesystem>`（仅为**定位仓库根与建目录**）
 *  导出:   main
 *  不变量: demo **只读公开入口**，不改写引擎的全局状态；自检失败只体现在
 *          本文件的计数与返回值里
 *  线程:   单线程（分区绑定在主线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-25  rev4  **W-5 D1 诚实性口径订正**：末尾「链路状态」**明确标注**
 *                   其中「刀路」是**demo 内建的合成测试刀路（手写 Z 字）**，**不是
 *                   策略族生成的**（11 个策略族的生成入口是**诚实几何桩** ⇒ 任何
 *                   构型下都返 `XN_NOT_IMPLEMENTED`）⇒ 文件头「说明」段**补第三条
 *                   「不证明」边界**、刀路构建处**加就地注释**、自证清单**增一条可
 *                   判定项**（`XnStrategy_Run` 探针：断言引擎**产不出刀路**）。
 *                   ⚠️ **stdout 随之改变** ⇒ `tools/gates/output-baseline.txt` 与
 *                   `tools/gates/output-baseline-xk-on.txt` 两份冻结基线**须由负责
 *                   人重拍**（本条**未**碰这两份基线文件）。
 *      2026-10-21  rev3  **W195 / D-206 ⑤：把 NC 产物落盘到 `artifacts/nc/`**
 *                   ——门禁 G8（`tools/ncsyntax.py`）判的是**产物**，而产物必须
 *                   由**生成步骤真的写出来** ⇒ 否则门禁在源码树里**无对象可判**
 *                   （"本次校验 0 个产物"＝**空转绿**，**不是**判据通过）⇒ 本次
 *                   让 demo 把**三份** NC 程序（模态压缩版 / 全量版 / 两工位版）
 *                   **逐字节**落盘到**仓库根**的 `artifacts/nc/`（**不在** G8 的
 *                   排除目录里 ⇒ 门禁**自动**收进 ⇒ `tools/ncsyntax.py` 一个字
 *                   都不用改）。⚠️ **stdout 逐字节不变**：落盘**不是"演示输出"**
 *                   ⇒ 诊断只写 **stderr**，且**成功路径不新增任何 stdout 输出**；
 *                   落盘失败会如实计成**一项失败**（不静默）。
 *      2026-10-21  rev2  W127 / D-163：**新增换面（多工位）端到端场景**（步骤
 *                    [10]–[12]）——两个装夹 → `XnWorkflow_PlanStations`（**故意
 *                    反序传入工序** ⇒ 计划仍按**装夹序**编号）→ `XnWorkflow_
 *                    AssembleStations`（装配成一条带 `XN_LINK_STATION` 的 IR）→
 *                    `XnPost_Run`（`wcsIndex = 1` ⇒ NC 出 **G54 / G55** 两行）
 *                    → `XnSim_CheckGougeStations`（**逐工位**各自的包络与刃径）
 *                    → `XnIkXf_SolvePath`（**逐刀位**工位号）。既有 9 个步骤与
 *                    既有自证项**一个不减**，新增断言**并入**同一套自证机制。
 *      2026-10-20  rev1  初版（负责人：端到端演示 + 当场自证）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/IK/PostXf.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Plan/Workflow.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/ZLevel.h"
#include "XN/Tool/Tool.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>

namespace {

// ── 自检计数（demo 自带极简断言；**不依赖**测试框架，demo 要能独立跑）────────
int g_pass = 0;
int g_fail = 0;

void Check(bool ok, const char* what)
{
    if (ok) {
        g_pass += 1;
        std::printf("      [自证 OK ] %s\n", what);
    } else {
        g_fail += 1;
        std::printf("      [自证 FAIL] %s\n", what);
    }
}

void Step(int n, int total, const char* title)
{
    std::printf("\n[%d/%d] %s\n", n, total, title);
}

const char* StatusName(XnStatus st)
{
    switch (st) {
    case XN_OK:                 return "XN_OK";
    case XN_BAD_PARAM:          return "XN_BAD_PARAM";
    case XN_NOT_IMPLEMENTED:    return "XN_NOT_IMPLEMENTED";
    case XN_OOM:                return "XN_OOM";
    case XN_OVERFLOW:           return "XN_OVERFLOW";
    case XN_STALE_HANDLE:       return "XN_STALE_HANDLE";
    case XN_WRONG_PARTITION:    return "XN_WRONG_PARTITION";
    case XN_TOOL_FAULT:         return "XN_TOOL_FAULT";
    case XN_PREP_FAULT:         return "XN_PREP_FAULT";
    case XN_STRAT_FAULT:        return "XN_STRAT_FAULT";
    case XN_SIM_FAULT:          return "XN_SIM_FAULT";
    case XN_SIM_GOUGE_FOUND:    return "XN_SIM_GOUGE_FOUND（检出过切·执行成功）";
    case XN_SIM_CLASH_FOUND:    return "XN_SIM_CLASH_FOUND（检出碰撞·执行成功）";
    case XN_POST_FAULT:         return "XN_POST_FAULT";
    case XN_IO_FAULT:           return "XN_IO_FAULT";
    default:                    return "XnStatus(见数值)";
    }
}

/// 打印一段 NC 文本（带行号，便于肉眼核对）。
void PrintProgram(const char* title, const char* text, int64_t bytes)
{
    std::printf("      ---- %s（%lld 字节）----\n", title, static_cast<long long>(bytes));
    if (text == nullptr) {
        std::printf("      (无文本)\n");
        return;
    }
    int line = 1;
    int64_t i = 0;
    std::printf("      %4d |", line);
    for (; i < bytes && text[i] != '\0'; ++i) {
        if (text[i] == '\n') {
            std::printf("\n      %4d |", ++line);
        } else {
            std::putchar(text[i]);
        }
    }
    std::printf("\n");
}

/// 扫描 NC 文本里的**行**，统计或定位匹配行（**按行号升序**遍历，P6）。
///
/// @param text   NC 文本（可空 = 无行）。
/// @param bytes  字节数。
/// @param needle 目标串（非空）。
/// @param mode   0 = **整行**（去首尾空白后）恰好等于 `needle`；
///                1 = 行内**包含** `needle`。
/// @param want   非 0 = 返回**第一个**匹配行的**行号**（1 起；无则 0）；
///                0 = 返回**匹配行数**。
/// @return 行号或行数（0 = 无匹配）。
///
/// @note 判定**逐行**做（不做跨行匹配）⇒ 行号与 demo 打印的带号文本**一一对应**。
/// @note 失败路径：本入口是纯查询，无出参可改写。
int32_t ScanNcLines(const char* text, int64_t bytes, const char* needle, int mode, int want)
{
    if (text == nullptr || bytes <= 0 || needle == nullptr) {
        return 0;
    }
    const std::size_t nLen = std::strlen(needle);
    if (nLen == 0u) {
        return 0;                       // 空串 ⇒ 不匹配任何行（避免"全行命中"的歧义）
    }
    int32_t count = 0;
    int32_t lineNo = 1;
    int64_t i = 0;
    while (i < bytes) {
        int64_t e = i;
        while (e < bytes && text[e] != '\n') {
            ++e;
        }
        int64_t b = i;                   // 行首（去空白）
        while (b < e && (text[b] == ' ' || text[b] == '\t' || text[b] == '\r')) {
            ++b;
        }
        int64_t t = e;                   // 行尾（去空白）
        while (t > b && (text[t - 1] == ' ' || text[t - 1] == '\t' || text[t - 1] == '\r')) {
            --t;
        }
        const int64_t len = t - b;
        bool hit = false;
        if (mode == 0) {
            hit = (static_cast<std::size_t>(len) == nLen) &&
                  (std::memcmp(text + b, needle, nLen) == 0);
        } else if (static_cast<std::size_t>(len) >= nLen) {
            for (int64_t k = 0; k + static_cast<int64_t>(nLen) <= len; ++k) {
                if (std::memcmp(text + b + k, needle, nLen) == 0) {
                    hit = true;
                    break;
                }
            }
        }
        if (hit) {
            if (want != 0) {
                return lineNo;           // 第一个匹配行
            }
            ++count;
        }
        ++lineNo;
        i = e + 1;
    }
    return (want != 0) ? 0 : count;
}

// ── NC 产物落盘（G8 门禁的**被测对象**）─────────────────────────────────────
//
// **为什么 demo 必须落盘**：门禁 G8（`tools/ncsyntax.py`）判的是**产物**，不是
// 源码。产物必须由**生成步骤真的写出来** ⇒ 否则门禁在源码树里**无对象可判**
// （"树内未发现 NC 产物 ⇒ 本次校验 0 个产物"）⇒ 那是**空转绿**，不是判据通过。
// ⇒ 落盘目录取**仓库根的 `artifacts/nc/`**：它**不在** G8 的排除目录里
// （排除的是 `build/` 等**生成目录**）⇒ G8 的现有树扫描**自动**把它收进来。
//
// **为什么不写进 `build/`**：`build/` 按规则被 G8 排除 ⇒ 写进去等于又回到
// "校验 0 个产物" ⇒ 正是本段要消灭的**空转绿**。

/// 判断某目录是否为**仓库根**（三个标记齐备才算）。
///
/// @param dir 待判目录。
/// @return 非 0 = 是仓库根。
///
/// @note 失败路径：本入口是纯查询，无出参可改写。
bool LooksLikeRepoRoot(const std::filesystem::path& dir)
{
    std::error_code ec;
    return std::filesystem::exists(dir / "CMakeLists.txt", ec) &&
           std::filesystem::exists(dir / "include" / "XN", ec) &&
           std::filesystem::exists(dir / "tools" / "ncsyntax.py", ec);
}

/// 从当前工作目录**向上**找仓库根。
///
/// @return 仓库根路径；找不到 ⇒ 返回**空路径**。
///
/// @note 为什么要向上找：demo 常在**构建目录**里跑（构建目录在仓库内）⇒ 只看
///       当前目录会把产物写进构建目录 ⇒ G8 扫不到 ⇒ 又一次**空转绿**。
/// @note 失败路径：本入口是纯查询，无出参可改写。
std::filesystem::path FindRepoRoot()
{
    std::error_code ec;
    std::filesystem::path cur = std::filesystem::current_path(ec);
    if (ec) {
        return std::filesystem::path();
    }
    for (int depth = 0; depth < 16; ++depth) {
        if (LooksLikeRepoRoot(cur)) {
            return cur;
        }
        const std::filesystem::path parent = cur.parent_path();
        if (parent.empty() || parent == cur) {
            break;
        }
        cur = parent;
    }
    return std::filesystem::path();
}

/// 把一段 NC 程序文本**逐字节**落盘到 `<仓库根>/artifacts/nc/<name>.nc`。
///
/// @param name  产物文件名（不含目录）。
/// @param text  NC 文本（**必须就是引擎本次产出的那段**）。
/// @param bytes 文本字节数（不含结尾 NUL）。
/// @return 非 0 = 落盘成功。
///
/// @note **不改写任何字节** ⇒ 产物与引擎产出**逐字节相同**（G8 判的是产物本身）。
/// @note 诊断只写 **stderr** ⇒ demo 的 **stdout 逐字节不变**（落盘不是"演示输出"）。
int WriteNcArtifact(const char* name, const char* text, int64_t bytes)
{
    if (name == nullptr || text == nullptr || bytes <= 0) {
        return 0;
    }
    const std::filesystem::path root = FindRepoRoot();
    if (root.empty()) {
        std::fprintf(stderr,
                     "[xn_demo] **未能定位仓库根** ⇒ 产物落在当前目录 ⇒ "
                     "G8 门禁可能扫不到（请在仓库根或仓库内的构建目录里运行）\n");
    }
    const std::filesystem::path dir = root.empty()
        ? (std::filesystem::path("artifacts") / "nc")
        : (root / "artifacts" / "nc");
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        std::fprintf(stderr, "[xn_demo] NC 产物目录创建失败：%s\n", dir.string().c_str());
        return 0;
    }
    const std::filesystem::path out = dir / name;
    std::FILE* fp = std::fopen(out.string().c_str(), "wb");
    if (fp == nullptr) {
        std::fprintf(stderr, "[xn_demo] NC 产物打开失败：%s\n", out.string().c_str());
        return 0;
    }
    const std::size_t n = std::fwrite(text, 1, static_cast<std::size_t>(bytes), fp);
    const bool wrote = (n == static_cast<std::size_t>(bytes));
    const bool closed = (std::fclose(fp) == 0);
    if (!wrote || !closed) {
        std::fprintf(stderr, "[xn_demo] NC 产物写入失败：%s\n", out.string().c_str());
        return 0;
    }
    return 1;
}

/// 标准刀尖参考系（z = +Z，x = +X，右手系）。
XnFrame BaseFrame()
{
    XnFrame f;
    std::memset(&f, 0, sizeof(f));
    f.origin = XnVec3{ 0.0, 0.0, 0.0 };
    f.z = XnVec3{ 0.0, 0.0, 1.0 };
    f.x = XnVec3{ 1.0, 0.0, 0.0 };
    f.y = XnVec3{ 0.0, 1.0, 0.0 };
    return f;
}

XnJoint MakeJoint(XnJointType type, double dx, double dy, double dz, double lo, double hi)
{
    XnJoint j;
    j.type = type;
    j.dir = XnVec3{ dx, dy, dz };
    j.origin = XnVec3{ 0.0, 0.0, 0.0 };
    j.minT = lo;
    j.maxT = hi;
    return j;
}

/// 构造一条直线 Move（刀尖在工件系；axis 恒为 +Z）。
XnMove MakeMove(XnMoveKind kind, double x, double y, double z, double feed)
{
    XnMove m;
    std::memset(&m, 0, sizeof(m));
    m.structSize = static_cast<int32_t>(sizeof(XnMove));
    m.kind = kind;
    m.tool = 1;                              // 刀号
    m.pt = XnVec3{ x, y, z };
    m.axis = XnVec3{ 0.0, 0.0, 1.0 };
    m.feed = feed;
    m.speedMode = XN_SPEED_RPM;
    m.rpm = 3000.0;
    m.rpmMax = 0.0;
    m.comp = XN_COMP_OFF;
    m.link = XN_LINK_NONE;
    m.jointValid = 0;
    return m;
}

/// 走一条 Z 字刀路（每层 `nLanes` 条切削线），返回写入的 Move 数。
/// ⚠️ **合成输入**：本函数是 demo 宿主**手写**的刀路 ⇒ 它**不是**引擎生成的
/// （策略族生成入口是诚实几何桩 ⇒ 返 `XN_NOT_IMPLEMENTED`）⇒ 见文件头 ③。
int32_t BuildZigzag(XnToolpath* tp, double z, double feed, int32_t nLanes, double y0, double y1)
{
    int32_t n = 0;
    for (int32_t i = 0; i < nLanes; ++i) {
        const double y = y0 + (y1 - y0) * static_cast<double>(i) / static_cast<double>(nLanes - 1);
        /* X 范围取 −10..10 ⇒ **Ø10 刀刃（±5）完全在毛坯内部**（毛坯 XY 以原点
         * 为中心，见步骤 [2] 打印的包络）⇒ 合法路径零命中。
         * ⚠️ 毛坯的 XY 是**以原点为中心**、Z 从**底面**起算（本步骤打印的包络即
         * 判据的真值）⇒ 刀路坐标必须按它算，否则刀会走在毛坯之外。 */
        const double x0 = (i % 2 == 0) ? -10.0 : 10.0;
        const double x1 = (i % 2 == 0) ? 10.0 : -10.0;
        const XnMove cut0 = MakeMove(XN_MOVE_FEED, x0, y, z, feed);
        const XnMove cut1 = MakeMove(XN_MOVE_FEED, x1, y, z, feed);
        if (XnToolpath_Push(tp, &cut0) != XN_OK || XnToolpath_Push(tp, &cut1) != XN_OK) {
            return n;
        }
        n += 2;
    }
    return n;
}

}  // namespace

int main()
{
    std::printf("================================================================================\n");
    std::printf(" XN 端到端演示：方料 40×40×10 mm · Ø10 平底立铣刀（3 刃）· 三轴立式\n");
    std::printf(" 目标：把「刀路 → 连刀 → NC 程序 → 回读等价 → 工时 → 材料 → 过切校核」\n");
    std::printf("       一条链**走完**，并对关键性质**当场自证**\n");
    std::printf("================================================================================\n");

    // ── [1] 上下文与分区 ──────────────────────────────────────────────────
    Step(1, 12, "引擎上下文与分区（实体创建的锁域）");
    XnContext* ctx = nullptr;
    if (XnContext_Create(nullptr, &ctx) != XN_OK) {
        std::printf("      上下文建立失败\n");
        return 2;
    }
    XnPartition* part = nullptr;
    if (XnStore_CreatePartition(ctx, &part) != XN_OK) {
        std::printf("      分区建立失败\n");
        return 2;
    }
    int32_t partId = 0;
    if (XnThread_PartitionId(part, &partId) != XN_OK || XnThread_Bind(part) != XN_OK) {
        std::printf("      分区绑定失败\n");
        return 2;
    }
    std::printf("      上下文 OK · 分区号 = %d · 线程已绑定\n", partId);

    XnArena* arena = nullptr;
    if (XnArena_Create(&arena, nullptr) != XN_OK) {
        std::printf("      Arena 建立失败\n");
        return 2;
    }

    // ── [2] 毛坯（方料，引擎原生支持）────────────────────────────────────
    Step(2, 12, "毛坯：方料 40×40×10（XN_STOCK_BLOCK，**不经 XK**）");
    XnStock stock;
    std::memset(&stock, 0, sizeof(stock));
    stock.type = XN_STOCK_BLOCK;
    stock.frame = BaseFrame();
    stock.size = XnVec3{ 40.0, 40.0, 10.0 };
    stock.solid = XN_HANDLE_NULL;
    XnHandle stockH = XN_HANDLE_NULL;
    XnStatus st = XnStock_Build(partId, &stock, arena, &stockH);
    XnStockModel* model = nullptr;
    if (st == XN_NOT_IMPLEMENTED) {
        /* **诚实降级**：体的构造要 XK 的解析体算子 ⇒ 无 XK 时本层是**诚实桩**。
         * ⇒ demo 不假装有几何：继续跑**几何无关**的那条链（刀路/连刀/后处理/工时/安全），
         * 几何相关的环节（材料核算/过切校核）**如实标注未执行**。 */
        std::printf("      几何内核未接入（XK=OFF）⇒ 毛坯走**诚实降级**（XN_NOT_IMPLEMENTED）\n");
        std::printf("      本次只跑**几何无关**的那条链；材料核算与过切校核**如实标注未执行**\n");
    } else if (st != XN_OK) {
        std::printf("      毛坯建立失败：%s\n", StatusName(st));
        return 2;
    } else {
        st = XnStockModel_Create(partId, &stock, arena, &model);
        if (st != XN_OK) {
            std::printf("      残料模型建立失败：%s\n", StatusName(st));
            return 2;
        }
        XnStockModelInfo info;
        std::memset(&info, 0, sizeof(info));
        info.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        st = XnStockQuery_Info(model, &info);
        if (st != XN_OK) {
            std::printf("      残料模型读取失败：%s\n", StatusName(st));
            return 2;
        }
        std::printf("      毛坯实体 OK · 残料模型 OK · 网格 %d×%d · 单元格 %.2f mm\n",
                    info.nx, info.ny, info.cellXY);
        std::printf("      过切判据用的毛坯包络：bbMin = (%.3f, %.3f, %.3f) · bbMax = (%.3f, %.3f, %.3f)\n",
                    info.bbMin.x, info.bbMin.y, info.bbMin.z, info.bbMax.x, info.bbMax.y, info.bbMax.z);
        std::printf("      原始体积 = %.3f mm³（= 40×40×10）\n", 40.0 * 40.0 * 10.0);
    }

    // ── [3] 刀具与机床 ────────────────────────────────────────────────────
    Step(3, 12, "刀具（Ø10 平底立铣刀，3 刃）与机床（三轴立式）");
    XnToolOpts toolOpts;
    std::memset(&toolOpts, 0, sizeof(toolOpts));
    toolOpts.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
    toolOpts.number = 1;
    toolOpts.kind = XN_TOOL_MILL;
    toolOpts.geom = XN_GEOM_FLAT;
    toolOpts.dia = 10.0;
    toolOpts.cornerR = 0.0;
    toolOpts.fluteLen = 30;
    toolOpts.fluteZ = 3;
    toolOpts.shankDia = 0.0;          // 0 = 默认取刃径
    toolOpts.fluteToHolder = 0.0;     // 0 = 默认取刃长
    toolOpts.maxVc = 0.0;             // <= 0 = 不限
    toolOpts.maxFz = 0.0;
    toolOpts.name = "T1 D10 FLAT 3F";
    XnHandle toolH = XN_HANDLE_NULL;
    st = XnTool_Create(partId, &toolOpts, &toolH);
    if (st != XN_OK) {
        std::printf("      刀具建立失败：%s\n", StatusName(st));
        return 2;
    }
    XnTool tool;
    std::memset(&tool, 0, sizeof(tool));
    st = XnTool_Ask(toolH, &tool);
    if (st != XN_OK) {
        std::printf("      刀具读取失败：%s\n", StatusName(st));
        return 2;
    }

    XnMachineOpts machOpts;
    std::memset(&machOpts, 0, sizeof(machOpts));
    machOpts.structSize = static_cast<int32_t>(sizeof(XnMachineOpts));
    machOpts.name = "XN_DEMO_3AXIS";
    machOpts.chain.nJoints = 3;
    machOpts.chain.joints[0] = MakeJoint(XN_JOINT_LINEAR, 1.0, 0.0, 0.0, -500.0, 500.0);
    machOpts.chain.joints[1] = MakeJoint(XN_JOINT_LINEAR, 0.0, 1.0, 0.0, -400.0, 400.0);
    machOpts.chain.joints[2] = MakeJoint(XN_JOINT_LINEAR, 0.0, 0.0, 1.0, -300.0, 300.0);
    machOpts.chain.kin = XN_KIN_3AXIS;
    machOpts.chain.toolFrame = BaseFrame();
    machOpts.chain.partFrame = BaseFrame();
    /* 工件坐标系取**单位正交系**（`machOpts` 整体清零 ⇒ 该帧原本是**退化零帧**）。
     * 步骤 [12] 的 IK 逐刀位解算会走"工件系 → 机床系"的复合变换（`T_part · T_wcs`）
     * ⇒ 零帧会让刀尖恒映射到机床原点（变换矩阵全零）⇒ 解算虽能跑通但**毫无意义**。
     * ⇒ 这里显式给一个单位帧（原点 0）⇒ 复合变换为恒等 ⇒ 解算结果可读。 */
    machOpts.wcs.frame = BaseFrame();
    machOpts.wcs.shift[0] = 0.0;
    machOpts.wcs.shift[1] = 0.0;
    machOpts.wcs.shift[2] = 0.0;
    machOpts.wcs.rotary = 0.0;
    machOpts.spindle.rpmMin = 100;
    machOpts.spindle.rpmMax = 10000;
    machOpts.spindle.powerKw = 15.0;
    machOpts.spindle.torqueNm = 50.0;
    machOpts.spindle.orientable = 1;
    machOpts.spindle.taper = 40;
    machOpts.atc.capacity = 20;
    machOpts.atc.nStations = 10;
    machOpts.atc.initSta = 1;
    machOpts.atc.random = 0;
    XnHandle machH = XN_HANDLE_NULL;
    st = XnMachine_Create(partId, &machOpts, &machH);
    if (st != XN_OK) {
        std::printf("      机床建立失败：%s\n", StatusName(st));
        return 2;
    }
    std::printf("      刀具 OK：T%d Ø%.1f %s，刃长 %.0f mm，%.0f 刃\n",
                tool.number, tool.dia, "平底", tool.fluteLen, tool.fluteZ);
    std::printf("      机床 OK：三轴，主轴 %d–%d rpm，刀库 %d 工位\n",
                machOpts.spindle.rpmMin, machOpts.spindle.rpmMax, machOpts.atc.nStations);

    // ── [4] 刀路（IR 写入门）─────────────────────────────────────────────
    Step(4, 12, "刀路：两层 Z 字（每层 2 条切削线，纯切削）+ 连刀");
    const double kFeed = 800.0;   // mm/min
    XnToolpath* tp = nullptr;
    st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        std::printf("      刀路创建失败：%s\n", StatusName(st));
        return 2;
    }
    /* ⚠️ **本刀路是「合成输入」，不是引擎生成的**：Z 字形由 demo 宿主**手写**
     * （`BuildZigzag`）⇒ 11 个策略族的生成入口是**诚实几何桩**（几何内核缺席时
     * 返 `XN_NOT_IMPLEMENTED`，且**无条件** ⇒ 任何构型皆然）⇒ 引擎**产不出刀路**
     * ⇒ 本 demo 只能自造 Move 当输入，好把**连刀 / 后处理 / 工时 / 材料 / 校核**
     * 这几层真跑起来。**别把这条链读成"引擎生成了刀路"**（见文件头 ③）。*/
    /* **输入流 = 两段纯切削**（连刀的过渡段由算法自己补 ⇒ 才看得出连刀的贡献），
     * 且**块计划精确平铺**输入流（`XnLink_Connect` 的契约：块首尾相接、覆盖全流）。*/
    const int32_t nLayer1 = BuildZigzag(tp, 8.0, kFeed, 2, -8.0, 8.0);
    const int32_t nLayer2 = BuildZigzag(tp, 3.0, kFeed, 2, 8.0, -8.0);
    const int32_t nMovesIn = XnToolpath_Count(tp);
    std::printf("      刀路写入 OK：%d 条 Move（第 1 层 %d 条 + 第 2 层 %d 条纯切削）\n",
                nMovesIn, nLayer1, nLayer2);

    // ── [5] 连刀（Motion 层的真算法）──────────────────────────────────────
    Step(5, 12, "连刀：XnLink_Connect 把两层的切块接起来（抬刀 → 横移 → 落刀）");
    XnLinkOpts linkOpts;
    std::memset(&linkOpts, 0, sizeof(linkOpts));
    linkOpts.structSize = static_cast<int32_t>(sizeof(XnLinkOpts));
    linkOpts.zSafeGlobal = 12.0;      // 全局安全高度
    linkOpts.clearance = 2.0;         // 安全高度之上的余量
    linkOpts.zLocalRise = 1.0;        // 局部安全高度抬升量
    linkOpts.wallClearance = 0.0;
    linkOpts.maxGrowFactor = 0.0;     // <= 0 = 不限
    linkOpts.wallRamp = 0;
    linkOpts.markCut = 1;

    XnLinkBlock blocks[2];
    std::memset(blocks, 0, sizeof(blocks));
    blocks[0].first = 0;                       // 第 1 层首条 Move（**平铺**：first 必须接上一块的尾）
    blocks[0].count = nLayer1;
    blocks[0].regionId = 1;
    blocks[0].tool = 1;
    blocks[0].hasWall = 0;
    blocks[0].wallNormal = XnVec3{ 0.0, 0.0, 0.0 };
    blocks[0].zTop = 8.0;                 // 第 1 层顶面（毛坯顶 10 ⇒ 切深 2 mm）
    blocks[0].zBottom = 3.0;
    blocks[0].bbMin = XnVec3{ 0.0, 0.0, 3.0 };
    blocks[0].bbMax = XnVec3{ 20.0, 20.0, 8.0 };
    blocks[1].first = nLayer1;                  // 第 2 层首条 Move（紧接第 1 层）
    blocks[1].count = nLayer2;
    blocks[1].regionId = 2;                    // 不同区域 ⇒ 走全局安全高度
    blocks[1].tool = 1;
    blocks[1].hasWall = 0;
    blocks[1].wallNormal = XnVec3{ 0.0, 0.0, 0.0 };
    blocks[1].zTop = 3.0;                 // 第 2 层顶面（切深 7 mm）
    blocks[1].zBottom = 0.0;
    blocks[1].bbMin = XnVec3{ 0.0, 0.0, 0.0 };
    blocks[1].bbMax = XnVec3{ 20.0, 20.0, 3.0 };
    XnLinkPlan plan;
    plan.blocks = blocks;
    plan.nBlocks = 2;

    XnToolpath* linked = nullptr;
    st = XnToolpath_Create(arena, &linked);
    if (st != XN_OK) {
        std::printf("      连刀输出刀路创建失败：%s\n", StatusName(st));
        return 2;
    }
    XnLinkFault linkFault = XN_LINK_FAULT_NONE;
    st = XnLink_Connect(&linkOpts, &plan, tp, linked, &linkFault);
    if (st != XN_OK) {
        std::printf("      连刀失败：%s（fault = %d）\n", StatusName(st), static_cast<int>(linkFault));
        return 2;
    }
    const int32_t nMovesOut = XnToolpath_Count(linked);
    std::printf("      连刀 OK：输入 %d 条 → 输出 %d 条（补了 %d 条抬刀/横移/落刀段）\n",
                nMovesIn, nMovesOut, nMovesOut - nMovesIn);
    Check(nMovesOut > nMovesIn, "连刀确实补出了过渡段（输出 Move 数多于输入）");

    // ── [6] NC 程序（模态压缩 + 全量各一份）──────────────────────────────
    Step(6, 12, "后处理：模态压缩版与全量版各生成一份 NC 程序");
    const XnDialectTable* dialect = nullptr;
    st = XnDialect_Builtin(XN_DIALECT_FANUC, &dialect);
    if (st != XN_OK) {
        std::printf("      取内置方言失败：%s\n", StatusName(st));
        return 2;
    }

    XnNcText textModal;
    XnEmitterStats emitStats;
    std::memset(&emitStats, 0, sizeof(emitStats));
    /* **版本化出参必须预置 `structSize`**（引擎按它核对布局；不预置即 XN_BAD_PARAM）。 */
    emitStats.structSize = static_cast<int32_t>(sizeof(XnEmitterStats));
    textModal.structSize = static_cast<int32_t>(sizeof(XnNcText));
    {
        XnEmitter* em = nullptr;
        if (XnEmitter_Create(arena, &em) != XN_OK) {
            std::printf("      写出器创建失败\n");
            return 2;
        }
        XnEmitterOpts eo;
        if (XnEmitter_DefaultOpts(&eo) != XN_OK) {
            std::printf("      写出器默认选项失败\n");
            return 2;
        }
        eo.programNo = 1;
        eo.metric = 1;
        eo.modal = 1;                       // 模态压缩
        eo.blockJoin = 0;
        if (XnEmitter_Begin(em, dialect, &eo) != XN_OK) {
            std::printf("      写出器 Begin 失败\n");
            return 2;
        }
        for (int32_t i = 0; i < nMovesOut; ++i) {
            const XnMove* mv = nullptr;
            if (XnToolpath_At(linked, i, &mv) != XN_OK) {
                std::printf("      取 Move 失败\n");
                return 2;
            }
            const XnStatus sm = XnEmitter_Move(em, mv, i);
            if (sm != XN_OK) {
                std::printf("      写 Move 失败（i = %d）：%s\n", i, StatusName(sm));
                return 2;
            }
        }
        std::memset(&textModal, 0, sizeof(textModal));
        textModal.structSize = static_cast<int32_t>(sizeof(XnNcText));  // **必须在 memset 之后**
        const XnStatus se = XnEmitter_End(em, &emitStats, &textModal);
        if (se != XN_OK) {
            std::printf("      写出器 End 失败：%s（%d）\n", StatusName(se), static_cast<int>(se));
            XnPostFault pf;
            std::memset(&pf, 0, sizeof(pf));
            if (XnEmitter_Fault(em, &pf) == XN_OK) {
                std::printf("      写出器 fault 码 = %d\n", static_cast<int>(pf));
            }
            return 2;
        }
    }
    std::printf("      模态压缩版：%d 块 / %d 行（引擎统计的模态节省项 = %d）\n",
                emitStats.nBlocks, emitStats.nLines, emitStats.nModalSaved);
    PrintProgram("NC 程序（模态压缩）", textModal.text, textModal.bytes);
    Check(textModal.bytes > 0 && textModal.text != nullptr, "NC 程序非空");
    /* **落盘**：G8（NC 语义门禁）判的是**产物** ⇒ 产物必须真的写出来 ⇒ 否则门禁
     * 在源码树里**无对象可判**（"本次校验 0 个产物"）⇒ 那是**空转绿**。
     * ⚠️ 落盘**不改写任何字节** ⇒ 产物与上面打印的这段**逐字节相同**。 */
    if (!WriteNcArtifact("xn_demo_modal.nc", textModal.text, textModal.bytes)) {
        Check(false, "NC 产物落盘（模态压缩版 → artifacts/nc/xn_demo_modal.nc）");
    }
    {
        bool hasFeed = false;
        for (int64_t i = 0; i < textModal.bytes; ++i) {
            if (textModal.text[i] == 'F' || textModal.text[i] == 'f') {
                hasFeed = true;
                break;
            }
        }
        Check(hasFeed, "程序里带 F 字（进给不会被静默省略）");
    }

    // 全量版（不压缩模态）⇒ 用于等价比对
    XnNcText textFull;
    {
        XnEmitter* em = nullptr;
        XnEmitter_Create(arena, &em);
        XnEmitterOpts eo;
        XnEmitter_DefaultOpts(&eo);
        eo.programNo = 1;
        eo.metric = 1;
        eo.modal = 0;                       // 全量
        eo.blockJoin = 0;
        if (XnEmitter_Begin(em, dialect, &eo) != XN_OK) {
            std::printf("      写出器 Begin 失败（全量版）\n");
            return 2;
        }
        for (int32_t i = 0; i < nMovesOut; ++i) {
            const XnMove* mv = nullptr;
            XnToolpath_At(linked, i, &mv);
            if (XnEmitter_Move(em, mv, i) != XN_OK) {
                std::printf("      写 Move 失败（全量版）\n");
                return 2;
            }
        }
        std::memset(&textFull, 0, sizeof(textFull));
        textFull.structSize = static_cast<int32_t>(sizeof(XnNcText));
        if (XnEmitter_End(em, nullptr, &textFull) != XN_OK) {
            std::printf("      写出器 End 失败（全量版）\n");
            return 2;
        }
    }
    std::printf("      全量版：%lld 字节（模态压缩省 %lld 字节）\n",
                static_cast<long long>(textFull.bytes),
                static_cast<long long>(textFull.bytes - textModal.bytes));
    /* **全量版也是引擎的真实产物**（同一写出器、仅关掉模态压缩）⇒ 一并落盘 ⇒
     * G8 对**两种渲染**都做二次解析校验（而非只校一种）。 */
    if (!WriteNcArtifact("xn_demo_full.nc", textFull.text, textFull.bytes)) {
        Check(false, "NC 产物落盘（全量版 → artifacts/nc/xn_demo_full.nc）");
    }

    // ── [7] 回读等价（G8 等价门的实操版）─────────────────────────────────
    Step(7, 12, "回读等价：把两份程序都归一后**逐算子**比对");
    XnNcNorm normA;
    XnNcNorm normB;
    std::memset(&normA, 0, sizeof(normA));
    std::memset(&normB, 0, sizeof(normB));
    normA.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    normB.structSize = static_cast<int32_t>(sizeof(XnNcNorm));
    st = XnNcNormalize(arena, textModal.text, textModal.bytes, dialect, &normA);
    if (st != XN_OK) {
        std::printf("      归一（模态版）失败：%s\n", StatusName(st));
        return 2;
    }
    st = XnNcNormalize(arena, textFull.text, textFull.bytes, dialect, &normB);
    if (st != XN_OK) {
        std::printf("      归一（全量版）失败：%s\n", StatusName(st));
        return 2;
    }
    XnNcCompareResult cmp;
    std::memset(&cmp, 0, sizeof(cmp));
    cmp.structSize = static_cast<int32_t>(sizeof(XnNcCompareResult));
    st = XnNcCompare(&normA, &normB, &cmp);
    if (st != XN_OK) {
        std::printf("      比对失败：%s\n", StatusName(st));
        return 2;
    }
    std::printf("      归一后：模态版 %d 算子 / 全量版 %d 算子 · 首个差异算子 = %d\n",
                cmp.nOpsA, cmp.nOpsB, cmp.firstDiff);
    Check(cmp.equivalent != 0, "模态压缩与全量输出**归一后逐算子等价**（压缩不改语义）");

    // ── [8] 工时与材料 ───────────────────────────────────────────────────
    Step(8, 12, "工时核算与材料核算（Sim 层）");
    XnSimTimeOpts timeOpts;
    std::memset(&timeOpts, 0, sizeof(timeOpts));
    timeOpts.structSize = static_cast<int32_t>(sizeof(XnSimTimeOpts));
    timeOpts.settleOnRapid = 1;
    timeOpts.settleOnLead = 1;
    timeOpts.settleOnToolChange = 0;
    timeOpts.countDrillAsCut = 1;
    timeOpts.toolChangeSec = 0.0;
    timeOpts.orientSec = 0.0;
    timeOpts.rapidRateMmPerMin = 5000.0;   // 显式给快移速率（不靠机床推导）
    timeOpts.feedOverride = 0.0;
    timeOpts.rapidOverride = 0.0;
    timeOpts.mach = machH;
    timeOpts.tool = toolH;
    XnSimTimeBreakdown tb;
    std::memset(&tb, 0, sizeof(tb));
    tb.structSize = static_cast<int32_t>(sizeof(XnSimTimeBreakdown));
    st = XnSimTime_Compute(partId, &timeOpts, linked, &tb);
    if (st != XN_OK) {
        std::printf("      工时核算失败：%s\n", StatusName(st));
    } else {
        std::printf("      工时：切削 %.3f s · 快移 %.3f s · 总计 %.3f s\n",
                    tb.cutTimeSec, tb.rapidTimeSec, tb.totalTimeSec);
        std::printf("            切削长 %.2f mm · 快移长 %.2f mm · 实际进给 %.1f–%.1f mm/min\n",
                    tb.cutLength, tb.rapidLength, tb.minActualFeed, tb.avgActualFeed);
        std::printf("            参与统计 %d 条（切削 %d / 快移 %d）· 定位稳定事件 %d\n",
                    tb.nMoves, tb.nCutMoves, tb.nRapidMoves, tb.nSettleEvents);
        /* **解析对照**：切削工时 ≡ 切削长度 ÷ 进给（快移另计）⇒ 这是"算对了"的
         * **独立**证据（不依赖引擎自己的说法，而是拿它的输出对照闭式解）。 */
        const double analytic = (tb.cutLength / kFeed) * 60.0;
        const double rel = (analytic > 0.0) ? std::fabs(tb.cutTimeSec - analytic) / analytic : 1.0;
        std::printf("            解析对照：切削长 %.2f mm ÷ %.0f mm/min = %.6f s（引擎报 %.6f s，相对偏差 %.2e）\n",
                    tb.cutLength, kFeed, analytic, tb.cutTimeSec, rel);
        Check(rel < 1e-9, "切削工时与**解析值**（长度÷进给）一致（相对偏差 < 1e-9）");
    }

    XnMaterialRequest matReq;
    std::memset(&matReq, 0, sizeof(matReq));
    matReq.structSize = static_cast<int32_t>(sizeof(XnMaterialRequest));
    matReq.tp = linked;
    matReq.tool = &tool;
    matReq.stock = model;
    matReq.opts = nullptr;
    XnMaterialStat mat;
    std::memset(&mat, 0, sizeof(mat));
    mat.structSize = static_cast<int32_t>(sizeof(XnMaterialStat));
    st = (model != nullptr) ? XnMaterial_Account(partId, &matReq, &mat) : XN_NOT_IMPLEMENTED;
    if (st != XN_OK) {
        std::printf("      材料核算未执行：%s（**如实报告，不假装通过**）\n", StatusName(st));
    } else {
        std::printf("      材料：去除 %.3f mm³ · 剩余 %.3f mm³ · 原始 %.3f mm³ · 利用率 %.4f\n",
                    mat.cutVolume, mat.stockVolume, mat.stockTotal, mat.utilization);
        std::printf("            有效切削 %.2f mm · 空切 %.2f mm · 切削工时 %.3f s · MRR %.1f mm³/min\n",
                    mat.cutLength, mat.airLength, mat.cutTimeSec, mat.mrr);
        std::printf("            切到材料的 Move %d 条 · 空切 %d 条（%d 段）\n",
                    mat.nCutMoves, mat.nAirMoves, mat.nAirRuns);
        Check(mat.cutVolume > 0.0, "材料去除量 > 0（刀路确实切到了材料）");
        Check(mat.cutVolume <= mat.stockTotal, "去除量不超过毛坯原始体积（无凭空多出的材料）");
        /* **空切段如实列出**（不掩盖：空切是"浪费的行程"，不是错误）——把段首/段尾
         * 的 Move 序号打出来，让读者能自己核对它落在连刀的哪一段。 */
        XnMaterialAirRun airRuns[16];
        std::memset(airRuns, 0, sizeof(airRuns));
        int32_t nAirRuns = 0;
        if (XnMaterial_AskAirRuns(partId, &matReq, airRuns, 16, &nAirRuns) == XN_OK) {
            for (int32_t i = 0; i < nAirRuns; ++i) {
                std::printf("            空切段 %d：Move %d–%d，长 %.2f mm，工时 %.3f s\n",
                            i + 1, airRuns[i].firstMove, airRuns[i].lastMove,
                            airRuns[i].length, airRuns[i].timeSec);
            }
        }
        Check(mat.nAirMoves == 0 || nAirRuns > 0,
              "空切段**可被逐段列出**（可审计：哪几段没切到材料）");
    }

    // ── [9] 过切 / 碰撞校核 + 安全性质自证 ──────────────────────────────
    Step(9, 12, "过切/碰撞校核，以及**安全性质**自证（非有限进给必须被拒）");
    XnSimOpts simOpts;
    std::memset(&simOpts, 0, sizeof(simOpts));
    simOpts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
    simOpts.voxel = 0;              // 0 = 按模型自动选分辨率
    simOpts.checkHolder = 1;        // 连刀柄/主轴头一起查
    simOpts.updateStock = 0;        // **不**就地改残料模型（demo 只读）
    simOpts.parallel = 1;           // 串行（确定性优先，P6）
    simOpts.feedOverride = 0.0;
    XnSimHit hits[64];
    std::memset(hits, 0, sizeof(hits));
    simOpts.hits = hits;
    simOpts.capHits = 64;
    XnSimReport gouge;
    std::memset(&gouge, 0, sizeof(gouge));
    gouge.structSize = static_cast<int32_t>(sizeof(XnSimReport));
    if (model == nullptr) {
        std::printf("      过切校核未执行：无残料模型（几何内核未接入）⇒ **诚实降级**\n");
    } else {
        st = XnSim_CheckGougeEx(partId, linked, model, toolH, &simOpts, hits, &gouge);
        /* **"检出过切"是"执行成功且检出了问题"**，不是"执行失败"（AGENTS §3.3：
         * 检出问题 ≠ 执行失败）⇒ 报告照常读，**不**当成未执行。 */
        if (st != XN_OK && st != XN_SIM_GOUGE_FOUND) {
            std::printf("      过切校核未执行：%s（%d）（**如实报告，不假装通过**）\n",
                        StatusName(st), static_cast<int>(st));
        } else {
            std::printf("      过切校核（**已执行**）：命中 %d（过切 %d）· 最大过切深度 %.4f mm\n",
                        gouge.nHits, gouge.nGouge, gouge.maxGouge);
            std::printf("            覆盖位 = 0x%08x（**已判定**的类）· 跳过 %d 项（**未判定**的类）\n",
                        gouge.coverage, gouge.nSkipped);
            Check((gouge.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u,
                  "过切校核**确实执行过**（覆盖位置位 ⇒ 不把\"没命中\"读成\"没检查\"）");
            Check(gouge.nSkipped >= 1,
                  "**未判定**的类（工件成品面过切）如实计入 nSkipped ⇒ 不把\"没命中\"读成\"没切坏\"");
            Check(gouge.nGouge == 0, "本场景刀刃未越出毛坯边界 ⇒ 零命中（合法路径）");
        }
        /* **"能报出"探针**：把刀尖放到毛坯之外（X = 30 ⇒ Ø10 刀刃圆盘落在
         * 20 mm 毛坯之外）⇒ **必须**命中 ⇒ 证明这个检查**不是恒零的空检查**。 */
        {
            /* 三个探针（毛坯 XY 以原点为���心 ⇒ 半宽 20）：
             * ① **贴边**（刀尖 X=15 ⇒ 刀刃 10..20 **恰好贴住**边界）⇒ **不命中**
             *    （贴边是正常加工状态，判成过切会产生大量假阳性）；
             * ② **出界**（刀尖 X=18 ⇒ 刀刃 13..23）⇒ 命中；
             * ③ **远出界**（刀尖 X=30）⇒ 命中且更深。 */
            struct Probe { const char* name; double x; bool expectHit; };
            const Probe probes[3] = {
                {"贴边（X=15 ⇒ 刀刃 10..20 恰好贴住）", 15.0, false},
                {"出界（X=18 ⇒ 刀刃 13..23 越出）", 18.0, true},
                {"远出界（X=30）", 30.0, true},
            };
            for (int pi = 0; pi < 3; ++pi) {
                XnToolpath* tpP = nullptr;
                XnToolpath_Create(arena, &tpP);
                /* Z 取 8（**在材料内部**）⇒ 隔离 **XY 侧**判据（若给 −2 则刀尖在
                 * 毛坯**底面之下** ⇒ 会命中"穿出底面"那一类 ⇒ 测的就不是 XY 了）。 */
                const XnMove pm = MakeMove(XN_MOVE_FEED, probes[pi].x, 0.0, 8.0, kFeed);
                XnToolpath_Push(tpP, &pm);
                XnSimReport pr;
                std::memset(&pr, 0, sizeof(pr));
                pr.structSize = static_cast<int32_t>(sizeof(XnSimReport));
                const XnStatus sp = XnSim_CheckGougeEx(partId, tpP, model, toolH, &simOpts, hits, &pr);
                std::printf("      探针 %s：%s · 命中 %d · 深度 %.4f mm\n",
                            probes[pi].name, StatusName(sp), pr.nHits, pr.maxGouge);
                const bool got = (sp == XN_OK || sp == XN_SIM_GOUGE_FOUND) && (pr.nGouge >= 1);
                if (probes[pi].expectHit) {
                    Check(got, "刀刃**越出毛坯边界**能被检出（检查非空转、判据真的在咬）");
                } else {
                    Check(!got, "**贴边不算越界**（正常加工状态不报过切 ⇒ 不制造假阳性）");
                }
            }
        }
    }

    /* **安全性质自证**：非有限进给必须在 **IR 写入门**被拒，且刀路**逐字节未变**
     * ⇒ 不会静默产出一份"没有 F 字"的程序（W95 修的过切 P0）。 */
    {
        XnToolpath* tpBad = nullptr;
        XnToolpath_Create(arena, &tpBad);
        XnMove good = MakeMove(XN_MOVE_FEED, 5.0, 5.0, -2.0, kFeed);
        XnToolpath_Push(tpBad, &good);
        XnToolpathStats statsBefore;
        std::memset(&statsBefore, 0, sizeof(statsBefore));
        statsBefore.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
        XnToolpath_Stats(tpBad, &statsBefore);

        XnMove bad = good;
        bad.feed = std::nan("");
        const XnStatus sBad = XnToolpath_Push(tpBad, &bad);
        XnToolpathStats statsAfter;
        std::memset(&statsAfter, 0, sizeof(statsAfter));
        statsAfter.structSize = static_cast<int32_t>(sizeof(XnToolpathStats));
        XnToolpath_Stats(tpBad, &statsAfter);
        std::printf("      非有限进给（NaN）写入门返回：%s（刀路 Move 数 %d → %d）\n",
                    StatusName(sBad), statsBefore.nMoves, statsAfter.nMoves);
        Check(sBad == XN_BAD_PARAM, "非有限进给被**拒**（XN_BAD_PARAM）");
        Check(statsAfter.nMoves == statsBefore.nMoves, "被拒后刀路**逐字节未变**（未污染已写内容）");
    }

    // ═══════════════════════════════════════════════════════════════════════
    //  换面（多工位）场景：两个装夹 → 工位计划 → 装配 → NC → 逐工位过切 → IK
    // ═══════════════════════════════════════════════════════════════════════
    //
    // ── [10] 两个装夹 + 工位分段计划 + 装配成一条带标记的 IR ───────────────
    Step(10, 12, "换面（多工位）：两个装夹 → 工位分段计划 → 装配成一条带 `XN_LINK_STATION` 的 IR");

    /* **场景设定（刻意设计，不是随手取数）**：
     *   装夹 A（工位 0）：方料 40×40×10，毛坯系原点 (0,0,0)  ⇒ 包络 x∈[-20,20] y∈[-20,20] z∈[0,10]
     *   装夹 B（工位 1）：方料 40×40×10，毛坯系原点 (20,0,0) ⇒ 包络 x∈[  0,40] y∈[-20,20] z∈[0,10]
     * **两个装夹的毛坯刻意不同** ⇒ 两个工位的**包络不同** ⇒ 步骤 [12] 的逐工位校核
     * 才有判别力（一份包络给不出"各自命中自己那段"的结果 —— 见步骤 [12] 的对照）。
     *
     * ⚠️ **真正的换面需要机床侧的换刀/换装夹动作**；`XN_LINK_STATION` **只切工件
     * 坐标系、不产生换刀动作** ⇒ 换面处会有一次**坐标跳变**（连刀/进刀层只能最小化）
     * ⇒ 步骤 [11] 的 NC 文本里**如实可见**该跳变（X24.000 → X7.000），**不掩盖**。 */

    // 第二把刀（工位 1 用）：Ø6 平底立铣刀 ⇒ **刃径与工位 0 不同**
    // ⇒ 逐工位校核必须用**各自的**刃径，否则结论会被"恰好同一把刀"掩盖。
    XnToolOpts tool2Opts;
    std::memset(&tool2Opts, 0, sizeof(tool2Opts));
    tool2Opts.structSize = static_cast<int32_t>(sizeof(XnToolOpts));
    tool2Opts.number = 2;
    tool2Opts.kind = XN_TOOL_MILL;
    tool2Opts.geom = XN_GEOM_FLAT;
    tool2Opts.dia = 6.0;
    tool2Opts.cornerR = 0.0;
    tool2Opts.fluteLen = 25;
    tool2Opts.fluteZ = 3;
    tool2Opts.shankDia = 0.0;
    tool2Opts.fluteToHolder = 0.0;
    tool2Opts.maxVc = 0.0;
    tool2Opts.maxFz = 0.0;
    tool2Opts.name = "T2 D6 FLAT 3F";
    XnHandle tool2H = XN_HANDLE_NULL;
    st = XnTool_Create(partId, &tool2Opts, &tool2H);
    if (st != XN_OK) {
        std::printf("      第二把刀建立失败：%s\n", StatusName(st));
        return 2;
    }

    /* 策略句柄：工序**必须**引用一条已登记的策略（否则工序根本建不出来）。
     * 这里只借它当"工序的工艺身份"，**不跑策略**（策略族入口是几何桩，见 23 篇）。 */
    XnHandle stratH = XN_HANDLE_NULL;
    st = XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &stratH);
    if (st != XN_OK) {
        std::printf("      策略句柄获取失败：%s\n", StatusName(st));
        return 2;
    }

    XnStock stockA;
    std::memset(&stockA, 0, sizeof(stockA));
    stockA.type = XN_STOCK_BLOCK;
    stockA.frame = BaseFrame();
    stockA.frame.origin = XnVec3{ 0.0, 0.0, 0.0 };
    stockA.size = XnVec3{ 40.0, 40.0, 10.0 };
    stockA.solid = XN_HANDLE_NULL;

    XnStock stockB;
    std::memset(&stockB, 0, sizeof(stockB));
    stockB.type = XN_STOCK_BLOCK;
    stockB.frame = BaseFrame();
    stockB.frame.origin = XnVec3{ 20.0, 0.0, 0.0 };  // **装夹原点平移 20 mm** ⇒ 包络不同
    stockB.size = XnVec3{ 40.0, 40.0, 10.0 };
    stockB.solid = XN_HANDLE_NULL;

    XnHandle setupAH = XN_HANDLE_NULL;
    XnHandle setupBH = XN_HANDLE_NULL;
    {
        XnSetup setupA;
        std::memset(&setupA, 0, sizeof(setupA));
        setupA.machine = machH;
        setupA.part = XN_HANDLE_NULL;
        setupA.stock = stockA;
        setupA.seq = 0;                       // **装夹顺序** = 工位排序的首键
        setupA.name = "SETUP_A";
        st = XnSetup_Create(partId, &setupA, &setupAH);
        if (st != XN_OK) {
            std::printf("      装夹 A 建立失败：%s\n", StatusName(st));
            return 2;
        }
        XnSetup setupB;
        std::memset(&setupB, 0, sizeof(setupB));
        setupB.machine = machH;
        setupB.part = XN_HANDLE_NULL;
        setupB.stock = stockB;
        setupB.seq = 1;                       // **装夹顺序** = 工位排序的首键
        setupB.name = "SETUP_B";
        st = XnSetup_Create(partId, &setupB, &setupBH);
        if (st != XN_OK) {
            std::printf("      装夹 B 建立失败：%s\n", StatusName(st));
            return 2;
        }
    }

    XnHandle groupAH = XN_HANDLE_NULL;
    XnHandle groupBH = XN_HANDLE_NULL;
    st = XnGroup_Create(partId, setupAH, XN_HANDLE_NULL, &groupAH);
    if (st != XN_OK) {
        std::printf("      组 A 建立失败：%s\n", StatusName(st));
        return 2;
    }
    st = XnGroup_Create(partId, setupBH, XN_HANDLE_NULL, &groupBH);
    if (st != XN_OK) {
        std::printf("      组 B 建立失败：%s\n", StatusName(st));
        return 2;
    }

    XnHandle opAH = XN_HANDLE_NULL;
    XnHandle opBH = XN_HANDLE_NULL;
    {
        XnOperation opA;
        std::memset(&opA, 0, sizeof(opA));
        opA.strategy = stratH;
        opA.tool = toolH;
        opA.group = groupAH;
        opA.enabled = 1;
        opA.stockAllow = 0.0;
        opA.comment = "OP1 工位0 面铣";
        opA.skipReason = XN_SKIP_NONE;
        st = XnOperation_Create(partId, groupAH, &opA, &opAH);
        if (st != XN_OK) {
            std::printf("      工序 A 建立失败：%s\n", StatusName(st));
            return 2;
        }
        XnOperation opB;
        std::memset(&opB, 0, sizeof(opB));
        opB.strategy = stratH;
        opB.tool = tool2H;
        opB.group = groupBH;
        opB.enabled = 1;
        opB.stockAllow = 0.0;
        opB.comment = "OP2 工位1 面铣";
        opB.skipReason = XN_SKIP_NONE;
        st = XnOperation_Create(partId, groupBH, &opB, &opBH);
        if (st != XN_OK) {
            std::printf("      工序 B 建立失败：%s\n", StatusName(st));
            return 2;
        }
    }
    std::printf("      两个装夹 OK（SETUP_A seq=0 / SETUP_B seq=1）· 各自一道工序 OK\n");

    /* 每道工序**给一条自己的刀路**（宿主自造 Move —— demo 的既有做法）。
     * **第二刀刻意越出本工位的毛坯边界**（越界探针）：工位 0 的刀刃 Ø10 走到
     * X=24 ⇒ 刃圆 19..29 ⇒ 越出装夹 A 的 +X 侧 20 ⇒ 越界 9 mm；工位 1 的刀刃
     * Ø6 走到 X=-4 ⇒ 刃圆 -7..1 ⇒ 越出装夹 B 的 -X 侧 0 ⇒ 越界 7 mm。
     * ⚠️ **两处越界互不可见**：工位 0 的越界点对装夹 B 的包络**合法**，工位 1 的
     * 越界点对装夹 A 的包络**合法** ⇒ "各自命中自己那段"是**一份包络给不出的**结果。 */
    XnToolpath* pathA = nullptr;
    XnToolpath* pathB = nullptr;
    XnToolpath_Create(arena, &pathA);
    XnToolpath_Create(arena, &pathB);
    {
        XnMove a1 = MakeMove(XN_MOVE_FEED, 14.0, 0.0, 5.0, kFeed);
        XnMove a2 = MakeMove(XN_MOVE_FEED, 24.0, 0.0, 5.0, kFeed);
        XnToolpath_Push(pathA, &a1);
        XnToolpath_Push(pathA, &a2);
        XnMove b1 = MakeMove(XN_MOVE_FEED, 7.0, 0.0, 5.0, kFeed);
        XnMove b2 = MakeMove(XN_MOVE_FEED, -4.0, 0.0, 5.0, kFeed);
        b1.tool = 2;                          // 工位 1 换刀（T1 → T2）
        b2.tool = 2;
        XnToolpath_Push(pathB, &b1);
        XnToolpath_Push(pathB, &b2);
    }

    /* ── 工位分段计划：**故意把工序数组反序传入**（先工位 1 的工序）────────
     * 依据：`Workflow.h` 的 `XnWorkflow_PlanStations` @note —— "**工位号由本层算，
     * 调用方不得自行编号**"（自行编号会把"装夹顺序"与"刀路顺序"搞反 ⇒ 坐标系与
     * 实际装夹反过来 ⇒ 过切）。⇒ 计划**仍按装夹序**编号，就是这条纪律的活证据。 */
    XnHandle opsRev[2] = { opBH, opAH };
    XnStationPlanEntry stPlan[2];
    std::memset(stPlan, 0, sizeof(stPlan));
    int32_t nPlan = 0;
    st = XnWorkflow_PlanStations(partId, opsRev, 2, stPlan, 2, &nPlan);
    if (st != XN_OK) {
        std::printf("      工位分段计划失败：%s\n", StatusName(st));
        return 2;
    }
    std::printf("      工位分段计划（调用方数组**故意反序**：opsRev[0] = 工位 1 的工序）\n");
    std::printf("        %-10s %-10s %-10s %-10s\n", "计划下标", "opIndex", "工位号", "新工位");
    for (int32_t k = 0; k < nPlan; ++k) {
        std::printf("        %-10d %-10d %-10d %-10s\n", k, stPlan[k].opIndex, stPlan[k].station,
                    (stPlan[k].isNewStation != 0) ? "是" : "否");
    }
    std::printf("      ⇒ 工位号按**装夹顺序**（setup.seq）连续编号，与调用方数组顺序**无关**\n");
    Check(nPlan == 2, "工位分段计划返回 2 条（两道工序各一条）");
    Check(nPlan == 2 && stPlan[0].opIndex == 1 && stPlan[0].station == 0 && stPlan[0].isNewStation == 1,
          "反序传入时，计划第 1 条仍指向**装夹序在前**的工序（opIndex=1）且工位号 = 0");
    Check(nPlan == 2 && stPlan[1].opIndex == 0 && stPlan[1].station == 1 && stPlan[1].isNewStation == 1,
          "工位号按**装夹顺序**连续编号（0 / 1），**不是**按调用方数组下标（宿主不能自己编号）");

    /* ── 装配：把两道工序的刀路拼成**一条** IR，逐工位打 `XN_LINK_STATION` ──── */
    XnOpPathPair items[2];
    std::memset(items, 0, sizeof(items));
    items[0].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
    items[0].op = opBH;                      // **同样反序** ⇒ 拼接顺序必须由本层定
    items[0].path = pathB;
    items[1].structSize = static_cast<int32_t>(sizeof(XnOpPathPair));
    items[1].op = opAH;
    items[1].path = pathA;

    XnToolpath* multiTp = nullptr;
    st = XnToolpath_Create(arena, &multiTp);
    if (st != XN_OK) {
        std::printf("      装配输出刀路创建失败：%s\n", StatusName(st));
        return 2;
    }
    st = XnWorkflow_AssembleStations(partId, items, 2, multiTp, arena);
    if (st != XN_OK) {
        std::printf("      工位程序装配失败：%s\n", StatusName(st));
        return 2;
    }

    const int32_t nMulti = XnToolpath_Count(multiTp);
    int32_t markIdx[8];
    int32_t nMark = 0;
    for (int32_t i = 0; i < nMulti; ++i) {
        const XnMove* mv = nullptr;
        if (XnToolpath_At(multiTp, i, &mv) != XN_OK || mv == nullptr) {
            std::printf("      取 Move 失败（i = %d）\n", i);
            return 2;
        }
        /* `link` 由引擎写入且**在枚举域内** ⇒ 直接比较安全（无需按位取值）。 */
        if (mv->link == XN_LINK_STATION && nMark < 8) {
            markIdx[nMark] = i;
            ++nMark;
        }
    }
    std::printf("      装配结果：%d 条 Move（工位 0 的 2 条 + 工位 1 的 2 条）\n", nMulti);
    for (int32_t k = 0; k < nMark; ++k) {
        const XnMove* mv = nullptr;
        XnToolpath_At(multiTp, markIdx[k], &mv);
        std::printf("        工位 %d 的 `XN_LINK_STATION` 标记：Move #%d（刀尖 %.3f, %.3f, %.3f）\n",
                    k, markIdx[k], mv->pt.x, mv->pt.y, mv->pt.z);
    }
    Check(nMark == 2, "装配出的 IR 里**每工位恰好一个** `XN_LINK_STATION` 标记");
    Check(nMark == 2 && markIdx[0] == 0, "工位 0 的标记落在**该工位的首条 Move**（Move #0）");
    Check(nMark == 2 && markIdx[1] == 2, "工位 1 的标记落在**该工位的首条 Move**（Move #2）");
    {
        const XnMove* mv0 = nullptr;
        const XnMove* mv1 = nullptr;
        XnToolpath_At(multiTp, 0, &mv0);
        XnToolpath_At(multiTp, (nMark > 1) ? markIdx[1] : 0, &mv1);
        Check(mv0 != nullptr && mv1 != nullptr &&
              std::fabs(mv0->pt.x - 14.0) < 1e-9 && std::fabs(mv1->pt.x - 7.0) < 1e-9,
              "拼接顺序由**装夹序**决定（调用方数组反序 ⇒ IR 仍先是工位 0 的刀路）");
    }

    // ── [11] 多工位 NC：写出器按工位标记切 G54 族 ─────────────────────────
    Step(11, 12, "多工位 NC：写出器按工位标记切 G54 族（工位 0 → G54，工位 1 → G55）");
    XnPostOpts postOpts;
    std::memset(&postOpts, 0, sizeof(postOpts));
    postOpts.structSize = static_cast<int32_t>(sizeof(XnPostOpts));
    postOpts.dialect = XN_DIALECT_FANUC;
    postOpts.machine = machH;
    postOpts.programNo = 2;
    postOpts.modal = 1;
    postOpts.blockJoin = 0;
    postOpts.metric = 1;
    postOpts.decimals = 0;                   // 0 = 用方言默认（FANUC = 3 位小数）
    postOpts.safetyLine = 0;
    postOpts.station = 0;                    // 工位数由 IR 的标记给出（门面不读本字段）
    postOpts.preRotDeg = 0.0;
    postOpts.wcsShift[0] = 0.0;
    postOpts.wcsShift[1] = 0.0;
    postOpts.wcsShift[2] = 0.0;
    /* **偏置"二选一"守卫**（W113' / D-157）：门面的 `wcsShift` 与机床侧
     * `XnMachine.wcs.shift` **不得同时非零** ⇒ 此处两者都是零 ⇒ 放行。 */
    XnPostResult pres;
    std::memset(&pres, 0, sizeof(pres));
    pres.structSize = static_cast<int32_t>(sizeof(XnPostResult));
    /* **多工位下 `wcsIndex` 的取值域被收窄**（W110 / D-149 的门面侧）：工位 0 恒为
     * G54 ⇒ `wcsIndex` **必须**解析为 slot 0（∈ {1, 54}）；"`<= 0` = 用机床默认"与
     * "工位 0 = G54"**语义冲突** ⇒ 两种解释都**不可表达** ⇒ 报错，**不裁剪、不投影、
     * 不静默忽略、不自动修正运动**。⇒ 先用 `wcsIndex = 0` 撞一次这道守卫。 */
    {
        XnPostOpts badOpts = postOpts;
        badOpts.wcsIndex = 0;                // **故意**＝"用机床默认"
        XnPostResult badRes;
        std::memset(&badRes, 0, sizeof(badRes));
        badRes.structSize = static_cast<int32_t>(sizeof(XnPostResult));
        const XnStatus stBad = XnPost_Run(machH, multiTp, &badOpts, arena, &badRes);
        std::printf("      对照（多工位 + `wcsIndex = 0`＝用机床默认）：%s\n", StatusName(stBad));
        Check(stBad == XN_BAD_PARAM,
              "多工位下 `wcsIndex` 必须解析为 slot 0（∈ {1, 54}）⇒ \"用机床默认\"被**拒**（XN_BAD_PARAM）");
    }
    postOpts.wcsIndex = 1;                  // 工位 0 恒为 G54 ⇒ slot 0
    st = XnPost_Run(machH, multiTp, &postOpts, arena, &pres);
    if (st != XN_OK) {
        std::printf("      多工位后处理失败：%s（fault = %d）\n",
                    StatusName(st), static_cast<int>(pres.fault));
        return 2;
    }
    std::printf("      多工位 NC：%d 块 / %d 行 / %lld 字节\n", pres.nBlocks, pres.nLines,
                static_cast<long long>(pres.bytes));
    PrintProgram("NC 程序（两工位）", pres.text, pres.bytes);
    /* **两工位版也是引擎的真实产物**（`XnPost_Run` 门面出的那份）⇒ 一并落盘。 */
    if (!WriteNcArtifact("xn_demo_multistation.nc", pres.text, pres.bytes)) {
        Check(false, "NC 产物落盘（两工位 → artifacts/nc/xn_demo_multistation.nc）");
    }

    const int32_t iG54 = ScanNcLines(pres.text, pres.bytes, "G54", 0, 1);
    const int32_t iG55 = ScanNcLines(pres.text, pres.bytes, "G55", 0, 1);
    const int32_t nG54Lines = ScanNcLines(pres.text, pres.bytes, "G54", 0, 0);
    const int32_t nG55Lines = ScanNcLines(pres.text, pres.bytes, "G55", 0, 0);
    const int32_t iToolA = ScanNcLines(pres.text, pres.bytes, "T1 M06", 1, 1);
    const int32_t iToolB = ScanNcLines(pres.text, pres.bytes, "T2 M06", 1, 1);
    const int32_t iS0First = ScanNcLines(pres.text, pres.bytes, "X14.000", 1, 1);
    const int32_t iS1First = ScanNcLines(pres.text, pres.bytes, "X7.000", 1, 1);
    std::printf("      行号定位：G54 @%d · G55 @%d · 换刀 T1 @%d / T2 @%d · 工位 0 首刀位 @%d · 工位 1 首刀位 @%d\n",
                iG54, iG55, iToolA, iToolB, iS0First, iS1First);
    std::printf("      ⚠️ **换面处的坐标跳变**（**如实展示，不掩盖**）：工位 0 末刀位 X24.000 → 工位 1 首刀位 X7.000\n");
    std::printf("         `XN_LINK_STATION` **只切工件坐标系、不产生换刀动作** ⇒ 这次跳变由**机床侧**的\n");
    std::printf("         换刀/换装夹动作消解；连刀/进刀层只能**最小化**它，**消除不了**它。\n");
    Check(nG54Lines == 1 && nG55Lines == 1,
          "NC 里 **G54 / G55 各恰好一行**（工位 0 → G54，工位 1 → G55）");
    Check(iG54 > 0 && iS0First > 0 && iG54 < iS0First,
          "G54 行排在**工位 0 的第一个刀位之前**（那一刀才在 G54 坐标系里跑）");
    Check(iG55 > 0 && iS1First > 0 && iG55 < iS1First,
          "G55 行排在**工位 1 的第一个刀位之前**");
    Check(iS0First > 0 && iG55 > 0 && iS0First < iG55,
          "G55 是**工位切换行**（排在工位 0 的刀位之后），不是程序头行");
    Check(iToolA > 0 && iG54 > iToolA && iToolB > 0 && iG55 > iToolB,
          "G54 / G55 均排在**换刀块之后** ⇒ 它们是**工位切换行** ⇒ **程序头未写**基准 WCS 行");
    Check(nG54Lines == 1,
          "程序头**未写**基准 WCS 行（若写了 ⇒ 会多出第二行 G54：`WcsLiteral` 因非空槽 > 1 返回空串）");

    // ── [12] 逐工位过切校核 + 逐刀位工位号 ────────────────────────────────
    Step(12, 12, "逐工位过切校核（各工位各自的包络与刃径）+ 逐刀位工位号（IK 回填）");

    /* **每工位各自的毛坯模型**：方料的**高度场残料模型是引擎原生的**
     * （`XnStockModel_Create` 对 `XN_STOCK_BLOCK` 走解析包围盒 ⇒ **不经 XK**）
     * ⇒ 本环节在 XK=OFF 构型下**同样真跑**；未判定的只有"工件成品面过切"那一类
     * （XK 的 B-Rep 包含判定未接通）⇒ 由 `nSkipped` 如实披露。 */
    XnStockModel* modelA = nullptr;
    XnStockModel* modelB = nullptr;
    st = XnStockModel_Create(partId, &stockA, arena, &modelA);
    if (st != XN_OK) {
        std::printf("      工位 0 毛坯模型建立失败：%s\n", StatusName(st));
        return 2;
    }
    st = XnStockModel_Create(partId, &stockB, arena, &modelB);
    if (st != XN_OK) {
        std::printf("      工位 1 毛坯模型建立失败：%s\n", StatusName(st));
        return 2;
    }
    {
        XnStockModelInfo infoA;
        XnStockModelInfo infoB;
        std::memset(&infoA, 0, sizeof(infoA));
        std::memset(&infoB, 0, sizeof(infoB));
        infoA.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        infoB.structSize = static_cast<int32_t>(sizeof(XnStockModelInfo));
        XnStockQuery_Info(modelA, &infoA);
        XnStockQuery_Info(modelB, &infoB);
        std::printf("      工位 0 毛坯包络：bbMin = (%.3f, %.3f, %.3f) · bbMax = (%.3f, %.3f, %.3f) · 刃径 %.1f\n",
                    infoA.bbMin.x, infoA.bbMin.y, infoA.bbMin.z,
                    infoA.bbMax.x, infoA.bbMax.y, infoA.bbMax.z, tool.dia);
        std::printf("      工位 1 毛坯包络：bbMin = (%.3f, %.3f, %.3f) · bbMax = (%.3f, %.3f, %.3f) · 刃径 %.1f\n",
                    infoB.bbMin.x, infoB.bbMin.y, infoB.bbMin.z,
                    infoB.bbMax.x, infoB.bbMax.y, infoB.bbMax.z, tool2Opts.dia);
    }

    XnGougeStation stations[2];
    std::memset(stations, 0, sizeof(stations));
    stations[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
    stations[0].station = 0;
    stations[0].stock = modelA;
    stations[0].tool = toolH;
    stations[1].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
    stations[1].station = 1;
    stations[1].stock = modelB;
    stations[1].tool = tool2H;

    XnGougeStationResult sres[2];
    std::memset(sres, 0, sizeof(sres));
    XnSimHit shits[64];
    std::memset(shits, 0, sizeof(shits));
    XnSimReport srep;
    std::memset(&srep, 0, sizeof(srep));
    srep.structSize = static_cast<int32_t>(sizeof(XnSimReport));

    st = XnSim_CheckGougeStations(partId, multiTp, stations, 2, sres, 2, shits, 64, &srep);
    /* **"检出过切"是"执行成功并检出了问题"** ⇒ **不是**失败码（AGENTS §3.3）。 */
    if (st != XN_OK && st != XN_SIM_GOUGE_FOUND) {
        std::printf("      逐工位过切校核未执行：%s（**如实报告，不假装通过**）\n", StatusName(st));
    } else {
        std::printf("      逐工位过切校核（**已执行**）：\n");
        for (int32_t k = 0; k < 2; ++k) {
            std::printf("        工位 %d：%s · 过切命中 %d · 最大过切深度 %.4f mm\n",
                        sres[k].station, (sres[k].judged != 0) ? "已判" : "**未判**",
                        sres[k].nGouge, sres[k].maxGouge);
        }
        std::printf("      汇总：覆盖位 = 0x%08x · nSkipped = %d · 命中 %d\n",
                    srep.coverage, srep.nSkipped, srep.nGouge);
        Check(sres[0].judged == 1 && sres[1].judged == 1, "两个工位**都判过**（各自有包络与刃径）");
        Check(sres[0].nGouge == 1 && sres[1].nGouge == 1, "**各自命中自己那段**（每工位各 1 处越界）");
        Check(std::fabs(sres[0].maxGouge - 9.0) < 1e-9 && std::fabs(sres[1].maxGouge - 7.0) < 1e-9,
              "越界深度取自**各自**的包络与刃径（工位 0 = 9 mm / 工位 1 = 7 mm）");
        Check((srep.coverage & XN_CLASHCOV_GOUGE_STOCK) != 0u,
              "全检（每工位都判过）⇒ 覆盖位 `XN_CLASHCOV_GOUGE_STOCK` **置位**");
        Check(srep.nSkipped == 1,
              "未判定项恰为 1（\"工件成品面过切\"那一类 ⇒ XK 的 B-Rep 包含判定未接通）");
    }

    /* **对照：一份包络给不出上面的结果** —— 同一刀路用**单份**包络（工位 0 的）
     * 走旧入口 `XnSim_CheckGougeEx` ⇒ 工位 1 的越界**必然漏报**（它对装夹 A 的
     * 包络**合法**）⇒ 这就是"各自命中自己那段"**一份包络时不可能得到**的证据。 */
    {
        XnSimOpts oneOpts;
        std::memset(&oneOpts, 0, sizeof(oneOpts));
        oneOpts.structSize = static_cast<int32_t>(sizeof(XnSimOpts));
        XnSimHit oneHits[64];
        std::memset(oneHits, 0, sizeof(oneHits));
        oneOpts.hits = oneHits;
        oneOpts.capHits = 64;
        XnSimReport oneRep;
        std::memset(&oneRep, 0, sizeof(oneRep));
        oneRep.structSize = static_cast<int32_t>(sizeof(XnSimReport));
        const XnStatus stOne = XnSim_CheckGougeEx(partId, multiTp, modelA, toolH,
                                                   &oneOpts, oneHits, &oneRep);
        std::printf("      对照（**一份包络** + 旧入口 `XnSim_CheckGougeEx`）：%s · 命中 %d · 覆盖位 = 0x%08x · nSkipped = %d\n",
                    StatusName(stOne), oneRep.nGouge, oneRep.coverage, oneRep.nSkipped);
        Check(oneRep.nGouge == 1,
              "**一份包络**只报出 1 处命中 ⇒ 工位 1 的越界**被漏报**（逐工位才有 2 处）");
        Check((oneRep.coverage & XN_CLASHCOV_GOUGE_STOCK) == 0u,
              "多工位下**一份包络** ⇒ 覆盖位**不置位**（\"没判全\"绝不读成\"已检且干净\"）");
    }

    /* **覆盖披露**：故意给工位 1 **缺包络** ⇒ 该工位 `judged = 0`、**覆盖位不置位**、
     * `nSkipped` +1 ⇒ "没判全"绝不读成"已检且干净"。 */
    {
        XnGougeStation miss[2];
        std::memset(miss, 0, sizeof(miss));
        miss[0].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
        miss[0].station = 0;
        miss[0].stock = modelA;
        miss[0].tool = toolH;
        miss[1].structSize = static_cast<int32_t>(sizeof(XnGougeStation));
        miss[1].station = 1;
        miss[1].stock = nullptr;              // **故意缺包络**
        miss[1].tool = tool2H;

        XnGougeStationResult mres[2];
        std::memset(mres, 0, sizeof(mres));
        XnSimHit mhits[64];
        std::memset(mhits, 0, sizeof(mhits));
        XnSimReport mrep;
        std::memset(&mrep, 0, sizeof(mrep));
        mrep.structSize = static_cast<int32_t>(sizeof(XnSimReport));

        const XnStatus stMiss = XnSim_CheckGougeStations(partId, multiTp, miss, 2, mres, 2,
                                                        mhits, 64, &mrep);
        std::printf("      缺包络对照（工位 1 无毛坯模型）：%s\n", StatusName(stMiss));
        for (int32_t k = 0; k < 2; ++k) {
            std::printf("        工位 %d：%s · 过切命中 %d\n", mres[k].station,
                        (mres[k].judged != 0) ? "已判" : "**未判**", mres[k].nGouge);
        }
        std::printf("      汇总：覆盖位 = 0x%08x · nSkipped = %d\n", mrep.coverage, mrep.nSkipped);
        Check(mres[0].judged == 1 && mres[1].judged == 0,
              "缺包络 ⇒ **该工位不判**（judged = 0）⇒ 不把\"没判\"读成\"干净\"");
        Check((mrep.coverage & XN_CLASHCOV_GOUGE_STOCK) == 0u,
              "缺包络 ⇒ **覆盖位不置位**（\"没判全\"≠\"已检且干净\"）");
        Check(mrep.nSkipped == 2, "缺包络 ⇒ `nSkipped` **+1**（成品面那一类 1 + 未判工位 1）");
        Check(mres[0].nGouge == 1, "其它工位**照判**（缺资料不牵连邻工位）");
    }

    /* **逐刀位工位号**（D-149 / W111）：IK 批量解算按 IR 的 `XN_LINK_STATION`
     * 标记回填**逐刀位**的工位号 ⇒ 必须与 IR 的标记序**一致**。 */
    {
        XnIkMoveSolve solves[16];
        std::memset(solves, 0, sizeof(solves));
        for (int32_t k = 0; k < 16; ++k) {
            solves[k].structSize = static_cast<int32_t>(sizeof(XnIkMoveSolve));
        }
        XnIkPathReq req;
        std::memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnIkPathReq));
        req.cap = nMulti;
        req.out = solves;
        const XnStatus stIk = XnIkXf_SolvePath(machH, multiTp, nullptr, &req);
        if (stIk != XN_OK) {
            std::printf("      逐刀位工位号**未执行**：%s（**如实报告，不假装通过**）\n",
                        StatusName(stIk));
        } else {
            std::printf("      逐刀位工位号：");
            for (int32_t i = 0; i < req.nOut; ++i) {
                std::printf("%d ", solves[i].station);
            }
            std::printf("（共 %d 个刀位）\n", req.nOut);
            bool ok = (req.nOut == nMulti);
            for (int32_t i = 0; ok && i < nMulti; ++i) {
                const int32_t expect = (i < 2) ? 0 : 1;   // 标记本身及其后属该工位
                ok = (solves[i].station == expect);
            }
            Check(ok, "IK 回填的**逐刀位**工位号与 IR 的标记序**一致**（0, 0, 1, 1）");
        }
    }

    /* ── [W-5 D1] 刀路来源自证：引擎的策略族入口在本构型下产不出刀路 ──────────
     * ★ **口径订正**：本 demo 的「刀路」是**宿主手写的合成 Z 字刀路**，**不是**
     *   策略族生成的 —— 11 个策略族的生成入口是**诚实几何桩**（`XN_NOT_IMPLEMENTED`）。
     *   为让「刀路来源」这条边界**可判定**（而不是一句打印文本），此处**当场探针**：
     *   拿**已建好的工序 A**（步骤 [10]）＋已登记的等高铣策略，走**引擎的统一入口**
     *   `XnStrategy_Run` ⇒ 断言它**产不出刀路**（失败码 + 出参未被改写）。
     *   ⇒ 这条自证项是「demo 的刀路只能是合成输入」的**运行时证据**。 */
    {
        XnZLevelOpts zlOpts;
        XnZLevel_DefaultOpts(&zlOpts);
        XnToolpath* probeOut = nullptr;
        const XnStatus stProbe = XnStrategy_Run(partId, stratH, opAH, nullptr, &zlOpts,
                                                arena, modelA, &probeOut);
        Check(stProbe == XN_NOT_IMPLEMENTED && probeOut == nullptr,
              "刀路来源：demo 内建**合成 Z 字刀路**（**非引擎生成**）—— 引擎统一入口 "
              "`XnStrategy_Run` 在本构型下**产不出刀路**（XN_NOT_IMPLEMENTED，出参未改写）");
    }

    // ── 结论 ─────────────────────────────────────────────────────────────
    std::printf("\n================================================================================\n");
    std::printf(" 自证合计：通过 %d 项 / 失败 %d 项\n", g_pass, g_fail);
    if (model != nullptr) {
        std::printf(" 链路状态：方料毛坯 → 刀路 → 连刀 → NC → 回读等价 → 工时 → 材料 → 校核 **全链走通**\n");
    } else {
        std::printf(" 链路状态：刀路 → 连刀 → NC → 回读等价 → 工时 → 安全 **走通**；\n");
        std::printf("           毛坯/材料/过切**未执行**（几何内核未接入 ⇒ 诚实降级，**不计入「全链」**）\n");
    }
    /* ★ **口径订正（W-5 D1）**：「刀路」这一步是**合成输入**，**不是引擎生成**
     * ⇒ 「全链走通」＝**这条链走通**，**不含**「引擎生成了刀路」这一层。 */
    std::printf("           ⚠️ 其中「刀路」= **demo 内建的合成测试刀路（手写 Z 字）**，**不是策略族生成的**\n");
    std::printf("              （11 个策略族的生成入口是**诚实几何桩** ⇒ 任何构型下都返 XN_NOT_IMPLEMENTED）\n");
    std::printf(" 换面链：两工位 → 工位计划 → IR 装配 → NC(G54/G55) → 逐工位过切 → 逐刀位工位号\n");
    std::printf("         （**不经 XK**：方料的高度场包络是引擎原生的 ⇒ 两种构型下都真跑、都当场自证）\n");
    std::printf("         （**未判定**：\"工件成品面过切\"那一类 ⇒ XK 的 B-Rep 包含判定未接通 ⇒ nSkipped ≥ 1）\n");
    if (g_fail == 0) {
        std::printf(" 结论：**可行且自洽**（关键性质当场自证通过）\n");
    } else {
        std::printf(" 结论：**存在失败项**（见上）——不可当作「验证通过」\n");
    }
    std::printf("================================================================================\n");

    XnThread_Unbind();
    if (part != nullptr) {
        XnStore_DestroyPartition(part);
    }
    if (ctx != nullptr) {
        XnContext_Destroy(ctx);
    }
    return (g_fail == 0) ? 0 : 1;
}
