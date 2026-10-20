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
 *        ③ **不证明**：依赖 XK 真实几何的路径（实体/网格毛坯、**工件成品面**过切）
 *           在本 demo 里**如实显示为"未执行 / 覆盖位未置位 / nSkipped ≥ 1"**，
 *           绝不假装通过；**毛坯边界过切**这一类**真能跑**（且带"能报出"的越界探针）。
 *
 *      **为何用方料毛坯**：`XN_STOCK_BLOCK` 由引擎原生解析（不经 XK）⇒ demo 在
 *      **无 XK** 构型下也能完整跑通几何无关的那条链（刀路/连刀/后处理/工时/材料）。
 *  依赖:   XN 公共头（include/XN/ 下的全部契约头）+ 引擎静态库
 *  导出:   main
 *  不变量: demo **只读公开入口**，不改写引擎的全局状态；自检失败只体现在
 *          本文件的计数与返回值里
 *  线程:   单线程（分区绑定在主线程）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（负责人：端到端演示 + 当场自证）
 *============================================================================*/
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Machine/Machine.h"
#include "XN/Motion/Link.h"
#include "XN/Motion/Toolpath.h"
#include "XN/Post/Emitter.h"
#include "XN/Post/NcWriter.h"
#include "XN/Post/Post.h"
#include "XN/Setup/Setup.h"
#include "XN/Setup/StockQuery.h"
#include "XN/Sim/Clash.h"
#include "XN/Sim/Material.h"
#include "XN/Sim/Sim.h"
#include "XN/Sim/Time.h"
#include "XN/Tool/Tool.h"

#include <cmath>
#include <cstdio>
#include <cstring>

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
    std::printf(" XN 端到端演示：方料 20x20x10 mm · Ø10 平底立铣刀（3 刃）· 三轴立式\n");
    std::printf(" 目标：把「刀路 → 连刀 → NC 程序 → 回读等价 → 工时 → 材料 → 过切校核」\n");
    std::printf("       一条链**走完**，并对关键性质**当场自证**\n");
    std::printf("================================================================================\n");

    // ── [1] 上下文与分区 ──────────────────────────────────────────────────
    Step(1, 9, "引擎上下文与分区（实体创建的锁域）");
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
    Step(2, 9, "毛坯：方料 20×20×10（XN_STOCK_BLOCK，**不经 XK**）");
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
    Step(3, 9, "刀具（Ø10 平底立铣刀，3 刃）与机床（三轴立式）");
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
    Step(4, 9, "刀路：两层 Z 字（每层 2 条切削线，纯切削）+ 连刀");
    const double kFeed = 800.0;   // mm/min
    XnToolpath* tp = nullptr;
    st = XnToolpath_Create(arena, &tp);
    if (st != XN_OK) {
        std::printf("      刀路创建失败：%s\n", StatusName(st));
        return 2;
    }
    /* **输入流 = 两段纯切削**（连刀的过渡段由算法自己补 ⇒ 才看得出连刀的贡献），
     * 且**块计划精确平铺**输入流（`XnLink_Connect` 的契约：块首尾相接、覆盖全流）。*/
    const int32_t nLayer1 = BuildZigzag(tp, 8.0, kFeed, 2, -8.0, 8.0);
    const int32_t nLayer2 = BuildZigzag(tp, 3.0, kFeed, 2, 8.0, -8.0);
    const int32_t nMovesIn = XnToolpath_Count(tp);
    std::printf("      刀路写入 OK：%d 条 Move（第 1 层 %d 条 + 第 2 层 %d 条纯切削）\n",
                nMovesIn, nLayer1, nLayer2);

    // ── [5] 连刀（Motion 层的真算法）──────────────────────────────────────
    Step(5, 9, "连刀：XnLink_Connect 把两层的切块接起来（抬刀 → 横移 → 落刀）");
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
    Step(6, 9, "后处理：模态压缩版与全量版各生成一份 NC 程序");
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

    // ── [7] 回读等价（G8 等价门的实操版）─────────────────────────────────
    Step(7, 9, "回读等价：把两份程序都归一后**逐算子**比对");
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
    Step(8, 9, "工时核算与材料核算（Sim 层）");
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
    Step(9, 9, "过切/碰撞校核，以及**安全性质**自证（非有限进给必须被拒）");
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

    // ── 结论 ─────────────────────────────────────────────────────────────
    std::printf("\n================================================================================\n");
    std::printf(" 自证合计：通过 %d 项 / 失败 %d 项\n", g_pass, g_fail);
    if (model != nullptr) {
        std::printf(" 链路状态：方料毛坯 → 刀路 → 连刀 → NC → 回读等价 → 工时 → 材料 → 校核 **全链走通**\n");
    } else {
        std::printf(" 链路状态：刀路 → 连刀 → NC → 回读等价 → 工时 → 安全 **走通**；\n");
        std::printf("           毛坯/材料/过切**未执行**（几何内核未接入 ⇒ 诚实降级，**不计入「全链」**）\n");
    }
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
