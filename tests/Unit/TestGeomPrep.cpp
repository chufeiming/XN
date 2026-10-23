/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestGeomPrep.cpp
 *  模块:   tests / Unit（L2 单元层）/ geomprep（L4 几何准备）
 *  职责:   对 src/GeomPrep/ 的诚实桩降级、纯值判据与失败契约做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本层的前提是"几何缺席"**：本工程以 `-DXN_WITH_XK=OFF` 构建，XK 的面遍历、
 *      法向提取、布尔与网格化算子全部不可用。因此 L4 的正确行为不是"能算出面数与
 *      法向"，而是**如实降级**：凡必须依赖真实几何的入口返回 `XN_NOT_IMPLEMENTED`
 *      且**不改写调用方出参**——绝不用假坐标 / 随机数糊过去（AGENTS.md §3.4）。
 *      若哪天这些入口在无 XK 构型下"成功"了，本用例反而判红：那说明有人在没有
 *      几何的情况下臆造了几何。
 *
 *      **构型感知（D-72）**：接上 XK（`-DXN_WITH_XK=ON` ⇒ `XN_HAVE_XK=1` PUBLIC
 *      传播到本目标）后，"几何缺席"这个前提**不再成立**，容差入口也不再降级；
 *      此时本用例改为断言"**非引用句柄按垃圾进报错**"（`XN_BAD_PARAM`，即
 *      `XnBody_Resolve` 的载荷标记校验生效）且同样**不改写调用方出参**。
 *      **引用路径的正确性**（`tolEff` 与 `XkTol_Effective` **逐位相同**）由 XK
 *      接入阶段 1 的离屏探针覆盖，**不在本用例内**——本用例的 `body` 是裸实体，
 *      不是经引用桥登记的引用。
 *
 *      **不依赖 XK 的簿记与判据必须真实实现**（AGENTS.md §3.4 后半句）：毛坯定义
 *      的几何自洽性校验（`XnStock_Validate`）是纯值判据，本层已完整实现，故本用例
 *      对它做**逐条**断言——含 NaN 拦截（判据写成 `!(x > 0)` 而非 `x <= 0`，
 *      前者对 NaN 成立、后者漏放）与"失败原因走 `*fault` 通道"的处置。
 *
 *      **失败路径不改写调用方出参**（17 篇 §3.1 主表）：本层几乎所有入口在无 XK
 *      构型下走的都是失败路径，故"出参没被改写"是本层**最容易被违反**的一条——
 *      一旦某个桩顺手写了 `*n = 0`，调用方就会把"失败"误读成"结果为空"。
 *      本用例对每条失败路径都先埋哨兵值，再断言其未被改写。
 *
 *      **契约缺口（现象 → 依据 → 处置 → 待裁）**：
 *      ① 现象——`XnGeomSet_Create` 的冻结签名收不到已算好的不可达报告，实现只能
 *         按空报告建集（`src/GeomPrep/GeomSet.cpp` 缺口 ④）。
 *         依据——`XN/GeomPrep/GeomSet.h` 的 `XnGeomSet_Create` 签名与 `XnUnreach`
 *         字段之间无入参通道。
 *         处置——遵契约：按空报告建集，不擅自扩签名（公共头已冻结）。
 *         待裁——不可达报告是否改由 `XnGeomPrep_Build` 的流水线组装阶段带入。
 *      ② 现象——`XnStock_CheckBarFit` 的判据②（偏心量 > `t_chuck`）只用标量、
 *         本可脱离 XK 判定，但整入口被列入降级清单。
 *         依据——`XN/GeomPrep/Stock.h` 降级清单 + `src/GeomPrep/Stock.cpp` 缺口 ③。
 *         处置——遵契约返回 `XN_NOT_IMPLEMENTED`，不擅自提前给结论。
 *         待裁——是否允许在无 XK 时给出"判据②已成立 ⇒ 装不下"的确定结论。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/{Handle,Mem,Status,Store,Thread}.h、
 *           XN/GeomPrep/{Defeature,GeomOps,GeomSet,Prep,Stock}.h、XN/Setup/Setup.h
 *  导出:   用例 Unit.GeomPrepStockValidate、Unit.GeomPrepHonestStub、
 *          Unit.GeomPrepFailureContract、Unit.GeomPrepDefaults
 *  不变量: 几何依赖入口在无 XK 构型下一律 XN_NOT_IMPLEMENTED 且不改写出参；
 *          纯值校验对荒谬输入（含 NaN）判红并给出原因分类；
 *          其余失败路径不写调用方出参
 *  线程:   单线程（测试工具；每个用例自建上下文与分区，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-23  rev8  W267：**几何运算面（L4 运算面 `XN/GeomPrep/GeomOps.h`）**
 *                    的覆盖（**并入既有用例**，未新增 `XN_TEST` 名——本组不拥有
 *                    `tests/Framework/TestMain.cpp` 的声明清单）：
 *                    ① `Unit.GeomPrepHonestStub`：**8 个入口全部** `XN_NOT_IMPLEMENTED`
 *                    且**出参逐字节未改写**（哨兵实测；XK=OFF 构型）；XK=ON 构型
 *                    下 **P1 包围盒真跑通**（`bbMax - bbMin` 与盒 20×30×40
 *                    **逐位相等，容差 0**，且与 `XkBody_BBox` 逐位相同 ⇒ 本层
 *                    **不二次加工**；同一输入两次调用逐位相同 ⇒ 确定性）。
 *                    ② `Unit.GeomPrepFailureContract`：新入口的**纯值守卫**
 *                    （空出参 / 非法分区号 / 结构体版本不符 / 非有限浮点 /
 *                    非法操作码 / 负容差）⇒ `XN_BAD_PARAM` 且**出参逐字节未改写**；
 *                    并以 `XN_NOTE` **如实登记** `XN_OVERFLOW`（写需求数）路径
 *                    在本波**不可达**（P2–P8 全为诚实桩）⇒ 契约已冻结、运行期
 *                    **未验证**（不写成"已覆盖"）。
 *      2026-10-20  rev7  W107：**失败分类的失败期通道**（0.2.0 清单第 9 项；
 *                    **并入既有用例**，未新增 `XN_TEST` 名）：
 *                    ① `Unit.GeomPrepFailureContract`（两构型同结论）：失败点 ⇒
 *                    **对应**分类（无体 ⇒ `NO_BODY` / 调用方判据非法 ⇒ `TOL_BAD` /
 *                    其余 ⇒ `OTHER`），**不是**一律 `OTHER`；`faultOut` 传 `NULL`
 *                    ⇒ **不崩**且行为与带分类时**逐位相同**；失败时句柄出参哨兵
 *                    **逐字节未改写**。
 *                    ② `Unit.GeomPrepHonestStub`（**XK 构型分支**）：**几何侧非
 *                    有限 ⇒ `XN_PREP_FAULT` 且 `faultOut == XN_PREPFAULT_NONFINITE`**
 *                    ——用**分区级容差覆盖**（几何侧的容差来源）设为 `+Inf` 真实触发
 *                    （不靠假坐标 / 随机数）；成功 ⇒ `faultOut == XN_PREPFAULT_OK`。
 *                    ③ **XK 构型 A 分支**：诚实降级 ⇒ 分类 = `OTHER`（"没有几何就
 *                    没有细分"）；几何侧守卫**不可达** ⇒ 以 `XN_NOTE` 如实登记为
 *                    **未验证**（真身落在 XK 构型分支）。
 *                    ④ **判别性实测**：回退失败分类通道 ⇒ 新断言**转红**
 *                    （XK=OFF `failed=6` / XK=ON `failed=7`），复原 ⇒ 回到
 *                    `failed=1`（仅框架故意的 XFAIL）。
 *      2026-10-20  rev6  W101：**判据侧的非有限守卫**（D-139 ③ 移交项；**并入既有用例**
 *                    `Unit.GeomPrepFailureContract`，未新增 `XN_TEST` 名）：
 *                    ① `XnDefeatOpts.minFeatRadius` / `.apMin` / `.slenderMax` 带
 *                    `NaN` / `−Inf` ⇒ `XN_BAD_PARAM`（改前**静默落到缺省分支** =
 *                    静默钳制）⇒ 句柄出参哨兵**逐字节未改写**且**实体表用量零增长**
 *                    （守卫在分配之前）；`+Inf` 与 `toolREff` 的既有守卫**原样保留**。
 *                    ② **反向判据**：有限但越界（`minFeatRadius = −1` / `apMin = 0` /
 *                    `slenderMax = −2`）⇒ 与"全合法基线"**行为逐位相同** ⇒ 证明本批
 *                    **只判非有限**、未越权加值域判据。
 *                    ③ 几何侧守卫（`rec->size` / `tolEff` ⇒ `XN_PREP_FAULT`）在本
 *                    构型**不可达**（几何入口诚实降级）⇒ 以 `XN_NOTE` **如实登记为
 *                    未验证**，不写成"没有"。
 *      2026-10-20  rev4  补 L4 几何准备层的**第三类浮点入参**（D-94）回归覆盖
 *                    （**并入既有用例**，未新增 `XN_TEST` 名）：
 *                    ① `Unit.GeomPrepStockValidate`：`+Inf` 毛坯尺寸 ⇒
 *                    `XN_BAD_PARAM`（改前 `XN_OK` ⇒ **无限毛坯通过校验**），
 *                    `*fault` 出参哨兵未改写；`-Inf` 仍由**既有**判据判
 *                    `XN_PREP_FAULT`（判据与错误码未动）；合法入参**逐位不变**
 *                    （D-93 位模式硬判据）。
 *                    ② `Unit.GeomPrepFailureContract`：九个入口的逐字段非有限
 *                    拒绝（毛坯尺寸 / 坐标系 / 夹持参数 / 余量选项 / 容差选项 /
 *                    缝合容差）⇒ `XN_BAD_PARAM` + **出参哨兵逐字节未改写**；
 *                    守卫**置于诚实桩之前** ⇒ 两构型同结论。
 *                    ③ `Unit.GeomPrepHonestStub`（XK 构型分支）：`+Inf` 权重
 *                    ⇒ `XN_BAD_PARAM`（改前 `faceAllow = NaN` ⇒ 静默错误几何）；
 *                    合法余量分配两次**逐位相同**。
 *      2026-10-20  rev3  补两项去特征缺陷的回归覆盖（**并入既有用例**
 *                    `Unit.GeomPrepHonestStub`，未新增 `XN_TEST` 名）：
 *                    ① **记录含"可加工"者**（D-121 ④）：3mm 刀判 20×30×40 盒 ⇒
 *                    记录 6 条 / 不可达 0 / **可达判决 6 条**（改前：记录 0 条 /
 *                    可达判决 0 条）⇒ 冻结头 `nRec` 语义兑现；轨迹与记录仍一一
 *                    对应（逐条 `elem` 相等）。
 *                    ② **薄壁/台阶的平面成对判据**（D-121 ⑤）：R_eff=20 ⇒ 薄壁
 *                    4 条（t=20 与 t=30 两对壁）+ 窄槽 2 条（**逐字节未变**）
 *                    + 台阶 0 条（改前：薄壁 0 条 / 台阶 0 条）；并登记**写路径
 *                    超限（特征数 > 2048 ⇒ `XN_OOM`）在本构型不可端到端触发**
 *                    （XK 公开算子最多 258 面）⇒ 改断言**读路径不静默截断**
 *                    （`cap` 不足 ⇒ `XN_OVERFLOW` + 需求数）。
 *      2026-10-20  rev2  补 `XnDefeat_AskLogs` 判决轨迹读出口的回归覆盖（D-116）：
 *                    两构型可测的失败契约（空 `n` / `cap < 0` / 有容量无缓冲 /
 *                    悬垂句柄 / 句柄类别不符 ⇒ 失败且**不改写 `*n`**）；XK 构型额外
 *                    测完整往返（`keepLog == 0` ⇒ `XN_OK` 且 `*n == 0` 且缓冲不被
 *                    写；`keepLog != 0` ⇒ 轨迹条数 == 记录条数、逐条 `elem` 相等、
 *                    判决值落在取值域内；`cap` 不足 ⇒ `XN_OVERFLOW` 且写需求数）。
 *      2026-10-20  rev1  初版（W31 测试组：L4 几何准备覆盖）
 *      2026-10-20  rev5  W98：**`XnUnreach` 盲区查实**（族级；**并入既有用例**，
 *                    未新增 `XN_TEST` 名）：
 *                    ① `Unit.GeomPrepHonestStub`（XK 构型分支）：不可达报告**恒为
 *                    空**（`nUnreach == 0`、借用视图为 `nullptr`、且
 *                    `XnGeomSet_AskUnreach` **不碰**调用方的记录缓冲 ⇒ 拷贝循环
 *                    确实没跑）⇒ 坐实 `XnUnreach` 的六个 double（`size` /
 *                    `reqREff` / `at.x` / `at.y` / `at.z` / `tolEff`）**全树无
 *                    活读点** ⇒ 按 D-94 的「不读不判」口径**不设守卫**。
 *                    ② `Unit.GeomPrepFailureContract`：`XnGeomSet_AskUnreach` 的
 *                    **失败契约**（`cap < 0` / 有容量无缓冲 ⇒ `XN_BAD_PARAM`；
 *                    句柄悬垂 ⇒ `XN_STALE_HANDLE`）⇒ **一律不写 `*n`**、**不碰
 *                    记录缓冲**（哨兵实测）。
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Core/Store.h"
#include "XN/Core/Thread.h"
#include "XN/Core/XRef.h"
#include "XN/GeomPrep/Defeature.h"
#include "XN/GeomPrep/GeomOps.h"
#include "XN/GeomPrep/GeomSet.h"
#include "XN/GeomPrep/Prep.h"
#include "XN/GeomPrep/Stock.h"
#include "XN/Setup/Setup.h"

#include <limits.h>
#include <string.h>

#include <limits>

#ifdef XN_HAVE_XK
#include "XK/Core/Handle.h"
#include "XK/Math/Tol.h"
#include "XK/Model/Model.h"
#include "XK/Session/Partition.h"
#include "XK/Session/Session.h"
#include "XK/Topo/Body.h"
#endif  // XN_HAVE_XK

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 测试夹具：上下文 + 分区（分区即锁域，实体创建要求调用线程已绑定分区）。
struct XnTestPartition
{
    XnContext*   ctx = nullptr;  ///< 引擎上下文
    XnPartition* part = nullptr; ///< 分区
    int32_t      id = 0;         ///< 分区号
};

/// 建立夹具：创建上下文与分区，并把分区绑定到当前线程。
bool SetupPartition(XnTestPartition* f)
{
    if (XnContext_Create(nullptr, &f->ctx) != XN_OK) {
        return false;
    }
    if (XnStore_CreatePartition(f->ctx, &f->part) != XN_OK) {
        return false;
    }
    if (XnThread_PartitionId(f->part, &f->id) != XN_OK) {
        return false;
    }
    return XnThread_Bind(f->part) == XN_OK;
}

/// 拆夹具：解绑线程、销毁分区与上下文。
void TeardownPartition(XnTestPartition* f)
{
    XnThread_Unbind();
    if (f->part != nullptr) {
        XnStore_DestroyPartition(f->part);
        f->part = nullptr;
    }
    if (f->ctx != nullptr) {
        XnContext_Destroy(f->ctx);
        f->ctx = nullptr;
    }
}

/// 位模式全等（`==` 会把 `0.0` 与 `-0.0` 判为相等，故用 `memcmp` 比位模式）。
///
/// @param[in] a 值甲。
/// @param[in] b 值乙。
/// @return true 表示两者的 64 位位模式**逐位相同**。
/// @note **两构型都可用**（rev4，W85）：非有限浮点守卫的回归断言要在**无 XK**
///       构型下也能核对"合法入参逐位不变"（D-93）⇒ 该助手移出 `XN_HAVE_XK`
///       条件块（原先只有 XK 构型用到它）。
bool BitwiseEqual(double a, double b)
{
    return memcmp(&a, &b, sizeof(double)) == 0;
}

/// 几何运算面（L4 运算面）**P2–P8** 的诚实降级核对（**两构型同结论**）。
///
/// @param[in] part     分区号。
/// @param[in] partBody 零件体句柄（真实引用或裸实体皆可——降级路径不看它）。
/// @param[in] geomSet  几何集句柄（**XK 构型**下须为**真实**几何集：否则
///                     句柄类错误会先于"能力缺席"被报出，两者是不同的失败）。
/// @note 本函数**只断言"能力缺席"的表达**：返回 `XN_NOT_IMPLEMENTED` 且**出参
///       逐字节未改写**（17 篇 §3.1 的两段式失败契约）⇒ 桩**不碰**出参。
/// @note **为什么 P2–P8 在两构型下同结论**：本波（0.3.0 批的 P0）只有 P1
///       包围盒是真实现，其余七个原语的**几何读口尚缺**⇒ 缺能力就是
///       `XN_NOT_IMPLEMENTED`，与"有没有链接几何内核"无关（链接了也缺）。
void CheckGeomOpsStubEntries(int32_t part, XnHandle partBody, XnHandle geomSet)
{
    /* ── P2 面度量（两段式：`buf` / `cap` / `n`）──────────────────────────── */
    {
        int32_t faces[1];
        faces[0] = 0;
        XnGeomOpsFaceMetric buf[4];
        memset(buf, 0x5A, sizeof(buf));
        XnGeomOpsFaceMetric bufBefore[4];
        memcpy(bufBefore, buf, sizeof(buf));
        int32_t n = 4242;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_AskFaceMetrics(part, geomSet, faces, 1, buf, 4, &n),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(n, 4242);
        XN_CHECK_TRUE(memcmp(buf, bufBefore, sizeof(buf)) == 0);
    }

    /* ── P3 截面轮廓（两段式）────────────────────────────────────────────── */
    {
        XnGeomOpsContourReq req;
        memset(&req, 0, sizeof(req));
        req.structSize = static_cast<int32_t>(sizeof(XnGeomOpsContourReq));
        req.mode = static_cast<int32_t>(XN_GEOPS_CMODE_PLANE);
        req.planeNormal.z = 1.0;
        XnGeomOpsContour buf[4];
        memset(buf, 0x5A, sizeof(buf));
        XnGeomOpsContour bufBefore[4];
        memcpy(bufBefore, buf, sizeof(buf));
        int32_t n = 4242;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_AskContours(part, partBody, &req, buf, 4, &n),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(n, 4242);
        XN_CHECK_TRUE(memcmp(buf, bufBefore, sizeof(buf)) == 0);
    }

    /* ── P4 轮廓偏置（两段式）────────────────────────────────────────────── */
    {
        XnGeomOpsFrame frame;
        memset(&frame, 0, sizeof(frame));
        frame.structSize = static_cast<int32_t>(sizeof(XnGeomOpsFrame));
        frame.normal.z = 1.0;
        XnGeomOpsContour src;
        memset(&src, 0, sizeof(src));
        src.structSize = static_cast<int32_t>(sizeof(XnGeomOpsContour));
        XnGeomOpsPoly out[4];
        memset(out, 0x5A, sizeof(out));
        XnGeomOpsPoly outBefore[4];
        memcpy(outBefore, out, sizeof(out));
        int32_t n = 4242;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_OffsetContour(&frame, &src, 1, 1.0, out, 4, &n),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(n, 4242);
        XN_CHECK_TRUE(memcmp(out, outBefore, sizeof(out)) == 0);
    }

    /* ── P5 轮廓布尔（两段式）────────────────────────────────────────────── */
    {
        XnGeomOpsFrame frame;
        memset(&frame, 0, sizeof(frame));
        frame.structSize = static_cast<int32_t>(sizeof(XnGeomOpsFrame));
        frame.normal.z = 1.0;
        XnGeomOpsPoly a;
        memset(&a, 0, sizeof(a));
        a.structSize = static_cast<int32_t>(sizeof(XnGeomOpsPoly));
        XnGeomOpsPoly b;
        memset(&b, 0, sizeof(b));
        b.structSize = static_cast<int32_t>(sizeof(XnGeomOpsPoly));
        XnGeomOpsPoly out[4];
        memset(out, 0x5A, sizeof(out));
        XnGeomOpsPoly outBefore[4];
        memcpy(outBefore, out, sizeof(out));
        int32_t n = 4242;                              // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_CombineContours(&frame, &a, &b,
                                                      XN_GEOPS_POP_UNION, out, 4, &n),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(n, 4242);
        XN_CHECK_TRUE(memcmp(out, outBefore, sizeof(out)) == 0);
    }

    /* ── P6 刀路切扫（单段式：`out`）─────────────────────────────────────── */
    {
        XnVec3 path[2];
        memset(path, 0, sizeof(path));
        path[1].x = 10.0;
        path[1].y = 20.0;
        path[1].z = 5.0;
        XnGeomOpsCut cut;
        memset(&cut, 0, sizeof(cut));
        cut.structSize = static_cast<int32_t>(sizeof(XnGeomOpsCut));
        cut.removedVol = 12345.0;                      // 哨兵
        cut.remainVol = 54321.0;                       // 哨兵
        cut.tolEff = 0.125;                            // 哨兵
        XnGeomOpsCut cutBefore;
        memcpy(&cutBefore, &cut, sizeof(cut));
        XN_CHECK_STATUS_EQ(XnGeomOps_CutByToolpath(part, partBody, path, 2, 3.0, &cut),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_TRUE(memcmp(&cut, &cutBefore, sizeof(cut)) == 0);
    }

    /* ── P7 点内外分类（单段式：`out`）──────────────────────────────────── */
    {
        XnVec3 p;
        memset(&p, 0, sizeof(p));
        p.x = 1.0;
        p.y = 2.0;
        p.z = 3.0;
        XnGeomOpsClass cls = XN_GEOPS_CLASS_ON;         // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_ClassifyPoint(part, partBody, p, 0.01, &cls),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(static_cast<int32_t>(cls),
                    static_cast<int32_t>(XN_GEOPS_CLASS_ON));
    }

    /* ── P8 最近点查询（单段式：`out`）───────────────────────────────────── */
    {
        XnVec3 p;
        memset(&p, 0, sizeof(p));
        p.x = 1.0;
        XnGeomOpsNear near;
        memset(&near, 0, sizeof(near));
        near.structSize = static_cast<int32_t>(sizeof(XnGeomOpsNear));
        near.valid = 1;                                // 哨兵
        near.dist = 777.0;                             // 哨兵
        XnGeomOpsNear nearBefore;
        memcpy(&nearBefore, &near, sizeof(near));
        XN_CHECK_STATUS_EQ(XnGeomOps_AskNearest(part, partBody, p, 0.01, &near),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_TRUE(memcmp(&near, &nearBefore, sizeof(near)) == 0);
    }
}
/// 造一个**活着**的外部几何体引用（`XN_STORE_BODY` 类槽位）。
///
/// @note 本工程未接入 XK，故实体表里没有真正的 B-Rep；但"句柄在位 / 悬垂 / 跨区"
///       这三道判据是**纯值**的，用一个 BODY 类槽位即可真实地钉住它们。
XnHandle MakeBody(XnPartition* part)
{
    XnHandle h = XN_HANDLE_NULL;
    if (XnStore_Create(part, XN_STORE_BODY, 64, &h) != XN_OK) {
        return XN_HANDLE_NULL;
    }
    return h;
}

/// 造一份合法的毛坯定义（盒）。
XnStock MakeBlock(double x, double y, double z)
{
    XnStock def;
    memset(&def, 0, sizeof(def));
    def.type = XN_STOCK_BLOCK;
    def.size.x = x;
    def.size.y = y;
    def.size.z = z;
    return def;
}

/// 构造一份合法的几何准备选项。
XnPrepOpts MakePrepOpts()
{
    XnPrepOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnPrepOpts));
    return opts;
}

/// 构造一份合法的去特征判定选项（R_eff = 3mm）。
XnDefeatOpts MakeDefeatOpts()
{
    XnDefeatOpts opts;
    memset(&opts, 0, sizeof(opts));
    opts.structSize = static_cast<int32_t>(sizeof(XnDefeatOpts));
    opts.toolREff = 3.0;
    return opts;
}

/// 构造一份合法的棒料夹持参数（卡盘三爪）。
XnBarClamp MakeBarClamp()
{
    XnBarClamp clamp;
    memset(&clamp, 0, sizeof(clamp));
    clamp.structSize = static_cast<int32_t>(sizeof(XnBarClamp));
    clamp.mode = XN_CLAMP_CHUCK;
    clamp.chuckDia = 100.0;
    clamp.chuckLen = 30.0;
    clamp.jawWidth = 10.0;
    clamp.tChuck = 0.5;
    clamp.overhang[0] = 5.0;
    clamp.overhang[1] = 5.0;
    clamp.eccentricity = 0.1;
    return clamp;
}

} // namespace

// ── L4-① 纯值判据：毛坯定义的几何自洽性校验（不依赖 XK，已完整实现）─────────
XN_TEST(Unit, GeomPrepStockValidate)
{
    XnPrepFault fault = XN_PREPFAULT_OTHER;

    /* ── 空指针：无原因可写 ⇒ 出参不动 ──────────────────────────────── */
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(nullptr, &fault), XN_BAD_PARAM);
    XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);

    /* ── XN_STOCK_NONE 恒通过（钣金 / 增材 / 线切割没有包围盒可校验）── */
    XnStock none = MakeBlock(0.0, 0.0, 0.0);
    none.type = XN_STOCK_NONE;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&none, &fault));
    XN_CHECK_EQ(fault, XN_PREPFAULT_OK);

    /* ── 盒毛坯：尺寸各分量必须为正 ────────────────────────────────── */
    XnStock block = MakeBlock(10.0, 20.0, 30.0);
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&block, &fault));
    XN_CHECK_EQ(fault, XN_PREPFAULT_OK);

    /* 零长 ⇒ 装不下零件。 */
    XnStock zeroX = MakeBlock(0.0, 20.0, 30.0);
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&zeroX, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_STOCK_SMALL);

    /* 负尺寸 ⇒ 同判。 */
    XnStock negY = MakeBlock(10.0, -20.0, 30.0);
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&negY, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_STOCK_SMALL);

    /* **NaN 必须被拦下**：判据写成 `!(x > 0)`（对 NaN 成立）而非 `x <= 0`
     * （对 NaN 为假 ⇒ 漏放）。漏放 NaN 会让荒谬尺寸一路流进策略层。 */
    XnStock nanZ = MakeBlock(10.0, 20.0, 30.0);
    nanZ.size.z = std::numeric_limits<double>::quiet_NaN();
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&nanZ, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_STOCK_SMALL);

    /* ── **+Inf 必须被拦下**（D-94 第三类浮点入参，rev4）────────────────────
     * 既有判据 `!(x > 0.0)` 对 **`+Inf` 不命中**（`Inf > 0.0` 为真 ⇒ 取反为假）
     * ⇒ **改前无限大的毛坯通过校验**（实测：改前 `XN_OK` + `*fault` 被写成
     * `XN_PREPFAULT_OK` ⇒ 无限毛坯入库 ⇒ 后续建体得到无界包围盒 ⇒ 加工区域
     * 无界 ⇒ **过切**，D-98）。
     * 本批在既有守卫**之后**另立有限性判据（D-102 ①：既有判据与错误码**一字
     * 不动**）⇒ 非有限 ⇒ `XN_BAD_PARAM`；**失败时 `*fault` 出参哨兵未改写**
     * （与空指针路径同处置：无原因可写 ⇒ 不动出参）。 */
    XnStock infX = MakeBlock(std::numeric_limits<double>::infinity(), 20.0, 30.0);
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&infX, &fault), XN_BAD_PARAM);
    XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);     // 出参哨兵未被改写

    /* `-Inf` 由**既有**判据拦下（`!(x > 0.0)` 对 `-Inf` 成立）⇒ 仍报
     * `XN_PREP_FAULT` + `XN_PREPFAULT_STOCK_SMALL`（判据与错误码未动）。 */
    XnStock negInfZ = MakeBlock(10.0, 20.0,
                                -std::numeric_limits<double>::infinity());
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&negInfZ, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_STOCK_SMALL);

    /* 棒料毛坯的非有限尺寸同样被拦（`size.x` 是棒料直径）。 */
    XnStock infCyl = MakeBlock(std::numeric_limits<double>::infinity(), 50.0, 100.0);
    infCyl.type = XN_STOCK_CYLINDER;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&infCyl, &fault), XN_BAD_PARAM);
    XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);     // 出参哨兵未被改写

    /* ── 棒料毛坯：直径 × 直径 × 高 ─────────────────────────────────── */
    XnStock cyl = MakeBlock(50.0, 50.0, 100.0);
    cyl.type = XN_STOCK_CYLINDER;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&cyl, &fault));
    XN_CHECK_EQ(fault, XN_PREPFAULT_OK);

    XnStock badCyl = MakeBlock(0.0, 50.0, 100.0);
    badCyl.type = XN_STOCK_CYLINDER;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&badCyl, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_STOCK_SMALL);

    /* ── 实体 / 网格毛坯：尺寸由句柄指向的几何决定，本层只校验句柄在位 ── */
    XnStock solid = MakeBlock(0.0, 0.0, 0.0);
    solid.type = XN_STOCK_SOLID;
    solid.solid = XN_HANDLE_NULL;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&solid, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_NO_BODY);

    /* ── 未登记的毛坯类型：不猜、不裁剪，判为"其它" ─────────────────── */
    /* 枚举的取值域只有 0..4，"未登记类型"落在域外 ⇒ 只能按位构造
     * （用 `static_cast` 写域外值是未定义行为，编译器也会就此告警）。 */
    XnStock alien = MakeBlock(10.0, 20.0, 30.0);
    int32_t rawType = 99;
    memcpy(&alien.type, &rawType, sizeof(rawType));
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS_EQ(XnStock_Validate(&alien, &fault), XN_PREP_FAULT);
    XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);

    /* ── 纯函数性：同一份定义两次校验，结论逐位相同（确定性 P6）──────── */
    XnPrepFault fault2 = XN_PREPFAULT_OK;
    const XnStatus st1 = XnStock_Validate(&negY, &fault);
    const XnStatus st2 = XnStock_Validate(&negY, &fault2);
    XN_CHECK_EQ(st1, st2);
    XN_CHECK_EQ(fault, fault2);

    /* ── **合法入参逐位不变**（D-93：精确可表示量 ⇒ **位模式硬判据**，0 容差）
     * 本批新增的有限性守卫**只拦非有限值** ⇒ 合法毛坯的尺寸与坐标系分量
     * 必须**逐位不变**（`memcmp` 比 64 位位模式 ⇒ `0.0` 与 `-0.0` 也分得开）。
     * 同时核对：校验入口**不改写入参**（`const XnStock*`）。 */
    {
        XnStock legal = MakeBlock(10.0, 20.0, 30.0);
        legal.frame.origin.x = 1.5;
        legal.frame.origin.y = -2.25;
        legal.frame.origin.z = 0.0;
        legal.frame.x.x = 1.0;
        legal.frame.y.y = 1.0;
        legal.frame.z.z = 1.0;
        const double sx = legal.size.x;
        const double sy = legal.size.y;
        const double sz = legal.size.z;
        const double ox = legal.frame.origin.x;
        const double oy = legal.frame.origin.y;
        XnPrepFault f1 = XN_PREPFAULT_OTHER;
        XnPrepFault f2 = XN_PREPFAULT_OTHER;
        XN_CHECK_STATUS(XnStock_Validate(&legal, &f1));
        XN_CHECK_STATUS(XnStock_Validate(&legal, &f2));
        XN_CHECK_EQ(f1, XN_PREPFAULT_OK);
        XN_CHECK_EQ(f1, f2);
        XN_CHECK_TRUE(BitwiseEqual(legal.size.x, sx));
        XN_CHECK_TRUE(BitwiseEqual(legal.size.y, sy));
        XN_CHECK_TRUE(BitwiseEqual(legal.size.z, sz));
        XN_CHECK_TRUE(BitwiseEqual(legal.frame.origin.x, ox));
        XN_CHECK_TRUE(BitwiseEqual(legal.frame.origin.y, oy));
    }

    /* ── 句柄在位的实体毛坯：几何缺席时**仍应通过**（句柄校验是纯值判据）── */
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));
    const XnHandle body = MakeBody(fx.part);
    XN_REQUIRE_TRUE(body != XN_HANDLE_NULL);
    XnStock mesh = MakeBlock(0.0, 0.0, 0.0);
    mesh.type = XN_STOCK_MESH;
    mesh.solid = body;
    fault = XN_PREPFAULT_OTHER;
    XN_CHECK_STATUS(XnStock_Validate(&mesh, &fault));
    XN_CHECK_EQ(fault, XN_PREPFAULT_OK);
    TeardownPartition(&fx);
}

// ── L4-② 几何依赖入口：按构型分流断言（诚实桩 / 真几何）────────────────────
//
// **构型 A（未接几何内核，`XN_HAVE_XK` 未定义）**：凡必须依赖真实几何的入口
//   返回 `XN_NOT_IMPLEMENTED` 且**不改写调用方出参**——绝不用假坐标 / 随机数
//   糊过去（AGENTS.md §3.4）。若哪天这些入口在无 XK 构型下"成功"了，本用例
//   反而判红：那说明有人在没有几何的情况下臆造了几何。
//
// **构型 B（已接 XK，XK 接入阶段 2）**：这些入口**已真实实现**，故本用例改为
//   断言**真几何**（判据是**加强**不是放松）：
//     ① 各入口返回 `XN_OK`（**不是** `XN_NOT_IMPLEMENTED`）；
//     ② 几何集合 `nFace > 0`、`nDomain >= 1`（真实面数与连通域）；
//     ③ 几何集的 `body` 句柄**能解回同一个 XK 体**（外部引用桥往返自洽）；
//     ④ 毛坯体 / 夹持段句柄**能解回 XK 体**，且毛坯体的包围盒与
//        `XkModel_MakeBox` 的标称尺寸**逐位相同**；
//     ⑤ 零件包围盒（`XkBody_BBox`）与快检内部使用的包围盒**逐位相同**
//        （经 `bbMargin` 的精确值反证）；
//     ⑥ **确定性**：同一输入连续两次调用，产出**逐位相同**；
//     ⑦ 非引用句柄（垃圾进）仍报 `XN_BAD_PARAM` 且**不改写调用方出参**（D-72）。
//
// **为什么引用路径在本用例内覆盖**（旧版把"引用路径的正确性"推给离屏探针）：
//   阶段 2 起这些入口**在引用路径上就要产出真几何**，"垃圾进"与"真几何"是两条
//   **必须分别断言**的路径——只断言前者等于没测新行为。
XN_TEST(Unit, GeomPrepHonestStub)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));
    const XnHandle body = MakeBody(fx.part);
    XN_REQUIRE_TRUE(body != XN_HANDLE_NULL);

    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));
    XN_REQUIRE_TRUE(arena != nullptr);

    const XnPrepOpts prepOpts = MakePrepOpts();
    const XnDefeatOpts defeatOpts = MakeDefeatOpts();
    const XnStock stock = MakeBlock(100.0, 100.0, 50.0);
    const XnBarClamp clamp = MakeBarClamp();

#ifdef XN_HAVE_XK
    /* ══ 构型 B：真几何 ════════════════════════════════════════════════════ */
    //
    // 造一个**真实的 XK 零件体**（盒 20×30×40），经外部引用桥登记为 XN 引用。
    XkSession session = 0u;
    XN_REQUIRE_TRUE(XkSession_Start(0, &session) == XK_OK);
    XkPartition xkPart = 0u;
    XN_REQUIRE_TRUE(XkPartition_Create(session, &xkPart) == XK_OK);
    XkAxis3 frame;
    memset(&frame, 0, sizeof(frame));
    frame.x.x = 1.0;
    frame.y.y = 1.0;
    frame.z.z = 1.0;
    XkBody xkBody = 0u;
    XN_REQUIRE_TRUE(XkModel_MakeBox(&frame, 20.0, 30.0, 40.0, &xkBody) == XK_OK);

    XnXRef ref;
    memset(&ref, 0, sizeof(ref));
    ref.structSize = static_cast<int32_t>(sizeof(XnXRef));
    ref.kind = XN_XREF_BODY;
    ref.xkHandle = static_cast<uint64_t>(xkBody);
    ref.xkSession = static_cast<uint32_t>(session);
    ref.xkPartition = static_cast<uint32_t>(xkPart);
    XnHandle partRef = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnBody_Attach(fx.part, &ref, &partRef));
    XN_REQUIRE_TRUE(partRef != XN_HANDLE_NULL);

    /* ── ① 生效容差：与 `XkTol_Effective` **逐位相同**（十六进制位模式）── */
    {
        XkTol xkTol = XkTol_Default();
        const double want = XkTol_Effective(&xkTol);
        XnPrepTol tol;
        memset(&tol, 0, sizeof(tol));
        tol.structSize = static_cast<int32_t>(sizeof(XnPrepTol));
        XN_CHECK_STATUS(XnPrep_AskTol(fx.id, partRef, &prepOpts, &tol));
        XN_CHECK_TRUE(BitwiseEqual(tol.tolEff, want));
    }

    /* ── ② 几何集合创建：**真几何**（面数 > 0、连通域 >= 1、体可解回）── */
    XnHandle geomSet = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnGeomSet_Create(fx.id, partRef, XN_HANDLE_NULL, arena, &geomSet));
    XN_REQUIRE_TRUE(geomSet != XN_HANDLE_NULL);
    {
        XnGeomSet view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
        XN_CHECK_STATUS(XnGeomSet_Ask(geomSet, &view));
        XN_CHECK_TRUE(view.nFace > 0);
        XN_CHECK_TRUE(view.nDomain >= 1);
        /* 盒体的四个侧面 + 顶底 ⇒ 侧壁面数 = 4，底/顶各 1 */
        XN_CHECK_EQ(view.nWall, 4);
        XN_CHECK_EQ(view.nBase, 1);
        XN_CHECK_EQ(view.nTop, 1);
        /* 几何集的 body 句柄**能解回同一个 XK 体**（桥的往返自洽） */
        XnXRef back;
        memset(&back, 0, sizeof(back));
        back.structSize = static_cast<int32_t>(sizeof(XnXRef));
        XN_CHECK_STATUS(XnBody_Resolve(fx.part, view.body, &back));
        XN_CHECK_EQ(back.xkHandle, static_cast<uint64_t>(xkBody));

        /* ── 不可达报告**恒为空**（W98 查实 ⇒ `XnUnreach` 的浮点字段无活读点）──
         * `XnUnreach` 的六个 double（`size` / `reqREff` / `at.x` / `at.y` /
         * `at.z` / `tolEff`）经 `XnStockReachQuery.unreach` 的**指针**间接到达
         * ⇒ 门禁的清单枚举不到 ⇒ 族级登记（B 类盲区）。本层的读点只有两处
         * **整体拷贝**（`sBuildViews` 与 `XnGeomSet_AskUnreach`），而**创建路径
         * 恒以空报告建集**（缺口 ④：冻结的创建入口收不到已算好的报告）⇒
         * 两处拷贝循环**永不执行** ⇒ 全树**无活读点** ⇒ 按 D-94 的「不读不判」
         * 口径**不设守卫**（不为"让盲区消失"而加无谓的跨域校验）。
         * 本段把该事实**钉成可执行判据**：报告长度为 0、借用视图为空、且
         * `AskUnreach` **不碰调用方的记录缓冲**（拷贝循环确实没跑）。 */
        XN_CHECK_EQ(view.nUnreach, 0);
        XN_CHECK_TRUE(view.unreach == nullptr);
        {
            XnUnreach urecs[4];
            memset(urecs, 0x5A, sizeof(urecs));
            XnUnreach urecsBefore[4];
            memcpy(urecsBefore, urecs, sizeof(urecs));
            int32_t un = 4242;
            XN_CHECK_STATUS(XnGeomSet_AskUnreach(geomSet, urecs, 4, &un));
            XN_CHECK_EQ(un, 0);
            /* 记录缓冲**逐字节未改写** ⇒ 拷贝循环确实没有执行（无活读点）。 */
            XN_CHECK_TRUE(memcmp(urecs, urecsBefore, sizeof(urecs)) == 0);
        }
    }

    /* ── ③ 毛坯干涉快检：XN_OK，且**包围盒与 XkBody_BBox 逐位相同** ────── */
    {
        XkBBox box;
        memset(&box, 0, sizeof(box));
        XN_REQUIRE_TRUE(XkBody_BBox(xkBody, &box) == XK_OK);
        XN_CHECK_TRUE(box.valid != 0);
        /* 快检内部的零件包围盒 = XkBody_BBox ⇒ bbMargin 的精确值可由它反证：
         * 零件 (0,0,0)-(20,30,40) 落在毛坯 (0,0,0)-(100,100,50) 内，
         * 逐轴间隙 = min(0-0, 100-20) = 0（最小间隙取各轴的最小者）。 */
        XnPrepStockCheck check;
        memset(&check, 0, sizeof(check));
        check.structSize = static_cast<int32_t>(sizeof(XnPrepStockCheck));
        XN_CHECK_STATUS(XnPrep_CheckStock(fx.id, partRef, &stock, &prepOpts, &check));
        XN_CHECK_EQ(check.bbContain, 1);
        XN_CHECK_TRUE(BitwiseEqual(check.bbMargin, 0.0));
        XN_CHECK_TRUE(check.volRatio > 0.0);
        XN_CHECK_TRUE(check.volRatio < 1.0);
        XN_CHECK_TRUE(check.tolEff > 0.0);
    }

    /* ── ③-b 余量分配：权重的非有限拒绝（rev4，D-94 第三类浮点入参）───────
     * `faceWeight` 的 `+Inf` 改前会让归一分母 `Σw_i = Inf` ⇒
     * `faceAllow = Δ · w / Σw_i = NaN` ⇒ **静默的错误几何**（实测改前：
     * `XN_OK` + `faceAllow = -nan` + `thetaMin = -nan`）⇒ 本批逐字段
     * `isfinite` ⇒ `XN_BAD_PARAM`，且 **`*n` 未被改写**（失败契约）。 */
    {
        double weight[1];
        weight[0] = std::numeric_limits<double>::infinity();
        XnAllowOpts allow;
        memset(&allow, 0, sizeof(allow));
        allow.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
        allow.toolREff = 3.0;
        allow.stock = partRef;
        allow.nFaceWeight = 1;
        allow.faceWeight = weight;
        XnFaceAllow buf[8];
        memset(buf, 0, sizeof(buf));
        int32_t n = 4242;                            // 哨兵
        XN_CHECK_STATUS_EQ(XnStock_AskAllowance(fx.id, geomSet, &allow, buf, 8, &n),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(n, 4242);
    }
    /* ── ③-c **合法入参逐位不变**（D-93：位模式硬判据，0 容差）：同一份合法
     * 选项跑两次余量分配 ⇒ 逐面的 `faceAllow` / `thetaMin` **逐位相同**
     * （本批新增的有限性守卫不改变任何合法路径的数值）。 */
    {
        XnAllowOpts allow;
        memset(&allow, 0, sizeof(allow));
        allow.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
        allow.toolREff = 3.0;
        allow.stock = partRef;
        XnFaceAllow buf1[8];
        XnFaceAllow buf2[8];
        memset(buf1, 0, sizeof(buf1));
        memset(buf2, 0, sizeof(buf2));
        int32_t n1 = 0;
        int32_t n2 = 0;
        XN_CHECK_STATUS(XnStock_AskAllowance(fx.id, geomSet, &allow, buf1, 8, &n1));
        XN_CHECK_STATUS(XnStock_AskAllowance(fx.id, geomSet, &allow, buf2, 8, &n2));
        XN_CHECK_EQ(n1, n2);
        XN_REQUIRE_TRUE(n1 > 0);
        for (int32_t i = 0; i < n1 && i < 8; ++i) {
            XN_CHECK_TRUE(BitwiseEqual(buf1[i].faceAllow, buf2[i].faceAllow));
            XN_CHECK_TRUE(BitwiseEqual(buf1[i].thetaMin, buf2[i].thetaMin));
            XN_CHECK_TRUE(BitwiseEqual(buf1[i].total, buf2[i].total));
        }
    }

    /* ── ④ 几何准备流水线：XN_OK，几何集可问、面数可读 ─────────────────── */
    {
        XnPrepReport rep;
        memset(&rep, 0, sizeof(rep));
        rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
        XN_CHECK_STATUS(XnGeomPrep_Build(fx.id, partRef, &stock, &prepOpts, &rep));
        XN_CHECK_TRUE(rep.geomSet != XN_HANDLE_NULL);
        XN_CHECK_TRUE(rep.faceIn > 0);
        XN_CHECK_TRUE(rep.faceOut <= rep.faceIn);
        XN_CHECK_TRUE(rep.tolEff > 0.0);
        XN_CHECK_TRUE(rep.tCam >= rep.tolEff);
        /* **确定性**：同一输入再跑一次 ⇒ 逐阶段状态与面数**逐位相同** */
        XnPrepReport rep2;
        memset(&rep2, 0, sizeof(rep2));
        rep2.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
        XN_CHECK_STATUS(XnGeomPrep_Build(fx.id, partRef, &stock, &prepOpts, &rep2));
        XN_CHECK_EQ(rep2.faceIn, rep.faceIn);
        XN_CHECK_EQ(rep2.faceOut, rep.faceOut);
        XN_CHECK_EQ(rep2.stageCount, rep.stageCount);
        XN_CHECK_TRUE(BitwiseEqual(rep2.tolEff, rep.tolEff));
        XN_CHECK_TRUE(BitwiseEqual(rep2.tCam, rep.tCam));
        for (int32_t i = 0; i < rep.stageCount && i < 8; ++i) {
            XN_CHECK_EQ(static_cast<int32_t>(rep2.stage[i].stage),
                        static_cast<int32_t>(rep.stage[i].stage));
            XN_CHECK_EQ(static_cast<int32_t>(rep2.stage[i].status),
                        static_cast<int32_t>(rep.stage[i].status));
            XN_CHECK_EQ(rep2.stage[i].nElem, rep.stage[i].nElem);
        }
    }

    /* ── ⑤ 去特征判定：XN_OK，判定实体建成且面数可读 ───────────────────── */
    {
        XnHandle defeat = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &defeatOpts, &defeat, nullptr));
        XN_REQUIRE_TRUE(defeat != XN_HANDLE_NULL);
        /* **成功 ⇒ 失败分类 = `XN_PREPFAULT_OK`**（0.2.0 清单第 9 项）：成功路径
         * 也写分类（"没失败"是一条有用的信息）⇒ 调用方**不必**先判状态码才知道
         * 有没有失败分类。 */
        XnHandle defeat2 = XN_HANDLE_NULL;
        XnPrepFault okFault = XN_PREPFAULT_OTHER;         // 哨兵（会被改写）
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &defeatOpts, &defeat2, &okFault));
        XN_CHECK_EQ(okFault, XN_PREPFAULT_OK);
        XnDefeatReport dr;
        memset(&dr, 0, sizeof(dr));
        dr.structSize = static_cast<int32_t>(sizeof(XnDefeatReport));
        XN_CHECK_STATUS(XnDefeat_Ask(defeat, &dr));
        XN_CHECK_TRUE(dr.nFace > 0);
        XN_CHECK_TRUE(dr.tolEff > 0.0);
    }

    /* ── ⑤-b 判决轨迹读出口（`keepLog`）：关闭 ⇒ "没有轨迹"**不是错误**；
     *       开启 ⇒ 轨迹与记录**同序一一对应**（`logs[i].elem == recs[i].elem`）
     *
     * **为什么用一把"大刀"造出特征**：判据只在特征**违规**时才产生记录 ⇒
     * 默认 3mm 刀的 20×30×40 盒**零记录**（轨迹也就零条，测不出对应关系）。
     * 取 `R_eff = 20mm`（盒的 20×30 面的横向尺度 30mm < 2·R_eff = 40mm ⇒ 窄槽
     * 违规）⇒ 记录与判决值同时出现，轨迹读出口才有可核对的实物。
     * **实测（本构型）**：2 条窄槽记录（elem 0/1，size 30），判决均为"不可达"。
     * （薄壁/台阶的**平面成对判据**在本构型下未触发——实测 0 条：其平行判据是
     *  `fabs(n·m) >= cos(angTol)`，`angTol` 取 XK 角度容差（兜底 1e-6 rad ⇒
     *  cos ≈ 1 − 5e-13，近乎"严格反平行"）——属既有实现事实，本用例不断言它。）
     */
    {
        XnDefeatOpts logOpts = MakeDefeatOpts();
        logOpts.toolREff = 20.0;
        logOpts.keepLog = 0;

        XnStoreUsage u0;
        memset(&u0, 0, sizeof(u0));
        u0.structSize = static_cast<int32_t>(sizeof(XnStoreUsage));
        XN_CHECK_STATUS(XnContext_Stats(fx.ctx, &u0));

        /* 关闭：日志区**根本不存在** ⇒ XN_OK 且 `*n == 0`，缓冲一个字节都不写 */
        XnHandle defeatOff = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &logOpts, &defeatOff, nullptr));
        XN_REQUIRE_TRUE(defeatOff != XN_HANDLE_NULL);

        XnStoreUsage u1;
        memset(&u1, 0, sizeof(u1));
        u1.structSize = static_cast<int32_t>(sizeof(XnStoreUsage));
        XN_CHECK_STATUS(XnContext_Stats(fx.ctx, &u1));
        const int64_t bytesOff = u1.bytes - u0.bytes;

        XnDefeatLogEntry logs[64];
        memset(logs, 0x5A, sizeof(logs));
        int32_t n = 4242;                            // 哨兵
        XN_CHECK_STATUS(XnDefeat_AskLogs(defeatOff, logs, 64, &n));
        XN_CHECK_EQ(n, 0);
        XN_CHECK_EQ(logs[0].elem, 0x5A5A5A5A);

        /* 开启：轨迹条数 == 记录条数；逐条 `elem` 相等；判决值落在取值域内 */
        logOpts.keepLog = 1;
        XnHandle defeatOn = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &logOpts, &defeatOn, nullptr));
        XN_REQUIRE_TRUE(defeatOn != XN_HANDLE_NULL);

        XnStoreUsage u2;
        memset(&u2, 0, sizeof(u2));
        u2.structSize = static_cast<int32_t>(sizeof(XnStoreUsage));
        XN_CHECK_STATUS(XnContext_Stats(fx.ctx, &u2));
        const int64_t bytesOn = u2.bytes - u1.bytes;

        XnDefeatRec recs[64];
        memset(recs, 0, sizeof(recs));
        int32_t nRec = 0;
        XN_CHECK_STATUS(XnDefeat_AskRecs(defeatOn, recs, 64, &nRec));
        XN_REQUIRE_TRUE(nRec > 0);                   // 零记录 ⇒ 轨迹对应关系无从核对
        XN_REQUIRE_TRUE(nRec <= 64);

        memset(logs, 0, sizeof(logs));
        n = 4242;                                    // 哨兵
        XN_CHECK_STATUS(XnDefeat_AskLogs(defeatOn, logs, 64, &n));
        XN_CHECK_EQ(n, nRec);

        int32_t mismatch = 0;
        int32_t badVerdict = 0;
        int32_t nReach = 0;
        int32_t nUnreach = 0;
        int32_t nUnlayer = 0;
        for (int32_t i = 0; i < nRec; ++i) {
            if (logs[i].elem != recs[i].elem) {
                ++mismatch;                         // 同序一一对应被破坏
            }
            const int32_t v = static_cast<int32_t>(logs[i].verdict);
            if (v == XN_DEFEAT_VERDICT_REACHABLE) {
                ++nReach;
            } else if (v == XN_DEFEAT_VERDICT_UNREACHABLE) {
                ++nUnreach;
            } else if (v == XN_DEFEAT_VERDICT_UNLAYERABLE) {
                ++nUnlayer;
            } else {
                ++badVerdict;                        // 判决值跑出取值域
            }
            /* 轨迹与记录同源：类别 / 量化值 / 所需刀半径 / 容差逐条相同 */
            XN_CHECK_EQ(static_cast<int32_t>(logs[i].kind),
                        static_cast<int32_t>(recs[i].kind));
            XN_CHECK_NEAR(logs[i].size, recs[i].size, 0.0, "同源：量化值逐位相同");
            XN_CHECK_NEAR(logs[i].reqREff, recs[i].reqREff, 0.0, "同源：所需刀半径逐位相同");
            XN_CHECK_NEAR(logs[i].tolEff, recs[i].tolEff, 0.0, "同源：有效容差逐位相同");
            XN_NOTE("记录 %d：elem=%d kind=%d size=%.6f reqREff=%.6f verdict=%d",
                    i, recs[i].elem, static_cast<int32_t>(recs[i].kind), recs[i].size,
                    recs[i].reqREff, v);
        }
        XN_CHECK_EQ(mismatch, 0);
        XN_CHECK_EQ(badVerdict, 0);

        /* `cap` 不足 ⇒ XN_OVERFLOW，且 `*n` 写入**需求数**（不是已写入数） */
        n = 4242;
        XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(defeatOn, logs, 0, &n), XN_OVERFLOW);
        XN_CHECK_EQ(n, nRec);

        /* 载荷占用实测（分区 Arena 的已分配字节）：`keepLog` 关闭 vs 开启。
         * **差值就是日志区大小**（2048 条 × 40 B = 81920 B）⇒ 公共类型与 rev2 的
         * 私有结构逐字节同形（`sizeof` 仍 40）⇒ 占用口径未被类型归一改动。 */
        XN_CHECK_TRUE(bytesOff > 0);
        XN_CHECK_EQ(bytesOn - bytesOff, 2048 * 40);

        XN_NOTE("判决轨迹实测：记录 %d 条 / 轨迹 %d 条 / elem 不等 %d 条 / 判决越界 %d 条"
                " / 判决分布 可达 %d・不可达 %d・不可分层 %d",
                nRec, nRec, mismatch, badVerdict, nReach, nUnreach, nUnlayer);
        XN_NOTE("载荷占用实测（`XnContext_Stats().bytes` 增量）：keepLog=0 ⇒ %lld B；"
                "keepLog=1 ⇒ %lld B；差值 %lld B（= 2048 × 40）",
                static_cast<long long>(bytesOff), static_cast<long long>(bytesOn),
                static_cast<long long>(bytesOn - bytesOff));
    }

    /* ── ⑤-c 缺陷 ①（D-121 ④）：记录含"可加工"者 ⇒ `nRec` 兑现冻结头 ──────
     *
     * **为什么用默认 3mm 刀**：一把装得下的刀（3mm 刀加工 20×30×40 的盒子绰绰
     * 有余）判下来的**每一个特征都是"可加工"** ⇒ 报告里应当有"判了什么、判成
     * 可达"这一整套记录，供报表/UI 展示**完整判定过程**。改前只记违规特征
     * ⇒ 改前这个输入的 `nRec` = **0**（连一条"可加工"的记录都没有）⇒ 冻结头
     * 承诺的"记录含判定为'可加工'的特征"**未兑现**，`XN_DEFEAT_VERDICT_REACHABLE`
     * 也**取不到**（改前实测判决分布：可达 **0**）。
     *
     * **本用例是新行为的判别点**：把实现改回"只记违规特征" ⇒ 下面
     * `rr.nRec > 0` 与 `reach == rn` 两条**同时判红**。
     */
    {
        XnDefeatOpts reachOpts = MakeDefeatOpts();      // R_eff = 3mm
        reachOpts.keepLog = 1;
        XnHandle defeatReach = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &reachOpts, &defeatReach, nullptr));
        XN_REQUIRE_TRUE(defeatReach != XN_HANDLE_NULL);

        XnDefeatReport rr;
        memset(&rr, 0, sizeof(rr));
        rr.structSize = static_cast<int32_t>(sizeof(XnDefeatReport));
        XN_CHECK_STATUS(XnDefeat_Ask(defeatReach, &rr));
        XN_CHECK_TRUE(rr.nRec > 0);                      // 改前 = 0
        XN_CHECK_TRUE(rr.nRec >= rr.nUnreach);            // 记录总数 ≥ 不可达数
        XN_CHECK_EQ(rr.nUnreach, 0);                      // 3mm 刀：这把盒子没有不可达特征
        XN_CHECK_EQ(rr.nUnlayerable, 0);
        XN_CHECK_EQ(rr.nRec, rr.nFace);                   // 6 个面全部被判定 ⇒ 6 条记录

        XnDefeatRec rrecs[64];
        memset(rrecs, 0, sizeof(rrecs));
        int32_t rn = 0;
        XN_CHECK_STATUS(XnDefeat_AskRecs(defeatReach, rrecs, 64, &rn));
        XN_CHECK_EQ(rn, rr.nRec);

        XnDefeatLogEntry rlogs[64];
        memset(rlogs, 0, sizeof(rlogs));
        int32_t ln = 4242;                                // 哨兵
        XN_CHECK_STATUS(XnDefeat_AskLogs(defeatReach, rlogs, 64, &ln));
        XN_CHECK_EQ(ln, rr.nRec);                         // 轨迹与记录同数
        int32_t reach = 0;
        int32_t reachMismatch = 0;
        for (int32_t i = 0; i < rn; ++i) {
            if (static_cast<int32_t>(rlogs[i].verdict) == XN_DEFEAT_VERDICT_REACHABLE) {
                ++reach;
            }
            if (rlogs[i].elem != rrecs[i].elem) {
                ++reachMismatch;                          // 同序一一对应被破坏
            }
        }
        XN_CHECK_EQ(reachMismatch, 0);
        XN_CHECK_EQ(reach, rn);                           // **可达判决可达**（改前 = 0）
        XN_NOTE("缺陷①实测（3mm 刀 / 盒 20×30×40）：记录 %d 条 / 不可达 %d / 不可分层 %d"
                " / 可达判决 %d 条（改前：记录 0 条 / 可达判决 0 条）",
                rr.nRec, rr.nUnreach, rr.nUnlayerable, reach);
    }

    /* ── ⑤-d 缺陷 ②（D-121 ⑤）：薄壁 / 台阶的"平面成对"判据（根因修复）────
     *
     * **根因（实测）**：改前把两平面的间隙量成"两个平面各自的沿法向位置之差"，
     * 而那两个位置都是从**各自平面上的原点**算的（原点与面质心都在面上）⇒
     * 两者恒 ≈ 0 ⇒ 每对平行面都被当成"重合/退化"跳过 ⇒ **薄壁/台阶一条不产**
     * （改前实测：0 条薄壁 / 0 条台阶，只出了 2 条窄槽）。改后量的是两平面
     * **面上一点之差沿法向的投影** ⇒ 盒 20×30×40 的三对平行面量得 20 / 30 / 40。
     *
     * **期望值（按《04 篇》§2.2 判定表 `t < 2·R_eff`）**：R_eff = 20 ⇒ 2·R_eff = 40
     * ⇒ 料厚 **20** 与 **30** 的两对平行面**都是薄壁**（料厚 40 的那对够得着）
     * ⇒ 薄壁记录 **4 条**（2 对壁 × 每对 2 个面）；窄槽仍是 **2 条**（20×30 那两个
     * 面：横向 30 < 40），且**逐字节未变**（elem 0/1、size 30 —— 与改前实测一致）。
     *
     * ⚠️ **"2 条薄壁"的两种口径**：按**对**数是 **2 对**（料厚 20 与 30）；按
     * **记录**数是 **4 条**（每对壁的两个面各一条，宿主要能同时高亮壁的两侧）。
     * 判定表写的是"薄壁 t < 2·R_eff"，30 < 40 同样成立 ⇒ 两对都成立。
     */
    {
        XnDefeatOpts wallOpts = MakeDefeatOpts();
        wallOpts.toolREff = 20.0;                         // 2·R_eff = 40
        wallOpts.keepLog = 1;
        XnHandle defeatWall = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &wallOpts, &defeatWall, nullptr));
        XN_REQUIRE_TRUE(defeatWall != XN_HANDLE_NULL);

        XnDefeatReport wr;
        memset(&wr, 0, sizeof(wr));
        wr.structSize = static_cast<int32_t>(sizeof(XnDefeatReport));
        XN_CHECK_STATUS(XnDefeat_Ask(defeatWall, &wr));

        XnDefeatRec wrecs[64];
        memset(wrecs, 0, sizeof(wrecs));
        int32_t wn = 0;
        XN_CHECK_STATUS(XnDefeat_AskRecs(defeatWall, wrecs, 64, &wn));
        XN_CHECK_EQ(wn, wr.nRec);

        XnDefeatLogEntry wlogs[64];
        memset(wlogs, 0, sizeof(wlogs));
        int32_t wln = 4242;
        XN_CHECK_STATUS(XnDefeat_AskLogs(defeatWall, wlogs, 64, &wln));
        XN_CHECK_EQ(wln, wr.nRec);                        // 轨迹与记录同数

        int32_t nThin = 0;
        int32_t thin20 = 0;
        int32_t thin30 = 0;
        int32_t nSlot = 0;
        int32_t slotBad = 0;
        int32_t nStep = 0;
        int32_t nOther = 0;
        int32_t thinVerdictBad = 0;
        for (int32_t i = 0; i < wn; ++i) {
            const XnUnreachKind k = wrecs[i].kind;
            if (k == XN_UNREACH_THINWALL) {
                ++nThin;
                if (wrecs[i].size > 20.0 - 1e-9 && wrecs[i].size < 20.0 + 1e-9) {
                    ++thin20;
                } else if (wrecs[i].size > 30.0 - 1e-9 && wrecs[i].size < 30.0 + 1e-9) {
                    ++thin30;
                } else {
                    ++nOther;                             // 料厚不是 20 / 30
                }
                if (static_cast<int32_t>(wlogs[i].verdict) != XN_DEFEAT_VERDICT_UNREACHABLE) {
                    ++thinVerdictBad;                     // t < 2·R_eff ⇒ 必不可达
                }
            } else if (k == XN_UNREACH_SLOT) {
                ++nSlot;
                /* 窄槽记录**逐字节未变**（改前实测：elem 0/1、size 30） */
                if (wrecs[i].size > 30.0 - 1e-9 && wrecs[i].size < 30.0 + 1e-9 &&
                    wrecs[i].elem >= 0 && wrecs[i].elem <= 1) {
                    // 与改前一致
                } else {
                    ++slotBad;
                }
            } else if (k == XN_UNREACH_STEP) {
                ++nStep;
            } else {
                ++nOther;
            }
        }
        XN_CHECK_EQ(nThin, 4);                            // 2 对壁 × 每对 2 个面
        XN_CHECK_EQ(thin20, 2);                           // 料厚 20 的那对（X 向）
        XN_CHECK_EQ(thin30, 2);                           // 料厚 30 的那对（Y 向）
        XN_CHECK_EQ(thinVerdictBad, 0);
        XN_CHECK_EQ(nSlot, 2);                            // 20×30 那两个面
        XN_CHECK_EQ(slotBad, 0);                          // 窄槽记录逐字节未变
        XN_CHECK_EQ(nStep, 0);                            // 没有间隙 < A_p_min 的平行对
        XN_CHECK_EQ(nOther, 0);
        XN_CHECK_EQ(wr.nUnreach, 6);                      // 4 薄壁 + 2 窄槽
        XN_CHECK_EQ(wr.nUnlayerable, 0);
        XN_NOTE("缺陷②实测（R_eff=20 / 盒 20×30×40）：记录 %d 条 = 薄壁 %d"
                "（t=20×%d、t=30×%d ⇒ 2 对壁）+ 窄槽 %d + 台阶 %d / 不可达 %d / 不可分层 %d"
                "（改前：薄壁 0 条 / 台阶 0 条 / 窄槽 2 条）",
                wn, nThin, thin20, thin30, nSlot, nStep, wr.nUnreach, wr.nUnlayerable);
    }

    /* ── ⑤-e 记录容量：读路径**不静默截断**（两段式）+ 写路径口径登记 ──────
     *
     * **写路径的超限口径（已查清，实现侧既有，非本轮新创）**：记录数组**定容
     * 2048**（载荷一次性分配 ⇒ 记录更多特征**不增内存**）⇒ 特征数超容量时
     * **报 `XN_OOM`**、**不产出实体**、**不改写调用方出参**——**不是截断**。
     * 截断会让报告"少判了几百处"（漏检级错误）⇒ 宁可不判。
     *
     * ⚠️ **该路径在本构型无法端到端触发（如实缺位，不是遗漏）**：XK 的公开建模
     * 算子最多造出 **258** 个面（`XkModel_MakePrism` / `MakePyramid` 的 `nSides`
     * 上限 256 ⇒ 256 侧面 + 2 端盖），布尔与 Facet 体在 XK 侧是
     * `XK_NOT_IMPLEMENTED`（**实测**：`XkBoolean_NBody` 返回 5 =
     * `XK_NOT_IMPLEMENTED`；`XkFacet_Make` 头注亦同）⇒ 造不出 >2048 面的单体
     * ⇒ 触发不了这条写路径。
     *
     * ⇒ 下面断言的是**能触发的等价事实**：
     *   ① **定容**（"记录更多特征不增内存"的可观测证据）：`keepLog` 开关两种情况
     *      的载荷占用差值恒为 **2048 × 40 B**（⑤-b 已实测）⇒ 日志区**按定容分配**
     *      （6 条记录也占 80 KiB）⇒ 记录数**不进入**占用计算。
     *   ② **读路径不静默截断**：`cap` 不足 ⇒ `XN_OVERFLOW` 且 `*n` 写**需求数**
     *      ⇒ 宿主永远拿不到"被悄悄截短"的清单。
     */
    {
        XnHandle defeatSix = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnDefeat_Analyze(fx.id, partRef, &defeatOpts, &defeatSix, nullptr));
        XN_REQUIRE_TRUE(defeatSix != XN_HANDLE_NULL);
        XnDefeatReport sr;
        memset(&sr, 0, sizeof(sr));
        sr.structSize = static_cast<int32_t>(sizeof(XnDefeatReport));
        XN_CHECK_STATUS(XnDefeat_Ask(defeatSix, &sr));
        XN_CHECK_EQ(sr.nRec, 6);                         // 3mm 刀：6 个面全部被判定

        /* 读路径两段式：`cap` 不足 ⇒ `XN_OVERFLOW` 且 `*n` 写**需求数**
         * （绝不静默截断：宿主要么拿到全量，要么拿到需求数） */
        XnDefeatRec sixRecs[4];
        memset(sixRecs, 0, sizeof(sixRecs));
        int32_t need = 4242;
        XN_CHECK_STATUS_EQ(XnDefeat_AskRecs(defeatSix, sixRecs, 4, &need), XN_OVERFLOW);
        XN_CHECK_EQ(need, 6);                           // 需求数可观测
        XN_NOTE("容量实测：写路径超限（特征数 > 2048 ⇒ XN_OOM）在本构型不可触发"
                "（XK 公开算子最多 258 面）；读路径 `cap=4` ⇒ XN_OVERFLOW 且需求数 %d", need);
    }

    /* ── ⑥ 毛坯体构造：XN_OK，句柄**能解回 XK 体**，包围盒与标称尺寸逐位相同 */
    {
        XnHandle stockBody = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStock_Build(fx.id, &stock, arena, &stockBody));
        XN_REQUIRE_TRUE(stockBody != XN_HANDLE_NULL);
        XnXRef sref;
        memset(&sref, 0, sizeof(sref));
        sref.structSize = static_cast<int32_t>(sizeof(XnXRef));
        XN_CHECK_STATUS(XnBody_Resolve(fx.part, stockBody, &sref));
        XN_CHECK_TRUE(sref.xkHandle != 0u);
        XkBBox sbox;
        memset(&sbox, 0, sizeof(sbox));
        XN_REQUIRE_TRUE(XkBody_BBox(static_cast<XkBody>(sref.xkHandle), &sbox) == XK_OK);
        XN_CHECK_TRUE(BitwiseEqual(sbox.max.x, 100.0));
        XN_CHECK_TRUE(BitwiseEqual(sbox.max.y, 100.0));
        XN_CHECK_TRUE(BitwiseEqual(sbox.max.z, 50.0));

        /* ── ⑦ 逐面余量分配：XN_OK，面数 > 0，余量与主轴倾角自洽 ────────── */
        XnAllowOpts allowOpts;
        memset(&allowOpts, 0, sizeof(allowOpts));
        allowOpts.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
        allowOpts.toolREff = 3.0;
        allowOpts.stock = stockBody;
        XnFaceAllow allowBuf[64];
        memset(allowBuf, 0, sizeof(allowBuf));
        int32_t nAllow = 0;
        XN_CHECK_STATUS(XnStock_AskAllowance(fx.id, geomSet, &allowOpts, allowBuf, 64, &nAllow));
        XN_CHECK_TRUE(nAllow > 0);
        for (int32_t i = 0; i < nAllow; ++i) {
            XN_CHECK_TRUE(allowBuf[i].faceAllow >= 0.0);
            XN_CHECK_TRUE(allowBuf[i].thetaMin >= 0.0);
            XN_CHECK_TRUE(allowBuf[i].thetaMin < 90.0);
            XN_CHECK_TRUE(allowBuf[i].tolEff > 0.0);
        }
    }

    /* ── ⑧ 棒料装夹校核：XN_OK，100mm 棒装得下 20×30 的零件 ────────────── */
    {
        XnBarFit fit;
        memset(&fit, 0, sizeof(fit));
        fit.structSize = static_cast<int32_t>(sizeof(XnBarFit));
        XN_CHECK_STATUS(XnStock_CheckBarFit(fx.id, geomSet, &clamp, &fit));
        XN_CHECK_EQ(fit.fits, 1);
        XN_CHECK_TRUE(fit.maxSectionDia > 0.0);
        XN_CHECK_TRUE(fit.maxSectionDia <= 100.0);
    }

    /* ── ⑨ 夹持段构造：XN_OK，句柄**能解回 XK 体** ─────────────────────── */
    {
        XnHandle clampBody = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStock_BuildClamp(fx.id, &stock, &clamp, arena, &clampBody));
        XN_REQUIRE_TRUE(clampBody != XN_HANDLE_NULL);
        XnXRef cref;
        memset(&cref, 0, sizeof(cref));
        cref.structSize = static_cast<int32_t>(sizeof(XnXRef));
        XN_CHECK_STATUS(XnBody_Resolve(fx.part, clampBody, &cref));
        XN_CHECK_TRUE(cref.xkHandle != 0u);
    }

    /* ── ⑩ 契约明写的分支：`XN_CLAMP_NONE` 是"不建模夹持"，**判失败而非降级** */
    {
        XnBarClamp noClamp = clamp;
        noClamp.mode = XN_CLAMP_NONE;
        XnHandle clampBody = body;                     // 哨兵
        XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &stock, &noClamp, arena, &clampBody),
                           XN_PREP_FAULT);
        XN_CHECK_EQ(clampBody, body);
    }

    /* ── ⑪ 非引用句柄（垃圾进）：报 XN_BAD_PARAM 且**不改写调用方出参** ── */
    {
        XnPrepTol tol;
        memset(&tol, 0, sizeof(tol));
        tol.structSize = static_cast<int32_t>(sizeof(XnPrepTol));
        tol.tolEff = 12345.0;                         // 哨兵
        XN_CHECK_STATUS_EQ(XnPrep_AskTol(fx.id, body, &prepOpts, &tol), XN_BAD_PARAM);
        XN_CHECK_NEAR(tol.tolEff, 12345.0, 0.0, "垃圾进：不得改写调用方出参");
    }
    {
        XnGeomSet view;
        memset(&view, 0, sizeof(view));
        view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
        XnHandle gs = XN_HANDLE_NULL;
        XN_CHECK_STATUS_EQ(XnGeomSet_Create(fx.id, body, XN_HANDLE_NULL, arena, &gs),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(gs, XN_HANDLE_NULL);
    }
    {
        XnPrepReport rep;
        memset(&rep, 0, sizeof(rep));
        rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
        rep.faceIn = 7;                                // 哨兵
        rep.geomSet = body;                            // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomPrep_Build(fx.id, body, &stock, &prepOpts, &rep),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(rep.faceIn, 7);
        XN_CHECK_EQ(rep.geomSet, body);
    }
    {
        XnHandle defeat = XN_HANDLE_NULL;
        XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &defeatOpts, &defeat, nullptr),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(defeat, XN_HANDLE_NULL);
    }
    {
        XnAllowOpts allowOpts;
        memset(&allowOpts, 0, sizeof(allowOpts));
        allowOpts.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
        allowOpts.toolREff = 3.0;
        XnFaceAllow allowBuf[4];
        memset(allowBuf, 0, sizeof(allowBuf));
        int32_t nAllow = 4242;                         // 哨兵
        XN_CHECK_STATUS_EQ(XnStock_AskAllowance(fx.id, body, &allowOpts, allowBuf, 4, &nAllow),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(nAllow, 4242);
    }
    {
        XnBarFit fit;
        memset(&fit, 0, sizeof(fit));
        fit.structSize = static_cast<int32_t>(sizeof(XnBarFit));
        fit.fits = 1;                                  // 哨兵
        XN_CHECK_STATUS_EQ(XnStock_CheckBarFit(fx.id, body, &clamp, &fit), XN_BAD_PARAM);
        XN_CHECK_EQ(fit.fits, 1);
    }

    /* ── ⑫ **几何侧非有限 ⇒ 失败分类 = `XN_PREPFAULT_NONFINITE`**（核心交付；
     *     0.2.0 清单第 9 项）─────────────────────────────────────────────
     *
     * **怎么把"几何侧非有限"真的造出来**（**不靠假坐标 / 随机数**）：几何侧的
     * 有效容差来源是 **XK 的分区级容差覆盖**（`XnGpAskTol` 取分区精度，缺失才
     * 回退会话级）⇒ 把分区容差的 `global` 设为 `+Inf` ⇒ `XkTol_Effective` = `+Inf`
     * ⇒ `XnGpTolEff` 的 `!(tolEff > 0)` 判据**放行**（`Inf > 0` 为真）⇒ `+Inf`
     * 抵达 `XnDefeat_Analyze` 的 `!isfinite(tolEff)` 守卫 ⇒ **真几何路径**上触发。
     * （`XkTol_Validate` 只要求 `global > 0` ⇒ `+Inf` 是 XK 认的合法容差值。）
     *
     * **判别力**：改前（无失败分类通道）调用方只能拿到笼统的 `XN_PREP_FAULT`；
     * 改后**分类精确到位** = `XN_PREPFAULT_NONFINITE` ⇒ 一旦回退新通道、或把
     * 分类写成 `OTHER`，本断言立刻转红。
     * **失败路径不改写调用方出参**：句柄出参哨兵必须**逐字节未改写**。
     * **复原**：用完立刻撤销分区级容差覆盖（传 `NULL` = 撤销，回退会话级），
     * 免得污染后续断言。
     */
    {
        const XnHandle handleSentinel = static_cast<XnHandle>(0x10000000030ull);
        XkTol infTol = XkTol_Default();
        infTol.global = std::numeric_limits<double>::infinity();
        XN_REQUIRE_TRUE(XkPartition_SetPrecision(xkPart, &infTol) == XK_OK);

        XnHandle out = handleSentinel;
        XnPrepFault fault = XN_PREPFAULT_OTHER;          // 哨兵（会被改写）
        XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, partRef, &defeatOpts, &out, &fault),
                           XN_PREP_FAULT);
        XN_CHECK_EQ(fault, XN_PREPFAULT_NONFINITE);       // ★ 核心交付
        XN_CHECK_EQ(out, handleSentinel);                // 失败路径不改写句柄出参

        /* 复原分区级容差覆盖（撤销 ⇒ 回退会话级），不影响后续断言。 */
        XN_REQUIRE_TRUE(XkPartition_SetPrecision(xkPart, nullptr) == XK_OK);
    }

    /* ── ⑥ 几何运算面（L4 运算面）：P1 包围盒**真跑通** ─────────────────────
     *
     * **判据是"逐位相等（容差 0）"**：盒 20×30×40（`XkModel_MakeBox`，单位坐标系）
     * ⇒ 几何内核给出的包围盒是 (0,0,0)-(20,30,40) ⇒ `bbMax - bbMin` **逐位**等于
     * (20, 30, 40)。用位模式硬判据（`BitwiseEqual`）而非容差比较 ⇒ 任何"先算再
     * 近似"的二次加工都会立刻暴露。
     */
    {
        XnVec3 bbMin;
        XnVec3 bbMax;
        memset(&bbMin, 0x5A, sizeof(bbMin));
        memset(&bbMax, 0x5A, sizeof(bbMax));
        XN_CHECK_STATUS(XnGeomOps_AskBodyBox(fx.id, partRef, &bbMin, &bbMax));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.x - bbMin.x, 20.0));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.y - bbMin.y, 30.0));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.z - bbMin.z, 40.0));
        /* 本层**不二次加工** ⇒ 与几何内核的读口**逐位相同** */
        XkBBox kbox;
        memset(&kbox, 0, sizeof(kbox));
        XN_REQUIRE_TRUE(XkBody_BBox(xkBody, &kbox) == XK_OK);
        XN_CHECK_TRUE(BitwiseEqual(bbMin.x, kbox.min.x));
        XN_CHECK_TRUE(BitwiseEqual(bbMin.y, kbox.min.y));
        XN_CHECK_TRUE(BitwiseEqual(bbMin.z, kbox.min.z));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.x, kbox.max.x));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.y, kbox.max.y));
        XN_CHECK_TRUE(BitwiseEqual(bbMax.z, kbox.max.z));
        /* **确定性**：同一输入两次调用 ⇒ 逐位相同（工业 CAM 的刀路必须可复现） */
        XnVec3 bbMin2;
        XnVec3 bbMax2;
        XN_CHECK_STATUS(XnGeomOps_AskBodyBox(fx.id, partRef, &bbMin2, &bbMax2));
        XN_CHECK_TRUE(BitwiseEqual(bbMin2.x, bbMin.x));
        XN_CHECK_TRUE(BitwiseEqual(bbMin2.y, bbMin.y));
        XN_CHECK_TRUE(BitwiseEqual(bbMin2.z, bbMin.z));
        XN_CHECK_TRUE(BitwiseEqual(bbMax2.x, bbMax.x));
        XN_CHECK_TRUE(BitwiseEqual(bbMax2.y, bbMax.y));
        XN_CHECK_TRUE(BitwiseEqual(bbMax2.z, bbMax.z));
    }
    /* P2–P8：几何读口尚缺 ⇒ 诚实降级且**不改写出参**（与 XK=OFF 构型同结论） */
    CheckGeomOpsStubEntries(fx.id, partRef, geomSet);

    /* ★ **释放次序**（W267 修）：XK 体与 XK 逻辑分区**必须在本层断言做完之后**
     *   才释放 —— 本层的 P1 断言依赖**活着的** XK 体（`XkBody_BBox` 逐位比对）
     *   ⇒ 放在释放之前；否则 `XkBody_BBox` 会对已释放的体失败，且外部引用桥
     *   解回的 XK 句柄已悬空 ⇒ P1 会误报 `XN_BAD_PARAM`（**假红**）。 */
    XkBody_Delete(xkBody);
    XkPartition_Delete(xkPart);
    XkSession_Stop(session);
    XnArena_Destroy(arena);
    TeardownPartition(&fx);
#else
    /* ══ 构型 A：诚实桩（几何缺席）══════════════════════════════════════════ */
    //
    // **本构型下"几何依赖入口成功"是要判红的**：那说明有人在没有几何的情况下
    // 臆造了几何（AGENTS.md §3.4）。
    /* ── 几何集合创建：缺 XK 的面遍历 ⇒ 降级，且**不产出句柄** ───────── */
    XnHandle geomSet = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnGeomSet_Create(fx.id, body, XN_HANDLE_NULL, arena, &geomSet),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(geomSet, XN_HANDLE_NULL);

    /* ── 生效容差：容差唯一来源是 XK ⇒ 降级，**不填臆造容差** ────────── */
    XnPrepTol tol;
    memset(&tol, 0, sizeof(tol));
    tol.structSize = static_cast<int32_t>(sizeof(XnPrepTol));
    tol.tolEff = 12345.0;                            // 哨兵
    XN_CHECK_STATUS_EQ(XnPrep_AskTol(fx.id, body, &prepOpts, &tol), XN_NOT_IMPLEMENTED);
    XN_CHECK_NEAR(tol.tolEff, 12345.0, 0.0, "降级或拒识：都不得改写调用方出参");

    /* ── 毛坯干涉快检：缺零件包围盒 ⇒ 整体降级，**不写快检结果** ─────── */
    XnPrepStockCheck check;
    memset(&check, 0, sizeof(check));
    check.structSize = static_cast<int32_t>(sizeof(XnPrepStockCheck));
    check.bbContain = 1;                             // 哨兵
    check.volRatio = 0.5;                            // 哨兵
    XN_CHECK_STATUS_EQ(XnPrep_CheckStock(fx.id, body, &stock, &prepOpts, &check),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(check.bbContain, 1);
    XN_CHECK_NEAR(check.volRatio, 0.5, 0.0, "诚实桩：降级不得改写快检结果");

    /* ── 几何准备流水线：七阶段共六段依赖 XK ⇒ 整体降级，**不写报告** ── */
    XnPrepReport rep;
    memset(&rep, 0, sizeof(rep));
    rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
    rep.faceIn = 7;                                  // 哨兵
    rep.geomSet = body;                              // 哨兵
    XN_CHECK_STATUS_EQ(XnGeomPrep_Build(fx.id, body, &stock, &prepOpts, &rep),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(rep.faceIn, 7);
    XN_CHECK_EQ(rep.geomSet, body);

    /* ── 去特征判定：缺 XK 的面遍历与特征识别 ⇒ 降级，**不建实体** ───── */
    XnHandle defeat = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &defeatOpts, &defeat, nullptr),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(defeat, XN_HANDLE_NULL);
    /* **失败分类（0.2.0 清单第 9 项）**：诚实降级**不是**几何判据的失败 ⇒ 分类
     * = `XN_PREPFAULT_OTHER`（"没有几何就没有细分"，**不套**任何细分分类）。 */
    {
        XnHandle out = XN_HANDLE_NULL;
        XnPrepFault fault = XN_PREPFAULT_OK;             // 哨兵（会被改写）
        XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &defeatOpts, &out, &fault),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);
        XN_CHECK_EQ(out, XN_HANDLE_NULL);
    }
    /* **几何侧守卫（`rec->size` / `tolEff` ⇒ `XN_PREP_FAULT` + `NONFINITE`）在
     * 本构型**不可达**（几何入口诚实降级）⇒ 以 `XN_NOTE` **如实登记为未验证**，
     * 不写成"没有"——该断言的真身落在 `Unit.GeomPrepHonestStub` 的 **XK 构型
     * 分支**（那里有真的 XK 体 ⇒ 真几何路径 ⇒ 真的能触发）。 */
    XN_NOTE("几何侧非有限守卫（`rec->size` / `tolEff` ⇒ XN_PREP_FAULT + "
            "XN_PREPFAULT_NONFINITE）在本构型**不可达**（几何入口诚实降级为 "
            "XN_NOT_IMPLEMENTED）⇒ 本构型**未验证**（XK 构型分支已验证）。");

    /* ── 毛坯实体构造：缺 XK 的体构造算子 ⇒ 降级，**不产出句柄** ─────── */
    XnHandle stockBody = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnStock_Build(fx.id, &stock, arena, &stockBody), XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(stockBody, XN_HANDLE_NULL);

    /* ── 逐面余量分配：缺面域与面面积 ⇒ 降级，**不写计数** ───────────── */
    XnAllowOpts allowOpts;
    memset(&allowOpts, 0, sizeof(allowOpts));
    allowOpts.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
    allowOpts.toolREff = 3.0;
    XnFaceAllow allowBuf[4];
    memset(allowBuf, 0, sizeof(allowBuf));
    int32_t nAllow = 4242;                           // 哨兵
    XN_CHECK_STATUS_EQ(XnStock_AskAllowance(fx.id, body, &allowOpts, allowBuf, 4, &nAllow),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(nAllow, 4242);

    /* ── 棒料装夹校核：缺零件最大截面外接圆直径 ⇒ 降级，**不写结论** ── */
    XnBarFit fit;
    memset(&fit, 0, sizeof(fit));
    fit.structSize = static_cast<int32_t>(sizeof(XnBarFit));
    fit.fits = 1;                                    // 哨兵
    XN_CHECK_STATUS_EQ(XnStock_CheckBarFit(fx.id, body, &clamp, &fit), XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(fit.fits, 1);

    /* ── 夹持段构造：缺 XK 的 B-Rep 算子 ⇒ 降级，**不产出句柄** ──────── */
    XnHandle clampBody = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &stock, &clamp, arena, &clampBody),
                       XN_NOT_IMPLEMENTED);
    XN_CHECK_EQ(clampBody, XN_HANDLE_NULL);

    /* ── 契约明写的分支：`XN_CLAMP_NONE` 是"不建模夹持"，**判失败而非降级** ──
     * 它排在降级点之前（"不建模"是契约结论，"造不出体"才是几何缺席）。 */
    XnBarClamp noClamp = clamp;
    noClamp.mode = XN_CLAMP_NONE;
    clampBody = body;                                // 哨兵
    XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &stock, &noClamp, arena, &clampBody),
                       XN_PREP_FAULT);
    XN_CHECK_EQ(clampBody, body);

    /* ── 几何运算面（L4 运算面）：**8 个入口全部**诚实降级 ──────────────────
     * 缺几何内核 ⇒ 凡依赖真实几何的运算入口一律 `XN_NOT_IMPLEMENTED`，且
     * **出参逐字节未改写**（17 篇 §3.1）——绝不用假坐标 / 随机数糊过去
     * （AGENTS.md §3.4）。若哪天这些入口在无 XK 构型下"成功"了，本用例反而
     * 判红：那说明有人在没有几何的情况下臆造了几何。
     */
    {
        XnVec3 bbMin;
        XnVec3 bbMax;
        memset(&bbMin, 0x5A, sizeof(bbMin));
        memset(&bbMax, 0x5A, sizeof(bbMax));
        XnVec3 bbMinBefore;
        XnVec3 bbMaxBefore;
        memcpy(&bbMinBefore, &bbMin, sizeof(bbMin));
        memcpy(&bbMaxBefore, &bbMax, sizeof(bbMax));
        XN_CHECK_STATUS_EQ(XnGeomOps_AskBodyBox(fx.id, body, &bbMin, &bbMax),
                           XN_NOT_IMPLEMENTED);
        XN_CHECK_TRUE(memcmp(&bbMin, &bbMinBefore, sizeof(bbMin)) == 0);
        XN_CHECK_TRUE(memcmp(&bbMax, &bbMaxBefore, sizeof(bbMax)) == 0);
    }
    /* P2–P8：几何读口尚缺 ⇒ 诚实降级且**不改写出参**（与 XK=ON 构型同结论） */
    CheckGeomOpsStubEntries(fx.id, body, geomSet);

    XnArena_Destroy(arena);
    TeardownPartition(&fx);
#endif
}
// ── L4-③ 失败契约：其余失败一律不改写调用方出参 ──────────────────────────
XN_TEST(Unit, GeomPrepFailureContract)
{
    XnTestPartition fx;
    XN_REQUIRE_TRUE(SetupPartition(&fx));
    const XnHandle body = MakeBody(fx.part);
    XN_REQUIRE_TRUE(body != XN_HANDLE_NULL);

    /* 造一个**真悬垂**的句柄：建了就销，世代号推进 ⇒ 旧句柄立即失效。 */
    XnHandle dead = MakeBody(fx.part);
    XN_REQUIRE_TRUE(dead != XN_HANDLE_NULL);
    XN_CHECK_STATUS(XnStore_Destroy(fx.part, dead));

    int32_t faces[4] = {0, 0, 0, 0};
    int32_t n = 4242;                                // 哨兵

    /* ── 悬垂句柄：全部查询入口判 STALE_HANDLE，且**不写 `*n`** ────────── */
    n = 4242;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskGroupFaces(dead, XN_FACEGRP_BASE, faces, 4, &n),
                       XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    n = 4242;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskClusterFaces(dead, 0, faces, 4, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    n = 4242;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskDomainFaces(dead, 0, faces, 4, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    n = 4242;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskUnreach(dead, nullptr, 0, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    /* ── `XnUnreach` 的失败契约（族级盲区；W98 查实）──
     * `XnUnreach` 的六个 double（`size` / `reqREff` / `at.x` / `at.y` /
     * `at.z` / `tolEff`）经 `XnStockReachQuery.unreach` 的**指针**间接到达 ⇒
     * 门禁的清单枚举不到 ⇒ 族级登记（B 类）。本层的读点只有两处**整体拷贝**，
     * 而**创建路径恒以空报告建集**（缺口 ④）⇒ 两处拷贝循环**永不执行** ⇒
     * 全树**无活读点** ⇒ 按 D-94 的「不读不判」口径**不设守卫**。
     * 本段钉住**失败契约**（判据先于句柄查找 ⇒ 参数非法优先于悬垂）：除
     * `XN_OVERFLOW` 外**一律不写 `*n`**、**不碰调用方的记录缓冲**。 */
    {
        XnUnreach recs[2];
        memset(recs, 0x5A, sizeof(recs));
        XnUnreach recsBefore[2];
        memcpy(recsBefore, recs, sizeof(recs));

        /* 容量为负 ⇒ 参数非法（`XN_BAD_PARAM`），且**不写 `*n`**。 */
        int32_t n2 = 4242;
        XN_CHECK_STATUS_EQ(XnGeomSet_AskUnreach(dead, recs, -1, &n2), XN_BAD_PARAM);
        XN_CHECK_EQ(n2, 4242);

        /* 容量为正却给空缓冲 ⇒ 参数非法，且**不写 `*n`**。 */
        n2 = 4242;
        XN_CHECK_STATUS_EQ(XnGeomSet_AskUnreach(dead, nullptr, 2, &n2), XN_BAD_PARAM);
        XN_CHECK_EQ(n2, 4242);

        /* 句柄悬垂 ⇒ `XN_STALE_HANDLE`，且**不写 `*n`**、**不碰记录缓冲**。 */
        n2 = 4242;
        XN_CHECK_STATUS_EQ(XnGeomSet_AskUnreach(dead, recs, 2, &n2), XN_STALE_HANDLE);
        XN_CHECK_EQ(n2, 4242);
        XN_CHECK_TRUE(memcmp(recs, recsBefore, sizeof(recs)) == 0);
    }

    /* 查单个面的分组：失败不写分组出参。 */
    XnFaceGroup group = XN_FACEGRP_MACH;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskFaceGroup(dead, 0, &group), XN_STALE_HANDLE);
    XN_CHECK_EQ(group, XN_FACEGRP_MACH);

    /* 属性视图：失败不写视图出参。 */
    XnGeomSet view;
    memset(&view, 0, sizeof(view));
    view.structSize = static_cast<int32_t>(sizeof(XnGeomSet));
    view.nFace = 7;                                  // 哨兵
    XN_CHECK_STATUS_EQ(XnGeomSet_Ask(dead, &view), XN_STALE_HANDLE);
    XN_CHECK_EQ(view.nFace, 7);

    /* 删除：悬垂句柄不得被当成有效实体。 */
    XN_CHECK_STATUS_EQ(XnGeomSet_Delete(dead), XN_STALE_HANDLE);

    /* 去特征判定实体：同一套失败契约。 */
    XnDefeatReport drep;
    memset(&drep, 0, sizeof(drep));
    drep.structSize = static_cast<int32_t>(sizeof(XnDefeatReport));
    drep.nFace = 5;                                  // 哨兵
    XN_CHECK_STATUS_EQ(XnDefeat_Ask(dead, &drep), XN_STALE_HANDLE);
    XN_CHECK_EQ(drep.nFace, 5);

    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskRecs(dead, nullptr, 0, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    /* 判决轨迹读出口（`XnDefeat_AskLogs`）：同一套失败契约（悬垂句柄不写 `*n`） */
    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(dead, nullptr, 0, &n), XN_STALE_HANDLE);
    XN_CHECK_EQ(n, 4242);

    XN_CHECK_STATUS_EQ(XnDefeat_CheckTool(dead, body), XN_STALE_HANDLE);
    XN_CHECK_STATUS_EQ(XnDefeat_Delete(dead), XN_STALE_HANDLE);

    /* ── 句柄类别不符：BODY 槽位不是几何集合 ⇒ BAD_PARAM，不写 `*n` ──── */
    n = 4242;
    XN_CHECK_STATUS_EQ(XnGeomSet_AskGroupFaces(body, XN_FACEGRP_BASE, faces, 4, &n),
                       XN_BAD_PARAM);
    XN_CHECK_EQ(n, 4242);

    /* ── 版本化出参：structSize 不符 ⇒ BAD_PARAM，不写视图出参 ────────── */
    XnGeomSet badView;
    memset(&badView, 0, sizeof(badView));
    badView.structSize = static_cast<int32_t>(sizeof(XnGeomSet)) + 1;
    badView.nFace = 7;                                // 哨兵
    XN_CHECK_STATUS_EQ(XnGeomSet_Ask(body, &badView), XN_BAD_PARAM);
    XN_CHECK_EQ(badView.nFace, 7);

    /* ── 空指针：各入口的参数校验 ────────────────────────────────────── */
    XN_CHECK_STATUS_EQ(XnGeomSet_Ask(body, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnGeomSet_AskGroupFaces(body, XN_FACEGRP_BASE, faces, 4, nullptr),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnGeomSet_AskGroupFaces(body, XN_FACEGRP_BASE, faces, -1, &n),
                       XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnGeomSet_AskFaceGroup(body, 0, nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnPrep_AskDefaults(nullptr), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, nullptr, nullptr, nullptr), XN_BAD_PARAM);

    /* 判决轨迹读出口：参数校验与 `AskRecs` 同口径（空 `n` / `cap < 0` /
     * 有容量却无缓冲），且**一律不写 `*n`**。 */
    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(body, nullptr, 0, nullptr), XN_BAD_PARAM);
    XN_CHECK_EQ(n, 4242);
    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(body, nullptr, -1, &n), XN_BAD_PARAM);
    XN_CHECK_EQ(n, 4242);
    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(body, nullptr, 1, &n), XN_BAD_PARAM);
    XN_CHECK_EQ(n, 4242);

    /* 句柄类别不符：BODY 槽位不是判定实体 ⇒ BAD_PARAM，不写 `*n`（同 `AskRecs`） */
    n = 4242;
    XN_CHECK_STATUS_EQ(XnDefeat_AskLogs(body, nullptr, 0, &n), XN_BAD_PARAM);
    XN_CHECK_EQ(n, 4242);

    /* 判定选项的 structSize 不符 ⇒ BAD_PARAM（绝不静默按旧布局解释）。 */
    XnDefeatOpts badOpts = MakeDefeatOpts();
    badOpts.structSize = static_cast<int32_t>(sizeof(XnDefeatOpts)) + 1;
    XnHandle defeat = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &badOpts, &defeat, nullptr), XN_BAD_PARAM);
    XN_CHECK_EQ(defeat, XN_HANDLE_NULL);

    /* 判据非法（R_eff 非正）⇒ BAD_PARAM，且**不建实体**。 */
    XnDefeatOpts badREff = MakeDefeatOpts();
    badREff.toolREff = 0.0;
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &badREff, &defeat, nullptr), XN_BAD_PARAM);
    XN_CHECK_EQ(defeat, XN_HANDLE_NULL);

    /* 判据不得宽于刀具能力：minFeatRadius < R_eff ⇒ BAD_PARAM。 */
    XnDefeatOpts tooLoose = MakeDefeatOpts();
    tooLoose.minFeatRadius = 1.0;
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &tooLoose, &defeat, nullptr), XN_BAD_PARAM);
    XN_CHECK_EQ(defeat, XN_HANDLE_NULL);

    /* ── 悬垂判定体 ⇒ STALE_HANDLE（先于降级点判定）──────────────────── */
    XnDefeatOpts okOpts = MakeDefeatOpts();
    XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, dead, &okOpts, &defeat, nullptr), XN_STALE_HANDLE);
    XN_CHECK_EQ(defeat, XN_HANDLE_NULL);

    /* ══ 失败分类的**失败期通道**（0.2.0 清单第 9 项；W107）══════════════════
     *
     * **为什么分类不能走报告**：`XnDefeatReport.fault` 只在**成功**路径被写 ⇒
     * 失败路径写它即违反失败契约（17 篇 §3.1）⇒ **失败分类在结构上就不能由报告
     * 承载** ⇒ 必须走**专门的失败期出参** `faultOut`。
     *
     * **本段断言的是"通道本身"**（分类带出 / 可空 / 不改写其它出参）；**几何侧
     * 非有限 ⇒ `XN_PREPFAULT_NONFINITE`** 这一条需要真几何 ⇒ 落在
     * `Unit.GeomPrepHonestStub` 的 **XK 构型分支**里（那里有真的 XK 体）。
     *
     * **哨兵**：句柄出参用**不可能**被正常写出的位模式 `0x10000000030`；失败时它
     * 必须**逐字节未改写**（AGENTS.md §3.3）。
     */
    {
        const XnHandle handleSentinel = static_cast<XnHandle>(0x10000000030ull);

        /* ── ① **无体**：判定体句柄悬垂 ⇒ `XN_STALE_HANDLE` + `NO_BODY` ───── */
        {
            XnDefeatOpts opts = MakeDefeatOpts();
            XnHandle out = handleSentinel;
            XnPrepFault fault = XN_PREPFAULT_OTHER;      // 哨兵（会被改写）
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, dead, &opts, &out, &fault),
                               XN_STALE_HANDLE);
            XN_CHECK_EQ(fault, XN_PREPFAULT_NO_BODY);
            XN_CHECK_EQ(out, handleSentinel);             // 失败路径不改写句柄出参
        }
        /* ── ② **容差非法**：**调用方**给的判据非法（`toolREff <= 0`）⇒
         *     `XN_BAD_PARAM`（错误码**不动**，D-102 ①）+ `TOL_BAD` ─────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.toolREff = 0.0;
            XnHandle out = handleSentinel;
            XnPrepFault fault = XN_PREPFAULT_OTHER;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, &fault),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(fault, XN_PREPFAULT_TOL_BAD);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ③ **容差非法**（判据非有限：`minFeatRadius = NaN`）：**调用方责任**
         *     ⇒ 分类同为 `TOL_BAD`（**不是** `NONFINITE`——后者是**几何责任**）── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.minFeatRadius = std::numeric_limits<double>::quiet_NaN();
            XnHandle out = handleSentinel;
            XnPrepFault fault = XN_PREPFAULT_OTHER;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, &fault),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(fault, XN_PREPFAULT_TOL_BAD);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ④ **其它**：`structSize` 不符 ⇒ 调用方连判据都没给对 ⇒ `OTHER` ─ */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.structSize = static_cast<int32_t>(sizeof(XnDefeatOpts)) + 1;
            XnHandle out = handleSentinel;
            XnPrepFault fault = XN_PREPFAULT_OK;          // 哨兵（会被改写）
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, &fault),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(fault, XN_PREPFAULT_OTHER);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑤ **通道可空**：传 `NULL` ⇒ **不崩**、行为与带分类时**逐位相同** ─
         *     （失败码与句柄出参都一致）⇒ 证明"可空"是**真可空**，不是"顺带"。 */
        {
            XnDefeatOpts opts = MakeDefeatOpts();
            XnHandle outNull = handleSentinel;
            XnHandle outFault = handleSentinel;
            XnPrepFault fault = XN_PREPFAULT_OTHER;
            const XnStatus stNull =
                XnDefeat_Analyze(fx.id, dead, &opts, &outNull, nullptr);
            const XnStatus stFault =
                XnDefeat_Analyze(fx.id, dead, &opts, &outFault, &fault);
            XN_CHECK_TRUE(stNull == stFault);             // 行为逐位相同
            XN_CHECK_EQ(outNull, handleSentinel);
            XN_CHECK_EQ(outFault, handleSentinel);
        }
    }

    /* ══ 非有限浮点入参的拒绝（D-94 第三类浮点入参，rev4）══════════════════
     *
     * **为什么这些断言在两构型下都成立**：本批的有限性守卫一律**置于诚实桩
     * 之前** ⇒ 与几何内核在否**无关**（出厂构型 `-DXN_WITH_XK=OFF` 也受保护）。
     * **为什么每条都要埋哨兵**：失败路径**不改写调用方出参**（AGENTS.md §3.3）
     * ⇒ 哨兵未被改写才是"拒得干净"的证据。
     *
     * **判别性**（改前实测）：这些断言在改前**全部判红**——改前同一批入参分别
     * 落在 `XN_OK`（无限毛坯 / 无限夹持段**入库**）、`XN_PREP_FAULT`（XK 侧
     * 拒绝非有限值 ⇒ 错误码不精确）、`XN_STALE_HANDLE`（先解引用零件体）与
     * `XN_NOT_IMPLEMENTED`（无 XK 构型的诚实桩）——**没有一条**是
     * `XN_BAD_PARAM`。 */
    {
        const double kInf = std::numeric_limits<double>::infinity();
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        /* 句柄哨兵：一个**不可能**被正常写出的位模式（写入了就说明出参被动过） */
        const XnHandle handleSentinel = static_cast<XnHandle>(0x10000000030ull);
        XnArena* arena = nullptr;
        XN_REQUIRE_TRUE(XnArena_Create(&arena, nullptr) == XN_OK);
        XN_REQUIRE_TRUE(arena != nullptr);

        /* ── 毛坯尺寸 `+Inf`：改前 `XN_OK` ⇒ **无限毛坯入库** ────────────── */
        {
            XnStock bad = MakeBlock(kInf, 20.0, 30.0);
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnStock_Build(fx.id, &bad, arena, &out), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);       // 句柄出参哨兵未被改写
        }
        /* ── 毛坯坐标系非有限：改前**原样透传**给几何内核 ───────────────── */
        {
            XnStock bad = MakeBlock(10.0, 20.0, 30.0);
            bad.frame.origin.x = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnStock_Build(fx.id, &bad, arena, &out), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── 夹持段参数 `+Inf`：改前 `XN_OK` ⇒ **无限半径夹持段入库** ────── */
        {
            XnStock good = MakeBlock(50.0, 50.0, 100.0);
            XnBarClamp clamp = MakeBarClamp();
            clamp.chuckDia = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &good, &clamp, arena, &out),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── 夹持段的毛坯坐标系非有限 ───────────────────────────────────── */
        {
            XnStock bad = MakeBlock(50.0, 50.0, 100.0);
            bad.frame.z.z = kNan;
            XnBarClamp clamp = MakeBarClamp();
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &bad, &clamp, arena, &out),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── 夹持段的毛坯长度非有限（尾座模式读 `size.z`）────────────────── */
        {
            XnStock bad = MakeBlock(50.0, 50.0, kInf);
            XnBarClamp clamp = MakeBarClamp();
            clamp.mode = XN_CLAMP_TAILSTOCK;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnStock_BuildClamp(fx.id, &bad, &clamp, arena, &out),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── 毛坯快检：尺寸 / 坐标系 / 弦高公差三项非有限 ───────────────── */
        {
            XnStock bad = MakeBlock(kInf, 20.0, 30.0);
            XnPrepStockCheck chk;
            memset(&chk, 0, sizeof(chk));
            chk.structSize = static_cast<int32_t>(sizeof(XnPrepStockCheck));
            chk.bbMargin = -12345.0;                 // 哨兵
            XN_CHECK_STATUS_EQ(XnPrep_CheckStock(fx.id, 0u, &bad, nullptr, &chk),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(BitwiseEqual(chk.bbMargin, -12345.0));
        }
        {
            XnStock bad = MakeBlock(50.0, 50.0, 100.0);
            bad.frame.x.y = kInf;
            XnPrepStockCheck chk;
            memset(&chk, 0, sizeof(chk));
            chk.structSize = static_cast<int32_t>(sizeof(XnPrepStockCheck));
            chk.bbMargin = -12345.0;
            XN_CHECK_STATUS_EQ(XnPrep_CheckStock(fx.id, 0u, &bad, nullptr, &chk),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(BitwiseEqual(chk.bbMargin, -12345.0));
        }
        {
            const XnStock good = MakeBlock(50.0, 50.0, 100.0);
            XnPrepOpts opts = MakePrepOpts();
            opts.chordTol = kInf;
            XnPrepStockCheck chk;
            memset(&chk, 0, sizeof(chk));
            chk.structSize = static_cast<int32_t>(sizeof(XnPrepStockCheck));
            chk.bbMargin = -12345.0;
            XN_CHECK_STATUS_EQ(XnPrep_CheckStock(fx.id, 0u, &good, &opts, &chk),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(BitwiseEqual(chk.bbMargin, -12345.0));
        }
        /* ── 棒料装夹判定：`NaN` 直径让判据恒假 ⇒ 改前**静默答"装得下"** ── */
        {
            XnBarClamp clamp = MakeBarClamp();
            clamp.chuckDia = kNan;
            XnBarFit fit;
            memset(&fit, 0, sizeof(fit));
            fit.structSize = static_cast<int32_t>(sizeof(XnBarFit));
            fit.fits = -1;                           // 哨兵
            fit.barDia = -999.0;                     // 哨兵
            XN_CHECK_STATUS_EQ(XnStock_CheckBarFit(fx.id, 0u, &clamp, &fit),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(fit.fits, -1);
            XN_CHECK_TRUE(BitwiseEqual(fit.barDia, -999.0));
        }
        /* ── 余量分配：`NaN` 刀半径改前产出 `thetaMin = NaN`（静默错误几何）─ */
        {
            XnAllowOpts allow;
            memset(&allow, 0, sizeof(allow));
            allow.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
            allow.toolREff = kNan;
            int32_t n = 4242;                        // 哨兵
            XN_CHECK_STATUS_EQ(XnStock_AskAllowance(fx.id, 0u, &allow, nullptr, 0, &n),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(n, 4242);
        }
        /* ── 余量分配：`+Inf` 最小切深（改前被当成真实值消费）───────────── */
        {
            XnAllowOpts allow;
            memset(&allow, 0, sizeof(allow));
            allow.structSize = static_cast<int32_t>(sizeof(XnAllowOpts));
            allow.toolREff = 3.0;
            allow.apMin = kInf;
            int32_t n = 4242;
            XN_CHECK_STATUS_EQ(XnStock_AskAllowance(fx.id, 0u, &allow, nullptr, 0, &n),
                               XN_BAD_PARAM);
            XN_CHECK_EQ(n, 4242);
        }
        /* ── 容差族：非有限弦高公差（改前 `tCam = inf` ⇒ 全部容差判据失效）── */
        {
            XnPrepOpts opts = MakePrepOpts();
            opts.chordTol = kInf;
            XnPrepTol tol;
            memset(&tol, 0, sizeof(tol));
            tol.structSize = static_cast<int32_t>(sizeof(XnPrepTol));
            tol.tCam = -999.0;                       // 哨兵
            XN_CHECK_STATUS_EQ(XnPrep_AskTol(fx.id, 0u, &opts, &tol), XN_BAD_PARAM);
            XN_CHECK_TRUE(BitwiseEqual(tol.tCam, -999.0));
        }
        /* ── 几何准备流水线：非有限缝合容差（改前 `gapTol = inf`）────────── */
        {
            XnPrepOpts opts = MakePrepOpts();
            opts.sewTol = kInf;
            XnPrepReport rep;
            memset(&rep, 0, sizeof(rep));
            rep.structSize = static_cast<int32_t>(sizeof(XnPrepReport));
            rep.tCam = -999.0;                       // 哨兵
            XN_CHECK_STATUS_EQ(XnGeomPrep_Build(fx.id, 0u, nullptr, &opts, &rep),
                               XN_BAD_PARAM);
            XN_CHECK_TRUE(BitwiseEqual(rep.tCam, -999.0));
        }
        XnArena_Destroy(arena);
    }

    /* ══ 判据侧的非有限守卫（D-139 ③ 移交项；W101）══════════════════════════
     *
     * **判据输入逐个查实**（`sJudgeRec` 只读六个量，来源逐个分责）：
     *   ① `XnDefeatOpts.minFeatRadius` / `.apMin` / `.slenderMax` —— **调用方责任**
     *      ⇒ `XN_BAD_PARAM`。**改前缺陷**：`NaN > 0.0` 为假 ⇒ **静默落到"取缺省"
     *      分支**（把调用方的垃圾值换成引擎缺省 = **静默钳制**，违反 AGENTS §3.3
     *      "不自动修正"）；`−Inf` 同理。⇒ 本次把**既有**的 `isfinite` 判据**提到**
     *      「`<= 0` 取默认」语义**之前**（判据与错误码**都是既有的** ⇒ 只补漏、
     *      不改判据，D-102 ①）。
     *   ② `XnDefeatOpts.toolREff` —— **调用方责任** ⇒ `XN_BAD_PARAM`；既有守卫
     *      （`!isfinite || <= 0`）**原样保留**（D-102 ①）⇒ 处置 = `PRE-EXISTING`。
     *   ③ `rec->size` / `tolEff` —— **几何责任** ⇒ `XN_PREP_FAULT`（用既有段码，
     *      未自造枚举值）。**无 XK 构型下不可达**（几何入口诚实降级为
     *      `XN_NOT_IMPLEMENTED`）⇒ 本段**未验证**，如实登记（报告的待裁项）。
     *
     * **为什么这些断言与几何内核在否无关**：opts 侧守卫在 `sResolveOpts` 里，而
     * `sResolveOpts` 在 `sResolveTolEff`（唯一的 XK 依赖点）**之前**调用 ⇒ 出厂
     * 构型 `-DXN_WITH_XK=OFF` 也受保护（AGENTS.md §3.4 诚实桩原则）。
     *
     * **哨兵**：句柄出参用**不可能**被正常写出的位模式 `0x10000000030`；失败时
     * 它必须**逐字节未改写**（AGENTS.md §3.3"失败路径不改写调用方出参"）。
     * **另测"无分配"**：守卫置于建实体之前 ⇒ 失败后实体表用量**零增长**。
     */
    {
        const double kInf = std::numeric_limits<double>::infinity();
        const double kNan = std::numeric_limits<double>::quiet_NaN();
        const XnHandle handleSentinel = static_cast<XnHandle>(0x10000000030ull);

        /* 实体表存活实体数（只读；用于证明"守卫在分配之前"） */
        auto entityCount = [&fx]() -> int64_t {
            XnStoreUsage u;
            memset(&u, 0, sizeof(u));
            u.structSize = static_cast<int32_t>(sizeof(XnStoreUsage));
            if (XnContext_Stats(fx.ctx, &u) != XN_OK) {
                return int64_t(-1);
            }
            return u.nEntities;
        };

        /* ── ① `minFeatRadius = NaN`：改前**静默取 `toolREff`**（静默钳制）─── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.minFeatRadius = kNan;
            XnHandle out = handleSentinel;
            const int64_t before = entityCount();
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);          // 句柄出参哨兵未被改写
            XN_CHECK_EQ(entityCount(), before);        // 守卫在分配之前 ⇒ 实体数零增长
        }
        /* ── ② `minFeatRadius = −Inf`：改前**静默取 `toolREff`** ───────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.minFeatRadius = -kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ③ `minFeatRadius = +Inf`：既有守卫（`> 0` 分支内）原样保留 ───── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.minFeatRadius = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ④ `apMin = NaN`：改前**静默取引擎默认 0.5mm** ─────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.apMin = kNan;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑤ `apMin = −Inf`：改前**静默取引擎默认** ─────────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.apMin = -kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑥ `apMin = +Inf`：既有守卫原样保留 ───────────────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.apMin = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑦ `slenderMax = NaN`：改前**静默取默认 5** ────────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.slenderMax = kNan;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑧ `slenderMax = −Inf`：改前**静默取默认** ─────────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.slenderMax = -kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑨ `slenderMax = +Inf`：既有守卫原样保留 ───────────────────────── */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.slenderMax = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* ── ⑩ `toolREff = NaN / ±Inf`：既有守卫（`!isfinite || <= 0`）原样保留 ─ */
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.toolREff = kNan;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.toolREff = kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        {
            XnDefeatOpts bad = MakeDefeatOpts();
            bad.toolREff = -kInf;
            XnHandle out = handleSentinel;
            XN_CHECK_STATUS_EQ(XnDefeat_Analyze(fx.id, body, &bad, &out, nullptr), XN_BAD_PARAM);
            XN_CHECK_EQ(out, handleSentinel);
        }
        /* **几何路径是否真的执行**（D-144）：XK=OFF ⇒ 几何入口诚实降级
         * （`XN_NOT_IMPLEMENTED`）⇒ 判据侧**不可达**；XK=ON ⇒ 几何路径**真的执行**
         * ⇒ 判据侧**可达**。⇒ 下面的披露文字按**实际状态**给，不写死构型。 */
        bool geoPathLive = false;

        /* ── ⑪ **反向判据**：有限但越界**不拒**（`<= 0` = 取默认是合法语义）──
         *     判别口径：与"全合法基线"**行为逐位相同**（同一状态码、句柄同样
         *     未被改写）⇒ 证明本批**只判非有限**、没有越权加值域判据
         *     （D-94 的 `NA` 口径：不读 ⇒ 不判；不做过度校验）。
         *     `minFeatRadius = −1` ⇒ 生效值 = `toolREff`（同基线的 0）；
         *     `apMin = 0` ⇒ 生效值 = 引擎默认（同基线）；`slenderMax = −2`
         *     ⇒ 生效值 = 默认 5（同基线）⇒ 生效判据**逐位相同**。 */
        {
            XnDefeatOpts legal = MakeDefeatOpts();
            XnHandle outLegal = handleSentinel;
            const XnStatus stLegal = XnDefeat_Analyze(fx.id, body, &legal, &outLegal, nullptr);
            geoPathLive = (stLegal != XN_NOT_IMPLEMENTED);

            XnDefeatOpts edge = MakeDefeatOpts();
            edge.minFeatRadius = -1.0;                  // <= 0 ⇒ 取 toolREff
            edge.apMin = 0.0;                           // <= 0 ⇒ 取引擎默认
            edge.slenderMax = -2.0;                     // <= 0 ⇒ 取默认 5
            XnHandle outEdge = handleSentinel;
            const XnStatus stEdge = XnDefeat_Analyze(fx.id, body, &edge, &outEdge, nullptr);

            XN_CHECK_TRUE(stEdge == stLegal);           // 合法语义 ⇒ 行为与基线逐位相同
            XN_CHECK_TRUE(outEdge == outLegal);         // 句柄出参同样未被改写
            /* **"不得越权拒合法值"必须写成构型无关的形式**（D-144）：本用例的
             * `body` 是**裸实体**（非 XK 体）⇒ ① XK=OFF 构型下几何入口**诚实降级**
             * ⇒ 基线返回 `XN_NOT_IMPLEMENTED`；② XK=ON 构型下几何路径**真的执行**
             * ⇒ 裸实体**解不回 XK 体** ⇒ 基线返回 `XN_BAD_PARAM`（**几何/句柄责任**，
             * 与参数无关）。⇒ "边值调用 ≠ XN_BAD_PARAM"这条**绝对断言在 XK=ON
             * 构型下不成立**（它把"几何原因被拒"误判成"参数越权被拒"）。
             * ⇒ 正确判据：**只有当基线本身不是被参数拒绝时**，边值调用才不得是
             * `XN_BAD_PARAM`（否则参数守卫就真的越权拒了合法值）⇒ **构型无关**，
             * 且**判别力不变**（若参数守卫回归为越权拒 ⇒ 基线 OK 而边值 BAD_PARAM
             * ⇒ 本断言立刻转红）。 */
            XN_CHECK_TRUE(stEdge != XN_BAD_PARAM || stLegal == XN_BAD_PARAM);
        }
        /* **披露也要按实际构型说话**（D-144）：几何侧守卫（`rec->size` / `tolEff`
         * ⇒ XN_PREP_FAULT）**只在几何路径真的执行时才可达**——XK=OFF 构型下几何
         * 入口**诚实降级**（`XN_NOT_IMPLEMENTED`）⇒ **未验证**；XK=ON 构型下几何
         * 路径**真的执行** ⇒ 该守卫**在位且可达**（但本用例的 `body` 是裸实体 ⇒
         * 解不回 XK 体 ⇒ 判据侧未被真正触发 ⇒ 仍标注"未触发"）。⇒ 说明文字按
         * **实际状态**给，不写死某个构型的结论。 */
        if (!geoPathLive) {
            XN_NOTE("几何侧守卫（`rec->size` / `tolEff` ⇒ XN_PREP_FAULT）在本构型"
                    "**不可达**（几何入口诚实降级为 XN_NOT_IMPLEMENTED）⇒ 未验证。");
        } else {
            XN_NOTE("几何侧守卫（`rec->size` / `tolEff` ⇒ XN_PREP_FAULT）在本构型"
                    "**可达**（几何路径真的执行）；但本用例的 `body` 是裸实体 ⇒ 解不回"
                    " XK 体 ⇒ 判据侧**未被触发** ⇒ 该守卫的触发路径仍**未验证**。");
        }
    }

    /* ── 几何运算面（L4 运算面）的**失败契约**：参数非法 ⇒ `XN_BAD_PARAM`，且
     *     **出参逐字节未改写**（17 篇 §3.1）────────────────────────────────
     * 这批断言**两构型同结论**（纯值守卫在诚实桩**之前**⇒ 与几何内核在否无关）。 */
    {
        XnVec3 bbMin;
        XnVec3 bbMax;
        memset(&bbMin, 0x5A, sizeof(bbMin));
        memset(&bbMax, 0x5A, sizeof(bbMax));
        XnVec3 bbMinBefore;
        XnVec3 bbMaxBefore;
        memcpy(&bbMinBefore, &bbMin, sizeof(bbMin));
        memcpy(&bbMaxBefore, &bbMax, sizeof(bbMax));
        /* 空出参 ⇒ `XN_BAD_PARAM`，且**不碰**另一个出参 */
        XN_CHECK_STATUS_EQ(XnGeomOps_AskBodyBox(fx.id, body, nullptr, &bbMax), XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&bbMax, &bbMaxBefore, sizeof(bbMax)) == 0);
        /* 非法分区号 ⇒ `XN_BAD_PARAM`（分区号是**纯值**判据，不依赖几何） */
        XN_CHECK_STATUS_EQ(XnGeomOps_AskBodyBox(-1, body, &bbMin, &bbMax), XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&bbMin, &bbMinBefore, sizeof(bbMin)) == 0);
        XN_CHECK_TRUE(memcmp(&bbMax, &bbMaxBefore, sizeof(bbMax)) == 0);

        /* 结构体版本不符 ⇒ `XN_BAD_PARAM`（版本化打头的意义：不符就不认） */
        XnGeomOpsCut cut;
        memset(&cut, 0, sizeof(cut));
        cut.structSize = static_cast<int32_t>(sizeof(XnGeomOpsCut)) + 1;
        cut.removedVol = 12345.0;                      // 哨兵
        XnGeomOpsCut cutBefore;
        memcpy(&cutBefore, &cut, sizeof(cut));
        XnVec3 path[1];
        memset(path, 0, sizeof(path));
        XN_CHECK_STATUS_EQ(XnGeomOps_CutByToolpath(fx.id, body, path, 1, 3.0, &cut),
                           XN_BAD_PARAM);
        XN_CHECK_TRUE(memcmp(&cut, &cutBefore, sizeof(cut)) == 0);

        /* 非有限浮点入参 ⇒ `XN_BAD_PARAM`（D-94 第三类浮点入参：不静默放行） */
        XnGeomOpsFrame frame;
        memset(&frame, 0, sizeof(frame));
        frame.structSize = static_cast<int32_t>(sizeof(XnGeomOpsFrame));
        frame.normal.z = 1.0;
        XnGeomOpsContour src;
        memset(&src, 0, sizeof(src));
        src.structSize = static_cast<int32_t>(sizeof(XnGeomOpsContour));
        XnGeomOpsPoly polyOut[2];
        memset(polyOut, 0x5A, sizeof(polyOut));
        XnGeomOpsPoly polyOutBefore[2];
        memcpy(polyOutBefore, polyOut, sizeof(polyOut));
        int32_t nPoly = 4242;                          // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_OffsetContour(&frame, &src, 1, 1.0 / 0.0,
                                                    polyOut, 2, &nPoly),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(nPoly, 4242);
        XN_CHECK_TRUE(memcmp(polyOut, polyOutBefore, sizeof(polyOut)) == 0);

        /* 非法操作码（`XN_GEOPS_POP_NONE` = "未指定"）⇒ `XN_BAD_PARAM` */
        XnGeomOpsPoly a;
        memset(&a, 0, sizeof(a));
        a.structSize = static_cast<int32_t>(sizeof(XnGeomOpsPoly));
        XnGeomOpsPoly b;
        memset(&b, 0, sizeof(b));
        b.structSize = static_cast<int32_t>(sizeof(XnGeomOpsPoly));
        nPoly = 4242;                                  // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_CombineContours(&frame, &a, &b,
                                                      XN_GEOPS_POP_NONE, polyOut, 2, &nPoly),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(nPoly, 4242);
        XN_CHECK_TRUE(memcmp(polyOut, polyOutBefore, sizeof(polyOut)) == 0);

        /* 非法容差（负值）⇒ `XN_BAD_PARAM` */
        XnVec3 p;
        memset(&p, 0, sizeof(p));
        XnGeomOpsClass cls = XN_GEOPS_CLASS_ON;         // 哨兵
        XN_CHECK_STATUS_EQ(XnGeomOps_ClassifyPoint(fx.id, body, p, -1.0, &cls),
                           XN_BAD_PARAM);
        XN_CHECK_EQ(static_cast<int32_t>(cls),
                    static_cast<int32_t>(XN_GEOPS_CLASS_ON));

        /* ⚠️ **`XN_OVERFLOW` 路径在本波**不可达**（如实登记，不写成"已覆盖"）——
         * 本波的 8 个原语里，两个两段式入口（P2 / P3 / P4 / P5）**全部是诚实桩**
         * ⇒ 无从知道"需求数" ⇒ 一律返回 `XN_NOT_IMPLEMENTED` 且**不写** `*n`
         * （写 0 会与"结果为空"混淆）。
         * ⇒ "两段式失败契约 ⇒ `XN_OVERFLOW` 必须写出需求数"这条**契约**已写在
         * `include/XN/GeomPrep/GeomOps.h` 的各 `@retval` 里，但**本波无实现**
         * ⇒ 其**运行期行为未验证**。层级的两段式溢出行为（`XN_OVERFLOW` + 写
         * 需求数）由既有入口 `XnDefeat_AskRecs` 覆盖（见上）⇒ 约定本身是活的。 */
        XN_NOTE("几何运算面（GeomOps）两段式入口的 `XN_OVERFLOW`（写需求数）路径"
                "在本波**不可达**（P2–P8 全为诚实桩 ⇒ 无从知道需求数 ⇒ 返回 "
                "XN_NOT_IMPLEMENTED 且不写 `*n`）⇒ 该条**契约**已冻结（公共头的 "
                "@retval），其**运行期行为未验证**；层级两段式的溢出行为由 "
                "`XnDefeat_AskRecs` 覆盖。");
    }

    TeardownPartition(&fx);
}

// ── L4-④ 默认值与纯值簿记：默认选项的唯一出处与确定性 ──────────────────────
XN_TEST(Unit, GeomPrepDefaults)
{
    /* ── 默认选项：字段各有唯一出处（分界角 15°、最小面面积 0.5mm²）────── */
    XnPrepOpts opts;
    memset(&opts, 0, sizeof(opts));
    XN_CHECK_STATUS(XnPrep_AskDefaults(&opts));
    XN_CHECK_EQ(opts.structSize, static_cast<int32_t>(sizeof(XnPrepOpts)));
    XN_CHECK_EQ(opts.doCheckStock, 1);
    XN_CHECK_EQ(opts.doMerge, 1);
    XN_CHECK_EQ(opts.doDefeature, 1);
    XN_CHECK_EQ(opts.doTessellate, 0);
    XN_CHECK_EQ(opts.keepLog, 0);
    XN_CHECK_NEAR(opts.baseAngleDeg, 15.0, 0.0, "默认分界角取 15 度（04 篇 §4.1）");
    XN_CHECK_NEAR(opts.minFaceArea, 0.5, 0.0, "默认最小面面积取 0.5mm²（04 篇 §4.1）");
    XN_CHECK_NEAR(opts.sewTol, 0.0, 0.0, "缝合容差默认交给 XK 有效容差");
    XN_CHECK_NEAR(opts.mergeTol, 0.0, 0.0, "合并容差默认继承缝合容差");
    XN_CHECK_NEAR(opts.chordTol, 0.0, 0.0, "弦高公差默认继承合成公差");
    XN_CHECK_TRUE(opts.arena == nullptr);

    /* ── 确定性：两次取默认，逐字段相同 ──────────────────────────────── */
    XnPrepOpts again;
    memset(&again, 0, sizeof(again));
    XN_CHECK_STATUS(XnPrep_AskDefaults(&again));
    XN_CHECK_EQ(again.structSize, opts.structSize);
    XN_CHECK_EQ(again.doCheckStock, opts.doCheckStock);
    XN_CHECK_EQ(again.doMerge, opts.doMerge);
    XN_CHECK_EQ(again.doDefeature, opts.doDefeature);
    XN_CHECK_EQ(again.doTessellate, opts.doTessellate);
    XN_CHECK_EQ(again.keepLog, opts.keepLog);
    XN_CHECK_NEAR(again.baseAngleDeg, opts.baseAngleDeg, 0.0, "默认分界角两次相同");
    XN_CHECK_NEAR(again.minFaceArea, opts.minFaceArea, 0.0, "默认最小面面积两次相同");
    XN_CHECK_NEAR(again.sewTol, opts.sewTol, 0.0, "默认缝合容差两次相同");
    XN_CHECK_NEAR(again.mergeTol, opts.mergeTol, 0.0, "默认合并容差两次相同");
    XN_CHECK_NEAR(again.chordTol, opts.chordTol, 0.0, "默认弦高公差两次相同");
    XN_CHECK_TRUE(again.arena == opts.arena);

    /* ── 取默认是"就地写满"：调用方事先塞进去的值必须被覆盖 ──────────── */
    XnPrepOpts dirty;
    memset(&dirty, 0, sizeof(dirty));
    dirty.structSize = static_cast<int32_t>(sizeof(XnPrepOpts)) + 1;
    dirty.baseAngleDeg = 99.0;
    dirty.minFaceArea = 99.0;
    dirty.doTessellate = 1;
    XN_CHECK_STATUS(XnPrep_AskDefaults(&dirty));
    XN_CHECK_EQ(dirty.structSize, static_cast<int32_t>(sizeof(XnPrepOpts)));
    XN_CHECK_NEAR(dirty.baseAngleDeg, 15.0, 0.0, "取默认覆盖调用方塞入的分界角");
    XN_CHECK_NEAR(dirty.minFaceArea, 0.5, 0.0, "取默认覆盖调用方塞入的面积阈");
    XN_CHECK_EQ(dirty.doTessellate, 0);

    /* ── 毛坯校验的"原因通道"：`fault` 可空时入口仍可用 ───────────────── */
    XnStock block = MakeBlock(10.0, 20.0, 30.0);
    XN_CHECK_STATUS(XnStock_Validate(&block, nullptr));
    XnStock bad = MakeBlock(0.0, 20.0, 30.0);
    XN_CHECK_STATUS_EQ(XnStock_Validate(&bad, nullptr), XN_PREP_FAULT);
}
