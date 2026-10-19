/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestStrategy.cpp
 *  模块:   tests / Unit（L2 单元层）/ strategy（L6 策略注册表与统一入口）
 *  职责:   对 src/Strategy/Strategy.cpp 的注册表与统一入口做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **注册表是引擎级共享的唯一映射**（`Strategy.cpp` 文件头）：策略键的
 *      不可变性是全局不变量——若注册表按分区存放，同一个键可在两个分区各注册
 *      一次，存档里的策略键便指向两份不同的实现，这正是 `XN_OVERFLOW` 要防的事。
 *
 *      **同名键不覆盖**是本层最要紧的一条：静默覆盖会让已存档的工艺指向错误
 *      的实现，而存档里没有任何版本标记能让调用方察觉。故本文件显式断言
 *      "重复登记 ⇒ XN_OVERFLOW **且**原登记的句柄不变"。
 *
 *      **统一入口只认"登记时声明的布局"**：`opts` 的首字段 `structSize` 必须
 *      等于登记时的 `optsSize`，不等即 `XN_BAD_PARAM`——不做静默重解释。传错
 *      布局若被默许，读到的就是别人的字段，且**不会产生任何错误码**。
 *
 *      **几何未接入时的诚实桩**（`XN_WITH_XK=OFF`）：凡必须做真实几何运算才能
 *      出刀路的族，统一入口一律返回 `XN_NOT_IMPLEMENTED`，**绝不**用假坐标
 *      产出"看起来像刀路"的结果。故本文件断言"11 个族无一能产出刀路，
 *      且失败路径不改写 `*out`"——这正是 AGENTS.md §3.4 诚实桩原则的可执行形式。
 *
 *      **宿主选项块的容量必须容得下该族声明的 `optsSize`**（W41 修订）：
 *      `opts` 是**宿主给的裸块**，族的实现按契约读**自己结构体的字段**
 *      （`structSize == optsSize` 只证明"布局对得上"，不证明"块够大"）。宿主
 *      给的块若小于 `optsSize`，族读字段时就会**跑出块外**——实测（ASan）：
 *      `stack-buffer-overflow READ of size 4` @
 *      `src/Strategy/families/Parallel.cpp:362`（`dirMode`，offset 84，
 *      而宿主块只有 64 字节 ⇒ 越界 20 字节）。无 ASan 时读到的是**栈上残值**
 *      ⇒ 同一输入的返回码随栈内容漂移（P6 确定性被破坏）。
 *      ⇒ 本文件的宿主块按**最大族**定容（`kOptsBufBytes`），并**逐族断言**
 *        `desc.optsSize <= 容量`：新增族变大时**当场**判红，而不是等 ASan 报警。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、XN/Core/Handle.h、
 *           XN/Core/Mem.h、XN/Strategy/ 下的 11 个族契约头 + 注册表 + 通用参数
 *  导出:   用例 Unit.StrategyRegistryAllFamilies /
 *          Unit.StrategyDuplicateRegister / Unit.StrategyRunLayoutGuard
 *  不变量: 11 个内建策略键全部可查；同名键不覆盖；失败路径不改写 `*out`
 *  线程:   单线程（测试工具）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-20  rev1  初版（W27 测试组：L6 策略注册表与统一入口的行为断言）
 *      2026-10-20  rev2  W41：修**宿主选项块欠容量**导致的栈越界读
 *                    （`optsBuf` 64 → 128 字节 + 逐族断言 `optsSize <= 容量`）
 *============================================================================*/
#include "XN/Core/Handle.h"
#include "XN/Core/Mem.h"
#include "XN/Core/Status.h"
#include "XN/Strategy/Common.h"
#include "XN/Strategy/Contour.h"
#include "XN/Strategy/Flowline.h"
#include "XN/Strategy/HSM.h"
#include "XN/Strategy/MultiAxis.h"
#include "XN/Strategy/Parallel.h"
#include "XN/Strategy/Pocket.h"
#include "XN/Strategy/Rest.h"
#include "XN/Strategy/Spiral.h"
#include "XN/Strategy/Strategy.h"
#include "XN/Strategy/Swarf.h"
#include "XN/Strategy/Trochoid.h"
#include "XN/Strategy/ZLevel.h"

#include <string.h>

#include "Framework/Assert.h"
#include "Framework/Runner.h"

namespace {

/// 一条内建策略的登记事实：键 / 族。
struct XnStratRow
{
    const char*   key;    ///< 策略键（与族契约头一致）
    XnStratFamily family; ///< 族归属（与族契约头一致）
};

/// 11 个内建族（与 `src/Strategy/Strategy.cpp` 的 `s_impls` 一一对应）。
const XnStratRow kBuiltins[] = {
    { XN_STRAT_KEY_ZLEVEL,    XN_STRAT_FAMILY_ZLEVEL    },
    { XN_STRAT_KEY_PARALLEL,  XN_STRAT_FAMILY_PARALLEL  },
    { XN_STRAT_KEY_POCKET,    XN_STRAT_FAMILY_POCKET    },
    { XN_STRAT_KEY_TROCHOID,  XN_STRAT_FAMILY_TROCHOID  },
    { XN_STRAT_KEY_SWARF,     XN_STRAT_FAMILY_SWARF     },
    { XN_STRAT_KEY_SPIRAL,    XN_STRAT_FAMILY_SPIRAL    },
    { XN_STRAT_KEY_CONTOUR,   XN_STRAT_FAMILY_CONTOUR   },
    { XN_STRAT_KEY_FLOWLINE,  XN_STRAT_FAMILY_FLOWLINE  },
    { XN_STRAT_KEY_REST,      XN_STRAT_FAMILY_REST      },
    { XN_STRAT_KEY_MULTIAXIS, XN_STRAT_FAMILY_MULTIAXIS },
    { XN_STRAT_KEY_HSM,       XN_STRAT_FAMILY_HSM       },
};

/// 内建族条数（冻结事实：11 族）。
constexpr long long kBuiltinCount =
    static_cast<long long>(sizeof(kBuiltins) / sizeof(kBuiltins[0]));

/// 哨兵句柄：用于证明失败路径**不改写**调用方出参。
constexpr XnHandle kHandleSentinel = static_cast<XnHandle>(-1);

/// 宿主选项块（`opts`）的**容量下界**（字节）。
///
/// 族的实现按契约读**自己结构体**的字段：`structSize == optsSize` 只证明"**布局**对
/// 得上"，**不证明"块够大"**——宿主给的块若小于该族的 `optsSize`，族读字段时就会
/// **跑出块外**。ASan 实测：`stack-buffer-overflow READ of size 4` @
/// `src/Strategy/families/Parallel.cpp:362`（读 `dirMode`，offset 84，而宿主块只有
/// 64 字节 ⇒ 越界 20 字节）。**无 ASan 时读到的是栈上残值** ⇒ 同一输入的返回码随栈
/// 内容漂移（P6 确定性被破坏）。
///
/// 取 128 字节：11 个族当前最大 `optsSize` = 96（`XnParallelStratOpts`），留 32 字节
/// 余量；**新增族变大时由逐族断言当场判红**，而不是等 ASan 偶然抓到。
constexpr int32_t kOptsBufBytes = 128;

/// 构造一个"结构上有效"的句柄（`XnHandle_Valid` 只做结构检查，不查实体表）。
/// @note `XnStrategy_Run` 在分派前只校验 `op` 的**结构**有效性，不解引用它
///       （几何未接入 ⇒ 族实现不解引用 op），故此合成句柄足够。
XnHandle MakeStructurallyValidHandle()
{
    return XN_MAKE_HANDLE(0, 1, 1);
}

/// 判定状态码是否是**已登记的真实错误码**。
/// @note 用 L0 的查表入口 `XnStatus_Text` 反查：未登记码返回哨兵串
///       `XN_UNKNOWN`。故本判据等价于"这个码在错误码表里查得到"。
///       之所以用"是否登记"而不是"属于哪一段的白名单"：族可能因**参数校验**
///       （BAD_PARAM）、**前置条件**（STRAT_FAULT）、**数学判据**
///       （MATH_SELF_INTERSECT / MATH_DEGENERATE）、**工艺判据**
///       （STRAT_EMPTY_REGION / UNREACHABLE / TOL_NOT_MET / GOUGE_PREDICT）、
///       **容量**（OVERFLOW）或**诚实桩**（NOT_IMPLEMENTED）失败——白名单会随
///       新族新判据不断扩张而脆断；"必须已登记"才是稳定且有意义的约束
///       （未登记码在日志里静默消失，是 `Status.cpp` 文件头所述的失败模式）。
bool IsRegisteredStatus(XnStatus st)
{
    return strcmp(XnStatus_Text(st), "XN_UNKNOWN") != 0;
}

} // namespace

// ── 注册表：11 族全部接线，且键 / 族 / 参数表三者自洽 ─────────────────────
XN_TEST(Unit, StrategyRegistryAllFamilies)
{
    XN_CHECK_EQ(kBuiltinCount, 11);

    for (long long i = 0; i < kBuiltinCount; ++i) {
        XnHandle h = XN_HANDLE_NULL;

        /* 按键可查。防的回归：某个族忘了登记 ⇒ 上层按名创建时才发现。 */
        XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));
        XN_CHECK_TRUE(XnHandle_Valid(h) != 0);

        /* 描述符自洽：键与族必须与族契约头一致。
         * 防的回归：注册表里的族归属与族自身的描述不符 ⇒ 分派到错误的族实现
         * （`Strategy.cpp` 的 `impl->family != d.family` 判据能挡住，但那是运行期
         * 才发现；此处是创建期的静态一致性）。 */
        XnStrategyDesc desc;
        memset(&desc, 0, sizeof(desc));
        XN_CHECK_STATUS(XnStrategy_AskDesc(h, &desc));
        XN_CHECK_EQ(strcmp(desc.key, kBuiltins[i].key), 0);
        XN_CHECK_EQ(static_cast<long long>(desc.family),
                    static_cast<long long>(kBuiltins[i].family));
        XN_CHECK_TRUE(desc.optsSize > 0);
        XN_CHECK_TRUE(desc.version > 0);

        /* 参数表：条数为正、选项大小与描述符一致、表以 name == NULL 结尾。
         * 防的回归：参数表少一个 NULL 终止项 ⇒ 读表时越界。 */
        const XnParamDesc* params = nullptr;
        int32_t nParams = 0;
        int32_t optsSize = 0;
        XN_CHECK_STATUS(XnStrategy_AskParams(h, &params, &nParams, &optsSize));
        XN_CHECK_TRUE(params != nullptr);
        XN_CHECK_TRUE(nParams > 0);
        XN_CHECK_EQ(optsSize, desc.optsSize);

        /* 每个参数的 offset 必须落在宿主选项结构体范围内
         * （否则模板/批处理的参数绑定会写到结构体之外）。 */
        for (int32_t k = 0; k < nParams; ++k) {
            XN_CHECK_TRUE(params[k].name != nullptr);
            XN_CHECK_TRUE(params[k].offset >= 0);
            XN_CHECK_TRUE(params[k].offset < optsSize);
        }
        XN_CHECK_TRUE(params[nParams].name == nullptr);
    }

    /* 未登记的键：策略段失败（调用方须能区分"没登记"与"查错了名字"）。 */
    XnHandle missing = XN_HANDLE_NULL;
    XN_CHECK_STATUS_EQ(XnStrategy_Find("w27_no_such_strategy", &missing), XN_STRAT_FAULT);
    XN_CHECK_EQ(missing, XN_HANDLE_NULL);

    /* 空键 / 非法键：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStrategy_Find("", &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find(nullptr, &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find("has space", &missing), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Find("w27_key", nullptr), XN_BAD_PARAM);
}

// ── 同名重复登记 ⇒ XN_OVERFLOW，且**原登记不被覆盖** ──────────────────────
XN_TEST(Unit, StrategyDuplicateRegister)
{
    XnHandle original = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &original));

    /* 构造一个"键与内建族同名、其它字段合法"的描述符。 */
    static const XnParamDesc kDummyParams[] = {
        { "w27_dummy", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "W27 探针参数" },
        { nullptr, XN_PARAM_DOUBLE, 0, 0.0, 0.0, 0.0, 0, nullptr, nullptr }
    };
    XnStrategyDesc dup;
    memset(&dup, 0, sizeof(dup));
    dup.key = XN_STRAT_KEY_ZLEVEL;
    dup.name = "W27 重复登记探针";
    dup.family = XN_STRAT_FAMILY_ZLEVEL;
    dup.version = 1u;
    dup.optsSize = static_cast<int32_t>(sizeof(kDummyParams));
    dup.params = kDummyParams;
    dup.nParams = 1;
    dup.prereq = nullptr;

    /* 同名登记：溢出（**不覆盖**）。 */
    XnHandle h = kHandleSentinel;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &dup, &h), XN_OVERFLOW);
    XN_CHECK_EQ(h, kHandleSentinel);

    /* **原登记未被覆盖**：再查一次，句柄必须与原来完全相同。
     * 防的回归：同名登记改为"静默覆盖" ⇒ 已存档的工艺指向错误的实现，
     * 而存档里没有任何版本标记能让调用方察觉。 */
    XnHandle after = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &after));
    XN_CHECK_EQ(after, original);

    /* 新键可以登记成功，并立即可查（证明上面的 OVERFLOW 不是"注册功能坏了"）。 */
    XnStrategyDesc fresh = dup;
    fresh.key = "w27_fresh_strategy";
    fresh.name = "W27 新登记探针";
    XnHandle freshH = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Register(0, &fresh, &freshH));
    XN_CHECK_TRUE(XnHandle_Valid(freshH) != 0);
    XnHandle foundFresh = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find("w27_fresh_strategy", &foundFresh));
    XN_CHECK_EQ(foundFresh, freshH);

    /* 非法描述符：参数非法。 */
    XnHandle bad = kHandleSentinel;
    XnStrategyDesc invalid = dup;
    invalid.key = "w27_invalid_key";
    invalid.optsSize = 0;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);
    XN_CHECK_EQ(bad, kHandleSentinel);

    invalid = dup;
    invalid.key = "";                       // 空键
    invalid.optsSize = 16;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    invalid = dup;
    invalid.key = "w27 bad key";            // 键含空白
    invalid.optsSize = 16;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    invalid = dup;
    invalid.key = "w27_offset_key";
    invalid.optsSize = 16;
    XnParamDesc offsetParams[2];
    memcpy(offsetParams, kDummyParams, sizeof(offsetParams));
    offsetParams[0].offset = 16;         // offset 越界（须落在 optsSize 内）
    invalid.params = offsetParams;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);

    /* 参数表未以 NULL 结尾：参数非法（表越界读）。
     * ⚠️ 判据读的是 `params[nParams]`——故测试表**必须**有 nParams+1 项，
     *    否则校验本身就越界读（那会把"测试写坏了"误报成"实现放行了坏描述符"）。
     *    这里给 3 项、声明 2 项：终止位落在第 2 项上且非 NULL ⇒ 缺终止项。 */
    static const XnParamDesc kUnterminated[] = {
        { "w27_a", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "a" },
        { "w27_b", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "b" },
        { "w27_c", XN_PARAM_DOUBLE, 0, 0.0, 1.0, 0.0, 0, "mm", "c" }
    };
    invalid = dup;
    invalid.key = "w27_unterminated_key";
    invalid.optsSize = 16;
    invalid.params = kUnterminated;
    invalid.nParams = 2;
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &invalid, &bad), XN_BAD_PARAM);
    XN_CHECK_EQ(bad, kHandleSentinel);

    /* 空指针：参数非法。 */
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, nullptr, &bad), XN_BAD_PARAM);
    XN_CHECK_STATUS_EQ(XnStrategy_Register(0, &fresh, nullptr), XN_BAD_PARAM);
}

// ── 统一入口：布局自证 + 诚实桩 + 失败不改写出参 ──────────────────────────
XN_TEST(Unit, StrategyRunLayoutGuard)
{
    XnArena* arena = nullptr;
    XN_CHECK_STATUS(XnArena_Create(&arena, nullptr));

    XnStratCommon common;
    XN_CHECK_STATUS(XnStratCommon_Default(&common));

    const XnHandle op = MakeStructurallyValidHandle();

    for (long long i = 0; i < kBuiltinCount; ++i) {
        XnHandle h = XN_HANDLE_NULL;
        XN_CHECK_STATUS(XnStrategy_Find(kBuiltins[i].key, &h));

        XnStrategyDesc desc;
        memset(&desc, 0, sizeof(desc));
        XN_CHECK_STATUS(XnStrategy_AskDesc(h, &desc));

        /* 布局自证：opts 首字段 structSize 必须等于登记时的 optsSize。
         * 防的回归：统一入口不再校验布局 ⇒ 传错布局时读到的是别人的字段，
         * 且**不产生任何错误码**（静默的数据错位）。 */
        alignas(8) unsigned char optsBuf[kOptsBufBytes];
        memset(optsBuf, 0, sizeof(optsBuf));
        /* 块容量必须容得下该族声明的 `optsSize`——否则族读字段会跑出块外（越界读）。
         * **逐族断言**：新增族变大时**当场**判红，而不是等 ASan 偶然抓到。 */
        XN_CHECK_TRUE(desc.optsSize <= kOptsBufBytes);
        const int32_t wrongSize = desc.optsSize + 1;
        memcpy(optsBuf, &wrongSize, sizeof(wrongSize));

        XnToolpath* tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 句柄悬空：世代/分区不匹配 ⇒ 不得当成"已注册"继续跑。 */
        XnHandle stale = h ^ static_cast<XnHandle>(0x1000000);
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, stale, op, &common, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_STALE_HANDLE);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 空指针：参数非法。 */
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, nullptr, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, nullptr, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                          nullptr),
                            XN_BAD_PARAM);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, XN_HANDLE_NULL, &common, optsBuf, arena,
                                          nullptr, &tpOut),
                            XN_BAD_PARAM);

        /* 通用参数的 structSize 不符 ⇒ 参数非法。 */
        XnStratCommon badCommon = common;
        badCommon.structSize = static_cast<int32_t>(sizeof(XnStratCommon)) + 1;
        int32_t wrongSizeBuf = desc.optsSize;
        memcpy(optsBuf, &wrongSizeBuf, sizeof(wrongSizeBuf));
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        XN_CHECK_STATUS_EQ(XnStrategy_Run(0, h, op, &badCommon, optsBuf, arena, nullptr,
                                          &tpOut),
                            XN_BAD_PARAM);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));

        /* 布局自证通过（structSize 正确）但**参数全零** ⇒ 族必须显式失败，
         * 且返回的是**已登记的真实错误码**，且**不得**产出刀路。
         * 防的回归：族在参数非法时"顺手给一条刀路" ⇒ 上层拿到一条看似正常的
         * 刀路，而它其实与用户要的完全无关（这是 CAM 里最难查的一类缺陷）。 */
        int32_t rightSizeBuf = desc.optsSize;
        memset(optsBuf, 0, sizeof(optsBuf));
        memcpy(optsBuf, &rightSizeBuf, sizeof(rightSizeBuf));
        tpOut = reinterpret_cast<XnToolpath*>(optsBuf);
        const XnStatus stZero = XnStrategy_Run(0, h, op, &common, optsBuf, arena, nullptr,
                                                &tpOut);
        XN_CHECK_TRUE(IsRegisteredStatus(stZero));
        XN_CHECK_TRUE(stZero != XN_OK);
        XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(optsBuf));
    }

    /* **诚实桩专项**（等高铣，参数合法）：几何未接入 ⇒ XN_NOT_IMPLEMENTED，
     * 且**不改写** `*out`。
     * 防的回归：族用假坐标/随机数糊出一份"看起来像刀路"的结果 ⇒ 上层误以为
     * 策略已实现，那比"明确未实现"更坏（AGENTS.md §3.4）。 */
    XnHandle zl = XN_HANDLE_NULL;
    XN_CHECK_STATUS(XnStrategy_Find(XN_STRAT_KEY_ZLEVEL, &zl));
    XnZLevelOpts zlOpts;
    XnZLevel_DefaultOpts(&zlOpts);
    XN_CHECK_EQ(zlOpts.structSize, static_cast<int32_t>(sizeof(XnZLevelOpts)));

    alignas(8) unsigned char tpSentinel[64];
    memset(tpSentinel, 0, sizeof(tpSentinel));
    XnToolpath* tpOut = reinterpret_cast<XnToolpath*>(tpSentinel);
    const XnStatus stZl = XnStrategy_Run(0, zl, op, &common, &zlOpts, arena, nullptr,
                                          &tpOut);
    XN_CHECK_STATUS_EQ(stZl, XN_NOT_IMPLEMENTED);
    XN_CHECK_TRUE(tpOut == reinterpret_cast<XnToolpath*>(tpSentinel));

    XnArena_Destroy(arena);
}
