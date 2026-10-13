/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   Runner.h
 *  模块:   tests（16 篇 §3 测试基础设施）/ Framework（自研测试运行器）
 *  职责:   用例自注册、清单交叉校验、过滤执行与带口径说明的汇总输出
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **自注册 + 声明清单双向交叉校验**：用例用 `XN_TEST` 自注册（免去中心表
 *      漏登记），而 `TestMain.cpp` 另有一份**声明清单**。Runner 在启动时核对
 *      "声明的每条用例都已注册、注册的每条用例都已声明"。这一步堵的是本仓
 *      已知的一类真实缺陷——母版 XK 的 `CMakeLists.txt` 明确写着"本仓不用 glob，
 *      漏登记即永不编译"：一个 `.cpp` 没被登记进 CMakeLists 时，它的用例会
 *      **静默消失**且没有任何报错，测试仍全绿。有了交叉校验，漏登记变成启动
 *      期的硬失败。
 *
 *      **汇总行必须写明统计口径**（14 篇 §4）：历史上出现过与实测不一致的数字被
 *      反复订正，根因是"套件级求和"与"含子用例"两种口径混用。本框架**没有参数化
 *      子用例**，故口径是确定的：`cases` = 执行的 `XN_TEST` 注册数，
 *      `asserts` = 各用例执行到的断言条数之和（一条断言调用恰计 1），
 *      `failed` = 其中判定失败的条数（**含 XFAIL 用例内的失败**，不因门禁豁免
 *      而从统计中抹除——抹除会让"断言总数只增不减"这条进度事实源失真）。
 *      另单列 `gate-failed`（使退出码非零的用例数）以区分"断言红"与"门禁红"。
 *
 *      **零用例即失败**：注册表为空时退出码非零。"空跑即绿"是最难发现的假绿形态
 *      ——它与"全部通过"在退出码上无法区分。
 *------------------------------------------------------------------------------
 *  依赖:   <cstddef>、<vector>
 *  导出:   XN_TEST、xntest::TestFn / xntest::Registry / xntest::Registrar /
 *          xntest::DeclaredCase、xntest::RunAll
 *  不变量: ① 任一用例判红 ⇒ RunAll 返回非 0；② 注册表为空 ⇒ 返回非 0；
 *          ③ 声明清单与注册表双向完全一致（不一致 ⇒ 返回非 0）
 *  线程:   单线程（用例间顺序执行；并发用例自带同步与超时，另行登记）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：Runner + 清单交叉校验 + 带口径汇总）
 *============================================================================*/
#ifndef XN_TESTS_FRAMEWORK_RUNNER_H
#define XN_TESTS_FRAMEWORK_RUNNER_H

#include <cstddef>
#include <vector>

namespace xntest {

/// 用例函数签名（无参、无返回：失败经断言台账表达，不经返回值）。
using TestFn = void (*)();

/// 注册项：一条 `XN_TEST` 的静态产物。
struct TestCase
{
    const char* suite;  ///< 套件名（`XN_TEST` 第一参数）
    const char* name;   ///< 用例名（`XN_TEST` 第二参数）
    TestFn      fn;     ///< 用例体
};

/// 声明清单项：`TestMain.cpp` 手写，用于与注册表交叉校验。
struct DeclaredCase
{
    const char* suite;
    const char* name;
};

/// 全局注册表（进程内唯一；元素顺序 = 静态初始化顺序 = 链接顺序）。
class Registry
{
public:
    static Registry& Instance();

    /// 登记一条用例（`Registrar` 调用）。
    void Add(const char* suite, const char* name, TestFn fn);

    const std::vector<TestCase>& Cases() const
    {
        return cases_;
    }

private:
    Registry() = default;

    std::vector<TestCase> cases_;
};

/// 静态登记器（`XN_TEST` 展开产物）。
struct Registrar
{
    Registrar(const char* suite, const char* name, TestFn fn)
    {
        Registry::Instance().Add(suite, name, fn);
    }
};

/// 执行全部登记用例。
/// @param declared    声明清单（`TestMain.cpp` 提供）
/// @param nDeclared   声明清单长度
/// @param argc/argv   支持 `--filter <子串>`、`--list`、`--help`
/// @return 0 = 全绿；非 0 = 有用例判红 / 清单不一致 / 无用例执行
int RunAll(const DeclaredCase* declared, std::size_t nDeclared, int argc, char** argv);

} // namespace xntest

/// 声明并登记一条用例。
/// @note 登记对象置于匿名命名空间（内部链接）：不同 `.cpp` 里同名的
///       `XN_TEST(Contract, Foo)` 不会在链接期撞符号。
#define XN_TEST(suite, name)                                                        \
    static void XnTestBody_##suite##_##name(void);                                   \
    namespace {                                                                      \
    const ::xntest::Registrar XnTestReg_##suite##_##name(#suite, #name,               \
                                                         &XnTestBody_##suite##_##name); \
    }                                                                                \
    static void XnTestBody_##suite##_##name(void)

#endif /* XN_TESTS_FRAMEWORK_RUNNER_H */