/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestBenchHarness.cpp
 *  模块:   tests / Unit（L2 单元层）/ bench（G6 性能量具 / harness）
 *  职责:   对 bench harness 的 `xnb::BenchCtx::Note()` 尾字节修复做行为断言
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本用例是 D-272 ⑤ 的常驻回归**：bench harness 此前**只能产出可执行
 *      文件** ⇒ `xn_tests` **链接不到它** ⇒ 「给 `Note()` 写单测」在拆库之前
 *      **根本不可能** ⇒ G-03 先把 harness 拆成库目标 `xn_bench_harness`
 *      （`bench/CMakeLists.txt`），本文件才得以链接它、给那处缺陷钉一条
 *      **常驻**断言（此前它只有一次性的人工核对，**零机器检查**）。
 *
 *      **被钉住的那个缺陷**：旧写法在 UTF-8 边界回退的 `start == end` 分支里
 *      **无条件** 执行 `end -= 1` ⇒ **凡 Note 以 ASCII 结尾就恒吞掉最后一个
 *      字符**（实测 `XN_NOT_IMPLEMENTED` 被显示成 `XN_NOT_IMPLEMENTE`，少一个
 *      `D`）⇒ **量具自述失真**（bench 报告里写的不是它真测到的东西）。
 *      修复口径：**只在末字节确为多字节首字节时回退**（台账 D-272 表）。
 *
 *      **四条断言各自钉一个判据**（逐条对应 G-03 判据②）：
 *      ① **ASCII 结尾不被吞**（`XN_NOT_IMPLEMENTED` 原样出现）；
 *      ② **多字节被截断时砍掉的是被截断的那个字节**（半截汉字会让整份报告变成
 *         非法 UTF-8 ⇒ `benchgate.py` 读它时直接解码失败 ⇒ 门禁跑不起来）；
 *      ③ **空串不崩**（且不改动已有自述）；
 *      ④ **连续追加不被截**（逐字节追加后仍须完整）。
 *
 *      ★ **鉴别力自证**：把 `bench/Bench.cpp` 的修复**撤回**（恢复旧的
 *      「无条件 `end - 1`」）⇒ 本文件**必判红**（用例①与用例②均红）⇒
 *      恢复 ⇒ **复绿**。
 *
 *      **rev2 增补（D-272 ⑤ 残洞 · 负责人裁定）**：`Note()` 的 UTF-8 边界回退
 *      里**首字节的下标取错了**（`note[start]` 实为**续接字节**）⇒ `need` 恒为 1
 *      ⇒ 「末字符不完整 ⇒ 砍掉」**从不触发** ⇒ **半个多字节字符会留在报告里**
 *      ⇒ 报告成非法 UTF-8 ⇒ `benchgate.py` 解码失败 ⇒ **G6 门禁跑不起来**。
 *      ⇒ 本文件因此**增补 5 条断言**（多字节字符被截成 1/2/3 字节时**必须被整个
 *      砍掉** ＋ `start == 0` 那一支的**边界行为**）⇒ **其中 3 条在 rev5 之前
 *      必判红** ⇒ 它们就是 rev5 的**鉴别力断言**。
 *------------------------------------------------------------------------------
 *  依赖:   Framework/Assert.h、Framework/Runner.h、Bench.h（bench harness 公共头）
 *  导出:   用例 Unit.BenchHarnessNoteAsciiTail、Unit.BenchHarnessNoteUtf8Boundary、
 *          Unit.BenchHarnessNoteEmpty、Unit.BenchHarnessNoteConcat
 *  不变量: ① Note 以 ASCII 结尾时，末字符**不得**被吞（长度与内容逐字相等）；
 *          ② Note 触到缓冲上限时，**只砍被截断的那个字符**（首字节单独残留 ⇒ 砍
 *             1 字节；**≥2 字节残留 ⇒ 整个字符砍掉**），其前的完整内容原样保留
 *             （且缓冲内**不得残留半个多字节字符**）；
 *          ③ Note("") 不崩、不改动已有自述；
 *          ④ 连续多次 Note 追加的结果**等于**各段文本的顺序拼接
 *  线程:   单线程（测试工具；纯值用例，用例间互不依赖）
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-24  rev2  **D-272 ⑤ 残洞的鉴别力断言**（负责人裁定 · G-03 追加轮）：
 *                    增补 5 条断言——多字节字符被截成 1 / 2 / 3 字节时**必须被整个
 *                    砍掉**（其中 3 条在 `bench/Bench.cpp` 的 rev5 之前**必判红**）
 *                    ＋ `start == 0`（缓冲里无首字节）那一支的**边界行为**断言。
 *                    ★ 用例**名未变** ⇒ 登记清单**不需要更新**。
 *      2026-10-24  rev1  初版（G-03 / D-274 ⑤）：四条 `Note()` 尾字节断言
 *                    （ASCII 结尾不吞 / 多字节截断砍被截断字节 / 空串不崩 /
 *                    连续追加不被截）＋ 鉴别力自证所需的对照样例
 *============================================================================*/
#include "Framework/Assert.h"
#include "Framework/Runner.h"

#include "Bench.h"

#include <cstring>
#include <string>

// ═══════════════════════════════════════════════════════════════════════════
//  ① · ASCII 结尾不被吞（**D-272 ⑤ 的鉴别力断言**）
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, BenchHarnessNoteAsciiTail)
{
    // ── 缺陷原貌：旧写法把 `XN_NOT_IMPLEMENTED` 显示成 `XN_NOT_IMPLEMENTE` ──
    //   （少一个末字母 `D`）⇒ 量具自述失真 ⇒ 本条就是它的常驻回归。
    xnb::BenchCtx ctx;
    ctx.Note("XN_NOT_IMPLEMENTED");
    XN_CHECK_EQ(ctx.noteLen, 18);
    XN_CHECK_TRUE(std::strcmp(ctx.note, "XN_NOT_IMPLEMENTED") == 0);

    // ── 单字符：末字节是 ASCII ⇒ 同样不得被吞 ────────────────────────────────
    xnb::BenchCtx one;
    one.Note("D");
    XN_CHECK_EQ(one.noteLen, 1);
    XN_CHECK_TRUE(std::strcmp(one.note, "D") == 0);

    // ── 末字节是 ASCII 标点：同样不得被吞 ────────────────────────────────────
    xnb::BenchCtx punct;
    punct.Note("XN_NOT_IMPLEMENTED.");
    XN_CHECK_EQ(punct.noteLen, 19);
    XN_CHECK_TRUE(std::strcmp(punct.note, "XN_NOT_IMPLEMENTED.") == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
//  ② · 多字节被截断时，砍掉的是**被截断的那个字节**
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, BenchHarnessNoteUtf8Boundary)
{
    // ── 完整的 3 字节字符（"测" = E6 B5 8B）⇒ 原样保留，不得被砍 ────────────
    xnb::BenchCtx whole;
    whole.Note("\xE6\xB5\x8B");
    XN_CHECK_EQ(whole.noteLen, 3);
    XN_CHECK_TRUE(std::strcmp(whole.note, "\xE6\xB5\x8B") == 0);

    // ── ASCII ＋ 完整的 3 字节字符 ⇒ 两者都在位（回退只砍末字符，不砍整段）───
    xnb::BenchCtx mixed;
    mixed.Note("A\xE6\xB5\x8B");
    XN_CHECK_EQ(mixed.noteLen, 4);
    XN_CHECK_TRUE(std::strcmp(mixed.note, "A\xE6\xB5\x8B") == 0);

    // ── ★ **被截断时砍掉的是被截断的那个字节** ──────────────────────────────
    //   缓冲是 `char note[320]` ⇒ 可用 319 字节 ⇒ 填满 318 个 'A' 之后再追加
    //   一个 3 字节字符 ⇒ 只有它的**首字节**进得了缓冲 ⇒ 该首字节必须被砍掉
    //   （半个汉字留在报告里 ⇒ 整份报告成了非法 UTF-8 ⇒ `benchgate.py` 解码
    //   失败 ⇒ 门禁直接跑不起来）⇒ 且**前面的 318 个 'A' 必须原样保留**。
    xnb::BenchCtx cut;
    const std::string filler(318, 'A');
    cut.Note(filler);
    XN_CHECK_EQ(cut.noteLen, 318);
    cut.Note("\xE6\xB5\x8B");
    XN_CHECK_EQ(cut.noteLen, 318);
    XN_CHECK_TRUE(std::strcmp(cut.note, filler.c_str()) == 0);

    // ── ★ **残洞回归（D-272 ⑤ 残洞 · rev5）**：多字节字符被截断成 **>= 2 字节**
    //   时，那个**半个字符必须被整个砍掉** ⇒ 否则报告里留着半个汉字 ⇒ 报告成了
    //   非法 UTF-8 ⇒ `benchgate.py` 解码失败 ⇒ **G6 门禁跑不起来**。
    //   ★ **这三条在 rev5 之前必判红**：那时的 `need` 由**续接字节**算出 ⇒ 恒为 1
    //   ⇒ 「末字符不完整 ⇒ 砍掉」**从不触发** ⇒ 半个字符留在缓冲里。
    {
        // ① 2 字节字符（"é" = C3 A9）被截成 **1** 字节 ⇒ 首字节必须被砍掉。
        //    （这一条 rev5 之前就是绿的 ⇒ 它是**回归保护**，不是鉴别力断言。）
        xnb::BenchCtx cut2;
        const std::string fill2(318, 'A');
        cut2.Note(fill2 + "\xC3\xA9");
        XN_CHECK_EQ(cut2.noteLen, 318);
        XN_CHECK_TRUE(std::strcmp(cut2.note, fill2.c_str()) == 0);

        // ② 3 字节字符（"测" = E6 B5 8B）被截成 **2** 字节 ⇒ 半个字符必须被砍掉。
        //    ★ **rev5 之前必判红**：残留 `E6 B5` ⇒ 缓冲长度停在 319。
        xnb::BenchCtx cut3;
        const std::string fill3(317, 'A');
        cut3.Note(fill3 + "\xE6\xB5\x8B");
        XN_CHECK_EQ(cut3.noteLen, 317);
        XN_CHECK_TRUE(std::strcmp(cut3.note, fill3.c_str()) == 0);

        // ③ 4 字节字符（U+1F600 = F0 9F 98 80）被截成 **3** 字节 ⇒ 同上。
        //    ★ **rev5 之前必判红**：残留 `F0 9F 98`。
        xnb::BenchCtx cut4;
        const std::string fill4(316, 'A');
        cut4.Note(fill4 + "\xF0\x9F\x98\x80");
        XN_CHECK_EQ(cut4.noteLen, 316);
        XN_CHECK_TRUE(std::strcmp(cut4.note, fill4.c_str()) == 0);

        // ④ 4 字节字符被截成 **2** 字节 ⇒ 同上（截得更深，结论必须一致）。
        //    ★ **rev5 之前必判红**：残留 `F0 9F`。
        xnb::BenchCtx cut4b;
        const std::string fill4b(317, 'A');
        cut4b.Note(fill4b + "\xF0\x9F\x98\x80");
        XN_CHECK_EQ(cut4b.noteLen, 317);
        XN_CHECK_TRUE(std::strcmp(cut4b.note, fill4b.c_str()) == 0);
    }

    // ── ★ **边界：`start == 0`**（缓冲里**没有任何首字节** ⇒ 末字符的**首字节不
    //   在缓冲里** ⇒ 它该占几字节**无从判断**）⇒ 修法**必须显式处理这一支**：
    //   **保守处理**（一个字都不改 ⇒ 调用侧写入的非法续接字节原样保留 ⇒ 非法
    //   字节的来源在调用侧、不在截断逻辑）**且不得越界读 `note[-1]`**。
    //   ⇒ 这里的可观测行为：长度与内容**逐字不变**、**不崩**。
    {
        xnb::BenchCtx malformed;
        malformed.Note("\x80\x81\x82");
        XN_CHECK_EQ(malformed.noteLen, 3);
        XN_CHECK_TRUE(std::strcmp(malformed.note, "\x80\x81\x82") == 0);
    }
}

// ═══════════════════════════════════════════════════════════════════════════
//  ③ · 空串不崩（且不改动已有自述）
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, BenchHarnessNoteEmpty)
{
    xnb::BenchCtx ctx;

    // ── 空串：不得崩、不得写入任何东西 ───────────────────────────────────────
    ctx.Note("");
    XN_CHECK_EQ(ctx.noteLen, 0);
    XN_CHECK_TRUE(std::strcmp(ctx.note, "") == 0);

    // ── 空串追加到已有自述之后：已有内容**不得**被改动 ───────────────────────
    ctx.Note("XN_NOT_IMPLEMENTED");
    ctx.Note("");
    XN_CHECK_EQ(ctx.noteLen, 18);
    XN_CHECK_TRUE(std::strcmp(ctx.note, "XN_NOT_IMPLEMENTED") == 0);
}

// ═══════════════════════════════════════════════════════════════════════════
//  ④ · 连续追加不被截
// ═══════════════════════════════════════════════════════════════════════════

XN_TEST(Unit, BenchHarnessNoteConcat)
{
    // ── 分两段追加 ⇒ 结果等于两段的顺序拼接（末字符同样不得被吞）────────────
    xnb::BenchCtx ctx;
    ctx.Note("XN_NOT_");
    ctx.Note("IMPLEMENTED");
    XN_CHECK_EQ(ctx.noteLen, 18);
    XN_CHECK_TRUE(std::strcmp(ctx.note, "XN_NOT_IMPLEMENTED") == 0);

    // ── 逐字节追加（每次一个字符）⇒ 同样不得截、不得吞末字符 ────────────────
    xnb::BenchCtx perChar;
    const char* text = "XN_NOT_IMPLEMENTED";
    for (int i = 0; i < 18; ++i) {
        perChar.Note(std::string(1, text[i]));
    }
    XN_CHECK_EQ(perChar.noteLen, 18);
    XN_CHECK_TRUE(std::strcmp(perChar.note, "XN_NOT_IMPLEMENTED") == 0);
}
