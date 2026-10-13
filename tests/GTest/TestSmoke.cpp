/*==============================================================================
 *  XN — 工业级 CAM 加工引擎
 *------------------------------------------------------------------------------
 *  文件:   TestSmoke.cpp
 *  模块:   tests / GTest（生态兼容运行器，可选）
 *  职责:   GoogleTest 可用性冒烟——证明外部生态用例能在 XN 构建内跑起来
 *  版权:   Copyright (c) 2026 XN Project, Apache-2.0
 *------------------------------------------------------------------------------
 *  说明:
 *      **本文件不承担 G2 断言计数**。GTest 的定位是"给第三方/生态用例一个可落地
 *      的入口"，不是本仓的断言底座（理由见 16 篇 §3 目录说明与 tests/CMakeLists.txt
 *      第 5 节）：它的 ASSERT_ 语义是"首条失败即终止本用例"，会让后续断言不再计数，
 *      且需要异常与 RTTI，与核心层的 `-fno-exceptions -fno-rtti` 正面冲突。
 *
 *      **只在显式 `-DXN_WITH_GTEST=ON` 且找到 GTest 包时才编译**。默认构建下
 *      本文件不参与编译，因此它不会给核心构建引入任何第三方依赖。
 *
 *      **为什么冒烟要真调一次引擎契约**：本文件断言的是"冻结头的枚举值在
 *      GTest 运行器下同样成立"——这是一条弱但真实的断言（它证明头文件在
 *      另一套编译单元/运行器下自洽），而不是一句空转的 `EXPECT_TRUE(true)`。
 *      故刻意避开任何 `Xn*` 函数调用（骨架期无实现，调用会链接失败）。
 *------------------------------------------------------------------------------
 *  依赖:   <gtest/gtest.h>、XN/Motion/Toolpath.h
 *  导出:   gtest 用例 MoveKind.HasTenValues
 *  不变量: IR 指令集十值（与 tests/Contract/TestEnums.cpp 的契约快照一致）
 *  线程:   单线程
 *------------------------------------------------------------------------------
 *  变更:
 *      2026-10-13  rev1  初版（骨架期：生态兼容运行器冒烟）
 *============================================================================*/
#include <gtest/gtest.h>

#include "XN/Motion/Toolpath.h"

TEST(MoveKind, HasTenValues)
{
    /* 与 tests/Contract/TestEnums.cpp 的枚举快照互为对照：两处任一被改动而另一处
     * 未同步，G2（契约层）与本冒烟会**分别**变红，问题定位到具体改动方。 */
    EXPECT_EQ(static_cast<int>(XN_MOVE_RAPID), 0);
    EXPECT_EQ(static_cast<int>(XN_MOVE_FEED), 1);
    EXPECT_EQ(static_cast<int>(XN_MOVE_ARC), 2);
    EXPECT_EQ(static_cast<int>(XN_MOVE_HELIX), 3);
    EXPECT_EQ(static_cast<int>(XN_MOVE_TROCHOID), 4);
    EXPECT_EQ(static_cast<int>(XN_MOVE_LEAD_IN), 5);
    EXPECT_EQ(static_cast<int>(XN_MOVE_LEAD_OUT), 6);
    EXPECT_EQ(static_cast<int>(XN_MOVE_DRILL), 7);
    EXPECT_EQ(static_cast<int>(XN_MOVE_DWELL), 8);
    EXPECT_EQ(static_cast<int>(XN_MOVE_ARC_MORPH), 9);
}