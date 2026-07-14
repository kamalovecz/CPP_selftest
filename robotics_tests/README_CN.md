# robotics_tests 中文使用说明

本文档记录在当前工程中新增一个功能模块并编写 GoogleTest 测试的完整流程。示例覆盖了线程池（`ThreadPool`）、最近点对（`closest_pair`）、搬桌子（`moving_tables`）等模块，读者可按相同模式添加任意新算法。

如果需要按照 Issue、分支、PR、merge、push 和 Release 管理学习进度，请先阅读根目录的 [`README_WORKFLOW_CN.md`](../README_WORKFLOW_CN.md)。

## 1. 整体架构

工程采用四层结构，各层职责如下：

| 层次 | 位置 | 职责 |
|------|------|------|
| 头文件 | `include/robotics/*.hpp` | 定义数据结构与公开函数签名（接口契约） |
| 源文件 | `src/*.cpp` | 实现具体的算法逻辑 |
| 构建蓝图 | `CMakeLists.txt`（顶层 + tests/） | 组织编译、链接与测试注册 |
| 测试文件 | `tests/**/*_test.cpp` | 给定输入，断言输出，验证正确性 |

数据流为：**头文件声明 → 源文件实现 → CMake 编译为静态库 → 测试链接静态库 → CTest 运行验证**。

## 2. 编译产物位置

推荐使用独立的构建目录，与源码完全分离：

```powershell
cmake -S robotics_tests -B build_robotics_restructured
cmake --build build_robotics_restructured
ctest --test-dir build_robotics_restructured --output-on-failure
```

构建后，所有中间文件、静态库和测试可执行文件均位于：

```text
build_robotics_restructured/
├── librobotics_core.a          # 核心算法静态库
├── tests/
│   ├── thread_pool_test.exe    # 各测试可执行文件
│   ├── closest_point_test.exe
│   └── moving_tables_test.exe
└── ...
```

源码始终保留在 `robotics_tests/` 下，不要手动修改构建目录中的生成文件。

## 3. 推荐目录结构

```text
robotics_tests/
├── include/
│   └── robotics/
│       ├── robot_math.hpp
│       ├── thread_pool.hpp
│       ├── closest_pair.hpp
│       ├── moving_tables.hpp
│       └── control/
│           └── pid_controller.hpp
├── src/
│   ├── pid_controller.cpp
│   ├── thread_pool.cpp
│   ├── closest_pair.cpp
│   └── moving_tables.cpp
├── tests/
│   ├── CMakeLists.txt
│   ├── common/
│   │   ├── common_test.cpp
│   │   ├── thread_pool_test.cpp
│   │   ├── closest_point_test.cpp
│   │   └── moving_tables_test.cpp
│   ├── kinematics/
│   ├── trajectory/
│   └── control/
└── CMakeLists.txt
```

约定：

- `include/robotics/` — 对外头文件，所有公开接口在此声明。
- `src/` — `.cpp` 实现文件，算法逻辑在此落地。
- `tests/` — GoogleTest 测试代码，按功能模块分目录放置。
- 编译生成目录（如 `build_robotics_restructured/`）不要提交到 Git。

## 4. 从完整程序到可测试函数的转换思路

很多算法以完整的 `main()` 程序形式存在（读标准输入、写标准输出）。要将它们融入本工程，核心操作只有一步：**把算法逻辑抽取为纯函数**。

以搬桌子问题为例：

```cpp
// ❌ 原始写法：与 I/O 绑定，无法直接测试
int main() {
    int T; cin >> T;
    while (T--) {
        int n; cin >> n;
        ...算法...
        cout << result << '\n';
    }
}

// ✅ 工程写法：参数进、返回值出，可直接测试
int movingTables(const std::vector<std::pair<int, int>>& moves) {
    ...纯算法逻辑...
    return result;
}
```

纯函数的特点：不依赖 `cin`/`cout`，不修改全局状态，相同的输入永远产生相同的输出——这是可测试性的基础。

## 5. 新增功能模块步骤

以 `ThreadPool` 为例，新增一个模块需要修改四个地方。

### 5.1 创建头文件

```text
robotics_tests/include/robotics/thread_pool.hpp
```

头文件中声明命名空间、数据结构和公开函数：

```cpp
#pragma once
#include <...>

namespace robot {

class ThreadPool {
public:
    explicit ThreadPool(int numThreads);
    // ...
};

}  // namespace robot
```

### 5.2 创建源文件（如需）

```text
robotics_tests/src/thread_pool.cpp
```

源文件中实现具体逻辑。仅声明为 `static` 的辅助函数不会暴露给外部。

> **注意**：如果功能是完全的头文件模板（header-only），可以不创建 `.cpp`，但建议保持结构统一。

### 5.3 注册到顶层 CMakeLists.txt

编辑 `robotics_tests/CMakeLists.txt`，将源文件加入核心库：

```cmake
add_library(robotics_core
    src/pid_controller.cpp
    src/thread_pool.cpp
    src/closest_pair.cpp
    src/moving_tables.cpp
)
```

### 5.4 引入头文件

在测试代码或其它源文件中引用时，路径以 `robotics/` 开头：

```cpp
#include "robotics/thread_pool.hpp"        // ✅ 正确
```

```cpp
#include "robotics_tests/include/robotics/thread_pool.hpp"  // ❌ 错误
```

原因：顶层 `CMakeLists.txt` 已通过 `target_include_directories` 将 `robotics_tests/include` 配置为公共 include 路径，编译器会自动在此目录下搜索。

## 6. 新增测试步骤

### 6.1 创建测试文件

```text
robotics_tests/tests/common/thread_pool_test.cpp
```

### 6.2 编写测试用例

```cpp
#include <gtest/gtest.h>
#include <gmock/gmock.h>

#include "robotics/thread_pool.hpp"

#include <future>
#include <vector>

// ============================================================
// ThreadPool 基本功能测试
// ============================================================
TEST(ThreadPoolTest, SubmitReturnsResult) {
    robot::ThreadPool pool(4);

    auto result = pool.submit([] {
        return 1 + 2;
    });

    EXPECT_EQ(result.get(), 3);
}

TEST(ThreadPoolTest, RunsMultipleTasks) {
    robot::ThreadPool pool(4);

    std::vector<std::future<int>> results;

    for (int i = 0; i < 10; ++i) {
        results.push_back(pool.submit([i] {
            return i * i;
        }));
    }

    for (int i = 0; i < 10; ++i) {
        EXPECT_EQ(results[i].get(), i * i);
    }
}
```

编写测试的经验原则：

- 覆盖**正常情况**（典型输入 → 预期输出）。
- 覆盖**边界情况**（空输入、单元素、极值）。
- 对于随机算法，与**暴力解法**交叉验证。
- 测试命名采用 `模块名_场景_预期行为` 的风格。

### 6.3 注册测试

编辑 `robotics_tests/tests/CMakeLists.txt`，添加一行：

```cmake
add_robotics_test(thread_pool_test common/thread_pool_test.cpp ThreadPool)
```

该宏定义于同文件顶部：

```cmake
function(add_robotics_test target source test_name)
    add_executable(${target} ${source})
    target_link_libraries(${target} PRIVATE robotics_core gtest_main gmock_main)
    add_test(NAME ${test_name} COMMAND ${target})
endfunction()
```

它完成三件事：编译测试源文件为可执行文件、链接 `robotics_core` + gtest/gmock、注册到 CTest。

### 6.4 批量运行所有测试

确认全部已有测试仍然通过：

```powershell
ctest --test-dir build_robotics_restructured --output-on-failure
```

## 7. 常用命令速查

| 操作 | 命令 |
|------|------|
| 首次配置 | `cmake -S robotics_tests -B build_robotics_restructured` |
| 编译全部 | `cmake --build build_robotics_restructured` |
| 仅编译某测试 | `cmake --build build_robotics_restructured --target thread_pool_test` |
| 列出所有测试 | `ctest --test-dir build_robotics_restructured -N` |
| 运行全部测试 | `ctest --test-dir build_robotics_restructured --output-on-failure` |
| 运行指定测试 | `ctest --test-dir build_robotics_restructured -R ThreadPool --output-on-failure` |
| 直接运行可执行文件 | `build_robotics_restructured/tests/thread_pool_test.exe` |

## 8. 编译与链接流程简述

了解底层流程有助于排查问题。以下是 `CMakeLists.txt` 到最终可执行文件的完整路径，以 `closest_pair` 为例。

### 完整链路一张图

```
┌─────────────────────────────────────────────────────────────────┐
│  CMakeLists.txt                                                 │
│  ┌─────────────────────────────────────────────────────────┐    │
│  │ add_library(robotics_core src/closest_pair.cpp)         │    │
│  │ target_include_directories(robotics_core PUBLIC include)│    │
│  │ add_robotics_test(closest_point_test ... ClosestPoint)  │    │
│  └─────────────────────────────────────────────────────────┘    │
└──────────────────────┬──────────────────────────────────────────┘
                       │ cmake -S robotics_tests -B build/
                       ▼
┌─────────────────────────────────────────────────────────────────┐
│  build.ninja  +  rules.ninja                                    │
│  ┌─────────────────────────────────────────────────────────┐    │
│  │ 编译规则: g++ -std=gnu++17 -I include -c src/xxx.cpp    │    │
│  │ 打包规则: ar qc librobotics_core.a xxx.obj              │    │
│  │ 链接规则: g++ test.obj librobotics_core.a -o test.exe   │    │
│  │ 依赖规则: *.cpp.obj 的依赖 = 所有 #include 的文件       │    │
│  └─────────────────────────────────────────────────────────┘    │
└──────────────────────┬──────────────────────────────────────────┘
                       │ ninja（或 cmake --build）
                       ▼
┌─────────────────────────────────────────────────────────────────┐
│  阶段 ①: 编译 (g++ -c)                                          │
│                                                                 │
│  closest_pair.cpp ──────────► closest_pair.cpp.obj              │
│       │                              │                          │
│       │ #include "closest_pair.hpp"   │  -MD 自动生成            │
│       ▼                              ▼                          │
│  closest_pair.hpp  ─── 被追踪到 ──► .obj.d 文件                │
│                                                                 │
│  closest_point_test.cpp ──────► closest_point_test.cpp.obj      │
│       │                                                         │
│       │ #include "closest_pair.hpp"                             │
│       │ #include <gtest/gtest.h>                                │
│       ▼                                                         │
│  依赖: closest_pair.hpp, gtest/gtest.h, ...                     │
└──────────────────────┬──────────────────────────────────────────┘
                       │
                       ▼
┌─────────────────────────────────────────────────────────────────┐
│  阶段 ②: 打包 (ar)                                              │
│                                                                 │
│  pid_controller.cpp.obj ─┐                                      │
│  thread_pool.cpp.obj ────┼──► ar qc ──► librobotics_core.a     │
│  closest_pair.cpp.obj ───┘                                      │
└──────────────────────┬──────────────────────────────────────────┘
                       │
                       ▼
┌─────────────────────────────────────────────────────────────────┐
│  阶段 ③: 链接 (g++ 不带 -c)                                     │
│                                                                 │
│  closest_point_test.cpp.obj  ─┐                                 │
│  librobotics_core.a          ─┤                                 │
│  libgtest_main.a             ─┼──► g++ ──► closest_point_test.exe│
│  libgmock_main.a             ─┤                                 │
│  libgmock.a                  ─┤                                 │
│  libgtest.a                  ─┘                                 │
│                                                                 │
│  链接器做的事:                                                   │
│  1. 读 test.obj，发现它调用了 closestPair() → 符号未解析        │
│  2. 扫描 librobotics_core.a，找到 closestPair() 的实现 → 填入   │
│  3. 发现 closestPair() 内部调用了 std::sort → 从 libstdc++ 找   │
│  4. 发现 test.obj 使用了 TEST() 宏 → 从 libgtest.a 找           │
│  5. 所有符号都解析完毕 → 生成 .exe                               │
└─────────────────────────────────────────────────────────────────┘
```

### 依赖追踪机制

依赖追踪由 `g++ -MD` 自动完成：每次编译时扫描 `#include` 关系并写入 `.d` 文件，Ninja 据此判断哪些文件需要重新编译。修改任何 `.hpp` 都会自动触发相关 `.cpp` 的重编，无需手动维护依赖列表。

## 9. 常见问题排查

| 症状 | 可能原因 | 检查位置 |
|------|----------|----------|
| `#include "robotics/xxx.hpp"` 有红线 | IntelliSense 未配置 include 路径 | `.vscode/c_cpp_properties.json` 中是否包含 `${workspaceFolder}/robotics_tests/include` |
| `ctest -N` 看不到新测试 | 测试未注册 | `robotics_tests/tests/CMakeLists.txt` 中是否添加了 `add_robotics_test` |
| 链接报 `undefined reference` | 源文件未加入核心库 | `robotics_tests/CMakeLists.txt` 的 `add_library` 中是否包含对应 `.cpp` |
| `Cannot find source file` | 测试文件路径不存在或拼写错误 | 确认文件是否已创建，且路径与 `add_robotics_test` 中的第二个参数一致 |
| 头文件修改后编译未触发 | 依赖追踪失效 | 删除 build 目录后重新 `cmake -S ... -B ...` 配置 |
| 运行 `cmake ..` 报 source 不匹配 | 在 build 目录中使用了相对路径 `..` | 始终用 `cmake -S robotics_tests -B build_xxx` 指定绝对或正确的相对源码路径 |
