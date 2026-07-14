# CPP_selftest 学习工作流 README

本文档用于固定本仓库的个人学习流程。以后新增 C++ 数据结构、算法、GoogleTest 测试或文档内容时，优先按这里的规则执行。

## 1. 核心概念

- **Issue**：学习任务单，用来记录要做什么、为什么做、验收标准是什么。
- **Branch**：开发分支，用来隔离某一个知识点或功能的代码修改。
- **PR**：Pull Request，用来审核、说明、测试并合并某个分支的修改。
- **main**：稳定主线，只保存已经完成、可构建、可测试的代码。
- **Release / Tag**：阶段性版本快照，用来固定某个时间点的仓库状态。

推荐理解：

```text
Issue = 学习任务
Branch = 任务开发线
Commit = 阶段性修改记录
PR = 审核和合并入口
main = 稳定版本
Release/Tag = 阶段性存档
```

## 2. 每个学习任务的标准流程

开始一个新知识点前，先在 GitHub Issues 中创建任务，例如：

```text
Issue #2: Implement Stack and GoogleTest coverage
```

Issue 中建议写清楚：

- 学习目标：例如实现 `Stack<T>`。
- 涉及文件：例如 `robotics_tests/include/...` 和 `robotics_tests/tests/...`。
- 验收标准：例如 Push、Pop、Top、Empty、Size 均有测试。

然后从最新的 `main` 创建功能分支：

```bash
git checkout main
git pull
git checkout -b feature/stack
```

不要从旧功能分支继续创建新分支，除非新功能明确依赖旧功能。

## 3. 编写代码和测试

本仓库的本地学习代码主要放在：

```text
robotics_tests/
├── include/      # 头文件和公开接口
├── src/          # C++ 实现文件
└── tests/        # GoogleTest 测试文件
```

推荐一个知识点对应一组文件：

```text
robotics_tests/include/data_structures/stack.hpp
robotics_tests/src/stack.cpp
robotics_tests/tests/data_structures/stack_test.cpp
```

新增模块时，优先遵循：

```text
先定义接口 -> 编写测试 -> 实现功能 -> 运行测试 -> 修复失败 -> 补充边界测试
```

## 4. 构建和测试命令

在仓库根目录执行：

```bash
cmake -S robotics_tests -B build_robotics_restructured
cmake --build build_robotics_restructured
ctest --test-dir build_robotics_restructured --output-on-failure
```

命令含义：

- `cmake -S ... -B ...`：生成构建目录。
- `cmake --build ...`：编译源码和测试目标。
- `ctest --test-dir ...`：运行所有已注册测试。

注意：`build_robotics_restructured/` 是构建产物目录，不提交到 Git。

## 5. 提交和推送分支

开发完成并测试通过后，先检查状态：

```bash
git status
```

再提交源码和测试：

```bash
git add .
git commit -m "Add stack implementation tests"
git push -u cpp_selftest feature/stack
```

提交信息建议使用简短祈使句：

```text
Add stack implementation tests
Fix queue empty-state behavior
Document CMake test workflow
```

不要提交以下内容：

```text
build_robotics_restructured/
robotics_tests/build*/
*.exe
*.a
```

## 6. 创建 PR 并合并

推送功能分支后，在 GitHub 创建 PR：

```text
feature/stack -> main
```

PR 描述建议包含：

- 本次实现了什么。
- 新增或修改了哪些测试。
- 本地运行过哪些命令。
- 如果对应 Issue，写上 `Closes #2`。

示例：

```markdown
## Summary
Add Stack<T> implementation and GoogleTest coverage.

## Tests
- cmake --build build_robotics_restructured
- ctest --test-dir build_robotics_restructured --output-on-failure

Closes #2
```

PR 合并后，回到本地同步 `main`：

```bash
git checkout main
git pull
```

## 7. 如果开发中 main 更新了

如果你正在 `feature/stack` 上开发，但 `main` 已经更新，先同步主线，再合并到当前分支：

```bash
git checkout main
git pull
git checkout feature/stack
git merge main
```

如果出现冲突，处理冲突文件后执行：

```bash
git add .
git commit
```

学习阶段优先使用 `merge main`，比 `rebase` 更直观。

## 8. 直接更新 main 的简化流程

小型文档修改可以直接在 `main` 上完成：

```bash
git checkout main
git pull
git add .
git commit -m "Document learning workflow"
git push
```

但新增算法、数据结构、测试模块时，推荐使用 Issue + Branch + PR。

## 9. 创建阶段性版本

当完成一个阶段的学习，例如一组数据结构或算法后，可以创建日期版本：

```bash
git tag -a v2026.07.14-1530 -m "Release v2026.07.14-1530"
git push cpp_selftest v2026.07.14-1530
```

查看某个版本：

```bash
git checkout v2026.07.14-1530
```

回到主线：

```bash
git checkout main
```

## 10. 常用命令速查

```bash
git status                         # 查看当前修改
git branch                         # 查看本地分支
git checkout main                  # 切换到 main
git pull                           # 拉取远端最新 main
git checkout -b feature/name       # 创建功能分支
git add .                          # 暂存修改
git commit -m "Message"            # 创建提交
git push                           # 推送当前跟踪分支
git push -u cpp_selftest feature/name
git merge feature/name             # 将指定分支合并到当前分支
git tag -a vYYYY.MM.DD-HHMM -m "Release vYYYY.MM.DD-HHMM"
```

## 11. 推荐学习节奏

每个知识点都按同一种闭环完成：

```text
创建 Issue
-> 从最新 main 创建 feature 分支
-> 编写接口、实现和测试
-> 运行 CMake / CTest
-> 提交并推送分支
-> 创建 PR
-> 合并到 main
-> 同步本地 main
-> 必要时创建 Release/Tag
```

这样仓库会同时保存代码、测试、学习任务、审核记录和阶段性版本，后续复盘会更清晰。

## 12. Agent 能力扩展路线

本仓库可以逐步从“普通 C++ 学习仓库”扩展为“Agent 辅助学习仓库”。推荐架构如下：

```text
Codex = Agent 执行器
AGENTS.md = 仓库级工程规则
README_WORKFLOW_CN.md = 学习和 Git 工作流
GoogleTest + CMake = 代码正确性验证
GitHub Issues / PR / Releases = 任务、审核和版本管理
Superpowers = Agent 的 TDD、计划、审查和分支收尾能力
Spec Kit = 后续大型功能的规格驱动开发能力
```

使用原则：

- 小型学习任务，例如 `Stack`、`Queue`、`Binary Search`，优先使用当前工作流加 Superpowers。
- 大型项目，例如算法可视化、路径规划库、机器人控制模块，再考虑引入 Spec Kit。
- 不让 Agent 直接随意写代码；先明确 Issue、目标、测试和验收标准。
- 对新增算法和数据结构，优先执行 TDD：先写失败测试，再写最小实现，再重构。

## 13. Superpowers 本地安装与使用

Superpowers 是一组 Agent skills 和软件开发方法论，用来强化 Codex 的计划、TDD、调试、代码审查和分支完成流程。

本机当前安装方式：

```bash
git clone https://github.com/obra/superpowers.git ~/.codex/superpowers
codex plugin add superpowers@openai-api-curated
```

已安装的 Codex 插件可以用下面命令确认：

```bash
codex plugin list
```

看到类似结果即表示安装成功：

```text
superpowers@openai-api-curated  installed, enabled
```

本地源码副本位置：

```text
~/.codex/superpowers
```

Codex 插件缓存位置类似：

```text
~/.codex/plugins/cache/openai-api-curated/superpowers/<version-or-hash>/
```

Superpowers 提供的核心能力包括：

- `brainstorming`：动手写代码前先澄清目标和设计。
- `writing-plans`：把设计拆成可执行任务。
- `test-driven-development`：执行 RED-GREEN-REFACTOR。
- `requesting-code-review`：在任务完成后请求代码审查。
- `verification-before-completion`：完成前确认构建和测试真的通过。
- `finishing-a-development-branch`：完成分支收尾、合并或保留 PR。
- `systematic-debugging`：按系统化步骤定位根因。

在本仓库中使用 Superpowers 时，推荐这样向 Codex 提需求：

```text
使用 Superpowers 的 TDD 流程，为 robotics_tests 新增 Stack<T> 数据结构：
1. 先创建或引用对应 Issue；
2. 从最新 main 创建 feature/stack；
3. 先写 GoogleTest 测试；
4. 再实现最小代码；
5. 运行 CMake 和 CTest；
6. 提交并准备 PR。
```

更新 Superpowers 本地源码副本：

```bash
git -C ~/.codex/superpowers pull
```

刷新 Codex 插件市场缓存或升级插件时，使用：

```bash
codex plugin marketplace upgrade
codex plugin add superpowers@openai-api-curated
```

如果 Codex 当前会话没有识别新安装的 skills，重新打开 Codex 会话后再使用。
