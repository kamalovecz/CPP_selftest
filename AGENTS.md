# Repository Guidelines

## Project Structure & Module Organization

This repository contains GoogleTest and GoogleMock plus a local robotics test suite. Core GoogleTest code lives in `googletest/src` with public headers in `googletest/include/gtest`; GoogleMock follows the same pattern under `googlemock/src` and `googlemock/include/gmock`. Upstream tests are in `googletest/test` and `googlemock/test`, with samples in `googletest/samples`. Documentation is in `docs` plus component README files. The local robotics examples are under `robotics_tests`: headers in `robotics_tests/include`, implementations in `robotics_tests/src`, and tests grouped by domain in `robotics_tests/tests`.

## Build, Test, and Development Commands

- `cmake -S . -B build -G Ninja` configures the full repository with CMake.
- `cmake --build build` builds libraries and configured test targets.
- `ctest --test-dir build --output-on-failure` runs CMake-discovered tests and prints failing output.
- `bazel test //...` runs Bazel tests for the repository when Bazel is available.
- `cmake -S robotics_tests -B robotics_tests/build -G Ninja` configures the local robotics test project directly.

Keep generated build directories such as `build`, `build_robotics_restructured`, and `robotics_tests/build*` out of source changes unless explicitly requested.

## Coding Style & Naming Conventions

Use the repository `.clang-format` style: two-space indentation, Google-style C++, and no broad formatting churn. Match nearby code before introducing new patterns. Public C++ headers use `.h` in the upstream GoogleTest/GoogleMock tree and `.hpp` in `robotics_tests`. Test files generally end in `_test.cc`, `_unittest.cc`, or `_test.cpp`; keep new tests consistent with the directory where they live.

## Testing Guidelines

Use GoogleTest for C++ tests and add focused regression coverage for behavior changes. Prefer small tests that name the condition under test, for example `TEST(ThreadPoolTest, ExecutesQueuedTasks)`. Run the narrow target first, then `ctest --test-dir build --output-on-failure` or `bazel test //...` before handing off larger changes.

## Commit & Pull Request Guidelines

Recent commits use short, imperative summaries such as `Add --gtest_shard_index...` and `Fix typo...`. Keep commit subjects direct and under roughly 72 characters when possible. Pull requests should describe the motivation, summarize changed areas, list tests run, and link related issues. Include screenshots only for documentation or visual changes.

## Agent-Specific Instructions

Make surgical changes. Do not refactor adjacent code, rewrite style, or delete unrelated files. State assumptions when behavior is ambiguous, then verify with commands or tests before concluding.
