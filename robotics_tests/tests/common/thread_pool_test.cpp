#include <gtest/gtest.h>

#include "robotics/thread_pool.hpp"
#include <future>
#include <vector>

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