  #include <gtest/gtest.h>

  #include "robotics/count_queues.hpp"

  namespace {

  bool isValidQueue(unsigned mask, int n) {
    int femaleRun = 0;

    for (int i = 0; i < n; ++i) {
      const bool isFemale = ((mask >> i) & 1U) != 0;

      if (isFemale) {
        ++femaleRun;
      } else {
        if (femaleRun == 1) {
          return false;
        }
        femaleRun = 0;
      }
    }

    return femaleRun != 1;
  }

  long long bruteForceCountQueues(int n) {
    long long count = 0;

    for (unsigned mask = 0; mask < (1U << n); ++mask) {
      if (isValidQueue(mask, n)) {
        ++count;
      }
    }

    return count;
  }

  }  // namespace

  TEST(CountQueuesTest, HandlesKnownSmallValues) {
    EXPECT_EQ(robot::countQueues(0), 1);
    EXPECT_EQ(robot::countQueues(1), 1);
    EXPECT_EQ(robot::countQueues(2), 2);
    EXPECT_EQ(robot::countQueues(3), 4);
    EXPECT_EQ(robot::countQueues(4), 7);
    EXPECT_EQ(robot::countQueues(5), 12);
  }

  TEST(CountQueuesTest, MatchesBruteForceForSmallInputs) {
    for (int n = 0; n <= 20; ++n) {
      EXPECT_EQ(robot::countQueues(n), bruteForceCountQueues(n));
    }
  }