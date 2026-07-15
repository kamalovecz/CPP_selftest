  #include "robotics/count_queues.hpp"

  namespace robot {

  long long countQueues(int n) {
    long long endMale = 1;
    long long endSingleFemale = 0;
    long long endValidFemales = 0;

    for (int i = 1; i <= n; ++i) {
      const long long nextMale = endMale + endValidFemales;
      const long long nextSingleFemale = endMale;
      const long long nextValidFemales = endSingleFemale + endValidFemales;

      endMale = nextMale;
      endSingleFemale = nextSingleFemale;
      endValidFemales = nextValidFemales;
    }

    return endMale + endValidFemales;
  }

  }  // namespace robot