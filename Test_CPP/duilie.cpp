#include <iostream>
#include <stdexcept>

long long countQueues(int n) {
    if (n < 0) {
        throw std::invalid_argument("n 不能小于 0");
    }

    // 长度为 0 的空队列作为递推起点
    long long endMale = 1;
    long long endSingleFemale = 0;
    long long endValidFemales = 0;

    for (int i = 1; i <= n; ++i) {
        // 第 i 个人是男生
        // 前 i-1 人必须已经构成合法队列
        long long nextMale =
            endMale + endValidFemales;

        // 第 i 个人是女生，并且队尾暂时只有一个女生
        // 前一个位置必须是男生
        long long nextSingleFemale =
            endMale;

        // 队尾至少存在两个连续女生
        long long nextValidFemales =
            endSingleFemale + endValidFemales;

        endMale = nextMale;
        endSingleFemale = nextSingleFemale;
        endValidFemales = nextValidFemales;
    }

    // 合法结束状态：
    // 1. 以男生结尾
    // 2. 以至少两个连续女生结尾
    return endMale + endValidFemales;
}

int main() {
    int n;

    std::cout << "请输入学生人数 n：";
    std::cin >> n;

    if (!std::cin) {
        std::cerr << "输入格式错误，请输入整数。\n";
        return 1;
    }

    if (n < 0) {
        std::cerr << "学生人数不能小于 0。\n";
        return 1;
    }

    std::cout << n << " 个人的合法性别队列数量为："
              << countQueues(n) << '\n';

    return 0;
}