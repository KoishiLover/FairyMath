#pragma once

#include <cmath>
#include <cstdlib>
#include <iostream>

// Release 下也要执行检查。可变参数允许表达式中出现 Vec2{1.0, 2.0} 这样的初始化。
#define CHECK(...)                                                                                 \
    do {                                                                                           \
        if (!(__VA_ARGS__)) {                                                                      \
            std::cerr << __FILE__ << '(' << __LINE__ << ") failed: " << #__VA_ARGS__ << '\n';      \
            std::exit(EXIT_FAILURE);                                                               \
        }                                                                                          \
    } while (false)

inline bool almostEqual(double actual, double expected) {
    return std::abs(actual - expected) <= 1e-12;
}
