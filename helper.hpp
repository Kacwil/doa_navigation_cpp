#pragma once
#include <cmath>

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

inline double wrap_pi(double angle) {
    return std::remainder(angle, 2.0 * kPi);   // result in [-pi, pi]
}


