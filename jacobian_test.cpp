#include <gtsam/inference/Symbol.h>
#include <cmath>
#include <cstdio>
#include "fgo_factors.hpp"

using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::X;

// claude written jacobian check

void check(const char* name, const fgo_factors::NavBiasFactor& factor) {
    gtsam::Vector9 state;
    state << 3.0, 4.0, -5.0,  0.5, -0.3, 0.2,  0.01, 0.02, -0.01;
    const double bias = 0.2;
    const double step = 1e-5;

    gtsam::Matrix H1, H2, unused1, unused2;
    factor.evaluateError(state, bias, &H1, &H2);   // your Jacobians

    auto error = [&](const gtsam::Vector9& s, double b) {
        return factor.evaluateError(s, b, &unused1, &unused2)[0];
    };
    auto print = [](const char* what, int i, double yours, double measured) {
        const bool ok = std::abs(yours - measured) < 1e-6;
        std::printf("  %s %d  yours %8.4f  measured %8.4f  %s\n",
                    what, i, yours, measured, ok ? "ok" : "WRONG");
    };

    std::printf("%s\n", name);
    for (int i = 0; i < 9; ++i) {
        gtsam::Vector9 up = state, down = state;
        up[i] += step;
        down[i] -= step;
        print("state", i, H1(0, i), (error(up, bias) - error(down, bias)) / (2 * step));
    }
    print("bias ", 0, H2(0, 0), (error(state, bias + step) - error(state, bias - step)) / (2 * step));
}

int main() {
    const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, 0.1);
    check("range", fgo_factors::RangeFactor(X(0), B(0), 7.0, gtsam::Vector3(0, 0, -0.2), noise));
    check("baro", fgo_factors::BaroFactor(X(0), B(0), 5.2, noise));
    check("azimuth", fgo_factors::AzimuthFactor(X(0), B(0), 0.9, gtsam::Vector3(0, 0, -0.2), noise));
    check("elevation", fgo_factors::ElevationFactor(X(0), B(0), 0.76, gtsam::Vector3(0, 0, -0.2), noise));
}