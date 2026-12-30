#include <iostream>
#include <gtsam/geometry/Point3.h>
#include "helper.hpp"
#include "fgo_factors.hpp"
#include "fgo.hpp"

using Vec3 = gtsam::Vector3;
using gtsam::Point3;
using gtsam::symbol_shorthand::X;   // X(0), X(1), ... name the positions

gtsam::Vector9 x0 = gtsam::Vector9::Zero();
gtsam::Matrix99 P0 = gtsam::Matrix99::Identity() * 0.01;

ImuConfig imu{0.1, 0.1};
SensorConfig baro{0.1, 0.01, 6.63, 9, 0.0, 0.5};
RangeConfig range{0.1, 0.01, 6.63, 10, 0.0, 0.3};
SensorConfig azim{0.75 * kDegToRad, 0.1 * kDegToRad, 6.63, 11};
SensorConfig elev{1.5 * kDegToRad, 0.1 * kDegToRad, 6.63, 12};
Vec3 antenna_ned{0, 0, -0.20};
nav::FgoConfig fgo_config{imu, baro, range, azim, elev, antenna_ned};

const Vec3 delta_v{0.1, 0, 0};
const Vec3 delta_p{0.005, 0, 0};

constexpr int n = 100;


int main() {

    nav::SmootherOffline fgo{x0, P0, fgo_config};
    fgo.builder.apply_measurements_to_grid(1.0, NAN, NAN, NAN);

    for (int i{0}; i <= 10; i++){
        fgo.builder.advance_grid(0.1, delta_p, delta_v);
        fgo.builder.apply_measurements_to_grid(1.0, NAN, NAN, NAN);
    }

    const nav::SolveResult solve_result = fgo.solve();
    const gtsam::Values& result = solve_result.values;

    for (int i{0}; i <= 10; i++) {
        const auto state = result.at<gtsam::Vector9>(X(i));
        std::cout << "x" << i << " north: " << state[0] << "  speed: " << state[3] << "\n";
        std::cout << "down: " << state[2] << "  baro bias: " << result.at<double>(gtsam::symbol_shorthand::B(i)) << "\n";
    }
}                               