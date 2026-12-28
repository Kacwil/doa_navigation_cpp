#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <iostream>
#include <gtsam/geometry/Point3.h>
#include "helper.hpp"
#include "fgo_factors.hpp"

using gtsam::Point3;
using gtsam::symbol_shorthand::X;   // X(0), X(1), ... name the positions

gtsam::Vector9 x0 = gtsam::Vector9::Zero();
gtsam::Matrix99 P0 = gtsam::Matrix99::Identity() * 0.01;

ImuConfig imu{0.1, 0.1};
SensorConfig baro{0.1, 0.1, 6.63, 9};
SensorConfig range{0.1, 0.1, 6.63, 10};
SensorConfig azim{0.75 * kDegToRad, 0.1 * kDegToRad, 6.63, 11};
SensorConfig elev{1.5 * kDegToRad, 0.1 * kDegToRad, 6.63, 12};
Point3 antenna_ned{0, 0, -0.20};
nav::FgoConfig fgo_config{imu, baro, range, azim, elev, antenna_ned};

const Point3 delta_v{0.1, 0, 0};
const Point3 delta_p{0.005, 0, 0};

int main() {

    nav::Smoother fgo{x0, P0, fgo_config};

    for (int i{0}; i <= 10; i++){
        fgo.advance_grid(0.1, delta_p, delta_v);
    }

    const gtsam::Values result = fgo.solve();

    for (int i{0}; i <= 10; i++) {
        const auto state = result.at<gtsam::Vector9>(X(i));
        std::cout << "x" << i << " north: " << state[0] << "  speed: " << state[3] << "\n";
    }
}