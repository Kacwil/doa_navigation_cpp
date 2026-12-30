#pragma once
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Point3.h>

#include "helper.hpp"
#include "fgo_factors.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

#include <gtsam/nonlinear/ISAM2.h>

namespace nav {

    using Key = gtsam::Key;
    using Vec3 = gtsam::Vector3;
    using Vec9 = gtsam::Vector9;
    using Mat9 = Eigen::Matrix<double, 9, 9>;
    using NoiseModel = gtsam::SharedNoiseModel;

    using gtsam::symbol_shorthand::X;   // X(0), X(1), ... The states [position, velocity, bias] \in 9.
    using gtsam::symbol_shorthand::R;   // rangefinder bias
    using gtsam::symbol_shorthand::B;   // barometer bias
    using gtsam::symbol_shorthand::A;   // azimuth bias
    using gtsam::symbol_shorthand::E;   // elevation bias

    // Constant biases (bias_rw == 0) use a single variable, at index 0.
    inline int bias_index(const SensorConfig& sensor, int k) {
        return sensor.is_rw() ? k : 0;
    }

    struct FgoConfig {
        ImuConfig imu;
        SensorConfig baro;
        RangeConfig range;
        SensorConfig azim, elev;
        Vec3 antenna_ned;
    };

    struct SolveResult {
        gtsam::Values values;
        int iterations;
        double final_error;
    };

    class GraphBuilder {
        public:

            gtsam::NonlinearFactorGraph graph;
            gtsam::Values guess;
            int current_idx = 0;
            Vec9 current_state;

            GraphBuilder(Vec9 x0, Mat9 P0, FgoConfig config) : config_(config), current_state(x0) {
                const auto prior_noise = gtsam::noiseModel::Gaussian::Covariance(P0);

                graph.emplace_shared<gtsam::PriorFactor<Vec9>>(X(0), x0, prior_noise);
                guess.insert(X(0), x0);  

                start_bias(B(0), config.baro);
                start_bias(R(0), config.range);
                start_bias(A(0), config.azim);
                start_bias(E(0), config.elev); 
            }

            void advance_grid(double dt, const Vec3& delta_p, const Vec3& delta_v) {

                const auto F = Kinematics::get_F(dt);

                // Ensure Q is invertible by adding a small noise on position:
                auto Q = Kinematics::get_Q(dt, config_.imu);
                Q.block<3,3>(0,0) += 0.05 * 0.05 * dt * Eigen::Matrix3d::Identity();
                const auto imu_noise = gtsam::noiseModel::Gaussian::Covariance(Q);

                Vec9 u = Vec9::Zero();
                u.head<3>() = delta_p;
                u.segment<3>(3) = delta_v;

                graph.emplace_shared<fgo_factors::ImuFactor>(X(current_idx), X(current_idx + 1), F, u, imu_noise);

                current_state = F * current_state + u;
                guess.insert(X(current_idx + 1), current_state);

                advance_bias(B(current_idx), B(current_idx + 1), config_.baro, dt);
                advance_bias(R(current_idx), R(current_idx + 1), config_.range, dt);
                advance_bias(A(current_idx), A(current_idx + 1), config_.azim, dt);
                advance_bias(E(current_idx), E(current_idx + 1), config_.elev, dt);

                current_idx += 1;
            }

            void apply_measurements_to_grid(double baro, double range, double azim, double elev) {

                // A non-existant measurement is NaN.
                if (std::isfinite(baro)) {
                    graph.emplace_shared<fgo_factors::BaroFactor>(X(current_idx), B(bias_index(config_.baro, current_idx)), baro, baro_noise);
                }
                if (std::isfinite(range)) {
                    // Placeholder uses the measurement to determine noise (should use prediction or two-pass solution)
                    const double sigma = config_.range.get_sigma_at_range(range);
                    const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, sigma);
                    graph.emplace_shared<fgo_factors::RangeFactor>(X(current_idx), R(bias_index(config_.range, current_idx)), range, config_.antenna_ned, noise);
                }
                if (std::isfinite(azim)) {
                    graph.emplace_shared<fgo_factors::AzimuthFactor>(X(current_idx), A(bias_index(config_.azim, current_idx)), azim, config_.antenna_ned, azim_noise);
                }
                if (std::isfinite(elev)) {
                    graph.emplace_shared<fgo_factors::ElevationFactor>(X(current_idx), E(bias_index(config_.elev, current_idx)), elev, config_.antenna_ned, elev_noise);
                }
            }



        private:
            FgoConfig config_;

            const gtsam::SharedNoiseModel baro_noise = gtsam::noiseModel::Isotropic::Sigma(1, config_.baro.sigma);

            // Robust noise
            const gtsam::SharedNoiseModel azim_noise = gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Cauchy::Create(2.0),
            gtsam::noiseModel::Isotropic::Sigma(1, config_.azim.sigma));

            const gtsam::SharedNoiseModel elev_noise = gtsam::noiseModel::Robust::Create(
            gtsam::noiseModel::mEstimator::Cauchy::Create(2.0),
            gtsam::noiseModel::Isotropic::Sigma(1, config_.elev.sigma));

            void start_bias(gtsam::Key key, const SensorConfig& sensor) {
                const auto noise = gtsam::noiseModel::Isotropic::Sigma(1, sensor.init_sigma);
                graph.emplace_shared<gtsam::PriorFactor<double>>(key, sensor.init_bias, noise);
                guess.insert(key, sensor.init_bias);
            }

            void advance_bias(gtsam::Key key, gtsam::Key next_key, const SensorConfig& sensor, double dt) {
                if (sensor.is_rw()){
                    const auto walk = gtsam::noiseModel::Isotropic::Sigma(1, sensor.bias_rw * std::sqrt(dt));
                    graph.emplace_shared<gtsam::BetweenFactor<double>>(key, next_key, 0.0, walk);
                    guess.insert(next_key, sensor.init_bias);
                }
            }
    };

    class SmootherOffline {

        public:
            GraphBuilder builder;
            
            SmootherOffline(const Vec9& x0, const Mat9& P0, const FgoConfig& config) : builder(x0, P0, config) {
                params.setDiagonalDamping(true);
                params.setRelativeErrorTol(1e-8);
            }

            SolveResult solve() {
                gtsam::LevenbergMarquardtOptimizer optimizer(builder.graph, builder.guess, params);
                const gtsam::Values result = optimizer.optimize();
                return {result, static_cast<int>(optimizer.iterations()), optimizer.error()};
            }

        private:
            gtsam::LevenbergMarquardtParams params;
    };


    class SmootherOnline {
        public:

            GraphBuilder builder;
            SmootherOnline(const Vec9& x0, const Mat9& P0, const FgoConfig& config) : builder(x0, P0, config), solver(make_params()) {}

            Vec9 step() {
                solver.update(builder.graph, builder.guess);

                builder.graph.resize(0);
                builder.guess.clear();

                builder.current_state = solver.calculateEstimate<Vec9>(X(builder.current_idx));
                return builder.current_state;
            }


        private:
            static gtsam::ISAM2Params make_params() {
                gtsam::ISAM2Params p;
                p.relinearizeThreshold = 0.05;
                p.relinearizeSkip = 5;
                p.factorization = gtsam::ISAM2Params::QR;
                return p;
            }
            
            gtsam::ISAM2 solver;
    };
}

