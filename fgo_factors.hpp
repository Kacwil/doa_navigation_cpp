#pragma once
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Point3.h>

#include "helper.hpp"
#include <cmath>
#include <algorithm>
#include <iostream>

namespace fgo_factors {
    using Key = gtsam::Key;
    using Vec3 = gtsam::Vector3;
    using Vec9 = gtsam::Vector9;
    using Mat9 = Eigen::Matrix<double, 9, 9>;
    using NoiseModel = gtsam::SharedNoiseModel;
    using NavNavFactor = gtsam::NoiseModelFactorN<Vec9, Vec9>;
    using NavBiasFactor = gtsam::NoiseModelFactorN<Vec9, double>;

    class ImuFactor : public NavNavFactor {
        Mat9 F_;    // state transition matrix.
        Vec9 u_;    // acceleration between two states.
        public :
            ImuFactor(Key state_key, Key next_state_key, const Mat9& F, const Vec9& u, const NoiseModel& noise) :
                NavNavFactor(noise, state_key, next_state_key), F_(F), u_(u) {}

            gtsam::Vector evaluateError(const Vec9& state, const Vec9& next_state, gtsam::OptionalMatrixType H1, gtsam::OptionalMatrixType H2) const override {
                const Vec9 predicted_state = F_ * state + u_;
                if (H1) {*H1 = -F_;}
                if (H2) {*H2 = Mat9::Identity();}
                return next_state - predicted_state;
            }

    };

    class RangeFactor : public NavBiasFactor {
        double z_range_;
        Vec3 antenna_ned_;

        public:
            RangeFactor(Key state_key, Key bias_key, double z_range, const Vec3& antenna, const NoiseModel& noise) : 
                NavBiasFactor(noise, state_key, bias_key), z_range_(z_range), antenna_ned_(antenna) {}

            gtsam::Vector evaluateError(const Vec9& state, const double& bias, gtsam::OptionalMatrixType H1, gtsam::OptionalMatrixType H2) const override {

                const Vec3 rel = state.head<3>() - antenna_ned_;
                const double range = std::max(rel.norm(), 1e-6);

                if (H1) {
                    *H1 = gtsam::Matrix::Zero(1, 9);
                    (*H1).block<1,3>(0,0) = rel.transpose() / range;
                }

                if (H2) {*H2 = gtsam::Matrix::Constant(1, 1, 1.0);}
                return gtsam::Vector1(range + bias - z_range_);
            }
    };

    class BaroFactor : public NavBiasFactor {
        double z_baro_;
        public:
            BaroFactor(Key state_key, Key bias_key, double z_baro, const gtsam::SharedNoiseModel& noise) :
                NavBiasFactor(noise, state_key, bias_key), z_baro_(z_baro) {}

            gtsam::Vector evaluateError(const Vec9& state, const double& bias, gtsam::OptionalMatrixType H1, gtsam::OptionalMatrixType H2) const override {
                const double predicted_height = -state[2];

                if (H1) {
                    *H1 = gtsam::Matrix::Zero(1, 9);
                    (*H1)(0, 2) = -1.0;
                }
                if (H2) {
                    *H2 = gtsam::Matrix::Constant(1, 1, 1.0);
                }

                return gtsam::Vector1(predicted_height + bias - z_baro_);
            }
    };

    class AzimuthFactor : public NavBiasFactor {
        double z_azim_rad_;
        Vec3 antenna_ned_;
        public:
            AzimuthFactor(Key state_key, Key bias_key, double z_azim_rad, const Vec3& antenna, const gtsam::SharedNoiseModel& noise) :
                NavBiasFactor(noise, state_key, bias_key), z_azim_rad_(z_azim_rad), antenna_ned_(antenna) {}

            gtsam::Vector evaluateError(const Vec9& state, const double& bias, gtsam::OptionalMatrixType H1, gtsam::OptionalMatrixType H2) const override {

                const Vec3 rel = state.head<3>() - antenna_ned_;
                const double predicted = std::atan2(rel[1], rel[0]);
                const double horiz_sq = std::max(rel.head<2>().squaredNorm(), 1e-6);

                if (H1) {
                    *H1 = gtsam::Matrix::Zero(1, 9);
                    (*H1)(0, 0) = -rel[1] / horiz_sq;
                    (*H1)(0, 1) = rel[0] / horiz_sq;
                }
                if (H2) {
                    *H2 = gtsam::Matrix::Constant(1, 1, 1.0);
                }

                return gtsam::Vector1(wrap_pi(predicted + bias - z_azim_rad_));
            }
    };

    class ElevationFactor : public NavBiasFactor {
        double z_elev_rad_;
        Vec3 antenna_ned_;
        public:
            ElevationFactor(Key state_key, Key bias_key, double z_elev_rad, const Vec3& antenna, const gtsam::SharedNoiseModel& noise) :
                NavBiasFactor(noise, state_key, bias_key), z_elev_rad_(z_elev_rad), antenna_ned_(antenna) {}

            gtsam::Vector evaluateError(const Vec9& state, const double& bias, gtsam::OptionalMatrixType H1, gtsam::OptionalMatrixType H2) const override {
                const Vec3 rel = state.head<3>() - antenna_ned_;
                const double slant_sq = rel.squaredNorm();
                const double horiz = std::max(rel.head<2>().norm(), 1e-6);
                const double predicted = std::atan2(-rel[2], horiz);

                if (H1) {
                    *H1 = gtsam::Matrix::Zero(1, 9);
                    (*H1)(0, 0) = (rel[2]*rel[0]) / (horiz * slant_sq);
                    (*H1)(0, 1) = (rel[2]*rel[1]) / (horiz * slant_sq);
                    (*H1)(0, 2) = -horiz / slant_sq;
                }
                if (H2) {
                    *H2 = gtsam::Matrix::Constant(1, 1, 1.0);
                }
                return gtsam::Vector1(predicted + bias - z_elev_rad_);
            }
    };
}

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

    enum class SensorType : std::int32_t {Imu = 0, Baro = 1, Range = 2, Azimuth = 3, Elevation = 4};
    enum class Status : std::int32_t {NotUsed = 0, Accepted = 1, Gated = 2, Skipped = 3};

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

    class Smoother {

        public:
            
            Smoother(const Vec9& x0, const Mat9& P0, const FgoConfig& config) : config_(config) {
                const auto prior_noise = gtsam::noiseModel::Gaussian::Covariance(P0);

                graph.emplace_shared<gtsam::PriorFactor<Vec9>>(X(0), x0, prior_noise);
                guess.insert(X(0), x0);  

                start_bias(B(0), config.baro);
                start_bias(R(0), config.range);
                start_bias(A(0), config.azim);
                start_bias(E(0), config.elev);    
                
                params.setDiagonalDamping(true);
                params.setRelativeErrorTol(1e-8);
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
                const Vec9 previous = guess.at<Vec9>(X(current_idx));
                guess.insert(X(current_idx + 1), Vec9(F * previous + u));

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
                    graph.emplace_shared<fgo_factors::RangeFactor>(X(current_idx), R(bias_index(config_.baro, current_idx)), range, config_.antenna_ned, noise);
                }
                if (std::isfinite(azim)) {
                    graph.emplace_shared<fgo_factors::AzimuthFactor>(X(current_idx), A(bias_index(config_.baro, current_idx)), azim, config_.antenna_ned, azim_noise);
                }
                if (std::isfinite(elev)) {
                    graph.emplace_shared<fgo_factors::ElevationFactor>(X(current_idx), E(bias_index(config_.baro, current_idx)), elev, config_.antenna_ned, elev_noise);
                }
            }

        SolveResult solve() {
            gtsam::LevenbergMarquardtOptimizer optimizer(graph, guess, params);
            const gtsam::Values result = optimizer.optimize();
            return {result, static_cast<int>(optimizer.iterations()), optimizer.error()};
        }

        private:
            FgoConfig config_;

            gtsam::NonlinearFactorGraph graph;
            gtsam::LevenbergMarquardtParams params;
            gtsam::Values guess;

            int current_idx = 0;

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

            void advance_bias(gtsam::Key key, gtsam::Key next_key, SensorConfig& sensor, double dt) {
                if (sensor.is_rw()){
                    const auto walk = gtsam::noiseModel::Isotropic::Sigma(1, sensor.bias_rw * std::sqrt(dt));
                    graph.emplace_shared<gtsam::BetweenFactor<double>>(key, next_key, 0.0, walk);
                    guess.insert(next_key, sensor.init_bias);
                }
            }

    };
}

