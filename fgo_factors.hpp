#pragma once
#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/nonlinear/CustomFactor.h>
#include "helper.hpp"
#include <algorithm>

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