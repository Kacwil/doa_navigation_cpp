#pragma once
#include <cstdint>
#include <limits>
#include <stdexcept>
#include "kalman_filter.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/BetweenFactor.h>
#include <iostream>
#include <gtsam/geometry/Point3.h>
#include <gtsam/nonlinear/CustomFactor.h>

enum class SensorType : std::int32_t {Imu = 0, Baro = 1, Range = 2, Azimuth = 3, Elevation = 4};
enum class Status : std::int32_t {NotUsed = 0, Accepted = 1, Skipped = 2};





class RangeFactor : public gtsam::NoiseModelFactorN<gtsam::Point3> {
    using Base = gtsam::NoiseModelFactorN<gtsam::Point3>;
    double z_range_;
    gtsam::Point3 antenna_;

public:
    using Base::evaluateError;

    RangeFactor(gtsam::Key key, double z_range, const gtsam::Point3& antenna, const gtsam::SharedNoiseModel& noise)
        : Base(noise, key), z_range_(z_range), antenna_(antenna) {}

    gtsam::Vector evaluateError(const gtsam::Point3& position, gtsam::OptionalMatrixType H) const override {
        const gtsam::Point3 rel = position - antenna_;
        const double range = rel.norm();
        if (H) *H = rel.transpose() / range;
        return gtsam::Vector1(range - z_range_);
    }
};

class FgoRunner {
    public:
        Status add_factor(std::int64_t t_us, SensorType type, const double* values, bool valid) {
            switch (type)
            {
            case SensorType::Imu:
                /* code */
                break;
            case SensorType::Baro:
            break;
            case SensorType::Range:
            break;
            case SensorType::Azimuth:
            break;
            case SensorType::Elevation:
            break;
            
            default:
                throw std::invalid_argument("unknown sensor type");
            }
        
        
        }

    private:
        gtsam::NonlinearFactorGraph graph;

};