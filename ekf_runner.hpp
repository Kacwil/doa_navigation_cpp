#pragma once
#include <cstdint>
#include <limits>
#include <stdexcept>
#include "kalman_filter.hpp"

enum class SensorType : std::int32_t {Imu = 0, Baro = 1, Range = 2, Azimuth = 3, Elevation = 4};
enum class Status : std::int32_t {NotUsed = 0, Accepted = 1, Gated = 2, Skipped = 3};

class EkfRunner {
    public:

        KalmanFilter kf;

        EkfRunner(
            const ImuConfig& imu, 
            const SensorConfig& baro, 
            const SensorConfig& range, 
            const SensorConfig& azim, 
            const SensorConfig& elev) : kf{imu, baro, range, azim, elev} {}

        Status step(std::int64_t t_us, SensorType type, const double* values, bool valid, double& nis) {
            nis = std::numeric_limits<double>::quiet_NaN();

            if (has_started) {
                if (t_us < last_t_us_) throw std::invalid_argument("timestamps must be sorted");
                const double dt = (t_us - last_t_us_) * 1e-6;
                if (dt > 0.0) {kf.predict(acc_, dt);}
            }

            has_started = true;
            last_t_us_ = t_us;
            
            if (!valid) {return Status::NotUsed;}
            UpdateResult result;

            switch(type) {
                case SensorType::Imu:
                    acc_ = Eigen::Vector3d(values[0], values[1], values[2]);
                    return Status::NotUsed;
                case SensorType::Baro:
                    result = kf.update_barometer(values[0]); break;
                case SensorType::Range:
                    result = kf.update_rangefinder(values[0]); break;
                case SensorType::Azimuth:
                    result = kf.update_azimuth(values[0]); break;
                case SensorType::Elevation:
                    result = kf.update_elevation(values[0]); break;
                default:
                    throw std::invalid_argument("unknown sensor type");
            }

            if (result.innovation.size() == 0) return Status::Skipped;
            nis = result.NIS;
            return result.success ? Status::Accepted : Status::Gated;
            }

    private:
        bool has_started = false;
        std::int64_t last_t_us_ = 0;
        Eigen::Vector3d acc_ = Eigen::Vector3d::Zero();
};