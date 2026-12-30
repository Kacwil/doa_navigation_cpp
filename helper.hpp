#pragma once
#include <cmath>
#include <Eigen/Dense>
#include <algorithm>

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

inline double wrap_pi(double angle) {
    return std::remainder(angle, 2.0 * kPi);   // result in [-pi, pi]
}

struct ImuConfig {
    double sigma = 0.0;       // measurement noise std dev
    double bias_rw = 0.0;     // bias random walk, 0 = constant
    double init_sigma = 0.0;
    Eigen::Vector3d init_bias = Eigen::Vector3d::Zero();
};

struct SensorConfig {
    // Azimuth and elevation treated as separate sensors. IMU has own struct (see above).
    double sigma =      0.01;      // measurement noise std dev
    double bias_rw =    0.001;      // bias random walk [m/sqrt(s)], 0 = constant
    double gate =       10.0;       // NIS threshold, must match the sensor's M
    int bias_idx;
    double init_bias =  0.0;
    double init_sigma = 0.01;

    Eigen::Matrix<double, 1, 1> R() const {
        return Eigen::Matrix<double, 1, 1>{sigma * sigma};
    }

    bool is_rw() const {return (bias_rw != 0.0);}
};

struct RangeConfig : SensorConfig {
    double max_range = 200.0;
    double sigma_range_factor = 3.0;

    double get_sigma_at_range(double range) const {
        return sigma * (1.0 + sigma_range_factor * std::min(range / max_range, 1.0));
    }

    Eigen::Matrix<double, 1, 1> R(double range) const {
        const double s = get_sigma_at_range(range);
        return Eigen::Matrix<double, 1, 1>{s * s};
    }
};

namespace Kinematics {
    // Kinematic model used for both EKFs and FGOs.
    
    inline Eigen::Matrix<double, 9, 9> get_F(double dt) {
        // Kinematic process matrix [pos, vel, accel_bias]

        Eigen::Matrix<double, 9, 9> F = Eigen::Matrix<double, 9, 9>::Identity();
        const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

        F.block<3,3>(0,3) = I3 * dt;
        F.block<3,3>(0,6) = -0.5 * I3 * dt * dt;
        F.block<3,3>(3,6) = -I3 * dt;
        return F;
    }

    inline Eigen::Matrix<double, 9, 3> get_G(double dt) {
        Eigen::Matrix<double, 9, 3> G = Eigen::Matrix<double, 9, 3>::Zero();
        G.block<3,3>(0,0) = Eigen::Matrix<double, 3, 3>::Identity() * 0.5 * dt* dt;
        G.block<3,3>(3,0) = Eigen::Matrix<double, 3, 3>::Identity() * dt;
        return G;
    }

    inline Eigen::Matrix<double, 9, 9> get_Q(double dt, ImuConfig imu) {

        const Eigen::Matrix<double, 3, 3> Q_process = Eigen::Matrix<double, 3, 3>::Identity() * imu.sigma * imu.sigma;
        const Eigen::Matrix<double, 9, 3> G = get_G(dt);
        
        Eigen::Matrix<double, 9, 9> Q = G * Q_process * G.transpose();
        Q.block<3,3>(6,6) += imu.bias_rw * imu.bias_rw * dt * Eigen::Matrix3d::Identity();

        return Q;
    }
}