#include <Eigen/Dense>
#include <iostream>
#include <cmath>

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;

inline double wrap_pi(double angle) {
    return std::remainder(angle, 2.0 * kPi);   // result in [-pi, pi]
}

constexpr int N = 13;
using StateVec = Eigen::Matrix<double, N, 1>;
using StateMat = Eigen::Matrix<double, N, N>;

Eigen::Matrix<double, 9, 9> get_F(double dt) {
    // Kinematic process matrix [pos, vel, accel_bias]

    Eigen::Matrix<double, 9, 9> F = Eigen::Matrix<double, 9, 9>::Identity();
    const Eigen::Matrix3d I3 = Eigen::Matrix3d::Identity();

    F.block<3,3>(0,3) = I3 * dt;
    F.block<3,3>(0,6) = -0.5 * I3 * dt * dt;
    F.block<3,3>(3,6) = -I3 * dt;
    return F;
}

Eigen::Matrix<double, 9, 3> get_G(double dt) {
    Eigen::Matrix<double, 9, 3> G = Eigen::Matrix<double, 9, 3>::Zero();
    G.block<3,3>(0,0) = Eigen::Matrix<double, 3, 3>::Identity() * 0.5 * dt* dt;
    G.block<3,3>(3,0) = Eigen::Matrix<double, 3, 3>::Identity() * dt;
    return G;
}

Eigen::Matrix<double, 9, 9> get_Q(double dt, double sigma_imu_mps2, double rw_imu_sqrt_s) {

    const Eigen::Matrix<double, 3, 3> Q_process = Eigen::Matrix<double, 3, 3>::Identity() * sigma_imu_mps2 * sigma_imu_mps2;
    const Eigen::Matrix<double, 9, 3> G = get_G(dt);
    
    Eigen::Matrix<double, 9, 9> Q = G * Q_process * G.transpose();
    Q.block<3,3>(6,6) += rw_imu_sqrt_s * rw_imu_sqrt_s * dt * Eigen::Matrix3d::Identity();

    return Q;
}

struct SensorConfig {
    // Azimuth and elevation treated as separate sensors.
    double sigma;     // measurement noise std dev
    double bias_rw;   // bias random walk [m/sqrt(s)], 0 = constant
    double gate;      // NIS threshold, must match the sensor's M
    int bias_idx;

    Eigen::Matrix<double, 1, 1> R() const {
        return Eigen::Matrix<double, 1, 1>{sigma * sigma};
    }
};


struct UpdateResult {
    bool success = false;
    double NIS = 0.0; 
    Eigen::Matrix<double, Eigen::Dynamic, 1, 0, 2> innovation;
};

struct KalmanFilter {
    StateVec x = StateVec::Zero();
    StateMat P = StateMat::Zero();

    /*
    States in x:
    0-2 position NED
    3-5 velocity NED
    6-8 acceleration bias NED
    9   barometer rw bias (height [meter])
    10  rangefinder rw bias
    11  azimuth rw bias
    12  elevation rw bias
    13+ other elevation states
    */  

    Eigen::Vector3d antenna_position_NED = Eigen::Vector3d(0.0, 0.0, -0.20);

    double imu_sigma = 0.1;
    double imu_bias_rw = 0.1; 

    SensorConfig sensor_baro{0.1, 0.1, 6.63, 9};
    SensorConfig sensor_range{0.1, 0.1, 6.63, 10};
    SensorConfig sensor_azim{0.75 * kDegToRad, 0.1 * kDegToRad, 6.63, 11};
    SensorConfig sensor_elev{1.5 * kDegToRad, 0.1 * kDegToRad, 6.63, 12};

    void predict(const Eigen::Vector3d& acc, double dt) {
        StateMat F = StateMat::Identity();
        StateMat Q = StateMat::Zero();

        F.block<9,9>(0,0) = get_F(dt);
        Q.block<9,9>(0,0) = get_Q(dt, imu_sigma, imu_bias_rw);

        // Add rw bias uncertainty. For IMU this is handled inside of get_Q.
        for (const SensorConfig& s : {sensor_baro, sensor_range, sensor_azim, sensor_elev}) {
            Q(s.bias_idx, s.bias_idx) = s.bias_rw * s.bias_rw * dt;
        }
        
        x = F * x;
        x.head<9>() += get_G(dt) * acc;
        P = F * P * F.transpose() + Q;
    }

    UpdateResult update_barometer(const double z_baro){
        Eigen::Matrix<double, 1, 1> innovation(z_baro - (-x[2] + x[sensor_baro.bias_idx]));
        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
    
        H[2] = -1;
        H[sensor_baro.bias_idx] = 1;

        return update<1>(innovation, H, sensor_baro);
    }

    UpdateResult update_rangefinder(const double z_range){
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        double slant_range = rel_position.norm();

        if (slant_range < 0.1) {return UpdateResult{};}

        Eigen::Matrix<double, 1, 1> innovation(z_range - (slant_range + x[sensor_range.bias_idx]));
        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();

        H[sensor_range.bias_idx] = 1;
        H.block<1,3>(0,0) = rel_position.transpose() / slant_range;

        return update<1>(innovation, H, sensor_range);
    }

    UpdateResult update_azimuth(const double z_azimuth_deg) {
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        const double horiz_sq = rel_position.head<2>().squaredNorm();

        if (horiz_sq < (0.1*0.1)) {return UpdateResult{};}

        const double predicted = std::atan2(rel_position[1], rel_position[0]) + x[sensor_azim.bias_idx];
        const Eigen::Matrix<double, 1, 1> innovation(wrap_pi(z_azimuth_deg * kDegToRad - predicted));

        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
        H(0, 0) = -rel_position[1]  / horiz_sq;
        H(0, 1) =  rel_position[0] / horiz_sq;
        H(0, sensor_azim.bias_idx) = 1.0;

        return update<1>(innovation, H, sensor_azim);
    }

    UpdateResult update_elevation(const double z_elevation_deg) {
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        const double horiz = rel_position.head<2>().norm();
        if (horiz < 0.1) {return UpdateResult{};}

        const double slant_sq = rel_position.squaredNorm();
        const double predicted = std::atan2(-rel_position[2], horiz) + x[sensor_elev.bias_idx];
        const Eigen::Matrix<double, 1, 1> innovation(z_elevation_deg * kDegToRad - predicted);

        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();

        H(0, 0) = (rel_position[2]*rel_position[0]) / (horiz * slant_sq);
        H(0, 1) = (rel_position[2]*rel_position[1]) / (horiz * slant_sq);
        H(0, 2) = -(horiz) / (slant_sq);
        H(0, sensor_elev.bias_idx) = 1.0;

        return update<1>(innovation, H, sensor_elev);
    }

    private:
        // M = measurement dimension
        template <int M>
        UpdateResult update(const Eigen::Matrix<double, M, 1>& innovation, 
                            const Eigen::Matrix<double, M, N>& H,
                            const SensorConfig sensor) {

            const Eigen::Matrix<double, M, M> R = sensor.R();
            const Eigen::Matrix<double, M, M> S = H * P * H.transpose() + R;

            const auto ldlt = S.ldlt();
            const double nis = innovation.dot(ldlt.solve(innovation));

            UpdateResult result;
            result.innovation = innovation;
            result.NIS = nis;
            
            if (!(nis <= sensor.gate)) {
                return result;
            }
            
            Eigen::Matrix<double, N, M> K = ldlt.solve(H * P).transpose();
            x += K * innovation;
            
            // Joseph form:
            const StateMat I_KH = StateMat::Identity() - K * H;
            P = I_KH * P * I_KH.transpose() + K * R * K.transpose();
            
            result.success = true;
            return result;
        }

};


