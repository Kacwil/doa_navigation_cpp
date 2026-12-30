#pragma once
#include <Eigen/Dense>
#include <iostream>
#include <cmath>
#include "helper.hpp"

constexpr int N = 13;
using StateVec = Eigen::Matrix<double, N, 1>;
using StateMat = Eigen::Matrix<double, N, N>;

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

    KalmanFilter(
        const ImuConfig& imu, 
        const SensorConfig& baro, 
        const RangeConfig& range, 
        const SensorConfig& azim, 
        const SensorConfig& elev) :
        sensor_imu_(imu), 
        sensor_baro_(baro), 
        sensor_range_(range), 
        sensor_range_slice(range), 
        sensor_azim_(azim), 
        sensor_elev_(elev) {}

    void predict(const Eigen::Vector3d& acc, double dt) {
        StateMat F = StateMat::Identity();
        StateMat Q = StateMat::Zero();

        F.block<9,9>(0,0) = Kinematics::get_F(dt);
        Q.block<9,9>(0,0) = Kinematics::get_Q(dt, sensor_imu_);

        // Add rw bias uncertainty. For IMU this is handled inside of get_Q.
        for (const SensorConfig& s : {sensor_baro_, sensor_range_slice, sensor_azim_, sensor_elev_}) {
            Q(s.bias_idx, s.bias_idx) = s.bias_rw * s.bias_rw * dt;
        }
        
        x = F * x;
        x.head<9>() += Kinematics::get_G(dt) * acc;
        P = F * P * F.transpose() + Q;
    }

    UpdateResult update_barometer(const double z_baro){
        Eigen::Matrix<double, 1, 1> innovation(z_baro - (-x[2] + x[sensor_baro_.bias_idx]));
        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
    
        H[2] = -1;
        H[sensor_baro_.bias_idx] = 1;

        return update<1>(innovation, H, sensor_baro_.R(), sensor_baro_.gate);
    }

    UpdateResult update_rangefinder(const double z_range){
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        double slant_range = rel_position.norm();

        if (slant_range < 0.1) {return UpdateResult{};}

        Eigen::Matrix<double, 1, 1> innovation(z_range - (slant_range + x[sensor_range_.bias_idx]));
        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();

        H[sensor_range_.bias_idx] = 1;
        H.block<1,3>(0,0) = rel_position.transpose() / slant_range;

        return update<1>(innovation, H, sensor_range_.R(slant_range), sensor_range_.gate);
    }

    UpdateResult update_azimuth(const double z_azimuth_deg) {
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        const double horiz_sq = rel_position.head<2>().squaredNorm();

        if (horiz_sq < (0.1*0.1)) {return UpdateResult{};}

        const double predicted = std::atan2(rel_position[1], rel_position[0]) + x[sensor_azim_.bias_idx];
        const Eigen::Matrix<double, 1, 1> innovation(wrap_pi(z_azimuth_deg * kDegToRad - predicted));

        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();
        H(0, 0) = -rel_position[1]  / horiz_sq;
        H(0, 1) =  rel_position[0] / horiz_sq;
        H(0, sensor_azim_.bias_idx) = 1.0;

        return update<1>(innovation, H, sensor_azim_.R(), sensor_azim_.gate);
    }

    UpdateResult update_elevation(const double z_elevation_deg) {
        const Eigen::Vector3d rel_position = x.head<3>() - antenna_position_NED;
        const double horiz = rel_position.head<2>().norm();
        if (horiz < 0.1) {return UpdateResult{};}

        const double slant_sq = rel_position.squaredNorm();
        const double predicted = std::atan2(-rel_position[2], horiz) + x[sensor_elev_.bias_idx];
        const Eigen::Matrix<double, 1, 1> innovation(z_elevation_deg * kDegToRad - predicted);

        Eigen::Matrix<double, 1, N> H = Eigen::Matrix<double, 1, N>::Zero();

        H(0, 0) = (rel_position[2]*rel_position[0]) / (horiz * slant_sq);
        H(0, 1) = (rel_position[2]*rel_position[1]) / (horiz * slant_sq);
        H(0, 2) = -(horiz) / (slant_sq);
        H(0, sensor_elev_.bias_idx) = 1.0;

        return update<1>(innovation, H, sensor_elev_.R(), sensor_elev_.gate);
    }

    private:

        const ImuConfig sensor_imu_;
        const SensorConfig sensor_baro_;
        const RangeConfig sensor_range_;
        const SensorConfig sensor_range_slice;
        const SensorConfig sensor_azim_;
        const SensorConfig sensor_elev_;

        // M = measurement dimension
        template <int M>
        UpdateResult update(const Eigen::Matrix<double, M, 1>& innovation,
                            const Eigen::Matrix<double, M, N>& H,
                            const Eigen::Matrix<double, M, M>& R,
                            double gate) {

            const Eigen::Matrix<double, M, M> S = H * P * H.transpose() + R;

            const auto ldlt = S.ldlt();
            const double nis = innovation.dot(ldlt.solve(innovation));

            UpdateResult result;
            result.innovation = innovation;
            result.NIS = nis;
            
            if (!(nis <= gate)) {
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


