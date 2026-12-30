#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <algorithm>
#include "ekf_runner.hpp"
#include "fgo_factors.hpp"
#include "fgo.hpp"


namespace py = pybind11;

template <typename T>
using Array = py::array_t<T, py::array::c_style | py::array::forcecast>;

py::dict run_ekf(
    Array<std::int64_t> t_us,
    Array<std::int32_t> types,
    Array<double> values,
    Array<bool> valids,    
    Array<double> x0,
    Array<double> P0,
    Array<double> antenna_ned,
    const ImuConfig& imu_config,
    SensorConfig& baro_config,
    RangeConfig& range_config,
    SensorConfig& azim_config,
    SensorConfig& elev_config
) {

    // Hardcoded values for EKF
    baro_config.bias_idx = 9;
    range_config.bias_idx = 10;
    azim_config.bias_idx = 11;
    elev_config.bias_idx = 12;

    const py::ssize_t K = t_us.shape(0);   // number of events
    const py::ssize_t n = 13;               // number of EKF states

    // boring checks.
    if (t_us.ndim() != 1) {throw std::invalid_argument("timestamps must be 1D");}
    if (types.ndim() != 1 || types.shape(0) != K || valids.ndim() != 1 || valids.shape(0) != K ||
    values.ndim() != 2 || values.shape(0) != K || values.shape(1) != 3) {throw std::invalid_argument("expected types (K,), values (K,3), valids (K,)");}
    if (x0.ndim() != 1 || x0.shape(0) != n || P0.ndim() != 2 || P0.shape(0) != n || P0.shape(1) != n) {throw std::invalid_argument("expected x0 (N,), P0 (N,N)");}
    if (antenna_ned.ndim() != 1 || antenna_ned.shape(0) != 3) {throw std::invalid_argument("expected antenna_ned (3,)");}

    py::array_t<std::uint8_t> status(K);
    py::array_t<double> nis(K);
    py::array_t<double> x({K, n});
    py::array_t<double> P({K, n, n});

    EkfRunner runner{imu_config, baro_config, range_config, azim_config, elev_config};

    // Eigen::Map doesn't copy:
    runner.kf.antenna_position_NED = Eigen::Map<const Eigen::Vector3d>(antenna_ned.data());
    runner.kf.x = Eigen::Map<const StateVec>(x0.data());
    runner.kf.P = Eigen::Map<const StateMat>(P0.data());

    for (py::ssize_t k = 0; k < K; ++k) {
        status.mutable_at(k) = static_cast<std::uint8_t>(runner.step(t_us.at(k), static_cast<SensorType>(types.at(k)), values.data(k, 0), valids.at(k), nis.mutable_at(k)));
        std::copy_n(runner.kf.x.data(), n, x.mutable_data(k, 0));
        std::copy_n(runner.kf.P.data(), n * n, P.mutable_data(k, 0, 0));
    }

    py::dict out;
    out["status"] = status; out["nis"] = nis; out["x"] = x; out["P"] = P;
    return out;
}


using gtsam::symbol_shorthand::X;
using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::R;
using gtsam::symbol_shorthand::A;
using gtsam::symbol_shorthand::E;


py::dict run_smoother(
    Array<double> time_s,        // (n,)
    Array<double> controls,      // (n-1, 6)  delta p, delta v
    Array<double> baro,          // (n,)
    Array<double> range,         // (n,)
    Array<double> doa,           // (n, 2)    azimuth, elevation
    Array<double> x0, 
    Array<double> P0, 
    Array<double> antenna_ned,
    const ImuConfig& imu_config,
    const SensorConfig& baro_config,
    const RangeConfig& range_config,
    const SensorConfig& azim_config,
    const SensorConfig& elev_config) 
    {

    const py::ssize_t K = time_s.shape(0);   // number of events
    const py::ssize_t n = 9;                 // number of FGO states (9)
    const py::ssize_t num_biases = 4;   // baro, range, azimuth, elevation

    // Boring checks
    if (time_s.ndim() != 1) throw std::invalid_argument("time_s must be 1D");
    if (controls.ndim() != 2 || controls.shape(0) != K - 1 || controls.shape(1) != 6)
        throw std::invalid_argument("expected controls (n-1, 6)");

    const gtsam::Vector9 x_start  = Eigen::Map<const gtsam::Vector9>(x0.data());
    const gtsam::Matrix99 P_start = Eigen::Map<const gtsam::Matrix99>(P0.data());
    const gtsam::Vector3 antenna  = Eigen::Map<const gtsam::Vector3>(antenna_ned.data());
    const nav::FgoConfig config{imu_config, baro_config, range_config, azim_config, elev_config, antenna};

    nav::SmootherOffline smoother{x_start, P_start, config};

    for (py::ssize_t k = 0; k < K; k++) {
        if (k > 0) {
            const double dt = time_s.at(k) - time_s.at(k-1);
            const gtsam::Vector3 delta_p = Eigen::Map<const gtsam::Vector3>(controls.data(k-1, 0));
            const gtsam::Vector3 delta_v = Eigen::Map<const gtsam::Vector3>(controls.data(k-1, 3));
            smoother.builder.advance_grid(dt, delta_p, delta_v);
        }
        smoother.builder.apply_measurements_to_grid(baro.at(k), range.at(k), doa.at(k, 0), doa.at(k, 1));
    }

    const nav::SolveResult solve_result = smoother.solve();
    const gtsam::Values& result = solve_result.values;

    py::array_t<double> x({K, n});
    py::array_t<double> biases({K, num_biases});

    for (py::ssize_t k = 0; k < K; k++) {
        const gtsam::Vector9 state = result.at<gtsam::Vector9>(X(k));
        std::copy_n(state.data(), n, x.mutable_data(k, 0));

        biases.mutable_at(k, 0) = result.at<double>(B(nav::bias_index(baro_config, k)));
        biases.mutable_at(k, 1) = result.at<double>(R(nav::bias_index(range_config, k)));
        biases.mutable_at(k, 2) = result.at<double>(A(nav::bias_index(azim_config, k)));
        biases.mutable_at(k, 3) = result.at<double>(E(nav::bias_index(elev_config, k)));
    }
    
    py::dict out;
    out["states"] = x; out["biases"] = biases;
    return out;
}

py::dict run_smoother_online(
    Array<double> time_s,        // (n,)
    Array<double> controls,      // (n-1, 6)  delta p, delta v
    Array<double> baro,          // (n,)
    Array<double> range,         // (n,)
    Array<double> doa,           // (n, 2)    azimuth, elevation
    Array<double> x0, 
    Array<double> P0, 
    Array<double> antenna_ned,
    const ImuConfig& imu_config,
    const SensorConfig& baro_config,
    const RangeConfig& range_config,
    const SensorConfig& azim_config,
    const SensorConfig& elev_config) 
    {

    const py::ssize_t K = time_s.shape(0);   // number of events
    const py::ssize_t n = 9;                 // number of FGO states (9)
    const py::ssize_t num_biases = 4;   // baro, range, azimuth, elevation

    // Boring checks
    if (time_s.ndim() != 1) throw std::invalid_argument("time_s must be 1D");
    if (controls.ndim() != 2 || controls.shape(0) != K - 1 || controls.shape(1) != 6)
        throw std::invalid_argument("expected controls (n-1, 6)");

    const gtsam::Vector9 x_start  = Eigen::Map<const gtsam::Vector9>(x0.data());
    const gtsam::Matrix99 P_start = Eigen::Map<const gtsam::Matrix99>(P0.data());
    const gtsam::Vector3 antenna  = Eigen::Map<const gtsam::Vector3>(antenna_ned.data());
    const nav::FgoConfig config{imu_config, baro_config, range_config, azim_config, elev_config, antenna};

    nav::SmootherOnline smoother{x_start, P_start, config};
    py::array_t<double> x({K, n});

    for (py::ssize_t k = 0; k < K; k++) {
        if (k > 0) {
            const double dt = time_s.at(k) - time_s.at(k-1);
            const gtsam::Vector3 delta_p = Eigen::Map<const gtsam::Vector3>(controls.data(k-1, 0));
            const gtsam::Vector3 delta_v = Eigen::Map<const gtsam::Vector3>(controls.data(k-1, 3));
            smoother.builder.advance_grid(dt, delta_p, delta_v);
        }
        smoother.builder.apply_measurements_to_grid(baro.at(k), range.at(k), doa.at(k, 0), doa.at(k, 1));
        const gtsam::Vector9 state = smoother.step();
        std::copy_n(state.data(), n, x.mutable_data(k, 0));
    }

    py::dict out;
    out["states"] = x;
    return out;
}

PYBIND11_MODULE(nav_cpp, m) {

    py::class_<SensorConfig>(m, "SensorConfig")
        .def(py::init<>())
        .def_readwrite("sigma", &SensorConfig::sigma)
        .def_readwrite("bias_rw", &SensorConfig::bias_rw)
        .def_readwrite("gate", &SensorConfig::gate)
        .def_readwrite("init_bias", &SensorConfig::init_bias)
        .def_readwrite("init_sigma", &SensorConfig::init_sigma);

    py::class_<ImuConfig>(m, "ImuConfig")
        .def(py::init<>())
        .def_readwrite("sigma", &ImuConfig::sigma)
        .def_readwrite("bias_rw", &ImuConfig::bias_rw);


    py::class_<RangeConfig>(m, "RangeConfig")
        .def(py::init<>())
        .def_readwrite("sigma", &RangeConfig::sigma)
        .def_readwrite("bias_rw", &RangeConfig::bias_rw)
        .def_readwrite("gate", &RangeConfig::gate)
        .def_readwrite("init_bias", &RangeConfig::init_bias)
        .def_readwrite("init_sigma", &RangeConfig::init_sigma)
        .def_readwrite("max_range", &RangeConfig::max_range)
        .def_readwrite("sigma_range_factor", &RangeConfig::sigma_range_factor);

    m.def("run_ekf", &run_ekf, py::arg("timestamps_us"), py::arg("sensor_types"), py::arg("values"),
          py::arg("valids"), py::arg("x0"), py::arg("P0"),
          py::arg("antenna_ned"),
          py::arg("imu"), py::arg("baro"), py::arg("range"), py::arg("azim"), py::arg("elev"));

    m.def("run_smoother", &run_smoother, py::arg("time_s"), py::arg("controls"), py::arg("baro"),
          py::arg("range"), py::arg("doa"), py::arg("x0"), py::arg("P0"), py::arg("antenna_ned"),
            py::arg("imu_config"), py::arg("baro_config"), py::arg("range_config"), py::arg("azim_config"), py::arg("elev_config"));

    m.def("run_isam2_online", &run_smoother_online, py::arg("time_s"), py::arg("controls"), py::arg("baro"),
          py::arg("range"), py::arg("doa"), py::arg("x0"), py::arg("P0"), py::arg("antenna_ned"),
            py::arg("imu_config"), py::arg("baro_config"), py::arg("range_config"), py::arg("azim_config"), py::arg("elev_config"));
}