#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <algorithm>
#include "filter_runner.hpp"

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
    Array<double> antenna_ned
) {

    const py::ssize_t K = t_us.shape(0);   // number of events
    const py::ssize_t n = N;               // number of states (13)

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

    EkfRunner runner;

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

PYBIND11_MODULE(ekf_cpp, m) {
    m.def("run_ekf", &run_ekf, py::arg("timestamps_us"), py::arg("sensor_types"), py::arg("values"),
          py::arg("valids"), py::arg("x0"), py::arg("P0"),
          py::arg("antenna_ned"));
}