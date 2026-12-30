# UAV landing navigation in C++: EKF and factor graph smoothers

Estimates the position of a UAV during landing by combining an IMU with a barometer, a rangefinder and
direction-of-arrival angles (azimuth and elevation) measured by an antenna array on the ground.

I wrote this mainly to strengthen my C++. It is a port of the Python estimators from my as of yet unpublished master's thesis, which I used as
the reference to check it against.

There are three estimators, all callable from Python:

| Estimator | Method | Python function |
|---|---|---|
| EKF | 13-state extended Kalman filter with outlier gating | `run_ekf` |
| Offline smoother | Factor graph over the whole flight, Levenberg-Marquardt (GTSAM) | `run_smoother` |
| Online smoother | Same factor graph, updated at every time step with iSAM2 (GTSAM) | `run_isam2_online` |

## Results

Median over 10 noise seeds of one simulated 32 s landing flight. Position error is the RMS over the whole flight.

| | Position error, Python | Position error, C++ | Time, Python | Time, C++ |
|---|---|---|---|---|
| EKF | 4.12 m | 4.12 m | 364 ms | 12 ms |
| Offline smoother | 1.57 m | 1.76 m | 2416 ms | 776 ms |
| Online smoother | 4.23 m | 3.99 m | 6398 ms | 3430 ms |

- **EKF:** the same model in both languages, with the same results.
- **Offline smoother:** the models differ slightly here. In C++, the barometer and rangefinder biases follow a random
  walk, while Python keeps them constant. C++ also calculates the rangefinder noise from the measurement, while Python
  uses the range from a preliminary smoother pass. With both differences removed, both give a median error of 2.65 m.
  The speedup is smaller than for the EKF, probably because the Python version already does its heavy work in compiled
  NumPy and SciPy code.
- **Online smoother:** the two use different approaches. C++ uses iSAM2 and updates at every time step, about 6 ms each
  on average. Python solves all data so far again once per second, about 200 ms each, and relies on the IMU in between.
  C++ therefore takes about half the total time while updating about 17 times as often.

The offline smoother is the most accurate because it also uses later measurements. The two online methods cannot, and
there the EKF comes close to the smoother at a fraction of the cost.

## Model

- Navigation state: position, velocity and accelerometer bias, in north-east-down (NED) coordinates.
- Each of the other sensors has its own bias, modelled as a random walk. In the smoothers, setting `bias_rw = 0` makes
  it a single constant.
- Rangefinder noise grows with distance.
- The smoothers use a robust (Cauchy) loss on azimuth and elevation.

## Build

Needs CMake, a C++17 compiler, Python, pybind11 and GTSAM. Developed on Windows with MSVC 2019, Python 3.13 and
GTSAM 4.3.0 from conda. Other platforms are untested.

Download the code and create a conda environment with the libraries:

```powershell
git clone https://github.com/Kacwil/kalman_cpp.git
cd kalman_cpp
conda create -n nav -c conda-forge python=3.13 gtsam=4.3.0 pybind11 eigen numpy
conda activate nav
```

Then build, in the same PowerShell terminal:

```powershell
cmake -S . -B build_fgo -A x64 "-DCMAKE_PREFIX_PATH=$env:CONDA_PREFIX\Library" "-Dpybind11_DIR=$(python -m pybind11 --cmakedir)"
cmake --build build_fgo --config Release
$env:PYTHONPATH = "$PWD\build_fgo\Release"
```

Build in Release, because the conda version of GTSAM is a release build.

## Use from Python

A drone standing still 5 m up, with a start height that is 1 m too low:

```python
import numpy as np
import nav_cpp


def sensor(sigma, bias_rw, gate=6.63):
    s = nav_cpp.SensorConfig()
    s.sigma, s.bias_rw, s.gate = sigma, bias_rw, gate
    return s


imu = nav_cpp.ImuConfig()
imu.sigma, imu.bias_rw = 0.1, 0.01

range_finder = nav_cpp.RangeConfig()
range_finder.sigma, range_finder.bias_rw, range_finder.gate = 5.0, 0.05, 6.63

n = 50
t_us = np.arange(n) * 100_000                       # microseconds
types = np.ones(n, dtype=np.int32)                  # 0 IMU, 1 baro, 2 range, 3 azimuth, 4 elevation
values = np.column_stack([np.full(n, 5.0), np.zeros(n), np.zeros(n)])
valids = np.ones(n, dtype=bool)

x0 = np.zeros(13)
x0[2] = -4.0                                        # NED: height is -x[2]
P0 = np.eye(13) * 0.01
P0[2, 2] = 1.0

out = nav_cpp.run_ekf(t_us, types, values, valids, x0, P0, np.array([0.0, 0.0, -0.2]),
                      imu, sensor(0.1, 0.01), range_finder,
                      sensor(np.deg2rad(0.75), 1e-3), sensor(np.deg2rad(1.5), 1e-3))

print("height:", -out["x"][0, 2], "->", -out["x"][-1, 2])
```

Units: `run_ekf` takes angle measurements in degrees and the smoothers take them in radians. Angle sigmas are always in
radians.

## Files

| File | Contents |
|---|---|
| `helper.hpp` | Sensor settings and the motion model shared by all estimators |
| `kalman_filter.hpp`, `ekf_runner.hpp` | The EKF and its event loop |
| `fgo_factors.hpp` | GTSAM factors for the IMU, barometer, range, azimuth and elevation |
| `fgo.hpp` | Graph building, offline and online smoothers |
| `bindings.cpp` | The Python module `nav_cpp` |
| `jacobian_test.cpp`, `fgo_test.cpp` | Numerical check of the Jacobians, and a small smoother test |

## Built with

- [GTSAM](https://github.com/borglab/gtsam): factor graphs, Levenberg-Marquardt and iSAM2
- [Eigen](https://eigen.tuxfamily.org): linear algebra
- [pybind11](https://github.com/pybind/pybind11): Python bindings

The online smoother uses the iSAM2 algorithm: M. Kaess et al., "iSAM2: Incremental smoothing and mapping using the
Bayes tree", *The International Journal of Robotics Research*, 31(2), 2012.

## Limitations

- No attitude estimation: accelerations must already be rotated to NED, with gravity removed.
- The results come from one simulated flight. The flight data and the Python reference are not in this repository.
- The EKF skips azimuth and elevation when the estimate is within 10 cm horizontally of the antenna, where azimuth is
  undefined. The Python version does not, so the two can differ there.
- The smoothers set the range noise from the measured range, which adds a small bias.
- The online smoother keeps the whole flight in memory. A fixed-lag window would keep the cost constant on long flights.
