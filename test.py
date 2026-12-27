import numpy as np
import ekf_cpp

# 5 seconds: IMU every 10 ms, barometer every 100 ms
t_us, types, values = [], [], []
for k in range(500):
    t = k * 10_000                          # microseconds
    t_us.append(t); types.append(0); values.append([0.0, 0.0, 0.0])            # IMU: standing still
    if k % 10 == 0:
        t_us.append(t); types.append(1); values.append([5.0, np.nan, np.nan])  # baro: 5 m up

t_us = np.array(t_us, dtype=np.int64)
types = np.array(types, dtype=np.int32)
values = np.array(values)
valids = np.ones(len(t_us), dtype=bool)

x0 = np.zeros(13)
x0[2] = -4.0                                # wrong on purpose: 4 m up, not 5
P0 = np.eye(13) * 0.01
P0[2, 2] = 1.0                              # height is uncertain
antenna = np.array([0.0, 0.0, -0.2])

out = ekf_cpp.run_ekf(t_us, types, values, valids, x0, P0, antenna)

print("height at start:", -out["x"][0, 2])
print("height at end:  ", -out["x"][-1, 2])
print("baro accepted:  ", np.sum(out["status"] == 1), "of", np.sum(types == 1))