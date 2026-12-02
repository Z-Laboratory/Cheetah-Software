import csv
import numpy as np
import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
from scipy.spatial.transform import Rotation as R, Slerp

# Load measurements.
imu_rows = []
ins_rows = []

with open("orientation.csv") as f:
    for row in csv.DictReader(f):
        if row["type"] == "IMU":
            imu_rows.append([
                float(row[k]) for k in
                ["time_s", "gx", "gy", "gz", "ax", "ay", "az"]
            ])

        elif row["type"] == "INS":
            ins_rows.append([
                float(row[k]) for k in
                ["time_s", "qx", "qy", "qz", "qw"]
            ])

imu = np.asarray(imu_rows)
ins = np.asarray(ins_rows)

t_imu = imu[:, 0]
gyro = imu[:, 1:4]

t_ins = ins[:, 0]
q_ins = ins[:, 1:5]

# Normalize INS quaternions.
q_ins /= np.linalg.norm(q_ins, axis=1, keepdims=True)

# Maintain continuous quaternion signs.
for i in range(1, len(q_ins)):
    if np.dot(q_ins[i], q_ins[i-1]) < 0:
        q_ins[i] *= -1

# Restrict comparison to overlapping timestamps.
mask = (t_imu >= t_ins[0]) & (t_imu <= t_ins[-1])

t = t_imu[mask]
gyro = gyro[mask]

# Interpolate INS to IMU timestamps.
ins_interp = Slerp(t_ins, R.from_quat(q_ins))(t)

# Initialize gyro-only orientation using INS.
orientation = ins_interp[0]

q_integrated = np.zeros((len(t), 4))
q_integrated[0] = orientation.as_quat()

# Integrate body-frame angular velocity (rad/s).
# Use trapezoidal integration and quaternion composition.
for i in range(1, len(t)):
    dt = t[i] - t[i-1]

    omega = 0.5 * (gyro[i-1] + gyro[i])

    delta = R.from_rotvec(omega * dt)

    orientation = orientation * delta

    q_integrated[i] = orientation.as_quat()

gyro_orientation = R.from_quat(q_integrated)

# Convert orientations to roll, pitch, yaw.
gyro_euler = gyro_orientation.as_euler("xyz")
ins_euler = ins_interp.as_euler("xyz")

gyro_euler = np.rad2deg(
    np.unwrap(gyro_euler, axis=0)
)

ins_euler = np.rad2deg(
    np.unwrap(ins_euler, axis=0)
)

# Quaternion angular discrepancy.
relative = ins_interp.inv() * gyro_orientation

error = np.rad2deg(relative.magnitude())

# Shared time origin.
t = t - t[0]

def shade_intervals(ax):
    ax.axvspan(0, 20, color="gray", alpha=0.10)
    ax.axvspan(20, 40, color="orange", alpha=0.10)
    ax.axvspan(40, 60, color="gray", alpha=0.10)
    ax.axvspan(60, 80, color="orange", alpha=0.10)
    ax.axvspan(80, 100, color="orange", alpha=0.10)
    ax.axvspan(100, 120, color="gray", alpha=0.10)
    ax.grid(True, alpha=0.25)
    ax.set_xlim(0, 120)

# PLOT 1: Orientation comparison.
fig, axes = plt.subplots(
    3, 1, figsize=(13, 9), sharex=True
)

for i, name in enumerate(["Roll", "Pitch", "Yaw"]):
    ax = axes[i]

    ax.plot(
        t, gyro_euler[:, i],
        label="Gyroscope integrated",
        color="tab:orange",
        linewidth=1.3
    )

    ax.plot(
        t, ins_euler[:, i],
        label="Onboard INS / EKF",
        color="tab:blue",
        linewidth=1.3
    )

    ax.set_ylabel(f"{name} (deg)")
    shade_intervals(ax)
    ax.legend(loc="upper right")

axes[-1].set_xlabel("Time (s)")

fig.suptitle(
    "IMX-5: Gyroscope Integration vs. Onboard INS Orientation",
    fontsize=15
)

fig.tight_layout()
fig.savefig("orientation_comparison.png", dpi=200)
plt.close(fig)

# PLOT 2: Orientation discrepancy.
fig, ax = plt.subplots(figsize=(13, 5))

ax.plot(
    t, error,
    color="tab:red",
    linewidth=1.5,
    label="Quaternion angular discrepancy"
)

shade_intervals(ax)

ax.set_xlabel("Time (s)")
ax.set_ylabel("Angular difference (deg)")
ax.set_title("Gyroscope-only vs. INS Orientation Discrepancy")
ax.legend()

fig.tight_layout()
fig.savefig("orientation_error.png", dpi=200)
plt.close(fig)

# PLOT 3: Gyroscope measurements.
fig, ax = plt.subplots(figsize=(13, 5))

for i, name in enumerate(["X", "Y", "Z"]):
    ax.plot(
        t, np.rad2deg(gyro[:, i]),
        label=f"Gyro {name}",
        linewidth=1
    )

shade_intervals(ax)

ax.set_xlabel("Time (s)")
ax.set_ylabel("Angular velocity (deg/s)")
ax.set_title("IMX-5 Gyroscope Measurements")
ax.legend()

fig.tight_layout()
fig.savefig("gyroscope.png", dpi=200)
plt.close(fig)

# PLOT 4: Stationary-period orientation.
fig, axes = plt.subplots(
    3, 1, figsize=(13, 8), sharex=True
)

for i, name in enumerate(["Roll", "Pitch", "Yaw"]):
    ax = axes[i]

    ax.plot(
        t, gyro_euler[:, i],
        color="tab:orange",
        label="Gyroscope integrated"
    )

    ax.plot(
        t, ins_euler[:, i],
        color="tab:blue",
        label="Onboard INS / EKF"
    )

    ax.set_xlim(100, 120)

    stationary = t >= 100

    values = np.concatenate([
        gyro_euler[stationary, i],
        ins_euler[stationary, i]
    ])

    low = np.min(values)
    high = np.max(values)

    margin = max(0.1, (high-low)*0.1)

    ax.set_ylim(low-margin, high+margin)

    ax.set_ylabel(f"{name} (deg)")
    ax.grid(True, alpha=0.25)
    ax.legend()

axes[-1].set_xlabel("Time (s)")
fig.suptitle("Stationary Orientation Stability")

fig.tight_layout()
fig.savefig("stationary_comparison.png", dpi=200)
plt.close(fig)

# Numerical results.
print("\n===== RECORDING SUMMARY =====")
print(f"Duration: {t[-1]:.3f} s")
print(f"IMU samples: {len(imu)}")
print(f"INS samples: {len(ins)}")
print(f"Mean IMU interval: {np.mean(np.diff(t))*1000:.3f} ms")
print(f"Maximum IMU interval: {np.max(np.diff(t))*1000:.3f} ms")

print("\n===== ORIENTATION DISCREPANCY =====")
print(f"Initial: {error[0]:.4f} deg")
print(f"Final:   {error[-1]:.4f} deg")
print(f"Mean:    {np.mean(error):.4f} deg")
print(f"Maximum: {np.max(error):.4f} deg")
print(f"RMSE:    {np.sqrt(np.mean(error**2)):.4f} deg")

for start, end in [(0, 20), (20, 40), (40, 60), (60, 80), (80, 100), (100, 120)]:
    idx = np.where((t >= start) & (t <= end))[0]

    if len(idx) == 0:
        continue

    a, b = idx[0], idx[-1]

    gyro_change = np.rad2deg(
        (gyro_orientation[a].inv() *
         gyro_orientation[b]).magnitude()
    )

    ins_change = np.rad2deg(
        (ins_interp[a].inv() *
         ins_interp[b]).magnitude()
    )

    print(f"\n===== INTERVAL {start}-{end}s =====")
    print(f"Initial discrepancy: {error[a]:.4f} deg")
    print(f"Final discrepancy:   {error[b]:.4f} deg")
    print(f"Discrepancy change:  {error[b]-error[a]:+.4f} deg")
    print(f"Mean discrepancy:   {np.mean(error[idx]):.4f} deg")
    print(f"Gyro orientation change: {gyro_change:.4f} deg")
    print(f"INS orientation change:  {ins_change:.4f} deg")

    print(
        "Mean gyro (rad/s):",
        np.mean(gyro[idx], axis=0)
    )

print("\n===== SAVED PLOTS =====")
print("orientation_comparison.png")
print("orientation_error.png")
print("gyroscope.png")
print("stationary_comparison.png")
