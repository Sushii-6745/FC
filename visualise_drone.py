import serial
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

PORT = "/dev/ttyACM0"
BAUD = 115200

ser = serial.Serial(PORT, BAUD, timeout=0.05)

# Quad-X arm endpoints in body frame: X=Front, Y=Left, Z=Up
ARM_LEN = 0.85
PROP_RAD = 0.32
arms_body = np.array([
    [ ARM_LEN, -ARM_LEN, 0.0],  # M1: Front-Right (CCW)
    [ ARM_LEN,  ARM_LEN, 0.0],  # M2: Front-Left  (CW)
    [-ARM_LEN,  ARM_LEN, 0.0],  # M3: Rear-Left   (CCW)
    [-ARM_LEN, -ARM_LEN, 0.0],  # M4: Rear-Right  (CW)
])
spin_dirs = np.array([1.0, -1.0, 1.0, -1.0])  # Alternating prop spin

# Precompute unit circle for rotor rings
theta_ring = np.linspace(0, 2 * np.pi, 25)
ring_unit = np.column_stack([PROP_RAD * np.cos(theta_ring),
                             PROP_RAD * np.sin(theta_ring),
                             np.zeros_like(theta_ring)])

def quat_to_rot_matrix(w, x, y, z):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)]
    ])

def quat_to_roll_pitch(w, x, y, z):
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = np.arctan2(sinr_cosp, cosr_cosp)

    sinp = np.clip(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = np.arcsin(sinp)
    return roll, pitch

# Setup 3D figure
fig = plt.figure(figsize=(7, 7))
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim(-1.6, 1.6); ax.set_ylim(-1.6, 1.6); ax.set_zlim(-1.6, 1.6)
ax.set_xlabel("X (Front)"); ax.set_ylabel("Y (Left)"); ax.set_zlabel("Z (Up)")

# Frame arms (2 diagonals) & red nose indicator
arm_diag1, = ax.plot([], [], [], color="black", linewidth=4)
arm_diag2, = ax.plot([], [], [], color="black", linewidth=4)
nose_line, = ax.plot([], [], [], color="red", linewidth=4, label="Front (+X)")

# Per-motor artists: rotor ring, 2-blade prop, and vertical thrust bar
ring_lines, prop_lines, thrust_lines = [], [], []
for i in range(4):
    c = "crimson" if i < 2 else "royalblue"  # Front props tinted red, rear blue
    r_line, = ax.plot([], [], [], color=c, linewidth=1.2, alpha=0.5)
    p_line, = ax.plot([], [], [], color="black", linewidth=2.5)
    t_line, = ax.plot([], [], [], color="limegreen", linewidth=3.5)
    ring_lines.append(r_line)
    prop_lines.append(p_line)
    thrust_lines.append(t_line)

hud_text = ax.text2D(0.02, 0.92, "", transform=ax.transAxes, fontsize=10, family="monospace")

current_q = [1.0, 0.0, 0.0, 0.0]
prop_angles = np.zeros(4)

def update(_):
    global current_q, prop_angles

    # Drain serial buffer for latest quaternion
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        parts = line.split(",")
        if len(parts) == 4:
            try:
                current_q = [float(p) for p in parts]
            except ValueError:
                pass

    w, x, y, z = current_q
    R = quat_to_rot_matrix(w, x, y, z)
    roll, pitch = quat_to_roll_pitch(w, x, y, z)

    # Stabilizing Quad-X mixer: low side gets more thrust
    base_throttle = 0.45
    gain = 0.70  # Thrust response per radian of tilt
    motors = np.array([
        base_throttle + gain * pitch + gain * roll,  # M1: Front-Right
        base_throttle + gain * pitch - gain * roll,  # M2: Front-Left
        base_throttle - gain * pitch - gain * roll,  # M3: Rear-Left
        base_throttle - gain * pitch + gain * roll,  # M4: Rear-Right
    ])
    motors = np.clip(motors, 0.05, 1.0)

    # Advance propeller spin angles proportional to motor throttle
    prop_angles += spin_dirs * (0.15 + 1.8 * motors)

    # Transform arm tips & nose to world frame
    tips = arms_body @ R.T
    nose = np.array([[0.0, 0.0, 0.0], [0.65, 0.0, 0.0]]) @ R.T
    up_vec = R @ np.array([0.0, 0.0, 1.0])

    arm_diag1.set_data_3d([tips[0, 0], tips[2, 0]], [tips[0, 1], tips[2, 1]], [tips[0, 2], tips[2, 2]])
    arm_diag2.set_data_3d([tips[1, 0], tips[3, 0]], [tips[1, 1], tips[3, 1]], [tips[1, 2], tips[3, 2]])
    nose_line.set_data_3d(nose[:, 0], nose[:, 1], nose[:, 2])

    for i in range(4):
        # Rotor ring
        ring_w = (ring_unit @ R.T) + tips[i]
        ring_lines[i].set_data_3d(ring_w[:, 0], ring_w[:, 1], ring_w[:, 2])

        # Spinning propeller blade
        a = prop_angles[i]
        blade_b = np.array([
            [-PROP_RAD * np.cos(a), -PROP_RAD * np.sin(a), 0.02],
            [ PROP_RAD * np.cos(a),  PROP_RAD * np.sin(a), 0.02],
        ])
        blade_w = (blade_b @ R.T) + tips[i]
        prop_lines[i].set_data_3d(blade_w[:, 0], blade_w[:, 1], blade_w[:, 2])

        # Thrust bar (height & color scale with motor throttle)
        t_end = tips[i] + up_vec * (0.8 * motors[i])
        thrust_lines[i].set_data_3d([tips[i, 0], t_end[0]],
                                    [tips[i, 1], t_end[1]],
                                    [tips[i, 2], t_end[2]])
        thrust_lines[i].set_color(plt.cm.RdYlGn_r(motors[i]))

    hud_text.set_text(
        f"Roll: {np.degrees(roll):+6.1f}°  Pitch: {np.degrees(pitch):+6.1f}°\n"
        f"FR:{motors[0]*100:4.0f}%  FL:{motors[1]*100:4.0f}%  "
        f"RL:{motors[2]*100:4.0f}%  RR:{motors[3]*100:4.0f}%"
    )
    return [arm_diag1, arm_diag2, nose_line, hud_text, *ring_lines, *prop_lines, *thrust_lines]

ani = FuncAnimation(fig, update, interval=20, blit=False)
plt.title("Quad-X IMU Visualizer (Tilt-Driven Propeller Mixer)")
plt.legend(loc="upper right")
plt.show()
ser.close()
