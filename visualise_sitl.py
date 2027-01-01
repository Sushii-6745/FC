import socket
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# UDP RX (state from C SITL) & TX (keyboard setpoints to C SITL)
rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
rx_sock.bind(("127.0.0.1", 5005))
rx_sock.setblocking(False)
tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
TX_ADDR = ("127.0.0.1", 5006)

ARM_LEN, PROP_RAD = 0.35, 0.14
arms_body = np.array([
    [ ARM_LEN, -ARM_LEN, 0.0],  # M1: FR
    [ ARM_LEN,  ARM_LEN, 0.0],  # M2: FL
    [-ARM_LEN,  ARM_LEN, 0.0],  # M3: RL
    [-ARM_LEN, -ARM_LEN, 0.0],  # M4: RR
])
spin_dirs = np.array([1.0, -1.0, 1.0, -1.0])
theta = np.linspace(0, 2*np.pi, 20)
ring_unit = np.column_stack([PROP_RAD*np.cos(theta), PROP_RAD*np.sin(theta), np.zeros_like(theta)])

def quat_to_rot(w, x, y, z):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)]
    ])

fig = plt.figure(figsize=(8, 7))
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim(-2.5, 2.5); ax.set_ylim(-2.5, 2.5); ax.set_zlim(0.0, 3.0)
ax.set_xlabel("X (m)"); ax.set_ylabel("Y (m)"); ax.set_zlabel("Z (m)")

arm1, = ax.plot([], [], [], "k-", lw=3.5)
arm2, = ax.plot([], [], [], "k-", lw=3.5)
nose, = ax.plot([], [], [], "r-", lw=3.5)
shadow, = ax.plot([], [], [], "o", color="gray", alpha=0.35, markersize=10)

rings, props, thrusts = [], [], []
for i in range(4):
    c = "crimson" if i < 2 else "royalblue"
    rings.append(ax.plot([], [], [], color=c, lw=1.2, alpha=0.6)[0])
    props.append(ax.plot([], [], [], color="black", lw=2.0)[0])
    thrusts.append(ax.plot([], [], [], color="limegreen", lw=3.0)[0])

hud = ax.text2D(0.02, 0.90, "", transform=ax.transAxes, fontsize=9, family="monospace")

state = [0, 0, 0, 1, 0, 0, 0, 0, 0, 0, 0]
prop_angles = np.zeros(4)
sp = {"roll": 0.0, "pitch": 0.0, "yaw": 0.0, "alt": 1.2}

def send_cmd(kick=0, reset=0):
    msg = f"{sp['roll']:.3f},{sp['pitch']:.3f},{sp['yaw']:.3f},{sp['alt']:.3f},{kick},{reset}"
    tx_sock.sendto(msg.encode(), TX_ADDR)

def on_key(event):
    k = event.key
    if   k == "w":     sp["pitch"] =  0.25
    elif k == "s":     sp["pitch"] = -0.25
    elif k == "a":     sp["roll"]  = -0.25
    elif k == "d":     sp["roll"]  =  0.25
    elif k == "q":     sp["yaw"]   =  1.0
    elif k == "e":     sp["yaw"]   = -1.0
    elif k == "up":    sp["alt"]   = min(2.6, sp["alt"] + 0.2)
    elif k == "down":  sp["alt"]   = max(0.0, sp["alt"] - 0.2)
    elif k == "x":     sp["roll"] = sp["pitch"] = sp["yaw"] = 0.0
    elif k == " ":     send_cmd(kick=1); return
    elif k == "r":     sp.update(roll=0.0, pitch=0.0, yaw=0.0, alt=1.2); send_cmd(reset=1); return
    send_cmd()

fig.canvas.mpl_connect("key_press_event", on_key)

def update(_):
    global state, prop_angles
    while True:
        try:
            data, _ = rx_sock.recvfrom(512)
            parts = data.decode().strip().split(",")
            if len(parts) == 11:
                state = [float(p) for p in parts]
        except BlockingIOError:
            break

    pos = np.array(state[0:3])
    R = quat_to_rot(*state[3:7])
    motors = np.array(state[7:11])
    prop_angles += spin_dirs * (0.2 + 2.0 * motors)

    tips = (arms_body @ R.T) + pos
    nose_pts = (np.array([[0, 0, 0], [0.35, 0, 0]]) @ R.T) + pos
    up_vec = R @ np.array([0.0, 0.0, 1.0])

    arm1.set_data_3d([tips[0,0], tips[2,0]], [tips[0,1], tips[2,1]], [tips[0,2], tips[2,2]])
    arm2.set_data_3d([tips[1,0], tips[3,0]], [tips[1,1], tips[3,1]], [tips[1,2], tips[3,2]])
    nose.set_data_3d(nose_pts[:,0], nose_pts[:,1], nose_pts[:,2])
    shadow.set_data_3d([pos[0]], [pos[1]], [0.0])

    for i in range(4):
        rw = (ring_unit @ R.T) + tips[i]
        rings[i].set_data_3d(rw[:,0], rw[:,1], rw[:,2])
        a = prop_angles[i]
        b = (np.array([[-PROP_RAD*np.cos(a), -PROP_RAD*np.sin(a), 0.02],
                       [ PROP_RAD*np.cos(a),  PROP_RAD*np.sin(a), 0.02]]) @ R.T) + tips[i]
        props[i].set_data_3d(b[:,0], b[:,1], b[:,2])
        te = tips[i] + up_vec * (0.45 * motors[i])
        thrusts[i].set_data_3d([tips[i,0], te[0]], [tips[i,1], te[1]], [tips[i,2], te[2]])
        thrusts[i].set_color(plt.cm.RdYlGn_r(motors[i]))

    hud.set_text(
        f"Pos: ({pos[0]:+.2f}, {pos[1]:+.2f}, {pos[2]:.2f})m  Alt SP: {sp['alt']:.1f}m\n"
        f"M: FR={motors[0]*100:2.0f}% FL={motors[1]*100:2.0f}% RL={motors[2]*100:2.0f}% RR={motors[3]*100:2.0f}%\n"
        f"[W/A/S/D] Tilt | [X] Level | [Up/Dn] Alt | [Space] Wind Kick | [R] Reset"
    )
    return [arm1, arm2, nose, shadow, hud, *rings, *props, *thrusts]

ani = FuncAnimation(fig, update, interval=20, blit=False)
plt.title("6-DOF Quadrotor SITL (Live C Mahony Estimator)")
plt.show()
