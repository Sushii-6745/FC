import serial
import numpy as np
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from matplotlib.animation import FuncAnimation

PORT = "/dev/ttyACM0"
BAUD = 115200

ser = serial.Serial(PORT, BAUD, timeout=0.05)

# Cuboid dimensions (X=length/front, Y=width, Z=height)
L, W, H = 1.6, 0.9, 0.3
base_verts = np.array([
    [-L/2, -W/2, -H/2], [ L/2, -W/2, -H/2], [ L/2,  W/2, -H/2], [-L/2,  W/2, -H/2],
    [-L/2, -W/2,  H/2], [ L/2, -W/2,  H/2], [ L/2,  W/2,  H/2], [-L/2,  W/2,  H/2]
])

face_indices = [
    [0, 1, 2, 3], [4, 5, 6, 7], # bottom, top
    [0, 1, 5, 4], [2, 3, 7, 6], # right, left
    [1, 2, 6, 5], [0, 3, 7, 4]  # front (+X), back (-X)
]
face_colors = ["gray", "cyan", "royalblue", "royalblue", "red", "navy"]  # Red = Front (+X)

def quat_to_rot_matrix(w, x, y, z):
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z),     2*(x*z + w*y)],
        [2*(x*y + w*z),     1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y),     2*(y*z + w*x),     1 - 2*(x*x + y*y)]
    ])

fig = plt.figure(figsize=(6, 6))
ax = fig.add_subplot(111, projection="3d")
ax.set_xlim(-1.5, 1.5); ax.set_ylim(-1.5, 1.5); ax.set_zlim(-1.5, 1.5)
ax.set_xlabel("X (Front)"); ax.set_ylabel("Y (Left)"); ax.set_zlabel("Z (Up)")

poly = Poly3DCollection([], facecolors=face_colors, edgecolors="black", alpha=0.85)
ax.add_collection3d(poly)

current_q = [1.0, 0.0, 0.0, 0.0]

def update(_):
    global current_q
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="ignore").strip()
        parts = line.split(",")
        if len(parts) == 4:
            try:
                current_q = [float(p) for p in parts]
            except ValueError:
                pass

    R = quat_to_rot_matrix(*current_q)
    rotated = base_verts @ R.T
    faces = [[rotated[idx] for idx in f] for f in face_indices]
    poly.set_verts(faces)
    return poly,

ani = FuncAnimation(fig, update, interval=20, blit=False)
plt.title("MPU6050 + Mahony Estimator (Red = Front +X)")
plt.show()
ser.close()
