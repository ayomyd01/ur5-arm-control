import numpy as np
import matplotlib.pyplot as plt
import kinematics as k

poses = {
    "home": [0, 0, 0, 0, 0, 0],
    "J2 -90": [0, -np.pi/2, 0, 0, 0, 0],
    "mixed": [0.5, -1.0, 1.2, -0.8, 0.3, 0.7],
}

fig = plt.figure()
ax = fig.add_subplot(projection="3d")

for name, thetalist in poses.items():
    pts = k.joint_positions(k.SLIST, thetalist)
    ax.plot(pts[:, 0], pts[:, 1], pts[:, 2], marker="o", label=name)

ax.set_xlabel("x (m)")
ax.set_ylabel("y (m)")
ax.set_zlabel("z (m)")
ax.set_xlim(-1, 1)
ax.set_ylim(-1, 1)
ax.set_zlim(-0.5, 0.8)
ax.set_box_aspect((2, 2, 1.3))
ax.legend()
plt.savefig("arm_poses.png", dpi=150)
plt.show()