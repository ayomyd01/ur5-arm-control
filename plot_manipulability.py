
import numpy as np
import matplotlib.pyplot as plt
import kinematics as k

base = np.array([0.3, -0.8, 0.0, -0.5, 0.7, 0.2])
angles = np.linspace(-np.pi, np.pi, 361)

w = []
for t in angles:
    theta = base.copy()
    theta[2] = t
    J = k.jacobian_space(k.SLIST, theta)
    w.append(np.sqrt(np.linalg.det(J @ J.T)))

plt.plot(np.degrees(angles), w)
plt.xlabel("joint 3 angle (deg)")
plt.ylabel("manipulability sqrt(det (J @ J.T))")
plt.title("Manipulability vs elbow angle")
plt.grid(True)
plt.savefig("manipulability.png", dpi = 150)
plt.show()