"""Stage 1: kinematics for a 6R (UR5-style) arm, written from scratch."""

import numpy as np
import modern_robotics as mr  # used ONLY for checking your results

# ---- Robot model: derived from the book's UR5 figure ----
#Dimensions (meters)
L1,L2 = 0.425,0.392
W1,W2 = 0.109,0.082
H1,H2 = 0.089,0.095

M = np.array ([[-1,0,0,L1+L2],[0,0,1,W1+W2],[0,1,0,H1-H2],[0,0,0,1]])  # home configuration of the end-effector (4x4)
SLIST = np.array([[0,0,1,0,0,0],[0,1,0,-H1,0,0],[0,1,0,-H1,0,L1],[0,1,0,-H1,0,L1+L2],[0,0,-1,-W1,L1+L2,0],[0,1,0,H2-H1,0,L1+L2]]).T  # 6x6 array, screw axes as COLUMNS in the space frame

THETALIST = [0,0,0,0,0,0]
HOME_POINTS = np.array([[0,0,0],[0,0,H1],[L1,0,H1],[L1+L2, 0, H1],[L1+L2, W1, H1],[L1+L2, W1+W2, H1-H2],]) #base #shoulder #elbow #wrist1 #wrist2 #tip
JOINTS_BEFORE = [0,1,2,3,4,6]

def skew(w):
    """3-vector -> 3x3 skew-symmetric matrix."""
    w1,w2,w3 = w
    return np.array([[0,-w3,w2],[w3,0,-w1],[-w2,w1,0]])


def matrix_exp6(S, theta):
    """se(3) vector [w, v] * theta -> 4x4 transform (Rodrigues + screw formula)."""
    S = np.array(S, dtype = float)
    w = S[:3]
    v = S[3:]
    W = skew(w)
    I = np.eye(3)
    R = I + np.sin(theta)*W + (1-np.cos(theta))*(W@W)
    G = (I*theta) + (1-np.cos(theta))*W + (theta - np.sin(theta))*(W@W)
    p = G @ v
    T = np.eye(4)
    T[:3,:3] = R
    T[:3,3] = p
    return T

def fk_space(M, Slist, thetalist):
    """Product of exponentials: T = e^[S1]th1 ... e^[Sn]thn M."""
    T = np.eye(4)
    for i in range(6):
        S = Slist[:,i]
        theta = thetalist[i]
        T = T @ matrix_exp6(S, theta)
    return T @ M

def joint_positions(Slist, thetalist):
    points = []
    for p_home, n in zip(HOME_POINTS, JOINTS_BEFORE):
        T = np.eye(4)
        for i in range(n):
            T = T @ matrix_exp6(Slist[:, i], thetalist[i])
        p = T @ np.append(p_home,1)
        points.append(p[:3])
    return np.array(points)

def adjoint(T):
    """6x6 adjoint representation of a 4x4 transform."""
    R = T[:3, :3]
    p = T[:3, 3]
    return np.block([[R, np.zeros((3, 3))],
                     [skew(p) @ R, R]])


def jacobian_space(Slist, thetalist):
    """Space Jacobian (6xn)."""
    n = Slist.shape[1]
    J = np.zeros((6, n))
    T = np.eye(4)
    for i in range(n):
        J[:, i] = adjoint(T) @ Slist[:, i]
        T = T @ matrix_exp6(Slist[:, i], thetalist[i])
    return J



if __name__ == "__main__":
    # Week 1 check: your FK must match the library
    rng = np.random.default_rng(0)
    for _ in range(5):
        th = rng.uniform(-np.pi, np.pi, 6)
        mine = fk_space(M, SLIST, th)
        ref = mr.FKinSpace(M, SLIST, th)
        assert np.allclose(mine, ref, atol=1e-9), "FK mismatch"
    print("FK matches modern_robotics")
