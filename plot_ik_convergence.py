
import numpy as np
import matplotlib.pyplot as plt
import kinematics as k

rng = np.random.default_rng(1)

for _ in range(10):
    th_true = rng.uniform(-np.pi, np.pi, 6)
    Tsd = k.fk_space(k.M, k.SLIST, th_true)
    guess = th_true + rng.uniform(-0.5, 0.5, 6)
    history = []
    sol, ok =k.ik_space(k.M, k.SLIST, Tsd, guess, history = history)
    plt.semilogy(history, marker = "o")


plt.xlabel("iteration")
plt.ylabel("pose error (norm of twist)")
plt.title("IK convergence: 10 random targets, start within +/- 0.5 rad")
plt.grid(True)
plt.savefig("ik_convergence.png", dpi = 150)
plt.show()