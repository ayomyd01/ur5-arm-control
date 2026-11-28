import numpy as np
import kinematics as k

rng = np.random.default_rng(1)
n_trials = 50

for offset in [0.1, 0.5, 1.0]:
    successes = 0
    for _ in range(n_trials):
        th_true = rng.uniform(-np.pi, np.pi, 6)   #a reachable pose angle
        Tsd = k.fk_space(k.M, k.SLIST, th_true)   #the target pose of the chosen angle
        guess = th_true + rng.uniform(-offset, offset, 6) #start near the angle to be used for ik
        sol, ok = k.ik_space(k.M, k.SLIST, Tsd, guess)
        if ok and np.allclose(k.fk_space(k.M, k.SLIST, sol), Tsd, atol = 1e-3):
            successes += 1
    print(f"guess within +/- {offset} rad: {successes} of {n_trials} converged")
