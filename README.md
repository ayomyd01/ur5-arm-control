# Model-Based Control of a 6R Arm

From-scratch implementation of forward and inverse kinematics, trajectory generation, dynamics simulation, and computed-torque control for a UR5-style 6R manipulator, built with the Modern Robotics (Lynch and Park) framework.

Every core function is written by hand first, then checked against the `modern_robotics` library.

## Status

- [x] Stage 1a: product-of-exponentials forward kinematics, 3D arm plot
- [x] Stage 1b: space Jacobian, matrix logarithm, Newton-Raphson inverse kinematics
- [x] Stage 1c: manipulability and singularity plots
- [ ] Stage 2: Trajectories + dynamics simulation
- [ ] Stage 3: PD vs computed-torque control, model-mismatch tests
- [ ] Stage 4: Results + write-up

## Structure

- `kinematics.py`: PoE FK, adjoint, space Jacobian, matrix logs, error twist, Newton-Raphson IK
- `plot_arm.py`: 3D stick-figure plot of the arm in three poses
- `plot_ik_convergence.py`: IK convergence experiment on 10 random targets
- `plot_manipulability.py`: manipulability sweep over the elbow angle
- `trajectory.py` (planned): time scaling, screw / Cartesian trajectories
- `dynamics.py` (planned): equations of motion and simulation
- `control.py` (planned): PD and computed-torque controllers

## Run

```
pip install -r requirements.txt
python kinematics.py
python plot_arm.py
python plot_ik_convergence.py
python plot_manipulability.py
```

`python kinematics.py` checks the hand-written FK against `modern_robotics`.

## Results

### Forward kinematics: three poses

Home pose, joint 2 at -90 degrees, and a mixed pose.

![UR5-style arm in three poses](arm_poses.png)

### Inverse kinematics: convergence

Newton-Raphson IK on 10 random reachable targets, starting within +/-0.5 rad of a solution. The pose error falls from about 1 to below 1e-4 in 3 to 4 iterations, with the steepening slope expected of Newton's method near a solution.

![IK convergence on 10 random targets](ik_convergence.png)

### Singularities: manipulability vs elbow angle

Manipulability sqrt(det(J J^T)) as joint 3 sweeps -180 to 180 degrees, other joints fixed. It drops to zero at the elbow singularities (0 and +/-180 degrees) and at a shoulder singularity near -97 degrees.

![Manipulability vs elbow angle](manipulability.png)
