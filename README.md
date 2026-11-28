# Model-Based Control of a 6R Arm

From-scratch Python implementation of forward kinematics, the Jacobian and
Newton-Raphson inverse kinematics for a UR5-style 6R manipulator, following the
Modern Robotics framework (Lynch and Park). Trajectory generation, dynamics and
computed-torque control are the next stages.

The `modern_robotics` library is used only to check my results. The core
functions are written from scratch.



![Arm at three poses](arm_poses.png)



*The arm at three poses: home, joint 2 at -90 degrees, and a mixed pose.*

## Status
- [x] Stage 1: product-of-exponentials FK, space Jacobian, Newton-Raphson IK
- [ ] Stage 2: trajectories and dynamics simulation
- [ ] Stage 3: PD vs computed-torque control, model-mismatch tests
- [ ] Stage 4: results and write-up

## What is implemented (`kinematics.py`)
- Robot model: home pose `M` and six screw axes (UR5 example, Modern Robotics Ch. 4)
- `skew`, `matrix_exp6`: matrix exponential of one screw axis
- `fk_space`: forward kinematics by the product of exponentials
- `adjoint`, `jacobian_space`: space Jacobian built column by column
- `matrix_log3`, `matrix_log6`, `error_twist`: pose error as a twist
- `ik_space`: Newton-Raphson inverse kinematics with a pseudo-inverse step
- `joint_positions`: positions of six points along the arm, used for plotting

## Verification
- FK matches `modern_robotics.FKinSpace` at random joint angles
- The adjoint and space Jacobian match the library at a test pose
- A hand-checked case: joint 1 turned 90 degrees moves the tip to (-0.191, 0.817, -0.006) m
- IK is checked by running FK on the solution and comparing it with the target pose

## IK convergence experiment (`ik_experiment.py`)
For each trial, a random reachable pose is made with FK, then IK starts from a guess
whose joint angles are off by a random amount within the stated range. A trial counts
as converged if IK reports success and FK of the solution matches the target pose
(tolerance 1e-3). 50 trials per row, random seed 1.

| Starting guess within | Converged |
|---|---|
| +/- 0.1 rad | 50 of 50 |
| +/- 0.5 rad | 48 of 50 |
| +/- 1.0 rad | 48 of 50 |

## Run
```
pip install -r requirements.txt
python kinematics.py        # FK check against modern_robotics
python plot_arm.py          # draws the arm at three poses
python ik_experiment.py     # IK convergence experiment
```

## Next
- Manipulability ellipsoid and singular poses
- IK convergence plot
- Trajectory generation, dynamics, and PD vs computed-torque control

Educational project, built independently using concepts from Modern Robotics.
Not affiliated with Northwestern, Coursera, or Universal Robots.
