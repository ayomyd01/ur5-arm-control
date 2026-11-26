# Model-Based Control of a 6R Arm

From-scratch implementation of forward and inverse kinematics, trajectory generation,
dynamics simulation, and computed-torque control for a UR5-style 6R manipulator,
built with the Modern Robotics (Lynch and Park) framework.

## Status
- [ ] Stage 1: FK, Jacobian, IK, singularities
- [ ] Stage 2: Trajectories + dynamics simulation
- [ ] Stage 3: PD vs computed-torque control, model-mismatch tests
- [ ] Stage 4: Results + write-up

## Structure
- `kinematics.py`: PoE FK, Jacobian, Newton-Raphson IK
- `trajectory.py`: time scaling, screw / Cartesian trajectories
- `dynamics.py`: equations of motion and simulation
- `control.py`: PD and computed-torque controllers

## Run
```
pip install -r requirements.txt
python kinematics.py
```

## Results
![UR5-style arm in three poses](arm_poses.png)
