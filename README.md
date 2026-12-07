# Manipulator Control

**Robot Controller for 7 D.o.F. with integrated inverse kinematics control and secondary null space control demonstrated on Franka Research 3**

Arm control enables null-space control to avoid collisions with obstacles.
## Background

The mathematical foundation for the proposed solution for obstacle avoidance is based a variant of inverse kinematics, specifically damped least squares inverse kinematics. With an equation known as the following:

$$
\dot{q} = J^{\top}\bigl(JJ^{\top} + \lambda^{2} I_{6}\bigr)^{-1}\bigl(\mathcal{V}_{\mathrm{ref}} + k\,e\bigr)
$$

This variant serves as the baseline controller for comparison. The equation for the inverse kinematics controller with secondary null space control enabled via joint space projection:

$$
\dot{q} = J^{\top}\bigl(JJ^{\top} + \lambda^{2} I_{6}\bigr)^{-1}\bigl(\mathcal{V}_{\mathrm{ref}} + k\,e\bigr) + \Bigl[I_{7} - J^{\top}\bigl(JJ^{\top} + \varepsilon I_{6}\bigr)^{-1} J\Bigr] k_E\, J_E^{\top}\bigl(p_{E,\mathrm{ref}} - p_E\bigr)
$$

Notably, this equation indicates that using the null-space projection allows the system to achieve supplementary goals without affecting compliance with the primary goal: end-effector position and orientation control. 

## Demo

| Null-space control **off** | Null-space control **on** |
|:---:|:---:|
| ![Null-space control off](DemoMedia/nullspace_off.gif) | ![Null-space control on](DemoMedia/nullspace_on.gif) |
| ![Null-space control off, side/front/top views](DemoMedia/nullspace_off_views.gif) | ![Null-space control on, side/front/top views](DemoMedia/nullspace_on_views.gif) |


## Error Plots

<p align="center"><img src="DemoMedia/ee_pos_error.png" alt="End-effector position error |p - p_ref|, nullspace on vs off"></p>

## Discussion

The error shown in the plots is the difference between p_ref, a point along the end-effector trajectory in task space, and p, the end-effector position obtained from the forward kinematics of the joint angles output by inverse kinematics. Notably, the obstacle avoidance controller shows an increase in error. This error is caused by the decreased manipulability associated with the elbow target configuration which leads to the damping term from the pseudo inverse decreasing the accuracy of end-effector tracking in order to avoid a singularity. The offline inverse kinematics method used in this work allows this error to accumulate and go untracked because it lacks an update step based on the robot's current joint angles. This problem can be addressed with online inverse kinematics, which determines the joint angles that minimize the error between the end-effector position, p, and the reference trajectory, p_ref.

## Control Flow

<p align="center"><img src="DemoMedia/controlFlowModernRobotics.png" alt="Control flow" width="500"></p>

The use of offline inverse kinematics limits the performance of the system on real hardware. This is because the joint error term in the inverse kinematics equations is not updated with sensor data from the robot. Currently, the closed-loop system assumes perfect position control, since the desired joint angle is the one shown by MATLAB; the limitation of this assumption is that motion is not constrained by actuator velocity or torque limits. Before deploying the framework on hardware, additional simulation in a physics simulator such as MuJoCo is mandatory to ensure joint torques and velocities remain within their limits. 

## Requirements

| Dependency | Version | Notes |
|---|---|---|
| CasADi | 3.7.2 | **Source build, in-tree.** Not the apt package |
| MATLAB | R2018b+ | Codegen only. Not needed to build or run |
---

### 1. CasADi 3.7.2 from source 
Download CasADi for your given operating system and set the directory to your installation location in frankaArmKinematics.m

## Run
Run the code using the controlloop.m script, which displays the arm moving to the specified joint positions. 

## Future Work.
Expand code to include MuJoCo simulation.
Implement online inverse kinematics control robustness to avoid catastrophic error accumulation.
Add collision detection using MuJoCo sensing. 
Add collision avoidance using clearances based on the forward kinematics of each joint in the chain, given a known object position. 


