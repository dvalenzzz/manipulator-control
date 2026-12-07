# Manipulator Control

**Robot Controller for 7 D.o.F. with integrated inverse kinematics control and secondary null space control demonstrated on Franka Research 3**

Arm control enables null-space control to avoid collisions with obstacles.
## Background

The mathematical foundation for the proposed solution for obstacle avoidance is based a variant of inverse kinematics, specifically damped least squares inverse kinematics. With an equation known as the following:

$$
\dot{q} = J^{\top}\bigl(JJ^{\top} + \lambda^{2} I_{6}\bigr)^{-1}\bigl(\mathcal{V}_{\mathrm{ref}} + k\,e\bigr)
$$

This variant will serve as the baseline controller for comparison purposes. The equation for the inverse kinematics controller with secondary null space control enabled via joint space projection:

$$
\dot{q} = J^{\top}\bigl(JJ^{\top} + \lambda^{2} I_{6}\bigr)^{-1}\bigl(\mathcal{V}_{\mathrm{ref}} + k\,e\bigr) + \Bigl[I_{7} - J^{\top}\bigl(JJ^{\top} + \varepsilon I_{6}\bigr)^{-1} J\Bigr] k_E\, J_E^{\top}\bigl(p_{E,\mathrm{ref}} - p_E\bigr)
$$

Notably the shape of this equation indicates that the use of the null space projection will allow the system to achieve supplementary goals without affecting the compliance of the primary goal, end-effector position and orientation control. 

## Demo

| Null-space control **off** | Null-space control **on** |
|:---:|:---:|
| ![Null-space control off](nullspace_off.gif) | ![Null-space control on](nullspace_on.gif) |
| ![Null-space control off, side/front/top views](nullspace_off_views.gif) | ![Null-space control on, side/front/top views](nullspace_on_views.gif) |


## Error Plots

<p align="center"><img src="ee_pos_error.png" alt="End-effector position error |p - p_ref|, nullspace on vs off"></p>

## Discussion

The error seen in the plots is based on the difference between the p_ref, a point along the trajectory of the end-effector in the task space, and p which is the position of the end-effector found using the forward kinematics of the joint angles outputted by inverse kinematics. Notably there is an increase in error found in the obstacle avoidance controller. This error can be attributed to additional numerical error experienced by the system associated with the inclusion of null-space projection. The offline inverse kinematics method used in this work has the unfortunate side effect of accumulating error because there is no update portion based on the current joint angles of the robot. This problem can be addressed with the use of online inverse kinematics which determines the joint angles used to minimize error between the end-effector position, p, and the reference trajectory, p_ref.

## Control Flow

<p align="center"><img src="controlFlowModernRobotics.png" alt="Control flow" width="500"></p>

## Requirements

| Dependency | Version | Notes |
|---|---|---|
| CasADi | 3.7.2 | **Source build, in-tree.** Not the apt package |
| MATLAB | R2018b+ | Codegen only. Not needed to build or run |
---

### 1. CasADi 3.7.2 from source 
Download CasADi for your given operating system and set the directory to your installation location in frankaArmKinematics.m

## Run
Run the code using the controlloop.m script, which displays the arm in motion at the given joint positions. 

## Future Work.
Expand code to include MuJoCo simulation.
Implement online inverse kinematics control robustness to avoid catastrophic error accumulation.
Add collision detection using MuJoCo sensing. 
Add collision-avoidance planning using the forward kinematics of each joint in the chain, given an object's known position. 


