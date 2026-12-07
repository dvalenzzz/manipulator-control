# Manipulator Control

**Robot Controller for 7 D.o.F. with integrated inverse kinematics control and secondary null space control demonstrated on Franka Research 3**

Arm control enables null-space control to avoid collisions with obstacles.
## Demo

| Null-space control **off** | Null-space control **on** |
|:---:|:---:|
| ![Null-space control off](nullspace_off.gif) | ![Null-space control on](nullspace_on.gif) |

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


