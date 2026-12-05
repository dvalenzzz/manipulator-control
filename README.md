# Manipulator Control

**Robot Controller for 7 D.o.F. with integrated inverse kinematics control and secondary null space control demonstrated on Franka Research 3**

Arm control enables null-space control to avoid collisions with obstacles.

## Repository map

| Path | What |
|---|---|

---

## Requirements

| Dependency | Version | Notes |
|---|---|---|
| Ubuntu | 24.04 | |
| CMake | ≥ 3.16 | |
| C++ | 17 | |
| CasADi | 3.7.2 | **Source build, in-tree.** Not the apt package |
| MuJoCo | 3.1.3 | |
| GLFW / OpenGL | system | `libglfw3-dev` |
| MATLAB | R2018b+ | Codegen only. Not needed to build or run |

---

## Installation

Ordered. Each step depends on the one before it.

### 1. System packages

```sh
sudo apt install build-essential cmake libeigen3-dev coinor-libipopt-dev \
                 libopenblas-dev liblapack-dev libglfw3-dev
```

### 2. MuJoCo 3.1.3

Download the release tarball and extract it. The build expects it at
`/home/dario/mujoco-3.1.3`.

> **Hardcoded.** `MUJOCO_DIR` is a plain `set()` at
> [g1_mujoco_sim/CMakeLists.txt:74](g1_mujoco_sim/CMakeLists.txt#L74), not a cache
> variable — `-DMUJOCO_DIR=` will **not** override it. Edit the line if the path differs.


### 3. CasADi 3.7.2 from source 

Download CasADi for your given operating system. 



### 4. Compile the codegen kinematics 


---
might be cut depending on if I extend work to include MuJoCo.
## Build

```sh
cd g1_mujoco_sim
mkdir -p build && cd build
cmake .. && make -j$(nproc)
```

Hardware adapter is a separate project:

```sh
cd hardwareDemoBasic
mkdir -p build && cd build
cmake .. && make -j$(nproc)
```

---

## Run

---

## Hardcoded absolute paths — read this before moving the repo

## To-Do
Consider expanding code to include MuJoCo simulation.
