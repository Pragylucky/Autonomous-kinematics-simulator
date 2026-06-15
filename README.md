# Autonomous Systems & Kinematics Simulator

**C++17 | MATLAB | Robotics | Forward Kinematics**

A modular forward kinematics simulator built from scratch in **C++17** and **MATLAB** that models a **3-DOF RRR robotic manipulator** using the **Denavit-Hartenberg (DH) Convention**.

The project demonstrates object-oriented software design, custom linear algebra implementations, homogeneous transformation matrices, and interactive command-line visualization without relying on external robotics libraries.

---

# Features

- Forward Kinematics for a 3-DOF robotic manipulator
- Denavit-Hartenberg parameter implementation
- Custom `Vector3` and `Matrix4x4` classes
- Interactive command-line simulator
- MATLAB visualization and simulation
- Object-Oriented C++ architecture
- Modular and extensible codebase

---

# Project Structure

```
Autonomous-kinematics-simulator/
│
├── include/
│   ├── Vector3.h
│   ├── Matrix4x4.h
│   ├── DHParams.h
│   ├── RoboticArm.h
│   └── Visualizer.h
│
├── src/
│   ├── main.cpp
│   ├── RoboticArm.cpp
│   └── Visualizer.cpp
│
├── matlab/
│   └── kinematics_simulator.m
│
├── images/
│
├── README.md
├── LICENSE
├── .gitignore
└── CMakeLists.txt
```

---

# Technologies Used

- C++17
- MATLAB
- Object-Oriented Programming
- Denavit-Hartenberg Convention
- Homogeneous Transformation Matrices
- Linear Algebra
- CMake

---

# How It Works

The simulator models a robotic arm as a chain of rigid links connected by revolute joints.

Each joint is represented using Denavit-Hartenberg parameters:

- θ (Joint Angle)
- d (Offset)
- a (Link Length)
- α (Link Twist)

Transformation matrices are generated for each joint and multiplied together to determine the final position and orientation of the end effector.

```
T₀ₙ = T₀₁ × T₁₂ × T₂₃ × ... × Tₙ₋₁ₙ
```

---

# Default Robot Configuration

| Joint | Link Length (a) | Offset (d) | Twist (α) | Initial Angle |
|--------|-----------------|------------|-----------|---------------|
| Base → Shoulder | 0.30 m | 0.15 m | 0° | 30° |
| Shoulder → Elbow | 0.25 m | 0.00 m | 0° | 45° |
| Elbow → Wrist | 0.20 m | 0.00 m | 0° | -30° |

Maximum Reach: **0.75 m**

---

# Building the Project

## Using CMake

```bash
mkdir build
cd build

cmake ..
make

./kinematics_sim
```

---

## Using g++

```bash
g++ -std=c++17 -O2 -Iinclude \
src/main.cpp \
src/RoboticArm.cpp \
src/Visualizer.cpp \
-o kinematics_sim

./kinematics_sim
```

---

# Running MATLAB Simulation

Navigate to the `matlab` directory and run:

```matlab
kinematics_simulator
```

or

```matlab
kinematics_simulator('demo')
```

---

# Interactive Commands

```
set <joint> <angle>
all <θ1> <θ2> <θ3>
reset
matrices on
matrices off
ascii on
ascii off
info
quit
```

---

# Software Design

The project follows an object-oriented architecture where each component has a single responsibility.

### Vector3

Represents three-dimensional coordinates and vector operations.

### Matrix4x4

Handles homogeneous transformation matrices and matrix multiplication.

### DHParams

Stores Denavit-Hartenberg parameters for each robotic joint.

### RoboticArm

Constructs the robotic arm, manages links, and computes forward kinematics.

### Visualizer

Displays robot state, transformation matrices, and joint information through a command-line dashboard.

---

# Key Engineering Concepts

- Forward Kinematics
- Denavit-Hartenberg Convention
- Homogeneous Coordinate Systems
- Matrix Multiplication
- Coordinate Transformations
- Object-Oriented Programming
- Modular Software Design

---

# Future Improvements

- Inverse Kinematics Solver
- ROS Integration
- OpenGL 3D Visualization
- Collision Detection
- Support for Higher DOF Manipulators
- Trajectory Planning Algorithms
- URDF Model Import

---

# Demo

Add screenshots or GIFs here.

Example:

```
images/

terminal-demo.png

matlab-output.png

robot-diagram.png
```

---

# Learning Outcomes

This project strengthened my understanding of:

- Robotics Fundamentals
- Linear Algebra
- Forward Kinematics
- Object-Oriented Programming
- Modular Software Architecture
- Mathematical Modeling
- Engineering Problem Solving

---

# License

This project is released under the MIT License.