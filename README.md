# SurveillanceBot: Autonomous Mapping & Navigation System 🤖📡

[![ROS](https://img.shields.io/badge/ROS-Kinetic%2FMelodic%2FNoetic-blue.svg)](http://www.ros.org/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-orange.svg)](http://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.x-green.svg)](https://www.python.org/)

An autonomous indoor surveillance robot system built using a TurtleBot in a simulated environment. The system integrates environment mapping, localization, motion planning, and autonomous control into a single end-to-end pipeline, allowing the robot to map an unknown room and navigate safely to user-specified coordinates without human steering.

Developed as a Robotics project at the **University of the Witwatersrand — School of Computer Science**.

---

## 📺 Project Demo & Documentation

📊 **Watch the Robot in Action:** [SurveillanceBot Live Navigation Demo Video](https://github.com/Gideon-workspace/SurveillanceBot/releases/tag/v1.0) *(Available under Release Assets)*

---

## 👥 Authors
* **Salimata Mbaye** 
* **Onthatile Makgate** 
* **Mashego Mabeloane** 
* **Lesedi Lengosane**

---

## ⚙️ Core Architecture & System Pipeline

The system seamlessly wires together four core robotics disciplines:

### 1. Environment Mapping (SLAM)
* Utilizes the **ROS GMapping** package to implement Simultaneous Localization and Mapping.
* As the TurtleBot moves, laser scans build an incremental **occupancy grid map** defining free space, walls, and obstacles.
* **Tuning:** Configured with `minimumScore=100` to prevent rotational errors and eliminate map misalignment.

### 2. Map Processing & Obstacle Inflation
* Implements **C-Space (Configuration Space)** concepts by inflating obstacles using a custom **NumPy-driven vector grid matrix**.
* This expands structural walls by the robot's physical radius, adding a crucial safety buffer that prevents the robot from colliding with corners or hugging walls too tightly during navigation.

### 3. Path Planning ($A^*$ Algorithm)
* Calculates the optimal, collision-free path from the robot's current coordinate to the target destination using a custom Python implementation of the **$A^*$ Search Algorithm**.
* Evaluates nodes dynamically using the Euclidean distance heuristic function:
  $$f(n) = g(n) + h(n)$$

### 4. Autonomous Control (Proportional Controller)
* Translates the planned $A^*$ path coordinate list into physical robot movement.
* Extracts real-time simulator localization data using the Gazebo model state service.
* Converted orientations from **Quaternions to Euler (Yaw)** to compute heading errors.
* Employs a **Proportional (P) Controller** to scale linear and angular velocities, publishing directly to the `/cmd_vel_mux/input/navi` topic for smooth trajectory tracking.

---

## 🛠️ Prerequisites & ROS Setup

This project requires a functional installation of the Robot Operating System (ROS) environment alongside Gazebo. 

* To configure, install, and initialize your workspace environment correctly, please follow the official step-by-step instructions on the [ROS Installation Wiki](http://wiki.ros.org/ROS/Installation).

---

## 📁 Repository Structure

```text
├── documentation/       # Comprehensive system reports and assignment briefs
├── navigator.py         # Main execution script handling pathfinding, inflation, and control pipelines
└── README.md            # Project landing page (this file)
