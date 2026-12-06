# Robot Motion Planning Using MATLAB, ROS and Gazebo

## Overview

This repository presents the implementation and simulation of three established robot motion-planning algorithms: A* (A-Star), Probabilistic Roadmap (PRM), and Rapidly Exploring Random Tree (RRT). The project explores their application to mobile robot navigation, obstacle avoidance, path generation, and waypoint tracking using MATLAB, the Robot Operating System (ROS), and Gazebo.

The algorithms are established methods in robotics. This project focuses on their practical implementation, integration, and demonstration rather than proposing new motion-planning algorithms.

## Motion-Planning Methods

| Algorithm | Approach | Purpose |
| --- | --- | --- |
| A* | Heuristic graph search | Find a path using accumulated cost and estimated remaining cost |
| PRM | Sampling-based roadmap | Connect sampled configurations and search for a feasible path |
| RRT | Sampling-based tree expansion | Explore the environment and construct a feasible route toward a goal |

### A* (A-Star)

A* evaluates candidate nodes using `f(n) = g(n) + h(n)`, where `g(n)` is the accumulated path cost and `h(n)` is the estimated remaining cost. The repository includes a compressed A* demonstration archive.

### Probabilistic Roadmap (PRM)

The MATLAB PRM script uses an occupancy grid with circular obstacles and the existing `robotics.PRM` planner. It configures 50 roadmap nodes and a connection distance of 5, computes a path between specified start and goal coordinates, visualizes the roadmap, and sends waypoint-following velocity commands through ROS.

### Rapidly Exploring Random Tree (RRT)

The MATLAB RRT script implements random configuration sampling, nearest-vertex selection, incremental tree expansion, line-circle collision checking, and path reconstruction. It visualizes tree growth and uses ROS odometry and velocity commands to guide a TurtleBot3 along the generated waypoints. Gazebo SDF models mark the start and goal positions.

## Repository Contents

| File | Description |
| --- | --- |
| `Astar algorithm Demo.rar` | A* demonstration archive |
| `Probabilistic Road Map Demo.rar` | PRM demonstration archive |
| `RRT Path Planning Demo 3.rar` | RRT demonstration archive |
| `prmgazebo (1).m` | MATLAB PRM planning and ROS waypoint-following script |
| `rrt_path_planning.m` | MATLAB RRT planning and TurtleBot3 path-following script |
| `start_marker.sdf` | Red spherical start marker for Gazebo |
| `goal_marker.sdf` | Green spherical goal marker for Gazebo |

## Software Requirements

- MATLAB with compatible Robotics System Toolbox and ROS Toolbox functionality
- A ROS 1 environment and running ROS master
- Gazebo with ROS integration, including the model-spawning service for the RRT script
- A compatible mobile robot simulation (TurtleBot3 for the RRT example)
- An archive extraction utility supporting RAR files

The scripts use MATLAB robotics APIs that may require an older compatible release or adaptation for newer releases. Exact software versions are not documented in the repository.

## Getting Started

Clone the repository:

```bash
git clone https://github.com/Bethel204/Robot-Motion-Planning.git
cd Robot-Motion-Planning
```

Extract the desired demonstration archive and inspect its contents. For the standalone MATLAB scripts, configure and launch a compatible ROS/Gazebo simulation before running the examples. Ensure the simulated robot provides `/odom` and accepts commands on `/cmd_vel`. The RRT script also subscribes to `/scan` and uses `/gazebo/spawn_sdf_model` to place markers.

Open the PRM script in MATLAB and run it from the editor. For RRT, set the current MATLAB folder to the repository directory, then run:

```matlab
rrt_path_planning
```

## Scope and Limitations

These examples are intended for simulation and educational exploration. They use predefined obstacle geometry and do not establish a benchmark comparison or guarantee safe navigation. The RRT script reconstructs a path from the last added vertex even if the goal has not been reached; explicit goal-success checks and additional collision and controller safeguards are recommended before further deployment. Although the script subscribes to laser scans, it does not use those measurements for online collision avoidance.

## Foundational References

- Hart, P. E., Nilsson, N. J., & Raphael, B. (1968). A formal basis for the heuristic determination of minimum cost paths. *IEEE Transactions on Systems Science and Cybernetics*, 4(2), 100–107. https://doi.org/10.1109/TSSC.1968.300136
- Kavraki, L. E., Švestka, P., Latombe, J.-C., & Overmars, M. H. (1996). Probabilistic roadmaps for path planning in high-dimensional configuration spaces. *IEEE Transactions on Robotics and Automation*, 12(4), 566–580. https://doi.org/10.1109/70.508439
- LaValle, S. M. (1998). *Rapidly-exploring random trees: A new tool for path planning*. Technical Report TR 98-11, Iowa State University.

These references acknowledge the original algorithmic foundations. Any additional third-party code or demonstration materials should be credited according to their original sources and licenses.

## Repository Maintainer

**Ugochukwu Bethel Okoro**  
GitHub: [Bethel204](https://github.com/Bethel204)
