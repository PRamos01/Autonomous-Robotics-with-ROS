# Mobile-Robotics-ROS

A ROS-based repository focused on mobile robotics, including localization, path planning, navigation, and reinforcement learning using TurtleBot3. The project combines classical robotics algorithms with learning-based approaches for autonomous navigation.

## Overview

This repository explores core mobile robotics problems:

- Robot localization using probabilistic methods (AMCL)
- Path planning in unknown environments (RRT)
- Autonomous navigation with ROS
- Reinforcement learning using Q-learning
- Experiments with TurtleBot3 datasets (simulation and real-world)

## Repository Structure

- **rtt_planner/**  
  RRT-based path planning implementation for motion planning in complex environments.

- **amcl_real/**  
  Adaptive Monte Carlo Localization (AMCL) setup for robot localization in ROS.

- **turtlebot3_datasets/**  
  Datasets collected from TurtleBot3 experiments for testing and evaluation.

- **turtlebot3_qlearning/**  
  Q-learning implementation for autonomous navigation tasks.

- **waypoints_navigation/**  
  ROS-based waypoint navigation system for goal-driven movement.

## Features

- ROS-based modular architecture  
- Classical and learning-based robotics approaches  
- TurtleBot3 simulation and real-world support  
- Path planning, localization, and navigation pipelines  
- Reproducible experiments with datasets  

## Technologies

- ROS (Robot Operating System)
- Python / C++
- TurtleBot3
- RRT (Rapidly-exploring Random Trees)
- AMCL (Adaptive Monte Carlo Localization)
- Q-learning

## Purpose

This repository is intended for learning and experimentation in mobile robotics, bridging theoretical concepts with practical ROS implementations.
