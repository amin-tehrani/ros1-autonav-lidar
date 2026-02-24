# Intelligent Robotics 2023-2024

This repository contains a ROS 1 package that provides an autonomous navigation and obstacle detection pipeline for a mobile robot (e.g., TIAGo).

Using the standard ROS navigation stack and a custom PCL-based perception pipeline, the system allows the robot to navigate to a specified target point in a known map. Upon arrival, it scans the environment to detect, filter, and cluster nearby obstacles using 2D LiDAR data.

## Table of Contents
- [Intelligent Robotics 2023-2024](#intelligent-robotics-2023-2024)
  - [Table of Contents](#table-of-contents)
  - [Dependencies](#dependencies)
  - [System Architecture](#system-architecture)
    - [Nodes](#nodes)
    - [Custom Action](#custom-action)
  - [Building the Package](#building-the-package)
  - [Usage](#usage)
  - [Launch Files](#launch-files)
  - [Parameters](#parameters)

## Dependencies

This package is built for ROS 1 (catkin) and depends on the standard ROS navigation stack and PCL (Point Cloud Library).

*   `roscpp`
*   `std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `tf2_msgs`
*   `actionlib`, `actionlib_msgs`
*   `move_base`, `move_base_msgs`
*   `pcl_ros`, `pcl_conversions`
*   `libpcl-all-dev`

## System Architecture

The pipeline is composed of four main nodes that process laser scans, detect obstacles, manage navigation, and interface with the user.

### Nodes

1.  **`laser_filter`**
    *   **Subscribes to:** `/scan` (`sensor_msgs/LaserScan`)
    *   **Publishes to:** `/filtered_scan` (`sensor_msgs/LaserScan`)
    *   **Description:** Filters the raw 2D laser scan. It discards points below a minimum range threshold. It then converts the scan to a PCL PointCloud, applies RANSAC segmentation to detect and remove straight lines (which typically represent walls or known map boundaries), and publishes the remaining points (potential obstacles) as a filtered laser scan.

2.  **`obstacles_scanner`**
    *   **Subscribes to:** `/filtered_scan` (`sensor_msgs/LaserScan`)
    *   **Publishes to:** `/obstacles` (`sensor_msgs/PointCloud`)
    *   **Description:** Takes the filtered laser scan, extracts the 2D coordinates of the points, and applies a custom Euclidean distance-based clustering algorithm. It groups nearby points into distinct obstacles, calculates the centroid for each group, and publishes these centroids as a PointCloud.

3.  **`controller`**
    *   **Action Server:** `controller` (`ir2324_group_26/DetectAction`)
    *   **Description:** Acts as the central orchestrator. It provides an Action Server that accepts a target `pointB`. Upon receiving a goal:
        1. It uses a `move_base` action client to autonomously navigate the robot to `pointB`.
        2. Once the robot reaches the target, it waits to receive the clustered obstacle centroids from the `/obstacles` topic.
        3. Returns the detected obstacles as the result of the action and sends continuous string feedback regarding its current state ("moving", "stopped", "detecting", etc.).

4.  **`start_action`**
    *   **Action Client:** Connects to `controller`
    *   **Description:** A command-line node to trigger the pipeline. It takes the X and Y coordinates of the target point as arguments, sends the goal to the `controller` action server, and prints the feedback and the final resulting obstacle coordinates to the console.

### Custom Action

**`Detect.action`**
```action
# Goal
Header header
geometry_msgs/Point pointB
---
# Result
geometry_msgs/Point[] obstacles
---
# Feedback
string current_state
```

## Building the Package

Clone the repository into your catkin workspace's `src` directory and build it using `catkin_make` or `catkin build`:

```bash
cd ~/catkin_ws/src
# Clone or place the ir2324_group_26 folder here
cd ~/catkin_ws
catkin_make
source devel/setup.bash
```

## Usage

1.  **Start the Simulation/Robot and Navigation stack.**
    You can use the provided launch file which starts the `map_server`, `move_base` (with the custom configuration), and the `controller` node:
    ```bash
    roslaunch ir2324_group_26 move_base.launch
    ```

2.  **Start the Perception Nodes.**
    In separate terminals, run the filter and scanner nodes:
    ```bash
    rosrun ir2324_group_26 laser_filter
    rosrun ir2324_group_26 obstacles_scanner
    ```

3.  **Send a Goal.**
    Run the `start_action` client, specifying the X and Y coordinates of your target point `pointB`:
    ```bash
    rosrun ir2324_group_26 start_action <X_COORD> <Y_COORD>
    ```
    *Example:* `rosrun ir2324_group_26 start_action 2.0 1.5`

## Launch Files

*   **`move_base.launch`**:
    *   Loads a static map `map.yaml` from the `tiago_iaslab_simulation` package.
    *   Starts the `move_base` node, loading custom parameters for global/local costmaps and the local planner from the `params/` directory.
    *   Starts the `controller` action server node.

## Parameters

The package utilizes the `params/` directory to configure the navigation stack:
*   `base_local_planner_params.yaml`
*   `costmap_common_params.yaml`
*   `global_costmap_params.yaml`
*   `local_costmap_params.yaml`
*   `move_base_params.yaml`

Additionally, the perception nodes can be tuned using ROS parameters:
*   **`laser_filter`**:
    *   `min_laser_range`: Minimum range to consider (default: 0.2m).
    *   `pcl_dist_threshold`: RANSAC distance threshold for line removal (default: 0.1m).
*   **`obstacles_scanner`**:
    *   `dist_threshold`: Euclidean distance threshold for clustering points into a single obstacle (default: 0.05m).
