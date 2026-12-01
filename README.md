# Tello Control – ROS 2 Humble

ROS 2 implementation for the control and visual localisation of the DJI Tello drone using ArUco markers.

## Implemented nodes

| Node | Description |
|---|---|
| `takeoff_land` | Basic takeoff and landing operations. |
| `height` | Proportional altitude control using the ToF sensor. |
| `square` | Point-to-point control for a square trajectory. |
| `tello_aruco_localisation` | Relative position estimation using a single ArUco marker. |
| `tello_aruco_localisation_4_4` | Global position estimation using four ArUco markers and measurement fusion. |

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- DJI Tello
- Tello ROS Driver
- ros2_shared
- ArUco OpenCV
- NumPy
- Transforms3d
- TF2

## Required repositories

- [Tello ROS](https://github.com/clydemcqueen/tello_ros)
- [ros2_shared](https://github.com/ptrmu/ros2_shared)

## Documentation

The accompanying Tello User Manual describes the installation, communication interfaces, flight control, camera calibration, ArUco detection, coordinate transformations, localisation algorithms and waypoint-based navigation.

## Safety

Flight experiments must be performed in a controlled environment. Communication, sensor measurements and localisation data must be verified before executing autonomous flight controllers.