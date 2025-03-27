# OCS2 (ROS2) Toolbox

## Summary
This repository is developed based on [OCS2](https://github.com/leggedrobotics/ocs2), and features that are not supported at the moment:

* ocs2_mpcnet
* ocs2_doc

## Installation
### Prerequisites
The OCS2 library is written in C++17. It is tested under Ubuntu 22.04 with library versions as provided in the package sources.

### Dependencies
* C++ compiler with C++17 support
* ros2 jazzy
* Eigen (v3.4)
* Boost C++ (v1.74)
* For rigid multi-body dynamics library and self collision support clone Pinocchio and HPP-FCL into your workspace
```
# install pinocchio
git clone --recurse-submodules --branch ros2 https://github.gatech.edu/GeorgiaTechLIDARGroup/pinocchio.git
# install hpp-fcl
git clone --recurse-submodules --branch devel https://github.gatech.edu/GeorgiaTechLIDARGroup/hpp-fcl.git
```
* For various robotic assets used in OCS2 unit tests and the robotic examples
```
# Clone ocs2_robotic_assets in ros2_ws/src
git clone --branch ros2 https://github.gatech.edu/GeorgiaTechLIDARGroup/ocs2_robotic_assets.git
```
* plane_segmentation_ros2
```
# Clone plane_segmentation_ros2 in ros2_ws/src
git clone --branch main https://github.gatech.edu/GeorgiaTechLIDARGroup/plane_segmentation.git
```
* others
```
sudo apt-get install ros-jazzy-grid-map-cv ros-jazzy-grid-map-msgs ros-jazzy-grid-map-ros ros-jazzy-grid-map-sdf libmpfr-dev libpcap-dev libglpk-dev
```

### Build
```
colcon build ocs2
```
