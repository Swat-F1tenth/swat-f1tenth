# Swarthmore College F1TENTH Roboracer Team

Welcome to the GitHub repository containing code for Swarthmore's Roboracer team! The auto package holds all driving algorithms and the pid_msgs package contains custom message types used for wall following. The auto package is of build type ament_python and the pid_msgs package is of build type ament_cmake.

If you would like to follow the steps below to set up an F1TENTH vehicle or the F1TENTH gym simulation, first 
please ensure you have created an SSH key for GitHub.

## Setting up the car (NVidia Jetson)
    mkdir -p ~/swat_ws/src && cd ~/swat_ws/src
    git clone https://github.com/Swat-F1tenth/swat-f1tenth.git
    vcs import < swat-f1tenth/car.repos
    git -C f1tenth_system submodule update --init --recursive
    cd ~/swat_ws
    rosdep install --from-paths src --ignore-src -y
    colcon build --symlink-install
    source install/setup.bash

Our car-specific changes (VESC calibration, joystick/lidar config, bringup
launch, odometry fix in vesc_to_odom) live on the swat-foxy branch of our
forks of f1tenth_system and vesc.

## Setting up a laptop (simulator)
    mkdir -p ~/swat_ws/src && cd ~/swat_ws/src
    git clone https://github.com/Swat-F1tenth/swat-f1tenth.git
    vcs import < swat-f1tenth/sim.repos
    cd ~/swat_ws
    rosdep install --from-paths src --ignore-src -y
    colcon build --symlink-install

## Daily workflow
    cd ~/swat_ws/src/swat-f1tenth && git pull
    cd ~/swat_ws && colcon build --symlink-install

## Rules
- Never push to main directly
- If you want to merge branches, open a pull request
- Don't edit code on the Jetson! Develop on a laptop, push to the repo, and then pull from the car.