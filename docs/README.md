# A (somewhat) comprehensive guide to the PRIZM Software Stack

This guide should help you both understand how the stack functions (at time of writing, will do my best to keep this updated) and how to get the set-up to work on a brand new machine.

## Table of Contents

* [Quick Setup Guide](#quick-setup-guide)
* [Packages overview](#package-overview)
* [Dependencies](#dependencies)
* [Topside](Topside.md)
  * [Nodes and Executables](Topside.md#nodes-and-executables)
  * [Launch Files](Topside.md#launch-files)
  * [Topics and Services](Topside.md#topics-and-services)
  * [Control Overview](Topside.md#control-overview)
* [Bottomside](Bottomside.md)
  * [Navigator side programs](Bottomside.md#feather-side-programs)
  * [Feather side programs](Bottomside.md#feather-side-programs)
  * [Feather Setup](Bottomside.md#feather-set-up)

## Quick Setup Guide

This is assuming you are running a Native Ubuntu 24 install

1. [Install ROS2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
2. [Install rosdep](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html#how-do-i-use-the-rosdep-tool)
3. Clone this repo

```bash
# in your ros workspace
cd src
git clone https://github.com/RealRobotics/PRIZM
```

4. Run rosdep to fetch dependencies

```bash
# source the base ros install first
source /opt/ros/jazzy/setup.bash
# or install.zsh if you are using zsh instead of bash

cd ros2_ws # or whatever else your workspace is called
rosdep install --from-paths src -y --ignore-src
```

5. Build everything

```bash
colcon build --symlink-install
```

> If things break down here, try building the prizm_interfaces package separately first. See how [in the prizm_interfaces section](#prizm_interfaces).

6. Source your environemnt

```bash
# in your workspace folder
source install/setup.bash #or setup.zsh if you are using zsh
```

7. In two separate terminals, launch the following

```bash
ros2 launch hitech_bindings comms.launch.py
ros2 launch hitech_bindings driver.launch.py
```

As annoying as it is to have these two in separate terminals, this guarantees that the servo lifetime does not outlast the communication bridge (i.e. the servos are always zeroed before shutdown).

8. From here, you have a number of topics and services that you can use to control the servos or get data out of them. See [Topside topics and services reference](Topside.md#topics-and-services) for a comprehensive list.

## Package Overview

PRIZM (this repo) is a ROS2 macropackage (i.e. one folder housing a bunch of packages). Some of the folders however are either not ROS2 packages or currently not in use. A quick breakdown of the stack's current state (as of 12/26):

### In use

#### [can_feather_firmware](../can_feather_firmware/)

A mirror copy of whatever firmware the CAN feather is running. Currently, this uses Adafruit's Circuitpython and asyncio to run a configurable amount ($n \in \mathbb{Z}$) of servos with a matching number of current sensors.

All the firmware does is listen for incoming serial messages (built and sent by [hitech bindings](../hitech_bindings/)) and echo back whatever CAN data the servos sent over the same serial port. The echo-ing technically works immediately, but the servos will not talk to you until you trigger the [echo paramters service](Topside.md#topics-and-services.md) from topside. If any of the current sensors ever record a value greater than the configured stall current, an interrupt is triggered. This sets the Servo in E-Stop mode, which must be manually release by calling the relevant Service (see [the estop release service](Topside.md#topics-and-services)).

##### A quick aside on configuring

The run-time configuration of the feather is done by pulling from [the relevant config file](../can_feather_firmware/settings.toml).

The firmware does not currently take care of programming the servo. There are plans for it in the future, but for the time being make sure whatever servo you are using is configured as follows:

* Servo ID: The ID you want the servo to have. Must be unique for each servo.
* CAN ID: The legally distinct ID that only the feather firmware needs to know. Must be unique for each servo.
* Run Mode: Must be Multi-Turn for each servo. Please do not try to update the servo to get speed control mode. @VFrancescon tried that already and it did not go well.
* Servo Min/Zero/Max: Minimum/Zero/Maximum position. The topside half of the stack enforces these in software, but it would not hurt to set it here too as an additional failsafe.

Everything else should work with the system defaults.

#### [hitech_bindings](../hitech_bindings/)

That is indeed a typo, but I have now grown fond of it. This ROS2 package has two main roles:

1. Spin up a configurable node that holds a topside copy of a Servo's state. This also handles communication to and from the CAN Feather over UDP through the Navigator board on the Blue ROV.
2. A collection of executable nodes that serve as quick triggers for services, or publishers for frequently used debugging topics.

#### [prizm_interfaces](../prizm_interfaces/)

All the custom messages and services used by the macropackage. Sometimes when building the whole stack from scratch, you will see colcon complain about this being missing. A quick solution is to build this package individually and first with something like

```bash
# in workspace folder
colcon build --symlink-install --packages-select prizm_interfaces
```

### Not in use

#### [prizm_ik](../prizm_ik/)

Placeholder. Will run the inverse kinematics from claw state to motor inputs.

#### [prizm_slam](../prizm_slam/)

Launch files and configurations for an off-the-shelf SLAM package

#### [prizm_state_estimator](../prizm_state_estimator/)

Placeholder. Will run the odometry based on the motor states.

## Dependencies

Importantly, I am assuming you already have ROS2 Jazzy installed on a Native Ubuntu 24 install (everything will work with WSL2, except the joystick control).

As of time of writing, there is no major outside dependencies on the code that a quick rosdep call won't fix. Do make sure you have [rosdep installed](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Rosdep.html#how-do-i-use-the-rosdep-tool).

```bash
# in workspace folder
rosdep install --from-paths src -y --ignore-src
```

## Author

Vittorio Francescon, UoL
[vittorio.francescon@gmail.com](mailto:vittorio.francescon@gmail.com)
