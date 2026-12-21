# Topside documentation

This file keeps contains a reference for all the topside executables and how to interact with them. This will need updating as more functionality (odometry, mapping, state estimation, inverse kinematics) is added.

## Nodes and Executables

### [hitech_driver](../hitech_bindings/src/hitech_bindings.cpp)

Handles incoming and outgoing data from the feather through the udp/serial bridge and holds a topside copy of all the known servo info, which is published regularly out for other topside programs to receive and process.

This node is configurable to change the number of servos instantiated, their software limits (position, pwm, stall current). See the [test file config](../hitech_bindings/config/test_driver.yaml) for an example.

The node will generally refuse to start up if you configure this wrong, so there should be no risk of doing anything dangerous.

### [setPosition.py](../hitech_bindings/scripts/setPosition.py)

Sets the position (angle + turn) of a single servo with CLI arguments.

* -h, --help show this help message and exit
* --angle ANGLE, -a ANGLE target angle in HEX form
* --turn TURN,  -t TURN target turn
* --servo_id SERVO_ID, -sid SERVO_ID

Example usage:

```bash
# in a sourced environment
ros2 run hitech_bindings setPosition.py -sid 99 -a 4096 -t 0
# sets servo id 99 (dec) to angle 4096hex (90deg) and turn 0
```

### [releaseEStop.py](../hitech_bindings/scripts/releaseEStop.py)

Releases the e-stop for a given servo, specified with CLI arguments.

* -h, --help            show this help message and exit
* --servo_id SERVO_ID, -sid SERVO_ID

Example usage:

```bash
# in a sourced environment
ros2 run hitech_bindings releaseEStop.py -sid 99
# releases the estop for servo id 99 (dec)
```

### [joyControl.py](../hitech_bindings/scripts/joyControl.py)

Listens for a Joy message (normally sent by a built-in ROS2 joystick package) and translates them to instructions for [the driver](#hitech_driver) to send further downstream.

Controls:

> to follow soon when the new version of this is implemented. this sort of needs a general idea of what inputs the robot needs, so it might be a minute.

### [setStreamingParams.py](../hitech_bindings/scripts/setStreamingParams.py)

Sets the streaming parameters for a given servo, both specified with CLI arguments.

* --servo_id SERVO_ID, -sid SERVO_ID
                        servo id
* --stream_time STREAM_TIME, -st STREAM_TIME
                        stream time
* --addr_00 ADDR_00, -a00 ADDR_00
                        streaming addr 0,0
* --addr_01 ADDR_01, -a01 ADDR_01
                        streaming addr 0,1
* --addr_10 ADDR_10, -a10 ADDR_10
                        streaming addr 1,0
* --addr_11 ADDR_11, -a11 ADDR_11
                        streaming addr 1,1
* --addr_20 ADDR_20, -a20 ADDR_20
                        streaming addr 2,0
* --addr_21 ADDR_21, -a21 ADDR_21
                        streaming addr 2,1
* --addr_30 ADDR_30, -a30 ADDR_30
                        streaming addr 3,0
* --addr_31 ADDR_31, -a31 ADDR_31
                        streaming addr 3,1

> I know this is a big of an eyesore. To make things a bit tidier, I have made the default be a 10Hz streaming of Position, Turn, Pwm and Voltage , so all you have to do is specify the servo id.

```bash
# in a sourced environment
ros2 run hitech_bindings setStreamingParams.py -sid 99
# uses the defaults
```

## Launch Files

### [driver.launch.py](../hitech_bindings/launch/driver.launch.py)

Spins up the driver node and loads the [default config file](../hitech_bindings/config/hiteach_driver.yaml). Spin this separately from and after the [data bridge](#commslaunchpy) to ensure that the servos boot up and return to their zero position properly.

### [comms.launch.py](../hitech_bindings/launch/comms.launch.py)

Sets up a communication bridge (serial or udp) using the relevant [config files](../hitech_bindings/config/). By default, this is set to UDP and should be left as such. Serial is an option in case you are developing with the CAN Feather plugged directly into the topside pc (i.e. developing without the ROV). Make sure this is started before [the motor driver](#driverlaunchpy) to gurantee proper zero-ing of the servos.

## Topics and Services

These are the topics published and subscribed by the [main driver](#driverlaunchpy) and the services advertised by it.

### Published topics

| Topic | Interface | Used by |
| :--: | :--: | :-: |
| /HitechPosition | [prizm_interfaces/msg/HitechPosition](../prizm_interfaces/msg/HitechPosition.msg) | Other topside processes that need servo positions |
| /HitechStatus | [prizm_interfaces/msg/HitechStatus](../prizm_interfaces/msg/HitechStatus) | Other topside processes that need the full servo status |
| /serial_write | [std_msgs/msg/UInt8MultiArray](https://docs.ros.org/en/ros2_packages/jazzy/api/std_msgs/msg/Int8MultiArray.html) | If comms bridge is in serial mode, sent over to comms node for echo-ing to feather |
| /udp_write | [udp_msgs/msg/UdpPacket](https://docs.ros.org/en/ros2_packages/humble/api/udp_msgs/msg/UdpPacket.html) | If comms bridge is in udp mode, sent over to comms node for echo-ing to feather |

### Subscribed topics

| Topic | Interface | Helper |
| :-: | :-: | :-: |
| /position_input | [prizm_interfaces/msg/HitechPosition](../prizm_interfaces/msg/HitechPosition.msg) | [single servo](#setpositionpy), [multi-servo](#joycontrolpy) |
| /serial_read | [std_msgs/msg/UInt8MultiArray](https://docs.ros.org/en/ros2_packages/jazzy/api/std_msgs/msg/Int8MultiArray.html) | [the hitech driver](#hitech_driver) already handles it internally when in use |
| /udp_read | [udp_msgs/msg/UdpPacket](https://docs.ros.org/en/ros2_packages/humble/api/udp_msgs/msg/UdpPacket.html) | [the hitech driver](#hitech_driver) already handles it internally when in use |

### Services

| Topic | Interface | Helper |
| :-: | :-: | :-: |
| /release_e_stop | [prizm_interfaces/srv/ReleaseEStop](../prizm_interfaces/srv/ReleaseEStop) | [release utility](#releaseestoppy) |
| /set_position | [prizm_interfaces/srv/SetHitechPosition](../prizm_interfaces/srv/SetHitechPosition) | [set single position](#setpositionpy) |
| /set_stream_params | [prizm_interfaces/srv/SetStreamRegisters](../prizm_interfaces/srv/SetStreamRegisters) | [set streaming parameters](#setstreamingparamspy) |

## Control Overview

Generally, the workflow should be something like this:

1. Terminal 1: Start comms with Feather ([comms.launch.py](../hitech_bindings/launch/comms.launch.py))

```bash
# in a sourced environment
ros2 lauch hitech_bindings comms.launch.py
```

2. Terminal 2: Start the servo driver ([driver.launch.py](../hitech_bindings/launch/driver.launch.py))

```bash
# in a sourced environment
ros2 lauch hitech_bindings driver.launch.py
```

3. In a third terminal, you can now:

    * Set an individual servo position with [setPosition](#setpositionpy)
    * Enable streaming with [streaming parameters](#setstreamingparamspy)
    * Enable joystick control with [joystick](#joycontrolpy)

## Author

Vittorio Francescon @ UoL
[vittorio.francescon@gmail.com](mailto:vittorio.francescon@gmail.com)
