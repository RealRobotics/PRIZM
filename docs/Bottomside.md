# Bottomside documentation

This section covers both the setup on the Navigator board and the firmware running on the feather. The current setup is made in such a way none of this is required knowledge, until we have to build a new robot from scratch.

## Navigator side programs

Currently, all that is setup on the Navigator board is a bridge between the physical USB port on the Navigator and an arbitrary UDP port. This process is detailed in [this readme file](../can_feather_firmware/README.md#udp-bridge-through-the-bluerov2-navigator-blueos). We do not use the BlueOS bridges utility, because I geniunely could not get it to work.

## Feather side programs

The Feather has 2 main jobs at the moment:

1. Repeat incoming serial instructions (serial from the Navigator, whom in turn receives them in UDP from [topside](Topside.md#commslaunchpy)) onto the CAN bus, as well as echo to the serial port any data coming out of the CAN bus.

> Note: This functionality has two main caveats
>
> * The instructions received are not validated besides a very basic buffer stitching in case an instruction is broken up between two transmissions. It is the [hitech driver](Topside.md#hitech_driver)'s job to ensure the instructions are valid. If they are not valid, the servos will not respond to them.
> * Valid instructions with non-valid servo ids are also dropped. The list of valid Servo and CAN IDs is set [in the config file](../can_feather_firmware/settings.toml).

2. Monitor the current at each servo through the INA260 current sensors mounted. If the current crosses an arbitrary threshold (defined ad-hoc for each servo in [the config file](../can_feather_firmware/settings.toml)), the servo is placed in e-stop mode and must be released with the [appropriate service](Topside.md#services) from Topside.

## Feather set-up

The (software) setup is fairly straight-forward and mostly involves copying files from [the firmware folder](../can_feather_firmware/). This assumes you are working from a fresh feather:

1. [Follow the CircuitPython guide](https://learn.adafruit.com/welcome-to-circuitpython)
2. Give yourself read/write access to the Feather (if necessary)
3. Copy [code.py](../can_feather_firmware/code.py) and [boot.py](../can_feather_firmware/boot.py) to the feather root
4. Modify the [config file](../can_feather_firmware/settings.toml) to reflect your system setup.
5. The feather should spin up as soon as it's powered on (USB will do that). From here you should be able to send commands to it [through the comms bridge](Topside.md#commslaunchpy).

## Wiring up

The CAN comms come out of the green terminal block on the opposite end of the RP2040 Feather from the USB port.

The INA260 sensors use I2C for communication and each gets a GPIO pin to raise an interrupt when the current threshold is crossed.

[This schematic](./images/two_servo_mockup.pdf) contains a quick mockup of what the wiring should look like.

Also to note the USB port to use on the Navigator board. [This picture](./images/usb_port.jpeg) shows which one the setup uses.

At some point the bridge will be smarter and able to cope with changing ports and the such, but for the time being the board that is specifically in the lab (label on the backside reads [SERVCTRL](./images/servo_label.jpeg)) in that specific USB port will be needed to work.

## Author

Vittorio Francescon @ UoL
[vittorio.francescon@gmail.com](mailto:vittorio.francescon@gmail.com)
