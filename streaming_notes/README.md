# Data Collection

## Video Streaming

The main camera on the BlueROV streams to the endpoint ```udp://192.168.2.1:5600```.

So far I have found two ways to access it:

1. Cockpit: This allows you to stream and record simultaneously.

2. GStream: got a stream working so far, not sure how to get that to record.

### GStream

The working command is:

```bash
gst-launch-1.0 udpsrc port=5600 caps='application/x-rtp, media=(string)video, clock-rate=(int)90000, encoding-name=(string)H264' ! rtph264depay ! avdec_h264 ! queue ! autovideosink
```

My understanding is that we could tie the gst stream to a ROS node via [gscam](https://docs.ros.org/en/humble/p/gscam/).

## Current Sensors

Using ```asyncio``` in CircuitPython, we should be able to integrate the the current sensors in the CAN feather, allowing for interrupts.
There is [a good guide](https://learn.adafruit.com/cooperative-multitasking-in-circuitpython-with-asyncio?view=all) for it here.
Worst case scenario to switch over to ArduinoC, which would be a pain, but acceptable so long as it works.
 