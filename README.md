# MaixSense_ROS
[中文 README](README_ZH.md)


## Build

Documentation for building is found in

[**MaixSense-A010**](https://wiki.sipeed.com/hardware/en/maixsense/maixsense-a010/maixsense-a010.html#Secondary-development%3AAccess-ROS)

**[MaixSense-A075V](https://wiki.sipeed.com/hardware/en/maixsense/maixsense-a075v/maixsense-a075v.html#Use-ROS)**


## MaixSense-A010 ROS 2 driver (this fork)

```
ros2 run sipeed_tof_ms_a010 publisher --ros-args -p device:=/dev/serial/by-id/usb-SIPEED_...-if00-port0
```

It sets the sensor up itself (resolution, units, frame rate, exposure), so
changes made with the sensor's buttons don't matter.

| Parameter | Default | |
|---|---|---|
| `device` | `/dev/ttyUSB0` | Serial port; the `/dev/serial/by-id/...-if00-port0` link is safest |
| `resolution` | 100 | 100, 50 or 25 pixels square |
| `screen` | false | Show the picture on the sensor's screen. It halves the frame rate |
| `start_enabled` | true | false: set up with the light off and wait for `~/enable` |

Publishes `depth` (mono8 image) and `cloud` (PointCloud2) in frame `tof`.

`~/enable` (`std_srvs/SetBool`) turns the sensor's light and stream on or off.
Paused, it draws much less current, which helps when several USB devices share
a small supply: start the others first, then enable it. On exit it is left
paused if it started paused, otherwise showing its picture on the screen.

The node exits if the sensor stops sending pictures for 3 s, or stops answering
while paused, so a launch file can restart it with `respawn=True`.
