# Hardware and integration

OpenUav is the autonomy layer. It does not include a flight controller, power system, or radio. This document covers the stack around it.

## Roles

- Flight controller: PX4 on Pixhawk or ArduPilot. It stabilizes the vehicle, runs failsafes, and exposes MAVLink.
- Companion computer: runs OpenUav perception and planning. A Jetson Orin Nano, an RK3588 SBC, or a small x86 box are candidates. The simulation is CPU-only; real detection and SLAM need more.
- Sensors: global camera with depth (OAK-D, RealSense, or similar), 2D lidar, IMU and barometer, optical flow, downward camera, UWB anchors, and an AprilTag dock.
- Radio: phone BLE, a drone BLE radio or companion Bluetooth, and MAVLink over a telemetry radio, Ethernet, or another link. Use authenticated links where the hardware supports it.
- Power: battery, ESCs, motors, props, and compute power. Monitor voltage, current, and temperature. Plan a failsafe landing and a safe discharge.

## Platform choices

A small indoor quad in the 250-500 mm class is a reasonable starting point for a confined test. It needs enough payload for a companion computer, camera, and radio. An outdoor platform adds RTK GPS, redundancy, and a parachute or other recovery option.

The autonomy is transportable across airframes through MAVLink and a sensor abstraction. The flight controller and the sensor mount are the porting cost. A small flight controller without companion compute cannot run the perception and planning stack; the compute has to ride with the drone or be tethered in a bench test.

## Integration sequence

1. Define the airframe, flight controller firmware, and telemetry link. Use MAVLink 2 signing if available.
2. Run SITL with PX4 or ArduPilot in Gazebo or another simulator. Feed simulated depth, lidar, and odometry. Run the state machine against those sensors.
3. Run hardware-in-the-loop with the real flight controller, real compute, and simulated sensors. Check latency, determinism, and failsafes.
4. Bench test with props off. Check current, voltage, link, and failsafe triggers.
5. Run a confined test in a netted area with a spotter, low altitude, low speed, a geofence, and an emergency stop. Complete the legal and security review first.
6. Operate with a checklist, logs, and a recovery plan. Increase difficulty only after the previous step is clean.

## Positioning

Outdoor flight can use RTK GPS, barometer, and compass or GPS heading. Indoor GPS is unavailable. Use visual-inertial odometry, optical flow, a downward camera, lidar, or UWB anchors. UWB reaches 5-30 cm with good anchor geometry. BLE channel sounding reaches 10-50 cm in favorable conditions with BLE 6 silicon. BLE RSSI is 1-3 m and is a coarse fix. Use the highest-quality fix available and gate the final 1.5 m decision on it.

An AprilTag dock gives a precise local fix when the drone sees the tag. It is line-of-sight and range-limited. It is a good final approach aid, not a substitute for state estimation.

## Sensors and perception

A depth camera gives obstacle geometry and a depth grid. Calibrate depth scale, exposure, and rolling shutter. A 2D lidar is useful for floor obstacles; a 3D lidar handles clutter. Fuse the sources rather than trusting one.

A YOLO-class detector or a smaller model appropriate to the compute can find people and devices. Measure frames per second and latency at the real compute budget. A detection that arrives after the drone has passed is not avoidance. Run the detector and the planner on the same clock, and drop stale detections.

An IMU, barometer, and optical flow support state estimation. They are not obstacle detectors. An AprilTag or ArUco detector provides the dock pose for the final landing. Choose a tag family and size that the camera can see at the expected range and lighting.

## Radio and phone

BLE lets the phone advertise and the drone scan. Pairing and encryption matter. RSSI is coarse; use AoA, channel sounding, or UWB when you need ranging. The phone app can host a GATT service for mission commands, perimeter, landing pad, and telemetry. A native app is usually more reliable than a web app for background connection and control.

MAVLink carries telemetry and commands. Use a telemetry radio or Ethernet. Treat the link as untrusted. MAVLink 2 signing and application-level authentication help. Do not rely on a single link; define a failsafe for loss of each link.

UWB anchors and a tag or radio give ranging. Line of sight matters. Range is typically tens of meters. Power and cost are higher than BLE.

## Failsafes

- Loss of radio or telemetry: flight controller failsafe, configured for land, hold, or return.
- Loss of companion or planning: hold or land. Do not continue with stale plans.
- Low battery: return or land at a clear point with margin.
- Geofence or perimeter: brake or land at the boundary. The 1.5 m phone keep-out is a separate planner constraint.
- No path: hold or land and alert.
- Localization loss: hover or land according to the flight controller and environment. Do not fly on a bad estimate.
- Emergency stop: a hardware or app-level stop that cuts motor authority or triggers a landing, depending on the airframe.

## Test and safety

Start with props off, then a restrained frame, then a netted area. Log current, voltage, temperature, link, and failsafe events. Inject link loss, battery failure, localization loss, and no-path conditions. Use a spotter and a written recovery plan. Complete the legal and security review before any flight with people nearby.