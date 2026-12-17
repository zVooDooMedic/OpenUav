# Architecture

OpenUav is split into a transport layer, a perception boundary, a planner, a controller, and a simulation harness. The same autonomy code is intended to run on a companion computer and send setpoints to a flight controller. The simulator replaces the aircraft, sensors, and radio with deterministic models so the logic can be tested before hardware.

## Layers

### World and geometry

`geom` defines 2D and 3D points, vectors, and angles. `world` defines the room, static obstacles, the person, the phone, the landing pad, and the hold point. It also contains ray/AABB and ray/cylinder tests and a coarse first-person renderer. The world is the source of truth for the simulation and the input to the planner.

The person is a moving point on a closed polyline. `Person::update` advances by speed times dt and loops. It measures from the current position to the next waypoint, so the person moves correctly.

### Planner

`planner` builds a 2.5D grid at 0.25 m resolution. It marks cells blocked when they are within drone radius plus safety of any obstacle, the person, or the phone keep-out circle. A* uses eight-way movement with a sqrt(2) diagonal cost and disallows corner cutting through blocked orthogonal neighbors. A binary heap supplies the open list. Smoothing shortcuts the path when the inflated grid is clear along the segment.

The planner is deliberately conservative. The default is 0.30 m drone radius and 0.65 m safety, giving a 0.95 m inflation. The phone keep-out is 1.5 m plus the fix uncertainty in the final approach, or 2.0 m in the BLE-only phase. The simulation reports the minimum body-to-obstacle clearance, which is 0.66 m in the default run, matching the safety margin.

The planner is 2D. Altitude is held by the vehicle. A real 3D planner would use altitude layers or a volumetric grid to fly over low obstacles or under ceilings. The current design prefers going around, which is simpler to reason about and safer for a small indoor drone.

### Vehicle

`vehicle` is a kinematic reference model. It steers toward a target with a speed cap, acceleration cap, climb rate, and yaw rate. It is not a flight controller. Real flights send velocity or attitude setpoints over MAVLink to PX4 or ArduPilot, which stabilize the vehicle. The companion computer should not try to stabilize the airframe.

### Perception

`perceive` builds detections and a coarse camera view from the world. It is a boundary, not the final perception stack. A real build replaces the raycast with a depth camera and replaces the scripted detections with a detector such as a YOLO-class model. Keep the same `Detection` and `CameraView` types so the planner and state machine do not depend on the sensor.

The camera render is a 32 by 14 character grid. Each cell casts a ray and maps the first hit to a distance band. It is useful for a human-readable trace and for testing the rendering path, not for flight decisions.

### Beacon and fixes

`beacon` models BLE RSSI with a log-distance path-loss model. RSSI gives a range, not a bearing, so the fix needs a bearing from an AoA array, a phone-app anchor, or another source. The code includes a BLE fix and an AprilTag dock fix. The planner inflates the keep-out by the fix uncertainty. The BLE-only phase uses a 2.0 m keep-out. The dock fix uses 1.5 m plus 0.12 m uncertainty.

A real system should prefer UWB or BLE channel sounding when the hardware supports it. Those methods reach 10-50 cm in favorable conditions, compared with 1-3 m for BLE RSSI. The final 1.5 m decision should require a high-quality fix. If the fix is low quality, the drone should hold, return to a safe point, or ask for an anchor, not continue the final approach.

### Simulation

`sim` owns the state machine and the fixed-step loop. It updates the person, updates the phone fix from the drone position, chooses the goal, plans, previews, follows the path, checks the landing condition, and records frames every 0.2 s. It replans every 0.5 s or when the goal changes. A preview hold of 1.8 s applies to the initial and goal-changing plans; replans use a shorter hold.

The phases are preflight, recall, follow, hold, return, landed, and failed. Recall uses BLE to a tag approach, then the dock fix to the pad. Follow holds a 3 m standoff off the person's velocity. Hold triggers when the person leaves the room. Return triggers near the end of the run or after a long absence. Landed is terminal for the final approach. Failed means no path existed even to the fallback hold point.

The simulation records the drone pose, yaw, planned path, flown path, camera view, phone fix, person position, clearance, and phase. The report writes a self-contained HTML file and a CSV.

## Real-world mapping

| Simulation | Real system |
| --- | --- |
| `world` obstacles | depth map, lidar, or fused obstacle costmap |
| `perceive` raycast and detections | depth camera, object detector, IMU, odometry |
| `vehicle` kinematic model | flight controller with MAVLink offboard setpoints |
| `beacon` BLE and AprilTag | phone BLE radio, dock camera, UWB anchors |
| `sim` state machine | same state machine on the companion computer |
| `report` HTML trace | ground station or phone app |

The real integration needs a position estimate that the flight controller trusts. Indoor GPS is unavailable. Use visual-inertial odometry, optical flow, a downward camera, lidar, or a blend, and validate it before sending offboard position setpoints. A flight controller may reject offboard commands without a valid local position estimate. Test the estimate and the failsafes separately from the planner.

## Failure modes

- No path to the tag approach. Fall back to a safe hold point and alert the user. The simulation does this, but the real system should require a human or a clear autonomous abort.
- Tag never locks. Do not use the BLE fix for the final 1.5 m decision. Hold or return.
- Planner starts inside an inflated obstacle. This is a real failure mode if the drone drifts into a safety margin. Replan from the nearest clear point or stop. The simulation exposed this when the tag approach was too close to a table; the final search rejects candidates with low clearance and checks that the candidate can reach the pad.
- Person enters the keep-out or the follow point is blocked. Replan around the person. If no path exists, hold.
- Loss of radio or low battery. The flight controller or a companion supervisor should trigger a failsafe: hover, land at a clear point, or return. Do not continue the mission.
- Clock or time-step drift. Use a fixed step for the sim and a monotonic clock or telemetry time for the real system.

## Testing

`tests/core.rs` covers person motion, planner routes to the tag approach and pad, camera content, and the full simulation cycle. The full test runs the 150 s scenario and checks that it lands, keeps the phone keep-out, maintains the safety margin, visits hold and return, finishes landed, and writes a trace with frame data and a summary.

The trace viewer is verified in a browser: the map renders the planned and flown paths, the phone keep-out, the pad, obstacles, and the drone; the camera panel renders the coarse first-person scene; the summary reports 750 frames, 2.87 m minimum phone distance, 0.66 m minimum clearance, zero violations, and landed yes. The seek control moves to a hold frame at 90.2 s.