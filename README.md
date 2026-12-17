# OpenUav

Open-source autonomy for a camera-equipped drone. It follows a person, keeps a radio-defined perimeter, avoids obstacles, and returns to a landing pad near a phone. This is a simulation-first Rust implementation of the autonomy stack. It is not a certified flight controller and it does not fly a real aircraft yet.

The inspiration is the personal drone in Tom Clancy's The Division: a small aerial camera that stays near you, watches the room, and alerts you to threats. OpenUav treats that as a detection and awareness role, not a weapon.

## Run the simulation

    cd ~/OpenUav
    cargo run -- --seconds 150

This writes `sim/out/flight.html` and `sim/out/flight.csv`. Open the HTML in a browser. The page has a top-down map, a camera view, playback, a seek slider, and a run summary.

The default 150 second run produces 750 frames:

- recall and land on the pad;
- takeoff and follow the person;
- hold at the corner when the person leaves the room;
- follow again when the person returns;
- return and land.

The final landing is 0.00 m from the pad. The minimum distance to the phone is 2.87 m against a 1.5 m keep-out. The minimum obstacle clearance is 0.66 m against a 0.65 m safety margin. Keep-out violations: 0. The run does not fail.

    cargo test

Four tests pass: person motion, planner routes, camera content, and the full simulation cycle with trace generation.

## The key engineering correction

A phone's Bluetooth signal gives distance, not a position. BLE RSSI is typically accurate to 1-3 m indoors, and worse through walls, furniture, or a body. A 1.5 m no-go cannot be guaranteed from RSSI alone. OpenUav therefore uses two fix sources:

1. BLE for pairing, identity, and coarse approach.
2. An AprilTag on the phone dock, or UWB or BLE channel sounding, for the final fix. The planner uses the high-quality fix for the final 1.5 m decision and keeps the final approach behind a fix-quality check.

The simulation shows the problem and the fix. The BLE estimate starts at 1.409 m from the true phone position with 0.937 m uncertainty. The AprilTag locks at 6 m, the fix becomes precise, and the drone lands on the pad 3.5 m from the phone. The phone keep-out is enforced against the best available fix. The BLE-only phase stays away from the phone until the tag locks.

## Architecture

- `geom`: 2D and 3D vectors, angles, and bearings.
- `world`: room, obstacles, person, phone and pad, ray casting, and the coarse camera render.
- `planner`: 0.25 m grid, obstacle inflation, phone keep-out, A* with eight-way movement, and line-of-sight smoothing.
- `vehicle`: kinematic reference model. Real flights send MAVLink offboard setpoints to a flight controller.
- `perception`: detection and camera boundary. Replace the raycast and scripted detections with a depth camera and an object detector.
- `beacon`: RSSI model, BLE fix, AprilTag dock fix, and keep-out inflation.
- `sim`: state machine, replanning, preview hold, and frames.
- `report`: self-contained HTML trace and CSV telemetry.

The state machine is preflight, recall, follow, hold, return, landed, and failed. Preflight plans the recall path and holds for the preview. Recall flies to the tag approach, locks the AprilTag, then plans the final approach to the pad. After landing it waits four seconds, takes off, and follows the person at a 3 m standoff. If the person leaves the room, the drone holds at the corner. If the person returns, it reacquires and follows. Near the end of the run it returns to the pad and lands. It replans every 0.5 s or when the goal changes, and holds the planned path for a short preview before moving.

## Real drone path

The autonomy is drone-agnostic. Put it on a companion computer such as a Jetson Orin Nano, an RK3588 SBC, or similar, and send MAVLink offboard setpoints to a PX4 or ArduPilot flight controller. The flight controller stabilizes the vehicle. For indoor GPS-denied flight, feed it a position estimate from visual-inertial odometry, optical flow, a downward camera, lidar, or depth. The phone app connects over BLE, starts and stops the mission, sets the perimeter and landing pad, and shows the trace. An AprilTag dock or UWB anchors provide the final fix. A depth camera and object detector feed the occupancy grid.

The sequence is SITL first, then hardware-in-the-loop, then a confined test, then a legal and security review. See `docs/HARDWARE.md` for platform options, sensor and radio choices, power, failsafes, and the integration sequence.

## Safety and legal

See `docs/LEGAL_OPSEC.md`. The short version: check drone registration, remote ID, flight rules, airspace, insurance, and privacy or surveillance law for your jurisdiction before flight. Treat the phone app and radio links as untrusted. Encrypt video and telemetry, sign updates, minimize data, set retention limits, and use failsafes that land or hover instead of continuing. RF emissions are detectable; concealment and resilience trade off. Detection of another surveillance system is an indicator, not proof. This project alerts and records, it does not attack.

## Research

See `docs/RESEARCH.md` for the projects, papers, and positioning numbers reviewed, plus what to adopt and what not to copy. The short list: ROS 2 with PX4 or ArduPilot and Nav2-style costmaps, occupancy grids with A* or D* Lite, MPC or MPPI for smooth tracking, vision-based landing with AprilTag or ArUco, and vision-language models for high-level goals. Keep the safety-critical avoidance and landing logic classical, with learned components as guidance rather than the final authority.

## Project layout

    OpenUav/
      README.md
      AGENTS.md
      Cargo.toml
      src/geom.rs
      src/world.rs
      src/planner.rs
      src/vehicle.rs
      src/perception.rs
      src/beacon.rs
      src/sim.rs
      src/report.rs
      src/lib.rs
      src/main.rs
      tests/core.rs
      sim/out/flight.html
      docs/ARCHITECTURE.md
      docs/HARDWARE.md
      docs/LEGAL_OPSEC.md
      docs/RESEARCH.md

## Roadmap

- SITL with PX4 or ArduPilot and a depth camera.
- Real MAVLink offboard control and a visual-inertial or lidar position estimator.
- On-device person and device detector, and a depth grid from the camera.
- BLE GATT service and an AprilTag dock on real hardware.
- UWB or BLE channel sounding for a camera-free final fix.
- Room mapping and re-plant behavior.
- Phone app with perimeter, map, video, and telemetry.
- Multi-drone support and detection of other devices.

## Limitations

The simulation is kinematic. It has no dynamics, wind, slip, sensor noise model, or flight controller. The person is scripted. The camera is a raycast, not a neural network. The BLE and AprilTag fixes are simulated. There is no real-time guarantee on a specific computer, no certified software, and no legal approval. The trace is a test artifact with synthetic coordinates. If the scenario ever becomes real, redact it before publishing.

Next move: put PX4 or ArduPilot in SITL, then a depth camera in front of the perception boundary, and run the same state machine against real sensor timestamps before moving to a confined flight test.

## Publishing and updates

The intended cadence is a weekly sync when there is progress. Every push and pull request still requires your explicit approval. This is not a scheduled job, and nothing will publish or open a pull request automatically.

## Addendum for agents

For coding agents, start with [AGENTS.md](AGENTS.md). It is the operational index: repository map, build and test commands, current simulation results, architecture, constraints, and the publication policy. The explanation above is the human-readable front page; AGENTS.md is the agent-facing index.