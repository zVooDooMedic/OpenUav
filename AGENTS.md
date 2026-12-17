# OpenUav Agent README

This file is for coding agents. The human-readable explanation is at the top of `README.md`. Read this file, then `README.md`, `docs/ARCHITECTURE.md`, and `tests/core.rs` before changing code.

## What this is

OpenUav is a simulation-first Rust autonomy stack for a camera-equipped drone. It demonstrates recall to a landing pad near a phone, BLE coarse approach plus an AprilTag dock final fix, obstacle avoidance, follow/hold/return behavior, and a browser trace viewer. It is not a certified flight controller and it does not fly a real aircraft. Current status: simulation only.

## Current verified state

- Rust 1.99.1 and Cargo 1.99.1. No external dependencies.
- Default run: `cargo run` is 150 seconds and 750 frames. Result: landed true, land distance 0.00 m, minimum phone distance 2.87 m against a 1.5 m keep-out, minimum obstacle clearance 0.66 m against a 0.65 m safety margin, zero keep-out violations, failed false.
- `cargo test --release`: 4 passed. The tests cover person motion, planner routes, camera content, and the full simulation cycle with HTML trace generation.
- `sim/out/flight.html` is generated and committed. `sim/out/flight.csv` is generated but gitignored. Do not edit the HTML by hand. Regenerate it with `cargo run`.
- The HTML viewer has a top-down map, planned and flown paths, phone keep-out, landing pad, obstacles, drone, camera view, playback, seek, and a run summary. It was verified in a browser. At 90.2 seconds the phase was hold; the summary read 750 frames, 2.87 m, 0.66 m, zero violations, and landed yes.
- The default CLI is 150 seconds. A shorter run may not complete the full recall, follow, hold, return, and landing sequence. Use the default or at least 150 seconds for a full-loop check.

## Repository map

- `Cargo.toml`, `Cargo.lock`: package metadata, MIT license, no dependencies.
- `src/main.rs`: CLI. Defaults to 150 seconds. Supports `--seconds`, `--out`, and `--no-preview`. Writes `flight.html` and `flight.csv` under the output directory.
- `src/geom.rs`: 2D/3D vectors, angles, bearings, and wrapping.
- `src/world.rs`: 12 m by 9 m room, walls with a door gap at Y 4.5..6.0, table, pillar, device, phone at (2, 2, 0), landing pad at (2, 5.5, 0), hold point at (3, 7, 1.5), person path, ray tests, and the coarse camera raycast.
- `src/planner.rs`: 0.25 m grid, obstacle inflation, phone keep-out, A* with eight-way movement, binary heap, and line-of-sight smoothing. Defaults: 0.30 m drone radius, 0.65 m safety, 2.0 m BLE keep-out, 1.62 m dock keep-out.
- `src/vehicle.rs`: kinematic reference model. It is not a flight controller.
- `src/perception.rs`: detection and camera boundary. The simulation uses scripted detections and a raycast. A real build replaces this with a depth camera and object detector.
- `src/beacon.rs`: RSSI model, BLE fix with a bearing, AprilTag dock fix, and keep-out inflation.
- `src/sim.rs`: state machine, fixed-step loop, replanning, preview hold, tag-approach search, hold/return logic, and frames every 0.2 s. The default state machine is preflight, recall, follow, hold, return, landed, and failed.
- `src/report.rs`: self-contained HTML trace and CSV writer. The HTML hardcodes the current world layout for drawing; keep it in sync with `World::new`.
- `src/lib.rs`, `tests/core.rs`: library root and integration tests.
- `docs/ARCHITECTURE.md`, `docs/HARDWARE.md`, `docs/LEGAL_OPSEC.md`, `docs/RESEARCH.md`.
- `README.md`: human-readable front page.

## Build, test, and verify

    cargo build --release
    cargo test --release
    cargo run
    # open sim/out/flight.html

A quick smoke run can use a short duration, but it may not complete the full loop:

    cargo run -- --seconds 30 --out /tmp/openuav-short

The full test takes about 1.1 seconds in release and about 7.8 seconds in debug. The default simulation run is the 150 second, 750 frame sequence.

Browser check:

1. Serve the output directory: `cd sim/out && python3 -m http.server 8765 --bind 127.0.0.1`.
2. Open `http://127.0.0.1:8765/flight.html`.
3. Use the seek slider to about 90 seconds. The phase should be hold and the summary should show the expected metrics.
4. Check the map, the camera panel, the planned and flown paths, and the summary.

`cargo fmt --check` passes. The quality gates are the release build, the release tests, and the full simulation summary. If you change behavior, run all three.

## Architecture and key decisions

- The planner is 2D with altitude held by the vehicle. It is a 2.5D planner. A real 3D planner is needed to fly over low obstacles or under ceilings.
- The planner inflates obstacles by drone radius plus safety. The default inflation is 0.95 m. The BLE-only phase uses a 2.0 m phone keep-out. The dock fix uses 1.5 m plus 0.12 m uncertainty.
- BLE RSSI is a distance, not a position. It is typically 1-3 m indoors. The sim uses BLE for pairing and coarse approach, then an AprilTag dock fix for the final 1.5 m decision. A real build should use UWB, BLE channel sounding, or the dock, and should gate the final approach on fix quality.
- The state machine: preflight plans the recall path and previews; recall flies to a tag approach, locks the AprilTag, plans the final pad approach, and lands; after a four second takeoff delay it follows the person at a 3 m standoff; if the person leaves the room it holds at the corner; if the person returns it reacquires; near the end of the run it returns and lands. The end trigger is 40 seconds before the run end, and the takeoff delay is suppressed after that point so the final landing stays landed.
- The tag approach search rejects candidates with low clearance and checks that the candidate can reach the pad. This prevents a dead-end approach near a table.
- Replanning runs every 0.5 seconds or when the goal changes. The initial and goal-changing plans get a preview hold. The follower uses a 0.7 m lookahead.
- The simulation is deterministic: the person follows a fixed polyline, the RSSI model is deterministic, and the trace has 750 frames at 0.2 s intervals.
- The HTML camera is a 32 by 14 character raycast. It is a human-readable view, not a neural detector or an FPV feed.

## Modification guide

- Room, obstacles, person, phone, pad, or hold point: edit `src/world.rs`. If the layout changes, update the hardcoded obstacle, phone, and pad constants in `src/report.rs` so the HTML map matches, then regenerate the trace and run the tests.
- Planner behavior: edit `src/planner.rs`. Keep the route and clearance tests passing. Check that a path does not cut a corner inside the inflation.
- Simulation behavior: edit `src/sim.rs`. Run the default 150 second sequence. Check that the phases include recall, follow, hold, and return, that the last frame is landed, that minimum phone distance is at least 1.5 m, minimum clearance is at least 0.60 m, and violations are zero.
- Real hardware: keep the perception and vehicle boundaries. The current vehicle is kinematic. Add adapters, SITL tests, and a real position estimate before claiming flight. Do not change the simulation to pretend it is a real aircraft.
- Generated files: do not edit `sim/out/flight.html` or `sim/out/flight.csv` by hand. Regenerate them. The CSV is gitignored; the HTML is committed.
- Do not commit `target/` or the CSV. `.gitignore` covers them.

## Publication policy (binding)

- This repository is published manually. The intended cadence is a weekly sync when there is progress, but every push and pull request requires explicit user approval. There is no scheduled job, no cron entry, and no GitHub Action that pushes or opens pull requests.
- Do not push, force-push, open a pull request, change the remote, or publish a release without explicit approval in the current request. Before any push or PR, state the exact commits, branch, and destination, and wait for approval.
- The local repository is `~/OpenUav`. The default branch is `main`. The GitHub account is `zVooDooMedic` (VooDoo). Commits are authored as `HermesVesper <HermesVesper@localhost>`; do not set `user.name` or `user.email` in the repository.
- No secrets, tokens, credentials, or private host details belong in the repository. The GitHub token is in the keyring, not the project. Do not add real location data or personal data. The current trace is synthetic.
- If a change alters the published simulation results, update `README.md`, this file, and the tests, and report the new metrics before any push.
- The previous kanban cards are separate work items. Do not confuse their status with this publication.

## Known issues and limitations

- Simulation only: kinematic vehicle, no dynamics, wind, slip, sensor noise model, or flight controller.
- Scripted person; no real sensing, detection, or tracking.
- Raycast camera, not a neural detector or FPV feed.
- Simulated BLE and AprilTag fixes; no real radio, UWB, or MAVLink integration.
- 2D planner with altitude hold; no full 3D layers.
- No real-time guarantee on a specific computer, no certified software, and no legal approval.
- The HTML map hardcodes the world layout. Keep it synchronized with `src/world.rs`.
- The committed trace contains synthetic coordinates and phone positions. Treat it as sensitive if the scenario is ever made real.

## Sources

- `README.md` for the human explanation.
- `docs/ARCHITECTURE.md` for modules, state machine, and failure modes.
- `docs/HARDWARE.md` for real hardware and integration.
- `docs/LEGAL_OPSEC.md` for legal, privacy, and operational security.
- `docs/RESEARCH.md` for comparable projects, papers, ranging numbers, and license cautions.

## First steps for an agent

1. Read this file, `README.md`, `docs/ARCHITECTURE.md`, and `tests/core.rs`.
2. Run `cargo build --release` and `cargo test --release`.
3. Run `cargo run` and check the summary: 750 frames, landed true, 0.00 m land distance, 2.87 m minimum phone distance, 0.66 m minimum clearance, zero violations, failed false.
4. Open `sim/out/flight.html` and verify the map, camera, paths, and summary. Seek to about 90 seconds and check the hold phase.
5. Make a small, scoped change. Run the release build, release tests, and default simulation. Update this file and the human docs if behavior or metrics change.
6. Do not push, open a pull request, or publish without explicit user approval.