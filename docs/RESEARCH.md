# Research notes

The goal was to find open projects and papers worth borrowing from, and to avoid copying proprietary or incompatible code. This is a reading list, not a claim that every project is production-ready.

## Autonomous navigation stacks

- ROS 2 with PX4 or ArduPilot and Gazebo, plus Nav2-style costmaps, appears in several projects. They implement waypoint flight, 2.5D occupancy maps, dynamic obstacle avoidance, and A* or D* Lite planning. Examples: `obstacle-avoidance-drone-px4`, `Drone-Autonomy-ROS2`, `px4-ros2-drone-nav` (persistent D* Lite and CUDA MPPI), `Altair-Silent` (LiDAR SLAM, Nav2, window traversal), `Autonomous-UAV-Navigation-System` (2.5D grid, A*, depth and lidar fusion), and `sotapilot`/`Langostino` (depth-camera policy, ROS 2, Raspberry Pi, INAV).
- Adopt: the separation of perception, mapping, planning, and offboard control; occupancy-grid inflation; replanning; and simulation-first validation.
- Caution: many are research or competition code. Check licenses, sim-to-real claims, and whether the planner assumes motion capture or an external position.

Sources: `https://github.com/MokshagnaAnurag/obstacle-avoidance-drone-px4`, `https://github.com/jalanths/Drone-Autonomy-ROS2`, `https://github.com/formiat/px4-ros2-drone-nav`, `https://github.com/VKWHM/Altair-Silent`, `https://github.com/swarm-subnet/sotapilot`.

## Perception and landing

YOLOv8-class detectors plus depth or lidar support semantic and obstacle perception. SLAM and visual-inertial odometry support GPS-denied state. ArUco and AprilTag markers give a pose for the final descent; precision-landing papers report controlled landings from about 0.8 m and from height in controlled settings. Use a dock tag and a high-quality fix. Do not rely on a single blurry detection.

Sources: `https://pmc.ncbi.nlm.nih.gov/articles/PMC9962314/` for smartphone video guidance, and the ArUco/GPS precision-landing paper at `https://iopscience.iop.org/article/10.1088/1742-6596/2406/1/012004`.

## Learned and language-guided navigation

VLFly, GRaD-Nav++, FlightGPT, FM-Planner, SINGER, and SkyVLN use LLMs or VLMs for language goals, open-vocabulary grounding, or foundation-model-guided planning. Some are end-to-end or heavily learned.

Adopt: language for high-level goals and semantic ranking, with classical planners and controllers for the safety-critical trajectory and landing. Caution: an end-to-end policy that maps pixels to velocity is hard to certify and may fail outside training. Keep a classical fallback and a safety monitor.

Sources: `https://arxiv.org/abs/2506.10756` (VLFly), `https://arxiv.org/html/2506.14009v2` (GRaD-Nav++), the ACL Anthology FlightGPT paper, `https://arxiv.org/html/2505.20783v1` (FM-Planner), `https://arxiv.org/html/2509.18610` (SINGER), and `https://arxiv.org/pdf/2507.06564` (SkyVLN).

## Ranging and positioning

- BLE RSSI: 1-3 m typical indoors, worse in multipath and NLOS. Good for zone and coarse approach.
- BLE channel sounding under BLE 6: 10-50 cm in line of sight, with 0.5-1 m in some NLOS conditions, depending on silicon and geometry.
- UWB: 5-30 cm with good anchor geometry; NLOS degrades.
- Wi-Fi RTT: 1-2 m. Wi-Fi RSSI and CSI vary.

A single BLE beacon is a distance, not a position. You need a bearing, multiple anchors, or a visual or UWB fix. Gate the final 1.5 m decision on the highest-quality fix available.

Sources: the BLE positioning review at `https://pmc.ncbi.nlm.nih.gov/articles/PMC13765580/`, the XtremeLoc BLE/UWB paper at `https://ceur-ws.org/Vol-2626/paper3.pdf`, the CSEM evaluation at `https://yoda.csem.ch/server/api/core/bitstreams/2b8258b5-4be7-4cd6-9ab4-f27bbb1f4143/content`, and the Minew UWB versus BLE comparison at `https://en.minewsemi.com/blog/uwb-vs-ble-vs-wifi-for-indoor-positioning-accuracy-cost-rtls-comparison`.

## What to steal and what not to copy

Steal the layered architecture, occupancy inflation, A* and D* Lite ideas, MPPI or MPC tracking, fiducial landing, simulation-first testing, and the use of language models for goals rather than the final safety authority.

Do not copy proprietary meshes, rigs, animations, audio, or maps. Do not copy code with licenses incompatible with your project, such as AGPL or non-commercial licenses, without a legal review. Do not ship an end-to-end learned landing without a classical fallback. Check every dependency and asset before shipping.

## License hygiene

This project is MIT. If you add code or assets, keep the license compatible. Copyleft and non-commercial licenses can change your distribution obligations. Research code is not automatically reusable. Read the license before you copy a file, a model, or a dataset.