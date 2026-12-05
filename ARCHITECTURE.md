# Earth Rover architecture

How the Earth Rover is built and how its software fits together: the vehicle and its sensors, the onboard
software, the link to DeepGIS, the SLAM design, the digital twin, and the containerized compute stack that runs
against both. The [README](README.md) covers bring-up and day-to-day commands; this document covers the design
and the current state. Last updated 2 December 2026.

## 1. Vehicle

A 26" Schwinn adult tricycle with a 1 kW front hub motor, a slip-clutch steering actuator, rear solar panels and a
sprung payload mast (see the README's System Description and Mobility sections). The Pixhawk drives traction (a
separate 300 W controller, for safety) and steering, so the same vehicle can be ridden, driven from a ground
station, or run autonomously. Data collection runs in all three modes; most recorded drives so far were ridden.

## 2. Sensors

| Sensor | Interface | ROS 2 topic | Rate | Notes |
|---|---|---|---|---|
| Grasshopper3 GS3-U3-32S4C, **left = wide** | USB 3 (Spinnaker) | `/stereo/left/image_raw` | 15 Hz | Edmund Optics #33-301 6 mm f/1.85, ~61° horizontal, about -11% barrel distortion; corners vignetted |
| Grasshopper3 GS3-U3-32S4C, **right = narrow** | USB 3 (Spinnaker) | `/stereo/right/image_raw` | 15 Hz | ~1.8x the left camera's focal length (~36° horizontal, estimated from image scale; not yet calibrated) |
| Pixhawk (Cube, PX4 1.17) IMU | MAVROS over FTDI serial | `/mavros/imu/data_raw` | 85-100 Hz | Raw (gravity included); stamped on the rover's clock |
| Here+ GNSS | Pixhawk | `/mavros/global_position/raw/fix` | 5 Hz | PX4 EKF2 fuses it with the IMU; `/mavros/local_position/odom` is the fused estimate |
| Velodyne VLP-16 | Ethernet, UDP 2368 | `/velodyne_points` | 10 Hz | Waits for packets; shares the wired port, so it is absent when that port carries a network cable |
| Laser ranger | USB serial | `/laser_distance` | | Boresighted with the spectrometer |
| Ocean Optics Flame spectrometer | USB | spectrum + plot image | | Field readings for DeepGIS |
| RTL-SDR | USB | `/adsb/...` | | ADS-B receiver-position estimation (`radio_vio`) |
| Optional | | | | Prophesee event camera, RealSense, Coral TPU, MicaSense Altum |

Camera geometry:
- Both images are 2048 x 1536 global shutter, raw Bayer (`bayer_gbrg8`).
- The two cameras are triggered together: left and right stamps differ by at most 0.4 ms.
- **Baseline about 0.28 m** (11 in, measured by hand).
- Lens height 1.575 m (62 in) above flat ground, level, facing forward.
- The Velodyne sits on the camera bar, centred on the baseline, optical centre about 1.65 m up.

The lenses are deliberately different: the wide camera is for tracking and context, the narrow one for detail
at range (section 6).

Earlier text in this repo had the lenses the other way round (narrow left, wide right). Recordings from May 2026
show the wide lens on the left already. The ORB-SLAM3 settings named `Grasshopper3_Right` / `gh.yaml` hold the
**wide** lens calibration (fx 1722.7 px at 2048 wide, k1 -0.283), so they belong to the left camera.

## 3. Compute

| Today | Planned |
|---|---|
| Intel i7-11800H, 32 GB, no GPU, Ubuntu 24.04, ROS 2 Jazzy | Add a **Jetson AGX Orin** alongside it: the Orin takes cameras, SLAM and GPU work, the i7 keeps the existing services |

Until the Orin is fitted, a GPU workstation runs the same compute stack in a container (section 8).

## 4. Onboard software

- **ROS 2 Jazzy, Fast DDS** with a tuned profile (`/etc/ros2/fastdds-tuned.xml`, discovery range SUBNET). ROS
  command-line tools only see the rover's topics with that profile set.
- **Supervision:** `systemd --user` units generated from
  [`scripts/startup/mission.yaml`](scripts/startup/mission.yaml), in tiers:
  1. Vehicle link: MAVROS and the DeepGIS telemetry, pose and keyframe publishers.
  2. Sensor drivers: they wait for their hardware and restart forever.
  3. Web bridge: rosbridge and web video.
  4. Application: the Vehicle Control Station and a VNC desktop.
  5. On demand: recording, rqt and the kiosk.
- **Recording:** `record_bag.launch.py`, rosbag2 MCAP to `~/earth-rover-bags`. It refuses to start with less than
  20 GB free.

## 5. Link to DeepGIS

The rover reaches the DeepGIS server over an outbound-only WireGuard overlay, so it needs no inbound ports
wherever it is parked. It sends four streams:

| Stream | Content |
|---|---|
| Telemetry | MAVROS odometry and GPS, spooled when the link is weak |
| Pose | The live position on the DeepGIS globe |
| Keyframes | A left-camera frame every 10 m, 30° turn or 30 s |
| Field readings | Spectrometer readings with the laser range and the Pixhawk EKF pose (`fcu_pose`: attitude, covariances, estimator flags) |

On the server, the field readings are aimed at the ground through the EKF attitude and become evidence on
entities in the world model.

## 6. SLAM design

The goal is a semantic SLAM system that uses the unmatched lens pair, can run with or without the lidar, and
writes its objects into the DeepGIS world model.

### Layers

- **Front end (15 Hz).** ORB-SLAM3 mono-inertial on the **wide** camera plus the IMU, for pose and keyframes.
  This layer can be swapped out; the later stages may feed feature tracks straight into the back end.
- **Back end (keyframe rate, about 1-2 Hz).** A factor graph in GTSAM, solved incrementally with iSAM2. A
  fixed-lag smoother keeps the local estimate current, and a global pose graph holds the whole drive.
  - Variables: keyframe poses, velocities, IMU biases, and object landmarks.
- **Semantic layer.** It runs on keyframes:
  - The narrow camera classifies objects at range.
  - The wide camera labels the context.
  - Each object keeps a probability for each category, updated per observation the way DeepGIS tracks beliefs.

### Factors

Each factor is added only when its sensor or data is present:

| Factor | Source | Gives |
|---|---|---|
| IMU preintegration | Pixhawk IMU | Motion between keyframes, gravity direction |
| Visual odometry between keyframes | Front end, wide camera | Relative pose (scale-free alone) |
| Unmatched-lens projection | Overlap of the wide and narrow views | **Metric depth, which fixes monocular scale** |
| Ground-vehicle motion constraint | Rover kinematics | Less drift; scale on flat ground |
| GPS | Raw fix, with outlier rejection | Global anchor |
| Lidar scan matching | FAST-LIO2 / KISS-ICP, only when the lidar is mounted | Strong relative pose and geometry |
| Object observation | Narrow-camera detections plus depth | Landmarks tied to poses |
| Aerial prior | A DeepGIS entity's position and uncertainty | Global position without GPS; object-level loop closures |
| Visual loop closure | Place recognition | Corrects drift on revisits |

GTSAM's built-in stereo factor assumes two identical rectified cameras. With unmatched lenses, each camera gets
its own projection factor with its own calibration instead.

### What is new here

Each piece has related work. The combination is the contribution:
- The narrow camera works as a **semantic fovea**: it has about 1.8x the angular resolution, so it classifies
  objects at about 1.8x the range.
- The two views overlap over the narrow field of view, and the **28 cm baseline gives metric depth there**. That
  removes the scale problem of monocular-inertial SLAM on a ground vehicle without needing GPS or lidar. Outside
  the overlap, a monocular depth network fills in, with its scale anchored to the overlap.
- The **lidar is optional, and a teacher when present.** Its points are factors when it is mounted, and drives
  with lidar train the stereo and monocular depth networks (and their uncertainty) used on drives without it.
- **The map is anchored to an aerial world model.** Rover objects are matched to DeepGIS entities from aerial
  captures. The match gives global constraints, and the rover's view updates the entity's beliefs. DeepGIS's
  next-view sampler, which scores captures by the information they add, can choose headings that put uncertain
  entities in the narrow camera.

Matching detections to DeepGIS entities starts as an outlier-tolerant step that keeps a match when it agrees and
drops it when it doesn't. Multi-hypothesis or hybrid discrete matching is a research step for later.

### Stages

1. Mono-inertial on the wide camera, plus GPS.
2. Add depth from the overlap and the narrow-camera semantics.
3. Add lidar factors and the lidar-teacher training.
4. Register against DeepGIS entities and steer by information gain.

The design is the same on the rover and on its twin (section 7).

### Live lidar mapper (December 2026)

On the twin and the real rover with a VLP-16, [`compute/mapping/rover_mapper.py`](compute/mapping/rover_mapper.py)
runs today: KISS-ICP + GTSAM iSAM2 SE(2) with GPS and map-prior alignment, an occupancy grid, and a new-object
layer. Object shape ([`compute/mapping/objects3d.py`](compute/mapping/objects3d.py)) takes the points over each
footprint with height above every scan's own ground, fits a trunk circle under a tall crown, and promotes an
object from tentative to confirmed once its centre, size and top hold still (Prashar 2026). Categories are
tree / car / container / barrier / unknown. On the valhalla twin vs planted truth: precision 8/8, class right
8/8, recall 8/10 within 25 m of the path (a barrier row scores as one object). Trunk radius on planted trees
is within 3 cm of truth. The camera / unmatched-lens stages above are unchanged and still ahead.

Publishing is split so a keyframe backlog does not silence the map the explorer brakes on: a worker
integrates keyframes and snapshots the grids; a `map_rate_hz` (default 2 Hz) loop publishes occupancy,
elevation and the local costmap from that copy (stamp = newest levelled scan once every queued keyframe
is in, else the last integrated keyframe); buildings, objects, frontiers and markers run on a slower
`scene_s` / `scene_max_s` loop. OccupancyGrid `data` is packed as `array('b')` (see
[`scene_outputs.py`](compute/mapping/scene_outputs.py)).

### Frontier explorer and car RRT* (December 2026)

[`compute/mapping/explorer.py`](compute/mapping/explorer.py) picks a frontier of the mapper's grid and plans to
it with a car-like RRT* ([`compute/mapping/rrt_star.py`](compute/mapping/rrt_star.py)): arc-then-straight edges
at the rover's turning radius, each checked for clearance and tip-over margin on the elevation map (GPU table
when CuPy is present).
- Edges are checked in batches: one numpy pass over all candidate parents of a sample, and over a whole level
  of a rewired subtree. Parents are the k nearest (k = 2e log n, at most 30), tried in chunks of 8 in cost
  order, so most samples stop after the first chunk. A rewire must save at least 5 cm.
- 70% of samples fall in ellipses around rover and targets (1.5 x the straight-line distance), the rest
  over all free cells.
- A plan stops once a node is within 6 m of a target and either `rrt_polish_s` (default 1.5) has passed since
  that first reach, or `rrt_time_s` (ceiling), or `rrt_patience` samples go by without a new target or a 2%
  drop in the reached targets' total cost; `rrt_time_cap_s` (default 2 x `rrt_time_s`) stops it regardless.
  The log line says which (`polish`, `converged`, `time limit`, `time cap`).
- `rrt_trees` (default 4) independent trees, randomly seeded, each grow in a forked process: the maps and
  the GPU margin table reach the workers copy-on-write and only the grown trees come back
  (`RRTStarCar.export` / `adopt`). The tree reaching the most targets, then the cheapest, wins. Threads
  did not work: the grow loop holds the GIL, and four threaded trees grew a quarter of the nodes one tree
  did. A worker that errors or overruns `rrt_time_cap_s` is killed and the plan falls back to one tree in
  the explorer. The margin table is reused while the map arrays are the same objects.
- A frontier's goal node must leave room to turn round with at most `exit_unknown_frac` (0.75) of the
  circle unseen, the same allowance as the waypoint actually dispatched; the old fixed 0.25 ruled out
  about two frontiers in three, all of them at the edge of the seen ground.
- Plans run on a worker thread. Within `preplan_m` (6 m) of the current waypoint the next leg can be planned
  from that pose ("planned ahead" in the log), but it is only dispatched after confirmed arrival and a
  recheck on the latest map — no speculative handoff while still driving the previous leg.
- A frontier whose closest safe stopping node is the rover's own position counts as seen.

Cliff and motion guards ([`nav_safety.py`](compute/mapping/nav_safety.py)): persistent drop-offs from
elevation (`GroundEvidence`), an optional mesh-boundary raster (`MeshBoundary`), and a braking fan ahead of
the axle. Dispatch and renewals need fresh pose / map / IMU; the active arc is monitored for track error
(heading lag alone does not abort a curve). Each lease on `<ns>/explore/lease` carries the checked arc as
`path: [[n, e], ...]` (~0.25 m) so the twin's ground executor can steer PX4 along it instead of one XY
target. Tests: [`test_nav_safety.py`](compute/mapping/test_nav_safety.py),
[`test_rrt_star.py`](compute/mapping/test_rrt_star.py).

On the twin (480 x 480 grid, 12 targets) a plan takes 2.5-4.5 s instead of 10-11 s, at the same path cost;
with forked trees, about 2 s live, each tree growing 300-350 nodes.

### Status (2 December 2026)

- ORB-SLAM3 builds on the rover. The ROS 2 wrapper
  ([darknight-007/ros2_orb_slam3](https://github.com/darknight-007/ros2_orb_slam3)) has mono-inertial support in
  its working tree, not yet committed.
- An offline run of the May 5 afternoon drive used the *narrow* camera with the *wide* lens calibration. It lost
  tracking constantly, which the lens mix-up explains. The rerun on the wide camera is next.
- The bags record no `camera_info` (no calibration).
- The rider's head appears at the bottom of the wide view in ridden drives, and must be masked.
- The narrow camera often saturates, because each camera runs its own auto-exposure.

## 7. Digital twin

The twin is a PX4 SITL rover (airframe 4024, Gazebo model `earth_rover`) running in a Gazebo world built with
the DeepGIS create-twin pipeline (OpenStreetMap buildings as static boxes). It runs on a lab GPU machine. Its
topics sit under its callsign namespace (`/<callsign>/...`) on its own ROS domain.

**Sensor parity with the real rover.** The twin carries the same sensor set under the same topic names, below
its namespace, so the compute stack (section 8) cannot tell them apart:

| Topic (below the twin namespace) | Twin | Real rover |
|---|---|---|
| `stereo/left/image_raw` | 1024 x 768 mono, 61.4°, 15 Hz | 2048 x 1536 Bayer, ~61°, 15 Hz |
| `stereo/right/image_raw` | 1024 x 768 mono, 36.5°, 15 Hz | 2048 x 1536 Bayer, ~36° (estimated), 15 Hz |
| `stereo/{left,right}/camera_info` | Exact intrinsics | Not published yet |
| `mavros/imu/data_raw` | 250 Hz, gravity included | 85-100 Hz |
| `mavros/global_position/raw/fix` | Simulated fix | 5 Hz |
| `velodyne_points` | Puck LITE: 16 beams, ±15°, 1,800 per revolution, 10 Hz, 100 m, range noise σ 1.5 cm | VLP-16, 10 Hz |

Placement and bridging:
- The cameras sit 1.575 m (62 in) up, level, 0.28 m apart, 0.15 m ahead of the body origin.
- The lidar, a Velodyne Puck LITE (0.59 kg, 103 x 72 mm), sits on the camera bar, centred on the baseline,
  optical centre at 1.65 m. It scans like the real rover's VLP-16; the LITE differs in weight only.
- The model is [`twin/earth_rover.model.sdf`](twin/earth_rover.model.sdf).
- The camera-to-IMU transform is exact in the twin (IMU at the body origin), so twin runs separate calibration
  faults from algorithm faults.
- A lazy `ros_gz_bridge` publishes these topics only while something subscribes.
- The twin's existing 5 Hz front camera stays for the LLM pilot and its detections.

Twin traffic stays on the twin's machine. The bridge that links the twin to the lab's ROS network forwards only an
explicit allow-list of small topics (PX4 state, mission supervisor events and commands), never images or point
clouds.

**Visual texture.** Flat-shaded boxes and a uniform ground give a feature tracker a few dozen corners per frame,
so the world gets procedural textures ([`twin/make_textures.py`](twin/make_textures.py),
[`twin/texture_world.py`](twin/texture_world.py)): asphalt and gravel ground tiles (about 5 mm per pixel) over
50 x 50 m around home, and window and stain facades on every building. Visual only; collisions are unchanged. A
wide-camera frame then gives about 1,450 ORB corners.

**HUD debug image.** [`twin/hud_node.py`](twin/hud_node.py) publishes `hud/debug_image` (watch it with
`rqt_image_view`). It draws what each layer is deciding:
- Navigation: the executor's carrot and the orbit, the 1.8 m path corridor checked against lidar
  (proceed or slow/replan), mode, speed and heading error.
- SLAM front end: ORB corners, KLT tracks coloured by length, parallax, a keyframe rule (track ratio below 0.7 or
  parallax above 40 px), and OK/WEAK/LOST health. If anything publishes `slam/pose` it is shown next to the EKF.
- Semantic SLAM: map-prior buildings as 3D boxes, coloured by whether lidar points land on them (confirmed,
  unconfirmed, prior only); lidar points classed ground, mapped structure or unmapped obstacle; unmapped
  obstacle cells as new-landmark candidates; the narrow lens footprint (the fovea); and the next object to look
  at.
- Map alignment: each scan, a search over heading (±15°) and position (±1 m) that puts lidar structure onto the
  map-prior footprints. In the first twin test the EKF heading was 6.8° off truth; the alignment recovered
  exactly that (lidar on the map 52% before, 100% after). This is the measurement the map/object alignment
  factor in section 6 adds.
- Right column: the narrow camera, and a north-up 60 m mini-map with footprints, lidar classes, the trail and both
  lenses' fields of view.

The HUD uses the rover's own estimate (PX4 odometry, interpolated to each image's and scan's timestamp), never
the simulator's truth, so the same node can run against the real rover.

Known gaps:
- The twin runs ROS 2 Humble; the rover and the compute stack run Jazzy.
- The twin has no Bayer pattern and no lens distortion.
- The narrow lens's field of view is estimated.
- The lidar's position on the real rover is assumed to match the twin.

## 8. Compute stack (`rover-compute`)

One container image holds the SLAM and semantics stack. It is a stand-in for the Orin's software.

Contents (recipe in [`compute/Dockerfile`](compute/Dockerfile)):
- CUDA 12.6 (the version JetPack 6.2 ships for the Orin).
- ROS 2 Jazzy.
- Pangolin 0.9.1.
- ORB-SLAM3 (the same fork as the rover), built for C++17, with every example forced headless.
- Later: GTSAM, segmentation and depth models.

Two instances share one GPU:
- **compute-twin** joins the twin's network namespace and sees only the twin's topics.
- **compute-rover** runs on the host network and sees the real rover's topics over the local network.
- Same image and configuration; only the topic namespace differs.

When the Orin is fitted, compute-rover moves onto it (an arm64 build of the same recipe), and the GPU workstation
keeps compute-twin.

## 9. Recorded drives

| Drive (local time) | Length | Cameras | IMU (raw) | GPS | Lidar |
|---|---|---|---|---|---|
| 2026-05-05 morning | 16.8 min | Left only, 15 Hz (compressed) | 86 Hz | 5 Hz | 10 Hz |
| 2026-05-05 afternoon | 12.3 min | **Both, raw + compressed, 15 Hz** | 89 Hz | 5 Hz | **10 Hz** |
| 2026-06-02 | | (file not indexed; recording was cut off) | | | |
| 2026-10-07 | 11.9 min | Both, compressed, 15 Hz | 82 Hz | 5 Hz | none |
| 2026-10-08 | 9.0 min | Both, compressed, 15 Hz | 88 Hz | 5 Hz | none |

The May 5 afternoon drive has every sensor and is the reference for testing all stages offline.

## 10. Open items

Calibration and timing:
- Calibrate both cameras and the pair with a checkerboard (Kalibr and OpenCV handle unmatched lenses), and
  publish `camera_info`.
- Calibrate the camera-to-IMU mounting with Kalibr.
- Run the IMU at 200 Hz or more with time sync over PX4's uXRCE-DDS bridge (`px4_msgs` and `px4_ros_com` are in
  the workspace).
- Trigger the cameras from the Pixhawk, so frames carry autopilot timestamps.

Data and code:
- Record a new drive with the current lenses and the lidar: still at the start, slow, with turns and one loop.
- Commit the mono-inertial wrapper changes in `ros2_orb_slam3`.

Configuration:
- Lock the exposure ratio between the two cameras.
- Measure the lidar's mount position.
- Bring the twin to Jazzy, or confirm that Humble-Jazzy DDS interop holds for these message types.
