# CLAUDE.md

## What this is

STRoLL BearNav: a ROS 1 (Kinetic) visual teach-and-repeat navigation system (Krajník, Majer, Halodová, Vintr, "Navigation without localisation: reliable teach and repeat based on the convergence theorem", IROS 2018). In the **teach** phase an operator drives the robot with a joystick. The robot records a *path profile* (forward and angular speed against travelled distance) and, every 0.2 m, a *local map* of image features. In the **repeat** phase the robot replays the path profile by travelled distance and corrects only its heading. The correction is the mode of a histogram of horizontal pixel displacements between matched map features and current-view features. The convergence theorem says this heading-only correction makes the lateral position error shrink along paths that turn, so the robot needs no explicit localisation.

## Build

catkin package `stroll_bearnav` (C++, OpenCV 3 with xfeatures2d: AGAST/BRIEF by default, optional SURF/upright SURF; actionlib; dynamic_reconfigure).

```
mkdir -p ws/src && ln -s $PWD ws/src/stroll_bearnav && cd ws && catkin_make
```

The package needs ROS Kinetic's `ros-kinetic-opencv3` (3.3.1, which ships opencv_contrib). Melodic and Noetic use the system OpenCV, which has no xfeatures2d.

## Run (real robot)

The robot must publish `/odom` (or `/joint_states`), `/image` and `/joy`, and listen to `/cmd` (geometry_msgs/Twist).
- `launch/stroll-core-mapping.launch`: odometry_monitor, feature_extraction, mapper. Send a `mapper` action goal (`fileName` = map prefix) and drive with the joystick. Button 2 stops mapping and saves `<folder>/<prefix>_<dist>.yaml` (image, keypoints, descriptors) and `<folder>/<prefix>.yaml` (path profile).
- `launch/stroll-core.launch`: adds map_preprocessor and navigator. Send a `/map_preprocessor` loadMap goal (`prefix`), then a `/navigator` goal (`traversals`).
- The `stroll-gui*` launch files and `script/` need rqt/GUI and the authors' robot setup.

## Architecture (src/)

- `odometryMonitor.cpp`: integrates `/odom` into `/distance`; emits `/distance_events` every 0.2 m; provides service `/setDistance`.
- `featureExtraction.cpp`: `/image` → `/features` (FeatureArray). The detector and descriptor are set with dynamic_reconfigure, and an adaptive threshold targets 500 keypoints.
- `mapper.cpp`: `/mapper` action. Maps `/joy` to `/cmd` (axis 1 = acceleration, axis 0 = curvature), stores features at each distance event and saves maps and the path profile.
- `mapPreprocessor.cpp`: `/map_preprocessor` action. Preloads all local maps, publishes `/pathProfile`, and publishes the map closest to the current distance on `/localMap`.
- `navigator.cpp`: `/navigator` action. Ratio-test kNN matching, a 41-bin histogram of x-displacements (20 px bins), and `angular += diffRot * pixelTurnGain` on top of the replayed profile. It supports several traversals, carrying the overshoot over.
- The other nodes (supervisor, remapper, autoRemapper, tester*, featureHolder, mapMatchInfoListener, rosbag, visualisation) are for the authors' long-term and map-maintenance experiments.

## Docker (replication)

`Dockerfile` (ros:kinetic-ros-base-xenial with a refreshed apt key) builds the upstream package unchanged. The default command, `docker/run_demo.sh`, runs a headless closed-loop teach and repeat with a small simulator in place of the robot:
- `docker/sim_robot.py`: unicycle robot plus a ray-cast pinhole camera in a 16 m room with textured walls and pillars. Topics: `/cmd`, `/odom`, `/image`, `/gt_pose`. The actuator has an angular gain error and bias during repeat.
- `docker/demo_driver.py`: plays the operator in teach (publishes `/joy` to follow a 25 m rounded square) and the action clients in repeat. Records ground truth to CSV.
- `docker/teach.launch` and `docker/repeat.launch`: upstream nodes plus the simulator.
- `docker/evaluate.py`: per-traversal distance to the taught path (ground truth). It compares BearNav with an open-loop replay baseline (`pixelTurnGain=0`).

```
docker build --progress=plain -t osrr/gestom__stroll_bearnav:demo .
docker run --rm --name osrr_bearnav -e ROS_MASTER_PORT=11442 [-v $PWD/out:/out -e OUT=/out] osrr/gestom__stroll_bearnav:demo
```
The run takes about 8 min and ends with `[demo] RESULT: PASS|FAIL`. Environment options: `LOOPS`, `OFFSET_Y`, `OFFSET_YAW`, `BASELINE`, `BASELINE_LOOPS`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/gestom__stroll_bearnav:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/gestom__stroll_bearnav:demo osrr/gestom__stroll_bearnav:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
