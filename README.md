# unitree-data-tools

Small, read-only Python tools for collecting data from the lab's Unitree Go2 EDU. None of these scripts send motion commands; they only listen to the robot.

Written with Claude's help and tested on the Go2 in November 2026.

## Scripts

| Script | What it does | Output |
| --- | --- | --- |
| `go2/stream_go2_camera.py` | Streams the front camera to a web browser | Live view at `http://<dog-ip>:<port>` |
| `go2/record_go2.py` | Records the 12 leg joint states, the Unitree remote's sticks and buttons, and front camera frames, all timestamped on the dog's clock | `~/go2_recordings/<date_time>/` |
| `go2/record_lidar_go2.py` | Records the head LiDAR's point clouds (`rt/utlidar/cloud_deskewed` by default) | `~/go2_lidar/<date_time>/` |

## Setup on the dog

The scripts use `unitree_sdk2_python` with CycloneDDS 0.10 built in `~/cyclonedds/install`.

Find the robot's internal network interface (it should print `eth10`):

```
ETH=$(ip -br -4 addr | awk '/192\.168\.123\./{print $1}'); echo $ETH
```

## Running

Always start the scripts with the `LD_LIBRARY_PATH` prefix:

```
LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 go2/stream_go2_camera.py $ETH 8080
LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 go2/record_go2.py $ETH 30
LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 go2/record_lidar_go2.py $ETH 20
```

The number after `$ETH` is the port (stream) or the duration in seconds (recorders). Stop any of them early with Ctrl+C; recorded data is kept.

### Why the prefix

Choosing ROS 2 Foxy at login puts Foxy's older CycloneDDS library on the library path. The Unitree SDK needs CycloneDDS 0.10, and loading Foxy's version instead makes the scripts crash with a segmentation fault. The prefix makes Python load the 0.10 library from `~/cyclonedds/install/lib` for that one command.

### Network interface

The scripts must be given `eth10`, the robot's internal network, where the camera service, `rt/lowstate` and the LiDAR topics are. Giving them `wlan0` results in no data and camera error 3102. The browser and `scp` use the dog's Wi-Fi or Tailscale address instead.

## Output formats

### `record_go2.py`

- `joints.csv`: one row per `rt/lowstate` message (about 510 per second). Columns: `time_s`, `tick`, then `q` (rad), `dq` (rad/s) and `tau_est` (N·m) for each leg joint (`FR_hip` ... `RL_calf`), then `remote_lx`, `remote_ly`, `remote_rx`, `remote_ry` and one 0/1 column per remote button. Remote columns come from the Unitree handheld remote only, not the phone app.
- `frames.csv`: one row per saved camera frame: `time_s`, file name.
- `frames/`: JPEG frames (about 14 per second). Repeated identical frames from the camera service are skipped.

### `record_lidar_go2.py`

- `scans/NNNNNN.npy`: one NumPy array per scan, N rows of `x, y, z, intensity`.
- `scans.csv`: arrival time, LiDAR timestamp, frame ID, point count and file name per scan.
- `merged.ply` and `last_scan.ply`: all scans combined, and the final scan alone, for viewing in CloudCompare or MeshLab.

`joints.csv`, `frames.csv` and `scans.csv` all use `time.time()` on the dog, so rows can be matched across files by nearest time.

## Known issues

- ROS 2 Foxy on the dog is configured for a network interface called `eth0`, which does not exist (the dog's is `eth10`), so `ros2` commands currently fail with "eth0: does not match an available interface". The scripts here do not use ROS.
- Frame times are arrival times on the dog, slightly later than capture times.
- `record_lidar_go2.py` has only been tested against simulated data so far.
