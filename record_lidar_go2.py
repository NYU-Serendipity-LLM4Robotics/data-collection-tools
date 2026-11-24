#!/usr/bin/env python3
"""Read-only recorder for the Go2's head LiDAR point clouds (no ROS needed).

It only LISTENS: it subscribes to the LiDAR's DDS topic and saves what arrives.
It never sends anything to the robot.

Usage (on the dog):
    LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 record_lidar_go2.py <interface> [seconds] [topic]
Example:
    LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 record_lidar_go2.py eth10 20

The default topic is rt/utlidar/cloud_deskewed (the motion-corrected point cloud,
called /utlidar/cloud_deskewed in ROS). Pass rt/utlidar/cloud as the third
argument to record the raw scans instead.

Output goes to ~/go2_lidar/<date_time>/:
    scans/000000.npy ...  one NumPy file per scan: N rows of x, y, z, intensity
                          (meters; intensity is 0 if the scan has none)
    scans.csv             one row per scan: arrival time, LiDAR timestamp,
                          coordinate frame, number of points, file name
    merged.ply            all scans together in one point cloud file
    last_scan.ply         only the final scan
The .ply files open in CloudCompare or MeshLab (free 3D viewers for Windows).

Stop early with Ctrl+C. Everything recorded up to that point is kept.
"""

import csv
import os
import sys
import threading
import time
from datetime import datetime

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_

DEFAULT_SECONDS = 20
DEFAULT_TOPIC = "rt/utlidar/cloud_deskewed"
STATUS_EVERY_S = 2.0

# PointField datatype codes (same numbers as ROS sensor_msgs/PointField).
DATATYPES = {1: "i1", 2: "u1", 3: "i2", 4: "u2", 5: "i4", 6: "u4", 7: "f4", 8: "f8"}


def cloud_to_array(msg):
    """Turn a PointCloud2 message into an (N, 4) float32 array: x, y, z, intensity."""
    data = bytes(msg.data)
    step = msg.point_step
    count = len(data) // step if step else 0
    endian = ">" if msg.is_bigendian else "<"

    names, formats, offsets = [], [], []
    for f in msg.fields:
        if f.name in ("x", "y", "z", "intensity") and f.datatype in DATATYPES:
            names.append(f.name)
            formats.append(endian + DATATYPES[f.datatype])
            offsets.append(f.offset)
    if not {"x", "y", "z"} <= set(names) or count == 0:
        return np.zeros((0, 4), dtype=np.float32)

    layout = np.dtype({"names": names, "formats": formats,
                       "offsets": offsets, "itemsize": step})
    points = np.frombuffer(data[:count * step], dtype=layout)

    out = np.zeros((count, 4), dtype=np.float32)
    out[:, 0] = points["x"]
    out[:, 1] = points["y"]
    out[:, 2] = points["z"]
    if "intensity" in names:
        out[:, 3] = points["intensity"]
    # Drop invalid points (NaN or infinite coordinates).
    return out[np.isfinite(out[:, :3]).all(axis=1)]


def write_ply(path, points):
    """Save points as an ASCII .ply file that 3D viewers can open."""
    with open(path, "w") as f:
        f.write("ply\nformat ascii 1.0\n")
        f.write("element vertex %d\n" % len(points))
        f.write("property float x\nproperty float y\nproperty float z\n")
        f.write("property float intensity\nend_header\n")
        np.savetxt(f, points, fmt="%.4f")


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 record_lidar_go2.py <network_interface> [seconds] [topic]")
        print("Example: python3 record_lidar_go2.py eth10 20")
        sys.exit(1)

    interface = sys.argv[1]
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_SECONDS
    topic = sys.argv[3] if len(sys.argv) > 3 else DEFAULT_TOPIC
    if not interface.startswith("eth"):
        print("Warning: interface is '%s'. On this dog it should be eth10." % interface)

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(os.path.expanduser("~"), "go2_lidar", stamp)
    scans_dir = os.path.join(out_dir, "scans")
    os.makedirs(scans_dir)

    csv_file = open(os.path.join(out_dir, "scans.csv"), "w", newline="")
    writer = csv.writer(csv_file)
    writer.writerow(["time_s", "lidar_stamp_s", "frame_id", "num_points", "file"])

    lock = threading.Lock()
    state = {"recording": True, "scans": 0, "points": 0, "errors": 0}
    all_scans = []

    def on_cloud(msg):
        t = time.time()
        try:
            points = cloud_to_array(msg)
        except Exception as e:
            state["errors"] += 1
            if state["errors"] == 1:
                print("Could not read a scan: %s" % e)
            return
        try:
            lidar_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            frame = msg.header.frame_id
        except Exception:
            lidar_stamp, frame = "", ""
        with lock:
            if not state["recording"]:
                return
            name = "%06d.npy" % state["scans"]
            np.save(os.path.join(scans_dir, name), points)
            writer.writerow(["%.6f" % t,
                             "%.6f" % lidar_stamp if lidar_stamp != "" else "",
                             frame, len(points), name])
            all_scans.append(points)
            state["scans"] += 1
            state["points"] += len(points)

    ChannelFactoryInitialize(0, interface)
    subscriber = ChannelSubscriber(topic, PointCloud2_)
    subscriber.Init(on_cloud, 10)

    print("Recording %s to %s" % (topic, out_dir))
    print("Duration: %.0f s (Ctrl+C to stop early)" % seconds)

    start = time.time()
    try:
        while time.time() - start < seconds:
            time.sleep(STATUS_EVERY_S)
            elapsed = time.time() - start
            with lock:
                scans, pts = state["scans"], state["points"]
            avg = pts / scans if scans else 0
            print("%5.1f s | scans: %5d (%4.1f/s) | points per scan: %6.0f"
                  % (elapsed, scans, scans / elapsed, avg))
    except KeyboardInterrupt:
        print("\nStopped by Ctrl+C.")
    finally:
        with lock:
            state["recording"] = False
            csv_file.close()

    print("Saving .ply files...")
    if all_scans:
        write_ply(os.path.join(out_dir, "merged.ply"), np.vstack(all_scans))
        write_ply(os.path.join(out_dir, "last_scan.ply"), all_scans[-1])
    elapsed = time.time() - start
    print("Done. %.1f s, %d scans, %d points in total." % (elapsed, state["scans"], state["points"]))
    print("Saved in", out_dir)
    if state["scans"] == 0:
        print("WARNING: no scans arrived. Check the interface (should be eth10) and the topic name.")
    if state["errors"]:
        print("WARNING: %d scans could not be read." % state["errors"])


if __name__ == "__main__":
    main()
