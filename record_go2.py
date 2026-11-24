#!/usr/bin/env python3
"""Read-only recorder for the Unitree Go2: leg joints, remote controller, front camera.

It only LISTENS to the robot. It subscribes to rt/lowstate and asks the video
service for camera images. It never sends motion commands.

Usage (on the dog, in a terminal WITHOUT ROS Foxy loaded, or with the prefix):
    LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 record_go2.py <interface> [seconds]
Example:
    LD_LIBRARY_PATH=$HOME/cyclonedds/install/lib python3 record_go2.py eth10 30

(The prefix makes Python use our CycloneDDS 0.10 instead of ROS Foxy's older one.
Without it, a terminal that loaded Foxy crashes with a segmentation fault.)

Output goes to ~/go2_recordings/<date_time>/:
    joints.csv   one row per rt/lowstate message (about 500 per second):
                 time_s, tick,
                 q, dq, tau_est for each of the 12 leg motors,
                 remote_lx, remote_ly, remote_rx, remote_ry (sticks, about -1..1),
                 one 0/1 column per remote button (remote_A, remote_B, ...)
    frames.csv   one row per NEW camera frame: time_s, file name
    frames/      the camera frames as JPEG files (000000.jpg, 000001.jpg, ...)

Both CSV files use the same clock (time.time() on the dog), so rows and frames
can be matched by time afterwards. A frame's time is when it ARRIVED, which is
slightly later than when the camera took it.

If the camera service hands back the same image twice in a row, the repeat is
skipped (not saved) and counted as a duplicate in the progress line.

The remote columns come from the Unitree handheld remote only. Commands sent
from the phone app do not appear there.

Stop early with Ctrl+C. Everything recorded up to that point is kept.
"""

import csv
import hashlib
import os
import struct
import sys
import threading
import time
from datetime import datetime

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
from unitree_sdk2py.go2.video.video_client import VideoClient

# motor_state[0..11] are the legs: FR = front right, FL = front left,
# RR = rear right, RL = rear left. Each leg has hip, thigh, calf.
LEG_JOINTS = [
    "FR_hip", "FR_thigh", "FR_calf",
    "FL_hip", "FL_thigh", "FL_calf",
    "RR_hip", "RR_thigh", "RR_calf",
    "RL_hip", "RL_thigh", "RL_calf",
]

# The remote's state is packed into the 40-byte lowstate.wireless_remote field.
# Layout taken from Unitree's example/wireless_controller/wireless_controller.py:
#   byte 2: one bit per button, bit 0 first (list below)
#   byte 3: one bit per button, bit 0 first (list below)
#   bytes 4-7: lx, 8-11: rx, 12-15: ry, 20-23: ly (little-endian 32-bit floats)
BUTTONS_BYTE2 = ["R1", "L1", "Start", "Select", "R2", "L2", "F1", "F3"]
BUTTONS_BYTE3 = ["A", "B", "X", "Y", "Up", "Right", "Down", "Left"]
STICK_OFFSETS = [("lx", 4), ("ly", 20), ("rx", 8), ("ry", 12)]

DEFAULT_SECONDS = 30
STATUS_EVERY_S = 2.0


def decode_remote(raw):
    """Turn the 40 raw bytes into [lx, ly, rx, ry, button bits...]."""
    data = bytes(raw)
    values = []
    for _, offset in STICK_OFFSETS:
        values.append("%.4f" % struct.unpack_from("<f", data, offset)[0])
    for bit in range(8):
        values.append((data[2] >> bit) & 1)
    for bit in range(8):
        values.append((data[3] >> bit) & 1)
    return values


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 record_go2.py <network_interface> [seconds]")
        print("Example: python3 record_go2.py eth10 30")
        sys.exit(1)

    interface = sys.argv[1]
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else DEFAULT_SECONDS
    if not interface.startswith("eth"):
        print("Warning: interface is '%s'. On this dog it should be eth10." % interface)

    # Make the output folders.
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = os.path.join(os.path.expanduser("~"), "go2_recordings", stamp)
    frames_dir = os.path.join(out_dir, "frames")
    os.makedirs(frames_dir)

    # Open the joint CSV and write its header row.
    joints_file = open(os.path.join(out_dir, "joints.csv"), "w", newline="")
    joints_writer = csv.writer(joints_file)
    header = ["time_s", "tick"]
    for name in LEG_JOINTS:
        header += [name + "_q", name + "_dq", name + "_tau_est"]
    header += ["remote_" + name for name, _ in STICK_OFFSETS]
    header += ["remote_" + b for b in BUTTONS_BYTE2 + BUTTONS_BYTE3]
    joints_writer.writerow(header)

    frames_file = open(os.path.join(out_dir, "frames.csv"), "w", newline="")
    frames_writer = csv.writer(frames_file)
    frames_writer.writerow(["time_s", "file"])

    # The joint callback runs on a separate DDS thread, so the lock keeps it
    # from writing while the main thread closes the file.
    lock = threading.Lock()
    state = {"recording": True, "joint_rows": 0, "remote_errors": 0}

    def on_lowstate(msg):
        t = time.time()
        row = ["%.6f" % t, msg.tick]
        for i in range(len(LEG_JOINTS)):
            m = msg.motor_state[i]
            row += ["%.5f" % m.q, "%.5f" % m.dq, "%.4f" % m.tau_est]
        try:
            row += decode_remote(msg.wireless_remote)
        except Exception:
            # Keep the joint data even if the remote bytes look wrong.
            row += [""] * (len(STICK_OFFSETS) + 16)
            state["remote_errors"] += 1
        with lock:
            if state["recording"]:
                joints_writer.writerow(row)
                state["joint_rows"] += 1

    # Connect to the robot's DDS network on the given interface (domain 0).
    ChannelFactoryInitialize(0, interface)

    subscriber = ChannelSubscriber("rt/lowstate", LowState_)
    subscriber.Init(on_lowstate, 10)

    camera = VideoClient()
    camera.SetTimeout(3.0)
    camera.Init()

    print("Recording to", out_dir)
    print("Duration: %.0f s (Ctrl+C to stop early)" % seconds)

    frame_count = 0
    duplicates = 0
    last_hash = None
    start = time.time()
    last_status = start
    try:
        while time.time() - start < seconds:
            code, data = camera.GetImageSample()
            t = time.time()
            if code != 0:
                print("Camera error code %s, retrying..." % code)
                time.sleep(0.5)
                continue

            jpeg = bytes(data)
            # Skip the frame if it is byte-for-byte the same as the previous one.
            digest = hashlib.md5(jpeg).digest()
            if digest == last_hash:
                duplicates += 1
            else:
                last_hash = digest
                # The camera already sends JPEG bytes, so they are saved as they are.
                name = "%06d.jpg" % frame_count
                with open(os.path.join(frames_dir, name), "wb") as f:
                    f.write(jpeg)
                frames_writer.writerow(["%.6f" % t, name])
                frame_count += 1

            if t - last_status >= STATUS_EVERY_S:
                elapsed = t - start
                with lock:
                    rows = state["joint_rows"]
                print("%5.1f s | joint rows: %7d (%4.0f/s) | frames: %5d (%4.1f/s) | duplicates skipped: %d"
                      % (elapsed, rows, rows / elapsed, frame_count, frame_count / elapsed, duplicates))
                last_status = t
    except KeyboardInterrupt:
        print("\nStopped by Ctrl+C.")
    finally:
        with lock:
            state["recording"] = False
            joints_file.close()
        frames_file.close()

    elapsed = time.time() - start
    print("Done. %.1f s, %d joint rows, %d frames saved, %d duplicate frames skipped."
          % (elapsed, state["joint_rows"], frame_count, duplicates))
    print("Saved in", out_dir)
    if state["joint_rows"] == 0:
        print("WARNING: no joint data arrived. Check the network interface name (should be eth10).")
    if state["remote_errors"]:
        print("WARNING: %d rows had unreadable remote data (left blank)." % state["remote_errors"])


if __name__ == "__main__":
    main()
