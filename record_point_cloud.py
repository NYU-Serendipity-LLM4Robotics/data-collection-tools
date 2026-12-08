import argparse
from datetime import datetime
from pathlib import Path
from time import monotonic

import pyrealsense2 as rs

parser = argparse.ArgumentParser(description="Record RealSense color and depth.")
parser.add_argument("--seconds", type=int, default=30, help="Recording duration")
args = parser.parse_args()
if args.seconds <= 0:
    parser.error("--seconds must be positive")

folder = Path.home() / "point_cloud_recordings"
folder.mkdir(exist_ok=True)
path = folder / datetime.now().strftime("point_cloud_recording_%Y%m%d_%H%M%S_%f.bag")

pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
config.enable_record_to_file(str(path))

pipeline.start(config)
try:
    print(f"Recording for {args.seconds} seconds. Press Ctrl+C to finish early.", flush=True)
    end = monotonic() + args.seconds
    while monotonic() < end:
        pipeline.wait_for_frames(5000)
except KeyboardInterrupt:
    print("\nStopping recording.")
finally:
    pipeline.stop()
    print(f"Recording file: {path} ({path.stat().st_size / 1_000_000:.1f} MB)")