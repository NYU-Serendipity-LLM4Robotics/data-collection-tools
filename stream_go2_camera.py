#!/usr/bin/env python3
"""Live view of the Go2's front camera in a web browser.

Runs on the dog. Open http://<dog-ip>:8080 on your laptop (same Wi-Fi) to watch.
Read-only: it only asks the video service for images. It never moves the robot.
Uses only Python's built-in web server, so nothing needs to be installed.

Usage (on the dog):
    python3 stream_go2_camera.py <network_interface> [port]
Example:
    python3 stream_go2_camera.py eth10 8080

Anyone on the same network who knows the address can watch while it runs,
so stop it with Ctrl+C when you are done.
"""

import faulthandler
import sys
import threading
import time

# If the program crashes inside C code (a "segmentation fault"), print which
# Python line it was on instead of dying silently.
faulthandler.enable()
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from unitree_sdk2py.core.channel import ChannelFactoryInitialize
from unitree_sdk2py.go2.video.video_client import VideoClient

BOUNDARY = "go2frame"

PAGE = b"""<!DOCTYPE html>
<html><head><title>Go2 front camera</title>
<style>body{margin:0;background:#111;color:#ccc;font-family:sans-serif;text-align:center}
img{max-width:100%;height:auto}</style></head>
<body><p>Go2 front camera (live)</p><img src="/stream"></body></html>
"""


class FrameStore:
    """Holds the newest camera frame and wakes up viewers when it changes."""

    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg = None
        self.number = 0

    def put(self, jpeg):
        with self.cond:
            self.jpeg = jpeg
            self.number += 1
            self.cond.notify_all()

    def wait_newer(self, last_number, timeout=5.0):
        with self.cond:
            if self.number == last_number:
                self.cond.wait(timeout)
            return self.number, self.jpeg


frames = FrameStore()


def camera_loop(client, stop_event):
    """Fetch frames from the dog's video service as fast as it gives them.

    Runs on the MAIN thread, like Unitree's own examples. The first version ran
    this on a background thread and crashed with a segmentation fault on the dog.
    """
    count = 0
    start = time.time()
    last_report = start
    while not stop_event.is_set():
        code, data = client.GetImageSample()
        if code != 0:
            print("Camera error code %s, retrying..." % code)
            time.sleep(0.5)
            continue
        frames.put(bytes(data))  # already JPEG, no decoding needed
        count += 1
        now = time.time()
        if now - last_report >= 5.0:
            print("camera: %.1f frames/s" % (count / (now - start)))
            last_report = now


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(PAGE)))
            self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type",
                             "multipart/x-mixed-replace; boundary=" + BOUNDARY)
            self.send_header("Cache-Control", "no-cache")
            self.end_headers()
            last = 0
            try:
                while True:
                    last, jpeg = frames.wait_newer(last)
                    if jpeg is None:
                        continue
                    self.wfile.write(("--%s\r\nContent-Type: image/jpeg\r\n"
                                      "Content-Length: %d\r\n\r\n"
                                      % (BOUNDARY, len(jpeg))).encode())
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                pass  # the browser tab was closed
        elif self.path == "/snapshot.jpg":
            _, jpeg = frames.wait_newer(-1, timeout=0)
            if jpeg is None:
                self.send_error(503, "No frame yet")
                return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpeg)))
            self.end_headers()
            self.wfile.write(jpeg)
        else:
            self.send_error(404)

    def log_message(self, fmt, *args):
        pass  # keep the terminal quiet


def main():
    if len(sys.argv) < 2:
        print("Usage: python3 stream_go2_camera.py <network_interface> [port]")
        print("Example: python3 stream_go2_camera.py eth10 8080")
        sys.exit(1)
    interface = sys.argv[1]
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8080

    if not interface.startswith("eth"):
        print("Warning: interface is '%s'. On this dog it should be eth10." % interface)
        print("If $ETH is empty, run the ETH=... line again in this terminal first.")

    print("Connecting to the robot on interface", interface)
    ChannelFactoryInitialize(0, interface)

    client = VideoClient()
    client.SetTimeout(3.0)
    client.Init()
    print("Video client ready.")

    # The web server runs in the background; the camera loop runs on the main thread.
    server = ThreadingHTTPServer(("0.0.0.0", port), Handler)
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print("Streaming on port %d. On the laptop, open http://<dog-wifi-ip>:%d" % (port, port))
    print("Ctrl+C to stop.")

    stop_event = threading.Event()
    try:
        camera_loop(client, stop_event)
    except KeyboardInterrupt:
        print("\nStopping.")
    finally:
        stop_event.set()
        server.shutdown()
        server.server_close()


if __name__ == "__main__":
    main()
