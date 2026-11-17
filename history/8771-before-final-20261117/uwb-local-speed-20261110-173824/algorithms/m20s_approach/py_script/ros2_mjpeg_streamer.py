#!/usr/bin/env python3
"""
ROS 2 to MJPEG Streamer (Port 18095)
无缝桥接 /camera/color/image_raw 到 HTTP MJPEG 流，兼容老版 18095 接口：
- /stream/color.mjpg
- /stream
- /snapshot.jpg
- /snapshot
- /health
"""

import os
import sys
import time
import threading
from urllib.parse import urlsplit
import http.server
import socketserver

import cv2
import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSHistoryPolicy, QoSReliabilityPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from cv_bridge import CvBridge

PORT = int(os.environ.get("M20_ORBBEC_PORT", 18095))
FPS = 15

current_frame = b""
last_frame_time = 0.0
lock = threading.Lock()
running = True

class Ros2ImageSubscriber(Node):
    def __init__(self):
        super().__init__('mjpeg_streamer_bridge')
        self.bridge = CvBridge()
        qos = QoSProfile(
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.sub_compressed = self.create_subscription(
            CompressedImage,
            '/camera/color/image_raw/compressed',
            self._compressed_cb,
            qos
        )
        self.sub_raw = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self._raw_cb,
            qos
        )
        self.has_compressed = False

    def _compressed_cb(self, msg):
        global current_frame, last_frame_time
        self.has_compressed = True
        with lock:
            current_frame = bytes(msg.data)
            last_frame_time = time.time()

    def _raw_cb(self, msg):
        global current_frame, last_frame_time
        if self.has_compressed and (time.time() - last_frame_time) < 1.0:
            return
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            ret, buf = cv2.imencode('.jpg', cv_img, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
            if ret:
                with lock:
                    current_frame = buf.tobytes()
                    last_frame_time = time.time()
        except Exception:
            pass

class StreamingHandler(http.server.BaseHTTPRequestHandler):
    def do_HEAD(self):
        path = urlsplit(self.path).path
        if path in ("/stream/color.mjpg", "/stream"):
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
        elif path in ("/snapshot.jpg", "/snapshot"):
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
        elif path in ("/health", "/healthz"):
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
        else:
            self.send_response(404)
            self.end_headers()

    def do_GET(self):
        path = urlsplit(self.path).path
        if path in ("/stream/color.mjpg", "/stream"):
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-cache, private, no-store, must-revalidate")
            self.send_header("Pragma", "no-cache")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()

            try:
                import socket
                self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except Exception:
                pass

            last_sent_time = 0.0
            try:
                while True:
                    with lock:
                        frame = current_frame
                        f_time = last_frame_time

                    now = time.time()
                    if frame and f_time > last_sent_time and (now - f_time) < 3.0:
                        last_sent_time = f_time
                        self.wfile.write(b"--FRAME\r\n")
                        self.send_header("Content-Type", "image/jpeg")
                        self.send_header("Content-Length", str(len(frame)))
                        self.end_headers()
                        self.wfile.write(frame)
                        self.wfile.write(b"\r\n")
                        self.wfile.flush()
                    elif now - f_time > 5.0:
                        time.sleep(0.1)
                    time.sleep(1.0 / FPS)
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception:
                pass

        elif path in ("/snapshot.jpg", "/snapshot"):
            with lock:
                frame = current_frame
                f_time = last_frame_time
            now = time.time()
            if frame and (now - f_time) < 5.0:
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Content-Length", str(len(frame)))
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(frame)
            else:
                self.send_response(503)
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()

        elif path in ("/health", "/healthz"):
            with lock:
                alive = (time.time() - last_frame_time) < 3.0 if last_frame_time > 0 else False
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            status_str = "ok" if alive else "waiting_camera"
            resp = f'{{"status":"{status_str}","device":"Orbbec Gemini 335L (ROS2 Bridge)","port":{PORT},"fps":{FPS},"topic":"/camera/color/image_raw"}}'
            self.wfile.write(resp.encode('utf-8'))
        else:
            self.send_response(404)
            self.end_headers()

    def log_message(self, format, *args):
        return

class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True

_server_started = False

def start_streamer_background(port: int = 18095):
    """供 main.py 调用的后台启动函数"""
    global _server_started, PORT
    if _server_started:
        return
    _server_started = True
    PORT = port

    def run_ros2_spin():
        os.environ["ROS_DOMAIN_ID"] = "0"
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        if not rclpy.ok():
            rclpy.init()
        node = Ros2ImageSubscriber()
        try:
            rclpy.spin(node)
        except Exception:
            pass
        finally:
            node.destroy_node()

    ros_thread = threading.Thread(target=run_ros2_spin, daemon=True)
    ros_thread.start()

    def run_http_server():
        print(f"[MJPEG Streamer] Serving 18095 at http://0.0.0.0:{PORT}/stream/color.mjpg...")
        server = ThreadedHTTPServer(("0.0.0.0", PORT), StreamingHandler)
        server.serve_forever()

    http_thread = threading.Thread(target=run_http_server, daemon=True)
    http_thread.start()

if __name__ == "__main__":
    start_streamer_background(PORT)
    while True:
        time.sleep(1)
