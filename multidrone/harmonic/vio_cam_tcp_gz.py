#!/usr/bin/env python3
"""Republish Gazebo Harmonic VIO camera images as SVOF grayscale TCP frames plus a
JPEG preview. Same ports and wire formats as vio_cam_tcp.py (Classic, ROS); only the
image source differs (gz-transport instead of rospy), so svo_pi and yolo_det_bridge
do not change. Runs inside the px4-harmonic-sim container.

    vio_cam_tcp_gz.py --num 4
"""
from __future__ import annotations

import argparse
import logging
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))

from gen_model import VIO_CAM_TOPIC  # noqa: E402
from inject_iris_sensors import vio_cam_enabled_for_instance  # noqa: E402
from vio_cam_tcp import (  # noqa: E402
    CAMERA_HZ,
    PREVIEW_HZ,
    _default_bind,
    iter_latest_jpeg,
    jpeg_bytes_from_rgb_array,
    serve_frames,
    serve_latest_jpeg,
)

# gz.msgs.PixelFormatType (gz-msgs10)
L_INT8, RGB_INT8, RGBA_INT8, BGRA_INT8, BGR_INT8 = 1, 3, 4, 5, 8
_CHANNELS = {L_INT8: 1, RGB_INT8: 3, RGBA_INT8: 4, BGRA_INT8: 4, BGR_INT8: 3}


def camera_topic(drone_id: int) -> str:
    return VIO_CAM_TOPIC.format(n=int(drone_id))


def drones_with_camera(num: int) -> list[int]:
    return [n for n in range(1, int(num) + 1) if vio_cam_enabled_for_instance(n)]


def gz_image_to_rgb(msg):
    """RGB uint8 array (h, w, 3) from a gz.msgs.Image; ValueError for anything else."""
    import numpy as np

    channels = _CHANNELS.get(int(msg.pixel_format_type))
    if channels is None:
        raise ValueError(f"unsupported gz pixel format {msg.pixel_format_type}")
    w, h = int(msg.width), int(msg.height)
    raw = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if raw.size < w * h * channels:
        raise ValueError(f"image buffer too short: {raw.size} < {w * h * channels}")
    arr = raw[: w * h * channels].reshape((h, w, channels))
    fmt = int(msg.pixel_format_type)
    if fmt == L_INT8:
        return np.repeat(arr, 3, axis=2)
    if fmt in (BGR_INT8, BGRA_INT8):
        arr = arr[:, :, [2, 1, 0]]
    return np.ascontiguousarray(arr[:, :, :3])


def gray_from_rgb(rgb):
    import numpy as np

    return (0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]).astype(np.uint8)


def _serve_drone(node, image_cls, drone_id: int) -> None:
    latest: dict = {}

    def on_img(msg):
        try:
            rgb = gz_image_to_rgb(msg)
        except ValueError as exc:
            logging.warning("drone %d: %s", drone_id, exc)
            return
        stamp = msg.header.stamp
        t_ns = int(stamp.sec) * 1_000_000_000 + int(stamp.nsec)
        latest["gray"] = (rgb.shape[1], rgb.shape[0], t_ns, gray_from_rgb(rgb).tobytes())
        latest["rgb"] = (rgb, t_ns)

    if not node.subscribe(image_cls, camera_topic(drone_id), on_img):
        logging.error("drone %d: cannot subscribe to %s", drone_id, camera_topic(drone_id))

    def gray_iter():
        while True:
            frame = latest.pop("gray", None)
            if frame is not None:
                yield frame
            time.sleep(1.0 / CAMERA_HZ)

    preview = {"body": None, "t": None}

    def encode_preview():
        last = None
        while True:
            started = time.monotonic()
            frame = latest.get("rgb")
            if frame is not None and frame[1] != last:
                preview["body"] = jpeg_bytes_from_rgb_array(frame[0])
                preview["t"] = last = frame[1]
            time.sleep(max(0.0, 1.0 / PREVIEW_HZ - (time.monotonic() - started)))

    def jpeg_iter():
        yield from iter_latest_jpeg(preview)

    threading.Thread(target=encode_preview, daemon=True).start()
    threading.Thread(
        target=serve_latest_jpeg, args=(drone_id,), kwargs=dict(bind_fn=_default_bind, jpeg_iter=jpeg_iter()), daemon=True
    ).start()
    serve_frames(drone_id, bind_fn=_default_bind, gray_iter=gray_iter())


def main() -> None:
    from gz.msgs10.image_pb2 import Image
    from gz.transport13 import Node

    parser = argparse.ArgumentParser(prog="vio_cam_tcp_gz")
    parser.add_argument("--num", type=int, required=True)
    ns = parser.parse_args()
    drones = drones_with_camera(ns.num)
    if not drones:
        logging.warning("no drone has a VIO camera (CATSWARM_VIO_CAM / CATSWARM_YOLO_DET)")
        return
    node = Node()
    threads = [threading.Thread(target=_serve_drone, args=(node, Image, n), daemon=True) for n in drones]
    for t in threads:
        t.start()
    while any(t.is_alive() for t in threads):
        time.sleep(1)


if __name__ == "__main__":
    main()
