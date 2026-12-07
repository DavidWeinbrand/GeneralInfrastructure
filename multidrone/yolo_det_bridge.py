#!/usr/bin/env python3
"""One YOLO process for drone 1.

Reads the drone 1 camera preview and publishes DetectionFrame_v1 on port 7753
(drone 1, zmqCommPort 7701 + 52). Weights: project default visdrone-yolo11s
(see ``yolo_config.py``).
"""
from __future__ import annotations

import json
import math
import os
import threading
import time
from pathlib import Path

from yolo_config import (
    DEFAULT_YOLO_WEIGHTS,
    YOLO_IMGSZ,
    resolve_yolo_weights,
)

DRONE1_IMAGE_TOPIC = "/iris_1/vio_cam/image_raw"
DRONE1_JPEG_URL = "http://127.0.0.1:5700"
DRONE2_JPEG_URL = "http://127.0.0.1:5701"
DRONE1_DET_PORT = 7753
DETECTION_TOPIC = b"DETECTION_FRAME"
WINDOW_NAME = "Drone 1 camera"
DRONE2_WINDOW_NAME = "Drone 2 camera"
YOLO_WEIGHTS = str(DEFAULT_YOLO_WEIGHTS)
PREVIEW_HZ = 30
DRONE_PREVIEW_BGR = {
    1: (0, 45, 255),   # #FF2D00
    2: (255, 140, 0),  # #008CFF
}


def positive_hz(raw: str) -> float:
    hz = float(raw)
    if not math.isfinite(hz) or hz <= 0 or 1.0 / hz > threading.TIMEOUT_MAX:
        raise ValueError("detection Hz must be positive, finite and schedulable")
    return hz


def resolve_device(requested: str, cuda_available: bool) -> str:
    if requested not in ("auto", "cpu", "cuda:0"):
        raise ValueError("device must be auto, cpu or cuda:0")
    if requested == "auto":
        return "cuda:0" if cuda_available else "cpu"
    if requested == "cuda:0" and not cuda_available:
        raise ValueError("CUDA requested but unavailable; run multidrone/setup_yolo_gpu.sh and use its Python")
    return requested


def boxes_from_rows(xyxy, conf, cls, ids, names) -> list[dict]:
    """Turn one detector frame into DetectionFrame_v1 boxes."""
    boxes = []
    n = len(xyxy)
    id_list = list(ids) if ids is not None else [None] * n
    for i in range(n):
        x1, y1, x2, y2 = (float(v) for v in xyxy[i])
        class_i = int(cls[i])
        if isinstance(names, dict):
            name = names.get(class_i, str(class_i))
        else:
            name = names[class_i]
        box = {
            "class_id": str(name),
            "score": float(conf[i]),
            "x1": x1,
            "y1": y1,
            "x2": x2,
            "y2": y2,
        }
        if i < len(id_list) and id_list[i] is not None:
            box["track_id"] = int(id_list[i])
        boxes.append(box)
    return boxes


def frame_payload(frame_id: int, t_mono: float, boxes: list[dict],
                  width: int | None = None, height: int | None = None) -> dict:
    payload = {
        "schema": "DetectionFrame_v1",
        "frame_id": int(frame_id),
        "t_mono": float(t_mono),
        "source": "yolo",
        "boxes": boxes,
    }
    if width:
        payload["width"] = int(width)
    if height:
        payload["height"] = int(height)
    return payload


def boxes_from_result(result) -> list[dict]:
    boxes = getattr(result, "boxes", None)
    if boxes is None or boxes.xyxy is None or len(boxes.xyxy) == 0:
        return []
    xyxy = boxes.xyxy.detach().cpu().tolist()
    conf = boxes.conf.detach().cpu().tolist()
    cls = boxes.cls.detach().cpu().tolist()
    ids = None if boxes.id is None else boxes.id.detach().cpu().tolist()
    return boxes_from_rows(xyxy, conf, cls, ids, result.names)


PEOPLE_CLASSES = {"person", "pedestrian", "people", "human"}
DISPLAY_LABELS = {"truck": "Air defense", "pedestrian": "human", "human": "Human",
                  "air_defense_radar": "S400-Radar", "air_defense_launcher": "S400-Launcher"}  # display only; published class_id stays the detector's
# Only these are drawn in the preview. VisDrone "truck" stands in for air defenses with the
# stock model; the aqaba model (yolo_train/) has the air-defense classes and "human".
DISPLAY_CLASSES = {"truck", "air_defense_radar", "air_defense_launcher", "human"}
PEOPLE_BGR = (0, 0, 230)
DEFAULT_BGR = (0, 220, 0)
LAUNCHER_BGR = (0, 165, 255)  # orange; radar stays green
LOCK_MARKER_PORT = 8701  # drone 1 SCAN_OBS socket; topic LOCK_MARKER
LOCK_TOPIC = b"LOCK_MARKER"
LOCK_CROSS_BGR = (0, 0, 255)


def box_style(class_id: str) -> tuple[str, tuple[int, int, int]]:
    """Preview label and BGR colour. People red, S400 launcher orange, radar and trucks green."""
    if class_id in PEOPLE_CLASSES:
        colour = PEOPLE_BGR
    elif class_id == "air_defense_launcher":
        colour = LAUNCHER_BGR
    else:
        colour = DEFAULT_BGR
    return DISPLAY_LABELS.get(class_id, class_id), colour


# Homing marks from the flyer lock. Cyan #22d3ee, purple #c084fc, orange trails.
HOMING_CYAN_BGR = (238, 211, 34)
HOMING_PURPLE_BGR = (252, 132, 192)
HOMING_ORANGE_BGR = (0, 136, 255)
HOMING_FLAG_TOPIC = b"CAMERA_LOS_HOMING"
HOMING_LOCK_TOPIC = b"CAMERA_LOS_LOCK"
HOMING_FLAG_PORT = 5621
HOMING_LOCK_PORT = 5622
_TRAIL_KEEP = 60
_homing_guard = threading.Lock()
_homing_state = {"enabled": False, "lock": None}
_homing_trails: dict = {}


def _parse_prefixed_json(raw: bytes, topic: bytes):
    if not raw.startswith(topic):
        return None
    try:
        payload = json.loads(raw[len(topic):].decode("utf-8"))
    except (ValueError, UnicodeDecodeError):
        return None
    if not isinstance(payload, dict):
        return None
    return payload


def homing_snapshot() -> dict:
    with _homing_guard:
        return {"enabled": bool(_homing_state["enabled"]), "lock": _homing_state["lock"]}


def _listen_homing(stop: threading.Event) -> None:
    """Flag on 5621 and the flyer lock on 5622. Drone 1's window reads both."""
    import zmq

    ctx = zmq.Context()
    flag = ctx.socket(zmq.SUB)
    flag.setsockopt(zmq.SUBSCRIBE, HOMING_FLAG_TOPIC)
    flag.setsockopt(zmq.RCVTIMEO, 200)
    flag.connect(f"tcp://127.0.0.1:{HOMING_FLAG_PORT}")
    lock_sock = ctx.socket(zmq.SUB)
    lock_sock.setsockopt(zmq.SUBSCRIBE, HOMING_LOCK_TOPIC)
    lock_sock.setsockopt(zmq.RCVTIMEO, 200)
    lock_sock.connect(f"tcp://127.0.0.1:{HOMING_LOCK_PORT}")
    poller = zmq.Poller()
    poller.register(flag, zmq.POLLIN)
    poller.register(lock_sock, zmq.POLLIN)
    try:
        while not stop.is_set():
            try:
                events = dict(poller.poll(200))
            except zmq.ZMQError:
                break
            if flag in events:
                parsed = _parse_prefixed_json(flag.recv(), HOMING_FLAG_TOPIC)
                if parsed is not None:
                    with _homing_guard:
                        _homing_state["enabled"] = bool(parsed.get("enabled", False))
                        if not _homing_state["enabled"]:
                            _homing_state["lock"] = None
                            _homing_trails.clear()
            if lock_sock in events:
                parsed = _parse_prefixed_json(lock_sock.recv(), HOMING_LOCK_TOPIC)
                if parsed is not None:
                    with _homing_guard:
                        _homing_state["lock"] = parsed
    finally:
        flag.close(linger=0)
        lock_sock.close(linger=0)
        ctx.term()


def _start_homing_listener(stop: threading.Event) -> None:
    threading.Thread(
        target=_listen_homing, args=(stop,), name="homing-overlay", daemon=True
    ).start()


def _box_center_px(box: dict) -> tuple[float, float] | None:
    try:
        cx = 0.5 * (float(box["x1"]) + float(box["x2"]))
        cy = 0.5 * (float(box["y1"]) + float(box["y2"]))
    except (KeyError, TypeError, ValueError):
        return None
    if not math.isfinite(cx) or not math.isfinite(cy):
        return None
    return cx, cy


def _remember_trails(boxes: list[dict], width: int, height: int, trails: dict) -> None:
    if width <= 0 or height <= 0:
        return
    for index, box in enumerate(boxes):
        if box.get("class_id") not in DISPLAY_CLASSES:
            continue
        center = _box_center_px(box)
        if center is None:
            continue
        tid = box.get("track_id")
        key = ("id", int(tid)) if isinstance(tid, int) else ("box", index, box.get("class_id"))
        pts = trails.setdefault(key, [])
        pts.append((center[0] / width, center[1] / height))
        if len(pts) > _TRAIL_KEEP:
            del pts[:-_TRAIL_KEEP]


def _predicted_rect(lock_box: dict, center: dict) -> dict | None:
    try:
        cx = 0.5 * (float(lock_box["xmin"]) + float(lock_box["xmax"]))
        cy = 0.5 * (float(lock_box["ymin"]) + float(lock_box["ymax"]))
        dx = float(center["x"]) - cx
        dy = float(center["y"]) - cy
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in (cx, cy, dx, dy)):
        return None
    return {
        "xmin": float(lock_box["xmin"]) + dx,
        "ymin": float(lock_box["ymin"]) + dy,
        "xmax": float(lock_box["xmax"]) + dx,
        "ymax": float(lock_box["ymax"]) + dy,
    }


def draw_homing_overlay(image, boxes: list[dict], lock: dict | None, trails: dict | None = None):
    """Orange trails, the purple predicted rectangle, and the cyan aim.

    `lock` is the flyer message: normalized box, track id, predicted center.
    The image already has the class boxes. Returns the same array, drawn on.
    """
    import cv2

    height, width = image.shape[:2]
    store = trails if trails is not None else {}
    _remember_trails(boxes, width, height, store)
    for pts in store.values():
        if len(pts) < 2:
            continue
        for i in range(1, len(pts)):
            x0 = int(round(pts[i - 1][0] * width))
            y0 = int(round(pts[i - 1][1] * height))
            x1 = int(round(pts[i][0] * width))
            y1 = int(round(pts[i][1] * height))
            cv2.line(image, (x0, y0), (x1, y1), HOMING_ORANGE_BGR, 2, cv2.LINE_AA)
    box = None if not isinstance(lock, dict) else lock.get("box")
    if not isinstance(box, dict):
        return image
    predicted = lock.get("predicted_center") if isinstance(lock, dict) else None
    if isinstance(predicted, dict):
        rect = _predicted_rect(box, predicted)
        if rect is not None:
            rx1 = int(round(rect["xmin"] * width))
            ry1 = int(round(rect["ymin"] * height))
            rx2 = int(round(rect["xmax"] * width))
            ry2 = int(round(rect["ymax"] * height))
            cv2.rectangle(image, (rx1, ry1), (rx2, ry2), HOMING_PURPLE_BGR, 2)
    try:
        ax = 0.5 * (float(box["xmin"]) + float(box["xmax"]))
        ay = 0.5 * (float(box["ymin"]) + float(box["ymax"]))
    except (KeyError, TypeError, ValueError):
        return image
    if not math.isfinite(ax) or not math.isfinite(ay):
        return image
    x = int(round(ax * width))
    y = int(round(ay * height))
    radius = 12
    cv2.line(image, (width // 2, height // 2), (x, y), HOMING_CYAN_BGR, 2, cv2.LINE_AA)
    cv2.circle(image, (x, y), radius, HOMING_CYAN_BGR, 2, cv2.LINE_AA)
    cv2.line(image, (x - radius - 6, y), (x + radius + 6, y), HOMING_CYAN_BGR, 2, cv2.LINE_AA)
    cv2.line(image, (x, y - radius - 6), (x, y + radius + 6), HOMING_CYAN_BGR, 2, cv2.LINE_AA)
    tid = lock.get("track_id") if isinstance(lock, dict) else None
    label = "homing" if tid is None else f"homing {tid}"
    cv2.putText(
        image, label, (x + radius + 4, max(14, y - 4)),
        cv2.FONT_HERSHEY_SIMPLEX, 0.45, HOMING_CYAN_BGR, 1, cv2.LINE_AA,
    )
    return image


def compose_drone_preview(image, boxes: list[dict], *, drone_id: int = 1,
                          homing_enabled: bool = False, lock: dict | None = None,
                          trails: dict | None = None):
    """Class boxes, and homing marks on Drone 1 only while the flag is on."""
    painted = draw_boxes(image, boxes)
    if drone_id == 1 and homing_enabled:
        painted = draw_homing_overlay(painted, boxes, lock, trails)
    return label_drone_preview(painted, drone_id)


def draw_boxes(image, boxes: list[dict]):
    """Coloured rectangle and label for air-defense boxes on a BGR image. Returns a copy."""
    import cv2

    out = image.copy()
    for box in boxes:
        if box["class_id"] not in DISPLAY_CLASSES:
            continue
        name, colour = box_style(box["class_id"])
        x1 = int(round(box["x1"]))
        y1 = int(round(box["y1"]))
        x2 = int(round(box["x2"]))
        y2 = int(round(box["y2"]))
        cv2.rectangle(out, (x1, y1), (x2, y2), colour, 2)
        label = f"{name} {float(box['score']):.2f}"
        cv2.putText(
            out, label, (x1, max(12, y1 - 4)),
            cv2.FONT_HERSHEY_SIMPLEX, 0.4, colour, 1, cv2.LINE_AA,
        )
    return out


def lock_box_from_marker(payload) -> tuple[float, float, float, float] | None:
    """Pixel box from drone 1's LOCK_MARKER, or None when nothing is locked."""
    if not isinstance(payload, dict) or not payload.get("locked"):
        return None
    try:
        box = tuple(float(payload[key]) for key in ("x1", "y1", "x2", "y2"))
    except (KeyError, TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in box):
        return None
    return box


def draw_lock_crosshair(image, box):
    """Red cross at the centre of the locked box. The image is changed in place."""
    import cv2

    if box is None:
        return image
    cx = int(round((box[0] + box[2]) * 0.5))
    cy = int(round((box[1] + box[3]) * 0.5))
    arm = 14
    cv2.line(image, (cx - arm, cy), (cx + arm, cy), LOCK_CROSS_BGR, 2, cv2.LINE_AA)
    cv2.line(image, (cx, cy - arm), (cx, cy + arm), LOCK_CROSS_BGR, 2, cv2.LINE_AA)
    return image


def fetch_jpeg(url: str, timeout: float = 2.0):
    """One camera JPEG from vio_cam_tcp. None when the sim camera is not up yet."""
    import urllib.error
    import urllib.request

    import cv2
    import numpy as np

    try:
        with urllib.request.urlopen(url, timeout=timeout) as resp:
            data = resp.read()
    except (urllib.error.URLError, TimeoutError, OSError):
        return None
    frame = cv2.imdecode(np.frombuffer(data, dtype=np.uint8), cv2.IMREAD_COLOR)
    if frame is None:
        return None
    return frame


def label_drone_preview(image, drone_id: int):
    """Add the fleet colour and drone name to a desktop camera preview."""
    import cv2

    out = image.copy()
    colour = DRONE_PREVIEW_BGR.get(drone_id, (255, 255, 255))
    cv2.rectangle(out, (0, 0), (out.shape[1] - 1, out.shape[0] - 1), colour, 5)
    cv2.rectangle(out, (0, 0), (155, 34), colour, -1)
    cv2.putText(
        out, f"DRONE {drone_id}", (10, 24),
        cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 2, cv2.LINE_AA,
    )
    return out


def show_frame(image, window_name: str = WINDOW_NAME) -> bool:
    """Open the desktop window. False when this OpenCV build cannot show one."""
    import cv2

    cv2.imshow(window_name, image)
    cv2.waitKey(1)
    return True


def ros_image_to_bgr(msg):
    import numpy as np

    height = int(msg.height)
    width = int(msg.width)
    encoding = getattr(msg, "encoding", "") or ""
    frame = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if encoding == "bgr8":
        return frame.reshape((height, width, 3)).copy()
    if encoding == "rgb8":
        import cv2

        rgb = frame.reshape((height, width, 3))
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    raise RuntimeError(f"yolo_det_bridge: unsupported image encoding {encoding!r}")


def _detect(model, image, *, device: str) -> list[dict]:
    try:
        results = model.track(image, persist=True, verbose=False, imgsz=YOLO_IMGSZ, conf=0.25, device=device)
        return boxes_from_result(results[0]) if results else []
    except Exception as exc:
        print(f"yolo_det_bridge: track failed: {exc}", flush=True)
        return []


def _publish_boxes(sock, frame_id: int, boxes: list[dict],
                   width: int = 0, height: int = 0) -> int:
    frame_id += 1
    payload = frame_payload(
        frame_id, time.monotonic(), boxes,
        width=width or None, height=height or None,
    )
    sock.send_multipart([DETECTION_TOPIC, json.dumps(payload).encode("utf-8")])
    if boxes:
        names = ",".join(f"{b['class_id']}:{b['score']:.2f}" for b in boxes)
        print(f"yolo_det_bridge: frame {frame_id} {names}", flush=True)
    return frame_id


def _open_lock_sub():
    """Latest lock box from drone 1. Connect succeeds even if the system manager is down."""
    import zmq

    sock = zmq.Context.instance().socket(zmq.SUB)
    sock.connect(f"tcp://127.0.0.1:{LOCK_MARKER_PORT}")
    sock.setsockopt(zmq.SUBSCRIBE, LOCK_TOPIC)
    sock.setsockopt(zmq.RCVTIMEO, 0)
    return sock


def read_lock_box(sock, current):
    """Drain queued LOCK_MARKER messages. Keeps current when none arrived."""
    import zmq

    latest = current
    while True:
        try:
            parts = sock.recv_multipart(flags=zmq.NOBLOCK)
        except zmq.Again:
            break
        except zmq.ZMQError:
            break
        if len(parts) < 2:
            continue
        try:
            payload = json.loads(parts[1].decode("utf-8"))
        except (UnicodeError, json.JSONDecodeError):
            continue
        latest = lock_box_from_marker(payload)
    return latest


def _show(image, boxes: list[dict], drone_id: int = 1,
          window_name: str = WINDOW_NAME, lock_box=None) -> None:
    try:
        with _homing_guard:
            enabled = drone_id == 1 and bool(_homing_state["enabled"])
            lock = _homing_state["lock"] if enabled else None
            preview = compose_drone_preview(
                image, boxes, drone_id=drone_id,
                homing_enabled=enabled,
                lock=lock,
                trails=_homing_trails if enabled else None,
            )
        if drone_id == 1:
            draw_lock_crosshair(preview, lock_box)
        show_frame(preview, window_name)
    except Exception as exc:
        print(f"yolo_det_bridge: camera window failed: {exc}", flush=True)


def _open_pub():
    import zmq

    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUB)
    sock.bind(f"tcp://127.0.0.1:{DRONE1_DET_PORT}")
    return sock


def _detect_latest(model, sock, state, lock, stop, *, device: str, detect_hz: float) -> None:
    frame_id = 0
    seen = 0
    while not stop.is_set():
        started = time.monotonic()
        with lock:
            seq = state["seq"]
            snap = None if seq == seen or state["image"] is None else state["image"].copy()
        if snap is None:
            stop.wait(0.005)
            continue
        seen = seq
        boxes = _detect(model, snap, device=device)
        shape = getattr(snap, "shape", None)
        width = int(shape[1]) if shape is not None and len(shape) >= 2 else 0
        height = int(shape[0]) if shape is not None and len(shape) >= 2 else 0
        frame_id = _publish_boxes(sock, frame_id, boxes, width, height)
        with lock:
            state["boxes"] = boxes
        # Latest frame only; never queue catch-up detections or republish stale boxes.
        stop.wait(max(0.0, 1.0 / detect_hz - (time.monotonic() - started)))


def run_jpeg(url: str, weights_path: str, *, device: str, detect_hz: float,
             drone2_url: str = DRONE2_JPEG_URL) -> None:
    from ultralytics import YOLO

    print(
        f"yolo_det_bridge: waiting for drone 1 camera at {url}",
        flush=True,
    )
    image = None
    deadline = time.time() + 180
    while time.time() < deadline and image is None:
        image = fetch_jpeg(url)
        if image is None:
            time.sleep(0.5)
    if image is None:
        raise SystemExit(f"yolo_det_bridge: no camera JPEG from {url}")
    model = YOLO(weights_path)
    sock = _open_pub()
    print(
        f"yolo_det_bridge: window '{WINDOW_NAME}', weights={weights_path} "
        f"device={device}, detection <= {detect_hz:g} Hz, preview <= {PREVIEW_HZ} fps, "
        f"PUB {DETECTION_TOPIC.decode()} :{DRONE1_DET_PORT}",
        flush=True,
    )
    lock = threading.Lock()
    state = {"image": image, "seq": 1, "boxes": []}
    stop = threading.Event()
    _start_homing_listener(stop)
    lock_sock = _open_lock_sub()
    lock_box = None

    threading.Thread(target=_detect_latest, args=(model, sock, state, lock, stop),
                     kwargs=dict(device=device, detect_hz=detect_hz), name="yolo_det", daemon=True).start()
    try:
        while True:
            started = time.monotonic()
            # Drone 2 is painted even when drone 1's camera is dead. A 2 s wait
            # on port 5700 used to skip this window for the rest of the flight.
            drone2 = fetch_jpeg(drone2_url, timeout=0.1)
            if drone2 is not None:
                _show(drone2, [], 2, DRONE2_WINDOW_NAME)
            nxt = fetch_jpeg(url, timeout=0.1)
            if nxt is None:
                time.sleep(max(0.0, 1.0 / PREVIEW_HZ - (time.monotonic() - started)))
                continue
            with lock:
                state["image"] = nxt
                state["seq"] += 1
                boxes = list(state["boxes"])
            lock_box = read_lock_box(lock_sock, lock_box)
            _show(nxt, boxes, lock_box=lock_box)
            time.sleep(max(0.0, 1.0 / PREVIEW_HZ - (time.monotonic() - started)))
    finally:
        stop.set()


def run_ros(weights_path: str, *, device: str, detect_hz: float) -> None:
    import rospy
    from sensor_msgs.msg import Image
    from ultralytics import YOLO

    rospy.init_node("yolo_det_bridge_drone1", anonymous=True)
    model = YOLO(weights_path)
    latest: list = []

    def on_img(msg) -> None:
        try:
            latest[:] = [ros_image_to_bgr(msg)]
        except Exception as exc:
            rospy.logwarn_throttle(2.0, f"yolo_det_bridge: image convert failed: {exc}")

    rospy.Subscriber(DRONE1_IMAGE_TOPIC, Image, on_img, queue_size=1)
    sock = _open_pub()
    print(
        f"yolo_det_bridge: window '{WINDOW_NAME}', weights={weights_path} "
        f"device={device}, detection <= {detect_hz:g} Hz, preview <= {PREVIEW_HZ} fps, "
        f"SUB {DRONE1_IMAGE_TOPIC} PUB {DETECTION_TOPIC.decode()} :{DRONE1_DET_PORT}",
        flush=True,
    )
    lock = threading.Lock()
    state = {"image": None, "seq": 0, "boxes": []}
    stop = threading.Event()
    _start_homing_listener(stop)
    lock_sock = _open_lock_sub()
    lock_box = None

    threading.Thread(target=_detect_latest, args=(model, sock, state, lock, stop),
                     kwargs=dict(device=device, detect_hz=detect_hz), name="yolo_det", daemon=True).start()
    period = 1.0 / PREVIEW_HZ
    try:
        while not rospy.is_shutdown():
            if not latest:
                time.sleep(period)
                continue
            image = latest[0]
            with lock:
                state["image"] = image
                state["seq"] += 1
                boxes = list(state["boxes"])
            lock_box = read_lock_box(lock_sock, lock_box)
            _show(image, boxes, lock_box=lock_box)
            time.sleep(period)
    finally:
        stop.set()


def main() -> None:
    import argparse
    import sys

    parser = argparse.ArgumentParser(prog="yolo_det_bridge")
    parser.add_argument("--device", choices=("auto", "cpu", "cuda:0"),
                        default=os.environ.get("CATSWARM_YOLO_DEVICE", "auto"))
    parser.add_argument("--detect-hz", type=positive_hz,
                        default=os.environ.get("CATSWARM_YOLO_HZ", "10"))
    parser.add_argument(
        "--jpeg-url",
        default=DRONE1_JPEG_URL,
        help="Drone 1 color preview (vio_cam_tcp). This is the host-side default.",
    )
    parser.add_argument(
        "--drone2-jpeg-url",
        default=DRONE2_JPEG_URL,
        help="Drone 2 color preview shown in a second desktop window.",
    )
    parser.add_argument(
        "--weights",
        default=None,
        help=f"Ultralytics .pt (default: {DEFAULT_YOLO_WEIGHTS.name}; aqaba_yolo11s.pt when built, else VisDrone).",
    )
    parser.add_argument(
        "--ros",
        action="store_true",
        help="Subscribe to /iris_1/vio_cam/image_raw instead of the JPEG preview.",
    )
    args = parser.parse_args()
    try:
        import cv2  # noqa: F401
        import torch
        from ultralytics import YOLO  # noqa: F401
    except ImportError as exc:
        print(
            "yolo_det_bridge: cannot start "
            f"({exc}). Install opencv-python and ultralytics where torch already is "
            "(the host, not the PX4 container).",
            file=sys.stderr,
        )
        raise SystemExit(1) from exc
    try:
        device = resolve_device(args.device, torch.cuda.is_available())
    except ValueError as exc:
        parser.error(str(exc))
    torch.set_num_threads(1)
    if args.device == "auto" and device == "cpu":
        print("yolo_det_bridge: CUDA unavailable; using CPU (setup_yolo_gpu.sh enables GPU)", flush=True)
    print(f"yolo_det_bridge: Python={sys.executable}, torch={torch.__version__}, device={device}", flush=True)
    weights_path = resolve_yolo_weights(args.weights)
    if args.ros:
        run_ros(weights_path, device=device, detect_hz=args.detect_hz)
    else:
        run_jpeg(
            args.jpeg_url, weights_path, device=device, detect_hz=args.detect_hz,
            drone2_url=args.drone2_jpeg_url,
        )


if __name__ == "__main__":
    main()
