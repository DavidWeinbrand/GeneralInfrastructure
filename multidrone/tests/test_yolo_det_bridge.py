"""YOLO bridge payload shape. Does not load a model or ROS."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from yolo_det_bridge import (  # noqa: E402
    DRONE1_DET_PORT,
    DRONE1_IMAGE_TOPIC,
    DRONE1_JPEG_URL,
    DRONE2_JPEG_URL,
    DRONE2_WINDOW_NAME,
    DRONE_PREVIEW_BGR,
    PREVIEW_HZ,
    WINDOW_NAME,
    YOLO_IMGSZ,
    YOLO_WEIGHTS,
    boxes_from_rows,
    frame_payload,
)
from yolo_config import AQABA_YOLO_WEIGHTS, HF_YOLO_REPO_ID  # noqa: E402


def test_project_default_yolo():
    assert HF_YOLO_REPO_ID == "dronefreak/visdrone-yolo11s"
    # The Aqaba fine-tune is the default when present; the stock VisDrone model otherwise.
    expected = "aqaba_yolo11s.pt" if AQABA_YOLO_WEIGHTS.is_file() else "visdrone_yolo11s.pt"
    assert YOLO_WEIGHTS.endswith(expected)
    assert DRONE1_IMAGE_TOPIC == "/iris_1/vio_cam/image_raw"
    assert DRONE1_JPEG_URL == "http://127.0.0.1:5700"
    assert DRONE2_JPEG_URL == "http://127.0.0.1:5701"
    assert DRONE1_DET_PORT == 7753
    assert WINDOW_NAME == "Drone 1 camera"
    assert DRONE2_WINDOW_NAME == "Drone 2 camera"
    assert DRONE_PREVIEW_BGR[1] != DRONE_PREVIEW_BGR[2]
    assert YOLO_IMGSZ == 640
    assert PREVIEW_HZ == 30


def test_frame_payload_is_detection_frame_v1():
    boxes = boxes_from_rows(
        xyxy=[[10.0, 20.0, 80.0, 100.0]],
        conf=[0.81],
        cls=[2],
        ids=[7],
        names={2: "car"},
    )
    payload = frame_payload(3, 1.5, boxes)
    assert payload["schema"] == "DetectionFrame_v1"
    assert payload["source"] == "yolo"
    assert payload["frame_id"] == 3
    box = payload["boxes"][0]
    assert box["class_id"] == "car"
    assert box["score"] == 0.81
    assert box["track_id"] == 7
    assert box["x1"] == 10.0
    assert box["y2"] == 100.0


def test_overhead_sun_points_straight_down():
    from spawn_scan_cars import overhead_sun_sdf

    text = overhead_sun_sdf()
    assert "type='directional'" in text
    assert "<direction>0 0 -1</direction>" not in text
    assert "<direction>0.12 0.05 -1</direction>" in text


def test_static_cars_world_fills_the_old_field():
    import math

    from spawn_scan_cars import STATIC_CAR_COUNT, STATIC_CAR_SEP_M, STATIC_CAR_SPAN_M, car_spawns

    cars = car_spawns(count=STATIC_CAR_COUNT, span=STATIC_CAR_SPAN_M, min_sep=STATIC_CAR_SEP_M)
    assert len(cars) == 12
    assert "ambulance" not in {c["kind"] for c in cars}
    assert max(c["x"] for c in cars) - min(c["x"] for c in cars) > 60
    for i, car in enumerate(cars):
        for other in cars[i + 1 :]:
            assert math.hypot(car["x"] - other["x"], car["y"] - other["y"]) >= STATIC_CAR_SEP_M


def test_default_field_has_no_parked_cars():
    from spawn_scan_cars import car_spawns

    assert car_spawns() == []


def test_requested_cars_miss_pads_and_the_loop():
    import math

    from spawn_scan_cars import (
        CIRCLE_CENTER_X,
        CIRCLE_CENTER_Y,
        CIRCLE_CLEAR_M,
        CIRCLE_RADIUS_M,
        PAD_CLEAR_M,
        PADS_XY,
        car_spawns,
    )

    cars = car_spawns(count=8)
    assert len(cars) == 8
    assert {c["kind"] for c in cars} == {"hatchback", "pickup"}
    for car in cars:
        for px, py in PADS_XY:
            assert math.hypot(car["x"] - px, car["y"] - py) >= PAD_CLEAR_M
        radial = math.hypot(car["x"] - CIRCLE_CENTER_X, car["y"] - CIRCLE_CENTER_Y)
        assert abs(radial - CIRCLE_RADIUS_M) >= CIRCLE_CLEAR_M


def test_circle_car_follows_the_loop():
    import math

    from spawn_scan_cars import (
        CIRCLE_CENTER_X,
        CIRCLE_CENTER_Y,
        CIRCLE_RADIUS_M,
        CIRCLE_SPEED_MPS,
        circle_pose,
    )

    x0, y0, _yaw0 = circle_pose(0.0)
    x1, y1, yaw1 = circle_pose(1.0)
    assert abs(math.hypot(x0 - CIRCLE_CENTER_X, y0 - CIRCLE_CENTER_Y) - CIRCLE_RADIUS_M) < 1e-6
    assert abs(math.hypot(x1 - CIRCLE_CENTER_X, y1 - CIRCLE_CENTER_Y) - CIRCLE_RADIUS_M) < 1e-6
    assert abs(math.hypot(x1 - x0, y1 - y0) - CIRCLE_SPEED_MPS) < 0.05
    assert abs(yaw1 - math.pi / 2) < 0.2
    from spawn_scan_cars import CIRCLE_LOOPS, circle_pose_of

    assert len(CIRCLE_LOOPS) == 3
    for loop in CIRCLE_LOOPS:
        x, y, _yaw = circle_pose_of(loop, 0.0)
        assert abs(math.hypot(x - loop["cx"], y - loop["cy"]) - loop["r"]) < 1e-6
        for px, py in ((0.0, 0.0), (0.0, 3.0), (0.0, 6.0), (0.0, 9.0)):
            assert math.hypot(loop["cx"] - px, loop["cy"] - py) > loop["r"] + 4.0


def test_missing_track_id_is_omitted():
    boxes = boxes_from_rows(
        xyxy=[[0, 0, 4, 4]],
        conf=[0.5],
        cls=[0],
        ids=None,
        names={0: "person"},
    )
    assert "track_id" not in boxes[0]
    assert boxes[0]["class_id"] == "person"


def test_device_selection_and_unavailable_explicit_cuda():
    import pytest
    from yolo_det_bridge import resolve_device

    assert resolve_device("auto", True) == "cuda:0"
    assert resolve_device("auto", False) == "cpu"
    assert resolve_device("cpu", True) == "cpu"
    assert resolve_device("cuda:0", True) == "cuda:0"
    with pytest.raises(ValueError, match="CUDA"):
        resolve_device("cuda:0", False)
    with pytest.raises(ValueError, match="device"):
        resolve_device("invalid", True)


def test_detection_rate_must_be_positive_and_finite():
    import pytest
    from yolo_det_bridge import positive_hz

    assert positive_hz("10") == 10
    for raw in ("0", "-1", "nan", "inf", "broken", "1e-10", "1e-320"):
        with pytest.raises(ValueError):
            positive_hz(raw)


def test_detector_passes_selected_device_to_ultralytics():
    from yolo_det_bridge import _detect

    seen = []
    class Model:
        def track(self, image, **kwargs):
            seen.append(kwargs)
            return []
    assert _detect(Model(), object(), device="cuda:0") == []
    assert seen[0]["device"] == "cuda:0"
    assert seen[0]["persist"] is True
    assert seen[0]["imgsz"] == 640


def test_latest_frame_detector_caps_new_publications_without_republishing_stale_frames(monkeypatch):
    import threading
    import yolo_det_bridge as bridge

    clock = [0.]
    starts = []
    state = {"image": type("Image", (), {"copy": lambda self: self})(), "seq": 1, "boxes": []}
    class Stop:
        stopped = False
        def is_set(self):
            return self.stopped
        def wait(self, seconds):
            clock[0] += seconds
            if len(starts) >= 3:
                self.stopped = True
    def detect(model, image, *, device):
        starts.append(clock[0])
        clock[0] += .03
        assert device == "cuda:0"
        return []
    publications = []
    def publish(sock, frame_id, boxes, width=0, height=0):
        publications.append(frame_id)
        state["seq"] += 1
        return frame_id + 1
    monkeypatch.setattr(bridge.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(bridge, "_detect", detect)
    monkeypatch.setattr(bridge, "_publish_boxes", publish)
    bridge._detect_latest(object(), object(), state, threading.Lock(), Stop(), device="cuda:0", detect_hz=10.)
    import pytest
    assert starts == pytest.approx([0., .1, .2])
    assert publications == [0, 1, 2]

    # An unchanged seq must never get another freshly timestamped detection.
    class IdleStop:
        stopped = False
        waits = 0
        def is_set(self):
            return self.stopped
        def wait(self, seconds):
            self.waits += 1
            self.stopped = self.waits >= 3
    state["seq"] = 17
    starts.clear()
    publications.clear()
    def publish_once(sock, frame_id, boxes, width=0, height=0):
        publications.append(frame_id)
        return frame_id + 1
    monkeypatch.setattr(bridge, "_publish_boxes", publish_once)
    bridge._detect_latest(object(), object(), state, threading.Lock(), IdleStop(), device="cuda:0", detect_hz=10.)
    assert publications == [0]
    assert len(starts) == 1


def test_preview_style_marks_people_red_and_trucks_as_air_defense():
    from yolo_det_bridge import box_style

    assert box_style("pedestrian") == ("human", (0, 0, 230))
    assert box_style("people")[1] == box_style("person")[1] == (0, 0, 230)
    assert box_style("truck") == ("Air defense", (0, 220, 0))
    assert box_style("human") == ("Human", (0, 0, 230))
    assert box_style("air_defense_radar") == ("S400-Radar", (0, 220, 0))
    assert box_style("air_defense_launcher") == ("S400-Launcher", (0, 165, 255))


def test_preview_draws_only_air_defense_and_human_boxes():
    import numpy as np
    from yolo_det_bridge import draw_boxes

    def box(class_id, x):
        return {"class_id": class_id, "score": 0.9, "x1": x, "y1": 10, "x2": x + 20, "y2": 30}

    blank = np.zeros((64, 200, 3), dtype=np.uint8)
    assert not draw_boxes(blank, [box("pedestrian", 10), box("car", 50)]).any()
    for class_id in ("truck", "air_defense_radar", "air_defense_launcher", "human"):
        assert draw_boxes(blank, [box(class_id, 90)]).any()


def test_homing_mark_is_cyan_on_the_locked_box_only_while_the_flag_is_on():
    import numpy as np
    from yolo_det_bridge import HOMING_CYAN_BGR, compose_drone_preview

    image = np.zeros((100, 160, 3), dtype=np.uint8)
    boxes = [{
        "class_id": "air_defense_radar",
        "score": 0.91,
        "x1": 50.0,
        "y1": 40.0,
        "x2": 90.0,
        "y2": 80.0,
        "track_id": 4,
    }]
    lock = {
        "enabled": True,
        "tracker": "tracktrack",
        "track_id": 4,
        "box": {"xmin": 50 / 160, "ymin": 40 / 100, "xmax": 90 / 160, "ymax": 80 / 100},
        "predicted_center": {"x": 0.5, "y": 0.45},
    }
    cx = int(round(0.5 * (50 + 90)))
    cy = int(round(0.5 * (40 + 80)))

    def cyan_count(frame) -> int:
        b, g, r = HOMING_CYAN_BGR
        return int(np.count_nonzero(
            (np.abs(frame[:, :, 0].astype(int) - b) <= 30)
            & (np.abs(frame[:, :, 1].astype(int) - g) <= 30)
            & (np.abs(frame[:, :, 2].astype(int) - r) <= 30)
        ))

    on = compose_drone_preview(
        image, boxes, drone_id=1, homing_enabled=True, lock=lock, trails={},
    )
    aim = on[cy - 3:cy + 4, cx - 3:cx + 4]
    assert cyan_count(aim) > 0
    off = compose_drone_preview(
        image, boxes, drone_id=1, homing_enabled=False, lock=lock, trails={},
    )
    assert cyan_count(off) == 0
    drone2 = compose_drone_preview(
        image, boxes, drone_id=2, homing_enabled=True, lock=lock, trails={},
    )
    assert cyan_count(drone2) == 0


def test_lock_crosshair_is_red_at_the_locked_centre():
    import numpy as np
    from yolo_det_bridge import draw_lock_crosshair, lock_box_from_marker

    assert lock_box_from_marker({"locked": False}) is None
    assert lock_box_from_marker({"locked": True, "x1": 10, "y1": 20, "x2": 30, "y2": 40}) == (10.0, 20.0, 30.0, 40.0)
    assert lock_box_from_marker({"locked": True, "x1": float("nan"), "y1": 0, "x2": 1, "y2": 1}) is None

    image = np.zeros((64, 64, 3), dtype=np.uint8)
    draw_lock_crosshair(image, (10.0, 20.0, 30.0, 40.0))
    assert tuple(image[30, 20]) == (0, 0, 255)
    assert not image[0, 0].any()
