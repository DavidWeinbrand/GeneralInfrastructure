# YOLO training on the Aqaba assets

Fine-tunes the stock VisDrone YOLO11s (`../weights/visdrone_yolo11s.pt`) on
synthetic, auto-labelled frames rendered from the `aqaba_small` Gazebo world.

| id | class | Gazebo models |
|---|---|---|
| 0 | `air_defense_radar` | `aqaba_s400` |
| 1 | `air_defense_launcher` | `aqaba_s400_launcher` |
| 2 | `human` | `aqaba_soldier` + `aqaba_fighter` ("terrorist") merged |

There is no `car` class. A model trained here does not detect cars.

## 1. Render the dataset

```bash
./run_datagen.sh                          # 1000 scenes x 4 shots -> ~/.local/share/catswarm/yolo_dataset
./run_datagen.sh --scenes 1500 --shots 4  # what the current model (v3) used
```

- Runs headless in the `px4-harmonic-sim` image on its own `GZ_PARTITION`. It
  will not interfere with a live sim's topics, but they share the GPU.
- Each scene drops a random subset of the assets on open ground (clear of
  building footprints in `aqaba_small_scene.json`) and randomises the sun. About
  10% of scenes are empty negatives.
- The camera matches drone 1's `vio_cam` (640×640, 60° HFOV). It flies 8–45 m
  up, from nadir to 45° oblique. `--low-share` (default 0.2) puts that share of
  shots 0.15–8 m up, which covers the pad, takeoff and landing. Without these
  shots, close-up sand at 0.6–2 m was called a frame-filling launcher.
- `--tag NAME` prefixes file names, so a top-up run adds to an existing dataset.
- Labels come from Gazebo's `boundingbox_camera` (visible 2D boxes, so occluded
  parts are excluded). Boxes under 3 px are dropped. The pictures come from a
  plain `camera` sensor on the same link, identical to the drone's `vio_cam`.
  Do not train on the bounding-box camera's own image topic: Gazebo draws the
  boxes into those pixels. The first models (v1/v2) did, and they learned "green
  rectangle = object". They scored 0.99 on their own renders and found nothing
  in the live camera.
- 60% of scenes render with shadows and 40% without (`--shadow-share`), because
  the live sim can run either way.
- Train/val are split by scene (every 10th scene goes to val), so
  near-duplicate shots never appear in both.

## 2. Train

```bash
~/.local/share/catswarm/yolo-cuda/bin/python train.py --name aqaba_v3   # 30 epochs, batch 16, ~2 min/epoch on the A1000 at full power
```

Runs are saved under `~/.local/share/catswarm/yolo_runs/aqaba/`. The best
checkpoint is copied to `../weights/aqaba_yolo11s.pt`.

## Check, and run unattended

```bash
~/.local/share/catswarm/yolo-cuda/bin/python check_model.py   # PASS/FAIL, exit 0/1
./after_training.sh        # wait for train.py, check, retrain up to 2x on FAIL, then suspend
./stay_awake_until_done.sh # only keep awake until train.py exits, then suspend
```

`check_model.py` uses `eval/` in this folder:
- a real drone 1 camera frame, which must show radar, launcher and at least 3 humans
- the same view re-rendered with exact labels (80% recall needed)
- 30 empty low-altitude frames, which must stay empty
- val mAP50 of at least 0.85

The broken v2 fails it (val mAP50 0.014 on clean images).

## 3. Use it in the sim

Start the sim as usual. The drone 1 preview draws the radar box in green, labelled `S400-Radar`, the launcher box in orange, labelled `S400-Launcher`, and `human` in red. A red cross marks the object drone 1 has locked.

Once `aqaba_yolo11s.pt` exists it is the default (`yolo_config.py`), so
`CATSWARM_YOLO_WEIGHTS` is only needed to pick another checkpoint.

The area-scan lock (S16) opens a track only for the classes in the SM config
key `trackClass`. The default is `air_defense_radar,air_defense_launcher`, so
`human` is drawn but never triggers homing. Rebuild `SystemManagerMain` for
that default to take effect.

## Limits

- Each class is a single 3D model, so the detector learns these exact meshes.
  It is meant for the sim and will not generalise to real imagery.
- The S-400 models are CC-BY-NC (see `../harmonic/worlds/aqaba_source/README.md`),
  so the trained weights are for non-commercial use only.
