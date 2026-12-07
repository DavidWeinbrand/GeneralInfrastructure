# Gazebo Harmonic backend (experimental)

Alternative to Gazebo Classic. Classic stays the default.

```bash
multidrone/harmonic/build_image.sh                         # once, ~30 min (PX4 compile)
./runSimNoeticMulti.sh --sim=harmonic --num=4              # or CATSWARM_SIM_BACKEND=harmonic
./runSimNoeticMulti.sh --kill                              # stops either backend
```

Same flags, ports, positions file and drone colours as Classic. Plan and status:
`docs/superpowers/plans/2026-11-12-gazebo-harmonic-backend.md`.

The default Harmonic drone is `x250_flow`: a half-scale PX4 x500 (about 246 mm
motor-to-motor diagonally) with the same GPS, IMU, barometer, magnetometer,
rangefinder, optical-flow and optional VIO camera sensors. Set
`VEHICLE_MODEL=x500_flow` inside the simulator container to use the original size.
Its default spawn height is 0.13 m so the small landing gear starts just above the
ground; explicit Z coordinates in a positions file are still used unchanged.

## Worlds

| `--world` | Harmonic |
|---|---|
| `empty` | PX4 `default.sdf` + area-scan cars (when `CATSWARM_YOLO_DET=1`) |
| `cylinders` | `default.sdf` + coloured cylinder markers |
| `static_cars` | `default.sdf` + 12 parked scan cars (no circling cars) |
| `urban` | Custom `urban_conflict.sdf`: heightmap terrain, ruins/bridges/stations, dusk lighting, crossroads; runtime props (vehicles, 8 civilians, 3 tanks, patrol loops); 4 traffic loops + 10 parked cars |
| `citysim`, real-area maps | **Not ported** — use `--sim=classic` |
| `aqaba` | Real-layout Aqaba reference district with textured buildings, modeled damage, six armed pickups, five armed figures and two parked cars (~407 × 399 m). Local/offline assets. [Sources, screenshots and measurements](worlds/aqaba_source/README.md) |
| `aqaba_small` | Lighter crop of `aqaba` around the drone spawn (~160 × 132 m, ~248k triangles vs ~561k): nearby buildings at half the storeys, roads, no civilian vehicles; 60 lightweight street props (lamps, benches, bins, utility cabinets, desert planters, delivery crates, pallets, storage drums, dumpsters and cable spools); an S-400 radar truck (mast up, CC-BY-NC) ~66 m west and ~18 m north of the spawn with an S-400 launcher (tubes raised, CC-BY-NC) parked ~16 m south-east of it; five fighters posted around the air defenses; three soldiers in tactical gear (CC-BY, decimated to ~21k triangles each) in the lot further south-west, plus three more soldiers ~6 m west of the drone spawn; sky dome, warm sun + sky fill light, shadows on (`CATSWARM_GZ_SHADOWS=0` turns them off). Drones spawn facing the air defenses (yaw toward the centre of the scene's `radars`) in the open lot east of the old `aqaba` spawn (full-map ENU 74.11, -14.73), which is this world's origin/home (29.5248921, 35.0087145). Rebuild from the bundled authored `layout_small.json` with `author_aqaba.py -- --world aqaba_small --layout …/layout_small.json`; see [authoring notes](worlds/aqaba_source/README.md#small-map-street-props) before re-cropping. |

Select **Harmonic → Aqaba reference district** in the CatSwarm GUI, or run
`./runSimNoeticMulti.sh --sim=harmonic --world=aqaba --num=4` from
`general_infrastructure/`. Default positions stay clear of obstacles; custom
positions and conflicting `PX4_HOME_*` overrides are checked before cleanup.

Spawn helpers: `spawn_gz.py` (cylinders, polygon, cars, `drive-circle` via gz services).

Set `CATSWARM_SPAWN_SCAN_POLYGON=1` to spawn the training polygon outline (same as Classic).

## Tuning

| Env | Default | Effect |
|---|---|---|
| `CATSWARM_GZ_SHADOWS` | `1` | Shadows on. Set `0` when a laptop GPU cannot hold real time |
| `CATSWARM_GZ_SENSOR_HZ` | `20` | Lidar/optical-flow render rate (Classic: 20). Use `10` when YOLO shares a weak GPU |
| `CATSWARM_COLLISION_FEEDBACK` | `0` | Short smoke puff and simulated drone removal on non-ground contact; also controlled live by the GUI |
| `CATSWARM_YOLO_DET`, `CATSWARM_VIO_CAM`, `CATSWARM_VIO_PITCH` | as Classic | Camera on drone 1 + host YOLO window |
| `HEADLESS=1` | unset | No Gazebo GUI |

## Collision Feedback

The GUI's **Collision explosion** switch defaults off and can change while Harmonic runs. CLI equivalent at launch: `CATSWARM_COLLISION_FEEDBACK=1 ./runSimNoeticMulti.sh --sim=harmonic --num=4`.

`collision_feedback.py` adds the Contact, ParticleEmitter, and ApplyLinkWrench systems to a temporary copy of the world. `gen_model.py` adds contact sensors to links with collision geometry. The worker reads `/tmp/catswarm_collision_feedback.enabled` inside the container and, on contact, replaces the drone with:

- **Explosion** (`catswarm_explosion_<drone>`, visual only, ~0.6 m off the hit surface): white-hot flash, rising fireball and flame jets, sparks, a fast horizontal blast-wave ring plus dome, then dark smoke that only appears once the fire fades and rises for ~7 s.
- **Debris** (`catswarm_debris_<drone>`, real physics): body plate, arms, motors, blades, battery, and chunks, launched up and out by one-step ApplyLinkWrench impulses sized from the world's physics step. Burning pieces trail smoke.

Both models are removed after ~11 s / ~14 s. Ground/terrain, contacts within or between drones, and contacts with `catswarm_*` effect models (so debris cannot destroy other drones) are ignored. Debris pieces are light and may nudge nearby objects; nothing else is destroyed. Textures and colour-over-life gradients are generated locally under `/tmp/catswarm_collision_fx`; no download or image rebuild is needed. Ogre2 ignores `color_start/color_end`, so colours come from `color_range_image`.

Contacts are received in a child process: in gz-transport Python, a live subscription callback in the same process stalls blocking service requests.

The drone remains absent until a simulation restart; PX4 and host adapters are not stopped. Turning the switch off only prevents subsequent effects. An existing simulation must be restarted once to load the new world systems and sensors. Worker log: `/tmp/collision_feedback.log` inside the container.

Focused tests from the checkout root:

```bash
python3 -m unittest discover -s general_infrastructure/multidrone/tests -p test_collision_feedback.py -v
docker run --rm --env CATSWARM_TEST_GZ=1 --env GZ_IP=127.0.0.1 --entrypoint python3 \
	--volume "$PWD/general_infrastructure:/catswarm:ro" \
	px4-harmonic-sim:latest -m unittest discover -s /catswarm/multidrone/tests -p test_collision_feedback.py -v
```

## Classic parity (spot-check, same machine)

| Item | Classic | Harmonic |
|---|---|---|
| Offboard MAVLink | `14540+N` | same |
| VIO IMU | `14680+N` → `14640+N` | same |
| JPEG / SVOF preview | `5700+(id-1)` / `5600+(id-1)` | same (`vio_cam_tcp_gz.py`) |
| Boot streams | `.post` parity test | `airframes/4001_gz_x500.post` |
| GUI ready marker | `Starting gazebo client` | same |

Known gap: PX4 optical-flow on the plain grey plane reports quality 0 (needs texture; Classic mockup uses velocity).
