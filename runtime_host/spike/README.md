# Live flight check on a fresh machine

PX4 flies an Isaac Sim drone live, with four fisheyes rendered during the flight. One case takes about 25 minutes.

## Needs

- An NVIDIA GPU with ray tracing. The check used 5.8 GB of GPU memory on an RTX 5080.
- Docker with the NVIDIA container toolkit, and about 60 GB of free disk (the Isaac Sim image is a 10.7 GB download).
- Internet: the level loads its trees, sky and road materials from NVIDIA's asset server.
- `docker login` for `dhdevspace/auto_mns` (the PX4 image) and `ghcr.io/dinohub` (the ROS 2 listener).
- Host Python with PyYAML.

## Set up

```bash
git clone https://github.com/PegasusSimulator/PegasusSimulator third_party/pegasus
git -C third_party/pegasus fetch origin pull/144/head:pr144
git -C third_party/pegasus checkout fcb99c0
docker pull nvcr.io/nvidia/isaac-sim:6.0.1
```

Put the built level at `build/envs/sg_tampines_osm/`. Without it the script builds one from today's OpenStreetMap data, which may differ.

## Fly

```bash
CASES=px4_c4 runtime_host/spike/run_spike.sh sg_tampines_osm px4 120
```

The first start compiles shaders and shows little output for about five minutes.

## Fly a TEVV omega

Translate one test, then fly it. `report.md` beside the config says what became of every omega field.

```bash
python3 runtime_host/omega/translate.py <omega folder> --scenario vio-high-fast-box --env sg_tampines_osm --start=-60,-190
CASES=px4_c4 CONFIG=build/omega/vio-high-fast-box/vio-high-fast-box.yaml runtime_host/spike/run_spike.sh sg_tampines_osm px4 120
```

PX4 only. Results get an `_omega` suffix; `mission` in the `spike_…` file counts the points reached on ground truth.
Subscribe to `/imu/data` with a queue of 50 or more: it arrives in bursts of about 11 samples per camera frame.

## Read the result

| File in `build/spike/` | Good |
|---|---|
| `commander_px4_c4.json` | `"ok": true` (took off, hovered, landed, disarmed) |
| `spike_sg_tampines_osm_px4_c4.json` | `"steps_ok": true`; compare `update_ms_mean` with 299.7 and `rtf` with 0.109 (RTX 5080, 6 Nov) |
| `interop.txt` | `/clock`, `/imu/data`, `/ground_truth/odom` and four cameras listed |

`gate.pass` depends on GPU speed. A slower GPU can fail it while the flight itself is fine.
