"""Checks of the omega translator and the live IMU. Run: .venv/bin/python runtime_host/omega/test_translate.py"""

import copy
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from flight.rig_common import ImuSampler  # noqa: E402
from pipeline.common.config import PROJECT_ROOT, load_config  # noqa: E402
from runtime_host.omega.isaac import to_isaac  # noqa: E402
from runtime_host.omega.route import Goals, build_route, sample_route  # noqa: E402
from runtime_host.omega.translate import APPLIED, CONVERTED, NOT_SIM, UNSUPPORTED, leaves, translate  # noqa: E402

BASE = load_config(PROJECT_ROOT / "config" / "flight.yaml")
TEST = {"scenario": "t", "settings": {"lockstep_hz": 30}}


def camera(y):
    return {"position": {"x": 0.15, "y": y, "z": -0.25},
            "capture_settings": [{"image_type": 0, "width": 640, "height": 480, "fov_degrees": 90 - 1e-9,
                                  "fisheye_sync_capture_fps": 30, "fisheye_rolling_shutter_readout_ms": 0.0}]}


SCENARIO = {
    "schema": "mns.scenario.v1",
    "vehicles": [{
        "start": {"x": 417, "y": -921, "z": -21.0, "yaw": 90},
        "cameras": {"front": camera(0), "front_right": camera(0.12)},
        "imu": {"turn_on_bias": {"enabled": True, "gyro_deg_s": 0.5, "accel_mg": 10.0}},
        "sensors": {"gps": True, "imu": {
            "generate_noise": True, "angular_random_walk": 0.5833168720667885, "velocity_random_walk": 0.2039432425955857,
            "gyro_bias_stability": 4.612221281343308, "gyro_bias_stability_tau": 500,
            "accel_bias_stability": 28.84192996330236, "accel_bias_stability_tau": 800}}}],
    "missions": [{"type": "waypoints", "points": [[0, 0, 5], [-10, 0, 5]], "timeout_s": 120}],
    "brand_new_block": {"surprise": 1},
}


def run(scenario=SCENARIO, test=TEST):
    return to_isaac(*translate(scenario, test), BASE, "sg_tampines_osm", (-60.0, -190.0))


def refused(edit) -> bool:
    s, t = copy.deepcopy(SCENARIO), dict(TEST)
    edit(s, t)
    try:
        run(s, t)
    except ValueError:
        return True
    return False


# The simulator-independent half: no Isaac config layout in it, and no verdict on what a simulator can do.
flight, values, done = translate(SCENARIO, TEST)
assert set(flight) == {"start_yaw_deg", "cameras", "imu", "sensors", "mission"}
assert not {"rig", "environments", "pegasus", "start", "seed"} & {k for p in leaves(flight) for k in p.split(".")}
assert {status for status, _ in done.values()} <= {CONVERTED, NOT_SIM}

cfg, report = run()
assert set(report) == set(leaves({"test": TEST})) | set(leaves(SCENARIO))            # every field accounted for
assert report["brand_new_block.surprise"][1] == UNSUPPORTED                         # unknown fields are never silent
assert report["vehicles[0].cameras.front.position.z"][1] == CONVERTED
shutter = "vehicles[0].cameras.front.capture_settings[0].fisheye_rolling_shutter_readout_ms"
assert report[shutter][1] == APPLIED
assert cfg["start"] == {"xy": [-60.0, -190.0], "yaw_deg": 0.0}                       # NED 90 = east = ENU 0
assert cfg["rig"]["offsets_flu_m"]["front_right"] == [0.15, -0.12, 0.25]             # right and up of the body
assert math.isclose(cfg["rig"]["fx"], 320.0, rel_tol=1e-6)
# The omega's IMU is ClosedVINS' Kalibr IMU written in AirSim's units; converting back must give its round numbers.
for key, want in {"gyro_noise_density": 1.6968e-4, "accel_noise_density": 2.0e-3, "gyro_random_walk": 1.0e-6,
                  "accel_random_walk": 1.0e-5}.items():
    assert math.isclose(cfg["imu"][key], want, rel_tol=1e-4), (key, cfg["imu"][key])
assert BASE["rig"]["cameras"].keys() >= {"cam0_front"}                                # the base config is not modified

assert refused(lambda s, t: s["vehicles"].append(s["vehicles"][0]))
assert refused(lambda s, t: s["vehicles"][0]["cameras"]["front"]["capture_settings"][0].update(fov_degrees=170))
assert refused(lambda s, t: s["vehicles"][0]["cameras"]["front"]["capture_settings"][0].update(width=1280))
assert refused(lambda s, t: t.update(variants=[{"id": "gusts"}]))

# IMU: a body yawing at 0.5 rad/s while accelerating north at 2 m/s^2, sampled at 1 kHz / 3.
quiet = {**cfg["imu"], **{k: 0.0 for k in cfg["imu"] if k not in ("rate_hz", "seed")}}
imu, got = ImuSampler(quiet, 1000), []
for n in range(1, 1001):
    t = n / 1000
    row = imu.step(n, R.from_euler("z", 0.5 * t).as_quat(), [0.0, 2.0 * t, 0.0])
    if row is not None:
        got.append((t - imu.dt / 2, row))
assert len(got) == 332                                                                # 333 samples, the first primes it
for t, row in got:
    want = [0, 0, 0.5, *R.from_euler("z", 0.5 * t).inv().apply([0, 2, 9.81])]
    assert np.allclose(row, want, atol=1e-6), (t, row, want)

noisy = ImuSampler({**quiet, "gyro_noise_density": 1.6968e-4, "accel_noise_density": 2.0e-3}, 1000)
rows = np.array([r for n in range(1, 60001) if (r := noisy.step(n, [0, 0, 0, 1], [0, 0, 0])) is not None])
assert np.allclose(rows.std(0) / np.sqrt(1000 / 3), np.repeat([1.6968e-4, 2.0e-3], 3), rtol=0.03)
# Route: the vio-high-fast-box mission from a hover 10 cm off its first point, facing north.
POINTS = [[0, 0, 5], [-10, 0, 5], [-10, 6, 6], [-10, 12, 7], [0, 12, 7], [0, 0, 5]]
route = build_route([0.1, 0.0, 5.0], math.pi / 2, POINTS, 2.5)
legs = [math.dist(a, b) / 2.5 for a, b in zip(POINTS, POINTS[1:])]
assert math.isclose(route[-1][0], 0.5 + sum(legs) + 4 * 1.0)                           # 4 corners turn the nose
assert sample_route(route, 0.2)[2] == math.pi / 2                                     # no turn for a 10 cm nudge
p, vel, yaw = sample_route(route, 0.5 + 1.0 + 2.0)                                     # 2 s into the first leg, west
assert np.allclose(p, [-5, 0, 5]) and np.allclose(vel, [-2.5, 0, 0]) and math.isclose(abs(yaw), math.pi)
assert sample_route(route, 1e3) == ([0, 0, 5], [0.0, 0.0, 0.0], route[-1][2])
goals, t = Goals({"points_enu_m": POINTS, "reach_radius_m": 1.0}), 0.0
while not goals.update(t, sample_route(route, t)[0]):
    t += 0.03
    assert t < route[-1][0]
assert len(goals.reached_at) == 6 and t > route[-1][0] - 0.5                           # in order: start != finish
print("ok")
