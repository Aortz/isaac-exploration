"""Isaac Sim's side of the omega translator: the config live_loop.py reads, and what Isaac does with each field."""

from __future__ import annotations

import copy

from runtime_host.omega.translate import APPLIED, REPLACED, UNSUPPORTED, match_rule

LEVEL_SKY = (UNSUPPORTED, "the level keeps its own sun and sky")
NO_WAIT = (UNSUPPORTED, "the loop does not wait for the estimator's acknowledgement")
NO_WEATHER = (UNSUPPORTED, "no weather in the live loop")
NOISE_FREE = (UNSUPPORTED, "images are noise-free")
SHUTTER = "fisheye_rolling_shutter_readout_ms"
CAPTURE = "vehicles.cameras.*.capture_settings"

# By path prefix (see match_rule).
RULES = {
    "test.settings.time_of_day": LEVEL_SKY,
    "test.settings.lockstep_hz": NO_WAIT,
    "test.settings.fisheye_hz": (UNSUPPORTED, "the cameras' own rate in the scenario is used"),
    "environment.id": (REPLACED, "an Unreal level pack; replaced by the Isaac level given with --env"),
    "environment.version": (REPLACED, "see environment.id"),
    "environment.artifact_digest": (REPLACED, "see environment.id"),
    "environment.time_of_day": LEVEL_SKY,
    "environment.weather": NO_WEATHER,
    "conditions.weather": NO_WEATHER,
    "conditions.render": (UNSUPPORTED, "Unreal renderer setting"),
    "asset_packs": (UNSUPPORTED, "Unreal asset pack; the drone is the Pegasus vehicle of config/flight.yaml"),
    "random_spawns": (UNSUPPORTED, "Unreal assets"),
    "zones": (UNSUPPORTED, "in the omega level's coordinates"),
    "extensions.mns.faults": (UNSUPPORTED, "no camera faults in the live loop"),
    "extensions.mns.dynamic_obstacles": (UNSUPPORTED, "Unreal pawns, in the omega level's coordinates"),
    "extensions.mns.degradation": (UNSUPPORTED, "Unreal post-process volumes, in the omega level's coordinates"),
    "missions.type": (APPLIED, "flown by commander.py in PX4 OFFBOARD mode, timed like TEVV's follower"),
    "missions.points": (APPLIED, "metres from the ground under the start"),
    "missions.speed_mps": (APPLIED, "speed along each leg, with a 1 s turn at corners"),
    "missions.reach_radius_m": (APPLIED, "judged on ground truth"),
    "missions.timeout_s": (APPLIED, "simulated seconds from the end of the take-off"),
    "vehicles.runtime_name": (UNSUPPORTED, "used in TEVV topic names; the live loop's topics have no drone name"),
    "vehicles.ros_domain_id": (UNSUPPORTED, "fixed in runtime_host/spike/compose.yml"),
    "vehicles.imu.vibration": (UNSUPPORTED, "no vibration in the live IMU"),
    "vehicles.imu.thermal": (UNSUPPORTED, "no thermal drift in the live IMU"),
    "vehicles.imu.turn_on_bias.enabled": (APPLIED, ""),
    "vehicles.sensors.imu.generate_noise": (APPLIED, ""),
    f"{CAPTURE}.width": (APPLIED, ""),
    f"{CAPTURE}.height": (APPLIED, ""),
    f"{CAPTURE}.image_type": (APPLIED, "RGB"),
    f"{CAPTURE}.fisheye_sync_capture_fps": (APPLIED, "one render per camera period"),
    f"{CAPTURE}.fisheye_lockstep": NO_WAIT,
    f"{CAPTURE}.fisheye_sensor_noise": NOISE_FREE,
    f"{CAPTURE}.fisheye_sensor_full_well_electrons": NOISE_FREE,
    f"{CAPTURE}.fisheye_sensor_read_noise_electrons": NOISE_FREE,
    f"{CAPTURE}.fisheye_sensor_adc_bits": (UNSUPPORTED, "images are 8-bit, without added quantisation"),
    f"{CAPTURE}.fisheye_exposure_time_ms": (UNSUPPORTED, "no exposure blur"),
    f"{CAPTURE}.fisheye_auto_exposure_max_ev": (UNSUPPORTED, "Isaac's own exposure"),
    f"{CAPTURE}.lens_water": (UNSUPPORTED, "no rain on the lens"),
}


def rules_for(flight: dict, start: tuple[float, float]) -> dict:
    """RULES plus the outcomes that depend on this flight."""
    place = (REPLACED, f"a place in the omega's level; starts on the ground at {start} here")
    rules = {**RULES, **{f"vehicles.start.{axis}": place for axis in "xyz"}}
    rules["vehicles.sensors.imu.update_frequency"] = (
        REPLACED, f"AirSim ignores it and sends {flight['imu']['rate_hz']:.1f} Hz; so does the live loop")
    for key in ("gps", "barometer", "magnetometer"):
        rules[f"vehicles.sensors.{key}"] = (
            (APPLIED, "Pegasus' sensor, for the autopilot; its own noise model") if flight["sensors"].get(key) is True
            else (UNSUPPORTED, "Pegasus always simulates it, with its own settings"))
    for key in ("lidar", "gpu_lidar"):
        rules[f"vehicles.sensors.{key}"] = (APPLIED if flight["sensors"].get(key) is False else UNSUPPORTED, "no lidar")
    return rules


def to_isaac(flight: dict, values: dict, done: dict, base: dict, env: str,
             start: tuple[float, float]) -> tuple[dict, dict]:
    """translate()'s result -> (config/flight.yaml for this test, {field path: (omega value, status, note)})."""
    cfg = copy.deepcopy(base)
    cfg["environments"] = {env: base["environments"][env]}
    cfg["flights"] = {}
    cfg["start"] = {"xy": [float(s) for s in start], "yaw_deg": flight["start_yaw_deg"]}
    cams = flight["cameras"]
    cfg["rig"] = {
        "camera_hz": base["rig"]["camera_hz"] if cams["rate_hz"] is None else cams["rate_hz"],
        "depth": base["rig"]["depth"], "model": "pinhole", "width": cams["width"], "height": cams["height"],
        "fx": cams["focal_px"], "fy": cams["focal_px"], "k": [0.0] * 5,
        "cameras": {n: [m["yaw_left_deg"], m["pitch_down_deg"]] for n, m in cams["mounts"].items()},
        "offsets_flu_m": {n: m["offset_flu_m"] for n, m in cams["mounts"].items()}}
    # The IMU published on ROS 2; the autopilot keeps Pegasus' own.
    cfg["imu"] = {**flight["imu"], "seed": base["imu"]["seed"]}
    cfg["mission"] = flight["mission"]

    rules = rules_for(flight, start)
    for path in (p for p in values if p.endswith(SHUTTER)):     # the one rule that depends on each camera's value
        done = {**done, path: (UNSUPPORTED, "global shutter only") if values[path] else (APPLIED, "global shutter")}
    report = {p: (value, *(done.get(p) or match_rule(rules, p) or (UNSUPPORTED, "no rule for this field")))
              for p, value in values.items()}
    return cfg, report
