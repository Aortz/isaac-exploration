"""Translate one test of a TEVV omega (Test.yaml + scenarios/<id>.yaml) into an Isaac Sim flight config.

translate() here knows the omega and no simulator: it returns the flight in SI units and ROS axes, which any simulator
could take. isaac.py turns that into Isaac's config and says what Isaac does with each remaining field.

Writes two files to build/omega/<scenario>/:
  <scenario>.yaml  config/flight.yaml with this test's level, start, cameras, IMU and mission; live_loop.py --config
  report.md        every field of the test and what became of it. A field no rule knows is reported, never skipped.

  .venv/bin/python runtime_host/omega/translate.py ~/M-S-Simulation-Runtime-Stack/omegas/vio-mvp-xfs \\
      --scenario vio-high-fast-box --env sg_tampines_osm --start -60,-190

Frames: omega starts are AirSim NED and camera mounts FRD; the flight is ENU with an FLU body. Mission points are already
ENU metres from the ground under the start, so they carry over unchanged.
"""

from __future__ import annotations

import argparse
import math
import sys
from collections import Counter
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))
from pipeline.common.config import BUILD, load_config  # noqa: E402

APPLIED, CONVERTED, REPLACED = "applied", "converted", "replaced"
UNSUPPORTED, NOT_SIM = "not supported", "not for the simulator"
G = 9.80665
IMU_HZ = 1000.0 / 3.0     # AirSim makes one IMU sample per 3 ms physics step, whatever update_frequency says

# Fields whose outcome is the same in any simulator, by path prefix (see match_rule).
RULES = {
    "test.scenario": (NOT_SIM, "selects this scenario"),
    "test.purpose": (NOT_SIM, "description"),
    "test.repeats": (NOT_SIM, "the runner's job: this translates one flight"),
    "test.gates": (NOT_SIM, "pass limits for the judge; measured on the omega's own level, so re-measure them here"),
    "test.recording": (NOT_SIM, "what TEVV's recorder keeps"),
    "schema": (NOT_SIM, "document type"),
    "id": (NOT_SIM, "names the output"),
    "name": (NOT_SIM, "description"),
    "stack_name": (NOT_SIM, "TEVV stack name"),
    "runtime.features": (NOT_SIM, "TEVV containers; the live loop publishes ROS 2 itself"),
    "object_clutter": (NOT_SIM, "TEVV's scatter generator"),
    "missions.id": (NOT_SIM, "name"),
    "missions.drone": (NOT_SIM, "name"),
    "vehicles.id": (NOT_SIM, "name"),
    "vehicles.name": (NOT_SIM, "name"),
    "vehicles.observers": (NOT_SIM, "what the judge scores"),
    "vehicles.cameras.*.capture_settings.pinhole_shm_publish_enabled": (NOT_SIM, "AirSim's capture path"),
}


def leaves(node, path: str = "") -> dict:
    """Every value with its path; lists of mappings are indexed, other lists are one value."""
    if isinstance(node, dict) and node:
        items = [(f"{path}.{k}" if path else str(k), v) for k, v in node.items()]
    elif isinstance(node, list) and node and isinstance(node[0], dict):
        items = [(f"{path}[{i}]", v) for i, v in enumerate(node)]
    else:
        return {path: node}
    return {p: v for key, child in items for p, v in leaves(child, key).items()}


def match_rule(rules: dict, path: str) -> tuple[str, str] | None:
    """The rule with the longest matching prefix; list indices are dropped and a camera's name matches `*`."""
    parts = [p.split("[")[0] for p in path.split(".")]
    if parts[:2] == ["vehicles", "cameras"] and len(parts) > 2:
        parts[2] = "*"
    return next((rules[key] for n in range(len(parts), 0, -1) if (key := ".".join(parts[:n])) in rules), None)


def imu_noise(imu: dict) -> dict:
    """AirSim's IMU terms -> continuous-time SI densities and bias random walks (Kalibr's convention).

    AirSim drives each bias with stability / sqrt(tau), so the pair becomes one random walk.
    """
    deg = math.pi / 180.0
    return {
        "gyro_noise_density": imu.get("angular_random_walk", 0.0) * deg / 60.0,                # deg/sqrt(h)
        "accel_noise_density": imu.get("velocity_random_walk", 0.0) * 1e-3 * G,                # mg/sqrt(Hz)
        "gyro_random_walk": imu.get("gyro_bias_stability", 0.0) * deg / 3600.0             # deg/h
        / math.sqrt(imu.get("gyro_bias_stability_tau", 1.0)),
        "accel_random_walk": imu.get("accel_bias_stability", 0.0) * 1e-6 * G                   # ug
        / math.sqrt(imu.get("accel_bias_stability_tau", 1.0)),
    }


def translate(scenario: dict, test: dict) -> tuple[dict, dict, dict]:
    """Returns (flight, {field path: omega value}, {field path: (status, note)}).

    The last holds only the outcomes that don't depend on the simulator; the simulator's side settles the rest.
    """
    if scenario.get("schema") != "mns.scenario.v1":
        raise ValueError(f"expected schema mns.scenario.v1, got {scenario.get('schema')!r}")
    if scenario.get("includes"):
        raise ValueError("scenario is split over `includes`; merge it into one file first")
    for key in ("vehicles", "missions"):
        if len(scenario.get(key) or []) != 1:
            raise ValueError(f"expected exactly one entry in {key}; the live loop flies one drone")
    for key in ("variants", "override", "sweep"):
        if test.get(key):
            raise ValueError(f"the test changes its scenario through `{key}`, which is not translated")

    values = {**leaves({"test": test}), **leaves(scenario)}
    done = {p: rule for p in values if (rule := match_rule(RULES, p))}
    veh, v = scenario["vehicles"][0], "vehicles[0]"

    # Heading: NED clockwise from north -> ENU counter-clockwise from east. The place belongs to the omega's level.
    yaw = (90.0 - float(veh["start"].get("yaw", 0.0)) + 180.0) % 360.0 - 180.0
    done[f"{v}.start.yaw"] = (CONVERTED, f"NED to ENU: {yaw:g} deg from east")

    # Cameras: one pinhole model shared by the rig, mounts FRD -> FLU.
    shared, mounts = None, {}
    for name, cam in veh["cameras"].items():
        c, caps = f"{v}.cameras.{name}", cam["capture_settings"]
        if isinstance(caps, list) and len(caps) != 1:
            raise ValueError(f"camera {name}: expected one capture, got {len(caps)}")
        cap, cp = (caps[0], f"{c}.capture_settings[0]") if isinstance(caps, list) else (caps, f"{c}.capture_settings")
        fov = float(cap["fov_degrees"])
        if fov >= 90.0 or cap.get("image_type", 0) != 0:
            raise ValueError(f"camera {name}: only RGB pinholes under 90 deg are translated (fov {fov:g})")
        width = int(cap["width"])
        lens = {"width": width, "height": int(cap["height"]), "focal_px": width / 2 / math.tan(math.radians(fov) / 2),
                "rate_hz": float(cap["fisheye_sync_capture_fps"]) if "fisheye_sync_capture_fps" in cap else None}
        if shared not in (None, lens):
            raise ValueError(f"camera {name} differs from the others in size, field of view or rate; the rig has one model")
        shared = lens
        rot = cam.get("rotation") or {}
        if rot.get("roll"):
            raise ValueError(f"camera {name}: a rolled mount is not supported")
        pos = {"x": 0.25, "y": 0.0, "z": -0.5, **(cam.get("position") or {})}            # the omega's defaults
        offset = [float(pos["x"]), 0.0 - float(pos["y"]), 0.0 - float(pos["z"])]
        mounts[name] = {"offset_flu_m": offset, "yaw_left_deg": 0.0 - float(rot.get("yaw", 0.0)),
                        "pitch_down_deg": 0.0 - float(rot.get("pitch", 0.0))}
        done |= {f"{c}.position.{axis}": (CONVERTED, f"FRD to FLU: mount at {offset} m") for axis in pos}
        done |= {f"{c}.rotation.{axis}": (CONVERTED, "to the rig's [yaw left, pitch down]") for axis in rot}
        done[f"{cp}.fov_degrees"] = (CONVERTED, f"fx = fy = {lens['focal_px']:.2f} px")

    # IMU.
    sensors = veh.get("sensors") or {}
    if not isinstance(sensors, dict):
        raise ValueError("`sensors: true/false` is not translated; list the sensors")
    imu = sensors.get("imu")
    imu = imu if isinstance(imu, dict) else {}
    noisy = bool(imu.get("generate_noise", False))
    noise = imu_noise(imu if noisy else {})
    why = "{:.4g} {}" if noisy else "generate_noise is off"
    for keys, out, unit in ((("angular_random_walk",), "gyro_noise_density", "rad/s/sqrt(Hz)"),
                            (("velocity_random_walk",), "accel_noise_density", "m/s^2/sqrt(Hz)"),
                            (("gyro_bias_stability", "gyro_bias_stability_tau"), "gyro_random_walk", "rad/s^2/sqrt(Hz)"),
                            (("accel_bias_stability", "accel_bias_stability_tau"), "accel_random_walk", "m/s^3/sqrt(Hz)")):
        done |= {f"{v}.sensors.imu.{k}": (CONVERTED, f"{out} " + why.format(noise[out], unit)) for k in keys}
    tob = (veh.get("imu") or {}).get("turn_on_bias") or {}
    on = bool(tob.get("enabled"))
    turn_on = {"gyro_turn_on_sigma": math.radians(float(tob.get("gyro_deg_s", 0.0))) if on else 0.0,
               "accel_turn_on_sigma": float(tob.get("accel_mg", 0.0)) * 1e-3 * G if on else 0.0}
    t = f"{v}.imu.turn_on_bias"
    done |= {f"{t}.gyro_deg_s": (CONVERTED, f"{turn_on['gyro_turn_on_sigma']:.4g} rad/s, one draw per run"),
             f"{t}.accel_mg": (CONVERTED, f"{turn_on['accel_turn_on_sigma']:.4g} m/s^2, one draw per run")}

    mission = scenario["missions"][0]
    if mission["type"] != "waypoints":
        raise ValueError(f"mission type {mission['type']!r} is not translated")

    flight = {
        "start_yaw_deg": yaw,
        "cameras": {**shared, "mounts": mounts},
        "imu": {"rate_hz": IMU_HZ, **noise, **turn_on},
        "sensors": {k: s for k, s in sensors.items() if k != "imu"},
        "mission": {"points_enu_m": mission["points"], "speed_mps": float(mission.get("speed_mps", 1.0)),
                    "reach_radius_m": float(mission.get("reach_radius_m", 1.0)), "timeout_s": float(mission["timeout_s"])},
    }
    return flight, values, {p: rule for p, rule in done.items() if p in values}


def render_report(title: str, report: dict) -> str:
    counts = Counter(status for _, status, _ in report.values())
    cell = lambda x: str(x).replace("\n", " ").replace("|", "\\|")   # noqa: E731
    lines = [f"# {title}", "", ", ".join(f"{counts[k]} {k}" for k in (APPLIED, CONVERTED, REPLACED, UNSUPPORTED, NOT_SIM)), ""]
    for status in (UNSUPPORTED, REPLACED, CONVERTED, APPLIED, NOT_SIM):
        group = [(p, val, note) for p, (val, st, note) in report.items() if st == status]
        if group:
            lines += [f"## {status.capitalize()}", "", "| Field | Omega value | In Isaac Sim |", "|---|---|---|",
                      *(f"| `{p}` | {cell(val)} | {cell(note)} |" for p, val, note in group), ""]
    return "\n".join(lines)


def main() -> None:
    import yaml

    from runtime_host.omega.isaac import to_isaac

    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("omega", type=Path, help="omega folder (Test.yaml + scenarios/)")
    ap.add_argument("--scenario", required=True)
    ap.add_argument("--env", required=True, help="Isaac level: a config/flight.yaml environments: entry")
    ap.add_argument("--start", required=True, help="x,y on the level's ground (ENU m); use --start=-60,-190 if negative")
    ap.add_argument("--config", default=str(PROJECT_ROOT / "config" / "flight.yaml"))
    args = ap.parse_args()

    tests = [t for t in yaml.safe_load((args.omega / "Test.yaml").read_text())["tests"] if t["scenario"] == args.scenario]
    if len(tests) != 1:
        raise SystemExit(f"{args.omega}/Test.yaml has {len(tests)} tests of {args.scenario}; expected one")
    base = load_config(args.config)
    if args.env not in base["environments"]:
        raise SystemExit(f"no environment {args.env!r} in {args.config}")
    x, y = (float(p) for p in args.start.split(","))
    scenario = yaml.safe_load((args.omega / "scenarios" / f"{args.scenario}.yaml").read_text())
    try:
        cfg, report = to_isaac(*translate(scenario, tests[0]), base, args.env, (x, y))
    except ValueError as e:
        raise SystemExit(f"{args.scenario}: {e}") from None

    out = BUILD / "omega" / args.scenario
    out.mkdir(parents=True, exist_ok=True)
    (out / f"{args.scenario}.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
    (out / "report.md").write_text(render_report(f"{args.omega.name} / {args.scenario} on {args.env}", report))
    print(out / f"{args.scenario}.yaml")
    print(out / "report.md")
    print(dict(Counter(status for _, status, _ in report.values())))


if __name__ == "__main__":
    main()
