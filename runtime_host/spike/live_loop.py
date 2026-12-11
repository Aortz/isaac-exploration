"""Phase 0 spike: a Pegasus Iris flown live by PX4 or ArduPilot SITL (another container), inside a collider
environment, with the 4-fisheye rig on the vehicle rendered at camera rate. Measures the plan's go/no-go gate:
real-time factor with cameras on, ms per camera frame, GPU memory, physics steps per render. With --ros2 it
also publishes /clock, /ground_truth/odom, /imu/data and /<cam>/image_raw for the Jazzy -> Humble check.

Why it should work where `colliders: true` flights did not: those ran Isaac's 60 Hz timeline, so every
~17 physics steps cost one RTX render of the whole scene. Here the timeline runs at camera_hz, so one
app.update() is one camera period of physics (physics_hz / camera_hz steps) and exactly one render.

Nobody flies the drone from in here: commander.py (or the dashboard, later) arms and takes off over MAVLink.

--config may also be a translated omega (runtime_host/omega/translate.py): its `start`, pinhole rig and `imu` are
then used in place of the fisheye rig and Pegasus' IMU, and the report counts the mission's points reached.

Run (inside the Isaac container; run_spike.sh does this):
  /isaac-sim/python.sh runtime_host/spike/live_loop.py --env sg_tampines_osm --autopilot px4 --duration-s 90 --ros2
Writes <out>/spike_<env>_<autopilot>_c<cams>.json
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[2]
PEGASUS_EXT = PROJECT_ROOT / "third_party" / "pegasus" / "extensions"
sys.path.insert(0, str(PROJECT_ROOT))
sys.path.insert(0, str(PROJECT_ROOT / "third_party" / "isaac_pydeps"))   # pymavlink for Isaac's Python

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--env", required=True, help="config/flight.yaml environments: entry (its built USD has colliders)")
ap.add_argument("--config", default=str(PROJECT_ROOT / "config" / "flight.yaml"))
ap.add_argument("--autopilot", choices=["px4", "ardupilot"], default="px4")
ap.add_argument("--spawn", default="", help="x,y on the ground (default: first waypoint of a flight in this env)")
ap.add_argument("--cams", type=int, choices=[0, 4], default=4, help="0 = physics only (baseline RTF)")
ap.add_argument("--camera-hz", type=float, default=0.0, help="default: rig.camera_hz")
ap.add_argument("--duration-s", type=float, default=90.0, help="sim seconds to run after warm-up")
ap.add_argument("--ros2", action="store_true", help="publish ROS 2 (Isaac's bundled Jazzy; see run_spike.sh)")
ap.add_argument("--gui", action="store_true",
                help="open the Isaac window (needs DISPLAY + the X socket; compose.gui.yml). The viewport renders "
                     "every update, so the numbers are not gate numbers; the report gets a _gui suffix")
ap.add_argument("--out", default=str(PROJECT_ROOT / "build" / "spike"))
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

from pipeline.common.config import load_config as _load  # noqa: E402

_cfg0 = _load(args.config)
app = SimulationApp({"headless": not args.gui,
                     "extra_args": ["--ext-folder", str(PEGASUS_EXT), "--enable", "pegasus.simulator",
                                    "--/crashreporter/url=", "--/crashreporter/skipOldDumpUpload=true",
                                    *_cfg0["environments"][args.env].get("kit_args", [])]})

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.timeline  # noqa: E402
from isaacsim.core.rendering_manager import RenderingManager  # noqa: E402
from isaacsim.core.simulation_manager import SimulationEvent, SimulationManager  # noqa: E402
from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera  # noqa: E402
from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackendConfig  # noqa: E402
from pegasus.simulator.logic.interface.pegasus_interface import PegasusInterface  # noqa: E402
from pegasus.simulator.logic.sensors import GPS, IMU, Barometer, Magnetometer  # noqa: E402
from pegasus.simulator.logic.vehicles.multirotor import Multirotor, MultirotorConfig  # noqa: E402
from pegasus.simulator.params import ROBOTS  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402
from scipy.spatial.transform import Rotation as R  # noqa: E402

from flight.f1_trajectory import CV_TO_USD  # noqa: E402
from flight.pegasus_models import PhysXStateMixin, lockstep_px4_backend  # noqa: E402
from flight.rig_common import ImuSampler, RosOut, body_to_camera  # noqa: E402
from pipeline.common import environments as envs  # noqa: E402
from pipeline.common.config import load_config  # noqa: E402
from runtime_host.omega.route import Goals  # noqa: E402

VEHICLE = "/World/quadrotor"
RIG = f"{VEHICLE}/body/rig"          # under the rigid body, so the cameras fly with it


class PhysicsMultirotor(PhysXStateMixin, Multirotor):
    """Pegasus multirotor with its state read from the PhysX body (see PhysXStateMixin)."""


def ardupilot_backend(imu_hz: float):
    """Pegasus' ArduPilot JSON backend, fixed for SITL in another container.

    ArduPilotPlugin binds its JSON socket to a hard-coded 127.0.0.1:9002, which a SITL container can't reach;
    it is rebound to 0.0.0.0 here (SITL's address is learnt from its first servo packet). Arming comes from
    the PWM (motors at 1000 us = stopped), as in coax_vehicle.py, because Pegasus reads it from MAVLink
    heartbeats on a link the MnS ArduPilot image doesn't point at us, and never notices a disarm.
    """
    import socket

    from pegasus.simulator.logic.backends.ardupilot_mavlink_backend import (ArduPilotMavlinkBackend,
                                                                              ArduPilotMavlinkBackendConfig)

    class ContainerArduPilotBackend(ArduPilotMavlinkBackend):
        def re_initialize_interface(self):
            super().re_initialize_interface()
            plugin = self.ap
            plugin.motor_control_sock.close()
            plugin.fdm_address = "0.0.0.0"
            plugin.motor_control_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            plugin.motor_control_sock.setblocking(True)
            plugin.motor_control_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            plugin.motor_control_sock.bind((plugin.fdm_address, plugin.fdm_port_in))

        def update_is_armed(self):
            pass

        def update_motor_commands(self, servos):
            self._armed = bool(servos) and max(servos[:4]) > 1050
            super().update_motor_commands(servos)

    return ContainerArduPilotBackend(ArduPilotMavlinkBackendConfig({
        "vehicle_id": 0, "ardupilot_autolaunch": False, "enable_lockstep": True, "update_rate": imu_hz,
        "connection_type": "udpin", "connection_ip": "0.0.0.0", "connection_baseport": 14650}))


def default_spawn(cfg: dict, env: str) -> list[float]:
    for fl in cfg["flights"].values():
        if fl.get("env") == env and fl.get("waypoints"):
            return [float(v) for v in fl["waypoints"][0][:2]]
        if fl.get("env") == env and fl.get("center"):
            return [float(v) for v in fl["center"][:2]]
    return [0.0, 0.0]


def gpu_mem_mb() -> float:
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10).stdout
        return float(out.split()[0])
    except (OSError, ValueError, IndexError, subprocess.TimeoutExpired):
        return float("nan")


def main() -> None:
    cfg = load_config(args.config)
    env, rig, pcfg = cfg["environments"][args.env], cfg["rig"], cfg["pegasus"]
    hz = int(pcfg["physics_hz"])
    camera_hz = args.camera_hz or float(rig["camera_hz"])
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    report = {"env": args.env, "autopilot": args.autopilot, "cams": args.cams, "physics_hz": hz,
              "camera_hz": camera_hz, "gpu_mb_idle": gpu_mem_mb()}

    t0 = time.time()
    stage = envs.open_env(app, env)
    envs.ensure_physics_scene(stage, hz)
    report["stage_open_s"] = round(time.time() - t0, 1)

    # One app.update() = one camera period. In standalone Python the loop runner dispatches a fixed
    # manual step (default 1/60 s) whatever the timeline's time codes say; RenderingManager.set_dt sets
    # that step, the timeline and the stage together (unthrottled while rateLimitEnabled is off).
    # minFrameRate caps PhysX substeps per update at physics_hz / minFrameRate (default 30 -> 33 steps),
    # which would silently drop sim time below 30 Hz.
    timeline = omni.timeline.get_timeline_interface()
    settings = carb.settings.get_settings()
    settings.set("/persistent/simulation/minFrameRate", 1)
    settings.set("/app/runLoops/main/rateLimitEnabled", False)
    RenderingManager.set_dt(1.0 / camera_hz)

    pg = PegasusInterface()
    pg.set_world_settings(physics_dt=1.0 / hz)
    pg.initialize_world()

    mcfg = MultirotorConfig()
    if args.autopilot == "px4":
        imu_hz = float(pcfg["px4"]["imu_hz"])
        mcfg.backends = [lockstep_px4_backend()(PX4MavlinkBackendConfig({
            "vehicle_id": 0, "px4_autolaunch": False, "enable_lockstep": True, "update_rate": imu_hz,
            "connection_type": "tcpin", "connection_ip": "0.0.0.0", "connection_baseport": 4560}))]
    else:
        imu_hz = float(hz)            # ArduPilot's JSON interface takes the IMU every physics step
        mcfg.backends = [ardupilot_backend(imu_hz)]
    imu_sensor = IMU({"update_rate": imu_hz})
    mcfg.sensors = [Barometer(), imu_sensor, Magnetometer(), GPS()]
    start = cfg.get("start", {})
    xy = [float(v) for v in args.spawn.split(",")] if args.spawn else start.get("xy") or default_spawn(cfg, args.env)
    spawn = [xy[0], xy[1], float(env.get("ground_z", 0.0)) + 0.07]
    vehicle = PhysicsMultirotor(VEHICLE, ROBOTS[pcfg["vehicle"]], 0, spawn,
                               R.from_euler("z", start.get("yaw_deg", 0.0), degrees=True).as_quat().tolist(), config=mcfg)
    report["spawn"] = spawn

    sensors, ros = {}, None
    if args.cams:
        W, H = rig["width"], rig["height"]
        pinhole = rig.get("model") == "pinhole"
        report["cams"], report["camera_model"] = len(rig["cameras"]), "pinhole" if pinhole else "fisheye"
        UsdGeom.Xform.Define(stage, RIG)
        extrinsics, offsets = {}, {}
        for name, (yaw, pitch) in rig["cameras"].items():
            path = f"{RIG}/{name}"
            ha = 20.955    # fx = focal / horizontal aperture * width
            cam = RtxCamera(path, attributes={"focalLength": rig["fx"] * ha / W, "horizontalAperture": ha,
                                              "verticalAperture": ha * H / W}) if pinhole else \
                RtxCamera(path, schemas=["OmniLensDistortionOpenCvFisheyeAPI"], attributes={
                "omni:lensdistortion:model": "opencvFisheye",
                "omni:lensdistortion:opencvFisheye:fx": float(rig["fx"]),
                "omni:lensdistortion:opencvFisheye:fy": float(rig["fy"]),
                "omni:lensdistortion:opencvFisheye:cx": W / 2,
                "omni:lensdistortion:opencvFisheye:cy": H / 2,
                "omni:lensdistortion:opencvFisheye:imageSize": Gf.Vec2i(W, H),
                **{f"omni:lensdistortion:opencvFisheye:k{i + 1}": float(k) for i, k in enumerate(rig["k"])}})
            UsdGeom.Camera(stage.GetPrimAtPath(path)).GetClippingRangeAttr().Set(Gf.Vec2f(*env.get("clip", [0.1, 5000.0])))
            r_bc = body_to_camera(yaw, pitch)
            extrinsics[name], offsets[name] = r_bc, np.array(rig.get("offsets_flu_m", {}).get(name, [0.0, 0.0, 0.0]))
            q = R.from_matrix(r_bc @ CV_TO_USD).as_quat()
            cam.set_local_poses(translations=offsets[name][None], orientations=np.array([[q[3], q[0], q[1], q[2]]]))
            sensors[name] = CameraSensor(cam, resolution=(H, W), annotators=["rgb"])
        if args.ros2:
            intr = {"width": W, "height": H, "fx": rig["fx"], "fy": rig["fy"],
                    "model": "plumb_bob" if pinhole else "equidistant", "d": rig["k"]}
            ros = RosOut(sensors, intr, extrinsics, offsets)

    steps = [0]
    # A translated omega has its own IMU, published at its full rate; otherwise Pegasus' IMU goes out once per frame.
    sampler, imu_rows = ImuSampler(cfg["imu"], hz) if start else None, []

    def on_step(dt: float, context=None) -> None:
        steps[0] += 1
        if sampler:
            row = sampler.step(steps[0], vehicle.state.attitude, vehicle.state.linear_velocity)
            if row is not None:
                imu_rows.append([steps[0] / hz, *row])

    cb = SimulationManager.register_callback(on_step, SimulationEvent.PHYSICS_POST_STEP)
    timeline.play()

    # Warm-up: shader compile and texture streaming happen on the first renders. The autopilot link
    # comes up during it (PX4 dials our TCP 4560 port; ArduPilot starts sending servo packets).
    t0 = time.time()
    envs.settle(app, int(env.get("first_warmup_updates", 0)) or 30)
    report["warmup_s"] = round(time.time() - t0, 1)
    (out / "isaac_ready").write_text(f"{time.time()}\n")     # compose healthcheck reads this
    print("SPIKE_READY", flush=True)

    imu_rows.clear()
    steps0, sim0, wall0 = steps[0], steps[0] / hz, time.time()
    frame_ms, steps_per_frame, readback_ms, publish_ms, z, roll, pitch_ = [], [], [], [], [], [], []
    gpu_peak, n_imu = 0.0, 0
    goals = Goals(cfg["mission"]) if "mission" in cfg else None      # on ground truth, as TEVV referees it
    ground = np.array([xy[0], xy[1], float(env.get("ground_z", 0.0))])
    n_frames = int(round(args.duration_s * camera_hz))
    for k in range(n_frames):
        s_before = steps[0]
        f0 = time.perf_counter()
        app.update()
        f1 = time.perf_counter()
        images = {}
        for name, s in sensors.items():
            rgb, _ = s.get_data("rgb")
            images[name] = None if rgb is None else rgb.numpy()[..., :3].copy()
        f2 = time.perf_counter()
        st = vehicle.state
        t_sim = steps[0] / hz
        if goals:
            goals.update(t_sim - sim0, st.position - ground)
        if ros:
            if not sampler:
                imu = imu_sensor.state                # Pegasus' own IMU (FRD), enough for the interop check
                frd_to_flu = np.array([1.0, -1.0, -1.0])
                imu_rows.append([t_sim, *(imu["angular_velocity"] * frd_to_flu),
                                 *(imu["linear_acceleration"] * frd_to_flu)])
            for row in imu_rows:
                ros.publish_imu(row)
            n_imu += len(imu_rows)
            ros.publish_clock(t_sim)
            ros.publish_pose(t_sim, st.position, st.attitude, st.linear_velocity)
            for name, rgb in images.items():
                if rgb is not None:
                    ros.publish_image(name, t_sim, rgb)
        imu_rows.clear()
        f3 = time.perf_counter()
        frame_ms.append(1000 * (f1 - f0))
        readback_ms.append(1000 * (f2 - f1))
        publish_ms.append(1000 * (f3 - f2))
        steps_per_frame.append(steps[0] - s_before)
        rpy = R.from_quat(st.attitude).as_euler("xyz", degrees=True)
        z.append(float(st.position[2]))
        roll.append(float(rpy[0]))
        pitch_.append(float(rpy[1]))
        if k % int(camera_hz * 5) == 0:
            gpu_peak = max(gpu_peak, gpu_mem_mb())
            wall = time.time() - wall0
            print(f"  t_sim={t_sim - sim0:6.1f}s rtf={(t_sim - sim0) / max(wall, 1e-6):.3f} "
                  f"update_ms={frame_ms[-1]:.0f} steps={steps_per_frame[-1]} z={z[-1]:.2f}", flush=True)
    wall = time.time() - wall0
    SimulationManager.deregister_callback(cb)

    sim_s = (steps[0] - steps0) / hz
    z_arr = np.asarray(z)
    airborne = z_arr > spawn[2] + 1.0
    pct = lambda a, q: round(float(np.percentile(a, q)), 1)   # noqa: E731
    report.update({
        "sim_s": round(sim_s, 2), "wall_s": round(wall, 1), "rtf": round(sim_s / wall, 4),
        "update_ms_mean": round(float(np.mean(frame_ms)), 1), "update_ms_p95": pct(frame_ms, 95),
        "readback_ms_mean": round(float(np.mean(readback_ms)), 2), "publish_ms_mean": round(float(np.mean(publish_ms)), 2),
        "steps_per_update": {"expected": round(hz / camera_hz, 2), "mean": round(float(np.mean(steps_per_frame)), 2),
                             "min": int(np.min(steps_per_frame)), "max": int(np.max(steps_per_frame))},
        "gpu_mb_peak": gpu_peak, "imu_hz_published": round(n_imu / sim_s, 1),
        "flight": {"max_z": round(float(z_arr.max()), 2), "airborne_s": round(float(airborne.sum()) / camera_hz, 1),
                   "hover_roll_std_deg": round(float(np.std(np.asarray(roll)[airborne])), 3) if airborne.any() else None,
                   "hover_pitch_std_deg": round(float(np.std(np.asarray(pitch_)[airborne])), 3) if airborne.any() else None},
        "gate": {"rtf_min": 0.08, "update_ms_max": 300, "gpu_mb_max": 12288},
    })
    if goals:
        report["mission"] = {"goals": len(goals.points), "reached": len(goals.reached_at), "reached_at_s": goals.reached_at}
    # steps_ok: one update must be one camera period of physics, or rtf and update_ms are not per frame.
    report["gate"]["steps_ok"] = abs(report["steps_per_update"]["mean"] - hz / camera_hz) <= 1.0
    report["gate"]["pass"] = (report["rtf"] >= 0.08 and report["update_ms_mean"] <= 300
                              and (gpu_peak != gpu_peak or gpu_peak <= 12288) and report["gate"]["steps_ok"])
    path = out / f"spike_{args.env}_{args.autopilot}_c{args.cams}{'_omega' if start else ''}{'_gui' if args.gui else ''}.json"
    path.write_text(json.dumps(report, indent=2) + "\n")
    print("SPIKE_REPORT " + json.dumps(report), flush=True)
    if ros:
        ros.close()
    timeline.stop()


if __name__ == "__main__":
    try:
        main()
    finally:
        app.close()
