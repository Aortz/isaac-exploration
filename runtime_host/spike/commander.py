"""Phase 0 spike: arm, take off, hover and land a live Isaac vehicle over MAVLink, the way the dashboard will.

Durations are sim seconds, read from the autopilot's own boot clock (ATTITUDE.time_boot_ms), because the
sim runs at ~0.1x real time and lockstep keeps the autopilot on sim time. Wall-clock limits only guard
against a hung link.

  PX4 (MnS image, broadcasts its offboard link):  --autopilot px4 --url udpin:0.0.0.0:14540
  ArduPilot (MnS image, MAVROS port, no MAVROS):  --autopilot ardupilot --url tcp:ardupilot-drone-1:5760

Run with any Python that has pymavlink, e.g. inside the Isaac container:
  /isaac-sim/kit/python/bin/python3 runtime_host/spike/commander.py --autopilot px4 --url udpin:0.0.0.0:14540
Prints COMMANDER_RESULT <json>; exit 0 only if the vehicle reached altitude and landed.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "third_party" / "isaac_pydeps"))
from pymavlink import mavutil  # noqa: E402

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--autopilot", choices=["px4", "ardupilot"], required=True)
ap.add_argument("--url", required=True)
ap.add_argument("--alt", type=float, default=10.0, help="takeoff altitude above home (m)")
ap.add_argument("--hover-s", type=float, default=20.0, help="sim seconds to hold at altitude")
ap.add_argument("--wall-timeout-s", type=float, default=1800.0)
args = ap.parse_args()

# PX4 needs these with no RC and no GCS link; ArduPilot's prearm checks need GPS lock it gets from the JSON sim.
PX4_PARAMS = {"COM_RCL_EXCEPT": 4, "NAV_RCL_ACT": 0, "NAV_DLL_ACT": 0, "COM_RC_IN_MODE": 4,
              "MIS_TAKEOFF_ALT": args.alt}
AP_PARAMS = {"ARMING_CHECK": 0, "FS_THR_ENABLE": 0, "FS_GCS_ENABLE": 0}


class Link:
    def __init__(self, url: str):
        self.m = mavutil.mavlink_connection(url, source_system=255, source_component=190)
        self.t_boot = 0.0           # sim seconds, from the autopilot
        self.rel_alt = 0.0          # m above home
        self.armed = False
        self.custom_mode = -1       # flight mode number from the autopilot's heartbeat
        self.ekf_flags = 0          # EKF_STATUS_REPORT.flags (ArduPilot)
        self.texts: list[str] = []
        self.deadline = time.time() + args.wall_timeout_s

    def poll(self, timeout: float = 0.2) -> None:
        msg = self.m.recv_match(blocking=True, timeout=timeout)
        while msg is not None:
            kind = msg.get_type()
            if kind == "ATTITUDE":
                self.t_boot = msg.time_boot_ms / 1000.0
            elif kind == "GLOBAL_POSITION_INT":
                self.rel_alt = msg.relative_alt / 1000.0
            elif kind == "HEARTBEAT" and msg.type != mavutil.mavlink.MAV_TYPE_GCS:
                self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                self.custom_mode = msg.custom_mode
            elif kind == "EKF_STATUS_REPORT":
                self.ekf_flags = msg.flags
            elif kind == "STATUSTEXT":
                self.texts.append(msg.text)
                print(f"  [{args.autopilot}] {msg.text}", flush=True)
            msg = self.m.recv_match(blocking=False)
        if time.time() > self.deadline:
            raise TimeoutError("wall-clock timeout")

    def wait_until(self, cond, sim_s: float | None = None, what: str = "") -> bool:
        t_end = None if sim_s is None else self.t_boot + sim_s
        while not cond():
            self.poll()
            if t_end is not None and self.t_boot > t_end:
                print(f"  timed out waiting for {what} ({sim_s} sim s)", flush=True)
                return False
        return True

    def command(self, cmd: int, *params: float) -> None:
        p = list(params) + [0.0] * (7 - len(params))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def set_params(self, params: dict) -> None:
        for name, value in params.items():
            self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(), float(value),
                                      mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
            self.poll(0.1)

    def stream_rates(self) -> None:
        for msg_id, hz in ((mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 20),
                           (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
                           (mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT, 2)):
            self.command(mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)


def main() -> int:
    link = Link(args.url)
    print(f"waiting for heartbeat on {args.url}", flush=True)
    link.m.wait_heartbeat(timeout=args.wall_timeout_s)
    link.stream_rates()
    link.set_params(PX4_PARAMS if args.autopilot == "px4" else AP_PARAMS)
    result = {"autopilot": args.autopilot, "alt_target": args.alt}

    # ArduPilot refuses GUIDED until EKF3 has an absolute position, and with ARMING_CHECK 0 it will still
    # arm in the current mode, ignore NAV_TAKEOFF and auto-disarm. So: position, then GUIDED, then arm.
    t_arm0 = link.t_boot
    if args.autopilot == "ardupilot":
        link.wait_until(lambda: link.ekf_flags & mavutil.mavlink.EKF_POS_HORIZ_ABS, what="EKF absolute position")
        result["ekf_pos_after_sim_s"] = round(link.t_boot - t_arm0, 1)
        guided = link.m.mode_mapping()["GUIDED"]
        while link.custom_mode != guided:
            link.m.set_mode(guided)
            link.wait_until(lambda: link.custom_mode == guided, sim_s=2.0, what="GUIDED")
    # Arm. PX4 refuses until EKF2 has a GPS fix and a good attitude; keep asking every few sim seconds.
    while not link.armed:
        link.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        link.wait_until(lambda: link.armed, sim_s=3.0, what="arm")
    result["armed_after_sim_s"] = round(link.t_boot - t_arm0, 1)

    if args.autopilot == "px4":
        link.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, math.nan, math.nan, math.nan, math.nan)
    else:
        link.command(mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, args.alt)
    t_to0 = link.t_boot
    reached = link.wait_until(lambda: link.rel_alt > 0.9 * args.alt, sim_s=60.0, what="takeoff altitude")
    result["takeoff_sim_s"] = round(link.t_boot - t_to0, 1)
    result["reached_alt"] = reached

    alts = []
    t_h_end = link.t_boot + args.hover_s
    while link.t_boot < t_h_end:
        link.poll()
        alts.append(link.rel_alt)
    if alts:
        mean = sum(alts) / len(alts)
        result["hover_alt_mean"] = round(mean, 2)
        result["hover_alt_std"] = round((sum((a - mean) ** 2 for a in alts) / len(alts)) ** 0.5, 3)

    if args.autopilot == "px4":
        link.command(mavutil.mavlink.MAV_CMD_NAV_LAND)
    else:
        link.m.set_mode("LAND")
    t_l0 = link.t_boot
    landed = link.wait_until(lambda: not link.armed, sim_s=90.0, what="land + disarm")
    result["land_sim_s"] = round(link.t_boot - t_l0, 1)
    result["landed_and_disarmed"] = landed
    result["ok"] = bool(reached and landed)
    print("COMMANDER_RESULT " + json.dumps(result), flush=True)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
