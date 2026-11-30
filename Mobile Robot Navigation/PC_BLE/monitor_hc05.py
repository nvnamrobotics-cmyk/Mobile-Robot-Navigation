"""Read R15 robot telemetry over BLE GATT, directly by MAC (no COM port)."""
from __future__ import annotations
import argparse
import asyncio
import binascii
import csv
from datetime import datetime
import math
from pathlib import Path
import struct
import sys
import time
MAGIC = b"RBT5"
HEADER = struct.Struct("<4sBBHI")
CRC = struct.Struct("<H")
LIVE_LEGACY_FIELDS = (
    ("time_ms", "I"),
    ("run_start_ms", "I"),
    ("run_elapsed_ms", "I"),
    ("route_state", "I"),
    ("route_reason", "I"),
    ("phase", "I"),
    ("segment", "I"),
    ("last_wp", "I"),
    ("segments", "I"),
    ("max_segments", "I"),
    ("route_valid", "I"),
    ("motion_state", "I"),
    ("motion_kind", "I"),
    ("motion_reason", "I"),
    ("failed_segment", "I"),
    ("failure_kind", "I"),
    ("failure_reason", "I"),
    ("nav_state", "I"),
    ("fault", "I"),
    ("sw1", "I"),
    ("sw2", "I"),
    ("ir_mask", "I"),
    ("mpu_online", "I"),
    ("start_state", "I"),
    ("start_block", "I"),
    ("start_seen", "I"),
    ("request_reject", "I"),
    ("request_reject_count", "I"),
    ("dispatch_retry_count", "I"),
    ("hold_count", "I"),
    ("resume_count", "I"),
    ("hold_ms", "I"),
    ("last_hold_time_ms", "I"),
    ("last_hold_segment", "I"),
    ("last_hold_phase", "I"),
    ("last_hold_valid", "I"),
    ("last_hold_range", "I"),
    ("last_hold_mm", "I"),
    ("last_hold_age_ms", "I"),
    ("gyro_age_ms", "I"),
    ("control_gap_ms", "I"),
    ("control_gap_max_ms", "I"),
    ("gyro_age_max_ms", "I"),
    ("tof_max_block_ms", "I"),
    ("reset_csr", "I"),
    ("dma_errors", "I"),
    ("planned_mm", "f"),
    ("planned_heading_deg", "f"),
    ("planned_turn_deg", "f"),
    ("target_mm", "f"),
    ("actual_mm", "f"),
    ("target_deg", "f"),
    ("actual_deg", "f"),
    ("failure_mm", "f"),
    ("failure_deg", "f"),
    ("left_ticks", "i"),
    ("right_ticks", "i"),
    ("leg_left_ticks", "i"),
    ("leg_right_ticks", "i"),
    ("left_target_rpm", "f"),
    ("right_target_rpm", "f"),
    ("left_rpm", "f"),
    ("right_rpm", "f"),
    ("left_pwm", "i"),
    ("right_pwm", "i"),
    ("x_m", "f"),
    ("y_m", "f"),
    ("heading_rad", "f"),
    ("gyro_heading_rad", "f"),
    ("encoder_heading_rad", "f"),
    ("left_raw_mm", "I"),
    ("left_raw_status", "I"),
    ("left_mm", "I"),
    ("left_valid", "I"),
    ("left_online", "I"),
    ("left_age_ms", "I"),
    ("left_rejects", "I"),
    ("left_range", "I"),
    ("front_raw_mm", "I"),
    ("front_raw_status", "I"),
    ("front_mm", "I"),
    ("front_valid", "I"),
    ("front_online", "I"),
    ("front_age_ms", "I"),
    ("front_rejects", "I"),
    ("front_range", "I"),
    ("right_raw_mm", "I"),
    ("right_raw_status", "I"),
    ("right_mm", "I"),
    ("right_valid", "I"),
    ("right_online", "I"),
    ("right_age_ms", "I"),
    ("right_rejects", "I"),
    ("right_range", "I"),
    ("sensor_state", "I"),
    ("sensor_cause", "I"),
    ("gyro_trusted", "I"),
    ("gyro_quality_fault", "I"),
    ("recovery_result", "I"),
    ("i2c_source", "I"),
    ("i2c_lines", "I"),
    ("i2c_state", "I"),
    ("bus_lines_after", "I"),
    ("cal_samples", "I"),
    ("cal_span_raw", "I"),
    ("recovery_attempts", "I"),
    ("recovery_successes", "I"),
    ("recovery_failures", "I"),
    ("i2c_failures", "I"),
    ("i2c_error", "I"),
    ("i2c_error_mask", "I"),
    ("sensor_fault_time_ms", "I"),
    ("sensor_fault_gyro_age_ms", "I"),
    ("cal_std_dps", "f"),
    ("gyro_encoder_error_deg", "f"),
    ("gyro_raw_z", "i"),
    ("gyro_bias_raw", "i"),
    ("gyro_z_rads", "f"),
    ("gyro_read_failures", "I"),
    ("gyro_sample_count", "I"),
    ("gyro_gap_count", "I"),
    ("gyro_max_gap_ms", "I"),
    ("fault_front_mm", "I"),
    ("fault_front_valid", "I"),
    ("fault_gyro_encoder_error_deg", "f"),
)
LIVE_EXTRA_FIELDS = tuple((name,"I") for name in (
    "mission_recovery_state","mission_pauses","mission_resumes",
    "mission_pause_start_ms","mission_pause_end_ms","mission_pause_total_ms"
)) + tuple((name,"f") for name in (
    "mission_drift_mm","mission_drift_deg","kalman_gain","kalman_variance"
))
LIVE_R166_FIELDS = LIVE_LEGACY_FIELDS + LIVE_EXTRA_FIELDS
LIVE_R166_FORMAT = struct.Struct("<"+"".join(fmt for _,fmt in LIVE_R166_FIELDS))
LIVE_EXTRA_FIELDS += tuple((name,"I") for name in (
    "fast_attempts","fast_successes","fast_fallbacks","i2c_fault_class","pose_corrected_mask"
)) + (("pose_delta_mm","f"),("pose_delta_deg","f"))
LIVE_EXTRA_DEFAULTS = {name: (255 if name=="mission_recovery_state" else 0) for name,_ in LIVE_EXTRA_FIELDS}
LIVE_FIELDS = LIVE_LEGACY_FIELDS + LIVE_EXTRA_FIELDS
LIVE_LEGACY_FORMAT = struct.Struct("<"+"".join(fmt for _,fmt in LIVE_LEGACY_FIELDS))
WAYPOINT_FIELDS = (
    ("time_ms", "I"),
    ("run_start_ms", "I"),
    ("waypoint", "I"),
    ("status", "I"),
    ("reason", "I"),
    ("duration_ms", "I"),
    ("start_grid_x", "I"),
    ("start_grid_y", "I"),
    ("end_grid_x", "I"),
    ("end_grid_y", "I"),
    ("target_mm", "f"),
    ("actual_mm", "f"),
    ("target_heading_deg", "f"),
    ("planned_turn_deg", "f"),
    ("commanded_turn_deg", "f"),
    ("actual_turn_deg", "f"),
    ("left_ticks", "i"),
    ("right_ticks", "i"),
    ("peak_left_pwm", "i"),
    ("peak_right_pwm", "i"),
    ("x_m", "f"),
    ("y_m", "f"),
    ("gyro_heading_rad", "f"),
    ("hold_count", "I"),
    ("resume_count", "I"),
)
CONFIG_FIELDS = (
    ("time_ms", "I"),
    ("baud", "I"),
    ("period_ms", "I"),
    ("max_segments", "I"),
    ("cpr_left", "f"),
    ("cpr_right", "f"),
    ("wheel_radius_m", "f"),
    ("wheel_base_m", "f"),
    ("cruise_rpm", "f"),
    ("pwm_cap", "I"),
    ("tof_stale_ms", "I"),
    ("tof_max_mm", "I"),
    ("front_stop_mm", "I"),
    ("hard_stop_mm", "I"),
    ("release_margin_mm", "I"),
    ("hold_timeout_ms", "I"),
    ("clear_confirm_ms", "I"),
    ("turn_min_deg", "f"),
    ("start_x_mm", "i"),
    ("start_y_mm", "i"),
    ("start_heading_deg", "i"),
    ("cell_mm", "I"),
    ("distance_tol_mm", "f"),
    ("tof_enabled", "I"),
    ("gyro_age_limit_ms", "I"),
    ("gyro_fusion_age_limit_ms", "I"),
    ("gyro_gap_limit_ms", "I"),
    ("calibration_samples", "I"),
    ("recovery_max_attempts", "I"),
    ("gyro_disagree_deg", "f"),
    ("gyro_idle_drift_deg", "f"),
    ("gyro_frozen_encoder_deg", "f"),
    ("pi_kp", "f"),
    ("pi_ki", "f"),
    ("ff_permille_at_10rpm", "f"),
    ("startup_boost_s", "f"),
    ("forward_boost_pwm", "I"),
    ("turn_boost_pwm", "I"),
)
DYNAMIC_LEGACY_FIELDS = tuple((name, "I") for name in (
    "time_ms","run_start_ms","dyn_state","dyn_reason","dyn_execute","dyn_calibrated",
    "dyn_owns","hit_count","path_count","path_index","plan_serial","replans")) + (
    ("plan_x","f"),("plan_y","f"),("goal_x","f"),("goal_y","f"),
    ("last_leg_serial","I"),("last_leg_index","I"),("last_target_mm","f"),
    ("last_actual_mm","f"),("last_pose_error","f"),("last_target_deg","f"),
    ("last_actual_deg","f"),("last_left","i"),("last_right","i")) + tuple(
    (f"hit{k}_{key}",fmt) for k in range(4) for key,fmt in (("x","f"),("y","f"),("side","I"))) + tuple(
    (f"cell{k}","I") for k in range(16))
DYNAMIC_EXTRA_FIELDS = (
    ("anchor_active","I"),("zone","I"),("trigger","I"),("anchor_checked","I"),
    ("raw_x","f"),("raw_y","f"),("map_x","f"),("map_y","f"),("map_heading","f"),
    ("distance_scale","f"),("anchor_raw_x","f"),("anchor_raw_y","f"),("anchor_raw_heading","f"),
    ("anchor_map_x","f"),("anchor_map_y","f"),("anchor_map_heading","f"),("max_update_ms","I"))
DYNAMIC_R163_FIELDS = DYNAMIC_LEGACY_FIELDS + DYNAMIC_EXTRA_FIELDS
DYNAMIC_R163_FORMAT = struct.Struct("<" + "".join(fmt for _,fmt in DYNAMIC_R163_FIELDS))
DYNAMIC_EXTRA_FIELDS += (("pivot_active","I"),("local_step_serial","I"),("local_target_x","f"),("local_target_y","f"))
DYNAMIC_R164_FIELDS = DYNAMIC_LEGACY_FIELDS + DYNAMIC_EXTRA_FIELDS
DYNAMIC_R164_FORMAT = struct.Struct("<" + "".join(fmt for _,fmt in DYNAMIC_R164_FIELDS))
DYNAMIC_EXTRA_FIELDS += (("flow","I"),("rolling_extensions","I"),("exit_blocked_mask","I"),("exit_replans","I"))
DYNAMIC_FIELDS = DYNAMIC_LEGACY_FIELDS + DYNAMIC_EXTRA_FIELDS
DYNAMIC_EXTRA_DEFAULTS = {k:(1.0 if k=="distance_scale" else 0) for k,_ in DYNAMIC_EXTRA_FIELDS}
DYNAMIC_LEGACY_FORMAT = struct.Struct("<" + "".join(fmt for _,fmt in DYNAMIC_LEGACY_FIELDS))
DYNAMIC_STATE = ("IDLE","OBSERVING","HIT_CONFIRMED","STOPPING","PLAN_READY","TURN_WAIT",
                 "TURN_SETTLE","FORWARD_READY","FORWARD_WAIT","FORWARD_SETTLE","REACHED","BLOCKED","PREVIEW","W2_SCAN","PLANNING")
DYNAMIC_REASON = ("OK","BAD_POSE","NO_PATH","CAPACITY","SENSOR","UNSAFE","TIMEOUT","TRACKING",
                  "SW2","RUNTIME","IR","CAL_REQUIRED","W2_MISMATCH","FRONT_BLOCKED","SIDE_BLOCKED","STALE_TOF","POSE_MAP","EXIT_NO_LANE")
SCHEMAS = {1: LIVE_FIELDS, 2: WAYPOINT_FIELDS, 3: CONFIG_FIELDS,4:DYNAMIC_FIELDS}
FORMATS = {kind: struct.Struct("<" + "".join(code for _, code in fields))
           for kind, fields in SCHEMAS.items()}

ROUTE = ("UNBUILT", "READY", "RUNNING", "STAGING_REACHED", "ABORT",
         "STALE", "LIMIT_REACHED","EXITING","FINISH_REACHED")
PHASE = ("NONE", "TURN_DISPATCH", "TURN_WAIT", "TURN_SETTLE",
         "FORWARD_DISPATCH", "FORWARD_WAIT", "FORWARD_SETTLE", "ENTRY_DISPATCH","ENTRY_WAIT","ENTRY_SETTLE","EXIT_TURN_DISPATCH","EXIT_TURN_WAIT","EXIT_TURN_SETTLE","EXIT_FORWARD_DISPATCH","EXIT_FORWARD_WAIT","EXIT_SETTLE",
         "COURSE_ALIGN","COURSE_TURN","COURSE_TRACK","COURSE_SETTLE")
MOTION = ("IDLE", "READY", "RUNNING", "DONE", "ABORT", "HOLD", "RECOVERY")
KIND = ("NONE", "TURN", "FORWARD")
MOTION_REASON = ("OK", "REACHED", "SW2", "IR_BOUNDARY", "TOF", "GYRO",
                 "TIMEOUT", "NO_PROGRESS", "LOOP", "MOTOR_REJECT",
                 "BAD_REQUEST", "WRONG_DIRECTION", "HEADING", "STALL",
                 "HOLD_TIMEOUT", "SETTLE_TIMEOUT", "SENSOR_LINK", "GYRO_QUALITY", "REPLAN_PAUSE", "REPLAN_FAILED", "RECOVERY_FAILED")
ROUTE_REASON = ("OK", "BAD_ROUTE", "ROUTE_CHANGED", "REQUEST_REJECTED",
                "MOTION_ABORT", "SW2", "SENSOR", "TOO_MANY_SEGMENTS",
                "NOT_SETTLED", "FRONT_WAIT_TIMEOUT", "DYNAMIC_STOP","EXIT_CAL_REQUIRED","EXIT_POSE","EXIT_UNSAFE","ENTRY_POSE","EXIT_BLOCKED","POSE_PATH_UNSAFE")
NAV = ("GO", "CAUTION", "HOLD")
RANGE = ("UNKNOWN", "CLEAR", "NEAR", "LOST")
START = ("WAIT_RELEASE", "IDLE", "PENDING", "ACCEPTED", "EXPIRED",
         "CANCELLED", "REJECTED")
REJECT = ("OK", "SW2", "NAV_HOLD", "FRONT_TOF_INVALID", "IMU_OFFLINE",
          "GYRO_STALE", "LOOP_OLD", "MOTION_NOT_READY", "BAD_ARGUMENT",
          "RUNTIME_REJECTED", "SENSOR_NOT_READY")
START_BLOCK = ("CONFIG", "ROUTE", "SW2", "RAW_IR", "IR", "NAV_HOLD",
               "MPU", "TOF", "GYRO", "MOTION", "FRONT_NEAR", "HEADING",
               "ROUTE_START", "LOOP", "SENSOR_READY")
SENSOR_STATE = ("UNINIT", "WAIT_STILL", "BUS_CLEAR", "MPU_CONFIG",
                "TOF_INIT", "CALIBRATE", "VERIFY", "READY", "BACKOFF", "FAILED", "FAST_CHECK", "FAST_SAMPLE")
SENSOR_CAUSE = ("NONE", "BOOT", "GYRO_STALE", "MPU_OFFLINE", "TOF_OFFLINE",
                "GYRO_QUALITY", "RANGE_STALE")
QUALITY_FAULT = ("OK", "FROZEN_OR_SLIP", "GYRO_ENCODER_DIVERGENCE",
                 "IDLE_DRIFT", "INTEGRATION_GAP", "NONFINITE")
RECOVERY_RESULT = ("OK", "SCL_LOW", "SDA_LOW", "HAL_INIT", "BUS_BUSY",
                   "MPU_CONFIG", "TOF_INIT", "CAL_QUALITY", "VERIFY",
                   "STILL_TIMEOUT", "CAL_IO", "CAL_MOVED", "TOF_PACKETS")
UART_NOTIFY_UUIDS = {
    "0000ffe1-0000-1000-8000-00805f9b34fb",
    "0000fff1-0000-1000-8000-00805f9b34fb",
    "6e400003-b5a3-f393-e0a9-e50e24dcca9e",
}


def label(values, code):
    return values[code] if 0 <= code < len(values) else f"UNKNOWN({code})"


def mask_labels(value, names):
    return "|".join(name for bit, name in enumerate(names)
                    if value & (1 << bit)) or "NONE"


class StreamParser:
    """Reassemble arbitrarily fragmented/combined GATT notifications."""
    def __init__(self):
        self.buffer = bytearray()
        self.crc_errors = 0
        self.discarded = 0

    def feed(self, data):
        self.buffer.extend(data)
        packets = []
        while True:
            offset = self.buffer.find(MAGIC)
            if offset < 0:
                # Retain only a possible split magic prefix.
                count = max(0, len(self.buffer) - len(MAGIC) + 1)
                del self.buffer[:count]
                self.discarded += count
                break
            if offset:
                del self.buffer[:offset]
                self.discarded += offset
            if len(self.buffer) < HEADER.size:
                break
            _, version, kind, size, sequence = HEADER.unpack_from(self.buffer)
            fmt = FORMATS.get(kind)
            legacy_live = kind==1 and size in (LIVE_LEGACY_FORMAT.size,LIVE_R166_FORMAT.size)
            if legacy_live: fmt=LIVE_LEGACY_FORMAT if size==LIVE_LEGACY_FORMAT.size else LIVE_R166_FORMAT
            legacy_dynamic = (kind == 4 and size in (DYNAMIC_LEGACY_FORMAT.size,DYNAMIC_R163_FORMAT.size,DYNAMIC_R164_FORMAT.size))
            if legacy_dynamic: fmt = {DYNAMIC_LEGACY_FORMAT.size:DYNAMIC_LEGACY_FORMAT,DYNAMIC_R163_FORMAT.size:DYNAMIC_R163_FORMAT,DYNAMIC_R164_FORMAT.size:DYNAMIC_R164_FORMAT}[size]
            if version != 1 or fmt is None or size != fmt.size:
                del self.buffer[0]
                self.discarded += 1
                continue
            total = HEADER.size + size + CRC.size
            if len(self.buffer) < total:
                break
            packet = bytes(self.buffer[:total])
            crc = CRC.unpack_from(packet, total - CRC.size)[0]
            if binascii.crc_hqx(packet[:-CRC.size], 0xffff) != crc:
                self.crc_errors += 1
                del self.buffer[0]
                self.discarded += 1
                continue
            del self.buffer[:total]
            values = fmt.unpack_from(packet, HEADER.size)
            row=dict(zip((name for name,_ in SCHEMAS[kind]), values))
            if legacy_live:
                for k,v in LIVE_EXTRA_DEFAULTS.items(): row.setdefault(k,v)
            if legacy_dynamic:
                for k,v in DYNAMIC_EXTRA_DEFAULTS.items(): row.setdefault(k,v)
            packets.append((kind,sequence,row))
        return packets


def age_text(value):
    return "--" if value == 0xffffffff else str(value)


def hold_reason(valid, range_state):
    if not valid:
        return "FRONT_TOF_INVALID"
    if range_state == 2:
        return "FRONT_OBSTACLE"
    if range_state == 3:
        return "FRONT_PACKET_LOST"
    return "NAV_HOLD"


def live_detail(d):
    if d["route_state"] == 4 or d["route_state"] == 5:
        # The emergency cleanup can overwrite live motion_reason with SW2.
        return (f"STOP {label(ROUTE_REASON, d['route_reason'])}; "
                f"origin={label(MOTION_REASON, d['failure_reason'])}; "
                f"failed=W{d['failed_segment']}; "
                f"dispatch={label(REJECT, d['request_reject'])}; "
                f"travel={d['failure_mm']:.1f}mm turn={d['failure_deg']:+.1f}deg")
    if d["motion_state"]==6:
        return ("RECOVERY | motors off | same command, "
                f"sensor={label(SENSOR_STATE,d['sensor_state'])}; "
                f"paused={d['time_ms']-d.get('mission_pause_start_ms',d['time_ms'])} ms")
    if d["route_state"] == 3:
        return "STAGING_REACHED | route complete"
    if d["route_state"] == 6:
        return "LIMIT_REACHED | configured prefix complete"
    if d["motion_state"] == 5:
        return (f"HOLD {hold_reason(d['front_valid'], d['front_range'])}; "
                f"{d['hold_ms']}ms | holds={d['hold_count']} resumes={d['resume_count']}")
    if d["route_state"] == 2 and d["phase"] in (1, 4):
        if not d["front_valid"] or d["nav_state"] == 2:
            return "WAIT_TO_DISPATCH " + hold_reason(d["front_valid"], d["front_range"])
        if d["request_reject_count"]:
            return "DISPATCH | last reject=" + label(REJECT, d["request_reject"])
    if d["route_state"] in (0, 1):
        return (f"START={label(START, d['start_state'])} "
                f"block={mask_labels(d['start_block'], START_BLOCK)}")
    return label(PHASE, d["phase"])


def live_text(d):
    segment = d["segment"]
    progress = (f"turn {d['actual_deg']:+.1f}/{d['target_deg']:+.1f}deg"
                if d["motion_kind"] == 1 else
                f"dist {d['actual_mm']:.1f}/{d['target_mm']:.1f}mm"
                if d["motion_kind"] == 2 else "idle")
    tof = " ".join(f"{side[0].upper()}={d[side+'_mm']}"
                   f"{'' if d[side+'_valid'] else '!'}"
                   for side in ("left", "front", "right"))
    return (f"[{d['time_ms']/1000:8.2f}s] W{segment}->W{segment+1} "
            f"done=W{d['last_wp']} "
            f"| {label(ROUTE, d['route_state'])}/{label(MOTION, d['motion_state'])} "
            f"| {progress} | RPM L={d['left_rpm']:.1f}/{d['left_target_rpm']:.1f} "
            f"R={d['right_rpm']:.1f}/{d['right_target_rpm']:.1f} "
            f"| PWM={d['left_pwm']}/{d['right_pwm']} "
            f"| ENC={d['leg_left_ticks']}/{d['leg_right_ticks']} "
            f"| ToF {tof} Fage={age_text(d['front_age_ms'])}ms "
            f"status={d['front_raw_status']} | loop={d['control_gap_ms']}ms "
            f"| sensor={label(SENSOR_STATE,d['sensor_state'])} "
            f"gyro_age={age_text(d['gyro_age_ms'])}ms | rec={d.get('mission_pauses',0)}/{d.get('mission_resumes',0)} | {live_detail(d)}")


def waypoint_values(d, config):
    d = dict(d)
    cell = config.get("cell_mm", 50)
    dx = (d["end_grid_x"] - d["start_grid_x"]) * cell
    dy = (d["start_grid_y"] - d["end_grid_y"]) * cell
    nominal = math.hypot(dx, dy)
    # R16.4+ first leg begins at physical W0=(300,75), not grid cell center.
    if d["waypoint"]==1 and config.get("start_x_mm")==300 and config.get("start_y_mm")==-50:
        nominal=math.hypot((d["end_grid_x"]+.5)*cell-300,
                           (24-d["end_grid_y"]-.5)*cell-75)
    d["nominal_mm"] = nominal
    d["configured_trim_mm"] = d["target_mm"] - nominal
    d["encoder_residual_mm"] = d["target_mm"] - d["actual_mm"]
    d["turn_executed"] = int(abs(d["commanded_turn_deg"]) >= config.get("turn_min_deg", 3.0))
    d["turn_residual_deg"] = (d["commanded_turn_deg"] - d["actual_turn_deg"]
                               if d["turn_executed"] else "")
    d["left_revolutions"] = d["left_ticks"] / config.get("cpr_left", 2785.0)
    d["right_revolutions"] = d["right_ticks"] / config.get("cpr_right", 2771.0)
    return d


class Monitor:
    """CSV log and terminal display; no transport writes to the MCU."""
    def __init__(self, out_dir, print_interval):
        self.out_dir = Path(out_dir)
        self.out_dir.mkdir(parents=True, exist_ok=False)
        self.print_interval = print_interval
        self.config = {}
        self.waypoints = set()
        self.boot = 0
        self.last_sequence = None
        self.last_print = 0.0
        self.last_state = None
        self.missing_frames = 0
        self.valid_packets = 0
        self.last_packet_at = time.monotonic()
        self.files = {}
        self.writers = {}
        derived = ("nominal_mm", "configured_trim_mm", "encoder_residual_mm",
                   "turn_executed", "turn_residual_deg", "left_revolutions",
                   "right_revolutions")
        for kind, name in ((1, "live"), (2, "waypoints"), (3, "config")):
            handle = (self.out_dir / f"{name}.csv").open("w", newline="",
                                                        encoding="utf-8-sig")
            self.files[kind] = handle
            columns = ["pc_time", "boot", "sequence"] + [
                       key for key, _ in SCHEMAS[kind]]
            if kind == 2:
                columns.extend(derived)
            writer = csv.DictWriter(handle, fieldnames=columns)
            writer.writeheader()
            self.writers[kind] = writer

    def close(self):
        for handle in self.files.values():
            handle.close()

    def process(self, kind, sequence, d):
        if self.last_sequence is not None:
            delta = (sequence - self.last_sequence) & 0xffffffff
            if delta == 0:
                return
            if delta >= 0x80000000:
                self.boot += 1
                self.config = {}
                self.last_state = None
                print("[MCU] Sequence restarted; possible reset.")
            elif delta > 1:
                self.missing_frames += delta - 1
                print(f"[LINK] Missing {delta-1} frame(s), total={self.missing_frames}")
        self.last_sequence = sequence
        self.valid_packets += 1
        self.last_packet_at = time.monotonic()
        if kind == 2:
            key = self.boot, d["run_start_ms"], d["waypoint"]
            if key in self.waypoints:
                return
            self.waypoints.add(key)
            d = waypoint_values(d, self.config)
        if kind == 4 and kind not in self.writers:
            handle = (self.out_dir / "dynamic.csv").open("w", newline="", encoding="utf-8-sig")
            self.files[kind] = handle
            self.writers[kind] = csv.DictWriter(handle,fieldnames=["pc_time","boot","sequence"]+[n for n,_ in DYNAMIC_FIELDS])
            self.writers[kind].writeheader()
        row = {"pc_time": datetime.now().isoformat(timespec="milliseconds"),
               "boot": self.boot, "sequence": sequence, **d}
        self.writers[kind].writerow(row)
        self.files[kind].flush()
        if kind == 3:
            first = not self.config
            self.config = d
            if first:
                print(f"[CONFIG] UART {d['baud']} baud, live {d['period_ms']}ms, "
                      f"{d['max_segments']} segments, cruise {d['cruise_rpm']:.1f}RPM, "
                      f"PWM cap {d['pwm_cap']}, ToF stale {d['tof_stale_ms']}ms")
        elif kind == 2:
            turn = (f"{d['actual_turn_deg']:+.2f}/{d['commanded_turn_deg']:+.2f}deg "
                    f"(residual {d['turn_residual_deg']:+.2f}deg)"
                    if d["turn_executed"] else "turn skipped")
            print(f"\n[WAYPOINT W{d['waypoint']} PASS] {d['duration_ms']/1000:.2f}s "
                  f"| actual/target {d['actual_mm']:.2f}/{d['target_mm']:.2f}mm "
                  f"| encoder residual {d['encoder_residual_mm']:+.2f}mm "
                  f"| target minus nominal (trim/correction) {d['configured_trim_mm']:+.2f}mm\n"
                  f"  {turn} | ticks L/R={d['left_ticks']}/{d['right_ticks']} "
                  f"| turns L/R={d['left_revolutions']:.3f}/{d['right_revolutions']:.3f} "
                  f"| peak PWM={d['peak_left_pwm']}/{d['peak_right_pwm']}\n"
                  f"  odometry local x/y={d['x_m']*1000:.1f}/{d['y_m']*1000:.1f}mm "
                  f"| holds/resumes total={d['hold_count']}/{d['resume_count']}\n")
        elif kind == 4:
            print(f"[REPLAN] {label(DYNAMIC_STATE,d['dyn_state'])} / {label(DYNAMIC_REASON,d['dyn_reason'])} "
                  f"| plan={d['plan_serial']} node={d['path_index']}/{d['path_count']} hits={d['hit_count']}")
        else:
            key = (d["route_state"], d["route_reason"], d["phase"],
                   d["segment"], d["motion_state"], d["nav_state"],
                   d["hold_count"], d["start_state"], d["sensor_state"])
            now = time.monotonic()
            if key != self.last_state or now - self.last_print >= self.print_interval:
                print(live_text(d))
                if self.last_state is None or d["sensor_state"] != self.last_state[8]:
                    print(f"  [SENSOR] {label(SENSOR_STATE,d['sensor_state'])} "
                          f"cause={label(SENSOR_CAUSE,d['sensor_cause'])} "
                          f"last_quality={label(QUALITY_FAULT,d['gyro_quality_fault'])} "
                          f"i2c=0x{d['i2c_error']:08x} source={d['i2c_source']} "
                          f"lines={d['i2c_lines']} result={label(RECOVERY_RESULT,d['recovery_result'])} "
                          f"attempt/success/fail={d['recovery_attempts']}/"
                          f"{d['recovery_successes']}/{d['recovery_failures']}")
                if d["hold_count"] and (self.last_state is None or
                                        d["hold_count"] != self.last_state[6]):
                    print(f"  [HOLD TRACE] W{d['last_hold_segment']} "
                          f"front={d['last_hold_mm']}mm valid={d['last_hold_valid']} "
                          f"age={age_text(d['last_hold_age_ms'])}ms "
                          f"range={label(RANGE, d['last_hold_range'])}")
                self.last_state, self.last_print = key, now


async def scan(timeout):
    from bleak import BleakScanner
    devices = await BleakScanner.discover(timeout=timeout, return_adv=True)
    print("MAC ADDRESS          NAME                       RSSI")
    for _, (device, adv) in sorted(devices.items(), key=lambda item: item[0]):
        print(f"{device.address:20} {adv.local_name or device.name or '(unknown)':26} "
              f"{adv.rssi}")
    if not devices:
        print("No BLE advertisements found. Check Bluetooth and module power.")


async def connect_once(args, monitor):
    from bleak import BleakClient, BleakScanner
    device = await BleakScanner.find_device_by_address(args.mac, timeout=args.timeout)
    if device is None:
        raise RuntimeError(f"BLE MAC {args.mac} not found. Run --scan.")
    queue = asyncio.Queue(maxsize=512)
    dropped_chunks = 0

    def notify(characteristic, data):
        nonlocal dropped_chunks
        try:
            queue.put_nowait((characteristic.handle, bytes(data)))
        except asyncio.QueueFull:
            dropped_chunks += 1

    async with BleakClient(device, timeout=args.timeout) as client:
        print(f"[BLE] Connected {device.address} ({device.name or 'unknown'})")
        candidates = [c for service in client.services for c in service.characteristics
                      if "notify" in c.properties or "indicate" in c.properties]
        if args.uuid:
            wanted = args.uuid.lower()
            if len(wanted) == 4 and all(c in "0123456789abcdef" for c in wanted):
                wanted = f"0000{wanted}-0000-1000-8000-00805f9b34fb"
            candidates = [c for c in candidates if c.uuid.lower() == wanted
                          or str(c.handle) == args.uuid]
        if not candidates:
            raise RuntimeError("No matching GATT notify/indicate characteristic. "
                               "A Classic-only HC-05 cannot use this BLE monitor.")
        # Subscribe to candidates without writing application data. Each GATT
        # stream gets its own parser; only RBT5 frames are recognized.
        candidates.sort(key=lambda c: c.uuid.lower() not in UART_NOTIFY_UUIDS)
        parsers = {}
        for characteristic in candidates:
            try:
                await client.start_notify(characteristic, notify)
            except Exception as exc:
                print(f"[BLE] Cannot subscribe {characteristic.uuid}: {exc}")
                continue
            parsers[characteristic.handle] = StreamParser()
            print(f"[BLE] Notify {characteristic.uuid} handle={characteristic.handle}")
        if not parsers:
            raise RuntimeError("No subscriptions succeeded. Try --uuid or check BLE module.")
        active_handle = None
        last_notice = time.monotonic()
        last_dropped = 0
        previous_crc = 0
        while client.is_connected or not queue.empty():
            try:
                handle, data = await asyncio.wait_for(queue.get(), 0.5)
            except asyncio.TimeoutError:
                handle = None
            if handle in parsers and (active_handle is None or handle == active_handle):
                packets = parsers[handle].feed(data)
                if packets:
                    if active_handle is None:
                        active_handle = handle
                        print(f"[BLE] R15 telemetry confirmed on handle={handle}")
                    for packet in packets:
                        monitor.process(*packet)
            now = time.monotonic()
            if now - last_notice >= 5:
                crc_errors = sum(parser.crc_errors for parser in parsers.values())
                if crc_errors != previous_crc or dropped_chunks != last_dropped:
                    print(f"[LINK] CRC errors={crc_errors}, PC chunks dropped={dropped_chunks}")
                    previous_crc, last_dropped = crc_errors, dropped_chunks
                if now - monitor.last_packet_at >= 5:
                    print("[BLE] No valid frame yet; check MCU TX PA9 -> module RXD, "
                          "38400 data baud and UART BLE characteristic.")
                last_notice = now
    print("[BLE] Disconnected")


async def run(args):
    if args.scan:
        await scan(args.timeout)
        return
    folder = args.out_dir or Path("logs") / datetime.now().strftime("%Y%m%d_%H%M%S")
    monitor = Monitor(folder, args.print_interval)
    print(f"[LOG] CSV files: {Path(folder).resolve()}")
    try:
        while True:
            try:
                await connect_once(args, monitor)
            except Exception as exc:
                print(f"[BLE] {type(exc).__name__}: {exc}", file=sys.stderr)
                if isinstance(exc, ModuleNotFoundError) or not args.reconnect:
                    raise
            if not args.reconnect:
                break
            print("[BLE] Reconnecting in 3s (Ctrl+C to stop) ...")
            await asyncio.sleep(3)
    finally:
        monitor.close()
        print(f"[LOG] {monitor.valid_packets} valid packets; "
              f"{monitor.missing_frames} missing sequence(s)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--scan", action="store_true", help="list advertising BLE devices")
    mode.add_argument("--mac", help="BLE MAC address, e.g. AA:BB:CC:DD:EE:FF")
    parser.add_argument("--uuid", help="notify characteristic UUID or decimal handle")
    parser.add_argument("--timeout", type=float, default=10)
    parser.add_argument("--out-dir", type=Path, help="directory for CSV logs")
    parser.add_argument("--print-interval", type=float, default=0.5,
                        help="terminal refresh seconds (CSV logs all frames)")
    parser.add_argument("--reconnect", action="store_true", help="retry dropped connections")
    args = parser.parse_args()
    if args.timeout <= 0 or args.print_interval < 0:
        parser.error("timeout must be >0 and print interval >=0")
    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nStopped.")
    except ModuleNotFoundError as exc:
        print(f"Missing dependency: {exc}. Run: py -m pip install -r requirements.txt")
        return 1
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

