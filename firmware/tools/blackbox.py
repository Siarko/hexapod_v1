#!/usr/bin/env python3
"""Black box files of the robot (firmware/src/blackbox/record.h, docs/firmware.md "Black box").

  tools/blackbox.py list [-h]                 the recordings on the robot: start date and time, length, size
                                              (-h: human readable sizes); over Wi-Fi, $HEXAPOD_HOST or 192.168.4.1
  tools/blackbox.py pull [local_dir]          download them (default firmware/blackbox - the simulator looks there);
                                              recordings already here are skipped, a different one with a taken
                                              name (a new card starts at 00001 again) goes to 00001-1.hbb
  tools/blackbox.py summary <file.hbb>        what happened: modes, postures, stalls, slow ticks, battery, marks
  tools/blackbox.py csv <file.hbb> [out]      every tick as CSV (default <file>.csv), events as <out>-events.csv

  --serial [port] with list / pull: over the USB serial port instead of Wi-Fi ($HEXAPOD_SERIAL or
  /dev/ttyUSB0; firmware src/web/serialLink.h) - slower (~60 KB/s)

Python standard library only.
"""
import csv
import datetime
import json
import math
import os
import struct
import subprocess
import sys
import urllib.request

HEADER_SIZE = 512
RECORD_SIZES = {1: 80, 2: 80, 3: 80, 4: 96}   # by format version
RECORD_SIZE = RECORD_SIZES[4]                  # the largest: enough to read a header and its first record
LEGS = 6
TICK, EVENT, SYSTEM = 1, 2, 3
MAGIC = b"HEXBB\0\0\0"

# record.h - change both together (test_blackbox checks the offsets)
HEADER = struct.Struct("<8sHHHHII32s18f18B6Bq")   # ... firmwareLeg, startUnixMs (0 = unknown)
TICK_RECORD = {1: struct.Struct("<BBBBIBB4bBBHh4f18hHHHH"),    # version 1: dropped 16 bit
               2: struct.Struct("<BBBBIBB4bBBHh4f18hHHHBB"),   # version 2: dropped 8 bit, governor x 200
               3: struct.Struct("<BBBBIBB4bBBHh4f18hHbbHBB"),  # version 3: roll, pitch (0.5 deg) for battery min
               # version 4: flags2, crawlNext, the planner's velocity (0.1 mm/s, mrad/s), height rate (0.1 mm/s)
               # since 2026-10-25 the former 6 reserved bytes: the IMU's up vector x, y (x 30000; z's sign a flag), yaw rate
               # (mrad/s); FLAG2_IMU (the firmware of that morning): roll, pitch (0.0001 rad) instead
               4: struct.Struct("<BBBBIBB4bBBHh4f18hHbbHBBBb3hh3h")}
EVENT_RECORD = {80: struct.Struct("<BBHIii64s"), 96: struct.Struct("<BBHIii80s")}
# version 4, once a second: controller, wifiClients, ms, heap free / min / largest, idle x2 (1/1000), stackFree x4,
# loopMaxUs, sdWriteMaxMs, sdFlushMaxMs, queueMax, overruns, dropped
SYSTEM_RECORD = struct.Struct("<BBBBIIII2H4HHHHHIIH46x")

MODES = ["menu", "walkStarting", "walk", "manualStarting", "manual", "calibration", "servoTest", "settings"]
POSTURES = ["resting", "standingUp", "standing", "lyingDown", "raisingLegs", "loweringLegs"]
GAIT_MODES = (MODES.index("walk"), MODES.index("manual"))   # the gait's posture means something
FLAGS = {1: "fresh", 2: "active", 4: "manualDriver", 8: "batteryValid", 16: "batteryLow", 32: "gaitStarted",
         64: "quadruped", 128: "dance"}
FLAGS2 = {1: "tilt", 2: "imuRollPitch", 4: "imu", 8: "imuDown", 16: "level"}
EVENT_IMU_STATES = ["upright", "tipped", "upsideDown"]
IMU_LEVEL_REASONS = ["", "notLying", "moving", "notFlat", "noImu", "notSaved"]
SERVOS_OFF = ["", "tipped over", "tilt not held"]
LINK_EVENTS = ["", "WebSocket connected", "WebSocket disconnected", "WebSocket error", "Wi-Fi station joined",
               "Wi-Fi station left", "WebSocket closed (too many clients)"]
# EV_HEALTH's a (firmware diagnostics/health.h Problem, its robotState code)
HEALTH_PROBLEMS = ["lowMemory", "wifiStarved", "wifiDown", "sdMissing", "sdErrors", "blackboxDropping", "imu",
                   "batteryLow", "overruns", "controllerLost", "servosOff", "restarted"]
USABLE_TILT = 60   # deg: roll / pitch (Euler angles) only up to this tilt (firmware imuFrame.h)


def imu_from_up(up, yaw_rate):
    """The IMU's reading from its up vector in the body frame: tilt from vertical, roll / pitch while usable (deg)"""
    x, y, z = up
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, z))))
    usable = tilt <= USABLE_TILT
    return {"up": up, "tilt": tilt, "yawRate": math.degrees(yaw_rate),
            "roll": math.degrees(math.atan2(-x, z)) if usable else None,
            "pitch": math.degrees(math.atan2(y, math.hypot(x, z))) if usable else None}
CONTROLLERS = ["none", "serial", "simulator", "app"]
TASKS = ["loop", "web", "blackbox", "asyncTcp", "imu"]   # imu since 2026-10-25 (older: "-")
EVENTS = {1: "session", 2: "modeRequest", 3: "gaitStart", 4: "manualReturn", 5: "clock", 6: "mark",
          7: "invalidLegs", 8: "text", 9: "RESET", 10: "controllerLost", 11: "imuState", 12: "imuLevel",
          13: "servosOff", 14: "link", 15: "health"}
CONTROLLER_LOST = {1: "nothing from the controller for 10 s: lying down", 2: "lying: the menu",
                   3: "lying down timed out: the menu"}
RESET_REASONS = ["unknown", "power on", "external pin", "software", "panic", "interrupt watchdog", "task watchdog",
                 "other watchdog", "deep sleep", "BROWNOUT", "SDIO"]
LEG_NAMES = ["LF", "LM", "LB", "RB", "RM", "RF"]
JOINT_NAMES = ["coxa", "femur", "tibia"]

# the remote's sticks -> body speed: firmware gait/stickCommand.h (Gait::StickCommand, also the simulator's)
MAX_SPEED, MIN_SPEED_LIMIT, DEADZONE = 160, 20, 5
PERIOD_US = 20000


def name(table, value):
    if isinstance(table, dict):
        return table.get(value, str(value))
    return table[value] if 0 <= value < len(table) else str(value)


def read(path):
    """-> (header dict, ticks [dict], events [dict], system [dict] - version 4)"""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < HEADER_SIZE or data[:8] != MAGIC:
        sys.exit(f"{path}: not a black box file")
    h = HEADER.unpack_from(data, 0)
    header = {"version": h[1], "session": h[5], "startMs": h[6],
              "build": h[7].split(b"\0")[0].decode(errors="replace"),
              "offsetDeg": h[8:26], "inverted": h[26:44], "firmwareLeg": h[44:50], "startUnixMs": h[50]}
    version, size = header["version"], h[3]
    if version not in TICK_RECORD or size != RECORD_SIZES[version]:
        sys.exit(f"{path}: format version {version}, record {size} B - this decoder reads versions 1-4")
    tick_record = TICK_RECORD[version]
    ticks, events, system = [], [], []
    end = len(data) - (len(data) - HEADER_SIZE) % size   # a power loss can cut the last record
    for offset in range(HEADER_SIZE, end, size):
        kind = data[offset]
        if kind == TICK:
            v = tick_record.unpack_from(data, offset)
            if version >= 4:
                v4, v = v[-9:], v[:-9]
            ticks.append({"mode": v[1], "posture": v[2], "swinging": v[3], "ms": v[4], "driven": v[5],
                          "flags": v[6], "sticks": v[7:11], "maxSpeed": v[11], "stepHeight": v[12],
                          "speedScale": v[13] / 1000, "margin": v[14] / 10, "pose": v[15:19],
                          "joints": [j / 10 for j in v[19:37]], "batteryV": v[37] / 1000,
                          "batteryMinV": v[38] / 1000 if header["version"] < 3 else None,
                          "roll": v[38] / 2 if header["version"] >= 3 else 0.0,
                          "pitch": v[39] / 2 if header["version"] >= 3 else 0.0,
                          "workUs": v[-3] if header["version"] >= 2 else v[39],
                          "dropped": v[-2] if header["version"] >= 2 else v[40],
                          "governor": v[-1] / 200 if header["version"] >= 2 else 1.0})
            # version 4: the planner's own command; older: None (commanded_speed falls back to the sticks)
            ticks[-1].update({"flags2": v4[0], "crawlNext": v4[1], "velocity": (v4[2] / 10, v4[3] / 10, v4[4] / 1000),
                              "heightSpeed": v4[5] / 10} if version >= 4 else
                             {"flags2": 0, "crawlNext": -1, "velocity": None, "heightSpeed": None})
            # the IMU (imu_from_up: up vector, tilt, roll / pitch, yaw rate - degrees); None: no reading
            f2 = ticks[-1]["flags2"] if version >= 4 else 0
            if f2 & 4:
                x, y = v4[6] / 30000, v4[7] / 30000
                z = math.sqrt(max(0.0, 1 - x * x - y * y)) * (-1 if f2 & 8 else 1)
                ticks[-1]["imu"] = imu_from_up((x, y, z), v4[8] / 1000)
            elif f2 & 2:   # roll / pitch, rad: the up vector of roll then pitch
                r, p = v4[6] / 10000, v4[7] / 10000
                ticks[-1]["imu"] = imu_from_up((-math.sin(r) * math.cos(p), math.sin(p), math.cos(r) * math.cos(p)),
                                               v4[8] / 1000)
            else:
                ticks[-1]["imu"] = None
        elif kind == EVENT:
            v = EVENT_RECORD[size].unpack_from(data, offset)
            events.append({"code": v[1], "ms": v[3], "a": v[4], "b": v[5],
                           "text": v[6].split(b"\0")[0].decode(errors="replace")})
        elif kind == SYSTEM and version >= 4:
            v = SYSTEM_RECORD.unpack_from(data, offset)
            system.append({"controller": v[1], "wifiClients": v[2], "ms": v[4], "heapFree": v[5], "heapMin": v[6],
                           "heapLargest": v[7], "idle": (v[8] / 1000, v[9] / 1000), "stackFree": v[10:14] + (v[20] if v[20] != 0 else 0xFFFF,),
                           "loopMaxUs": v[14], "sdWriteMaxMs": v[15], "sdFlushMaxMs": v[16], "queueMax": v[17],
                           "overruns": v[18], "dropped": v[19]})
        elif kind != 0:   # 0: padding where a reset cut a record (appended after the next boot)
            print(f"warning: unknown record type {kind} at byte {offset}", file=sys.stderr)
    # version 3 has no battery minimum: the lowest reading over the last second, like the firmware's
    window = []
    for t in ticks:
        if t["batteryMinV"] is None:
            window.append(t)
            while window[0]["ms"] < t["ms"] - 1000:
                window.pop(0)
            t["batteryMinV"] = min(w["batteryV"] for w in window)
    return header, ticks, events, system


def four_legs_swings(ticks):
    """Walking on four legs (quadruped flag, a command): every swing of a stance leg - the leg, the IMU's tilt excursion
    from the lift (max |delta roll|, |delta pitch| until it lands, deg; None without the IMU), the planner's margin at
    the lift and its least during the swing (mm)"""
    swings, open_ = [], {}
    for a, b in zip(ticks, ticks[1:]):
        quad = b["mode"] == 2 and b["flags"] & 64
        if not quad:
            open_.clear()
            continue
        for leg in range(LEGS):
            bit = 1 << leg
            if not a["swinging"] & bit and b["swinging"] & bit:
                imu = a.get("imu")
                open_[leg] = {"leg": leg, "ms": b["ms"], "lift_margin": b["margin"], "least_margin": b["margin"],
                              "base": (imu["roll"], imu["pitch"]) if imu and imu["roll"] is not None else None,
                              "roll": 0.0, "pitch": 0.0, "moving": commanded_speed(b) > 0 or abs(b["sticks"][0]) > 10}
            elif leg in open_:
                swing = open_[leg]
                swing["least_margin"] = min(swing["least_margin"], b["margin"])
                imu = b.get("imu")
                if swing["base"] and imu and imu["roll"] is not None:
                    swing["roll"] = max(swing["roll"], abs(imu["roll"] - swing["base"][0]))
                    swing["pitch"] = max(swing["pitch"], abs(imu["pitch"] - swing["base"][1]))
                if not b["swinging"] & bit:
                    swings.append(open_.pop(leg))
    return [w for w in swings if w["moving"]]


def four_legs(ticks):
    """The summary's four legs block: the walking speed and how much the robot rocks at each step (2026-10-26: the
    periodic crawl tipped 5-8 deg towards the lifted leg's corner)"""
    quad = [t for t in ticks if t["mode"] == 2 and t["flags"] & 64]
    swings = four_legs_swings(ticks)
    if not swings:
        return
    print("\nfour legs (walking):")
    moving = [t for t in quad if commanded_speed(t) > 0]
    if len(moving) > 1:
        distance = sum(math.hypot(b["pose"][0] - a["pose"][0], b["pose"][1] - a["pose"][1])
                       for a, b in zip(quad, quad[1:]) if commanded_speed(b) > 0)
        asked = sum(commanded_speed(t) for t in moving) / len(moving)
        seconds = len(moving) * PERIOD_US / 1e6
        print(f"  speed {distance / seconds:.1f} mm/s over {seconds:.0f} s (commanded {asked:.0f} mm/s on average)")
    print("  rocking per step - the IMU's tilt from the lift until the leg lands, deg (median / worst);"
          " the margin at the lift / least, mm:")
    for leg in range(LEGS):
        mine = [w for w in swings if w["leg"] == leg]
        if not mine:
            continue
        tilt = sorted(max(w["roll"], w["pitch"]) for w in mine if w["base"])
        roll = sorted(w["roll"] for w in mine if w["base"])
        pitch = sorted(w["pitch"] for w in mine if w["base"])
        lift = sorted(w["lift_margin"] for w in mine)
        least = min(w["least_margin"] for w in mine)
        imu = (f"tilt {tilt[len(tilt) // 2]:4.1f} / {tilt[-1]:4.1f}  (roll {roll[len(roll) // 2]:.1f}, pitch"
               f" {pitch[len(pitch) // 2]:.1f})" if tilt else "no IMU")
        print(f"    {LEG_NAMES[leg]}: {len(mine):3d} steps  {imu}  margin {lift[len(lift) // 2]:.1f} / {least:.1f}")


def commanded_speed(t):
    """Body speed asked for, mm/s - 0 when not fresh: version 4 the planner's own (after the governor and the
    acceleration limit); older from the sticks (a copy of firmware Gait::StickCommand, the stick mode TILT unknown)"""
    if not t["flags"] & 1 or t["mode"] != 2:
        return 0.0
    if t["velocity"] is not None:
        return math.hypot(t["velocity"][0], t["velocity"][1])
    limit = MAX_SPEED if t["maxSpeed"] == 0 else min(MAX_SPEED, max(MIN_SPEED_LIMIT, t["maxSpeed"]))
    axis = [0 if abs(s) < DEADZONE else s / 100 for s in t["sticks"]]
    vx, vy = axis[2] * limit, axis[1] * limit
    return min(limit, math.hypot(vx, vy))


def wall_clock(events, header=None):
    """-> function robot ms -> local date and time string, or None without the remote's clock"""
    offset = None
    for e in events:
        if e["code"] == 5:
            offset = ((e["a"] << 32) | (e["b"] & 0xFFFFFFFF)) - e["ms"]
            break
    if offset is None and header and header["startUnixMs"]:
        offset = header["startUnixMs"] - header["startMs"]
    if offset is None:
        return None
    return lambda ms: datetime.datetime.fromtimestamp((ms + offset) / 1000).strftime("%Y-%m-%d %H:%M:%S")


def at(ms, start, clock):
    text = f"{(ms - start) / 1000:8.2f} s"
    return f"{text} ({clock(ms)})" if clock else text


def stalls(ticks):
    """
    Stretches of >= 1 s where the body got < 10 % of the commanded distance (the sweep's metric) while
    standing and the planner held it back (mean speed scale < 0.5) - reversing (the acceleration limit:
    ~1.6 s from +160 to -160 mm/s) or standing up moves little too, but is no stall
    """
    found, begin = [], None
    window = 50
    for k in range(window, len(ticks)):
        a, b = ticks[k - window], ticks[k]
        if b["ms"] - a["ms"] > 1500:      # a gap (the menu at 1 Hz): not continuous
            stuck = False
        else:
            wanted = sum(commanded_speed(t) for t in ticks[k - window:k]) * 0.02
            moved = math.hypot(b["pose"][0] - a["pose"][0], b["pose"][1] - a["pose"][1])
            window_ticks = ticks[k - window:k]
            held = sum(t["speedScale"] for t in window_ticks) / window < 0.5
            standing = all(t["posture"] == 2 for t in window_ticks)
            stuck = wanted > 20 and moved < 0.1 * wanted and held and standing
        if stuck and begin is None:
            begin = a["ms"]
        if not stuck and begin is not None:
            found.append((begin, a["ms"]))
            begin = None
    if begin is not None:
        found.append((begin, ticks[-1]["ms"]))
    return found


def summary(path):
    header, ticks, events, system = read(path)
    clock = wall_clock(events, header)
    start = ticks[0]["ms"] if ticks else header["startMs"]
    print(f"{os.path.basename(path)}: session {header['session']}, firmware built {header['build']}")
    if ticks:
        print(f"{len(ticks)} ticks, {len(events)} events, {(ticks[-1]['ms'] - start) / 1000:.1f} s"
              + (f", from {clock(start)}" if clock else " (no remote clock - times from the start)"))
    for e in events:
        if e["code"] == 1:
            print(f"boot: reset reason {name(RESET_REASONS, e['a'])}" + (" <- the power dipped" if e["a"] == 9 else ""))

    print("\ntimeline:")
    last = None
    for t in ticks:
        state = (name(MODES, t["mode"]), name(POSTURES, t["posture"]) if t["mode"] in GAIT_MODES else "")
        if state != last:
            print(f"  {at(t['ms'], start, clock)}  {state[0]} {state[1]}")
            last = state
    for e in events:
        if e["code"] in (1, 5):
            continue
        detail = {2: lambda: f"{name(MODES, e['a'])} {'accepted' if e['b'] else 'REFUSED'}",
                  3: lambda: "started" if e["a"] else "NO START POSE",
                  6: lambda: f"#{e['a']} {e['text']}",
                  7: lambda: "legs " + (",".join(LEG_NAMES[i] for i in range(LEGS) if e["a"] >> i & 1) or "all driven again"),
                  9: lambda: f"the robot reset here ({name(RESET_REASONS, e['a'])}); the last {e['b']} records"
                             " came from RTC memory after the next boot",
                  10: lambda: CONTROLLER_LOST.get(e["a"], str(e["a"])),
                  11: lambda: f"{name(EVENT_IMU_STATES, e['a'])}, tilt {e['b'] / 10:.1f} deg",
                  12: lambda: ("done" if e["a"] else "FAILED " + name(IMU_LEVEL_REASONS, e["b"])) + f" ({e['text']})",
                  13: lambda: f"SERVOS OFF: {name(SERVOS_OFF, e['a'])} ({e['b'] / 10:.0f} deg)",
                  14: lambda: f"{name(LINK_EVENTS, e['a'])} {e['text']}, heap {e['b'] / 1024:.0f} KB",
                  15: lambda: ("PROBLEM " if e["b"] else "cleared ") + f"{name(HEALTH_PROBLEMS, e['a'])}: {e['text']}"
                  }.get(e["code"], lambda: e["text"])()
        print(f"  {at(e['ms'], start, clock)}  * {name(EVENTS, e['code'])}: {detail}")

    print("\nproblems:")
    problems = 0
    for e in events:
        if e["code"] == 9:
            print(f"  the robot RESET at {at(e['ms'], start, clock)}: {name(RESET_REASONS, e['a'])}"
                  + (" - the power dipped (battery / UBEC)" if e["a"] == 9 else ""))
            problems += 1
    for begin, end in stalls(ticks):
        print(f"  stall {at(begin, start, clock)} for {(end - begin) / 1000:.1f} s")
        problems += 1
    slow = [t for t in ticks if t["workUs"] > PERIOD_US]
    if slow:
        worst = max(slow, key=lambda t: t["workUs"])
        print(f"  {len(slow)} ticks over 20 ms, worst {worst['workUs'] / 1000:.1f} ms at {at(worst['ms'], start, clock)}")
        problems += 1
    # stretches without a fresh command while driving (the robot gets centred sticks then); one tick long
    # ones were a firmware bug until 2026-10-19 (a command arriving during the tick counted as stale)
    driving = [t for t in ticks if t["mode"] in (2, 4)]
    quiet, begin = [], None
    for a, b in zip(driving, driving[1:]):
        if a["flags"] & 1 and not b["flags"] & 1:
            begin = b["ms"]
        if begin is not None and b["flags"] & 1:
            quiet.append(b["ms"] - begin)
            begin = None
    if quiet:
        print(f"  remote went quiet {len(quiet)}x, longest {max(quiet) / 1000:.2f} s"
              f" (no fresh command - the robot gets centred sticks)")
        problems += 1
    appeared = [e for e in events if e["code"] == 15 and e["b"]]
    if appeared:
        print(f"  the robot reported {len(appeared)} problem(s): "
              + ", ".join(f"{e['text']} at {at(e['ms'], start, clock)}" for e in appeared[:8])
              + (" ..." if len(appeared) > 8 else ""))
        problems += 1
    if ticks and ticks[-1]["dropped"]:
        print(f"  {ticks[-1]['dropped']} records lost (the SD card was too slow)")
        problems += 1
    # the speed governor (firmware since 2026-10-19): how long and how much it slowed a commanded walk
    walking = [t for t in ticks if commanded_speed(t) > 0]
    limited = [t for t in walking if t["governor"] < 0.97]
    if limited:
        low = min(limited, key=lambda t: t["governor"])
        print(f"  speed governor: limited {len(limited) * 100 // len(walking)} % of the walking time, down to"
              f" {low['governor'] * 100:.0f} % at {at(low['ms'], start, clock)} (height {low['pose'][2]:.0f} mm)"
              " - the legs could not keep up with more (not a fault)")
    battery = [t for t in ticks if t["flags"] & 8]
    if battery:
        low = min(battery, key=lambda t: t["batteryMinV"])
        print(f"  battery: lowest {low['batteryMinV']:.2f} V at {at(low['ms'], start, clock)}"
              f" ({name(MODES, low['mode'])} {name(POSTURES, low['posture'])}), first {battery[0]['batteryV']:.2f} V,"
              f" last {battery[-1]['batteryV']:.2f} V")
    if not problems:
        print("  none")
    four_legs(ticks)
    if system:
        print("\nsystem (once a second):")
        low = min(system, key=lambda s: s["heapFree"])
        print(f"  heap: lowest free {low['heapFree'] // 1024} KB at {at(low['ms'], start, clock)}, least since boot"
              f" {system[-1]['heapMin'] // 1024} KB, smallest largest block {min(s['heapLargest'] for s in system) // 1024} KB")
        for core in (0, 1):
            busy = min(system, key=lambda s: s["idle"][core])
            print(f"  core {core}: idle {sum(s['idle'][core] for s in system) / len(system) * 100:.0f} % on average,"
                  f" least {busy['idle'][core] * 100:.0f} % at {at(busy['ms'], start, clock)}")
        stacks = ", ".join(f"{TASKS[i]} {system[-1]['stackFree'][i]} B" if system[-1]["stackFree"][i] != 0xFFFF
                           else f"{TASKS[i]} -" for i in range(len(TASKS)))
        print(f"  least free stack: {stacks}")
        print(f"  slowest tick {max(s['loopMaxUs'] for s in system) / 1000:.1f} ms, overruns {system[-1]['overruns']},"
              f" black box queue at most {system[-1]['queueMax']} records, slowest SD write"
              f" {max(s['sdWriteMaxMs'] for s in system)} ms / flush {max(s['sdFlushMaxMs'] for s in system)} ms")
        controllers = []
        for s in system:
            c = (name(CONTROLLERS, s["controller"]), s["wifiClients"])
            if not controllers or controllers[-1][1] != c:
                controllers.append((s["ms"], c))
        print("  controller: " + ", ".join(f"{c[0]} ({c[1]} Wi-Fi) from {(ms - start) / 1000:.0f} s" for ms, c in controllers))


def imu_columns(imu):
    if imu is None:
        return [""] * 7
    num = lambda v, d: "" if v is None else f"{v:.{d}f}"
    return [*(f"{c:.4f}" for c in imu["up"]), num(imu["tilt"], 2), num(imu["roll"], 2), num(imu["pitch"], 2),
            num(imu["yawRate"], 1)]


def to_csv(path, out=None):
    header, ticks, events, system = read(path)
    out = out or os.path.splitext(path)[0] + ".csv"
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        joints = [f"{LEG_NAMES[i // 3]}_{JOINT_NAMES[i % 3]}" for i in range(LEGS * 3)]
        w.writerow(["ms", "mode", "posture", "flags", "leftX", "leftY", "rightX", "rightY", "maxSpeed", "stepHeight",
                    "commandedSpeed", "governor", "speedScale", "stabilityMargin", "x", "y", "z", "yaw", "rollDeg", "pitchDeg",
                    "swinging", "driven"]
                   + joints + ["batteryV", "batteryMinV", "workUs", "dropped", "crawlNext", "vx", "vy", "yawRate",
                               "heightSpeed", "imuUpX", "imuUpY", "imuUpZ", "imuTiltDeg", "imuRollDeg", "imuPitchDeg",
                               "imuYawRateDeg"])
        for t in ticks:
            w.writerow([t["ms"], name(MODES, t["mode"]), name(POSTURES, t["posture"]),
                        "|".join([n for bit, n in FLAGS.items() if t["flags"] & bit]
                                 + [n for bit, n in FLAGS2.items() if t["flags2"] & bit]), *t["sticks"], t["maxSpeed"],
                        t["stepHeight"], f"{commanded_speed(t):.1f}", t["governor"], t["speedScale"], t["margin"],
                        *(f"{p:.2f}" for p in t["pose"]), t["roll"], t["pitch"], f"{t['swinging']:06b}", f"{t['driven']:06b}", *t["joints"],
                        t["batteryV"], t["batteryMinV"], t["workUs"], t["dropped"], t["crawlNext"],
                        *(t["velocity"] or ("", "", "")), "" if t["heightSpeed"] is None else t["heightSpeed"],
                        *imu_columns(t["imu"])])
    events_out = os.path.splitext(out)[0] + "-events.csv"
    with open(events_out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["ms", "event", "a", "b", "text"])
        for e in events:
            w.writerow([e["ms"], name(EVENTS, e["code"]), e["a"], e["b"], e["text"]])
    note = ""
    if system:
        system_out = os.path.splitext(out)[0] + "-system.csv"
        with open(system_out, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["ms", "controller", "wifiClients", "heapFree", "heapMin", "heapLargest", "idle0", "idle1"]
                       + [f"stackFree_{t}" for t in TASKS]
                       + ["loopMaxUs", "sdWriteMaxMs", "sdFlushMaxMs", "queueMax", "overruns", "dropped"])
            for s in system:
                w.writerow([s["ms"], name(CONTROLLERS, s["controller"]), s["wifiClients"], s["heapFree"], s["heapMin"],
                            s["heapLargest"], *s["idle"], *s["stackFree"], s["loopMaxUs"], s["sdWriteMaxMs"],
                            s["sdFlushMaxMs"], s["queueMax"], s["overruns"], s["dropped"]])
        note = f"; {system_out}: {len(system)} system records"
    print(f"{out}: {len(ticks)} ticks; {events_out}: {len(events)} events{note}")


# where pull puts the recordings and the simulator's Blackbox mode looks: firmware/blackbox
LOCAL_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "blackbox")


def recording_key(data):
    """What tells recordings apart (a new SD card numbers them from 00001 again): the header's random id
    (firmware since 2026-10-20); older files: the header (without startUnixMs - filled in later) and the
    session event after it. None if not a black box file"""
    if len(data) < HEADER_SIZE or data[:8] != MAGIC:
        return None
    size = struct.unpack_from("<H", data, 12)[0]   # the record size: 80 B before format 4
    if len(data) < HEADER_SIZE + size:
        return None
    recording_id = struct.unpack_from("<I", data, 160)[0]
    if recording_id:
        return recording_id
    return data[:152] + bytes(8) + data[160:HEADER_SIZE + size]


def local_recordings(directory=LOCAL_DIR):
    """{recording_key: path} of the recordings in directory and below (e.g. an older card's in card1/)"""
    found = {}
    for root, _, names in os.walk(directory):
        for n in sorted(names):
            if n.endswith(".hbb"):
                path = os.path.join(root, n)
                with open(path, "rb") as f:
                    key = recording_key(f.read(HEADER_SIZE + RECORD_SIZE))
                if key is not None:
                    found.setdefault(key, path)
    return found


def local_copy(f, local):
    """The local copy of a listed recording: by its id; firmware without ids: the same name and size"""
    if f.get("id"):
        return local.get(f["id"])
    path = os.path.join(LOCAL_DIR, f["name"])
    return path if os.path.exists(path) and os.path.getsize(path) == f["size"] else None


def local_start(path):
    """Unix ms of a recording's start from its local copy - older files have no start time in the header,
    but the remote's clock event inside; None if not known"""
    if path is None:
        return None
    header, ticks, events, _ = read(path)
    for e in events:
        if e["code"] == 5:
            return ((e["a"] << 32) | (e["b"] & 0xFFFFFFFF)) - e["ms"] + header["startMs"]
    return None


def human(size):
    for unit in ("B", "KB", "MB", "GB"):
        if size < 1024 or unit == "GB":
            return f"{size:.0f} {unit}" if unit == "B" else f"{size:.1f} {unit}"
        size /= 1024


def serial_link(port):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from serial_link import SerialLink
    return SerialLink(port) if port else SerialLink()


def list_recordings(readable, port=None):
    """The robot's /api/blackbox (or blackboxList over serial): start time and length from the headers"""
    if port is not None:
        link = serial_link(port)
        try:
            files = link.request({"type": "blackboxList"}, "blackboxList")
        finally:
            link.close()
    else:
        host = os.environ.get("HEXAPOD_HOST", "192.168.4.1")
        try:
            with urllib.request.urlopen(f"http://{host}/api/blackbox", timeout=10) as response:
                files = json.loads(response.read())
        except Exception as e:   # older firmware or no robot: the plain file list
            print(f"(no /api/blackbox: {e} - plain list)", file=sys.stderr)
            return sd(*(["-h"] if readable else []), "ls", "/blackbox")
    if not files:
        print("no recordings")
        return 0
    total = 0
    local = local_recordings()
    for f in sorted(files, key=lambda f: f["name"]):
        when = f["start"] or local_start(local_copy(f, local))
        start = datetime.datetime.fromtimestamp(when / 1000).strftime("%Y-%m-%d %H:%M:%S") if when else "date unknown       "
        minutes, seconds = divmod(int(f["seconds"]), 60)
        size = human(f["size"]) if readable else str(f["size"])
        total += f["size"]
        print(f"{f['name']}  {start}  {minutes:3d}:{seconds:02d}  {size:>10}{'  <- recording' if f['recording'] else ''}")
    print(f"{len(files)} recordings, {human(total) if readable else total}")
    return 0


class WifiSource:
    def __init__(self):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import sd as sd_tool
        self.host = os.environ.get("HEXAPOD_HOST", "192.168.4.1")
        self.robot = sd_tool.Robot(self.host)

    def list(self):
        with urllib.request.urlopen(f"http://{self.host}/api/blackbox", timeout=10) as response:
            return json.loads(response.read())

    def get(self, path, progress):
        return self.robot.get(path)

    def close(self):
        pass


class SerialSource:
    def __init__(self, port):
        self.link = serial_link(port)

    def list(self):
        return self.link.request({"type": "blackboxList"}, "blackboxList")

    def get(self, path, progress):
        return self.link.get_file(path, progress)

    def close(self):
        self.link.close()


def is_incomplete(path):
    """A local file too short to tell which recording it is (pulled while the robot had written only its header)"""
    if not os.path.exists(path):
        return False
    with open(path, "rb") as f:
        return recording_key(f.read(HEADER_SIZE + RECORD_SIZE)) is None


def free_name(directory, name):
    """name, or name-1, name-2... if taken"""
    stem, extension = os.path.splitext(name)
    candidate, k = name, 0
    while os.path.exists(os.path.join(directory, candidate)):
        k += 1
        candidate = f"{stem}-{k}{extension}"
    return candidate


def pull(source, directory):
    """
    The recordings -> directory. A recording already here (found by its id, also below directory, e.g. an
    older card's in card1/) is skipped if complete, updated in place if it grew; a different recording with
    the same name (a new card numbers from 00001 again) never overwrites it: it goes to 00001-1.hbb
    """
    try:
        files = source.list()
        os.makedirs(directory, exist_ok=True)
        local = local_recordings(directory)
        for f in sorted(files, key=lambda f: f["name"]):
            path = local.get(f["id"]) if f.get("id") else None
            if path is None and not f.get("id"):   # firmware without ids: the same name and size = here
                same = os.path.join(directory, f["name"])
                path = same if os.path.exists(same) and os.path.getsize(same) == f["size"] else None
            if path is not None and not f["recording"] and os.path.getsize(path) == f["size"]:
                print(f"{f['name']}: already here ({os.path.relpath(path, directory)})")
                continue

            def progress(done, total, seconds):
                rate = done / seconds / 1024 if seconds > 0 else 0
                print(f"\r{f['name']}: {done * 100 // total:3d} % ({human(done)}, {rate:.0f} KB/s)", end="", flush=True)

            data = source.get("/blackbox/" + f["name"], progress)
            key = recording_key(data)
            path = local.get(key) if key is not None else None   # the same recording, grown (or older: no id)
            note = ""
            if path is None and is_incomplete(os.path.join(directory, f["name"])):
                path = os.path.join(directory, f["name"])   # an earlier pull got only its header: replaced
            if path is None:
                path = os.path.join(directory, free_name(directory, f["name"]))
                if os.path.basename(path) != f["name"]:
                    note = f" (a different recording {f['name']} is already here)"
                if key is not None:
                    local[key] = path
            with open(path, "wb") as out:
                out.write(data)
            print(f"\r{f['name']}: {human(len(data))} -> {path}{note}" + " " * 20)
    finally:
        source.close()
    return 0


def sd(*args):
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sd.py")
    return subprocess.call([sys.executable, "-I", tool, *args])


def main(argv):
    if len(argv) < 2 or argv[1] in ("-h", "--help"):
        print(__doc__)
        return 0
    command, args = argv[1], argv[2:]
    port = None
    if "--serial" in args:
        k = args.index("--serial")
        port = args[k + 1] if k + 1 < len(args) and args[k + 1].startswith("/dev/") else ""
        args = args[:k] + args[k + 1 + (1 if port else 0):]
    if command == "list":
        return list_recordings("-h" in args, port)
    if command == "pull":
        return pull(SerialSource(port) if port is not None else WifiSource(), args[0] if args else LOCAL_DIR)
    if command == "summary" and args:
        summary(args[0])
        return 0
    if command == "csv" and args:
        to_csv(args[0], args[1] if len(args) > 1 else None)
        return 0
    print(__doc__)
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
