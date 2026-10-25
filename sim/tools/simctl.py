#!/usr/bin/env python3
"""Drive the running simulator through its control port (sim/src/main/java/pl/siarko/sketch/SimControl.java).

  simctl.py launch [--port P]        start the simulator with the control port, wait until it answers
  simctl.py stop                     close the simulator started by launch (its pid file)
  simctl.py state                    mode, active gait, pose, free gait / robot link state (JSON)
  simctl.py ui [ID]                  elements with an id: type, shown, text / checked / value, bounds
  simctl.py click ID                 a left click in the middle of the element (as the user's)
  simctl.py check ID on|off          tick / untick a checkbox (a click if it differs)
  simctl.py select ID VALUE          open a dropdown, click the option with that value
  simctl.py slider ID VALUE          click the slider where it shows that value
  simctl.py input ID TEXT            focus a text field, clear it, type
  simctl.py key KEY [MODS]           press + release (KEY: a character, ctrl, alt, shift, enter, backspace)
  simctl.py keydown|keyup KEY        one half (hold ctrl / alt for mouse drags)
  simctl.py mouse ACTION X Y [MODS]  press / release / click / drag / move / wheel at a window pixel
  simctl.py sticks LX LY RX RY       on-screen joysticks held at -100..100 (left x turn, y forward;
                                     right x sideways, y height / tilt);  simctl.py sticks off
  simctl.py frames N                 wait N drawn frames
  simctl.py pause on|off             the Free gait's time stops / runs (the window keeps drawing)
  simctl.py step N                   pause, then exactly N planner ticks (20 ms each) - repeatable screenshots
  simctl.py reset                    the Free gait from the start: standing at 80 mm at the origin, tick 0
                                     (with pause + step: the same sticks give the same frames)
  simctl.py legs                     legs and body of the gait shown (JSON): commanded / servo model angles and
                                     feet; Free: the planner (phases, neutral points, swing targets); Robot:
                                     robotState, link lag
  simctl.py window W H               the window's size, px (the layout at another size)
  simctl.py camera [yaw=D] [pitch=D] [dist=N] [fov=D] [x=N] [y=N]
                                     set the view (degrees; dist: towards the robot, start 300; x / y pan),
                                     no arguments: print it. Start view: yaw=45 pitch=30 dist=300 fov=60;
                                     pitch=0: level at the robot's height (yaw=90: along its length);
                                     pitch=89: from above (90 is past the lock)
  simctl.py screenshot PATH          save the frame just drawn (PNG) - the simulator's own picture
  simctl.py render PATH [WxH] [--schematic]
                                     the scene as it is now (no panels, no text) into a PNG of any size
                                     (default: the window's), the window's framing; drawn offscreen.
                                     --schematic: the robot as lines (legs in their colours, the front marked)
MODS: comma separated ctrl, alt, shift. Port: --port or $SIMCTL_PORT (default 7777).
"""
import json
import os
import signal
import subprocess
import sys
import time
import urllib.request

SIM_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PID_FILE = os.path.join(SIM_DIR, "target", "simctl.pid")
LOG_FILE = os.path.join(SIM_DIR, "target", "simctl.log")
MVN = "/usr/share/idea/plugins/maven-plugin/lib/maven3/bin/mvn"


def send(port, command, timeout=30):
    request = urllib.request.Request(f"http://127.0.0.1:{port}/cmd", data=json.dumps(command).encode(),
                                     headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(request, timeout=timeout) as reply:
        return json.loads(reply.read())


def launch(port):
    try:
        send(port, {"cmd": "ping"}, timeout=2)
        sys.exit(f"port {port} already answers - another simulator runs (simctl.py stop, or --port)")
    except OSError:
        pass
    mvn = MVN if os.path.exists(MVN) else "mvn"
    os.makedirs(os.path.dirname(PID_FILE), exist_ok=True)
    log = open(LOG_FILE, "w")
    process = subprocess.Popen([mvn, "-q", "compile", "exec:java", f"-Dsim.control={port}"], cwd=SIM_DIR,
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    with open(PID_FILE, "w") as f:
        f.write(str(process.pid))
    for _ in range(120):
        time.sleep(1)
        if process.poll() is not None:
            sys.exit(f"the simulator exited ({process.returncode}) - see {LOG_FILE}")
        if "control port not started" in open(LOG_FILE).read():
            stop()
            sys.exit(f"the control port did not start - see {LOG_FILE}")
        try:
            reply = send(port, {"cmd": "ping"}, timeout=2)
            if reply.get("ok"):
                return {"ok": True, "pid": process.pid, "log": LOG_FILE}
        except OSError:
            pass
    sys.exit("no answer from the control port in 120 s")


def stop():
    try:
        pid = int(open(PID_FILE).read())
    except (OSError, ValueError):
        sys.exit("no pid file - not started by simctl launch")
    try:
        os.killpg(pid, signal.SIGTERM)   # the session launch started: mvn and the simulator's JVM
        for _ in range(50):              # gone (and the port free) before a next launch
            time.sleep(0.1)
            os.killpg(pid, 0)
        sys.exit(f"the simulator ({pid}) still runs 5 s after SIGTERM")
    except ProcessLookupError:
        pass
    os.remove(PID_FILE)
    return {"ok": True, "stopped": pid}


def main():
    args = sys.argv[1:]
    port = int(os.environ.get("SIMCTL_PORT", "7777"))
    if "--port" in args:
        i = args.index("--port")
        port = int(args[i + 1])
        del args[i:i + 2]
    if not args or args[0] in ("-h", "--help"):
        sys.exit(__doc__)
    cmd, rest = args[0], args[1:]
    if cmd == "launch":
        result = launch(port)
    elif cmd == "stop":
        result = stop()
    else:
        c = {"cmd": cmd}
        if cmd in ("ui",) and rest:
            c["id"] = rest[0]
        elif cmd in ("click",):
            c["id"] = rest[0]
        elif cmd == "check":
            c.update(id=rest[0], on=rest[1] in ("on", "1", "true") if len(rest) > 1 else True)
        elif cmd == "select":
            c.update(id=rest[0], value=rest[1])
        elif cmd == "slider":
            c.update(id=rest[0], value=float(rest[1]))
        elif cmd == "input":
            c.update(id=rest[0], text=" ".join(rest[1:]))
        elif cmd in ("key", "keydown", "keyup"):
            c.update(key=rest[0], mods=rest[1] if len(rest) > 1 else "")
        elif cmd == "mouse":
            c.update(action=rest[0], x=int(rest[1]), y=int(rest[2]), mods=rest[3] if len(rest) > 3 else "")
        elif cmd == "sticks":
            if rest and rest[0] == "off":
                c["off"] = "1"
            else:
                c.update(lx=float(rest[0]), ly=float(rest[1]), rx=float(rest[2]), ry=float(rest[3]))
        elif cmd == "frames":
            c["n"] = int(rest[0]) if rest else 1
        elif cmd == "pause":
            c["on"] = not rest or rest[0] in ("on", "1", "true")
        elif cmd == "step":
            c["n"] = int(rest[0]) if rest else 1
        elif cmd == "camera":
            for arg in rest:
                key, value = arg.split("=", 1)
                c[key] = float(value)
        elif cmd == "window":
            c["width"], c["height"] = int(rest[0]), int(rest[1])
        elif cmd == "render":
            c["path"] = os.path.abspath(rest[0])
            for arg in rest[1:]:
                if arg == "--schematic":
                    c["schematic"] = True
                else:
                    c["width"], c["height"] = (int(v) for v in arg.split("x"))
        elif cmd == "screenshot":
            c["path"] = os.path.abspath(rest[0])
        result = send(port, c)
    print(json.dumps(result, indent=1))
    if not result.get("ok", False):
        sys.exit(1)


if __name__ == "__main__":
    main()
