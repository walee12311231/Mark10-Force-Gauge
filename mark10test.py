"""
Mark-10 ESM303 test runner.

  py mark10test.py bottom --real    run the Bottom test
  py mark10test.py top --real       run the Top test
  py mark10test.py bottom           list the steps, no motion
  py mark10test.py --probe          read the stand and gauge, no motion

Before you start: set the height to what you want it to return to, zero the gauge
with the tip in the air, and disconnect the stand in Chameleon.

Type a command and press Enter at any time:
  continue, stop, raise (to the start height), top, abort, force
"""

import argparse
import csv
import queue
import re
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

# ==========================================
# SETTINGS
# ==========================================

COM_PORT = "COM7"      # CHANGE THIS to the port your computer shows in Device Manager
BAUD = 115200          # must match the baud rate in the stand's menu

HOLD_S = 5.0           # seconds to hold at each load
MAX_FORCE_N = 900.0    # stops above this. The M5-200 gauge is rated 1000 N

AIR_SPEED = 25.0       # mm/min before the tip touches the foot
LOAD_SPEED = 6.0       # mm/min once it touches. Lower = less overshoot
FINAL_SPEED = 1.0      # mm/min for the last SLOW_ZONE_N, and during holds
UP_SPEED = 100.0       # mm/min
SLOW_ZONE_N = 25.0
FORCE_TOL_N = 2.0      # how far below the target still counts as on target

TRAVEL_LIMIT_IN = 19.0 # Chameleon can leave this at 12 mm, so every run resets it

RESULTS_DIR = Path(__file__).with_name("Results")

TOUCH_N = 5.0
CONTACT_N = 2.0
SETTLE_S = 2.0
MAX_NUDGES = 15
MAX_EXTRA_N = 10.0
PROGRESS_S = 5.0
POLL_S = 0.02

TO_NEWTONS = {"n": 1.0, "kn": 1000.0, "lbf": 4.448222, "kgf": 9.80665,
              "gf": 0.00980665, "ozf": 0.2780139, "klbf": 4448.222}
STEPS = ("MovePose", "SetForce", "Record", "Wait", "Return")
COMMANDS = ("continue", "stop", "raise", "top", "abort", "force", "quit")
HELP = "continue, stop, raise, top, abort, force"
NUMBER = re.compile(r"[-+]?\d*\.?\d+")


class SafetyStop(Exception):
    pass


class Abort(Exception):
    pass


class UserCommand(Exception):
    def __init__(self, cmd):
        super().__init__(cmd)
        self.cmd = cmd


# ==========================================
# CSV
# ==========================================

def find_csv(name):
    here = Path(__file__).resolve().parent
    for path in (Path(name), here / name):
        if path.is_file():
            return path
    files = {p.resolve() for folder in (here, Path.cwd())
             for p in folder.glob("*.csv") if name.lower() in p.name.lower()}
    if len(files) == 1:
        return files.pop()
    if not files:
        raise FileNotFoundError(f"No CSV with {name!r} in its name in {here}")
    raise ValueError(f"More than one CSV matches {name!r}. Use the full name:\n  "
                     + "\n  ".join(sorted(p.name for p in files)))


def load_sequence(csv_path):
    steps = []
    with open(csv_path, newline="", encoding="utf-8-sig") as f:
        for line_no, row in enumerate(csv.reader(f), 1):
            if not row or not row[0].strip() or row[0].startswith("#"):
                continue
            cmd = row[0].strip()
            if cmd not in STEPS:
                raise ValueError(f"Unknown command on line {line_no}: {cmd}")
            try:
                val = float(row[1]) if len(row) > 1 and row[1].strip() else 0.0
            except ValueError:
                raise ValueError(f"Invalid number on line {line_no}: {row[1]}")
            if cmd == "SetForce" and val > MAX_FORCE_N:
                raise ValueError(f"Line {line_no}: {val:g} N is above MAX_FORCE_N "
                                 f"({MAX_FORCE_N:g} N)")
            steps.append((line_no, cmd, val))
    if not steps:
        raise ValueError(f"No steps in {csv_path}")
    return steps


def describe(cmd, val):
    return {"MovePose": f"go up to the start height, slide position {val:g} mm",
            "SetForce": f"move DOWN and load to {val:g} N",
            "Record": f"hold for {HOLD_S:g} s",
            "Wait": f"wait {val:g} s",
            "Return": "raise to the return height"}[cmd]


# ==========================================
# STAND
# ==========================================

class Stand:
    def __init__(self):
        import serial  # pip install pyserial
        try:
            self.ser = serial.Serial(COM_PORT, BAUD, bytesize=8, parity="N",
                                     stopbits=1, timeout=0.5)
        except OSError as e:
            raise IOError(f"Could not open {COM_PORT}: {e}\nCheck COM_PORT at the top "
                          f"of this file, and disconnect the stand in Chameleon.")
        time.sleep(0.3)
        self.close_gauge()
        status = self.status()
        if not status or status.startswith("*"):
            raise IOError(f"The stand did not answer (reply {status!r}). Power-cycle it "
                          f"and check its CONTROL and baud rate settings.")
        self.inches = "in" in self.ask("x").lower()
        self.unit = "in" if self.inches else "mm"

    # "/" sends everything after it to the gauge until "\". Stand commands,
    # STOP included, only work while that channel is closed.
    def open_gauge(self):
        self.gauge_open = True
        self.ser.write(b"/")
        time.sleep(0.2)
        self.ser.reset_input_buffer()

    def close_gauge(self):
        self.ser.write(b"\\")
        time.sleep(0.1)
        self.ser.reset_input_buffer()
        self.gauge_open = False

    def send(self, cmd):
        if self.gauge_open:
            self.close_gauge()
        self.ser.write((cmd + "\r").encode("ascii"))

    def read(self):
        return self.ser.readline().decode("ascii", "replace").strip()

    def ask(self, cmd):
        if self.gauge_open:
            self.close_gauge()
        self.ser.reset_input_buffer()
        self.send(cmd)
        return self.read()

    def status(self):
        return self.ask("p")

    def travel(self):
        nums = NUMBER.findall(self.ask("x"))
        return float(nums[0]) if nums else float("nan")

    def force(self):
        if not self.gauge_open:
            self.open_gauge()
        for _ in range(3):
            self.ser.reset_input_buffer()
            self.ser.write(b"?\r")
            reply = self.read()
            nums = NUMBER.findall(reply)
            if nums:
                break
        else:
            raise IOError(f"No force reading from the gauge (reply {reply!r})")
        parts = reply.split()
        unit = parts[-1].lower() if len(parts) > 1 else "n"
        if unit not in TO_NEWTONS:
            raise IOError(f"Unknown force unit from the gauge: {reply!r}")
        return abs(float(nums[-1])) * TO_NEWTONS[unit]

    def set_speed(self, mm_min):
        if self.inches:
            self.send(f"e{min(mm_min / 25.4, 99.99):05.2f}")
        else:
            self.send(f"e{mm_min:06.1f}")

    def set_limits(self):
        """Inches, manual mode, and wide travel limits. Nothing moves."""
        for cmd in ("b", f"h{TRAVEL_LIMIT_IN:06.3f}", f"g-{TRAVEL_LIMIT_IN:06.3f}", "m"):
            self.send(cmd)
            time.sleep(0.3)
        for query, want in (("v", TRAVEL_LIMIT_IN), ("w", -TRAVEL_LIMIT_IN)):
            reply = self.ask(query)
            nums = NUMBER.findall(reply)
            if (reply.startswith("*") or "mm" in reply or not nums
                    or abs(float(nums[0]) - want) > 0.01):
                raise IOError(f"The stand did not accept the travel limits "
                              f"(it says {reply!r}). Nothing moved.")
        self.inches, self.unit = True, "in"

    def down(self):
        self.send("d")

    def up(self):
        """Returns False if the stand refuses to go up."""
        self.send("u")
        time.sleep(0.3)
        return "U" in self.status().split()

    def stop(self):
        try:
            for _ in range(4):
                self.send("s")
                st = self.status().split()
                if st and "U" not in st and "D" not in st:
                    return
                time.sleep(0.05)
        except OSError as e:
            print(f"    Lost the stand while stopping: {e}")
        print("\n*** STOP NOT CONFIRMED. PRESS THE RED BUTTON ON THE STAND. ***\n")

    def close(self):
        try:
            self.stop()
        finally:
            self.ser.close()


# ==========================================
# TYPED COMMANDS
# ==========================================

def parse_command(text):
    word = text.strip().lower()
    if not word:
        return "enter"
    for cmd in COMMANDS:
        if word in (cmd, cmd[0]):
            return cmd
    return "unknown"


class Console:
    def __init__(self):
        self.lines = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        empty = 0
        while empty < 5:
            try:
                line = sys.stdin.readline()
            except (OSError, ValueError):
                line = ""
            if line:
                empty = 0
                self.lines.put(parse_command(line))
            else:                      # Ctrl+C can look like end of input
                empty += 1
                time.sleep(0.2)
        self.lines.put("abort")

    def poll(self):
        try:
            return self.lines.get_nowait()
        except queue.Empty:
            return None

    def wait(self, prompt, enter_ok):
        # A continue typed before the prompt must not count as an answer to it.
        early = []
        while (cmd := self.poll()) is not None:
            if cmd not in ("enter", "continue"):
                early.append(cmd)
        if early:
            return "abort" if "abort" in early else early[-1]
        print(prompt)
        while True:
            try:
                cmd = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            if cmd == "enter" and enter_ok:
                return "continue"
            if cmd in ("enter", "unknown"):
                print(f"    Commands: {HELP}")
            else:
                return cmd


# ==========================================
# MOTION
# ==========================================

def check_moving_down(stand, f):
    st = stand.status().split()
    if "DL" in st:
        raise SafetyStop(f"Lower limit reached at {f:.1f} N. Move the lower knob down.")
    if "D" not in st:
        print(f"    The stand stopped by itself (status {st}).")
        raise UserCommand("stop")


def check_max(f):
    if f > MAX_FORCE_N:
        raise SafetyStop(f"Force {f:.1f} N is above {MAX_FORCE_N:g} N")


def down_speed(f, target):
    if target - f <= SLOW_ZONE_N:
        return FINAL_SPEED
    return AIR_SPEED if f < TOUCH_N else LOAD_SPEED


def press_to(stand, target, check):
    """Move down until the gauge reads target, slowing on the way."""
    f = stand.force()
    if f >= target:
        return
    check()
    speed = down_speed(f, target)
    t_print = time.time() + PROGRESS_S
    try:
        stand.set_speed(speed)
        stand.down()
        t_status = time.time() + 0.2
        while True:
            f = stand.force()
            check_max(f)
            if f >= target:
                break
            check()
            if down_speed(f, target) < speed:
                speed = down_speed(f, target)
                stand.stop()
                stand.set_speed(speed)
                stand.down()
                t_status = time.time() + 0.2
            elif time.time() > t_status:
                t_status = time.time() + 1.0
                check_moving_down(stand, f)
                if time.time() > t_print:
                    t_print = time.time() + PROGRESS_S
                    print(f"    going down: {f:.1f} N")
            time.sleep(POLL_S)
    finally:
        stand.stop()


def go_to_force(stand, target, check):
    """Load to target. The foot relaxes, so press again until the force stays."""
    extra = 0.0
    press_to(stand, target, check)
    for nudge in range(MAX_NUDGES + 1):
        t0 = time.time()
        while True:
            f = stand.force()
            waited = time.time() - t0
            if waited > SETTLE_S or (waited > 0.5 and f < target - FORCE_TOL_N):
                break
            check()
            time.sleep(0.05)
        if f >= target - FORCE_TOL_N:
            return f
        if nudge < MAX_NUDGES:
            extra = min(extra + (target - f) / 2, max(MAX_EXTRA_N, 0.03 * target))
            press_to(stand, min(target + extra, MAX_FORCE_N - 10), check)
    print(f"    The force keeps dropping below {target:g} N.")
    return f


def hold_force(stand, target, seconds, check):
    """Hold, pressing a little when the force drops. Returns all readings."""
    readings = []
    pressing = False
    low, high = 1.0, 0.5
    stopped_at = None
    t_end = time.time() + seconds
    try:
        if target > 0:
            stand.set_speed(FINAL_SPEED)
        while time.time() < t_end:
            f = stand.force()
            readings.append(f)
            check_max(f)
            check()
            if target > 0:
                if stopped_at and time.time() - stopped_at[0] > 0.3:
                    # Center the drop after each stop on the target.
                    half = min(max(stopped_at[1] - f, 0) / 2, MAX_EXTRA_N / 2)
                    low, high = max(1.0, half + 0.5), max(0.5, half)
                    stopped_at = None
                if not pressing and stopped_at is None and f < target - low:
                    stand.down()
                    pressing = True
                    t_status = time.time() + 0.5
                elif pressing and f >= target + high:
                    stand.stop()
                    pressing = False
                    stopped_at = (time.time(), f)
                elif pressing and time.time() > t_status:
                    t_status = time.time() + 1.0
                    check_moving_down(stand, f)
            time.sleep(POLL_S)
    finally:
        stand.stop()
    return readings


def go_up(stand, height, check, speed=UP_SPEED):
    """Go up to a travel height. height None means the upper limit."""
    x = stand.travel()
    if height is not None and x >= height:
        return
    t_end = time.time() + 300
    t_print = time.time() + PROGRESS_S
    try:
        stand.set_speed(speed)
        moving = stand.up()
        while True:
            x = stand.travel()
            if height is not None and x >= height:
                return
            if not moving:
                st = stand.status().split()
                if "UL" in st and height is None:
                    return
                if "UL" in st:
                    print("    THE STAND WILL NOT GO UP. It says it is at its upper "
                          "limit.\n    Slide the upper knob down a little, away from the "
                          "top of the column, then\n    type continue.")
                else:
                    print(f"    The stand stopped by itself (status {st}).")
                raise UserCommand("stop")
            if time.time() > t_end:
                raise SafetyStop("Did not reach the height within 300 s")
            check()
            if time.time() > t_print:
                t_print = time.time() + PROGRESS_S
                print(f"    going up: travel {x:.3f} {stand.unit}")
            time.sleep(POLL_S)
            moving = "U" in stand.status().split()
    finally:
        stand.stop()


# ==========================================
# RUN
# ==========================================

class Runner:
    def __init__(self, stand, console):
        self.stand = stand
        self.console = console
        self.target = 0.0
        self.start_height = None

    def check(self, lifting=False):
        cmd = self.console.poll()
        if cmd in (None, "enter", "continue") or (cmd == "raise" and lifting):
            return
        if cmd == "force":
            print(f"    {self.stand.force():.1f} N")
        else:
            raise UserCommand(cmd)

    def check_lifting(self):
        self.check(lifting=True)

    def tip_up(self):
        height = self.start_height
        if height is None:
            height = self.stand.travel() + (0.2 if self.stand.inches else 5.0)
        go_up(self.stand, height, self.check_lifting)

    def lift(self, cmd):
        """Do raise or top. Returns the command that interrupted it, or None."""
        print("    Raising...")
        try:
            if cmd == "top":
                go_up(self.stand, None, self.check_lifting, UP_SPEED * 3)
            else:
                self.tip_up()
        except UserCommand as e:
            return e.cmd
        print("    Tip is up.")
        return None

    def ask(self, prompt, enter_ok=False, cmd=None):
        """Wait for continue. Returns True if the tip was raised meanwhile."""
        raised = False
        while True:
            if cmd is None:
                cmd = self.console.wait(prompt, enter_ok and not raised)
            if cmd == "continue":
                return raised
            if cmd in ("abort", "quit"):
                raise Abort
            if cmd in ("raise", "top"):
                raised = True
                cmd = self.lift(cmd)
                if self.target > 0:
                    prompt = (f"    PAUSED. continue moves DOWN and loads to "
                              f"{self.target:g} N.")
            else:
                print(f"    Stopped at {self.stand.force():.1f} N")
                cmd = None

    def move(self, action, what):
        """Run a move. If you interrupt it, pause, then start it again."""
        while True:
            try:
                return action()
            except UserCommand as e:
                raised = self.ask(f"    PAUSED. continue will {what}. ({HELP})", cmd=e.cmd)
                if raised and self.target > 0:
                    self.set_force(self.target)

    def move_pose(self, pose, changed):
        self.target = 0.0
        self.move(self.tip_up, "raise the tip")
        if changed:
            self.ask(f"    Move the slide to {pose:g} mm, then type continue.\n"
                     f"    KEEP HANDS CLEAR after that. The tip comes down by itself.",
                     enter_ok=True)

    def set_force(self, target):
        self.target = target
        while True:
            try:
                got = go_to_force(self.stand, target, self.check)
                break
            except UserCommand as e:
                self.ask(f"    PAUSED. continue will move DOWN and load to {target:g} N. "
                         f"({HELP})", cmd=e.cmd)
        print(f"    at {got:.1f} N")

    def record(self):
        def hold():
            start, travel = datetime.now(), self.stand.travel()
            readings = hold_force(self.stand, self.target, HOLD_S, self.check)
            return start, datetime.now(), travel, readings
        start, end, travel, r = self.move(hold, "start this hold again")
        print(f"    held {min(r):.1f} to {max(r):.1f} N, average {sum(r) / len(r):.1f}")
        return start, end, travel, r

    def wait(self, seconds):
        t_end = time.time() + seconds

        def action():
            while time.time() < t_end:
                self.check()
                time.sleep(0.05)
        self.move(action, "finish the wait")

    def start(self):
        while True:
            self.ask("Set to the height it should return to, with the tip off the foot "
                     "and the gauge zeroed.\nType continue to start.", enter_ok=True)
            f, x = self.stand.force(), self.stand.travel()
            if f > CONTACT_N:
                print(f"    The gauge reads {f:.1f} N. Clear the tip or zero the gauge.")
            elif x == x:
                self.start_height = x
                print(f"Return height: travel {x:g} {self.stand.unit}")
                return

    def finish(self):
        """After an abort or a fault, the foot may still be loaded."""
        while True:
            cmd = self.console.wait("\nRun ended. The stand is stopped. "
                                    "Type raise, top, force or quit.", False)
            try:
                while cmd in ("raise", "top"):
                    cmd = self.lift(cmd)
                if cmd in ("quit", "abort"):
                    return
                if cmd in ("force", "stop"):
                    print(f"    {self.stand.force():.1f} N")
            except (SafetyStop, OSError) as e:
                print(f"    {e}")


def run_steps(runner, steps, w, f):
    w.writerow(["start_time", "end_time", "step", "csv_line", "pose_mm", "target_N",
                "mean_N", "min_N", "max_N", "travel_in"])
    pose = None
    runner.start()
    for i, (line, cmd, val) in enumerate(steps, 1):
        print(f"[{i}/{len(steps)}] {describe(cmd, val)}")
        if cmd == "MovePose":
            runner.move_pose(val, val != pose)
            pose = val
        elif cmd == "SetForce":
            runner.set_force(val)
        elif cmd == "Record":
            start, end, travel, r = runner.record()
            w.writerow([start.isoformat(timespec="milliseconds"),
                        end.isoformat(timespec="milliseconds"), i, line, pose,
                        runner.target, f"{sum(r) / len(r):.2f}", f"{min(r):.2f}",
                        f"{max(r):.2f}", travel])
            f.flush()
        elif cmd == "Wait":
            runner.wait(val)
        elif cmd == "Return":
            runner.target = 0.0
            runner.move(lambda: go_up(runner.stand, val if val > 0 else None,
                                      runner.check_lifting, UP_SPEED * 3),
                        "raise to the return height")
    if steps[-1][1] not in ("MovePose", "Return"):
        runner.target = 0.0
        runner.move(runner.tip_up, "raise the tip")


def run(csv_path, real):
    steps = load_sequence(csv_path)
    print(f"{Path(csv_path).name}: {len(steps)} steps")
    if not real:
        for i, (line, cmd, val) in enumerate(steps, 1):
            print(f"[{i}/{len(steps)}] {describe(cmd, val)}")
        print("\nNothing moved. Add --real to run it.")
        return

    RESULTS_DIR.mkdir(exist_ok=True)
    stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
    out_path = RESULTS_DIR / f"{Path(csv_path).stem}_{stamp}.csv"

    stand = Stand()
    try:
        stand.set_limits()
        runner = Runner(stand, Console())
        try:
            with open(out_path, "w", newline="") as f:
                run_steps(runner, steps, csv.writer(f), f)
            print("\nDone.")
        except (Abort, KeyboardInterrupt):
            stand.stop()
            print("\nABORTED.")
            runner.finish()
        except (SafetyStop, OSError) as e:
            stand.stop()
            print(f"\nSTOPPED: {e}")
            if isinstance(e, SafetyStop):
                try:
                    runner.lift("raise")
                except (SafetyStop, OSError) as e2:
                    print(f"    Could not raise the tip: {e2}")
            runner.finish()
        print(f"Force log: {out_path}")
    except KeyboardInterrupt:
        print("\nExiting.")
    finally:
        stand.close()


def probe():
    stand = Stand()
    try:
        print(f"status:  {stand.status()}")
        print(f"travel:  {stand.ask('x')}")
        print(f"limits:  {stand.ask('v')} / {stand.ask('w')}")
        print(f"force:   {stand.force():.1f} N")
    finally:
        stand.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("csv", nargs="?", help="bottom, top, or a CSV file name")
    ap.add_argument("--real", action="store_true", help="move the stand")
    ap.add_argument("--probe", action="store_true", help="read only, no motion")
    a = ap.parse_args()
    try:
        if a.probe:
            probe()
        elif a.csv:
            run(find_csv(a.csv), a.real)
        else:
            ap.print_help()
    except (ValueError, OSError) as e:
        print(f"\nERROR: {e}")
        sys.exit(1)
