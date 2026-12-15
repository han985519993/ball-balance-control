import csv
import math
import statistics
import time
import re
from pathlib import Path

import serial

from collect_data import parse_vision_line


MOTOR_PORT = "COM23"
VISION_PORT = "COM22"
BAUD = 115200

SPEED_SPS = 3200
NEUTRAL = 0
MAX_CMD = 500
CONTROL_PERIOD = 0.04

VISION_ALPHA = 0.70
VELOCITY_ALPHA = 0.45

OUT_DIR = Path("data")
POS_PATTERN = re.compile(r"POS\s+current=(-?\d+)\s+target=(-?\d+)\s+moving=(\d+)\s+speed=(\d+)")


def clamp(value, low, high):
    return max(low, min(high, value))


def sign(value):
    if value > 0:
        return 1
    if value < 0:
        return -1
    return 0


def round_away(value):
    if value == 0:
        return 0
    return int(math.copysign(math.floor(abs(value) + 0.5), value))


def open_serial(port):
    ser = serial.Serial(port, BAUD, timeout=0.012)
    ser.dtr = False
    ser.rts = False
    return ser


def send_motor(motor, command):
    motor.write((command.strip() + "\n").encode("utf-8"))


def read_motor_lines(motor, seconds=0.2):
    lines = []
    started = time.perf_counter()
    while time.perf_counter() - started < seconds:
        line = motor.readline().decode("utf-8", errors="replace").strip()
        if line:
            lines.append(line)
    return lines


def parse_pos(line):
    match = POS_PATTERN.search(line)
    if not match:
        return None
    return {
        "current": int(match.group(1)),
        "target": int(match.group(2)),
        "moving": int(match.group(3)),
        "speed": int(match.group(4)),
    }


def query_position(motor):
    send_motor(motor, "POS?")
    for line in read_motor_lines(motor, 0.35):
        pos = parse_pos(line)
        if pos is not None:
            return pos
    return None


def detect_motor_range(motor):
    send_motor(motor, "ZERO")
    read_motor_lines(motor, 0.15)
    send_motor(motor, "GOTO 1000")
    time.sleep(0.25)
    pos = query_position(motor)
    positive_target = pos["target"] if pos else None
    send_motor(motor, "GOTO 0")
    time.sleep(0.25)
    send_motor(motor, "ZERO")
    read_motor_lines(motor, 0.15)
    if positive_target is None:
        return 500
    return abs(positive_target)


class VisionState:
    def __init__(self):
        self.raw = None
        self.x = None
        self.vx = 0.0
        self.last_raw = None
        self.last_t = None

    def accept(self, x_raw, now):
        if self.raw is not None and abs(x_raw - self.raw) > 4.0:
            return False
        self.raw = x_raw
        if self.x is None:
            self.x = x_raw
        else:
            self.x = VISION_ALPHA * x_raw + (1.0 - VISION_ALPHA) * self.x

        if self.last_raw is not None and self.last_t is not None:
            dt = now - self.last_t
            if 0.01 <= dt <= 0.25:
                instant_vx = clamp((x_raw - self.last_raw) / dt, -60.0, 60.0)
                self.vx = VELOCITY_ALPHA * instant_vx + (1.0 - VELOCITY_ALPHA) * self.vx

        self.last_raw = x_raw
        self.last_t = now
        return True


class CenterController:
    def __init__(self, max_cmd):
        self.max_cmd = max_cmd
        self.integral = 0.0
        self.last_error = None
        self.edge_dir = None
        self.edge_best = None
        self.edge_timer = 0.0

    def reset(self):
        self.integral = 0.0
        self.last_error = None
        self.edge_dir = None
        self.edge_best = None
        self.edge_timer = 0.0

    def command(self, x, vx, dt):
        ax = abs(x)
        max_cmd = self.max_cmd

        if ax > 8.0 and abs(vx) < 3.5:
            preferred_dir = -sign(x)
            if self.edge_dir is None or self.edge_dir == 0 or sign(self.edge_dir) == sign(x):
                self.edge_dir = preferred_dir
                self.edge_best = ax
                self.edge_timer = 0.0
            elif self.edge_best is None or ax < self.edge_best - 0.25:
                self.edge_best = ax
                self.edge_timer = 0.0
            else:
                self.edge_timer += dt
                if self.edge_timer >= 0.8:
                    self.edge_dir = -self.edge_dir
                    self.edge_best = ax
                    self.edge_timer = 0.0
            return int(self.edge_dir * min(max_cmd, 1300)), "edge_unstick"

        if ax < 7.0 or abs(vx) > 5.0:
            self.edge_dir = None
            self.edge_best = None
            self.edge_timer = 0.0

        lookahead = 0.58 if ax > 2.0 else 0.72
        predicted = clamp(x + vx * lookahead, -10.5, 10.5)
        error = -x

        if self.last_error is not None and error * self.last_error < 0.0:
            self.integral *= 0.15
        if abs(vx) < 2.2 and ax < 2.2:
            self.integral = clamp(self.integral + (-x) * dt, -10.0, 10.0)
        else:
            self.integral *= 0.35
        self.last_error = error

        if ax > 7.0:
            kp, kd, ki, limit = 30.0, 112.0, 0.0, min(max_cmd, 1200)
        elif ax > 3.0:
            kp, kd, ki, limit = 44.0, 105.0, 0.0, min(max_cmd, 820)
        elif ax > 1.0:
            kp, kd, ki, limit = 52.0, 110.0, 0.8, min(max_cmd, 620)
        else:
            kp, kd, ki, limit = 58.0, 115.0, 2.2, min(max_cmd, 460)

        # Physical mapping after the travel-height change:
        # positive motor target increases x, negative target decreases x.
        u = -kp * predicted - kd * vx + ki * self.integral

        if ax > 8.0 and sign(x) == sign(vx) and abs(vx) > 5.0:
            u = -sign(x) * min(max_cmd, 980)
        elif ax > 4.0 and sign(x) == sign(vx) and abs(vx) > 4.0:
            u = -sign(x) * max(abs(u), 620)

        if abs(vx) > 16.0 and ax < 5.0:
            u = -sign(vx) * min(max_cmd, 1400)
        elif abs(vx) > 10.0 and ax < 3.0:
            u = -sign(vx) * min(max_cmd, 1200)

        if ax > 8.0 and abs(vx) < 2.5 and abs(u) < 1100:
            u = -sign(x) * min(max_cmd, 1100)
        elif ax > 2.0 and abs(vx) < 1.5 and abs(u) < 360:
            u = -sign(x) * 320
        elif ax > 1.0 and abs(vx) < 1.4 and abs(u) < 240:
            u = -sign(x) * 220
        elif ax > 0.35 and abs(vx) < 1.2 and abs(u) < 150:
            u = -sign(x) * 135

        return int(clamp(round_away(u), -limit, limit)), "pd"


def read_current_x(vision, duration_s=0.7):
    state = VisionState()
    started = time.perf_counter()
    while time.perf_counter() - started < duration_s:
        line = vision.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        parsed = parse_vision_line(line)
        if parsed:
            state.accept(parsed[0], time.perf_counter())
    return state


def wait_motor_settle(motor, seconds=0.45):
    started = time.perf_counter()
    while time.perf_counter() - started < seconds:
        motor.readline()


def establish_visual_neutral(motor, vision, max_cmd):
    state = read_current_x(vision, 0.7)
    if state.x is None:
        return False, None

    print(f"neutral search start x={state.x:+.2f}")
    controller = CenterController(max_cmd)
    started = time.perf_counter()
    last_control = 0.0
    last_cmd = None
    stable_since = None
    best_abs = abs(state.x)
    best_x = state.x

    while time.perf_counter() - started < 18.0:
        now = time.perf_counter()
        line = vision.readline().decode("utf-8", errors="replace").strip()
        if line:
            parsed = parse_vision_line(line)
            if parsed and state.accept(parsed[0], now):
                if abs(state.x) < best_abs:
                    best_abs = abs(state.x)
                    best_x = state.x

        motor.readline()

        if state.x is None:
            continue

        if now - last_control >= CONTROL_PERIOD:
            dt = CONTROL_PERIOD if last_control == 0 else now - last_control
            cmd, mode = controller.command(state.x, state.vx, dt)
            if cmd != last_cmd:
                send_motor(motor, f"GOTO {cmd}")
                last_cmd = cmd
            last_control = now

        if abs(state.x) <= 0.55 and abs(state.vx) <= 1.0:
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.55:
                send_motor(motor, "STOP")
                time.sleep(0.05)
                send_motor(motor, "ZERO")
                print(f"neutral search stable x={state.x:+.2f} vx={state.vx:+.2f}; ZERO set")
                return True, state.x
        else:
            stable_since = None

    send_motor(motor, "STOP")
    print(f"neutral search failed best={best_x:+.2f} last={state.x:+.2f} vx={state.vx:+.2f}")
    return False, best_x


def run_episode(motor, vision, writer, episode_id, max_cmd, max_seconds=9.0):
    state = VisionState()
    controller = CenterController(max_cmd)
    start = time.perf_counter()
    last_control = 0.0
    last_cmd = None
    stable_since = None
    success = False
    reason = "timeout"

    while time.perf_counter() - start < max_seconds:
        now = time.perf_counter()
        note = ""
        line = vision.readline().decode("utf-8", errors="replace").strip()
        if line:
            parsed = parse_vision_line(line)
            if parsed:
                state.accept(parsed[0], now)

        motor_line = motor.readline().decode("utf-8", errors="replace").strip()
        if motor_line:
            note = motor_line

        if state.x is None:
            continue

        elapsed = now - start
        if now - last_control >= CONTROL_PERIOD:
            dt = CONTROL_PERIOD if last_control == 0 else now - last_control
            cmd, mode = controller.command(state.x, state.vx, dt)
            if cmd != last_cmd:
                send_motor(motor, f"GOTO {NEUTRAL + cmd}")
                last_cmd = cmd
            last_control = now
        else:
            mode = ""

        if abs(state.x) < 0.45 and abs(state.vx) < 0.9:
            if stable_since is None:
                stable_since = now
            elif now - stable_since >= 0.45:
                success = True
                reason = "stable_center"
                break
        else:
            stable_since = None

        if abs(state.x) > 11.8:
            reason = "boundary"
            break

        writer.writerow(
            {
                "episode": episode_id,
                "t": f"{elapsed:.6f}",
                "x_raw": "" if state.raw is None else f"{state.raw:.6f}",
                "x": f"{state.x:.6f}",
                "vx": f"{state.vx:.6f}",
                "cmd": "" if last_cmd is None else last_cmd,
                "mode": mode,
                "note": note,
            }
        )

    send_motor(motor, "GOTO 0")
    wait_motor_settle(motor, 0.5)
    send_motor(motor, "STOP")
    time.sleep(0.05)
    send_motor(motor, "POS?")
    return success, reason, time.perf_counter() - start, state.x, state.vx, last_cmd


def main():
    OUT_DIR.mkdir(exist_ok=True)
    out_path = OUT_DIR / time.strftime("headless_train_%Y%m%d_%H%M%S.csv")

    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument("--check-range-only", action="store_true")
    args = parser.parse_args()

    motor = open_serial(MOTOR_PORT)
    vision = open_serial(VISION_PORT)
    motor.reset_input_buffer()
    vision.reset_input_buffer()

    time.sleep(0.8)
    while motor.in_waiting:
        print("boot", motor.readline().decode("utf-8", errors="replace").strip())

    send_motor(motor, f"SPEED {SPEED_SPS}")
    time.sleep(0.05)
    send_motor(motor, "POS?")

    detected_range = detect_motor_range(motor)
    max_cmd = 1800 if detected_range >= 1000 else detected_range
    print(f"detected motor target range: +/-{detected_range} steps; training max_cmd={max_cmd}")
    if args.check_range_only:
        send_motor(motor, "STOP")
        motor.close()
        vision.close()
        return

    if detected_range <= 500:
        print("WARNING: STM32 firmware is still limited to +/-500. Edge recovery cannot be fully trained.")

    ok, neutral_x = establish_visual_neutral(motor, vision, max_cmd)
    if not ok:
        print("Cannot establish visual neutral; stop training.")
        send_motor(motor, "STOP")
        motor.close()
        vision.close()
        return

    with out_path.open("w", newline="", encoding="utf-8") as f:
        fieldnames = ["episode", "t", "x_raw", "x", "vx", "cmd", "mode", "note"]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        print("CSV", out_path)

        results = []
        for episode in range(1, 9):
            before = read_current_x(vision, 0.35)
            if before.x is None:
                print("episode", episode, "no vision")
                continue

            print(f"episode {episode} start x={before.x:+.2f} vx={before.vx:+.2f}")
            success, reason, elapsed, x, vx, cmd = run_episode(motor, vision, writer, episode, max_cmd)
            f.flush()
            results.append(success)
            print(
                f"episode {episode} result success={success} reason={reason} "
                f"time={elapsed:.2f}s x={x:+.2f} vx={vx:+.2f} cmd={cmd}"
            )

            if not success and reason == "boundary":
                break
            time.sleep(0.5)

        success_count = sum(1 for item in results if item)
        print(f"summary success={success_count}/{len(results)} file={out_path}")

    send_motor(motor, "STOP")
    time.sleep(0.05)
    motor.close()
    vision.close()


if __name__ == "__main__":
    main()
