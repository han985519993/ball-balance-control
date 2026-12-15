import argparse
import csv
import json
import queue
import random
import re
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path

try:
    import serial
except ImportError:
    serial = None


NUMBER_PATTERN = re.compile(r"[-+]?\d+(?:\.\d+)?")
KEY_VALUE_PATTERN = re.compile(
    r"\b([A-Za-z_][A-Za-z0-9_]*)\s*[:=]\s*([-+]?\d+(?:\.\d+)?)"
)

VISION_CALIBRATION_POINTS = [
    (-8.0, 150.0, 256.0),
    (-7.0, 172.0, 259.0),
    (-6.0, 192.0, 258.0),
    (-5.0, 218.0, 256.0),
    (-4.0, 252.0, 258.0),
    (-3.0, 268.0, 258.0),
    (-2.0, 298.0, 259.5),
    (-1.0, 321.0, 259.0),
    (0.0, 346.0, 258.6),
    (1.0, 371.0, 260.0),
    (2.0, 394.0, 259.0),
    (3.0, 419.0, 259.0),
    (4.0, 442.0, 261.5),
    (5.0, 471.0, 262.0),
    (6.0, 491.0, 260.0),
    (7.0, 510.0, 261.0),
    (8.0, 537.0, 261.5),
]
VISION_VALID_CY_MIN = 180.0
VISION_VALID_CY_MAX = 360.0


def cxcy_to_x_cm(cx: float, cy: float):
    if cy < VISION_VALID_CY_MIN or cy > VISION_VALID_CY_MAX:
        return None

    points = VISION_CALIBRATION_POINTS
    if cx <= points[0][1]:
        left, right = points[0], points[1]
    elif cx >= points[-1][1]:
        left, right = points[-2], points[-1]
    else:
        left, right = points[0], points[-1]
        for i in range(len(points) - 1):
            if points[i][1] <= cx <= points[i + 1][1]:
                left, right = points[i], points[i + 1]
                break

    left_cm, left_cx, _ = left
    right_cm, right_cx, _ = right
    if right_cx == left_cx:
        return left_cm
    return left_cm + (cx - left_cx) * (right_cm - left_cm) / (right_cx - left_cx)


@dataclass
class MotorStatus:
    current: int = 0
    target: int = 0
    moving: int = 0
    speed: int = 0
    raw: str = ""
    rx_mono: float | None = None
    rx_wall: float | None = None


@dataclass
class VisionState:
    x: float | None = None
    raw_vx: float | None = None
    source_time: float | None = None
    rx_mono: float | None = None
    rx_wall: float | None = None
    raw: str = ""


@dataclass
class ActionState:
    command: str = ""
    command_type: str = ""
    action_steps: int = 0
    planned_position: int = 0
    commanded_position: int = 0
    sent_mono: float | None = None
    sent_wall: float | None = None
    phase: str = "startup"
    episode_id: int = 0


@dataclass
class ActionEvent:
    command: str
    command_type: str
    action_steps: int
    planned_position: int
    phase: str
    episode_id: int


def parse_vision_line(raw_line: str):
    line = raw_line.strip()
    if not line:
        return None

    if line.startswith("{") and line.endswith("}"):
        try:
            data = json.loads(line)
            x = None
            source_time = None
            for key in ("x", "X", "ball_x", "position", "pos"):
                if key in data:
                    x = float(data[key])
                    break
            for key in ("t", "time", "timestamp", "ts", "vision_timestamp"):
                if key in data:
                    source_time = float(data[key])
                    break
            if x is not None:
                return x, source_time
        except Exception:
            pass

    lower = line.lower()
    key_values = {key.lower(): float(value) for key, value in KEY_VALUE_PATTERN.findall(line)}

    if "status=" in lower and not any(
        key in key_values for key in ("x", "ball_x", "position", "pos")
    ):
        return None

    source_time = None
    for key in ("t", "time", "timestamp", "ts", "vision_timestamp"):
        if key in key_values:
            source_time = key_values[key]
            break

    # Important: use parsed key names so cx=... and cy=... are not mistaken for x=...
    for key in ("x", "ball_x", "position", "pos"):
        if key in key_values:
            return key_values[key], source_time

    if "cx" in key_values and "cy" in key_values:
        x_from_pixels = cxcy_to_x_cm(key_values["cx"], key_values["cy"])
        if x_from_pixels is not None:
            return x_from_pixels, source_time

    if key_values:
        return None

    numbers = NUMBER_PATTERN.findall(line)
    if len(numbers) >= 2:
        # Common format from a vision MCU/script: timestamp,x
        return float(numbers[-1]), float(numbers[0])

    return None


def parse_motor_status(status: MotorStatus, raw_line: str, rx_wall: float, rx_mono: float):
    line = raw_line.strip()
    status.raw = line
    status.rx_wall = rx_wall
    status.rx_mono = rx_mono

    for key in ("current", "target", "moving", "speed"):
        match = re.search(rf"{key}=(-?\d+)", line)
        if match:
            setattr(status, key, int(match.group(1)))


def parse_int_list(text: str, name: str):
    values = []
    for item in text.split(","):
        item = item.strip()
        if item:
            values.append(int(item))
    if not values:
        raise ValueError(f"{name} cannot be empty")
    return values


def serial_reader(port, out_queue, stop_event, label):
    while not stop_event.is_set():
        try:
            raw = port.readline()
        except Exception as exc:
            out_queue.put((time.time(), time.perf_counter(), f"ERR {label} read failed: {exc}"))
            stop_event.set()
            return

        if not raw:
            continue

        line = raw.decode("utf-8", errors="replace").strip()
        if line:
            out_queue.put((time.time(), time.perf_counter(), line))


def keyboard_reader(out_queue, stop_event):
    while not stop_event.is_set():
        try:
            text = input()
        except EOFError:
            return
        out_queue.put((time.time(), time.perf_counter(), text.strip()))
        if text.strip().lower() in ("q", "quit", "exit"):
            return


def send_line(port, line: str):
    port.write((line.strip() + "\n").encode("utf-8"))
    port.flush()


def clamp(value: int, low: int, high: int):
    return max(low, min(high, value))


def choose_safe_random_action(rng, actions, motor_pos, min_pos, max_pos):
    candidates = [a for a in actions if min_pos <= motor_pos + a <= max_pos]
    if candidates:
        return rng.choice(candidates)
    if motor_pos > 0:
        return min([a for a in actions if a < 0] or [0], key=abs)
    if motor_pos < 0:
        return min([a for a in actions if a > 0] or [0], key=abs)
    return 0


def build_step_response_plan(positions, deltas, settle_time, response_time, repeats, min_pos, max_pos):
    plan = []
    t = 0.0
    episode_id = 0

    for _ in range(repeats):
        for base_pos in positions:
            base_pos = clamp(base_pos, min_pos, max_pos)
            for delta in deltas:
                target_after_delta = clamp(base_pos + delta, min_pos, max_pos)
                safe_delta = target_after_delta - base_pos
                episode_id += 1

                plan.append(
                    (
                        t,
                        ActionEvent(
                            command=f"GOTO {base_pos}",
                            command_type="GOTO",
                            action_steps=0,
                            planned_position=base_pos,
                            phase="goto_base",
                            episode_id=episode_id,
                        ),
                    )
                )
                t += settle_time

                plan.append(
                    (
                        t,
                        ActionEvent(
                            command=f"MOVE {safe_delta}",
                            command_type="MOVE",
                            action_steps=safe_delta,
                            planned_position=target_after_delta,
                            phase="step_response",
                            episode_id=episode_id,
                        ),
                    )
                )
                t += response_time

    return plan


def build_hold_positions_plan(positions, hold_time, repeats, min_pos, max_pos):
    plan = []
    t = 0.0
    episode_id = 0

    for _ in range(repeats):
        for pos in positions:
            pos = clamp(pos, min_pos, max_pos)
            episode_id += 1
            plan.append(
                (
                    t,
                    ActionEvent(
                        command=f"GOTO {pos}",
                        command_type="GOTO",
                        action_steps=0,
                        planned_position=pos,
                        phase="hold_position",
                        episode_id=episode_id,
                    ),
                )
            )
            t += hold_time

    return plan


def build_arg_parser():
    parser = argparse.ArgumentParser(
        description="Collect timestamped static ball-balance data while controlling an ESP32-S3 stepper."
    )
    parser.add_argument("--motor-port", required=True, help="ESP32 motor serial port, for example COM8")
    parser.add_argument("--vision-port", required=True, help="Vision x-output serial port, for example COM9")
    parser.add_argument("--motor-baud", type=int, default=115200)
    parser.add_argument("--vision-baud", type=int, default=115200)
    parser.add_argument(
        "--mode",
        choices=("manual_rounds", "step_response", "hold_positions", "random_delta", "listen_only"),
        default="step_response",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Max collection duration in seconds. Use 0 to auto-finish planned modes.",
    )
    parser.add_argument("--speed", type=int, default=200, help="Stepper speed in steps/second")
    parser.add_argument("--positions", default="-80,-60,-40,-20,0,20,40,60,80")
    parser.add_argument("--deltas", default="-10,-5,5,10", help="Step deltas for step_response")
    parser.add_argument("--actions", default="-10,-5,-2,0,2,5,10", help="Actions for random_delta")
    parser.add_argument(
        "--round-actions",
        default="-5,5,-10,10,-15,15",
        help="Actions used by manual_rounds, one action per round in order",
    )
    parser.add_argument("--round-record-time", type=float, default=2.0, help="Seconds to record after each round action")
    parser.add_argument("--round-return-time", type=float, default=1.0, help="Seconds to wait after returning motor")
    parser.add_argument("--rounds", type=int, default=0, help="manual_rounds count. Use 0 to cycle until q")
    parser.add_argument("--min-pos", type=int, default=-120, help="Software motor position lower limit")
    parser.add_argument("--max-pos", type=int, default=120, help="Software motor position upper limit")
    parser.add_argument("--settle-time", type=float, default=0.8, help="Seconds after GOTO before step response")
    parser.add_argument("--response-time", type=float, default=1.2, help="Seconds to observe after a delta step")
    parser.add_argument("--hold-time", type=float, default=1.5, help="Seconds to hold each motor position")
    parser.add_argument("--action-period", type=float, default=1.0, help="Seconds between random_delta actions")
    parser.add_argument("--sample-period", type=float, default=1.0 / 30.0, help="Fixed CSV sample period in seconds")
    parser.add_argument("--max-vision-age", type=float, default=0.15, help="Mark sample invalid if x is older than this")
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--pos-period", type=float, default=0.25, help="Seconds between POS? polls")
    parser.add_argument("--x-limit", type=float, default=None, help="Stop if abs(x) exceeds this value")
    parser.add_argument("--output", default="", help="CSV output path")
    parser.add_argument("--seed", type=int, default=None)
    parser.add_argument("--zero-on-start", action="store_true", help="Send ZERO once at script start")
    parser.add_argument("--stop-on-exit", action="store_true", help="Send STOP when the script exits")
    return parser


FIELDNAMES = [
    "wall_time_s",
    "relative_time_s",
    "row_type",
    "mode",
    "phase",
    "episode_id",
    "sample_index",
    "scheduled_time_s",
    "sample_late_s",
    "dt_s",
    "x",
    "raw_vx",
    "vision_source_time_s",
    "vision_rx_time_s",
    "vision_age_s",
    "vision_valid",
    "command",
    "command_type",
    "action_steps",
    "planned_position",
    "commanded_position",
    "command_sent_time_s",
    "action_age_s",
    "motor_current",
    "motor_target",
    "motor_moving",
    "motor_speed",
    "motor_rx_time_s",
    "motor_age_s",
    "vision_raw",
    "motor_raw",
    "note",
]


def fmt(value):
    if value is None:
        return ""
    if isinstance(value, float):
        return f"{value:.6f}"
    return value


def make_row(
    *,
    row_type,
    mode,
    start_mono,
    now_wall,
    now_mono,
    vision,
    motor,
    action,
    sample_index="",
    scheduled_time=None,
    sample_late=None,
    dt=None,
    vision_raw=None,
    motor_raw=None,
    note="",
):
    relative_time = now_mono - start_mono
    vision_age = None if vision.rx_mono is None else now_mono - vision.rx_mono
    action_age = None if action.sent_mono is None else now_mono - action.sent_mono
    motor_age = None if motor.rx_mono is None else now_mono - motor.rx_mono

    return {
        "wall_time_s": fmt(now_wall),
        "relative_time_s": fmt(relative_time),
        "row_type": row_type,
        "mode": mode,
        "phase": action.phase,
        "episode_id": action.episode_id,
        "sample_index": sample_index,
        "scheduled_time_s": fmt(scheduled_time),
        "sample_late_s": fmt(sample_late),
        "dt_s": fmt(dt),
        "x": fmt(vision.x),
        "raw_vx": fmt(vision.raw_vx),
        "vision_source_time_s": fmt(vision.source_time),
        "vision_rx_time_s": fmt(None if vision.rx_mono is None else vision.rx_mono - start_mono),
        "vision_age_s": fmt(vision_age),
        "vision_valid": "" if vision_age is None else int(vision_age <= args_global_max_vision_age),
        "command": action.command,
        "command_type": action.command_type,
        "action_steps": action.action_steps,
        "planned_position": action.planned_position,
        "commanded_position": action.commanded_position,
        "command_sent_time_s": fmt(None if action.sent_mono is None else action.sent_mono - start_mono),
        "action_age_s": fmt(action_age),
        "motor_current": motor.current,
        "motor_target": motor.target,
        "motor_moving": motor.moving,
        "motor_speed": motor.speed,
        "motor_rx_time_s": fmt(None if motor.rx_mono is None else motor.rx_mono - start_mono),
        "motor_age_s": fmt(motor_age),
        "vision_raw": vision.raw if vision_raw is None else vision_raw,
        "motor_raw": motor.raw if motor_raw is None else motor_raw,
        "note": note,
    }


args_global_max_vision_age = 0.15


def main():
    global args_global_max_vision_age

    args = build_arg_parser().parse_args()
    args_global_max_vision_age = args.max_vision_age

    if serial is None:
        print("Missing dependency: pyserial. Install it with: pip install pyserial", file=sys.stderr)
        return 2

    positions = parse_int_list(args.positions, "positions")
    deltas = parse_int_list(args.deltas, "deltas")
    actions = parse_int_list(args.actions, "actions")
    round_actions = parse_int_list(args.round_actions, "round_actions")
    rng = random.Random(args.seed)

    out_path = Path(args.output) if args.output else Path("data") / time.strftime("ball_collect_%Y%m%d_%H%M%S.csv")
    out_path.parent.mkdir(parents=True, exist_ok=True)

    stop_event = threading.Event()
    motor_queue = queue.Queue()
    vision_queue = queue.Queue()
    keyboard_queue = queue.Queue()
    motor_status = MotorStatus()
    vision_state = VisionState()
    action_state = ActionState()

    motor = serial.Serial(port=args.motor_port, baudrate=args.motor_baud, timeout=0.05)
    vision = serial.Serial(port=args.vision_port, baudrate=args.vision_baud, timeout=0.05)

    threading.Thread(target=serial_reader, args=(motor, motor_queue, stop_event, "motor"), daemon=True).start()
    threading.Thread(target=serial_reader, args=(vision, vision_queue, stop_event, "vision"), daemon=True).start()
    threading.Thread(target=keyboard_reader, args=(keyboard_queue, stop_event), daemon=True).start()

    plan = []
    if args.mode == "step_response":
        plan = build_step_response_plan(
            positions, deltas, args.settle_time, args.response_time, args.repeats, args.min_pos, args.max_pos
        )
    elif args.mode == "hold_positions":
        plan = build_hold_positions_plan(positions, args.hold_time, args.repeats, args.min_pos, args.max_pos)

    max_plan_time = plan[-1][0] + 0.5 if plan else 60.0
    if args.mode in ("step_response", "hold_positions"):
        end_after_s = max_plan_time if args.duration <= 0 else min(args.duration, max_plan_time)
    elif args.mode == "manual_rounds":
        end_after_s = 24 * 3600 if args.duration <= 0 else args.duration
    else:
        end_after_s = 60.0 if args.duration <= 0 else args.duration

    print(f"Writing CSV: {out_path}")
    print(f"Mode: {args.mode}")
    print(f"Motor port: {args.motor_port} @ {args.motor_baud}")
    print(f"Vision port: {args.vision_port} @ {args.vision_baud}")
    print(f"Fixed sample period: {args.sample_period:.4f}s")
    print(f"Vision max age: {args.max_vision_age:.3f}s")
    print(f"Position limit: [{args.min_pos}, {args.max_pos}] steps")
    print(f"Planned duration: {end_after_s:.1f}s")
    if args.mode == "manual_rounds":
        print("Manual rounds: press Enter to start each round after you center the ball. Type q then Enter to stop.")
    print("Press Ctrl+C to stop.")

    last_x = None
    last_x_mono = None
    plan_index = 0
    manual_state = "wait_user"
    manual_state_until = None
    manual_round_index = 0
    manual_round_action = 0
    sample_index = 0
    last_sample_elapsed = None
    next_pos_mono = time.perf_counter() + 0.3
    next_random_action_mono = time.perf_counter() + 1.0
    start_wall = time.time()
    start_mono = time.perf_counter()
    next_sample_elapsed = 0.0

    def send_action(action_event: ActionEvent):
        send_wall = time.time()
        send_mono = time.perf_counter()
        send_line(motor, action_event.command)
        action_state.command = action_event.command
        action_state.command_type = action_event.command_type
        action_state.action_steps = action_event.action_steps
        action_state.planned_position = action_event.planned_position
        action_state.commanded_position = action_event.planned_position
        action_state.sent_wall = send_wall
        action_state.sent_mono = send_mono
        action_state.phase = action_event.phase
        action_state.episode_id = action_event.episode_id
        return send_wall, send_mono

    try:
        time.sleep(1.0)
        send_line(motor, f"SPEED {args.speed}")
        if args.zero_on_start:
            send_line(motor, "ZERO")

        with out_path.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=FIELDNAMES)
            writer.writeheader()
            writer.writerow(
                make_row(
                    row_type="start",
                    mode=args.mode,
                    start_mono=start_mono,
                    now_wall=start_wall,
                    now_mono=start_mono,
                    vision=vision_state,
                    motor=motor_status,
                    action=action_state,
                    note="static collection started; train from sample rows and recompute vx offline",
                )
            )

            while not stop_event.is_set() and time.perf_counter() - start_mono < end_after_s:
                now_wall = time.time()
                now_mono = time.perf_counter()
                elapsed = now_mono - start_mono

                while not motor_queue.empty():
                    rx_wall, rx_mono, line = motor_queue.get_nowait()
                    parse_motor_status(motor_status, line, rx_wall, rx_mono)
                    writer.writerow(
                        make_row(
                            row_type="motor_event",
                            mode=args.mode,
                            start_mono=start_mono,
                            now_wall=rx_wall,
                            now_mono=rx_mono,
                            vision=vision_state,
                            motor=motor_status,
                            action=action_state,
                            motor_raw=line,
                        )
                    )

                while not vision_queue.empty():
                    rx_wall, rx_mono, line = vision_queue.get_nowait()
                    parsed = parse_vision_line(line)
                    if parsed is None:
                        writer.writerow(
                            make_row(
                                row_type="vision_unparsed",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=rx_wall,
                                now_mono=rx_mono,
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                                vision_raw=line,
                            )
                        )
                        continue

                    x, source_time = parsed
                    raw_vx = None
                    if last_x is not None and last_x_mono is not None and rx_mono > last_x_mono:
                        raw_vx = (x - last_x) / (rx_mono - last_x_mono)

                    last_x = x
                    last_x_mono = rx_mono
                    vision_state.x = x
                    vision_state.raw_vx = raw_vx
                    vision_state.source_time = source_time
                    vision_state.rx_wall = rx_wall
                    vision_state.rx_mono = rx_mono
                    vision_state.raw = line

                    writer.writerow(
                        make_row(
                            row_type="vision_event",
                            mode=args.mode,
                            start_mono=start_mono,
                            now_wall=rx_wall,
                            now_mono=rx_mono,
                            vision=vision_state,
                            motor=motor_status,
                            action=action_state,
                            vision_raw=line,
                        )
                    )

                    if args.x_limit is not None and abs(x) > args.x_limit:
                        send_line(motor, "STOP")
                        writer.writerow(
                            make_row(
                                row_type="safety_stop",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=time.time(),
                                now_mono=time.perf_counter(),
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                                note=f"abs(x)>{args.x_limit}",
                            )
                        )
                        stop_event.set()
                        break

                while not keyboard_queue.empty():
                    key_wall, key_mono, text = keyboard_queue.get_nowait()
                    if text.lower() in ("q", "quit", "exit"):
                        writer.writerow(
                            make_row(
                                row_type="user_stop",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=key_wall,
                                now_mono=key_mono,
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                                note="user requested stop",
                            )
                        )
                        stop_event.set()
                        break

                    if args.mode == "manual_rounds" and manual_state == "wait_user":
                        if args.rounds > 0 and manual_round_index >= args.rounds:
                            stop_event.set()
                            break

                        manual_round_action = round_actions[manual_round_index % len(round_actions)]
                        manual_round_index += 1
                        planned_position = clamp(
                            action_state.commanded_position + manual_round_action,
                            args.min_pos,
                            args.max_pos,
                        )
                        safe_action = planned_position - action_state.commanded_position
                        event = ActionEvent(
                            command=f"MOVE {safe_action}",
                            command_type="MOVE",
                            action_steps=safe_action,
                            planned_position=planned_position,
                            phase="manual_round_record",
                            episode_id=manual_round_index,
                        )
                        send_wall, send_mono = send_action(event)
                        writer.writerow(
                            make_row(
                                row_type="action_event",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=send_wall,
                                now_mono=send_mono,
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                                note="manual round started",
                            )
                        )
                        print(f"Round {manual_round_index}: sent MOVE {safe_action}, recording {args.round_record_time}s")
                        manual_state = "round_record"
                        manual_state_until = send_mono + args.round_record_time

                if args.mode in ("step_response", "hold_positions"):
                    while plan_index < len(plan) and elapsed >= plan[plan_index][0]:
                        _, event = plan[plan_index]
                        send_wall, send_mono = send_action(event)
                        writer.writerow(
                            make_row(
                                row_type="action_event",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=send_wall,
                                now_mono=send_mono,
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                            )
                        )
                        plan_index += 1

                elif args.mode == "manual_rounds":
                    if manual_state == "round_record" and manual_state_until is not None and now_mono >= manual_state_until:
                        return_steps = -action_state.action_steps
                        planned_position = clamp(action_state.commanded_position + return_steps, args.min_pos, args.max_pos)
                        safe_return = planned_position - action_state.commanded_position
                        event = ActionEvent(
                            command=f"MOVE {safe_return}",
                            command_type="MOVE",
                            action_steps=safe_return,
                            planned_position=planned_position,
                            phase="manual_round_return",
                            episode_id=manual_round_index,
                        )
                        send_wall, send_mono = send_action(event)
                        writer.writerow(
                            make_row(
                                row_type="action_event",
                                mode=args.mode,
                                start_mono=start_mono,
                                now_wall=send_wall,
                                now_mono=send_mono,
                                vision=vision_state,
                                motor=motor_status,
                                action=action_state,
                                note="returning motor to initial commanded position",
                            )
                        )
                        print(f"Round {manual_round_index}: sent MOVE {safe_return} to return. Put ball back to center.")
                        manual_state = "return_motor"
                        manual_state_until = send_mono + args.round_return_time

                    elif manual_state == "return_motor" and manual_state_until is not None and now_mono >= manual_state_until:
                        action_state.phase = "manual_wait_user"
                        manual_state = "wait_user"
                        manual_state_until = None
                        if args.rounds > 0 and manual_round_index >= args.rounds:
                            stop_event.set()
                        else:
                            print("Ready for next round. Center the ball, then press Enter. Type q to stop.")

                elif args.mode == "random_delta" and now_mono >= next_random_action_mono:
                    motor_pos = action_state.commanded_position
                    action = choose_safe_random_action(rng, actions, motor_pos, args.min_pos, args.max_pos)
                    planned_position = clamp(motor_pos + action, args.min_pos, args.max_pos)
                    command = "WAIT" if action == 0 else f"MOVE {action}"

                    if action != 0:
                        event = ActionEvent(command, "MOVE", action, planned_position, "random_delta", action_state.episode_id + 1)
                        send_wall, send_mono = send_action(event)
                    else:
                        send_wall, send_mono = time.time(), time.perf_counter()
                        action_state.command = "WAIT"
                        action_state.command_type = "WAIT"
                        action_state.action_steps = 0
                        action_state.planned_position = planned_position
                        action_state.commanded_position = planned_position
                        action_state.sent_wall = send_wall
                        action_state.sent_mono = send_mono
                        action_state.phase = "random_delta"
                        action_state.episode_id += 1

                    writer.writerow(
                        make_row(
                            row_type="action_event",
                            mode=args.mode,
                            start_mono=start_mono,
                            now_wall=send_wall,
                            now_mono=send_mono,
                            vision=vision_state,
                            motor=motor_status,
                            action=action_state,
                        )
                    )
                    next_random_action_mono = now_mono + args.action_period

                while elapsed >= next_sample_elapsed:
                    scheduled_time = next_sample_elapsed
                    sample_late = elapsed - scheduled_time
                    dt = None if last_sample_elapsed is None else scheduled_time - last_sample_elapsed
                    last_sample_elapsed = scheduled_time
                    sample_index += 1

                    writer.writerow(
                        make_row(
                            row_type="sample",
                            mode=args.mode,
                            start_mono=start_mono,
                            now_wall=now_wall,
                            now_mono=now_mono,
                            vision=vision_state,
                            motor=motor_status,
                            action=action_state,
                            sample_index=sample_index,
                            scheduled_time=scheduled_time,
                            sample_late=sample_late,
                            dt=dt,
                        )
                    )
                    next_sample_elapsed += args.sample_period

                if now_mono >= next_pos_mono:
                    send_line(motor, "POS?")
                    next_pos_mono = now_mono + args.pos_period

                f.flush()
                time.sleep(0.001)

    except KeyboardInterrupt:
        print("\nStopped by user.")
    finally:
        stop_event.set()
        if args.stop_on_exit:
            try:
                send_line(motor, "STOP")
            except Exception:
                pass
        motor.close()
        vision.close()

    print(f"Done. CSV saved to: {out_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
