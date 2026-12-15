import csv
import math
import time
from pathlib import Path

import serial

from collect_data import parse_vision_line


MOTOR_PORT = "COM23"
VISION_PORT = "COM22"
BAUD = 115200
SPEED_SPS = 2200
OUT_DIR = Path("data")


def sign(value):
    if value > 0:
        return 1
    if value < 0:
        return -1
    return 0


def open_serial(port):
    ser = serial.Serial(port, BAUD, timeout=0.02, write_timeout=0.1)
    ser.dtr = False
    ser.rts = False
    ser.reset_input_buffer()
    return ser


def send_motor(motor, command):
    motor.write((command.strip() + "\n").encode("utf-8"))


def drain_motor(motor):
    lines = []
    while motor.in_waiting:
        line = motor.readline().decode("utf-8", errors="replace").strip()
        if line:
            lines.append(line)
    return lines


def read_samples(vision, duration_s):
    samples = []
    start = time.perf_counter()
    while time.perf_counter() - start < duration_s:
        line = vision.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        parsed = parse_vision_line(line)
        if parsed:
            samples.append((time.perf_counter(), parsed[0], line))
    return samples


def median_x(samples):
    xs = sorted(item[1] for item in samples)
    if not xs:
        return None
    mid = len(xs) // 2
    if len(xs) % 2:
        return xs[mid]
    return (xs[mid - 1] + xs[mid]) / 2.0


def estimate_velocity(samples):
    if len(samples) < 2:
        return 0.0
    t0, x0, _ = samples[0]
    t1, x1, _ = samples[-1]
    dt = t1 - t0
    if dt <= 0:
        return 0.0
    return (x1 - x0) / dt


def best_toward_center(samples, x0):
    if not samples:
        return x0, 0.0
    best_x = min((item[1] for item in samples), key=lambda x: abs(x))
    improvement = abs(x0) - abs(best_x)
    return best_x, improvement


def main():
    OUT_DIR.mkdir(exist_ok=True)
    out_path = OUT_DIR / time.strftime("edge_release_test_%Y%m%d_%H%M%S.csv")

    motor = open_serial(MOTOR_PORT)
    vision = open_serial(VISION_PORT)
    time.sleep(0.3)
    motor.reset_input_buffer()
    vision.reset_input_buffer()

    send_motor(motor, f"SPEED {SPEED_SPS}")
    time.sleep(0.08)
    send_motor(motor, "STOP")
    time.sleep(0.08)
    send_motor(motor, "GOTO 0")
    time.sleep(0.25)
    drain_motor(motor)

    baseline_samples = read_samples(vision, 1.2)
    x_start = median_x(baseline_samples)
    if x_start is None:
        print("NO_VISION_DATA")
        send_motor(motor, "STOP")
        motor.close()
        vision.close()
        return

    direction = -sign(x_start)
    if direction == 0:
        direction = 1

    print(f"START x={x_start:+.3f} cm, release direction command sign={direction:+d}")
    if abs(x_start) < 7.0:
        print("NOTE current ball is not near an edge; this test still runs gently, but it is not a true edge-release measurement.")

    magnitudes = [80, 120, 160, 200, 240, 280, 320, 380, 450, 520, 600, 700]
    success_mag = None

    with out_path.open("w", newline="", encoding="utf-8-sig") as f:
        fieldnames = [
            "magnitude_steps",
            "command",
            "x_before_cm",
            "x_during_median_cm",
            "x_best_cm",
            "x_after_cm",
            "improvement_cm",
            "settled_improvement_cm",
            "vx_during_cm_s",
            "sample_count",
            "success",
        ]
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()

        for mag in magnitudes:
            before_samples = read_samples(vision, 0.45)
            x_before = median_x(before_samples)
            if x_before is None:
                x_before = x_start

            # Recompute the fixed physical direction from the latest side:
            # x < 0 => positive command; x > 0 => negative command.
            command_sign = -sign(x_before) or direction
            command = command_sign * mag

            send_motor(motor, f"GOTO {command}")
            during_samples = read_samples(vision, 0.55)
            send_motor(motor, "GOTO 0")
            after_samples = read_samples(vision, 0.75)

            all_motion_samples = during_samples + after_samples
            x_during = median_x(during_samples)
            x_best, improvement = best_toward_center(all_motion_samples, x_before)
            x_after = median_x(after_samples)
            vx = estimate_velocity(during_samples)
            settled_improvement = 0.0 if x_after is None else abs(x_before) - abs(x_after)
            during_improvement = 0.0 if x_during is None else abs(x_before) - abs(x_during)
            success = settled_improvement >= 0.45 or (
                during_improvement >= 0.7 and settled_improvement >= 0.25
            )

            writer.writerow(
                {
                    "magnitude_steps": mag,
                    "command": command,
                    "x_before_cm": f"{x_before:.4f}",
                    "x_during_median_cm": "" if x_during is None else f"{x_during:.4f}",
                    "x_best_cm": f"{x_best:.4f}",
                    "x_after_cm": "" if x_after is None else f"{x_after:.4f}",
                    "improvement_cm": f"{improvement:.4f}",
                    "settled_improvement_cm": f"{settled_improvement:.4f}",
                    "vx_during_cm_s": f"{vx:.4f}",
                    "sample_count": len(all_motion_samples),
                    "success": int(success),
                }
            )
            f.flush()

            print(
                f"mag={mag:>3d} cmd={command:+5d} "
                f"x_before={x_before:+.2f} best={x_best:+.2f} "
                f"after={x_after if x_after is not None else float('nan'):+.2f} "
                f"settled={settled_improvement:+.2f} vx={vx:+.2f} "
                f"{'OK' if success else ''}"
            )

            if success:
                success_mag = mag
                break
            if all_motion_samples and abs(all_motion_samples[-1][1]) < 2.0:
                success_mag = mag
                break

    send_motor(motor, "GOTO 0")
    time.sleep(0.2)
    send_motor(motor, "STOP")
    drain_motor(motor)
    motor.close()
    vision.close()

    if success_mag is None:
        print("RESULT no release threshold found up to 700 steps.")
    else:
        print(f"RESULT first effective release magnitude: {success_mag} steps")
    print(f"CSV {out_path}")


if __name__ == "__main__":
    main()
